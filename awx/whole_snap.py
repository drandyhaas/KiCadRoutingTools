"""whole_snap.py PLAN.json OUT.json [--pairs] -- a smooth plan that FITS (whole_polish, passing the audit), made
octilinear on the router's grid, one lane at a time.

--pairs lays only the PAIRS, against static copper and each other, and writes them HELD with the singles still
smooth: the polish then fits the singles round them, and a second snap places the held pairs as given and lays the
singles. A pair moves as the pair router does (pose_router.rs, its two counters in the search's state): 45-degree
turns at most, each followed by pairs.turn_straight_steps straight steps; a via only after pairs.via_straight_steps
straight steps and followed by as many, one heading through it.

Each lane in turn, the pairs first (the widest): a grid search in a band round its smooth line -- moves of 0, 45 or
90 degrees between grid points (a pair's 45 at most); cost = length + bends + distance from its smooth line. Its layer
changes only near the plan's own vias, at a grid point where the via clears everything -- a pair's dive as its two
barrels across the way it arrives, as the audit draws them. Hard clearance at the audit's own bars to every static
object of other nets and to every lane and via already placed (a placed pair as its two legs, mitred at its corners
as the audit draws them).

A lane not yet placed keeps its SHARE of every gap: a cell is n's only where its distance to the neighbour's smooth
line exceeds its distance to n's own by the bar -- for its track, and for its via by the via's bar. A pair is priced
at its legs' reach at a 45-degree corner, plus the half step its off-grid legs take. The smooth plan stands its lines
that bar and a grid step apart (whole_polish), so each share holds a grid row, and a lane placed first cannot drift
into the room a later one needs.

At the ends: an off-grid tooth or berth joins the nearest grid point whose join folds neither against its stub nor
against the lane's own way (a pair's: within 45 degrees of its stub), nudged a row off where the nearest would come
under a neighbouring terminal's bar; every move within a track width of an end runs within 90 degrees of its stub
(so the lane's first and last track width cannot fold against it). A lane with no such approach is laid without that
rule and NAMED (OUT's 'folded', which the gate fails); a terminal join is never merged with the grid run beside it.

Then SWEEPS: every lane lifted and laid again against the others' real copper, which leaves room for clean jogs where
the shares made a lane staircase. A lane that cannot be laid in its band FAILS, named (exit 3). The lanes placed later
hug the ones before, so a bundle turns together, mitred."""
import sys, json, math, time, collections
import awx_settings
import numpy as np

import whole_ctx
import braid as bd
import end_poses
import pairs as _pairs
import plan_audit as _pa
from fab_tiers import min_via_center_distance
from plane_pad_tap import make_local_window
from obstacle_map import (build_base_obstacle_map, add_same_net_via_clearance, add_same_net_pad_drill_via_clearance,
                          same_net_pad_via_keepout_cells)
from routing_context import _add_free_via_positions
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
try:                     # a single's search and a pair's, in Rust
    from grid_router import lane_search as _lane_search, pair_reach as _pair_reach, pair_search as _pair_search
except ImportError as exc:
    raise SystemExit(f'whole_snap: grid_router has no lane_search / pair_search / pair_reach ({exc}) -- rebuild it: '
                     'python3 build_router.py')

plan = json.load(open(sys.argv[1]))
OUT = sys.argv[2]
# --pairs: only the PAIRS laid (as the pair router moves), against static copper and each other; the singles are left
# smooth for the polish to fit round them. A plan's 'held' lanes are placed exactly as it gives them.
PAIRS_ONLY = '--pairs' in sys.argv[3:]
# where the singles did not fit round the pairs laid before (SNAP_KEEP=HOT.json,..: the loop's pairs-held audit, as
# whole_gate --hot writes it): the pairs are laid again keeping each single's own room near those places
KEEP = [(float(h_[0]), float(h_[1])) for f_ in awx_settings.get('SNAP_KEEP', '').split(',') if f_
        for h_ in json.load(open(f_)).get('hot', [])]
HELD = set(plan.get('held', []))
log = lambda *a: print(*a, flush=True)
ctx, cs = whole_ctx.plan()
cfg = ctx.cfg
# a SINGLE the snap finds no path for at its width is searched again with its end stretches -- the face band at each
# end (whole_solve.FACE_ROOM along its line) -- read at the width the lay may narrow a track to: the fab escalation's
# first rung (fab_tiers.escalation_rungs, none under --escalation off), never wider than the escape's own stub. The lay
# narrows the same stretches, only where its own full-width search is refused (braid.route_lane_necked)
import rules as _rules  # noqa: E402
import board_rules  # noqa: E402
import fab_tiers as _ft  # noqa: E402
_rg = _ft.escalation_rungs(len(cfg.layers))
# (...never below the track-width minimum the board's rules set the bus, rules.track_floor, as the lay never necks below
# it: braid.route_lane_necked)
NECK_W = max(min(_rules.active().fan_track, _rg[0]['track_width']), _rules.active().track_floor) if _rg else None
if NECK_W is not None and NECK_W >= cfg.track_width - 1e-9:
    NECK_W = None
g = cfg.grid_step
TW, CL, VR = cfg.track_width, cfg.clearance, cfg.via_size / 2
h2h = getattr(cfg, 'hole_to_hole_clearance', 0.0) or 0.0
prs = getattr(ctx, 'pairs', {}) or {}
HALF = _pairs.pitch(TW) / 2
M = list(plan['lanes'])
HALF_SNAP = HALF / math.cos(math.pi / 8)                  # a pair's legs from its centreline at a 45-degree corner
hw = {n: (HALF_SNAP if n in prs else 0.0) for n in M}
VX = {n: (_pairs.dive_offset(cfg, HALF) if n in prs else 0.0) for n in M}
OFFG = {n: (1 if n in prs else 0) for n in M}             # a pair's legs are off the grid: half a step on its bars
VVB = min_via_center_distance(cfg.via_size, CL, cfg.via_drill, h2h)
RING, RING_PAIR = _pairs.via_ring(cfg), _pairs.via_ring(cfg, HALF)      # a via's reach into a track's grid cells
on_grid = lambda p_, q_: _pa._on_grid(p_, q_, g)        # the audit's test: a piece the router lays exactly
EPS = 1e-3                                                 # a diagonal between two grid points, a hair of room
BAND = 2 * bd.LANE_MIN                                     # how far a lane may stray from its smooth line
RVIA = 2 * bd.LANE_MIN                                     # how far a via may move from the plan's
RVIA_WIDE = 3 * RVIA                                       # ...on a lane that cannot be laid within RVIA (route, wide)
W_BEND = 4 * g                                             # a 45-degree bend, in mm of length
W_DEV = 0.5                                                # per mm of length, per mm from the smooth line
W_SHARE = 1.0                                              # a pair laid first: a step in a single's share costs its length again
W_KEEP = 20.0                                              # a pair, per mm of length, per mm beyond its staircase (pairs.stair_spread)
SWEEPS = 2                                                 # clean-up sweeps against the others' real copper
W_VIA = 1.0                                                # per mm a via stands from the plan's
POSE_TRIES = 4                                             # a pair's pose combinations tried before one search asks if any can
POSE_KEEP = 12                                             # ...of the so many best poses an end ("the dozen")
POSE_HEADS = 3                                             # ...and where none can, the poses added of each heading the dozen lack
W_SCALE = TW + CL                                          # the audit measures a turn over this much lane
DIRS = end_poses.DIRS

# ------------------------------------------------------------------ the plan's lanes: polyline, layers, vias in order
LANE = {}
for n in M:
    pcs = plan['lanes'][n]['pieces']
    pts = [(pcs[0][0], pcs[0][1])] + [(p[2], p[3]) for p in pcs]
    lays = [p[4] for p in pcs]
    vias = [(pcs[i][0], pcs[i][1]) for i in range(1, len(pcs)) if pcs[i][4] != pcs[i - 1][4]]
    # (each run's layer, the plan's own: on more routing layers than two a change goes to any other)
    runs = [lays[0]] + [pcs[i][4] for i in range(1, len(pcs)) if pcs[i][4] != pcs[i - 1][4]]
    LANE[n] = dict(pts=np.array(pts, float), lays=lays, vias=vias, L0=lays[0], runs=runs)
    cl = [((p[0], p[1]), (p[2], p[3]), p[4]) for p in pcs]
    LANE[n]['barrels'] = [b_ for v in vias for b_ in (_pairs.dive_barrels(v, cl, VX[n]) if n in prs else [v])]

# ------------------------------------------------------------------ static copper of other nets
OWN = {n: {ctx.byname[n][0]} | {ctx.byname[leg][0] for leg in prs.get(n, ()) if leg in ctx.byname} for n in M}
# THE BOARD'S RULES THAT SPACE TWO KINDS OF NETS APART (pair_rules.pair_view; None: every pair at CL, the snap as it was):
# a placed lane and a static track of another kind kept the rule's extra off a lane's track cells, outside the ball
# fields' boxes (pair_rules.field_boxes), where the field is laid at one clearance
import pair_rules as _pr_pv  # noqa: E402
PV = _pr_pv.pair_view()
if PV is not None:
    import pair_rules
    FIELD_BOXES = pair_rules.field_boxes(getattr(ctx.pcb, 'source_path', '') or '', ctx.pcb)
    NET_NAME = {nid: net_.name for nid, net_ in ctx.pcb.nets.items()}


def pair_delta(nets_a, nets_b, ta='track', tb='track'):
    """the most the board's rules ask between copper of `nets_a` and of `nets_b` (net ids) over CL: 0.0 for every
    pair a rule asks no more of"""
    return max([PV.delta(NET_NAME.get(a, ''), NET_NAME.get(b, ''), ta, tb) for a in nets_a for b in nets_b] or [0.0])
SPC = _pairs.pose_via_cells(cfg, HALF)                    # a pair's barrels, in cells across its heading
LIDX = {L: k for k, L in enumerate(cfg.layers)}
STATIC = {}


def static_masks(n, i0, j0, band, width=None):
    """the board's fixed copper as the router itself stamps it: its base obstacle map (obstacle_map.
    build_base_obstacle_map: pads with their corner buffers, other nets' stubs, vias and holes, the board edge) over
    lane n's window with n's own nets excluded -- a pair's with the pair's extra clearance, half its pitch, as the
    pair step builds it -- and n's own pads' via keep-outs. Read at the cells n can use: track cells per layer, and
    the cells where a via of n clears (a pair's: the centre and the two barrels the pair router checks, SPC cells
    along each heading's integer perpendicular). Cached: static copper does not move between sweeps"""
    key = (n, i0, j0, band.shape, width)
    if key in STATIC:
        return STATIC[key]
    cfg = globals()['cfg']
    if width is not None:
        # (a single's end stretches: the cells read for a track `width` wide -- the neck the lay may lay there)
        import copy as _copy
        cfg = _copy.copy(cfg)
        cfg.track_width = width
    NI, NJ = band.shape
    R = SPC if n in prs else 0
    x0, y0, x1, y1 = (i0 - R) * g, (j0 - R) * g, (i0 + NI + R) * g, (j0 + NJ + R) * g
    # the window's own edge is stamped as a board edge: keep it well clear of every cell read (a few lane pitches, as
    # the audit's static windows)
    win = make_local_window(ctx.pcb, (x0 + x1) / 2, (y0 + y1) / 2, max(x1 - x0, y1 - y0) / 2 + 4 * bd.LANE_MIN)
    own = sorted(OWN[n])
    obs = build_base_obstacle_map(win, cfg, own, HALF if n in prs else 0.0, static_base=True, via_exact=_pairs.via_stamp(cfg, HALF if n in prs else 0.0))
    _add_free_via_positions(obs, win, own, cfg)
    for nid in own:
        add_same_net_via_clearance(obs, win, nid, cfg)
        add_same_net_pad_drill_via_clearance(obs, win, nid, cfg)
        keep = same_net_pad_via_keepout_cells(ctx.pcb, nid, cfg)
        if len(keep):
            obs.add_blocked_vias_batch(keep)
    real = obs.unwrap() if hasattr(obs, 'unwrap') else obs
    trk = {L: blocked_on(real, band, i0, j0, LIDX[L]) for L in cfg.layers}
    # via cells: the band, grown by the barrels' reach for a pair
    reach = np.zeros((NI + 2 * R, NJ + 2 * R), bool)
    for di in range(-R, R + 1):
        for dj in range(-R, R + 1):
            reach[R + di:R + di + NI, R + dj:R + dj + NJ] |= band
    vb = blocked_on(real, reach, i0 - R, j0 - R, None)
    if n in prs:
        via = []
        for a in range(4):
            px, py = -DIRS[a][1] * SPC, DIRS[a][0] * SPC
            c_ = vb[R:R + NI, R:R + NJ]
            via.append(c_ | vb[R + px:R + px + NI, R + py:R + py + NJ] | vb[R - px:R - px + NI, R - py:R - py + NJ])
    else:
        via = [vb] * 4
    STATIC[key] = (trk, via)
    return STATIC[key]


def blocked_on(real, on, i0, j0, layer):
    """the map's blocked flags at the cells `on` (a mask whose first cell is the grid's (i0, j0)) on a layer (None: a via's); True off them.
    A window at a time, each as wide as the mask is there: a lane's band runs across the board aslant"""
    out = np.ones(on.shape, bool)
    for a in range(0, len(on), 64):
        js = np.flatnonzero(on[a:a + 64].any(0))
        if len(js):
            b0, b1 = int(js[0]), int(js[-1]) + 1
            part = on[a:a + 64, b0:b1]
            out[a:a + 64, b0:b1][part] = real.blocked_window(i0 + a, j0 + b0, len(part), b1 - b0, layer).T[part]
    return out


def seg_pts_dist(P, Q, X, Y):
    vx, vy = Q[0] - P[0], Q[1] - P[1]
    L2 = vx * vx + vy * vy
    t = np.clip(((X - P[0]) * vx + (Y - P[1]) * vy) / L2, 0.0, 1.0) if L2 > 1e-18 else np.zeros_like(X)
    return np.hypot(X - (P[0] + t * vx), Y - (P[1] + t * vy))


# ------------------------------------------------------------------ the stub's last segment at each end
def last_dir(net, pt, layer):
    return whole_ctx.stub_dir(ctx, net, pt, layer)


def end_dirs(n):
    """(out of the tooth, into the berth) as unit vectors, from the stubs' last segments -- a PAIR's from the pair's
    own escape directions, the ones the pair step works from (a leg's own last stub segment can converge on the tips
    at 45 degrees: SDQS1's berth)"""
    L0, L1 = LANE[n]['lays'][0], LANE[n]['lays'][-1]
    if n in prs:
        a, b = ctx.tooth_dir.get(n), ctx.stub_dir.get(n)
    else:
        a, b = last_dir(n, ctx.ends[n][0], L0), last_dir(n, ctx.ends[n][1], L1)
    P = LANE[n]['pts']
    a = a or tuple((P[1] - P[0]) / np.linalg.norm(P[1] - P[0]))
    b = (-b[0], -b[1]) if b else tuple((P[-1] - P[-2]) / np.linalg.norm(P[-1] - P[-2]))
    return a, b


def dir_index(v):
    a = math.atan2(v[1], v[0])
    return int(round(a / (math.pi / 4))) % 8


def term_cell(p, e, way, start, n, layer, free):
    """the grid point an off-grid terminal joins: the nearest whose join folds neither against the stub's way e nor
    against the lane's own way (a pair's: within 45 degrees of e -- it turns no more at a time), where an on-grid track fits (free: clear of static copper and placed lanes),
    nudged a row off where the nearest would come under the bar of a neighbouring terminal it was not already under
    (rounded toward each other, SDQ15 and SDQ13 left teeth 0.254 apart at 0.242 -- the plan's doing, not the
    fanout's). Only a neighbour within its bar counts: SDQS1's tooth 0.44 away is no reason to move"""
    nbr = [(tuple(LANE[m]['pts'][k_]), LANE[m]['lays'][k_], m) for m in M if m != n for k_ in (0, -1)]
    # the bar two JOINS (both off the grid) keep: a lane's, plus half a step for each
    nbr = [(q_, TW + CL + hw[n] + hw[m] + g) for q_, L_, m in nbr if L_ == layer]
    best = None
    for i in range(int(math.floor(p[0] / g)) - 2, int(math.ceil(p[0] / g)) + 3):
        for j in range(int(math.floor(p[1] / g)) - 2, int(math.ceil(p[1] / g)) + 3):
            v = np.array([i * g - p[0], j * g - p[1]])
            v = v if start else -v
            L = float(np.hypot(*v))
            out45 = L > 1e-9 and float(v @ np.array(e)) < L * math.cos(math.pi / 4) - 1e-9
            if out45 and (n in prs or float(v @ np.array(e)) < -1e-9):
                continue
            fold = L > 1e-9 and float(v @ np.array(way)) < -1e-9
            closer = any(math.hypot(i * g - q_[0], j * g - q_[1]) < min(bar_, math.hypot(p[0] - q_[0], p[1] - q_[1])) - 1e-9
                         for q_, bar_ in nbr)
            key_ = (not free(i, j), closer, fold, L)
            if best is None or key_ < best[0]:
                best = (key_, i, j)
    return best[1], best[2]


# ------------------------------------------------------------------ a pair's end connectors
class Straights:
    """many straights [(x0, y0, x1, y1)] (a point: both its ends there), asked which come within a length of a point: by arrays, and a hair more than those,
    so that who asks measures these alone, and as exactly as he likes. `wide`: how much farther each reaches, its half width"""

    def __init__(self, its, wide=0.0):
        P = np.array(its, float).reshape(-1, 4)
        self.a, self.d, self.wide = P[:, :2], P[:, 2:] - P[:, :2], np.asarray(wide, float) + 1e-6
        self.l2 = np.maximum((self.d * self.d).sum(1), 1e-18)

    def near(self, c, r):
        """the places of those within `r` of the point `c`, in their order"""
        w = np.array(c, float) - self.a
        w -= np.clip((w * self.d).sum(1) / self.l2, 0.0, 1.0)[:, None] * self.d
        return np.flatnonzero((w * w).sum(1) < np.square(r + self.wide)).tolist()


STATIC_NEAR = {}


def static_near(n, end):
    """other nets' copper near a pair's end: static_around its tips' midpoint"""
    tips = ctx.pair_ends[n][end]
    return static_around(_pairs.mid(tips[0], tips[1]), end_reach(tips) + 4 * bd.LANE_MIN)


def end_reach(tips):
    """how far from a pair's tips its end connector's pose is looked for: its end run and two pair pitches more (the
    shortest clear connector is taken)"""
    return _pairs.end_run(cfg, tips) + 2 * _pairs.pitch(TW)


STANDING = {}        # (static_around) the board's pads, segments, vias: each list, and its Straights


def static_around(m, R):
    """the board's copper within R of m, per net it is foreign to: (pads [(pad, layers, kind)], segments, vias) -- a
    leg or a barrel is measured against every one not of its own net, the pair's other leg's stub included"""
    key = (round(m[0] / g), round(m[1] / g), round(R / g))
    if key in STATIC_NEAR:
        return STATIC_NEAR[key]
    # (each by its NEAREST copper, not its centre or its ends: a crossover's barrels stand half a millimetre off its
    # anchor, and a pad whose centre lay just past R was never measured -- zynq K40's TX_D4 crossover via laid 0.05 mm
    # from R10.1, whose centre stood 1.13 mm out at R 1.04, and the lay refused the pair)
    near = lambda x, y, r=0.0: math.hypot(x - m[0], y - m[1]) - r < R
    if not STANDING:
        all_ = [pd for fp in ctx.pcb.footprints.values() for pd in fp.pads]
        STANDING.update(pads=(all_, Straights([(pd.global_x, pd.global_y) * 2 for pd in all_], [math.hypot(pd.size_x, pd.size_y) / 2 for pd in all_])),
                        segs=(ctx.base_segments, Straights([(s_.start_x, s_.start_y, s_.end_x, s_.end_y) for s_ in ctx.base_segments], [s_.width / 2 for s_ in ctx.base_segments])),
                        vias=(ctx.base_vias, Straights([(v_.x, v_.y) * 2 for v_ in ctx.base_vias], [v_.size / 2 for v_ in ctx.base_vias])))
    pads_, segs_, vias_ = ([its[i_] for i_ in at.near(m, R)] for its, at in (STANDING[k_] for k_ in ('pads', 'segs', 'vias')))
    pads = []
    for pd in pads_:
        if not near(pd.global_x, pd.global_y, math.hypot(pd.size_x, pd.size_y) / 2):
            continue
        if pd.pad_type == 'np_thru_hole':
            pads.append((pd, set(cfg.layers), 'hole'))
        elif (pd.drill and pd.drill > 0) or '*.Cu' in pd.layers:
            pads.append((pd, set(cfg.layers), 'pad'))
        else:
            pads.append((pd, {L_ for L_ in pd.layers if L_ in cfg.layers}, 'pad'))
    segs = [s_ for s_ in segs_
            if _pairs._pt_seg(m, (s_.start_x, s_.start_y), (s_.end_x, s_.end_y)) - s_.width / 2 < R]
    vias = [v_ for v_ in vias_ if near(v_.x, v_.y, v_.size / 2)]
    STATIC_NEAR[key] = (pads, segs, vias)
    return STATIC_NEAR[key]


VIA_HOLE = max(CL, board_rules.board_hole_clear(ctx.pcb))     # (...and a via's copper off its wall)


def leg_static_clear(pts, L, net, near):
    """a leg's track (`pts` on layer L, of `net`) clear of the board's fixed copper `near` (static_around's): what never changes -- a hole with no
    copper at the router's floor off its wall, a pad at its own clearance (board_rules.pad_off)"""
    pads, segs, vias = near
    bar = TW / 2 + CL
    step = g / 4
    samples = []
    for a_, b_ in zip(pts, pts[1:]):
        k = max(1, int(math.ceil(math.hypot(b_[0] - a_[0], b_[1] - a_[1]) / step)))
        samples += [(a_[0] + (b_[0] - a_[0]) * t / k, a_[1] + (b_[1] - a_[1]) * t / k) for t in range(k + 1)]
    S_ = np.array(samples)
    for pd, Ls, kind in pads:
        if pd.net_id == net or L not in Ls:
            continue
        if kind == 'hole':
            d = np.hypot(S_[:, 0] - pd.global_x, S_[:, 1] - pd.global_y) - (pd.drill or 0) / 2
        else:
            d = _pairs.pad_distance(*_pairs.into_pad(S_[:, 0] - pd.global_x, S_[:, 1] - pd.global_y, _pairs.pad_tilt(pd)),
                                    pd.size_x / 2, pd.size_y / 2, _pairs.pad_corner_radius(pd))
        if float(np.min(d)) < bar + board_rules.pad_off(ctx.pcb, pd, CL) + step / 2:
            return False
    for s_ in segs:
        if s_.net_id == net or s_.layer != L:
            continue
        if _pairs.poly_dist(pts, [(s_.start_x, s_.start_y), (s_.end_x, s_.end_y)]) < bar + s_.width / 2 - 1e-9:
            return False
    for v_ in vias:
        if v_.net_id != net and min(_pairs._pt_seg((v_.x, v_.y), a_, b_) for a_, b_ in zip(pts, pts[1:])) \
                < bar + v_.size / 2 - 1e-9:
            return False
    return True


def placed_near(c, r):
    """(LEGS, PLACED, PVIAS) -- the copper placed so far within r of the point c, leg_placed_clear's lists: a leg
    whose every point stands within d of c meets no copper farther than d and its bar from c"""
    near = lambda p_, q_: _pairs._pt_seg(c, p_, q_) < r
    out = []
    for name, its in (('legs', LEGS), ('placed', PLACED)):
        if name not in LAID or LAID[name][0] != its:
            LAID[name] = list(its), Straights([(*e_[2], *e_[3]) for e_ in its])
        out.append([e_ for i_ in LAID[name][1].near(c, r) for e_ in (its[i_],) if near(e_[2], e_[3])])
    return (*out, [e_ for e_ in PVIAS if math.hypot(e_[1] - c[0], e_[2] - c[1]) < r])


LAID = {}            # (placed_near) the copper placed as last asked of: the list, and its Straights


def leg_placed_clear(pts, L, n, near=None):
    """a leg's track clear of the copper placed so far (other lanes than n): all of it, or `near` (placed_near's)"""
    legs_, placed_, pvias_ = near if near is not None else (LEGS, PLACED, PVIAS)
    for (m_, L_, p_, q_) in legs_:
        if m_ != n and L_ == L and _pairs.poly_dist(pts, [p_, q_]) < TW + CL + g / 2 - 1e-9:
            return False
    for (m_, L_, p_, q_) in placed_:
        if m_ != n and m_ not in prs and L_ == L and _pairs.poly_dist(pts, [p_, q_]) < TW + CL - 1e-9:
            return False
    for (m_, bx_, by_) in pvias_:
        if m_ != n and min(_pairs._pt_seg((bx_, by_), a_, b_) for a_, b_ in zip(pts, pts[1:])) < VR + TW / 2 + CL - 1e-9:
            return False
    return True


def via_clear(x, y, net, n, near, placed=None):
    """a barrel of net at (x, y), laid as drawn, clear of every other net's copper on both layers -- pads as drawn,
    holes by their drill -- and of what is placed (a placed pair's legs off the grid by half a step): all of it, or
    `placed` (placed_near's)"""
    pads, segs, vias = near
    legs_, placed_, pvias_ = placed if placed is not None else (LEGS, PLACED, PVIAS)
    for pd, Ls, kind in pads:
        if pd.net_id == net:
            continue
        if kind == 'hole':
            # (its drill off the hole's at hole to hole, and its COPPER off the hole's wall at VIA_HOLE: the router's
            # #1038 keep-out, the board's copper-to-hole rule over the clearance)
            if math.hypot(x - pd.global_x, y - pd.global_y) < max(cfg.via_drill / 2 + h2h, VR + VIA_HOLE,
                                                                             VR + CL + board_rules.pad_more(pd, CL)) \
                    + (pd.drill or 0) / 2 - 1e-9:
                return False
            continue
        d = float(_pairs.pad_distance(*_pairs.into_pad(x - pd.global_x, y - pd.global_y, _pairs.pad_tilt(pd)),
                                      pd.size_x / 2, pd.size_y / 2, _pairs.pad_corner_radius(pd)))
        if d < VR + CL + board_rules.pad_more(pd, CL) - 1e-9:
            return False
    for s_ in segs:
        if s_.net_id != net and _pairs._pt_seg((x, y), (s_.start_x, s_.start_y), (s_.end_x, s_.end_y)) \
                < VR + s_.width / 2 + CL - 1e-9:
            return False
    for v_ in vias:
        if v_.net_id != net and math.hypot(x - v_.x, y - v_.y) < max(VR + v_.size / 2 + CL,
                                                                        cfg.via_drill / 2 + v_.drill / 2 + h2h) - 1e-9:
            return False
    for (m_, L_, p_, q_) in legs_:
        if m_ != n and _pairs._pt_seg((x, y), p_, q_) < VR + TW / 2 + CL + g / 2 - 1e-9:
            return False
    for (m_, L_, p_, q_) in placed_:
        if m_ != n and m_ not in prs and _pairs._pt_seg((x, y), p_, q_) < VR + TW / 2 + CL - 1e-9:
            return False
    for (m_, bx_, by_) in pvias_:
        if m_ != n and math.hypot(x - bx_, y - by_) < VVB - 1e-9:
            return False
    return True


def is_crossed(n):
    """an OPPOSITE-HANDS pair (pairs.opposite_hands): its legs must swap sides once, at a dive"""
    return _pairs.opposite_hands(ctx, n)


def crossover_at(n, V, d, hand0, L1, L2):
    """the pair's crossover at V on heading DIRS[d] (pairs.crossover: P or N diving first, the first clean), its legs
    and barrels clear of everything, or None"""
    pn, nn = prs[n]
    ids = {'P': ctx.byname[pn][0], 'N': ctx.byname[nn][0]}
    near = static_around(V, 4 * bd.LANE_MIN)
    # of the two that clear everything laid, the one whose barrels keep off the planned line of every PAIR not yet laid
    # (pair_conflict), and of those the one that leaves the singles not yet laid the most room: its barrels and legs as
    # far outside their bars from those lanes' smooth lines as they stand (a crossover's barrels are all on one side of
    # the pair -- put them where there is room for them)
    best = None
    for first in ('P', 'N'):
        c = _pairs.crossover(V, DIRS[d], hand0, HALF, cfg.via_size, VX[n], TW, CL, g, L1, L2, first=first,
                             floor=_pairs.handover_setback(cfg), drill=cfg.via_drill, h2h=h2h)
        if c is None:
            continue
        # (measured against the copper placed so far within its reach alone, as an end connector's legs are: every
        # point of its legs and every barrel lies within dmax of V, so copper farther than dmax and the widest bar from
        # it meets none of them -- placed_near. Against all of it, a bus's pair search spent 1290 s of 1540 here, its
        # crossovers each measured against every lane laid)
        dmax = max([math.hypot(p_[0] - V[0], p_[1] - V[1]) for v in c['legs'].values() for pts, _L in v for p_ in pts]
                   + [math.hypot(x - V[0], y - V[1]) for x, y, _k in c['vias']])
        pn_ = placed_near(V, dmax + max(TW + CL + g / 2, TW + CL, VR + TW / 2 + CL + g / 2, VVB) + 1e-6)
        if all(leg_static_clear(pts, L, ids[k], near) and leg_placed_clear(pts, L, n, pn_)
               for k, v in c['legs'].items() for pts, L in v) \
                and all(via_clear(x, y, ids[k], n, near, pn_) for x, y, k in c['vias']):
            c['first'] = first
            c['at'] = [V[0], V[1]]
            c['heading'] = list(DIRS[d])
            c['layers'] = [L1, L2]
            room = ((0 if pair_conflict(c, n) else 1), room_left(c))
            if best is None or room > best[0]:
                best = (room, c)
    return best[1] if best else None


XROOM = {}          # the lane being laid's window: its cells within a via's room of a single not yet laid (build)


def pair_conflict(c, n):
    """a crossover's barrel within a pair's via ring of a PAIR not yet laid -- its
    planned centreline: the pairs are snapped in turn on the lines the plan drew, so a barrel there is a pair lost (the
    zynq LVDS's RX_D2 crossover on RX_D5's line, 0.036 from it), where a single, polished round the pairs before its
    snap, goes round it (zKP K40 r1: RX_D0's barrels 0.095 from CTRL_OUT2's line, and CTRL_OUT2 laid). The side is
    changed for that alone; else the side the singles' room chose, as before -- moved for room alone, the singles
    polished round it differently and four failed. On a bus of pairs alone the singles' room is no measure at all: both
    sides tie and the first was laid, a crossover's barrels 0.2 mm from the next pair's planned line, and every sweep
    laid it there again and that pair never"""
    for x, y, _k in c['vias']:
        for m in M:
            if m == n or m not in prs or m in res['lanes'] or m in failed:
                continue                # (a pair that failed is tried again against the real copper, not its line)
            Pm = LANE[m]['pts']
            if m not in LINES:
                LINES[m] = Straights(np.hstack([Pm[:-1], Pm[1:]]))
            if any(_pairs._pt_seg((x, y), tuple(Pm[i_]), tuple(Pm[i_ + 1])) < RING_PAIR for i_ in LINES[m].near((x, y), RING_PAIR)):
                return True
    return False


LINES = {}           # (pair_conflict) {a pair: its planned line's Straights}


def room_left(c):
    """how many of a crossover's barrels stand clear of every single not yet laid (its smooth line, a via's room
    either side, on any layer): the lookup in the window's mask"""
    m, i0_, j0_ = XROOM.get('mask'), XROOM.get('i0', 0), XROOM.get('j0', 0)
    if m is None:
        return 0
    ok = 0
    for x, y, _k in c['vias']:
        i, j = int(round(x / g)) - i0_, int(round(y / g)) - j0_
        ok += int(not (0 <= i < m.shape[0] and 0 <= j < m.shape[1] and m[i, j]))
    return ok


def pair_end(n, end, W, esc, off):
    """lane n's end connectors at one end (0 its tooth, 1 its berth), the best of them asked for (end_poses.EndPoses): on
    the band's cells its layer leaves free, each heading walking into the lane"""
    tips = ctx.pair_ends[n][end]
    L = LANE[n]['lays'][0] if end == 0 else LANE[n]['lays'][-1]
    nets = [ctx.byname[nm][0] for nm in prs[n]]
    back, reach = _pairs.handover_setback(cfg), end_reach(tips)
    # (each candidate's legs and their clearance of the board's FIXED copper are the same every time the lane is laid --
    # its first try, its wide one, each sweep: kept, only the clearance of the copper placed since asked again, and of
    # that alone which stands within their reach: placed_near)
    fixed = static_near(n, end)
    near = placed_near(_pairs.mid(*tips), end_poses.farthest(tips, HALF, back, reach) + max(TW + CL + g / 2, VR + TW / 2 + CL) + 1e-6)
    return end_poses.EndPoses(tips, esc, L, np.argwhere(W['band'] & ~W['bad'][L]) + (W['i0'], W['j0']), g, HALF, TW + CL, back, reach, off,
                              lambda pts, leg: leg_static_clear(pts, L, nets[leg], fixed), lambda pts: leg_placed_clear(pts, L, n, near),
                              END_LEGS.setdefault((n, end, L, esc), {}))


END_LEGS = {}        # (lane, end, layer, escape) -> what its poses' legs are, the board's fixed copper round them (EndPoses.kept)
POSE_OFF = {}        # (lane, x, y): a pose's distance from the lane's smooth line (route's rank of the end connectors)


# ------------------------------------------------------------------ what is placed so far
PLACED = []          # (n, layer, P, Q)  lane centreline segments
LEGS = []            # (n, layer, P, Q)  a placed PAIR's two legs as the audit draws them (mitred at its corners)
PVIAS = []           # (n, x, y): every placed via's barrels (a pair's two)
EXACT = set()        # ...those laid AS DRAWN (a pair's end legs, its crossover's legs and barrels): no half step off grid
PDIVE = []           # (n, x, y): every placed PAIR dive's cells the pair router tests (its centre, and SPC cells either
                     # way along its arriving heading's integer perpendicular), where it will look for the dive


def lane_bar(n, m):
    return TW + CL + hw[n] + hw[m] + g / 2 * (OFFG[n] + OFFG[m])


class Cells:
    """THE CELLS OF A LANE'S WINDOW THAT ARE READ (`near`: its band and two steps more), by blocks of 8 a side in squares of 24, asked which of
    them lie near many straights at once. Each straight was asked of every cell in its box, and beside a lane that crosses the board run the
    others' long slants, whose boxes are half the board: more than half of the time a bus of 69 lanes took to come onto the grid. `own`: each
    cell's distance from the lane's own line"""

    AT_ONCE = 512           # (mark) blocks whose cells are asked at a time

    def __init__(self, near, xs, ys, own):
        rows, cols = -(-near.shape[0] // 8), -(-near.shape[1] // 8)
        blocks = lambda a, none: np.pad(a, ((0, 8 * rows - a.shape[0]), (0, 8 * cols - a.shape[1])), constant_values=none).reshape(rows, 8, cols, 8).swapaxes(1, 2)      # noqa: E731
        on = blocks(near, False)
        a, b = np.nonzero(on.any((2, 3)))
        o = np.lexsort((b // 3, a // 3))
        self.a, self.b = a[o], b[o]                                             # each block's row and column of blocks
        self.on, self.own = on[self.a, self.b], blocks(own, np.inf)[self.a, self.b]
        self.x0, self.y0 = xs[0], ys[0]
        self.x, self.y = (np.pad(v, (0, 8 * n - len(v)), mode='edge').reshape(n, 8) for v, n in ((xs, rows), (ys, cols)))
        self.x, self.y = self.x[self.a], self.y[self.b]
        lo, hi = np.stack([self.x[:, 0], self.y[:, 0]]), np.stack([self.x[:, 7], self.y[:, 7]])
        far = np.where(self.on, self.own, 0.0).max((1, 2))
        self.at = np.flatnonzero(np.diff(self.a // 3 * (cols // 3 + 1) + self.b // 3, prepend=-1))          # where a square's blocks begin
        self.n = np.diff(self.at, append=len(self.a))
        self.rings = []                                                             # (of the squares, of the blocks: the middle, the reach, the farthest from the lane's line)
        for at in (self.at, np.arange(len(self.a))):
            p, q = np.minimum.reduceat(lo, at, axis=1), np.maximum.reduceat(hi, at, axis=1)
            self.rings.append(((p + q) / 2, np.hypot(*(q - p)) / 2, np.maximum.reduceat(far, at)))

    def mark(self, arr, its, share=False, ox=0.0, oy=0.0):
        """marks in `arr` the cells whose point, moved by (ox, oy), lies within its bar of one of the straights `its`
        [(end, end, bar)] (a point: a straight with both ends there). `share`: the cells that stand nearer to it than
        the bar more than they stand from the lane's own line, in its box grown by the bar and the band -- the share of
        the lane it is of"""
        if not its or not len(self.a):
            return
        px, py, qx, qy, bar = np.array([(p_[0], p_[1], q_[0], q_[1], b_) for p_, q_, b_ in its], float).T
        vx, vy = qx - px, qy - py
        L2 = vx * vx + vy * vy
        L2[L2 <= 1e-18] = np.inf
        tx, ty = vx / L2, vy / L2
        t0 = px * tx + py * ty

        def off2(k, x, y):
            """how far the points (x, y) stand off the straights `k`, squared"""
            t = np.minimum(np.maximum(x * tx[k] + (y * ty[k] - t0[k]), 0.0), 1.0)
            dx, dy = x - px[k] - t * vx[k], y - py[k] - t * vy[k]
            return dx * dx + dy * dy
        # which straight can reach into which square, into which of its blocks; then those blocks' cells
        reach = lambda k, at, ring: off2(k, ring[0][0][at] + ox, ring[0][1][at] + oy) <= np.square(bar[k] + ring[1][at] + (ring[2][at] if share else 0.0) + 2 * EPS)     # noqa: E731
        k, sq = np.nonzero(reach(np.arange(len(its))[:, None], np.arange(len(self.at)), self.rings[0]))
        m = self.n[sq]
        k, blk = np.repeat(k, m), np.arange(m.sum()) + np.repeat(self.at[sq] - (np.cumsum(m) - m), m)
        ok = reach(k, blk, self.rings[1])
        k, blk = k[ok], blk[ok]
        o = np.argsort(blk, kind='stable')
        k, blk = k[o], blk[o]
        if share:
            r_ = bar + BAND
            i0, i1 = np.floor((np.minimum(px, qx) - r_ - ox - self.x0) / g), np.ceil((np.maximum(px, qx) + r_ - ox - self.x0) / g)
            j0, j1 = np.floor((np.minimum(py, qy) - r_ - oy - self.y0) / g), np.ceil((np.maximum(py, qy) + r_ - oy - self.y0) / g)
        for c in range(0, len(k), self.AT_ONCE):
            kk, b = k[c:c + self.AT_ONCE, None, None], blk[c:c + self.AT_ONCE]
            x, y = self.x[b][:, :, None] + ox, self.y[b][:, None, :] + oy
            d2 = off2(kk, x, y)
            lim = self.own[b] + (bar[kk] - EPS) if share else bar[kk] + EPS
            l2 = lim * lim
            hit, may = d2 < l2 * (1 - 1e-9), d2 < l2 * (1 + 1e-9)
            if np.count_nonzero(hit) != np.count_nonzero(may):          # (within a hair of it: the distance itself)
                q, u, v = np.nonzero(hit != may)
                K, X, Y = kk[q, 0, 0], x[q, u, 0], y[q, 0, v]
                t = np.clip(((X - px[K]) * vx[K] + (Y - py[K]) * vy[K]) / L2[K], 0.0, 1.0)
                d = np.hypot(X - (px[K] + t * vx[K]), Y - (py[K] + t * vy[K]))
                hit[q, u, v] = d - self.own[b[q], u, v] < bar[K] - EPS if share else d < lim[q, 0, 0]
            if share:
                hit &= lim > 0
                i, j = 8 * self.a[b][:, None] + np.arange(8), 8 * self.b[b][:, None] + np.arange(8)
                K = kk[:, 0]
                hit &= ((i0[K] <= i) & (i <= i1[K]))[:, :, None] & ((j0[K] <= j) & (j <= j1[K]))[:, None, :]
            first = np.flatnonzero(np.diff(b, prepend=-1))
            q, u, v = np.nonzero(np.logical_or.reduceat(hit, first) & self.on[b[first]])
            q = b[first][q]
            arr[8 * self.a[q] + u, 8 * self.b[q] + v] = True


def build(n, neck=False):
    """lane n's search window: band cells, their distance from the smooth line and arc position, the forbidden
    cells per layer for its centre, the cells where its via clears, the soft price of lanes not yet placed"""
    P = LANE[n]['pts']
    x0, y0 = P.min(axis=0) - BAND - g
    x1, y1 = P.max(axis=0) + BAND + g
    i0, j0 = int(math.floor(x0 / g)), int(math.floor(y0 / g))
    i1, j1 = int(math.ceil(x1 / g)), int(math.ceil(y1 / g))
    xs, ys = np.arange(i0, i1 + 1) * g, np.arange(j0, j1 + 1) * g
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    # distance to the smooth line and arc position of the nearest point
    dist = np.full(X.shape, np.inf)
    arc = np.zeros(X.shape)
    # a pair: how far it may stand from its line before the steep price -- half the smallest staircase the router
    # lays along the nearest segment's heading, and a grid step
    tol = np.zeros(X.shape) if n in prs else None
    lo_x, lo_y = xs[0], ys[0]

    def window(bb, rch, ox=0.0, oy=0.0):
        """index ranges of the cells whose point (x + ox, y + oy) lies within rch of the box bb, or None"""
        a0 = max(0, int(math.floor((bb[0] - rch - ox - lo_x) / g))); a1 = min(len(xs) - 1, int(math.ceil((bb[2] + rch - ox - lo_x) / g)))
        b0 = max(0, int(math.floor((bb[1] - rch - oy - lo_y) / g))); b1 = min(len(ys) - 1, int(math.ceil((bb[3] + rch - oy - lo_y) / g)))
        return None if a1 < a0 or b1 < b0 else (slice(a0, a1 + 1), slice(b0, b1 + 1))
    # each segment measured only on the cells within the band (and two steps) of its box: a cell farther off is
    # farther from it than the band, so it is not the cell's nearest wherever the cell is in the band, and outside
    # the band nothing is read (the search keeps to it, a terminal's join is within three steps of the line). The
    # whole window per segment was 25 s of a 47 s snap
    s0 = 0.0
    R_ = BAND + 2 * g
    for a_, b_ in zip(P, P[1:]):
        L_ = float(np.hypot(*(b_ - a_)))
        w = window((min(a_[0], b_[0]), min(a_[1], b_[1]), max(a_[0], b_[0]), max(a_[1], b_[1])), R_)
        if w is not None:
            Xw, Yw = X[w], Y[w]
            d_ = seg_pts_dist(a_, b_, Xw, Yw)
            t_ = np.clip(((Xw - a_[0]) * (b_[0] - a_[0]) + (Yw - a_[1]) * (b_[1] - a_[1])) / max(L_ * L_, 1e-18), 0, 1)
            dw, aw = dist[w], arc[w]
            better = d_ < dw
            dw[better] = d_[better]
            aw[better] = s0 + t_[better] * L_
            if tol is not None:
                tol[w][better] = _pairs.stair_spread(cfg, b_[0] - a_[0], b_[1] - a_[1]) / 2 + g
        s0 += L_
    band = dist <= BAND
    near = Cells(dist <= R_, xs, ys, dist)
    bad = {L: np.zeros(X.shape, bool) for L in cfg.layers}

    def mark(arr, bb, bar, dfun, ox=0.0, oy=0.0):
        """the cells whose point (x + ox, y + oy) lies within bar of the copper dfun measures (inside the box bb)"""
        w = window(bb, bar, ox, oy)
        if w is not None:
            arr[w] |= dfun(X[w] + ox, Y[w] + oy) < bar + EPS

    seg_d = lambda p_, q_: (lambda Xs, Ys: seg_pts_dist(p_, q_, Xs, Ys))
    pt_d = lambda x_, y_: (lambda Xs, Ys: np.hypot(Xs - x_, Ys - y_))
    box = lambda p_, q_: (min(p_[0], q_[0]), min(p_[1], q_[1]), max(p_[0], q_[0]), max(p_[1], q_[1]))
    # the board's fixed copper: the router's own base map (static_masks)
    st_trk, st_via = static_masks(n, i0, j0, band)
    if neck and n not in prs:
        # (a single refused at its width) its first and last FACE_ROOM of line read at the neck's width: a berth whose
        # exit stands within a lane's bar of another part's pad -- a pull resistor 0.16 mm past the face, on the stub's
        # row -- left the snap no path into it at the full width, and the held plan dropped a lane the lay could lay
        import whole_solve as _ws
        st_fan, _sv = static_masks(n, i0, j0, band, width=NECK_W)
        near_ = band & ((arc < _ws.FACE_ROOM) | (arc > s0 - _ws.FACE_ROOM))
        st_trk = {L_: np.where(near_, st_fan[L_], a_) for L_, a_ in st_trk.items()}
    for L in bad:
        bad[L] |= st_trk[L]
    DBG_ = n in (awx_settings.get('SNAP_DEBUG') or '').split(',') or awx_settings.get('SNAP_DEBUG') == '*'
    stages_ = []
    snap_ = (lambda tag_: stages_.append((tag_, {L_: a_.copy() for L_, a_ in bad.items()}))) if DBG_ else (lambda tag_: None)
    snap_('static')
    if n in prs:
        # the board's static copper round a pair's window, the pair's own nets aside: its legs and its barrels are
        # measured against it as the audit measures them (plan_audit.check_static, check_dives)
        own_n = {ctx.byname[n][0]} | {ctx.byname[leg][0] for leg in prs[n] if leg in ctx.byname}
        big = max([max(pd.size_x, pd.size_y) for fp in ctx.pcb.footprints.values() for pd in fp.pads] or [0.0])
        SNEAR = static_around(((xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2),
                              math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]) / 2 + big + VX[n] + 2 * VR + CL + g)
        # each LEG against it on the leg's layer, as the audit bars a leg off the grid (a track's half, the clearance
        # and half a step), from the centreline cell at the legs' reach at the snap's 45-degree corners: the router's
        # pair map leaves them at a track's half and the clearance on a straight, a hair inside it at a corner
        leg_bar = HALF_SNAP + TW / 2 + CL + g / 2
        pads_, segs_, vias_ = SNEAR
        for L in bad:
            for pd, Ls_, kind in pads_:
                if pd.net_id in own_n or L not in Ls_:
                    continue
                gx, gy, more_ = pd.global_x, pd.global_y, board_rules.pad_off(ctx.pcb, pd, CL)
                if kind == 'hole':
                    mark(bad[L], (gx, gy, gx, gy), leg_bar + (pd.drill or 0) / 2 + more_, pt_d(gx, gy))
                    continue
                hx, hy, cr, tl_ = pd.size_x / 2, pd.size_y / 2, _pairs.pad_corner_radius(pd), _pairs.pad_tilt(pd)
                ex_, ey_ = _pairs.pad_extent(hx, hy, tl_, cr)
                mark(bad[L], (gx - ex_, gy - ey_, gx + ex_, gy + ey_), leg_bar + more_,
                     (lambda gx, gy, hx, hy, cr, tl_: lambda Xs, Ys: _pairs.pad_distance(
                         *_pairs.into_pad(Xs - gx, Ys - gy, tl_), hx, hy, cr))(gx, gy, hx, hy, cr, tl_))
            near.mark(bad[L], [((s_.start_x, s_.start_y), (s_.end_x, s_.end_y), leg_bar + s_.width / 2) for s_ in segs_ if s_.net_id not in own_n and s_.layer == L]
                      + [((v_.x, v_.y),) * 2 + (leg_bar + v_.size / 2,) for v_ in vias_ if v_.net_id not in own_n])
    snap_('static legs')
    # placed copper: a single lane's centreline; a pair's two LEGS (its corners' mitres are wider than its pitch); every
    # placed via as its barrels (a pair's two, across the way it arrived)
    placed = [(e_[0], e_[1], e_[2], e_[3], hw[e_[0]], OFFG[e_[0]]) for e_ in PLACED if e_[0] not in prs] + \
             [(e_[0], e_[1], e_[2], e_[3], 0.0, 0 if e_ in EXACT else 1) for e_ in LEGS]
    for L in bad:
        near.mark(bad[L], [(p_, q_, TW + CL + hw[n] + hm + g / 2 * (OFFG[n] + om)) for (_m, L_, p_, q_, hm, om) in placed if L_ == L])
    # a placed via keeps n's track cells out of its RING, about its own centre (pairs.via_ring); a pair's centreline by
    # the pair's -- the flat clearance left 0.300 where the router blocks to 0.306 (8 singles refused) and 0.450 where it
    # blocks a pair to 0.456 (SDQS0 behind SDQ4's via)
    snap_('placed')
    if PV is not None:
        # (two kinds of nets spaced pair by pair: the placed lanes and the board's static tracks of another kind a
        # rule keeps farther off n, outside the ball fields' boxes)
        outside = np.ones(X.shape, bool)
        for bx0, by0, bx1, by1 in FIELD_BOXES:
            outside &= ~((X >= bx0) & (X <= bx1) & (Y >= by0) & (Y <= by1))

        def mark_out(arr, bb, bar, dfun):
            w = window(bb, bar)
            if w is not None:
                arr[w] |= (dfun(X[w], Y[w]) < bar + EPS) & outside[w]
        for (m, L, p_, q_, hm, om) in placed:
            d_ = pair_delta(OWN[n], OWN[m])
            if d_ > 0:
                mark_out(bad[L], box(p_, q_), TW + CL + hw[n] + hm + g / 2 * (OFFG[n] + om) + d_, seg_d(p_, q_))
        wx0, wy0, wx1, wy1 = xs[0], ys[0], xs[-1], ys[-1]
        for s_ in ctx.pcb.segments:
            if s_.net_id in OWN[n] or s_.layer not in bad or max(s_.start_x, s_.end_x) < wx0 - 2 \
                    or min(s_.start_x, s_.end_x) > wx1 + 2 or max(s_.start_y, s_.end_y) < wy0 - 2 \
                    or min(s_.start_y, s_.end_y) > wy1 + 2:
                continue
            d_ = pair_delta(OWN[n], (s_.net_id,))
            if d_ > 0:
                p_, q_ = (s_.start_x, s_.start_y), (s_.end_x, s_.end_y)
                mark_out(bad[s_.layer], box(p_, q_), TW / 2 + s_.width / 2 + CL + hw[n] + g / 2 + d_, seg_d(p_, q_))
        snap_('pairs')
    ring_n = RING_PAIR if n in prs else RING
    # ...and a lane keeps its track off the cells the pair router TESTS a placed pair's dive at (the dive's centre and
    # SPC cells either side across its heading), on every layer, as that test prices a line: a via's half, a track's
    # half, the clearance and the pair's extra half pitch -- the barrels as drawn were kept clear and the router, which
    # looks further out, refused the dive (K51 SDQS1: SDQ0's B line 0.400 from a tested cell where it asks 0.427). A
    # pair by its legs, its own half pitch off its centreline: a pair laid after another's dive left its leg 0.485 from
    # a tested cell where the router asks 0.535, and the dive was refused
    rings = [((tx_, ty_), (tx_, ty_), VR + TW / 2 + CL + HALF + hw[n] + g / 2 * (1 + OFFG[n])) for (m, tx_, ty_) in PDIVE if m != n]
    for (m, bx_, by_) in PVIAS:
        rings.append(((bx_, by_), (bx_, by_), ring_n))
    for L in bad:
        near.mark(bad[L], rings)
    # the lanes not yet placed keep their SHARE of every gap: a cell is n's only where its distance to the neighbour's
    # smooth line exceeds its distance to n's own by the bar (the smooth plan stands its lines a bar and a grid step
    # apart, so each share holds at least one grid row). Left to a soft price, SDQ6 and SDQ7 drifted to 0.225 of
    # SDQ3's line and left it a channel only its exact slanted line fits
    snap_('placed vias')
    unplaced = [m for m in M if m != n and m not in res['lanes'] and (m in prs or not PAIRS_ONLY) and m not in UNSHARED]
    # ...and where the pairs are laid before the singles, a pair's VIA SITES keep the singles' planned lines too, while
    # it can (SINGLES_ROOM): a dive set into a single's row leaves that single no way past it, where the pair's legs
    # beside the row only cost it a jog
    unplaced_v = unplaced + ([m for m in M if m != n and m not in res['lanes'] and m not in prs]
                             if PAIRS_ONLY and SINGLES_ROOM[0] else [])
    for L in bad:
        near.mark(bad[L], [(p_, q_, lane_bar(n, m)) for m in unplaced for p_, q_, L_ in zip(LANE[m]['pts'], LANE[m]['pts'][1:], LANE[m]['lays']) if L_ == L]
                  + [(b_, b_, ring_n + g / 2 * OFFG[m]) for m in unplaced for b_ in LANE[m]['barrels']], share=True)

    def vfield(ox, oy):
        """the cells where a barrel of n's via at (x + ox, y + oy) does not clear the lanes: placed copper and
        barrels, and the unplaced lanes' shares (a via is wider than its track, and one slid along the line
        out of the room the plan gave it takes the neighbour's row: SDQ14's via, 0.053 on, closed SDQ12)"""
        vb = np.zeros(X.shape, bool)
        # a via stands outside the RING of every other lane's track (pairs.via_ring about its own centre: the single's
        # round a single's line, the pair's round a pair's centreline) -- whichever routes later meets it that way;
        # a placed piece OFF the grid (a join onto an off-grid terminal) half a step more, as the audit bars it
        its = [(p_, q_, (RING_PAIR if m in prs else RING) + (0 if on_grid(p_, q_) else g / 2)) for (m, _L, p_, q_) in PLACED]
        # ...and a placed pair's COPPER, each leg a track (its body's legs, its end legs, its crossover's): where its
        # tips stand wider than its pitch its end legs leave its centreline's ring, and the router keeps a via a
        # track's ring from them -- the audit's bar, which read the centreline alone, left them a track's bar
        its += [(p_, q_, RING + (0 if on_grid(p_, q_) else g / 2)) for (_m, _L, p_, q_) in LEGS]
        its += [((bx_, by_), (bx_, by_), VVB + g / 2 * (OFFG[n] + (0 if (m, bx_, by_) in EXACT else OFFG[m]))) for (m, bx_, by_) in PVIAS]
        # ...and a via off the cells the pair router tests a placed pair's dive at, as it prices a via there (a pair's
        # barrels too)
        its += [((tx_, ty_), (tx_, ty_), 2 * VR + CL + g / 2) for (m, tx_, ty_) in PDIVE if m != n]
        near.mark(vb, its, False, ox, oy)
        near.mark(vb, [(p_, q_, RING_PAIR if m in prs else RING) for m in unplaced_v for p_, q_ in zip(LANE[m]['pts'], LANE[m]['pts'][1:])]
                  + [(b_, b_, VVB + g / 2 * (OFFG[n] + OFFG[m])) for m in unplaced_v for b_ in LANE[m]['barrels']], True, ox, oy)
        return vb

    def pfield(ox, oy):
        """the pair router's own test of a dive against the other lanes, at one of the three cells it checks (the
        centre, and SPC cells either way along the heading's integer perpendicular): on the pair's map, where every
        other lane is its reservation -- a line a track wide (a pair's two legs), a via at each of its via sites (a
        pair's dive as one) -- a via cell is blocked within a via's half, a track's half, the clearance and the pair's
        extra (half its pitch) of a line, and within a via and the clearance of a via site. The barrels' own field
        (vfield) keeps the other lanes off the barrels where they stand; this keeps the barrels off the lanes where
        the router looks for them (SDQS0's dive, 0.354 from SDQ12's line where the router asks 0.430)"""
        pb = np.zeros(X.shape, bool)
        R_LINE = VR + TW / 2 + CL + HALF
        R_VIA = 2 * VR + CL
        near.mark(pb, [(p_, q_, R_LINE) for (m, _L, p_, q_) in PLACED if m not in prs] + [(p_, q_, R_LINE) for (_m, _L, p_, q_) in LEGS]
                  + [(v_, v_, R_VIA + math.hypot(v_[0] - round(v_[0] / g) * g, v_[1] - round(v_[1] / g) * g)) for l_ in res['lanes'].values() for v_ in l_['vias']], False, ox, oy)
        near.mark(pb, [(p_, q_, R_LINE + hw[m] + g / 2 * OFFG[m]) for m in unplaced_v for p_, q_ in zip(LANE[m]['pts'], LANE[m]['pts'][1:])]
                  + [(v_, v_, R_VIA + g / 2) for m in unplaced_v for v_ in LANE[m]['vias']], True, ox, oy)
        return pb
    if n in prs:
        # a pair dives as two barrels across the way it ARRIVES (as the audit draws them): one field per axis; and
        # the pair router checks its centre and SPC cells either way across that heading (pfield)
        # each BARREL against the board's static copper as the audit bars it (plan_audit.check_dives): the router's
        # via map tests the dive at its centre and the cells either side, inboard of the barrels (on an axis heading
        # 0.056 inside them) -- a pad's copper as drawn, a stub's, at a via, the clearance and the half step a barrel
        # off the grid takes; another via by the via-to-via rule; a hole by its drill. Not the pair's own nets
        need_s = VR + CL + g / 2

        def sfield(ox, oy):
            sb = np.zeros(X.shape, bool)
            pads_, segs_, vias_ = SNEAR
            for pd, _Ls, kind in pads_:
                if pd.net_id in own_n:
                    continue
                gx, gy = pd.global_x, pd.global_y
                if kind == 'hole':
                    mark(sb, (gx, gy, gx, gy), max(cfg.via_drill / 2 + h2h, VR + VIA_HOLE) + (pd.drill or 0) / 2,
                         pt_d(gx, gy), ox, oy)
                    continue
                hx, hy, cr, tl_ = pd.size_x / 2, pd.size_y / 2, _pairs.pad_corner_radius(pd), _pairs.pad_tilt(pd)
                ex_, ey_ = _pairs.pad_extent(hx, hy, tl_, cr)
                mark(sb, (gx - ex_, gy - ey_, gx + ex_, gy + ey_), need_s,
                     (lambda gx, gy, hx, hy, cr, tl_: lambda Xs, Ys: _pairs.pad_distance(
                         *_pairs.into_pad(Xs - gx, Ys - gy, tl_), hx, hy, cr))(gx, gy, hx, hy, cr, tl_), ox, oy)
            near.mark(sb, [((s_.start_x, s_.start_y), (s_.end_x, s_.end_y), need_s + s_.width / 2) for s_ in segs_ if s_.net_id not in own_n]
                      + [((v_.x, v_.y), (v_.x, v_.y), max(VR + v_.size / 2 + CL, cfg.via_drill / 2 + v_.drill / 2 + h2h) + g / 2) for v_ in vias_ if v_.net_id not in own_n], False, ox, oy)
            return sb
        vbad = []
        P0 = pfield(0.0, 0.0)
        for a in range(4):
            ux, uy = -DIRS[a][1], DIRS[a][0]
            ul = math.hypot(ux, uy)
            ox, oy = VX[n] * ux / ul, VX[n] * uy / ul
            px, py = ux * SPC * g, uy * SPC * g
            vbad.append(vfield(ox, oy) | vfield(-ox, -oy) | st_via[a] | P0 | pfield(px, py) | pfield(-px, -py)
                        | sfield(ox, oy) | sfield(-ox, -oy))
    else:
        vbad = [vfield(0.0, 0.0) | st_via[0]] * 4
    # (a pair's window: the cells within a via's room of a single not yet laid, where a crossover's barrels would take
    # that single's line -- crossover_at puts its barrels on the side clear of them)
    xroom = None
    if n in prs:
        xroom = np.zeros(X.shape, dtype=bool)
        for m in [m for m in M if m not in prs and m not in res['lanes']]:
            Pm = LANE[m]['pts']
            for p_, q_ in zip(Pm, Pm[1:]):
                mark(xroom, box(p_, q_), RING + g, seg_d(p_, q_))       # the router's via ring and the audit's step
    # a PAIR laid before the singles goes where it needs to -- the singles are fitted round it -- but a single's SHARE
    # of a gap (as the singles' own snap keeps it) costs it its length again: it takes a single's room where its turns
    # and dives need it, not where the cost happened to be flat (K15: SDQS0 strayed most of a lane pitch into SDQ0's
    # room beside SDQM0's berth stub, and SDQ0 could not be fitted there)
    soft = None
    if n in prs and PAIRS_ONLY:
        soft = {L: np.zeros(X.shape, bool) for L in bad}
        singles = [m for m in M if m != n and m not in prs and m not in res['lanes']]
        for L in soft:
            lines = [(p_, q_, lane_bar(n, m)) for m in singles for p_, q_, L_ in zip(LANE[m]['pts'], LANE[m]['pts'][1:], LANE[m]['lays']) if L_ == L]
            # ...and its planned vias on EVERY layer, as a via ring holds a pair's centreline off them: a barrel
            # spans the board, and a share on its line's layers alone left a pair on a third free to lean on it
            # (K32: TX_D1 laid on In1 0.07 nearer CTRL_OUT4's F-to-In2 via than the plan, and CTRL_OUT4 had no path)
            rings = [(b_, b_, ring_n) for m in singles for b_ in LANE[m]['barrels']]
            near.mark(soft[L], lines + rings, share=True)
            # ...and near a place a single was short of room round the pairs laid before, its smooth line's room is the
            # pair's to keep off, hard: the room it had in the smooth plan (a pair's staircase riser stood by a part's
            # corner, and the single between them had 0.17 where it needs 0.18), and the room of its vias there on every
            # layer (a share alone was a price the pair paid again)
            near.mark(bad[L], [(p_, q_, b_) for p_, q_, b_ in lines + rings if KEEP and min(math.hypot(kx - c_[0], ky - c_[1]) for (kx, ky) in KEEP for c_ in (p_, q_))
                               < 3 * bd.LANE_MIN + math.hypot(q_[0] - p_[0], q_[1] - p_[1])])
    snap_('shares')
    return dict(i0=i0, j0=j0, xs=xs, ys=ys, dist=dist, arc=arc, band=band, bad=bad, vbad=vbad, xroom=xroom, soft=soft,
                tol=tol, stages=stages_)


def debug_map(n, W, at, lays_, R=0.35):
    """(SNAP_DEBUG=lane) the cells round `at` on each of the lane's layers: ' ' outside its band, '.' free, else the
    first stage of build() that blocked the cell -- s static copper, l a pair's legs off static copper, p placed lanes,
    v placed vias and dives, h the shares of the lanes not yet placed; '*' the stuck point"""
    i0_, j0_, band_ = W['i0'], W['j0'], W['band']
    ci, cj = int(round(at[0] / g)) - i0_, int(round(at[1] / g)) - j0_
    r_ = int(round(R / g))
    code = {'static': 's', 'static legs': 'l', 'placed': 'p', 'placed vias': 'v', 'shares': 'h'}
    for L in dict.fromkeys(lays_):
        tally = collections.Counter()
        for jj in range(max(0, cj - r_), min(band_.shape[1], cj + r_ + 1)):
            for ii in range(max(0, ci - r_), min(band_.shape[0], ci + r_ + 1)):
                if not band_[ii, jj] or (ii - ci) ** 2 + (jj - cj) ** 2 > r_ * r_:
                    continue
                ch = '.'
                for tag_, m_ in W['stages']:
                    if m_[L][ii, jj]:
                        ch = code.get(tag_, '?')
                        break
                tally[ch] += 1
        print(f'  SNAPSUM {n} {L} at ({at[0]:.2f},{at[1]:.2f}): ' + ' '.join(f'{k}={v}' for k, v in sorted(tally.items())),
              file=sys.stderr)
        if (awx_settings.get('SNAP_DEBUG') or '') == '*':
            continue                    # (every lane: the summary alone)
        print(f'  SNAPDBG {n} {L} round ({at[0]:.2f},{at[1]:.2f}), x across, y down, {g} mm a cell:', file=sys.stderr)
        for jj in range(cj - r_, cj + r_ + 1):
            row = ''
            for ii in range(ci - r_, ci + r_ + 1):
                if not (0 <= ii < band_.shape[0] and 0 <= jj < band_.shape[1]):
                    row += '#'
                    continue
                if (ii, jj) == (ci, cj):
                    row += '*'
                    continue
                if not band_[ii, jj]:
                    row += ' '
                    continue
                ch = '.'
                for tag_, m_ in W['stages']:
                    if m_[L][ii, jj]:
                        ch = code.get(tag_, '?')
                        break
                row += ch
            print('   ' + row, file=sys.stderr)


def via_arcs(n):
    """the arc position of each of the plan's vias along its smooth line"""
    P = LANE[n]['pts']
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    out = []
    for vp in LANE[n]['vias']:
        k = int(np.argmin(np.hypot(P[:, 0] - vp[0], P[:, 1] - vp[1])))
        out.append(float(s[k]))
    return out, float(s[-1])


def route(n, strict=True, wide=False):
    """_route at the lane's width, and -- a single it refuses, where the fab escalation may narrow a track (NECK_W) --
    again with its end stretches read at that narrower width"""
    r_ = _route(n, strict, wide)
    if r_[0] is None and NECK_W is not None and n not in prs:
        r2_ = _route(n, strict, wide, neck=True)
        if r2_[0] is not None:
            print(f'  {n} laid with its end stretches at {NECK_W:g} mm (refused at {TW:g}: {str(r_[1])[:90]})')
            return r2_
    return r_


def _route(n, strict=True, wide=False, neck=False):
    """A* over (cell, direction, vias taken): the lane's octilinear grid path, or None. strict: every move within a
    track width of an end runs within 90 degrees of its stub's own way. wide: each layer change within RVIA_WIDE of the
    plan's via, not RVIA, and each layer's run as much farther along the lane -- the last try of a lane whose changes
    find no room within RVIA"""
    rvia = RVIA_WIDE if wide else RVIA
    W = build(n, neck=neck)
    XROOM.clear()
    XROOM.update(mask=W.get('xroom'), i0=W['i0'], j0=W['j0'])
    i0, j0, band, bad, vbad, dist, arc = W['i0'], W['j0'], W['band'], W['bad'], W['vbad'], W['dist'], W['arc']
    NI, NJ = band.shape
    a_out, a_in = end_dirs(n)
    P = LANE[n]['pts']
    L_s, L_e = LANE[n]['lays'][0], LANE[n]['lays'][-1]
    # a terminal's grid point is free where an on-grid track fits and the JOIN onto the terminal clears every placed
    # barrel by the audit's bar: the ring, the barrel's own offset, and half a step for the join, off the grid
    ring_n = RING_PAIR if n in prs else RING

    OB = [(bx_, by_) for (m_, bx_, by_) in PVIAS if m_ != n]
    OBX, OBY = np.array([b_[0] for b_ in OB], float), np.array([b_[1] for b_ in OB], float)
    OBAR = np.array([ring_n + math.hypot(bx_ - round(bx_ / g) * g, by_ - round(by_ / g) * g) + g / 2 - 1e-9
                     for bx_, by_ in OB], float)

    def join_clear(t_, i, j):
        c_ = (i * g, j * g)
        if on_grid(t_, c_) or not OB:
            return True
        return bool(np.all(seg_pts_dist(t_, c_, OBX, OBY) >= OBAR))
    free_ = lambda L_, t_: (lambda i, j: 0 <= i - i0 < NI and 0 <= j - j0 < NJ and not bad[L_][i - i0, j - j0]
                            and join_clear(t_, i, j))
    s_ = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    w0 = P[min(int(np.searchsorted(s_, W_SCALE)), len(P) - 1)] - P[0]            # the lane's own way at each end,
    w1 = P[-1] - P[max(int(np.searchsorted(s_, s_[-1] - W_SCALE)) - 1, 0)]      # over the audit's scale for a turn
    # a SINGLE starts and ends where the ROUTER does -- the grid point nearest its terminal (connect; the audit grades
    # the same join, plan_audit's pieces: terminal, that point, the plan's next) -- wherever a track fits there: a
    # grid point of the snap's own choosing was a start the router never made (K51 SA5: planned from the cell east of
    # its tooth, laid from the one 7 um west of it, 0.230 from SA2's diagonal where the bar is 0.232, and SA2 refused)
    rS = (int(round(P[0][0] / g)), int(round(P[0][1] / g)))
    rE = (int(round(P[-1][0] / g)), int(round(P[-1][1] / g)))
    fS, fE = free_(L_s, tuple(P[0])), free_(L_e, tuple(P[-1]))
    si, sj = rS if n not in prs and fS(*rS) else term_cell(tuple(P[0]), a_out, w0, True, n, L_s, fS)
    ei, ej = rE if n not in prs and fE(*rE) else term_cell(tuple(P[-1]), a_in, w1, False, n, L_e, fE)
    d0, dN = dir_index(a_out), dir_index(a_in)
    lays = list(LANE[n]['runs'])
    K = len(LANE[n]['vias'])
    varc, total = via_arcs(n)
    reach = 3 * bd.LANE_MIN + (rvia - RVIA)
    gate = [(-math.inf if k == 0 else varc[k - 1] - reach,
             math.inf if k == K else varc[k] + reach) for k in range(K + 1)]
    vpts = LANE[n]['vias']
    no90 = n in prs
    ok = lambda i, j: 0 <= i < NI and 0 <= j < NJ
    S = (si - i0, sj - j0)
    E = (ei - i0, ej - j0)
    if not (ok(*S) and ok(*E)):
        return None, 'terminal outside the window'
    jS = ((S[0] + i0) * g - P[0][0], (S[1] + j0) * g - P[0][1])           # the join out of the tooth
    jE = (P[-1][0] - (E[0] + i0) * g, P[-1][1] - (E[1] + j0) * g)         # the join into the berth
    # (a join within the grid's own rounding -- the router's, from the terminal to its nearest grid point -- is no way
    # of the lane's: the stub's way stands for it, whichever side of the terminal that point fell)
    if math.hypot(*jS) <= g / math.sqrt(2) + 1e-9:
        jS = a_out
    if math.hypot(*jE) <= g / math.sqrt(2) + 1e-9:
        jE = a_in
    # a PAIR moves as the pair router does (pose_router.rs), its two counters in the state: straight steps still owed
    # and straight steps taken. After a 45-degree turn RT straight steps before the next (its turning radius); a via
    # only with none owed and ST taken, and ST owed after it; one heading through the via. A single owes nothing.
    ST = _pairs.via_straight_steps(cfg) if no90 else 0
    CAP = max(ST, _pairs.pose_probe_steps(cfg)) if no90 else 0     # the straight count's ceiling: the most any rule asks
    RT = _pairs.turn_straight_steps(cfg) if no90 else 0
    # an OPPOSITE-HANDS pair (P on one side of its travel at its tooth, the other at its berth) swaps its legs at its
    # dive with a CROSSOVER (pairs.crossover), laid as drawn: its dive only where the crossover clears everything, and
    # straight on its heading from the pair router's probe before the crossover's entry pose to the probe after its
    # exit pose (the pair router routes up to the one and on from the other)
    cross = no90 and is_crossed(n)
    XO = {}
    if cross:
        hand0 = _pairs.hand(ctx.tooth_dir.get(n), *ctx.pair_ends[n][0])
        PR = _pairs.pose_probe_steps(cfg)

        def xo(i, j, d):
            key = (i, j, d)
            if key not in XO:
                # (its first dive: from the first layer to the SECOND -- the last only when it is the lane's one dive; a
                # crossover laid F to F had its new layer's legs on the old layer's copper, and none cleared: K41
                # SDQS0, F-B-F, could not be laid at all)
                XO[key] = crossover_at(n, ((i + i0) * g, (j + j0) * g), d, hand0, lays[0], lays[1])
            return XO[key]

        def xo_steps(d):
            dx_, dy_ = DIRS[d]
            step_ = g * math.hypot(dx_, dy_)
            c_ = _pairs.crossover((0.0, 0.0), (dx_, dy_), hand0, HALF, cfg.via_size, VX[n], TW, CL, g, 'F.Cu', 'B.Cu',
                                  floor=_pairs.handover_setback(cfg), drill=cfg.via_drill, h2h=h2h)
            return int(round(-c_['span'][0] / step_)) + PR, int(round(c_['span'][1] / step_)) + PR
        XS = {d: xo_steps(d) for d in range(8)}
        CAP = max(CAP, max(v[0] for v in XS.values()))
    # ...and dives no nearer either end than its DIVE ROOM (pairs.dive_room: its end connector onto the pose, then the
    # router's straight from the pose into the via)
    room0 = _pairs.dive_room(cfg, ctx.pair_ends[n][0], a_out) if no90 else 0.0
    room1 = _pairs.dive_room(cfg, ctx.pair_ends[n][1], a_in) if no90 else 0.0
    # a pair's dive room from each end AT THE DIVE'S OWN HEADING, as the audit measures it: the router's straight into
    # a via is longer on a diagonal (a diagonal dive by its stub's axis room stood 0.093 short)
    unit = lambda d: (DIRS[d][0] / math.hypot(*DIRS[d]), DIRS[d][1] / math.hypot(*DIRS[d]))
    ROOM0 = [_pairs.dive_room(cfg, ctx.pair_ends[n][0], unit(d)) if no90 else 0.0 for d in range(8)]
    ROOM1 = [_pairs.dive_room(cfg, ctx.pair_ends[n][1], unit(d)) if no90 else 0.0 for d in range(8)]
    STEPT = [g * (math.sqrt(2) if di and dj else 1.0) for di, dj in DIRS]                   # a move's length

    TURN_UNITS = _pairs.pose_turn_units(cfg)

    def turned_over(path):
        """where a pair's path (pose to pose) has turned through more than the pair router's max_turn_angle over some
        stretch (pairs.pose_turn_over): a path that curls back onto itself, which the pair router cannot lay -- or None"""
        moves, cells = [], []
        for (i, j, d, _k, _s), (i2, j2, d2, _k2, _s2) in zip(path, path[1:]):
            moves.append('v' if (i, j) == (i2, j2) else (d2 - d + 4) % 8 - 4)
            cells.append((i2, j2))
        q = _pairs.pose_turn_over(moves, TURN_UNITS)
        return None if q is None else ((cells[q][0] + i0) * g, (cells[q][1] + j0) * g)

    def search_native(far=False):
        """a SINGLE's path, by grid_router.lane_search: A* over (cell, heading, vias taken) in the lane's band --
        octilinear moves, a turn of at most 90 degrees, each move its length times (1 + W_DEV x its cell's distance
        from the smooth line) and W_BEND per 45 degrees of turn, a via where the plan's is within rvia and its arc
        gates allow it, no fold at either end -- its states and the states it expanded. `far`: where it has no path,
        the search again with no estimate and the end on any heading, for the farthest along the lane it gets -- its
        third value (that arc, that state), to name where the lane is stuck"""
        LN = list(bad)
        ok = lambda v_: [not (DIRS[nd][0] * v_[0] + DIRS[nd][1] * v_[1] < -1e-9) for nd in range(8)]
        p_, npop_, far_ = _lane_search(
            np.ascontiguousarray(band, bool), np.ascontiguousarray(np.stack([bad[L_] for L_ in LN]), bool),
            np.ascontiguousarray(np.stack(vbad), bool), np.ascontiguousarray(arc, np.float64),
            np.ascontiguousarray(dist, np.float64), vtable(), (int(S[0]), int(S[1])), (int(E[0]), int(E[1])),
            int(d0), int(dN), [LN.index(L_) for L_ in lays], [(float(a_), float(b_)) for a_, b_ in gate],
            float(room0), float(total - room1), float(rvia), float(W_VIA), float(W_DEV), float(W_BEND), float(g),
            float(TW), list(STEPT), ok(jS), ok(jE), ok(a_out), ok(a_in), bool(strict), far=far)
        return ([(i_, j_, d_, k_, (0, 0)) for (i_, j_, d_, k_) in p_] if p_ is not None else None), npop_, far_

    def vtable():
        # (a via's distance from the plan's k-th site, math.hypot's, within reach of each site: +inf beyond, out of
        # rvia -- what the Rust search cannot form exactly itself)
        dv = np.full((K, NI, NJ), np.inf)
        rc = int(math.ceil(rvia / g)) + 2
        for k_, (vx_, vy_) in enumerate(vpts[:K]):
            ci, cj = int(round(vx_ / g)) - i0, int(round(vy_ / g)) - j0
            for i_ in range(max(0, ci - rc), min(NI, ci + rc + 1)):
                for j_ in range(max(0, cj - rc), min(NJ, cj + rc + 1)):
                    dv[k_, i_, j_] = math.hypot((i_ + i0) * g - vx_, (j_ + j0) * g - vy_)
        return dv

    def psearch(S, d0, E, dN, multi=None, path=True):
        """a PAIR's path from pose S (heading d0) to pose E (dN), by grid_router.pair_search: the single's search with
        the pair router's moves (its straight runs after a turn and round a via, its crossover where its hands differ,
        called back for the crossover's clearance) and no join rules at the poses. multi: ([(S, d0)], {E: {dN}}) --
        from every start to any end at once, no estimate; with no path, (how far along the lane it got, the state
        there) for its second value. WHETHER THERE IS ANY is asked first (grid_router.pair_reach), without the prices: a
        search that finds none goes through all it can reach, a minute on a long lane. `path` False: that alone is asked"""
        LN = list(bad)
        soft_ = W.get('soft')
        zero_ = np.zeros((NI, NJ), bool)
        if multi:
            starts = [(int(S_[0]), int(S_[1]), int(d_)) for S_, d_ in multi[0]]
            ends = [(int(c_[0]), int(c_[1]), int(d_)) for c_, ds_ in multi[1].items() for d_ in sorted(ds_)]
        else:
            starts, ends = [(int(S[0]), int(S[1]), int(d0))], [(int(E[0]), int(E[1]), int(dN))]
        maps = (np.ascontiguousarray(band, bool), np.ascontiguousarray(np.stack([bad[L_] for L_ in LN]), bool),
                np.ascontiguousarray(np.stack(vbad), bool), np.ascontiguousarray(arc, np.float64), np.ascontiguousarray(dist, np.float64))
        way = (vtable(), starts, ends, bool(multi), [LN.index(L_) for L_ in lays], [(float(a_), float(b_)) for a_, b_ in gate],
               [float(v_) for v_ in ROOM0], [float(v_) for v_ in ROOM1], float(total), float(rvia))
        rules_ = (int(CAP), int(RT), int(ST), int(_pairs.pose_probe_steps(cfg)), bool(cross), [tuple(XS[d_]) for d_ in range(8)] if cross else [(0, 0)] * 8,
                  (lambda i_, j_, d_: xo(i_, j_, d_) is not None) if cross else None)
        any_, fa_, at_ = _pair_reach(*maps, *way, *rules_)
        if not any_:
            return None, ((fa_, at_ and (at_[0], at_[1], 0, at_[2], (0, 0))) if multi else 0)
        if not path:
            return [], 0
        p_, npop_, fa_, fs_ = _pair_search(
            *maps, np.ascontiguousarray(W['tol'], np.float64) if W.get('tol') is not None else None,
            np.ascontiguousarray(np.stack([soft_.get(L_, zero_) for L_ in LN]), bool) if soft_ is not None else None, *way, float(W_VIA),
            float(W_DEV), float(W_BEND), float(W_KEEP), float(W_SHARE), float(g), list(STEPT), *rules_)
        return [(s_[0], s_[1], s_[2], s_[3], (s_[4], s_[5])) for s_ in p_], npop_

    # a PAIR's two ends are its END CONNECTORS (pairs.end_legs): from its tips, two legs to a POSE on the grid where the
    # pair router takes over, heading along a router direction -- the pair step lays these legs as they are and runs
    # the pair router from the pose (no end search of its own), so the plan and the router share one end. Each end's
    # candidates are the band's cells ahead of its tips, each heading within 90 degrees of the escape, whose legs
    # (and the router's own straight onto the pose) clear other nets' copper, the other leg's stub and what is
    # placed; the body is searched pose to pose, the shortest ends first
    ends_out = None
    headed = ''                                 # (a pair laid onto a pose of a heading its dozen lacked says so)
    if no90:
        # ...ordered by their legs' length AND how far each pose stands off the plan's own line: a pose short of where
        # the plan lands the pair took the singles' room beside it (SDQS0's at its tips, 0.2 short of its landing, at
        # K28: SDQM0 pressed into SDQ13's berth). The dozen best per end by both, of every candidate: the dozen shortest
        # were all at the tips
        Pt = [tuple(p_) for p_ in P]

        def off(x_, y_):
            # (a pose's distance from the lane's smooth line: the same every time it is asked, kept -- POSE_OFF)
            key_ = (n, x_, y_)
            if key_ not in POSE_OFF:
                POSE_OFF[key_] = _pairs.poly_dist([(x_, y_)] * 2, Pt)
            return POSE_OFF[key_]
        poses = [pair_end(n, 0, W, (a_out[0], a_out[1]), off), pair_end(n, 1, W, (-a_in[0], -a_in[1]), off)]
        rank = lambda c_: c_[4]
        cands = [p_.best(POSE_KEEP) for p_ in poses]
        combos = sorted(((rank(c0) + rank(c1), x0, x1)
                         for x0, c0 in enumerate(cands[0]) for x1, c1 in enumerate(cands[1])))
        path = None
        tried, stuck, turned = 0, '', None
        for _tot, x0, x1 in combos:
            c0, c1 = cands[0][x0], cands[1][x1]
            path, npop = psearch((c0[1][0] - i0, c0[1][1] - j0), c0[2], (c1[1][0] - i0, c1[1][1] - j0), (c1[2] + 4) % 8)
            tried += 1
            if path is not None:
                over = turned_over(path)
                if over is None:
                    ends_out = [c0[3], c1[3]]
                    break
                path, turned = None, over         # a path the pair router cannot lay: none between these poses
            if tried == POSE_TRIES:
                # a few failed: ONE search from every start pose to any end pose -- none there, none for any pair of
                # them
                EG = {}
                for c1_ in cands[1]:
                    EG.setdefault((c1_[1][0] - i0, c1_[1][1] - j0), set()).add((c1_[2] + 4) % 8)
                any_, far_ = psearch(None, None, None, None,
                                    multi=([((c0_[1][0] - i0, c0_[1][1] - j0), c0_[2]) for c0_ in cands[0]], EG))
                if any_ is not None and turned_over(any_) is not None:
                    # the cheapest from any start to any end turns too far: the rest are dearer, and each costs a search
                    turned = turned_over(any_)
                    break
                if any_ is None:
                    if far_[1] is not None:
                        fi_, fj_, _fd, fk_, _fs = far_[1]
                        stuck = (f'; the farthest any start got: {far_[0]:.2f} of {total:.2f} mm along it, at '
                                 f'({(fi_ + i0) * g:.2f}, {(fj_ + j0) * g:.2f}) on {lays[fk_]}')
                        # (...and kept, as a single's search keeps it: the pair's dive cut is its change nearest
                        # there. Unkept, the cut was the change nearest the lane's START -- a pair stuck 2 mm short
                        # of its berth had its first dive, mid-route, cut three rounds running, and stayed stuck)
                        STUCK_AT['last'] = ((fi_ + i0) * g, (fj_ + j0) * g)
                        if W.get('stages'):
                            debug_map(n, W, ((fi_ + i0) * g, (fj_ + j0) * g), [lays[fk_]])
                    break
        # ...and where no pair of them has a body between them, the best POSE_HEADS of each HEADING the dozen lack:
        # the dozen best by rank can all stand straight ahead of the tips, where a line arriving across the escape
        # cannot turn onto them (zynq LVDS, the held plan: TX_D4's dozen at the destination's south face all headed
        # south, its line arriving at 45 degrees -- laid onto a pose heading south-west). Only the pose pairs holding
        # one of them are searched, in rank order, a pose struck off once one search finds no start reaches it (or it
        # reaches no end): each pose pair is a search of 2-3 s, and TX_D4's was the 137th in rank
        more = cands if path is not None else [
            cands[k_] + [c_ for h_ in range(8) if all(c_[2] != h_ for c_ in cands[k_]) for c_ in poses[k_].best(POSE_HEADS, h_)] for k_ in (0, 1)]
        # (an end with no candidate pose has no pose pair to search: the pair router panics on an empty list of starts
        # or ends, and the snap died with it -- zynq LVDS, TX_FRAME's 12 x 0 poses, the round laid nothing)
        if path is None and more[0] and more[1] and (len(more[0]) > len(cands[0]) or len(more[1]) > len(cands[1])):
            cell_ = lambda c_: (c_[1][0] - i0, c_[1][1] - j0)
            EG = {}
            for c1_ in more[1]:
                EG.setdefault(cell_(c1_), set()).add((c1_[2] + 4) % 8)
            any_, _far = psearch(None, None, None, None, multi=([(cell_(c0_), c0_[2]) for c0_ in more[0]], EG))
            if any_ is not None and turned_over(any_) is None:
                dead, live = (set(), set()), (set(), set())
                for _tot, x0, x1 in sorted(((rank(c0) + rank(c1), x0, x1)
                                            for x0, c0 in enumerate(more[0]) for x1, c1 in enumerate(more[1])
                                            if x0 >= len(cands[0]) or x1 >= len(cands[1]))):
                    if x0 in dead[0] or x1 in dead[1]:
                        continue
                    c0, c1 = more[0][x0], more[1][x1]
                    p_, npop_ = psearch(cell_(c0), c0[2], cell_(c1), (c1[2] + 4) % 8)
                    if p_ is not None:
                        if turned_over(p_) is None:
                            path, npop, ends_out = p_, npop_, [c0[3], c1[3]]
                            headed = ' (an end pose of a heading its dozen lacked)'
                            break
                        continue
                    if x1 not in live[1]:
                        r_, _f = psearch(None, None, None, None,
                                        multi=([(cell_(c_), c_[2]) for x_, c_ in enumerate(more[0]) if x_ not in dead[0]],
                                               {cell_(c1): {(c1[2] + 4) % 8}}), path=False)
                        (live[1] if r_ is not None else dead[1]).add(x1)
                    if x0 not in live[0]:
                        r_, _f = psearch(None, None, None, None, multi=([(cell_(c0), c0[2])], EG), path=False)
                        (live[0] if r_ is not None else dead[0]).add(x0)
        if path is None and turned is not None:
            STUCK_AT['last'] = turned
            stuck += (f'; its paths turn through more than the pair router\'s max_turn_angle ({TURN_UNITS * 45} degrees), '
                      f'curling back onto themselves, at ({turned[0]:.2f}, {turned[1]:.2f})')
        if path is None:
            return None, (f'no end connector with a body between them ({len(cands[0])} x {len(cands[1])} candidate '
                          f'poses, {tried} tried' + (', then none from any to any' if tried < len(combos) else '') + ')' + stuck)
    else:
        path, npop, _f = search_native()
        if path is None:
            # where it gets stuck: the farthest along the lane any path from its start reaches (the failure's place,
            # for the solve -- its tooth said nothing of it: K35 SA4 was stuck 26 mm on, between two resistors' pads)
            _p, _n, far_ = search_native(far=True)
            if _p is None and far_ is not None:
                fi_, fj_, _fd, fk_ = far_[1]
                STUCK_AT['last'] = ((fi_ + i0) * g, (fj_ + j0) * g)
                if W.get('stages'):
                    debug_map(n, W, STUCK_AT['last'], [lays[fk_]] + list(lays))
                    for at_ in (awx_settings.get('SNAP_DEBUG_AT') or '').split(';'):
                        if at_.strip():
                            debug_map(n, W, tuple(float(v_) for v_ in at_.split(',')), list(lays))
                return None, (f'no path in its band ({npop} states searched); the farthest it got: {far_[0]:.2f} of '
                              f'{total:.2f} mm along it, at ({(fi_ + i0) * g:.2f}, {(fj_ + j0) * g:.2f}) on {lays[fk_]}')
    if path is None:
        return None, f'no path in its band ({npop} states searched)'
    cross_out = None
    if cross:
        for (i, j, d, k, _sc), (i2, j2, d2, k2, _s2) in zip(path, path[1:]):
            if (i, j) == (i2, j2) and k2 == k + 1:
                cross_out = XO[(i, j, d)]
                break
    pts, vias = [], []
    for (i, j, d, k, _sc) in path:
        xy = ((i + i0) * g, (j + j0) * g)
        if pts and pts[-1][0] == xy and pts[-1][1] != k:
            vias.append(xy)
        pts.append((xy, k))
    pieces = [(tuple(P[0]), pts[0][0], lays[0])]
    for (a_, ka), (b_, kb) in zip(pts, pts[1:]):
        if a_ != b_:
            pieces.append((a_, b_, lays[kb]))
    pieces.append((pts[-1][0], tuple(P[-1]), lays[K]))
    # a SINGLE's join within the router's own rounding (its terminal to the grid point nearest it, where the router
    # starts, whichever side of the terminal that point fell) is drawn straight on to the lane's next grid point: the
    # router lays terminal, that point, the next (as the audit grades it), and a join 7 um back from a tooth drawn as
    # its own piece read as a 180-degree reversal of the lane (K51: 65 of them)
    if n not in prs:
        near_ = lambda a_, b_: math.hypot(a_[0] - b_[0], a_[1] - b_[1]) <= g / math.sqrt(2) + 1e-9
        if len(pieces) > 2 and near_(P[0], pts[0][0]) and pieces[1][0] == pts[0][0] and pieces[1][2] == lays[0]:
            pieces[0:2] = [(tuple(P[0]), pieces[1][1], lays[0])]          # (the second piece: the first grid step)
        if len(pieces) > 2 and near_(P[-1], pts[-1][0]) and pieces[-2][1] == pts[-1][0] and pieces[-2][2] == lays[K]:
            pieces[-2:] = [(pieces[-2][0], tuple(P[-1]), lays[K])]
    merged = []
    for q_, (a_, b_, L) in enumerate(pieces):
        if math.hypot(b_[0] - a_[0], b_[1] - a_[1]) < 1e-12:
            continue
        # a terminal JOIN (the first and last piece: the only ones off the grid) is never merged with the grid run
        # beside it, or the audit grades the whole run off the grid (SCAS's diagonal tooth join took 1.6 mm with it)
        if merged and merged[-1][2] == L and q_ < len(pieces) - 1 and len(merged) > 1:
            p0, p1, _ = merged[-1]
            cr = (p1[0] - p0[0]) * (b_[1] - p0[1]) - (p1[1] - p0[1]) * (b_[0] - p0[0])
            dot = (p1[0] - p0[0]) * (b_[0] - p1[0]) + (p1[1] - p0[1]) * (b_[1] - p1[1])
            if abs(cr) < 1e-12 and dot > 0 and p1 == a_:
                merged[-1] = (p0, b_, L)
                continue
        merged.append((a_, b_, L))
    return (merged, vias, {'ends': ends_out, 'cross': cross_out} if no90 else None), f'{npop} states{headed}'


# ------------------------------------------------------------------ one lane at a time
order = [n for n in M if n in prs] + [n for n in M if n not in prs]
res = {'lanes': {}, 'vias': [], 'conflicts': [], 'pairs': sorted(n for n in M if n in prs),
       'rules': {'grid': g, 'track': TW, 'clear': CL, 'lane_min': bd.LANE_MIN,
                 'pair_turn_steps': _pairs.turn_straight_steps(cfg), 'pair_via_steps': _pairs.via_straight_steps(cfg)}}
t_all = time.time()
def place(n, out):
    pieces, vias = out[0], out[1]
    extra = (out[2] if len(out) > 2 else None) or {}
    ends, cross = extra.get('ends'), extra.get('cross')
    # a pair with END CONNECTORS: its body runs pose to pose (its first and last pieces join its tips' midpoints to
    # them, no copper); its copper is the body's two legs and the end legs -- and, crossed, the crossover's legs and
    # barrels in place of the body's legs between the crossover's poses
    body = pieces[1:-1] if ends else pieces
    for (a_, b_, L) in body:
        PLACED.append((n, L, a_, b_))
    if n in prs:
        parts = list(_pairs.cut_span(body, cross['poses'][0], cross['poses'][1])) if cross else [body]
        for part in parts:
            for lg in bd._pair_legs([(a_, b_, L) for (a_, b_, L) in part], HALF):
                (a_, b_, L) = lg[:3]
                LEGS.append((n, L, tuple(map(float, a_)), tuple(map(float, b_))))
        for e_ in (ends or []):
            for pts in e_['legs']:
                for a_, b_ in zip(pts, pts[1:]):
                    LEGS.append((n, e_['layer'], tuple(map(float, a_)), tuple(map(float, b_))))
                    EXACT.add(LEGS[-1])
        for k_, v_ in ((cross or {}).get('legs') or {}).items():
            for pts, L in v_:
                for a_, b_ in zip(pts, pts[1:]):
                    LEGS.append((n, L, tuple(map(float, a_)), tuple(map(float, b_))))
                    EXACT.add(LEGS[-1])
    others = vias
    if cross:
        for (x_, y_, _k) in cross['vias']:
            PVIAS.append((n, x_, y_))
            EXACT.add(PVIAS[-1])
        # its other dives (a crossed pair with more than one change) are plain dives, two barrels each
        others = [v for v in vias if math.hypot(v[0] - cross['at'][0], v[1] - cross['at'][1]) > 1e-6]
    for v in others:
        for b_ in (_pairs.dive_barrels(v, pieces, VX[n]) if n in prs else [v]):
            PVIAS.append((n, b_[0], b_[1]))
        if n in prs:
            arr = next(((a_, b_) for (a_, b_, _L) in pieces if math.hypot(b_[0] - v[0], b_[1] - v[1]) < 1e-6
                        and math.hypot(b_[0] - a_[0], b_[1] - a_[1]) > 1e-9), None)
            if arr is not None:
                d_ = math.atan2(arr[1][1] - arr[0][1], arr[1][0] - arr[0][0])
                hk = int(round(d_ / (math.pi / 4))) % 8
                px_, py_ = -DIRS[hk][1] * SPC * g, DIRS[hk][0] * SPC * g
                PDIVE.extend((n, v[0] + sg_ * px_, v[1] + sg_ * py_) for sg_ in (0, 1, -1))
    res['lanes'][n] = {'xy': [list(pieces[0][0])] + [list(p[1]) for p in pieces],
                       'pieces': [[a_[0], a_[1], b_[0], b_[1], L] for (a_, b_, L) in pieces], 'vias': [list(v) for v in vias]}
    if ends:
        res['lanes'][n]['ends'] = ends
    if cross:
        res['lanes'][n]['cross'] = json.loads(json.dumps(cross))


ROUTED = {}
UNSHARED = set()     # lanes not laid whose shares build() leaves out: in a sweep, the other failed lanes
SINGLES_ROOM = [True]    # a pair laid before the singles keeps its via sites off their planned lines (route_memo)


STUCK_AT = {}        # a lane that could not be laid: where its search got farthest (route; 'last' the latest search's)


def route_memo(n, strict=True, wide=False):
    """_route_memo(n, strict, wide); a pair laid before the singles is tried first with its via sites off the singles'
    planned lines, and only where no dive clears them, without -- a pair that dives into a single's row has closed that
    single before it is laid (a pair's dive set across a single's line at the source's face left it no way past)"""
    if not (n in prs and PAIRS_ONLY):
        return _route_memo(n, strict, wide)
    out = _route_memo(n, strict, wide)
    if out[0] is not None:
        return out
    SINGLES_ROOM[0] = False
    try:
        return _route_memo(n, strict, wide)
    finally:
        SINGLES_ROOM[0] = True


def _route_memo(n, strict=True, wide=False):
    """route(n, strict, wide), asked again on the same board, answered as before: a lane's route reads only the lanes
    placed (res['lanes'], in the order they were laid) and what never changes -- so a sweep that finds a lane's board as
    it left it (SCK after SDQS0 and SDQS1 are laid again exactly where they were) does not search it again. A lane not
    laid leaves where its search got stuck in STUCK_AT"""
    # (a pair searches pose to pose: strict is a single's)
    key = (n, strict or n in prs, wide, json.dumps(res['lanes']), tuple(sorted(UNSHARED)), SINGLES_ROOM[0])
    key += (tuple(sorted(failed)),)         # (the crossover sides leave the failed lanes out: they read them too)
    if key not in ROUTED:
        STUCK_AT.pop('last', None)
        ROUTED[key] = (route(n, strict, wide), STUCK_AT.pop('last', None))
    out, at = ROUTED[key]
    if out[0] is None and at is not None:
        STUCK_AT[n] = at
    return out


def lift(m):
    """take lane m's copper off the board (a sweep lays it again)"""
    PLACED[:] = [e_ for e_ in PLACED if e_[0] != m]
    LEGS[:] = [e_ for e_ in LEGS if e_[0] != m]
    PVIAS[:] = [e_ for e_ in PVIAS if e_[0] != m]
    PDIVE[:] = [e_ for e_ in PDIVE if e_[0] != m]
    res['lanes'].pop(m, None)


def shape_count(pieces):
    """the audit's SHAPE findings on a lane's pieces (plan_audit.check_shape, its tests on each layer's runs): a turn
    over 100 degrees at a vertex or over the lane's own scale, and a notch"""
    W_, NOTCH_ = TW + CL, TW + g
    runs = []
    for (a_, b_, L) in pieces:
        if runs and runs[-1][0] == L and runs[-1][1][-1] == a_:
            runs[-1][1].append(b_)
        else:
            runs.append((L, [a_, b_]))
    n_ = 0
    for _L, run in runs:
        tr = _pa._turns(run)
        n_ += sum(1 for _v, t, _l in tr if abs(t) > 100) + sum(1 for _v, t in _pa._scale_turns(run, W_) if abs(t) > 100)
        n_ += sum(1 for (_v1, t1, l1), (_v2, t2, _l2) in zip(tr, tr[1:])
                  if abs(t1) > 60 and abs(t2) > 60 and t1 * t2 < 0 and l1 < NOTCH_)
    return n_


failed = {}
folded = {}
WIDE = set()        # the lanes laid only with their layer changes past the plan's reach (route's wide)


def route_wide(n, why):
    """the last try of a lane with layer changes that cannot be laid: its changes within RVIA_WIDE of the plan's, not
    RVIA -- where the plan put a change, its room taken (the polish left a dive short of it), a site a few lane pitches
    along the lane is a change still laid, where the lane's not being laid is two nets open (zynq LVDS, the held plan:
    TX_D3's nearest site for its dive 1.30 mm from the plan's, RX_D4's 0.86, every cell within RVIA blocked). (out,
    why) as route_memo's, `why` the narrow try's when this one fails too"""
    if not LANE[n]['vias']:
        return None, why
    for strict_ in ((True,) if n in prs else (True, False)):
        out_, why_ = route_memo(n, strict=strict_, wide=True)
        if out_ is not None:
            WIDE.add(n)
            if not strict_:
                folded[n] = why
            return out_, why_ + f' (its layer change{"s" if len(LANE[n]["vias"]) > 1 else ""} within ' \
                f'{RVIA_WIDE:.2f} of the plan\'s, past {RVIA:.2f})'
    return None, why


for n in [n for n in order if n in HELD]:
    place(n, ([((p_[0], p_[1]), (p_[2], p_[3]), p_[4]) for p_ in plan['lanes'][n]['pieces']], list(LANE[n]['vias']),
              {'ends': plan['lanes'][n].get('ends'), 'cross': plan['lanes'][n].get('cross')}))
    log(f'  {n:7s} held as the plan lays it')
lay = [n for n in order if n not in HELD and (n in prs or not PAIRS_ONLY)]
for n in lay:
    t0 = time.time()
    out, why = route_memo(n)
    if out is None:
        # no approach to a stub within 90 degrees of it (SCAS: its berth between a capacitor's pads, reachable at this
        # clearance only descending into it): laid without that rule, and NAMED -- the lint reports the fold
        out, why2 = route_memo(n, strict=False)
        if out is not None:
            folded[n] = why
            why = why2 + ' (NO approach within 90 degrees of a stub: laid folding, named)'
        else:
            why = why2                  # (the last attempt's: its place is the one STUCK_AT keeps)
    if out is None:
        out, why = route_wide(n, why)
    if out is None:
        failed[n] = why
        log(f'  {n:7s} FAILED: {why}')
        continue
    place(n, out)
    log(f'  {n:7s} {len(out[0]):3d} pieces {len(out[1])} via(s)  {why}  {time.time() - t0:.1f} s')
# SWEEPS: every lane lifted and laid again against the others' REAL copper (no shares left): where a gap's share
# made it staircase, the neighbours' actual lines usually leave room for one clean jog. Its old path is still there,
# so a sweep never fails a lane.
for sw in range(SWEEPS):
    # a lane the first pass could not lay is tried again against the others' REAL copper: a share is the room a lane
    # not yet laid might need, and where a gap holds just one row a turn can close it (SDQ0 at SA4's share). The other
    # failed lanes have no copper and keep no share: two that each kept the other's never laid either (zynq LVDS, the
    # held plan: TX_FRAME's dive barrels fenced TX_D3 and TX_D3's fenced TX_FRAME, eight pairs open of sixteen)
    relaid = []
    for n in [n for n in lay if n in failed]:
        UNSHARED.clear()
        UNSHARED.update(m for m in failed if m != n)
        out, why = route_memo(n)
        if out is None:
            out, why2 = route_memo(n, strict=False)
            if out is not None:
                folded[n] = why
            else:
                out, why2 = route_wide(n, why2)
                if out is None:
                    failed[n] = why2    # (the last attempt's, as its STUCK_AT)
        if out is not None:
            place(n, out)
            del failed[n]
            relaid.append(n)
    UNSHARED.clear()
    if relaid:
        log(f'  sweep {sw + 1}: laid against the placed copper: {", ".join(relaid)}')
    nb0 = sum(len(L_['pieces']) for L_ in res['lanes'].values())
    for n in lay:
        if n not in res['lanes'] or n in failed:
            continue
        keep = res['lanes'][n]
        old = ([(tuple(p_[0:2]), tuple(p_[2:4]), p_[4]) for p_ in keep['pieces']], [tuple(v) for v in keep['vias']],
               {'ends': keep.get('ends'), 'cross': keep.get('cross')})     # a pair's end connectors and crossover too
        lift(n)
        out, why = route_memo(n, strict=n not in folded, wide=n in WIDE)
        # (...and kept where it was when its new path turns back on itself more than the old: zynq_ad9364's DDR3_DQ14,
        # its via's place taken by the join of DQ13 laid after it -- 0.4191 from the via, where a via keeps 0.4198 from
        # a piece off the grid -- dived over its own stub, folded 128 degrees, and the loop solved again twice)
        if out is not None and shape_count(out[0]) > shape_count(old[0]):
            out = None
        place(n, out if out is not None else old)
    nb1 = sum(len(L_['pieces']) for L_ in res['lanes'].values())
    log(f'  sweep {sw + 1}: pieces {nb0} -> {nb1}')
    if nb1 >= nb0 and not relaid:
        break


def snapshot(m):
    """lane m's laid copper as place() takes it back"""
    keep = res['lanes'][m]
    return ([(tuple(p_[0:2]), tuple(p_[2:4]), p_[4]) for p_ in keep['pieces']], [tuple(v) for v in keep['vias']],
            {'ends': keep.get('ends'), 'cross': keep.get('cross')})


def _seg_dist(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    t_ = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(ax + t_ * dx - p[0], ay + t_ * dy - p[1])


def blockers(n, at, reach=0.6, most=5):
    """the laid lanes nearest where lane n got stuck: their copper -- tracks, and vias by their barrels, where a lane's
    own change cannot stand -- within `reach` of it, the nearest `most`"""
    near = []
    for m, L_ in res['lanes'].items():
        if m == n or m in HELD:
            continue
        d_ = min([_seg_dist(at, p_[0:2], p_[2:4]) for p_ in L_['pieces']]
                 + [math.hypot(v_[0] - at[0], v_[1] - at[1]) - VR for v_ in L_.get('vias') or ()], default=math.inf)
        if d_ <= reach:
            near.append((d_, m))
    return [m for _d, m in sorted(near)[:most]]


# A lane the sweeps could not lay: the lanes laid nearest where it got stuck LIFTED, it laid first, and they laid again
# against its copper -- kept when every one of them is laid again, else all as it was. A lane laid before it in the
# order and off its smooth line took the room its share left the next, and the sweeps lay the failed lane again against
# the same copper (a group bus: ETH_PHY_MDIO 0.2 mm from where USB_ULPI_DATA3 stopped, on a smooth plan the audit
# passed)
LIFT_ROUNDS = 3             # (a lane stuck again past the lifted lanes: the ones nearest where it stops next, too)
for n in [n for n in lay if n in failed and n not in prs]:
    at = STUCK_AT.get(n)
    near = blockers(n, at) if at is not None else []
    if not near:
        continue
    old = {}
    out, why, fold_ = None, failed[n], None
    for _r in range(LIFT_ROUNDS):
        for m in near:
            if m not in old:
                old[m] = snapshot(m)
                lift(m)
        UNSHARED.clear()
        UNSHARED.update((set(failed) - {n}) | set(old))
        out, why = route_memo(n)
        fold_ = None
        if out is None:
            fold_ = why
            out, why = route_memo(n, strict=False)
        if out is not None or STUCK_AT.get(n) is None:
            break
        near = [m for m in blockers(n, STUCK_AT[n]) if m not in old]
        if not near:
            break
    near = list(old)
    UNSHARED.clear()
    UNSHARED.update(set(failed) - {n})
    ok_ = out is not None
    if ok_:
        place(n, out)
        for m in near:
            o2, _w2 = route_memo(m, strict=m not in folded, wide=m in WIDE)
            if o2 is None:
                ok_ = False
                break
            place(m, o2)
    UNSHARED.clear()
    if ok_:
        if fold_ is not None:
            folded[n] = fold_
        del failed[n]
        log(f'  {n} laid with {", ".join(near)} lifted and laid again round it')
    else:
        lift(n)
        for m in near:
            lift(m)
            place(m, old[m])
        log(f'  {n}: not laid with {", ".join(near)} lifted either ('
            + (why if out is None else 'they were not all laid again round it') + ')')
for n, why in failed.items():
    at = list(map(float, STUCK_AT.get(n, LANE[n]['pts'][0])))       # where it got stuck (else its start)
    res['conflicts'].append({'frame': 'snap', 'xy': at, 'lanes': [n],
                             'charged': [{'kind': 'snap', 'text': f'{n}: {why}', 'short': 1.0, 'lanes': [n],
                                          'xy': at}], 'hard': []})
    # a PAIR that cannot be laid: its change nearest where it got stuck goes back to the solve as a via cut, a jog's
    # room wide (pairs.jog_room) -- the dive stands where its via cannot keep to the lane's line and still leave the
    # pair its straight runs (zynq K26 DQS1: a via 0.3 mm off the line, 0.57 mm short of its berth, laid as a hook)
    ch_, vs_ = plan.get('changes', {}).get(n), [tuple(v_[:2]) for v_ in LANE[n]['vias']]
    if n in prs and ch_ and len(ch_) == len(vs_):
        q_ = min(range(len(vs_)), key=lambda k_: math.hypot(vs_[k_][0] - at[0], vs_[k_][1] - at[1]))
        res.setdefault('dive_cuts', []).append({'lane': n, 'u': float(ch_[q_]), 'w': _pairs.jog_room(cfg)})
if PAIRS_ONLY:
    # the singles as the smooth plan has them, the pairs held: the plan the polish fits the singles into
    for n in M:
        if n not in res['lanes'] and n not in failed:
            res['lanes'][n] = {'xy': plan['lanes'][n]['xy'], 'pieces': plan['lanes'][n]['pieces'],
                               'vias': [list(v) for v in LANE[n]['vias']]}
    res['held'] = sorted(n for n in res['lanes'] if n in prs)
    # (and the geometry's islands, their boxes and the solve's changes, which the polish that fits the singles round the
    # held pairs reads: it names a clash by its island -- a two-pad part split across the lanes as REF:1 and REF:2, the
    # names the next geometry's flips are matched by -- answers an island not on every layer with a layer cut, pushes a
    # lane out of the whole island, and places its via cuts by the changes. Without them it named the part, a flip
    # that matched nothing yet counted as new; sent a flip for a layer cut; and pushed the lane out of one pad)
    for k_ in ('flips', 'cuts', 'vcuts', 'paid', 'islands', 'island_boxes', 'changes'):
        if k_ in plan:
            res[k_] = plan[k_]
res['opposite'] = sorted(n for n in M if n in prs and is_crossed(n))     # the lint holds each to its crossover
res['vias'] = [[n, v[0], v[1]] for n, L_ in res['lanes'].items() for v in L_['vias']]
res['tdir'] = {n: [list(end_dirs(n)[0]), [-v for v in end_dirs(n)[1]], list(LANE[n]['pts'][0]), list(LANE[n]['pts'][-1])]
               for n in M}
res['failed'] = bool(res['conflicts'])
res['folded'] = sorted(folded)
with open(OUT, 'w') as fh_w_:
    json.dump(res, fh_w_)
log(f'snap: {len([n for n in lay if n in res["lanes"]])}/{len(lay)} lanes laid' + (f' (+ {len(HELD)} held)' if HELD else '')
    + (' -- the pairs only' if PAIRS_ONLY else '') + f', {len(res["vias"])} vias, {time.time() - t_all:.0f} s -> {OUT}')
if folded:
    log(f'snap: {len(folded)} lane(s) with no approach within 90 degrees of a stub, laid folding: {", ".join(sorted(folded))}')
if res['conflicts']:
    log(f'SNAP FAILED: {len(res["conflicts"])} lane(s) could not be laid: {", ".join(c["lanes"][0] for c in res["conflicts"])}')
    sys.exit(3)
