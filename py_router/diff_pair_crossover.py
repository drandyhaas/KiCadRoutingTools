"""Polarity crossover for a differential pair whose two ends have opposite hands.

When P sits on one side of the pair at its source and on the other side at its
target, the coupled route cannot reach both ends without its legs crossing. The
polarity ladder in diff_pair_routing resolves that with a pad swap (only where
an endpoint can compensate, #279), an opposite-side connector flip (bare-pad
ends only) or, for a false positive, the natural geometry. A designer instead
crosses the legs AT A LAYER CHANGE: the leg that changes sides dives first, the
other passes over its new-layer copper and dives just beyond it, and each leg
keeps one via (#1055).

This module is that crossover as the ladder's last rung. It reads the centerline
the rejected no-swap route found and offers crossover SITES along it -- the
path's own dives, then points on its straight runs, nearest the two ends first --
and for each site lays the crossover's copper as given geometry, then routes the
two same-hand spans with the production pair router: pad end to the crossover's
entry, and its exit to the other pad end. The second span is routed with the
first one's copper stamped in, so neither can run through the other or through
the crossover. The pair crosses at the site where that costs least.

The geometry is the #622 whole-route prototype's (awx/pairs.py `crossover`,
bus_take6): both barrels on the first diver's side, staggered along the heading
by the least whole grid steps that keep via-to-via, via-to-jog and hole-to-hole
clearance, every leg turning at most 45 degrees.
"""
from __future__ import annotations

import contextlib
import contextvars
import math
from typing import List, Optional, Sequence, Tuple

from kicad_parser import Segment, Via
from routing_config import REFERENCE_GRID_STEP

Pt = Tuple[float, float]

# The steps one search of a pair takes at most, in --max-iterations: 8 each way
# (diff_pair_routing._try_route_direction).
SEARCH_STEPS = 16
# ...and the crossings that route of which the cheapest is taken, where the first costs more than it has to: so many, so many mm apart
COMPARED, APART = 5, 3.0

# The second search (`second_search`): set only while a pair the hybrid escape
# left uncoupled is routed again at the end of the run (diff_pair_loop.
# couple_uncoupled_hybrids). Unset, the crossover is the ladder's rung as it
# has always been.
_SECOND_SEARCH = contextvars.ContextVar('crossover_second_search', default=False)


@contextlib.contextmanager
def second_search():
    """Route under the crossover's SECOND search: after the first search
    (unchanged) the attempts are spread over the sites along the whole path,
    each entry kept off a corner; the spans carry the crossover's hand; the
    path is taken from the end whose hand read true; and a lay refused
    because its legs cross reaches the crossover though the detector saw no
    mismatch (diff_pair_routing._crossover_for_crossing_lay)."""
    tok = _SECOND_SEARCH.set(True)
    try:
        yield
    finally:
        _SECOND_SEARCH.reset(tok)


def second_search_on() -> bool:
    return _SECOND_SEARCH.get()


# --------------------------------------------------------------- geometry


def _seg_seg_dist(a: Pt, b: Pt, c: Pt, d: Pt) -> float:
    def pt_seg(p, s, e):
        dx, dy = e[0] - s[0], e[1] - s[1]
        L2 = dx * dx + dy * dy
        if L2 < 1e-18:
            return math.hypot(p[0] - s[0], p[1] - s[1])
        t = max(0.0, min(1.0, ((p[0] - s[0]) * dx + (p[1] - s[1]) * dy) / L2))
        return math.hypot(p[0] - s[0] - t * dx, p[1] - s[1] - t * dy)

    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0) and min(abs(o1), abs(o2), abs(o3), abs(o4)) > 1e-15:
        return 0.0
    return min(pt_seg(a, c, d), pt_seg(b, c, d), pt_seg(c, a, b), pt_seg(d, a, b))


def _intra_clear(segs: Sequence[Segment], vias: Sequence[Via], p_id: int, n_id: int,
                 via_size: float, clearance: float, via_pitch: float,
                 via_clearance: float = 0.0) -> bool:
    """True when the pair's own pieces keep their intra-pair clearance: P and N
    segments on one layer, each barrel (a through via: every layer) against the
    other leg's segments (at `via_clearance` where that is more), and the two
    legs' barrels against each other."""
    P = [s for s in segs if s.net_id == p_id]
    N = [s for s in segs if s.net_id == n_id]
    for s in P:
        for t in N:
            if s.layer == t.layer and _seg_seg_dist((s.start_x, s.start_y), (s.end_x, s.end_y),
                                                    (t.start_x, t.start_y), (t.end_x, t.end_y)) \
                    < (s.width + t.width) / 2 + clearance - 1e-6:
                return False
    for v in vias:
        other = N if v.net_id == p_id else P
        for t in other:
            if _seg_seg_dist((v.x, v.y), (v.x, v.y), (t.start_x, t.start_y), (t.end_x, t.end_y)) \
                    < via_size / 2 + t.width / 2 + max(clearance, via_clearance) - 1e-6:
                return False
    pv = [v for v in vias if v.net_id == p_id]
    nv = [v for v in vias if v.net_id == n_id]
    for a in pv:
        for b in nv:
            if math.hypot(a.x - b.x, a.y - b.y) < via_pitch - 1e-6:
                return False
    return True


def crossover_geometry(V: Pt, u: Pt, s_in: int, half, via_half: float, via_size: float,
                       drill: float, track: float, clearance: float, h2h: float, grid: float,
                       first: str = 'P') -> dict:
    """A pair's crossover at V on a straight stretch along u: the two legs swap
    sides. `s_in` is the side of u P lies on before the crossover (+1 left,
    -1 right); after it, the other. The FIRST diver runs its old line on L1,
    steps out at 45 degrees to its barrel (away from the other leg), dives, and
    jogs at 45 degrees on L2 onto its new line (the other's old one); the SECOND
    runs its old line on L1, jogs at 45 degrees over the first's new-layer leg
    to its barrel beside its new line, dives and steps back onto it. Both
    barrels stand on one side, staggered along u. Port of awx/pairs.crossover.
    `half` is half the pair's pitch, (L1's, L2's) where the two layers have
    pitches of their own.

    -> dict(entry={'P','N'}, exit={'P','N'}, poses=(in, out) on the centreline,
    legs={'P': [(points, 'L1'|'L2')], 'N': ...}, vias=[(x, y, 'P'|'N')],
    span=(along_in, along_out) from V)."""
    ul = math.hypot(*u)
    ux, uy = u[0] / ul, u[1] / ul
    lx, ly = -uy, ux

    def to_xy(x, y):
        return (V[0] + x * ux + y * lx, V[1] + x * uy + y * ly)

    h1, h2 = half if isinstance(half, tuple) else (half, half)
    yP0, yP1 = s_in * h1, -s_in * h2                   # P's line before, and after
    yF0 = yP0 if first == 'P' else -yP0                # the first diver's old line
    sg = 1.0 if yF0 > 0 else -1.0
    yS1 = sg * h2                                      # the second diver's new line
    vy = sg * via_half                                 # both barrels' offset
    jog1, jog2 = h1 + via_half, h2 + via_half          # a jog's reach (and its length along u at 45)
    need = max(via_size + clearance,
               (via_size / 2 + track / 2 + clearance) / math.sin(math.pi / 4),
               drill + h2h)
    dx = math.ceil(need / grid - 1e-9) * grid          # the stagger
    xa = -math.floor(dx / 2 / grid) * grid
    xb = xa + dx
    st1, st2 = abs(vy - yF0), abs(vy - yS1)            # a line-to-barrel step (45 degrees)
    x_in, x_out = min(xa - st1, xb - jog1), max(xa + jog2, xb + st2)
    step = grid / max(abs(ux), abs(uy))                # a grid step along u
    pose_in = math.floor(x_in / step + 1e-9) * step
    pose_out = math.ceil(x_out / step - 1e-9) * step
    F = [([(pose_in, yF0), (xa - st1, yF0), (xa, vy)], 'L1'),
         ([(xa, vy), (xa + jog2, -yS1), (pose_out, -yS1)], 'L2')]
    S = [([(pose_in, -yF0), (xb - jog1, -yF0), (xb, vy)], 'L1'),
         ([(xb, vy), (xb + st2, yS1), (pose_out, yS1)], 'L2')]
    legs = {'P': F, 'N': S} if first == 'P' else {'P': S, 'N': F}
    legs = {k: [([to_xy(*q) for q in pts], L) for pts, L in v] for k, v in legs.items()}
    va, vb = to_xy(xa, vy), to_xy(xb, vy)
    second = 'N' if first == 'P' else 'P'
    return dict(entry={'P': to_xy(pose_in, yP0), 'N': to_xy(pose_in, -yP0)},
                exit={'P': to_xy(pose_out, yP1), 'N': to_xy(pose_out, -yP1)},
                poses=(to_xy(pose_in, 0.0), to_xy(pose_out, 0.0)),
                legs=legs, vias=[(va[0], va[1], first), (vb[0], vb[1], second)],
                span=(pose_in, pose_out))


def crossover_copper(geo: dict, L1: str, L2: str, p_id: int, n_id: int, track,
                     via_size: float, drill: float, via_layers: List[str], via_type: str = 'through'):
    """(segments, vias) for a crossover's geometry on layers L1 -> L2; `track`
    is the legs' width, (L1's, L2's) where each layer has its own."""
    ids = {'P': p_id, 'N': n_id}
    lname = {'L1': L1, 'L2': L2}
    width = dict(zip(('L1', 'L2'), track if isinstance(track, tuple) else (track, track)))
    segs = []
    for k, runs in geo['legs'].items():
        for pts, L in runs:
            for a, b in zip(pts, pts[1:]):
                if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-9:
                    segs.append(Segment(a[0], a[1], b[0], b[1], width[L], lname[L], ids[k]))
    vias = [Via(x=x, y=y, size=via_size, drill=drill, layers=list(via_layers), net_id=ids[k],
                via_type=via_type) for x, y, k in geo['vias']]
    return segs, vias


def _board_clear(segs: Sequence[Segment], vias: Sequence[Via], pcb_data, config) -> str:
    """'' when the crossover's copper clears the board's other nets and the
    areas where the board allows none, else why not: check_drc.
    new_copper_refusal (moved there for the oracle's rescue vias, #2010) and the
    router's own keep-out gate. The pair map and the connector graze gate are not enough
    for given copper: the first arm shipped a barrel on the partner's pad
    (ethercat_ax58100 P0_TXOP, 0.134 mm into C36.2) and a leg 0.036 mm into a
    routed pair's track (berkeley_obsidian AD1_P / MGT_RX2_P)."""
    from check_drc import new_copper_refusal
    from single_ended_routing import _keepout_gate
    gate = _keepout_gate(pcb_data)
    return new_copper_refusal(segs, vias, pcb_data, config) or (gate(segs, vias) if gate else '')


# --------------------------------------------------------------- sites


def _sites(centerline: Sequence[Tuple[float, float, int]], span_in: float, span_out: float,
           margin_start: float, margin_end: float, grid: float, approach: float = 0.0):
    """Crossover sites along a centreline [(x, y, layer_idx)] in route order:
    (kind, V, u, L1 idx, L2 idx or None, arc position). Dives first, then
    straight-run sites nearest either end, then the rest of each run.

    A run site keeps `approach` of its run's straight line before its entry
    pose and after its exit pose: a span arrives at the entry, and leaves the
    exit, along the run through the router's setback there. An entry on the
    run's first point leaves the span no straight approach, and it loops round
    to arrive along the run and lays its legs across each other."""
    pts = [(float(x), float(y), int(L)) for x, y, L in centerline]
    if len(pts) < 2:
        return []
    arc = [0.0]
    for a, b in zip(pts, pts[1:]):
        arc.append(arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = arc[-1]
    dives, runs = [], []
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        if a[2] != b[2]:
            continue
        if seg_len < 1e-9:
            continue
        u = ((b[0] - a[0]) / seg_len, (b[1] - a[1]) / seg_len)
        step = grid / max(abs(u[0]), abs(u[1]))
        lo = max(arc[i] + span_in + approach, margin_start + span_in)
        hi = min(arc[i + 1] - span_out - approach, total - margin_end - span_out)
        if hi < lo - 1e-9:
            continue
        # grid-aligned positions along this run (the run starts on a grid point)
        k_lo = math.ceil((lo - arc[i]) / step - 1e-9)
        k_hi = math.floor((hi - arc[i]) / step + 1e-9)
        if k_hi < k_lo:
            continue
        ks = sorted({k_lo, k_hi, (k_lo + k_hi) // 2})
        for k in ks:
            t = k * step
            V = (a[0] + u[0] * t, a[1] + u[1] * t)
            runs.append((min(arc[i] + t, total - arc[i] - t), (V, u, a[2], arc[i] + t)))
    # dives: a layer change between consecutive points at (nearly) one position
    for i in range(1, len(pts) - 1):
        if pts[i][2] != pts[i + 1][2] and math.hypot(pts[i + 1][0] - pts[i][0],
                                                       pts[i + 1][1] - pts[i][1]) < 1e-6:
            a = pts[i - 1]
            seg_len = math.hypot(pts[i][0] - a[0], pts[i][1] - a[1])
            if seg_len < 1e-9:
                continue
            u = ((pts[i][0] - a[0]) / seg_len, (pts[i][1] - a[1]) / seg_len)
            if arc[i] - span_in < margin_start or arc[i] + span_out > total - margin_end:
                continue
            dives.append(('dive', (pts[i][0], pts[i][1]), u, pts[i][2], pts[i + 1][2], arc[i]))
    runs.sort(key=lambda r: r[0])
    return dives + [('run', V, u, L1, None, s) for _d, (V, u, L1, s) in runs]


# --------------------------------------------------------------- the rung


def _endpoint(p: Pt, n: Pt, layer_idx: int, coord) -> tuple:
    gp, gn = coord.to_grid(*p), coord.to_grid(*n)
    return (gp[0], gp[1], gn[0], gn[1], layer_idx, p[0], p[1], n[0], n[1])


def try_crossover(pcb_data, diff_pair, config, obstacles, base_obstacles, unrouted_stubs,
                  natural: dict, route_fn, verbose: bool = True) -> Optional[dict]:
    """The polarity ladder's crossover rung. `natural` is what the rejected
    no-swap route recorded (diff_pair_routing: 'xo_natural'): its simplified
    centreline in mm with layer indices, in ROUTE order, the endpoint tuples it
    ran between in that order, the physical-end directions forced at those ends
    (or None), and P's side at its start. `base_obstacles` is the single-track
    map; a caller that has none (route_diff_pair_with_obstacles takes None) has
    the crossover's copper checked against `obstacles`, the pair's own map,
    which is the stricter one -- as its connectors are. Returns a success result
    for the whole pair (both spans and the crossover), or None."""
    from routing_utils import build_layer_map
    from routing_config import GridCoord
    from obstacle_map import add_segments_list_as_obstacles, add_vias_list_as_obstacles, check_line_clearance
    from diff_pair_routing import (PoseGuide, _leg_width, _pair_via_offset, _min_via_center_distance, _own_hole_floor, layer_pair_spacing,
                                   centreline_extra_clearance, pose_router_of, _pn_tracks_cross_full, _neck_pair_partner_grazes)
    from via_span import via_layer_pair as _via_layer_pair, via_kind as _via_kind

    centerline = natural.get('centerline') or []
    if len(centerline) < 2:
        return None
    p_id, n_id = diff_pair.p_net_id, diff_pair.n_net_id
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)
    names = list(config.layers)
    single = base_obstacles if base_obstacles is not None else obstacles
    half = (config.track_width + config.diff_pair_gap) / 2
    # (a pair the board sizes layer by layer, #1936, has each layer's own pitch)
    spacing = layer_pair_spacing(config) if config.legs_at_layer_width else half
    halves = [spacing(l) if callable(spacing) else half for l in names]
    least = min(halves)
    hole = _own_hole_floor(config, p_id, n_id)     # a barrel off the other leg
    via_half = max(_pair_via_offset(config, least, p_id, n_id),
                   (config.via_size + config.clearance) / 2.0,
                   (config.via_size / 2 + max(config.clearance, hole) + config.track_width / 2 - least) / 0.7071 + 0.005)
    h2h = getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0
    clr = config.pair_clearance(p_id, n_id, names[0]) if hasattr(config, 'pair_clearance') else config.clearance
    via_pitch = _min_via_center_distance(config, p_id, n_id)
    via_layers = list(_via_layer_pair(config))
    shape = crossover_geometry((0.0, 0.0), (1.0, 0.0), 1, half, via_half, config.via_size, config.via_drill,
                               config.track_width, max(clr, hole), h2h, config.grid_step)
    span_in, span_out = -shape['span'][0], shape['span'][1]
    # How far along the path from either end a crossover's pose may stand: the
    # span between them needs the router's own setback at the crossover end
    # and a launch run of the same length from the original end's pose. The
    # router's setback is its configured one, else 4x the half-pitch
    # (diff_pair_routing._try_route_direction).
    cfg_sb = config.diff_pair_centerline_setback
    router_setback = cfg_sb if cfg_sb is not None else half * 4
    margin = 2 * router_setback + 2 * config.grid_step
    s_in = int(natural['p_sign'])
    src_ep, tgt_ep = natural['src_ep'], natural['tgt_ep']
    src_dir, tgt_dir = natural.get('src_forced'), natural.get('tgt_forced')
    second = second_search_on()
    if second and natural.get('crossed_end') == 'src':
        # The lay's legs crossed at its own START: that end's hand was misread
        # (two pads stacked in line with the route read noise) and the far
        # end's is the one to keep, so the path is taken the other way round:
        # the first span starts at the end that read true, the second arrives
        # at the misread one.
        centerline = list(reversed(centerline))
        s_in = -s_in
        src_ep, tgt_ep, src_dir, tgt_dir = tgt_ep, src_ep, tgt_dir, src_dir
    xclr = centreline_extra_clearance(config)
    track_layers = config.routable_layers()

    tried = 0
    pr, ends = pose_router_of(config, half), [(*coord.to_grid(*q[:2]), int(q[2])) for q in (centerline[0], centerline[-1])]
    ground = [PoseGuide(*a, *b, None, 1.0) for a, b in (ends, ends[::-1])]

    def options(site):
        """[(cost, site, option)] of a site's geometries: each other layer the
        run may lay track on for the crossover's far side (a dive's own layer
        only), each leg diving first. `cost`: what the ground leaves from the
        entry to the one end of the pair and from the exit to the other
        (PoseGuide); where it says none, for it rounds, such a site comes last."""
        kind, V, u, L1i, L2i_fixed, at = site
        L2s = [L2i_fixed] if L2i_fixed is not None else [i for i, l in enumerate(names) if i != L1i and l in track_layers]
        out = []
        for L2i in L2s:
            for first in ('P', 'N'):
                L1, L2 = names[L1i], names[L2i]
                # (one width for both legs on a layer: the most a rule of the
                # board asks of either there)
                track = tuple(max(_leg_width(config, n, l) for n in (p_id, n_id)) for l in (L1, L2))
                geo = crossover_geometry(V, u, s_in, (halves[L1i], halves[L2i]), via_half, config.via_size,
                                         config.via_drill, max(track), max(clr, hole), h2h, config.grid_step, first=first)
                left = [ground[e].left(pr, obstacles, *coord.to_grid(*((a + b) / 2 for a, b in zip(geo[q]['P'], geo[q]['N']))), L)
                        for e, (q, L) in enumerate((('entry', L1i), ('exit', L2i)))]
                out.append((math.inf if None in left else sum(left), site, (L2i, first, geo, track)))
        return out

    def copper_of(site, opt):
        """(tracks, vias) of an option that clears the checks before any routing, else None"""
        nonlocal tried
        L2i, first, geo, track = opt
        segs, vias = crossover_copper(geo, names[site[3]], names[L2i], p_id, n_id, track, config.via_size, config.via_drill, via_layers, via_type=_via_kind(config))
        tried += 1
        if not _intra_clear(segs, vias, p_id, n_id, config.via_size, clr, via_pitch, hole):
            return None
        # the crossover's own copper against the board: the single-track
        # map first (cheap; it holds the static obstacles, rule areas
        # and edge), then every other net's copper exactly
        if not all(check_line_clearance(single, s.start_x, s.start_y, s.end_x, s.end_y, layer_map[s.layer], config) for s in segs):
            return None
        if any(single.is_via_blocked(*coord.to_grid(v.x, v.y)) for v in vias) or _board_clear(segs, vias, pcb_data, config):
            return None
        return segs, vias

    via_mm = config.via_cost * REFERENCE_GRID_STEP
    layer_price = [cost / 1000 for cost in config.get_layer_costs()]
    path_price = 2 * sum(math.hypot(b[0] - a[0], b[1] - a[1]) * layer_price[int(a[2])] for a, b in zip(centerline, centerline[1:]))

    def price(res):
        """What the router's own prices make of a result: the mm of the pair's
        two lines, each at its layer's, and their vias. (Of a pair that others
        are timed to, a strobe or a clock, that is what its group is drawn out
        by as well: such a pair is asked for once more with its vias as much
        cheaper, route_diff_pair_with_obstacles.)"""
        own = (p_id, n_id)
        return (sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) * layer_price[layer_map[s.layer]]
                    for s in res['new_segments'] if s.net_id in own)
                + sum(v.net_id in own for v in res['new_vias']) * via_mm)

    steps = []

    def counted(*args, **kwargs):
        res = route_fn(*args, **kwargs)
        steps.append((res or {}).get('iterations') or 0)
        return res

    def attempt(site, opt):
        kind, V, u, L1i, _L2i_fixed, at = site
        L2i, first, geo, _track = opt
        L1, L2 = names[L1i], names[L2i]
        copper = copper_of(site, opt)
        if copper is None:
            return None
        segs, vias = copper
        done.add((round(V[0], 6), round(V[1], 6), L1i, L2i, first))
        if verbose:
            print(f"  Crossover: trying a {kind} site at ({V[0]:.2f},{V[1]:.2f}) {L1}->{L2}, "
                  f"{first} dives first ({at:.1f} mm along the path)")
        res = _route_spans(pcb_data, diff_pair, config, obstacles, base_obstacles, unrouted_stubs, counted,
                           geo, segs, vias, L1i, L2i, u, src_ep, tgt_ep, src_dir, tgt_dir, coord, xclr,
                           add_segments_list_as_obstacles, add_vias_list_as_obstacles,
                           s_in if second else None)
        if res is None:
            return None
        all_segs = res['new_segments']
        all_vias = res['new_vias']
        if _pn_tracks_cross_full(all_segs, pcb_data, p_id, n_id):
            if verbose:
                print("    crossover result: P/N tracks cross on one layer -- rejected")
            return None
        p_segs = [s for s in all_segs if s.net_id == p_id]
        n_segs = [s for s in all_segs if s.net_id == n_id]
        _necked, hard = _neck_pair_partner_grazes(
            p_segs, n_segs, config, pcb_data,
            p_vias=[v for v in all_vias if v.net_id == p_id],
            n_vias=[v for v in all_vias if v.net_id == n_id])
        if hard:
            if verbose:
                print("    crossover result: intra-pair clearance short -- rejected")
            return None
        # the whole result (both spans, their connectors and return
        # vias, and the crossover) against the board's other copper:
        # the spans' own gates allow a tolerance and a connector the
        # router necked can still graze where the crossover joins it
        why = _board_clear(all_segs, all_vias, pcb_data, config)
        if why:
            if verbose:
                print(f"    crossover result: {why} -- rejected")
            return None
        if verbose:
            print(f"  Crossover: routed at ({V[0]:.2f},{V[1]:.2f}) {L1}->{L2} "
                  f"after {len(done)} attempt(s)")
        res['crossover'] = {'at': (round(V[0], 4), round(V[1], 4)), 'layers': (L1, L2),
                            'first': first, 'kind': kind}
        return res

    done = set()

    def crossings(approach):
        """[(price, result)] of crossings that route, THE SITES TRIED IN THE
        ORDER OF WHAT THE GROUND SAYS THEY COST: the pair crosses where that
        costs least, not at the site nearest an end. What the ground does not
        say is that a pair may have to turn round once to arrive at its pads in
        the other order. One laid that loop round the pin between its own two
        pads, 7 mm a line longer than its crossing at the far end. So the first
        that routes is the one unless it costs more than the path itself with
        as many vias and a crossing's length; then it is the cheapest of a few.
        The rest are left once they have taken the steps of one search of the
        pair, for some spans take long to fail. `approach`: the straight line of
        its run that a run site keeps before its entry and after its exit."""
        found, before = [], sum(steps)
        sites = _sites(centerline, span_in, span_out, margin, margin, config.grid_step, approach=approach)
        for _cost, site, opt in sorted((o for site in sites for o in options(site)), key=lambda o: o[0]):
            if sum(steps) - before > SEARCH_STEPS * config.max_iterations:
                break
            if ((round(site[1][0], 6), round(site[1][1], 6), site[3], opt[0], opt[1]) in done
                    or any(math.dist(site[1], res['crossover']['at']) < APART for _price, res in found)):
                continue
            res = attempt(site, opt)
            if res is not None:
                found.append((round(price(res), 1), res))
                vias = sum(v.net_id in (p_id, n_id) for v in res['new_vias'])
                if len(found) == COMPARED or found[-1][0] <= path_price * 1.02 + vias * via_mm + span_in + span_out:
                    break
        return found

    # The second search runs only under `second_search` (a pair the hybrid escape
    # left uncoupled), after the first, with steps of its own.
    for approach in (0.0, router_setback + config.grid_step) if second else (0.0,):
        found = crossings(approach)
        if found:
            cost, best = min(found, key=lambda f: f[0])
            if verbose and len(found) > 1:
                print("  Crossover: of {} that route the cheapest taken, at ({:.2f},{:.2f}) {}->{}: {} mm with its vias, the first {}".format(
                    len(found), *best['crossover']['at'], *best['crossover']['layers'], cost, found[0][0]))
            return best
    if verbose:
        print(f"  Crossover: no site routed ({tried} geometry option(s), {len(done)} routed attempt(s))")
    return None


def _route_spans(pcb_data, diff_pair, config, obstacles, base_obstacles, unrouted_stubs, route_fn, geo,
                 xsegs, xvias,
                 L1i, L2i, u, src_ep, tgt_ep, src_dir, tgt_dir, coord, xclr,
                 add_segments_list_as_obstacles, add_vias_list_as_obstacles,
                 s_in=None) -> Optional[dict]:
    """Route the two same-hand spans around a laid crossover; the combined
    result, or None.

    With `s_in` (the second search) each span is laid with the crossover's
    hand -- P on side `s_in` going into it, the other side coming out --
    rather than a hand read off the span's far end, which is where a stacked
    end misreads one. Without it each span reads its own, as it always has.

    Obstacle maps: the ladder's own maps are never touched. Each span routes on
    a CLONE of the pair map (the router mutates the map it is given: endpoint
    exemptions, cleared source/target cells) with the crossover's barrels and
    inner jog pieces stamped at the pair map's centreline extra clearance, as
    committed copper is. The single-track map (`base_obstacles`, the connector
    checks) is passed as is: the spans' connectors JOIN the crossover's outer
    legs, and the pair's own copper there must not block them; the intra-pair
    and crossing gates on the combined copper guard P against N."""
    ent, ext = geo['entry'], geo['exit']
    entry_ep = _endpoint(ent['P'], ent['N'], L1i, coord)
    exit_ep = _endpoint(ext['P'], ext['N'], L2i, coord)
    # the crossover's barrels and its inner (jog) pieces block both spans;
    # its outer straight runs end at the spans' own endpoints and stay open
    ends = [ent['P'], ent['N'], ext['P'], ext['N']]

    def touches_end(s):
        return any(math.hypot(s.start_x - e[0], s.start_y - e[1]) < 1e-6 or
                   math.hypot(s.end_x - e[0], s.end_y - e[1]) < 1e-6 for e in ends)
    inner = [s for s in xsegs if not touches_end(s)]

    obs1 = obstacles.clone()
    add_vias_list_as_obstacles(obs1, xvias, config, extra_clearance=xclr)
    add_segments_list_as_obstacles(obs1, inner, config, extra_clearance=xclr)
    hand1 = {} if s_in is None else {'force_hand': s_in}
    hand2 = {} if s_in is None else {'force_hand': -s_in}
    first = route_fn(pcb_data, diff_pair, config, obs1, base_obstacles, unrouted_stubs,
                     endpoints=(src_ep, entry_ep), forced_source_dir=src_dir,
                     forced_target_dir=(-u[0], -u[1]), swap_allowed_ends=(), force_no_swap=True,
                     **hand1)
    if not first or first.get('failed') or first.get('probe_blocked'):
        print("    span 1 (start -> crossover) did not route")
        return None
    obs2 = obstacles.clone()
    add_vias_list_as_obstacles(obs2, list(xvias) + list(first.get('new_vias', [])), config, extra_clearance=xclr)
    add_segments_list_as_obstacles(obs2, inner + list(first.get('new_segments', [])), config, extra_clearance=xclr)
    second = route_fn(pcb_data, diff_pair, config, obs2, base_obstacles, unrouted_stubs,
                      endpoints=(exit_ep, tgt_ep), forced_source_dir=(u[0], u[1]),
                      forced_target_dir=tgt_dir, swap_allowed_ends=(), force_no_swap=True,
                      **hand2)
    if not second or second.get('failed') or second.get('probe_blocked'):
        print("    span 2 (crossover -> end) did not route")
        return None
    out = dict(first)
    out['new_segments'] = list(first.get('new_segments', [])) + list(xsegs) + list(second.get('new_segments', []))
    out['new_vias'] = list(first.get('new_vias', [])) + list(xvias) + list(second.get('new_vias', []))
    out['iterations'] = first.get('iterations', 0) + second.get('iterations', 0)
    for k in ('p_end', 'n_end', 'tgt_stub_dir', 'end_stub_dir', 'tgt_layer_name', 'target_base_dir',
              'p_tgt_stub_length', 'n_tgt_stub_length'):
        if k in second:
            out[k] = second[k]
    for k in ('p_path', 'n_path', 'simplified_path', 'raw_astar_path', 'centerline_path_grid'):
        if isinstance(first.get(k), list) and isinstance(second.get(k), list):
            out[k] = list(first[k]) + list(second[k])
    out['gnd_vias_not_placed'] = (list(first.get('gnd_vias_not_placed') or [])
                                  + list(second.get('gnd_vias_not_placed') or []))
    out['polarity_swap_needed'] = False
    out.pop('polarity_fixed', None)
    out.pop('swap_target_pads', None)
    return out
