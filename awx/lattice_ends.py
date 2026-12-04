"""lattice_ends.py -- THE ENDS ON THE BALL LATTICE: the parts the group's lattice (lattice_group) is built from.

Each array is a half-pitch lattice a layer (lattice_array). A lane is a path from its ball: along the pads' layer, at
most one via (on any point a via fits: clear of the pads of every layer, of other lanes' tracks on every layer, a
via's spacing from other vias), then along another layer, to the array's edge. One lane a point.
THE OTHER BALLS are served by ONE PLAN (serve): every supply ball and every other signal ball its own copper -- a
kept via site, a strap to a served neighbour, a via in its pad -- and every change of the lattice's state passes ONE
GATE (settle), which reads every such ball again on the state as it stands and takes the change back where one is
cut off; an audit (audit) and a reading of the drawn copper (read_back) say so independently.
A lane is routed by a shortest path (route) under a cost in vias; what an end costs the rest of the chain -- a blocked
front, something between a rigid end's exits, a face with no room, a lane too short for a change of layer -- is read
by Fronts, Ways, Rooms and short_len, each as the bus step's own later stages read it."""
import collections
import heapq
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import lattice_array as RE  # noqa: E402

# ================================ THE ONE SETTING ================================
# Every rule below is on for every board.
# The unit is ONE VIA. Where a price or a length comes from the board's own rules it is computed from them; the rest
# are named JUDGEMENTS here, not hidden in a run's command line.
VIA = 1.0
# -- what a lane's own copper costs
STEP_MM = 0.5   # JUDGEMENT: a millimetre of track inside an array is worth half a via (a step
STEP = 0           #   of the lattice then costs by its length)
INPAD = 6.0       # JUDGEMENT: a lane's own via in its pad is a last resort
PLANE = 0.3       # JUDGEMENT: a step on an inner layer that carries a pour, this much more
PAT = 0.3           # JUDGEMENT: a via off its ball's own site of the pattern (the diagonal outward)
SITEC = 0.5       # JUDGEMENT: a track on a place another ball's via wants
SOFT, RIP = 0.15, 1.5
WHY = False                         # (a reader's: each ball left with no copper, and why)
# -- what the lanes cost each other
ALIGN = 0.6       # JUDGEMENT: a lane's two ends apart round their arrays, a standard deviation
CROSS = 1.0       # two lanes out of order on one layer throughout: one of them dips
XPART = 0.5       # two lanes out of order that share a layer at an end: ONE change of layer between
#                                     the two, half to each
CHANGE = 1.0     # a lane's ends on two layers: its change of layer
# -- what an end costs the rest of the chain
RIGID = 2.0                         # JUDGEMENT: an end the lanes' route must repair costs the via it adds there and
#                                     as much again -- that end has no layer of its own to give
# (THE FRONT OF AN EXIT -- its straight run out of the array on its layer, read as the standard ends model reads it,
# whole_ends._front: blocked with room for a via before the block, FRONT; with none, FRONT2)
FRONT, FRONT2 = RIGID, 50
# (THE WAY BETWEEN A LANE'S TWO EXITS on the pads' layer: an end there with no via is rigid, and costs this where a
# keep-out of that layer, or a part of more than two pads on it -- JUDGEMENT -- stands in the box the two exits span)
WAY = RIGID
# (A BUS NET WITH A PAD OF ANOTHER PART ON ANOTHER LAYER INSIDE THE ARRAY'S OWN BOX -- a termination or a pull under the
# array: only this step can leave that pad a via to join, so the end there HAS one: no price, a thing that must be)
PULL = 30
# (A PAIR'S HANDS: its P leg on one side of its travel leaving, the other arriving, is a crossover -- a dive and back)
HANDS = 2.0
# (THE ROOM IN FRONT OF A FACE: the lanes leaving by a face turn along it side by side in the depth between it and what
# stands in front -- drilled pads on every layer, pads and keep-outs on their layer. A face holds depth / lane pitch
# lanes; each lane leaving by a face that holds more pays this for each lane over)
CROWD = 1.0
# (NO RUN ALONG THE ARRAY'S OUTSIDE: in the ring round the balls a step along the face costs a via -- a lane leaves
# straight out; one step sideways brings a pair's tips together)
RING = 1.0
# (A SHORT LANE CHANGES NO LAYER: a change stands outside both arrays' face zones with a via's room of its own -- the
# lanes' route's own sizes, short_len. A lane whose exits are nearer than that, MEASURED ALONG THE WAY BETWEEN ITS TWO
# PARTS as the route measures a lane's window, has no place for one: its ends on two layers cost SHORT_COST)
SHORT, SHORT_COST = 1.0, 30.0
BACK = 0           # (off: the step's own price keeps a lane from crawling to an exit behind its ball)
# -- the structure
PADVIA = True           # a via in a pad where the fab ladder has one that fits
VIA_BESIDE = True    # a via beside a track by the rule a track beside a via has
EDGEVIA = True         # an outer-row ball's via straight off the edge, as the standard field drops it
OTHERS_VIA = True    # every other signal ball a via of its own, as a supply ball's
SUPPLY_DRAWN = True     # the supply balls' (and the other balls') copper drawn with the lanes'
SURF = True               # the lanes on the pads' layer at both ends chosen exactly first
TIES, FENCE = 0, 0
FACE_DIR = {'E': 'right', 'W': 'left', 'N': 'up', 'S': 'down'}
NRMV = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}



def sites_of(R, b):
    """the points a via of ball b may stand on beside it: the four in the gaps round it -- and, of a ball of the
    array's outer row or column, the one straight off the edge (EDGEVIA)"""
    out = [(b[0] + a_, b[1] + c_) for a_, c_ in DIAG]
    if EDGEVIA:
        if b[0] == 2:
            out.append((1, b[1]))
        if b[0] == R.ni - 3:
            out.append((R.ni - 2, b[1]))
        if b[1] == 2:
            out.append((b[0], 1))
        if b[1] == R.nj - 3:
            out.append((b[0], R.nj - 2))
    # (...none whose stub from the ball does not clear a pad on the pads' layer)
    cut_ = R.cut[R.pad_layer]
    if cut_:
        out = [s_ for s_ in out if (b, s_) not in cut_]
    return out


def balls_by(R, s):
    """the lattice points whose ball could have its via on site s: diagonally beside it, and straight inside it"""
    return [(s[0] + a_, s[1] + c_) for a_, c_ in DIAG] + ([(s[0] + a_, s[1] + c_) for a_, c_ in ORTH] if EDGEVIA else [])


def via_off(rules, h):
    """how far a track a lattice step h from a via's centre is drawn off it: (on the pads' layer, on another layer).
    On the pads' layer what the fan-out's own rule lacks, and a hair -- pads stand either side of it. On another layer
    what the lanes' route's audit asks of a lane beside a via: half its track, the hug clearance, half a grid step
    (plan_audit's static bar)"""
    fan = rules['via_size'] / 2 + rules['clearance'] + rules['fan_track'] / 2
    lane = rules['via_size'] / 2 + rules['clearance'] + 0.005 + rules['track'] / 2 + rules.get('grid', 0.025) / 2
    return (fan - h + 0.002) if fan - h + 0.002 > 0 else 0.0, max(fan, lane) - h + 0.002


def behind(R, p, ball_xy, to_xy):
    """how far (mm) the exit p of array R stands behind its ball, along the way from the ball to `to_xy`"""
    dx, dy = to_xy[0] - ball_xy[0], to_xy[1] - ball_xy[1]
    n_ = math.hypot(dx, dy) or 1.0
    q = R.xy(p)
    return -((q[0] - ball_xy[0]) * dx + (q[1] - ball_xy[1]) * dy) / n_


def short_len(rules, pair=False):
    """the least length between a lane's two exits, along the way between its two parts, that leaves a change of layer
    a place -- the lanes' route's own sizes: braid.VIA_NEED and LANE_MIN, whole_solve's FACE_ZONE at each end (three via
    rooms and a lane pitch) and a change's own room (two via rooms; a pair's, its own pitch more)"""
    vneed = rules['via_size'] / 2 + rules['clearance'] + 0.005 + rules['track'] / 2 + 0.03
    pitch = rules['track'] + rules['clearance'] + 0.005 + 0.02
    return SHORT * (8 * vneed + 2 * pitch + (pitch if pair else 0.0))


def along(a, b, d):
    """how far point b stands from point a along the unit direction d (mm, unsigned): a lane's length as the lanes'
    route measures its window -- along the way between its two parts, not along the lane"""
    return abs((b[0] - a[0]) * d[0] + (b[1] - a[1]) * d[1])
def hand_sign(d, p_pt, n_pt, arriving=False):
    """+1 / -1: the side of the travel the P leg lies on at a pair's end -- leaving along the escape direction d, or
    arriving against it (pairs.hand); 0 undecided"""
    dx, dy = (-d[0], -d[1]) if arriving else (d[0], d[1])
    c = dx * (p_pt[1] - n_pt[1]) - dy * (p_pt[0] - n_pt[0])
    return 0 if abs(c) < 1e-6 else (1 if c > 0 else -1)
ORTH = ((1, 0), (-1, 0), (0, 1), (0, -1))
DIAG = ((1, 1), (1, -1), (-1, 1), (-1, -1))


class Resv:
    """the other nets' via sites: each item (a net, or a group of a poured net's balls that can tie) one site"""

    def __init__(self):
        self.items, self.match = {}, {}

    def aug(self, it, seen, taken):
        for s in self.items[it]:
            if s in seen or taken(s):
                continue
            seen.add(s)
            if s not in self.match or self.aug(self.match[s], seen, taken):
                self.match[s] = it
                return True
        return False

    def give_up(self, sites, taken):
        keep = dict(self.match)
        its = [self.match.pop(s) for s in sites if s in self.match]
        tk = lambda s: s in sites or taken(s)
        for it in its:
            if not self.aug(it, set(), tk):
                self.match = keep
                return False
        return True


def seg_dist(q, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / L2))
    return math.hypot(q[0] - a[0] - t * vx, q[1] - a[1] - t * vy)


class Fronts:
    """what stands in front of an exit of an array, a layer: 0 clear, 1 blocked with room for a via before the block,
    2 blocked -- the standard ends model's own reading (whole_ends._front), asked once a (layer, point) with no net
    its own, and again for a net only where that is blocked (a net's own pads are no block to it)"""

    def __init__(self, env, pcb, kids):
        import awx_settings
        self.given = lambda: awx_settings.given(env)
        with self.given():
            import rules as _rules
            _rules.install_defaults()
            import whole_ends
        self.we, self.pcb, self.kids = whole_ends, pcb, frozenset(kids)
        self.memo, self.n, self.t = {}, 0, 0.0
        # (a net's own pads on the board, a part: only a net with one beside an exit reads that exit otherwise than
        # the rest do)
        self.own = collections.defaultdict(list)
        for ref, fp in pcb.footprints.items():
            for q in fp.pads:
                if q.net_id:
                    self.own[q.net_id].append((ref, q.global_x, q.global_y, max(q.size_x, q.size_y) / 2))
        self.reach = whole_ends.FRONT_REACH + 0.5

    def skip(self, st, k):
        """the parts a lane of the bus `st` runs to from its end k: their pads no block to it (whole_ends.own_parts)"""
        with self.given():
            return self.we.own_parts(st, k)

    def ask(self, R, skip, net, L, p):
        import types
        t_ = time.time()
        m = types.SimpleNamespace(direction=FACE_DIR[R.face(p)], exit_pt=R.xy(p), layer=L, kind='surface')
        with self.given():
            lev = self.we._front(self.pcb, net, m, self.kids, skip)[0]
        self.n += 1
        self.t += time.time() - t_
        return lev

    def level(self, R, skip, net, L, p):
        key = (R.ref, skip, L, p)
        lev = self.memo.get(key)
        if lev is None:
            lev = self.memo[key] = self.ask(R, skip, -1, L, p)
        if not lev:
            return 0
        key = (R.ref, skip, L, p, net)
        if key not in self.memo:
            x_, y_ = R.xy(p)
            near = any(ref != R.ref and math.hypot(qx - x_, qy - y_) - r_ < self.reach for ref, qx, qy, r_ in self.own.get(net, ()))
            self.memo[key] = self.ask(R, skip, net, L, p) if near else lev
        return self.memo[key]


class Ways:
    """what stands on the pads' layer between the arrays, read once off the board, as boxes each grown by a track's
    bar: the keep-out areas that keep tracks off that layer (the router's: rule areas and mask artwork, each at its own
    clearance) and the parts of more than two pads on it -- no pad of the bus's own parts"""

    def __init__(self, env, pcb, layers, pl, rules, own_refs):
        import awx_settings
        bar = rules['clearance'] + rules['track'] / 2
        with awx_settings.given(env):
            import rules as _rules
            _rules.install_defaults()
            import plan_audit
            kos = list(zip(plan_audit.keepout_areas(pcb, layers), plan_audit.keepout_clearances(pcb, layers)))
        self.boxes = []
        for i_, ((_poly, _holes, ls_, bx), c_) in enumerate(kos):
            if pl in ls_:
                g_ = (rules['clearance'] if c_ is None else c_) + rules['track'] / 2
                self.boxes.append((float(bx[0]) - g_, float(bx[1]) - g_, float(bx[2]) + g_, float(bx[3]) + g_, f'keep-out {i_}'))
        for ref, fp in pcb.footprints.items():
            if ref in own_refs:
                continue
            ps = [q for q in fp.pads if q.drill or pl in q.layers or '*.Cu' in q.layers]
            if len(ps) > 2:
                self.boxes.append((min(q.global_x - q.size_x / 2 for q in ps) - bar, min(q.global_y - q.size_y / 2 for q in ps) - bar,
                                   max(q.global_x + q.size_x / 2 for q in ps) + bar, max(q.global_y + q.size_y / 2 for q in ps) + bar, ref))
        self.memo = {}

    def between(self, p, q, m=0.3):
        """the names of what stands in the box the points p and q span, grown by m"""
        key = (round(p[0], 3), round(p[1], 3), round(q[0], 3), round(q[1], 3))
        got = self.memo.get(key)
        if got is None:
            x0, x1, y0, y1 = min(p[0], q[0]) - m, max(p[0], q[0]) + m, min(p[1], q[1]) - m, max(p[1], q[1]) + m
            got = self.memo[key] = tuple(nm for bx0, by0, bx1, by1, nm in self.boxes if bx1 > x0 and bx0 < x1 and by1 > y0 and by0 < y1)
        return got


class Rooms:
    """the free depth straight out of each face of an array, read once off the board: to another part's DRILLED pads (they
    stand on every layer), and on a layer to its pads there and that layer's keep-outs too -- each grown by a track's
    bar; the median over the face's exits, 9 mm where nothing stands"""

    def __init__(self, pcb, rules, own_refs, ways=None):
        bar = rules['clearance'] + rules['track'] / 2
        self.pitch = rules.get('lane_pitch') or (rules['track'] + rules['clearance'])
        self.boxes = []         # (x0, y0, x1, y1, drilled, its layers)
        for ref, fp in pcb.footprints.items():
            if ref in own_refs:
                continue
            for q in fp.pads:
                self.boxes.append((q.global_x - q.size_x / 2 - bar, q.global_y - q.size_y / 2 - bar, q.global_x + q.size_x / 2 + bar,
                                   q.global_y + q.size_y / 2 + bar, bool(q.drill) or '*.Cu' in q.layers, frozenset(q.layers)))
        self.kos = {}           # layer -> its keep-outs' boxes (Ways')
        self.memo = {}

    def keepouts(self, L, boxes):
        self.kos[L] = [b_[:4] for b_ in boxes if str(b_[4]).startswith('keep-out')]

    def depth(self, R, f, L=None):
        """the depth in front of face f of array R: on layer L, or (None) to what stands on every layer"""
        key = (R.ref, f, L)
        if key in self.memo:
            return self.memo[key]
        n = NRMV[f]
        ds = []
        for i in range(R.ni):
            for j in range(R.nj):
                p = (i, j)
                if not R.edge(p) or R.face(p) != f or (i in (0, R.ni - 1) and j in (0, R.nj - 1)):
                    continue
                x, y = R.xy(p)
                best = 9.0
                for x0, y0, x1, y1, dr, ls in self.boxes + [b_ + (False, frozenset([L])) for b_ in self.kos.get(L, ())]:
                    if not (dr or (L is not None and L in ls)):
                        continue
                    if n[0] == 0:
                        if x0 <= x <= x1:
                            d = (y0 - y) if n[1] > 0 else (y - y1)
                            if -0.3 < d < best:
                                best = max(d, 0.0)
                    elif y0 <= y <= y1:
                        d = (x0 - x) if n[0] > 0 else (x - x1)
                        if -0.3 < d < best:
                            best = max(d, 0.0)
                ds.append(best)
        ds.sort()
        got = ds[len(ds) // 2] if ds else 9.0
        # (nothing within 9 mm of the face: no limit to the lanes it holds)
        got = self.memo[key] = 1e6 if got >= 9.0 - 1e-9 else got
        return got

    def cap(self, R, f, L=None):
        return self.depth(R, f, L) / self.pitch


def pat_site(R, b):
    """ball b's own via site of THE PATTERN: beside it on the diagonal away from the array's middle -- every ball its
    own, none shared (a dog-bone fanout's rule)"""
    return (b[0] + (1 if 2 * b[0] >= R.ni - 1 else -1), b[1] + (1 if 2 * b[1] >= R.nj - 1 else -1))


def prepare(R, pcb, layers, rules, bus_pads, plane_nets, sign):
    trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
    R.rules = rules
    R.step = STEP if STEP > 0 else STEP_MM * R.h         # (a step of this array's lattice, in vias)
    # (THE POINTS TOO NEAR A VIA FOR ANOTHER: every step off it, of the eight round it, shorter than a via and the
    # clearance -- by this array's own half pitch and the board's rules. Along a row or a column always; on the
    # diagonal where the pitch is that fine. Two vias, whoever's and of whatever nets, stand on no two such points)
    R.vnear = tuple((a_, c_) for a_ in (-1, 0, 1) for c_ in (-1, 0, 1) if (a_, c_) != (0, 0)
                    and math.hypot(a_ * R.hx, c_ * R.hy) < via + clr - 1e-6)
    # (...and a via inside a FILLED copper drawing of another net -- a tab, a net tie's bridge -- clears its strokes and
    # shorts it all the same: asked of the gate the fan-out engines ask, check_drc.FilledCopperGate)
    from check_drc import FilledCopperGate
    gate_ = FilledCopperGate(pcb)
    fill_ = {}

    def in_fill(s_, net):
        key = (s_, net)
        if key not in fill_:
            q_ = R.xy(s_)
            fill_[key] = bool(gate_) and gate_.via_hit(q_[0], q_[1], via, net, clr) is not None
        return fill_[key]
    R.occ = {L: {} for L in layers}
    R.vias = {}
    R.routes = {}
    R.sign = sign
    # (the board's own tracks: a point beside one is closed on its layer, and to a via)
    x0, y0 = R.xy((0, 0))
    x1, y1 = R.xy((R.ni - 1, R.nj - 1))
    # (...and a via goes through EVERY copper layer: a track or a part's drawn copper on a layer the lanes do not use, or
    # a pad there, stands in its way all the same)
    all_cu = set(pcb.board_info.copper_layers or ())
    for s in pcb.segments:
        if s.layer not in all_cu:
            continue
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        if max(a[0], b[0]) < x0 - 1 or min(a[0], b[0]) > x1 + 1 or max(a[1], b[1]) < y0 - 1 or min(a[1], b[1]) > y1 + 1:
            continue
        for i in range(R.ni):
            for j in range(R.nj):
                dq = seg_dist(R.xy((i, j)), a, b) - s.width / 2
                if s.layer in R.free and dq < trk / 2 + clr - 1e-6:
                    R.free[s.layer].discard((i, j))
                if dq < via / 2 + clr - 1e-6:
                    R.site_ok.discard((i, j))
                    R.site_nets.pop((i, j), None)
    off_ = [l_ for l_ in all_cu if l_ not in R.free]
    if off_:
        for fp_ in pcb.footprints.values():
            for p in fp_.pads:
                if p.pad_type == 'np_thru_hole' or not (p.drill or '*.Cu' in p.layers or any(l_ in p.layers for l_ in off_)):
                    continue
                if not (x0 - 1 <= p.global_x <= x1 + 1 and y0 - 1 <= p.global_y <= y1 + 1):
                    continue
                for i in range(R.ni):
                    for j in range(R.nj):
                        if RE.pad_gap(p, R.xy((i, j))) < via / 2 + clr - 1e-6:
                            if (i, j) in R.site_ok and p.net_id:
                                R.site_ok.discard((i, j))
                                R.site_nets[(i, j)] = p.net_id
                            elif R.site_nets.get((i, j)) != p.net_id:
                                R.site_ok.discard((i, j))
                                R.site_nets.pop((i, j), None)
    # (where round the array a point of its edge stands: the arc from the point facing the other array, signed to
    # one side of the trunk for both arrays alike)
    W, H = x1 - x0, y1 - y0
    P = 2 * (W + H)

    def s_of(q):
        d = {'N': abs(q[1] - y0), 'E': abs(q[0] - x1), 'S': abs(q[1] - y1), 'W': abs(q[0] - x0)}
        f = min(d, key=d.get)
        return {'N': q[0] - x0, 'E': W + (q[1] - y0), 'S': W + H + (x1 - q[0]), 'W': 2 * W + H + (y1 - q[1])}[f]
    cx, cy = R.c
    ts = [(x1 - cx) / R.d[0]] if R.d[0] > 1e-9 else [(x0 - cx) / R.d[0]] if R.d[0] < -1e-9 else []
    ts += [(y1 - cy) / R.d[1]] if R.d[1] > 1e-9 else [(y0 - cy) / R.d[1]] if R.d[1] < -1e-9 else []
    tt = min(ts)
    s0 = s_of((cx + tt * R.d[0], cy + tt * R.d[1]))
    nrm = (-R.d[1], R.d[0])

    def tco(n):
        q = R.xy(n)
        ds = abs(s_of(q) - s0)
        arc = min(ds, P - ds)
        side = (q[0] - cx) * nrm[0] + (q[1] - cy) * nrm[1]
        return sign * math.copysign(arc, side)
    R.t = {n: tco(n) for i in range(R.ni) for j in range(R.nj) for n in [(i, j)] if R.edge(n)}
    # (a via IN a pad, PADVIA: the size the standard engine lays there -- clamp_via_to_pad on the fab ladder -- and
    # only where that via stands within the pad)
    R.inpad = {}
    if PADVIA:
        from bga_fanout.geometry import clamp_via_to_pad
        from list_nets import escalation_rungs
        floors_ = escalation_rungs(len(pcb.board_info.copper_layers or ()) or 4)
        # (...and no finer than the board's own declared minimums: nothing here lowers them, as a route step's writeback
        # does for a via it lays below them)
        from list_nets import board_constraint
        src_ = getattr(pcb, 'source_path', '') or ''
        lo_ = [(board_constraint(src_, k_) or 0.0) if src_ else 0.0
               for k_ in ('min_via_diameter', 'min_via_annular_width', 'min_through_hole_diameter')]
        for p in R.pads:
            cs_, cd_ = clamp_via_to_pad(via, rules['via_drill'], p, floors_)[:2]
            if cs_ and cd_ and cs_ <= min(p.size_x, p.size_y) + 1e-6:
                R.inpad[R.ball[p.pad_number]] = (cs_, cd_)
    # ---- the other nets' sites
    R.resv = Resv()
    R.others = {}
    R.local = {}
    valid = lambda s, net: (s in R.site_ok or R.site_nets.get(s) == net) and not in_fill(s, net)
    by = collections.defaultdict(list)
    npads = collections.Counter(q.net_id for fp in pcb.footprints.values() for q in fp.pads)
    for p in R.pads:
        # (a net of one pad on the whole board joins nothing: a ball left unconnected wants no way out)
        if p.net_id and (R.ref, p.pad_number) not in bus_pads and npads[p.net_id] > 1:
            by[p.net_id].append(p)
    for net, pads in by.items():
        if net in plane_nets:
            # (a poured net: the balls that can tie -- neighbours along a row or a column -- are one group)
            pts = {R.ball[p.pad_number]: p for p in pads}
            seen = set()
            for b0 in pts:
                if b0 in seen:
                    continue
                grp, stack = [], [b0]
                seen.add(b0)
                while stack:
                    b = stack.pop()
                    grp.append(b)
                    for a_, c_ in ORTH:
                        nb = (b[0] + 2 * a_, b[1] + 2 * c_)
                        # (two neighbours tie only where the board leaves the strap between them room)
                        mid_ = (b[0] + a_, b[1] + c_)
                        if TIES != 2 and nb in pts and nb not in seen and mid_ in R.free[R.pad_layer] \
                                and (b, mid_) not in R.cut[R.pad_layer] and (mid_, nb) not in R.cut[R.pad_layer]:   # (TIES: every poured ball a site of its own)
                            seen.add(nb)
                            stack.append(nb)
                for b in grp:
                    for a_, c_ in ORTH:
                        if TIES == 1 and (b[0] + 2 * a_, b[1] + 2 * c_) in pts:
                            R.free[R.pad_layer].discard((b[0] + a_, b[1] + c_))     # (the strap between two tied balls)
                own_ = {pat_site(R, b) for b in grp} if PAT else set()
                R.resv.items[(net, b0)] = sorted({s_ for b in grp for s_ in sites_of(R, b) if valid(s_, net)},
                                                 key=lambda s_: (s_ not in own_, s_))
                if PADVIA:
                    # (PADVIA: ...or a via IN one of its balls' pads, as the standard field drops a plane ball's --
                    # asked for after the sites beside the balls)
                    R.resv.items[(net, b0)] += sorted(b for b in grp if b in R.inpad and valid(b, net))
        elif OTHERS_VIA:
            # (every ball of another signal net a via site of its own, as a poured ball that ties to none)
            for p in pads:
                b = R.ball[p.pad_number]
                own_ = {pat_site(R, b)} if PAT else set()
                R.resv.items[(net, b)] = sorted({s_ for s_ in sites_of(R, b) if valid(s_, net)}, key=lambda s_: (s_ not in own_, s_))
                if PADVIA and b in R.inpad and valid(b, net):
                    R.resv.items[(net, b)].append(b)
        else:
            R.others['#' + str(net)] = (net, pads)      # (one of its balls must get out: a lane of its own, any way)
            # (where it has to go: a pad of its net within 3 mm of the array is a part beside it -- it goes there, and
            # the bus's lanes farther out are no fence to it)
            tg = [(q.global_x, q.global_y) for fp in pcb.footprints.values() if fp.reference != R.ref for q in fp.pads if q.net_id == net]
            near_ = [g for g in tg if max(x0 - g[0], g[0] - x1, y0 - g[1], g[1] - y1, 0.0) <= 3.0]
            R.local['#' + str(net)] = near_
    # (THE PATTERN's sites, each its ball's: of every ball that joins something, where a via fits for its net)
    R.pat_of = {}
    if PAT:
        for p in R.pads:
            if p.net_id and npads[p.net_id] > 1:
                b_ = R.ball[p.pad_number]
                s_ = pat_site(R, b_)
                if valid(s_, p.net_id):
                    R.pat_of[s_] = b_
    if EDGEVIA:
        # (...and the places no gap between the balls passes: a ball's own pad, where a via fits in it, and the point
        # straight off the edge of an outer ball. A track on another layer along a ROW OF BALLS stands on them, ball
        # after ball; along the gap beside the row it stands on none)
        for p in R.pads:
            if p.net_id and npads[p.net_id] > 1:
                b_ = R.ball[p.pad_number]
                for s_ in sites_of(R, b_)[4:] + ([b_] if b_ in R.inpad else []):
                    if valid(s_, p.net_id):
                        R.pat_of.setdefault(s_, b_)
    R.unserved0 = [it for it in R.resv.items if not R.resv.aug(it, set(), lambda s: False)]
    R.valid = valid
    R.plane_nets = set(plane_nets)
    R.sup = {R.ball[p.pad_number]: net for net, pads in by.items() if OTHERS_VIA or net in plane_nets or len(pads) > 1 for p in pads}
    R.free0 = set(R.free[R.pad_layer])
    R.un0 = unserved(R)


def serve(R):
    """THE SUPPLY BALLS' COPPER, PLANNED on the lattice as it stands -- the ONE reading of it. The check asks it which
    balls it leaves (unserved); the drawing lays exactly what it plans (supply_copper): a ball the check calls served
    is a ball that gets its copper.

    Of every ball of a net that ties (a poured net's, or a net with several balls on this array). One via a site,
    one net a via. In this order, what MUST be before what is only better:
    1. what the lanes were held to: each group of tied balls its kept site, a via there;
    2. every ball a strap reaches from a served ball of its net, on the pads' layer -- beside ONE via a strap is
       drawn a hair off it, between two it does not fit;
    3. each ball still left a via: on a site a ball of its net put one on, else a free site beside it that no other
       net's group is kept and where a via closes no strap planned, else in its pad where pad vias count -- the ball
       with the fewest such sites first -- and the straps from it (2) again;
    4. a poured net's ball that hangs on a strap a via of its own, where one stands so without closing a strap.

    (vnet {site: its via's net}, own {ball: its via's site, or the ball it straps to}, the balls left)"""
    pl = R.pad_layer
    occ, match, sup, vias_l = R.occ, R.resv.match, R.sup, R.vias
    occ_pl, tight, free0, valid, inpad = occ[pl], R.tight, R.free0, R.valid, R.inpad
    vnet, own, tk, mids = {}, {}, {}, {}

    def free(s):
        """no lane's copper keeps a via off site s -- nor does a via planned here: where the rules leave no room
        beside a via, a lane's track a step beside s with a planned via past it"""
        v = tk.get(s)
        if v is None:
            v = tk[s] = not taken(R, s)
        if v and tight and vnet:
            for a_, c_ in ORTH:
                if (s[0] + 2 * a_, s[1] + 2 * c_) in vnet:
                    nb = (s[0] + a_, s[1] + c_)
                    if any(occ[L].get(nb) is not None for L in occ):
                        return False
        return v

    def spaced(s):
        """no via stands too near s for one there: none planned here, no lane's (R.vnear)"""
        for a_, c_ in R.vnear:
            q_ = (s[0] + a_, s[1] + c_)
            if q_ in vnet or q_ in vias_l:
                return False
        return True

    def closes(s):
        """a via on s would close a strap planned: one beside s with a via on its other side"""
        if tight and mids:
            for a_, c_ in ORTH:
                if (s[0] + a_, s[1] + c_) in mids:
                    far = (s[0] + 2 * a_, s[1] + 2 * c_)
                    if far in vias_l or far in vnet:
                        return True
        return False

    def spread(b0):
        """every ball a strap reaches from the served ball b0"""
        stack = [b0]
        while stack:
            b = stack.pop()
            net = sup[b]
            for a_, c_ in ORTH:
                nb = (b[0] + 2 * a_, b[1] + 2 * c_)
                if sup.get(nb) != net or nb in own:
                    continue
                mid = (b[0] + a_, b[1] + c_)
                if mid not in free0 or occ_pl.get(mid) is not None or mid in vias_l or mid in vnet:
                    continue
                q1, q2 = (mid[0] + c_, mid[1] + a_), (mid[0] - c_, mid[1] - a_)
                if tight and (q1 in vias_l or q1 in vnet) and (q2 in vias_l or q2 in vnet):
                    continue
                own[nb] = b
                mids[mid] = nb
                stack.append(nb)

    def site_for(b, net):
        sites = sites_of(R, b)
        got = next((s for s in sites if vnet.get(s) == net), None)
        if got is None:
            got = next((s for s in sites if s not in vnet and valid(s, net) and match.get(s, (net,))[0] == net
                        and free(s) and spaced(s) and not closes(s)), None)
        if got is None and b in inpad and b not in vnet and valid(b, net) and match.get(b, (net,))[0] == net and free(b) and spaced(b):
            got = b
        return got
    # 1. (the kept sites: the matching the lanes were routed under)
    for s_, it in sorted(match.items()):
        net = it[0]
        b = next((b_ for b_ in ([s_] + balls_by(R, s_))
                  if sup.get(b_) == net and b_ not in own and (b_ != s_ or b_ in inpad) and (b_ == s_ or s_ in sites_of(R, b_))), None)
        if b is not None and valid(s_, net) and free(s_) and spaced(s_):
            vnet[s_] = net
            own[b] = s_
    # 2. (the straps from them)
    for b in sorted(own):
        spread(b)
    # 3. (each ball still left a via, the ball with the fewest places for one first)
    rest = [b for b in sup if b not in own]
    if rest:
        n_opt = {b: sum(1 for s in sites_of(R, b)
                        if vnet.get(s, sup[b]) == sup[b] and valid(s, sup[b]) and match.get(s, (sup[b],))[0] == sup[b] and (s in vnet or free(s)))
                 for b in rest}
        for b in sorted(rest, key=lambda b_: (sup[b_] not in R.plane_nets, n_opt[b_], b_)):
            if b in own:
                continue
            got = site_for(b, sup[b])
            if got is not None:
                vnet[got] = sup[b]
                own[b] = got
                spread(b)
    # 4. (a poured net's ball that hangs on a strap: a via of its own where one stands)
    for b in sorted(b_ for b_, t_ in own.items() if abs(t_[0] - b_[0]) + abs(t_[1] - b_[1]) == 2 and (t_[0] == b_[0] or t_[1] == b_[1])
                    and sup[b_] in R.plane_nets):
        t = own[b]
        mid = ((b[0] + t[0]) // 2, (b[1] + t[1]) // 2)
        del mids[mid]                           # (its own strap is no strap to close)
        got = site_for(b, sup[b])
        if got is not None:
            vnet[got] = sup[b]
            own[b] = got
        else:
            mids[mid] = b
    return vnet, own, sorted(b for b in sup if b not in own)


def unserved(R):
    """the balls of the nets that tie that are CUT OFF as the lattice stands: the balls its supply copper, planned
    (serve), leaves without a via and without a strap to a ball that has one"""
    return set(serve(R)[2])


def state(R):
    """the array's whole state, to go back to (restore)"""
    return (dict(R.routes), {L: dict(o) for L, o in R.occ.items()}, dict(R.vias), dict(R.resv.match))


def restore(R, sn):
    """the array as it stood at `sn` -- exactly: every lane, every point, every kept site"""
    R.routes, R.occ, R.vias, R.resv.match = dict(sn[0]), {L: dict(o) for L, o in sn[1].items()}, dict(sn[2]), dict(sn[3])


def settle(R, hold=()):
    """THE ONE GATE a change of the lattice's state passes -- a lane put, another net's way put: the kept sites it
    stands on (`hold`) are given up for others, and then EVERY supply ball is read again on the state as it now
    stands (not against what was cut off before). (True, {}) where each still has its copper but those the bare
    array itself cuts off; else (False, the balls cut off) with the kept sites as they were -- the caller takes its
    change back (restore)."""
    keep = dict(R.resv.match)
    # (EVERY kept site the copper now keeps a via off, read off the state itself -- not only those the caller knows its
    # change stands on: a new via past another lane's track closes the kept site on that track's other side)
    hold = set(hold) | {s for s in R.resv.match if taken(R, s)}
    if hold and not R.resv.give_up(hold, lambda s: taken(R, s)):
        return False, set()
    cut = unserved(R) - R.un0
    if cut:
        R.resv.match = keep
        return False, cut
    return True, set()


def audit(R):
    """the state read back against itself, [] where it holds: each lane's points its own on their layer and no other
    lane's, its via its own; nothing recorded that no lane stands on; no kept site under a lane's copper; every
    supply ball served but those the bare array cuts off"""
    bad = []
    occ, vias = {L: {} for L in R.occ}, {}
    for leg, r in R.routes.items():
        for L, p in r['pts'][1:]:
            if occ[L].get(p, leg) != leg:
                bad.append(f'{leg} and {occ[L][p]} both on {p} of {L}')
            occ[L][p] = leg
        if r['via'] is not None:
            if vias.get(r['via'], leg) != leg:
                bad.append(f'{leg} and {vias[r["via"]]} both a via on {r["via"]}')
            vias[r['via']] = leg
    for L in R.occ:
        if occ[L] != R.occ[L]:
            d_ = [p for p in set(occ[L]) | set(R.occ[L]) if occ[L].get(p) != R.occ[L].get(p)]
            bad.append(f'{L}: {len(d_)} point(s) recorded otherwise than the lanes stand, {[(p, occ[L].get(p), R.occ[L].get(p)) for p in sorted(d_)[:3]]}')
    if vias != R.vias:
        d_ = [p for p in set(vias) | set(R.vias) if vias.get(p) != R.vias.get(p)]
        bad.append(f'{len(d_)} via(s) recorded otherwise than the lanes stand, {[(p, vias.get(p), R.vias.get(p)) for p in sorted(d_)[:3]]}')
    under = [s for s in sorted(R.resv.match) if taken(R, s)]
    if under:
        bad.append(f'{len(under)} kept site(s) under a lane\'s copper, {under[:4]}')
    cut = sorted(unserved(R) - R.un0)
    if cut:
        bad.append(f'{len(cut)} supply ball(s) cut off, {cut[:6]}')
    return bad


def supply_copper(R, rules):
    """the supply balls' copper as planned (serve), drawn -- the poured nets' balls': each via, each
    ball's stub to its via, each strap. A strap beside ONE via is drawn a hair off it, as a lane's track is.
    (tracks, vias, the poured nets' balls left unserved)"""
    pl = R.pad_layer
    mark = lambda net: '+%d' % net
    tracks, vias = [], []
    need = rules['via_size'] / 2 + rules['clearance'] + rules['fan_track'] / 2
    vnet, own, pending = serve(R)
    drawn = lambda b: OTHERS_VIA or R.sup[b] in R.plane_nets
    is_site = lambda b, t: abs(t[0] - b[0]) <= 1 and abs(t[1] - b[1]) <= 1
    # (the vias, each once: on a site a poured net's ball stands by)
    for b, t in sorted(own.items()):
        if not (drawn(b) and is_site(b, t)):
            continue
        net = R.sup[b]
        if R.vias.get(t) != mark(net):
            R.vias[t] = mark(net)
            q = R.xy(t)
            sz = R.inpad[b] if t == b else (rules['via_size'], rules['via_drill'])
            vias.append({'x': q[0], 'y': q[1], 'size': sz[0], 'drill': sz[1], 'layers': ['F.Cu', 'B.Cu'], 'net_id': net})
        if t != b:
            tracks.append({'start': tuple(R.xy(b)), 'end': tuple(R.xy(t)), 'width': rules['fan_track'], 'layer': pl, 'net_id': net})
    # (the straps)
    for b, t in sorted(own.items()):
        if not drawn(b) or is_site(b, t):
            continue
        net = R.sup[b]
        a_, c_ = (t[0] - b[0]) // 2, (t[1] - b[1]) // 2
        mid = (b[0] + a_, b[1] + c_)
        side = [q_ for q_ in ((mid[0] + c_, mid[1] + a_), (mid[0] - c_, mid[1] - a_)) if q_ in R.vias]
        R.occ[pl][mid] = mark(net)
        pa, pb, pm = R.xy(b), R.xy(t), R.xy(mid)
        dl = need - (R.hy if a_ else R.hx) + 0.002
        if R.tight and side and dl > 0:
            vq = R.xy(side[0])
            n_ = math.hypot(pm[0] - vq[0], pm[1] - vq[1]) or 1.0
            pm2 = (pm[0] + dl * (pm[0] - vq[0]) / n_, pm[1] + dl * (pm[1] - vq[1]) / n_)
            tracks.append({'start': tuple(pa), 'end': pm2, 'width': rules['fan_track'], 'layer': pl, 'net_id': net})
            tracks.append({'start': pm2, 'end': tuple(pb), 'width': rules['fan_track'], 'layer': pl, 'net_id': net})
        else:
            tracks.append({'start': tuple(pa), 'end': tuple(pb), 'width': rules['fan_track'], 'layer': pl, 'net_id': net})
    left = [b for b in pending if drawn(b)]
    if left and WHY:
        num = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
        for b in left:
            net = R.sup[b]
            st_ = []
            for a_, c_ in DIAG:
                s_ = (b[0] + a_, b[1] + c_)
                st_.append(f'{s_}:' + ('no via fits' if not R.valid(s_, net) else f'kept for {R.resv.match[s_]}' if s_ in R.resv.match and R.resv.match[s_][0] != net
                                       else f'a via of net {vnet[s_]}' if s_ in vnet else 'taken' if taken(R, s_) else 'FREE'))
            print(f'     WHY {R.ref}.{num.get(b)} unserved: in its pad {"a via fits" if b in R.inpad else "no via fits"}; sites {st_}', flush=True)
    return tracks, vias, left


def joined(pads, tracks, vias):
    """THE DRAWN COPPER READ BACK, by its geometry alone -- no lattice, no plan: of the pads given, [(ref, number), ..]
    those NOT joined by tracks of their net, on their layer, to a via of their net (a via in the pad, a track from
    the pad to a via, or to another pad that is so joined). `pads`: [(ref, number, x, y, half its copper, layer,
    net)]; tracks and vias as they go to the writer."""
    by_net = collections.defaultdict(lambda: ([], [], []))
    for i, pd in enumerate(pads):
        by_net[pd[6]][0].append(i)
    for t in tracks:
        if t['net_id'] in by_net:
            by_net[t['net_id']][1].append(t)
    for v in vias:
        if v['net_id'] in by_net:
            by_net[v['net_id']][2].append(v)
    out = []
    for net, (pi, ts, vs) in by_net.items():
        # (the nodes: pads, track ends, vias -- joined where they touch)
        nodes = [('p', pads[i][2], pads[i][3], pads[i][4], pads[i][5]) for i in pi] \
            + [('v', v['x'], v['y'], v['size'] / 2, None) for v in vs]
        par = list(range(len(nodes) + 2 * len(ts)))

        def find(x):
            while par[x] != x:
                par[x] = par[par[x]]
                x = par[x]
            return x
        for k, t in enumerate(ts):
            ea, eb = len(nodes) + 2 * k, len(nodes) + 2 * k + 1
            par[find(ea)] = find(eb)
            for e, q in ((ea, t['start']), (eb, t['end'])):
                for n_, (kind, x, y, r_, L) in enumerate(nodes):
                    if (L is None or L == t['layer']) and math.hypot(q[0] - x, q[1] - y) <= r_ + 1e-6:
                        par[find(e)] = find(n_)
                # (a track's end on another track's end of its layer)
                for k2 in range(k):
                    t2 = ts[k2]
                    if t2['layer'] != t['layer']:
                        continue
                    for e2, q2 in ((len(nodes) + 2 * k2, t2['start']), (len(nodes) + 2 * k2 + 1, t2['end'])):
                        if math.hypot(q[0] - q2[0], q[1] - q2[1]) <= (t['width'] + t2['width']) / 2:
                            par[find(e)] = find(e2)
        for n_, (kind, x, y, r_, L) in enumerate(nodes):
            if kind != 'v':
                continue
            for m_, (kind2, x2, y2, r2, L2) in enumerate(nodes):
                if kind2 == 'p' and math.hypot(x - x2, y - y2) <= r2 + 1e-6:
                    par[find(n_)] = find(m_)                       # (a via in the pad)
        has_via = {find(n_) for n_, nd in enumerate(nodes) if nd[0] == 'v'}
        out += [(pads[i][0], pads[i][1]) for n_, i in enumerate(pi) if find(n_) not in has_via]
    return sorted(out)


def declare_under_solder(field, bare):
    """THE VIAS THIS STEP LAID UNDER SOLDER -- in a pad of their net, or in a paste opening of it (a ball's own, a
    capacitor's on the back) -- DECLARED filled and capped on the written board, as every step of the chain that lays
    such a via declares it (fab_notes.ship_via_protection_file: the board's own vias, read off `bare`, are left as
    they came)"""
    import fab_notes
    rec = fab_notes.ship_via_protection_file(field, fab_notes.via_snapshot(bare.vias, bare), context='the lattice', quiet=True) or {}
    print(f'  vias under solder: {rec.get("count", 0)}; declared filled and capped {rec.get("stamped", 0)}; '
          f'not declared {len(rec.get("unprotected") or [])}, the board\'s format cannot carry it {rec.get("unstampable", 0)}', flush=True)
    return rec


def read_back(Rs, tracks, vias):
    """the poured nets' balls of the arrays `Rs`, read back off the copper as it goes to the board (joined): said
    aloud, with each ball the bare array itself cuts off named apart from one the lanes cost its copper"""
    pads, bare = [], set()
    for R in Rs:
        num = {R.ball[p.pad_number]: p for p in R.pads}
        for b, net in sorted(R.sup.items()):
            if OTHERS_VIA or net in R.plane_nets:
                p = num[b]
                pads.append((R.ref, p.pad_number, p.global_x, p.global_y, min(p.size_x, p.size_y) / 2, R.pad_layer, net))
                if b in R.un0:
                    bare.add((R.ref, p.pad_number))
    not_j = joined(pads, tracks, vias)
    lost_ = [x for x in not_j if x not in bare]
    print(f'  {"EVERY OTHER BALL" if OTHERS_VIA else "SUPPLY BALLS"} READ BACK OFF THE DRAWN COPPER: {len(pads) - len(not_j)} of {len(pads)} joined to a via; not joined {len(not_j)}: '
          f'{len(not_j) - len(lost_)} the bare array cuts off {[f"{r_}.{n_}" for r_, n_ in not_j if (r_, n_) in bare][:8]}, '
          f'{len(lost_)} LOST TO THE LANES {[f"{r_}.{n_}" for r_, n_ in lost_][:12]}', flush=True)
    return lost_


def held_by(R, r):
    """the reserved sites a route stands on, or beside where the rules forbid a via there"""
    used = {p for _L, p in r['pts']} | ({r['via']} if r['via'] is not None else set())
    hold = {s for s in used if s in R.resv.match}
    near = set()
    if R.tight:
        for p in used:
            for d1, d2 in (((1, 0), (-1, 0)), ((0, 1), (0, -1))):
                n1, n2 = (p[0] + d1[0], p[1] + d1[1]), (p[0] + d2[0], p[1] + d2[1])
                if (n1 in R.resv.match or n1 in R.vias) and (n2 in R.resv.match or n2 in R.vias):
                    near |= {n1, n2}
    if r['via'] is not None:
        near |= {(r['via'][0] + a_, r['via'][1] + c_) for a_, c_ in R.vnear}
    return hold | (near & set(R.resv.match))


def taken(R, s, but=None):
    """site s can carry no reserved via: a lane's track on some layer, a lane's via on it or a step beside it -- or,
    where the rules leave no room beside a via, a lane's track a step beside it"""
    if any(R.occ[L].get(s) not in (None, but) for L in R.occ):
        return True
    if R.tight:
        for a_, c_ in ORTH:
            nb, far = (s[0] + a_, s[1] + c_), (s[0] + 2 * a_, s[1] + 2 * c_)
            if (far in R.vias or far in R.resv.match) and any(R.occ[L].get(nb) not in (None, but) for L in R.occ):
                return True
    if R.vias.get(s) not in (None, but):
        return True
    return any(R.vias.get((s[0] + a_, s[1] + c_)) not in (None, but) for a_, c_ in R.vnear)


N_ROUTE = [0]           # the lanes' routes asked for so far: the measure of the search's work (a count, not a clock)


def route(R, leg, pad, net, layers, pl, inner, exit_cost, forbid, push=False, keep=()):
    """the cheapest path of `leg` from its ball to the array's edge under exit_cost(layer, edge point); None, or
    {'cost', 'pts': [(layer, point)..], 'via': point or None, 'exit': (layer, point)}"""
    N_ROUTE[0] += 1
    ball = R.ball[pad.pad_number]
    pat = pat_site(R, ball)
    lay = [pl] + inner
    dear = getattr(R, 'dear', None) or {}

    bus = leg[0] != '#'

    def hard(v):
        return v is not None and v != leg and (v in keep or not (bus and (push or v[0] == '#')))

    def soft(v):
        # (another net's escape gives way to a bus lane; with `push`, so does another bus lane, at a price)
        if not bus or v is None or v == leg:
            return 0.0
        return 1.0 if v[0] == '#' else (RIP / SOFT if push else 0.0)

    vias_, match_, pat_of_, tight_ = R.vias, R.resv.match, R.pat_of, R.tight
    cut_ = R.cut
    ni1_, nj1_ = R.ni - 1, R.nj - 1
    step_ = R.step

    def cell(L, m):
        """None where a track of this lane cannot stand on m of layer L; else what standing there costs more"""
        if m in forbid or m not in R.free[L]:
            return None
        o, v = R.occ[L].get(m), vias_.get(m)
        if o is None and v is None:
            x = 0.0
        elif hard(o) or hard(v):
            return None
        else:
            x = SOFT * (soft(o) + soft(v))
        if pat_of_ and pat_of_.get(m, ball) != ball:
            x += SITEC
        if tight_:
            # (the real room: a track passes beside ONE via, drawn a hair off it; between TWO it does not fit)
            for n1, n2 in (((m[0] + 1, m[1]), (m[0] - 1, m[1])), ((m[0], m[1] + 1), (m[0], m[1] - 1))):
                w1 = vias_.get(n1)
                if not ((w1 is not None and w1 != leg) or n1 in match_):
                    continue
                v1 = True
                w2 = vias_.get(n2)
                v2 = (w2 is not None and w2 != leg) or n2 in match_
                if v1 and v2:
                    if hard(w1) and hard(w2):
                        return None
                    x += SOFT * (soft(w1) + soft(w2) + (n1 in R.resv.match) + (n2 in R.resv.match)) + (RIP if hard(w1) or hard(w2) else 0.0) * 0
                    if (hard(w1) and not (n2 in R.resv.match or soft(w2))) or (hard(w2) and not (n1 in R.resv.match or soft(w1))):
                        return None
        return x

    def via_at(p):
        """None where this lane's via cannot stand on p; else what it costs more"""
        if p in forbid or not R.valid(p, net) or hard(R.vias.get(p)):
            return None
        x = SOFT * soft(R.vias.get(p))
        for L in layers:
            o = R.occ[L].get(p)
            if hard(o):
                return None
            x += SOFT * soft(o)
        for a_, c_ in R.vnear:
            nb = (p[0] + a_, p[1] + c_)
            w = R.vias.get(nb)
            if hard(w):
                return None
            x += SOFT * (soft(w) + (nb in R.resv.match))
        for a_, c_ in ORTH:
            nb = (p[0] + a_, p[1] + c_)
            if R.tight:
                # (a track beside ONE via stands, drawn a hair off it -- whichever of the two came first; between TWO
                # it does not fit: a via here beside another lane's track only where no via, and no kept site, stands
                # on that track's other side)
                far = (p[0] + 2 * a_, p[1] + 2 * c_)
                squeezed = VIA_BESIDE and (far in R.vias or far in R.resv.match)
                for L in layers:
                    o = R.occ[L].get(nb)
                    if hard(o) and (squeezed or not VIA_BESIDE):
                        return None
                    x += SOFT * (soft(o) + (1.0 if hard(o) else 0.0))
        return x

    dist, prev = {(0, ball): 0.0}, {}
    hq = [(0.0, 0, ball)]
    best = None
    while hq:
        d, li, p = heapq.heappop(hq)
        if d > dist.get((li, p), 1e18) + 1e-12:
            continue
        if best is not None and d >= best[0]:
            break
        if R.edge(p):
            c = d + exit_cost(lay[li], p)
            if best is None or c < best[0]:
                best = (c, li, p)
            continue
        steps = [(li, (p[0] + a_, p[1] + c_), step_ + dear.get(lay[li], 0.0)) for a_, c_ in ORTH]
        if RING:
            dp_ = min(p[0], ni1_ - p[0], p[1], nj1_ - p[1])
            if dp_ <= 1:
                steps = [(lj_, m_, w_ + (RING if min(m_[0], ni1_ - m_[0], m_[1], nj1_ - m_[1]) == dp_ else 0.0)) for lj_, m_, w_ in steps]
        if li == 0 and p == ball:
            steps += [(0, (p[0] + a_, p[1] + c_), step_ * 1.4) for a_, c_ in DIAG]
        for lj, m, w in steps:
            if not (0 <= m[0] < R.ni and 0 <= m[1] < R.nj) or (p, m) in cut_[lay[lj]]:
                continue
            cx_ = cell(lay[lj], m)
            if cx_ is None:
                continue
            w += cx_
            if d + w < dist.get((lj, m), 1e18):
                dist[(lj, m)] = d + w
                prev[(lj, m)] = (li, p)
                heapq.heappush(hq, (d + w, lj, m))
        vx_ = via_at(p) if li == 0 else None
        if vx_ is not None:
            w = VIA + (INPAD if p == ball else 0.0) + vx_ + (PAT if PAT and p != pat else 0.0)
            for lj in range(1, len(lay)):
                if d + w < dist.get((lj, p), 1e18):
                    dist[(lj, p)] = d + w
                    prev[(lj, p)] = (li, p)
                    heapq.heappush(hq, (d + w, lj, p))
    if best is None:
        return None
    pts, k = [], (best[1], best[2])
    while k is not None:
        pts.append((lay[k[0]], k[1]))
        k = prev.get(k)
    pts = pts[::-1]
    via = next((b[1] for a, b in zip(pts, pts[1:]) if a[0] != b[0]), None)
    return {'cost': best[0], 'pts': pts, 'via': via, 'exit': (lay[best[1]], best[2])}


def moved_by(R, leg, r, layers):
    """the other nets' escapes a bus lane's route stands on, or beside where the rules forbid it"""
    out = set()
    add = lambda v: out.add(v) if v is not None and v != leg else None
    for L, p in r['pts'][1:]:
        add(R.occ[L].get(p))
        add(R.vias.get(p))
        if R.tight:
            for d1, d2 in (((1, 0), (-1, 0)), ((0, 1), (0, -1))):
                n1, n2 = (p[0] + d1[0], p[1] + d1[1]), (p[0] + d2[0], p[1] + d2[1])
                if (n1 in R.resv.match or R.vias.get(n1) not in (None, leg)) and (n2 in R.resv.match or R.vias.get(n2) not in (None, leg)):
                    add(R.vias.get(n1))
                    add(R.vias.get(n2))
    if r['via'] is not None:
        p = r['via']
        for L in layers:
            add(R.occ[L].get(p))
        for a_, c_ in R.vnear:
            add(R.vias.get((p[0] + a_, p[1] + c_)))
        for a_, c_ in ORTH:
            nb = (p[0] + a_, p[1] + c_)
            if R.tight:
                # (a track beside this via alone stands, a hair off it: moved only where it would be between two)
                far = (p[0] + 2 * a_, p[1] + 2 * c_)
                if not VIA_BESIDE or far in R.vias or far in R.resv.match:
                    for L in layers:
                        add(R.occ[L].get(nb))
    return out


def put(R, leg, r):
    for L, p in r['pts'][1:]:
        R.occ[L][p] = leg
    if r['via'] is not None:
        R.vias[r['via']] = leg
    R.routes[leg] = r


def rip(R, leg):
    r = R.routes.pop(leg, None)
    if r is None:
        return None
    for L, p in r['pts'][1:]:
        if R.occ[L].get(p) == leg:
            del R.occ[L][p]
    if r['via'] is not None and R.vias.get(r['via']) == leg:
        del R.vias[r['via']]
    return r
