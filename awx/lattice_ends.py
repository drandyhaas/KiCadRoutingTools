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
import bisect
import collections
import itertools
import math
import os
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import lattice_array as RE  # noqa: E402
import change_places  # noqa: E402
import eight_ways  # noqa: E402
import end_front  # noqa: E402
import numpy as np  # noqa: E402
import route_layers  # noqa: E402
from held import Held  # noqa: E402
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
try:                     # an array's live state as arrays, in Rust: one lane's way out (route), the gate's readings (settle)
    from grid_router import LatticeState as _LatticeState  # noqa: E402
except ImportError as exc:
    raise SystemExit(f'lattice_ends: grid_router has no LatticeState ({exc}) -- rebuild it: python3 build_router.py')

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
CHANGE = 1.0     # a lane's ends on two layers: its change of layer
# (TWO BUSES' LANES THAT MEET ROUND THE ARRAY THEY SHARE, as the group's own model counts them, group_ends.between_rows:
# a lane runs round the array from its exit to where it is headed, and meets a lane of another bus where the two
# stretches overlap -- whatever layers the two leave on. Each bus's lanes' route chooses its own lanes' layers and knows
# nothing of the other bus's, so every meeting is one more place for the solve between the buses to bring onto two
# layers: the price of one clear of any via. And where a change of layer cannot answer: two
# that meet ON ONE LAYER with their exits near each other round the array (group_ends.NEAR_EXITS) meet before any via
# fits -- a change of layer with no room for it, TIGHT more; and where NEITHER HAS A VIA, on the one layer neither
# can leave: an end that cannot be laid, priced as a front blocked with no room for a via, FRONT2)
MEET = 0.2
# -- what an end costs the rest of the chain
RIGID = 2.0                         # JUDGEMENT: an end the lanes' route must repair costs the via it adds there and
#                                     as much again -- that end has no layer of its own to give
# (THE FRONT OF AN EXIT -- its straight run out of the array on its layer, read by
# end_front.front: blocked with room for a via before the block, FRONT; with none, FRONT2)
FRONT, FRONT2 = RIGID, 50
# ...read this far out of the exit: from the board's own sizes, 'board' -- clear through the braid's face zone, where no
# change of layer may stand, and a via's room past it for the change (whole_solve's FACE_ZONE + VNEED: 4 x via_need +
# lane_min) -- or a fixed number of mm
FRONT_REACH = 'board'
# (THE WAY BETWEEN A LANE'S TWO EXITS on the pads' layer: an end there with no via is rigid, and costs this where a
# keep-out of that layer, or a part of more than two pads on it -- JUDGEMENT -- stands in the box the two exits span)
WAY = RIGID
# (A BUS NET WITH A PAD OF ANOTHER PART ON ANOTHER LAYER INSIDE THE ARRAY'S OWN BOX -- a termination or a pull under the
# array: only this step can leave that pad a via to join, so the end there HAS one: no price, a thing that must be)
PULL = 30
# (THE ROOM IN FRONT OF A FACE: the lanes leaving by a face turn along it side by side in the depth between it and what
# stands in front -- drilled pads on every layer, pads and keep-outs on their layer. A face holds depth / lane pitch
# lanes; each lane leaving by a face that holds more pays this for each lane over)
CROWD = 1.0
# (NO RUN ALONG THE ARRAY'S OUTSIDE: in the ring round the balls a step along the face costs a via -- a lane leaves
# straight out; one step sideways brings a pair's tips together)
RING = 1.0
# (A CHANGE OF LAYER NEEDS ROOM: it stands outside both arrays' face zones with a via's room of its own -- the lanes'
# route's own sizes, short_len. A lane whose two parts stand nearer than that -- the gap between their boxes, box_gap,
# as the route measures a lane's window -- has no place for one, and the route makes it at an array's edge where it
# can: its ends on two layers cost TIGHT more than a change with room. AND SO A CROSSING: two lanes out of order that
# share a layer are on two where they cross, so one changes before it -- where either is such a short lane that
# change has no room either, and the crossing costs TIGHT more. A PRICE, not a rule: a few such crossings may be the
# best a tight place allows, or all it allows. TIGHT: as an end the route must repair, RIGID)
SHORT = 1.0
TIGHT = RIGID
# -- the structure
PADVIA = True           # a via in a pad where the fab ladder has one that fits
VIA_BESIDE = True    # a via beside a track by the rule a track beside a via has
EDGEVIA = True         # an outer-row ball's via straight off the edge, as the standard field drops it
FARPAD = True          # a pad beneath an array that the field walled in keeps a via site of its own net (prepare)
OTHERS_VIA = True    # every other signal ball a via of its own, as a supply ball's
CUT_OUT = True       # ...and one the bare array gives no via place a lane of its own out of the array, drawn
SUPPLY_DRAWN = True     # the supply balls' (and the other balls') copper drawn with the lanes'
TIES, FENCE = 0, 0
FACE_DIR = {'E': 'right', 'W': 'left', 'N': 'up', 'S': 'down'}
NRMV = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}



def sites_of(R, b):
    """the points a via of ball b may stand on beside it -- the array's own geometry (lattice_array.Array.sites_of: a
    ball array's four in the gaps round it and, EDGEVIA, the one straight off the edge of an outer ball)"""
    return R.sites_of(b, EDGEVIA)


def around(R, b):
    """the points round ball b its first steps and its vias stand on (lattice_array.Array.around)"""
    return R.around(b)


def beside_site(R, h):
    """the points beside site h a track on would hold it: along its row and its column -- FINE: every point too near a
    via on h for a track (on another layer than the pads', the wider bar)"""
    if R.near is None:
        return [(h[0] + a_, h[1] + c_) for a_, c_ in ORTH]
    return [(h[0] + a_, h[1] + c_) for a_, c_ in near_tv(R, None, h)]


def balls_by(R, s):
    """the lattice points whose ball could have its via on site s (lattice_array.Array.balls_by)"""
    return R.balls_by(s, EDGEVIA)


HAIR = 0.002        # mm: what a point of a track drawn off a via keeps from it past the via's bar


def drawn_off_by(d0, bar, h, along, k=2.0, c=0.0):
    """THE LEAST A POINT A LATTICE STEP `h` BESIDE A VIA IS DRAWN OFF IT, `d0` or more, for the PIECE of its track to
    its next point to keep `bar` from the via's centre. That point, a step `along` on, may be drawn off a via on ITS
    other side -- by as much (k 2, c 0), or by `c` where this one is drawn by d (k 1) -- and the piece between the two
    then leans toward this via by k d + c over the step: its nearest place to the via is inside the piece, nearer
    than the point. (h + d) along >= bar hypot(along, k d + c): `d0` where that holds, else the root where it comes
    to hold. Drawn off for the point alone, a piece between two points drawn off opposite ways stood inside the bar
    by more than the point's hair (a half pitch 0.375 beside a via of 0.5: the points 0.402 off its centre, the piece
    0.3979, the bar 0.4). None where no d does: the two vias leave no track a way between them"""
    short = lambda d: (h + d) * along < bar * math.hypot(along, k * d + c)      # noqa: E731
    if not short(d0):
        return d0
    # ((along^2 - bar^2 k^2) d^2 + 2 (h along^2 - bar^2 k c) d + along^2 (h^2 - bar^2) - bar^2 c^2 = 0)
    qa = along * along - bar * bar * k * k
    qb = 2 * (h * along * along - bar * bar * k * c)
    qc = along * along * (h * h - bar * bar) - bar * bar * c * c
    if abs(qa) < 1e-12:
        d = -qc / qb if qb > 0 else None
    else:
        disc = qb * qb - 4 * qa * qc
        d = (-qb + math.sqrt(disc)) / (2 * qa) if disc >= 0 else None
    return d if d is not None and d >= d0 else None


def via_off(rules, h, along):
    """how far a track a lattice step h from a via's centre is drawn off it, its next point a step `along` on: (on the
    pads' layer, on another layer). THE POINT a hair past its bar: on the pads' layer the fan-out's own -- pads stand
    either side of it --, on another layer what the lanes' route's audit asks of a lane beside a via: half its track,
    the hug clearance, half a grid step (plan_audit's static bar). THE PIECE to its next point at the fan-out's bar
    or past it, whichever way that point is drawn (drawn_off_by): by as much, or -- the pads' layer's offset, which a
    point of another layer takes where the wider would draw it into a pad -- by the other layer's. Where two vias
    leave a track no way between them, the point's own offset"""
    fan = rules['via_size'] / 2 + rules['clearance'] + rules['fan_track'] / 2
    lane = rules['via_size'] / 2 + rules['clearance'] + 0.005 + rules['track'] / 2 + rules.get('grid', 0.025) / 2
    point = max(fan + HAIR - h, 0.0)
    wide = max(max(fan, lane) + HAIR - h, 0.0)
    other = drawn_off_by(wide, fan, h, along)
    if other is None:
        other = wide
    on_pads = drawn_off_by(point, fan, h, along)
    if on_pads is None:
        return point, other
    mixed = drawn_off_by(on_pads, fan, h, along, 1.0, other)
    return (on_pads if mixed is None else mixed), other


def short_len(rules, pair=False):
    """the least gap between a lane's two parts (box_gap) that leaves a change of layer
    a place -- the lanes' route's own sizes: braid.VIA_NEED and LANE_MIN, whole_solve's FACE_ZONE at each end (three via
    rooms and a lane pitch) and a change's own room (two via rooms; a pair's, its own pitch more)"""
    vneed = rules['via_size'] / 2 + rules['clearance'] + 0.005 + rules['track'] / 2 + 0.03
    pitch = rules['track'] + rules['clearance'] + 0.005 + 0.02
    return SHORT * (8 * vneed + 2 * pitch + (pitch if pair else 0.0))


SWEEP = 4.0         # (whole_solve.K_SWEEP: the steepest a lane sweeps across the lanes it crosses)


def gap_sizes(rules):
    """what a crossing takes in the gap between a bus's two arrays -- the lanes' route's own sizes (whole_solve): (the
    lane pitch a lane that holds its place keeps between its crossers of one layer, braid.LANE_MIN; a sweep's step, the
    same along a lane that runs across them; the margin a crossing keeps from both lanes' ends; the solve's step), mm"""
    clear = rules['clearance'] + 0.005
    pitch = rules['track'] + clear + 0.02
    return pitch, pitch / math.sqrt(1 + SWEEP * SWEEP), clear, pitch / 5


class Gap:
    """A BUS'S GAP BETWEEN ITS TWO ARRAYS, as the lanes' route's frame reads it (whole_frame): the line through the two
    parts' middles a lane's stretch is measured along (`u`); the face of the destination turned to the source (the
    near face: a lane that arrives there ends in the gap); its two side faces, each a ring's, whose lanes leave the
    gap at the arrival line; and its far face, a lane there on the ring of its side of the far face's cut. `sbox`,
    `dbox`: the two parts' pad boxes on the board"""
    NORMAL = {'N': (0.0, -1.0), 'E': (1.0, 0.0), 'S': (0.0, 1.0), 'W': (-1.0, 0.0)}
    ROUND = 'NESW'          # (the faces in the order a place round an array runs through them: ring_face)

    def __init__(self, sbox, dbox):
        cs = ((sbox[0] + sbox[2]) / 2, (sbox[1] + sbox[3]) / 2)
        cd = ((dbox[0] + dbox[2]) / 2, (dbox[1] + dbox[3]) / 2)
        n_ = math.hypot(cd[0] - cs[0], cd[1] - cs[1]) or 1.0
        self.d = ((cd[0] - cs[0]) / n_, (cd[1] - cs[1]) / n_)
        self.near = min(self.ROUND, key=lambda f: self.NORMAL[f][0] * self.d[0] + self.NORMAL[f][1] * self.d[1])
        i_ = self.ROUND.index(self.near)
        self.far = self.ROUND[(i_ + 2) % 4]
        self.pre = self.ROUND[(i_ + 1) % 4]         # (the side face a place round the array passes before the far face)
        x0, y0, x1, y1 = dbox
        # (with no lane on the near face, the ring lanes leave the gap where its line meets that face)
        self.hbox = self.u({'N': ((x0 + x1) / 2, y0), 'E': (x1, (y0 + y1) / 2), 'S': ((x0 + x1) / 2, y1),
                            'W': (x0, (y0 + y1) / 2)}[self.near])

    def u(self, q):
        """where the point q stands along the gap's line, mm"""
        return q[0] * self.d[0] + q[1] * self.d[1]

    def side(self, face, before):
        """the side of the destination a lane arrives on, its end there on the face `face`: 0 the near face, 1 or 2
        a ring -- a side face's own; on the far face the ring of its side of that face's cut (`before`: whether its
        place round the array stands before the cut)"""
        if face == self.near:
            return 0
        if face == self.far:
            return 1 if before else 2
        return 1 if face == self.pre else 2


def _unplaced(items):
    """how many of a lane's crossings in the gap find no place along it. `items`: one a crossing -- (whether the lane
    it crosses leaves the source after this one, how far from it, its window's last step, its first, the slot it
    takes, the crosser's layer). On each side the nearer lane is met first, each crossing a step after the one before;
    a layer's crossers a slot apart; of the two sides' next, the one whose window ends first is placed first"""
    q = {sd: sorted((x_ for x_ in items if x_[0] == sd), key=lambda x_: x_[1:3]) for sd in (False, True)}
    cur, free, n = {False: None, True: None}, {}, 0
    while q[False] or q[True]:
        sd = min((sd_ for sd_ in (False, True) if q[sd_]), key=lambda sd_: q[sd_][0][2])
        _a, _d, hi, lo, w, lay = q[sd].pop(0)
        t = max(lo, free.get(lay, lo), lo if cur[sd] is None else cur[sd] + 1)
        if t > hi:
            n += 1
        else:
            cur[sd], free[lay] = t, t + w
    return n


def gap_over(src, dst, side, entry, tend, layer, fixed, sizes, only=None):
    """THE CROSSINGS EACH LANE OF A BUS MUST MAKE IN THE GAP BETWEEN ITS TWO ARRAYS THAT ITS GAP DOES NOT HOLD (an array
    of counts, a lane each; with `only` that one lane's count). One entry a lane, in arrays: `src` and `dst` its
    places in the bus's order at the source and at the destination (two lanes are out of order where the two orders
    disagree); `side` the side of the destination it arrives on (Gap.side: 0 the near face, else a ring -- two lanes
    of one ring cross on it, not in the gap); `entry` and `tend` where its stretch of the gap starts and ends, mm along
    the gap's line; `layer` its layer, a number; `fixed` whether it has no room for a change of layer (two such
    lanes on one layer have no place to cross). `sizes`: gap_sizes.
    Of two lanes that cross, the one that crosses more lanes of the other's layer runs across them and the other
    holds its place (as many each: the one with the shorter stretch runs across; then the later in the arrays)."""
    n = len(src)
    out = np.zeros(n, dtype=int)
    if n < 2:
        return 0 if only is not None else out
    stay, move, marg, g = sizes
    ws, wm = max(1, int(math.ceil(stay / g - 1e-9))), max(1, int(math.ceil(move / g - 1e-9)))
    gap = ((src[:, None] - src[None, :]) * (dst[:, None] - dst[None, :]) < 0) \
        & ((side[:, None] != side[None, :]) | (side[:, None] == 0))
    if not gap.any() or (only is not None and not gap[only].any()):
        return 0 if only is not None else out
    lays = np.unique(layer)
    lix = np.searchsorted(lays, layer)
    cnt = np.stack([(gap & (lix[None, :] == l_)).sum(axis=1) for l_ in range(len(lays))], axis=1)
    mine_, theirs = cnt[:, lix], cnt[:, lix].T      # (lane i's crossers on j's layer; j's on i's)
    span = tend - entry
    rank = np.arange(n)
    runs = (mine_ > theirs) | ((mine_ == theirs) & ((span[:, None] < span[None, :])
                                                   | ((span[:, None] == span[None, :]) & (rank[:, None] > rank[None, :]))))
    stuck = gap & (lix[:, None] == lix[None, :]) & fixed[:, None] & fixed[None, :]
    for i in ([only] if only is not None else np.nonzero(gap.any(axis=1))[0].tolist()):
        out[i] = int(stuck[i].sum())
        js = np.nonzero(gap[i] & ~stuck[i])[0]
        if not len(js):
            continue
        lo = np.maximum(entry[i], entry[js]) + marg
        hi = np.maximum(np.minimum(tend[i], tend[js]) - marg, lo + g)
        lo, hi = np.rint(lo / g).astype(int), np.rint(hi / g).astype(int)
        if int(hi.min()) - int(lo.max()) >= (len(js) - 1) * ws:
            continue        # (room for them all a lane pitch apart, the most they take: none read one by one)
        out[i] += _unplaced(list(zip((src[js] > src[i]).tolist(), np.abs(src[js] - src[i]).tolist(), hi.tolist(), lo.tolist(),
                                    np.where(runs[i, js], wm, ws).tolist(), lix[js].tolist())))
    return int(out[only]) if only is not None else out


def gap_others(src, dst, side, entry, end, lix, nlay, fixed, later):
    """the other lanes of a bus as gap_one reads them, while one lane's place is chosen: gap_over's arrays of them
    (`end`: where a near-face lane's stretch ends; a ring's lane's ends at the arrival line, given with the lane),
    `lix` their layers as numbers below `nlay`, `later` whether the lane being placed stands after each in the
    arrays' order"""
    return dict(src=src, dst=dst, side=side, entry=entry, end=end, lix=lix, nlay=nlay, fixed=fixed, later=later)


def crossers(o, js, lk):
    """how many of the lanes `o` (gap_others) on layer number `lk` each of its lanes `js` crosses: asked where a lane has no room for all it crosses, side by side. (The table of
    every lane with every other on every layer, made for each question whether or not it came to that, was a tenth of the search)"""
    on = np.flatnonzero(o['lix'] == lk)
    src, dst, side = o['src'], o['dst'], o['side']
    return (((src[js, None] - src[on]) * (dst[js, None] - dst[on]) < 0) & ((side[js, None] != side[on]) | (side[js, None] == 0))).sum(axis=1)


def gap_one(o, src, dst, side, entry, tend, lk, fixed, h, sizes):
    """gap_over's count for ONE lane, the others standing as `o` has them (gap_others): the lane's two places in the
    bus's order, the side it arrives on, its stretch of the gap (`entry`, `tend`), its layer's number `lk`, and the
    arrival line `h` the ring lanes leave the gap at with this lane where it is"""
    if not len(o['src']):
        return 0
    gap = ((src - o['src']) * (dst - o['dst']) < 0) & ((o['side'] != side) | (side == 0))
    if not gap.any():
        return 0
    stay, move, marg, g = sizes
    ws, wm = max(1, int(math.ceil(stay / g - 1e-9))), max(1, int(math.ceil(move / g - 1e-9)))
    stuck = gap & (o['lix'] == lk) & o['fixed'] if fixed else np.zeros(len(gap), dtype=bool)
    n0 = int(stuck.sum())
    js = np.nonzero(gap & ~stuck)[0]
    if not len(js):
        return n0
    en, lj = o['entry'][js], o['lix'][js]
    te = np.where(o['side'][js] == 0, o['end'][js], h)
    lo = np.maximum(entry, en) + marg
    hi = np.maximum(np.minimum(tend, te) - marg, lo + g)
    lo, hi = np.rint(lo / g).astype(int), np.rint(hi / g).astype(int)
    if int(hi.min()) - int(lo.max()) >= (len(js) - 1) * ws:
        return n0           # (room for them all a lane pitch apart, the most they take: none read one by one)
    mine_ = np.bincount(o['lix'][gap], minlength=o['nlay'])[lj]
    theirs = crossers(o, js, lk) + 1
    sk, sj = tend - entry, te - en
    runs = (mine_ > theirs) | ((mine_ == theirs) & ((sk < sj) | ((sk == sj) & o['later'][js])))
    return n0 + _unplaced(list(zip((o['src'][js] > src).tolist(), np.abs(o['src'][js] - src).tolist(), hi.tolist(), lo.tolist(),
                              np.where(runs, wm, ws).tolist(), lj.tolist())))


# THE ENDS NEARER THEIR ARRAY WHERE A BUS'S GAP IS SHORT. Every end stands on its array's lattice rim, two points past
# the outer row of balls, so between two arrays that face each other the two rims take four points out of the gap: a
# gap of 3.2 mm between the outer rows left 1.6 mm between the tips, and the bus's lanes' route had no plan for its
# crossings there at the standard sizes. The ends are searched on the rim, as ever; where they are HANDED to a bus's
# own route (lattice_group's field and plan) and the gap between the bus's two arrays is SHORT at the rim -- under the
# length that leaves a single lane's change of layer a place (short_len, the lanes' route's own sizes) -- its single
# lanes' ends on the stretch of each array's face that looks onto the other array stand NEAR points nearer their outer
# row: on the lane's own line straight in from the rim, nothing drawn past the balls. The rest of that face, the other
# faces, a pair's legs and every bus whose gap is longer keep the rim: there the rims' four points are a small part of
# the gap, and nothing is asked of them.
NEAR = 1        # (one point, and none where the lanes' route would not see the board in front of the end: near_points)


def near_face(R, R2):
    """(the face of array R turned to array R2, and the stretch of it that looks onto R2 -- from, to along the face):
    R2's own box (box_of) across the face"""
    a, b = box_of(R), box_of(R2)
    d = ((b[0] + b[2]) - (a[0] + a[2]), (b[1] + b[3]) - (a[1] + a[3]))
    f = max(Gap.ROUND, key=lambda f_: Gap.NORMAL[f_][0] * d[0] + Gap.NORMAL[f_][1] * d[1])
    return (f, b[1], b[3]) if f in 'EW' else (f, b[0], b[2])


def near_points(R, face, rules):
    """how many lattice points nearer its outer row an end on `face` of array R may stand: NEAR, fewer where the lanes'
    route would not see the board in front of it from there. The route's walls (whole_cells.walls, mouth) look for the
    free board straight out of an end within three of a lane's bars -- half its track, the clearance and half a grid
    step -- in steps of 0.4 of a grid step, and its array's box is copper to them out to the line its ends stand on:
    an end farther in than that is read shut in on every layer"""
    h = R.hx if face in 'EW' else R.hy
    g = rules.get('grid', 0.025)
    bar = rules['track'] / 2 + rules['clearance'] + g / 2
    d = NEAR
    while d and d * h + rules['track'] / 2 + 0.4 * g > 3 * bar + 1e-9:
        d -= 1
    return d


def short_gap_ends(R, R2, rules):
    """{array's ref: (face, from, to, points) or None}: where the ends of a bus between arrays R (its source) and R2
    stand -- None at both where the gap between their rims (box_gap) leaves a single lane's change of layer a place
    (short_len), the bus as it always was; else at each array the face turned to the other, the stretch of it that looks
    onto the other (near_face) and the points nearer (near_points; None where none)"""
    out = {R.ref: None, R2.ref: None}
    if not SHORT or box_gap(box_of(R), box_of(R2)) >= short_len(rules):
        return out
    for A, B in ((R, R2), (R2, R)):
        f, lo, hi = near_face(A, B)
        d = near_points(A, f, rules)
        out[A.ref] = (f, lo, hi, d) if d else None
    return out


def on_stretch(R, p, near):
    """the edge point p of array R stands on the stretch `near` names (short_gap_ends': its face, from, to)"""
    if near is None or R.face(p) != near[0]:
        return False
    q = R.xy(p)
    c = q[1] if near[0] in 'EW' else q[0]
    return near[1] - 1e-6 <= c <= near[2] + 1e-6


def lane_off(rules, size=None):
    """(x, y) -> mm: how far off the middle of a new via there, `size` wide, the lanes' route keeps the middle of a lane it draws: its own bar for what
    it does not move (whole_polish.STATIC), wider than the rule by the router's grid"""
    import pairs
    from rules import HUG_OVER
    trk, clr, grid, size = rules['track'], rules['clearance'] + HUG_OVER, rules.get('grid', 0.025), size or rules['via_size']
    cfg = types.SimpleNamespace(track_width=trk, clearance=clr, grid_step=grid, via_size=size)
    return lambda x, y: pairs.svia_reach(cfg, x, y, size) + trk / 2 + clr + grid / 2


def near_trim(R, r, face, steps, short=None):
    """route r (route's: its points [(layer, point)], the ball first) with its last `steps` lattice steps taken off
    where its own copper allows: each a step straight back along the face's normal on one layer -- never past its via
    (an end whose via stands in the ring stands on it), never onto its ball, never from under a pad of its net that hangs there (r['hung']), and never
    to where its end would stand nearer another's via than the lanes' route draws a lane (`short` (point) -> mm it is too near there): between two vias
    a step off it to either side, each as far as the rule asks, that route sees a wall. (its points, the steps taken off)"""
    pts = list(r['pts'])
    nrm = NRMV[face]
    got = 0
    while got < steps and len(pts) >= 3:
        (L1, p1), (L0, p0) = pts[-1], pts[-2]
        if L0 != L1 or (p1[0] - p0[0], p1[1] - p0[1]) != nrm or (L1, p1) in r.get('hung', ()):
            break
        if short is not None and short(p0) > max(0.0, short(p1)) + 1e-6:
            break
        pts.pop()
        got += 1
    return pts, got


def drawn_in(line, out, steps, vias, need):
    """a way's points `line` (mm) ending at a part's outer row, which it leaves by `out`, with up to `steps` points taken off its straight end:
    only while a lane that could come to its end on the slant from one side, `need` past every via of `vias`, still can -- level with
    another net's via beside it, it would have to be round that via and in its own row at once"""
    line, out = list(line), np.array(out, float)
    w = np.array([-out[1], out[0]])
    vs = np.array([v for v in vias if math.hypot(v[0] - line[-1][0], v[1] - line[-1][1]) < 3 * need], float).reshape(-1, 2)

    def open_(tip):
        got = []
        for d in ((out + w) / math.sqrt(2), (out - w) / math.sqrt(2)):
            on = vs - np.array(tip)
            t = np.maximum(0.0, on @ d)
            got.append(not len(vs) or float(np.hypot(*(on - t[:, None] * d).T).min()) >= need - 1e-6)
        return got
    rim = open_(line[-1])
    while steps and len(line) > 3 and np.allclose(np.sign(np.round(np.subtract(line[-1], line[-2]), 6)), out):
        if any(a and not b for a, b in zip(rim, open_(line[-2]))):
            break
        line.pop()
        steps -= 1
    return line


def box_of(R):
    """array R's box on the board, (x0, y0, x1, y1): the ring its lanes leave it by"""
    (x0, y0), (x1, y1) = R.xy((0, 0)), R.xy((R.ni - 1, R.nj - 1))
    return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


def box_gap(a, b):
    """how far two boxes (x0, y0, x1, y1) stand apart (mm): the gap between them across or along, the larger; 0 where
    they overlap. A lane's length as the lanes' route measures its window -- outside both its parts, along the way
    between them, not along the lane"""
    return max(b[0] - a[2], a[0] - b[2], b[1] - a[3], a[1] - b[3], 0.0)
def told_front(FR, R, skip, net, via, p, layers):
    """WHAT THE BUS'S OWN SOLVE IS TOLD OF ONE END'S FRONT (`end_layers`): the layers the end may leave on, or None: nothing to tell -- for the end of a
    lane of net `net` that leaves array R at the edge point p, `via`: it has a via, its layer the solve's to choose; `layers` the routing layers, FR the
    lattice's reading of the fronts (Fronts; None: no reading).
    A layer on which something stands so near before the exit that no via fits between (level 2) is none of the end's: untold, the solve took ends onto
    layers with a capacitor's pads half a millimetre in front of them. What stands farther ahead (level 1) is no matter of the end: the way from that very
    end past it is measured in the search, and the solve reads the regions of small parts itself. With every layer so blocked: no reading, the end's laid
    layer its own"""
    if FR is None or not via:
        return None
    return [l_ for l_ in layers if FR.level(R, skip, net, l_, p) < 2] or None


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


def seg_gap(p, q, a, b):
    """the least distance between the segments p-q and a-b: 0 where they cross"""
    o = lambda u, v, w: (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])   # noqa: E731
    if o(p, q, a) * o(p, q, b) < 0 and o(a, b, p) * o(a, b, q) < 0:
        return 0.0
    return min(seg_dist(p, a, b), seg_dist(q, a, b), seg_dist(a, p, q), seg_dist(b, p, q))


def seg_dist(q, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / L2))
    return math.hypot(q[0] - a[0] - t * vx, q[1] - a[1] - t * vy)


class Fronts:
    """what stands in front of an exit of an array, a layer: 0 clear, 1 blocked with room for a via before the block,
    2 blocked (end_front.front), asked once a (layer, point) with no net
    its own, and again for a net only where that is blocked (a net's own pads are no block to it)"""

    def __init__(self, env, pcb, kids):
        import awx_settings
        self.given = lambda: awx_settings.given(env)
        with self.given():
            import rules as _rules
            _rules.install_defaults()
            r_ = _rules.active()
            self.front_reach = 4 * r_.via_need + r_.lane_min if FRONT_REACH == 'board' else float(FRONT_REACH)
        self.pcb, self.kids = pcb, frozenset(kids)
        self.memo, self.n, self.t = {}, 0, 0.0
        # (a net's own pads on the board, a part: only a net with one beside an exit reads that exit otherwise than
        # the rest do)
        self.own = collections.defaultdict(list)
        for ref, fp in pcb.footprints.items():
            for q in fp.pads:
                if q.net_id:
                    self.own[q.net_id].append((ref, q.global_x, q.global_y, max(q.size_x, q.size_y) / 2))
        self.reach = self.front_reach + 0.5

    def skip(self, st, k):
        """the parts a lane of the bus `st` runs to from its end k: their pads no block to it (end_front.own_parts)"""
        with self.given():
            return end_front.own_parts(st, k)

    def ask(self, R, skip, net, L, p):
        t_ = time.time()
        with self.given():
            lev = end_front.front(self.pcb, net, FACE_DIR[R.face(p)], R.xy(p), L, self.kids, self.front_reach, skip)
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

    def pair_level(self, R, skip, net, other, p):
        """the front of a PAIR's leg (its nets: `net`, its mate's `other`) that leaves row part R by p on its pads' layer, no
        via: 0 clear, 2 blocked. Read as the part's own menu of escapes reads it (fanout_from_plan.pair_exit_clear): room
        for the pair -- its own line and its mate's on one side of it -- as far past the end of its stub, half a pin's
        pitch past its pads. Not as a single lane's (level): that asks the solve's face zone and a place for a via before
        whatever stands ahead, where a pair turns in front of it -- a pair with a part 1.6 mm ahead of the boundary was
        read as shut in on its pads' layer and taken to another, by two vias that no two pins so close leave room for
        side by side. The boundary stands farther out than the stub's end by the room the lattice's vias take; that much
        of the way is the pair's own copper"""
        key = (R.ref, skip, 'pair', p, net, other)
        if key not in self.memo:
            import types
            import fanout_from_plan as fp
            f_ = R.face(p)
            n_ = NRMV[f_]
            at = lambda x_, y_: x_ * n_[0] + y_ * n_[1]     # noqa: E731
            stub = max(at(q.global_x, q.global_y) + (q.size_x if n_[0] else q.size_y) / 2 for q in R.pads) + R.pt / 2
            m = types.SimpleNamespace(net=net, direction=FACE_DIR[f_], exit_pt=R.xy(p), layer=R.pad_layer, kind='surface')
            with self.given():
                ok = fp.pair_exit_clear(self.pcb, net, other, m, reach=fp.PAIR_EXIT_REACH - max(0.0, at(*m.exit_pt) - stub),
                                        free=self.kids, skip=skip)
            self.memo[key] = 0 if ok else 2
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
    """ball b's own via site of THE PATTERN (lattice_array.Array.pat_site)"""
    return R.pat_site(b)


def arc_places(box, other, pts, sign):
    """{key: where round `box` (x0, y0, x1, y1) a point stands} of `pts` {key: (x, y)}: the arc along the box's edge from the
    point facing `other` to the point of the edge nearest it, signed to one side of the line between the two (`sign`: the
    source's +1, the destination's -1, so a bus that keeps its order reads the same at both) -- prepare's `t`, for the box
    several parts stand in together"""
    x0, y0, x1, y1 = box
    c = ((x0 + x1) / 2, (y0 + y1) / 2)
    d = (other[0] - c[0], other[1] - c[1])
    n = math.hypot(*d) or 1.0
    d = (d[0] / n, d[1] / n)
    W, H = x1 - x0, y1 - y0
    P = 2 * (W + H)

    def s_of(q):
        g = {'N': abs(q[1] - y0), 'E': abs(q[0] - x1), 'S': abs(q[1] - y1), 'W': abs(q[0] - x0)}
        f = min(g, key=g.get)
        return {'N': q[0] - x0, 'E': W + (q[1] - y0), 'S': W + H + (x1 - q[0]), 'W': 2 * W + H + (y1 - q[1])}[f]
    ts = [((x1 if d[0] > 0 else x0) - c[0]) / d[0]] if abs(d[0]) > 1e-9 else []
    ts += [((y1 if d[1] > 0 else y0) - c[1]) / d[1]] if abs(d[1]) > 1e-9 else []
    s0 = s_of((c[0] + min(ts) * d[0], c[1] + min(ts) * d[1]))
    out = {}
    for k, q in pts.items():
        ds = abs(s_of(q) - s0)
        out[k] = sign * math.copysign(min(ds, P - ds), -d[1] * (q[0] - c[0]) + d[0] * (q[1] - c[1]))
    return out


def prepare(R, pcb, layers, rules, bus_pads, plane_nets, sign):
    trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
    R.rules = rules
    R.step = (STEP if STEP > 0 else STEP_MM * R.h) / R.m      # (a step of this array's lattice, in vias -- FINE: half one)
    # (THE POINTS TOO NEAR A VIA FOR ANOTHER: every step off it, of the eight round it, shorter than a via and the
    # clearance -- by this array's own half pitch and the board's rules. Along a row or a column always; on the
    # diagonal where the pitch is that fine. Two vias, whoever's and of whatever nets, stand on no two such points)
    R.vnear = R.via_near(via, clr)
    # (FINE: what stands too near what, point by point -- Array.near_tables; None on the half-pitch lattice)
    R.near = R.near_tables(rules) if R.m > 1 else None
    if R.near is not None:
        # (FINE: a ball's first step on the diagonal passes a point beside it nearer than it stands to either end of
        # the step: a track there is kept off it as a track too near its points is (diag_shadow). A VIA SITE so near
        # it -- nearer than a via may stand to a track, though not so near either end -- has no via and the step at
        # once: the step is cut)
        P_, n_cut = R.near['P'], 0
        for b_ in R.ball.values():
            for k_, (a_, c_) in enumerate(DIAG):
                if any((b_[0] + t_ * a_ + x_, b_[1] + t_ * c_ + y_) in R.site_ok for t_ in range(R.m)
                       for x_, y_ in R.near['tdv'][((b_[0] + t_ * a_) % P_, (b_[1] + t_ * c_) % P_)][k_]):
                    R.cut[R.pad_layer].add((b_, (b_[0] + R.m * a_, b_[1] + R.m * c_)))
                    n_cut += 1
        if n_cut:
            print(f'  {R.ref}: {n_cut} ball(s)\' first step on the diagonal cut -- a via site beside it too near its track',
                  flush=True)
    # (HALF-PITCH: a track a step beside a via not its own is drawn a hair off it (via_off, lattice_group's field) --
    # on a layer other than the pads' by the lanes' route's audit's bar. Where that brings it nearer a pad than the
    # free test allows -- a part's pad among the balls -- it is drawn off by the pads' layer's hair alone, as where pads
    # stand either side of it (R.pb_near, {layer: {point: bits}}, bit b the way ORTH[b] the point is drawn); where even
    # that does, the point and the via behind it are kept apart as two lanes' copper too near each other are (R.pb))
    R.pb, R.pb_near = {}, {}
    if R.near is None:
        steps_ = ((R.hx, R.hy), (R.hy, R.hx))       # (a step across a row and the step along it; across a column)
        far_ = R.pushed_into_pad({L: tuple(max(via_off(rules, h_, al_)[0 if L == R.pad_layer else 1], 0.0)
                                           for h_, al_ in steps_) for L in layers})
        R.pb = R.pushed_into_pad({L: tuple(max(via_off(rules, h_, al_)[0], 0.0) for h_, al_ in steps_) for L in far_})
        R.pb_near = {L: {p_: b_ & ~R.pb.get(L, {}).get(p_, 0) for p_, b_ in v_.items() if b_ & ~R.pb.get(L, {}).get(p_, 0)}
                     for L, v_ in far_.items()}
        R.pb_near = {L: v_ for L, v_ in R.pb_near.items() if v_}
        n_ = lambda d_: sum(bin(b_).count('1') for v_ in d_.values() for b_ in v_.values())   # noqa: E731
        if far_:
            print(f'  {R.ref}: {n_(far_)} way(s) a track drawn off a via beside it would come too near a pad: '
                  f'{n_(R.pb_near)} drawn off it by the pads\' layer\'s hair alone, {n_(R.pb)} kept apart from that via', flush=True)
    # (...and a via inside a FILLED copper drawing of another net -- a tab, a net tie's bridge -- clears its strokes and
    # shorts it all the same: asked of the gate the fan-out engines ask, check_drc.FilledCopperGate)
    from check_drc import FilledCopperGate
    gate_ = FilledCopperGate(pcb)
    fill_ = {}

    def in_fill(s_, net):
        # (asked of every point for every net, and few points stand by a drawing at all: those alone are kept by the net)
        if not gate_:
            return False
        for key, n_ in ((s_, None), ((s_, net), net)):
            if key not in fill_:
                fill_[key] = gate_.via_hit(*R.xy(s_), via, n_, clr) is not None
            if not fill_[key]:
                return False
        return True
    R.occ = {L: {} for L in layers}
    R.vias = {}
    R.routes = {}
    R.let = {}              # (the balls let out on their own layer: let_out)
    R.told = None           # (the plan of the balls' vias, and other parts' pads' copper, as the one search laid them: one_sides.told)
    R.coupled = {}          # (a pair's legs left coupled: leg -> its mate; couple(), solve_pair)
    R.long_apart = set()    # (the pairs -- the first leg's name -- whose legs, laid alone, ran UNCOUPLED_MM or more)
    R.ver = next(_VER)
    # (the same state as arrays, kept by that version: what every lane laid asks of it -- its way out, the gate's
    # readings -- is answered off them, compiled)
    # (TWO TRACKS A STEP APART: two lanes' tracks on neighbouring points of a layer stand a half pitch apart, less
    # what each is drawn off a via a step behind it (via_off) -- to clear, no nearer than a track and the clearance.
    # Where the rules leave that short, whatever the vias, a lane's track is kept off a point that would bring it
    # there, a via off a site that would, as a track is off another's point; elsewhere nothing is asked)
    R.nb = nb_rules(R, layers, rules) if R.near is None else {}
    R.lat = _LatticeState(R.ni, R.nj, list(layers), bool(R.tight), list(R.vnear),
                          [R.nb[L_] for L_ in layers] if R.nb else [], (R.hx, R.hy))
    if R.near is not None:
        R.lat.set_fine(*fine_args(R, layers))
    if R.pb:
        R.lat.set_push(push_args(R, layers))
    R.sign = sign
    # (the board's own tracks: a point beside one is closed on its layer, and to a via, and so is a step that passes one
    # between two points that clear it -- Array.read_tracks)
    x0, y0 = R.xy((0, 0))
    x1, y1 = R.xy((R.ni - 1, R.nj - 1))
    # (...and a via goes through EVERY copper layer: a track or a part's drawn copper on a layer the lanes do not use, or
    # a pad there, stands in its way all the same)
    all_cu = set(pcb.board_info.copper_layers or ())
    R.read_tracks([s for s in pcb.segments if s.layer in all_cu
                   and not (max(s.start_x, s.end_x) < x0 - 1 or min(s.start_x, s.end_x) > x1 + 1
                            or max(s.start_y, s.end_y) < y0 - 1 or min(s.start_y, s.end_y) > y1 + 1)], rules)
    off_ = [l_ for l_ in all_cu if l_ not in R.free]
    if off_:
        for fp_ in pcb.footprints.values():
            for p in fp_.pads:
                if p.pad_type == 'np_thru_hole' or not (p.drill or '*.Cu' in p.layers or any(l_ in p.layers for l_ in off_)):
                    continue
                if not (x0 - 1 <= p.global_x <= x1 + 1 and y0 - 1 <= p.global_y <= y1 + 1):
                    continue
                e_ = R._pad_more(p, clr)            # (the pad's own clearance above the board's, as check_drc grades it)
                for i in range(R.ni):
                    for j in range(R.nj):
                        if RE.pad_gap(p, R.xy((i, j)), far=max(1.0, via / 2 + clr + e_)) < via / 2 + clr + e_ - 1e-6:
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
        # (...never finer than the via minimums the board's rules set the run's vias: rules.rung_floors, every rung
        # raised to them)
        floors_ = escalation_rungs(len(pcb.board_info.copper_layers or ()) or 4, extra_floors={
            k_: rules[f_] for k_, f_ in (('via_diameter', 'via_floor'), ('via_drill', 'drill_floor'),
                                         ('annular', 'ring_floor')) if rules.get(f_)} or None)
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
            # (...and ON A BALL THAT STANDS OFF ITS PAD, a row part's supply pin's, the run's own via)
            if R.pins_together and R.via_on_ball(p):
                R.inpad[R.ball[p.pad_number]] = (via, rules['via_drill'])
    # ---- the other nets' sites
    R.resv = Resv()
    R.others = {}
    R.local = {}
    valid = lambda s, net: (s in R.site_ok or R.site_nets.get(s) == net) and not in_fill(s, net)
    # (A POURED NET'S BALL IS DROPPED TO ITS PLANE: its via stands inside the outline of a pour of its net, where no
    # pour of another net fills before it -- route_layers.on_own_plane, the test a plane ball
    # by. On a layer split among several supplies a via beside the ball can stand in another rail's island, joined to
    # no pour once the board is filled. A ball with no such place for a via keeps every place: it is a signal's then,
    # a via for a track to reach)
    # (A PAD OF ANOTHER PART BENEATH THE ARRAY, ON ANOTHER FACE, THAT THE FIELD WALLED IN -- a decoupling capacitor's,
    # named by the step's own cage test of the field as laid (R.far_keep: 'REF.PAD', lattice_group.solve): the way to
    # it is a via of its own net on it or a clearance beside it, on a place its copper already leaves to no other
    # net (site_nets). A ball of its net takes such a place for its own via before any other (the sites' order
    # below), and the one via serves the ball and the pad, as a hand lays it. With the ball's via on another of its
    # places, a lane's track on the far layer ran between the pad and every place a via of its net could stand: the
    # pad shipped walled in, and the step's lesson for a walled pad -- other nets' vias to move -- had none to name.
    # Only the pads the field walls: kept for every such pad of an array before any field was laid, the places took
    # the lanes' ways on the far layer, and a two-layer board's lanes crossed half as often again)
    npads = collections.Counter(q.net_id for fp in pcb.footprints.values() for q in fp.pads)
    far_, pad_s = [], collections.defaultdict(set)
    far_keep = getattr(R, 'far_keep', None) or ()
    if FARPAD and far_keep:
        own_n = {p.net_id for p in R.pads if (R.ref, p.pad_number) in bus_pads}
        (xa_, ya_), (xb_, yb_) = R.xy((0, 0)), R.xy((R.ni - 1, R.nj - 1))
        had_ = set()
        for fp_ in pcb.footprints.values():
            if fp_.reference == R.ref:
                continue
            for p in fp_.pads:
                if f'{fp_.reference}.{p.pad_number}' not in far_keep \
                        or not p.net_id or p.net_id in own_n or npads[p.net_id] < 2 or p.drill or p.pad_type == 'np_thru_hole' \
                        or R.pad_layer in p.layers or '*.Cu' in p.layers \
                        or not (min(xa_, xb_) <= p.global_x <= max(xa_, xb_) and min(ya_, yb_) <= p.global_y <= max(ya_, yb_)):
                    continue
                near_ = sorted((RE.pad_gap(p, R.xy(s_)), s_) for s_, n_ in R.site_nets.items()
                               if n_ == p.net_id and valid(s_, p.net_id))
                cand_ = tuple(s_ for g_, s_ in near_ if g_ < via / 2 + clr - 1e-6)
                # (two pads of one net on the same places: one via there serves both)
                if cand_ and (p.net_id, cand_) not in had_:
                    had_.add((p.net_id, cand_))
                    far_.append((p.net_id, ('pad', fp_.reference, p.pad_number), cand_))
                    pad_s[p.net_id].update(cand_)
    regions_ = route_layers.zone_regions(pcb)
    onp_ = {}

    def on_plane(s_, net):
        key = (s_, net)
        if key not in onp_:
            onp_[key] = route_layers.on_own_plane(regions_, net, R.xy(s_))
        return onp_[key]
    R.on_plane, R.plane_need = on_plane, set()
    by = collections.defaultdict(list)
    from kicad_parser import pad_is_plated_through
    for p in R.pads:
        # (a net of one pad on the whole board joins nothing: a ball left unconnected wants no way out. A THROUGH-HOLE
        # PIN is its own via -- its barrel on every layer, its plane's and the router's alike: no copper of the plan's.
        # Given one, a connector's every pin took a via beside it or in its drill. A BALL THE BOARD ALREADY JOINS
        # (R.served) wants none either: no site kept below, so no way out of the array where none is left)
        if p.net_id and (R.ref, p.pad_number) not in bus_pads and npads[p.net_id] > 1 and p.pad_number not in R.served \
                and not pad_is_plated_through(p):
            by[p.net_id].append(p)
    def together(net, pads):
        """(R.pins_together) the balls of `net` as items: [(its balls, the places that serve them ALL)] -- balls with places
        in common one item, a via on one of those: two pins of a net side by side have no room for a via each, the two
        places nearer each other than two holes may stand, and no strap joins them (the via beside one ball stands too
        near the strap)"""
        at_ = {R.ball[p.pad_number]: {s_ for s_ in sites_of(R, R.ball[p.pad_number]) if valid(s_, net)} for p in pads}
        out, had_b = [], set()
        for b, cand_ in at_.items():
            if b in had_b:
                continue
            grp = [b]
            for nb in sorted(at_):
                if nb != b and nb not in had_b and cand_ & at_[nb]:
                    cand_ = cand_ & at_[nb]
                    grp.append(nb)
            had_b.update(grp)
            out.append((grp, cand_))
        return out
    alone_ = set()          # (the poured balls that tie to no neighbour along a row or a column)
    for net, pads in by.items():
        if net in plane_nets:
            # (a poured net: the balls that can tie -- neighbours along a row or a column -- are one group)
            pts = {R.ball[p.pad_number]: p for p in pads}
            seen = set()
            both_ = {grp_[0]: (grp_, c_) for grp_, c_ in together(net, pads)} if R.pins_together else {}
            for b0 in (both_ or pts):
                if b0 in seen:
                    continue
                grp, stack = [], [b0]
                seen.add(b0)
                while stack:
                    b = stack.pop()
                    grp.append(b)
                    if both_:
                        grp = list(both_[b0][0])
                        break
                    for a_, c_ in ORTH:
                        nb = (b[0] + 2 * R.m * a_, b[1] + 2 * R.m * c_)
                        # (two neighbours tie only where the board leaves the strap between them room -- FINE: every
                        # point of it, the lattice's lines between the two, but those in the two balls' own pads)
                        way_ = [(b[0] + t_ * a_, b[1] + t_ * c_) for t_ in range(2 * R.m + 1)]
                        if TIES != 2 and nb in pts and nb not in seen \
                                and all(q_ in R.free[R.pad_layer] or R.own.get(q_) in (b, nb) for q_ in way_[1:-1]) \
                                and not any(st_ in R.cut[R.pad_layer] for st_ in zip(way_, way_[1:])):   # (TIES: every poured ball a site of its own)
                            seen.add(nb)
                            stack.append(nb)
                    if R.shares_sites:
                        # (...and, where the array says so, balls of the net with a site in common: one via there
                        # serves them all -- a row part's two pins of a net at a corner)
                        mine_ = set(sites_of(R, b))
                        for nb in sorted(pts):
                            if nb not in seen and mine_ & set(sites_of(R, nb)):
                                seen.add(nb)
                                stack.append(nb)
                for b in grp:
                    for a_, c_ in ORTH:
                        if TIES == 1 and (b[0] + 2 * R.m * a_, b[1] + 2 * R.m * c_) in pts:
                            for t_ in range(1, 2 * R.m):
                                R.free[R.pad_layer].discard((b[0] + t_ * a_, b[1] + t_ * c_))     # (the strap between two tied balls)
                own_ = {pat_site(R, b) for b in grp} if PAT else set()
                cand_ = set(both_[b0][1]) if both_ else {s_ for b in grp for s_ in sites_of(R, b) if valid(s_, net)}
                # (PADVIA: ...or a via IN one of its balls' pads, as the standard field drops a plane ball's --
                # asked for after the sites beside the balls)
                inp_ = sorted(b for b in grp if b in R.inpad and valid(b, net)) if PADVIA and (len(grp) == 1 or not both_) else []
                if any(on_plane(s_, net) for s_ in cand_) or any(on_plane(b, net) for b in inp_):
                    cand_ = {s_ for s_ in cand_ if on_plane(s_, net)}
                    inp_ = [b for b in inp_ if on_plane(b, net)]
                    R.plane_need.update(grp)
                on_ = pad_s.get(net, ())
                R.resv.items[(net, b0)] = sorted(cand_, key=lambda s_: (s_ not in on_, s_ not in own_, s_)) + inp_
                if len(grp) == 1:
                    alone_.add((net, b0))
        elif OTHERS_VIA:
            # (every ball of another signal net a via site of its own, as a poured ball that ties to none -- pins_together:
            # its balls with places in common one)
            for grp, cand_ in (together(net, pads) if R.pins_together else
                               [([R.ball[p.pad_number]], {s_ for s_ in sites_of(R, R.ball[p.pad_number]) if valid(s_, net)}) for p in pads]):
                b = grp[0]
                own_ = {pat_site(R, b_) for b_ in grp} if PAT else set()
                on_ = pad_s.get(net, ())
                R.resv.items[(net, b)] = sorted(cand_, key=lambda s_: (s_ not in on_, s_ not in own_, s_))
                if PADVIA and len(grp) == 1 and b in R.inpad and valid(b, net):
                    R.resv.items[(net, b)].append(b)
        else:
            R.others['#' + str(net)] = (net, pads)      # (one of its balls must get out: a lane of its own, any way)
            # (where it has to go: a pad of its net within 3 mm of the array is a part beside it -- it goes there, and
            # the bus's lanes farther out are no fence to it)
            tg = [(q.global_x, q.global_y) for fp in pcb.footprints.values() if fp.reference != R.ref for q in fp.pads if q.net_id == net]
            near_ = [g for g in tg if max(x0 - g[0], g[0] - x1, y0 - g[1], g[1] - y1, 0.0) <= 3.0]
            R.local['#' + str(net)] = near_
    # (THE PATTERN's sites, each its ball's: of every ball that joins something, where a via fits for its net -- none of
    # a ball array's ball the board already joins (R.served: no item above), which asks for no place of any kind. A
    # row part's pin with a via in its pad keeps its pattern's site, as it did)
    done_ = {p.pad_number for p in R.pads if p.pad_number in R.served and (R.ref, p.pad_number) not in bus_pads} \
        if R.kind == 'bga' else set()
    R.pat_of = {}
    if PAT:
        for p in R.pads:
            if p.net_id and npads[p.net_id] > 1 and p.pad_number not in done_:
                b_ = R.ball[p.pad_number]
                s_ = pat_site(R, b_)
                if valid(s_, p.net_id):
                    R.pat_of[s_] = b_
    if EDGEVIA:
        # (...and the places no gap between the balls passes: a ball's own pad, where a via fits in it, and the point
        # straight off the edge of an outer ball. A track on another layer along a ROW OF BALLS stands on them, ball
        # after ball; along the gap beside the row it stands on none. NOT a row part's supply pin's ball, in the strip its
        # lanes pass: that is the pin's spare place, and one of its places is kept for it already)
        for p in R.pads:
            if p.net_id and npads[p.net_id] > 1 and p.pad_number not in done_:
                b_ = R.ball[p.pad_number]
                for s_ in R.edge_sites(b_, EDGEVIA) + ([b_] if b_ in R.inpad and not R.pins_together else []):
                    if valid(s_, p.net_id):
                        R.pat_of.setdefault(s_, b_)
    if far_:
        # (...KEPT, each pad's place: no lane's copper stands on every one of them on any layer -- settle. A pad a
        # ball group of its net reaches shares that group's one site: the group is held to the places that serve them
        # both; a pad none reaches keeps a site of its own. Each only where the bare array still gives every group
        # and pad kept before it a site -- a site of its own for every pad took one from the lanes for each, and the
        # search ran five times as long and left a lane no end)
        def short_of(items):
            """how many of `items` the bare array leaves no site: its matching, built as prepare builds it"""
            rv = Resv()
            rv.items = items
            return sum(1 for it_ in items if not rv.aug(it_, set(), lambda s_: False))
        base_ = short_of(dict(R.resv.items))
        shared_ = set()
        for net_, key_, cand_ in far_:
            done = False
            for it_ in [it_ for it_, ss_ in R.resv.items.items() if it_[0] == net_ and it_ not in shared_ and any(s_ in ss_ for s_ in cand_)]:
                trial = dict(R.resv.items)
                trial[it_] = [s_ for s_ in trial[it_] if s_ in cand_]
                if short_of(trial) <= base_:
                    R.resv.items[it_] = trial[it_]
                    shared_.add(it_)
                    done = True
                    break
            if not done:
                trial = dict(R.resv.items)
                trial[(net_, key_)] = list(cand_)
                if short_of(trial) <= base_:
                    R.resv.items[(net_, key_)] = list(cand_)
    R.unserved0 = [it for it in R.resv.items if not R.resv.aug(it, set(), lambda s: False)]
    # (TWO BALLS WITH ONE PLACE BETWEEN THEM: a ball the matching leaves short takes the place of a poured net's ball that
    # can do without it -- one with a ball of its net on the DIAGONAL, itself with a place of its own: tied to it by a
    # strap on the pads' layer through the gap between the four, laid from the start as the array's own copper -- as a
    # hand ties a rail's ball beside a signal's. Without it the poured net's ball had the place, first asked, and the
    # signal's was sent out of the array on a lane of its own on the pads' layer, a lane's channel, or walled in)
    R.ties = {}             # {the tied ball: (the ball it is tied to, their net)}
    if R.kind == 'bga' and OTHERS_VIA:
        R.unserved0 = [it for it in R.unserved0 if not _place_by_tie(R, it, alone_, set(), rules)]
    # (A BALL OF ANOTHER SIGNAL NET THE BARE ARRAY GIVES NO VIA PLACE -- every place beside it a pad of another part
    # beneath, or another ball's -- GETS OUT ON A LANE OF ITS OWN (R.others): its way out of the array is found first,
    # on the bare array, the bus's lanes give way round it, and it is drawn as its copper with theirs. The step's
    # fan-out track passes between two balls where the chain's own track may not, and the chain fans out no array the
    # step has served: a ball left bare there was left walled in, for all the grade could tell)
    # (...AND A POURED NET'S BALL THE SAME: a group of tied balls the bare array gives no via place has no drop to its
    # pour there, and no strap of the field reaches it -- out on a lane of its own, to where a via can drop it to its
    # pour beyond the array. Left out, such a ball had neither: a memory array's inner ground ball shipped walled in
    # and the whole group of four buses was laid again a rung down for it -- and with the rail poured as a region
    # under the arrays, a rail ball beside it as well)
    R.cutout = {}
    if OTHERS_VIA and CUT_OUT:
        pad_of = {R.ball[p.pad_number]: p for p in R.pads}
        for net_, b_ in R.unserved0:
            if b_ not in pad_of or (net_ in plane_nets and R.kind == 'row'):
                continue
            key_ = '#%d.%s' % (net_, pad_of[b_].pad_number)
            R.others[key_] = (net_, [pad_of[b_]])
            R.cutout[key_] = b_
        poured_ = sorted(f'{R.ref}.{pad_of[b_].pad_number}' for net_, b_ in R.unserved0
                         if net_ in plane_nets and b_ in pad_of and R.kind != 'row')
        if poured_:
            print(f'  {R.ref}: poured nets\' balls the bare array gives no via place, each out on a lane of its own: '
                  f'{", ".join(poured_)}', flush=True)
    R.valid = valid
    R.plane_nets = set(plane_nets)
    R.sup = {R.ball[p.pad_number]: net for net, pads in by.items() if OTHERS_VIA or net in plane_nets or len(pads) > 1 for p in pads
             if R.ball[p.pad_number] not in R.ties}
    if R.ties:
        num_ = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
        print(f'  {R.ref}: poured balls tied on the diagonal, their one place left to a ball with no other: '
              + ', '.join(f'{num_[b_]} to {num_[b2_]}' for b_, (b2_, _n) in sorted(R.ties.items())), flush=True)
    R.free0 = set(R.free[R.pad_layer]) | set(R.own)        # (FINE: a strap passes its two balls' own pads)
    _give_balls(R)
    R.un0 = unserved(R)


def _place_by_tie(R, it, alone, seen, rules):
    """whether item `it`, short of a place on the bare array, has one once a poured ball standing in its way -- or in that
    of a ball moved on for it -- is tied on the diagonal (prepare); the matching and R.ties changed where it has"""
    rv, pl, m = R.resv, R.pad_layer, R.m
    for s in rv.items[it]:
        if s in seen:
            continue
        seen.add(s)
        h = rv.match.get(s)
        if h is not None and h in alone and h[1] not in R.ties:
            net, b = h
            for a_, c_ in DIAG:
                b2 = (b[0] + 2 * m * a_, b[1] + 2 * m * c_)
                way_ = [(b[0] + t_ * a_, b[1] + t_ * c_) for t_ in range(1, 2 * m)]
                mid = way_[m - 1]
                if (net, b2) not in rv.match.values() or b2 in R.ties or any(q_ not in R.free[pl] for q_ in way_) \
                        or (b, mid) in R.cut[pl] or (b2, mid) in R.cut[pl]:
                    continue
                # (the via places of another net within a via's bar of the strap are none; none of them given to a ball)
                p0, p1, bar = R.xy(b), R.xy(b2), rules['via_size'] / 2 + rules['clearance'] + rules['fan_track'] / 2
                shut = {q_ for q_ in ((mid[0] + x_, mid[1] + y_) for x_ in range(-3 * m, 3 * m + 1) for y_ in range(-3 * m, 3 * m + 1))
                        if (q_ in R.site_ok or q_ in R.site_nets) and seg_dist(R.xy(q_), p0, p1) < bar - 1e-6}
                if s in shut or any(q_ in rv.match and rv.match[q_][0] != net for q_ in shut):
                    continue
                R.ties[b] = (b2, net)
                del rv.items[h]
                R.free[pl].difference_update(way_)
                for q_ in shut:
                    ok_ = q_ in R.site_ok or R.site_nets.get(q_) == net
                    R.site_ok.discard(q_)
                    R.site_nets.pop(q_, None)
                    if ok_:
                        R.site_nets[q_] = net
                for i_, ss_ in rv.items.items():
                    if i_[0] != net and shut & set(ss_):
                        rv.items[i_] = [q_ for q_ in ss_ if q_ not in shut]
                rv.match[s] = it
                return True
        if h is not None and _place_by_tie(R, h, alone, seen, rules):
            rv.match[s] = it
            return True
    return False


def _give_balls(R):
    """what serve() reads that never changes once the array is prepared, given to the compiled plan
    (LatticeState.unserved): each ball of a net that ties, with its sites in the order serve() asks them and
    serve()'s own tests of each that the state does not move -- a via of the ball's net fits there (R.valid), and it
    stands on the ball's plane where it must (serve's okp)"""
    need, balls = R.plane_need, []
    for b, net in R.sup.items():
        okp = (lambda s, net=net: bool(R.on_plane(s, net))) if b in need else (lambda s: True)
        balls.append((b, net, net in R.plane_nets, b in R.inpad, bool(R.valid(b, net)), okp(b),
                      [(s, bool(R.valid(s, net)), okp(s)) for s in sites_of(R, b)]))
    R.lat.set_balls(R.pad_layer, [(0, 0)] + balls_by(R, (0, 0)), balls, list(R.free0))


def strap_ways(R, b, a_, c_):
    """the ways of a strap from ball b to the next toward (a_, c_), each its points between the two: the straight one; and, where the lattice has a line close
    by either side of the balls' own (Array.gaps), one along each: a via beside the strap bars the straight one and one of those"""
    n = 2 * R.m
    line = [(b[0] + t * a_, b[1] + t * c_) for t in range(1, n)]
    g = R.gaps[1 if a_ else 0] if R.m > 1 else None
    return [line] + ([[(x + s * abs(c_), y + s * abs(a_)) for x, y in line] for s in (1, -1)] if g and g[0] == 'ball' else [])


def strap_way(R, b, a_, c_, vnet, laid=None, drawn=False):
    """the first of them (`laid` before all: the points it was laid by) no track and no via bars, of the lanes' or in `vnet`; or None. `drawn`: it may stand on them
    already, drawn before (supply_copper marks what it draws)"""
    pl, vias, free0 = R.pad_layer, R.vias, R.free0
    occ, cut, mine = R.occ[pl], R.cut[pl], '+%d' % R.sup[b]
    stands = lambda q: q in vias or q in vnet        # noqa: E731
    ways, ok = strap_ways(R, b, a_, c_), (None, mine) if drawn else (None,)
    for pts in ([laid] if laid else []) + ways:
        if any(q not in free0 or occ.get(q) not in ok or stands(q) for q in pts):
            continue
        if R.near is not None:
            if any(stands((q[0] + x, q[1] + y)) for q in pts for x, y in near_tv(R, pl, q)):
                continue
            if len(ways) > 1:
                # (off the balls' own line their pads keep no track off it: a track too near, a step barred by another part's pad)
                line = [b, *pts, (b[0] + 2 * R.m * a_, b[1] + 2 * R.m * c_)]
                if any(occ.get((q[0] + x, q[1] + y)) not in (None, mine) for q in pts for x, y in near_tt(R, q)) or any(t in cut for t in zip(line, line[1:])):
                    continue
        elif R.tight:
            q = pts[0]
            if stands((q[0] + c_, q[1] + a_)) and stands((q[0] - c_, q[1] - a_)):
                continue
        return pts
    return None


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

    (vnet {site: its via's net}, own {ball: its via's site, or the ball it straps to}, the balls left)
"""
    if R.told is not None:
        # (THE ONE SEARCH LAID THEM: the field drawn is the field searched)
        vnet, own, left = R.told[0]
        return dict(vnet), dict(own), list(left)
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

    fine = R.near is not None
    m = R.m

    def closes(s):
        """a via on s would close a strap planned: one beside s with a via on its other side -- FINE: one too near s"""
        if fine:
            return bool(mids) and any((s[0] + a_, s[1] + c_) in mids for a_, c_ in near_tv(R, pl, s))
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
                nb = (b[0] + 2 * m * a_, b[1] + 2 * m * c_)
                if sup.get(nb) != net or nb in own:
                    continue
                pts_ = strap_way(R, b, a_, c_, vnet)
                if pts_ is None:
                    continue
                own[nb] = b
                for q_ in pts_:
                    mids[q_] = nb
                stack.append(nb)

    need = R.plane_need
    okp = lambda s, b, net: b not in need or R.on_plane(s, net)       # noqa: E731  (a plane ball's via on its plane)

    def site_for(b, net):
        sites = sites_of(R, b)
        got = next((s for s in sites if vnet.get(s) == net and okp(s, b, net)), None)
        if got is None:
            got = next((s for s in sites if s not in vnet and valid(s, net) and okp(s, b, net) and match.get(s, (net,))[0] == net
                        and free(s) and spaced(s) and not closes(s)), None)
        if got is None and b in inpad and b not in vnet and valid(b, net) and okp(b, b, net) and match.get(b, (net,))[0] == net \
                and free(b) and spaced(b):
            got = b
        return got
    # 1. (the kept sites: the matching the lanes were routed under)
    for s_, it in sorted(match.items()):
        net = it[0]
        b = next((b_ for b_ in ([s_] + balls_by(R, s_))
                  if sup.get(b_) == net and b_ not in own and (b_ != s_ or b_ in inpad) and (b_ == s_ or s_ in sites_of(R, b_))), None)
        if b is not None and valid(s_, net) and okp(s_, b, net) and free(s_) and spaced(s_):
            vnet[s_] = net
            own[b] = s_
    # 2. (the straps from them)
    for b in sorted(own):
        spread(b)
    # 3. (each ball still left a via, the ball with the fewest places for one first)
    rest = [b for b in sup if b not in own]
    if rest:
        n_opt = {b: sum(1 for s in sites_of(R, b)
                        if vnet.get(s, sup[b]) == sup[b] and valid(s, sup[b]) and okp(s, b, sup[b])
                        and match.get(s, (sup[b],))[0] == sup[b] and (s in vnet or free(s)))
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
    for b in sorted(b_ for b_, t_ in own.items() if abs(t_[0] - b_[0]) + abs(t_[1] - b_[1]) == 2 * m and (t_[0] == b_[0] or t_[1] == b_[1])
                    and sup[b_] in R.plane_nets):
        t = own[b]
        pts_ = [q_ for q_, b_ in mids.items() if b_ == b]
        for q_ in pts_:
            del mids[q_]                        # (its own strap is no strap to close)
        got = site_for(b, sup[b])
        if got is not None:
            vnet[got] = sup[b]
            own[b] = got
        else:
            for q_ in pts_:
                mids[q_] = b
    return vnet, own, sorted(b for b in sup if b not in own)


def unserved(R):
    """the balls of the nets that tie that are CUT OFF as the lattice stands: the balls its supply copper, planned
    (serve), leaves without a via and without a strap to a ball that has one -- serve()'s third answer, from the
    compiled plan (the same tests in the same order, on the state as arrays)"""
    if R.told is not None:
        return set(R.told[0][2])
    return set(R.lat.unserved(R.ver, R.occ, R.vias, R.resv.match))


# AN ARRAY'S ROUTES HAVE A VERSION (R.ver): a number no other set of routes of any array has had in this process -- a
# new one at each lane put or taken off, and a state gone back to (restore) has the one it had. What is read off the
# routes alone (the lanes' exits, the faces' counts) is read once a version.
_VER = itertools.count(1)
_HERE = object()        # (this process: a state read in another -- a start's, handed over -- is new here)


def state(R):
    """the array's whole state, to go back to (restore) -- and the pairs it leaves coupled, and the balls let out on their own
    layer (let_out)"""
    return (dict(R.routes), {L: dict(o) for L, o in R.occ.items()}, dict(R.vias), dict(R.resv.match), (_HERE, R.ver),
            dict(R.coupled), dict(R.let), R.told, getattr(R, 'ways', None), getattr(R, 'loose', ()), getattr(R, 'later', ()),
            getattr(R, 'kept_apart', frozenset()), getattr(R, 'bytes_said', ()))


def let_out(R, let):
    """THE BALLS THE SEARCH LETS OUT ON THEIR OWN LAYER, WITH NO VIA (`let` {ball: its net}): each a way of its own (R.others, R.cutout) as a
    ball the bare array gives no via place, no place kept for it -- and the balls let out before that are not in `let` as prepare left them"""
    if let == R.let:
        return
    if not hasattr(R, '_before_let'):
        R._before_let = (dict(R.others), dict(R.cutout), set(R.un0), dict(R.resv.items), dict(R.sup))
    o_, c_, u_, i_, s_ = R._before_let
    R.others, R.cutout, R.un0, R.resv.items, R.sup = dict(o_), dict(c_), set(u_), dict(i_), dict(s_)
    pad_of = {R.ball[p.pad_number]: p for p in R.pads}
    for b, net in let.items():
        key = '#%d.%s' % (net, pad_of[b].pad_number)
        R.others[key], R.cutout[key] = (net, [pad_of[b]]), b
        R.un0.add(b)
        R.resv.items.pop((net, b), None)
        R.sup.pop(b, None)          # (no via of today's plan either: the field drawn is the field searched)
    R.let = dict(let)
    _give_balls(R)


def restore(R, sn):
    """the array as it stood at `sn` -- exactly: every lane, every point, every kept site"""
    R.routes, R.occ, R.vias, R.resv.match = dict(sn[0]), {L: dict(o) for L, o in sn[1].items()}, dict(sn[2]), dict(sn[3])
    R.ver = sn[4][1] if (len(sn) > 4 and sn[4][0] is _HERE) else next(_VER)
    if len(sn) > 5:
        R.coupled = dict(sn[5])
    if len(sn) > 6:
        let_out(R, sn[6])
    if len(sn) > 7:
        R.told = sn[7]
    if len(sn) > 8:
        R.ways = sn[8]          # (the source's: every party's way, for a search that goes on from them)
    if len(sn) > 9:
        R.loose = sn[9]         # (the pads that hang on nothing, of the bus that ends here: one_sides.worth counts them)
    if len(sn) > 10:
        R.later = sn[10]        # (...and how far off their lanes those stand that are left to the later steps)
    if len(sn) > 11:
        R.kept_apart = sn[11]   # (the source's: the lanes whose layers keep them off another bus's, one_buses)
    if len(sn) > 12:
        R.bytes_said = sn[12]   # (the source's: what each byte of a memory would cost on every layer, one_layer)
    R.lat.back(R.ver)




def settle(R, hold=()):
    """THE ONE GATE a change of the lattice's state passes -- a lane put, another net's way put: the kept sites it
    stands on (`hold`) are given up for others, and then EVERY supply ball is read again on the state as it now
    stands (not against what was cut off before). (True, {}) where each still has its copper but those the bare
    array itself cuts off; else (False, the balls cut off) with the kept sites as they were -- the caller takes its
    change back (restore)."""
    keep = dict(R.resv.match)
    # (EVERY kept site the copper now keeps a via off, read off the state itself -- not only those the caller knows its
    # change stands on: a new via past another lane's track closes the kept site on that track's other side)
    # (...taken() of each, off the arrays: the sites themselves, in the kept sites' own order)
    hold = set(hold) | {s for s in R.lat.taken_of(R.ver, R.occ, R.vias, R.resv.match)}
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
        its = of_line(R, leg, r)
        for L, p in r['pts'][1:] + diag_shadow(R, r['pts']):
            if its and occ[L].get(p) in its:
                continue                    # (its line's other lane stands there: put)
            if occ[L].get(p, leg) != leg:
                bad.append(f'{leg} and {occ[L][p]} both on {p} of {L}')
            occ[L][p] = leg
        if r['via'] is not None and not (its and vias.get(r['via']) in its):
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
    n_ = R.lat.differs(R.ver, R.occ, R.vias)
    if n_:
        bad.append(f'{n_} point(s) of the compiled state otherwise than recorded')
    for leg, r in R.routes.items() if R.pb else ():
        for L, p in r['pts'][1:]:
            bits = pb_bits(R, L, p)
            for b_, (a_, c_) in enumerate(ORTH):
                w = R.vias.get((p[0] - a_, p[1] - c_)) if bits >> b_ & 1 else None
                if w is not None and w != leg:
                    bad.append(f'{leg}\'s track on {p} of {L} drawn off {w}\'s via into a pad')
    under = [s for s in sorted(R.resv.match) if taken(R, s)]
    if under:
        bad.append(f'{len(under)} kept site(s) under a lane\'s copper, {under[:4]}')
    cut = sorted(unserved(R) - R.un0)
    if cut:
        bad.append(f'{len(cut)} supply ball(s) cut off, {cut[:6]}')
    return bad


def pads_copper(R, rules):
    """(tracks, vias) of the other parts' pads the one search served at this array, and of the ways on from their vias (R.told)"""
    tracks, vias, had = [], [], set(R.vias)
    if R.told is None:
        return tracks, vias
    w = rules['fan_track']
    for _k, net, L, track, v, _b in R.told[1]:
        tracks += eight_ways.tracks(track, w, L, net)
        if v is not None and v not in had:
            to = track[-1]
            R.vias[v] = '+%d' % net
            vias.append({'x': to[0], 'y': to[1], 'size': rules['via_size'], 'drill': rules['via_drill'], 'layers': ['F.Cu', 'B.Cu'], 'net_id': net})
    for net, pts in R.told[2]:
        for L, p in pts[1:]:
            R.occ[L][p] = '+%d' % net
    R.ver = next(_VER)
    return tracks, vias


def supply_copper(R, rules, plan=None):
    """the supply balls' copper as planned (serve; or `plan`, such a plan), drawn --
    the poured nets' balls': each via, each ball's stub to its via, each strap. A strap beside ONE via is drawn a
    hair off it, as a lane's track is.
    (tracks, vias, the poured nets' balls left unserved)"""
    pl = R.pad_layer
    mark = lambda net: '+%d' % net
    tracks, vias = [], []
    vnet, own, pending = plan if plan is not None else serve(R)
    drawn = lambda b: OTHERS_VIA or R.sup[b] in R.plane_nets
    is_site = R.is_site
    # (A BALL OFF ITS PAD -- a row part's pin served by a point beside it, lattice_array.QfnArray -- its stub from the
    # pad to that point, drawn with whatever joins the ball to a via)
    pad_at = {R.ball[p.pad_number]: p for p in R.pads}
    for b in sorted(own):
        st_ = R.pad_stub(pad_at[b]) if drawn(b) and b in pad_at else None
        if st_ is not None:
            tracks += eight_ways.tracks(st_, rules['fan_track'], pl, R.sup[b])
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
            tracks += eight_ways.tracks([R.xy(b), R.xy(t)], rules['fan_track'], pl, net)
    # (the straps)
    for b, t in sorted(own.items()):
        if not drawn(b) or is_site(b, t):
            continue
        net = R.sup[b]
        a_, c_ = (t[0] - b[0]) // (2 * R.m), (t[1] - b[1]) // (2 * R.m)
        mid = (b[0] + R.m * a_, b[1] + R.m * c_)
        side = [q_ for q_ in ((mid[0] + c_, mid[1] + a_), (mid[0] - c_, mid[1] - a_)) if q_ in R.vias]
        line = strap_ways(R, b, a_, c_)[0]
        laid = R.told[5].get(b) if R.told is not None and len(R.told) > 5 else None
        pts_ = strap_way(R, b, a_, c_, vnet, laid, True) or laid or line
        for q_ in pts_:
            R.occ[pl][q_] = mark(net)
        pa, pb, pm = R.xy(b), R.xy(t), R.xy(mid)
        dl = via_off(rules, R.hy if a_ else R.hx, R.hx if a_ else R.hy)[0]
        if R.tight and side and dl > 0:
            vq = R.xy(side[0])
            n_ = math.hypot(pm[0] - vq[0], pm[1] - vq[1]) or 1.0
            pm2 = (pm[0] + dl * (pm[0] - vq[0]) / n_, pm[1] + dl * (pm[1] - vq[1]) / n_)
            tracks += eight_ways.tracks([pa, pm2, pb], rules['fan_track'], pl, net)
        elif pts_ != line:
            tracks += eight_ways.tracks([pa, R.xy(pts_[0]), R.xy(pts_[-1]), pb], rules['fan_track'], pl, net)
        else:
            tracks += eight_ways.tracks([pa, pb], rules['fan_track'], pl, net)
    R.ver = next(_VER)          # (the vias and straps marked above: the state is no longer the lanes' alone)
    for b, (b2, net) in sorted(getattr(R, 'ties', {}).items()):
        tracks += eight_ways.tracks([R.xy(b), R.xy(b2)], rules['fan_track'], pl, net)
    left = [b for b in pending if drawn(b)]
    if left and WHY:
        num = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
        for b in left:
            net = R.sup[b]
            st_ = []
            for a_, c_ in DIAG:
                s_ = (b[0] + R.m * a_, b[1] + R.m * c_)
                st_.append(f'{s_}:' + ('no via fits' if not R.valid(s_, net) else f'kept for {R.resv.match[s_]}' if s_ in R.resv.match and R.resv.match[s_][0] != net
                                       else f'a via of net {vnet[s_]}' if s_ in vnet else 'taken' if taken(R, s_) else 'FREE'))
            print(f'     WHY {R.ref}.{num.get(b)} unserved: in its pad {"a via fits" if b in R.inpad else "no via fits"}; sites {st_}', flush=True)
    return tracks, vias, left


def joined(pads, tracks, vias):
    """THE DRAWN COPPER READ BACK, by its geometry alone -- no lattice, no plan: of the pads given, [(ref, number), ..]
    those NOT joined by tracks of their net, on their layer, to a via of their net (a via in the pad, a track from
    the pad to a via, or to another pad that is so joined). `pads`: [(ref, number, x, y, half its copper, layer,
    net)]; tracks and vias as they go to the writer (a via with `on` False only joins what touches it: it is not the end)."""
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
                # (a track's end on another track of its layer, at its end or on its way)
                for k2, t2 in enumerate(ts):
                    if k2 != k and t2['layer'] == t['layer'] and seg_dist(q, t2['start'], t2['end']) <= (t['width'] + t2['width']) / 2:
                        par[find(e)] = find(len(nodes) + 2 * k2)
        for n_, (kind, x, y, r_, L) in enumerate(nodes):
            if kind != 'v':
                continue
            for m_, (kind2, x2, y2, r2, L2) in enumerate(nodes):
                if kind2 == 'p' and math.hypot(x - x2, y - y2) <= r2 + 1e-6:
                    par[find(n_)] = find(m_)                       # (a via in the pad)
        has_via = {find(len(pi) + n_) for n_, v in enumerate(vs) if v.get('on', True)}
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
    pads, bare, out_, hung, pins = [], set(), set(), [], []
    for R in Rs:
        num = {R.ball[p.pad_number]: p for p in R.pads}
        # (...and a part's read plainly: its supply pins' copper is ways the search laid, each to a via or to copper of its net)
        ways_ = {b: n for b, n in (getattr(R, 'let', None) or {}).items() if getattr(R, 'searched', False) and (n in R.plane_nets or n in R.supply_nets)}
        for b, net in sorted(list(R.sup.items()) + [(b_, n_) for b_, (_b2, n_) in getattr(R, 'ties', {}).items()]
                             + list(ways_.items())):
            if OTHERS_VIA or net in R.plane_nets:
                p = num[b]
                pads.append((R.ref, p.pad_number, p.global_x, p.global_y, min(p.size_x, p.size_y) / 2, R.pad_layer, net))
                if b in R.un0 and b not in ways_:
                    bare.add((R.ref, p.pad_number))
                if b in (getattr(R, 'cutout_drawn', None) or ()):
                    out_.add((R.ref, p.pad_number))
        for k, net, L, track, _v, stands in (R.told[1] if getattr(R, 'told', None) is not None else ()):
            # (...and the pads of other parts the search served here, one by a barrel the board has, one on a lane's own net by its lane: joined to
            # that lane's pin, its via or its own no end of it)
            (ref, num_), at, to = k.rsplit('.', 1), track[0], track[-1]
            if isinstance(stands, tuple):
                hung.append((ref, num_, at[0], at[1], 0.0, L, net))
                pins.append((R.ref, stands[0], *stands[1:], net))
                continue
            vias = vias + [{'x': to[0], 'y': to[1], 'net_id': net, 'size': 0.0}] if stands else vias
            pads.append((ref, num_, at[0], at[1], 0.0, L, net))
    not_j = joined(pads, tracks, vias)
    if hung:
        not_j += joined(hung + pins, tracks, [dict(v, on=False) for v in vias] + [{'x': p[2], 'y': p[3], 'net_id': p[6], 'size': 0.0} for p in pins])
        pads += hung
    lost_ = [x for x in not_j if x not in bare]
    print(f'  {"EVERY OTHER BALL" if OTHERS_VIA else "SUPPLY BALLS"} READ BACK OFF THE DRAWN COPPER: {len(pads) - len(not_j)} of {len(pads)} joined to a via; not joined {len(not_j)}: '
          f'{len(not_j) - len(lost_)} the bare array cuts off {[f"{r_}.{n_}" for r_, n_ in not_j if (r_, n_) in bare][:8]} '
          f'({sum(1 for x in not_j if x in out_)} with their way out of the array drawn), '
          f'{len(lost_)} LOST TO THE LANES {[f"{r_}.{n_}" for r_, n_ in lost_][:12]}', flush=True)
    return lost_


def fine_args(R, layers):
    """FINE: the near tables (R.near) as the compiled state takes them -- (m, the period P, the pads' layer's place
    among `layers`, tt a class, tv[k] a class, td a class the four diagonals), a point's class its place in the period,
    (i % P) * P + j % P"""
    nr = R.near
    P = nr['P']
    cls = [(ci, cj) for ci in range(P) for cj in range(P)]
    return (R.m, P, list(layers).index(R.pad_layer) if R.pad_layer in layers else 0,
            [list(nr['tt'][c]) for c in cls], [[list(nr['tv'][k][c]) for c in cls] for k in (0, 1)],
            [[list(d_) for d_ in nr['td'][c]] for c in cls])


def push_args(R, layers):
    """HALF-PITCH: R.pb as the compiled state takes it -- a layer's bits a point (flat i * nj + j), each layer of
    `layers` in its order"""
    out = []
    for L in layers:
        a = np.zeros(R.ni * R.nj, np.uint8)
        for (i, j), b in R.pb.get(L, {}).items():
            a[i * R.nj + j] = b
        out.append(a.tolist())
    return out


def pb_bits(R, L, p):
    """HALF-PITCH: the ways a track on point p of layer L, drawn off a via a step behind it, comes too near a pad (R.pb)"""
    return R.pb.get(L, {}).get(p, 0) if R.pb else 0


def near_tt(R, p):
    """FINE: the steps off point p to another lane's track that stands too near a track on p (R.near)"""
    P = R.near['P']
    return R.near['tt'][(p[0] % P, p[1] % P)]


def near_tv(R, L, p):
    """FINE: the steps off point p, on layer L, to a via too near a track there -- or to a track too near a via on p"""
    P = R.near['P']
    return R.near['tv'][0 if L == R.pad_layer else 1][(p[0] % P, p[1] % P)]


def diag_shadow(R, pts):
    """FINE: the points beside a way's steps on the diagonal (a ball's first, to the site beside it) a track on which
    stands too near the step's track though not too near either of its ends (Array.near_tables' td): [(layer, point)].
    The way's track stands on them for every other lane's (put, rip, audit, moved_by): a lane's track there is in its
    way as on its points"""
    if R.near is None:
        return []
    P, td = R.near['P'], R.near['td']
    out = []
    for (L1, p1), (L2, p2) in zip(pts, pts[1:]):
        d = (p2[0] - p1[0], p2[1] - p1[1])
        if L1 != L2 or abs(d[0]) != 1 or abs(d[1]) != 1:
            continue
        for a_, c_ in td[(p1[0] % P, p1[1] % P)][DIAG.index(d)]:
            q = (p1[0] + a_, p1[1] + c_)
            if 0 <= q[0] < R.ni and 0 <= q[1] < R.nj and (L1, q) not in out and (L1, q) not in pts:
                out.append((L1, q))
    return out


UNCOUPLED_MM = 3.0  # a pair's legs may run apart, single-ended, this far (a pair runs coupled but for a short leg)


def held_by(R, r):
    """the reserved sites a route stands on, or beside where the rules forbid a via there"""
    used = {p for _L, p in r['pts']} | ({r['via']} if r['via'] is not None else set())
    hold = {s for s in used if s in R.resv.match}
    near = set()
    pts1 = r['pts'][1:]
    if R.near is not None and pts1 and R.resv.match:
        # (FINE: a kept site too near a track of the route, its ball's own first point aside -- each kept site asked
        # whether it stands at one of the steps near_tv gives off a point of the route: the sites are few, the steps many)
        tv_, rad = _tv_sets(R)
        P_, pl_ = R.near['P'], R.pad_layer
        xs, ys = [p[0] for _L, p in pts1], [p[1] for _L, p in pts1]
        x0, x1, y0, y1 = min(xs) - rad, max(xs) + rad, min(ys) - rad, max(ys) + rad
        for s in R.resv.match:
            if not (x0 <= s[0] <= x1 and y0 <= s[1] <= y1):
                continue
            for L, p in pts1:
                d = (s[0] - p[0], s[1] - p[1])
                if -rad <= d[0] <= rad and -rad <= d[1] <= rad and d in tv_[0 if L == pl_ else 1][(p[0] % P_, p[1] % P_)]:
                    near.add(s)
                    break
    if R.tight:
        for p in used:
            for d1, d2 in (((1, 0), (-1, 0)), ((0, 1), (0, -1))):
                n1, n2 = (p[0] + d1[0], p[1] + d1[1]), (p[0] + d2[0], p[1] + d2[1])
                if (n1 in R.resv.match or n1 in R.vias) and (n2 in R.resv.match or n2 in R.vias):
                    near |= {n1, n2}
    if r['via'] is not None:
        near |= {(r['via'][0] + a_, r['via'][1] + c_) for a_, c_ in R.vnear}
    if R.pb:
        # (HALF-PITCH: a kept site a step behind a track of the route, whose via would draw the track into a pad)
        for L, p in r['pts'][1:]:
            bits = pb_bits(R, L, p)
            near |= {(p[0] - a_, p[1] - c_) for b_, (a_, c_) in enumerate(ORTH) if bits >> b_ & 1}
    return hold | (near & set(R.resv.match))


def nb_rules(R, layers, rules):
    """layer -> (the least centre to centre of two lanes' tracks, how far a track a step beside a via is drawn off it
    along a row, along a column) -- where two tracks a step apart can stand nearer than that once drawn off their vias;
    else {} (nothing asked)"""
    need = rules['fan_track'] + rules['clearance']          # (every track of the lattice is drawn at the fan-out's width)
    (dx1, dx2), (dy1, dy2) = via_off(rules, R.hx, R.hy), via_off(rules, R.hy, R.hx)
    out = {L: (need, max(dx1 if L == R.pad_layer else dx2, 0.0), max(dy1 if L == R.pad_layer else dy2, 0.0)) for L in layers}
    short = any(R.hx - 2 * px < need - 1e-9 or R.hy - 2 * py < need - 1e-9 for _n, px, py in out.values())
    return out if short else {}


def drawn_off(R, L, p, d, own):
    """how far own's track on point p of layer L is drawn off a via a step behind it, toward d: a via not its own, or
    a kept site"""
    b = (p[0] - d[0], p[1] - d[1])
    w = R.vias.get(b)
    if (w is not None and w != own) or b in R.resv.match:
        return R.nb[L][1] if d[0] else R.nb[L][2]
    return 0.0


def too_near(R, L, p, d, me, other):
    """me's track on p and other's a step on toward d, both on layer L: nearer than the rules once drawn off their vias"""
    h = R.hx if d[0] else R.hy
    q = (p[0] + d[0], p[1] + d[1])
    return h - drawn_off(R, L, p, d, me) - drawn_off(R, L, q, (-d[0], -d[1]), other) < R.nb[L][0] - 1e-9


def pushes_into(R, s, but=None):
    """a via on site s draws a lane's track a step beside it off it, into another lane's track a step past that"""
    for L, (need, px, py) in R.nb.items():
        occ = R.occ[L]
        for a_, c_ in ORTH:
            o = occ.get((s[0] + a_, s[1] + c_))
            if o is None or o == but:
                continue
            q = (s[0] + 2 * a_, s[1] + 2 * c_)
            o2 = occ.get(q)
            if o2 is None or o2 == o or o2 == but:
                continue
            h, p_ = (R.hx, px) if a_ else (R.hy, py)
            if h - p_ - drawn_off(R, L, q, (-a_, -c_), o2) < need - 1e-9:
                return True
    return False


def taken(R, s, but=None):
    """site s can carry no reserved via: a lane's track on some layer, a lane's via on it or a step beside it -- or,
    where the rules leave no room beside a via, a lane's track a step beside it"""
    occs = R.occ.values()
    for o in occs:
        v = o.get(s)
        if v is not None and v != but:
            return True
    vias = R.vias
    if R.tight:
        match = R.resv.match
        for a_, c_ in ORTH:
            far = (s[0] + 2 * a_, s[1] + 2 * c_)
            if far in vias or far in match:
                nb = (s[0] + a_, s[1] + c_)
                for o in occs:
                    v = o.get(nb)
                    if v is not None and v != but:
                        return True
    v = vias.get(s)
    if v is not None and v != but:
        return True
    if R.nb and pushes_into(R, s, but):
        return True
    if R.near is not None:
        # (FINE: a lane's track too near a via on s, on any layer)
        for L, o in R.occ.items():
            for a_, c_ in near_tv(R, L, s):
                v = o.get((s[0] + a_, s[1] + c_))
                if v is not None and v != but:
                    return True
    for a_, c_ in R.vnear:
        v = vias.get((s[0] + a_, s[1] + c_))
        if v is not None and v != but:
            return True
    if R.pb:
        # (HALF-PITCH: a lane's track a step beside s that a via there would draw into a pad, R.pb)
        for L, pb_ in R.pb.items():
            o = R.occ[L]
            for b_, (a_, c_) in enumerate(ORTH):
                q = (s[0] + a_, s[1] + c_)
                if pb_.get(q, 0) >> b_ & 1:
                    v = o.get(q)
                    if v is not None and v != but:
                        return True
    return False


N_ROUTE = [0]           # the lanes' routes asked for so far: the measure of the search's work (a count, not a clock)


DIR8 = ORTH + DIAG       # (a cut step's bit in a point's mask, as the compiled route reads them)


def _route_static(R, layers):
    """the array's fixed facts as the compiled route reads them (built once an array, after prepare): a layer's points
    a track may stand on, and the steps out of each point that do not clear a pad (a bit of DIR8 a point); the
    pattern's sites (the flat index of the ball each is the site of, else -1); and each net's via sites, asked as the
    route comes to them (0 not yet asked, 1 a via may stand there, 2 not)"""
    key = tuple((L, len(R.free.get(L, ()))) for L in layers) + (len(R.pat_of),)
    lr = getattr(R, '_route_static', None)
    if lr is None or lr['key'] != key:
        n = R.ni * R.nj
        free, cut = {}, {}
        for L in layers:
            a = np.zeros(n, np.uint8)
            for i, j in R.free.get(L, ()):
                a[i * R.nj + j] = 1
            free[L] = a
            c = np.zeros(n, np.uint8)
            for p, q in R.cut.get(L, ()):
                # (FINE: a ball's first step on the diagonal, m points on, is that diagonal's bit)
                d_ = (q[0] - p[0], q[1] - p[1])
                if abs(d_[0]) > 1 or abs(d_[1]) > 1:
                    d_ = ((d_[0] > 0) - (d_[0] < 0), (d_[1] > 0) - (d_[1] < 0))
                c[p[0] * R.nj + p[1]] |= 1 << DIR8.index(d_)
            cut[L] = c
        pat = np.full(n, -1, np.int32)
        for s_, b_ in R.pat_of.items():
            pat[s_[0] * R.nj + s_[1]] = b_[0] * R.nj + b_[1]
        lr = R._route_static = {'key': key, 'free': free, 'cut': cut, 'pat': pat, 'via': {}}
    return lr


def route(R, leg, pad, net, layers, pl, inner, exit_cost, forbid, push=False, keep=()):
    """the cheapest path of `leg` from its ball to the array's edge under exit_cost(layer, edge point); None, or
    {'cost', 'pts': [(layer, point)..], 'via': point or None, 'exit': (layer, point)}. The search is grid_router's
    (Rust: LatticeState.route), on the array's live state as it stands: a step along a row or column, the ball's first also
    on the diagonal, a via from the pads' layer to each other; what another lane's or another net's copper in the way
    costs -- a lane's own way out of `keep` never moved; with `push`, another bus lane moved at a price; another net's
    escape always gives way to a bus lane -- a track between two vias, a pattern's site another ball wants, the ring
    and a layer's dearness"""
    N_ROUTE[0] += 1
    if R.coupled:
        # (a pair left coupled is never moved by another lane: it is laid again only with its mate)
        keep = tuple(keep) + tuple(sorted(c_ for c_ in R.coupled if c_ != leg and c_ in R.routes and c_ not in keep))
    ball = R.ball[pad.pad_number]
    shut = getattr(R, 'shut', None)
    if shut:
        # (a row part's points straight out of the other pins' pads: each its own lane's alone)
        forbid = set(forbid) | shut[ball]
    lay = [pl] + list(inner)
    dear = getattr(R, 'dear', None) or {}
    lr = _route_static(R, list(dict.fromkeys(list(layers) + lay)))
    vc = lr['via'].get(net)
    if vc is None:
        vc = lr['via'][net] = np.zeros(R.ni * R.nj, np.uint8)
    got = R.lat.route(R.ver, R.occ, R.vias, ball, lay, list(layers), lr['free'], lr['cut'], lr['pat'], vc, R.valid, net,
                      R.resv.match, forbid, keep, leg, push, R.step,
                      [dear.get(L, 0.0) / R.m for L in lay], RING / R.m, SOFT, RIP, SITEC, VIA, INPAD, PAT, pat_site(R, ball),
                      VIA_BESIDE, exit_cost)
    if got is None:
        return None
    cost, pts, via, (xl, xi, xj) = got
    return {'cost': cost, 'pts': [(lay[li], (i, j)) for li, i, j in pts], 'via': via, 'exit': (lay[xl], (xi, xj))}


def moved_by(R, leg, r, layers):
    """the other nets' escapes a bus lane's route stands on, or beside where the rules forbid it"""
    # (every owner read is collected as it is read, None and `leg` itself taken out once at the end: the set the reads
    # name, as each was once added alone)
    out = set()
    put_ = out.add
    occ, vget = R.occ, R.vias.get
    pts1 = r['pts'][1:]
    for L, p in pts1:
        put_(occ[L].get(p))
        put_(vget(p))
        if R.tight:
            for d1, d2 in (((1, 0), (-1, 0)), ((0, 1), (0, -1))):
                n1, n2 = (p[0] + d1[0], p[1] + d1[1]), (p[0] + d2[0], p[1] + d2[1])
                if (n1 in R.resv.match or R.vias.get(n1) not in (None, leg)) and (n2 in R.resv.match or R.vias.get(n2) not in (None, leg)):
                    put_(R.vias.get(n1))
                    put_(R.vias.get(n2))
    # (FINE: another lane's track beside a diagonal step of this route, nearer its track than its points stand)
    for L, p in diag_shadow(R, r['pts']):
        put_(occ[L].get(p))
    if R.pb:
        # (HALF-PITCH: a via not this lane's a step behind a track of it, that would draw the track into a pad; another
        # lane's track a step beside its via, that the via would so draw -- R.pb)
        for L, p in pts1:
            bits = pb_bits(R, L, p)
            for b_, (a_, c_) in enumerate(ORTH):
                if bits >> b_ & 1:
                    put_(vget((p[0] - a_, p[1] - c_)))
        if r['via'] is not None:
            s = r['via']
            for L in layers:
                for b_, (a_, c_) in enumerate(ORTH):
                    q = (s[0] + a_, s[1] + c_)
                    if pb_bits(R, L, q) >> b_ & 1:
                        put_(occ[L].get(q))
    if r['via'] is not None:
        p = r['via']
        for L in layers:
            put_(occ[L].get(p))
        for a_, c_ in R.vnear:
            put_(vget((p[0] + a_, p[1] + c_)))
        for a_, c_ in ORTH:
            nb = (p[0] + a_, p[1] + c_)
            if R.tight:
                # (a track beside this via alone stands, a hair off it: moved only where it would be between two)
                far = (p[0] + 2 * a_, p[1] + 2 * c_)
                if not VIA_BESIDE or far in R.vias or far in R.resv.match:
                    for L in layers:
                        put_(occ[L].get(nb))
    if R.near is not None:
        # (FINE: another lane's track too near a track of this route, a via too near one; a track too near its via)
        for L, p in pts1:
            og = occ[L].get
            x, y = p
            out.update([og((x + a_, y + c_)) for a_, c_ in near_tt(R, p)])
        # (...a via too near a track of the route: each via asked whether it stands at one of the steps near_tv gives
        # off a point of the route -- the vias are few, the steps many)
        if R.vias and pts1:
            tv_, rad = _tv_sets(R)
            P_, pl_ = R.near['P'], R.pad_layer
            xs, ys = [p[0] for _L, p in pts1], [p[1] for _L, p in pts1]
            x0, x1, y0, y1 = min(xs) - rad, max(xs) + rad, min(ys) - rad, max(ys) + rad
            for q, own in R.vias.items():
                if own in out or not (x0 <= q[0] <= x1 and y0 <= q[1] <= y1):
                    continue
                for L, p in pts1:
                    d = (q[0] - p[0], q[1] - p[1])
                    if -rad <= d[0] <= rad and -rad <= d[1] <= rad and d in tv_[0 if L == pl_ else 1][(p[0] % P_, p[1] % P_)]:
                        put_(own)
                        break
        if r['via'] is not None:
            p = r['via']
            x, y = p
            for L in layers:
                og = occ[L].get
                out.update([og((x + a_, y + c_)) for a_, c_ in near_tv(R, L, p)])
    if R.nb:
        # (two tracks a step apart nearer than the rules once drawn off their vias: the other lane's moves -- beside
        # a track of this route, or beside its via and drawn off it into a track past)
        for L, p in pts1:
            if L not in R.nb:
                continue
            for d in ORTH:
                o2 = occ[L].get((p[0] + d[0], p[1] + d[1]))
                if o2 is not None and o2 != leg and too_near(R, L, p, d, leg, o2):
                    put_(o2)
        if r['via'] is not None:
            p = r['via']
            for a_, c_ in ORTH:
                nb = (p[0] + a_, p[1] + c_)
                for L in layers:
                    if L not in R.nb:
                        continue
                    o = occ[L].get(nb)
                    if o is None or o == leg:
                        continue
                    q = (nb[0] + a_, nb[1] + c_)
                    o2 = occ[L].get(q)
                    if o2 is None or o2 == o or o2 == leg:
                        continue
                    h, p_ = (R.hx, R.nb[L][1]) if a_ else (R.hy, R.nb[L][2])
                    if h - p_ - drawn_off(R, L, q, (-a_, -c_), o2) < R.nb[L][0] - 1e-9:
                        put_(o)
    out.discard(None)
    out.discard(leg)
    return out


def _tv_sets(R):
    """near_tv's steps as sets, by the same index (0 the pads' layer, 1 another; the point's phase), and the farthest
    step either way: built once for the array's R.near (kept with it, so a near table built anew is read anew)"""
    tv = R.near['tv']
    c = getattr(R, '_tv_cache', None)
    if c is None or c[0] is not tv:
        sets = [{k: frozenset(v) for k, v in tv[i].items()} for i in (0, 1)]
        rad = max([max(abs(a_), abs(c_)) for i in (0, 1) for v in tv[i].values() for a_, c_ in v] or [0])
        c = R._tv_cache = (tv, sets, rad)
    return c[1], c[2]


def of_line(R, leg, r):
    """the lanes at array R, `leg` with the route `r` not among them, of the same line: from the source to a chip and on from there to the next, the two stand on the same stub and via at
    the ball they have in common (route `line`: one_sides.write_back). What one of them stands on already stays its own"""
    return {l for l, q in R.routes.items() if l != leg and q.get('line') == r['line']} if r.get('line') is not None else ()


def put(R, leg, r):
    sh, its = diag_shadow(R, r['pts']), of_line(R, leg, r)
    on = [(L, p) for L, p in r['pts'][1:] + sh if R.occ[L].get(p) not in its] if its else r['pts'][1:] + sh
    via = None if its and R.vias.get(r['via']) in its else r['via']
    for L, p in on:
        R.occ[L][p] = leg
    if via is not None:
        R.vias[via] = leg
    R.routes[leg] = r
    was = R.ver
    R.ver = next(_VER)
    R.lat.put(was, R.ver, leg, r['pts'][:1] + on, via)


def rip(R, leg):
    r = R.routes.pop(leg, None)
    if r is None:
        return None
    was = R.ver
    R.ver = next(_VER)
    sh = diag_shadow(R, r['pts'])
    for L, p in r['pts'][1:] + sh:
        if R.occ[L].get(p) == leg:
            del R.occ[L][p]
    if r['via'] is not None and R.vias.get(r['via']) == leg:
        del R.vias[r['via']]
    R.lat.rip(was, R.ver, leg, r['pts'] + sh, r['via'])
    return r


def rivers(st):
    """the place of each net of the plan state `st` in its RIVERS -- the nets whose taut paths run together
    (lattice_capture.bus_state's buses), largest first, the rest after them, a pair whole: the order
    the bus's ladder gives its nets. {net: place}"""
    import make_bench as _mb
    bs_ = sorted((list(b_) for b_ in st.get('buses') or ()), key=len, reverse=True)
    in_ = {n_ for b_ in bs_ for n_ in b_}
    lad = [n_ for rv_ in _mb.pairs_whole(bs_ + [[n_] for n_ in st['launch'] if n_ not in in_]) for n_ in rv_]
    return {n_: i_ for i_, n_ in enumerate(lad)}


class RoundWays:
    """THE WAY ROUND A ROW PART'S END, as the lanes' route's frame reads it (whole_frame.Group, _stack_rings), for a bus
    from array A to the parts `Bs`: each end's place on the walk round the parts and whether a lane comes in there from
    the front or round a side; where the way round a side starts -- beside the outermost of the parts' pads and the lanes'
    ends on that side, a lane pitch out, moved back toward the source until it clears them by two --; and so the
    crossings a lane that goes round must make before that and has no room for (gap_over): beside another part, whose
    ends stand close to the source, there is next to none. A lane comes in by an end of a part that has no pins where
    there is. And an end BETWEEN two parts: the frame holds a lane out of each other part's pads' box, grown on every
    side by how far its own lanes' ends stand off it (whole_frame.grown) -- one that ends inside that box is not come
    to at all (shut_in)"""

    def __init__(self, cap, Bp, A, Bs, rules):
        import whole_frame as wf
        self.wf, self.A, self.rules = wf, A, rules
        st = cap['st']
        fpcb, self.refs = st['pcb'], [B.ref for B in Bs]
        # (the bus's own frame: the board turned by quarter turns, read off the source's pads)
        cp = {p.pad_number: (p.global_x, p.global_y) for p in fpcb.footprints[A.ref].pads}
        bp = {p.pad_number: (p.global_x, p.global_y) for p in Bp.footprints[A.ref].pads}
        ks = sorted(cp)[:1] + sorted(cp)[len(cp) // 2:len(cp) // 2 + 1] + sorted(cp)[-1:]
        for k_ in range(4):
            q0 = self.turned(cp[ks[0]], k_)
            sh = (bp[ks[0]][0] - q0[0], bp[ks[0]][1] - q0[1])
            if all(math.hypot(self.turned(cp[n_], k_)[0] + sh[0] - bp[n_][0], self.turned(cp[n_], k_)[1] + sh[1] - bp[n_][1]) < 2e-3 for n_ in ks):
                self.k, self.sh = k_, sh
                break
        else:
            raise SystemExit(f'lattice: {A.ref}: no quarter turn brings the capture\'s frame to the board')
        sb = wf.box_of(fpcb, A.ref)
        self.G = wf.Group(fpcb, self.refs, ((sb[0] + sb[2]) / 2, (sb[1] + sb[3]) / 2))
        G = self.G
        self.cut = self.cut_of(G, fpcb, A.ref)
        rim = [self.frame(A.xy(q)) for q in ((0, 0), (0, A.nj - 1), (A.ni - 1, 0), (A.ni - 1, A.nj - 1))]
        self.SB = (min(q[0] for q in rim), min(q[1] for q in rim), max(q[0] for q in rim), max(q[1] for q in rim))
        self.scut = float((sb[1] + sb[3]) / 2 + wf.SRC_TIE)
        self.pitch, self.step = rules.get('lane_pitch') or gap_sizes(rules)[0], gap_sizes(rules)[0] / 5
        self.dirs = np.array([(math.cos(i_ * math.pi / 4), math.sin(i_ * math.pi / 4)) for i_ in range(8)])
        pads = np.array([(p.global_x, p.global_y) for r_ in self.refs for p in fpcb.footprints[r_].pads])
        self.hull, self.out = (pads @ self.dirs.T).max(axis=0), (float(pads[:, 1].min()), float(pads[:, 1].max()))
        self.src, self.dst, self.asked = {}, {}, Held(1 << 24, 1 << 13)
        self.box = {r_: wf.box_of(fpcb, r_) for r_ in self.refs}
        self.half = rules['track'] / 2

    @staticmethod
    def middle(G):
        """the middle of walk G's stretch turned from the source, a hair before it: an end that stands there is the first round the north for every reader"""
        from whole_frame import SRC_TIE
        return (G.f1 + ((G.f0 - G.f1) % G.L) / 2 - SRC_TIE) % G.L

    @classmethod
    def cut_of(cls, G, pcb, src):
        """WHERE THE ORDER ROUND THE PARTS IS CUT, the one place the lanes' frame has it (the plan's dest_cut, lattice_group): behind one array the middle of
        the face turned from the source `src`, a hair on -- the walk's own middle is another place where that array stands on the slant, and a lane that ended
        between the two was in order here and across the whole bus there --, behind several the walk's middle"""
        import whole_frame as wf
        if len(G.refs) > 1 or wf.group_of_one(pcb, G.refs, src):
            return cls.middle(G)
        db = wf.box_of(pcb, G.refs[0])
        return G.s((db[2], (db[1] + db[3]) / 2 + wf.SRC_TIE))

    def boxes(self, lanes):
        """{part: its pads' box grown to its lanes' ends, half a track more} of `lanes` (unheld's)"""
        at_ = {r_: [] for r_ in self.refs}
        for _s, (_d, _k, q, ref), _L in lanes.values():
            at_[ref].append(q)
        return {r_: (b[0] - self.half, b[1] - self.half, b[2] + self.half, b[3] + self.half)
                for r_, b in ((r_, self.wf.grown(self.box[r_], at_[r_], self.box.values())) for r_ in self.refs)}

    def shut_in(self, boxes, part, L):
        """the end `part` (part()'s) on layer `L` stands in another part's box of `boxes`, on a layer that part's own pads stand on: there its box is copper
        to the lanes' route (whole_frame.own_layers), on another it is open but for what stands there -- a resistor's pad on the back, straight
        beneath a connector on the front, is come to on the back"""
        x_, y_ = part[2]
        return any(r_ != part[3] and L in self.G.own[r_] and b[0] < x_ < b[2] and b[1] < y_ < b[3] for r_, b in boxes.items())

    @staticmethod
    def turned(q, k):
        for _ in range(k % 4):
            q = (-q[1], q[0])
        return q

    def frame(self, q):
        return self.turned((q[0] - self.sh[0], q[1] - self.sh[1]), 4 - self.k)

    def source(self, p):
        """(the lane's place in the bus's order at the source, how far along its way it leaves) for its exit p there"""
        got = self.src.get(p)
        if got is None:
            q = self.frame(self.A.xy(p))
            got = self.src[p] = (self.wf.perim_s(q, self.SB, self.scut), q[0])
        return got

    def part(self, B, p, L, via):
        """(the lane's place in the bus's order at the parts, 0 for the front or 1, 2 round a side, its end's point, the
        part) for its exit p at part B on layer L"""
        key_ = (B.ref, p, L, via)
        got = self.dst.get(key_)
        if got is None:
            q = self.frame(B.xy(p))
            o_ = self.G.options(q, self.turned(NRMV[B.face(p)], 4 - self.k), B.ref, L, via)
            # (not 'under' its own part, straight from the front to an end on the side turned from the source: what is under a part is its own lattice, a lane
            # that comes through there leaves it by the front -- and the lanes' route lays one that ends on the far side ROUND the part. Counted as in order
            # with every lane that ends at the front, two of an array's far side had to cross eleven)
            s_ = next((w_ for w_ in o_ if w_[0] == 'straight'), o_[0])[1]
            got = self.dst[key_] = (self.G.unroll(s_, self.cut), {'W': 0, 'N': 1, 'S': 2}[self.G.side(s_, self.cut)], q, B.ref)
        return got

    def starts(self, ends):
        """(the first arrival at the front, {1, 2: where the way round that side starts}) with the lanes' ends [(side, point)]"""
        pts = np.array([q for _s, q in ends])
        front = [q[0] for s_, q in ends if not s_]
        first = min(front) if front else float(-self.hull[4])
        hull, out_ = np.maximum(self.hull, (pts @ self.dirs.T).max(axis=0)), (min(self.out[0], float(pts[:, 1].min())), max(self.out[1], float(pts[:, 1].max())))
        return first, {k_: self.start(k_, first, hull, out_) for k_ in (1, 2)}

    def start(self, side, first, hull, out_):
        """where the way round `side` starts: a lane pitch out of the outermost there (`out_`), from the first arrival back
        until it stands two lane pitches off the hull (its reach each of eight ways, `hull`)"""
        o_ = out_[0] - self.pitch if side == 1 else out_[1] + self.pitch
        # (how far back each of the hull's lines lets it go: the first step at which one of them is passed)
        back = [(h_ + 2 * self.pitch - d_[0] * first - d_[1] * o_, -d_[0]) for h_, d_ in zip(hull.tolist(), self.dirs.tolist())]
        if any(room < 0 for room, _w in back):
            return first
        need = min(((room / w_) for room, w_ in back if w_ > 1e-9), default=0.0)
        return first - self.step * (math.floor(need / self.step) + 1)

    def others(self, lanes):
        """`lanes` (unheld's) as one more lane beside them is asked of (one): what does not change while its place is chosen, nor when it is chosen again beside the same lanes"""
        its = tuple(zip(*lanes.values()))
        return self.asked(its, lambda: self.beside(*its)) if its else None

    def beside(self, sources, places, layers):
        """others() of lanes from `sources` to `places` on `layers`"""
        pts = np.array([p_[2] for p_ in places])
        side = np.array([p_[1] for p_ in places])
        front = pts[side == 0][:, 0]
        lay = {L_: i_ for i_, L_ in enumerate(dict.fromkeys(layers))}
        src, dst = [s_[0] for s_ in sources], [p_[0] for p_ in places]
        # (`memo`: what one() has answered beside these lanes -- the places of a lane between the same two of them, on one
        # layer from one start, all ask the same)
        return {'memo': {}, 'src': sorted(src), 'dst': sorted(dst), 'o': gap_others(np.array(src), np.array(dst), side,
                                np.array([s_[1] for s_ in sources]), pts[:, 0], np.array([lay[L_] for L_ in layers]), len(lay) + 1,
                                np.zeros(len(src), dtype=bool), np.zeros(len(src), dtype=bool)),
                'lay': lay, 'first': float(front.min()) if len(front) else float(-self.hull[4]),
                'hull': np.maximum(self.hull, (pts @ self.dirs.T).max(axis=0)),
                'out': (min(self.out[0], float(pts[:, 1].min())), max(self.out[1], float(pts[:, 1].max())))}

    def one(self, ot, me):
        """the crossings lane `me` (unheld's entry), which goes round a side, has no room for beside the lanes `ot` (others)"""
        if ot is None:
            return 0
        (src, entry), (dst, side, q, _ref), L = me
        ss, ds = ot['src'], ot['dst']
        key_ = (bisect.bisect_left(ss, src), bisect.bisect_right(ss, src), bisect.bisect_left(ds, dst), bisect.bisect_right(ds, dst), side, entry, q, L)
        got = ot['memo'].get(key_)
        if got is None:
            got = ot['memo'][key_] = self._one(ot, src, entry, dst, side, q, L)
        return got

    def _one(self, ot, src, entry, dst, side, q, L):
        o = ot['o']
        if not (((src - o['src']) * (dst - o['dst']) < 0) & (o['side'] != side)).any():
            return 0
        x_, y_ = q
        hull = np.maximum(ot['hull'], self.dirs @ np.array(q))
        h = self.start(side, ot['first'], hull, (min(ot['out'][0], y_), max(ot['out'][1], y_)))
        return gap_one(o, src, dst, side, entry, h, ot['lay'].get(L, len(ot['lay'])), False, h, gap_sizes(self.rules))

    def unheld(self, lanes):
        """{lane: the crossings it has no room for} of the lanes that go round a side; `lanes` {lane: (source()'s, part()'s, its layer)}"""
        ns = list(lanes)
        if not any(lanes[n][1][1] for n in ns):
            return {}
        _first, st_ = self.starts([(lanes[n][1][1], lanes[n][1][2]) for n in ns])
        lay = sorted({lanes[n][2] for n in ns})
        side = np.array([lanes[n][1][1] for n in ns])
        got = gap_over(np.array([lanes[n][0][0] for n in ns]), np.array([lanes[n][1][0] for n in ns]), side,
                       np.array([lanes[n][0][1] for n in ns]),
                       np.array([st_[lanes[n][1][1]] if lanes[n][1][1] else lanes[n][1][2][0] for n in ns]),
                       np.array([lay.index(lanes[n][2]) for n in ns]), np.zeros(len(ns), dtype=bool), gap_sizes(self.rules))
        return {n: int(v_) for n, v_, s_ in zip(ns, got.tolist(), side.tolist()) if v_ and s_}


def places_kept(pcb, far, refs, via):
    """THE PLACES KEPT FOR THE OWN VIA OF PADS THE FIELD BEFORE WALLED IN (`far`: 'REF.PAD'), off the arrays `refs`: [Via] one in the middle of each such pad, of the pad's net, no wider than the
    pad where the fab ladder's last via fits it, `via` at most. A track that joins a net between two parts keeps off them as off a via that stands (pad_agents._Copper). Beneath an array the place is
    its lattice's to keep (prepare); off the arrays nothing kept it: a net's way ran straight beneath a row of another part's pads, a track of the front on either side of the row, seven pads of five
    nets had no place left for a via, and the round laid again for them was laid the same"""
    from kicad_parser import Via
    from list_nets import escalation_rungs
    if not far:
        return []
    least = min([via] + [r_['via_diameter'] for r_ in escalation_rungs(len(pcb.board_info.copper_layers or ()) or 4)])
    box = [(min(p.global_x for p in ps), min(p.global_y for p in ps), max(p.global_x for p in ps), max(p.global_y for p in ps)) for ps in (pcb.footprints[r_].pads for r_ in refs)]
    return [Via(p.global_x, p.global_y, min(via, max(least, min(p.size_x, p.size_y))), least / 2, ['F.Cu', 'B.Cu'], p.net_id)
            for ref, fp in pcb.footprints.items() if ref not in refs for p in fp.pads
            if f'{ref}.{p.pad_number}' in far and p.net_id and not p.drill and '*.Cu' not in p.layers and not any(a <= p.global_x <= c and b <= p.global_y <= d for a, b, c, d in box)]


def lane_names(caps):
    """{(bus, its net): what that lane is called in the group's one queue} for the buses captured `caps`: as its net -- and a line's second lane, from chip to chip
    (route_bus.line_buses), by its bus too"""
    had, out = set(), {}
    for bus, cap in caps.items():
        for l_ in cap['st']['src_pad']:
            if l_ in cap['st']['dst_pad']:
                out[bus, l_] = f'{bus}:{l_}' if l_ in had else l_
                had.add(l_)
    return out


def called(cap, name):
    """capture `cap` with its nets called as `name` {net: its lane's name in the queue} has them; itself where that is each one's own"""
    if all(k_ == v_ for k_, v_ in name.items()):
        return cap
    st, its = cap['st'], lambda d: {name.get(k_, k_): v_ for k_, v_ in d.items()}       # noqa: E731
    return dict(cap, st=dict(st, buses=[[name.get(n_, n_) for n_ in b_] for b_ in st.get('buses') or ()],
                             **{k_: its(st[k_]) for k_ in ('byname', 'launch', 'src_pad', 'dst_pad')}))


def solve_group(caps, Bp, rules, layers, ban=None, start=0, laid=None, far=(), prev=None, forks=None, brief=False):
    """SEVERAL BUSES OFF ONE SOURCE, each to its own parts, every one on a lattice: `caps` {bus: its capture}, the source's first, laid in the one search's one
    queue (one_sides.search_group). Each is read as solve_pair reads it, in its own frame; the source's lattice is theirs all, and so is that of a part where one of them ends
    and a bus from chip to chip begins. `laid`
    [state]: the arrays' as a search made elsewhere left them. `prev` [state]: as the round before left them, with less kept (`far`) or ruled out (`ban`): the
    search goes on from its ways. `forks` (lattice_group.Forks): every start searched by a copy of this process once the board is read, and in this one the best one's state put
    on the arrays. `brief` (with `prev`): one_sides.search_group's. Returns (the arrays, the source's first, the field's worth, {bus: its own worth})"""
    import copy
    import pairs as _pairs
    import one_sides
    src = next(iter(caps.values()))['st']['sref']
    pad = lambda p: next(q for q in Bp.footprints[p.component_ref].pads if q.pad_number == p.pad_number)        # noqa: E731
    ends_ = {(bus, l_): (pad(cap['st']['src_pad'][l_]), pad(cap['st']['dst_pad'][l_])) for bus, cap in caps.items() for l_ in cap['st']['src_pad'] if l_ in cap['st']['dst_pad']}
    names = lane_names(caps)
    caps = {bus: called(cap, {l_: v_ for (b_, l_), v_ in names.items() if b_ == bus}) for bus, cap in caps.items()}
    nets, refs = {p_.net_id for ps_ in ends_.values() for p_ in ps_}, sorted({ps_[1].component_ref for ps_ in ends_.values()})
    pcb = copy.copy(Bp)
    pcb.segments = [s_ for s_ in pcb.segments if s_.net_id not in nets]
    pcb.vias = [v_ for v_ in pcb.vias if v_.net_id not in nets]
    pcb.places = places_kept(pcb, far, {src, *refs}, rules['via_size'])
    mids = [tuple((min(g_) + max(g_)) / 2 for g_ in zip(*[(p_.global_x, p_.global_y) for p_ in Bp.footprints[r_].pads])) for r_ in refs]
    # (the parts where a bus with pairs ends or begins: the gaps of each hold a pair)
    two = {p_.component_ref for cap in caps.values() for a_, b_ in _pairs.members(list(cap['st']['launch']))[1].values()
           if a_ in cap['st']['dst_pad'] and b_ in cap['st']['dst_pad'] for p_ in [*cap['st']['src_pad'].values(), *cap['st']['dst_pad'].values()]}
    group = types.SimpleNamespace(
        read={}, src=src, pcb=pcb, nets=nets, refs={src, *refs}, mid=tuple(sum(v_) / len(mids) for v_ in zip(*mids)), walled={},
        pads={(p_.component_ref, p_.pad_number) for ps_ in ends_.values() for p_ in ps_}, two=two)
    xs = [solve_pair(cap, Bp, rules, layers, ban=ban, start=start, far=far, group=group) for cap in caps.values()]
    Rs = one_sides.as_one(xs).Rs
    if laid is None:
        one_sides.search_group(xs, prev[0][8] if prev is not None and len(prev[0]) > 8 else None, forks, brief)
        laid = forks.best if forks is not None and forks.mine is None else None
        if brief and not Rs[0].settled:
            return Rs, None, {}
    if laid is not None:
        for R, st_ in zip(Rs, laid):
            restore(R, st_)
        one_sides.without_way(xs)
    w_, own_ = one_sides.worth_of(xs)
    return Rs, w_, dict(zip(caps, own_))


def solve_pair(cap, Bp, rules, layers, ban=None, start=0, laid=None, far=(), prev=None, group=None, forks=None, brief=False):
    """ONE BUS FROM ITS SOURCE TO ITS PARTS: the bus of capture `cap` on the board `Bp` (parsed), every part of it a lattice (an array's, a row part's),
    its lanes laid by the one search (one_sides.search_pair). The state is left in the arrays, which are returned (the source's, then the parts'):
    each lane's route under its name there.
    `ban` {(x, y): net}: the points no via of another net may stand on (a walled pad's lesson); a way kept for a pour among them (lattice_array.leave_ways). `start`: the order the lanes are taken in -- 0 by name,
    1 by their balls' place across the trunk at the source, 2 the same the other way, 3 by their place at the destination, 4 by the capture's rivers.
    `laid` (the arrays' states: state()): a search of this start made elsewhere on the same captures and board -- the arrays are prepared as the search
    prepares them and that state put on them, nothing searched. `prev` (the same): the state a round before laid with less kept (`far`) or ruled out
    (`ban`): the search goes on from its ways. Returns (the arrays, the state's worth: one_sides.worth). `group` (solve_group): the bus one of several
    laid together -- the board without any one's copper, an array where several of them begin or end read once for all, and nothing searched: returned as the one search reads it.
    `forks`, `brief`: solve_group's"""
    st = dict(cap['st'])

    def same(pad):
        return next(q for q in Bp.footprints[pad.component_ref].pads if q.pad_number == pad.pad_number)
    st['src_pad'] = {l_: same(p_) for l_, p_ in cap['st']['src_pad'].items()}
    st['dst_pad'] = {l_: same(p_) for l_, p_ in cap['st']['dst_pad'].items()}
    st['byname'] = dict(cap['st']['byname'])
    for l_, p_ in st['src_pad'].items():
        st['byname'][l_] = (p_.net_id, Bp.nets[p_.net_id])
    st['pcb'] = Bp
    pcb = Bp
    drefs = sorted({p.component_ref for p in st['dst_pad'].values()})

    def centre(ref):
        ps = pcb.footprints[ref].pads
        return ((min(p.global_x for p in ps) + max(p.global_x for p in ps)) / 2,
                (min(p.global_y for p in ps) + max(p.global_y for p in ps)) / 2)
    # (the capture's board carries the bus's own earlier copper inside the arrays: off, the balls as they come)
    import copy
    own = {st['byname'][l_][0] for l_ in st['src_pad'] if l_ in st['dst_pad']} if group is None else group.nets
    if group is None:
        pcb = copy.copy(pcb)
        pcb.segments = [s_ for s_ in pcb.segments if s_.net_id not in own]
        pcb.vias = [v_ for v_ in pcb.vias if v_.net_id not in own]
        pcb.places = places_kept(pcb, far, {st['sref'], *drefs}, rules['via_size'])
    else:
        pcb = group.pcb
    import pairs as _pairs
    # (a bus with diff pairs: its arrays' gaps hold a pair coupled where they can -- Array's gaps)
    two = any(pn_ in st['dst_pad'] and nn_ in st['dst_pad'] for pn_, nn_ in _pairs.members(list(st['launch']))[1].values())
    mid_ = tuple(sum(v_) / len(drefs) for v_ in zip(*[centre(r_) for r_ in drefs]))
    read = {} if group is None else group.read          # (the arrays another bus of the group has read)
    A = read.get(st['sref']) or RE.Array(pcb, st['sref'], layers, rules, group.mid if group is not None and st['sref'] == group.src else mid_,
                                         pairs=two if group is None else st['sref'] in group.two)
    # (a row part its own lattice; of several parts, each keeps to its half of the room between them)
    Bs = [read.get(r_) or RE.lattice_of(pcb, r_, layers, rules, centre(st['sref']), pairs=two if group is None else r_ in group.two, partners=drefs if len(drefs) > 1 else None,
                                        bus={p_.net_id for p_ in st['dst_pad'].values()}, searched=True,
                                        together={st['sref'], *drefs} if group is None else group.refs) for r_ in drefs]
    # (the sites a walled pad's lesson names: a via there of that pad's own net alone)
    ban_pts = dict(ban or {})
    fresh = tuple(R for R in (A, *Bs) if R.ref not in read)
    read.update((R.ref, R) for R in fresh)
    RE.leave_sites(fresh, ban_pts)
    legs = [l_ for l_ in st['src_pad'] if l_ in st['dst_pad']]
    # (WHICH ARRAY A LANE'S END STANDS AT: its end 0 the source, its end 1 its own destination's)
    dst_of = {l_: Bs[drefs.index(st['dst_pad'][l_].component_ref)] for l_ in legs}

    def arr(l_, k):
        return dst_of[l_] if k else A
    zones = getattr(pcb, 'zones', []) or []
    plane_nets = route_layers.poured_nets(pcb)
    # (the planes step's pours, read as the chain reads them: an INNER layer with a pour is a plane, kept off; a
    # pour on an outer layer is a fill round the routing there, and the layer is the lanes' as any other)
    cu_ = list(pcb.board_info.copper_layers)
    # (each array its own pads' layer: the two parts may stand on the board's two sides)
    Rs = (A, *Bs)
    for R in fresh:
        R.inner = [l_ for l_ in layers if l_ != R.pad_layer and l_ not in {z.layer for z in zones if z.layer not in (cu_[0], cu_[-1])}]
        if not R.inner:
            R.inner = [l_ for l_ in layers if l_ != R.pad_layer]       # (two layers: the poured one is the only other)
        elif PLANE:
            pour_ = [l_ for l_ in layers if l_ != R.pad_layer and l_ not in R.inner]
            R.inner = R.inner + pour_
            R.dear = {l_: PLANE for l_ in pour_}
    tops = list(dict.fromkeys(R.pad_layer for R in Rs))     # (the layers a lane may leave a pad on with no via)
    pads = {l_: (st['src_pad'][l_], st['dst_pad'][l_]) for l_ in legs}
    nid = {l_: st['byname'][l_][0] for l_ in legs}
    bus_pads = {(pads[l_][k].component_ref, pads[l_][k].pad_number) for l_ in legs for k in (0, 1)} if group is None else group.pads
    refs_ = {R.ref for R in Rs} if group is None else group.refs
    for R in fresh:
        R.far_keep = frozenset(far)       # (the pads beneath them the field walled in: prepare)
    for R in fresh:
        prepare(R, pcb, layers, rules, bus_pads, plane_nets, 1.0 if R is A else -1.0)
    RE.leave_ways(fresh, ban_pts)
    if len(Bs) > 1:
        # (ONE ORDER FOR THE LANES OF SEVERAL PARTS: each end's place round the box they stand in together, at the point of
        # it nearest the end)
        boxes_ = [box_of(B) for B in Bs]
        bx_ = (min(b_[0] for b_ in boxes_), min(b_[1] for b_ in boxes_), max(b_[2] for b_ in boxes_), max(b_[3] for b_ in boxes_))
        for B in Bs:
            B.t = arc_places(bx_, A.c, {p: B.xy(p) for p in B.t}, -1.0)
    WY = {L_: Ways(cap['env'], pcb, layers, L_, rules, refs_) for L_ in tops} if WAY else None

    # (the length every lane of the bus has for a change of layer: the gap between the two arrays' boxes, whatever
    # faces it leaves and arrives by -- a lane off a side face runs along that face to the gap and has the gap, no
    # more. Not its two exits' distance along the line between the arrays' centres: where they stand askew that reads a
    # lane across a narrow gap, its ends apart along the faces, as long enough)
    aparts = {B.ref: box_gap(box_of(A), box_of(B)) for B in Bs}

    # (the ends that want a via: a pad of the net on another part, not on the pads' layer and not drilled, beside
    # the ball)
    pull = set()
    if PULL:
        for l_ in legs:
            for k in (0, 1):
                R_ = arr(l_, k)
                (bx0, by0), (bx1, by1) = R_.xy((2 * R_.m, 2 * R_.m)), R_.xy((R_.ni - 1 - 2 * R_.m, R_.nj - 1 - 2 * R_.m))
                if any(q.net_id == nid[l_] and not q.drill and R_.pad_layer not in q.layers and '*.Cu' not in q.layers
                       and bx0 - R_.ptx <= q.global_x <= bx1 + R_.ptx and by0 - R_.pty <= q.global_y <= by1 + R_.pty
                       for ref_, fp_ in pcb.footprints.items() if ref_ not in refs_ for q in fp_.pads):
                    pull.add((l_, k))
    RM = Rooms(pcb, rules, refs_) if CROWD else None
    if RM is not None and WY is not None:
        for L_, wy_ in WY.items():
            RM.keepouts(L_, wy_.boxes)

    FR = Fronts(cap['env'], pcb, own) if FRONT else None
    fskip = [FR.skip(st, k) for k in (0, 1)] if FR else None
    def front(l_, k, L, p):
        R = arr(l_, k)
        if l_ in mate and R.kind == 'row' and L == R.pad_layer:
            return FR.pair_level(R, fskip[k], nid[l_], nid[mate[l_]], p)
        return FR.level(R, fskip[k], nid[l_], L, p)

    # (which way each array looks at the other end -- the source of a group at this bus's own parts, not at the middle of all; one read for another bus at this one's source)
    def look(R, q):
        n_ = math.hypot(q[0] - R.c[0], q[1] - R.c[1]) or 1.0
        return (q[0] - R.c[0]) / n_, (q[1] - R.c[1]) / n_
    looks = [look(A, mid_), *(B.d if B in fresh else look(B, centre(st['sref'])) for B in Bs)]
    far_face = [min((('E', (1, 0)), ('W', (-1, 0)), ('N', (0, -1)), ('S', (0, 1))),
                    key=lambda fn: fn[1][0] * d_[0] + fn[1][1] * d_[1])[0] for d_ in looks]
    _nm, prs = _pairs.members(list(st['launch']))
    mate = {}
    for pn, nn in prs.values():
        if pn in pads and nn in pads:
            mate[pn], mate[nn] = nn, pn
    nat = {l_: (A.off(pads[l_][0], looks[0]), -dst_of[l_].off(pads[l_][1], looks[1 + Bs.index(dst_of[l_])])) for l_ in legs}
    if len(Bs) > 1:
        # (...of several parts: a lane's own place at its end, the box's nearest its pad -- the arc's, as its ends are read)
        t_ = arc_places(bx_, A.c, {l_: (pads[l_][1].global_x, pads[l_][1].global_y) for l_ in legs}, -1.0)
        nat = {l_: (v_[0], t_[l_]) for l_, v_ in nat.items()}
    nlay = 1 + len(A.inner)

    def outside(R, t, but=None, plus=None):
        """the layers of the bus's lanes that pass OUTSIDE a way out at place t round the array: those leaving
        it farther round on the same side, on their way to the other array"""
        ls = {r_['exit'][0] for l2, r_ in R.routes.items() if l2[0] != '#' and l2 != but
              and R.t[r_['exit'][1]] * t > 0 and abs(R.t[r_['exit'][1]]) > abs(t)}
        if plus is not None:
            ls.add(plus)
        return ls

    def fence(R, key=None):
        near_ = R.local.get(key) if key else None
        if not FENCE:
            return lambda L, p: 0.0
        if near_:
            # (a net that only goes to a part beside the array: out toward that part)
            return lambda L, p: 0.3 * min(math.hypot(R.xy(p)[0] - g[0], R.xy(p)[1] - g[1]) for g in near_)
        return lambda L, p: 100.0 if len(outside(R, R.t[p])) >= nlay else 0.2 * len(outside(R, R.t[p]))

    def escape(R, key):
        """another net's own lane: the cheapest way out from any of its balls, on any layer -- and not behind the
        bus's lanes on every layer (it would leave its array only to be fenced in)"""
        net, pds = R.others[key]
        best = None
        for pad in pds:
            r = route(R, key, pad, net, layers, R.pad_layer, R.inner, lambda L, p: 0.0, set())
            if r is not None and (best is None or r['cost'] < best['cost']):
                best = r
        forbid = set()
        for _ in range(4):
            best = None
            for pad in pds:
                r = route(R, key, pad, net, layers, R.pad_layer, R.inner, fence(R, key), forbid)
                if r is not None and (best is None or r['cost'] < best['cost']):
                    best = r
            if best is None or best['cost'] >= 100.0:
                return False
            hold = held_by(R, best)
            put(R, key, best)
            ok_, cut = settle(R, hold)
            if ok_:
                return True
            rip(R, key)
            hold = hold | {q_ for b_ in cut for q_ in around(R, b_)}
            forbid |= {p for _L, p in best['pts'][1:]} & (hold | {q_ for h_ in hold for q_ in beside_site(R, h_)})
            if best['via'] is not None:
                forbid.add(best['via'])
        return False

    # (THE WAY FROM THE SOURCE TO THE PARTS, as the lanes' route lays its trunk: straight out of the source's face turned to
    # them; and how near its outer row each lane's end is drawn where the gap is short, short_gap_ends)
    far_ = [box_of(B) for B in Bs]
    d_ = [sum(f_[i_] + f_[i_ + 2] for f_ in far_) / len(Bs) - box_of(A)[i_] - box_of(A)[i_ + 2] for i_ in (0, 1)]
    trunk = NRMV[max(Gap.ROUND, key=lambda f_: Gap.NORMAL[f_][0] * d_[0] + Gap.NORMAL[f_][1] * d_[1])]
    along = lambda q: q[0] * trunk[0] + q[1] * trunk[1]      # noqa: E731
    nears = {B.ref: short_gap_ends(A, B, rules) for B in Bs}
    # (...and what stands in its way and what keeps a via off, as the lanes' solve will read them, change_places)
    GP = change_places.Gap(pcb, rules, box_of(A), trunk, {R.ref for R in Rs})
    RW = RoundWays(cap, Bp, A, Bs, rules)

    # (THE START: the order the lanes are taken in -- by name (0), whatever order the capture gives them in; by their
    # balls' place across the trunk at the source (1), the other way (2), at the destination (3); by the capture's
    # rivers (4); a pair at its first leg's)
    river = rivers(st)

    def start_key(l_, start=start):
        g_ = min(l_, mate.get(l_, l_))
        if start == 4:
            return (river.get(l_, len(river)), l_)
        if not start:
            return (g_, l_)
        u_ = nat[g_][0] if start in (1, 2) else nat[g_][1]
        return (-u_ if start == 2 else u_, g_, l_)
    legs = sorted(legs, key=start_key)

    walled0 = {R.ref: [k_ for k_ in R.others if not escape(R, k_)] if R in fresh else group.walled[R.ref] for R in Rs}
    if group is not None:
        group.walled.update(walled0)
    for R in fresh:
        if walled0[R.ref]:
            print(f'  {R.ref}: other nets with NO way out on the bare array ({len(walled0[R.ref])} of {len(R.others)}): '
                  + ', '.join(f'{pcb.nets[R.others[k_][0]].name} ({"/".join(p_.pad_number for p_ in R.others[k_][1])})'
                              for k_ in walled0[R.ref][:12]), flush=True)
    if laid is not None:
        for R, st_ in zip(Rs, laid):
            restore(R, st_)
    import awx_settings
    import one_sides
    import rules as _rules
    import types as _types
    with awx_settings.given(cap['env']):
        own_ = _rules.supplied() or _rules.active()        # (the bus's: its pairs as far apart as their net class says)
    x_ = _types.SimpleNamespace(
        pair_pitch=own_.track + own_.pair_gap,
        A=A, Bs=Bs, Rs=Rs, legs=legs, pads=pads, nid=nid, mate=mate, layers=layers, rules=rules, pcb=pcb, st=st, start=start, nat=nat, start_key=start_key,
        front=front if FR else None, front_at=(lambda R, L, p: FR.level(R, fskip[1], -1, L, p)) if FR else None, WY=WY, RW=RW, RM=RM, pull=pull, far_face=far_face, aparts=aparts, dst_of=dst_of, walled0=walled0,
        along=along, GP=GP, trunk=trunk, nears=nears)
    if group is not None:
        return x_
    if laid is None:
        one_sides.search_pair(x_, prev[0][8] if prev is not None and len(prev[0]) > 8 else None, forks, brief)
        if brief and not Rs[0].settled:
            return Rs, None
        for R, st_ in zip(Rs, forks.best) if forks is not None and forks.mine is None else ():
            restore(R, st_)
    one_sides.without_way([x_])
    return Rs, one_sides.worth(x_)
