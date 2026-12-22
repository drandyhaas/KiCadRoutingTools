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
import heapq
import itertools
import json
import math
import os
import sys
import time
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import lattice_array as RE  # noqa: E402
import numpy as np  # noqa: E402
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', 'rust_router')))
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
PLANE = 0.3       # JUDGEMENT: a step on an inner layer inside a pour's outline there, this much more (pour_masks)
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
# (TWO BUSES' LANES THAT MEET ROUND THE ARRAY THEY SHARE, as the group's own model counts them, group_ends.between_rows:
# a lane runs round the array from its exit to where it is headed, and meets a lane of another bus where the two
# stretches overlap -- whatever layers the two leave on. Each bus's lanes' route chooses its own lanes' layers and knows
# nothing of the other bus's, so every meeting is one more place for the solve between the buses to bring onto two
# layers: that model's price of one clear of any via, whole_ends.X_TRUNK. And its one rule there, as prices: two
# that meet ON ONE LAYER with their exits near each other round the array (group_ends.NEAR_EXITS) meet before any via
# fits -- a change of layer with no room for it, TIGHT more; and where NEITHER HAS A VIA, on the one layer neither
# can leave: an end that cannot be laid, priced as a front blocked with no room for a via, FRONT2)
MEET = 0.2
# -- what an end costs the rest of the chain
RIGID = 2.0                         # JUDGEMENT: an end the lanes' route must repair costs the via it adds there and
#                                     as much again -- that end has no layer of its own to give
# (THE FRONT OF AN EXIT -- its straight run out of the array on its layer, read as the standard ends model reads it,
# whole_ends._front: blocked with room for a via before the block, FRONT; with none, FRONT2)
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
# (A PAIR'S HANDS: its P leg on one side of its travel leaving, the other arriving, is a crossover -- a dive and back.
# A SHORT lane's pair (is_short: no room between its parts for a change of layer) has no room for that dive either:
# its crossover is what must not be, FRONT2, as a blocked front with no room for a via. Priced at HANDS, a short pair
# between two arrays three millimetres apart kept its legs in opposite order at its two ends whatever else the
# search offered, and the lanes' route refused that pair alone, the whole bus with it)
HANDS = 2.0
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
BACK = 0           # (off: the step's own price keeps a lane from crawling to an exit behind its ball)
# -- the structure
PADVIA = True           # a via in a pad where the fab ladder has one that fits
VIA_BESIDE = True    # a via beside a track by the rule a track beside a via has
EDGEVIA = True         # an outer-row ball's via straight off the edge, as the standard field drops it
FARPAD = True          # a pad beneath an array that the field walled in keeps a via site of its own net (prepare)
OTHERS_VIA = True    # every other signal ball a via of its own, as a supply ball's
CUT_OUT = True       # ...and one the bare array gives no via place a lane of its own out of the array, drawn
DROP = True          # ...a poured net's such ball given its drop instead: a way to a via on its pour, where one is in reach (drop)
SUPPLY_DRAWN = True     # the supply balls' (and the other balls') copper drawn with the lanes'
SURF = True               # the lanes on the pads' layer at both ends chosen exactly first
TIES, FENCE = 0, 0
MOVE_ROOM = 8       # (serve's `again`) the most balls' vias moved in turn to give one ball's via another site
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


def behind(R, p, ball_xy, to_xy):
    """how far (mm) the exit p of array R stands behind its ball, along the way from the ball to `to_xy`"""
    dx, dy = to_xy[0] - ball_xy[0], to_xy[1] - ball_xy[1]
    n_ = math.hypot(dx, dy) or 1.0
    q = R.xy(p)
    return -((q[0] - ball_xy[0]) * dx + (q[1] - ball_xy[1]) * dy) / n_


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


# THE GAP'S ROOM. Two lanes of a bus that leave one array in one order and arrive round the other in the other cross on
# the way -- whatever their layers. Two that arrive on one side of the destination cross on its ring, which has its
# length for them. Any other two cross in the gap between the arrays, and there a lane has only its own stretch of the
# gap for all its crossings, as the lanes' route lays them (whole_solve, read here as it reads them): each crossing
# inside the stretch the two lanes share; the lanes it must cross on one side of it met in turn, the nearer first, each
# a step of the solve after the one before; its crossings by the lanes of one layer a slot apart -- a lane pitch where
# it holds its place and they pass it side by side, a sweep's step where it runs across them. And two lanes on ONE
# layer are on two where they cross, so one of them changes layer before it: where neither has room for a change (a
# lane too short for one, short_len) that crossing has no place at all. A lane with more crossings than its gap holds
# so is what must not be: no plan of the route lays it.
def ring_face(R, s):
    """the face of array R ('N', 'E', 'S', 'W') the place s round its edge stands on, s measured from its first
    corner along its north face and on round (lattice_group.ring's s_of, read back)"""
    (x0, y0), (x1, y1) = R.xy((0, 0)), R.xy((R.ni - 1, R.nj - 1))
    W, H = x1 - x0, y1 - y0
    s = s % (2 * (W + H))
    return 'N' if s < W else 'E' if s < W + H else 'S' if s < 2 * W + H else 'W'


def ring_xy(R, s):
    """the point of array R's edge at the place s round it (lattice_group.ring's s_of, read back)"""
    (x0, y0), (x1, y1) = R.xy((0, 0)), R.xy((R.ni - 1, R.nj - 1))
    W, H = x1 - x0, y1 - y0
    s = s % (2 * (W + H))
    if s < W:
        return (x0 + s, y0)
    if s < W + H:
        return (x1, y0 + s - W)
    if s < 2 * W + H:
        return (x1 - (s - W - H), y1)
    return (x0, y1 - (s - 2 * W - H))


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


def gap_roomy(G, sbox, dbox, n, fixed, sizes):
    """whether the gap G of a bus of n lanes holds whatever its lanes ask of it, wherever they leave the source's ring
    (the box `sbox`) and arrive at the destination's (`dbox`): the shortest stretch two of its lanes can share --
    from the farthest a lane can enter the gap to the nearest one can leave it -- has room for the n - 1 lanes one
    lane can cross, each a lane pitch after the one before (the most _unplaced asks between two), and none of them is
    held to its layer (`fixed`). Such a gap is not counted: gap_over is 0 of every lane in every state"""
    stay, _move, marg, g = sizes
    ws = max(1, int(math.ceil(stay / g - 1e-9)))
    us = [G.u((x, y)) for x in (sbox[0], sbox[2]) for y in (sbox[1], sbox[3])]
    ud = [G.u((x, y)) for x in (dbox[0], dbox[2]) for y in (dbox[1], dbox[3])]
    room = min(min(ud), G.hbox) - max(us) - 2 * marg
    return not fixed and math.floor(room / g) - 1 >= max(n - 2, 0) * ws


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
    arrays' order -- and each one's crossers among them, by layer"""
    gap = ((src[:, None] - src[None, :]) * (dst[:, None] - dst[None, :]) < 0) \
        & ((side[:, None] != side[None, :]) | (side[:, None] == 0))
    cnt = np.stack([(gap & (lix[None, :] == l_)).sum(axis=1) for l_ in range(nlay)], axis=1) if len(src) else \
        np.zeros((0, nlay), dtype=int)
    return dict(src=src, dst=dst, side=side, entry=entry, end=end, lix=lix, cnt=cnt, fixed=fixed, later=later)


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
    mine_ = np.bincount(o['lix'][gap], minlength=o['cnt'].shape[1])[lj]
    theirs = o['cnt'][js, lk] + 1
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


def near_trim(R, r, face, steps):
    """route r (route's: its points [(layer, point)], the ball first) with its last `steps` lattice steps taken off
    where its own copper allows: each a step straight back along the face's normal on one layer -- never past its via
    (an end whose via stands in the ring stands on it), never onto its ball. (its points, the steps taken off)"""
    pts = list(r['pts'])
    nrm = NRMV[face]
    got = 0
    while got < steps and len(pts) >= 3:
        (L1, p1), (L0, p0) = pts[-1], pts[-2]
        if L0 != L1 or (p1[0] - p0[0], p1[1] - p0[1]) != nrm:
            break
        pts.pop()
        got += 1
    return pts, got


def box_of(R):
    """array R's box on the board, (x0, y0, x1, y1): the ring its lanes leave it by"""
    (x0, y0), (x1, y1) = R.xy((0, 0)), R.xy((R.ni - 1, R.nj - 1))
    return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


def box_gap(a, b):
    """how far two boxes (x0, y0, x1, y1) stand apart (mm): the gap between them across or along, the larger; 0 where
    they overlap. A lane's length as the lanes' route measures its window -- outside both its parts, along the way
    between them, not along the lane"""
    return max(b[0] - a[2], a[0] - b[2], b[1] - a[3], a[1] - b[3], 0.0)
def told_front(FR, R, skip, net, via, single, L, p, layers):
    """WHAT THE BUS'S OWN SOLVE IS TOLD OF ONE END'S FRONT, as the standard group model tells it (group_ends.bus_plan's
    `end_layers` and `front`): (the layers the end may leave on, or None; a blocked front's span, or None) for the
    end of a lane of net `net` that leaves array R at the edge point p on layer L -- `via`: it has a via (its layer
    is the solve's to choose), `single`: it is no pair's leg; `layers` the routing layers, FR the lattice's reading
    of the fronts (Fronts; None: no reading, nothing told).
    The lattice reads what stands in front of every exit, a layer, prices it and lays its ends by it; the solve
    reads only the copper beside a run INSIDE its array. Untold, it took ends onto layers with a capacitor's pads
    half a millimetre in front of them, and ran lanes on their teeth's layer across the pads of the parts round an
    array: findings of every round of its loop.
    An end with a via: the layers its exit's front is CLEAR on (level 0) -- the solve keeps it to them; none clear:
    no reading, the end's laid layer its own. A single lane's end with NO via whose straight run out meets copper a
    via's room before it (level 1, the change of layer the lattice priced there, FRONT): where the via stands and how
    far the copper reaches (Fronts.span) -- the solve's LAYER cut. A pair's leg with no via, a clear front, a front
    blocked with no room for a via: nothing"""
    if FR is None:
        return None, None
    if via:
        return [l_ for l_ in layers if FR.level(R, skip, net, l_, p) == 0] or None, None
    if single and FR.level(R, skip, net, L, p) == 1:
        sp = FR.span(R, skip, net, L, p)
        return None, (None if sp is None else [float(v_) for v_ in sp])
    return None, None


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
    2 blocked -- the standard ends model's own reading (whole_ends._front), asked once a (layer, point) with no net
    its own, and again for a net only where that is blocked (a net's own pads are no block to it)"""

    def __init__(self, env, pcb, kids):
        import awx_settings
        self.given = lambda: awx_settings.given(env)
        with self.given():
            import rules as _rules
            _rules.install_defaults()
            import whole_ends
            r_ = _rules.active()
            self.front_reach = 4 * r_.via_need + r_.lane_min if FRONT_REACH == 'board' else float(FRONT_REACH)
        self.we, self.pcb, self.kids = whole_ends, pcb, frozenset(kids)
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
        """the parts a lane of the bus `st` runs to from its end k: their pads no block to it (whole_ends.own_parts)"""
        with self.given():
            return self.we.own_parts(st, k)

    def ask(self, R, skip, net, L, p):
        import types
        t_ = time.time()
        m = types.SimpleNamespace(direction=FACE_DIR[R.face(p)], exit_pt=R.xy(p), layer=L, kind='surface')
        with self.given():
            # (read at the lattice's own reach -- the step around it reads its own, whole_ends.FRONT_REACH as it set it)
            was_ = self.we.FRONT_REACH
            self.we.FRONT_REACH = self.front_reach
            try:
                lev = self.we._front(self.pcb, net, m, self.kids, skip)[0]
            finally:
                self.we.FRONT_REACH = was_
        self.n += 1
        self.t += time.time() - t_
        return lev

    def span(self, R, skip, net, L, p):
        """(via_near, via_far, near, far), mm from the exit: where a via stands before what blocks the straight run
        out of p on L and how far that copper reaches -- the standard ends model's own reading (whole_ends.front_span);
        None where the run is clear, or no via answers the block"""
        import types
        m = types.SimpleNamespace(direction=FACE_DIR[R.face(p)], exit_pt=R.xy(p), layer=L, kind='surface')
        with self.given():
            was_ = self.we.FRONT_REACH
            self.we.FRONT_REACH = self.front_reach
            try:
                return self.we.front_span(self.pcb, net, m, self.kids, skip)
            finally:
                self.we.FRONT_REACH = was_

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
    """ball b's own via site of THE PATTERN (lattice_array.Array.pat_site)"""
    return R.pat_site(b)


def pour_masks(R, pcb):
    """THE POUR PRICE WHERE THE POURS ARE: each layer R.dear prices (an inner layer that carries a pour) prices a step
    only where the step stands inside the outline of a pour on that layer -- a lane run there cuts the pour, one
    beside it cuts nothing. The lattice's points inside the outlines (shapely, the outline as drawn: the fill is poured
    round the lanes either way) are handed to the array's search as that layer's mask (LatticeState.set_dear_mask), and
    kept as R.pour_geom for the ends priced off the search (dear_at). A layer one net's sheet covers, or whose pours
    cover the array, prices every point as it did; a small local pour beside the array prices none of it. Every pour
    on the layer counts: the lanes are signals, poured by no one"""
    dear = getattr(R, 'dear', None) or {}
    R.pour_geom = {}
    if not dear or getattr(R, 'lat', None) is None:
        return
    import shapely
    from shapely.geometry import Polygon
    from kicad_parser import pour_zones
    by = {}
    for z in pour_zones(getattr(pcb, 'zones', None) or ()):
        if z.layer in dear and len(z.polygon or ()) >= 3:
            by.setdefault(z.layer, []).append(Polygon(z.polygon).buffer(0))
    pts = [R.xy((i, j)) for i in range(R.ni) for j in range(R.nj)]
    xs = np.array([p_[0] for p_ in pts], dtype=float)
    ys = np.array([p_[1] for p_ in pts], dtype=float)
    for L, d_ in dear.items():
        if d_ <= 0:
            continue
        g = shapely.union_all(by.get(L, [])) if by.get(L) else None
        if g is None or g.is_empty:
            mask = np.zeros(len(pts), dtype=np.uint8)
        else:
            shapely.prepare(g)
            mask = shapely.intersects_xy(g, xs, ys).astype(np.uint8)
        R.lat.set_dear_mask(L, mask)
        R.pour_geom[L] = g


def dear_at(R, L, xy):
    """the pour price of layer L at the place xy: R.dear's where a pour's outline on L stands there (pour_masks), else
    none; R.dear's alone where the array has no masks"""
    d_ = (getattr(R, 'dear', None) or {}).get(L, 0.0)
    if not d_:
        return 0.0
    geom = getattr(R, 'pour_geom', None)
    if geom is None or L not in geom:
        return d_
    g = geom[L]
    import shapely
    return d_ if g is not None and bool(shapely.intersects_xy(g, float(xy[0]), float(xy[1]))) else 0.0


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
        key = (s_, net)
        if key not in fill_:
            q_ = R.xy(s_)
            fill_[key] = bool(gate_) and gate_.via_hit(q_[0], q_[1], via, net, clr) is not None
        return fill_[key]
    R.occ = {L: {} for L in layers}
    R.vias = {}
    R.routes = {}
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
        # (...and THE STEP BETWEEN two points that both clear it is closed where the step does not: a track off the
        # lattice's lines -- a ball joined to its pad beneath the array by a straight track, a kept lane's diagonal --
        # passes between two points half a pitch apart, a track's bar off each, and a lane stepping from one to the
        # other is laid across it. Array.cut, as for a pad off the lattice. One board's field had a ball's way out
        # laid across another net's join beneath the array: the lane failed its grade, was put back as it came and
        # shipped open from the bus step, and three rungs of the fab ladder were tried for it)
        if s.layer in R.cut:
            thr_ = s.width / 2 + trk / 2 + clr - 1e-6
            i0, i1 = R.span(0, min(a[0], b[0]) - thr_, max(a[0], b[0]) + thr_, R.m)
            j0, j1 = R.span(1, min(a[1], b[1]) - thr_, max(a[1], b[1]) + thr_, R.m)
            for i in range(i0, i1 + 1):
                for j in range(j0, j1 + 1):
                    for di, dj in ((1, 0), (0, 1), (R.m, R.m), (R.m, -R.m)):
                        p_, q_ = (i, j), (i + di, j + dj)
                        if not (0 <= q_[0] < R.ni and 0 <= q_[1] < R.nj) or (p_, q_) in R.cut[s.layer]:
                            continue
                        # (a step out of the track's own copper -- its net going on from its end -- is not measured
                        # against it, as a ball's first step is not against its own pad)
                        if min(seg_dist(R.xy(p_), a, b), seg_dist(R.xy(q_), a, b)) <= s.width / 2 + 1e-9:
                            continue
                        if seg_gap(R.xy(p_), R.xy(q_), a, b) < thr_:
                            R.cut[s.layer].add((p_, q_))
                            R.cut[s.layer].add((q_, p_))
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
    # (A BALL-LAYER POUR JOIN the step laid -- pour_join: a zone of a poured net on the pads' layer, from a ball no
    # track of its net may leave to a ball of its net the array serves -- is the board's copper here as a track is: no
    # lane's point on the pads' layer within its reach, no via of another net within a via's, no step past it; its
    # balls are joined below)
    R.joins = [z for z in (pcb.zones or ()) if z.layer == R.pad_layer and is_join_zone(z)]
    for z in R.joins:
        _shut_join(R, z, rules)
    # (...and ITS BALLS ARE ONES THE BOARD ALREADY JOINS where the join reaches copper of its net the board carries --
    # a ball of it so joined (R.served), or a via or a track of its net it touches: a ball's drop to a via on its pour,
    # its stretch between the balls poured (drop) -- as a ball its own track reaches is (R.served): such a ball asks
    # the array for nothing)
    R.served = frozenset(R.served) | joined_by_joins(R, pcb)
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
    # ---- the other nets' sites
    R.resv = Resv()
    R.others = {}
    R.local = {}
    valid = lambda s, net: (s in R.site_ok or R.site_nets.get(s) == net) and not in_fill(s, net)
    # (A POURED NET'S BALL IS DROPPED TO ITS PLANE: its via stands inside the outline of a pour of its net, where no
    # pour of another net fills before it -- joint_escape.on_own_plane, the test the group's model drops a plane ball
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
    import joint_escape as je
    regions_ = je.zone_regions(pcb)
    if R.joins:
        # (a join is the ball's copper on the pads' layer, no plane a via drops to)
        ids_ = {id(z.polygon) for z in R.joins}
        regions_ = {L_: [r_ for r_ in v_ if id(r_[2]) not in ids_] for L_, v_ in regions_.items()}
    onp_ = {}

    def on_plane(s_, net):
        key = (s_, net)
        if key not in onp_:
            onp_[key] = je.on_own_plane(regions_, net, R.xy(s_))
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
    groups = {}         # (a poured net's item: its balls and the straps that tie them -- hang())
    for net, pads in by.items():
        if net in plane_nets:
            # (a poured net: the balls that can tie -- neighbours along a row or a column -- are one group)
            pts = {R.ball[p.pad_number]: p for p in pads}
            seen = set()
            for b0 in pts:
                if b0 in seen:
                    continue
                grp, stack, ties = [], [b0], []
                seen.add(b0)
                while stack:
                    b = stack.pop()
                    grp.append(b)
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
                            ties.append((b, nb))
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
                cand_ = {s_ for b in grp for s_ in sites_of(R, b) if valid(s_, net)}
                # (PADVIA: ...or a via IN one of its balls' pads, as the standard field drops a plane ball's --
                # asked for after the sites beside the balls)
                inp_ = sorted(b for b in grp if b in R.inpad and valid(b, net)) if PADVIA else []
                if any(on_plane(s_, net) for s_ in cand_) or any(on_plane(b, net) for b in inp_):
                    cand_ = {s_ for s_ in cand_ if on_plane(s_, net)}
                    inp_ = [b for b in inp_ if on_plane(b, net)]
                    R.plane_need.update(grp)
                on_ = pad_s.get(net, ())
                R.resv.items[(net, b0)] = sorted(cand_, key=lambda s_: (s_ not in on_, s_ not in own_, s_)) + inp_
                groups[(net, b0)] = (grp, ties)
        elif OTHERS_VIA:
            # (every ball of another signal net a via site of its own, as a poured ball that ties to none)
            for p in pads:
                b = R.ball[p.pad_number]
                own_ = {pat_site(R, b)} if PAT else set()
                on_ = pad_s.get(net, ())
                R.resv.items[(net, b)] = sorted({s_ for s_ in sites_of(R, b) if valid(s_, net)},
                                                key=lambda s_: (s_ not in on_, s_ not in own_, s_))
                if PADVIA and b in R.inpad and valid(b, net):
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
        # after ball; along the gap beside the row it stands on none)
        for p in R.pads:
            if p.net_id and npads[p.net_id] > 1 and p.pad_number not in done_:
                b_ = R.ball[p.pad_number]
                for s_ in R.edge_sites(b_, EDGEVIA) + ([b_] if b_ in R.inpad else []):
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
    R.valid = valid
    R.plane_nets = set(plane_nets)
    sup_ = {R.ball[p.pad_number]: net for net, pads in by.items() if OTHERS_VIA or net in plane_nets or len(pads) > 1 for p in pads}
    # (...A POURED NET'S BALL THAT HAS NONE, HUNG ON A DIAGONAL STRAP to a ball of its net that the array serves: hang)
    R.hung, R.hung_straps = hang(R, pcb, rules, sup_, groups) if R.kind == 'bga' else ({}, [])
    # (...AND A BALL JOINED BY POUR COPPER ON THE PADS' LAYER, one of R.joins: it leaves the matching and the plan, as a
    # hung ball does, the ball its join reaches serving it)
    R.groups = groups
    R.pour_joined = pour_joined(R)
    # (...AND A POURED NET'S BALL STILL WITH NONE GIVEN ITS DROP: a way on the pads' layer to the nearest via of its net
    # on its pour, inside the array or on its ring, planned here on the bare array -- drop: it leaves the matching and
    # the plan as a hung ball does, the array serving it)
    if R.kind == 'bga':
        for s_ in drop(R, pcb, rules, layers, sup_, groups, bus_pads):
            print(f'  {R.ref}: a poured net\'s ball the bare array gives no via place, its drop: {s_}', flush=True)
    else:
        R.dropped, R.drop_plans, R.drop_off, R.drop_laid = {}, [], {}, set()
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
            if b_ not in pad_of:
                continue
            key_ = '#%d.%s' % (net_, pad_of[b_].pad_number)
            R.others[key_] = (net_, [pad_of[b_]])
            R.cutout[key_] = b_
        poured_ = sorted(f'{R.ref}.{pad_of[b_].pad_number}' for net_, b_ in R.unserved0
                         if net_ in plane_nets and b_ in pad_of)
        if poured_:
            print(f'  {R.ref}: poured nets\' balls the bare array gives no via place, each out on a lane of its own: '
                  f'{", ".join(poured_)}', flush=True)
    R.sup = {b: net for b, net in sup_.items() if b not in R.hung and b not in R.pour_joined and b not in R.drop_laid}
    R.free0 = set(R.free[R.pad_layer]) | set(R.own)        # (FINE: a strap passes its two balls' own pads)
    _give_balls(R)
    R.un0 = unserved(R)


# (A JOIN ZONE IS KNOWN BY ITS OWN UUID: the name-based uuid of its net and its outline, written with it -- read back,
# a zone whose uuid is that of its net and outline is one; a zone rewritten in any of them is not)
JOIN_SPACE = uuid.UUID('6f1d1c52-8a43-4d7e-9a58-2b4c1f0e7d31')


def join_zone_uuid(net_name, outline):
    """the uuid a ball-layer pour join of net `net_name` with outline `outline` [(x, y)] is written with"""
    return str(uuid.uuid5(JOIN_SPACE, (net_name or '') + ':' + ';'.join(f'{x:.4f},{y:.4f}' for x, y in outline)))


def is_join_zone(z):
    """zone z is a ball-layer pour join the step laid (pour_join)"""
    return bool(z.uuid) and len(z.polygon) >= 3 and z.uuid == join_zone_uuid(z.net_name, z.polygon)


def _shut_join(R, z, rules):
    """the lattice closed round join zone z's outline, as round the board's own copper: on the pads' layer each point a
    lane's track on would come nearer it than the clearance (HALF-PITCH: drawn a hair off a via toward it, via_off),
    each step that passes nearer, and each site a via of another net would; a site its net alone may take stays its
    net's. Its own balls -- of its net, their pads inside the outline -- and their own points are its copper"""
    from shapely.geometry import LineString, Point, Polygon
    pl, m = R.pad_layer, R.m
    trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
    P = Polygon(z.polygon).buffer(0)
    more = max(via_off(rules, R.hx, R.hy)[0], via_off(rules, R.hy, R.hx)[0], 0.0) if R.near is None else 0.0
    bar_t, bar_v = trk / 2 + clr + more, via / 2 + clr
    reach = max(bar_t, bar_v)
    bx = P.bounds
    i0, i1 = R.span(0, bx[0] - reach, bx[2] + reach)
    j0, j1 = R.span(1, bx[1] - reach, bx[3] + reach)
    mine = {R.ball[p.pad_number] for p in R.pads if p.net_id == z.net_id and P.contains(Point(p.global_x, p.global_y))}
    ends = mine | {q for q, o in R.own.items() if o in mine}
    free, cut = R.free[pl], R.cut[pl]
    shut = set()
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            q = (i, j)
            if q in ends:
                continue
            d = P.distance(Point(R.xy(q)))
            if q in free and d < bar_t - 1e-6:
                free.discard(q)
                shut.add(q)
            if d < bar_v - 1e-6 and (q in R.site_ok or q in R.site_nets):
                was = q in R.site_ok or R.site_nets.get(q) == z.net_id
                R.site_ok.discard(q)
                if was:
                    R.site_nets[q] = z.net_id
                else:
                    R.site_nets.pop(q, None)
    dirs = ((1, 0), (0, 1), (m, m), (m, -m)) + (((m, 0), (0, m)) if m > 1 else ())
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            for di, dj in dirs:
                p_, q_ = (i, j), (i + di, j + dj)
                if not (0 <= q_[0] < R.ni and 0 <= q_[1] < R.nj) or p_ in ends or q_ in ends or p_ in shut or q_ in shut:
                    continue
                if (p_, q_) not in cut and LineString([R.xy(p_), R.xy(q_)]).distance(P) < bar_t - 1e-6:
                    cut.add((p_, q_))
                    cut.add((q_, p_))


def joined_by_joins(R, pcb):
    """the pad numbers of array R's balls a join zone of R.joins joins to copper of its net the board carries: each
    ball of the join's net inside its outline, where a ball of them is one the board already joins (R.served) or the
    outline touches a via or a track of that net (on the pads' layer)"""
    from shapely.geometry import LineString, Point, Polygon
    out = set()
    for z in R.joins:
        P = Polygon(z.polygon).buffer(0)
        ins = {p.pad_number for p in R.pads if p.net_id == z.net_id and P.contains(Point(p.global_x, p.global_y))}
        if not ins:
            continue
        if ins & set(R.served) \
                or any(v.net_id == z.net_id and P.distance(Point(v.x, v.y)) <= v.size / 2 + 1e-6 for v in pcb.vias) \
                or any(s.net_id == z.net_id and s.layer == R.pad_layer and not getattr(s, 'graphic', False)
                       and P.distance(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])) <= s.width / 2 + 1e-6
                       for s in pcb.segments):
            out |= ins
    return out


def joinable(R, out=()):
    """the poured balls a ball-layer join may reach on array R as prepared: hung, joined so before (`out`), or of a
    group the bare array's matching seats on its pour"""
    item_of = {b: it for it, (grp, _t) in R.groups.items() for b in grp}
    un = set(R.unserved0)
    return {b for b, it in item_of.items() if b in R.hung or b in out
            or (it in R.resv.items and it not in un and b in R.plane_need)}


def pour_joined(R):
    """{ball: the ball its join reaches} of R's join zones (R.joins): each poured ball of a join's net inside its outline
    that the bare array does not seat on its pour, where a ball of that net inside it may be reached (joinable) -- a
    join reaching a ball joined by another counts once that one is. Each such ball's item (its group's, every ball of
    it joined) leaves the matching (R.resv, R.unserved0), matched again as prepare matches it"""
    from shapely.geometry import Point, Polygon
    out = {}
    if not R.joins:
        return out
    item_of = {b: it for it, (grp, _t) in R.groups.items() for b in grp}
    inside = []
    for z in R.joins:
        P = Polygon(z.polygon).buffer(0)
        inside.append(sorted(R.ball[p.pad_number] for p in R.pads if p.net_id == z.net_id
                             and P.contains(Point(p.global_x, p.global_y))))
    grew = True
    while grew:
        grew = False
        ok = joinable(R, out)
        for balls in inside:
            served = [b for b in balls if b in ok]
            for b in balls:
                if served and b not in ok and b not in out and b in item_of:
                    out[b] = served[0]
                    grew = True
    gone = {it for it, (grp, _t) in R.groups.items() if grp and all(b in out for b in grp)}
    if gone:
        R.resv.items = {k: v for k, v in R.resv.items.items() if k not in gone}
        R.resv.match = {}
        R.unserved0 = [it for it in R.resv.items if not R.resv.aug(it, set(), lambda s: False)]
    return out


def strap_width(pcb, net, rules):
    """THE WIDTH A HUNG BALL'S STRAP IS DRAWN AT, and the room it is planned in: the field's track, as the board's
    rules bind its net where the step reads them (route_bus.net_rule_width: the width the field's writer draws every
    supply track of that net at); the field's own track where the step reads no rules of the board's"""
    import route_bus as rb
    of_net = getattr(rb, 'net_rule_width', None)
    return of_net(pcb, net, rules['fan_track']) if of_net is not None else rules['fan_track']


def _strap_clear(R, pcb, net, a, b, w, rules, laid, xy=None):
    """a strap of `net`, `w` wide, from lattice point a to b on the pads' layer clears every other net's copper there
    by the clearance, as check_drc grades it: each pad (by its own clearance where it asks more; a hole with no copper
    by its drill), each track and via of the board, and each strap hung before it (`laid` [(A, B, net, width)]) --
    the run's clearance, or the pair's where the array keeps a table of them (its _pair_clr). `xy`: where a and b are
    drawn, where that is not where they stand"""
    from check_drc import segment_pad_gap
    pl, clr0 = R.pad_layer, rules['clearance']
    pair_ = getattr(R, '_pair_clr', None)
    clr_of = (lambda n2: max(clr0, pair_(net, n2))) if pair_ is not None else (lambda n2: clr0)    # noqa: E731
    A, B = (xy or {}).get(a) or R.xy(a), (xy or {}).get(b) or R.xy(b)
    for p in R._on.get(pl, ()):
        if p.net_id and p.net_id == net:
            continue
        clr = clr_of(p.net_id)
        if seg_dist((p.global_x, p.global_y), A, B) - RE.pad_reach(p) - w / 2 >= clr + R._pad_more(p, clr):
            continue
        if p.pad_type == 'np_thru_hole':
            hx_ = p.global_x if getattr(p, 'hole_x', None) is None else p.hole_x
            hy_ = p.global_y if getattr(p, 'hole_y', None) is None else p.hole_y
            if seg_dist((hx_, hy_), A, B) - p.drill / 2 - w / 2 < clr - 1e-6:
                return False
        elif segment_pad_gap(A[0], A[1], B[0], B[1], p) - w / 2 < clr + R._pad_more(p, clr) - 1e-6:
            return False
    x0, x1, y0, y1 = min(A[0], B[0]), max(A[0], B[0]), min(A[1], B[1]), max(A[1], B[1])
    out = lambda xa, xb, ya, yb, r: xb < x0 - r or xa > x1 + r or yb < y0 - r or ya > y1 + r     # noqa: E731
    for s in pcb.segments:
        if s.layer != pl or s.net_id == net:
            continue
        clr = clr_of(s.net_id)
        if out(min(s.start_x, s.end_x), max(s.start_x, s.end_x), min(s.start_y, s.end_y), max(s.start_y, s.end_y),
               s.width / 2 + w / 2 + clr):
            continue
        if seg_gap(A, B, (s.start_x, s.start_y), (s.end_x, s.end_y)) - s.width / 2 - w / 2 < clr - 1e-6:
            return False
    for v in pcb.vias:
        if v.net_id == net:
            continue
        clr = clr_of(v.net_id)
        if out(v.x, v.x, v.y, v.y, v.size / 2 + w / 2 + clr):
            continue
        if seg_dist((v.x, v.y), A, B) - v.size / 2 - w / 2 < clr - 1e-6:
            return False
    for A2, B2, n2, w2 in laid:
        if n2 != net and seg_gap(A, B, A2, B2) - w2 / 2 - w / 2 < clr_of(n2) - 1e-6:
            return False
    return True


def _strap_room(R, a, b, w, rules):
    """WHAT A STRAP CLOSES -- `w` wide, from lattice point a to b on the pads' layer -- as the board's own track is read
    onto the lattice (prepare): (the points of the pads' layer a lane's track on would come nearer it than the clearance
    -- HALF-PITCH: drawn a hair off a via beside it, via_off, toward the strap --, the sites a via on would, the steps
    between two points a track along would). The strap's two balls and their own points are its own copper's, and a
    step out of its copper -- a ball's first step to a site beside it -- is not measured against it, as a board
    track's is not"""
    pl, m = R.pad_layer, R.m
    trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
    A, B = R.xy(a), R.xy(b)
    more = max(via_off(rules, R.hx, R.hy)[0], via_off(rules, R.hy, R.hx)[0], 0.0) if R.near is None else 0.0
    bar_t, bar_v = w / 2 + trk / 2 + clr + more, w / 2 + via / 2 + clr
    reach = max(bar_t, bar_v)
    i0, i1 = R.span(0, min(A[0], B[0]) - reach, max(A[0], B[0]) + reach)
    j0, j1 = R.span(1, min(A[1], B[1]) - reach, max(A[1], B[1]) + reach)
    ends = {a, b} | {q for q, o in R.own.items() if o in (a, b)}
    free, cut = R.free[pl], R.cut[pl]
    pts, sites, steps = set(), set(), set()
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            q = (i, j)
            if q in ends:
                continue
            d = seg_dist(R.xy(q), A, B)
            if q in free and d < bar_t - 1e-6:
                pts.add(q)
            if (q in R.site_ok or q in R.site_nets) and d < bar_v - 1e-6:
                sites.add(q)
    dirs = ((1, 0), (0, 1), (m, m), (m, -m)) + (((m, 0), (0, m)) if m > 1 else ())
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            for di, dj in dirs:
                p_, q_ = (i, j), (i + di, j + dj)
                if not (0 <= q_[0] < R.ni and 0 <= q_[1] < R.nj) or (p_, q_) in cut or p_ in pts or q_ in pts:
                    continue
                if min(seg_dist(R.xy(p_), A, B), seg_dist(R.xy(q_), A, B)) <= w / 2 + 1e-9:
                    continue
                if seg_gap(R.xy(p_), R.xy(q_), A, B) < bar_t - 1e-6:
                    steps.add((p_, q_))
                    steps.add((q_, p_))
    return pts, sites, steps


def hang(R, pcb, rules, sup, groups):
    """A POURED NET'S BALL THE BARE ARRAY GIVES NO VIA PLACE -- its group of tied balls (`groups` {item: (its balls,
    the straps along a row or a column that tie them)}) an item of R.unserved0 that the bare plan (unserved) cuts off
    -- HUNG ON A STRAP TO A BALL OF ITS NET DIAGONALLY BESIDE IT that the array serves: on the pads' layer, ball to
    ball across the four balls' gap, through the site the four share. Where an array alternates two supplies ball by
    ball, a ball's own net stands on its diagonals alone, and no strap along a row or a column (serve) reaches it; sent
    out of the array on a lane of its own, such a ball took a lane's room, or found none and was left with no copper.
    A strap is laid where:
      - the ball it hangs on is one of its net's the bare plan serves, or a ball hung so before it;
      - the site in its middle is a point a track may stand on, on the pads' layer (a pad of another part beneath may
        bar a via there: the strap is a front track);
      - at the width it is drawn at (strap_width) it clears the two other balls round that site, and every other
        net's copper on the pads' layer, by the clearance (_strap_clear) -- and the straps hung before it;
      - what it closes (_strap_room: the site, no via's and no lane's; the points and steps too near it) costs no
        other item its kept site -- the bare array's matching, built as prepare builds it, seats every item it
        seated -- and no other ball its copper: the bare plan cuts off no ball it did not.
    The group's own straps along its rows and columns, which serve would draw from its via, are drawn with it, by the
    same tests. One strap a site; the balls are asked again until no more is hung -- a ball hung on a ball hung
    before it is served all the same. Each item hung leaves the matching (R.resv, R.unserved0) and the pattern
    (R.pat_of); its balls leave the plan's balls (the caller's R.sup), and are drawn by supply_copper and read back
    by read_back. Returns ({ball: the ball its group hangs on}, [(point, point, net, width)] the straps to draw)"""
    pl, m = R.pad_layer, R.m
    cand = [it for it in R.unserved0 if it in groups and it[0] in R.plane_nets]
    if not cand:
        return {}, []

    def bare(sup_):
        """the balls the plan cuts off on the bare array, `sup_` its balls"""
        R.sup = sup_
        R.free0 = set(R.free[pl]) | set(R.own)
        _give_balls(R)
        return set(unserved(R))
    cut = bare(sup)
    cand = [it for it in cand if all(b in cut for b in groups[it][0])]
    hung, straps, laid, widths = {}, [], [], {}
    un_items = set(R.unserved0)
    grew = bool(cand)
    while grew:
        grew = False
        for it in cand:
            net, (grp, ties) = it[0], groups[it]
            if grp[0] in hung:
                continue
            if net not in widths:
                widths[net] = strap_width(pcb, net, rules)
            w = widths[net]
            for b in sorted(grp):
                for a_, c_ in DIAG:
                    nb = (b[0] + 2 * m * a_, b[1] + 2 * m * c_)
                    s = (b[0] + m * a_, b[1] + m * c_)
                    if sup.get(nb) != net or nb in grp or (nb not in hung and nb in cut):
                        continue
                    if s not in R.free[pl] or (b, s) in R.cut[pl] or (s, nb) in R.cut[pl]:
                        continue
                    segs = [(b, nb)] + list(ties)
                    if not all(_strap_clear(R, pcb, net, p_, q_, w, rules, laid) for p_, q_ in segs):
                        continue
                    shut = _shut(R, [_strap_room(R, p_, q_, w, rules) for p_, q_ in segs])
                    items_t = {k: [s_ for s_ in v if R.valid(s_, k[0])] for k, v in R.resv.items.items()
                               if k != it}
                    rv = Resv()
                    rv.items = items_t
                    un_t = [k for k in items_t if not rv.aug(k, set(), lambda s_: False)]
                    if set(un_t) <= un_items:
                        keep_ = (R.resv.items, R.resv.match)
                        R.resv.items, R.resv.match = items_t, rv.match
                        cut_t = bare({b_: n_ for b_, n_ in sup.items() if b_ not in hung and b_ not in grp})
                        if cut_t <= cut:
                            cut = cut_t
                            for b_ in grp:
                                hung[b_] = nb
                            straps += [(p_, q_, net, w) for p_, q_ in segs]
                            laid += [(R.xy(p_), R.xy(q_), net, w) for p_, q_ in segs]
                            un_items = set(un_t)
                            R.unserved0 = un_t
                            grew = True
                            break
                        R.resv.items, R.resv.match = keep_
                    _open(R, shut)
                if grp[0] in hung:
                    break
    if hung:
        net_of = {R.ball[p.pad_number]: p.net_id for p in R.pads}
        R.pat_of = {s_: b_ for s_, b_ in R.pat_of.items() if b_ not in hung and R.valid(s_, net_of.get(b_))}
        num = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
        print(f'  {R.ref}: poured nets\' balls the bare array gives no via place, HUNG on a diagonal strap to a ball of '
              f'their net it serves: {len(hung)} -- ' + ', '.join(f'{R.ref}.{num.get(b_)} on {num.get(t_)}'
                                                                   for b_, t_ in sorted(hung.items())), flush=True)
    return hung, straps


def _shut(R, rooms):
    """what the straps' rooms (_strap_room) close, closed on the lattice -- returned, to be opened again (_open)"""
    pl = R.pad_layer
    pts = set().union(*(r_[0] for r_ in rooms)) & R.free[pl]
    sites = set().union(*(r_[1] for r_ in rooms))
    steps = set().union(*(r_[2] for r_ in rooms)) - R.cut[pl]
    ok_ = sites & R.site_ok
    nets_ = {s_: R.site_nets[s_] for s_ in sites if s_ in R.site_nets}
    R.free[pl] -= pts
    R.site_ok -= ok_
    for s_ in nets_:
        del R.site_nets[s_]
    R.cut[pl] |= steps
    return pts, ok_, nets_, steps


def _open(R, shut):
    """the lattice as it stood before _shut"""
    pts, ok_, nets_, steps = shut
    pl = R.pad_layer
    R.free[pl] |= pts
    R.site_ok |= ok_
    R.site_nets.update(nets_)
    R.cut[pl] -= steps


# (A POURED NET'S BALL STILL WITH NO VIA PLACE GETS ITS DROP PLANNED, drop: out on a lane of its own (CUT_OUT) it was
# found to the array's edge and drawn there, its drop to its pour left to the chain's route step -- whose own plan,
# asked on the group's board, found no place for those vias among the lanes' ends: such balls shipped on no pour)
DROP_EXIT = 1e6          # (an end on the pads' layer: no drop -- priced past every end that has one)
# (A DROP IS LOCAL: prepare plans each drop and lays none of it, so the array is prepared -- and its lanes laid -- as
# without the drops; drop_local then lays each on the lanes as laid, every other lane and kept site held. Only where
# one of them does not stand so are the drops PLANNED INTO the array, as prepare closes them (lattice_group._solve's
# second laying): DROP_INTO[0])
DROP_INTO = [False]
# (A DROP ONLY WHERE A RULE IS BROKEN: a ball's planned drop is laid only where its own lane, as drawn and written,
# breaks the run's rules -- lattice_group._solve judges the lanes, judge_lanes, and keeps the drops of those balls
# alone, drops_where_broken. On the second laying, prepare plans a drop into the array only for the balls named here,
# 'REF.PAD'; None, every ball as before)
DROP_FOR = [None]


def drop_route(R, leg, pad, net, layers, pour=True):
    """THE WAY OF `leg` FROM ITS BALL `pad` TO A VIA OF ITS NET `net` ON ITS POUR, on the array as it stands: the
    route's own search (route) -- its steps, what stands in its way, and its via's place tested as every via of the
    step is -- with the via only on a site on the net's pour (on_plane) that no kept site stands on or too near
    (R.vnear), every kept site closed to its track, and its end on a layer past the via. The steps past the via are
    priced at nothing: they are not drawn, and the way is to the nearest such via by the lane's own price. Not
    `pour`: the via on any such site, on the net's pour or not.
    ...AND ON THE ARRAY'S EDGE: the compiled route ends a lane at a point of the edge and asks no via there, so the
    lane's own end on the pads' layer is priced as a via place too, by the same site's tests (R.valid, no kept site
    on it or too near it, its pour; and, with lanes laid, no lane's copper there or too near it, as a kept site is
    tested: taken) -- the via there and the lane to it, every other lane held, at the lane's price and a via's.
    [{'cost', 'pts' to the via (and its landing), 'via'}] the two ways, the cheaper first; [] where no such via is
    within its reach"""
    pl = R.pad_layer
    inner = [L_ for L_ in layers if L_ != pl]
    if not inner:
        return []
    lay = [pl] + inner
    lr = _route_static(R, list(dict.fromkeys(list(layers) + lay)))
    kept = set(R.resv.match)
    near_kept = kept | {(s_[0] + a_, s_[1] + c_) for s_ in kept for a_, c_ in R.vnear}
    vc = np.zeros(R.ni * R.nj, np.uint8)
    for i in range(R.ni):
        for j in range(R.nj):
            if (i, j) in near_kept or (pour and not R.on_plane((i, j), net)):
                vc[i * R.nj + j] = 2
    keep = tuple(sorted(k_ for k_ in R.routes if k_ != leg))
    dear = getattr(R, 'dear', None) or {}
    ball = R.ball[pad.pad_number]
    got = R.lat.route(R.ver, R.occ, R.vias, ball, lay, list(layers), lr['free'], lr['cut'], lr['pat'], vc, R.valid, net,
                      R.resv.match, kept, keep, leg, False, R.step, [dear.get(pl, 0.0) / R.m] + [-R.step] * len(inner),
                      RING / R.m, SOFT, RIP, SITEC, VIA, INPAD, PAT, pat_site(R, ball), VIA_BESIDE,
                      lambda L, p: DROP_EXIT if L == pl else 0.0)
    ways = []
    if got is not None:
        cost, pts, via, (xl, _xi, _xj) = got
        if via is not None and lay[xl] != pl and cost < DROP_EXIT:
            pts = [(lay[li], (i, j)) for li, i, j in pts]
            k = next(i_ for i_, (L_, _p) in enumerate(pts) if L_ != pl)
            if pts[k][1] == tuple(via):
                ways.append({'cost': cost, 'pts': pts[:k + 1], 'via': tuple(via)})
    def end_ok(L, p):
        return L == pl and R.valid(p, net) and p not in near_kept and (not pour or R.on_plane(p, net)) \
            and not (R.routes and taken(R, p, but=leg))
    r2 = route(R, leg, pad, net, layers, pl, inner, lambda L, p: 0.0 if end_ok(L, p) else DROP_EXIT, kept, keep=keep)
    if r2 is not None and r2['via'] is None and r2['cost'] < DROP_EXIT and end_ok(*r2['exit']):
        ways.append({'cost': r2['cost'] + VIA, 'pts': list(r2['pts']), 'via': tuple(r2['exit'][1])})
    return sorted(ways, key=lambda r_: r_['cost'])


def drawn_xy(R, rules, p, L=None, own=None):
    """lattice point p as a lane's track on layer L stands DRAWN: a hair off each lane's via a step beside it but `own`
    (lattice_group's lay(), its off_: the lattice lays a track beside a via only so drawn) -- on the half-pitch
    lattice; FINE closes such a point instead, and draws it where it stands"""
    q = R.xy(p)
    if R.near is not None or not R.vias:
        return q
    pl, pbn = R.pad_layer, getattr(R, 'pb_near', None) or {}
    dx = dy = 0.0
    for b_, (a_, c_) in enumerate(ORTH):
        vp = (p[0] - a_, p[1] - c_)
        if vp == own or vp not in R.vias:
            continue
        dl, dl2 = via_off(rules, R.hx if a_ else R.hy, R.hy if a_ else R.hx)
        if dl <= 0 and dl2 <= 0:
            continue
        near_ = L is not None and L != pl and bool(pbn.get(L, {}).get(p, 0) >> b_ & 1)
        d = max(dl, 0.0) if (L is None or L == pl or near_) else max(dl2, 0.0)
        dx += a_ * d
        dy += c_ * d
    return (q[0] + dx, q[1] + dy)


def _lane_vias_clear(R, rules, net, A, B, w, own=None):
    """the segment A-B (mm), `w` wide, of `net` clears every lane's via of another net by the clearance, measured: each
    at its own size (a via in a ball's pad, R.inpad, at the size it is drawn there)"""
    clr = rules['clearance']
    balls_ = set(R.ball.values())
    for vs, owner in R.vias.items():
        if vs == own or (owner in R.others and R.others[owner][0] == net):
            continue
        size = R.inpad[vs][0] if vs in balls_ and vs in R.inpad else rules['via_size']
        if seg_dist(R.xy(vs), A, B) - size / 2 - w / 2 < clr - 1e-6:
            return False
    return True


def drop_plan(R, pcb, rules, net, pad, r, ties, laid):
    """BALL `pad`'s DROP AS DRAWN, its way `r` (drop_route): its points on the pads' layer at the width the board's
    rules bind its net to (strap_width) -- WHERE THAT WIDTH IS MORE THAN THE ROOM TWO NEIGHBOURING BALLS LEAVE (the
    pitch less the pad and two clearances, where that room holds the step's own track: pour_join's trigger), its
    stretch from the ball a NECK OF POUR of that room's width as far as the last step a track at the rule width would
    come nearer another net's copper than the clearance (_strap_clear: each pad, the board's tracks and vias, `laid`
    [(A, B, net, width)] the copper planned before it), and a track at the rule width past it -- with the group's own
    straps (`ties`) at that width, and its via. None where a stretch clears no gap at the width it is drawn at.
    {'net', 'name', 'w': the neck, 'wr': the rule width, 'zone': its points from the ball ([] for none), 'tracks':
    [(a, b)], 'via', 'pts', 'zone_mm', 'track_mm'}"""
    pl, clr = R.pad_layer, rules['clearance']
    wr = strap_width(pcb, net, rules)
    room = min(2 * R.hx - pad.size_x, 2 * R.hy - pad.size_y) - 2 * clr
    pts = [p for L_, p in r['pts'] if L_ == pl]
    segs = [(a, b) for a, b in zip(pts, pts[1:]) if a != b]
    # (EVERY POINT WHERE IT WILL BE DRAWN -- a hair off a lane's via a step beside it, as the lanes are drawn
    # (drawn_xy); its ball and its own via where they stand -- and every stretch MEASURED there against every other
    # net's copper that stands with it: the board's, the copper planned before it (`laid`), and the lanes' vias)
    v_ = tuple(r['via'])
    xy = {p: (R.xy(p) if (i_ == 0 or p == v_) else drawn_xy(R, rules, p, pl, own=v_)) for i_, p in enumerate(pts)}
    xy.update((p, xy.get(p, R.xy(p))) for t_ in ties for p in t_)

    def clear(a, b, w):
        return _strap_clear(R, pcb, net, a, b, w, rules, laid, xy=xy) \
            and _lane_vias_clear(R, rules, net, xy[a], xy[b], w, own=v_)
    ok_ = [clear(a, b, wr) for a, b in segs]
    k = 0
    if wr > room + 1e-9 and room >= rules['fan_track'] - 1e-9:
        bad = [i_ for i_, o_ in enumerate(ok_) if not o_]
        k = bad[-1] + 1 if bad else 0
        if not all(clear(a, b, room) for a, b in segs[:k]):
            return None
    elif not all(ok_):
        return None
    if not all(clear(a, b, wr) for a, b in ties):
        return None
    # (...and its via measured against the tracks planned before it and the lanes' vias of other nets)
    V = R.xy(v_)
    via = rules['via_size']
    if any(n2 != net and seg_dist(V, A2, B2) - w2 / 2 - via / 2 < clr - 1e-6 for A2, B2, n2, w2 in laid):
        return None
    if not _lane_vias_clear(R, rules, net, V, V, via, own=v_):
        return None
    mm = lambda ss_: sum(math.hypot(xy[b][0] - xy[a][0], xy[b][1] - xy[a][1]) for a, b in ss_)  # noqa: E731
    return {'net': net, 'name': f'{R.ref}.{pad.pad_number}', 'w': room, 'wr': wr, 'zone': pts[:k + 1] if k else [],
            'tracks': segs[k:] + list(ties), 'via': r['via'], 'xy': tuple(V), 'pts': pts, 'drawn': xy,
            'on_pour': bool(R.on_plane(r['via'], net)), 'zone_mm': mm(segs[:k]), 'track_mm': mm(segs[k:])}


def _via_room(R, s, layers, rules):
    """WHAT A VIA ON s CLOSES, on every layer it goes through: (the points a lane's track on would come nearer it than
    the clearance -- HALF-PITCH: drawn a hair off a via toward it, via_off --, a layer; the sites too near it for
    another via (R.vnear) and its own; the steps that would pass nearer, a layer)"""
    m, pl = R.m, R.pad_layer
    trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
    q = R.xy(s)
    pts, steps = {}, {}
    dirs = ((1, 0), (0, 1), (m, m), (m, -m)) + (((m, 0), (0, m)) if m > 1 else ())
    for L in layers:
        if L not in R.free:
            continue
        k_ = 0 if L == pl else 1
        more = max(via_off(rules, R.hx, R.hy)[k_], via_off(rules, R.hy, R.hx)[k_], 0.0) if R.near is None else 0.0
        bar = via / 2 + trk / 2 + clr + more
        i0, i1 = R.span(0, q[0] - bar, q[0] + bar)
        j0, j1 = R.span(1, q[1] - bar, q[1] + bar)
        P, S = set(), set()
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                x_, y_ = R.xy((i, j))
                if math.hypot(x_ - q[0], y_ - q[1]) < bar - 1e-6:
                    P.add((i, j))
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                for di, dj in dirs:
                    p_, q_ = (i, j), (i + di, j + dj)
                    if not (0 <= q_[0] < R.ni and 0 <= q_[1] < R.nj) or p_ in P or q_ in P:
                        continue
                    if seg_dist(q, R.xy(p_), R.xy(q_)) < bar - 1e-6:
                        S |= {(p_, q_), (q_, p_)}
        pts[L], steps[L] = P, S
    return pts, {s} | {(s[0] + a_, s[1] + c_) for a_, c_ in R.vnear}, steps


def _shut_drop(R, plan, layers, rules):
    """what a drop's copper closes (its way's points, to a track and to another net's via; the rooms of its stretches
    at the widths they are drawn at (_strap_room) and of its via (_via_room)), closed on the lattice -- returned, to
    be opened again (_open_drop)"""
    pl = R.pad_layer
    z_ = plan['zone']
    rooms = [_strap_room(R, a, b, plan['w'], rules) for a, b in zip(z_, z_[1:])] \
        + [_strap_room(R, a, b, plan['wr'], rules) for a, b in plan['tracks']]
    vp, vs, vst = _via_room(R, plan['via'], layers, rules)
    pts = {L: set(vp.get(L, ())) for L in R.free}
    pts[pl] |= set(plan['pts'][1:]).union(*(r_[0] for r_ in rooms))
    # (...and every point of its way a via site of no other net: a strap's rooms leave its own two balls out, a way's
    # points are its ends too -- planned into the array with them open, a ground via the supply plan put on such a
    # point stood on the drop's track)
    sites = set(vs).union(*(r_[1] for r_ in rooms)) | set(plan['pts'][1:])
    steps = {L: set(vst.get(L, ())) for L in R.cut}
    steps.setdefault(pl, set()).update(*(r_[2] for r_ in rooms))
    shut = ({L: pts[L] & R.free[L] for L in pts}, sites & R.site_ok,
            {s_: R.site_nets[s_] for s_ in sites if s_ in R.site_nets}, {L: steps[L] - R.cut.get(L, set()) for L in steps})
    for L, P in shut[0].items():
        R.free[L] -= P
    R.site_ok -= shut[1]
    for s_ in shut[2]:
        del R.site_nets[s_]
    for L, S in shut[3].items():
        R.cut.setdefault(L, set()).update(S)
    R._route_static = None
    return shut


def _open_drop(R, shut):
    """the lattice as it stood before _shut_drop"""
    for L, P in shut[0].items():
        R.free[L] |= P
    R.site_ok |= shut[1]
    R.site_nets.update(shut[2])
    for L, S in shut[3].items():
        R.cut[L] -= S
    R._route_static = None


def drop(R, pcb, rules, layers, sup, groups, bus_pads):
    """A POURED NET'S BALL STILL WITH NO VIA PLACE -- its group of tied balls (`groups`) an item of R.unserved0 that the
    bare plan (unserved) cuts off, neither hung (hang) nor joined by pour (pour_joined) -- GIVEN ITS DROP: a way on the
    pads' layer from a ball of the group to the nearest via of its net on its pour by the route's own price, inside
    the array or on its ring (drop_route: the via's place tested as every via of the step is, on no kept site and
    none too near one), drawn as drop_plan draws it (a neck of pour where its rule's track passes no gap), the
    group's own straps with it. Planned on the bare array, as the array is prepared: of the ways drop_route finds from
    each of the group's balls, the cheapest whose copper closes (_shut_drop) nothing it may not -- the bare array's
    matching, built as prepare builds it, seats every item it seated; the bare plan cuts off no ball it did not; and
    every ball that asks the bare array a way out -- each lane of its own and each bus ball -- that had one has one
    still (trial). Where none does, the ball keeps its lane of its own.
    A DROP IS LOCAL, AND ONLY WHERE A RULE IS BROKEN: the drop is PLANNED and nothing of it laid -- in R.dropped and
    R.drop_plans, a plan and no promise: it is laid only where the ball's own lane, drawn on the lanes as laid, breaks
    the run's rules (lattice_group._solve: set_aside_drops, judge_lanes, drops_where_broken) -- so the array is
    prepared, and its lanes laid, exactly as without it; drop_local lays it on the lanes as laid. Only PLANNED INTO the
    array (DROP_INTO, for the balls DROP_FOR names: where such a drop stood nowhere on those lanes) is it laid here: the balls
    one at a time, each with the drops before it standing; each item dropped leaves the matching (R.resv,
    R.unserved0) and the pattern (R.pat_of), its balls the plan's balls (the caller's R.sup) -- the array serves them,
    as it serves a hung ball. A laid drop is drawn by lattice_group's lay() and read back by read_back.
    A ball given no drop has ITS END OFF ITS POUR REPORTED, nothing laid: the nearest place a via of its net stands
    by the same tests, its copper passing the same checks, where that place is on no pour of its net -- where a pour
    of its net made to reach it would give the ball its drop there.
    Sets R.dropped {ball: its plan's index}, R.drop_plans [drop_plan's], R.drop_laid (the balls of the drops laid here);
    R.drop_off
    {ball: {'net', 'name', 'via': the
    place (a lattice point), 'xy': it in mm, 'pts': the way's points on the pads' layer from the ball, 'on_pour':
    False}} -- every ball of a group under the group's one plan; [what was said]"""
    R.dropped, R.drop_plans, R.drop_off, R.drop_laid = {}, [], {}, set()
    held = set(R.hung) | set(R.pour_joined)
    cand = [it for it in R.unserved0 if it in groups and it[0] in R.plane_nets and not set(groups[it][0]) & held]
    if not DROP or not cand:
        return []
    pl = R.pad_layer
    pad_of = {R.ball[p.pad_number]: p for p in R.pads}
    inner = [L_ for L_ in layers if L_ != pl]

    def bare(sup_):
        """the balls the plan cuts off on the bare array, `sup_` its balls"""
        R.sup = sup_
        R.free0 = set(R.free[pl]) | set(R.own)
        _give_balls(R)
        return set(unserved(R))
    sup0 = {b: n for b, n in sup.items() if b not in held}
    cut = bare(sup0)
    cand = [it for it in cand if all(b in cut for b in groups[it][0])]
    if not cand:
        return []
    bus_b = sorted(R.ball[pn] for r_, pn in bus_pads if r_ == R.ref and pn in R.ball)

    def ways(gone):
        """the balls that ask the bare array a way out and have one: each lane of its own (the items its matching
        leaves unseated, but those `gone`) and each bus ball"""
        got = set()
        for it in R.unserved0:
            if it not in gone and it[1] in pad_of and route(R, '#way', pad_of[it[1]], it[0], layers, pl, inner,
                                                           lambda L, p: 0.0, set()) is not None:
                got.add(it[1])
        for b in bus_b:
            if route(R, 'way', pad_of[b], pad_of[b].net_id, layers, pl, inner, lambda L, p: 0.0, set()) is not None:
                got.add(b)
        return got
    out0 = ways(set())
    laid = [(R.xy(a), R.xy(b), n, w) for a, b, n, w in getattr(R, 'hung_straps', None) or ()]
    un_items, gone, said = set(R.unserved0), set(), []

    def trial(it, grp, plan):
        """(why `plan`'s copper may not stand, or None; what keeping it sets: the matching's items, its match, the
        items it leaves unseated, the balls the bare plan then cuts off) -- the checks run with its copper closed, the
        lattice and the matching left as they were"""
        shut = _shut_drop(R, plan, layers, rules)
        items_t = {k: [s_ for s_ in v if R.valid(s_, k[0])] for k, v in R.resv.items.items() if k != it}
        rv = Resv()
        rv.items = items_t
        un_t = [k for k in items_t if not rv.aug(k, set(), lambda s_: False)]
        why, cut_t = None, None
        if not set(un_t) <= un_items:
            why = f'its copper would cost {len(set(un_t) - un_items)} item(s) their kept site'
        else:
            keep_ = (R.resv.items, R.resv.match, R.unserved0)
            R.resv.items, R.resv.match, R.unserved0 = items_t, rv.match, un_t
            cut_t = bare({b_: n_ for b_, n_ in sup0.items() if b_ not in R.dropped and b_ not in grp})
            lost = (out0 - set(grp) - set(R.dropped)) - ways(gone | {it})
            if not cut_t <= cut:
                why = f'its copper would cut off {len(cut_t - cut)} ball(s) the plan served'
            elif lost:
                why = (f'{len(lost)} ball(s) would lose their way out of the array ('
                       + ', '.join(f'{R.ref}.{pad_of[b_].pad_number}' for b_ in sorted(lost)[:4]) + ')')
            R.resv.items, R.resv.match, R.unserved0 = keep_
        _open_drop(R, shut)
        return why, (items_t, rv.match, un_t, cut_t)

    def nearest(it, grp, ties, pour):
        """the group's drop as drop_plan draws it: from each of its balls each way drop_route finds -- to a via of its
        net on its pour (`pour`), or wherever a via of its net stands --, the cheapest whose copper passes the checks
        (trial). (the plan, what keeping it sets, None); (None, None, why the cheapest was not) where none does"""
        net = it[0]
        ways = sorted(((r, b) for b in sorted(grp)
                       for r in drop_route(R, '#%d.%s' % (net, pad_of[b].pad_number), pad_of[b], net, layers, pour=pour)),
                      key=lambda rb_: rb_[0]['cost'])
        why0 = None
        for r, b in ways:
            plan = drop_plan(R, pcb, rules, net, pad_of[b], r, ties, laid)
            why, got = trial(it, grp, plan) if plan is not None else \
                ('its way clears no gap at the width it is drawn at', None)
            if why is None:
                return plan, got, None
            why0 = why0 or why
        return None, None, why0 or ('no via on its pour within its reach' if pour else 'no via within its reach')
    for it in cand:
        net, (grp, ties) = it[0], groups[it]
        name = f'{R.ref}.{pad_of[grp[0]].pad_number}'
        if DROP_INTO[0] and DROP_FOR[0] is not None and name not in DROP_FOR[0]:
            said.append(f'{name}: its own lane is legal -- kept, no drop planned into the array for it')
            continue
        plan, got, why = nearest(it, grp, ties, True)
        if why is not None:
            # (ITS END OFF ITS POUR, REPORTED and nothing laid: the nearest place a via of its net stands, by the same
            # tests and checks, where it is on no pour of its net -- R.drop_off, where a pour of its net may be made
            # to reach, after which the ball drops there)
            off, _g, _w = nearest(it, grp, ties, False)
            if off is not None and not off['on_pour']:
                x_, y_ = R.xy(off['via'])
                for b_ in grp:
                    R.drop_off[b_] = {'net': net, 'name': name, 'via': off['via'], 'xy': (x_, y_), 'pts': off['pts'],
                                      'on_pour': False}
                why += f'; its end NOT ON ITS POUR at ({x_:.2f}, {y_:.2f}), {len(off["pts"]) - 1} step(s)'
            said.append(f'{name}: {why} -- its lane of its own as it had')
            continue
        vx, vy = plan['xy']
        if not DROP_INTO[0]:
            # (PLANNED, NOTHING LAID: the array as without it, the drop laid on the lanes as laid, drop_local)
            for b_ in grp:
                R.dropped[b_] = len(R.drop_plans)
            R.drop_plans.append(dict(plan, item=it, grp=list(grp), ties=list(ties)))
            said.append(f'{name}: its drop PLANNED to a via on its pour at ({vx:.2f}, {vy:.2f}), {len(plan["pts"]) - 1} '
                        f'step(s) on the pads\' layer -- laid on the lanes as laid')
            continue
        _shut_drop(R, plan, layers, rules)
        R.resv.items, R.resv.match, R.unserved0, cut = got
        un_items = set(R.unserved0)
        gone.add(it)
        for b_ in grp:
            R.dropped[b_] = len(R.drop_plans)
        R.drop_laid |= set(grp)
        R.drop_plans.append(dict(plan, grp=list(grp)))
        xy_ = plan['drawn']
        laid += [(xy_[a], xy_[b], net, plan['wr']) for a, b in plan['tracks']] \
            + [(xy_[a], xy_[b], net, plan['w']) for a, b in zip(plan['zone'], plan['zone'][1:])]
        said.append(f'{name}: DROPPED to a via on its pour at ({vx:.2f}, {vy:.2f}), {len(plan["pts"]) - 1} step(s) on the '
                    f'pads\' layer' + (f', a neck of pour {plan["w"]:.3f} mm wide for {plan["zone_mm"]:.2f} mm of them'
                                       if plan['zone'] else ''))
    if R.drop_laid:
        net_of = {R.ball[p.pad_number]: p.net_id for p in R.pads}
        R.pat_of = {s_: b_ for s_, b_ in R.pat_of.items() if b_ not in R.drop_laid and R.valid(s_, net_of.get(b_))}
    return said


def drop_local(R, pcb, rules, layers):
    """EACH DROP PREPARE PLANNED (R.dropped, R.drop_plans) LAID ON THE LANES AS LAID -- the array prepared, and its lanes laid,
    as without the drops: the ball's lane of its own taken up and its way found again by drop_route to the nearest
    via of its net on its pour, every other lane and escape held where it stands and every kept site left to its
    ball; the cheapest way that cuts off no ball the supply plan served (unserved) and that the state reads back whole
    (audit). So a drop changes no other ball's site and no other lane's way: what its copper takes is a place the
    supply plan had not given, and serve plans again round it. A drop that finds no such way is put back as its
    lane of its own and named. Each laid drop's balls leave the plan's balls (R.sup), as prepare's own drop does.
    Sets R.dropped, R.drop_plans to the drops laid, R.drop_laid their balls; ([what was said], [the drops that did not
    stand])"""
    said, failed = [], []
    planned = [p_ for p_ in getattr(R, 'drop_plans', None) or () if 'item' in p_]
    if not planned or getattr(R, 'drop_laid', None):
        return said, failed
    pl = R.pad_layer
    pad_of = {R.ball[p.pad_number]: p for p in R.pads}
    key_of = {b_: k_ for k_, b_ in (getattr(R, 'cutout', None) or {}).items()}
    # (the copper a way is measured against at the width it is drawn at: the straps hung, and every lane's track on
    # the pads' layer -- another net's escape at its net's rule width, a bus lane at the field's track)
    laid = [(R.xy(a), R.xy(b), n, w) for a, b, n, w in getattr(R, 'hung_straps', None) or ()]
    for k_, r_ in R.routes.items():
        n_ = R.others[k_][0] if k_ in R.others else -1
        w_ = strap_width(pcb, n_, rules) if n_ != -1 else rules['fan_track']
        own_ = r_['via']
        dr_ = lambda i_, p_: R.xy(p_) if (i_ == 0 or p_ == own_) else drawn_xy(R, rules, p_, pl, own=own_)  # noqa: E731
        laid += [(dr_(i_, p1), dr_(i_ + 1, p2), n_, w_) for i_, ((L1, p1), (L2, p2)) in enumerate(zip(r_['pts'], r_['pts'][1:]))
                 if L1 == L2 == pl]
    R.dropped, R.drop_plans = {}, []
    cut0, bad0 = unserved(R), set(audit(R))
    for plan0 in planned:
        net, grp, ties = plan0['net'], plan0['grp'], plan0['ties']
        key = key_of.get(plan0['item'][1])
        if key is None:
            failed.append(plan0['name'])
            said.append(f'{plan0["name"]}: no lane of its own to lay its drop in place of -- as it had')
            continue
        sn = state(R)
        if key in R.routes:
            rip(R, key)
        ways = sorted(((r, b) for b in sorted(grp) for r in drop_route(R, key, pad_of[b], net, layers)),
                      key=lambda rb_: rb_[0]['cost'])
        got = None
        for r, b in ways:
            plan = drop_plan(R, pcb, rules, net, pad_of[b], r, ties, laid)
            if plan is None:
                continue
            put(R, key, {'cost': r['cost'], 'pts': r['pts'], 'via': r['via'], 'exit': r['pts'][-1], 'drop': True})
            if not (unserved(R) - cut0) and not [x_ for x_ in audit(R) if x_ not in bad0]:
                got = plan
                break
            rip(R, key)
        if got is None:
            restore(R, sn)
            failed.append(plan0['name'])
            said.append(f'{plan0["name"]}: its drop stands nowhere on the lanes as laid -- as it had')
            continue
        for b_ in grp:
            R.dropped[b_] = len(R.drop_plans)
        R.drop_laid |= set(grp)
        R.drop_plans.append(dict(got, key=key, was=sn[0].get(key), grp=list(grp)))
        xy_ = got['drawn']
        laid += [(xy_[a], xy_[b], net, got['wr']) for a, b in got['tracks']] \
            + [(xy_[a], xy_[b], net, got['w']) for a, b in zip(got['zone'], got['zone'][1:])]
        vx, vy = got['xy']
        said.append(f'{plan0["name"]}: DROPPED on the lanes as laid, to a via on its pour at ({vx:.2f}, {vy:.2f}), '
                    f'{len(got["pts"]) - 1} step(s) on the pads\' layer'
                    + (f', a neck of pour {got["w"]:.3f} mm wide for {got["zone_mm"]:.2f} mm of them' if got['zone'] else ''))
    if R.dropped:
        R.sup_undropped = dict(R.sup)       # (the plan's balls as they were, in their order: undrop)
        R.sup = {b: n for b, n in R.sup.items() if b not in R.dropped}
        _give_balls(R)
    return said, failed


def undrop(R, names):
    """the drops laid on the lanes as laid (drop_local) of the balls `names` ('REF.PAD') taken up again: each ball's
    lane of its own put back as it stood, its balls back among the plan's balls (R.sup). [the names taken up]"""
    gone, keep = [], []
    for d_ in getattr(R, 'drop_plans', None) or ():
        if d_['name'] in names and 'key' in d_:
            rip(R, d_['key'])
            if d_.get('was') is not None:
                put(R, d_['key'], d_['was'])
            gone.append(d_['name'])
        else:
            keep.append(d_)
    if gone:
        R.drop_plans = keep
        R.dropped = {b_: i_ for i_, d_ in enumerate(keep) for b_ in d_['grp']}
        R.drop_laid = set(R.dropped)
        R.sup = {b_: n_ for b_, n_ in R.sup_undropped.items() if b_ not in R.dropped}
        _give_balls(R)
    return gone


def as_written(pcb, tracks):
    """`tracks` (lay()'s) as the field's writer writes them: each at the width the board's rules bind its net to on
    its layer, where the step reads them (route_bus.rule_widths); as they are where it does not"""
    import route_bus as rb
    f_ = getattr(rb, 'rule_widths', None)
    return f_(pcb, tracks) if f_ is not None else tracks


def board_rules(pcb):
    """the board's rules file, read once a board (design_rules.DesignRules -- where route_bus.rule_widths keeps it
    too); None where the board has none, or it sets no rule"""
    import contextlib
    import io
    path = getattr(pcb, 'source_path', '') or ''
    if not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        return None
    dr = pcb.__dict__.get('_rule_widths_dr')
    if dr is None:
        from design_rules import DesignRules
        with contextlib.redirect_stdout(io.StringIO()):
            dr = pcb.__dict__['_rule_widths_dr'] = DesignRules.from_project(pcb, path)
    return dr if dr.rules else None


def drawn_breach(R, pcb, rules, net, segs, own_vias, tracks, vias):
    """COPPER OF `net` AS DRAWN, JUDGED AS THE STEP'S GRADE JUDGES IT (check_drc): its tracks `segs` [(A, B, width,
    layer)] and its vias `own_vias` [(x, y, size, drill)] against every other net's copper drawn with it -- `tracks`
    and `vias`, lay()'s, as written (as_written) -- and the board's own tracks, vias and pads, each by the clearance
    of its pair of nets (the run's, or the pair's where the array keeps a table of them; a pad's own where it asks
    more); and its own sizes by the board's rules (board_rules): each track inside the width window its rule sets
    its net on its layer (up to a custom rule's minimum, the narrowest it may neck to; down to its maximum), each via
    at the sizes the via rules ask of its net. [(how far short (mm), what)], the most first; [] where it breaks none"""
    from check_drc import segment_pad_gap
    clr0 = rules['clearance']
    pair_ = getattr(R, '_pair_clr', None)
    dr = board_rules(pcb)

    def clr_of(n2):
        """the clearance `net`'s copper keeps from n2's: the run's, or the pair's where the array keeps a table of
        them -- the clearance the step lays and grades the field at"""
        return max(clr0, pair_(net, n2)) if pair_ is not None else clr0
    nm = lambda n_: pcb.nets[n_].name if n_ in pcb.nets else str(n_)      # noqa: E731
    pts = [q for A, B, _w, _L in segs for q in (A, B)] + [(x, y) for x, y, _s, _d in own_vias]
    if not pts:
        return []
    reach = 2.0
    x0, x1 = min(q[0] for q in pts) - reach, max(q[0] for q in pts) + reach
    y0, y1 = min(q[1] for q in pts) - reach, max(q[1] for q in pts) + reach
    near = lambda x, y: x0 <= x <= x1 and y0 <= y <= y1     # noqa: E731
    o_t = [(tuple(t['start']), tuple(t['end']), t['width'], t['layer'], t['net_id']) for t in tracks
           if t['net_id'] != net and (near(*t['start']) or near(*t['end']))] \
        + [((s_.start_x, s_.start_y), (s_.end_x, s_.end_y), s_.width, s_.layer, s_.net_id) for s_ in pcb.segments
           if s_.net_id != net and (near(s_.start_x, s_.start_y) or near(s_.end_x, s_.end_y))]
    o_v = [(v['x'], v['y'], v['size'], v['net_id']) for v in vias if v['net_id'] != net and near(v['x'], v['y'])] \
        + [(v.x, v.y, v.size, v.net_id) for v in pcb.vias if v.net_id != net and near(v.x, v.y)]
    pads_ = {}
    for L_, ps_ in R._on.items():
        for p in ps_:
            if not (p.net_id and p.net_id == net) and near(p.global_x, p.global_y):
                pads_.setdefault(id(p), (p, set()))[1].add(L_)
    out = []

    def pad_gap(p, A, B, w):
        """(how far short, what) of a piece A-B `w` wide by pad p, or None"""
        clr = clr_of(p.net_id)
        more = R._pad_more(p, clr)
        if seg_dist((p.global_x, p.global_y), A, B) - RE.pad_reach(p) - w / 2 >= clr + more:
            return None
        if p.pad_type == 'np_thru_hole':
            hx_ = p.global_x if getattr(p, 'hole_x', None) is None else p.hole_x
            hy_ = p.global_y if getattr(p, 'hole_y', None) is None else p.hole_y
            g_ = seg_dist((hx_, hy_), A, B) - p.drill / 2 - w / 2
            return (clr - g_, f'clearance {clr:.3f} mm to the hole of {p.component_ref}.{p.pad_number}') \
                if g_ < clr - 1e-6 else None
        g_ = segment_pad_gap(A[0], A[1], B[0], B[1], p) - w / 2
        if g_ < clr + more - 1e-6:
            return (clr + more - g_, f'clearance {clr + more:.3f} mm to pad {p.component_ref}.{p.pad_number} '
                                     f'({nm(p.net_id)})')
        return None
    for A, B, w, L in segs:
        if dr is not None:
            w2 = dr.clamp_track_width(net, L, w)
            if abs(w2 - w) > 1e-6:
                out.append((abs(w2 - w), f'its track {w:.3f} mm wide on {L}, outside the width its rule sets its net '
                                         f'there ({w2:.3f} mm)'))
        for p, on_ in pads_.values():
            if L in on_:
                g_ = pad_gap(p, A, B, w)
                if g_ is not None:
                    out.append(g_)
        for a2, b2, w2, L2, n2 in o_t:
            if L2 == L:
                g_, c_ = seg_gap(A, B, a2, b2) - w / 2 - w2 / 2, clr_of(n2)
                if g_ < c_ - 1e-6:
                    out.append((c_ - g_, f'clearance {c_:.3f} mm to a track of net {nm(n2)} on {L}'))
        for x2, y2, s2, n2 in o_v:
            g_, c_ = seg_dist((x2, y2), A, B) - s2 / 2 - w / 2, clr_of(n2)
            if g_ < c_ - 1e-6:
                out.append((c_ - g_, f'clearance {c_:.3f} mm to a via of net {nm(n2)} at ({x2:.2f}, {y2:.2f})'))
    for x, y, size, drill in own_vias:
        if dr is not None:
            fl_ = dr.via_floors(net)
            for k_, v_, what_ in (('via_diameter', size, 'diameter'), ('via_drill', drill, 'drill'),
                                  ('annular', (size - drill) / 2, 'annular ring')):
                if k_ in fl_ and v_ < fl_[k_] - 1e-6:
                    out.append((fl_[k_] - v_, f'its via\'s {what_} {v_:.3f} mm, below its rule\'s {fl_[k_]:.3f} mm'))
        for p, _on in pads_.values():
            g_ = pad_gap(p, (x, y), (x, y), size)
            if g_ is not None:
                out.append((g_[0], f'its via: {g_[1]}'))
        for a2, b2, w2, L2, n2 in o_t:
            g_, c_ = seg_dist((x, y), a2, b2) - size / 2 - w2 / 2, clr_of(n2)
            if g_ < c_ - 1e-6:
                out.append((c_ - g_, f'its via: clearance {c_:.3f} mm to a track of net {nm(n2)} on {L2}'))
        for x2, y2, s2, n2 in o_v:
            g_, c_ = math.hypot(x2 - x, y2 - y) - size / 2 - s2 / 2, clr_of(n2)
            if g_ < c_ - 1e-6:
                out.append((c_ - g_, f'its via: clearance {c_:.3f} mm to a via of net {nm(n2)} at ({x2:.2f}, {y2:.2f})'))
    return sorted(out, key=lambda o_: -o_[0])


def set_aside_drops(R):
    """THE DROPS PREPARE PLANNED (R.dropped, R.drop_plans) SET ASIDE, the array as without them: R.planned_drops
    the plans, R.lanes_asked {name: its ball's lane of its own, or None} the lanes judge_lanes is to judge; R.dropped
    and R.drop_plans emptied, so the field is drawn as without the drops. True where any was planned"""
    planned = [p_ for p_ in getattr(R, 'drop_plans', None) or () if 'item' in p_]
    R.planned_drops, R.lanes_asked = None, {}
    if not planned or getattr(R, 'drop_laid', None):
        return False
    key_of = {b_: k_ for k_, b_ in (getattr(R, 'cutout', None) or {}).items()}
    R.planned_drops = planned
    R.lanes_asked = {p_['name']: key_of.get(p_['item'][1]) for p_ in planned}
    R.dropped, R.drop_plans = {}, []
    return True


def judge_lanes(R, pcb, rules, tracks, vias):
    """EACH BALL R.lanes_asked NAMES ({name: its lane of its own, or None}: set_aside_drops), THAT LANE AS DRAWN, judged
    as the step's grade judges it (drawn_breach) against every other net's copper drawn with it -- `tracks` (as
    written, as_written) and `vias`, lattice_group's lay(), the lane's own copper among them where R.lane_drawn says
    ({lane: (its first track, past its last, its first via, past its last)}). Sets R.lane_broken {name: (how far
    short (mm), what)}: a lane that breaks a rule, or none laid at all; a lane the supply plan made needless (its ball
    served, nothing drawn) breaks nothing"""
    R.lane_broken = {}
    for name, key in sorted((getattr(R, 'lanes_asked', None) or {}).items()):
        if key is None or key not in R.routes:
            R.lane_broken[name] = (float('inf'), 'no lane of its own laid')
            continue
        at = (getattr(R, 'lane_drawn', None) or {}).get(key)
        if at is None:
            continue
        n0, n1, v0, v1 = at
        got = drawn_breach(R, pcb, rules, R.others[key][0],
                           [(tuple(t['start']), tuple(t['end']), t['width'], t['layer']) for t in tracks[n0:n1]],
                           [(v['x'], v['y'], v['size'], v['drill']) for v in vias[v0:v1]],
                           tracks[:n0] + tracks[n1:], vias[:v0] + vias[v1:])
        if got:
            R.lane_broken[name] = got[0]
    return R.lane_broken


def drops_where_broken(R):
    """THE DROPS SET ASIDE (set_aside_drops) PUT BACK ONLY FOR THE BALLS WHOSE OWN LANE BREAKS A RULE (R.lane_broken,
    judge_lanes): R.drop_plans and R.dropped those plans alone, the rest given up -- each such ball keeps its own lane,
    whatever place its drop would have. ({name: (how far short, what)} the balls given back their drop, [the names
    whose own lane is legal])"""
    planned = getattr(R, 'planned_drops', None) or []
    broken = {p_['name']: R.lane_broken[p_['name']] for p_ in planned if p_['name'] in (getattr(R, 'lane_broken', None) or {})}
    R.drop_plans = [p_ for p_ in planned if p_['name'] in broken]
    R.dropped = {b_: i_ for i_, p_ in enumerate(R.drop_plans) for b_ in p_['grp']}
    R.planned_drops, R.lanes_asked = None, {}
    return broken, [p_['name'] for p_ in planned if p_['name'] not in broken]


def drop_drawn_short(R, pcb, rules, d, tracks, vias):
    """drop `d` (a drop_plan) MEASURED AS DRAWN against every other net's copper drawn with it -- `tracks` and `vias`
    (lattice_group's lay(): the lanes, the supply copper, the other drops) and the board's -- by the step's grade
    (drawn_breach): [(how far short, what)] where it breaks a rule"""
    xy = d.get('drawn_now') or d.get('drawn') or {}
    segs = [(xy.get(a) or R.xy(a), xy.get(b) or R.xy(b), d['wr'], R.pad_layer) for a, b in d['tracks']]
    V = R.xy(d['via'])
    return drawn_breach(R, pcb, rules, d['net'], segs, [(V[0], V[1], rules['via_size'], rules['via_drill'])],
                        tracks, vias)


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


def serve(R, again=None):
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

    `again` (a plan as returned here, the sites `bar`, the plans `no`): A FEW VIAS MOVED, THE REST AS PLANNED --
    that plan with no via on `bar`: every other ball keeps the via, the stub or the strap it had, the lanes stand
    as they stand, and each ball whose via stood on one of `bar` (a via balls of one net share: each of them) is
    given a place by the tests above, where its copper adds the least: on a via a ball of its net keeps beside it;
    else by a strap to a ball of its net beside it that keeps its copper; else a via of its own on a free site, one
    with no lane's track beside it before one a lane's track is drawn a hair off; else in its pad; else -- under an
    array whose every site holds a via -- ON THE SITE OF ANOTHER BALL'S VIA, that ball given a place the same way
    in turn (at most MOVE_ROOM of them): the fewest so moved first. On no site of `bar`; and not as one of `no`
    ({the frozen (ball, place) pairs of a plan given before}: the next is given). So a drop still stands on its
    plane, or its ball hangs on a via of its net that does, and an escape still stands beside its ball.
    ONLY WHEN NO SUCH PLAN IS LEFT, a ball of the array's outer row on a net with no pour may be left NO VIA (its
    place None): its pad stands at the edge and its own layer straight off it, clear of every lane and via, is its
    way out. Where a pocket of the array holds a via on every site it has, or an outer ball's via closes at each of
    its places the one gap the ball behind it leaves by, no via moved frees a ball and one fewer does. Never a
    poured net's ball, whose via is its join, nor one another ball hangs on.
    Returns the plan and {ball: (how, its place)} of the balls so moved -- or None where there is none."""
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

    def strap(b, a_, c_):
        """the points of a strap from ball b toward (a_, c_): between it and the next ball"""
        return [(b[0] + t_ * a_, b[1] + t_ * c_) for t_ in range(1, 2 * m)]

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
                pts_ = strap(b, a_, c_)
                if any(q_ not in free0 or occ_pl.get(q_) is not None or q_ in vias_l or q_ in vnet for q_ in pts_):
                    continue
                if fine:
                    if any((q_[0] + x_, q_[1] + y_) in vias_l or (q_[0] + x_, q_[1] + y_) in vnet
                           for q_ in pts_ for x_, y_ in near_tv(R, pl, q_)):
                        continue
                else:
                    mid = pts_[0]
                    q1, q2 = (mid[0] + c_, mid[1] + a_), (mid[0] - c_, mid[1] - a_)
                    if tight and (q1 in vias_l or q1 in vnet) and (q2 in vias_l or q2 in vnet):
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
    if again is not None:
        plan, bar, no = again
        bar = set(bar)
        gone = {s for s in bar if s in plan[0]}
        first = sorted(b for b, t in plan[1].items() if t in gone)
        vnet.update((s, n) for s, n in plan[0].items() if s not in gone)
        own.update((b, t) for b, t in plan[1].items() if t not in gone)
        hangs = lambda b, t: abs(t[0] - b[0]) > m or abs(t[1] - b[1]) > m       # noqa: E731  (a strap, no via)
        for b, t in own.items():
            if hangs(b, t):
                for q_ in strap(b, (t[0] - b[0]) // (2 * m), (t[1] - b[1]) // (2 * m)):
                    mids[q_] = b
        how, left_ = {}, set()      # (the balls given a place; the sites a via was moved off in turn)

        def keeps(b):
            """ball b's copper reaches a via as planned: its own, or by its straps one of a ball that has one"""
            seen = set()
            while b in own and b not in seen:
                seen.add(b)
                if not hangs(b, own[b]):
                    return True
                b = own[b]
            return False

        def beside(s):
            """a lane's track a step beside site s: a via there draws it a hair off (lattice_group's field)"""
            return any(o.get((s[0] + a_, s[1] + c_)) is not None for o in occ.values() for a_, c_ in ORTH)

        def fits(s, b, net):
            """a via of ball b on the empty site s, by the tests of site_for -- a site its via was moved off kept
            for that ball no longer"""
            return valid(s, net) and okp(s, b, net) and (s in left_ or match.get(s, (net,))[0] == net) \
                and free(s) and spaced(s) and not closes(s)

        def place(b, room):
            """ball b given a place, each in turn, the plan holding it while it is held: (how many other balls'
            vias were moved for it, at most `room`)"""
            net = sup[b]
            sites = [s for s in sites_of(R, b) if s not in bar]
            for s in sites:
                if vnet.get(s) == net and okp(s, b, net):
                    own[b], how[b] = s, ('a via of its net beside it', s)
                    yield 0
                    del own[b], how[b]
            for a_, c_ in ORTH:
                nb = (b[0] + 2 * m * a_, b[1] + 2 * m * c_)
                if sup.get(nb) != net or not keeps(nb):
                    continue
                pts_ = strap(b, a_, c_)
                if any(q_ not in free0 or occ_pl.get(q_) is not None or q_ in vias_l or q_ in vnet for q_ in pts_):
                    continue
                if fine:
                    if any((q_[0] + x_, q_[1] + y_) in vias_l or (q_[0] + x_, q_[1] + y_) in vnet
                           for q_ in pts_ for x_, y_ in near_tv(R, pl, q_)):
                        continue
                else:
                    mid = pts_[0]
                    q1, q2 = (mid[0] + c_, mid[1] + a_), (mid[0] - c_, mid[1] - a_)
                    if tight and (q1 in vias_l or q1 in vnet) and (q2 in vias_l or q2 in vnet):
                        continue
                own[b], how[b] = nb, ('a strap to a ball of its net', nb)
                for q_ in pts_:
                    mids[q_] = b
                yield 0
                for q_ in pts_:
                    del mids[q_]
                del own[b], how[b]
            for s in sorted((s for s in sites if s not in vnet and fits(s, b, net)), key=beside):
                vnet[s], own[b], how[b] = net, s, ('a via on a free site', s)
                yield 0
                del vnet[s], own[b], how[b]
            if b in inpad and b not in vnet and valid(b, net) and okp(b, b, net) and match.get(b, (net,))[0] == net \
                    and free(b) and spaced(b):
                vnet[b], own[b], how[b] = net, b, ('a via in its pad', b)
                yield 0
                del vnet[b], own[b], how[b]
            # (...the site of another ball's via, that ball -- each ball on it -- given a place in turn)
            for s in (sites if room > 0 else ()):
                n2 = vnet.get(s)
                if n2 is None or n2 == net or s in left_:
                    continue
                users = sorted(u for u, t in own.items() if t == s)
                if not users or len(users) > room or any(u in how for u in users):
                    continue
                del vnet[s]
                for u in users:
                    del own[u]
                left_.add(s)
                if fits(s, b, net):
                    vnet[s], own[b], how[b] = net, s, ('the site of a via moved in turn', s)
                    for used in place_all(users, room - len(users)):
                        yield len(users) + used
                    del own[b], how[b]
                left_.discard(s)
                vnet[s] = n2
                for u in users:
                    own[u] = s
            # (...and, no plan with a via for every ball left: an outer ball's own layer, straight off the edge)
            if bare[0] and off_edge(b):
                how[b] = ('no via, its own layer straight off the edge', None)
                yield 0
                del how[b]

        def off_edge(b):
            """ball b may stand with no via: it is of the array's outer row, no pour is its net's and no ball hangs
            on it, and its own layer straight off the edge -- each point from it to the lattice's rim -- carries no
            lane's track and no via"""
            if sup[b] in R.plane_nets or any(t == b for t in own.values()):
                return False
            for a_, c_, at_ in ((-1, 0, b[0] == 2 * m), (1, 0, b[0] == R.ni - 1 - 2 * m),
                                (0, -1, b[1] == 2 * m), (0, 1, b[1] == R.nj - 1 - 2 * m)):
                if at_ and all(q_ in free0 and occ_pl.get(q_) is None and q_ not in vias_l and q_ not in vnet
                               for q_ in ((b[0] + t_ * a_, b[1] + t_ * c_) for t_ in range(1, 2 * m + 1))):
                    return True
            return False

        def place_all(balls, room):
            if not balls:
                yield 0
                return
            for used in place(balls[0], room):
                for more in place_all(balls[1:], room - used):
                    yield used + more
        # (the fewest vias moved in turn first; each plan given once; a ball left no via only when none else is left)
        bare = [False]
        for bare[0] in (False, True):
            for room in range(MOVE_ROOM + 1):
                for used in place_all(first, room):
                    if used == room and frozenset((b, t) for b, (_w, t) in how.items()) not in no:
                        return (dict(vnet), dict(own), sorted(b for b in sup if b not in own)), dict(how)
        return None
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
        pts_ = strap(b, (t[0] - b[0]) // (2 * m), (t[1] - b[1]) // (2 * m))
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
    return set(R.lat.unserved(R.ver, R.occ, R.vias, R.resv.match))


# AN ARRAY'S ROUTES HAVE A VERSION (R.ver): a number no other set of routes of any array has had in this process -- a
# new one at each lane put or taken off, and a state gone back to (restore) has the one it had. What is read off the
# routes alone (the lanes' exits, the faces' counts) is read once a version.
_VER = itertools.count(1)
_HERE = object()        # (this process: a state read in another -- a start's, handed over -- is new here)


def state(R):
    """the array's whole state, to go back to (restore) -- and the pairs it leaves coupled"""
    return (dict(R.routes), {L: dict(o) for L, o in R.occ.items()}, dict(R.vias), dict(R.resv.match), (_HERE, R.ver),
            dict(R.coupled))


def restore(R, sn):
    """the array as it stood at `sn` -- exactly: every lane, every point, every kept site"""
    R.routes, R.occ, R.vias, R.resv.match = dict(sn[0]), {L: dict(o) for L, o in sn[1].items()}, dict(sn[2]), dict(sn[3])
    R.ver = sn[4][1] if (len(sn) > 4 and sn[4][0] is _HERE) else next(_VER)
    if len(sn) > 5:
        R.coupled = dict(sn[5])
    R.lat.back(R.ver)


CLEAR_REACH = 2         # (carry_over: a route this many lattice steps from a place now kept is taken off)
CARRIED = [None]        # (a round laid again where it walls: whether carrying the field over changed anything)


def carry_over(R, sn, ban, mate=None):
    """(A ROUND LAID AGAIN WHERE IT WALLS) the array, prepared with more kept (a walled pad's own via's places) or ruled
    out (`ban` {(x, y): net}), given the state `sn` a round before laid with less: that state put on it, the kept sites it
    matched carried where they are still the items' own; every route -- a lane, another net's way -- with a point or a
    via within CLEAR_REACH steps of the places of an item the array now keeps and that state does not match, and every
    via of another net on a point `ban` rules out, taken off -- a pair's leg with its mate (`mate` {route's name: its
    mate's}): laid again alone, a leg goes where it can and the pair is left apart; those items matched again.
    Returns (the items new, the
    names of the routes taken off, the items new still unmatched) -- the caller lays the routes taken off again"""
    want = set(R.resv.match.values())        # (the items the array as prepared matches)
    restore(R, sn)
    R.resv.match = {s_: it_ for s_, it_ in R.resv.match.items() if it_ in R.resv.items and s_ in R.resv.items[it_]}
    have = set(R.resv.match.values())
    new = sorted((it_ for it_ in want if it_ not in have), key=str)
    sites = {s_ for it_ in new for s_ in R.resv.items[it_]}
    gone = set()
    for nm_, r_ in list(R.routes.items()):
        pts_ = [p_ for _L, p_ in r_['pts']] + ([r_['via']] if r_['via'] is not None else [])
        hit_ = any(max(abs(p_[0] - s_[0]), abs(p_[1] - s_[1])) <= CLEAR_REACH * R.m for p_ in pts_ for s_ in sites)
        if not hit_ and r_['via'] is not None and ban:
            # (a point ruled out is a via as drawn, which may stand a hair off its site: within a tenth of a millimetre)
            net_ = R.others[nm_][0] if nm_ in R.others else None
            x_, y_ = R.xy(r_['via'])
            hit_ = any(math.hypot(x_ - bx_, y_ - by_) < 0.1 and bn_ != net_ for (bx_, by_), bn_ in ban.items())
        if hit_:
            rip(R, nm_)
            gone.add(nm_)
    for nm_ in list(gone):
        m_ = (mate or {}).get(nm_)
        if m_ is not None and m_ in R.routes:
            rip(R, m_)
            gone.add(m_)
    for it_ in new:
        rematch(R, it_)
    matched = set(R.resv.match.values())
    return new, gone, [it_ for it_ in new if it_ not in matched]


def rematch(R, it):
    """AN ITEM GIVEN A KEPT SITE ON THE LATTICE AS IT STANDS (carry_over: its site of the round before is no longer
    its own): one of its sites no lane's copper keeps a via off, THE FEWEST OTHER ITEMS MOVED FIRST -- each moved
    in turn to another site of its own, MOVE_ROOM of them at most -- and ONLY SO THAT EVERY SUPPLY BALL KEEPS ITS
    COPPER (unserved, against what the bare array itself cuts off: the gate every other change passes, settle).
    True where it has one; else the kept sites as they were and False.
    Matched by the first chain of moves that ends on a free site, whatever it did to the balls (Resv.aug), an item
    whose own pad was free took a neighbour's site and nine more were moved in turn: two of them to places a via's
    spacing apart, where the supply's plan can stand one via only -- a ball was left no copper, and the field laid
    with it"""
    match, items = R.resv.match, R.resv.items

    def place(i_, more, seen):
        # (each way of giving i_ a site: a free one, or -- `more` moves left -- one whose item moves on in turn)
        for s_ in items[i_]:
            if s_ in seen or taken(R, s_):
                continue
            j_ = match.get(s_)
            if j_ is None:
                match[s_] = i_
                yield
                del match[s_]
            elif more:
                match[s_] = i_
                yield from place(j_, more - 1, seen | {s_})
                match[s_] = j_
    for more in range(MOVE_ROOM + 1):
        for _ in place(it, more, frozenset()):
            if not unserved(R) - R.un0:
                return True
    return False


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
        for L, p in r['pts'][1:] + diag_shadow(R, r['pts']):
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


def supply_copper(R, rules, plan=None):
    """the supply balls' copper as planned (serve; or `plan`, serve's with a few vias moved: its `again`), drawn --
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
            tracks.append({'start': st_[0], 'end': st_[1], 'width': rules['fan_track'], 'layer': pl, 'net_id': R.sup[b]})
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
        a_, c_ = (t[0] - b[0]) // (2 * R.m), (t[1] - b[1]) // (2 * R.m)
        mid = (b[0] + R.m * a_, b[1] + R.m * c_)
        side = [q_ for q_ in ((mid[0] + c_, mid[1] + a_), (mid[0] - c_, mid[1] - a_)) if q_ in R.vias]
        for t_ in range(1, 2 * R.m):
            R.occ[pl][(b[0] + t_ * a_, b[1] + t_ * c_)] = mark(net)
        pa, pb, pm = R.xy(b), R.xy(t), R.xy(mid)
        dl = via_off(rules, R.hy if a_ else R.hx, R.hx if a_ else R.hy)[0]
        if R.tight and side and dl > 0:
            vq = R.xy(side[0])
            n_ = math.hypot(pm[0] - vq[0], pm[1] - vq[1]) or 1.0
            pm2 = (pm[0] + dl * (pm[0] - vq[0]) / n_, pm[1] + dl * (pm[1] - vq[1]) / n_)
            tracks.append({'start': tuple(pa), 'end': pm2, 'width': rules['fan_track'], 'layer': pl, 'net_id': net})
            tracks.append({'start': pm2, 'end': tuple(pb), 'width': rules['fan_track'], 'layer': pl, 'net_id': net})
        else:
            tracks.append({'start': tuple(pa), 'end': tuple(pb), 'width': rules['fan_track'], 'layer': pl, 'net_id': net})
    # (the hung balls' straps, as prepare planned them -- hang: each ball to ball, at the width planned)
    for a, t, net, w in R.hung_straps:
        n_ = max(abs(t[0] - a[0]), abs(t[1] - a[1]))
        for t_ in range(1, n_):
            R.occ[pl][(a[0] + t_ * (t[0] - a[0]) // n_, a[1] + t_ * (t[1] - a[1]) // n_)] = mark(net)
        tracks.append({'start': tuple(R.xy(a)), 'end': tuple(R.xy(t)), 'width': w, 'layer': pl, 'net_id': net})
    R.ver = next(_VER)          # (the vias and straps marked above: the state is no longer the lanes' alone)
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
    aloud, with each ball the bare array itself cuts off named apart from one the lanes cost its copper -- and from
    an outer ball the plan left no via, its own layer straight off the edge its way out (R.no_via: serve's `again`)"""
    from shapely.geometry import Point, Polygon
    pads, bare, out_, edge_ = [], set(), set(), set()
    tracks = list(tracks)
    for R in Rs:
        num = {R.ball[p.pad_number]: p for p in R.pads}
        # (...and the balls hung on a diagonal strap, hang: joined through the ball they hang on; and the balls joined by
        # pour on the pads' layer, pour_joined: a join zone joins every pad of its net inside its outline, read here as
        # copper from each such pad to the next; and the balls dropped to a via on their pour, drop: through the copper
        # drawn for it, its neck of pour read as tracks by the caller)
        net_of = {R.ball[p.pad_number]: p.net_id for p in R.pads}
        for z in R.joins:
            P = Polygon(z.polygon).buffer(0)
            ins = [(p.global_x, p.global_y) for p in R.pads if p.net_id == z.net_id and P.contains(Point(p.global_x, p.global_y))]
            tracks += [{'start': a, 'end': b, 'width': 0.0, 'layer': R.pad_layer, 'net_id': z.net_id} for a, b in zip(ins, ins[1:])]
        for b, net in sorted(list(R.sup.items()) + [(b_, net_of[b_]) for b_ in list(R.hung) + list(R.pour_joined)
                                                    + list(getattr(R, 'dropped', None) or ())]):
            if OTHERS_VIA or net in R.plane_nets:
                p = num[b]
                pads.append((R.ref, p.pad_number, p.global_x, p.global_y, min(p.size_x, p.size_y) / 2, R.pad_layer, net))
                if b in R.un0:
                    bare.add((R.ref, p.pad_number))
                if b in (getattr(R, 'cutout_drawn', None) or ()):
                    out_.add((R.ref, p.pad_number))
                if b in (getattr(R, 'no_via', None) or ()):
                    edge_.add((R.ref, p.pad_number))
    not_j = joined(pads, tracks, vias)
    lost_ = [x for x in not_j if x not in bare and x not in edge_]
    off_ = [x for x in not_j if x in edge_ and x not in bare]
    print(f'  {"EVERY OTHER BALL" if OTHERS_VIA else "SUPPLY BALLS"} READ BACK OFF THE DRAWN COPPER: {len(pads) - len(not_j)} of {len(pads)} joined to a via; not joined {len(not_j)}: '
          f'{len(not_j) - len(lost_) - len(off_)} the bare array cuts off {[f"{r_}.{n_}" for r_, n_ in not_j if (r_, n_) in bare][:8]} '
          f'({sum(1 for x in not_j if x in out_)} with their way out of the array drawn), '
          + (f'{len(off_)} of the outer row left their own layer straight off the edge {[f"{r_}.{n_}" for r_, n_ in off_][:8]}, ' if off_ else '')
          + f'{len(lost_)} LOST TO THE LANES {[f"{r_}.{n_}" for r_, n_ in lost_][:12]}', flush=True)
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


COUPLE = True       # a diff pair whose balls stand either side of a gap that holds it leaves the array coupled
UNCOUPLED_MM = 3.0  # a pair's legs may run apart, single-ended, this far (a pair runs coupled but for a short leg)


def depth_mm(R, b):
    """how far ball b stands inside its array: to the nearest face of the box of the array's balls grown by half a
    pitch -- the least a leg leaving it single-ended runs inside the array"""
    bb = getattr(R, '_ballbox', None)
    if bb is None:
        xs = [R.xy(v)[0] for v in R.ball.values()]
        ys = [R.xy(v)[1] for v in R.ball.values()]
        bb = R._ballbox = (min(xs) - R.hx, min(ys) - R.hy, max(xs) + R.hx, max(ys) + R.hy)
    x, y = R.xy(b)
    return min(x - bb[0], bb[2] - x, y - bb[1], bb[3] - y)


def apart_mm(R, r, o):
    """how far leg r runs UNCOUPLED inside its array (the box depth_mm reads), mm: its track, read every 10 um, where
    its mate's (o) on that layer stands other than the pair's own pitch from it (lattice_array.fine_rules), +-10 um"""
    depth_mm(R, (0, 0))
    x0, y0, x1, y1 = R._ballbox
    sp = RE.fine_rules(R.rules)[2]

    def segs(q):
        return [(La, R.xy(a), R.xy(b)) for (La, a), (Lb, b) in zip(q['pts'], q['pts'][1:]) if La == Lb]

    def dseg(x, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x[0] - a[0]) * dx + (x[1] - a[1]) * dy) / L2))
        return math.hypot(x[0] - a[0] - t * dx, x[1] - a[1] - t * dy)
    mine, theirs, out = segs(r), segs(o), 0.0
    for L, a, b in mine:
        ln = math.hypot(b[0] - a[0], b[1] - a[1])
        n_ = max(1, int(ln / 0.01))
        for k in range(n_):
            t = (k + 0.5) / n_
            x = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            if x0 <= x[0] <= x1 and y0 <= x[1] <= y1 \
                    and abs(min((dseg(x, c, e) for L2, c, e in theirs if L2 == L), default=1e9) - sp) > 0.01:
                out += ln / n_
    return out


def couple_layers(R, bp, bn, inner, apart=False):
    """the layers but the pads' a pair (balls bp, bn) may start coupled on, between two vias of its own: none where
    its balls stand within UNCOUPLED_MM of the array's edge -- its legs leave single-ended, short, with no two vias --
    unless its legs, laid alone, ran UNCOUPLED_MM or more (`apart`)"""
    return list(inner) if apart or min(depth_mm(R, bp), depth_mm(R, bn)) >= UNCOUPLED_MM else []


def couple_starts(R, bp, bn, pl, inner):
    """THE PLACES A PAIR MAY START COUPLED, balls bp (its P leg's) and bn: [(layer, middle, n, head P, head N, via P,
    via N)] -- the legs first standing at middle + n (P) and middle - n (N), on the two lines of one gap of the array
    that holds the pair at its own pitch (Array.gaps, a gap marked so: its lines a pair's legs apart either side of
    the gap's middle):
    between its two balls on the pads' layer where they stand either side of such a gap ('mid'), else between two
    vias of theirs on another layer ('ball': a via beside each ball on the diagonal, the two vias either side of the
    gap); a head the points of a leg before it (the ball's, the via's). Or ([], the rule that keeps the pair from
    it)"""
    m = R.m
    if m < 2:
        return [], 'no gap of the array holds two tracks with a grid step to spare'
    holds = {ax: g[0] for ax, g in R.gaps.items() if g and g[4]}
    if not holds:
        return [], 'no gap of the array holds the pair at its own pitch with a grid step to spare'
    sgn = lambda v: (v > 0) - (v < 0)       # noqa: E731
    out = []
    d = (bn[0] - bp[0], bn[1] - bp[1])
    for ax in (0, 1):
        if holds.get(ax) == 'mid' and d[1 - ax] == 0 and abs(d[ax]) == 2 * m:
            c = ((bp[0] + bn[0]) // 2, (bp[1] + bn[1]) // 2)
            n = (sgn(bp[0] - c[0]), sgn(bp[1] - c[1]))
            out.append((pl, c, n, [(pl, bp)], [(pl, bn)], None, None))
    if 'ball' in holds.values() and inner:
        diag = ((1, 1), (1, -1), (-1, 1), (-1, -1))
        for sx, sy in diag:
            vp = (bp[0] + sx * m, bp[1] + sy * m)
            hp = [(pl, (bp[0] + t * sx, bp[1] + t * sy)) for t in range(m + 1)]
            for tx, ty in diag:
                vn = (bn[0] + tx * m, bn[1] + ty * m)
                hn = [(pl, (bn[0] + t * tx, bn[1] + t * ty)) for t in range(m + 1)]
                dv = (vn[0] - vp[0], vn[1] - vp[1])
                for ax in (0, 1):
                    if holds.get(ax) == 'ball' and dv[1 - ax] == 0 and abs(dv[ax]) == 2 * m:
                        c = ((vp[0] + vn[0]) // 2, (vp[1] + vn[1]) // 2)
                        n = (sgn(vp[0] - c[0]), sgn(vp[1] - c[1]))
                        for L in inner:
                            out.append((L, c, n, hp + [(L, vp)], hn + [(L, vn)], vp, vn))
    if not out and 'ball' in holds.values() and not inner:
        return [], f'its legs leave single-ended, short: between two vias alone a gap holds it, and its balls stand within {UNCOUPLED_MM} mm of the array\'s edge'
    if not out:
        return [], f'its balls stand either side of no gap that holds it ({", ".join("xy"[a_] + ": " + str(g_) for a_, g_ in sorted(holds.items()))} gaps do)'
    return out, None


def couple(R, lp, ln, bp, bn, netp, netn, pl, inner, exit_p, exit_n):
    """A PAIR LEFT COUPLED: legs lp, ln (nets netp, netn) from balls bp, bn to the array's edge, from a start of
    couple_starts on, the two always on the two lines of one gap -- the pair's own pitch apart -- the path of their
    middle along the gaps' middles, turning only where two such middles cross (where the other axis's gaps hold the
    pair too, about the same middle): at a turn the inner leg turns where it stands and the outer goes round it, both
    on the lattice's lines. Each leg's point open to its track (R.free, R.cut), no other lane's track on it or too
    near it (R.near), no via too near; a via where nothing stands too near it (R.valid, R.vnear, R.near) and the two
    vias not too near each other; another net's way out in the way is moved (it looks for another). Priced as a lane
    is: the lattice's steps, the ring's, a via, a via off its ball's site of the pattern, a track on a place another
    ball's via wants, and each leg's exit (exit_p, exit_n). Returns ({leg: route}, the other nets' ways moved) or
    (None, why)"""
    starts, why = couple_starts(R, bp, bn, pl, inner)
    if not starts:
        return None, why
    m = R.m
    ni1, nj1 = R.ni - 1, R.nj - 1
    edge = lambda q: q[0] in (0, ni1) or q[1] in (0, nj1)       # noqa: E731
    inside = lambda q: 0 <= q[0] <= ni1 and 0 <= q[1] <= nj1    # noqa: E731
    match = R.resv.match
    nrm = lambda d: (-d[1], d[0])       # noqa: E731
    step, ring_ = R.step, RING / m
    # (where two gaps' middles cross, by axis: a 'mid' gap's middle stands halfway between two balls' lines, a
    # 'ball' gap's on a ball's line)
    mids = {ax: (m if g[0] == 'mid' else 0) for ax, g in R.gaps.items() if g and g[4]}

    def pt_cost(L, q, qprev, net, ov, mv):
        """leg point q on L stepped onto from qprev: None where it is not open to a pair's track (ov: the pair's
        other leg's via), else what it costs more; another net's way out on it or too near added to mv"""
        if not inside(q) or q not in R.free[L] or (qprev, q) in R.cut[L]:
            return None
        o = R.occ[L].get(q)
        if o is not None and o not in (lp, ln):
            if o[0] != '#':
                return None
            mv.add(o)
        o = R.vias.get(q)
        if o is not None:
            if o[0] != '#':
                return None
            mv.add(o)
        for a_, c_ in near_tt(R, q):
            o = R.occ[L].get((q[0] + a_, q[1] + c_))
            if o is not None and o not in (lp, ln):
                if o[0] != '#':
                    return None
                mv.add(o)
        for a_, c_ in near_tv(R, L, q):
            q2 = (q[0] + a_, q[1] + c_)
            if q2 == ov:
                return None
            o = R.vias.get(q2)
            if o is not None:
                if o[0] != '#':
                    return None
                mv.add(o)
        mt = match.get(q)
        return SITEC if mt is not None and mt[0] != net else 0.0

    def via_cost(s, net, ball, mv):
        """a via of net at s: None where it may not stand, else what it costs more"""
        if not inside(s) or not R.valid(s, net):
            return None
        for o in [R.vias.get(s)] + [R.occ[L].get(s) for L in R.occ] \
                + [R.vias.get((s[0] + a_, s[1] + c_)) for a_, c_ in R.vnear] \
                + [R.occ[L].get((s[0] + a_, s[1] + c_)) for L in R.occ for a_, c_ in near_tv(R, L, s)]:
            if o is not None and o not in (lp, ln):
                if o[0] != '#':
                    return None
                mv.add(o)
        return VIA + (PAT if s != pat_site(R, ball) else 0.0)

    # ---- the starts: each leg's head (ball, via) laid, and its first point on the gap's line
    hq, dist, prev, base = [], {}, {}, {}
    cnt = itertools.count()
    nope = collections.Counter()
    for L, c, n, hp, hn, vp, vn in starts:
        if vp is not None and (vn[0] - vp[0], vn[1] - vp[1]) in R.vnear:
            nope['its two vias too near each other'] += 1
            continue
        mv = set()
        cost = 0.0
        for head, v_, net, ball, ov in ((hp, vp, netp, bp, vn), (hn, vn, netn, bn, vp)):
            if cost is None:
                break
            if v_ is not None:
                x_ = via_cost(v_, net, ball, mv)
                if x_ is None:
                    nope['no via of its own beside a ball'] += 1
                    cost = None
                    break
                cost += x_ + step * 1.4 * m
                if (ball, v_) in R.cut[pl]:
                    nope['no room on the diagonal to its via'] += 1
                    cost = None
                    break
                for (L1, q1), (L2, q2) in zip(head[:-2], head[1:-1]):
                    if R.own.get(q2) == ball:
                        continue                # (in its own pad: the step's cut has it clear of the rest)
                    x_ = pt_cost(L2, q2, q1, net, ov, mv)
                    if x_ is None:
                        nope['no room on the diagonal to its via'] += 1
                        cost = None
                        break
                    cost += x_
                # (...and no other lane's track beside the diagonal nearer its track than its points stand: diag_shadow)
                for L2, q2 in diag_shadow(R, head) if cost is not None else ():
                    o = R.occ[L2].get(q2)
                    if o is not None and o not in (lp, ln):
                        if o[0] != '#':
                            nope['no room on the diagonal to its via'] += 1
                            cost = None
                            break
                        mv.add(o)
        if cost is None:
            continue
        d0 = (n[1], -n[0])
        for d in (d0, (-d0[0], -d0[1])):
            sig = 1 if nrm(d) == n else -1
            qp, qn = (c[0] + n[0], c[1] + n[1]), (c[0] - n[0], c[1] - n[1])
            mv2 = set(mv)
            xa = pt_cost(L, qp, hp[-1][1], netp, vn, mv2)
            xb = pt_cost(L, qn, hn[-1][1], netn, vp, mv2)
            if xa is None or xb is None:
                nope['no room beside its ' + ('vias' if vp is not None else 'balls') + ' for its legs'] += 1
                continue
            key = (L, c, d, sig)
            w = cost + xa + xb + 2 * step
            if w < dist.get(key, 1e18):
                dist[key] = w
                prev[key] = (None, [(L, qp)], [(L, qn)])
                base[key] = (hp, hn, vp, vn, frozenset(mv2))
                heapq.heappush(hq, (w, next(cnt), key))
    if not hq:
        return None, '; '.join(f'{k_} ({v_})' for k_, v_ in nope.items()) or 'no start'
    # ---- Dijkstra over (layer, the middle, the way it goes, P's side): legs at middle + sig * nrm(way) (P), - (N)
    best = None
    moved_at = {}
    while hq:
        dd, _n, key = heapq.heappop(hq)
        if dd > dist.get(key, 1e18) + 1e-12:
            continue
        if best is not None and dd >= best[0]:
            break
        L, c, d, sig = key
        root = key
        while prev[root][0] is not None:
            root = prev[root][0]
        hp, hn, vp, vn, _mv = base[root]
        n_ = nrm(d)
        legp, legn = (c[0] + sig * n_[0], c[1] + sig * n_[1]), (c[0] - sig * n_[0], c[1] - sig * n_[1])
        if edge(legp) and edge(legn) and edge(c):
            x_ = exit_p(L, legp) + exit_n(L, legn)
            if best is None or dd + x_ < best[0]:
                best = (dd + x_, key)
            continue
        dp = min(c[0], ni1 - c[0], c[1], nj1 - c[1])
        moves = []
        c2 = (c[0] + d[0], c[1] + d[1])
        rc = ring_ if (ring_ and dp <= 2 * m - 1 and min(c2[0], ni1 - c2[0], c2[1], nj1 - c2[1]) == dp) else 0.0
        moves.append(((c2, d), [(legp[0] + d[0], legp[1] + d[1])], [(legn[0] + d[0], legn[1] + d[1])], 2 * (step + rc)))
        # (a turn where two gaps' middles cross: the middle one on to the crossing, then one along the other way)
        tax = 0 if d[0] != 0 else 1             # (the axis it goes along: the crossing's line is the other axis's)
        if tax in mids and inside(c2) and (c2[tax] - mids[tax]) % (2 * m) == 0:
            for d2 in ((d[1], d[0]), (-d[1], -d[0])):
                # (the leg on d2's side turns where it stands; the other goes round: on, then across)
                c3 = (c2[0] + d2[0], c2[1] + d2[1])
                inner_p = (legp[0] - c[0], legp[1] - c[1]) == d2
                q0 = legn if inner_p else legp
                out_ = [(q0[0] + d[0], q0[1] + d[1]), (q0[0] + 2 * d[0], q0[1] + 2 * d[1]),
                        (q0[0] + 2 * d[0] + d2[0], q0[1] + 2 * d[1] + d2[1]),
                        (q0[0] + 2 * d[0] + 2 * d2[0], q0[1] + 2 * d[1] + 2 * d2[1])]
                moves.append(((c3, d2), [] if inner_p else out_, out_ if inner_p else [], 4 * step))
        for (cn, dn), ap, an, w in moves:
            if not inside(cn):
                continue
            mv = set()
            qa, qb, x_ = legp, legn, 0.0
            for q in ap:
                y_ = pt_cost(L, q, qa, netp, vn, mv)
                if y_ is None:
                    x_ = None
                    break
                x_, qa = x_ + y_, q
            if x_ is not None:
                for q in an:
                    y_ = pt_cost(L, q, qb, netn, vp, mv)
                    if y_ is None:
                        x_ = None
                        break
                    x_, qb = x_ + y_, q
            if x_ is None:
                continue
            nsig = sig if dn == d else (1 if (qa[0] - cn[0], qa[1] - cn[1]) == nrm(dn) else -1)
            k2 = (L, cn, dn, nsig)
            if dd + w + x_ < dist.get(k2, 1e18) - 1e-12:
                dist[k2] = dd + w + x_
                prev[k2] = (key, [(L, q) for q in ap], [(L, q) for q in an])
                moved_at[k2] = mv
                heapq.heappush(hq, (dd + w + x_, next(cnt), k2))
    if best is None:
        return None, 'no way out coupled from where it may start'
    key = best[1]
    segs, moved = [], set()
    while prev[key][0] is not None:
        segs.append(prev[key][1:])
        moved |= moved_at.get(key, set())
        key = prev[key][0]
    hp, hn, vp, vn, mv0 = base[key]
    moved |= mv0
    ptsp, ptsn = list(hp) + prev[key][1], list(hn) + prev[key][2]
    for ap, an in reversed(segs):
        ptsp += ap
        ptsn += an
    half = best[0] / 2
    return ({lp: {'cost': half, 'pts': ptsp, 'via': vp, 'exit': ptsp[-1]},
             ln: {'cost': half, 'pts': ptsn, 'via': vn, 'exit': ptsn[-1]}}, moved)


def run_takes(R, leg, L, holds=None):
    """whether lane `leg`'s end at array R can take layer L at its own via: its route has a via, and no point of its run
    past that via -- the run on its exit layer, which the lanes' route moves onto another layer with the via end
    (relayer.clashes) -- stands where another lane HOLDS L (`holds(lane, L)`: every lane on L there, where not given).
    A run lying over a lane held on L has no room for the change there: the two runs would lie on one another, and
    neither can leave"""
    r = R.routes.get(leg)
    if r is None or r['via'] is None:
        return False
    xl = r['exit'][0]
    if xl == L:
        return True
    occ = R.occ.get(L) or {}
    for L_, p in r['pts'][1:]:
        if L_ == xl:
            o = occ.get(p)
            if o is not None and o != leg and (holds is None or holds(o, L)):
                return False
    return True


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


def put(R, leg, r):
    sh = diag_shadow(R, r['pts'])
    for L, p in r['pts'][1:] + sh:
        R.occ[L][p] = leg
    if r['via'] is not None:
        R.vias[r['via']] = leg
    R.routes[leg] = r
    was = R.ver
    R.ver = next(_VER)
    R.lat.put(was, R.ver, leg, r['pts'] + sh, r['via'])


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
    (fanout_from_plan.plan_state's buses), largest first, the rest after them, a pair whole: the order the standard
    step's ladder gives a bus (make_bench.write_ladder). {net: place}"""
    import make_bench as _mb
    bs_ = sorted((list(b_) for b_ in st.get('buses') or ()), key=len, reverse=True)
    in_ = {n_ for b_ in bs_ for n_ in b_}
    lad = [n_ for rv_ in _mb.pairs_whole(bs_ + [[n_] for n_ in st['launch'] if n_ not in in_]) for n_ in rv_]
    return {n_: i_ for i_, n_ in enumerate(lad)}


def solve_pair(cap, Bp, rules, layers, passes=6, ban=None, start=0, laid=None, far=(), prev=None, walled_only=False):
    """ONE BUS BETWEEN TWO BALL ARRAYS: the bus of capture `cap` on the board `Bp` (parsed), its lanes LINED UP -- a
    lane's cost at an array is how far its place round it is from its place round the other, each in its array's own
    spread, so the lanes keep one order at both -- routed one at a time and again, in passes, until none moves; the
    lanes on the pads' layer at both ends chosen exactly first; the last repairs as the group's. The state is left in
    the two arrays, which are returned (the source's, the destination's): each lane's route under its name there.
    `ban` {(x, y): net}: the points no via of another net may stand on (a walled pad's lesson). `start`: the order the
    lanes are taken in -- 0 by name, 1 by their balls' place across the trunk at the source, 2 the same the other way,
    3 by their place at the destination, 4 by the capture's rivers. `laid` (the source's array's state, the
    destination's: state()): a search of this start made elsewhere on the same captures and board -- the two arrays are
    prepared as the search prepares them and that state put on them, nothing searched. `prev` (the same): the state a
    round before laid with less kept (`far`) or ruled out (`ban`) -- put on the arrays as prepared here, what stands on a
    place now kept or ruled out taken off (carry_over), and only that laid again, the passes over it alone. Returns (the
    source's array, the destination's, the state's worth: est())"""
    import pickle  # noqa: F401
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
    t0 = time.time()
    drefs = sorted({p.component_ref for p in st['dst_pad'].values()})
    if len(drefs) != 1:
        raise SystemExit(f'lattice: {st["sref"]}: {len(drefs)} destination parts -- one array each end only, here')

    def centre(ref):
        ps = pcb.footprints[ref].pads
        return ((min(p.global_x for p in ps) + max(p.global_x for p in ps)) / 2,
                (min(p.global_y for p in ps) + max(p.global_y for p in ps)) / 2)
    # (the capture's board carries the bus's own earlier copper inside the arrays: off, the balls as they come)
    import copy
    own = {st['byname'][l_][0] for l_ in st['src_pad'] if l_ in st['dst_pad']}
    n_own = (sum(1 for s_ in pcb.segments if s_.net_id in own), sum(1 for v_ in pcb.vias if v_.net_id in own))
    pcb = copy.copy(pcb)
    pcb.segments = [s_ for s_ in pcb.segments if s_.net_id not in own]
    pcb.vias = [v_ for v_ in pcb.vias if v_.net_id not in own]
    import pairs as _pairs
    # (a bus with diff pairs: its arrays' gaps hold a pair coupled where they can -- Array's gaps)
    two = any(pn_ in st['dst_pad'] and nn_ in st['dst_pad'] for pn_, nn_ in _pairs.members(list(st['launch']))[1].values())
    A = RE.Array(pcb, st['sref'], layers, rules, centre(drefs[0]), pairs=two)
    B = RE.Array(pcb, drefs[0], layers, rules, centre(st['sref']), pairs=two)
    # (the sites a walled pad's lesson names: a via there of that pad's own net alone)
    ban_pts = dict(ban or {})
    RE.leave_sites((A, B), ban_pts)
    legs = [l_ for l_ in st['src_pad'] if l_ in st['dst_pad']]
    pl = A.pad_layer
    zones = getattr(pcb, 'zones', []) or []
    plane_nets = {z.net_id for z in zones}
    # (the planes step's pours, read as the chain reads them: an INNER layer with a pour is a plane, kept off; a
    # pour on an outer layer is a fill round the routing there, and the layer is the lanes' as any other)
    cu_ = list(pcb.board_info.copper_layers)
    inner = [l_ for l_ in layers if l_ != pl and l_ not in {z.layer for z in zones if z.layer not in (cu_[0], cu_[-1])}]
    if not inner:
        inner = [l_ for l_ in layers if l_ != pl]       # (two layers: the poured one is the only other)
    elif PLANE:
        pour_ = [l_ for l_ in layers if l_ != pl and l_ not in inner]
        inner = inner + pour_
        A.dear = B.dear = {l_: PLANE for l_ in pour_}
    Rs = (A, B)
    pads = {l_: (st['src_pad'][l_], st['dst_pad'][l_]) for l_ in legs}
    nid = {l_: st['byname'][l_][0] for l_ in legs}
    bus_pads = {(Rs[k].ref, pads[l_][k].pad_number) for l_ in legs for k in (0, 1)}
    A.far_keep = B.far_keep = frozenset(far)       # (the pads beneath them the field walled in: prepare)
    prepare(A, pcb, layers, rules, bus_pads, plane_nets, 1.0)
    prepare(B, pcb, layers, rules, bus_pads, plane_nets, -1.0)
    pour_masks(A, pcb)
    pour_masks(B, pcb)
    WY = Ways(cap['env'], pcb, layers, pl, rules, {A.ref, B.ref}) if WAY else None

    def other_xy(l_, k):
        # (where lane l_'s other end stands: its exit there as laid, else its ball)
        r_ = Rs[1 - k].routes.get(l_)
        return Rs[1 - k].xy(r_['exit'][1]) if r_ is not None else (pads[l_][1 - k].global_x, pads[l_][1 - k].global_y)
    # (a rigid end -- on the pads' layer, no via -- with something between it and the lane's other end)
    wcost = lambda l_, k, L, p: WAY if WY and L == pl and WY.between(Rs[k].xy(p), other_xy(l_, k)) else 0.0
    wlev = lambda l_, k: bool(WY and l_ in Rs[k].routes and Rs[k].routes[l_]['exit'][0] == pl
                              and WY.between(Rs[k].xy(Rs[k].routes[l_]['exit'][1]), other_xy(l_, k)))

    def pair_hand(l_, k, p=None):
        """the hand of lane l_'s pair at array k as its two legs stand there -- l_'s own exit at p where given"""
        m2 = mate.get(l_)
        R = Rs[k]
        if m2 is None or m2 not in R.routes or (p is None and l_ not in R.routes):
            return 0
        mine_ = p if p is not None else R.routes[l_]['exit'][1]
        a_, b_ = (mine_, R.routes[m2]['exit'][1]) if l_ < m2 else (R.routes[m2]['exit'][1], mine_)
        return hand_sign(NRMV[R.face(mine_)], R.xy(a_), R.xy(b_), arriving=(k == 1))
    hcost = lambda l_, k, p: (FRONT2 if is_short(l_, k, p) else HANDS) if HANDS and pair_hand(l_, k, p) * pair_hand(l_, 1 - k) < 0 else 0.0

    # (the length every lane of the bus has for a change of layer: the gap between the two arrays' boxes, whatever
    # faces it leaves and arrives by -- a lane off a side face runs along that face to the gap and has the gap, no
    # more. Not its two exits' distance along the line between the arrays' centres: where they stand askew that reads a
    # lane across a narrow gap, its ends apart along the faces, as long enough)
    apart = box_gap(box_of(Rs[0]), box_of(Rs[1]))

    def is_short(l_, k, p=None):
        """lane l_ (out of array k, or leaving it at p) with less room between the two arrays than a change of layer
        asks"""
        if not SHORT or (p is None and l_ not in Rs[k].routes):
            return False
        return apart < short_len(rules, l_ in mate)
    # (the ends that want a via: a pad of the net on another part, not on the pads' layer and not drilled, beside
    # the ball)
    pull = set()
    if PULL:
        for l_ in legs:
            for k in (0, 1):
                R_ = Rs[k]
                (bx0, by0), (bx1, by1) = R_.xy((2 * R_.m, 2 * R_.m)), R_.xy((R_.ni - 1 - 2 * R_.m, R_.nj - 1 - 2 * R_.m))
                if any(q.net_id == nid[l_] and not q.drill and pl not in q.layers and '*.Cu' not in q.layers
                       and bx0 - R_.ptx <= q.global_x <= bx1 + R_.ptx and by0 - R_.pty <= q.global_y <= by1 + R_.pty
                       for ref_, fp_ in pcb.footprints.items() if ref_ not in (A.ref, B.ref) for q in fp_.pads):
                    pull.add((l_, k))
    RM = Rooms(pcb, rules, {A.ref, B.ref}) if CROWD else None
    if RM is not None and WY is not None:
        RM.keepouts(pl, WY.boxes)

    def crowd(k, but=None, plus=None):
        """what the faces of array k hold over their room, as the lanes stand -- lane `but` left out, an exit
        `plus` (layer, point) counted in: {(face, None or layer): lanes over}"""
        R = Rs[k]
        cnt = collections.Counter()
        for l_ in legs:
            r_ = R.routes.get(l_)
            if r_ is None or l_ == but:
                continue
            cnt[(R.face(r_['exit'][1]), None)] += 1
            cnt[(R.face(r_['exit'][1]), r_['exit'][0])] += 1
        if plus is not None:
            cnt[(R.face(plus[1]), None)] += 1
            cnt[(R.face(plus[1]), plus[0])] += 1
        return {key: n_ - RM.cap(R, key[0], key[1]) for key, n_ in cnt.items() if n_ > RM.cap(R, key[0], key[1])}
    FR = Fronts(cap['env'], pcb, own) if FRONT else None
    fskip = [FR.skip(st, k) for k in (0, 1)] if FR else None
    fcost = lambda l_, k, L, p: (0.0, FRONT, FRONT2)[FR.level(Rs[k], fskip[k], nid[l_], L, p)] if FR else 0.0
    flev = lambda l_, k: FR.level(Rs[k], fskip[k], nid[l_], *Rs[k].routes[l_]['exit']) if FR and l_ in Rs[k].routes else 0
    far_face = [min((('E', (1, 0)), ('W', (-1, 0)), ('N', (0, -1)), ('S', (0, 1))),
                    key=lambda fn: fn[1][0] * R.d[0] + fn[1][1] * R.d[1])[0] for R in Rs]
    _nm, prs = _pairs.members(list(st['launch']))
    mate = {}
    for pn, nn in prs.values():
        if pn in pads and nn in pads:
            mate[pn], mate[nn] = nn, pn
    nat = {l_: (A.off(pads[l_][0]), -B.off(pads[l_][1])) for l_ in legs}
    sig = [max(1e-6, (sum(v[k] ** 2 for v in nat.values()) / len(nat) - (sum(v[k] for v in nat.values()) / len(nat)) ** 2) ** 0.5)
           for k in (0, 1)]
    mean = [sum(v[k] for v in nat.values()) / len(nat) for k in (0, 1)]
    u_nat = {l_: tuple((nat[l_][k] - mean[k]) / sig[k] for k in (0, 1)) for l_ in legs}

    def end_of(l_, k):
        r = Rs[k].routes.get(l_)
        return None if r is None else (r['exit'][0], (Rs[k].t[r['exit'][1]] - mean[k]) / sig[k], 1 if r['via'] is not None else 0)

    def make_exit(leg, k):
        R, o = Rs[k], 1 - k
        eo = end_of(leg, o)
        tgt = eo[1] if eo else u_nat[leg][o]
        others = []
        for j in legs:
            if j == leg:
                continue
            ek, ej = end_of(j, k), end_of(j, o)
            if ek and ej and eo and (XPART or ej[0] == eo[0]):
                others.append((ek[0], ek[1], ej[1], ej[0], is_short(j, k)))
        short_at = {}           # (this lane too short for a change, by the place it would leave from)
        m_ = mate.get(leg)
        em = end_of(m_, k) if m_ else None
        tm = R.t[R.routes[m_]['exit'][1]] if em else None
        oth = [(R.t[r_['exit'][1]], outside(R, R.t[r_['exit'][1]], but=leg)) for l2, r_ in R.routes.items() if FENCE and l2[0] == '#' and not R.local.get(l2)]
        # (the pairs standing at this array: no other lane's end between a pair's two tips on their layer)
        gaps = []
        for pn_, nn_ in prs.values():
            if leg in (pn_, nn_) or pn_ not in R.routes or nn_ not in R.routes:
                continue
            ra, rb = R.routes[pn_]['exit'], R.routes[nn_]['exit']
            if ra[0] == rb[0]:
                gaps.append((ra[0], min(R.t[ra[1]], R.t[rb[1]]), max(R.t[ra[1]], R.t[rb[1]])))

        banned = ban.get((leg, k))
        wanted = want.get((leg, k))
        # (the lanes each face holds now, this one aside: what this lane pays for leaving by a face over its room)
        if RM is not None:
            cn_ = collections.Counter()
            for l2 in legs:
                r2 = R.routes.get(l2)
                if r2 is not None and l2 != leg:
                    cn_[(R.face(r2['exit'][1]), None)] += 1
                    cn_[(R.face(r2['exit'][1]), r2['exit'][0])] += 1
        one_ = only.get((leg, k))
        bxy, oball = (pads[leg][k].global_x, pads[leg][k].global_y), (pads[leg][1 - k].global_x, pads[leg][1 - k].global_y)
        # (what does not move while this lane's way is searched, read once: the hand of its pair at the other array;
        # by the layer an exit is on, the lanes it may stand out of order with -- in their order, so each exit's price
        # is the same sum -- and its pair's tips' neighbours on that layer, by place)
        ph_o = pair_hand(leg, 1 - k) if HANDS else 0
        by_L = {}

        def on_layer(L):
            got = by_L.get(L)
            if got is None:
                if eo and not XPART:
                    xs = [(uj, uo) for Lj, uj, uo, _Lo, _sj in others if Lj == L]
                elif eo:
                    mine_ = {L, eo[0]}
                    xs = [(uj, uo, CROSS if mine_ == {Lj, Lo} else XPART, sj) for Lj, uj, uo, Lo, sj in others
                          if Lj in mine_ or Lo in mine_]
                else:
                    xs = []
                tips = sorted(R.t[R.routes[j]['exit'][1]] for j in legs if j not in (leg, m_) and j in R.routes
                              and R.routes[j]['exit'][0] == L) if em else []
                got = by_L[L] = (xs, tips)
            return got

        def cost(L, p):
            u = (R.t[p] - mean[k]) / sig[k]
            c = ALIGN * abs(u - tgt) + (200.0 if L == banned else 0.0) + (5.0 if wanted and R.face(p) != wanted else 0.0)
            if one_ is not None:
                # (a pair laid together: on the one layer asked, and its first leg where the second has a place
                # beside it -- a free point of the edge two steps off at most, by the same face)
                if L != one_:
                    c += 200.0
                elif not em and not any(
                        q_ != p and R.edge(q_) and R.face(q_) == R.face(p) and q_ in R.free[L] and R.occ[L].get(q_) is None
                        for d_ in (-2, -1, 1, 2) for q_ in ((p[0] + d_, p[1]), (p[0], p[1] + d_))):
                    c += 30.0
            c += fcost(leg, k, L, p) + wcost(leg, k, L, p) + (
                (FRONT2 if is_short(leg, k, p) else HANDS) if HANDS and ph_o and pair_hand(leg, k, p) * ph_o < 0 else 0.0)
            if L == pl and (leg, k) in pull:
                c += PULL
            if BACK and behind(R, p, bxy, oball) > BACK:
                c += 100.0
            if RM is not None:
                f_ = R.face(p)
                c += CROWD * (max(0.0, cn_[(f_, None)] + 1 - RM.cap(R, f_)) + max(0.0, cn_[(f_, L)] + 1 - RM.cap(R, f_, L)))
            if k == 0 and R.face(p) == far_face[0]:
                c += 100.0              # (the braid's frame takes no tooth on the source's far face)
            sh_ = short_at.get(p)
            if sh_ is None:
                sh_ = short_at[p] = is_short(leg, k, p)
            if eo and L != eo[0]:
                c += CHANGE + (TIGHT if sh_ else 0.0)
            xs, tips = on_layer(L)
            if eo and not XPART:
                c += CROSS * sum(1 for uj, uo in xs if (u - uj) * (eo[1] - uo) < 0)
            elif eo:
                # (every lane it stands out of order with between the arrays: a crossing where the two run on one
                # layer -- or the same two -- throughout; where they share a layer at some end, one of them must
                # be off it where they cross, XPART)
                # (A CROSSING NEEDS ROOM: the one that is off the shared layer changes before they cross, and they
                # cross before the shorter of the two ends -- where either is too short for a change of layer, its
                # whole length inside the arrays' face zones, that change has no room: TIGHT more)
                for uj, uo, w_, sj in xs:
                    if (u - uj) * (eo[1] - uo) < 0:
                        c += w_ + (TIGHT if (sh_ or sj) else 0.0)
            if em:
                # (a pair's two tips side by side on one layer: two lattice steps apart at most)
                c += (50.0 if L != em[0] else 0.0) + (50.0 if abs(R.t[p] - tm) > 2.2 * max(R.hx, R.hy) else 0.0)
                c += 50.0 * max(0, bisect.bisect_left(tips, max(R.t[p], tm)) - bisect.bisect_right(tips, min(R.t[p], tm)))
            c += 50.0 * sum(1 for Lg, lo_, hi_ in gaps if Lg == L and lo_ < R.t[p] < hi_)
            # (a lane leaving farther round fences the other nets' ways out it passes: dear where it closes one)
            tp = R.t[p]
            for to_, lo2 in oth:
                if to_ * tp > 0 and abs(tp) > abs(to_) and L not in lo2 and len(lo2) + 1 >= nlay:
                    c += 3.0
            return c
        return cost

    nlay = 1 + len(inner)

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
            r = route(R, key, pad, net, layers, pl, inner, lambda L, p: 0.0, set())
            if r is not None and (best is None or r['cost'] < best['cost']):
                best = r
        forbid = set()
        for _ in range(4):
            best = None
            for pad in pds:
                r = route(R, key, pad, net, layers, pl, inner, fence(R, key), forbid)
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

    ban = {}            # (leg, array) -> a layer its end may not leave on (the relayer move's)
    only = {}           # (leg, array) -> the one layer its end may leave on (a pair laid together, pair_fix)
    want = {}           # (leg, array) -> the face its end is asked to leave by (the seeding's)

    def lay_pair(leg, k):
        """a pair LEFT COUPLED at array k (couple): both legs laid so, together -- True; else the pair is no longer
        coupled there (said, with the rule that keeps it from it) and False"""
        R = Rs[k]
        mt = R.coupled[leg]
        p_, n_ = (leg, mt) if leg < mt else (mt, leg)
        if p_ in R.routes and n_ in R.routes:
            return True
        sn_ = state(R)
        rip(R, p_)
        rip(R, n_)
        bp_, bn_ = R.ball[pads[p_][k].pad_number], R.ball[pads[n_][k].pad_number]
        got, why = couple(R, p_, n_, bp_, bn_, nid[p_], nid[n_], pl,
                          couple_layers(R, bp_, bn_, inner, p_ in R.long_apart), make_exit(p_, k), make_exit(n_, k))
        ok = got is not None
        if ok:
            for o_ in sorted(why):
                rip(R, o_)
            hold = set()
            for l_ in (p_, n_):
                hold |= held_by(R, got[l_])
                put(R, l_, got[l_])
            ok, cut_ = settle(R, hold)
            if ok:
                ok = all(escape(R, o_) for o_ in sorted(why))
            why = 'it cuts off a supply ball' if cut_ else 'it walls in another net' if not ok else None
        if not ok:
            restore(R, sn_)
            for l_ in (p_, n_):
                R.coupled.pop(l_, None)
            print(f'     {R.ref}: pair {p_}/{n_} not left coupled -- {why}', flush=True)
        return ok

    def do(leg, k, deep=0, inn=None):
        R = Rs[k]
        if leg in R.coupled and lay_pair(leg, k):
            return True
        inn = inner if inn is None else inn
        old = rip(R, leg)
        forbid = set()
        ballp = R.ball[pads[leg][k].pad_number]
        for attempt in range(8):
            push = attempt >= 5 and deep <= depth[0] and budget[0] > 0   # (no way past the others: push bus lanes aside)
            r = route(R, leg, pads[leg][k], nid[leg], layers, pl, inn, make_exit(leg, k), forbid, push=push)
            if r is None:
                if attempt < 5 and deep <= depth[0] and budget[0] > 0:
                    forbid = set()
                    r = route(R, leg, pads[leg][k], nid[leg], layers, pl, inn, make_exit(leg, k), forbid, push=True)
                    if r is None:
                        break
                else:
                    break
            eo_ = end_of(leg, 1 - k)
            if attempt == 0 and not push and deep == 0 and budget[0] > 0 and eo_ and r['exit'][0] != eo_[0] and r['cost'] < 40.0:
                # (ITS OTHER END'S LAYER KEPT FROM IT BY ANOTHER LANE: where its way through the lanes is cheaper
                # than the way round them onto another layer, that lane is moved -- and laid again after it)
                r2 = route(R, leg, pads[leg][k], nid[leg], layers, pl, inn, make_exit(leg, k), forbid, push=True)
                if r2 is not None and r2['exit'][0] == eo_[0] and r2['cost'] < r['cost'] - 0.5:
                    r = r2
            if r['cost'] >= 40.0 and not push and deep <= depth[0] and budget[0] > 0:
                # (a pair's tip kept from its mate's side by another lane: that lane is pushed aside)
                r2 = route(R, leg, pads[leg][k], nid[leg], layers, pl, inn, make_exit(leg, k), forbid, push=True)
                if r2 is not None and r2['cost'] < r['cost'] - 1.0:
                    r = r2
            if any(v_[0] != '#' for v_ in moved_by(R, leg, r, layers)):
                budget[0] -= 1
            mv = moved_by(R, leg, r, layers)
            tn, Ln = R.t[r['exit'][1]], r['exit'][0]
            # (...and the other nets this lane would fence in: they look for another way out)
            mv |= {l2 for l2, r_ in R.routes.items() if FENCE and l2[0] == '#' and not R.local.get(l2) and R.t[r_['exit'][1]] * tn > 0
                   and abs(tn) > abs(R.t[r_['exit'][1]])
                   and len(outside(R, R.t[r_['exit'][1]], but=leg, plus=Ln)) >= nlay}
            sn_ = state(R)
            olds = {m_: rip(R, m_) for m_ in mv}
            used = {p for _L, p in r['pts']} | ({r['via']} if r['via'] is not None else set())
            hold = held_by(R, r)
            put(R, leg, r)
            ok, cut = settle(R, hold)
            if cut:
                # (a supply ball cut off: the lane stays off the points round it)
                hold = hold | {q_ for b_ in cut for q_ in around(R, b_)}
            if ok:
                for m_ in sorted(mv, key=lambda v: (v[0] == '#', v)):
                    if not (escape(R, m_) if m_[0] == '#' else do(m_, k, deep + 1)):
                        ok = False
                        break
            if ok:
                return True
            # (undo, exactly: the array as it stood before this try -- every lane it moved, and every lane those
            # moved in turn -- and this lane off the points it could not have)
            restore(R, sn_)
            clash = {p for o_ in olds.values() if o_ for _L, p in o_['pts'][1:]} | {o_['via'] for o_ in olds.values() if o_ and o_['via']}
            beside = {q_ for h_ in hold for q_ in beside_site(R, h_)}
            forbid |= ((used & (hold | beside | clash)) - {ballp}) or ({r['via']} if r['via'] is not None else used - {ballp})
        if old is not None:
            put(R, leg, old)
        return False

    budget = [400]
    depth = [1]         # (how many lanes deep a push may go)

    def lane_cost(l_):
        """what a lane costs as it stands, in vias: its vias, a change where its ends stand on two layers, a crossing
        for each lane of its layer it crosses, its ends' places apart, its length"""
        ea, eb = end_of(l_, 0), end_of(l_, 1)
        if not (ea and eb):
            return 1e6
        c = ea[2] + eb[2] + ((CHANGE + (TIGHT if is_short(l_, 0) else 0.0)) if ea[0] != eb[0] else 0.0) + ALIGN * abs(ea[1] - eb[1])
        c += sum((0.0, FRONT, FRONT2)[flev(l_, k_)] + (WAY if wlev(l_, k_) else 0.0) for k_ in (0, 1))
        c += Rs[0].step * len(Rs[0].routes[l_]['pts']) + Rs[1].step * len(Rs[1].routes[l_]['pts'])
        if ea[0] == eb[0] and not XPART:
            for j in legs:
                ja, jb = end_of(j, 0), end_of(j, 1)
                if j != l_ and ja and jb and ja[0] == jb[0] == ea[0] and (ea[1] - ja[1]) * (eb[1] - jb[1]) < 0:
                    c += CROSS
        elif XPART:
            for j in legs:
                ja, jb = end_of(j, 0), end_of(j, 1)
                if j != l_ and ja and jb and (ea[1] - ja[1]) * (eb[1] - jb[1]) < 0 and {ea[0], eb[0]} & {ja[0], jb[0]}:
                    # (...TIGHT more where the change it asks has no room)
                    c += (CROSS if {ea[0], eb[0]} == {ja[0], jb[0]} else XPART) + (TIGHT if (is_short(l_, 0) or is_short(j, 0)) else 0.0)
        return c

    def snap():
        return [state(R) for R in Rs]

    def back(sn):
        for R, st_ in zip(Rs, sn):
            restore(R, st_)

    def est():
        """the whole state's worth, least first: what must not be (legs not out, pairs split, other nets walled in by
        the lanes); the vias it predicts (vias, changes, two for each lane that must dip); then how far the lanes'
        ends stand apart and how long they run in the arrays"""
        v, x, cover, miss = total()
        # (no supply ball is cut off in any state: the one gate every change passes holds that, settle)
        bad = miss + len(splits()) + len(lost()) + n_front[1] + n_pull[0]
        fine = 0.0
        for l_ in legs:
            ea, eb = end_of(l_, 0), end_of(l_, 1)
            if ea and eb:
                fine += ALIGN * abs(ea[1] - eb[1]) + Rs[0].step * len(Rs[0].routes[l_]['pts']) + Rs[1].step * len(Rs[1].routes[l_]['pts'])
        # (an end with a blocked front, or a rigid end with something between, weighs what its exit is charged --
        # more than the one via it predicts: left so, it is what the lanes' route fails on)
        return (bad, v + 2 * cover + XPART * n_part[0] + TIGHT * (n_short[0] + n_room[0]) + max(FRONT - 1, 0) * n_front[0] + max(WAY - 1, 0) * n_way[0]
                + (CROWD * sum(sum(crowd(k_).values()) for k_ in (0, 1)) if RM is not None else 0.0), x, round(fine, 6))

    def both_on_top(l_):
        """the lane's two ends tried on the pads' layer together, no via: kept where the lane then costs less"""
        was, sn = est(), snap()
        ok = do(l_, 1, inn=[]) and do(l_, 0, inn=[]) and do(l_, 1, inn=[])
        if ok and est() < was:
            return True
        back(sn)
        return False

    # (THE START: the order the lanes are taken in -- by name (0), whatever order the capture gives them in; by their
    # balls' place across the trunk at the source (1), the other way (2), at the destination (3); by the capture's
    # rivers (4); a pair at its first leg's. The exact surface's model is built in that order, and the passes, laid
    # from the trunk's middle out, take lanes standing as far from it in that order)
    river = rivers(st)

    def start_key(l_):
        g_ = min(l_, mate.get(l_, l_))
        if start == 4:
            return (river.get(l_, len(river)), l_)
        if not start:
            return (g_, l_)
        u_ = nat[g_][0] if start in (1, 2) else nat[g_][1]
        return (-u_ if start == 2 else u_, g_, l_)
    legs = sorted(legs, key=start_key)
    order = list(legs)
    order.sort(key=lambda l_: abs(u_nat[min(l_, mate.get(l_, l_))][0]))

    n_part = [0]
    n_front = [0, 0]        # (the ends whose front is blocked: with room for a via, with none)
    n_way = [0]             # (the rigid ends with something between them and their lane's other end)
    n_pull = [0]            # (the ends with no via whose net has a pad on another layer beside the ball)
    n_hand = [0]            # (the pairs whose legs stand in opposite order at the two arrays)
    n_short = [0]           # (the lanes too short for a change whose ends stand on two layers)
    n_room = [0]            # (the lanes out of order that share a layer, one of the two too short for a change)

    def total():
        v = x = 0
        E = {l_: (end_of(l_, 0), end_of(l_, 1)) for l_ in legs}
        n_front[0] = n_front[1] = 0
        for l_, (ea, eb) in E.items():
            if ea and eb:
                v += ea[2] + eb[2] + (1 if ea[0] != eb[0] else 0)
            for k_ in (0, 1):
                lv_ = flev(l_, k_)
                if lv_:
                    n_front[lv_ - 1] += 1
        v += n_front[0]                         # (a via the route adds before the block)
        n_way[0] = sum(1 for l_ in legs for k_ in (0, 1) if wlev(l_, k_))
        n_pull[0] = sum(1 for l_, k_ in pull if l_ in Rs[k_].routes and Rs[k_].routes[l_]['via'] is None)
        v += n_pull[0]                          # (the via the rest of the chain must add there)
        n_short[0] = sum(1 for l_, (ea, eb) in E.items() if ea and eb and ea[0] != eb[0] and is_short(l_, 0))
        n_hand[0] = sum(1 for l_ in legs if l_ in mate and l_ < mate[l_] and pair_hand(l_, 0) * pair_hand(l_, 1) < 0) if HANDS else 0
        v += 2 * n_hand[0]                      # (a crossover: the pair's dive and its way back)
        if HANDS and SHORT:
            # (...a short pair's, with no room for that dive: what must not be, as hcost prices it)
            v += (FRONT2 - 2) * sum(1 for l_ in legs if l_ in mate and l_ < mate[l_] and E[l_][0] and E[l_][1]
                                    and pair_hand(l_, 0) * pair_hand(l_, 1) < 0 and is_short(l_, 0))
        v += n_way[0]                           # (...and one where a rigid end's lane must leave its layer on the way)
        ok = [l_ for l_ in legs if E[l_][0] and E[l_][1] and (XPART or E[l_][0][0] == E[l_][1][0])]
        lay2 = {l_: {E[l_][0][0], E[l_][1][0]} for l_ in ok}
        inv_ = [(i, j) for n_, i in enumerate(ok) for j in ok[n_ + 1:] if (E[i][0][1] - E[j][0][1]) * (E[i][1][1] - E[j][1][1]) < 0]
        edges = [(i, j) for i, j in inv_ if lay2[i] == lay2[j]]
        n_part[0] = sum(1 for i, j in inv_ if lay2[i] != lay2[j] and lay2[i] & lay2[j]) if XPART else 0
        sh_ = {l_: is_short(l_, 0) for l_ in ok} if SHORT else {}
        n_room[0] = sum(1 for i, j in inv_ if lay2[i] & lay2[j] and (sh_[i] or sh_[j])) if SHORT else 0
        x = len(edges)
        cover, es = 0, list(edges)
        while es:                               # (greedy cover: the lane in most crossings dips)
            cnt = collections.Counter(n_ for e in es for n_ in e)
            top = cnt.most_common(1)[0][0]
            es = [e for e in es if top not in e]
            cover += 1
        return v, x, cover, sum(1 for l_ in legs if not (E[l_][0] and E[l_][1]))
    walled0 = {R.ref: [] for R in Rs}
    def splits():
        out_ = []
        for b_, (pn_, nn_) in prs.items():
            for k, R in enumerate(Rs):
                if pn_ in R.routes and nn_ in R.routes:
                    ra, rb = R.routes[pn_]['exit'], R.routes[nn_]['exit']
                    lo_, hi_ = sorted((R.t[ra[1]], R.t[rb[1]]))
                    if ra[0] != rb[0] or hi_ - lo_ > 2.2 * max(R.hx, R.hy) or any(
                            j not in (pn_, nn_) and j in R.routes and R.routes[j]['exit'][0] == ra[0]
                            and lo_ < R.t[R.routes[j]['exit'][1]] < hi_ for j in legs):
                        out_.append((b_, k, pn_, nn_))
        return out_
    def lost():
        """the other nets with no way out now that had one on the bare array"""
        return [(k, key) for k, R in enumerate(Rs) for key in R.others if key not in R.routes and key not in walled0[R.ref]]

    log = []
    seed = []
    walled0 = {R.ref: [k_ for k_ in R.others if not escape(R, k_)] for R in Rs}
    for R in Rs:
        if walled0[R.ref]:
            print(f'  {R.ref}: other nets with NO way out on the bare array ({len(walled0[R.ref])} of {len(R.others)}): '
                  + ', '.join(f'{pcb.nets[R.others[k_][0]].name} ({"/".join(p_.pad_number for p_ in R.others[k_][1])})'
                              for k_ in walled0[R.ref][:12]), flush=True)
    if walled_only:
        # (the other nets' balls with no way out on the bare arrays, nothing searched: pour_join's check)
        return walled0
    if laid is not None:
        restore(A, laid[0])
        restore(B, laid[1])
        return A, B, est()
    local = None
    if prev is not None:
        # (A ROUND LAID AGAIN WHERE IT WALLS: the field the round before laid, put on the arrays; what stands on the
        # places now kept taken off -- and laid again below, the passes over it alone)
        local, said_ = set(), []
        for R, sn_ in zip(Rs, prev):
            new_, got_, un_ = carry_over(R, sn_, ban_pts, mate)
            local |= got_
            if new_ or got_:
                said_.append(f'{R.ref}: {len(new_)} kept item(s) new, {len(got_)} route(s) taken off'
                             + (f', unmatched still {un_}' if un_ else ''))
        print('  the field the round before laid, put on the arrays and laid again where it walls: '
              + ('; '.join(said_) or 'nothing stands on the places kept'), flush=True)
        CARRIED[0] = bool(said_)
    if WHY:
        # (WHY another net has no way out on the bare array: its cheapest way, what it holds, which supply ball it
        # cuts off and what that ball's sites and straps then are)
        for R in Rs:
            num = {R.ball[p_.pad_number]: p_.pad_number for p_ in R.pads}
            for key in walled0[R.ref][:12]:
                net, pds = R.others[key]
                for pad in pds[:2]:
                    r = route(R, key, pad, net, layers, pl, inner, lambda L, p: 0.0, set())
                    if r is None:
                        print(f'     WHY {pcb.nets[net].name} ({pad.pad_number}) has no way out: NO PATH on the lattice', flush=True)
                        continue
                    sn_ = state(R)
                    hold = held_by(R, r)
                    put(R, key, r)
                    gave = not hold or R.resv.give_up(set(hold), lambda s_: taken(R, s_))
                    vn_, own_, left_ = serve(R)
                    cut = sorted(set(left_) - R.un0)
                    say = []
                    for b_ in cut[:3]:
                        n2 = R.sup[b_]
                        st_ = []
                        for a_, c_ in DIAG:
                            s_ = (b_[0] + R.m * a_, b_[1] + R.m * c_)
                            st_.append('no via fits' if not R.valid(s_, n2) else f'kept for net {R.resv.match[s_][0]}' if s_ in R.resv.match and R.resv.match[s_][0] != n2
                                       else f'a via of net {vn_[s_]}' if s_ in vn_ else 'under the way' if taken(R, s_) else 'free')
                        m_ = R.m
                        nb_ = [f'{num.get((b_[0] + 2 * m_ * a_, b_[1] + 2 * m_ * c_))}:{"lane on the strap" if any(R.occ[pl].get((b_[0] + t_ * a_, b_[1] + t_ * c_)) for t_ in range(1, 2 * m_)) else "no room" if any((b_[0] + t_ * a_, b_[1] + t_ * c_) not in R.free0 for t_ in range(1, 2 * m_)) else "served" if (b_[0] + 2 * m_ * a_, b_[1] + 2 * m_ * c_) in own_ else "unserved"}'
                               for a_, c_ in ORTH if R.sup.get((b_[0] + 2 * m_ * a_, b_[1] + 2 * m_ * c_)) == n2]
                        say.append(f'{num.get(b_)} ({pcb.nets[n2].name}): sites {st_}, in its pad {"a via fits" if b_ in R.inpad else "none"}, neighbours {nb_}')
                    print(f'     WHY {pcb.nets[net].name} ({pad.pad_number}) has no way out: its way {[(L_[:2], p_) for L_, p_ in r["pts"]]} via {r["via"]}; '
                          f'kept sites it holds {sorted(hold)} {"given up" if gave else "CANNOT be given up"}; cuts off {len(cut)}: ' + ' | '.join(say), flush=True)
                    restore(R, sn_)
    n_cp = None
    if COUPLE and any(R.m > 1 for R in Rs):
        # (THE PAIRS LEFT COUPLED, first: a pair whose balls stand side by side where the gap between them holds it at
        # its own pitch leaves the array coupled (couple) -- laid before any other lane, which goes round it. Where it
        # cannot, the rule that keeps it from it is said, and its legs are laid as two lanes)
        n_cp, no_cp = [], collections.Counter()
        for a_ in order:
            b_ = mate.get(a_)
            if b_ is None or not a_ < b_:
                continue
            for k, R in enumerate(Rs):
                bp_, bn_ = R.ball[pads[a_][k].pad_number], R.ball[pads[b_][k].pad_number]
                st_, why_ = couple_starts(R, bp_, bn_, pl, couple_layers(R, bp_, bn_, inner))
                if not st_:
                    no_cp[f'{R.ref}: {why_}'] += 1
                    continue
                R.coupled[a_], R.coupled[b_] = b_, a_
                if local is not None and a_ in R.routes and b_ in R.routes:
                    n_cp.append((a_, R.ref))      # (carried over as the round before laid it)
                elif lay_pair(a_, k):
                    n_cp.append((a_, R.ref))
        print(f'  pairs left coupled: {len(n_cp)} pair end(s) {sorted(n_cp)[:8]}'
              + (f'; not: {dict(no_cp)}' if no_cp else ''), flush=True)
    n_surf = None
    if SURF and local is None:
        # (THE SURFACE, CHOSEN EXACTLY: which lanes run on the pads' layer at both ends, no via -- each end's ways
        # out there found on the lattice as the board leaves it, a few by each face, and one small model takes the
        # most lanes whose ways stand clear of each other at both arrays and leave in one order at both. The lanes
        # it takes are laid first; the rest are routed as before, and may push them)
        from ortools.sat.python import cp_model
        KS = 3
        t_s = time.time()
        cand = {}
        legs_all = legs
        legs = [l_ for l_ in legs if not any(l_ in R_.coupled for R_ in Rs)]    # (a pair left coupled stands)
        for l_ in legs:
            for k, R in enumerate(Rs):
                got, seen = [], set()
                for fc in 'ENWS':
                    if fc == far_face[k]:
                        continue
                    forbid = set()
                    for _i in range(KS):
                        r = route(R, l_, pads[l_][k], nid[l_], layers, pl, [],
                                  (lambda L, p, fc=fc, R=R, l_=l_, k=k: (0.0 if R.face(p) == fc else 1e6)
                                   + (1e6 if fcost(l_, k, L, p) else 0.0)), forbid)
                        if r is None or r['cost'] > 1e5 or r['via'] is not None:
                            break
                        mid = [p_ for _L, p_ in r['pts'][1:-1]]
                        forbid |= set(mid[len(mid) // 3: 2 * len(mid) // 3 + 1]) or set(mid)
                        key_ = tuple(p_ for _L, p_ in r['pts'])
                        if key_ not in seen:
                            seen.add(key_)
                            got.append(r)
                cand[(l_, k)] = got
        m_ = cp_model.CpModel()
        sv = {l_: m_.NewBoolVar(f's{i_}') for i_, l_ in enumerate(legs)}
        xv, pos = {}, {}
        for l_ in legs:
            for k, R in enumerate(Rs):
                vs = [m_.NewBoolVar('') for _r in cand[(l_, k)]]
                for i_, v_ in enumerate(vs):
                    xv[(l_, k, i_)] = v_
                m_.Add(sum(vs) == sv[l_])
                pos[(l_, k)] = [(R.t[r['exit'][1]] - mean[k]) / sig[k] for r in cand[(l_, k)]]
        if WY:
            for l_ in legs:
                for i_, ra in enumerate(cand[(l_, 0)]):
                    for j_, rb in enumerate(cand[(l_, 1)]):
                        if WY.between(Rs[0].xy(ra['exit'][1]), Rs[1].xy(rb['exit'][1])):
                            m_.AddBoolOr([xv[(l_, 0, i_)].Not(), xv[(l_, 1, j_)].Not()])
        for a_, b_ in mate.items():
            if a_ < b_ and a_ in sv and b_ in sv:
                m_.Add(sv[a_] == sv[b_])
                for k, R in enumerate(Rs):
                    for i_, ra in enumerate(cand[(a_, k)]):
                        for j_, rb in enumerate(cand[(b_, k)]):
                            pa_, pb_ = ra['exit'][1], rb['exit'][1]
                            if abs(pa_[0] - pb_[0]) + abs(pa_[1] - pb_[1]) > 2 * R.m:
                                m_.AddBoolOr([xv[(a_, k, i_)].Not(), xv[(b_, k, j_)].Not()])
        for k, R in enumerate(Rs):
            at = collections.defaultdict(list)
            for l_ in legs:
                for i_, r in enumerate(cand[(l_, k)]):
                    for _L, p_ in r['pts'][1:] + diag_shadow(R, r['pts']):
                        at[p_].append((l_, xv[(l_, k, i_)]))
                    for (_La, pa_), (_Lb, pb_) in zip(r['pts'], r['pts'][1:]):
                        if pa_[0] != pb_[0] and pa_[1] != pb_[1]:
                            at[('x', min(pa_[0], pb_[0]), min(pa_[1], pb_[1]))].append((l_, xv[(l_, k, i_)]))
            for p_, lst in at.items():
                if len({l_ for l_, _v in lst}) > 1:
                    m_.AddAtMostOne([v_ for _l, v_ in lst])
            if R.near is not None:
                # (FINE: two lanes' ways whose tracks stand too near, a point of each -- each two ways once)
                tt_ = set()
                for p_, lst in at.items():
                    if p_[0] == 'x':
                        continue
                    for a_, c_ in near_tt(R, p_):
                        q_ = (p_[0] + a_, p_[1] + c_)
                        if q_ <= p_ or q_ not in at:
                            continue
                        for la_, va_ in lst:
                            for lb_, vb_ in at[q_]:
                                if la_ != lb_:
                                    tt_.add((va_.Index(), vb_.Index()) if va_.Index() < vb_.Index() else (vb_.Index(), va_.Index()))
                byi_ = {v_.Index(): v_ for v_ in xv.values()}
                for ia_, ib_ in sorted(tt_):
                    m_.AddBoolOr([byi_[ia_].Not(), byi_[ib_].Not()])
            # (...and THE SUPPLY BALLS' VIA SITES: each group that holds a site now keeps one no lane's way stands on)
            ys = collections.defaultdict(list)
            for it_ in sorted(set(R.resv.match.values()), key=repr):
                free_ = [s_ for s_ in R.resv.items[it_] if not taken(R, s_)]
                if not free_:
                    continue
                vs = [m_.NewBoolVar('') for _s in free_]
                m_.AddExactlyOne(vs)
                for s_, v_ in zip(free_, vs):
                    ys[s_].append(v_)
            for s_, vs in ys.items():
                if len(vs) > 1:
                    m_.AddAtMostOne(vs)
                # (a way on the site takes it -- FINE: so does a way too near a via there, as taken() reads it)
                for q_ in [s_] + ([(s_[0] + a_, s_[1] + c_) for a_, c_ in near_tv(R, pl, s_)] if R.near is not None else []) \
                        + [(s_[0] + a_, s_[1] + c_) for b_, (a_, c_) in enumerate(ORTH) if pb_bits(R, pl, (s_[0] + a_, s_[1] + c_)) >> b_ & 1]:
                    for _l, xp_ in at.get(q_, ()):
                        for v_ in vs:
                            m_.AddImplication(xp_, v_.Not())
        for n_, a_ in enumerate(legs):
            for b_ in legs[n_ + 1:]:
                if not (cand[(a_, 0)] and cand[(a_, 1)] and cand[(b_, 0)] and cand[(b_, 1)]):
                    continue
                # (ONE ORDER AT BOTH ARRAYS: o_, a before b -- each pair of their ways out at an array says which)
                o_ = m_.NewBoolVar('')
                for k in (0, 1):
                    for i_, ua in enumerate(pos[(a_, k)]):
                        for j_, ub in enumerate(pos[(b_, k)]):
                            m_.AddBoolOr([xv[(a_, k, i_)].Not(), xv[(b_, k, j_)].Not(), o_ if ua < ub else o_.Not()])
        m_.Maximize(sum(1000 * v_ for v_ in sv.values())
                    - sum(len(cand[(l_, k)][i_]['pts']) * v_ for (l_, k, i_), v_ in xv.items()))
        sol = cp_model.CpSolver()
        sol.parameters.num_workers = 1          # (one worker: the same answer every run)
        sol.parameters.random_seed = 0
        # (its limit the solver's own count of work, never a clock: the same answer every run)
        sol.parameters.max_deterministic_time = 10.0
        st_ = sol.Solve(m_)
        took, why_ = [], {}
        if st_ in (cp_model.OPTIMAL, cp_model.FEASIBLE):
            for l_ in order:
                if l_ not in sv or not sol.Value(sv[l_]) or l_ in took:
                    continue
                grp = [l_] + ([mate[l_]] if l_ in mate else [])
                sn = snap()
                good = True
                for g_ in grp:
                    for k, R in enumerate(Rs):
                        r = next(cand[(g_, k)][i_] for i_ in range(len(cand[(g_, k)])) if sol.Value(xv[(g_, k, i_)]))
                        mv = moved_by(R, g_, r, layers)
                        if any(v_[0] != '#' for v_ in mv):
                            good, why_[g_] = False, f'on a bus lane {[v_ for v_ in mv if v_[0] != "#"]}'
                            break
                        for v_ in mv:
                            rip(R, v_)
                        hold = held_by(R, r)
                        put(R, g_, r)
                        ok_, cut_ = settle(R, hold)
                        if not ok_:
                            good, why_[g_] = False, (f'{R.ref}: cuts off supply ball(s) {sorted(cut_)[:3]}' if cut_ else
                                                     f'{R.ref}: takes {len(hold)} via site(s) kept for supply balls, none other left')
                            break
                        bad_ = [v_ for v_ in sorted(mv) if not escape(R, v_)]
                        if bad_:
                            good, why_[g_] = False, f'{R.ref}: walls in other net(s) {bad_[:3]}'
                            break
                    if not good:
                        break
                if good:
                    took += grp
                else:
                    back(sn)
        n_surf = (sum(len(v_) for v_ in cand.values()), sol.StatusName(st_),
                  sum(1 for l_ in legs if st_ in (cp_model.OPTIMAL, cp_model.FEASIBLE) and sol.Value(sv[l_])), len(took),
                  round(time.time() - t_s, 1))
        legs = legs_all
        print(f'  the surface, chosen exactly: {n_surf[0]} ways out on the pads\' layer for {2 * len(legs)} ends; [{n_surf[1]}] '
              f'{n_surf[2]} lanes on it at both ends, {n_surf[3]} laid ({n_surf[4]} s)', flush=True)
        for g_, w_ in sorted(why_.items()):
            print(f'     not laid: {g_} -- {w_}', flush=True)
    for l_, fa_, fb_ in seed:
        want[(l_, 0)], want[(l_, 1)] = fa_, fb_
        do(l_, 1, inn=[])
        do(l_, 0, inn=[])
    n_seed = (len(seed), sum(1 for l_, _a, _b in seed if l_ in Rs[0].routes and l_ in Rs[1].routes))
    dbg_ = WHY
    if dbg_:
        print('  [surface laid] cut off: ' + str({R.ref: sorted(unserved(R) - R.un0) for R in Rs}), flush=True)
    for leg in order:
        for k in (1, 0):
            if leg not in Rs[k].routes:
                c0_ = unserved(Rs[k]) - Rs[k].un0 if dbg_ else None
                do(leg, k)
                if dbg_ and (unserved(Rs[k]) - Rs[k].un0) - c0_:
                    r_ = Rs[k].routes.get(leg)
                    print(f'  [first lay] {leg} at {Rs[k].ref} CUTS OFF {sorted((unserved(Rs[k]) - Rs[k].un0) - c0_)}: its way {r_ and r_["pts"]}, via {r_ and r_["via"]}', flush=True)
    log.append(total())
    bot_tried = {}      # lane -> the state's worth when its two ends were last tried on the pads' layer in vain
    if local is not None:
        order = [l_ for l_ in order if l_ in local]     # (the passes over the lanes taken off alone)

    def improve_():
        for _p in range(passes):
            moved = 0
            for leg in order:
                for k in (1, 0):
                    before = Rs[k].routes.get(leg)
                    was, sn = est(), snap()
                    do(leg, k)
                    if est() > was:
                        back(sn)
                    moved += Rs[k].routes.get(leg) is not before and (before is None or Rs[k].routes[leg]['pts'] != before['pts'])
            for leg in order:
                ea, eb = end_of(leg, 0), end_of(leg, 1)
                if not (ea and eb and ea[2] == 0 and eb[2] == 0 and ea[0] == eb[0]):
                    # (tried on the state as it stands once: asked again only when the state has moved since)
                    e_now = est()
                    if bot_tried.get(leg) == e_now:
                        continue
                    if both_on_top(leg):
                        moved += 1
                    else:
                        bot_tried[leg] = e_now
            # (the lanes that cross a lane of their own layer at both ends: each end tried on another layer)
            for leg in order:
                ea, eb = end_of(leg, 0), end_of(leg, 1)
                if not (ea and eb and ea[0] == eb[0]):
                    continue
                if not any(j != leg and end_of(j, 0) and end_of(j, 1) and end_of(j, 0)[0] == end_of(j, 1)[0] == ea[0]
                           and (ea[1] - end_of(j, 0)[1]) * (eb[1] - end_of(j, 1)[1]) < 0 for j in legs):
                    continue
                for k in (0, 1):
                    was, sn = est(), snap()
                    ban[(leg, k)] = ea[0]
                    do(leg, k)
                    del ban[(leg, k)]
                    if est() < was:
                        moved += 1
                        break
                    back(sn)
            log.append(total())
            if not moved:
                break

    def short_two(l_):
        """lane l_ too short for a change of layer (is_short) with its two ends on two layers"""
        ea, eb = end_of(l_, 0), end_of(l_, 1)
        return bool(SHORT and ea and eb and ea[0] != eb[0] and is_short(l_, 0))

    def pair_fix():
        """A PAIR WITH A DEFECT AT AN ARRAY, LAID TOGETHER there: its legs not side by side, an end with a blocked
        front or with something between it and the pair's other end, its legs in opposite order at the two
        arrays, or -- a pair too short for a change of layer -- its ends on two layers. Both legs are taken off and
        laid on one layer -- each layer in turn, each leg first in turn, the first where the second has a place
        beside it; the best state is kept where it is worth more than the one it came from (est). One leg moved
        alone only ever parts the pair: a single lane's end is brought to its other end's layer by the passes
        (improve_), a pair's only here -- left on two layers, a pair between two arrays 3.3 mm apart
        had its change asked where a capacitor's pads stood, and the lanes' route laid the bus without it"""
        n_ok = 0
        for a_ in order:
            b_ = mate.get(a_)
            if b_ is None or not a_ < b_:
                continue
            for k, R in enumerate(Rs):
                if not (any(a_ in (pn_, nn_) and k2 == k for _b, k2, pn_, nn_ in splits()) or flev(a_, k) or flev(b_, k)
                        or wlev(a_, k) or wlev(b_, k) or (HANDS and pair_hand(a_, 0) * pair_hand(a_, 1) < 0)
                        or short_two(a_) or short_two(b_)):
                    continue
                was, sn = est(), snap()
                best_ = None
                for Lp in [pl] + inner:
                    for first, second in ((a_, b_), (b_, a_)):
                        for R2, st_ in zip(Rs, sn):
                            restore(R2, st_)
                        rip(R, first)
                        rip(R, second)
                        only[(first, k)] = only[(second, k)] = Lp
                        budget[0] = 100
                        ok_ = do(first, k) and do(second, k)
                        del only[(first, k)], only[(second, k)]
                        if ok_ and first in R.routes and second in R.routes:
                            e_ = est()
                            if best_ is None or e_ < best_[0]:
                                best_ = (e_, snap())
                        if WHY:
                            print(f'       pair {a_}/{b_} at {R.ref} on {Lp}, {first} first: {"laid" if ok_ else "NOT laid"}'
                                  + (f', est {est()[:3]} (was {was[:3]}); exits {[(R.routes[x_]["exit"][0], R.routes[x_]["exit"][1], R.routes[x_]["via"]) for x_ in (first, second) if x_ in R.routes]}' if ok_ else
                                     f'; out: {[x_ for x_ in (first, second) if x_ in R.routes]}'), flush=True)
                keep_ = best_ is not None and best_[0] < was
                for R2, st_ in zip(Rs, best_[1] if keep_ else sn):
                    restore(R2, st_)
                n_ok += keep_
        return n_ok

    def couple_long():
        """A PAIR ONE OF WHOSE LEGS RUNS UNCOUPLED_MM OR MORE UNCOUPLED inside an array (apart_mm), laid as they came out
        alone: laid again
        coupled (couple) where a start between two vias of its own holds it -- kept where it lays and the state has
        nothing more that must not be (est's first term); its two vias the price of a pair run coupled but for a short
        leg"""
        n_ok = []
        if not COUPLE:
            return n_ok
        for a_ in order:
            b_ = mate.get(a_)
            if b_ is None or not a_ < b_:
                continue
            for k, R in enumerate(Rs):
                if R.m < 2 or a_ in R.coupled or a_ not in R.routes or b_ not in R.routes \
                        or max(apart_mm(R, R.routes[a_], R.routes[b_]), apart_mm(R, R.routes[b_], R.routes[a_])) < UNCOUPLED_MM:
                    continue
                bp_, bn_ = R.ball[pads[a_][k].pad_number], R.ball[pads[b_][k].pad_number]
                if not couple_starts(R, bp_, bn_, pl, inner)[0]:
                    continue
                was, sn = est(), snap()
                R.long_apart.add(a_)
                R.coupled[a_], R.coupled[b_] = b_, a_
                ok_ = lay_pair_again(a_, k)
                if ok_ and est()[0] <= was[0]:
                    n_ok.append((a_, R.ref))
                else:
                    back(sn)            # (and the pair no longer coupled there: the state's own)
        print(f'  pairs laid again coupled, their legs {UNCOUPLED_MM} mm or more apart alone: {len(n_ok)} {n_ok[:6]}', flush=True)
        return n_ok

    def lay_pair_again(leg, k):
        """both legs of leg's pair off array k and laid coupled (lay_pair), the lanes they moved laid again"""
        R = Rs[k]
        rip(R, leg)
        rip(R, R.coupled[leg])
        if not lay_pair(leg, k):
            return False
        for l_ in legs:
            if l_ not in R.routes and not do(l_, k):
                return False
        return True

    def repair_():
        # ---- the last repairs: every leg out of both arrays, every pair's tips side by side -- pushing deeper
        for rnd in range(4):
            gone = [(l_, k) for l_ in legs for k in (0, 1) if l_ not in Rs[k].routes]
            sp = splits()
            ls = lost()
            if not gone and not sp and not ls:
                break
            # (another net walled in by the lanes: it takes its way through them, and they are routed again)
            for k, key in ls:
                R = Rs[k]
                if escape(R, key):
                    continue
                net_, pds_ = R.others[key]
                cand = [route(R, 'x' + key, pd_, net_, layers, pl, inner, fence(R, key), set(), push=True) for pd_ in pds_]
                cand = [r_ for r_ in cand if r_ is not None and r_['cost'] < 100.0]
                cand = [r_ for r_ in cand if r_ is not None]
                if not cand:
                    continue
                r = min(cand, key=lambda r_: r_['cost'])
                mv = moved_by(R, key, r, layers)
                for m_ in mv:
                    rip(R, m_)
                hold = held_by(R, r)
                put(R, key, r)
                if not settle(R, hold)[0]:
                    rip(R, key)
                for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                    if m_[0] == '#':
                        escape(R, m_)
                    else:
                        do(m_, k)
            gone = [(l_, k) for l_ in legs for k in (0, 1) if l_ not in Rs[k].routes]
            depth[0], budget[0] = 2 + rnd, 300
            # (a leg still in: it takes its way through the others, and each lane it throws out is routed again -- or
            # takes its own way in turn; a leg once forced stays)
            queue, kept = list(gone), [set(), set()]
            for _it in range(40):
                if not queue:
                    break
                l_, k = queue.pop(0)
                R = Rs[k]
                if do(l_, k):
                    continue
                r = route(R, l_, pads[l_][k], nid[l_], layers, pl, inner, make_exit(l_, k), set(), push=True, keep=kept[k])
                if r is None:
                    continue
                mv = moved_by(R, l_, r, layers)
                for m_ in mv:
                    rip(R, m_)
                hold = held_by(R, r)
                put(R, l_, r)
                if not settle(R, hold)[0]:
                    rip(R, l_)
                    for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                        (escape(R, m_) if m_[0] == '#' else do(m_, k))
                    continue
                kept[k].add(l_)
                for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                    if m_[0] == '#':
                        escape(R, m_)
                    elif not do(m_, k):
                        queue.append((m_, k))
            for b_, k, pn_, nn_ in sp:
                first, second = (pn_, nn_) if rnd % 2 == 0 else (nn_, pn_)
                rip(Rs[k], second)
                do(first, k)
                do(second, k)
                do(first, k)
    # (the lanes improved, then every leg forced out and every pair's tips side by side; and both ONCE MORE: a leg
    # forced out stands where it could, across the lanes of its layer -- left so, the state shipped its crossings)
    n_audit = [0]

    def why_(tag):
        # (THE STATE READ BACK at each stage's end: said aloud where it does not hold)
        for R in Rs:
            bad_ = audit(R)
            n_audit[0] += len(bad_)
            for b_ in bad_[:6]:
                print(f'  AUDIT FAILED [{tag}] {R.ref}: {b_}', flush=True)
        if WHY:
            print(f'  [{tag}] est {est()}', flush=True)
    why_('first lay')
    improve_()
    why_('improve 1')
    repair_()
    why_('repair 1')
    depth[0] = 1
    improve_()
    why_('improve 2')
    repair_()
    why_('repair 2')
    depth[0] = 1
    # (the pairs with a defect laid together, and the lanes beside them once more)
    n_pair = pair_fix()
    why_('pairs')
    if n_pair:
        improve_()
        repair_()
        n_pair += pair_fix()
        why_('improve 3')
        depth[0] = 1
    n_long = couple_long()
    log.append(total())
    dt = time.time() - t0
    v, x, cover, missing = log[-1]
    E = {l_: (end_of(l_, 0), end_of(l_, 1)) for l_ in legs}
    wholly = sum(1 for l_ in legs if E[l_][0] and E[l_][1] and E[l_][0][0] == pl == E[l_][1][0] and not E[l_][0][2] and not E[l_][1][2])
    print(f'  (the bus\'s own copper on the capture\'s board, taken off: {n_own[0]} tracks, {n_own[1]} vias)')
    print(f'{st["dref"]}: {len(legs)} legs, pitch {A.ptx:.2f}x{A.pty:.2f} / {B.ptx:.2f}x{B.pty:.2f} (beside a via: {"closed" if A.tight else "open"}/'
          f'{"closed" if B.tight else "open"}), layers {[pl] + inner}  [{dt:.1f} s, {len(log) - 1} pass(es)]')
    print('  by pass (vias, crossings on one layer, lanes that must dip, legs not out): ' + ' -> '.join(str(t_) for t_ in log))
    print(f'  the pads\' layer first: {n_seed[0]} legs can stand in one order on it, {n_seed[1]} laid so at the start')
    print(f'  legs wholly on {pl} with no via: {wholly}; legs not out of an array: {missing} '
          + str([f'{l_} at {Rs[k].ref}.{pads[l_][k].pad_number}' for l_ in legs for k in (0, 1) if not E[l_][k]]))
    newly = {}
    for k, R in enumerate(Rs):
        byl = collections.Counter(E[l_][k][0] for l_ in legs if E[l_][k])
        un = [it for it in R.resv.items if it not in R.resv.match.values()]
        wl = [k_ for k_ in R.others if k_ not in R.routes]
        newly[R.ref] = [k_ for k_ in wl if k_ not in walled0[R.ref]]
        print(f'  {R.ref}: ends by layer {dict(byl)}; poured nets\' ball groups wanting a via site {len(R.resv.items)}, without '
              f'one {len(un)} ({len(R.unserved0)} even on the bare array); other nets wanting a way out {len(R.others)}, '
              f'walled {len(wl)} ({len(walled0[R.ref])} even on the bare array)')
    split = [f'{b_} at {Rs[k].ref}' for b_, k, _p, _n in splits()]
    print(f'  pairs not side by side: {split}; other nets walled in by the lanes: {sum(len(v_) for v_ in newly.values())}; '
          f'supply balls cut off by the lanes: {sum(len(unserved(R) - R.un0) for R in Rs)} '
          f'(cut off on the bare array: {sum(len(R.un0) for R in Rs)} of {sum(len(R.sup) for R in Rs)})')
    print(f'  pairs with a defect laid together: {n_pair} kept')
    runs_ = sorted(((len(R.routes[l_]['pts']), l_, R.ref) for R in Rs for l_ in legs if l_ in R.routes), reverse=True)
    print(f'  the lanes\' runs inside the arrays: {sum(r_[0] for r_ in runs_)} lattice points in all (a lane\'s end {sum(r_[0] for r_ in runs_) / max(1, len(runs_)):.1f}); '
          f'the longest: {[(l_, ref_, n_) for n_, l_, ref_ in runs_[:6]]}')
    print(f'  VIAS THIS PREDICTS: {v} + 2 x {cover} = {v + 2 * cover}' + (f'; lanes out of order that share a layer at an end: {n_part[0]} pair(s)' if XPART else ''))
    if RM is not None:
        for k_, R in enumerate(Rs):
            cnt_ = collections.Counter((R.face(R.routes[l_]['exit'][1]), R.routes[l_]['exit'][0]) for l_ in legs if l_ in R.routes)
            print(f'  ROOM IN FRONT OF {R.ref}\'s FACES (lanes it holds: on every layer / on {pl}; lanes leaving by it, by layer; over): '
                  + '; '.join(f'{f_} {min(RM.cap(R, f_), 999):.1f} / {min(RM.cap(R, f_, pl), 999):.1f}, {dict((L_, n_) for (f2, L_), n_ in sorted(cnt_.items()) if f2 == f_)}, '
                              f'over {sum(v_ for (f2, _L), v_ in crowd(k_).items() if f2 == f_):.1f}' for f_ in 'NESW'))
    if PULL:
        total()
        print(f'  ENDS WHOSE NET HAS A PAD ON ANOTHER LAYER BESIDE THE BALL: {len(pull)}; with no via there: {n_pull[0]} '
              + str([f'{l_} at {Rs[k_].ref}' for l_, k_ in sorted(pull) if l_ in Rs[k_].routes and Rs[k_].routes[l_]['via'] is None][:10]))
    if BACK:
        bk_ = [(l_, Rs[k_].ref, round(behind(Rs[k_], Rs[k_].routes[l_]['exit'][1], (pads[l_][k_].global_x, pads[l_][k_].global_y),
                                              (pads[l_][1 - k_].global_x, pads[l_][1 - k_].global_y)), 1))
               for l_ in legs for k_ in (0, 1) if l_ in Rs[k_].routes]
        print(f'  ENDS BEHIND THEIR BALL by more than {BACK} mm: {[b_ for b_ in bk_ if b_[2] > BACK]}; the farthest behind: {sorted(bk_, key=lambda b_: -b_[2])[:4]}')
    if SHORT:
        total()
        print(f'  LANES TOO SHORT FOR A CHANGE (exits under {short_len(rules):.2f} mm apart, a pair\'s {short_len(rules, True):.2f}) with ends on two layers: {n_short[0]} '
              + str([l_ for l_ in legs if end_of(l_, 0) and end_of(l_, 1) and end_of(l_, 0)[0] != end_of(l_, 1)[0] and is_short(l_, 0)][:10]))
        print(f'  the two arrays {apart:.2f} mm apart: lanes too short for a change {sum(1 for l_ in legs if end_of(l_, 0) and end_of(l_, 1) and is_short(l_, 0))} of {len(legs)}; '
              f'out of order with one of them on a shared layer -- CROSSINGS WITH NO ROOM: {n_room[0]}')
    if HANDS:
        total()
        print(f'  PAIRS WITH OPPOSITE HANDS at their two ends: {n_hand[0]} '
              + str([l_ for l_ in legs if l_ in mate and l_ < mate[l_] and pair_hand(l_, 0) * pair_hand(l_, 1) < 0]))
    if WY:
        total()
        print(f'  RIGID ENDS WITH SOMETHING BETWEEN THE LANE\'S EXITS on {pl}: {n_way[0]} '
              + str([f'{l_} at {Rs[k_].ref} ({", ".join(WY.between(Rs[k_].xy(Rs[k_].routes[l_]["exit"][1]), other_xy(l_, k_))[:3])})'
                     for l_ in legs for k_ in (0, 1) if wlev(l_, k_)][:10]) + f'; what stands on {pl}: {[b_[4] for b_ in WY.boxes][:16]}')
    if FR:
        total()
        print(f'  ENDS WITH A BLOCKED FRONT: {n_front[0]} with room for a via before the block, {n_front[1]} with none '
              + str([f'{l_} at {Rs[k_].ref} on {Rs[k_].routes[l_]["exit"][0]} (level {flev(l_, k_)})' for l_ in legs for k_ in (0, 1) if flev(l_, k_)][:12])
              + f'  [{FR.n} fronts read, {FR.t:.1f} s]')
        for k_, R in enumerate(Rs):
            byf = collections.Counter((R.face(p_), L_, lv_) for (ref_, _sk, L_, p_, *rest), lv_ in FR.memo.items() if ref_ == R.ref and not rest)
            print(f'     {R.ref}: exits read, by face and layer: ' + ', '.join(
                f'{fc} {L_} {sum(byf[(fc, L_, x_)] for x_ in (0, 1, 2))} ({byf[(fc, L_, 1)]} via, {byf[(fc, L_, 2)]} blocked)'
                for fc in 'NESW' for L_ in layers if any(byf[(fc, L_, x_)] for x_ in (0, 1, 2))))
        if WHY:
            # (WHY an end keeps a blocked front: its cheapest way with every blocked exit barred, the lanes as they
            # stand, and through them -- against what it costs now)
            for l_ in legs:
                for k_ in (0, 1):
                    if not flev(l_, k_):
                        continue
                    R = Rs[k_]
                    ex_ = make_exit(l_, k_)
                    bar_ = lambda L, p, l_=l_, k_=k_, ex_=ex_: ex_(L, p) - fcost(l_, k_, L, p) + (1e4 if fcost(l_, k_, L, p) else 0.0)
                    now_ = R.routes[l_]
                    old_ = rip(R, l_)
                    r1 = route(R, l_, pads[l_][k_], nid[l_], layers, pl, inner, bar_, set())
                    r2 = route(R, l_, pads[l_][k_], nid[l_], layers, pl, inner, bar_, set(), push=True)
                    put(R, l_, old_)
                    say = lambda r_: 'NO WAY' if r_ is None or r_['cost'] >= 1e4 else (
                        f'cost {r_["cost"]:.2f}, exit {r_["exit"][0]} {R.face(r_["exit"][1])} at {R.xy(r_["exit"][1])[0]:.2f},{R.xy(r_["exit"][1])[1]:.2f}, via {r_["via"]}, '
                        f'moves {sorted(moved_by(R, l_, r_, layers))[:6]}, holds {len(held_by(R, r_))} supply site(s)')
                    b0_ = R.ball[pads[l_][k_].pad_number]
                    st_ = []
                    for a2_, c2_ in DIAG:
                        s_ = (b0_[0] + a2_, b0_[1] + c2_)
                        beside_ = sorted({str(R.occ[L_].get((s_[0] + x_, s_[1] + y_))) for x_, y_ in ORTH for L_ in R.occ if R.occ[L_].get((s_[0] + x_, s_[1] + y_)) not in (None, l_)})
                        st_.append(f'{s_}: ' + ('no via fits' if not R.valid(s_, nid[l_]) else f'kept for net {R.resv.match[s_][0]}' if s_ in R.resv.match
                                                else f'a via of {R.vias[s_]}' if s_ in R.vias else f'a track of {[R.occ[L_].get(s_) for L_ in R.occ if R.occ[L_].get(s_)]}' if any(R.occ[L_].get(s_) for L_ in R.occ)
                                                else 'free') + (f', beside it {beside_}' if beside_ else ''))
                    print(f'       its ball {b0_}: sites {st_}; in its pad {"a via fits" if b0_ in R.inpad else "none"}')
                    print(f'     WHY {l_} at {R.ref} (ball {pads[l_][k_].pad_number}) keeps it: now exit {now_["exit"][0]} {R.face(now_["exit"][1])} at '
                          f'{R.xy(now_["exit"][1])[0]:.2f},{R.xy(now_["exit"][1])[1]:.2f}, {len(now_["pts"])} points, via {now_["via"]}, exit cost {ex_(*now_["exit"]):.2f}; '
                          f'with blocked exits barred: {say(r1)}; through the lanes: {say(r2)}')
    cutn = {R.ref: sorted(unserved(R) - R.un0) for R in Rs}
    if any(cutn.values()):
        print('  SUPPLY BALLS CUT OFF: ' + str({ref: [(next(p.pad_number for p in R.pads if R.ball[p.pad_number] == b_), pcb.nets[R.sup[b_]].name) for b_ in bs]
                                               for (ref, bs), R in zip(cutn.items(), Rs) if bs}))
    if WHY:
        # (the lanes that stand most out of order between the arrays, with the layers of their ends)
        okl = [l_ for l_ in legs if E[l_][0] and E[l_][1]]
        cnt = collections.Counter()
        shr = collections.Counter()
        for n_, i in enumerate(okl):
            for j in okl[n_ + 1:]:
                if (E[i][0][1] - E[j][0][1]) * (E[i][1][1] - E[j][1][1]) < 0:
                    cnt[i] += 1; cnt[j] += 1
                    if {E[i][0][0], E[i][1][0]} & {E[j][0][0], E[j][1][0]}:
                        shr[i] += 1; shr[j] += 1
        print(f'  OUT OF ORDER between the arrays: {sum(cnt.values()) // 2} pair(s), {sum(shr.values()) // 2} sharing a layer; the lanes in most:')
        for l_, c_ in shr.most_common(10):
            print(f'     {l_}: out of order with {cnt[l_]} lanes, {c_} sharing a layer; its ends {E[l_][0][0]} at {E[l_][0][1]:+.2f}, {E[l_][1][0]} at {E[l_][1][1]:+.2f} '
                  f'(balls {pads[l_][0].pad_number} / {pads[l_][1].pad_number}; its own places {u_nat[l_][0]:+.2f} / {u_nat[l_][1]:+.2f})')
    return A, B, est()
