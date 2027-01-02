"""lane_ways.py -- THE WAY A LANE HAS BETWEEN TWO PARTS OF A BUS ON A LAYER, past what stands there on the board: the shortest one its
middle may take by the one reading of that (round_room.Beside: each thing by its own shape, at a lane's bar), and how long it is;
none where there is none. Held straight, a lane's way led across three resistors on the layer they stand on: the search laid it
there for nothing more than the two vias it saved, and the lanes' route found no gap for it.

  Ways      the board between the parts of a bus, layer by layer: once a bus
  Between   the ways from every point of one row (a source's edge) to every point of another (a part's edge), on every layer:
              free     past everything, and through another part's lattice where that part leaves the layer open: what the lanes' route
                       draws. Its copper there is in the way of that part's own lanes and vias, and theirs in its: the caller's to ask
              round    the same, round every other part's lattice
  passages  where no more than a few lanes fit between two things that stand, and how many: whoever's way leads through one stands in it;
            and the gap between two of the parts themselves, place by place along it

A way turns only at the corners of what it goes round: a point every 30 or 45 degrees round each corner, a lane's bar off it."""
import math

import numpy as np

import compiled
from compiled import distinct  # noqa: F401  (the points of several lists, all below a number, each once and in their order)
from held import fixed

NONE = 1e8          # (longer: no way)
FAR = 0.3           # (a thing farther off than this is not looked for at a point: Beside.spare)
SLACK = 0.01        # (mm the field, a value every STEP, may read wrong beside a thing: nearer than that what stands there is asked itself)
HAIR = 0.001        # (mm short of its bar no lane is refused for)


def nearest(P, Q, reach):
    """(how far the nearest two of the points `P` and `Q` stand apart, the place of each: of several so near the first of P, and its first of Q); (inf, 0, 0)
    where none come within `reach`. Every point with every other is a table of both their numbers: two finished lanes of a neighbouring bus, outlined a tenth
    of a millimetre at a time, were a hundred million pairs. Only what lies within reach of the other's box is asked, and of a large rest each point's nearest"""
    def by(U, V):
        return np.flatnonzero(np.hypot(*np.maximum(np.maximum(V.min(0) - U, U - V.max(0)), 0.0).T) <= reach + 1e-9)
    p, q = by(P, Q), by(Q, P)
    if not len(p) or not len(q):
        return math.inf, 0, 0
    U, V = P[p], Q[q]
    if len(U) * len(V) <= 1 << 18:
        d = np.hypot(U[:, None, 0] - V[None, :, 0], U[:, None, 1] - V[None, :, 1])
        a, b = divmod(int(d.argmin()), d.shape[1])
        return float(d[a, b]), int(p[a]), int(q[b])
    from scipy.spatial import cKDTree
    tree = cKDTree(V)
    d = tree.query(U)[0]
    at = np.flatnonzero(d <= d.min() + 1e-9)
    its = tree.query_ball_point(U[at], d.min() + 2e-9, return_sorted=True)
    a, b = np.repeat(at, [len(t) for t in its]), np.concatenate([np.asarray(t, np.int64) for t in its])
    e = np.hypot(U[a, 0] - V[b, 0], U[a, 1] - V[b, 1])
    k = int(e.argmin())
    return float(e[k]), int(p[a[k]]), int(q[b[k]])


class Ways:
    """`beside` everything that stands but the bus's own parts and nets; `boxes` {part: its lattice's box (x0, y0, x1, y1)}, `body` {part:
    the box of its pads}, `own` {part: the layers those stand on}, `shut` the
    parts no way ever passes through (the source), `lanes` how many lanes wide all that is laid is: a gap between two parts that holds them all
    is no passage"""
    STEP, MARGIN = 0.1, 3.0

    def __init__(self, beside, boxes, body, own, shut=(), lanes=0.0):
        self.shut, self.lanes = tuple(shut), lanes
        self.beside, self.boxes, self.body, self.own, self.layers = beside, dict(boxes), dict(body), dict(own), beside.layers
        b = np.array(list(self.boxes.values()))
        self.lo, self.hi = b[:, :2].min(0) - self.MARGIN, b[:, 2:].max(0) + self.MARGIN
        self.n = np.ceil((self.hi - self.lo) / self.STEP).astype(int) + 1
        # (WHAT IS FREE at each of a field of points, and the sight lines through it: lane_ways.rs. The layers nothing tells apart are read once: the inner ones, as a rule)
        self.ground = compiled.LaneGround(beside.standing()[0], tuple(self.lo.tolist()), tuple(self.n.tolist()), self.STEP, FAR, SLACK, HAIR)
        self.like = dict(zip(self.layers, self.ground.alike()))
        self._nodes, self._passages = {}, {}
        self.named = {}             # (one_sides.Passing's names for the passages, the same for every bus)

    # ---- what a way may turn at
    def nodes(self, k):
        """[(x, y)] on layer k: round the corners of everything that stands there, and of the parts' boxes"""
        if k not in self._nodes:
            B, pts = self.beside, []

            def ring(at, r, n, turn=0.0):
                a = turn + np.arange(n) * 2 * math.pi / n
                pts.append((np.asarray(at, float).reshape(-1, 1, 2) + (r / math.cos(math.pi / n) + 1e-3) * np.stack([np.cos(a), np.sin(a)], -1)[None]).reshape(-1, 2))
            for at, r, off, turn in B.cores(k):
                ring(at, r + off, *((12,) if len(at) == 1 else (8, turn)))
            for area, off, on, _n in B.areas:
                if on[k]:
                    at = [area.a[0]]
                    for p in area.a[1:]:
                        if np.hypot(*(p - at[-1])) > 0.3:
                            at.append(p)
                    ring(at, off, 8)
            for ref, b in list(self.boxes.items()) + list(self.body.items()):
                for g in (0.0, B.bar):
                    x0, y0, x1, y1 = self.grown(b, g + 1e-3)
                    pts.append(np.array([(x0, y0), (x0, y1), (x1, y0), (x1, y1)]))
            p = np.concatenate(pts)
            p = p[((p > self.lo) & (p < self.hi)).all(1)]
            for b in (self.body[r] for r in self.shut):       # (in there no way ever turns)
                p = p[~((p > np.array(b[:2]) + 1e-6) & (p < np.array(b[2:]) - 1e-6)).all(1)]
            _u, i = np.unique(np.round(p / 0.02).astype(int), axis=0, return_index=True)
            p = p[np.sort(i)]
            p = p[self.ground.at(k, p) >= -SLACK]
            self._nodes[k] = p[self.beside.spare(p)[0][:, k] >= 0] if len(p) else p
            self.ground.corners(k, self.leaps(k), self._nodes[k])
        return self._nodes[k]

    @staticmethod
    def grown(b, g):
        return b[0] - g, b[1] - g, b[2] + g, b[3] + g

    def leaps(self, k):
        """[point] how many steps of FAR a straight walk on layer k may take from anywhere beside it and read nothing but FAR at each: all that is read on the way lies nearer to the point than
        the nearest place where less is free"""
        free = self.ground.field(k) >= np.float32(FAR)
        if free.all():
            return np.full(free.shape, 1e3)
        from scipy.ndimage import distance_transform_edt
        return np.maximum((distance_transform_edt(free) * self.STEP - 3 * self.STEP) // (FAR + 1e-3), 1.0)

    # ---- where it passes between two things
    MOST = 6            # (a passage more lanes than this fit in is none)

    def outlines(self, k):
        """[points round it, a tenth of a millimetre apart] of each thing that stands on layer k; one inside a closed area is left out"""
        B, out = self.beside, []
        areas = [a.a for a, _off, on, _n in B.areas if on[k]]

        def closed(p):
            return any((p.min(0) >= a.min(0) - 1e-6).all() and (p.max(0) <= a.max(0) + 1e-6).all() for a in areas)

        def round_(pts):
            got = []
            for a, b in zip(pts, np.roll(pts, -1, 0)):
                n = max(1, int(math.ceil(np.hypot(*(b - a)) / 0.1)))
                got.append(a + (b - a) * (np.arange(n) / n)[:, None])
            return np.concatenate(got)
        for at, r, _off, turn in B.cores(k):
            n, at = len(at), np.array(at)
            if n == 2:
                turn = math.atan2(*(at[1] - at[0])[::-1])
            # (an arc round each of its corners in turn, none where they are square; and what runs straight between them)
            a = turn + {4: math.pi, 2: math.pi / 2, 1: 0.0}[n] + (np.arange(n)[:, None] + (np.linspace(0, 1, 24 // n + 1) if r > 1e-9 else np.zeros(1))) * 2 * math.pi / n
            out.append(round_((at[:, None] + r * np.stack([np.cos(a), np.sin(a)], -1)).reshape(-1, 2)))
        out = [p for p in out if not closed(p)] + [round_(a) for a in areas]
        return [p for p in out if (p.max(0) > self.lo).all() and (p.min(0) < self.hi).all()]

    def passages(self, k):
        """([passage, 4] the shortest straight across each, x0 y0 x1 y1, [passage] how many lanes fit) on layer k: every two things that stand so
        near each other that no more than MOST lanes fit between them, and nothing else there: counted by Beside.runs and Beside.fit;
        the same with the things that stand at them, for who asks which of them a way goes through (lane_ways.rs's LanePassages); and [passage] how
        many lanes wide it is, no whole number: for a pair, wider than a lane by its legs' distance. THE GAP BETWEEN TWO PARTS is one too, at
        every lane's pitch along the sides that face each other, where nothing else stands in it: lanes that come out at one place and go in at
        another run along it, side by side and past the ends of the others, a pitch off either part's edge"""
        if k not in self._passages:
            B, things = self.beside, self.outlines(k)
            mid = np.array([(p.min(0) + p.max(0)) / 2 for p in things]).reshape(-1, 2)
            size = np.array([np.hypot(*(p.max(0) - p.min(0))) / 2 for p in things])
            box = np.array([np.concatenate([p.min(0), p.max(0)]) for p in things]).reshape(-1, 4)
            most, seg, fit, at, wide = 2 * B.bar + self.MOST * B.pitch, [], [], {}, []
            for i in range(len(things)):
                off = np.hypot(*np.maximum(np.maximum(box[i, :2] - box[i + 1:, 2:], box[i + 1:, :2] - box[i, 2:]), 0.0).T)
                for j in np.nonzero((np.hypot(*(mid[i + 1:] - mid[i]).T) < size[i + 1:] + size[i] + most) & (off < most))[0] + i + 1:
                    w, a, b = nearest(things[i], things[j], most)
                    if not 2 * B.bar - 1e-6 <= w < most:
                        continue
                    u, v = things[i][a], things[j][b]
                    got = B.runs((u + v) / 2, (v - u) / w, -w / 2, w / 2, 0.02)[k]
                    if len(got) == 1 and got[0][1] - got[0][0] > w - 2 * B.bar - 0.1:
                        for m, o in ((i, j), (j, i)):
                            at.setdefault(m, []).append((len(fit), mid[o]))
                        seg.append((*u, *v))
                        fit.append(B.fit(got[0]))
                        wide.append((got[0][1] - got[0][0]) / B.pitch + 1.0)
            for u, v in self.across_gaps():
                w = float(np.hypot(*(v - u)))
                got = B.runs((u + v) / 2, (v - u) / w, -w / 2, w / 2, 0.02)[k]
                if len(got) == 1 and got[0][1] - got[0][0] > w - 1e-6:
                    seg.append((*u, *v))
                    fit.append(B.fit((B.pitch, w - B.pitch)))
                    wide.append((w - 2 * B.pitch) / B.pitch + 1.0)
            seg = np.array(seg, float).reshape(-1, 4)
            self._passages[k] = *fixed(seg, np.array(fit, int)), compiled.LanePassages(seg, [(things[m], mid[m], v) for m, v in at.items()]), *fixed(np.array(wide, float))
        return self._passages[k]

    def across_gaps(self):
        """[(from, to)] straight across the gap between every two parts, a lane's pitch from one to the next, where a lane fits and not all of them"""
        out, b, at = [], [self.boxes[r] for r in self.boxes], self.beside.pitch
        for i, p in enumerate(b):
            for q in b[i + 1:]:
                for x, y in ((0, 1), (1, 0)):                 # (across, along)
                    lo, hi = max(p[y], q[y]), min(p[y + 2], q[y + 2])
                    u, v = (p[x + 2], q[x]) if q[x] >= p[x + 2] else (q[x + 2], p[x])
                    if hi - lo > at and 2 * at <= v - u < (self.lanes + 1.0) * at:
                        for t in lo + at * (np.arange(int((hi - lo) / at)) + 0.5):
                            out.append(tuple(np.array((c, t) if x == 0 else (t, c)) for c in (u, v)))
        return out

    def settled(self):
        """every way that will be asked for is found: who of the corners sees whom is known no more (asked again it is worked out again)"""
        self.ground.settled()

    def between(self, src, P, to, Q, marks=(), inside=None):
        return Between(self, src, np.asarray(P, float).reshape(-1, 2), to, np.asarray(Q, float).reshape(-1, 2), marks, inside)


def packed(yes):
    """a table of yes and no kept a bit each, row by row: bits() gives it back"""
    return np.packbits(yes, 1), yes.shape[1]


def bits(kept):
    return np.unpackbits(kept[0], axis=1, count=kept[1]).view(bool)


def lines(S):
    return np.asarray(S, float).reshape(-1, 4)


def points(P):
    return np.asarray(P, float).reshape(-1, 2)


def across(A, B, S):
    """[i, s]: does the straight from A[i] to B[i] cross segment S[s] (x0, y0, x1, y1): a point on the other's line is on its left, so that a
    way that turns right on it crosses it once"""
    out = np.zeros((len(A), len(S)), bool)
    out[crossings(A, B, S)] = True
    return out


def crossings(A, B, S):
    """(i, s) of `across` where it is so, i after i"""
    return compiled.lines_across(points(A), points(B), lines(S))


def over(A, B, S, at=None):
    """(i, s): `crossings` of two lines taken from inside their parts, once all of A, B is moved by a hair, the same way for all. Two lines turn
    at the same corners and run along the same edges: there each lies on the other, and `across` sees some of those that go over and some that only touch. Moved so none lies on
    another, and two lines, each from its one end to its other, CHANGE SIDES where their pieces cross an odd number of times: the one comes to what they share from one side of the
    other and leaves it on the other side (gone_over). Every end is told from a point among them, `at` or the first, or its last digits are lost"""
    return compiled.lines_across(points(A), points(B), lines(S), True, None if at is None else tuple(map(float, at)))


def as_they_stand(A, B, C, D):
    """[n]: of straights A[n] -> B[n] and C[n] -> D[n] that cross moved by a hair, whether they do as they stand, no end of the one on the other"""
    return compiled.stands_across(np.concatenate([A, B], 1), np.concatenate([C, D], 1))


def gone_over(A, B, S, inside=False):
    """([i], [i]) of the straights A[i] -> B[i] and the one line of the pieces S [m, 4], both of lines from `inside` their parts: do an odd number of its pieces cross that one (over);
    does one as they stand -- two lines that go over each other twice, round something between them, have an even number. Of lines from edge to edge both: does any cross it"""
    return compiled.gone_over(points(A), points(B), lines(S), inside)


def change_sides(P, Q, inside=False):
    """whether the line through the points P goes over the one through Q (gone_over)"""
    odd, stand = gone_over(P[:-1], P[1:], np.concatenate([Q[:-1], Q[1:]], 1), inside)
    return bool(odd.sum() % 2 or stand.any())


class Between:
    """the ways from each point of P on the edge of part `src` to each of Q on that of part `to` (None: points of no part); `marks` [(box, layers)]: how many of them a way
    passes; `inside` ([p], [q]) the point a step inside its part from each, or None: a lane that goes in there and one that runs along that edge are told apart by it alone"""

    def __init__(self, W, src, P, to, Q, marks, inside=None):
        self.W, self.src, self.P, self.to, self.Q, self.marks, self._got = W, src, P, to, Q, list(marks), {}
        self.inside = inside and tuple(np.asarray(v, float).reshape(-1, 2) for v in inside)
        self._key, self._pts = {}, {}

    @property
    def sides(self):
        """whether its ways are asked if they change sides with another line, or if any piece of theirs crosses it (gone_over)"""
        return self.inside is not None

    def own(self):
        """[(part, box)] what is shut to a way of its own two parts: THEIR LATTICES -- it comes to an end from outside, as the lanes' route draws it; what
        stands on the inside is asked of nobody. Where the two lie over each other, across a short gap, on the sides that face each other the pads alone"""
        W = self.W
        out = {r: tuple(W.boxes[r]) for r in (self.src, self.to) if r is not None}
        if len(out) == 2:
            (a, p), (b, q) = ((W.boxes[r], W.body[r]) for r in out)
            if min(a[2], b[2]) - max(a[0], b[0]) > 1e-6 and min(a[3], b[3]) - max(a[1], b[1]) > 1e-6:
                ax = max((0, 1), key=lambda k: max(p[k] - q[k + 2], q[k] - p[k + 2]))
                for r, me, it in ((self.src, p, q), (self.to, q, p)):
                    k = ax if me[ax] + me[ax + 2] > it[ax] + it[ax + 2] else ax + 2
                    out[r] = tuple(me[k] if i == k else v for i, v in enumerate(out[r]))
        return list(out.items())

    def _ways(self, L, round_):
        """([p, q] how long the way on layer L is, all the ways themselves and the pieces they are made of: lane_ways.rs's LaneTree), what they are kept by"""
        key = self._key.get((L, round_))
        if key is None:
            W, k = self.W, self.W.like[L]
            shut = self.own()
            for r in W.boxes:
                if r not in (self.src, self.to):
                    if round_:
                        shut.append((r, W.grown(W.boxes[r], W.beside.bar)))
                    elif L in W.own[r]:
                        shut.append((r, W.grown(W.body[r], W.beside.bar)))
            # (a part whose own pads' boxes are the same shut or open is the same way: the layers alike share it)
            key = self._key[L, round_] = (k, tuple(sorted(shut)))
            if key not in self._got:
                W.nodes(k)
                x, tree = W.ground.ways(k, self.P, self.Q, [tuple(map(float, b)) for _r, b in shut], len(self.P) > 1 or len(self.Q) > 1)
                self._got[key] = *fixed(x.copy()), tree
        return self._got[key], key

    def length(self, L, round_=False):
        """[p, q] mm on layer L, NONE and more where there is no way"""
        return self._ways(L, round_)[0][0]

    def points(self, L, p, q, round_=False):
        """[(x, y)] the turns of the way from p to q on layer L, both ends with it"""
        (_x, tree), key = self._ways(L, round_)
        at = key, int(p), int(q)
        if at not in self._pts:
            self._pts[at] = tree.points(*at[1:])
        return self._pts[at]

    def cross(self, L, line, round_=False):
        """[p, q] (packed): does the way there on layer L -- from a step inside its one part to one inside the other, where it has them (`inside`) -- go over the line of the pieces `line` [m, 4]:
        change_sides, asked of all the ways at once. None: no way does"""
        return self._ways(L, round_)[0][1].cross(lines(line), self.sides, self.inside)

    def meets(self, L, hit, round_=False):
        """[p, q] (packed): does a straight piece of the way there on layer L, from edge to edge, answer yes to `hit` (lies_across, runs_beside): asked of
        each of the pieces that all the ways are made of once. None: no way does"""
        return hit(self._ways(L, round_)[0][1])

    def crosses(self, L, pts):
        """the passages on layer L a way by the turns `pts` goes through -- and, where it goes round a thing, that one of the thing's on whose
        side its straight line there passes the thing's middle: by that the lanes' route takes the side, and with the thing right on
        the line the two sides are the same length"""
        S, _fit, its, _wide = self.W.passages(self.W.like[L])
        if not len(S):
            return frozenset()
        first, more = its.through(points(pts), self.W.beside.bar / math.cos(math.pi / 8) + 0.05)
        got = set(first)
        for at in more:
            got |= set(at)
        return frozenset(got)

    def drawn(self, L, p, q, round_=False, step=0.1):
        """the same with a point every tenth of a millimetre"""
        pts = self.points(L, p, q, round_)
        if pts is None:
            return None
        out = [pts[:1]]
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(math.ceil(np.hypot(*(b - a)) / step)))
            out.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
        return np.concatenate(out)

    def passes(self, L):
        """[p, q]: how many of the `marks` that stand on layer L the way there passes through; where there is none, the straight"""
        return self._ways(L, False)[0][1].passes([tuple(map(float, b)) for b, ls in self.marks if L in ls])


def lies_across(S):
    """`hit` of Between.meets: one of the segments S [m, 4] crosses the straight (across)"""
    return lambda tree: tree.meets_lines(lines(S))


def runs_beside(at, r):
    """the same: it passes a point of `at` [m, 2] nearer than its `r` [m]"""
    return lambda tree: tree.meets_points(points(at), np.asarray(r, float))
