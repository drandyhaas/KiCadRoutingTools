"""one_pairs.py -- A DIFFERENTIAL PAIR AS ONE PARTY of the one search (one_search.Search): one key, one count, one way: two legs at either
part and one run between.

At an end each leg runs single from its ball -- through a via of its own -- to a place beside the other's, and from there the two walk side
by side, a step at a time, to the part's rim (Walk): N one offset from P, at a turn the outer leg round the inner. They come out at two
neighbouring places on one face and one layer. A single stretch has its price, by the length: no limit says where it must end. On which
side of P N stands is the pair's HAND: the same at both ends it runs straight through; not the same its legs must change sides on the way,
at a dive and nowhere else: it owes one.

Its copper is one piece of two nets: whoever stands in one leg's way puts the pair off, once, and a lane that crosses both owes that
once. Its own two legs are found each by itself; where they meet in the array, one of them is asked again with the other's copper there,
the cheaper way about."""
import collections
import math

import numpy as np

import compiled
from held import Held, SomeRows
from one_parties import NONE, SHUT


class Leg:
    """a leg as the arrays see it: its net's name on the bus, its net, its ends (Lane's), its number on the pins"""
    __slots__ = ('key', 'net', 'ends', 'num')

    def __init__(self, key, net, ends, num):
        self.key, self.net, self.ends, self.num = key, net, ends, num


class Pair(Leg):
    """`leg` its other leg, `walk` [end] Walk, `width` how many lanes wide it is in a passage, `out` [end] (an edge point -> how far straight out of its part a leg goes
    there before the two can turn, (x, y) in mm), or None (Buses.comes_out)"""
    __slots__ = ('leg', 'walk', 'width', 'out')
    legs = 2

    def __init__(self, key, net, ends, num, leg, walk, width=2.0, out=None):
        super().__init__(key, net, ends, num)
        self.leg, self.walk, self.width, self.out = leg, walk, width, out


WAYS = ((1, 0), (-1, 0), (0, 1), (0, -1))           # (one_search's)
LATER = 1e-4            # (so much cheaper a point of its way a leg that stands goes on from there than from the one before)
TOLD = 1 << 26          # (bytes: Told)
ENOUGH = 1              # (so many places looked at for each point of the lattice, and a question is settled for every place to come out at once: that takes no more than three times as long)


def before(x, a, b):
    """table x [.., i, j] read a step (a, b) before each point, SHUT where that is none"""
    out, (ni, nj) = np.full(x.shape, SHUT), x.shape[-2:]
    out[..., max(a, 0):ni + min(a, 0), max(b, 0):nj + min(b, 0)] = x[..., max(-a, 0):ni + min(-a, 0), max(-b, 0):nj + min(-b, 0)]
    return out


class Told:
    """WHAT EVERY PLACE OF A ROW COSTS TWO LEGS at one end, as long as a pair is asked (Walk.settle), `its` {question: tables} as far as TOLD bytes go, one that has gone settled again: as they were found
    ((row, hand): that), and with one of them kept off a stretch of the other's way (Pairs.round_it). `rim`: what those say of the rim alone, small, for good: by that the most
    are ruled out; `off` {(leg, row, hand, via): the stretches for which that is known}"""

    def __init__(self):
        self.its, self.rim, self.off = Held(TOLD), {}, collections.defaultdict(list)


class Asked:
    """A LEG AT ONE END AS THINGS STAND (Pairs.asked_end): `start` the points it may begin by, what stands `T` [row, c], what a via costs `V` [c], what it costs to put off those there `E` (Side.reach),
    `alone` T with the price of a leg by itself, `D` [row, c] what its way to each point costs by itself"""
    __slots__ = ('start', 'T', 'V', 'E', 'alone', 'D')

    def __init__(self, start, T, V, E, alone):
        self.start, self.T, self.V, self.E, self.alone, self.D = start, T, V, E, alone, None


def own_points(start):
    """the points a ball's pad reaches at once"""
    return [q for c, _x, p, o in start for q in (c, *p, *o)]


class Walk:
    """TWO LEGS SIDE BY SIDE on the lattice of side s: N `off` [q] from P, one of four: as few steps along either axis as keep `apart` mm, and no more than `most` -- on
    a lattice whose lines do not stand evenly (a line a hair either side of a tight array's balls) that holds from some lines and not from others: `fit` [q][i, j]
    where P may stand so. `single`
    what a millimetre of one leg by itself costs; `hand(i, j)` +1 / -1: on which side of the way out P at edge point i has N at j, 0: not
    on one face.
    NO LIMIT SAYS HOW FAR APART: where the lattice's own steps are longer than two legs may stand and be a pair (`most`), what they walk so is walked
    each by itself and has that price, and past the rim they still have to come together (`far` [q]): as far again as they stand too far apart"""

    def __init__(self, s, apart, most, single, hand, edge=None, arriving=False):
        self.edge = edge = s.edge if edge is None else edge
        self.s, self.single = s, single
        self.leg_go = None          # (the steps a leg takes by itself, where they are others than a lane's: Pairs.steps_out)
        lines = [np.array([s.xy(i * s.nj) for i in range(s.ni)], float), np.array([s.xy(j) for j in range(s.nj)], float)]
        at_ = [np.hypot(*(v - v[0]).T) for v in lines]                                   # [axis] [line] mm from the first
        h = [float(v[-1]) / max(1, len(v) - 1) for v in at_]
        k, d = [], []                       # ([axis] how many steps, how far that is where it is least)
        for v in at_:
            gap = lambda n: (v[n:] - v[:-n])[v[n:] - v[:-n] >= apart - 1e-6]          # noqa: E731,B023
            far = [n for n in range(1, len(v)) if len(gap(n))]
            k.append(next((n for n in far if gap(n).min() <= most + 1e-6), far[0] if far else 1))
            d.append(float(gap(k[-1]).min()) if far else math.inf)
        self.off = [(k[0], 0), (-k[0], 0), (0, k[1]), (0, -k[1])]
        # (which side of their own way N is on, in lattice steps, for hand +1: a hand is told in mm, by the way out -- at the part they come to, against it)
        x_, y_ = lines[0][-1] - lines[0][0], lines[1][-1] - lines[1][0]
        self.turned = (1 if float(x_[0] * y_[1] - x_[1] * y_[0]) > 0 else -1) * (1 if arriving else -1)
        self.fit = []
        for q, (a, way) in enumerate(((0, 1), (0, -1), (1, 1), (1, -1))):
            v, on = at_[a], np.zeros(len(at_[a]), bool)
            n = np.arange(len(v))
            to = n + way * k[a]
            m = (to >= 0) & (to < len(v))
            on[m] = np.abs(np.abs(v[to[m]] - v[n[m]]) - (apart + max(most, d[a])) / 2) <= (max(most, d[a]) - apart) / 2 + 1e-6
            self.fit.append(np.broadcast_to(on[:, None] if a == 0 else on[None, :], (s.ni, s.nj)))
        self.ok, self.every = ([bool(f_) for f_ in its] for its in ((f.any() for f in self.fit), (f.all() for f in self.fit)))
        self.unfit = [~f for f in self.fit]
        self.loose = [d[a] > most + 1e-6 for a in (0, 0, 1, 1)]
        self.far = np.array([single * (d[a] - apart) if x and d[a] < math.inf else 0.0 for a, x in zip((0, 0, 1, 1), self.loose)])
        self.step = sum(h) / 2
        self.by = [single * self.step if x else 0.0 for x in self.loose]            # (a step of one leg beside the other so)
        # (a step to a point by way k, by the point it comes to: every pair's of this side the same)
        if s.into is None:
            s.into = [before(s.go[w], a, b) for w, (a, b) in enumerate(WAYS)]
        self.two = compiled.PairWalk(s.ni, s.nj, self.off, self.ok, self.every, self.unfit, self.by, self.turned, s.into, [int(c) for c in edge], SHUT)
        # (OF PLACES TO COME OUT THAT COST THE SAME A CHOICE TAKES THE FIRST (Pairs.pair): every pair then, and they crowd to one side, out of order with one another. So no two places cost quite the same:
        # by less than two prices ever differ (pair_walk.rs: whole), and alike whoever asks)
        self.stir = {h: np.random.default_rng(n).random((s.nl, len(edge))) * 2.0 ** -31 for n, h in enumerate((1, -1))}
        at = {int(c): i for i, c in enumerate(edge)}
        self.rim = {g: (np.full(len(edge), -1), np.full(len(edge), -1)) for g in (1, -1)}          # hand -> ([edge point] offset, N's edge point)
        for i, c in enumerate(edge):
            a, b = divmod(int(c), s.nj)
            for q, (u, v) in enumerate(self.off):
                if self.ok[q] and self.fit[q][a, b] and 0 <= a + u < s.ni and 0 <= b + v < s.nj and (a + u) * s.nj + b + v in at:
                    j = at[(a + u) * s.nj + b + v]
                    g = hand(i, j)
                    if g:
                        self.rim[g][0][i], self.rim[g][1][i] = q, j

    def alone(self, T, start):
        """T with the price of a leg by itself on every point but those its pad reaches at once"""
        T = T + self.single * self.step
        T[:, own_points(start)] -= self.single * self.step
        return T

    def alone_cost(self, pts, start):
        own = set(own_points(start))
        return self.single * self.step * sum(a[0] == b[0] and b[1] not in own for a, b in zip(pts, pts[1:]))

    def rims(self, one, two, rows, far=(), told=None):
        """{hand: [row, edge point]} the least that two legs (Asked) cost to walk together to there by that hand, SHUT on a row that is none of `rows`; on those of `far` no more than
        what each of the two costs by itself at the least (one_search.Rows.low). `told` (Told): kept there what every place of those rows costs"""
        at = {h: np.full((self.s.nl, len(self.edge)), SHUT) for h in self.rim}
        for r in rows:
            if r in far:
                for h, (q, j) in self.rim.items():
                    low = [leg.D.low()[self.edge] for leg in (one, two)]
                    at[h][r] = np.where(q >= 0, np.minimum(low[0] + low[1][np.maximum(j, 0)], SHUT), SHUT)
                continue
            for h, (rim, whole) in self.settle(one, two, r).items():
                q = self.rim[h][0]
                at[h][r] = rim[np.maximum(q, 0), np.arange(len(q))]
                if told is not None:
                    told.its((r, h), lambda whole=whole: whole)
        return at

    def settle(self, one, two, r, hands=(1, -1)):
        """{hand: ([offset, edge point] of each of `hands` the least the two cost together ON ROW r, P there and N its offset from it, N on that side of the way they go; the same of every point of the
        row)}: `one`, `two` the legs (Asked), D in them each leg's by itself. A pair keeps its hand: from where N stands the hand says which way the two are going, and that neither turns back nor has N
        pass before P's nose to its other side -- a way that crosses itself, found cheapest, was no way at all (pair_walk.rs)"""
        whole = np.ascontiguousarray
        legs = [(whole(q.T[r]), None if q.E is None else [whole(q.E[0][k][r]) for k in range(4)], whole(q.D[r])) for q in (one, two)]
        return dict(zip(hands, self.two.settle(r, list(hands), *legs)))

    def place(self, legs, found, r, h, i, most, enough=1 << 60):
        """THE CHEAPEST WAY OF THE TWO ON ROW r OUT AT EDGE POINT i by hand `h`, and nothing else (pair_place.rs): (was it enough to look at `enough` places of the lattice, (what it costs, [leg] (its points
        by itself, its via), [leg] those beside the other, what of the price is for walking it too far apart) or None: `most` or more). `legs`: [(leg (Asked), where it begins [(point, price)], does it
        stand on that row already, the points shut to it or None, what its way to each point of the pads' row and of r costs by itself at the least, but for so much)], `found`: what each place of r costs
        the two at the least"""
        q = int(self.rim[h][0][i])
        its = [(L.T, None if L.E is None else L.E[0], L.V, list(D), begins, stands, less, own_points(L.start), shut) for L, begins, stands, shut, D, less in legs]
        return self.two.place(r, h, q, int(self.edge[i]), found, its, self.s.go if self.leg_go is None else self.leg_go, self.single * self.step, most, float(self.far[q]), enough)


class Pairs:
    """Search's half for them"""

    def asked_end(self, end, L, net, walk, bare=False, rows=None):
        """one leg by itself as things stand, or on the bare array (Asked), its ways (`rows`: to those alone; None: each once it is read, one_search.Rows)"""
        s, start, more = end
        if bare:
            T, V, E = np.zeros((s.nl, s.n)), 0.0, None
            T[0][(s.whose != 0) & (s.whose != L.num)] = SHUT
        else:
            T, V, E = self.maps(s, L.num, net if net in self.shared else None)
        free, V = V, np.where(s.place(net), V + self.VIA + more, SHUT)
        self.asked += 1
        q = Asked(start, T, V if bare else self.via_there(s, net, V, free), E, walk.alone(T, start))
        q.D = s.ways(start, q.alone, q.V, E, (), walk.leg_go)[0] if rows is None else s.reach(start, q.alone, q.V, E=E, rows=rows, go=walk.leg_go)
        return q

    def steps_out(self, walk, legs):
        """the steps that a leg of a pair by itself takes out of a part, `legs` [(leg, its end there)]: a lane's (Side.go). But where, with nobody there, each of the two
        comes out by itself on the layer of their pads and yet nowhere beside the other -- a track that the board holds comes out between their balls and ends just
        past the last pads --, a leg may run along the outermost line of the lattice too, on that layer: past it is nothing where they could close up. Asked once a
        search, of what the board holds: every other pair has the ways that it had"""
        s = walk.s
        if s.go_apart is s.go:
            return s.go
        got = [self.asked_end(end, L, L.net, walk, True, [0]) for L, end in legs]
        if not all((q.D[0][walk.edge] < NONE).any() for q in got):
            return s.go
        rims = walk.rims(*got, [0])
        if any((rims[h][0][q >= 0] < NONE).any() for h, (q, _j) in walk.rim.items()):
            return s.go
        self.log(f'  ONE SEARCH: between the two balls of pair {" / ".join(str(L.key) for L, _end in legs)} at {s.name} the board holds copper to past the last pads: they may close up on the outermost line', flush=True)
        go = s.go.copy()
        go[:, 0] = s.go_apart[:, 0]
        return go

    def pair(self, k, bare=False):
        """the cheapest way of pair k as things stand, as Search.lane: P's ends in a lane's places, N's in its last field's 'leg': (its
        ends, its places on the rims, the hands, what the single stretches cost)"""
        P, g = self.lanes[k], self.gap_of[k]
        sides = [end[0] for end in P.ends]
        for e, W in enumerate(P.walk):
            if W.leg_go is None:
                W.leg_go = sides[e].go
                W.leg_go = self.steps_out(W, [(L, L.ends[e]) for L in (P, P.leg)])
        shut, g.shut = g.shut, g.shut and not bare          # (what no layer says of another: the ground's too, shut to the lanes for now or not -- its front shuts it below)
        rows = [sorted(set(p) & set(n)) for p, n in zip(g.rows(P), g.rows(P.leg))]
        g.shut = shut

        # (of more rows than a few what none costs less than is asked first, and each by itself once the choice falls on it: Choice.leave)
        far = [set() if bare or len([r for r in rs if r]) <= s.FEW else {r for r in rs if r} for s, rs in zip(sides, rows)]

        def walks():
            """(the legs each by itself, [end] {hand: [row, edge point] the least they cost to there, walking together}, [end] what each place of a row costs them: Walk.rims's `told`)"""
            got = [[self.asked_end(end, L, L.net, w, bare, None if f else r) for end, w, r, f in zip(L.ends, P.walk, rows, far)] for L in (P, P.leg)]
            told = [Told() for _W in P.walk]
            return got, [W.rims(got[0][e], got[1][e], rows[e], far[e], told[e]) for e, W in enumerate(P.walk)], told
        # (with nobody there both are the same all search long: what they cost to the edge is kept, and what was asked of a place to come out)
        bare_ = self._bare.get((k, str(rows))) if bare else None
        got, rims, told = walks() if bare_ is None else (None, bare_[0], None)
        done = {} if bare_ is None else bare_[1]
        if bare and bare_ is None:
            self._bare[k, str(rows)] = rims, done
        st, under = ({}, {}) if bare else (self.standing(k), self.unders(k))
        passes = None if bare else lambda sh, at, line=None: self.beside(sh, [], k, at, line) + (self.meeting(k, line) if line is not None and self.several else 0.0)
        fN = [np.stack([f[L] for L in s.lay]) for s, f in zip(sides, g.ends(P.leg))]

        def to_end(e, h, rows=slice(None)):
            """[row, edge point] what the two cost to come out at end e by hand h, with what the second leg's place there does"""
            W = P.walk[e]
            q, j = W.rim[h]
            return np.where(q[None] >= 0, np.minimum(rims[e][h][rows] + W.stir[h][rows] + fN[e][rows][:, np.maximum(j, 0)] + W.far[np.maximum(q, 0)], SHUT), SHUT)
        F = [{h: to_end(e, h) for h in W.rim} for e, W in enumerate(P.walk)]
        C = g.choice(P, st, under, passes, None if bare else self.at_least(k), None if bare else self.by_length(k, None), None if bare else self.owes_layer(k))
        hands = {hs: C.put(F[0][hs[0]], F[1][hs[1]], cross=hs[0] != hs[1], mate=[W.rim[h][1] for W, h in zip(P.walk, hs)]) for hs in ((1, 1), (-1, -1), (1, -1), (-1, 1))}

        def work_out(C, e, r):
            for h, row in P.walk[e].rims(got[0][e], got[1][e], [r], told=told[e]).items():
                rims[e][h][r] = row[r]
            for hs, t in hands.items():
                C.renew(t, e, r, to_end(e, hs[e], slice(r, r + 1))[0])
        C.leave({(e, r) for e, rs in enumerate(far) for r in rs}, work_out)
        if not bare:
            self.told_there(k, C, hands.values())
        got_, seen = {}, set()
        while True:             # (every question makes one place at one end dearer or answers: there are so many and no more)
            best = None
            for hs, h in hands.items():
                if hs not in got_:
                    got_[hs] = C.least(h)
                ch = got_[hs]
                if ch is not None and (best is None or ch[0] < best[0][0] - 1e-9):
                    best = ch, hs
            if best is None:
                return None
            (x, kind, a, b, dive, mid), hs = best
            # (the two legs of each end, laid together: asked where the choice falls, and never cheaper than each by itself. The end on the smaller lattice first: where it turns out dearer the
            # choice falls anew, and the end on the larger one, a question of some milliseconds on a long row of pins, need not be asked)
            its = [(e, sides[e].row[kind[e]], i, hs[e]) for e, i in ((0, a), (1, b))]
            for e, r, i, h_ in sorted(its, key=lambda t: sides[t[0]].n):
                key = e, r, i, h_
                if key in seen:
                    continue
                seen.add(key)
                if key not in done:
                    if got is None:
                        got, _rims, told = walks()
                    done[key] = self.together(sides[e], P.walk[e], got[0][e], got[1][e], r, i, h_, told[e])
                if done[key][0] > 1e-9:
                    for h in hands:
                        if h[e] == h_:
                            C.dearer(hands[h], e, r, i, done[key][0])
                            got_.pop(h, None)
                    break
            else:
                found = [done[key] for key in its]
                return x, kind[:2], [f[1] for f in found], (float(g.oa[a]), float(g.ob[kind[1]][b])), (a, b), \
                    {'via': {}, 'tip': kind[2], 'on': kind[3], 'dive': dive, 'thru': None, 'mid': mid,
                     'leg': ([f[2] for f in found], tuple(int(P.walk[e].rim[h_][1][i]) for e, _r, i, h_ in its), hs, sum(f[3] for f in found))}

    def begins(self, s, L, shut=None):
        """{point: (price, the points before it)} where leg L may begin by itself (Side.first), the points `shut` ([row * n + c], [c]) shut to it"""
        t, at = L.alone[0], None if shut is None else shut[0][:np.searchsorted(shut[0], s.n)]
        if at is None or not len(at):
            return s.first(L.start, L.alone, L.E)
        was = t[at]
        t[at] += SHUT
        got = s.first(L.start, L.alone, L.E)
        t[at] = was
        return got

    def both(self, W, legs, told, r, i, h, most, key=None):
        """(P's end, N's end, how many of their points each runs alone, what they pay for walking together too far apart, what it all costs) of their cheapest way, P out at edge point i of row r by
        hand h; None: `most` or more. `legs`: [(leg (Asked), where it begins (begins), None, the points shut to it or None) or, of one that stands (held_to), (leg, the prices {c: ..} of the points on row r
        it may go on from, its way to there (points, via), None)]; `told` (Told); `key` (which leg stands, row, hand, its via, its way), where one does"""
        q = W.rim[h][0][i]
        its = [(L, [(c, x[0] if way is None else x) for c, x in on.items()], way is not None, shut) for L, on, way, shut in legs]

        def look(D, found, less, enough=1 << 60):
            return W.place([(*t, d, x) for t, d, x in zip(its, D, less)], found, r, h, i, most, enough)

        def as_found():
            return [(L.D[0], L.D[r]) for L, *_ in legs], told.its((r, h), lambda: W.settle(legs[0][0], legs[1][0], r, (h,))[h][1])
        got = look(*as_found(), (0.0, 0.0))[1] if key is None else self.round_it(W, legs, told, r, h, q, i, most, key, look, as_found)
        if got is None:
            return None
        x, alone, beside, far = got
        ends, n = [], []
        for (_L, on, way, _shut), (pts, v), p in zip(legs, alone, beside):
            if way is None:
                pts = [(0, c) for c in on[pts[0][1]][1]] + pts
            else:
                # (on from a point of the way it was found on, and that way to there: another as cheap to it would take another via)
                stood, v = way
                pts = stood[:max(k for k, t in enumerate(stood) if t == pts[0]) + 1] + pts[1:]
            ends.append((pts + [(r, c) for c in p[1:]], v))
            n.append(len(pts))
        return *ends, n, far, x

    def round_it(self, W, legs, told, r, h, q, i, most, key, look, as_found):
        """`both` of a leg that is held to its way and one that goes round it. LOOKED FOR BACK FROM THE ONE PLACE by what the two were found to cost (Walk.place), which is next to nothing where little is in
        the way. Where much is -- both had one via, somebody else has to be put off -- that looks at half the lattice, and so again for the next place. Then what the other leg and the two cost with that
        one kept off A STRETCH of the first's way is settled for every place of the row: its way to its via, or all of it where it has none. No way that goes on from there leaves more room, so
        each such is looked for by that; where one is too far off again, by what it costs off all of its own, and at last with the first leg held to it"""
        k, _r, _h, v, pts = key
        s, known, n = W.s, told.off[key[:4]], ENOUGH * W.s.n
        less = [LATER * len(pts) if m == k else 0.0 for m in (0, 1)]
        off = max((f for f in known if pts[:len(f)] == f), key=len, default=None)
        if off is None:
            sure, got = look(*as_found(), less, n)
            if sure:
                return got
            off = pts[:pts.index((0, v)) + 1] if r else pts
            known.append(off)
        held = False
        while True:
            name = *key[:4], off, held
            if name in told.rim and told.rim[name][q, i] - (0.0 if held else less[k]) >= most + 1e-6:
                return None
            D, found = told.its(name, lambda off=off, held=held, name=name: self.settled_off(W, legs, off, held, told, name))
            L = legs[k][0]
            sure, got = look([D[0] if held else (L.D[0], L.D[r]), D[-1]][::-1 if k else 1], found, (0.0, 0.0) if held else less, 1 << 60 if held else n)
            if sure:
                return got
            held = off == pts
            if not held:
                off = pts
                known.append(off)

    def settled_off(self, W, legs, off, held, told, name):
        """([leg L's ways, where it is `held` to its own,] what the other leg's way to each point of the pads' row and of row r costs by itself off the stretch `off` of L's, what each place of r costs the
        two then), settled over all of the two rows; what that says of the rim: told.rim's `name`"""
        k, r, h, v, *_ = name
        s, (L, on, _way, _no), o = W.s, legs[k], legs[1 - k][0]
        st, sv = s.shadow(self.bare(s, list(off), L.start), v)
        q, D = Asked(o.start, SomeRows((x, o.T[x].copy()) for x in (0, r)), o.V.copy(), o.E, SomeRows((x, o.alone[x].copy()) for x in (0, r))), []
        for x in {0, r}:
            a, b = np.searchsorted(st, (x * s.n, (x + 1) * s.n))
            q.T[x][st[a:b] - x * s.n] += SHUT
            q.alone[x][st[a:b] - x * s.n] += SHUT
        q.V[sv] += SHUT
        q.D = s.reach(o.start, q.alone, q.V, E=o.E, rows=[r], go=W.leg_go)
        if held:
            L = Asked(L.start, L.T, L.V, L.E, L.alone)
            L.D = SomeRows({r: s.through(on, r, L.alone, L.E, W.leg_go)})
            D = [(L.D[r], L.D[r])]
        told.rim[name], found = W.settle(*(L, q)[::-1 if k else 1], r, (h,))[h]
        return [*D, (q.D[0], q.D[r])], found

    def held_to(self, L, pts, v, r):
        """leg L (Asked) held to the way `pts` it was found on, from any point of which on row r it may go on by itself -- but from none in the middle of a long
        first step out of its ball (one_sides.starts): that step is one piece, its copper and its price asked for whole --, as `both` is asked of it"""
        k, first = max((k for k, x in enumerate(pts) if x == (0, v)), default=0) if r else 0, self.begun(pts, L.start)
        within = range(1, len(first[2]) if first else 1)
        # (of two ways on as cheap the one that leaves later: along the copper that stands)
        return L, {c: float(L.D[a][c]) - LATER * n for n, (a, c) in enumerate(pts[k:]) if a == r and L.D[a][c] < NONE and k + n not in within}, (list(pts), v), None

    def together(self, s, W, one, two, r, i, h, told):
        """(what it costs more than found, P's end, N's end, what their single stretches cost) for the pair to come out on row r at edge point i by hand h: as found where its
        legs do not meet; else one of them stands, as far as it runs alone, and the other is asked again round it, the cheaper way about. `told` (Told)"""
        def meet(one_, two_):
            (pts, v), (pts2, v2) = one_, two_
            return s.in_shadow(self.bare(s, pts, one.start), v, self.bare(s, pts2, two.start), v2)

        def alone(ends, n, far):
            return far + sum(W.alone_cost(e[0][:m], q.start) for e, m, q in zip(ends, n, (one, two)))
        *ends, n, far, was = self.both(W, [(L, self.begins(s, L), None, None) for L in (one, two)], told, r, i, h, SHUT)
        if not meet(*ends):
            return 0.0, *ends, alone(ends, n, far)
        best = SHUT, None, None, 0.0
        for k, (L, o) in enumerate(((one, two), (two, one))):
            pts, v = ends[k][0][:n[k]], ends[k][1]
            while best[0] > 1e-9:
                shut = s.shadow(self.bare(s, pts, L.start), v)
                got = self.both(W, [self.held_to(L, pts, v, r), (o, self.begins(s, o, shut), None, shut)][::-1 if k else 1], told, r, i, h, min(NONE, was + best[0]), (k, r, h, v, tuple(pts)))
                if got is None:
                    break
                *e2, n2, far, x = got
                if not meet(*e2):
                    best = max(0.0, x - was), *e2, alone(e2, n2, far)
                    break
                # (it went on alone into the other's way: with that stretch there too, as long as it grows)
                if n2[k] <= len(pts):
                    break
                pts, v = e2[k][0][:n2[k]], e2[k][1]
        return best

    def legs(self, k):
        return self.lanes[k].legs if k in self.lanes else 1

    def other_leg(self, k, net, cu):
        """does copper `cu` of a party of `net` shut out a track or a via of pair k's leg that is of another net (its own leg is none to it)"""
        for s, c in cu:
            st, sv = set(c[3][0].tolist()), set(c[3][1].tolist())
            for s2, (t, v, n, *_sh) in self.cu[k][0]:
                if s2 is s and n != net and (any(r * s.n + q in st for r, q in t) or v is not None and v in sv):
                    return True
        return False

    def legs_copper(self, k, w):
        """[(side, (tracks, via, net, shadow))] of pair k's way w: a piece a leg, their shadow on each side one, with the first of them -- but each leg's by itself where
        its line has another lane: that other's leg of its net goes over it, and not over its mate's"""
        P, by = self.lanes[k], {}
        if {P.net, P.leg.net} & self.shared:
            return self.opened([c for L, ends in ((P, w[2]), (P.leg, w[5]['leg'][0])) for (s, st, _m), (pts, v) in zip(L.ends, ends) for c in s.shadows(self.bare(s, pts, st), v, L.net)]
                               + [(S2, ([], None, P.net, sh)) for S2, sh in self.beyond(k, w)])
        for L, ends in ((P, w[2]), (P.leg, w[5]['leg'][0])):
            for (s, st, _m), (pts, v) in zip(L.ends, ends):
                for S2, c in s.shadows(self.bare(s, pts, st), v, L.net):
                    by.setdefault(id(S2), (S2, []))[1].append(c)
        for S2, sh in self.beyond(k, w):
            by.setdefault(id(S2), (S2, []))[1].append(([], None, P.net, sh))
        out, none = [], np.zeros(0, np.int64)
        for S2, cs in by.values():
            one = tuple(np.unique(np.concatenate([c[3][q] for c in cs])).astype(np.int64) for q in (0, 1))
            for n, (tr, v, net, _sh) in enumerate(cs):
                if n == 0 or tr or v is not None:
                    out.append((S2, (tr, v, net, one if n == 0 else (none, none))))
        return out

    def other_leg_copper(self, k, leg):
        """[(side, (tracks, via, net, shadow))] of the leg of lane k that is not `leg` (1: the pair's second); none where it is no pair"""
        P, w = self.lanes[k], self.way[k]
        if P.legs != 2:
            return []
        L, ends = (P, w[2]) if leg else (P.leg, w[5]['leg'][0])
        return [c for (s, st, _m), (pts, v) in zip(L.ends, ends) for c in s.shadows(self.bare(s, pts, st), v, L.net)]

    def leg_own(self, k):
        """what the other leg of pair k costs by itself, by its way now, the single stretches of both, and a change of sides"""
        P, w = self.lanes[k], self.way[k]
        ends, places, hs, single = w[5]['leg']
        fN, x = self.gap_of[k].front(P.leg), single + (0.0 if hs[0] == hs[1] else w[5]['dive'])
        for e, ((s, start, more), (pts, v), j) in enumerate(zip(P.leg.ends, ends, places)):
            x += self.walked(s, pts, start) + (self.VIA + float(more[v]) if v is not None and self.pays_via(k, s, v, P.leg.net) else 0.0) + float(fN[e][w[1][e]][j])
        return x
