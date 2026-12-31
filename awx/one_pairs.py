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

import ends_kernels
from ends_kernels import SomeRows, rows_of
from held import Held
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


class Wide:
    """arrays [.., i, j] with SHUT all round them, `p` points wide: at(di, dj) is the array at (i + di, j + dj), SHUT where that is no point, no copy"""
    __slots__ = ('A', 'p')

    def __init__(self, p, shape, A=SHUT):
        self.p, self.A = p, np.full((*shape[:-2], shape[-2] + 2 * p, shape[-1] + 2 * p), SHUT)
        self.at(0, 0)[...] = A

    def at(self, di, dj):
        p, (ni, nj) = self.p, self.A.shape[-2:]
        return self.A[..., p + di:ni - p + di, p + dj:nj - p + dj]


class Kept:
    """THE ANSWERS OF ONE PAIR'S QUESTIONS AT ONE END (Pairs.together) as long as it is asked: what each says of the rim, `rim` {question: ..}, small, for
    good -- by that alone the most are ruled out --, and the whole of it, by which a way is traced back, some megabytes on a long row, of the last ones asked
    as far as HELD bytes go. WHAT GOES IS PACKED, a twentieth of it, and kept as far again: one question goes round among more answers than a few, the one that
    stood longest is the next one wanted, and nine in ten were worked out anew"""
    HELD = 1 << 26

    def __init__(self):
        self.rim, self.small = {}, Held(self.HELD)
        # (told of the one store alone: a store that knows itself is freed when somebody looks for such, hundreds of megabytes a question later)
        self.whole = Held(self.HELD, gone=lambda key, got, small=self.small: small(key, lambda: packed(key[1], *got)))

    def __call__(self, key, ask):
        """the answer to `key` whole (its legs, `told`, what it was asked with), or packed (packed), or asked now"""
        return self.whole(key, ask) if key in self.whole.its or key not in self.small.its else self.small(key, None)


def packed(r, legs, told, shut):
    """an answer (Pairs.together) on row r as little of it as a way is traced back by: of each leg what it cost to come to each point, on that row and the pads'; of
    the two together ONE BYTE A POINT, how they came there (Walk.back's own questions, in its order): 1 they first stand beside one another here, 2 and 4 by the
    first and the second way along, from 8 on by which turn. The rest is the question's own with `shut` (the points of what stands) shut"""
    marks = {}
    for h, (D, init, side, turns, _at) in told.items():
        M = []
        for q in range(4):
            d = D[q][0]
            m = (d >= init[q][0] - 1e-6).astype(np.uint8)

            def by(q0, at, cost):
                """[i, j] whether the two came from offset q0, P `at` off, at that cost"""
                a, b = at
                ni, nj = d.shape
                P = np.full_like(d, SHUT)
                P[max(0, -a):ni - max(0, a), max(0, -b):nj - max(0, b)] = D[q0][0][max(0, a):ni + min(0, a), max(0, b):nj + min(0, b)]
                return (P < NONE) & (np.abs(P + cost[0] - d) < 1e-5)
            for n, (k, cost) in enumerate(side[q]):
                m |= by(q, (-WAYS[k][0], -WAYS[k][1]), cost).astype(np.uint8) << (1 + n)
            turned = np.zeros_like(m)
            for t, (q0, q2, at, cost, _p, _n) in enumerate(turns):
                if q2 == q:
                    turned[(turned == 0) & by(q0, at, cost)] = t + 1
            M.append(m | turned << 3)
        marks[h] = M, [[k for k, _c in ks] for ks in side], [(q0, at, p, n) for q0, _q2, at, _c, p, n in turns]
    return {'marks': marks, 'shut': shut, 'legs': [it if len(it) == 3 else (it[2][0], it[2][r]) for it in legs]}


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
        self.loose = [d[a] > most + 1e-6 for a in (0, 0, 1, 1)]
        self.far = np.array([single * (d[a] - apart) if x and d[a] < math.inf else 0.0 for a, x in zip((0, 0, 1, 1), self.loose)])
        self.step = sum(h) / 2
        self.by = [single * self.step if x else 0.0 for x in self.loose]            # (a step of one leg beside the other so)
        # (a step to a point by way k, by the point it comes to; the farthest one turn looks: two offsets)
        self.wide = 2 * max(k) + 1
        if s.into is None:
            s.into = [Wide(1, s.go[w].shape, s.go[w]).at(-a, -b).copy() for w, (a, b) in enumerate(WAYS)]      # (every pair's of this side the same)
        self.go = s.into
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
        own = [q for c, _x, p, o in start for q in (c, *p, *o)]
        if isinstance(T, SomeRows):
            return SomeRows((r, self.alone(t[None], start)[0]) for r, t in T.items())
        T = T + self.single * self.step
        T[:, own] -= self.single * self.step
        return T

    def alone_cost(self, pts, start):
        own = {q for c, _x, p, o in start for q in (c, *p, *o)}
        return self.single * self.step * sum(a[0] == b[0] and b[1] not in own for a, b in zip(pts, pts[1:]))

    def arrive(self, T, E, rows):
        """[way][row, i, j] what the step costs a leg that comes to (i, j) by that way"""
        size, out = (self.s.ni, self.s.nj), []
        T = rows_of(T, rows, size)
        for k in range(4):
            x = rows_of(self.go[k], rows, size) + T
            if E is not None:
                x += rows_of(E[0][k], rows, size)
            out.append(Wide(self.wide, T.shape, x))
        return out

    def settle(self, one, two, rows=None, hands=(1, -1)):
        """{hand: [offset][row, i, j]} of each of `hands` the least the two cost together, P there and N its offset from it, N on that side of the way they go: `one`, `two`
        (D, T, E) of the legs, D [row, c] each leg's by itself; `rows`: on those alone -- they walk on one. Kept with what it takes to trace a way back.
        A pair keeps its hand: from where N stands the hand says which way the two are going, and that neither turns back nor has N pass before P's nose to its
        other side -- a way that crosses itself, found cheapest, was no way at all"""
        s, rows = self.s, list(range(self.s.nl)) if rows is None else rows
        aP, aN = self.arrive(*one[1:], rows), self.arrive(*two[1:], rows)
        dP, dN = (rows_of(x[0], rows, (s.ni, s.nj)) for x in (one, two))
        shape = dP.shape
        wN = Wide(self.wide, shape, dN)

        def least(x, more=0.0, on=None):
            """x + more, no more than SHUT, in x itself; SHUT but where `on` says"""
            x += more
            np.minimum(x, SHUT, out=x)
            if on is not None:
                x[:, ~on] = SHUT
            return x
        init = [least(dP + wN.at(u, v), 0.0, None if every else fit) if ok else np.full(shape, SHUT) for (u, v), ok, every, fit in zip(self.off, self.ok, self.every, self.fit)]
        across = lambda k, u, v: WAYS[k][0] * v - WAYS[k][1] * u            # noqa: E731  (over 0: N, `(u, v)` off, is on the left of way k)
        side = {h: [[(k, least(aP[k].at(0, 0) + aN[k].at(u, v), 2 * by)) for k in ((2, 3) if v == 0 else (0, 1)) if across(k, u, v) * h > 0]
                    for (u, v), by in zip(self.off, self.by)] for h in (g * self.turned for g in hands)}
        sums, (ni, nj) = {}, shape[-2:]

        def steps(A, k, n, at):
            """the last n steps by way k of a leg that ends them `at` (di, dj) from here: summed once for all the places they are asked from"""
            key = A is aP, k, n
            if key not in sums:
                X, (a, b) = A[k].A, WAYS[k]
                i, j = (n - 1) * max(a, 0), (n - 1) * max(b, 0)
                to_i, to_j = X.shape[-2] - (n - 1) * abs(a) + i, X.shape[-1] - (n - 1) * abs(b) + j
                x = X[..., i:to_i, j:to_j] + 0.0
                for t in range(1, n):
                    x += X[..., i - t * a:to_i - t * a, j - t * b:to_j - t * b]
                sums[key] = x, self.wide - i, self.wide - j
            x, i, j = sums[key]
            i, j = i + at[0], j + at[1]
            return x[..., i:i + ni, j:j + nj]

        def both_ways(x, y, more):
            x = x + y
            x += more
            return x
        turns = {h: [] for h in side}   # hand: (offset before, after, where P stood before, from here; the cost; P's steps, N's: [(way, how many)])
        for q, (u, v) in enumerate(self.off):
            if not self.ok[q]:
                continue
            n, w = abs(u) + abs(v), WAYS.index(((u > 0) - (u < 0), (v > 0) - (v < 0)))
            back = w ^ 1
            for k in ((2, 3) if v == 0 else (0, 1)):
                h = 1 if across(k, u, v) > 0 else -1
                if h not in turns:
                    continue
                a, b = WAYS[k]
                m = abs(self.off[2 if v == 0 else 0][0]) + abs(self.off[2 if v == 0 else 0][1])
                # (toward N: N stands, P goes past it and round behind)
                q2 = self.off.index((-m * a, -m * b))
                if self.ok[q2]:
                    turns[h].append((q, q2, (-u - m * a, -v - m * b), both_ways(steps(aP, w, n, (0, 0)), steps(aP, k, m, (-u, -v)), (m + n) * max(self.by[q], self.by[q2])), ((k, m), (w, n)), ()))
                # (away from it: P stands, N goes round)
                q2 = self.off.index((m * a, m * b))
                if self.ok[q2]:
                    turns[h].append((q, q2, (0, 0), both_ways(steps(aN, back, n, (m * a, m * b)), steps(aN, k, m, (u + m * a, v + m * b)), (m + n) * max(self.by[q], self.by[q2])), (), ((k, m), (back, n))))
        # (round a turn to where they may stand so)
        turns = {h: [(q, q2, at, c if self.every[q2] else np.where(self.fit[q2], c, SHUT), p, n) for q, q2, at, c, p, n in ts] for h, ts in turns.items()}
        self.told, out = {}, {}
        for g in hands:
            h = g * self.turned
            out[g] = self.walked(shape, init, side[h], turns[h], len(rows))
            self.told[g] = out[g], init, side[h], turns[h], {r: n for n, r in enumerate(rows)}
        return out

    def take(self):
        """`told`, no longer kept here: tens of megabytes a pair and end, long after it was laid"""
        told, self.told = self.told, None
        return told

    def walked(self, shape, init, side, turns, rows):
        """[offset][row, i, j] the least from `init` on, along `side` and round `turns` (settle; ends_kernels.walk_pairs: the same sums in the same order)"""
        wide = [Wide(self.wide, shape, d) for d in init]
        D = [w.at(0, 0) for w in wide]
        if ends_kernels.walk_pairs is not None:
            whole = np.ascontiguousarray
            ends_kernels.walk_pairs([w.A for w in wide], self.wide, [bool(o) for o in self.ok],
                                    [[(1 if WAYS[k][0] else 2, sum(WAYS[k]) > 0, whole(c)) for k, c in s] for s in side],
                                    [(q, q2, (int(at[0]), int(at[1])), whole(c)) for q, q2, at, c, _p, _n in turns], SHUT)
            return D
        runs = []
        for q in range(4):
            r = []
            for k, c in side[q]:
                ax = 1 if WAYS[k][0] else 2
                fwd = WAYS[k][0] + WAYS[k][1] > 0
                turned = (lambda A: A) if fwd else (lambda A: A[:, ::-1]) if ax == 1 else (lambda A: A[:, :, ::-1])
                cs = turned(c).copy()
                cs[(slice(None),) * ax + (0,)] = 0.0
                r.append((ax, turned(D[q]), np.cumsum(cs, axis=ax)))
            runs.append(r)
        # (the offsets something new has come to, {it: ([row] on which, the least of that)}: the cheapest first walked on along, then round its turns)
        todo = {q: (np.ones(rows, bool), float(D[q].min())) for q in range(4) if self.ok[q]}
        for _ in range(400):
            q = min(todo, key=lambda q_: todo[q_][1], default=None)
            if q is None:
                break
            on, _x = todo.pop(q)
            on = slice(None) if on.all() else np.flatnonzero(on)
            for ax, d, cs in runs[q]:
                c = cs[on]
                x = d[on] - c
                np.minimum.accumulate(x, axis=ax, out=x)
                x += c
                d[on] = np.minimum(d[on], x)
            for q0, q2, at, c, _p, _n in turns:
                if q0 == q:
                    d0 = D[q2][on]
                    d = np.minimum(d0, wide[q].at(*at)[on] + c[on])
                    new = d0 - d >= 1e-6
                    got = new.any((1, 2))
                    if got.any():
                        was = todo.get(q2, (np.zeros(rows, bool), SHUT))
                        was[0][on] |= got
                        todo[q2] = was[0], min(was[1], float(d[new].min()))
                    D[q2][on] = d
        return D

    def back(self, told, h, q, r, c):
        """(P's points, N's) [c] of the stretch they walk together to P at c on row r, offset q, from the place they first stand beside one
        another on, and what of its price is for walking it too far apart; `h` the hand they come out by. `told` packed: by its marks"""
        if 'marks' in told:
            return self.back_by(*told['marks'][h], q, c)
        D, init, side, turns, at_ = told[h]
        r = at_[r]
        s, P, N, last = self.s, [], [], None
        i, j = divmod(int(c), s.nj)
        u, v = self.off[q]
        P, N, far = [(i, j)], [(i + u, j + v)], float(self.far[q])
        for _ in range(8 * (s.ni + s.nj)):
            d = float(D[q][r, i, j])
            if d >= float(init[q][r, i, j]) - 1e-6:
                return [a * s.nj + b for a, b in P[::-1]], [a * s.nj + b for a, b in N[::-1]], far
            got = None
            for k, cost in sorted(side[q], key=lambda t: t[0] != last):
                a, b = i - WAYS[k][0], j - WAYS[k][1]
                if 0 <= a < s.ni and 0 <= b < s.nj and D[q][r, a, b] < NONE and abs(float(D[q][r, a, b] + cost[r, i, j]) - d) < 1e-5:
                    got = q, a, b, [(k, 1)], [(k, 1)]
                    last = k
                    break
            if got is None:
                for q0, q2, at, cost, stP, stN in turns:
                    a, b = i + at[0], j + at[1]
                    if q2 == q and 0 <= a < s.ni and 0 <= b < s.nj and D[q0][r, a, b] < NONE and abs(float(D[q0][r, a, b] + cost[r, i, j]) - d) < 1e-5:
                        got, last = (q0, a, b, stP, stN), None
                        break
            if got is None:
                raise RuntimeError(f'one_pairs: {s.name}: the way of two to row {r} point {(i, j)} does not trace back')
            far += max(self.by[q], self.by[got[0]]) * sum(n for _k, n in (*got[3], *got[4]))
            q, i, j, stP, stN = got
            for L, steps in ((P, stP), (N, stN)):
                for k, n in reversed(steps):
                    for _t in range(n):
                        L.append((L[-1][0] - WAYS[k][0], L[-1][1] - WAYS[k][1]))
        raise RuntimeError(f'one_pairs: {s.name}: the way of two never begins')

    def back_by(self, marks, along, turns, q, c):
        """`back` by the marks of a packed answer, step for step the same"""
        nj, last, far = self.s.nj, None, float(self.far[q])
        i, j = divmod(int(c), nj)
        P, N = [(i, j)], [(i + self.off[q][0], j + self.off[q][1])]
        while True:
            m = int(marks[q][i, j])
            if m & 1:
                return [a * nj + b for a, b in P[::-1]], [a * nj + b for a, b in N[::-1]], far
            k = next((k for n, k in sorted(enumerate(along[q]), key=lambda t: t[1] != last) if m & 2 << n), None)
            if k is not None:
                q0, at, stP, stN = q, (-WAYS[k][0], -WAYS[k][1]), [(k, 1)], [(k, 1)]
            elif m >> 3:
                q0, at, stP, stN = turns[(m >> 3) - 1]
            else:
                raise RuntimeError(f'one_pairs: {self.s.name}: the way of two to point {(i, j)} does not trace back')
            last = k
            far += max(self.by[q], self.by[q0]) * sum(n for _k, n in (*stP, *stN))
            q, i, j = q0, i + at[0], j + at[1]
            for L, steps in ((P, stP), (N, stN)):
                for w, n in reversed(steps):
                    for _t in range(n):
                        L.append((L[-1][0] - WAYS[w][0], L[-1][1] - WAYS[w][1]))


class Pairs:
    """Search's half for them"""

    def asked_end(self, end, L, net, walk, bare=False, rows=None):
        """[start, T, V, E, D] of one leg by itself as things stand, or on the bare array, its price for being alone in T and D"""
        s, start, more = end
        if bare:
            T, V, E = np.zeros((s.nl, s.n)), 0.0, None
            T[0][(s.whose != 0) & (s.whose != L.num)] = SHUT
        else:
            T, V, E = self.maps(s, L.num, net if net in self.shared else None)
        free, V = V, np.where(s.place(net), V + self.VIA + more, SHUT)
        return self.led(s, walk, [start, T, V if bare else self.via_there(s, net, V, free), E], rows)

    def led(self, s, walk, q, rows=None):
        self.asked += 1
        start, T, V, E = q[:4]
        alone = walk.alone(T, start)
        return [start, T, V, E, s.reach(start, alone, V, E=E, rows=rows, go=walk.leg_go), alone]

    def steps_out(self, walk, legs):
        """the steps that a leg of a pair by itself takes out of a part, `legs` [(leg, its end there)]: a lane's (Side.go). But where, with nobody there, each of the two
        comes out by itself on the layer of their pads and yet nowhere beside the other -- a track that the board holds comes out between their balls and ends just
        past the last pads --, a leg may run along the outermost line of the lattice too, on that layer: past it is nothing where they could close up. Asked once a
        search, of what the board holds: every other pair has the ways that it had"""
        s = walk.s
        if s.go_apart is s.go:
            return s.go
        got = [self.asked_end(end, L, L.net, walk, True, [0]) for L, end in legs]
        if not all((q[4][0][walk.edge] < NONE).any() for q in got):
            return s.go
        walked = walk.settle(*((q[4], q[1], q[3]) for q in got), rows=[0])
        walk.take()
        a, b = np.divmod(walk.edge, s.nj)
        if any((np.stack(walked[h])[np.maximum(q, 0), 0, a, b][q >= 0] < NONE).any() for h, (q, _j) in walk.rim.items()):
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

        def walks():
            """(the legs each by itself, [end] what it takes to trace the two back walking together, [end] {hand: [row, edge point] the least they cost to there})"""
            got, told, rims = [[self.asked_end(end, L, L.net, w, bare, r) for end, w, r in zip(L.ends, P.walk, rows)] for L in (P, P.leg)], [], []
            for e, (s, W) in enumerate(zip(sides, P.walk)):
                walked = W.settle(*((q[4], q[1], q[3]) for q in (got[0][e], got[1][e])), rows=rows[e])
                told.append(W.take())
                at = {}
                for h, (q, _j) in W.rim.items():
                    D = np.full((4, s.nl, s.ni, s.nj), SHUT)
                    D[:, rows[e]] = np.stack(walked[h])
                    a, b = W.edge // s.nj, W.edge % s.nj
                    at[h] = D[np.maximum(q, 0), :, a, b].T
                rims.append(at)
            return got, told, rims
        # (with nobody there both are the same all search long: what they cost to the edge is kept, and what was asked of a place to come out)
        bare_ = self._bare.get((k, str(rows))) if bare else None
        got, told, rims = walks() if bare_ is None else (None, None, bare_[0])
        done = {} if bare_ is None else bare_[1]
        if bare and bare_ is None:
            self._bare[k, str(rows)] = rims, done
        st, under = ({}, {}) if bare else (self.standing(k), self.unders(k))
        passes = None if bare else lambda sh, at, line=None: self.beside(sh, [], k, at, line) + (self.meeting(k, line) if line is not None and self.several else 0.0)
        fN = g.ends(P.leg)
        F = []
        for e, (s, W) in enumerate(zip(sides, P.walk)):
            f = np.stack([fN[e][L] for L in s.lay])
            F.append({h: np.where(q[None] >= 0, np.minimum(rims[e][h] + f[:, np.maximum(j, 0)] + W.far[np.maximum(q, 0)], SHUT), SHUT) for h, (q, j) in W.rim.items()})
        C = g.choice(P, st, under, passes, None if bare else self.at_least(k), None if bare else self.by_length(k, None), None if bare else self.owes_layer(k))
        hands = {hs: C.put(F[0][hs[0]], F[1][hs[1]], cross=hs[0] != hs[1], mate=[W.rim[h][1] for W, h in zip(P.walk, hs)]) for hs in ((1, 1), (-1, -1), (1, -1), (-1, 1))}
        if not bare:
            self.told_there(k, C, hands.values())
        got_, seen, kept = {}, set(), (Kept(), Kept())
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
                        got, told, _rims = walks()
                    done[key] = self.together(sides[e], P.walk[e], got[0][e], got[1][e], told[e], r, i, h_, kept[e])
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

    def both(self, s, W, one, two, told, r, i, h):
        """(P's end, N's end, how many of their points each runs alone, what they pay for walking together too far apart) as found, P out at edge
        point i of row r by hand h"""
        pP, pN, far = W.back(told, h, int(W.rim[h][0][i]), r, int(W.edge[i]))
        ends, n = [], []
        for q, p in ((one, pP), (two, pN)):
            c = p[0]
            if len(q) > 6:
                # (a leg that stands: on from a point of the way it was found on, and that way to there: another as cheap to it would take another via)
                on = s.back(q[6], q[4][r], r, q[5], q[3], c, W.leg_go)
                stood, v = q[7]
                pts = stood[:max(k for k, x in enumerate(stood) if x == (r, on[0][1])) + 1] + on[1:]
            else:
                pts, v = s.trace(q[0], q[4], q[5], q[2], r, c, q[3], W.leg_go)
            ends.append((pts + [(r, x) for x in p[1:]], v))
            n.append(len(pts))
        return ends, n, far

    def unpacked(self, s, W, legs, got, r):
        """(P's record, N's, `told`) of an answer whole or packed, from what the question's own `legs` hold: of the leg that stands its row's prices, where it may go on from and its way,
        of the other its tables with the points that one shuts -- made again for a packed one"""
        whole, out = not isinstance(got, dict), []
        for L, it in zip(legs, got[0] if whole else got['legs']):
            if len(it) == 3:
                out.append([*L[:4], {r: it[0]}, L[5], *it[1:]])
                continue
            if whole:
                T, V, D, alone = it
            else:
                (T, V), D = self.shut_to(s, L, got['shut'], r), SomeRows({0: it[0], r: it[1]})
                alone = W.alone(T, L[0])
            out.append([L[0], T, V, L[3], D, alone])
        return *out, got[1] if whole else got

    @staticmethod
    def shut_to(s, q, shut, r):
        """(T on the pads' row and on row r, V) of leg record q (asked_end), the points `shut` ([row * n + c], [c]) shut"""
        (st, sv), T, V = shut, SomeRows((x, q[1][x].copy()) for x in dict.fromkeys((0, r))), q[2].copy()
        for x, t in T.items():
            a, b = np.searchsorted(st, (x * s.n, (x + 1) * s.n))
            t[st[a:b] - x * s.n] += SHUT
        V[sv] += SHUT
        return T, V

    def held_to(self, s, q, pts, v, r, go=None):
        """leg record q (led) held to the way `pts` it was found on, from any point of which on row r it may go on by itself -- but from none in the middle of a long
        first step out of its ball (one_sides.starts): that step is one piece, its copper and its price asked for whole"""
        D = q[4]
        k, first = max((k for k, x in enumerate(pts) if x == (0, v)), default=0) if r else 0, self.begun(pts, q[0])
        within = range(1, len(first[2]) if first else 1)
        # (of two ways on as cheap the one that leaves later: along the copper that stands)
        seeds = {c: float(D[a][c]) - 1e-4 * n for n, (a, c) in enumerate(pts[k:]) if a == r and D[a][c] < NONE and k + n not in within}
        return [*q[:4], SomeRows({r: s.through(seeds, r, q[5], q[3], go)}), q[5], seeds, (list(pts), v)]

    def together(self, s, W, one, two, told, r, i, h, kept):
        """(what it costs more than found, P's end, N's end, what their single stretches cost) for the pair to come out so: as found where its
        legs do not meet; else one of them stands, as far as it runs alone, and the other is asked again round it, the cheaper way about. `kept` (Kept):
        what was asked so for one place to come out answers for every other on that row, as long as the leg that stands is the same"""
        def meet(ends):
            (pts, v), (pts2, v2) = ends
            return s.in_shadow(self.bare(s, pts, one[0]), v, self.bare(s, pts2, two[0]), v2)

        def alone(ends, n, far):
            return far + sum(W.alone_cost(e[0][:m], q[0]) for e, m, q in zip(ends, n, (one, two)))
        ends, n, far = self.both(s, W, one, two, told, r, i, h)
        if not meet(ends):
            return 0.0, *ends, alone(ends, n, far)
        q, at = int(W.rim[h][0][i]), divmod(int(W.edge[i]), s.nj)
        was, best = float(told[h][0][q][told[h][4][r], at[0], at[1]]), (SHUT, None, None, 0.0)
        for k, (L, o) in enumerate(((one, two), (two, one))):
            pts, v = ends[k][0][:n[k]], ends[k][1]
            while True:
                key = k, r, tuple(pts), v, h            # (by this hand alone: the way of the leg that stands was found by it, and by the other it is another)

                def ask(k=k, L=L, o=o, pts=pts, v=v):
                    shut = s.shadow(self.bare(s, pts, L[0]), v)
                    stood, asked = self.held_to(s, L, pts, v, r, W.leg_go), self.led(s, W, [o[0], *self.shut_to(s, o, shut, r), o[3]], [r])
                    # (kept is what is the answer's own: the tables of the two legs as they were asked first are there as long as the question)
                    way = 1 if k == 0 else -1
                    W.settle(*((x[4], x[1], x[3]) for x in (stood, asked)[::way]), rows=[r], hands=(h,))
                    return ((stood[4][r], *stood[6:]), (asked[1], asked[2], asked[4], asked[5]))[::way], W.take(), shut
                if key not in kept.rim:
                    a, b = W.edge // s.nj, W.edge % s.nj
                    kept.rim[key] = [d[0, a, b] for d in kept(key, ask)[1][h][0]]
                x = float(kept.rim[key][q][i])
                if x >= NONE or x - was >= best[0]:
                    break
                e2, n2, far = self.both(s, W, *self.unpacked(s, W, (one, two), kept(key, ask), r), r, i, h)
                if not meet(e2):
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
