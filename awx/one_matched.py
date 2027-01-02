"""one_matched.py -- LANES THAT WILL BE DRAWN OUT TO ONE ANOTHER, in the one search (one_search.Search).

The bits of a byte arrive with their strobe, the addresses with their clock: a later step draws the short ones out in meanders until they do (py_router/match_lengths.py). What no meander makes
up leaves them out of time, so a lane that goes far round costs its whole group. It paid for its own millimetres alone: a clock went round the whole memory because nine others stood in its
short way, the twenty-five that go with it could not follow, and a field with the short way, at as many vias, was never looked for.

HOW FAR A LANE CAN FOLLOW (`reach`): by as much again as it runs between its two parts, a pair by half of that, for its two tracks take twice the ground. Of 750 nets that had to be made longer
by over a millimetre on 20 finished boards 94 in a hundred came out in time where they lacked no more than they run, 52 where they lacked two or three times that; of 101 pairs 91 in a hundred got
what they lacked up to half of what they run, 2 of 30 beyond all of it. What a group makes up by itself costs nothing here, and a millimetre that it lacks beyond costs what one of a lane's own way
does: nothing but a longer way could make it up.

WHO PAYS. At each length the lanes that go beyond it share equally what those lack whose reach ends before it. The longest pays alone from where the second ends; these two share what lies
between the second and the third. Were only the longest charged, five that go round together would shield one another. A pair is two tracks, as one that pays and as one that lacks. And a lane
that cannot follow pays for what it lacks itself. The copper has to be drawn in any case, so it goes a longer way of its own where one is to be had: a clock is led round where no ground is left
for a pair's meanders, as designers do. Each half comes to exactly what the group lacks, so the sum of the lanes' shares holds that twice, and the whole counts it once (`lacked`).

A LENGTH IS A TIME here, told in millimetres of a track on the board's fastest layer (signal_time): an inner layer is slower by a fifth, a via's barrel is worth up to two millimetres."""
import collections
import math

import numpy as np

import compiled


def mm_of(pts):
    """mm along `pts` [(x, y)]"""
    return float(np.hypot(*np.diff(np.asarray(pts, float).reshape(-1, 2), axis=0).T).sum())


def reach(length, run, tracks):
    """how long a lane of so many `tracks` can be drawn out to be that runs `run` mm between its two parts"""
    return length + run / tracks


def lacking(tracks):
    """mm that the tracks `tracks` [(its length, its reach)] of a group lack of its longest, the same to the last digit in whatever order they come (one_sides.worth)"""
    most = max((m for m, _r in tracks), default=0.0)
    return math.fsum(max(0.0, most - r) for _m, r in tracks)


def groups_of(x, by=None):
    """[[track]] of bus x that will be drawn out to one another: the groups of match_lengths.dram_groups between its source and a part it goes to, a pair's legs a track each; `by`: only those
    that a 'strobe' reads, the bytes, or a 'clock'"""
    lanes = {l: (x.nid[l], x.dst_of[l].ref) for l in x.legs if l not in (getattr(x, 'src_of', None) or ())}
    memo = x.A.__dict__.setdefault('matched', {})
    key = tuple(sorted(lanes))
    if key not in memo:
        import match_lengths
        got = collections.defaultdict(list)
        for n, g in enumerate(g for wave in match_lengths.dram_groups(x.pcb, None) for g in wave):
            for l, (net, ref) in lanes.items():
                if net in g.ends and {p.component_ref for p in g.ends[net]} == {x.A.ref, ref}:
                    got[n, g.by].append(l)
        memo[key] = [(w, v) for (_n, w), v in sorted(got.items()) if len(v) > 1]
    return [v for w, v in memo[key] if by in (None, w)]


def pace_of(x, width):
    """the Pace of bus x's board, its lanes `width` wide"""
    memo = x.A.__dict__.setdefault('matched', {})
    if 'pace' not in memo:
        memo['pace'] = Pace(x.pcb, x.layers, width)
    return memo['pace']


class Pace:
    """HOW LONG A SIGNAL TAKES, in mm of a track on the fastest layer: `track` {layer: of a mm there}, `via(one, two)` of a barrel between two layers"""

    def __init__(self, pcb, layers, width):
        from signal_time import SignalTime
        self.times = SignalTime(pcb)
        ps = {L: self.times.per_mm(L, width) for L in layers}
        self.fast = min(ps.values())
        self.track, self._via = {L: v / self.fast for L, v in ps.items()}, {}

    def via(self, one, two):
        if one == two:
            return 0.0
        if (one, two) not in self._via:
            self._via[one, two] = self._via[two, one] = self.times.barrel(one, two) / self.fast
        return self._via[one, two]

    def way(self, pts, xy):
        """of a way `pts` [(layer, point)], `xy` (point) -> mm"""
        got = 0.0
        for (L, p), (M, q) in zip(pts, pts[1:]):
            got += self.via(L, M) if L != M else self.track[L] * float(np.hypot(*np.subtract(xy(p), xy(q))))
        return got

    def lane(self, mid, on, ends, tracks):
        """(HOW LONG A LANE IS, HOW FAR IT REACHES): `mid` between its two parts, the layers `on` that it leaves the one and comes to the other by, `ends` [(its way inside, (point) -> mm)]"""
        x = mid + self.via(*on) + sum(self.way(pts, xy) for pts, xy in ends)
        return x, reach(x, mid, tracks)


class Matched:
    """Search's half: `length_of` {lane: (its length, its reach)} as it stands or stood last"""

    def set_matched(self, groups=(), pace=None, step_mm=1.0):
        """`groups` [[lane]], a pair by its first leg; `step_mm`: what a mm of a lane's own way costs, in vias"""
        self.fellows_of = {k: [j for j in g if j != k] for g in groups for k in g}
        self.pace, self.step_mm, self.length_of, self._inside, self._owing = pace, step_mm, {}, {}, {}

    def least_inside(self, k):
        """[each end's edge points]: mm that lane k's way inside that part is at the least"""
        if k not in self._inside:
            L, got = self.lanes[k], []
            for (s, start, _more), edge in zip(L.ends, self.gap_of[k].edges):
                at = np.array([s.xy(int(c)) for c in edge], float)
                got.append(np.min([np.abs(at - np.array(s.xy(int(t[0])), float)).sum(1) for t in start], 0))
            self._inside[k] = got
        return self._inside[k]

    def long(self, k, w):
        """(its length, its reach) of way w of lane k, of a pair's first leg"""
        its = [mm_of(pts) * self.pace.track[L] for L, pts in self.between(k, w)]
        mid = min(its) if its else float(min(self.gap_of[k].run[L][w[4]] * self.pace.track[L] for L in w[5]['on'])) / self.step_mm
        return self.pace.lane(mid, w[1], [([(s.rows[r], c) for r, c in pts], s.xy) for (s, _st, _m), (pts, _v) in zip(self.lanes[k].ends, w[2])], self.lanes[k].legs)

    def others_of(self, k):
        """WHAT LANE k IS HELD AGAINST: [(length, reach, tracks)] of the others of its group, as they stand or stood last"""
        return [(*self.length_of[j], self.lanes[j].legs) for j in self.fellows_of.get(k, ()) if j in self.length_of]

    def lasts(self, k, long):
        """lane k's length and reach are `long` from here on: what each of its group owes is another then"""
        if self.length_of.get(k) != long:
            self.length_of[k] = long
            for j in self.fellows_of[k]:
                self._owing.pop(j, None)

    def owing(self, k):
        """WHAT LANE k OWES FOR ITS LENGTH (WHO PAYS), the others of its group as they are (Owing); None: nothing, whatever it is"""
        if k not in self._owing:
            self._owing[k] = self.owing_now(k)
        return self._owing[k]

    def owing_now(self, k):
        its = self.others_of(k)
        if not its:
            return None
        # (from one of the others' lengths to the next as many go beyond it, and as many cannot follow)
        at = np.array([0.0, *sorted({v for m, r, _n in its for v in (m, r)})])
        long, far, n = (np.array(v, float) for v in zip(*its))
        beyond, short = (n * (long > at[:, None] + 1e-9)).sum(1), (n * (far <= at[:, None] + 1e-9)).sum(1)
        price = self.VIA * self.step_mm * self.lanes[k].legs
        slope = price * short / (beyond + self.lanes[k].legs)
        by, most = np.concatenate([[0.0], np.cumsum(slope[:-1] * np.diff(at))]), long.max()
        return Owing(at, by, float(slope[-1]), float(price), float(most))

    def share(self, k):
        """...for the way it has"""
        owed = self.owing(k)
        return 0.0 if owed is None else owed(*self.length_of[k])

    def lacked(self):
        """what the groups lack in all, in vias: the sum of their lanes' shares holds it twice, by those that are too long and by those that are too short"""
        lack = 0.0
        for k in self.fellows_of:
            if self.way.get(k) is not None:
                lack += self.lanes[k].legs * max(0.0, max((m for m, _r, _n in self.others_of(k)), default=0.0) - self.length_of[k][1])
        return self.VIA * self.step_mm * lack

    def by_length(self, k, got):
        """what its length will owe, for lane k's choice of a way (Drawn); `got` [(side, start, T, V, D, E, by)] its question at either end; None: nothing"""
        owed = self.owing(k)
        return None if owed is None else Drawn(self, k, owed, got)


class Owing:
    """vias for a length and a reach: between the lengths `at` from `by` to the next, past the last by `slope` a mm, and `price` for each mm that it reaches short of `most`"""
    __slots__ = ('at', 'by', 'slope', 'price', 'most')

    def __init__(self, at, by, slope, price, most):
        self.at, self.by, self.slope, self.price, self.most = at, by, slope, price, most

    def __call__(self, mm, r):
        return float(np.interp(mm, self.at, self.by) + max(mm - self.at[-1], 0.0) * self.slope + self.price * max(self.most - r, 0.0))


class Drawn:
    """WHAT LANE k OWES FOR A WAY, for Gap.choose: `low` for every way at once, each as short as it can be -- straight up and across inside its two parts --, and `more` the rest, once the choice
    falls on one and its ends are traced"""

    def __init__(self, Q, k, owed, got):
        self.pace, self.step_mm, self.got, self.edges, self._end, tracks = Q.pace, Q.step_mm, got, Q.gap_of[k].edges, {}, Q.lanes[k].legs
        self.owed, self.tracks = owed, tracks
        self.a, self.b = Q.least_inside(k)
        self.pads = [s.rows[0] for s, _st, _m in Q.lanes[k].ends]

    def mid(self, run, kind):
        """the length of a way between the parts: `run` in vias, on the layers of `kind` (Gap.kinds)"""
        return run / self.step_mm * min(self.pace.track[L] for L in kind[3])

    def owes(self, length, mid):
        """vias for a way so long, `mid` of it between the parts"""
        return self.owed(length, reach(length, mid, self.tracks))

    def least(self, run, kind, a, b):
        """...and of all of it at the least, between the edge points a and b"""
        (La, Lb), t, f = kind[:2], self.pace.track, self.pace.via
        return self.mid(run, kind) + f(self.pads[0], La) + f(La, Lb) + f(Lb, self.pads[1]) + (t[La] * self.a[a] + t[Lb] * self.b[b])

    def low(self, run, kind, a):
        """[a, b] vias, `run` [a, b] the ways of the edge points `a` to every other: owes of least, of all of them at once (ends_tables.rs)"""
        (La, Lb), t, f, o = kind[:2], self.pace.track, self.pace.via, self.owed
        return compiled.owed_by_length(run, self.step_mm, min(t[L] for L in kind[3]), (f(self.pads[0], La), f(La, Lb), f(Lb, self.pads[1])), self.a[a], self.b, (t[La], t[Lb]), float(self.tracks), o.at, o.by, o.slope, o.price, o.most)

    def end(self, e, L, i):
        """how long its way is inside its part at end e, out on layer L by edge point i"""
        if (e, L, i) not in self._end:
            s, start, T, V, D, E, by = self.got[e]
            pts = (s.trace(start, D, T, V, s.row[L], int(self.edges[e][i]), E) if by is None else s.trace_by(start, by, T, V, s.row[L], int(self.edges[e][i]), E))[0]
            self._end[e, L, i] = self.pace.way([(s.rows[r], c) for r, c in pts], s.xy)
        return self._end[e, L, i]

    def traced(self, mid, kind, a, b):
        """vias, for a way `mid` long between a and b"""
        return self.owes(mid + self.pace.via(*kind[:2]) + self.end(0, kind[0], a) + self.end(1, kind[1], b), mid)

    def more(self, run, kind, a, b):
        """vias, below nothing where it is the short one; `run` the way between a and b, in vias"""
        mid = self.mid(run, kind)
        return self.traced(mid, kind, a, b) - self.owes(self.least(run, kind, a, b), mid)
