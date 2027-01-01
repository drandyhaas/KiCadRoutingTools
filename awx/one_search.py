"""ONE SEARCH FOR THE ENDS OF A GROUP: every part on its own lattice, and every thing that needs copper there -- a bus
lane with both its ends, another signal's ball, a supply ball or pin -- an agent in ONE queue.

An agent takes the cheapest copper it can have as things stand, whoever is in its way: those are PUT OFF, whole, and
wait their turn. Putting an agent off costs its COUNT -- how often it has had to be placed --, so one with few ways
comes to hold what it needs and one with many gives way; a place fought over grows a little dearer each time. No depth
limit, no order that decides. The best state, the fewest waiting, is kept and gone back to.

What it asks of a part is `Side`: points, steps, places, and what may not stand beside what as offsets. It never asks
what kind of part it is. What lies between two parts of a bus is `Gap`: it chooses a lane's two ends, their layer and
its place in the bus's order in one go. Python and numpy, the innermost loop compiled where the router has it (ends_kernels)."""
import bisect
import collections
import math
import time

import numpy as np

import ends_kernels
import one_matched as OM
from ends_kernels import SomeRows
from held import Held, fixed
from lane_ways import distinct
from one_buses import Buses
from one_layer import Layered
from one_leaving import Leaving
from one_pairs import Pairs
from one_parties import NONE, OUT, SHUT, Hang, On, Out, Pad, Parties, Tie, seg_near  # noqa: F401

WAYS = ((1, 0), (-1, 0), (0, 1), (0, -1))
DIAG = ((1, 1), (1, -1), (-1, 1), (-1, -1))
CASTS, CAST = 1 << 25, 800            # (the bytes the shadows of the ways past one edge are kept in, and what one takes beside its points: held.Held)


def round_points(X, Y, at, r):
    """[c] the points of the lattice of lines `X` by `Y` (c = i * len(Y) + j) nearer than `r` to one of `at` [m, 2], some twice: each of these against the few lines
    within reach of it, all at once -- a way between two parts is hundreds of them, and one at a time against every line they were half the search"""
    got, few = [], []
    for V, v in ((X, at[:, 0]), (Y, at[:, 1])):
        o = np.argsort(V, kind='stable')
        a, b = np.searchsorted(V[o], v - r, 'left'), np.searchsorted(V[o], v + r, 'right')
        w = int((b - a).max(initial=0))
        if not w:
            return np.zeros(0, np.int64)
        k = a[:, None] + np.arange(w)
        on = k < b[:, None]
        k = o[np.minimum(k, len(V) - 1)]
        got.append(k)
        few.append(np.where(on, V[k] - v[:, None], np.inf))
    near = np.hypot(few[0][:, :, None], few[1][:, None, :]) < r - 1e-9
    return (got[0][:, :, None] * len(Y) + got[1][:, None, :])[near].astype(np.int64)


class Side:
    """ONE PART'S LATTICE AS THE SEARCH READS IT (read_array builds it): points c = i * nj + j on layer rows (0 the
    layer its pads stand on)
      ni, nj, xy (c -> mm), edge (the points a lane leaves by)
      lay (the rows a lane runs on, by name), rows (every copper layer: a via stands on them all; `lay` first)
      go  [way, row of lay, i, j]: the price of the step out of a point, SHUT where there is none; go_apart: the same for one leg of a pair before it meets the other
      whose [row 0's c]: 0 anybody's, else the agent number whose alone the point is
      place(net) -> bool [c]: a via of the net may stand there
      cls [c], tt [row][class], tv [row][class], vv [class]: the offsets (di, dj) at which another's track may not stand off a
          track of that row, another's via off a track (and track off a via), another's via off a via
      push {row: [c] bits}: a via one step behind the point, bit b the way WAYS[b] from it, may not stand with another's track there
      start of an agent: [(c, price, the row-0 points passed from its ball on, those of them open to a track)]
      agents: the parties that are no lane, each an Agent
      joins: copper of one net is no obstacle to its own -- a track may touch another party's of its net, and end on it --, and
          only the holes of two vias keep apart whatever their nets, but on one place (Search.other)"""

    def __init__(self, name, ni, nj, xy, lay, rows, go, edge, cls, tt, tv, vv, place, push=None):
        self.name, self.ni, self.nj, self.n, self.xy = name, ni, nj, ni * nj, xy
        self.lay, self.rows, self.nl, self.na = list(lay), list(rows), len(lay), len(rows)
        self.row = {L: i for i, L in enumerate(self.rows)}
        self.go, self.edge, self.cls, self._place, self._pl, self.back_go, self._out = go, np.asarray(edge), cls, place, {}, None, None
        self.go_apart = go
        self.into = None            # (a step's price by the point it comes to: one_pairs.Walk)
        self.whose, self.on_edge = np.zeros(self.n, np.int32), np.zeros(self.n, bool)
        self.on_edge[self.edge] = True
        self.agents = []
        self.vias_of = {}
        at = np.arange(self.n)
        self.I, self.J = at // nj, at % nj
        self.pitch = max(abs(xy(nj)[0] - xy(0)[0]), abs(xy(1)[1] - xy(0)[1]))        # (mm between two points)
        # (the offsets as arrays; and how many points one straight crossing of a track closes: a price paid a point
        # is paid once a crossing whatever the lattice's step)
        arr = lambda o: np.array(sorted(set(map(tuple, o)) | {(0, 0)}), np.int64)       # noqa: E731
        self.tt, self.tv, self.vv = [[arr(o) for o in k] for k in tt], [[arr(o) for o in k] for k in tv], [arr(o) for o in vv]
        self.push = push or {}
        self.unit = 1.0 / max(1, max(sum(1 for a, c in o.tolist() if c == 0) for o in self.tt[0]))
        # what stands: how many foreign shadows lie on a point, what they weigh, what was paid there before; and whose
        self.Ct, self.Pt, self.Ht = np.zeros(self.na * self.n, np.int32), np.zeros(self.na * self.n), np.zeros(self.na * self.n)
        self.Cv, self.Pv, self.Hv = np.zeros(self.n, np.int32), np.zeros(self.n), np.zeros(self.n)
        # (the same counted where a way ENTERS a shadow alone: [way, row and point entered]; a via's, where its track stands in none of that party's)
        self.Ce, self.Pe = np.zeros((4, self.na * self.n), np.int32), np.zeros((4, self.na * self.n))
        self.Cw, self.Pw = np.zeros(self.n, np.int32), np.zeros(self.n)
        self.by_row = {}            # {another row than the balls' that a track comes to a via on, a far face's pad's: the same two for it} (from_row)
        self._in, self._entered, self._taken = np.zeros(self.na * self.n, bool), {}, {}
        self._via_shuts = {}        # {a via's place: what it shuts, to a track and to a via (shadow)}
        self._xy = None             # (points)
        self.Ot, self.Ov = collections.defaultdict(set), collections.defaultdict(set)
        self.at_via = collections.defaultdict(dict)         # place -> {agent: its net}
        self.out = set()            # the pins' own points at which a track sticks out of its pad: copper of its way's, not the pad's (bare)
        self.rim = {}               # {a point of the edge: those nearer to it than the lanes' pitch}: abreast
        self.rim_v, self.v_rim = {}, {}         # {a point of the edge: the points a via stands too near to a lane that leaves there}, the other way round
        self.over = []              # the sides whose box lies over this one's (lie_over): copper here has its shadow there too
        self.joins = False
        self.pour = {}              # {a poured net: [c] what is left from a via of it there to its pour: nothing where it stands on it}
        self.outline = lambda net: []           # (net -> the corners of its pours: for one the lattice has no place on)
        self.R_step = float(self.go[self.go < NONE].min()) if (self.go < NONE).any() else 0.0        # (the least a step costs anywhere)
        # net -> {agent: (its shadow but for its via's hole, that hole's, its weight, open)}: what is no obstacle to its own net -- `open` on
        # any side (a pad's of another part), the rest on one that joins
        self.of_net = collections.defaultdict(dict)
        self.own = None             # (agent, the net its copper is marked with -> its net, None for a lane whose line has no other: Search)
        self.kept = set()           # {(row, c)}: the points on a way kept for a pour (lattice_array.leave_ways): no step leads there, and a way of a round before may not stand on one
        # (who has a track on a point, and how many; how many a via: what a party that stands on no point asks, Search.struck)
        self.on, self.Nt, self.Nv = collections.defaultdict(set), np.zeros(self.na * self.n, np.int32), np.zeros(self.n, np.int32)

    def abreast(self, bar, via_bar=0.0):
        """TWO THAT LEAVE BY THE EDGE ON ONE LAYER STAND `bar` mm APART THERE, the pitch the lanes between the parts are drawn at: inside, a fine
        lattice's next line is as near as copper may stand; past the edge no drawing puts the two right, their places being fixed"""
        P = np.array([self.xy(int(c)) for c in self.edge], float)
        near = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1]) < bar - 1e-6
        np.fill_diagonal(near, False)
        self.rim = {int(c): self.edge[near[i]].astype(np.int64) for i, c in enumerate(self.edge) if near[i].any()}
        # A VIA STANDS `via_bar` mm OFF ONE THAT LEAVES THERE: the lane goes on from that point at its own width, more perhaps than the track
        # inside, by which the lattice says what clears what
        self.rim_v, self.v_rim, self._via_shuts = {}, collections.defaultdict(list), {}
        at = self.points()
        for c in self.edge.tolist() if via_bar else ():
            near = np.flatnonzero(np.hypot(*(at - at[c]).T) < via_bar - 1e-6)
            if len(near) > 1:
                self.rim_v[c] = near
                for v in near.tolist():
                    self.v_rim[v].append(c)

    def points(self):
        """[c] (x, y) of every point, worked out once"""
        if self._xy is None:
            self._xy, = fixed(np.array([self.xy(c) for c in range(self.n)], float))
        return self._xy

    def steps_out(self):
        """([edge point, 2], [edge point, 2]) where a track comes from that leaves by each edge point, and the edge points themselves"""
        if self._out is None:
            i, j = self.edge // self.nj, self.edge % self.nj
            at = lambda cs: np.array([self.xy(int(c)) for c in cs], float)          # noqa: E731
            self._out = at(np.clip(i, 1, self.ni - 2) * self.nj + np.clip(j, 1, self.nj - 2)), at(self.edge)
        return self._out

    def place(self, net):
        got = self._pl.get(net)
        if got is None:
            got = self._pl[net] = self._place(net)
        return got

    # ---- shadows: where a foreign track, a foreign via may not stand for a piece of copper
    def _off(self, c, tabs):
        """the points `c` (array) moved by the offsets of their classes"""
        c = np.asarray(c, np.int64)
        if not len(c):
            return c
        out = []
        one = len(tabs) == 1
        k_ = None if one else self.cls[c]
        for t in range(len(tabs)):
            cc = c if one else c[k_ == t]
            if not len(cc):
                continue
            o = tabs[t]
            i, j = (cc // self.nj)[:, None] + o[None, :, 0], (cc % self.nj)[:, None] + o[None, :, 1]
            ok = (i >= 0) & (i < self.ni) & (j >= 0) & (j < self.nj)
            out.append((i * self.nj + j)[ok])
        return np.concatenate(out)

    def entered(self, st, sv):
        """of a shadow (points shut to a track, to a via): the points a step enters it at, by way, and those where a via stands in it
        and the track to it does not. TO PUT A PARTY OFF IS OWED ONCE, however far a way runs in its shadow: so it is paid at these"""
        m, i, j = self._in, st % self.n // self.nj, st % self.nj
        m[st] = True
        en = []
        for a, b in WAYS:
            ok = (i >= a) & (i - a < self.ni) & (j >= b) & (j - b < self.nj)
            en.append(st[~(ok & m[np.where(ok, st - a * self.nj - b, st)])])
        ev = sv[~m[sv]]
        m[st] = False
        return en, ev

    def from_row(self, r):
        """tracks come to vias on row r here too (a pad's on the far face), with nothing laid yet"""
        if r and r not in self.by_row:
            self.by_row[r] = np.zeros(self.n, np.int32), np.zeros(self.n)
            self._entered.clear()

    def via_entered(self, st, sv, r):
        """`entered`'s points of a via where the track to it comes on row r. (Told by row 0 alone, a via of the far face had the ground of every track on this one for
        nothing: that party's shadow lies over the place on row 0, where no track of the via's had paid for it)"""
        m = self._in
        m[st] = True
        ev = sv[~m[r * self.n + sv]]
        m[st] = False
        return ev

    def enters(self, w):
        """(`entered`'s two, [`via_entered` for each of `by_row`]) of the shadow of the copper `w`, which is laid on, taken off and weighed anew many times: said once"""
        st, sv = w[3]
        had = self._entered.get(id(st))
        if had is None or had[0] is not st or had[1] is not sv:
            if len(self._entered) > 2000:
                self._entered.clear()
            had = self._entered[id(st)] = st, sv, (*self.entered(st, sv), [self.via_entered(st, sv, r) for r in self.by_row])
        return had[2]

    def taken_off(self, st, sv, hole, row):
        """what a party of the net that is asked (of_net) has in the tables a lane or a pad is priced by (Search.maps): (`sv`, its via's hole, its points on the rows of `lay`, on the first of them,
        the points its shadow is entered at by a step, by way, and by a via whose track comes on `row`). Said once, as `enters`: a supply net has dozens of them, and was asked of all at each question"""
        had = self._taken.get((id(st), row))
        if had is None or had[0] is not st or had[1] is not hole:
            if len(self._taken) > 1000:
                self._taken.clear()
            h = np.fromiter(hole, np.int64, len(hole))
            at, m = np.concatenate([sv, h]), self.nl * self.n
            en, ev = self.entered(st, at)
            ev = self.via_entered(st, at, row) if row else ev
            had = self._taken[id(st), row] = st, hole, (sv, h, st[st < m], st[st < self.n], [e[e < m] for e in en], ev)
        return had[2]

    def shadow(self, tracks, via):
        """(the points [row * n + c] shut to a foreign track, the points [c] shut to a foreign via) by `tracks` [(row, c)] and `via`"""
        st, sv = self.shut_by(tracks, via)
        return distinct(st, self.na * self.n), distinct(sv, self.n)

    def in_shadow(self, tracks, via, its, v):
        """whether a point of the track `its` [(row, c)], or a via at `v`, stands in the shadow of `tracks` and `via`"""
        st, sv = self.shut_by(tracks, via)
        for p in st:
            self._in[p] = True
        hit = bool(self._in[[r * self.n + c for r, c in its]].any()) if its else False
        for p in st:
            self._in[p] = False
        return hit or v is not None and any((p == v).any() for p in sv)

    def shut_by(self, tracks, via):
        """`shadow`'s two, each a list of points, some more than once"""
        st, sv = [], []
        by = collections.defaultdict(list)
        for r, c in tracks:
            by[r].append(c)
        for r, cs in by.items():
            st.append(r * self.n + self._off(cs, self.tt[r]))
            if self.rim:
                st.extend(r * self.n + self.rim[c] for c in cs if c in self.rim)
            sv.extend(self.rim_v[c] for c in cs if c in self.rim_v)
            sv.append(self._off(cs, self.tv[r]))
            if r in self.push:
                bits = self.push[r]
                sv.append(np.array([q - WAYS[b][0] * self.nj - WAYS[b][1] for q in cs for b in range(4) if bits[q] >> b & 1], np.int64))
        if via is not None:
            if via not in self._via_shuts:
                st_ = [r * self.n + self._off([via], self.tv[r]) for r in range(self.na)]
                st_.extend(r * self.n + np.array(self.v_rim[via], np.int64) for r in range(self.na) if via in self.v_rim)
                for r, bits in self.push.items():
                    qs = [(b, via + WAYS[b][0] * self.nj + WAYS[b][1]) for b in range(4)]
                    st_.append(r * self.n + np.array([q for b, q in qs if 0 <= q < self.n and bits[q] >> b & 1], np.int64))
                self._via_shuts[via] = distinct(st_, self.na * self.n), self._off([via], self.vv)
            for its, more in zip((st, sv), self._via_shuts[via]):
                its.append(more)
        return st, sv

    def lie_over(self, S2, bars, X2, Y2):
        """side S2's points lie among this one's: `bars` mm (another's track off a track; another's via off a track of the pads' row of
        S2, of another; another's via off a via), X2 / Y2 the lines of S2's points"""
        self.over.append((S2, bars, np.asarray(X2), np.asarray(Y2)))

    def cast(self, S2, bars, X2, Y2, xy, names, via, half=0.0, free=False):
        """the shadow on side S2 of copper that does not stand on its points: tracks through `xy` [(x, y)] on the layers `names` (one name: all of them on it),
        `half` mm between two of them at most; `via` (x, y) or None. A track stands on its points alone, and comes nearest somewhere between two:
        by half its own step off a via, by half the lesser of the two steps off another track; and it is drawn as its own part's lattice has it on that layer, not as the
        other's -- the same answer cast from there to here (`free`: it is of no part's lattice, a lane's between two parts, and takes the wider).
        NO STEP OVER IT: where the points of either stand farther apart than twice the bar, a track that passes between two of them is far enough from
        both, and the step from the one to the other lies across it: two tracks are held apart by half the longer step then, from either side alike"""
        st, sv, n = [], [], S2.n
        pts, by = np.array(xy, float).reshape(-1, 2), collections.defaultdict(list)
        if isinstance(names, str):
            by[names] = slice(None)
        else:
            for k, L in enumerate(names):
                by[L].append(k)
        for L, ks in by.items():
            for bar, off, out, base in ((bars[0], min(half, S2.pitch), st, S2.row[L] * n), (bars[1] if self.row[L] == 0 and not free else bars[2], half, sv, 0)):
                out.append(base + round_points(X2, Y2, pts[ks], math.hypot(max(bar, half / 2, S2.pitch / 2) if out is st else bar, off / 2)))
        if via is not None:
            at = np.array([via], float)
            for r in range(S2.na):
                st.append(r * n + round_points(X2, Y2, at, math.hypot(bars[1] if r == 0 else bars[2], S2.pitch / 2)))
            sv.append(round_points(X2, Y2, at, bars[3]))
        return distinct(st, S2.na * n), distinct(sv, n)

    def shadows(self, tr, v, net):
        """[(side, (tracks, via, net, shadow))] of copper on this side: here, and on every side that lies over this one"""
        out = [(self, (tr, v, net, self.shadow(tr, v)))]
        xy = [self.xy(c) for _r, c in tr]
        names = [self.rows[r] for r, _c in tr]
        for S2, bars, X2, Y2 in self.over:
            st, sv = self.cast(S2, bars, X2, Y2, xy, names, None if v is None else self.xy(v), self.pitch)
            if len(st) or len(sv):
                out.append((S2, ([], None, net, (st, sv))))
        return out

    def lay_on(self, a, w, s, p):
        """the copper `w` (tracks, via, net, shadow) of agent a counted in (s 1) at weight p, or out (s -1)"""
        tr, v, net, (st, sv) = w[:4]
        en, ev, others = self.enters(w)
        for x in {r * self.n + c for r, c in tr}:
            self.Nt[x] += s
            (self.on[x].add if s > 0 else self.on[x].discard)(a)
        if v is not None:
            self.Nv[v] += s
        for k in range(4):
            self.Ce[k][en[k]] += s
            self.Pe[k][en[k]] += s * p
        self.Ct[st] += s
        self.Cv[sv] += s
        self.Cw[ev] += s
        self.Pt[st] += s * p
        self.Pv[sv] += s * p
        self.Pw[ev] += s * p
        for (Cr, Pr), er in zip(self.by_row.values(), others):
            Cr[er] += s
            Pr[er] += s * p
        if s > 0:
            for x in st.tolist():
                self.Ot[x].add(a)
            for x in sv.tolist():
                self.Ov[x].add(a)
            if v is not None:
                self.at_via[v][a] = net
            mine = self.own(a, net) if self.own is not None else net
            if mine is not None:
                # (a shadow cast from another side: whether a via's hole or a track's clearance lies in it is not told apart, both hold --
                # where the copper does not say it itself)
                hole = w[4] if len(w) > 4 else np.setdiff1d(self._off([v], self.vv), [v]) if v is not None else np.zeros(0, np.int64) if len(tr) else sv
                self.of_net[mine][a] = (st, np.setdiff1d(sv, hole), set(hole.tolist()), p, len(w) > 4)
        else:
            for of, at in ((self.Ot, st), (self.Ov, sv)):
                for x in at.tolist():
                    its = of[x]
                    its.discard(a)
                    if not its:
                        del of[x]           # (a point nobody casts a shadow on any more is a set in the memory all the same)
            if v is not None:
                self.at_via[v].pop(a, None)
            self.of_net[self.own(a, net) if self.own is not None else net].pop(a, None)

    def weigh(self, a, w, by, p=None):
        """the copper `w` of agent a, which stands, weighs `by` more -- `p`, where that is said last: so much in all from now on"""
        (st, sv), (en, ev, others) = w[3], self.enters(w)
        for k in range(4):
            self.Pe[k][en[k]] += by
        self.Pt[st] += by
        self.Pv[sv] += by
        self.Pw[ev] += by
        for (_Cr, Pr), er in zip(self.by_row.values(), others):
            Pr[er] += by
        its = self.of_net.get(self.own(a, w[2]) if self.own is not None else w[2])
        if p is not None and its and a in its:
            its[a] = (*its[a][:3], p, its[a][4])

    def same(self, net, open_=False):
        """{agent: ..} of `of_net` whose copper is no obstacle to one of `net` here (`open_`: to one that is none to them on any side)"""
        own = self.of_net.get(net) if net is not None else None
        return own if not own or self.joins or open_ else {o: w for o, w in own.items() if w[4]}

    def foes(self, tr, v, net, but=(), open_=False, mine=None):
        """the agents in whose shadow the copper stands -- a via of the same net on the same place is none. (`net` as the copper is marked, `mine`
        the net it is of)"""
        f = set()
        for r, c in tr:
            f.update(self.Ot.get(r * self.n + c, ()))
        same = self.same(net if mine is None else mine, open_) or {}
        f.difference_update(same)
        if v is not None:
            f.update(o for o in self.Ov.get(v, ()) if (v in same[o][2] if o in same else self.at_via.get(v, {}).get(o) != net))
        return f.difference(but)

    # ---- the search
    def reach(self, start, T, V, one=False, E=None, rows=None, go=None):
        """the cheapest way from `start` [(c, price, passed, open)] to every point of every row of `lay`: [row, c] prices. T [row, c]
        what standing on a point costs on top of the step, V [c] what a via there costs (from row 0 to any other), `one` row 0 alone, `rows`
        those and row 0 (the others SHUT); E = (E [way, row, c], what a step to a point costs more; P [c], what row 0's first point does); `go` other steps than its own. Of a T that has
        SomeRows: the answer has them too"""
        ni, nj = self.ni, self.nj
        some = isinstance(T, SomeRows)
        T = T if some else T.reshape(-1, ni, nj)
        d0 = np.full((1, ni, nj), SHUT)
        for c, (x, _before) in self.first(start, T, E).items():
            d0[0, c // nj, c % nj] = min(SHUT, x)
        d0 = self._relax(d0, T, slice(0, 1), E, go)
        if one:
            return d0.reshape(1, -1)
        v = V.reshape(ni, nj)
        if some:
            D = SomeRows({0: d0.reshape(-1)})
            for r in rows:
                if r:
                    d1 = d0 + v
                    np.minimum(d1, SHUT, out=d1)
                    d1[:, 0, :] = d1[:, -1, :] = d1[:, :, 0] = d1[:, :, -1] = SHUT
                    D[r] = self._relax(d1, T, slice(r, r + 1), E, go).reshape(-1)
            return D
        at = slice(1, self.nl) if rows is None else [r for r in rows if r]
        n = self.nl - 1 if rows is None else len(at)
        d1 = np.broadcast_to(np.minimum(d0 + v, SHUT), (n, ni, nj)).copy()
        d1[:, 0, :] = d1[:, -1, :] = d1[:, :, 0] = d1[:, :, -1] = SHUT
        D = np.full((self.nl, ni, nj), SHUT)
        D[0] = d0[0]
        if n:
            D[at] = self._relax(d1, T, at, E, go)
        return D.reshape(self.nl, -1)

    def first(self, start, T, E=None):
        """{point: (price, the points before it)}: where a way may begin as things stand. The pin's own point costs nothing more; one
        reached by a long step what stands on it and on the open points passed. A pin's point may lie in another's shadow -- what stands
        there is the pad's, no copper of the way's --, so the first step from it pays for all that stands where it comes to"""
        t, out = T[0].reshape(-1), {}

        def put(c, x, before):
            if c not in out or x < out[c][0]:
                out[c] = (x, before)
        for c, x, p, o in start:
            if p:
                ball = p[:1] if p[0] in self.out else []
                put(c, x + sum(float(t[q]) for q in o) + float(t[c]) + (max(float(E[1][q]) for q in (c, *o, *ball)) if E is not None else 0.0), p)
                continue
            put(c, x + (float(E[1][c]) if E is not None else 0.0), [])
            if E is not None and E[1][c] and c not in self.out:
                i, j = divmod(c, self.nj)
                for k, (a, b) in enumerate(WAYS):
                    if 0 <= i + a < self.ni and 0 <= j + b < self.nj and self.go[k, 0, i, j] < NONE:
                        q = c + a * self.nj + b
                        put(q, x + float(self.go[k, 0, i, j]) + float(t[q]) + float(E[1][q]), [c])
        return out

    def undone(self):
        """the steps taken backwards: what a way costs that comes from where one ends (no step leads in from the rim)"""
        if self.back_go is None:
            self.back_go = np.full_like(self.go, SHUT)
            for k, (a, b) in enumerate(WAYS):
                i, j = slice(max(0, -a), self.ni - max(0, a)), slice(max(0, -b), self.nj - max(0, b))
                i2, j2 = slice(max(0, a), self.ni - max(0, -a)), slice(max(0, b), self.nj - max(0, -b))
                self.back_go[k][:, i, j] = self.go[WAYS.index((-a, -b))][:, i2, j2]
        return self.back_go

    def reach_by(self, start, T, V, E, pads, rows=None):
        """`reach`, the way joined on it by every one of `pads` [[row, c] what it costs from the pad to a point]: a way that has joined some of them is another than one
        that has not, and it joins one wherever that is cheapest -- on its track, or by its via, on any layer that ends there. `rows` as reach's. (the prices, what trace_by reads)"""
        ni, nj, T3 = self.ni, self.nj, T.reshape(-1, self.ni, self.nj)
        rim = np.zeros((ni, nj), bool)
        rim[0] = rim[-1] = rim[:, 0] = rim[:, -1] = True
        at = [r for r in (range(self.nl) if rows is None else rows) if r]
        low, d0, dv, d1 = [P.min(0) for P in pads], [], [], []
        for m in range(1 << len(pads)):
            less = [(i, m ^ 1 << i) for i in range(len(pads)) if m >> i & 1]
            if m:
                x = np.min([d0[q] + pads[i][0] for i, q in less], axis=0)
            else:
                x = np.full(self.n, SHUT)
                for c, (p, _before) in self.first(start, T, E).items():
                    x[c] = p
            d0.append(self._relax(np.minimum(x, SHUT).reshape(1, ni, nj), T3, slice(0, 1), E).reshape(-1))
            v = np.min([d0[m] + V] + [dv[q] + low[i] for i, q in less], axis=0)
            dv.append(np.where(rim.reshape(-1), SHUT, np.minimum(v, SHUT)))
            x = np.min([np.broadcast_to(dv[m], (len(at), self.n))] + [d1[q] + pads[i][at] for i, q in less], axis=0)
            d1.append(self._relax(np.minimum(x, SHUT).reshape(-1, ni, nj), T3, at, E).reshape(len(at), self.n) if at else np.zeros((0, self.n)))
        D = [np.full((self.nl, self.n), SHUT) for _ in d0]
        for A, a, b in zip(D, d0, d1):
            A[0], A[at] = a, b
        return D[-1], (D, dv, low, pads)

    def trace_by(self, start, by, T, V, r, c, E=None):
        """`trace` of a way reach_by found: back to where it joined the first of its pads, and from there as any"""
        (D, dv, low, pads), t = by, T.reshape(-1, self.n)
        m, pts, via, last = len(D) - 1, [(r, c)], None, None
        less = lambda: [(i, m ^ 1 << i) for i in range(len(pads)) if m >> i & 1]          # noqa: E731
        while m:
            d, (i, j) = D[m][r, c], divmod(c, self.nj)
            q = next((q for i_, q in less() if D[q][r, c] + pads[i_][r, c] <= d + 1e-5), None)
            if q is not None:
                m, last = q, None           # (joined here)
                continue
            if r and dv[m][c] <= d + 1e-5:
                via = c
                while m and D[m][0, c] + V[c] > dv[m][c] + 1e-5:
                    m = next(q for i_, q in less() if dv[q][c] + low[i_][c] <= dv[m][c] + 1e-5)
                r, last = 0, None
                pts.append((r, c))
                continue
            for k in ([last] if last is not None else []) + [k_ for k_ in range(4) if k_ != last]:
                a, b = i - WAYS[k][0], j - WAYS[k][1]
                if 0 <= a < self.ni and 0 <= b < self.nj and D[m][r, a * self.nj + b] < NONE:
                    step = self.go[k, r, a, b] + t[r, c] + (E[0][k][r, c] if E is not None else 0.0)
                    if abs(D[m][r, a * self.nj + b] + step - d) < 1e-5:
                        c, last = a * self.nj + b, k
                        break
            else:
                raise RuntimeError(f'one_search: {self.name}: the way with its pads to row {r} point {(i, j)} does not trace back')
            pts.append((r, c))
        way, v = self.trace(start, D[0], T, V, r, c, E)
        return way + pts[::-1][1:], v if via is None else via

    def _relax(self, d, T, at, E=None, go=None):
        """every straight run of the rows `at` settled along both axes in turn, until nothing changes: a run's price from a
        point is the difference of two running sums, so one pass settles whole runs (ends_kernels.settle_rows: the same sums in the same order)"""
        go = self.go if go is None else go
        if isinstance(T, SomeRows):             # (one row alone, `at` a slice of it)
            E = E and (E[0].reshape(4, -1, self.ni, self.nj)[:, at], E[1])
            T, go, at = T[at.start].reshape(1, self.ni, self.nj), go[:, at], slice(0, 1)
        if ends_kernels.settle_rows is not None:
            whole = np.ascontiguousarray            # (no copy of what is one piece of memory already)
            ends_kernels.settle_rows(d, whole(T), [whole(g) for g in go], list(range(len(T))[at] if isinstance(at, slice) else at),
                                     None if E is None else [whole(e.reshape(-1, self.ni, self.nj)) for e in E[0]])
            return d
        go, t = go[:, at], T[at]
        up, dn, rt, lf = (np.zeros_like(t) for _ in range(4))
        e = [t] * 4 if E is None else [t + E[0][k].reshape(-1, self.ni, self.nj)[at] for k in range(4)]
        up[:, 1:] = np.cumsum(go[0][:, :-1] + e[0][:, 1:], axis=1)
        dn[:, :-1] = np.cumsum((go[1][:, 1:] + e[1][:, :-1])[:, ::-1], axis=1)[:, ::-1]
        rt[:, :, 1:] = np.cumsum(go[2][:, :, :-1] + e[2][:, :, 1:], axis=2)
        lf[:, :, :-1] = np.cumsum((go[3][:, :, 1:] + e[3][:, :, :-1])[:, :, ::-1], axis=2)[:, :, ::-1]
        mn, out = np.minimum.accumulate, d
        on = np.arange(d.shape[0])
        while True:
            o = d
            d = np.minimum(d, mn(d - up, axis=1) + up)
            d = np.minimum(d, mn((d - dn)[:, ::-1], axis=1)[:, ::-1] + dn)
            d = np.minimum(d, mn(d - rt, axis=2) + rt)
            d = np.minimum(d, mn((d - lf)[:, :, ::-1], axis=2)[:, :, ::-1] + lf)
            more = ((o - d) > 1e-6).reshape(d.shape[0], -1).any(axis=1)
            out[on] = d
            if not more.any():
                return out
            if not more.all():
                on, d, up, dn, rt, lf = on[more], d[more], up[more], dn[more], rt[more], lf[more]

    def through(self, seeds, r, T, E, go=None):
        """the cheapest way on row r alone from points `seeds` {c: price} to every point: [c] prices; `go`: reach"""
        d = np.full((1, self.ni, self.nj), SHUT)
        for c, x in seeds.items():
            d[0, c // self.nj, c % self.nj] = min(SHUT, x)
        return self._relax(d, T if isinstance(T, SomeRows) else T.reshape(-1, self.ni, self.nj), slice(r, r + 1), E, go).reshape(-1)

    def back(self, seeds, D, r, T, E, c, go=None):
        """the way `through` found to point c: [(row, c)..] from the seed it began at"""
        T, pts, last, go = T if isinstance(T, SomeRows) else T.reshape(-1, self.n), [c], None, self.go if go is None else go
        while not (c in seeds and D[c] >= seeds[c] - 1e-6):
            i, j = divmod(c, self.nj)
            for k in ([last] if last is not None else []) + [k_ for k_ in range(4) if k_ != last]:
                a, b = i - WAYS[k][0], j - WAYS[k][1]
                if 0 <= a < self.ni and 0 <= b < self.nj and D[a * self.nj + b] < NONE:
                    step = go[k, r, a, b] + T[r, c] + (E[0][k][r, c] if E is not None else 0.0)
                    if abs(D[a * self.nj + b] + step - D[c]) < 1e-5:
                        c, last = a * self.nj + b, k
                        break
            else:
                raise RuntimeError(f'one_search: {self.name}: the way through to {(i, j)} does not trace back')
            pts.append(c)
        return [(r, c) for c in pts[::-1]]

    def trace(self, start, D, T, V, r, c, E=None, go=None):
        """the way reach found to point c of row r: ([(row, c)..] from the start's first point, the via's place or None)"""
        ni, nj, go = self.ni, self.nj, self.go if go is None else go
        T = T if isinstance(T, SomeRows) else T.reshape(-1, self.n)
        pts, via, last, st = [(r, c)], None, None, self.first(start, T, E)
        for _ in range(4 * (ni + nj) * 2):
            d = D[r, c]
            if r == 0 and c in st and d >= st[c][0] - 1e-6:
                return [(0, q) for q in st[c][1]] + pts[::-1], via
            i, j = divmod(c, nj)
            got = None
            for k in ([last] if last is not None else []) + [k_ for k_ in range(4) if k_ != last]:
                a, b = i - WAYS[k][0], j - WAYS[k][1]
                if not (0 <= a < ni and 0 <= b < nj):
                    continue
                step = go[k, r, a, b] + T[r, c] + (E[0][k][r, c] if E is not None else 0.0)
                if abs(D[r, a * nj + b] + step - d) < 1e-5 and D[r, a * nj + b] < NONE:
                    got = (r, a * nj + b, k)
                    break
            if r and 0 < i < ni - 1 and 0 < j < nj - 1 and D[0, c] + V[c] <= d + 1e-5:
                got, via = (0, c, None), c
            if got is None:
                raise RuntimeError(f'one_search: {self.name}: the way to row {r} point {(i, j)} does not trace back')
            r, c, last = got
            pts.append((r, c))
        raise RuntimeError(f'one_search: {self.name}: a way with no end')


class Agent:
    """a party that is no lane: `key`, `net`, `choices` [(price, tracks [(row, c)], via c or None, the agent it needs standing by a via, or
    None)], `flat`: it may also run out on its own layer from `start`; `walk` (bool [c]): or on its own layer to a via on any of these
    places, `more` ([c]) what one costs there above a via's price; `serves`: the balls it serves (told on); `goal` (a Goal): it is served when it gets THERE, on its own layer all the way,
    not when it gets out"""
    __slots__ = ('key', 'net', 'side', 'choices', 'flat', 'start', 'serves', 'depth', 'goal', 'num', 'walk', 'more', 'tie')

    def __init__(self, key, net, side, choices, flat=False, start=(), serves=(), depth=0.0, goal=None, walk=None, more=0.0):
        self.key, self.net, self.side, self.choices, self.flat, self.start, self.serves, self.depth = key, net, side, choices, flat, start, serves, depth
        self.walk, self.more = walk, more
        self.goal, self.num = goal, 0           # (num: whose points it may stand on that are one party's alone, Side.whose)
        self.tie = None             # (a Tie: it is laid with the others of its net on its side)


class Goal:
    """a pad beyond the side's edge that an agent runs to on layer `layer`: `run` [edge point] the way on from there in vias, SHUT where it is
        not clear; `at` ([edge point], [edge point]) the way's place in the bus's order at the source and at the parts, as a lane's: a lane out of order
        with it has to cross it; `gap` the bus's; `points(edge point[, layer])` the way's own points in mm (`layer`: by a via, along that one), `turn` {None or that layer:
        [edge point, 2]} where it turns: from the edge by a diagonal run and a straight one, in either order (one_sides.turn_of).
    By a via at its ball it needs one at the pad too: `end` ([(x, y)] the track from the pad on, the via's place), and between the two it runs on another
    layer, in the bus's order there as on its own: `low` {layer: (run, at) as above, to that via}. Or it is LEFT TO A LATER STEP from the edge on, on any layer: `left`
    [row, edge point] what is left from there to the pad, and `far` the vias of it -- the one at the pad, and two for a way round what stands between. ITS WAY OUT OF THE SIDE IS ITS OWN
    ALL THE SAME: a via shut in where it stands serves no later step, and what leads out from it is what leaving it costs. `sides` [(side, bars, X, Y)] where that copper has a shadow.
    `theirs`: the pad stands on the lattice of a part of the search, a party there itself (Pad), and that via is its to find. `out`: how far (mm) the pad stands out of the bus's front. `room` [point of the side]: may a via
    stand there beside the one at the pad (None: anywhere).
    A way there (an agent's sixth): (its place at the source, the edge point[, the layer it runs on by a via])"""

    def __init__(self, layer, run, at, gap, points, end, far, sides, out=0.0, theirs=False, low=None, room=None, left=None, turn=None):
        self.out, self.theirs, self.low, self.room, self.turn = out, theirs, low or {}, room, turn or {}
        self.left = np.zeros((1, len(run))) if left is None else left
        self.layer, self.run, self.at, self.gap, self.points, self.end, self.far, self.sides = layer, run, at, gap, points, end, far, sides
        self._cast = Held(CASTS, CAST)

    def goes(self, way):
        """([(layer, its points in mm)], the via at the pad or None) of the copper beyond the edge by `way`; None: the via at the pad alone"""
        if way is None:
            return [(self.layer, self.end[0])], self.end[1]
        if len(way) < 3:
            return [(self.layer, self.points(way[1]))], None
        return [(way[2], self.points(way[1], way[2])), (self.layer, self.end[0])], self.end[1]

    def drawn(self, way):
        """[(x, y)] the copper beyond the edge by `way` as it is laid: its turn and its end"""
        to, turn = self.goes(way)[0][0][1][-1], self.turn.get(way[2] if len(way) > 2 else None)
        return ([] if turn is None or math.dist(turn[way[1]], to) < 1e-6 else [tuple(turn[way[1]].tolist())]) + [to]

    def casts(self, way):
        """[(side, its shadow there)] of that copper"""
        def ask():
            its, via = self.goes(way)
            xy, on = [q for _L, pts in its for q in pts], [L for L, pts in its for _q in pts]
            got = [(S2, S2.cast(S2, bars, X2, Y2, xy, on, via, 0.1, True)) for S2, bars, X2, Y2 in self.sides]
            return [(S2, sh) for S2, sh in got if len(sh[0]) or len(sh[1])]
        return self._cast(way, ask)

    def stands(self, way):
        """(layer, its place in the bus's order at the source, at the parts) by `way`"""
        L, at = (self.layer, self.at) if len(way) < 3 else (way[2], self.low[way[2]][1])
        return L, float(at[0][way[1]]), float(at[1][way[1]])

    def crossings(self, standing, on=None):
        """[edge point]: what the lanes out of order with it on its layer (`on`: by a via, on that) cost: it stays there all the way, so each is put off for
        it (Gap.clash)"""
        x, at = np.zeros(len(self.run)), self.at if on is None else self.low[on][1]
        for a, b, *_its, pay in standing.get(self.layer if on is None else on, ()):
            x += pay * ((at[0] - a) * (at[1] - b) < 0)
        return x


def same_way(w, w0):
    """two ways of a lane leave by the same points, on the same layers, and run on the same between; two of another party's are the same"""
    def on(v):
        return (v[5]['on'], v[5]['thru'] and v[5]['thru'][1:], v[5].get('mid') and v[5]['mid'][:2], v[5].get('leg') and v[5]['leg'][1:3]) if isinstance(v[5], dict) else v[5]
    return (w[1], w[4], on(w)) == (w0[1], w0[4], on(w0))


def same_vias(w, w0):
    """...and change their layer at the same places: what hangs on them, hangs as near"""
    return [v for _pts, v in w[2]] == [v for _pts, v in w0[2]]


class Lane:
    """a bus lane: its two ends, each (side, start, what a via costs there above the via [c]); of one leg, one lane wide (one_pairs.Pair)"""
    __slots__ = ('key', 'net', 'ends', 'num')
    legs, width = 1, 1.0

    def __init__(self, key, net, ends, num):
        self.key, self.net, self.ends, self.num = key, net, ends, num


class Through:
    """THE WAY UNDER A PART THAT STANDS IN FRONT OF ANOTHER, through its own lattice `side`, on a layer it leaves open (`run`'s keys): in at a
    point of its near face (`into` [i], with the place `at` [i] in the bus's order and `run` {layer: [a, i]} what the way there from each
    edge point of the source costs), out at one of its far face (`out` [o]) and on to an end of the part behind (`link` {layer: [o, b]}).
    A lane so is a party there as at its own ends: its copper stands in the way of that part's pins and lanes and theirs in its. All of it
    is laid: for the lanes' route the lane ends where it goes in, at the near face. `line(o, b, layer)` the points in mm between the two
    parts, `sides` [(side, bars, X, Y)] where they have a shadow (Goal.casts)"""

    def __init__(self, side, into, at, run, out, link, line=None, sides=(), passing=None):
        self.passing = passing              # (one_sides.Passing: the way from the source to this part's near face)
        self.line, self.sides, self._cast = line, sides, Held(CASTS, CAST)
        self.side, self.into, self.at = side, np.asarray(into), np.asarray(at, float)
        self.run, self.out, self.link = run, np.asarray(out), link
        # (the first step in from the near face: which way, and the point it comes to)
        i, j = self.into // side.nj, self.into % side.nj
        k = np.where(i == 0, 0, np.where(i == side.ni - 1, 1, np.where(j == 0, 2, 3)))
        self.k = k
        self.first = self.into + np.array([a * side.nj + b for a, b in WAYS])[k]
        self.step = float(np.min(side.go[side.go < NONE])) if (side.go < NONE).any() else 0.0
        # (the least the way across costs: its steps from the near face's line to the nearest place out)
        a, b = (np.stack([v // side.nj, v % side.nj]) for v in (self.into, self.out))
        ax = int(np.argmin(np.ptp(a, axis=1))) if len(self.into) else 0
        self.least = self.step * float(np.abs(b[ax] - a[ax, 0]).min()) if len(self.into) and len(self.out) else 0.0

    def casts(self, L, o, b):
        """[(side, its shadow there)] of the copper between the two parts, from the place out `o` to the end `b` on layer L"""
        if self.line is None:
            return []

        def ask():
            xy = self.line(o, b, L)
            got = [(S2, S2.cast(S2, bars, X2, Y2, xy, [L] * len(xy), None, 0.1, True)) for S2, bars, X2, Y2 in self.sides]
            return [(S2, sh) for S2, sh in got if len(sh[0]) or len(sh[1])]
        return self._cast((L, o, b), ask)

    def walked(self, pts):
        s, x = self.side, self.step
        for (r, c), (_r, c2) in zip(pts[1:], pts[2:]):
            k = WAYS.index((c2 // s.nj - c // s.nj, c2 % s.nj - c % s.nj))
            x += float(s.go[k, r, c // s.nj, c % s.nj])
        return x


class Gap:
    """WHAT LIES BETWEEN THE TWO SIDES OF A BUS: a lane's ends chosen together. For sides A (the source) and B:
      run {layer: [a, b]} the way between edge point a of A and b of B on that layer, in vias (its length at the ends' exchange rate)
      front(lane)       ([layer][a], [layer][b]) what an end costs on a layer by the point it leaves by
      order             a's place in the bus's order at the source, b's at the part by layer, as the lane solver reads them
      dive              what it costs a lane to leave its layer and come back, by how many of its ends have a via: (none, one, both)
      short             the gap is too short for that: a dive there is a via at each of its tips, and so another choice of ends -- what
                        is laid is what runs, and no lane out of order with one across such a gap can share its layer
      free(lane, flat)  [a, b] has it a place for a change of layer at all, its ends flat or not `flat` = (at the source, at the part)
      change(lane, e, now)  [a, b] what one change between two flat ends on two layers costs, SHUT where there is no place: e the tip its
                        via stands at (0 the source's, 1 the part's; `now`: with what stands), None somewhere on the way
      sure(lane, ends, layers, e, a, b)  that and its freedom asked again of the way found, as it will be drawn: ({tip: the point its
                        via holds there}, is it free) or None -- that pair shut
      behind            {layer: [b]} the place in the order where the straight way to b passes under a part in front of its own, nan for a
                        front's and where that part is not open on the layer: the lanes' route draws such a lane taut under it, so out
                        of order by THAT place with one that ends at a front it owes a change of layer (`under`, its price)
      thru              [Through]: the ways under a part in front of B
      later(lane, layers, a, b)  what is asked of one pair of points alone: priced when a choice falls on it
      landing(lane, layer, b)  what is asked of one place at the part on one layer, wherever the lane comes from: priced when a choice first falls on
                        it, for every way that ends there; `later` is told of it (its last argument)
      beside            {layer: [a, b]} what a lane pays for running there between a and b, by what stands beside its way
      passing           what a lane's way takes of a THIRD part's lattice, and of the passages between things that stand: `ask(layer, a, b,
                        asks)` (what it costs more, (layer, goes it round that lattice, the length that adds, its shadows there,
                        the passages)), priced when a choice falls on it
      room              how many lanes fit on the way round the parts: `price(lane, layers)` [b] what one more costs that ends at b,
                        `over(lane, way)` those it must put off there
      ground            the layers of solid ground: no lane's while the lanes settle (`shut`), but one's that has no other way (`may`), at
                        their price after
      blocked(lane)     ([layer][a], [layer][b]) the places whose way straight ahead is blocked: no lane's at all, but one's that has no other
                        way (`must_be`), at their price
      bus               whose order these places stand in: of two lanes of two buses the orders say nothing (one_buses)
      second            [a, b] the way a pair's second leg has between two of the places, where it has others to go by than a lane; None: `run`"""

    def __init__(self, A, B, run, front, oa, ob, dive=(2.0, 1.0, 12.0), must=50.0, short=False, later=None, free=None, change=None, sure=None, beside=None, room=None, behind=None, under=1.0, passing=None, thru=(), ground=(), blocked=None, bus=None, edges=None, landing=None):
        self.edges, self.second = edges or (A.edge, B.edge), None
        self.thru, self.passing = list(thru), passing
        self.behind, self.under = behind, under             # (`front_b` {layer: [b]}: b ends at a front, set with it)
        self.front_b = self.front_at = None         # (front_at(lane, ((layer, edge point), (layer, edge point))): `front` at those two alone)
        self.slot = 0.0         # (what two lanes out of order that run on DIFFERENT layers cost each other: in the lanes' route each crossing takes a slot of both their lengths)
        self.ground, self.shut, self.may = frozenset(ground), False, set()
        self.blocked, self.must_be, self.bus = blocked, set(), bus
        self.A, self.B, self.run, self.front, self.oa, self.ob, self.dive, self.must, self.short = A, B, run, front, oa, ob, dive, must, short
        self.later, self.free, self.change, self.sure, self.on, self.room, self._floor = later, free, change, sure, beside or {}, room, {}
        self.landing = landing
        # (layer at the source, at the part, the tip a change stands at, the layers it runs on between)
        self.kinds = [(L, L, None, (L,)) for L in A.lay if L in B.row and B.row[L] < B.nl]
        if change is not None and A.lay[0] != B.lay[0]:
            La, Lb = A.lay[0], B.lay[0]
            self.kinds += [(La, Lb, 0, (Lb,)), (La, Lb, 1, (La,)), (La, Lb, None, (La, Lb))]

    def placed(self, lane, layers, a, b):
        """what a lane that stands so pays for the place it lands on and for where it comes from (landing, later)"""
        at = self.landing(lane, layers[1], b) if self.landing is not None else 0.0
        return at + (self.later(lane, layers, a, b, at) if self.later is not None else 0.0)

    def ends(self, lane):
        """`front`, the layers and the places shut to it now no way"""
        f = self.front(lane)
        if self.blocked is not None and lane.key not in self.must_be:
            f = tuple({L: np.where(b[L], SHUT, v) if L in b else v for L, v in e.items()} for e, b in zip(f, self.blocked(lane)))
        if not self.shut or not self.ground or lane.key in self.may:
            return f
        return tuple({L: np.full_like(v, SHUT) if L in self.ground else v for L, v in e.items()} for e in f)

    def rows(self, lane):
        """[the rows of each side a lane may come out on, as things are shut to it now]: on no other does anybody ask for its way"""
        return [[r for L, r in s.row.items() if L in f and float(f[L].min()) < NONE] for s, f in zip((self.A, self.B), self.ends(lane))]

    def vias(self, kind):
        """which of a lane's ends have a via: one that leaves on its pads' own layer has none, but the tip a change stands at"""
        La, Lb, e, _on = kind
        return La != self.A.lay[0] or e == 0, Lb != self.B.lay[0] or e == 1

    def stand(self, w):
        """[(layer, (its place at the source, at the part, what a dive costs it, None: it cannot leave the layer, its gap is short))] of a
        lane by way w"""
        return [(L, w[3] + (w[5]['dive'], self.short or w[5]['thru'] is not None)) for L in w[5]['on']]

    @staticmethod
    def clash(x, y):
        """two that stand (stand) out of order on one layer cannot be laid so: neither can leave it, or the gap is short"""
        return x[3] or y[3] or x[2] is None and y[2] is None

    def weight(self, x, y, pay=None):
        """what two that stand out of order on one layer cost: the cheaper of their dives. WHERE THEY CANNOT BE LAID SO (clash) they are
        in each other's way as two tracks on one point are, and the one that comes pays what it costs to put the other off (`pay`)"""
        if self.clash(x, y):
            return self.must if pay is None else pay
        return min(z[2] for z in (x, y) if z[2] is not None)

    def at_front(self, lane, ends):
        """[what the end of `lane` on that layer at that edge point costs] of its two `ends` ((layer, edge point), (layer, edge point))"""
        return self.front_at(lane, ends) if self.front_at is not None else [float(f[L][i]) for f, (L, i) in zip(self.front(lane), ends)]

    NIGH = 6            # (so many places of the part's edge, side by side, have one floor)

    def floor(self, on, Lb, lane, mate=None):
        """([a, m]: the least that the way alone costs, on layers `on`, from edge point a to one of m stretches of the part's edge; its edge points in the order of the stretches; where each
        begins): the same all search long. By it Choice knows from which places a way can come under a price with no table of all of them. `mate` (Choice.put): with the second leg's way"""
        key = on, Lb, lane.legs, None if mate is None else (mate[0].tobytes(), mate[1].tobytes())
        if key not in self._floor:
            x, by = self.alone(on, lane.legs), np.argsort(self.ob[Lb], kind='stable')
            if mate is not None:
                x = x + self.mate_more(on, mate)
            at = np.arange(0, len(by), self.NIGH)
            self._floor[key] = np.minimum.reduceat(x[:, by], at, axis=1), by, at
        return self._floor[key]

    def alone(self, on, legs, rows=slice(None)):
        """[a, b], a one of `rows`: what the way between the two edges costs a lane of so many legs on layers `on`, with nobody there"""
        run, by = self.runs(on)[rows], self.along(on)
        return (run if legs == 1 else legs * run) + (by[rows] if isinstance(by, np.ndarray) else by)

    def mate_more(self, on, mate, rows=slice(None)):
        """[a, b], a one of `rows`: what a pair's second leg runs more than its first, by its own two places `mate` ([a], [b], -1: it has none, and the pair no way)"""
        a, b = mate[0][rows], mate[1]
        return np.where((a[:, None] < 0) | (b[None] < 0), 0.0, self.runs(on, True)[np.maximum(a, 0)][:, np.maximum(b, 0)] - self.runs(on)[rows])

    def runs(self, on, second=False):
        """[a, b]: `run` of a lane that runs on the layers `on`: on two of them the shorter. `second`: of a pair's second leg, which may have places of its own to go"""
        if second and self.second is not None:
            return self.second
        got = [self.run[L] for L in on]
        return got[0] if len(got) == 1 else np.minimum(*got)

    def along(self, on):
        """[a, b]: `beside` of a lane that runs on the layers `on` -- on two of them the one that costs least"""
        got = [self.on.get(L, 0.0) for L in on]
        return got[0] if len(got) == 1 else np.minimum(*got)

    def beside_at(self, on, a, b):
        return min(float(x[a, b]) if isinstance(x, np.ndarray) else float(x) for x in (self.on.get(L, 0.0) for L in on))

    def passes(self, L, a, b, asks, own=(None, True), second=None):
        """(what the way from a to b on layer L costs with what it takes of a third part's lattice, that); `second` the places of a pair's second leg"""
        more, got = self.passing.ask(L, a, b, asks, own, second)
        return float(self.run[L][a, b]) + self.beside_at((L,), a, b) + more, got

    def crossings(self, on, at, dive, others, short=None):
        """[a, b]: what the lanes that a lane by (a, b) on layers `on` stands out of order with cost it, its place at the part `at` [b], its
        own dive `dive`"""
        table = self.before_both(on, dive, others, short)
        return None if table is None else self.out_of_order(table, self.oa, at)

    def before_both(self, on, dive, others, short=None):
        """(the weight of those that stand before a place at the source and one at the part both, by how many stand before each, their places there in order) of the lanes that one on layers `on`
        crosses; None: of nobody"""
        got = [o for L in on for o in others.get(L, ())]
        apart = [o for L, its in others.items() if L not in on for o in its] if self.slot else []
        if not got and not apart:
            return None
        sa, sb = sorted(o[0] for o in got + apart), sorted(o[1] for o in got + apart)
        n = len(got) + len(apart)
        H = np.zeros((n + 1, n + 1))
        me = (None, None, dive, self.short if short is None else short)
        for *its, pay in got:
            H[bisect.bisect_left(sa, its[0]) + 1, bisect.bisect_left(sb, its[1]) + 1] += self.weight(me, its, pay)
        for its in apart:
            H[bisect.bisect_left(sa, its[0]) + 1, bisect.bisect_left(sb, its[1]) + 1] += self.slot
        return H.cumsum(0).cumsum(1), np.array(sa), np.array(sb)

    @staticmethod
    def out_of_order(table, at_a, at_b):
        """[a, b]: what a lane from `at_a` [a] to `at_b` [b] crosses of `table` (before_both): what stands before it at the one end and past it at the other. One in the very same place is neither"""
        H, sa, sb = table
        a0, a1, b0, b1 = (np.searchsorted(v, w, side) for v, w in ((sa, at_a), (sb, at_b)) for side in ('left', 'right'))
        return H[a0][:, -1:] - H[a0][:, b1] + H[-1:, b0] - H[a1][:, b0]

    def taut(self, on, Lb, others, rows=slice(None)):
        """[a, b]: what those a lane by (a, b), a one of `rows`, crosses by the straight way under a part in front (`behind`) cost it; `others` {layer: [(place
        at the source, at the part, it goes on under a part)]}"""
        out = 0.0
        far = self.behind[Lb]
        its = ~np.isnan(far)
        for goes, mine, at in ((False, its, np.where(its, far, 0.0)), (True, self.front_b[Lb], self.ob[Lb])):
            got = [(a, b) for L in on for a, b, g in others.get(L, ()) if g == goes]
            if got and mine.any():
                a, b = np.array(got).T
                p, q = np.sign(self.oa[rows][:, None] - a[None]), np.sign(at[None, :] - b[:, None])
                n = (np.abs(p) @ np.abs(q) - p @ q) / 2.0
                out = out + self.under * np.where(mine[None], n, 0.0)
        return out

    def place(self, on, Lb, a, b, at=None):
        """[(layer, (its place at the source, at the part, it goes on under a part in front))] of a lane by (a, b), for `taut`; `at` the place
        of one that comes in elsewhere (Through)"""
        if at is not None:
            return [(L, (float(self.oa[a]), float(at), False)) for L in on]
        if self.behind is None or not (self.front_b[Lb][b] or not np.isnan(self.behind[Lb][b])):
            return []
        goes = not np.isnan(self.behind[Lb][b])
        return [(L, (float(self.oa[a]), float(self.behind[Lb][b] if goes else self.ob[Lb][b]), goes)) for L in on]

    def choose_under(self, lane, da, db, standing, maps, asks, best=SHUT, passes=None, owes=None):
        """the best way by one of `thru`, as choose: (price, kind, a, b, a dive's price, (Through, its points, the place in, out)) or None.
        `asks(t, L, o, b)`: what those cost it that stand beside its copper between the two parts, asked where the choice falls. None too where it cannot cost
        less than `best`. `owes`: Choice's"""
        A, B, found, extra = self.A, self.B, [], {}
        fa, fb = self.ends(lane)
        for t in self.thru:
            s = t.side
            T = None
            for kind in self.kinds:
                La, Lb, _e, on = kind
                if La != Lb or La not in t.run:
                    continue
                # (the least any way under can cost: straight through, nobody met there)
                far = t.link[La] + (db[B.row[Lb]][B.edge] + fb[Lb])[None] + (owes(on) if owes is not None else 0.0)
                if float((da[A.row[La]][A.edge] + fa[La]).min() + t.run[La].min() + far.min()) + t.least >= best:
                    continue
                if T is None:
                    T, _V, E = maps(s, lane.num)
                r = s.row[La]
                m = (da[A.row[La]][A.edge] + fa[La])[:, None] + t.run[La]
                c = self.crossings(on, t.at, None, standing, True)
                m = m if c is None else m + c
                a = m.argmin(0)
                x = m[a, np.arange(m.shape[1])]
                # (in over the near face: what stands on the point of the edge and on the first one within)
                P = s.Pt[r * s.n:(r + 1) * s.n] if E is not None else np.zeros(s.n)
                x = x + T[r][t.into] + P[t.into] + t.step + T[r][t.first] + (E[0][t.k, r, t.first] if E is not None else 0.0)
                seeds, by = {}, {}
                for i, v in enumerate(x.tolist()):
                    c_ = int(t.first[i])
                    if v < NONE and v < seeds.get(c_, SHUT):
                        seeds[c_], by[c_] = v, i
                if seeds and min(seeds.values()) - t.step + t.least + float(far.min()) < best:
                    D = s.through(seeds, r, T, E)
                    m = D[t.out][:, None] + far
                    if m.min() < min(NONE, best):
                        found.append([m, t, kind, r, T, E, D, seeds, by, a])
        while found:
            m, t, kind, r, T, E, D, seeds, by, a = min(found, key=lambda f: float(f[0].min()))
            o, b = divmod(int(m.argmin()), m.shape[1])
            x = float(m[o, b])
            if x >= NONE:
                return None
            pts = t.side.back(seeds, D, r, T, E, int(t.out[o]))
            i = by[pts[0][1]]
            if (id(m), o, b) not in extra:
                c, mid = t.passing.ask(kind[0], int(a[i]), i, passes) if t.passing is not None else (0.0, None)
                c += asks(t, kind[0], o, b)
                extra[(id(m), o, b)] = mid
                if c:
                    m[o, b] += c
                    continue
            return x, kind, int(a[i]), b, None, (t, [(r, int(t.into[i]))] + pts, i, o), extra[(id(m), o, b)]
        return None

    def choose(self, lane, da, db, standing, taut=None, passes=None, cross=False, least=None, drawn=None):
        """(price, its kind (`kinds`), a, b, what a dive costs it or None, what it takes of a third part's lattice: `passing`) -- a, b places in `edges`' -- the least over every kind
        and every two edge points"""
        c = self.choice(lane, standing, taut, passes, least, drawn)
        return c.least(c.put(da[:, self.edges[0]], db[:, self.edges[1]], cross))

    def choice(self, lane, standing, taut=None, passes=None, least=None, drawn=None, owes=None):
        return Choice(self, lane, standing, taut, passes, least, drawn, owes)


class Prices:
    """WHAT A LANE'S WAYS COST BY THE COST OF ITS TWO ENDS (Choice.put): `M` [kind, a, b] the prices, of the rows [kind, a] `known` alone; `least` [kind, a] the least of each, of one not known yet
    no more than that; `ends` ([kind, a], [kind, b]) what the ends cost; `mate`, `cross` (Choice.put); `asked` what has been asked by itself; `more` [kind, a, b] what the prices not asked yet come to
    at the least more, of the known rows, or None; `added` [kind][(end, edge point, by)] what has been put on whole rows and columns since, in its order"""
    __slots__ = ('M', 'least', 'known', 'ends', 'mate', 'cross', 'asked', 'more', 'added')


class Choice:
    """THE LEAST OF EVERY KIND AND EVERY TWO EDGE POINTS OF A GAP for one lane as things stand (Gap.choose): what the run between costs is read once
    -- a pair asks for each hand its legs may leave by, and again each time an end turns out dearer than it looked (`dearer`), which changes
    one place's row or column and nothing else.
    A ROW IS WORKED OUT ONCE IT CAN HOLD THE LEAST. Between two long rims there are some hundred thousand pairs of places, times the kinds, and a dozen things that each may cost; what is found at
    last lies in one row of forty that could hold it by what the way alone and the two ends cost (Gap.floor). Those rows are worked out, and the least is that of all.
    `least(layer, free, dive, rows)` [a, b], a one of `rows`: what a way there costs AT THE LEAST beyond what the table holds, never more than what it is found to cost once it is asked (`passes`):
    the table is read with it, so that a way that cannot be the cheapest is not asked; what is found is the same. It is made once ASKS ways have been asked by themselves: most
    lanes find theirs among the first few.
    `drawn` (one_matched.Drawn): what a way owes by its length, where the lane is of a group that will be drawn out to one another
    `owes(layers)`: what a way owes for the layers it runs on between, where the lane is of a byte (one_layer)"""
    ASKS = 24
    NEAR = 0.3          # (vias: with the first row that can hold the least go those as good to within so much)

    def __init__(self, g, lane, standing, taut=None, passes=None, least=None, drawn=None, owes=None):
        self.g, self.lane, self.passes, self.at_least, self.drawn = g, lane, passes, least, drawn
        self.standing, self.taut, self.owed = standing, taut, owes
        self.fronts = g.ends(lane)
        # (a pair leaves on one layer and comes in on it, dives with two vias for a lane's one, and is two tracks long)
        n = lane.legs
        self.kinds, self.dive = (g.kinds, g.dive) if n == 1 else ([k for k in g.kinds if k[0] == k[1]], tuple(n * d for d in g.dive))
        shape = len(g.edges[0]), len(g.edges[1])
        self.free, self.extra, self.lands, self._made = [], {}, {}, {}
        for kind in self.kinds:
            va, vb = g.vias(kind)
            # (a pair changes layer no nearer an end than a lane that has a via there, its own ends flat or not)
            self.free.append(g.free(lane, (not va, not vb) if n == 1 else (False, False)) if g.free is not None else np.ones(shape, bool))
        self._mid, self._known = np.empty((len(self.kinds), *shape)), np.zeros((len(self.kinds), shape[0]), bool)

    def made(self, key, make):
        """`make()`, once"""
        if key not in self._made:
            self._made[key] = make()
        return self._made[key]

    def mid(self, l, rows):
        """[a, b], a one of `rows`: what a way of kind l costs between the two edges"""
        new = rows[~self._known[l, rows]]
        if len(new):
            g, lane, (La, Lb, e, on) = self.g, self.lane, self.kinds[l]
            m, ok = g.alone(on, lane.legs, new), self.free[l][new]

            def crossed(dive):
                table = self.made((on, dive), lambda: g.before_both(on, dive, self.standing))
                return None if table is None else g.out_of_order(table, g.oa[new], g.ob[Lb])
            c = crossed(self.dive[sum(g.vias(self.kinds[l]))])
            if c is not None:
                m = m + (c if ok.all() else np.where(ok, c, crossed(None)))
            if self.taut:
                m = m + g.taut(on, Lb, self.taut, new)
            if La != Lb:
                m = m + self.made(('change', e), lambda: g.change(lane, e))[new]
            if g.room is not None:
                m = m + self.made(('room', La, Lb), lambda: g.room.price(lane, (La, Lb)))[None, :]
            if self.drawn is not None:
                m = m + self.drawn.low(g.runs(on)[new], self.kinds[l], new)
            if self.owed is not None:
                m = m + self.made(('owed', on), lambda: self.owed(on))
            self._mid[l, new], self._known[l, new] = m, True
        return self._mid[l, rows]

    def put(self, da, db, cross=False, mate=None):
        """Prices with the ends `da`, `db` [layer's row, edge point]; `cross`: a
        pair's legs change sides on the way, at a dive and nowhere else; `mate` (the places of its second leg's end by its first's, at either end, -1: none): that
        leg runs its own way between its own two places -- one with none is no way for the pair"""
        g, (fa, fb), h, n = self.g, self.fronts, Prices(), len(self.kinds)
        h.mate, h.cross, h.asked, h.more, h.added = mate, cross, set(), None, [[] for _ in self.kinds]
        h.ends = np.stack([da[g.A.row[La]] + fa[La] for La, _b, _e, _on in self.kinds]), np.stack([db[g.B.row[Lb]] + fb[Lb] for _a, Lb, _e, _on in self.kinds])
        h.M, h.known, h.least = np.empty(self._mid.shape), np.zeros((n, self._mid.shape[1]), bool), np.empty((n, self._mid.shape[1]))
        for l, (_a, Lb, _e, on) in enumerate(self.kinds):
            low, by, at = g.floor(on, Lb, self.lane, mate)
            # (a hair under it: the last digit of a sum goes by the order it was made in)
            h.least[l] = h.ends[0][l] + (low + np.minimum.reduceat(h.ends[1][l][by], at)).min(1) - 1e-6
        return h

    def fill(self, h, l, rows):
        """`rows` of kind l of `h` worked out"""
        g, (La, Lb, _e, on) = self.g, self.kinds[l]
        m = h.ends[0][l][rows][:, None] + self.mid(l, rows) + h.ends[1][l][None, :]
        if h.mate is not None:
            m = m + g.mate_more(on, h.mate, rows)
        if h.cross:
            m = m + np.where(self.free[l][rows], SHUT if g.short else self.dive[sum(g.vias(self.kinds[l]))], SHUT)
        for e, i, by in h.added[l]:
            m[(rows == i) if e == 0 else (slice(None), i)] += by
        h.M[l, rows], h.known[l, rows] = m, True
        if h.more is not None:
            h.more[l, rows] = self.over_all(l, rows)
        h.least[l, rows] = self.row(h, l, rows).min(1)

    def whole(self, h):
        """[kind, a, b] every price of `h`"""
        for l in range(len(self.kinds)):
            rest = np.flatnonzero(~h.known[l])
            if len(rest):
                self.fill(h, l, rest)
        return h.M

    def over_all(self, l, rows):
        """[a, b], a one of `rows`: what a way of kind l comes to at the least more once it is asked"""
        g, on = self.g, self.kinds[l][3]
        part = lambda x: x[rows] if isinstance(x, np.ndarray) else x          # noqa: E731
        y = [g.run[L][rows] + part(g.on.get(L, 0.0)) + self.at_least(L, self.free[l], self.dive[sum(g.vias(self.kinds[l]))], rows) for L in on]
        return np.maximum((y[0] if len(y) == 1 else np.minimum(*y)) - g.runs(on)[rows] - part(g.along(on)) - 1e-6, 0.0)

    def bound(self, h):
        """`h` read with what the prices not asked yet come to at the least more"""
        h.more = np.empty(h.M.shape)
        for l in range(len(self.kinds)):
            rows = np.flatnonzero(h.known[l])
            if len(rows):
                h.more[l, rows] = self.over_all(l, rows)
        for f in h.asked:
            if f[0] != 'at':
                h.more[f] = 0.0
        for l in range(len(self.kinds)):
            rows = np.flatnonzero(h.known[l])
            if len(rows):
                h.least[l, rows] = self.row(h, l, rows).min(1)

    @staticmethod
    def row(h, l, i):
        """[kind l's prices of the known row or rows i], with what they come to at the least more"""
        return h.M[l, i] if h.more is None else h.M[l, i] + h.more[l, i]

    def add(self, h, l, e, i, by):
        """every place of kind l by edge point i of end e costs `by` more than it was put at"""
        h.added[l].append((e, i, by))
        if e == 0 and not h.known[l, i]:
            h.least[l, i] += by
        elif e == 0:
            h.M[l, i] += by
            h.least[l, i] = self.row(h, l, i).min()
        else:
            rows = np.flatnonzero(h.known[l])
            if len(rows):
                h.M[l, rows, i] += by
                h.least[l, rows] = self.row(h, l, rows).min(1)

    def dearer(self, h, e, r, i, by):
        """edge point i of end e on that side's row r costs `by` more than it was put at"""
        for l, kind in enumerate(self.kinds):
            if (self.g.A, self.g.B)[e].row[kind[e]] == r:
                self.add(h, l, e, i, by)

    def least(self, h):
        """the least of `h` (put): Gap.choose's answer"""
        g, least = self.g, h.least
        while True:
            if h.more is None and len(self.extra) >= self.ASKS and self.at_least is not None:
                self.bound(h)
            l, a = divmod(int(least.argmin()), least.shape[1])
            x = float(least[l, a])
            if x >= NONE:
                return None
            if not h.known[l, a]:
                # (with it those that are as good as the best of the known ones, or nearly as good as it is)
                upto = max(x, float(least[h.known].min())) if h.known.any() else x + self.NEAR
                self.fill(h, l, np.flatnonzero(~h.known[l] & (least[l] <= upto)))
                continue
            b = int(self.row(h, l, a).argmin())
            f = l, a, b
            second = (int(h.mate[0][a]), int(h.mate[1][b])) if h.mate is not None else None
            kind = self.kinds[l]
            own = self.dive[sum(g.vias(kind))] if self.free[l][a, b] else None
            if g.later is None and g.landing is None and g.passing is None or f in h.asked:
                return x, kind, a, b, own, self.extra[f, second][1] if (f, second) in self.extra else None
            if g.landing is not None and ('at', kind[1], b) not in h.asked:
                # (what every way that ends at this place pays: put on them all at once. Asked of one pair of points after the other, a part
                # whose every place costs the same was asked of ten thousand)
                if (kind[1], b) not in self.lands:
                    self.lands[kind[1], b] = g.landing(self.lane, kind[1], b)
                h.asked.add(('at', kind[1], b))
                by = self.lands[kind[1], b]
                if by:
                    for l2, k2 in enumerate(self.kinds):
                        if k2[1] == kind[1]:
                            self.add(h, l2, 1, b, by)
                    continue
            # (what is asked of this pair of points alone, asked now that the choice falls on it: never below nothing, so
            # the least of the whole prices is the first that stays the least once asked)
            if (f, second) not in self.extra:
                more, mid = 0.0, None
                if g.later is not None:
                    more += self.g.later(self.lane, kind[:2], a, b, self.lands.get((kind[1], b), 0.0))
                if self.drawn is not None and self.drawn.got is not None:
                    more += self.drawn.more(float(g.runs(kind[3])[a, b]), kind, a, b)
                if g.passing is not None:
                    on = kind[3]
                    y, mid = min((g.passes(L, a, b, self.passes, (own, g.short), second) for L in on), key=lambda t: t[0])
                    more += y - min(float(g.run[L][a, b]) for L in on) - g.beside_at(on, a, b)
                self.extra[f, second] = more, mid
            h.asked.add(f)
            h.M[f] += self.extra[f, second][0]
            if h.more is not None:
                h.more[f] = 0.0
            least[l, a] = self.row(h, l, a).min()


class Search(Parties, Pairs, Buses, Leaving, OM.Matched, Layered):
    """the queue. `lanes` [Lane], `gap_of` {lane's key: Gap}, `sides`; prices as lattice_ends' (VIA a lane's via)"""

    def __init__(self, sides, lanes, gap_of, order, via=1.0, log=print, pads=(), known=None, inside=False):
        self.sides, self.log, self.VIA, self.inside = sides, log, via, inside
        self.tell = lambda doing=None, left=None, of=None: None     # (how far it is, to whoever follows the step: bus_events.search_progress)
        self.hard = self.eps = via                      # (each time a party is put off, and each fight over a place, is worth ONE VIA more)
        self.lanes = {k.key: k for k in lanes}
        self.others = {a.key: a for s in sides for a in s.agents}
        self.others.update((a.key, a) for a in pads)
        self.gap_of = gap_of
        self.several = len({g.bus for g in gap_of.values()}) > 1 or any(getattr(a, 'goal', None) is not None for a in self.others.values())
        self._laid, self._line, self._legs, self._outs, self._fellows, self.off_vias = None, {}, {}, {}, {}, {}
        self._through = None        # {(layer, passage): the lanes that stand in it}, as things stand (through)
        self.strips = False         # (do the strips before a part's edge put off who finds no room in them? relieve)
        ring = sorted(self.others.values(), key=lambda a: (-a.depth, str(a.key)))
        self.order = [k for k in order if k in self.lanes] + [a.key for a in ring]
        self.way, self.t0, self.asked, self.pen = {}, time.time(), 0, False
        self.after = {}             # {a pad: the pad of its net it waits for} (Parties.pad)
        # (what the bare lattices say of a lane, asked again and again: alone, pair; and, None: not known, the lanes that have no way as a search begins, shut_ways. `known`: both, as
        # another search of the same parties found them)
        self._bare, self._no_way = ({}, None) if known is None else known
        self.pads_at = collections.defaultdict(list)    # {(lane, its end): the pads of its net that are to hang on it}: it is asked for with them (a pair is not)
        for a in pads:
            if isinstance(a, Hang) and self.lanes[a.lane].legs == 1:
                self.pads_at[a.lane, a.end].append(a)
        self.p = {a: 1.0 for a in self.order}
        self.pres = 0.0
        self.parties, self.ons = collections.defaultdict(list), collections.defaultdict(list)       # net -> its parties; its ways on
        for k, a in sorted(self.others.items(), key=lambda t: str(t[0])):
            (self.ons if isinstance(a, On) else self.parties)[a.net].append(k)
        # (A LINE THAT GOES ON FROM CHIP TO CHIP: the nets of which two lanes and more are laid, one after the other -- two of them come to one ball. Inside the part neither's
        # copper is an obstacle to the other, and where the one has its via there the other has it too; between the parts they are two lanes like any)
        its = collections.Counter(n for k in self.lanes for n in self.nets(k))
        self.shared = {n for n, m in its.items() if m > 1}
        for s in sides:
            s.own = lambda a, net: self.others[a].net if a in self.others else net if net in self.shared else None
        self.off_grid = {}                              # agent -> its copper on no lattice (loose)
        self.stuck = False                              # (the queue went back to its best state: as many placings as parties with never fewer waiting)
        self.leans = collections.defaultdict(set)       # agent -> those whose copper hangs on its via
        self.lines = collections.defaultdict(dict)      # layer -> {party: (its net, [(a, b)] its lines on no lattice)} as they stand
        self._boxes = {}                                # (...and their boxes: lines_near)
        self._still = None, {}                          # (while_still)
        self.moved, self._crossed = [], {}              # (whoever was laid or taken off, one after the other; {pad: Crossed})
        self._past, self._since = {}, (None, {})        # ({party: whom its ways past the edge meet}; who has moved since a count of `moved`: Parties.past)
        for a in pads:
            for s in (getattr(a, 'on', None) or getattr(a, 'reach', None) or ()) if isinstance(a, Pad) else ():
                if s.row.get(a.layer, s.nl) < s.nl:
                    s.from_row(s.row[a.layer])
        self.bar = min((a.cast[0][1][0] for a in pads if isinstance(a, Pad)), default=0.0)        # (mm between two such lines)
        self.set_matched()
        self.set_bytes()
        self.set_leaving(())

    # ---- prices
    def maps(self, s, me=0, net=None, open_=False, row=0):
        """(T [row of lay, c], V [c], E) of side s as things stand: what a track, a via there costs, and what it costs to put off
        those there (Side.reach; None while they are shared) -- for one of `net`, where its own copper is no obstacle to it (Side.joins), and whose track comes to
        its via on `row`"""
        m, E, own = s.nl * s.n, None, s.same(net, open_)
        off = [(p, *s.taken_off(st, sv, hole, row)) for st, sv, hole, p, _o in own.values()] if own else ()
        if self.pen:
            Ct, Cv, Pw, Pe, P0 = s.Ct[:m], s.Cv, s.by_row[row][1] if row else s.Pw, s.Pe[:, :m], s.Pt[:s.n]
            if own:
                # (all of its shadow off, and its via's hole on again)
                Ct, Cv, Pw, Pe, P0 = Ct.copy(), Cv.copy(), Pw.copy(), Pe.copy(), P0.copy()
                for p, sv, h, st, first, en, ev in off:
                    for k in range(4):
                        Pe[k][en[k]] -= p
                    Ct[st] -= 1
                    P0[first] -= p
                    Cv[sv] -= 1
                    Pw[ev] -= p
                    Pw[h] += p
            T = np.where(Ct > 0, s.Ht[:m] * s.unit, 0.0)
            V = np.where(Cv > 0, Pw + s.Hv, 0.0)
            E = Pe.reshape(4, s.nl, s.n), P0
        else:
            Pt, Pv = s.Pt[:m], s.Pv
            if own:
                Pt, Pv = Pt.copy(), Pv.copy()
                for p, sv, _h, st, *_its in off:
                    Pt[st] -= p
                    Pv[sv] -= p
            T = (s.Ht[:m] + self.pres * Pt) * s.unit
            V = s.Hv + self.pres * Pv
        for o, (st, *_its) in own.items() if own and net in self.shared else ():
            if o in self.lanes:
                # (...but on the edge: from there on the two lanes of a line are two nets' to every stage after this, and leave the part as two do)
                T[st[(st < m) & s.on_edge[st % s.n]]] += SHUT
        T = T.reshape(s.nl, s.n)
        shut = (s.whose != 0) & (s.whose != me)
        T[0][shut] += SHUT
        return T, V, E

    def via_cost(self, s):
        """[c]: what a via with no track there costs on side s as things stand"""
        return np.where(s.Cv > 0, s.Pv + s.Hv, 0.0) if self.pen else s.Hv + self.pres * s.Pv

    def via_there(self, s, net, V, free):
        """[c]: `V`, what a via of a lane of `net` costs on side s; where another lane of its line has one already that is its own, for what it puts off alone, `free`"""
        if net not in self.shared:
            return V
        V, at = V.copy(), [v for v in s.at_via if self.stands_at(s, v, net)]
        V[at] = free[at]
        return V

    def stands_at(self, s, v, net):
        """the lanes of `net` with a via on place v of side s"""
        return [o for o in self.vias(s, v, net) if o in self.lanes]

    def pays_via(self, k, s, v, net):
        """whether the via at v on side s is lane k's to pay: of the lanes of one line that have it, the first"""
        return net not in self.shared or min(self.stands_at(s, v, net), key=str) == k

    def lane(self, k):
        """the cheapest way of lane k as things stand, both ends: (price, layer, [(tracks, via, points) a side]) or None"""
        L_ = self.lanes[k]
        if L_.legs == 2:
            return self.pair(k)
        g = self.gap_of[k]
        got = []
        for e, ((s, start, more), rows) in enumerate(zip(L_.ends, g.rows(L_))):
            T, V, E = self.maps(s, L_.num, L_.net if L_.net in self.shared else None)
            pads, by = [self.from_pad(a, s, T, V, E) for a in self.pads_at.get((k, e), ())], None
            V = self.via_there(s, L_.net, np.where(s.place(L_.net), V + self.VIA + more, SHUT), V)
            if pads:
                D, by = s.reach_by(start, T, V, E, pads, rows)
            else:
                D = s.reach(start, T, V, E=E, rows=rows)
            got.append((s, start, T, V, D, E, by))
            self.asked += 1
        st, under, drawn, owes = self.standing(k), self.unders(k), self.by_length(k, got), self.owes_layer(k)
        while True:
            passes = lambda sh, at, line=None: self.beside(sh, [], k, at, line) + (self.meeting(k, line) if line is not None and self.several else 0.0)          # noqa: E731
            c = g.choice(L_, st, under, passes, self.at_least(k), drawn, owes)
            h = c.put(got[0][4][:, g.edges[0]], got[1][4][:, g.edges[1]])
            self.told_there(k, c, [h])
            ch = c.least(h)
            way = g.choose_under(L_, got[0][4], got[1][4], st, self.maps,
                                 lambda t, L, o, b: self.beside(t.casts(L, o, b), [(L, np.array(t.line(o, b, L), float), None, t.sides[0][1])] if t.sides else [], k),
                                 SHUT if ch is None else ch[0], passes, owes) if g.thru else None
            if ch is None and way is None:
                return None
            if way is not None and drawn is not None:
                its = self.between(k, (way[0], way[1][:2], None, None, way[2:4], {'thru': way[5], 'mid': way[6], 'on': way[1][3]}))
                way = way[0] + sum(drawn.traced(OM.mm_of(pts) * self.pace.track[L], *way[1:4]) for L, pts in its), *way[1:]
            if way is not None and (ch is None or way[0] < ch[0]):
                x, kind, a, b, dive, way, mid = way
            else:
                (x, kind, a, b, dive, mid), way = ch, None
            Ls = kind[:2]
            ends = [s.trace(start, D, T, V, s.row[L], int(at[q]), E) if by is None else s.trace_by(start, by, T, V, s.row[L], int(at[q]), E)
                    for (s, start, T, V, D, E, by), q, L, at in zip(got, (a, b), Ls, g.edges)]
            if g.sure is None or way is not None:
                held = {}
                break
            sure = g.sure(L_, ends, Ls, kind[2], a, b)
            if sure is not None:
                held, dive = sure[0], g.dive[sum(g.vias(kind))] if sure[1] else None
                break
        # (last: `via` {tip: the point a change's via holds there}, `on` the layers it runs on between, `dive` what leaving them costs)
        # and `thru` its way under a part in front: (Through, its points, the place in, the place out), `mid` what it takes of a third part's
        # lattice on its way: Gap.passing's)
        at = g.ob[Ls[1]][b] if way is None else way[0].at[way[2]]
        return x, Ls, ends, (float(g.oa[a]), float(at)), (a, b), {'via': held, 'tip': kind[2], 'on': kind[3], 'dive': dive, 'thru': way, 'mid': mid}

    def fellows(self, k):
        """the agents that go between the parts in one order with agent k (far_apart: fixed), as they were first laid"""
        got = self._fellows.get(k)
        if got is None or got[0] != len(self.way):
            got = self._fellows[k] = len(self.way), [j for j in self.way if j != k and (j in self.lanes or getattr(self.others[j], 'goal', None) is not None)
                                                     and not self.far_apart(j, k)]
        return got[1]

    def standing(self, but):
        """{layer: the lanes, and the agents gone to a target, that run on it between the parts} (Gap.stand), `but` left out"""
        st = collections.defaultdict(list)
        for j in self.fellows(but):
            w = self.way[j]
            if w is None:
                continue
            pay = self.p[j] if self.pen else self.pres
            for L, e in self.stands(j, w):
                st[L].append(e + (pay,))
        return st

    def unders(self, but):
        """{layer: Gap.place of every lane but `but`}, for those that pass under a part in front of their own"""
        st = collections.defaultdict(list)
        for j in self.lanes:
            w = self.way.get(j)
            if j != but and w is not None and (not self.several or self.gap_of[j].bus == self.gap_of[but].bus):
                for L, e in self.gap_of[j].place(w[5]['on'], w[1][1], *w[4], None if w[5]['thru'] is None else w[3][1]):
                    st[L].append(e)
        return st

    def crossed_under(self, k):
        """how many lanes lane k crosses by the straight way under a part in front (Gap.taut)"""
        w, g = self.way[k], self.gap_of[k]
        st, n = self.unders(k), 0
        for L, (a, b, goes) in g.place(w[5]['on'], w[1][1], *w[4], None if w[5]['thru'] is None else w[3][1]):
            n += sum(g2 != goes and (a - a2) * (b - b2) < 0 for a2, b2, g2 in st.get(L, ()))
        return n

    def stands(self, j, w):
        """[(layer, place)] (Gap.stand) of agent j between the parts by way w: a lane, or a party gone to a pad close by"""
        if j in self.lanes:
            return self.gap_of[j].stand(w)
        if w[4] is not None and w[5] is not None:
            L, a, b = self.others[j].goal.stands(w[5])
            return [(L, (a, b, None, True))]
        return []

    def in_way(self, k, w):
        """the agents way w of agent k cannot be laid beside, whatever copper stands where: held to a layer both and out of order on
        it, or one too many on the way round a part, or one between the two ends of a pair that leaves (one_leaving)"""
        room = self.gap_of[k].room if k in self.lanes else None
        full = (room.over(self.lanes[k], w) if room is not None else set()) | self.on_line(self.beyond(k, w), k) | self.meets(self.loose(k, w), k)
        if k in self.lanes and w[5].get('mid'):
            full |= self.full(w[5]['mid'][4], k)
        if self.several and self.bus_of(k) is not None:
            full |= {j for j, two in self.meetings(k, w).items() if Gap.clash(*two)}
        if k in self.lanes and self.lines:
            full |= {o for L, pts in self.between(k, w) for o in self.tracks_over(k, L, pts)} | self.shut_out(k, w)
        full |= (self.posts(k, [pts for _L, pts in self.between(k, w)] + self.second(k, w)) if k in self.lanes else self.ways_past(k, self.alone_at(k, w))) | self.shut_in(k, w)
        mine = self.stands(k, w)
        return full | {j for j in self.fellows(k) for v in (self.way[j],) if v is not None for M, b in self.stands(j, v)
                       for L, a in mine if L == M and (a[0] - b[0]) * (a[1] - b[1]) < 0 and Gap.clash(a, b)}

    # ---- laying
    @staticmethod
    def begun(pts, start):
        """the entry of `start` (one_sides.starts) by whose long step out of its ball the way `pts` begins; None: by an ordinary step"""
        return max((t for t in start if t[2] and len(pts) > len(t[2]) and [q for _r, q in pts[:len(t[2])]] == t[2] and pts[len(t[2])] == (0, t[0])),
                   key=lambda t: len(t[2]), default=None)

    @classmethod
    def bare(cls, s, pts, start):
        """a way's points on side s less its ball and the points passed inside its own pad: what stands there is the pad's -- but at a ball
        past its pad's end, where the track sticks out (Side.out)"""
        ball = pts[:1] if pts[0][1] in s.out else []
        got = cls.begun(pts, start)
        return ball + ([(0, q) for q in got[3]] + pts[len(got[2]):] if got else pts[1:])

    def copper(self, k, w):
        """[(side, (tracks, via, net, shadow))] of a way"""
        if k in self.lanes:
            if self.lanes[k].legs == 2:
                return self.legs_copper(k, w)
            net = self.lanes[k].net
            out = []
            for e, ((s, st, _m), (pts, v)) in enumerate(zip(self.lanes[k].ends, w[2])):
                # (a lane flat at both ends that changes layer on its way holds the place of that via at one of its tips)
                out += s.shadows(self.bare(s, pts, st), v if v is not None else w[5]['via'].get(e), net)
            if w[5]['thru'] is not None:
                out += w[5]['thru'][0].side.shadows(w[5]['thru'][1], None, net)
            out += [(S2, ([], None, net, sh)) for S2, sh in self.beyond(k, w)]
            return self.opened(out) if net in self.shared else out
        a = self.others[k]
        if type(a) is Pad and len(w) > 7:
            return a.walked(w)
        if isinstance(a, Hang):
            none = np.zeros(0, np.int64)
            return a.copper(w[6], w[2] is not None) + [(s, c + (none,)) for s, c in (w[7][0].shadows(w[7][1], None, a.net) if w[7] is not None else ())]
        if isinstance(a, Pad):
            return a.copper(w[6])
        if isinstance(a, On):
            none = np.zeros(0, np.int64)
            return [(s, c + (none,)) for s, c in (w[7][0].shadows(w[1], None, a.net) if w[1] else ())]
        if a.tie is not None:
            return self.tie_copper(k, w) + [(S2, ([], None, a.net, sh, np.zeros(0, np.int64))) for S2, sh in self.beyond(k, w)]
        # (a via a party walked to is its own alone, no neighbour's of its net)
        out = a.side.shadows(w[1], w[2], a.net if w[4] is None or a.side.joins else (k,))
        return out + [(S2, ([], None, None, sh)) for S2, sh in self.beyond(k, w)]

    @staticmethod
    def opened(its):
        """the copper `its` [(side, (tracks, via, net, shadow))] of a lane whose line has another (shared): one piece a side and a net, no obstacle to that other but by its
        via's hole"""
        by, out, none = {}, [], np.zeros(0, np.int64)
        for s, (tr, v, net, (st, sv)) in its:
            by.setdefault((id(s), net), (s, net, []))[2].append((tr, v, st, sv, np.setdiff1d(s._off([v], s.vv), [v]) if v is not None else none if tr else sv))
        for s, net, cs in by.values():
            st, sv, hole = (np.unique(np.concatenate([c[q] for c in cs])).astype(np.int64) for q in (2, 3, 4))
            out.append((s, ([t for c in cs for t in c[0]], next((c[1] for c in cs if c[1] is not None), None), net, (st, sv), hole)))
        return out

    def beyond(self, k, w):
        """Goal.casts of party k's way w: its copper past the edge, on to a pad close by or the via at that pad; Through.casts of a lane's"""
        a = self.others.get(k)
        if a is None:
            mid = w[5].get('mid')
            got = list(mid[3]) if mid is not None else []
            if w[5]['thru'] is not None:
                t, _pts, _i, o = w[5]['thru']
                got += t.casts(w[1][1], o, w[4][1])
            return got
        if not isinstance(a, Agent) or a.goal is None or w[5] is None and (w[2] is None or a.goal.end is None):
            return []
        return a.goal.casts(w[5])

    def loose(self, k, w):
        """[(layer, points in mm, via or None, the bars)] of the copper of party k's way w that lies on no lattice (beyond)"""
        a = self.others.get(k)
        if a is None:
            if w[5]['thru'] is None or w[5]['thru'][0].line is None:
                return []
            t, _pts, _i, o = w[5]['thru']
            return [(w[1][1], np.array(t.line(o, w[4][1], w[1][1]), float), None, t.sides[0][1])] if t.sides else []
        g = getattr(a, 'goal', None)
        if g is None or not g.sides or w[5] is None and (w[2] is None or g.end is None):
            return []
        its, via = g.goes(w[5])
        return [(L, np.array(pts, float), None if via is None or n < len(its) - 1 else np.array(via, float), g.sides[0][1]) for n, (L, pts) in enumerate(its)]

    @staticmethod
    def meet(p, q):
        """two such pieces stand nearer each other than they may (their points a tenth of a millimetre apart at most)"""
        (La, a, va, (tt, tv, tw, vv)), (Lb, b, vb, _bars) = p, q
        far = lambda u, v: float(np.hypot(u[:, None, 0] - v[None, :, 0], u[:, None, 1] - v[None, :, 1]).min())       # noqa: E731
        return La == Lb and far(a, b) < math.hypot(tt, 0.05) - 1e-9 or va is not None and far(va[None], b) < math.hypot(max(tv, tw), 0.05) - 1e-9 \
            or vb is not None and far(vb[None], a) < math.hypot(max(tv, tw), 0.05) - 1e-9 or va is not None and vb is not None and far(va[None], vb[None]) < vv - 1e-9

    def beside(self, casts, pieces, but, at=(), line=None):
        """what it costs to put off those that stand in the way of copper off the lattices, in the passages `at` (full), and the pads whose tracks lie
        across the way `line` (layer, its turns, .., its second leg's) or whose vias, on no lattice, stand in it"""
        over = self.tracks_over(but, *line[:2]) | self.posts(but, (line[1], *line[3:4])) if line is not None else set()
        return sum(self.p[o] if self.pen else self.pres for o in self.on_line(casts, but) | self.meets(pieces, but) | self.full(at, but) | over)

    def while_still(self, key, make):
        """`make()`, once as long as nobody is laid or taken off: what is read off those that stand is asked again and again while one party chooses its way"""
        if self._still[0] != len(self.moved):
            self._still = len(self.moved), {}
        its = self._still[1]
        if key not in its:
            its[key] = make()
        return its[key]

    def lanes_laid(self):
        """[(lane, its way)] of the lanes that stand (there are ten parties that are none for each that is)"""
        return self.while_still('lanes', lambda: [(j, w) for j, w in self.way.items() if w is not None and j in self.lanes])

    def through(self):
        """{(layer, passage): the lanes that stand in it}: made once a change of who stands where, a lane asks it of thousands of ways, and hardly a passage is ever full"""
        if self._through is None:
            self._through = {}
            for j, w in self.lanes_laid():
                for g in w[5]['mid'][4] if w[5].get('mid') else ():
                    self._through.setdefault(g, []).append(j)
        return self._through

    def full(self, at, but):
        """the lanes that must be put off for lane `but` to go through the passages `at` {(layer, passage): how many lanes wide it is}, a pair
        as wide as it is: of those in one with no room left the ones that cost least. (A strip before a part's edge, (layer, strip, True), from `relieve` on)"""
        return {j for g, room in at.items() if len(g) == 2 or self.strips for j in self.too_many(g, room, but)} if at else set()

    def too_many(self, g, room, but):
        """...of those in the passage `g`, `room` lanes wide"""
        there = [j for j in self.through().get(g, ()) if j != but]
        need = sum(self.lanes[j].width for j in there) + self.lanes[but].width - room
        out = []
        for j in sorted(there, key=lambda j: (self.p[j], str(j))) if need > 1e-6 else ():
            if need <= 1e-6:
                break
            out.append(j)
            need -= self.lanes[j].width
        return out

    def meets(self, pieces, but, among=None):
        """the agents whose copper off the lattices stands in the way of `pieces` (loose); of its own net none. AMONG: those alone asked about"""
        its = self.off_grid.items() if among is None else [(j, self.off_grid[j]) for j in among if j in self.off_grid]
        return {j for j, q in its if j != but and self.net(j) != self.net(but) and any(self.meet(a, b) for a in pieces for b in q)} if pieces else set()

    def on_line(self, casts, but):
        """the agents whose own copper stands in the shadows `casts`: copper past the edge is on no lattice's points, so whoever stands
        beside it does not find it there; it asks them"""
        got = set()
        for S2, (st, sv) in casts:
            for x in st[S2.Nt[st] > 0].tolist():
                got |= S2.on[x]
            for x in sv[S2.Nv[sv] > 0].tolist():
                got |= S2.at_via[x].keys()
        return {o for o in got if o != but and self.net(o) != self.net(but)}

    def set_(self, k, w, cu=None):
        cu = cu or self.copper(k, w)
        for s, c in cu:
            s.lay_on(k, c, 1, self.p[k])
        self.way[k], self._laid, self._through = w, None, None
        self.moved.append(k)
        if k in self.fellows_of:
            self.length_of[k] = self.long(k, w)
        if k in self.byte_of:
            self.on_of[k] = frozenset(w[5]['on'])
        self.cu[k] = (cu, self.p[k])
        for o in self.on_whom(k, w):
            self.leans[o].add(k)
        for L, ls in self.drawn(k, w):
            self.lines[L][k] = (self.net(k), self.lines[L][k][1] + ls if k in self.lines[L] else ls)
        got = self.loose(k, w)
        if got:
            self.off_grid[k] = got
        got = self.alone_at(k, w)
        if got:
            self.off_vias[k] = got

    def off(self, k):
        w = self.way.get(k)
        if w is None:
            return
        cu, p = self.cu.pop(k)
        self.off_grid.pop(k, None)
        self.off_vias.pop(k, None)
        for s, c in cu:
            s.lay_on(k, c, -1, p)
        self.way[k], self._laid, self._through = None, None, None
        self.moved.append(k)
        for o in self.on_whom(k, w):
            self.leans[o].discard(k)
        for L, _ls in self.drawn(k, w):
            self.lines[L].pop(k, None)

    def ask(self, k):
        self.tell()
        if k in self.lanes:
            return self.lane(k)
        a = self.others[k]
        return self.hung(k) if isinstance(a, Hang) else self.pad(k) if isinstance(a, Pad) else self.onward(k) if isinstance(a, On) else self.other(k)

    def foes(self, k, w, cu):
        """the parties in whose way party k stands by way w, its copper `cu`"""
        a = self.others.get(k)
        if isinstance(a, Pad):
            f = self.struck(k, cu) | self.crosses(k, w)
            if len(w) > 7 and w[7] is not None:
                f |= w[7][0].foes(w[7][1], None, a.net, (k, getattr(a, 'lane', None)), True, a.net)
            return f
        f = self.crosses(k, w) | (self.leaves(k, w) if a is not None else set())
        for s, (tr, v, net, *_sh) in cu:
            f |= s.foes(tr, v, net, (k,), isinstance(a, On) or a is not None and a.tie is not None, None if a is None else a.net)
        return f

    # ---- first: everybody takes the cheapest, sharing priced up round by round
    STILL = 2           # (so many rounds on end in which nobody takes another way, and they stop: who shares still is settled in the turns. Each round asks a third more for what is shared, and who
    #                       finds no way round it looks through ever more ways that cost less: the last eight rounds, the same four lanes where they were, took 300 s of one search's 500.
    #                       Not where no fewer share: lanes that still move come to better fields, and one board's were 35 to 95 vias dearer without)

    def rounds(self, n=25, grow=1.3, cap=1000.0):
        self.pen, self.seeking, self.cu, self.off_grid, self.off_vias, self._crossed, self._past = False, True, {}, {}, {}, {}, {}
        # (EACH WEIGHS WHAT IT STANDS TO LOSE: a pad one part in as many ways as it has. With the full weight the lanes arranged themselves round
        # a hundred pads that had ninety places each; without any the few that have six came too late. The ways on wait for the turns)
        order = [k for k in self.order if self.rank(k) < 2]
        self.p.update((k, 1.0 / self.others[k].near) for k in order if self.rank(k))
        # (WHO IS IN NOBODY'S WAY, AND NOBODY IN ITS, IS NOT ASKED AGAIN: it keeps its way while the others look for theirs. What frees itself
        # beside it later it finds in `again`, which asks everybody)
        todo, still, were = set(order), 0, None
        for r in range(n):
            self.pres = 0.0 if r == 0 else min(0.5 * grow ** (r - 1), cap)
            none, moved = [], False
            for i, k in enumerate(order):
                if k not in todo:
                    continue
                if r == 0:
                    self.tell(None, len(self.order) - i)
                w0 = self.way.get(k)
                for h in self.hang(k) if k in self.lanes else ():
                    self.off(h)             # (a pad that hangs on a lane is asked after it, and is no obstacle to it)
                    todo.add(h)
                self.off(k)
                w = self.ask(k)
                if w is None:
                    none.append(k)
                    moved |= w0 is not None
                    continue
                moved = moved or w0 is None or not (same_way(w, w0) and same_vias(w, w0) if k in self.lanes else str(w[1:5]) == str(w0[1:5]))
                self.set_(k, w)
            hot = [k for k in order if self.way.get(k) is not None and (self.foes(k, self.way[k], self.cu[k][0]) or self.in_way(k, self.way[k]) or self.adrift(k)
                                                                       or self.past_another(k, self.way[k]))]
            # (what is shared grows dearer for good)
            for k in hot:
                if k in self.others and isinstance(self.others[k], Pad):
                    self.others[k].H[self.way[k][6]] += 1.0 / (1 + len(self.foes(k, self.way[k], self.cu[k][0])))
                for s, (tr, v, net, *_sh) in self.cu[k][0]:
                    for x in {r_ * s.n + c for r_, c in tr}:
                        if len(s.Ot.get(x, ())) > 1:
                            s.Ht[x] += 1.0 / len(s.Ot[x])
                    if v is not None and len(s.Ov.get(v, ())) > 1:
                        s.Hv[v] += 1.0 / len(s.Ov[v])
            nl = sum(k in self.lanes for k in hot)
            self.log(f'  ONE SEARCH round {r}: sharing {nl} lanes, {len(hot) - nl} others; with no way {len(none)}; {self.told()}; {time.time() - self.t0:.0f} s', flush=True)
            self.tell('looking for places', len(hot) + len(none), len(self.order))
            todo = {*hot, *none}
            if not nl and none in ([], were):
                # (no lane shares: what the others still do is settled in a few turns, the lanes standing. Who had no way in the round before either has none to wait for)
                return not hot and not none and len(order) == len(self.order)
            still = 0 if moved else still + 1
            if still >= self.STILL:
                break
            were = none
        return False

    def crossed(self):
        """[(lane, lane)] that stand out of order between the parts and share a layer there"""
        got = [(k, dict(self.gap_of[k].stand(self.way[k]))) for k in self.lanes if self.way.get(k) is not None]
        return [(k, j) for i, (k, a) in enumerate(got) for j, b in got[i + 1:] for L in a.keys() & b.keys() if (a[L][0] - b[L][0]) * (a[L][1] - b[L][1]) < 0
                and not self.other_bus(k, j)]

    def told(self):
        ws = [self.way[k] for k in self.lanes if self.way.get(k) is not None]
        n = sum(w[1][0] != w[1][1] for w in ws)
        return f'lanes laid {len(ws)}, their vias ' + ' + '.join(str(sum(q[e][1] is not None for w in ws for q in (w[2], w[5].get('leg', (((0, None),) * 2,))[0]))) for e in (0, 1)) \
            + (f' + {n} between' if n else '') + f', out of order on one layer {len(self.crossed())}, '\
            f'{sum(w[5]["thru"] is not None for w in ws)} under a part in front, crossed by the straight way there '\
            f'{sum(self.crossed_under(k) for k in self.lanes if self.way.get(k) is not None) // 2}' + self.told_beside() + self.told_bytes()

    def told_beside(self):
        """what the lanes pay for what stands beside their ways (Gap.along), in vias, and how many of them"""
        got = []
        for k in self.lanes:
            w, on = self.way.get(k), 0.0
            if w is not None:
                on = self.gap_of[k].along(w[5]['on'])
                on = 0.0 if w[5]['thru'] is not None else float(on[w[4]]) if isinstance(on, np.ndarray) else on
            if on:
                got.append(on)
        return f', beside their ways {sum(got):.0f} of {len(got)}' if got else ''

    # ---- then: one owner a place, whoever is put off waits its turn
    EACH = 10           # (placings a party: of 447 orders that settled half took no more than 2, all but seven no more than 12, and of runs of several orders those
    #                       seven gave the best once; with pads that hang on the lanes some take 8 to 10. An order that goes on fights for its own sake, and all the
    #                       others wait for it)
    MOST, LONG = 4, 20000            # (...counted from where fewer last waited, and that many times it in all: a large array on two layers, where every ball without a pour has a
    #                       way on to find, still had 48 of 453 parties waiting at the limit, fewer and fewer, and served every one of them after 36 a party. But for so many
    #                       placings no more than LONG in all: with 1530 parties a placing takes ten times as long, and one search with half of them waiting took 1000 s to
    #                       come to the limit)
    TIRED, LEAST = 4, 3000      # (...and after TIRED times as many placings as there are parties, LEAST at the least, with no fewer waiting, those that wait then are SET ASIDE where others wait for
    #                       their turn after them: two pins that fought for one place kept 320 pads, which wait till no lane, ball or pin does, from ever being asked. Of 158 searches that
    #                       settled, those of 46 boards at two sizes each, two stood still for longer. A SMALL GROUP HAS AS MANY AS A LARGER ONE: one of 129 parties on two layers stood still for
    #                       up to 1500 from each of its four orders and settled from all, where ten a party had ended it from two)

    def turns(self, lim=None, say=500, old=None):
        """`old` {party: way}: from these ways, nothing laid yet; else from those that stand. In `lim` placings; where none are given in EACH a party, and the whole search, from no ways of a
        field before, goes on from there for as long as it comes to fewer that wait"""
        whole = lim is None and old is None
        lim, kept = max(self.EACH * len(self.order), self.LEAST) if lim is None else lim, old is not None
        most = max(lim, min(self.MOST * lim, self.LONG)) if whole else lim
        if old is None:
            old = dict(self.way)
            for k in list(self.order):
                self.off(k)
        self.p.update((k, 1.0) for k in self.order if self.rank(k))
        self.pen = self.seeking = True
        q = []
        for k in self.order:
            w = old.get(k)
            if w is None or self.on_whom(k, w):
                q.append(k)
                continue
            cu = self.copper(k, w)
            if self.foes(k, w, cu) or self.in_way(k, w) or self.past_another(k, w) or any(s.kept and not s.kept.isdisjoint(c[0]) for s, c in cu):
                q.append(k)
            else:
                self.set_(k, w, cu)
        while True:
            # (who hangs on others keeps its way too, where those it hangs on stand as they did)
            back = []
            for k in q:
                w = old.get(k)
                on = self.on_whom(k, w) if w is not None else ()
                if on and all(self.way.get(o) is old.get(o) and old.get(o) is not None for o in on):
                    cu = self.copper(k, w)
                    if not (self.foes(k, w, cu) or self.in_way(k, w) or self.past_another(k, w)):
                        self.set_(k, w, cu)
                        # (...and still where it ends: the rounds lay each party again by itself, and one that ended on a via its neighbour then moved kept its way
                        # without it -- a ball counted as joined, with no copper, and its net shipped open)
                        if self.adrift(k):
                            self.off(k)
                        else:
                            back.append(k)
            q = [k for k in q if k not in back]
            if not back:
                break
        self.log(f'  ONE SEARCH turns: {len(self.order) - len(q)} keep their ways, {len(q)} wait', flush=True)
        # (THREE RANKS: a pad waits till no lane, ball or pin does, a way on till no pad does. Who hangs on others or goes round them is laid
        # when those are settled: laid again the moment it falls, it stands in the next one's way and falls again with whom it hangs on)
        rank = {k: self.rank(k) for k in self.order}
        qs = [collections.deque(k for k in q if rank[k] == r) for r in range(3)]
        n, since, back, dry, now, low, best, fell, aside, shut = 0, 0, 0, 0, 0, None, None, 0, [], set()
        self.hist = []
        while any(qs) and n < min(fell + lim, most):
            while now < 3 and dry >= len(qs[now]):          # (none of this rank waits, or none of those that do has a way at all)
                now, dry = now + 1, 0
            if now == 3:
                break
            k = qs[now].popleft()
            if self.way.get(k) is not None:
                continue
            w = None
            if k not in shut:
                n += 1
                self.p[k] += self.hard
                w = self.ask(k)
            if w is None:
                qs[now].append(k)
                dry += 1
                shut |= {k} & self.lanes.keys()         # (a lane that had no way has none yet where nobody made room. Who can hang on others may have one as soon as one of them stands)
                continue
            now = dry = 0
            cu = self.copper(k, w)
            f = self.foes(k, w, cu) | self.in_way(k, w)
            put = []
            if f:
                if k in self.others and isinstance(self.others[k], Pad):
                    self.others[k].H[w[6]] += self.eps
                for s, (tr, v, net, *_sh) in cu:
                    x = np.array([r * s.n + c for r, c in tr], np.int64)
                    x = x[s.Ct[x] > 0] if len(x) else x
                    if len(x):
                        s.Ht[x] += self.eps / max(1.0, len(x) * s.unit)         # (once a way, too)
                    if v is not None and s.Cv[v] > 0:
                        s.Hv[v] += self.eps
                for o in sorted(f, key=str):
                    if self.way.get(o) is None:
                        continue
                    lean = self.hang(o)
                    self.off(o)
                    put.append(o)
                    for h in lean:
                        self.off(h)
                        put.append(h)
            self.set_(k, w, cu)
            for o in self.called(k, w):
                lean = self.hang(o)
                for h in (o, *lean):
                    self.off(h)
                    put.append(h)
            if put:
                shut.clear()
            self.seen(k, w, put, n)
            for o in sorted(put, key=lambda o: (-self.p[o], str(o))):
                qs[rank[o]].append(o)
            m = tuple(len(d) for d in qs)
            if low is None or m <= low:
                best = (dict(self.way), [list(d) for d in qs])
                if low is None or m < low:
                    since = fell = n
                low = m
            elif any(m) and n - since >= len(self.order):
                for h in list(self.way):
                    self.off(h)
                for h, w_ in best[0].items():
                    if w_ is not None and not self.on_whom(h, w_):
                        self.set_(h, w_)
                for h, w_ in best[0].items():
                    if self.on_whom(h, w_):
                        self.set_(h, w_)
                qs, since, back, self.stuck, m = [collections.deque(d) for d in best[1]], n, back + 1, True, low
                shut.clear()
            r = next((r for r in range(3) if qs[r]), 0)
            if m == low and sum(m) > len(qs[r]) and n - fell >= max(self.TIRED * len(self.order), self.LEAST):
                self.log(f'  ONE SEARCH: {len(qs[r])} set aside after {n} placings, {sum(m) - len(qs[r])} others to have their turn: {[str(k) for k in qs[r]][:12]}', flush=True)
                aside += qs[r]
                qs[r].clear()
                m = low = tuple(len(d) for d in qs)
                best, since, fell = (best[0], [list(d) for d in qs]), n, n
            self.tell(None, sum(m))
            if n % 100 == 0:
                self.hist.append((n, sum(m)))
                self.tell('looking for places', sum(m), len(self.order))
            if n % say == 0:
                self.log(f'  ONE SEARCH placing {n}: {sum(m)} wait ({sum(x in self.lanes for x in qs[0])} lanes), fewest {sum(low)}; '
                         f'hardest {max(self.p.values()):.0f}; {self.told()}; {time.time() - self.t0:.0f} s', flush=True)
        q = [k for d in (*qs, aside) for k in d if self.way.get(k) is None]
        top = sorted(self.p, key=lambda a: -self.p[a])[:12]
        self.log(f'  ONE SEARCH {"DONE" if not q else "STOPPED"} after {n} placings: {len(q)} wait {[str(k) for k in q][:12]}, fewest {sum(low) if low else 0}, back to it {back} times; '
                 f'hardest {[(str(a), round(self.p[a], 1)) for a in top]}; {self.told()}; ways asked {self.asked}, {time.time() - self.t0:.0f} s', flush=True)
        self.placings, self.left = n, list(q)
        return not q

    # ---- last: the whole state made cheaper
    def own(self, k):
        """what agent k's way costs by itself, no other's copper or order in it: its steps, vias, fronts, the run between its ends"""
        w = self.way[k]
        if k in self.lanes:
            L, g = self.lanes[k], self.gap_of[k]
            x = (w[5]['mid'][2] if w[5].get('mid') is not None else 0.0) + (self.leg_own(k) if L.legs == 2 else 0.0) + self.share(k) + self.off_layer(k)
            for (s, start, more), (pts, v) in zip(L.ends, w[2]):
                x += self.walked(s, pts, start) + (self.VIA + float(more[v]) if v is not None and self.pays_via(k, s, v, L.net) else 0.0)
            (La, Lb), (a, b) = w[1], w[4]
            fa, fb = g.at_front(L, ((La, a), (Lb, b)))
            on = g.along(w[5]['on'])
            t = w[5]['thru']
            if t is not None:
                x += float(t[0].run[La][a, t[2]] + t[0].link[La][t[3], b]) + t[0].walked(t[1]) + fa + fb
                return x + g.placed(L, (La, Lb), a, b)
            run = g.runs(w[5]['on'])
            x += float(run[a, b]) + (float(g.runs(w[5]['on'], True)[w[5]['leg'][1]]) if L.legs == 2 else 0.0) + (float(on[a, b]) if isinstance(on, np.ndarray) else on) + fa + fb
            return x + (float(g.change(L, w[5]['tip'], False)[a, b]) if La != Lb else 0.0) \
                + g.placed(L, (La, Lb), a, b)
        a = self.others[k]
        if isinstance(a, Hang):
            if a.at is not None and w[6] == a.later:
                return float(a.round[w[8][0]][w[8][2]])
            return a.ways[w[6]][0] + (self.VIA if w[2] is not None else 0.0) \
                + (self.walked(w[7][0], w[7][1][::-1], ()) if w[7] is not None else 0.0)         # (from the lane on, as it was found: no step leads in from the rim)
        if isinstance(a, Pad):
            x, s, v = a.ways[w[6]][:3]
            if len(w) > 7:
                v = w[2]
                x += self.walked(s, w[7][1], ()) + float(a.on[s][1][v])
            return x + (self.VIA if v is not None and min(self.vias(s, v, a.net), key=str) == k else 0.0)
        if isinstance(a, On):
            if w[4] is not None and self.tie_of(k) is not None:
                return self.tied_own(k, w)
            return 0.0 if w[4] is None else self.walked(w[7][0], w[4], ()) + (float(a.run[w[7][0]][w[9][0], int(np.flatnonzero(w[7][0].edge == w[9][1])[0])])
                                                                              + self.half_parted(a.of) if w[8] is None else 0.0)
        if a.tie is not None and w[5] is None:
            return self.tied_own(k, w)
        if w[4] is None:
            return min(self.among(a, w))
        low = w[5] is not None and len(w[5]) > 2
        if a.goal is not None and w[5] is None:
            (r, c), at = w[4][-1], np.broadcast_to(a.goal.left, (a.side.nl, len(a.side.edge)))
            on = float(at[r, int(np.flatnonzero(a.side.edge == c)[0])])
        else:
            on = float((a.goal.low[w[5][2]][0] if low else a.goal.run)[w[5][1]]) if w[5] is not None else 0.0
        on += self.half_parted(k) if w[2] is None and w[3] is None and w[5] is None else 0.0
        return (self.owes(k) if a.tie is not None else 0.0) + self.walked(a.side, w[4], a.start) + on \
            + (self.VIA + (0.0 if np.isscalar(a.more) else float(a.more[w[2]])) + (self.owed(k, a.goal, True, low) if a.goal is not None else 0.0) if w[2] is not None else 0.0)

    @staticmethod
    def among(a, w):
        """[what it costs] of way w among those party a may choose of; none: it is no longer one of them"""
        return [x for x, tr, v, needs in a.choices if (tuple(tr), v, needs) == (tuple(w[1]), w[2], w[3])]

    @classmethod
    def walked(cls, s, pts, start):
        got = cls.begun(pts, start)
        x = got[1] if got else 0.0
        for (r, c), (r2, c2) in zip(pts[len(got[2]) if got else 0:], pts[(len(got[2]) if got else 0) + 1:]):
            if r == r2:
                i, j = divmod(c, s.nj)
                d = (c2 // s.nj - i, c2 % s.nj - j)
                x += float(s.go_apart[WAYS.index(d), r, i, j])          # (the same as `go` where that leads)
        return x

    def total(self):
        """what the whole state costs: every agent's way by itself, and each two lanes out of order once"""
        x = sum(self.own(k) for k in self.way if self.way[k] is not None) - self.lacked() - self.off_twice()
        got = [(k, self.stands(k, w)) for k, w in self.way.items() if w is not None and (k in self.lanes or w[5] is not None)]
        g = next(iter(self.gap_of.values()))
        x += g.under * sum(self.crossed_under(k) for k in self.lanes if self.way.get(k) is not None) / 2
        for i, (j, A) in enumerate(got):
            one = set(self.fellows(j))
            for k, B in got[i + 1:]:
                for L, a in A if k in one else ():
                    for M, b in B:
                        if L == M and (a[0] - b[0]) * (a[1] - b[1]) < 0:
                            x += g.weight(a, b)
                if g.slot and k in one and A and B and not {L for L, _a in A} & {M for M, _b in B} and (A[0][1][0] - B[0][1][0]) * (A[0][1][1] - B[0][1][1]) < 0:
                    x += g.slot
        if self.several:
            x += sum(g.weight(a, b) for k, _A in got for a, b in self.meetings(k, self.way[k]).values()) / 2
        return x

    def put_back(self, was):
        """the ways `was` {agent: way} stand again, exactly"""
        diff = [k for k in was if self.way.get(k) is not was[k]]
        for k in diff:
            self.off(k)
        for k in sorted(diff, key=lambda k: bool(self.on_whom(k, was[k]))):
            if was[k] is not None:
                self.set_(k, was[k])

    def better(self, deep=16, only=None):
        """THE WHOLE STATE MADE CHEAPER by the same queue: the lane, or the party with a pad to run to, that pays most above what it would
        pay alone takes its cheapest way as if everybody could be put off for one via, whoever is in its way -- on a point or in the order
        -- is put off and laid again in turn AT THE COUNTS THE SEARCH SETTLED AT (recall); kept where the whole then costs less, else
        undone. The dearest first, each once -- and once more when what it pays has changed since, or one it touched (itself, or one put off and laid
        again in its try) has moved: with all of those where they stood it would end as it did. Those laid again at a count of one each fought
        the search's whole fight over: half the tries ended nowhere, and a lane on a plane's layer never came off it. `deep` lanes laid
        again at most: of 31 tries that were kept 30 took no more. `only`: those moved since the whole was last made so; the rest have had their turn"""
        best, kept, n = self.total(), 0, 0
        x0 = best
        mine = list(self.lanes) + [k for k, a in self.others.items() if self.way.get(k) is not None
                                   and (isinstance(a, Agent) and a.goal is not None or self.tie_of(k) is not None and self.way[k][4] is not None)]
        alone = {k: self.alone(k) for k in mine}
        tried, moved, pays = {}, {}, None
        # {lane: (gains so far, what it paid, whom its try touched)}, {who: the gain that moved it last}

        def again(k):
            if k not in tried:
                return True
            at, paid, touched = tried[k]
            return abs(pays[k] - paid) > 1e-6 or any(moved.get(j, 0) > at for j in touched)
        self.pen = True
        while True:
            if pays is None:                # (a try that is not kept leaves everything as it was)
                pays = {k: self.own(k) + self.crossed_cost(k) - alone[k] + sum(self.own(h) for h in self.hang(k) if k in self.lanes) for k in mine}
                if only is not None and not tried:
                    tried.update((k, (0, pays[k], {k})) for k in mine if k not in only)
            k = max((k_ for k_ in mine if again(k_)), key=lambda k_: (pays[k_], str(k_)), default=None)
            if k is None or pays[k] < 0.05:
                break
            tried[k] = kept, pays[k], {k}
            n += 1
            self.tell('making it cheaper', sum(map(again, mine)), len(mine))
            was = dict(self.way)
            self.forget(1.0)
            lean = self.hang(k)
            for h in (*lean, k):
                self.off(h)
            w = self.ask(k)
            ok = w is not None and (bool(lean) or not same_way(w, was[k]))         # (one with pads on it as it lay, too: they are asked again)
            if ok:
                self.recall()
            ok = ok and self.laid_again([*self.place(k, w), *lean], deep, tried[k][2])
            x = self.total() if ok else None
            if ok and x < best - 1e-6:
                best, kept, pays = x, kept + 1, None
                moved.update((j, kept) for j, w_ in self.way.items() if w_ is not was.get(j))
            else:
                self.put_back(was)
        self.log(f'  ONE SEARCH better: {kept} of {n} kept, the whole {x0:.1f} -> {best:.1f}; {self.told()}; {time.time() - self.t0:.0f} s', flush=True)

    def alone(self, k):
        """what lane k, or party k on its way to a pad, would pay with nobody there"""
        self.tell()
        if k in self.others:
            a = self.others[k]
            if self.tie_of(k) is not None:
                return self.tied_alone(k)
            T = np.zeros((1, a.side.n))
            T[0][(a.side.whose != 0) & (a.side.whose != a.num)] = SHUT
            D = a.side.reach(a.start, T, None, one=True)[0]
            by = float(D[a.walk].min()) + self.VIA if a.walk is not None and a.walk.any() else SHUT
            return min(float((D[a.side.edge] + a.goal.run).min()), by + min([a.goal.far + float(np.min(a.goal.left))] + [self.VIA + float(run.min()) for run, _at in a.goal.low.values()]))
        L, g = self.lanes[k], self.gap_of[k]
        if L.legs == 2:
            w = self.pair(k, bare=True)
            return SHUT if w is None else w[0]
        # (the bare lattices are the same all search long: what they cost it to each edge point is settled once, and kept)
        D = self._bare.get(k)
        if D is None:
            D = self._bare[k] = []
            for (s, start, more), edge in zip(L.ends, g.edges):
                T = np.zeros((s.nl, s.n))
                T[0][(s.whose != 0) & (s.whose != L.num)] = SHUT
                D.append(s.reach(start, T, np.where(s.place(L.net), self.VIA + more, SHUT))[:, edge])
        c = g.choice(L, {})
        w = c.least(c.put(*D))
        return SHUT if w is None else w[0]

    def crossed_cost(self, k):
        if k not in self.lanes and getattr(self.others[k], 'goal', None) is None:
            return 0.0
        st = self.standing(k)
        g = self.gap_of[k] if k in self.lanes else self.others[k].goal.gap
        x = g.under * self.crossed_under(k) if k in self.lanes else 0.0
        for L, a in self.stands(k, self.way[k]):
            for b in st.get(L, ()):
                if (a[0] - b[0]) * (a[1] - b[1]) < 0:
                    x += g.weight(a, b, 0.0)
        if g.slot:
            on = {L: a for L, a in self.stands(k, self.way[k])}
            x += g.slot * sum((a[0] - b[0]) * (a[1] - b[1]) < 0 for a in list(on.values())[:1] for M, its in st.items() if M not in on for b in its)
        if self.several:
            x += sum(g.weight(a, b, 0.0) for a, b in self.meetings(k, self.way[k]).values())
        return x

    def place(self, k, w):
        """agent k laid by way w, whoever stands there put off: [those]"""
        cu = self.copper(k, w)
        put = []
        for o in sorted(self.foes(k, w, cu) | self.in_way(k, w), key=str):
            if self.way.get(o) is None:
                continue
            lean = self.hang(o)
            self.off(o)
            put.append(o)
            for h in lean:
                self.off(h)
                put.append(h)
        self.set_(k, w, cu)
        return sorted(put, key=lambda o: (isinstance(self.others.get(o), On), -self.p[o], str(o)))       # (a way on after the via it starts from)

    def settle(self):
        """every party's count, and what every place cost in the end, kept as the search leaves them"""
        self.settled = dict(self.p), [(s.Ht.copy(), s.Hv.copy()) for s in self.sides], {k: a.H.copy() for k, a in self.others.items() if isinstance(a, Pad)}

    def recall(self):
        """...and put back, for the copper that stands now too"""
        p, H, pads = self.settled
        stand = [k for k in self.way if self.way[k] is not None and p.get(k, 1.0) != self.cu[k][1]]
        for k in stand:
            for s, c in self.cu[k][0]:
                s.weigh(k, c, -self.cu[k][1])
        self.p.update(p)
        for s, (t, v) in zip(self.sides, H):
            s.Ht[:], s.Hv[:] = t, v
        for k, h in pads.items():
            self.others[k].H[:] = h
        for k in stand:
            for s, c in self.cu[k][0]:
                s.weigh(k, c, self.p[k], self.p[k])
            self.cu[k] = self.cu[k][0], self.p[k]

    def forget(self, p=1.0):
        """nothing paid for a place nobody holds, everybody's count `p`: for the agents standing too"""
        for s in self.sides:
            s.Ht[:] = 0
            s.Hv[:] = 0
            s.Pt[:] = p * s.Ct
            s.Pv[:] = p * s.Cv
            s.Pe[:] = p * s.Ce
            s.Pw[:] = p * s.Cw
            for Cr, Pr in s.by_row.values():
                Pr[:] = p * Cr
            for own in s.of_net.values():
                for a, w in own.items():
                    own[a] = w[:3] + (p, w[4])
        for a in self.others.values():
            if isinstance(a, Pad):
                a.H[:] = 0
        self.p = {a: p for a in self.p}
        self.cu = {k: (cu, p) for k, (cu, _p) in self.cu.items()}

    def again(self, passes=6, wall=1000.0):
        """each lane, each pad that hangs on one, taken off and laid again as things stand, nobody put off, till none finds a cheaper way"""
        self.pen = True
        self.forget(wall)
        told, moves = {}, 0         # ({whom: how many had moved when it was last told that it lies as cheap as it can}: while nobody moves it would be told so again)
        for r in range(passes):
            moved, x = 0, 0.0
            its = [k_ for k_ in self.order if self.way.get(k_) is not None and (k_ in self.lanes or isinstance(self.others.get(k_), Hang))]
            self.tell('making it cheaper', len(its), len(its))
            for i, k in enumerate(its):
                self.tell(None, len(its) - i)
                if told.get(k) == moves:
                    continue
                w0, cu0 = self.way[k], self.cu[k][0]
                if k in self.others:
                    x0 = self.own(k)
                    self.off(k)
                    w = self.ask(k)
                    if w is not None and w[0] < wall / 2:
                        self.set_(k, w)
                    if self.way[k] is None or self.own(k) >= x0 - 1e-9:
                        self.off(k)
                        self.set_(k, w0, cu0)
                    else:
                        moved, moves = moved + 1, moves + 1
                    told[k] = moves
                    continue
                # (the pads that hang on it with it: it moves where they find a way on to it again, and the whole is no dearer)
                lean = [(h, self.way[h], self.cu[h][0]) for h in self.hang(k)]
                x0 = self.own(k) + self.crossed_cost(k) + sum(self.own(h) for h, _w, _c in lean) if lean else 0.0
                self.off(k)
                for h, _w, _c in lean:
                    self.off(h)
                w = self.ask(k)
                ok = w is not None and w[0] < wall / 2 and not (same_way(w, w0) and (not lean or same_vias(w, w0)))
                if ok:
                    self.set_(k, w)
                    for h, _w, _c in lean:
                        w_ = self.ask(h)
                        ok = ok and w_ is not None and w_[0] < wall / 2
                        if not ok:
                            break
                        self.set_(h, w_)
                    ok = ok and (not lean or self.own(k) + self.crossed_cost(k) + sum(self.own(h) for h, _w, _c in lean) < x0 - 1e-9)
                if not ok:
                    for h, _w, _c in lean:
                        self.off(h)
                    self.off(k)
                    self.set_(k, w0, cu0)
                    for h, w_, c_ in lean:
                        self.set_(h, w_, c_)
                else:
                    moved, moves = moved + 1, moves + 1
                told[k] = moves
            x = sum(self.way[k][0] for k in self.lanes)
            self.log(f'  ONE SEARCH again {r}: {moved} lanes moved; {self.told()}; {time.time() - self.t0:.0f} s', flush=True)
            if not moved:
                break

    def seen(self, k, w, put, n):
        """(a hook: every placing, for a trace)"""

    def shut_ways(self, on):
        """the layers of solid ground shut to the lanes (Gap.ground), or open again. A LANE THAT HAS NO OTHER WAY, with nobody there, keeps them; and
        one that has none even so keeps the places with a blocked way ahead (Gap.blocked), for good"""
        for g in {id(g): g for g in self.gap_of.values()}.values():
            g.shut, g.may = on and bool(g.ground), set()
        # (what is opened to those with no way changes nothing for the others: each is asked once)
        none = [k for k in self.lanes if (self.alone(k) >= NONE if self._no_way is None or self.way else k in self._no_way)] if on else []
        for what, open_ in (('on a layer of solid ground', 'may'), ('by a place with a blocked way ahead', 'must_be')) if none else ():
            for k in none:
                getattr(self.gap_of[k], open_).update({k} | ({self.lanes[k].leg.key} if self.lanes[k].legs == 2 else set()))
            left = [k for k in none if self.alone(k) >= NONE]
            if len(left) < len(none):
                self.log(f'  ONE SEARCH: no way but {what}: {[k for k in none if k not in left]}', flush=True)
            none = left

    # ---- laid again where something has changed
    def track_of(self, k, w):
        """what of a pad's list says which track way w of pad k is: the place, the pad it is tied to, its end, where it turns"""
        v = self.others[k].ways[w[6]]
        return *v[2:5], *v[6:]

    def handed_on(self):
        """every party's way and count, and what the places cost in the end, as bytes: for a search of the same parties made later or elsewhere (go_on)"""
        import io
        import pickle
        names = {id(s): ('side', s.name) for s in self.sides}
        names.update({id(t): ('thru', k, i) for k, g in self.gap_of.items() for i, t in enumerate(g.thru)})

        class P(pickle.Pickler):
            def persistent_id(self, o):
                return names.get(id(o))
        entry = {k: self.track_of(k, w) for k, w in self.way.items() if w is not None and isinstance(self.others.get(k), Pad)}
        out = io.BytesIO()
        P(out).dump((self.way, entry, self.p, {s.name: (s.Ht, s.Hv) for s in self.sides}, self.dives_told))
        return out.getvalue()

    def go_on(self, told, most=None):
        """FROM THE WAYS A SEARCH BEFORE LEFT (`told`: handed_on), a place more kept or ruled out since: every party keeps its way and its count where that way still
        may be -- its via on a place its net may have, and the way one it may still choose --, and those who lost theirs, or stand in somebody's now, are laid again
        in turn, as in the turns (`most` placings at most). Then the whole made cheaper round them. False: not all found one"""
        import io
        import pickle
        sides = {s.name: s for s in self.sides}

        class U(pickle.Unpickler):
            def persistent_load(it, o):
                return sides[o[1]] if o[0] == 'side' else self.gap_of[o[1]].thru[o[2]]
        way, entry, p, H, self.dives_told = U(io.BytesIO(told)).load()

        def may(k, w):
            if w is None:
                return False
            if k in self.lanes:
                return all(v is None or s.place(L.net)[v] for L, ends in ((self.lanes[k], w[2]), *([(self.lanes[k].leg, w[5]['leg'][0])] if self.lanes[k].legs == 2 else []))
                           for (s, _st, _m), (_pts, v) in zip(L.ends, ends))
            a = self.others[k]
            if isinstance(a, Pad):
                if w[6] >= len(a.ways) or self.track_of(k, w) != entry[k]:
                    return False
                s = a.ways[w[6]][1]
                return w[2] is None or s is None or bool(s.place(a.net)[w[2]])
            if not isinstance(a, On) and a.tie is None and w[4] is None and not self.among(a, w):
                return False
            if not isinstance(a, On) and not a.flat and w[2] is None and w[3] is None and w[4] is not None and len(w[4]) > 1:
                return False            # (out on its own layer, where it is to have a via of its own now)
            return isinstance(a, On) or w[2] is None or bool(a.side.place(a.net)[w[2]])
        old, self.waited = {k: way[k] for k in self.order if k in way and may(k, way[k])}, sum(way.get(k) is None for k in self.order)
        self.p.update({k: v for k, v in p.items() if k in self.p})
        for s in self.sides:
            if s.name in H and H[s.name][0].shape == s.Ht.shape:
                s.Ht[:], s.Hv[:] = H[s.name]
        self.way, self.cu, self.off_grid, self.off_vias, self._laid, self._through, self._crossed, self._past = {}, {}, {}, {}, None, None, {}, {}
        return self.round_these(old, most)

    def round_these(self, old, most=None):
        """the ways `old` {party: way} laid, the others round them in turn, and the whole made cheaper for those that moved (nothing stands yet)"""
        self.shut_ways(True)
        ok = self.turns(most, old=old)
        self.shut_ways(False)
        new = {k for k, w in self.way.items() if w is not old.get(k)}
        self.log(f'  ONE SEARCH went on from the field before: {len(new)} of {len(self.way)} parties laid again', flush=True)
        return self.made_cheaper(ok, new) if ok or most is None else False

    def made_cheaper(self, ok, only=None):
        """the whole, once everybody has a way (`ok`) -- or every lane has: nobody is put off for good in it, so who still waits loses nothing. `ok`"""
        self.seeking = False
        if ok or all(self.way.get(k) is not None for k in self.lanes):
            self.settle()
            self.again()
            self.bring_together()
            self.better(only=only)
            self.apart()
        return ok

    def no_room(self):
        """[lane] WHO CROSSES A LANE OF ANOTHER BUS WHERE NEITHER HAS ROOM FOR A DIVE (one_buses.meet), of a field searched without knowing of it (Buses.dives_told). It is asked of a field
        that has settled, and the best start is searched once more with that told (lattice_group.batches): told to every search from its first round on, one that ends with no such crossing
        came out another, the starts lie further apart than what one crossing costs, and a bus was left with ends no plan was found for. Who is in the way laid again round the settled
        field instead, two of them came out 2 and 20 vias dearer than searched anew"""
        told, self.dives_told = self.dives_told, True
        got = sorted(str(k) for k, w in self.way.items() if w is not None and self.bus_of(k) is not None and any(Gap.clash(*two) for two in self.meetings(k, w).values()))
        self.dives_told = told
        return got

    def lay_again(self, keys):
        """the parties `keys`, whose ways are no longer theirs to have, laid again at the counts the search settled at; False: not all found one, and all is as it was"""
        was = dict(self.way)
        self.recall()
        for k in was:
            self.off(k)
        if self.round_these({k: w for k, w in was.items() if k not in keys}):
            return True
        self.put_back(was)
        return False

    def run(self, told=None, most=None):
        """everybody laid; from the ways `told` (go_on), and in `most` placings or not at all, where they are given. False: not all found one"""
        if told is not None:
            if self.go_on(told, most):
                self.relieve()
                return True
            if most is not None:
                return False
            if len(self.left) <= self.waited:
                # (WHO HAD NONE IN THE FIELD BEFORE EITHER IS NO REASON TO LAY IT WHOLE: three lanes with no way at all had every further round of a field for a pad or two searched from its start, eight
                # minutes each, and the same three waited at the end)
                self.log(f'  ONE SEARCH: {len(self.left)} without a way from there, no more than in the field before', flush=True)
                return False
            self.log('  ONE SEARCH: not all found a way from there; laid whole', flush=True)
            for k in list(self.way):
                self.off(k)
            self.p.update((k, 1.0) for k in self.p)
            for s in self.sides:
                s.Ht[:], s.Hv[:] = 0, 0
            for a in self.others.values():
                if isinstance(a, Pad):
                    a.H[:] = 0
        self.shut_ways(True)
        ok = self.rounds() or self.turns()
        self.shut_ways(False)
        if self.made_cheaper(ok):
            self.relieve()
        return ok

    def relieve(self):
        """THE STRIPS BEFORE A PART'S EDGE (one_sides.right_before), asked of a field that has settled: where more lanes come out in front of a thing, to one side, than fit between it and the
        edge, whoever comes out there from now on puts off the one that costs least, as in any passage, and those too many are laid again. Not from the first round on: there every lane still
        lies where it likes best, on top of the others, and a field that never came to fill one came out another"""
        room = {g: r for k in self.lanes if self.way.get(k) is not None and self.way[k][5].get('mid') for g, r in self.way[k][5]['mid'][4].items() if len(g) > 2}
        wide = lambda g: sum(self.lanes[j].width for j in self.through()[g])          # noqa: E731
        over = [g for g, r in sorted(room.items(), key=lambda t: str(t[0])) if wide(g) > r + 1e-6]
        if not over or self.strips:
            return
        self.log('  ONE SEARCH: too many lanes come out in front of ' + '; '.join(f'{g[1][1]} at {g[1][0]} on {g[0]}: {wide(g):.1f} where {room[g]:.1f} fit' for g in over)
                 + ' -- laid again with that room kept', flush=True)
        self.strips = True
        if not self.lay_again(()):
            self.strips = False
            self.log('  ONE SEARCH: not all found a way then: left as it was', flush=True)
