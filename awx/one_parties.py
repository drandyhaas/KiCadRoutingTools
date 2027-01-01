"""THE PARTIES OF THE ONE SEARCH THAT ARE NO LANE (one_search.Search inherits `Parties`): what a ball, a pin, a pad of another part and the way
on from a via are offered as things stand, and what copper of its own net means to each.

A ball or a pin (one_search.Agent): a via on a place beside it, a tie to a neighbour, a way on its own layer to a via, to copper of its net that
stands, or to a pad close by (one_search.Goal). A pad of another part (`Pad`) stands on no point of a lattice: a track of one diagonal run and one straight one takes it to a
via, to another pad of its net or to a barrel. And where a via is not the end -- its net has no pour, or none where the via stands -- its way
on (`On`). Who ends on another's copper hangs on it, and is put off with it. Python and numpy alone."""
import collections
import math

import numpy as np

from lane_ways import crossings, distinct

OUT = 'out'             # (Parties.piece: nothing more to do)
PAST_KEPT = 16          # (Parties.past: of so many parties, the last asked, whom each of their ways meets)
SHUT = 1e5              # (no way: dearer than any way there is -- and small enough that a sum of them loses no digit)
NONE = SHUT / 2


def seg_near(a, b, c, d, bar):
    """whether the straight lines a-b and c-d come nearer each other than `bar`"""
    for i in (0, 1):
        if min(a[i], b[i]) - max(c[i], d[i]) >= bar or min(c[i], d[i]) - max(a[i], b[i]) >= bar:
            return False                    # (their boxes stand that far apart)

    def far(q, u, v):
        x, y = v[0] - u[0], v[1] - u[1]
        t = min(1.0, max(0.0, ((q[0] - u[0]) * x + (q[1] - u[1]) * y) / (x * x + y * y))) if x or y else 0.0
        return math.hypot(q[0] - u[0] - t * x, q[1] - u[1] - t * y)

    def turn(u, v, w):
        return (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
    return turn(a, b, c) * turn(a, b, d) < 0 and turn(c, d, a) * turn(c, d, b) < 0 or min(far(a, c, d), far(b, c, d), far(c, a, b), far(d, a, b)) < bar - 1e-9


def near_line(A, B, c, d, bar):
    """[n]: seg_near of each of the straight lines A[n]-B[n] and the one c-d"""
    c, d, out = np.asarray(c, float), np.asarray(d, float), np.zeros(len(A), bool)
    at = np.flatnonzero((np.minimum(A, B) < np.maximum(c, d) + bar + 1e-9).all(1) & (np.maximum(A, B) > np.minimum(c, d) - bar - 1e-9).all(1))
    a, b = A[at], B[at]

    def far(q, u, v):
        x, w = q - u, v - u
        n = (w ** 2).sum(-1)
        t = np.clip((x * w).sum(-1) / np.where(n > 0, n, 1.0), 0.0, 1.0)
        return np.hypot(x[..., 0] - t * w[..., 0], x[..., 1] - t * w[..., 1])

    def turn(u, v, w):
        return (v[..., 0] - u[..., 0]) * (w[..., 1] - u[..., 1]) - (v[..., 1] - u[..., 1]) * (w[..., 0] - u[..., 0])
    off = np.minimum(np.minimum(far(a, c, d), far(b, c, d)), np.minimum(far(c, a, b), far(d, a, b))) - (bar - 1e-9)
    hit = (off < 0) | (turn(a, b, c) * turn(a, b, d) < 0) & (turn(c, d, a) * turn(c, d, b) < 0)
    for n in np.flatnonzero(np.abs(off) < 1e-9).tolist():           # (a last digit decides: as it is told of one)
        hit[n] = seg_near(a[n].tolist(), b[n].tolist(), c.tolist(), d.tolist(), bar)
    out[at[hit]] = True
    return out


class Crossed:
    """WHOM EACH WAY OF A PAD CROSSES (Parties.crosses), as far as it was asked, kept from one asking of the pad to the next: a pad with lanes all round it looks at a thousand ways before it has
    its cheapest, each time somebody near it has moved, and of a hundred parties two or three have. `till`: how many moves (Parties.moved) it knows of; `asked`: how many ways were, this time"""
    __slots__ = ('till', 'asked', 'row', 'who', 'by', 'its', 'new')

    def __init__(self, till):
        self.till, self.asked, self.row, self.who, self.by, self.its, self.new = till, 0, {}, [], {}, np.zeros((0, 5)), []

    def get(self, i):
        """whom way i crosses, None: not asked yet"""
        self.asked += 1
        return self.who[self.row[i]] if i in self.row else None

    def put(self, i, line, who):
        r = self.row[i] = len(self.who)
        self.who.append(who)
        for o in who:
            self.by.setdefault(o, set()).add(r)
        self.new += [(*a, *b, r) for a, b in zip(line, line[1:])]
        return who

    def again(self, o, crossed):
        """party o has moved: `crossed` ([n, 2], [n, 2]) -> [n]: which straight tracks cross it now"""
        if self.new:
            self.its, self.new = np.concatenate([self.its, np.array(self.new, float)]), []
        now, was = set(self.its[crossed(self.its[:, :2], self.its[:, 2:4]), 4].astype(int).tolist()), self.by.pop(o, set())
        for r in was - now:
            self.who[r].discard(o)
        for r in now - was:
            self.who[r].add(o)
        if now:
            self.by[o] = now


class Pad:
    """A PAD OF ANOTHER PART in the area of one or more sides, on no point of theirs: `ways` [(price of its track, side, the place its via stands on, the pad it is
    tied to, (x, y) it runs to, the parties that would stand there too[, where it turns; None, or left out: straight there])] -- a track on its own layer from `at` to a via of its
    net on a side's point (side, c), to another pad of its net, or to a barrel (neither), by one diagonal run and one straight one: each order that is clear a way of
    its own, one behind the other (`shapes`). `cast`: on what its track has a shadow, [(side, bars, X, Y)].
    A via of a net no pour joins is not the end: `On`. The cheapest track first.
    `near`: to how many places its ways cost no more than a via over its cheapest -- what it has to choose from as long as nobody is in its way.
    OR IT WALKS: `on` {side: ([c] what a track to that point beside it costs, SHUT where none; [c] what a via of its net there has still to go to its
    pour, SHUT where none may stand; [c] the straight line's price: no way there costs less; {c: [where each such track turns]})}: from such a point along the lattice, on its own
    layer, to a via's place (Parties.walk). One such track is all a pad has
    where something stands across its way on every side but one. Those first pieces stand behind its ways at one go in `ways`, from `straight` on"""
    __slots__ = ('key', 'net', 'ways', 'layer', 'at', 'cast', 'step', 'depth', 'num', 'H', 'memo', 'near', 'straight', 'on', 'piece_at')

    def __init__(self, key, net, ways, layer, at, cast, step, depth=98.0, on=None):
        self.near = len({(w[1], w[2], w[3], w[4]) for w in ways if w[0] <= ways[0][0] + 1.0}) if ways else 1         # (prices are in vias)
        self.straight, self.on, self.piece_at = len(ways), on or {}, {}
        ways = list(ways)
        for s, (near, _left, _far, *turns) in self.on.items():
            for c in np.flatnonzero(near < NONE).tolist():
                self.piece_at[s, c] = len(ways)
                ways += [(float(near[c]), s, c, None, s.xy(c), (), v) for v in (turns[0][c] if turns else (None,))]
        self.key, self.net, self.ways, self.layer, self.at, self.cast, self.step, self.depth = key, net, ways, layer, at, cast, step, depth
        self.num, self.H, self.memo = 0, np.zeros(len(ways)), {}

    def track(self, i):
        """[(x, y)] the track of its way i: from its middle by where it turns to its end"""
        w = self.ways[i]
        return [self.at, *((w[6],) if len(w) > 6 and w[6] is not None else ()), w[4]]

    def shapes(self, i):
        """its way i and the one behind it where that is the same track turning at the other end"""
        return (i, i + 1) if i + 1 < len(self.ways) and self.ways[i][1:5] == self.ways[i + 1][1:5] and (i < self.straight) == (i + 1 < self.straight) else (i,)

    def copper(self, i, via=True):
        """[(side, (no tracks on points, its via, its net, shadow, what of it holds against its own net too))] of its way i (`via`: with the via at its end)"""
        got = self.memo.get((i, via))
        if got is None:
            s, v, _o, to = self.ways[i][1:5]
            pts = self.track(i)
            line = pts[:1]
            for a, b in zip(pts, pts[1:]):
                n = max(1, int(math.ceil(math.dist(a, b) / self.step)))
                line += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
            got = self.memo[(i, via)] = self.shadows(line, s, v if via else None, to)
        return got

    def shadows(self, line, s, v, to):
        """copper, of a track along the points `line` and a via on place v (None: none) of side s, at `to`"""
        got, none = [], np.zeros(0, np.int64)
        for S2, bars, X2, Y2 in self.cast:
            st, sv = S2.cast(S2, bars, X2, Y2, line, self.layer, None, self.step) if len(line) else (none, none)
            a, b = (none, none) if v is None else S2.shadow((), v) if S2 is s else S2.cast(S2, bars, X2, Y2, (), (), to)
            if len(st) or len(sv) or len(a) or len(b):
                here = v if S2 is s else None
                got.append((S2, ((), here, self.net, (distinct((st, a), S2.na * S2.n), distinct((sv, b), S2.n)), b if here is None else b[b != here])))
        return got

    def walked(self, w):
        """copper, of a way w that walks: its first piece, its track along the lattice, its via"""
        s, pts = w[7]
        c, none = pts[-1][1], np.zeros(0, np.int64)
        if (w[6], c) not in self.memo:
            self.memo[w[6], c] = self.copper(w[6], False) + self.shadows((), s, c, s.xy(c))
        return self.memo[w[6], c] + [(S2, q + (none,)) for S2, q in s.shadows(pts, None, self.net)]


class Hang(Pad):
    """A PAD ON A LANE'S OWN NET that is neither of its ends -- a strap's, a termination's --: it HANGS ON ITS LANE `lane` (`leg` 1: a pair's second leg),
    on whatever of the lane's copper is cheapest as that stands: its via, its track, or by a via of its own its track on another layer. `ways`: a track
    to each point of the lane's two sides that it sees (Pad), a via's place or not; `reach` {side: [c] what that track costs, SHUT where it sees none}.
    THE LANE PAYS for where it leaves the pad: at its end `end`, the one nearer the pad, its way is asked for with the pad's track to it (Side.reach_by). So it
    brings its via to the pad, or passes it, where that is cheap; the pad comes after it, and has what is cheapest then.
    OR IT IS LEFT TO THE LATER STEPS, which go round what stands there: `round` {side: [c] what that costs from the lane's copper on c}, as `ways`' entry number `later`,
    no copper of the search's. A row of pads close together sees its lanes by tracks across one another: with none but those, one of them always waited,
    and whoever is asked when all are laid was never asked"""
    __slots__ = ('lane', 'leg', 'end', 'reach', 'index', 'round', 'later')

    def __init__(self, key, net, ways, layer, at, cast, step, lane, leg, end, reach, round_=None):
        super().__init__(key, net, ways, layer, at, cast, step)
        self.lane, self.leg, self.end, self.reach = lane, leg, end, reach
        self.index = {s: np.full(s.n, -1) for s in reach}
        for i, w in reversed(list(enumerate(ways))):
            self.index[w[1]][w[2]] = i
        self.round, self.later = round_, None if round_ is None else len(self.ways)
        if round_ is not None:
            self.ways = self.ways + [(min(float(v.min()) for v in round_.values()), None, None, None, at, ())]
            self.H = np.zeros(len(self.ways))

    def copper(self, i, via=True):
        return [] if i == self.later else super().copper(i, via)


class Out(Hang):
    """THE WAY OUT A LANE KEEPS for pads of its net that stand elsewhere, off all ground the search knows: from its copper along the lattice to a point of a rim, where the steps
    after can go on. A Hang without a pad (`at` None): `ways` the rim's points, `reach` {side: [row, c]} what ending there costs, SHUT off the rim. It has no via of its own: the
    lane comes out at a rim itself"""
    __slots__ = ()

    def __init__(self, key, net, reach, cast, step, lane, leg, end):
        ways = sorted(((float(v[r, c]), s, int(c), None, s.xy(int(c)), (), int(r)) for s, v in reach.items() for r, c in zip(*np.nonzero(v < NONE))), key=lambda t: (t[0], t[1].name, t[6], t[2]))
        super().__init__(key, net, [t[:6] for t in ways], None, None, cast, step, lane, leg, end, reach)
        self.index = {s: np.full(v.shape, -1) for s, v in reach.items()}
        for i, t in enumerate(ways):
            self.index[t[1]][t[6], t[2]] = i

    def copper(self, i, via=True):
        return []


class On:
    """THE WAY ON of party `of`, a ball's, a pin's or a pad's whose net no pour joins, or none where its via stands: from its via, on any layer, out of the side or to other copper
    of its net that has one -- a via shut in on every layer serves nobody. `whole`: every pad of its net is a party of
    the search: hanging together they are all there is. `run` {side: [row, edge point]} what is left from there to the net's next pad elsewhere, in vias"""
    __slots__ = ('key', 'net', 'of', 'run', 'whole', 'depth', 'num', 'tie')

    def __init__(self, key, net, of, run, whole=False, depth=-1.0):
        self.key, self.net, self.of, self.whole, self.depth, self.num, self.tie = key, net, of, whole, depth, 0, None
        self.run = {s: np.broadcast_to(v, (s.nl, len(s.edge))) for s, v in run.items()}


class Tie:
    """THE PADS OF ONE NET NO POUR JOINS THAT STAND ON SIDE `side`, balls and pads of other parts, ARE TIED TOGETHER THERE, a tree: each has one way, over all layers, to
    copper of its net that does not hang on it -- a ball's bare pad is such copper --, or out of the side, on toward the net's pads elsewhere: `run` [row, edge
    point] what is left from there to the nearest, in vias. One goes out (`whole`: none has to, the net has no pad elsewhere); every further one leaves the later
    steps one more join to find: its length at `mm` a millimetre, and the two vias of a track laid when the lanes stand (Parties.tied)"""
    __slots__ = ('side', 'run', 'whole', 'mm')

    def __init__(self, side, run, whole, mm):
        self.side, self.run, self.whole, self.mm = side, np.broadcast_to(run, (side.nl, len(side.edge))), whole, mm


class Parties:
    """what one_search.Search asks for a party that is no lane"""

    def far_apart(self, j, k):
        """whether j and k are two parties on their way to pads close by at two parts: neither comes to where the other is, whatever their order --
        or stand in two buses' orders, which say nothing of the two (one_buses)"""
        return self.several and self.other_bus(j, k) or j in self.others and k in self.others and getattr(self.others[j], 'side', None) is not getattr(self.others[k], 'side', None)

    def owed(self, k, g, laid=False, low=False):
        """what party k by a via owes beyond it for the way to its pad close by (Goal.far; `low`: the via there alone): the via at that pad is one for all of
        its net who come there -- it stands already where another does; `laid`: of those laid, the first's"""
        far = self.VIA if low else g.far
        if g.end is None:
            return far
        got = [j for j, b in self.others.items() if getattr(getattr(b, 'goal', None), 'end', None) is g.end and self.way.get(j) is not None
               and self.way[j][2] is not None and (laid or j != k)]
        return far - self.VIA * (min(got, key=str) != k if laid and got else bool(got))

    def bears(self, o, out):
        """whether a strap may end on ball o: it has a via beside it -- or, `out`, a way of its own to a pad of its net"""
        w = self.way.get(o)
        return w is not None and w[3] is None and (w[2] is not None and w[4] is None or out and self.others[o].goal is not None and (w[2] is not None or w[5] is not None))

    def other(self, k, hangs=True):
        """the cheapest choice of agent k: (price, tracks, via, needs, the points of a way out or None); `hangs` False: none that ends
        on another's copper"""
        a = self.others[k]
        if a.tie is not None and hangs:
            return self.tied(k)
        s = a.side
        T, V, E = self.maps(s, a.num, a.net)
        best = None
        ok = s.place(a.net)
        for x, tr, v, needs in a.choices if a.tie is None else ():
            if needs is not None and not self.bears(needs, a.goal is not None):
                continue
            c = x + sum(T[r, q] if r < s.nl else 0.0 for r, q in tr) + (max(float(E[1][q]) for _r, q in tr) if tr and self.pen else 0.0)
            if v is not None:
                if not ok[v]:
                    continue
                # (a via of its net stands there: no new one)
                c += -self.VIA if a.net in s.at_via.get(v, {}).values() else V[v] + (float(s.Pv[v] - s.Pw[v]) if self.pen else 0.0)
            if c < NONE and (best is None or c < best[0] - 1e-12):
                best = (c, tr, v, needs, None, None)
        if a.flat or a.walk is not None:
            D = s.reach(a.start, T[:1], None, one=True, E=E)
            self.asked += 1
            ways = []
            if a.flat:
                e = D[0][s.edge]
                if k in self.both_of:
                    e = e + self.out_flat(k)
                if a.goal is not None:
                    e = e + a.goal.run + a.goal.crossings(self.standing(k)) + (self.meets_from(k) if self.several else 0.0)
                i, asked = int(e.argmin()), set()
                while a.goal is not None and e[i] < NONE and i not in asked:
                    # (what its way on past the edge would put off: asked where the choice falls)
                    asked.add(i)
                    e[i] += self.past(k, (float(a.goal.at[0][i]), i))
                    i = int(e.argmin())
                ways.append((float(e[i]), int(s.edge[i]), None, None if a.goal is None else (float(a.goal.at[0][i]), i)))
            if a.walk is not None:
                # (a place where a via of its net stands is no new one: to end on that is to hang on it, below -- on a side that does not join, a
                # pad's of another part alone)
                its = [q for q in s.at_via if any(s.joins or isinstance(self.others[o], Pad) for o in self.vias(s, q, a.net))]
                if a.goal is not None:
                    best = self.by_layer(k, best, T, V, E, its)
                elif a.tie is None:
                    e = np.where(a.walk, D[0] + V + self.VIA + a.more, SHUT)
                    e[its] = SHUT
                    c = int(e.argmin())
                    ways.append((float(e[c]), c, c, None))
                # (...or on copper of its net that stands: a neighbour's via or its track, no via more -- it hangs on that party. As far
                # from the via, all along that copper, as a via is worth and no farther: beyond, it wants one of its own)
                hung = set(self.hang(k))
                for o in sorted((o for o in s.of_net.get(a.net, ()) if s.joins or isinstance(self.others[o], Pad)), key=str) if hangs else ():
                    on = self.trunk(o) if o != k and o not in hung and self.side_of(o) is s else ()
                    if not on:
                        continue
                    left = self.rests(o)
                    # (a point too far even straight across is not asked for its way)
                    near = [q for q in on if D[0][q] < NONE and left.get(q, SHUT) + s.R_step * min(
                        abs(q // s.nj - c0 // s.nj) + abs(q % s.nj - c0 % s.nj) for c0, _x, _p, _o in a.start) <= self.VIA + 1e-9]
                    for c in sorted(near, key=lambda q: (D[0][q], q)):
                        pts, _v = s.trace(a.start, D, T[:1], None, 0, c, E)
                        if self.walked(s, pts, a.start) + left[c] <= self.VIA + 1e-9:
                            ways.append((float(D[0][c]), c, None, o))
                            break
            for x, c, v, at in ways:
                if x < NONE and (best is None or x < best[0] - 1e-12):
                    pts, _v = s.trace(a.start, D, T[:1], None, 0, c, E)
                    lean = at if v is None and at is not None and a.goal is None else None
                    best = (x, self.bare(s, pts, a.start), v, lean, pts, None if lean is not None else at)
        return best

    def tie_of(self, k):
        """the Tie party k is laid by, None where it is by none: a ball's own; a way on's, by the side its piece stands on"""
        a = self.others.get(k)
        if not isinstance(a, On):
            return getattr(a, 'tie', None)
        at = self.piece(a.of) if a.tie else None
        return a.tie.get(at[0]) if at is not None and at != OUT else None

    @staticmethod
    def pad_ways(s, b):
        """[(point of row 0, price, points)]: how a track of its own net comes on to ball b's bare pad on side s: from that point back over the pad's own to the ball"""
        out = []
        for c, x, before, _open in b.start:
            if before:
                out.append((c, x, tuple(before[::-1])))
                continue
            i, j = divmod(c, s.nj)
            out += [(c + d, float(s.go[w, 0, i, j]), (c,)) for w, (d, ok) in enumerate(((s.nj, i + 1 < s.ni), (-s.nj, i > 0), (1, j + 1 < s.nj), (-1, j > 0))) if ok and s.go[w, 0, i, j] < NONE]
        return out

    def tied_near(self, t, net, but):
        """[n, 2] mm: where the parties of `net` in Tie t stand that are laid and not among `but`"""
        s, got = t.side, []
        for o in self.parties[net]:
            if o not in but and self.way.get(o) is not None:
                b = self.others[o]
                if getattr(b, 'tie', None) is t:
                    got.append(s.xy(b.start[0][0]))
                got += [s.xy(cu[1]) for s2, cu in self.cu[o][0] if s2 is s and cu[1] is not None]
        return np.array(got, float).reshape(-1, 2)

    def join_later(self, t, near, q):
        """what the join left to the later steps costs between a way out that ends at the points `q` [n, 2] and what stands of its net (tied_near)"""
        return 2 * self.VIA + t.mm * np.hypot(q[:, None, 0] - near[None, :, 0], q[:, None, 1] - near[None, :, 1]).min(1) if len(near) else np.zeros(len(q))

    def owes(self, k):
        """join_later of party k as it is laid: none of the first of its Tie that goes out, whoever hangs on another"""
        t, a = self.tie_of(k), self.others[k]
        roots = lambda o: self.way.get(o) is not None and self.tie_of(o) is t and self.way[o][8 if isinstance(self.others[o], On) else 3] is None \
            and (not isinstance(self.others[o], On) or self.way[o][4] is not None)         # noqa: E731
        if t is None or not roots(k) or k == min((o for o in self.parties[a.net] + self.ons[a.net] if roots(o)), key=str):
            return 0.0
        of = a.of if isinstance(a, On) else k
        return float(self.join_later(t, self.tied_near(t, a.net, {of, *self.hang(of)}), np.array([t.side.xy(self.way[k][4][-1][1])], float))[0])

    def waits_bare(self, k, but=()):
        """the balls of party k's net that stand for the net's one piece with no copper at all, waiting for the rest (none of `but`: they hang on k): one that leaves its own join to
        the later steps puts them off, and they come on to it or lay a via of their own"""
        t = self.tie_of(k)
        return set() if t is None or not t.whole else {o for o in self.parties[self.net(k)] if o != k and o not in but and getattr(self.others[o], 'tie', None) is t
                                                       and self.way.get(o) is not None and self.way[o][2] is None and self.way[o][3] is None and len(self.way[o][4]) == 1}

    def leaves(self, k, w):
        """waits_bare, where party k by way w leaves the join with what stands of its net to the later steps"""
        t, a = self.tie_of(k), self.others[k]
        if t is None or not t.whole or w[8 if isinstance(a, On) else 3] is not None or w[4] is None or not isinstance(a, On) and w[2] is None and len(w[4]) == 1:
            return set()
        of = a.of if isinstance(a, On) else k
        return self.waits_bare(k, {of, *self.hang(of)})

    def tied_own(self, k, w):
        """what way w of party k of a Tie costs by itself (Search.own): its steps, its via, what is left past the edge or to find later"""
        t = self.tie_of(k)
        s, pts, o = t.side, list(w[4]), w[8] if isinstance(self.others[k], On) else w[3]
        x, tail = 0.0, w[10] if isinstance(self.others[k], On) else w[6]
        if tail:
            pts = pts[:-len(tail)]
            x = min(x_ for c, x_, q in self.pad_ways(s, self.others[o]) if (0, c) == pts[-1] and q == tail)
        if len(pts) > 1:
            x += self.walked(s, pts, getattr(self.others[k], 'start', ()))
        if o is None and not t.whole:
            x += float(t.run[pts[-1][0], int(np.flatnonzero(s.edge == pts[-1][1])[0])])
        return x + (self.VIA if w[2] is not None else 0.0) + self.owes(k)

    def tied_alone(self, k):
        """the least party k of a Tie could pay, with nobody in its way: to the nearest pad of its net on that side, or out"""
        a, t = self.others[k], self.tie_of(k)
        s, on = t.side, isinstance(a, On)
        T, c = np.zeros((s.nl, s.n)), self.piece(a.of)[1] if on else None
        T[0][(s.whose != 0) & (s.whose != a.num)] = SHUT
        D = s.reach([(c, 0.0, [], [])] if on else a.start, T, np.where(np.arange(s.n) == c, 0.0, SHUT) if on else np.where(s.place(a.net), self.VIA, SHUT))
        its = [b for o, b in ((o, self.others[o]) for o in self.parties[a.net] if o != (a.of if on else k)) if getattr(b, 'tie', None) is t]
        if t.whole:
            out = 0.0 if not its else SHUT
        else:
            out = float((D[:, s.edge] + t.run).min()) if on or a.goal is None else float((D[0, s.edge] + a.goal.run).min())
        return min([out] + [float(D[0, q]) + x for b in its for q, x, _tail in self.pad_ways(s, b)])

    def tied(self, k, at=None):
        """the cheapest way of party k of a Tie, as Parties.other has them -- (price, tracks, via, whom it hangs on, points, None or its way to a pad close by, the points of
        that one's bare pad it ends in) -- or, `at` (side, place): of the way on from the via there, as Parties.onward, those points with it"""
        a, t = self.others[k], self.tie_of(k)
        s, of = t.side, a.of if at is not None else k
        T, V, E = self.maps(s, a.num, a.net, True)
        if at is None:
            start = a.start
            V = np.where(s.place(a.net), V + self.VIA, SHUT)
            V[[q for q in s.at_via if self.vias(s, q, a.net)]] = SHUT           # (a via of its net there: it hangs on that, below)
        else:
            start, V = [(at[1], 0.0, [], [])], np.full(s.n, SHUT)
            V[at[1]] = 0.0
        D = s.reach(start, T, V, E=E)
        self.asked += 1
        if at is not None and (s.edge == at[1]).any():
            D[:, at[1]] = np.minimum(D[:, at[1]], 0.0)          # (its via on the rim itself: no step leads in there)
        hung, best = {k, of, *self.hang(of)}, None
        # (what hangs together with the via there is no other copper of the net: two pads on one via each ended on the other, and the ball beside them stood bare, joined to nothing)
        here = self.hangs(a.net, at, k) if at is not None else ()
        for o in self.parties[a.net] + self.ons[a.net]:
            if o in hung or self.way.get(o) is None or here and self.piece(o) in here:
                continue
            on = [(float(D[r, c]), r, c, ()) for s2, cu in self.cu[o][0] if s2 is s
                  for r, c in [q for q in cu[0] if q[0] < s.nl] + ([(r, cu[1]) for r in range(s.nl)] if cu[1] is not None else [])]
            if getattr(self.others[o], 'tie', None) is t:
                on += [(float(D[0, c]) + x, 0, c, tail) for c, x, tail in self.pad_ways(s, self.others[o])]
            x, r, c, tail = min(on, default=(SHUT, 0, 0, ()))
            if x < (NONE if best is None else best[0] - 1e-12):
                best = x, r, c, o, tail
        # (out: the one way the net has from here -- or one more, and a join left to the steps after)
        near = self.tied_near(t, a.net, hung)
        if at is None and a.goal is not None:
            w = self.other(k, hangs=False)
            if w is not None:
                x = w[0] + float(self.join_later(t, near, np.array([s.xy(w[4][-1][1])], float))[0])
                if best is None or x < best[0] - 1e-12:
                    return (x, *w[1:3], None, *w[4:6], ())
        elif t.whole and (at is not None or not len(near)):
            x = float(self.join_later(t, near, np.array([s.xy(start[0][0])], float))[0]) + self.to_put_off(self.waits_bare(k, hung) if len(near) else ())
            if best is None or x < best[0] - 1e-12:
                best = x, None, start[0][0], None, ()
        elif t.whole:
            # (A BALL WHOSE JOIN IS LEFT TO THE LATER STEPS HAS A VIA, whence they can go on: a bare one, shut in by what stands round it, was left open for good)
            # (...one on the side's edge too: no step leads in there, so `reach` has it on no other layer)
            e = np.concatenate((D[1:s.nl], np.full((1, s.n), SHUT)))
            e[-1, s.edge] = np.minimum(D[0][s.edge] + V[s.edge], SHUT)
            e += self.join_later(t, near, s.points())
            r, c = divmod(int(e.argmin()), s.n)
            x = float(e[r, c])
            if x < (NONE if best is None else best[0] - 1e-12) and x + self.to_put_off(self.waits_bare(k, hung)) < (NONE if best is None else best[0] - 1e-12):
                best = x + self.to_put_off(self.waits_bare(k, hung)), r + 1, c, None, ()
        else:
            e = D[:, s.edge] + t.run
            if at is None and not a.flat:
                e[0] = SHUT
            if best is None or float(e.min()) < best[0]:
                e = e + self.join_later(t, near, np.array([s.xy(int(c)) for c in s.edge], float))
                r, i = divmod(int(e.argmin()), e.shape[1])
                if e[r, i] < (NONE if best is None else best[0] - 1e-12):
                    best = float(e[r, i]), r, int(s.edge[i]), None, ()
        if best is None:
            return None
        x, r, c, o, tail = best
        # (it stands there already: a net with all its pads here, a via on the rim)
        pts, via = ([(r or 0, c)], None) if r is None or at is not None and c == at[1] else s.trace(start, D, T, V, r, c, E) if r < s.nl \
            else (s.trace(start, D, T, V, 0, c, E)[0] + [(1, c)], c)
        way = pts + [(0, q) for q in tail]
        if at is not None:
            return x, pts[1:], None, None, way, None, (of,) + ((o,) if o is not None else ()), at, o, way[-1], tail
        return x, self.bare(s, pts, start) if len(pts) > 1 else [], via, o, way, None, tail

    def tie_copper(self, k, w):
        """[(side, copper)] of way w of a ball that is tied: no obstacle to its own net but by its via's hole"""
        s, v, none = self.others[k].side, w[2], np.zeros(0, np.int64)
        return [(S2, c + (none if v is None else c[3][1] if S2 is not s else np.setdiff1d(s._off([v], s.vv), [v]),)) for S2, c in s.shadows(w[1], v, self.others[k].net)]

    def by_layer(self, k, best, T, V, E, not_at=()):
        """the cheapest way of party k by a via (none on the places `not_at`) and on along another layer out of its side, to the via at its pad close by
        (Goal.low) or from the edge on left to a later step (Goal.left; one that is tied leaves its net's others that: Tie), where it costs less than `best`; what its
        copper past the edge puts off is asked where the choice falls"""
        a = self.others[k]
        s, g = a.side, a.goal
        V = np.where(a.walk, V + self.VIA + a.more, SHUT)
        V[list(not_at)] = SHUT
        on = [L for L in g.low if L in s.row and 0 < s.row[L] < s.nl]
        left = list(range(1, s.nl)) if a.tie is None else []
        if not on and not left:
            return best
        D, standing, n = s.reach(a.start, T, V, E=E, rows=sorted({s.row[L] for L in on} | set(left))), self.standing(k), len(on)
        self.asked += 1
        e = [D[s.row[L]][s.edge] + g.low[L][0] + g.crossings(standing, L) + (self.meets_from(k, L) if self.several else 0.0) + self.owed(k, g, low=True) for L in on]
        # (a via on the edge itself is out at once, on every layer: no step leads in there)
        rim, run = D[0][s.edge] + V[s.edge], np.broadcast_to(g.left, (s.nl, len(s.edge)))
        e = np.array(e + [np.minimum(D[r][s.edge], rim) + run[r] + self.owed(k, g) for r in left])
        asked = set()
        while True:
            m, i = divmod(int(e.argmin()), e.shape[1])
            if e[m, i] >= NONE or best is not None and e[m, i] >= best[0] - 1e-12:
                return best
            r, c, at = s.row[on[m]] if m < n else left[m - n], int(s.edge[i]), (float(g.low[on[m]][1][0][i]), i, on[m]) if m < n else None
            if (at and (m, i)) in asked:
                pts, v = s.trace(a.start, D, T, V, r, c, E) if m < n or D[r, c] <= rim[i] else (s.trace(a.start, D, T, V, 0, c, E)[0] + [(r, c)], c)
                return float(e[m, i]), self.bare(s, pts, a.start), v, None, pts, at
            asked.add(at and (m, i))
            if m < n:
                e[m, i] += self.past(k, at)
            else:
                e[n:] += self.past(k, None)             # (its via at the pad alone: the same whichever way it leaves)

    def struck(self, k, cu):
        """the parties whose copper stands in the shadow of pad k's: a track, a via of another net's; a via of its own net's nearer than two holes
        may stand. Whose copper is on no point either -- another pad's -- by its line"""
        a, f, own = self.others[k], set(), set()
        for s, (_t, v, net, (st, sv), hole) in cu:
            for x in st[s.Nt[st] > 0].tolist():
                f |= s.on[x]
            for x in sv[s.Nv[sv] > 0].tolist():
                f |= s.at_via[x].keys()
            for x in hole[s.Nv[hole] > 0].tolist():
                own |= s.at_via[x].keys()
            if v is not None:
                own |= s.foes((), v, net, (k,), True)
        out = ({o for o in f if (self.other_leg(o, a.net, cu) if self.legs(o) == 2 else self.net(o) != a.net)} | own) - {k}
        if isinstance(a, Hang) and a.lane in out and not (self.legs(a.lane) == 2 and self.other_leg(a.lane, a.net, cu)):
            out.discard(a.lane)             # (its via stands on its own lane's track)
        return out

    def past(self, k, way):
        """what it costs to put off those who stand where party k's copper past the edge by `way` (Goal.goes; None: its via at the pad alone) stands.
        WHO THEY ARE IS KEPT, of the PAST_KEPT parties asked last, and asked again of those alone who have been laid or taken off since (Parties.moved). Two or three that fight for one place look at
        every way they have each time, and the dearer the fight the more of them before the cheapest is known: of one start's 1700 s that was 1500, for ten placings a second"""
        goal, now = self.others[k].goal, len(self.moved)
        had = self._past.pop(k, None)
        if had is None or had[0] is not goal:
            had = goal, {}
        self._past[k] = had
        if len(self._past) > PAST_KEPT:
            del self._past[next(iter(self._past))]
        its = had[1].get(way)
        if its is None:
            w = (0.0, (), None if way is not None and len(way) < 3 else -1, None, (), way)
            pieces = self.loose(k, w)
            its = had[1][way] = [now, w, self.beyond(k, w), pieces, self.alone_at(k, w), self.drawn(k, w), self.crosses(k, w), self.meets(pieces, k)]
        elif its[0] != now:
            if self._since[0] != now:
                self._since = now, {}
            who = self._since[1].get(its[0])
            if who is None:
                who = self._since[1][its[0]] = set(self.moved[its[0]:]) - {k}
            _till, w, _casts, pieces, alone, drawn, f, met = its
            if 3 * len(who) > len(self.off_grid):
                its[6:] = self.crosses(k, w), self.meets(pieces, k)
            else:
                f -= who
                met -= who
                f |= {o for o in who if self.crossed_by(k, o, alone, drawn)}
                met |= {o for o in who if self.meets(pieces, k, (o,))}
            its[0] = now
        over = self.on_line(its[2], k) | its[7]
        return sum(self.p[o] if self.pen else self.pres for o in over) + (sum(self.p[o] for o in its[6]) if self.pen else self.pres * len(its[6]))

    def crossed_by(self, k, o, alone, drawn):
        """whether party o is one of those that the way of party k, no pad, with its vias `alone` and its lines `drawn` crosses (crosses)"""
        net = self.net(k)
        if not isinstance(self.others.get(o), Pad):
            return False
        its = [(L, at[o][1]) for L, at in self.lines.items() if o in at and at[o][0] != net]
        return any(seg_near(at, at, *v, r) for at, r in alone for _L, ls in its for v in ls) or any(seg_near(*u, *v, self.bar) for L, mine in drawn for L2, ls in its if L2 == L for u in mine for v in ls)

    def net(self, k):
        return (self.lanes[k] if k in self.lanes else self.others[k]).net

    def drawn(self, k, w):
        """[(layer, [(a, b)])] the lines of way w that stand on no lattice: a pad's track; the way from an edge to a pad close by, a lane's between
        two parts (one_search.Search.loose)"""
        a = self.others.get(k)
        if isinstance(a, Pad) and a.at is not None:
            pts = [] if isinstance(a, Hang) and w[6] == a.later else a.track(w[6])
            return [(a.layer, list(zip(pts, pts[1:])))] if pts else []
        got = [(L, [(tuple(p), tuple(q)) for p, q in zip(pts, pts[1:])]) for L, pts, *_its in self.loose(k, w)]
        return [(L, ls) for L, ls in got if ls]

    def crosses(self, k, w):
        """the parties of other nets with such a line too near one of way w's, one of the two a pad's (the rest: Search.meets) -- or with a via on no lattice too near
        it, on whatever layer the line runs: a via at a pad close by is come to on another layer, and stood on the track of a pad that crossed there"""
        pad, out, net = isinstance(self.others.get(k), Pad), set(), self.net(k)
        for at, r in self.alone_at(k, w):
            out |= {o for its in self.lines.values() for o, (n, ls) in its.items() if o != k and n != net and isinstance(self.others.get(o), Pad)
                    and any(seg_near(at, at, *v, r) for v in ls)}
        for L, mine in self.drawn(k, w):
            if pad:
                out |= {o for o, vs in self.off_vias.items() if o != k and self.net(o) != net and any(seg_near(at, at, *u, r) for at, r in vs for u in mine)}
            out |= {o for o, n, ls in self.lines_near(L, mine) if o != k and n != net and (pad or isinstance(self.others.get(o), Pad))
                    and any(seg_near(*u, *v, self.bar) for u in mine for v in ls)} | (self.ways_over(k, L, mine) if pad else set())
        return out

    def remembered(self, k):
        """Crossed of pad k, which hangs on its lane, as things stand: whoever has moved since it was asked last is asked anew of all its ways at once, where that is less than to ask each way of
        everybody (some three ways' worth each)"""
        had = self._crossed.get(k)
        moved = dict.fromkeys(self.moved[had.till:]) if had is not None else ()
        if had is None or 3 * len(moved) > had.asked:
            had = self._crossed[k] = Crossed(0)
        else:
            for o in moved:
                had.again(o, lambda A, B, o=o: self.crosses_it(k, o, A, B))
        had.till, had.asked = len(self.moved), 0
        return had

    def crosses_it(self, k, o, A, B):
        """[n]: whether party o as it stands is one of those that a track A[n]-B[n] of pad k, which hangs on its lane, crosses (crosses)"""
        a, net, hit = self.others[k], self.net(k), np.zeros(len(A), bool)
        L = a.layer
        n, lines = self.lines[L].get(o, (net, ()))
        if o != k and n != net:
            for u, v in lines:
                hit |= near_line(A, B, u, v, self.bar)
        if o != k and self.net(o) != net:
            for at, r in self.off_vias.get(o, ()):
                hit |= near_line(A, B, at, at, r)
        if o in self.lanes and self.way.get(o) is not None:
            mine, others = o == a.lane, net not in self.nets(o)
            ways = [self.line(o)[False][L][0]] if others and self.bus_of(o) is not None and L in self.line(o)[False] else []
            if self.lanes[o].legs == 2 and (mine or others):
                ways += [np.concatenate([pts[:-1], pts[1:]], 1) for pts in self.leg_ways(o, 1 - a.leg, L)] if mine and self.bus_of(o) is not None else []
                for leg, on, p, q in self.comes_out(o, self.way[o]):
                    if on == L and not (mine and leg == a.leg):
                        hit |= near_line(A, B, p, q, self.bar)
            for seg in ways:
                hit[crossings(A, B, seg)[0]] = True
        return hit

    def lines_near(self, L, mine):
        """[(party, its net, [those of its lines])]: the lines that stand on no lattice on layer L (drawn) whose boxes come nearer that of one of the lines `mine` than `bar`, the parties in the order
        they stand in -- of all others seg_near would say no. A board with four hundred pads round its two parts has nine thousand such lines on a layer, and each pad asked every one of them
        for every track it may have: that was more than half of the search"""
        its = self.lines[L]
        who, lines = list(its), [v[1] for v in its.values()]
        had = self._boxes.get(L)
        if had is None or had[0] != who or had[1] != lines:
            of, was, rows = {}, had[2] if had is not None else {}, []
            for k, ls in zip(who, lines):
                b = was.get(k)
                if b is None or b[0] is not ls:
                    v = np.array(ls, float).reshape(-1, 2, 2)
                    b = ls, np.concatenate([v.min(1), v.max(1)], 1).T
                of[k] = b
                rows.append(b[1])
            n = [r.shape[1] for r in rows]
            had = self._boxes[L] = who, lines, of, np.concatenate(rows, 1) if rows else np.zeros((4, 0)), np.repeat(np.arange(len(who)), n), np.concatenate([[0], np.cumsum(n, dtype=int)])
        x0, y0, x1, y1 = had[3]
        got, bar = [], self.bar + 1e-6
        for a, b in mine:
            at = np.flatnonzero((x1 > min(a[0], b[0]) - bar) & (x0 < max(a[0], b[0]) + bar))
            got.append(at[(y1[at] > min(a[1], b[1]) - bar) & (y0[at] < max(a[1], b[1]) + bar)])
        out = {}
        for r in np.unique(np.concatenate(got)).tolist() if got else ():
            i = int(had[4][r])
            out.setdefault(i, []).append(lines[i][r - int(had[5][i])])
        return [(who[i], its[who[i]][0], ls) for i, ls in out.items()]

    def vias(self, s, v, net):
        """the parties of `net` with a via on place v of side s (a lane's by the net its copper is marked with: a pair has two)"""
        return [o for o, n in s.at_via.get(v, {}).items() if (n if o in self.lanes else self.net(o)) == net]

    def to_put_off(self, f):
        """what it costs to put off the parties `f`, each once"""
        return sum(self.p[q] for q in f) if self.pen else self.pres * len(f)

    def pad(self, k, alone=False):
        """the cheapest way of pad k as things stand: its track and a via -- none more where one of its net stands there, or a ball that waits could
        have its own there --, and what it costs to put off each party in its way ONCE. None, too, where it does best to WAIT (`after` [k]): for a
        pad of its net close by that is not laid either, whose own way and the tie to it cost less than any way of k's. (Asked first it could but
        put off, for a via of its own, a third with whom the other has no quarrel, and be put off by it again without end. No two wait for each
        other: the one waited for is the cheaper.) `alone`: what it costs by itself, for one that asks whether to wait"""
        a, best, wait = self.others[k], None, []
        if not alone:
            self.after.pop(k, None)
        for i, (x, s, v, o, _to, balls, *_turn) in enumerate(a.ways[:a.straight]):
            if best is not None and x >= best[0]:
                break           # (the track alone of every way after this costs as much)
            c = x + a.H[i]
            if best is not None and c >= best[0]:
                continue
            if v is not None:
                if not self.vias(s, v, a.net) and not any(self.way.get(b) is None or not self.pen or self.lone(b) for b in balls):
                    c += self.VIA
            elif o is not None:
                far = self.far(o, k)
                if far is None:
                    if self.pen and not alone and self.way.get(o) is None:
                        wait.append((c, o))
                    continue
                c += far
            if best is not None and c >= best[0]:
                continue
            f = self.struck(k, a.copper(i))
            if best is not None and c + self.to_put_off(f) >= best[0]:
                continue
            c += self.to_put_off(f | self.crosses(k, (c, (), v, o, None, None, i)))
            if best is None or c < best[0] - 1e-12:
                best = (c, (), v, o, None, None, i)
        self.asked += 1
        best = self.walk(k, best)
        for c, o in wait:
            w = self.pad(o, alone=True) if best is None or c < best[0] else None
            if w is not None and (best is None or c + w[0] < best[0] - 1e-9):
                self.after[k], best = o, (c + w[0],)
        return None if not alone and k in self.after else best

    def walk(self, k, best, tries=16):
        """the cheapest way of pad k that walks (Pad.on), where it costs less than `best`, its way as `pad` has them: (price, (), its via's place, None, None, None,
        which first piece, (side, [(row, c)..] from that piece's end to the via)). What the first piece puts off is asked where the choice falls on it"""
        a = self.others[k]
        for s, (near, left, far, *_turns) in a.on.items():
            T, V, E = self.maps(s, a.num, a.net, True, row=s.row[a.layer])
            end = V + left + self.VIA
            end[[c for c, its in s.at_via.items() if a.net in its.values()]] -= self.VIA
            if best is not None and float((far + end).min()) >= best[0] - 1e-9:
                continue
            r, asked = s.row[a.layer], {}
            T = T.reshape(-1, s.ni, s.nj)
            on = near + T[r].reshape(-1) + (s.Pt[r * s.n:(r + 1) * s.n] if self.pen else 0.0)
            for _ in range(tries):
                D = s._relax(np.minimum(on, SHUT).reshape(1, s.ni, s.nj), T, slice(r, r + 1), E).reshape(-1)
                x = D + end
                c = int(x.argmin())
                if x[c] >= NONE or best is not None and x[c] >= best[0] - 1e-5:
                    break
                pts = s.back({int(q): float(on[q]) for q in np.flatnonzero(on < NONE)}, D, r, T, E, c)
                q = pts[0][1]
                if q in asked:
                    best = (float(x[c]), (), c, None, None, None, asked[q], (s, pts))
                    break
                more, asked[q] = min((float(a.H[i]) + self.to_put_off(self.struck(k, a.copper(i, False)) | self.crosses(k, (0.0, (), c, None, None, None, i, (s, pts)))), i)
                                     for i in a.shapes(a.piece_at[s, q]))
                on[q] += more
        return best

    def from_pad(self, a, s, T, V, E):
        """[row, c]: what it costs to come from pad `a` (Hang) to a point of side s as things stand (maps): its track, on its own layer or by a via of its own on
        any other -- or a point of the rim (Out) --, and on along the lattice"""
        near, out = a.reach[s], np.full((s.nl, s.n), SHUT)
        if a.at is None:
            out = near
        else:
            if a.layer in s.row and s.row[a.layer] < s.nl:
                out[s.row[a.layer]] = near
                if s.row[a.layer]:
                    V = np.where(s.Cv > 0, s.by_row[s.row[a.layer]][1] + s.Hv, 0.0) if self.pen else V
            out = np.minimum(out, np.where(s.place(a.net), near + V + self.VIA, SHUT))
            if a.later is not None:
                out = np.minimum(out, a.round[s])
        out = np.minimum(out + T.reshape(s.nl, s.n) + (s.Pt[:s.nl * s.n].reshape(s.nl, s.n) if self.pen else 0.0), SHUT)
        return s._relax(out.reshape(s.nl, s.ni, s.nj), T.reshape(s.nl, s.ni, s.nj), slice(None), E, s.undone()).reshape(s.nl, s.n)

    def hung(self, k):
        """the cheapest way pad k hangs on its lane as that stands: (price, (), its own via's place or None, the lane, None, None, which straight track, (side, [(row, c)..] from that
        track's end on to the lane) or None, (side, row, c) where it touches the lane). None: the lane is not laid (`after`), or nothing leads to it.
        Left to the later steps (Hang.later), from the lane's copper nearest to it, where no track leads to it -- and where that is cheapest, once the queue is STUCK
        (turns). Offered from the start it was taken by whoever's track was fought over first, in fights that settle by themselves, and nobody comes back from it"""
        a, best, cands = self.others[k], None, []
        self.after.pop(k, None)
        if self.way.get(a.lane) is None:
            self.after[k] = a.lane
            return None
        cu, p = self.cu[a.lane]
        mate = self.other_leg_copper(a.lane, a.leg)
        for c, sign in ((cu, -1), (mate, 1)):               # (its own lane is no obstacle to it, a pair's other leg is)
            for s, c_ in c:
                s.lay_on(a.lane, c_, sign, p)
        maps = {}
        for s, near in a.reach.items():
            on = np.full((s.nl, s.n), SHUT)
            own = s.place(a.net) & (near < NONE) if a.at is not None else np.zeros(s.n, bool)
            for s2, (tr, v, net, *_h) in cu:
                if s2 is s and net == a.net:
                    for r, c in tr:
                        if r < s.nl:
                            on[r, c] = 0.0
                    if v is not None:
                        on[:, v] = 0.0
                        own[s._off([v], s.vv)] = False          # (two holes too near)
            if not (on == 0.0).any():
                continue
            T, _V, E = self.maps(s, (self.lanes[a.lane].leg if a.leg else self.lanes[a.lane]).num, a.net, True)
            for s2, c_ in mate:
                if s2 is s:
                    T.reshape(-1)[c_[3][0][c_[3][0] < T.size]] += SHUT          # (nobody puts off the lane it hangs on)
            D = s._relax(on.reshape(s.nl, s.ni, s.nj).copy(), T.reshape(s.nl, s.ni, s.nj), slice(None), E).reshape(s.nl, -1)
            # (what a step to a point costs is a view of the side's own table where nothing of this net stands: the lane is laid back on that before the way is traced)
            maps[s] = on, T, D, None if E is None else tuple(np.array(e) for e in E)
            if a.at is None:
                x = D + near
                c = int(x.argmin())
                cands.append((float(x.flat[c]), s.name, c, False, s))
                continue
            r = s.row.get(a.layer, s.nl)
            low = D.min(0)
            for x, mine in ([(near + D[r], False)] if r < s.nl else []) + [(np.where(own, near + self.VIA + low, SHUT), True)]:
                cands += [(float(x[c]), s.name, int(c), mine, s) for c in np.flatnonzero(x < NONE)]
        for c, sign in ((mate, -1), (cu, 1)):
            for s, c_ in c:
                s.lay_on(a.lane, c_, sign, p)
        self.asked += 1
        if a.at is None:
            x, _n, c, _mine, s = min(cands, key=lambda t: t[:3], default=(SHUT, '', 0, False, None))
            if x >= NONE:
                return None
            (on, T, D, E), (r, c) = maps[s], divmod(c, s.n)
            pts = s.back({int(q): 0.0 for q in np.flatnonzero(on[r] == 0.0)}, D[r], r, T, E, c)[::-1]
            return x, (), None, a.lane, None, None, int(a.index[s][r, c]), (s, pts) if len(pts) > 1 else None, (s, *pts[-1])
        late, met = (SHUT,), self.remembered(k)
        if a.later is not None:
            on = [(float(a.round[s][c]), s.name, r, c, s) for s, (tr, v, net, *_h) in cu if net == a.net and s in a.round
                  for r, c in [q for q in tr if q[0] < s.nl] + ([(0, v)] if v is not None else [])]
            late = min(on, key=lambda t: t[:4], default=late)
        for x, _n, c, mine, s in sorted(cands, key=lambda t: t[:4]):
            if self.stuck and x >= late[0] or best is not None and x >= best[0]:
                break
            tip = mine and a.cast and self.on_tip(k, s.xy(c), a.cast[0][1])
            for i in a.shapes(int(a.index[s][c])) if not tip else ():
                y = x + float(a.H[i])
                if best is not None and y >= best[0]:
                    continue
                f = met.get(i)
                if f is None:
                    f = met.put(i, a.track(i), self.crosses(k, (y, (), None, a.lane, None, None, i)))
                if a.lane in f or best is not None and y + self.to_put_off(f) >= best[0]:
                    continue                    # (a pair's other leg, or where that comes out; dearer than the best already)
                f = f | self.struck(k, a.copper(i, mine))       # (after whom its line crosses: the points its copper stands on have to be found for each way anew)
                if a.lane in f:
                    continue
                y += self.to_put_off(f)
                if best is None or y < best[0] - 1e-12:
                    best = y, s, c, mine, i
        if late[0] < (NONE if best is None else best[0] if self.stuck else 0.0):
            x, _n, r, c, s = late
            return x, (), None, a.lane, None, None, a.later, None, (s, r, c)
        if best is None:
            return None
        x, s, c, mine, i = best
        on, T, D, E = maps[s]
        r = int(D[:, c].argmin()) if mine else s.row[a.layer]
        pts = s.back({int(q): 0.0 for q in np.flatnonzero(on[r] == 0.0)}, D[r], r, T, E, c)[::-1]
        return x, (), c if mine else None, a.lane, None, None, i, (s, pts) if len(pts) > 1 else None, (s, *pts[-1])

    def lone(self, b):
        """whether ball b has a via that serves it alone: with one of its net on another of its places it comes over, and that via is saved"""
        w = self.way.get(b)
        return w is not None and w[2] is not None and len(self.vias(self.others[b].side, w[2], self.others[b].net)) == 1 \
            and all(isinstance(self.others[o], On) for o in self.hang(b))

    def called(self, k, w):
        """the balls that pad k's via, just laid, stands on a place of: asked again, they have it for nothing"""
        a = self.others.get(k)
        if not isinstance(a, Pad) or w[2] is None or len(self.vias(a.ways[w[6]][1], w[2], a.net)) > 1:
            return []
        return [b for b in a.ways[w[6]][5] if self.lone(b)]

    def far(self, o, but=None):
        """how far pad o's via is along the ties it hangs by, in vias' worth; None: it has none, or by way of `but`"""
        x, had = 0.0, {but}
        while True:
            w = self.way.get(o)
            if w is None or o in had:
                return None
            had.add(o)
            x += self.others[o].ways[w[6]][0] + (self.walked(w[7][0], w[7][1], ()) if len(w) > 7 and w[7] is not None else 0.0)
            if w[3] is None:
                return x
            o = w[3]

    def rank(self, k):
        """when party k is laid in the turns: 0 a lane, a ball, a pin; 1 a pad of another part; 2 a way on"""
        a = self.others.get(k)
        return 2 if isinstance(a, On) else 1 if isinstance(a, Pad) else 0

    def piece(self, k):
        """(side, place) of the via party k's copper comes to, its own or the one it hangs on; OUT: that is the end of it -- it stands on its net's
        pour --, or it needs none: it runs out on its own layer, or to a barrel; None: it waits, or whom it hangs on does"""
        had = set()
        while True:
            a, w = self.others[k], self.way.get(k)
            if w is None or k in had:
                return None
            had.add(k)
            if isinstance(a, On):
                k = a.of
            elif isinstance(a, Hang):
                return OUT
            elif w[3] is not None:
                k = w[3]
            elif w[2] is None:
                return OUT
            elif getattr(a, 'tie', None) is not None:
                return a.side, a.start[0][0]
            else:
                s = a.ways[w[6]][1] if isinstance(a, Pad) else a.side
                left = s.pour.get(a.net)
                return OUT if left is not None and left[w[2]] == 0.0 else (s, w[2])

    def hangs(self, net, at, but=None):
        """{piece of `net` that hangs together with piece `at` by the ways on that stand: those between the two}"""
        by = collections.defaultdict(list)
        for j in self.ons.get(net, ()):
            w = self.way.get(j)
            if w is not None and w[4] is not None and j != but:
                u, v = self.piece(self.others[j].of), OUT if w[8] is None else self.piece(w[8])
                by[u].append((v, j))
                by[v].append((u, j))
        got, todo = {at: ()}, [at]
        while todo:
            u = todo.pop(0)
            for v, j in by[u] if u != OUT else ():
                if v is not None and v not in got:
                    got[v] = (*got[u], j)
                    todo.append(v)
        return got

    def goes_on(self, a, got):
        """whether the pieces `got` have what way on `a` is for: a way out, or the whole net"""
        return OUT in got or a.whole and all(self.piece(o) in got for o in self.parties[a.net])

    def onward(self, k):
        """the way on `k` as things stand: (price, tracks, None, None, its points or None: its piece has one, None, whom it hangs on, from, to whose
        copper, the point there)"""
        a = self.others[k]
        at = self.piece(a.of)
        if at is None:
            return None
        if self.tie_of(k) is not None:
            # (a pad that hangs on another has its way by that, and one on whose via another pad stands whose way leads on from there, by that one)
            by = () if self.way[a.of][3] is not None else self.hangs(a.net, at, k).get(OUT)
            return self.tied(k, at) if by is None else (0.0, (), None, None, None, None, (a.of, *by), at, None, None, ())
        got = self.hangs(a.net, at, k)
        if self.goes_on(a, got):
            # (it hangs on the ways on that lead out, all of them -- or, where they are the whole net, on every one that holds them together)
            by = got[OUT] if OUT in got else \
                [j for j in self.ons[a.net] if j != k and self.way.get(j) is not None and self.way[j][4] is not None and self.piece(j) in got]
            return 0.0, (), None, None, None, None, (a.of, *by), at, None, None
        s, v = at
        T, V, E = self.maps(s, 0, a.net, True)
        V = np.full(s.n, SHUT)
        V[v] = 0.0
        start = [(v, 0.0, [], [])]
        D = s.reach(start, T, V, E=E)
        self.asked += 1
        # (that via stands on every layer: where it stands on the rim itself, from which no step leads in and at which none changes its layer, the net goes on
        # out from it on any of them)
        rim = bool((s.edge == v).any())
        if rim:
            D[:, v] = np.minimum(D[:, v], 0.0)
        e = D[:, s.edge] + a.run[s] + self.from_mate(a.of)
        r, i = divmod(int(e.argmin()), e.shape[1])
        best = (float(e[r, i]), r, int(s.edge[i]), None)
        for o in self.parties[a.net] + self.ons[a.net]:
            if o == k or self.way.get(o) is None or self.piece(o) in got:
                continue
            pts = [(r, c) for s2, cu in self.cu[o][0] if s2 is s for r, c in cu[0] if r < s.nl] \
                + [(r, cu[1]) for s2, cu in self.cu[o][0] if s2 is s and cu[1] is not None for r in range(s.nl)]
            if pts:
                x, r, c = min((float(D[r, c]), r, c) for r, c in pts)
                if x < best[0] - 1e-12:
                    best = (x, r, c, o)
        if best[0] >= NONE:
            return None
        x, r, c, o = best
        pts = [(r, c)] if rim and c == v else s.trace(start, D, T, V, r, c, E)[0]
        return x, pts[1:], None, None, pts, None, (a.of,) + ((o,) if o is not None else ()), at, o, (r, c)

    def on_whom(self, k, w):
        """the parties whose copper way w of party k ends on or starts from: it is put off with them"""
        if k in self.lanes or w is None:
            return ()
        return w[6] if isinstance(self.others[k], On) else () if w[3] is None else (w[3],)

    def trunk(self, o):
        """the points on the pads' layer of party o's copper another of its net may end on: none where it runs out of the side, or has
        none. (To end on it costs less than to pass over it to a via, so no two ways of a net cross)"""
        w = self.way.get(o) if o in self.others else None
        if w is not None and isinstance(self.others[o], Pad):
            return () if w[2] is None else [w[2]]
        if w is None or w[4] is None or (w[2] is None and w[3] is None):
            return ()
        return [c for r, c in w[1] if r == 0] + ([w[2]] if w[2] is not None else [])

    def rests(self, o):
        """{point of party o's copper on its pads' layer: how far it is, in vias' worth of track, along it and on to the via its net's
        copper there ends at}; none where it ends at none (whom it hung on has moved, while all still share)"""
        w = self.way.get(o)
        if w is not None and isinstance(self.others[o], Pad):
            return {} if w[2] is None else {w[2]: 0.0}
        s, tail = self.others[o].side, 0.0
        if w is None or w[4] is None:
            return {}
        pts = [q for _r, q in w[4]]
        if w[3] is not None:
            tail = self.rests(w[3]).get(pts[-1])
            if tail is None:
                return {}
        out, x = {pts[-1]: tail}, tail
        for a, b in zip(w[4][-2::-1], w[4][:0:-1]):
            x += s.R_step * float(np.hypot(a[1] // s.nj - b[1] // s.nj, a[1] % s.nj - b[1] % s.nj))
            out[a[1]] = x
        return out

    def side_of(self, o):
        a = self.others[o]
        return a.ways[self.way[o][6]][1] if isinstance(a, Pad) and self.way.get(o) is not None else getattr(a, 'side', None)

    def rest(self, o, c):
        """rests, of one point: SHUT where it is none of o's"""
        return self.rests(o).get(c, SHUT)

    def hang(self, o):
        """the parties whose copper hangs on o's, on theirs in turn, the nearest first: put off with it"""
        out, todo = [], [o]
        while todo:
            for h in sorted(self.leans.get(todo.pop(0), ()), key=str):
                if h not in out:
                    out.append(h)
                    todo.append(h)
        return out

    def adrift(self, k):
        """whether party k ends on another's copper that stands there no more"""
        w = self.way.get(k)
        if k not in self.others or w is None:
            return False
        if isinstance(self.others[k], Hang):
            (s, r, c), lane = w[8], self.others[k].lane
            return self.way.get(lane) is None or not any(s2 is s and ((r, c) in cu[0] or cu[1] == c) for s2, cu in self.cu[lane][0])
        if isinstance(self.others[k], Pad):
            return w[3] is not None and self.far(k) is None
        if isinstance(self.others[k], On):
            a = self.others[k]
            if any(self.way.get(o) is None for o in w[6]) or self.piece(a.of) != w[7]:
                return True
            if self.tie_of(k) is not None:
                return w[8] is not None and not self.meets_at(w[7][0], w[8], w[9])
            if w[8] is not None and not any(s2 is w[7][0] and (w[9] in cu[0] or cu[1] == w[9][1]) for s2, cu in self.cu[w[8]][0]):
                return True
            return not self.goes_on(a, self.hangs(a.net, w[7]))
        if self.others[k].tie is not None:
            return w[3] is not None and not self.meets_at(self.others[k].side, w[3], w[4][-1])
        return w[3] is not None and w[4] is not None and (w[4][-1][1] not in self.trunk(w[3]) or self.side_of(w[3]) is not self.others[k].side)

    def meets_at(self, s, o, p):
        """whether point `p` (row, place) of side s is on party o's copper: its track, its via, its bare pad"""
        b = self.others[o]
        return self.way.get(o) is not None and (not isinstance(b, On) and getattr(b, 'tie', None) is not None and b.side is s and p == (0, b.start[0][0])
                                                or any(s2 is s and (p in cu[0] or cu[1] == p[1]) for s2, cu in self.cu[o][0]))

    def apart(self):
        """A VIA OF ITS OWN FOR EACH PARTY THAT HANGS ON ANOTHER'S COPPER, where one stands in nobody's way: a supply pin shares while the
        lanes want the room, and has its own drop to its pour where they left it. Who hangs last on a chain first"""
        n = 0
        for k in sorted((k_ for k_, w in self.way.items() if k_ in self.others and w is not None and w[3] is not None and w[4] is not None),
                        key=lambda k_: (-self.chain(k_), str(k_))):
            w0, cu0 = self.way[k], self.cu[k][0]
            if self.others[k].side.joins and self.others[k].tie is None and not self.leans.get(k):
                self.off(k)
                w = self.other(k, hangs=False)
                cu = None if w is None or w[2] is None else self.copper(k, w)
                if cu is None or self.foes(k, w, cu) or self.others[k].side.at_via.get(w[2]):
                    self.set_(k, w0, cu0)
                else:
                    self.set_(k, w, cu)
                    n += 1
        self.log(f'  ONE SEARCH apart: {n} that hung on another\'s copper have a via of their own', flush=True)

    def chain(self, k):
        """how many ways stand between party k and the via it hangs on"""
        n = 0
        while self.way[k][3] is not None:
            k, n = self.way[k][3], n + 1
        return n
