"""one_buses.py -- SEVERAL BUSES OFF ONE SOURCE IN ONE QUEUE of the one search (one_search.Search).

They share the source's lattice, all copper, and the passages between things that stand. Each has its own frame: its lanes' order at either end, the
way round its parts, the places for a change of layer, all as its own lanes' route will read them -- so an order says something of two lanes of one
bus and nothing of two of different ones. TWO LANES OF TWO BUSES CROSS WHERE THEIR WAYS MEET ON ONE LAYER, as drawn between their parts: the
cheaper of their dives, and where neither can leave its layer, or one's gap is short, one puts the other off (Gap.weight, as for two of a bus).
Asked of the way a lane's choice falls on, never of every two edge points: two buses meet in few places, at a corner of the source they share.
A DIVE NEEDS ITS TWO CHANGES OF LAYER, one before the place where the ways meet and one after: the solve between the buses grants none nearer that place than
whole_joint.STRETCH, so a lane they meet nearer to one end of does not dive there (meet). Priced as any, a lane across the very teeth of two others was let through at
one dive, no plan of the lanes could lay the two apart, and both were open at the end. It is asked of a field that has settled (Search.no_room), and the best start is searched once more, told of it.

So does A PARTY GONE TO A PAD CLOSE BY (one_search.Goal), by its straight way there. A place in the bus's order says where a lane comes in on the walk
round its parts; a pad that stands off that walk has none: read as the place on the walk beside it, a pad six millimetres off a part's side was crossed by
every lane that comes in farther along that side, though all of them pass between the two. ITS WAY IS TAKEN FROM INSIDE ITS PART: a lane that goes round the part
runs along the very edge the straight one starts at, and touched it there only (from_inside).

WHERE A BUS BEGINS AT A PART ANOTHER ENDS AT (`inside`) every lane's is too, and the question is whether two lines CHANGE SIDES (lane_ways.gone_over): there the lanes of the one
run along the very edge those of the other go in at. From edge to edge the two only touch, and which of them go over each other was seen or not by which way round they run: of
forty-five lanes from chip to chip ten went over one of the source's unseen. The lanes of buses that all begin at one part are read from edge to edge: no field taken on the
recorded boards held a crossing unseen, and the other question only leads the search to other fields, no better.

By the same line: A PAD'S TRACK THAT LIES ACROSS A LANE'S WAY between the parts -- a capacitor's to its via, of one bus or several -- is on no lattice
there, and no order knows of it: the one of the two that comes puts the other off (tracks_over, ways_over). So does A VIA THERE, on whatever layer the lane passes:
one at the pad close by that a ball goes to by a via, or a pad's own beyond the lattices (posts, ways_past). A lane's way was measured past what stood on the
board before; two such vias in a gap left a pair a quarter of a millimetre where it needs four tenths, and its route found no way between them."""
import collections

import numpy as np

from lane_ways import across, as_they_stand, come_near, crossings, gone_over, lies_across, over, runs_beside, sides
from one_parties import Hang, Pad, seg_near
from whole_joint import STRETCH


def to_line(at, pts):
    """[point of `at`]: how far off the line through `pts` it stands"""
    a, d = pts[:-1], pts[1:] - pts[:-1]
    t = np.clip(((at[:, None] - a) * d).sum(2) / np.maximum((d * d).sum(1), 1e-18), 0.0, 1.0)
    return np.sqrt(((at[:, None] - a - t[..., None] * d) ** 2).sum(2)).min(1)


def pieces(pts, steps=(False, False)):
    """([n, 4] the pieces of the line through `pts`, [n] how far along it each begins, [n] how long it is in all); `steps`: whether its first and its last are the step inside a part
    (Buses.from_inside), where it changes no layer on its way: it is measured from the one edge to the other"""
    pts = np.asarray(pts, float)
    d = np.hypot(*np.diff(pts, axis=0).T)
    in_, out_ = (d[e] if on else 0.0 for e, on in zip((0, -1), steps))
    return np.concatenate([pts[:-1], pts[1:]], 1), np.cumsum(d) - d - in_, np.full(len(d), d.sum() - in_ - out_)


def meet(line, others, inside=False):
    """([t] which of the pieces of `others` the way `line` crosses (over, `inside` its), both as pieces' has them -- those of several ways in one list --; [t] whether it does nearer than STRETCH to
    an end of its own; [t] and to one of theirs): there no lane changes layer before the place, or after it"""
    (p, at, long), (q, at_, long_) = line, others
    i, m = np.nonzero(over(p[:, :2], p[:, 2:], q, inside))
    a, u, c, v = p[i, :2], p[i, 2:] - p[i, :2], q[m, :2], q[m, 2:] - q[m, :2]
    x = lambda g, h: g[:, 0] * h[:, 1] - g[:, 1] * h[:, 0]          # noqa: E731
    # (two that run one on the other meet where their pieces begin)
    den = x(u, v)
    den = np.where(np.abs(den) < 1e-12, np.inf, den)

    def near(on, d, w, whole):
        s = on + np.clip(w / den, 0.0, 1.0) * np.hypot(*d.T)
        return np.minimum(s, whole - s) < STRETCH - 1e-6
    return m, near(at[i], u, x(c - a, v), long[i]), near(at_[m], v, x(c - a, u), long_[m])


class Buses:
    """`several`: not all that goes between the parts stands in one order: the lanes' gaps are of more than one bus (Gap.bus), or some party goes to a pad close by"""

    several = False
    inside = False              # (are the lines taken from inside their parts, and asked whether they change sides? where a bus begins at a part another ends at: one_sides.as_one)
    dives_told = False          # (has a lane no dive where another bus's meets it too near an end of its own? lattice_group.batches)

    def bus_of(self, k):
        """the bus of lane k; of party k on its way to a pad close by one of its own; None: it does not go between the parts"""
        if k in self.lanes:
            return self.gap_of[k].bus
        return None if getattr(self.others[k], 'goal', None) is None else ('to a pad', k)

    def other_bus(self, j, k):
        """whether j and k go between the parts in two buses' orders -- and, of lines from `inside` their parts, no party of one's own net: two balls of a net go to the same pad close
        by, and their lines share its last piece"""
        return self.several and self.bus_of(j) != self.bus_of(k) and (not self.inside or j in self.lanes and k in self.lanes or set(self.nets(j)).isdisjoint(self.nets(k)))

    def between(self, k, w):
        """[(layer, [n, 2] its turns)] of agent k's way w between the parts"""
        if k in self.others:
            goal = getattr(self.others[k], 'goal', None)
            return [(L, np.asarray(pts, float)) for L, pts in goal.goes(w[5])[0][:1]] if goal is not None and w[4] is not None and w[5] is not None else []
        g, (a, b), its = self.gap_of[k], w[4], w[5]
        t, mid = its['thru'], its.get('mid')
        if (g if t is None else t[0]).passing is None:
            return []
        if t is None:
            return [(L, pts) for L in its['on'] for pts in (g.passing.way(L, a, b, mid is not None and mid[1]),) if pts is not None]
        t, inside, i, o = t
        first = t.passing.way(w[1][0], a, i, mid is not None and mid[1])
        s = t.side
        on = np.array([s.xy(c) for _r, c in inside], float).reshape(-1, 2)
        return [(w[1][0], np.concatenate([x for x in (first, on, np.asarray(t.line(o, b, w[1][1]), float) if t.line is not None else None) if x is not None and len(x)]))]

    def from_inside(self, k, w):
        """between, with whether the first and the last piece is a step inside a part: of a lane, where they are asked (`inside`), with one inside each of its two; of a party gone to a
        pad close by with its last steps out of its part in front, those on that layer"""
        its = self.between(k, w)
        if not its:
            return its
        if k in self.lanes:
            if not self.inside:
                return [(L, pts, (False, False)) for L, pts in its]
            g, (a, b), t, none = self.gap_of[k].passing, w[4], w[5]['thru'], np.zeros((0, 2))
            in_, out_ = g.inside(a, b) if t is None else (t[0].passing.inside(a, t[2])[0], none if g is None else g.inside(a, b)[1])
            return [(L, np.concatenate([in_, pts, out_]), (len(in_) > 0, len(out_) > 0)) for L, pts in its]
        s, n = self.others[k].side, len(w[4])
        while n and w[4][n - 1][0] == w[4][-1][0]:
            n -= 1
        return [(its[0][0], np.concatenate([np.array([s.xy(c) for _r, c in w[4][n:]], float), its[0][1]]), (False, False))]

    def line(self, k):
        """({layer: pieces} of agent k's way as it stands between the parts, {layer: pieces} of the same from inside them): made once as long as it stands so"""
        w = self.way[k]
        if self._line.get(k, (None,))[0] is not w:
            its = [(L, pts, pieces(pts, on), on) for L, pts, on in self.from_inside(k, w)]
            self._line[k] = w, ({L: pieces(pts[on[0]:len(pts) - on[1]]) if any(on) else q for L, pts, q, on in its}, {L: q for L, _pts, q, _on in its})
        return self._line[k][1]

    def laid(self, inside=False):
        """{layer: ([m, 4] the pieces of every way between the parts, [m] whose, by its place in the list, the list, ([m], [m]) how far along its way each begins and how long that is)}
        as things stand; `inside`: from inside the parts (from_inside)"""
        if self._laid is None:
            self._laid = {}
        if inside not in self._laid:
            by = collections.defaultdict(list)
            for k, w in self.way.items():
                if w is not None and self.bus_of(k) is not None:
                    for L, its in self.line(k)[inside].items():
                        by[L].append((k, *its))
            self._laid[inside] = {L: (np.concatenate(seg), np.repeat(np.arange(len(ks)), [len(q) for q in seg]), list(ks), (np.concatenate(at), np.concatenate(long)))
                                  for L, its in by.items() for ks, seg, at, long in (tuple(zip(*its)),)}
        return self._laid[inside]

    def tracks_over(self, k, L, pts):
        """the pads of other nets whose track lies across the line `pts` of lane k on layer L"""
        if pts is None or len(pts) < 2:
            return set()
        who, S, its = self.while_still(('tracks', L), lambda: self.pads_tracks(L))
        if not who:
            return set()
        near, nets = come_near(its, pts[:-1], pts[1:]).tolist(), self.nets(k)
        near = [i for i in near if who[i][1] not in nets]
        return {who[near[i]][0] for i in crossings(pts[:-1], pts[1:], S[near])[1].tolist()} if near else set()

    def pads_tracks(self, L):
        """([(pad, its net)], [m, 4], their boxes' sides) of the tracks on layer L that lie on no lattice (drawn), as they stand"""
        its = [(o, n, a, b) for o, (n, ls) in self.lines[L].items() if isinstance(self.others.get(o), Pad) for a, b in ls]
        S = np.array([(*a, *b) for _o, _n, a, b in its], float).reshape(-1, 4)
        return [(o, n) for o, n, _a, _b in its], S, sides(S)

    def ways_over(self, k, L, lines):
        """the lanes of other nets whose way between the parts the track `lines` [(a, b)] of pad k on layer L lies across; its own, where that is the pair's other leg"""
        if L not in self.laid():
            return self.before(k, L, lines)
        seg, who, ks, _along = self.laid()[L]
        A = np.array(lines, float)
        # (a pad beside many lanes asks this of a thousand tracks before it has its cheapest)
        near = come_near(self.while_still(('sides', L, False), lambda: sides(seg)), A[:, 0], A[:, 1])
        hangs = self.others.get(k)
        mate = self.leg_ways(hangs.lane, 1 - hangs.leg, L) if isinstance(hangs, Hang) and self.lanes[hangs.lane].legs == 2 else []
        own = {hangs.lane} if any(across(A[:, 0], A[:, 1], np.concatenate([pts[:-1], pts[1:]], 1)).any() for pts in mate) else set()
        return own | self.before(k, L, lines) | {ks[i] for i in np.unique(who[near[crossings(A[:, 0], A[:, 1], seg[near])[1]]]).tolist() if ks[i] in self.lanes and self.net(k) not in self.nets(ks[i])}

    def comes_out(self, k, w):
        """[(which leg, layer, from, to)] THE WAY A PAIR k COMES OUT of its two parts by way w, each leg straight on from its tip (Pair.out): its lanes' route brings the two
        legs together there and turns with both. Between the parts its way is drawn taut and runs along the part's own edge: a termination's track that passed
        a quarter of a millimetre before the tips lay across neither leg's, and the pair had no way out at all"""
        P = self.lanes[k]
        if P.legs != 2 or w is None or getattr(P, 'out', None) is None:
            return []
        if self._outs.get(k, (None,))[0] is not w:
            its = []
            for leg, (G, ends) in enumerate(((P, w[2]), (P.leg, w[5]['leg'][0]))):
                for e, ((s, _st, _m), (pts, _v)) in enumerate(zip(G.ends, ends)):
                    (x, y), (a, b) = s.xy(pts[-1][1]), P.out[e](pts[-1][1])
                    its.append((leg, w[1][e], (float(x), float(y)), (float(x + a), float(y + b))))
            self._outs[k] = w, its
        return self._outs[k][1]

    def before(self, k, L, lines):
        """the pairs before which the track `lines` [(a, b)] of pad k on layer L passes, where they come out (comes_out): of the pair it hangs on by one leg, the other's"""
        a, out = self.others.get(k), set()
        for j in self.lanes:
            mine = isinstance(a, Hang) and a.lane == j
            if self.lanes[j].legs == 2 and (mine or self.net(k) not in self.nets(j)) and any(
                    on == L and not (mine and leg == a.leg) and seg_near(*u, p, q, self.bar) for leg, on, p, q in self.comes_out(j, self.way.get(j)) for u in lines):
                out.add(j)
        return out

    def shut_out(self, k, w):
        """the pads of other nets whose track passes before the tips of pair k by way w (before)"""
        return {o for leg, L, p, q in self.comes_out(k, w) for o, (n, ls) in self.lines[L].items()
                if isinstance(self.others.get(o), Pad) and n not in self.nets(k) and any(seg_near(*u, p, q, self.bar) for u in ls)}

    def on_tip(self, k, at, bars):
        """whether a via at `at` of pad k, which hangs on one leg of a pair, stands where the other leg comes out"""
        a = self.others[k]
        return any(leg != a.leg and float(to_line(np.array([at], float), np.array([p, q], float))[0]) < max(bars[1], bars[2]) - 1e-6
                   for leg, _L, p, q in self.comes_out(a.lane, self.way[a.lane]))

    def alone_at(self, k, w):
        """[((x, y), how near a lane's middle may come to it)] of the vias of party k's way w that stand on no lattice"""
        a = self.others.get(k)
        if a is None or w is None:
            return []
        if isinstance(a, Pad):
            way = a.ways[w[6]] if w[6] is not None and w[6] < len(a.ways) else None
            return [(way[4], a.cast[0][1][2])] if way is not None and way[1] is None and way[3] is None and a.at is not None and a.cast else []
        return [(via, bars[2]) for _L, _pts, via, bars in self.loose(k, w) if via is not None]

    def posts(self, k, ways):
        """the parties of other nets of whose vias on no lattice one stands nearer the lines `ways` [[n, 2]] of lane k than a lane may pass"""
        its = [(o, *q) for o, vs in self.off_vias.items() if self.net(o) not in self.nets(k) for q in vs]
        ways = [w for w in ways if w is not None and len(w) > 1] if its else []
        if not ways:
            return set()
        at = np.array([q[1] for q in its], float)
        near = np.min([to_line(at, w) for w in ways], 0)
        return {q[0] for q, d in zip(its, near) if d < q[2] - 1e-6}

    def ways_past(self, k, vias):
        """the lanes of other nets one of whose ways between the parts passes nearer `vias` [((x, y), how near it may)] of party k than it may"""
        return {j for j in self.lanes if self.way.get(j) is not None and self.net(k) not in self.nets(j)
                for ls in (self.legs_lines(j),) if any((to_line(np.array([at], float), w) < r - 1e-6).any() for at, r in vias for w in ls)} if vias else set()

    def legs_lines(self, j):
        """[[n, 2]] the lines of lane j as it stands between the parts, on every layer it runs on there, of a pair both legs'"""
        w = self.way[j]
        if self._legs.get(j, (None,))[0] is not w:
            self._legs[j] = w, [pts for _L, pts in self.between(j, w)] + self.second(j, w)
        return self._legs[j][1]

    def second(self, k, w):
        """[[n, 2]] the lines of pair k's second leg by way w"""
        its = w[5]
        if k not in self.lanes or its.get('leg') is None or its['thru'] is not None or self.gap_of[k].passing is None:
            return []
        mid = its.get('mid')
        return [pts for L in its['on'] for pts in (self.gap_of[k].passing.way(L, *its['leg'][1], mid is not None and mid[1]),) if pts is not None]

    def leg_ways(self, k, leg, L):
        """[[n, 2]] the lines on layer L between the parts of leg `leg` (1: the second) of pair k as it stands"""
        w = self.way[k]
        if w is None or not leg:
            return [] if w is None else [np.asarray(pts, float) for at, pts in self.between(k, w) if at == L]
        return [np.asarray(pts, float) for pts in self.second(k, w)] if L in w[5]['on'] else []

    def nets(self, k):
        """the nets of agent k: a pair has two"""
        return (self.lanes[k].net, self.lanes[k].leg.net) if k in self.lanes and self.lanes[k].legs == 2 else (self.net(k),)

    def met(self, k, L, pts, own, steps):
        """[(j, (own, j's))] of the agents j of other buses whose way the line `pts` of agent k goes over on layer L (lane_ways.gone_over), both as from_inside has them: what the two
        have (leave) -- and, once that is told (dives_told), no dive where they do too near an end of its own; `own` agent k's, `steps` pieces' of its line"""
        if L not in self.laid(True) or len(pts) < 2:
            return []
        seg, who, ks, along = self.laid(True)[L]
        near = come_near(self.while_still(('sides', L, True), lambda: sides(seg)), pts[:-1], pts[1:])
        i, s = (np.nonzero(over(pts[:-1], pts[1:], seg[near], True, seg[:1, :2])) if self.inside else crossings(pts[:-1], pts[1:], seg[near])) if len(near) else (near, near)
        if not len(i):
            return []
        s = near[s]
        n = np.bincount(who[s], minlength=len(ks))
        hit = n % 2 > 0 if self.inside else n > 0
        if (n[~hit] > 0).any():         # (over and back, or two that only touch)
            hit[who[s[as_they_stand(pts[i], pts[i + 1], seg[s, :2], seg[s, 2:])]]] = True
        its = [(m, ks[m]) for m in np.flatnonzero(hit).tolist() if ks[m] != k and self.other_bus(ks[m], k)]
        if not its or not self.dives_told:
            return [(j, (own, self.leave(j))) for _m, j in its]
        m, mine, theirs = meet(pieces(pts, steps), (seg, *along), self.inside)
        by = who[m]
        return [(j, tuple((*x[:2], None if near[by == q].any() else x[2], x[3]) for x, near in ((own, mine), (self.leave(j), theirs)))) for q, j in its]

    def whole_line(self, k):
        """[[n, 2]] the lines of lane k as it stands, a pair's each leg's: from its via, or its pad, at the one part through that part's lattice, between the two, and in to
        the other's the same"""
        w, L, out = self.way[k], self.lanes[k], []
        between = [pts for _L, pts in self.between(k, w)][:1], self.second(k, w)[:1]
        for G, ends, mid in ((L, w[2], between[0]), *([(L.leg, w[5]['leg'][0], between[1])] if L.legs == 2 else [])):
            runs = []
            for (s, _st, _m), (pts, _v) in zip(G.ends, ends):
                n = len(pts) - 1
                while n and pts[n - 1][0] == pts[-1][0]:
                    n -= 1
                runs.append(np.array([s.xy(c) for _r, c in pts[n:]], float).reshape(-1, 2))
            out.append(np.concatenate([runs[0], *(np.asarray(m, float) for m in mid), runs[1][::-1]]))
        return out

    def kept_apart(self, bar, but=()):
        """THE LANES THAT THEIR LAYERS KEEP APART FROM ANOTHER BUS'S: each comes, between the parts or inside a lattice, nearer a lane of another bus than two may
        stand on one layer (`bar` mm), and the two share none (two that do cross by a dive); `but` lanes no bus's solve lays.
        Nor two of one bus out of order on a layer they share (crossed): one of them has to leave it, and with both its ends held it can only dive and come back -- four vias
        on its way where a change at one end makes three. Each bus's own solve knows none of the others' lanes: left the choice, it put twelve lanes of
        one bus on the layer the lanes of another, right across them, had been given"""
        lines = {k: self.whole_line(k) for k in self.lanes if self.way.get(k) is not None and k not in but} if self.several else {}
        box = {k: (np.min([p.min(0) for p in ls], 0) - bar, np.max([p.max(0) for p in ls], 0)) for k, ls in lines.items()}
        got, ks = set(), list(lines)
        for i, k in enumerate(ks):
            for j in ks[i + 1:]:
                if {j, k} <= got or not self.other_bus(j, k) or {*self.way[j][1]} & {*self.way[k][1]} or (box[k][0] > box[j][1]).any() or (box[j][0] > box[k][1]).any():
                    continue
                if any(across(p[:-1], p[1:], np.concatenate([q[:-1], q[1:]], 1)).any() or min(to_line(p, q).min(), to_line(q, p).min()) < bar
                       for p in lines[k] for q in lines[j]):
                    got |= {j, k}
        return got - {k for two in self.crossed() for k in two} if got else got

    def leave(self, j):
        """(None, None, what a dive costs agent j as it stands, None: it cannot leave its layer; its gap is short)"""
        w = self.way[j]
        return (None, None, w[5]['dive'], self.gap_of[j].short or w[5]['thru'] is not None) if j in self.lanes else (None, None, None, True)

    def meeting(self, k, line):
        """what the lanes of other buses that a way of lane k meets cost it: `line` (layer, its turns, (its own dive or None, is its gap short), .., with `inside` the places a step inside
        its parts)"""
        L, pts, own = line[:3]
        if pts is None:
            return 0.0
        g, own, out = self.gap_of[k], (None, None, *own), 0.0
        in_, out_ = line[4] if self.inside else (pts[:0],) * 2
        for j, two in self.met(k, L, np.concatenate([in_, pts, out_]), own, (len(in_) > 0, len(out_) > 0)):
            # (where no dive has room, what it costs to put the other off, and never less than the dive would: at_least counts on that of all ways at once)
            pay = self.p[j] if self.pen else self.pres
            out += max(g.weight(*two, pay), g.weight(own, self.leave(j), pay))
        return out

    def at_least(self, k):
        """`least` of a Choice for lane k: what the lanes of the other buses across it cost and those it puts off (in_the_way), of all its ways from the edge points `rows` at once"""
        g, its = self.gap_of[k].passing, {}

        def least(L, free, dive, rows=slice(None)):
            if (L, id(free), dive) not in its:          # (the same as long as the question lasts)
                its[L, id(free), dive] = self.in_between(k, L, free, dive) if self.several else (), self.in_the_way(k, L)
            return g.least(L, *its[L, id(free), dive], rows)
        return least if getattr(g, 'least', None) is not None else None

    def in_the_way(self, k, L):
        """Passing.least's `off`: THOSE THAT A WAY OF LANE k ON LAYER L PUTS OFF, whichever it is: the pads of other nets whose track lies across it (tracks_over) or one of whose vias
        on no lattice stands in it (posts), and of the lanes in a passage with no room left the ones that cost least (full)"""
        nets, got = self.nets(k), collections.defaultdict(list)
        for o, its in self.lines[L].items():
            if its[1] and its[0] not in nets and isinstance(self.others.get(o), Pad):
                got[o].append((('track', o), its, lambda its: lies_across(np.array([(*a, *b) for a, b in its[1]], float))))
        for o, vs in self.off_vias.items():
            if vs and self.net(o) not in nets:
                got[o].append((('via', o), vs, lambda vs: runs_beside(np.array([at for at, _r in vs], float), np.array([r for _at, r in vs]) - 1e-6)))
        gaps = self.gap_of[k].passing.gaps(L)
        for name in self.through():
            if name in gaps:
                g, room, S = gaps[name]
                for j in self.too_many(name, room, k):
                    got[j].append((('gap', g), S, lambda S, g=g: lies_across(S[g:g + 1])))
        return [(self.p[o] if self.pen else self.pres, things) for o, things in got.items()]

    def in_between(self, k, L, free, dive):
        """[(agent of another bus, the pieces [m, 4] of its way on layer L, [a, b] what a way of lane k that meets it pays at the least)], as `meeting` asks it: `dive` what lane k's
        dive costs it where it is `free` [a, b] to"""
        if L not in self.laid(True):
            return []
        g, got = self.gap_of[k], []
        for j in dict.fromkeys(self.laid(True)[L][2]):
            if j == k or not self.other_bus(j, k):
                continue
            may, no = (g.weight((None, None, d, g.short), self.leave(j), self.p[j] if self.pen else self.pres) for d in (dive, None))
            got.append((j, self.line(j)[1][L][0], may if may == no else np.where(free, may, no)))
        return got

    def meetings(self, k, w):
        """{agent of another bus: what the two have (leave)} of those agent k by way w meets"""
        own = (None, None, w[5]['dive'], self.gap_of[k].short or w[5]['thru'] is not None) if k in self.lanes else (None, None, None, True)
        return {j: two for L, pts, steps in self.from_inside(k, w) for j, two in self.met(k, L, pts, own, steps)}

    def meets_from(self, k, on=None):
        """[edge point]: what the lanes of other buses in party k's way to its pad close by (`on`: by a via, on that layer) cost: it cannot leave its
        layer, so each is put off"""
        a = self.others[k]
        g, s = a.goal, a.side
        x = np.zeros(len(g.run))
        if not self.several or (g.layer if on is None else on) not in self.laid(True):
            return x
        seg, who, ks, _along = self.laid(True)[g.layer if on is None else on]
        inner, U = s.steps_out()
        to = np.broadcast_to(np.asarray(g.points(0)[-1] if on is None else g.end[1], float), U.shape)
        turn = g.turn.get(on, to)
        A, B, pay = np.concatenate([inner, U, turn]), np.concatenate([U, turn, to]), self.p if self.pen else collections.defaultdict(lambda: self.pres)
        i, s = np.nonzero(over(A, B, seg, True)) if self.inside else crossings(A, B, seg)
        for w in np.unique(who[s]).tolist():
            if ks[w] != k and self.other_bus(ks[w], k):
                if self.inside:
                    odd, stand = (v.reshape(3, -1) for v in gone_over(A, B, seg[who == w], True))
                    x += pay[ks[w]] * ((odd.sum(0) % 2 > 0) | stand.any(0))
                else:                   # (any of its pieces crosses any of the three: said already)
                    x[np.unique(i[who[s] == w] % len(x))] += pay[ks[w]]
        return x
