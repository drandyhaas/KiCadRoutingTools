"""one_leaving.py -- TWO BALLS THAT LEAVE THEIR ARRAY AS A PAIR, in the one search (one_search.Search inherits `Leaving`).

A differential pair no bus carries has a ball a leg on the array, and each ball is a party of its own there (one_search.Agent): a via, or a way
out on its own layer, and from the via the way on (one_parties.On), whichever layer and edge point is cheapest for it alone. The two legs came
out on two layers or millimetres apart, and no later step could bring them together: a pair is laid coupled from two ends side by side.

A bus pair is asked otherwise (one_pairs): each leg single from its ball to a place beside the other's, from there on the two walk side by side
to the rim and come out at two neighbouring places on one face and one layer. That question is put together from halves, one an end, and a pair
that only leaves is asked ONE HALF: the walk of the two to the rim, and what is left from there to each net's next pad (On.run). Its answer is
laid into the parties the two balls have, so every other party sees them as it always did (Leaving.out_together).

WHAT KEEPS THEM TOGETHER after that is a price, not a rule: what a later step pays to bring one leg's end to the other's -- a via where they stand
on two layers, and a leg alone for each mm they stand farther apart than two legs of a pair may (Leaving.from_mate) -- in what each is asked and in
what the whole costs. A leg shut in beside its mate still finds its way out elsewhere.

A BALL LET OUT WITH NO VIA BETWEEN THEIR TWO ENDS IS SHUT IN: the legs come together past it, over its way on. So it is part of the question: a leg goes past such an end
on its mate's layer only where it has no other way at all (LAST), and a ball that comes to leave between two legs that stand puts them off (Leaving.shut_in,
Search.in_way): the pair gives way, not the ball, and leaves as each of its legs can. One out through a via may stand there, it goes on from the via, on any layer; and
so may one whose track goes on to its pad, a lane or a ball with a pad close by: nothing is left of it to route."""
import collections

import numpy as np

from one_pairs import Kept, Leg, Walk
from one_parties import NONE, SHUT, On, Pad

LAST = 50.0         # (vias: what only one with no other way pays)


class Both:
    """two balls `keys` (P's, N's) of side `side` that leave as a pair: `legs` (one_pairs.Leg, its one end (side, start, more)), `walk` their Walk, `most`
    how far apart (mm) their ends may stand and be side by side, `single` what a mm of one leg alone costs, `xy` [edge point] mm, `along` {edge point:
    (the points of its face of the array in order, its place among them)}"""
    __slots__ = ('keys', 'side', 'legs', 'walk', 'most', 'single', 'xy', 'along')

    def __init__(self, keys, side, legs, walk, most, single, out):
        self.keys, self.side, self.legs, self.walk, self.most, self.single = keys, side, legs, walk, most, single
        self.xy = np.array([side.xy(int(c)) for c in side.edge], float)
        faces = collections.defaultdict(list)
        for i, (x, y) in enumerate(out):
            faces[x, y].append((self.xy[i] @ (y, x), i))
        faces = [[i for _u, i in sorted(its)] for its in faces.values()]
        self.along = {int(side.edge[i]): (its, n) for its in faces for n, i in enumerate(its)}


def both(keys, side, ends, nets, nums, pitch, single, hand, out):
    """a Both: `ends` ((start, more) a leg), the two as near each other as two tracks may stand (`pitch` mm between their middles) and no farther apart than
    twice that, `hand` as Walk's, `out` [edge point] the way out of the array there, a unit vector"""
    legs = [Leg(k, n, [(side, *e)], u) for k, n, e, u in zip(keys, nets, ends, nums)]
    return Both(tuple(keys), side, legs, Walk(side, pitch, 2.0 * pitch, single, hand), 2.0 * pitch, single, out)


class Leaving:
    """Search's half for them"""

    def set_leaving(self, boths):
        """`boths` [Both] are pairs that only leave"""
        self.both_of = {k: (b, b.keys[1 - i]) for b in boths for i, k in enumerate(b.keys)}
        self.boths = list(boths)

    def end_of(self, k):
        """(row, edge point) where ball k's net leaves its array as things stand: on the ball's own layer, or by the way on from its via; None: it does not"""
        w = self.way.get(k)
        if w is None:
            return None
        if self.ends_flat(k, w):
            r, c = w[4][-1]
            return r, int(c)
        o = self.way.get(('on', k))
        return None if o is None or o[4] is None or o[8] is not None else (o[9][0], int(o[9][1]))

    def way_out(self, k):
        """(row, (x, y) mm) of it (end_of); None"""
        at = self.end_of(k)
        return None if at is None else (at[0], self.others[k].side.xy(at[1]))

    def from_mate(self, k):
        """[row, edge point] what it costs ball k's net to leave there for where its pair's other leg leaves; 0.0 where it is no pair's or that one does not"""
        if k not in self.both_of:
            return 0.0
        b, mate = self.both_of[k]
        at = self.end_of(mate)
        if at is None:
            return 0.0
        r, c = at
        far = b.single * np.maximum(0.0, np.hypot(*(b.xy - b.side.xy(c)).T) - b.most)
        x = far[None] + self.VIA * (np.arange(b.side.nl) != r)[:, None]
        x[r] += self.stand_between(b, r, c)
        return x

    def parted(self, b):
        """what the two legs of `b` pay for where they leave"""
        one, two = (self.way_out(k) for k in b.keys)
        if one is None or two is None:
            return 0.0
        return self.VIA * (one[0] != two[0]) + b.single * max(0.0, float(np.hypot(*np.subtract(one[1], two[1]))) - b.most) + LAST * self.over_another(b)

    def told_apart(self, name):
        """the pairs whose two legs do not leave side by side, in words (`name` (net) -> its name)"""
        out = []
        for b in self.boths:
            one, two = (self.way_out(k) for k in b.keys)
            if self.parted(b) >= 0.05:
                out.append(f'{name(b.legs[0].net)} ' + ('on two layers' if one[0] != two[0] else f'{float(np.hypot(*np.subtract(one[1], two[1]))):.1f} mm apart'
                                                        + ', another net between' * self.over_another(b)))
        return ', '.join(out)

    # ---- who stands between
    def leg_of(self, k):
        """(its Both, the mate's ball) of the pair whose leg party k is, a ball or its way on; None"""
        return self.both_of.get(getattr(self.others.get(k), 'of', k))

    def ends_flat(self, k, w):
        """whether party k is a ball that leaves by way w on its own layer, with no via, and goes no further: it ends at the edge"""
        return k in self.others and not isinstance(self.others[k], (Pad, On)) and w is not None and w[4] is not None and w[2] is None and w[3] is None and w[5] is None

    def shut_there(self, b, r, i):
        """whether a ball of another net than those of `b` ends so at place i of `b.side.edge`, on row r"""
        return any(j not in b.keys and self.ends_flat(j, self.way.get(j)) for j in b.side.on.get(r * b.side.n + int(b.side.edge[i]), ()))

    def mouth(self, b, one, two):
        """(the points of a face in order, the places there of the ends `one` and `two` (row, edge point) of the two legs of `b`), on one row and face; None: they are on two"""
        if one is None or two is None or one[0] != two[0]:
            return None
        (its, i), (its2, j) = b.along[one[1]], b.along[two[1]]
        return (its, min(i, j), max(i, j)) if its is its2 else None

    def over_another(self, b):
        """whether another net is shut in between the two ends of `b` as things stand"""
        one, two = (self.end_of(k) for k in b.keys)
        its, lo, hi = self.mouth(b, one, two) or ((), 0, 0)
        return any(self.shut_there(b, one[0], i) for i in its[lo + 1:hi])

    def past_another(self, k, w):
        """whether leg k by way w leaves past such an end for where its mate leaves: it is asked again, and goes there only if it has no other way"""
        leg = self.leg_of(k) if self.boths else None
        if leg is None or not (self.ends_flat(k, w) or isinstance(self.others[k], On) and w[4] is not None and w[8] is None):
            return False
        r, c = w[4][-1] if self.ends_flat(k, w) else w[9]
        its, lo, hi = self.mouth(leg[0], (r, int(c)), self.end_of(leg[1])) or ((), 0, 0)
        return any(self.shut_there(leg[0], r, i) for i in its[lo + 1:hi])

    def shut_in(self, k, w):
        """the legs that have to give way to ball k, which leaves by way w between them with no via"""
        out = set()
        if self.boths and self.ends_flat(k, w):
            r, c = w[4][-1]
            for b in self.boths:
                # (a way that ends on copper of its own net inside the array comes to no point of the edge)
                if b.side is self.others[k].side and k not in b.keys and int(c) in b.along:
                    one, two = (self.end_of(q) for q in b.keys)
                    its, lo, hi = self.mouth(b, one, two) or (None, 0, 0)
                    if its is b.along[int(c)][0] and one[0] == r and lo < b.along[int(c)][1] < hi:
                        out |= set(map(self.holds, b.keys))
        return out

    def holds(self, k):
        """the party that has ball k's way out: the ball, or its way on"""
        return k if self.ends_flat(k, self.way.get(k)) else ('on', k)

    def out_flat(self, k):
        """[edge point] what it costs leg k to leave there with no via: for where its mate leaves (from_mate), and to put off the legs of another such pair it would stand
        between: of two pairs in turn along the edge, each flat, the one goes elsewhere that can for less"""
        b, _mate = self.both_of[k]
        x = np.broadcast_to(self.from_mate(k), (b.side.nl, len(b.side.edge)))[0].copy()
        for o in self.boths:
            one, two = (self.end_of(q) for q in o.keys) if o is not b and o.side is b.side else (None, None)
            its, lo, hi = self.mouth(o, one, two) or ((), 0, 0)
            if hi > lo + 1 and one[0] == 0:
                x[its[lo + 1:hi]] += self.to_put_off(set(map(self.holds, o.keys)))
        return x

    def stand_between(self, b, r, c):
        """[edge point] what it costs a leg of `b` to leave there on row r, its mate at the point c of that row: LAST past an end that would be shut in"""
        x, (its, n) = np.zeros(len(b.side.edge)), b.along[c]
        for way in (its[n + 1:], its[:n][::-1]):
            past = next((m for m, i in enumerate(way) if self.shut_there(b, r, i)), len(way))
            x[way[past + 1:]] = LAST
        return x

    def half_parted(self, k):
        """ball k's half of that, 0.0 where it is no pair's"""
        return self.parted(self.both_of[k][0]) / 2 if k in self.both_of else 0.0

    def out_together(self, b):
        """{party: its way} of the cheapest way the two balls of `b` leave side by side as things stand, a bus pair's question at one end (Pairs.pair); None where
        there is none. The ways on of legs that need none (out on the balls' own layer) are left out"""
        s, W, nj = b.side, b.walk, b.side.nj
        one, two = (self.asked_end(L.ends[0], L, L.net, W) for L in b.legs)
        walked = W.settle(*((q[4], q[1], q[3]) for q in (one, two)))
        told, kept, i_, j_ = W.take(), Kept(), W.edge // nj, W.edge % nj
        run = [self.others['on', k].run[s] for k in b.keys]
        at = {}
        for h, (q, j) in W.rim.items():
            D, u = np.stack(walked[h]), np.maximum(q, 0)
            at[h] = np.where(q[None] >= 0, np.minimum(D[u, :, i_, j_].T + run[0] + run[1][:, np.maximum(j, 0)] + W.far[u], SHUT), SHUT)
            if not all(self.others[k].flat for k in b.keys):
                at[h][0] = SHUT             # (a ball that may not leave on its own layer)
        while True:             # (every question makes one place dearer or answers)
            x, h, i = min((float(v.min()), h, int(v.argmin())) for h, v in at.items())
            if x >= NONE:
                return None
            r, i = divmod(i, len(W.edge))
            more, *ends, _single = self.together(s, W, one, two, told, r, i, h, kept)
            if more <= 1e-9:
                break
            at[h][r, i] += more
        out = {}
        for k, L, (pts, v) in zip(b.keys, b.legs, ends):
            start = L.ends[0][1]
            if v is None:
                out[k] = x / 2, self.bare(s, pts, start), None, None, pts, None
                continue
            n = max(m for m, p in enumerate(pts) if p == (0, v))
            first, on = pts[:n + 1], pts[n + 1:]
            beside = any(v == c[2] and c[3] is None and not c[1] for c in self.others[k].choices)
            out[k] = (x / 2, (), v, None, None, None) if beside else (x / 2, self.bare(s, first, start), v, None, first, None)
            out['on', k] = 0.0, on[1:], None, None, on, None, (k,), (s, v), None, on[-1]
        return out

    def bring_together(self, deep=16):
        """THE PAIRS WHOSE LEGS LEAVE APART LAID AGAIN SIDE BY SIDE, the dearest first: as if everybody could be put off for one via, whoever is in their way put off
        and laid again in turn at the counts the search settled at (as Search.better); kept where the whole then costs less, else undone"""
        apart = [b for b in sorted(self.boths, key=lambda b: (-self.parted(b), str(b.keys))) if self.parted(b) >= 0.05 and None not in map(self.way.get, b.keys)]
        if not self.boths:
            return
        self.pen = True
        best, kept = self.total() if apart else 0.0, 0
        for b in apart:
            if self.parted(b) < 0.05:
                continue                    # (one before it made room for it)
            was = dict(self.way)
            mine = [p for k in b.keys for p in (('on', k), k)]
            self.forget(1.0)
            lean = [h for h in dict.fromkeys(h for k in mine for h in self.hang(k)) if h not in mine]
            for h in (*lean, *mine):
                self.off(h)
            new = self.out_together(b)
            x = None
            if new is not None:
                self.recall()
                put = [o for k in b.keys for p in (k, ('on', k)) if p in new for o in self.place(p, new[p])]
                put += [('on', k) for k in b.keys if ('on', k) not in new]
                x = self.total() if self.laid_again([*put, *lean], deep) else None
            if x is not None and x < best - 1e-6:
                best, kept = x, kept + 1
            else:
                self.put_back(was)
        self.log(f'  ONE SEARCH pairs that only leave: {len(self.boths)}, {len(apart)} of them apart, {kept} brought together; '
                 f'{sum(self.parted(b) < 0.05 and self.way_out(b.keys[0]) is not None for b in self.boths)} side by side', flush=True)

    def laid_again(self, q, deep, touched=None):
        """whoever was put off, `q`, laid again in turn, and whoever they put off, `deep` placings at most; False: one found no way"""
        q, m = collections.deque(q), 0
        while q:
            j = q.popleft()
            if self.way.get(j) is not None:
                continue
            m += 1
            self.p[j] += 1.0
            if touched is not None:
                touched.add(j)
            w = self.ask(j) if m < deep else None
            if w is None and (self.after.get(j) in q or getattr(self.others.get(j), 'of', None) in q):
                q.append(j)             # (it waits for a pad of its net that waits too, a way on for the ball it goes on from)
                continue
            if w is None:
                return False
            q.extend(self.place(j, w))
        return True
