#!/usr/bin/env python3
"""The one search for a group's ends (awx/one_search.py): its ways, its shadows, its queue.

  python3 tests/test_622_one_search.py

1. the way search -- whole rows and columns settled at a time -- finds what a plain Dijkstra finds, to every point of
   every layer, on lattices with shut points, shut steps, priced points and few via places; and each way traced back
   costs what it was said to cost;
2. what may not stand beside what is one rule read from both sides: where a's copper stands in b's shadow, b's stands in
   a's -- tracks and vias, on a lattice whose offsets differ from row to row;
3. a lane is ONE agent: whoever takes a point one of its ends needs puts the whole lane off, both ends, and every one
   of its shadows goes with it;
4. a lane between two others at both parts is given a place and a layer at which it crosses neither;
5. two lanes that want one way come to an end: each put off costs more to put off again, and one takes another way;
6. to put a party off is owed once: a way that runs beside it for a whole row pays its count once, as one that crosses it
   does, and one whose pin already lies in its shadow pays it too;
7. a lane flat at both ends on two layers changes between them, and holds the place of that via at one of its tips;
8. what a lane crosses by the straight way under a part in front of its own, and by the order, is counted for every two edge
   points at once as it is counted for one -- two in the very same place at an end cross nobody;
9. a lane to a part behind another goes under that one through its own lattice, on a layer open there: past what stands in
   it by the one gap there is, its copper in the way of others like any; and what it says it pays is what its way costs;
10. where the lattice of the part in front lies over that of the part behind, the way passes from the one to the other at
   the front row of the part behind;
11. its end is drawn in from the rim no farther than a lane may still come to it past the via beside it;
12. as many lanes go through a passage between things that stand as fit there: one more puts another off, the cheapest;
13. what everybody's count and every place cost when the search settled comes back exactly after they were all set to one;
14. no way under a part begins inside the box of the lane's own part;
15. a ball with another part's pad of its own net under it has its via in the ball and nowhere else, where one fits there;
16. no lane enters a layer of solid ground while the lanes settle, but one that has no other way; a rails' layer is none; after, it is open again;
17. nor by a place with a blocked way ahead, then or after, but one that has no other;
18. two that leave by the edge on one layer stand the lanes' pitch apart there, inside as near as copper may;
19. what every way pays that ends at one place of the part is asked once a place and layer, not of every two edge points: the way found is
   the one found by asking it of each, at the same price; what hangs on both ends is asked besides, and told what the place costs already;
20. a track that does not stand on a lattice's points shuts an end of every step it lies across, however coarse the lattice -- and a coarse
   lattice's own track the points of a fine one that lie across the middle of its steps; a lattice as fine as the bar loses no point by it;
21. what a lane would pay with nobody there is asked for over and over: its ways over the bare lattices are found once a search, and the price is the one a search
   says that never asked before, whatever its ends cost by then;
22. a whole search is not cut off while fewer and fewer wait: its limit of placings counts from where fewer last did, four times as long in all at the most, and past the limit for
   no more than so many placings in all, a small group's being that of a larger one; one that goes on from the ways of a field before, or is given its placings, takes no more than it is given. An array of 453 parties was left with 48 of them waiting at the limit, where three
   times as many placings served every one;
23. the rounds stop where no lane shares, whoever has no way at all, and where nobody has taken another way for two on end; who had no way is asked again only once somebody has made room.
"""
import heapq
import math
import os
import random
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
import one_search as OS  # noqa: E402
import lattice_ends as FL1  # noqa: E402
import one_sides as OS1  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def side(name, ni, nj, layers, x0=0.0, shut=(), cut=(), step=0.2, tt=((0, 0),), tv=(((0, 0),), ((0, 0),)), vv=((0, 0),), places=None):
    """a lattice of unit steps: `shut` {(layer row, c)} no track there, `cut` {(layer row, c, way)} no step out of c that way"""
    n, nl = ni * nj, len(layers)
    go = np.full((4, nl, ni, nj), OS.SHUT)
    for k, (a, b) in enumerate(OS.WAYS):
        for r in range(nl):
            for c in range(n):
                i, j = divmod(c, nj)
                if 0 < i < ni - 1 and 0 < j < nj - 1 and (r, (i + a) * nj + j + b) not in shut and (r, c, k) not in cut:
                    go[k, r, i, j] = step
    ok = np.zeros(n, bool)
    for c in (places if places is not None else range(n)):
        i, j = divmod(c, nj)
        ok[c] = 0 < i < ni - 1 and 0 < j < nj - 1
    edge = [i * nj + j for i in range(ni) for j in range(nj) if i in (0, ni - 1) or j in (0, nj - 1)]
    return OS.Side(name, ni, nj, lambda c: (x0 + c // nj, c % nj), layers, layers, go, edge, np.zeros(n, np.int32),
                   [[list(tt)]] * nl, [[list(tv[0 if r == 0 else 1])] for r in range(nl)], [list(vv)], lambda net: ok)


# ---- 1. the ways
rnd = random.Random(5)
same = priced = True
for _t in range(12):
    ni, nj, L = rnd.randint(6, 14), rnd.randint(6, 14), ['P', 'Q', 'R'][:rnd.randint(2, 3)]
    n = ni * nj
    S = side('s', ni, nj, L, shut={(rnd.randrange(len(L)), rnd.randrange(n)) for _ in range(n // 3)},
             cut={(rnd.randrange(len(L)), rnd.randrange(n), rnd.randrange(4)) for _ in range(n)})
    T = np.array([[rnd.choice((0.0, 0.0, 0.3, 1.7)) for _ in range(n)] for _ in L])
    V = np.array([rnd.choice((1.0, 1.4, OS.SHUT)) for _ in range(n)])
    c0 = (ni // 2) * nj + nj // 2
    start = [(c0, 0.0, [], [])]
    D = S.reach(start, T, V)
    # (the same by Dijkstra)
    E = np.full((len(L), n), OS.SHUT)
    E[0, c0] = 0.0
    q = [(0.0, 0, c0)]
    while q:
        d, r, c = heapq.heappop(q)
        if d > E[r, c] + 1e-12:
            continue
        i, j = divmod(c, nj)
        for k, (a, b) in enumerate(OS.WAYS):
            if S.go[k, r, i, j] < OS.NONE:
                c2 = c + a * nj + b
                x = d + S.go[k, r, i, j] + T[r, c2]
                if x < E[r, c2] - 1e-12:
                    E[r, c2] = x
                    heapq.heappush(q, (x, r, c2))
        if r == 0 and V[c] < OS.NONE and 0 < i < ni - 1 and 0 < j < nj - 1:
            for r2 in range(1, len(L)):
                if d + V[c] < E[r2, c] - 1e-12:
                    E[r2, c] = d + V[c]
                    heapq.heappush(q, (E[r2, c], r2, c))
    same &= bool(np.abs(np.minimum(D, OS.NONE) - np.minimum(E, OS.NONE)).max() < 1e-5)
    for r in range(len(L)):
        for c in S.edge:
            if D[r, c] < OS.NONE:
                pts, v = S.trace(start, D, T, V, r, int(c))
                x = sum(0.2 + T[r2, c2] if r1 == r2 else V[c1] for (r1, c1), (r2, c2) in zip(pts, pts[1:]))
                priced &= pts[0] == (0, c0) and pts[-1] == (r, c) and abs(x - D[r, c]) < 1e-5
check('1. every price is a plain Dijkstra\'s, on twelve made lattices', same)
check('1. every way traced back to the edge starts at its ball and costs what it was said to cost', priced)

# ---- 2. the shadows
off = ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))
wide = tuple((a, b) for a in range(-2, 3) for b in range(-2, 3) if a * a + b * b <= 5)
S = side('s', 16, 16, ['P', 'Q'], tt=off, tv=(wide, off), vv=wide)
two = True
for _t in range(300):
    cu = []
    for _ in range(2):
        r, c = rnd.randrange(2), rnd.randrange(16 * 16)
        cu.append(([(r, c)], None) if rnd.random() < 0.6 else ([], c))
    hits = []
    for (ta, va), (tb, vb) in (cu, cu[::-1]):
        st, sv = S.shadow(tb, vb)
        hits.append(any(r * S.n + c in set(st.tolist()) for r, c in ta) or (va is not None and va in set(sv.tolist())))
    two &= hits[0] == hits[1]
check('2. a stands in b\'s shadow exactly where b stands in a\'s', two)


# ---- 3 .. 5. the queue
def bus(nl, order_b, ni=12, nj=24, names=('F', 'B', 'I1', 'I2')):
    """two parts side by side, `nl` lanes: pins in one column of each, at the second in the order `order_b`"""
    A, B = side('A', ni, nj, names), side('B', ni, nj, names, x0=ni + 6.0)
    at = lambda s, i, j: i * s.nj + j       # noqa: E731
    lanes = []
    for k in range(nl):
        ends = []
        for s, i, j in ((A, ni // 2, 3 + 2 * k), (B, ni // 2, 3 + 2 * order_b[k])):
            ends.append((s, [(at(s, i, j), 0.0, [], [])], np.zeros(s.n)))
        lanes.append(OS.Lane(f'L{k}', k + 1, ends, k + 1))
    xa, xb = [A.xy(int(c)) for c in A.edge], [B.xy(int(c)) for c in B.edge]
    run = np.array([[0.05 * (abs(p[0] - q[0]) + abs(p[1] - q[1])) for q in xb] for p in xa])
    zero = lambda lane: [{L: np.zeros(len(s.edge)) for L in names} for s in (A, B)]       # noqa: E731
    g = OS.Gap(A, B, {L: run for L in names}, zero, np.array([p[1] for p in xa], float), {L: np.array([p[1] for p in xb], float) for L in names})
    return OS.Search([A, B], lanes, {l.key: g for l in lanes}, [l.key for l in lanes], log=lambda *a, **k: None), A, B


Q, A, B = bus(3, [0, 1, 2])
ok = Q.run()
w = Q.way['L1']
clean = all(s.Ct.min() >= 0 for s in (A, B))
Q.off('L1')
left = sum(int((s.Ct > 0).any()) and any('L1' in o for o in list(s.Ot.values()) + list(s.Ov.values())) for s in (A, B))
check('3. three lanes laid; one put off takes both its ends and every shadow with it', ok and clean and not left and Q.way['L1'] is None, (ok, clean, left))

Q, A, B = bus(5, [0, 3, 1, 2, 4])
ok = Q.run()
W = {k: (w_[3], w_[1]) for k, w_ in Q.way.items()}
x = [(a, b) for a in W for b in W if a < b and W[a][1] == W[b][1] and (W[a][0][0] - W[b][0][0]) * (W[a][0][1] - W[b][0][1]) < 0]
check('4. lanes whose pins stand in another order at the second part: every one laid, no two out of order on one layer', ok and not x, (ok, x, W))
# (all five the other way round at the second part, on two layers in turn)
for k in range(5):
    w = Q.way[f'L{k}']
    Q.way[f'L{k}'] = (*w[:3], (float(k), float(-k), *w[3][2:]), w[4], {**w[5], 'on': (('F', 'B')[k % 2],)})
free, was = Q.total(), [Q.crossed_cost(k) for k in Q.way]
Q.gap_of['L0'].slot = 0.25
each = [Q.crossed_cost(k) - x for k, x in zip(Q.way, was)]
check('4. ...a crossing on two layers is a slot of the whole\'s length, once, and each of the two is said to pay it', np.isclose(Q.total() - free, 0.25 * 6)
      and np.allclose(each, [0.5, 0.75, 0.5, 0.75, 0.5]), (Q.total() - free, each))

Q, A, B = bus(2, [0, 1])
Q.lanes['L1'].ends = [(s, [(st[0][0] - 1, 0.0, [], [])], m) for s, st, m in Q.lanes['L1'].ends]      # (the point beside the other's)
ok = Q.run()
n = sum(bool(Q.foes(k, Q.way[k], Q.cu[k][0])) for k in Q.way)
check('5. two lanes from neighbouring points that want one row: both laid, neither in the other\'s shadow', ok and not n, (ok, n))

# ---- 6. what putting a party off costs
S = side('s', 9, 30, ['P', 'Q'], tt=off, tv=(wide, off), vv=wide)
tr = [(0, 4 * 30 + j) for j in range(5, 25)]
S.lay_on('a', (tr, None, 'a', S.shadow(tr, None)), 1, 7.0)
T, E = np.zeros((2, S.n)), (S.Pe, S.Pt[:S.n])
price = lambda c0, c1: float(S.reach([(c0, 0.0, [], [])], T, np.full(S.n, OS.SHUT), one=True, E=E)[0][c1])       # noqa: E731
got = [price(5 * 30 + 9, 7 * 30 + 9), price(5 * 30 + 9, 5 * 30 + 20)]      # (straight out of it; along, to a point in it)
S.out.add(5 * 30 + 9)
stick = price(5 * 30 + 9, 7 * 30 + 9)      # (the same pin where a track sticks out of its pad there: it stands in the shadow itself)
S.out.clear()
S.go[:, 0, 1:4] = S.go[:, 0, 6:] = OS.SHUT          # (its row and the one beside it alone are open)
S.go[1, 0, 1] = S.go[0, 0, 5] = 0.2
got += [price(5 * 30 + 2, 5 * 30 + 27), price(5 * 30 + 9, 5 * 30 + 27), price(5 * 30 + 9, 6 * 30 + 9)]
S.lay_on('a', (tr, None, 'a', S.shadow(tr, None)), -1, 7.0)
want = [0.2 * 2, 0.2 * 11 + 7.0, 0.2 * 25 + 7.0, 0.2 * 18 + 7.0, 0.2]
check('6. beside a party for a whole row its count once, from a pin in its shadow too, nothing where the way leaves it at once', np.allclose(got, want) and not S.Pe.any() and not S.Ce.any(), (got, want))
check('6. ...and a pin whose track end sticks out of its pad there pays it wherever it goes', np.isclose(stick, 0.4 + 7.0), stick)
# (weighed anew where it stands: as if taken off and laid on again at the new weight)
S1, S2, cu_ = side('s', 9, 30, ['P', 'Q'], tt=off, tv=(wide, off), vv=wide), side('s', 9, 30, ['P', 'Q'], tt=off, tv=(wide, off), vv=wide), (tr, 4 * 30 + 24, 'a', S.shadow(tr, 4 * 30 + 24))
for s_ in (S1, S2):
    s_.from_row(1)                  # (a pad of the far face comes to its vias here too)
    s_.lay_on('a', cu_, 1, 2.0)
    s_.lay_on('b', (tr[:9], None, 'b', S.shadow(tr[:9], None)), 1, 1.0)
S1.weigh('a', cu_, -2.0); S1.weigh('a', cu_, 5.0, 5.0)
S2.lay_on('a', cu_, -1, 2.0); S2.lay_on('a', cu_, 1, 5.0)
check('6. a party that stands is weighed anew as if it were taken off and laid on again', all(np.array_equal(getattr(S1, n_), getattr(S2, n_)) for n_ in ('Pt', 'Pv', 'Pe', 'Pw', 'Ct', 'Cv', 'Ce', 'Cw', 'Nt'))
      and [{a_: v_[3] for a_, v_ in its_.items()} for its_ in S1.of_net.values()] == [{a_: v_[3] for a_, v_ in its_.items()} for its_ in S2.of_net.values()] and S1.Pw.any() and S1.Pe.any()
      and np.array_equal(S1.by_row[1], S2.by_row[1]) and S1.by_row[1][1].any())

# ---- 7. a change of layer between the two ends
A, B = side('A', 12, 24, ('F', 'B', 'I1')), side('B', 12, 24, ('B', 'F', 'I1'), x0=18.0)
ends = [(s, [(6 * 24 + 9, 0.0, [], [])], np.zeros(s.n)) for s in (A, B)]
xa, xb = [A.xy(int(c)) for c in A.edge], [B.xy(int(c)) for c in B.edge]
run = np.array([[0.05 * (abs(p[0] - q[0]) + abs(p[1] - q[1])) for q in xb] for p in xa])
zero = lambda lane: [{L: np.zeros(len(s.edge)) for L in s.lay} for s in (A, B)]       # noqa: E731
order = np.array([p[1] for p in xa], float), {L: np.array([p[1] for p in xb], float) for L in B.lay}


def two(tip, shut=(), free=True):
    """a search of one lane whose change may stand at `tip`; the first pair of points asked for refused where `shut` is a list"""
    no = np.zeros(run.shape)

    def sure(lane, e, Ls, k, a, b):
        shut.append((a, b))
        if len(shut) == 1:
            no[a, b] = OS.SHUT
            return None
        return {k: e[k][0][-1][1]}, free
    g = OS.Gap(A, B, {L: run for L in B.lay}, zero, *order, change=lambda lane, k, now=True: no + (0.5 if k == tip else OS.SHUT), sure=sure)
    Q = OS.Search([A, B], [OS.Lane('L', 1, ends, 1)], {'L': g}, ['L'], log=lambda *a, **k: None)
    Q.pen, Q.cu = True, {}
    return Q, Q.ask('L')


for tip, s, on in ((0, A, 'B'), (1, B, 'F')):
    asked = []
    Q, w = two(tip, asked)
    Q.set_('L', w)
    c = w[2][tip][0][-1][1]
    check(f'7. ...at the {("source", "part")[tip]}\'s tip: the pair of points refused not asked for again, the via\'s place held there, the lane on {on} between',
          w[1] == ('F', 'B') and w[2][0][1] is None and w[2][1][1] is None and len(asked) == 2 and asked[0] != asked[1] and w[5]['via'] == {tip: c}
          and 'L' in s.at_via[c] and w[5]['on'] == (on,) and w[5]['dive'] == 1.0, (w[1], asked, w[5]))
    Q.off('L')
g = Q.gap_of['L']
check('7. ...two that cannot leave one layer, or one across a short gap, out of order on it are in each other\'s way; else the cheaper of their dives is paid',
      [g.weight((0, 0, a, u), (0, 0, b, v), 9.0) for a, b, u, v in ((None, None, False, False), (None, 12.0, False, False), (2.0, 12.0, False, False), (2.0, 1.0, False, True))]
      == [9.0, 12.0, 2.0, 9.0] and g.weight((0, 0, None, False), (0, 0, None, False)) == g.must)

# ---- 8. crossed under a part in front
g.front_b = {L: np.array([rnd.random() < 0.5 for _ in xb]) for L in B.lay}
g.behind = {L: np.array([np.nan if f or rnd.random() < 0.3 else rnd.randrange(24) + 0.5 for f in g.front_b[L]]) for L in B.lay}
others = {'F': [(rnd.randrange(24) + 0.25, rnd.randrange(24) + 0.75, rnd.random() < 0.5) for _ in range(9)], 'B': [(3.25, 9.75, True)]}
X, bad = g.taut(('F',), 'F', others), 0
for a in range(len(xa)):
    for b in range(len(xb)):
        n = sum(k != goes and (x - x2) * (y - y2) < 0 for _L, (x, y, k) in g.place(('F',), 'F', a, b) for x2, y2, goes in others['F'])
        bad += abs(n * g.under - X[a, b]) > 1e-9
check('8. lanes crossed by the straight way: all at once as one by one', not bad and X.max() > 0, bad)
others = {'F': [(float(rnd.randrange(24)), float(rnd.randrange(24)), rnd.choice((None, 2.0, 12.0)), False, 9.0) for _ in range(12)]}     # (on edge points' own places)
X, bad = g.crossings(('F',), g.ob['F'], 1.0, others), 0
for a in range(len(xa)):
    for b in range(len(xb)):
        n = sum(g.weight((0, 0, 1.0, False), its, pay) for *its, pay in others['F'] if (g.oa[a] - its[0]) * (g.ob['F'][b] - its[1]) < 0)
        bad += abs(n - X[a, b]) > 1e-9
check('8. ...lanes out of order: the same, ties and all', not bad and X.max() > 0, bad)
others = {**others, 'B': [(float(rnd.randrange(24)), float(rnd.randrange(24)), None, False, 9.0) for _ in range(12)]}
g.slot = 0.25
X, bad = g.crossings(('F',), g.ob['F'], 1.0, others), 0
for a in range(len(xa)):
    for b in range(len(xb)):
        out = lambda its: (g.oa[a] - its[0]) * (g.ob['F'][b] - its[1]) < 0       # noqa: E731
        n = sum(g.weight((0, 0, 1.0, False), its, pay) for *its, pay in others['F'] if out(its)) + g.slot * sum(out(its) for its in others['B'])
        bad += abs(n - X[a, b]) > 1e-9
check('8. ...and those that run on another layer: a slot of its length for each it crosses, whatever they weigh', not bad, bad)
check('8. ...also where nobody runs on its own', np.allclose(g.crossings(('F',), g.ob['F'], 1.0, {'B': others['B']}) / 0.25 % 1.0, 0.0)
      and g.crossings(('F',), g.ob['F'], 1.0, {'B': others['B']}).max() > 0)
g.slot = 0.0

# ---- 9. under a part in front, through its lattice
A, C, B = (side(n, 12, 24, ('F', 'B', 'I1'), x0=x, tt=off, tv=(wide, off), vv=wide) for n, x in (('A', 0.0), ('C', 14.0), ('B', 27.0)))
gap = 15
for j in range(24):                 # (a wall of others' vias across it, but for one gap)
    if abs(j - gap) > 1:
        C.go[:, :, 5, j] = C.go[0, :, 4, j] = C.go[1, :, 6, j] = OS.SHUT
face = lambda s, i: [int(c) for c in s.edge if c // s.nj == i and 0 < c % s.nj < s.nj - 1]          # noqa: E731
pt = lambda s, cs: np.array([s.xy(c) for c in cs], float)              # noqa: E731
into, out = face(C, 0), face(C, 11)
way = lambda P, Q, k: k * np.hypot(P[:, None, 0] - Q[None, :, 0], P[:, None, 1] - Q[None, :, 1])         # noqa: E731
pa, pb = pt(A, A.edge), pt(B, B.edge)
link = np.where((np.abs(pb[None, :, 0] - 27.0) < .1) & (np.abs(pt(C, out)[:, None, 1] - pb[None, :, 1]) < .1), 0.1, OS.SHUT)
t = OS.Through(C, into, pt(C, into)[:, 1], {'I1': way(pa, pt(C, into), 0.05)}, out, {'I1': link})
run = {L: np.full((len(pa), len(pb)), OS.SHUT) for L in B.lay}             # (no way round)
g = OS.Gap(A, B, run, lambda lane: [{L: np.zeros(len(s.edge)) for L in s.lay} for s in (A, B)], pa[:, 1], {L: pb[:, 1] for L in B.lay}, thru=[t])
lane = OS.Lane('L', 1, [(s, [(6 * 24 + 6, 0.0, [], [])], np.zeros(s.n)) for s in (A, B)], 1)
Q = OS.Search([A, B, C], [lane], {'L': g}, ['L'], log=lambda *a, **k: None)
Q.pen, Q.cu = True, {}
w = Q.ask('L')
Q.set_('L', w)
u = w[5]['thru']
rows = [c for r, c in u[1] if c // 24 == 5]
check('9. the lane goes under by the gap, on its layer, in at the near face and out at the far one', w[1] == ('I1', 'I1') and len(rows) == 1 and abs(rows[0] % 24 - gap) <= 1
      and all(r == C.row['I1'] for r, _c in u[1]) and u[1][0][1] in into and u[1][-1][1] in out and w[3][1] == t.at[u[2]], (w[1], u[1]))
check('9. ...its copper stands in the way of others there, and is gone with it; its price is what its way costs',
      'L' in C.Ot.get(C.row['I1'] * C.n + rows[0], ()) and abs(Q.own('L') - w[0]) < 1e-6 and (Q.off('L'), not C.Ct.any())[1], (w[0],))

# (its piece between the two parts stands on no lattice: another's there is asked for it too)
Q.set_('L', w)
po, pq, bars = pt(C, out), pb, (0.3, 0.4, 0.4, 0.5)
t.line = lambda o, b, _L: [tuple(po[o] + (pq[b] - po[o]) * k / 20) for k in range(21)]
t.sides = [(C, bars, np.array([C.xy(i * C.nj)[0] for i in range(C.ni)], float), np.array([C.xy(j)[1] for j in range(C.nj)], float))]
Q.off('L')
Q.set_('L', w)
mine = Q.loose('L', w)
x, y = mine[0][1][len(mine[0][1]) // 2]
Q.others['z'] = types.SimpleNamespace(net=99)
Q.p['z'], Q.off_grid['z'] = 7.0, [('I1', np.array([(x, y - 0.4), (x, y + 0.4), (x, y)]), None, bars)]
seen = Q.in_way('L', w)
Q.off('L')
w2 = Q.ask('L')
check('9. ...and another\'s copper between the two parts, on no lattice, is seen, and paid for or gone round', seen == {'z'} and
      (abs(w2[0] - w[0] - 7.0) < 1e-6 or w2[5]['thru'][3] != w[5]['thru'][3] and not Q.meets(Q.loose('L', w2), 'L')) and 'L' not in Q.off_grid, (seen, w[0], w2[0]))

# (two lattices a tenth of a millimetre a step: the front part's rows run 1.4 mm into those of the part behind, or end short of them)
class Lat:
    ni, nj, pitch = 30, 30, 0.1


for deep, want in ((1.4, 20), (-0.5, 0)):
    top = 30 * 0.1 - 0.1 - deep       # (the part behind begins here, and is wider by ten steps to the right)
    box = (1.0, top, 5.0, top + 3.0)
    pb_ = np.array([(1.0 + 0.1 * k, top) for k in range(41)])
    got = OS1.where_they_meet(Lat, lambda q: (0.1 * q[0] + 0.03, 0.1 * q[1] + 0.03), box, pb_)
    front = [q for _c, q in got if q[0] * 0.1 + 0.03 >= 1.0]        # (the rest: round its corner)
    rows = {q[1] for q in front}
    check(f'10. a part {deep:+.1f} mm over the one behind it: the way passes from lattice to lattice at that one\'s front row',
          len(front) in ((18, 19, 20) if want else (0,)) and len(got) - len(front) <= 3 and len(rows) == (1 if want else 0)
          and all(top - 0.1 <= 0.1 * r + 0.03 < top for r in rows), got[:4])

# (straight down to a row two steps inside the rim, another net's via 0.4 mm to its right, level with that row)
way = [(0.0, 0.1 * k) for k in range(8)]
tip = lambda vias: round(FL1.drawn_in(way, (0, 1), 2, vias, 0.375)[-1][1], 6)        # noqa: E731
check('11. drawn in two steps where nothing stands beside it, or a via that shut its side at the rim already; not level with a via beside it',
      (tip([]), tip([(0.4, 0.66)]), tip([(0.4, 0.5)]), tip([(-0.4, 0.5)])) == (0.5, 0.5, 0.7, 0.7), (tip([]), tip([(0.4, 0.66)]), tip([(0.4, 0.5)]), tip([(-0.4, 0.5)])))

# (a passage two lanes fit in: the third puts off the one that costs least; one it does not use, or with room, nobody)

there = lambda *g: ('F', ('F', 'F'), 0, 0, (0, 0), {'mid': ('F', False, 0.0, (), {('F', i): 2 for i in g}), 'on': (), 'thru': None})        # noqa: E731
flat = types.SimpleNamespace(place=lambda *a: [])
passages = lambda: dict(_through={}, _load={}, _mids={}, _under={}, _rank={}, strips=False)         # noqa: E731  (the lanes as they stand: Search.stands_in)
fake = types.SimpleNamespace(lanes={k: OS.Lane(k, 0, [], 0) for k in 'abcd'}, way={'a': there(1), 'b': there(1, 2), 'c': None, 'd': there(2)}, p={'a': 3.0, 'b': 5.0, 'd': 1.0},
                             gap_of=dict.fromkeys('abcd', flat), **passages())
for k in fake.lanes:
    OS.Search.stands_in(fake, k)
fake.too_many = lambda *its: OS.Search.too_many(fake, *its)
check('12. a full passage: the one that costs least is put off; with room in it, nobody', OS.Search.full(fake, {('F', 1): 2}, 'c') == {'a'} and OS.Search.full(fake, {('F', 1): 3}, 'c') == set()
      and OS.Search.full(fake, {('F', 1): 2}, 'a') == set() and OS.Search.full(fake, {('F', 1): 1}, 'c') == {'a', 'b'} and OS.Search.full(fake, {}, 'c') == set())

# (who stands in each passage is listed once a change: lanes laid, taken off, laid by another way and counted dearer, a hundred times over, and each time asked against the list made anew)
Z = types.SimpleNamespace(_laid=None, _still=(None, {}), moved=[], untold={}, bus_of=lambda k: 0, changed=lambda k: OS.Search.changed(Z, k), while_still=lambda *its: OS.Search.while_still(Z, *its), lanes_laid=lambda: OS.Search.lanes_laid(Z), gap_of=dict.fromkeys('abcdef', flat), stands_in=lambda k: OS.Search.stands_in(Z, k), too_many=lambda *its: OS.Search.too_many(Z, *its), off_grid={}, off_vias={}, cu={}, way={}, fellows_of={}, byte_of={}, lanes={k: types.SimpleNamespace(key=k, width=1.0 + 0.5 * (n % 3)) for n, k in enumerate('abcdef')},
                          p=dict.fromkeys('abcdef', 1.0), on_whom=lambda k, w: (), leans={}, drawn=lambda k, w: (), lines={}, loose=lambda k, w: None, alone_at=lambda k, w: None, **passages())
rng_, bad_ = np.random.default_rng(5), []


def anew(at, but):
    out = set()
    for g, room in at.items():
        in_ = sorted((j for j, w in Z.way.items() if j != but and w is not None and g in w[5]['mid'][4]), key=lambda j: (Z.p[j], str(j)))
        need = sum(Z.lanes[j].width for j in in_) + Z.lanes[but].width - room
        for j in in_:
            if need <= 1e-6:
                break
            out.add(j)
            need -= Z.lanes[j].width
    return out


for _n in range(100):
    k = str(rng_.choice(list('abcdef')))
    OS.Search.off(Z, k)
    if rng_.random() < 0.8:
        OS.Search.set_(Z, k, there(*rng_.choice(4, 2, replace=False).tolist()), [(types.SimpleNamespace(lay_on=lambda *a: None), ())])
    Z.p[k] += float(rng_.integers(0, 3))
    for but in 'abcdef':
        at = {('F', int(g)): float(rng_.choice([1.0, 2.5, 3.5, 5.0])) for g in rng_.choice(4, 2, replace=False)}
        if OS.Search.full(Z, at, but) != anew(at, but):
            bad_.append((_n, but, at))
check('12. ...and after every change of who stands where', not bad_ and len(Z._through) > 2, bad_[:2])

# (the counts as the search left them, put back after every one was set to one: the prices of every place to the digit)
Q.set_('L', w)
Q.pen = True
Q.forget(1.0)
Q.off('L')
Q.p['L'] = 5.0
Q.set_('L', w)
for s_ in Q.sides:
    s_.Ht[:] = np.arange(len(s_.Ht)) % 3
had = [tuple(v.copy() for v in (s_.Pt, s_.Pv, s_.Pe, s_.Pw, s_.Ht, s_.Hv)) for s_ in Q.sides]
Q.settle()
Q.forget(1.0)
gone = any(not np.allclose(a_, b_) for s_, h_ in zip(Q.sides, had) for a_, b_ in zip((s_.Pt, s_.Pv, s_.Pe, s_.Pw, s_.Ht, s_.Hv), h_))
Q.recall()
back = all(np.allclose(a_, b_) for s_, h_ in zip(Q.sides, had) for a_, b_ in zip((s_.Pt, s_.Pv, s_.Pe, s_.Pw, s_.Ht, s_.Hv), h_))
check('13. the counts and the places\' prices the search settled at come back exactly', gone and back and Q.p['L'] == 5.0 and Q.cu['L'][1] == 5.0, (gone, back, Q.p['L']))

check('14. a way in under a part from inside the box of the lane\'s own part is none: inside, on its edge, outside', OS1.within([(133.8, 97.7), (128.0, 97.7), (133.8, 95.0)], (128.0, 96.38, 135.0, 103.38)).tolist() == [True, False, False])

# (a round ball and a termination's pad on the other face, under it or a millimetre off)
from types import SimpleNamespace as NS  # noqa: E402

ball = NS(pad_number='J7', size_x=0.35, size_y=0.35, global_x=1.2, global_y=1.2, layers=['F.Cu'], drill=0, rect_rotation=0, shape='circle')
part = NS(ball={"J7": (3, 3)}, m=2, step=0.05, near=None, pat_site=lambda b: (b[0] + 1, b[1] + 1))


def places(off, fits=True):
    q = NS(pad_number='1', size_x=0.54, size_y=0.64, global_x=1.3 + off, global_y=1.25, layers=['B.Cu'], drill=0, rect_rotation=0, shape='rect')
    s_ = NS(R=part, ni=7, nj=7, n=49, cut0=np.zeros(49, int), free0=np.ones(49, bool), place=lambda net: np.array([fits or c != 24 for c in range(49)]))
    return OS1.lane_end(s_, ball, NS(net_id=5, pads=[ball, q]), 0.45)[1]


only = [np.flatnonzero(m_ < OS.NONE).tolist() for m_ in (places(0.0), places(1.0), places(0.0, fits=False))]
check('15. a pad of its net under the ball: the via in the ball and nowhere else; none under it, or no room for a via there: any place', only[0] == [24] and len(only[1]) == len(only[2]) == 49
      and places(0.0)[24] == 0.0, only)

# ---- 16. the layer everybody likes best is ground's; L2 has no other
Q, A, B = bus(3, [0, 1, 2], names=('F', 'B', 'G'))
g, at = Q.gap_of['L0'], {}
g.ground = OS1.solid_ground({'F': '-', 'B': '-', 'G': 'gnd'})
g.front = lambda lane: [{L: np.full(len(s_.edge), 0.0 if L == 'G' else OS.SHUT if lane.key == 'L2' else 3.0) for L in ('F', 'B', 'G')} for s_ in (A, B)]
set0 = Q.set_
Q.set_ = lambda k, w, *a: (at.setdefault((k, g.shut), set()).update(w[1]), set0(k, w, *a))[1]
ok = Q.run()
check('16. while they settle none on the ground\'s layer but the one with no other way; after, those too for whom it is cheaper', ok and at[('L0', True)] | at[('L1', True)] <= {'F', 'B'} and at[('L2', True)] == {'G'}
      and Q.way['L0'][1] == ('G', 'G') and not g.shut, (ok, at))
check('16. ...a rails\' layer is no solid ground, and where every layer is a plane\'s none is', OS1.solid_ground({'F': '-', 'G': 'gnd', 'V': 'pwr'}) == {'G'} and not OS1.solid_ground({'G': 'gnd', 'V': 'pwr'}))

# ---- 17. straight out of either part everything is blocked for L1 on the layer it likes best; L2 has nothing else
Q, A, B = bus(3, [0, 1, 2], names=('F', 'B', 'G'))
g, at = Q.gap_of['L0'], {}
g.front = lambda lane: [{L: np.full(len(s_.edge), 0.0 if L == 'G' else OS.SHUT if lane.key == 'L2' else 60.0) for L in ('F', 'B', 'G')} for s_ in (A, B)]
g.blocked = lambda lane: [{L: np.full(len(s_.edge), L == 'G' and lane.key != 'L0') for L in ('F', 'B', 'G')} for s_ in (A, B)]
set0 = Q.set_
Q.set_ = lambda k, w, *a: (at.setdefault(k, set()).update(w[1]), set0(k, w, *a))[1]
ok = Q.run()
check('17. a place with a blocked way ahead is no lane\'s, whatever another costs, but one\'s that has no other', ok and at['L0'] == {'G'} and at['L1'] <= {'F', 'B'} and at['L2'] == {'G'}, (ok, at))

# ---- 18. a lattice of 0.2 mm: the points beside one on the edge are nearer than a pitch of 0.225, the ones after them not
S = side('s', 9, 30, ['P', 'Q'], step=0.2)
S.xy = lambda c: (0.2 * (c // 30), 0.2 * (c % 30))
S.abreast(0.225)
e_, in_ = 4 * 30, 4 * 30 + 5                                       # (a point of the edge, one inside)
st = [S.shadow([(1, c_)], None)[0].tolist() for c_ in (e_, in_)]
check('18. a track that ends on the edge keeps the points beside it there, on its layer, and none inside', {270 + e_ - 30, 270 + e_ + 30} <= set(st[0]) and 270 + e_ - 60 not in st[0] and st[1] == [270 + in_], st)
S.abreast(0.2)
check('18. ...where the lattice\'s own step is the pitch and more, nothing', not S.rim)
S.abreast(0.2, 0.205)                                              # (a via clears a track of the lattice at a step's 0.2, not the lane that goes on, wider)
(st, sv), (_, sv_in), (tv_, _) = S.shadow([(1, e_)], None), S.shadow([(1, in_)], None), S.shadow([], e_ - 30)
check('18. a via stands off a track that leaves by the edge at the lane\'s own width, any point round it', sv.tolist() == [e_ - 30, e_, e_ + 1, e_ + 30] and sv_in.tolist() == [in_], (sv, sv_in))
check('18. ...and one that leaves off a via, on every layer', all({r_ * 270 + e_ - 60, r_ * 270 + e_ - 30, r_ * 270 + e_} <= set(tv_.tolist()) for r_ in (0, 1)) and in_ - 30 not in tv_ % 270, tv_)
S.abreast(0.2, 0.2)
check('18. ...where the lattice holds that by itself, nothing', not S.rim_v and not S.v_rim)

# ---- 19. every place at the part costs 50 but three, a hair dearer to come to than any; and what hangs on both ends besides
got = {}
for how in ('each two points', 'each place'):
    Q, A, B = bus(1, [0])
    g, n = Q.gap_of['L0'], {'place': [], 'two': 0}
    few = {(L, b) for L in g.kinds[0][3] for b in (3, 9, 17)}
    at = lambda L, b: 0.0 if (L, b) in few else 50.0                # noqa: E731
    both = lambda Ls, a, b: 1.5 if (a + b) % 3 else 0.0             # noqa: E731
    g.run = {L: v + np.where([[(L, b) in few for b in range(v.shape[1])]], 40.0, 0.0) for L, v in g.run.items()}

    def landing(lane, L, b, n=n, at=at):
        n['place'].append((L, b))
        return at(L, b)

    def later(lane, Ls, a, b, paid=0.0, n=n, at=at, both=both, how=how):
        n['two'] += 1
        n['told'] = n.get('told', True) and paid == (at(Ls[1], b) if how == 'each place' else 0.0)
        return (at(Ls[1], b) if how == 'each two points' else 0.0) + both(Ls, a, b)
    g.later, g.landing = later, landing if how == 'each place' else None
    Q.cu = {}
    w = Q.ask('L0')
    Q.set_('L0', w)
    got[how] = w[0], w[1], w[4], Q.own('L0'), dict(n)
old, new = got['each two points'], got['each place']
check('19. asked once a place, the way found is the one found by asking of every two points, at the same price, and that is what it costs',
      new[1:3] == old[1:3] and abs(new[0] - old[0]) < 1e-9 and abs(new[3] - new[0]) < 1e-6, (old[:4], new[:4]))
places = new[4]['place'][:-1]                                       # (the last: what the way costs as it stands, asked of its own place)
check('19. ...no place asked twice, few of two points, each told what its place costs', len(places) == len(set(places)) and new[4]['told'] and old[4]['two'] > 20 * (new[4]['two'] + len(places)),
      (len(places), len(set(places)), new[4]['told'], new[4]['two'], old[4]['two']))

# ---- 20. a track that crosses between two points
def lattice_mm(name, n, step, x0=0.0):
    s = side(name, n, n, ('F', 'B'), step=step)
    s.xy = lambda c: (x0 + step * (c // n), x0 + step * (c % n))
    s.pitch = step
    return s, np.array([x0 + step * i for i in range(n)])


BARS = (0.2, 0.325, 0.375, 0.55)
coarse, C_ = lattice_mm('coarse', 13, 0.5)
fine, F_ = lattice_mm('fine', 40, 0.125, 0.5)
tight, T_ = lattice_mm('tight', 30, 0.2)


def across(s, X, line):
    """(how many steps of side s the track `line` lies across, how many of them have neither end in its shadow)"""
    st = set(s.cast(s, BARS, X, X, line, ['B'] * len(line), None, 0.1, True)[0].tolist())
    r, n_, seen, free = s.row['B'], s.nj, 0, 0
    a, b = np.array(line[0]), np.array(line[-1])
    side_ = lambda p, q, u: float((q[0] - p[0]) * (u[1] - p[1]) - (q[1] - p[1]) * (u[0] - p[0]))       # noqa: E731
    for c in range(s.n):
        for d in ([c + n_] if c + n_ < s.n else []) + ([c + 1] if (c + 1) % n_ else []):
            p, q = np.array(s.xy(c)), np.array(s.xy(d))
            if side_(a, b, p) * side_(a, b, q) < 0 and side_(p, q, a) * side_(p, q, b) < 0:
                seen += 1
                free += not ({r * s.n + c, r * s.n + d} & st)
    return seen, free


lines_ = [[(x + (u - x) * k / 80, y + (v - y) * k / 80) for k in range(81)] for (x, y), (u, v) in
          (((1.1, 2.25), (4.9, 2.25)), ((1.2, 2.9), (5.1, 1.5)), ((2.75, 1.1), (2.75, 4.8)), ((1.1, 1.3), (4.7, 4.9)))]
got = [across(coarse, C_, l_) for l_ in lines_]
check('20. every step of a coarse lattice a track lies across has an end in its shadow, straight or slanting', all(a > 5 and not b for a, b in got), got)
line = lines_[1]
old = {c for c in range(tight.n) if min(math.dist(tight.xy(c), p) for p in line) < math.hypot(0.2, 0.05) - 1e-9}
new = {c - tight.row['B'] * tight.n for c in tight.cast(tight, BARS, T_, T_, line, ['B'] * len(line), None, 0.1, True)[0].tolist()}
check('20. ...one as fine as the bar loses no point more', old == new, len(new - old))
coarse.over = []
coarse.lie_over(fine, BARS, F_, F_)
b_ = coarse.row['B']
sh = dict((s.name, c) for s, c in coarse.shadows([(b_, 4 * 13 + 4), (b_, 4 * 13 + 5)], None, 1))['fine'][3][0]
mid = [c for c in range(fine.n) if abs(fine.xy(c)[0] - 2.0) < 1e-9 and abs(fine.xy(c)[1] - 2.25) < 1e-9][0]
check('20. ...and a coarse lattice\'s step shuts the fine one\'s points at its middle', fine.row['B'] * fine.n + mid in set(sh.tolist()), len(sh))

# ---- the shadow of a track that stands on no point of a lattice (Side.cast), all its points asked at once: the points one asks one at a time, against every line
import types  # noqa: E402
rng = np.random.default_rng(4)
wrong = []
for t in range(200):
    ni, nj, h = int(rng.integers(3, 60)), int(rng.integers(3, 40)), float(rng.choice([0.2, 0.4]))
    X, Y = (np.cumsum(np.full(k, h) if t % 2 else rng.uniform(0.02, 2 * h, k)) for k in (ni, nj))
    if t % 5 == 0:
        X = X[::-1].copy()
    S2, me = types.SimpleNamespace(n=ni * nj, nj=nj, pitch=h, row={'F': 0, 'B': 1}, na=2, _vias_off={}), types.SimpleNamespace(row={'F': 0, 'B': 1})
    at, d = np.array([rng.uniform(0, X.max()), rng.uniform(0, Y.max())]), rng.uniform(0, 6.3)
    way = [tuple(at + 0.1 * k * np.array([np.cos(d), np.sin(d)])) for k in range(int(rng.integers(1, 80)))]
    names, via, bars = ['FB'[int(k)] for k in rng.integers(0, 2, len(way))], way[0] if t % 3 == 0 else None, (0.23, 0.38, 0.4, 0.56)
    want = [set(), set()]
    for (x, y), L in zip(way, names):
        for n, r, base in ((0, np.hypot(max(bars[0], 0.05, h / 2), min(0.1, h) / 2), S2.row[L] * S2.n), (1, np.hypot(bars[1] if L == 'F' else bars[2], 0.05), 0)):
            want[n] |= {base + i * nj + j for i in range(ni) for j in range(nj) if np.hypot(X[i] - x, Y[j] - y) < r - 1e-9}
    if via is not None:
        for r_, r, n in ((0, np.hypot(bars[1], h / 2), 0), (1, np.hypot(bars[2], h / 2), 0), (0, bars[3], 1)):
            want[n] |= {(r_ * S2.n if n == 0 else 0) + i * nj + j for i in range(ni) for j in range(nj) if np.hypot(X[i] - via[0], Y[j] - via[1]) < r - 1e-9}
    got = OS.Side.cast(me, S2, bars, X, Y, way, names, via, 0.1)
    if [q.tolist() for q in got] != [sorted(q) for q in want]:
        wrong.append(t)
check('a track off the lattice casts its shadow on every point within reach of it and on no other', not wrong, wrong[:5])

# ---- 21. the price with nobody there
Q, A, B = bus(6, [0, 3, 1, 2, 4, 5])
found, inside, alone_, reach_ = [], [0], OS.Search.alone, OS.Side.reach


def counted(self, k):
    inside[0] += 1
    try:
        return alone_(self, k)
    finally:
        inside[0] -= 1


OS.Search.alone = counted
OS.Side.reach = lambda self, *a_, **k_: (found.append(1) if inside[0] else None, reach_(self, *a_, **k_))[1]
ok = Q.run()
check('21. in a whole search each lane is asked for its ways over the bare lattices once at either end', ok and len(found) == 2 * 6, len(found))
OS.Search.alone, OS.Side.reach = alone_, reach_
was = [Q.alone(f'L{k}') for k in range(6)]
Q2, _A, _B = bus(6, [0, 3, 1, 2, 4, 5])
fresh = [Q2.alone(f'L{k}') for k in range(6)]
at = {k: Q.way[k][4] for k in Q.way}
for q_ in (Q, Q2):
    g = q_.gap_of['L0']
    g.front = lambda lane, f=g.front: [{L: v + np.isin(np.arange(len(v)), [a_[e] for a_ in at.values()]) for L, v in end.items()} for e, end in enumerate(f(lane))]
now = [Q.alone(f'L{k}') for k in range(6)], [Q2.alone(f'L{k}') for k in range(6)]
check('21. ...and it says what a new search says, also once its places have become dearer', was == fresh and now[0] == now[1] and any(a_ > b_ for a_, b_ in zip(now[0], was)), (was, fresh, now))

# ---- 22. how long it goes on
def cut_off(nl, each, old=None, lim=None, long=20000, least=0):
    """(settled, placings, how many wait) of a search for `nl` lanes that all find a place at their first, `each` placings a party"""
    Q, _A, _B = bus(nl, list(range(nl)), nj=2 * nl + 8)
    Q.EACH, Q.LONG, Q.LEAST = each / nl, long, least
    Q.shut_ways(True)
    Q.way, Q.cu, Q.off_grid, Q.off_vias, Q._laid, Q._through = {}, {}, {}, {}, None, None
    return Q.turns(lim, old=old), Q.placings, len(Q.left)


got = cut_off(5, 2)
check('22. a limit of two placings, one lane fewer waiting after each: it goes on till all five are laid', got == (True, 5, 0), got)
got = cut_off(12, 2)
check('22. ...four times the limit at the most: eight of twelve', got == (False, 8, 4), got)
got = [cut_off(12, 2, long=5), cut_off(12, 6, long=5)]
check('22. ...and for no more than so many placings in all, but its own limit always', got == [(False, 5, 7), (False, 6, 6)], got)
got = [cut_off(5, 2, lim=2), cut_off(5, 2, old={})]
check('22. ...and no more than two where two are given, or where it goes on from a field before', got == [(False, 2, 3)] * 2, got)
got = cut_off(12, 2, least=3000)
check('22. ...a small group has as many as a larger one', got == (True, 12, 0) and OS.Search.LEAST == 3000, got)

# ---- 23. what comes to nothing does not go on
def told(nl, order_b, shut=()):
    """a search of `nl` lanes whose lanes `shut` have a pin with no step and no via: (its console, whom it asked one after the other, it, whether all were laid)"""
    Q, A, _B = bus(nl, order_b)
    for k in shut:
        c = Q.lanes[f'L{k}'].ends[0][1][0][0]
        i, j = divmod(c, A.nj)
        A.go[:, :, i, j] = OS.SHUT
        A.place(None)[c] = False
    said, asked, ask = [], [], Q.ask
    Q.log = lambda s, **_k: said.append(s)
    Q.ask = lambda k: (asked.append(k), ask(k))[1]
    ok = Q.run()
    return said, asked, Q, ok


said, asked, Q, ok = told(4, [0, 3, 1, 2], shut=(2,))
n_ = [s_ for s_ in said if 'ONE SEARCH round' in s_]
check('23. a lane with no way at all does not hold up the rounds', not ok and [str(k) for k in Q.left] == ['L2'] and len(n_) < 8 and 'sharing 0 lanes' in n_[-1] and 'with no way 1' in n_[-1], (ok, Q.left, n_))
check('23. ...nor is it asked again and again in the turns', asked.count('L2') <= len(n_) + 2, (asked.count('L2'), len(n_)))
Q, _A, _B = bus(3, [0, 1, 2])
said, Q.log, Q.foes = [], lambda s, **_k: said.append(s), lambda k, w, cu: {'L0'} if k == 'L1' else set()           # (two that always share)
Q.rounds()
check('23. two rounds on end in which nobody takes another way: the turns settle the rest', len(said) == 1 + Q.STILL and 'sharing 1 lanes' in said[-1], said)
Q, _A, _B = bus(3, [0, 1, 2])
said, Q.log, Q.foes = [], lambda s, **_k: said.append(s), lambda k, w, cu: {'L0'} if k == 'L1' else set()
was, OS.same_way = OS.same_way, lambda w, w0: False            # (...one of which goes another way each time)
Q.rounds(n=9)
OS.same_way = was
check('23. ...but not as long as one of them still does', len(said) == 9, len(said))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
