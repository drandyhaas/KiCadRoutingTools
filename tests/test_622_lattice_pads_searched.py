#!/usr/bin/env python3
"""The pads of other parts as parties of the one search (awx/one_search.py: Pad, On, Goal).

  python3 tests/test_622_lattice_pads_searched.py

A capacitor beneath a ball array stands on no point of its lattice: a straight track of its own layer takes it to a via, and that
track and that via stand in the lanes' way as theirs stand in its. On small made lattices, points a millimetre apart:

1. a pad whose one place a lane's track holds puts that lane off and has it, the lane going round; both are laid;
2. ...the same where nothing but its TRACK is in the lane's way; and what stands in what is read alike from both sides;
3. a pad pays the count of a party in its way once, however many points of it lie in its shadow;
4. a pad and a ball of one net that can use one place have one via between them; of two nets, each its own;
5. two pads of a net tied to each other have one via; the one that hangs on the other is put off with it;
6. two pads of two nets whose straight tracks cross do not stand together so;
7. a via of a net no pour joins is not the end: from it a way goes on out of the part -- where lanes stand on every side of it, one
   of them is put off --; the pieces of a net that hang together need one way out between them, and none where they are the whole net; a ball left to a
   later step to join to its pad close by has its way out as part of its own;
8. a ball with a pad of its net close outside a side face runs there: a lane that leaves by that face farther from the front is put
   off, one nearer the front is not;
9. a pad with many ways weighs little while all share, and is laid when no lane, ball or pin waits; a way on when no pad does either;
10. a pad whose near place is held goes to one far off where the longer track costs less than putting the holder off, and puts it off where not;
11. two pads of a net put off together by a third: the one whose own ways all cross the third's waits for the other, hangs on it, and all three stand.
12. a pad on a lane's own net hangs on that lane, on whatever of its copper is cheapest: its track on the pad's layer with no via, by way of the lattice where the
    straight track sees too little, by a via of its own where the lane runs on another layer; it is put off with the lane, waits while the lane does, and never
    stands in its way; the lane is asked for with the pad's track, brings its via to the pad where that is cheap, and the whole counts the pad once;
12b. a pad elsewhere (OS.Out): the lane keeps a way out to the rim, by its own copper's layers, at the point nearest the pad that is worth it; it pays the steps and how much
    farther off that point is than the best, no more; where its own end is as near, nothing at all; put off with it, laid again after it;
13. a way asked for with the pads that are to hang on it costs what the cheapest tree of the two does, found one step at a time, and traces back to it.
14. a pad that sees no via's place by a straight line walks to one along the lattice, on its own layer, round what stands in between: its copper is in the way of others and theirs
    in its; where the straight track is the shorter it takes that; what the walk puts off it pays for, or goes round where that costs less -- a track on the balls' layer
    over its via's place too, which it comes to on its own layer: told by the balls' layer alone that one had been paid for by a track that never came there.
15. the pads of a net no pour joins (OS.Tie) hang on each other: one goes out toward the net's pads elsewhere, the others end on what stands of it, a bare pad with no
    via among it; none goes out where the net has no pad elsewhere; one that finds no way to the rest goes out itself and pays for the join left to the later steps;
    a pad of another part has its one via and its way on hangs like a ball; two of them on one via need one way on from it, and it ends on neither.
16. a ball that ended on a neighbour's via is laid again when that via has moved away.
17. a ball that is to have a via of its own (the lanes shut it in where it went out on its own layer) does not keep that way when the search goes on;
18. two balls that fight for one place are set aside once that comes to nothing, and the pad that waits till no ball does has its turn;
19. a search that goes on from a field in which one had no way is not made whole again for that one.
"""
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
import one_search as OS  # noqa: E402

BAD, NCHK = [], [0]
LAY = ('F', 'B')
BARS = (0.9, 1.1, 1.3, 1.5)             # (track - track, track - via on the pads' layer, on another, via - via: mm)
NEAR, BOX = ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)), tuple((a, b) for a in (-1, 0, 1) for b in (-1, 0, 1))
mute = lambda *a, **k: None     # noqa: E731


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def side(name='S', ni=11, nj=11, x0=0.0, y0=0.0, places=None, layers=LAY, shut=(), step=0.2, h=1.0):
    """a lattice of points `h` mm apart: `places` where a via may stand, `shut` {(row, c)} no track there"""
    n = ni * nj
    go = np.full((4, len(layers), ni, nj), OS.SHUT)
    for k, (a, b) in enumerate(OS.WAYS):
        for r in range(len(layers)):
            for i in range(1, ni - 1):
                for j in range(1, nj - 1):
                    if (r, (i + a) * nj + j + b) not in shut:
                        go[k, r, i, j] = step
    ok = np.zeros(n, bool)
    ok[[i * nj + j for i in range(1, ni - 1) for j in range(1, nj - 1)] if places is None else list(places)] = True
    edge = [i * nj + j for i in range(ni) for j in range(nj) if i in (0, ni - 1) or j in (0, nj - 1)]
    S = OS.Side(name, ni, nj, lambda c: (x0 + h * (c // nj), y0 + h * (c % nj)), layers, layers, go, edge, np.zeros(n, np.int32),
                [[[(0, 0)]]] * len(layers), [[list(NEAR)]] * len(layers), [list(BOX)], lambda net: ok)
    S.agents = []
    return S


def cast(*sides):
    return [(s, BARS, np.array([s.xy(i * s.nj)[0] for i in range(s.ni)]), np.array([s.xy(j)[1] for j in range(s.nj)])) for s in sides]


def pad(S, name, net, at, places=(), ties=(), layer='B', balls={}):
    """a pad at `at` (mm) with the places [(i, j)], the parties that could stand there too {place: names}, and the pads it can be tied to [(name, (x, y))]"""
    w = [(0.5 * float(np.hypot(i - at[0], j - at[1])), S, i * S.nj + j, None, (float(i), float(j)), balls.get((i, j), ())) for i, j in places]
    w += [(0.5 * float(np.hypot(q[0] - at[0], q[1] - at[1])), None, None, k, q, ()) for k, q in ties]
    return OS.Pad(name, net, sorted(w, key=lambda t: t[0]), layer, at, cast(S), S.pitch / 2)


def ball(S, name, net, at, places=(), flat=False):
    return OS.Agent(name, net, S, [(1.0 + 0.1 * k, (), i * S.nj + j, None) for k, (i, j) in enumerate(places)], flat=flat,
                    start=[(at[0] * S.nj + at[1], 0.0, [], [])] if flat else (), serves=(name,))


def way_on(S, name, of, net=7, whole=False, to=None):
    """the way on of party `of`, its net's next pad at `to` (mm; None: as near everywhere)"""
    return OS.On(name, net, of, {S: np.array([0.0 if to is None else 0.5 * float(np.hypot(S.xy(int(c))[0] - to[0], S.xy(int(c))[1] - to[1])) for c in S.edge])}, whole)


def lanes(S, T, pins, more=0.0):
    """a bus of lanes [(name, its point at S, its point at T)] between two sides, T to the right"""
    ls = [OS.Lane(k, 100 + n, [(s, [(p[0] * s.nj + p[1], 0.0, [], [])], np.full(s.n, more)) for s, p in ((S, a), (T, b))], 100 + n)
          for n, (k, a, b) in enumerate(pins)]
    pa, pb = [S.xy(int(c)) for c in S.edge], [T.xy(int(c)) for c in T.edge]
    run = np.array([[0.05 * (abs(p[0] - q[0]) + abs(p[1] - q[1])) + (9.0 if p[0] == 0 or q[0] > T.xy(0)[0] else 0.0) for q in pb] for p in pa])
    zero = lambda lane: [{L: np.zeros(len(s.edge)) for L in s.lay} for s in (S, T)]       # noqa: E731
    # (the order round the source: up its left half of the face j = 0, along the front, back along the face j = nj - 1)
    turn = lambda p, s: (p[0] - s.ni if p[1] == 0 and p[0] < s.ni - 1 else s.nj + s.ni - p[0] if p[1] == s.nj - 1 and p[0] < s.ni - 1 else p[1])     # noqa: E731
    g = OS.Gap(S, T, {L: run for L in T.lay}, zero, np.array([turn(p, S) for p in pa], float), {L: np.array([p[1] for p in pb], float) for L in T.lay}, short=True)
    return ls, {l_.key: g for l_ in ls}, g


def settle(sides, ls=(), gap=None, pads=()):
    s = OS.Search(sides, list(ls), gap or {}, [l_.key for l_ in ls], log=mute, pads=pads)
    return s, s.run() if ls else s.rounds() or s.turns(lim=400)


def apart(s):
    """whether no party stands in another's way, read from every party's side, and none hangs on what is not there"""
    return not any(s.foes(k, w, s.cu[k][0]) or s.in_way(k, w) or s.adrift(k) for k, w in s.way.items() if w is not None) and all(s.way.get(k) is not None for k in s.order)


# ---- 1, 2: a lane put off for a pad's via, and for its track alone
def one(places, at, at_b=5):
    """a lane from (3, 5) straight out along j = 5 on the pads' layer, or on the other by a via, and a pad beneath its way"""
    S, T = side(), side('T', 5, 11, x0=16.0)
    P = pad(S, 'C', 7, at, places)
    ls, gap, _g = lanes(S, T, [('L', (3, 5), (2, 5))])
    alone, _ok = settle([S, T], ls, gap)
    was = alone.way['L'][2][0][0]
    S, T = side(), side('T', 5, 11, x0=16.0)
    P = pad(S, 'C', 7, at, places)
    ls, gap, _g = lanes(S, T, [('L', (3, 5), (2, 5))])
    s, ok = settle([S, T], ls, gap, [P])
    return was, s, ok


was, s, ok = one([(7, 5)], (7.0, 5.4))
now = s.way['L'][2][0][0]
check('1. a pad whose one place stands under a lane has it: the lane goes round, both laid', ok and apart(s) and (0, 7 * 11 + 5) in was and (0, 7 * 11 + 5) not in now
      and s.way['C'][2] == 7 * 11 + 5, (ok, now, s.way['C']))
# (the pad on the pads' layer itself, its via two points off the lane on one side and the pad on the other: its track alone crosses)
S, T = side(shut={(r, i * 11 + j) for r in (0, 1) for i in range(11) for j in range(11) if j in (3, 7)}), side('T', 5, 11, x0=16.0)
P = pad(S, 'C', 7, (7.0, 6.9), [(7, 3)], layer='F')
ls, gap, _g = lanes(S, T, [('L', (3, 5), (2, 5))])
s, ok = settle([S, T], ls, gap, [P])
on = {r for r, c in s.way['L'][2][0][0] if c // 11 == 7}
check('2. ...where its track alone is in the lane\'s way: the lane passes on another layer', ok and apart(s) and on == {1}, (ok, on))
two = True
rnd = np.random.default_rng(3)
for _t in range(120):
    S = side()
    q = [pad(S, k, n, tuple(rnd.uniform(2, 8, 2)), [tuple(int(v) for v in rnd.integers(2, 9, 2))], layer='FB'[_t % 2]) for n, k in enumerate('ab')]
    b = ball(S, 'b0', 9, (1, 1), [tuple(int(v) for v in rnd.integers(1, 10, 2))])
    S.agents = [b]
    s = OS.Search([S], [], {}, [], log=mute, pads=q)
    s.cu = {}
    ways = {'a': s.pad('a'), 'b': s.pad('b'), 'b0': (1.0, (), b.choices[0][2], None, None, None)}
    for k, o in (('a', 'b0'), ('a', 'b')):
        hit = []
        for u, v in ((k, o), (o, k)):
            s.set_(v, ways[v])
            hit.append(v in s.foes(u, ways[u], s.copper(u, ways[u])))
            s.off(v)
        two &= hit[0] == hit[1]
check('2. ...and who stands in whose way is one answer from both sides, pad and ball, pad and pad, on two layers', two)

two, met = True, 0
for _t in range(400):
    S, U = side(), side('U', 25, 25, h=0.4, x0=0.13, y0=0.07, layers=LAY[::-1])
    S.over, U.over = cast(U), cast(S)
    cu = []
    for q in (S, U):
        i, j, n = (int(v) for v in rnd.integers(3, q.ni - 6, 3))
        r, along = int(rnd.integers(0, 2)), int(rnd.integers(0, 2))
        cu.append(([], i * q.nj + j) if _t % 3 == (q is U) else ([(r, (i + k * along) * q.nj + j + k * (1 - along)) for k in range(4)], None))
    hit = []
    for a, b in ((0, 1), (1, 0)):
        for q in (S, U):
            q.Ot.clear()
            q.Ov.clear()
        (qa, (ta, va)), (qb, (tb, vb)) = ((S, U)[a], cu[a]), ((S, U)[b], cu[b])
        for q, w in qb.shadows(tb, vb, 8):
            q.lay_on('b', w, 1, 1.0)
        hit.append('b' in qa.foes(ta, va, 7))
    two &= hit[0] == hit[1]
    met += hit[0]
check('2. ...nor does it change from one part\'s lattice to its neighbour\'s, points 1 and 0.4 mm apart, their pads on opposite faces, a via or a track on either', two and 40 < met < 360, (two, met))

# ---- 3: a party in the way is paid once
S = side()
S.agents = [ball(S, 'far', 9, (5, 1), flat=True)]
s = OS.Search([S], [], {}, [], log=mute, pads=[pad(S, 'C', 7, (2.0, 5.2), [(8, 5)], layer='F')])
s.pen, s.cu = True, {}
s.p['far'] = 3.0
row = [(0, i * 11 + 5) for i in range(1, 10)]
s.set_('far', (0.0, row, None, None, row, None))
w = s.pad('C')
check('3. nine points of one party in a pad\'s shadow cost its count once', abs(w[0] - (0.5 * float(np.hypot(6.0, 0.2)) + 1.0 + 3.0)) < 1e-9, w[0])

# ---- 4: a ball's via for the pad too
got = {}
for net in (7, 8):
    S = side()
    S.agents = [ball(S, 'B', net, (5, 5), [(4, 4), (6, 6)])]
    s, ok = settle([S], pads=[pad(S, 'C', 7, (7.2, 6.4), [(6, 6), (8, 6)], balls={(6, 6): ('B',)} if net == 7 else {})])
    got[net] = (ok and apart(s), len({w[2] for w in s.way.values()}), s.way['B'][2] == s.way['C'][2])
check('4. a pad and a ball of its net that can use one place: one via, at the dearer of the ball\'s two; of two nets each its own', got == {7: (True, 1, True), 8: (True, 2, False)}, got)

S = side()
s, ok = settle([S], pads=[pad(S, 'C', 7, (4.6, 5.0), [(5, 5)]), pad(S, 'D', 7, (6.0, 6.0), [(7, 7), (5, 5)])])
check('4. ...a pad goes farther to a via of its net that stands than to a place where it wants one more', ok and apart(s) and s.way['D'][2] == s.way['C'][2] == 5 * 11 + 5, s.way)

# ---- 5: ties
S = side()
s, ok = settle([S], pads=[pad(S, 'C', 7, (3.0, 5.0), [(3, 6)], [('D', (4.5, 5.0))]), pad(S, 'D', 7, (4.5, 5.0), (), [('C', (3.0, 5.0))])])
hung = s.hang('C')
check('5. two pads of a net, one with no place of its own: one via, the other tied to it and put off with it', ok and apart(s) and s.way['D'][3] == 'C' and s.way['D'][2] is None and hung == ['D'],
      (s.way, hung))

# ---- 6: two tracks that cross on no point
S = side()
X = [pad(S, 'C', 7, (3.5, 3.5), [(5, 5), (1, 1)], layer='F'), pad(S, 'D', 8, (5.2, 3.4), [(3, 5), (8, 1)], layer='F')]
s, ok = settle([S], pads=X)
a, b = ((q.at, q.ways[s.way[q.key][6]][4]) for q in X)
first = [q.ways[0][4] for q in X]
check('6. the straight tracks of two nets\' pads on one layer do not cross, though they meet on no point, and one takes a farther place',
      ok and apart(s) and not OS.seg_near(*a, *b, BARS[0]) and OS.seg_near((3.5, 3.5), (5.0, 5.0), (5.2, 3.4), (3.0, 5.0), BARS[0]) and first == [(5.0, 5.0), (3.0, 5.0)], (a, b))

# ---- 7: the way on
S = side()
s, ok = settle([S], pads=[pad(S, 'C', 7, (5.0, 5.4), [(5, 5)]), way_on(S, 'on', 'C')])
w = s.way['on']
check('7. from a via of a net no pour joins a way goes on, out of the part', ok and apart(s) and w[4][-1][1] in S.edge and w[4][0][1] == 5 * 11 + 5, w)
got = []
for to in ((5.0, -20.0), (5.0, 30.0), (-20.0, 5.0)):
    S = side()
    s, ok = settle([S], pads=[pad(S, 'C', 7, (5.0, 5.4), [(5, 5)]), way_on(S, 'on', 'C', to=to)])
    got.append(ok and S.xy(s.way['on'][4][-1][1]))
check('7. ...by the side its net goes on to', got == [(5.0, 0.0), (5.0, 10.0), (0.0, 5.0)], got)
# (the via on the rim itself, just beyond which its pad stands: from there it is out at once, on whichever layer the rim is open)
for shut in ((), (0,), (1,)):
    S = side()
    O = way_on(S, 'on', 'C')
    O.run = {S: np.array(O.run[S], float)}
    for r in shut:
        O.run[S][r] = OS.SHUT
    s = OS.Search([S], [], {}, [], log=mute, pads=[pad(S, 'C', 7, (5.0, -0.4), [(5, 0)]), O])
    s.pen, s.cu = True, {}
    s.set_('C', (0.0, (), 5 * 11, None, None, None, 0))
    w = s.onward('on')
    check(f'7. ...a via on the rim: out from it at once{" on the layer left open" if shut else ""}', w is not None and not w[1] and [c for _r, c in w[4]] == [5 * 11] and w[4][0][0] not in shut
          and abs(w[0] - O.run[S][w[4][0][0]][int(np.flatnonzero(S.edge == 5 * 11)[0])]) < 1e-9, w)
S, T = side(), side('T', 5, 11, x0=16.0)
ring = [('L%d' % n, p, (2, 2 + 2 * n)) for n, p in enumerate(((4, 4), (6, 4), (4, 6), (6, 6)))]
ls, gap, _g = lanes(S, T, ring)
s = OS.Search([S, T], ls, gap, [l_.key for l_ in ls], log=mute, pads=[pad(S, 'C', 7, (5.0, 5.4), [(5, 5)]), way_on(S, 'on', 'C')])
s.pen, s.cu = True, {}
s.set_('C', s.pad('C'))
box = [(i, j) for i in range(3, 8) for j in range(3, 8) if i in (3, 7) or j in (3, 7)]
s.p['L0'], s.p['L1'] = 9.0, 4.0
for n, k in enumerate(('L0', 'L1')):          # (two lanes round it, one on each layer, no gap in either)
    tr = [(n, i * 11 + j) for i, j in box]
    s.set_(k, (0.0, ('FB'[n],) * 2, [([(0, 0)] + tr, None), ([(0, 0)], None)], (0.0, 0.0), (0, 0), {'on': ('FB'[n],), 'dive': 2.0, 'via': {}, 'thru': None}))
w = s.onward('on')
f = s.foes('on', w, s.copper('on', w))
check('7. ...walled in on every layer it puts off the lane that costs least', f == {'L1'} and abs(w[0] - (4.0 + 0.2 * (len(w[4]) - 2))) < 1e-9, (f, w[0], len(w[4])))
# (a ball with a pad of its net close by, left to a later step: its via's way out of the part is its own, asked and paid for with it. Ringed by lanes it puts off
# the one that costs least -- and goes flat instead where its own layer is open and that costs less)
got = {}
for name, flat, dear in (('left', None, 0.0), ('ringed', None, 4.0), ('ringed, flat dearer', 9.0, 4.0), ('ringed, flat cheaper', 5.0, 4.0)):
    S = side()
    none, zero = np.full(len(S.edge), OS.SHUT), (np.zeros(len(S.edge)), np.zeros(len(S.edge)))
    goal = OS.Goal('F', none if flat is None else np.full(len(S.edge), flat), zero, types.SimpleNamespace(under=0.0), lambda e: [(0.0, 0.0), (0.0, -1.0)], None, 2.0, [], left=np.full((2, len(S.edge)), 0.25))
    S.agents = [OS.Agent('H', 7, S, [], flat=True, start=[(5 * 11 + 5, 0.0, [], [])], serves=('H',), goal=goal, walk=np.arange(S.n) == 5 * 11 + 5)]
    T = side('T', 5, 11, x0=16.0)
    ls, gap, _g = lanes(S, T, ring)
    s = OS.Search([S, T], ls, gap, [l_.key for l_ in ls], log=mute)
    s.pen, s.cu = True, {}
    if dear:
        s.p['L0'], s.p['L1'] = 9.0, dear
        tr = [(1, i * 11 + j) for i, j in box]
        s.set_('L1', (0.0, ('B', 'B'), [([(0, 0)] + tr, None), ([(0, 0)], None)], (0.0, 0.0), (0, 0), {'on': ('B',), 'dive': 2.0, 'via': {}, 'thru': None}))
    w = s.other('H')
    # (0.2 a step, five steps to the edge, a via, two for the way round, a quarter from the edge on)
    got[name] = w[2], w[4][-1][0], bool(w[4][-1][1] in S.edge), w[5] is None, round(w[0], 6), sorted(s.foes('H', w, s.copper('H', w)))
    s.set_('H', w)
    got[name] += (abs(s.own('H') - (w[0] - (dear if got[name][5] else 0.0))) < 1e-9,)
on = 5 * 0.2 + 0.25 + 1.0 + 2.0
check('7. a ball left to a later step to join to its pad close by has its way out of the part from its via, and pays for who stands across it; dearer than flat, it goes flat',
      got == {'left': (5 * 11 + 5, 1, True, True, on, [], True), 'ringed': (5 * 11 + 5, 1, True, True, on + 4.0, ['L1'], True),
              'ringed, flat dearer': (5 * 11 + 5, 1, True, True, on + 4.0, ['L1'], True), 'ringed, flat cheaper': (None, 0, True, False, 6.0, [], True)}, got)
got = {}
for whole in (False, True):
    S = side(ni=21, nj=21)
    S.agents = [ball(S, 'B', 7, (10, 8), [(10, 7)])]
    s, ok = settle([S], pads=[pad(S, 'C', 7, (10.0, 10.4), [(10, 10)]), way_on(S, 'onC', 'C', whole=whole), way_on(S, 'onB', 'B', whole=whole)])
    laid = [w for w in (s.way['onC'], s.way['onB']) if w[4] is not None]
    got[whole] = (ok and apart(s), len(laid), sum(w[8] is None for w in laid))
    if whole:
        k = next(o for o in ('onC', 'onB') if s.way[o][4] is not None)
        other = {'onC': 'onB', 'onB': 'onC'}[k]
        check('7. ...a piece that is done because the rest hangs on it is put off with the way that holds them together', other in s.hang(k), (k, s.way))
check('7. a ball and a pad apart: joined, and one way out between them; none out where they are the whole net', got == {False: (True, 2, 1), True: (True, 1, 0)}, got)

S = side(ni=21, nj=21)
S.agents = [ball(S, k, 7, (10, j), [(10, j)]) for k, j in (('A', 5), ('B', 9), ('C', 13))]
s = OS.Search([S], [], {}, [], log=mute, pads=[way_on(S, 'on' + k, k, to=(10.0, 30.0)) for k in 'ABC'])
s.pen, s.cu = True, {}
for k in 'ABC':
    s.set_(k, s.other(k))
s.set_('onC', s.onward('onC'))          # (C's way on ends at B, B's at A, A's leads out -- and D, on C's via, asks for nothing more)
s.set_('onB', s.onward('onB'))
s.set_('onA', s.onward('onA'))
D = ball(S, 'D', 7, (10, 13), [(10, 13)])
s.others['D'], s.p['D'] = D, 1.0
s.parties[7].append('D')
s.others['onD'], s.p['onD'] = way_on(S, 'onD', 'D', to=(10.0, 30.0)), 1.0
s.ons[7].append('onD')
s.set_('D', s.other('D'))
s.set_('onD', s.onward('onD'))
got = [s.way['on' + k][8] for k in 'CBA'] + [s.way['onD'][4], sorted(s.way['onD'][6])]
check('7. a piece far down a chain hangs on every way on between it and the way out: the last of them put off, it asks again',
      got == ['B', 'A', None, None, ['D', 'onA', 'onB', 'onC']] and 'onD' in s.hang('onA'), got)

# ---- 8: a pad close outside a side face
class Round:
    """the way from edge point to edge point (one_sides.Passing's way and ask): out of the side face j = 0 close along it and round its corner, else straight on"""
    tells = True

    def __init__(self, S, T):
        self.p, self.q, self.far = [S.xy(int(c)) for c in S.edge], [T.xy(int(c)) for c in T.edge], S.xy((S.ni - 1) * S.nj)[0]

    def way(self, L, a, b, round_=False):
        p, q = self.p[a], self.q[b]
        return np.array([p, (p[0], -0.05), (self.far + 0.1, -0.05), q] if p[1] == 0 and p[0] < self.far else [p, q], float)

    def ask(self, L, a, b, asks=None, own=(None, True), second=None):
        return asks((), {}, (L, self.way(L, a, b), own)) if asks else 0.0, None


got = {}
for name, i in (('behind', 2), ('before', 8)):
    for hop in (False, True):
        S, T = side(), side('T', 5, 11, x0=16.0)
        ls, gap, g = lanes(S, T, [('L', (i, 1), (2, 3))], more=5.0)
        g.passing, g.bus = Round(S, T), 0
        pts = [S.xy(int(c)) for c in S.edge]
        t = (5.0, -2.0)
        run = np.array([0.5 * float(np.hypot(p[0] - t[0], p[1] - t[1])) if p[1] == 0 else OS.SHUT for p in pts])
        goal = OS.Goal('F', run, (g.oa, np.full(len(pts), -1e6)), g, lambda e, t=t, pts=pts: [pts[e], t], None, 0.0, [])
        S.agents = [OS.Agent('H', 7, S, [], flat=True, start=[(5 * 11 + 1, 0.0, [], [])], serves=('H',), goal=goal)] if hop else []
        s, ok = settle([S, T], ls, gap)
        w = s.way['L']
        got[name, hop] = (ok and apart(s), w[1][0], S.xy(int(S.edge[w[4][0]])))
check('8. a ball runs to its pad outside a side face: a lane that left there from farther back leaves on the near side of it, or on another layer',
      got['behind', False] == (True, 'F', (2.0, 0.0)) and got['behind', True][0] and (got['behind', True][1] != 'F' or got['behind', True][2][0] > 5), got)
check('8. ...one that leaves nearer the front goes as it did', got['before', True] == got['before', False] == (True, 'F', (8.0, 0.0)), got)

# (asked by itself: a lane that stands across it is put off, at its count; one nearer the front costs nothing)
got = {}
for name, i in (('behind', 2), ('before', 8)):
    S, T, U = side(), side('T', 5, 11, x0=16.0), side('U', y0=-8.0)
    ls, gap, g = lanes(S, T, [('L', (i, 1), (2, 3))], more=5.0)
    g.passing, g.bus = Round(S, T), 0
    pts = [S.xy(int(c)) for c in S.edge]
    run = np.array([0.5 * float(np.hypot(p[0] - 5.0, p[1] + 2.0)) if p == (5, 0) else OS.SHUT for p in pts])
    goal = OS.Goal('F', run, (g.oa, np.full(len(pts), -1e6)), g, lambda e, pts=pts: [pts[e], (5.0, -1.0), (5.0, -2.0)], None, 0.0, cast(U))
    S.agents = [OS.Agent('H', 7, S, [], flat=True, start=[(5 * 11 + 1, 0.0, [], [])], serves=('H',), goal=goal)]
    U.agents = [ball(U, 'X', 9, (5, 5), flat=True)]
    s = OS.Search([S, T, U], ls, gap, ['L'], log=mute)
    s.pen, s.cu = True, {}
    s.p['L'], s.p['X'] = 3.0, 5.0
    bare = s.other('H')[0]
    s.set_('L', s.lane('L'))
    w = s.other('H')
    across = s.in_way('H', w)
    row = [(0, i2 * 11 + 6) for i2 in range(1, 10)]     # (a party on the neighbouring part's lattice, across the way beyond the edge)
    s.set_('X', (0.0, row, None, None, row, None))
    w2 = s.other('H')
    got[name] = (round(w[0] - bare, 6), across, round(w2[0] - w[0], 6), s.in_way('H', w2) - {'L'})
check('8. ...a lane across it is put off at its count, one that is not costs it nothing; and so is who stands beyond the edge, on the next part\'s lattice',
      got == {'behind': (3.0, {'L'}, 5.0, {'X'}), 'before': (0.0, set(), 5.0, {'X'})}, got)

# (the same pad: no place of it in the bus's order says that a lane crosses it which passes on its far side as drawn, nor hides one that passes over it)
got = {}
for name, at in (('says so', (g.oa, np.full(len(pts), 1e6))), ('hides it', (g.oa, np.full(len(pts), -1e6)))):
    S, T = side(), side('T', 5, 11, x0=16.0)
    ls, gap, g = lanes(S, T, [('L', (8 if name == 'says so' else 2, 1), (2, 3))], more=5.0)
    g.passing, g.bus = Round(S, T), 0
    goal = OS.Goal('F', run, at if name == 'says so' else (np.zeros(len(pts)), np.zeros(len(pts))), g, lambda e, pts=pts: [pts[e], (5.0, -2.0)], None, 0.0, [])
    S.agents = [OS.Agent('H', 7, S, [], flat=True, start=[(5 * 11 + 1, 0.0, [], [])], serves=('H',), goal=goal)]
    s = OS.Search([S, T], ls, gap, ['L'], log=mute)
    s.pen, s.cu = True, {}
    s.set_('L', s.lane('L'))
    got[name] = s.in_way('H', s.other('H'))
check('8. ...it stands in no order: whether a lane crosses it is read off their two ways', got == {'says so': set(), 'hides it': {'L'}}, got)

# (by a via and on along the other layer to a via at the pad, where its own layer is walled or dearer: a lane on that layer across the way is put off at its
# count, one on its own layer costs it nothing; its copper beyond the edge is the track there, the via and the track at the pad)
got = {}
for name, own in (('walled', False), ('open', True), ('left', False)):
    for on in ('F', 'B'):
        S, T, U = side(), side('T', 5, 11, x0=16.0), side('U', y0=-20.0)
        ls, gap, g = lanes(S, T, [('L', (2, 1), (2, 3))], more=0.0)
        g.passing, g.bus, g.front = Round(S, T), 0, lambda lane, on=on: [{L: np.full(len(z.edge), 9.0 * (L != on)) for L in z.lay} for z in (S, T)]         # noqa: B023
        pts = [S.xy(int(c)) for c in S.edge]
        to = lambda t: np.array([0.5 * float(np.hypot(p[0] - t[0], p[1] - t[1])) if p[1] == 0 else OS.SHUT for p in pts])         # noqa: E731,B023
        end, zero = ([(5.0, -2.0), (6.0, -2.0)], (6.0, -2.0)), (np.zeros(len(pts)), np.zeros(len(pts)))
        goal = OS.Goal('F', to((5.0, -2.0)) if own else np.full(len(pts), OS.SHUT), zero, g, lambda e, L=None, pts=pts, end=end: [pts[e], (5.0, -2.0) if L is None else end[1]], end,
                       float(to(end[1]).min()) + (3.0 if name == 'left' else 20.0), cast(U), low={'B': (to(end[1]), zero)})
        S.agents = [OS.Agent('H', 7, S, [], flat=True, start=[(5 * 11 + 1, 0.0, [], [])], serves=('H',), goal=goal, walk=S.place(7))]
        s = OS.Search([S, T, U], ls, gap, ['L'], log=mute)
        s.pen, s.cu = True, {}
        s.p['L'] = 3.0 if name != 'left' else 6.0
        bare = s.other('H')
        s.set_('L', s.lane('L'))
        w = s.other('H')
        got[name, on] = s.way['L'][1][0], w[5] and w[5][2:], w[2] is not None, round(w[0] - bare[0], 6), sorted(s.in_way('H', w)), [L for L, *_r in s.loose('H', w)]
check('8. a ball whose own layer is walled goes by a via and on another layer to a via at the pad; the lane across it on that layer is put off, one on its own is not',
      got['walled', 'F'] == ('F', ('B',), True, 0.0, [], ['B', 'F']) and got['walled', 'B'] == ('B', ('B',), True, 3.0, ['L'], ['B', 'F']), got)
check('8. ...unless putting it off costs more than the two vias a way round it takes: a via here, one at the pad, the rest a later step\'s to find',
      got['left', 'F'][:3] == ('F', ('B',), True) and (got['left', 'B'][1:3], got['left', 'B'][4:]) == ((None, True), ([], ['F'])) and 0.0 < got['left', 'B'][3] <= 2.0, got)
check('8. ...and with its own layer open it goes flat, for nothing where the lane runs on the other', got['open', 'B'] == ('B', (), False, 0.0, [], ['F'])
      and 0.0 < got['open', 'F'][3] < 3.0 and got['open', 'F'][4] == [], got)

# (three balls of one net side by side whose nearest pad stands beyond the edge, each by a via and the one via at that pad: of one net, they are not in each
# other's way; with a strap between neighbours on offer the third hangs on one that runs there)
got = {}
for straps in (False, True):
    S, U = side(), side('U', y0=-8.0)
    end = ([(5.0, -2.0), (6.0, -2.0)], np.array([6.0, -2.0]))
    walk = lambda i: np.isin(np.arange(S.n), [i * 11 + 7])         # noqa: E731,B023
    for i, k in ((4, 'A'), (6, 'B'), (8, 'C')):
        ch = [(0.2, ((0, (i + d) * 11 + 5),), None, n) for d, n in ((-1, chr(ord(k) - 1)), (1, chr(ord(k) + 1))) if n in 'ABC'] if straps else []
        goal = OS.Goal('F', np.full(len(S.edge), OS.SHUT), None, types.SimpleNamespace(under=0.0), None, end, 1.5, cast(U))
        S.agents.append(OS.Agent(k, 7, S, ch, flat=False, start=[(i * 11 + 5, 0.0, [], [])], serves=(k,), goal=goal, walk=walk(i)))
    s = OS.Search([S, U], [], {}, [], log=mute)
    s.pen, s.cu = True, {}
    ok = s.turns(lim=30)
    got[straps] = ok, s.placings, sum(w[2] is not None for w in s.way.values()), {k: w[3] for k, w in s.way.items() if w[3] is not None}
    if not straps:
        owes = {k: round(s.owed(k, s.others[k].goal, True), 6) for k in 'ABC'}
check('8. three balls of a net by vias to one pad close by, all laid at the first asking', got[False] == (True, 3, 3, {}), got)
check('8. ...the via at that pad paid for once', owes == {'A': 1.5, 'B': round(1.5 - s.VIA, 6), 'C': round(1.5 - s.VIA, 6)}, owes)
check('8. ...with a strap to a neighbour on offer it hangs on one that runs there, no via more', got[True][0] and got[True][2] == 2 and len(got[True][3]) == 1, got)

# ---- 9: who is laid when, and what a pad weighs
S = side(ni=15, nj=15)
S.agents = [ball(S, 'B', 7, (4, 4), [(3, 3), (5, 5)]), ball(S, 'E', 9, (9, 9), [(8, 8), (10, 10)])]
P = [pad(S, 'C', 7, (5.4, 5.6), [(5, 5), (7, 5), (5, 7)], balls={(5, 5): ('B',)}), pad(S, 'D', 8, (9.0, 11.0), [(10, 10), (9, 12)])]
s = OS.Search([S], [], {}, [], log=mute, pads=P + [way_on(S, 'onC', 'C'), way_on(S, 'onB', 'B')])
s.rounds(1)
weigh = (s.p['C'], s.p['D'], s.p['B'], s.way.get('onC'))
placed = []
s.seen = lambda k, w, put, n: placed.append(k)
s.way, s.cu = dict.fromkeys(s.order), {}
S.Ht[:] = S.Hv[:] = 0
for x in (S.Ct, S.Pt, S.Ce, S.Pe, S.Cv, S.Pv, S.Cw, S.Pw, S.Nt, S.Nv):
    x[:] = 0
for x in (S.Ot, S.Ov, S.on, S.at_via, S.of_net, s.leans, s.lines):
    x.clear()
ok = s.turns(lim=200)
kinds = [s.rank(k) for k in placed]
check('9. in the rounds a pad weighs one part in as many ways as it has, a ball one, and no way on is laid', weigh == (1 / 3, 1 / 2, 1.0, None), weigh)
check('9. in the turns no pad is laid while a ball waits, no way on while a pad does; the ball whose place a pad took comes over to its via',
      ok and apart(s) and s.p['D'] == int(s.p['D']) and placed == ['B', 'E', 'C', 'B', 'D', 'onB', 'onC'] and kinds == [0, 0, 1, 0, 1, 2, 2] and s.way['B'][2] == s.way['C'][2], (ok, placed, s.way['B'], s.way['C']))

# ---- 10: a far place against a held one
got = {}
for name, far in (('near enough', (9, 6)), ('too far', (11, 3))):
    S = side(ni=16, nj=16)
    S.agents = [ball(S, 'E', 9, (6, 13), [(7, 12)])]
    s = OS.Search([S], [], {}, [], log=mute, pads=[pad(S, 'D', 8, (7.4, 9.5), [(7, 12), far])])
    s.rounds(0)
    s.pen, s.p = True, dict.fromkeys(s.order, 2.0)
    s.set_('E', s.ask('E'))
    w = s.ask('D')
    got[name] = divmod(w[2], S.nj), sorted(s.struck('D', s.others['D'].copper(w[6])))
check('10. a held place near by against a free one far off: the longer track where it costs less than putting the holder off',
      got == {'near enough': ((9, 6), []), 'too far': ((7, 12), ['E'])}, got)

# ---- 11: the pad that has to wait for its neighbour: A's one way of its own crosses the third's only way, B's does not
S = side(ni=16, nj=16)
s = OS.Search([S], [], {}, [], log=mute, pads=[pad(S, 'A', 8, (5.0, 8.0), [(8, 6)], ties=[('B', (5.0, 8.8))]),
                                               pad(S, 'B', 8, (5.0, 8.8), [(5, 14)], ties=[('A', (5.0, 8.0))]),
                                               pad(S, 'C', 9, (8.2, 7.9), [(4, 4)])])
placed = []
s.seen = lambda k, w, put, n: placed.append(k)
s.rounds(0)
ok = s.turns(lim=200)
check('11. ...it waits, the two stand on one via, and nobody is put off for ever', ok and apart(s) and len(placed) < 12 and s.way['A'][3] == 'B' and divmod(s.way['B'][2], S.nj) == (5, 14)
      and divmod(s.way['C'][2], S.nj) == (4, 4), (ok, len(placed), {k: s.way[k] and s.way[k][2:4] for k in s.order}))
s.off('A')
s.off('B')
w, on = s.ask('A'), dict(s.after)
w2 = s.ask('B')
check('11. ...asked while the other waits it has no way and says for whom it waits; the other, asked, waits for nobody', w is None and on == {'A': 'B'}
      and w2 is not None and s.after == on, (w, on, w2, s.after))


# ---- 12: a pad on a lane's own net
def hang(name, lane, at, layer, sees, sides, leg=0, end=0, net=100):
    """a pad of lane `lane`'s net at `at` that sees the points {side: [(i, j)]}"""
    ways, reach = [], {}
    for S in sides:
        reach[S] = np.full(S.n, OS.SHUT)
        for i, j in sees.get(S, ()):
            c = i * S.nj + j
            reach[S][c] = 0.2 * float(np.hypot(S.xy(c)[0] - at[0], S.xy(c)[1] - at[1]))
            ways.append((float(reach[S][c]), S, c, None, S.xy(c), ()))
    ways.sort(key=lambda t: (t[0], t[2]))
    return OS.Hang(name, net, ways, layer, at, cast(*sides), sides[end].pitch / 2, lane, leg, end, reach)


def hung(at, layer, sees, shut=(), pins=(('L', (3, 5), (2, 5)),), agents=(), pads=lambda S: ()):
    S, T = side(shut=shut), side('T', 5, 11, x0=16.0)
    P = hang('R', 'L', at, layer, {S: sees}, (S, T))
    ls, gap, _g = lanes(S, T, pins)
    S.agents = [a(S) for a in agents]
    s, ok = settle([S, T], ls, gap, [P, *pads(S)])
    return S, s, ok


every = [(i, j) for i in range(1, 10) for j in range(1, 10)]
S, s, ok = hung((7.0, 6.4), 'F', [q for q in every if q[1] != 6])
w = s.way['R']
check('12. a pad beside its lane on its layer hangs on the track: no via, the straight track alone', ok and apart(s) and w[2] is None and w[3] == 'L' and w[7] is None
      and s.others['R'].ways[w[6]][2] == 7 * 11 + 5 and w[8] == (S, 0, 7 * 11 + 5) and s.way['L'][2][0][1] is None, (ok, w))
whole = s.total()
check('12. ...the lane is asked for with the pad\'s track, and the whole counts it once', abs(whole - s.own('L') - 0.28) < 1e-9 and abs(s.way['L'][0] - whole) < 1e-9, (whole, s.way['L'][0], s.own('L')))
near = [(7, 8), (7, 9), (6, 9), (8, 9), (6, 8), (8, 8)]
S, s, ok = hung((7.0, 8.9), 'F', near)
w = s.way['R']
check('12. ...where the straight track sees too little of it, on along the lattice', ok and apart(s) and w[7] is not None and w[7][1][0] == (0, 7 * 11 + 8) and w[7][1][-1][1] % 11 == 5
      and abs(s.own('R') - (0.2 * 0.9 + 0.6)) < 1e-9, (ok, w, s.own('R')))
# (its way is read off the prices it was found at: its lane, taken off while it asks, stands again by then, and its price in the side's own table with it)
s.pen = True
s.off('R')
read, back = [], S.back
S.back = lambda seeds, D, r, T, E, c: (read.append((np.shares_memory(E[0], S.Pe), np.shares_memory(E[1], S.Pt))), back(seeds, D, r, T, E, c))[1]
again_ = s.ask('R')
S.back = back
check('12. ...its way read off the prices it was found at, not off the table its lane is laid back on', read == [(False, False)] and again_[7] == w[7], (read, again_))
S, s, ok = hung((7.0, 6.4), 'B', every)
w = s.way['R']
vias = [e[1] for e in s.way['L'][2]]
check('12. the pad on another layer, the lane flat: one via between them and no more', ok and apart(s) and (vias[0] is not None) + (w[2] is not None) == 1, (ok, w, vias))
# (the lane has to change its layer: a wall on its own all round where it starts)
wall = {(0, i * 11 + j) for i in range(1, 6) for j in range(1, 10) if i in (1, 5) or j in (1, 9)}
S, s, ok = hung((3.0, 7.7), 'B', every, shut=wall)
w, v = s.way['R'], s.way['L'][2][0][1]
check('12. a lane that needs a via anyway brings it to the pad', ok and apart(s) and w[2] is None and divmod(v, 11) == (3, 8), (ok, w, v and divmod(v, 11)))
# (its lane put off: it falls with it; while the lane waits it waits, and for whom is said)
s.pen = True
for k in (*s.hang('L'), 'L'):
    s.off(k)
check('12. ...put off with its lane, it waits for it', s.way['R'] is None and s.ask('R') is None and s.after == {'R': 'L'}, (s.way['R'], s.after))
s.set_('L', s.ask('L'))
w = s.ask('R')
s.set_('R', w)
c0 = [[a.copy() for a in (q.Ct, q.Cv, q.Pt, q.Pv, q.Nt, q.Nv)] for q in s.sides]
s.off('R')
s.ask('R')
s.set_('R', w)
check('12. ...asked again it leaves the copper that stands as it was', s.hang('L') == ['R'] and all((a == b).all() for q, c in zip(s.sides, c0) for a, b in zip((q.Ct, q.Cv, q.Pt, q.Pv, q.Nt, q.Nv), c)))
# (a pad left on a way dearer than one that is free now -- whoever stood there has gone --: again finds it, and so does better, its lane staying where it is)
for name in ('again', 'better'):
    S, s, ok = hung((7.0, 6.4), 'F', every)
    s.settle()
    x0, P = s.total(), s.others['R']
    s.off('R')
    far_ = next(i for i, v in enumerate(P.ways) if v[2] == 9 * 11 + 9)
    s.set_('R', (9.0, (), None, 'L', None, None, far_, (S, [(0, 9 * 11 + 9), (0, 9 * 11 + 8), (0, 9 * 11 + 7), (0, 9 * 11 + 6), (0, 9 * 11 + 5)]), (S, 0, 9 * 11 + 5)))
    was, on = s.total(), s.way['L'][2]
    getattr(s, name)()
    check(f'12. {name}: a pad on a poor way has the good one again', ok and was > x0 + 0.5 and abs(s.total() - x0) < 1e-6 and s.way['L'][2] == on, (x0, was, s.total(), s.way['R']))
# (a pad past the rim, seen from one point of it alone: the lane, or the pad's track, comes to that point)
S, s, ok = hung((7.0, 10.4), 'F', [(7, 10)])
check('12. a pad that sees a point of the rim alone', ok and apart(s) and s.others['R'].ways[s.way['R'][6]][2] == 7 * 11 + 10 and abs(s.total() - s.way['L'][0]) < 1e-9
      and abs(s.own('R') - 0.2 * 0.4) < 1e-9, (ok, s.way['R'], s.total(), s.way['L'][0]))
# (what it costs to come from a pad: on its own layer its track, on the other a via of its own more, on along the lattice from a point of the rim too; and what stands
# at the first point is paid)
S, T = side(), side('T', 5, 11, x0=16.0)
P = hang('R', 'L', (7.0, 5.5), 'B', {S: [(7, 5), (4, 10)]}, (S, T))
ls, gap, _g = lanes(S, T, (('L', (3, 5), (2, 5)),))
s = OS.Search([S, T], ls, gap, ['L'], log=mute, pads=[P])
free = s.from_pad(P, S, *s.maps(S))
pt = lambda i, j: i * 11 + j            # noqa: E731
check('12. from the pad to a point', np.allclose([free[1, pt(7, 5)], free[1, pt(8, 5)], free[0, pt(7, 5)], free[0, pt(7, 3)]], [0.1, 0.3, 1.1, 1.5]), free[:, pt(7, 5)])
near_ = float(P.reach[S][pt(4, 10)])
check('12. ...from the rim inwards', abs(free[1, pt(4, 9)] - min(near_ + 0.2, 0.1 + 0.2 * 7)) < 1e-9 and S.undone()[OS.WAYS.index((0, -1)), 1, 4, 10] == 0.2, (free[1, pt(4, 9)], near_))
s.cu, s.pres = {}, 2.0
S.lay_on('X', S.shadows([(1, pt(7, 5))], None, 9)[0][1], 1, 3.0)
full = s.from_pad(P, S, *s.maps(S))
check('12. ...and who stands where its track ends is paid', abs(full[1, pt(7, 5)] - free[1, pt(7, 5)] - 6.0) < 1e-9, (full[1, pt(7, 5)], free[1, pt(7, 5)]))


# (a lane laid by hand: its pins' layer to a via, on by the other; and a pair, two such side by side)
class Two(OS.Lane):
    __slots__, legs = ('leg',), 2


def by_hand(S, T, legs, pad_):
    ls = [(OS.Lane if len(legs) == 1 else Two)('L', 100, [(S, [(legs[0][0][0][1], 0.0, [], [])], np.zeros(S.n)), (T, [], np.zeros(T.n))], 1)]
    if len(legs) == 2:
        ls[0].leg = OS.Lane('M', 101, [(S, [(legs[1][0][0][1], 0.0, [], [])], np.zeros(S.n)), (T, [], np.zeros(T.n))], 2)
    s = OS.Search([S, T], ls, {'L': type('G', (), {'bus': 0, 'room': None, 'passing': None, 'place': lambda self, *_a: []})()}, ['L'], log=mute, pads=[pad_])
    s.pen, s.cu = True, {}
    end = lambda n: (legs[n], ([(1, pt(2, 5))], None))          # noqa: E731
    s.set_('L', (0.0, ('B', 'B'), end(0), None, (0, 0), {'thru': None, 'via': {}, 'on': ('B',), 'leg': (end(1),) if len(legs) == 2 else None}))
    return s


def leg(j, i1, i2):
    """out of its pin at (1, j) to a via at (i1, j), and on to (i2, j) on the other layer"""
    return [(0, pt(i, j)) for i in range(1, i1 + 1)] + [(1, pt(i, j)) for i in range(i1, i2 + 1)], pt(i1, j)


got = {}
for name, i1 in (('beside the lane\'s via', 5), ('farther on', 3)):
    # (the pad's own layer is shut round the one point it sees: a via of its own there, or nothing)
    S, T = side(shut={(0, pt(*q)) for q in ((5, 5), (7, 5), (6, 4), (6, 6))} if i1 == 3 else {(0, pt(*q)) for q in ((7, 5), (6, 4), (6, 6))}), side('T', 5, 11, x0=16.0)
    S.go[1, 0, 6, 5] = S.go[0, 0, 5, 5] = OS.SHUT
    s = by_hand(S, T, [leg(5, i1, 9)], hang('R', 'L', (6.0, 5.3), 'F', {S: [(6, 5)]}, (S, T)))
    w = s.ask('R')
    got[name] = w and (w[2], w[7])
check('12. a via of its own on its lane\'s track, none nearer the lane\'s than two holes may stand', got == {'beside the lane\'s via': None, 'farther on': (pt(6, 5), None)}, got)
S, T = side(), side('T', 5, 11, x0=16.0)
s = by_hand(S, T, [leg(4, 5, 9), leg(6, 5, 9)], hang('R', 'L', (3.0, 1.0), 'F', {S: [(3, 1)]}, (S, T), leg=1, net=101))
was = [a.copy() for q in s.sides for a in (q.Ct, q.Cv, q.Pt, q.Pv)]
w = s.ask('R')
s.set_('R', w)
check('12. a pad on a pair\'s second leg comes to that leg, round the other\'s copper', w[8][2] % 11 == 6 and not s.other_leg('L', 101, s.cu['R'][0]) and len(w[7][1]) > 6, w)
s.off('R')
check('12. ...and leaves the pair\'s copper as it stands', all((a == b).all() for a, b in zip(was, [a for q in s.sides for a in (q.Ct, q.Cv, q.Pt, q.Pv)])))
S, T = side(), side('T', 5, 11, x0=16.0)
s = by_hand(S, T, [leg(4, 5, 9), leg(6, 5, 9)], hang('R', 'L', (3.0, 1.0), 'F', {S: [(3, 6)]}, (S, T), leg=1, net=101))
check('12. ...where its one straight track crosses the other leg there is no way', s.ask('R') is None, s.ask('R'))

# (its own track on the lattice stands in others' way as theirs in its; it falls when its lane's copper is no more where it hangs; from a point of the rim its way is
# counted as it was found)
S, T = side(), side('T', 5, 11, x0=16.0)
s = by_hand(S, T, [leg(5, 9, 9)], hang('R', 'L', (4.0, 10.4), 'F', {S: [(4, 10)]}, (S, T)))
w = s.ask('R')
s.set_('R', w)
check('12. from a point of the rim in to its lane', [q for _r, q in w[7][1]] == [pt(4, j) for j in range(10, 4, -1)] and abs(s.own('R') - (0.2 * 0.4 + 0.2 * 5)) < 1e-9, (w, s.own('R')))
s.others['E'] = ball(S, 'E', 9, (4, 7), [(4, 7)])
s.p['E'] = 1.0
s.set_('E', (1.0, (), pt(4, 7), None, None))
check('12. ...a via on that way is in its way', 'E' in s.foes('R', w, s.cu['R'][0]), s.foes('R', w, s.cu['R'][0]))
s.off('E')
# (a pad's straight track between the lattice's points, its own via off to the side: found by its shadow alone)
s.others['Q'], s.p['Q'] = pad(S, 'Q', 8, (2.0, 7.5), [(6, 7)], layer='F'), 1.0
s.set_('Q', (2.0, (), pt(6, 7), None, None, None, 0))
check('12. ...and so is a pad\'s straight track across it', 'Q' in s.foes('R', w, s.cu['R'][0]) and 'Q' not in s.struck('R', s.cu['R'][0]), (s.foes('R', w, s.cu['R'][0]), s.struck('R', s.cu['R'][0])))
s.off('Q')
at_lane, w0 = s.adrift('R'), s.way['L']
s.leans.clear()
s.off('L')
gone = s.adrift('R')
s.set_('L', (0.0, w0[1], (leg(5, 3, 9), w0[2][1]), *w0[3:]))
check('12. ...it is adrift once its lane is gone, or runs there on another layer', not at_lane and gone and s.adrift('R'), (at_lane, gone))

# (while all share, a pad is taken off before its lane is asked; and a lane that finds a better way keeps the one it has where its pad cannot follow)
S, T = side(), side('T', 5, 11, x0=16.0)
ls, gap, _g = lanes(S, T, (('L', (3, 5), (2, 5)),))
s = OS.Search([S, T], ls, gap, ['L'], log=mute, pads=[hang('R', 'L', (7.0, 6.4), 'F', {S: every}, (S, T))])
seen_, lane_ = [], s.lane
s.lane = lambda k: (seen_.append(s.way.get('R') is not None), lane_(k))[1]
foes_ = s.foes
s.foes = lambda k, w, cu: {'?'} if len(seen_) < 4 else foes_(k, w, cu)         # (the rounds go on as if somebody shared)
s.rounds(6)
s.foes = foes_
check('12. ...in the rounds the pad is off when its lane is asked', len(seen_) >= 4 and not any(seen_), seen_)
s.settle()
s.off('R')
s.off('L')
poor = [(0, pt(3, 5)), (0, pt(3, 4)), (0, pt(3, 3)), (0, pt(3, 2))] + [(0, pt(i, 2)) for i in range(4, 11)]
good = s.ask('L')
s.set_('L', (9.0, good[1], ((poor, None), good[2][1]), good[3], (int(np.flatnonzero(S.edge == pt(10, 2))[0]), good[4][1]), good[5]))
s.set_('R', s.ask('R'))
was, hung_ = s.way['L'], s.hung
s.hung = lambda k: None if s.way['L'] is not was else hung_(k)
s.again()
check('12. ...a lane whose pad cannot follow stays where it is', s.way['L'] is was and s.way['R'] is not None, (s.way['L'][2][0][0], s.way['R']))
far_ = next(i for i, v in enumerate(s.others['R'].ways) if v[2] == pt(9, 9))
s.hung = lambda k: (0.5, (), pt(9, 9), 'L', None, None, far_, (S, [(0, pt(9, j)) for j in (9, 8, 7, 6, 5, 4)]), (S, 0, pt(9, 4))) if s.way['L'] is not was else hung_(k)
s.again()
check('12. ...nor one whose pad would follow for more than it saves', s.way['L'] is was, (s.way['L'][2][0][0], s.way['R']))
s.hung = hung_
s.again()
check('12. ...and moves with it where it can', s.way['L'] is not was and s.way['R'] is not None and apart(s), s.way['L'][2][0][0])
# (another party's via in its straight way to the lane: it goes round by another point, and the two stand)
S, s, ok = hung((7.0, 8.9), 'F', every, agents=[lambda S: ball(S, 'B', 9, (7, 7), [(7, 7)])])
check('12. another net\'s via between it and the lane: round it, both laid', ok and apart(s) and not s.struck('R', s.others['R'].copper(s.way['R'][6], False)), (ok, s.way['R']))


# ---- 12b: a pad that stands elsewhere
def away(S, T, to, lane='L', net=100, end=0, leg=0):
    reach, low = {}, min(0.2 * float(np.hypot(s.xy(int(c))[0] - to[0], s.xy(int(c))[1] - to[1])) for s in (S, T) for c in s.edge)
    for s in (S, T):
        reach[s] = np.full((s.nl, s.n), OS.SHUT)
        for c in s.edge:
            reach[s][:, c] = 0.2 * float(np.hypot(s.xy(int(c))[0] - to[0], s.xy(int(c))[1] - to[1])) - low
    return OS.Out('O', net, reach, cast(S, T), S.pitch / 2, lane, leg, end)


got = {}
for name, to, shut in (('across', (7.0, 40.0), ()), ('ahead', (13.0, 5.0), ()), ('walled', (7.0, 40.0), {(0, i * 11 + 8) for i in range(1, 10)})):
    S, T = side(shut=shut), side('T', 5, 11, x0=16.0)
    ls, gap, _g = lanes(S, T, (('L', (3, 5), (2, 5)),))
    s, ok = settle([S, T], ls, gap, [away(S, T, to)])
    w, x = s.way['O'], s.total() - s.own('L')
    got[name] = ok and apart(s) and abs(s.way['L'][0] - s.total()) < 1e-6 and w[2] is None and not s.drawn('O', w) and x >= 0.0, round(x, 6)
check('12b. the lane is asked for with its way out, and the whole counts it once; past its own end it costs nothing',
      all(v[0] for v in got.values()) and got['ahead'][1] == 0.0, got)
got = {}
for name, to, shut in (('across', (7.0, 40.0), ()), ('ahead', (40.0, 5.0), ()), ('walled', (7.0, 40.0), {(0, i * 11 + 8) for i in range(1, 10)})):
    S, T = side(shut=shut), side('T', 5, 11, x0=1600.0)
    s = by_hand(S, T, [leg(5, 9, 9)], away(S, T, to))
    w = s.ask('O')
    s.set_('O', w)
    got[name] = w[7][1][0], w[8][1:], len(w[7][1]) - 1, abs(s.own('O') - w[0]) < 1e-9
check('12b. out by the side the pad is on, on the lane\'s layer; ahead of its end straight on; walled in there, from its via on another layer',
      got == {'across': ((0, pt(7, 10)), (0, pt(7, 5)), 5, True), 'ahead': ((0, pt(10, 5)), (0, pt(9, 5)), 1, True), 'walled': ((1, pt(9, 10)), (1, pt(9, 5)), 5, True)}, got)
s.off('O')
s.off('L')
check('12b. ...it waits for its lane', s.ask('O') is None and s.after == {'O': 'L'}, s.after)
S, T = side(), side('T', 5, 11, x0=16.0)
s = by_hand(S, T, [leg(4, 5, 9), leg(6, 5, 9)], away(S, T, (3.0, -40.0), leg=1, net=101))
w = s.ask('O')
s.set_('O', w)
check('12b. of a pair\'s second leg, away on the first one\'s side: not through the first one\'s copper', not s.other_leg('L', 101, s.cu['O'][0]) and w[0] < OS.NONE, w)

S, T = side(), side('T', 5, 11, x0=16.0)
s = by_hand(S, T, [([(0, pt(i, j)) for i in range(1, 10)], None) for j in (4, 6)], away(S, T, (1.0, -2.0), leg=1, net=101))
S.whose[pt(1, 4)], S.whose[pt(1, 6)] = 1, 2             # (each leg's ball its own)
w0 = s.way['L']
s.off('L')
s.p['L'] = 0.1
s.set_('L', w0)
w = s.ask('O')
check('12b. ...at no price: round it, by a side farther from the pad', w[0] < OS.NONE and all(c % 11 > 5 for _r, c in w[7][1]), w)


# ---- 13: reach_by against a queue over (row, point, who is joined)
def by_steps(S, c0, T, V, P):
    import heapq
    best, q, full = {}, [(0.0, 0, c0, 0)], (1 << len(P)) - 1
    while q:
        x, r, c, m = heapq.heappop(q)
        if (r, c, m) in best or x >= OS.NONE:
            continue
        best[r, c, m] = x
        i, j = divmod(c, S.nj)
        for k, (a, b) in enumerate(OS.WAYS):
            if S.go[k, r, i, j] < OS.NONE:
                heapq.heappush(q, (x + S.go[k, r, i, j] + T[r, (i + a) * S.nj + j + b], r, (i + a) * S.nj + j + b, m))
        for n in range(len(P)):
            if not m >> n & 1:
                heapq.heappush(q, (x + P[n][r, c], r, c, m | 1 << n))
        if r == 0 and 0 < i < S.ni - 1 and 0 < j < S.nj - 1:
            for m2 in range(full + 1):          # (its via: whoever joins there does so on any layer)
                if m2 & m == m:
                    y = x + V[c] + sum(P[n][:, c].min() for n in range(len(P)) if m2 >> n & 1 and not m >> n & 1)
                    for r2 in range(1, S.nl):
                        heapq.heappush(q, (y, r2, c, m2))
    return best


rng, wrong, back = np.random.default_rng(5), 0, 0
for n in range(40):
    S = side(ni=8, nj=9, layers=('F', 'B', 'C'), shut={(int(r), int(c)) for r, c in zip(rng.integers(0, 3, 40), rng.integers(0, 72, 40))})
    T, V = np.round(rng.random((3, 72)) * (rng.random((3, 72)) < 0.4), 2), np.where(rng.random(72) < 0.5, np.round(1 + rng.random(72), 2), OS.SHUT)
    P = [np.where(rng.random((3, 72)) < 0.15, np.round(2 * rng.random((3, 72)), 2), OS.SHUT) for _ in range(1 + n % 3)]
    c0 = 3 * 9 + 4
    best = by_steps(S, c0, T, V, P)
    D, by = S.reach_by([(c0, 0.0, [], [])], T, V, None, P)
    for r in range(3):
        for c in range(72):
            x = best.get((r, c, (1 << len(P)) - 1), OS.SHUT)
            wrong += abs(min(x, OS.NONE) - min(D[r, c], OS.NONE)) > 1e-6
            if x < OS.NONE and c % 7 == n % 7:
                pts, v = S.trace_by([(c0, 0.0, [], [])], by, T, V, r, c)
                y = (V[v] if v is not None else 0.0)
                for (r1, c1), (r2, c2) in zip(pts, pts[1:]):
                    y += 0.0 if r1 != r2 else S.go[OS.WAYS.index((c2 // 9 - c1 // 9, c2 % 9 - c1 % 9)), r1, c1 // 9, c1 % 9] + T[r2, c2]
                on = set(pts) | ({(q, v) for q in range(3)} if v is not None else set())
                y += sum(min(Q[r1, c1] for r1, c1 in on) for Q in P)
                back += pts[-1] != (r, c) or abs(y - x) > 1e-5
check('13. a way with the pads that hang on it: the cheapest there is', wrong == 0, wrong)
check('13. ...traced back to the price found', back == 0, back)


def walker(S, net, at, places, straight=()):
    """a pad at `at` that walks: from the four points round it to a via on `places`"""
    n = np.array([S.xy(c) for c in range(S.n)])
    d = 0.5 * np.hypot(*(n - at).T)
    end = np.full(S.n, OS.SHUT)
    end[[i * S.nj + j for i, j in places]] = 0.0
    w = [(float(d[i * S.nj + j]), S, i * S.nj + j, None, (float(i), float(j)), ()) for i, j in straight]
    return OS.Pad('C', net, w, 'B', at, cast(S), S.pitch / 2, on={S: (np.where(d < 0.5, d, OS.SHUT), end, d)})


# (a wall across the pads' layers from side to side but at one end: the via's place behind it)
WALL = {(1, 5 * 11 + j) for j in range(9)}
S = side(shut=WALL)
s, ok = settle([S], pads=[walker(S, 7, (3.5, 4.5), [(8, 4)])])
w = s.way['C']
pts = w[7][1]
check('14. a pad with no straight way walks to the via round the wall', ok and w[2] == 8 * 11 + 4 and pts[-1] == (1, w[2]) and not {q for q in pts} & WALL and any(c % 11 >= 9 for _r, c in pts), w)
near = 0.5 * float(np.hypot(0.5, 0.5))
check('14. ...for its first piece, its steps and its via, and the whole counts that', abs(s.own('C') - w[0]) < 1e-9 and w[0] > 1.0 + near, (w[0], s.own('C'), len(pts)))
S = side()
s, ok = settle([S], pads=[walker(S, 7, (3.5, 4.5), [(8, 4)], [(8, 4)])])
check('14. nothing in between: its straight track, no walk', ok and len(s.way['C']) == 7 and s.way['C'][2] == 8 * 11 + 4, s.way['C'])
# (another net's via on its short way round: one of the two gives way, and nobody stands in anybody's)
for free in ([(5, 9)], [(5, 9), (2, 2)]):
    S = side(shut=WALL)
    B = ball(S, 'b', 9, None, free)
    S.agents = [B]
    s, ok = settle([S], pads=[walker(S, 7, (3.5, 4.5), [(8, 4)])])
    if len(free) == 1:
        # (its one place is the gap's middle: the walk has the last column beside it, or none)
        check('14. the gap held by a via with no other place: it does not stand there', not ok or apart(s), (ok, s.way))
    else:
        check('14. ...by one that has another: both are laid, neither in the other\'s way', ok and apart(s) and s.way['b'][2] == 2 * 11 + 2 and s.way['C'][2] == 8 * 11 + 4, (ok, s.way))

# (a ball's track on the balls' layer over the one near place, held five times over: the via there pays that, once, or stands elsewhere)
for places, held in (([(8, 4)], False), ([(8, 4)], True), ([(8, 4), (1, 1)], False), ([(8, 4), (1, 1)], True)):
    S = side()
    S.agents = [ball(S, 'b', 9, (8, 2), flat=True)]
    s = OS.Search([S], [], {}, [], log=mute, pads=[walker(S, 7, (3.5, 4.5), places)])
    s.pen, s.cu = True, {}
    line = [(0, 8 * 11 + j) for j in range(2, 11)]
    s.p['b'] = 5.0
    if held:
        s.set_('b', (0.0, line[1:], None, None, line, None))
    w = s.pad('C')
    if len(places) == 1:
        free_ = w if not held else free_
        check("14. a track over its via's place on the balls' layer, the pad come there on its own: " + ('in its price, once' if held else 'none there, none paid'),
              w[2] == 8 * 11 + 4 and abs(w[0] - free_[0] - 5.0 * held) < 1e-9 and s.foes('C', w, s.copper('C', w)) == ({'b'} if held else set()), (w[0], free_[0]))
    else:
        check('14. ...with another place a little farther: ' + ('there' if held else 'the near one'), w[2] == (1 * 11 + 1 if held else 8 * 11 + 4) and not s.foes('C', w, s.copper('C', w)), w)
# (...and so for a pad on a lane's own net that comes to a via of its own on the far face)
S, T = side(layers=('F', 'B', 'C')), side('T', 5, 11, x0=16.0, layers=('F', 'B', 'C'))
S.agents = [ball(S, 'b', 9, (8, 2), flat=True)]
P = hang('R', 'L', (8.0, 4.4), 'B', {S: [(8, 4)]}, (S, T))
ls, gap, _g = lanes(S, T, [('L', (3, 5), (2, 5))])
s = OS.Search([S, T], ls, gap, ['L'], log=mute, pads=[P])
s.pen, s.cu = True, {}
x_ = []
for held in (False, True):
    if held:
        s.p['b'] = 5.0
        s.set_('b', (0.0, line[1:], None, None, line, None))
    x_.append(s.from_pad(P, S, *s.maps(S, ls[0].num, None))[:, 8 * 11 + 4])
check("14. ...a pad on a lane's own net alike: nothing more on its own layer, that via's price on the third", abs(x_[1][1] - x_[0][1]) < 1e-9 and abs(x_[1][2] - x_[0][2] - 5.0) < 1e-9, x_)


# ---- 15: a net no pour joins, tied together
def tied(at, to=None, shut=(), whole=False, pads=(), others=(), places=None):
    """balls of net 7 at `at`, its next pad at `to` (mm), laid as one Tie; `pads` [(name, (x, y), its places)] of other parts, their ways on by it"""
    S = side(shut=shut, places=places)
    t = OS.Tie(S, np.array([0.0 if to is None else 0.2 * float(np.hypot(S.xy(int(c))[0] - to[0], S.xy(int(c))[1] - to[1])) for c in S.edge]), whole, 0.2)
    for name, q in zip('ABDEG', at):
        S.agents.append(ball(S, name, 7, q, flat=True))
        S.agents[-1].tie = t
    S.agents += [o(S) for o in others]
    its = [pad(S, name, 7, q, places) for name, q, places in pads]
    for name, _q, _places in pads:
        its.append(way_on(S, 'on' + name, name, whole=whole, to=to))
        its[-1].tie = {S: t}
    s = OS.Search([S], [], {}, [], log=mute, pads=its)
    s.pen, s.cu = True, {}
    return s, s.turns(lim=100)


roots = lambda s: {k for k, w in s.way.items() if k[:2] != 'on' and s.others[k].side.name == 'S' and w[3] is None}      # noqa: E731
even = lambda s: all(abs(s.own(k) - s.way[k][0]) < 1e-9 for k in s.way)         # noqa: E731
s, ok = tied([(3, 5), (7, 5)], to=(5.0, -6.0))
check('15. two balls: one goes out, the other ends on its bare pad, no via between them', ok and apart(s) and roots(s) == {'A'} and s.way['B'][2] is None and s.way['B'][4][-1] == (0, 3 * 11 + 5), s.way)
check('15. ...the first pays the way on, the second its steps', abs(s.own('A') - 5 * 0.2 - 0.2 * float(np.hypot(2, 6))) < 1e-9 and abs(s.own('B') - 4 * 0.2) < 1e-9 and even(s), (s.own('A'), s.own('B')))
s.off('A')
check('15. ...with the first gone the other hangs on nothing', s.adrift('B'), s.way)
s, ok = tied([(3, 5), (5, 5), (7, 5)], to=(5.0, -6.0))
check('15. three in a line: each to the next', ok and apart(s) and [s.way[k][3] for k in 'ABD'] == [None, 'A', 'B'] and s.way['D'][0] < 0.4 + 1e-9, s.way)
s, ok = tied([(3, 5), (7, 5)], whole=True)
check('15. no pad elsewhere: none goes out, one stands for nothing', ok and s.way['A'][0] == 0.0 and s.way['A'][4] == [(0, 3 * 11 + 5)] and s.way['B'][3] == 'A' and even(s), s.way)
s, ok = tied([(3, 5), (7, 5)], to=(5.0, -6.0), shut={(r, 5 * 11 + j) for r in (0, 1) for j in range(11)})
check('15. no way to each other: the second goes out too, and pays the join it leaves, two vias and its length', ok and roots(s) == {'A', 'B'} and even(s)
      and abs(s.own('B') - (5 * 0.2 + 0.2 * float(np.hypot(2, 6)) + 2 * s.VIA + 0.2 * float(np.hypot(4, 0 + 5)))) < 1e-9, (s.own('B'), s.way))
mid = {(r, 5 * 11 + j) for r in (0, 1) for j in range(11)}
s, ok = tied([(3, 5), (7, 5)], whole=True, shut=mid)
check('15. ...no pad elsewhere and no way to each other: the join is left to the later steps, and each ball has a via they can go on from', ok and apart(s) and roots(s) == {'A', 'B'}
      and all(s.way[k][2] is not None for k in 'AB'), s.way)
s, ok = tied([(3, 5)], whole=True, shut=mid, pads=[('C', (7.0, 7.0), [(7, 7), (8, 8)])])
check('15. ...nor a ball bare whose net\'s one pad stands beyond', ok and apart(s) and s.way['C'][2] is not None and s.way['onC'][4] is not None and s.way['A'][3] is None and s.way['A'][2] is not None, s.way)
s, ok = tied([(3, 5)], whole=True, shut=mid, pads=[('C', (7.0, 7.0), [(7, 7), (8, 8)])], places=[7 * 11 + 7, 8 * 11 + 8, 3 * 11])
check('15. ...on the edge of its side where none fits further in', ok and apart(s) and s.way['A'][2] == 3 * 11 and s.way['A'][4][-1] == (1, 3 * 11) and abs(s.own('A') - 5 * 0.2 - s.VIA) < 1e-9, s.way)
s, ok = tied([(3, 5)], whole=True, pads=[('C', (6.0, 7.0), [(6, 7), (7, 8)])])
check('15. ...and with a way between them the ball has none: the pad\'s one', ok and apart(s) and s.way['A'][2] is None and s.way['C'][2] is not None and (s.way['onC'][8] == 'A') != (s.way['A'][3] in ('C', 'onC')), s.way)
s, ok = tied([(3, 5)], to=(5.0, -6.0), pads=[('C', (6.0, 7.0), [(6, 7), (7, 8)])])
check('15. a pad of another part: its via, and from there on to the ball', ok and apart(s) and s.way['C'][2] is not None and s.way['A'][2] is None and even(s)
      and (s.way['onC'][8] == 'A') != (s.way['A'][3] in ('C', 'onC')), s.way)
# (two pads on one via took each other for the rest of the net, and the ball beside them stayed bare, joined to nothing)
bare = (0, 3 * 11 + 5)
for to in (None, (5.0, -6.0)):
    s, ok = tied([(3, 5)], whole=to is None, to=to, pads=[('C', (6.0, 7.4), [(6, 7)]), ('F', (6.4, 7.0), [(6, 7)])])
    on_ = [k for k in ('onC', 'onF') if s.way[k][4] and s.way[k][4][-1] == bare]
    check(f'15. two pads that share one via: one way on from it for both, to the ball{" of a net with a pad elsewhere" if to else ""}', ok and apart(s) and s.way['C'][2] == s.way['F'][2] is not None
          and (len(on_) == 1) != (s.way['A'][3] is not None) and all(s.way[k][4] is None or k in on_ for k in ('onC', 'onF') if on_), s.way)

# (the first rounds lay each party again by itself: the pad's via moves to its other place, and the ball that ended on it keeps its way)
s, ok = tied([(3, 5)], to=(5.0, -6.0), pads=[('C', (6.0, 7.0), [(6, 7), (7, 8)])])
at = s.way['C'][2]
way = s.others['C'].ways
i = next(i for i, w in enumerate(way) if w[2] is not None and w[2] != at)
s.off('onC')
s.off('A')
s.set_('A', (0.0, [], None, 'C', [(0, 3 * 11 + 5), (0, at)], None, ()))
s.off('C')
s.set_('C', (way[i][0], (), way[i][2], None, None, None, i))
stale = s.adrift('A')
ok = s.turns(lim=100)
check('16. a ball whose neighbour\'s via moved away from under it is laid again, not kept on copper that is not there', stale and ok and not any(s.adrift(k) for k in s.way) and apart(s)
      and (s.way['A'][2] is not None or s.meets_at(s.others['A'].side, s.way['A'][3], s.way['A'][4][-1])), (stale, ok, s.way))

# ---- 17: balls the lanes of a lay before shut in where they went out on their own layer
s, ok = tied([(3, 5), (7, 5)], to=(5.0, -6.0))
before, told = s.way['A'], s.handed_on()
s, _ok = tied([(3, 5), (7, 5)], to=(5.0, -6.0))
s.others['A'].flat = s.others['B'].flat = False
s.better = lambda only=None: None
ok2 = s.go_on(told)
out = [s.way[k] for k in roots(s)]
check('17. a ball that is to have a via of its own does not keep its way out on its own layer: the search that goes on lays it again, with a via, the other on its copper',
      ok and before[2] is None and before[3] is None and ok2 and len(out) == 1 and out[0][2] is not None and apart(s), (before, s.way))
s, ok = tied([(3, 5), (7, 5)], to=(5.0, -6.0))
told, was = s.handed_on(), {k: w[4] for k, w in s.way.items()}
s, _ok = tied([(3, 5), (7, 5)], to=(5.0, -6.0))
s.better = lambda only=None: None
check('17. ...with none named every way is kept', s.go_on(told) and {k: w[4] for k, w in s.way.items()} == was, (was, s.way))

# ---- 18: a fight that comes to nothing
def fight(tired=None):
    S, said = side(), []
    S.agents = [ball(S, 'X', 8, (5, 4), [(5, 5)]), ball(S, 'Y', 9, (5, 6), [(5, 5)])]
    s = OS.Search([S], [], {}, [], log=lambda t, **_k: said.append(t), pads=[pad(S, 'C', 7, (2.0, 2.2), [(2, 2)]), way_on(S, 'on', 'C')])
    s.TIRED, s.LEAST = tired or s.TIRED, 0
    return s, s.rounds() or s.turns(), said


s, ok, said = fight()
n = [int(t.split('after ')[1].split()[0]) for t in said if 'set aside' in t]
check('18. two balls with one place between them: one of them has it, the other is set aside after four times as many placings as there are parties, and the way on that waited has its turn',
      not ok and s.way.get('on') is not None and len(s.left) == 1 and s.left[0] in ('X', 'Y') and n and 16 <= n[0] <= 24 and s.placings <= n[0] + 2, (ok, s.left, n, s.placings, s.way.get('on')))
s, ok, said = fight(tired=99)
S, said = side(), []
S.agents = [ball(S, 'X', 8, (5, 4), [(5, 5)]), ball(S, 'Y', 9, (5, 6), [(5, 5)])]
two = OS.Search([S], [], {}, [], log=lambda t, **_k: said.append(t))
two.LEAST = 0
check('18. ...nor is anybody set aside where no other waits for its turn', not two.rounds() and not two.turns() and not [t for t in said if 'set aside' in t], said)
check('18. ...where the two fight on, it is never asked (the path under test)', not ok and s.way.get('on') is None and s.placings >= 40, (s.way, s.placings))

# ---- 19: one without a way in the field before
def once_more(places, told=None):
    S, said = side(), []
    S.agents = [ball(S, 'X', 8, (5, 4), [(5, 5)]), ball(S, 'Y', 9, (5, 6), [(5, 5)]), ball(S, 'Z', 7, (2, 2), places)]
    s = OS.Search([S], [], {}, [], log=lambda t, **_k: said.append(t))
    s.LEAST, s.better = 0, lambda only=None: None
    return s, s.run(told), said


s, ok, _said = once_more([(2, 3), (3, 2)])
told = s.handed_on()
s2, ok2, said = once_more([(3, 2)], told)
check('19. two balls with one place between them, and a third whose place is ruled out since: that one is laid again, the field is not', not ok and not ok2 and len(s2.left) == 1 and s2.left[0] in 'XY' and s2.way['Z'] is not None
      and any('no more than in the field before' in t for t in said) and not any('laid whole' in t or 'round 0' in t for t in said), (ok2, s2.left, said))
s3, ok3, said = once_more([], told)
check('19. ...where one more is left without a way, it is laid whole as ever', not ok3 and any('laid whole' in t for t in said), (s3.left, said))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
