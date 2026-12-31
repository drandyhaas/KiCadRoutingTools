#!/usr/bin/env python3
"""A differential pair as one party of the one search (awx/one_pairs.py).

  python3 tests/test_622_one_pairs.py

1. where the other leg stands beside a place on the rim: on its face, the fewest steps that keep the legs apart; and the hand: the side of
   the way P has N on, leaving and arriving alike for a pair that runs straight through; on a lattice whose lines do not stand evenly too the
   legs are as near each other as its lines let them be;
2. with nobody there the pair leaves either part by two neighbouring places on one face and one layer, its hand the same at both, and what
   it says it pays is what its way costs;
3. its two legs do not stand in one another's shadow: where each by itself would take the one way there is, one goes round;
4. ...and where there is room for one alone, the pair has no way there;
5. two parts that hold its balls the other way round: a change of sides costs the pair's dive, twice a lane's, and in a short gap there is
   none: the legs go round one another at an end;
6. its copper is one piece: put off once, both legs gone; who crosses both legs owes it one count; and it stands on both nets;
7. in the queue: a pair between two lanes at both parts is laid across neither;
8. in a passage between things that stand it takes the room of its two tracks;
9. deep in an array its two legs walk side by side to the rim, round a corner too: every step one of the lattice's, never nearer than they
   may stand, the price what the steps cost; by itself a leg runs only from its ball to the other's side, and that has its price;
10. a pad of its second leg's net is served by that leg's via, and its copper is in the way of the first leg alone.
11. side by side the two keep their hand: every way they are given, to every place and by either hand, crosses itself nowhere past
   the balls it starts from;
12. a leg that stands while the other is asked again keeps its very way, its via with it, whatever else would cost the same; it goes on from any
    point of that way but one in the middle of a long first step out of its ball;
13. a lattice whose steps are longer than two legs may stand and be a pair (balls a millimetre apart, fine tracks): the pair has its way there all
    the same, at a price: what it walks so is walked by each leg alone, and past the rim they come together over as much again; the farther apart,
    the dearer; and where the steps are short enough it pays nothing;
14. the answers held for one end of a pair are bounded: one dropped is asked again, and says the same;
15. ...and each is kept packed, a small part of the tables it was worked out in: by it every way is traced back as by those, and nothing is worked out a
    second time; those tables stand for the next question, which says the same whatever is left in them;
16. what a pair would pay with nobody there is walked on the bare lattices once a search, however often it is asked; asked again when an end has become dearer
    it says what a search says that never asked before;
17. another net's track runs out between its two balls, past the last pads to just short of the lattice's outermost line: no two places beside each other are free
    before that line, and there is nothing past it. One leg goes along that line to the other, as far as it has to and at a leg's own price; a lane never does,
    nor a pair that finds a place beside each other before it: that one has the ways every lane has, and its search is the one it was.
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
import one_pairs as OP  # noqa: E402
import one_search as OS  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


NEXT = ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))


def side(name, ni, nj, layers, x0=0.0, shut=(), h=0.4):
    """a lattice of steps of `h` mm, a track's shadow on its own points and via's on the next ones too; `shut` {(row, c)}"""
    n, nl = ni * nj, len(layers)
    go = np.full((4, nl, ni, nj), OS.SHUT)
    for k, (a, b) in enumerate(OS.WAYS):
        for r in range(nl):
            for c in range(n):
                i, j = divmod(c, nj)
                if 0 < i < ni - 1 and 0 < j < nj - 1 and (r, (i + a) * nj + j + b) not in shut:
                    go[k, r, i, j] = 0.05
    ok = np.zeros(n, bool)
    for c in range(n):
        i, j = divmod(c, nj)
        ok[c] = 0 < i < ni - 1 and 0 < j < nj - 1
    edge = [i * nj + j for i in range(ni) for j in range(nj) if i in (0, ni - 1) or j in (0, nj - 1)]
    S = OS.Side(name, ni, nj, lambda c: (x0 + h * (c // nj), h * (c % nj)), layers, layers, go, edge, np.zeros(n, np.int32),
                [[[(0, 0)]]] * nl, [[list(NEXT)] for r in range(nl)], [list(NEXT)], lambda net: ok)
    # (along the outermost line, for a leg of a pair)
    S.go_apart, rim = go.copy(), set(edge)
    for k, (a, b) in enumerate(OS.WAYS):
        for r in range(nl):
            for c in edge:
                i, j = divmod(c, nj)
                if 0 <= i + a < ni and 0 <= j + b < nj and (i + a) * nj + j + b in rim and (r, (i + a) * nj + j + b) not in shut:
                    S.go_apart[k, r, i, j] = 0.05
    return S


def face(s, c):
    i, j = divmod(int(c), s.nj)
    return 'W' if i == 0 else 'E' if i == s.ni - 1 else 'S' if j == 0 else 'N'


OUT = {'W': (-1, 0), 'E': (1, 0), 'S': (0, -1), 'N': (0, 1)}


def hand(d, p, n, arriving):
    d = (-d[0], -d[1]) if arriving else d
    c = d[0] * (p[1] - n[1]) - d[1] * (p[0] - n[0])
    return 0 if abs(c) < 1e-9 else 1 if c > 0 else -1


def walk(s, e, apart=0.23, most=0.59, single=0.01):
    xy, f = [s.xy(int(c)) for c in s.edge], [face(s, c) for c in s.edge]
    return OP.Walk(s, apart, most, single, lambda i, j: hand(OUT[f[i]], xy[i], xy[j], e == 1) if f[i] == f[j] else 0, arriving=e == 1)


def bus(pins, ni=12, nj=16, names=('F', 'B', 'I1'), shutA=(), shutB=(), short=False, singles=(), single=0.01, h=0.4, most=0.59):
    """two parts side by side, a pair with its balls at pins = ((P, N) at A, (P, N) at B) (i, j), and single lanes [(at A, at B)]"""
    A, B = side('A', ni, nj, names, shut=shutA, h=h), side('B', ni, nj, names, x0=h * ni + 2.0, shut=shutB, h=h)
    end = lambda s, q: (s, [(q[0] * s.nj + q[1], 0.0, [], [])], np.zeros(s.n))      # noqa: E731
    P, N = [end(A, pins[0][0]), end(B, pins[1][0])], [end(A, pins[0][1]), end(B, pins[1][1])]
    lanes = [OP.Pair('D_N', 1, P, 1, OP.Leg('D_P', 2, N, 2), [walk(A, 0, single=single, most=most), walk(B, 1, single=single, most=most)], 2.07)]
    lanes += [OS.Lane(f'L{k}', 3 + k, [end(A, a), end(B, b)], 3 + k) for k, (a, b) in enumerate(singles)]
    xa, xb = [A.xy(int(c)) for c in A.edge], [B.xy(int(c)) for c in B.edge]
    run = np.array([[0.05 * float(np.hypot(p[0] - q[0], p[1] - q[1])) for q in xb] for p in xa])
    zero = lambda lane: [{L: np.zeros(len(s.edge)) for L in names} for s in (A, B)]       # noqa: E731
    g = OS.Gap(A, B, {L: run for L in names}, zero, np.array([p[1] for p in xa], float), {L: np.array([p[1] for p in xb], float) for L in names}, short=short)
    Q = OS.Search([A, B], lanes, {q.key: g for q in lanes}, [q.key for q in lanes], log=lambda *a, **k: None)
    Q.cu = {}
    return Q, A, B


# ---- 1
A = side('A', 12, 16, ('F', 'B'))
nb = walk(A, 0)
w = [k for k, c in enumerate(A.edge) if face(A, c) == 'W' and A.xy(int(c))[1] > 2.0][0]
xy = lambda k: A.xy(int(A.edge[k]))         # noqa: E731
got = {h: [xy(nb.rim[h][1][w])] if nb.rim[h][0][w] >= 0 else [] for h in (1, -1)}
check('1. one neighbour on either side of it, a step off, on its own face', all(len(v) == 1 and v[0][0] == xy(w)[0] and abs(abs(v[0][1] - xy(w)[1]) - 0.4) < 1e-9 for v in got.values())
      and got[1][0] != got[-1][0], (xy(w), got))
# (leaving east with N below P, arriving at a west face with N below P: straight through, the same hand)
check('1. the hand is the same for a pair that runs straight through, the other for one that does not', hand((1, 0), (0, 1), (0, 0), False) == hand((-1, 0), (9, 1), (9, 0), True) == 1
      and hand((1, 0), (0, 1), (0, 0), False) == -hand((-1, 0), (9, 0), (9, 1), True))
# (a line a hair either side of every line of balls, 0.5 mm apart: the first step of the lattice is a hair)
at = np.array(sorted(x for k in range(6) for x in (0.5 * k - 0.02, 0.5 * k, 0.5 * k + 0.02, 0.5 * k + 0.25)))
U = side('U', len(at), len(at), ('F', 'B'))
U.xy = lambda c: (at[c // U.nj], at[c % U.nj])       # noqa: E731
nb = walk(U, 0)
legs = [(U.xy(int(U.edge[k])), U.xy(int(U.edge[j]))) for q, js in nb.rim.values() for k, j in enumerate(js) if j >= 0]
far = sorted({round(float(np.hypot(p[0] - q[0], p[1] - q[1])), 3) for p, q in legs})
check('1. lines that do not stand evenly: beside each other the legs are 0.23 mm apart or a hair more, never five times that', far and far[0] >= 0.23 - 1e-9 and far[-1] <= 0.27 + 1e-9, far)
check('1. ...and where the lines beside it stand too near for the two they do not walk so', all(nb.fit[q].any() and not nb.fit[q].all() for q in range(4)), [f.mean() for f in nb.fit])


def ends(Q, w):
    A, B = Q.gap_of['D_N'].A, Q.gap_of['D_N'].B
    leg, places, hs = w[5]['leg'][:3]
    return [(s.xy(int(s.edge[a])), s.xy(int(s.edge[b]))) for s, a, b in zip((A, B), w[4], places)], hs, leg


# ---- 2
Q, A, B = bus((((5, 8), (5, 6)), ((6, 8), (6, 6))))
w = Q.ask('D_N')
at, hs, leg = ends(Q, w)
Q.set_('D_N', w)
check('2. it leaves either part by two neighbouring places on one layer, the hand the same at both', all(abs(np.hypot(p[0] - q[0], p[1] - q[1]) - 0.4) < 1e-9 for p, q in at) and hs[0] == hs[1]
      and w[1][0] == w[1][1] and all(l_[0][-1][0] == e_[0][-1][0] for l_, e_ in zip(leg, w[2])), (at, hs, w[1]))
check('2. ...and its price is what its way costs', abs(w[0] - Q.own('D_N')) < 1e-6 and abs(Q.alone('D_N') - w[0]) < 1e-6, (w[0], Q.own('D_N'), Q.alone('D_N')))

# ---- 3, 4: at A one corridor of `wide` points leads east out of a closed room, both balls in it, on the only layer there is
for wide, there in ((2, True), (1, False)):
    ni, nj = 12, 16
    keep = {(i, j) for i in range(2, 7) for j in range(5, 12)} | {(i, 8 + k) for i in range(7, ni) for k in range(wide)}
    shut = {(r, i * nj + j) for r in range(3) for i in range(ni) for j in range(nj) if (i, j) not in keep or r > 0}
    Q, A, B = bus((((3, 8), (5, 8)), ((6, 8), (6, 6))), shutA=shut)
    w = Q.ask('D_N')
    if there:
        cu = Q.legs_copper('D_N', w)
        tr = [{(r, c) for r, c in t} for s, (t, v, _n, _sh) in cu if s is A]
        check('3. two balls in line before a way of two tracks: the legs leave side by side, one round the other', len(tr) == 2 and tr[0] and tr[1] and not tr[0] & tr[1], [len(t) for t in tr])
    else:
        check('4. a way of one track is no pair\'s', w is None, w)

# ---- 5: B holds the balls the other way round
for short in (False, True):
    Q, A, B = bus((((5, 8), (5, 6)), ((6, 6), (6, 8))), short=short)
    w = Q.ask('D_N')
    at, hs, leg = ends(Q, w)
    Q.set_('D_N', w)
    g = Q.gap_of['D_N']
    crossed = hs[0] != hs[1]
    check('5. the balls the other way round at the other part: ' + ('no change of sides in a short gap, the legs go round one another at an end' if short
          else 'a change of sides costs the pair\'s dive, or the legs go round one another'), abs(w[0] - Q.own('D_N')) < 1e-6 and not (short and crossed)
          and (not crossed or w[5]['dive'] in tuple(2 * d for d in g.dive)), (w[0], Q.own('D_N'), hs, w[5]['dive']))
F, D = [np.full((s.nl, s.n), OS.SHUT) for s in (A, B)], None
F[0][:, A.edge], F[1][:, B.edge] = 0.0, 0.0
g = bus((((5, 8), (5, 6)), ((6, 6), (6, 8))))[0].gap_of['D_N']
P = Q.lanes['D_N']
x, y = g.choose(P, F[0], F[1], {})[0], g.choose(P, F[0], F[1], {}, cross=True)[0]
check('5. ...a change of sides is a dive of the pair: twice a lane\'s cheapest by its ends', abs(y - x - 2 * min(g.dive[:2])) < 1e-6 or abs(y - x - 2 * g.dive[0]) < 1e-6, (x, y, g.dive))

asked = []
g.free = lambda lane, flat: asked.append((lane.legs, flat)) or np.ones((len(A.edge), len(B.edge)), bool)        # noqa: E731
g.choose(P, F[0], F[1], {})
g.choose(OS.Lane('L', 9, [], 9), F[0], F[1], {})
check('5. ...its place for a change is asked as of a lane with a via at both ends, a lane\'s by its own', {f for n, f in asked if n == 2} == {(False, False)} and (True, True) in {f for n, f in asked if n == 1}, asked)

# (the second leg's own two places without a way between them, the first's as they were: no way for the pair, it comes out elsewhere)
Q, A, B = bus((((5, 8), (5, 6)), ((6, 8), (6, 6))))
g = Q.gap_of['D_N']
was = Q.ask('D_N')
i, j = was[5]['leg'][1]
for L in g.run:
    g.run[L] = g.run[L].copy()
    g.run[L][i, j] = OS.SHUT
now = Q.ask('D_N')
check('5. a pair whose second leg has no way between its own two places comes out by others', was[4] != (i, j) and now is not None and now[5]['leg'][1] != (i, j) and now[0] >= was[0] - 1e-9, (was[4], (i, j), now and now[5]['leg'][1]))
Q.set_('D_N', now)
check('5. ...and pays for both legs\' ways', abs(Q.own('D_N') - now[0]) < 1e-6, (Q.own('D_N'), now[0]))

# (...and what each leg's way meets on a third part's lattice is asked of both: here the second leg's place is taken there, at a price)
class Third:
    asked = []

    def ask(self, L, p, q, asks=None, own=(None, True), second=None):
        self.asked.append((L, p, q, second))
        return (30.0 if second == dear else 0.0), None

    def way(self, *_a):
        return None


Q, A, B = bus((((5, 8), (5, 6)), ((6, 8), (6, 6))))
was = Q.ask('D_N')
dear = tuple(int(v) for v in was[5]['leg'][1])
Q.gap_of['D_N'].passing = Third()
now = Q.ask('D_N')
check('5. what stands on a third part in the second leg\'s way counts: asked by its own two places, and gone round', dear in {t[3] for t in Third.asked} and now[5]['leg'][1] != dear and now[0] < was[0] + 30.0,
      (dear, Third.asked[:3], now[5]['leg'][1]))

# ---- 6
Q, A, B = bus((((5, 8), (5, 6)), ((6, 8), (6, 6))), singles=(((5, 2), (6, 2)),))
Q.pen = True
w = Q.ask('D_N')
Q.p['D_N'] = 7.0
Q.set_('D_N', w)
# (a lane that runs north between the balls and the rim, across both legs: what each step of it into the pair's shadow owes)
r, i = A.row[w[1][0]], next(i for i in range(A.ni - 2, 0, -1) if all(any(q // A.nj == i for _r, q in t) for s, (t, _v, _n, _sh) in Q.cu['D_N'][0] if s is A and t))
north = OS.WAYS.index((0, 1))
owes = sum(float(A.Pe[north][r * A.n + i * A.nj + j]) for j in range(2, A.nj - 1))
nets = {n for s, (t, v, n, _sh) in Q.cu['D_N'][0] if t or v is not None}
check('6. a lane across both its legs owes the pair one count', abs(owes - 7.0) < 1e-6, (owes, r, i))
stood = float(A.Pt.sum())
Q.off('D_N')
check('6. put off, both legs are gone, and it stood on both nets', stood > 0 and not A.Pt.any() and not A.Ce.any() and not B.Ct.any() and nets == {1, 2}, (stood, nets))

# ---- 7
Q, A, B = bus((((5, 9), (5, 7)), ((6, 9), (6, 7))), singles=(((5, 4), (6, 4)), ((5, 12), (6, 12)), ((4, 5), (7, 5)), ((4, 11), (7, 11))))
ok = Q.run()
check('7. a pair between lanes: everybody laid, nobody out of order on one layer, nobody in another\'s way', ok and all(Q.way[k] is not None for k in Q.lanes) and not Q.crossed()
      and not any(Q.foes(k, Q.way[k], Q.cu[k][0]) or Q.in_way(k, Q.way[k]) for k in Q.lanes), (ok, Q.crossed()))

# ---- 8
import types  # noqa: E402

there = lambda *g: ('F', 0, 0, 0, 0, {'mid': ('F', False, 0.0, (), {('F', i): 0.0 for i in g})})        # noqa: E731
L = lambda k, wide: types.SimpleNamespace(key=k, width=wide)          # noqa: E731
fake = types.SimpleNamespace(lanes={'a': L('a', 1.0), 'b': L('b', 1.0), 'P': L('P', 2.07), 'Q': L('Q', 2.07)}, way={'a': there(1), 'b': there(1), 'P': None, 'Q': there(2)}, p={'a': 1.0, 'b': 5.0, 'Q': 2.0}, _through=None, strips=False)
fake.through, fake.too_many, fake.lanes_laid = lambda: OS.Search.through(fake), lambda *a: OS.Search.too_many(fake, *a), lambda: [(k, w) for k, w in fake.way.items() if w is not None]
full = lambda room, who, g=1: OS.Search.full(fake, {('F', g): room}, who)          # noqa: E731
check('8. a pair in a passage is as wide as it is: with two lanes there it needs room for 4.07, and puts off as many as make it', full(4.1, 'P') == set() and full(4.0, 'P') == {'a'} and full(2.5, 'P') == {'a', 'b'}
      and full(3.0, 'a', 2) == {'Q'} and full(3.1, 'a', 2) == set(), (full(4.1, 'P'), full(4.0, 'P'), full(2.5, 'P'), full(3.0, 'a', 2)))

# ---- 9: both balls ten steps in, and at A everything shut but a lane two tracks wide that turns a corner
def dist(p, a, b):
    (x, y), (x0, y0), (x1, y1) = p, a, b
    d = (x1 - x0) ** 2 + (y1 - y0) ** 2
    t = max(0.0, min(1.0, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / d)) if d else 0.0
    return float(np.hypot(x - x0 - t * (x1 - x0), y - y0 - t * (y1 - y0)))


def apart(s, a, b):
    """how near two ways (points of one layer) come to one another"""
    A_, B_ = [s.xy(c) for c in a], [s.xy(c) for c in b]
    return min(min(dist(p, u, v) for p in X for u, v in zip(Y, Y[1:])) for X, Y in ((A_, B_), (B_, A_)))


ni, nj = 20, 20
keep = {(i, j) for i in range(2, 5) for j in range(2, 6)} | {(i, j) for i in range(2, 13) for j in (3, 4)} | {(i, j) for i in (11, 12) for j in range(3, 16)} | {(i, j) for i in range(11, ni) for j in (14, 15)}
shut = {(r, i * nj + j) for r in range(3) for i in range(ni) for j in range(nj) if (i, j) not in keep or r > 0}
Q, A, B = bus((((2, 3), (2, 4)), ((15, 9), (15, 8))), ni=ni, nj=nj, shutA=shut)
w = Q.ask('D_N')
legs = [[c for _r, c in w[2][0][0]], [c for _r, c in w[5]['leg'][0][0][0]]]
steps = all(abs(a // nj - b // nj) + abs(a % nj - b % nj) == 1 for x in legs for a, b in zip(x, x[1:]))
own = [sum(float(A.go[OS.WAYS.index((b // nj - a // nj, b % nj - a % nj)), 0, a // nj, a % nj]) for a, b in zip(x, x[1:])) for x in legs]
Q.set_('D_N', w)
check('9. round two corners side by side, every step one of the lattice\'s, never nearer than they may stand', steps and len(legs[0]) > 20 and apart(A, *legs) > 0.4 - 1e-9, (steps, [len(x) for x in legs], apart(A, *legs)))
check('9. ...the price what the steps cost, and next to nothing of it for a leg by itself', abs(w[0] - Q.own('D_N')) < 1e-6 and w[5]['leg'][3] < 0.05 and max(len(x) for x in legs) * 0.05 > max(own) - 1e-9, (w[0], Q.own('D_N'), w[5]['leg'][3], own))
# (a wall behind the balls with two ways of one track, straight on, and one of two tracks further up)
keep = {(i, j) for i in range(1, 7) for j in range(1, 19)} | {(i, j) for i in range(7, 14) for j in (4, 6, 15, 16)} | {(i, j) for i in range(14, ni) for j in range(1, 19)}
shut, up = {(r, i * nj + j) for r in range(3) for i in range(ni) for j in range(nj) if (i, j) not in keep or r > 0}, []
for single in (0.0, 1.0):
    Q, A, B = bus((((6, 4), (6, 6)), ((15, 6), (15, 7))), ni=ni, nj=nj, shutA=shut, single=single)
    w = Q.ask('D_N')
    up.append([{c % nj for _r, c in e[0][0] if c // nj == 10} for e in (w[2], w[5]['leg'][0])])
check('9. ...a leg by itself has its price: free, each takes the straight way of one track; dear, they go round by the way for two', up == [[{4}, {6}], [{15}, {16}]] or up == [[{4}, {6}], [{16}, {15}]], up)

# ---- 10
Q, A, B = bus((((5, 8), (5, 6)), ((6, 8), (6, 6))), shutA={(0, c) for c in range(12 * 16)} - {(0, 5 * 16 + 8), (0, 5 * 16 + 6)})
w = Q.ask('D_N')
Q.set_('D_N', w)
(vP, vN), cu = (w[2][0][1], w[5]['leg'][0][0][1]), Q.cu['D_N'][0]
check('10. the via of either leg is known by that leg\'s own net', vP is not None and vN is not None and Q.vias(A, vN, 2) == ['D_N'] and Q.vias(A, vP, 1) == ['D_N'] and not Q.vias(A, vN, 1) and not Q.vias(A, vP, 2), (vP, vN))
at = lambda v, n: [(A, ([], v, n, None))]       # noqa: E731
sh = lambda v: [(A, ({(0, v)}, v, 0, (np.array([v]), np.array([v]))))]          # noqa: E731
check('10. ...a pad of the second leg\'s net on that leg\'s copper is no foe of the pair, on the first leg\'s it is', not Q.other_leg('D_N', 2, sh(vN)) and Q.other_leg('D_N', 2, sh(vP)) and Q.other_leg('D_N', 1, sh(vN)))

# ---- 11: an empty part, the balls one step apart: N on P's left, and every way out by either hand
Q, A, B = bus((((7, 7), (7, 8)), ((5, 7), (5, 8))), ni=15, nj=15, single=1.0)
P, W = Q.lanes['D_N'], Q.lanes['D_N'].walk[0]
one, two = (Q.asked_end(L.ends[0], L, L.net, W) for L in (P, P.leg))
told, near, n = W.settle(one, two, 0), [], 0
how = OP.packed(0, (), told, None)
for h, (q, js) in W.rim.items():
    for i, c in enumerate(W.edge):
        if q[i] < 0 or told[h][0][q[i]][0][divmod(int(c), A.nj)] >= OS.NONE:
            continue
        p1, p2, _far = W.back(how, h, int(q[i]), int(c))
        n += 1
        # (over the very ball a leg starts from: `together` sees that; and two that stand beside each other on the outermost line first have no stretch together)
        near.append((min((float(np.hypot(*np.subtract(A.xy(a), A.xy(b)))) for a in p1[1:] for b in p2[1:]), default=9.0), h, A.xy(int(c))))
check(f'11. of {n} ways out, by either hand, none that comes nearer itself than the two may stand', n > 60 and min(near)[0] > 0.4 - 1e-9, min(near))
check('11. ...both hands among them, to the same places', len({h for _d, h, _c in near}) == 2 and len({c for _d, h, c in near if h > 0} & {c for _d, h, c in near if h < 0}) > 20, len(near))

# ---- 12: P by a via one, two or three steps from its ball, as cheap each
got = []
for k in range(4):
    pts = [(0, (7 + t) * 15 + 7) for t in range(k + 1)] + [(1, (7 + t) * 15 + 7) for t in range(k, 5)]
    held = Q.held_to(A, one, pts, pts[k][1], 1)
    told = W.settle(held, two, 1)
    e = min((float(told[1][0][q][0][divmod(int(c), 15)]), i) for i, (c, q) in enumerate(zip(W.edge, W.rim[1][0])) if q >= 0)[1]
    (way, via), _n = Q.both(A, W, held, two, OP.packed(1, (), told, None), 1, e, 1)[0]
    got.append((via, way[:k + 2] == pts[:k + 2]))
check('12. the leg that stands goes on from its own via', got == [((7 + k) * 15 + 7, True) for k in range(4)], got)

# (...and one whose first step out of its ball is a long one, on the diagonal over a point open to any track: from its end on, never from the middle of it)
Q, A, B = bus((((7, 7), (7, 6)), ((5, 7), (5, 8))), ni=15, nj=15)
P, W = Q.lanes['D_N'], Q.lanes['D_N'].walk[0]
one, two = (Q.asked_end(L.ends[0], L, L.net, W) for L in (P, P.leg))
ball, over, to = 7 * 15 + 7, 8 * 15 + 6, 9 * 15 + 5
start = [(ball, 0.0, [], []), (to, 0.1, [ball, over], [over])]
long_ = Q.led(A, W, [start, *one[1:4]])
pts = [(0, ball), (0, over), (0, to), (0, to + 15), (0, to + 30)]
held = Q.held_to(A, long_, pts, None, 0)
told = W.settle(held, two, 0)
ways, odd, how = 0, [], OP.packed(0, (), told, None)
for h, (q, _js) in W.rim.items():
    for i, c in enumerate(W.edge):
        if q[i] < 0 or told[h][0][q[i]][0][divmod(int(c), 15)] >= OS.NONE:
            continue
        way = Q.both(A, W, held, two, how, 0, i, h)[0][0][0]
        ways += 1
        try:
            Q.walked(A, way, start)
        except ValueError:
            odd.append(way[:4])
check(f'12. ...a long first step is the leg\'s whole or not at all: each of {ways} ways on from there has its price', ways > 20 and not odd, (len(odd), odd[:1]))

# ---- 13: the balls by the rims, and (deep) ten steps in
near_, deep = (((10, 8), (10, 6)), ((1, 8), (1, 6))), (((2, 8), (2, 7)), ((9, 8), (9, 7)))
for what, pins in (('by the rims', near_), ('deep in both parts', deep)):
    got = {}
    for h_, most in ((0.5, 0.45), (0.5, 0.59), (0.7, 0.45)):
        Q, A, B = bus(pins, h=h_, most=most, single=0.3)
        w = got[h_, most] = Q.ask('D_N')
        if w is not None:
            Q.set_('D_N', w)
            check(f'13. {what}, steps of {h_} mm, {most} apart at most: its price is what its way costs', abs(w[0] - Q.own('D_N')) < 1e-6, (w[0], Q.own('D_N')))
    far, close, farther = got[0.5, 0.45], got[0.5, 0.59], got[0.7, 0.45]
    check(f'13. {what}: steps longer than a pair\'s legs may stand apart, and it has its way all the same', far is not None and farther is not None)
    if far is not None and farther is not None:
        more, rim = far[0] - close[0], 2 * 0.3 * (0.5 - 0.23)
        check(f'13. {what}: it pays for coming together past either rim, and for what it walks too far apart', rim - 1e-6 <= more <= rim + 0.3 * 0.5 * 2 * 20 and far[5]['leg'][3] > close[5]['leg'][3],
              (more, rim))
        check(f'13. {what}: farther apart is dearer', farther[5]['leg'][3] > far[5]['leg'][3], (farther[5]['leg'][3], far[5]['leg'][3]))

# ---- 14: the answers held for one end of a pair are bounded: one dropped is asked again, and says the same
import one_pairs  # noqa: E402
import held  # noqa: E402
got, call = [], held.Held.__call__
for anew in (False, True):
    n = []
    held.Held.__call__ = lambda self, key, ask, n=n, anew=anew: (n.append(key) or ask()) if anew else call(self, key, lambda: n.append(key) or ask())
    for pins, kw in (((((5, 8), (5, 6)), ((6, 8), (6, 6))), dict(shutA={(0, c) for c in range(12 * 16)} - {(0, 5 * 16 + 8), (0, 5 * 16 + 6)})),
                     ((((5, 8), (5, 6)), ((6, 6), (6, 8))), dict(short=True))):
        Q, A, B = bus(pins, **kw)
        w = Q.ask('D_N')
        got.append((w[0], w[1], w[2], w[4], w[5]['leg']))
    got.append(len(n))
held.Held.__call__ = call
check('14. a pair\'s answers all asked again each time: the same way at the same price', got[:2] == got[3:5] and got[5] > got[2] > 0, got[2::3])
K, made = held.Held(5 * 800), []
for k in (0, 1, 2, 3, 4, 0, 5, 0, 1):
    K(k, lambda k=k: made.append(k) or [np.full(100, float(k))])
check('14. ...the last ones asked stay, as far as the bytes go', made == [0, 1, 2, 3, 4, 5, 1] and list(K.its) == [3, 4, 5, 0, 1] and K.bytes <= K.room, (made, K.bytes, list(K.its)))

# ---- 15: on lattices with a third of their points shut at random: the answers kept without end, and none kept
import held as HD  # noqa: E402

kept_init, settle, packed_, sizes, alike, again, ways, last = OP.Kept.__init__, OP.Walk.settle, OP.packed, [], [], [], [], [None]


def by_one_hand(self, one, two, r, hands=(1, -1)):
    """settle: and where one hand alone is asked, is it what both asked together say of it; and the same again, whatever was left in the tables"""
    last[0], first = self, {h: [d.copy() for d in told[0]] for h, told in settle(self, one, two, r, hands).items()}
    if len(hands) == 1:
        both = settle(self, one, two, r)
        alike.append(list(first) == list(hands) and all(np.array_equal(a, b) for a, b in zip(first[hands[0]], both[hands[0]][0])))
    for (name, _shape, wide, kind), x in OP.STAND.its.items():
        if name[0] not in ('alone', 'shut to'):         # (the legs' own: what is asked)
            (x if wide is None else x.at(0, 0))[...] = np.nan if kind is float else True
    got = settle(self, one, two, r, hands)
    again.append(all(np.array_equal(a, b) for h in hands for a, b in zip(first[h], got[h][0])))
    return got


def traced(W, told, q, c):
    """Walk.back, by the tables themselves that `told` (Walk.settle's, of one hand) was worked out in"""
    (D, init, side, turns), nj, last_ = told, W.s.nj, None
    i, j = divmod(int(c), nj)
    P, N, far = [(i, j)], [(i + W.off[q][0], j + W.off[q][1])], float(W.far[q])
    while D[q][0, i, j] < init[q][0, i, j] - 1e-6:
        def came(q0, a, b, cost):
            return 0 <= a < W.s.ni and 0 <= b < nj and D[q0][0, a, b] < OP.NONE and abs(float(D[q0][0, a, b] + cost[0, i, j]) - float(D[q][0, i, j])) < 1e-5
        got = next(((q, i - OP.WAYS[k][0], j - OP.WAYS[k][1], [(k, 1)], [(k, 1)], k) for k, cost in sorted(side[q], key=lambda t: t[0] != last_) if came(q, i - OP.WAYS[k][0], j - OP.WAYS[k][1], cost)), None)
        q0, i, j, stP, stN, last_ = got or next((q0, i + at[0], j + at[1], stP, stN, None) for q0, q2, at, cost, stP, stN in turns if q2 == q and came(q0, i + at[0], j + at[1], cost))
        far += max(W.by[q], W.by[q0]) * sum(n for _k, n in (*stP, *stN))
        q = q0
        for L, steps in ((P, stP), (N, stN)):
            for k, n in reversed(steps):
                for _t in range(n):
                    L.append((L[-1][0] - OP.WAYS[k][0], L[-1][1] - OP.WAYS[k][1]))
    return [a * nj + b for a, b in P[::-1]], [a * nj + b for a, b in N[::-1]], far


def packed(r, legs, told, shut):
    """an answer packed: how large it is against what it was made from, and is every seventh way traced back by it the one traced back by that"""
    q = packed_(r, legs, told, shut)
    sizes.append((HD.bytes_of([legs, {h: list(t[:4]) for h, t in told.items()}]), HD.bytes_of([q['legs'], [m[0] for m in q['marks'].values()]])))
    ways.extend(traced(last[0], t, o, c) == last[0].back(q, h, o, c) for h, t in told.items() for o in range(4) for c in np.flatnonzero(t[0][o][0].reshape(-1) < OP.NONE)[::7])
    return q


said, worked = {}, {}
OP.packed = packed
for how, room in (('kept', 1 << 40), ('not kept', 1)):
    OP.Kept.__init__ = lambda self, room=room: self.__dict__.update(rim={}, small=HD.Held(room))
    count = []
    OP.Walk.settle = lambda self, *a, **k: count.append(1) or by_one_hand(self, *a, **k)
    rng = np.random.default_rng(5)
    for t in range(40):
        shut = [{(int(L), int(c)) for L, c in zip(rng.integers(0, 3, 190), rng.integers(0, 192, 190))} - {(L, q) for L in range(3) for q in (5 * 16 + 8, 5 * 16 + 6, 6 * 16 + 8, 6 * 16 + 6)} for _ in 'AB']
        flip = t % 2
        Q, A, B = bus((((5, 8), (5, 6)), ((6, 6), (6, 8)) if flip else ((6, 8), (6, 6))), shutA=shut[0], shutB=shut[1])
        w = Q.ask('D_N')
        said.setdefault(how, []).append(None if w is None else (w[0], w[1], w[2], w[4], w[5]['leg']))
    worked[how] = len(count)
OP.Kept.__init__, OP.Walk.settle, OP.packed = kept_init, settle, packed_
check('15. a way traced back by the packed answer is the way by the tables it was made from', len(ways) > 1000 and all(ways) and sum(w is not None for w in said['kept']) > 20, (len(ways), ways.count(False)))
check('15. ...kept, nothing is worked out twice, where without it the most is, and says the same', said['kept'] == said['not kept'] and worked['not kept'] > worked['kept'], worked)
check('15. ...and a question round one leg by the hand its way was found by: what both hands asked together say of it', len(alike) > 100 and all(alike), (len(alike), alike.count(False)))
check('15. ...the same whatever is left in the tables that stand', len(again) > 100 and all(again), (len(again), again.count(False)))
rims = [(x.A, x.at(0, 0).copy(), x) for x in OP.STAND.its.values() if isinstance(x, OP.Wide)]
for _A, _inner, x in rims:
    x.at(0, 0)[...] = OP.SHUT
check('15. ...of which nobody writes to a rim', len(rims) > 4 and all((A == OP.SHUT).all() for A, _inner, _x in rims), len(rims))
import gc  # noqa: E402
import weakref  # noqa: E402
gc.disable()
K = OP.Kept()
K((0, 1, (), None), lambda: {'marks': np.zeros(9, np.uint8)})
gone_ = weakref.ref(K.small)
del K
check('15. ...and all of it goes with the question, no collector needed', gone_() is None)
gc.enable()
check('15. ...and packed an answer is a small part of the whole', len(sizes) > 50 and max(b / a for a, b in sizes) < 0.2, (len(sizes), max((b / a for a, b in sizes), default=0)))

# ---- 16. the price with nobody there, asked again and again
n_, settle_ = [], OP.Walk.settle
OP.Walk.settle = lambda self, *a_, **k_: (n_.append(1), settle_(self, *a_, **k_))[1]


def dearer(Q, by):
    """an end at the edge points `by` costs a via more from now on"""
    g = Q.gap_of['D_N']
    g.front = lambda lane, was=g.front: [{L: v + np.isin(np.arange(len(v)), p_) for L, v in e.items()} for e, p_ in zip(was(lane), by)]


pins = (((5, 8), (5, 6)), ((6, 6), (6, 8)))          # (the other way round at the second part: the legs meet there, and one is asked again beside the other)
Q, A, B = bus(pins)
first, one = Q.alone('D_N'), len(n_)
again_, two = [Q.alone('D_N') for _ in range(3)], len(n_)
check('16. asked four times it is walked once, one leg beside the other too, and says the same', one > 2 and two == one and again_ == [first] * 3 and first < OS.NONE, (one, two, first, again_))
w = Q.pair('D_N', bare=True)
by = [[w[4][0], w[5]['leg'][1][0]], [w[4][1], w[5]['leg'][1][1]]]
Q2, _A, _B = bus(pins)
for q_ in (Q, Q2):
    dearer(q_, by)
got = [(q[0], q[1], q[2], q[4], q[5]['leg']) for q in (w, Q.pair('D_N', bare=True), Q2.pair('D_N', bare=True))]
check('16. ...and where the places it had have become dearer it takes others, the very ways a search asked for the first time takes', got[1] == got[2] and got[1][3] != got[0][3], got)
# (a layer of solid ground, shut to the lanes when it is asked first and open the next time)
Q3, Q4 = bus(pins)[0], bus(pins)[0]
g3, g4 = Q3.gap_of['D_N'], Q4.gap_of['D_N']
g3.ground = g4.ground = frozenset({'I1'})
g3.shut = True
n_.clear()
while_shut, one = Q3.alone('D_N'), len(n_)
g3.shut = False
once_open, two = Q3.alone('D_N'), len(n_)
check('16. ...nor again when the ground\'s layer opens: walked once for every layer, shut or not', one > 2 and two == one and once_open == Q4.alone('D_N'), (one, two, while_shut, once_open))
OP.Walk.settle = settle_

# ---- 17. (a track between the balls, points (5..10, 7) of the pads' layer; every other layer shut, and all beside the two ways straight out)
ways_ = {i * 16 + j for i in range(5, 12) for j in (6, 8)}
walled = {(r, c) for r in range(3) for c in range(12 * 16) if (r or c not in ways_) and not (r == 0 and c // 16 == 11)}
pins = (((5, 8), (5, 6)), ((1, 8), (1, 6)))
Q, A, B = bus(pins, shutA=walled, single=0.3)
w = Q.ask('D_N')
legs = [] if w is None else [w[2][0][0], w[5]['leg'][0][0][0]]
on_rim = [[c for _r, c in pts if c in set(A.edge.tolist())] for pts in legs]
check('17. two legs shut off from each other up to the outermost line: one goes along it to the other', w is not None and sorted(map(len, on_rim)) == [1, 2] and abs(on_rim[0][-1] - on_rim[1][-1]) == 1, (w and w[0], on_rim))
out_ = [W_.leg_go for W_ in Q.lanes['D_N'].walk]
check('17. ...at the part where they are shut off, and there on the layer of their pads alone', out_[0] is not A.go and np.array_equal(out_[0][:, 1:], A.go[:, 1:]) and out_[1] is B.go)
if w is not None:
    Q.set_('D_N', w)
    check('17. ...at the price of its way, the stretch along the line among it', abs(w[0] - Q.own('D_N')) < 1e-6 and w[5]['leg'][3] >= 0.3 * 0.4 * 11 - 1e-9, (w[0], Q.own('D_N'), w[5]['leg'][3]))
# (the track between them ends two points sooner)
Q, A, B = bus(pins, shutA=walled - {(0, i * 16 + 7) for i in (9, 10)}, single=0.3)
check('17. a pair with a place beside each other before that line: the ways every lane has', Q.ask('D_N') is not None and [W_.leg_go is s_.go for W_, s_ in zip(Q.lanes['D_N'].walk, (A, B))] == [True, True])
Q, A, B = bus(pins, shutA=walled)
A.go_apart = A.go
check('17. (without it they have no way at all)', Q.ask('D_N') is None)
Q, A, B = bus(pins, shutA=walled | {(0, 11 * 16 + 8)}, singles=(((5, 8), (1, 8)),))
check('17. ...and a lane alone has none along it', Q.ask('L0') is None)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
