#!/usr/bin/env python3
"""Two balls that leave their array as a pair (awx/one_leaving.py) in the one search, and the hand-over of such a pair to the chain
(awx/served_pairs.leave_together).

  python3 tests/test_622_pair_leaves_together.py

1. the question, a bus pair's at one end: two balls side by side to the rim, out at two neighbouring places on one layer, each leg from its own ball
   through a via of its own, or without one on the balls' layer where they may leave on it; the ways it gives are those of the parties the balls have,
   and cost what it said;
2. two balls that by themselves leave on two layers, or far apart on one, leave together once they are a pair: by the price alone where a place beside the
   other leg is free, by the joint try where the one gap for two tracks lies elsewhere; who stands in that gap is put off and finds another way;
3. where there is no way for the two they keep the ways they had, and nobody else moves;
4. what they pay for where they leave is in what the whole costs, once: a via for two layers, a leg alone for each mm beyond two tracks' distance; a pair
   side by side pays nothing, a leg whose mate has no way out neither;
5. the field's own pair: two escapes that end on one layer nearer each other than two balls are handed on as leaving together; on two layers, a pitch
   apart, with an end too many, or with an end on another part's pad (that leg is joined) they are not;
6. who stands between: the legs of a pair come together past their ends, so a ball let out flat between them on that layer puts them off, and a leg goes past
   his end last; not where he goes out through a via, nor where the legs leave on two layers; the search ends with nobody between, the pair giving way;
   and so with two pairs, each with a leg between the other's;
7. who is laid again in an exchange waits for whom it hangs on: a way on whose own ball waits in the same queue had no way when asked before it, and all was undone.
"""
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import one_leaving as OL  # noqa: E402
import one_search as OS  # noqa: E402

BAD, NCHK = [], [0]
N = 13
at = lambda i, j: i * N + j         # noqa: E731


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def face(c):
    i, j = divmod(int(c), N)
    return 'W' if i == 0 else 'E' if i == N - 1 else 'S' if j == 0 else 'N'


OUT = {'W': (-1, 0), 'E': (1, 0), 'S': (0, -1), 'N': (0, 1)}


def hand(edge, xy):
    def of(i, j):
        f, g = face(edge[i]), face(edge[j])
        c = OUT[f][0] * (xy[i][1] - xy[j][1]) - OUT[f][1] * (xy[i][0] - xy[j][0])
        return 0 if f != g or abs(c) < 1e-9 else 1 if c > 0 else -1
    return of


def field(run, shut=(), others=(), pair=True, single=0.1, flat=False):
    """an array of steps of 1 mm, 0.1 of a via each, layers F (the balls'), B, I; two balls P (6, 4) and N (6, 8), a via allowed anywhere inside; `run`
    {P / N: [row, edge point] what is left from there}; `others` [(ball, run)] more balls alike; `flat`: they may leave on F too"""
    layers, n = ['F', 'B', 'I'], N * N
    go = np.full((4, 3, N, N), OS.SHUT)
    for k, (a, b) in enumerate(OS.WAYS):
        for r in range(3):
            for c in range(n):
                i, j = divmod(c, N)
                if 0 < i < N - 1 and 0 < j < N - 1 and (r, at(i + a, j + b)) not in shut:
                    go[k, r, i, j] = 0.1
    ok = np.array([0 < c // N < N - 1 and 0 < c % N < N - 1 for c in range(n)])
    edge = [at(i, j) for i in range(N) for j in range(N) if i in (0, N - 1) or j in (0, N - 1)]
    S = OS.Side('U', N, N, lambda c: (float(c // N), float(c % N)), layers, layers, go, edge, np.zeros(n, np.int32),
                [[[(0, 0)]]] * 3, [[[(0, 0)]] for _r in range(3)], [[(0, 0)]], lambda net: ok)
    balls = [('P', 1, at(6, 4), run['P']), ('N', 2, at(6, 8), run['N'])] + [(f'X{k}', 3 + k, c, r) for k, (c, r) in enumerate(others)]
    S.agents = [OS.Agent(('U', nm), net, S, [(1.0, (), c + 1, None)], flat=flat, start=[(c, 0.0, [], [])], walk=ok & (np.arange(n) != c + 1)) for nm, net, c, _r in balls]
    ons = [OS.On(('on', ('U', nm)), net, ('U', nm), {S: np.asarray(r, float)}) for nm, net, _c, r in balls]
    Q = OS.Search([S], [], {'-': types.SimpleNamespace(under=0.0, slot=0.0, bus=0)}, [], log=lambda *a, **k: None, pads=ons)
    Q.cu, Q.pen = {}, True
    if pair:
        xy = [S.xy(int(c)) for c in S.edge]
        ends = [([(c, 0.0, [], [])], np.zeros(n)) for c in (at(6, 4), at(6, 8))]
        Q.set_leaving([OL.both([('U', 'P'), ('U', 'N')], S, ends, [1, 2], [0, 0], 1.0, single, hand(S.edge, xy), [OUT[face(c)] for c in S.edge])])
    return S, Q


def runs(**its):
    """[row, edge point] by a function of (row, x, y) for each"""
    edge = [(i, j) for i in range(N) for j in range(N) if i in (0, N - 1) or j in (0, N - 1)]
    return {k: np.array([[f(r, *q) for q in edge] for r in range(3)]) for k, f in its.items()}


def lay(Q):
    ok = Q.rounds() or Q.turns(lim=400)
    Q.settle()
    Q.bring_together()
    return ok and all(Q.way.get(k) is not None for k in Q.others)


def out(Q, nm):
    return Q.way_out(('U', nm))


far_east = lambda r, x, y: 0.1 * float(np.hypot(30 - x, 6 - y))         # noqa: E731
# ---- 1
S, Q = field(runs(P=far_east, N=far_east))
b = Q.boths[0]
got = Q.out_together(b)
legs = [(got['U', nm], got['on', ('U', nm)]) for nm in 'PN']
ends = [on[9] for _w, on in legs]
check('1. out at two neighbouring places on one layer, each by a via of its own', ends[0][0] == ends[1][0] and abs(np.hypot(*np.subtract(S.xy(ends[0][1]), S.xy(ends[1][1]))) - 1.0) < 1e-9
      and all(w[2] is not None and on[4][0] == (on[9][0], w[2]) for w, on in legs) and legs[0][0][2] != legs[1][0][2], legs)
for k, w in got.items():
    Q.set_(k, w)
check('1. ...the parties the balls have, laid so, stand in nobody\'s way, and every step is one of the lattice\'s',
      not any(Q.foes(k, w, Q.cu[k][0]) for k, w in got.items())
      and all(abs(np.subtract(S.xy(p[1]), S.xy(q[1]))).sum() == 1 for _w, on in legs for p, q in zip(on[4], on[4][1:])), got)
want = sum(w[0] for w, _on in legs)
check('1. ...and cost what the question said, but for what a leg alone pays', Q.total() <= want + 1e-6 and want - Q.total() <= 0.1 * 13, (Q.total(), want))

S, Q = field(runs(P=far_east, N=far_east), flat=True)
got = Q.out_together(Q.boths[0])
check('1. ...on their own layer without a via, where they may', set(got) == {('U', 'P'), ('U', 'N')} and all(w[2] is None and w[4][-1][0] == 0 for w in got.values()), got)


def walled(i0, gaps):
    """nothing leaves but east, there by `gaps` in a wall at i0"""
    return {(r, at(i0, j)) for r in range(3) for j in range(N) if j not in gaps} | {(r, at(0, j)) for r in range(3) for j in range(N)} | \
        {(r, at(i, j)) for r in range(3) for i in range(N) for j in (0, N - 1)}


# ---- 2: a hair cheaper on B for the one, on I for the other
two_layers = dict(P=lambda r, x, y: far_east(r, x, y) + 0.05 * (r != 1), N=lambda r, x, y: far_east(r, x, y) + 0.05 * (r != 2))
for pair, same in ((False, False), (True, True)):
    S, Q = field(runs(**two_layers), pair=pair)
    ok = lay(Q)
    got = [Q.way[('on', ('U', nm))][9][0] for nm in 'PN']
    check('2. a hair cheaper on two layers: ' + ('together on one once they are a pair' if pair else 'each by itself takes its own'), ok and (got[0] == got[1]) == same, got)
# (one layer leaves, by a wall at the rim: a gap of one track before either ball, 4 mm apart, and one of two farther on where another ball's way goes)
wide = walled(N - 2, (2, 6, 10, 11)) | {(r, at(N - 2, j)) for r in (0, 2) for j in range(N)}
near = dict(P=lambda r, x, y: 0.1 * abs(y - 2), N=lambda r, x, y: 0.1 * abs(y - 6))
S, Q = field(runs(**near), shut=wide, others=[(at(6, 10), runs(X=lambda r, x, y: 0.1 * abs(y - 10))['X'])], single=2.0)
ok = Q.rounds() or Q.turns(lim=400)
Q.settle()
b = Q.boths[0]
was, his, x0 = Q.parted(b), out(Q, 'X0'), Q.total()
Q.bring_together()
(rp, p), (rn, n) = out(Q, 'P'), out(Q, 'N')
check('2. the one gap for two tracks lies elsewhere, another\'s way through it: the two go there side by side, he finds another, and the whole costs less',
      ok and was > 1.9 and Q.parted(b) == 0.0 and rp == rn and {p[1], n[1]} == {10.0, 11.0} and out(Q, 'X0') is not None and out(Q, 'X0') != his and Q.total() < x0,
      (was, (rp, p), (rn, n), his, out(Q, 'X0'), x0, Q.total()))

# ---- 3: at the rim one gap of one track before each ball and nothing else
one = walled(N - 2, (2, 10))
S, Q = field(runs(P=far_east, N=far_east), shut=one, single=0.6)
ok = Q.rounds() or Q.turns(lim=400)
Q.settle()
was = dict(Q.way)
Q.bring_together()
check('3. no way for the two together: every way is the one it had', ok and all(Q.way[k] is was[k] for k in was) and Q.parted(Q.boths[0]) > 0, Q.parted(Q.boths[0]))

# ---- 4
S, Q = field(runs(P=far_east, N=far_east))
ok = lay(Q)
b = Q.boths[0]
base = Q.total()
check('4. side by side they pay nothing', ok and Q.parted(b) == 0.0 and Q.half_parted(('U', 'P')) == 0.0, Q.parted(b))
k = ('on', ('U', 'N'))
w = Q.way[k]
Q.off(k)
check('4. ...nor a leg whose mate has no way out', Q.way_out(('U', 'N')) is None and np.all(np.asarray(Q.from_mate(('U', 'P'))) == 0.0) and Q.parted(b) == 0.0)
(r, c), v = w[9], w[4][0][1]
r2 = 3 - r if r else 1
Q.set_(k, (*w[:1], [(r2, q) for _r, q in w[1]], None, None, [(r2, q) for _r, q in w[4]], *w[5:9], (r2, c)))
check('4. on two layers: a via more, once, in what the whole costs', abs(Q.parted(b) - 1.0) < 1e-9 and abs(Q.total() - base - 1.0) < 1e-6, (Q.parted(b), Q.total() - base))
e = np.asarray(Q.from_mate(('U', 'P')))
xy = np.array([S.xy(int(q)) for q in S.edge])
d = np.hypot(*(xy - np.array(S.xy(c))).T)
check('4. ...and what the other leg is asked: a via on every other layer, a leg alone for each mm beyond two tracks\' distance',
      e.shape == (3, len(S.edge)) and np.allclose(e[r2], 0.1 * np.maximum(0.0, d - 2.0)) and all(np.allclose(e[q], e[r2] + 1.0) for q in range(3) if q != r2), e.shape)

# ---- 5
import served_pairs as SP  # noqa: E402
from kicad_parser import Pad, Segment, Via  # noqa: E402


def escapes(*its, far=()):
    """a board of two balls a pitch apart: P's and N's escapes, each (its end's layer, x, y); `far` (x, y): P's pad on another part"""
    pads = [Pad('U1', nm, x, 0.0, 0.0, 0.0, 0.4, 0.4, 'circle', ['F.Cu'], net, nm, pad_type='smd') for nm, x, net in (('P', 0.0, 1), ('N', 1.0, 2))]
    segs, vias = [], []
    for p, (L, x, y) in zip(pads, its):
        v = (p.global_x + 0.5, 0.5)
        segs += [Segment(p.global_x, 0.0, *v, 0.1, 'F.Cu', p.net_id), Segment(*v, x, y, 0.1, L, p.net_id)]
        vias.append(Via(x=v[0], y=v[1], size=0.45, drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=p.net_id))
    nets = {p.net_id: types.SimpleNamespace(pads=[p]) for p in pads}
    if far:
        nets[1].pads.append(Pad('R1', '1', *far, 0.0, 0.0, 0.3, 0.3, 'rect', ['B.Cu'], 1, 'P', pad_type='smd'))
    return types.SimpleNamespace(segments=segs, vias=vias, nets=nets), pads


pcb, pads = escapes(('B.Cu', 4.0, 1.0), ('B.Cu', 4.0, 1.5))
got = SP.leave_together(pcb, *pads, 1.0)
check('5. two escapes that end side by side on one layer', got == ('B.Cu', [[4.0, 1.0], [4.0, 1.5]]), got)
for what, its in (('on two layers', (('B.Cu', 4.0, 1.0), ('In1.Cu', 4.0, 1.5))), ('a pitch apart', (('B.Cu', 4.0, 1.0), ('B.Cu', 4.0, 2.0)))):
    pcb, pads = escapes(*its)
    check(f'5. ...{what}: no pair', SP.leave_together(pcb, *pads, 1.0) is None)
pcb, pads = escapes(('B.Cu', 4.0, 1.0), ('B.Cu', 4.0, 1.5))
pcb.segments.append(Segment(4.0, 1.0, 6.0, 1.0, 0.1, 'B.Cu', 1))
pcb.segments.append(Segment(2.0, 3.0, *(pcb.segments[1].start_x, pcb.segments[1].start_y), 0.1, 'B.Cu', 1))
check('5. ...a leg with two ends: no pair', SP.leave_together(pcb, *pads, 1.0) is None)

pcb, pads = escapes(('B.Cu', 4.0, 1.0), ('B.Cu', 4.0, 1.5), far=(4.0, 1.0))
check('5. ...a leg that ends on its pad on another part: no pair', SP.leave_together(pcb, *pads, 1.0) is None)

# ---- 6: out to the east on F at 4 and at 8, another ball flat at 6 between them
flat = lambda r, j: (0.0, [(r, at(i, j)) for i in range(7, N)], None, None, [(r, at(i, j)) for i in range(6, N)], None)         # noqa: E731


def by_via(S, nm, r, j):
    """{party: way}: ball `nm` at (6, j) by a via at (7, j) and on row r straight out to the east"""
    on = [(r, at(i, j)) for i in range(7, N)]
    return {('U', nm): (1.0, (), at(7, j), None, None, None), ('on', ('U', nm)): (0.0, on[1:], None, None, on, None, (('U', nm),), (S, at(7, j)), None, on[-1])}


def stand(P=0, N_=0, X=0):
    """each out straight east on its row, flat on F (0) or by a via"""
    S, Q = field(runs(P=far_east, N=far_east), others=[(at(6, 6), runs(X=far_east)['X'])], flat=True)
    for nm, r, j in (('P', P, 4), ('N', N_, 8), ('X0', X, 6)):
        for k, w in ({('U', nm): flat(0, j)} if r == 0 else by_via(S, nm, r, j)).items():
            Q.set_(k, w)
    return S, Q


P, NN, X = ('U', 'P'), ('U', 'N'), ('U', 'X0')
S, Q = stand()
ring = [S.xy(int(c)) for c in S.edge]
east = {y: i for i, (x, y) in enumerate(ring) if x == N - 1}
check('6. a ball let out flat between the two ends of a pair on that layer puts the two legs off, and they not him',
      Q.shut_in(X, Q.way[X]) == {P, NN} == Q.in_way(X, Q.way[X]) and Q.shut_in(P, Q.way[P]) == set() == Q.shut_in(NN, Q.way[NN]), Q.shut_in(X, Q.way[X]))
check('6. ...one whose way ends on copper of its own net inside the array nobody',
      Q.shut_in(X, (0.0, [(0, at(7, 6))], None, None, [(0, at(6, 6)), (0, at(7, 6))], None)) == set())
check('6. ...and what stands so counts as the dearest there is', Q.parted(Q.boths[0]) >= OL.LAST and Q.total() >= OL.LAST, Q.parted(Q.boths[0]))
Q.off(NN)
got = np.asarray(Q.from_mate(NN))
far = 0.1 * np.maximum(0.0, np.abs(np.arange(N) - 4.0) - 2.0)
check('6. ...a leg goes past him last, on that layer alone', np.allclose([got[0][east[y]] - far[int(y)] for y in range(1, 12)], [0.0] * 6 + [OL.LAST] * 5)
      and all(abs(got[r][east[y]] - far[int(y)] - 1.0) < 1e-9 for r in (1, 2) for y in range(1, 12)), [got[0][east[y]] - far[int(y)] for y in range(1, 12)])
for what, kw in (('one out through a via of its own', dict(P=1, N_=1, X=1)), ('the legs on two layers', dict(N_=1)), ('he on another layer', dict(X=1))):
    S, Q = stand(**kw)
    check(f'6. ...{what}: nobody in anybody\'s way', not any(Q.shut_in(k, w) for k, w in Q.way.items() if w is not None) and Q.parted(Q.boths[0]) < OL.LAST)
# (nothing leaves but east, by one gap before each of the three balls: on F they come out in their own order, the third, who has no way but flat, between the two)
S, Q = field(runs(P=far_east, N=far_east), shut=walled(N - 2, (4, 6, 8)), flat=True, single=0.01, others=[(at(6, 6), runs(X=far_east)['X'])])
S.agents[2].choices, S.agents[2].walk = [], None
ok = lay(Q)
ends = {nm: Q.way_out(('U', nm)) for nm in ('P', 'N', 'X0')}
check('6. a ball with no way but on its own layer, its place between theirs: laid so that it does not end between them', ok and ends['X0'][0] == 0
      and (ends['P'][0] != ends['N'][0] or ends['P'][0] or not min(ends['P'][1][1], ends['N'][1][1]) < ends['X0'][1][1] < max(ends['P'][1][1], ends['N'][1][1])), ends)

# (two pairs, their four balls in turn along the east, each with its one gap: with no via between two ends nobody; through vias of their own they may)
turn = [('P', 1, 3), ('A', 3, 5), ('N', 2, 7), ('B', 4, 9)]
S, _q = field(runs(P=far_east, N=far_east), shut=walled(N - 2, (3, 5, 7, 9)), flat=True, pair=False)
S.agents = [OS.Agent(('U', nm), net, S, [(1.0, (), at(6, j) + 1, None)], flat=True, start=[(at(6, j), 0.0, [], [])], walk=S.place(net) & (np.arange(N * N) != at(6, j) + 1))
            for nm, net, j in turn]
Q = OS.Search([S], [], {'-': types.SimpleNamespace(under=0.0, slot=0.0, bus=0)}, [], log=lambda *a, **k: None,
              pads=[OS.On(('on', ('U', nm)), net, ('U', nm), {S: runs(X=far_east)['X']}) for nm, net, _j in turn])
Q.cu, Q.pen = {}, True
xy = [S.xy(int(c)) for c in S.edge]
Q.set_leaving([OL.both([('U', p), ('U', n)], S, [([(at(6, j), 0.0, [], [])], np.zeros(N * N)) for nm, _net, j in turn if nm in (p, n)], nets, [0, 0], 1.0, 0.01, hand(S.edge, xy),
                       [OUT[face(c)] for c in S.edge]) for p, n, nets in (('P', 'N', [1, 2]), ('A', 'B', [3, 4]))])
for nm, _net, j in turn:
    for k, w in by_via(S, nm, 1, j).items():
        Q.set_(k, w)
check('6. two pairs in turn along the edge, each leg out through its via: nobody in anybody\'s way',
      not any(Q.shut_in(k, w) or Q.past_another(k, w) for k, w in Q.way.items() if w is not None) and all(Q.parted(b) < OL.LAST for b in Q.boths))
for nm, _net, j in turn:
    Q.off(('on', ('U', nm)))
    Q.off(('U', nm))
    Q.set_(('U', nm), flat(0, j))
check('6. ...each flat: each pair\'s inner leg shuts the other pair out', Q.shut_in(('U', 'A'), Q.way['U', 'A']) == {P, NN} and Q.shut_in(NN, Q.way[NN]) == {('U', 'A'), ('U', 'B')}
      and Q.past_another(P, Q.way[P]) and Q.past_another(('U', 'B'), Q.way['U', 'B']))
for k in list(Q.way):
    Q.off(k)
ok = lay(Q)
ends = {nm: Q.way_out(('U', nm)) for nm, _net, _j in turn}
check('6. ...and the search ends with nobody shut in', ok and all(Q.parted(b) < OL.LAST for b in Q.boths) and None not in ends.values(), ends)

# ---- 7
S, Q = field(runs(P=far_east, N=far_east))
ok = lay(Q)
for k in (('on', P), P):
    Q.off(k)
check('7. a way on, and behind it in the queue the ball it goes on from: both are laid again', ok and Q.laid_again([('on', P), P], 16) and None not in (Q.way.get(P), Q.way.get(('on', P))) and Q.end_of(P) is not None)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
