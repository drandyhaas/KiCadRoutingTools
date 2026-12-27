#!/usr/bin/env python3
"""Lanes that will be drawn out to one another, in the search for a group's ends (awx/one_matched.py).

  python3 tests/test_622_one_matched.py

1. what a group lacks: of each track the longest less its reach, where that is more than nothing; a group that follows its longest by itself lacks nothing; how far one reaches;
2. what those that are too long owe comes to exactly that, whoever they are and however many go beyond a length together, a pair as two tracks; what those that are too short owe, too;
3. the longest pays alone from where the second ends, two as long share it; a short one pays for what it lacks itself;
4. a length is a time: slower on an inner layer, a via's barrel with it, from the ball to where the way comes out;
5. in the choice of a way: a long one that is cheaper by itself is not taken where the others cannot follow it, and is where they can; one longer than need be is taken by a lane that lacks more
   than it costs, and by no other; what a way is asked for in the end is what it then costs, under a part in front too; a lane with nobody to go with is asked as ever;
6. in the whole: a lane's price with its share, what the group lacks counted once; without a group nothing is asked;
7. the groups are match_lengths' own, between the source and the part the lane goes to, a pair's legs a track each.
"""
import os
import random
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import one_matched as OM  # noqa: E402
import one_search as OS  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def group(its):
    """a search's half over lanes `its` {name: (length, reach, legs)}, all of one group"""
    Q = OM.Matched()
    Q.VIA, Q.lanes, Q.way = 1.0, {k: types.SimpleNamespace(legs=n) for k, (_m, _r, n) in its.items()}, dict.fromkeys(its, 'laid')
    Q.set_matched([list(its)], step_mm=0.5)
    Q.length_of = {k: (m, r) for k, (m, r, _n) in its.items()}
    return Q, {k: Q.share(k) for k in its}


# ---- 1
check('1. each track lacks the longest less its reach', abs(OM.lacking([(10, 15), (20, 30), (12, 24), (5, 6)]) - (5 + 14)) < 1e-9, OM.lacking([(10, 15), (20, 30), (12, 24), (5, 6)]))
check('1. a lane follows by as much again as it runs between its parts, a pair by half of that', (OM.reach(15.0, 9.0, 1), OM.reach(15.0, 9.0, 2)) == (24.0, 19.5))
check('1. a group that follows its longest by itself lacks nothing, nor one of nobody', OM.lacking([(10, 21), (20, 30), (12, 20)]) == 0 == OM.lacking([]))

# ---- 2
rng, off = random.Random(3), []
for _ in range(300):
    its = {}
    for i in range(rng.randint(2, 9)):
        m = rng.choice([rng.uniform(4, 40), 12.0, 20.0])            # (some as long as one another)
        its[f'l{i}'] = m, m + rng.choice([0.0, rng.uniform(0, 15)]), rng.choice([1, 1, 2])
    Q, owes = group(its)
    lack = 0.5 * OM.lacking([(m, r) for m, r, n in its.values() for _t in range(n)])
    off.append(max(abs(Q.lacked() - lack), abs(sum(owes.values()) - 2 * lack)))
check('2. what the lanes of 300 groups owe comes to twice what each lacks, once by the long ones and once by the short', max(off) < 1e-9, max(off))

# ---- 3
its = {'a': (30.0, 40.0, 1), 'b': (24.0, 30.0, 1), 'c': (8.0, 10.0, 1), 'd': (9.0, 12.0, 1)}
Q, owes = group(its)
f = Q.owing('a')
f = lambda mm, f=f: float(f(mm, 99.0))              # noqa: E731
check('3. the longest pays alone for both that cannot follow it, from where the second ends', abs(f(30.0) - f(24.0) - 2 * 6 * 0.5) < 1e-9 and abs(f(50.0) - f(40.0) - 3 * 10 * 0.5) < 1e-9, (f(30.0) - f(24.0), f(50.0) - f(40.0)))
check('3. below it the two share it', abs(f(24.0) - (2 + 2 * 12) / 2 * 0.5) < 1e-9 and abs(owes['b'] - f(24.0)) < 1e-9, (f(24.0), owes['b']))
check('3. a short one pays for what it lacks itself', (owes['c'], owes['d']) == (10.0, 9.0) and abs(owes['a'] + owes['b'] - 19.0) < 1e-9, owes)
Q, owes = group({'a': (30.0, 40.0, 1), 'b': (30.0, 33.0, 1), 'p': (8.0, 10.0, 2)})
check('3. two as long as one another pay the same, for both tracks of a pair', abs(owes['a'] - owes['b']) < 1e-12 and abs(owes['a'] - 10.0) < 1e-9 and owes['p'] == 20.0, owes)


# ---- 4
class Times:
    """ps a mm, and of a barrel"""
    def __init__(self, _pcb):
        pass

    def per_mm(self, L, _width):
        return {'F': 5.0, 'I': 6.0, 'B': 5.0}[L]

    def barrel(self, one, two):
        return 3.5 if 'I' in (one, two) else 7.0


def pace():
    import signal_time
    was, signal_time.SignalTime = signal_time.SignalTime, Times
    try:
        return OM.Pace(None, ['F', 'I', 'B'], 0.1)
    finally:
        signal_time.SignalTime = was


P = pace()
way = [('F', (0, 0)), ('F', (0, 3)), ('I', (0, 3)), ('I', (0, 13))]
check('4. a lane is as long as its way between the parts, a barrel where it changes layer there, and its ways inside both; it reaches by the first of these alone',
      P.lane(20.0, ('F', 'I'), [(way, lambda q: q), (way[:2], lambda q: q)], 2) == (20.0 + 0.7 + 15.7 + 3, 20.0 + 0.7 + 15.7 + 3 + 10), P.lane(20.0, ('F', 'I'), [(way, lambda q: q), (way[:2], lambda q: q)], 2))
check('4. an inner layer is slower, and a barrel takes its time', P.track == {'F': 1.0, 'I': 1.2, 'B': 1.0} and abs(P.via('F', 'I') - 0.7) < 1e-9 and P.via('B', 'B') == 0
      and abs(P.way(way, lambda q: q) - (3 + 0.7 + 12)) < 1e-9, (P.track, P.via('F', 'I'), P.way(way, lambda q: q)))


# ---- 5
def lattice(name, ni, nj, x0):
    """a lattice of 0.2 mm steps, a tenth of a via each"""
    n = ni * nj
    go = np.full((4, 2, ni, nj), OS.SHUT)
    for k, (a, b) in enumerate(OS.WAYS):
        for i in range(ni):
            for j in range(nj):
                if 0 < i < ni - 1 and 0 < j < nj - 1:
                    go[k, :, i, j] = 0.1
    one = [[((0, 0),)]]
    edge = [(ni - 1 if x0 == 0 else 0) * nj + j for j in range(1, nj - 1)]
    return OS.Side(name, ni, nj, lambda c: (x0 + 0.2 * (c // nj), 0.2 * (c % nj)), ['F', 'I'], ['F', 'I'], go, edge, np.zeros(n, np.int64), one * 2, one * 2, one[0], lambda net, ok=np.ones(n, bool): ok)


def field(lens, far, front=0.0):
    """lane `a` from one lattice to the other: its second edge point at the source `far` mm round and free, all others 10 mm and `front` vias; the others of its group as `lens` {name: (length, reach)}"""
    A, B = lattice('A', 6, 12, 0.0), lattice('B', 6, 12, 11.0)
    run = np.full((len(A.edge), len(B.edge)), 10.0 * 0.5)
    run[1] = far * 0.5
    dear = np.full(len(A.edge), front)
    dear[1] = 0.0
    g = OS.Gap(A, B, {'F': run, 'I': run}, lambda _lane: ({'F': dear, 'I': dear}, {'F': np.zeros(len(B.edge)), 'I': np.zeros(len(B.edge))}), np.arange(float(len(A.edge))),
               {L: np.arange(float(len(B.edge))) for L in 'FI'}, later=lambda *_a: 0.0)
    start = lambda s, i, j: [(i * s.nj + j, 0.0, [], [])]          # noqa: E731
    lanes = [OS.Lane(k, n + 1, [(A, start(A, 2, 2), np.zeros(A.n)), (B, start(B, 3, 2), np.zeros(B.n))], n + 1) for n, k in enumerate(['a', *lens])]
    Q = OS.Search([A, B], lanes, {L.key: g for L in lanes}, [L.key for L in lanes], log=lambda *_a, **_k: None)
    Q.set_matched([['a', *lens]] if lens else (), P, 0.5)
    Q.length_of.update(lens)
    Q.pen, Q.cu, Q.off_grid = True, {}, {}
    return Q


short = {'b': (12.0, 14.0), 'c': (12.0, 14.0), 'd': (13.0, 15.0)}
free = {k: (m, 40.0) for k, (m, _r) in short.items()}
got = {}
for what, lens in (('alone', {}), ('cannot follow', short), ('can follow', free)):
    Q = field(lens, 30.0, front=12.0)
    w = Q.ask('a')
    got[what] = w[4][0] == 1, w[0]
check('5. the long way, 2 vias cheaper by itself, is taken alone, and where the others can follow it; not where they cannot', [got[k][0] for k in ('alone', 'can follow', 'cannot follow')] == [True, True, False], got)
check('5. ...at the same price where nothing is owed for it', got['alone'][1] == got['can follow'][1], got)
Q = field(short, 30.0, front=12.0)
w = Q.ask('a')
Q.set_('a', w)
mm = 30.0 if w[4][0] == 1 else 10.0
check('5. a way is as long as its steps in both lattices and what lies between', abs(Q.length_of['a'][0] - mm - 0.2 * sum(len(p) - 1 for p, _v in w[2])) < 1e-9
      and abs(Q.length_of['a'][1] - Q.length_of['a'][0] - mm) < 1e-9, (Q.length_of['a'], w[4]))
got = {}
for what, lens in (('lacks', {'b': (40.0, 60.0)}), ('can follow', {'b': (20.0, 40.0)}), ('alone', {})):
    Q = field(lens, 20.0)
    w = Q.ask('a')
    Q.set_('a', w)
    got[what] = w[4][0] == 1, abs(w[0] - Q.own('a')) < 1e-9, round(Q.total() - Q.own('a') + Q.share('a'), 6)
check('5. 10 mm more than need be are taken by the lane that lacks more, and by no other; the way costs what was asked', got == {'lacks': (True, True, 0.0), 'can follow': (False, True, 0.0), 'alone': (False, True, 0.0)}, got)


class Straight:
    """what lies between two lattices: `far` mm from any point of the one to any of the other"""
    def __init__(self, P, Q, far):
        self.P, self.Q, self.far = P, Q, far

    def way(self, _L, a, b, _second=False):
        (x, y), (u, v) = self.P[a], self.Q[b]
        return np.array([(x, y), (x, y + (self.far - np.hypot(u - x, v - y)) / 2), (x, y), (u, v)], float)

    def ask(self, _L, _a, _b, _asks, *_more):
        return 0.0, None


def under(lens, far):
    """the same lane, its part behind another now and no way round that: under it, `far` mm to its near face"""
    A, C, B = lattice('A', 6, 12, 0.0), lattice('C', 6, 12, 5.0), lattice('B', 6, 12, 11.0)
    pt, rows = lambda s, cs: [s.xy(int(c)) for c in cs], list(range(1, 11))             # noqa: E731
    out, B.edge = [5 * 12 + j for j in rows], np.array(rows)
    link = np.where(np.eye(10) > 0, 0.5 * 5.0, OS.SHUT)
    t = OS.Through(C, rows, np.arange(10.0), {'F': np.full((len(A.edge), 10), far * 0.5)}, out, {'F': link}, line=lambda o, b, _L: pt(C, out[o:o + 1]) + pt(B, rows[b:b + 1]),
                   passing=Straight(pt(A, A.edge), pt(C, rows), far))
    g = OS.Gap(A, B, {L: np.full((len(A.edge), 10), OS.SHUT) for L in 'FI'}, lambda _lane: ({L: np.zeros(len(A.edge)) for L in 'FI'}, {L: np.zeros(10) for L in 'FI'}),
               np.arange(float(len(A.edge))), {L: np.arange(10.0) for L in 'FI'}, thru=[t])
    lanes = [OS.Lane(k, n + 1, [(A, [(2 * 12 + 2, 0.0, [], [])], np.zeros(A.n)), (B, [(3 * 12 + 2, 0.0, [], [])], np.zeros(B.n))], n + 1) for n, k in enumerate(['a', *lens])]
    Q = OS.Search([A, B, C], lanes, {L.key: g for L in lanes}, [L.key for L in lanes], log=lambda *_a, **_k: None)
    Q.set_matched([['a', *lens]] if lens else (), P, 0.5)
    Q.length_of.update(lens)
    Q.pen, Q.cu, Q.off_grid = True, {}, {}
    return Q


got = []
for lens, far in ((short, 20.0), (short, 5.0), ({}, 20.0)):
    Q = under(lens, far)
    w = Q.ask('a')
    Q.set_('a', w)
    got.append((w[5]['thru'] is not None, abs(w[0] - Q.own('a')) < 1e-6, Q.share('a') > 1))
check('5. under a part in front it owes for its length as anywhere: what it was asked for is what it costs', got == [(True, True, True), (True, True, False), (True, True, False)], got)

# ---- 6
for front in (1.0, 40.0):
    Q2 = field(short, 30.0, front=front)
    w = Q2.ask('a')
    Q2.set_('a', w)
    alone = field({}, 30.0, front=front)
    alone.set_('a', w)
    if front == 40.0:
        long_ = Q2.own('a') - alone.own('a'), Q2.share('a'), w[4][0]
    else:
        near = Q2.own('a') - alone.own('a'), Q2.share('a'), w[4][0]
check('6. a lane costs what it did and its share', near[0] == near[1] == 0.0 and long_[2] == 1 and long_[1] > 1 and abs(long_[0] - long_[1]) < 1e-9, (near, long_))
check('6. ...and nobody has one without a group', field({}, 30.0).by_length('a', None) is None and field({}, 30.0).share('a') == 0.0)

# ---- 7
import match_lengths as ML  # noqa: E402

pad = lambda ref: types.SimpleNamespace(component_ref=ref)         # noqa: E731
its = [[types.SimpleNamespace(by='strobe', ends={1: (pad('C'), pad('M')), 2: (pad('C'), pad('M')), 3: (pad('C'), pad('M'))}), types.SimpleNamespace(by='strobe', ends={4: (pad('C'), pad('M')), 9: (pad('C'), pad('M'))})],
       [types.SimpleNamespace(by='strobe', ends={1: (pad('C'), pad('N')), 2: (pad('C'), pad('N'))})]]
was, ML.dram_groups = ML.dram_groups, lambda pcb, board: its
bus = types.SimpleNamespace(A=types.SimpleNamespace(ref='C'), pcb=None, legs=['x', 'xn', 'y', 'z', 'far'], nid={'x': 1, 'xn': 2, 'y': 3, 'z': 4, 'far': 5},
                            dst_of={l: types.SimpleNamespace(ref='M') for l in ('x', 'xn', 'y', 'z', 'far')})
other = types.SimpleNamespace(**{**vars(bus), 'A': types.SimpleNamespace(ref='C'), 'dst_of': {l: types.SimpleNamespace(ref='N') for l in bus.legs}})
got = OM.groups_of(bus), OM.groups_of(other)
ML.dram_groups = lambda pcb, board: []
none = OM.groups_of(types.SimpleNamespace(**{**vars(bus), 'A': types.SimpleNamespace(ref='C')}))
ML.dram_groups = was
check('7. the groups between the source and the part the lane goes to, of two or more', got == ([['x', 'xn', 'y']], [['x', 'xn']]) and none == [], (got, none))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
