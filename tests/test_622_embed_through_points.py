#!/usr/bin/env python3
"""A run that goes through a POINT of another run of its layer has crossed it
(awx/whole_embed.py: through_points, read by same_layer_crossings).

  python3 tests/test_622_embed_through_points.py

The embedding counts the places where two lanes of one layer cross, and takes no step that leaves more of them: a
run is taken the other side of fixed copper only where the layout, read again, crosses nothing. It read two runs as
crossed where two of their PIECES lie across each other. A piece that ends on another piece touches it and crosses
nothing, read so; yet the run it belongs to goes on from that point on the far side. A run laid along a cell edge
passes every point another run has on that edge in just that way -- and a run taken the shorter way round a column
of stub vias was laid across the lane that ends on one of them, the layout read as crossing nothing, a finding of
every round after.

through_points gives those places: [(run, run, (x, y))]. A run is (lane, k).

1. a run through a point of another's piece, come from one side and gone on the other: a crossing there;
2. the recorded shape -- a run along an edge from its own place on it to the edge's corner, another run's place
   between: a crossing at that place;
3. a run that touches the other at a point and turns back to the side it came from: none;
4. a run that ENDS on the other's piece: none;
5. both runs with a corner on one point: crossed where each goes on between the other's two ways on two sides, not
   where the two corners only meet;
6. a run that lies ALONG the other for a stretch: read where it leaves the other's line, once -- crossed where it
   leaves on the far side, not where it comes back off the side it came from;
7. two runs of one lane, or of two layers: never;
8. same_layer_crossings counts a crossing through a point once, beside the pieces that lie across each other, and
   one place read both ways once;
9. (Standing.with_run) one run tried another way in a layout that stands makes as many crossings as are counted in the whole layout with it there.
"""
import ast
import math
import os
import sys

import numpy as np
import shapely
from shapely.geometry import LineString

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = open(os.path.join(ROOT, 'awx', 'whole_embed.py')).read()
TREE = ast.parse(SRC)

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def take(ns, *names):
    """the named functions alone, out of the script (the script builds a board's whole embedding when it is
    imported), defined in the namespace `ns`"""
    fns = [n for n in TREE.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
    if len(fns) != len(names):
        raise SystemExit(f'BROKEN TEST: awx/whole_embed.py lacks one of {names}')
    exec(compile(ast.Module(body=fns, type_ignores=[]), 'whole_embed.py', 'exec'), ns)
    return [ns[n] for n in names]


def crossings(PL, layer=None):
    """same_layer_crossings of the layout PL ({run: points}), every run on one layer unless `layer` gives each's"""
    ns = {'math': math, 'np': np, 'shapely': shapely, 'LineString': LineString, 'KEYS': list(PL),
          'RUN': {k: {'L': (layer or {}).get(k, 0)} for k in PL}}
    take(ns, 'through_points', 'same_layer_crossings')
    return ns['same_layer_crossings'](PL)


def through(PL, layer=None):
    """through_points alone on the layout PL, the pieces and their tree built as same_layer_crossings builds them"""
    ns = {'math': math, 'np': np, 'shapely': shapely}
    (fn,) = take(ns, 'through_points')
    segs, at = [], []
    for k, pts in PL.items():
        for i in range(len(pts) - 1):
            if pts[i] != pts[i + 1]:
                segs.append((k, LineString([pts[i], pts[i + 1]])))
                at.append(i)
    L = layer or {}
    return fn(PL, segs, at, shapely.STRtree([s for _, s in segs]),
              lambda a, b: a[0] != b[0] and L.get(a, 0) == L.get(b, 0))


A, B = ('a', 0), ('b', 0)

# 1. through a point of the other's piece
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(2.0, -1.0), (2.0, 0.0), (2.0, 1.0)]}
got = through(PL)
check('1. a run through a point of another\'s piece: a crossing there', len(got) == 1 and got[0][2] == (2.0, 0.0), got)
check('1. ...of those two runs', len(got) == 1 and {got[0][0], got[0][1]} == {A, B}, got)
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(1.0, -1.0), (2.0, 0.0), (2.5, 1.0)]}
check('1. ...aslant as well', len(through(PL)) == 1, through(PL))

# 2. the recorded shape: one run along an edge to its corner, the other's place on that edge between
E0, E1 = (127.51, 88.98), (128.21, 88.93)
t = 0.34
V = (E0[0] + t * (E1[0] - E0[0]), E0[1] + t * (E1[1] - E0[1]))
PL = {A: [(127.38, 88.44), E0, E1, E1, E1, (128.84, 89.43)], B: [(127.59, 88.38), V, (127.86, 89.40)]}
got = through(PL)
check('2. a run along an edge over another\'s place on it: a crossing at that place',
      len(got) == 1 and math.hypot(got[0][2][0] - V[0], got[0][2][1] - V[1]) < 1e-3, got)
check('2. ...which two pieces alone do not show',
      not any(LineString(PL[A][i:i + 2]).crosses(LineString(PL[B][j:j + 2]))
              for i in (0, 1, 4) for j in (0, 1)))
check('2. ...and the layout\'s count has it', len(crossings(PL)) == 1, crossings(PL))
PL[B] = [(127.0, 88.38), (127.2, 88.9), (127.3, 89.40)]
check('2. ...none for a run that keeps to its own side of the first',through(PL) == [] and crossings(PL) == [], crossings(PL))

# 3. a touch: back to the side it came from
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(1.0, -1.0), (2.0, 0.0), (3.0, -1.0)]}
check('3. a run that touches and turns back: none', through(PL) == [], through(PL))
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(1.0, 1.0), (2.0, 0.0), (3.0, 1.0)]}
check('3. ...on the other side too', through(PL) == [], through(PL))

# 4. an end on the other's piece
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(2.0, -1.0), (2.0, 0.0)]}
check('4. a run that ends on the other\'s piece: none', through(PL) == [], through(PL))
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(2.0, 0.0), (2.0, 1.0)]}
check('4. ...or starts there', through(PL) == [], through(PL))
PL = {A: [(2.0, 0.0), (4.0, 0.0)], B: [(2.0, -1.0), (2.0, 0.0), (2.0, 1.0)]}
check('4. ...a run past the other\'s own end: none', through(PL) == [], through(PL))

# 5. two corners on one point
PL = {A: [(0.0, 0.0), (2.0, 0.0), (3.0, 1.0)], B: [(2.0, -1.0), (2.0, 0.0), (2.0, 1.0)]}
got = through(PL)
check('5. two corners on one point, each through the other: one crossing', len(got) == 1 and got[0][2] == (2.0, 0.0), got)
PL = {A: [(0.0, 0.0), (2.0, 0.0), (0.0, 1.0)], B: [(4.0, -1.0), (2.0, 0.0), (4.0, 1.0)]}
check('5. two corners that only meet: none', through(PL) == [], through(PL))
check('5. ...in the layout\'s count as well', crossings(PL) == [], crossings(PL))

# 6. along the other for a stretch
PL = {A: [(0.0, 0.0), (6.0, 0.0)], B: [(1.0, -1.0), (2.0, 0.0), (4.0, 0.0), (5.0, 1.0)]}
got = through(PL)
check('6. along the other and off on the far side: crossed, read once where the stretch starts',
      len(got) == 1 and got[0][2] == (2.0, 0.0), got)
check('6. ...once in the layout', len(crossings(PL)) == 1, crossings(PL))
PL[B] = PL[B][::-1]
got = through(PL)
check('6. ...the same run read the other way round', len(got) == 1 and got[0][2] == (4.0, 0.0), got)
PL = {A: [(0.0, 0.0), (6.0, 0.0)], B: [(1.0, -1.0), (2.0, 0.0), (4.0, 0.0), (5.0, -1.0)]}
check('6. along the other and back off the side it came from: none', through(PL) == [], through(PL))

# 7. one lane, or two layers
PL = {('a', 0): [(0.0, 0.0), (4.0, 0.0)], ('a', 1): [(2.0, -1.0), (2.0, 0.0), (2.0, 1.0)]}
check('7. two runs of one lane: never', through(PL) == [] and crossings(PL) == [], crossings(PL))
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(2.0, -1.0), (2.0, 0.0), (2.0, 1.0)]}
check('7. two layers: never', through(PL, {A: 0, B: 1}) == [] and crossings(PL, {A: 0, B: 1}) == [])

# 8. the layout's count
C = ('c', 0)
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(2.0, -1.0), (2.0, 0.0), (2.0, 1.0)], C: [(3.0, -1.0), (3.0, 1.0)]}
got = crossings(PL)
check('8. a crossing through a point beside one of two pieces: both counted, each once',
      len(got) == 2 and sorted(c[2] for c in got) == [(2.0, 0.0), (3.0, 0.0)], got)
PL = {A: [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)], B: [(2.0, -1.0), (2.0, 0.0), (2.0, 1.0)]}
check('8. one place read from both runs: once', len(crossings(PL)) == 1, crossings(PL))
PL = {A: [(0.0, 0.0), (4.0, 0.0)], B: [(2.0, -1.0), (2.0, 1.0)]}
check('8. two pieces across each other, no point of either on the other: once, as before',
      len(crossings(PL)) == 1 and through(PL) == [], crossings(PL))
check('8. same_layer_crossings reads through_points', 'in through_points(PL, segs, at, tree,' in SRC)

# 9. one run tried another way in a layout that stands: as many crossings as the layout with it there has
rng, tried, some = np.random.default_rng(9), [], 0
for turn in range(40):
    grid = lambda n: [tuple(q) for q in rng.integers(0, 9, (n, 2)).astype(float).tolist()]         # noqa: E731 (points on points of others, runs along others)
    PL = {(f'n{i}', k): grid(int(rng.integers(2, 7))) for i in range(9) for k in range(2)}
    layer = {k: int(rng.integers(0, 3)) for k in PL}
    ns = {'math': math, 'np': np, 'shapely': shapely, 'LineString': LineString, 'KEYS': list(PL), 'RUN': {k: {'L': layer[k]} for k in PL}, 'layout': lambda PL=PL: PL}
    take(ns, 'through_points', 'same_layer_crossings', 'Standing')
    stand = ns['Standing']()
    for key in list(PL)[::5]:
        line = grid(5)
        want = len(ns['same_layer_crossings']({**PL, key: line}))
        tried.append(stand.with_run(key, line) == want and stand.with_run(key, PL[key]) == len(stand.xs))
        some += want > 0
check('9. a run tried another way: the crossings of the layout with it there, those of the others not asked again', all(tried) and some > 100, (tried.count(False), len(tried), some))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
