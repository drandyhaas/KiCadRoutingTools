#!/usr/bin/env python3
"""A via the embedding must set across other lanes takes those lanes round it (awx/whole_embed.py: lanes_round).

  python3 tests/test_622_lanes_round_via.py

The embedding sets a via whose planned place has no room at the nearest free place that keeps the plan's order
(site_in_order). Where there is none within reach -- the planned place inside a keep-out area, the lanes of the via's
own layers between it and the area's edge -- the via stands at the nearest free place all the same. Left at that, its
run began on the wrong side of the lanes between, and they stood across it on one layer for every round after.
lanes_round takes each such run's reference line round the via's new place, on the far side from the planned one.

A run is (lane, k); its 'ref' the line the embedding reads it from, its 'L' its layer.

1. a run of the via's layer between the planned place and the new one is taken round the new place: it no longer
   crosses the step, its line's farthest point a via's room beyond the place, the rest of its line as it was;
2. two runs between: the one crossed first stands nearer the via, the next a lane pitch beyond it, and the two do
   not cross;
3. a pair's run takes a pair's width more;
4. a run on neither of the via's two layers is left alone;
5. the via's own lane's runs are left alone;
6. a run the step crosses twice (there and back) is left alone;
7. a run the step does not reach is left alone;
8. a run crossed near its own end keeps that end.
"""
import ast
import math
import os

from shapely.geometry import LineString, Point

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = open(os.path.join(ROOT, 'awx', 'whole_embed.py')).read()

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


# lanes_round alone, out of the script (the script builds a board's whole embedding when it is imported)
fn = next((n for n in ast.parse(SRC).body if isinstance(n, ast.FunctionDef) and n.name == 'lanes_round'), None)
if fn is None:
    raise SystemExit('BROKEN TEST: awx/whole_embed.py has no lanes_round')
P_MIN, PP, ROOM = 0.2, 0.25, 0.3


def world(runs, pairs=()):
    """lanes_round over `runs` {(lane, k): (layer, [points])}: the via is ('V', 0), between its runs ('V', 0) on
    layer 0 and ('V', 1) on layer 1"""
    RUN = {k: {'L': L, 'ref': list(pts)} for k, (L, pts) in runs.items()}
    RUN.setdefault(('V', 0), {'L': 0, 'ref': [(-3.0, 0.0), (0.0, 0.0)]})
    RUN.setdefault(('V', 1), {'L': 1, 'ref': [(0.0, 0.0), (3.0, -1.0)]})
    ns = {'LineString': LineString, 'Point': Point, 'math': math, 'RUN': RUN, 'KEYS': sorted(RUN),
          'VS': {k[0]: ROOM + (PP / 2 if k[0] in pairs else 0.0) for k in RUN}, 'P_MIN': P_MIN, 'PP': PP,
          'prs': {n: None for n in pairs}}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), 'whole_embed.py', 'exec'), ns)
    return RUN, ns['lanes_round']


P, Q = (0.0, 0.0), (0.0, 1.0)                 # the planned place and the nearest free one, straight up
STEP = LineString([P, Q])
far = lambda pts: max(p_[1] for p_ in pts)     # how far up a line reaches

# 1. one run between, on the via's first layer
A = [(-4.0, 0.5), (4.0, 0.5)]
RUN, lanes_round = world({('A', 0): (0, A)})
got = lanes_round(('V', 0), P, Q)
ref = RUN[('A', 0)]['ref']
check('1. the run between is named', got == [('A', 0)], got)
check('1. ...its line no longer crosses the step', not STEP.crosses(LineString(ref)) and not STEP.intersects(LineString(ref)), ref)
check("1. ...its farthest point a via's room beyond the new place", abs(far(ref) - (Q[1] + ROOM)) < 1e-9, far(ref))
check('1. ...the rest of its line as it was', ref[0] == A[0] and ref[-1] == A[-1] and all(
    abs(p_[1] - 0.5) < 1e-9 for p_ in ref if abs(p_[0]) > 1.0 + ROOM + 1e-9), ref)

# 2. two runs between: the order they were crossed in is the order they stand in beyond the via
B = [(-4.0, 0.8), (4.0, 0.8)]
RUN, lanes_round = world({('A', 0): (0, A), ('B', 0): (1, B)})
got = lanes_round(('V', 0), P, Q)
ra, rb = RUN[('A', 0)]['ref'], RUN[('B', 0)]['ref']
check('2. both runs between are named, the first crossed first', got == [('A', 0), ('B', 0)], got)
check("2. ...the first a via's room beyond the place, the next a lane pitch beyond that",
      abs(far(ra) - (Q[1] + ROOM)) < 1e-9 and abs(far(rb) - (Q[1] + ROOM + P_MIN)) < 1e-9, (far(ra), far(rb)))
check('2. ...and the two do not cross', not LineString(ra).crosses(LineString(rb)), (ra, rb))

# 3. a pair's run stands a pair's width farther
RUN, lanes_round = world({('A', 0): (0, A), ('B', 0): (1, B)}, pairs=('B',))
lanes_round(('V', 0), P, Q)
check("3. a pair's run beyond a single's stands a pair's width more off the via",
      abs(far(RUN[('B', 0)]['ref']) - (Q[1] + ROOM + PP / 2 + P_MIN + PP)) < 1e-9, far(RUN[('B', 0)]['ref']))

# 4. another layer's run, 5. the via's own lane's, 6. crossed twice, 7. out of the step's reach
TWICE = [(-1.0, 0.3), (1.0, 0.3), (1.0, 0.6), (-1.0, 0.6)]
runs = {('C', 0): (2, A), ('D', 0): (0, TWICE), ('E', 0): (0, [(-4.0, 1.5), (4.0, 1.5)])}
RUN, lanes_round = world(runs)
was = {k: list(r['ref']) for k, r in RUN.items()}
got = lanes_round(('V', 0), P, Q)
check("4. a run on neither of the via's layers is left alone", RUN[('C', 0)]['ref'] == was[('C', 0)])
check("5. the via's own lane's runs are left alone", RUN[('V', 0)]['ref'] == was[('V', 0)] and RUN[('V', 1)]['ref'] == was[('V', 1)])
check('6. a run crossed there and back is left alone', RUN[('D', 0)]['ref'] == was[('D', 0)])
check('7. a run the step does not reach is left alone', RUN[('E', 0)]['ref'] == was[('E', 0)])
check('4-7. none of them named', got == [], got)

# 8. a run that ends just past the step keeps its end
SHORT = [(-4.0, 0.5), (0.2, 0.5)]
RUN, lanes_round = world({('A', 0): (0, SHORT)})
lanes_round(('V', 0), P, Q)
ref = RUN[('A', 0)]['ref']
check('8. a run crossed near its end keeps both its ends', ref[0] == SHORT[0] and ref[-1] == SHORT[-1], ref)
check("8. ...and still goes a via's room beyond the place", abs(far(ref) - (Q[1] + ROOM)) < 1e-9, far(ref))

# the embedding calls it where site_in_order found no place, for a single's via, before the via is moved
check('the embedding takes the lanes round where no place keeps the order (a single\'s via)',
      'VIA_ROUND[vk] = lanes_round(vk, VIA[vk], near)' in SRC and SRC.index('VIA_ROUND[vk] = lanes_round(vk, VIA[vk], near)')
      < SRC.index('VIA[vk] = near', SRC.index('VIA_ROUND[vk] = lanes_round(vk, VIA[vk], near)')))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
raise SystemExit(1 if BAD else 0)
