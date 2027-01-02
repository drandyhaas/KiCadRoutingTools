#!/usr/bin/env python3
"""A track runs in the eight directions, 45 degrees apart (py_router/eight_ways.py), and so does the copper the search of the ends lays where no lattice leads it.

  python3 tests/test_622_eight_ways.py

A pad of another part, a net's next pad close by, the way from one lattice over to the next, the first piece of a pair from its pads: each was one straight track from point to point,
at whatever angle the two happened to stand. This pins:

1. eight_ways.straight, turn_of, turns, length: two ways between two points, a diagonal run and a straight one in either order, of one length; one where the line between them is one of the eight
   directions itself;
2. eight_ways.drawn, tracks: a step a hair off its direction runs straight but for a jog in its middle, one track a straight run, its ends where they were;
3. pairs.end_legs: a pair's legs from its tips to where the router takes over, each piece in one of the eight directions, no turn over 45 degrees, no nearer each other than they may;
4. one_sides.Over: the ways over from one lattice to the next, by the turns that are clear, none where none is; asked what lies across them as a lane's ways between two parts are.
(The field as it is drawn: tests/test_622_group_one_queue.py #10. The ways of a pad: tests/test_622_lattice_pad_agents.py #6.)
"""
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import eight_ways as EW  # noqa: E402

BAD = []


def check(what, got, want=True):
    print(f'{"ok  " if got == want else "FAIL"} {what}' + ('' if got == want else f': {got}, wanted {want}'))
    if got != want:
        BAD.append(what)


def eight(pts):
    """whether each piece of the way through `pts` runs in one of the eight directions"""
    return all(EW.straight(a, b, 1.001 * EW.HAIR) for a, b in zip(pts, pts[1:]))


def long(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


# ---- 1
u, t = (1.0, 2.0), (4.0, 1.0)
check('1. two ways, the diagonal first and the straight first', EW.turn_of(u, t), [(2.0, 1.0), (3.0, 2.0)])
check('1. ...both as long as length says', [round(long([u, v, t]) - float(EW.length(u, t)), 9) for v in EW.turn_of(u, t)], [0.0, 0.0])
check('1. none to turn where the line is one of the eight itself', [EW.turn_of((0, 0), q) for q in ((3, 0), (0, -2), (2, -2))], [[(3, 0)], [(0, -2)], [(2, -2)]])
check('1. which lines run in one of them', [EW.straight((1, 1), q) for q in ((1, 5), (-3, 1), (4, -2), (4, 2), (4, 1.01))], [True, True, True, False, False])
T = np.array([(4.0, 1.0), (1.0, 5.0), (2.5, 3.5), (0.3, 7.0), (-2.0, 1.5)])
at, one = EW.turns(u, T)
check('1. the same to many points at once', [[tuple(at[k, i]) for k in ((0,) if one[i] else (0, 1))] for i in range(len(T))], [[tuple(map(float, v)) for v in EW.turn_of(u, q)] for q in T.tolist()])

# ---- 2
way = [(0.0, 0.0), (0.4, 0.02), (0.8, 0.02), (1.2, 0.0), (1.2, 0.4)]
got = EW.drawn(way)
check('2. each step a hair aside is straight but for a jog', (eight(got), [q for q in way if q not in got], got[1:3]), (True, [], [(0.19, 0.0), (0.21, 0.02)]))
check('2. ...no longer than the jogs make it', round(long(got) - 1.6, 4), round(4 * 0.02 * (math.sqrt(2) - 1) / 2, 4))
its = EW.tracks(way, 0.1, 'F.Cu', 7, leg='x')
check('2. ...one track a straight run', ([q['start'] for q in its] + [its[-1]['end']] == [(0.0, 0.0), (0.19, 0.0), (0.21, 0.02), (0.99, 0.02), (1.01, 0.0), (1.2, 0.0), (1.2, 0.4)],
                                                 {(q['width'], q['layer'], q['net_id'], q['leg']) for q in its}), (True, {(0.1, 'F.Cu', 7, 'x')}))
rnd = np.random.default_rng(5)
some = [[tuple(q) for q in rnd.uniform(-1, 1, (4, 2)).tolist()] for _ in range(500)]
check('2. any way at all', all(eight(EW.drawn(w)) and all(q in EW.drawn(w) for q in w) for w in some))

# ---- 3
import pairs  # noqa: E402
half, apart, grid = 0.115, 0.23, 0.05
tips, esc = ((0.0, 0.2), (0.0, -0.2)), (1.0, 0.0)
all_, laid = 0, []
for i in range(4, 20):
    for j in range(-6, 7):
        for h in ((1, 0), (1, 1), (1, -1)):
            legs = pairs.end_legs(tips, esc, (i * grid, j * grid + 0.013), h, half, apart, grid, 1.0)
            all_ += 1
            if legs is not None:
                laid.append((legs, h))
turns = lambda pts, h: [max(0.0, 1.0 - (a[0] * b[0] + a[1] * b[1]) / math.hypot(*a) / math.hypot(*b)) for d in ([(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:])] + [h],)          # noqa: E731
                        for a, b in zip(d, d[1:])]
check('3. a pair\'s legs to the router\'s start: many of them, each piece in the eight directions', (len(laid) > all_ // 5, all(eight(p) for legs, _h in laid for p in legs)), (True, True))
check('3. ...no turn over 45 degrees, no nearer each other than they may', (max(v for legs, h in laid for p in legs for v in turns(p, h)) <= 1 - math.sqrt(0.5) + 1e-6,
                                                                              min(pairs.poly_dist(*legs) for legs, _h in laid) >= apart - 1e-9), (True, True))

# ---- 4
import lane_ways  # noqa: E402
import one_sides as SI  # noqa: E402
P, Q = np.array([(0.0, 0.0), (0.0, 0.4)]), np.array([(0.2, 0.1), (0.2, 0.4)])
W = SI.Over(['F.Cu', 'B.Cu'], P, Q, {('F.Cu', 0, 0): (0.1, 0.1), ('B.Cu', 1, 1): (0.2, 0.4)})
check('4. a way over by its turn, one that needs none, none where none is clear',
      [None if w is None else w.tolist() for w in (W.points('F.Cu', 0, 0), W.points('B.Cu', 1, 1), W.points('B.Cu', 0, 0), W.points('F.Cu', 0, 0, True))],
      [[[0.0, 0.0], [0.1, 0.1], [0.2, 0.1]], [[0.0, 0.4], [0.2, 0.4]], None, None])
check('4. ...as long as it is drawn', (round(float(W.length('F.Cu')[0, 0]), 6), bool(W.length('F.Cu')[0, 1] >= lane_ways.NONE), bool((W.length('F.Cu', True) >= lane_ways.NONE).all())),
      (round(long([(0, 0), (0.1, 0.1), (0.2, 0.1)]), 6), True, True))
table = lambda got: None if got is None else np.unpackbits(got, axis=1, count=2).astype(bool).tolist()           # noqa: E731  (a bit for each way)
check('4. ...met by a line across it', table(W.cross('F.Cu', np.array([[0.15, 0.0, 0.15, 0.2]]))), [[True, False], [False, False]])
meets = lambda L, hit, r=False: table(W.meets(L, hit, r))           # noqa: E731
check('4. ...asked as a lane\'s ways between two parts are, what lies across it or stands beside it: the way it is, whichever of its pieces',
      [meets('F.Cu', lane_ways.lies_across(np.array([[0.15, 0.0, 0.15, 0.2]]))), meets('F.Cu', lane_ways.lies_across(np.array([[0.0, 0.1, 0.1, 0.0]]))), meets('B.Cu', lane_ways.lies_across(np.array([[0.1, 0.3, 0.1, 0.5]]))),
       meets('F.Cu', lane_ways.runs_beside(np.array([[0.2, 0.15]]), np.array([0.06]))), meets('F.Cu', lane_ways.runs_beside(np.array([[0.2, 0.15]]), np.array([0.04])))],
      [[[True, False], [False, False]], [[True, False], [False, False]], [[False, False], [False, True]], [[True, False], [False, False]], None])
check('4. ...none where nothing does, nor of a way round', (meets('B.Cu', lane_ways.lies_across(np.array([[0.1, 0.0, 0.1, 0.2]]))), meets('F.Cu', lane_ways.lies_across(np.array([[0.15, 0.0, 0.15, 0.2]])), True)), (None, None))
least = SI.Passing(W, []).least('F.Cu', [], [(2.0, [((7,), np.array([[0.15, 0.0, 0.15, 0.2]]), lane_ways.lies_across)])])
check('4. ...so what a way there puts off is told of all of them at once', [round(float(v), 6) for v in np.asarray(least)[0]], [2.0, SI.OS.SHUT])
check('4. ...a point every tenth of a millimetre', max(math.dist(a, b) for a, b in zip(W.drawn('F.Cu', 0, 0), W.drawn('F.Cu', 0, 0)[1:])) <= 0.15)

print('FAIL: ' + '; '.join(BAD) if BAD else 'PASS: no track at an odd angle')
sys.exit(1 if BAD else 0)
