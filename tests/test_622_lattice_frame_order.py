#!/usr/bin/env python3
"""Two lanes of a bus between two arrays are out of order by the FRAME's own orders (awx/lattice_group.py:
frame_order, frame_crossed).

  python3 tests/test_622_lattice_frame_order.py

The lanes' route (whole_frame) unrolls a bus's teeth round the source from its far face's cut and its berths round the
destination from its far face's, the other way round, and two lanes cross where the two orders disagree. The lattice
judged two lanes by each one's place against the place facing its other end, the short way round: between two arrays
a few millimetres apart those places crowd onto one stretch of each array and say little of the order the route lays
the lanes in -- a bus of 38 lanes was handed ends its route's first plan priced at 1130 vias-worth, and 538 judged by
the frame's orders.

frame_order(s, cut, P, arriving): a place s round an array of perimeter P, unrolled from the cut.
frame_crossed(here_k, here_j, there_k, there_j): two lanes out of order.

1. the source unrolled one way round from its cut: the cut 0, just past it small, just before it last;
2. the destination the other way round;
3. both arrays read so, a bus whose lanes keep their order from one array to the other reads one order at both;
4. two lanes in one order at both ends: not crossed; in two: crossed -- whichever is asked first;
5. lanes either side of a cut stand at the two ends of the order, not next to each other -- crossed only where their
   other ends' order disagrees;
6. a lane against itself, or two at one place: never crossed.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
from lattice_group import frame_crossed, frame_order  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


P = 100.0

# 1. the source, one way round from its cut
check('1. the source: its cut first', frame_order(10.0, 10.0, P, False) == 0.0, frame_order(10.0, 10.0, P, False))
check('1. ...a place just past it next', abs(frame_order(12.0, 10.0, P, False) - 2.0) < 1e-12)
check('1. ...a place just before it last', abs(frame_order(8.0, 10.0, P, False) - 98.0) < 1e-12)

# 2. the destination, the other way round
check('2. the destination: its cut first', frame_order(60.0, 60.0, P, True) == 0.0)
check('2. ...a place just BEFORE it next', abs(frame_order(58.0, 60.0, P, True) - 2.0) < 1e-12)
check('2. ...a place just past it last', abs(frame_order(62.0, 60.0, P, True) - 98.0) < 1e-12)

# 3. a bus keeping its order: lanes A, B, C leave the source at 20, 30, 40 (after its cut at 10, going round) and
# arrive at the destination at 50, 40, 30 (before its cut at 60: the other way round) -- the same order at both
src = {'A': 20.0, 'B': 30.0, 'C': 40.0}
dst = {'A': 50.0, 'B': 40.0, 'C': 30.0}
o_s = sorted(src, key=lambda n: frame_order(src[n], 10.0, P, False))
o_d = sorted(dst, key=lambda n: frame_order(dst[n], 60.0, P, True))
check('3. a bus that keeps its order reads one order at both arrays', o_s == o_d == ['A', 'B', 'C'], (o_s, o_d))


def crossed(a, b, src, dst):
    return frame_crossed(frame_order(src[a], 10.0, P, False), frame_order(src[b], 10.0, P, False),
                         frame_order(dst[a], 60.0, P, True), frame_order(dst[b], 60.0, P, True))


# 4. in one order at both ends, and in two
check('4. two lanes in one order at both ends: not crossed', not crossed('A', 'C', src, dst))
dst2 = dict(dst, A=30.0, C=50.0)
check('4. ...in two orders: crossed', crossed('A', 'C', src, dst2))
check('4. ...whichever is asked first', crossed('C', 'A', src, dst2) and not crossed('C', 'A', src, dst))

# 5. either side of a cut: a lane just past the source's cut (11) and one just before it (9) stand first and last
src5 = {'X': 11.0, 'Y': 9.0}
check('5. lanes either side of the cut: the two ends of the order',
      frame_order(src5['X'], 10.0, P, False) < 5.0 < 95.0 < frame_order(src5['Y'], 10.0, P, False))
dst5 = {'X': 59.0, 'Y': 61.0}           # (the destination's: X first, Y last -- the same order)
check('5. ...in one order at both arrays: not crossed', not crossed('X', 'Y', src5, dst5))
check('5. ...in two: crossed', crossed('X', 'Y', src5, {'X': 61.0, 'Y': 59.0}))

# 6. never against itself
check('6. a lane against itself: never crossed', not crossed('A', 'A', src, dst2))
check('6. two at one place: never crossed', not frame_crossed(5.0, 5.0, 1.0, 9.0))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
