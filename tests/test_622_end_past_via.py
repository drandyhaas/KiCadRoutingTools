#!/usr/bin/env python3
"""A lane's end beside a via is no wall to the lanes' solve (awx/whole_cells.past_vias, mouth).

  python3 tests/test_622_end_past_via.py

An end 0.40 mm to the side of a via's line, a via of 0.45 mm, a track of 0.1 and a clearance of 0.105: 0.38 mm is what the copper asks, 0.42 the ring of grid
points the router blocks round it.
1. straight out the lane runs past the via all the way;
2. nearer than the copper asks it stops before the via, and where the end itself stands so it does not begin;
3. a pad ahead stops it a bar off the pad, whatever the via does;
4. an end that ends in a via of its own, no way out of its own, or with no via beside it, is read as before.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import whole_cells as WC  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


R, PLAIN, BAR, FAR, STEP = 0.225, 0.05 + 0.105, 0.05 + 0.105 + 0.0125, 1.5, 0.01
out = lambda vias, others=(), pt=(0.0, 0.0), d=(0, 1): WC.past_vias(vias, list(others), pt, d, PLAIN, BAR, FAR, STEP)          # noqa: E731
check('1. past a via 0.40 mm to its side, all the way', abs(out([(0.4, 0.3, R)]) - FAR) < 1e-9, out([(0.4, 0.3, R)]))
got = out([(0.3, 0.6, R)])
check('2. a via 0.30 mm to the side: it stops where the copper is 0.38 mm off', abs(got - (0.6 - (0.38 ** 2 - 0.3 ** 2) ** 0.5)) < 0.011, got)
check('2. ...and an end that stands nearer than that does not begin', out([(0.3, 0.1, R)]) == 0.0, out([(0.3, 0.1, R)]))
got = out([(0.4, 0.3, R)], [(-0.2, 1.0, 0.2, 1.4)])
check('3. a pad ahead stops it a bar off', abs(got - (1.0 - BAR)) < 0.011, got)
check('4. no via beside it, or no way straight out: as before', out([]) == 0.0 and out([(0.4, 0.3, R)], d=None) == 0.0 and out([(0.4, 0.3, R)], d=(0, 0)) == 0.0)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
