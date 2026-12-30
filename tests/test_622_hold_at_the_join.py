#!/usr/bin/env python3
"""A lane whose tooth and berth stand a few columns apart: the hold before its berth gives way where its two pieces are joined (awx/corridor.py: let_the_join_go).

  python3 tests/test_622_hold_at_the_join.py

A lane that ends round a corner is two pieces in the geometry's linear program, one in the trunk's columns and one in the ring's, their offsets joined by an equality. It
leaves its tooth and arrives at its berth over a hold of some columns, whose offsets are fixed. Two pairs to a capacitor beside a ball array had one column of trunk, the
tooth's, and a ring so short that the hold reached its first: two fixed offsets 0.1 mm apart and an equality between them, a program with no solution, and the bus was laid
nothing.

1. both held: the ring's hold is taken off, whatever else is held stays
2. the ring's piece is its berth's one column: the trunk's hold is taken off
3. a tooth and a berth, each alone in its piece: both stay
4. one of them free, or both: nothing is taken off
5. the program with such a lane: no solution as it was, with the hold let go the join holds to the last digit
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]

import numpy as np  # noqa: E402
from corridor import let_the_join_go  # noqa: E402

BAD = []


def check(what, got, want):
    print(f"  {'ok  ' if got == want else 'FAIL'} {what}" + ('' if got == want else f': {got}, not {want}'))
    if got != want:
        BAD.append(what)


def left(held, trunk, ring):
    held = dict(held)
    let_the_join_go(held, trunk, ring)
    return sorted(held)


HELD = {0: 4.18, 1: 0.01, 2: 0.01, 3: 0.01}
check('1. the ring gives way', left(HELD, (0, False), (1, True)), [0, 2, 3])
check('1. ...and first where both could', left(HELD, (0, True), (1, True)), [0, 2, 3])
check('2. a berth stays, the trunk gives way', left(HELD, (0, True), (1, False)), [1, 2, 3])
check('3. a tooth and a berth stay', left(HELD, (0, False), (1, False)), [0, 1, 2, 3])
check('4. a free column: nothing to let go', [left(HELD, (0, True), (7, True)), left(HELD, (7, True), (1, True)), left(HELD, (7, True), (8, True))], [[0, 1, 2, 3]] * 3)


def solved(held):
    """the offsets of a trunk's one column and of a ring's three, joined by ring = trunk - 4.27, the way as short as it can be"""
    from scipy.optimize import linprog
    n = 4
    rows, rhs = [], []
    for a, b in ((1, 2), (2, 3)):                      # (columns 4 and 5: what the ring moves from one column to the next)
        for s in (1, -1):
            r = np.zeros(n + 2)
            r[a], r[b], r[n + a - 1] = s, -s, -1
            rows.append(r)
            rhs.append(0.0)
    join = np.zeros(n + 2)
    join[1], join[0] = 1, -1
    got = linprog([0] * n + [1, 1], A_ub=rows, b_ub=rhs, A_eq=[join], b_eq=[-4.27], bounds=[held[j] if j in held else (-9, 9) for j in range(n)] + [(0, None)] * 2)
    return got.status, None if got.x is None else [round(float(v), 6) for v in got.x[:n]]


fixed = {j: (v, v) for j, v in HELD.items()}
check('5. both held: no solution', solved(fixed)[0], 2)
let_the_join_go(fixed, (0, False), (1, True))
check('5. let go: joined, and straight on to its berth from the next column', solved(fixed), (0, [4.18, -0.09, 0.01, 0.01]))
print('PASS' if not BAD else f'FAIL: {BAD}')
sys.exit(1 if BAD else 0)
