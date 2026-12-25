#!/usr/bin/env python3
"""The room a ring's column has is the room on the ring's own side of the destination (awx/whole_frame.py: own_side; read by the solve's part gates and by its passages' columns).

  python3 tests/test_622_ring_side.py

A free run across a ring's column was counted whole or not at all, by where its middle lies. A column that passes ahead of the destination is free to both sides: the
middle of so long a run may lie beyond the destination's centre, and a column with nothing on it had no room. Every lane of the ring was driven off its layer there.

1. a run on the ring's side of the centre whole, one beyond it not at all, one across it as far as the centre, whichever side the ring stands on;
2. the columns the passages are counted on: a long free run across the centre is a run of the ring's column, to the centre; a wall in it leaves the runs on the ring's side;
3. the solve's part gates count by the same reading.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import numpy as np  # noqa: E402

import whole_frame  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


# ---- 1: the destination's centre at offset -7 (the ring to its high side), then at +7
for sign in (1, -1):
    own = lambda a, b: (lambda r: r if r is None or sign > 0 else (-r[1], -r[0]))(whole_frame.own_side(*((a, b) if sign > 0 else (-b, -a)), -7.0 * sign))      # noqa: B023, E731
    side = 'high' if sign > 0 else 'low'
    check(f'1. (the ring to the {side} side) a run on its side is whole', own(-3.0, 9.0) == (-3.0, 9.0), own(-3.0, 9.0))
    check(f'1. ({side}) one beyond the centre is none of its', own(-20.0, -8.0) is None and own(-20.0, -7.0) is None, own(-20.0, -8.0))
    check(f'1. ({side}) one across the centre counts to the centre, wherever its middle lies', own(-60.0, 26.0) == (-7.0, 26.0) and own(-8.0, 26.0) == (-7.0, 26.0),
          (own(-60.0, 26.0), own(-8.0, 26.0)))

# ---- 2
OS_ = np.arange(-30.0, 15.0 + 1e-9, 0.05)
LINE = types.SimpleNamespace(P=np.zeros((1, 2)), S=np.zeros(1), d=np.array([[1.0, 0.0]]), nrm=np.array([[0.0, 1.0]]), seg_of=lambda s: 0, project_pt=lambda p: p)


def runs(ok, oc):
    """the runs of a column that is free where `ok` says, the destination's middle at `oc` (None: the trunk's)"""
    i = np.flatnonzero(np.diff(np.concatenate(([0], ok.astype(int), [0]))))
    free = [(float(OS_[a]), float(OS_[b - 1]), '' if a == 0 else 'the wall', '' if b == len(OS_) else 'the wall') for a, b in zip(i[::2], i[1::2])]
    C = types.SimpleNamespace(_cache={}, DCEN=(0.0, oc or 0.0), beside=types.SimpleNamespace(runs=lambda p, n, lo, hi: {0: free}))
    return whole_frame.Columns.column(C, 'T', LINE, 0.0, oc is not None)[0]


got = runs(np.ones(len(OS_), bool), -7.0)
check('2. a free column has one run, from the centre on', len(got) == 1 and abs(got[0][0] + 7.0) < 1e-9 and abs(got[0][1] - 15.0) < 1e-6, got)
ok_ = ~((OS_ > -1.0) & (OS_ < 2.0))
got = runs(ok_, -7.0)
check('2. a wall on the ring\'s side leaves a run on either side of it', [(round(a, 1), round(b, 1)) for a, b, *_w in got] == [(-7.0, -1.0), (2.0, 15.0)] and got[0][3] == got[1][2] == 'the wall', got)
got = runs(~((OS_ > -12.0) & (OS_ < -2.0)), -7.0)
check('2. what lies beyond the destination is none of the ring\'s', [(round(a, 1), round(b, 1)) for a, b, *_w in got] == [(-2.0, 15.0)], got)
got = runs(np.ones(len(OS_), bool), None)
check('2. the trunk\'s column has it all', len(got) == 1 and abs(got[0][0] + 30.0) < 1e-9, got)

# ---- 3
src = open(os.path.join(ROOT, 'awx', 'whole_solve.py')).read()
check('3. the part gates count by it', src.count('whole_frame.own_side(a_, b_, oc_) if ring_ else (a_, b_)') == 1)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
