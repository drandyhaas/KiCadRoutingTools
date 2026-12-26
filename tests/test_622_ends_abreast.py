#!/usr/bin/env python3
"""Two lanes' ends nearer to one another than the lanes' pitch are kept on two layers by the lanes' solve (awx/whole_solve.abreast).

  python3 tests/test_622_ends_abreast.py

1. of ends 0.20 mm and 0.25 mm apart at a pitch of 0.225 the first two are named, whichever leg of a pair it is that stands so, and never two ends
   of one lane;
2. what the fan-out laid on one layer already stays as it is; two it laid on two layers may not come to one (as_laid).
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
try:
    import whole_solve as WS  # noqa: E402
except ImportError as e:
    print('SKIP:', e)
    sys.exit(77)

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


at = {('a', 1): [(10.0, 5.0)], ('b', 1): [(10.0, 5.2)], ('c', 1): [(10.0, 5.45)], ('P', 1): [(10.0, 6.0), (10.0, 5.65)], ('a', 0): [(0.0, 5.0)], ('b', 0): [(0.0, 9.0)], ('d', 0): [(0.0, 5.05)], ('d', 1): [(0.0, 5.05)]}
got = WS.abreast(at, 0.225)
check('1. the two 0.20 mm apart, and the lane beside a pair\'s second leg', {frozenset(p) for p in got} == {frozenset((('a', 1), ('b', 1))), frozenset((('c', 1), ('P', 1))), frozenset((('a', 0), ('d', 0))), frozenset((('a', 0), ('d', 1)))}, got)
check('1. ...never the two ends of one lane', all(a[0] != b[0] for a, b in got))
on = {('a', 1): 'In4.Cu', ('b', 1): 'In5.Cu', ('c', 1): 'In2.Cu', ('P', 1): 'In2.Cu'}
ban, sep = WS.as_laid({}, [(('a', 1), ('b', 1)), (('c', 1), ('P', 1))], on.get, lambda k: True)
check('2. two laid on two layers are kept apart, two laid on one stay', sep == [(('a', 1), ('b', 1))] and not ban, (ban, sep))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
