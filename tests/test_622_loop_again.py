#!/usr/bin/env python3
"""Which stopped loop is given repaired ends and run again (awx/whole_route.py: repaired).

  python3 tests/test_622_loop_again.py

1. stopped at crowded ends (exit 4): the ends repaired where they stand; where that moves nothing, a small part in the lanes' way moved;
2. not converging (3), passed (0) or with no plan (1): neither is asked, and there is no second loop;
3. the chain asks this and nothing else before it runs a loop again.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import whole_route as WR  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def ask(rc, ends, part):
    asked = []
    was = WR.repair_ends, WR.repair_passives
    WR.repair_ends = lambda *a: asked.append('ends') or ends
    WR.repair_passives = lambda *a: asked.append('part') or part
    try:
        return WR.repaired(rc, 'D', 'L', {}, [], print), asked
    finally:
        WR.repair_ends, WR.repair_passives = was


check('1. crowded ends: the ends repaired', ask(4, 'E', 'P') == ('E', ['ends']), ask(4, 'E', 'P'))
check('1. ...where that moves nothing, the part in the way', ask(4, None, 'P') == ('P', ['ends', 'part']), ask(4, None, 'P'))
check('1. ...where neither moves, no second loop', ask(4, None, None) == (None, ['ends', 'part']), ask(4, None, None))
for rc, what in ((3, 'not converging'), (0, 'passed'), (1, 'no plan')):
    check(f'2. {what}: nothing asked, no second loop', ask(rc, 'E', 'P') == (None, []), ask(rc, 'E', 'P'))
src = open(os.path.join(ROOT, 'awx', 'whole_route.py')).read()
check('3. the chain asks this alone', src.count('rep_ = repaired(rc, d, loopd, as_read(env), sub, say)') == 1 and src.count('repair_ends(d, loopd, env, sub, say)') == 1 and src.count('repair_passives(d, loopd, env, say)') == 2, None)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
