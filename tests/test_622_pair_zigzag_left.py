#!/usr/bin/env python3
"""Where nothing but pairs' zigzags stands in the way of a plan of the lanes, that rule is left to the geometry and the bus is planned whole (awx/whole_solve.py, main).

  python3 tests/test_622_pair_zigzag_left.py

A pair's crossings of opposite ways stand a pair's turn apart (whole_solve.solve). Between two arrays a millimetre and a half apart a pair that four lanes cross one
way and one the other had no plan, though each ran on a layer of its own and the pair straight between its ends: the pair was left out of the bus, both its nets open.

The solve itself is stood in for here: what main asks of it, and what it makes of the answers.
1. a rules core of zigzags alone: asked once more with those pairs' rule left (`folds`), its plan is the round's, and no diagnosis is left behind;
2. ...with no plan then either: no plan, the diagnosis kept, as before;
3. a core that names another rule too, or none: not asked again;
4. a plan at the first asking: nothing else is asked.
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
try:
    import ortools  # noqa: F401
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)
os.environ.setdefault('ROUTE_LAYERS', 'F.Cu,In1.Cu,In2.Cu,B.Cu')
import whole_solve as ws  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def ask(rules, first=None, folded=None):
    """(what main asked, its exit, the files it left) of a solve that answers `first`, the diagnosis, the check's `rules`, and `folded` where a pair may fold"""
    asked = []

    def solve(ctx, dest, cuts=(), hist=(), hint=None, soft_cuts=(), crowd=False, check=False, core=False, rules=False, folds=(), **_k):
        asked.append('crowd' if crowd else 'rules' if check else ('folds', *folds) if folds else 'plan')
        ws.STATUS.clear()
        ws.STATUS['plan'] = False
        return {'crowded': ['P']} if crowd else {'rules': RULES} if check else folded if folds else first
    RULES, was = rules, (ws.solve, ws.whole_ctx, sys.argv)
    env = {k: os.environ.get(k) for k in ('SOLVE_CROWD', 'DEST')}
    os.environ.update(SOLVE_CROWD='1', DEST='D')
    with tempfile.TemporaryDirectory() as td:
        ws.solve, ws.whole_ctx, sys.argv = solve, types.SimpleNamespace(plan=lambda: (None, None)), ['whole_solve.py', os.path.join(td, 's.json')]
        code = 0
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                ws.main()
        except SystemExit as e:
            code = e.code
        finally:
            ws.solve, ws.whole_ctx, sys.argv = was
            for k, v in env.items():
                os.environ.pop(k) if v is None else os.environ.update({k: v})
        left = {f: json.load(open(os.path.join(td, f))) for f in sorted(os.listdir(td)) if f != 's.vals.json'}
    return asked, code, left


zz = [['P', 'zigzag'], ['Q', 'zigzag']]
got = ask(zz, folded={'plan': 1, 'folds': ['P', 'Q']})
check('1. nothing but zigzags in the way: asked again with those pairs left to the geometry, and that is the plan', got == (['plan', 'crowd', 'rules', ('folds', 'P', 'Q')], 0, {'s.json': {'plan': 1, 'folds': ['P', 'Q']}}), got)
got = ask(zz)
check('2. ...no plan then either: none, and its diagnosis', got[0][-1] == ('folds', 'P', 'Q') and got[1] == 1 and got[2] == {'s.crowded.json': {'crowded': ['P'], 'rules': zz}}, got)
for rules in ([['P', 'zigzag'], ['A', 'toothlay']], [['P', 'zigzag', 'room']], []):
    got = ask(rules, folded={'plan': 1})
    check(f'3. a core of {rules}: not asked again', got[0] == ['plan', 'crowd', 'rules'] and got[1] == 1, got)
got = ask(zz, first={'plan': 0})
check('4. a plan at once: nothing else asked', got == (['plan'], 0, {'s.json': {'plan': 0}}), got)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
