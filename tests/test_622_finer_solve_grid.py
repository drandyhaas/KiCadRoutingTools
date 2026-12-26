#!/usr/bin/env python3
"""A bus whose lanes have no plan on the solve's grid is asked for once more on a finer one (awx/whole_solve.py: GRID, FINER, main).

  python3 tests/test_622_finer_solve_grid.py

The solve's places are a fifth of the lane pitch apart, and two crossings of one lane stand one such step apart at least, on whatever layers they are: a lane that
crossed eighteen others in three pitches of the trunk needed sixteen steps and had fifteen. The bus had no plan at once, three of its lanes were left to the router, and
half a step more of room, or a grid a sixth finer, had a plan proved in two seconds.

The solve itself is stood in for here: what main asks of it, and what it makes of the answers.
1. proven to have no plan: asked again on the finer grid, and that plan is the round's;
2. ...none there either: the diagnosis is of the finer grid's model, not of the coarse one's want of steps;
3. no plan found and none ruled out (its time was up), or a plan at once: nothing asked on another grid;
and in the solve: 4. a plan carries its grid, a re-solve from it and the coupled solve of it take it, and no root proved on one grid is a floor on another.
"""
import contextlib
import io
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


def ask(plans, none):
    """(what main asked and on which grid, its exit) of a solve that answers `plans` {how fine: the plan or None}; `none`: that there is none is proved"""
    asked = []

    def solve(ctx, dest, cuts=(), hist=(), hint=None, soft_cuts=(), crowd=False, check=False, fine=1, **_k):
        what = 'crowd' if crowd else 'rules' if check else 'plan'
        asked.append((what, fine))
        J = plans.get(fine) if what == 'plan' else {}
        ws.STATUS.clear()
        ws.STATUS.update(plan=J is not None, none=J is None and none)
        return J
    was, env = (ws.solve, ws.whole_ctx, sys.argv), {k: os.environ.get(k) for k in ('SOLVE_CROWD', 'DEST')}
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
    return asked, code


F = ws.FINER
got = ask({F: {'cross': {}}}, True)
check('1. no plan, proved: asked again on the finer grid, and that is the plan', got == ([('plan', 1), ('plan', F)], 0), got)
got = ask({}, True)
check('2. none there either: diagnosed on the finer grid', got == ([('plan', 1), ('plan', F), ('crowd', F), ('rules', F)], 1), got)
got = ask({}, False)
check('3. none found, none ruled out: diagnosed as it was asked', got == ([('plan', 1), ('crowd', 1), ('rules', 1)], 1), got)
got = ask({1: {'cross': {}}}, True)
check('3. a plan at once: nothing else asked', got == ([('plan', 1)], 0), got)
src = {f: open(os.path.join(ROOT, 'awx', f + '.py'), encoding='utf-8').read() for f in ('whole_solve', 'whole_joint')}
check('4. a re-solve reads the grid of the plan it starts from, and a plan on a finer grid says so',
      "fine = max(fine, json.load(fh_).get('fine') or 1)" in src['whole_solve'] and "J['fine'] = fine" in src['whole_solve'])
check('4. the coupled solve builds each bus on the grid its own plan is on', "fine=json.load(open(r['solve'])).get('fine') or 1)" in src['whole_joint'])
check('4. the grid is in what a root is recognised by', '+ [fine] * (fine > 1)' in src['whole_solve'])
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
