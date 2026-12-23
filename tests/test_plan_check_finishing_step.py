#!/usr/bin/env python3
"""route_plan_check reads `route.py --rails-only` as the finishing step it is: no route step, and the last command.

  1. a chain that ends route.py, then --rails-only: accepted;
  2. --rails-only before a route step: refused by R22 alone, naming its place;
  3. it does not stand for the closing route step: after a diff step and no route.py, R04 still refuses the chain; after
     a route step that defers its audits, R20 does;
  4. lineage_scope: it asks for no net, so a chain's scope is what its route steps ask for.

    python3 tests/test_plan_check_finishing_step.py
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'tests', 'stress'), os.path.join(ROOT, 'py_router')]
from test_plan_check_defer_audits import BOARD, CHECKER, VERIFY  # noqa: E402
from run_utils import evidence  # noqa: E402

fails = []
ROUTE = "python3 -X utf8 py_router/route.py {a} {b} --nets '*' --power-nets GND"
RAILS = 'python3 -X utf8 py_router/route.py {a} {b} --rails-only'
DIFF = "python3 -X utf8 py_router/route_diff.py {a} {b} --nets '*'"


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        fails.append(msg)


def verdict(d, name, *steps):
    """(exit code, {rule that failed}, the text) of the checker on a chain of these steps"""
    boards = [f'{d}/s{k}.kicad_pcb' for k in range(len(steps))] + [f'{d}/final.kicad_pcb']
    path = os.path.join(d, name)
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(f'set -e\ncd {ROOT}\npython3 -X utf8 py_router/copy_board.py {BOARD} {d}/s0.kicad_pcb\n'
                + ''.join(s.format(a=boards[k], b=boards[k + 1]) + '\n' for k, s in enumerate(steps))
                + VERIFY.format(d=d))
    r = subprocess.run([sys.executable, '-X', 'utf8', CHECKER, evidence(path, name)], capture_output=True, text=True,
                       encoding='utf-8', errors='replace', cwd=ROOT, timeout=120)
    assert 'Traceback' not in r.stdout + r.stderr, r.stdout + r.stderr
    return r.returncode, {ln.split()[1] for ln in r.stdout.splitlines() if ln.strip().startswith('FAIL')}, r.stdout


with tempfile.TemporaryDirectory() as d:
    rc, failed, _t = verdict(d, 'last.sh', ROUTE, RAILS)
    ok(rc == 0 and not failed, f'1. the finishing step after the closing route step: {sorted(failed)}')
    rc, failed, t = verdict(d, 'early.sh', RAILS, ROUTE)
    ok(failed == {'R22'} and 'command 2 of 3' in t, f'2. a route step after it: {sorted(failed)}')
    _rc, failed, _t = verdict(d, 'diff.sh', ROUTE, DIFF, RAILS)
    ok('R04' in failed, f'3. it closes no chain that ends on a diff step: {sorted(failed)}')
    _rc, failed, _t = verdict(d, 'defer.sh', ROUTE + ' --defer-audits', RAILS)
    ok('R20' in failed, f'3. ...and runs no audit a route step deferred: {sorted(failed)}')

import lineage_scope as ls  # noqa: E402
ok(ls._route_scope({'rails_only': True}, None) == ('none', set(), ''), '4. it asks for no net')
print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
