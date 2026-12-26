#!/usr/bin/env python3
"""route_plan_check reads `autoroute.py --finish` as the finishing command it is: no route step, and the last command.
So it reads `route.py --rails-only`, the one of its steps that widens the power tracks.

  1. a chain that ends route.py, then --finish --given the board it starts from, or a copy of it: accepted. Without the
     command, with --rails-only in its place, without --given, or with a board of the chain's own given: refused by R23 alone;
  2. either before a route step: refused by R22, naming its place;
  3. it does not stand for the closing route step: after a diff step and no route.py, R04 still refuses the chain; after
     a route step that defers its audits, R20 does;
  4. lineage_scope: it asks for no net, so a chain's scope is what its route steps ask for;
  5. a chain on a board shifted onto the routing grid, finished there and shifted back: accepted, the shift back being the
     last command and no copper; and after a bus step a fan-out may cross a plane at a price, as before one it may not.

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
FINISH = 'python3 -X utf8 py_router/autoroute.py {a} {b} --finish --given ' + BOARD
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
    rc, failed, _t = verdict(d, 'last.sh', ROUTE, FINISH)
    ok(rc == 0 and not failed, f'1. the finishing command after the closing route step: {sorted(failed)}')
    rc, failed, _t = verdict(d, 'copy.sh', ROUTE, FINISH.replace(BOARD, d + '/s0.kicad_pcb'))
    ok(rc == 0 and not failed, f'1. ...given the copy the chain starts on: {sorted(failed)}')
    for name, steps in (('none', (ROUTE,)), ('rails', (ROUTE, RAILS)), ('bare', (ROUTE, FINISH.split(' --given')[0])),
                        ('own', (ROUTE, FINISH.replace(BOARD, d + '/s1.kicad_pcb')))):
        _rc, failed, _t = verdict(d, name + '.sh', *steps)
        ok(failed == {'R23'}, f'1. {name}: refused by R23 alone: {sorted(failed)}')
    for step in (RAILS, FINISH):
        rc, failed, t = verdict(d, 'early.sh', step, ROUTE, FINISH)
        ok(failed == {'R22'} and 'command 2 of 4' in t, f'2. a route step after it: {sorted(failed)}')
    _rc, failed, _t = verdict(d, 'diff.sh', ROUTE, DIFF, FINISH)
    ok('R04' in failed, f'3. it closes no chain that ends on a diff step: {sorted(failed)}')
    _rc, failed, _t = verdict(d, 'defer.sh', ROUTE + ' --defer-audits', FINISH)
    ok('R20' in failed, f'3. ...and runs no audit a route step deferred: {sorted(failed)}')

with tempfile.TemporaryDirectory() as d:
    shift, back = (f'python3 -X utf8 py_router/board_frame.py {{a}} {{b}} --shift {m}0.04 {m}0.02' for m in ('', '-'))
    given = FINISH.replace(BOARD, d + '/s1.kicad_pcb')
    rc, failed, _t = verdict(d, 'shift.sh', shift, ROUTE, given, back)
    ok(rc == 0 and not failed, f'5. shifted, routed, finished, shifted back: {sorted(failed)}')
    _rc, failed, _t = verdict(d, 'shift_bare.sh', shift, ROUTE, back)
    ok(failed == {'R23'}, f'5. ...but not without the finishing command: {sorted(failed)}')
    pour = 'python3 -X utf8 py_router/route_planes.py {a} {b} --nets GND --plane-layers In1.Cu'
    bus = 'python3 -X utf8 awx/route_bus.py {a} {b} --rounds 1 --inproc'
    fan = ("python3 -X utf8 py_router/bga_fanout.py {a} --output {b} --component U1 --nets '*' '!GND' "
           '--layers F.Cu In1.Cu B.Cu --layer-costs 1.0 %s 1.0')
    cap = 'python3 -X utf8 py_placer/place_fanout_clearance.py {a} {b}'
    for name, steps, want in (('bus', (pour, bus, fan % '6.0', cap, ROUTE, FINISH), False), ('nobus', (pour, fan % '6.0', cap, ROUTE, FINISH), True),
                              ('shut', (pour, fan % '-1.0', cap, ROUTE, FINISH), False), ('free', (pour, bus, fan % '1.0', cap, ROUTE, FINISH), True)):
        _rc, failed, _t = verdict(d, name + '.sh', *steps)
        ok(('R17' in failed) == want, f'5. {name}: a fan-out over a poured layer {"refused" if want else "accepted"} by R17: {sorted(failed)}')

import lineage_scope as ls  # noqa: E402
ok(ls._route_scope({'rails_only': True}, None) == ('none', set(), ''), '4. it asks for no net')
print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
