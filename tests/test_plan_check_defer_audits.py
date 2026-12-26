#!/usr/bin/env python3
"""route_plan_check's R20: the chain's last route.py step must not pass
--defer-audits.

A route step with --defer-audits skips the end-of-run passes that only
disclose and leaves them to the next route step run without the flag, which
runs them once over the whole board. A chain whose last route step defers
ships a board none of them read.

  1. every route step deferring, the last included: refused by R20 alone,
     naming the last step and the steps whose audits it leaves owed;
  2. only the last deferring: refused;
  3. every step but the last deferring: accepted;
  4. no step deferring: accepted, as before;
  5. a retry route step after the full one that defers: refused (it is the
     last route step now).

    python3 tests/test_plan_check_defer_audits.py
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router')]
from run_utils import evidence  # noqa: E402

CHECKER = os.path.join(ROOT, '.claude', 'skills', 'plan-pcb-routing',
                       'scripts', 'route_plan_check.py')
BOARD = os.path.join(ROOT, 'tests', 'fixtures', 'run25', 'esp_prog_placed.kicad_pcb')
VERIFY = ('# python3 -X utf8 py_router/check_drc.py {d}/final.kicad_pcb\n'
          '# python3 -X utf8 py_router/check_connected.py {d}/final.kicad_pcb\n'
          '# python3 -X utf8 py_tools/check_orphan_stubs.py {d}/final.kicad_pcb\n')
ROUTE = "python3 -X utf8 py_router/route.py {a} {b} --nets {nets} --power-nets GND{flag}"

failures = []


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}{(': ' + detail) if detail and not cond else ''}")
    if not cond:
        failures.append(label)


def verdict(d, name, defers, nets=("'/A*'", "'/B*'", "'*'")):
    """(rc, failed rule ids, R20's reason lines) for a chain of route steps,
    step k passing --defer-audits where defers[k]."""
    boards = [f'{d}/s{k}.kicad_pcb' for k in range(len(defers))] + [f'{d}/final.kicad_pcb']
    steps = ''.join(ROUTE.format(a=boards[k], b=boards[k + 1], nets=nets[min(k, len(nets) - 1)],
                                 flag=' --defer-audits' if df else '') + '\n'
                    for k, df in enumerate(defers))
    path = os.path.join(d, name)
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(f'set -e\ncd {ROOT}\n'
                 f'python3 -X utf8 py_router/copy_board.py {BOARD} {d}/s0.kicad_pcb\n'
                 + steps
                 + f'python3 -X utf8 py_router/autoroute.py {d}/final.kicad_pcb {d}/finished.kicad_pcb --finish --given {BOARD}\n'
                 + VERIFY.format(d=d))
    evidence(path, name)
    r = subprocess.run([sys.executable, '-X', 'utf8', CHECKER, path],
                       capture_output=True, text=True, encoding='utf-8',
                       errors='replace', cwd=ROOT, timeout=120)
    assert 'Traceback' not in r.stdout + r.stderr, r.stdout + r.stderr
    lines = r.stdout.splitlines()
    failed = {ln.split()[1] for ln in lines if ln.strip().startswith('FAIL')}
    reasons, inside = [], False
    for ln in lines:
        if ln.strip().startswith(('FAIL', 'ok', 'SKIP')):
            inside = ln.strip().startswith('FAIL') and ' R20 ' in ln
            continue
        if inside and ln.startswith('          '):
            reasons.append(ln.strip())
    return r.returncode, failed, reasons


def main():
    evidence(BOARD, 'fixture board')
    with tempfile.TemporaryDirectory() as d:
        rc, failed, why = verdict(d, 'all.sh', [True, True, True])
        ok('1. every route step defers: refused by R20 alone',
           rc == 4 and failed == {'R20'}, f'rc={rc} failed={sorted(failed)}')
        ok('1. ...naming the last step and the steps before it left owed',
           len(why) == 1 and 'route.py step 3, the last route step' in why[0]
           and 'step(s) 1, 2 before it' in why[0], str(why))
        rc, failed, why = verdict(d, 'last.sh', [False, False, True])
        ok('2. only the last step defers: refused',
           rc == 4 and failed == {'R20'} and len(why) == 1
           and 'step(s)' not in why[0], f'rc={rc} failed={sorted(failed)} {why}')
        rc, failed, _ = verdict(d, 'but_last.sh', [True, True, False])
        ok('3. every step but the last defers: accepted',
           rc == 0 and not failed, f'rc={rc} failed={sorted(failed)}')
        rc, failed, _ = verdict(d, 'none.sh', [False, False, False])
        ok('4. no step defers: accepted', rc == 0 and not failed,
           f'rc={rc} failed={sorted(failed)}')
        rc, failed, why = verdict(d, 'retry.sh', [True, False, True],
                                  nets=("'/A*'", "'*'", "'/A1'"))
        ok('5. a deferring retry after the full step: refused',
           rc == 4 and failed == {'R20'} and 'step 3' in ''.join(why),
           f'rc={rc} failed={sorted(failed)} {why}')
    print()
    if failures:
        print(f'FAILED ({len(failures)}): ' + '; '.join(failures))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
