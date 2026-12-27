#!/usr/bin/env python3
"""route_plan_check R21: a board with a bus runs the topo bus step (plan-pcb-routing Step 1a).

  python3 tests/test_622_plan_check_bus_step.py

R21 asks route_bus.bus_plan, at the plan's route.py sizes, for the board's buses. On tracked boards, with --board:

1. a bus test board, its planes poured and no bus copper yet (its FPGA to its DRAM: a bus), and a plan with
   no awx/route_bus.py step: R21 refuses, naming the bus -- and only R21 (the plan is otherwise compliant);
2. the same plan with the bus step (no --bus: the step routes what it finds): R21 holds;
3. ...and with a --bus naming every bus found: R21 holds; with the step's --find form alone: R21 refuses;
4. qfn_interior_pads (a QFN, no ball array, no bus) and the plan with no bus step: R21 holds;
5. a board whose bus is already routed, and the plan with no bus step: R21 holds (the step would strip that
   copper and lay the bus again).
Rows 1-5 pass --bus-step. R21 is asked only where the bus step is on for the full-route ways:
6. the row 1 plan with --no-bus-step: R21 is skipped, saying why (routing_defaults.BUS_STEP), and refuses nothing;
7. ...with neither flag: R21 refuses exactly when routing_defaults.BUS_STEP is on.
8. route_bus.py --find, which the skill plans by: its line before the last says the bus step is ON exactly when
   routing_defaults.BUS_STEP is (OFF otherwise), and its last line is still the --bus list; with --bus-step it says
   ON and with --no-bus-step OFF, whatever the default (a session working on the bus step passes the flag).
"""
import gzip
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CHECKER = os.path.join(ROOT, '.claude', 'skills', 'plan-pcb-routing', 'scripts', 'route_plan_check.py')
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import routing_defaults  # noqa: E402
FIXTURE = os.path.join(ROOT, 'tests', 'fixtures', 'bus_boards', 'orangecrab.kicad_pcb.gz')
ROUTED_BUS_BOARD = os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb')
NO_BUS_BOARD = os.path.join(ROOT, 'kicad_files', 'qfn_interior_pads.kicad_pcb')

PLAN = """#!/bin/bash
set -e
cd /repo
# cwd=/repo
python3 -u -X utf8 py_router/route_planes.py b.kicad_pcb s1.kicad_pcb --nets GND --plane-layers In1.Cu
{bus}# cwd=/repo
python3 -u -X utf8 py_router/route.py {last} final.kicad_pcb --nets '*' --power-nets GND --clearance-ceiling 0.09 \\
--track-width 0.0762 --via-size 0.25
# cwd=/repo
python3 -u -X utf8 py_router/autoroute.py final.kicad_pcb finished.kicad_pcb --finish --given b.kicad_pcb
# Verification -- COMMENTS, never executable lines:
#   python3 -X utf8 py_router/check_drc.py final.kicad_pcb
#   python3 -X utf8 py_router/check_connected.py final.kicad_pcb
#   python3 -X utf8 py_tools/check_orphan_stubs.py final.kicad_pcb
"""
STEP = ("# cwd=/repo\npython3 -u -X utf8 awx/route_bus.py s1.kicad_pcb s1a.kicad_pcb --rounds 1 --inproc "
        "--clearance-ceiling 0.09 --track-width 0.0762 --via-size 0.25{extra}\n")

fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def run(tmp, name, board, bus='', flags=('--bus-step',)):
    plan = PLAN.format(bus=bus, last='s1a.kicad_pcb' if 'route_bus' in bus and '--find' not in bus else 's1.kicad_pcb')
    path = os.path.join(tmp, name)
    with open(path, 'w') as f:
        f.write(plan)
    r = subprocess.run([sys.executable, '-X', 'utf8', CHECKER, path, '--board', board, *flags], capture_output=True,
                       text=True, timeout=600)
    failed = {ln.split()[1] for ln in r.stdout.splitlines() if ln.strip().startswith('FAIL')}
    return r, failed


def main():
    for b in (FIXTURE, NO_BUS_BOARD, ROUTED_BUS_BOARD):
        if not os.path.isfile(b):
            raise SystemExit(f'BROKEN TEST: no board {b}')
    with tempfile.TemporaryDirectory() as tmp:
        BUS_BOARD = os.path.join(tmp, 'orangecrab.kicad_pcb')
        with gzip.open(FIXTURE, 'rb') as fi, open(BUS_BOARD, 'wb') as fo:
            shutil.copyfileobj(fi, fo)
        shutil.copy(FIXTURE[:-len('.kicad_pcb.gz')] + '.kicad_pro', BUS_BOARD[:-len('.kicad_pcb')] + '.kicad_pro')
        r, failed = run(tmp, 'none.sh', BUS_BOARD)
        check(failed == {'R21'} and 'U3:U4' in r.stdout,
              f'1: no bus step on a board with a bus -- R21 alone refuses, naming U3:U4: {sorted(failed)}')
        if 'R21' not in failed:
            print(r.stdout[-1500:])
        r, failed = run(tmp, 'step.sh', BUS_BOARD, STEP.format(extra=''))
        check('R21' not in failed, f'2: the bus step, no --bus -- R21 holds: {sorted(failed)}')
        r, failed = run(tmp, 'named.sh', BUS_BOARD, STEP.format(extra=' --bus U3:U4'))
        check('R21' not in failed, f'3: the bus step naming U3:U4 -- R21 holds: {sorted(failed)}')
        find = '# cwd=/repo\npython3 -u -X utf8 awx/route_bus.py s1.kicad_pcb --find\n'
        r, failed = run(tmp, 'find.sh', BUS_BOARD, find)
        check('R21' in failed, f'3: the --find form alone is no bus step -- R21 refuses: {sorted(failed)}')
        r, failed = run(tmp, 'nobus.sh', NO_BUS_BOARD)
        check('R21' not in failed, f'4: a board with no bus, no bus step -- R21 holds: {sorted(failed)}')
        r, failed = run(tmp, 'routed.sh', ROUTED_BUS_BOARD)
        check('R21' not in failed, f'5: a bus the board carries routed, no bus step -- R21 holds: {sorted(failed)}')
        r, failed = run(tmp, 'off.sh', BUS_BOARD, flags=('--no-bus-step',))
        skip = [ln for ln in r.stdout.splitlines() if ln.strip().startswith('SKIP') and 'R21' in ln]
        check(not failed and skip and 'routing_defaults.BUS_STEP' in skip[0],
              f'6: --no-bus-step -- R21 skipped, saying why, nothing refused: {sorted(failed)} {skip}')
        f = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'awx', 'route_bus.py'), BUS_BOARD,
                            '--find'], capture_output=True, text=True, timeout=600)
        ln = f.stdout.strip().splitlines()
        want = 'the bus step ' + ('ON' if routing_defaults.BUS_STEP else 'OFF') + ' (routing_defaults.BUS_STEP'
        check(f.returncode == 0 and len(ln) >= 2 and want in ln[-2] and ln[-1].startswith('the step: --bus U3:U4'),
              f'8: --find says {want!r} before its --bus line: {ln[-2:]}')
        for flag, word in (('--bus-step', 'ON'), ('--no-bus-step', 'OFF')):
            f = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'awx', 'route_bus.py'), BUS_BOARD,
                                '--find', flag], capture_output=True, text=True, timeout=600)
            ln = f.stdout.strip().splitlines()
            check(f.returncode == 0 and len(ln) >= 2 and f'the bus step {word} ' in ln[-2]
                  and ln[-1].startswith('the step: --bus U3:U4'), f'8: --find {flag} says {word}: {ln[-2:-1]}')
        r, failed = run(tmp, 'default.sh', BUS_BOARD, flags=())
        check(('R21' in failed) == bool(routing_defaults.BUS_STEP),
              f'7: neither flag -- R21 refuses iff routing_defaults.BUS_STEP ({routing_defaults.BUS_STEP}): '
              f'{sorted(failed)}')
    print('plan check bus step: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
