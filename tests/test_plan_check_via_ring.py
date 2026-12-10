#!/usr/bin/env python3
"""route_plan_check's R15 places the GND-via floor at the via route_planes
will DRAW, and that via holds the board's annular ring once the fab floor
pins one value of the pair (#2113).

R15 used to re-derive the pin-up: it floored each value and grew the size to
the fab floor's ring, but never read the board's `min_via_annular_width`, so
`--via-size 0.25 --via-drill 0.1` on a board declaring a 0.075 ring was
predicted at 0.25 while route_planes draws 0.30. It now calls
`enforce_fab_floors` itself, with the floors the step's own policy reads off
the board's project, so the prediction is the run's:

  1. a declared ring is held once the pair's drill is pinned;
  2. for an EXPLICIT pair (both --via-size and --via-drill) a declared ring
     above the pair's own is capped at the pair's ring, while a pair read
     off the Default class holds the declared ring;
  3. a pair the floor does not pin is drawn as asked, ring or no ring.

    python3 tests/test_plan_check_via_ring.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router')]
from run_utils import evidence  # noqa: E402
from copy_board import copy_board  # noqa: E402

CHECKER = os.path.join(ROOT, '.claude', 'skills', 'plan-pcb-routing',
                       'scripts', 'route_plan_check.py')
# 2-layer, Default class clearance 0.15; its project declares no ring
SRC = os.path.join(ROOT, 'tests', 'fixtures', 'run25', 'esp_prog_placed.kicad_pcb')
GND = ('python3 -X utf8 py_router/route_planes.py s0.kicad_pcb final.kicad_pcb '
       '--nets GND GND --plane-layers F.Cu B.Cu --add-gnd-vias '
       '--no-fix-drc-settings {}')
VERIFY = ('# python3 -X utf8 py_router/check_drc.py final.kicad_pcb\n'
          '# python3 -X utf8 py_router/check_connected.py final.kicad_pcb\n'
          '# python3 -X utf8 py_tools/check_orphan_stubs.py final.kicad_pcb\n')

failures = []


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}"
          f"{(': ' + detail) if detail and not cond else ''}")
    if not cond:
        failures.append(label)


def board_with_ring(td, ring, class_via=None):
    """A copy of the fixture whose project declares `ring` as its
    min_via_annular_width (and `class_via`, a (diameter, drill), as its
    Default class via)."""
    dst = os.path.join(td, f'ring{ring}{"c" if class_via else ""}.kicad_pcb')
    copy_board(SRC, dst)
    pro = os.path.splitext(dst)[0] + '.kicad_pro'
    with open(pro, encoding='utf-8') as fh:
        proj = json.load(fh)
    proj['board']['design_settings']['rules']['min_via_annular_width'] = ring
    if class_via:
        for c in proj['net_settings']['classes']:
            if c.get('name') == 'Default':
                c['via_diameter'], c['via_drill'] = class_via
    with open(pro, 'w', encoding='utf-8') as fh:
        json.dump(proj, fh, indent=2)
    return evidence(dst, 'fixture board')


def r15(td, board, step_args):
    """R15's (status word, reason lines) for one GND-via step."""
    path = os.path.join(td, 'plan.sh')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write('set -e\ncd /repo\n' + GND.format(step_args) + '\n' + VERIFY)
    evidence(path, 'plan')
    r = subprocess.run([sys.executable, '-X', 'utf8', CHECKER, path,
                        '--board', board], capture_output=True, text=True,
                       encoding='utf-8', errors='replace', cwd=ROOT,
                       timeout=120)
    assert 'Traceback' not in r.stdout + r.stderr, r.stdout + r.stderr
    status, lines, cur = None, [], False
    for ln in r.stdout.splitlines():
        w = ln.split()
        if len(w) > 1 and w[1] == 'R15':
            status, cur = w[0], True
        elif cur and ln.startswith('          '):
            lines.append(ln.strip())
        else:
            cur = False
    assert status is not None, 'R15 not in the checker output:\n' + r.stdout
    return status, lines


def main():
    with tempfile.TemporaryDirectory() as td:
        held = board_with_ring(td, 0.075)
        wide = board_with_ring(td, 0.10)
        wide_class = board_with_ring(td, 0.10, class_via=(0.25, 0.10))
        # 0.25/0.10: the drill is pinned to 0.15. Holding the declared 0.075
        # ring draws 0.30, so the floor is 3 x (0.30 + 0.15) = 1.350.
        st, why = r15(td, held, '--via-size 0.25 --via-drill 0.1 '
                                '--gnd-via-distance 1.3')
        ok('a pinned drill holds the board ring: 1.3 refused at 1.350',
           st == 'FAIL' and why and 'via 0.3 [' in why[0]
           and '= 1.350' in why[0], f'{st} {why}')
        st, why = r15(td, held, '--via-size 0.25 --via-drill 0.1 '
                                '--gnd-via-distance 1.35')
        ok('...and 1.35 clears it', st == 'ok', f'{st} {why}')
        # A declared 0.10 is above the explicit pair's own 0.075 ring: the
        # pair holds its own, 0.30 (1.350), not 0.35 (1.500).
        st, why = r15(td, wide, '--via-size 0.25 --via-drill 0.1 '
                                '--gnd-via-distance 1.4')
        ok('an explicit pair caps a wider declared ring at its own: 1.4 '
           'clears 1.350', st == 'ok', f'{st} {why}')
        # The same 0.25/0.10 read off the Default class holds the 0.10 ring.
        st, why = r15(td, wide_class, '--gnd-via-distance 1.4')
        ok('a class pair holds the wider declared ring: 1.4 refused at 1.500',
           st == 'FAIL' and why and 'via 0.35 [' in why[0]
           and '= 1.500' in why[0], f'{st} {why}')
        # Nothing pinned: 0.30/0.15 is drawn as asked, below the 0.10 ring.
        st, why = r15(td, wide, '--via-size 0.3 --via-drill 0.15 '
                                '--gnd-via-distance 1.3')
        ok('an unpinned pair is drawn as asked: 1.3 refused at 1.350',
           st == 'FAIL' and why and 'via 0.3 [this step]' in why[0]
           and '= 1.350' in why[0], f'{st} {why}')
    print('FAILED: ' + ', '.join(failures) if failures else 'PASS')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
