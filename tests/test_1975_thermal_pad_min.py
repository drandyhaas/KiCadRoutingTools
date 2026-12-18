#!/usr/bin/env python3
"""route_planes.py --thermal-pad-min sets the thermal-via-array size, and an
exposed pad below it is named (#1975).

The size an exposed pad needs for a via ARRAY (#487) was the constant
THERMAL_PAD_MIN_MM = 2.0 with no flag, and a pad refused for its size alone
was folded into "N pad(s) ... deferred to the route step" without its name.
A 1.6 to 1.9 mm QFN pad is an ordinary size.

Fixture: kicad_files/qfn_interior_pads.kicad_pcb, whose U1.33 is a 1.6 x 1.6
mm heatsink pad on GND (the footprint's largest), and U1.36/U1.37 are
0.5 x 0.8 mm GND pins of the same footprint.

Checks, each through route_planes.py --nets GND --plane-layers B.Cu:
  A. default: U1.33 is named as an exposed pad under 2mm, no array is laid,
     and the pins U1.36/U1.37 are NOT named (on main: no pad is named)
  B. --thermal-pad-min 1.5: U1.33 gets its array (on main: the flag is refused)
  C. --no-thermal-vias: no pad is named (the arrays are off, so no size is
     being applied)
  D. the plan converter carries the flag as the planes control's param

    python3 tests/test_1975_thermal_pad_min.py
"""
import os
import re
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(TESTS_DIR, 'stress'))

from run_utils import check as run_check, evidence, tool    # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'qfn_interior_pads.kicad_pcb')
NAMED = re.compile(r'(\S+) \([\d.x]+mm\) is an exposed pad under --thermal-pad-min')


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def planes(work, tag, *extra):
    src = os.path.join(work, 'in.kicad_pcb')
    out = os.path.join(work, f'{tag}.kicad_pcb')
    argv = [sys.executable, '-X', 'utf8', tool('route_planes.py'), src,
            '--output', out, '--nets', 'GND', '--plane-layers', 'B.Cu', *extra]
    r = run_check(argv, accept=True)
    evidence(out, f'the {tag} output board')
    text = r.stdout + r.stderr
    named = NAMED.findall(text)
    m = re.search(r'Pad U1\.33\.\.\. thermal via array: (\d+) via', text)
    return named, int(m.group(1)) if m else 0


def main():
    work = tempfile.mkdtemp(prefix='krt_1975_')
    try:
        shutil.copy(evidence(BOARD, 'the fixture board'), os.path.join(work, 'in.kicad_pcb'))

        print('A. default size')
        named, arr = planes(work, 'default')
        check('U1.33 is named as an exposed pad under the size', named == ['U1.33'],
              f'named {named}')
        check('...and gets no array', arr == 0, f'{arr} vias')

        print('B. --thermal-pad-min 1.5')
        named, arr = planes(work, 'min15', '--thermal-pad-min', '1.5')
        check('U1.33 gets a thermal via array', arr > 0, f'{arr} vias')
        check('...and nothing is named', named == [], f'named {named}')

        print('C. --no-thermal-vias')
        named, arr = planes(work, 'off', '--no-thermal-vias')
        check('no pad is named and no array laid', named == [] and arr == 0,
              f'named {named}, {arr} vias')

        print('D. plan converter')
        import manifest_to_plan as m2p
        step = m2p.parse_command(['python3', 'py_router/route_planes.py', 'a.kicad_pcb',
                                  '--output', 'b.kicad_pcb', '--nets', 'GND',
                                  '--plane-layers', 'B.Cu', '--thermal-pad-min', '1.5'])
        p = (step or {}).get('params', {})
        check('--thermal-pad-min reaches the plan as thermal_pad_min',
              p.get('thermal_pad_min') == 1.5, f'params: {p}')
    finally:
        shutil.rmtree(work, ignore_errors=True)

    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + ', '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
