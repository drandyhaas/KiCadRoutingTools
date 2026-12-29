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
  D. --thermal-pad-min 0.5: U1.33 gets its array and the pins U1.36/U1.37 do
     not (on main: each gets one, the footprint's name being enough)
  E. is_thermal_pad under the default size, on footprints named for their
     exposed pad: every pane or other-side copy of the exposed pad's number,
     both pads of a -2EP, no pin; at the default size the name is enough
  G. a window in the solder mask drawn as a pad round the tab, larger than it, as in the library's own footprint of a power transistor: the tab
     is told all the same (on main: no pad of it)
  F. the plan converter carries the flag as the planes control's param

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
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import check as run_check, evidence, tool    # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'qfn_interior_pads.kicad_pcb')
NAMED = re.compile(r'(\S+) \([\d.x]+mm\) is an exposed pad under --thermal-pad-min')


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def arrays(text):
    return {ref: int(n) for ref, n in re.findall(
        r'Pad (\S+)\.\.\. thermal via array: (\d+) via', text)}


def selected(name, pads, min_mm):
    """The pads (number, size_x, size_y) is_thermal_pad picks, as indices."""
    from types import SimpleNamespace as NS
    from route_planes import is_thermal_pad
    objs = [NS(pad_number=n, size_x=w, size_y=h, drill=0, pad_type='smd',
               component_ref='U1', layers=on[0] if on else ['F.Cu', 'F.Mask']) for n, w, h, *on in pads]
    pcb = NS(footprints={'U1': NS(footprint_name=name, pads=objs)})
    return [i for i, p in enumerate(objs) if is_thermal_pad(p, pcb, min_mm)]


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
    planes.arrays = arrays(text)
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

        print('D. --thermal-pad-min 0.5')
        named, arr = planes(work, 'min05', '--thermal-pad-min', '0.5')
        check('U1.33 gets a thermal via array', arr > 0, f'{arr} vias')
        check('...and no other pad does', set(planes.arrays) == {'U1.33'},
              f'arrays {planes.arrays}')

        print('E. which pads the footprint name covers')
        pin = ('1', 0.5, 0.8)
        got = selected('QFN-28-1EP_5x5mm', [pin] + [('29', 1.6, 1.6)] * 4, 0.5)
        check('every pane of the exposed pad, no pin', got == [1, 2, 3, 4], f'{got}')
        got = selected('DFN-6-1EP_2x2mm', [pin, ('7', 1.0, 1.6), ('7', 0.9, 1.4)], 0.5)
        check('a smaller other-side copy too', got == [1, 2], f'{got}')
        got = selected('QFN-32-2EP_5x5mm', [pin, ('33', 1.8, 1.8), ('34', 1.0, 1.5)], 0.5)
        check('both exposed pads of a -2EP', got == [1, 2], f'{got}')
        got = selected('TO-263-5_TabPin3', [('1', 2.2, 4.0), ('3', 10.8, 9.4)], None)
        check('the default size is unchanged', got == [0, 1], f'{got}')

        print('G. windows drawn as pads')
        pins, windows = [(str(i), 0.85, 0.5) for i in (1, 2, 3, 4)], [('', 5.35, 4.41, ['F.Mask'])] + [('', 1.5, 1.5, ['F.Paste'])] * 4
        got = selected('TDSON-8-1', windows + pins + [('5', 4.55, 4.41)], None)
        check('the tab under a larger window in the mask', got == [9], f'{got}')
        small, windows = [(str(i), 0.46, 0.31) for i in (1, 2, 3, 4)], [('', 0.36, 0.21, ['F.Mask']), ('', 0.44, 0.21, ['F.Paste'])] * 4
        got = selected('X2SON-4_1x1mm', windows + small + [('5', 0.58, 0.58)], 0.0)
        check('the small one of a regulator of 1 by 1 mm, as before', got == [12], f'{got}')

        print('F. plan converter')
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
