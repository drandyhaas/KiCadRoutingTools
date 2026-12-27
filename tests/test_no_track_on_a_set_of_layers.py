#!/usr/bin/env python3
"""A track is drawn on ONE layer: a pad on "*.Cu" gets its joint on a real one, and no such name reaches a file.

A via beside a pad of its own net, or just touching it, is joined to it by a short track (close_soft_joints). The
track took the first name of the pad's layer list that ends in `.Cu`, and `"*.Cu"` does: a pad without a hole may
carry it. The step ended well, and KiCad refused to open the board: "One or more items were found on undefined
layers (*.Cu)" (#2286).

  1. route_planes.py on a pad on "*.Cu" with a via of its net 0.05 mm off its edge: the joint is drawn, on the side
     its part stands on
  2. ...for a part on the back as well, and for a pad that names its one layer on that
  3. no track and no via on a set of layers is written, whichever step asks for it: it is left out, and said
  4. KiCad opens the board (where it is installed)

    python3 tests/test_no_track_on_a_set_of_layers.py
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

from kicad_writer import generate_segment_sexpr, generate_via_sexpr             # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def board(side, layers):
    return f'''(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "GND")
(footprint "t:TP" (layer "{side}.Cu") (at 10 10) (property "Reference" "TP1" (at 0 0) (layer "{side}.SilkS"))
(pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "{layers}.Cu" "{layers}.Mask") (net 1 "GND")))
(via (at 9.45 10) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))
(gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))'''


def main():
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    with tempfile.TemporaryDirectory() as folder:
        for n, side, layers in ((1, 'F', '*'), (2, 'B', '*'), (2, 'B', 'B')):
            path, out = os.path.join(folder, f'{side}{n}.kicad_pcb'), os.path.join(folder, f'{side}{n}_out.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(board(side, layers))
            r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_planes.py'), path, '--output', out, '--nets', 'GND',
                                '--plane-layers', 'F.Cu' if side == 'B' else 'B.Cu'], capture_output=True, text=True, errors='replace')
            if r.returncode or not os.path.isfile(out):
                raise SystemExit(f'BROKEN TEST: route_planes.py exited {r.returncode}: {(r.stdout + r.stderr)[-400:]}')
            with open(out, encoding='utf-8') as f:
                on = re.findall(r'\(segment.*?\(layer "([^"]+)"\)', f.read(), re.S)
            check(f'{n}. a pad on "{layers}.Cu" of a part on {side}.Cu: its via is joined to it on that side', on == [f'{side}.Cu'], on)
            if cli:
                got = subprocess.run([cli, 'pcb', 'drc', out, '-o', os.path.join(folder, 'drc.rpt')], capture_output=True, text=True, errors='replace')
                check('4. ...and KiCad opens the board', 'Failed to load' not in got.stdout + got.stderr and os.path.isfile(os.path.join(folder, 'drc.rpt')), got.stdout + got.stderr)
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            left = generate_segment_sexpr((1, 1), (2, 1), 0.2, '*.Cu', 1), generate_via_sexpr(1, 1, 0.6, 0.3, ['F&B.Cu'], 1, net_name='GND')
            kept = generate_segment_sexpr((1, 1), (2, 1), 0.2, 'In1.Cu', 1), generate_via_sexpr(1, 1, 0.6, 0.3, ['F.Cu', 'B.Cu'], 1)
        check('3. a track or a via on a set of layers is left out of the file, and said; any other is written',
              left == ('', '') and all(kept) and said.getvalue().count('which is no layer') == 2 and 'GND' in said.getvalue(), (left, said.getvalue()))
    if not cli:
        print('  [skip] 4. KiCad is not installed here')
    print('\n' + (f'FAILED: {len(FAILS)}' if FAILS else 'PASS'))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
