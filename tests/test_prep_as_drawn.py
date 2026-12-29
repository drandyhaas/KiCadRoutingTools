#!/usr/bin/env python3
"""tests/stress/prep_set2.py --as-drawn leaves a board as it is but for its
tracks, vias and pours; without the option it prepares as it always did.

Every corpus set from set35 on is prepared with it. The old way redraws the
outline (a rounded corner comes out square), drops what is drawn on the board
itself in mask and paste, and types every copper layer 'signal'; the recorded
runs of the older sets hang on that, so it may not change either.

One small board, written here, goes through both ways in KiCad's python:

  A. with the option its track, via and pour are gone and the outline, its arcs
     and its round hole stand as drawn, of the area they enclose by hand;
  B. what a router has to know stays: the margin line, an opening drawn in mask
     and one in paste, an opening that is a zone, the keep-out on User.2, the
     rule area, the inner layer's type 'power', a screw's hole drawn as a via,
     locked; what a person reads goes;
  C. without it the same board comes out as before: a square outline, no
     opening, no margin, no via at all, every copper layer 'signal';
  D. the prep scripts of the sets from set35 on pass the option, no other does;
  E. a mistyped option is refused, not passed over for the old way.

Exits 77 (SKIP) only when KiCad's bundled python cannot be found; D runs first.

    python3 tests/test_prep_as_drawn.py
"""
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tests'))
sys.path.insert(0, str(ROOT / 'py_router'))

from run_utils import evidence  # noqa: E402
from kicad_exact_fill import find_kicad_python  # noqa: E402

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77
PREP = ROOT / 'tests' / 'stress' / 'prep_set2.py'
FAILS = []

LINE = '(gr_line (start {} {}) (end {} {}) (stroke (width 0.1) (type default)) (layer "{}"))'
ARC = '(gr_arc (start {} {}) (mid {} {}) (end {} {}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))'
M = 5 * (1 - math.sqrt(0.5))   # an arc of radius 5 passes this far from its corner
FILL = '(stroke (width 0) (type solid)) (fill yes)'
PAD = '(pad "{0}" smd rect (at {1} 0) (size 1 1) (layers "F.Cu" "F.Mask" "F.Paste") (net 1 "A"))'
ZONE = '(zone (net {0}) (net_name "{1}") (layer "{2}") (hatch edge 0.5) {3} (min_thickness 0.25) (fill yes) (polygon (pts {4})))'
BOX = '(xy {0} {1}) (xy {2} {1}) (xy {2} {3}) (xy {0} {3})'

BOARD = '\n'.join([
    '(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")',
    '(general (thickness 1.6)) (paper "A4")',
    '(layers (0 "F.Cu" signal) (4 "In1.Cu" power) (6 "In2.Cu" signal) (2 "B.Cu" signal)',
    ' (13 "F.Paste" user) (15 "B.Paste" user) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)',
    ' (17 "Dwgs.User" user) (25 "Edge.Cuts" user) (27 "Margin" user) (41 "User.2" user))',
    '(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A")',
    '(footprint "two" (layer "F.Cu") (at 20 20) (property "Reference" "R1" (at 0 -2 0) (layer "F.SilkS")',
    ' (effects (font (size 1 1) (thickness 0.15)))) ' + PAD.format(1, -5) + PAD.format(2, 5) + ')',
    # 60 x 40 with corners of radius 5, a round hole of radius 2
    LINE.format(5, 0, 55, 0, 'Edge.Cuts'), LINE.format(60, 5, 60, 35, 'Edge.Cuts'),
    LINE.format(55, 40, 5, 40, 'Edge.Cuts'), LINE.format(0, 35, 0, 5, 'Edge.Cuts'),
    ARC.format(0, 5, M, M, 5, 0), ARC.format(55, 0, 60 - M, M, 60, 5),
    ARC.format(60, 35, 60 - M, 40 - M, 55, 40), ARC.format(5, 40, M, 40 - M, 0, 35),
    '(gr_circle (center 50 30) (end 52 30) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts"))',
    LINE.format(2, 6, 2, 34, 'Margin'), LINE.format(10, 50, 40, 50, 'Dwgs.User'),
    '(gr_rect (start 30 5) (end 35 8) ' + FILL + ' (layer "F.Mask"))',
    '(gr_circle (center 40 6) (end 41 6) ' + FILL + ' (layer "B.Paste"))',
    '(gr_rect (start 40 10) (end 45 14) ' + FILL + ' (layer "User.2"))',
    '(gr_text "note" (at 30 35) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))',
    '(segment (start 15 20) (end 25 20) (width 0.25) (layer "F.Cu") (net 1))',
    '(via (at 20 20) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))',
    '(via (at 35 30) (size 3.5) (drill 3.2) (layers "F.Cu" "B.Cu") (net 1))',
    ZONE.format(1, 'A', 'B.Cu', '(connect_pads (clearance 0.2))', BOX.format(8, 8, 30, 30)),
    ZONE.format(0, '', 'F.Mask', '(connect_pads (clearance 0))', BOX.format(8, 25, 14, 30)),
    ZONE.format(0, '', 'F.Cu', '(connect_pads (clearance 0)) (keepout (tracks not_allowed) (vias not_allowed) '
                '(pads allowed) (copperpour allowed) (footprints allowed))', BOX.format(40, 20, 45, 25)),
    ')', ''])

AREA = ('import pcbnew, sys, os; b = pcbnew.LoadBoard(sys.argv[1]); o = pcbnew.SHAPE_POLY_SET(); '
        "print('AREA', int(b.GetBoardPolygonOutlines(o, True)), o.Area() / 1e12); sys.stdout.flush(); os._exit(0)")


def want(name, got, right):
    if got != right:
        FAILS.append(f'{name}: {got!r}, not {right!r}')


def drawn(text, layer):
    """What stands on `layer` on the board itself: the forms' names, sorted."""
    return sorted(m.group(1) for m in re.finditer(r'\n\t\((gr_\w+|zone)\b(.*?)\n\t\)', text, re.S)
                  if re.search(rf'\(layers? "{re.escape(layer)}"\)', m.group(2)))


def prepare(kpy, tmp, *option):
    src, out = tmp / 'board.kicad_pcb', tmp / ('new' if option else 'old')
    out.mkdir()
    src.write_text(BOARD, encoding='utf-8')
    r = subprocess.run([kpy, str(PREP), str(src), str(out / 'routed.kicad_pcb'), str(out / 'b.kicad_pcb'), *option],
                       capture_output=True, text=True, timeout=200)
    if r.returncode or f'OK removed {2 if option else 3} tracks' not in r.stdout:
        raise SystemExit(f'BROKEN TEST: prep_set2.py {option} said {r.returncode}: {r.stdout}{r.stderr[-800:]}')
    text = Path(evidence(str(out / 'b.kicad_pcb'))).read_text(encoding='utf-8')
    a = subprocess.run([kpy, '-c', AREA, str(out / 'b.kicad_pcb')], capture_output=True, text=True, timeout=200)
    m = re.search(r'^AREA (\d) (\S+)', a.stdout, re.M)
    if not m:
        raise SystemExit(f'BROKEN TEST: KiCad does not read the prepared board: {a.stderr[-800:]}')
    want(f'{option} the outline reads as closed', m.group(1), '1')
    left = re.findall(r'\n\t\((segment|via|arc)\b(.*?)\n\t\)', text, re.S)
    want(f'{option} copper left', [(k, '(drill 3.2)' in b, '(locked yes)' in b) for k, b in left], [('via', True, True)] if option else [])
    return text, float(m.group(2))


def test_scripts_pass_it():
    preps = sorted((ROOT / 'tests' / 'stress').glob('prep_set*.sh'))
    if len(preps) < 30:
        raise SystemExit(f'BROKEN TEST: {len(preps)} prep scripts found')
    for p in preps:
        n = re.fullmatch(r'prep_set(\d+)\.sh', p.name)
        want(f'D. {p.name} passes --as-drawn', '--as-drawn' in p.read_text(encoding='utf-8'), bool(n) and int(n.group(1)) >= 35)


def test_both_ways(kpy, tmp):
    hole = math.pi * 4
    text, area = prepare(kpy, tmp, '--as-drawn')
    want('A. the outline as drawn', drawn(text, 'Edge.Cuts'), ['gr_arc'] * 4 + ['gr_circle'] + ['gr_line'] * 4)
    if abs(area - (2400 - (4 - math.pi) * 25 - hole)) > 0.05:
        FAILS.append(f'A. its area: {area}')
    want('A. pours left', drawn(text, 'B.Cu'), [])
    for layer, kinds in (('Margin', ['gr_line']), ('F.Mask', ['gr_rect', 'zone']), ('B.Paste', ['gr_circle']), ('User.2', ['gr_rect']),
                         ('F.Cu', ['zone']), ('F.SilkS', []), ('Dwgs.User', [])):
        want(f'B. on {layer}', drawn(text, layer), kinds)
    want('B. the rule area', text.count('(keepout'), 1)
    want('B. types of the copper layers', re.findall(r'\(\d+ "\w+\.Cu" (\w+)', text), ['signal', 'power', 'signal', 'signal'])
    text, area = prepare(kpy, tmp)
    want('C. the outline redrawn', set(drawn(text, 'Edge.Cuts')), {'gr_line'})
    if not 2400 - hole - 0.5 < area < 2400 - hole + 1:
        FAILS.append(f'C. its area, square corners: {area}')
    for layer in ('Margin', 'F.Mask', 'B.Paste', 'User.2', 'F.SilkS'):
        want(f'C. on {layer}', drawn(text, layer), [])
    want('C. the rule area', text.count('(keepout'), 1)
    want('C. types of the copper layers', re.findall(r'\(\d+ "\w+\.Cu" (\w+)', text), ['signal'] * 4)
    r = subprocess.run([kpy, str(PREP), 'src', 'routed', 'stripped', '--as-drwan'], capture_output=True, text=True, timeout=200)
    want('E. a mistyped option', (r.returncode, r.stderr.strip()), (1, 'unknown option: --as-drwan'))


def main():
    test_scripts_pass_it()
    kpy = find_kicad_python()
    if kpy:
        tmp = Path(tempfile.mkdtemp(prefix='prep_as_drawn_'))
        try:
            test_both_ways(kpy, tmp)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    for f in FAILS:
        print('  FAIL ', f)
    if FAILS:
        return 1
    if not kpy:
        print('SKIP: no KiCad python; D alone was checked, and holds')
        return SKIP_EXIT
    print('PASS: --as-drawn keeps the board as it is, the old way is as it was')
    return 0


if __name__ == '__main__':
    sys.exit(main())
