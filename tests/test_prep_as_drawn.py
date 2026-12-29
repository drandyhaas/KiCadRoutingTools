#!/usr/bin/env python3
"""tests/stress/prep_set2.py leaves a board as it is but for its tracks, vias and
pours, and every corpus set is prepared with it.

Up to round 71 it redrew the outline (a rounded corner came out square, a notch was
filled in), dropped what is drawn on the board itself in mask and paste, and typed
every copper layer 'signal'; a screw's hole drawn as a via and a coil drawn as tracks
went with the routing.

One small board, written here, goes through it in KiCad's python:

  A. its track, via, pour and a line drawn out to a length are gone, and the outline,
     its arcs and its round hole stand as drawn, of the area they enclose by hand;
  B. what a router has to know stays: the margin line, an opening drawn in mask
     and one in paste, an opening that is a zone, the keep-out on User.2, the
     rule area, the inner layer's type 'power'; what a person reads goes;
  C. what is drawn as routing and is none stays, locked: a screw's hole drawn as a
     via, a wire's at the end of one track -- but no wide way of a current from one
     layer to another --, a coil of twenty turns -- but no net of many pads, a ground hatched with
     tracks as long;
  D. every set's prep script calls it, none with an option; it takes none;
  E. strip_routing.py, for a reference that is in place, makes the same board.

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
STRESS = ROOT / 'tests' / 'stress'
PREP = STRESS / 'prep_set2.py'
FAILS = []

LINE = '(gr_line (start {} {}) (end {} {}) (stroke (width 0.1) (type default)) (layer "{}"))'
ARC = '(gr_arc (start {} {}) (mid {} {}) (end {} {}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))'
M = 5 * (1 - math.sqrt(0.5))   # an arc of radius 5 passes this far from its corner
FILL = '(stroke (width 0) (type solid)) (fill yes)'
PAD = '(pad "{0}" smd rect (at {1} 0) (size 1 1) (layers "F.Cu" "F.Mask" "F.Paste") (net 1 "A"))'
ZONE = '(zone (net {0}) (net_name "{1}") (layer "{2}") (hatch edge 0.5) {3} (min_thickness 0.25) (fill yes) (polygon (pts {4})))'
BOX = '(xy {0} {1}) (xy {2} {1}) (xy {2} {3}) (xy {0} {3})'
TRACK = '(segment (start {} {}) (end {} {}) (width 0.1) (layer "In2.Cu") (net {}))'


def run_of(points, net):
    """the tracks from point to point on the third layer"""
    return '\n'.join(TRACK.format(round(a, 3), round(b, 3), round(c, 3), round(d, 3), net) for (a, b), (c, d) in zip(points, points[1:]))


#: twenty turns within 8 x 8 mm (336 mm, 21 times half the way round), and a line of ten strokes (104 mm, 7 times)
COIL = [(54 + a * (4 - 0.2 * k), 15 + b * (4 - 0.2 * k)) for k in range(20) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
LONG = [(20 + 10 * ((k + 1) // 2 % 2), 30 + 0.4 * (k // 2)) for k in range(20)]

BOARD = '\n'.join([
    '(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")',
    '(general (thickness 1.6)) (paper "A4")',
    '(layers (0 "F.Cu" signal) (4 "In1.Cu" power) (6 "In2.Cu" signal) (2 "B.Cu" signal)',
    ' (13 "F.Paste" user) (15 "B.Paste" user) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)',
    ' (17 "Dwgs.User" user) (25 "Edge.Cuts" user) (27 "Margin" user) (41 "User.2" user))',
    '(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "COIL") (net 3 "LONG") (net 4 "HATCH")',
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
    '(via (at 20 20) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))', run_of(COIL, 2), run_of(LONG, 3), run_of([(x - 42, y - 3) for x, y in COIL], 4),
    '(footprint "many" (layer "F.Cu") (at 20 36) (property "Reference" "J1" (at 0 -2 0) (layer "F.SilkS")',
    ' (effects (font (size 1 1) (thickness 0.15)))) ' + ''.join(PAD.format(k, 2 * k - 12).replace('(net 1 "A")', '(net 4 "HATCH")') for k in range(1, 13)) + ')',
    '(via (at 35 30) (size 3.5) (drill 3.2) (layers "F.Cu" "B.Cu") (net 1))',
    # a wire's place at the end of one track, and a current's way from one layer to the other, by tracks and by a track and the pour
    '(via (at 48 34) (size 1.7) (drill 1.2) (layers "F.Cu" "B.Cu") (net 3))', '(segment (start 48 34) (end 48 37) (width 0.5) (layer "F.Cu") (net 3))',
    '(via (at 34 34) (size 1.8) (drill 1.3) (layers "F.Cu" "B.Cu") (net 3))', '(segment (start 34 34) (end 34 37) (width 0.5) (layer "F.Cu") (net 3))',
    '(segment (start 34 34.5) (end 38 34.5) (width 0.5) (layer "B.Cu") (net 3))',
    '(via (at 27 12) (size 1.9) (drill 1.4) (layers "F.Cu" "B.Cu") (net 1))', '(segment (start 27 12) (end 27 10) (width 0.5) (layer "F.Cu") (net 1))',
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


def prepared(kpy, *cmd):
    r = subprocess.run([kpy, *map(str, cmd)], capture_output=True, text=True, timeout=200)
    taken = re.search(r'OK removed (\d+) tracks', r.stdout)
    if r.returncode or not taken:
        raise SystemExit(f'BROKEN TEST: {cmd[0]} said {r.returncode}: {r.stdout}{r.stderr[-800:]}')
    want('A. tracks and vias taken', int(taken.group(1)), len(LONG) + len(COIL) + 6)
    return Path(evidence(str(cmd[-1])))


def test_scripts():
    preps = sorted(p for p in STRESS.glob('prep_set*.sh'))
    if len(preps) < 30:
        raise SystemExit(f'BROKEN TEST: {len(preps)} prep scripts found')
    for p in preps:
        call = re.search(r'^ *"\$KPY" "\$PREP" (.*(?:\\\n.*)?)$', p.read_text(encoding='utf-8'), re.M)
        want(f'D. {p.name} calls it', bool(call), True)
        want(f'D. {p.name} calls it without an option', bool(call) and '--' in call.group(1), False)


def test_board(kpy, tmp):
    src = tmp / 'board.kicad_pcb'
    src.write_text(BOARD, encoding='utf-8')
    b = prepared(kpy, PREP, src, tmp / 'routed.kicad_pcb', tmp / 'b.kicad_pcb')
    text = b.read_text(encoding='utf-8')
    a = subprocess.run([kpy, '-c', AREA, str(b)], capture_output=True, text=True, timeout=200)
    m = re.search(r'^AREA (\d) (\S+)', a.stdout, re.M)
    if not m:
        raise SystemExit(f'BROKEN TEST: KiCad does not read the prepared board: {a.stderr[-800:]}')
    want('A. the outline reads as closed', m.group(1), '1')
    want('A. the outline as drawn', drawn(text, 'Edge.Cuts'), ['gr_arc'] * 4 + ['gr_circle'] + ['gr_line'] * 4)
    if abs(float(m.group(2)) - (2400 - (4 - math.pi) * 25 - math.pi * 4)) > 0.05:
        FAILS.append(f'A. its area: {m.group(2)}')
    want('A. pours left', drawn(text, 'B.Cu'), [])
    for layer, kinds in (('Margin', ['gr_line']), ('F.Mask', ['gr_rect', 'zone']), ('B.Paste', ['gr_circle']), ('User.2', ['gr_rect']),
                         ('F.Cu', ['zone']), ('F.SilkS', []), ('Dwgs.User', [])):
        want(f'B. on {layer}', drawn(text, layer), kinds)
    want('B. the rule area', text.count('(keepout'), 1)
    want('B. types of the copper layers', re.findall(r'\(\d+ "\w+\.Cu" (\w+)', text), ['signal', 'power', 'signal', 'signal'])
    left = re.findall(r'\n\t\((segment|via|arc)\b(.*?)\n\t\)', text, re.S)
    want('C. copper left', sorted({(k, (re.findall(r'\(drill ([\d.]+)\)', s) or [''])[0], '(net "COIL")' in s, '(locked yes)' in s) for k, s in left}),
         [('segment', '', True, True), ('via', '1.2', False, True), ('via', '3.2', False, True)])
    want('C. the whole coil', sum(k == 'segment' for k, _s in left), len(COIL) - 1)
    r = subprocess.run([kpy, str(PREP), 'src', 'routed', 'stripped', '--other'], capture_output=True, text=True, timeout=200)
    want('D. an option', (r.returncode, r.stderr.strip()), (1, 'usage: prep_set2.py <src.kicad_pcb> <routed_dst.kicad_pcb> <stripped_dst.kicad_pcb>'))

    (tmp / 'boards_set1').mkdir()
    shutil.copy(tmp / 'routed.kicad_pcb', tmp / 'boards_set1' / 'b.kicad_pcb')
    r = subprocess.run([kpy, str(STRESS / 'strip_routing.py'), 'b'], capture_output=True, text=True, timeout=200, env=dict(os.environ, STRESS_DIR=str(tmp)))
    other = tmp / 'boards_unrouted_set1' / 'b.kicad_pcb'
    if r.returncode or not other.exists():
        raise SystemExit(f'BROKEN TEST: strip_routing.py said {r.returncode}: {r.stdout}{r.stderr[-800:]}')
    lines = lambda s: sorted(re.sub(r'\(uuid "[^"]*"\)', '', s).split('\n'))                                    # noqa: E731
    want('E. strip_routing.py makes the same board', lines(other.read_text(encoding='utf-8')) == lines(text), True)


def main():
    test_scripts()
    kpy = find_kicad_python()
    if kpy:
        tmp = Path(tempfile.mkdtemp(prefix='prep_as_drawn_'))
        try:
            test_board(kpy, tmp)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    for f in FAILS:
        print('  FAIL ', f)
    if FAILS:
        return 1
    if not kpy:
        print('SKIP: no KiCad python; D alone was checked, and holds')
        return SKIP_EXIT
    print('PASS: the board as it is, less its tracks, vias and pours')
    return 0


if __name__ == '__main__':
    sys.exit(main())
