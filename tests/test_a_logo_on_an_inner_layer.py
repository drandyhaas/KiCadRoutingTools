#!/usr/bin/env python3
"""A LOGO DRAWN IN COPPER ON AN INNER LAYER is copper (kicad_parser.logo_copper_layers).

  python3 tests/test_a_logo_on_an_inner_layer.py

The writer moves the art of a footprint without pads off the two outer layers to silk, and the parser left all its copper out for that reason (#146, #908). On an
inner layer nobody moves it. One board shipped a track straight across such a logo: a short.

1. Read from the file: the shapes on inner layers are there, those on the outer ones are not, and the part is named among what is not modelled for these alone.
2. check_drc sees a track across it; route.py takes its track round it.
3. The live board (KiCad's own Python) is read the same. Without that Python this part is said to be skipped.
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_exact_fill import find_kicad_python  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import tool  # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:400]}' if detail != '' and not good else ''))


ids = iter(range(1, 10 ** 6))
u = lambda: '00000000-0000-4000-8000-%012d' % next(ids)        # noqa: E731


def board(path, tracks=''):
    """four layers, 20 mm square: plated pads of A at (4, 10) and (16, 10); LOGO1 with a filled square at (10, 10) on In1 and one on the front, a line on In2 and the front both; LOGO2 with a square on the front alone"""
    poly = lambda x, y, r, layers: f'    (fp_poly (pts (xy {x - r} {y - r}) (xy {x + r} {y - r}) (xy {x + r} {y + r}) (xy {x - r} {y + r})) (stroke (width 0) (type solid)) (fill yes) {layers} (uuid "{u()}"))\n'      # noqa: E731
    part = lambda ref, x, y, body: f'  (footprint "t:{ref}" (layer "F.Cu") (uuid "{u()}") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{u()}"))\n{body}  )\n'      # noqa: E731
    pad = lambda: f'    (pad "1" thru_hole circle (at 0 0) (size 1.2 1.2) (drill 0.6) (layers "*.Cu" "*.Mask") (net 1 "A") (uuid "{u()}"))\n'      # noqa: E731
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
                 '  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))\n'
                 '  (setup (pad_to_mask_clearance 0))\n  (net 0 "")\n  (net 1 "A")\n' + part('P1', 4, 10, pad()) + part('P2', 16, 10, pad())
                 + part('LOGO1', 10, 10, poly(0, 0, 2, '(layer "In1.Cu")') + poly(0, 5, 1, '(layer "F.Cu")')
                        + f'    (fp_line (start -2 -4) (end 2 -4) (stroke (width 0.2) (type solid)) (layers "F.Cu" "In2.Cu") (uuid "{u()}"))\n')
                 + part('LOGO2', 4, 16, poly(0, 0, 1, '(layer "F.Cu")')) + tracks
                 + f'  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts") (uuid "{u()}"))\n)\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'net_settings': {'classes': [dict(name='Default', clearance=0.2, track_width=0.2, via_diameter=0.6, via_drill=0.3)]}}, fh)


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def art(p):
    """the drawn copper: [(owner, layer, its ends)]"""
    return sorted((s.owner_ref, s.layer, *sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))))) for s in p.segments if s.graphic)


LIVE = '''
import contextlib, io, json, sys
sys.path.insert(0, sys.argv[1])
import pcbnew
from kicad_parser import build_pcb_data_from_board
with contextlib.redirect_stdout(io.StringIO()):
    p = build_pcb_data_from_board(pcbnew.LoadBoard(sys.argv[2]))
print('RESULT ' + json.dumps([sorted((s.owner_ref, s.layer, *sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))))) for s in p.segments if s.graphic),
                              sorted((d['owner_ref'], d['kind']) for d in p.graphic_copper_unmeasured)]))
'''
with tempfile.TemporaryDirectory() as td:
    at = os.path.join(td, 'a.kicad_pcb')
    board(at)
    p = read(at)
    here = art(p)
    check("1. the square on In1 and the line's copy on In2 are read", [r[:2] for r in here] == [('LOGO1', 'In1.Cu')] * 4 + [('LOGO1', 'In2.Cu')], here)
    check('1. ...both parts named for what they draw on the outer layers', sorted((d['owner_ref'], d['kind']) for d in p.graphic_copper_unmeasured) == [('LOGO1', 'logo'), ('LOGO2', 'logo')], p.graphic_copper_unmeasured)

    across = os.path.join(td, 'b.kicad_pcb')
    board(across, f'  (segment (start 4 10) (end 16 10) (width 0.2) (layer "In1.Cu") (net 1) (uuid "{u()}"))\n')
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('check_drc.py'), across, '--clearance', '0.2'], capture_output=True, text=True, encoding='utf-8')
    check('2. a track across it is a violation', r.returncode == 1 and re.search(r'graphic', r.stdout) and 'LOGO1' in r.stdout, r.stdout[-600:])
    out = os.path.join(td, 'c.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), at, out, '--nets', 'A', '--layers', 'In1.Cu', '--track-width', '0.2', '--clearance', '0.2', '--via-size', '0.6', '--via-drill', '0.3'], capture_output=True, text=True, encoding='utf-8')
    if not os.path.exists(out):
        raise SystemExit(f'BROKEN TEST: route.py (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
    ours = [s for s in read(out).segments if s.net_id and not s.graphic]
    near = [min(max(abs(s.start_x + (s.end_x - s.start_x) * k / 50 - 10), abs(s.start_y + (s.end_y - s.start_y) * k / 50 - 10)) for k in range(51)) for s in ours]
    check('2. ...and the route goes round it', ours and all(s.layer == 'In1.Cu' for s in ours) and min(near) >= 2.0 + 0.2 + 0.1 - 1e-6, near)

    py = find_kicad_python()
    if not py:
        print("skip 3. no KiCad Python here: the live board's reading is not compared")
    else:
        r = subprocess.run([py, '-c', LIVE, os.path.join(ROOT, 'py_router'), at], capture_output=True, text=True, encoding='utf-8')
        m = re.search(r'^RESULT (.*)$', r.stdout, re.M)
        if not m:
            raise SystemExit(f'BROKEN TEST: the live reading (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
        live, named = json.loads(m.group(1))
        check('3. the live board is read the same', [(a, b, tuple(c), tuple(d)) for a, b, c, d in live] == here and named == [['LOGO1', 'logo'], ['LOGO2', 'logo']], (live, named))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
