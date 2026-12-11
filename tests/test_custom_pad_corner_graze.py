#!/usr/bin/env python3
"""A track 1-2 um inside a custom pad's clearance at one of the pad's corners is seen
(py_router/check_drc.py: _segment_to_polys_distance).

  python3 tests/test_custom_pad_corner_graze.py

Measured in a chain: a route step laid a 0.1 mm track on a 45-degree diagonal between grid cells past the corner of
a custom (polygon) pad drawn off its anchor. KiCad graded it 0.0882 mm off the pad against a 0.0900 mm clearance;
check_drc read 0.0890, and at the chain's grading margin passed it: it measured a track against a polygon at samples
along the track (every 0.05 mm, ten at the least), which read the track's closest approach to the corner only where
a sample fell -- 0.8 um too far there.

The pad here: a 1.2 x 1.0 mm polygon whose corner nearest the track IS the pad's anchor, the polygon off to one side;
its anchor a circle of a nanometre (as the measured pad's was), so the polygon alone is the copper to a nanometre.

1. check_drc measures the track against the pad exactly (the corner's distance to the track), and at margin 0 flags a
   track 1.5 um inside the clearance whose sampled reading is outside it.
"""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import run_utils  # noqa: E402

BAD = []
N = [0]
STEP, TRACK, CLR = 0.1, 0.1, 0.09
REACH = TRACK / 2 + CLR                         # a track centre's keep-out from the pad: 0.14 mm
ANCHOR = (50.037, 50.058)                       # the pad's anchor, off the grid -- the polygon's corner
POLY = ((0, 0), (1.2, 0), (1.2, -1.0), (0, -1.0))   # pad-relative: right of and above the anchor
SHORT = 0.0015                                  # the graze: 1.5 um inside the clearance


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def graze_track():
    """a 45-degree track (dx = dy = 0.3) passing the anchor corner on its lower-left side, its closest approach midway
    between two of the ten samples check_drc read, SHORT inside the clearance"""
    d = REACH - SHORT                           # centreline to corner
    u = (1 / math.sqrt(2), 1 / math.sqrt(2))     # along the track
    n = (1 / math.sqrt(2), -1 / math.sqrt(2))    # from the track toward the corner (the polygon lies beyond it)
    foot = (ANCHOR[0] - d * n[0], ANCHOR[1] - d * n[1])
    L = 0.3 * math.sqrt(2)
    t0 = 0.05 * L                               # the foot at t = 0.05: between samples 0 and 0.1
    a = (foot[0] - t0 * u[0], foot[1] - t0 * u[1])
    b = (a[0] + 0.3, a[1] + 0.3)
    return a, b


def board(path, track):
    """(45, 45)-(55, 55), F.Cu and B.Cu: a footprint at ANCHOR with one custom pad (net GND, POLY), and, given, a track
    of net SIG on F.Cu"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    pts = ' '.join(f'(xy {x} {y})' for x, y in POLY)
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "GND")', '\t(net 2 "SIG")',
         f'\t(footprint "synth:CP" (layer "F.Cu") (uuid "{U()}") (at {ANCHOR[0]} {ANCHOR[1]})',
         f'\t\t(property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))',
         f'\t\t(pad "1" smd custom (at 0 0) (size 0.000001 0.000001) (layers "F.Cu") (net 1 "GND") '
         '(options (clearance outline) (anchor circle)) '
         f'(primitives (gr_poly (pts {pts}) (width 0) (fill yes))) (uuid "{U()}"))', '\t)']
    if track:
        (x1, y1), (x2, y2) = track
        L.append(f'\t(segment (start {x1:.6f} {y1:.6f}) (end {x2:.6f} {y2:.6f}) (width {TRACK}) (layer "F.Cu") '
                 f'(net 2) (uuid "{U()}"))')
    for (x1, y1), (x2, y2) in (((45, 45), (55, 45)), ((55, 45), (55, 55)), ((55, 55), (45, 55)), ((45, 55), (45, 45))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def poly_gap(x1, y1, x2, y2, poly):
    """exact distance from the segment to the polygon: 0 inside or across it, else the least segment-to-edge
    distance -- measured here, not by the code under test"""
    from geometry_utils import segment_to_segment_distance

    def inside(x, y):
        c = False
        for k in range(len(poly)):
            (ax, ay), (bx, by) = poly[k - 1], poly[k]
            if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
                c = not c
        return c
    if inside(x1, y1) or inside(x2, y2):
        return 0.0
    return min(segment_to_segment_distance(x1, y1, x2, y2, *poly[k - 1], *poly[k]) for k in range(len(poly)))


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    poly_abs = [(ANCHOR[0] + x, ANCHOR[1] + y) for x, y in POLY]
    (ax, ay), (bx, by) = graze_track()
    true_gap = poly_gap(ax, ay, bx, by, poly_abs) - TRACK / 2

    # ---- 1. check_drc's measurement
    b1 = os.path.join(td, 'graze.kicad_pcb')
    board(b1, ((ax, ay), (bx, by)))
    pcb = quiet(parse_kicad_pcb, b1)
    pad = pcb.footprints['U1'].pads[0]
    from check_drc import segment_to_pad_copper_distance
    seg = next(s for s in pcb.segments if s.layer == 'F.Cu')
    got = segment_to_pad_copper_distance(seg.start_x, seg.start_y, seg.end_x, seg.end_y, pad) - TRACK / 2
    check('1. check_drc measures a track against a custom pad exactly, at the pad\'s corner',
          abs(got - true_gap) < 1e-6 and abs(true_gap - (CLR - SHORT)) < 1e-9,
          f'it reads the track {got:.6f} mm off the pad, which stands {true_gap:.6f} mm off it '
          f'({1000 * (got - true_gap):.2f} um too far)' if abs(got - true_gap) >= 1e-6 else '')
    with open(os.path.splitext(b1)[0] + '.kicad_pro', 'w') as f:
        f.write('{}')
    d = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_drc.py'), b1, '--clearance', str(CLR),
                        '--clearance-margin', '0'],
                       capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
    dlog = d.stdout + d.stderr
    acc = run_utils._accident(dlog)
    check('   ...and check_drc.py at margin 0 flags the track 1.5 um inside the clearance',
          not acc and d.returncode == 1 and 'PAD-SEGMENT' in dlog,
          f'BROKEN TEST: check_drc died from {acc!r}' if acc else
          (f'exit {d.returncode}: ' + (' | '.join(ln.strip() for ln in dlog.splitlines()
                                                  if 'violation' in ln.lower())[:300] or dlog[-300:])))


print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
if BAD:
    print('FAILED: ' + '; '.join(BAD))
    sys.exit(1)
