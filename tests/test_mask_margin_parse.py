#!/usr/bin/env python3
"""The solder-mask margin of a pad (Pad / Footprint.mask_margin, BoardInfo.pad_to_mask_clearance and
paste_apertures.resolve_mask_margin): its own, else its footprint's, else the board's; an explicit 0 is unset up to file
version 20240201 and a value after it. The pcbnew path and KiCad's own resolved value: tests/gui_parity/
test_962_paste_parity.py. The reader of it, the finishing step: tests/test_1033_rail_widths.py, 14.

  python3 tests/test_mask_margin_parse.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import parse_kicad_pcb  # noqa: E402
from paste_apertures import mask_openings, resolve_mask_margin  # noqa: E402

BOARD = '''(kicad_pcb (version %s) (generator "pcbnew") (general (thickness 1.6))
 (paper "A4") (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (39 "F.Mask" user) (44 "Edge.Cuts" user))
 (setup (pad_to_mask_clearance 0.03)) (net 0 "") (net 1 "/A")
 (footprint "L:P" (layer "F.Cu") (at 20 20)
  (property "Reference" "U1" (at 0 0 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
  (solder_mask_margin 0.05)
  (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "/A") (solder_mask_margin 0.102))
  (pad "2" smd rect (at 3 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "/A"))
  (pad "3" smd rect (at 6 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "/A") (solder_mask_margin 0))
  (pad "4" smd rect (at 9 0) (size 1 0.4) (layers "F.Cu" "F.Mask") (net 1 "/A") (solder_mask_margin -0.5)))
 (footprint "L:Q" (layer "F.Cu") (at 20 30)
  (property "Reference" "U2" (at 0 0 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
  (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "/A"))))
'''
fails = []
with tempfile.TemporaryDirectory() as td:
    # (pads U1.1-4, U2.1; a margin below minus half the pad closes the opening and no more)
    for version, want in (('20240108', [0.102, 0.05, 0.05, -0.2, 0.03]), ('20241229', [0.102, 0.05, 0.0, -0.2, 0.03])):
        path = os.path.join(td, version + '.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(BOARD % version)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        got = [resolve_mask_margin(p, fp, pcb.board_info) for fp in pcb.footprints.values() for p in fp.pads]
        good = len(got) == len(want) and all(abs(a - b) < 1e-9 for a, b in zip(got, want))
        print(('ok   ' if good else 'FAIL ') + f'file version {version}: {got}')
        if not good:
            fails.append(version)
# (the openings: pad 1's edge at y 20.5, opened 0.102 mm past it, seen from a line at y 21 and from one inside)
o = mask_openings(pcb)
first = o[0]
good = (len(o) == 5 and {x.layer for x in o} == {'F.Mask'} and abs(first.track_distance(19, 21, 21, 21) - 0.398) < 1e-9
        and first.track_distance(19, 20.55, 21, 20.55) < 0 and first.centre == (20.0, 20.0) and first.reach > 0.8)
print(('ok   ' if good else 'FAIL ') + f'mask_openings: {len(o)} on the front, {first.track_distance(19, 21, 21, 21):.3f} mm from the first')
if not good:
    fails.append('openings')
print('FAILED' if fails else 'PASSED')
sys.exit(1 if fails else 0)
