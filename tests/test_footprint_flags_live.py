#!/usr/bin/env python3
"""A footprint's flags read the same off the live board in KiCad 9 and 10.

"Allow bridged solder mask apertures" is a bit of FOOTPRINT.GetAttributes in
KiCad 9 and a call of its own, AllowSolderMaskBridges, in KiCad 10. The
plugin's reader knew the call alone, so in KiCad 9 the flag was lost: a run in
the plugin kept other nets' tracks out of the mask openings of a part that
allows it, and laid other copper than route.py on the same board.

A part with every flag is read off the file and off the live board, as the
installed KiCad has them and with the two calls taken away and the two bits put
in, as KiCad 9 has them. Skips (77) without KiCad's bundled python.

    python3 tests/test_footprint_flags_live.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
RUN_ALL_TIMEOUT = 300

BOARD = '''(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "") (net 1 "A")
%s)
'''
PART = '''  (footprint "t:R" (layer "F.Cu") (at %d 5)
    (property "Reference" "R%d" (at 0 0) (layer "F.SilkS"))
    (attr %s)
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "A")))
'''
FLAGS = (('smd board_only exclude_from_pos_files exclude_from_bom allow_missing_courtyard allow_soldermask_bridges dnp',
          'smd allow_missing_courtyard', 'smd allow_soldermask_bridges', 'smd'))

PROBE = r'''
import json, os, sys
root, board, nine = sys.argv[1:4]
for p in (os.path.join(root, 'py_router'), root):
    sys.path.insert(0, p)
import pcbnew
F = pcbnew.FOOTPRINT
if nine == '1' and hasattr(F, 'AllowSolderMaskBridges'):
    bits, courtyard, mask = F.GetAttributes, F.AllowMissingCourtyard, F.AllowSolderMaskBridges
    del F.AllowSolderMaskBridges, F.AllowMissingCourtyard
    pcbnew.FP_ALLOW_SOLDERMASK_BRIDGES, pcbnew.FP_ALLOW_MISSING_COURTYARD = 1 << 20, 1 << 21
    F.GetAttributes = lambda f: bits(f) | (1 << 20) * bool(mask(f)) | (1 << 21) * bool(courtyard(f))
from kicad_parser import build_pcb_data_from_board
got = build_pcb_data_from_board(pcbnew.LoadBoard(board)).footprints
print('RESULT ' + json.dumps([pcbnew.GetBuildVersion(), {r: sorted(f.attrs) for r, f in got.items()}]))
'''


def main():
    from kicad_exact_fill import find_kicad_python
    from kicad_parser import parse_kicad_pcb
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return 77
    fails = 0
    with tempfile.TemporaryDirectory(prefix='t_flags_') as d:
        board = os.path.join(d, 'b.kicad_pcb')
        with open(board, 'w', encoding='utf-8') as f:
            f.write(BOARD % ''.join(PART % (5 * i, i, flags) for i, flags in enumerate(FLAGS, 1)))
        want = {f'R{i}': sorted(flags.split()) for i, flags in enumerate(FLAGS, 1)}
        said = [('the file', {r: sorted(f.attrs) for r, f in parse_kicad_pcb(board).footprints.items()})]
        for what, nine in (("the live board", '0'), ("the live board, KiCad 9's way", '1')):
            r = subprocess.run([kpy, '-X', 'utf8', '-c', PROBE, ROOT, board, nine], capture_output=True, text=True, timeout=240)
            rows = [json.loads(ln[len('RESULT '):]) for ln in r.stdout.splitlines() if ln.startswith('RESULT ')]
            if len(rows) != 1:
                print(f'BROKEN TEST: the pcbnew probe exited {r.returncode}:\n{r.stdout[-2000:]}\n{r.stderr[-3000:]}')
                return 1
            said.append((f'{what} ({rows[0][0]})', rows[0][1]))
        for what, got in said:
            ok = got == want
            fails += not ok
            print(f"  {'PASS' if ok else 'FAIL'} {what}: every part's flags" + ('' if ok else f'\n       {got}\n  not  {want}'))
    print('FAILED' if fails else 'ALL PASS')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
