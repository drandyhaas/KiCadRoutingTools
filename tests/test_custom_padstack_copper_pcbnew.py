#!/usr/bin/env python3
"""Both parse paths read a padstack's custom layers as KiCad holds them.

tests/test_custom_padstack_copper.py holds the text parser to one such pad as it is drawn. This one asks KiCad: in its bundled python a
board of four pads -- a custom back under an oval, custom inner layers under a circle, a custom front over a plain back, and a stack
of plain shapes, a rect's corners past the oval of the front -- is posed at 0 / 90 / 37 degrees, on either side, with and without a
copper offset (another on the back than on the front), and saved. For every pad and every copper layer it is on:

  - `pad_on_layer`'s copper is the pad's effective polygon there: every point round the pad stands as far from the one as from the
    other, within pcbnew's own 5 um arc error and the 1 um a round anchor's outline stands past its circle;
  - the pad's own model leaves none of it out (clearance is kept from that model);
  - build_pcb_data_from_board and parse_kicad_pcb agree on the pad (compare_pcb_data).

Exits 77 (SKIP) only when KiCad's bundled python cannot be found.

    python3 tests/test_custom_padstack_copper_pcbnew.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from kicad_exact_fill import find_kicad_python                          # noqa: E402
from run_utils import evidence                                          # noqa: E402

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77
BULGE = '''(primitives (gr_poly (pts (xy 1.3 -0.9) (arc (start -1.3 -0.9) (mid -1.6 0) (end -1.3 0.9))
    (arc (start 1.3 0.9) (mid 1.6 0) (end 1.3 -0.9))) (width 0) (fill yes)))'''
LOBE = '(primitives (gr_poly (pts (xy 0 -0.3) (xy 1.7 -0.3) (xy 1.4 0.5) (xy 0 0.6)) (width 0.1) (fill yes)) (gr_circle (center -0.9 0.2) (end -0.5 0.2) (width 0) (fill yes)))'
PADS = {
    'BACK': f'thru_hole oval (at 0 0) (size 2.5 1.3) (drill 0.8) (layers "*.Cu" "*.Mask") (padstack (mode custom) '
            f'(layer "B.Cu" (shape custom) (size 2.6 1.8) (options (anchor rect)) {BULGE}))',
    'INNER': f'thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu" "*.Mask") (padstack (mode front_inner_back) '
             f'(layer "Inner" (shape custom) (size 1.2 1.2) (options (anchor circle)) {LOBE}) (layer "B.Cu" (shape rect) (size 1.8 1.4)))',
    'FRONT': f'thru_hole custom (at 0 0) (size 1.2 1.2) (drill 0.8) (layers "*.Cu" "*.Mask") (options (clearance outline) (anchor rect)) {LOBE} '
             f'(padstack (mode custom) (layer "In1.Cu" (shape circle) (size 1.4 1.4)) (layer "In2.Cu" (shape circle) (size 1.4 1.4)) '
             f'(layer "B.Cu" (shape roundrect) (size 2.2 1.5) (roundrect_rratio 0.2)))',
    'PLAIN': 'thru_hole oval (at 0 0) (size 2.5 1.3) (drill 0.8) (layers "*.Cu" "*.Mask") (padstack (mode front_inner_back) '
             '(layer "Inner" (shape circle) (size 1.3 1.3)) (layer "B.Cu" (shape rect) (size 2 1.8)))',
}
BOARD = '''(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))
 (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))
 (setup (pad_to_mask_clearance 0))
''' + ''.join(f' (footprint "t:{ref}" (layer "F.Cu") (uuid "00000000-0000-0000-0000-00000000000{i}") (at {10 + 8 * i} 10)\n'
              f'  (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n  (pad "1" {text.replace("(padstack", f"""(uuid "00000000-0000-0000-0000-0000000000a{i}") (padstack""")}))\n'
              for i, (ref, text) in enumerate(PADS.items())) + ')\n'

PROBE = r'''
import copy, itertools, json, sys
sys.path.insert(0, sys.argv[1])
import pcbnew
from kicad_parser import parse_kicad_pcb, build_pcb_data_from_board, compare_pcb_data, pad_on_layer
from check_drc import point_to_pad_distance
board, n, MM = pcbnew.LoadBoard(sys.argv[2]), 0, pcbnew.FromMM
base = {f.GetReference(): f for f in board.GetFootprints()}
for (ref, f), turn, back, offset in itertools.product(sorted(base.items()), (0, 90, 37), (False, True), (False, True)):
    g = pcbnew.Cast_to_FOOTPRINT(f.Duplicate(False)); n += 1
    g.SetReference(f'{ref}_{turn}_{"back" if back else "front"}{"_off" if offset else ""}')
    board.Add(g)
    if offset:                                          # (the front's own, and another for the back)
        g.Pads()[0].SetOffset(pcbnew.F_Cu, pcbnew.VECTOR2I(MM(0.3), MM(-0.1)))
        g.Pads()[0].SetOffset(pcbnew.B_Cu, pcbnew.VECTOR2I(MM(-0.2), MM(0.15)))
    g.SetPosition(pcbnew.VECTOR2I(MM(10 + 8 * (n % 12)), MM(20 + 8 * (n // 12))))
    g.SetOrientation(pcbnew.EDA_ANGLE(turn, pcbnew.DEGREES_T))
    if back:
        g.Flip(g.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
pcbnew.SaveBoard(sys.argv[3], board)
live = pcbnew.LoadBoard(sys.argv[3])
text, built = parse_kicad_pcb(sys.argv[3]), build_pcb_data_from_board(live)
diffs, rows = compare_pcb_data(built, text), []
for f in live.GetFootprints():
    ref, kp, p = f.GetReference(), f.Pads()[0], text.footprints[f.GetReference()].pads[0]
    for name in text.board_info.copper_layers:
        s, kicad, q = kp.GetEffectivePolygon(live.GetLayerID(name)), copy.copy(p), pad_on_layer(p, name)
        kicad.polygons = [[(o.CPoint(j).x / 1e6, o.CPoint(j).y / 1e6) for j in range(o.PointCount())] for o in (s.Outline(i) for i in range(s.OutlineCount()))]
        at = [(p.global_x + i * 0.12, p.global_y + j * 0.12) for i in range(-20, 21) for j in range(-20, 21)]
        far = [(point_to_pad_distance(*a, kicad), point_to_pad_distance(*a, q), point_to_pad_distance(*a, p)) for a in at]
        rows.append(dict(ref=ref, layer=name, apart=max(abs(k - o) for k, o, _m in far), left_out=max(m - k for k, _o, m in far), stack=bool(p.layer_copper)))
print('RESULT ' + json.dumps(dict(rows=rows, diffs=[d for d in diffs if d.startswith('Pad ')])))
'''


def main():
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return SKIP_EXIT
    with tempfile.TemporaryDirectory() as td:
        src = os.path.join(td, 'pads.kicad_pcb')
        with open(src, 'w', encoding='utf-8', newline='\n') as fh:
            fh.write(BOARD)
        evidence(src, 'the board of padstacks')
        r = subprocess.run([kpy, '-c', PROBE, os.path.join(ROOT, 'py_router'), src, os.path.join(td, 'posed.kicad_pcb')],
                           capture_output=True, text=True, timeout=240)
    got = next((json.loads(ln[7:]) for ln in r.stdout.splitlines() if ln.startswith('RESULT ')), None)
    if r.returncode or not got:
        print(f'BROKEN TEST: the probe gave no result (exit {r.returncode}):\n{r.stdout[-1500:]}\n{r.stderr[-2500:]}')
        return 2
    fails = []

    def expect(cond, what):
        print(('  ok   ' if cond else '  FAIL ') + what)
        if not cond:
            fails.append(what)

    rows = got['rows']
    expect(len(rows) == 4 * 13 * 4 and all(w['stack'] for w in rows), f'{len(rows)} pad layers posed, every pad with a stack')
    for ref in PADS:
        mine = [w for w in rows if w['ref'].split('_')[0] == ref]
        for key, what in (('apart', "a layer's copper off KiCad's"), ('left_out', "KiCad's copper outside the pad's own model")):
            w = max(mine, key=lambda m: m[key])
            expect(w[key] < 0.007, f'{ref}: {what}: at most {w[key] * 1000:.1f} um ({w["ref"]} {w["layer"]})')
    expect(not got['diffs'], f'the two parse paths differ on {len(got["diffs"])} pads {got["diffs"][:2]}')
    print(f'\n{len(fails)} FAILED' if fails else '\nPASS')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
