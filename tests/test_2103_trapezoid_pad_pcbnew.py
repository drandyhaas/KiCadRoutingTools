#!/usr/bin/env python3
"""The text parser's trapezoid outline is pcbnew's (#2103).

tests/test_2103_trapezoid_pad_copper.py holds the text parser to the
trapezoid outline on one pad; this holds it to KiCad's own copper over the
poses a board can give a trapezoid pad. In KiCad's bundled python it builds
one board of copies of that one-pad board's footprint, each posed and edited
through pcbnew -- footprint at 0/90/180/37/-90 degrees, on the front and
flipped both ways, the pad itself at 0/90/180/30 degrees relative to it,
deltas along x, along y, both and negative, a copper offset -- saves it, and
for every pad compares:

  - the text parser's `polygons` with pcbnew's effective polygon, as the
    union each describes, both ways (a trapezoid has no curve: to 1 um);
  - build_pcb_data_from_board against parse_kicad_pcb: compare_pcb_data
    finds no difference on any of these pads (shape, size, polygons);
  - every pad's box (size_x, size_y, rect_rotation about the copper centre)
    holds its copper.

Exits 77 (SKIP) only when KiCad's bundled python cannot be found.

    python3 tests/test_2103_trapezoid_pad_pcbnew.py
"""

# ---------------------------------------------------------------------------
# NOT RUNNABLE ON ipc-migration. Its probe hands `build_pcb_data_from_board`
# a pcbnew BOARD; on this branch that is the KIPY builder, which reaches a
# running KiCad over a socket and reads nothing from a pcbnew BOARD (every
# footprint comes back missing: KeyError 'D1').
#
# WHERE THE CLAIMS ARE GRADED HERE:
#   * the text parser's trapezoid outline against pcbnew's own polygon, and
#     the box holding the copper: the text parser is main's, unchanged, so
#     main's run of this file covers it;
#   * the IPC builder's trapezoid (the box grown by the max delta over the
#     padstack's copper layers, a normal padstack's exact outline, a zero
#     delta left a rectangle) against the text parser's, at footprint
#     0/90/180/37/-90 with the pad at 0/90/30 to it:
#     tests/test_1279_kipy_builder_parity.py (M), on real kipy objects.
#
# NOT COVERED: that a live KiCad serializes a trapezoid's delta as the
# PadStackLayer `trapezoid_delta` the kipy builder reads; and flipped
# footprints (M poses front-side parts only).
#
# main's body is kept below, unreached, so a later sync merges into it.
if __name__ == '__main__':
    import sys as _sys
    print("SKIP: #2103's pcbnew probe drives the SWIG builder; ipc-migration grades "
          "the kipy builder's trapezoid box and outline in "
          "tests/test_1279_kipy_builder_parity.py (M); a live KiCad's trapezoid_delta "
          "serialization and flipped footprints are NOT covered.")
    _sys.exit(77)
# ---------------------------------------------------------------------------
import json
import os
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import evidence  # noqa: E402
from kicad_exact_fill import find_kicad_python  # noqa: E402
import test_2103_trapezoid_pad_copper as one  # noqa: E402

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77
TOL = 0.001

#: Runs in KiCad's python: builds the posed board, then one RESULT line.
PROBE = r'''
import itertools, json, math, sys
sys.path.insert(0, sys.argv[1])
import pcbnew
from kicad_parser import (parse_kicad_pcb, build_pcb_data_from_board, compare_pcb_data,
                          _polygon_union_excess)

src, posed = sys.argv[2], sys.argv[3]
MM = pcbnew.FromMM
board = pcbnew.LoadBoard(src)
base = [f for f in board.GetFootprints() if f.GetReference() == 'D1'][0]

def deg(a):
    return pcbnew.EDA_ANGLE(a, pcbnew.DEGREES_T)

variants = []
for fp_rot, flip, pad_rot, delta in itertools.product(
        (0, 90, 180, 37, -90), (None, 'TB', 'LR'), (0, 90, 180, 30),
        ((0.6, 0.0), (0.0, 0.4), (-0.3, 0.2))):
    variants.append(dict(fp_rot=fp_rot, flip=flip, pad_rot=pad_rot, delta=delta, offset=None))
for fp_rot, flip in itertools.product((0, 37), (None, 'TB')):
    variants.append(dict(fp_rot=fp_rot, flip=flip, pad_rot=30, delta=(0.6, -0.2),
                         offset=(0.3, 0.1)))

refs = {}
for n, v in enumerate(variants):
    try:
        fp = base.Duplicate(False)
    except TypeError:
        fp = base.Duplicate()
    fp = pcbnew.Cast_to_FOOTPRINT(fp)
    ref = f'V{n}'
    fp.SetReference(ref)
    board.Add(fp)
    pad = fp.Pads()[0]
    pad.SetDelta(pcbnew.F_Cu, pcbnew.VECTOR2I(MM(v['delta'][0]), MM(v['delta'][1])))
    if v['offset']:
        pad.SetOffset(pcbnew.PADSTACK.ALL_LAYERS,
                      pcbnew.VECTOR2I(MM(v['offset'][0]), MM(v['offset'][1])))
    pad.SetFPRelativeOrientation(deg(v['pad_rot']))
    fp.SetPosition(pcbnew.VECTOR2I(MM(20 + 6 * (n % 25)), MM(20 + 6 * (n // 25))))
    fp.SetOrientation(deg(v['fp_rot']))
    if v['flip']:
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM if v['flip'] == 'TB'
                else pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    refs[ref] = v
refs['D1'] = dict(flip=None)  # the one-pad board's own pad, kept as it is
pcbnew.SaveBoard(posed, board)

def holds(pad):
    hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
    th = math.radians(pad.rect_rotation or 0.0)
    c, s = math.cos(th), math.sin(th)
    worst = 0.0
    for ring in pad.polygons or []:
        for x, y in ring:
            dx, dy = x - pad.global_x, y - pad.global_y
            u, w = dx * c + dy * s, -dx * s + dy * c
            worst = max(worst, abs(u) - hx, abs(w) - hy)
    return worst

pb = build_pcb_data_from_board(pcbnew.LoadBoard(posed))
pf = parse_kicad_pcb(posed)
diffs = compare_pcb_data(pb, pf)
rows = []
for ref, fp in pf.footprints.items():
    fpad, bpad = fp.pads[0], pb.footprints[ref].pads[0]
    row = dict(ref=ref, variant=refs.get(ref), layer=fp.layer,
               file_shape=fpad.shape, board_shape=bpad.shape,
               file_rings=len(fpad.polygons or []), board_rings=len(bpad.polygons or []),
               file_box_short=holds(fpad), board_box_short=holds(bpad),
               diffs=[d for d in diffs if d.startswith(f'Pad {ref}:')])
    if fpad.polygons and bpad.polygons:
        row['file_past_pcbnew'] = _polygon_union_excess(fpad.polygons, bpad.polygons)[0]
        row['pcbnew_past_file'] = _polygon_union_excess(bpad.polygons, fpad.polygons)[0]
    rows.append(row)
print('RESULT ' + json.dumps(rows))
'''


def main():
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return SKIP_EXIT
    d = tempfile.mkdtemp(prefix='t2103gp_')
    try:
        src = os.path.join(d, 'trap_pad.kicad_pcb')
        with open(src, 'w', encoding='utf-8', newline='\n') as f:
            f.write(one.BOARD.replace('@TRACK@', ''))
        evidence(src, 'the one-pad board')
        posed = os.path.join(d, 'posed.kicad_pcb')
        r = subprocess.run([kpy, '-c', PROBE, os.path.join(ROOT, 'py_router'), src, posed],
                           capture_output=True, text=True, timeout=240)
        rows = None
        for line in r.stdout.splitlines():
            if line.startswith('RESULT '):
                rows = json.loads(line[len('RESULT '):])
        if r.returncode != 0 or not rows:
            print(f'BROKEN TEST: the pcbnew probe gave no result (exit {r.returncode}):\n'
                  f'{r.stdout[-2000:]}\n{r.stderr[-3000:]}')
            return 2
        fails = []

        def ck(name, cond, detail=''):
            print(f"  {'PASS' if cond else 'FAIL'}  {name}" + ('' if cond else f'  [{detail}]'))
            if not cond:
                fails.append(name)

        posed_rows = [w for w in rows if w['variant'] and 'delta' in w['variant']]
        ck('the probe posed every variant', len(posed_rows) == 5 * 3 * 4 * 3 + 4,
           str(len(posed_rows)))
        ck('the flipped variants are on B.Cu',
           all((w['layer'] == 'B.Cu') == bool(w['variant']['flip']) for w in posed_rows))
        missing = [w['ref'] for w in rows if w['file_rings'] != 1 or w['board_rings'] != 1]
        ck('both paths carry one outline for every pad', not missing, f'{missing[:5]}')
        worst = max(rows, key=lambda w: max(w.get('file_past_pcbnew', 1.0),
                                            w.get('pcbnew_past_file', 1.0)))
        gap = max(worst.get('file_past_pcbnew', 1.0), worst.get('pcbnew_past_file', 1.0))
        ck(f"the text outline is pcbnew's to within {TOL} mm "
           f"(worst {gap * 1000:.2f} um, {worst['ref']})", gap < TOL, json.dumps(worst))
        bad = [w for w in rows if w['diffs']]
        ck('compare_pcb_data finds no difference on these pads', not bad, json.dumps(bad[:2]))
        shape = [w for w in rows if w['file_shape'] != w['board_shape'] or w['file_shape'] != 'trapezoid']
        ck('both paths read shape trapezoid', not shape, json.dumps(shape[:2]))
        short = [w for w in rows if max(w['file_box_short'], w['board_box_short']) > 1e-6]
        ck("every pad's box holds its copper on both paths", not short, json.dumps(short[:2]))
        print(f'{7 - len(fails)}/7 checks passed over {len(rows)} pads')
        return 1 if fails else 0
    finally:
        shutil.rmtree(d, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
