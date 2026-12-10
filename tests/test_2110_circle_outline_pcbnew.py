#!/usr/bin/env python3
"""Both parse paths give a copper fp_circle the same outline at any pose (#2110).

tests/test_2110_circle_outline_sagitta.py holds the text parser's circle
outline to its 5 um sagitta; this holds the text parser and the live pcbnew
path (build_pcb_data_from_board) to ONE outline. Both put the vertices in the
board frame (board angle 0, 360/n, ...) about the circle's centre, so a
footprint rotated off a 45-degree multiple -- where a vertex phase taken in
the footprint's own frame would differ -- still parses the same. In KiCad's
bundled python it poses copies of a footprint carrying a copper fp_circle at
0/37/90/-120 degrees, on the front and flipped, saves the board, and checks
for every copy:

  - both paths emit the same number of circle segments, at the same
    endpoints (to 1 um);
  - compare_pcb_data finds no difference on the board.

Exits 77 (SKIP) only when KiCad's bundled python cannot be found.

    python3 tests/test_2110_circle_outline_pcbnew.py
"""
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
import test_2110_circle_outline_sagitta as one  # noqa: E402

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77

#: Runs in KiCad's python: poses the footprint, then one RESULT line.
PROBE = r'''
import contextlib, io, itertools, json, sys
sys.path.insert(0, sys.argv[1])
import pcbnew
from kicad_parser import parse_kicad_pcb, build_pcb_data_from_board, compare_pcb_data

src, posed = sys.argv[2], sys.argv[3]
MM = pcbnew.FromMM
board = pcbnew.LoadBoard(src)
base = [f for f in board.GetFootprints() if f.GetReference() == 'RING1'][0]
refs = {}
for n, (rot, flip) in enumerate(itertools.product((0, 37, 90, -120), (False, True))):
    try:
        fp = base.Duplicate(False)
    except TypeError:
        fp = base.Duplicate()
    fp = pcbnew.Cast_to_FOOTPRINT(fp)
    ref = f'RV{n}'
    fp.SetReference(ref)
    board.Add(fp)
    fp.SetPosition(pcbnew.VECTOR2I(MM(60 + 10 * n), MM(30)))
    fp.SetOrientation(pcbnew.EDA_ANGLE(rot, pcbnew.DEGREES_T))
    if flip:
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
    refs[ref] = dict(rot=rot, flip=flip)
pcbnew.SaveBoard(posed, board)

with contextlib.redirect_stdout(io.StringIO()):
    pb = build_pcb_data_from_board(pcbnew.LoadBoard(posed))
    pf = parse_kicad_pcb(posed)

def ends(pcb, ref):
    return sorted(tuple(sorted(((round(s.start_x, 3), round(s.start_y, 3)),
                                (round(s.end_x, 3), round(s.end_y, 3)))))
                  for s in pcb.segments
                  if getattr(s, 'graphic_kind', '') == 'circle' and s.owner_ref == ref)

rows = []
for ref, v in refs.items():
    fe, be = ends(pf, ref), ends(pb, ref)
    rows.append(dict(ref=ref, variant=v, file_n=len(fe), board_n=len(be), same=(fe == be),
                     only_file=[e for e in fe if e not in be][:2],
                     only_board=[e for e in be if e not in fe][:2]))
diffs = compare_pcb_data(pb, pf)
print('RESULT ' + json.dumps(dict(rows=rows, diffs=diffs[:10], n_diffs=len(diffs))))
'''


def main():
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return SKIP_EXIT
    d = tempfile.mkdtemp(prefix='t2110gp_')
    try:
        src = one.write_board(d, 'fp_circle.kicad_pcb', one.FP)
        posed = os.path.join(d, 'posed.kicad_pcb')
        r = subprocess.run([kpy, '-c', PROBE, os.path.join(ROOT, 'py_router'), src, posed],
                           capture_output=True, text=True, timeout=240)
        res = None
        for line in r.stdout.splitlines():
            if line.startswith('RESULT '):
                res = json.loads(line[len('RESULT '):])
        if r.returncode != 0 or not res:
            print(f'BROKEN TEST: the pcbnew probe gave no result (exit {r.returncode}):\n'
                  f'{r.stdout[-2000:]}\n{r.stderr[-3000:]}')
            return 2
        evidence(posed, 'the posed board')
        fails = []

        def ck(name, cond, detail=''):
            print(f"  {'PASS' if cond else 'FAIL'}  {name}" + ('' if cond else f'  [{detail}]'))
            if not cond:
                fails.append(name)

        rows = res['rows']
        ck('the probe posed every variant', len(rows) == 8, str(len(rows)))
        for w in rows:
            v = w['variant']
            ck(f"{v['rot']} deg{' flipped' if v['flip'] else ''}: both paths emit the same "
               f"{w['file_n']}-segment outline",
               w['file_n'] > 0 and w['file_n'] == w['board_n'] and w['same'], json.dumps(w))
        ck('compare_pcb_data finds no difference', res['n_diffs'] == 0, json.dumps(res['diffs']))
        print(f'{len(rows) + 2 - len(fails)}/{len(rows) + 2} checks passed')
        return 1 if fails else 0
    finally:
        shutil.rmtree(d, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
