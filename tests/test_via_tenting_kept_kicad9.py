#!/usr/bin/env python3
"""A via the plugin lays again keeps its own tenting, in KiCad 9 too.

A board file says which sides of a via are tented where the via does not follow
the board: KiCad 10 writes `(tenting (front yes) (back no))`, KiCad 9 names the
tented sides alone, `(tenting front)`, `(tenting front back)`, `(tenting none)`.
gui_utils.apply_via_protection, which gives a re-laid via its spec back, read
KiCad 10's way only. In KiCad 9 every such via -- moved, ripped and routed
again, brought by Apply -- came back with the board's setting.

  1. KiCad 9's words, given to a via of the installed KiCad;
  2. one via of every kind saved by the installed KiCad, read off the saved
     board as the plugin reads it, and laid again: the same on both sides.
Skips (77) without KiCad's bundled python, and in KiCad 10.0.0, whose bindings
do not name the values.

    python3 tests/test_via_tenting_kept_kicad9.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
RUN_ALL_TIMEOUT = 300

PROBE = r'''
import json, os, sys
root, path = sys.argv[1:3]
for p in (os.path.join(root, 'py_router'), root):
    sys.path.insert(0, p)
import pcbnew
from kicad_parser import build_pcb_data_from_board
from kicad_routing_plugin.gui_utils import apply_via_protection
T, N = getattr(pcbnew, 'TENTING_MODE_TENTED', None), getattr(pcbnew, 'TENTING_MODE_NOT_TENTED', None)
if T is None:
    print('RESULT ' + json.dumps([pcbnew.GetBuildVersion(), None, None]))
    sys.exit()
said = lambda v: [{T: 'yes', N: 'no'}.get(m, 'board') for m in (v.GetFrontTentingMode(), v.GetBackTentingMode())]
board = pcbnew.BOARD()

def laid(spec):
    v = pcbnew.PCB_VIA(board)
    apply_via_protection(v, spec)
    return said(v)
words = {w: laid({'tenting': w}) for w in ('front', 'back', 'front back', 'none')}
kinds = [(f, k) for f in (T, N, None) for k in (T, N, None)]
for i, (f, k) in enumerate(kinds):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(1 + i), pcbnew.FromMM(1)))
    v.SetWidth(pcbnew.FromMM(0.6)); v.SetDrill(pcbnew.FromMM(0.3))
    if f is not None: v.SetFrontTentingMode(f)
    if k is not None: v.SetBackTentingMode(k)
    board.Add(v)
pcbnew.SaveBoard(path, board)
saved = pcbnew.LoadBoard(path)
was = {round(pcbnew.ToMM(v.GetPosition().x)): said(v) for v in saved.GetTracks()}
now = {round(v.x): laid(v.tenting_attrs) for v in build_pcb_data_from_board(saved).vias}
print('RESULT ' + json.dumps([pcbnew.GetBuildVersion(), words, [[was[x], now[x]] for x in sorted(was)]]))
'''


def main():
    from kicad_exact_fill import find_kicad_python
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return 77
    with tempfile.TemporaryDirectory(prefix='t_tenting9_') as d:
        r = subprocess.run([kpy, '-X', 'utf8', '-c', PROBE, ROOT, os.path.join(d, 'b.kicad_pcb')],
                           capture_output=True, text=True, timeout=240)
    rows = [json.loads(ln[len('RESULT '):]) for ln in r.stdout.splitlines() if ln.startswith('RESULT ')]
    if len(rows) != 1:
        print(f'BROKEN TEST: the pcbnew probe exited {r.returncode}:\n{r.stdout[-2000:]}\n{r.stderr[-3000:]}')
        return 1
    version, words, vias = rows[0]
    if words is None:
        print(f"SKIP: the bindings of KiCad {version} do not name the values")
        return 77
    fails = 0
    want = {'front': ['yes', 'no'], 'back': ['no', 'yes'], 'front back': ['yes', 'yes'], 'none': ['no', 'no']}
    for what, ok, detail in ((f"KiCad 9's words, given to a via of {version}", words == want, words),
                             (f'nine vias saved by {version}, laid again', len(vias) == 9 and all(a == b for a, b in vias),
                              [v for v in vias if v[0] != v[1]] or f'{len(vias)} the same')):
        fails += not ok
        print(f"  {'PASS' if ok else 'FAIL'} {what}: {detail}")
    print('FAILED' if fails else 'ALL PASS')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
