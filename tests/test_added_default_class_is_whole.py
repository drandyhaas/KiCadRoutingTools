#!/usr/bin/env python3
"""The Default net class a step adds to a project without one is whole.

A routing step writes the clearance it routed at into the project's Default
class, and adds the class where the project has none. KiCad drops a class that
lacks a key it wants, without a word, and then checks the board at its stock
0.2 mm: 10.0.0 wants `tuning_profile`, which the added class did not have
(9.0.x and 10.0.0 want `priority` as well; 10.0.1 on takes what is there).

  1. the added class has every key that the installed KiCad writes for the
     Default class of a project of its own;
  2. a board whose project (as KiCad 10 marks it, without a class) has been
     through apply_routed_floors is read by KiCad at the routed clearance.
Skips (77) without KiCad's bundled python.

    python3 tests/test_added_default_class_is_whole.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
RUN_ALL_TIMEOUT = 300

BOARD = '''(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6)) (paper "A4")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A"))
'''
OWN = '''
import json, os, sys, pcbnew
p = os.path.join(sys.argv[1], 'own.kicad_pcb')
pcbnew.SaveBoard(p, pcbnew.NewBoard(p))
with open(p[:-3] + 'pro') as f:
    print('RESULT ' + json.dumps([pcbnew.GetBuildVersion(), json.load(f)['net_settings']]))
'''
READ = '''
import json, sys, pcbnew
print('RESULT ' + json.dumps(pcbnew.LoadBoard(sys.argv[1]).GetDesignSettings().m_NetSettings.GetDefaultNetclass().GetClearance() / 1e6))
'''


def ask(kpy, script, arg):
    r = subprocess.run([kpy, '-c', script, arg], capture_output=True, text=True, timeout=120)
    rows = [json.loads(ln[len('RESULT '):]) for ln in r.stdout.splitlines() if ln.startswith('RESULT ')]
    if len(rows) != 1:
        raise SystemExit(f'BROKEN TEST: pcbnew exited {r.returncode}:\n{r.stdout[-1500:]}\n{r.stderr[-1500:]}')
    return rows[0]


def main():
    from fix_kicad_drc_settings import _DEFAULT_NETCLASS, apply_routed_floors
    from kicad_exact_fill import find_kicad_python
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return 77
    fails = 0
    with tempfile.TemporaryDirectory(prefix='t_defclass_') as d:
        version, own = ask(kpy, OWN, d)
        lacks = sorted(set(own['classes'][0]) - set(_DEFAULT_NETCLASS))
        fails += bool(lacks)
        print(f"  {'FAIL' if lacks else 'PASS'} it has every key KiCad {version} writes" + (f': not {lacks}' if lacks else ''))
        board = os.path.join(d, 'b.kicad_pcb')
        with open(board, 'w', encoding='utf-8') as f:
            f.write(BOARD)
        with open(board[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': {}}}, 'meta': {'filename': 'b.kicad_pro', 'version': 3},
                       'net_settings': {'classes': [], 'meta': own['meta']}}, f)
        with contextlib.redirect_stdout(io.StringIO()):
            apply_routed_floors(board, clearance=0.11)
        got = ask(kpy, READ, board)
        fails += got != 0.11
        print(f"  {'PASS' if got == 0.11 else 'FAIL'} KiCad reads the clearance the step wrote: {got} of 0.11 mm")
    print('FAILED' if fails else 'ALL PASS')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
