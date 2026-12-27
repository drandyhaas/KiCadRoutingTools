#!/usr/bin/env python3
"""A micro, blind or buried via stays one where pcbnew does not name its types.

KiCad 10.0.0's bindings give and take the numbers of the via types but have no
VIATYPE_* names (10.0.5's have the same numbers with their names). The plugin
then read a micro via as blind, and laid every micro, blind and buried via as
a THROUGH via: of a micro via's size, on every layer of the board.

  1. (no KiCad) kicad_parser's two via type functions against bindings with
     KiCad 10's names, KiCad 9's, and none;
  2. (KiCad's python) with the names taken away from the real bindings: vias
     of each type laid as the plugin lays them, saved, and read back from the
     file and from the live board.
     Skips (77) without KiCad's bundled python.

    python3 tests/test_via_types_without_names.py
"""
import json
import os
import subprocess
import sys
import tempfile
import types

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in (TESTS_DIR, os.path.join(ROOT, 'py_router'), ROOT):
    sys.path.insert(0, _p)

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77
FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


K10 = {'VIATYPE_THROUGH': 4, 'VIATYPE_MICROVIA': 1, 'VIATYPE_BLIND': 2, 'VIATYPE_BURIED': 3}
K9 = {'VIATYPE_THROUGH': 3, 'VIATYPE_MICROVIA': 1, 'VIATYPE_BLIND_BURIED': 2}


def unit():
    print('1. the two functions, no KiCad')
    import kicad_parser
    was = sys.modules.get('pcbnew')
    try:
        for label, names, numbers, back in (
                ("KiCad 10's names", K10, {'micro': 1, 'blind': 2, 'buried': 3}, {4: 'through', 1: 'micro', 2: 'blind', 3: 'buried'}),
                ('no names (10.0.0)', {}, {'micro': 1, 'blind': 2, 'buried': 3}, {4: 'through', 1: 'micro', 2: 'blind', 3: 'buried'}),
                ("KiCad 9's names", K9, {'micro': 1, 'blind': 2, 'buried': 2}, {3: 'through', 1: 'micro', 2: 'blind'})):
            sys.modules['pcbnew'] = types.SimpleNamespace(F_Cu=0, B_Cu=2, **names)
            got = {t: kicad_parser.pcbnew_viatype_value(t) for t in ('micro', 'blind', 'buried')}
            check(f'{label}: the value a via is given', got == numbers, str(got))
            check(f'{label}: a through via is given none', kicad_parser.pcbnew_viatype_value('through') is None
                  and kicad_parser.pcbnew_viatype_value(None) is None)
            # the layer pair says nothing here, so the type must come from the number
            read = {n: kicad_parser.pcbnew_via_type(types.SimpleNamespace(
                GetViaType=lambda n=n: n, TopLayer=lambda: 0, BottomLayer=lambda: 4)) for n in back}
            check(f'{label}: the type a via is read as', read == back, str(read))
    finally:
        if was is None:
            sys.modules.pop('pcbnew', None)
        else:
            sys.modules['pcbnew'] = was


PROBE = r'''
import json, os, sys
root, out = sys.argv[1:3]
for p in (os.path.join(root, 'py_router'), root):
    sys.path.insert(0, p)
import pcbnew
from kicad_parser import parse_kicad_pcb, pcbnew_via_type
from kicad_routing_plugin.gui_utils import set_via_layers
b = pcbnew.BOARD()
b.SetCopperLayerCount(6)
nine = pcbnew.PCB_VIA(b).GetViaType() != 4      # KiCad 9 numbers them otherwise, and names them
for n in [n for n in vars(pcbnew) if n.startswith('VIATYPE_') and not nine]:
    delattr(pcbnew, n)
want = [('through', pcbnew.F_Cu, pcbnew.B_Cu, ['F.Cu', 'B.Cu']), ('micro', pcbnew.F_Cu, pcbnew.In1_Cu, ['F.Cu', 'In1.Cu']),
        ('blind', pcbnew.F_Cu, pcbnew.In2_Cu, ['F.Cu', 'In2.Cu']), ('buried', pcbnew.In1_Cu, pcbnew.In3_Cu, ['In1.Cu', 'In3.Cu'])]
for i, (kind, top, bottom, _names) in enumerate(want):
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(2 + 2 * i), pcbnew.FromMM(5)))
    v.SetWidth(pcbnew.FromMM(0.3))
    v.SetDrill(pcbnew.FromMM(0.1))
    set_via_layers(v, top, bottom, kind)
    b.Add(v)
pcbnew.SaveBoard(out, b)
said = lambda vias: [[t, ls] for _x, t, ls in sorted(vias)]
print('RESULT ' + json.dumps({
    'version': pcbnew.GetBuildVersion(), 'nine': nine,
    'want': [['blind' if nine and k == 'buried' else k, ls] for k, _t, _b, ls in want],
    'file': said((round(v.x), v.via_type, list(v.layers)) for v in parse_kicad_pcb(out).vias),
    'live': said((round(pcbnew.ToMM(v.GetPosition().x)), pcbnew_via_type(v), [b.GetLayerName(v.TopLayer()), b.GetLayerName(v.BottomLayer())])
                 for v in pcbnew.LoadBoard(out).GetTracks())}))
'''


def live():
    print('2. the real bindings with the names taken away')
    from kicad_exact_fill import find_kicad_python
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return False
    out = os.path.join(tempfile.mkdtemp(prefix='t_viatypes_'), 'b.kicad_pcb')
    r = subprocess.run([kpy, '-X', 'utf8', '-c', PROBE, ROOT, out], capture_output=True, text=True, timeout=240)
    rows = [json.loads(ln[len('RESULT '):]) for ln in r.stdout.splitlines() if ln.startswith('RESULT ')]
    if r.returncode != 0 or len(rows) != 1:
        print(f'BROKEN TEST: the pcbnew probe exited {r.returncode}:\n{r.stdout[-2000:]}\n{r.stderr[-3000:]}')
        FAILS.append('probe')
        return True
    row = rows[0]
    print(f"  KiCad {row['version']}{' (names kept: its numbers are not 10s)' if row['nine'] else ''}")
    check('the saved file has each via of its type, on its layers', row['file'] == row['want'], str(row['file']))
    check('the live board reads each as its type', row['live'] == row['want'], str(row['live']))
    return True


def main():
    unit()
    ran = live()
    print('\nFAILED: ' + ', '.join(FAILS) if FAILS else '\nALL PASS')
    if FAILS:
        return 1
    return 0 if ran else SKIP_EXIT


if __name__ == '__main__':
    sys.exit(main())
