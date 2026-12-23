#!/usr/bin/env python3
"""route_planes.py --skip-existing-zones on a layer that has pours: a new net's patch on the ground there, never on
another kept pour, and above the ground still where the same call lays a pour beneath those of another layer.

  python3 tests/test_patch_on_kept_ground.py

A board can come with its outer layers poured: a sheet of ground, one supply's pour on it. autoroute pours the other
rails' patches there too (other_layer_pours), the pours on the layer named with them so that the split knows them. A
patch lies above every pour of the layer; laid over the supply's, it cut that supply's pads off their pour -- five of
thirty-seven on the board it was seen on. And --beneath, for another layer of the same call, raises every pour the board
has: a patch had to be raised with them, or the ground sheet stood level with it or above.

The board: 40 x 30 mm, four copper layers. Kept: GND, the whole front; V, a patch of it round its pads; X, the whole of
the second inner layer. Poured: R on the front, two of its pads far from V and two among V's; GND beneath X.

1. every pour the board had is there still, outline for outline, and V's lies above GND's as it did;
2. R has a patch round its two far pads, the corridor to its other two cut at V's ground, and none on that ground;
3. R's patch lies above the ground sheet, GND's new pour beneath X's.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def writer():
    """test_plan_taps_cut's board writer (its own checks run only when it is started)"""
    path = os.path.join(ROOT, 'tests', 'test_plan_taps_cut.py')
    src = open(path, encoding='utf-8').read()
    out = {'__name__': 'lib', '__file__': path}
    exec(compile(src[:src.index('\ndef plan(path')], path, 'exec'), out)
    return out['write_board']


def pours(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return [(z.net_name, z.layer, tuple(sorted((round(x, 3), round(y, 3)) for x, y in z.polygon)), z.priority or 0, z.polygon)
            for z in pcb.zones]


def main():
    from shapely.geometry import Point, Polygon
    box = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]                    # noqa: E731
    smd = lambda ref, net, x, y: (ref, x, y, net, 'F.Cu', 0.6, 0.6)                          # noqa: E731
    pads = [smd('V1', 'V', 30, 8), smd('V2', 'V', 34, 8), smd('V3', 'V', 30, 14), smd('V4', 'V', 34, 14),
            smd('R1', 'R', 6, 6), smd('R2', 'R', 9, 6), smd('R3', 'R', 32, 10), smd('R4', 'R', 32, 12),
            smd('G1', 'GND', 6, 24), smd('G2', 'GND', 20, 24), smd('G3', 'GND', 34, 24), smd('G4', 'GND', 20, 6),
            smd('X1', 'X', 14, 14), smd('X2', 'X', 18, 18)]
    whole, patch = box(0.5, 0.5, 39.5, 29.5), box(28, 6, 36, 16)
    with tempfile.TemporaryDirectory(prefix='kept_ground_') as td:
        b, out = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'out.kicad_pcb')
        writer()(b, pads, [('GND', 'F.Cu', whole), ('V', 'F.Cu', patch), ('X', 'In2.Cu', whole)], w=40, h=30)
        # (V's above the ground's, as a designer's: the writer sets no priority)
        t = open(b, encoding='utf-8').read()
        k = t.index('(connect_pads', t.index('(net_name "V")'))
        open(b, 'w', encoding='utf-8').write(t[:k] + '(priority 1)\n\t\t' + t[k:])
        r = subprocess.run([sys.executable, tool('route_planes.py'), b, out, '--nets', 'GND', 'V', 'R', 'GND', '--plane-layers',
                            'F.Cu', 'F.Cu', 'F.Cu', 'In2.Cu', '--clearance', '0.15', '--skip-existing-zones', '--beneath', 'In2.Cu',
                            '--keep-copper'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('the pour step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
        old, new = pours(b), pours(evidence(out, 'the poured board'))
    level = {(n, l): p for n, l, _o, p, _q in new if n != 'R'}
    check('1. the pours the board had are there, outline for outline, V\'s above the ground\'s',
          {q[:3] for q in old} <= {q[:3] for q in new} and level['V', 'F.Cu'] > level['GND', 'F.Cu'],
          f'{[(n, l, p) for n, l, _o, p, _q in new]}')
    mine = [(p, Polygon(q)) for n, l, _o, p, q in new if (n, l) == ('R', 'F.Cu')]
    check('2. R has a patch round its two far pads, and none on V\'s ground',
          any(g.contains(Point(6, 6)) and g.contains(Point(9, 6)) for _p, g in mine)
          and not any(g.intersects(Polygon(patch)) for _p, g in mine), f'{[(p, [round(c, 1) for c in g.bounds]) for p, g in mine]}')
    check('3. R\'s patch above the ground sheet, the new ground beneath X\'s pour',
          bool(mine) and min(p for p, _g in mine) > level['GND', 'F.Cu'] and level['GND', 'In2.Cu'] < level['X', 'In2.Cu'],
          f'R at {[p for p, _g in mine]}, {level}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
