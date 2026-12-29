#!/usr/bin/env python3
"""route_planes.py: no plane beside or beneath a printed antenna.

  python3 tests/test_planes_off_antennas.py

A plane under a printed antenna detunes it and no check sees it. The antenna is told from the board alone
(pour_last.printed_antennas); the pour step draws a pour-only rule area over its ground on the layers it pours
(crystals_and_antennas.antenna_areas).

The board: 60 x 40 mm, four copper layers; a meander a part draws on the front, V's old pour on the second inner layer.

1. GND poured on the first inner layer and the back: one area on those two layers alone, 2 mm round the hull and half a
   millimetre before it on the board's side, tracks and vias free;
2. poured again on the front as well: the front gets its area, the others keep the one they have;
3. a rule area of the designer's over the antenna: none is added;
4. a tab as long as the antenna in its place: none.
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read, writer                   # noqa: E402


def main():
    import shapely
    from kicad_writer import generate_keepout_zone_sexpr
    from shapely.geometry import LineString, Polygon
    line = [q for k in range(6) for q in ((2 * k, 0 if k % 2 else 4), (2 * k, 4 if k % 2 else 0))]
    meander = LineString([(x + 10, y + 10) for x, y in line]).buffer(0.25, cap_style=3, join_style=2)
    smd = lambda ref, net, x, y: (ref, x, y, net, 'F.Cu', 0.6, 0.6)                          # noqa: E731

    def board(path, shape, area=''):
        writer()(path, [smd('G1', 'GND', 5, 35), ('G2', 50, 30, 'GND', 'th', 0.6, 0.6), ('G3', 50, 5, 'GND', 'th', 0.6, 0.6), smd('S1', 'S', 40, 35)],
                 [('V', 'In2.Cu', [(0.5, 0.5), (59.5, 0.5), (59.5, 39.5), (0.5, 39.5)])], w=60, h=40)
        t = open(path, encoding='utf-8').read()
        s = re.search(r'\(net (\d+) "S"\)', t)[1]
        pts = ' '.join(f'(xy {x - 10:.3f} {y - 10:.3f})' for x, y in list(shape.exterior.coords)[:-1])
        part = (f'\t(footprint "synth:A" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at 10 10)\n\t\t(property "Reference" "A1" (at 0 -1 0)'
                f' (layer "F.SilkS") (uuid "{uuid.uuid4()}") (effects (font (size 0.5 0.5) (thickness 0.08))))\n'
                f'\t\t(fp_poly (pts {pts}) (stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "{uuid.uuid4()}"))\n'
                f'\t\t(pad "1" smd rect (at 0 4) (size 0.5 0.5) (layers "F.Cu") (net {s} "S") (uuid "{uuid.uuid4()}"))\n\t)\n')
        end = t.rindex(')')
        open(path, 'w', encoding='utf-8').write(t[:end] + part + area + t[end:])

    def areas(src, dst, layers):
        r = subprocess.run([sys.executable, tool('route_planes.py'), src, dst, '--nets', *['GND'] * len(layers), '--plane-layers', *layers,
                            '--clearance', '0.15', '--skip-existing-zones'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('the pour step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = read(evidence(dst, 'the poured board'))
        return [(sorted(k['layers']), Polygon(k['polygon']), k['tracks_allowed'] and k['vias_allowed']) for k in pcb.board_info.keepouts if not k['copper_pour_allowed']]
    with tempfile.TemporaryDirectory(prefix='planes_antenna_') as td:
        f = lambda n: os.path.join(td, f'{n}.kicad_pcb')                                     # noqa: E731
        board(f('a'), meander)
        got = areas(f('a'), f('b'), ['In1.Cu', 'B.Cu'])
        hull = meander.convex_hull
        x0, y0, x1, y1 = hull.bounds
        check('1. one area on the two layers poured', len(got) == 1 and got[0][0] == ['B.Cu', 'In1.Cu'] and got[0][2] and all(
            abs(a - b) < 0.02 for a, b in zip(got[0][1].bounds, (x0 - 2, y0 - 2, x1 + 2, y1 + 0.5))), f'{[(l, [round(c, 2) for c in g.bounds]) for l, g, _t in got]}')
        got = areas(f('b'), f('c'), ['In1.Cu', 'B.Cu', 'F.Cu'])
        check('2. the front too, once each', sorted(l for ls, _g, _t in got for l in ls) == ['B.Cu', 'F.Cu', 'In1.Cu'], f'{[ls for ls, _g, _t in got]}')
        his = generate_keepout_zone_sexpr(['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], [(8, 8), (23, 8), (23, 16), (8, 16)], 'antenna') + '\n'
        board(f('d'), meander, his)
        check("3. the designer's is enough", len(areas(f('d'), f('e'), ['In1.Cu', 'B.Cu'])) == 1)
        board(f('g'), shapely.box(9.75, 9.75, 20.25, 14.25))
        check('4. no area for a tab', areas(f('g'), f('h'), ['In1.Cu', 'B.Cu']) == [])
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
