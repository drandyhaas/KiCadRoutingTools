#!/usr/bin/env python3
"""route_planes.py: a plane on an outer layer keeps out of the openings of other nets' pads in the solder mask.

  python3 tests/test_planes_out_of_the_mask.py

A pour keeps its clearance from a pad, and a library that opens the mask farther than that around it leaves the pour bare in
the opening, a solder bridge away from the pad (KiCad's solder_mask_bridge). The pour laid last asks how far each pad is open
(pour_last.mask_needs); the pour step, whose plane stands while the board is routed, asks the same.

The board: 40 x 30 mm, GND poured on the back and on an inner layer at 0.127 mm. Plated pads: P1 and P2, 2 mm apart, open
0.2 mm past their copper; A 0.135; G1 and G2 are GND's own, G2 open 0.5. Two rings of pads whose openings run together, one
round a pad of GND, G3, one round nothing.

1. the back: cut out round P1's and P2's openings, not round A's, for whose sake the clearance is 0.135, nor round G2;
2. what lies between P1's cut-out and P2's stays pour: it is a way of the ground;
3. the piece inside the ring round G3 is a pour of its own, the one inside the empty ring is none;
4. the inner layer is poured as it was: whole, at 0.127;
5. a board whose pads open no farther than the clearance: poured as it was, to the byte but for the ids;
6. the results a dialog draws the pours from hold the same outlines and cut-outs as the file.
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read, writer                   # noqa: E402

RING = [(-1, -1), (0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0)]


def main():
    from shapely.geometry import LineString, Point, Polygon
    th = lambda ref, net, x, y, s=0.6: (ref, x, y, net, 'th', s, s)                          # noqa: E731
    pads = [th('G1', 'GND', 5, 25), th('G2', 'GND', 35, 5), th('P1', 'P', 10, 10), th('P2', 'P', 12, 10), th('A', 'A', 20, 5), th('G3', 'GND', 15, 20, 0.4)]
    rings = [(f'{r}{k}', x + dx, y + dy) for r, x, y in (('R', 15, 20), ('Q', 28, 20)) for k, (dx, dy) in enumerate(RING)]
    pads += [th(ref, 'R', x, y, 0.8) for ref, x, y in rings]

    def board(path, margins):
        writer()(path, pads, [], w=40, h=30)
        t = open(path, encoding='utf-8').read()
        for ref, m in margins.items():
            k = t.index('(layers "*.Cu" "*.Mask")', t.index(f'"Reference" "{ref}"'))
            t = t[:k] + f'(solder_mask_margin {m}) ' + t[k:]
        open(path, 'w', encoding='utf-8').write(t)

    def poured(src, dst):
        r = subprocess.run([sys.executable, tool('route_planes.py'), src, dst, '--nets', 'GND', 'GND', '--plane-layers', 'B.Cu', 'In1.Cu', '--clearance', '0.127'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('the pour step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
        return read(evidence(dst, 'the poured board')), r.stdout

    with tempfile.TemporaryDirectory(prefix='planes_mask_') as td:
        at = lambda n: os.path.join(td, n + '.kicad_pcb')                                   # noqa: E731
        margins = {'P1': 0.2, 'P2': 0.2, 'A': 0.135, 'G2': 0.5, **{ref: 0.2 for ref, _x, _y in rings}}
        board(at('open'), margins)
        pcb, said = poured(at('open'), at('open_out'))
        back = sorted((z for z in pcb.zones if z.layer == 'B.Cu'), key=lambda z: -Polygon(z.polygon).area)
        main_, more = back[0], back[1:]
        shape = Polygon(main_.polygon, main_.holes)
        cut = [Polygon(h) for h in main_.holes]
        round_ = lambda x, y, r: any(h.covers(Point(x, y).buffer(r, 64)) for h in cut)       # noqa: E731
        check('1. out of the openings, by the clearance where that is enough', round_(10, 10, 0.5) and round_(12, 10, 0.5) and shape.covers(Point(20, 5))
              and shape.covers(Point(35, 5)) and all(z.clearance == 0.135 for z in back) and 'kept out of other nets' in said,
              f'{len(cut)} cut-outs, clearance {[z.clearance for z in back]}')
        check('2. the way between two cut-outs', shape.covers(LineString([(11, 5), (11, 15)]).buffer(0.4)))
        check('3. the pieces', len(more) == 1 and Polygon(more[0].polygon).covers(Point(15, 20).buffer(0.2)) and not shape.covers(Point(15, 20)) and not shape.intersects(Point(28, 20).buffer(0.2)),
              f'{len(back)} pours on the back')
        inner = [z for z in pcb.zones if z.layer == 'In1.Cu']
        check('4. the inner layer', len(inner) == 1 and inner[0].clearance == 0.127 and not inner[0].holes)

        board(at('shut'), {ref: 0.1 for ref in margins})
        pcb2, said = poured(at('shut'), at('shut_out'))
        got = [(z.layer, z.clearance, len(z.holes), len(z.polygon)) for z in pcb2.zones]
        added = lambda n: len(re.findall(r'\(zone', open(at(n + '_out'), encoding='utf-8').read()))   # noqa: E731
        check('5. nothing where none opens past it', sorted(got) == [('B.Cu', 0.127, 0, 4), ('In1.Cu', 0.127, 0, 4)] and added('shut') == 2 and 'kept out' not in said, f'{got}')

        from route_planes import create_plane
        with contextlib.redirect_stdout(io.StringIO()):
            res = create_plane(at('open'), '', ['GND', 'GND'], ['B.Cu', 'In1.Cu'], clearance=0.127, return_results=True, dry_run=True)
        data = next(x for x in res if isinstance(x, list) and x and isinstance(x[0], dict) and 'polygon_points' in x[0])
        key = lambda outline, holes: (round(Polygon(outline, holes).area, 2), len(holes))      # noqa: E731
        check('6. the same for a dialog', sorted(key(z['polygon_points'], z.get('holes') or ()) for z in data if z['layer'] == 'B.Cu')
              == sorted(key(z.polygon, z.holes) for z in back) and all(z['clearance'] == 0.135 for z in data if z['layer'] == 'B.Cu'))
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
