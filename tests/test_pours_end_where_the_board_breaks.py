#!/usr/bin/env python3
"""A pour ends at the row of holes that a board is to be broken along (py_router/break_lines.py).

  python3 tests/test_pours_end_where_the_board_breaks.py

Tabs hold a board in its panel or two parts of it together, each with a row of small holes across it. A pour laid over the whole
board ran through them, a supply on one layer and the ground on the others, and the edge that comes of the breaking shows both.

The board: 30 x 20 mm on the left, a part of 10 x 20 on the right, two tabs 4 mm wide between them, five holes of 0.5 mm across each.
Ground has pads on the left alone, the supply on both sides.

1. the rows: one a tab, from edge to edge, as holes of a part and as circles cut out of the board; none in a row of pegs that ends
   in the board, in three screw holes across it, in pins without a net, nor where a bridge is wider than two holes;
2. whose pour ends there: the ground's, not the supply's, which has something beyond; not the supply's either where its way leads
   over a rail that has no pad; the rail alone is no reason;
3. the pour step: the ground stops the board-edge clearance before the holes and stands on the left alone, the supply goes across;
   the results a dialog draws from say the same;
4. the pour laid last likewise, on both layers;
5. on an inner layer, where a net of flat pads has nothing yet, of two halves the one with its pads is poured;
6. the area of an inner layer that a supply gets on the finished board, for pads beside the tab, ends there too;
7. a board without such a row is poured as before.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _p))

from break_lines import break_lines, shut                        # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402
from run_utils import evidence, tool                             # noqa: E402

RUN_ALL_TIMEOUT = 300
FAILS = []
NETS = ('GND', 'VCC', 'A')
#: left part, two tabs, right part
OUTLINE = [(0, 0), (30, 0), (30, 4), (34, 4), (34, 0), (44, 0), (44, 20), (34, 20), (34, 16), (30, 16), (30, 20), (0, 20)]
GAP = [(30, 8), (34, 8), (34, 12), (30, 12)]
ROW = [4.2, 5.1, 6.0, 6.9, 7.8]


def check(what, ok, detail=''):
    print(('ok   ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail != '' and not ok else ''))
    if not ok:
        FAILS.append(what)


def ring(pts):
    return ('  (gr_poly (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pts)
            + ') (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n')


def row(x=30.6, ys=ROW, d=0.5, kind='np_thru_hole', size=None):
    return ''.join(f'  (footprint "bite" (layer "F.Cu") (at {x} {y}) (property "Reference" "B{x}{y}" (at 0 0) (layer "F.SilkS"))\n'
                   f'    (pad "" {kind} circle (at 0 0) (size {size or d} {size or d}) (drill {d}) (layers "*.Cu" "*.Mask")))\n' for y in ys)


def pad(ref, x, y, net, layers='"F.Cu" "F.Mask"', kind='smd'):
    drill = '(drill 0.6) ' if kind != 'smd' else ''
    return (f'  (footprint "pad" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
            f'    (pad "1" {kind} rect (at 0 0) (size 1.2 1.2) {drill}(layers {layers}) (net {NETS.index(net) + 1} "{net}")))\n')


THROUGH = dict(layers='"*.Cu" "*.Mask"', kind='thru_hole')
PADS = (pad('G1', 5, 5, 'GND', **THROUGH) + pad('G2', 25, 15, 'GND', **THROUGH) + pad('V1', 5, 15, 'VCC', **THROUGH)
        + pad('V2', 40, 5, 'VCC', **THROUGH) + pad('A1', 15, 5, 'A') + pad('A2', 15, 15, 'A'))
BOTH = row() + row(ys=[y + 8 for y in ROW])


def main():
    from shapely import union_all
    from shapely.geometry import Polygon, box
    from pour_last import clear_of_openings
    left, right, tabs = box(1, 1, 29, 19), box(35, 1, 43, 19), box(30.4, 4.1, 33.9, 7.9).union(box(30.4, 12.1, 33.9, 15.9))
    on_board = Polygon(OUTLINE, [GAP]).buffer(-0.01)

    with tempfile.TemporaryDirectory(prefix='break_') as td:
        def board(name, body, outline=OUTLINE, cut=(GAP,), inner=False):
            layers = '(0 "F.Cu" signal) ' + ('(4 "In1.Cu" signal) (6 "In2.Cu" signal) ' if inner else '') + '(2 "B.Cu" signal)'
            path = os.path.join(td, name + '.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
                        f'  (layers {layers} (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n'
                        '  (setup (pad_to_mask_clearance 0)) (net 0 "")\n' + ''.join(f'  (net {i} "{n}")\n' for i, n in enumerate(NETS, 1))
                        + ring(outline) + ''.join(ring(c) for c in cut) + body + ')\n')
            return path

        def read(path):
            with contextlib.redirect_stdout(io.StringIO()):
                return parse_kicad_pcb(evidence(path))

        def poured(pcb, net, layer):
            return union_all([Polygon(z.polygon, z.holes).buffer(0) for z in pcb.zones if z.net_name == net and z.layer == layer])

        # 1
        lines = lambda body, **kw: break_lines(read(board('rows', body, **kw)))                                 # noqa: E731
        got = lines(BOTH)
        ends = sorted([round(v, 2) for c in (line.coords[0], line.coords[-1]) for v in c] for line, _d in got)
        check('1. a row a tab, from edge to edge', [sorted((e[1], e[3])) for e in ends] == [[4, 8], [12, 16]], ends)
        circles = ''.join(f'  (gr_circle (center 30.6 {y}) (end 30.85 {y}) (stroke (width 0.05) (type solid)) (fill none) (layer "Edge.Cuts"))\n'
                          for y in [4.4, 5.2, 6.0, 6.8, 7.6])
        check('1. ...cut out of the board as circles too', len(lines(circles)) == 1, len(lines(circles)))
        whole = dict(outline=[(0, 0), (44, 0), (44, 20), (0, 20)], cut=())
        check('1. ...none in pegs that end in the board', lines(row(ys=[8, 9, 10, 11]), **whole) == [])
        check('1. ...nor in three screw holes across it', lines(row(ys=[4, 10, 16], d=3.2), **whole) == [])
        check('1. ...nor in pins without a net', (len(lines(row(kind='thru_hole', size=0.8))), len(lines(row(kind='thru_hole')))) == (0, 1))
        check('1. ...nor where a bridge is wider than two holes', lines(row(ys=[4.2, 5.8, 7.8])) == [])

        # 2
        pcb = read(board('panel', PADS + BOTH))
        ids = {n.name: i for i, n in pcb.nets.items()}
        rows = [box(30.5, 4, 30.7, 8), box(30.5, 12, 30.7, 16)]
        ends_at = lambda b, net, at: [any(g.covers(r) for g in shut(b, net, 0.3)) for r in at]                    # noqa: E731
        check("2. the ground's pour ends at both, the supply's at none",
              (ends_at(pcb, ids['GND'], rows), shut(pcb, ids['VCC'], 0.3)) == ([True, True], []))
        # two parts, each on a tab of its own (10 to 14 and 30 to 34) that hangs on a rail above
        rail = [(0, 0), (10, 0), (10, -4), (0, -4), (0, -10), (44, -10), (44, -4), (34, -4), (34, 0), (44, 0), (44, 20), (30, 20),
                (30, 0), (30, -4), (14, -4), (14, 0), (28, 0), (28, 20), (0, 20)]
        across = ''.join(row(x, [-1]) for x0 in (10, 30) for x in (x0 + 0.2, x0 + 1.1, x0 + 2, x0 + 2.9, x0 + 3.8))
        over = read(board('rail', PADS + across, outline=rail, cut=()))
        ids2 = {n.name: i for i, n in over.nets.items()}
        rows = [box(10, -1.1, 14, -0.9), box(30, -1.1, 34, -0.9)]
        check('2. ...over a rail without a pad the supply keeps its way, the ground does not', len(break_lines(over)) == 2 and (
            ends_at(over, ids2['GND'], rows), shut(over, ids2['VCC'], 0.3)) == ([True, True], []))

        # 3
        out = os.path.join(td, 'planes.kicad_pcb')
        subprocess.run([sys.executable, tool('route_planes.py'), os.path.join(td, 'panel.kicad_pcb'), out, '--nets', 'GND', 'VCC',
                        '--plane-layers', 'B.Cu', 'F.Cu', '--board-edge-clearance', '0.3'], capture_output=True)
        planes = read(out)
        ground, supply = poured(planes, 'GND', 'B.Cu'), poured(planes, 'VCC', 'F.Cu')
        check('3. the ground ends before the holes', ground.covers(left) and not ground.intersects(tabs.union(right))
              and ground.intersection(on_board).bounds[2] <= 30.6 - 0.25 - 0.3 + 1e-6, ground.intersection(on_board).bounds)
        check('3. ...the supply goes across to its pad', supply.covers(box(30, 5, 34, 7)) and supply.covers(right), [round(v, 2) for v in supply.bounds])
        from route_planes import create_plane
        with contextlib.redirect_stdout(io.StringIO()):
            res = create_plane(os.path.join(td, 'panel.kicad_pcb'), '', ['GND'], ['B.Cu'], return_results=True, dry_run=True)
        data = next(r for r in res if isinstance(r, list) and r and isinstance(r[0], dict) and 'polygon_points' in r[0])
        check('3. ...for a dialog too', not union_all([Polygon(z['polygon_points'], z.get('holes') or ()) for z in data]).intersects(tabs))

        # 4
        last = os.path.join(td, 'last.kicad_pcb')
        subprocess.run([sys.executable, tool('pour_last.py'), os.path.join(td, 'panel.kicad_pcb'), last, '--net', 'GND'],
                       capture_output=True)
        got = [poured(read(last), 'GND', layer) for layer in ('F.Cu', 'B.Cu')]
        check('4. the pour laid last ends there on both layers', all(g.area > 400 and not g.intersects(tabs) and not g.intersects(right) for g in got),
              [[round(v, 2) for v in g.bounds] if not g.is_empty else None for g in got])

        # 5
        flat_ = pad('G1', 36, 5, 'GND') + pad('G2', 42, 15, 'GND') + pad('A1', 5, 5, 'A') + pad('A2', 15, 15, 'A')
        pcb = read(board('inner', flat_ + BOTH, inner=True))
        gid = next(i for i, n in pcb.nets.items() if n.name == 'GND')
        parts, _keep = clear_of_openings(pcb, 'In1.Cu', gid, [(0.3, 0.3), (43.7, 0.3), (43.7, 19.7), (0.3, 19.7)], 0.2, edge=0.3)
        shape = union_all([Polygon(o, h) for o, h in parts])
        check('5. of two halves the one with its pads', shape.covers(right) and not shape.intersects(left), [round(v, 2) for v in shape.bounds])

        # 6
        near = ''.join(pad(f'V{i}', 29, y, 'VCC', **THROUGH) for i, y in enumerate((5, 7, 13, 15)))
        way = [(29, 5), (2, 5), (2, 15), (29, 15)]
        near += ''.join(f'  (segment (start {a} {b}) (end {c} {d}) (width 0.3) (layer "B.Cu") (net 2))\n' for (a, b), (c, d) in zip(way, way[1:]))
        pcb = read(board('areas', near + pad('G1', 5, 8, 'GND', **THROUGH) + pad('G2', 5, 12, 'GND', **THROUGH) + BOTH, inner=True))
        from supply_blocks import plan
        with contextlib.redirect_stdout(io.StringIO()):
            blocks, _said = plan(pcb, [next(i for i, n in pcb.nets.items() if n.name == 'VCC')], 0.2, 0.2, 0.3)
        area = union_all([Polygon(rings[0], rings[1:]).buffer(0) for _n, _l, rings, _stay in blocks]) if blocks else Polygon()
        check('6. the area for a supply ends there too', area.covers(box(28, 6, 29, 7)) and not area.intersects(tabs),
              [round(v, 2) for v in area.bounds] if blocks else 'no area')

        # 7
        pcb = read(board('plain', PADS, **whole))
        sheet = [(0.3, 0.3), (43.7, 0.3), (43.7, 19.7), (0.3, 19.7)]
        parts, keep = clear_of_openings(pcb, 'B.Cu', 1, sheet, 0.2, edge=0.3)
        check('7. nothing changes where there is no such row', parts == [(sheet, [])] and parts[0][0] is sheet and keep == 0.2)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
