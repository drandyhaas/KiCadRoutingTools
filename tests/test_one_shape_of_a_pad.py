#!/usr/bin/env python3
"""A pad's copper has one shape for every step that asks where it is (geometry_utils.pad_copper), and it is the one check_drc grades.

The steps on the finished board took the box round a pad for its copper: the vias in hot pads, the patches at a converter and round a tab, the last ground's
cut-outs, the pours beside a supply. A transistor's drain pad that comes out on one side has four times the box its metal fills, and of six vias meant to
stand in one hot pad with round corners four did not lie wholly on it.

1. every kind of pad: the shape is where check_drc's own distance to the pad is 0, on 2,000 points round each, and GROW mm farther out;
2. of an unplated hole, which has no copper, the opening round it that its size says;
3. a drain pad on one side: the last vias stand on its metal, none beside it, and the patch round a tab counts the metal alone;
4. no step has a box of its own for it: the one there is is for the raster of the planes step, on which the supplies' blocks lie as well.

    python3 tests/test_one_shape_of_a_pad.py
"""
import ast
import contextlib
import glob
import io
import math
import os
import random
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
from shapely.geometry import Point, Polygon                              # noqa: E402
import test_2063_thermal_array_same_net_pad_clearance as T               # noqa: E402
from check_drc import point_to_pad_distance                              # noqa: E402
from geometry_utils import pad_copper                                    # noqa: E402
from kicad_parser import Pad, parse_kicad_pcb                            # noqa: E402
from test_switch_patches import pour                                     # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def pad(shape, sx, sy, tilt=0.0, ratio=0.25, polygons=None, kind='smd'):
    p = Pad(pad_number='1', net_id=1, net_name='N', global_x=10.0, global_y=20.0, local_x=0.0, local_y=0.0, size_x=sx, size_y=sy, shape=shape, layers=['F.Cu'], component_ref='U1',
            drill=0.0 if kind == 'smd' else 1.0, rect_rotation=tilt, roundrect_rratio=ratio, pad_type=kind)
    p.polygons = polygons
    return p


#: a drain pad: its middle is its small anchor's, its metal all on one side
DRAIN = [(10.0 + x, 20.0 + y) for x, y in ((-0.3, -0.3), (0.3, -0.3), (0.3, 0.4), (3.0, 0.4), (3.0, 3.6), (-3.0, 3.6), (-3.0, 0.4), (-0.3, 0.4))]


def main():
    print('1. as check_drc measures it')
    rnd = random.Random(3)
    for what, p in (('a rectangle', pad('rect', 2.0, 1.0)), ('a round corner', pad('roundrect', 2.0, 1.0)), ('a disc', pad('circle', 1.2, 1.2)), ('an oval', pad('oval', 0.8, 2.2)),
                    ('a rectangle at 30 degrees', pad('rect', 2.0, 1.0, 30.0)), ('an oval at 20 degrees', pad('oval', 2.4, 0.9, 20.0)),
                    ('a round corner at 45 degrees', pad('roundrect', 2.0, 1.6, 45.0, 0.4)), ('an outline of its own', pad('custom', 6.6, 7.2, polygons=[DRAIN]))):
        for grow in (0.0, 0.2):
            shape, off = pad_copper(p, grow), []
            for _ in range(2000):
                x, y = 10.0 + rnd.uniform(-4, 4), 20.0 + rnd.uniform(-4, 4)
                far = point_to_pad_distance(x, y, p) - grow
                if abs(far) > 0.005 and shape.intersects(Point(x, y)) != (far < 0 or far == 0 == grow):
                    off.append((round(x, 3), round(y, 3), round(far, 4)))
            ok(f'{what}, {grow:g} mm wider', not off, off[:3])
    print('2. an unplated hole')
    ok('the opening round it', abs(pad_copper(pad('circle', 1.2, 1.2, kind='np_thru_hole')).area - math.pi * 0.36) < 0.01)
    print('3. a drain pad on one side')
    import pad_vias
    import pour_guard
    import tab_patches
    real = pour_guard.fill_islands
    sheet = [(100.5, 100.5), (123.5, 100.5), (123.5, 119.5), (100.5, 119.5)]
    pour_guard.fill_islands = lambda pcb, wanted: ({k: [sheet] for k in wanted}, 'kicad_refill', '')
    with tempfile.TemporaryDirectory(prefix='drain_') as td, contextlib.redirect_stdout(io.StringIO()):
        try:
            outline = ' '.join(f'(xy {x - 10.0:g} {y - 20.0:g})' for x, y in DRAIN)
            drain = (f'\t\t(pad "5" smd custom (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net "GND") (options (clearance outline) (anchor rect))\n'
                     f'\t\t\t(primitives (gr_poly (pts {outline}) (width 0) (fill yes))) (uuid "{T._uid()}"))\n')
            text = (T._HEAD + T._fp('Q1', T.UX, T.UY, [drain, T._pad('1', 'SIGB', -3.0, -2.5, 0.5, 0.8, ['F.Cu', 'F.Mask'])], name='Package_TO_SOT_SMD:TO-252-2')
                    + T._fp('TP1', 104, 104, [T._pad('1', 'GND', 0, 0, 1.0, 1.0, ['F.Cu', 'F.Mask'])])
                    + f'\t(via (at 104 104) (size {T.VIA}) (drill {T.DRILL}) (layers "F.Cu" "B.Cu") (net "GND") (uuid "{T._uid()}"))\n'
                    + T._outline([(100, 100), (124, 100), (124, 120), (100, 120)]) + pour('GND', 'B.Cu', sheet) + ')\n')
            path = T.stage(td, 'drain', text)
            pcb = parse_kicad_pcb(path)
            its = [p for p in pcb.footprints['Q1'].pads if p.pad_number == '5']
            pads = [w for w in pad_vias.wanted(pcb, T.VIA, T.DRILL, 0.25) if 'Q1.5' in str(w[0])]
            said = pad_vias.more_vias(path, T.VIA, T.DRILL)
            new = parse_kicad_pcb(path).vias[1:]
        finally:
            pour_guard.fill_islands = real
    metal = Polygon([(T.UX + x - 10.0, T.UY + y - 20.0) for x, y in DRAIN])
    off = [(round(v.x - T.UX, 2), round(v.y - T.UY, 2)) for v in new if not metal.buffer(1e-3).covers(Point(v.x, v.y).buffer(v.size / 2))]
    ok('its vias stand on the metal, every one', len(new) >= 6 and not off, (len(new), off, said))
    ok('and it is as large as its metal', its and abs(pad_copper(its[0]).area - metal.area) < 0.01, [round(pad_copper(p).area, 2) for p in its])
    print('4. nobody has a box of its own')
    box = []
    for path in sorted(glob.glob(os.path.join(ROOT, 'py_router', '*.py'))):
        name = os.path.basename(path)[:-3]
        tree = ast.parse(open(path, encoding='utf-8').read())
        for q in ast.walk(tree):
            called = getattr(q.func, 'attr', getattr(q.func, 'id', '')) if isinstance(q, ast.Call) else ''
            if called.lstrip('_') == 'pad_copper_shape' and name not in ('route_planes', 'supply_blocks') or isinstance(q, ast.FunctionDef) and q.name.lstrip('_') == 'pad_corner_radius' and name != 'geometry_utils':
                box.append((name, called or q.name))
    ok('the box is for the raster of the planes step alone, and the corner is measured once', not box, box)
    import check_drc
    import geometry_utils
    ok("check_drc's own is this one", check_drc._pad_copper_core is geometry_utils.pad_copper_core and check_drc.pad_corner_radius is geometry_utils.pad_corner_radius)
    print(f'\n{len(FAILS)} failed' if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
