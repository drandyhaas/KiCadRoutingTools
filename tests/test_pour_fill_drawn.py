#!/usr/bin/env python3
"""Our own fill of the pours keeps off what is merely drawn, as KiCad's does.

One board, one pour over all of it, a field of 20 mm for each thing that is drawn on the copper, on the board's edge or on Margin: a target, a
dimension, a text, a text in a turned part, a text box, a table, a curve, the picture that a part without pads is. What is drawn by lines and frames
is kept free as far as KiCad 10.0.6 keeps it free (DRAWN has the box of that), never less; round a text our fill keeps a box free, which contains
what KiCad does. Where KiCad is installed the two fills are held against each other: nothing of ours lies where KiCad has none.

The corners of a pour's outline, rounded or cut, by the mm2 of KiCad's fill. And a rule for the distance of copper from any hole: the larger of it and
of what the hole asks anyway, and round a via of the pour's own net it holds too.

    python3 tests/test_pour_fill_drawn.py
"""
import json
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

FONT = '(effects (font (size 1 1) (thickness 0.15)))'
STYLE = '(style (thickness 0.1) (arrow_length 1.27) (text_position_mode 0) (arrow_direction outward) (extension_height 0.58642) (extension_offset 0.5) (keep_text_aligned yes))'
CELL = '(table_cell "{}" (start {} {}) (end {} {}) (margins 0.5 0.5 0.5 0.5) (span 1 1) (layer "F.Cu") UID (effects (font (size 1 1) (thickness 0.15)) (justify left)))'
#: what stands at the middle X Y of a field; the box round it that KiCad keeps free, from the middle; whether ours is that box, or is one round a text
DRAWN = {
    'a target on the copper': ('(target plus (at X Y) (size 5) (width 0.05) (layer "F.Cu") UID)', (-2.7255, -2.7255, 2.7255, 2.7255), True),
    'an x on the edge': ('(target x (at X Y) (size 3) (width 0.2) (layer "Edge.Cuts") UID)', (-2.0005, -2.0005, 2.0005, 2.0005), True),
    'a target on Margin': ('(target plus (at X Y) (size 3) (width 0.2) (layer "Margin") UID)', (-2.1005, -2.1005, 2.1005, 2.1005), True),
    'a centre on the copper': ('(dimension (type center) (layer "F.Cu") UID (pts (xy X Y) (xy X+2 Y+2)) ' + STYLE.replace('(arrow_direction outward) (extension_height 0.58642) ', '') + ')', (-2.2505, -2.2505, 2.2505, 2.2505), True),
    'a dimension on Margin': ('(dimension (type aligned) (layer "Margin") UID (pts (xy X-5 Y+3) (xy X+5 Y+3)) (height -4) (format (prefix "") (suffix "") (units 3) (units_format 1) (precision 4)) ' + STYLE
                              + ' (gr_text "10.0000 mm" (at X Y-2.15 0) (layer "Margin") UID ' + FONT + '))', (-5.5531, -3.2771, 5.5531, 3.0505), False),
    'a text on the edge': ('(gr_text "HELLO" (at X Y 30) (layer "Edge.Cuts") UID ' + FONT + ')', (-2.8599, -2.326, 2.8571, 2.2233), False),
    'a text in a turned part': ('(footprint "t" (layer "F.Cu") UID (at X Y 90) (fp_text user "${REFERENCE}" (at 2 0 90) (layer "F.Cu") UID ' + FONT + ') (property "Reference" "REF12" (at 0 0 0) (layer "F.SilkS") UID ' + FONT
                                + ') (pad "" np_thru_hole circle (at 0 4) (size 1 1) (drill 1) (layers "*.Cu") UID))', (-0.8271, -4.4242, 4.7505, 0.7505), False),
    'a text box': ('(gr_text_box "HELLO THERE THIS IS LONG AND MORE OF IT" (start X-3 Y-2) (end X+3 Y+2) (margins 0.5 0.5 0.5 0.5) (layer "F.Cu") UID (effects (font (size 1 1) (thickness 0.15)) (justify left top)) '
                   '(border yes) (stroke (width 0.2) (type solid)))', (-3.3005, -2.3005, 3.3005, 2.3005), True),
    'a table': ('(table (column_count 2) UID (layer "F.Cu") (border (external yes) (header yes) (stroke (width 0.3) (type solid))) (separators (rows yes) (cols yes) (stroke (width 0.2) (type solid))) '
                '(column_widths 5 4) (row_heights 2 2) (cells ' + ' '.join(CELL.format(*c) for c in (('AB', 'X-5', 'Y-2', 'X', 'Y'), ('CD', 'X', 'Y-2', 'X+4', 'Y'), ('E', 'X-5', 'Y', 'X', 'Y+2'), ('F', 'X', 'Y', 'X+4', 'Y+2')))
                + '))', (-5.3505, -2.3505, 4.3505, 2.3505), True),
    'a curve': ('(gr_curve (pts (xy X-4 Y) (xy X-2 Y-5) (xy X+2 Y+5) (xy X+4 Y)) (stroke (width 0.3) (type solid)) (layer "F.Cu") UID)', (-4.3535, -1.7961, 4.3535, 1.7957), True),
    'a curve of the edge': ('(gr_curve (pts (xy X-4 Y) (xy X-2 Y-5) (xy X+2 Y+5) (xy X+4 Y)) (stroke (width 0.3) (type solid)) (layer "Edge.Cuts") UID)', (-4.5005, -1.9463, 4.5005, 1.9463), True),
    'a picture': ('(footprint "l" (layer "F.Cu") UID (at X Y 90) (property "Reference" "L1" (at 0 0 0) (layer "F.SilkS") UID ' + FONT + ') (fp_poly (pts (xy -2 -1) (xy 2 -1) (xy 2 1) (xy -2 1)) (stroke (width 0.1) (type solid)) '
                  '(fill yes) (layer "F.Cu") UID))', (-1.2555, -2.2555, 1.2555, 2.2555), True),
}
ELL = [(-6, -6), (6, -6), (6, 0), (0, 0), (0, 6), (-6, 6)]
SHORT = [(-6, -6), (6, -6), (6, 5), (5, 6), (-6, 6)]
#: (the outline, how, mm) and KiCad's mm2
CORNERS = {(tuple(ELL), 'fillet', 2): 103.6546, (tuple(SHORT), 'fillet', 8): 122.5636, (tuple(ELL), 'chamfer', 2): 97.9985, (tuple(SHORT), 'chamfer', 8): 94.8954}


def write(path, things, pours, rule=''):
    """A board of fields of 20 mm with the THINGS at their middles and the POURS [(outline, how its corners are)], and its project"""
    ids = iter(range(100, 100000))
    n = math.ceil(max(len(things), 1) ** 0.5)
    text = ('(kicad_pcb (version 20260206) (generator "test") (general (thickness 1.6)) (paper "A3") (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) '
            '(25 "Edge.Cuts" user) (27 "Margin" user)) (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "GND") (net 2 "A")\n'
            f'(gr_rect (start -20 -20) (end {20 * n + 20} {20 * n + 20}) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts") UID)\n')
    for k, thing in enumerate(things):
        for a, at in (('X', 20 * (k % n) + 10), ('Y', 20 * (k // n) + 10)):
            for shift in ('-5', '-4', '-3', '-2.15', '-2', '+2', '+3', '+4', '+5', ''):
                for end in ' )':
                    thing = thing.replace(f' {a}{shift}{end}', f' {at + float(shift or 0):g}{end}')
        text += thing + '\n'
    for ring, how in pours:
        text += (f'(zone (net 1) (net_name "GND") (layer "F.Cu") UID (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1) (fill yes {how} (thermal_gap 0.3) (thermal_bridge_width 0.3) '
                 f'(island_removal_mode 1)) (polygon (pts {" ".join(f"(xy {x} {y})" for x, y in ring)})))\n')
    while 'UID' in text:
        text = text.replace('UID', '(uuid "00000000-0000-4000-8000-%012d")' % next(ids), 1)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text + ')\n')
    with open(path[:-9] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_copper_edge_clearance': 0.5, 'min_clearance': 0.0, 'min_hole_clearance': 0.25}}}, 'meta': {'version': 3},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3}]}}, f)
    if rule:
        with open(path[:-9] + 'kicad_dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n' + rule)
    return n


def main():
    from shapely import Point, Polygon, box, union_all
    from shapely.affinity import translate
    import pour_fill
    from kicad_exact_fill import _filled_by_kicad, not_read, parse_filled_islands

    def whole(islands):
        return union_all([Polygon(r).buffer(0) for (_, layer), its in islands.items() if layer == 'F.Cu' for r in its])

    def free(fill, k, n):
        """what the fill leaves free in the field K, from its middle"""
        x, y = 20 * (k % n) + 10, 20 * (k // n) + 10
        return translate(box(x - 9, y - 9, x + 9, y + 9).difference(fill), -x, -y)
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'drawn.kicad_pcb')
        n = write(path, [v[0] for v in DRAWN.values()], [([(-19, -19), (99, -19), (99, 99), (-19, 99)], '')])
        assert not not_read(path), not_read(path)
        ours = whole(pour_fill.fill_board(path, text=False)[0])
        for k, (name, (_, want, same)) in enumerate(DRAWN.items()):
            got = free(ours, k, n)
            assert not got.is_empty, f'{name}: filled as if nothing were there'
            off = [b - a if i < 2 else a - b for i, (a, b) in enumerate(zip(got.bounds, want))]         # (how far ours goes past KiCad's)
            assert min(off) > -0.002 and (max(off) < 0.025 or not same), f'{name}: kept free {[round(v, 4) for v in got.bounds]}, by KiCad {want}'
            print(f'PASS {name}: kept free as far as KiCad has it' + ('' if same else ', and a box round the text'))
        kicad = _filled_by_kicad(path, path)
        if kicad:
            kicad = whole(parse_filled_islands(kicad))
            for k, name in enumerate(DRAWN):
                # (the pieces KiCad makes of the edge's own curves stray up to 5 um from them, as an arc's do)
                more = free(kicad, k, n).difference(free(ours, k, n).buffer(0.006 if name == 'a curve of the edge' else 0.0015)).area
                assert more < 1e-6, f'{name}: our fill has {more:.6f} mm2 where KiCad has none now'
            print('PASS nothing of our fill lies where the KiCad here has none')
        else:
            print('SKIP the same beside KiCad now: no KiCad here')

        path = os.path.join(folder, 'corners.kicad_pcb')
        pours = [([(x + 20 * k + 10, y + 10) for x, y in ring], f'(smoothing {how}) (radius {mm})') for k, (ring, how, mm) in enumerate(CORNERS)]
        write(path, [''] * 16, pours)
        ours = whole(pour_fill.fill_board(path, text=False)[0])
        for k, ((_, how, mm), want) in enumerate(CORNERS.items()):
            got = ours.intersection(box(20 * k, 0, 20 * k + 20, 20)).area
            assert abs(got - want) < 0.001, f'corners, {how} of {mm} mm: {got:.4f} mm2, KiCad {want}'
        print(f'PASS the corners of {len(CORNERS)} outlines rounded and cut as KiCad does')

        path = os.path.join(folder, 'holes.kicad_pcb')
        via = '(via (at X Y) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net {}) UID)'
        pad = '(footprint "p" (layer "F.Cu") UID (at X Y) (pad "1" thru_hole circle (at 0 0) (size 1.5 1.5) (drill 0.8) (layers "*.Cu" "*.Mask") (net {}) UID))'
        n = write(path, [via.format(2), via.format(1), pad.format('2 "A"'), pad.format('1 "GND"')], [([(-19, -19), (59, -19), (59, 59), (-19, 59)], '')],
                  '(rule far (constraint physical_hole_clearance (min 1mm)))\n')
        assert not not_read(path), not_read(path)
        ours = whole(pour_fill.fill_board(path, text=False)[0])
        for k, (name, want) in enumerate({"another net's via": 1.1505, "the pour's own via": 1.1505, "another net's pad": 1.4005, "the pour's own pad": 0.0}.items()):
            got = free(ours, k, n)
            far = 0.0 if got.is_empty else Point(0, 0).distance(got.boundary)
            assert abs(far - want) < 0.006, f'a rule of 1 mm round every hole, {name}: {far:.4f} mm free, by KiCad {want}'
        print('PASS a rule for the distance from any hole holds as in KiCad')


if __name__ == '__main__':
    main()
