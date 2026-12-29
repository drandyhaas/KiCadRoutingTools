#!/usr/bin/env python3
"""pour_last.py: ground on every copper layer of a finished board, beneath what is there, nothing else changed.

  python3 tests/test_pour_last.py

The board: 40 x 30 mm, four copper layers. GND is poured on the first inner layer, R on the second, both at fill priority
0; two vias of GND, a track of S. Pads of one net each: A opens 0.205 in the solder mask past its copper, F 0.5, C 0.202
with a clearance of 0.2 of its own, G (GND's own) 0.5. T, a plated pad of GND, asks for spokes. A milled slot without
copper. Three blocks drawn in the mask of the front, one over S's track, one 0.3 mm round S's pad S2, one over nothing.

1. ground on the front, the second inner layer and the back, none on the first, which has it;
2. beneath every pour: R's and GND's old ones raised by one, the new at 0; GND's clearance, width and connection;
3. a cut-out is never less than the openings it is for, those of a slanted row of round pads (ROW) run together too;
   the front keeps 0.205 mm, the others the 0.2 of GND's pour; it is cut out round F's and C's openings, not round G's,
   and under the blocks that bare S -- the one round its pad as it is drawn, not as a router keeps out of it --, not under
   the last;
   every new pour is cut out round the slot and T;
4. apart from those priorities and the new zones the file is as it was, every byte;
5. asked again, it adds nothing, not on a layer either where other areas left it less than half of the board;
6. a board whose ground is on one face alone, no via: no pour where it would touch nothing of its net, be it a layer or
   the part of one that a cut-out (a slot from edge to edge) leaves apart;
7. on an outer face it stays out of the field of an edge connector's contact fingers (test_1116's plug), also between them;
8. it stays off a track of declared impedance by its coplanar gap, else by three of its widths, and off no other: with
   the records taken away, or a record no step applied, the clearance alone;
9. it stays out of the ground of a printed antenna on every layer (test_antenna_areas) -- a meander a part draws
   from its pad, or a custom pad that is one --, and off no tab (a solid shape as long) and no custom pad of its own net (a
   shield's frame); 2 mm of it beside the antenna, half a millimetre on the board's side;
10. out of the free end of a part whose description says radio, its body 6 mm past its pads on one side; not where the board has
   a rule area there, which says how much, and not without the words;
11. autoroute.pour_ground: the board with the ground ships where neither open nets nor violations grow, else, or where the
   step fails, the board as it was;
12. what it is cut out by has few corners, for KiCad goes through the outlines of two pours pair by pair of them: eight round a
   pad, those that 5 um asks for round a drawn opening, and never less than the opening.
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import uuid
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402

BAD, N = [], [0]
ROW = (('P1', 10, 23), ('P2', 10, 25), ('P3', 11, 24))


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


def read(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def opened(text, ref, margin, clearance=None):
    """TEXT with the pad of REF open in the mask, MARGIN past its copper"""
    k = text.index('(layers "F.Cu")', text.index(f'"Reference" "{ref}"'))
    return (text[:k] + f'(layers "F.Cu" "F.Mask") (solder_mask_margin {margin})'
            + (f' (clearance {clearance})' if clearance else '') + text[k + len('(layers "F.Cu")'):])


def pour(src, dst):
    r = subprocess.run([sys.executable, tool('pour_last.py'), src, dst, '--net', 'GND'], capture_output=True, text=True,
                       encoding='utf-8', errors='replace')
    check('the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
    return read(evidence(dst, 'the poured board'))


def main():
    import shapely
    from shapely.affinity import translate
    from shapely.geometry import LineString, Point, Polygon
    from shapely.ops import unary_union
    smd = lambda ref, net, x, y: (ref, x, y, net, 'F.Cu', 0.6, 0.6)                          # noqa: E731
    box = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]                    # noqa: E731
    pads = [smd('G', 'GND', 5, 5), smd('S1', 'S', 10, 10), smd('S2', 'S', 20, 10), smd('A', 'A', 30, 5), smd('F', 'F', 30, 15),
            smd('C', 'C', 30, 25), *((r, x, y, 'P', 'th', 0.41, 0.41) for r, x, y in ROW), ('V1', 5, 25, 'GND', 'th', 0.6, 0.6), ('V2', 35, 15, 'GND', 'th', 0.6, 0.6),
            ('R1', 20, 20, 'R', 'th', 0.6, 0.6), ('T', 35, 27, 'GND', 'th', 0.6, 0.6)]
    whole = box(0.5, 0.5, 39.5, 29.5)
    with tempfile.TemporaryDirectory(prefix='pour_last_') as td:
        b, out, twice, face, faced = (os.path.join(td, f'{n}.kicad_pcb') for n in ('in', 'out', 'twice', 'face', 'faced'))
        writer()(b, pads, [('GND', 'In1.Cu', whole), ('R', 'In2.Cu', whole)], w=40, h=30, tracks=[('S', 'F.Cu', 10, 10, 20, 10, 0.2)])
        t = open(b, encoding='utf-8').read()
        t = re.sub(r'\(clearance [\d.]+\)\)', '(clearance 0.2))', t)
        for ref, margin, own in (('A', 0.205, None), ('F', 0.5, None), ('C', 0.202, 0.2), ('G', 0.5, None)):
            t = opened(t, ref, margin, own)
        for ref, _x, _y in ROW:
            k = t.index('(layers "*.Cu" "*.Mask")', t.index(f'"Reference" "{ref}"'))
            t = t[:k] + '(solder_mask_margin 0.3) ' + t[k:]
        k = t.index('(layers "*.Cu" "*.Mask")', t.index('"Reference" "T"'))
        t = t[:k] + '(zone_connect 1) ' + t[k:]
        slot = ('\t(footprint "synth:SLOT" (layer "F.Cu") (uuid "00000000-0000-4000-8000-000000000001") (at 15 20)\n'
                '\t\t(property "Reference" "SL" (at 0 -1.2 0) (layer "F.SilkS") (uuid "00000000-0000-4000-8000-000000000002")'
                ' (effects (font (size 0.5 0.5) (thickness 0.08))))\n'
                '\t\t(pad "" np_thru_hole oval (at 0 0) (size 1 3) (drill oval 1 3) (layers "*.Cu" "*.Mask")'
                ' (uuid "00000000-0000-4000-8000-000000000003"))\n\t)\n')
        block = lambda n, x, y, d=2: (f'\t(gr_rect (start {x} {y}) (end {x + d} {y + d}) (stroke (width 0) (type solid)) (fill yes)'  # noqa: E731
                                 f' (layer "F.Mask") (uuid "00000000-0000-4000-8000-00000000001{n}"))\n')
        end = t.rindex(')')
        t = t[:end] + slot + block(1, 14, 9) + block(2, 23, 24) + block(3, 19.4, 9.4, 1.2) + t[end:]
        open(b, 'w', encoding='utf-8').write(t)
        pcb = pour(b, out)
        new = {z.layer: z for z in pcb.zones if z.net_name == 'GND' and not z.priority}
        check('1. ground where there was none', sorted(new) == ['B.Cu', 'F.Cu', 'In2.Cu'], f'{sorted(new)}')
        old = {z.layer: z for z in pcb.zones if z.priority}
        check('2. beneath the pours there, and like the one of its net',
              {(z.net_name, l, z.priority) for l, z in old.items()} == {('GND', 'In1.Cu', 1), ('R', 'In2.Cu', 1)}
              and all((z.min_thickness, z.pad_connection) == (old['In1.Cu'].min_thickness, old['In1.Cu'].pad_connection) for z in new.values()),
              f'{[(z.net_name, z.layer, z.priority, z.min_thickness, z.pad_connection) for z in pcb.zones]}')
        cut = {l: [Polygon(h) for h in z.holes] for l, z in new.items()}
        at = lambda l, x, y, r=0.0: any(h.contains(Point(x, y).buffer(r) if r else Point(x, y)) for h in cut[l])  # noqa: E731
        check('3. the clearance of the front, and its cut-outs',
              {l: z.clearance for l, z in new.items()} == {'F.Cu': 0.205, 'In2.Cu': 0.2, 'B.Cu': 0.2}
              and [len(cut[l]) for l in ('F.Cu', 'In2.Cu', 'B.Cu')] == [7, 2, 3] and at('F.Cu', 15, 10, 1) and not at('F.Cu', 24, 25)
              and at('F.Cu', 20, 10, 0.6) and not at('F.Cu', 20, 10.7)
              and at('F.Cu', 30, 15, 0.8) and at('F.Cu', 30, 25, 0.5)
              and all(any(h.covers(Point(x, y).buffer(0.41 / 2 + 0.3, 64)) for h in cut[l]) for _r, x, y in ROW for l in ('F.Cu', 'B.Cu'))
              and not at('F.Cu', 5, 5) and not at('F.Cu', 30, 5) and all(at(l, 15, 20, 0.6) and at(l, 15, 21) and at(l, 35, 27, 1.2) for l in cut),
              f"{ {l: (new[l].clearance, [[round(c, 2) for c in h.bounds] for h in cut[l]]) for l in cut} }")
        after = open(out, encoding='utf-8').read()
        k = after.index('\n\t(zone', after.index('"synth:SLOT"'))
        rest = after[:k] + after[after.rstrip().rindex(')') - 1:]
        check('4. the rest of the file as it was', re.sub(r'\(priority 1\)\s*', '', rest) == t, '')
        again = pour(out, twice)
        check('5. asked again, nothing', len(again.zones) == len(pcb.zones), f'{len(again.zones)} of {len(pcb.zones)}')
        import pour_last
        front = next(z for z in again.zones if z.layer == 'F.Cu' and z.name == pour_last.GROUND)
        front.polygon, front.holes = [(1, 1), (9, 1), (9, 9), (1, 9)], []
        with contextlib.redirect_stdout(io.StringIO()):
            its = [[z.layer for z in pour_last.ground_zones(again, 'GND', twice)] for front.name in (front.name, 'a designer\'s')]
        check("5. ...nor where its own pour is a small one; beside a designer's it does", its == [[], ['F.Cu']], its)
        writer()(face, [smd('G1', 'GND', 5, 5), smd('G2', 'GND', 15, 25)], [], w=40, h=30)
        t = open(face, encoding='utf-8').read()
        end = t.rindex(')')
        open(face, 'w', encoding='utf-8').write(t[:end] + slot.replace('(at 15 20)', '(at 20 15)').replace('(at 0 0) (size 1 3) (drill oval 1 3)', '(at 0 0) (size 1 31) (drill oval 1 31)') + t[end:])
        got = [(z.layer, [round(c) for c in Polygon(z.polygon).bounds]) for z in pour(face, faced).zones]
        check('6. none where it touches nothing of its net', got == [('F.Cu', [0, 0, 19, 30])], f'{got}')
        from kicad_parser import Via
        from net_keepouts import derive_contact_fingers
        from kicad_writer import generate_keepout_zone_sexpr
        from pour_last import ground_zones
        from test_1116_contact_finger_via import write_board
        with contextlib.redirect_stdout(io.StringIO()):
            plug = read(write_board(os.path.join(td, 'plug.kicad_pcb')))
        rings = derive_contact_fingers(plug)
        field = unary_union([Polygon(k['polygon']) for k in rings]).buffer(1).buffer(-1)
        face = next(iter(rings[0]['layers']))
        net = plug.footprints['J1'].pads[0].net_id
        x0, y0 = plug.board_info.board_bounds[:2]
        plug.vias.append(Via(x=x0 + 3, y=y0 + 3, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=net))
        mine = [Polygon(z.polygon, z.holes) for z in ground_zones(plug, plug.nets[net].name) if z.layer == face]
        check('7. no copper in the field of the fingers', len(rings) == 4 and len(mine) == 1 and all(g.intersection(field).area < 1e-6 < g.area for g in mine),
              f'{len(rings)} fingers on {face}, {len(mine)} pour(s), field {field.area:.0f} mm2, in it {[round(g.intersection(field).area, 3) for g in mine]}')
        off = {}
        for what, spec in (('no record', None), ('a gap', {'ohms': 50, 'coplanar_gap': 0.35}), ('none', {'ohms': 50, 'coplanar_gap': 0.0}),
                           ('not applied', {'ohms': 50, 'applied': False}), ('declared alone', {'ohms': 50, 'declare_only': True})):
            with open(b[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
                json.dump({'kicad_routing_tools': {'net_impedance': {'S': spec}} if spec else {}}, f)
            track = LineString([(10, 10), (20, 10)])
            off[what] = round(min(Polygon(z.polygon, z.holes).intersection(LineString([(12.5, 9), (12.5, 30)])).distance(track)
                                  for z in ground_zones(read(b), 'GND', b) if z.layer == 'F.Cu'), 3)
        # (the track is 0.2 wide; the block drawn over its other half has a cut-out of its own)
        check('8. off a track of declared impedance', off == {'no record': 0.0, 'a gap': 0.45, 'none': 0.7, 'not applied': 0.0, 'declared alone': 0.7},
              f'{off}')
        # (a meander 12 mm long: six fingers 4 mm wide, 0.5 mm of copper every 2 mm)
        line = [q for k in range(6) for q in ((2 * k, 0 if k % 2 else 4), (2 * k, 4 if k % 2 else 0))]
        meander = LineString(line).buffer(0.25, cap_style=3, join_style=2)
        pts = lambda g: '(pts ' + ' '.join(f'(xy {x:.3f} {y:.3f})' for x, y in list(g.exterior.coords)[:-1]) + ')'  # noqa: E731

        def part(ref, x, y, net, drawn='', pad=''):
            return (f'\t(footprint "synth:{ref}" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at {x} {y})\n\t\t(property "Reference" "{ref}" (at 0 -1 0)'
                    f' (layer "F.SilkS") (uuid "{uuid.uuid4()}") (effects (font (size 0.5 0.5) (thickness 0.08))))\n{drawn}'
                    f'\t\t(pad "1" smd {pad or "rect (at 0 4) (size 0.5 0.5)"} (layers "F.Cu") (net {net[0]} "{net[1]}") (uuid "{uuid.uuid4()}"))\n\t)\n')
        poly = lambda g: f'\t\t(fp_poly {pts(g)} (stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "{uuid.uuid4()}"))\n'  # noqa: E731
        own = lambda g: ('custom (at 0 4) (size 0.4 0.4) (options (clearance outline) (anchor rect)) (primitives (gr_poly '  # noqa: E731
                         + pts(translate(g, 0, -4)) + ' (width 0) (fill yes)))')
        air = os.path.join(td, 'air.kicad_pcb')
        writer()(air, [smd('G1', 'GND', 2, 38), ('V1', 58, 38, 'GND', 'th', 0.6, 0.6), ('V2', 2, 2, 'GND', 'th', 0.6, 0.6), smd('S1', 'S', 50, 38)], [], w=60, h=40)
        t = open(air, encoding='utf-8').read()
        ids = {n: int(i) for i, n in re.findall(r'\(net (\d+) "([^"]+)"\)', t)}
        gnd, s = (ids['GND'], 'GND'), (ids['S'], 'S')
        end = t.rindex(')')
        open(air, 'w', encoding='utf-8').write(t[:end] + part('AN', 6, 6, s, poly(meander)) + part('CP', 30, 6, s, pad=own(meander))
                                               + part('TAB', 6, 22, s, poly(shapely.box(0, 0, 10, 4))) + part('SH', 30, 22, gnd, pad=own(meander)) + t[end:])
        laid = lambda path: {l: unary_union([Polygon(z.polygon, z.holes) for z in ground_zones(read(path), 'GND') if z.layer == l]) for l in ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')}  # noqa: E731
        hull, poured = meander.convex_hull, laid(air)
        x0, y0, x1, y1 = hull.bounds
        bare = lambda g, x: not g.intersects(shapely.box(x + x0 - 1.9, 6 + y0, x + x1 + 1.9, 6 + y1 + 0.45))      # noqa: E731
        near = lambda g, x: g.intersects(shapely.box(x + x0 - 2.05, 6, x + x1 + 2.05, 6 + y1)) and g.intersects(shapely.box(x + x0, 6, x + x1, 6 + y1 + 0.52))  # noqa: E731
        check('9. out of the ground of the printed antennas, on every layer, and no farther', all(bare(g, x) and near(g, x) for g in poured.values() for x in (6, 30)),
              f'{ {l: [(bare(g, x), near(g, x)) for x in (6, 30)] for l, g in poured.items()} }')
        check('9. over a tab and a shield as over any other part', all(g.covers(shapely.box(6, 23, 16, 25)) and g.covers(shapely.box(31, 23, 41, 25)) for l, g in poured.items() if l != 'F.Cu'))
        ends = {}
        base = os.path.join(td, 'radio.kicad_pcb')
        writer()(base, [smd('G1', 'GND', 2, 38), ('V1', 58, 38, 'GND', 'th', 0.6, 0.6), smd('S1', 'S', 50, 38)], [], w=60, h=40)
        t = open(base, encoding='utf-8').read()
        end = t.rindex(')')
        for what, words, area in (('radio', 'WiFi and Bluetooth module', False), ('rule area', 'WiFi and Bluetooth module', True), ('no words', 'HDMI receptacle', False)):
            its = ''.join(f'\t\t(pad "{k}" smd rect (at {x} {y}) (size 0.6 0.6) (layers "F.Cu") (uuid "{uuid.uuid4()}"))\n' for k, (x, y) in
                          enumerate([(x, y) for x in (0, 10) for y in (0, 2, 4, 6)]))
            part_ = (f'\t(footprint "synth:M" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at 20 20)\n\t\t(descr "{words}")\n\t\t(property "Reference" "M1" (at 0 -1 0)'
                     f' (layer "F.SilkS") (uuid "{uuid.uuid4()}") (effects (font (size 0.5 0.5) (thickness 0.08))))\n'
                     f'\t\t(fp_rect (start -1 -7) (end 11 7) (stroke (width 0.1) (type default)) (fill no) (layer "F.Fab") (uuid "{uuid.uuid4()}"))\n{its}\t)\n')
            keep = generate_keepout_zone_sexpr(['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], [(18, 12), (32, 12), (32, 19), (18, 19)], 'antenna') + '\n' if area else ''
            open(base, 'w', encoding='utf-8').write(t[:end] + part_ + keep + t[end:])
            with contextlib.redirect_stdout(io.StringIO()):
                pcb_ = read(base)
            end_ = shapely.box(19.5, 13.5, 30.5, 19)
            ends[what] = [round(sum(Polygon(z.polygon, z.holes).intersection(end_).area for z in ground_zones(pcb_, 'GND') if z.layer == l) / end_.area, 2) for l in ('F.Cu', 'B.Cu')]
        check("10. out of the radio's end alone", ends == {'radio': [0.0, 0.0], 'rule area': [1.0, 1.0], 'no words': [1.0, 1.0]}, f'{ends}')
    import autoroute as AP
    was = {'open': 1, 'drc': 0}
    for why, made, grade, want in (
            ('as good', 'new', {'open': 1, 'drc': 0}, 'new'), ('a net more open', 'new', {'open': 2, 'drc': 0}, 'old'),
            ('a violation more', 'new', {'open': 1, 'drc': 1}, 'old'), ('the step failed', None, None, 'old')):
        ended = []
        ch = SimpleNamespace(cur=None, run=lambda kind, args, tag, parent=None, hold=False, made=made: (made, None, None),
                             grade=lambda board, before=None, grade=grade: grade, end_step=lambda **kw: ended.append(kw))
        got = AP.pour_ground(ch, {'grounds': ['GND'], 'via': 0.45, 'drill': 0.2}, 'old', was)
        check(f'11. {why}: {want} ships', got == (want, grade if want == 'new' else was) and len(ended) == 1, f'{got} {ended}')
    from geometry_utils import pad_copper, pad_in_eight
    from pour_last import in_few_corners
    pad = lambda **kw: SimpleNamespace(**{**dict(global_x=3.0, global_y=4.0, size_x=1.6, size_y=0.9, shape='roundrect', roundrect_rratio=0.25, rect_rotation=0.0, polygons=None,  # noqa: E731
                                                 pad_type='smd', drill=0.0), **kw})
    its = {'round-cornered': pad(), 'turned': pad(rect_rotation=30.0), 'oval': pad(shape='oval'), 'round': pad(shape='circle', size_x=0.9), 'square': pad(shape='rect')}
    got = {k: (pad_in_eight(p, 0.1), pad_copper(p, 0.1, quad_segs=64)) for k, p in its.items()}
    check("12. a pad's cut-out has eight corners, on its straight sides no wider than it is for, and all of that inside",
          all(len(a.exterior.coords) == 9 and g.difference(a).area < 1e-9 for a, g in got.values()) and all(max(abs(u - v) for u, v in zip(a.bounds, g.bounds)) < 1e-6
              for k, (a, g) in got.items() if k != 'turned') and got['round'][0].area < 1.06 * got['round'][1].area, f"{ {k: (len(a.exterior.coords) - 1, round(a.area / g.area, 3)) for k, (a, g) in got.items()} }")
    many = shapely.union_all([shapely.Point(x, 0).buffer(2, quad_segs=64) for x in (0, 3, 9)])
    few = in_few_corners(many)
    check('12. ...and one round drawings few, never nearer to them and no more than 10 um off', few.contains(many) and many.buffer(0.0102).contains(few)
          and shapely.get_num_coordinates(few) * 4 < shapely.get_num_coordinates(many), f'{shapely.get_num_coordinates(many)} corners, now {shapely.get_num_coordinates(few)}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
