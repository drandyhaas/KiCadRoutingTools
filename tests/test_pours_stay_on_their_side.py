#!/usr/bin/env python3
"""A pour stays on its own side of the board's barriers (domains): a ground poured over the whole outline goes under the isolator and up to the other side's
pins, and the distance the isolator was bought for is gone.

The board: 60 x 40 mm, two layers. Left a chip on GND and +5V, right one on GND2 and +5VP; between them an optocoupler, its rows 7.4 mm apart, and an isolated
transceiver, 5.4 mm; below a relay, its coil on the left, 9.4 mm away its contacts, which go to a terminal: a side without a ground. A capacitor and a
resistor of 0 ohm bridge the two grounds.

  1. the circuit tells the three sides and how far apart their parts are, and no name but the grounds' is asked;
  2. no side is: a module whose far row carries the lines of a keyboard, a choke, a chip whose supply stands on its far row, a connector whose pins stand far apart,
     a mounting hole's ground that a capacitor and a resistor tie to the circuit's;
  3. the last pour: GND and GND2 each over its own parts and at a rank of its own, 5.4 mm and more between the two and from the other's pads, nothing under the parts between them and nothing by
     the relay's contacts, every pad of a ground in its pour; with the reading switched off GND lies over all of it;
  4. where two pads of the two sides stand nearer than that, the pour goes as near as its own pad: no pad loses its pour;
  5. the plane step keeps its plane off the other sides as well, and says so;
  6. what is on record goes first: "none on this board" (one pour over all), a distance (3 mm), a side that gets no pour, a barrier that the circuit does not show;
  7. on a board of one side nothing is asked twice and the pours are those of before;
  8. however the parts stand the shape is had: long pads with their corners on one circle (a quad flat chip), round pins whose surroundings only touch the border,
     a shield whose frame, one pad of GND, goes round the other side's parts, a module on long pins with parts of its own side under it;
  9. an earth, which stands on the mains switch and beside the ground on a connector, is on neither side and does not make one of the two;
 10. a relay with its coil's ground on one side and a supply of the other on its contact is not fed by the two: it parts them. A converter and a rectifier whose pins
     stand each by itself are fed: by a supply and a ground on one row, or of one circuit by the rest of the board, or where the rest of the board says nothing.

    python3 tests/test_pours_stay_on_their_side.py
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
from run_utils import evidence, tool                                     # noqa: E402
from test_circuit_record import pad, parse, part                         # noqa: E402
import test_circuit_record                                               # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def board(td, name, parts):
    """test_circuit_record's board, 60 x 40 mm"""
    path = test_circuit_record.board(td, name, parts)
    text = open(path, encoding='utf-8').read()
    assert text.count('(end 30 20)') == 1
    open(path, 'w', encoding='utf-8', newline='\n').write(text.replace('(end 30 20)', '(end 60 40)'))
    return path


def chip(ref, x, y, nets):
    """a chip with its pins 1 mm apart in one row"""
    return part(ref, x, y, [pad(k + 1, 0, k, n) for k, n in enumerate(nets)])


def rows(ref, x, y, left, right, apart, pitch=1.27, value='', lib='lib:part'):
    """a part with two rows of pins, their middles APART mm from each other"""
    return part(ref, x, y, [pad(k + 1, 0, k * pitch, n) for k, n in enumerate(left)]
                + [pad(len(left) + k + 1, apart, k * pitch, n) for k, n in enumerate(right)], value, lib)


def quad(ref, x, y, nets):
    """a quad flat chip of 32 long pins, 0.8 mm apart"""
    pins = []
    for k in range(8):
        d = (k - 3.5) * 0.8
        pins += [(-4.25, d, (1.6, 0.55)), (d, 4.25, (0.55, 1.6)), (4.25, -d, (1.6, 0.55)), (-d, -4.25, (0.55, 1.6))]
    return part(ref, x, y, [pad(k + 1, a, b, nets[k % len(nets)], size) for k, (a, b, size) in enumerate(pins)])


def round_pins(ref, x, y, apart, pitch):
    """a transformer with four round pins"""
    return part(ref, x, y, [pad(k + 1, a, b, n, (2.5, 2.5)) for k, (a, b, n) in enumerate(((0, 0, 'GND'), (0, pitch, 'D1'), (apart, 0, 'GND2'), (apart, pitch, 'V2')))]).replace('smd rect', 'smd circle')


def frame(ref, x, y, net, half, wall=1.0):
    """a shield: one pad, its copper a wall round a square of 2 * HALF with a door in it, the pad's own place on the wall"""
    a, b = half, half - wall
    ring = [(-a, -a), (a, -a), (a, a), (-a, a), (-a, 1), (-b, 1), (-b, b), (b, b), (b, -b), (-b, -b), (-b, -1), (-a, -1)]
    return part(ref, x, y, [f'\t\t(pad "1" smd custom (at {-a + wall / 2} {-a + wall / 2}) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net "{net}")\n'
                            '\t\t\t(options (clearance outline) (anchor rect))\n\t\t\t(primitives (gr_poly (pts '
                            + ' '.join(f'(xy {u + a - wall / 2} {v + a - wall / 2})' for u, v in ring) + ') (width 0) (fill yes)))\n\t\t)\n'])


def two(ref, x, y, a, b, apart=1.5, value=''):
    return part(ref, x, y, [pad(1, 0, 0, a), pad(2, apart, 0, b)], value)


LEFT = [chip('U1', 8, 8, ['+5V', 'GND', 'S1', 'S2', 'D1']), two('C1', 12, 6, '+5V', 'GND'), two('R1', 16, 10, 'S1', 'A1'), chip('J1', 4, 20, ['GND', '+5V', 'S2'])]
RIGHT = [chip('U2', 50, 8, ['+5VP', 'GND2', 'T1', 'T2']), two('C2', 46, 6, '+5VP', 'GND2'), chip('J2', 56, 20, ['GND2', '+5VP', 'T2'])]
BETWEEN = [rows('U3', 26, 6, ['A1', 'GND'], ['T1', 'GND2'], 8), rows('U4', 27, 14, ['+5V', 'D1', 'GND'], ['+5VP', 'T2', 'GND2'], 6)]
RELAY = [rows('K1', 24, 30, ['+5V', 'S2'], ['M1', 'M2'], 10, 5), chip('J3', 44, 30, ['M1', 'M2'])]
BRIDGES = [two('C9', 29.5, 22, 'GND', 'GND2', 3), two('R9', 29.5, 25, 'GND', 'GND2', 2, '0')]


def sides(path):
    from domains import domains
    pcb = parse(path)
    return pcb, domains(pcb, path)


def grounds(d):
    return [x['ground'] for x in d]


def pour(src, dst, net='GND'):
    r = subprocess.run([sys.executable, tool('pour_last.py'), src, dst, '--net', net], capture_output=True, text=True, encoding='utf-8', errors='replace')
    ok(f'the last pour ends well ({os.path.basename(dst)[:-10]})', r.returncode == 0, (r.stdout + r.stderr)[-600:])
    return parse(evidence(dst, 'the poured board')), r.stdout


def shapes(pcb, layer='F.Cu'):
    """({net: what its pours cover on LAYER}, {net: [the shape of each of its pads]})"""
    from collections import defaultdict
    from shapely.geometry import Polygon, box
    from shapely.ops import unary_union
    pours, pads = defaultdict(list), defaultdict(list)
    for z in pcb.zones:
        if z.layer == layer:
            pours[z.net_name].append(Polygon(z.polygon, z.holes))
    for f in pcb.footprints.values():
        for p in f.pads:
            pads[p.net_name].append(box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2))
    return {n: unary_union(g) for n, g in pours.items()}, pads


def main():
    from shapely.geometry import box
    from shapely.ops import unary_union
    import circuit_record
    import domains as D
    with tempfile.TemporaryDirectory(prefix='pours_sides_') as td:
        print('1. three sides')
        src = board(td, 'in', LEFT + RIGHT + BETWEEN + RELAY + BRIDGES)
        pcb, d = sides(src)
        ok('GND, GND2 and one without a ground', grounds(d) == ['GND', 'GND2', 'none'], grounds(d))
        far = {(d[a]['ground'], d[b]['ground']): v for (a, b), v in d.parted.items()} if len(d) == 3 else {}
        ok('the optocoupler and the transceiver part the two grounds, 7.4 and 5.4 mm', far.get(('GND', 'GND2')) == {'U3': 7.4, 'U4': 5.4}, far)
        ok('the relay parts its contacts from the coil, 9.4 mm', far.get(('GND', 'none')) == {'K1': 9.4}, far)
        ok('nothing was on record', d.recorded is False and d.by == 'the board itself')
        print('2. what is no side')
        keys = [two(f'D{k}', 40, 8 + 4 * k, f'ROW{k % 2}', f'COL{k}', 3) for k in range(4)]
        module = rows('U7', 20, 8, ['+5V', 'GND', 'S1', 'S2'], ['ROW0', 'ROW1', 'COL0', 'COL1', 'COL2', 'COL3'], 15)
        for name, more in (('a module with a keyboard on its far row, led on to a connector', [module, *keys, chip('J9', 50, 20, ['ROW0', 'COL0'])]),
                           ('a choke between the supply and its terminal', [rows('L1', 20, 20, ['+5V', 'GND'], ['VIN', 'RET'], 8, 4), chip('J9', 40, 20, ['VIN', 'RET'])]),
                           ('a chip whose supply stands on its far row', [rows('U7', 20, 20, ['S1', 'S2', 'GND'], ['+12V', 'O1', 'O2'], 5), two('C7', 40, 20, '+12V', 'GND'),
                                                                          chip('J9', 40, 24, ['+12V', 'O1', 'O2'])]),
                           ('a terminal whose poles stand 6 mm apart', [part('J9', 30, 20, [pad(1, 0, 0, 'S1'), pad(2, 0, 6, 'E1'), pad(3, 0, 12, 'GND')]), two('R7', 40, 20, 'E1', 'E2'),
                                                                        chip('J8', 44, 20, ['E1', 'E2'])]),
                           ('the ground of a mounting hole', [part('H1', 40, 20, [pad(1, 0, 0, 'GNDCASE', (5, 5))]), two('C7', 34, 20, 'GND', 'GNDCASE'), two('R7', 34, 24, 'GND', 'GNDCASE', value='1M')])):
            _p, x = sides(board(td, 'one', LEFT + more))
            ok(name, len(x) == 1, grounds(x))
        print('3. the last pour')
        got, said = pour(src, os.path.join(td, 'poured.kicad_pcb'))
        over, pads = shapes(got)
        ok('GND and GND2 are poured', {'GND', 'GND2'} <= set(over) and set(over) == {'GND', 'GND2'}, sorted(over))
        ranks = {n: {z.priority or 0 for z in got.zones if z.net_name == n} for n in ('GND', 'GND2')}
        ok('each at a rank of its own, the board\'s ground the lowest: where two meet at one KiCad lets their random ids decide', ranks == {'GND': {0}, 'GND2': {1}}, ranks)
        if {'GND', 'GND2'} <= set(over):
            left, right = over['GND'], over['GND2']
            # (beside the capacitor and the resistor that bridge the two they come as near as those parts' own pads: looked at above them)
            above = box(0, 0, 60, 18)
            apart = left.intersection(above).distance(right.intersection(above))
            ok('5.4 mm between the two', 5.35 <= apart <= 5.6, round(apart, 3))
            ok('and by the parts that bridge them no nearer than their pads, 1.4 mm', 1.3 <= left.distance(right) <= 1.6, round(left.distance(right), 3))
            theirs = [g for n in ('GND2', '+5VP', 'T1', 'T2') for g in pads[n]]
            ours = [g for n in ('GND', '+5V', 'S1', 'S2', 'A1', 'D1') for g in pads[n]]
            by_bridge = [g for g in pads['GND'] + pads['GND2'] if 28 < g.centroid.x < 34 and g.centroid.y > 21]
            ok('and from the pads of the other', min(left.distance(g) for g in theirs if g not in by_bridge) >= 5.35 and min(right.distance(g) for g in ours if g not in by_bridge) >= 5.35,
               [round(min(left.distance(g) for g in theirs), 2), round(min(right.distance(g) for g in ours), 2)])
            ok('every pad of a ground in its pour', all(left.intersects(g) for g in pads['GND']) and all(right.intersects(g) for g in pads['GND2']))
            rest = unary_union([left, right])
            sided = [g for n in ('GND', 'GND2', '+5V', '+5VP', 'S1', 'S2', 'T1', 'T2', 'A1', 'D1') for g in pads[n]]
            far = [(round(rest.distance(g), 2), min(9.4, round(min(g.distance(q) for q in sided), 2))) for n in ('M1', 'M2') for g in pads[n]]
            ok('nothing by the relay\'s contacts, 9.4 mm round them or as far as the next pad of the others', all(a >= b - 0.05 for a, b in far) and max(b for _a, b in far) == 9.4, far)
            ok('nothing under the parts between the sides', all(not rest.intersects(box(*b)) for b in ((26.4, 6, 33.6, 7.2), (27.4, 14, 32.6, 16.5), (24.4, 30, 33.6, 35))))
        ok('the run says what it kept off, and why', 'GND kept off the area of GND2' in said and 'U4' in said and 'a side without a ground' in said, said[:400])
        whole, _said = pour(board(td, 'alike', LEFT), os.path.join(td, 'alike_out.kicad_pcb'))
        # (what it is without the reading)
        import pour_last
        was, pour_last_domains = D.domains, None                                 # noqa: F841
        D.domains = lambda p, f=None: D.Domains(p)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                z = pour_last.ground_zones(pcb, 'GND', src)
        finally:
            D.domains = was
        from shapely.geometry import Polygon
        ok('(without the reading GND lies under and over the other sides)', any(Polygon(q.polygon, q.holes).distance(g) < 0.6 or Polygon(q.polygon, q.holes).covers(g)
                                                                              for q in z for g in pads['T1'] + pads['M1']))
        print('4. pads that stand nearer than the isolators part')
        near = board(td, 'near', LEFT + RIGHT + BETWEEN + [two('C7', 40, 6, '+5V', 'GND'), chip('J7', 38, 6, ['+5V', 'GND'])])
        got, _said = pour(near, os.path.join(td, 'near_out.kicad_pcb'))
        over, pads = shapes(got)
        ok('every pad of either ground still in its pour', 'GND' in over and all(over['GND'].intersects(g) for g in pads['GND']) and all(over['GND2'].intersects(g) for g in pads['GND2']),
           [n for n in ('GND', 'GND2') for g in pads[n] if n not in over or not over[n].intersects(g)])
        ok('and the two pours apart', 'GND2' in over and over['GND'].distance(over['GND2']) >= 0.5, round(over['GND'].distance(over['GND2']), 3) if 'GND2' in over else None)
        print('5. the plane step')
        out = os.path.join(td, 'planes.kicad_pcb')
        r = subprocess.run([sys.executable, tool('route_planes.py'), src, out, '--nets', 'GND', '--plane-layers', 'B.Cu', '--clearance', '0.2'], capture_output=True, text=True,
                           encoding='utf-8', errors='replace')
        ok('it ends well', r.returncode == 0, (r.stdout + r.stderr)[-600:])
        over, pads = shapes(parse(evidence(out, 'the board with its plane')), 'B.Cu')
        ok('its plane 5.4 mm from the other side', set(over) == {'GND'} and min(over['GND'].distance(g) for g in pads['T1'] + pads['T2']) >= 5.35,
           {n: round(min(p.distance(g) for g in pads['T1'] + pads['T2']), 2) for n, p in over.items()})
        ok('and it says so', 'GND kept off the area of GND2' in r.stdout, re.findall(r'kept off[^\n]*', r.stdout)[:3])
        print('6. the record')
        copy = board(td, 'told', LEFT + RIGHT + BETWEEN + RELAY)
        circuit_record.save_circuit(copy, {'barrier': {'none': 'a bench adapter: both sides hang on one supply outside'}}, by='a test')
        _p, x = sides(copy)
        ok('"none on this board": one side, and it was on record', len(x) == 1 and x.recorded and x.by == 'a test', (grounds(x), x.recorded))
        got, _said = pour(copy, os.path.join(td, 'told_out.kicad_pcb'))
        over, pads = shapes(got)
        ok('GND over all of it then', min(over['GND'].distance(g) for g in pads['T1']) < 0.6, sorted(over))
        circuit_record.save_circuit(copy, {'barrier': [{'part': r_, 'sides': [a, b], 'mm': 3, 'why': 'the data sheet'} for r_, a, b in (('U3', ['1', '2'], ['3', '4']),
                                                                                                                            ('U4', ['1', '2', '3'], ['4', '5', '6']))]}, by='a test')
        got, said = pour(copy, os.path.join(td, 'told3.kicad_pcb'))
        over, pads = shapes(got)
        ok('3 mm on record: 3 mm apart, and the relay, not on record, parts nothing', 2.95 <= over['GND'].distance(over['GND2']) <= 3.2 and min(over['GND'].distance(g) for g in pads['M1']) < 0.6,
           round(over['GND'].distance(over['GND2']), 3))
        ok('and the run says who said so', 'said by a test' in said, said[:300])
        circuit_record.save_circuit(copy, {'domain': [{'ground': 'none', 'nets': ['T1'], 'why': 'mains: nothing is poured there'}]}, by='a test')
        got, _said = pour(copy, os.path.join(td, 'told4.kicad_pcb'))
        ok('a side that is to have no pour has none', set(shapes(got)[0]) == {'GND'}, sorted(shapes(got)[0]))
        hidden = board(td, 'hidden', LEFT + [rows('U9', 20, 20, ['+5V', 'S1', 'GND'], ['X1', 'X2', 'X3'], 7), chip('J9', 40, 20, ['X1', 'X2', 'X3'])])
        _p, x = sides(hidden)
        ok('(three lines on the far row of a powered chip: the circuit shows no barrier)', len(x) == 1, grounds(x))
        circuit_record.save_circuit(hidden, {'barrier': [{'part': 'U9', 'sides': [['1', '2', '3'], ['4', '5', '6']], 'why': 'an isolated driver, data sheet page 1'}]}, by='a test')
        _p, x = sides(hidden)
        ok('on record it is one', grounds(x) == ['GND', 'none'] and list(x.parted.values())[0] == {'U9': 6.4}, (grounds(x), x.parted))
        print('7. a board of one side')
        plain = board(td, 'plain', LEFT)
        p1, x = sides(plain)
        gnd = next(i for i, n in p1.nets.items() if n.name == 'GND')
        ok('no shape is closed to it', len(x) == 1 and x.closed(gnd) is None and x.within(gnd, [(0, 0), (1, 0), (1, 1)]) is None and x.said('GND') == [])
        z = [(q.layer, q.net_name) for q in whole.zones]
        ok('one pour over the whole outline', z == [('F.Cu', 'GND')] and Polygon(whole.zones[0].polygon, whole.zones[0].holes).area > 0.9 * 60 * 40, z)
        print('8. however the parts stand')
        chips = [chip('J1', 4, 30, ['GND', '+5V', 'S2']), two('C1', 16, 4, '+5V', 'GND'), chip('J2', 56, 30, ['GND2', '+5VP', 'T2']), two('C2', 44, 4, '+5VP', 'GND2')]
        coil = lambda a, b: [part(r_, x_, y_, [pad(1, 0, 0, n1, (2, 3.8)), pad(2, 0, 5, n2, (2, 1))]) for r_, (x_, y_), n1, n2 in (('Q1', a, 'D1', 'GND'), ('D2', b, 'V2', 'GND2'))] \
            + [chip('U1', 4, 30, ['GND', 'D1']), chip('U2', 56, 30, ['GND2', 'V2'])]                                                                   # noqa: E731
        for name, parts in (('quad flat chips on both sides', [*chips, quad('U1', 8.5, 12, ['+5V', 'GND', 'S1', 'S2']), quad('U2', 49, 12, ['+5VP', 'GND2', 'T1', 'T2']),
                                                               rows('U3', 25, 12.5, ['S1', 'GND'], ['T1', 'GND2'], 8, 2.54), rows('U4', 27, 20, ['S2', 'GND'], ['T2', 'GND2'], 6)]),
                            ('a transformer with round pins', [round_pins('T1', 20.435, 19.145, 10.16, 3.81), *coil((12.85, 18.81), (49.945, 7.34))]),
                            ('a shield of GND round the parts of GND2', [chip('U1', 8, 8, ['+5V', 'GND', 'S1', 'S2']), chip('J1', 4, 20, ['GND', '+5V', 'S2']), frame('SH1', 44, 20, 'GND', 14),
                                                                         rows('U3', 22, 18, ['S1', 'GND'], ['T1', 'GND2'], 16, 2.54), chip('U2', 46, 14, ['+5VP', 'GND2', 'T1', 'T2']),
                                                                         chip('J2', 50, 22, ['GND2', '+5VP', 'T2'])]),
                            ('a module on pins over parts of its own side', [chip('U1', 8, 8, ['+5V', 'GND', 'S1', 'S2']), chip('J1', 4, 20, ['GND', '+5V', 'S2']),
                                                                             rows('PS1', 12, 20, ['+5V', 'GND'], ['+5VP', 'GND2'], 34, 5.08), chip('U3', 20, 20, ['S1', 'GND', '+5V']),
                                                                             rows('U4', 30, 6, ['S1', 'GND'], ['T1', 'GND2'], 8, 2.54), chip('J2', 52, 22, ['GND2', '+5VP', 'T1'])]),
                            ('and another', [round_pins('T1', 21.315, 11.085, 12.7, 5.08), *coil((8.49, 7.48), (49.485, 7.925))])):
            q_, x = sides(board(td, 'stands', parts))
            told = []
            for k, side in enumerate(x):
                n = next(i for i, m in q_.nets.items() if m.name == side['ground'])
                try:
                    shut = x.closed(n)
                    at = [(x.at.get(p.net_id) == k, box(p.global_x - 0.1, p.global_y - 0.1, p.global_x + 0.1, p.global_y + 0.1)) for f in q_.footprints.values() for p in f.pads]
                    told.append(shut.is_valid and all(shut.disjoint(g) if own else shut.covers(g) for own, g in at))
                except Exception as e:                                           # noqa: BLE001  (what it says is the result)
                    told.append(f'{type(e).__name__}: {e}'[:90])
            ok(f'{name}: the shape is had, off every pad of its own and over every other', told == [True, True], (grounds(x), told))
        import shapely
        ok('a border that no pad is near enough to: no point of it asked, and no step breaks off', D._along(shapely.from_wkt('LINESTRING EMPTY'), 0.5) == []
           and [round(q.x, 2) for q in D._along(shapely.from_wkt('LINESTRING (0 0, 1 0)'), 0.5)] == [0, 0.5, 1])
        print('9. an earth, on both sides')
        mains = [chip('J4', 4, 8, ['L', 'N', 'PE']), chip('SW1', 12, 8, ['L', 'N', 'L1', 'N1', 'PE']), rows('T1', 20, 7, ['L1', 'N1'], ['+5V', 'GND'], 8), two('C1', 36, 8, '+5V', 'GND'),
                 chip('U2', 42, 14, ['+5V', 'GND', 'S1']), chip('J1', 50, 7, ['PE', 'GND', '+5V', 'S1'])]
        hole = part('H1', 56, 34, [pad(1, 0, 0, 'PE', (5, 5))])
        for name, more, want in (('an earth on the mains switch and beside the ground on a connector, with a screw hole of its own: on neither side, and the two are two', [hole], ['GND', 'none']),
                                 ('nothing says that it is one: the two are one', [], ['GND']),
                                 ('nor with a chip that is fed beside it', [hole, chip('U3', 30, 24, ['+5V', 'GND', 'PE'])], ['GND'])):
            p, x = sides(board(td, 'earth', mains + more))
            of = [sorted(p.nets[n].name for n in d['nets']) for d in x]
            ok(name, grounds(x) == want and (len(want) < 2 or of[1] == ['L', 'L1', 'N', 'N1'] and 'PE' not in of[0] and set(x.parted[0, 1]) == {'T1'}), (grounds(x), of))
        from circuit_record import save_circuit
        told = board(td, 'earth_told', mains + [hole])
        save_circuit(told, {'barrier': [{'part': 'T1', 'sides': [['1', '2'], ['3', '4']], 'mm': 6, 'why': 'mains'}]}, by='somebody')
        _p, x = sides(told)
        ok('with the barrier on record: the same, at the distance on record', grounds(x) == ['GND', 'none'] and x.apart(0, 1) == 6, (grounds(x), x.parted))
        print('10. what feeds a part')
        far = [chip('U5', 48, 6, ['+400V', 'M1', 'M2']), chip('J3', 56, 6, ['+400V', 'HVOUT', 'M2'])]
        relay = part('K1', 30, 4, [pad(1, 0, 0, '+400V'), pad(2, -3, 10, 'COIL'), pad(3, -3, 22, 'GND'), pad(4, 0, 32, 'HVOUT')])
        p, x = sides(board(td, 'relay', LEFT + [two('D1', 20, 20, 'COIL', 'GND'), chip('U6', 14, 24, ['+5V', 'GND', 'COIL'])] + far + [relay]))
        of = [sorted(p.nets[n].name for n in d['nets']) for d in x]
        ok('a relay between its coil\'s ground and a supply that it switches parts them, pin by pin', grounds(x) == ['GND', 'none'] and 'COIL' in of[0] and {'+400V', 'HVOUT'} <= set(of[1]) and set(x.parted[0, 1]) == {'K1'}, (grounds(x), of))
        # (a converter with each of its pins by itself: what comes in is fed here, with a capacitor; the two pins that go out are one side)
        module = part('PS1', 26, 4, [pad(1, 0, 0, '+5V'), pad(2, 0, 5, 'GND'), pad(3, 14, 0, 'VP'), pad(4, 14, 5, 'VN')])
        p, x = sides(board(td, 'module', LEFT + [module, chip('J3', 54, 6, ['VP', 'VN']), chip('J4', 54, 14, ['VP']), chip('J5', 54, 20, ['VN'])]))
        of = [sorted(p.nets[n].name for n in d['nets']) for d in x]
        ok('a converter whose supply and ground the board joins is fed there: its two outputs are one side', grounds(x) == ['GND', 'none'] and of[1] == ['VN', 'VP'], (grounds(x), of))
        # (its supply and ground side by side on a row, with nothing else of the board between them: the two mains pins, 5 mm apart, are one side)
        module = part('PS2', 26, 6, [pad(1, 0, 0, 'L'), pad(2, 0, 5, 'N'), pad(3, 20, 0, '+12V'), pad(4, 20, 2.5, 'GND')])
        lamp = [chip('J1', 4, 4, ['L', 'N']), chip('J2', 4, 14, ['L']), two('D1', 52, 6, '+12V', 'LED'), two('R1', 52, 10, 'LED', 'GND'), chip('J3', 56, 14, ['GND'])]
        p, x = sides(board(td, 'mains_module', [module] + lamp))
        of = [sorted(p.nets[n].name for n in d['nets']) for d in x]
        ok('a converter with its supply and ground side by side: the two mains pins are one side', grounds(x) == ['GND', 'none'] and of[1] == ['L', 'N'], (grounds(x), of))
        # (a rectifier with a pin in each corner, its minus on a bead to the ground)
        bridge = part('D9', 22, 26, [pad(1, 0, 0, 'GND_RAW'), pad(2, 0, 3, '+48V'), pad(3, 4, 0, 'P1'), pad(4, 4, 3, 'P2')])
        p, x = sides(board(td, 'rectifier', LEFT + [bridge, two('FB1', 16, 26, 'GND', 'GND_RAW'), two('R7', 16, 30, '+48V', '+5V'), chip('J3', 34, 26, ['P1', 'P2'])]))
        of = [sorted(p.nets[n].name for n in d['nets']) for d in x]
        ok('a rectifier whose minus nothing else joins to anything: it is of one side with its plus', any({'GND_RAW', '+48V'} <= set(its) for its in of), (grounds(x), of))
    print(f"\n{len(FAILS)} failed" if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
