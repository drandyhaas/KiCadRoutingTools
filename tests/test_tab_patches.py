#!/usr/bin/env python3
"""tab_patches.py: a patch of copper round each tab that leads heat out and lies on no ground, laid before the last ground.

A board of 40 by 30 mm with regulators as in a SOT-223: three pins, and a tab of 3.8 by 2.0 mm.

1. a tab on a supply gets 2 cm2 on its own face, a square round it as large as that asks for, over every pour of the board; nothing where its net has copper on it already, on a
   ground, at a coil that no capacitor holds, on a pad that asks for no pour, on locked copper, on record as none;
2. another net's track across the square: only the side of it that the tab is on counts, and the patch grows until that is enough; the rest stays the ground's, as does what a
   neck of less than 1 mm joins; what stays too small is not laid, and named;
3. two tabs of different nets beside one another: each has the ground nearer to it, the clearance between them; two of one net: one patch round both; the line
   between them is drawn as well where a cell of the diagram it is read from crosses itself (three tabs as they stood on a board: the step broke off there);
4. a ground poured on that face gives way; where a pad of it would lose it by that, the patch is as much smaller, or left out, and named; another supply's pour is not touched;
5. pour_last.py lays them before its ground, over the pours it raises, and says it;
6. KiCad finds nothing wrong with the filled patches (where there is a KiCad);
7. a tab beside an isolation barrier: its patch stays on its own side, as the pours do.

    python3 tests/test_tab_patches.py
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
import test_2063_thermal_array_same_net_pad_clearance as T                 # noqa: E402
from test_switch_patches import pour                                        # noqa: E402

FAILS = []
SMD = ['F.Cu', 'F.Mask', 'F.Paste']
SHEET = [(100.5, 100.5), (139.5, 100.5), (139.5, 129.5), (100.5, 129.5)]


def check(name, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + name + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(name)


def regulator(ref, x, y, net, tab='', vin='VIN', number='4'):
    """three pins and a tab on NET above them, the TAB's own words added to it"""
    pads = [T._pad(str(i), n, (i - 2) * 2.3, 3.15, 0.95, 1.5, SMD) for i, n in ((1, 'GND'), (2, net), (3, vin))]
    return T._fp(ref, x, y, pads + [T._pad(number, net, 0, -3.15, 3.8, 2.0, SMD).replace('(uuid', tab + '(uuid', 1)], name='Package_TO_SOT_SMD:SOT-223-3')


def track(x0, y0, x1, y1, net, width=0.25, more=''):
    return f'\t(segment (start {x0} {y0}) (end {x1} {y1}) (width {width}) {more}(layer "F.Cu") (net "{net}") (uuid "{T._uid()}"))\n'


def main():
    import pour_last
    import tab_patches as P
    from circuit_record import save_circuit
    from kicad_parser import parse_kicad_pcb
    from shapely.geometry import Point, Polygon, box
    from shapely.ops import unary_union
    td, n = tempfile.mkdtemp(prefix='tab_patches_'), [0]
    U1 = regulator('U1', 112, 115, 'OUT')
    TAB = box(110.1, 110.85, 113.9, 112.85)

    def board(parts=U1, record=None):
        n[0] += 1
        text = T._HEAD + parts + T._fp('TP1', 103, 127, [T._pad('1', 'GND', 0, 0, 1.0, 1.0, SMD)]) + T._outline([(100, 100), (140, 100), (140, 130), (100, 130)]) + ')\n'
        path = T.stage(td, f'b{n[0]}', text)
        if record:
            with contextlib.redirect_stdout(io.StringIO()):
                save_circuit(path, record, by='analyze-power-nets')
        return path

    def run(parts=U1, record=None):
        """([Zone], what is said, the board)"""
        path = board(parts, record)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            zones, said = P.patches(pcb, path)
        return zones, said, pcb
    shape = lambda z: Polygon(z.polygon, z.holes).buffer(0)                                # noqa: E731
    try:
        zones, said, _pcb = run()
        z = shape(zones[0]) if zones else box(0, 0, 1, 1)
        check('1. 2 cm2 round the tab on its own face', len(zones) == 1 and zones[0].layer == 'F.Cu' and zones[0].net_name == 'OUT' and z.covers(TAB)
              and P.ENOUGH_MM2 <= said['patches'][0]['mm2'] < 1.3 * P.ENOUGH_MM2 and said['patches'][0]['was_mm2'] == 8, f'{said}')
        x0, y0, x1, y1 = z.bounds
        check('1. a square round it, no larger than that asks for', abs((x0 + x1) / 2 - 112) < 0.01 and x1 - x0 < 20 and z.area < 1.5 * P.ENOUGH_MM2, f'{z.bounds} {z.area:.0f}')
        # (the middle pin with the tab's number, a track between the two)
        named = regulator('U1', 112, 115, 'OUT', number='2') + T._fp('TP3', 137, 127, [T._pad('1', 'OUT', 0, 0, 1.0, 1.0, SMD)])
        zones, said, _pcb = run(named + track(100.6, 115.5, 139.4, 115.5, 'SIG'))
        check('1. the tab, not the pin that has its number', len(zones) == 1 and shape(zones[0]).covers(TAB) and shape(zones[0]).area >= P.ENOUGH_MM2 and said['patches'][0]['tab'] == 'U1.2', f'{said}')
        coil = T._fp('L1', 125, 115, [T._pad('1', 'OUT', -2, 0, 1.5, 2, SMD), T._pad('2', 'FAR', 2, 0, 1.5, 2, SMD)], name='Inductor_SMD:L_4x4')
        got = {'its own pour': run(U1 + pour('OUT', 'F.Cu', [(105, 105), (120, 105), (120, 120), (105, 120)])), 'a ground': run(regulator('U1', 112, 115, 'GND')),
               'a coil without a capacitor': run(U1 + coil), 'no pour asked': run(regulator('U1', 112, 115, 'OUT', tab='(zone_connect 0)\n\t\t\t')),
               'locked': run(U1 + track(112, 112, 112, 118, 'OUT', more='(locked yes) ')), 'on record as none': run(record={'hot_pad': {'none': 'nothing gets warm'}})}
        why = {k: list(s['left'].values()) for k, (_z, s, _p) in got.items()}
        check('1. none where there is copper, where none may be or none is needed', not any(z for z, _s, _p in got.values()), f'{ {k: s for k, (z, s, _p) in got.items() if z} }')
        check('1. ... and why', why == {'its own pour': ['copper of its net lies on it already'], 'a ground': [], 'a coil without a capacitor': ["it carries a switch's pulses"],
                                        'no pour asked': ['a pad of it asks for no pour, or for spokes'], 'locked': ['some copper of its net is locked or held'], 'on record as none': []}, f'{why}')
        cap = T._fp('C1', 125, 120, [T._pad('1', 'OUT', -1, 0, 1, 1, SMD), T._pad('2', 'GND', 1, 0, 1, 1, SMD)], name='Capacitor_SMD:C_0805')
        check('1. a coil whose net a capacitor holds is no switch: a patch', len(run(U1 + coil + cap)[0]) == 1)
        check('1. nor is a supply behind a coil or a bead', len(run(regulator('U1', 112, 115, '+5V') + coil.replace('"OUT"', '"+5V"'))[0]) == 1)

        thin = T._fp('U1', 112, 115, [T._pad(str(i), n, (i - 2) * 1.5, 3, 0.4, 0.6, SMD) for i, n in ((1, 'GND'), (2, 'OUT'), (3, 'VIN'))] + [T._pad('4', 'OUT', 0, 0, 3.0, 0.9, SMD)], name='Test:Tab')
        zones, said, _pcb = run(thin)
        check('1. a tab narrower than such a neck too', len(zones) == 1 and said['patches'][0]['mm2'] >= P.ENOUGH_MM2, f'{said}')
        rim = regulator('U1', 112, 107, 'OUT')            # (its tab begins 2.85 mm from the board's edge)
        zones, said, _pcb = run(rim)
        check('1. a strip along the edge stays the ground\'s', len(zones) == 1 and 100 + 0.5 + P.NECK_MM + 0.2 - 0.01 <= shape(zones[0]).bounds[1] < 102.5, f'{said} {shape(zones[0]).bounds}')

        # (a track 1 mm to the right of the tab, from the top of the board to its bottom)
        zones, said, _pcb = run(U1 + track(114.9, 100.6, 114.9, 129.4, 'SIG'))
        z = shape(zones[0])
        check('2. what a track cuts off does not count, and stays the ground\'s', said['patches'][0]['mm2'] >= P.ENOUGH_MM2 and z.area >= P.ENOUGH_MM2 and z.bounds[2] < 114.9, f'{said} {z.bounds} {z.area:.0f}')
        # (a wall below the tab with a gap of 0.8 mm, and one of 2 mm, clearances and tracks taken off)
        got = {}
        for gap in (0.8, 2.0):
            half = (gap + 0.4 + 0.25) / 2
            zones, said, _pcb = run(U1 + track(100.6, 114, 112 - half, 114, 'SIG') + track(112 + half, 114, 139.4, 114, 'SIG'))
            got[gap] = shape(zones[0]).bounds[3]
        check('2. nor what a narrow neck joins', got[0.8] < 114.3 and got[2.0] > 116, f'{got}')
        ring = [(109.6, 110.3), (114.4, 110.3), (114.4, 113.4), (109.6, 113.4), (109.6, 110.3)]
        zones, said, _pcb = run(U1 + ''.join(track(*a, *b, 'SIG') for a, b in zip(ring, ring[1:])))
        check('2. walled in: none, and named', not zones and list(said['left']) == ['U1.4'] and 'the other nets leave it' in said['left']['U1.4'], f'{said}')

        two = U1 + regulator('U2', 120, 115, 'OUT2')
        zones, said, _pcb = run(two)
        a, b = (shape(next(z for z in zones if z.net_name == net)) for net in ('OUT', 'OUT2'))
        half = 116.0                                        # (the tabs' rims stand at 113.9 and 118.1)
        check('3. half-way between two tabs', len(zones) == 2 and a.distance(b) >= 0.2 - 0.02 and a.bounds[2] < half and b.bounds[0] > half
              and abs(a.bounds[2] - half) < 0.35 and abs(b.bounds[0] - half) < 0.35, f'{a.bounds} {b.bounds} {a.distance(b):.3f}')
        zones, said, _pcb = run(U1 + regulator('U2', 120, 115, 'OUT'))
        check('3. one patch round two tabs of a net, enough for both', len(zones) == 1 and said['patches'][0]['tab'] == 'U1.4, U2.4' and said['patches'][0]['mm2'] >= 2 * P.ENOUGH_MM2, f'{said}')

        three = {(n, 'F.Cu'): {f'Q{n}.2': box(x, y, x + 5.8, y + 6.4)} for n, (x, y) in enumerate(((23.48, 130.2), (103.38, 81.5), (110.88, 81.5)))}
        near = P._nearest_ground(three)
        check('3. ... where a cell crosses itself', [round(near[k].area) for k in sorted(three)] == [906, 567, 567] and near[1, 'F.Cu'].intersection(near[2, 'F.Cu']).area < 1, f'{[round(near[k].area, 1) for k in sorted(three)]}')

        zones, said, _pcb = run(U1 + pour('GND', 'F.Cu', SHEET, priority=3))
        check('4. the ground gives way', len(zones) == 1 and zones[0].priority > 3, f'{said}')
        # (a ground pad that nothing but the pour joins, right beside the tab)
        alone = T._fp('TP2', 116, 111.8, [T._pad('1', 'GND', 0, 0, 1.0, 1.0, SMD)])
        zones, said, _pcb = run(U1 + alone + pour('GND', 'F.Cu', SHEET))
        z = shape(zones[0]) if zones else Point(0, 0)
        check('4. as far as leaves a pad of it its pour', len(zones) == 1 and 8 + P.LEAST_GAIN_MM2 <= said['patches'][0]['mm2'] < P.ENOUGH_MM2 / 2 and not z.contains(box(115.5, 111.3, 116.5, 112.3)), f'{said} {z.bounds}')
        least, P.LEAST_GAIN_MM2 = P.LEAST_GAIN_MM2, said['patches'][0]['mm2']
        zones, said, _pcb = run(U1 + alone + pour('GND', 'F.Cu', SHEET))
        P.LEAST_GAIN_MM2 = least
        check('4. none where that is too little, and named', not zones and 'would part a pad of GND' in said['left'].get('U1.4', ''), f'{said}')
        zones, said, _pcb = run(U1 + pour('VIN', 'F.Cu', [(114.5, 101), (139, 101), (139, 129), (114.5, 129)]))
        check("4. another supply's pour keeps its ground", len(zones) == 1 and shape(zones[0]).distance(box(114.5, 101, 139, 129)) >= 0.2 - 1e-6, f'{said}')

        path, out = board(two + pour('VIN', 'F.Cu', [(125, 101), (139, 101), (139, 129), (125, 129)])), os.path.join(td, 'out.kicad_pcb')
        argv, log = sys.argv, io.StringIO()
        sys.argv = ['pour_last.py', path, out, '--net', 'GND']
        try:
            with contextlib.redirect_stdout(log):
                pour_last.main()
        finally:
            sys.argv = argv
        told = json.loads(re.search(r'^POUR_LAST: (.*)$', log.getvalue(), re.M)[1])
        with contextlib.redirect_stdout(io.StringIO()):
            was, pcb = parse_kicad_pcb(path), parse_kicad_pcb(out)
        rank = {z.net_name: z.priority or 0 for z in pcb.zones if z.layer == 'F.Cu'}
        check('5. in the ground step, over the pours it raises, and said', {t['tab'] for t in told['tabs']} == {'U1.4', 'U2.4'} and rank['GND'] == 0 < rank['VIN'] < min(rank['OUT'], rank['OUT2'])
              and rank['OUT'] != rank['OUT2'] and 'mm2 of copper on F.Cu to lead its heat into' in log.getvalue(), f'{told} {rank}')
        check('5. nothing else changed', (len(was.segments), len(was.vias), len(was.footprints)) == (len(pcb.segments), len(pcb.vias), len(pcb.footprints)))
        from kicad_oracle import find_kicad_cli
        cli = find_kicad_cli(warn=False)
        if cli:
            said = os.path.join(td, 'drc.json')
            subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json', '-o', said, out], capture_output=True, timeout=300)
            # (its fill lets the two pours without a patch come 4 um too near one another in one run of four)
            bad = [(v['type'], v['description']) for v in json.load(open(said, encoding='utf-8'))['violations'] if any('[OUT' in i['description'] for i in v['items'])
                   and v['type'] in ('clearance', 'shorting_items', 'zones_intersect', 'copper_edge_clearance', 'starved_thermal', 'isolated_copper')]
            check('6. KiCad finds nothing wrong with them', not bad, f'{bad}')
        else:
            print('  (no KiCad here: check 6 not run)')
        import test_pours_stay_on_their_side as B
        from test_circuit_record import pad, part
        tab = part('U9', 40, 20, [pad(1, -2.3, 3.15, 'GND2', (0.95, 1.5)), pad(2, 0, 3.15, '+5VP', (0.95, 1.5)), pad(3, 2.3, 3.15, 'T3', (0.95, 1.5)), pad(4, 0, -3.15, '+5VP', (3.8, 2.0))], lib='Package_TO_SOT_SMD:SOT-223-3')
        path = B.board(td, 'barrier', B.LEFT + B.RIGHT + B.BETWEEN + [tab, B.two('C5', 44, 14, 'T3', 'GND2')])
        pcb, _sides = B.sides(path)
        net_id, over = next(i for i, x in pcb.nets.items() if x.name == '+5VP'), {}
        far, read = unary_union(pour_last.KeepOff(pcb, 0.5, path).other_side(net_id)), pour_last.KeepOff.other_side
        for how, asked in (('read', read), ('not read', lambda self, n: [])):
            pour_last.KeepOff.other_side = asked
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    zones, said = P.patches(pcb, path)
            finally:
                pour_last.KeepOff.other_side = read
            over[how] = shape(zones[0]).intersection(far).area
        check('7. on its own side of a barrier', far.area > 100 and over['read'] < 1e-6 and over['not read'] > 1, f'{over} {said}')
        assert Point(112, 112).within(TAB)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
