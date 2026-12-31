#!/usr/bin/env python3
"""A net at a high voltage keeps the distance its voltage asks (high_voltage.py).

1. the table (IPC-2221, table 6-1): 0.13 mm for tracks and vias from 31 V, 0.4 from 101 V, 0.8 from 301 V, more a volt over 500; a pour more;
2. the names that say a voltage by themselves; those that say the mains or a high voltage and not how high, where THE PARTS DECIDE: a net on whose
   parts another net's pad stands near is at no such voltage, the mains are taken for 230 V, `HV_IN` for what the weakest capacitor or fuse on it is
   made for, and where none says that it is named, with how to give it a distance, and given none;
3. what the board's record says comes before any name, its own distance before the table, and `none` there is none;
4. WHAT A NET LEADS ITS VOLTAGE ON TO (CARRIED), part by part: a mains line over its fuse, a relay's contacts, a triac to the load, the triac's gate and snubber
   over their small resistors, a choke, a rectifier forwards, and backwards where the voltage alternates, a plug's two wires; not over a capacitor, a large resistor, an optocoupler, a transformer, a
   diode backwards, nor to a relay's coil, the earth, a net whose name says another voltage, one that a small resistor holds to a ground, or one with
   fine parts on it. From what is on record too, at its distance, and never to a net that is on record itself;
5. the class it makes: written into the project, over every class there is, and no net put into it that a class of its own holds farther off;
   KiCad names a track at 0.3 mm from the net, and a ceiling does not cap the class though it asks less than a wide Default class;
6. the pours: the rule that KiCad fills them by, and the pour model reads it (the ground 0.8 mm off, by KiCad's fill and by the model);
7. TWO PADS OF ONE PART that stand nearer to each other than the class asks, an optocoupler's pins: KiCad names them for the class alone, and a rule of their own lets
   them be. Written once, for the pads that the class itself makes a fault of, and not where the board's own rule or a pad's clearance decides; and to every step that lays
   copper it says nothing: a track, a via and a pour keep what they kept, no keep-out comes of it, and no step names it as a rule it does not obey;
8. autoroute.py on a board with one such net writes the class into its own project and leaves the given one alone, keeps the distance, and says
   it; with --board-rules it writes none.

    python3 tests/test_high_voltage.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

import high_voltage as H                                                     # noqa: E402
from kicad_parser import parse_kicad_pcb                                     # noqa: E402
from synth import RoutingBoard                                               # noqa: E402
from test_small_supplies import bridge, cap, chip, res                       # noqa: E402
from test_switch_patches import buck, part                                   # noqa: E402

FAILS = []
CLASS = 'high voltage 0.4 mm'


def ok(cond, what):
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def write(folder, name, b, more='', classes=(), patterns=()):
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text().rstrip()[:-1] + more + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_copper_edge_clearance': 0.2, 'min_clearance': 0.1, 'min_track_width': 0.1}}},
                   'net_settings': {'meta': {'version': 5}, 'classes': [
                       {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'priority': 2147483647,
                        'tuning_profile': ''}, *classes], 'netclass_patterns': list(patterns)}}, f)
    return path


def close_pads(b, x, y, *pads):
    """the part U7 on the board B: PADS (net, mm off the one before it, what else the pad says), 1 mm square, in a row from (X, Y) on"""
    text, at = '', -1.0
    for k, (net, gap, more) in enumerate(pads):
        at += 1 + gap
        text += f'    (pad "{k + 1}" smd rect (at {at:g} 0) (size 1 1) (layers "F.Cu" "F.Mask") (net {b.net(net)} "{net}"){more} (uuid "{b._uid()}"))\n'
    b.items.append(f'  (footprint "synth:P" (layer "F.Cu") (uuid "{b._uid()}") (at {x} {y})\n    (property "Reference" "U7" (at 0 -2 0) (layer "F.SilkS") (uuid "{b._uid()}")'
                   f' (effects (font (size 0.5 0.5) (thickness 0.1))))\n{text}  )')


def crossing(folder, name, net, beside=None, **kw):
    """The net across a ground pour, and another beside it at 0.3 mm; and BESIDE mm between the two pads of a part, one of them on the net"""
    b = RoutingBoard(30, 20)
    if beside:
        close_pads(b, 15, 16, (net, 0, ''), ('LED', beside, ''))
    b.pad('J1', 3, 10, net)
    b.pad('J2', 27, 10, net)
    b.seg(3, 10, 27, 10, net, w=0.3)
    for k, (x, y) in enumerate(((3, 3), (27, 3), (3, 17), (27, 17))):
        b.pad(f'G{k}', x, y, 'GND')
    b.pad('S1', 8, 3, 'SIG')
    b.pad('S2', 22, 3, 'SIG')
    b.seg(8, 3, 8, 9.45, 'SIG', w=0.2)
    b.seg(8, 9.45, 22, 9.45, 'SIG', w=0.2)
    b.seg(22, 9.45, 22, 3, 'SIG', w=0.2)
    pour = f'''  (zone (net {b.net('GND')}) (net_name "GND") (layer "F.Cu") (uuid "pour") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.2)
    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3)) (polygon (pts (xy 0.5 0.5) (xy 29.5 0.5) (xy 29.5 19.5) (xy 0.5 19.5))))\n'''
    return write(folder, name, b, pour, **kw)


def wide(ref, value, lib, *pins):
    """a part of PINS (net, function), 0.64 mm between its pads, as a transistor's in a TO-220 case"""
    return part(ref, lib, value, 20, 15, [(str(k + 1), net, fn, 2.54 * k, 0, 1.9, 1.9) for k, (net, fn) in enumerate(pins)])


#: (a net, the part that leads 230 V alternating to it or None, what stands between, the parts)
CARRIED = [
    ('FUSED', 'F', 'a fuse', bridge('J', '230VAC_L', '230VAC_N') + bridge('F', '230VAC_L', 'FUSED')),
    ('ON', 'K', "a relay's contacts", wide('K1', 'synth', 'Relay_THT:synth', ('FUSED', ''), ('ON', ''), ('DRIVEN', ''), ('+5V', '')) + bridge('D', '+5V', 'DRIVEN')),
    ('ON_2', 'R', 'those of a relay that the board calls R9', wide('R9', 'SLA-12VDC', 'Relay_THT:synth', ('FUSED', ''), ('ON_2', ''), ('DRIVEN_2', ''), ('VCOIL', ''))
     + wide('Q9', 'synth', 'synth:synth', ('IO', 'G'), ('GND', 'S'), ('DRIVEN_2', 'D')) + bridge('D', 'VCOIL', 'DRIVEN_2')),
    ('DRIVEN', None, "the relay's coil", ''),
    ('DRIVEN_2', None, "the other relay's, by its transistor", ''),
    ('LOAD', 'Q', 'a triac', wide('Q1', 'BTA16', 'Package_TO_SOT_THT:synth', ('LOAD', 'A1'), ('ON', 'A2'), ('GATE', 'G'))),
    ('GATE', 'R', "330 ohms to the triac's gate", res('LOAD', 'GATE', '330')),
    ('SNUBBER', 'R', '39 ohms, and a capacitor behind them', res('ON', 'SNUBBER', '39') + cap('SNUBBER', 'LOAD', '10n')),
    ('COUPLED', None, 'a capacitor', cap('LOAD', 'COUPLED', '10n') + res('COUPLED', 'IO', '10k')),
    ('CROSSING', None, '1 megohm', res('LOAD', 'CROSSING', '1M') + res('CROSSING', 'IO', '10k')),
    ('LIGHT', 'R', '180 ohms before an optocoupler', res('ON', 'LIGHT', '180') + wide('U8', 'MOC3021', 'synth:synth', ('LIGHT', ''), ('GATE', ''), ('LED_A', ''), ('LED_K', ''))),
    ('LED_A', None, 'the optocoupler', res('LED_A', 'IO', '1k')),
    ('LED_K', None, 'the optocoupler', res('LED_K', 'IO', '1k')),
    ('WOUND', None, 'a transformer', wide('T1', 'synth', 'synth:synth', ('LOAD', ''), ('230VAC_N', ''), ('WOUND', ''), ('GND', '')) + res('WOUND', 'IO', '1k')),
    ('CHOKED', 'CM', "a mains filter's choke", wide('CM1', 'synth', 'synth:L_CommonMode', ('ON', ''), ('CHOKED', ''), ('OTHER', ''), ('OTHER_2', ''))),
    ('RECTIFIED', 'D', 'a diode, from its anode', bridge('D', 'RECTIFIED', 'LOAD', '1N4007')),
    ('NEGATIVE', 'D', 'a diode from its cathode, where the voltage alternates: the other rail of a bridge of four', bridge('D', 'LOAD', 'NEGATIVE', '1N4007')),
    ('BIASED', None, 'a diode from its cathode, behind the rectifier', bridge('D', 'RECTIFIED', 'BIASED', '1N4007') + res('BIASED', 'IO', '10k')),
    ('BOILER', 'J', "a plug's other wire", bridge('J', 'LOAD', 'BOILER') + res('BOILER', 'IO', '1M')),
    ('STAR', 'RV', 'a varistor', bridge('RV', 'LOAD', 'STAR', 'S10K275')),
    ('PE', None, 'a surge arrester to the earth', bridge('SA', 'STAR', 'PE') + bridge('J', 'PE', 'GND')),
    ('MEASURED', None, 'a transistor over 10 ohms to a ground', wide('Q2', 'synth', 'synth:synth', ('IO', 'G'), ('MEASURED', 'S'), ('RECTIFIED', 'D')) + res('MEASURED', 'GND', '10')),
    ('AUX_12V', None, 'a jumper to a net that says 12 V', bridge('JP', 'LOAD', 'AUX_12V') + res('AUX_12V', 'IO', '1k')),
    ('FINE', None, 'a jumper to a net on a chip with fine pads', bridge('JP', 'LOAD', 'FINE') + chip(('FINE', 'IO2', 'bidirectional')))]
def turned(text):
    """...standing at 45 degrees"""
    return text.replace('(at 20 15)', '(at 20 15 45)').replace(') (size 1.9', ' 45) (size 1.9')


#: (a net named so, the volts it is taken for, None: named as one that no part says the voltage of, what stands on it, its parts)
NAMED = [
    ('AC_L_IN', 325, 'the mains, on parts whose pads stand apart', res('AC_L_IN', 'IO', '1M') + cap('AC_L_IN', 'IO', '100n/X2')),
    ('MAINS_SW', 325, 'the same', res('MAINS_SW', 'IO', '1M') + cap('MAINS_SW', 'IO', '100n/X2')),
    ('L', 325, 'a whole name, with N beside it', bridge('J', 'L', 'N') + res('L', 'IO', '1M')),
    ('N', 325, 'and that one', res('N', 'IO', '1M')),
    ('AC_LINE', 325, 'on a triac that stands at 45 degrees, its pads as far apart as ever', turned(wide('Q7', 'synth', 'synth:synth', ('AC_LINE', ''), ('IO', ''), ('IO2', ''))) + res('AC_LINE', 'IO', '1M')),
    ('TX0_AC_N', 0, "a fast pair's leg, on a chip with fine pads", chip(('TX0_AC_N', 'TXN', 'output')) + cap('TX0_AC_N', 'IO', '100n')),
    ('ACIN', 0, "a power chip's input", chip(('ACIN', 'ACIN', 'power_in')) + cap('ACIN', value='10uF')),
    ('MAINS_230V', 325, 'the volts in the middle of a name of the mains', res('MAINS_230V', 'IO', '1M') + cap('MAINS_230V', 'IO', '100n/X2')),
    ('9VAC1', 0, 'such a name that says 9 volts', res('9VAC1', 'IO', '1M') + cap('9VAC1', 'IO', '100n/X2')),
    ('HV_IN', 63, 'a high voltage, by its weakest capacitor', cap('HV_IN', value='100uF 63V') + cap('HV_IN', value='100n/100V') + res('HV_IN', 'IO', '1M')),
    ('HV_X', 389, 'by one for 275 V alternating', cap('HV_X', 'IO', '100n 275VAC X2') + res('HV_X', 'IO', '1M')),
    ('HV_MAIN', 420, 'by its fuse', bridge('F', 'HV_MAIN', 'HV_BEHIND', 'F_50mA_420V') + res('HV_MAIN', 'IO', '1M')),
    ('HV_BUS', None, "no part says it, nor an order code with a V in it", cap('HV_BUS', value='100n') + cap('HV_BUS', value='EEEFK1V470P') + res('HV_BUS', 'IO', '1M')),
    ('RAIL_HV', 0, 'by a capacitor for 25 V: no high voltage', cap('RAIL_HV', value='C_4u7_25V_0402') + res('RAIL_HV', 'IO', '1M')),
    ('PD_HV', 0, 'a pin among fine ones', chip(('PD_HV', 'RAIL_HV', 'power_in')) + cap('PD_HV')),
    ('HV_SENSE', 0, 'a signal about one', res('HV_SENSE', 'IO', '1M') + cap('HV_SENSE', value='1n 100V'))]


def of_parts(folder, name, rows, record=None):
    """(what high_voltage reads of a board with the parts of ROWS, {net: (volts, mm, by)}, the names it could not tell)"""
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(buck(more=''.join(r[3] for r in rows)))
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        f.write('{}')
    if record:
        from circuit_record import save_circuit
        quietly(save_circuit, path, {'high_voltage': record}, by='test')
    got, unsaid = H.of_board(parse_kicad_pcb(path), path)
    return {n: (r['volts'], r['mm'], r.get('by')) for r in got for n in r['nets']}, unsaid


def classes_of(path, *clearance):
    return H.classes(parse_kicad_pcb(path), path, *clearance)


def rules_of(path):
    try:
        with open(path[:-3] + 'dru', encoding='utf-8') as f:
            return f.read()
    except FileNotFoundError:
        return ''


def by_kicad(path, fill=False):
    """[what KiCad finds of clearance], None where there is no KiCad to ask, or it cannot fill"""
    from kicad_oracle import find_kicad_cli
    cli = os.environ.get('KICAD_CLI') or find_kicad_cli(warn=False)
    if not cli:
        return None
    with tempfile.TemporaryDirectory() as d:
        r = subprocess.run([cli, 'pcb', 'drc', *(['--refill-zones', '--save-board'] if fill else []), '--format', 'json', '-o', os.path.join(d, 'r.json'), path],
                           capture_output=True)
        if r.returncode:
            return None
        with open(os.path.join(d, 'r.json'), encoding='utf-8') as f:
            return [v['description'] for v in json.load(f)['violations'] if v['type'] == 'clearance' and not any('Zone' in i['description'] for i in v['items'])]


def quietly(f, *a, **kw):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        r = f(*a, **kw)
    return r, out.getvalue()


def main():
    print('1. the table')
    ok([H.asks(v) for v in (24, 30, 31, 100, 101, 300, 301, 500)] == [(0, 0), (0, 0), (0.13, 0.3), (0.13, 0.3), (0.4, 0.8), (0.4, 0.8), (0.8, 1.6), (0.8, 1.6)],
       'by the volts, tracks and pours')
    ok(H.asks(-170) == (0.4, 0.8) and H.asks(1000) == (2.33, 4.65), f'below ground as above it; at 1000 V 0.8 and 0.00305 for each of 500 more: {H.asks(1000)}')

    print('2. the names')
    said = {n: round(H.said_by_name(n) or 0, 1) for n in ('+45V', '/PSU/+36V_SW', '-48V', '33V3', '120VAC_HOT', '120VAC2', '1.5kV', '+3V3', '/in_48V/SENSE', 'HV_IN', 'NET48', 'IO45V6A', '5V_USB', '+48V_EN', '48V_DET')}
    ok(said == {'+45V': 45, '/PSU/+36V_SW': 36, '-48V': 48, '33V3': 33.3, '120VAC_HOT': 169.7, '120VAC2': 169.7, '1.5kV': 1500, '+3V3': 3.3, '/in_48V/SENSE': 0, 'HV_IN': 0, 'NET48': 0, 'IO45V6A': 0,
                '5V_USB': 5, '+48V_EN': 0, '48V_DET': 0}, f"by the net's own name, not its sheet's, and not by a signal about it: {said}")
    with tempfile.TemporaryDirectory() as d:
        got, unsaid = of_parts(d, 'named', NAMED)
        for net, volts, what, _p in NAMED:
            has = round(got[net][0]) if net in got else None if net in unsaid else 0
            ok(has == volts, f'{net}, {what}: {has}')
        got, unsaid = of_parts(d, 'alone', [('L', 0, '', bridge('J', 'L', 'IO') + res('L', 'IO', '1M'))])
        ok(got == {} and unsaid == [], 'a net L without an N: no name of the mains')
        got, unsaid = classes_of(crossing(d, 'hv', 'HV_IN'))
        ok(got == {} and unsaid == ['HV_IN'], 'a name that says high voltage, and no part how high: named, and given nothing')
        said = ' '.join(H.said(got, unsaid))
        ok('given NO distance' in said and 'net class' in said and 'record' in said, f'in one line, with how to give it one: {said}')

        print('3. the record')
        from circuit_record import save_circuit
        path = crossing(d, 'rec', '+45V')
        ok(classes_of(path)[0]['high voltage 0.13 mm']['nets'] == ['+45V'], 'nobody has looked: by its name')
        quietly(save_circuit, path, {'high_voltage': [{'nets': ['SIG'], 'volts': 325, 'mm': 1.2, 'why': 'the rectified mains (datasheet)'}]}, by='test')
        got = classes_of(path)[0]
        ok(list(got) == ['high voltage 1.2 mm'] and got['high voltage 1.2 mm']['nets'] == ['SIG'] and got['high voltage 1.2 mm']['pour'] == 1.6, f'on record: that net alone, at the distance the record gives: {got}')
        quietly(save_circuit, path, {'high_voltage': {'none': 'the 45 V are a name'}}, by='test')
        ok(classes_of(path) == ({}, []), 'on record that there is none: none')

        print('4. what a net leads its voltage on to')
        got, _unsaid = of_parts(d, 'carried', CARRIED)
        for net, by, what, _p in CARRIED:
            has = got.get(net)
            ok(has is None if by is None else has is not None and has[:2] == (325.3, 0.8) and (has[2] or '').startswith(by), f"{net}: {what}{', and no farther' if by is None else ''}: {has}")
        got, _unsaid = of_parts(d, 'two', [('MEETS', '', '', bridge('JP', '+48V', 'MEETS') + bridge('J', '+48V', 'GND') + bridge('F', '+230V', 'FAR') + bridge('J', '+230V', 'GND')
                                                             + bridge('JP', 'FAR', 'MEETS'))])
        ok(got['MEETS'][:2] == (230, 0.4) and got['+48V'][:2] == (48, 0.13), f"where 48 V and 230 V lead to one net it is taken for the higher, and neither for the other's: {got}")
        path = os.path.join(d, 'two.kicad_pcb')
        H.declare(path, classes_of(path)[0])
        rules = rules_of(path)
        ok(0 < rules.find('0.13 mm"') < rules.find('0.4 mm"'), 'the rule of the wider pour stands last in the file, by which KiCad goes')
        got, _unsaid = of_parts(d, 'on_record', CARRIED, [{'nets': ['ON'], 'volts': 170, 'mm': 1.2, 'why': 'the mains here (datasheet)'}, {'nets': ['CHOKED'], 'volts': 24, 'why': 'a lamp'}])
        ok(got.get('LOAD') == (170, 1.2, 'Q1'), f"on record: from there, at the distance the record gives: {got.get('LOAD')}")
        ok('CHOKED' not in got and got.get('230VAC_L', '')[:2] == (170, 1.2), f"a net on record at 24 V stays at that, and no name is asked: {got}")
        line = H.said(*classes_of(os.path.join(d, 'carried.kicad_pcb')), most=99)[0]
        ok('LOAD (behind Q1)' in line and line.startswith('230VAC_L, 230VAC_N: up to 325'), f'said, with the part that leads there: {line}')

        print('5. the class')
        path = crossing(d, 'v170', '+170V')
        H.declare(path, classes_of(path)[0])
        H.declare(path, classes_of(path)[0])
        with open(path[:-3] + 'pro', encoding='utf-8') as f:
            ns = json.load(f)['net_settings']
        mine = [c for c in ns['classes'] if c['name'] == CLASS]
        ok(len(mine) == 1 and mine[0]['clearance'] == 0.4 and mine[0]['priority'] < 0 and ns['netclass_patterns'] == [{'netclass': CLASS, 'pattern': '\\+170V'}],
           f'in the project once, over every other: {mine}')
        found = by_kicad(path)
        ok(found is None or found and all('0.4000 mm; actual 0.3000' in x for x in found), f'KiCad names the track beside it: {found}')
        wide = {'name': 'Wide', 'clearance': 0.6, 'priority': 0, 'tuning_profile': ''}
        got = classes_of(crossing(d, 'wide', '+170V', classes=[wide], patterns=[{'netclass': 'Wide', 'pattern': '+170V'}]))[0]
        ok(got == {}, 'a net whose own class keeps it farther off stays in that')
        path = crossing(d, 'v45', '+45V')
        H.declare(path, classes_of(path)[0])
        from fab_tiers import cap_net_clearances
        from list_nets import net_clearance_map_by_id
        names = {i: n.name for i, n in parse_kicad_pcb(path).nets.items()}
        capped, said = quietly(cap_net_clearances, net_clearance_map_by_id(path, names), 0.1, net_names=names, board_path=path)
        ok(list(capped.values()) == [0.13] and 'high voltage 0.13 mm asks 0.13 mm: its 1 net(s) keep it under the ceiling of 0.1' in said, f'a ceiling leaves it, less than the Default class as it asks: {capped}')
        from fix_kicad_drc_settings import fix_project_for_output
        quietly(fix_project_for_output, path, path, clearance=0.1, class_ceiling=0.1)
        with open(path[:-3] + 'pro', encoding='utf-8') as f:
            now = {c['name']: c['clearance'] for c in json.load(f)['net_settings']['classes']}
        ok(now == {'Default': 0.1, 'high voltage 0.13 mm': 0.13}, f'and so does the writeback: {now}')

        print('6. the pours')
        from plane_fill_model import get_zone_model
        path = os.path.join(d, 'v170.kicad_pcb')
        for declared, asks in ((True, 0.8), (False, 0.2)):
            if not declared:
                path = crossing(d, 'plain', '+170V')
            pcb = parse_kicad_pcb(path)
            m = get_zone_model(pcb, pcb.zones[0])
            off = next(k * 0.01 for k in range(1, 300) if m.query_component(15.0, 10.15 + k * 0.01))
            ok(abs(off - asks) < 0.06, f"by the pour model the ground stands {off:.2f} mm off the net {'with' if declared else 'without'} the class")
            if by_kicad(path, fill=True) is None:
                print('  this KiCad fills no pour from the command line')
                continue
            import re
            from shapely.geometry import LineString, Polygon
            with open(path, encoding='utf-8') as f:
                fill = [Polygon([(float(x), float(y)) for x, y in re.findall(r'\(xy ([-0-9.]+) ([-0-9.]+)\)', part)]).buffer(0) for part in f.read().split('(filled_polygon')[1:]]
            off = min(p.distance(LineString([(4, 10), (26, 10)]).buffer(0.15)) for p in fill)
            ok(abs(off - asks) < 0.01, f'{off:.3f} by KiCad')

        print('7. two pads of one part')
        MAINS, name = 'high voltage 0.8 mm', iter(f'own{k}' for k in range(99))

        def opto(gap=0.7, rule='', more='', far=0.3, track=False):
            """an optocoupler, its light on the mains, GAP mm between the two pins of it, and FAR between two others at 5 V, 5 mm away"""
            b = RoutingBoard(30, 12)
            close_pads(b, 10, 6, ('230VAC_N', 0, more), ('LED', gap, ''), ('A', 5, ''), ('B', far, ''))
            b.pad('J1', 3, 6, '230VAC_N')
            if track:
                b.seg(8, 4.9, 12, 4.9, 'A', w=0.2)
            path = write(d, next(name), b)
            if rule:
                with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
                    f.write(f'(version 1)\n\n(rule "mine"\n\t(condition "{rule}")\n\t(constraint clearance (min 0.5mm)))\n')
            return path
        path = opto()
        got = classes_of(path)[0]
        ok(got[MAINS]['pads'] == {'U7': 0.69} and got[MAINS]['clearance'] == 0.8, f'0.7 mm between the pins, 0.8 asked: a rule for these at a hair under what they have, and the net keeps its 0.8: {got}')
        ok('the pads of U7 stand nearer to each other' in H.said(got, [])[0], f'said: {H.said(got, [])[0]}')
        H.declare(path, got)
        rules = rules_of(path)
        H.declare(path, got)
        H.declare(path, classes_of(path)[0])
        ok(rules_of(path) == rules and rules.count('pads of U7') == 1, 'written once')
        found = by_kicad(path)
        ok(not found, f'KiCad names nothing, the two pins at 5 V included: {found}')
        from design_rules import DesignRules
        from net_keepouts import derive_part_clearance_keepouts
        pcb = parse_kicad_pcb(path)
        dr = DesignRules.from_project(pcb, path)
        ok(not any('U7' in line for line in dr.unmodelled_rules()), f'no step names it as a rule it does not obey: {dr.unmodelled_rules()}')
        pads, other = [dr.item_for_pad(p) for p in pcb.footprints['U7'].pads[:2]], next(i for i, n in pcb.nets.items() if n.name == 'A')
        asks = {kind: [dr.resolve('clearance', dr.item_for_net(other, kind, 'F.Cu'), p, 'F.Cu').min for p in pads] for kind in ('track', 'via', 'zone')}
        ok(asks == {'track': [0.8, 0.2], 'via': [0.8, 0.2], 'zone': [1.6, 0.2]} and not derive_part_clearance_keepouts(dr, pcb), f'a track, a via and a pour keep from the two pins what they kept, and no keep-out comes of it: {asks}')
        ok(dr.resolve('clearance', *pads, 'F.Cu').min == 0.69, 'between the two pins themselves check_drc reads the rule')
        near = opto(track=True)
        H.declare(near, classes_of(near)[0])
        found = by_kicad(near)
        ok(found is None or len(found) == 1 and '0.8000 mm; actual 0.5000' in found[0], f'a track 0.5 mm beside the pin on the mains is named as ever, by KiCad: {found}')
        subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), near, '--clearance', '0.2', '--json', near[:-3] + 'json'], capture_output=True)
        with open(near[:-3] + 'json', encoding='utf-8') as f:
            ours = json.load(f)['items']
        ok([(v['type'], v['pad_ref'], v['required_mm']) for v in ours] == [('pad-segment', 'U7.1', 0.8)], f'and by check_drc: {ours}')
        from fix_kicad_drc_settings import put_rule
        put_rule(path, f'{H.PADS}U7, {MAINS}', None, {}, before_all=H.NOTES[H.PADS])
        ok('U7' not in rules_of(path), 'taken out again')
        found = by_kicad(path)
        ok(found is None or len(found) == 1 and '0.8000 mm; actual 0.7000' in found[0], f'...and without it KiCad names the two pins for the class: {found}')
        for what, at, want in (('0.8 mm between the pins: nothing to say', opto(gap=0.8), {}), ('a rule of its own between them already', opto(rule="A.memberOfFootprint('U7') && B.memberOfFootprint('U7')"), {}),
                               ("a rule of its own for another part's pads", opto(rule="A.memberOfFootprint('U8') && B.memberOfFootprint('U8')"), {'U7': 0.69}),
                               ('a pad with a clearance of its own', opto(more=' (clearance 0.3)'), {}), ('0.15 mm between them, which the 0.2 mm of the board names already', opto(gap=0.15), {})):
            got = classes_of(at)[0][MAINS]['pads']
            ok(got == want, f'{what}: {got}')
        got = classes_of(opto(gap=0.15), 0.1)[0][MAINS]['pads']
        ok(got == {'U7': 0.14}, f'...and which a run at 0.1 mm would not: {got}')

        print('8. the chain')
        b = RoutingBoard(40, 24)
        for k, n in enumerate(('+170V', 'A', 'B', 'C', 'D', 'E')):
            b.pad(f'J{k}', 4, 4 + 2.5 * k, n, sx=1.2, sy=1.0)
            b.pad(f'K{k}', 36, 4 + 2.5 * [3, 0, 5, 1, 4, 2][k], n, sx=1.2, sy=1.0)
        for k, (x, y) in enumerate(((10, 2), (30, 2), (10, 22), (30, 22), (20, 12), (20, 20))):
            b.pad(f'G{k}', x, y, 'GND')
        given = write(d, 'chain', b)
        for more in ((), ('--board-rules',)):
            out = os.path.join(d, f'chain{len(more)}.kicad_pcb')
            r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), given, out, *more], capture_output=True, text=True, encoding='utf-8', timeout=900)
            s = json.loads([l for l in r.stdout.splitlines() if l.startswith('AUTOROUTE_SUMMARY: ')][-1][19:])
            with open(out[:-3] + 'pro', encoding='utf-8') as f:
                has = [c['name'] for c in json.load(f)['net_settings']['classes']]
            if more:
                ok(has == ['Default'] and s['open'] == 0, f'--board-rules: the classes stay the board\'s own: {has}')
                continue
            ok(s['open'] == 0 and s['drc'] == 0 and has == ['Default', CLASS] and s['nearer_than_class'] == [], f"routed, the class in the project, every distance kept: {s['open']} open, {s['drc']} DRC")
            ok(f"net class '{CLASS}', IPC-2221" in r.stdout and f'net class {CLASS} asks 0.4 mm: its 1 net(s) keep it' in r.stdout, 'said at the start and at the end')
        with open(given[:-3] + 'pro', encoding='utf-8') as f:
            left = [c['name'] for c in json.load(f)['net_settings']['classes']]
        ok(left == ['Default'] and not os.path.exists(given[:-3] + 'dru'), 'the project given is as it was')
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: a high voltage is kept off, by its name or by the record')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
