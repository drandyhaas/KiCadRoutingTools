#!/usr/bin/env python3
"""What a net is -- a ground, a supply, a reference or none -- is one answer (list_nets.net_roles), and every step asks it.

The plan knew a supply by its name or by power pins on two parts, the step that pours the finished board's supplies by a
capacitor to ground. A supply only the second knew and could not pour lay in tracks of a signal's width, and nothing said so.

1. By name; by power pins on two parts, not on one; a reference (fed by a divider) is no supply though it has them; nor is
   a leg of a differential pair.
2. By its parts, from SUPPLY_PADS pads on: a capacitor to ground alone is none (a reset, a button); with a supply pin by
   its type or its function, with three more capacitors, with one more and no signal pin, behind a bead, or with the pads
   of a pour it is one. On fewer pads what brings its current and what takes it tell (test_small_supplies.py). A coil to
   ground tells nothing. A given name that says enable is refused, a name KiCad makes of a pin is not; but one it makes of
   an amplifier's input (Net-(U3-VIN+)) says nothing.
3. The pads of a pour go by the board's layers; below ten of them three have to stand on one part.
4. One answer: the plan's power nets, the supplies' step and power_net_evidence hold the supplies and no reference.
5. The run's last lines: a supply in tracks narrower than asked of it is named with its millimetres; not one with a pour,
   not one drawn wide, not a neck at a pad.
6. Where no net is NAMED a ground, the ground pins of the parts tell it: the net the most parts have theirs on, two at
   least; a name on one pad, or on a pin left open, names none. The plan pours it, and a capacitor to it tells a supply.
7. A net called V_{IN}, as KiCad writes a subscript, reaches the step it is named to under its own name.
8. The answer is kept on the board and given again, tracks or no tracks; read anew, and as a board just parsed gives it, once
   anything it was read from is another: a pin's type, a net's name, a part's value, a net class, what is put on record, in the
   file or on the board open in KiCad. What a caller does with it changes no later answer.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute                                              # noqa: E402
import circuit_record                                         # noqa: E402
import list_nets                                              # noqa: E402
import poured_supplies                                        # noqa: E402
from kicad_parser import parse_kicad_pcb                      # noqa: E402
from rail_widths import thin_supplies                         # noqa: E402
from test_poured_supplies import B                            # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class Net:
    """parts for one net of a board, each on a place of its own: chips' pins, capacitors and coils"""

    def __init__(self, b, name):
        self.b, self.name = b, name

    def _at(self):
        k = len(self.b.parts)
        return 4 + 6 * (k % 16), 4 + 6 * (k // 16)

    def pin(self, fn=None, typ='passive', pins=1, n=1):
        """N chips with PINS pins on the net, of function FN and type TYP"""
        for _ in range(n):
            k = len(self.b.parts)
            pads = [(0.8 * i, 0, self.name, fn, typ) for i in range(pins)] + [(0.8 * i, 1, f'S{k}_{i}', 'IO', 'passive') for i in range(3)]
            self.b.part(f'U{k}', *self._at(), pads)
        return self

    def two(self, ref, far='GND', n=1):
        """N two-pad parts REF from the net to FAR"""
        for _ in range(n):
            self.b.part(f'{ref}{len(self.b.parts) + 1}', *self._at(), [(0, 0, self.name, None, 'passive'), (1, 0, far, None, 'passive')])
        return self


def roles(b, tmp):
    return {n: r for n, (r, _why) in list_nets.net_roles(b.parse(tmp)).items()}


def t_declared(tmp):
    print('1. by name, by its pins, a reference, a pair')
    b = B()
    Net(b, '+3V3').pin(n=3)
    Net(b, 'GND').pin(n=3)
    Net(b, 'CORE').pin(typ='power_in', n=2).pin()
    Net(b, 'TAP').pin(typ='power_in', pins=3)
    Net(b, 'HALF').pin(typ='power_in', n=2).two('R').two('R', '+3V3')
    Net(b, '+3V3').two('C')
    for leg in ('TX_P', 'TX_N'):
        Net(b, leg).pin(typ='power_in', n=2)
    got = roles(b, tmp)
    expect((got.get('+3V3'), got.get('GND')) == ('supply', 'ground'), f"by name ({got.get('+3V3')}, {got.get('GND')})")
    expect(got.get('CORE') == 'supply' and 'TAP' not in got, 'power pins on two parts, not three on one')
    expect(got.get('HALF') == 'reference', f"fed by a divider: a reference, whatever its pins are typed ({got.get('HALF')})")
    expect(not {'TX_P', 'TX_N'} & set(got), 'no leg of a pair')


def t_parts(tmp):
    print('2. by its parts')
    b = B()
    Net(b, 'RESET').two('C').pin(n=5)
    Net(b, 'PIN').two('C').pin(typ='power_in').pin(n=4)
    Net(b, 'FN').two('C').pin(fn='VDDA').pin(n=4)
    Net(b, 'FIVE').two('C').pin(fn='VDDA').pin(n=3)
    Net(b, 'NONE').pin(fn='VDDA').pin(n=5)
    Net(b, 'CAPS').two('C', n=4).pin(typ='input', n=2)
    Net(b, 'TWO').two('C', n=2).pin(n=4)
    Net(b, 'DRIVEN').two('C', n=2).pin(typ='output').pin(typ='input', n=3)
    Net(b, 'BEAD').two('C').two('FB', '+5V').pin(typ='input', n=4)
    Net(b, 'SHUNT').two('C').two('L').pin(typ='input', n=4)
    Net(b, 'CORE_EN').two('C').pin(typ='power_in').pin(n=4)
    Net(b, 'Net-(U1-EN)').two('C').pin(typ='power_in').pin(n=4)
    for pin in ('VIN+', 'VINA-', 'INP', 'VIN', 'VDD'):
        Net(b, f'Net-(U3-{pin})').two('C', 'S1').two('R', 'S2').pin(fn=pin, typ='input')
    got = roles(b, tmp)
    is_ = lambda *names: all(got.get(n) == 'supply' for n in names)
    none = lambda *names: not set(names) & set(got)
    expect(none('RESET'), 'a capacitor to ground alone: none')
    expect(is_('PIN', 'FN', 'FIVE'), 'with a supply pin, by its type or by its function: a supply, on five pads too')
    expect(none('NONE'), 'not without a capacitor')
    expect(is_('CAPS', 'TWO') and none('DRIVEN'), 'four capacitors; two where no pin is a signal\'s')
    expect(is_('BEAD') and none('SHUNT'), 'behind a bead, not with a coil to ground')
    expect(none('CORE_EN') and is_('Net-(U1-EN)'), 'a given name that says enable is refused, a name made of a pin is not')
    expect(none('Net-(U3-VIN+)', 'Net-(U3-VINA-)', 'Net-(U3-INP)') and is_('Net-(U3-VIN)', 'Net-(U3-VDD)'),
           "a name made of a measuring input's pin says nothing, one made of a supply's pin does")


def t_pads(tmp):
    print('3. the pads of a pour')
    for inner, want in ((2, set()), (4, {'TEN'}), (6, {'TEN', 'SHELL'})):
        b = B(inner=inner)
        Net(b, 'TEN').two('C').pin(n=9)
        Net(b, 'NINE').two('C').pin(n=8)
        Net(b, 'SHELL').two('C').pin(pins=3).pin(n=2)
        got = {n for n in ('TEN', 'NINE', 'SHELL') if roles(b, tmp).get(n) == 'supply'}
        expect(got == want, f'{inner + 2} layers: {sorted(got)}')


def t_one_answer(tmp):
    print('4. one answer')
    b = B(inner=4)
    Net(b, 'GND').pin(n=6)
    Net(b, '+3V3').two('C', n=2).pin(n=4)
    Net(b, 'CORE').two('C', n=4).pin(typ='power_out').pin(typ='power_in', pins=9)
    Net(b, 'HALF').pin(typ='power_in', n=2).two('R').two('R', '+3V3').two('C', n=8)
    Net(b, 'FEED').two('C', n=4).pin(typ='input', n=16)
    pcb = b.parse(tmp)
    supplies = {n for n, (r, _w) in list_nets.net_roles(pcb).items() if r == 'supply'}
    expect(supplies == {'+3V3', 'CORE', 'FEED'}, f'the function: {sorted(supplies)}')
    with contextlib.redirect_stdout(io.StringIO()):
        a = autoroute.analyze(os.path.join(tmp, 'b.kicad_pcb'))
    expect(set(a['power_nets']) == supplies | {'GND'} == {n for n in a['power_widths']}, f"the plan: {sorted(a['power_nets'])}")
    expect(set(a['supplies']) == supplies and 'power pins on 2 parts' in a['supplies']['CORE'], 'and what tells each')
    expect([n for n, _l in a['planes']] == ['GND', 'CORE'], f"poured before the routing: a rail the file declares, not the larger one its parts tell ({a['planes']})")
    ids = {pcb.nets[i].name for i in list_nets.power_net_evidence(pcb)}
    expect(ids == supplies | {'GND'}, f'power_net_evidence: {sorted(ids)}')
    poured, said = poured_supplies.poured_supplies(pcb, 6, 0.1, 0.1)
    expect(set(poured) | set(said['flat']) == {'CORE', 'FEED'} and list(said['references']) == ['HALF'],
           f"the supplies' step, from ten pads on: {poured}, {said['flat']}, {said['references']}")


def t_last_lines(tmp):
    print('5. the last lines')
    b = B()
    Net(b, 'GND').pin(n=3)
    far = {}
    for name, w in (('THIN', 0.1), ('WIDE', 0.3), ('POURED', 0.1), ('+5V', 0.1), ('NECK', 0.1), ('SMALL', 0.1)):
        net = Net(b, name)
        if name in ('+5V', 'SMALL'):
            net.pin(typ='power_in', n=2).pin()
        else:
            net.two('C', n=4).pin(n=2)
        far[name] = w
    pcb = b.parse(tmp)
    copper = []
    for name, w in far.items():
        p = next(n for n in pcb.nets.values() if n.name == name).pads
        mm = 2.0 if name == 'NECK' else 9.0
        copper.append(f'(segment (start {p[0].global_x} {p[0].global_y}) (end {p[0].global_x} {p[0].global_y + mm}) (width {w}) (layer "F.Cu") (net {p[0].net_id}))')
        if name == 'POURED':
            copper.append(f'(zone (net {p[0].net_id}) (net_name "{name}") (layer "In1.Cu") (hatch edge 0.5) (connect_pads (clearance 0.1)) (min_thickness 0.1) '
                          f'(fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts (xy 1 1) (xy 99 1) (xy 99 99) (xy 1 99))))')
    path = os.path.join(tmp, 'end.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text().rstrip()[:-1] + '\n' + '\n'.join(copper) + ')')
    with contextlib.redirect_stdout(io.StringIO()):
        said = thin_supplies(parse_kicad_pcb(path), lambda _n: 0.3, path)
    expect(list(said) == ['+5V', 'SMALL', 'THIN'], f'{said}')
    places = {n: r.pop('places') for n, r in said.items()}
    expect(said['THIN'] == dict(asked_mm=0.3, under_mm=9.0, length_mm=9.0, narrowest_mm=0.1), 'with its millimetres')
    expect([(p['mm'], p['narrowest_mm'], p['layers'], len(p['pads'])) for p in places['THIN']] == [(9.0, 0.1, ['F.Cu'], 1)],
           f"and the place: {places['THIN']}")
    with contextlib.redirect_stdout(io.StringIO()):
        end = autoroute.of_the_shipped(path, dict(grid=0.1, power_widths={'THIN': 0.1}), path)
    expect(list(end['thin_supplies']) == ['+5V', 'SMALL'], 'against the width the plan asks of each')


def t_unnamed_ground(tmp):
    print('6. a ground no net is named')

    def board(*extra):
        b = B()
        Net(b, 'Earth').pin('GND').pin('EPAD_GND', pins=2).pin('AVSS')
        Net(b, 'Cell-').pin('VSS', n=2)
        Net(b, 'CORE').two('C', 'Earth', n=4).pin(n=2)
        for name, n in extra:
            Net(b, name).pin(n=n)
        return b
    pcb = board(('unconnected-(U1-GND-Pad3)', 2), ('Net-(X1-GND-Pad40)', 1)).parse(tmp)
    got = list_nets.net_roles(pcb)
    expect({n for n, (r, _w) in got.items() if r == 'ground'} == {'Earth'} and '3 parts' in got['Earth'][1],
           f"the net the ground pins of the most parts stand on ({got.get('Earth')})")
    expect(got.get('CORE', ('',))[0] == 'supply', 'a capacitor to it is one to ground')
    with contextlib.redirect_stdout(io.StringIO()):
        a = autoroute.analyze(os.path.join(tmp, 'b.kicad_pcb'))
    expect(a['grounds'] == ['Earth'] and {n for n, _l in a['planes']} == {'Earth'}, f"the plan pours it ({a['planes']})")
    got = roles(board(('AGND', 2)), tmp)
    expect(got.get('AGND') == 'ground' and 'Earth' not in got, 'not where a net is named one')
    b = B()
    Net(b, 'Earth').pin('GND', pins=3).pin(n=4)
    expect(list_nets.board_grounds(b.parse(tmp)) == {}, 'nor by the pins of one part')
    for inner, want in ((0, ([['-BATT', 'B.Cu']], ['-BATT'])), (2, ([], ['-BATT']))):
        b = B(inner=inner)
        Net(b, '-BATT').pin('GND', n=2).pin(n=2)
        Net(b, '+3V3').pin(typ='power_in', n=3)
        b.parse(tmp)
        with contextlib.redirect_stdout(io.StringIO()):
            a = autoroute.analyze(os.path.join(tmp, 'b.kicad_pcb'))
        expect(([[n, l] for n, l in a['planes'] if n == '-BATT'], [n for n in a['power_nets'] if n == '-BATT']) == want,
               f"{inner + 2} layers, a name that begins with a dash: poured where it is the one name passed, wide in any case ({a['planes']})")


def t_name_of_a_place(tmp):
    print('7. a name that looks like the place of the board')
    tool, board = os.path.join(tmp, 'tool.py'), os.path.join(tmp, 'b.kicad_pcb')
    with open(tool, 'w', encoding='utf-8') as f:
        f.write('import shutil, sys\nshutil.copy(sys.argv[1], sys.argv[2])\nprint(sys.argv[3:])\n')
    B().parse(tmp)
    ch = autoroute.Chain(board, tmp)
    autoroute.TOOLS['probe'] = tool
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            out, _, _ = ch.run('probe', ['{IN}', '{OUT}', '/Boost/V_{IN}', '/Boost/V_{OUT}'], 'probe')
    finally:
        del autoroute.TOOLS['probe']
    said = open(os.path.join(tmp, ch.steps[-1]['log']), encoding='utf-8').read()
    expect(out and said.strip() == "['/Boost/V_{IN}', '/Boost/V_{OUT}']", said.strip())


def t_kept(tmp):
    print('8. kept on the board')
    b = B()
    Net(b, 'GND').pin('GND', 'power_in', n=2)
    Net(b, 'CORE').pin(typ='power_in').pin()
    Net(b, 'FRONT').pin().pin('IO').two('C')
    pcb, path, read = b.parse(tmp), os.path.join(tmp, 'b.kicad_pcb'), []
    really = list_nets._net_roles
    list_nets._net_roles = lambda *a: read.append(1) or really(*a)
    try:
        def anew():
            """the answer without the kept one, its lines in front of a supply, and whether the kept one was read anew for it"""
            n, signs, fresh = len(read), list_nets.NetSigns(pcb), list_nets.NetSigns(pcb)
            got = list_nets.net_roles(pcb, signs)
            legs = {x for pair in list_nets.find_differential_pairs(pcb) for x in pair}
            told = really(pcb, fresh, legs)
            return got == told and vars(signs) == vars(fresh), len(read) > n, got
        same, new, first = anew()
        expect(same and new and 'CORE' not in first, f'told of the board ({first})')
        first['CORE'] = ('supply', 'a caller says so')
        pcb.segments.append(None)
        same, new, got = anew()
        expect(same and not new and 'CORE' not in got, 'given again, with a track more, whatever a caller did with the last')
        pad = next(p for p in pcb.nets[next(i for i, n in pcb.nets.items() if n.name == 'CORE')].pads if p.pintype == 'passive' and p.component_ref[0] == 'U')
        pad.pintype = 'power_in'
        same, new, got = anew()
        expect(same and new and got.get('CORE', ('',))[0] == 'supply', f"a pin's type: read anew ({got.get('CORE')})")
        front = next(n for n in pcb.nets.values() if n.name == 'FRONT')
        front.name = '+5V'
        same, new, got = anew()
        expect(same and new and got.get('+5V', ('',))[0] == 'supply', "a net's name")
        front.name = 'FRONT'
        next(f for r, f in pcb.footprints.items() if r[0] == 'C').value = 'another'
        same, new, got = anew()
        expect(same and new and 'FRONT' not in got, "a part's value")
        with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
            f.write('{"net_settings": {"classes": [{"name": "Default"}, {"name": "RF50"}], "netclass_patterns": [{"netclass": "RF50", "pattern": "FRONT"}]}}')
        expect(anew()[:2] == (True, True), 'a class of radio lines in the project')
        with contextlib.redirect_stdout(io.StringIO()):
            circuit_record.save_circuit(path, {'supply_line': [{'nets': ['FRONT'], 'why': 'it feeds a card'}]}, by='test')
        same, new, got = anew()
        expect(same and new and got.get('FRONT') == ('supply', 'it feeds a card'), f"what is put on record in the file ({got.get('FRONT')})")
        pcb.live_records_provider = lambda: {'circuit': {'supply_line': {'none': 'nothing in front', 'by': 'test'}}}
        same, new, got = anew()
        expect(same and new and 'FRONT' not in got, 'and on the board open in KiCad')
        expect(anew()[:2] == (True, False), 'and then given again')
    finally:
        list_nets._net_roles = really


def main():
    with tempfile.TemporaryDirectory(prefix='net_roles_') as tmp:
        t_declared(tmp)
        t_parts(tmp)
        t_pads(tmp)
        t_one_answer(tmp)
        t_last_lines(tmp)
        t_unnamed_ground(tmp)
        t_name_of_a_place(tmp)
        t_kept(tmp)
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
