#!/usr/bin/env python3
"""The small supplies no name tells (small_supplies, asked by list_nets.net_roles): the nets a supply's current runs
through, by what stands on them.

  python3 tests/test_small_supplies.py

1. net by net on one board, what is a supply and what is none (ROWS): what brings the current -- a bead, a fuse, a
   transistor, a link of 0 ohms, a battery, the chip itself --, a resistor that does not, a resistor that leads out, one
   whose value cannot be read; what takes it -- a chip's pin by type or function -- and what does not, whatever the file
   types it: a gate's input, a sense line, an enable, a reference, a ground's pin, a converter's node before its coil; and
   what a name may add where the pins have no functions;
2. each is a power net of the autorouter's plan, at the width of a power track, and the plan says what told it; none of
   the others is one;
3. a board without them has the power nets it had;
4. a part's value in ohms, as boards write it.
"""
import contextlib
import io
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
import autoroute as AP                                                  # noqa: E402
from small_supplies import ohms                                         # noqa: E402
from test_switch_patches import buck, part, two                         # noqa: E402

FAILS, COUNT = [], {}


def ok(what, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(what)


def ref(kind):
    COUNT[kind] = COUNT.get(kind, 100) + 1
    return f'{kind}{COUNT[kind]}'


def chip(*pins, kind='U'):
    """a part of PINS, each (net, function) or (net, function, type), and a ground's, one on a net of its own, some on none"""
    name = ref(kind)
    pins = [*pins, ('GND', 'GND', 'power_in'), (f'{name}_IO', 'IO1', 'bidirectional'), *[('', 'NC', 'no_connect')] * 3]
    text = part(name, 'Package_SO:synth', 'synth', 20, 15, [
        (str(k + 1), p[0], f'{p[1]}|{p[2] if len(p) > 2 else "passive"}', k % 4, k // 4, 0.5, 0.5) for k, p in enumerate(pins)])
    return re.sub(r'\(pinfunction "([^"|]*)\|([a-z_]*)"\)', lambda m: (f'(pinfunction "{m[1]}") ' if m[1] else '') + (
        f'(pintype "{m[2]}")' if m[2] else ''), text)


def cap(net, to='GND'):
    return two(ref('C'), 'Capacitor_SMD:C_0603', '1u', 20, 15, net, to)


def res(net, to, value):
    return two(ref('R'), 'Resistor_SMD:R_0603', value, 20, 15, net, to)


def bridge(kind, net, to, value='synth'):
    return two(ref(kind), 'synth:synth', value, 20, 15, net, to)


def fet(gate, source, drain):
    return part(ref('Q'), 'Package_TO_SOT_SMD:SOT-23', 'synth', 20, 15, [
        ('1', gate, 'G', 0, 0, 0.5, 0.5), ('2', source, 'S', 1, 0, 0.5, 0.5), ('3', drain, 'D', 2, 0, 0.5, 0.5)])


def rows():
    """[(net, whether it is a supply, what stands on it, its parts)]; +3V3, held by a capacitor, feeds what is fed"""
    vdd = lambda net, *more: chip((net, 'VDDA', 'power_in'), *more)     # noqa: E731
    return [
        ('BEAD', True, "a chip's pin behind a bead", vdd('BEAD') + cap('BEAD') + bridge('FB', '+3V3', 'BEAD', '600R')),
        ('LINK', True, 'the same behind 0 ohms', vdd('LINK') + cap('LINK') + res('+3V3', 'LINK', 'R_0R_0603')),
        ('FILTER', False, 'the same behind 100 ohms', vdd('FILTER') + cap('FILTER') + res('+3V3', 'FILTER', '100')),
        ('FEW', False, 'the same behind 4.7', vdd('FEW') + cap('FEW') + res('+3V3', 'FEW', '4R7')),
        ('UNREAD', False, 'the same behind a resistor of no value', vdd('UNREAD') + cap('UNREAD') + res('+3V3', 'UNREAD', 'R')),
        ('PULLS', True, 'a pin, a capacitor, and a resistor that leads out to a signal', vdd('PULLS') + cap('PULLS') + res('PULLS', 'SDA', '4k7')
         + chip(('SDA', 'SDA', 'bidirectional'))),
        ('SENSED', False, 'a pin typed as power, a capacitor, a resistor to ground', chip(('SENSED', 'IPROPI', 'power_in')) + cap('SENSED') + res('SENSED', 'GND', '560R')),
        ('CORE', True, "a chip's own supply", chip(('CORE', 'VREG_VOUT', 'power_out'), ('CORE', 'DVDD', 'power_in'), ('CORE', 'DVDD')) + cap('CORE')),
        ('INPUT', False, 'a gate\'s input typed as power, with nothing to bring it any', chip(('INPUT', '2A', 'power_in')) + chip(('INPUT', 'PWML0', 'input'))
         + two(ref('TP'), 'TestPoint:synth', 'TP', 20, 15, 'INPUT', 'INPUT')),
        ('FUSED', True, 'two capacitors, a fuse, a transistor', cap('FUSED') + cap('FUSED') + bridge('F', 'JACK', 'FUSED') + fet('ON', 'FUSED', 'SWITCHED')),
        ('CELL', True, 'a battery and a pin for one', bridge('BT', 'CELL', 'GND') + chip(('CELL', 'VBAT', 'power_in')) + bridge('D', 'CELL', '+3V3')),
        ('RESET_IN', False, 'two capacitors, a transistor, a pull-up: a reset', cap('RESET_IN') + cap('RESET_IN') + fet('RTS', 'DTR', 'RESET_IN')
         + chip(('RESET_IN', 'NRST', 'input')) + res('+3V3', 'RESET_IN', '10k')),
        ('ENCODER', False, 'two capacitors, a connector, a pin for signals, a pull-up', cap('ENCODER') + cap('ENCODER') + chip(('ENCODER', 'GPIO21', 'bidirectional'))
         + bridge('J', 'ENCODER', 'SDA') + res('+3V3', 'ENCODER', '10k')),
        ('DRIVES', False, "a gate's drive, typed as power", chip(('DRIVES', 'GATE', 'power_out')) + fet('DRIVES', 'X1', 'X2') + fet('DRIVES', 'X1', 'X3')),
        ('DETECT', False, "a socket's ground pin that finds what is plugged", chip(('DETECT', 'GND', 'power_in'), ('DETECT', 'GND', 'power_in'), kind='P')
         + bridge('D', 'DETECT', 'LIT', 'Green')),
        ('SHUTS', False, "a regulator's shutdown on a signal's pins", chip(('SHUTS', '~{SHDN}', 'input'), ('OUT5', 'VOUT', 'power_out')) + cap('OUT5')
         + chip(('SHUTS', 'D5', 'bidirectional'), ('SHUTS', 'D6', 'bidirectional'))),
        ('PRECISE', False, "a reference's output on a converter's reference pin", chip(('PRECISE', 'OUT', 'power_out')) + chip(('PRECISE', 'REFIN', 'input')) + cap('PRECISE') + cap('PRECISE')),
        ('V_BAT_DIV', False, "a sense line behind a divider, with a supply's name", res('PACK', 'V_BAT_DIV', '100k') + res('V_BAT_DIV', 'GND', '47k') + cap('V_BAT_DIV') + cap('V_BAT_DIV')
         + chip(('V_BAT_DIV', 'AIN3', 'input')) + cap('PACK')),
        ('V_BAT_ADC', False, 'the same behind one resistor', res('+3V3', 'V_BAT_ADC', '100k') + cap('V_BAT_ADC') + cap('V_BAT_ADC') + chip(('V_BAT_ADC', 'AIN2', 'input'))),
        ('V2P5_B', True, 'two capacitors, a name, and a resistor that leads out to a tap', chip(('V2P5_B', '', ''), ('V2P5_B', '', '')) + cap('V2P5_B') + cap('V2P5_B')
         + res('V2P5_B', 'TAP', '105k') + cap('TAP')),
        ('V1P8_A', True, 'pins of no function, two capacitors, a name', chip(('V1P8_A', '', ''), ('V1P8_A', '', '')) + cap('V1P8_A') + cap('V1P8_A')),
        ('NODE', False, 'the same without the name', chip(('NODE', '', ''), ('NODE', '', '')) + cap('NODE') + cap('NODE')),
        ('V_ONLY', False, 'nothing but a name', res('V_ONLY', 'SDA', '10k') + res('V_ONLY', 'LIT', '10k') + chip(('V_ONLY', 'AIN4', 'input'))),
        ('SWINGS', False, 'the node between a converter and its coil, typed as power', chip(('SWINGS', 'SW1', 'power_out'), ('SWINGS', 'SW1', 'power_out'), ('+3V3', 'VIN', 'power_in'))
         + two(ref('L'), 'Inductor_SMD:L_1210', '2.2uH', 20, 15, 'SWINGS', 'COILED', 1.6, 3.0)),
        ('COILED', True, 'behind that coil', vdd('COILED') + cap('COILED')),
        ('PAIR', False, 'a pin and a capacitor: two pads', vdd('PAIR') + cap('PAIR'))]


def main():
    table = rows()
    more = ''.join(r[3] for r in table) + cap('+3V3') + chip(('+3V3', 'VDD', 'power_in'))
    plan = {}
    with tempfile.TemporaryDirectory(prefix='supplies_') as td:
        for name, kw in (('with', dict(more=more)), ('without', {})):
            path = os.path.join(td, name + '.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(buck(**kw))
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                plan[name] = AP.analyze(path)
    a, b = plan['with'], plan['without']
    for net, yes, what, _p in table:
        ok(f"1. {net}: {what}{'' if yes else ': none'}", (net in a['supplies']) == yes, a['supplies'].get(net, ''))
    supplies = {n for n, yes, _w, _p in table if yes}
    ok('2. the power nets of the plan: these, and those it had', {*a['power_nets']} == {*b['power_nets'], '+3V3', *supplies}
       and 'SWINGS' in a['switch_nodes'], f"{ {*a['power_nets']} ^ {*b['power_nets'], '+3V3', *supplies} } {a['switch_nodes']}")
    ok('2. at the width of a power track', {a['power_widths'][n] for n in supplies} == {AP.RAIL_WIDTH}, str(a['power_widths']))
    ok('2. the plan says what told it', re.fullmatch(r'through FB\d+ to a supply pin of U\d+', a['supplies']['BEAD'])
       and re.fullmatch(r'held by a capacitor to a supply pin of U\d+', a['supplies']['PULLS'])
       and re.fullmatch(r'through F\d+, Q\d+, 2 capacitors to ground', a['supplies']['FUSED']), str({n: a['supplies'][n] for n in supplies}))
    ok('3. none where there is none', not any('supply pin of' in w for w in b['supplies'].values()), str(b['supplies']))
    values = {'10k': 1e4, '4k7': 4700, '2.2K': 2200, '0R': 0, '0R1': 0.1, 'R010': 0.01, '100': 100, '3.74': 3.74, '1M/1%': 1e6, '100 0.1%': 100,
              'R_0R_22.4A_0603': 0, 'R_200k_0402': 2e5, '33Ω': 33, '294 kΩ*': 294e3, '10,5 kOm': 10500, '330 Ohm': 330, '5m': 0.005,
              '49.9': 49.9, '0402': None, 'R': None, 'DNP': None, '~': None, '': None, None: None}
    bad = {v: ohms(v) for v, x in values.items() if (ohms(v) is None) != (x is None) or x is not None and abs(ohms(v) - x) > 1e-9 * max(x, 1)}
    ok('4. a value in ohms', not bad, str(bad))
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
