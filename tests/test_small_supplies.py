#!/usr/bin/env python3
"""The small supplies no name tells (small_supplies, asked by list_nets.net_roles): the nets a supply's current runs
through, by what stands on them.

  python3 tests/test_small_supplies.py

1. net by net on one board, what is a supply and what is none (ROWS): what brings the current -- a bead, a fuse, a
   transistor, a link of 0 ohms, a battery, the chip itself --, a resistor that does not, a resistor that leads out, one
   whose value cannot be read; what takes it -- a chip's pin by type or function -- and what does not, whatever the file
   types it: a gate's input, a sense line, an enable, a reference, a ground's pin, a converter's node before its coil; and
   what a name may add where the pins have no functions;
   and THE LINE IN FRONT OF A SUPPLY, from two pads on, by the next part in series: a terminal behind its fuse, the terminal
   before that behind a jumper, a solar cell's behind a diode; but no option's strap, push button, LED, keyboard's row. One
   that has a terminal and a signal's pin is named as not sure;
   and what ONE PART OR THE NAME gives away: a battery's pole, a socket's supply pin, a large capacitor behind a terminal, a
   voltage at the head of a name (at its end it is the level of a signal);
   and THE OUTPUTS OF POWER STAGES, which are no supplies: a half bridge, of two parts or of one, a transistor to ground before a plug, a relay's
   contact, a sense resistor, a plug whose lines are one chip's outputs, a driver's pin into a coil and what is behind it; but
   no line with a gate or a signal's pin on it, and none that a small capacitor couples on;
2. each is a power net of the autorouter's plan, a rail at the width of a power track, a line between two parts and a load's
   half as wide as its pads, and the plan says what told it; none of the others is one;
3. a board without them has the power nets it had;
4. a part's value in ohms, and in farads, as boards write it;
5. WHAT AN AGENT PUT ON RECORD GOES FIRST: the lines in front of a supply and the outputs are those of the board's record and
   no others, none where it says none, those of the circuit where it says it could not be told; a part recorded as a shunt
   is in series with nothing.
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
from kicad_parser import parse_kicad_pcb                                # noqa: E402
from list_nets import NetSigns, net_roles                               # noqa: E402
from circuit_record import save_circuit                                 # noqa: E402
from protected_nets import persist_power_analysis                       # noqa: E402
from small_supplies import farads, ohms                                 # noqa: E402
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


def cap(net, to='GND', value='1u'):
    return two(ref('C'), 'Capacitor_SMD:C_0603', value, 20, 15, net, to)


def res(net, to, value):
    return two(ref('R'), 'Resistor_SMD:R_0603', value, 20, 15, net, to)


def bridge(kind, net, to, value='synth'):
    return two(ref(kind), 'synth:synth', value, 20, 15, net, to)


def fet(gate, source, drain):
    return part(ref('Q'), 'Package_TO_SOT_SMD:SOT-23', 'synth', 20, 15, [
        ('1', gate, 'G', 0, 0, 0.5, 0.5), ('2', source, 'S', 1, 0, 0.5, 0.5), ('3', drain, 'D', 2, 0, 0.5, 0.5)])


def rectifier(value, plus, minus, one, two_, names=('', '', '', '')):
    return part(ref('D'), 'Package_SO:synth', value, 20, 15, [(str(k + 1), net, name, k % 2, k // 2, 0.5, 0.5) for k, (net, name) in enumerate(zip((plus, minus, one, two_), names))])


def rows():
    """[(net, whether it is a supply or an 'output', what stands on it, its parts)]; +3V3, held by a capacitor, feeds what is fed"""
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
        ('TANK', True, 'behind a coil, the VIN of a regulator typed as an input', chip(('TANK', 'VIN', 'input'), ('VREGD', 'VOUT', 'power_out'), ('TANK', 'SHDN', 'input'))
         + cap('TANK') + bridge('L', '+3V3', 'TANK', '10u')),
        ('MAINS1', True, 'the alternating side of a rectifier in front of a supply, told by its value', rectifier('MB10S', '+3V3', 'GND', 'MAINS1', 'MAINS2')
         + bridge('J', 'MAINS1', 'MAINS2')),
        ('MAINS2', True, 'and the other wire of the two', ''),
        ('RIPPLE', True, 'what a rectifier with a pin + feeds', rectifier('synth', 'RIPPLE', 'GND', 'WIND1', 'WIND2', '+-~~') + cap('RIPPLE')
         + chip(('RIPPLE', '', ''))),
        ('LINES1', False, 'the lines at a protection diode of four nets', rectifier('USBLC6', '+3V3', 'GND', 'LINES1', 'LINES2') + cap('LINES1', 'LINES2', '10n')),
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
        ('PAIR', False, 'a pin and a capacitor: two pads', vdd('PAIR') + cap('PAIR')),
        ('FRONT', True, 'a terminal and a fuse, two pads', bridge('J', 'FRONT', 'GND') + bridge('F', 'FRONT', '+3V3')),
        ('OUTSIDE', True, 'a terminal and a jumper to a line of that kind', bridge('J', 'OUTSIDE', 'GND') + bridge('JP', 'OUTSIDE', 'INSIDE')),
        ('INSIDE', True, 'that line, a jumper on the one side and a fuse on the other', bridge('F', 'INSIDE', '+3V3')),
        ('SUNNY', True, 'a terminal and a diode', bridge('J', 'SUNNY', 'GND') + bridge('D', 'SUNNY', '+3V3')),
        ('SWITCHED_IN', True, 'a battery and a switch', bridge('BT', 'SWITCHED_IN', 'GND') + bridge('SW', 'SWITCHED_IN', '+3V3')),
        ('GUARDED', True, "a terminal and a transistor's channel", bridge('J', 'GUARDED', 'GND') + fet('GND', '+3V3', 'GUARDED')),
        ('METERED', True, "a terminal and a current sensor, by its pins", bridge('J', 'METERED', 'GND')
         + chip(*[('METERED', 'IP+', 'passive')] * 2, *[('+3V3', 'IP-', 'passive')] * 2)),
        ('GAUGED', True, 'the same by IN+ and IN-, two pads each', bridge('J', 'GAUGED', 'GND')
         + chip(*[('GAUGED', 'IN+', 'input')] * 2, *[('+3V3', 'IN-', 'input')] * 2)),
        ('AMPLIFIED', False, "an amplifier's pins of those names", bridge('J', 'AMPLIFIED', 'GND') + chip(('AMPLIFIED', 'IN+', 'input'), ('+3V3', 'IN-', 'input'))),
        ('CHOSEN', True, 'three ways to three supplies and nothing else', bridge('D', 'CHOSEN', '+3V3') + bridge('D', 'CHOSEN', 'V1P8_A') + bridge('SW', 'CHOSEN', 'CORE')),
        ('POSTED', True, 'a terminal by the reference X, and a jumper', bridge('X', 'POSTED', 'GND') + bridge('JP', 'POSTED', '+3V3')),
        ('OPTION', False, 'a terminal behind 0 ohms', bridge('J', 'OPTION', 'GND') + res('+3V3', 'OPTION', '0R')),
        ('SENSE1_P', True, 'behind 0.01 ohm over which a chip reads the current, with a name of a signal', bridge('L', 'CHOPPED', 'SENSE1_P', '10u') + res('SENSE1_P', '+3V3', 'R010')
         + chip(('SENSE1_P', 'IN+', 'input'), ('+3V3', 'IN-', 'input'))),
        ('UNLOADED', False, "the same with nothing on it but the chip's pin", res('UNLOADED', '+3V3', 'R010') + chip(('UNLOADED', 'IN+', 'input'), ('+3V3', 'IN-', 'input'))),
        ('STRAP', False, "an option's strap", bridge('JP', 'STRAP', '+3V3') + chip(('STRAP', 'CFG0', 'input'))),
        ('BUTTON', False, 'a push button on a connector', bridge('SW', 'BUTTON', '+3V3') + bridge('J', 'BUTTON', 'SDA')),
        ('LAMP', False, 'a diode behind a resistor', bridge('D', 'LAMP', '+3V3') + res('LAMP', 'LIT', '330')),
        ('ROW', False, "a keyboard's row", bridge('J', 'ROW', 'SDA') + ''.join(bridge('D', 'ROW', to) for to in ('+3V3', 'SDA', 'LIT'))),
        ('EITHER', False, "a terminal, a diode and a signal's pin", bridge('J', 'EITHER', 'GND') + bridge('D', 'EITHER', '+3V3')
         + chip(('EITHER', 'GPIO4', 'bidirectional'))),
        # one part, or the name
        ('POLE', True, 'the pole of a battery that has no ground at its other end', bridge('BT', 'POLE', 'LOWER') + chip(('POLE', '', ''))),
        ('LOWER', True, 'and that other end, a second battery on it', bridge('BT', 'LOWER', 'GND')),
        ('SOCKET', True, "a socket's supply pin and a chip's that says nothing", chip(('SOCKET', 'VBUS', 'passive'), kind='J') + chip(('SOCKET', '', ''))),
        ('HELD', True, 'a terminal and 10 uF to ground', bridge('J', 'HELD', 'GND') + cap('HELD', value='10uF/25V') + chip(('HELD', '', ''))),
        ('DEBOUNCED', False, 'the same with 100 nF', bridge('J', 'DEBOUNCED', 'GND') + cap('DEBOUNCED', value='100nF') + chip(('DEBOUNCED', '', ''))),
        ('5V0_SYS', True, 'a voltage at the head of its name', bridge('J', '5V0_SYS', 'GND') + bridge('J', '5V0_SYS', 'GND')),
        ('24VAC_IN', True, 'an alternating one', bridge('J', '24VAC_IN', 'GND') + bridge('J', '24VAC_IN', 'GND')),
        ('A15_5V', False, 'a voltage at its end', chip(('A15_5V', 'B7', 'bidirectional')) + bridge('J', 'A15_5V', 'GND')),
        ('12V_MODE', False, 'a voltage and a word for a signal', chip(('12V_MODE', '', '')) + bridge('J', '12V_MODE', 'GND')),
        ('1V0_GOOD', False, 'the word that it stands', chip(('1V0_GOOD', '', '')) + bridge('J', '1V0_GOOD', 'GND')),
        ('V_EXT', True, 'its whole name, between two parts', bridge('J', 'V_EXT', 'GND') + chip(('V_EXT', '', ''))),
        ('V_OUT', False, 'that name on a pin that drives it', bridge('J', 'V_OUT', 'GND') + chip(('V_OUT', 'IO3', 'output'))),
        ('WIRED', True, 'a terminal, and a plug of two lines to a supply: a switch on wires', bridge('J', 'WIRED', 'GND') + bridge('J', 'WIRED', '+3V3')),
        # outputs of power stages
        ('PHASE', 'output', "a half bridge, a plug and the driver's own pin", fet('HI', 'PHASE', '+3V3') + fet('LO', 'GND', 'PHASE') + bridge('J', 'PHASE', 'GND')
         + chip(('PHASE', 'VS', 'passive'))),
        ('PHASE_2', 'output', 'a half bridge to ground over a shunt', fet('HI', 'PHASE_2', '+3V3') + fet('LO', 'ISENSE', 'PHASE_2') + bridge('J', 'PHASE_2', 'GND')
         + chip(('PHASE_2', 'SH', 'input'))),
        ('PHASE_3', 'output', "both transistors of a half bridge in one case, a plug and the driver's own pin", part(ref('Q'), 'Package_SO:SOIC-8', 'synth', 20, 15, [
            (str(k + 1), n, f, k % 4, k // 4, 0.5, 0.5) for k, (n, f) in enumerate((('PHASE_3', 'S1'), ('HI', 'G1'), ('GND', 'S2'), ('LO', 'G2'), ('PHASE_3', 'D2'), ('+3V3', 'D1')))])
         + bridge('J', 'PHASE_3', 'GND') + chip(('PHASE_3', 'SH', 'input'))),
        ('PHASE_4', 'output', 'a power block, which the library draws as a chip', part(ref('U'), 'synth:VSON_CLIP', 'synth', 20, 15, [
            (str(k + 1), n, f, k % 4, k // 4, 0.5, 0.5) for k, (n, f) in enumerate((('HI', 'T_{G}'), ('+3V3', 'V_{IN}'), ('GND', 'P_{GND}'), ('LO', 'B_{G}'), ('PHASE_4', 'T_{GR}')))])
         + bridge('J', 'PHASE_4', 'GND') + chip(('PHASE_4', 'SH', 'input'))),
        ('PHASE_5', False, "a chip with gates' pins and more beside them: no block", chip(('PHASE_5', 'SH', 'passive'), ('HI', 'GH', 'output'), ('LO', 'GL', 'output'), ('+3V3', 'VIN', 'power_in'))
         + bridge('J', 'PHASE_5', 'GND') + chip(('PHASE_5', 'SENSE', 'input'))),
        ('SINKS', 'output', 'a plug and a transistor to ground', bridge('J', 'SINKS', '+3V3') + fet('LO', 'GND', 'SINKS')),
        ('GUARDS', False, 'a plug, and two protection diodes in one case to ground', bridge('J', 'GUARDS', 'SDA') + part(ref('D'), 'Package_TO_SOT_SMD:SOT-23', 'synth', 20, 15, [
            ('1', 'GUARDS', 'C1', 0, 0, 0.5, 0.5), ('2', 'SDA', 'C2', 1, 0, 0.5, 0.5), ('3', 'GND', 'C3', 2, 0, 0.5, 0.5)])),
        ('READS', False, "the same and a signal's pin: a level", bridge('J', 'READS', '+3V3') + fet('LO', 'GND', 'READS') + chip(('READS', 'GPIO7', 'bidirectional'))),
        ('BACKS', 'output', 'two transistors back to back on the way to ground', fet('LO', 'GND', 'BACKS') + fet('HI', 'PACK_M', 'BACKS')),
        ('BACKS_2', 'output', 'two back to back behind a supply, each held shut by a resistor to its own gate', fet('GATE_1', 'BACKS_2', '+3V3') + fet('GATE_2', 'BACKS_2', 'PACK_M')
         + res('BACKS_2', 'GATE_1', '4k7') + res('BACKS_2', 'GATE_2', '4k7') + res('GATE_1', 'GND', '10k') + res('GATE_2', 'GND', '10k')),
        ('SWITCHED', False, 'the same with a resistor that leads on to a chip: a signal switched', fet('GATE_3', 'SWITCHED', '+3V3') + fet('GATE_4', 'SWITCHED', 'PACK_M')
         + res('SWITCHED', 'GATE_3', '4k7') + res('SWITCHED', 'READ', '10k') + chip(('READ', 'AIN', 'input'))),
        ('STACK', False, 'one above the other, as in a gate', fet('LO', 'GND', 'STACK') + fet('HI', 'STACK', 'PACK_M')),
        ('CONTACT', 'output', "a relay's contact and a terminal", bridge('J', 'CONTACT', 'GND') + part(ref('K'), 'Relay_THT:synth', 'synth', 20, 15, [
            (str(k + 1), n, '', k, 0, 1.0, 1.0) for k, n in enumerate(('CONTACT', 'COMMON', 'OPEN'))])),
        ('CONTACT_2', 'output', 'that of a relay the board calls R1', bridge('J', 'CONTACT_2', 'GND') + part(ref('R'), 'Relay_THT:synth', 'SLA-12VDC', 20, 15, [
            (str(k + 1), n, '', k, 0, 1.0, 1.0) for k, n in enumerate(('CONTACT_2', 'COMMON_2', 'OPEN_2'))])),
        ('FILTERED_L', 'output', "behind it, a choke of two lines by its library's name", bridge('J', 'FILTERED_L', 'GND') + part(ref('CM'), 'synth:L_CommonMode', 'synth', 20, 15, [
            (str(k + 1), n, '', k, 0, 1.0, 1.0) for k, n in enumerate(('CONTACT_2', 'FILTERED_L', 'OTHER_LINE', 'FILTERED_N'))])),
        ('ISENSE', 'output', "a chip's pin and 0.1 ohm to ground", chip(('ISENSE', 'ISENA', 'input')) + res('ISENSE', 'GND', '0R1')),
        ('BRIDGE_B', 'output', "a driver's pin and 0.05 ohm to ground, read over a filter", chip(('BRIDGE_B', 'BRB', 'output'), ('FILTERED', 'SRB', 'input')) + res('BRIDGE_B', 'GND', '0R050 0.5W')
         + res('BRIDGE_B', 'FILTERED', '100') + cap('FILTERED')),
        ('TAPPED', False, 'the same with 1k to ground: a divider', chip(('TAPPED', 'REFB', 'output'), ('DIVIDED', 'SRB', 'input')) + res('TAPPED', 'GND', '1k') + res('TAPPED', 'DIVIDED', '100') + cap('DIVIDED')),
        ('GLOWS', 'output', "an LED's current, read over 0.2 ohm to ground", bridge('D', 'GLOWS', '+3V3', 'LED') + chip(('GLOWS', 'FB', 'input')) + res('GLOWS', 'GND', '0R2')),
        ('MOT_1', 'output', "a plug without a ground, all of it one chip's outputs", chip(('MOT_1', 'U', 'output'), ('MOT_2', 'V', 'output')) + bridge('J', 'MOT_1', 'MOT_2')),
        ('MOT_2', 'output', 'its other line', ''),
        ('RS485_A', False, "the same, a field bus's by its name", chip(('RS485_A', '', ''), ('RS485_A', '', ''), ('RS485_B', '', ''), ('RS485_B', '', '')) + bridge('J', 'RS485_A', 'RS485_B')),
        ('LAMPS_A', 'output', 'and with another name', chip(('LAMPS_A', '', ''), ('LAMPS_A', '', ''), ('LAMPS_B', '', ''), ('LAMPS_B', '', '')) + bridge('J', 'LAMPS_A', 'LAMPS_B')),
        ('LAMPS_B', 'output', 'its other line', ''),
        ('AMP', 'output', "a driver's pin OUT into a coil", chip(('AMP', 'OUTPL', 'input')) + bridge('L', 'AMP', 'SPEAKER', '10uH')),
        ('SPEAKER', 'output', 'and what is behind it, a plug', bridge('J', 'SPEAKER', 'GND') + cap('SPEAKER', value='680n')),
        ('COUPLED', False, 'the same, but a small capacitor leads on to another chip', chip(('COUPLED', 'OUT', 'output')) + bridge('L', 'COUPLED', 'CHOKED', '68n')
         + cap('COUPLED', 'FURTHER', '100p') + chip(('FURTHER', 'IN', 'input'))),
        ('DRIVEN', False, 'a transistor to ground and the gate of another', fet('LO', 'GND', 'DRIVEN') + fet('DRIVEN', 'GND', 'X9') + bridge('J', 'DRIVEN', 'GND'))]


def on_record(td, more):
    """what net_roles says of the lines and the outputs once an agent has put them on record"""
    path = os.path.join(td, 'record.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(buck(more=more))
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        f.write('{}')

    def say(kinds):
        with contextlib.redirect_stdout(io.StringIO()):
            save_circuit(path, kinds, by='test')
            signs = NetSigns(pcb := parse_kicad_pcb(path))
            roles = net_roles(pcb, signs)
        return signs, roles
    by_circuit, _r = say({})
    s, roles = say({'supply_line': [{'nets': ['STRAP'], 'why': 'it feeds a card'}], 'power_output': [{'nets': ['LAMP', 'PHASE'], 'why': 'a lamp and a motor'}]})
    ok('5. on record: those lines and those outputs, and no others', s.feeds == {'STRAP': 'it feeds a card'} and roles['STRAP'][0] == 'supply'
       and set(s.outputs) == {'LAMP', 'PHASE'} and 'POLE' not in roles and s.recorded == {'supply_line': 'test', 'power_output': 'test'}, f'{s.feeds} {s.outputs} {s.recorded}')
    s, _r = say({'supply_line': {'none': 'one supply, on its own net'}, 'power_output': {'none': 'nothing leaves the board'}})
    ok('5. recorded as none: none', not s.feeds and not s.outputs and len(s.recorded) == 2, f'{s.feeds} {s.outputs}')
    s, _r = say({'supply_line': {'not known': 'no parts list'}, 'power_output': None})
    ok('5. not known, or taken back: by the circuit again', (s.feeds, s.outputs, s.recorded) == (by_circuit.feeds, by_circuit.outputs, {}) and s.feeds and s.outputs, f'{s.feeds} {s.outputs}')
    fuse = by_circuit.feeds['FRONT'].split()[-1]
    with contextlib.redirect_stdout(io.StringIO()):
        persist_power_analysis(path[:-3] + 'pro', {fuse: {'role': 'shunt'}}, {})
        signs = NetSigns(pcb := parse_kicad_pcb(path))
        net_roles(pcb, signs)
    ok('5. a part recorded as a shunt is in series with nothing', set(by_circuit.feeds) - set(signs.feeds) == {'FRONT'}, str(set(by_circuit.feeds) ^ set(signs.feeds)))


def main():
    table = rows()
    more = ''.join(r[3] for r in table) + cap('+3V3') + chip(('+3V3', 'VDD', 'power_in'))
    plan, signs = {}, None
    with tempfile.TemporaryDirectory(prefix='supplies_') as td:
        for name, kw in (('with', dict(more=more)), ('without', {})):
            path = os.path.join(td, name + '.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(buck(**kw))
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                plan[name] = AP.analyze(path)
                if signs is None:
                    signs = NetSigns(pcb := parse_kicad_pcb(path))
                    net_roles(pcb, signs)
        on_record(td, more)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            own = AP.analyze(os.path.join(td, 'with.kicad_pcb'), board_rules=True)
    a, b = plan['with'], plan['without']
    for net, yes, what, _p in table:
        said = 'output' if net in a['outputs'] else net in a['supplies']
        ok(f"1. {net}: {what}{'' if yes else ': none'}", said == yes, a['outputs'].get(net) or a['supplies'].get(net, ''))
    ok('1. in series: the lines of that kind and no other', {n for n in signs.feeds if n != 'JACK'} == {
        'FRONT', 'OUTSIDE', 'INSIDE', 'SUNNY', 'GUARDED', 'METERED', 'GAUGED', 'CHOSEN', 'POSTED', 'WIRED', 'MAINS1', 'MAINS2', 'SENSE1_P'}, str(signs.feeds))
    ok('1. not sure, and named with what speaks against it', set(signs.unsure) >= {'EITHER'} and re.fullmatch(
        r'D\d+ leads to \+3V3, but U\d+ stands on it', signs.unsure['EITHER']), str(signs.unsure))
    supplies, outputs = ({n for n, yes, _w, _p in table if yes == kind} for kind in (True, 'output'))
    more = {*b['power_nets'], '+3V3', *supplies, *outputs}
    ok('2. the power nets of the plan: these, and those it had', {*a['power_nets']} == more and 'SWINGS' in a['switch_nodes'],
       f"{ {*a['power_nets']} ^ more } {a['switch_nodes']}")
    # (a line between two parts, and a load's, half as wide as the second widest pad on it: 0.5 mm of a chip's or a transistor's pin,
    # which asks for no more than a rail, 1.0 of what `two` draws)
    rails = {n for n in supplies if n not in signs.lines}
    ok('2. a rail at the width of a power track', {'BEAD', 'CORE', 'V1P8_A'} <= rails and {a['power_widths'][n] for n in rails} == {AP.RAIL_WIDTH}, str({n: a['power_widths'][n] for n in rails}))
    wide = {'FRONT': 0.5, 'GUARDED': AP.RAIL_WIDTH, 'WIRED': 0.5, 'SINKS': AP.RAIL_WIDTH, 'MOT_1': AP.RAIL_WIDTH, 'SPEAKER': 0.5}
    ok('2. a line at half the width of its pads', {n: a['power_widths'][n] for n in wide} == wide and all(a['power_widths'][n] >= AP.RAIL_WIDTH for n in signs.lines & set(a['power_widths'])),
       str({n: a['power_widths'].get(n) for n in sorted(signs.lines)}))
    # (and what each is asked for while nets stay open after the first sizes: a rail as wide as any net, a line by its pads as before)
    ok('2. while nets stay open a rail is as narrow as any net, a line no narrower', all(
        {q['power_widths'][n] for n in rails} == {AP.RAIL_WIDTH} and {q['power_narrow'][n] for n in rails} == {AP.size_rungs(q)[-1]['track']}
        and q['power_narrow']['FRONT'] == q['power_widths']['FRONT'] == 0.5 and AP.supplies_give_way(q) for q in (a, own)),
       str([(q['size_rungs'], {n: q['power_narrow'][n] for n in [*sorted(rails)[:3], 'FRONT']}) for q in (a, own)]))
    rungs = AP.route_rungs(own)
    ok('2. a rung for that after the first, where the sizes have none', [r.get('narrow') for r in rungs] == [None] + [True] * (len(rungs) - 1) and len(rungs) == max(2, len(AP.size_rungs(own)))
       and not any(r.get('narrow') for r in AP.route_rungs(dict(own, power_narrow=own['power_widths']))), str(rungs))
    ok('2. the plan says what told it', re.fullmatch(r'through FB\d+ to a supply pin of U\d+', a['supplies']['BEAD'])
       and re.fullmatch(r'held by a capacitor to a supply pin of U\d+', a['supplies']['PULLS'])
       and re.fullmatch(r'through F\d+, Q\d+, 2 capacitors to ground', a['supplies']['FUSED']), str({n: a['supplies'][n] for n in supplies}))
    ok('3. none where there is none', not any('supply pin of' in w for w in b['supplies'].values()), str(b['supplies']))
    values = {'10k': 1e4, '4k7': 4700, '2.2K': 2200, '0R': 0, '0R1': 0.1, 'R010': 0.01, '100': 100, '3.74': 3.74, '1M/1%': 1e6, '100 0.1%': 100,
              'R_0R_22.4A_0603': 0, 'R_200k_0402': 2e5, '33Ω': 33, '294 kΩ*': 294e3, '10,5 kOm': 10500, '330 Ohm': 330, '5m': 0.005,
              '49.9': 49.9, '0402': None, 'R': None, 'DNP': None, '~': None, '': None, None: None,
              # (a current sensor's, down to parts of a milliohm)
              '.05': 0.05, '.002 1%': 0.002, '300µ': 3e-4, '0.3mR 3W': 3e-4, 'R0005': 5e-4, '0R050 0.5W': 0.05, '30mΩ 5%': 0.03}
    bad = {v: ohms(v) for v, x in values.items() if (ohms(v) is None) != (x is None) or x is not None and abs(ohms(v) - x) > 1e-9 * max(x, 1)}
    ok('4. a value in ohms', not bad, str(bad))
    values = {'2.32k, 1%': 2320, '0805, 10k, 1/1': 1e4, 'R0402_4K7_1%_0.0625W': 4700, 'NA/R0402': None, 'R2512': None, '01005 100R': 100, 'R1812 .01': 0.01}
    bad = {v: ohms(v) for v, x in values.items() if ohms(v) != x}
    ok('4. ...beside the size of its land, or a comma', not bad, str(bad))
    values = {'4u7': 4.7e-6, '10uF/25V': 1e-5, '0.1 uF': 1e-7, 'T47u': 4.7e-5, 'C_100n_0402': 1e-7, '560uF, 63V': 5.6e-4, '0u1 X7R': 1e-7, '1µ': 1e-6, '~': None, 'C': None}
    bad = {v: farads(v) for v, x in values.items() if (farads(v) is None) != (x is None) or x and abs(farads(v) - x) > 1e-3 * x}
    ok('4. a value in farads', not bad, str(bad))
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
