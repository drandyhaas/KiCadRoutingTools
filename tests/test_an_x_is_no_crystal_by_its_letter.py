#!/usr/bin/env python3
"""A part called X is a terminal, a plug or a socket, unless something says it is a crystal (crystals_and_antennas.called_a_clock).

The table of roles read every X that its footprint's name did not explain as a crystal. So `check_floorplan.py --emit-intent` tied a screw terminal X13 to the chip behind it by proximity
rows and made load capacitors of two filter capacitors, and a CAN pair that ends at a terminal X1 was no pair to the router: "the two ends of a crystal". A longer list of names would not
do: an `ABM8G` is a crystal and a `77313-802-20LF` a socket. What a crystal is says so itself: a word or a frequency, an oscillator's pins, a crystal's lines.

1. what a part is taken for, and why: X and Y, each kind of evidence and what looks like one;
2. the intent of a small board with a terminal X13 has no crystal's rows; the same board with a frequency on X13 has its three (control);
3. a pair that ends at a terminal X1 is a pair, one at a crystal X1 is none;
4. the roster of the edge rule names the terminal, and not the crystal; the board's own list of crystals is the other way round.

    python3 tests/test_an_x_is_no_crystal_by_its_letter.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer')] + [TESTS_DIR]
import run_utils                                                 # noqa: E402
from test_circuit_record import board, parse, part               # noqa: E402

FAILS = []
TERMINAL = 'TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal'


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {str(detail)[:600]}'))
    if not cond:
        FAILS.append(what)


def pin(number, x, y, net, name='', hole=False):
    kind = f'thru_hole circle (at {x} {y}) (size 2.6 2.6) (drill 1.3) (layers "*.Cu" "*.Mask")' if hole else f'smd rect (at {x} {y}) (size 1 1) (layers "F.Cu" "F.Mask" "F.Paste")'
    return f'\t\t(pad "{number}" {kind} (net "{net}")' + (f' (pinfunction "{name}")' if name else '') + ')\n'


def clip(ref, x, y, a, b, value='', lib=TERMINAL):
    """a part of two pins, a screw terminal by its package"""
    return part(ref, x, y, [pin(1, 0, 0, a, hole=True), pin(2, 5.08, 0, b, hole=True)], value, lib)


def two(ref, x, y, a, b, value='100n', lib='Capacitor_SMD:C_0805_2012Metric'):
    return part(ref, x, y, [pin(1, -1, 0, a), pin(2, 1, 0, b)], value, lib)


def four(ref, nets, names=('', '', '', ''), value='', lib='house:part'):
    return part(ref, 5, 5, [pin(n + 1, dx, dy, net, name) for n, ((dx, dy), net, name) in enumerate(zip(((-1.5, 1.2), (1.5, 1.2), (1.5, -1.2), (-1.5, -1.2)), nets, names))], value, lib)


def what_it_is(td):
    print('1. what a part is taken for')
    from placement.roles import infer_role
    pins, poles = ('OUT', 'GND', 'V+', 'EN'), ('IN_A', 'GND', 'IN_B', 'GND')
    for n, (what, ref, text, role, why) in enumerate((
            ('a screw terminal', 'X13', clip('X13', 5, 5, 'IN_A', 'IN_B'), 'connector', 'convention'),
            ('... with its part number for a value', 'X13', clip('X13', 5, 5, 'IN_A', 'IN_B', '1729128'), 'connector', 'convention'),
            ('a socket of a house library, four pins on two signals and ground', 'X4', four('X4', poles, ('Pin_1', 'Pin_2', 'Pin_3', 'Pin_4'), '77313-802-20LF'), 'connector', 'convention'),
            ('a plug that brings a supply and calls its pins so', 'X4', four('X4', ('SDA', 'GND', '+3V3', 'SCL'), ('SDA', 'GND', '3V3', 'SCL')), 'connector', 'convention'),
            ('a terminal at the lines of a clock and of a data input', 'X4', four('X4', ('OSC_IN', 'GND', 'DATA', 'GND')), 'connector', 'convention'),
            ('a frequency for a value', 'X1', four('X1', poles, value='12MHz', lib='house:ABM8G'), 'crystal', 'frequency'),
            ('... as short as 12M', 'X1', four('X1', poles, value='12M', lib='house:IPC_OSCCC320X500X105-4N'), 'crystal', 'frequency'),
            ('a word for a value', 'X1', four('X1', poles, value='Resonator_ECX-31B', lib='house:SMD-2_3.2x1.5mm'), 'crystal', 'value'),
            ('an oscillator by its pins', 'X1', four('X1', ('CLK', 'GND', 'VCC', 'ON'), pins, 'XO91', 'house:LF_SPXO018035'), 'crystal', "an oscillator's"),
            ('a crystal by the names of its nets', 'X2', four('X2', ('/XTA', 'GND', '/XTB', 'GND'), value='FA-128_32.0000MF20X-K5', lib='house:FA128'), 'crystal', "a crystal's"),
            ('... which are those of the chip\'s pins, its case on nothing', 'X2', four('X2', ('Net-(U1-PH0-OSC_IN)', 'unconnected-(X2-Pad2)', 'Net-(U1-PH1-OSC_OUT)', 'VSS')), 'crystal', "a crystal's"),
            ('a crystal by its package', 'X1', four('X1', poles, lib='Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm'), 'crystal', 'footprint'),
            ('a Y says it by itself', 'Y1', four('Y1', poles, lib='house:NX2012SA'), 'crystal', 'convention'),
            ('a J is a connector whatever stands on it', 'J1', four('J1', ('XIN', 'GND', 'XOUT', 'GND')), 'connector', 'convention'))):
        got = infer_role(parse(board(td, f'p{n}', [text])).footprints[ref], ref, None)
        ok(f'{what}: {role}', got['role'] == role and why in ' '.join(got['evidence']), got)


def small(td, name, value=''):
    """the terminal X13 on two inputs of a chip, each with a resistor and a capacitor to ground, and a CAN pair from a second chip to a terminal X1; with VALUE both are crystals in its place"""
    lib = 'house:HC-49_SMT' if value else TERMINAL
    chip = lambda ref, x, y, nets: part(ref, x, y, [pin(n + 1, -2.5 if n < 4 else 2.5, 1.27 * (n % 4), net) for n, net in enumerate(nets)], lib='Package_SO:SOIC-8_3.9x4.9mm_P1.27mm')  # noqa: E731
    return board(td, name, [clip('X13', 6, 6, 'IN_A', 'IN_B', value, lib), chip('U1', 18, 5, ('OA', 'IN_A', 'IN_B', 'GND', 'OB', 'OC', 'OD', '+5V')), two('C1', 26, 4, 'IN_A', 'GND'), two('C2', 26, 8, 'IN_B', 'GND'),
                            two('R1', 14, 13, 'IN_A', 'GND', '10k', 'Resistor_SMD:R_0805_2012Metric'), two('R2', 19, 13, 'IN_B', 'GND', '10k', 'Resistor_SMD:R_0805_2012Metric'),
                            chip('U2', 18, 22, ('TXD', 'GND', '+5V', 'RXD', 'OE', 'CAN_N', 'CAN_P', 'STB')), clip('X1', 5, 24, 'CAN_P', 'CAN_N', value, lib)], size=(40, 30))


def the_intent(td):
    print('2. check_floorplan --emit-intent')
    for value, want in (('', []), ('16MHz', [('C1', 'X13'), ('C2', 'X13'), ('X13', 'U1')])):
        b, out = small(td, f'i{len(want)}', value), os.path.join(td, f'i{len(want)}.json')
        run_utils.check([sys.executable, '-X', 'utf8', run_utils.tool('check_floorplan.py'), b, '--emit-intent', out], accept=True, env=run_utils.tool_env())
        with open(run_utils.evidence(out, 'the emitted intent'), encoding='utf-8') as fh:
            rows = sorted((r['ref'], r['near']) for r in json.load(fh).get('proximity') or () if r['context']['source'] == 'placement.crystals' and 'X13' in (r['ref'], r['near']))
        ok(f"{'a crystal X13 has its three rows' if value else 'a terminal X13 has no row of a crystal'}", rows == want, rows)


def the_pair(td):
    print('3. a pair at a part called X1')
    from board_pairs import board_pairs
    for value, want in (('', [('CAN_P', 'CAN_N')]), ('16MHz', [])):
        with contextlib.redirect_stdout(io.StringIO()):
            got = [(q.p, q.n) for q in board_pairs(parse(small(td, f'q{len(want)}', value))).pairs]
        ok(f"{'none between the two ends of a crystal' if value else 'one that ends at a terminal'}", got == want, got)


def the_lists(td):
    print('4. who has an edge to claim, and who swings')
    from crystals_and_antennas import crystals
    from placement.floorplan import _edge_rule_parts
    for value in ('', '16MHz'):
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse(small(td, f'l{len(value)}', value))
            edge, clocks = set(sum(_edge_rule_parts(pcb), [])), {r['part'] for r in crystals(pcb)}
        ok(f"X1 and X13 with {value or 'nothing'} for a value", (edge, clocks) == ((set(), {'X1', 'X13'}) if value else ({'X1', 'X13'}, set())), (edge, clocks))


def main():
    with tempfile.TemporaryDirectory() as td:
        what_it_is(td)
        the_intent(td)
        the_pair(td)
        the_lists(td)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'OK')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
