#!/usr/bin/env python3
"""Where a rail comes from (rail_sources), on synthetic boards.

1. A coil behind a switching node: the inductor's pad on the rail, not the regulator's sense pin there; a step-up's
   source is its output -- the diode's pad, or the chip's output pin -- and never its input's inductor.
2. A regulator's output pin, by its function, or by its type alone where no pin of the rail is named an output; a pin
   typed so beside a named one is no source. The input is none.
3. Parts in series behind a known source, one after another: a bead, a resistor of no ohms, not one of a kilohm. A bead
   behind a connector's pin is the entry.
4. A file with no pin functions: the small part between a known rail, a ground and one rail with no source feeds the
   last; two such parts tell nothing.
5. A connector, where nothing else is: of two rails joined by a fuse the one with fewer pads is the entry.
6. A rail none of these names is left out.
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from test_poured_supplies import B                            # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def board(tmp, parts, supplies):
    """the sources of SUPPLIES (a capacitor to ground each) on a board of PARTS (ref, [(net, pin function)], value)"""
    from rail_sources import rail_sources
    b = B()
    for i, n in enumerate(supplies):
        b.part(f'C{i + 1}', 5 + 5 * i, 90, [(0, 0, n, None), (1, 0, 'GND', None)])
    for i, (ref, pins, *value) in enumerate(parts):
        b.part(ref, 5 + 8 * (i % 11), 10 + 10 * (i // 11), [(0, 0.6 * k, n, f) for k, (n, f) in enumerate(pins)])
        # (a function marked with a star: a pin typed a power output)
        b.parts[-1] = b.parts[-1].replace('*")', '") (pintype "power_out")')
        if value:
            b.parts[-1] = b.parts[-1].replace('(pad "1"', f'(property "Value" "{value[0]}" (at 0 0 0) (layer "F.Fab") (uuid "{ref}-v"))(pad "1"', 1)
    return {n: repr(s) for n, s in rail_sources(b.parse(tmp), supplies).items()}


BUCK = ('U1', [('VIN', 'VIN'), ('SW', 'SW'), ('GND', 'GND'), ('V1', 'VOS')])


def main():
    with tempfile.TemporaryDirectory(prefix='rail_sources_') as tmp:
        print('1. coils')
        got = board(tmp, [BUCK, ('L1', [('SW', None), ('V1', None)])], ['V1', 'VIN'])
        expect(got.get('V1') == 'coil L1', f'a step-down: its coil ({got})')
        got = board(tmp, [('U1', [('VIN', 'VIN'), ('SW', 'SW'), ('GND', 'GND')]), ('L1', [('VIN', None), ('SW', None)]),
                          ('D1', [('SW', None), ('V5', None)])], ['VIN', 'V5'])
        expect(got == {'V5': 'coil D1'}, f"a step-up with a diode: the diode, and no source for the input ({got})")
        got = board(tmp, [('U1', [('VIN', 'VIN'), ('SW', 'SW'), ('GND', 'GND'), ('V5', 'VOUT')]), ('L1', [('VIN', None), ('SW', None)])],
                    ['VIN', 'V5'])
        expect(got == {'V5': 'coil U1'}, f'...with none: the output pin ({got})')
        print('2. regulators')
        got = board(tmp, [('U1', [('VIN', 'IN'), ('GND', 'GND'), ('V1', 'OUT')])], ['VIN', 'V1'])
        expect(got == {'V1': 'regulator U1'}, f'the output pin, not the input ({got})')
        got = board(tmp, [('U1', [('VIN', 'VDDIN'), ('GND', 'GND'), ('V1', 'VDDOUT'), ('X', 'IO')])], ['VIN', 'V1'])
        expect(got == {'V1': 'regulator U1'}, f"a chip's own regulator ({got})")
        got = board(tmp, [('U1', [('VIN', 'VDDIN'), ('GND', 'GND'), ('V1', 'CORE*')])], ['VIN', 'V1'])
        expect(got == {'V1': 'regulator U1'}, f'a pin of any name typed a power output ({got})')
        got = board(tmp, [('U1', [('VIN', 'IN'), ('GND', 'GND'), ('V1', 'OUT')]), ('U2', [('V1', 'CORE*'), ('GND', 'GND'), ('X', 'IO')])],
                    ['VIN', 'V1'])
        expect(got == {'V1': 'regulator U1'}, f'...not beside one named an output ({got})')
        print('3. in series')
        got = board(tmp, [BUCK, ('L1', [('SW', None), ('V1', None)]), ('FB1', [('V1', None), ('V1A', None)]),
                          ('R1', [('V1A', None), ('V1B', None)], '0'), ('R2', [('V1', None), ('REF', None)], '1k')],
                    ['V1', 'V1A', 'V1B', 'REF'])
        expect(got == {'V1': 'coil L1', 'V1A': 'series FB1', 'V1B': 'series R1'}, f'a bead, then a link of no ohms; not a kilohm ({got})')
        got = board(tmp, [('J1', [('RAW', None), ('GND', None)]), ('FB1', [('RAW', None), ('V5', None)])], ['V5'])
        expect(got == {'V5': 'series FB1'}, f"a bead behind a connector's pin ({got})")
        print('4. no pin functions')
        ldo = lambda ref, a, b: (ref, [(a, None), ('GND', None), (b, None), ('EN', None)])
        bare = [('U1', [('VIN', None), ('SW', None), ('GND', None)]), ('L1', [('SW', None), ('V3', None)])]
        got = board(tmp, bare + [ldo('U2', 'V3', 'V1')], ['V3', 'V1'])
        expect(got == {'V3': 'coil L1', 'V1': 'regulator U2'}, f'the small part feeds the rail left over ({got})')
        got = board(tmp, bare + [ldo('U2', 'V3', 'V1'), ldo('U3', 'V3', 'V1')], ['V3', 'V1'])
        expect('V1' not in got, f'two of them: not told ({got})')
        print('5. connectors')
        got = board(tmp, [('J1', [('VBUS', None), ('GND', None)]), ('F1', [('VBUS', None), ('V5', None)]),
                          ('J2', [('V5', None), ('V5', None), ('V5', None), ('GND', None)])], ['V5', 'VBUS'])
        expect(got == {'V5': 'series F1', 'VBUS': 'connector J1'}, f'the entry is the one with fewer pads, the other behind its fuse ({got})')
        print('6. none')
        got = board(tmp, [('U1', [('V9', 'VDD'), ('GND', 'GND'), ('X', 'IO')])], ['V9'])
        expect(got == {}, f'a rail that only feeds a chip: left out ({got})')
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
