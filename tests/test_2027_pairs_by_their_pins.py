#!/usr/bin/env python3
"""A pair that no rule makes by the names of its nets is named, with the names that would make it one (#2027).

  python3 tests/test_2027_pairs_by_their_pins.py

Two nets are routed as a pair where their names follow a convention, and as two single lines where they do not, which nobody was told.
Names alone cannot tell: most that look like halves of a pair are the outputs of two comparators, two pull-ups, two pins of an FPGA. So

1. the PINS decide: two pins of one part that are named as the two of a pair, with names that differ in one polarity sign and nothing else;
2. no word of an amplifier's inputs, a supply, a charge pump's capacitor, a pin that can be many things, nor of a protection part's D+ and
   D- with two lines on them that are none;
3. nor of a pair too short to be laid as one;
4. it is said ONCE in each of the places a user looks: by the pair step for the nets it was asked for, by list_nets.py --diff-pairs, by
   the autorouter (which gives the pair step the pairs it knows, and says nothing where it finishes a board already routed);
5. the nets that KiCad's own router pairs by their names and route_diff.py does not are listed, by the lister alone and as no more than that.
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router')]
from net_queries import kicad_only_pairs, near_miss_diff_pairs, near_miss_text  # noqa: E402
from run_utils import tool  # noqa: E402
from test_diff_pair_detection import board_of, board_text  # noqa: E402

FAILED, RUN = [], [0]


def check(what, ok, got=''):
    RUN[0] += 1
    print(f"  {'ok  ' if ok else 'FAIL'} {what}" + ('' if ok or got == '' else f'\n         {got}'))
    if not ok:
        FAILED.append(what)


def named(pins, apart=10.0):
    return near_miss_diff_pairs(board_of(pins, apart))


def by_the_pins():
    print('1. the pins decide')
    for pins, labels in (
            ([('D+', 'USBDP'), ('D-', 'USBDM')], ('USB_DP', 'USB_DN')),
            ([('RX2+', '/usb/SSRXP1'), ('RX2-', '/usb/SSRXN1')], ('SSRX1_P', 'SSRX1_N')),
            ([('TD+', 'TXPA'), ('TD-', 'TXNA')], ('TXA_P', 'TXA_N')),
            ([('D+', 'D+CONN'), ('D-', 'D-CONN')], ('CONN_D+', 'CONN_D-')),
            ([('DP1', 'Net-(U1-DP1)'), ('DN1', 'Net-(U1-DN1)')], ('U1-D1_P', 'U1-D1_N')),
            # (two pins of one name: KiCad adds the pad's number to the net, KiCad 10 the pin's to its function)
            ([('D+_1', 'Net-(U1-D+-Pad1)'), ('D-_2', 'Net-(U1-D--Pad2)'), ('D-_3', 'Net-(U1-D--Pad2)')], ('U1-D+', 'U1-D-')),
            ([('CLKP', 'smp_p_2'), ('CLKN', 'smp_n_2')], ('smp_2_P', 'smp_2_N'))):
        got = named(pins)
        check(f'{pins[0][1]} and {pins[1][1]} at {pins[0][0]} and {pins[1][0]}',
              [(m['p'], m['n'], m['at'][0]) for m in got] == [(pins[0][1], pins[1][1], 'U1')]
              and near_miss_text(got[0]).endswith(f'; labelled {labels[0]} and {labels[1]} in the schematic they are one'),
              [near_miss_text(m) for m in got])
    got = named([('D-', 'USBDP'), ('D+', 'USBDM')])
    check('swapped at the part: once, each net with the pin it is on', [(m['p'], m['at']) for m in got] == [('USBDP', ('U1', 'D-', 'D+'))], got)


def nothing_else():
    print('2. no pair by its pins')
    for what, pins in (
            ("an amplifier's inputs", [('+', 'Net-(U1A-+)'), ('-', 'Net-(U1A--)')]),
            ('two supplies', [('V+', '+12V'), ('V-', '-12V')]),
            ("a charge pump's capacitor", [('CAPP', 'Net-(U1-CAPP)'), ('CAPM', 'Net-(U1-CAPM)')]),
            ('the outputs of two comparators', [('OUTA', '/CMP_DP_1'), ('OUTB', '/CMP_DM_1')]),
            ('two pull-ups', [('OUT_IO2', '/CRANK_P_PULLUP'), ('OUT_IO5', '/CRANK_N_PULLUP')]),
            ('two pins that can be many things', [('IO_L11P_T1_13', '/IO_L11P_13'), ('IO_L11N_T1_13', '/IO_L11N_13')]),
            ("...of a controller's ports", [('GPIOB_TXP04', 'TXP04'), ('GPIOB_TXN04', 'TXN04')]),
            ('two other lines through a protection part', [('D+', '/SWD.IO'), ('D-', '/SWD.CLK')]),
            ('names alone, on pins without a function', [(None, 'USBDP'), (None, 'USBDM')]),
            ('names that pair', [('D+', 'USB_D+'), ('D-', 'USB_D-')])):
        check(what, not named(pins), named(pins))
    check('3. too short to be laid as a pair: 2 mm', not named([('D+', 'USBDP'), ('D-', 'USBDM')], 2.0))
    check('...4 mm is not', len(named([('D+', 'USBDP'), ('D-', 'USBDM')], 4.0)) == 1)


def said_once():
    print('4. where it is said')
    with tempfile.TemporaryDirectory() as d:
        board = os.path.join(d, 'b.kicad_pcb')
        with open(board, 'w', encoding='utf-8') as f:
            f.write(board_text([('D+', 'USBDP'), ('D-', 'USBDM'), ('TX+', 'TX_P'), ('TX-', 'TX_N')]))
        text = near_miss_text(named([('D+', 'USBDP'), ('D-', 'USBDM')])[0])

        def said(*argv, prefix=''):
            r = subprocess.run([sys.executable, '-X', 'utf8', *argv], capture_output=True, text=True, encoding='utf-8', cwd=ROOT)
            if r.returncode:
                raise AssertionError(f'BROKEN TEST: {argv[0]} exited {r.returncode}:\n{(r.stdout + r.stderr)[-1500:]}')
            return [ln for ln in r.stdout.splitlines() if 'USBDM' in ln and 'make no pair' in ln] == [prefix + text]
        out = os.path.join(d, 'o.kicad_pcb')
        check('by the pair step', said(tool('route_diff.py'), board, out, '--nets', '*', '--overwrite', prefix='WARNING: '))
        check('...not where other nets were asked for', not said(tool('route_diff.py'), board, out, '--nets', 'TX_*', '--overwrite'))
        check('by the lister', said(tool('list_nets.py'), board, '--diff-pairs', prefix='  '))
        check('by the autorouter', said(tool('autoroute.py'), board, out, '--dry-run', prefix='AUTOROUTE: '))
        check('...not where it finishes a routed board', not said(tool('autoroute.py'), board, out, '--dry-run', '--finish'))


def by_kicad_alone():
    print("5. what KiCad's own router pairs besides")
    pins = [('IO_L1P_0', '/io/GP2'), ('IO_L1N_0', '/io/GN2'), ('IO_L2P_0', '/io/GP10'), ('IO_L2N_0', '/io/GN10'), ('IO1', '/io/GP3'),        # (its other line is not there)
            ('D+', '/USB_DP_2'), ('D-', '/USB_DN_2'), ('TX+', 'TX_P'), ('TX-', 'TX_N'), ('A', 'EN'), ('B', 'EP')]
    got = kicad_only_pairs(board_of(pins))
    check('those with a number behind the sign, not one that its pins tell, nor one that route_diff.py makes', got == [('/io/GP2', '/io/GN2'), ('/io/GP10', '/io/GN10')], got)
    with tempfile.TemporaryDirectory() as d:
        board = os.path.join(d, 'b.kicad_pcb')
        with open(board, 'w', encoding='utf-8') as f:
            f.write(board_text(pins))
        out = {name: subprocess.run([sys.executable, '-X', 'utf8', tool(name), board, *more], capture_output=True, text=True, encoding='utf-8', cwd=ROOT).stdout
               for name, more in (('list_nets.py', ['--diff-pairs']), ('autoroute.py', [os.path.join(d, 'o.kicad_pcb'), '--dry-run']))}
        want = "\nKiCad's own router pairs these by their names, route_diff.py does not (2):\n  /io/GP2 / GN2, /io/GP10 / GN10\n"
        check('the lister names them, after the others', want in out['list_nets.py'] and out['list_nets.py'].index(want) > out['list_nets.py'].index('Pairs by their pins'), out['list_nets.py'][-600:])
        check('...nobody else', 'pairs these by their names' not in out['autoroute.py'] and 'AUTOROUTE_PLAN' in out['autoroute.py'])


by_the_pins()
nothing_else()
said_once()
by_kicad_alone()
print(f'{RUN[0] - len(FAILED)}/{RUN[0]} checks passed')
sys.exit(1 if FAILED else 0)
