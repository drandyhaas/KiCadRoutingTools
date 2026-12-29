#!/usr/bin/env python3
"""A return via stands on a ground of its signal's own side of the board's barriers, or there is none (net_queries.resolve_return_net_id, return_vias).

An isolator is bought for the distance between its two rows of pins. The steps that lay a ground via beside a signal's knew a board's grounds by their names
alone and nothing of its sides: a signal whose parts stand on no ground, or on two, went back to "the board's" ground, the one named GND, whichever side it is on.
On 35 of 51 finished boards with a barrier that was so for 501 nets.

The board is test_pours_stay_on_their_side's: GND on the left, GND2 on the right, between them an optocoupler and an isolated transceiver; a relay's contacts, a side
without a ground. T3 goes from a resistor on the right to a plug that has no ground.

  1. each net to a ground of its own side, by its parts, else the side's main one; none for the relay's contacts;
  2. --add-gnd-vias on it, GND poured over the whole board as nothing keeps a designer from: beside T3's via stands one of GND2, beside M1's none, and the step says
     so; GND for all where the user names it;
  3. the check (check_return_vias) misses none for M1, and names GND2 for T3;
  4. the grounds are the board's (list_nets.board_grounds): VSS is one, GND_DET is a signal;
  5. on a board of one side everything goes as before.

    python3 tests/test_return_vias_stay_on_their_side.py
"""
import contextlib
import io
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
from test_circuit_record import parse                                    # noqa: E402
from test_ground_ties import pour, via                                   # noqa: E402
from test_pours_stay_on_their_side import BETWEEN, LEFT, RELAY, RIGHT, board, chip, two   # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402
from add_gnd_vias import add_gnd_vias_to_existing_board                  # noqa: E402
from net_queries import resolve_return_net_id                            # noqa: E402
from return_vias import return_via_coverage                              # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


T3 = [two('R5', 40, 12, 'T1', 'T3'), chip('J4', 42, 20, ['T3', 'T4']), two('R6', 46, 14, 'T4', 'T2')]


def main():
    said = lambda pcb, name: resolve_return_net_id(pcb, next(i for i, n in pcb.nets.items() if n.name == name))[1]     # noqa: E731
    with tempfile.TemporaryDirectory(prefix='their_side_') as td:
        print('1. which ground')
        pcb = parse(board(td, 'two', LEFT + RIGHT + BETWEEN + RELAY + T3))
        want = {'S1': 'GND', 'S2': 'GND', 'A1': 'GND', 'D1': 'GND', 'T1': 'GND2', 'T2': 'GND2', 'T3': 'GND2', 'T4': 'GND2', 'M1': None, 'M2': None}
        got = {n: said(pcb, n) for n in want}
        ok('each on its own side, none for a side without one', got == want, {n: (got[n], want[n]) for n in want if got[n] != want[n]})
        ok('the one the user names goes for all', {resolve_return_net_id(pcb, i, 'GND')[1] for i in pcb.nets if i} == {'GND'})
        print('2. the step')
        whole = [pour('GND', l) for l in ('F.Cu', 'B.Cu')] + [pour('GND2', l, (36.5, 0.3, 59.7, 24)) for l in ('F.Cu', 'B.Cu')]
        beside = [via(18, 14, 'S1'), via(44, 16, 'T3'), via(39, 30, 'M1')]
        path = board(td, 'step', LEFT + RIGHT + BETWEEN + RELAY + T3 + whole + beside)
        conf = lambda: GridRouteConfig(clearance=0.2, via_size=0.6, via_drill=0.3, grid_step=0.1, layers=['F.Cu', 'B.Cu'], board_edge_clearance=0.3, hole_to_hole_clearance=0.3)   # noqa: E731
        rows = {}
        for name in ('', 'GND'):
            log = io.StringIO()
            with contextlib.redirect_stdout(log):
                pcb = parse(path)
                new = add_gnd_vias_to_existing_board(pcb, name, 2.0, conf())
            at = {'S1': (18, 14), 'T3': (44, 16), 'M1': (39, 30)}
            rows[name] = {n: sorted(pcb.nets[v.net_id].name for v in new if abs(v.x - x) <= 2.05 and abs(v.y - y) <= 2.05) for n, (x, y) in at.items()}
            rows[name, 'said'] = log.getvalue()
        ok('beside each the ground of its side, beside the relay none', rows[''] == {'S1': ['GND'], 'T3': ['GND2'], 'M1': []}, rows[''])
        ok('and it is said', "1 signal vias get none: their side of the board's barriers has no ground (M1)" in rows['', 'said'], rows['', 'said'][-600:])
        ok('GND for all where the user says so', rows['GND'] == {'S1': ['GND'], 'T3': ['GND'], 'M1': ['GND']}, rows['GND'])
        print('3. the check')
        with contextlib.redirect_stdout(io.StringIO()):
            rep = return_via_coverage(parse(path), 2.0)
        ok('two signal vias, their own grounds, and one without', rep['signal_vias'] == 2 and rep['without_ground'] == 1
           and {r['net']: r['return_net'] for r in rep['uncovered_vias']} == {'S1': 'GND', 'T3': 'GND2'}, rep)
        print("4. the board's grounds")
        from net_queries import ground_net_ids
        pcb = parse(board(td, 'vss', [chip('U1', 8, 8, ['+5V', 'VSS', 'S1', 'GND_DET']), chip('J1', 20, 8, ['VSS', '+5V', 'S1', 'GND_DET']), two('C1', 12, 16, '+5V', 'VSS')]))
        ok('VSS, and no signal that begins with GND', [n for _i, n in ground_net_ids(pcb)] == ['VSS'] and said(pcb, 'S1') == 'VSS', ground_net_ids(pcb))
        print('5. one side')
        pcb = parse(board(td, 'one', LEFT + [chip('U5', 30, 8, ['AGND', 'S1', 'AIN']), chip('J5', 40, 8, ['AGND', 'AIN']), two('R8', 24, 20, 'GND', 'AGND', 2, '0')]))
        got = {n: said(pcb, n) for n in ('S2', 'AIN', 'S1')}
        ok('the parts at its ends decide, else the main ground', got == {'S2': 'GND', 'AIN': 'AGND', 'S1': 'GND'}, got)
    print(f'\n{len(FAILS)} failed' if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
