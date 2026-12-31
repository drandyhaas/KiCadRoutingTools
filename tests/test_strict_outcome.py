"""#2064: route.py --strict-outcome, an exit code for a step that did not do what it was asked.

A run whose nets ship broken, and one that the improvement gate rejects so that the input board comes back as the output, both exit 0:
a chain goes on to the steps that close what one left open. A script that must stop there had to read the log. With the flag:
1. nets of the run ship broken: exit 4, and a line that says how many; the same board as without the flag;
2. the gate gave the input board back: exit 5, and a line that says so; the output is the input to the byte;
3. a run that joins its nets exits 0, and 1 and 2 without the flag exit 0;
4. the code wins over the 3 of --strict-sizes, and the flag is refused beside --defer-audits, which grades nothing.

    python3 tests/test_strict_outcome.py
"""
import filecmp
import os
import re
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), 'py_router')]
from run_utils import check, evidence, tool                 # noqa: E402
from copy_board import copy_board                           # noqa: E402
from kicad_parser import parse_kicad_pcb                    # noqa: E402
import route_summary                                        # noqa: E402

BOARD = os.path.join(os.path.dirname(HERE), 'kicad_files', 'lvds_converter_dualclk_gnd.kicad_pcb')
fails = []


def expect(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        fails.append(what)


def copper(path):
    pcb = parse_kicad_pcb(evidence(path))
    return (sorted((s.net_id, s.layer, s.start_x, s.start_y, s.end_x, s.end_y, s.width) for s in pcb.segments),
            sorted((v.net_id, v.x, v.y, v.size, v.drill) for v in pcb.vias))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        at = lambda name: os.path.join(tmp, name + '.kicad_pcb')                                    # noqa: E731
        copy_board(BOARD, at('in'))
        route = lambda a, b, nets, *more: [sys.executable, '-X', 'utf8', tool('route.py'), at(a), at(b), '--nets', *nets, '--via-cost', '75', *more]        # noqa: E731
        every, flag = ['*', '!/GND'], '--strict-outcome'

        print('a run that joins its nets')
        check(route('in', 'whole', every, flag), accept=True)
        expect(True, 'exit 0 with the flag')

        print('nets that ship broken (--quick 1 leaves some)')
        said = re.findall(r'Ships broken: (\d+) net', check(route('in', 'open', every, '--quick', '1'), accept=True).stdout)
        expect(len(said) == 1 and int(said[0]) > 0, f'exit 0 without the flag, and the run says how many ({said})')
        check(route('in', 'open_said', every, '--quick', '1', flag), refuse=f'{flag}: {said[0]} net(s) ship broken', code=route_summary.SHIPS_BROKEN)
        expect(copper(at('open')) == copper(at('open_said')), 'exit 4 with it, as many, and the same board')

        print('a run the improvement gate rejects (two nets laid again on one layer, with nothing to rip)')
        again = [['/CLK+', '/CLK-'], '--layers', 'B.Cu', '--force-reroute', '--quick', '1', '--max-ripup', '0']
        check(route('whole', 'back', *again), accept=True)
        expect(filecmp.cmp(at('whole'), at('back'), shallow=False), 'exit 0 without the flag, and the output is the input board')
        check(route('whole', 'back_said', *again, flag, '--strict-sizes'),
              refuse=f'{flag}: the improvement gate rejected this run', code=route_summary.SHIPS_THE_INPUT)
        expect(filecmp.cmp(at('whole'), at('back_said'), shallow=False), 'exit 5 with it, beside --strict-sizes too, and the output is the input board')

        print('beside --defer-audits')
        check(route('in', 'none', every, flag, '--defer-audits'), refuse="--strict-outcome needs this step's closing grade", code=2)
        expect(not os.path.exists(at('none')), 'refused before anything is routed')

    print('what outranks what')
    expect(route_summary.outcome_code(True, {'failed': 3}) == route_summary.SHIPS_THE_INPUT, 'the input board given back, whatever the grade of the board thrown away')
    expect(route_summary.outcome_code(False, {'failed': 0}) == 0 == route_summary.outcome_code(False, None), 'nothing broken, or no board to grade: 0')
    print(f"{'FAIL: ' + str(len(fails)) if fails else 'PASS'}: strict outcome")
    return bool(fails)


if __name__ == '__main__':
    sys.exit(main())
