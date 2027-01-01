#!/usr/bin/env python3
"""A bus's loop that did not pass has its held plan laid on the other buses' copper; where the loop then runs again there,
the better of the two lays is the round's (awx/whole_route.py: the_round).

  python3 tests/test_622_held_lay_stands.py

The held plan's lay left one lane open, a pair its round had named itself, and the loop ran again on that copper. It ended with
two lanes open, and that lay was the round's: the first was compared with nothing. The chain is driven with its stages, its
loop and the other bus stood in for, and what the lays leave open pinned:

1. the loop again leaves more lanes open: the held plan's lay is the round's -- its count, its board, and the log says so;
2. the loop again lays nothing at all: the same;
3. the loop again leaves fewer open: its own lay, as before;
4. the two alike by the lay's own key: the loop again's, as before;
5. only single lanes open, named by the round or not: the loop does not run again, they are the step's once every bus has laid.
"""
import contextlib
import io
import json
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import route_bus  # noqa: E402
import whole_route as wr  # noqa: E402

LANES = ['A0', 'A1', 'A2', 'CK_P', 'CK_N']             # (the last two one lane, a pair)
BOARD = ('(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (title_block (title "%s"))\n'
         '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal))\n  (net 0 "")\n'
         + ''.join(f'  (net {i} "{n}")\n' for i, n in enumerate(LANES, 1)) + ')\n')


def write(path, text):
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)


def drive(held, again):
    """(how many nets the round's lay leaves open, whose lay it is, the log) of the chain on a bus of four lanes whose loop does
    not pass and which another bus has laid beside since: its held plan's lay there leaves the nets `held` open, each
    named by the round itself, the loop again's the nets `again` (None: no board)"""
    with tempfile.TemporaryDirectory() as td:
        base, out = os.path.join(td, 'base.kicad_pcb'), os.path.join(td, 'out')
        write(base, BOARD % 'base')

        def run(argv, env, log_path=None, **_k):
            what, code, said = os.path.basename(argv[0]), 0, ''
            opt = lambda k: argv[argv.index(k) + 1]                     # noqa: E731
            if what == 'coherent_nets.py':
                return 0, ','.join(LANES)
            if what == 'bus_ends.py':
                write(argv[1], BOARD % 'the ends')
            elif what == 'whole_solve.py':
                write(argv[1], json.dumps({'proved': True}))
            elif what == 'route_lanes.py':
                first = os.path.basename(os.path.dirname(opt('--plan'))) == 'loop'
                left = held if first else again
                if left is not None:
                    write(opt('--write'), BOARD % ('held' if first else 'again'))
                    said = f'SUMMARY seq: {len(LANES) - len(left)}/{len(LANES)} in band\n'
            elif what == 'check_connected.py':
                left = held if '"held"' in open(argv[1]).read() else again
                code = 1 if left else 0
                said = f'Connectivity issues ({len(left)}):\n' + ''.join(f'  {n} (net 1):\n' for n in left) if left else ''
            elif what == 'check_drc.py':
                write(opt('--json'), json.dumps({'violations': 0, 'by_type': {}}))
            if log_path:
                write(log_path, said)
            return code, said

        def loop(_solve, d, _rounds, _env, _log, try_lay=None):
            os.makedirs(d, exist_ok=True)
            write(os.path.join(d, 'best.json'), '{"i": 1}')
            write(os.path.join(d, 'c1.json'), json.dumps({'cuts': [{'lane': n} for n in held]}))
            write(os.path.join(d, 'p1.json'), '{}')
            write(os.path.join(d, 'p1.audit'), '')
            write(os.path.join(d, 'held_plan.json'), '{}')
            return 3                                                    # (not converging)
        nothing = lambda *_a, **_k: None                                # noqa: E731
        stand = dict(run=run, loop=loop, held_plan=lambda d, _env, i=None: os.path.join(d, 'held_plan.json'),
                     with_ends=lambda _b, nets, _dest, _legs: (nets, [], []), MINI_REROUTE=False,
                     joint_lay_turn=lambda *_a: (None, ['A']), joint_moved_since=lambda *_a: ['A'],
                     joint_final=lambda *_a: ['A'], joint_round_start=nothing, joint_sync=nothing, joint_pos=nothing,
                     joint_publish=nothing)
        was = {k: getattr(wr, k) for k in stand}
        stamp, route_bus.escape_stamp = route_bus.escape_stamp, nothing
        log = io.StringIO()
        try:
            for k, v in stand.items():
                setattr(wr, k, v)
            with contextlib.redirect_stdout(log):
                _code, grade = wr._chain(len(LANES), out, base, 'X', {'JOINT_DIR': td, 'JOINT_BUS': 'B', 'JOINT_PEERS': 'A,B',
                                                                     'JOINT_ORDER': 'A,B', 'JOINT_TURN': '0,0,0'})
        finally:
            route_bus.escape_stamp = stamp
            for k, v in was.items():
                setattr(wr, k, v)
        best = os.path.join(out, 'best.kicad_pcb')
        whose = re.search(r'title "([^"]*)"', open(best).read()).group(1) if os.path.isfile(best) else 'no board'
        return int(re.search(r'open=(\d+)', grade).group(1)), whose, log.getvalue()


BAD, N = [], [0]


def check(what, got, want):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f' -- got {got}, not {want}'))


PAIR, RAN = ['CK_P', 'CK_N'], 'the loop again on the other buses\' laid copper: exit 3'
n, whose, log = drive(PAIR, ['A2', *PAIR])
check('1. the loop again leaves two lanes open, the held plan\'s lay one: that lay is the round\'s', (n, whose, RAN in log), (2, 'held', True))
check('1. ...and the log says so', '(3 open against 2) -- that lay stands' in log, True)
check('2. the loop again lays nothing: the held plan\'s lay is the round\'s', drive(PAIR, None)[:2], (2, 'held'))
check('3. the loop again leaves none open: its own lay', drive(PAIR, [])[:2], (0, 'again'))
check('4. alike by the lay\'s own key: the loop again\'s', drive(PAIR, ['A1', 'A2'])[:2], (2, 'again'))
n, whose, log = drive(['A2'], [])
check('5. a single lane open, one the round named itself: no loop again', (n, whose, RAN in log, 'each a single lane (A2)' in log), (1, 'held', False, True))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
