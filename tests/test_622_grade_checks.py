#!/usr/bin/env python3
"""The DRC a bus's grade asks for, no check run twice for one answer (awx/whole_route.py: check_board, checks).

  python3 tests/test_622_grade_checks.py

Each bus of a group graded the board as it came, the same board for all of them, and its own board twice: the whole of it,
and its nets alone.

1. a board with no violation: its nets' check is not run, and what the board's says stands for it; one with a violation, or
   with a row of its length rules alone: both run, each its own count; no nets asked: no count, on a clean board too;
2. a check that gave nothing: no count, and the nets' check is run;
3. the board as it came: checked once by all that share a run's folder, for its bytes and its project's; a check that gave
   nothing is not kept; without the folder each time.
"""
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import whole_route as wr  # noqa: E402
from kicad_parser import shared_parses  # noqa: E402

BAD, N, ran = [], [0], []


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def run(argv, env, log_path=None, **_k):
    """check_drc, of a board whose text is what it finds: {'all': [types], 'nets': [types]}"""
    says = json.load(open(argv[1])) if argv[-1] != '--nets' else None          # (--nets with no net: a usage error)
    ran.append('nets' if '--nets' in argv else 'all')
    with open(log_path, 'w') as f:
        f.write(f'{ran[-1]} of {argv[1]}')
    if says is not None:
        its = says[ran[-1]]
        with open(argv[argv.index('--json') + 1], 'w') as f:
            json.dump({'violations': len(its), 'by_type': {t: its.count(t) for t in its}, 'items': []}, f)


wr.run = run
with tempfile.TemporaryDirectory() as tmp:
    at = lambda name: os.path.join(tmp, name)          # noqa: E731

    def board(says, name='b.kicad_pcb'):
        with open(at(name), 'w') as f:
            json.dump(says, f)
        return at(name)

    def asked(path, *nets):
        ran.clear()
        return wr.checks(path, [(at(f'{k}.json'), at(f'{k}.log'), more) for k, more in (('board', ()), ('bus', ('--nets', *nets)))], {})
    # 1.
    got = asked(board({'all': [], 'nets': []}), 'A')
    check('1. no violation on the board: one check', got == [(0, 0), (0, 0)] and ran == ['all'], (got, ran))
    check('1. ...its words stand for the nets\'', open(at('bus.log')).read() == open(at('board.log')).read() and wr.drc_count(at('bus.json')) == (0, 0))
    got = asked(board({'all': [], 'nets': []}))
    check('1. ...of no nets: no count', got == [(0, 0), (None, 0)] and ran == ['all', 'nets'], (got, ran))
    got = asked(board({'all': ['track-track'] * 3, 'nets': ['track-track']}), 'A')
    check('1. three, one of the nets\': two checks', got == [(3, 0), (1, 0)] and ran == ['all', 'nets'], (got, ran))
    row = wr.LENGTH_ROWS[0]
    got = asked(board({'all': [row, row], 'nets': [row]}), 'A')
    check('1. rows of the length rules alone: two checks', got == [(0, 2), (0, 1)] and ran == ['all', 'nets'], (got, ran))
    # 2.
    got = asked(board(None), 'A')
    check('2. a check that gave nothing: no count, not the last one\'s', got == [(None, 0), (None, 0)] and ran == ['all', 'nets'], (got, ran))
    # 3.
    in_, once = board({'all': ['via-via'], 'nets': []}, 'in.kicad_pcb'), lambda path=None: wr.checks(path or in_, [(at('in.json'), at('in.log'), ())], {}, True)
    ran.clear()
    check('3. no folder: each time', [once(), once()] == [[(1, 0)]] * 2 and len(ran) == 2, ran)
    with shared_parses(at('parses')):
        ran.clear()
        check('3. the board as it came: once', [once(), once(), once(board(json.load(open(in_)), 'copy.kicad_pcb'))] == [[(1, 0)]] * 3 and len(ran) == 1, ran)
        check('3. ...its words for each', open(at('in.log')).read() == f'all of {in_}')
        with open(at('in.kicad_pro'), 'w') as f:
            f.write('{}')
        check('3. ...again for another project', once() == [(1, 0)] and len(ran) == 2, ran)
        board(None, 'in.kicad_pcb')
        check('3. one that gave nothing is not kept', [once(), once()] == [[(None, 0)]] * 2 and len(ran) == 4, ran)
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
