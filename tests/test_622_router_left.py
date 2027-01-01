#!/usr/bin/env python3
"""A bus's lay on the other buses' copper that leaves only SINGLE lanes open, and no violation, leaves them to the
group's router -- no loop again on that copper (awx/whole_route.py: router_left; route_bus.bus_leftovers).

  python3 tests/test_622_router_left.py

The loop again on the other buses' copper re-solves the whole bus for the few lanes a lay left open. A single net
left open is the group's router's once every bus has laid: route.py lays it on the group's board, every lane held,
narrowing that net alone where it must. A pair's lane is not: route.py lays a net, not a coupled pair.

1. a lay with single lanes open and no violation: those lanes, named;
2. ...not where one open lane is a pair's (either leg open);
3. ...not where the lay made a violation;
4. ...not a lay with nothing open, nor no lay at all;
5. TWO BUSES' NETS MEETING on the merged board: the net of the bus LATER in the standing order is given back -- the
   copper the step laid it taken off, the earlier bus's net and every other net's as they were (negotiated_buses.
   give_back); with no standing order given, neither (named, as before);
6. a violation of no bus's net, one by itself at the board's edge or two with one another: each net whose copper the step laid there is given back, none for what the
   board came with; and the merged board's check names them beside the buses' meetings and does not count them (conflicts).
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
BOARD = os.path.join(ROOT, 'kicad_files', 'qfn_interior_pads.kicad_pcb')
if not os.path.isfile(BOARD):
    raise SystemExit(f'BROKEN TEST: no board {BOARD}')

import whole_route as wr  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


LEGS = {'A0': ('A0',), 'A1': ('A1',), 'A2': ('A2',), 'CLK': ('CLK_P', 'CLK_N')}
lay = lambda open_, drc=0: dict(open=len(open_), open_nets=list(open_), drc=drc)  # noqa: E731

check('1. single lanes open, no violation: the router\'s, named', wr.router_left(lay(['A0', 'A2']), LEGS) == ['A0', 'A2'],
      wr.router_left(lay(['A0', 'A2']), LEGS))
check('2. ...not with a pair\'s leg open', wr.router_left(lay(['A0', 'CLK_N']), LEGS) is None)
check('2. ...nor with both legs open', wr.router_left(lay(['CLK_P', 'CLK_N']), LEGS) is None)
check('3. ...not where the lay made a violation', wr.router_left(lay(['A0'], drc=1), LEGS) is None)
check('4. ...not a lay with nothing open, nor none at all',
      wr.router_left(lay([]), LEGS) is None and wr.router_left(None, LEGS) is None)

# 5. two buses' nets meeting: the later bus's net given back
import negotiated_buses as nb  # noqa: E402
from copy_board import copy_board  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
SEG = """	(segment
		(start {x0} {y0})
		(end {x1} {y1})
		(width 0.1)
		(layer "B.Cu")
		(net "{net}")
		(uuid "{u}")
	)
"""
with tempfile.TemporaryDirectory() as td:
    board = os.path.join(td, 'in.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(BOARD, board)
    txt = open(board, encoding='utf-8').read()
    laid = (SEG.format(x0=2, y0=2, x1=4, y1=2, net='INT1', u='00000000-0000-0000-0000-00000000aa01')
            + SEG.format(x0=3, y0=1.95, x1=3, y1=4, net='INT2', u='00000000-0000-0000-0000-00000000aa02'))
    end = txt.rstrip().rfind(')')

    def merged(name):
        o_ = os.path.join(td, name)
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(board, o_)
        open(o_, 'w', encoding='utf-8').write(txt[:end] + laid + txt[end:])
        return o_
    cj = os.path.join(td, 'conflicts.json')
    json.dump([{'type': 'segment-segment', 'net1': 'INT1', 'bus1': 'A', 'net2': 'INT2', 'bus2': 'B', 'layer': 'B.Cu',
                'at': [3, 2]}], open(cj, 'w'))
    nets_on = lambda p_: sorted({n.name for n in (lambda q: [q.nets[s_.net_id] for s_ in q.segments])(  # noqa: E731
        parse_kicad_pcb(p_)) if n.name in ('INT1', 'INT2')})
    o1 = merged('o1.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        g1 = nb.give_back(o1, board, cj, log=lambda *a: None, order=['A', 'B'])
        left1 = nets_on(o1)
    check('5. two buses\' nets meeting: the later bus\'s net given back, the earlier\'s kept',
          g1 == ['INT2'] and left1 == ['INT1'], (g1, left1))
    o2 = merged('o2.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        g2 = nb.give_back(o2, board, cj, log=lambda *a: None, order=['B', 'A'])
        left2 = nets_on(o2)
    check('5. ...the standing order the other way, the other net', g2 == ['INT1'] and left2 == ['INT2'], (g2, left2))
    o3 = merged('o3.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        g3 = nb.give_back(o3, board, cj, log=lambda *a: None)
        left3 = nets_on(o3)
    check('5. ...no standing order given: neither, both named as before', g3 == [] and left3 == ['INT1', 'INT2'],
          (g3, left3))

    # 6. a violation of no bus's net
    def alone(name, net2, at):
        json.dump([{'type': 'segment-board-edge', 'net1': 'INT1', 'bus1': None, 'net2': net2, 'bus2': None, 'layer': 'B.Cu', 'at': at}], open(cj, 'w'))
        o_ = merged(name)
        with contextlib.redirect_stdout(io.StringIO()):
            return nb.give_back(o_, board, cj, log=lambda *a: None, order=['A', 'B']), nets_on(o_)
    got = alone('o4.kicad_pcb', '', [2.1, 2.0]), alone('o5.kicad_pcb', 'INT2', [3, 1.97]), alone('o6.kicad_pcb', 'INT2', [20, 20])
    check('6. one net at the board\'s edge: given back; two nets too near one another: both; where the step laid nothing: none',
          got == ((['INT1'], ['INT2']), (['INT1', 'INT2'], []), ([], ['INT1', 'INT2'])), got)
    o7, run = merged('o7.kicad_pcb'), nb.subprocess.run

    def checked(argv, **_kw):
        json.dump({'items': [dict(type='via-board-edge', net1='INT1', via_loc=[2, 2]), dict(type='segment-segment', net1='INT2', net2='INT1', closest_pt1=[3, 2]),
                             dict(type='segment-segment', net1='LANE', net2='INT1', closest_pt1=[3, 2]), dict(type='segment-hole', net1='LANE', net2='<no net>', closest_pt1=[1, 1]),
                             dict(type='skew-out-of-range', net1='INT1', net2='INT2')]}, open(argv[argv.index('--json') + 1], 'w'))
    try:
        nb.subprocess.run = checked
        n_ = nb.conflicts(o7, {'LANE': 'A'}, cj, log=lambda *a: None)
    finally:
        nb.subprocess.run = run
    rows = [(r_['net1'], r_['bus1'], r_['net2'], r_['bus2']) for r_ in json.load(open(cj))]
    check('6. ...the merged board\'s check: the bus\'s meeting counted, those of no bus\'s net named after it, a lane\'s own and a length\'s not',
          n_ == 1 and rows == [('LANE', 'A', 'INT1', None), ('INT1', None, '', None), ('INT2', None, 'INT1', None)], (n_, rows))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
