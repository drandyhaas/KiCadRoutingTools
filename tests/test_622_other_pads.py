#!/usr/bin/env python3
"""The pads of a bus's nets that lie on none of its parts are joined inside the bus step (awx/route_bus.py: _other_pads).

  python3 tests/test_622_other_pads.py

A bus's lanes join its own parts. The resistor a clock ends on, a second chip on the same line or a test connector was left to the chain's route step: on eight of 36 boards with a bus the step
handed on 1 to 4 of its nets with such a pad bare.

A chip U1 with two lanes to J1, laid; R1 on the first lane's net, off the bus; and U2, whose one line to R2 is no bus's and not laid yet:

1. R1's pad is joined, by copper of its net alone, and by the way it has in the plan of all nets: route.py is not asked for it by itself; both lanes lie as they lay; U2's line is as it was,
   and the board's record names what was asked and joined;
2. where every pad is joined the board and its summary are handed on as they came, and route.py is not asked;
3. a net in two pieces of two pads each: the piece on the bus's parts is the net, and the other one is joined to it (pad_join took either for the rest of the net, and joined nothing);
4. what the way shuts in is asked for WITH it, on the board without that way, and laid too: here the grade names U2's pad walled in the first time;
4b. a net that the plan has no whole route for is asked of route.py by itself, as the board stands;
5. where the board grades worse all the same the way is not kept, and the record says why;
6. of two such nets one shuts U2's pad in however often that is asked for with them: the other is laid as it was, without the one, and nobody is asked for a net by itself; where that is no better
   either neither is laid. Where their ways together break a rule each is asked for by itself.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
os.environ.pop('AWX_RULES', None)
import route_bus as RB  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from test_circuit_record import board, pad, part  # noqa: E402

FAILS = []
SIZES = dict(track_width=0.2, fanout_track_width=0.2, via_size=0.45, via_drill=0.2, clearance=0.2)
track = lambda x0, y0, x1, y1, net: f'\t(segment (start {x0} {y0}) (end {x1} {y1}) (width 0.2) (layer "F.Cu") (net "{net}"))\n'        # noqa: E731
LANES = [track(5, 9, 20, 9, 'A'), track(5, 10, 20, 10, 'B')]
PARTS = [part('U1', 5, 9, [pad(1, 0, 0, 'A', (0.5, 0.5)), pad(2, 0, 1, 'B', (0.5, 0.5))]), part('J1', 20, 9, [pad(1, 0, 0, 'A', (0.5, 0.5)), pad(2, 0, 1, 'B', (0.5, 0.5))]),
         part('R1', 25, 5, [pad(1, 0, 0, 'A'), pad(2, 0, 1.2, 'N')]), part('U2', 23, 7, [pad(1, 0, 0, 'X')]), part('R2', 27, 7, [pad(1, 0, 0, 'X'), pad(2, 0, 1.2, 'N')])]


def ok(what, cond, detail=''):
    print(('ok   ' if cond else 'FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def copper(path):
    """{net: its tracks and vias} of a board"""
    with contextlib.redirect_stdout(io.StringIO()):
        b = parse_kicad_pcb(path)
    out = {}
    for s in b.segments:
        out.setdefault(b.nets[s.net_id].name, set()).add((*sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3)))), s.layer, s.width))
    for v in b.vias:
        out.setdefault(b.nets[v.net_id].name, set()).add((round(v.x, 3), round(v.y, 3), v.size))
    return out


def joined(path, net):
    """whether every pad of a net hangs together"""
    from net_rescue import _net_component_info
    with contextlib.redirect_stdout(io.StringIO()):
        b = parse_kicad_pcb(path)
        return len(_net_component_info(b, next(i for i, n in b.nets.items() if n.name == net))[2]) == 1


def stage(td, name, more=(), grades=None, asked=None, plan=True):
    """_other_pads on the board with its lanes and the parts and tracks MORE: (the board it was given, the one it hands on, its summary, what it said). GRADES: what board_grade says in turn,
    {'walled', 'drc'} of it changed; ASKED: the nets route.py was asked for by themselves, and on which board; PLAN False: the plan of all nets has no route for them"""
    given = board(td, name + '_given', [*PARTS, *more])
    laid = board(td, name + '_laid', [*PARTS, *more, *LANES])
    js, work = laid[:-len('.kicad_pcb')] + '.summary.json', os.path.join(td, name)
    with open(js, 'w', encoding='utf-8') as f:
        json.dump(dict(routed=['A', 'B'], refused={}), f)
    said, real, alone, start, turn = [], RB.board_grade, RB.route_alone, RB.plan_boxed_start, [0]

    def grade(*a, **k):
        g = real(*a, **k)
        its = grades[min(turn[0], len(grades) - 1)] if grades and k.get('tag', '').startswith('others') else {}
        turn[0] += bool(k.get('tag', '').startswith('others'))
        return dict(g, **({'walled': dict(g['walled'], walled=its['walled'])} if 'walled' in its else {}), **({'drc': dict(g['drc'], n=its['drc'])} if 'drc' in its else {}))

    def route(b, to, nets, *a):
        if asked is not None:
            asked.append((sorted(nets), os.path.basename(b)))
        return alone(b, to, nets, *a)

    def planned(path, **k):
        answer = start(path, **k)
        if not plan:
            answer.copper = dict
        return answer
    RB.board_grade, RB.route_alone, RB.plan_boxed_start = grade, route, planned
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            sj = dict(buses=[dict(src='U1', dest='J1', exit=0, summary=js)], grade=real(given, laid, [('U1', ['J1'], ['A', 'B'])], work, log=lambda *_a: None))
            with RB._installed(RB._standing_sizes(given, sj, SIZES)[0]):
                out, _js, sj_new = RB._other_pads(given, laid, js, sj, [('U1', 'J1')], said.append, SIZES)
    finally:
        RB.board_grade, RB.route_alone, RB.plan_boxed_start = real, alone, start
    return laid, out, sj_new, ' '.join(said)


def main():
    with tempfile.TemporaryDirectory(prefix='other_pads_') as td:
        asked = []
        laid, out, sj, said = stage(td, 'one', asked=asked)
        was, now = copper(laid), copper(out)
        ok("1. the resistor's pad off the bus is joined", not joined(laid, 'A') and joined(out, 'A') and sj['other_pads']['asked'] == {'A': ['R1.1']} and sj['other_pads']['joined'] == ['A'] and not asked,
           (sj.get('other_pads'), said, asked))
        ok('1. ...both lanes as they lay, no other net with a track more', was['A'] < now['A'] and now['B'] == was['B'] and set(now) == {'A', 'B'}, (was, now))
        ok('1. ...and said, the board clean', '1 pad(s) of 1 net(s)' in said and sj['grade']['open'] == [] and sj['grade']['drc']['n'] == 0, said)
        asked = []
        laid, out, sj, said = stage(td, 'whole', [track(20, 9, 24, 5, 'A'), track(24, 5, 25, 5, 'A')], asked=asked)
        ok('2. all joined already: handed on as it came, nobody asked', out == laid and not asked and 'other_pads' not in sj and not said, (out, asked, said))
        laid, out, sj, said = stage(td, 'two', [part('R3', 25, 3, [pad(1, 0, 0, 'A')]), track(25, 3, 25, 5, 'A')])
        ok('3. two pieces of two pads: the one off the bus is joined to the other', joined(out, 'A') and sj['other_pads']['asked'] == {'A': ['R1.1', 'R3.1']} and copper(out)['A'] > copper(laid)['A'], (sj.get('other_pads'), said))
        asked = []
        laid, out, sj, said = stage(td, 'shut', grades=[dict(walled=['U2.1']), {}], asked=asked)
        ok("4. what the way shuts in is asked for with it, on the board without that way, and its own way laid too", asked == [(['A', 'X'], 'shut_laid.kicad_pcb')]
           and joined(out, 'A') and joined(out, 'X') and copper(out)['B'] == copper(laid)['B'], (asked, sj.get('other_pads'), said))
        asked = []
        laid, out, sj, said = stage(td, 'alone', asked=asked, plan=False)
        ok('4b. with no whole route in the plan it is asked for by itself', asked == [(['A'], 'alone_laid.kicad_pcb')] and joined(out, 'A') and copper(out)['B'] == copper(laid)['B'], (asked, said))
        two, shut = [part('R4', 12, 15, [pad(1, 0, 0, 'B')])], dict(walled=['U2.1'])
        asked = []
        laid, out, sj, said = stage(td, 'some', two, grades=[shut, shut, {}], asked=asked)
        ok('6. the net whose way shuts the pad in stays out, the other is joined as it was laid', joined(out, 'B') and copper(out).get('A') == copper(laid)['A'] and 'X' not in copper(out) and sj['other_pads']['joined'] == ['B']
           and sj['other_pads']['left'] == {'R1.1': 'the board grades worse with its way'} and RB._group_key(sj) == (0, 0, 0), (sj.get('other_pads'), said))
        ok('6. ...nobody asked for one by itself', asked == [(['A', 'B', 'X'], 'some_laid.kicad_pcb')], asked)
        asked = []
        laid, out, sj, said = stage(td, 'neither', two, grades=[shut], asked=asked)
        ok('6. ...no better without it: neither is laid', len(asked) == 1 and out == laid and sj['other_pads']['joined'] == [] and sorted(sj['other_pads']['left']) == ['R1.1', 'R4.1'], (asked, sj.get('other_pads'), said))
        asked = []
        laid, out, sj, said = stage(td, 'each', two, grades=[dict(drc=1), {}], asked=asked)
        ok('6. ...a rule broken together: each by itself', asked == [(['A'], 'each_laid.kicad_pcb'), (['B'], '2_joined.kicad_pcb')] and joined(out, 'A') and joined(out, 'B') and sj['other_pads']['left'] == {},
           (asked, sj.get('other_pads'), said))
        laid, out, sj, said = stage(td, 'worse', grades=[dict(drc=1)])
        ok('5. a board that grades worse for it is not kept, and it says so', out == laid and sj['other_pads']['joined'] == [] and list(sj['other_pads']['left']) == ['R1.1'] and 'grades worse' in said, (sj.get('other_pads'), said))
    print(f'\n{"PASS" if not FAILS else "FAIL"}: {len(FAILS)} failure(s)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
