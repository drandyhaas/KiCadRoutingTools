#!/usr/bin/env python3
"""In the plugin a retry lap takes off all of this run's copper it took, whichever list the run adds it by (route.py: _withdraw_own_copper).

  python3 tests/test_lap_takes_the_plans_copper_too.py

The plugin removes first and adds after. A track the run has laid and a lap has taken off again must therefore leave the lists the run adds
copper by; put on the removal lists it is removed before it is there, and added. The merges looked at the nets' results alone. Copper outside
any net's result (a stub's layer-swap via and connector, the plan's supply vias and the routes it kept as far as they reach) stayed, and
shorted the net the lap had routed there.

1. the withdrawal: out of the results and out of the lists beside them, those kept as the same lists; what this run did not lay is handed back;
2. a real lap on a board where B can only be joined through two walls of net A, one laid by this run and held in those lists, one on the
   given board: what the plugin would build has no A left where B runs, and only the given one is on the removal list;
3. both of the plugin's merges, the lap's and the pours' repair's, go through it;
4. what the clean-up took off the run's own board leaves the change-set too (cleanup_pipeline.change_set_only_copper), as the command line takes
   it out of its written file: by value and one for one, within the run's nets, drawn copper never.
"""
import ast
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import route                                                                       # noqa: E402
from geometry_utils import segment_to_segment_distance                              # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb                             # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def seg(a, b, net=1):
    return Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=0.3, layer='F.Cu', net_id=net)


def via(x, y, net=1):
    return Via(x=x, y=y, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=net)


def pcb_text():
    """A has a pad above and one below, B one on the left and one on the right"""
    pads = ''.join(f' (footprint "t:P" (layer "F.Cu") (uuid "{r}") (at {x} {y}) (property "Reference" "{r}" (at 0 0 0) (layer "F.SilkS"))\n'
                   f'  (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu") (net {n} "{"AB"[n - 1]}") (uuid "p{r}")))\n'
                   for r, x, y, n in (('R1', 5, 1, 1), ('R2', 5, 19, 1), ('R3', 1, 10, 2), ('R4', 19, 10, 2)))
    return ('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n'
            ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (net 0 "") (net 1 "A") (net 2 "B")\n' + pads
            + ' (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts") (uuid "e"))\n)\n')


def main():
    # ---- 1
    a, b, c, given = seg((0, 0), (1, 0)), seg((1, 0), (2, 0)), seg((2, 0), (3, 0)), seg((3, 0), (4, 0))
    v, w, old = via(0, 0), via(1, 0), via(2, 0)
    rd = {'results': [{'new_segments': [a, c], 'new_vias': [v]}, {'new_segments': None}], 'all_swap_segments': [b, c], 'all_swap_vias': [w, v]}
    held, held_v = rd['all_swap_segments'], rd['all_swap_vias']
    back = route._withdraw_own_copper(rd, [a, b, given], [v, w, old])
    check('1. out of the results and out of the lists beside them', ([x is c for x in rd['results'][0]['new_segments']], rd['results'][0]['new_vias'],
                                                                     [x is c for x in rd['all_swap_segments']], rd['all_swap_vias']) == ([True], [], [True], []), rd)
    check('1. ...which are still the same lists (the run holds them)', rd['all_swap_segments'] is held and rd['all_swap_vias'] is held_v)
    check('1. ...and what this run did not lay is handed back', [len(x) for x in back] == [1, 1] and back[0][0] is given and back[1][0] is old, back)

    # ---- 2
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'a.kicad_pcb')
        with open(f, 'w', encoding='utf-8') as fh:
            fh.write(pcb_text())
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(f)
            given = seg((10, 0.8), (10, 19.2))
            wall = [seg((5, 1), (5, 8)), seg((5, 8), (5, 19))]
            mid = via(5, 15)
            pcb.segments += [given] + wall
            pcb.vias.append(mid)
            rd = route._empty_results_data()
            rd['all_swap_segments'], rd['all_swap_vias'], rd['results'] = [wall[1]], [mid], [{'new_segments': [wall[0]], 'new_vias': []}]
            # (a lap of the plugin: nested, on the run's own board, with the right to pull out the net in the way)
            _ok, _fail, _t, lap = route.batch_route(
                f, '', ['B'], layers=['F.Cu'], track_width=0.3, clearance=0.2, via_size=0.6, via_drill=0.3, grid_step=0.1,
                board_edge_clearance=0.3, rip_existing_nets=['A'], final_reconcile=False, return_results=True, pcb_data=pcb)
            took = lap['segments_to_remove']
            assert all(any(s is x for s in took) for x in (wall[1], given)), 'BROKEN TEST: the lap did not take the two walls out'
            rd['results'].extend(lap['results'])
            back = route._withdraw_own_copper(rd, took, lap['vias_to_remove'])
            rd['segments_to_remove'].extend(back[0])
            rd['vias_to_remove'].extend(back[1])
            segs, vias = route._write_model_copper({1: [given]}, {}, rd)
        mine, theirs = segs.get(1, []), segs.get(2, [])
        touch = [(s.start_y, s.end_y) for s in mine for t in theirs if s.layer == t.layer and segment_to_segment_distance(
            s.start_x, s.start_y, s.end_x, s.end_y, t.start_x, t.start_y, t.end_x, t.end_y) < (s.width + t.width) / 2]
        check('2. the lap joins B', bool(theirs))
        check('2. the board the plugin builds has no track of A across it', not touch, touch)
        gone = took + lap['vias_to_remove']
        check('2. ...nor any other copper the lap took', not [x for x in mine + vias.get(1, []) if any(x is g for g in gone)], (len(mine), len(gone)))
        check('2. ...and of what it took only the given board\'s own is on the removal list', [s is given for s in rd['segments_to_remove']] == [True],
              len(rd['segments_to_remove']))

    # ---- 3
    with open(os.path.join(ROOT, 'py_router', 'route.py'), encoding='utf-8') as fh:
        tree = ast.parse(fh.read())
    run = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'batch_route')
    calls = [n for n in ast.walk(run) if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == '_withdraw_own_copper']
    check('3. both of the plugin\'s merges go through it, and the comparison of 4', len(calls) == 3, len(calls))

    # ---- 4
    from types import SimpleNamespace
    from cleanup_pipeline import change_set_only_copper
    kept, twin, gone_, far, art = seg((0, 0), (1, 0)), seg((1, 0), (0, 0)), seg((1, 0), (2, 0)), seg((0, 5), (1, 5), 2), seg((0, 9), (1, 9))
    art.graphic = True
    held = SimpleNamespace(segments=[seg((0, 0), (1, 0))], vias=[via(0, 0)])
    got = change_set_only_copper({1: [kept, twin, gone_, art], 2: [far]}, {1: [via(0, 0), via(1, 0)]}, held, {1})
    check('4. the copper the run\'s own board does not hold: by value, of two alike one', [x is y for x, y in zip(got[0], (twin, gone_))] == [True, True]
          and len(got[0]) == 2 and [(x.x, x.y) for x in got[1]] == [(1, 0)], got)

    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    raise SystemExit(main())
