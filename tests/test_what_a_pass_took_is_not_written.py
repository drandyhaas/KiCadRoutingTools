#!/usr/bin/env python3
"""Copper that a cleanup pass took off the board is on no list of what is written.

What the plan of a run lays before the search -- a supply pad's tap, a route as
far as it reaches -- and the connector of a swapped stub are written from lists
of their own (all_swap_segments / all_swap_vias), not from the nets' results.
The cleanup passes know the run's copper by the results, so a piece of such a
track that a pass joined to the next one, or cut off, was handed back as the
input's, to be stripped there, and stayed on the list that adds it: the command
line wrote it and took it out of the file again at the end ("no pass accounted
for them"), and the plugin was told to strip it off a board that never had it.

The board: net A's two pads, 10 mm apart. A stand-in for the plan lays the first
4 mm between them in four pieces; the search does the rest, and the pass that
joins the pieces of a straight track makes one of them.

    python3 tests/test_what_a_pass_took_is_not_written.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, p))
os.environ['KICAD_PLAN_TOGETHER'] = '1'

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(what)


def main():
    import plan_together
    import route
    from improvement_gate import copper_item_key
    from kicad_parser import Segment, parse_kicad_pcb
    from test_plane_tap_transaction import write_board

    def plan(pcb, config, _nets, **_k):
        a = next(i for i, n in pcb.nets.items() if n.name == 'A')
        laid = [Segment(start_x=x, start_y=10.0, end_x=x + 1, end_y=10.0, width=0.15, layer='F.Cu', net_id=a)
                for x in (5.0, 6.0, 7.0, 8.0)]
        config._planned_parts = {a: {'new_segments': laid, 'new_vias': []}}
    plan_together.plan_run = plan

    with tempfile.TemporaryDirectory() as d:
        src, out, log = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'out.kicad_pcb'), io.StringIO()
        write_board(src, [('A1', 5, 10, 'A', 'F.Cu', .5, .5), ('A2', 15, 10, 'A', 'F.Cu', .5, .5)], [], [])
        run = dict(layers=['F.Cu', 'B.Cu'], track_width=0.15, clearance=0.15, grid_step=0.1)
        with contextlib.redirect_stdout(log):
            pcb = parse_kicad_pcb(src)
            got = route.batch_route(src, '', ['A'], pcb_data=pcb, return_results=True, **run)[-1]
            route.batch_route(src, out, ['A'], **run)
            written = parse_kicad_pcb(out)
    board = {copper_item_key(s) for s in pcb.segments}
    added = [s for r in got['results'] for s in r.get('new_segments') or []] + got['all_swap_segments']
    ok('the pass joined the four pieces: the fixture is the case', 'route(s) kept as far as they reach laid' in
       log.getvalue() and copper_item_key(Segment(5.0, 10.0, 6.0, 10.0, .15, 'F.Cu', 1)) not in board, str(sorted(board)))
    ok('the plugin is told to add what is on the board and no more',
       sorted(map(copper_item_key, added)) == sorted(board), f'{sorted(map(copper_item_key, added))} v {sorted(board)}')
    ok('and to take nothing of it off its own', not got.get('segments_to_remove'), str(got.get('segments_to_remove')))
    ok('the file holds the same, with nothing to reconcile', 'Output reconcile' not in log.getvalue()
       and {copper_item_key(s) for s in written.segments} == board, str(len(written.segments)))
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
