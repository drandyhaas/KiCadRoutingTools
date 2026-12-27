#!/usr/bin/env python3
"""A route that reaches a boxed pad through a via OFF the pad is welded to that via, not to the pad's centre.

The via-in-pad unblock may find room only beside the pad (#535): it then lays the via and a stub from it to the pad,
found round whatever lies between. The route begins or ends on the via -- and was still welded to the pad's centre, by a
straight connector no obstacle map was asked about. Where other copper lay between, the terminal gate refused the whole
route; where that copper was a phase-3 retry's, in flight and not yet in pcb_data, the gate did not see it, the connector
shipped as a short across it, and the loop prune took the stub away as the longer of two joins. (A two-layer board whose
top is poured: two signals crossing on the bottom, KiCad's tracks_crossing.)

Fixture: P1, a 0.3 mm pad in a pocket of another net's tracks, too narrow for the run's via; a bar of that net reaches
from the pocket's wall across the line from the pad to the pocket's free end. --same-net-pad-clearance keeps the via off
the pad.

1. a 2-pad route (it never had the connector), 2. a multipoint net's main route, 3. a tap into P1: each is routed through the via off the pad, joins
   the pads by the copper it carries, and none of that copper lies nearer other copper than the clearance;
4. the same with the bar in flight instead of on the board;
5. the terminal gate alone: another net's track in flight across a terminal connector is a short, the net's own is none,
   and neither is one on another layer, nor once the window is closed.

    python3 tests/test_escape_via_weld.py
"""
import contextlib
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'tests', 'oracle'))

import constraint_agreement as ca                                                          # noqa: E402
import fab_tiers                                                                           # noqa: E402
import single_ended_routing as ser                                                         # noqa: E402
from connectivity import get_multipoint_net_pads                                           # noqa: E402
from geometry_utils import segment_to_segment_distance                                     # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb                                          # noqa: E402
from obstacle_map import (add_segments_list_as_obstacles, build_base_obstacle_map)         # noqa: E402
from plane_pad_tap import pop_inflight_copper, push_inflight_copper                        # noqa: E402
from routing_config import GridRouteConfig                                                 # noqa: E402
from test_terminal_gate_uncommits_unblock_via import FAILS, check, quiet, section, written_connects  # noqa: E402

X, Y = 26.05, 20
# (the chamber's edges stand 0.5 mm from the pad's centre; its exit, 0.42 mm wide at the end of the bar, passes a 0.15 mm
# track 0.3 mm right of the pad: on the stub's 0.05 mm grid, not on the run's of 0.1)
CHAMBER = [(X - .6, Y - .6, X + .6, Y - .6), (X + .6, Y - .6, X + .6, Y + .4), (X - .6, Y + .4, X - .6, Y - .6)]
BAR = (X - .6, Y + .4, X - .02, Y + .4)
FAR, P3, P1 = ('P2', 5, 20, 0.6), ('P3', 20, 20, 0.6), ('P1', X, Y, 0.3)


def fixture(pads, in_flight=False):
    """(the board, its config, its map, the bar when it is in flight, else None)"""
    with tempfile.TemporaryDirectory() as td:
        board = os.path.join(td, 'chamber.kicad_pcb')
        ca.write_board(board, vias=[], segments=[(a, b, c, d, 0.2, 'F.Cu', 1) for a, b, c, d in
                                                 CHAMBER + ([] if in_flight else [BAR])],
                       footprints=[dict(ref=r, x=x, y=y, net_id=2, net_name='B', size=s) for r, x, y, s in pads])
        pcb = parse_kicad_pcb(board)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.15, clearance=0.1, grid_step=0.1, via_size=0.9,
                          via_drill=0.4, same_net_pad_clearance=0.1)
    obstacles = build_base_obstacle_map(pcb, cfg, [2], static_base=True)
    bar = None
    if in_flight:       # (as phase 3 tells a re-route of a retry's copper: stamped, and registered)
        bar = Segment(*BAR, 0.2, 'F.Cu', 1)
        add_segments_list_as_obstacles(obstacles, [bar], cfg)
        push_inflight_copper(pcb, [bar], [])
    return pcb, cfg, obstacles, bar


def judge(pcb, bar, got, log):
    """the checks of one route: GOT its result, the copper it carries"""
    ok = bool(got) and not got.get('failed')
    check('the pad was reached through a via off it', 'off-pad escape stub' in log)
    check('routed', ok, '' if ok else log.strip().splitlines()[-1][:150])
    if not ok:
        return
    check('its copper joins the pads', written_connects(pcb, got)[0] and not got.get('failed_pads_info'))
    other = [s for s in pcb.segments if s.net_id == 1] + ([bar] if bar else [])
    room = min(segment_to_segment_distance(s.start_x, s.start_y, s.end_x, s.end_y, o.start_x, o.start_y, o.end_x, o.end_y)
               - (s.width + o.width) / 2 for s in got['new_segments'] for o in other if s.layer == o.layer)
    check('clear of the chamber and the bar', room > 0.1 - 2e-3, f'{room:.3f} mm')


def main():
    fab_tiers.set_escalation_policy('fab')
    for title, in_flight in (('the bar on the board', False), ('4. the bar in flight', True)):
        section(('1. a 2-pad route, ' if not in_flight else '') + title)
        pcb, cfg, obstacles, bar = fixture([P3, P1], in_flight)
        judge(pcb, bar, *quiet(ser.route_net_with_obstacles, pcb, 2, cfg, obstacles))
        # (the longest edge is the main route: into P1 with P2 near it, to P2 with P1 left for a tap)
        for name, pads in (('2. a main route', [P1, P3, ('P2', 18, 20, 0.6)]), ('3. a tap', [FAR, P3, P1])):
            section(f'{name}, {title}')
            pcb, cfg, obstacles, bar = fixture(pads, in_flight)
            got, log = quiet(ser.route_multipoint_main, pcb, 2, cfg, obstacles, get_multipoint_net_pads(pcb, 2, cfg))
            check('fixture: the pad is reached by this part of the route', ('off-pad escape stub' in log) == name.startswith('2'))
            if got and not got.get('failed'):
                got, more = quiet(ser.route_multipoint_taps, pcb, 2, cfg, obstacles, got)
                log += more
            judge(pcb, bar, got, log)
    section('5. the gate')
    pcb, cfg, _obstacles, _bar = fixture([P3, P1], True)
    pcb._inflight_copper = []
    line = lambda: Segment(X, Y, X, Y + 1, 0.15, 'F.Cu', 2)                                  # noqa: E731
    hard = lambda: len(ser._neck_terminal_grazes([line()], [(X, Y), (X, Y + 1)], pcb, 2, cfg)[1])  # noqa: E731
    seen = {}
    for what, layer, net in (("another net's", 'F.Cu', 1), ("the net's own", 'F.Cu', 2), ('on the other layer', 'B.Cu', 1)):
        token = push_inflight_copper(pcb, [Segment(*BAR, 0.2, layer, net)], [])
        seen[what] = hard()
        pop_inflight_copper(pcb, token)
    seen['window closed'] = hard()
    check('a short for another net alone, on that layer, while the window is open',
          seen == {"another net's": 1, "the net's own": 0, 'on the other layer': 0, 'window closed': 0}, f'{seen}')
    if FAILS:
        print(f'\nFAIL: {len(FAILS)} check(s): ' + '; '.join(FAILS))
        return 1
    print('\nALL CHECKS PASSED')
    return 0


if __name__ == '__main__':
    with contextlib.suppress(BrokenPipeError):
        raise SystemExit(main())
