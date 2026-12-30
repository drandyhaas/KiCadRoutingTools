#!/usr/bin/env python3
"""GROUND THAT IS CLOSED ON THE BOARD IS CLOSED IN EVERY WINDOW (net_rescue.Pocket).

  python3 tests/test_rescue_closed_ground.py                       (about 2 s)

A gap without a way was asked in its own window, in a far one, there again with other nets' routes lifted, and in both with the solder mask's openings lifted: seven
or eight searches, each on a map of its own, for a pad that stands in a room of a few hundred cells with walls on all sides. Where a search at the last sizes
runs out of ground, and what closes that ground lies clear of the window's rim, it is closed whatever the window. The net's pads A and B, 1 mm apart, A in a
room walled on both layers (test_rescue_fit_window's corridor, closed at both ends):

1. the room lies in the gap's own window: one search there, one on half the grid, none in the far window; the board is untouched;
2. the same room as long as the far window, so that the first window cuts it: the far one is asked, as before;
3. A's part goes on by a track on a layer that is not routed, to a via past the first window: the far window is asked, and joins the net from there;
4. the routes of the run near the gap are lifted for it only where one of them comes near what closes the room, as one that is a wall of it does;
5. an opening of the mask is asked without only where one reaches into the window, or near what closes the room.
"""
import contextlib
import io
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import mask_openings                                                                            # noqa: E402
import net_rescue as NR                                                                         # noqa: E402
from synth import make_net, make_pad, make_seg, make_via                                        # noqa: E402
from test_rescue_fit_window import CLOSED_X, HALF_W, NET, WALL, WALL_W, board, cfg              # noqa: E402

BAD, N, FAR = [], [0], 3


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def room(west):
    """the corridor closed at both ends, the western one at x = west"""
    pcb = board(west)
    pcb.segments += [make_seg(west, -HALF_W, west, HALF_W, layer=lay, net_id=WALL, width=WALL_W) for lay in ('F.Cu', 'B.Cu')]
    return pcb


def rescue(pcb, routed=None):
    """(the summary, how each question was asked, the net's parts after it)"""
    state = SimpleNamespace(pcb_data=pcb, config=cfg(), routed_results=routed or {}, results=[], remaining_net_ids=[NET], routed_net_ids=[], net_history={}, route_index=0)
    asked, real = [], NR._attempt_edge

    def spy(*a, **kw):
        asked.append('half' if kw.get('half_grid') else ('far' if kw.get('fit_gap') else 'own') + (' without some' if len(pcb.segments) < before else ''))
        return real(*a, **kw)
    before = len(pcb.segments)
    NR._attempt_edge = spy
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = NR.rescue_failed_nets(state, [('N', NET)])
    finally:
        NR._attempt_edge = real
    return got, asked, NR._net_component_info(pcb, NET)[0]


def main():
    pcb = room(-3.0)
    was = list(pcb.segments)
    got, asked, parts = rescue(pcb)
    check('1. a room in the own window: asked there and on half the grid, not in the far window', asked == ['own', 'half'] and parts == 2, (asked, parts))
    check('1. ...and the board is as it was', got['unchanged'] == ['N'] and [id(s) for s in pcb.segments] == [id(s) for s in was], got)
    _got, asked, parts = rescue(room(-11.0))
    check('2. a room that the own window cuts: the far one is asked', 'far' in asked and parts == 2, (asked, parts))

    pcb = room(-3.0)
    pcb.board_info.copper_layers.insert(1, 'In1.Cu')
    pcb.segments.append(make_seg(0.0, 0.0, -9.0, 0.0, layer='In1.Cu', net_id=NET, width=0.15))
    for x in (0.0, -9.0):
        pcb.vias.append(make_via(x, 0.0, net_id=NET, size=0.4, drill=0.2))
    got, asked, parts = rescue(pcb)
    check('3. the part goes on past the own window: the far one is asked, and joins the net', 'far' in asked and parts == 1 and got['recovered'] == ['N'], (asked, parts, got))

    def with_route(*at):
        """how the gap is asked with that route of the run on the board, in place of a wall that stands there (F.Cu)"""
        pcb = room(-1.5)
        pcb.segments[:] = [s for s in pcb.segments if s.layer != 'F.Cu' or (s.start_x, s.start_y, s.end_x, s.end_y) != at]
        pcb.nets[FAR] = make_net(FAR, 'F')
        pcb.pads_by_net[FAR] = pcb.nets[FAR].pads = [make_pad(FAR, *q, ref=f'F{k}', num='1', net_name='F', size_x=0.2, size_y=0.2) for k, q in enumerate((at[:2], at[2:]))]
        route = make_seg(*at, net_id=FAR, width=0.15)
        pcb.segments.append(route)
        return rescue(pcb, {FAR: {'new_segments': [route], 'new_vias': []}})[1]
    beside = with_route(-1.0, HALF_W + 0.5, 0.0, HALF_W + 0.5)
    check("4. a route of the run past the room's walls is not lifted for it", beside == ['own', 'half'], beside)
    is_one = with_route(-1.5, -HALF_W, -1.5, HALF_W)
    check('4. ...one that is a wall is', is_one[:3] == ['own', 'half', 'far without some'], is_one)

    pcb, c = room(-3.0), cfg()
    pad = make_pad(WALL, -8.0, 2.0, ref='W1', num='1', net_name='W', size_x=0.4, size_y=0.4)
    pcb.pads_by_net[WALL] = [pad]
    binds = lambda *box: mask_openings.bind(pcb, c, [box] if box else None)                      # noqa: E731
    check('5. no opening wider than the clearance: none to lift', not binds() and not binds(-13.0, -4.0, 3.0, 3.0))
    pad.mask_reach = 0.3
    check('5. a wide one: to lift on the board, in a window it reaches into and in none else', binds() and binds(-9.0, 0.0, -7.0, 3.0) and binds(-7.4, 0.0, -5.0, 3.0)
          and not binds(-5.0, -2.0, 1.0, 2.0))
    asked = rescue(pcb)[1]
    check('5. ...so of a room far from it the gap is not asked again without', asked == ['own', 'half'], asked)
    pad.global_x, pad.global_y = CLOSED_X + 0.5, 0.75
    asked = rescue(pcb)[1]
    check('5. ...but beside the room it is, in the own window alone', asked == ['own', 'half', 'own'], asked)


if __name__ == '__main__':
    main()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
