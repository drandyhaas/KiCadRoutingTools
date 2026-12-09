#!/usr/bin/env python3
"""A part walled in by the copper round it, whose way out lies past the rescue's square window, is rescued in the
window the cell budget leaves at the finest grid (net_rescue.rescue_failed_nets, _attempt_edge's fit_gap).

  python3 tests/test_rescue_fit_window.py

The board: two copper layers, both walled the same way by a foreign net's tracks. The net's pad A stands at the
closed end of a corridor of foreign copper 0.8 mm wide, its pad B 1 mm east of A outside the corridor's closed end.
The corridor opens only at its far end, `OPEN` mm west of A. The gap A-B is 1 mm, so the rescue's square window
(the gap's box, RESCUE_WINDOW_MARGIN each side, at least RESCUE_MIN_WINDOW_HALF) reaches 5.5 mm west of A.

1. corridor open 9 mm west (past the square window): the rescue joins A and B, its copper clear of the walls by the
   clearance -- the square window has no way; the second window has one;
2. corridor open 3 mm west (inside the square window): joined, and in the square window alone (no second window asked);
3. corridor closed at both ends: no way in either window; the net comes back unchanged and the board untouched;
4. the corridor opens 9 mm west into a chamber walled on both layers, with one door on F.Cu, `DOOR` mm wide; a third
   net Q, poured on F.Cu, has a pad QP in the chamber, which its pour reaches through the door alone, and the way out
   of the chamber is that door too: the second window's way would cut QP off Q's pour, so it is undone -- the net is
   left open, Q whole, the board untouched;
5. ...and the rescue names the net the way would cut;
6. control, the same chamber with no pour: the net is joined, its copper through the door.

A far way is kept only where it closes its net: a board on F.Cu alone where the net's corridor and a later net's
corridor, one above the other, both open far west, and the channel between them, the only way back east, holds one
track and not two. The net has a third pad, which nothing reaches.

7. the net's far way, which leaves it open (its third pad), is taken back, and the later net is joined by its own
   far way along the channel -- one net open, where keeping the first far way leaves two;
8. ...and the rescue says why;
9. control, the same board without the third pad: the net's far way closes it and is kept; the later net is left open.
10. a join in its own window is not part of that transaction: on check 7's board without the later net, the net's
    main part has a second pad 1 mm east of the first, and a fourth pad 2.5 mm east of it, in the open -- a gap
    longer than the corridor's, so asked after it. Its own window joins it, and that join stays when the far way
    is taken back (all of a net's own windows are asked before its first far ask).

Checks 1, 5 and 6 fail on a tree without the second window, and 4 on one whose second window keeps a way that cuts
another net's pour; 7, 8 and 10 on one that keeps a far way that leaves its net open, and 10 also on one whose
transaction takes back the own-window joins made after the net's first far ask; 2, 3 and 9 are controls.
"""
import math
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo, Zone                                  # noqa: E402
from routing_config import GridRouteConfig                                # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                  # noqa: E402

import net_rescue                                                         # noqa: E402

NET, WALL, POUR = 1, 2, 3
HALF_W, WALL_W = 0.4, 0.2                     # corridor half-width (wall centre lines), wall width
CLOSED_X = 0.5                                # the corridor's closed end, between A (0, 0) and B (1, 0)
CHAMBER = (-11.5, -1.5, -9.0, 1.5)            # check 4: the chamber's walls' centre lines (x0, y0, x1, y1)
DOOR, DOOR_X = 0.6, -10.3                     # ...its door in the north wall on F.Cu: clear width, centre
QP = (-10.8, 0.8)                             # ...and Q's pad in it
BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(open_x, chamber=False, pour=False):
    """the corridor of the module's text, open at x = open_x (None: closed there too); `chamber`: check 4's chamber
    at its open end (open_x -9), `pour`: with Q's pour"""
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-13.0, -4.0, 3.0, 3.0))
    pads = {NET: [make_pad(NET, 0.0, 0.0, ref='U1', num='1', net_name='N', size_x=0.3, size_y=0.3),
                  make_pad(NET, 1.0, 0.0, ref='U2', num='1', net_name='N', size_x=0.3, size_y=0.3)], WALL: []}
    x0 = -11.0 if open_x is None else open_x
    walls = []
    for lay in ('F.Cu', 'B.Cu'):
        def w(ax, ay, bx, by):
            walls.append(make_seg(ax, ay, bx, by, layer=lay, net_id=WALL, width=WALL_W))
        for y in (HALF_W, -HALF_W):
            w(x0, y, CLOSED_X, y)
        w(CLOSED_X, -HALF_W, CLOSED_X, HALF_W)
        if open_x is None:
            w(x0, -HALF_W, x0, HALF_W)
        if chamber:
            cx0, cy0, cx1, cy1 = CHAMBER
            w(cx0, cy0, cx0, cy1)
            w(cx0, cy1, cx1, cy1)
            w(cx1, cy1, cx1, HALF_W)
            w(cx1, cy0, cx1, -HALF_W)
            if lay == 'F.Cu':
                w(cx0, cy0, DOOR_X - DOOR / 2 - WALL_W / 2, cy0)
                w(DOOR_X + DOOR / 2 + WALL_W / 2, cy0, cx1, cy0)
            else:
                w(cx0, cy0, cx1, cy0)
    nets = {NET: make_net(NET, 'N'), WALL: make_net(WALL, 'W')}
    zones = []
    if pour:
        nets[POUR] = make_net(POUR, 'Q')
        pads[POUR] = [make_pad(POUR, QP[0], QP[1], ref='U3', num='1', net_name='Q', size_x=0.3, size_y=0.3),
                      make_pad(POUR, 2.0, -3.0, ref='U4', num='1', net_name='Q', size_x=0.3, size_y=0.3),
                      make_pad(POUR, -12.0, -3.0, ref='U5', num='1', net_name='Q', size_x=0.3, size_y=0.3)]
        zones = [Zone(net_id=POUR, net_name='Q', layer='F.Cu', clearance=0.15, min_thickness=0.2,
                      polygon=[(-12.8, -3.8), (2.8, -3.8), (2.8, 2.8), (-12.8, 2.8)])]
    return make_pcb(nets=nets, segments=walls, pads_by_net=pads, board_info=bi, zones=zones)


def cfg():
    c = GridRouteConfig()
    c.layers = ['F.Cu', 'B.Cu']
    c.grid_step = 0.1
    c.clearance = 0.15
    c.track_width = 0.15
    c.via_size = 0.5
    c.via_drill = 0.3
    return c


def seg_gap(a, b):
    """the least distance between two segments' centre lines"""
    def pt(px, py, s):
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        L = dx * dx + dy * dy
        t = 0.0 if L < 1e-12 else max(0.0, min(1.0, ((px - s.start_x) * dx + (py - s.start_y) * dy) / L))
        return math.hypot(s.start_x + t * dx - px, s.start_y + t * dy - py)
    return min(pt(a.start_x, a.start_y, b), pt(a.end_x, a.end_y, b), pt(b.start_x, b.start_y, a),
               pt(b.end_x, b.end_y, a))


def rescue(open_x, chamber=False, pour=False):
    """-> (summary, the net's new copper, the walls, the fit_gap values the rescue asked _attempt_edge with, the
    board, the rescue's printed lines)"""
    import contextlib
    import io
    pcb = board(open_x, chamber, pour)
    walls = list(pcb.segments)
    state = SimpleNamespace(pcb_data=pcb, config=cfg(), routed_results={}, results=[], remaining_net_ids=[NET],
                            routed_net_ids=[], net_history={}, route_index=0)
    asked = []
    real = net_rescue._attempt_edge

    def spy(*a, **kw):
        asked.append(bool(kw.get('fit_gap')))
        return real(*a, **kw)
    net_rescue._attempt_edge = spy
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            summary = net_rescue.rescue_failed_nets(state, [('N', NET)])
    finally:
        net_rescue._attempt_edge = real
    mine = [s for s in pcb.segments if s.net_id == NET]
    return summary, mine, walls, asked, pcb, buf.getvalue()


SHARED = 0.5                                  # checks 7-10: the channel's clear width (one track, not two)
LATER = 3                                     # ...the later net's id


def shared_channel_rescue(third_pad=True, later=True, own_gap=False):
    """checks 7-10: -> (summary, {net id: parts after}, the rescue's printed lines, the board); `own_gap`: check 10's
    two pads east of the net's second, the first tied to it by a track"""
    import contextlib
    import io
    north = HALF_W + WALL_W + SHARED           # the channel's north wall, the later net's corridor's south wall
    bi = BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(-13.0, -2.0, 6.0, north + 1.2))

    def pad(net, name, x, y, ref):
        return make_pad(net, x, y, ref=ref, num='1', net_name=name, size_x=0.3, size_y=0.3)
    pads = {NET: [pad(NET, 'N', 0.0, 0.0, 'U1'), pad(NET, 'N', 1.0, 0.0, 'U2')]
            + ([pad(NET, 'N', 2.0, -1.2, 'U3')] if third_pad else [])           # (south of the south wall)
            + ([pad(NET, 'N', 2.0, 0.0, 'U6'), pad(NET, 'N', 4.5, 0.0, 'U7')] if own_gap else []), WALL: []}
    nets = {NET: make_net(NET, 'N'), WALL: make_net(WALL, 'W')}
    order = [('N', NET)]
    if later:
        pads[LATER] = [pad(LATER, 'P', 0.0, north + 0.5, 'U4'), pad(LATER, 'P', 1.0, north + 0.5, 'U5')]
        nets[LATER] = make_net(LATER, 'P')
        order.append(('P', LATER))
    walls = [make_seg(ax, ay, bx, by, net_id=WALL, width=WALL_W) for ax, ay, bx, by in (
        (-13.0, -HALF_W, 6.0, -HALF_W),                       # south, the board's width
        (-9.0, HALF_W, CLOSED_X, HALF_W),                     # the net's corridor, the channel's south wall
        (CLOSED_X, -HALF_W, CLOSED_X, HALF_W),                # ...its closed end
        (-9.0, north, CLOSED_X, north),                       # the channel's north wall, the later net's corridor
        (CLOSED_X, north, CLOSED_X, north + 1.0),             # ...its closed end
        (-13.0, north + 1.0, 6.0, north + 1.0))]              # north, the board's width
    if own_gap:
        walls.append(make_seg(1.0, 0.0, 2.0, 0.0, net_id=NET, width=0.15))  # (the main part: two pads and a track)
    pcb = make_pcb(nets=nets, segments=walls, pads_by_net=pads, board_info=bi)
    c = cfg()
    c.layers = ['F.Cu']
    state = SimpleNamespace(pcb_data=pcb, config=c, routed_results={}, results=[],
                            remaining_net_ids=[n for _m, n in order], routed_net_ids=[], net_history={}, route_index=0)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        summary = net_rescue.rescue_failed_nets(state, order)
    return summary, {n: net_rescue._net_component_info(pcb, n)[0] for _m, n in order}, buf.getvalue(), pcb


def main():
    s, mine, walls, asked, pcb, _log = rescue(-9.0)
    num = net_rescue._net_component_info(pcb, NET)[0]
    clear = min((seg_gap(m, w) - (m.width + w.width) / 2 for m in mine for w in walls if m.layer == w.layer),
                default=None)
    check('1. corridor open past the square window: the rescue joins the net',
          bool(s) and s.get('recovered') == ['N'] and num == 1,
          f"summary {s and {k: s.get(k) for k in ('recovered', 'unchanged')}}, parts {num}")
    check('1. ...its copper leaves by the corridor\'s far end',
          bool(mine) and min(min(m.start_x, m.end_x) for m in mine) < -9.0,
          f"west-most x {min((min(m.start_x, m.end_x) for m in mine), default=None)}")
    check('1. ...clear of the walls by the clearance', clear is not None and clear >= cfg().clearance - 1e-6,
          f'least gap {clear}')
    check('1. ...found in the second window, after the square one had no way', asked[:1] == [False] and True in asked,
          f'fit_gap asked {asked}')

    s, mine, walls, asked, pcb, _log = rescue(-3.0)
    check('2. corridor open inside the square window: joined in the square window alone',
          bool(s) and s.get('recovered') == ['N'] and True not in asked,
          f"summary {s and s.get('recovered')}, fit_gap asked {asked}")

    s, mine, walls, asked, pcb, _log = rescue(None)
    check('3. corridor closed: no way in either window, the net unchanged and the board untouched',
          bool(s) and s.get('unchanged') == ['N'] and not mine and len(pcb.segments) == len(walls),
          f"summary {s and s.get('unchanged')}, new copper {len(mine)}")

    s, mine, walls, asked, pcb, log = rescue(-9.0, chamber=True, pour=True)
    q = net_rescue._net_component_info(pcb, POUR)[0]
    check("4. the way out by the chamber's door would cut Q's pad off its pour: undone, the net open, Q whole",
          bool(s) and s.get('unchanged') == ['N'] and not mine and len(pcb.segments) == len(walls) and q == 1,
          f"summary {s and s.get('unchanged')}, new copper {len(mine)}, Q in {q} part(s)")
    check('5. ...and the rescue names the net the way would cut', 'cut Q off its pour' in log,
          next((ln.strip() for ln in log.splitlines() if ' gap ' in ln), 'no gap line'))

    s, mine, walls, asked, pcb, _log = rescue(-9.0, chamber=True, pour=False)
    dy = min((min(m.start_y, m.end_y) for m in mine), default=None)
    check("6. control, the chamber with no pour: the net is joined through the door",
          bool(s) and s.get('recovered') == ['N'] and dy is not None and dy < CHAMBER[1],
          f"summary {s and s.get('recovered')}, north-most y {dy}")

    s, parts, log, _pcb = shared_channel_rescue()
    check("7. the net's far way, which leaves it open, is taken back; the later net is joined by its own far way "
          "(one net open, not two)",
          bool(s) and parts == {NET: 3, LATER: 1} and s.get('recovered') == ['P'] and s.get('unchanged') == ['N'],
          f"parts {parts}, summary {s and {k: s.get(k) for k in ('recovered', 'improved', 'unchanged')}}")
    check('8. ...and the rescue says why', 'kept only where it closes its net' in log,
          next((ln.strip() for ln in log.splitlines() if 'taken back' in ln), 'no such line'))

    s, parts, log, _pcb = shared_channel_rescue(third_pad=False)
    check("9. control, without the third pad: the net's far way closes it and is kept, the later net left open",
          bool(s) and parts == {NET: 1, LATER: 2} and s.get('recovered') == ['N'] and 'taken back' not in log,
          f"parts {parts}, summary {s and {k: s.get(k) for k in ('recovered', 'unchanged')}}")

    s, parts, log, pcb = shared_channel_rescue(later=False, own_gap=True)
    _n, _cp, comp = net_rescue._net_component_info(pcb, NET)
    together = {frozenset(p.component_ref for p in pads) for pads in comp.values()}
    check("10. the net's own-window join stays when its far way is taken back: the main part holds the fourth pad, "
          "the corridor's pad is apart",
          frozenset({'U2', 'U6', 'U7'}) in together and frozenset({'U1'}) in together and 'taken back' in log,
          f"parts {sorted(sorted(t) for t in together)}")

    print(f"{N[0] - len(BAD)}/{N[0]} checks passed")
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
