#!/usr/bin/env python3
"""A gap that had no way is not searched again while nothing its answer hangs on has changed (net_rescue._asked_before).

  python3 tests/test_rescue_asked_before.py

The rescue asks the same gaps in every pass and lap of a route step, and round most of them nothing has changed since: on a crowded board
two of five of its searches were asked before with the same window. Two pads on one layer, 14 mm apart, a wall between them from edge to
edge of the window, another net's track farther off. `asked` counts the searches run:

1. asked twice, the gap is searched once, and the second answer is the first; so it is with another config of the same content, and with
   copper laid outside the window;
2. it is searched again once a door opens in the wall (and then has a way), a pad in the window has another mask opening, the clearance is
   another, a via was refused at the net's pad since, a keep-out binds the net, the project asks for more round a hole;
3. a way found is no answer kept: asked again on the board as it was, it is searched again;
4. of a net with a pour of its own the answer is kept until the board's copper changes, wherever that is;
5. a gap asked with other nets' routes lifted is searched each time.
"""
import contextlib
import io
import os
import sys
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from kicad_parser import BoardInfo, Zone                                                        # noqa: E402
from routing_config import GridRouteConfig                                                      # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                                        # noqa: E402
import net_rescue as NR                                                                         # noqa: E402
import obstacle_map as OM                                                                       # noqa: E402
import single_ended_routing as SE                                                               # noqa: E402

A, WALL, OTHER = 1, 2, 3
GAP = (14.0, 13.0, 20.0, 27.0, 20.0)
BAD, N, SEARCHES = [], [0], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(**kw):
    bi = BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(0.0, 0.0, 80.0, 40.0))
    pads = {A: [make_pad(A, x, 20.0, ref=r, num='1', net_name='A', size_x=0.4, size_y=0.4) for r, x in (('U1', 13.0), ('U2', 27.0))],
            WALL: [make_pad(WALL, 18.0, 24.0, ref='U3', num='1', net_name='W', size_x=0.4, size_y=0.4)], OTHER: []}
    nets = {n: make_net(n, 'AWO'[n - 1]) for n in pads}
    for n, net in nets.items():
        net.pads = pads[n]
    return make_pcb(nets=nets, pads_by_net=pads, board_info=bi, segments=[
        make_seg(20.0, 0.0, 20.0, 19.0, net_id=WALL), make_seg(20.0, 19.0, 20.0, 21.0, net_id=WALL),
        make_seg(20.0, 21.0, 20.0, 40.0, net_id=WALL), make_seg(60.0, 5.0, 60.0, 30.0, net_id=OTHER)], **kw)


def config():
    c = GridRouteConfig()
    c.layers, c.grid_step, c.clearance, c.track_width, c.via_size, c.via_drill = ['F.Cu'], 0.1, 0.15, 0.15, 0.5, 0.3
    return c


def main():
    real = SE.route_net_with_obstacles

    def spy(*a, **k):
        SEARCHES[0] += 1
        return real(*a, **k)
    SE.route_net_with_obstacles = spy

    def ask(pcb, c, **kw):
        """(a way, the searches run, the answers given as before)"""
        was, st = SEARCHES[0], {}
        with contextlib.redirect_stdout(io.StringIO()):
            r, _u = NR._attempt_edge(pcb, A, GAP, c, {}, island_points={(27.0, 20.0, 'F.Cu')}, stats=st, **kw)
        return r is not None, SEARCHES[0] - was, st.get('before', 0)

    pcb, c = board(), config()
    one, two = ask(pcb, c), ask(pcb, c)
    check('1. asked twice, searched once', one[0] is False and one[1] > 0 and two == (False, 0, 1), f'{one}, {two}')
    check('1. another config of the same content', ask(pcb, replace(c)) == (False, 0, 1))
    pcb.segments.append(make_seg(65.0, 5.0, 65.0, 30.0, net_id=OTHER))
    check('1. copper laid outside the window', ask(pcb, c) == (False, 0, 1))
    pcb.pads_by_net[WALL][0].mask_reach = 0.3
    got = ask(pcb, c)
    pcb.pads_by_net[WALL][0].mask_reach = 0.0
    check('2. searched again with another mask opening in the window', got[1] > 0 and got[2] == 0, got)
    got = ask(pcb, replace(c, clearance=0.12))
    check('2. at another clearance', got[1] > 0 and got[2] == 0, got)
    pcb._via_unblock_failed = {(A, 13.0, 20.0)}
    got = ask(pcb, c)
    check('2. with a via refused at the net\'s pad since', got[1] > 0 and got[2] == 0, got)
    room = dict(name='room', polygon=[(15.0, 18.0), (16.0, 18.0), (16.0, 22.0), (15.0, 22.0)], holes=[], layers={'F.Cu'}, tracks_allowed=False,
                vias_allowed=False, nets=frozenset({'A'}))
    got = []
    for ko in (room, dict(name='ban', layers={'F.Cu'}, nets=frozenset({'A'}), layer_ban=True), dict(room, nets=frozenset({'O'}))):
        pcb._net_keepouts = [ko]
        got.append(ask(pcb, c))
    del pcb._net_keepouts
    check('2. with a keep-out or a layer ban that binds the net, not with another net\'s', got[0][2] == got[1][2] == 0 and got[2] == (False, 0, 1), got)
    got = ask(pcb, replace(c, hole_clearance=0.4)), ask(pcb, c)
    floor, OM.resolve_hole_clearance = OM.resolve_hole_clearance, lambda *a, **k: 0.31
    got += (ask(pcb, c),)
    OM.resolve_hole_clearance = floor
    check('2. with another distance round holes, the config\'s or the project\'s', got[0][1] > 0 and got[1] == (False, 0, 1) and got[2][1] > 0, got)
    def laid_anew():
        """as a run says it of every change of its copper (pcb_modification.bump_copper_epoch): the rescue's maps are kept by it"""
        pcb._copper_epoch = getattr(pcb, '_copper_epoch', 0) + 1
    door = pcb.segments.pop(1)
    laid_anew()
    got = ask(pcb, c)
    check('2. with a door in the wall, and there is a way', got[0] and got[1] > 0, got)
    check('3. a way is searched for each time', ask(pcb, c)[1] > 0)
    pcb.segments.insert(1, door)
    laid_anew()
    check('3. and the wall whole again is known', ask(pcb, c) == (False, 0, 1))

    poured = board(zones=[Zone(net_id=A, net_name='A', layer='F.Cu', polygon=[(70.0, 1.0), (79.0, 1.0), (79.0, 9.0), (70.0, 9.0)])])
    one, two = ask(poured, c), ask(poured, c)
    poured.segments.append(make_seg(65.0, 5.0, 65.0, 30.0, net_id=OTHER))
    poured._copper_epoch = getattr(poured, '_copper_epoch', 0) + 1
    three = ask(poured, c)
    check('4. a net with a pour of its own: as before until the copper changes', two == (False, 0, 1) and three[1] > 0 and three[2] == 0,
          f'{one}, {two}, {three}')
    lifted = dict(lifted=[(OTHER, [make_seg(16.0, 15.0, 16.0, 25.0, net_id=OTHER)])], run_grid=True)
    ask(pcb, c, **lifted)
    got = ask(pcb, c, **lifted)
    check('5. with routes lifted it is searched each time', got[1] > 0 and got[2] == 0, got)
    SE.route_net_with_obstacles = real
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
