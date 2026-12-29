#!/usr/bin/env python3
"""A VIEW OF THE BOARD IS GONE WHEN ITS QUESTION IS ANSWERED, AND ITS MAPS WITH IT.

  python3 tests/test_a_finished_view_is_gone.py

The rescue asks each gap on a view of the board round it. A view that held itself (the keep-out gate kept on it was made for it and knew it) was freed by
Python's garbage collector alone, and that counts things, not bytes: with the maps of the last question, made anew for every gap and known to its views, a
crowded board of eight layers came to 12 GB. With the collector stopped, on two pads with a door in the wall between them and an area no copper may enter:

1. the rescue has a way or none: no view it made is left;
2. the gate is kept, a view with other keep-outs has one of its own, and each says what one made for it says, when its board is gone too; a keep-out added is seen;
3. the last question (mask_openings.lifted): the maps it made are gone at its end, though somebody still holds a view, and the board has those it had.
"""
import contextlib
import copy
import gc
import io
import os
import sys
import weakref

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from kicad_parser import BoardInfo                                                              # noqa: E402
from routing_config import GridRouteConfig                                                      # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                                        # noqa: E402
import check_drc                                                                                # noqa: E402
import mask_openings                                                                            # noqa: E402
import net_rescue as NR                                                                         # noqa: E402
import plane_pad_tap                                                                            # noqa: E402
import single_ended_routing as SE                                                               # noqa: E402

A, WALL = 1, 2
BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def area(x, y, w=1.0, h=1.0):
    return dict(polygon=[(x, y), (x + w, y), (x + w, y + h), (x, y + h)], layers={'F.Cu'}, tracks_allowed=False, vias_allowed=False, holes=[], name=f'at {x} {y}')


def board(door):
    pads = {A: [make_pad(A, x, 20.0, ref=r, num='1', net_name='A', size_x=0.4, size_y=0.4) for r, x in (('U1', 13.0), ('U2', 27.0))], WALL: []}
    nets = {n: make_net(n, 'AW'[n - 1]) for n in pads}
    for n, net in nets.items():
        net.pads = pads[n]
    walls = [make_seg(20.0, 0.0, 20.0, 18.0 if door else 20.0, net_id=WALL), make_seg(20.0, 22.0 if door else 20.0, 20.0, 40.0, net_id=WALL)]
    pcb = make_pcb(nets=nets, pads_by_net=pads, board_info=BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(0.0, 0.0, 80.0, 40.0)), segments=walls)
    pcb.board_info.keepouts = [area(16.0, 23.0)]
    return pcb


def config():
    c = GridRouteConfig()
    c.layers, c.grid_step, c.clearance, c.track_width, c.via_size, c.via_drill = ['F.Cu'], 0.1, 0.15, 0.15, 0.5, 0.3
    return c


def ask(pcb):
    """whether the gap has a way; the views it was asked on, each held weakly"""
    views, real = [], plane_pad_tap.make_local_window

    def made(*a, **k):
        view = real(*a, **k)
        views.append(weakref.ref(view))
        return view
    plane_pad_tap.make_local_window = made
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            r, _used = NR._attempt_edge(pcb, A, (14.0, 13.0, 20.0, 27.0, 20.0), config(), {}, island_points={(27.0, 20.0, 'F.Cu')})
    finally:
        plane_pad_tap.make_local_window = real
    return r is not None, views


def main():
    gc.collect()
    gc.disable()
    for door in (True, False):
        found, views = ask(board(door))
        check(f"1. {'a way through the door' if door else 'no way'}: no view of the {len(views)} asked is left", found == door and views and not any(v() for v in views), (found, [v() is not None for v in views]))

    pcb = board(True)
    whole = SE._keepout_gate(pcb)
    view = copy.copy(pcb)
    view.board_info = copy.copy(pcb.board_info)
    view.board_info.keepouts = [area(5.0, 5.0)]
    part = SE._keepout_gate(view)
    there = {at: [make_seg(at[0], at[1], at[0] + 1, at[1], net_id=A)] for at in ((16.0, 23.5), (5.0, 5.5), (30.0, 30.0))}
    said = lambda gate: [bool(gate(segments=s)) for s in there.values()]
    check('2. the board bars its own area, the view its own', (said(whole), said(part)) == ([True, False, False], [False, True, False]), (said(whole), said(part)))
    check('2. ...each as a gate made for it does', said(whole) == said(check_drc.copper_keepout_gate(pcb)) and said(part) == said(check_drc.copper_keepout_gate(view)))
    check('2. ...and is made once', SE._keepout_gate(pcb) is whole and SE._keepout_gate(view) is part)
    same = copy.copy(pcb)                                       # (with all its attributes, the gate too)
    check('2. a copy of the board with the same keep-outs is told the same', said(SE._keepout_gate(same)) == said(whole))
    same.nets = {A: make_net(A, 'other')}
    check('2. ...one with other nets has a gate of its own', SE._keepout_gate(same) is not whole)
    lone = board(True)
    held, gate = weakref.ref(lone), SE._keepout_gate(lone)
    del lone
    check('2. a gate does not hold its board, and says the same without it', held() is None and said(gate) == said(whole), (held() is None, said(gate)))
    pcb.board_info.keepouts.append(area(30.0, 29.5))
    check('2. a keep-out added is seen', said(SE._keepout_gate(pcb)) == [True, False, True])
    free = board(True)
    free.board_info.keepouts = []
    check('2. a board that bars nothing has none, nor has its copy', SE._keepout_gate(free) is None and SE._keepout_gate(copy.copy(free)) is None)

    pcb = board(False)
    ask(pcb)
    had = pcb._rescue_map_cache
    n, held, real = len(had), [], plane_pad_tap.make_local_window
    plane_pad_tap.make_local_window = lambda *a, **k: held.append(real(*a, **k)) or held[-1]
    try:
        with contextlib.redirect_stdout(io.StringIO()), mask_openings.lifted(pcb):
            for y in (20.0, 21.0):
                NR._attempt_edge(pcb, A, (14.0, 13.0, y, 27.0, y), config(), {}, island_points={(27.0, 20.0, 'F.Cu')})
            inside = pcb._rescue_map_cache
            made = len(inside)
    finally:
        plane_pad_tap.make_local_window = real
    check('3. the last question made maps of its own, and they are gone at its end', made and not len(inside) and not any(len(v.__dict__.get('_rescue_map_cache') or ()) for v in held if v.__dict__.get('_rescue_map_cache') is not had), (made, len(inside)))
    check('3. ...and the board has those it had', pcb._rescue_map_cache is had and len(had) == n > 0, (len(pcb._rescue_map_cache), n))


if __name__ == '__main__':
    main()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
