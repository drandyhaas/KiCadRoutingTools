#!/usr/bin/env python3
"""THE MAPS OF THE LAST QUESTION ARE GONE AT ITS END.

  python3 tests/test_a_finished_view_is_gone.py

The rescue asks each gap on a view of the board round it. The last question of a gap (mask_openings.lifted) is asked of maps made anew for it, and every view
of that question knows of them. A view may live on until Python's garbage collector comes by, and that counts things, not bytes: a crowded board of eight
layers came to 12 GB, with 120 maps nobody would ask again. On two pads with a wall between them and an area no copper may enter: the maps made in the last
question are gone at its end, though somebody still holds a view, and the board has those it had.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from kicad_parser import BoardInfo                                                              # noqa: E402
from routing_config import GridRouteConfig                                                      # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                                        # noqa: E402
import mask_openings                                                                            # noqa: E402
import net_rescue as NR                                                                         # noqa: E402
import plane_pad_tap                                                                            # noqa: E402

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
    with contextlib.redirect_stdout(io.StringIO()):
        NR._attempt_edge(pcb, A, (14.0, 13.0, 20.0, 27.0, 20.0), config(), {}, island_points={(27.0, 20.0, 'F.Cu')})


def main():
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
    check('the last question made maps of its own, and they are gone at its end', made and not len(inside) and not any(len(v.__dict__.get('_rescue_map_cache') or ()) for v in held if v.__dict__.get('_rescue_map_cache') is not had), (made, len(inside)))
    check('...and the board has those it had', pcb._rescue_map_cache is had and len(had) == n > 0, (len(pcb._rescue_map_cache), n))


if __name__ == '__main__':
    main()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
