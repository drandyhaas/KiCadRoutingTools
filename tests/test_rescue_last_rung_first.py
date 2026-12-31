#!/usr/bin/env python3
"""A GAP WITHOUT A WAY AT THE LAST RUNG'S SIZES HAS NONE AT ANY (net_rescue._attempt_edge).

  python3 tests/test_rescue_last_rung_first.py

The rescue asks a gap at up to seven sizes, each with a track, a clearance and a via no larger than the last: what one of them may pass the next may as well.
A gap in a closed room was asked at every one of them all the same, each search running through all the room: three quarters of the rescue's searches in vain,
on 36 boards. Now the last rung is asked first, and where a side of its search runs out of ground that is the answer: 19 of 20 gaps asked have no way. Two pads
on one layer, 14 mm apart, a wall between them across the whole window, with a door:

1. no door: the last rung and, for the count of 5, the first, not one search a rung, and the same answer; a side in a small room: the last alone;
2. a door for the first rung: the last and the first; one that only a finer rung passes: found by the first rung that does, not by the last; one that the last
   alone passes: found by it. Each time the way, the sizes and the config of a rescue that asks them in their order;
3. where searches end at their budget the last rung's runs on to its end, and tells; one too large for that says nothing: all rungs are asked, in their order;
4. rungs on different grids (a wide net's): in their order; and so where the last one found a way that was refused, by the board's edge or a keep-out at its end:
   that says nothing about the others;
5. the fewest cells a side came to, by which the half grid is asked, is the one all the rungs would have left;
6. over the ground of a route taken off the board there mostly is a way for the first rung: that one is asked first, the last next, then the others, and the way
   is again the one of the rungs in their order.
"""
import contextlib
import io
import os
import sys
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from kicad_parser import BoardInfo                                                              # noqa: E402
from routing_config import GridRouteConfig                                                      # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                                        # noqa: E402
import net_rescue as NR                                                                         # noqa: E402
import open_ground                                                                              # noqa: E402
import single_ended_routing as SE                                                               # noqa: E402

A, WALL = 1, 2
GAP = (14.0, 13.0, 20.0, 27.0, 20.0)
BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(door, room=None):
    """the two pads, the wall at x = 20 with a gap `door` wide between its two tracks' copper; ROOM: the second pad walled in on all sides, that far off its middle"""
    pads = {A: [make_pad(A, x, 20.0, ref=r, num='1', net_name='A', size_x=0.4, size_y=0.4) for r, x in (('U1', 13.0), ('U2', 27.0))], WALL: []}
    nets = {n: make_net(n, 'AW'[n - 1]) for n in pads}
    for n, net in nets.items():
        net.pads = pads[n]
    h = door / 2 + 0.1
    walls = [make_seg(20.0, 0.0, 20.0, 20.0 - h, net_id=WALL), make_seg(20.0, 20.0 + h, 20.0, 40.0, net_id=WALL)] if door else [make_seg(20.0, 0.0, 20.0, 40.0, net_id=WALL)]
    if room:
        at = [(27.0 + a * room, 20.0 + b * room) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
        walls += [make_seg(*p, *q, net_id=WALL) for p, q in zip(at, at[1:])]
    for s in walls:
        s.width = 0.2
    return make_pcb(nets=nets, pads_by_net=pads, board_info=BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(0.0, 0.0, 80.0, 40.0)), segments=walls)


def config(**kw):
    c = GridRouteConfig()
    c.layers, c.grid_step, c.clearance, c.track_width, c.via_size, c.via_drill = ['F.Cu'], 0.1, 0.3, 0.3, 0.8, 0.4
    return replace(c, **kw)


def ask(door, in_order=False, refused=None, room=None, off=(), **kw):
    """((the way's track, the sizes it was found at), [the sizes searched], the tally) of the gap; IN_ORDER: by a rescue that asks its rungs one after the other;
    REFUSED: the size of via whose way is turned down once it is found, as a keep-out at its end does; OFF: tracks of the wall's net taken off the board for it"""
    real, ran_out, ticking, sizes = SE.route_net_with_obstacles, NR._ran_out, NR.ticking, []

    def spy(window, net, cfg, *a, **k):
        sizes.append((round(cfg.clearance, 3), cfg.track_width, cfg.via_size))
        got = real(window, net, cfg, *a, **k)
        if cfg.via_size == refused and got and not got.get('failed'):
            return dict(failed=True, iterations=got['iterations'], iterations_forward=got['iterations'], iterations_backward=0, blocked_cells_forward=[], blocked_cells_backward=[])
        return got
    SE.route_net_with_obstacles, tally = spy, {}
    if in_order:
        NR.ticking = lambda its: ticking(sorted(its))
        NR._ran_out = lambda *a: False
        # (the last rung in its turn: what it finds is the answer there)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            r, used = NR._attempt_edge(board(door, room), A, GAP, config(**kw), {}, island_points={(27.0, 20.0, 'F.Cu')}, lifted=[(WALL, off)] if off else None, stats=None if off else tally)
    finally:
        SE.route_net_with_obstacles, NR._ran_out, NR.ticking = real, ran_out, ticking
    return r and ([(s.start_x, s.start_y, s.end_x, s.end_y, s.width) for s in r['new_segments']], round(used.clearance, 3), used.track_width, used.via_size), sizes, tally


def main():
    got, sizes, tally = ask(0.0)
    was, every, before = ask(0.0, in_order=True)
    check('1. no way: the last rung and the first are asked, and that is the answer', got is None and was is None and sizes == [every[-1], every[0]] and len(every) >= 5, (got, sizes, every))
    check('5. ...and the fewest cells a side came to are the same', tally['least'] == before['least'], (tally, before))
    ladder = every
    got, sizes, tally = ask(0.0, room=0.85)
    was, every, before = ask(0.0, in_order=True, room=0.85)
    check('1. a side in a small room: the last rung alone', got is None and was is None and sizes == [every[-1]] and len(every) >= 5, (got, sizes, every))
    check('5. ...and both tell that a side came to its end within its probe', max(tally['least'], before['least']) < GridRouteConfig().max_probe_iterations, (tally, before))
    found = {}
    for door in (1.2, 0.8, 0.7, 0.6, 0.5, 0.42, 0.39):
        got, sizes, _t = ask(door)
        was, every, _t = ask(door, in_order=True)
        found[door] = every.index((got[1], got[2], got[3])) if got and got[1:] in every else None
        check(f'2. a door of {door} mm: the way found is that of the rungs in their order', got == was and got is not None, (got and got[1:], was and was[1:]))
        if found[door] == 0:
            check('2. ...by the first rung, and of the others the last alone is asked', sizes == [ladder[-1], ladder[0]], sizes)
    check('2. ...the first rung, one between and the last each find one', 0 in found.values() and any(k and ladder[k] != ladder[-1] for k in found.values()) and
          any(k is not None and ladder[k][:2] == ladder[-1][:2] for k in found.values()), found)
    got, sizes, _t = ask(0.7, refused=ladder[-1][2])
    was, every, _t = ask(0.7, in_order=True)
    check('4. a way at the last sizes that is refused: the others are asked, and theirs is found', got == was and got is not None and sizes[0] == ladder[-1] and len(sizes) > 2, (got and got[1:], was and was[1:], sizes))
    beside, asked, between = [make_seg(15.0, 5.0, 17.0, 5.0, net_id=WALL)], {}, ladder.index(ask(0.6)[0][1:])
    for door, off in ((40.0, [make_seg(20.0, 0.0, 20.0, 40.0, net_id=WALL)]), (0.6, beside), (0.39, beside), (0.0, beside)):
        got, asked[door], _t = ask(door, off=off)
        was, _every, _t = ask(door, in_order=True, off=off)
        check(f'6. with a route off the board, a door of {door} mm: the way is that of the rungs in their order', got == was and (got is None) == (not door), (got and got[1:], was and was[1:]))
    check('6. ...the first is asked first, the last after it, then the others', asked == {
        40.0: ladder[:1], 0.6: [ladder[0], ladder[-1], *ladder[1:between + 1]], 0.39: [ladder[0], ladder[-1], *ladder[1:-1]], 0.0: [ladder[0], ladder[-1]]}, asked)
    limits = NR.defaults.RESCUE_MAX_ITERATIONS, SE.DYNAMIC_ITERATIONS_CEILING, open_ground.between
    NR.defaults.RESCUE_MAX_ITERATIONS = 6000
    open_ground.between = lambda *a, **k: (True, 0, 0)          # (a map that cannot tell: the searches have to)
    try:
        got, sizes, _t = ask(0.0, max_iterations=6000)
        check('3. searches that end at their budget: the last one runs to its end, and tells', got is None and sizes == [ladder[-1], ladder[0]], sizes)
        SE.DYNAMIC_ITERATIONS_CEILING = 6000
        got, sizes, _t = ask(0.0, max_iterations=6000)
    finally:
        NR.defaults.RESCUE_MAX_ITERATIONS, SE.DYNAMIC_ITERATIONS_CEILING, open_ground.between = limits
    check('3. ...and where it does not: all rungs are asked, the last first', got is None and sizes == [ladder[-1], *ladder[:-1]], sizes)
    rungs = NR._rescue_rungs
    NR._rescue_rungs = lambda *a, **k: [replace(r, grid_step=r.grid_step * (1 if i else 2)) for i, r in enumerate(rungs(*a, **k))]
    try:
        _got, sizes, _t = ask(0.0)
    finally:
        NR._rescue_rungs = rungs
    # (the via rungs repeat the one before them on one layer: test_rescue_one_layer_via_rungs.py)
    check('4. rungs on two grids are asked in their order', sizes == [s for s in ladder if s[2] == ladder[0][2]] and len(sizes) > 3, sizes)


if __name__ == '__main__':
    main()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
