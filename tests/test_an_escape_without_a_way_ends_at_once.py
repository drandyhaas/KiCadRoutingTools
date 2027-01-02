#!/usr/bin/env python3
"""An escape search of the under-pad engine is asked whether it has a way at all (escape_search.rs).

A ball that is shut in has none, and the search says so only after it has been at every cell it can come to: of the
searches of a dense array's fan-out those took 175 of 179 seconds. The same steps without their costs answer it. It has
to be the search's own answer, or a ball that has a way loses it:

  1. On random maps -- stamps, the ball's own ground lifted, foreign copper in it, stamps that some nets may cross, a side
     to leave on, layers and vias -- the search asked at its first cell finds the way that it finds when it is never asked, and
     there is one where a walk over its steps, cell by cell, comes out.
  2. On a ball array, fanned out with the question asked at the first cell and with it never asked: the same tracks,
     the same vias, the same balls left out.
"""
import contextlib
import io
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np  # noqa: E402

import bga_fanout.underpad as up  # noqa: E402
from bga_fanout import generate_bga_fanout  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_utils import _kernels  # noqa: E402

STEPS = [(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]
ON_SIDE = {'left': lambda c, box: c[0] < box[0], 'right': lambda c, box: c[0] > box[2], 'up': lambda c, box: c[1] < box[1], 'down': lambda c, box: c[1] > box[3]}


def walk(occ, start, on, lifted, net, box, side, via_at):
    """The search's steps from START, every one of them: whether one leaves the box"""
    def free(li, c):
        t = occ.owned[li][c[0] * occ.ny + c[1]] if occ.owned is not None else 0
        return (not occ.blocked(li, *c) or c in lifted[li]) and (not t or net in occ.owned_nets[t])
    come, todo = {start}, [start]
    while todo:
        x, y, li = todo.pop()
        if not (box[0] <= x <= box[2] and box[1] <= y <= box[3]):
            return True
        if li in on:
            for dx, dy in STEPS:
                c = x + dx, y + dy
                if not occ.inside(*c) or not free(li, c) or dx and dy and not (free(li, (x + dx, y)) and free(li, (x, y + dy))):
                    continue
                inside = box[0] <= c[0] <= box[2] and box[1] <= c[1] <= box[3]
                if not inside and side and not ON_SIDE[side](c, box):
                    continue
                if (*c, li) not in come:
                    come.add((*c, li))
                    todo.append((*c, li))
        if via_at and (x, y) in lifted[None] and via_at(x, y):
            for other in on:
                if other != li and ((x, y) == start[:2] or not occ.blocked(other, x, y)) and (x, y, other) not in come:
                    come.add((x, y, other))
                    todo.append((x, y, other))
    return False


def found(occ, start, on, lifted, net, box, side, via_at, asked_at):
    """The search's way from START and what it costs, None without one, asked at the ASKED_ATth cell whether there is any"""
    grid, owned = ([np.frombuffer(g, dtype=kind) for g in its or ()] for its, kind in ((occ.grid, np.uint8), (occ.owned, np.uint16)))
    return _kernels().escape_search((occ.nx, occ.ny), grid, box, start, lifted[None], (), {li: lifted[None] - lifted[li] for li in range(3)}, sorted(on), side, None,
                         (owned, [bool(its) and net in its for its in occ.owned_nets]) if owned else None, [None] * 3, net, {}, via_at and (14.0, via_at), asked_at, False)[0]


def test_the_answer_is_the_searchs():
    said = {True: 0, False: 0}
    for seed in range(1500):
        rng = random.Random(seed)
        occ = up._Occ((0.0, 0.0, 0.1 * rng.randint(8, 22), 0.1 * rng.randint(8, 22)), 0.1, ['F.Cu', 'In1.Cu', 'B.Cu'])
        for li in range(3):
            for i in range(len(occ.grid[li])):
                occ.grid[li][i] = rng.random() < 0.42
            if rng.random() < 0.5:
                spans = [(a, b, min(occ.ny - 1, b + rng.randint(0, 3))) for a in range(occ.nx) for b in range(occ.ny) if rng.random() < 0.05]
                occ.stamp_owned(li, spans, frozenset(rng.sample(range(1, 5), 2)))
        edge = rng.randint(0, 2)
        box = edge, edge, occ.nx - 1 - edge, occ.ny - 1 - edge
        sx, sy = rng.randint(box[0], box[2]), rng.randint(box[1], box[3])
        home = {(sx + a, sy + b) for a in range(-2, 3) for b in range(-2, 3) if occ.inside(sx + a, sy + b)}
        foreign = {c for c in home if rng.random() < 0.3}
        lifted = {None: home, **{li: home - foreign - {c for c in home if rng.random() < 0.2} for li in range(3)}}
        on = set(rng.sample(range(3), rng.randint(1, 3)))
        no_via = {c for c in home if rng.random() < 0.7}
        via_at = rng.choice([None, lambda ix, iy: True, lambda ix, iy: (ix, iy) not in no_via])
        ask = (sx, sy, rng.randrange(3)), on, lifted, rng.randint(1, 4), box, rng.choice([None, None, *ON_SIDE]), via_at
        want = walk(occ, *ask)
        way = found(occ, *ask, 1)
        assert way == found(occ, *ask, 10 ** 9) and (way is not None) == want, (seed, want)
        said[want] += 1
    assert min(said.values()) > 300, said


def fanned(at):
    """The array of an in-repo board fanned out, the question asked at the ATth cell"""
    pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb'))
    was, up.WAY_ASKED_AT = up.WAY_ASKED_AT, at
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            tracks, vias, *_rest = generate_bga_fanout(pcb.footprints['U30'], pcb, layers=['F.Cu', 'B.Cu'], track_width=0.1, clearance=0.1, via_size=0.45,
                                                       via_drill=0.2, escape_method='underpad', net_filter=['*', '!GND', '!+*'])
    finally:
        up.WAY_ASKED_AT = was
    return [sorted(tuple(sorted((k, str(v)) for k, v in o.items())) for o in its) for its in (tracks, vias)]


def test_the_fanout_is_the_same():
    asked = fanned(1)
    assert asked == fanned(10 ** 9) and asked[0]


if __name__ == '__main__':
    import time
    for f in (test_the_answer_is_the_searchs, test_the_fanout_is_the_same):
        t = time.time(); f(); print('ok', f.__name__, round(time.time() - t, 1), 's')
