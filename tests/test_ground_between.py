#!/usr/bin/env python3
"""WHETHER THERE IS A WAY AT ALL (grid_router.ground_between) IS WHAT A SEARCH WITH NO END TO ITS STEPS WOULD SAY.

  python3 tests/test_ground_between.py [MAPS [SEED]]

A search that finds nothing goes through all the ground it can reach before it says so. ground_between takes the free ground of the map as runs of cells,
joins those that touch and those a via may join, and tells whether two groups of cells stand on or beside one piece of it, and how large their ground is.
On random maps of one to four layers, some without a fence, with blocked cells that go and that stay, BGA zones and cells allowed in them, sources and targets
that open their own cell, free vias, vias of a second size, forbidden layers, thin tracks and wide ones, one width a layer too:

1. it says yes where a search from one side reaches the other, and no where neither does: a cell that nobody may enter, but whoever stands on it may leave,
   joins one way alone;
2. where it says no, the ground of a side is as large as what its search has closed, but for the cells the side itself stands on;
3. a cell that both sides have joins them; a layer nobody may use joins nobody.
"""
import os
import random
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from grid_router import GridObstacleMap, GridRouter, ground_between                              # noqa: E402

BAD, N, SAID = [], [0], {}
ANY = 200_000            # (steps: several times the cells a fenced map has; past an open side a search goes on for ever)


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def random_map(rng):
    """a map, the cells of its two sides, the layers forbidden, the margin of the track, the size of via"""
    layers, n, dense = rng.randint(1, 4), rng.choice((12, 25, 40, 70)), rng.uniform(.2, .62)
    m, ox, oy, fence = GridObstacleMap(layers), rng.randint(-200, 200), rng.randint(-200, 200), rng.random() < .85
    put = lambda f, rows, k: rows and f(np.array(rows, dtype=np.int32).reshape(-1, k))           # noqa: E731
    cells, stay, vias = [], [], []
    for layer in range(layers):
        for x in range(n):
            for y in range(n):
                if rng.random() < dense:
                    (stay if rng.random() < .2 else cells).append((x + ox, y + oy, layer))
        if fence:
            stay += [(x + ox, y + oy, layer) for k in range(-1, n + 1) for x, y in ((k, -1), (k, n), (-1, k), (n, k))]
    share = rng.uniform(.3, 1.0)
    for x in range(-1, n + 1):
        for y in range(-1, n + 1):
            if rng.random() < share or fence and (x in (-1, n) or y in (-1, n)):
                vias.append((x + ox, y + oy))
    put(m.add_blocked_cells_batch, cells, 3)
    put(m.add_static_blocked_cells_batch, stay, 3)
    k = rng.randint(0, len(vias))
    put(m.add_blocked_vias_batch, vias[:k], 2)
    put(m.add_static_blocked_vias_batch, vias[k:], 2)
    rung = int(rng.random() < .3)
    if rung:
        put(lambda rows: m.add_blocked_vias_rung_batch(1, rows), [v for v in vias if rng.random() < .8], 2)

    def at():
        return rng.randrange(n) + ox, rng.randrange(n) + oy
    if rng.random() < .3:
        m.add_free_vias_batch([at() for _ in range(rng.randint(1, 4))])
    if rng.random() < .3:
        x, y = at()
        m.set_bga_zone(x, y, x + rng.randint(1, n // 2), y + rng.randint(1, n // 2))
        for _ in range(rng.randint(0, 40)):
            m.add_allowed_cell(*at())
    a, b = ([(*at(), rng.randrange(layers)) for _ in range(rng.randint(1, 3))] for _ in 'ab')
    if rng.random() < .5:
        for c in a + b:
            m.add_source_target_cell(*c)
    margin = rng.choice((0.0, 0.0, 0.6, 1.0, 1.5, 2.3))
    if rng.random() < .2:
        margin = [margin * rng.choice((0, 1)) for _ in range(layers)]
    return m, a, b, [rng.random() < .2 for _ in range(layers)], margin, rung


def main(maps=400, seed=1):
    rng, wrong, sizes = random.Random(seed), [], []
    for k in range(maps):
        m, a, b, forbidden, margin, rung = random_map(rng)
        router = GridRouter(via_cost=100, h_weight=1.0, layer_costs=[-1000 if f else 1000 for f in forbidden])
        joined, ground_a, ground_b = ground_between(m, a, b, forbidden, margin, rung)
        runs = [router.route_multi(m, s, t, ANY, track_margin=margin, via_rung=rung) for s, t in ((a, b), (b, a))]
        way = any(path is not None for path, _its, _st in runs)
        wide = any(margin) if isinstance(margin, list) else margin > 0
        SAID[way, wide] = SAID.get((way, wide), 0) + 1
        if way != joined:
            wrong.append((k, way, joined))
        if not way:
            sizes += [abs(st['closed_set_size'] - g) - len(s) for (_p, its, st), g, s in zip(runs, (ground_a, ground_b), (a, b)) if its < ANY]
    check(f'1. {maps} maps: the same word as the search', not wrong, wrong[:5])
    check('1. ...with a way and without, for thin tracks and wide', len(SAID) == 4 and min(SAID.values()) > maps / 50, SAID)
    check(f'2. the ground of {len(sizes)} sides is as large as what their search closed', sizes and max(sizes) <= 0, max(sizes or [0]))

    m = GridObstacleMap(2)
    m.add_static_blocked_cells_batch(np.array([(x, y, 0) for x in range(9) for y in range(9) if x in (0, 4, 8) or y in (0, 8)], dtype=np.int32))
    left, right = [(2, 4, 0)], [(6, 4, 0)]
    m.add_blocked_vias_batch(np.array([(x, y) for x in range(-1, 10) for y in range(-1, 10)], dtype=np.int32))
    check('3. two rooms side by side, no via: apart, 21 cells each', ground_between(m, left, right) == (False, 21, 21), ground_between(m, left, right))
    m.add_free_vias_batch([(2, 2), (6, 6)])
    check('3. a hole in each: joined through the other layer', ground_between(m, left, right)[0])
    check('3. ...not where nobody may use it', not ground_between(m, left, right, [False, True])[0])
    check('3. a cell that both have', ground_between(m, left + right, right, [False, True])[0])
    # (both on a layer the net is kept off: each may leave it by a via, and none may come back)
    way = ground_between(m, [(2, 2, 0)], [(6, 6, 0)], [True, False])
    check('3. two cells on a layer nobody may use, over open ground of another: no search enters either', not way[0] and way[1] == way[2] > 0, way)
    check('3. ...one of them there, the other on the open layer: joined', ground_between(m, [(2, 2, 0)], [(6, 6, 1)], [True, False])[0])


if __name__ == '__main__':
    main(*map(int, sys.argv[1:]))
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
