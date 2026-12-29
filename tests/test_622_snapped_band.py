#!/usr/bin/env python3
"""The band of a lane that stands on the router's grid (awx/whole_ctx.py: install's band_of).

  python3 tests/test_622_snapped_band.py

A plan put on the grid is laid lane by lane in a band just wide enough to hold each: the cells within half a grid step of its line, on the line's own layer, a grid step and a half round its two ends,
its vias' cells on every layer. Read of every cell of the lane's window for each of its pieces it was a minute of the audit of a bus of 69 lanes, so each piece is asked of the cells about it alone.

1. the cells opened are those that the distances to every piece, end and via open, on each layer, with slack or none;
2. every layer's pieces on a layer asked for with all layers open;
3. a piece that leaves the window opens what of it lies inside.
"""
import math
import os
import random
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import whole_ctx  # noqa: E402

BAD, N, G = [], [0], 0.1


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def lane(rng):
    """(its pieces [(x, y, x, y, layer)], its vias) of a line on the grid in the eight directions"""
    at, L, pieces, vias = (round(rng.uniform(2, 8), 1), round(rng.uniform(2, 8), 1)), 'F.Cu', [], []
    for _ in range(9):
        dx, dy = rng.choice([(1, 0), (0, 1), (1, 1), (1, -1), (-1, 0), (0, -1)])
        n = rng.randint(3, 25)
        to = (round(at[0] + dx * n * G, 1), round(at[1] + dy * n * G, 1))
        pieces.append((*at, *to, L))
        if rng.random() < 0.3:
            L = 'B.Cu' if L == 'F.Cu' else 'F.Cu'
            vias.append(to)
        at = to
    return pieces, vias


def far(x, y, a, b):
    d = (b[0] - a[0], b[1] - a[1])
    t = max(0.0, min(1.0, ((x - a[0]) * d[0] + (y - a[1]) * d[1]) / (d[0] ** 2 + d[1] ** 2))) if d != (0, 0) else 0.0
    return math.hypot(x - a[0] - t * d[0], y - a[1] - t * d[1])


rng, wrong, opened = random.Random(622), {}, 0
for turn in range(6):
    pieces, vias = lane(rng)
    geo = {'lanes': {'A': {'pieces': pieces, 'xy': [pieces[0][:2]] + [p[2:4] for p in pieces]}}, 'vias': [('A', *v) for v in vias]}
    c = types.SimpleNamespace(members=['A'], lane_xy={}, spine=None)
    whole_ctx.install(types.SimpleNamespace(cfg=types.SimpleNamespace(grid_step=G), pairs={}), c, geo)
    xs, ys = np.arange(10, 90) * G, np.arange(10, 90) * G
    ends = pieces[0][:2], pieces[-1][2:4]
    for slack in (0.0, 0.05):
        for every in (False, True):
            band = c.band_of('A', slack, every)
            for L in ('F.Cu', 'B.Cu'):
                got = band(xs, ys, L)
                want = np.array([[any(far(x, y, p[:2], p[2:4]) <= G / 2 + slack + 1e-9 for p in pieces if every or p[4] == L) or any(far(x, y, e, e) <= 1.5 * G + slack + 1e-9 for e in ends)
                                  or any(far(x, y, v, v) <= G / 2 + slack + 1e-9 for v in vias) for y in ys.tolist()] for x in xs.tolist()])
                wrong[turn, slack, every, L] = int((got != want).sum())
                opened += int(want.sum())
check('1. the cells within half a grid step of its line on that layer, round its ends and at its vias, with slack and without', not any(v for (_t, _s, e, _L), v in wrong.items() if not e), wrong)
check('2. every layer open: its pieces of both layers on either', not any(v for (_t, _s, e, _L), v in wrong.items() if e), wrong)
pieces = [(0.5, 3.0, 3.0, 3.0, 'F.Cu'), (3.0, 3.0, 12.0, 3.0, 'F.Cu'), (12.0, 3.0, 12.0, 5.0, 'F.Cu')]
c = types.SimpleNamespace(members=['A'], lane_xy={}, spine=None)
whole_ctx.install(types.SimpleNamespace(cfg=types.SimpleNamespace(grid_step=G), pairs={}), c, {'lanes': {'A': {'pieces': pieces, 'xy': [(0.5, 3.0), (3.0, 3.0), (12.0, 3.0), (12.0, 5.0)]}}, 'vias': []})
got = c.band_of('A')(np.arange(10, 90) * G, np.arange(10, 90) * G, 'F.Cu')
check('3. a line that comes in at one side of the window and leaves by the other: one row of cells across it', got.sum() == 80 and got[:, 20].all() and opened > 5000, (int(got.sum()), opened))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
