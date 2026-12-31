#!/usr/bin/env python3
"""A lane's room on the router's grid, asked of many straights at once (awx/whole_snap.py: Cells).

  python3 tests/test_622_snap_cells.py

Before a lane is searched on the grid, the cells of its band are marked that lie within a bar of another lane's track or via, and those that are the share of a lane still to be laid. Asked straight by
straight of every cell in its box, that was more than half of the time a wide bus took to come onto the grid: beside a lane across the board run the others' long slants. The cells are asked by squares
and their blocks, by the squares of their distances.

1. the cells within its bar of a straight or a point, moved by an offset or not, are those a plain reading of every cell for every straight finds, those that stand just at it too;
2. so are the cells of a share: nearer to the straight than its bar more than to the lane's own line, in its box grown by the bar and the band;
3. some blocks at a time or all at once, and none at all;
4. what the router's map says of a mask's cells, read a window at a time (blocked_on), is what it says of each: a track's on each layer, a via's, some of it off the map;
5. of many straights, those that come within a length of a point (Straights) hold all that do by the plain measure, in their order, and hardly another.
"""
import ast
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
G, BAND, EPS = 0.05, 0.55, 1e-3
tree = ast.parse(open(os.path.join(ROOT, 'awx', 'whole_snap.py'), encoding='utf-8').read())
fns = [n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in ('Cells', 'seg_pts_dist', 'blocked_on', 'Straights')]
if len(fns) != 4:
    raise SystemExit('BROKEN TEST: awx/whole_snap.py lacks Cells, seg_pts_dist, blocked_on or Straights')
ns = {'np': np, 'g': G, 'BAND': BAND, 'EPS': EPS}
exec(compile(ast.Module(body=fns, type_ignores=[]), 'whole_snap.py', 'exec'), ns)
Cells, seg_pts_dist = ns['Cells'], ns['seg_pts_dist']
BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


rng = np.random.default_rng(622)


def window(P):
    """(xs, ys, the cells' points, their distance from the line P) of a lane's window"""
    lo, hi = P.min(axis=0) - BAND - G, P.max(axis=0) + BAND + G
    xs, ys = (np.arange(math.floor(a / G), math.ceil(b / G) + 1) * G for a, b in zip(lo, hi))
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    return xs, ys, X, Y, np.min([seg_pts_dist(a, b, X, Y) for a, b in zip(P, P[1:])], axis=0)


def plain(own, xs, ys, X, Y, its, share, ox, oy):
    """every cell read for every straight"""
    out = np.zeros(X.shape, bool)
    for p, q, bar in its:
        d = seg_pts_dist(p, q, X + ox, Y + oy)
        if share:
            r = bar + BAND
            i, j = np.arange(len(xs))[:, None], np.arange(len(ys))[None]
            out |= (d - own < bar - EPS) & (math.floor((min(p[0], q[0]) - r - ox - xs[0]) / G) <= i) & (i <= math.ceil((max(p[0], q[0]) + r - ox - xs[0]) / G)) \
                & (math.floor((min(p[1], q[1]) - r - oy - ys[0]) / G) <= j) & (j <= math.ceil((max(p[1], q[1]) + r - oy - ys[0]) / G))
        else:
            out |= d < bar + EPS
    return out


wrong, marked = {False: 0, True: 0}, {False: 0, True: 0}
for turn in range(24):
    P = np.cumsum(np.vstack([rng.uniform(0, 5, 2), rng.uniform(-3, 5, (4, 2))]), axis=0)
    xs, ys, X, Y, own = window(P)
    near = own <= BAND + 2 * G
    cells = Cells(near, xs, ys, own)
    its = []
    for _ in range(60):
        p, q = rng.uniform((xs[0], ys[0]), (xs[-1], ys[-1]), (2, 2))
        p, q = (np.round(p / G) * G, np.round(q / G) * G) if rng.random() < 0.5 else (p, q)
        its.append((p, p if rng.random() < 0.3 else q, float(rng.choice([0.2, 0.25, 0.4, 0.25 - EPS, 0.3 + EPS]))))
    for share in (False, True):
        for ox, oy in ((0.0, 0.0), (0.13, -0.21)):
            arr = np.zeros(X.shape, bool)
            cells.mark(arr, its, share, ox, oy)
            want = plain(own, xs, ys, X, Y, its, share, ox, oy) & near
            wrong[share] += int((arr != want).sum())
            marked[share] += int(want.sum())
check('1. within its bar of a straight or a point', not wrong[False] and marked[False] > 1000, (wrong, marked))
check('2. the share of a lane still to be laid', not wrong[True] and marked[True] > 1000, (wrong, marked))
P = np.array([(0.0, 0.0), (60.0, 0.0)])
xs, ys, X, Y, own = window(P)
cells = Cells(own <= BAND + 2 * G, xs, ys, own)
its = [((x, -1.0), (x + 0.4, 1.0), 0.05) for x in np.arange(0, 59, 0.05).tolist()]
want = plain(own, xs, ys, X, Y, its, False, 0.0, 0.0) & (own <= BAND + 2 * G)
for some in (7, 1 << 20):
    cells.AT_ONCE = some
    arr = np.zeros(X.shape, bool)
    cells.mark(arr, its)
    check(f'3. {some} blocks at a time', np.array_equal(arr, want), int(arr.sum()))
arr = np.zeros(X.shape, bool)
cells.mark(arr, [])
cells.mark(arr, [((0.0, 9.0), (60.0, 9.0), 0.3)], True)
check('3. no straight, and none near', not arr.any())

# 4. the router's map
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
from grid_router import GridObstacleMap  # noqa: E402
real = GridObstacleMap(2)
at = rng.integers(-40, 260, (9000, 2)).astype(np.int32)
real.add_blocked_cells_batch(np.column_stack([at, rng.integers(0, 2, len(at))]).astype(np.int32))
real.add_blocked_vias_batch(at[::3] + 5)
on = np.zeros((210, 170), bool)
for i in range(len(on)):
    on[i, max(0, i - 60):max(0, i - 60) + 45] = i % 70 != 5               # (a band aslant, a row of it empty here and there)
for layer in (0, 1, None):
    each = (lambda a, b: real.is_via_blocked(a, b)) if layer is None else lambda a, b, layer=layer: real.is_blocked(a, b, layer)
    want = np.array([[not on[i, j] or each(i - 30, j - 20) for j in range(on.shape[1])] for i in range(len(on))])
    got = ns['blocked_on'](real, on, -30, -20, layer)
    check(f'4. the map read by windows, {"a via" if layer is None else f"layer {layer}"}', np.array_equal(got, want) and 0 < int((want & on).sum()) < int(on.sum()), int((got != want).sum()))

# 5. the straights near a point
missed = more = some = 0
for turn in range(300):
    its, wide = np.round(rng.uniform(0, 6, (rng.integers(0, 90), 4)), 1), rng.uniform(0, 0.4)
    its[::4, 2:] = its[::4, :2]
    c, r = np.round(rng.uniform(0, 6, 2), 1), float(rng.choice([0.1, 0.5, 1.3]))
    d = np.array([float(seg_pts_dist(q[:2], q[2:], c[0], c[1])) - wide for q in its])
    want, got = np.flatnonzero(d < r).tolist() if len(its) else [], ns['Straights'](its, wide).near(c, r)
    missed += [i for i in got if d[i] < r] != want or got != sorted(got)
    more += sum(d[i] > r + 2e-6 for i in got)
    some += len(want)
check('5. the straights that come within a length of a point', not missed and not more and some > 500, (missed, more, some))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
