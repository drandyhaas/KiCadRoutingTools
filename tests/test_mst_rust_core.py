#!/usr/bin/env python3
"""connectivity.compute_mst_edges runs Prim in the Rust core
(grid_router.mst_prim, Euclidean; grid_router.mst_l1, Manhattan) and gives
exactly what the numpy Prim it replaced gave: the same edges, in the same
order, with the same distances, bit for bit -- point 0 first, the lowest
index among equal keys, a key lowered only by a strictly shorter edge.

The numpy form is kept here as the reference. Point sets: random, free and
on a 0.05 grid (where equal keys are common), both distances, sizes 0-200.

    python3 tests/test_mst_rust_core.py
"""
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))

from connectivity import compute_mst_edges  # noqa: E402


def reference(points, use_manhattan=False):
    """The numpy Prim compute_mst_edges used before (O(n^2) memory)."""
    if len(points) < 2:
        return []
    if len(points) == 2:
        if use_manhattan:
            d = abs(points[0][0] - points[1][0]) + abs(points[0][1] - points[1][1])
        else:
            d = np.sqrt((points[0][0] - points[1][0]) ** 2 + (points[0][1] - points[1][1]) ** 2)
        return [(0, 1, float(d))]
    n = len(points)
    pts = np.asarray(points, dtype=np.float64)
    xs, ys = pts[:, 0], pts[:, 1]
    in_tree = np.zeros(n, dtype=bool)
    nearest = np.zeros(n, dtype=np.intp)
    edges = []
    dx = xs[None, :] - xs[:, None]
    dy = ys[None, :] - ys[:, None]
    dist = np.abs(dx) + np.abs(dy) if use_manhattan else np.sqrt(dx * dx + dy * dy)
    in_tree[0] = True
    min_dist = dist[0].copy()
    min_dist[0] = np.inf
    for _ in range(n - 1):
        j = int(np.argmin(min_dist))
        d = float(min_dist[j])
        if not np.isfinite(d):
            break
        in_tree[j] = True
        min_dist[j] = np.inf
        edges.append((int(nearest[j]), j, d))
        row = dist[j]
        upd = (~in_tree) & (row < min_dist)
        min_dist[upd] = row[upd]
        nearest[upd] = j
    return edges


def main():
    rng = random.Random(20261206)
    bad = 0
    sets = 0
    for k in range(800):
        n = rng.choice([0, 1, 2, 3, 5, 8, 20, 60, 200])
        grid = k % 2 == 0
        pts = []
        for _ in range(n):
            x, y = rng.uniform(0, 40), rng.uniform(0, 30)
            if grid:
                x, y = round(x / 0.05) * 0.05, round(y / 0.05) * 0.05
            pts.append((x, y))
        for manhattan in (False, True):
            sets += 1
            got = compute_mst_edges(pts, use_manhattan=manhattan)
            want = reference(pts, use_manhattan=manhattan)
            if got != want:
                bad += 1
                if bad <= 3:
                    first = next((i for i, (a, b) in enumerate(zip(got, want)) if a != b), min(len(got), len(want)))
                    print(f"  FAIL set {k} n={n} grid={grid} manhattan={manhattan}: edge {first}: "
                          f"{got[first:first + 1]} vs {want[first:first + 1]}")
    if bad:
        print(f"{bad} of {sets} point sets differ from the numpy Prim")
        return 1
    print(f"PASS: {sets} point sets (free and on a 0.05 grid, both distances, 0-200 points): "
          f"the same edges, order and distances as the numpy Prim")
    return 0


if __name__ == '__main__':
    sys.exit(main())
