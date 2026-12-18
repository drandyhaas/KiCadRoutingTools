#!/usr/bin/env python3
"""The pour-launch ladder's rung scan picks exactly what the per-cell loop did.

`_pour_launch_region_cells` used to build a scored tuple for every fill cell
of a rung's window (a 15 mm rung on a fine fill grid is ~10^5 cells), sort
them all and keep the first dozen that pass the weld tests. That one Python
loop was the function's cost on big plane nets. `_launch_rung_best` ranks
the cells with numpy and builds the exact tuple only for cells that can
reach the front, so it must return the very same candidates, in the same
order, bit for bit.

The reference below is the old ladder verbatim: one `found` list grown
across the rungs (copper points and window cells), sorted, filtered best
first, first non-empty rung wins. It is compared against the new ladder on
random windows built to be hostile: a straggler on a grid point (rings of
exactly equal distances), cells on the rung's rim, copper points that
coincide with window cells (duplicate tuples), fragility from 0 to the cap,
negative and zero fragility weights, and pass tests that reject most cells
so the scan has to dig deep.
"""
import itertools
import os
import random
import sys

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from single_ended_routing import _launch_rung_best   # noqa: E402

RUNGS = (1.0, 2.5, 6.0, 15.0)
NBEST = 12


def _window(labels, sx, sy, r, x0, y0, cell, dc, lb):
    nx, ny = labels.shape
    i0 = max(0, int((sx - r - x0) / cell) - dc)
    i1 = min(nx, int((sx + r - x0) / cell) + 1 + dc)
    j0 = max(0, int((sy - r - y0) / cell) - dc)
    j1 = min(ny, int((sy + r - y0) / cell) + 1 + dc)
    if not (i0 < i1 and j0 < j1):
        return None
    win = labels[i0:i1, j0:j1]
    rng = np.random.default_rng(i0 * 7919 + j0)
    dep = rng.integers(0, dc + 1, size=win.shape).astype(np.int16)
    xi, yi = np.nonzero(win == lb)
    return i0, j0, xi, yi, dep


def old_ladder(copper, labels, lb, sx, sy, x0, y0, cell, dc, li, frag_mm,
               deep_mm, passes):
    found = []
    kept = []
    for r in RUNGS:
        for fx, fy, fl in copper:
            d2 = (fx - sx) ** 2 + (fy - sy) ** 2
            if d2 <= r * r:
                found.append((d2 ** 0.5, fx, fy, fl))
        w = _window(labels, sx, sy, r, x0, y0, cell, dc, lb)
        if w is not None:
            i0, j0, xi, yi, dep = w
            for a, b in zip(xi, yi):
                fx = x0 + float(a + i0) * cell
                fy = y0 + float(b + j0) * cell
                d2 = (fx - sx) ** 2 + (fy - sy) ** 2
                if d2 > r * r:
                    continue
                dmm = float(dep[a, b]) * cell
                frag = max(0.0, 1.0 - dmm / deep_mm)
                found.append((d2 ** 0.5 + frag_mm * frag, fx, fy, li))
        found.sort()
        kept = list(itertools.islice((c for c in found if passes(c)), NBEST))
        if kept:
            break
    return kept


def new_ladder(copper, labels, lb, sx, sy, x0, y0, cell, dc, li, frag_mm,
               deep_mm, passes):
    kept = []
    failed = set()
    for r in RUNGS:
        w = _window(labels, sx, sy, r, x0, y0, cell, dc, lb)
        xi = yi = dep = None
        i0 = j0 = 0
        if w is not None:
            i0, j0, xi, yi, dep = w
        kept = _launch_rung_best(copper, xi, yi, dep, i0, j0, x0, y0, cell,
                                 sx, sy, r, li, frag_mm, deep_mm, passes,
                                 NBEST, failed)
        if kept:
            break
    return kept


def _case(seed):
    rnd = random.Random(seed)
    cell = rnd.choice([0.05, 0.1, 0.025, 0.07])
    nx = rnd.randint(20, 150)
    ny = rnd.randint(20, 150)
    x0 = rnd.choice([0.0, 100.0, 87.3, -12.5])
    y0 = rnd.choice([0.0, 55.0, 61.7])
    lb = rnd.randint(1, 3)
    labels = np.where(np.random.default_rng(seed).random((nx, ny))
                      < rnd.choice([0.2, 0.6, 0.95]), lb, 0).astype(np.int32)
    dc = max(1, int(round(0.5 / cell)))
    # straggler on a grid point (equal-distance rings), or anywhere
    if rnd.random() < 0.5:
        sx = x0 + rnd.randint(0, nx - 1) * cell
        sy = y0 + rnd.randint(0, ny - 1) * cell
    else:
        sx = x0 + rnd.uniform(-3, nx * cell + 3)
        sy = y0 + rnd.uniform(-3, ny * cell + 3)
    copper = []
    for _ in range(rnd.randint(0, 6)):
        if rnd.random() < 0.5:   # on a window cell: duplicate tuples
            copper.append((x0 + float(rnd.randint(0, nx - 1)) * cell,
                           y0 + float(rnd.randint(0, ny - 1)) * cell, 0))
        else:
            copper.append((sx + rnd.uniform(-16, 16),
                           sy + rnd.uniform(-16, 16), rnd.choice([0, 1])))
    if copper and rnd.random() < 0.3:
        copper.append(copper[0])
    frag_mm = rnd.choice([1.0, 0.0, 2.5, -0.5])
    rate = rnd.choice([1.0, 0.5, 0.05, 0.002, 0.0])
    salt = rnd.random()

    def passes(c):
        return random.Random(hash((c, salt))).random() < rate
    return (copper, labels, lb, sx, sy, x0, y0, cell, dc, 0, frag_mm, 0.5,
            passes)


def test_rung_scan_matches_cell_loop():
    for seed in range(150):
        args = _case(seed)
        old = old_ladder(*args)
        new = new_ladder(*args)
        assert old == new, (seed, old[:3], new[:3])
        # bit for bit, not just ==
        assert [tuple(float(v).hex() for v in c[:3]) for c in old] == \
            [tuple(float(v).hex() for v in c[:3]) for c in new], seed


def test_known_failures_are_not_retested():
    args = list(_case(7))
    calls = []
    inner = args[-1]

    def passes(c):
        ok = inner(c)
        if not ok:
            calls.append(c)
        return ok
    args[-1] = passes
    new_ladder(*args)
    assert len(calls) == len(set(calls))


if __name__ == '__main__':
    test_rung_scan_matches_cell_loop()
    test_known_failures_are_not_retested()
    print('OK')
