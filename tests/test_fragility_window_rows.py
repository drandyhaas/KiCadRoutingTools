#!/usr/bin/env python3
"""Fragility refresh: the cost rows of the strips a change touches are the whole pour's.

A pour island's cost rows stand in tables of STRIP grid rows each, and a refresh makes anew only those its window touches: outside the window nothing of the
raster moved. This test changes the fill and the depths of random islands within random windows (`_PourState.carve`) and requires, each time, that the island's
rows are those of the whole raster by the formula as first written, cell for cell, one row a cell, and that a strip the window does not touch is left as it was.

    python3 tests/test_fragility_window_rows.py
"""
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np                                             # noqa: E402

import plane_fragility as pf                                   # noqa: E402


def in_order(rows):
    return rows[np.lexsort((rows[:, 3], rows[:, 2], rows[:, 1], rows[:, 0]))]


def rows_as_first_written(li, gx0, gy0, mask, dist, depth, cell_cost):
    jj, ii = np.nonzero(mask & (dist > 0))
    frag = 1.0 - (dist[jj, ii].astype(np.float64) - 1) / depth
    costs = np.maximum(1, (frag * cell_cost).astype(np.int32))
    return in_order(np.column_stack([np.full(len(jj), li, dtype=np.int32), (ii + gx0).astype(np.int32), (jj + gy0).astype(np.int32), costs]))


def main():
    rng = np.random.default_rng(20261201)
    for trial in range(60):
        H, W, depth = int(rng.integers(3, 230)), int(rng.integers(3, 90)), int(rng.choice([4, 20, 63, 64, 160]))
        mask = rng.random((H, W)) > float(rng.choice([0.0, 0.03, 0.45, 1.0]))
        st = pf._PourState(2, 'In1.Cu', 7, 120, -40, mask, depth, 25.7 * depth)
        assert st.cells.dtype == (np.uint8 if depth < 64 else np.uint16), (depth, st.cells.dtype)
        dist = pf._erode_depth(mask, depth)
        for _change in range(4):
            assert np.array_equal(in_order(np.vstack(st.strips)), rows_as_first_written(2, 120, -40, mask, dist, depth, 25.7 * depth)), trial
            j0, i0 = int(rng.integers(0, H - 1)), int(rng.integers(0, W - 1))
            j1, i1 = int(rng.integers(j0 + 1, H + 1)), int(rng.integers(i0 + 1, W + 1))
            rj, ri = min(int(rng.integers(0, 3)), (j1 - j0 - 1) // 2), min(int(rng.integers(0, 3)), (i1 - i0 - 1) // 2)
            fill = (rng.random((j1 - j0, i1 - i0)) > 0.4) & (st.cells[j0:j1, i0:i1] & st.orig != 0)     # (a carve only takes away from the fill as of batch start)
            deep = rng.integers(0, depth + 1, fill.shape).astype(np.int16)
            inner = np.s_[rj:j1 - j0 - rj, ri:i1 - i0 - ri]
            mask, dist, was = mask.copy(), dist.copy(), list(st.strips)
            mask[j0:j1, i0:i1] = fill
            dist[j0:j1, i0:i1][inner] = deep[inner]
            st.carve(j0, j1, i0, i1, fill, deep, inner)
            for k, (a, b) in enumerate(zip(was, st.strips)):
                assert (a is b) == (not (k * pf.STRIP < j1 and (k + 1) * pf.STRIP > j0)), (trial, k)
        assert np.array_equal(in_order(np.vstack(st.strips)), rows_as_first_written(2, 120, -40, mask, dist, depth, 25.7 * depth)), trial
    print('test_fragility_window_rows: OK')


if __name__ == '__main__':
    main()
