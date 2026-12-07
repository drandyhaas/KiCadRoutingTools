#!/usr/bin/env python3
"""Fragility refresh: the windowed rows rebuild equals the whole-state one.

`FragilityField.refresh` re-erodes only the dirty window, so it can also
rebuild only that window's cost rows: outside the window neither st.mask nor
st.dist moved (both writes are window-clipped), and inside it the same cells
are evaluated with the same float64 arithmetic. This test drives
`_regen_rows` and `_regen_rows_window` with random states and windows and
requires the published rows to be equal element for element.

    python3 tests/test_fragility_window_rows.py
"""
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np                                             # noqa: E402

import plane_fragility as pf                                   # noqa: E402


class _Coord:
    grid_step = 0.025
    inv_step = 40.0

    @staticmethod
    def to_float(gx, gy):
        return (gx * 0.025, gy * 0.025)

    @staticmethod
    def to_grid(x, y):
        return (round(x * 40.0), round(y * 40.0))


def _norm(rows):
    if rows is None or len(rows) == 0:
        return np.zeros((0, 4), dtype=np.int64)
    return rows[np.lexsort((rows[:, 2], rows[:, 1], rows[:, 0]))].astype(np.int64)


def main():
    rng = np.random.default_rng(20261201)
    coord = _Coord()
    for trial in range(12):
        H, W = 38, 46
        mask = rng.random((H, W)) > 0.45
        dist = rng.integers(0, 7, (H, W)).astype(np.int32)
        st = pf._PourState(2, 'In1.Cu', 7, 120, 240, mask, dist, None,
                           net_name='GND')
        fld = pf.FragilityField([st], coord, depth=4, cell_cost=25,
                                carve_r_mm=0.1, cache={})
        fld._regen_rows(st)
        base = st.rows.copy() if st.rows is not None else None
        j0 = int(rng.integers(1, H - 12))
        i0 = int(rng.integers(1, W - 12))
        j1 = j0 + int(rng.integers(3, 12))
        i1 = i0 + int(rng.integers(3, 12))
        st.mask[j0:j1, i0:i1] = rng.random((j1 - j0, i1 - i0)) > 0.4
        st.dist[j0:j1, i0:i1] = rng.integers(0, 7, (j1 - j0, i1 - i0)).astype(np.int32)
        st.rows = None
        fld._regen_rows(st)
        full = _norm(st.rows)
        st.rows = base
        fld._regen_rows_window(st, j0, j1, i0, i1)
        inc = _norm(st.rows)
        assert full.shape == inc.shape, (trial, full.shape, inc.shape)
        assert np.array_equal(full, inc), trial
    # The rows a window keeps are taken as 16-byte items (`_rows_kept`): the
    # same array as rows[keep] -- values, dtype, shape and ORDER, which the
    # sorted comparison above cannot see -- and any other array goes through
    # rows[keep] itself.
    for n in (0, 1, 7, 1000):
        rows = rng.integers(-5, 4000, (n, 4)).astype(np.int32)
        for p in (0.0, 0.3, 1.0):
            keep = rng.random(n) < p
            for r in (rows, np.asfortranarray(rows), rows.astype(np.int64)):
                got, want = pf._rows_kept(r, keep), r[keep]
                assert got.dtype == want.dtype and got.shape == want.shape, n
                assert np.array_equal(got, want), (n, p)
    print('test_fragility_window_rows: OK')


if __name__ == '__main__':
    main()
