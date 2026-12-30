#!/usr/bin/env python3
"""Fragility refresh (#466): the batched carve equals the per-disc version it
replaces.

`_carve_window` stamps every segment step and via disc in one batch (the
carve is AND NOT, so it commutes and is idempotent) and computes the step
points in float64 arrays. It must give the same fill, bit for bit, as the
reference implementation kept inline below, on random segments, vias,
windows, half-grid ties, int and float-subclass coordinates and empty
inputs. (A change's cost rows: test_fragility_window_rows.py.)

    python3 tests/test_466_fragility_carve_batch.py
"""
import math
import os
import sys
from types import SimpleNamespace

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np                                             # noqa: E402

import plane_fragility as pf                                   # noqa: E402
from routing_config import GridCoord                           # noqa: E402


class _F(float):
    """A float subclass: not a plain type, so the carve takes the loop."""


def ref_carve_window(fld, st, wj0, wj1, wi0, wi1, cand_s, cand_v):
    step = fld.coord.grid_step
    win = (st.cells & st.orig != 0)[wj0:wj1, wi0:wi1]
    for s in cand_s:
        r = max(1, int(round((s.width / 2.0 + fld.carve_r_mm) / step)))
        n = max(1, int(math.hypot(s.end_x - s.start_x,
                                  s.end_y - s.start_y) / step))
        for t in range(n + 1):
            x = s.start_x + (s.end_x - s.start_x) * t / n
            y = s.start_y + (s.end_y - s.start_y) * t / n
            gi, gj = fld.coord.to_grid(x, y)
            fld._stamp_disc(win, gj - st.gy0 - wj0, gi - st.gx0 - wi0, r)
    for v in cand_v:
        r = max(1, int(round((v.size / 2.0 + fld.carve_r_mm) / step)))
        gi, gj = fld.coord.to_grid(v.x, v.y)
        fld._stamp_disc(win, gj - st.gy0 - wj0, gi - st.gx0 - wi0, r)
    return win


def _state(rng, H, W, gx0, gy0):
    return pf._PourState(1, 'In2.Cu', 5, gx0, gy0, rng.random((H, W)) > 0.15, 4, 25)


def _coord_val(rng, lo, hi, step, kind):
    v = float(rng.uniform(lo, hi))
    if kind == 'tie':            # exactly half a grid step: rounding tie
        return (math.floor(v / step) + 0.5) * step
    if kind == 'int':
        return int(round(v))
    if kind == 'sub':
        return _F(v)
    return v


def _cands(rng, st, step, n_s, n_v):
    H, W = st.H, st.W
    x0, y0 = st.gx0 * step, st.gy0 * step
    xl, xh = x0 - 2.0, x0 + W * step + 2.0
    yl, yh = y0 - 2.0, y0 + H * step + 2.0
    kinds = ('f', 'f', 'tie', 'int', 'sub')
    segs = []
    for _ in range(n_s):
        k = kinds[int(rng.integers(len(kinds)))]
        sx = _coord_val(rng, xl, xh, step, k)
        sy = _coord_val(rng, yl, yh, step, k)
        if rng.random() < 0.15:      # zero-length segment
            ex, ey = sx, sy
        else:
            ex = _coord_val(rng, xl, xh, step, k)
            ey = _coord_val(rng, yl, yh, step, k)
        segs.append(SimpleNamespace(start_x=sx, start_y=sy, end_x=ex,
                                    end_y=ey,
                                    width=float(rng.choice([0.1, 0.2,
                                                            0.25, 0.5]))))
    vias = [SimpleNamespace(x=_coord_val(rng, xl, xh, step, 'f'),
                            y=_coord_val(rng, yl, yh, step, 'f'),
                            size=float(rng.choice([0.3, 0.45, 0.6])))
            for _ in range(n_v)]
    return segs, vias


def test_carve_batch_matches_reference():
    rng = np.random.default_rng(466)
    for trial in range(60):
        step = (0.1, 0.05, 0.025)[trial % 3]
        coord = GridCoord(step)
        H, W = int(rng.integers(20, 70)), int(rng.integers(20, 70))
        st = _state(rng, H, W, int(rng.integers(-50, 300)),
                    int(rng.integers(-50, 300)))
        fld = pf.FragilityField([st], coord, depth=4,
                                carve_r_mm=float(rng.choice([0.0, 0.1, 0.2])),
                                cache={})
        n_s = int(rng.integers(0, 12)) if trial % 7 else 0
        n_v = int(rng.integers(0, 6)) if trial % 5 else 0
        segs, vias = _cands(rng, st, step, n_s, n_v)
        wj0 = int(rng.integers(0, H - 4))
        wi0 = int(rng.integers(0, W - 4))
        wj1 = int(rng.integers(wj0 + 1, H + 1))
        wi1 = int(rng.integers(wi0 + 1, W + 1))
        want = ref_carve_window(fld, st, wj0, wj1, wi0, wi1, segs, vias)
        got = fld._carve_window(st, wj0, wj1, wi0, wi1, segs, vias)
        assert want.dtype == got.dtype
        assert np.array_equal(want, got), trial


if __name__ == '__main__':
    test_carve_batch_matches_reference()
    print('OK')
