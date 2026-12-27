#!/usr/bin/env python3
"""Fragility refresh (#466): the batched carve and the in-place window rows
rebuild equal the per-disc / concatenating versions they replace.

`_carve_window` stamps every segment step and via disc in one batch (the
carve is AND NOT, so it commutes and is idempotent) and computes the step
points in float64 arrays; `_regen_rows_window` writes kept and new rows into
one preallocated array. Both must give the same st.mask / st.rows, bit for
bit, as the reference implementations kept inline below, on random
segments, vias, windows, half-grid ties, int and float-subclass coordinates
and empty inputs.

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
    win = st.orig[wj0:wj1, wi0:wi1].copy()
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
    st.mask[wj0:wj1, wi0:wi1] = win


def ref_regen_rows_window(fld, st, wj0, wj1, wi0, wi1):
    sub_mask = st.mask[wj0:wj1, wi0:wi1]
    sub_dist = st.dist[wj0:wj1, wi0:wi1]
    emitted = sub_mask & (sub_dist > 0)
    jj, ii = np.nonzero(emitted)
    if len(jj):
        frag = 1.0 - (sub_dist[jj, ii].astype(np.float64) - 1) / fld.depth
        costs = np.maximum(1, (frag * fld.cell_cost
                                * pf.fragility_layer_scale(
                                    st.layer, st.net_name)).astype(np.int32))
        new = np.column_stack([
            np.full(len(jj), st.li, dtype=np.int32),
            (ii + wi0 + st.gx0).astype(np.int32),
            (jj + wj0 + st.gy0).astype(np.int32),
            costs,
        ])
    else:
        new = None
    old = st.rows
    if old is None or len(old) == 0:
        st.rows = new
        return
    gx_lo, gx_hi = st.gx0 + wi0, st.gx0 + wi1
    gy_lo, gy_hi = st.gy0 + wj0, st.gy0 + wj1
    keep = ~((old[:, 2] >= gy_lo) & (old[:, 2] < gy_hi)
             & (old[:, 1] >= gx_lo) & (old[:, 1] < gx_hi))
    kept = pf._rows_kept(old, keep)
    if new is None:
        st.rows = kept
    elif len(kept):
        st.rows = np.concatenate([kept, new])
    else:
        st.rows = new


def _state(rng, H, W, gx0, gy0):
    orig = rng.random((H, W)) > 0.15
    dist = rng.integers(0, 7, (H, W)).astype(np.int32)
    st = pf._PourState(1, 'In2.Cu', 5, gx0, gy0, orig.copy(), dist, None,
                       net_name='GND')
    st.orig = orig
    return st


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
    H, W = st.orig.shape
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
        st_a = _state(rng, H, W, int(rng.integers(-50, 300)),
                      int(rng.integers(-50, 300)))
        st_b = pf._PourState(st_a.li, st_a.layer, st_a.net_id, st_a.gx0,
                             st_a.gy0, st_a.mask.copy(), st_a.dist, None,
                             net_name='GND')
        st_b.orig = st_a.orig
        fld = pf.FragilityField([st_a], coord, depth=4, cell_cost=25,
                                carve_r_mm=float(rng.choice([0.0, 0.1, 0.2])),
                                cache={})
        n_s = int(rng.integers(0, 12)) if trial % 7 else 0
        n_v = int(rng.integers(0, 6)) if trial % 5 else 0
        segs, vias = _cands(rng, st_a, step, n_s, n_v)
        wj0 = int(rng.integers(0, H - 4))
        wi0 = int(rng.integers(0, W - 4))
        wj1 = int(rng.integers(wj0 + 1, H + 1))
        wi1 = int(rng.integers(wi0 + 1, W + 1))
        ref_carve_window(fld, st_a, wj0, wj1, wi0, wi1, segs, vias)
        fld._carve_window(st_b, wj0, wj1, wi0, wi1, segs, vias)
        assert st_a.mask.dtype == st_b.mask.dtype
        assert np.array_equal(st_a.mask, st_b.mask), trial


def test_regen_window_matches_reference():
    rng = np.random.default_rng(4661)
    coord = GridCoord(0.025)
    for trial in range(40):
        H, W = int(rng.integers(10, 50)), int(rng.integers(10, 50))
        st = _state(rng, H, W, int(rng.integers(0, 200)),
                    int(rng.integers(0, 200)))
        if trial % 4 == 0:
            st.mask[:] = False              # no rows at all
        fld = pf.FragilityField([st], coord, depth=4, cell_cost=25,
                                carve_r_mm=0.1, cache={})
        if trial % 3:
            fld._regen_rows(st)
        base = None if st.rows is None else st.rows.copy()
        wj0 = int(rng.integers(0, H - 1))
        wi0 = int(rng.integers(0, W - 1))
        wj1 = int(rng.integers(wj0 + 1, H + 1))
        wi1 = int(rng.integers(wi0 + 1, W + 1))
        sub = st.mask[wj0:wj1, wi0:wi1]
        sub &= rng.random(sub.shape) > (1.0 if trial % 5 == 0 else 0.3)
        st.dist[wj0:wj1, wi0:wi1] = rng.integers(0, 7, sub.shape)
        st.rows = None if base is None else base.copy()
        ref_regen_rows_window(fld, st, wj0, wj1, wi0, wi1)
        want = st.rows
        st.rows = None if base is None else base.copy()
        fld._regen_rows_window(st, wj0, wj1, wi0, wi1)
        got = st.rows
        if want is None:
            assert got is None, trial
        else:
            assert got is not None and got.dtype == want.dtype, trial
            assert np.array_equal(got, want), trial


if __name__ == '__main__':
    test_carve_batch_matches_reference()
    test_regen_window_matches_reference()
    print('OK')
