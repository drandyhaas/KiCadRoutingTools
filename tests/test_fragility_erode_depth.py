#!/usr/bin/env python3
"""Fragility erosion depth: the distance-transform form equals the rounds.

`plane_fragility._erode_depth` gives each filled cell the round in which
4-neighbour erosion peels it off (cells past the array's edge count as fill),
0 for unfilled cells and for cells deeper than `depth`: `depth` whole-array
erosions per #466 refresh window, the largest single cost of a refresh. The
refresh now reads the same numbers off a separable city-block distance
transform (`_erode_depth_dt`). This test holds it -- and `_erode_depth` --
to the rounds as written, kept here as the definition, cell for cell and
dtype for dtype, on random masks (sparse, dense, blobby, empty, full, one
row, one column) at depths from 0 to past the array's size.

    python3 tests/test_fragility_erode_depth.py
"""
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np                                             # noqa: E402

import plane_fragility as pf                                   # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


def rounds(mask, depth):
    """The definition: `depth` rounds of 4-neighbour erosion, the band each
    round peels off getting the round's number."""
    dist = np.zeros(mask.shape, dtype=np.int16)
    cur = mask.copy()
    for d in range(1, depth + 1):
        inner = cur.copy()
        inner[1:, :] &= cur[:-1, :]
        inner[:-1, :] &= cur[1:, :]
        inner[:, 1:] &= cur[:, :-1]
        inner[:, :-1] &= cur[:, 1:]
        band = cur & ~inner
        dist[band] = d
        cur = inner
        if not cur.any():
            break
    return dist


def masks(rng):
    for H, W in ((1, 1), (1, 17), (23, 1), (2, 2), (9, 31), (40, 40),
                 (61, 37), (120, 90)):
        yield H, W, np.zeros((H, W), dtype=bool)
        yield H, W, np.ones((H, W), dtype=bool)
        for p in (0.02, 0.2, 0.6, 0.97):
            yield H, W, rng.random((H, W)) < p
        # blobs: a filled field with a few holes and slots cut in it
        m = np.ones((H, W), dtype=bool)
        for _ in range(rng.integers(1, 5)):
            j, i = rng.integers(0, H), rng.integers(0, W)
            m[max(0, j - 2):j + 3, max(0, i - 1):i + 2] = False
        yield H, W, m
    # a large window with a slot and a ring, the refresh's shape
    m = np.ones((300, 420), dtype=bool)
    m[140:150, 30:400] = False
    m[40:260, 200:205] = False
    yield 300, 420, m


def main():
    rng = np.random.default_rng(20261207)
    for name, fn in (('rounds', pf._erode_depth),
                     ('distance transform', pf._erode_depth_dt)):
        n = same = 0
        for H, W, m in masks(rng):
            for depth in (0, 1, 2, 3, 7, 20, H + W + 5):
                got = fn(m, depth)
                want = rounds(m, depth)
                n += 1
                ok = (got.dtype == want.dtype and got.shape == want.shape
                      and np.array_equal(got, want))
                same += ok
                if not ok:
                    bad = np.argwhere(got != want)[:3].tolist()
                    print(f'    {name} {H}x{W} depth {depth}: differ at {bad}')
        check(f'{name} depth equals the erosion rounds', same == n,
              f'{same}/{n} masks x depths')
    check('the cases reach the cap', any(
        rounds(m, 3).max() == 3 for _h, _w, m in masks(rng)))
    if FAILS:
        print(f'FAILED: {FAILS}')
        sys.exit(1)
    print('test_fragility_erode_depth: OK')


if __name__ == '__main__':
    main()
