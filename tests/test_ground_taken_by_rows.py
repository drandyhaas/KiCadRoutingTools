#!/usr/bin/env python3
"""What a wide supply takes from a large board is held in memory once, not a dozen times over.

Two places wrote out every cell of every disc and rectangle round a supply's copper before they put together those that are the same. On a board of
200 x 150 mm with six layers and 800 nets the plan of all nets took 14 GB for the room of one wide way (plan_together.room_of), and the pair step 4 GB for the
cells one net blocks (obstacle_cache), of which one in five was left.

1. plan_together.under_disc, the cells under a disc round each cell of a way, are those written out: ways at random, straight and staired, over the layers' and
   the board's rims, discs of 1 to 25 cells, an empty way
2. ...for a way of 12,000 cells and a disc of 60 cells' reach in less than 0.3 GB, where the cells written out are 135 million
3. obstacle_cache._unique_rows of several arrays is that of the arrays put together, near and so far apart that they are sorted, and so is what _Rows leaves of
   the arrays it is handed one after the other, however often it puts them together on the way
4. ...forty arrays of a million rows, the same places again and again: in less than 0.4 GB beside the arrays, where put together they are 0.5 and marked at once 2

    python3 tests/test_ground_taken_by_rows.py
"""
import os
import random
import sys
import tracemalloc

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import obstacle_cache as OC                                      # noqa: E402
from plan_together import under_disc                             # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def disc_of(r):
    k = int(r) + 1
    return np.asarray([(x, y) for x in range(-k, k + 1) for y in range(-k, k + 1) if x * x + y * y < r * r - 1e-9], dtype=np.int64)


def written_out(rows, cols, disc, W, H):
    out = set()
    for y, x in zip(rows.tolist(), cols.tolist()):
        out |= {(y + dy) * W + x + dx for dx, dy in disc.tolist() if 0 <= y % H + dy < H and 0 <= x + dx < W}
    return sorted(out)


def way(r, n, W, H, layers):
    """N cells one beside the other, now and then on another layer"""
    y, x, l, out = r.randrange(H), r.randrange(W), r.randrange(layers), []
    dy, dx = 0, 1
    for _ in range(n):
        if r.random() < .1:
            dy, dx = r.choice([(0, 1), (1, 0), (1, 1), (-1, 1), (0, -1), (-1, 0)])
        if r.random() < .03:
            l = r.randrange(layers)
        y, x = min(max(y + dy, 0), H - 1), min(max(x + dx, 0), W - 1)
        out.append((l * H + y, x))
    return np.asarray(out, dtype=np.int64).reshape(-1, 2).T


def peak(fn):
    tracemalloc.start()
    fn()
    got = tracemalloc.get_traced_memory()[1] / 2 ** 30
    tracemalloc.stop()
    return got


def main():
    r, other = random.Random(5), []
    for _ in range(300):
        W, H, layers = r.randrange(20, 90), r.randrange(20, 90), r.randrange(1, 5)
        rows, cols = way(r, r.randrange(1, 120), W, H, layers)
        disc = disc_of(r.choice((1.0, 1.5, 3, 7.3, 12, 25)))
        got = under_disc(rows, cols, disc, W, H)
        if got.tolist() != written_out(rows, cols, disc, W, H) or got.dtype != np.int64:
            other.append((W, H, layers, len(rows), len(disc)))
    check('1. the cells under the discs of 300 ways are those written out', not other, other[:3])
    check('   of no way, none', len(under_disc(np.zeros(0, dtype=np.int64), np.zeros(0, dtype=np.int64), disc_of(3), 9, 9)) == 0)
    rows, cols = way(r, 12000, 4000, 3000, 6)
    gb = peak(lambda: under_disc(rows, cols, disc_of(60), 4000, 3000))
    check('2. a way of 12,000 cells, a disc of 11,000', gb < .3, f'{gb:.2f} GB')

    rng, other = np.random.default_rng(3), []
    for far in (40, 4000):                      # (the second: a box of more cells than are marked)
        parts = [rng.integers(-far, far, size=(int(rng.integers(1, 3000)), 3)).astype(np.int32) for _ in range(9)]
        for p in parts:
            p[:, 2] = np.abs(p[:, 2]) % 7
        together = OC._unique_rows(np.concatenate(parts))
        want = np.unique(np.concatenate(parts), axis=0)
        same = lambda a, b: a.dtype == b.dtype and np.array_equal(a, b)                         # noqa: E731
        was, OC._ROWS_BEFORE_MARKING = OC._ROWS_BEFORE_MARKING, 2000
        try:
            rows_ = OC._Rows()
            for p in parts:
                rows_.append(p)
        finally:
            OC._ROWS_BEFORE_MARKING = was
        got = [OC._unique_rows(*parts), OC._unique_rows(*rows_)]
        if not all(same(g, together) for g in got) or not np.array_equal(np.unique(together, axis=0), want) or not len(rows_) < len(parts):
            other.append((far, len(rows_), [len(g) for g in got], len(want)))
    check('3. several arrays are marked as they are put together', not other, other)
    parts = [np.stack([np.arange(10 ** 6) // 1000 + k, np.arange(10 ** 6) % 1000, np.full(10 ** 6, k % 6)], axis=1).astype(np.int32) for k in range(40)]

    def gathered():
        rows_ = OC._Rows()
        for p in parts:
            rows_.append(p)
        gathered.n = len(OC._unique_rows(*rows_))
    gb = peak(gathered)
    check(f'4. forty arrays of a million rows, {gathered.n / 1e6:.1f} million left', gb < .4, f'{gb:.2f} GB')
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
