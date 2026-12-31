#!/usr/bin/env python3
"""What a wide supply takes from a large board is held in memory once, not a dozen times over.

Two places wrote out every cell of every disc and rectangle round a supply's copper before they put together those that are the same. On a board of
200 x 150 mm with six layers and 800 nets the plan of all nets took 14 GB for the room of one wide way (plan_together.room_of), and the pair step 4 GB for the
cells one net blocks (obstacle_cache), of which one in five was left.

1. plan_together.under_disc, the cells under a disc round each cell of a way, are those written out: ways at random, straight and staired, over the layers' and
   the board's rims, discs of 1 to 25 cells, an empty way; and asked of a way's pieces one by one, as the plan asks of a wide net's legs, they are together
   those of the whole
2. ...for a way of 12,000 cells and a disc of 60 cells' reach in less than 0.3 GB, where the cells written out are 135 million
3. routing_utils.columns_of and cells_of are each other's inverse, joined_columns leaves of several stamps' columns each cell once, in as few columns as there are,
   whatever order they come in, and so does obstacle_cache._Columns of the stamps it is handed one after the other, however often it joins them on the way
4. ...forty stamps of a million cells, the same places again and again: in less than 0.1 GB beside them, where a cell a row they are 0.5 put together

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
from routing_utils import cells_of, columns_of, joined_columns   # noqa: E402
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
    r, other, apart = random.Random(5), [], []
    for _ in range(300):
        W, H, layers = r.randrange(20, 90), r.randrange(20, 90), r.randrange(1, 5)
        rows, cols = way(r, r.randrange(1, 120), W, H, layers)
        disc = disc_of(r.choice((1.0, 1.5, 3, 7.3, 12, 25)))
        got = under_disc(rows, cols, disc, W, H)
        if got.tolist() != written_out(rows, cols, disc, W, H) or got.dtype != np.int64:
            other.append((W, H, layers, len(rows), len(disc)))
        k = r.randrange(len(rows) + 1)
        if set(got.tolist()) != {c for its in (slice(k), slice(k, None)) for c in under_disc(rows[its], cols[its], disc, W, H).tolist()}:
            apart.append((W, H, layers, len(rows), k))
    check('1. the cells under the discs of 300 ways are those written out', not other, other[:3])
    check('   ...and those of each way in two pieces', not apart, apart[:3])
    check('   of no way, none', len(under_disc(np.zeros(0, dtype=np.int64), np.zeros(0, dtype=np.int64), disc_of(3), 9, 9)) == 0)
    rows, cols = way(r, 12000, 4000, 3000, 6)
    gb = peak(lambda: under_disc(rows, cols, disc_of(60), 4000, 3000))
    check('2. a way of 12,000 cells, a disc of 11,000', gb < .3, f'{gb:.2f} GB')

    rng, other = np.random.default_rng(3), []
    same = lambda a, b: a.dtype == b.dtype == np.int32 and np.array_equal(a, b)                         # noqa: E731
    for far, wide in ((40, 3), (40, 2), (4000, 3), (900000, 3), (3, 3)):
        parts = [rng.integers(-far, far, size=(int(rng.integers(1, 3000)), wide)).astype(np.int32) for _ in range(9)] + [np.zeros((0, wide), dtype=np.int32)]
        if wide > 2:
            for p in parts:
                p[:, 2] = np.abs(p[:, 2]) % 7
        want = np.unique(np.concatenate(parts), axis=0)
        joined = joined_columns(map(columns_of, parts), wide + 1)
        was, OC._COLUMNS_BEFORE_JOINING = OC._COLUMNS_BEFORE_JOINING, 2000
        try:
            gathered_ = OC._Columns(wide + 1)
            for p in parts:
                gathered_.add(columns_of(p))
        finally:
            OC._COLUMNS_BEFORE_JOINING = was
        few = 1 + int(np.count_nonzero(np.any(np.diff(cells_of(joined), axis=0) != np.array([0, 1, 0][:wide]), axis=1)))
        if not all(same(cells_of(columns_of(p)), p) for p in parts) or not same(np.unique(cells_of(joined), axis=0), want) or len(cells_of(joined)) != len(want) \
                or len(joined) != few or not same(gathered_.joined(), joined) or not len(gathered_) < len(parts):
            other.append((far, wide, len(gathered_), len(joined), few, len(want)))
    check('3. each cell of several stamps once, in as few columns as there are', not other, other)
    parts = [np.stack([np.arange(10 ** 6) // 1000 + k, np.arange(10 ** 6) % 1000, np.full(10 ** 6, k % 6)], axis=1).astype(np.int32) for k in range(40)]

    def gathered():
        its = OC._Columns(4)
        for p in parts:
            its.add(columns_of(p))
        its = its.joined()
        gathered.n = int((its[:, 2] - its[:, 1] + 1).sum())
    gb = peak(gathered)
    check(f'4. forty stamps of a million cells, {gathered.n / 1e6:.1f} million left', gathered.n == 6204000 and gb < .1, f'{gb:.2f} GB')
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
