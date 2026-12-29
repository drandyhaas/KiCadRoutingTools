#!/usr/bin/env python3
"""What a wide supply takes from a large board is held in memory once, not a dozen times over.

The plan of all nets wrote out every cell of the disc round every cell of a wide way before it put together those that are the same: 14 GB for the room of one
supply on a board of 200 x 150 mm with six layers (plan_together.room_of).

1. plan_together.under_disc, the cells under a disc round each cell of a way, are those written out: ways at random, straight and staired, over the layers' and
   the board's rims, discs of 1 to 25 cells, an empty way
2. ...for a way of 12,000 cells and a disc of 60 cells' reach in less than 0.3 GB, where the cells written out are 135 million

    python3 tests/test_ground_taken_by_rows.py
"""
import os
import random
import sys
import tracemalloc

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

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

    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
