#!/usr/bin/env python3
"""A raster kept by tiles reads, writes and labels as the plain array it stands for (py_router/tiled_raster.py).

The fill model of a large pour is kept so. Random rasters of truth values, of a few numbers and of many, with whole tiles
of one value among them, held beside a plain array:

  1. windows written and read back, single cells, lists of cells and crossed rows and columns; a copy taken before a
     write keeps what it had
  2. the counts and the boxes of the values, the raster of a table's values, cells cleared, and the blocks that hold
     anything or differ from another raster's
  3. the connected pieces, by four neighbours and by eight, with scipy's labeller and with our own: the numbers, the
     first cells and the boxes are those ndimage.label gives for the whole array

    python3 tests/test_tiled_raster.py
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import plane_fill_model as pfm                          # noqa: E402
from tiled_raster import TiledRaster, label_tiles       # noqa: E402

FAILS = []


def check(name, bad):
    print(f"  {'FAIL' if bad else 'PASS'} {name}" + (f'  {bad[:4]}' if bad else ''))
    if bad:
        FAILS.append(name)


def window(rng, shape):
    (i0, i1), (j0, j1) = (sorted(rng.integers(0, n + 1, 2).tolist()) for n in shape)
    return i0, i1, j0, j1


def blocks(cells, q=16):
    """the squares of `q` cells a side that hold one that is set"""
    return sorted({(i // q, j // q) for i, j in zip(*(k.tolist() for k in np.nonzero(cells)))})


def reads_and_writes(trials):
    rng = np.random.default_rng(1)
    bad, bad2 = [], []
    for t in range(trials):
        shape = tuple(rng.integers(1, 90, 2).tolist())
        dtype = (bool, np.int32, np.uint16)[t % 3]
        plain, tiled = np.zeros(shape, dtype), TiledRaster(shape, dtype, 16 * int(rng.integers(1, 5)))
        for _ in range(12):
            i0, i1, j0, j1 = window(rng, shape)
            top = 2 if dtype is bool else int(rng.choice([2, 3, 9, 700]))
            v = rng.integers(0, top, (i1 - i0, j1 - j0)) if rng.integers(0, 4) else np.full((i1 - i0, j1 - j0), rng.integers(0, top))
            before, had = tiled.copy(), plain.copy()
            plain[i0:i1, j0:j1] = v.astype(dtype)
            tiled[i0:i1, j0:j1] = v.astype(dtype)
            if not np.array_equal(before.all(), had) or not np.array_equal(tiled.all(), plain):
                bad.append((t, 'write'))
        for _ in range(8):
            i0, i1, j0, j1 = window(rng, shape)
            i, j = rng.integers(0, shape[0], 40), rng.integers(0, shape[1], 40)
            one = tiled.one_value(i0, i1, j0, j1)
            if not (np.array_equal(tiled[i0:i1, j0:j1], plain[i0:i1, j0:j1]) and np.array_equal(tiled[i, j], plain[i, j])
                    and tiled[int(i[0]), int(j[0])] == plain[i[0], j[0]] and np.array_equal(tiled[i[:, None], j], plain[i[:, None], j])
                    and np.array_equal(tiled[np.ix_(i, j)], plain[np.ix_(i, j)])
                    and (one is None or i0 == i1 or j0 == j1 or (plain[i0:i1, j0:j1] == one).all())):
                bad.append((t, 'read'))
        values = plain.astype(np.int64)
        n = int(values.max())
        boxes = {}
        for v in range(1, n + 1):
            ii, jj = np.nonzero(values == v)
            if ii.size:
                boxes[v] = int(ii.min()), int(ii.max()) + 1, int(jj.min()), int(jj.max()) + 1
        table = rng.integers(0, 3, n + 1)
        i, j = rng.integers(0, shape[0], 5), rng.integers(0, shape[1], 5)
        cleared, other = plain.copy(), plain.copy()
        cleared[i, j] = 0
        other[i[:3], j[:3]] = 1
        t2, t3 = tiled.copy(), tiled.copy()
        t2.clear_cells(i, j)
        t3[0:shape[0], 0:shape[1]] = other
        if not (np.array_equal(tiled.counts(n), np.bincount(values.ravel(), minlength=n + 1)) and tiled.value_boxes() == boxes
                and np.array_equal(tiled.mapped(table, np.int32).all(), table[values])
                and np.array_equal(tiled.mapped(table > 0, bool).all(), (table > 0)[values])
                and tiled.mapped(table > 0, bool).any() == bool((table > 0)[values].any())
                and np.array_equal(t2.all(), cleared) and tiled.blocks(16) == blocks(plain)
                and tiled.blocks(16, t3) == blocks(plain != other)):
            bad2.append(t)
    check(f'1. {trials} rasters written and read as the plain array is', bad)
    check('2. counts, boxes, a table of the values, cells cleared, the blocks that differ', bad2)


def pieces(trials):
    rng = np.random.default_rng(2)
    bad = []

    def boxes_of(lab, n):
        out = []
        for v in range(1, n + 1):
            ii, jj = np.nonzero(lab == v)
            out.append((int(ii.min()), int(ii.max()) + 1, int(jj.min()), int(jj.max()) + 1))
        return out
    labellers = [('our own', lambda a, eight: pfm._label_components(a, eight=eight))]
    if pfm._HAS_SCIPY:
        labellers.append(("scipy's", lambda a, eight: pfm._ndi.label(a, structure=np.ones((3, 3), bool) if eight else None)))
    for t in range(trials):
        shape, side = tuple(rng.integers(1, 120, 2).tolist()), 16 * int(rng.integers(1, 5))
        plain = rng.random(shape) < rng.choice([0.05, 0.3, 0.5, 0.6, 0.8, 0.95])
        if t % 3 == 0:                                  # (whole tiles of one value, and a seam between two of them)
            plain[:side] = True
            plain[:, side:2 * side] = t % 6 == 0
        tiled = TiledRaster(shape, bool, side)
        tiled[0:shape[0], 0:shape[1]] = plain
        for eight in (False, True):
            for who, f in labellers:
                want, n = f(plain, eight)
                got = label_tiles(tiled, eight, lambda a: f(a, eight), pfm._first_cells, boxes_of)
                if not (got.n == n and np.array_equal(got.raster().all(), want) and np.array_equal(got.first, pfm._first_cells(want, n))
                        and [tuple(b) for b in got.box[1:].tolist()] == boxes_of(want, n)):
                    bad.append((t, eight, who))
    check(f'3. the pieces of {trials} rasters are numbered as those of the whole array ({", ".join(w for w, _f in labellers)} labeller)', bad)


def main():
    reads_and_writes(150)
    pieces(120)
    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
