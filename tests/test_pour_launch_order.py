#!/usr/bin/env python3
"""The order pour-launch offers a region's cells in (single_ended_routing._best_first), the fill model's disc
(plane_fill_model._dilate_disc) and how near two sets of cells come (single_ended_routing._edge_span_mm) are those of the
plain loops they stand for, to the last bit.

1. _best_first against every cell scored and sorted one by one: cells on a grid, so that many lie equally far off, some
   exactly on the radius; copper cells among them; taken whole and taken a dozen at a time.
   _CopperNear against each copper cell measured one by one, cells exactly on the radius among them.
2. _dilate_disc against one shift an offset, masks smaller than the disc and radii on and between whole cells.
3. _edge_span_mm against each pair of cells measured; and a pour's cells against a net's, 40 million pairs, in under a
   second: measured pair by pair they were a fifth of a whole route step on a board with one ground pour.
"""
import itertools
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import numpy as np                                            # noqa: E402
import plane_fill_model as PFM                                # noqa: E402
from single_ended_routing import _best_first, _CopperNear, _edge_span_mm     # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def one_by_one(cells, copper, sx, sy, r, frag_mm, deep_mm, cell, layer):
    out = list(copper)
    for fx, fy, dep in zip(*(a.tolist() for a in cells)):
        d2 = (fx - sx) ** 2 + (fy - sy) ** 2
        if d2 > r * r:
            continue
        frag = max(0.0, 1.0 - float(dep) * cell / deep_mm)
        out.append((d2 ** 0.5 + frag_mm * frag, fx, fy, layer))
    return sorted(out)


def disc_by_offsets(mask, r):
    out = mask.copy()
    n_i, n_j = mask.shape
    k = int(r)
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if di * di + dj * dj <= r ** 2 and abs(di) < n_i and abs(dj) < n_j:
                out[max(0, -di):n_i + min(0, -di), max(0, -dj):n_j + min(0, -dj)] |= \
                    mask[max(0, di):n_i + min(0, di), max(0, dj):n_j + min(0, dj)]
    return out


def main():
    rng = np.random.default_rng(11)
    print('1. the order of the cells')
    whole = dozen = True
    for case in range(60):
        cell = float(rng.choice([0.05, 0.1, 0.0625]))
        n = int(rng.integers(1, 90))
        i, j = (a.ravel() for a in np.meshgrid(np.arange(n), np.arange(n), indexing='ij'))
        keep = rng.random(n * n) < rng.random() + 0.1
        i, j = i[keep], j[keep]
        x0, y0 = float(rng.integers(0, 90)) + 0.3, float(rng.integers(0, 90)) + 0.7
        cells = (x0 + i.astype(float) * cell, y0 + j.astype(float) * cell, rng.integers(0, 7, len(i)).astype(float))
        # (from a cell itself, half the time: whole shells of cells then lie equally far off, some on the radius)
        sx, sy = (x0 + n // 2 * cell, y0 + n // 2 * cell) if case % 2 else (x0 + float(rng.random()) * n * cell, y0)
        r = float(rng.choice([1.0, 2.5, 6.0, 5 * cell, 10 * cell]))
        copper = [(float(d), float(rng.random()), 1.0, 0) for d in rng.random(int(rng.integers(0, 6))) * r]
        ask = (cells, copper, sx, sy, r, 1.0, 0.5, cell, 3)
        want = one_by_one(*ask)
        whole &= list(_best_first(*ask)) == want
        dozen &= list(itertools.islice(_best_first(*ask), 12)) == want[:12]
    expect(whole, 'every cell, in the order of the scalar scores')
    expect(dozen, 'the first dozen the same')
    none = (np.empty(0),) * 3
    expect(list(_best_first(none, [(2.0, 1.0, 1.0, 0), (1.0, 5.0, 5.0, 0)], 0, 0, 3, 1.0, 0.5, 0.1, 1))
           == [(1.0, 5.0, 5.0, 0), (2.0, 1.0, 1.0, 0)], 'no fill cell: the copper alone')
    same = True
    for case in range(80):
        cells = {(i, i, int(rng.integers(0, 4))): (round(float(rng.integers(0, 60)) * 0.1, 1), round(float(rng.integers(0, 60)) * 0.1, 1))
                 for i in range(int(rng.integers(0, 300)))}
        near = _CopperNear(cells)
        for _ in range(4):
            sx, sy = (round(float(rng.integers(0, 60)) * 0.1, 1) for _ in range(2))
            for r in (1.0, 2.5, 6.0):
                want = []
                for k, (fx, fy) in cells.items():
                    d2 = (fx - sx) ** 2 + (fy - sy) ** 2
                    if d2 <= r * r:
                        want.append((d2 ** 0.5, fx, fy, k[2]))
                same &= near(sx, sy, r) == want == near(sx, sy, r)
    expect(same, "a component's copper near a pad, asked once and again")
    print('2. the disc')
    same = True
    for _ in range(400):
        m = rng.random((int(rng.integers(1, 25)), int(rng.integers(1, 25)))) > rng.random() ** 0.3
        r = float(rng.choice([0.0, 0.4, 1.0, 2 ** 0.5, 2.0, 2.5, 5.0, 7.07, float(rng.random()) * 12]))
        same &= np.array_equal(PFM._dilate_disc(m, r), disc_by_offsets(m, r))
    expect(same, 'the cells one shift an offset gives')
    print('3. how near two sets of cells come')

    def cells(n, far=4000):
        return [(int(i), int(j), int(k)) for i, j, k in zip(*rng.integers(0, far, (2, n)), rng.integers(0, 6, n))]
    same = True
    for _ in range(300):
        a, b = cells(int(rng.integers(1, 40)), int(rng.choice([5, 60, 4000]))), cells(int(rng.integers(1, 40)))
        step = float(rng.choice([0.05, 0.1, 0.025]))
        same &= _edge_span_mm(a, b, step) == min(math.hypot(s[0] - t[0], s[1] - t[1]) for s in a for t in b) * step
    expect(same, 'the distance the pairs give one by one')
    expect(_edge_span_mm([], cells(3), 0.1) == _edge_span_mm(cells(3), [], 0.1) == float('inf'), 'no cell: no distance')
    a, b = cells(20_000), cells(2_000)
    t = time.process_time()
    _edge_span_mm(a, b, 0.1)
    t = time.process_time() - t
    expect(t < 1.0, f'20,000 cells against 2,000 in under a second of the processor ({t:.2f} s)')
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
