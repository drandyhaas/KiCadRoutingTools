#!/usr/bin/env python3
"""#384 (S2 bitmap): the blocked-cell bitmap stays exact while its window grows.

The per-layer bitmap cache behind is_blocked grows its window lazily; every
growth remaps the old bits into the larger window (a word at a time since the
grow speed-up). This test drives growth from every side -- negative origins,
shifts that are not multiples of 64, far cells that spill into the overflow
set -- with ref-counted add/remove batches (cells and spans), and checks
is_blocked against a plain Python ref-count model after every batch.

Run:  python3 tests/test_384_bitmap_grow_remap.py
"""
import os
import random
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT_DIR, 'rust_router'))

import numpy as np

from grid_router import GridObstacleMap


def _probe(m, ref, layers, lo, hi, rng, n):
    """Count is_blocked disagreements: every reference cell plus n random probes."""
    bad = 0
    for (x, y, layer), count in ref.items():
        if count > 0 and not m.is_blocked(x, y, layer):
            bad += 1
    for _ in range(n):
        x, y, layer = rng.randint(lo, hi), rng.randint(lo, hi), rng.randrange(layers)
        if m.is_blocked(x, y, layer) != (ref.get((x, y, layer), 0) > 0):
            bad += 1
    return bad


def run_round(seed, layers):
    rng = random.Random(seed)
    m = GridObstacleMap(layers)
    ref = {}
    spread = 50
    for batch in range(60):
        # The occupied area widens each batch, often by an odd amount, so the
        # window keeps growing left/up/right/down past the margin.
        spread += rng.randint(1, 97)
        cx, cy = rng.randint(-spread, spread), rng.randint(-spread, spread)
        cells = []
        for _ in range(rng.randint(1, 200)):
            x = cx + rng.randint(-spread, spread)
            y = cy + rng.randint(-spread, spread)
            if rng.random() < 0.01:
                x, y = x + (1 << 21), y - (1 << 21)  # beyond the capped window
            cells.append((x, y, rng.randrange(layers)))
        if rng.random() < 0.7:
            m.add_blocked_cells_batch(np.array(cells, dtype=np.int32))
            for c in cells:
                ref[c] = ref.get(c, 0) + 1
        else:
            spans = [(x, y, y + rng.randint(0, 9), layer) for x, y, layer in cells]
            m.add_blocked_cell_spans_batch(np.array(spans, dtype=np.int32))
            for x, lo, hi, layer in spans:
                for y in range(lo, hi + 1):
                    ref[(x, y, layer)] = ref.get((x, y, layer), 0) + 1
        live = [c for c, n in ref.items() if n > 0]
        if live and rng.random() < 0.5:
            gone = rng.sample(live, min(len(live), rng.randint(1, 80)))
            m.remove_blocked_cells_batch(np.array(gone, dtype=np.int32))
            for c in gone:
                ref[c] -= 1
        bad = _probe(m, ref, layers, -3 * spread, 3 * spread, rng, 400)
        if bad:
            return f"seed {seed} batch {batch}: {bad} is_blocked mismatches"
    return None


def main():
    fails = []
    for seed in range(12):
        err = run_round(seed, 1 + seed % 4)
        if err:
            fails.append(err)
            print("  FAIL:", err)
    if fails:
        print(f"\n{len(fails)} FAILURE(S)")
        return 1
    print("  PASS: is_blocked exact over 12 growing add/remove rounds (1-4 layers)")
    print("\nAll #384 bitmap grow tests passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
