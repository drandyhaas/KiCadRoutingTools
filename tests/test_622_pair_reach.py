#!/usr/bin/env python3
"""Whether a pair has any way at all (grid_router.pair_reach) is what its search finds (grid_router.pair_search).

  python3 tests/test_622_pair_reach.py [LANES [SEED]]

A pair with no way from pose to pose was searched for up to six times, each time through all it could reach, four
minutes in a round of one bus. The question needs no prices, and follows one or two states of a place where the search
follows some sixty. On random lanes -- up to three layers and vias, blocked cells, cells no via may stand in, straight
steps owed after a turn and round a via, a crossover that clears here and there --, from one pose to one and from several
to any of several:
  1. it says there is a way where the search finds one, and none where it finds none;
  2. where there is none, how far along the lane a pair gets is what the search says, and the cell it names is that far.
"""
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import rust_alloc  # noqa: E402,F401
from grid_router import pair_reach, pair_search  # noqa: E402

G = 0.1
STEP = [G * (math.sqrt(2) if d % 2 else 1.0) for d in range(8)]


def lane(r):
    """(what both take first, the prices, what both take last, whether from several poses to any of several, how far each cell is along it)"""
    ni, nj, vias, layers = int(r.integers(12, 90)), int(r.integers(12, 60)), int(r.integers(0, 3)), int(r.integers(1, 4))
    band, bad = r.random((ni, nj)) < 0.97, r.random((layers, ni, nj)) < r.choice([0.02, 0.08, 0.2, 0.3])
    arc = np.arange(ni)[:, None] * G + r.random((ni, nj)) * 0.02
    dist = np.abs(np.arange(nj) - nj / 2)[None, :] * G * np.ones((ni, 1))
    off = np.where(r.random((vias, ni, nj)) < 0.3, r.random((vias, ni, nj)) * 0.5, np.inf)
    pose = lambda a, b, n: [(int(r.integers(a, b)), int(r.integers(0, nj)), int(r.integers(0, 8))) for _ in range(n)]        # noqa: E731
    many = bool(r.random() < 0.5)
    cap, swaps, clear = int(r.integers(2, 9)), vias > 0 and bool(r.random() < 0.3), r.random((ni, nj, 8)) < 0.5
    rooms = [float(r.choice([0.0, 1.0]))] * 8
    maps = band, bad, r.random((4, ni, nj)) < 0.4, arc, dist
    way = (off, pose(0, 4, 5 if many else 1), pose(ni - 5, ni, 6 if many else 1), many, [int(v) for v in r.integers(0, layers, vias + 1)],
           [(-math.inf, math.inf)] * (vias + 1), rooms, rooms, ni * G, 0.5)
    rules = (cap, int(r.integers(0, 5)), int(r.integers(0, min(4, cap + 1))), int(r.integers(0, 3)), swaps, [(int(r.integers(0, min(5, cap + 1))), int(r.integers(0, 5)))] * 8,
             (lambda i, j, d: bool(clear[i, j, d])) if swaps else None)
    return maps, way, (2.0, 0.3, 0.05, 1.0, 0.7, G, STEP), rules


def main():
    lanes, seed = (int(a) for a in (sys.argv[1:] + ['1500', '5'])[:2])
    r, found, other, wrong, none = np.random.default_rng(seed), [0, 0], 0, 0, 0
    for _ in range(lanes):
        maps, way, prices, rules = lane(r)
        path, _n, far, _s = pair_search(*maps, None, None, *way, *prices, *rules)
        yes, along, at = pair_reach(*maps, *way, *rules)
        found[way[3]] += path is not None
        other += yes != (path is not None)
        if path is None and way[3]:
            none += 1
            wrong += along != far or maps[3][at[0], at[1]] != far
    good = not other and not wrong and min(found) > lanes // 12 and none > lanes // 20
    print(f"{'PASS' if not other and min(found) > lanes // 12 else 'FAIL'}: 1. {lanes} lanes, {found[0]} of one pose to one and {found[1]} of several to any of several with a way: "
          f'said otherwise {other} times')
    print(f"{'PASS' if not wrong and none > lanes // 20 else 'FAIL'}: 2. of {none} with none how far a pair gets, and where: another {wrong} times")
    print('ALL PASS' if good else 'FAILED')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
