#!/usr/bin/env python3
"""The most open place near a region of a pour (plane_region_connector.find_open_space_point) is read off the map in one go, and is the one that measuring
cell by cell found.

  python3 tests/test_open_space_point.py

Each cell within 5 mm of the region was measured by itself, ring after ring of cells round it, each cell asked of the map again: four million questions
for one place in an open pour, an eighth of the route step of a small two-layer board. On random maps, with tracks and pads or bare, with places that take no
via, near the board's edge, for a caller that takes any point, one that takes some and one that takes none: the same point as by the rings.
"""
import os
import random
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from grid_router import GridObstacleMap                                     # noqa: E402
import plane_region_connector as C                                          # noqa: E402
from routing_config import GridCoord                                        # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def by_rings(anchors, obs, layer, coord, radius, bounds, validity):
    """(the point, the points the caller was asked about): each cell measured ring by ring, as it was"""
    asked, found = [], []
    cx, cy = (sum(a[k] for a in anchors) / len(anchors) for k in (0, 1))
    r, (x, y) = coord.to_grid_dist(radius), coord.to_grid(cx, cy)
    for gx in range(x - r, x + r + 1):
        for gy in range(y - r, y + r + 1):
            fx, fy = coord.to_float(gx, gy)
            if bounds and not (bounds[0] <= fx <= bounds[2] and bounds[1] <= fy <= bounds[3]) or obs.is_blocked(gx, gy, layer) or obs.is_via_blocked(gx, gy):
                continue
            clear = next((k - 1 for k in range(1, 11) if any(obs.is_blocked(gx + dx, gy + dy, layer) for dx in range(-k, k + 1) for dy in range(-k, k + 1)
                                                              if max(abs(dx), abs(dy)) == k)), 10)
            if clear >= 2:
                found.append((-clear, 0 if validity is None else (gx - x) ** 2 + (gy - y) ** 2, gx, gy))
    for _c, _d, gx, gy in sorted(found)[:C._OPEN_SPACE_VALIDITY_PROBES]:
        asked.append(coord.to_float(gx, gy))
        if validity is None or validity(*asked[-1]):
            return asked[-1], asked
    return None, asked


def main():
    rng, wrong, kinds = random.Random(3), [], {'any': 0, 'some': 0, 'none': 0}
    for case in range(60):
        obs, coord, layer = GridObstacleMap(2), GridCoord(rng.choice((0.1, 0.05))), rng.randrange(2)
        radius = rng.choice((0.6, 1.0, 1.5))
        n = int(radius / coord.grid_step) + 14
        ax, ay = rng.randint(-300, 300), rng.randint(-300, 300)
        for _ in range(rng.choice((0, 1, 4, 12, 40))):
            x, y, w, h = ax + rng.randint(-n, n), ay + rng.randint(-n, n), rng.randint(0, 9), rng.randint(0, 9)
            obs.add_blocked_cells_batch(np.array([(x + i, y + j, rng.choice((layer, layer, 1 - layer))) for i in range(w + 1) for j in range(h + 1)], dtype=np.int32))
        some = np.array([(ax + rng.randint(-n, n), ay + rng.randint(-n, n)) for _ in range(rng.choice((1, 200, 2000)))], dtype=np.int32)
        obs.add_blocked_vias_batch(some)
        step = coord.grid_step
        anchors = [((ax + rng.randint(-3, 3)) * step, (ay + rng.randint(-3, 3)) * step) for _ in range(rng.randint(1, 4))]
        bounds = rng.choice((None, (ax * step - 0.4, ay * step - 2, ax * step + 2, ay * step + 0.35)))
        kind = rng.choice(tuple(kinds))
        validity = {'any': None, 'some': lambda x, y, s=rng.randint(2, 40): round((3 * x + 7 * y) / step) % s == 0, 'none': lambda x, y: False}[kind]
        asked = []
        got = C.find_open_space_point(anchors, obs, layer, coord, radius, bounds, validity and (lambda x, y: asked.append((x, y)) or validity(x, y)))
        want, were = by_rings(anchors, obs, layer, coord, radius, bounds, validity)
        if got != want or validity and asked != were:
            wrong.append((case, kind, got, want, len(asked), len(were)))
        kinds[kind] += got is not None
    check('60 random maps: the same point, after the same ones were asked about', not wrong, wrong[:3])
    check('...found for a caller that takes any and for one that takes some, never for one that takes none', kinds['any'] > 5 and kinds['some'] > 5 and not kinds['none'], kinds)
    check('no anchors, no point', C.find_open_space_point([], GridObstacleMap(1), 0, GridCoord(0.1)) is None)
    bare, t = GridObstacleMap(1), time.process_time()
    C.find_open_space_point([(0.0, 0.0)], bare, 0, GridCoord(0.1))
    print(f'     (in an open pour, 5 mm round: {1000 * (time.process_time() - t):.0f} ms)')


if __name__ == '__main__':
    main()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
