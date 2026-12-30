#!/usr/bin/env python3
"""THE BOARD'S EDGE IN THE PLANE STEPS' MAPS, as columns of cells (plane_obstacle_builder._board_edge_columns, _band_columns).

What an outline closes to vias and tracks is a rim: worked out as a number for each cell of the board it took two gigabytes on one of 40 million
cells. Against that number for each cell, on random outlines and boxes:

1. an outline of one ring and of two, at any clearance: the cells outside it and those nearer to it than that, each once;
2. ...worked out in bands of a few rows;
3. the band inside a rectangle, any of its sides open, one so near its other that nothing is left between;
4. a window of a board whose outline is no rectangle is closed at the sides that are not the board's, each cell once.

  python3 tests/test_edge_columns.py
"""
import math
import os
import random
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import plane_obstacle_builder as PB                                      # noqa: E402
from kicad_parser import BoardInfo                                       # noqa: E402
from obstacle_map import GRID_TIE_EPS                                    # noqa: E402
from routing_config import GridCoord, GridRouteConfig                    # noqa: E402
from routing_utils import cells_of                                       # noqa: E402

BAD = []


def check(what, ok, got=''):
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {got}' if got and not ok else ''))
    if not ok:
        BAD.append(what)


def inside(x, y, ring):
    odd = False
    for (x1, y1), (x2, y2) in zip(ring, ring[1:] + ring[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            odd = not odd
    return odd


def away(x, y, ring):
    out = math.inf
    for (x1, y1), (x2, y2) in zip(ring, ring[1:] + ring[:1]):
        dx, dy = x2 - x1, y2 - y1
        t = min(1.0, max(0.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
        out = min(out, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
    return out


def ring(rnd, x, y, r):
    n = rnd.randint(3, 9)
    at = sorted(rnd.uniform(0, 2 * math.pi) for _ in range(n))
    return [(x + r * rnd.uniform(0.3, 1.0) * math.cos(a), y + r * rnd.uniform(0.3, 1.0) * math.sin(a)) for a in at]


def cells(columns):
    return sorted(map(tuple, cells_of(columns).tolist()))


def outlines():
    rnd, wrong = random.Random(8), []
    for k in range(40):
        rings = [ring(rnd, 4, 4, 4)] + ([ring(rnd, 13, 5, 4)] if k % 3 == 0 else [])
        step, clr, m = rnd.choice((0.2, 0.25, 0.37)), rnd.uniform(0.1, 1.2), rnd.randint(1, 6)
        pts = [p for r in rings for p in r]
        c = GridCoord(step)
        lo, hi = c.to_grid(min(p[0] for p in pts), min(p[1] for p in pts)), c.to_grid(max(p[0] for p in pts), max(p[1] for p in pts))
        want = sorted((i, j) for i in range(lo[0] - m, hi[0] + m + 1) for j in range(lo[1] - m, hi[1] + m + 1)
                      if not any(inside(i * step, j * step, r) for r in rings) or min(away(i * step, j * step, r) for r in rings) < clr - GRID_TIE_EPS)
        for band in (PB._EDGE_BAND_CELLS, 200):
            real, PB._EDGE_BAND_CELLS = PB._EDGE_BAND_CELLS, band
            try:
                got = PB._board_edge_columns(c, rings if len(rings) > 1 else rings[0], *lo, *hi, m, clr)
            finally:
                PB._EDGE_BAND_CELLS = real
            if cells(got) != want or len(got) > 6 * len({i for i, _j in want}):
                wrong.append((k, band, len(cells(got)), len(want), len(got)))
    check('1., 2. forty outlines, whole and in bands of a few rows', not wrong, wrong[:4])


def bands():
    rnd, wrong = random.Random(9), []
    for k in range(200):
        x0, y0 = rnd.randint(-9, 9), rnd.randint(-9, 9)
        x1, y1 = x0 + rnd.randint(0, 9), y0 + rnd.randint(0, 9)
        lo_x, lo_y, hi_x, hi_y = (None if rnd.random() < 0.3 else rnd.randint(a - 2, b + 2) for a, b in ((x0, x1), (y0, y1)) * 2)
        want = sorted((i, j) for i in range(x0, x1 + 1) for j in range(y0, y1 + 1) if lo_x is not None and i <= lo_x or hi_x is not None and i >= hi_x
                      or lo_y is not None and j <= lo_y or hi_y is not None and j >= hi_y)
        if cells(PB._band_columns(x0, y0, x1, y1, lo_x, lo_y, hi_x, hi_y)) != want:
            wrong.append((x0, y0, x1, y1, lo_x, lo_y, hi_x, hi_y))
    check('3. the band inside a rectangle, 200 of them, some sides open', not wrong, wrong[:3])


def window():
    from types import SimpleNamespace

    from grid_router import GridObstacleMap
    outline = [(0.0, 0.0), (20.0, 0.0), (20.0, 12.0), (10.0, 16.0), (0.0, 12.0)]
    info = BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(3.0, 0.0, 9.0, 7.0), board_outline=outline)
    info.parent_board_bounds = (0.0, 0.0, 20.0, 16.0)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.2, grid_step=0.1, board_edge_clearance=0.3)
    m = GridObstacleMap(2)
    PB._add_board_edge_track_obstacles(m, SimpleNamespace(board_info=info), cfg, 1)
    shut = lambda x, y: m.is_blocked(round(x / 0.1), round(y / 0.1), 1)                                    # noqa: E731
    check('4. closed at the window\'s own sides and at the board\'s, open within', shut(3.0, 3.5) and shut(8.8, 3.5) and shut(6.0, 6.8) and shut(6.0, 0.1) and not shut(6.0, 3.5)
          and not m.is_blocked(60, 35, 0) and not shut(3.6, 0.6))
    n, twice, most, _v, _w = m.dynamic_refcount_stats()
    check('4. ...each cell once', n > 1000 and twice == 0 and most == 1, (n, twice, most))


outlines()
bands()
window()
print(f'{len(BAD)} FAILED' if BAD else 'all checks passed')
sys.exit(1 if BAD else 0)
