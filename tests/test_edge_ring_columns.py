#!/usr/bin/env python3
"""What a cut-out of the board closes on a map (obstacle_map.edge_ring_columns), kept from one map to the next.

1. For rings of all kinds -- a box on the grid and off it, a turned one, a crooked one, one of two hundred corners, and sixty of
   corners by chance, on the grid and off it, that cross themselves and have corners twice -- at three reaches and two grids: the
   cells of its columns are the cells the rasterizer finds nearer to it than the reach or inside it, each once; with INSIDE off
   those near it alone. A cell just at the reach is open.
2. No table of a large ring's cells is made: 69 million of them, on a fine grid, in less memory than a bit for each.
3. Clipped to a window: the same cells as the rasterizer clipped to it.
4. Kept: asked again, no ring is searched; the clipped answer leaves the kept one whole; what is kept stays under its bound.
5. Both maps take it: the route step's (static cells) and the plane step's (counted ones) close the same cells as before. The map
   of a window of a board without an outline of its own, fenced at its bounds, holds of an opening what lies within the fence alone.
6. The edge's columns less the cells that a pad in its band leaves open (_columns_less): the cells the two sets differ by, for
   columns cut at an end, in the middle, twice, away whole, and not at all; below zero too; a map of spans and one of cells."""
import math
import os
import random
import sys
import tracemalloc
from collections import Counter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import numpy as np                                            # noqa: E402
import obstacle_map as OM                                     # noqa: E402
import plane_obstacle_builder as PB                           # noqa: E402
from routing_config import GridCoord, GridRouteConfig         # noqa: E402
from routing_utils import cells_of, GRID_TIE_EPS              # noqa: E402

FAILS = []


def check(what, good, got=''):
    print(('ok   ' if good else 'FAIL ') + what + (f' -- {got}' if got != '' else ''))
    if not good:
        FAILS.append(what)


def turned(ring, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(x * c - y * s, x * s + y * c) for x, y in ring]


BOX = [(1.0, 1.0), (3.0, 1.0), (3.0, 2.0), (1.0, 2.0)]
RINGS = {'a box on the grid': BOX, 'a box off it': [(x + .037, y - .021) for x, y in BOX], 'a turned box': turned(BOX, 27.0),
         'a crooked one': [(0, 0), (4, 0), (4, 3), (2.5, 3), (2.5, 1), (1.5, 1), (1.5, 3), (0, 3)],
         'a round one': [(5 + 2 * math.cos(k / 100 * math.pi), 4 + 2 * math.sin(k / 100 * math.pi)) for k in range(200)]}


_RND = random.Random(11)
for _k in range(60):
    _step = _RND.choice((0.1, 0.05, 0.0137))
    _its = [(round(_RND.uniform(-2, 3) / _step) * _step, round(_RND.uniform(-2, 3) / _step) * _step) for _i in range(_RND.randint(3, 9))]
    RINGS[f'one by chance, {_k}'] = [q for p in _its for q in [p] * _RND.choice((1, 1, 1, 2))]


def by_raster(ring, coord, reach, inside=True, clip=None):
    """the same by the rasterizer's own box, cell by cell"""
    x0, y0, nx, ny, within, off = OM._rasterize_polygon_box(ring, coord, reach, clip_bounds=clip)
    if within is None:
        return set()
    shut = off < reach - GRID_TIE_EPS
    return {*zip(*(q.tolist() for q in OM._box_masked_cells(x0, y0, nx, shut | within if inside else shut)))}


def cells(columns):
    c = cells_of(columns)
    return [tuple(q) for q in c.tolist()]


def main():
    bad, n = [], 0
    for name, ring in RINGS.items():
        for step in (0.1, 0.05):
            for reach in (0.2, 0.275, 0.55):
                for inside in (True, False):
                    got, want = cells(OM.edge_ring_columns(ring, GridCoord(step), reach, inside=inside)), by_raster(ring, GridCoord(step), reach, inside)
                    n += len(want)
                    if len(got) != len(set(got)) or set(got) != want:
                        bad.append((name, step, reach, inside, len(got), len(want)))
    check('1. the cells of the rasterizer, each once', not bad and n > 10000, bad or n)
    at = {*cells(OM.edge_ring_columns(BOX, GridCoord(0.1), 0.2))}
    check('   a cell just at the reach is open', (8, 15) not in at and (9, 15) in at, sorted(x for x, y in at if y == 15)[:2])

    big = [(x * 12, y * 12) for x, y in RINGS['a crooked one']]
    whole = {*cells(OM.edge_ring_columns(big, GridCoord(0.1), 0.3))}
    tracemalloc.start()
    fine = OM.edge_ring_columns(big, GridCoord(0.005), 0.3)
    took = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    n = int((fine[:, 2].astype(np.int64) - fine[:, 1] + 1).sum())
    check('2. a large ring on a fine grid', whole == by_raster(big, GridCoord(0.1), 0.3) and 45e6 < n < 69e6 and took < 69e6 / 8, (n, took))

    clip = (2.03, 0.48, 3.31, 2.26)
    bad = [name for name, ring in RINGS.items() for inside in (True, False)
           if {*cells(OM.edge_ring_columns(ring, GridCoord(0.05), 0.275, inside=inside, clip_bounds=clip))} != by_raster(ring, GridCoord(0.05), 0.275, inside, clip)]
    check('3. clipped to a window', not bad, bad)

    OM._RING_KEPT.clear()
    first = {*cells(OM.edge_ring_columns(big, GridCoord(0.1), 0.3))}
    OM.edge_ring_columns(big, GridCoord(0.1), 0.3, clip_bounds=(5, 5, 6, 6))
    search, OM._ring_columns = OM._ring_columns, None       # (whoever searches now fails)
    try:
        again = {*cells(OM.edge_ring_columns(big, GridCoord(0.1), 0.3))}
    finally:
        OM._ring_columns = search
    room, OM._RING_KEPT_BYTES = OM._RING_KEPT_BYTES, 60000
    try:
        for k in range(12):
            OM.edge_ring_columns([(x + k, y) for x, y in big], GridCoord(0.1), 0.3)
        held = sum(c.nbytes for c in OM._RING_KEPT.values())
    finally:
        OM._RING_KEPT_BYTES = room
    check('4. kept, whole, and under its bound', again == first == whole and held <= 60000 and len(OM._RING_KEPT) < 12, (len(OM._RING_KEPT), held))

    # 5. the two maps
    from types import SimpleNamespace as NS
    from grid_router import GridObstacleMap
    info = NS(board_bounds=(-5.0, -5.0, 15.0, 15.0), board_outline=[(-5, -5), (15, -5), (15, 15), (-5, 15)], board_outlines=[], board_cutouts=[RINGS['a round one']],
              board_edge_contours=[[(0, 0), (12, 0), (12, 12), (0, 12)]])
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, grid_step=0.1, via_size=0.6, via_drill=0.3, board_edge_clearance=0.3)
    static, counted = GridObstacleMap(2), GridObstacleMap(2)
    OM._add_cutout_obstacles(static, info.board_cutouts[0], GridCoord(0.1), [(0.4, [0, 1])], 0.6)
    OM._add_edge_contour_obstacles(static, info.board_edge_contours[0], GridCoord(0.1), [(0.4, [0, 1])], 0.6)
    pcb = NS(board_info=info)
    PB._add_board_edge_via_obstacles(counted, pcb, cfg)
    PB._add_board_edge_track_obstacles(counted, pcb, cfg, 0)
    track = by_raster(info.board_cutouts[0], GridCoord(0.1), 0.4) | by_raster(info.board_edge_contours[0], GridCoord(0.1), 0.4, False)
    via = by_raster(info.board_cutouts[0], GridCoord(0.1), 0.6) | by_raster(info.board_edge_contours[0], GridCoord(0.1), 0.6, False)
    inner = [(x, y) for x in range(-40, 141) for y in range(-40, 141)]
    s = {q for q in inner if static.is_blocked(*q, 0)}, {q for q in inner if static.is_blocked(*q, 1)}, {q for q in inner if static.is_via_blocked(*q)}
    c = {q for q in inner if counted.is_blocked(*q, 0)}, {q for q in inner if counted.is_via_blocked(*q)}
    check("5. the route step's map", s == (track, track, via), [len(q) for q in s])
    check("   the plane step's", c == (track, via) and not any(counted.is_blocked(*q, 1) for q in inner), [len(q) for q in c])
    # (a window in the middle of a large opening's edge)
    info = NS(board_bounds=(20.0, 9.0, 26.0, 15.0), board_outline=[], board_outlines=[], board_cutouts=[big], board_edge_contours=[])
    whole, part = GridObstacleMap(2), GridObstacleMap(2)
    OM.add_board_edge_obstacles(part, NS(board_info=info, footprints={}), cfg)
    OM._add_cutout_obstacles(whole, big, GridCoord(0.1), [(0.4, [0, 1])], 0.6)
    at = [(x, y) for x in range(200, 261) for y in range(90, 151)]
    q = lambda m, x, y: (m.is_blocked(x, y, 0), m.is_blocked(x, y, 1), m.is_via_blocked(x, y))                         # noqa: E731
    rim = lambda x, y, d: min(x - 200, 260 - x, y - 90, 150 - y) <= d * 10                                             # noqa: E731
    bad = [p for p in at if q(part, *p) != tuple(a or b for a, b in zip(q(whole, *p), (rim(*p, .4), rim(*p, .4), rim(*p, .6))))]
    fence = [all(q(part, x, 120)) for x in range(189, 200)]
    check('   a fenced window: the opening within the fence', len(bad) <= 240 and all(rim(*p, .65) for p in bad) and all(fence) and not any(q(part, 100, 120)) and all(q(whole, 100, 30)),
          (len(bad), fence.count(True), q(part, 100, 30), q(whole, 100, 30)))
    # 6. the cells a pad leaves open
    pack = lambda q: (q[0] << 32) | (q[1] & 0xFFFFFFFF)                       # noqa: E731
    rnd, bad, cut = random.Random(4), 0, 0
    for _ in range(400):
        col = np.array([(rnd.randint(-6, 6), a, a + rnd.randint(0, 9)) for a in (rnd.randint(-12, 9) for _k in range(rnd.randint(1, 9)))], dtype=np.int32)
        open_ = {(rnd.randint(-7, 7), rnd.randint(-13, 19)) for _k in range(rnd.randint(1, 60))}
        got, want = Counter(cells(OM._columns_less(col, {pack(q) for q in open_}))), Counter(q for q in cells(col) if q not in open_)
        bad += got != want
        cut += len(cells(col)) - sum(want.values())
    check('6. columns less the cells left open', not bad and cut > 500, (bad, cut))
    both = []
    for spans in (True, False):
        m = GridObstacleMap(2)
        sink = m if spans else NS(add_static_blocked_cells_batch=m.add_static_blocked_cells_batch)
        OM._close_for_good(sink, np.array([(3, -4, 9), (4, 0, 2)], dtype=np.int32), (0, 1), {1: {pack((3, -4)), pack((3, 5)), pack((4, 0)), pack((4, 1)), pack((4, 2))}})
        both.append([{(x, y) for x in range(12) for y in range(-9, 15) if m.is_blocked(x, y, k)} for k in (0, 1)])
    all_ = {(3, y) for y in range(-4, 10)} | {(4, y) for y in range(3)}
    check('   on its layer alone, in a map of either kind', both == [[all_, {q for q in all_ if q[0] == 3} - {(3, -4), (3, 5)}]] * 2, [[len(q) for q in b] for b in both])
    print(f'{len(FAILS)} failed' if FAILS else 'All checks passed')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
