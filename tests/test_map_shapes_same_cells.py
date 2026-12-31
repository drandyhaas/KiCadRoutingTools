#!/usr/bin/env python3
"""An obstacle map stamped by shapes holds what it holds stamped cell by cell.

  python3 tests/test_map_shapes_same_cells.py

A map's build hands the crate every keep-out as a shape, columns of cells, and the places it stands at, in one call
(obstacle_map._Stamps, GridObstacleMap.add_blocked_shapes), and the batch calls that take cells or columns count them a column at a time. A
cell counted once too often stays shut when a net is lifted, one too few opens another net's clearance. So:

1. shapes at random places, layers and via places, beside the origin and far from it: the counts are those of the cells one by one, as a
   map that counts and as one that keeps its cells for good, rows of either memory order;
2. taken off again by columns, by cells and in runs of cells: nothing is left;
3. the shapes of a round via and of a pad (turned, off the grid, rounded) are the cells their rasterizers give;
4. a board's whole map, and one of its rescue's windows, are those of a build that stamps every cell by itself -- on the map, and through
   what stands before it in a build for good and in a rung's;
5. what keeps a net's cells for its cache stands in a map's place and takes cells alone: it gets the holes' that the map counts;
6. a pad with an outline of its own closes the same cells as a shape as it does put on the map by itself, asked for again too.
"""
import contextlib
import io
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), os.path.join(ROOT, 'tests')]

import numpy as np                                                                              # noqa: E402

import obstacle_map as OM                                                                       # noqa: E402
from grid_router import GridObstacleMap                                                         # noqa: E402
from kicad_parser import parse_kicad_pcb                                                        # noqa: E402
from obstacle_cache import _CellCollector, _Columns                                                       # noqa: E402
from routing_config import GridRouteConfig                                                      # noqa: E402
from routing_utils import cells_of as cells_in, columns_of, pad_blocked_cells_array, pad_shape, ring_shape, segment_blocked_cells_array    # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def cells_of(shape, x, y):
    """the cells of a shape at a place"""
    return [(gx + x, gy + y) for gx, lo, hi in shape.tolist() for gy in range(lo, hi + 1)]


def one_by_one(shapes, at, cell, via):
    """every cell of `at` handed to `cell` (x, y, layer) or `via` (x, y)"""
    for k, x, y, layer in at.tolist():
        for c in cells_of(shapes[k], x, y):
            via(*c) if layer == -1 else cell(*c, layer)


def random_stamps(rnd):
    shapes = [np.array([(x, lo, lo + rnd.randint(-1, 70)) for x in range(rnd.randint(-9, 0), rnd.randint(1, 9))
                        for lo in [rnd.randint(-90, 90)]], dtype=np.int32) for _ in range(6)] + [np.empty((0, 3), dtype=np.int32)]
    far = rnd.choice((0, 0, 9000, -70000))
    at = np.array([(rnd.randrange(len(shapes)), far + rnd.randint(-80, 80), far + rnd.randint(-80, 80), rnd.randint(-1, 2))
                   for _ in range(60)], dtype=np.int32)
    return shapes, at


def main():
    rnd, wrong, left = random.Random(3), [], []
    for k in range(30):
        shapes, at = random_stamps(rnd)
        by, one, keeps, single = (GridObstacleMap(3) for _ in range(4))
        turned = [np.asfortranarray(s) for s in shapes] if k % 2 else shapes
        by.add_blocked_shapes(turned, np.asfortranarray(at) if k % 2 else at)
        one_by_one(shapes, at, one.add_blocked_cell, one.add_blocked_via)
        keeps.add_static_blocked_shapes(turned, at)
        one_by_one(shapes, at, single.add_static_blocked_cell, single.add_static_blocked_via)
        if by.content_digest() != one.content_digest() or keeps.content_digest() != single.content_digest():
            wrong.append(k)
        cells = [(*c, la) for s, x, y, la in at.tolist() for c in cells_of(shapes[s], x, y)]
        tracks, vias = np.array([c for c in cells if c[2] >= 0], np.int32), np.array([c[:2] for c in cells if c[2] < 0], np.int32)
        if k % 3 == 0:
            rnd.shuffle(cells)
            tracks = np.array([c for c in cells if c[2] >= 0], np.int32)
        if k % 3 == 1:
            rows = [(gx + x, lo + y, hi + y, la) for s, x, y, la in at.tolist() for gx, lo, hi in shapes[s].tolist()]
            by.remove_blocked_cell_spans_batch(np.array([r for r in rows if r[3] >= 0], np.int32))
            by.remove_blocked_via_spans_batch(np.array([r[:3] for r in rows if r[3] < 0], np.int32))
        else:
            by.remove_blocked_cells_batch(tracks)
            by.remove_blocked_vias_batch(vias)
        if by.dynamic_refcount_stats() != GridObstacleMap(3).dynamic_refcount_stats() or any(by.is_blocked(*c) for c in cells[:500] if c[2] >= 0):
            left.append(k)
    check('1. shapes at their places count as their cells one by one, on 30 random maps', not wrong, wrong or '')
    check('2. and taken off again leave nothing', not left, left or '')

    wrong = []
    for k in range(300):
        g = rnd.choice((0.025, 0.05, 0.1))
        r, x, y = rnd.uniform(0.05, 1.5), rnd.uniform(-g / 2, g / 2), rnd.uniform(-g / 2, g / 2)
        if sorted(cells_of(ring_shape(x, y, r, g), 0, 0)) != sorted(map(tuple, segment_blocked_cells_array(x, y, x, y, r, g).tolist())):
            wrong.append(('ring', r))
        a = [rnd.uniform(0.05, 1.5), rnd.uniform(0.05, 1.5), rnd.uniform(0.05, 0.4), rnd.choice((0.025, 0.05, 0.1)), rnd.choice((0.0, 0.05, 0.1)),
             rnd.choice((0.0, 0.0125, 0.05)), rnd.uniform(-0.05, 0.05), rnd.uniform(-0.05, 0.05), rnd.choice((0.0, 0.0, 30.0, 45.0, 171.5))]
        got = pad_shape(*a)
        if sorted(cells_of(got, 7, -3)) != sorted(map(tuple, pad_blocked_cells_array(7, -3, *a[:-1], rotation_deg=a[-1]).tolist())):
            wrong.append(('pad', a))
        if len(got) != len(columns_of(np.array(cells_of(got, 0, 0), dtype=np.int32).reshape(-1, 2))):
            wrong.append(('columns', a))
    check('3. a round via\'s shape and a pad\'s are the cells of their rasterizers', not wrong, wrong[:2] or '')

    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb'))
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1, track_width=0.2, clearance=0.15, via_size=0.6, via_drill=0.3)
    nets = [n for n in sorted(pcb.nets) if n][::3]
    from dataclasses import replace
    from plane_pad_tap import make_local_window
    bb = pcb.board_info.board_bounds
    window = make_local_window(pcb, (bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2, 8.0)
    asks = [('the board', pcb, cfg, {}), ('the board, for good', pcb, cfg, dict(static_base=True)),
            ('the board, two sizes of via', pcb, replace(cfg, net_via_sizes={n: (0.8, 0.4) for n in nets[:5]}), dict(static_base=True)),
            ('a window', window, replace(cfg, grid_step=0.025, via_size=0.45), {})]
    real, wrong, stamped = OM._Stamps.stamp_all, [], [0]

    def singly(self, obstacles):
        at = np.array(self.at, dtype=np.int32).reshape(-1, 4)
        stamped[0] += len(at)
        one_by_one(self.shapes, at, obstacles.add_blocked_cell, obstacles.add_blocked_via)
        self.__init__()
    for name, board, c, kw in asks:
        with contextlib.redirect_stdout(io.StringIO()):
            want = OM.build_base_obstacle_map(board, c, nets, **kw)
            OM._Stamps.stamp_all = singly
            try:
                got = OM.build_base_obstacle_map(board, c, nets, **kw)
            finally:
                OM._Stamps.stamp_all = real
        if want.content_digest() != got.content_digest():
            wrong.append(name)
    check(f'4. {len(asks)} maps of a board are those stamped cell by cell', not wrong and stamped[0] > 1000, wrong or f'{stamped[0]} stamps')
    holes = [(rnd.uniform(-5, 5), rnd.uniform(-5, 5), rnd.choice((0.3, 0.8, 1.0))) for _ in range(40)]
    counts, kept, again = GridObstacleMap(2), _Columns(3), GridObstacleMap(2)
    OM.block_via_cells_near_drills(counts, holes, 0.3, 0.25, 0.05)
    OM.block_via_cells_near_drills(_CellCollector(_Columns(4), kept), holes, 0.3, 0.25, 0.05)
    kept = cells_in(kept.joined())
    again.add_blocked_vias_batch(kept)
    check('5. the holes\' cells kept for a net\'s cache are those the map counts', len(kept) > 1000 and all(counts.is_via_blocked(*c) for c in kept.tolist())
          and again.dynamic_refcount_stats()[3] == counts.dynamic_refcount_stats()[3] == len(kept), (len(kept), counts.dynamic_refcount_stats()))
    from routing_config import GridCoord
    from synth import make_pad
    wrong, closed = [], 0
    for k in range(40):
        x, y, turns = rnd.uniform(-9, 9), rnd.uniform(-9, 9), sorted(rnd.uniform(0, 2 * math.pi) for _ in range(rnd.randint(3, 9)))
        pad = make_pad(1, x, y, shape='custom', layers=rnd.choice((['F.Cu'], ['*.Cu'], ['F.Cu', 'B.Cu'])), local_clearance=rnd.choice((0.0, 0.0, 0.4)), polygons=[
            [(x + off + rnd.uniform(0.2, 1.5) * math.cos(a), y + rnd.uniform(0.2, 1.5) * math.sin(a)) for a in turns] for off in rnd.choice(((0.0,), (0.0, 0.7)))])
        c, extra = replace(cfg, grid_step=rnd.choice((0.1, 0.05)), track_width=rnd.choice((0.1, 0.25))), rnd.choice((0.0, 0.0, 0.15))
        alone, by_shape, stamps = GridObstacleMap(2), GridObstacleMap(2), OM._Stamps()
        OM._add_pad_obstacle(alone, pad, GridCoord(c.grid_step), {'F.Cu': 0, 'B.Cu': 1}, c, extra)
        for _ in range(2):
            by_shape = GridObstacleMap(2)
            OM._add_pad_obstacle(by_shape, pad, GridCoord(c.grid_step), {'F.Cu': 0, 'B.Cu': 1}, c, extra, stamps=stamps)
            stamps.stamp_all(by_shape)
            if by_shape.content_digest() != alone.content_digest():
                wrong.append((k, c.grid_step, extra))
        closed += alone.dynamic_refcount_stats()[3]
    check('6. a pad with an outline of its own, as a shape and by itself: the same cells', not wrong and closed > 1000, wrong[:2] or f'{closed} places for a via closed')
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
