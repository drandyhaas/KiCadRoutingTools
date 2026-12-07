#!/usr/bin/env python3
"""A keep-out stamped as column runs leaves the map a cell-by-cell stamp
leaves.

`add_rule_area_keepout_obstacles` stamped every cell of a keep-out as a row
per cell and layer. A keep-out is a filled region (a rule area, or mask
artwork covering much of a board), so the rows ran to millions per map
build. Where the map takes span rows as it takes their cells
(`_stamps_spans`: the map itself and the static-base proxy) the keep-out now
goes in as column runs.

Checks, on keep-outs of every kind the stamper handles (track+via, via
only, track only, one layer, a ring with holes, a keep-out with its own
clearance, a concave one, two that overlap, one hanging over the board's
edge), at two grids:
  1. the map stamped through the span path has the content digest of one
     stamped through the cell path (the same call, through a sink that takes
     cells only), on a plain map;
  2. the same through the static-base proxy, whose stamps go to the bitmaps;
  3. probing agrees too: every cell of a window blocks tracks per layer and
     vias in one exactly where it does in the other;
  4. the span path ran (span rows reached the map) and the cell path did not
     use them; a sink that is not the map or the proxy gets cells;
  5. an overlap stays a count of two: unstamping one keep-out's cells leaves
     the other's blocked.

    python3 tests/test_keepout_span_stamps.py
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

import obstacle_map  # noqa: E402
from grid_router import GridObstacleMap  # noqa: E402
from obstacle_map import (_StaticStampProxy, _stamps_spans,  # noqa: E402
                          add_rule_area_keepout_obstacles)
from routing_config import GridRouteConfig  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
fails = []


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


class _BoardInfo:
    def __init__(self, keepouts, bounds):
        self.keepouts = keepouts
        self.mask_keepouts = False
        self.board_bounds = bounds
        self.copper_layers = list(LAYERS)
        self.board_outline = None
        self.board_outlines = None
        self.board_cutouts = []
        self.board_edge_contours = []


class _PCB:
    def __init__(self, keepouts, bounds):
        self.board_info = _BoardInfo(keepouts, bounds)
        self.segments, self.vias, self.zones = [], [], []
        self.footprints, self.nets, self.pads_by_net = {}, {}, {}


def ko(poly, tracks=False, vias=False, layers=None, holes=None, clearance=None):
    d = {'polygon': poly, 'tracks_allowed': tracks, 'vias_allowed': vias,
         'layers': set(layers or []), 'holes': holes or []}
    if clearance is not None:
        d['clearance'] = clearance
    return d


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


KEEPOUTS = [
    ko(rect(2, 2, 9, 6)),                                         # track + via
    ko(rect(11, 2, 15, 9), tracks=True),                          # via only
    ko(rect(17, 2, 22, 5), vias=True, layers=['In1.Cu']),         # one layer
    ko(rect(2, 9, 12, 19), holes=[rect(4, 11, 7, 14), rect(8, 15, 11, 18)]),
    ko(rect(14, 11, 20, 15), clearance=0.05),                     # own clearance
    ko([(22, 8), (29, 8), (29, 19), (26, 19), (26, 11), (22, 11)],
       layers=['F.Cu', 'B.Cu']),                                  # concave
    ko(rect(6, 4, 13, 8), layers=['*.Cu']),                       # overlaps two
    ko(rect(27, 1, 34, 6)),                                       # over the edge
]
BOUNDS = (0.0, 0.0, 31.0, 21.0)


class CellsOnly:
    """A sink that is neither the map nor the static proxy: the stamper gives
    it cells, which it passes on."""

    def __init__(self, real):
        self._real = real
        self.span_calls = 0

    def add_blocked_cell_spans_batch(self, rows):
        self.span_calls += 1
        self._real.add_blocked_cell_spans_batch(rows)

    def add_blocked_via_spans_batch(self, rows):
        self.span_calls += 1
        self._real.add_blocked_via_spans_batch(rows)

    def __getattr__(self, name):
        return getattr(self._real, name)


def stamp(sink, grid, keepouts=KEEPOUTS):
    cfg = GridRouteConfig(layers=list(LAYERS))
    cfg.grid_step = grid
    add_rule_area_keepout_obstacles(sink, _PCB(keepouts, BOUNDS), cfg)


def probe(m, grid):
    n = int(34 / grid)
    xs = np.arange(-20, n, 3)
    return ([[m.is_blocked(int(x), int(y), li) for x in xs for y in xs]
             for li in range(len(LAYERS))],
            [m.is_via_blocked(int(x), int(y)) for x in xs for y in xs])


for grid in (0.1, 0.05):
    a = GridObstacleMap(len(LAYERS))
    b = GridObstacleMap(len(LAYERS))
    sink_b = CellsOnly(b)
    stamp(a, grid)
    stamp(sink_b, grid)
    ok(f'1 grid {grid}: the span-stamped map has the cell-stamped map\'s content',
       a.content_digest() == b.content_digest())
    ok(f'3 grid {grid}: tracks and vias are blocked at the same cells',
       probe(a, grid) == probe(b, grid) and any(probe(a, grid)[1])
       and all(any(p) for p in probe(a, grid)[0]))
    ok(f'4 grid {grid}: a sink that is not the map gets cells',
       sink_b.span_calls == 0 and not _stamps_spans(sink_b) and _stamps_spans(a))

    sa = GridObstacleMap(len(LAYERS))
    sb = GridObstacleMap(len(LAYERS))
    stamp(_StaticStampProxy(sa), grid)
    stamp(CellsOnly(_StaticStampProxy(sb)), grid)
    ok(f'2 grid {grid}: so do the static-base proxy\'s bitmaps',
       sa.content_digest() == sb.content_digest()
       and sa.content_digest() != a.content_digest()
       and probe(sa, grid) == probe(a, grid))

# 4 (the other half): the span path really is taken on the map.
calls = []
_orig = obstacle_map._box_column_runs


def _counted(*args):
    calls.append(1)
    return _orig(*args)


obstacle_map._box_column_runs = _counted
try:
    stamp(GridObstacleMap(len(LAYERS)), 0.1)
    n_map = len(calls)
    stamp(CellsOnly(GridObstacleMap(len(LAYERS))), 0.1)
    n_sink = len(calls) - n_map
finally:
    obstacle_map._box_column_runs = _orig
ok('4: the map is stamped by column runs, the other sink is not',
   n_map >= len(KEEPOUTS) and n_sink == 0, f'{n_map} run builds, {n_sink}')

# 5: counts, not bits -- the overlap of two keep-outs is stamped twice.
two = [KEEPOUTS[0], KEEPOUTS[6]]
m = GridObstacleMap(len(LAYERS))
stamp(m, 0.1, two)
only = GridObstacleMap(len(LAYERS))
stamp(only, 0.1, [KEEPOUTS[6]])


class Unstamp:
    def __init__(self, real):
        self._real = real

    def add_blocked_cells_batch(self, cells):
        self._real.remove_blocked_cells_batch(cells)

    def add_blocked_vias_batch(self, vias):
        self._real.remove_blocked_vias_batch(vias)

    def __getattr__(self, name):
        return getattr(self._real, name)


stamp(Unstamp(m), 0.1, [KEEPOUTS[0]])
ok('5: taking one keep-out\'s cells off leaves the overlapping one whole',
   m.content_digest() == only.content_digest())

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
