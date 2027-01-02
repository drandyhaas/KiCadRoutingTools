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
  4. a sink that is not the map or the proxy gets cells, and the map none;
  5. an overlap stays a count of two: unstamping one keep-out's cells leaves
     the other's blocked;
  6. the cells of both are those nearer to the area (its outline less its
     holes) than the copper's reach, by shapely's distance from each centre;
  7. what an area closes is kept (`_area_runs`): one raster a ring of an area
     with holes for both reaches, one without found by columns once a reach,
     nothing when a map asks again, one more for another width, and the
     same cells when nothing can be kept (#2347: of the rasters themselves
     only a few fit, and a rescue at a fine grid made each of them five times).

    python3 tests/test_keepout_span_stamps.py
"""
import os
import sys

import numpy as np
import shapely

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


def stamp(sink, grid, keepouts=KEEPOUTS, width=None):
    cfg = GridRouteConfig(layers=list(LAYERS))
    cfg.grid_step = grid
    if width:
        cfg.track_width = width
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



def counted(name, run):
    """how often obstacle_map's NAME is called while RUN runs"""
    calls, real = [], getattr(obstacle_map, name)
    setattr(obstacle_map, name, lambda *a, **k: (calls.append(1), real(*a, **k))[1])
    try:
        run()
    finally:
        setattr(obstacle_map, name, real)
    return len(calls)


def fresh():
    return GridObstacleMap(len(LAYERS))


# 4 (the other half): the map is stamped by column runs, no cell made of them.
ok('4: the map takes the column runs, the other sink the cells of each',
   counted('cells_of', lambda: stamp(fresh(), 0.1)) == 0
   and counted('cells_of', lambda: stamp(CellsOnly(fresh()), 0.1)) >= len(KEEPOUTS))

# 6: the cells, by another ruler.
for grid in (0.1, 0.05):
    cfg, by_hand, by_runs = GridRouteConfig(layers=list(LAYERS)), fresh(), fresh()
    gx, gy = np.meshgrid(np.arange(round(BOUNDS[0] / grid), round(BOUNDS[2] / grid) + 1),
                         np.arange(round(BOUNDS[1] / grid), round(BOUNDS[3] / grid) + 1))
    at = np.column_stack([gx.ravel(), gy.ravel()]).astype(np.int32)
    for q in KEEPOUTS:
        off = shapely.distance(shapely.Polygon(q['polygon'], q['holes']), shapely.points(at * grid))
        clear = cfg.clearance if q.get('clearance') is None else q['clearance']
        for li, layer in enumerate(LAYERS):
            if not q['tracks_allowed'] and (not q['layers'] or layer in q['layers'] or '*.Cu' in q['layers']):
                shut = at[off < clear + cfg.track_width / 2 - 1e-6]
                by_hand.add_blocked_cells_batch(np.column_stack([shut, np.full(len(shut), li, dtype=np.int32)]))
        if not q['vias_allowed']:
            by_hand.add_blocked_vias_batch(at[off < clear + cfg.via_size / 2 - 1e-6])
    stamp(by_runs, grid)
    ok(f'6 grid {grid}: every cell nearer to an area than the reach, and no other',
       by_hand.content_digest() == by_runs.content_digest() != fresh().content_digest())

# 7: kept.
rings = sum(1 + len(q['holes']) for q in KEEPOUTS if q['holes'])
obstacle_map._INTERIOR_RUNS.clear()
obstacle_map._INTERIOR_RUNS_ROWS = 0
asked = [(counted('_rasterize_polygon_box', lambda: columns.append(counted('edge_ring_columns', run))), columns.pop()) for columns in ([],) for run in (
    lambda: stamp(fresh(), 0.1), lambda: stamp(CellsOnly(fresh()), 0.1), lambda: stamp(fresh(), 0.1, width=0.45))]
(first, plain), again, (wider, tracks) = asked
ok('7: one raster a ring of the area with holes and the columns of the others, neither the second time, and for another width those the tracks need',
   first == rings > 0 and again == (0, 0) and 0 < wider <= rings and plain > tracks > 0, (rings, asked))
kept, tight, most = fresh(), fresh(), obstacle_map._INTERIOR_RUNS_MAX_ROWS
stamp(kept, 0.1)
stamp(kept, 0.1, width=0.45)
obstacle_map._INTERIOR_RUNS.clear()
obstacle_map._INTERIOR_RUNS_ROWS, obstacle_map._INTERIOR_RUNS_MAX_ROWS = 0, 1
try:
    stamp(tight, 0.1)
    stamp(tight, 0.1, width=0.45)
    held = len(obstacle_map._INTERIOR_RUNS), obstacle_map._INTERIOR_RUNS_ROWS == sum(len(r) + obstacle_map.KEPT_BESIDE for r in obstacle_map._INTERIOR_RUNS.values())
finally:
    obstacle_map._INTERIOR_RUNS_MAX_ROWS = most
ok('7: with room for none but the last, the same cells', held == (1, True) and kept.content_digest() == tight.content_digest(), held)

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
