#!/usr/bin/env python3
"""The board's edge in the map of a window, wherever on the board the window lies.

  python3 tests/test_window_edge_band.py

A window's map asks its board for two things of the edge: the cells off the board or too near its outline, and the cells of the pads that
stand in that band, which stay open. For a window well inside the board neither has any, and no more than the edges and the pads near the
window is looked at. So, for windows anywhere on a board of two outlines, one an L (inside it, over an edge, over a corner, beside it):

1. a cell is shut where its centre is off the board or nearer the outline than the clearance, and nowhere else: for each layer's tracks,
   and for vias;
2. the cells left open are, of those a window can stamp, the ones on the copper of a pad that reaches into the band, on its layers and
   on the board, asked pad by pad of all the board's;
3. a map that takes whole columns is given columns, one that keeps cells cells: with the pads' cells left open, the outline's band and the
   rim of a window shut the same cells on both, and the rim is what lies at its clearance from the window's four sides;
4. a cell on the outline itself, as on a grid many are, is on the board or off it as the rows of cells have it by which a pad's cells are
   told to lie on the board: the pad at the edge that stays open would else be open past it.
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import numpy as np                                                                              # noqa: E402
import shapely                                                                                  # noqa: E402
from types import SimpleNamespace                                                               # noqa: E402

import obstacle_map as OM                                                                       # noqa: E402
from grid_router import GridObstacleMap                                                         # noqa: E402
from routing_config import GridCoord                                                            # noqa: E402
from routing_utils import _kernels, pad_blocked_cells_array                                     # noqa: E402
from synth import make_pad                                                                      # noqa: E402

BAD, N = [], [0]
RINGS = [[(0.0, 0.0), (30.0, 0.0), (30.0, 9.0), (12.0, 9.0), (12.0, 24.0), (0.0, 24.0)], [(33.0, 2.0), (41.0, 2.0), (45.0, 12.0), (33.0, 12.0)]]
STEP = 0.1
TRACKS, VIA, CLEAR = [(0.35, [0]), (0.55, [1])], 0.7, 0.3       # (the clearances of the two layers' tracks, of a via, of a pad in the band; mm)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def rim(x, y, bounds, clear, tie):
    """whether the cell (x, y) lies in the rim of the window: not farther in from one of its sides than the clearance, a cell just there for a track (TIE) alone"""
    d = min(x * STEP - bounds[0], bounds[2] - x * STEP, y * STEP - bounds[1], bounds[3] - y * STEP) - clear
    return d < 1e-9 if tie else d < -1e-9


class Shut:
    """stands for the map: the cells a build stamps for good"""

    def __init__(self):
        self.cells, self.vias = {0: [], 1: []}, []

    def add_static_blocked_cells_batch(self, a):
        for li in self.cells:
            self.cells[li].append(a[a[:, 2] == li][:, :2])

    def add_static_blocked_vias_batch(self, a):
        self.vias.append(a)


def mask(parts, x0, y0, shape):
    out = np.zeros(shape, dtype=bool)
    for a in parts:
        a = np.asarray(a).reshape(-1, 2)
        out[a[:, 0] - x0, a[:, 1] - y0] = True
    return out


def put(out, gx, gy, x0, y0):
    """the cell set, where the window can stamp it"""
    if 0 <= gx - x0 < out.shape[0] and 0 <= gy - y0 < out.shape[1]:
        out[gx - x0, gy - y0] = True


def main():
    rnd, coord = random.Random(9), GridCoord(STEP)
    board, lines = shapely.union_all([shapely.Polygon(r) for r in RINGS]), shapely.union_all([shapely.LinearRing(r) for r in RINGS])
    expand = coord.to_grid_dist_safe(VIA)
    pads = [make_pad(1, round(rnd.uniform(-1, 46), 2), round(rnd.uniform(-1, 25), 2), ref=f'U{k}', num='1', size_x=rnd.uniform(0.2, 3.0),
                     size_y=rnd.uniform(0.2, 3.0), layers=rnd.choice((('F.Cu',), ('B.Cu',), ('F.Cu', 'B.Cu')))) for k in range(150)]
    for p in pads:
        p.rect_rotation = rnd.choice((0.0, 0.0, 30.0, 45.0))
    pcb = SimpleNamespace(footprints={p.component_ref: SimpleNamespace(pads=[p]) for p in pads})
    wrong, open_wrong, kinds, near, other, opened_there = [], [], {'inside': 0, 'mixed': 0, 'outside': 0}, 0, [], 0
    for k in range(120):
        w, h = rnd.uniform(1.5, 6.0), rnd.uniform(1.5, 6.0)
        x, y = rnd.uniform(-3, 46), rnd.uniform(-3, 25)
        bounds = (x, y, x + w, y + h)
        g0, g1 = coord.to_grid(x, y), coord.to_grid(x + w, y + h)
        got = Shut()
        OM._add_polygon_edge_obstacles(got, RINGS, coord, TRACKS, VIA, *g0, *g1, max(coord.to_grid_dist(t) for t, _l in TRACKS), expand)
        m = expand + 5
        shape = (g1[0] - g0[0] + 2 * m + 1, g1[1] - g0[1] + 2 * m + 1)
        X, Y = np.meshgrid(np.arange(shape[0]) + g0[0] - m, np.arange(shape[1]) + g0[1] - m, indexing='ij')
        at = shapely.points(X * STEP, Y * STEP)
        on, far = shapely.contains_xy(board, X * STEP, Y * STEP), shapely.distance(lines, at)
        kinds['inside' if on.all() and far.min() > VIA else 'mixed' if on.any() else 'outside'] += 1
        for what, parts, clear in (('F.Cu', got.cells[0], TRACKS[0][0]), ('B.Cu', got.cells[1], TRACKS[1][0]), ('via', got.vias, VIA)):
            sure = np.abs(far - clear) > 1e-6                       # (a cell at the clearance itself: either way)
            if (mask(parts, g0[0] - m, g0[1] - m, shape) != (~on | (far < clear)))[sure & (far > 1e-6)].any():
                wrong.append((k, what))
        kept = OM._edge_band_pad_layer_exemption(pcb, coord, CLEAR, ['F.Cu', 'B.Cu'], RINGS, bounds, m)
        for li, layer in enumerate(('F.Cu', 'B.Cu')):
            opened, want = np.zeros(shape, dtype=bool), np.zeros(shape, dtype=bool)
            for c in kept.get(li, ()):
                put(opened, c >> 32, (c & 0xFFFFFFFF) - (1 << 32 if c & 0x80000000 else 0), g0[0] - m, g0[1] - m)
            for p in pads:
                r = max(p.size_x, p.size_y) / 2
                if layer in p.layers and (p.global_x - r < x + CLEAR or p.global_x + r > x + w - CLEAR
                                          or p.global_y - r < y + CLEAR or p.global_y + r > y + h - CLEAR):
                    px, py = coord.to_grid(p.global_x, p.global_y)
                    for cx, cy in pad_blocked_cells_array(px, py, p.size_x / 2, p.size_y / 2, 0.0, STEP, corner_buffer=STEP / 2, off_x=p.global_x - px * STEP,
                                                          off_y=p.global_y - py * STEP, rotation_deg=p.rect_rotation).tolist():
                        put(want, cx, cy, g0[0] - m, g0[1] - m)
            want &= on
            near += int(want.sum())
            if (opened != want)[far > 1e-6].any():
                open_wrong.append((k, layer))
        real = GridObstacleMap(2)
        for to in (real, both := Shut()):
            OM._add_polygon_edge_obstacles(to, RINGS, coord, TRACKS, VIA, *g0, *g1, max(coord.to_grid_dist(t) for t, _l in TRACKS), expand, layer_exempt=kept)
            OM._add_rectangular_edge_obstacles(to, coord, 2, bounds, TRACKS[0][0], VIA, layer_exempt=kept)
        cells = [mask(its, g0[0] - m, g0[1] - m, shape) for its in (both.cells[0], both.cells[1], both.vias)]
        for i, j in zip(rnd.choices(range(shape[0]), k=400), rnd.choices(range(shape[1]), k=400)):
            gx, gy = i + g0[0] - m, j + g0[1] - m
            told = [real.is_blocked(gx, gy, 0), real.is_blocked(gx, gy, 1), real.is_via_blocked(gx, gy)]
            if told != [bool(c[i, j]) for c in cells]:
                other.append((k, gx, gy))
            key = (gx << 32) + (gy & 0xFFFFFFFF)
            if any(rim(gx, gy, bounds, c, tie) and not shut and key not in kept.get(li, ()) for li, c, tie, shut in ((0, TRACKS[0][0], True, told[0]), (1, TRACKS[0][0], True, told[1]), (2, VIA, False, told[2]))):
                other.append((k, gx, gy, 'rim'))
        opened_there += sum(map(len, kept.values()))
    check('1. off the board or too near its outline, and nowhere else, in 120 windows', not wrong and min(kinds.values()) >= 5, wrong[:4] or kinds)
    check('2. the cells of the pads in the band stay open, of all the board\'s pads', not open_wrong and near > 300, open_wrong[:4] or f'{near} cells')
    check('3. by columns and by cells the same are shut, and the whole rim', not other and opened_there > 1000, other[:4] or f'{opened_there} cells left open')
    wrong, on_it = [], 0
    for rings in (RINGS, [[(0.1, 0.1), (3.0, 0.1), (4.5, 1.6), (3.0, 3.1), (0.1, 3.1)]], [[(-2.0, 1.0), (1.0, -2.0), (4.0, 1.0), (1.0, 4.0)], [(1.0, 1.0), (6.0, 1.0), (6.0, 2.0), (1.0, 2.0)]]):
        for step in (0.1, 0.05, 0.025):
            x0, y0, x1, y1 = (int(round(v / step)) for v in (-3.0, -3.0, 7.0, 6.0))
            off = np.zeros((x1 - x0 + 1, y1 - y0 + 1), dtype=bool)
            for x, a, b in _kernels().ring_columns([np.array(r, dtype=float) for r in rings], step, 0.0, -1, (x0, y0, x1, y1)).tolist():
                off[x - x0, a - y0:b - y0 + 1] = True
            xs, ys = np.arange(x0, x1 + 1) * step, np.arange(y0, y1 + 1) * step
            on = np.any([OM._scanline_inside_rows(xs, ys, *np.array(r, dtype=float).T, *np.roll(np.array(r, dtype=float), -1, 0).T) for r in rings], axis=0).T
            lines = shapely.union_all([shapely.LinearRing(r) for r in rings])
            on_it += int((shapely.distance(lines, shapely.points(*np.meshgrid(xs, ys, indexing='ij'))) < 1e-9).sum())
            if (off == on).any():
                wrong.append((len(rings), step, int((off == on).sum())))
    check('4. a cell on the outline itself is on the board or off it as a row of cells is told', not wrong and on_it > 1000, wrong or f'{on_it} cells on an outline')
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
