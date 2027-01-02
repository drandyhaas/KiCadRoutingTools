#!/usr/bin/env python3
"""THE GROUND OF ROUTES TAKEN OFF THE BOARD FOR A SEARCH IS WORKED OUT ONCE (net_rescue._lifted_ground), and priced as if it were worked out anew.

  python3 tests/test_lifted_ground_kept.py

A net that a route step leaves open is asked for together with the routes in its way: one search after the other, each over the ground of the
same routes at a price (_price_lifted). What a route closes to a search hangs on its copper and on the sizes and the grid of the search,
not on the window it looks at, so it is kept on the board from one search to the next.

1. On the same store, over windows that hold all, some or none of a route, at two grids, two via sizes and a wide net, the rows put on the map are
   those of a plain reading: every cell of the window that the routes' stamps close, the rim of it at half the price, each via's
   place at its price.
2. Most of what is asked for again comes from the store.
3. A track whose end was moved in place is worked out anew.
4. The store lets the oldest go: it holds no more cells than its bound.
5. The cells within a distance of columns of cells, and the rim of what they make, are those of the distance to them measured cell by cell.
"""
import contextlib
import io
import math
import os
import random
import sys
from dataclasses import replace

import numpy as np
from scipy import ndimage

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), os.path.join(ROOT, 'tests')]
import net_rescue as R  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from plane_pad_tap import make_local_window  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402
from routing_utils import cells_of  # noqa: E402
from synth import make_net, make_pcb, make_seg, make_via  # noqa: E402

BAD, N = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {detail}'))


class Rows:
    """a map that keeps the rows it is given"""

    def __init__(self):
        self.track, self.via = {}, {}

    def set_layer_region_cost_batch(self, rows):
        self.track = {tuple(r[:3]): r[3] for r in rows.tolist()}

    def set_stub_proximity_batch(self, rows):
        self.via = {tuple(r[:2]): r[2] for r in rows.tolist()}


def plain(cfg, net_id, lifted, window):
    """(track rows, via rows) by a plain reading of each route's stamps over the whole window"""
    from obstacle_cache import _NetItems, precompute_net_obstacles
    coord, bounds = GridCoord(cfg.grid_step), window.board_info.board_bounds
    (x0, y0), (x1, y1) = coord.to_grid(*bounds[:2]), coord.to_grid(*bounds[2:])
    far, shape = 80, (len(cfg.layers), x1 - x0 + 1, y1 - y0 + 1)                    # (FAR: the cells round the window read as well, so that its edge is no rim)
    track, via, unit = np.zeros(shape, dtype=np.int64), np.zeros(shape[1:], dtype=np.int64), cfg.via_cost_units() * R.GIVE_WAY_VIAS
    asked, margins = replace(cfg, via_size=max(cfg.via_size, cfg.net_via(net_id)[0])), cfg.track_margins_for_net(net_id)
    for nid, copper, *times in lifted:
        items = _NetItems()
        for o in copper:
            (items.vias if hasattr(o, 'drill') else items.segments).append(o)
        data = precompute_net_obstacles(replace(window, pads_by_net={}), nid, asked, _items=items)

        def closed(cells, spans, m=0.0, window_only=True):
            on = np.zeros((shape[1] + 2 * far, shape[2] + 2 * far), dtype=bool)
            for x, lo, hi in [(c[0], c[1], c[1]) for c in cells.tolist()] + [(s[0], s[1], s[2]) for s in spans.tolist()]:
                i, a, b = x - x0 + far, lo - y0 + far, hi - y0 + far
                if (0 <= x - x0 < shape[1] and max(a, far) <= min(b, far + shape[2] - 1)) if window_only else 0 <= i < on.shape[0]:
                    on[i, max(a, far if window_only else 0):(min(b, far + shape[2] - 1) if window_only else b) + 1] = True
            return ndimage.distance_transform_edt(~on) <= m if m > 0 and on.any() else on
        for li in range(shape[0]):
            near = closed(data.blocked_cells[data.blocked_cells[:, 2] == li], data.blocked_cell_spans[data.blocked_cell_spans[:, 3] == li],
                          margins[li] if hasattr(margins, '__len__') else margins)[far:-far, far:-far]
            track[li] += (near & ~ndimage.binary_erosion(near, np.ones((3, 3), dtype=bool), border_value=1)) * int(round(unit * (times or [1])[0] / 2))
        via += closed(data.blocked_vias, data.blocked_via_spans)[far:-far, far:-far] * int(round(unit * (times or [1])[0] / R._VIA_TIMES))
    return ({(li, int(i) + x0, int(j) + y0): int(track[li, i, j]) for li, i, j in np.argwhere(track > 0).tolist()},
            {(int(i) + x0, int(j) + y0): int(via[i, j]) for i, j in np.argwhere(via > 0).tolist()})


def main():
    rnd, routes = random.Random(3), {}
    at = lambda: (round(rnd.uniform(3, 27), 3), round(rnd.uniform(3, 27), 3))                                               # noqa: E731
    for nid in range(2, 9):
        pts, copper = [at() for _ in range(4)], []
        for k, (a, b) in enumerate(zip(pts, pts[1:])):
            copper.append(make_seg(*a, *b, width=rnd.choice((0.1, 0.25)), layer=LAYERS[(nid + k) % 3], net_id=nid))
            copper.append(make_via(*b, net_id=nid))
        routes[nid] = copper
    board = make_pcb(nets={n: make_net(n, f'N{n}') for n in range(1, 9)}, board_info=BoardInfo(
        layers=dict(enumerate(LAYERS)), copper_layers=LAYERS, board_bounds=(0, 0, 30, 30)))
    base = GridRouteConfig(track_width=0.15, clearance=0.15, via_size=0.5, via_drill=0.3, grid_step=0.1, layers=LAYERS)
    configs = [base, replace(base, grid_step=0.05), replace(base, via_size=0.8, via_drill=0.4), replace(base, power_net_widths={1: 0.6})]

    class Counted(R._Kept):
        made = 0

        def keep(self, *a):
            self.made += 1
            return super().keep(*a)
    store, wrong, asks, anew = Counted(), [], 0, 0

    def ask(cfg, window, lifted):
        got, was = Rows(), store.made
        assert R._price_lifted(got, cfg, 1, lifted, window, store)[0].heuristic_weight == 1.0
        return got, store.made - was
    windows = [(15, 15, 16), (15, 15, 14)] + [(*at(), rnd.uniform(3, 12), rnd.uniform(3, 12)) for _ in range(8)]
    with contextlib.redirect_stdout(io.StringIO()):
        for turn in range(60):
            cfg = configs[rnd.randrange(4)]
            window = make_local_window(board, *windows[turn % len(windows)])
            its = rnd.sample(sorted(routes), rnd.randint(1, 6))
            lifted = [(n, routes[n], rnd.choice((1, 4))) if rnd.random() < 0.5 else (n, routes[n]) for n in its]
            got, new = ask(cfg, window, lifted)
            asks, anew = asks + len(its), anew + new
            if (got.track, got.via) != plain(cfg, 1, lifted, window):
                wrong.append((turn, cfg.grid_step, window.board_info.board_bounds, its))
    check('1. the rows are those of a plain reading, 60 searches over 10 windows', not wrong, wrong[:3])
    check('2. what is asked for again comes from the store', 0 < anew < 0.75 * asks, (anew, asks))
    whole = make_local_window(board, 15, 15, 16)
    ask(base, whole, [(2, routes[2])])
    got, again = ask(base, whole, [(2, routes[2])])
    routes[2][0].end_x += 1.0
    moved, new = ask(base, whole, [(2, routes[2])])
    check('3. the same track once more is not worked out again, one moved in place is', (again, new) == (0, 1) and moved.track != got.track
          and (moved.track, moved.via) == plain(base, 1, [(2, routes[2])], whole), (again, new))
    wrong = []
    for _ in range(300):
        shape, m = (rnd.randint(1, 40), rnd.randint(1, 40)), rnd.choice((0.0, 0.4, 1.0, math.sqrt(2.0), 2.0, 3.7, math.hypot(3, 4), 9.2))
        rows = [(rnd.randrange(shape[0]), *sorted(rnd.choices(range(shape[1]), k=2))) for _ in range(rnd.randint(1, 9))]
        cells = np.zeros(shape, dtype=bool)
        for x, a, b in rows:
            cells[x, a:b + 1] = True
        near = ndimage.distance_transform_edt(~cells) <= m
        x0, y0 = rnd.randint(-50, 3000), rnd.randint(-50, 3000)
        box = x0, y0, x0 + shape[0] - 1, y0 + shape[1] - 1
        got = R._near(np.array(rows) + (x0, y0, y0), m, box)
        rim = near & ~ndimage.binary_erosion(near, np.ones((3, 3), dtype=bool), border_value=1)
        if not np.array_equal(cells_of(got) - (x0, y0), np.argwhere(near)) or not np.array_equal(R._rim(got, box) - (x0, y0), np.argwhere(rim)):
            wrong.append((shape, m, rows))
    check('5. the cells near columns of cells, and their rim, are those of the measured distance, 300 times', not wrong, wrong[:1])
    small = R._Kept()
    small.CELLS = 5000
    for n in routes:
        R._price_lifted(Rows(), base, 1, [(n, routes[n])], whole, small)
    held = sum(sum(map(len, g[1:])) for g in small.values())
    check('4. the store holds no more cells than its bound, the newest', held == small.held and (held <= 5000 or len(small) == 1) and len(small) < len(routes), (held, len(small)))


if __name__ == '__main__':
    env = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith('KICAD_')}
    try:
        main()
    finally:
        os.environ.update(env)
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
