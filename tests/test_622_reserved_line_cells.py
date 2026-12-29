#!/usr/bin/env python3
"""The grid cells no via may stand on beside the lanes still to be laid, and those outside a lane's band (awx/connect.py: _virtual_via_spans, _band_spans).

  python3 tests/test_622_reserved_line_cells.py

While a bus's lanes are laid one after another, a via of the lane laid now stays off the lines reserved for the ones
after it by the ring their tracks keep from a via (pairs.via_ring). The same lines are asked for again for every lane, so
a line's cells are kept (_line_cells) and put on one map. They go into the router's map by runs, and so do the cells of
the window that the lane's band leaves out, millions of them where it crosses the board.

1. the cells are those nearer one of the lines than the ring, measured apart, each once, in rows by x and then y;
2. asked again for fewer lines, for a wider track or on another grid, the answer is the new question's, not the kept one;
3. a line of no length is a point; no line, no cell;
4. outside a band: every cell of the window its mask leaves out, on each layer, once; a layer all open, one all shut.
"""
import math
import os
import random
import sys
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
import numpy as np  # noqa: E402

import connect as cn  # noqa: E402
import pairs  # noqa: E402

fails = []


def check(ok, what):
    print(('PASS ' if ok else 'FAIL ') + what)
    if not ok:
        fails.append(what)


def config(grid=0.05):
    return cn.make_config(NS(source_path=None, board_info=NS(copper_layers=['F.Cu', 'B.Cu'])), 0.1, 0.1, 0.45, 0.2,
                          grid_step=grid)


def by_hand(lines, cfg, track):
    """the cells, each measured against every line"""
    g, R = cfg.grid_step, pairs.via_ring(cfg) + (track - cfg.track_width) / 2
    out = set()
    for (p, q, _l) in lines:
        for i in range(int((min(p[0], q[0]) - R) / g) - 2, int((max(p[0], q[0]) + R) / g) + 3):
            for j in range(int((min(p[1], q[1]) - R) / g) - 2, int((max(p[1], q[1]) + R) / g) + 3):
                x, y, dx, dy = i * g, j * g, q[0] - p[0], q[1] - p[1]
                L2 = dx * dx + dy * dy
                t = max(0.0, min(1.0, ((x - p[0]) * dx + (y - p[1]) * dy) / L2)) if L2 > 1e-12 else 0.0
                if math.hypot(p[0] + t * dx - x, p[1] + t * dy - y) < R - 1e-9:
                    out.add((i, j))
    return sorted(out)


def same(got, want):
    """(the runs: of all cells wanted, none in two, none that could be one with the next)"""
    rows = got.tolist()
    return got.dtype == np.int32 and got.shape == (len(rows), 3) and [(x, y) for x, a, b in rows for y in range(a, b + 1)] == want \
        and not any(x == u and b + 1 >= c for (x, _a, b), (u, c, _d) in zip(rows, rows[1:]))


rnd = random.Random(7)
lines = []
for _i in range(14):
    x, y, d = rnd.uniform(-3, 5), rnd.uniform(-2, 4), rnd.uniform(0.1, 2.0)
    dx, dy = rnd.choice([(1, 0), (0, 1), (1, 1), (1, -1), (-1, 0.3)])
    lines.append(((x, y), (x + d * dx, y + d * dy), rnd.choice(['F.Cu', 'B.Cu'])))
cfg = config()
check(same(cn._virtual_via_spans(lines, cfg, cfg.track_width), by_hand(lines, cfg, cfg.track_width)),
      '1. the cells nearer a reserved line than the via ring, each once, by x and then y')
check(same(cn._virtual_via_spans(lines[5:], cfg, cfg.track_width), by_hand(lines[5:], cfg, cfg.track_width)),
      '2. asked again without the lanes laid since: theirs are free')
check(same(cn._virtual_via_spans(lines[5:], cfg, 0.2), by_hand(lines[5:], cfg, 0.2)), '2. ...for a wider track: a wider ring')
fine = config(0.025)
check(same(cn._virtual_via_spans(lines[5:8], fine, fine.track_width), by_hand(lines[5:8], fine, fine.track_width)),
      '2. ...on another grid')
dot = [((1.0, 1.0), (1.0, 1.0), 'F.Cu')]
check(same(cn._virtual_via_spans(dot, cfg, cfg.track_width), by_hand(dot, cfg, cfg.track_width)), '3. a line of no length: a point\'s ring')
check(same(cn._virtual_via_spans([], cfg, cfg.track_width), []), '3. no line: no cell')
coord = cn.GridCoord(0.05)
window = NS(board_info=NS(board_bounds=(-0.6, 0.2, 2.1, 1.9)))
g0, g1 = coord.to_grid(-0.6, 0.2), coord.to_grid(2.1, 1.9)
shape = (g1[0] - g0[0] + 1, g1[1] - g0[1] + 1)
open_ = {'F.Cu': np.random.default_rng(4).random(shape) < 0.5, 'In1.Cu': np.ones(shape, bool), 'B.Cu': np.zeros(shape, bool)}
asked = []


def band(xs, ys, layer):
    asked.append((len(xs), len(ys)) == shape and xs[0] == coord.to_float(g0[0], 0)[0] and ys[-1] == coord.to_float(0, g1[1])[1])
    return open_[layer]


got = np.vstack(list(cn._band_spans(coord, window, band, list(open_))))
check(all(asked) and len(asked) == 3 and got.dtype == np.int32, '4. a band is asked for the window\'s columns and rows, a layer at a time')
for k, (layer, m) in enumerate(open_.items()):
    check(same(got[got[:, 3] == k][:, :3].astype(np.int32), [(int(i) + g0[0], int(j) + g0[1]) for i, j in np.argwhere(~m)]), f'4. the cells it leaves out on {layer}, each once')
print(f'{len(fails)} FAILED' if fails else 'ALL PASS')
sys.exit(1 if fails else 0)
