#!/usr/bin/env python3
"""The grid cells no via may stand on beside the lanes still to be laid (awx/connect.py: _virtual_via_cells).

  python3 tests/test_622_reserved_line_cells.py

While a bus's lanes are laid one after another, a via of the lane laid now stays off the lines reserved for the ones
after it by the ring their tracks keep from a via (pairs.via_ring). The same lines are asked for again for every lane, so
a line's cells are kept (_line_cells) and put on one map.

1. the cells are those nearer one of the lines than the ring, measured apart, each once, in rows by x and then y;
2. asked again for fewer lines, for a wider track or on another grid, the answer is the new question's, not the kept one;
3. a line of no length is a point; no line, no cell.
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
    return got.dtype == np.int32 and got.shape == (len(want), 2) and [tuple(c) for c in got.tolist()] == want


rnd = random.Random(7)
lines = []
for _i in range(14):
    x, y, d = rnd.uniform(-3, 5), rnd.uniform(-2, 4), rnd.uniform(0.1, 2.0)
    dx, dy = rnd.choice([(1, 0), (0, 1), (1, 1), (1, -1), (-1, 0.3)])
    lines.append(((x, y), (x + d * dx, y + d * dy), rnd.choice(['F.Cu', 'B.Cu'])))
cfg = config()
check(same(cn._virtual_via_cells(lines, cfg, cfg.track_width), by_hand(lines, cfg, cfg.track_width)),
      '1. the cells nearer a reserved line than the via ring, each once, by x and then y')
check(same(cn._virtual_via_cells(lines[5:], cfg, cfg.track_width), by_hand(lines[5:], cfg, cfg.track_width)),
      '2. asked again without the lanes laid since: theirs are free')
check(same(cn._virtual_via_cells(lines[5:], cfg, 0.2), by_hand(lines[5:], cfg, 0.2)), '2. ...for a wider track: a wider ring')
fine = config(0.025)
check(same(cn._virtual_via_cells(lines[5:8], fine, fine.track_width), by_hand(lines[5:8], fine, fine.track_width)),
      '2. ...on another grid')
dot = [((1.0, 1.0), (1.0, 1.0), 'F.Cu')]
check(same(cn._virtual_via_cells(dot, cfg, cfg.track_width), by_hand(dot, cfg, cfg.track_width)), '3. a line of no length: a point\'s ring')
check(same(cn._virtual_via_cells([], cfg, cfg.track_width), []), '3. no line: no cell')
print(f'{len(fails)} FAILED' if fails else 'ALL PASS')
sys.exit(1 if fails else 0)
