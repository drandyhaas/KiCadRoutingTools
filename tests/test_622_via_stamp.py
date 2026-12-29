#!/usr/bin/env python3
"""How far a via keeps the bus step's lanes (pairs.via_stamp): what the lanes' maps leave open and what the plan asks for are one thing.

  python3 tests/test_622_via_stamp.py

1. on the map as the lanes' router reads it, vias on the grid and off it, four sizes, single lanes and pairs: no step between two open cells -- the four axes and
   the four diagonals, tested by the router on their two ends alone -- comes nearer a via than its radius, half a track and the clearance; nor does the outer leg
   of a pair at a mitred 45-degree corner;
2. ...and no more than that is shut: every cell farther off than the plan's own measure (pairs.via_ring) is open, every nearer one shut;
3. midway between two vias 0.8 mm apart (0.45 mm, track 0.1, clearance 0.1 and the lanes' hair) a lane passes: 0.380 mm of the 0.400 there are;
4. one radius for all of them: the route step's own map (`via_exact` left out) shuts the lanes' cells and no other; the plan's (True) the reach itself."""
import math
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('tests', 'awx', 'py_router', 'rust_router')]
import pairs  # noqa: E402
from obstacle_map import build_base_obstacle_map  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from synth import make_net, make_pcb, make_via  # noqa: E402

G, BAD, N = 0.025, [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def config(size=0.45, track=0.1, clearance=0.105):
    return GridRouteConfig(track_width=track, clearance=clearance, via_size=size, via_drill=0.15, grid_step=G, layers=['F.Cu', 'B.Cu'])


def shut(cfg, vias, extra=0.0, reach=1.2, **kw):
    """[2N + 1, 2N + 1] the cells round (5, 5) the map has shut on the front, `vias` [(x, y)] another net's"""
    info = types.SimpleNamespace(board_bounds=(0.0, 0.0, 10.0, 10.0), copper_layers=['F.Cu', 'B.Cu'], layers={0: 'F.Cu', 2: 'B.Cu'}, stackup=[], board_cutouts=[],
                                 board_outline=[], board_outlines=[])
    pcb = make_pcb(nets={1: make_net(1, 'A', pads=[]), 2: make_net(2, 'B', pads=[])}, segments=[], zones=[], board_info=info,
                   vias=[make_via(float(x), float(y), net_id=2, size=cfg.via_size) for x, y in vias])
    m = build_base_obstacle_map(pcb, cfg, [1], extra, static_base=True, **kw)
    m = m.unwrap() if hasattr(m, 'unwrap') else m
    n, c = int(reach / G), round(5 / G)
    return np.array([[m.is_blocked(c + i, c + j, 0) for j in range(-n, n + 1)] for i in range(-n, n + 1)])


rng = np.random.default_rng(3)
step, corner, wrong = 9.0, 9.0, 0
for t in range(48):
    cfg = config(float(rng.choice([0.25, 0.3, 0.45, 0.6])), float(rng.choice([0.0889, 0.1, 0.127])), float(rng.choice([0.095, 0.105, 0.155])))
    extra = float(rng.choice([0.0, 0.1, 0.125]))
    x, y = 5 + rng.uniform(-G, G, 2) if t % 3 else (5.0, 5.0)
    S = shut(cfg, [(x, y)], extra, via_exact=pairs.via_stamp(cfg, extra))
    n = len(S) // 2
    at = 5 + (np.stack(np.meshgrid(*[np.arange(-n, n + 1)] * 2, indexing='ij'), -1)) * G
    d = np.hypot(at[..., 0] - x, at[..., 1] - y)
    reach = cfg.via_size / 2 + cfg.track_width / 2 + cfg.clearance + extra
    for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
        a = np.array([(i, j) for i, j in np.argwhere(~S) if 0 <= i + di <= 2 * n and 0 <= j + dj <= 2 * n and not S[i + di, j + dj]])
        p, q = at[a[:, 0], a[:, 1]], np.array([di, dj]) * G
        u = np.clip((((x, y) - p) @ q) / (q @ q), 0, 1)
        step = min(step, float(np.hypot(*(p + u[:, None] * q - (x, y)).T).min()) - reach)
    if extra:
        corner = min(corner, float(d[~S].min()) - extra / math.cos(math.pi / 8) - (reach - extra))
    ring = pairs.via_ring(cfg, extra)
    wrong += int((S & (d > ring + 1e-6)).sum() + (~S & (d < ring - 1e-6)).sum())
check('1. no step between two open cells comes nearer a via than the reach', 0 <= step < 0.002, step)
check('1. ...nor does a pair\'s outer leg at a corner', 0 <= corner < 0.002, corner)
check('2. the map shuts what the plan reckons with, no cell more and none less', wrong == 0, wrong)
cfg = config()
two = [(5.0, 4.6), (5.0, 5.4)]
S = shut(cfg, two, via_exact=pairs.via_stamp(cfg))
n = len(S) // 2
check('3. a lane passes midway between two vias 0.8 mm apart', not S[:, n].any() and S[n, n - 1] and S[n, n + 1] and abs(pairs.via_ring(cfg) - 0.3804) < 1e-4, pairs.via_ring(cfg))
off = [(5.0 + 0.4 * G, 4.6 - 0.3 * G), (5.0 - 0.45 * G, 5.4 + 0.2 * G)]
same = [bool((shut(cfg, at) == shut(cfg, at, via_exact=pairs.via_stamp(cfg))).all()) for at in (two, off)]
exact = shut(cfg, two, via_exact=True)
check('4. the route step\'s own map shuts the same cells, the plan\'s the reach itself', all(same) and int(S.sum()) >= int(exact.sum()) and not exact[n, n],
      (same, int(S.sum()), int(exact.sum())))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
