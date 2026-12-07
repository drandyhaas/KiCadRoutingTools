#!/usr/bin/env python3
"""The plane repair's shared via maps leave the keep-outs' track bands out
and block exactly the via sites a full build blocks.

`plane_pad_tap.SharedViaMaps` builds a whole-board via map per parameter set,
read only for via sites (`find_via_position`: is_via_blocked and
open_via_cells_within; the verify passes; the via-cell updates), and every
build stamped each keep-out rule area's track band on every layer it names
-- on a board with whole-board mask artwork the larger part of the build.
`build_via_obstacle_map(keepout_track_cells=False)` stamps the via cells
alone.

Checks, on esp_prog with keep-outs added (one blocking tracks and vias on
every layer, one with a hole, a track-only one, a via-only one, one on one
layer, one with its own clearance) and tracks and vias of several nets:
  1. every cell of the board is via-blocked in the via-only map exactly as
     in the full map, for two parameter sets and two excluded nets;
  2. the via-only map does leave track cells out (the check is not the
     identity), and those cells are inside the keep-outs' bands;
  3. a SharedViaMaps map matches a fresh full build cell for cell in via
     sites.

    python3 tests/test_via_map_keepout_via_cells_only.py
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import Segment, Via, parse_kicad_pcb  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402
from plane_obstacle_builder import build_via_obstacle_map  # noqa: E402
import plane_pad_tap as ppt  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def board():
    pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb'))
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    w, h = x1 - x0, y1 - y0

    def box(fx0, fy0, fx1, fy1):
        return [(x0 + fx0 * w, y0 + fy0 * h), (x0 + fx1 * w, y0 + fy0 * h),
                (x0 + fx1 * w, y0 + fy1 * h), (x0 + fx0 * w, y0 + fy1 * h)]
    pcb.board_info.keepouts = list(pcb.board_info.keepouts or []) + [
        {'polygon': box(0.05, 0.05, 0.3, 0.3), 'holes': [], 'layers': {'*.Cu'},
         'tracks_allowed': False, 'vias_allowed': False, 'name': 'all'},
        {'polygon': box(0.4, 0.05, 0.9, 0.45), 'holes': [box(0.5, 0.15, 0.8, 0.35)],
         'layers': {'F.Cu', 'B.Cu'}, 'tracks_allowed': False, 'vias_allowed': False,
         'name': 'ring'},
        {'polygon': box(0.05, 0.5, 0.35, 0.95), 'holes': [], 'layers': {'B.Cu'},
         'tracks_allowed': False, 'vias_allowed': True, 'name': 'tracks only'},
        {'polygon': box(0.4, 0.55, 0.6, 0.95), 'holes': [], 'layers': {'F.Cu'},
         'tracks_allowed': True, 'vias_allowed': False, 'name': 'vias only'},
        {'polygon': box(0.65, 0.55, 0.95, 0.95), 'holes': [], 'layers': {'F.Cu'},
         'tracks_allowed': False, 'vias_allowed': False, 'name': 'own clearance',
         'clearance': 0.05},
    ]
    rnd = random.Random(3)
    nets = sorted(n for n in pcb.nets if n)[:6]
    for _ in range(120):
        ax, ay = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
        pcb.segments.append(Segment(ax, ay, ax + rnd.uniform(-5, 5), ay + rnd.uniform(-5, 5),
                                    0.2, rnd.choice(('F.Cu', 'B.Cu')), rnd.choice(nets)))
    for _ in range(40):
        pcb.vias.append(Via(rnd.uniform(x0, x1), rnd.uniform(y0, y1), 0.45, 0.2,
                            ['F.Cu', 'B.Cu'], rnd.choice(nets)))
    return pcb, nets


def cells(pcb, cfg):
    coord = GridCoord(cfg.grid_step)
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    g0, h0 = coord.to_grid(x0, y0)
    g1, h1 = coord.to_grid(x1, y1)
    return [(gx, gy) for gx in range(g0 - 2, g1 + 3) for gy in range(h0 - 2, h1 + 3)]


def main():
    pcb, nets = board()
    same, left_out, inside = True, 0, True
    for cfg in (GridRouteConfig(track_width=0.2, clearance=0.15, via_size=0.45,
                                via_drill=0.2, grid_step=0.1, layers=['F.Cu', 'B.Cu']),
                GridRouteConfig(track_width=0.3, clearance=0.2, via_size=0.6,
                                via_drill=0.3, grid_step=0.05, layers=['F.Cu', 'B.Cu'])):
        for ex in nets[:2]:
            full = build_via_obstacle_map(pcb, cfg, ex, verbose=False)
            only = build_via_obstacle_map(pcb, cfg, ex, verbose=False,
                                          keepout_track_cells=False)
            for gx, gy in cells(pcb, cfg):
                if full.is_via_blocked(gx, gy) != only.is_via_blocked(gx, gy):
                    same = False
                    break
                for li in range(2):
                    a, b = full.is_blocked(gx, gy, li), only.is_blocked(gx, gy, li)
                    if a != b:
                        left_out += 1
                        if b and not a:
                            inside = False
            if not same:
                break
    check("1: the via-only map blocks every via site the full map blocks, no more",
          same)
    check("2: track cells are left out, and none is added", left_out > 1000 and inside,
          f"{left_out} track cells left out")

    cfg = GridRouteConfig(track_width=0.2, clearance=0.15, via_size=0.45,
                          via_drill=0.2, grid_step=0.1, layers=['F.Cu', 'B.Cu'])
    shared = ppt.SharedViaMaps(pcb, nets[0])
    m = None
    for _ in range(ppt.SharedViaMaps._REUSE_THRESHOLD):
        m = shared.get(cfg)
    full = build_via_obstacle_map(pcb, cfg, nets[0], verbose=False)
    ok3 = m is not None and all(m.is_via_blocked(gx, gy) == full.is_via_blocked(gx, gy)
                                for gx, gy in cells(pcb, cfg))
    check("3: the shared map's via sites are a full build's", ok3)

    if FAILS:
        print(f"\nFAILED: {FAILS}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
