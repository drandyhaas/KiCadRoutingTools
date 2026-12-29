#!/usr/bin/env python3
"""The search's via stamp is exact (obstacle_map.via_keepout_cells): from the via's true centre, the track reach
grown only by what a step tested on its end cell can cut past a point -- sqrt(reach^2 + step^2/2) -- never rounded
up to whole cells, given a quarter cell, or grown by the via's offset from its cell.

1. THE PASSAGE (the reason). Two other nets' vias 0.8 mm apart -- a ball array's field -- with 0.45 mm vias, a
   0.1 mm track at 0.1 mm clearance: the channel between them has 0.025 mm to spare either side of its middle. On
   the single-ended search's map (add_vias_list_as_obstacles, the stamp the router lays its routed vias with) the
   grid line through the channel's middle is open, at 0.1 mm and at 0.05 mm. Before, the stamp's whole cells and
   quarter cell closed it at both grids.
2. THE WITNESS. A channel narrower than the track's need (vias 0.74 mm apart: 0.75 mm needed) stays closed. A
   channel whose middle is past the reach but inside the step allowance (vias 0.76 mm apart, its middle 0.38 mm
   from each, the reach 0.375 mm, the allowance's 0.3816 mm at 0.1 mm) stays closed at 0.1 mm -- a diagonal step
   through it would cut 0.4 um under the clearance -- and opens at 0.05 mm (allowance 0.3767 mm).
3. THE INVARIANT (the router never lays what the checker flags). Vias at every sub-cell phase (a 5 x 5 sweep), grids 0.1
   and 0.05, three via/clearance/track sets: every step the search accepts between two cells on the real map
   (is_blocked on its end cell for the base track; GridObstacleMap.segment_blocked at the router's own track
   margin, track_margins_for_width, for wider tracks) keeps the track's edge at least the clearance from the via.
4. The twins: the via a route lays and its rip-up remove leave the map empty (add/remove ref-count symmetry);
   a pair's centreline map (extra_clearance > 0) keeps its whole-cell disc.
"""
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
from grid_router import GridObstacleMap                                     # noqa: E402
from kicad_parser import Via                                                # noqa: E402
from routing_config import GridRouteConfig, GridCoord                       # noqa: E402
from obstacle_map import (add_vias_list_as_obstacles, remove_vias_list_from_obstacles,   # noqa: E402
                          via_keepout_cells, via_keepout_reach)

FAILS = []
LAYERS = ['F.Cu', 'B.Cu']


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def cfg(grid, track=0.1, clearance=0.1, via=0.45, drill=0.2):
    return GridRouteConfig(layers=LAYERS, track_width=track, clearance=clearance, grid_step=grid,
                           via_size=via, via_drill=drill, hole_to_hole_clearance=0.0)


def via(x, y, net, size=0.45, drill=0.2):
    return Via(x=x, y=y, size=size, drill=drill, layers=['F.Cu', 'B.Cu'], net_id=net)


def channel_open(grid, spacing, x0=10.0, y0=10.0):
    """Two vias SPACING apart along x, their middle on the grid line x0: is that line's cell between them open?"""
    c = cfg(grid)
    m = GridObstacleMap(len(LAYERS))
    add_vias_list_as_obstacles(m, [via(x0 - spacing / 2, y0, 1), via(x0 + spacing / 2, y0, 2)], c)
    gx, gy = round(x0 / grid), round(y0 / grid)
    return not m.is_blocked(gx, gy, 0)


def test_passage():
    print("the passage between two vias 0.8 mm apart")
    for g in (0.1, 0.05):
        check(f"at {g} mm the line through the channel's middle is open", channel_open(g, 0.8))


def test_witness():
    print("the witness: what the track needs stays closed")
    for g in (0.1, 0.05):
        check(f"vias 0.74 mm apart (0.75 needed): closed at {g} mm", not channel_open(g, 0.74))
    check("vias 0.76 mm apart, the middle inside the step allowance at 0.1 mm: closed", not channel_open(0.1, 0.76))
    check("...and outside it at 0.05 mm: open", channel_open(0.05, 0.76))


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def test_invariant():
    print("the invariant: every step the search accepts keeps the clearance from the via")
    rnd = random.Random(7)
    dirs = [(1, 0), (0, 1), (1, 1), (1, -1), (-1, 0), (0, -1), (-1, -1), (-1, 1)]
    for grid in (0.1, 0.05):
        for via_d, clr, trk in ((0.45, 0.1, 0.1), (0.45, 0.09, 0.15), (0.3, 0.09, 0.09)):
            for width in (trk, 0.2, 0.3):
                c = cfg(grid, track=trk, clearance=clr, via=via_d)
                margin = c.track_margins_for_width(width)[0] if width > trk else 0.0
                need = via_d / 2 + clr + width / 2
                worst, steps = 0.0, 0
                for fx, fy in [(i / 5.0 - 0.4 + rnd.uniform(-0.05, 0.05), j / 5.0 - 0.4 + rnd.uniform(-0.05, 0.05))
                               for i in range(5) for j in range(5)]:
                    vx, vy = 5.0 + fx * grid, 5.0 + fy * grid       # (every sub-cell phase, a 5 x 5 sweep)
                    m = GridObstacleMap(len(LAYERS))
                    add_vias_list_as_obstacles(m, [via(vx, vy, 1, size=via_d)], c)
                    n = int(math.ceil((need + 2 * grid) / grid)) + 2
                    cx, cy = round(vx / grid), round(vy / grid)
                    for ax in range(cx - n, cx + n + 1):
                        for ay in range(cy - n, cy + n + 1):
                            for dx, dy in dirs:
                                bx, by = ax + dx, ay + dy
                                if m.is_blocked(ax, ay, 0) or m.is_blocked(bx, by, 0):
                                    continue
                                if margin > 0 and m.segment_blocked(ax, ay, bx, by, 0, margin):
                                    continue
                                steps += 1
                                d = _seg_dist(vx, vy, ax * grid, ay * grid, bx * grid, by * grid)
                                worst = max(worst, need - d)
                check(f"grid {grid}, via {via_d}, clearance {clr}, track {trk}, width {width} (margin "
                      f"{margin:g}): {steps} accepted steps, none under the clearance",
                      steps > 0 and worst <= 1e-9, f"worst {worst * 1000:.3f} um")


def test_twins():
    print("the twins: a routed via's add and its rip-up remove; a pair map's disc")
    for grid in (0.1, 0.05):
        c = cfg(grid)
        m = GridObstacleMap(len(LAYERS))
        vs = [via(3.0137, 4.0219, 1), via(3.4, 4.0, 2), via(3.8061, 4.4093, 3)]
        add_vias_list_as_obstacles(m, vs, c)
        before = m.get_stats()
        remove_vias_list_from_obstacles(m, vs, c)
        after = m.get_stats()
        check(f"grid {grid}: add then remove leaves the map empty", after == GridObstacleMap(len(LAYERS)).get_stats()
              and before != after, f"{before} -> {after}")
    c = cfg(0.1)
    coord = GridCoord(0.1)
    v = via(3.0137, 4.0219, 1)
    reach = via_keepout_reach(v, c, c.clearance, 0.05)
    rows, _vc = via_keepout_cells(v, coord, 2, reach, LAYERS, pair_margin=0.25)
    gx, gy = coord.to_grid(v.x, v.y)
    off = math.hypot(v.x - gx * 0.1, v.y - gy * 0.1) / 0.1
    radius = math.ceil(reach[0][0] / 0.1) + 0.25 + off
    want = {(gx + i, gy + j) for i in range(-8, 9) for j in range(-8, 9) if i * i + j * j <= radius ** 2}
    check("a pair's centreline map keeps the whole-cell disc round the via's cell",
          {tuple(x) for x in rows[0][1]} == want)


def main():
    test_passage()
    test_witness()
    test_invariant()
    test_twins()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)} check(s)")
        return 1
    print("\nAll checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
