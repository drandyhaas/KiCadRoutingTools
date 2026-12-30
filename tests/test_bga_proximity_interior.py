#!/usr/bin/env python3
"""BGA proximity cost must cover the zone INTERIOR, not just the outside ring.

Historically the BGA proximity stamp skipped courtyard-interior cells as
"already blocked" (true when set_bga_zone hard-blocked the whole rectangle).
Once allowed_cells windows could unblock cells INSIDE the zone (endpoint
windows, the #189 via-in-pad unblock), those windows carried ZERO proximity
cost while the ring just outside carried full cost - so the router preferred
dropping vias inside the escape window under the BGA, sealing escape capacity
for later nets (the "free-via-in-allowed-window hole").

Targets the LIVE production path (soft-knobs review B1):
compute_bga_proximity_cost_cells emits [layer, gx, gy, cost] rows that ride
track_proximity_cache[BGA_PROXIMITY_CACHE_KEY] and are merged into the LAYER
proximity map on every prepare (the old base-map add_bga_proximity_costs stamp
was wiped before every single-ended net and is deleted).

This test asserts:
  1. interior cells carry the full edge-tier cost (dist=0 in the falloff),
     on every layer,
  2. the exterior ring falloff is unchanged (edge -> 0 at radius),
  3. the cost is a preference, not a block: an allowed cell inside the zone
     stays via-placeable,
  4. bga_proximity_cost = 0 emits NO rows (0 = off),
  5. zones of their own radii that overlap: each cell of each layer costs what
     the dearest of them asks there, worked out here a cell at a time; and the
     field is held once, not once for each layer.

    python3 tests/test_bga_proximity_interior.py
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))  # #522
sys.path.insert(0, os.path.join(REPO, 'py_tools'))  # #522
sys.path.insert(0, os.path.join(REPO, 'rust_router'))

from routing_config import GridRouteConfig, GridCoord
from obstacle_costs import (compute_bga_proximity_cost_cells,
                            merge_track_proximity_costs,
                            BGA_PROXIMITY_CACHE_KEY)
from grid_router import GridObstacleMap


def main():
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'])
    cfg.bga_exclusion_zones = [(10.0, 10.0, 20.0, 20.0)]

    coord = GridCoord(cfg.grid_step)
    num_layers = len(cfg.layers)
    obs = GridObstacleMap(num_layers)

    # Mirror build_obstacle_map + batch_route: zone rectangle, then the cached
    # BGA cells merged into the layer proximity map (as every prepare does)
    gmin = coord.to_grid(10.0, 10.0)
    gmax = coord.to_grid(20.0, 20.0)
    obs.set_bga_zone(gmin[0], gmin[1], gmax[0], gmax[1])
    cells = compute_bga_proximity_cost_cells(cfg, num_layers)
    merge_track_proximity_costs(obs, {BGA_PROXIMITY_CACHE_KEY: cells})

    full = cfg.cell_cost(cfg.bga_proximity_cost)
    radius = cfg.bga_proximity_radius
    failures = []

    def cost_at(x, y, layer=0):
        gx, gy = coord.to_grid(x, y)
        return obs.get_layer_proximity_cost(gx, gy, layer)

    # 1. Interior cells: full edge-tier cost everywhere inside the zone,
    # replicated on every layer (the old stub stamp was all-layer)
    for name, x, y in [('center', 15.0, 15.0), ('near-corner', 10.2, 10.2),
                       ('near-edge', 19.8, 15.0)]:
        for layer in range(num_layers):
            c = cost_at(x, y, layer)
            if c != full:
                failures.append(f'interior {name} L{layer}: cost {c} != full tier {full}')

    # 2. Ring falloff unchanged: monotonic decrease from edge to zero at radius
    c_edge = cost_at(10.0 - cfg.grid_step, 15.0)
    c_mid = cost_at(10.0 - radius / 2, 15.0)
    c_beyond = cost_at(10.0 - radius - 1.0, 15.0)
    if not (full >= c_edge > c_mid > 0):
        failures.append(f'ring falloff broken: edge={c_edge} mid={c_mid} full={full}')
    if c_beyond != 0:
        failures.append(f'cost beyond radius: {c_beyond} != 0')

    # 3. Preference, not a block: an allowed cell inside the zone stays
    # via-placeable despite carrying the interior cost
    agx, agy = coord.to_grid(15.0, 15.0)
    if not obs.is_via_blocked(agx, agy):
        failures.append('zone interior should be via-blocked without allowed cell')
    obs.add_allowed_cell(agx, agy)
    if obs.is_via_blocked(agx, agy):
        failures.append('allowed cell inside zone must stay via-placeable')
    if obs.get_layer_proximity_cost(agx, agy, 0) != full:
        failures.append('allowed cell lost its interior proximity cost')

    # 4. Cost knob 0 = off: no rows emitted at all
    cfg0 = GridRouteConfig(layers=['F.Cu', 'B.Cu'])
    cfg0.bga_exclusion_zones = [(10.0, 10.0, 20.0, 20.0)]
    cfg0.bga_proximity_cost = 0.0
    if len(compute_bga_proximity_cost_cells(cfg0, num_layers)) != 0:
        failures.append('bga_proximity_cost=0 must emit no cells')

    # 5. Three zones of their own radii, two of them overlapping, one a single cell wide
    cfg3 = GridRouteConfig(layers=['F.Cu', 'In1.Cu', 'B.Cu'])
    cfg3.package_proximity_zones = zones = [(3.0, 3.0, 6.0, 5.0, 2.0), (6.5, 4.0, 8.0, 9.0, 3.1), (20.0, 3.0, 20.0, 3.0, 1.2)]
    field, got = compute_bga_proximity_cost_cells(cfg3, 3), GridObstacleMap(3)
    merge_track_proximity_costs(got, {BGA_PROXIMITY_CACHE_KEY: field})
    want, tier = {}, cfg3.cell_cost(cfg3.bga_proximity_cost)
    for x0, y0, x1, y1, r in zones:
        (gx0, gy0), (gx1, gy1), rg = coord.to_grid(x0, y0), coord.to_grid(x1, y1), coord.to_grid_dist(r)
        for gx in range(gx0 - rg, gx1 + rg + 1):
            for gy in range(gy0 - rg, gy1 + rg + 1):
                off = (max(gx0 - gx, 0, gx - gx1) ** 2 + max(gy0 - gy, 0, gy - gy1) ** 2) ** 0.5
                cost = int((1.0 - off / rg) * tier) if off <= rg else 0
                if cost > want.get((gx, gy), 0):
                    want[gx, gy] = cost
    lo, hi = coord.to_grid(0.0, 0.0), coord.to_grid(24.0, 14.0)
    wrong = sum(got.get_layer_proximity_cost(gx, gy, li) != want.get((gx, gy), 0)
                for li in range(3) for gx in range(lo[0], hi[0]) for gy in range(lo[1], hi[1]))
    if wrong or len(field) != 3 * len(want):
        failures.append(f'{wrong} cells of three overlapping zones cost another price, {len(field)} rows for {len(want)} cells')
    if field.nbytes > 12 * len(want):
        failures.append(f'the field is held more than once: {field.nbytes} bytes for {len(want)} cells')

    if failures:
        for f in failures:
            print(f'FAIL: {f}')
        return 1
    print(f'PASS: interior stamped at full tier ({full}) on all layers, ring '
          f'falloff intact, allowed cells stay placeable, cost 0 = off, the dearest of several zones at each cell')
    return 0


if __name__ == '__main__':
    sys.exit(main())
