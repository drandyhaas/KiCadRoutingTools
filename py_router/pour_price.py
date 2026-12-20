"""THE PLANE PRICE WHERE THE POURS ARE (route.py's single-net search and its planner).

A run prices an inner layer above a plain layer (--layer-costs above 1) because a pour is on it: the chain's
planes after a bus step (autoroute.costs_after_bus) and the bus step's router buses (route_bus, PLANE_FALLBACK_COST).
A track there cuts the pour. But where the layer's pours are LOCAL -- regions round their own pads, the rest of the
layer bare -- a track beside them cuts nothing, and pricing the whole layer sends every net off it. So such a layer
pays its price only where a step stands inside the outline of a pour on it (the outline as drawn: the fill is poured
round the tracks either way):

- the grid router: the layer at a plain layer's cost, and its cells inside the outlines priced on the obstacle map
  as static region costs (GridObstacleMap.set_layer_region_cost_batch: (price - 1) x a straight step, a step into
  the cell or a via landing on it paying it; every clone of the map keeps it);
- the planner (plan_together): the layer at a plain layer's cost, and its cells inside the outlines starting with
  (price - 1) of history, so a step there costs the price.

A layer whose pours cover every place the board's pours cover anywhere (one net's sheet, or a split of the whole
layer) is priced as before: inside its outlines is everywhere a track may stand. A forbidden layer (a negative
cost) stays forbidden, and an outer layer's pour is a fill round the routing, priced as the run asks. A run with no
such layer routes exactly as before."""
import contextlib
import io
import sys
import weakref

import numpy as np

#: what a straight step of the grid router costs (its ORTHO_COST): a priced cell is charged (price - 1) of it
STEP_COST = 1000

_CACHE = weakref.WeakKeyDictionary()


def _outlines(pcb_data, layer):
    """the union of the outlines of the pours on `layer` (shapely), or None"""
    import shapely
    from shapely.geometry import Polygon
    from kicad_parser import pour_zones
    polys = [Polygon(z.polygon).buffer(0) for z in pour_zones(getattr(pcb_data, 'zones', None) or ())
             if z.layer == layer and not getattr(z, 'in_footprint', False) and getattr(z, 'net_name', None)
             and len(z.polygon or ()) >= 3]
    polys = [p for p in polys if not p.is_empty]
    return shapely.union_all(polys) if polys else None


def priced_cells(pcb_data, config):
    """(rows, priced) for the run `config` on the board `pcb_data`: `priced` {layer index: its price} of every inner
    layer the run prices above 1 whose pours do not cover what the board's pours cover anywhere, and `rows` an int32
    (N, 4) array [layer index, gx, gy, (price - 1) x STEP_COST] of the grid cells inside those layers' pour outlines
    -- (None, {}) when there is none. Cached per board and run."""
    layers = list(config.layers)
    costs = list(config.layer_costs or ())
    key = (round(float(config.grid_step), 9), tuple(layers), tuple(float(c) for c in costs))
    try:
        per = _CACHE.setdefault(pcb_data, {})
    except TypeError:
        per = {}
    if key in per:
        return per[key]
    cu = list(getattr(getattr(pcb_data, 'board_info', None), 'copper_layers', None) or layers)
    outer = {cu[0], cu[-1]} if cu else set()
    cand = [(i, L, float(costs[i])) for i, L in enumerate(layers)
            if i < len(costs) and float(costs[i]) > 1.0 and L not in outer]
    got = (None, {})
    if cand:
        import shapely
        refs = [g for g in (_outlines(pcb_data, L) for L in cu if L not in outer) if g is not None]
        ref = shapely.union_all(refs) if refs else None
        step = float(config.grid_step)
        rows, priced = [], {}
        for i, L, c in cand:
            u = _outlines(pcb_data, L)
            if u is None or ref is None:
                continue
            # (a layer whose pours cover what every pour covers -- a sheet -- is priced as before)
            if ref.difference(u).area < step * step:
                continue
            x0, y0, x1, y1 = u.bounds
            gx = np.arange(int(np.floor(x0 / step)), int(np.ceil(x1 / step)) + 1)
            gy = np.arange(int(np.floor(y0 / step)), int(np.ceil(y1 / step)) + 1)
            GX, GY = np.meshgrid(gx, gy)
            GX, GY = GX.ravel(), GY.ravel()
            inside = shapely.intersects_xy(u, GX * step, GY * step)
            if not inside.any():
                continue
            cost = int(round((c - 1.0) * STEP_COST))
            r = np.empty((int(inside.sum()), 4), dtype=np.int32)
            r[:, 0], r[:, 1], r[:, 2], r[:, 3] = i, GX[inside], GY[inside], cost
            rows.append(r)
            priced[i] = c
        if rows:
            got = (np.ascontiguousarray(np.concatenate(rows)), priced)
            with contextlib.redirect_stdout(sys.stderr):
                print('  Pour price: ' + ', '.join(f'{layers[i]} at {c:g} only inside its pours ({int((r[:, 0] == i).sum())} '
                                                   f'cell(s)), a plain layer elsewhere'
                                                   for i, c in priced.items() for r in [got[0]]), flush=True)
    per[key] = got
    return got


def router_layer_costs(config, pcb_data, obstacles):
    """the grid router's layer costs for a search on `obstacles` (config.get_layer_costs()): a layer priced only
    inside its pours (priced_cells) at a plain layer's, and its cells priced on the map -- stamped once, a clone
    keeping them"""
    costs = config.get_layer_costs()
    rows, priced = priced_cells(pcb_data, config)
    if rows is None:
        return costs
    r0 = rows[0]
    if obstacles.get_layer_region_cost(int(r0[1]), int(r0[2]), int(r0[0])) < int(r0[3]):
        obstacles.set_layer_region_cost_batch(rows)
    return [1000 if i in priced else c for i, c in enumerate(costs)]
