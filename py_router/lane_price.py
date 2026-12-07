"""The price of leaving a net's lane.

A net may be given a LANE -- the way it is to keep to: a bus member's corridor
(or the path of the member routed before it), a plan's way for the net
(global_plan), a pair leg's partner. The router charges for each cell entered
OFF the lane (GridRouter lane_free / lane_ramp / lane_prices, set_lane_path):
free within `free` of the lane on the lane's own layer there, rising over `ramp`
to the full price, which every cell farther off costs on every layer.

A price for leaving, never a reward for keeping to it. The search is weighted
(f = g + w h, h at the full step price): a discount along a lane lowers g there
and leaves w h as it was, so a lane that bends from the straight line loses to
the straight line at every step, whatever the discount. A price off the lane
raises g on the straight line instead, and the lane is taken.

The full price is RELATIVE to a step on the lane: a step off it costs
1 + lane_cost times a step on the lane's dearest layer, whichever layer it is
taken on -- a lane on a layer that costs more than another is not undersold by
the cheaper layer's steps beside it.
"""
import env_knobs
import routing_defaults as defaults


def lane_cost(config=None):
    """what a step off a net's lane costs, in steps on the lane (KICAD_GLOBAL_PLAN_LANE_COST, else the default)"""
    return env_knobs.GLOBAL_PLAN.get('lane_cost', 0) or defaults.LANE_COST


def dense_lane(path):
    """`path` [(gx, gy, layer)] as a lane, a point a cell: every grid cell between two consecutive points on one
    layer, a change of layer kept as two points at one place. The router prices a cell by its distance to the lane's
    POINTS, so a path given as its corners alone -- a route's simplified path, as the reroute loop keeps it -- would be
    a lane only near its corners and full price between them. A path that is a point a cell already comes back as it
    was."""
    if not path:
        return path
    from bresenham_utils import walk_line
    out = []

    def add(p):
        if not out or out[-1] != p:
            out.append(p)
    x0, y0, l0 = path[0]
    add((int(x0), int(y0), int(l0)))
    for a, b in zip(path, path[1:]):
        x1, y1, l1 = (int(v) for v in a)
        x2, y2, l2 = (int(v) for v in b)
        for gx, gy in walk_line(x1, y1, x2, y2):
            add((gx, gy, l1))
        add((x2, y2, l2))
    return out


def record_bus_lane_free(config, bus):
    """Record a bus's free half-width for each of its members in config.lane_free_mm (mm): the members share one lane,
    the group's corridor, and are priced for leaving the BUS, not for standing in it -- free about the corridor half
    the bus's own width (its tracks side by side), or half the spread of its ends where they stand wider apart."""
    def _half(pts):
        if not pts:
            return 0.0
        return max(max(p[0] for p in pts) - min(p[0] for p in pts),
                   max(p[1] for p in pts) - min(p[1] for p in pts)) / 2.0
    free = max(bus.count * (config.track_width + config.clearance) / 2.0,
               _half(bus.source_positions), _half(bus.target_positions))
    for nid in bus.net_ids:
        config.lane_free_mm[nid] = free
    return free


def lane_terms(config, net_id, lane_path, cost=None, free_mm=None, ramp_mm=None):
    """(lane_free, lane_ramp, lane_prices) for GridRouter, for the net `net_id` routed along `lane_path`
    [(gx, gy, layer index)] -- grid units, and the full price a cell off the lane costs per layer (cost units, 0 on a
    layer the run does not route on). (0, 0, None) with no lane.

    The free half-width is the widest of the default, the plan's (KICAD_GLOBAL_PLAN_LANE_FREE) and the net's own
    (config.lane_free_mm, where a lane is shared: a bus's corridor is its members' together, half the bus wide)."""
    if not lane_path:
        return 0, 0, None
    k = env_knobs.GLOBAL_PLAN
    price = lane_cost(config) if cost is None else cost
    g = config.grid_step
    if free_mm is None:
        free_mm = max(k.get('lane_free', defaults.LANE_FREE),
                      (getattr(config, 'lane_free_mm', None) or {}).get(net_id, 0.0))
    if ramp_mm is None:
        ramp_mm = k.get('lane_ramp', defaults.LANE_RAMP)
    costs = [c / 1000.0 for c in config.get_layer_costs()]          # (1.0 a plain layer; negative: not routed on)
    on = {p[2] for p in lane_path}
    c_way = max([costs[li] for li in on if li < len(costs) and costs[li] > 0] or [1.0])
    prices = [int(round(1000 * max((1.0 + price) * c_way - c, 0.0))) if c > 0 else 0 for c in costs]
    return int(round(free_mm / g)), max(1, int(round(ramp_mm / g))), prices
