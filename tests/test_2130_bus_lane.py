#!/usr/bin/env python3
"""A bus member's lane is the same lane on every route of it (py_router/lane_price.py).

  python3 tests/test_2130_bus_lane.py

1. The lane's free half-width, half the bus's own width, reaches every config a member is routed with. It is recorded
   once per bus (lane_price.record_bus_lane_free) on the run's config, and a member is routed on a COPY of it where
   the member has its own via (#530: single_ended_routing._per_net_via_config), its own layer costs (the plan and
   power-layer configs) or a track ban (net_keepouts.config_for_nets). Each copy must price the lane as the run's
   config does -- as a multipoint member's main, routed on the run's config, is priced. A width kept as an attribute
   set on the config, and not as a field of it, is dropped by dataclasses.replace: the member's lane was then free
   0.2 mm about the corridor instead of half the bus.
2. The lane is a point a cell, whichever path it came from (bus_detection.bus_lane_context). The router prices a cell
   by its distance to the lane's POINTS; the reroute loop keeps a routed neighbour's path as its corners alone
   (routed_net_paths, and the main loop's retry path), and a lane of corners is a lane only near them -- every cell of
   the neighbour's straight runs between them cost the full price.
"""
import copy
import dataclasses
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def bus_and_config():
    from bus_detection import BusGroup
    from routing_config import GridRouteConfig
    # four members: their sources 3 mm apart end to end, their targets 1 mm -- the bus is 1.5 mm wide about the
    # corridor (wider than its four tracks side by side, 4 x 0.4 / 2 = 0.8 mm)
    bus = BusGroup(name='B', net_ids=[2, 3, 4, 5],
                   source_positions=[(10.0, 10.0), (11.0, 10.0), (12.0, 10.0), (13.0, 10.0)],
                   target_positions=[(10.0, 40.0), (10.3, 40.0), (10.6, 40.0), (11.0, 40.0)])
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, grid_step=0.1,
                          via_size=0.6, via_drill=0.3, bus_enabled=True,
                          net_via_sizes={2: (0.45, 0.2)})        # member 2's class has its own via (#530)
    return bus, cfg


def free_width_reaches_every_copy():
    print('1. the free half-width reaches every config a member is routed with')
    from lane_price import record_bus_lane_free, lane_terms
    from single_ended_routing import _per_net_via_config
    from routing_config import GridRouteConfig
    bus, cfg = bus_and_config()
    free = record_bus_lane_free(cfg, bus)
    check('the bus is 1.5 mm wide about its corridor', abs(free - 1.5) < 1e-9, f'{free}')
    lane = [(100 + i, 100, 0) for i in range(300)]
    want = lane_terms(cfg, 2, lane)
    check('the run config prices the lane free 15 cells about it', want[0] == 15, f'{want}')
    per = _per_net_via_config(cfg, None, 2)
    check('(member 2 routes on a copy with its own via -- the #530 clone this test is about)',
          per is not cfg and per.via_size == 0.45, f'via {per.via_size}')
    check('...and that copy prices the lane as the run config does',
          lane_terms(per, 2, lane) == want, f'{lane_terms(per, 2, lane)} vs {want}')
    costs = dataclasses.replace(cfg, layer_costs=[1.0, 3.0])     # plan_layer_config / power_layer_config
    check('a copy with its own layer costs keeps the free width',
          lane_terms(costs, 2, lane)[0] == want[0], f'{lane_terms(costs, 2, lane)}')
    banned = copy.copy(cfg)                                       # net_keepouts.config_for_nets
    check('a shallow copy (a track ban) keeps it', lane_terms(banned, 2, lane)[0] == want[0])
    other = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1)
    check('a run with no bus prices a lane at the default 0.2 mm (2 cells)', lane_terms(other, 2, lane)[0] == 2,
          f'{lane_terms(other, 2, lane)}')


def lane_is_a_point_a_cell():
    print('2. the lane is a point a cell, whichever path it came from')
    from bus_detection import bus_lane_context
    from bus_corridor import _sample_dense
    from bresenham_utils import walk_line
    bus, _cfg = bus_and_config()
    groups = {n: bus for n in bus.net_ids}
    # member 2's routed path as the reroute loop keeps it: its corners, a via at (50, 0)
    corners = [(0, 0, 0), (50, 0, 0), (50, 0, 1), (50, 40, 1), (80, 70, 1)]
    lane, rev = bus_lane_context(3, groups, {}, {2: corners})
    gaps = [(a, b) for a, b in zip(lane or [], (lane or [])[1:])
            if a[2] == b[2] and max(abs(a[0] - b[0]), abs(a[1] - b[1])) > 1]
    check("a neighbour's corners come back with no gap between two points on one layer",
          bool(lane) and not gaps, f'{len(lane or [])} points, gaps {gaps[:3]}')
    cells = set(lane or [])
    runs = [(a, b) for a, b in zip(corners, corners[1:]) if a[2] == b[2]]
    missing = [(x, y, a[2]) for a, b in runs for x, y in walk_line(a[0], a[1], b[0], b[1])
               if (x, y, a[2]) not in cells]
    check('...every cell of its straight runs is a lane point', not missing, f'{len(missing)} missing')
    check('...the via is kept, on both layers', (50, 0, 0) in cells and (50, 0, 1) in cells)
    check('...from the same first point to the same last', bool(lane) and lane[0] == corners[0]
          and lane[-1] == corners[-1])
    corridor = _sample_dense(corners)                          # a planned corridor is a point a cell already
    got, _ = bus_lane_context(3, groups, {'B': corridor}, {2: corners})
    check('a planned corridor comes back as it was, ahead of the neighbour', got == corridor)
    check('a net in no bus has no lane', bus_lane_context(9, groups, {'B': corridor}, {2: corners}) == (None, False))


if __name__ == '__main__':
    free_width_reaches_every_copy()
    lane_is_a_point_a_cell()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    sys.exit(1 if BAD else 0)
