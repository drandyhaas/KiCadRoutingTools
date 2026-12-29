#!/usr/bin/env python3
"""A search whose answer is the path alone (GridRouteConfig.island_first, set by the net rescue on its rungs' route
calls) answers "no route" as soon as either side has run out of states, instead of spending the whole budget searching
from the other side -- and gives the same answer as the two full searches it stands for.

  python3 tests/test_rescue_island_first.py

Grid level (single_ended_routing._probe_route_with_frontier_once, both direction probes run to their budget):

1. the target in a walled room, the source outside: no route either way, and the island-first search spends less
   than one full search's budget, where the old order spent that budget searching from the source first;
1b. the same with the source in the room, a seed on either side: nothing but its own search tells which side is shut in,
   so the two are asked in turn, and the answer costs a fraction of a budget here too;
2. control, the room with a door: both orders find the same path;
3. a wide track whose source seed cannot be entered (a foreign cell inside its own disc; its only move out is a via):
   the search from the target cannot reach that seed and runs out of states, yet the source reaches the target. Both
   orders find the same path, because the island's search also aims at the states a move takes the search to from
   such a seed. (3c is the control: aimed at the seed alone, the island's search runs out of states without reaching
   it, so a search that stopped there would answer "no route" wrongly.)

Rescue level (net_rescue.rescue_failed_nets on a pad walled in a corridor closed at both ends):

4. every rung's route call is island-first, the net is left unchanged as before, and the rescue's searches take
   fewer iterations than the same rescue with island_first off.

5. a search over the ground of other routes that is only priced (GridRouteConfig.priced_ground, set by net_rescue._price_lifted) asks
   the first side's whole search after the cheapest turns: in the scenes 1, 2 and 3 it gives the same answer; where there is a
   way it takes fewer steps, and where there is none no search is run twice.

Checks 1 and 4 fail on a tree without island_first, 1b on one that asks the side with fewer seeds for its whole budget
first, and 3 on one whose island search aims at the other side's seeds alone; 2 and 3c are controls.
"""
import contextlib
import io
import os
import sys
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

from grid_router import GridObstacleMap, GridRouter                     # noqa: E402
from routing_config import GridRouteConfig                              # noqa: E402

import single_ended_routing as ser                                      # noqa: E402

BAD = []
N = [0]
BUDGET = 10000                # a full search's budget (static: at most 10k never earns dynamic tranches)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def config(island_first):
    c = GridRouteConfig()
    c.layers = ['F.Cu', 'B.Cu']
    c.max_iterations = BUDGET
    c.max_probe_iterations = 20
    # (set as an attribute, so a tree without the field runs the old order and fails the checks)
    c.island_first = island_first
    return c


def ring(obs, x0, y0, x1, y1, door=None):
    """block the square ring x0..x1, y0..y1 on both layers; `door`: a cell of it left open on layer 0"""
    for L in (0, 1):
        for x in range(x0, x1 + 1):
            for y in (y0, y1):
                if (x, y, L) != door:
                    obs.add_blocked_cell(x, y, L)
        for y in range(y0 + 1, y1):
            for x in (x0, x1):
                if (x, y, L) != door:
                    obs.add_blocked_cell(x, y, L)


def probe(obs, src, tgt, island_first, margin=0.0, priced=False):
    c = config(island_first)
    c.priced_ground = priced
    router = GridRouter(via_cost=c.via_cost_units(), h_weight=c.heuristic_weight,
                        layer_costs=c.get_layer_costs())
    with contextlib.redirect_stdout(io.StringIO()):
        return ser._probe_route_with_frontier_once(router, obs, src, tgt, c, track_margin=margin)


def grid_checks():
    # 1. the target walled in a room on both layers, the source far outside it, a large board round both
    obs = GridObstacleMap(2)
    ring(obs, -120, -120, 120, 120)
    ring(obs, 48, -12, 72, 12)
    src, tgt = [(-60, 0, 0)], [(60, 0, 0)]
    new = probe(obs, src, tgt, True)
    old = probe(obs, src, tgt, False)
    check('1. walled-in target: no route in either order', new[0] is None and old[0] is None,
          f'island-first {new[0] is not None}, old order {old[0] is not None}')
    check("1. ...island-first answers within one full search's budget", new[1] < BUDGET,
          f'{new[1]} iterations, budget {BUDGET}')
    check('1. ...where the old order spent that budget from the source first', old[1] >= BUDGET,
          f'{old[1]} iterations')

    obs = GridObstacleMap(2)
    ring(obs, -120, -120, 120, 120)
    ring(obs, 54, -6, 66, 6)
    back = probe(obs, tgt, src, True)
    check('1b. walled-in source, as many seeds on either side: no route', back[0] is None)
    check("1b. ...answered within half a full search's budget", back[1] < BUDGET / 2, f'{back[1]} iterations, budget {BUDGET}')

    # 2. control: the same room with a door on layer 0, on the far side
    obs = GridObstacleMap(2)
    ring(obs, -120, -120, 120, 120)
    ring(obs, 48, -12, 72, 12, door=(72, 0, 0))
    new = probe(obs, src, tgt, True)
    old = probe(obs, src, tgt, False)
    check('2. control, a door in the room: both orders find the same path',
          new[0] is not None and new[0] == old[0] and new[4] == old[4],
          f'island-first {new[0] is not None} (reversed {new[4]}), old order {old[0] is not None} '
          f'(reversed {old[4]})')

    # 3. a wide track (1.5 cells either side); the source seed has a foreign cell beside it on layer 0, inside its
    # own disc, so the source can leave only by a via, and no search can enter it on layer 0. A small board, so a
    # search that cannot reach its aim runs out of states within the budget.
    obs = GridObstacleMap(2)
    ring(obs, -24, -24, 24, 24)
    obs.add_blocked_cell(-17, 0, 0)
    src, tgt = [(-18, 0, 0)], [(18, 0, 0)]
    m = [1.5, 1.5]
    new = probe(obs, src, tgt, True, m)
    old = probe(obs, src, tgt, False, m)
    check('3. a source seed only a via leaves: the old order finds a path', old[0] is not None)
    check('3. ...and island-first finds the same path', new[0] is not None and new[0] == old[0] and new[4] == old[4],
          f'island-first {new[0] is not None}')
    c = config(False)
    router = GridRouter(via_cost=c.via_cost_units(), h_weight=c.heuristic_weight, layer_costs=c.get_layer_costs())
    p, it, _ = router.route_with_frontier(obs, tgt, src, BUDGET, track_margin=m)
    check("3c. control: aimed at the seed alone, the target's search runs out of states without reaching it",
          p is None and it < BUDGET, f'{it} iterations')


def priced_checks():
    room, small, door = GridObstacleMap(2), GridObstacleMap(2), GridObstacleMap(2)
    for obs in (room, door):
        ring(obs, -120, -120, 120, 120)
    ring(room, 48, -12, 72, 12)
    ring(door, 48, -12, 72, 12, door=(72, 0, 0))
    ring(small, -24, -24, 24, 24)
    small.add_blocked_cell(-17, 0, 0)
    scenes = [('1', room, (-60, 0, 0), (60, 0, 0), 0.0), ('2', door, (-60, 0, 0), (60, 0, 0), 0.0), ('3', small, (-18, 0, 0), (18, 0, 0), [1.5, 1.5])]
    for name, obs, a, b, m in scenes:
        got = {k: probe(obs, [a], [b], True, m, priced=k) for k in (False, True)}
        check(f'5. priced ground, scene {name}: the same answer', got[True][0] == got[False][0] and got[True][4] == got[False][4], [g[0] is not None for g in got.values()])
        if name == '2':
            check('5. ...in fewer steps where there is a way', got[True][0] is not None and got[True][1] < got[False][1], (got[True][1], got[False][1]))


def rescue_checks():
    import test_rescue_fit_window as fw
    calls = []
    real = ser.route_net_with_obstacles

    def spy(force_off):
        def f(pcb, net_id, cfg, *a, **kw):
            calls.append(bool(getattr(cfg, 'island_first', False)))
            if force_off:
                cfg = replace(cfg, island_first=False) if hasattr(cfg, 'island_first') else cfg
            r = real(pcb, net_id, cfg, *a, **kw)
            its[0] += int((r or {}).get('iterations') or 0)
            return r
        return f

    out = {}
    for force_off in (False, True):
        calls.clear()
        its = [0]
        ser.route_net_with_obstacles = spy(force_off)
        try:
            s, mine, walls, _asked, pcb, _log = fw.rescue(None)
        finally:
            ser.route_net_with_obstacles = real
        out[force_off] = (s and s.get('unchanged'), len(mine), its[0], list(calls))
    on, off = out[False], out[True]
    check("4. the rescue's rung searches are island-first", bool(on[3]) and all(on[3]),
          f'{len(on[3])} route call(s), island_first {sorted(set(on[3]))}')
    check('4. ...a pad walled in on both layers: the net is left unchanged, as with island_first off',
          on[0] == ['N'] and off[0] == ['N'] and on[1] == off[1] == 0, f'on {on[:2]}, off {off[:2]}')
    check('4. ...in fewer search iterations', on[2] < off[2], f'island-first {on[2]}, off {off[2]}')


def main():
    grid_checks()
    priced_checks()
    rescue_checks()
    print(f"{N[0] - len(BAD)}/{N[0]} checks passed")
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
