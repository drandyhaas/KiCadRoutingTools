#!/usr/bin/env python3
"""A search of which only the path is read (GridRouteConfig.path_only, set by the net rescue on its rungs' route calls, by the
whole-net retries and by a route's legs) asks the map whether there is a way at all before a whole search looks for one -- and
gives the same answer as the two whole searches it stands for.

  python3 tests/test_path_only_search.py

Grid level (single_ended_routing._probe_route_with_frontier_once, both direction probes run to their budget):

1. the target in a walled room, the source outside, and the other way round: no route either way, said after the two probes
   alone; a search whose frontier is read goes through the walled side's ground to its end, whichever side that is, hands
   over what closes it, and counts that side as the one that ended first -- where it spent a whole budget from the open side;
2. control, the room with a door: both find the same path;
3. a wide track whose source seed cannot be entered (a foreign cell inside its own disc; its only move out is a via): the
   search from the target cannot reach that seed, yet the source reaches the target. Both find the same path.

Rescue level (net_rescue.rescue_failed_nets on a pad walled in a corridor closed at both ends):

4. every rung's route call is path_only, the net is left unchanged as before, and the rescue's searches take fewer
   iterations than the same rescue with path_only off.

5. a compiled router without that question is told as too old, with what to do about it.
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

import open_ground                                                      # noqa: E402
import single_ended_routing as ser                                      # noqa: E402

BAD = []
N = [0]
BUDGET = 10000                # a full search's budget (static: at most 10k never earns dynamic tranches)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def config(path_only):
    c = GridRouteConfig()
    c.layers = ['F.Cu', 'B.Cu']
    c.max_iterations = BUDGET
    c.max_probe_iterations = 20
    # (set as an attribute, so a tree without the field runs the old order and fails the checks)
    c.path_only = path_only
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


def probe(obs, src, tgt, path_only, margin=0.0):
    c = config(path_only)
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
    probes = 2 * config(True).max_probe_iterations
    for what, a, b in (('target', src, tgt), ('source', tgt, src)):
        new, old = probe(obs, a, b, True), probe(obs, a, b, False)
        check(f'1. walled-in {what}: no route, its frontier read or not', new[0] is None and old[0] is None, f'path only {new[0] is not None}, read {old[0] is not None}')
        check('1. ...said after the two probes', new[1] == probes, f'{new[1]} iterations')
        walled, open_ = (old[3], old[2]) if what == 'target' else (old[2], old[3])
        its, other = (old[6], old[5]) if what == 'target' else (old[5], old[6])
        check("1. ...its frontier read: the walled side's ground alone, to its end", probes < old[1] < BUDGET and isinstance(walled, ser.Rim) and not isinstance(open_, ser.Rim)
              and {(x, y) for x, y, _l in walled} <= {(x, y) for x in range(48, 73) for y in range(-12, 13) if x in (48, 72) or y in (-12, 12)}, f'{old[1]} iterations, {len(walled)} cells')
        check('1. ...and that side ended first', 0 < its < other, (its, other))

    # 2. control: the same room with a door on layer 0, on the far side
    obs = GridObstacleMap(2)
    ring(obs, -120, -120, 120, 120)
    ring(obs, 48, -12, 72, 12, door=(72, 0, 0))
    new = probe(obs, src, tgt, True)
    old = probe(obs, src, tgt, False)
    check('2. control, a door in the room: both orders find the same path',
          new[0] is not None and new[0] == old[0] and new[4] == old[4],
          f'path only {new[0] is not None} (reversed {new[4]}), old order {old[0] is not None} '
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
    check('3. ...and so does path only, the same', new[0] is not None and new[0] == old[0] and new[4] == old[4],
          f'path only {new[0] is not None}')


def rescue_checks():
    import test_rescue_fit_window as fw
    calls = []
    real = ser.route_net_with_obstacles

    def spy(force_off):
        def f(pcb, net_id, cfg, *a, **kw):
            calls.append(bool(getattr(cfg, 'path_only', False)))
            if force_off:
                cfg = replace(cfg, path_only=False) if hasattr(cfg, 'path_only') else cfg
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
    check("4. the rescue's rung searches are read for their path alone", bool(on[3]) and all(on[3]),
          f'{len(on[3])} route call(s), path_only {sorted(set(on[3]))}')
    check('4. ...a pad walled in on both layers: the net is left unchanged, as with path_only off',
          on[0] == ['N'] and off[0] == ['N'] and on[1] == off[1] == 0, f'on {on[:2]}, off {off[:2]}')
    check('4. ...in fewer search iterations', on[2] < off[2], f'path only {on[2]}, off {off[2]}')


def older_router():
    import grid_router
    had = grid_router.ground_between
    del grid_router.ground_between
    try:
        open_ground.between(GridObstacleMap(1), [(0, 0, 0)], [(1, 0, 0)], [1000])
        said = 'nothing'
    except ImportError as e:
        said = str(e)
    finally:
        grid_router.ground_between = had
    check('5. a router without the question: older than the checkout, build it', 'older' in said and 'build_router.py' in said, said)


def main():
    grid_checks()
    rescue_checks()
    older_router()
    print(f"{N[0] - len(BAD)}/{N[0]} checks passed")
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
