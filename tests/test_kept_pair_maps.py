#!/usr/bin/env python3
"""THE MAP A PAIR IS ROUTED ON BEGINS WITH ONE THAT IS KEPT (routing_context._with_routed): the base map with the copper of all routed nets, the return
vias and what it costs to go along a routed net.

  python3 tests/test_kept_pair_maps.py

A pair is asked for some ten times over, each time on a map of its own, and all of that was laid on every one of them, net by net, each net's tracks picked
out of all of the board's. Now the map laid last is given what has come since. On a small made-up board every map is the one laid from nothing, cell for
cell and count for count:

1. asked again with nothing changed, it is the kept one, and what is laid on the copy does not come back;
2. a pair routed since, a second return via of the ground, more tracks of a net: only those are laid;
3. a net gone, a track moved, a pad's net changed, a source of cost with other rows or none: laid anew;
4. another base map, another content of the config or another extra clearance has a map of its own, the oldest is let go;
5. the whole maps of a pair and of a single net are those of a board without a memory.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import numpy as np  # noqa: E402
import routing_context as R  # noqa: E402
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment, Via  # noqa: E402
from obstacle_map import build_base_obstacle_map  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BAD, N = [], [0]
F, B = 'F.Cu', 'B.Cu'
NAMES = {0: '', 1: 'A_P', 2: 'A_N', 3: 'B_P', 4: 'B_N', 5: 'GND', 6: 'C_P', 7: 'C_N'}


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def track(net, y, x0=3.0, x1=17.0, layer=F):
    return Segment(x0, y, x1, y, 0.15, layer, net)


def board():
    pads = [Pad(component_ref=ref, pad_number=str(n), global_x=x, global_y=2.0 * n, local_x=0, local_y=0, size_x=0.4, size_y=0.3, shape='rect', layers=[F], net_id=n, net_name=NAMES[n],
                drill=0.0, pad_type='smd') for n in NAMES if n for ref, x in (('U1', 3), ('J1', 17))]
    by, nets = {}, {n: Net(n, name) for n, name in NAMES.items()}
    for p in pads:
        by.setdefault(p.net_id, []).append(p)
        nets[p.net_id].pads.append(p)
    return PCBData(board_info=BoardInfo(layers={0: F, 31: B}, copper_layers=[F, B], board_bounds=(0, 0, 20, 20), board_outline=[(0, 0), (20, 0), (20, 20), (0, 20)]), nets=nets, footprints={},
                   vias=[Via(10, 10, 0.5, 0.3, [F, B], 5)], segments=[track(5, 10, 3, 10), track(6, 12, 3, 4), track(1, 2), track(2, 4)], pads_by_net=by, zones=[])


def rows(net, cost):
    return np.array([[0, 60 + k, 40 * net + 4, cost] for k in range(200)], np.int32)


pcb, c = board(), GridRouteConfig()
c.layers, c.grid_step, c.track_width, c.clearance, c.via_size, c.via_drill = [F, B], 0.05, 0.15, 0.15, 0.5, 0.3
base, other = build_base_obstacle_map(pcb, c, list(range(1, 8)), extra_clearance=0.15), build_base_obstacle_map(pcb, c, list(range(1, 8)))
laid, stubs = [], R.add_net_stubs_as_obstacles


def ask(nets, costs, on=base, config=c, extra=0.15):
    """(the map, the nets whose tracks were laid for it, whether it is the one laid from nothing)"""
    laid.clear()
    R.add_net_stubs_as_obstacles = lambda m, p, n, *a, **k: (laid.append(n), stubs(m, p, n, *a, **k))[1]
    got, new = R._with_routed(on, pcb, config, nets, [5], extra, costs), list(laid)
    kept = R._LAID.copy()
    R._LAID.clear()
    ref = R._with_routed(on, pcb, config, nets, [5], extra, costs)
    R._LAID.clear()
    R._LAID.update(kept)
    return got, new, got.content_digest() == ref.content_digest()


cost = {1: rows(1, 300), 2: rows(2, 500)}
first, new, same = ask([1, 2], cost)
check('1. the routed nets are laid once', new == [1, 2] and same and first.is_blocked(200, 40, 0) and first.get_layer_proximity_cost(100, 44, 0) == 300, new)
first.add_blocked_cell(200, 350, 0)
again, new, same = ask([1, 2], cost)
check('1. ...and not again as long as nothing changes; what is laid on the copy does not come back', new == [] and same and not again.is_blocked(200, 350, 0) and first.is_blocked(200, 350, 0), new)
pcb.segments += [track(3, 6), track(4, 8)]
pcb.vias.append(Via(12, 7, 0.5, 0.3, [F, B], 5))
cost.update({3: rows(3, 200), 4: rows(4, 200)})
got, new, same = ask([1, 2, 3, 4], cost)
check('2. a pair routed since is laid on it, with its return via', new == [3, 4] and same and got.is_via_blocked(240, 140) and not again.is_via_blocked(240, 140), new)
pcb.segments.append(track(1, 15, 5, 9, B))
got, new, same = ask([1, 2, 3, 4], cost)
check('2. ...one more track of a net alone', new == [1] and same and got.is_blocked(140, 300, 1), new)
for what, change in (('a net gone', lambda: None), ('a track moved', lambda: setattr(pcb.segments[-1], 'end_x', 11.0)),
                     ('a net laid again elsewhere, by as many tracks', lambda: pcb.segments.__setitem__(slice(None), [track(3, 13) if s.net_id == 3 else s for s in pcb.segments])),
                     ('a pad given to another net', lambda: pcb.pads_by_net[3].append(pcb.pads_by_net[4].pop())),
                     ('a source with other rows', lambda: cost.update({1: rows(1, 100)})), ('a source gone', lambda: cost.pop(2))):
    change()
    nets = [1, 3, 4] if what == 'a net gone' else [1, 2, 3, 4]
    if what != 'a net gone':
        ask([1, 2, 3, 4], {k: v for k, v in cost.items() if k != 9})
    _got, new, same = ask(nets, cost)
    check(f'3. {what}: the map is the one laid from nothing', same, new)
_got, new, same = ask([1, 2, 3, 4], cost)
cost[1] = rows(1, 50)
got, new, same = ask([1, 2, 3, 4], cost)
check('3. ...laid anew where a price fell: the higher one does not stay', new == [1, 2, 3, 4] and same and got.get_layer_proximity_cost(100, 44, 0) == 50, new)
_got, new, same = ask([1, 2, 3, 4], cost, on=other, extra=0.0)
_got, back, still = ask([1, 2, 3, 4], cost)
check('4. another map has its own, and the first is kept beside it', new == [1, 2, 3, 4] and same and back == [] and still, (new, back))
from dataclasses import replace  # noqa: E402
_got, new, same = ask([1, 2, 3, 4], cost, config=replace(c))
check('4. ...a config of the same content has the same map', new == [] and same, new)
_got, new, same = ask([1, 2, 3, 4], cost, config=replace(c, clearance=0.2))
check('4. ...one with another clearance has not', new == [1, 2, 3, 4] and same, new)
for extra in (0.2, 0.25, 0.3):
    ask([1, 2, 3, 4], cost, extra=extra)
_got, new, same = ask([1, 2, 3, 4], cost, on=other, extra=0.0)
check('4. ...of more than a few the one not asked for the longest is let go', len(R._LAID) == R._LAID_MAX and new == [1, 2, 3, 4] and same, (len(R._LAID), new))

pair = lambda: R.build_diff_pair_obstacles(base, pcb, c, [1, 2, 3, 4], [6, 7], [6, 7], 6, 7, 5, cost, {F: 0, B: 1}, 0.15)[0].content_digest()        # noqa: E731
single = lambda: R.build_single_ended_obstacles(other, pcb, c, [1, 2, 3, 4], [6, 7], [6, 7], 6, 5, cost, {F: 0, B: 1})[0].content_digest()              # noqa: E731
kept = pair(), pair(), single()
R._LAID.clear()
check('5. the whole map of a pair and of a single net', kept == (pair(), pair(), single()) and kept[0] == kept[1] != kept[2])
one, all_ = R.add_net_stubs_as_obstacles, []
R.add_net_stubs_as_obstacles = lambda m, p, n, cfg, extra=0.0, own=None: (all_.append((n, own == [s for s in p.segments if s.net_id == n])), one(m, p, n, cfg, extra))[1]
R._LAID.clear()
looked = pair(), single()
check('5. ...each net\'s tracks picked out as they are looked for one net at a time', looked == (kept[0], kept[2]) and len(all_) >= 9 and all(ok for _n, ok in all_), all_)

print(f'\n{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
sys.exit(1 if BAD else 0)
