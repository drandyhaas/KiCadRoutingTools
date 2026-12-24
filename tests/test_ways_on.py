#!/usr/bin/env python3
"""A pair leaves a net still to be routed a way on from where it ends (py_router/ways_on.py).

  python3 tests/test_ways_on.py

A routed pair is protected: no later step takes it up again. A leg laid past the end of another net's escape stub left that net no
place for a via and no gap to go through, and it shipped open. On a small made-up board, a walled lane with a stub's end in it:

1. WHAT IS ASKED: the pieces of a net that is not whole, by the graders' connectivity -- none of a whole net, of a net with a pour;
2. THE QUESTION: a stub's end goes on to a place for a via, or out; copper laid across the lane shuts it in, copper beside the lane
   does not; a piece that was shut in before is nobody's doing; a piece with a barrel has to get away; another piece of the net at
   hand is a way;
3. the map is left as it was, and follows a net routed or ripped since;
4. THE WAY HELD for a shut piece is clear of where the pair comes out of its own ends;
5. THE SECOND TRY: taken where it is whole and shuts fewer in; not where there is none, it shuts as many, it takes more than two
   vias more, or it is no longer coupled; the ways are held while it is asked and never after;
6. held, a way closes the coupled run's map, from the pair's own half width farther off; on a hybrid's legs' it has a price, more in all than
   the vias the pair may take to go round, and no via stands on it; not held, the maps are as before;
7. every place that lays a coupled or hybrid pair asks.
"""
import os
import re
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import ways_on as WO  # noqa: E402
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment, Via, Zone  # noqa: E402
from obstacle_cache import precompute_all_net_obstacles, refresh_net_obstacles  # noqa: E402
from obstacle_map import build_base_obstacle_map  # noqa: E402
from routing_config import DiffPairNet, GridRouteConfig  # noqa: E402
from routing_context import build_diff_pair_obstacles  # noqa: E402

BAD, N = [], [0]
F, B = 'F.Cu', 'B.Cu'


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pad(ref, x, y, net, layers=(F,), drill=0.0, size=0.3):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0, local_y=0, size_x=size, size_y=size, shape='rect', layers=list(layers), net_id=net, net_name=NAMES[net],
               drill=drill, pad_type='thru_hole' if drill else 'smd')


def seg(x0, y0, x1, y1, net, layer=F, width=0.1):
    return Segment(x0, y0, x1, y1, width, layer, net)


# (net 1 has a stub from its pad at (5, 5) east to (6, 5) in a lane between two walls, its other pad far off; the walls stand on both layers, and vias do not fit in the lane
#  but in the room at its east end, from x = 7.4 on)
NAMES = {0: '', 1: 'STUB', 2: 'WALL', 3: 'P', 4: 'N', 5: 'WHOLE', 6: 'POURED', 7: 'BARREL'}
WALLS = [seg(4.6, y, 7.4, y, 2, L) for y in (4.7, 5.3) for L in (F, B)] + [seg(4.6, 4.7, 4.6, 5.3, 2, L) for L in (F, B)]


def board(segments=(), vias=(), more=(), zones=()):
    pads = [pad('U1', 5, 5, 1, size=0.15), pad('J1', 18, 18, 1), pad('U1', 3, 2, 2), pad('J1', 18, 2, 2), pad('R1', 2, 12, 5), pad('R2', 4, 12, 5), pad('R3', 2, 14, 6), pad('R4', 4, 14, 6), *more]
    segs = [seg(5, 5, 6, 5, 1), seg(2, 12, 4, 12, 5), *WALLS, seg(3, 2, 4.6, 4.7, 2), *segments]
    by, nets = {}, {n: Net(n, name) for n, name in NAMES.items()}
    for p in pads:
        by.setdefault(p.net_id, []).append(p)
        nets[p.net_id].pads.append(p)
    outline = [(0, 0), (20, 0), (20, 20), (0, 20)]
    return PCBData(board_info=BoardInfo(layers={0: F, 31: B}, copper_layers=[F, B], board_bounds=(0, 0, 20, 20), board_outline=outline), nets=nets, footprints={}, vias=list(vias),
                   segments=segs, pads_by_net=by, zones=list(zones))


def config():
    c = GridRouteConfig()
    c.layers, c.grid_step, c.track_width, c.clearance, c.via_size, c.via_drill, c.diff_pair_gap = [F, B], 0.05, 0.1, 0.1, 0.45, 0.2, 0.1
    return c


def ways(pcb):
    c = config()
    cache = precompute_all_net_obstacles(pcb, [n for n, ps in pcb.pads_by_net.items() if len(ps) > 1], c, extra_clearance=0.0)
    return WO.WaysOn(pcb, c, cache)


# ---- 1
W = ways(board())
its = W.pieces(1)
check('1. a net not joined yet has its pieces: the stub with its pad, and the bare pad', len(its) == 2 and sorted(len(p.points) > 1 for p in its) == [False, True], its)
check('1. a whole net has none', W.pieces(5) == [])
stub = next(p for p in its if len(p.points) > 1)
zone = Zone(net_id=6, net_name='POURED', layer=B, polygon=[(1, 13), (5, 13), (5, 15), (1, 15)])
Wz = ways(board(zones=[zone]))
near = [seg(1, 13.5, 5, 13.5, 3)]
check('1. a net with a pour of its own is not asked for; one without is', [p.net_id for p in Wz.near(near, [])] == [5] * 0 and {p.net_id for p in W.near(near, [])} == {6}, [p.net_id for p in Wz.near(near, [])])

# ---- 2
way = W.way(stub)
check('2. the stub goes on along its lane, to a place for a via or out of it', way is not None and way[0][-1][0] * 0.05 > 7.6, way and (way[0][-1], way[1]))
long_ = board(segments=[seg(6, 5, 7.3, 5, 1), *(seg(7.6, 4.7, 7.6, 5.3, 2, L) for L in (F, B)), *(seg(7.4, y, 7.6, y, 2, L) for y in (4.7, 5.3) for L in (F, B))])
Wl = ways(long_)
check('2. a long stub in a closed lane is shut in: along itself is not out', Wl.way(next(p for p in Wl.pieces(1) if len(p.points) > 1)) is None)
across, beside = [seg(7, 4.72, 7, 5.28, 3)], [seg(3, 4.2, 8, 4.2, 3)]
check('2. a track across the lane shuts it in', [p.net_id for p, _w in W.shut_by(across, [])] == [1])
check('2. ...one on the lane\'s other layer does not', W.shut_by([seg(7, 4.72, 7, 5.28, 3, B)], []) == [])
check('2. ...nor one beside the lane', W.shut_by(beside, []) == [])
check('2. ...nor one of a net it is told to leave out', W.shut_by(across, [], but={1}) == [])
Ws = ways(board(segments=[seg(6.5, 4.72, 6.5, 5.28, 4)]))
check('2. an end shut in before is not this copper\'s doing', Ws.way(next(p for p in Ws.pieces(1) if len(p.points) > 1)) is None and Ws.shut_by(across, []) == [])
Wb = ways(board(vias=[Via(6, 5, 0.2, 0.1, [F, B], 1)]))
piece = next(p for p in Wb.pieces(1) if p.barrel)
check('2. a piece with a barrel: a track on one layer leaves it the other', Wb.shut_by(across, []) == [] and [p.net_id for p, _w in Wb.shut_by(across + [seg(7, 4.72, 7, 5.28, 3, B)], [])] == [1])
Wt = ways(board(more=[pad('R9', 6.6, 5, 1, size=0.15)]))
check('2. another piece of its net at hand is a way, whatever stands past it', Wt.shut_by(across, []) == [] and len(Wt.pieces(1)) == 3)

Wv = ways(board())
Wv.config.via_span = (F, B)
check('2. in a step limited to part of the stack too, it is the new copper that is asked about', [p.net_id for p, _w in Wv.shut_by(across, [])] == [1] and Wv.shut_by(beside, []) == [])

# ---- 3
before = W.map.content_digest()
W.shut_by(across, [])
check('3. the map is as it was before the question', W.map.content_digest() == before)
W.pcb.segments.append(across[0])
W.pcb.pads_by_net[3] = [pad('U9', 7, 8, 3), pad('U9', 12, 8, 3)]
refresh_net_obstacles(build_base_obstacle_map(W.pcb, W.config, []), W.cache, W.pcb, W.config, [3])
check('3. ...and follows a net routed since', W.way(stub) is None)
W.pcb.segments.remove(across[0])
refresh_net_obstacles(build_base_obstacle_map(W.pcb, W.config, []), W.cache, W.pcb, W.config, [3])
check('3. ...or taken up again', W.way(stub) is not None)
W.pcb.segments.append(across[0])
refresh_net_obstacles(build_base_obstacle_map(W.pcb, W.config, []), W.cache, W.pcb, W.config, [3])
shut_now = W.way(stub) is None
del W.cache[3]
check('3. ...or gone from the run\'s cache', shut_now and W.way(stub) is not None)

from via_span import LIFT_RECORDS  # noqa: E402
theirs = board()
for name in LIFT_RECORDS:
    setattr(theirs, name, "the run's")
ways(theirs).shut_by(across, [])
check('3. the records the run\'s own maps left on the board stay', all(getattr(theirs, name) == "the run's" for name in LIFT_RECORDS))

# ---- 4: an open field; the pair's track runs all round the stub, out of a pad at one corner -- the corner the first of several ways as long goes over
open_ = board()
open_.segments = [s for s in open_.segments if s.net_id != 2] + [seg(3, 3 + 0.4 * k, 9, 3 + 0.4 * k, 2, B) for k in range(11)]      # (no via fits anywhere near: tracks on the other layer)
open_.pads_by_net[3] = [pad('U2', 4.4, 4.4, 3, size=0.2), pad('U3', 15, 5, 3)]
Wo = ways(open_)
end = next(p for p in Wo.pieces(1) if len(p.points) > 1)
ring = [seg(4.4, 4.4, 4.4, 5.6, 3), seg(4.4, 5.6, 6.6, 5.6, 3), seg(6.6, 5.6, 6.6, 4.4, 3), seg(6.6, 4.4, 4.4, 4.4, 3)]
got = Wo.shut_by(ring, [], but={3})
check('4. copper all round an end shuts it in', [p.net_id for p, _w in got] == [1], [(NAMES[p.net_id], len(p.points)) for p, _w in got])
corner = WO.np.array([[4.4, 4.4]])
front = lambda way: float(WO._off(corner, *Wo.as_copper(end, way))[0])        # noqa: E731
check('4. ...a way as good as any goes over the pad the pair comes out of; the one held for it goes elsewhere', got and front(Wo.way(end)) < 0.35 and front(got[0][1]) > 0.5, got and (front(Wo.way(end)), front(got[0][1])))

# ---- 5
PAIR = DiffPairNet(base_name='X', p_net_id=3, n_net_id=4, p_net_name='P', n_net_name='N')


def pairs(y0, y1, vias=0, gap=0.2):
    """a pair crossing the lane at x = 7 from y0 to y1"""
    return {'new_segments': [seg(7, y0, 7, y1, 3), seg(7 + gap, y0, 7 + gap, y1, 4)], 'new_vias': [Via(7, 3.5 + 0.1 * k, 0.45, 0.2, [F, B], 3) for k in range(vias)]}


SHUTS, CLEAR = pairs(4.72, 5.28), pairs(2.4, 4.3)
CASES = [('a whole route that shuts nothing in is taken', CLEAR, True), ('none', None, False), ('a failed one', {**CLEAR, 'failed': True}, False), ('one the graze check turned down', {**CLEAR, 'connector_graze': True}, False),
         ('one that shuts the same end in', pairs(4.71, 5.29), False), ('one with two vias more', pairs(2.4, 3.3, vias=2), True), ('one with three', pairs(2.4, 3.3, vias=3), False), ('one no longer coupled', pairs(2.4, 4.3, gap=2.0), False)]
for what, other, taken in CASES:
    pcb = board()
    w = ways(pcb)
    state, held = types.SimpleNamespace(pcb_data=pcb, config=w.config, net_obstacles_cache=w.cache), []
    out = WO.leave_ways_on(state, PAIR, w.config, SHUTS, lambda other=other, pcb=pcb: held.append([h[0] for h in pcb._held_ways]) or other)
    check(f'5. {what}' + ('' if taken else ': the first stands'), out is (other if taken else SHUTS) and held == [[1]] and pcb._held_ways is None, (out is other, held))
asked = []
check('5. a pair that shuts nothing in is not asked again', WO.leave_ways_on(state, PAIR, w.config, CLEAR, lambda: asked.append(1)) is CLEAR and not asked)
try:
    WO.leave_ways_on(state, PAIR, w.config, SHUTS, lambda: 1 / 0)
except ZeroDivisionError:
    pass
check('5. ...and nothing is held after a second try that broke off', pcb._held_ways is None)

# ---- 6
pcb = board()
c = config()
base = build_base_obstacle_map(pcb, c, [3, 4])


def maps(extra, free=False):
    held = pcb.__dict__.get('_held_ways')
    pcb._held_ways = None if free else held
    try:
        return build_diff_pair_obstacles(base, pcb, c, [], [3, 4], [], 3, 4, None, {}, {F: 0, B: 1}, extra)[0]
    finally:
        pcb._held_ways = held


at = lambda m, y, layer=0: m.get_layer_proximity_cost(200, round(y / 0.05), layer)         # noqa: E731  (x = 10)
free = maps(0.0).content_digest()
pcb._held_ways = [(1, [seg(9, 10, 11, 10, 1)], [])]
leg, middle = maps(0.0), maps(0.1)
shut = lambda y: middle.is_blocked(200, round(y / 0.05), 0)         # noqa: E731
check('6. a way held is closed to the coupled run, from the pair\'s half width farther off', shut(10) and shut(10.25) and not shut(10.45))
check('6. ...and open to a leg at a price, on its layer', at(leg, 10) and at(leg, 10.1) and not at(leg, 10.35) and not at(leg, 10, 1) and not leg.is_blocked(200, 200, 0))
paid = sum(at(leg, 9 + 0.05 * k) for k in range(41)) / c.via_cost_units()
check('6. ...a leg that crosses it pays more than two vias', 2 < paid < 4, paid)
check('6. ...and stands no via on it', leg.is_via_blocked(200, 200) and not maps(0.0, free=True).is_via_blocked(200, 200))
pcb._held_ways = None
check('6. ...and is gone once it is let go', maps(0.0).content_digest() == free)

# ---- 7
src = {f: open(os.path.join(ROOT, 'py_router', f)).read() for f in ('diff_pair_loop.py', 'diff_pair_multipoint.py', 'reroute_loop.py')}
count = {f: len(re.findall(r'= leave_ways_on\(', t)) for f, t in src.items()}
check('7. every place that lays a coupled or hybrid pair asks', count == {'diff_pair_loop.py': 3, 'diff_pair_multipoint.py': 2, 'reroute_loop.py': 3}, count)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
