#!/usr/bin/env python3
"""A pair leaves the pieces of a net still to be routed a way to meet (py_router/ways_on.py).

  python3 tests/test_ways_on.py

A routed pair is protected: no later step takes it up again. One laid past the end of another net's escape stub left that net no
place for a via and no gap to go through; one laid beside its neighbours closed the ground between two pads of a net, each of which
could still go on, into a room of its own; one crossed the lanes of two fingers of a card edge. Each such net shipped open. On a
small made-up board, a walled lane with a stub's end in it:

1. WHAT IS ASKED: the pieces of a net that is not whole, by the graders' connectivity -- none of a whole net; of a net with a pour its pins, one by one;
2. THE QUESTION: copper laid across the lane cuts the stub off, copper beside the lane does not; a net cut apart before is nobody's
   doing; a piece with a barrel has the other layer; two pieces shut in one ring do not free each other; two ends that can each go on
   but not meet are cut apart; ground the net's own keep-outs close is no way;
3. WHAT IS A WALL: cut apart as it stands by what a later step takes up, for good by what none does -- protected nets, poured ones,
   the routes laid so far, locked copper; a net only such copper would cut is told for good once;
4. THE SIZES are the finest a later step draws; where nothing may be narrowed, the step's own;
5. the maps are left as they were, and follow a net routed or ripped since;
6. THE WAY HELD is clear of where the pair comes out of its own ends;
7. THE SECOND TRY: taken where it is whole and cuts fewer apart; not where there is none, it cuts as many, one of its tracks comes to
   a fourth via, or it is no longer coupled; the ways are held while it is asked and never after; what it still cuts for good is told;
   a route laid by taking up others is a failed one where it shuts one of those in for good, and a route asked once is not asked again;
8. held, a way closes the coupled run's map, from the pair's own half width farther off; on a hybrid's legs' it has a price, more in all than
   the vias a track of the pair may take to go round, and no via stands on it; not held, the maps are as before;
9. every place that lays a coupled or hybrid pair asks;
10. AT THE END OF THE RUN a pair that still keeps a net from its only way for good gives way: with the stretch of it round the pads that
   stand shut in where that is enough, the rest of it staying, else it is taken up again, its own two nets left to the
   single-ended follow-up; one that leaves the net a way, or beside copper that a later step lays again, or whose own copper does not
   give the way back, stays as it was laid; a net near several pairs is asked once as the board stands, for all of them;
11. A PIN OF A NET WITH A POUR that no via hangs on yet has to come out of its pocket, or neither the pour nor a tap gets to it: a pair laid
   round it, too near for a via beside it, shuts it in for good, and is asked for another way and taken up for it like for any net. One with
   room for a via does not; nor is asked for a pin with a via of its net, one that what a later step takes up shuts in, or that stood shut in.
   Nor is it one where a track comes REACH away from it and then to an end, with no place for a via and no via of its net on the way.
   The way held for it is copper of its net, and the vias of that net a pair brings along are no wall to it. However many of its pins are asked,
   the copper of the net is taken off the map once for them: a ground net has the cells of thousands of pads;
12. for a window of the board the cells of a net's piece are worked out on the pads that reach into it alone: a poured net has hundreds.
"""
import os
import random
import re
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import fab_tiers  # noqa: E402
import ways_on as WO  # noqa: E402
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment, Via, Zone  # noqa: E402
from obstacle_cache import precompute_all_net_obstacles, refresh_net_obstacles  # noqa: E402
from obstacle_map import build_base_obstacle_map  # noqa: E402
from routing_config import DiffPairNet, GridCoord, GridRouteConfig  # noqa: E402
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


def seg(x0, y0, x1, y1, net, layer=F, width=0.1, **kw):
    return Segment(x0, y0, x1, y1, width, layer, net, **kw)


# (net 1 has a stub from its pad at (5, 5) east to (6, 5) in a lane between two walls, its other pad far off; the walls stand on both layers, and vias do not fit in the lane
#  but in the room at its east end, from x = 7.4 on)
NAMES = {0: '', 1: 'STUB', 2: 'WALL', 3: 'P', 4: 'N', 5: 'WHOLE', 6: 'POURED', 7: 'ROOMS', 8: 'RING'}
# (narrow enough that no via of the finest size stands in the lane)
WALLS = [seg(4.6, y, 7.4, y, 2, L) for y in (4.78, 5.22) for L in (F, B)] + [seg(4.6, 4.78, 4.6, 5.22, 2, L) for L in (F, B)]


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


def ways(pcb, stays=lambda: (), cache=True):
    c = config()
    cache = precompute_all_net_obstacles(pcb, [n for n, ps in pcb.pads_by_net.items() if len(ps) > 1], c, extra_clearance=0.0) if cache else None
    return WO.WaysOn(pcb, c, cache, stays)


nets = lambda cut: [(n, good) for n, _way, good in cut]         # noqa: E731

# ---- 1
W = ways(board())
its = W.pieces(1)
check('1. a net not joined yet has its pieces: the stub with its pad, and the bare pad', len(its) == 2 and sorted(len(p.at) > 1 for p in its) == [False, True], its)
check('1. a whole net has none', W.pieces(5) == [])
zone = Zone(net_id=6, net_name='POURED', layer=B, polygon=[(1, 13), (5, 13), (5, 15), (1, 15)])
Wz = ways(board(zones=[zone]))
near = [seg(1, 13.5, 5, 13.5, 3)]
check('1. a net with a pour of its own is asked for pin by pin; one without as a net', [Wz.called(n) for n in Wz.near(near, [])] == ['POURED at R4.1', 'POURED at R3.1'] and W.near(near, []) == [6],
      (Wz.near(near, []), W.near(near, [])))

# ---- 2
across, beside = [seg(7, 4.8, 7, 5.2, 3)], [seg(3, 4.2, 8, 4.2, 3)]
check('2. the stub can meet its other pad', len(W.apart(1)) == 1 and len(W.apart(1, good=False)) == 1 and W.apart(5) == [])
cut = W.cut_by(across, [])
check('2. a track across the lane cuts it off', nets(cut) == [(1, False)], cut)
way = W.stands.ways(1)[1][0][2]
check('2. ...the way it had runs from the stub out of the lane to the other pad', max(way[0][:2]) <= 121 and min(way[-1][:2]) >= 357, (way[0], way[-1]))
held = W.to_hold(cut, across, [])
xs = [x for s in held[0][1] for x in (s.start_x, s.end_x)]
check('2. ...of which the stretch within 2 mm of the track is one to hold', len(held) == 1 and held[0][0] == 1 and min(xs) <= 6.1 and 9.0 <= max(xs) <= 9.3, (min(xs), max(xs)))
check('2. ...one on the lane\'s other layer does not', W.cut_by([seg(7, 4.8, 7, 5.2, 3, B)], []) == [])
check('2. ...nor one beside the lane', W.cut_by(beside, []) == [])
check('2. ...nor one of a net it is told to leave out', W.cut_by(across, [], but={1}) == [])
Ws = ways(board(segments=[seg(6.5, 4.8, 6.5, 5.2, 4)]))
check('2. a net cut apart before is not this copper\'s doing', len(Ws.apart(1, good=False)) == 2 and nets(Ws.cut_by(across, [])) == [], nets(Ws.cut_by(across, [])))
Wb = ways(board(vias=[Via(6, 5, 0.2, 0.1, [F, B], 1)]))
check('2. a piece with a barrel: a track on one layer leaves it the other', Wb.cut_by(across, []) == [] and nets(Wb.cut_by(across + [seg(7, 4.8, 7, 5.2, 3, B)], [])) == [(1, False)])
Wt = ways(board(more=[pad('R9', 6.6, 5, 1, size=0.15)]))
check('2. a second piece of its net in the same closed lane does not free it', len(Wt.pieces(1)) == 3 and nets(Wt.cut_by(across, [])) == [(1, False)], nets(Wt.cut_by(across, [])))
Wo = ways(board(more=[pad('R8', 12, 12, 1)]))
a, b = Wo.pieces(1)[1:]
b.cells |= set(list(a.cells)[:1])
check('2. two pieces that share a point of the grid are one to the question', len(Wo.pieces(1)) == 3 and len(Wo.apart(1, good=False)) == 1)
turned = board(more=[Pad(**{**vars(pad('R7', 12, 12, 1, size=1.0)), 'size_y': 0.2, 'rect_rotation': 45.0})])
at = {c[:2] for p in ways(turned).pieces(1) for c in p.cells if abs(c[0] - 240) < 30}
wide = {c[:2] for p in ways(board(more=[pad('R7', 12, 12, 1, size=1.0)])).pieces(1) for c in p.cells if abs(c[0] - 240) < 30}
check('2. of a wide pad its middle and the points along its edge', (240, 240) in wide and (250, 243) in wide and (230, 230) in wide and (245, 243) not in wide, len(wide))
long_ = next(p for p in ways(board(segments=[seg(12, 12, 16, 12, 1)], more=[pad('R7', 12, 12, 1, size=1.0)])).pieces(1) if len(p.cells) > 150)
check('2. ...a search given a dozen round it and a point a millimetre along a track, of the cells alone', set(long_.ends) <= long_.cells and 16 <= len(long_.ends) <= 24 and (320, 240, 0) in long_.ends, len(long_.ends))
check('2. the points of the grid on a turned pad\'s own copper are its, and no others', ((246, 246) in at or (247, 246) in at) != ((246, 234) in at or (247, 234) in at) and (240, 240) in at and (247, 240) not in at and (240, 247) not in at, sorted(at)[:6])
# (two rooms joined by one gap, each wide enough to go on in and to set a via; the walls on both layers)
box = [s for L in (F, B) for s in (seg(9, 6, 17, 6, 2, L), seg(9, 10, 17, 10, 2, L), seg(9, 6, 9, 10, 2, L), seg(17, 6, 17, 10, 2, L), seg(13, 6, 13, 7.7, 2, L), seg(13, 8.3, 13, 10, 2, L))]
Wr = ways(board(segments=box, more=[pad('U7', 12, 8, 7), pad('U8', 14, 8, 7)]))
plug = [seg(13, 7.8, 13, 8.2, 3, L) for L in (F, B)]
check('2. two ends that can each go on, but no longer meet, are cut apart', len(Wr.apart(7, good=False)) == 1 and nets(Wr.cut_by(plug, [])) == [(7, False)], nets(Wr.cut_by(plug, [])))
check('2. ...by copper on both layers alone: on one, the other is left', Wr.cut_by(plug[:1], []) == [])
# (the end of the lane is ground the net's keep-outs close to it: the strip past a card edge's fingers)
strip = board()
Wk = ways(strip)
free = len(Wk.apart(1, good=False))
strip._net_keepouts = [dict(name='strip', rule=None, polygon=[(7.6, 4.0), (8.6, 4.0), (8.6, 6.0), (7.6, 6.0)], holes=[], layers={F, B}, tracks_allowed=False, vias_allowed=False, nets=frozenset({'STUB'}))]
ring = board(segments=[s for L in (F, B) for s in (seg(7.4, 4.78, 8.9, 4.0, 2, L), seg(7.4, 5.22, 8.9, 6.0, 2, L))])
ring._net_keepouts, ring._net_keepout_cells = strip._net_keepouts, {}
check('2. ground the net\'s own keep-outs close is no way for it', free == 1 and len(ways(ring).apart(1, good=False)) == 2)

# ---- 3
prot = board()
prot._protection_map_memo = {'WALL': 'bus'}
check('3. walls of a protected net: cut off for good', nets(ways(prot).cut_by(across, [])) == [(1, True)], nets(ways(prot).cut_by(across, [])))
laid = set()
Wl = ways(board(), lambda: laid)
first = nets(Wl.cut_by(across, []))
laid.add(2)
check('3. ...so for a route laid since', first == [(1, False)] and nets(Wl.cut_by(across, [])) == [(1, True)], (first, nets(Wl.cut_by(across, []))))
lock = board()
lock.segments = [s if s.net_id != 2 else seg(s.start_x, s.start_y, s.end_x, s.end_y, 2, s.layer, locked=True) for s in lock.segments]
check('3. ...and for locked copper', nets(ways(lock).cut_by(across, [])) == [(1, True)], nets(ways(lock).cut_by(across, [])))
# (cut apart as it stands already by a stub that a later step takes up, and now for good past it)
both = board(segments=[seg(7.2, 4.8, 7.2, 5.2, 4)], more=[pad('U9', 2, 17, 4), pad('U9', 4, 17, 4)])
both._protection_map_memo = {'WALL': 'bus'}
Wq = ways(both)
check('3. a net only what a later step moves had cut is cut for good by what stays', len(Wq.apart(1, good=False)) == 2 and len(Wq.apart(1)) == 1 and nets(Wq.cut_by(across, [])) == [(1, True)], nets(Wq.cut_by(across, [])))
check('3. without a run\'s cache the board alone is asked', nets(ways(prot, cache=False).cut_by(across, [])) == [(1, True)])

# ---- 4
sizes = WO.later_sizes(board(), 0.2, 0.6, 0.3, 0.2)
last, least = fab_tiers.escalation_rungs(2)[-1], fab_tiers.fab_floors(2)
check('4. the last rung\'s via and clearance, the fab floor\'s track', sizes == (max(last['track_width'], least['track_width']), last['via_diameter'], last['via_drill'], last['clearance']), sizes)
check('4. ...never more than the step\'s own', WO.later_sizes(board(), 0.05, 0.2, 0.1, 0.05)[1:] == (0.2, 0.1, 0.05))
was = fab_tiers.escalation_rungs
fab_tiers.escalation_rungs = lambda *_a, **_k: []
try:
    check('4. ...its own where nothing may be narrowed', WO.later_sizes(board(), 0.2, 0.6, 0.3, 0.2) == (0.2, 0.6, 0.3, 0.2))
finally:
    fab_tiers.escalation_rungs = was

# ---- 5
before = W.stands.map.content_digest(), W.good.map.content_digest()
W.cut_by(across, [])
check('5. the maps are as they were before the question', (W.stands.map.content_digest(), W.good.map.content_digest()) == before)
W.pcb.segments.append(across[0])
W.pcb.pads_by_net[3] = [pad('U9', 7, 8, 3), pad('U9', 12, 8, 3)]
W.nets.append(3)
refresh_net_obstacles(build_base_obstacle_map(W.pcb, W.config, []), W.cache, W.pcb, W.config, [3])
check('5. ...and follow a net routed since', len(W.apart(1, good=False)) == 2)
W.pcb.segments.remove(across[0])
refresh_net_obstacles(build_base_obstacle_map(W.pcb, W.config, []), W.cache, W.pcb, W.config, [3])
W.stands.found.clear()
check('5. ...or taken up again', len(W.apart(1, good=False)) == 1)

from via_span import LIFT_RECORDS  # noqa: E402
theirs = board()
for name in LIFT_RECORDS:
    setattr(theirs, name, "the run's")
ways(theirs).cut_by(across, [])
check('5. the records the run\'s own maps left on the board stay', all(getattr(theirs, name) == "the run's" for name in LIFT_RECORDS))

# ---- 6: an open field; the pair's track runs all round the stub, out of a pad at one corner -- the corner the first of several ways as long goes over
open_ = board()
open_.segments = [s for s in open_.segments if s.net_id != 2] + [seg(3, 3 + 0.3 * k, 9, 3 + 0.3 * k, 2, B) for k in range(14)]      # (no via fits anywhere near: tracks on the other layer)
open_.pads_by_net[3] = [pad('U2', 6.6, 5.6, 3, size=0.2), pad('U3', 15, 5, 3)]
Wo = ways(open_)
ring = [seg(4.4, 4.4, 4.4, 5.6, 3), seg(4.4, 5.6, 6.6, 5.6, 3), seg(6.6, 5.6, 6.6, 4.4, 3), seg(6.6, 4.4, 4.4, 4.4, 3)]
got = Wo.cut_by(ring, [], but={3})
check('6. copper all round an end cuts it off', nets(got) == [(1, False)], nets(got))
corner = WO.np.array([[6.6, 5.6]])
front = lambda tracks, vias: float(WO._off(corner, tracks, vias)[0])        # noqa: E731
found = Wo.as_copper(1, [Wo.stands.ways(1)[1][0][2]])
_n, *held = Wo.to_hold(got, ring, [])[0]
check('6. ...the way it has goes past the pad the pair comes out of; the one held for it goes elsewhere', front(*held) > 0.5 and front(*held) > front(*found), (front(*found), front(*held)))
_n, *third = Wo.to_hold(got, ring, [], [held])[0]
here, there = ({(round(x, 1), round(y, 1)) for s in its[0] for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))} for its in (held, third))
check('6. ...and where that could not be left, another place again', front(*third) > 0.3 and here != there and WO._off(WO.np.array(sorted(there)), *held).max() > 0.4, (sorted(here), sorted(there)))
lost, free_of = Wo.stands.ways(1)[1][0], WO.np.empty((0, 4), WO.np.int32)
direct = Wo.stands.way_round(1, lost, free_of)
at = {(c[1] * 0.05, c[2]) for c in direct if c[0] == 200}         # (x = 10)
first = [seg(10, y - 0.5, 10, y + 0.5, 4, (F, B)[layer]) for y, layer in at]
other = Wo.stands.way_round(1, lost, free_of, [WO.entry_of(open_, Wo.config, 4, first, [])])
check('6. a second net\'s way goes round the first\'s', at and not any(c[0] == 200 and any(c[2] == layer and abs(c[1] * 0.05 - y) < 0.6 for y, layer in at) for c in other), (at, [c for c in other if c[0] == 200]))
segs, vias_ = Wb.as_copper(1, [[(100, 100, 0), (101, 100, 0), (102, 100, 0), (102, 100, 1), (103, 101, 1)]])
check('6. a way as copper: a straight run in one piece, a via where it changes layers', [(s.layer, round(s.start_x, 2), round(s.end_x, 2)) for s in segs] == [(F, 5.0, 5.1), (B, 5.1, 5.15)] and [(round(v.x, 2), v.net_id) for v in vias_] == [(5.1, 1)], (segs, vias_))

# ---- 7
PAIR = DiffPairNet(base_name='X', p_net_id=3, n_net_id=4, p_net_name='P', n_net_name='N')


def pairs(y0, y1, vias=(0, 0), gap=0.2):
    """a pair crossing the lane at x = 7 from y0 to y1, with so many vias on each of its tracks"""
    return {'new_segments': [seg(7, y0, 7, y1, 3), seg(7 + gap, y0, 7 + gap, y1, 4)],
            'new_vias': [Via(7 + gap * t, 3.5 + 0.1 * k, 0.45, 0.2, [F, B], 3 + t) for t in (0, 1) for k in range(vias[t])]}


CUTS, CLEAR = pairs(4.8, 5.2), pairs(2.4, 4.3)
CASES = [('a whole route that cuts nothing apart is taken', CLEAR, True), ('none', None, False), ('a failed one', {**CLEAR, 'failed': True}, False), ('one the graze check turned down', {**CLEAR, 'connector_graze': True}, False),
         ('one that cuts the same net apart', pairs(4.79, 5.21), False), ('one with two vias on each track', pairs(2.4, 3.3, vias=(2, 2)), True), ('one with three', pairs(2.4, 3.3, vias=(3, 3)), True),
         ('one with four on one track', pairs(2.4, 3.3, vias=(4, 0)), False), ('one no longer coupled', pairs(2.4, 4.3, gap=2.0), False)]


def second(pcb, other, routed={}, to_come=(), ripped=()):
    w = ways(pcb)
    for r in (CUTS, other):                     # (each run of these asks anew)
        isinstance(r, dict) and r.pop('ways_asked', None)
    state, held = types.SimpleNamespace(pcb_data=pcb, config=w.config, net_obstacles_cache=w.cache, routed_results=routed, remaining_net_ids=list(to_come)), []
    return WO.leave_ways_on(state, PAIR, w.config, CUTS, lambda: held.append([h[0] for h in pcb._held_ways]) or (other() if callable(other) else other), ripped=ripped), held, state


for what, other, taken in CASES:
    pcb = board()
    out, held, state = second(pcb, other)
    check(f'7. {what}' + ('' if taken else ': the first stands'), out is (other if taken else CUTS) and held == [[1]] * (1 if taken else len(held)) and 1 <= len(held) <= WO.TRIES and pcb._held_ways is None, (out is other, held))
open_too = board()
open_too.segments = list(open_.segments)
ringed = {'new_segments': ring[:1] + [seg(4.4, 5.6, 6.6, 5.6, 4), *ring[2:]], 'new_vias': []}
w = ways(open_too)
state = types.SimpleNamespace(pcb_data=open_too, config=w.config, net_obstacles_cache=w.cache, routed_results={}, remaining_net_ids=[])
places = []
WO.leave_ways_on(state, PAIR, w.config, ringed, lambda: places.append({(round(s.start_x, 1), round(s.start_y, 1)) for _n, its, _v in open_too._held_ways for s in its}))
check('7. a pair that finds no way past the ways held is asked with others', len(places) == WO.TRIES and len({frozenset(p) for p in places}) == WO.TRIES, len(places))
pcb = board()
pcb._protection_map_memo = {'WALL': 'bus'}
four = pairs(2.4, 3.3, vias=(4, 0))
check('7. ...nor one with four on a track where the first cut a net apart for good', second(pcb, four)[0] is CUTS)
told = lambda *a, **k: set(second(*a, **k)[2].cut_apart)                                                    # noqa: E731
check('7. what stays, and is told: a pair laid before, the stubs of one still to come', told(board(), None, routed={2: {}}) == {1} and told(board(), None, to_come=[2]) == {1})
lost = second(board(), None, routed={2: {}}, ripped={1})[0]
check('7. a route that shuts in for good one it took up is none', lost.get('failed') is True and not lost['blocked_cells_forward'] and lost is not CUTS)
check('7. ...one that leaves it a way, or cuts it as it stands alone, is', second(board(), CLEAR, routed={2: {}}, ripped={1})[0] is CLEAR and second(board(), None, ripped={1})[0] is CUTS)
out, held, state = second(board(), None)
check('7. a route asked once is not asked again', WO.leave_ways_on(state, PAIR, state.config, out, lambda: 1 / 0) is out and len(held) >= 1)
check('7. ...not a member laid as a single, which a later step may take up', told(board(), None, routed={2: {'se_member_fallback': True}}) == set())
pcb = board()
pcb._protection_map_memo = {'WALL': 'bus'}
out, _held, state = second(pcb, None)
pcb.segments += CUTS['new_segments']
state.ways_on = ways(pcb)
check('7. a net cut apart for good by a pair with no other way is named at the end, by whom and why', WO.nets_cut_apart(state) == {'STUB': {'by': 'P', 'why': 'it has no other way'}}, WO.nets_cut_apart(state))
pcb.segments = [s for s in pcb.segments if s.net_id not in (3, 4)]
state.ways_on = ways(pcb)
check('7. ...where it still is; one only cut as it stands is not', WO.nets_cut_apart(state) == {} and 'cut_apart' in vars(second(board(), None)[2]) and WO.nets_cut_apart(second(board(), None)[2]) == {})
asked = []
check('7. a pair that cuts nothing apart is not asked again', WO.leave_ways_on(state, PAIR, state.config, CLEAR, lambda: asked.append(1)) is CLEAR and not asked)
try:
    WO.leave_ways_on(state, PAIR, state.config, CUTS, lambda: 1 / 0)
except ZeroDivisionError:
    pass
check('7. ...and nothing is held after a second try that broke off', state.pcb_data.__dict__.get('_held_ways') is None)

# ---- 8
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
check('8. a way held is closed to the coupled run, from the pair\'s half width farther off', shut(10) and shut(10.25) and not shut(10.45))
check('8. ...and open to a leg at a price, on its layer', at(leg, 10) and at(leg, 10.1) and not at(leg, 10.35) and not at(leg, 10, 1) and not leg.is_blocked(200, 200, 0))
paid = sum(at(leg, 9 + 0.05 * k) for k in range(41)) / c.via_cost_units()
check('8. ...a leg that crosses it pays more than two vias', 2 < paid < 4, paid)
check('8. ...and stands no via on it', leg.is_via_blocked(200, 200) and not maps(0.0, free=True).is_via_blocked(200, 200))
pcb._held_ways = None
check('8. ...and is gone once it is let go', maps(0.0).content_digest() == free)

# ---- 9
src = {f: open(os.path.join(ROOT, 'py_router', f)).read() for f in ('diff_pair_loop.py', 'diff_pair_multipoint.py', 'reroute_loop.py')}
count = {f: len(re.findall(r'= leave_ways_on\(', t)) for f, t in src.items()}
check('9. every place that lays a coupled or hybrid pair asks', count == {'diff_pair_loop.py': 5, 'diff_pair_multipoint.py': 2, 'reroute_loop.py': 3}, count)

# ---- 10
import contextlib  # noqa: E402
import io  # noqa: E402
import diff_pair_custody as DC  # noqa: E402
import diff_pair_loop as DL  # noqa: E402
from routing_state import RoutingState  # noqa: E402


def at_the_end(segments, more=(), vias=(), walls_stay=True, names=('X',), second=()):
    """(the pairs taken up, whether the copper is on the board, the state, what was said) at the end of a run whose one pair laid `segments`, with the copper `more`; a `second` one laid that"""
    b = board(segments=[*more], more=[pad(ref, x, y, net) for ref, x in (('U9', 7), ('J9', 12)) for y, net in ((8, 3), (9, 4))])
    b._protection_map_memo = {'WALL': 'bus'} if walls_stay else {}
    b.segments += [*segments, *second]
    laid = {'new_segments': list(segments), 'new_vias': list(vias)}
    st = RoutingState(pcb_data=b, config=config())
    st.net_obstacles_cache = precompute_all_net_obstacles(b, [n for n, ps in b.pads_by_net.items() if len(ps) > 1], st.config, extra_clearance=0.0)
    st.working_obstacles = build_base_obstacle_map(b, st.config, [])
    st.layer_map, st.results = {F: 0, B: 1}, [laid]
    st.routed_net_ids += [3, 4]
    st.routed_results.update({3: laid, 4: laid})
    st.diff_pair_by_net_id.update({n: ('X', PAIR) for n in (3, 4)})
    if second:
        st.routed_results.update(dict.fromkeys((7, 8), {'new_segments': list(second), 'new_vias': []}))
    was = [(s.layer, s.start_x, s.start_y, s.end_x, s.end_y, s.net_id) for s in b.segments]
    with contextlib.redirect_stdout(io.StringIO()) as said:
        n = DL.give_way(st, [(name, PAIR) for name in names] + [('SECOND', DiffPairNet('SECOND', 7, 8, 'ROOMS', 'RING'))] * bool(second))
    return n, all(any(s is t for t in b.segments) for s in segments), st, said.getvalue(), was == [(s.layer, s.start_x, s.start_y, s.end_x, s.end_y, s.net_id) for s in b.segments]


n, there, st, said, _same = at_the_end(CUTS['new_segments'])
check('10. a pair that keeps a net from its only way is taken up, its two nets left to the follow-up, and that is said', n == 1 and not there and st.diff_pair_single_ended_nets == {3: 'P', 4: 'N'} and
      3 not in st.routed_results and st.results == [] and st.pair_diagnostics['X'] == dict(outcome='deferred', reason='shuts-others-in', stage='give-way', blocking_nets=['STUB']) and 'STUB' in said,
      (n, there, st.diff_pair_single_ended_nets, st.pair_diagnostics, said))
n, there, st, said, same = at_the_end(CLEAR['new_segments'])
check('10. ...one that leaves it a way stays', (n, there, same, said) == (0, True, True, '') and 3 in st.routed_results)
check('10. ...and one beside other copper that a later step lays again', at_the_end(CUTS['new_segments'], walls_stay=False)[:2] == (0, True))
n, there, st, said, same = at_the_end(CUTS['new_segments'], more=[seg(6.5, 4.8, 6.5, 5.2, 2)])
check('10. ...and one whose copper is not all that stands in the way, the board as it was', (n, there, same) == (0, True, True) and st.routed_results[3] is st.routed_results[4] and len(st.results) == 1, (n, there, same, said))

asks, apart = [], WO.WaysOn.apart
WO.WaysOn.apart = lambda self, net_id, *a, **k: (asks.append(self.called(net_id)), apart(self, net_id, *a, **k))[1]
try:
    clear, asked_clear = at_the_end(CLEAR['new_segments'], names=('X', 'Y', 'Z'))[:2], list(asks)
    asks.clear()
    given, asked_given = at_the_end(CUTS['new_segments'], names=('X', 'Y', 'Z'))[:2], list(asks)
    asks.clear()
    other, asked_other = at_the_end(CUTS['new_segments'], second=[seg(5, 9.6, 14, 9.6, 7), seg(5, 9.8, 14, 9.8, 8)])[:2], list(asks)
finally:
    WO.WaysOn.apart = apart
check('10. a net near three pairs is asked once as the board stands, not once a pair', clear == (0, True) and len(asked_clear) == len(set(asked_clear)) > 0, (clear, asked_clear))
check('10. ...and one shut in once more for each of them, without that one\'s copper', given == (1, False) and asked_given.count('STUB') == 1 + 3, (given, asked_given))
check('10. ...and the nets whose own copper was taken up are asked anew', other == (1, False) and 'N' in asked_other[:5] and {'P', 'N'} <= set(asked_other[5:]) and 'WALL' not in asked_other[5:], (other, asked_other))

# ---- 11: the pin R4.1 at (4, 14); its net has a pour on the other layer
def round_(r, net=3):
    """tracks all round that pin, their middles r off its middle"""
    return [seg(4 - r, 14 - r, 4 - r, 14 + r, net), seg(4 - r, 14 + r, 4 + r, 14 + r, net), seg(4 + r, 14 + r, 4 + r, 14 - r, net), seg(4 + r, 14 - r, 4 - r, 14 - r, net)]


by_pin = lambda W, cut: [(W.called(n), good) for n, _way, good in cut]      # noqa: E731
sizes = Wz.config.via_size / 2 + Wz.config.clearance + 0.05                 # (from the middle of a via to that of a track beside it)
tight, roomy = round_(sizes - 0.05), round_(sizes + 0.1)
got = Wz.cut_by(tight, [])
check('11. tracks round a pin, no room left for a via: it is shut in for good', by_pin(Wz, got) == [('POURED at R4.1', True)], by_pin(Wz, got))
check('11. ...with room for one it is not', Wz.cut_by(roomy, []) == [], by_pin(Wz, Wz.cut_by(roomy, [])))
check('11. ...nor with one side open', Wz.cut_by(tight[:3], []) == [])
held = Wz.to_hold(got, tight, [])
check('11. the way held for it is copper of its net', len(held) == 1 and held[0][0] == 6 and all(x.net_id == 6 for its in held[0][1:] for x in its) and (held[0][1] or held[0][2]), held)
tapped = ways(board(zones=[zone], segments=[seg(4, 14, 4.3, 14.3, 6)], vias=[Via(4.3, 14.3, 0.45, 0.2, [F, B], 6)]))
check('11. a pin with a via of its net on it is not asked for', [tapped.called(n) for n in tapped.near(near, [])] == ['POURED at R3.1'])
joined = ways(board(zones=[zone], segments=[seg(2, 14, 4, 14, 6)]))
check('11. two pins that hang together are asked for once', [joined.called(n) for n in joined.near(near, [])] == ['POURED at R3.1'], [joined.called(n) for n in joined.near(near, [])])
shut = board(zones=[zone], segments=round_(sizes - 0.05, 2))
shut._protection_map_memo = {'WALL': 'bus'}
check('11. one that stood shut in is not this copper\'s doing', ways(shut).cut_by(round_(sizes + 0.3), []) == [])
later = ways(board(zones=[zone], segments=round_(sizes - 0.05, 2)[:3]))
check('11. what a later step takes up shuts none in: the steps that tap the pin take it up', later.cut_by(tight[3:], []) == [], by_pin(later, later.cut_by(tight[3:], [])))
gnd = [Via(4 + dx, 14 + dy, 0.45, 0.2, [F, B], 6) for dx, dy in ((0.9, 0), (-0.9, 0), (0, 0.9), (0, -0.9))]
check('11. the vias of its own net that a pair brings are no wall to it', Wz.cut_by(roomy, gnd) == [] and Wz.cut_by([], gnd) == [])


both, off_ = ways(board(zones=[zone])), []
off = WO.remove_net_obstacles_from_cache
WO.remove_net_obstacles_from_cache = lambda on, entry: (off_.append((id(on), id(entry))), off(on, entry))[1]
try:
    got = both.cut_by(near, [])
finally:
    WO.remove_net_obstacles_from_cache = off
grounds_ = [g for g in (both.stands, both.good) if 6 in g.laid]
check('11. two of its pins asked: its copper is off each map once', len(both.near(near, [])) == 2 and grounds_ and all(off_.count((id(g.map), id(g.laid[6][1]))) <= 1 for g in grounds_) and any((id(g.map), id(g.laid[6][1])) in off_ for g in grounds_),
      [off_.count((id(g.map), id(g.laid[6][1]))) for g in grounds_])


def at_the_pin(segments):
    was, keep = board, globals()['board']
    globals()['board'] = lambda **kw: keep(zones=[zone], **kw)
    try:
        return at_the_end(segments)
    finally:
        globals()['board'] = was


n, there, st, said, _same = at_the_pin(tight)
check('11. at the end of the run a pair that keeps a pin shut in is taken up for it, and that is said', n == 1 and not there and st.pair_diagnostics['X']['blocking_nets'] == ['POURED at R4.1'] and 'R4.1' in said, (n, there, said))
check('11. ...one that leaves it room for a via stays', at_the_pin(roomy)[:2] == (0, True))
far = [seg(5.2, 14, 16, 14, 3), seg(5.2, 14.4, 16, 14.4, 4)]             # (its two lines go on side by side, away from the pin)
n, there, st, said, _same = at_the_pin(tight + far)
own = [s for s in st.pcb_data.segments if s.net_id in (3, 4)]
left = sorted((s.net_id, round(s.start_x, 2), s.start_y, s.end_x, s.end_y) for s in own)
check('11. a pair that goes on elsewhere gives way with its stretch round the pin alone: the rest of it stays', n == 0 and left == [(3, 6.0, 14, 16, 14), (4, 6.0, 14.4, 16, 14.4)], (n, left))
check('11. ...as the copper of its route, on the board and in the list of what is written, once', st.routed_results[3] is st.routed_results[4] is st.results[0] and len(st.results) == 1
      and sorted(map(id, st.results[0]['new_segments'])) == sorted(map(id, own)))
check('11. ...its two nets go to the next route step as those of a pair with pads beyond its trunk do, and that is said', st.diff_pair_single_ended_nets == {3: 'P', 4: 'N'}
      and set(DC.single_ended_followup_reasons(st, [('X', PAIR)]).values()) == {DC.PEELED_TERMINALS} and st.pair_diagnostics['X'].get('outcome') is None
      and 'the stretch of it round 1 pad(s)' in said and 'POURED at R4.1' in said, (st.diff_pair_single_ended_nets, st.pair_diagnostics, said))
Wn = WO.WaysOn(st.pcb_data, st.config, st.net_obstacles_cache)
check('11. ...and the pin has its way back, on the run\'s own maps too', Wn.cut_by([], []) == [] and all(len(Wn.apart(n_)) < 2 for n_ in Wn.pins if 'R4.1' in Wn.called(n_)))


def lane(end, wide=0.0):
    """tracks along both sides of that pin and on to x = END, too near for a via between them, closed on the left; WIDE: from x = 7 on that much farther apart"""
    r = sizes - 0.05
    out = [seg(4 - r, 14 - r, 4 - r, 14 + r, 3)]
    for k in (-1, 1):
        y, far_ = 14 + k * r, 14 + k * (r + wide)
        out += [seg(4 - r, y, 7, y, 3), seg(7, y, 7, far_, 3), seg(7, far_, end, far_, 3)] if wide else [seg(4 - r, y, end, y, 3)]
    return out


def shut_pins(segments, vias=()):
    b = board(zones=[zone], segments=segments, vias=vias)
    b._protection_map_memo = {'P': 'pair'}
    w = ways(b)
    return [w.called(n_) for n_ in w.pins if w.pieces(n_) and len(w.apart(n_)) > 1]


end = lambda x, wide=0.0: [seg(x, 14 - sizes - wide, x, 14 + sizes + wide, 3)]                                    # noqa: E731
check('11. a way that comes REACH out of the pin\'s pocket and then ends, no room for a via on it, is none', shut_pins(lane(7.5) + end(7.5)) == ['POURED at R4.1'], shut_pins(lane(7.5) + end(7.5)))
check('11. ...with its far end open it is one', shut_pins(lane(7.5)) == [], shut_pins(lane(7.5)))
check('11. ...and with room for a via farther on', shut_pins(lane(9, 0.5) + end(9, 0.5)) == [], shut_pins(lane(9, 0.5) + end(9, 0.5)))
check('11. ...and with a via of its net there', shut_pins(lane(7.5) + end(7.5), [Via(7.0, 14, 0.3, 0.15, [F, B], 6)]) == [], shut_pins(lane(7.5) + end(7.5), [Via(7.0, 14, 0.3, 0.15, [F, B], 6)]))
n, there, st, said, _same = at_the_pin(lane(7.5) + end(7.5))
check('11. ...a pair that leaves a pin only that gives way to it at the end of the run', 'POURED at R4.1' in said and st.diff_pair_single_ended_nets == {3: 'P', 4: 'N'}, (n, said))

# ---- 12
rnd = random.Random(5)
pads_ = [(Pad(component_ref='P', pad_number=str(k), global_x=rnd.uniform(0, 30), global_y=rnd.uniform(0, 20), local_x=0, local_y=0, size_x=rnd.uniform(.2, 3), size_y=rnd.uniform(.2, 3),
              shape=rnd.choice(('rect', 'circle', 'oval', 'roundrect')), layers=[F], net_id=1, net_name='', rect_rotation=rnd.choice((0, 0, 30))), [0]) for k in range(60)]
many, same = types.SimpleNamespace(runs=[([(x / 2, 7.0) for x in range(60)], [0, 1])], pads=pads_), 0
for step in (0.1, 0.05):
    at = GridCoord(step)
    for _ in range(12):
        x, y, w_, h_ = rnd.uniform(-2, 30), rnd.uniform(-2, 20), rnd.uniform(.5, 9), rnd.uniform(.5, 9)
        (i0, j0), (i1, j1) = at.to_grid(x, y), at.to_grid(x + w_, y + h_)
        some, all_ = ([sorted(c for c in cs if i0 <= c[0] <= i1 and j0 <= c[1] <= j1) for cs in WO.WaysOn.cells(many, at, *box)] for box in (((x, y, x + w_, y + h_),), ()))
        same += some == all_
check('12. in a window of the board, the cells of a piece without the pads that do not reach into it: those of all its pads that lie there', same == 24, same)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
