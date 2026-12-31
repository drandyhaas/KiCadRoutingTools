#!/usr/bin/env python3
"""The ground of planned routes lifted for a gap is priced: each net its way crosses costs a via's worth a crossing
(net_rescue._price_lifted, plan_gives_way with KICAD_PLAN_TOGETHER=1).

  python3 tests/test_plan_gives_way_price.py

A net the plan walled in is asked with the planned routes near its gap taken off the board; each its way crosses is
taken up and laid again. Free to the search, their ground was crossed for nothing: a way across five nets where one
round them was a third as long.

The map, two copper layers, one lifted track (and, for 3, a second net's on the other layer):
1. a straight way across the track, and one at 45 degrees to it, pays one via's worth, whatever the length of the way
   before and after;
2. a way that runs along inside the track's ground pays one via's worth for coming in and going out, no more; two
   crossings of the one net pay two;
3. a via pays one via's worth for each net whose copper on ANY layer it stands too near, and a track over that cell on
   a layer clear of it next to nothing;
3b. of a dozen boards of tracks and vias at random, some past the window's edge, every cell's price is the one counted
   cell by cell over the whole window, for a net of the run's width and for a wide one.
3c. near an end of the search a via pays nothing: with that taken off the map beforehand every cell reads as it did while
   each look asked one end after the other (fails without the function).

The search (one gap of net A, one copper layer, 30 x 24 mm; walls with doors, lifted tracks across them):
4. three lifted nets stand across the straight way and a way round all three costs less than a via's worth: the way
   goes round and takes none;
5. a door crossed by three nets on the straight way, a door 3 mm off crossed by one, no other way: it takes the one;
6. a lifted net's track doubles back across the straight way: round it costs more than one via's worth and less than
   two. The way goes round; with one leg of it across the way alone, it crosses.

The remedy (plan_gives_way on a board of its own):
7. net A's way crosses the loop of planned net B and passes planned net D at the clearance itself: B alone is taken up
   and laid again, D's track stands.

4, 5 and 6 fail on a tree that gives the search lifted ground for nothing; 7 on one that reads a spacing a rounding
error under the clearance as too near.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

from kicad_parser import BoardInfo                                        # noqa: E402
from routing_config import GridRouteConfig                                # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                  # noqa: E402

import net_rescue as NR                                                   # noqa: E402

A, WALL = 1, 2
TRACK, CLEAR, STEP = 0.15, 0.15, 0.1
BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def cfg(layers=('F.Cu',)):
    c = GridRouteConfig()
    c.layers, c.grid_step, c.clearance, c.track_width, c.via_size, c.via_drill = \
        list(layers), STEP, CLEAR, TRACK, 0.5, 0.3
    c.via_cost = 75                 # (the boards here are made for it)
    return c


def map_checks():
    from grid_router import GridObstacleMap
    if not hasattr(NR, '_price_lifted'):
        for what in ('1. a crossing', '2. inside', '3. a via'):
            check(what, False, 'lifted ground has no price on this tree')
        return
    c = cfg(('F.Cu', 'B.Cu'))
    one = c.via_cost_units()
    window = make_pcb(nets={n: make_net(n, f'L{n}') for n in (7, 8)}, segments=[], pads_by_net={}, board_info=BoardInfo(
        layers={0: 'F.Cu', 1: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 10.0, 10.0)))
    m = GridObstacleMap(2)
    lifted = [(7, [make_seg(5.0, 2.0, 5.0, 8.0, net_id=7, width=TRACK, layer='F.Cu')]),
              (8, [make_seg(2.0, 5.0, 8.0, 5.0, net_id=8, width=TRACK, layer='B.Cu')])]
    c2, _prices = NR._price_lifted(m, c, A, lifted, window)
    pay = lambda cells, li=0: sum(m.get_layer_region_cost(x, y, li) for x, y in cells)                 # noqa: E731
    straight, diag = pay([(x, 40) for x in range(0, 100)]), pay([(x, x) for x in range(0, 100)])
    check('1. a way across the track pays one via\'s worth, straight and at 45 degrees', straight == diag == one,
          f'{straight / one:.2f} and {diag / one:.2f} via(s)')
    along = pay([(x, 30) for x in range(30, 51)] + [(50, y) for y in range(31, 71)] + [(x, 70) for x in range(51, 80)])
    twice = pay([(x, 30) for x in range(30, 71)] + [(x, 40) for x in range(70, 29, -1)])
    check('2. along inside the track\'s ground: one via\'s worth in and out, no more; crossed twice: two',
          along == one and twice == 2 * one, f'{along / one:.2f} and {twice / one:.2f} via(s)')
    at = lambda x, y: m.get_stub_proximity_cost(x, y) * c2.via_proximity_cost_int()                     # noqa: E731
    check('3. a via pays for each net on any layer it stands too near; a track over the cell next to nothing',
          at(50, 50) == 2 * one and at(50, 30) == at(30, 50) == one and at(20, 20) == 0
          and m.get_stub_proximity_cost(30, 50) <= 1000 // 10,
          f'{at(50, 50) / one:.2f}, {at(50, 30) / one:.2f}, {at(30, 50) / one:.2f}, {at(20, 20) / one:.2f} via(s); '
          f'a track {m.get_stub_proximity_cost(30, 50)} of a step\'s 1000')


def counted():
    """3b: the prices on the map against the ones of every cell of the window counted one by one"""
    import random
    from grid_router import GridObstacleMap
    from obstacle_cache import _NetItems, precompute_net_obstacles
    from synth import make_via
    rnd, wrong = random.Random(5), []
    for k in range(12):
        c, w, at = cfg(('F.Cu', 'B.Cu')), 61, lambda: round(rnd.uniform(-0.5, 6.5), 2)
        if k % 2:
            c.power_net_widths = {A: 0.5}
        nets = {n: make_net(n, f'L{n}') for n in (A, 7, 8)}
        window = make_pcb(nets=nets, segments=[], pads_by_net={}, board_info=BoardInfo(
            layers={0: 'F.Cu', 1: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 6.0, 6.0)))
        lifted = [(n, [make_seg(at(), at(), at(), at(), net_id=n, width=TRACK, layer=rnd.choice(c.layers)) for _ in range(2)]
                   + [make_via(at(), at(), net_id=n, size=0.5, drill=0.3)]) for n in (7, 8)]
        track, via, unit = {}, {}, c.via_cost_units()
        margins = c.track_margins_for_net(A)
        for n, copper in lifted:
            items = _NetItems()
            for o in copper:
                (items.vias if hasattr(o, 'drill') else items.segments).append(o)
            d = precompute_net_obstacles(window, n, c, _items=items)
            inside = lambda x, y: 0 <= x < w and 0 <= y < w                                             # noqa: E731
            for li in (0, 1):
                m = margins[li] if hasattr(margins, '__len__') else margins
                hit = {(x, y) for x, y, l_ in d.blocked_cells.tolist() if l_ == li and inside(x, y)}
                hit |= {(x, y) for x, lo, hi, l_ in d.blocked_cell_spans.tolist() if l_ == li for y in range(lo, hi + 1) if inside(x, y)}
                r = int(m)
                hit = {(x + i, y + j) for x, y in hit for i in range(-r, r + 1) for j in range(-r, r + 1)
                       if i * i + j * j <= m * m and inside(x + i, y + j)}
                for x, y in hit:
                    if any(inside(x + i, y + j) and (x + i, y + j) not in hit for i in (-1, 0, 1) for j in (-1, 0, 1)):
                        track[li, x, y] = track.get((li, x, y), 0) + int(round(unit / 2))
            for x, y in ({tuple(v) for v in d.blocked_vias.tolist()}
                         | {(x, y) for x, lo, hi in d.blocked_via_spans.tolist() for y in range(lo, hi + 1)}):
                if inside(x, y):
                    via[x, y] = via.get((x, y), 0) + int(round(unit / 1000))
        m = GridObstacleMap(2)
        NR._price_lifted(m, c, A, lifted, window)
        cells = [(x, y) for x in range(-3, w + 3) for y in range(-3, w + 3)]
        got = ({(li, x, y): m.get_layer_region_cost(x, y, li) for x, y in cells for li in (0, 1) if m.get_layer_region_cost(x, y, li)},
               {(x, y): m.get_stub_proximity_cost(x, y) for x, y in cells if m.get_stub_proximity_cost(x, y)})
        if got != (track, via) or not track or not via or bool(k % 2) != (max(margins, default=0) > 0 if hasattr(margins, '__len__') else margins > 0):
            wrong.append((k, len(got[0]), len(track), len(got[1]), len(via), margins))
    check('3b. the prices counted cell by cell, on a dozen boards of copper at random', not wrong, wrong[:3] or '')


def off_the_ends():
    """3c: near an end of the search a via pays nothing for lifted ground. Taken off the map before the search that is what every look at a cell
    read while each end was asked, one after the other"""
    import random
    import numpy as np
    from grid_router import GridObstacleMap
    from single_ended_routing import _price_vias_off_ends
    rnd, wrong, off = random.Random(3), [], 0
    for k in range(30):
        w, r = 70, rnd.randrange(1, 9)
        prices = np.array([(x, y, rnd.randrange(1, 90)) for x in range(-3, w) for y in range(-5, w) if rnd.random() < 0.6], dtype=np.int32)
        ends = [(rnd.randrange(-20, w + 20), rnd.randrange(-20, w + 20)) for _ in range(rnd.choice((1, 3, 40)))]
        ends += ends[:2]
        asked, taken = GridObstacleMap(2), GridObstacleMap(2)
        for m in (asked, taken):
            m.set_stub_proximity_batch(prices)
        asked.set_endpoint_exempt(ends, r)
        taken.set_endpoint_exempt([(0, 0)], 40)             # (what an earlier search left there)
        _price_vias_off_ends(taken, prices, ends, r)
        read = [[m.get_stub_proximity_cost(x, y) for x in range(-30, w + 30) for y in range(-30, w + 30)] for m in (asked, taken)]
        off += sum(prices[:, 2]) - sum(read[1])
        if read[0] != read[1]:
            wrong.append((k, r, len(ends)))
    check('3c. off the map near the ends: the price every look had read there, on thirty maps at random', not wrong and off > 0, wrong[:3] or '')


def ask(walls, lifted, y=12.0):
    """the way of A's one gap, (3, y) to (27, y), with `lifted` {net: [(x1, y1, x2, y2)]} off the board ->
    (its length, the nets it crosses in the order of its way, how often)"""
    from rip_restore import _conflict_sweep
    from types import SimpleNamespace
    bi = BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(0.0, 0.0, 30.0, 24.0))
    pads = {A: [make_pad(A, x, y, ref=r, num='1', net_name='A', size_x=0.3, size_y=0.3, layers=('F.Cu',))
                for r, x in (('U1', 3.0), ('U2', 27.0))], WALL: []}
    nets = {A: make_net(A, 'A'), WALL: make_net(WALL, 'W')}
    objs = [make_seg(*xy, net_id=n, width=TRACK, layer='F.Cu') for n, rows in lifted.items() for xy in rows]
    for n in lifted:
        nets[n] = make_net(n, f'L{n}')
        pads[n] = []
    for n, net in nets.items():
        net.pads = pads[n]
    pcb = make_pcb(nets=nets, segments=[make_seg(*w, net_id=WALL, width=0.2, layer='F.Cu') for w in walls],
                   pads_by_net=pads, board_info=bi)
    pcb.zones = []
    c = cfg()
    kw = {'lifted': [(n, [o for o in objs if o.net_id == n]) for n in lifted]} if hasattr(NR, '_price_lifted') else {}
    with contextlib.redirect_stdout(io.StringIO()):
        r, _u = NR._attempt_edge(pcb, A, (24.0, 3.0, y, 27.0, y), c, {}, island_points={(27.0, y)}, run_grid=True, **kw)
    if r is None:
        return None, []
    way = SimpleNamespace(segments=r['new_segments'], vias=[])
    length = sum(((s.start_x - s.end_x) ** 2 + (s.start_y - s.end_y) ** 2) ** 0.5 for s in way.segments)
    return length, sorted(o.net_id for o in objs if _conflict_sweep(way, c, set(), [o], [], tol=1e-6))


def remedy():
    """A's pads at (2, y) and (18, y), a wall with one door between them; B's two pads this side of it, its planned route
    a loop with one leg close before the door; D's planned route beyond the door, along the line between A's
    pads, the clearance off it -> (the nets taken up, D's track standing, parts)"""
    import types
    import plan_together as PT
    B, D, y = 3, 4, 6.4                                       # (6.7 - 6.4 is 0.3 less a rounding error)
    bi = BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(0.0, 0.0, 20.0, 12.0))
    at = {A: ((2.0, y), (18.0, y)), B: ((6.0, 5.0), (6.8, 5.0)), D: ((9.0, 7.6), (15.0, 7.6))}
    pads = {n: [make_pad(n, x, py, ref=f'U{n}{i}', num='1', net_name='XABD'[n - 1] if n > 1 else 'A', size_x=0.1,
                         size_y=0.1, layers=('F.Cu',)) for i, (x, py) in enumerate(v)] for n, v in at.items()}
    nets = {n: make_net(n, 'A' if n == A else 'XABD'[n - 1]) for n in at}
    for n, net in nets.items():
        net.pads = pads[n]
    seg = lambda n, *xy: make_seg(*xy, net_id=n, width=TRACK, layer='F.Cu')                             # noqa: E731
    loop = [(6.0, 5.0), (6.0, 8.0), (7.6, 8.0), (7.6, 5.0), (6.8, 5.0)]     # (its leg closes the door behind it)
    line = [(9.0, 7.6), (9.0, y + 0.3), (15.0, y + 0.3), (15.0, 7.6)]
    routes = {n: [seg(n, *a, *b) for a, b in zip(way, way[1:])] for n, way in ((B, loop), (D, line))}
    wall = [make_seg(8.0, -1.0, 8.0, 6.05, net_id=WALL, width=0.1, layer='F.Cu'),
            make_seg(8.0, 7.2, 8.0, 13.0, net_id=WALL, width=0.1, layer='F.Cu'),
            # (a passage beyond the door that leaves the way the one row at the clearance from D)
            make_seg(8.0, y - 0.3, 15.5, y - 0.3, net_id=WALL, width=0.1, layer='F.Cu'),
            make_seg(8.0, 8.2, 15.5, 8.2, net_id=WALL, width=0.1, layer='F.Cu')]
    nets[WALL], pads[WALL] = make_net(WALL, 'W'), []
    pcb = make_pcb(nets=nets, segments=wall + routes[B] + routes[D], pads_by_net=pads, board_info=bi)
    pcb.zones = []
    res = {n: {'net_name': nets[n].name, 'net_id': n, 'new_segments': list(r), 'new_vias': []} for n, r in routes.items()}
    st = types.SimpleNamespace(pcb_data=pcb, config=cfg(), routed_results=res, results=[], remaining_net_ids=[A],
                               routed_net_ids=[B, D], restore_protected_net_ids=set(), working_obstacles=None,
                               net_obstacles_cache=None, net_history={}, route_index=0)
    PT.KEPT.clear()
    PT.KEPT.update(nets[n].name for n in (B, D))
    kw = {'after_rescue': True} if 'after_rescue' in NR.plan_gives_way.__code__.co_varnames else {}
    with contextlib.redirect_stdout(io.StringIO()):
        out = NR.plan_gives_way(st, [(nets[n].name, n) for n in (A, B, D)], net_clearances={}, **kw)
    PT.KEPT.clear()
    parts = {nets[n].name: NR._net_component_info(pcb, n)[0] for n in (A, B, D)}
    return (out or {}).get('moved'), all(any(s is t for s in pcb.segments) for t in routes[D]), parts, nets[B].name


def main():
    map_checks()
    counted()
    off_the_ends()
    length, hit = ask([], {n: [(9.0 + n, 9.5, 9.0 + n, 14.0)] for n in (3, 4, 5)})
    check('4. a way round three lifted nets for less than a via\'s worth: it takes none', length is not None
          and hit == [], f'way {length and round(length, 1)} mm, across {hit}')
    walls = [(15.0, -1.0, 15.0, 8.2), (15.0, 9.8, 15.0, 11.2), (15.0, 12.8, 15.0, 25.0)]         # doors at y 9 and 12
    # (the ground beside the straight door is closed by the walls its three nets' tracks end on)
    walls += [(12.8, 10.6, 17.0, 10.6), (12.8, 13.4, 17.0, 13.4)]
    length, hit = ask(walls, {3: [(14.0, 10.9, 14.0, 13.1)], 4: [(16.0, 10.9, 16.0, 13.1)],
                               5: [(13.2, 10.9, 13.2, 13.1)], 6: [(14.0, 7.0, 16.0, 11.0), (14.0, 7.0, 14.0, 9.9),
                                                                 (14.0, 9.9, 14.0, 10.3)]})
    check('5. three nets across the straight door, one across the door beside it: it takes the one',
          length is not None and set(hit) == {6}, f'way {length and round(length, 1)} mm, across {sorted(set(hit))}')
    top = 1.0                                               # (the track's upper end: round it is some 9 mm longer)
    legs = [(13.0, top, 13.0, 24.5), (17.0, top, 17.0, 24.5), (13.0, top, 17.0, top)]
    round_, hit2 = ask([], {3: legs})
    over, hit1 = ask([], {3: [(15.0, top, 15.0, 24.5)]})
    check('6. a net that doubles back across the way is gone round, where one crossing of it is taken',
          round_ is not None and over is not None and hit2 == [] and hit1 == [3],
          f'doubled: {round_ and round(round_, 1)} mm across {hit2}; single: {over and round(over, 1)} mm across {hit1}')
    moved, stands, parts, b = remedy()
    check('7. the net across the way is taken up, the one it passes at the clearance itself stands',
          moved == {'A': [b]} and stands and set(parts.values()) == {1}, f'taken up {moved}, parts {parts}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
