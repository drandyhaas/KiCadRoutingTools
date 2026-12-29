#!/usr/bin/env python3
"""A pass that redraws tracks asks of each new one whether it keeps off the areas closed to it (pcb_modification.keepout_clears_fn). Each point of the track was measured
against each edge of an area in turn: with the other side of an isolation barrier closed, a border of a thousand corners, the straightening took four times as long. An
area is one prepared shape now.

  1. the answers are the old ones: for random tracks beside, across and inside of random areas, with holes and without, at several margins;
  2. a track within the box round an area of 2000 corners and clear of it: no edge is measured by itself;
  3. an area that binds other nets, or lies on another layer, or whose tracks are allowed, closes nothing.

    python3 tests/test_closed_areas_by_shape.py
"""
import math
import os
import random
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import obstacle_map as OM                                                 # noqa: E402
import pcb_modification as PM                                             # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def board(areas):
    """a board of nothing but the net-bound AREAS"""
    info = types.SimpleNamespace(keepouts=[], mask_keepouts=[], mask_to_copper_clearance=0.0, copper_layers=['F.Cu', 'B.Cu'], stackup=[])
    return types.SimpleNamespace(nets={1: types.SimpleNamespace(name='A', net_id=1), 2: types.SimpleNamespace(name='B', net_id=2)}, footprints={}, vias=[], segments=[],
                                 pads_by_net={}, keepout_zones=[], zones=[], board_info=info, _net_keepouts=areas)


def star(x, y, r, corners, waves=5):
    return [(round(x + r * (1 + 0.3 * math.sin(waves * a)) * math.cos(a), 4), round(y + r * (1 + 0.3 * math.sin(waves * a)) * math.sin(a), 4))
            for a in (2 * math.pi * k / corners for k in range(corners))]


def area(ring, holes=(), clearance=0.0, **kw):
    return {'polygon': ring, 'holes': list(holes), 'layers': {'F.Cu'}, 'tracks_allowed': False, 'vias_allowed': False, 'nets': frozenset({'A'}), 'clearance': clearance, **kw}


def plain(areas, clearance, x1, y1, x2, y2, w):
    """the answer as it is defined: a point each 0.1 mm of the track, none inside of an area nor nearer to an edge than the margin"""
    for ko in areas:
        rings, margin = [ko['polygon'], *ko['holes']], (clearance if ko['clearance'] is None else ko['clearance']) + w / 2
        n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.1) + 1)
        for q in range(n + 1):
            x, y = x1 + q / n * (x2 - x1), y1 + q / n * (y2 - y1)
            if sum(OM.point_in_polygon(x, y, r) for r in rings) % 2 or any(OM.point_to_polygon_edge_distance(x, y, r) < margin for r in rings):
                return False
    return True


def main():
    print('1. the answers')
    rnd, other, refused, asked = random.Random(3), [], 0, 0
    for _ in range(40):
        areas = []
        for _k in range(rnd.choice([1, 2, 3])):
            x, y, r = rnd.uniform(5, 35), rnd.uniform(5, 35), rnd.uniform(2, 12)
            areas.append(area(star(x, y, r, rnd.choice([4, 9, 80])), [star(x, y, r * 0.4, 12, 0)] if rnd.random() < 0.5 else (), rnd.choice([None, 0.0, 0.3])))
        clearance = rnd.choice([0.0, 0.1, 0.2])
        clears = PM.keepout_clears_fn(board(areas), None, clearance)
        for _t in range(60):
            grid = rnd.choice([0.1, 0.05])
            x1, y1, long, turn = round(rnd.uniform(0, 40) / grid) * grid, round(rnd.uniform(0, 40) / grid) * grid, rnd.uniform(0.05, 8), rnd.randrange(8) * math.pi / 4
            track = x1, y1, x1 + long * round(math.cos(turn)), y1 + long * round(math.sin(turn))
            w = rnd.choice([0.0762, 0.127, 0.25, 1.0])
            want, got = plain(areas, clearance, *track, w), clears(*track, 'F.Cu', w, 1)
            asked, refused = asked + 1, refused + (not want)
            if want != got:
                other.append((track, w, want, got))
    ok(f'{asked} tracks, {refused} of them refused: each answer the one the edges give one by one', not other and 0 < refused < asked, other[:2])
    print('2. how it is asked')
    big, count = star(20, 20, 10, 2000), [0]
    each = OM.point_to_polygon_edge_distance
    OM.point_to_polygon_edge_distance = lambda *a: (count.__setitem__(0, count[0] + 1), each(*a))[1]
    try:
        clears = PM.keepout_clears_fn(board([area(big)]), None, 0.1)
        free = clears(19.0, 11.0, 21.0, 11.0, 'F.Cu', 0.25, 1)
    finally:
        OM.point_to_polygon_edge_distance = each
    ok('a track in the box of an area of 2000 corners and clear of it: no edge measured by itself', free and count[0] == 0 and min(p[1] for p in big) < 10, (free, count[0]))
    print('3. what closes nothing')
    ring = star(20, 20, 10, 40)
    for name, its in (('another net', area(ring, nets=frozenset({'B'}))), ('another layer', area(ring, layers={'B.Cu'})), ('an area for vias alone', area(ring, tracks_allowed=True))):
        ok(name, PM.keepout_clears_fn(board([its]), None, 0.1)(18, 20, 22, 20, 'F.Cu', 0.25, 1))
    ok('its own', not PM.keepout_clears_fn(board([area(ring)]), None, 0.1)(18, 20, 22, 20, 'F.Cu', 0.25, 1))
    print(f"\n{len(FAILS)} failed" if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
