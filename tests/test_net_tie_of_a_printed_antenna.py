#!/usr/bin/env python3
"""WHERE A NET TIE'S TWO PADS LIE TOGETHER IS MEASURED THERE, not over all of the part (obstacle_map._compute_net_tie_corridors).

  python3 tests/test_net_tie_of_a_printed_antenna.py

A coil printed on the board is a net tie of two pads, one of them the whole coil, drawn as a polygon for every stretch of it. Which cells of the map its
feed may pass it at was asked of every cell of a square round it, six million, against each of a thousand edges, for each of its pads: a quarter of an hour
in a pair step of half a minute, for a few thousand cells beside the feed. Now a polygon is asked about the cells round itself, and where the feed's copper
meets the coil only for the cells near the feed's own pad.

1. The corridors are those of the question asked cell by cell, with the grader's own functions: ties of a rectangle, turned too, a circle, an oval, a
   rounded rectangle, a pad of polygons, two pads on one side, two pads that do not touch; near the origin and past it, on both nets.
2. A coil of 40 mm: shut along its turns, open beside them and at its feed; fewer than a fifth of the cells of its square are asked, each about one polygon.
3. The way out of a tie: open, closed, from outside, from a cell shut itself; as a search from cell to cell finds it.
"""
import math
import os
import random
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import check_drc as C  # noqa: E402
import numpy as np  # noqa: E402
import obstacle_map as O  # noqa: E402
from kicad_parser import Pad  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pad(num, net, x, y, w, h, shape='rect', turned=0.0, polygons=None):
    p = Pad(component_ref='T1', pad_number=str(num), global_x=x, global_y=y, local_x=0, local_y=0, size_x=w, size_y=h, shape=shape, layers=['F.Cu'], net_id=net, net_name=f'N{net}',
            drill=0.0, pad_type='smd', rect_rotation=turned, roundrect_rratio=0.25 if shape == 'roundrect' else 0.0)
    p.polygons = polygons
    return p


def config(grid=0.05, clearance=0.1, track=0.1):
    c = GridRouteConfig()
    c.layers, c.grid_step, c.clearance, c.track_width = ['F.Cu', 'B.Cu'], grid, clearance, track
    return c


def corridors(pads, c):
    pcb = SimpleNamespace(footprints={'T1': SimpleNamespace(pads=pads, net_tie_groups=[sorted({p.pad_number for p in pads})])})
    got = O._compute_net_tie_corridors_impl(pcb, c, GridCoord(c.grid_step))
    return {(n, next(k for k, p in enumerate(pads) if id(p) == q)): way for n, its in got.items() for q, way in its.items()}


def asked_cell_by_cell(pads, c):
    """{(net, the partner's number): the cells SHUT}, by the scalar functions of the grader"""
    coord, half, out = GridCoord(c.grid_step), c.track_width / 2, {}
    for own in pads:
        partners, near = [p for p in pads if p.net_id != own.net_id], {}
        for p in partners:
            within, r = half + c.clearance + c.grid_step, (p.size_x + p.size_y) / 2 + 1.5
            (x0, y0), (x1, y1) = coord.to_grid(p.global_x - r, p.global_y - r), coord.to_grid(p.global_x + r, p.global_y + r)
            shut, beside = set(), set()
            for gx in range(x0, x1 + 1):
                for gy in range(y0, y1 + 1):
                    x, y = gx * c.grid_step, gy * c.grid_step
                    if C.point_to_pad_distance(x, y, p) > within:
                        continue
                    edge = C.tie_contact_on_edge(p)
                    if C.pad_copper_gap(own, p) > C.NET_TIE_CONTACT_EPS or C.point_to_pad_distance(*C.net_tie_contact_point(p, x, y), own) > (C.KICAD_DRC_EPSILON_MM if edge else C.NET_TIE_CONTACT_EPS):
                        shut.add((gx, gy))
                    elif not edge and all(C.point_to_pad_distance(x, y, q) > C.KICAD_DRC_EPSILON_MM for q in pads if q.net_id == own.net_id):
                        beside.add((gx, gy))
            near[id(p)] = shut, beside
        way_out = from_cell_to_cell(coord.to_grid(own.global_x, own.global_y), {q for s, b in near.values() for q in s | b})
        for p in partners:
            shut, beside = near[id(p)]
            key = own.net_id, next(k for k, q in enumerate(pads) if q is p)
            its = shut | beside if way_out else shut
            out[key] = out[key] & its if key in out else its
    return out


def from_cell_to_cell(start, shut):
    if not shut:
        return True
    (x0, x1), (y0, y1) = ((min(q[k] for q in shut), max(q[k] for q in shut)) for k in (0, 1))
    seen, todo = {start}, [start] if start not in shut else []
    while todo:
        x, y = todo.pop()
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return True
        for q in ((x + i, y + j) for i in (-1, 0, 1) for j in (-1, 0, 1)):
            if q not in seen and q not in shut:
                seen.add(q)
                todo.append(q)
    return False


def shut_of(way):
    gx, gy = O._unpacked(way.shut)
    return set(zip(gx.tolist(), gy.tolist()))


def bar(x0, y0, x1, y1, w, n=8):
    """a stretch of a coil as KiCad draws it: a line with round ends, as a polygon"""
    a = math.atan2(y1 - y0, x1 - x0)
    ends = [(x1, y1, a - math.pi / 2), (x0, y0, a + math.pi / 2)]
    return [(x + w / 2 * math.cos(t + math.pi * k / n), y + w / 2 * math.sin(t + math.pi * k / n)) for x, y, t in ends for k in range(n + 1)]


def main():
    L = [bar(0.2, 0.0, 1.6, 0.0, 0.3), bar(1.6, 0.0, 1.6, 1.2, 0.3), bar(1.6, 1.2, 0.4, 1.2, 0.3)]
    ties = {
        'two rectangles': [pad(1, 1, 0, 0.325, 0.95, 0.8), pad(2, 2, 0, 0, 0.5, 0.15)],
        'two rectangles, turned': [pad(1, 1, 0, 0.325, 0.95, 0.8, turned=30), pad(2, 2, 0, 0, 0.5, 0.2, turned=-20)],
        'a circle': [pad(1, 1, 0, 0, 0.8, 0.8, 'circle'), pad(2, 2, 0.45, 0, 0.5, 0.2)],
        'an oval': [pad(1, 1, 0, 0, 1.2, 0.6, 'oval'), pad(2, 2, 0.6, 0.1, 0.4, 0.2)],
        'a rounded rectangle': [pad(1, 1, 0, 0, 1.0, 0.7, 'roundrect'), pad(2, 2, 0.5, 0, 0.5, 0.25)],
        'a pad inside the other': [pad(1, 1, 0, 0, 1.4, 1.4, 'roundrect'), pad(2, 2, 0.1, 0.1, 0.3, 0.3)],
        'a pad of polygons': [pad(1, 1, 0, 0, 3.6, 2.8, 'custom', polygons=L), pad(2, 2, 0, 0, 0.5, 0.3)],
        'three pads': [pad(1, 1, 0, 0, 0.6, 0.6), pad(1, 1, 0.9, 0, 0.6, 0.6, 'circle'), pad(2, 2, 0.45, 0.2, 0.5, 0.2)],
        'two that do not touch': [pad(1, 1, 0, 0, 0.6, 0.6), pad(2, 2, 0.8, 0, 0.5, 0.5)],
    }
    for at in ((0.0, 0.0), (31.37, -4.21)):
        for name, pads in ties.items():
            for p in pads:
                p.global_x, p.global_y = p.global_x + at[0], p.global_y + at[1]
                p.polygons = p.polygons and [[(x + at[0], y + at[1]) for x, y in q] for q in p.polygons]
            c = config()
            got, want = corridors(pads, c), asked_cell_by_cell(pads, c)
            its = {k: shut_of(way) for k, way in got.items()}
            check(f'1. {name} at {at}: the cells shut are those the grader says', its == want and sum(map(len, want.values())) > 20, {k: (len(its.get(k, ())), len(want[k])) for k in want})
            if name == 'two rectangles':
                way = got[2, 0]
                every, (x0, y0, x1, y1) = set(way), way.box
                check('1. ...all others of its square are open', len(way) == len(every) == (x1 - x0 + 1) * (y1 - y0 + 1) - len(way.shut) and not every & shut_of(way), len(way))
                rows = np.array([[x, y] for x in range(x0 - 2, x1 + 3) for y in range(y0 - 2, y1 + 3)])
                check('1. ...and asked for one by one', {tuple(q) for q in rows[way.holds(rows[:, 0], rows[:, 1])].tolist()} == every)

    turns = [(20 - 0.8 * k, 21.5 - 0.8 * k) for k in range(4)]
    coil = [bar(x0, y0, x1, y1, 0.5) for a, b in turns for x0, y0, x1, y1 in ((-a, -b, a, -b), (a, -b, a, b), (a, b, -a, b), (-a, b, -a, -b + 0.8))]
    pads, asked, real = [pad(1, 1, -20, -21.5, 80, 86, 'custom', polygons=coil), pad(2, 2, -20, -21.5, 2.0, 1.5)], [0], O._pad_dist_le_batch

    def counted(xs, ys, p, tol):
        asked[0] += len(xs)
        return real(xs, ys, p, tol)
    O._pad_dist_le_batch = counted
    try:
        got = corridors(pads, config())
    finally:
        O._pad_dist_le_batch = real
    x0, y0, x1, y1 = got[2, 0].box
    inside = np.array([(x, y) for x, y in ((-20, 0), (0, 21.5), (19.2, 3), (-20.0, -21.5), (10, 10), (-30, -30))])
    check('2. a coil: shut along all its turns but for its feed, open beside them', got[2, 0].holds(*np.round(inside / 0.05).astype(int).T).tolist() == [False, False, False, True, True, True])
    check('2. ...the cells of its square not asked one by one', asked[0] < (x1 - x0 + 1) * (y1 - y0 + 1) / 5 and (x1 - x0 + 1) * (y1 - y0 + 1) > 5e6, (asked[0], (x1 - x0 + 1) * (y1 - y0 + 1)))

    rng, said = random.Random(1), []
    for _ in range(300):
        n, full = rng.randrange(3, 14), rng.uniform(0.2, 0.7)
        shut = {(x - 5, y - 9) for x in range(n) for y in range(n) if rng.random() < full}
        start = rng.randrange(-7, n - 3), rng.randrange(-11, n - 7)
        said.append((from_cell_to_cell(start, shut), O._tie_way_out(start, O._packed(*np.array(sorted(shut)).reshape(-1, 2).T))))
    check('3. the way out of a tie is what a search from cell to cell finds', all(a == b for a, b in said) and 50 < sum(a for a, _b in said) < 250, sum(a for a, _b in said))


if __name__ == '__main__':
    main()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
