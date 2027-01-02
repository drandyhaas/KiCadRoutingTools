#!/usr/bin/env python3
"""How far a track stands from other nets' copper is answered by the compiled router (rust_router/src/room.rs), which keeps the board's copper by place and
measures what stands near. The answers are those of the plain formulas over every piece of copper, to the last bit.

1. Tracks of every length, in the 45 degree directions and not, some of no length and a centimetre broad, and vias: measured at points 0.02 mm apart and
   between the lines, with what each net asks beyond the clearance. Once a wide round piece was lost, so a net was laid 0.1 mm over a via.
2. Pads, turned, rounded, oval and drawn, and holes without copper, round and long.
3. Who asks only whether it is less than a number hears the right distance below it, and else nothing less than it.
4. The board's edges and the cut-outs in it, for a track and for a point.
5. The region of a keep-out, of four hundred sides and with holes: which tracks and vias reach into it (net_keepouts.audit_items).
6. A track that ends well before another net's in the same slanted line may lie there. What had refused the track tried before it was remembered as a line, and by
   the last digit of its ends that line crossed the next one: a no that the copper does not give.

    python3 tests/test_foreign_seg_rows.py
"""
import math
import os
import random
import sys

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), TESTS_DIR]

import check_drc as CD                                           # noqa: E402
import net_keepouts as NK                                        # noqa: E402
import pcb_modification as PM                                    # noqa: E402
import single_ended_routing as SER                               # noqa: E402
from geometry_utils import pad_corner_radius, point_to_segment_distance, segment_to_segment_distance, segments_intersect  # noqa: E402
from kicad_parser import BoardInfo, Pad, Segment, Via            # noqa: E402
from obstacle_map import point_in_polygon                        # noqa: E402
from routing_config import GridRouteConfig                       # noqa: E402
from synth import make_net, make_pcb                             # noqa: E402

FAILS = []
FAR = 5.0                                                        # (nobody asks about copper farther off than that)


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)[:400]}")
    if not ok:
        FAILS.append(what)


def board(r, size=40.0):
    """SIZE mm square, full of tracks, vias and pads of nets 1 to 30"""
    segs, vias, pads = [], [], []
    for _ in range(900):
        x, y, a = r.uniform(0, size), r.uniform(0, size), r.choice((r.randrange(8) * math.pi / 4, r.uniform(0, 6.283)))
        mm, w = r.choice(((0.0, 1.6), (0.0, 10.0), (0.4, .15), (2.0, .15), (7.0, .3), (30.0, .127), (11.0, 2.5))) if r.random() < .9 else (0.0, 0.3)
        segs.append(Segment(x, y, x + mm * math.cos(a), y + mm * math.sin(a), w, r.choice(('F.Cu', 'F.Cu', 'B.Cu')), r.randrange(1, 31)))
    for _ in range(120):
        d = r.choice((.45, .6, 3.0))
        vias.append(Via(r.uniform(0, size), r.uniform(0, size), d, d / 2, ['F.Cu', 'B.Cu'], r.randrange(1, 31)))
    for k in range(200):
        x, y, net, sx, sy = r.uniform(0, size), r.uniform(0, size), r.randrange(1, 31), r.choice((.3, .6, 2.5)), r.choice((.3, 1.5, 6.0))
        p = Pad(component_ref=f'P{k}', pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=sx, size_y=sy, layers=['F.Cu'], net_id=net,
                net_name=f'N{net}', shape=r.choice(('rect', 'oval', 'circle', 'roundrect', 'custom')), roundrect_rratio=.25, rect_rotation=r.choice((0.0, 0.0, 30.0, -45.0)))
        if p.shape == 'circle':
            p.size_y = p.size_x
        if p.shape == 'custom':
            p.rect_rotation, p.polygons = 0.0, [[(x - sx, y - sy), (x + sx, y - sy), (x + sx, y + sy), (x, y + .2), (x - sx, y + sy)], [(x + sx + .3, y), (x + sx + .8, y), (x + sx + .8, y + .4)]]
        pads.append(p)
    for k in range(60):
        d, long = r.choice((.5, 3.2)), r.choice((0.0, 0.0, 2.0))
        pads.append(Pad(component_ref=f'H{k}', pad_number='', global_x=r.uniform(0, size), global_y=r.uniform(0, size), local_x=0.0, local_y=0.0, size_x=d + long, size_y=d, layers=['*.Cu'],
                        net_id=r.randrange(1, 31), net_name='', shape='oval', drill=d, drill_w=d + long, drill_h=d, pad_type='np_thru_hole'))
    nets = {i: make_net(i, f'N{i}') for i in range(1, 31)}
    info = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, size, size))
    return make_pcb(nets=nets, segments=segs, vias=vias, pads_by_net={i: [p for p in pads if p.net_id == i] for i in nets}, board_info=info)


def asked(r, pcb, n):
    """the tracks asked about: of a length, in a direction, near copper and not, some of them another track of the board"""
    for _ in range(n):
        s = r.choice(pcb.segments)
        x, y, mm, a = s.start_x + r.choice((0, .05, .3)), s.start_y + r.choice((0, -.1, .7)), r.choice((0.0, .1, .5, 3.0, 9.0)), r.randrange(8) * math.pi / 4
        yield (s.net_id if r.random() < .3 else r.randrange(1, 31)), *((s.start_x, s.start_y, s.end_x, s.end_y) if r.random() < .3 else
                                                                       (x, y, x + mm * math.cos(a), y + mm * math.sin(a)))


# the plain formulas ------------------------------------------------------------------------------------------------------------------------------------
def points(x1, y1, x2, y2):
    """the places at which a track is measured"""
    t = np.linspace(0.0, 1.0, max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.02) + 1) + 1)
    return x1 + (x2 - x1) * t, y1 + (y2 - y1) * t


def to_lines(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(l2 > 0, np.clip(((px - ax) * dx + (py - ay) * dy) / l2, 0.0, 1.0), 0.0)
    return np.hypot(px - (ax + t * dx), py - (ay + t * dy))


def between(x1, y1, x2, y2, ax, ay, bx, by):
    """from one line to each of many"""
    d = np.minimum(np.minimum(to_lines(x1, y1, ax, ay, bx, by), to_lines(x2, y2, ax, ay, bx, by)), np.minimum(to_lines(ax, ay, x1, y1, x2, y2), to_lines(bx, by, x1, y1, x2, y2)))
    c1, c2 = ((x2 - x1) * (v - y1) - (y2 - y1) * (u - x1) for u, v in ((ax, ay), (bx, by)))
    c3, c4 = ((bx - ax) * (v - ay) - (by - ay) * (u - ax) for u, v in ((x1, y1), (x2, y2)))
    return np.where((c1 * c2 < 0) & (c3 * c4 < 0), 0.0, d)


def of_lines(rows, asks, q, exact):
    """of the lines ROWS of other nets [(net, x1, y1, x2, y2, half width)]"""
    net, line = q[0], q[1:]
    its = np.array([(*r[1:], asks.get(r[0], 0.0)) for r in rows if r[0] != net], dtype=float).T
    ax, ay, bx, by, half, more = its
    if exact:
        d = between(*line, ax, ay, bx, by)
    else:
        px, py = points(*line)
        d = to_lines(px[:, None], py[:, None], ax[None], ay[None], bx[None], by[None]).min(axis=0)
    return float((d - half - more).min())


def of_pad(p, q):
    px, py = points(*q[1:])
    if p.polygons:
        return min(CD.point_to_pad_distance(float(x), float(y), p) for x, y in zip(px, py))
    a, corner = math.radians(p.rect_rotation), pad_corner_radius(p)
    c, s = (math.cos(a), math.sin(a)) if p.rect_rotation else (1.0, 0.0)
    dx, dy = px - p.global_x, py - p.global_y
    u, v = np.abs(dx * c + dy * s) - (p.size_x / 2 - corner), np.abs(-dx * s + dy * c) - (p.size_y / 2 - corner)
    return float((np.hypot(np.maximum(u, 0.0), np.maximum(v, 0.0)) - corner).min())


def same(got, want):
    """[(how many are near enough to matter, those of them that differ)]"""
    near = [(g, w) for g, w in zip(got, want) if min(g, w) < FAR - .5]
    return len(near), [(g, w) for g, w in near if g != w]


def copper(r):
    pcb, classes = board(r), {n: .1 + .05 * (n % 4) for n in range(1, 31)}
    excess, its = {n: max(0.0, v - .15) for n, v in classes.items()}, list(asked(r, pcb, 1500))
    lines = [(s.net_id, s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2) for s in pcb.segments if s.layer == 'F.Cu']
    dots = [(v.net_id, v.x, v.y, v.x, v.y, v.size / 2) for v in pcb.vias]
    for exact in (False, True):
        for more, kw in (({}, {}), (excess, {'net_clearances': classes, 'base_clearance': .15})):
            got = [SER._seg_foreign_seg_dist(pcb, *q, 'F.Cu', exact=exact, **kw) for q in its]
            n, other = same(got, [of_lines(lines + dots, more, q, exact) for q in its])
            check(f'1. {n} tracks from the nearest copper, {"between the lines" if exact else "point by point"}{", with what its net asks" if more else ""}', n > 1000 and not other, (len(other), other[:3]))
    low = [(SER._seg_foreign_seg_dist(pcb, *q, 'F.Cu', exact=False, need=.3), SER._seg_foreign_seg_dist(pcb, *q, 'F.Cu', exact=False)) for q in its]
    pads = [p for ps in pcb.pads_by_net.values() for p in ps]
    nid, ax, ay, bx, by, half = SER._foreign_hole_capsules(pcb)[:6]
    want = [min(of_pad(p, q) for p in pads if p.net_id != q[0]) for q in its[:400]]
    n, other = same([SER._seg_foreign_pad_dist(pcb, *q, 'F.Cu') for q in its[:400]], want)
    check(f'2. {n} tracks from the nearest pad', n > 200 and not other, (len(other), other[:3]))
    holes = list(zip(*(c.tolist() for c in (nid, ax, ay, bx, by, half))))
    n, other = same([SER._seg_foreign_hole_dist(pcb, *q) for q in its], [of_lines(holes, {}, q, True) for q in its])
    check(f'2. ...and {n} from the nearest hole', n > 1000 and not other, (len(other), other[:3]))
    low += [(SER._seg_foreign_pad_dist(pcb, *q, 'F.Cu', need=.3), SER._seg_foreign_pad_dist(pcb, *q, 'F.Cu')) for q in its]
    bad = [(g, w) for g, w in low if (g != w if w < .3 else g < .3)]
    check(f'3. asked whether it is less than 0.3 mm: {sum(w < .3 for _g, w in low)} are', not bad and 100 < sum(w < .3 for _g, w in low) < len(low) - 100, (len(bad), bad[:3]))


def edges(r):
    ring = [(20 + (18 + 2 * math.sin(7 * a)) * math.cos(a), 20 + (18 + 2 * math.sin(7 * a)) * math.sin(a)) for a in (2 * math.pi * k / 200 for k in range(200))]
    rings = CD.EdgeRings([ring, [(10.0, 10.0), (14.0, 10.0), (14.0, 13.0), (10.0, 13.0)]])
    sides = np.array([(*a, *b) for its in rings for a, b in zip(its, its[1:] + its[:1])]).T
    its = [tuple(r.uniform(0, 40) for _ in range(4)) for _ in range(300)] + [(x, y, x + r.uniform(-1, 1), y + r.uniform(-1, 1)) for x, y in ((r.uniform(0, 40), r.uniform(0, 40)) for _ in range(700))]
    other = [(a, b) for a, b in ((CD._segment_to_rings_distance(*q, rings), float(between(*q, *sides).min())) for q in its) if abs(a - b) > 1e-12]
    check('4. a track from the board\'s edges', not other, (len(other), other[:3]))
    other = [(a, b) for a, b in ((CD._point_to_rings_distance(*q[:2], rings), min(point_to_segment_distance(*q[:2], *s) for s in zip(*sides.tolist()))) for q in its) if a != b]
    check('4. ...and a point', not other, (len(other), other[:3]))


def regions(r):
    """keep-outs with holes in them against tracks and vias, as the plain formulas have it: an end inside by the count of sides to its right, or a side too near"""
    wave = lambda x, y, size, n: [(x + size * (1 + .2 * math.sin(9 * a)) * math.cos(a), y + size * (1 + .2 * math.sin(5 * a)) * math.sin(a)) for a in (2 * math.pi * k / n for k in range(n))]      # noqa: E731
    kos = [dict(name=f'K{k}', polygon=wave(x, y, 9.0, 400), holes=[wave(x + 2, y, 2.0, 60), wave(x - 3, y - 1, 1.0, 5)], layers={'F.Cu'}, tracks_allowed=False, vias_allowed=False, nets={'N1', 'N2'},
                clearance=gap) for k, (x, y, gap) in enumerate(((12.0, 12.0, 0.0), (25.0, 24.0, 0.3)))]
    pcb = board(r)
    vias = pcb.vias + [Via(r.uniform(0, 40), r.uniform(0, 40), .6, .3, ['F.Cu', 'B.Cu'], r.choice((1, 2, 3))) for _ in range(400)]
    segs = [Segment(x, y, x + r.uniform(-2, 2), y + r.uniform(-2, 2), .2, r.choice(('F.Cu', 'F.Cu', 'B.Cu')), r.choice((1, 2, 3))) for x, y in ((r.uniform(0, 40), r.uniform(0, 40)) for _ in range(900))]

    def reaches(ko, x1, y1, x2, y2, reach):
        rings = [ko['polygon'], *ko['holes']]
        if any(sum(point_in_polygon(x, y, ring) for ring in rings) % 2 for x, y in ((x1, y1), (x2, y2))):
            return True
        return any(segment_to_segment_distance(x1, y1, x2, y2, *a, *b) < reach - 1e-6 for ring in rings for a, b in zip(ring, ring[1:] + ring[:1]))
    want = []
    for ko in kos:
        want += [(ko['name'], 'track', id(s)) for s in segs if s.layer == 'F.Cu' and s.net_id < 3 and reaches(ko, s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2 + ko['clearance'])]
        want += [(ko['name'], 'via', id(v)) for v in vias if v.net_id < 3 and reaches(ko, v.x, v.y, v.x, v.y, v.size / 2 + NK.past_rim(ko, v.size, v.drill))]
    got = [(ko['name'], kind, id(it)) for ko, kind, it in NK.audit_items(pcb, segs, vias, kos)]
    kinds = [sum(k == kind for _n, k, _i in want) for kind in ('track', 'via')]
    check(f'5. {kinds[0]} tracks and {kinds[1]} vias reach into two keep-outs', got == want and min(kinds) > 80, (len(got), len(want), [g for g in got if g not in want][:3]))


def in_one_line():
    """Two tracks tried one after the other in one slanted line with a third that stands there: the first ends 0.14 mm before it, which is too near, the second
    0.28 mm, which is not. Of many such lines those are taken where the last digit of the ends makes the second seem to cross the third."""
    r, n, other = random.Random(5), 0, []
    for _ in range(20000):
        x, y, u, v = r.randrange(50, 3000) / 10, r.randrange(50, 3000) / 10, *r.choice(((1, 1), (1, -1), (-1, 1)))
        a, b, near, off, end = [(round(x + u * k, 4), round(y + v * k, 4)) for k in (lambda mm, far: (0, mm, mm + .1, mm + .2, mm + far))(r.choice((.35, .7, 1.05, 4.2)), r.choice((.6, 1.7, 7.8)))]
        if not segments_intersect(*end, *off, *b, *a):
            continue
        pcb = make_pcb(nets={1: make_net(1, 'A'), 2: make_net(2, 'B')}, segments=[Segment(*b, *a, .1, 'F.Cu', 1)], vias=[], pads_by_net={1: [], 2: []},
                       board_info=BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(0.0, 0.0, 300.0, 300.0)))
        clears = PM.track_clears_fn(pcb, GridRouteConfig(clearance=.1, track_width=.1, layers=['F.Cu']), .1, {}, .2)[0]
        n += 1
        if (clears(*end, *near, 'F.Cu', 2, .1), clears(*end, *off, 'F.Cu', 2, .1)) != (False, True):
            other.append((b, a, end, off))
    check(f'6. of {n} tracks that end 0.28 mm before another in the same line each may lie there', n > 10 and not other, (len(other), other[:2]))


def main():
    r = random.Random(7)
    copper(r)
    edges(r)
    regions(r)
    in_one_line()
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
