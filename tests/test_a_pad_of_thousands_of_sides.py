#!/usr/bin/env python3
"""A PAD DRAWN WITH THOUSANDS OF SIDES: the obstacle map, the checks of the copper and the smoothing pass ask only the sides that can matter.

  python3 tests/test_a_pad_of_thousands_of_sides.py

A ground pad drawn round a whole board has five thousand sides, and stands beside every pad, track and via of it. The map compared every step a track may
take along its outline with every side at once, 4 GB and 15 s for each clearance; the check walked all sides for each neighbour, 20 s a grade. On such a
board a step that laid three pairs took five minutes.

1. The map (obstacle_map.polygon_pad_track_mask): the same cells closed, however the steps are divided, as with every step against every side; in how much
   memory.
2. The check (check_drc): a point's, a track's and a pad's distance from such an outline is the one the scalar formulas give over all its sides, to the bit.
3. An outline that is moved in place is read where it stands.
4. The smoothing pass (single_ended_routing._custom_pad_min_dist): a straight piece's distance, of the points along it, likewise.
5. The connectivity check (check_connected.check_net_connectivity): a net with a pad as large as the board is joined as its copper is, in no time.
"""
import math
import os
import random
import sys
import time
import tracemalloc

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import check_connected as CC  # noqa: E402
import check_drc as CD  # noqa: E402
import obstacle_map as OM  # noqa: E402
import single_ended_routing as SE  # noqa: E402
from kicad_parser import Pad, Segment  # noqa: E402
from routing_config import GridCoord  # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:400]}' if detail != '' and not good else ''))


def frame(half, wide, n):
    """a frame round (0, 0), its inside `half` off the middle and `wide` broad, scalloped, as one ring of 2 `n` corners"""
    def at(r, k):
        a = 2 * math.pi * k / (n - 1)
        q = max(abs(math.cos(a)), abs(math.sin(a)))
        r += 0.05 * math.sin(40 * a)
        return r * math.cos(a) / q, r * math.sin(a) / q
    return [at(half + wide, k) for k in range(n)] + [at(half, k) for k in reversed(range(n))]


# ---- 1
def every(a, b, _reach):
    """every pair, none left out"""
    yield np.arange(len(a[0])), np.arange(len(b[0]))


def mask(poly, margin, buffer, parts=None):
    """the cells the map closes round `poly`; PARTS: another way of dividing the pairs"""
    real = getattr(OM, '_near_parts', every)
    OM._POLY_TRACK_MORE.clear()
    OM._near_parts = parts or real
    try:
        gx, gy, nx, m = OM.polygon_pad_track_mask(poly, GridCoord(0.1), margin, buffer)
    finally:
        OM._near_parts = real
    return gx, gy, nx, m.copy()


for what, poly in (('a frame', frame(6.0, 0.5, 450)), ('a comb', [(x + d, 0.0 if (k + j) % 2 else 2.0) for k, x in enumerate(np.arange(0, 6, 0.4).tolist()) for j, d in enumerate((0.0, 0.2))] + [(6.0, 3.0), (0.0, 3.0)])):
    for margin, buffer in ((0.15, 0.05), (0.225, 0.075)):
        one, all_ = mask(poly, margin, buffer), mask(poly, margin, buffer, every)
        check(f'1. {what}, {margin} mm kept: the cells of every step against every side', one[:3] == all_[:3] and np.array_equal(one[3], all_[3]) and one[3].any(), int((one[3] != all_[3]).sum()))
was = getattr(OM, '_PAIRS_AT_ONCE', 0)
OM._PAIRS_AT_ONCE = 64
small = mask(frame(6.0, 0.5, 450), 0.225, 0.075)
OM._PAIRS_AT_ONCE = was
check('1. ...divided into parts of 64 pairs as well', np.array_equal(small[3], mask(frame(6.0, 0.5, 450), 0.225, 0.075, every)[3]))
big = frame(20.0, 1.0, 1500)
tracemalloc.start()
mask(big, 0.2, 0.05)
held = tracemalloc.get_traced_memory()[1] / 2 ** 20
tracemalloc.stop()
check('1. a frame of 3000 sides in less than 100 MB', held < 100, f'{held:.0f} MB')


# ---- 2
def pad(x, y, sx, sy, **kw):
    return Pad(component_ref='R1', pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=sx, size_y=sy, shape=kw.pop('shape', 'rect'), layers=['F.Cu'], net_id=1, net_name='A', **kw)


rng = np.random.default_rng(7)
ring, blob = frame(9.0, 1.0, 700), [(3.0, 3.0), (4.0, 3.0), (4.0, 4.5), (3.4, 3.6)]
around = pad(0.0, 0.0, 20.0, 20.0, shape='custom', polygons=[ring, blob])
places = [tuple(map(float, p)) for p in rng.uniform(-11.5, 11.5, (150, 2))] + [ring[k] for k in range(0, len(ring), 50)] + [(3.5, 3.2), (3.9, 4.4)]
ends = [(x + float(a), y + float(b)) for (x, y), (a, b) in zip(places, rng.normal(0, 0.8, (len(places), 2)))]
small = [pad(x, y, 0.8, 0.5, shape='roundrect', roundrect_rratio=0.25, rect_rotation=float(k % 3) * 20.0) for k, (x, y) in enumerate(places)]


def asked():
    CD._PAD_GAP_CACHE.clear()
    return ([CD.point_to_pad_distance(x, y, around) for x, y in places], [CD._segment_to_polys_distance(*p, *q, around.polygons) for p, q in zip(places, ends)],
            [CD.segment_pad_gap(*p, *q, around) for p, q in zip(places, ends)], [CD.pad_copper_gap(s, around) for s in small], [CD.pad_copper_gap(around, s) for s in small])


now, few = asked(), getattr(CD, '_MANY_SIDES', 0)
CD._MANY_SIDES = 10 ** 9
scalar = asked()
CD._MANY_SIDES = few
for what, a, b in zip(('points', "tracks, and each one's nearest point", "tracks' gaps", "pads' gaps", "its gap from the pads"), now, scalar):
    check(f'2. {what}: the same to the bit', a == b and len(set(map(str, a))) > 20, [(x, y) for x, y in zip(a, b) if x != y][:3])
check('2. ...and it is the arrays that were asked, for a few of its 1400 sides', len(ring) >= few and hasattr(CD, '_sides_near') and len(CD._sides_near(ring, (0.0, 9.2))) < 200
      and any(hit[0] is ring for hit in CD._SIDES_CACHE.values()))

# ---- 3
moved = list(ring)
before = CD._point_to_polys_distance(0.0, 0.0, [moved])
moved[:] = [(x + 5.0, y) for x, y in moved]
check('3. an outline moved in place', abs(before - 9.0) < 0.06 and abs(CD._point_to_polys_distance(0.0, 0.0, [moved]) - 4.0) < 0.06, (before, CD._point_to_polys_distance(0.0, 0.0, [moved])))

# ---- 4
rows, both = [(2, around), (3, small[0])], ([], [])
rows[1][1].polygons = [[(5.0, 5.0), (6.0, 5.0), (6.0, 6.0)]]
drawn = SE._OutlinePads(rows)
for p, q in zip(places, ends):
    t = np.linspace(0.0, 1.0, max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / 0.02) + 1) + 1)[:, None]
    d = min(CD.point_to_pad_distance(float(x), float(y), pad_) for x, y in np.array(p) + t * (np.array(q) - np.array(p)) for _net, pad_ in rows)
    both[0].append((d, True))
    got = SE._custom_pad_min_dist(drawn, 1, (*p, *q), 0.1, None, need=0.3)
    both[1].append((SE._custom_pad_min_dist(drawn, 1, (*p, *q), 0.1, None), got == d if d < 0.3 else got >= 0.3))
check('4. a straight piece: the same to the bit, asked with a need and without', both[0] == both[1] and len(set(both[0])) > 40, [(a, b) for a, b in zip(*both) if a != b][:3])

# ---- 5
rnd, across, segs = random.Random(4), pad(0.0, 0.0, 232.0, 232.0), []
for k in range(3000):
    x, y = rnd.uniform(-114, 114), rnd.uniform(-114, 114)
    segs.append(Segment(x, y, x + rnd.choice((0.0, 1.0)), y + 1.0, 0.1, 'B.Cu' if k % 3 == 0 else 'F.Cu', 1))
t0 = time.time()
got = CC.check_net_connectivity(1, segs, [], [across, pad(200.0, 0.0, 1.0, 1.0)], [], return_graph=True)
took = time.time() - t0
edges = {frozenset(e) for e in got['graph']['edges']}
on, its = [k for k, s in enumerate(segs) if s.layer == 'F.Cu'], got['graph']['pad_index_repr'][0]
check('5. a track in the large pad joins it, one on the other side of the board does not', all(frozenset((2 * k, its)) in edges or frozenset((2 * k + 1, its)) in edges for k in on)
      and not any(its in e and min(e) // 2 not in on for e in edges) and got['num_components'] == 2, got['num_components'])
check('5. ...in less than two seconds', took < 2.0, f'{took:.1f} s')

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
