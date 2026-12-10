#!/usr/bin/env python3
"""#2090: kicad_exact_fill.points_in_poly answers what point_in_poly answers.

exact_clusters' island <-> copper union tests every segment end and via
against every island. points_in_poly evaluates that even-odd ray cast for a
batch of points at once (numpy, chunked so a large island times a large batch
never builds one huge temporary), and exact_clusters buckets segments by layer
instead of scanning every segment per island.

1. points_in_poly == [point_in_poly(...)] element for element on random
   polygons, points on vertices and edges (the boundary), horizontal and
   vertical edges, collinear and repeated vertices, empty, one- and
   two-vertex polygons, NaN coordinates, and empty input.
2. Chunking changes nothing: the same batch through a chunk of 1, 7 and the
   default number of elements.
3. exact_clusters on an in-repo board's stored fills gives the same clusters
   with points_in_poly as with the scalar predicate substituted for it.
4. exact_clusters' joins on a synthetic net: a segment joins an island on its
   own layer by its END as well as its start, never an island on another
   layer, and a via joins an island on any layer.

    python3 tests/test_2090_points_in_poly.py
"""
import math
import os
import random
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)

import numpy as np                                             # noqa: E402

import kicad_exact_fill as kef                                 # noqa: E402
from kicad_exact_fill import point_in_poly, points_in_poly     # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files',
                     'kit-dev-coldfire-xilinx_5213.kicad_pcb')

FAILS = []


def _same(tag, xs, ys, poly):
    got = points_in_poly(xs, ys, poly)
    want = [point_in_poly(x, y, poly) for x, y in zip(xs, ys)]
    if got.dtype != bool or got.shape != (len(want),) \
            or got.tolist() != want:
        bad = [k for k, (g, w) in enumerate(zip(got.tolist(), want))
               if g != w][:5]
        FAILS.append(f'{tag}: {len(bad)}+ mismatches, first {bad}')
        return False
    return True


def _boundary_points(poly, rng, per_edge=6):
    pts = list(poly)
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        for _ in range(per_edge):
            t = rng.random()
            pts.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
        pts.append(((x1 + x2) / 2, (y1 + y2) / 2))
    return pts


def _check_predicate():
    rng = random.Random(2090)
    cases = 0
    for trial in range(300):
        n = rng.randint(3, 40)
        if trial % 3 == 0:
            # Grid-snapped: many horizontal/vertical edges and exact ties.
            poly = [(rng.randint(0, 8) * 0.5, rng.randint(0, 8) * 0.5)
                    for _ in range(n)]
        else:
            cx, cy = rng.uniform(-50, 50), rng.uniform(-50, 50)
            poly = []
            for k in range(n):
                a = 2 * math.pi * k / n + rng.uniform(-0.2, 0.2)
                r = rng.uniform(0.5, 10)
                poly.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        xs0 = [p[0] for p in poly]
        ys0 = [p[1] for p in poly]
        pts = _boundary_points(poly, rng)
        for _ in range(200):
            pts.append((rng.uniform(min(xs0) - 1, max(xs0) + 1),
                        rng.uniform(min(ys0) - 1, max(ys0) + 1)))
        # Points on the vertices' own x and y lines (ray hits a vertex).
        for _ in range(40):
            pts.append((rng.choice(xs0), rng.choice(ys0)))
        _same(f'random poly {trial}', [p[0] for p in pts],
              [p[1] for p in pts], poly)
        cases += len(pts)

    sq = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    edge = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (1, 2), (0, 2), (0, 1),
            (1, 1), (3, 1), (-1, 1), (1, -1), (1, 3), (1e-300, 1),
            (2 - 1e-15, 1), (1, 2 - 1e-15), (1, 1e-300)]
    exs = [float(p[0]) for p in edge]
    eys = [float(p[1]) for p in edge]
    specials = {
        'square': sq,
        'square with collinear + repeated vertices':
            [(0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 2.0),
             (0.0, 2.0), (0.0, 1.0)],
        'closed ring (first vertex repeated last)': sq + [sq[0]],
        'clockwise square': sq[::-1],
        'self-intersecting bow tie':
            [(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (0.0, 2.0)],
        'zero-area (all on one horizontal line)':
            [(0.0, 1.0), (1.0, 1.0), (2.0, 1.0)],
        'zero-area (all on one vertical line)':
            [(1.0, 0.0), (1.0, 1.0), (1.0, 2.0)],
        'one vertex': [(1.0, 1.0)],
        'two vertices': [(0.0, 0.0), (2.0, 2.0)],
        'empty poly': [],
        'NaN vertex': [(0.0, 0.0), (2.0, 0.0), (float('nan'), 1.0),
                       (2.0, 2.0), (0.0, 2.0)],
        'NaN y vertex': [(0.0, 0.0), (2.0, 0.0), (2.0, float('nan')),
                         (2.0, 2.0), (0.0, 2.0)],
        'huge coordinates': [(-1e15, -1e15), (1e15, -1e15),
                             (1e15, 1e15), (-1e15, 1e15)],
    }
    for tag, poly in specials.items():
        _same(tag, exs + [float('nan'), 1.0], eys + [1.0, float('nan')], poly)
        cases += len(exs) + 2
    _same('empty input, square', [], [], sq)
    _same('empty input, empty poly', [], [], [])
    got = points_in_poly(np.array([1.0]), np.array([1.0]), sq)
    if got.tolist() != [True]:
        FAILS.append(f'ndarray input: {got}')
    print(f'  ok    points_in_poly == point_in_poly on {cases} points '
          f'({len(specials)} special polygons + 300 random)')


def _check_chunking():
    rng = random.Random(7)
    n = 500
    poly = [(10 * math.cos(2 * math.pi * k / n) * rng.uniform(0.8, 1.0),
             10 * math.sin(2 * math.pi * k / n) * rng.uniform(0.8, 1.0))
            for k in range(n)]
    xs = [rng.uniform(-11, 11) for _ in range(3000)]
    ys = [rng.uniform(-11, 11) for _ in range(3000)]
    want = [point_in_poly(x, y, poly) for x, y in zip(xs, ys)]
    saved = kef._PIP_CHUNK_ELEMS
    try:
        for elems in (1, 7 * n, saved):
            kef._PIP_CHUNK_ELEMS = elems
            got = points_in_poly(xs, ys, poly).tolist()
            if got != want:
                FAILS.append(f'chunk of {elems} elements differs')
    finally:
        kef._PIP_CHUNK_ELEMS = saved
    print(f'  ok    chunks of 1, {7 * n} and {saved} elements agree '
          f'({sum(want)} of {len(want)} inside)')


def _scalar_points_in_poly(xs, ys, poly):
    return np.array([point_in_poly(float(x), float(y), poly)
                     for x, y in zip(xs, ys)], dtype=bool)


def _cluster_sig(clusters):
    return [(sorted(c['islands']), sorted(id(p) for p in c['pads']),
             sorted(c['points'], key=repr)) for c in clusters]


def _check_exact_clusters():
    from kicad_parser import parse_kicad_pcb
    if not os.path.isfile(BOARD) or os.path.getsize(BOARD) == 0:
        print(f'BROKEN TEST: board missing: {BOARD}')
        sys.exit(2)
    pcb = parse_kicad_pcb(BOARD)
    with open(BOARD, encoding='utf-8') as f:
        fills = kef.parse_filled_islands(f.read())
    name_to_id = {n.name: i for i, n in pcb.nets.items()}
    by_net = {}
    for (net, layer), polys in fills.items():
        for poly in polys:
            by_net.setdefault(net, []).append((layer, poly))
    if not by_net:
        print('BROKEN TEST: no stored fills parsed from the board')
        sys.exit(2)
    nets = 0
    joined = 0
    for net, islands in sorted(by_net.items()):
        nid = name_to_id.get(net)
        if nid is None:
            continue
        got = kef.exact_clusters(pcb, nid, islands)
        saved = kef.points_in_poly
        try:
            kef.points_in_poly = _scalar_points_in_poly
            want = kef.exact_clusters(pcb, nid, islands)
        finally:
            kef.points_in_poly = saved
        if _cluster_sig(got) != _cluster_sig(want):
            FAILS.append(f'exact_clusters differs on net {net!r}')
        nets += 1
        joined += sum(len(c['islands']) for c in got)
    if nets == 0:
        print('BROKEN TEST: no stored-fill net resolved on the board')
        sys.exit(2)
    print(f'  ok    exact_clusters identical on {nets} net(s), '
          f'{joined} island(s), vectorized vs scalar predicate')


def _check_join_semantics():
    from kicad_parser import BoardInfo
    from synth import make_net, make_pad, make_pcb, make_seg, make_via
    net = 1

    def pad(ref, x, y, layer):
        return make_pad(net, x, y, ref=ref, net_name='N', size_x=0.3,
                        size_y=0.3, layers=(layer,))

    def square(x0, y0, x1, y1):
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    pads = [pad('A', 0, 0, 'F.Cu'), pad('B', 20, 0, 'F.Cu'),
            pad('C', 0, 10, 'F.Cu'), pad('D', 30, 0, 'B.Cu'),
            pad('E', 20, 10, 'B.Cu')]
    segs = [make_seg(0, 0, 10, 0, width=0.1),          # A: END in island 0
            make_seg(10.5, 0.5, 20, 0, width=0.1),     # B: START in island 0
            make_seg(30, 0, 10.2, -0.5, layer='B.Cu', width=0.1),  # D: wrong layer
            make_seg(0, 10, 5, 10, width=0.1)]         # C: to the via
    vias = [make_via(5, 10)]                           # C: via in island 1
    islands = [('F.Cu', square(9, -1, 11, 1)),
               ('B.Cu', square(4, 9, 21, 11))]         # E: centre inside
    bi = BoardInfo(layers={}, board_bounds=(-5, -5, 35, 15),
                   copper_layers=['F.Cu', 'B.Cu'])
    pcb = make_pcb(nets={net: make_net(net, 'N')}, board_info=bi,
                   pads_by_net={net: pads}, segments=segs, vias=vias)
    got = sorted(sorted(p.component_ref for p in c['pads'])
                 for c in kef.exact_clusters(pcb, net, islands))
    want = [['A', 'B'], ['C', 'E'], ['D']]
    if got != want:
        FAILS.append(f'join semantics: clusters {got}, want {want}')
    print(f'  {"ok  " if got == want else "FAIL"}  synthetic joins: clusters {got}')


def main():
    _check_predicate()
    _check_chunking()
    _check_exact_clusters()
    _check_join_semantics()
    if FAILS:
        for f in FAILS:
            print('FAIL', f)
        return 1
    print('\nALL PASS #2090: points_in_poly is point_in_poly over a batch')
    return 0


if __name__ == '__main__':
    sys.exit(main())
