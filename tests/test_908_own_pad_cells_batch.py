#!/usr/bin/env python3
"""The own-pad via-site drop (#908) decides every cell as the scalar did.

obstacle_map._drop_own_pad_via_sites used to call
check_drc.point_to_pad_distance(x, y, pad) <= 0 once per cell per pad. It now
tests only the cells inside each pad's reach box, all at once, with
obstacle_map._on_pad_batch. That batch must give the scalar's verdict bit for
bit, including cells exactly on an edge or a vertex, where a reordered sum
could differ by an ulp.

Checked on synthetic pads (custom polygons convex and concave, with repeated
vertices and horizontal edges; rect, roundrect, circle and oval, axis-aligned
and tilted):

1. _on_pad_batch against the scalar over random points, grid points, and
   points placed exactly on vertices and on edge midpoints.
2. _drop_own_pad_via_sites against a per-cell scalar reference over random
   spans around the pads, at two grid steps.

    python3 tests/test_908_own_pad_cells_batch.py
"""
import math
import os
import random
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np  # noqa: E402

from check_drc import point_to_pad_distance  # noqa: E402
from obstacle_map import _drop_own_pad_via_sites, _on_pad_batch  # noqa: E402
from routing_config import GridCoord  # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(f"{'PASS' if ok else 'FAIL'}: {name}" + (f" ({detail})" if detail else ''))
    if not ok:
        FAILS.append(name)


def q(v, step=0.05):
    """Snap to the grid so many points land exactly on pad edges."""
    return round(v / step) * step


def make_pads(rnd):
    pads = []
    for _ in range(60):
        cx, cy = q(rnd.uniform(5, 45)), q(rnd.uniform(5, 45))
        kind = rnd.choice(['poly', 'poly', 'rect', 'roundrect', 'circle', 'oval'])
        sx, sy = q(rnd.uniform(0.3, 2.5)) or 0.05, q(rnd.uniform(0.3, 2.5)) or 0.05
        rot = rnd.choice([0, 0, 90, 45, 30.0, rnd.uniform(0, 360)])
        pad = SimpleNamespace(global_x=cx, global_y=cy, size_x=sx, size_y=sy,
                              shape=kind if kind != 'poly' else 'custom',
                              rect_rotation=rot, roundrect_rratio=rnd.choice([0.25, 0.1, 0.5]),
                              polygons=None, net_id=rnd.choice([1, 2]))
        if kind == 'poly':
            polys = []
            for _ in range(rnd.choice([1, 1, 2])):
                n = rnd.randint(3, 9)
                pts = []
                for k in range(n):
                    a = 2 * math.pi * k / n
                    r = rnd.uniform(0.2, 1.5)
                    pts.append((q(cx + r * math.cos(a)), q(cy + r * math.sin(a))))
                if rnd.random() < 0.3:          # a repeated vertex: a degenerate edge
                    i = rnd.randrange(n)
                    pts.insert(i, pts[i])
                if rnd.random() < 0.3:          # an L: concave, axis-aligned edges
                    w, h = q(rnd.uniform(0.3, 1.2)), q(rnd.uniform(0.3, 1.2))
                    pts = [(cx, cy), (cx + 2 * w, cy), (cx + 2 * w, cy + h),
                           (cx + w, cy + h), (cx + w, cy + 2 * h), (cx, cy + 2 * h)]
                polys.append(pts)
            pad.polygons = polys
        pads.append(pad)
    return pads


def probe_points(rnd, pad):
    pts = []
    for _ in range(300):
        pts.append((pad.global_x + rnd.uniform(-2, 2), pad.global_y + rnd.uniform(-2, 2)))
    for step in (0.05, 0.1, 0.025):
        for i in range(-30, 31):
            for j in range(-30, 31, 3):
                pts.append((q(pad.global_x, step) + i * step, q(pad.global_y, step) + j * step))
    for poly in (pad.polygons or ()):
        n = len(poly)
        for i in range(n):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
            pts += [(x1, y1), ((x1 + x2) / 2, (y1 + y2) / 2), (x1 + (x2 - x1) / 3, y1 + (y2 - y1) / 3)]
    hx, hy = pad.size_x / 2, pad.size_y / 2
    for sx in (-1, 0, 1):
        for sy in (-1, 0, 1):
            pts.append((pad.global_x + sx * hx, pad.global_y + sy * hy))
    return pts


def test_batch_matches_scalar(pads, rnd):
    bad = n = on = 0
    first = None
    for pad in pads:
        pts = probe_points(rnd, pad)
        xs = np.array([p[0] for p in pts])
        ys = np.array([p[1] for p in pts])
        got = _on_pad_batch(xs, ys, pad)
        for k, (x, y) in enumerate(pts):
            want = point_to_pad_distance(float(x), float(y), pad) <= 0.0
            n += 1
            on += want
            if bool(got[k]) != want:
                bad += 1
                first = first or (pad.shape, x, y, want)
    check("on-pad batch: the scalar's verdict for every point",
          bad == 0 and on > 1000, f"{bad} of {n} differ, {on} on a pad, first {first}")


def test_drop_matches_reference(pads, rnd):
    def reference(spans, pcb, ref, net_ids, coord):
        fp = pcb.footprints.get(ref)
        mine = [p for p in fp.pads if p.net_id in net_ids]
        if not mine:
            return spans
        cells, dropped = [], False
        for gx, lo, hi in spans.tolist():
            for gy in range(lo, hi + 1):
                x, y = coord.to_float(gx, gy)
                if any(point_to_pad_distance(x, y, p) <= 0.0 for p in mine):
                    dropped = True
                else:
                    cells.append((gx, gy, gy))
        if not dropped:
            return spans
        return np.array(cells, dtype=np.int32).reshape(-1, 3)

    bad = n = changed = 0
    for i in range(0, len(pads), 3):
        fp = SimpleNamespace(pads=pads[i:i + 3])
        pcb = SimpleNamespace(footprints={'U1': fp})
        for step in (0.05, 0.1):
            coord = GridCoord(step)
            p0 = rnd.choice(fp.pads)
            gx0, gy0 = coord.to_grid(p0.global_x, p0.global_y)
            spans = np.array([(gx0 + dx, gy0 - rnd.randint(0, 30), gy0 + rnd.randint(0, 30))
                              for dx in range(-30, 31)], dtype=np.int32)
            for nets in ({1}, {2}, {1, 2}):
                a = reference(spans, pcb, 'U1', nets, coord)
                b = _drop_own_pad_via_sites(spans, pcb, 'U1', nets, coord)
                n += 1
                same = (a is spans and b is spans) or (a is not spans and b is not spans
                                                        and a.dtype == b.dtype
                                                        and np.array_equal(a, b))
                bad += not same
                changed += a is not spans
    check("own-pad drop: the same cells in the same rows as the per-cell scalar",
          bad == 0 and changed > 20, f"{bad} of {n} differ, {changed} with cells dropped")


def main():
    rnd = random.Random(908)
    pads = make_pads(rnd)
    test_batch_matches_scalar(pads, rnd)
    test_drop_matches_reference(pads, rnd)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
