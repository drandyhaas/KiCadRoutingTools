#!/usr/bin/env python3
"""Hostile inputs for the own-pad batch (#908): _on_pad_batch must give
check_drc.point_to_pad_distance(x, y, pad) <= 0 for every point, and
_drop_own_pad_via_sites the per-cell scalar's rows, on inputs the main test
does not draw:

- polygons with int vertices, empty / 1-vertex / 2-vertex / collinear rings,
  a ring holding the same point twice in a row, many vertices with more than
  one 8192-point chunk;
- coordinates far from the origin (1e6, 1e8, 1e12) and negative;
- rect shapes with zero size, roundrect_rratio above 0.5 (inner corner box
  negative), rotations of 1e-12, 360, -90, 1e6 degrees;
- points exactly on vertices, edge midpoints, corner-arc tangent points.

    python3 tests/test_908_own_pad_cells_hostile.py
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


def pad_of(cx, cy, sx, sy, shape, rot=0.0, rratio=0.25, polygons=None, net=1):
    return SimpleNamespace(global_x=cx, global_y=cy, size_x=sx, size_y=sy,
                           shape=shape, rect_rotation=rot, roundrect_rratio=rratio,
                           polygons=polygons, net_id=net)


def hostile_pads(rnd):
    pads = []
    for base in (0.0, -37.5, 1e6, 1e8, 1e12):
        cx, cy = base + rnd.uniform(-3, 3), base - rnd.uniform(-3, 3)
        icx, icy = int(round(cx)), int(round(cy))
        # int-vertex polygons (a square and a concave arrow)
        pads.append(pad_of(icx, icy, 2, 2, 'custom', polygons=[
            [(icx - 1, icy - 1), (icx + 1, icy - 1), (icx + 1, icy + 1), (icx - 1, icy + 1)]]))
        pads.append(pad_of(icx, icy, 4, 4, 'custom', polygons=[
            [(icx, icy), (icx + 2, icy - 2), (icx, icy + 2), (icx - 2, icy - 2)]]))
        # degenerate rings mixed with a real one
        real = [(cx - 0.5, cy - 0.3), (cx + 0.7, cy - 0.3), (cx + 0.1, cy + 0.6)]
        pads.append(pad_of(cx, cy, 1, 1, 'custom', polygons=[[], real]))
        pads.append(pad_of(cx, cy, 1, 1, 'custom', polygons=[[(cx, cy)]]))
        pads.append(pad_of(cx, cy, 1, 1, 'custom', polygons=[[(cx - 0.4, cy), (cx + 0.4, cy + 0.2)]]))
        pads.append(pad_of(cx, cy, 1, 1, 'custom', polygons=[
            [(cx - 0.4, cy), (cx, cy), (cx + 0.4, cy), (cx + 0.8, cy)]]))       # collinear
        pads.append(pad_of(cx, cy, 1, 1, 'custom', polygons=[
            real[:1] + real[:1] + real[1:] + real[-1:]]))                        # doubled vertices
        pads.append(pad_of(cx, cy, 1, 1, 'custom', polygons=[[]]))             # nothing at all
        # many vertices, a star (concave), so one call spans several chunks
        n = 257
        star = []
        for k in range(n):
            a = 2 * math.pi * k / n
            r = 1.0 if k % 2 else 0.45
            star.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        pads.append(pad_of(cx, cy, 2, 2, 'custom', polygons=[star]))
        # rect family, hostile sizes, ratios and rotations
        for shape in ('rect', 'roundrect', 'circle', 'oval', 'trapezoid'):
            for sx, sy in ((0.0, 0.0), (0.0, 0.8), (1.2, 0.5), (0.5, 0.5)):
                for rot in (0, 1e-12, 360, -90, 1e6, 45, rnd.uniform(-720, 720)):
                    for rr in (0.25, 0.5, 0.6, 1.0):
                        if shape != 'roundrect' and rr != 0.25:
                            continue
                        pads.append(pad_of(cx, cy, sx, sy, shape, rot, rr))
    return pads


def probe_points(rnd, pad, many=False):
    cx, cy = pad.global_x, pad.global_y
    pts = []
    count = 20000 if many else 200
    for _ in range(count):
        pts.append((cx + rnd.uniform(-1.5, 1.5), cy + rnd.uniform(-1.5, 1.5)))
    for step in (0.05, 0.125, 0.1):
        for i in range(-16, 17):
            for j in range(-16, 17, 2):
                pts.append((round(cx / step) * step + i * step, round(cy / step) * step + j * step))
    for poly in (pad.polygons or ()):
        n = len(poly)
        for i in range(n):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
            pts += [(x1, y1), ((x1 + x2) / 2, (y1 + y2) / 2), (x1 + (x2 - x1) / 3, y1 + (y2 - y1) / 3)]
    hx, hy = pad.size_x / 2, pad.size_y / 2
    for sx in (-1, -0.5, 0, 0.5, 1):
        for sy in (-1, -0.5, 0, 0.5, 1):
            pts.append((cx + sx * hx, cy + sy * hy))
    r = min(pad.size_x, pad.size_y) / 2
    for k in range(16):                     # corner-arc points of a stadium / roundrect
        a = 2 * math.pi * k / 16
        pts.append((cx + (hx - r) + r * math.cos(a), cy + (hy - r) + r * math.sin(a)))
    return pts


def test_batch(pads, rnd):
    bad = n = on = 0
    first = None
    for pad in pads:
        many = bool(pad.polygons) and len(pad.polygons[0]) > 100
        pts = probe_points(rnd, pad, many)
        xs = np.array([p[0] for p in pts], dtype=np.float64)
        ys = np.array([p[1] for p in pts], dtype=np.float64)
        got = _on_pad_batch(xs, ys, pad)
        for k in range(len(pts)):
            want = point_to_pad_distance(float(xs[k]), float(ys[k]), pad) <= 0.0
            n += 1
            on += want
            if bool(got[k]) != want:
                bad += 1
                first = first or (pad.shape, pad.global_x, xs[k], ys[k], want)
    check("hostile on-pad batch: the scalar's verdict for every point",
          bad == 0 and on > 1000, f"{bad} of {n} differ, {on} on a pad, first {first}")


def test_empty(pads):
    ok = True
    for pad in pads[:40]:
        got = _on_pad_batch(np.zeros(0), np.zeros(0), pad)
        ok &= got.shape == (0,) and got.dtype == bool
    check("hostile on-pad batch: empty input gives an empty bool array", ok)


def reference_drop(spans, pcb, ref, net_ids, coord):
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


def test_drop(pads, rnd):
    """_drop_own_pad_via_sites against the per-cell scalar on the hostile pads
    near the origin and at -37.5 (grid indices stay in int32 there), including
    empty and zero-length span lists."""
    bad = n = changed = 0
    first = None
    near = [p for p in pads if abs(p.global_x) < 100]
    for step in (0.05, 0.1, 0.025):
        coord = GridCoord(step)
        for trial in range(60):
            group = rnd.sample(near, 3)
            for p in group:
                p.net_id = rnd.choice([1, 2])
            pcb = SimpleNamespace(footprints={'U1': SimpleNamespace(pads=group)})
            p0 = rnd.choice(group)
            gx0, gy0 = coord.to_grid(p0.global_x, p0.global_y)
            spans = np.array([(gx0 + dx, gy0 - rnd.randint(0, 40), gy0 + rnd.randint(0, 40))
                              for dx in range(-40, 41)], dtype=np.int32)
            for sp in (spans, spans[:0], spans[:3]):
                for nets in ({1}, {2}, {1, 2}):
                    a = reference_drop(sp, pcb, 'U1', nets, coord)
                    b = _drop_own_pad_via_sites(sp, pcb, 'U1', nets, coord)
                    n += 1
                    same = (a is sp and b is sp) or (a is not sp and b is not sp
                                                      and a.dtype == b.dtype
                                                      and np.array_equal(a, b))
                    if not same:
                        bad += 1
                        first = first or (step, trial, len(sp), sorted(nets))
                    changed += a is not sp
    check("hostile own-pad drop: same cells in the same rows as the per-cell scalar",
          bad == 0 and changed > 50, f"{bad} of {n} differ, {changed} with cells dropped, first {first}")


def main():
    rnd = random.Random(90801)
    pads = hostile_pads(rnd)
    test_batch(pads, rnd)
    test_empty(pads)
    test_drop(pads, rnd)
    print('ALL PASS' if not FAILS else f'FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
