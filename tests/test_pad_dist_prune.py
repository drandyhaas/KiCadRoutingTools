"""_seg_foreign_pad_dist's pad prune returns the sampled minimum of the full sweep: random rounded-rect
pads (tilted, corner radii up to and past the half-extents, local-clearance and netclass excess) against a
brute-force evaluation of every sample point against every windowed foreign pad."""
import math
import os
import random
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

import single_ended_routing as ser  # noqa: E402
from check_drc import point_to_pad_distance  # noqa: E402
from kicad_parser import Pad  # noqa: E402


def board():
    """a board that has no pads but those the test says it has"""
    return SimpleNamespace(pads_by_net={}, footprints={}, _foreign_pad_arr_cache=(None, {}))


def pads(rnd, n):
    nids = np.array([rnd.randint(1, 6) for _ in range(n)])
    cx = np.array([rnd.uniform(0, 10) for _ in range(n)])
    cy = np.array([rnd.uniform(0, 10) for _ in range(n)])
    hx = np.array([rnd.uniform(0.1, 1.0) for _ in range(n)])
    hy = np.array([rnd.uniform(0.1, 1.0) for _ in range(n)])
    cr = np.array([rnd.choice([0.0, 0.05, min(a, b), max(a, b)]) for a, b in zip(hx, hy)])
    rot = np.array([rnd.choice([0.0, 0.0, 45.0, 30.0, 90.0]) * math.pi / 180 for _ in range(n)])
    rc, rs = np.cos(rot), np.sin(rot)
    ex = np.abs(hx * rc) + np.abs(hy * rs)
    ey = np.abs(hx * rs) + np.abs(hy * rc)
    plc = np.array([rnd.choice([0.0, 0.0, 0.2]) for _ in range(n)])
    return nids, cx, cy, hx, hy, cr, rc, rs, ex, ey, plc, []


def brute(arr, net_id, x1, y1, x2, y2, base_clearance, net_clearances):
    nids, cx, cy, hx, hy, cr, rc, rs, ex, ey, plc, _ = arr
    n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.02) + 1)
    R = ser._FOREIGN_PAD_WINDOW
    best = math.inf
    for k in range(len(cx)):
        if nids[k] == net_id:
            continue
        if (cx[k] + ex[k] < min(x1, x2) - R or cx[k] - ex[k] > max(x1, x2) + R or
                cy[k] + ey[k] < min(y1, y2) - R or cy[k] - ey[k] > max(y1, y2) + R):
            continue
        exc = 0.0
        if base_clearance is not None:
            exc = max(plc[k] - base_clearance, 0.0)
            if net_clearances and plc[k] <= 0:     # a pad's own clearance replaces its class's
                exc = max(exc, max(0.0, net_clearances.get(int(nids[k]), base_clearance) - base_clearance))
        for i in range(n + 1):
            t = np.linspace(0.0, 1.0, n + 1)[i]
            px, py = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
            ddx, ddy = px - cx[k], py - cy[k]
            lx = abs(ddx * rc[k] + ddy * rs[k])
            ly = abs(-ddx * rs[k] + ddy * rc[k])
            d = math.hypot(max(lx - (hx[k] - cr[k]), 0.0), max(ly - (hy[k] - cr[k]), 0.0)) - cr[k]
            best = min(best, d - exc)
    return best


def test_prune_matches_full_sweep(monkeypatch):
    rnd = random.Random(7)
    for trial in range(80):
        arr, pcb = pads(rnd, rnd.randint(1, 50)), board()
        monkeypatch.setattr(ser, '_foreign_pad_arrays', lambda _pcb, layer, _a=arr: _a)
        nc = {k: rnd.choice([0.1, 0.15, 0.3]) for k in range(1, 7)} if trial % 2 else None
        bc = None if trial % 3 == 0 else 0.1
        for _ in range(8):
            x1, y1 = rnd.uniform(1, 9), rnd.uniform(1, 9)
            x2, y2 = (x1, y1) if rnd.random() < 0.1 else (x1 + rnd.uniform(-3, 3), y1 + rnd.uniform(-3, 3))
            net = rnd.randint(1, 6)
            got = ser._seg_foreign_pad_dist(pcb, net, x1, y1, x2, y2, 'F.Cu', base_clearance=bc,
                                            net_clearances=nc)
            want = min(brute(arr, net, x1, y1, x2, y2, bc, nc), 1e9)   # 1e9: no custom pad in range
            assert abs(got - want) < 1e-9, (trial, got, want)


def test_need_decides_like_full_sweep(monkeypatch):
    """need= (what the graze and smoothing passes pass): `< need` decides as the
    full sweep does, and a value below need is the full sweep's exactly."""
    rnd = random.Random(13)
    for trial in range(80):
        arr, pcb = pads(rnd, rnd.randint(1, 50)), board()
        monkeypatch.setattr(ser, '_foreign_pad_arrays', lambda _pcb, layer, _a=arr: _a)
        nc = {k: rnd.choice([0.1, 0.15, 0.3]) for k in range(1, 7)} if trial % 2 else None
        bc = None if trial % 3 == 0 else 0.1
        for _ in range(8):
            x1, y1 = rnd.uniform(1, 9), rnd.uniform(1, 9)
            x2, y2 = (x1, y1) if rnd.random() < 0.1 else (x1 + rnd.uniform(-3, 3), y1 + rnd.uniform(-3, 3))
            net = rnd.randint(1, 6)
            want = min(brute(arr, net, x1, y1, x2, y2, bc, nc), 1e9)
            for need in (want - 0.05, want - 1e-6, want + 1e-6, want + 0.05, rnd.uniform(-0.2, 1.0)):
                got = ser._seg_foreign_pad_dist(pcb, net, x1, y1, x2, y2, 'F.Cu', base_clearance=bc,
                                                net_clearances=nc, need=need)
                assert (got < need) == (want < need), (trial, need, got, want)
                if want < need:
                    assert abs(got - want) < 1e-9, (trial, need, got, want)


def outlined(rnd, n):
    """n pads with an outline of their own, on a field far wider than the window, some drawn off their anchor"""
    rows = []
    for _ in range(n):
        x, y, off = rnd.uniform(0, 40), rnd.uniform(0, 40), rnd.choice([0.0, 0.0, 1.5])
        turns = sorted(rnd.uniform(0, 2 * math.pi) for _ in range(rnd.randint(3, 9)))
        poly = [(x + off + rnd.uniform(0.3, 1.5) * math.cos(a), y + rnd.uniform(0.3, 1.5) * math.sin(a)) for a in turns]
        rows.append((rnd.randint(1, 6), Pad(
            component_ref='U1', pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=2.0, size_y=2.0,
            shape='custom', layers=['F.Cu'], net_id=1, net_name='', polygons=[poly], local_clearance=rnd.choice([0.0, 0.0, 0.3]))))
    return rows


def test_outlined_pads_decide_like_asking_each(monkeypatch):
    """Pads with an outline of their own: only those a piece can reach are measured, with the answer of asking every
    pad at every sample point -- the same number without need=, the same decision and the same number below it with."""
    rnd = random.Random(5)
    none = [np.array([], dtype=t) for t in ('i8',) + ('f8',) * 10]
    for trial in range(60):
        rows, pcb = outlined(rnd, rnd.choice([1, 3, 8, 9, 60])), board()
        monkeypatch.setattr(ser, '_foreign_pad_arrays', lambda _pcb, layer, _a=(*none, ser._OutlinePads(rows)): _a)
        nc = {k: rnd.choice([0.1, 0.15, 0.3]) for k in range(1, 7)} if trial % 2 else None
        for _ in range(8):
            x1, y1, net = rnd.uniform(0, 40), rnd.uniform(0, 40), rnd.randint(1, 6)
            dx, dy = rnd.choice([(0, 1), (1, 0), (1, 1), (1, -1), (0.3, 0.8)])
            far = rnd.choice([0.0, 0.5, 3.0, 25.0])
            x2, y2 = x1 + dx * far, y1 + dy * far
            n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.02) + 1)
            want = 1e9
            for nid, pad in rows:
                asks = (max(pad.local_clearance, 0.1) if pad.local_clearance > 0 else nc.get(nid, 0.1) if nc else 0.1) - 0.1
                for t in np.linspace(0.0, 1.0, n + 1) if nid != net else ():
                    x, y = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
                    if abs(x - pad.global_x) <= 6.0 and abs(y - pad.global_y) <= 6.0:
                        want = min(want, point_to_pad_distance(x, y, pad) - asks)
            for need in (None, want - 1e-6, want + 1e-6, want + 0.05, rnd.uniform(-0.2, 1.0)):
                got = ser._seg_foreign_pad_dist(pcb, net, x1, y1, x2, y2, 'F.Cu', base_clearance=0.1,
                                                net_clearances=nc, need=need)
                if need is None or want < need:
                    assert abs(got - want) < 1e-9, (trial, need, got, want)
                else:
                    assert got >= need, (trial, need, got, want)


if __name__ == '__main__':
    class _MP:
        def setattr(self, o, n, v):
            setattr(o, n, v)
    test_prune_matches_full_sweep(_MP())
    test_need_decides_like_full_sweep(_MP())
    test_outlined_pads_decide_like_asking_each(_MP())
    print('PASS')
