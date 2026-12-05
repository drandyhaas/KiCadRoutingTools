#!/usr/bin/env python3
"""_trace_real_island's outline test is a scanline memo over _pip_indexed.

The memo sorts each probed row's crossing abscissae once and answers every
probe by bisection; it must return the identical boolean as the edge scan it
replaced, so the traced island (and its seed points) cannot change. This test
runs the trace on concave, holed-by-notch and two-outline zones at the margin
ladder _zone_expand uses, and compares the cell set with a brute-force BFS
whose disc test calls _pip_indexed per probe exactly as the old code did.
Probes that land exactly on an outline vertex or edge (grid-aligned polygons)
are the case where a sloppy rewrite would differ.
"""
import os
import sys
from collections import deque
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))

from kicad_oracle import _trace_real_island, _polygon_index, _pip_indexed


def _reference(start, polys, margin, step=0.25, max_cells=40000):
    idxs = [_polygon_index(p) for p in polys]

    def clear(x, y):
        probes = ((x, y), (x + margin, y), (x - margin, y),
                  (x, y + margin), (x, y - margin))
        return any(all(_pip_indexed(px, py, ix) for px, py in probes)
                   for ix in idxs)

    g0 = (round(start[0] / step), round(start[1] / step))
    seed = None
    for rr in range(0, 5):
        for dgx in range(-rr, rr + 1):
            for dgy in range(-rr, rr + 1):
                if max(abs(dgx), abs(dgy)) != rr:
                    continue
                gx, gy = g0[0] + dgx, g0[1] + dgy
                if clear(gx * step, gy * step):
                    seed = (gx, gy)
                    break
            if seed:
                break
        if seed:
            break
    if seed is None:
        return set()
    cells = {seed}
    q = deque([seed])
    while q and len(cells) < max_cells:
        gx, gy = q.popleft()
        for dgx, dgy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            n = (gx + dgx, gy + dgy)
            if n not in cells and clear(n[0] * step, n[1] * step):
                cells.add(n)
                q.append(n)
    return cells


_COMB = [(0, 0), (12, 0), (12, 8), (9, 8), (9, 2.5), (7.3, 2.5), (7.3, 8),
         (4.1, 8), (4.1, 3.05), (2.2, 3.05), (2.2, 8), (0, 8)]
_SLANT = [(0.1, 0.13), (10.37, 1.9), (8.2, 9.71), (5.0, 4.4), (1.3, 7.77)]
_PAIR = ([(20, 0), (25, 0), (25, 5), (20, 5)],
         [(25.3, 0), (31, 0), (31, 5), (25.3, 5)])


def run():
    pcb = SimpleNamespace(segments=[], vias=[], pads_by_net={})
    cases = [((1.0, 1.0), [_COMB]), ((10.5, 1.0), [_COMB]),
             ((3.0, 2.0), [_SLANT]), ((21.0, 1.0), list(_PAIR)),
             ((30.0, 4.0), list(_PAIR))]
    fails = 0
    for start, polys in cases:
        for margin in (0.3, 0.2, 0.15, 0.25):
            for cap in (40000, 50):
                got = _trace_real_island(start, 7, 'In1.Cu', pcb, polys,
                                         margin, max_cells=cap)
                want = _reference(start, polys, margin, max_cells=cap)
                if got != want or (cap == 40000 and not got):
                    fails += 1
                    print(f'FAIL start={start} margin={margin} cap={cap}: '
                          f'{len(got)} cells vs reference {len(want)}')
    if fails:
        return 1
    print(f'PASS: scanline trace == _pip_indexed reference, {len(cases) * 8} traces')
    return 0


if __name__ == '__main__':
    sys.exit(run())
