#!/usr/bin/env python3
"""The octolinear smoother also straightens nets with more than 400 segments.

`smooth_octolinear_chains` skips a net whose segment count exceeds
`max_net_segs`. The cap was 400, so a power net routed as tracks (no pour)
kept every 0.1 mm grid step of its A* staircase: the staircase itself pushed
the net over the cap. On test.pcb, a 2-layer board with no zones, GND had
84 pads, 588 segments and 348 pieces shorter than 0.5 mm. The cap is now
4000, as in `merge_collinear_segments`.

What must hold:
  * a 450-segment staircase between two pads is straightened (it is skipped
    with a 400 cap), output octolinear, endpoints kept, copper shorter;
  * a net over the cap is still skipped and counted in nets_skipped_large.

    python3 tests/test_smooth_large_net.py
"""
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'py_tools'))

from kicad_parser import Pad, Net, PCBData, BoardInfo, Segment
from pcb_modification import smooth_octolinear_chains

fails = []
W = 0.15
CLR = 0.1
STEP = 0.1


def check(name, cond, detail=""):
    print(("  PASS " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not cond:
        fails.append(name)


def _pad(ref, x, y):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
               local_x=0.0, local_y=0.0, size_x=0.5, size_y=0.5, shape='rect',
               layers=['F.Cu'], net_id=1, net_name='GND', drill=0)


def staircase(n_segs):
    """Alternating 0.1 mm horizontal and vertical steps, n_segs pieces."""
    pts = [(10.0, 10.0)]
    for i in range(n_segs):
        x, y = pts[-1]
        pts.append((x + STEP, y) if i % 2 == 0 else (x, y + STEP))
    return pts


def board(points):
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                    width=W, layer='F.Cu', net_id=1)
            for a, b in zip(points, points[1:])]
    pads = {1: [_pad('U1', *points[0]), _pad('U2', *points[-1])]}
    return PCBData(footprints={}, nets={1: Net(1, 'GND')}, segments=segs, vias=[],
                   board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                        board_bounds=(0.0, 0.0, 200.0, 200.0)),
                   pads_by_net=pads)


def total_len(segs):
    return sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs)


def octolinear(s):
    dx, dy = abs(s.end_x - s.start_x), abs(s.end_y - s.start_y)
    return dx < 1e-6 or dy < 1e-6 or abs(dx - dy) < 1e-6


def vertices(segs):
    pts = set()
    for s in segs:
        pts.add((round(s.start_x, 4), round(s.start_y, 4)))
        pts.add((round(s.end_x, 4), round(s.end_y, 4)))
    return pts


def test_large_net_is_smoothed():
    pts = staircase(450)
    pcb = board(pts)
    before = total_len(pcb.segments)
    _n, nets, _strip, _added, st = smooth_octolinear_chains([], pcb, clearance=CLR)
    check("450-segment net not skipped", st['nets_skipped_large'] == 0, st)
    check("450-segment net smoothed", nets == 1 and len(pcb.segments) < 450,
          f"450 -> {len(pcb.segments)} segs")
    check("copper got shorter", total_len(pcb.segments) < before - 1.0,
          f"{before:.2f} -> {total_len(pcb.segments):.2f} mm")
    check("output octolinear", all(octolinear(s) for s in pcb.segments))
    v = vertices(pcb.segments)
    ends = [(round(p[0], 4), round(p[1], 4)) for p in (pts[0], pts[-1])]
    check("endpoints preserved", all(e in v for e in ends))


def test_cap_still_skips():
    pcb = board(staircase(450))
    _n, nets, _s, _a, st = smooth_octolinear_chains([], pcb, clearance=CLR,
                                                    max_net_segs=400)
    check("net over an explicit cap is skipped and counted",
          nets == 0 and st['nets_skipped_large'] == 1 and len(pcb.segments) == 450, st)


if __name__ == '__main__':
    test_large_net_is_smoothed()
    test_cap_still_skips()
    print(f"\n{'FAILED: ' + str(len(fails)) if fails else 'All checks passed'}")
    sys.exit(1 if fails else 0)
