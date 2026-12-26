#!/usr/bin/env python3
"""The middle of a track chain longer than two walk caps is smoothed too (#2270).

`smooth_octolinear_chains` and `merge_collinear_segments` walk each chain
from its anchors (pad, via, junction, loose end) and stop a walk after
`max_chain_segs` segments. The vertex where a walk stopped is no anchor, so
no other walk started there: on a chain longer than twice the cap, the
segments between the two walked pieces were never in any chain. A 450-piece
staircase kept 250 of its 0.1 mm steps; a straight track of 2500 collinear
pieces kept 500.

What must hold:
  * the smoother leaves no grid step on a 450-piece staircase away from its
    pads, endpoints kept, output octolinear;
  * the collinear merge joins a 2500-piece straight track into one piece
    per walk;
  * a chain under the cap is smoothed as before.

    python3 tests/test_smooth_long_chain.py
"""
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'py_tools'))

from kicad_parser import Pad, Net, PCBData, BoardInfo, Segment
from pcb_modification import smooth_octolinear_chains, merge_collinear_segments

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


def straight(n_segs):
    return [(10.0 + i * STEP, 10.0) for i in range(n_segs + 1)]


def board(points):
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                    width=W, layer='F.Cu', net_id=1)
            for a, b in zip(points, points[1:])]
    pads = {1: [_pad('U1', *points[0]), _pad('U2', *points[-1])]}
    return PCBData(footprints={}, nets={1: Net(1, 'GND')}, segments=segs, vias=[],
                   board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                        board_bounds=(0.0, 0.0, 400.0, 400.0)),
                   pads_by_net=pads)


def seg_len(s):
    return math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)


def octolinear(s):
    dx, dy = abs(s.end_x - s.start_x), abs(s.end_y - s.start_y)
    return dx < 1e-6 or dy < 1e-6 or abs(dx - dy) < 1e-6


def vertices(segs):
    pts = set()
    for s in segs:
        pts.add((round(s.start_x, 4), round(s.start_y, 4)))
        pts.add((round(s.end_x, 4), round(s.end_y, 4)))
    return pts


def steps_away_from_pads(segs, ends):
    """Grid steps (< 0.3 mm) farther than 1 mm from both pads."""
    def far(x, y):
        return all(math.hypot(x - ex, y - ey) > 1.0 for ex, ey in ends)
    return [s for s in segs if seg_len(s) < 0.3
            and far(s.start_x, s.start_y) and far(s.end_x, s.end_y)]


def test_long_staircase_smoothed_end_to_end():
    pts = staircase(450)
    pcb = board(pts)
    _n, nets, _s, _a, st = smooth_octolinear_chains([], pcb, clearance=CLR,
                                                    max_net_segs=4000)
    ends = [pts[0], pts[-1]]
    left = steps_away_from_pads(pcb.segments, ends)
    check("no grid step left in the middle of a 450-piece staircase", not left,
          f"{len(left)} left, 450 -> {len(pcb.segments)} segs, chains {st['chains']}")
    check("output octolinear", all(octolinear(s) for s in pcb.segments))
    v = vertices(pcb.segments)
    check("endpoints preserved",
          all((round(x, 4), round(y, 4)) in v for x, y in ends))


def test_short_staircase_unchanged():
    # Under the cap the chain is one walk, as before the fix.
    pcb = board(staircase(80))
    _n, nets, _s, _a, st = smooth_octolinear_chains([], pcb, clearance=CLR)
    check("80-piece staircase is one chain", st['chains'] == 1, st)
    check("80-piece staircase smoothed", nets == 1 and len(pcb.segments) < 80,
          f"80 -> {len(pcb.segments)} segs")


def test_long_straight_track_merged():
    pts = straight(2500)
    pcb = board(pts)
    _n, nets, _s, _a, st = merge_collinear_segments([], pcb)
    # Walks of up to 1000 pieces: one segment per walk, 3 in all.
    check("2500-piece straight track merged in walks of 1000",
          len(pcb.segments) == 3, f"2500 -> {len(pcb.segments)} segs, chains {st['chains']}")
    total = sum(seg_len(s) for s in pcb.segments)
    check("merged copper keeps its length", abs(total - 250.0) < 1e-6, f"{total:.6f} mm")


if __name__ == '__main__':
    test_long_staircase_smoothed_end_to_end()
    test_short_staircase_unchanged()
    test_long_straight_track_merged()
    print(f"\n{'FAILED: ' + str(len(fails)) if fails else 'All checks passed'}")
    sys.exit(1 if fails else 0)
