#!/usr/bin/env python3
"""A track pulled straight stays joined by its width, not by a graze (pcb_modification.smooth_octolinear_chains, StrictRemovalModel).

  python3 tests/test_a_joint_is_no_graze.py

A track 0.3 mm wide goes down to a via of its net and on past it: its corner lies in the via, 0.05 mm off the middle, where the
grid has its points. The stretch may be cut off only where one of its ends, or the way that comes for it, holds the via: with
its middle in the ring, or no farther from it than what goes. The same for a pad it runs over and for another track of the net.

1. VIA, 2. PAD, 3. TRACK: the net does not leave it for a shorter way, though the end of the stretch still reaches it by 0.01 mm;
4. a stretch whose end lies in the via itself is still pulled straight, and one whose new way runs into the via as deep;
5. REDUNDANT COPPER: the piece that leads a track into the middle of its pad stays, though another track of the net passes the
   pad's corner by 0.012 mm; where that track runs over the pad, the piece goes;
6. a track ends 0.01 mm short of its pad: a bit that lies in the pad by itself, and joins nothing to it, goes; one that leads that track's
   end in to the middle stays."""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment, Via  # noqa: E402
from pcb_modification import collapse_strict_redundant, smooth_octolinear_chains  # noqa: E402

BAD, N = [], [0]
W = 0.3


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def pad(ref, x, y, size=(0.5, 0.5), layer='B.Cu'):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=size[0], size_y=size[1], shape='rect', layers=[layer],
               net_id=1, net_name='A', drill=0)


def smoothed(points, pads=(), vias=(), more=()):
    """the net's tracks of the chain along POINTS on B.Cu afterwards, a pad at either end, with MORE tracks [(corner, corner, width)] of another width"""
    ps = [pad('C1', *points[0]), pad('C2', *points[-1]), *pads]
    seg = lambda a, b, w=W: Segment(*a, *b, w, 'B.Cu', 1)                                                    # noqa: E731
    pcb = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 2: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu']), nets={1: Net(1, 'A', ps)}, footprints={}, vias=list(vias),
                  segments=[seg(a, b) for a, b in zip(points, points[1:])] + [seg(*m) for m in more], pads_by_net={1: ps})
    smooth_octolinear_chains([], pcb, clearance=0.1)
    return [s for s in pcb.segments if s.width == W]


def nearest(segs, x, y):
    def off(s):
        vx, vy = s.end_x - s.start_x, s.end_y - s.start_y
        t = max(0.0, min(1.0, ((x - s.start_x) * vx + (y - s.start_y) * vy) / ((vx * vx + vy * vy) or 1.0)))
        return math.hypot(s.start_x + vx * t - x, s.start_y + vy * t - y)
    return min(off(s) for s in segs)


def main():
    # (the corner at (0, -0.05), the end of the stretch 0.39 from the via's middle, whose ring and the track's half width make 0.40; the shorter way goes up from that end)
    dip = [(-3.0, 0.25), (-0.3, 0.25), (0.0, -0.05), (1.3, 1.25), (3.0, 1.25)]
    via = Via(0.0, 0.0, 0.5, 0.25, ['F.Cu', 'B.Cu'], 1)
    off = nearest(smoothed(dip, vias=[via], pads=[pad('U1', 0.0, -2.0, layer='F.Cu')]), 0.0, 0.0)
    check("1. the net's track stays in the via with its middle", off < 0.251, round(off, 3))
    # (it comes along the pad's left side, touching it by 0.01, turns over the pad and goes back)
    off = nearest(smoothed([(-0.29, -3.0), (-0.29, 0.1), (0.6, 0.1), (0.6, 1.0), (-3.0, 1.0)], pads=[pad('U1', 0.0, 0.0, (0.3, 0.3))]), 0.0, 0.0)
    check('2. a track over a pad stays on it', off < 0.11, round(off, 3))
    dip = [(-3.0, 0.1), (-0.15, 0.1), (0.0, -0.05), (0.15, 0.1), (3.0, 0.1)]
    off = nearest(smoothed(dip, pads=[pad('U1', 0.0, -2.0)], more=[((0.0, -2.0), (0.0, -0.08), 0.2)]), 0.0, -0.08)
    check('3. a corner on another track of the net stays on it', off < 0.031, round(off, 3))
    got = smoothed([(-3.0, 0.1), (-0.3, 0.1), (-0.2, 0.0), (0.0, 0.0), (0.2, 0.0), (0.3, 0.1), (3.0, 0.1)], vias=[Via(0.0, 0.0, 0.7, 0.3, ['F.Cu', 'B.Cu'], 1)], pads=[pad('U1', 0.0, -2.0, layer='F.Cu')])
    straight = smoothed([(-3.0, 0.2), (-0.2, 0.2), (0.0, 0.0), (0.2, 0.2), (3.0, 0.2)], vias=[Via(0.1, 0.05, 0.5, 0.25, ['F.Cu', 'B.Cu'], 1)], pads=[pad('U1', 0.0, -2.0, layer='F.Cu')])
    check('4. one whose new way runs into the via is pulled straight', all(s.start_y == s.end_y == 0.2 for s in straight), [(s.start_x, s.start_y, s.end_x, s.end_y) for s in straight])
    check('4. one whose ends lie in the via is pulled straight', len(got) < 6, [(s.start_x, s.start_y, s.end_x, s.end_y) for s in got])
    # (the pad's corner is at (0.325, 0.764); the other track comes down past it at x + y = OVER, and across the first one)
    for over, stays in ((1.089 + 0.017, True), (0.6, False)):
        ps = [pad('U1', 0.0, 0.0, (0.65, 1.528)), pad('C2', 3.0, 0.541), pad('C3', -2.0, over + 2.0)]
        into = Segment(0.0, 0.0, 0.541, 0.541, 0.1, 'B.Cu', 1)
        its = [into, Segment(0.541, 0.541, 3.0, 0.541, 0.1, 'B.Cu', 1), Segment(-2.0, over + 2.0, *((over - 0.411, 0.411) if stays else (over - 0.541, 0.541)), 0.1, 'B.Cu', 1)]
        its += [] if stays else [Segment(over - 0.541, 0.541, 0.541, 0.541, 0.1, 'B.Cu', 1)]
        pcb = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 2: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu']), nets={1: Net(1, 'A', ps)}, footprints={}, vias=[], segments=list(its), pads_by_net={1: ps})
        collapse_strict_redundant([{'new_segments': list(its)}], pcb, {1})
        check('5. ' + ('a pad is not left with a graze' if stays else 'a second way into a pad goes'), any(s is into for s in pcb.segments) == stays, len(pcb.segments))
    for bit, stays in (((-0.1, -0.2, 0.2, -0.2), False), ((-0.4, 0.51, 0.0, 0.0), True)):
        ps = [pad('U1', 0.0, 0.0, (1.0, 1.0)), pad('C2', -0.4, 3.0)]
        bit = Segment(*bit, 0.1, 'B.Cu', 1)
        its = [Segment(-0.4, 3.0, -0.4, 0.51, 0.1, 'B.Cu', 1), bit]
        pcb = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 2: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu']), nets={1: Net(1, 'A', ps)}, footprints={}, vias=[], segments=list(its), pads_by_net={1: ps})
        collapse_strict_redundant([{'new_segments': list(its)}], pcb, {1})
        check('6. ' + ("the bit that leads a track's end into its pad stays" if stays else 'a bit in the pad that joins nothing to it goes'), any(s is bit for s in pcb.segments) == stays, len(pcb.segments))
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
