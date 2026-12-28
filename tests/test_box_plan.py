#!/usr/bin/env python3
"""A few nets laid again together inside a box (box_plan): what is taken up, what stays, and what they are laid again on.

  python3 tests/test_box_plan.py

  1. a track that crosses the box is cut at its border: the parts outside stay, each on the old line to its last digit;
     one that only touches the border, or lies outside, is left alone.
  2. two routes that stand in each other's way are laid again round a new track, together, and what lies beyond the box
     is as it was.
  3. parts of a net that its copper beyond the box joins are not joined again inside it.
  4. a route through a lane whose middle is half a step off the run's grid comes back: the box has half the run's grid.
  5. what `movable` holds is not taken up.
No KiCad needed.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from box_plan import outside_box, replan_in_box          # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb        # noqa: E402
from net_rescue import _net_component_info               # noqa: E402
from routing_config import GridRouteConfig               # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(pads, tracks):
    """a 20 x 20 mm board of round pads on B.Cu {name: (x, y, size, net)} and tracks [(net, corners)] of 0.2 mm"""
    lay = '(0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user)'
    out = [f'(kicad_pcb (version 20260206) (generator "pcbnew") (general (thickness 1.6)) (paper "A4") (layers {lay}) (setup)',
           '(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts"))']
    out += [f'(footprint "t:P" (layer "B.Cu") (at {x} {y}) (property "Reference" "{r}" (at 0 0 0) (layer "B.SilkS"))'
            f' (pad "1" smd circle (at 0 0) (size {s} {s}) (layers "B.Cu") (net "{n}")))' for r, (x, y, s, n) in pads.items()]
    out += [f'(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.2) (layer "B.Cu") (net "{n}"))'
            for n, pts in tracks for a, b in zip(pts, pts[1:])]
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'b.kicad_pcb')
        with open(f, 'w', encoding='utf-8') as h:
            h.write('\n'.join(out) + '\n)\n')
        with contextlib.redirect_stdout(io.StringIO()):
            return parse_kicad_pcb(f)


def nid(pcb, name):
    return next(i for i, n in pcb.nets.items() if n.name == name)


def parts(pcb, name):
    return _net_component_info(pcb, nid(pcb, name))[0]


def replan(pcb, nets, box, movable=lambda o: True):
    cfg = GridRouteConfig(layers=['B.Cu'], grid_step=0.1, clearance=0.2, track_width=0.2, via_size=0.6, via_drill=0.3)
    with contextlib.redirect_stdout(io.StringIO()):
        return replan_in_box(pcb, cfg, [nid(pcb, n) for n in nets], box, None, movable)


def key(s):
    return (s.layer, *sorted([(round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))]))


def main():
    t = lambda *c: Segment(start_x=c[0], start_y=c[1], end_x=c[2], end_y=c[3], width=0.2, layer='B.Cu', net_id=1)   # noqa: E731
    box = (5.0, 5.0, 10.0, 10.0)
    cut = lambda s: None if outside_box(s, box) is None else [key(p)[1:] for p in outside_box(s, box)]             # noqa: E731
    check('1. through the box: both ends stay, cut at the border', cut(t(1, 7, 14, 7)) == [((1, 7), (5, 7)), ((10, 7), (14, 7))],
          str(cut(t(1, 7, 14, 7))))
    check('1. a diagonal is cut on its own line', cut(t(3, 4, 8, 9)) == [((3, 4), (5, 6))], str(cut(t(3, 4, 8, 9))))
    check('1. inside: nothing stays; outside, or along the border alone: left alone',
          cut(t(6, 6, 9, 6)) == [] and cut(t(1, 1, 4, 4)) is None and cut(t(1, 2, 14, 2)) is None and cut(t(3, 12, 12, 12)) is None
          and cut(t(4, 6, 5, 6)) is None)

    # (A and B side by side from left to right, G a new track down from the top to the point between them: both have to go
    # below it, B first)
    pads = {'A1': (2, 9, 0.3, 'A'), 'A2': (18, 9, 0.3, 'A'), 'B1': (2, 9.6, 0.3, 'B'), 'B2': (18, 9.6, 0.3, 'B'),
            'G1': (10, 2, 0.6, 'G')}
    pcb = board(pads, [('A', [(2, 9), (18, 9)]), ('B', [(2, 9.6), (18, 9.6)])])
    pcb.segments.append(Segment(start_x=10, start_y=2, end_x=10, end_y=10.5, width=0.2, layer='B.Cu', net_id=nid(pcb, 'G')))
    box = (5.0, 3.0, 15.0, 15.0)
    replan(pcb, ('A', 'B'), box)
    beyond = [key(s) for s in pcb.segments if s.net_id == nid(pcb, 'A') and max(s.start_x, s.end_x) <= 5.0]
    under = all(max(max(s.start_y, s.end_y) for s in pcb.segments if s.net_id == nid(pcb, n)) > 10.5 for n in 'AB')
    check('2. two routes laid again together round a track across both', parts(pcb, 'A') == 1 and parts(pcb, 'B') == 1 and under
          and beyond == [('B.Cu', (2.0, 9.0), (5.0, 9.0))], f"A {parts(pcb, 'A')}, B {parts(pcb, 'B')} part(s); left of the box {beyond}")

    # (C's two pads joined twice: straight through the box, and by a way far round it)
    pads = {'C1': (1, 10, 0.3, 'C'), 'C2': (19, 10, 0.3, 'C')}
    pcb = board(pads, [('C', [(1, 10), (19, 10)]), ('C', [(1, 10), (1, 1), (19, 1), (19, 10)])])
    replan(pcb, ('C',), (9.0, 9.0, 11.0, 11.0))
    inside = [key(s) for s in pcb.segments if s.net_id == nid(pcb, 'C') and 9.0 < (s.start_x + s.end_x) / 2 < 11.0 and s.start_y > 4]
    check('3. what is joined beyond the box is not joined again inside', not inside and parts(pcb, 'C') == 1, str(inside))

    # (E runs between two pads of another net whose edges stand 0.65 mm apart: the middle of a track of 0.2 with 0.2 to
    # either side lies between x = 10.025 and 10.075)
    pads = {'E1': (10, 3, 0.3, 'E'), 'E2': (10, 17, 0.3, 'E'), 'W1': (7.225, 10, 5.0, 'W'), 'W2': (12.875, 10, 5.0, 'W'),
            'V1': (2.2, 10, 4.2, 'V'), 'V2': (17.8, 10, 4.2, 'V')}
    pcb = board(pads, [('E', [(10, 3), (10.05, 3.05), (10.05, 16.95), (10, 17)])])
    replan(pcb, ('E',), (4.0, 5.0, 16.0, 15.0))
    check("4. the route comes back through a lane half a step off the run's grid", parts(pcb, 'E') == 1, f"{parts(pcb, 'E')} part(s)")

    pcb = board({'A1': (2, 9, 0.3, 'A'), 'A2': (18, 9, 0.3, 'A')}, [('A', [(2, 9), (18, 9)])])
    was = [key(s) for s in pcb.segments]
    replan(pcb, ('A',), (5.0, 3.0, 15.0, 15.0), movable=lambda o: False)
    check('5. what may not move is not taken up', [key(s) for s in pcb.segments] == was)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
