#!/usr/bin/env python3
"""collapse_strict_redundant must not leave a route ending ON a pad's outline.

A route reached an off-grid SO-DIMM finger (0.35 x 2.0 mm) at its edge and
wiggled along the pad's side to the centre, then on past it. Every one of
those in-pad segments has both ends in same-net pad copper, so the strict
model removed them all: the end left behind lies exactly on the outline,
which KiCad (and the strict graph) grade joined, so DRC passes a joint that is
a sliver of copper. Found on a 204-pin SO-DIMM board: 91 such ends from route
steps.

Pinned here:
  1. point_depth_in_pad: signed depth for rect, rotated rect, roundrect, oval
     and custom-polygon pads;
  2. the collapse keeps the route reaching into the pad (the end left is at
     least a quarter of the track width inside), while still removing the
     dead-end tail beyond the centre;
  3. an in-pad wiggle beside a trunk that already ends deep in the pad is
     still removed (the #1063 contract stands);
  4. a pad narrower than the track is not graded (no end fits inside it):
     removing the stub to its centre is accepted, as #1519's edge-band
     fixture needs.

    python3 tests/test_strict_collapse_shallow_pad_joint.py
"""
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in (_ROOT, os.path.join(_ROOT, 'py_router'), os.path.join(_ROOT, 'py_tools')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from kicad_parser import Pad, Segment, Net, PCBData
from pcb_modification import collapse_strict_redundant
from check_connected import check_net_connectivity
from check_drc import point_depth_in_pad

FAILS = []


def check(name, cond, detail=""):
    if not cond:
        FAILS.append(name)
    print(("  PASS " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ""))


def _pad(ref, x, y, sx, sy, shape='rect', net_id=7, **kw):
    p = Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
            local_x=0, local_y=0, size_x=sx, size_y=sy, shape=shape,
            layers=['F.Cu'], net_id=net_id, net_name=f'/N{net_id}', rotation=0.0)
    for k, v in kw.items():
        setattr(p, k, v)
    return p


def _seg(x1, y1, x2, y2, w=0.2):
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2,
                   width=w, layer='F.Cu', net_id=7)


def _pcb(segments, pads):
    return PCBData(board_info=None, nets={7: Net(net_id=7, name='/N7')},
                   footprints={}, vias=[], segments=segments,
                   pads_by_net={7: pads})


def _ends(segs):
    """End points used by exactly one segment."""
    n = {}
    for s in segs:
        for q in ((round(s.start_x, 6), round(s.start_y, 6)),
                  (round(s.end_x, 6), round(s.end_y, 6))):
            n[q] = n.get(q, 0) + 1
    return [q for q, c in n.items() if c == 1]


def test_depth():
    print("point_depth_in_pad")
    r = _pad('A', 0, 0, 0.35, 2.0)
    check("rect: centre is the half short side", abs(point_depth_in_pad(0, 0, r) - 0.175) < 1e-9)
    check("rect: on the outline is 0", abs(point_depth_in_pad(-0.1, 1.0, r)) < 1e-9)
    check("rect: inside near the side", abs(point_depth_in_pad(-0.15, 0.5, r) - 0.025) < 1e-9)
    check("rect: outside is negative", abs(point_depth_in_pad(0, 1.3, r) + 0.3) < 1e-9)
    rot = _pad('B', 0, 0, 2.0, 0.35, rect_rotation=90.0)
    check("rotated rect matches the upright one",
          abs(point_depth_in_pad(-0.1, 1.0, rot)) < 1e-9
          and abs(point_depth_in_pad(0, 0, rot) - 0.175) < 1e-9)
    ov = _pad('C', 0, 0, 1.0, 2.0, shape='oval')
    check("oval: on the end arc is 0", abs(point_depth_in_pad(0, 1.0, ov)) < 1e-9)
    check("oval: centre is the half short side", abs(point_depth_in_pad(0, 0, ov) - 0.5) < 1e-9)
    rr = _pad('D', 0, 0, 1.0, 1.0, shape='roundrect', roundrect_rratio=0.25)
    check("roundrect: corner arc 45 degrees out is 0",
          abs(point_depth_in_pad(0.25 + 0.25 / 2 ** 0.5, 0.25 + 0.25 / 2 ** 0.5, rr)) < 1e-9)
    poly = _pad('E', 0, 0, 1.0, 1.0, shape='custom',
                polygons=[[(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]])
    check("custom polygon: inside and outside",
          abs(point_depth_in_pad(0.4, 0, poly) - 0.1) < 1e-9
          and abs(point_depth_in_pad(0.7, 0, poly) + 0.2) < 1e-9)


def test_edge_entry_wiggle():
    print("route entering at the pad edge, wiggling to the centre")
    finger = _pad('J1', 0, 0, 0.35, 2.0)
    far = _pad('U1', 0, 10, 0.6, 0.6)
    trunk = _seg(0, 10, -0.1, 1.0)            # ends ON the finger's end edge
    wig = [_seg(-0.1, 1.0, -0.15, 0.95), _seg(-0.15, 0.95, -0.15, 0.15),
           _seg(-0.15, 0.15, 0, 0)]
    tail = _seg(0, 0, 0, -0.9)                # dead end past the centre
    pcb = _pcb([trunk] + wig + [tail], [finger, far])
    n, _ = collapse_strict_redundant([], pcb, None)
    r = check_net_connectivity(7, pcb.segments, [], [finger, far], [])
    check("net still connected", r['connected'])
    check("tail past the centre removed", tail not in pcb.segments, f"removed {n}")
    ends = [q for q in _ends(pcb.segments) if abs(q[1]) < 1.5]
    deep = [point_depth_in_pad(x, y, finger) for x, y in ends]
    check("the route still ends at least a quarter-width inside the finger",
          len(deep) == 1 and deep[0] >= 0.05 - 1e-6, f"end depth {deep}")


def test_buried_wiggle_still_removed():
    print("wiggle beside a trunk that ends deep in the pad (#1063 contract)")
    pad = _pad('U2', 0, 0, 2.0, 2.0)
    far = _pad('U3', 10, 0, 0.6, 0.6)
    trunk = _seg(0, 0, 10, 0)
    wiggle = _seg(-0.5, 0.3, 0.5, 0.3)
    pcb = _pcb([trunk, wiggle], [pad, far])
    n, _ = collapse_strict_redundant([], pcb, None)
    check("wiggle removed, trunk kept", n == 1 and wiggle not in pcb.segments
          and trunk in pcb.segments)


def test_pad_narrower_than_track():
    print("pad narrower than the track")
    pad = _pad('U4', 0, 0, 0.05, 0.05)
    far = _pad('U5', 0, 10, 0.6, 0.6)
    trunk = _seg(0, 10, -0.05, 0.05, w=0.0963)   # ends off the pad, cap over it
    stub = _seg(-0.05, 0.05, 0, 0, w=0.0963)     # the stub to the pad centre
    pcb = _pcb([trunk, stub], [pad, far])
    n, _ = collapse_strict_redundant([], pcb, None)
    check("the stub to the centre is removed, the cap-overlap joint stays",
          n == 1 and stub not in pcb.segments and trunk in pcb.segments)


if __name__ == '__main__':
    test_depth()
    test_edge_entry_wiggle()
    test_buried_wiggle_still_removed()
    test_pad_narrower_than_track()
    print(f"\n{'FAILED: ' + ', '.join(FAILS) if FAILS else 'All passed'}")
    sys.exit(1 if FAILS else 0)
