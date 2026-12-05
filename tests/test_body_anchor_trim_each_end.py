#!/usr/bin/env python3
"""The in-run body-anchor trim tries each free end on its own.

A track with BOTH ends free and two tees on its body has a dead tail at each
end. If cutting one tail strands a pad that sits under the track's body, the
connectivity gate refuses that cut -- and the other end's tail must still be
trimmed. A trim proposal that only ever offers the first end would leave that
tail shipping as KiCad `track_dangling`.

Board: track S (0,0)-(20,0); pad P1 at (2,0) under S's body; tees at x=5 and
x=15 run to pads P2 (5,10) and P3 (15,10). Cutting the start back to x=5
strands P1 (refused); cutting the end back to x=15 strands nothing.

    python3 tests/test_body_anchor_trim_each_end.py
"""

import os
import sys

RUN_ALL_FAST_OK = True

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

from kicad_parser import Pad, Segment, Net, PCBData, BoardInfo  # noqa: E402
from pcb_modification import trim_dangles_past_body_anchor  # noqa: E402
from check_connected import check_net_connectivity  # noqa: E402


def pad(ref, x, y):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
               local_x=0, local_y=0, size_x=1.0, size_y=1.0, shape='rect',
               layers=['F.Cu'], net_id=1, net_name='N1', rotation=0.0)


def seg(a, b):
    return Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                   width=0.2, layer='F.Cu', net_id=1)


def main():
    s = seg((0, 0), (20, 0))
    tees = [seg((5, 0), (5, 10)), seg((15, 0), (15, 10))]
    pads = [pad('P1', 2, 0), pad('P2', 5, 10), pad('P3', 15, 10)]
    b = PCBData(footprints={}, nets={1: Net(1, 'N1')}, segments=[s] + tees,
                vias=[], board_info=BoardInfo(layers={},
                                              copper_layers=['F.Cu', 'B.Cu']),
                pads_by_net={1: pads})
    b.zones = []
    results = [{'new_segments': [s] + tees, 'new_vias': []}]
    n, _strip = trim_dangles_past_body_anchor(results, b, {1})

    fails = []
    if n != 1:
        fails.append(f'expected 1 trim, got {n}')
    if (s.start_x, s.start_y, s.end_x, s.end_y) != (0, 0, 15.0, 0.0):
        fails.append('the end tail was not cut back to the tee at x=15: '
                     f'S is ({s.start_x}, {s.start_y})-({s.end_x}, {s.end_y})')
    r = check_net_connectivity(1, b.segments, [], pads)
    if r.get('disconnected_pads'):
        fails.append(f"pads stranded: {r['disconnected_pads']}")
    for f in fails:
        print('FAIL', f)
    print('PASS' if not fails else f'{len(fails)} failure(s)')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
