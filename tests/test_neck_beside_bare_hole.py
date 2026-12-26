#!/usr/bin/env python3
"""A bare hole beside a pad does not neck the track into it through a clearance it has no part in.

A USB-C connector's pads take a 0.5 mm rail. Its plastic peg, a hole with no copper and no net 1.1 mm from the rail's last
piece, stood within the 3 mm that a high-voltage rule asks of another net, the widest clearance on the board, and the rail
went in through a 0.2 mm neck. The hole's own reach is what the obstacle map stamps it at.

    python3 tests/test_neck_beside_bare_hole.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'rust_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from kicad_parser import BoardInfo, Net                            # noqa: E402
from routing_config import GridRouteConfig                         # noqa: E402
from synth import make_pad, make_pcb, make_seg                     # noqa: E402
import single_ended_routing as ser                                 # noqa: E402

fails = []
CX, CY = 10.005, 10.0            # the pad's centre, off the grid in x


def check(name, ok, detail=''):
    print(('PASS' if ok else 'FAIL') + f': {name}' + (f' -- {detail}' if detail else ''))
    if not ok:
        fails.append(name)


def board(segs, others=()):
    pads = {1: [make_pad(1, CX, CY, size_x=1.45, size_y=0.6), make_pad(1, 16.0, 6.0, ref='U2', size_x=0.6, size_y=0.6)]}
    for p in others:
        pads.setdefault(p.net_id, []).append(p)
    return make_pcb(pads_by_net=pads, nets={1: Net(1, '/V'), 2: Net(2, '/A')}, segments=segs,
                    board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, board_bounds=(0, 0, 30, 30),
                                         copper_layers=['F.Cu', 'B.Cu']))


def peg(x, y):
    return make_pad(0, x, y, ref='J1', num='', size_x=0.65, size_y=0.65, drill=0.65,
                    pad_type='np_thru_hole', layers=('*.Cu',))


entry = make_seg(CX, CY, 11.0, 10.0, width=0.5)
hv = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.15, grid_step=0.025)
hv.net_clearances = {2: 3.0}
check("the exact check admits the full width", ser._neck_zone_exact_fits(entry, board([entry], [peg(8.55, 9.56)]), 1, hv))
check("a hole within its own reach still stands it aside",
      not ser._neck_zone_exact_fits(entry, board([entry], [peg(9.3, 9.45)]), 1, hv))

print('\n' + (f"FAILED: {', '.join(fails)}" if fails else 'All passed'))
sys.exit(1 if fails else 0)
