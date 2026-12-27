#!/usr/bin/env python3
"""check_drc.new_copper_refusal refuses a track that crosses another net's track in the middle (#2285).

  python3 tests/test_2285_new_copper_crossing.py

It measured two tracks from their four ends, so of two that cross far from any end it said that they clear one another. What it lets
through is laid as it is: the legs of a pair, the shared vias' tracks of chips on both faces, a rescue's vias.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from check_drc import new_copper_refusal  # noqa: E402
from kicad_parser import BoardInfo, Net, PCBData, Segment  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BAD = []


def check(what, ok, got=''):
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got!r}'))
    if not ok:
        BAD.append(what)


def seg(x0, y0, x1, y1, net, layer='F.Cu'):
    return Segment(x0, y0, x1, y1, 0.1, layer, net)


def refusal(new, there):
    pcb = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0, 0, 20, 20)),
                  nets={n: Net(n, f'N{n}') for n in (0, 1, 2)}, footprints={}, vias=[], segments=[there], pads_by_net={}, zones=[])
    config = GridRouteConfig(track_width=0.1, clearance=0.1, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'])
    return new_copper_refusal([new], [], pcb, config)


there = seg(2, 10, 18, 10, 2)
CROSSES = 'track F.Cu grazes net 2 track'
for what, new, want in (('across it, ends 5 mm off', seg(10, 5, 10, 15, 1), CROSSES), ('across it at 45 degrees', seg(5, 5, 15, 15, 1), CROSSES),
                        ('with its end on it', seg(10, 5, 10, 10, 1), CROSSES), ('beside it, nearer than the clearance', seg(2, 10.15, 18, 10.15, 1), CROSSES),
                        ('beside it, at the clearance', seg(2, 10.25, 18, 10.25, 1), ''), ('across it on the other layer', seg(10, 5, 10, 15, 1, 'B.Cu'), ''),
                        ('across a track of its own net', seg(10, 5, 10, 15, 2), '')):
    got = refusal(new, there)
    check(what + (': refused' if want else ': not refused'), got == want, got)
sys.exit(1 if BAD else 0)
