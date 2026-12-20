#!/usr/bin/env python3
"""The poured nets a plan taps, read off zone outlines that cross themselves (py_router/plan_together.tap_nets).

  python3 tests/test_tap_nets_invalid_outline.py

A zone outline that crosses itself -- a ring through itself, two lobes meeting at a point -- is legal in KiCad, which
fills every lobe, but shapely reads it as invalid. 45 of 477 corpus boards carry such an outline on a net's zone.
tap_nets takes a pour's own ground as its outline less the zones of other nets drawn over it at a higher priority, and
that difference raised a topology error on an invalid outline, ending the route step; with nothing drawn over it,
buffer(0) kept only one of the two lobes.

1. a self-crossing outline (two lobes, area 50) under another net's higher-priority zone: no error, and the pour's
   ground is both lobes less the zone over it (50 - 4);
2. the same outline alone: both lobes are its ground (area 50), not one (buffer(0) gives 25);
3. a valid outline is read as before: a square less the zone over it.
"""
import os
import sys
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import plan_together as pt                                               # noqa: E402

BAD = []


def check(what, ok, detail=''):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def zone(net, ring, priority=0, layer='In1.Cu'):
    return NS(net_id=net, polygon=ring, holes=[], layer=layer, priority=priority)


def board(*zones):
    return NS(zones=list(zones), nets={}, board_info=NS(copper_layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']))


def ground(pcb, net):
    """the area of the net's pour a plan may tap, or the error tap_nets raised"""
    try:
        got = pt.tap_nets(pcb, {net}, model_of=lambda p, z: None)
    except Exception as e:                                               # the defect this test pins
        return f'{type(e).__name__}: {e}'
    return round(sum(w.geom.area for _L, w in got.get(net, ())), 6)


BOW = [(0, 0), (10, 10), (10, 0), (0, 10)]                               # two triangles meeting at (5, 5): area 50
OVER = [(1, 4), (3, 4), (3, 6), (1, 6)]                                  # 2 x 2, inside the left lobe: area 4
SQUARE = [(0, 0), (10, 0), (10, 10), (0, 10)]

a = ground(board(zone(1, BOW), zone(2, OVER, priority=1)), 1)
check('1. a self-crossing outline under a higher-priority zone of another net: both lobes less that zone, no error',
      a == 46.0, f'{a}')
b = ground(board(zone(1, BOW)), 1)
check('2. the same outline alone: both of its lobes, not one', b == 50.0, f'{b}')
c = ground(board(zone(1, SQUARE), zone(2, OVER, priority=1)), 1)
check('3. a valid outline: the square less the zone over it, as before', c == 96.0, f'{c}')
print(f'{3 - len(BAD)} of 3 checks passed')
sys.exit(1 if BAD else 0)
