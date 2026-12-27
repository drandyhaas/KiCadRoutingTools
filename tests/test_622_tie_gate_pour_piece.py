#!/usr/bin/env python3
"""A tie that parts a rail's pour: the ties' gate takes the one that stands in that pour (awx/route_bus._nearest_piece).

  python3 tests/test_622_tie_gate_pour_piece.py

The route step's plan names a piece of a pour cut from its main body by a pad over it, 'NET at REF.PAD piece'. The gate read the pad's
number as '1 piece', found no such pad and threw every tie of the pass away; read right, it took the ties nearest the pad, and the one
that cut the pour in two, another rail's track on its layer five millimetres off, stood.

1. a pad's own name: the tie nearest the pad, whatever it is;
2. a pour's piece: the nearest of those with copper in a pour of that net: a via on any layer, a track on the pour's own alone, by any
   point of it;
3. ...one already going is passed over, then the next in the pour; none left there: nothing, not the nearest one outside.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import route_bus as rb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


RAIL, GND = 1, 2
pad = types.SimpleNamespace(pad_number='1', global_x=2.0, global_y=2.0)
pcb = types.SimpleNamespace(footprints={'C1': types.SimpleNamespace(pads=[pad])},
                            zones=[types.SimpleNamespace(net_id=RAIL, layer='In3.Cu', polygon=[(0, 0), (20, 0), (20, 4), (0, 4)]),
                                   types.SimpleNamespace(net_id=GND, layer='In1.Cu', polygon=[(0, 0), (20, 0), (20, 20), (0, 20)])])
track = lambda x0, y0, x1, y1, L, net=GND: dict(start=(x0, y0), end=(x1, y1), width=0.1, layer=L, net_id=net)       # noqa: E731
via = lambda x, y, net=GND: dict(x=x, y=y, size=0.4, net_id=net)       # noqa: E731
over = [track(2.5, 2.0, 3.0, 2.0, 'B.Cu')]                             # (near the pad, over the pour, on another layer)
out = [via(2.0, 5.0)]                                                  # (nearer than the next, beside the pour)
neck = [track(12.0, 9.0, 12.0, 2.0, 'B.Cu'), via(12.0, 2.0)]           # (a run on the back and its via in the pour)
far = [track(18.0, -3.0, 18.0, 9.0, 'In3.Cu')]                         # (a track on the pour's own layer, right through it, its ends outside)
own = [via(4.0, 2.0, RAIL)]                                            # (the rail's own tie)
ties = [over, out, neck, far, own]
ask = lambda name, gone=(): rb._nearest_piece(pcb, name, ties, RAIL, {id(o) for pc in gone for o in pc})       # noqa: E731
check('1. a pad\'s own name: the nearest tie of another net', ask('/RAIL at C1.1') == over, ask('/RAIL at C1.1'))
check('2. a pour\'s piece: the nearest that stands in the pour', ask('/RAIL at C1.1 piece') == neck, ask('/RAIL at C1.1 piece'))
check('3. ...then the next one there', ask('/RAIL at C1.1 piece', [neck]) == far, ask('/RAIL at C1.1 piece', [neck]))
check('3. ...none left in the pour: nothing', ask('/RAIL at C1.1 piece', [neck, far]) == [], ask('/RAIL at C1.1 piece', [neck, far]))
check('3. a pad the board has not: nothing', ask('/RAIL at C9.1 piece') == [])
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
