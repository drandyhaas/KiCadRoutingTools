#!/usr/bin/env python3
"""The supply ties' pieces are cut at a pad of their net only where their copper meets the pad: on the pad's own
layers, or by a via's barrel (route_bus._on_pad, the cut field_ties.pieces_of asks).

  python3 tests/test_622_tie_pieces_layer.py

The cut read a pad's outline on every layer, so a joint of two inner-layer tracks beneath an outer-layer pad split a
tie into two pieces there -- and taking one piece out (it walled a pad, or stood on a way) left the other half
standing, joined to nothing. A pad of net 1 on B.Cu at (0, 1), 0.5 x 0.5 mm:

1. two inner-layer tracks of net 1 joined beneath it are ONE piece (no contact with the pad);
2. two B.Cu tracks of net 1 joined on it are two pieces (the pad joins them already);
3. a via of net 1 standing on it is cut there (its barrel meets the pad), on whichever layer its tracks run;
4. a joint beside the pad, off its copper, is never cut;
5. the witness: a cut that ignores the layer splits case 1.
"""
import os
import sys
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import field_ties as ft                                      # noqa: E402
import route_bus as rb                                       # noqa: E402

fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def T(x1, y1, x2, y2, layer, net=1):
    return {'start': (x1, y1), 'end': (x2, y2), 'width': 0.1, 'layer': layer, 'net_id': net}


def V(x, y, net=1):
    return {'x': x, 'y': y, 'size': 0.25, 'drill': 0.15, 'layers': ['F.Cu', 'B.Cu'], 'net_id': net}


PAD = NS(net_id=1, global_x=0.0, global_y=1.0, size_x=0.5, size_y=0.5, layers=['B.Cu', 'B.Mask'], drill=0.0)
PCB = NS(footprints={'P1': NS(pads=[PAD])})
key = lambda pcs: sorted(sorted(id(o) for o in pc) for pc in pcs)      # noqa: E731


def main():
    cut = rb._on_pad(PCB)
    inner = [T(0, 0, 0, 1, 'In1.Cu'), T(0, 1, 0, 2, 'In1.Cu')]
    check(key(ft.pieces_of(inner, [], cut)) == key([inner]),
          '1: two inner-layer tracks joined beneath a B.Cu pad are one piece')
    back = [T(0, 0, 0, 1, 'B.Cu'), T(0, 1, 0, 2, 'B.Cu')]
    check(key(ft.pieces_of(back, [], cut)) == key([[back[0]], [back[1]]]),
          '2: two B.Cu tracks joined on the B.Cu pad are two pieces')
    via = [V(0, 1)]
    tracks = [T(0, 0, 0, 1, 'In1.Cu')]
    got = ft.pieces_of(tracks, via, cut)
    check(key(got) == key([tracks, via]), '3: a via standing on the pad is cut from the inner-layer track there')
    beside = [T(2, 0, 2, 1, 'B.Cu'), T(2, 1, 2, 2, 'B.Cu')]
    check(key(ft.pieces_of(beside, [], cut)) == key([beside]), '4: a joint off the pad\'s copper is not cut')
    blind = lambda nid, x, y, layer=None: cut(nid, x, y, None)        # noqa: E731  (every layer, as the cut read)
    check(key(ft.pieces_of(inner, [], blind)) == key([[inner[0]], [inner[1]]]),
          '5: the witness -- read on every layer, case 1 splits in two')
    print('tie pieces by layer: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
