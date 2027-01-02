#!/usr/bin/env python3
"""The octolinear smoother keeps a staircase whose shortcut would split
another net's pour off a pad (pour_guard.PourSplitCheck).

The board: a signal net's L-shaped track, (10,10) -> (14,10) -> (14,14), whose
shortcut is the diagonal (10,10) -> (14,14). A ground pour on the same layer
is one fill piece: a main region holding one ground pad, a pocket inside the
L's corner holding another, and a 0.3 mm neck joining the two, which the
diagonal crosses and the L does not. The fill is handed in as KiCad's own (the
exact-fill provider), so the test needs no KiCad.

What must hold:
  1. the L is kept as routed, the refusal counted and naming the pad;
  2. the same pocket with no pad in it: the shortcut is taken (a piece that
     holds no pad is not the pour's to lose);
  3. the pocket's pad also joined by a via to a ground pour on the other layer
     that holds the main region's pad too: the shortcut is taken (the pads
     stay one group);
  4. no pour at all: the shortcut is taken;
  5. the same L and the same pour on two layers, and on three, that all join
     the two pads: every shortcut is taken but the last, which would cut the
     pocket's pad off for good;
  6. a neck beside the shortcut that it leaves narrower than the pour's least
     width, by less than 0.01 mm: the L is kept, for KiCad drops such a neck;
     one that stays 0.012 mm wider is no reason to keep it.
Check 1 fails on the smoother before the check (it takes the shortcut), 5 and
6 on the one that read each layer as filled at the start and a neck alive to
0.01 mm below its least width.

    python3 tests/test_smooth_pour_split.py
"""
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

from kicad_parser import Pad, Net, PCBData, BoardInfo, Segment, Via, Zone
from pcb_modification import smooth_octolinear_chains

fails = []
W = 0.15
CLR = 0.1
L_PATH = [(10.0, 10.0), (14.0, 10.0), (14.0, 14.0)]
MAIN = [(5.0, 10.4), (9.5, 10.4), (9.5, 20.0), (5.0, 20.0)]
NECK = [(9.4, 10.75), (12.7, 10.75), (12.7, 11.05), (9.4, 11.05)]
POCKET = [(12.6, 10.4), (13.6, 10.4), (13.6, 11.4), (12.6, 11.4)]
P1 = (13.1, 10.9)          # the ground pad in the pocket
P2 = (7.0, 15.0)           # the ground pad in the main region


def check(name, cond, detail=""):
    print(("  PASS " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not cond:
        fails.append(name)


def _pad(ref, xy, net_id, name, layers=('F.Cu',), drill=0.0, size=0.4):
    return Pad(component_ref=ref, pad_number='1', global_x=xy[0], global_y=xy[1],
               local_x=0.0, local_y=0.0, size_x=size, size_y=size, shape='rect',
               layers=list(layers), net_id=net_id, net_name=name, drill=drill)


def _fill_ring():
    """MAIN + NECK + POCKET as one ring (the fill piece's outline)."""
    from shapely.geometry import Polygon
    from shapely import union_all
    g = union_all([Polygon(MAIN), Polygon(NECK), Polygon(POCKET)])
    return [tuple(p) for p in g.exterior.coords[:-1]]


def board(pocket_pad=True, other_layer=False, pour=True):
    ring = _fill_ring()
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=W,
                    layer='F.Cu', net_id=1) for a, b in zip(L_PATH, L_PATH[1:])]
    pads = {1: [_pad('U1', L_PATH[0], 1, '/SIG', size=0.3),
                _pad('U2', L_PATH[-1], 1, '/SIG', size=0.3)],
            2: [_pad('J1', P2, 2, 'GND')]}
    if pocket_pad:
        pads[2].append(_pad('J2', P1, 2, 'GND'))
    vias, zones, fills = [], [], {}
    if pour:
        zones.append(Zone(net_id=2, net_name='GND', layer='F.Cu', polygon=list(ring),
                          clearance=CLR, min_thickness=0.1))
        fills[('GND', 'F.Cu')] = [list(ring)]
    if other_layer:
        # the pocket pad's via, and the main pad's, both stand in a B.Cu pour
        vias = [Via(x=P1[0] + 0.3, y=P1[1] + 0.3, size=0.3, drill=0.15,
                    layers=['F.Cu', 'B.Cu'], net_id=2),
                Via(x=P2[0] + 0.5, y=P2[1], size=0.3, drill=0.15,
                    layers=['F.Cu', 'B.Cu'], net_id=2)]
        segs += [Segment(start_x=P1[0], start_y=P1[1], end_x=P1[0] + 0.3,
                         end_y=P1[1] + 0.3, width=W, layer='F.Cu', net_id=2),
                 Segment(start_x=P2[0], start_y=P2[1], end_x=P2[0] + 0.5,
                         end_y=P2[1], width=W, layer='F.Cu', net_id=2)]
        back = [(4.0, 9.0), (16.0, 9.0), (16.0, 21.0), (4.0, 21.0)]
        zones.append(Zone(net_id=2, net_name='GND', layer='B.Cu', polygon=back,
                          clearance=CLR, min_thickness=0.1))
        fills[('GND', 'B.Cu')] = [back]
    pcb = PCBData(footprints={}, nets={1: Net(1, '/SIG'), 2: Net(2, 'GND')},
                  segments=segs, vias=vias,
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                       board_bounds=(0.0, 0.0, 30.0, 30.0)),
                  pads_by_net=pads, zones=zones)
    pcb.exact_fill_provider = lambda: fills
    return pcb


def layered(layers):
    """The board of check 1 on each of the LAYERS, a signal of its own on each;
    the two ground pads go through all of them."""
    ring = _fill_ring()
    nets, segs, zones = {2: Net(2, 'GND')}, [], []
    pads = {2: [_pad('J1', P2, 2, 'GND', layers=layers, drill=0.2),
                _pad('J2', P1, 2, 'GND', layers=layers, drill=0.2)]}
    for n, L in enumerate(layers, 10):
        nets[n] = Net(n, f'/S{n}')
        segs += [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=W,
                         layer=L, net_id=n) for a, b in zip(L_PATH, L_PATH[1:])]
        pads[n] = [_pad(f'U{n}', xy, n, f'/S{n}', layers=(L,), size=0.3)
                   for xy in (L_PATH[0], L_PATH[-1])]
        zones.append(Zone(net_id=2, net_name='GND', layer=L, polygon=list(ring),
                          clearance=CLR, min_thickness=0.1))
    pcb = PCBData(footprints={}, nets=nets, segments=segs, vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=list(layers),
                                       board_bounds=(0.0, 0.0, 30.0, 30.0)),
                  pads_by_net=pads, zones=zones)
    pcb.exact_fill_provider = lambda: {('GND', L): [list(ring)] for L in layers}
    return pcb


def beside(width):
    """Two ground pads joined by a strip along the shortcut, of which it leaves
    a neck of that WIDTH."""
    from shapely.geometry import Polygon
    from shapely import union_all
    edge, q = W / 2 + CLR, math.sqrt(2)

    def at(along, off):
        return 10 + (along + off) / q, 10 + (along - off) / q

    def block(a0, a1, o0, o1):
        return Polygon([at(a0, edge + o0), at(a1, edge + o0), at(a1, edge + o1), at(a0, edge + o1)])
    ring = [tuple(p) for p in union_all([
        block(1.5, 4.0, -0.3, width), block(1.2, 1.6, 0.02, 0.8),
        block(3.9, 4.3, 0.02, 0.8)]).exterior.coords[:-1]]
    pcb = board()
    pcb.zones[0].polygon = list(ring)
    pcb.pads_by_net[2] = [_pad('J1', at(1.4, edge + 0.5), 2, 'GND', size=0.1),
                          _pad('J2', at(4.1, edge + 0.5), 2, 'GND', size=0.1)]
    pcb.exact_fill_provider = lambda: {('GND', 'F.Cu'): [list(ring)]}
    return pcb


def sig_path(pcb):
    return sorted((round(s.start_x, 3), round(s.start_y, 3), round(s.end_x, 3),
                   round(s.end_y, 3)) for s in pcb.segments if s.net_id == 1)


def smooth(pcb):
    return smooth_octolinear_chains([], pcb, clearance=CLR)


def main():
    print("1. the shortcut would cut the pocket's pad off the pour")
    pcb = board()
    before = sig_path(pcb)
    _n, nets, _strip, _added, st = smooth(pcb)
    check("the L is kept as routed", sig_path(pcb) == before and nets == 0,
          f"{sig_path(pcb)}")
    check("the refusal is counted", st.get('chains_pour_kept') == 1, f"{st.get('chains_pour_kept')}")
    check("and names the pour and the pad",
          any('GND' in m and 'J2.1' in m for m in st.get('pour_kept') or []),
          f"{st.get('pour_kept')}")

    print("2. the pocket holds no pad")
    pcb = board(pocket_pad=False)
    _n, nets, _strip, _added, st = smooth(pcb)
    check("the shortcut is taken", nets == 1 and len(sig_path(pcb)) == 1, f"{sig_path(pcb)}")

    print("3. the pocket's pad is joined on the other layer too")
    pcb = board(other_layer=True)
    _n, nets, _strip, _added, st = smooth(pcb)
    check("the shortcut is taken", nets == 1 and len(sig_path(pcb)) == 1,
          f"{sig_path(pcb)} {st.get('pour_kept')}")

    print("4. no pour")
    pcb = board(pour=False)
    _n, nets, _strip, _added, st = smooth(pcb)
    check("the shortcut is taken", nets == 1 and len(sig_path(pcb)) == 1, f"{sig_path(pcb)}")

    print("5. the pads are joined on several layers, each with an L of its own")
    for layers in (['F.Cu', 'B.Cu'], ['F.Cu', 'In1.Cu', 'B.Cu']):
        pcb = layered(layers)
        _n, nets, _strip, _added, st = smooth(pcb)
        kept = [L for L in layers if sum(s.layer == L for s in pcb.segments) == 2]
        check(f"{len(layers)} layers: one L is kept", len(kept) == 1 and nets == len(layers) - 1,
              f"{kept} {st.get('pour_kept')}")

    print("6. the shortcut leaves a neck about as wide as the pour's least width, 0.1 mm")
    for width, stays in ((0.085, True), (0.092, True), (0.097, True), (0.112, False), (0.13, False)):
        pcb = beside(width)
        smooth(pcb)
        check(f"{width} mm: the L is {'kept' if stays else 'straightened'}",
              (len(sig_path(pcb)) == 2) == stays, f"{sig_path(pcb)}")

    print(f"\n{'FAILED: ' + ', '.join(fails) if fails else 'ALL PASSED'}")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
