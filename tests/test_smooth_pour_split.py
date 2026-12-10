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
  4. no pour at all: the shortcut is taken.
Check 1 fails on the smoother before the check (it takes the shortcut).

    python3 tests/test_smooth_pour_split.py
"""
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

    print("5. --smooth-large-nets: the same two boards, the net above max_net_segs")
    pcb = board()
    before = sig_path(pcb)
    _n, nets, _strip, _added, st = smooth_octolinear_chains(
        [], pcb, clearance=CLR, max_net_segs=1, smooth_large_nets=True)
    check("the net took the large-net path", st.get('nets_large') == 1, f"{st.get('nets_large')}")
    check("the L is kept as routed", sig_path(pcb) == before and nets == 0, f"{sig_path(pcb)}")
    check("the refusal is counted", st.get('chains_pour_kept') == 1, f"{st.get('chains_pour_kept')}")
    pcb = board(pocket_pad=False)
    _n, nets, _strip, _added, st = smooth_octolinear_chains(
        [], pcb, clearance=CLR, max_net_segs=1, smooth_large_nets=True)
    check("with no pad in the pocket the shortcut is taken",
          nets == 1 and len(sig_path(pcb)) == 1, f"{sig_path(pcb)}")

    print(f"\n{'FAILED: ' + ', '.join(fails) if fails else 'ALL PASSED'}")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
