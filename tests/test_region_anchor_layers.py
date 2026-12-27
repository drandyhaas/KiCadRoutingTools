#!/usr/bin/env python3
"""Region discovery counts an island of a pour as one to be joined only where something of the net stands on it.

With a net poured on several layers the signals cut the outer ones into many pieces. KiCad deletes a piece no pad, via or
track of the net touches; discovery took three kinds of them for pieces cut off from the net, and the repair laid tracks
up to 2 mm wide to them:

1. a bare island under a surface pad of the OTHER face: a pad anchors the fill of the layers it has copper on;
2. a bare island with the end of a track of the net 0.9 mm off, beyond a signal's track: near is not on;
3. an island a track of the net crosses between its ends, both of them on other islands: joined by it.

And what does stand on an island still counts:

4. a pad on the island's own layer; a track that ends nowhere else; a pad that is on no fill of its own layer, over a
   bare island of the other (the pad alone is left to be reached, the island is not joined).
5. From another layer an island with a pad is told as that layer's to join, and is no region there: a join seeded from the
   wrong layer lies on the wrong layer.
6. A connector's two pads at one place, one on each face, are two pieces of copper: the island round the one is not joined
   by the other's fill.

    python3 tests/test_region_anchor_layers.py
"""
import contextlib
import io
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from synth import make_net, make_pad, make_pcb, make_seg, make_via   # noqa: E402
from kicad_parser import BoardInfo, Zone                             # noqa: E402
from routing_config import GridRouteConfig                           # noqa: E402
from plane_region_connector import find_disconnected_zone_regions    # noqa: E402

GND, SIG = 1, 2
FAILS = []


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    if not ok:
        FAILS.append(what)


def box(x0, y0, x1, y1, layer, width=0.4):
    """A ring of a signal's tracks: what is poured inside is an island."""
    c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [make_seg(*c[k - 1], *c[k], layer=layer, net_id=SIG, width=width) for k in range(4)]


def regions(primary, segs=(), vias=(), pads=()):
    """(regions, kept islands told) of a 40 x 20 mm board poured with GND on both faces, two plated pads at the left"""
    j = [make_pad(GND, 5.0, y, ref=f'J{y:.0f}', net_name='GND', size_x=1.0, size_y=1.0, layers=('*.Cu',), drill=0.8,
                  pad_type='thru_hole') for y in (5.0, 15.0)]
    zones = [Zone(net_id=GND, net_name='GND', layer=l, polygon=[(0.5, 0.5), (39.5, 0.5), (39.5, 19.5), (0.5, 19.5)],
                  clearance=0.2, min_thickness=0.2) for l in ('F.Cu', 'B.Cu')]
    pcb = make_pcb(nets={GND: make_net(GND, 'GND'), SIG: make_net(SIG, 'S')}, pads_by_net={GND: j + list(pads)},
                   board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'],
                                        board_bounds=(0.0, 0.0, 40.0, 20.0)),
                   segments=list(segs), vias=list(vias), zones=zones)
    cfg = GridRouteConfig(grid_step=0.1, track_width=0.25, clearance=0.2, layers=['F.Cu', 'B.Cu'])
    with contextlib.redirect_stdout(io.StringIO()):
        got = find_disconnected_zone_regions(GND, primary, (0.5, 0.5, 39.5, 19.5), pcb, cfg, 0.2, 0.5, ['F.Cu', 'B.Cu'],
                                             {'F.Cu', 'B.Cu'}, False)
    global LAYERS
    LAYERS = find_disconnected_zone_regions._last_kept_unjoined[2]
    return len(got[0]), find_disconnected_zone_regions._last_kept_unjoined[0]


ring = box(20, 5, 28, 13, 'F.Cu')
back = make_pad(GND, 24.0, 9.0, ref='C1', net_name='GND', size_x=1.0, size_y=0.6, layers=('B.Cu',))
front = make_pad(GND, 24.0, 9.0, ref='C2', net_name='GND', size_x=1.0, size_y=0.6, layers=('F.Cu',))
print('1. a pad of the other face')
for primary in ('F.Cu', 'B.Cu'):
    expect(regions(primary, ring, pads=[back]) == (1, 0), f'{primary} first: one region, no island kept')
print('2. a track that ends beyond a signal track')
near = make_seg(28.5, 9.0, 34.0, 9.0, layer='F.Cu', net_id=GND)
for primary in ('F.Cu', 'B.Cu'):
    expect(regions(primary, ring + [near], vias=[make_via(34.0, 9.0, net_id=GND)]) == (1, 0), f'{primary} first: one region, no island kept')
print("3. a track across it")
way = make_seg(12.0, 9.0, 36.0, 9.0, layer='F.Cu', net_id=GND, width=0.3)
cut = [s for s in ring if s.start_y == s.end_y]          # (the two sides the track does not cross, and walls beyond)
cut += [make_seg(20, 5, 20, 8.4, layer='F.Cu', net_id=SIG, width=.4), make_seg(20, 9.6, 20, 13, layer='F.Cu', net_id=SIG, width=.4),
        make_seg(28, 5, 28, 8.4, layer='F.Cu', net_id=SIG, width=.4), make_seg(28, 9.6, 28, 13, layer='F.Cu', net_id=SIG, width=.4)]
for primary in ('F.Cu', 'B.Cu'):
    expect(regions(primary, cut + [way]) == (1, 0), f'{primary} first: one region')
print('4. what stands on it')
expect(regions('F.Cu', ring, pads=[front])[0] == 2, 'a pad of its own face: to be joined')
expect(regions('F.Cu', ring + [make_seg(23, 9, 25, 9, layer='F.Cu', net_id=GND)])[0] == 2, 'a track of its own that ends there: to be joined')
expect(regions('B.Cu', ring + [make_seg(23, 9, 25, 9, layer='F.Cu', net_id=GND)])[1] == 1, '...told as kept from the other layer')
expect(regions('F.Cu', ring, pads=[front], vias=[make_via(25.5, 11.0, net_id=GND)]) == (1, 0), 'a pad and a via: joined')
walled = box(23.2, 8.4, 24.8, 9.6, 'B.Cu', width=0.8)
expect(regions('F.Cu', ring + walled, pads=[back])[0] == 2, 'a pad on no fill of its own layer: the pad to be reached, the island bare')

print('5. from the other layer')
expect(regions('B.Cu', ring, pads=[front])[0] == 1 and LAYERS == ('F.Cu',), f"no region there, the pad's layer told ({LAYERS})")
expect(regions('B.Cu', ring)[0] == 1 and LAYERS == (), f'a bare island: no layer told ({LAYERS})')

print('6. a pad on each face at one place')
expect(regions('F.Cu', ring, pads=[front, back])[0] == 2, "the front pad's island is to be joined")
expect(regions('F.Cu', ring, pads=[front, back], vias=[make_via(24.2, 9.0, net_id=GND)])[0] == 1, 'with a via in them: joined')

print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED')
sys.exit(1 if FAILS else 0)
