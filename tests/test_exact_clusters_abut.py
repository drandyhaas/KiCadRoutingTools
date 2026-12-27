#!/usr/bin/env python3
"""The links read off KiCad's own fill: which pieces of a net's pour are one, and which ask for nothing.

Two pours of one net side by side on a layer end on each other's edge, and KiCad joins them; read as two clusters they
made a link between two points at one place, and where the net had one true link besides, each of those got a strap.
A piece of fill with no pad, via or track on it was a link too, which KiCad does not ask for.

1. abutting_islands: an edge shared in part, a corner on an edge, a piece inside a notch; not a gap of 5 um, not another
   layer.
2. exact_unconnected, the fill handed in: abutting pieces with a via on each are no link; a piece apart with a via is;
   a bare piece apart is not.

    python3 tests/test_exact_clusters_abut.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from synth import make_net, make_pcb, make_via                      # noqa: E402
from kicad_parser import BoardInfo                                  # noqa: E402
from kicad_exact_fill import abutting_islands, exact_unconnected    # noqa: E402

FAILS = []


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    if not ok:
        FAILS.append(what)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


print('1. what touches')
big = rect(0, 0, 10, 10)
expect(abutting_islands([('F.Cu', big), ('F.Cu', rect(10, 3, 14, 6))]) == [(0, 1)], 'an edge shared in part')
expect(abutting_islands([('F.Cu', rect(10, 3, 14, 6)), ('F.Cu', big)]) == [(0, 1)], '...the other way round')
expect(abutting_islands([('F.Cu', big), ('F.Cu', [(10, 5), (12, 4), (12, 6)])]) == [(0, 1)], 'a corner on an edge')
notch = [(0, 0), (10, 0), (10, 10), (6, 10), (6, 5), (4, 5), (4, 10), (0, 10)]
expect(abutting_islands([('F.Cu', notch), ('F.Cu', rect(4, 5, 6, 9))]) == [(0, 1)], 'a piece in a notch')
expect(abutting_islands([('F.Cu', big), ('F.Cu', rect(10.005, 3, 14, 6))]) == [], 'not 5 um apart')
expect(abutting_islands([('F.Cu', notch), ('F.Cu', rect(4.4, 5.4, 5.6, 9))]) == [], 'not a piece in a notch, clear of it')
expect(abutting_islands([('F.Cu', big), ('B.Cu', rect(10, 3, 14, 6))]) == [], 'not on another layer')

print('2. what is a link')


def links(pieces, vias):
    pcb = make_pcb(nets={1: make_net(1, 'GND')}, vias=[make_via(x, y, net_id=1) for x, y in vias],
                   board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'],
                                        board_bounds=(0, 0, 40, 20)))
    pcb.exact_fill_provider = lambda: {('GND', 'F.Cu'): pieces}
    return exact_unconnected('', ['GND'], pcb_data=pcb)


expect(links([big, rect(10, 3, 14, 6)], [(5, 5), (12, 4)]) == [], 'two that touch, a via on each: none')
got = links([big, rect(12, 3, 16, 6)], [(5, 5), (14, 4)])
expect(len(got) == 1 and got[0][0] == 'GND', f'two apart, a via on each: one ({got})')
expect(links([big, rect(12, 3, 16, 6)], [(5, 5)]) == [], 'a bare piece apart: none')

print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED')
sys.exit(1 if FAILS else 0)
