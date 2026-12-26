#!/usr/bin/env python3
"""A track the run laid into a pad ends at the pad's centre, at the width it
arrives with (pad_entry.finish_ends), and a bare hole beside a pad no longer
necks the entry through a high-voltage clearance it has no part in.

Found on a USB-C connector (pads 0.6 x 1.45): a 0.5 mm rail stopped 5 um
outside its pad, joined by its round cap alone; another wiggled inside the pad
to a cell beside the centre; a third went in through a 0.2 mm neck, because
the connector's peg stood within the board's 3 mm high-voltage clearance.

    python3 tests/test_pad_entry_finish.py
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'rust_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from kicad_parser import BoardInfo, Net                            # noqa: E402
from routing_config import GridRouteConfig                         # noqa: E402
from check_connected import check_net_connectivity                 # noqa: E402
from pad_entry import finish_ends                                  # noqa: E402
from synth import make_pad, make_pcb, make_seg, make_via           # noqa: E402
import single_ended_routing as ser                                 # noqa: E402

fails = []
CX, CY = 10.005, 10.0            # the pad's centre, off the grid in x


def check(name, ok, detail=''):
    print(('PASS' if ok else 'FAIL') + f': {name}' + (f' -- {detail}' if detail else ''))
    if not ok:
        fails.append(name)


def board(segs, others=(), vias=(), pad=None):
    pads = {1: [pad or make_pad(1, CX, CY, size_x=1.45, size_y=0.6),
                make_pad(1, 16.0, 6.0, ref='U2', size_x=0.6, size_y=0.6)]}
    for p in others:
        pads.setdefault(p.net_id, []).append(p)
    return make_pcb(pads_by_net=pads, nets={1: Net(1, '/V'), 2: Net(2, '/A')},
                    segments=segs, vias=vias,
                    board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, board_bounds=(0, 0, 30, 30),
                                         copper_layers=['F.Cu', 'B.Cu']))


def cfg(**kw):
    c = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.15, grid_step=0.025)
    for k, v in kw.items():
        setattr(c, k, v)
    return c


def at_centre(b, w=None):
    return [s for s in b.segments if (w is None or abs(s.width - w) < 1e-9) and min(
        math.hypot(s.start_x - CX, s.start_y - CY), math.hypot(s.end_x - CX, s.end_y - CY)) < 1e-6]


def joined(b):
    return check_net_connectivity(1, b.segments, b.vias, b.pads_by_net[1], [])['connected']


def clean(b):
    return all(min(abs(s.end_x - s.start_x), abs(s.end_y - s.start_y),
                   abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y))) < 1.1e-3 for s in b.segments)


def far(x, y, w):
    """from (x, y) at 45 degrees and along to U2"""
    d = y - 6.0
    return [make_seg(x, y, x + d, 6.0, width=w), make_seg(x + d, 6.0, 16.0, 6.0, width=w)]


print("1. an end just outside the pad")
b = board([make_seg(10.735, 10.0, 10.885, 10.0, width=0.5)] + far(10.885, 10.0, 0.5))
_p, ends, _n, left = finish_ends(b, cfg(), {1})
check("goes to the centre at its width", ends == 1 and len(at_centre(b, 0.5)) == 1 and not left)
check("joined, in the eight directions", joined(b) and clean(b))

print("2. a wiggle inside the pad to a cell beside the centre")
b = board([make_seg(10.035, 9.975, 10.71, 9.975, width=0.5), make_seg(10.71, 9.975, 10.735, 10.0, width=0.5),
           make_seg(10.735, 10.0, 10.885, 10.0, width=0.5)] + far(10.885, 10.0, 0.5))
n0 = len(b.segments)
finish_ends(b, cfg(), {1})
check("one straight track in place of the wiggle", len(b.segments) == n0 - 1 and len(at_centre(b, 0.5)) == 1)
check("joined, in the eight directions", joined(b) and clean(b))

print("3. a track in beside the centre line: the corner behind slides")
b = board([make_seg(10.05, 9.975, 10.9, 9.975, width=0.2)] + far(10.9, 9.975, 0.2))
n0 = len(b.segments)
finish_ends(b, cfg(), {1})
check("the same tracks, none added", len(b.segments) == n0 and len(at_centre(b)) == 1)
check("joined, in the eight directions", joined(b) and clean(b))

b = board([make_seg(10.05, 9.975, 13.0, 9.975, width=0.2)], vias=[make_via(13.0, 9.975)])
finish_ends(b, cfg(), {1})
check("no corner to slide: straight to abreast of the centre, no crumb",
      len(b.segments) == 1 and abs(min(b.segments[0].start_x, b.segments[0].end_x) - CX) < 1e-6)
print("4. a needless neck")
NECK = [make_seg(CX, CY, 10.9, 10.0, width=0.2)] + far(10.9, 10.0, 0.5)
b = board(list(NECK))
_p, _e, necks, _l = finish_ends(b, cfg(), {1})
check("widened", necks == 1 and len(at_centre(b, 0.5)) == 1 and joined(b))

print("5. controls")
b = board(list(NECK), others=[make_pad(2, CX, CY + 0.5, ref='U3', size_x=1.45, size_y=0.3)])
_p, _e, necks, _l = finish_ends(b, cfg(), {1})
check("a neck a neighbour asks for stays", necks == 0 and len(at_centre(b, 0.2)) == 1)
b = board([make_seg(10.735, 10.0, 10.885, 10.0, width=0.5)] + far(10.885, 10.0, 0.5))
old = list(b.segments)
finish_ends(b, cfg(), {1}, skip=lambda s: True)
check("held copper stays", b.segments == old)
small = make_pad(1, CX, CY, size_x=1.45, size_y=0.25)
b = board([make_seg(10.735, 10.0, 10.885, 10.0, width=0.5)] + far(10.885, 10.0, 0.5), pad=small)
old = list(b.segments)
finish_ends(b, cfg(), {1})
check("a pad narrower than the track is left alone", b.segments == old)
b = board([make_seg(10.4, 9.95, 10.885, 9.95, width=0.2), make_seg(10.4, 9.95, 10.4, 12.0, width=0.2)]
          + far(10.885, 9.95, 0.2), vias=[make_via(10.4, 12.0)])
old = list(b.segments)
finish_ends(b, cfg(), {1})
check("a track that passes through stays", b.segments == old)
b = board([make_seg(10.3, 9.95, 10.9, 9.95, width=0.2), make_seg(10.6, 9.95, 10.6, 12.0, width=0.2, layer='F.Cu')]
          + far(10.9, 9.95, 0.2), vias=[make_via(10.6, 12.0)])
was = check_net_connectivity(1, b.segments, b.vias, b.pads_by_net[1], [])
finish_ends(b, cfg(), {1})
now = check_net_connectivity(1, b.segments, b.vias, b.pads_by_net[1], [])
check("a branch off the entry stays joined", now['num_components'] <= was['num_components'])

b = board([make_seg(CX, CY, 10.9, 10.0, width=0.5), make_seg(10.4, 10.0, 10.4, 12.0, width=0.5)]
          + far(10.9, 10.0, 0.5), vias=[make_via(10.4, 12.0)])
old = list(b.segments)
finish_ends(b, cfg(), {1})
check("a branch that ends on another track of the pad gets no piece of its own", b.segments == old)

print("6. what the rest of the run would undo")
# (a tall pad entered at its foot at 45 degrees: the first way to the centre is a leg inside the pad, which
# collapse_strict_redundant removes and check_weird reports)
from check_weird import blocking_findings, check_weird             # noqa: E402
tall = make_pad(1, CX, CY, size_x=0.6, size_y=1.95)
removable = lambda b: [f for f in blocking_findings(check_weird(b)[0]) if f['category'] == 'removable-segment']  # noqa: E731
foot = lambda: [make_seg(10.105, 9.31, 13.415, 6.0, width=0.25), make_seg(13.415, 6.0, 16.0, 6.0, width=0.25)]                               # noqa: E731
b = board(foot(), pad=tall)
finish_ends(b, cfg(), {1})
check("the bend to the centre stands outside the pad, no piece within it",
      len(at_centre(b)) == 1 and not removable(b) and joined(b), str(removable(b))[:200])
again = finish_ends(b, cfg(), {1})[0]
check("asked again, nothing moves", not again)

# (the corner behind the entry stands on a third track: it is a tap, on the route's grid)
trunk = make_seg(8.0, 7.025, 14.0, 13.025, width=0.2)
b = board([make_seg(10.05, 9.975, 10.95, 9.975, width=0.2), make_seg(10.95, 9.975, 11.35, 10.375, width=0.2), trunk])
finish_ends(b, cfg(), {1})
check("a corner on a third track does not slide along it", any(
    math.hypot(x - 10.95, y - 9.975) < 1e-6 for s in b.segments if s is not trunk
    for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))))

# (a short track from a via: slid, its corner would stand in the via's barrel, and the track left be removable)
b = board([make_seg(9.144, 9.38, 9.444, 9.38, width=0.3), make_seg(9.444, 9.38, 10.044, 9.98, width=0.3),
           make_seg(9.144, 9.38, 9.144, 6.0, width=0.3, layer='B.Cu'), make_seg(9.144, 6.0, 16.0, 6.0, width=0.3)],
          vias=[make_via(9.144, 9.38, size=0.5), make_via(9.144, 6.0, size=0.5)],
          pad=make_pad(1, CX, CY, size_x=1.016, size_y=1.016))
check("(nothing removable to begin with)", not removable(b), str(removable(b))[:200])
finish_ends(b, cfg(), {1})
check("no corner slid into a via", not removable(b) and joined(b), str(removable(b))[:200])

print("7. a bare hole 1.1 mm off, a 3 mm rule elsewhere on the board")
peg = make_pad(0, 8.55, 9.56, ref='J1', num='', size_x=0.65, size_y=0.65, drill=0.65,
               pad_type='np_thru_hole', layers=('*.Cu',))
entry = make_seg(CX, CY, 11.0, 10.0, width=0.5)
hv = cfg(net_clearances={2: 3.0})
b = board([entry], others=[peg])
check("the exact check admits the full width", ser._neck_zone_exact_fits(entry, b, 1, hv))
near = make_pad(0, 9.3, 9.45, ref='J1', num='', size_x=0.65, size_y=0.65, drill=0.65,
                pad_type='np_thru_hole', layers=('*.Cu',))
check("a hole within its own reach still stands it aside",
      not ser._neck_zone_exact_fits(entry, board([entry], others=[near]), 1, hv))

print('\n' + (f"FAILED: {', '.join(fails)}" if fails else 'All passed'))
sys.exit(1 if fails else 0)
