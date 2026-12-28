#!/usr/bin/env python3
"""A change of width is tapered only where it can be seen.

  python3 tests/test_width_tapers.py

Where a track goes from its own width to its neck's, the wide end is drawn in steps. Half a millimetre of that does nothing for a signal
and saves a supply no resistance: it is for the eye. A track of 0.1 mm with a neck of 0.0889 had five pieces for a change of 0.01 mm, on
a short track as little as 0.002 mm long.

1. a long track goes from 0.3 to 0.15 mm in four steps, as ever;
2. a change by up to a fifth, what a fab may miss a track's width by, is drawn as one;
3. a short track has fewer steps, none shorter than a quarter of the taper; one too short for a step has none.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'rust_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

import single_ended_routing as ser                                 # noqa: E402
from obstacle_map import GridObstacleMap                           # noqa: E402
from routing_config import GridCoord, GridRouteConfig              # noqa: E402
from synth import make_seg                                         # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def ends(wide, narrow, mm):
    """a track of WIDE mm that goes on for MM after its neck of NARROW: [(width, mm)] of its pieces, from the neck on"""
    cfg = GridRouteConfig(layers=['F.Cu'], track_width=narrow, clearance=0.1, grid_step=0.05)
    cfg.power_net_widths = {1: wide}
    laid = [make_seg(0.0, 0.0, 3.0, 0.0, width=narrow), make_seg(3.0, 0.0, 3.0 + mm, 0.0, width=wide)]
    got = ser._assign_wide_route_widths(laid, cfg, 1, GridObstacleMap(1), GridCoord(0.05), ['F.Cu'], 0.0, True, None, neck_start=False)
    assert got[0].width == narrow and abs(got[-1].end_x - 3.0 - mm) < 1e-9, 'BROKEN TEST: not the track that was laid'
    out = []
    for s in got[1:]:
        w, more = round(s.width, 4), s.end_x - s.start_x
        if out and out[-1][0] == w:
            out[-1][1] += more
        else:
            out.append([w, more])
    return [(w, round(length, 4)) for w, length in out]


for what, args, want in (
        ('1. from 0.3 to 0.15 mm in four steps', (0.3, 0.15, 5.0), [(0.18, 0.125), (0.21, 0.125), (0.24, 0.125), (0.27, 0.125), (0.3, 4.5)]),
        ('2. from 0.1 to 0.0889 mm in one', (0.1, 0.0889, 5.0), [(0.1, 5.0)]),
        ('2. by a fifth in one', (0.25, 0.2, 5.0), [(0.25, 5.0)]),
        ('2. by more than a fifth in steps', (0.25, 0.19, 5.0), [(0.202, 0.125), (0.214, 0.125), (0.226, 0.125), (0.238, 0.125), (0.25, 4.5)]),
        ('3. 0.9 mm of track: two steps', (0.3, 0.15, 0.9), [(0.2, 0.125), (0.25, 0.125), (0.3, 0.65)]),
        ('3. 0.3 mm of track: none', (0.3, 0.15, 0.3), [(0.3, 0.3)])):
    found = ends(*args)
    check(what, found == want, found)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
