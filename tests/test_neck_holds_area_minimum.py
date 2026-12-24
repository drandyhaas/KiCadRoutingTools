#!/usr/bin/env python3
"""A neck holds the track_width MINIMUM of the rule area the track is in.

A `.kicad_dru` track_width rule scoped by a rule area or a part's courtyard
has a place, so no question about a net and a layer finds it: the pass that
draws a route's tracks at the area's minimum (`area_clearance.raise_tracks`)
runs just before the necks, and the necks asked only the net's own rule and
the fab floor. A terminal leg beside another net's copper was necked below
the minimum it had just been drawn at: a `track_width` violation, and the
chain laid that leg of a coupled pair again on its own for it.

At the minimum such a leg stands too near, so a floor alone would trade one
violation for the other. What brings it near is the grid point the leg starts
over, a few um off the exact end of the net's escape: where the neck may not
clear it, the leg runs from the exact end straight to its next point, if that
clears.

The field: an escape of net P ends at (5.0, 4.994), 6 um below the grid; its
partner N's ends at (5.0, 5.394), 0.4 mm off centre to centre: 0.2 mm wide
tracks at a 0.2 mm clearance, exactly at the rule. The leg goes on to the
left, over the grid point (5.0, 5.0), 0.194 mm from N.

  1. no area, and one without a minimum there: as before, necked over the
     grid point to keep the clearance;
  2. in an area with a 0.2 mm minimum: no piece narrower, the grid point left
     out, the leg clear of N as KiCad grades it -- from either end of a leg;
  3. where the straight leg does not clear either, the leg keeps its grid
     point and its minimum: a graze for the report, no narrower track;
  4. the two necks themselves, at a terminal and against a pair's partner:
     down to the minimum in the area, below it beside the area, on another
     layer and in an area that sets none; what a pair's neck cannot clear
     is handed back as hard.

    python3 tests/test_neck_holds_area_minimum.py
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from shapely.geometry import box  # noqa: E402

from area_clearance import AreaClearance, Region  # noqa: E402
from diff_pair_routing import _neck_pair_partner_grazes  # noqa: E402
from geometry_utils import segment_to_segment_distance  # noqa: E402
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment  # noqa: E402
from net_queries import kicad_grades_shortfall  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402
from single_ended_routing import _neck_terminal_grazes, _path_to_segments_vias  # noqa: E402

W = CLR = 0.2
P, N, X = 1, 2, 3
TIP, PARTNER = (5.0, 4.994), (5.0, 5.394)
OVER, AWAY = (0.0, 0.0, 20.0, 20.0), (30.0, 30.0, 40.0, 40.0)
LEG = [(50, 50), (49, 50), (48, 50), (47, 51), (46, 52)]
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def region(bounds, min_width=None, layers=('F.Cu',)):
    """a region as the reader derives one, with a track_width minimum where given"""
    r = Region('rule', 'ROOM', None if min_width else CLR, box(*bounds), frozenset(layers), 0.6)
    if min_width is not None:
        r.min_width, r.width_ring = min_width, True
    return r


def config(*regions):
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=W, clearance=CLR, grid_step=0.1)
    if regions:
        cfg.area_clearance = AreaClearance(list(regions), ['F.Cu', 'B.Cu'])
    return cfg


def seg(x0, y0, x1, y1, net, w=W, layer='F.Cu'):
    return Segment(x0, y0, x1, y1, w, layer, net)


def board(*more):
    """the two escapes, a pad at the far end of each, and what else is given"""
    def pad(ref, x, y, net):
        return Pad(ref, '1', x, y, 0.0, 0.0, 0.3, 0.3, 'circle', ['F.Cu'], net, f'/{net}', pad_type='smd')
    segs = [seg(6.3, TIP[1], *TIP, P), seg(5.6, 5.994, *PARTNER, N), *more]
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-20.0, -20.0, 60.0, 60.0))
    return PCBData(board_info=bi, nets={i: Net(i, f'/{i}') for i in (P, N, X)}, footprints={}, vias=[], segments=segs,
                   pads_by_net={P: [pad('U1', 6.3, TIP[1], P)], N: [pad('U2', 5.6, 5.994, N)]})


def leg(pcb, cfg, back=False):
    """the pieces of the leg from the escape's tip to (4.6, 5.2); `back`: drawn the other way round"""
    pts, a, b = [(x, y, 0) for x, y in LEG], (*TIP, 'F.Cu'), (4.6, 5.2, 'F.Cu')
    if back:
        pts, a, b = pts[::-1], b, a
    return _path_to_segments_vias(pts, GridCoord(0.1), ['F.Cu', 'B.Cu'], P, cfg, a, b, pcb_data=pcb)[0]


def short_of(pieces, others):
    """how far the nearest two come inside the clearance, edge to edge"""
    return max(CLR - (segment_to_segment_distance(s.start_x, s.start_y, s.end_x, s.end_y, o.start_x, o.start_y, o.end_x, o.end_y)
                      - s.width / 2 - o.width / 2) for s in pieces for o in others)


def ends(pieces):
    return {(round(x, 3), round(y, 3)) for s in pieces for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))}


def main():
    least = lambda ps: min(s.width for s in ps)       # noqa: E731
    pcb = board()
    other = [s for s in pcb.segments if s.net_id == N]

    print('1. no minimum there')
    for what, cfg in (('no area', config()), ('an area elsewhere', config(region(AWAY, 0.2))),
                      ('one on another layer', config(region(OVER, 0.2, ('B.Cu',)))), ('one that sets none', config(region(OVER)))):
        got = leg(pcb, cfg)
        ok(0.18 < least(got) < 0.19 and (5.0, 5.0) in ends(got) and not kicad_grades_shortfall(short_of(got, other)),
           f"{what}: the leg over its grid point, necked clear of the other net ({least(got):g})")

    print('2. in an area with a minimum')
    for back in (False, True):
        got = leg(pcb, config(region(OVER, 0.2)), back)
        ok(least(got) >= 0.2 - 1e-9 and (5.0, 5.0) not in ends(got) and TIP in ends(got) and (4.6, 5.2) in ends(got)
           and not kicad_grades_shortfall(short_of(got, other)),
           f"{'...and drawn to its end there' if back else 'from the exact end'}: no piece narrower ({least(got):g}), the grid point left out, "
           f"{short_of(got, other) * 1000:.2f} um inside the clearance")
        ok(all(math.dist((a.end_x, a.end_y), (b.start_x, b.start_y)) < 1e-6 for a, b in zip(got, got[1:])), 'and the leg is one line')

    print('3. where the straight leg does not clear')
    # (another track below: 0.398 mm off the straight leg at its middle, 0.401 off the one over the grid point)
    tight = board(seg(4.9, 4.599, 4.86, 4.599, X))
    got = leg(tight, config(region(OVER, 0.2)))
    ok(least(got) >= 0.2 - 1e-9 and (5.0, 5.0) in ends(got), f"the leg keeps its grid point and its minimum ({least(got):g})")

    print('4. the necks')
    term = lambda: seg(5.0, 5.0, 4.8, 5.0, P)           # noqa: E731
    for what, cfg, low in (('in the area', config(region(OVER, 0.2)), 0.2), ('beside it', config(region(AWAY, 0.2)), 0.0),
                           ('on another layer', config(region(OVER, 0.2, ('B.Cu',))), 0.0), ('one that sets none', config(region(OVER)), 0.0),
                           ('a smaller minimum', config(region(OVER, 0.19)), 0.19)):
        s = [term()]
        _neck_terminal_grazes(s, [(5.0, 5.0)], pcb, P, cfg)
        ok(least(s) >= low - 1e-9 and (least(s) < 0.2 - 1e-9) == (low < 0.2), f"at a terminal, {what}: {least(s):g}")
        p, n = [term()], [seg(5.6, 5.994, *PARTNER, N)]
        _n, hard = _neck_pair_partner_grazes(p, n, cfg, pcb)
        # (at a smaller minimum both give a little, and that clears)
        ok(least(p + n) >= low - 1e-9 and bool(hard) == (low == 0.2), f"against the partner, {what}: {least(p + n):g}, hard {len(hard)}")
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
