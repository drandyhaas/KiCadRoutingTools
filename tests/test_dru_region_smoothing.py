#!/usr/bin/env python3
"""Octolinear smoothing checks a shortcut at the width a rule region draws
it at (#536 over #1843: a `.kicad_dru` track_width rule scoped by a rule
area or by a part's courtyard whose minimum is above the run's width).

A track of the run is drawn at the region's minimum inside it, by the pass
that runs once the cleanup has (`raised_run_copper`). Smoothing replaced a
staircase with a shortcut checked at the run's width, so a shortcut that
just cleared its neighbours stood closer than the clearance once it was
drawn at the minimum.

Fixture: one net runs an L between its two pads; the only shortcut is the
45-degree diagonal, which passes 0.27 mm from another net's pad, edge to
edge, at the run's 0.15 mm width -- and overlaps it at a 0.75 mm minimum.

  1. with no region, with a region elsewhere and with one on another layer
     the shortcut is taken;
  2. in a region whose track_width minimum widens it into the pad's
     clearance the routed copper stays; with the pad out of the way the
     shortcut is taken there too;
  3. a region's clearance holds a shortcut as it did;
  4. the sizes themselves: the width raised where the track meets the
     region's split zone, the clearance by half of that gain; as given
     beside it, away from it, on another layer and at a width already above
     the minimum.

    python3 tests/test_dru_region_smoothing.py
"""
import contextlib
import io
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from shapely.geometry import box  # noqa: E402

from area_clearance import AreaClearance, Region  # noqa: E402
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment  # noqa: E402
from pcb_modification import smooth_octolinear_chains  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

CLR, W = 0.1, 0.15
WIDE = W + 0.6              # a minimum at which the diagonal overlaps the pad
L_PATH = ((10.0, 10.0), (10.0, 16.0), (16.0, 16.0))
NEAR = (13.35, 12.65)       # a 0.3 mm pad here stands 0.27 mm from the diagonal, edge to edge
FAR = (13.0, 10.0)          # ...and here 2 mm or more from either path
OVER, AWAY = (5.0, 5.0, 25.0, 25.0), (40.0, 40.0, 45.0, 45.0)
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def _region(bounds, value=None, min_width=None, layers=('F.Cu',)):
    """a region as the reader derives one -- its ring, and a track_width minimum where given (None where this
    tree's regions carry no minimum); the reader gives it its split zone"""
    r = Region('rule', 'ROOM', value, box(*bounds), frozenset(layers), 0.6)
    if min_width is not None:
        try:
            r.min_width = min_width
            r.width_ring = value is None
        except AttributeError:
            return None
    return r


def _config(regions=()):
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=W, clearance=CLR)
    if regions:
        cfg.area_clearance = AreaClearance(list(regions), ['F.Cu', 'B.Cu'])
    return cfg


def _board(other_at):
    segs = [Segment(a[0], a[1], b[0], b[1], W, 'F.Cu', 1) for a, b in zip(L_PATH, L_PATH[1:])]

    def pad(ref, x, y, net_id, name, size):
        return Pad(ref, '1', x, y, 0.0, 0.0, size, size, 'circle', ['F.Cu'], net_id, name, pad_type='smd')
    pads = {1: [pad('P1', *L_PATH[0], 1, '/A', 0.5), pad('P2', *L_PATH[-1], 1, '/A', 0.5)],
            2: [pad('P3', *other_at, 2, '/B', 0.3)]}
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'],
                   board_bounds=(0.0, 0.0, 50.0, 50.0))
    return PCBData(board_info=bi, nets={1: Net(1, '/A'), 2: Net(2, '/B')}, footprints={}, vias=[],
                   segments=segs, pads_by_net=pads)


def _smooth(pcb, cfg):
    """True when the shortcut was taken"""
    with contextlib.redirect_stdout(io.StringIO()):
        smooth_octolinear_chains([], pcb, clearance=CLR, config=cfg)
    return any(abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y)) < 1e-6
               and math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > 1.0 for s in pcb.segments)


def main():
    print('1. no region there')
    ok(_smooth(_board(NEAR), _config()), 'with no region the shortcut is taken, 0.27 mm from the other pad')
    wide = _region(OVER, min_width=WIDE)
    ok(wide is not None, 'a region carries a track_width minimum a track is drawn at inside it')
    if wide is None:
        return 1
    ok(_smooth(_board(NEAR), _config([_region(AWAY, min_width=WIDE)])), 'and with a region elsewhere')
    ok(_smooth(_board(NEAR), _config([_region(OVER, min_width=WIDE, layers=('B.Cu',))])),
       'and with one on another layer')

    print('2. a region that draws the shortcut wider')
    pcb = _board(NEAR)
    before = [(s.start_x, s.start_y, s.end_x, s.end_y) for s in pcb.segments]
    took = _smooth(pcb, _config([wide]))
    ok(not took and [(s.start_x, s.start_y, s.end_x, s.end_y) for s in pcb.segments] == before,
       f'the routed copper stays: at the {WIDE:g} mm minimum the shortcut would overlap the pad' if not took else
       f'the routed copper stays -- got the shortcut, which is drawn {WIDE:g} mm wide there and overlaps the pad')
    ok(_smooth(_board(FAR), _config([_region(OVER, min_width=WIDE)])), 'with the pad out of the way it is taken')

    print("3. a region's clearance")
    ok(not _smooth(_board(NEAR), _config([_region(OVER, value=0.4)])),
       'a shortcut 0.27 mm from the pad is refused in a region of 0.4 mm clearance')
    ok(_smooth(_board(FAR), _config([_region(OVER, value=0.4)])), 'and taken with the pad out of the way')

    print('4. the sizes a shortcut is checked at')
    sizes = getattr(AreaClearance, 'drawn_sizes', None)
    ok(sizes is not None, 'the region reader says what a shortcut is drawn at')
    if sizes is not None:
        area = AreaClearance([_region((10.0, 10.0, 20.0, 20.0), min_width=0.2)], ['F.Cu', 'B.Cu'])
        c, w = area.drawn_sizes(12.0, 12.0, 14.0, 12.0, 'F.Cu', CLR, W)
        ok(abs(w - 0.2) < 1e-9 and abs(c - (CLR + (0.2 - W) / 2.0)) < 1e-9,
           f'in the region: the width {w:g}, the clearance {c:g} (half of what a neighbour gains at the minimum)')
        c, w = area.drawn_sizes(8.0, 10.05, 12.0, 10.05, 'F.Cu', CLR, W)
        ok(abs(w - 0.2) < 1e-9, f'crossing its edge: {w:g}')
        ok(area.drawn_sizes(8.0, 9.5, 12.0, 9.5, 'F.Cu', CLR, W) == (CLR, W), 'beside it: as given')
        ok(area.drawn_sizes(2.0, 2.0, 4.0, 2.0, 'F.Cu', CLR, W) == (CLR, W), 'away from it: as given')
        ok(area.drawn_sizes(12.0, 12.0, 14.0, 12.0, 'B.Cu', CLR, W) == (CLR, W), 'on another layer: as given')
        ok(area.drawn_sizes(12.0, 12.0, 14.0, 12.0, 'F.Cu', CLR, 0.3) == (CLR, 0.3),
           'at a width above the minimum: as given')
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
