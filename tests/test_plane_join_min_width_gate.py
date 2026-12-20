#!/usr/bin/env python3
"""A plane region-join strap at its MINIMUM width is measured before it is kept.

  python3 tests/test_plane_join_min_width_gate.py

The join search clears its source and target seed cells of every obstacle
(clone_fresh / add_source_target_cell), so its last step may enter a seed that
stands inside another net's keep-out. A region's seeds are points of its fill,
and fill stands nearer a foreign track than the centre of a strap may: by half
the strap's width where the zone's clearance is the track's. The obstacle map
keeps every OTHER cell of the route clear, and on that ground the
minimum-width route was kept unmeasured -- `wide_route_clear` was asked only
of the wider upgrades.

The geometry is one measured on a 4-layer board's recorded chain: a 0.2 mm
ground strap whose last leg ends on a fill seed 0.23 mm from the centre line of
a 0.1524 mm signal track the same plane pass had re-laid, copper to copper
0.054 mm at a 0.127 mm clearance. The step shipped it; check_drc and KiCad both
report it.

1. THE DEFECT: the region's only seed is that one. Before, the join was routed
   to it and returned -- its last leg 0.054 mm from the track. Now there is no
   route (the join is reported unjoined), and nothing under clearance.
2. ANOTHER ANCHOR SERVES: the region has a second seed clear of the track,
   further from the other region than the first. Before, the route still ended
   on the nearer, illegal one. Now it ends on the clear one, every leg of it at
   the clearance or more.
3. THE WITNESS: with no track there, the route ends on the nearer seed, as it
   always did.
4. NO BOARD, NO VETO: a caller that gives no board cannot be measured, and is
   routed as before.
5. ONLY THE END LEGS ARE MEASURED: a route whose two end legs are clear is kept
   exactly as it was, though a measurement of the whole route would refuse it
   mid-span. (The map holds every cell but a seed out of a keep-out; here the
   board given for the measurement carries a track across the route's middle
   that the map was built without -- the only way to make the whole-route
   predicate say no where the gate must not ask.)
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo, Net, PCBData, Segment  # noqa: E402

FAILS = []
LAYER = 'F.Cu'
GND, SIG = 4, 34
CLR, JOIN_W, SIG_W = 0.127, 0.2, 0.1524
# (the measured geometry: the signal track, the seed in its keep-out, the other region's anchor)
TRACK = ((71.7, 93.425), (71.0, 94.125))
SEED_BAD = (71.2, 93.6)
SEED_OK = (70.6, 92.9)
FAR = (69.0, 97.0)


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def cfg():
    from routing_config import GridRouteConfig
    return GridRouteConfig(clearance=CLR, track_width=SIG_W, via_size=0.508, via_drill=0.254, grid_step=0.1,
                           layers=[LAYER, 'B.Cu'])


def board(with_track=True):
    segs = [Segment(start_x=TRACK[0][0], start_y=TRACK[0][1], end_x=TRACK[1][0], end_y=TRACK[1][1], width=SIG_W,
                    layer=LAYER, net_id=SIG)] if with_track else []
    return PCBData(board_info=BoardInfo(layers={0: LAYER, 31: 'B.Cu'}, copper_layers=[LAYER, 'B.Cu'],
                                        board_bounds=(60.0, 85.0, 80.0, 105.0), stackup=[]),
                   nets={GND: Net(net_id=GND, name='GND'), SIG: Net(net_id=SIG, name='SIG')},
                   footprints={}, vias=[], segments=segs, pads_by_net={})


def join(pcb, seeds, with_board=True, measure_on=None):
    """the join routed from FAR to the region of `seeds`, on the map the plane pass builds: (route points or None,
    width)"""
    import plane_region_connector as prc
    from routing_config import GridCoord
    c = cfg()
    layers = [LAYER, 'B.Cu']
    obstacles, _lm = prc.build_base_obstacles(exclude_net_ids={GND}, routing_layers=layers, pcb_data=pcb, config=c,
                                              track_width=JOIN_W, track_via_clearance=CLR, hole_to_hole_clearance=0.2)
    res, w, _open, _ex = prc._try_route_between_regions(
        [FAR], list(seeds), base_obstacles=obstacles, plane_layer_idx=0, routing_layers=layers, config=c, net_vias=[],
        max_track_width=JOIN_W, min_track_width=JOIN_W, max_iterations=200000, coord=GridCoord(c.grid_step),
        bounds=(60.0, 85.0, 80.0, 105.0), pcb_data=(measure_on or pcb) if with_board else None,
        net_id=GND if with_board else None,
        # (each region's material is its seeds: the open-space fallback may seed no bare board)
        open_ok_i=lambda x, y: math.dist((x, y), FAR) < 0.05,
        open_ok_j=lambda x, y: any(math.dist((x, y), s_) < 0.05 for s_ in seeds))
    return (res[0] if res else None), w


def gap(points, w):
    """the least copper-to-copper distance from the route's legs (at width w) to the signal track"""
    from geometry_utils import segment_to_segment_distance
    best = 9e9
    for a, b in zip(points, points[1:]):
        if a[2] != b[2] or a[2] != LAYER:
            continue
        d = segment_to_segment_distance(a[0], a[1], b[0], b[1], TRACK[0][0], TRACK[0][1], TRACK[1][0], TRACK[1][1])
        best = min(best, d - w / 2 - SIG_W / 2)
    return best


def ends_on(points, seed):
    return any(abs(p[0] - seed[0]) < 1e-6 and abs(p[1] - seed[1]) < 1e-6 for p in (points[0], points[-1]))


def main():
    import plane_region_connector as prc
    from routing_config import GridCoord
    c = cfg()
    pcb = board()
    # ---- the fixture is the defect's: the seed is fill-legal and blocked for the strap's centre
    d_centre = abs(SEED_BAD[0] + SEED_BAD[1] - (TRACK[0][0] + TRACK[0][1])) / math.sqrt(2)
    ok('the seed stands past the fill\'s reach from the track and inside the strap\'s (fill-legal, no strap\'s centre)',
       SIG_W / 2 + CLR < d_centre < SIG_W / 2 + CLR + JOIN_W / 2, f'{d_centre:.3f} mm off the centre line')
    obstacles, _lm = prc.build_base_obstacles(exclude_net_ids={GND}, routing_layers=[LAYER, 'B.Cu'], pcb_data=pcb,
                                              config=c, track_width=JOIN_W, track_via_clearance=CLR,
                                              hole_to_hole_clearance=0.2)
    coord = GridCoord(c.grid_step)
    ok('the plane pass\'s own map blocks that seed\'s cell, and not the clear seed\'s',
       obstacles.is_blocked(*coord.to_grid(*SEED_BAD), 0) and not obstacles.is_blocked(*coord.to_grid(*SEED_OK), 0))
    ok('the illegal seed is the nearer of the two', math.dist(FAR, SEED_BAD) < math.dist(FAR, SEED_OK))

    print('1. the region\'s only seed stands in the track\'s keep-out')
    pts, w = join(pcb, [SEED_BAD])
    g = gap(pts, w) if pts else None
    ok('no strap is kept under clearance to the track (no route: the join is unjoined)',
       pts is None, f'a route was kept, its copper {g:.3f} mm from the track at a {CLR} mm clearance' if pts else '')

    print('2. another anchor of the region serves')
    pts, w = join(pcb, [SEED_BAD, SEED_OK])
    ok('a route is found', pts is not None)
    if pts:
        g = gap(pts, w)
        ok(f'every leg of it keeps the clearance ({CLR} mm) from the track', g >= CLR - 1e-6, f'{g:.3f} mm')
        ok('it ends on the clear seed', ends_on(pts, SEED_OK) and not ends_on(pts, SEED_BAD), (pts[0], pts[-1]))
        ok('it is measured clear by the predicate the gate asks', prc.wide_route_clear(pts, w, pcb, GND, c))

    print('3. the witness: no track')
    pts, w = join(board(with_track=False), [SEED_BAD, SEED_OK])
    ok('the route ends on the nearer seed, as before', pts is not None and ends_on(pts, SEED_BAD),
       None if pts is None else (pts[0], pts[-1]))

    print('4. no board, no veto')
    pts, w = join(pcb, [SEED_BAD], with_board=False)
    ok('a caller that gives no board is routed as before', pts is not None and ends_on(pts, SEED_BAD))
    print('5. only the end legs are measured')
    clear_pcb = board(with_track=False)
    ref, w_ref = join(clear_pcb, [SEED_BAD, SEED_OK])
    mid = ref[len(ref) // 2]
    across = board(with_track=False)
    across.segments.append(Segment(start_x=mid[0] - 0.5, start_y=mid[1] - 0.5, end_x=mid[0] + 0.5, end_y=mid[1] + 0.5,
                                   width=SIG_W, layer=LAYER, net_id=SIG))
    ok('the fixture: the whole route fails the predicate mid-span, and its two end legs pass it',
       not prc.wide_route_clear(ref, w_ref, across, GND, c) and prc.wide_route_clear(ref[:2], w_ref, across, GND, c)
       and prc.wide_route_clear(ref[-2:], w_ref, across, GND, c))
    pts, w = join(clear_pcb, [SEED_BAD, SEED_OK], measure_on=across)
    ok('the route is kept, point for point the one routed with nothing to measure against', pts == ref and w == w_ref,
       None if pts is None else (len(pts), len(ref)))
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
