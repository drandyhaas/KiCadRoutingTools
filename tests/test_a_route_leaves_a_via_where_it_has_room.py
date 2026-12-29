#!/usr/bin/env python3
"""A ROUTE LEAVES A VIA WHERE A TRACK HAS ROOM BESIDE ITS MIDDLE (single_ended_routing._off_near_middles).

  python3 tests/test_a_route_leaves_a_via_where_it_has_room.py

A via gives a route every layer to begin or to end on, and the bit of track from its middle to the grid is on no map. A pad of
net P is led to a given via that stands so near a pad of net N on the back that a track at its very middle comes inside the
clearance there, however narrow; P goes on to a pad on the back, straight across. The route laid that bit. Asked of the search
itself, as the pair step does that lays a pair's line alone (route.py mends such a bit in its later passes).

1. A point of the via's ring has room on the back: the route begins there, on the back as before, no via more and no track inside.
2. The same at the other end: a route between two such vias.
3. A net of three pads: its first way and its branch.
4. The ring holds one point of the grid (0.2 mm), with no room on the back; the front is clear: the back is no start.
5. No room on the front either, or no track may take the front: the net is routed as before, to the piece.
6. A via that stands clear, or whose middle has room for a narrower track, or a plated hole of P with a track of N across it on the back
   (it has no ring but its pad, which the part's own copper may cover on a layer): as before, to the piece.
7. The same via asked again on a finer grid, as a rescue does: a point of that grid.
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import single_ended_routing as SE  # noqa: E402
from check_connected import check_net_connectivity  # noqa: E402
from check_drc import check_pad_segment_overlap  # noqa: E402
from connectivity import get_multipoint_net_pads  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from obstacle_map import build_base_obstacle_map, build_layer_map  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402
from routing_context import build_single_ended_obstacles  # noqa: E402

BAD, N = [], [0]
CLEAR, TRACK, RING = 0.15, 0.15, 0.15                 # (the given vias: 0.3 mm)
VIA, OTHER = (3.96, 7.03), (10.04, 6.97)              # (between the points of the grid)


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:400]}' if detail != '' and not good else ''))


def pad(ref, x, y, layer, net, size=0.5):
    return (f' (footprint "t:{ref}" (layer "{layer}") (at {x} {y}) (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
            f'  (pad "1" smd rect (at 0 0) (size {size} {size}) (layers "{layer}") (net {net} "{"PN"[net - 1]}")))\n')


def led(ref, at, dx):
    """a pad of P on the front, `dx` beside the via at `at` it is led to"""
    x, y = at
    return (pad(ref, x + dx, y, 'F.Cu', 1) + f' (segment (start {x + dx} {y}) (end {x} {y}) (width {TRACK}) (layer "F.Cu") (net 1))\n'
            f' (via (at {x} {y}) (size {2 * RING}) (drill 0.15) (layers "F.Cu" "B.Cu") (net 1))\n')


def beside(ref, at, off, layer='B.Cu'):
    """a pad of N whose edge stands `off` (mm) below the via's middle, above it where that is negative"""
    return pad(ref, at[0], at[1] + math.copysign(abs(off) + 0.25, off), layer, 2)


def board(*parts):
    text = ('(kicad_pcb (version 20240108) (generator test)\n (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (44 "Edge.Cuts" user))\n'
            ' (net 0 "")\n (net 1 "P")\n (net 2 "N")\n (gr_rect (start 0 0) (end 14 14) (layer "Edge.Cuts") (width 0.1))\n') + ''.join(parts) + ')\n'
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(text)
        return parse_kicad_pcb(path)


def ground(pcb, costs=(), grid=0.1):
    """(the search's sizes, the map it asks for P)"""
    config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=TRACK, clearance=CLEAR, via_size=0.45, via_drill=0.2, grid_step=grid, layer_costs=list(costs))
    return config, build_single_ended_obstacles(build_base_obstacle_map(pcb, config, [1], static_base=True), pcb, config, [], [], [1], 1, None, {},
                                                build_layer_map(config.layers))[0]


def routed(*parts, rule=True, **kw):
    """(the tracks and vias the search gives P, how many of its tracks come inside N's clearance, whether every pad is joined)"""
    was = getattr(SE, '_off_near_middles', lambda rows, *_a: rows)          # (the old code has none)
    if not rule:
        SE._off_near_middles = lambda rows, *_a: rows
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = board(*parts)
            config, obstacles = ground(pcb, **kw)
            pads = get_multipoint_net_pads(pcb, 1, config)
            res = SE.route_multipoint_main(pcb, 1, config, obstacles, pads) if pads else SE.route_net_with_obstacles(pcb, 1, config, obstacles)
            if pads:
                res = SE.route_multipoint_taps(pcb, 1, config, obstacles, res) or res
            segs, vias = list((res or {}).get('new_segments') or ()), list((res or {}).get('new_vias') or ())
            pcb.segments += segs
            pcb.vias += vias
            whole = bool(res) and check_net_connectivity(1, [s for s in pcb.segments if s.net_id == 1], [v for v in pcb.vias if v.net_id == 1],
                                                         pcb.pads_by_net[1], [])['connected']
    finally:
        SE._off_near_middles = was
    near = sum(bool(check_pad_segment_overlap(q, s, CLEAR, ['F.Cu', 'B.Cu'], 0.0)[0]) for s in segs for q in pcb.pads_by_net.get(2, ()))
    return (sorted((s.layer, *sorted([(round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))]), s.width) for s in segs),
            sorted((round(v.x, 4), round(v.y, 4)) for v in vias)), near, whole


def leaves(copper, layer, at):
    """how many tracks on `layer` end in the ring of the via at `at`"""
    return sum(s[0] == layer and any(math.dist(e, at) < RING for e in s[1:3]) for s in copper[0])


def main():
    far, near = pad('J1', 10, 7, 'B.Cu', 1), beside('R1', VIA, 0.16)
    given = led('J0', VIA, -1.4) + near
    old, new = routed(given, far, rule=False), routed(given, far)
    check('1. before, the route left the via on the back inside the clearance', old[2] and leaves(old[0], 'B.Cu', VIA) and old[1], old)
    check('1. now on the back from a point of the ring with room, no via more', new[2] and leaves(new[0], 'B.Cu', VIA) and not new[1] and not new[0][1], new)

    two = given, led('J2', OTHER, 1.4), beside('R2', OTHER, 0.16)
    old, new = routed(*two, rule=False, costs=[3.0, 1.0]), routed(*two, costs=[3.0, 1.0])
    check('2. two such vias: before, both ends inside', old[2] and leaves(old[0], 'B.Cu', VIA) and leaves(old[0], 'B.Cu', OTHER) and old[1] >= 2, old)
    check('2. now both ends on the back with room', new[2] and leaves(new[0], 'B.Cu', VIA) and leaves(new[0], 'B.Cu', OTHER) and not new[1], new)

    three = given, far, pad('J3', 4, 3, 'B.Cu', 1)
    old, new = routed(*three, rule=False), routed(*three)
    check('3. three pads: before, tracks inside', old[2] and old[1], old)
    check('3. now none', new[2] and leaves(new[0], 'B.Cu', VIA) and not new[1], new)

    x, y = VIA
    hole = (f' (footprint "t:J0" (layer "F.Cu") (at {x} {y}) (property "Reference" "J0" (at 0 0) (layer "F.SilkS"))\n  (pad "1" thru_hole circle (at 0 0) '
            f'(size {2 * RING} {2 * RING}) (drill 0.15) (layers "*.Cu") (net 1 "P")))\n (segment (start 2 {y + 0.21}) (end 6 {y + 0.21}) (width 0.1) (layer "B.Cu") (net 2))\n')
    old, new = routed(given, far, rule=False, grid=0.2), routed(given, far, grid=0.2)
    check('4. no point of the ring with room on the back: before, inside', old[2] and leaves(old[0], 'B.Cu', VIA) and old[1], old)
    check('4. now it does not leave there', new[2] and not leaves(new[0], 'B.Cu', VIA) and leaves(new[0], 'F.Cu', VIA) and not new[1], new)

    for what, parts, kw in (('5. nor on the front', (given, beside('R3', VIA, 0.16, 'F.Cu'), far), {'grid': 0.2}),
                            ('5. the front closed to tracks', (given, far), {'grid': 0.2, 'costs': [-1.0, 1.0]}),
                            ('6. a via that stands clear', (led('J0', VIA, -1.4), beside('R1', VIA, 0.4), far), {}),
                            ('6. room at its middle for a narrower track', (led('J0', VIA, -1.4), beside('R1', VIA, 0.218), far), {}),
                            ('6. a plated hole', (hole, far), {})):
        old, new = routed(*parts, rule=False, **kw), routed(*parts, **kw)
        check(what + ': as before', old[2] and new[2] and old[0] == new[0] and leaves(new[0], 'B.Cu', VIA), (old, new))

    pcb, got = board(given, far), {}
    for grid in (0.1, 0.05):
        config, obstacles = ground(pcb, grid=grid)
        cell = GridCoord(grid).to_grid(*VIA)
        got[grid] = getattr(SE, '_off_near_middles', lambda rows, *_a: rows)([(*cell, li, *VIA) for li in (0, 1)], obstacles, GridCoord(grid), pcb, 1, config)
    check('7. the front from the middle on either grid, the back from the nearest point of the ring with room on each',
          [[(r[2], *(round(v, 3) for v in r[3:5])) for r in got[g]] for g in (0.1, 0.05)] == [[(0, *VIA), (1, 4.0, 6.9)], [(0, *VIA), (1, 3.95, 6.95)]], got)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
