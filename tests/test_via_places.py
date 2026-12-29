#!/usr/bin/env python3
"""The vias that tie a poured net's layers are asked for at one place (via_places): how far apart they stand, and where one may.

The grid of --stitch-vias (route_planes) and the ties of the finished board (ground_ties) had each a formula and a test of their own.

  1. the distance: a twentieth of the wave in the board, by the largest epsilon_r of its stackup, by FR-4's without one; never under a millimetre;
  2. the place: as each rule for itself says it, on 3,000 places of a board with tracks, a pad, holes, an edge and an area closed to one net's vias alone; and a
     via laid counts for the next;
  3. both steps ask it, and lay nothing where it says no.

    python3 tests/test_via_places.py
"""
import contextlib
import io
import math
import os
import random
import sys
import tempfile
from types import SimpleNamespace

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
import via_places                                                       # noqa: E402
import net_keepouts as NK                                                # noqa: E402
from kicad_parser import Via                                             # noqa: E402
from routing_config import GridCoord, GridRouteConfig                    # noqa: E402
from test_ground_ties import CLEAR, GROUND, TURN, board, parse, tied, track, via   # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def main():
    print('1. how far apart')
    of = lambda *er: SimpleNamespace(board_info=SimpleNamespace(stackup=[SimpleNamespace(layer_type='copper', epsilon_r=None)] + [SimpleNamespace(layer_type='prepreg', epsilon_r=e) for e in er]))   # noqa: E731
    mm, er, own, wave = via_places.pitch_at(of(), 1000)
    ok('1 GHz in FR-4: 7.07 mm', abs(mm - 7.066) < 0.001 and er == 4.5 and not own and abs(wave - 20 * mm) < 1e-9, (mm, er, own, wave))
    ok('by the largest epsilon_r of the stackup', via_places.pitch_at(of(3.4, 4.0), 2400)[1:3] == (4.0, True) and abs(via_places.pitch_at(of(3.4, 4.0), 2400)[0] - 299792.458 / 2400 / 2 / 20) < 1e-9)
    ok('never under a millimetre', via_places.pitch_at(of(), 60000)[0] == 1.0)
    with tempfile.TemporaryDirectory(prefix='via_places_') as td:
        print('2. where one may stand')
        src = board(td, 'places', GROUND + TURN + [track(10, 30, 45, 34, 'SIG', width=0.4), via(40, 30, '+5V', 0.8, 0.4)])
        pcb = parse(src)
        ids = {n.name: i for i, n in pcb.nets.items()}
        area = dict(name='an area', rule='far', polygon=[(20, 5), (30, 6), (27, 15)], holes=[], layers={'F.Cu', 'B.Cu'}, clearance=0.0, tracks_allowed=True, vias_allowed=False, nets=frozenset({'GND'}))
        NK.attach(pcb, [area])
        conf = GridRouteConfig(clearance=CLEAR, via_size=0.6, via_drill=0.3, grid_step=0.1, layers=['F.Cu', 'B.Cu'], board_edge_clearance=0.4, hole_to_hole_clearance=0.3)
        with contextlib.redirect_stdout(io.StringIO()):
            places = via_places.ViaPlaces(pcb, conf, 0.6, 0.3, -1.0)
            rnd, wrong, said = random.Random(5), [], {True: 0, False: 0}

            def free(x, y, net):
                """the same, rule by rule: (how much room is left at the least, whether the area is met)"""
                from geometry_utils import point_to_segment_distance
                room = [min(x, 60 - x, y, 40 - y) - 0.4 - 0.3]
                room += [point_to_segment_distance(x, y, s.start_x, s.start_y, s.end_x, s.end_y) - s.width / 2 - 0.3 - CLEAR for s in pcb.segments if s.net_id != net]
                room += [math.hypot(x - v.x, y - v.y) - max(0.15 + v.drill / 2 + 0.3, v.size / 2 + 0.3 + CLEAR) for v in pcb.vias]      # (its own net's too)
                for p in (p for f in pcb.footprints.values() for p in f.pads if p.net_id != net):
                    room.append(math.hypot(max(0, abs(x - p.global_x) - p.size_x / 2), max(0, abs(y - p.global_y) - p.size_y / 2)) - 0.3 - CLEAR)
                near = next(NK.audit_items(pcb, (), (Via(x=x, y=y, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=net),), [area]), None) is not None
                return min(room), near
            for _ in range(3000):
                x, y, net = rnd.randrange(600) * 0.1, rnd.randrange(400) * 0.1, ids[rnd.choice(('GND', 'SIG'))]
                room, near = free(x, y, net)
                if abs(room) < 0.08:
                    continue                        # (a grid's stamp is a little more than its rule: not asked of the rim itself)
                may, want = places.open(net, x, y), room > 0 and not near
                said[want] += 1
                if may != want:
                    wrong.append((round(x, 1), round(y, 1), pcb.nets[net].name, may, round(room, 3), near))
            gnd = ids['GND']
            before = places.open(gnd, 24.0, 33.0)
            places.take(24.0, 33.0)
            after = [places.open(gnd, 24.0 + d, 33.0) for d in (0.0, 0.7, 0.9)]
        ok(f'as every rule for itself has it ({said[True]} places free, {said[False]} not)', not wrong and min(said.values()) > 200, (len(wrong), wrong[:5]))
        ok('the area is closed to the net it names alone', not places.open(gnd, 26.0, 9.0) and places.open(ids['SIG'], 26.0, 9.0))
        ok('beside a via just laid no nearer than two vias may stand', before and after == [False, False, True], (before, after))
        print('3. both steps ask it')
        asked, real = [], via_places.ViaPlaces.open
        via_places.ViaPlaces.open = lambda self, net, x, y: asked.append((net, x, y)) or False
        try:
            ties = tied(board(td, 'turn', GROUND + TURN))[1]['ties']
            n_ties, _ = len(asked), asked.clear()
            from route_planes import _stitch_plane_area_vias
            pcb = parse(board(td, 'grid', GROUND + TURN))
            gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
            zones = [dict(net_id=gnd, layer=z.layer, clearance=CLEAR, min_thickness=0.25, polygon_points=z.polygon) for z in pcb.zones]
            grid = lambda: _stitch_plane_area_vias(pcb, ['GND', 'GND'], ['F.Cu', 'B.Cu'], [gnd, gnd], zones, conf, GridCoord(0.1), 10.0, 0.6, 0.3, 0.3, -1.0)       # noqa: E731
            with contextlib.redirect_stdout(io.StringIO()):
                shut, n_grid = grid(), len(asked)
                via_places.ViaPlaces.open = real
                laid = grid()
        finally:
            via_places.ViaPlaces.open = real
        ok('the ties: asked, and none laid where it says no', n_ties > 0 and not ties, (n_ties, ties))
        ok('the grid: asked, and none laid where it says no', n_grid > 0 and not shut and len(laid) > 5, (n_grid, len(shut), len(laid)))
    print(f"\n{len(FAILS)} failed" if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
