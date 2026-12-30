#!/usr/bin/env python3
"""The vias that tie a poured net's layers are asked for at one place (via_places): how far apart they stand, and where one may.

The grid of --stitch-vias (route_planes) and the ties of the finished board (ground_ties) had each a formula and a test of their own.

  1. the distance: a twentieth of the wave in the board, by the largest epsilon_r of its stackup, by FR-4's without one; never under a millimetre;
  2. the place: as each rule for itself says it, on 3,000 places of a board with tracks, a pad, holes, an edge and an area closed to one net's vias alone; and a
     via laid counts for the next;
  3. both steps ask it, and lay nothing where it says no;
  4. a via taken counts for a net that asks for the first time after it as for one that asked before, and at the distance the two nets' classes ask;
  5. a hole as far from another net's copper as the board has holes stand: by the narrower of the two rings in question, neighbour by neighbour; of a board
     that keeps no such distance, none; and KiCad's 0.25 mm where the project says nothing. And as far as a rule of the board's file asks of a via's hole,
     from a pad as from a track;
  6. two vias that go together part a pour or not as one: where the second would, the first does not count either;
  7. nobody else has a map of places of its own: the last vias, the patches, the wide tracks' vias and the return vias ask this class, and the last steps take
     their rules from finish_rules alone;
  8. one that stands, measured (StandingVias): on a routed board it may stand wherever the map lets one stand, and at few places more, those the map's grid cannot tell
     from a rim; and it keeps off the pads of its own net as far as the board has on record, and out of a band of the design brief that it does not stand in.

    python3 tests/test_via_places.py
"""
import ast
import contextlib
import io
import json
import math
import os
import random
import sys
import tempfile
from collections import Counter
from types import SimpleNamespace

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
import via_places                                                       # noqa: E402
import net_keepouts as NK                                                # noqa: E402
from grow_vias import rules_for                                          # noqa: E402
from kicad_parser import Pad, Via                                        # noqa: E402
from routing_config import GridCoord, GridRouteConfig                    # noqa: E402
from test_circuit_record import pad, part                                # noqa: E402
from test_ground_ties import CLEAR, GROUND, TURN, board, parse, pour, tied, track, via   # noqa: E402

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
        ok('none off the board, however far', not any(places.open(ids['SIG'], x, y) for x, y in ((-0.5, 20), (-9, 20), (69, 20), (30, 55), (30, -20))))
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
        print('4. a via taken counts for every net')
        pcb = parse(board(td, 'taken', GROUND))
        gnd, sig = (next(i for i, n in pcb.nets.items() if n.name == name) for name in ('GND', 'SIG'))
        rows = {}
        with contextlib.redirect_stdout(io.StringIO()):
            for before in (True, False):
                places = via_places.ViaPlaces(pcb, conf, 0.6, 0.3, -1.0, classes={sig: 0.5}, board=pcb.source_path)
                if before:
                    places.open(sig, 40.0, 30.0)
                places.open(gnd, 40.0, 30.0)
                places.take(25.0, 20.0, gnd)
                rows[before] = [places.open(sig, 25.0 + d, 20.0) for d in (0.0, 0.8, 1.0, 1.2)]
        ok('0.5 mm between their rings, as the class of the one asks, whether it asked before or not', rows[True] == rows[False] == [False, False, False, True], rows)
        print('5. from a hole to other copper')
        # (tracks of SIG, and two vias of +5V with rings of 0.1 and of 0.25 mm; the via asked for has 0.1: at a clearance of 0.13 it lacks 0.02 beside the tracks, as beside the
        # one via, and nothing beside the other but for its own ring)
        thin = board(td, 'thin', GROUND + [track(10, 30, 50, 30, 'SIG', width=0.2), via(20, 10, '+5V', 0.5, 0.3), via(40, 10, '+5V', 0.8, 0.3)])
        pro = thin[:-len('.kicad_pcb')] + '.kicad_pro'
        d = json.load(open(pro, encoding='utf-8'))
        nearest = {}
        for rule, size in ((0.25, 0.5), (0.4, 0.5), (0, 0.5), (None, 0.5), (0.25, 0.8)):
            rules = d['board']['design_settings']['rules']
            d['net_settings']['classes'][0]['clearance'] = 0.13
            rules.pop('min_hole_clearance', None)
            if rule is not None:
                rules['min_hole_clearance'] = rule
            json.dump(d, open(pro, 'w', encoding='utf-8'))
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse(thin)
                gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
                places = via_places.ViaPlaces.of_board(pcb, thin, size, 0.3, 0.01)
                nearest[rule, size] = [round(min(k for k in range(100) if places.open(gnd, *at(k * 0.01))) * 0.01, 2)
                                 for at in (lambda s: (30.0, round(30 + s, 2)), lambda s: (round(20 + s, 2), 10.0), lambda s: (round(40 + s, 2), 10.0))]
        # (from middle to middle, ring by ring: 0.25 + 0.1 + 0.13 to the track, 0.25 + 0.25 + 0.13 and 0.25 + 0.4 + 0.13 to the vias. A map keeps a step more, 0.01 mm here)
        as_far = lambda rule, want, size=0.5: all(-1e-9 <= got - w <= 0.0101 for got, w in zip(nearest[rule, size], want))                                                  # noqa: E731
        ok('0.25 mm: each 0.02 farther than the clearance has it', as_far(0.25, (0.5, 0.65, 0.8)), nearest)
        ok('0.4: the hole of the via with the wide ring too, by the other\'s narrow one', as_far(0.4, (0.65, 0.8, 0.95)), nearest)
        ok('none where the board declares 0; KiCad\'s own 0.25 where it says nothing', as_far(0, (0.48, 0.63, 0.78)) and nearest[None, 0.5] == nearest[0.25, 0.5], nearest)
        ok('a via with a ring of 0.25 keeps the clearance alone, but beside the one whose own ring is thin', as_far(0.25, (0.63, 0.8, 0.93), 0.8), nearest[0.25, 0.8])
        ruled = board(td, 'ruled', GROUND + [track(10, 30, 50, 30, 'SIG', width=0.2)])
        with open(ruled[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n(rule "far" (constraint hole_clearance (min 0.4mm)) (condition "A.Type == \'Via\' && A.Net != B.Net"))\n')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse(ruled)
            gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
            places = via_places.ViaPlaces.of_board(pcb, ruled, 0.5, 0.3, 0.01)
            off = [round(min(k for k in range(200) if places.open(gnd, *at(k * 0.01))) * 0.01, 2) for at in (lambda s: (30.0, round(30.1 + s, 2)), lambda s: (round(2.3 + s, 2), 23.0))]
        ok('a rule that asks 0.4 mm of a via\'s hole: 0.15 + 0.4 from the edge of a track, and of a pad', all(-1e-9 <= got - 0.55 <= 0.0101 for got in off), off)
        print('6. two that go together')
        # (a supply 2 mm wide on an inner layer from pad to pad: a via leaves it a way on its other side, one from each side does not)
        rail = [pour('+5V', 'In1.Cu', (10, 20, 50, 22))] + [part(f'C{k}', x, 21, [pad(1, 0, 0, '+5V', (0.4, 0.4)).replace('"F.Cu" "F.Mask" "F.Paste"', '"In1.Cu"')]) for k, x in enumerate((11, 49))]
        pcb = parse(board(td, 'rail', GROUND + rail, ('F.Cu', 'In1.Cu', 'B.Cu')))
        gnd, sig = (next(i for i, n in pcb.nets.items() if n.name == name) for name in ('GND', 'SIG'))
        guard = via_places.pour_check(pcb, conf)
        one, two = (via_places.dots(conf, net, 30.0, y, 0.6, 0.3, ['F.Cu', 'In1.Cu', 'B.Cu']) for net, y in ((gnd, 20.45), (sig, 21.5)))
        got = [via_places.whole(guard, its) for its in (one + two, two, one)]
        ok('refused as a whole, and the first is not there for the next question; one that is laid is', got == [False, True, False], got)
        print('7. nobody has another')
        import change_vias
        import pad_vias
        import switch_patches
        ok('the last vias, the patches and the wide tracks\' vias', issubclass(pad_vias.InPours, via_places.ViaPlaces) and issubclass(switch_patches._Vias, pad_vias.InPours)
           and 'open' not in vars(pad_vias.InPours) and 'open' not in vars(switch_patches._Vias) and change_vias.lay)
        made, edges = [], []
        for name in ('pad_vias', 'switch_patches', 'tab_patches', 'rail_pours', 'change_vias', 'add_gnd_vias', 'ground_ties', 'ground_finish', 'pour_last', 'supply_blocks',
                     'pull_straight', 'match_lengths', 'grow_vias'):
            for q in ast.walk(ast.parse(open(os.path.join(ROOT, 'py_router', name + '.py'), encoding='utf-8').read())):
                called = getattr(q.func, 'attr', getattr(q.func, 'id', '')) if isinstance(q, ast.Call) else ''
                made += [(name, called)] if called in ('build_via_obstacle_map', 'build_base_obstacle_map', 'GridRouteConfig') else []
                edges += [(name, called)] if called in ('fab_edge_floor', 'read_project_edge_clearance') else []
        ok('no map and no rules of their own', not made, made)
        ok('the edge from finish_rules', not edges, edges)
        print('8. one that stands, measured')
        src = os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb')
        pcb, n, rnd = parse(src), Counter(), random.Random(5)
        with contextlib.redirect_stdout(io.StringIO()):
            conf, _standard, _ring = rules_for(pcb, src, (0.45, 0.2))
            places, stands = via_places.ViaPlaces.of_board(pcb, src, 0.45, 0.2), via_places.StandingVias(pcb, conf)
            for v in rnd.sample([v for v in pcb.vias if v.net_id in pcb.nets], 60):
                for _ in range(50):
                    x, y = (round(a + rnd.uniform(-5, 5), 3) for a in (v.x, v.y))
                    n[places.open(v.net_id, x, y), stands.fits(v, x, y, 0.45, 0.2)] += 1
        ok(f'wherever the map lets one stand ({n[True, True]} places of 3,000), and at {n[False, True]} more', not n[True, False] and n[True, True] > 500 and n[False, True] < n[True, True] / 5, n)

        src = board(td, 'one', GROUND + [via(30, 20, 'SIG', 0.3, 0.15), via(40, 20, '+5V', 0.6, 0.3)])
        pcb = parse(src)
        its = {pcb.nets[v.net_id].name: v for v in pcb.vias}
        v = its['SIG']
        pcb.pads_by_net.setdefault(v.net_id, []).append(Pad(component_ref='X1', pad_number='1', global_x=31.0, global_y=20.0, local_x=0.0, local_y=0.0, size_x=1.0, size_y=1.0, shape='rect',
                                                            layers=['F.Cu'], net_id=v.net_id, net_name='SIG'))
        with contextlib.redirect_stdout(io.StringIO()):
            conf, *_ = rules_for(pcb, src, (0.6, 0.3))
            free = via_places.StandingVias(pcb, conf).most(v)[0]
            conf.same_net_pad_clearance = 0.2
            held = via_places.StandingVias(pcb, conf).most(v)[0]
            conf.same_net_pad_clearance, conf.keep_away = -1.0, ['SIG:+5V:3']
            stands = via_places.StandingVias(pcb, conf)
            band = [stands.beside(v, 0.6, 0.3, x, 20.0) for x in (30.0, 36.2, 36.6)]
            stands.draw(v, 0.3, 0.15, 36.6, 20.0)
            band += [stands.beside(v, 0.6, 0.3, x, 20.0) for x in (36.6, 37.0)]
        ok('to the pad of its own net, and no nearer than the board has on record', [round(q[0], 3) for q in (free, held)] == [1.0, 0.6] and {free[1], held[1]} == {'a pad of its own net'}, (free, held))
        ok('out of the band round another net, but where it stands in it', band == ['', '', 'a band of the design brief', '', ''], band)
    print(f"\n{len(FAILS)} failed" if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
