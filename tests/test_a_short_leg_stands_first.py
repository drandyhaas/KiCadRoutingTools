#!/usr/bin/env python3
"""A short piece of a net that the board depends on is held before any net is routed (py_router/held_first.py, plan_together.hold_firsts).

  python3 tests/test_a_short_leg_stands_first.py

The board: a chip, 1.7 mm beside its supply pin a capacitor, the supply's other pads far off to the left. The pin next to it has a signal that
goes to the far side of the capacitor, and its shortest way runs between the two.

0. CONTROL: with nobody to name the piece the signal lies between them, and the capacitor joins its supply more than twice as far round;
1. CAPACITOR: held, it is joined to its pin straight, no other net's track between; every net is planned, and the signal goes round. The other
   side: a capacitor beneath its pin, on the back, has its piece too, with one via;
2. NO NET IS LEFT FOR IT: where the only way of the signal, on one layer and between two walls, runs there, it is laid there;
3. WHOLE NET: a net given without ends is held whole, and has its straight way though the nets across it are asked first;
4. ORDER: of two pieces that cross on one layer the one given first is held, the other has no short way and is named;
5. WHO: the capacitors by the placer's rule: not one at a connector's pin or at a reset, and none farther off than CAPACITOR_MM."""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import held_first  # noqa: E402
import plan_together as pt  # noqa: E402
from geometry_utils import point_to_segment_distance  # noqa: E402
from held_first import HeldLeg  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def board(path, parts, w=34.0, h=30.0):
    """PARTS {ref: [(pad, x, y, net, width, height, side)]} written as a file; a net's number its place in the order it comes in"""
    nets = list(dict.fromkeys(n for its in parts.values() for _p, _x, _y, n, *_ in its if n))
    out = ['(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n  (net 0 "")\n']
    out += [f'  (net {i + 1} "{n}")\n' for i, n in enumerate(nets)]
    for ref, its in parts.items():
        side = its[0][6] if len(its[0]) > 6 else 'F.Cu'
        x0, y0 = its[0][1:3]
        out.append(f'  (footprint "t:{ref}" (layer "{side}") (at {x0} {y0})\n    (property "Reference" "{ref}" (at 0 0) (layer "{side[0]}.SilkS"))\n'
                   + ''.join(f'    (pad "{p}" smd rect (at {x - x0:.3f} {y - y0:.3f}) (size {sx} {sy}) (layers "{side}")' + (f' (net {nets.index(n) + 1} "{n}")' if n else '') + ')\n'
                             for p, x, y, n, sx, sy, *_ in its) + '  )\n')
    out.append(f'  (gr_rect (start 0 0) (end {w} {h}) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts")))\n')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(''.join(out))
    return nets


def plan(path, nets, givers, layers=('F.Cu', 'B.Cu')):
    """the plan of the route step with those GIVERS: (its report, {net: its tracks}, {net: its vias}, the board)"""
    got, real, had = {}, pt.plan_routes, held_first.GIVERS

    def seen(*a, **k):
        out = real(*a, **k)
        got['rep'] = out[1]
        return out
    pt.plan_routes, held_first.GIVERS = seen, tuple(givers)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            cfg = GridRouteConfig(layers=list(layers), clearance=0.15, track_width=0.15, via_size=0.5, via_drill=0.3, grid_step=0.1)
            ids = {m.name: i for i, m in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(m, ids[m]) for m in nets], tap_ids=[])
    finally:
        pt.plan_routes, held_first.GIVERS = real, had
    if 'rep' not in got:
        raise SystemExit('BROKEN TEST: no plan was made')
    of = {**getattr(cfg, '_planned_parts', {}), **cfg._planned_routes}
    return got['rep'], {pcb.nets[i].name: r['new_segments'] for i, r in of.items()}, {pcb.nets[i].name: r['new_vias'] for i, r in of.items()}, pcb


def way(tracks, vias, a, b):
    """mm of track from the point A to the point B along a net's TRACKS and VIAS, None where they do not join them"""
    import heapq
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))                                            # noqa: E731
    near = lambda p, q: math.dist(p, q) < 0.35                                                               # noqa: E731
    heap, seen = [(0.0, i, k) for i, s in enumerate(tracks) for k in (0, 1) if near(ends(s)[k], a)], set()
    while heap:
        d, i, k = heapq.heappop(heap)
        if (i, k) in seen:
            continue
        seen.add((i, k))
        p = ends(tracks[i])[k]
        if near(p, b):
            return d
        for j, t in enumerate(tracks):
            for m in (0, 1):
                if j == i and m != k:
                    heapq.heappush(heap, (d + math.dist(*ends(t)), j, m))
                elif j != i and math.dist(ends(t)[m], p) < 0.02 and (t.layer == tracks[i].layer or any(near(p, (v.x, v.y)) for v in vias)):
                    heapq.heappush(heap, (d, j, m))
    return None


def between(tracks, net, a, b):
    """the other nets with a track across the line from A to B on the front"""
    return sorted(n for n, ss in tracks.items() if n != net and any(
        s.layer == 'F.Cu' and min(point_to_segment_distance(a[0] + (b[0] - a[0]) * t / 20, a[1] + (b[1] - a[1]) * t / 20, s.start_x, s.start_y, s.end_x, s.end_y) for t in range(21)) < 0.06 for s in ss))


PIN, CAP = (14.0, 10.0), (15.7, 10.0)


def chip(cap=CAP, side='F.Cu'):
    """the chip, its capacitor, the supply's other pads, and the signal from the pin beside"""
    parts = {'U1': [('8', *PIN, 'VCC', 0.6, 0.6), ('7', 14.0, 11.27, 'SIG', 0.6, 0.6), ('6', 14.0, 12.54, 'S6', 0.6, 0.6), ('5', 14.0, 13.81, 'S5', 0.6, 0.6),
                    ('1', 8.6, 10.0, 'S1', 0.6, 0.6), ('2', 8.6, 11.27, 'S2', 0.6, 0.6), ('3', 8.6, 12.54, 'GND', 0.6, 0.6), ('4', 8.6, 13.81, 'S4', 0.6, 0.6)],
             'C1': [('1', *cap, 'VCC', 0.6, 0.6, side), ('2', cap[0] + 1.2, cap[1], 'GND', 0.6, 0.6, side)],
             'J1': [('1', 14.6, 5.0, 'SIG', 0.6, 0.6), ('2', 27.0, 22.0, 'S6', 0.6, 0.6), ('3', 27.0, 24.0, 'S5', 0.6, 0.6)],
             'J2': [('1', 4.0, 4.0, 'S1', 0.6, 0.6), ('2', 4.0, 6.0, 'S2', 0.6, 0.6), ('3', 4.0, 15.0, 'S4', 0.6, 0.6)]}
    parts.update({f'R{k}': [('1', 3.0 + 2.5 * k, 26.0, 'VCC', 0.6, 0.6)] for k in range(1, 7)})
    return parts


def main():
    with tempfile.TemporaryDirectory(prefix='held_') as td:
        nets = board(os.path.join(td, 'chip.kicad_pcb'), chip())
        nets.remove('GND')
        signals_first = sorted(nets, key=lambda n: n == 'VCC')
        rep, tracks, vias, _pcb = plan(os.path.join(td, 'chip.kicad_pcb'), signals_first, ())
        mm = way(tracks['VCC'], vias['VCC'], CAP, PIN)
        check('0. with nobody to name it the signal lies between a capacitor and its pin', between(tracks, 'VCC', CAP, PIN) == ['SIG'], f'{between(tracks, "VCC", CAP, PIN)}')
        check('0. ...and the capacitor goes far round', mm is None or mm > 2 * 1.7, mm)
        rep, tracks, vias, pcb = plan(os.path.join(td, 'chip.kicad_pcb'), signals_first, (held_first.capacitor_legs,))
        mm = way(tracks['VCC'], vias['VCC'], CAP, PIN)
        check('1. held, the capacitor is joined to its pin straight', mm is not None and mm < 1.2 * 1.7 and rep.get('firsts') == ['C1 at U1.8'], f"{mm} mm, {rep.get('firsts')}")
        check("1. ...no other net's track lies between them", not between(tracks, 'VCC', CAP, PIN), between(tracks, 'VCC', CAP, PIN))
        check('1. ...and every net is planned', rep['planned'] == len(nets), f"{rep['planned']} of {len(nets)}")
        nets = board(os.path.join(td, 'back.kicad_pcb'), chip((14.3, 10.0), 'B.Cu'))
        nets.remove('GND')
        rep, tracks, vias, _pcb = plan(os.path.join(td, 'back.kicad_pcb'), nets, (held_first.capacitor_legs,))
        mm = way(tracks['VCC'], vias['VCC'], (14.3, 10.0), PIN)
        check('1. one on the back beneath its pin has its short piece too', mm is not None and mm < 3 and rep.get('firsts') == ['C1 at U1.8'] and rep['planned'] == len(nets), f"{mm} mm, {rep.get('firsts')}")

        # (one layer, and round the pad the signal goes to a box whose one opening lies between the two)
        parts = chip()
        parts['C1'] = [('1', *CAP, 'VCC', 0.6, 0.6), ('2', CAP[0] + 0.8, CAP[1], 'GND', 0.6, 0.6)]
        parts['W1'] = [('1', 13.2, 7.0, 'WALL', 0.6, 6.6), ('2', 16.0, 3.7, 'WALL', 6.2, 0.4), ('3', 19.0, 7.0, 'WALL', 0.6, 6.6), ('4', 17.9, 10.0, 'WALL', 1.8, 0.6)]
        parts['J1'] = parts['J1'][:1]
        del parts['J2']
        nets = board(os.path.join(td, 'shut.kicad_pcb'), parts)
        for givers, word in (((), '(control: it is, with nothing held)'), ((held_first.capacitor_legs,), 'is laid there')):
            rep, tracks, vias, _pcb = plan(os.path.join(td, 'shut.kicad_pcb'), ['VCC', 'SIG'], givers, layers=('F.Cu',))
            check(f'2. a signal whose only way runs there {word}', 'SIG' in tracks and between(tracks, 'VCC', CAP, PIN) == ['SIG'] and rep.get('firsts', []) == ['C1 at U1.8'][:len(givers)],
                  f"{sorted(tracks)}, no way {rep['boxed']}, on another's ground {rep['shared']}, held {rep.get('firsts')}")

        # (a net along, four across it)
        parts = {'A': [('1', 8.0, 15.0, 'K', 0.6, 0.6)], 'B': [('1', 16.0, 15.0, 'K', 0.6, 0.6)]}
        parts.update({f'P{k}': [('1', 9.5 + 1.5 * k, 13.0, f'X{k}', 0.6, 0.6)] for k in range(4)})
        parts.update({f'Q{k}': [('1', 9.5 + 1.5 * k, 17.0, f'X{k}', 0.6, 0.6)] for k in range(4)})
        nets = board(os.path.join(td, 'whole.kicad_pcb'), parts)
        order = [n for n in nets if n != 'K'] + ['K']
        whole = lambda pcb, _c, ids: [HeldLeg(i, why='K whole') for i in ids if pcb.nets[i].name == 'K']      # noqa: E731
        for givers, straight in (((), False), ((whole,), True)):
            rep, tracks, vias, _pcb = plan(os.path.join(td, 'whole.kicad_pcb'), order, givers)
            mm = sum(math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in tracks['K'])
            check('3. ' + ('a net held whole has its straight way' if straight else '(control: not held it has none)'), (mm < 8.2 and not vias['K']) == straight and rep['planned'] == 5,
                  f"{mm:.1f} mm, {len(vias['K'])} via(s), {rep['planned']} of 5")

        # (two pieces that cross)
        parts = {'A': [('1', 8.0, 15.0, 'K', 0.6, 0.6)], 'B': [('1', 12.0, 15.0, 'K', 0.6, 0.6)], 'D': [('1', 10.0, 13.0, 'L', 0.6, 0.6)], 'E': [('1', 10.0, 17.0, 'L', 0.6, 0.6)]}
        board(os.path.join(td, 'two.kicad_pcb'), parts)

        def two(names):
            def give(pcb, _config, ids):
                of = {pcb.nets[i].name: pcb.nets[i].pads for i in ids}
                return [HeldLeg(of[n][0].net_id, (of[n][0],), (of[n][1],), n, longest=5.0) for n in names]
            return give
        for names in ('KL', 'LK'):
            rep, tracks, vias, _pcb = plan(os.path.join(td, 'two.kicad_pcb'), ['K', 'L'], (two(names),))
            check(f'4. of two that cross {names[0]}, given first, is held, {names[1]} named', rep.get('firsts') == [names[0]] and rep.get('firsts_left') == [names[1]] and rep['planned'] == 2,
                  f"{rep.get('firsts')} {rep.get('firsts_left')}")

        parts = chip()
        parts['C2'] = [('1', 14.0, 14.9, 'S5', 0.6, 0.6), ('2', 15.2, 14.9, 'GND', 0.6, 0.6)]            # (at a signal's pin)
        parts['C3'] = [('1', 22.0, 10.0, 'VCC', 0.6, 0.6), ('2', 23.2, 10.0, 'GND', 0.6, 0.6)]           # (8 mm off)
        parts['J3'] = [('1', 25.0, 3.0, 'VCC', 0.6, 0.6), ('2', 26.0, 3.0, 'GND', 0.6, 0.6), ('3', 27.0, 3.0, 'S1', 0.6, 0.6)]
        parts['C4'] = [('1', 25.0, 4.2, 'VCC', 0.6, 0.6), ('2', 26.2, 4.2, 'GND', 0.6, 0.6)]             # (at a connector)
        board(os.path.join(td, 'who.kicad_pcb'), parts)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(os.path.join(td, 'who.kicad_pcb'))
        its = [leg.why for leg in held_first.capacitor_legs(pcb, None, set(pcb.nets))]
        check('5. the capacitor of a supply pin, no other', its == ['C1 at U1.8'], its)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
