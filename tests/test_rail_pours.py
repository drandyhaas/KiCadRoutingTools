#!/usr/bin/env python3
"""A supply's track that stayed narrower than it can be of use gets a pour of its own net beside it, laid with the last ground
(rail_pours, called by pour_last.py).

  python3 tests/test_rail_pours.py

The board: 40 x 30 mm, two layers, GND poured on the back before the routing. VBUS runs 0.4 mm wide on the front from a pad 2 mm
wide to one of 3, a signal close beside it on one side, nothing on the other.

1. the last step lays one pour of VBUS on the front, 2 mm wide along the track, above the ground laid with it, which keeps out of
   it; and the fill reaches the free side and not the signal's;
2. none for a track as wide as it can be of use, for a signal's, for one between two neighbours that leave it no room, nor on the
   back, whose ground was there first and stays whole;
3. a pour of another supply on the front is not cut: the new one keeps its distance;
4. a ground pad whose only way out runs beside the track keeps it: no pour there. CONTROL: laid all the same it parts the pad;
5. every pour of the last step carries a name, read back from the board, and the finishing step reads the board without them: finished
   again, it keeps its tracks and lays no via where one, wide on the other layer, comes through beside the new pour. CONTROL: with
   another pour of the net there it does.
6. a chip senses VBUS by a line of its own, held in a `sense:` group: no pour along that one, and the track's own pour meets it at
   its first pad alone.
"""
import contextlib
import io
import json
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
from run_utils import check, evidence                                   # noqa: E402
from synth import RoutingBoard                                          # noqa: E402
from kicad_parser import parse_kicad_pcb, pour_zones                    # noqa: E402
import pour_last                                                        # noqa: E402
import rail_pours                                                       # noqa: E402
import switch_patches                                                   # noqa: E402

PY, LAST, ROUTE = [sys.executable, '-X', 'utf8'], *(os.path.join(ROOT, 'py_router', f) for f in ('pour_last.py', 'route.py'))
GAP, fails = 0.1, []


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def pour(b, net, layer, x0, y0, x1, y1):
    b.items.append(f'  (zone (net {b.net(net)}) (net_name "{net}") (layer "{layer}") (uuid "synth-{net}-{layer}") (hatch edge 0.5) (connect_pads yes (clearance {GAP})) (min_thickness 0.2)\n'
                   f'    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3)) (polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))')


def board(w=0.4, beside=((9.6, 0.2),), other=False, shut=False, layer='F.Cu', net='VBUS'):
    """NET on LAYER from J1 to F1, W wide; BESIDE: the signals along it, (y, width); OTHER: a pour of V33 beside it; SHUT: a ground pad whose way out runs along it"""
    b = RoutingBoard(w=40, h=30)
    pour(b, 'GND', 'B.Cu', 1, 1, 39, 29)
    b.pad('J1', 5, 10, net, sx=2.0, sy=2.0, tht=layer != 'F.Cu')
    b.pad('F1', 25, 10, net, sx=3.0, sy=3.0, tht=layer != 'F.Cu')
    b.seg(5, 10, 25, 10, net, w=w, layer=layer)
    b.pad('U2', 35, 20, 'GND')
    b.via(35, 22, 'GND')
    b.seg(35, 20, 35, 22, 'GND', w=0.3)
    for y, wide in beside:                                      # (at the clearance from the track)
        b.seg(6.5, y, 23, y, 'DATA', w=wide, layer=layer)
    if other:
        pour(b, 'V33', 'F.Cu', 12, 10.6, 18, 14)
    if shut:
        b.pad('U1', 15, 12, 'GND')
        b.seg(13, 14, 17, 14, 'WALL', w=0.1)                    # (U1's ground runs out between the wall and the line, to both sides)
        for x in (13, 17):
            b.seg(x, 14, x, 10.8, 'WALL', w=0.1)
    return b


def last(b, td, name):
    """({(net, layer): [zone]} of the pours after the last step, what it says, the board)"""
    src, out = (os.path.join(td, f'{name}{e}.kicad_pcb') for e in ('', '_out'))
    with open(src, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(src[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': GAP}}}, 'net_settings': {'classes': [{'name': 'Default', 'clearance': GAP, 'track_width': 0.2}]}}, f)
    r = check(PY + [LAST, src, out, '--net', 'GND'], accept=True)
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(evidence(out))
    at = {}
    for z in pour_zones(p.zones):
        at.setdefault((z.net_name, z.layer), []).append(z)
    return at, json.loads(re.search(r'^POUR_LAST: (.*)$', r.stdout, re.M)[1]), p


def box(z):
    xs, ys = zip(*z.polygon)
    return tuple(round(v, 2) for v in (min(xs), min(ys), max(xs), max(ys)))


def main():
    from shapely.geometry import Polygon
    with tempfile.TemporaryDirectory(prefix='pours_') as td:
        # 1
        at, said, _p = last(board(), td, 'plain')
        own, ground = at.get(('VBUS', 'F.Cu'), []), at[('GND', 'F.Cu')]
        x0, y0, x1, y1 = box(own[0]) if own else (0, 0, 0, 0)
        ok(len(own) == 1 and (y0, y1) == (9.0, 11.0) and x0 <= 5 and x1 >= 25 and own[0].priority > ground[0].priority and said['supplies'] == {'VBUS': ['F.Cu']},
           f"1. a pour 2 mm wide along the track, above the ground -- {[box(z) for z in own]}, {said['supplies']}")
        # 2
        none = {'as wide as it can be of use': board(w=2.0, beside=()), "a signal's": board(net='CLOCK'), 'between two neighbours': board(beside=((9.3, 0.8), (10.7, 0.8))),
                'on the back, over the ground that was there first': board(layer='B.Cu', beside=())}
        for name, b in none.items():
            at, said, _p = last(b, td, name.split()[0] + str(len(name)))
            ok(not said['supplies'] and not any(n not in ('GND',) for n, _l in at) and ('GND', 'F.Cu') in at, f'2. none: {name} -- {sorted(at)}')
        # 3
        at, _said, _p = last(board(other=True), td, 'other')
        own, v33 = at[('VBUS', 'F.Cu')], at[('V33', 'F.Cu')]
        far = min(Polygon(z.polygon).distance(Polygon(v33[0].polygon)) for z in own)
        ok(box(v33[0]) == (12, 10.6, 18, 14) and far >= GAP and max(box(z)[3] for z in own) == 11.0, f"3. beside another supply's pour, {far:.3f} mm from it -- {[box(z) for z in own]}")
        # 4
        at, said, p = last(board(beside=(), shut=True), td, 'shut')
        ids = {n.name: i for i, n in p.nets.items()}
        whole = lambda zones: switch_patches._pieces(p, zones, {ids['GND']})[ids['GND']]                   # noqa: E731
        ok(whole([]) == 1 and not any(box(z)[0] < 15 < box(z)[2] for z in at.get(('VBUS', 'F.Cu'), [])), f"4. the ground pad keeps its way -- {said['supplies']}")
        with contextlib.redirect_stdout(io.StringIO()):
            p = parse_kicad_pcb(os.path.join(td, 'shut_out.kicad_pcb'))
        p.zones = [z for z in p.zones if z.net_name == 'GND']
        real, parts_none = switch_patches.lay, []
        switch_patches.lay = lambda pcb, done, pours, above, *rows: done.laid.extend(rows) or parts_none
        try:
            forced = rail_pours.pours(p, ['F.Cu'], os.path.join(td, 'shut_out.kicad_pcb'))[0]
        finally:
            switch_patches.lay = real
        ok(forced and whole([]) == 1 and switch_patches._pieces(p, forced, {ids['GND']})[ids['GND']] > 1, f'4. ...and laid all the same it parts the pad -- {[box(z) for z in forced]}')

        # 5
        b = board(w=0.3)                                        # (thin on the front as far as the via, for a signal lies beside it; then 2 mm wide on the back)
        b.items = [i for i in b.items if '(end 25 10)' not in i]
        b.seg(5, 10, 18, 10, 'VBUS', w=0.3)
        b.via(18, 10, 'VBUS')
        b.seg(18, 10, 18, 20, 'VBUS', w=0.3, layer='B.Cu')
        b.pad('F2', 18, 20, 'VBUS', sx=2.0, sy=2.0, tht=True)
        pour(b, 'VBUS', 'F.Cu', 3, 11.2, 7, 13)                 # (one of its own that was there before, away from the via)

        def copper(path):
            with contextlib.redirect_stdout(io.StringIO()):
                p = parse_kicad_pcb(evidence(path))
            return p, sorted([s.layer, *sorted([(s.start_x, s.start_y), (s.end_x, s.end_y)]), round(s.width, 4)] for s in p.segments), sorted((v.x, v.y) for v in p.vias)

        def look(name, to):
            check(PY + [ROUTE, os.path.join(td, name + '.kicad_pcb'), os.path.join(td, to + '.kicad_pcb'), '--rails-only', '--power-nets', 'VBUS', '--power-nets-widths', '0.3',
                        '--track-width', '0.1', '--clearance', str(GAP)], accept=True)
            return copper(os.path.join(td, to + '.kicad_pcb'))
        for f, text in (('one.kicad_pcb', b.text()), ('one.kicad_pro', json.dumps({'net_settings': {'classes': [{'name': 'Default', 'clearance': GAP, 'track_width': 0.2}]}}))):
            with open(os.path.join(td, f), 'w', encoding='utf-8') as out:
                out.write(text)
        _p, tracks, vias = look('one', 'wide')
        check(PY + [LAST, os.path.join(td, 'wide.kicad_pcb'), os.path.join(td, 'two.kicad_pcb'), '--net', 'GND'], accept=True)
        p = copper(os.path.join(td, 'two.kicad_pcb'))[0]
        again, named = look('two', 'three'), sorted((z.net_name, z.layer, z.name) for z in p.zones)
        ok(named == [('GND', 'B.Cu', ''), ('GND', 'F.Cu', pour_last.GROUND), ('VBUS', 'F.Cu', ''), ('VBUS', 'F.Cu', pour_last.BESIDE)]
           and again[1:] == (tracks, vias), f'5. finished again: the same copper -- {named}, {again[1:]}, {tracks}, {vias}')
        text = open(os.path.join(td, 'two.kicad_pcb'), encoding='utf-8').read()
        with open(os.path.join(td, 'two.kicad_pcb'), 'w', encoding='utf-8') as out:
            out.write(text.replace(pour_last.BESIDE, 'a sheet'))
        ok(len(look('two', 'sheet')[2]) > len(vias), '5. ...and with another pour of the net, more vias')

        # 6
        b, own = board(), '11111111-0000-0000-0000-000000000001'
        b.pad('U9', 5, 24, 'VBUS', sx=0.5, sy=0.5)
        b.seg(5, 10, 5, 24, 'VBUS', w=0.15, uid=own)
        b.items.append(f'  (group "sense:J1.1" (uuid "22222222-0000-0000-0000-000000000001") (members "{own}"))')
        at, said, p = last(b, td, 'sensed')
        its = [box(z) for z in at.get(('VBUS', 'F.Cu'), [])]
        ok(its and all(z[3] <= 11.0 for z in its) and [s.reason for s in p.sense_branches] == [None], f'6. a line that senses the net gets none -- {its}, {[s.reason for s in p.sense_branches]}')
    print(f'{len(fails)} FAILED' if fails else 'PASSED')
    sys.exit(bool(fails))


if __name__ == '__main__':
    main()
