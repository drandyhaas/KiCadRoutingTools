#!/usr/bin/env python3
"""The pour model keeps a pour as far from other nets' copper as a clearance rule of the board says, as KiCad's filler does.

`plane_fill_model` tells every step what KiCad will pour: which pads a pour joins, where it falls apart. It took the zone's own clearance and
the net classes, and no `(constraint clearance ..)` rule of the board's `.kicad_dru`, so on a board with one it counted on copper that KiCad does
not pour. One pour, and across it a net with a track, a pad and a via; what KiCad 10.0.6 pours is measured with the model's answer beside it:

1. a rule that binds the pour and that net is all there is: it asks 0.6 for the zone's own 0.2, or 0.1 for it, or 0.1 for a class of 0.5;
2. a rule may bind one kind of copper alone, tracks or pads or vias; the others keep the zone's 0.2;
3. a pad's own clearance goes before the rule;
4. a rule that does not bind the pour (it speaks of two tracks), or of another layer, and a board without a rules file: as before;
5. a `hole_clearance` rule in the place of the board's minimum, round the holes of vias and pads it binds;
6. a pour of another net above this one, by priority: the gap between the two by a rule for zones;
7. a model brought up to later copper is the one a fresh board gives, and the conservative model keeps the rule too.

    python3 tests/test_pour_model_clearance_rules.py
"""
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

from kicad_parser import parse_kicad_pcb                                     # noqa: E402
from plane_fill_model import get_zone_model, trusted_zone_model               # noqa: E402
from synth import RoutingBoard, make_seg                                      # noqa: E402

FAILS = []
CELL = 0.11          # (the model's cells are 0.08 mm here: an edge is known to one of them)


def ok(cond, what):
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def rule(condition, mm, layer='', kind='clearance'):
    return f'(version 1)\n(rule "own"{f" (layer {layer!r})".replace(chr(39), chr(34)) if layer else ""} (condition "{condition}") (constraint {kind} (min {mm}mm)))\n'


def board(folder, name, dru=None, wide=False, pad_own=None, above=False):
    b = RoutingBoard(30, 24)
    b.pad('J1', 4, 6, 'FAR')
    b.pad('H1', 14, 5, 'FAR', sx=1.2, sy=1.2, tht=True)             # (a hole of 0.8)
    b.seg(10, 12, 24, 12, 'FAR', w=0.3)
    b.via(5, 18, 'FAR', size=0.8, drill=0.4)
    b.pad('G1', 28, 3, 'GND')
    b.pad('G2', 28, 21, 'GND')
    text = b.text().rstrip()[:-1]
    if pad_own is not None:
        text = text.replace('"F.Mask") (net 1 "FAR")', f'"F.Mask") (clearance {pad_own}) (net 1 "FAR")', 1)

    def pour(net, uuid, box, priority=0):
        x0, y0, x1, y1 = box
        return (f'  (zone (net {b.net(net)}) (net_name "{net}") (layer "F.Cu") (uuid "{uuid}") (hatch edge 0.5) (priority {priority}) (connect_pads yes (clearance 0.2)) (min_thickness 0.2)\n'
                f'    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3)) (polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))\n')
    text += pour('GND', 'pour', (0.5, 0.5, 29.5, 23.5)) + (pour('FAR', 'above', (12, 11, 20, 13), priority=1) if above else '')
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text + ')\n')
    classes = [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'priority': 2147483647, 'tuning_profile': ''}]
    if wide:
        classes.append({'name': 'Wide', 'clearance': 0.5, 'priority': 0, 'tuning_profile': ''})
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.05, 'min_hole_clearance': 0.05, 'min_copper_edge_clearance': 0.2}}},
                   'net_settings': {'meta': {'version': 5}, 'classes': classes, 'netclass_patterns': [{'netclass': 'Wide', 'pattern': 'FAR'}] if wide else []}}, f)
    if dru:
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write(dru)
    return path


def read(path):
    """The board, the class clearances published on it as a step does"""
    from list_nets import net_clearance_map_by_id
    from plane_fill_model import set_board_net_clearances
    pcb = parse_kicad_pcb(path)
    set_board_net_clearances(pcb, net_clearance_map_by_id(path, {i: n.name for i, n in pcb.nets.items() if n.name}))
    return pcb


def by_model(pcb, conservative=False, y=12.0):
    """(mm the ground stands off the track, the pad, the via, the plated pad) by the model, looked for straight up from each"""
    z = next(z for z in pcb.zones if z.net_name == 'GND')
    m = trusted_zone_model(pcb, z, {}) if conservative else get_zone_model(pcb, z)
    return tuple(next(k * 0.01 for k in range(1, 300) if m.query_component(x, edge - k * 0.01)) for x, edge in ((22.0, 11.85), (4.0, 5.6), (5.0, 17.6), (14.0, 4.4)))


def by_kicad(path):
    """The same by KiCad's own fill; None where there is none that fills from the command line"""
    from kicad_oracle import find_kicad_cli
    cli = os.environ.get('KICAD_CLI') or find_kicad_cli(warn=False)
    if not cli:
        return None
    from shapely.geometry import LineString, Point, Polygon, box
    with tempfile.TemporaryDirectory() as d:
        to = os.path.join(d, 'r.kicad_pcb')
        for e in ('pcb', 'pro', 'dru'):
            if os.path.exists(path[:-3] + e):
                with open(path[:-3] + e, encoding='utf-8') as f, open(to[:-3] + e, 'w', encoding='utf-8') as g:
                    g.write(f.read())
        if subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--save-board', '-o', os.path.join(d, 'r.rpt'), to], capture_output=True).returncode:
            return None
        with open(to, encoding='utf-8') as f:
            text = f.read()
    zone = next(z for z in text.split('(zone')[1:] if '"GND"' in z.split('(polygon')[0])
    fill = [Polygon([(float(x), float(y)) for x, y in re.findall(r'\(xy ([-0-9.]+) ([-0-9.]+)\)', p)]).buffer(0) for p in zone.split('(filled_polygon')[1:]]
    return tuple(round(min(p.distance(s) for p in fill), 3) for s in (LineString([(21, 12), (23, 12)]).buffer(0.15), box(3.6, 5.6, 4.4, 6.4), Point(5, 18).buffer(0.4),
                                                                                          Point(14, 5).buffer(0.6)))


def main():
    pour, zone = "A.Type == 'Zone'", "A.Type == 'Zone' && B.NetName == 'FAR'"
    cases = [
        ('1. a rule that asks more than the zone', dict(dru=rule(zone, 0.6)), (0.6, 0.6, 0.6, 0.6)),
        ('   less than the zone', dict(dru=rule(pour, 0.1)), (0.1, 0.1, 0.1, 0.1)),
        ('   a class alone', dict(wide=True), (0.5, 0.5, 0.5, 0.5)),
        ('   less than a class', dict(dru=rule(pour, 0.1), wide=True), (0.1, 0.1, 0.1, 0.1)),
        ('2. tracks alone', dict(dru=rule(pour + " && B.Type == 'Track'", 0.6)), (0.6, 0.2, 0.2, 0.2)),
        ('   pads alone', dict(dru=rule(pour + " && B.Type == 'Pad'", 0.6)), (0.2, 0.6, 0.2, 0.6)),
        ('   vias alone', dict(dru=rule(pour + " && B.Type == 'Via'", 0.6)), (0.2, 0.2, 0.6, 0.2)),
        ("3. the pad's own 0.4", dict(dru=rule(pour, 0.7), pad_own=0.4), (0.7, 0.4, 0.7, 0.7)),
        ('4. a rule between two tracks', dict(dru=rule("A.Type == 'Track' && B.Type == 'Track'", 0.6)), (0.2, 0.2, 0.2, 0.2)),
        ('   for the other layer', dict(dru=rule(pour, 0.6, layer='B.Cu')), (0.2, 0.2, 0.2, 0.2)),
        ('   no rules file', dict(), (0.2, 0.2, 0.2, 0.2)),
        ("5. 0.7 from a via's hole, 0.2 inside its rim", dict(dru=rule(pour + " && B.Type == 'Via'", 0.7, kind='hole_clearance')), (0.2, 0.2, 0.5, 0.2)),
        ("   0.7 from every hole", dict(dru=rule(pour, 0.7, kind='hole_clearance')), (0.2, 0.2, 0.5, 0.5))]
    with tempfile.TemporaryDirectory() as d:
        for n, (what, kw, asks) in enumerate(cases):
            path = board(d, f'b{n}', **kw)
            got, kicad = by_model(read(path)), by_kicad(path)
            ok(all(abs(a - g) < CELL for a, g in zip(asks, got)), f'{what}: track, pad, via, plated pad {asks}, by the model {tuple(round(g, 2) for g in got)}')
            if kicad is not None:
                ok(all(abs(a - g) < 0.012 for a, g in zip(asks, kicad)), f'   KiCad pours so: {kicad}')

        print('6. another pour above')
        for asks, dru in ((0.2, None), (0.6, rule("A.Type == 'Zone' && B.Type == 'Zone'", 0.6))):
            pcb = read(board(d, f'above{asks}', dru=dru, above=True))
            m = get_zone_model(pcb, next(z for z in pcb.zones if z.net_name == 'GND'))
            off = next(k * 0.01 for k in range(1, 300) if m.query_component(14.0, 11.0 - k * 0.01))
            ok(abs(off - asks) < CELL + 0.05, f'{asks} asked, {off:.2f} by the model')

        print('7. later copper, and the conservative model')
        path = board(d, 'later', dru=rule(pour + " && B.Type == 'Track'", 0.6))
        pcb = read(path)
        by_model(pcb)
        net = next(i for i, n in pcb.nets.items() if n.name == 'FAR')
        pcb.segments.append(make_seg(10, 20, 24, 20, net_id=net, width=0.3))
        z = pcb.zones[0]
        off = next(k * 0.01 for k in range(1, 300) if get_zone_model(pcb, z).query_component(17.0, 19.85 - k * 0.01))
        fresh = read(path)
        fresh.segments.append(make_seg(10, 20, 24, 20, net_id=net, width=0.3))
        same = get_zone_model(fresh, fresh.zones[0])
        now = get_zone_model(pcb, z)
        ok(abs(off - 0.6) < CELL and all(bool(now.query_component(x / 10, y / 10)) == bool(same.query_component(x / 10, y / 10)) for x in range(8, 290, 3) for y in range(8, 230, 3)),
           f'a track laid since stands {off:.2f} off, as on a fresh board')
        got = by_model(read(path), conservative=True)
        ok(got[0] >= 0.6 - 1e-6 and got[1] >= 0.2 - 1e-6 and got[1] < 0.5, f'the conservative model: {tuple(round(g, 2) for g in got)}')
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: the model pours where KiCad does')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
