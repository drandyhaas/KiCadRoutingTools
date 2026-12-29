#!/usr/bin/env python3
"""A ZONE on a mask layer opens the solder mask like a shape drawn there (py_router/mask_artwork.py).

  python3 tests/test_zones_open_the_mask.py

Boards open the mask with a zone over the contacts of a card's edge or over the copper a heat sink lies on. The router read
the shapes drawn on the mask layers and not the zones there, and laid tracks of any net through such a field, where they ship
bare. KiCad's check says nothing of it: it names the same copper under a rectangle, solder_mask_bridge, and not under a zone,
which is as open in the file for the fab.

1. what is read: the fill as the file has it, the outline of one that is not filled, on one mask layer or both, with paste or
   copper beside it; the nets of the pads that stand in it; one of a part goes with its part; no rule area and no pour;
2. a net that has nothing to do there goes round it on both fronts, told not to keep out of the mask straight on; the net of
   the pad in it goes in; a net with no other way goes through and is named;
3. check_drc counts what lies in it and says that KiCad does not look there; the grade does not take that for a difference;
4. a pour stays out of it where another net lies bare in it;
5. KiCad itself: nothing in its check, an open area in its file for the fab (where kicad-cli is installed).
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in ('py_router', 'py_tools', 'tests', os.path.join('tests', 'stress')):
    sys.path.insert(0, os.path.join(ROOT, _p))

import mask_openings  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from mask_artwork import board_drawn_openings  # noqa: E402
from synth import RoutingBoard  # noqa: E402
from test_openings_drawn_in_the_mask import TOP, foreign, part, rect, walled  # noqa: E402
from test_tracks_keep_off_mask_openings import joined, put, routed  # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail != '' and not ok else ''))
    if not ok:
        FAILS.append(what)


def zone(x, y, w, h, layers='"F.Mask"', filled=0.1, more='', pad='  '):
    """a zone of W by H on LAYERS, its fill smaller all round by FILLED (None: not filled), as KiCad writes one"""
    ring = lambda i: ' '.join(f'(xy {a} {b})' for a, b in (                                                   # noqa: E731
        (x - w / 2 + i, y - h / 2 + i), (x + w / 2 - i, y - h / 2 + i), (x + w / 2 - i, y + h / 2 - i), (x - w / 2 + i, y + h / 2 - i)))
    names = re.findall(r'"([^"]+)"', layers)
    on = [m for n in names for m in (('F.Mask', 'B.Mask') if n == '*.Mask' else (n,))]
    fills = ''.join(f'\n{pad} (filled_polygon (layer "{n}") (island yes) (pts {ring(filled)}))' for n in on) if filled is not None else ''
    return (f'{pad}(zone (net 0) (net_name "") ({"layers" if len(names) > 1 else "layer"} {layers}) (uuid "z{x}{y}{w}{len(names)}") '
            f'(hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.2) {more} (fill yes (thermal_gap 0.5) '
            f'(thermal_bridge_width 0.5))\n{pad} (polygon (pts {ring(0)})){fills})')


RULE = '(keepout (tracks allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed))'


def field(drawn):
    """A from the left to the right; in its straight way a pad of B in a field of bare board, which DRAWN gives"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    b.pad('R4', 20, 17, 'B')
    part(b, 'U1', 20, 12, [('1', 0, 0, 'B', 2, 2, TOP)], [])
    b.items.append(drawn)
    return b


def main():
    work = tempfile.mkdtemp(prefix='krt_zones_')
    try:
        # 1
        b = RoutingBoard(w=60, h=30)
        part(b, 'R1', 5, 5, [('1', 0, 0, 'A', 1, 1, TOP)], [])
        b.pad('J1', 15, 5, 'B', tht=True)
        b.items += [zone(5, 5, 4, 4), zone(15, 5, 4, 4, '"*.Mask"'), zone(25, 5, 4, 4, filled=None), zone(35, 5, 4, 4, '"B.Mask" "B.Paste"'),
                    zone(45, 5, 4, 4, '"F.Cu" "F.Mask"'), zone(5, 20, 4, 4, more=RULE), zone(15, 20, 4, 4, '"F.Cu"'), '  ' + rect(25, 20, 4, 4, kind='gr')]
        part(b, 'U2', 45, 20, [('1', 0, 0, 'C', 1, 1, TOP)], [zone(45, 20, 6, 2, pad='      ').strip()], rot=90)
        file = put(work, 'read', b, 0.2)
        pcb = parse_kicad_pcb(file)

        def read(pcb):
            return [(o.kind, o.owner, o.layer, sorted(pcb.nets[n].name for n in o.nets), [round(v, 1) for v in o.shape.bounds])
                    for o in board_drawn_openings(pcb)]
        want = [('rect', '', 'F.Cu', [], [23, 18, 27, 22]),
                ('zone', '', 'F.Cu', ['A'], [3.1, 3.1, 6.9, 6.9]),
                ('zone', '', 'F.Cu', ['B'], [13.1, 3.1, 16.9, 6.9]), ('zone', '', 'B.Cu', ['B'], [13.1, 3.1, 16.9, 6.9]),
                ('zone', '', 'F.Cu', [], [23, 3, 27, 7]),
                ('zone', '', 'B.Cu', [], [33.1, 3.1, 36.9, 6.9]),
                ('zone', '', 'F.Cu', [], [43.1, 3.1, 46.9, 6.9]),
                ('zone', 'U2', 'F.Cu', ['C'], [42.1, 19.1, 47.9, 20.9])]
        got = read(pcb)
        check('1. the fill, else the outline, on each mask layer it names, with the nets of the pads in it; no rule area, no pour', got == want, got)
        drawn = {o.kind: o for o in board_drawn_openings(pcb)}
        margins = {k: o.grown for k, o in drawn.items()}
        check("1. ...the board's mask margin, which KiCad's check gives a drawn shape, is not a zone's", margins == {'rect': 0.2, 'zone': 0.0}, margins)
        check('1. ...its name', sorted({o.label() for o in drawn.values()}) == [
            'the opening a zone of U2 makes on F.Mask', 'the opening the board draws on F.Mask'], [o.label() for o in drawn.values()])
        moved = parse_kicad_pcb(file)
        moved.footprints['U2'].x += 3
        moved.footprints['U2'].rotation = 0.0
        check('1. ...and a part takes its own along', read(moved)[-1][4] == [47.1, 17.1, 48.9, 22.9], read(moved)[-1])

        # 2
        bare = put(work, 'bare', field(zone(20, 11, 8, 6)))
        a, said = routed(bare, os.path.join(work, 'bare_out.kicad_pcb'))
        from shapely.geometry import LineString, box
        within = [s for s in a.segments if a.nets[s.net_id].name == 'A' and s.layer == 'F.Cu' and LineString(
            [(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2).intersects(box(16.1, 8.1, 23.9, 13.9))]
        check('2. a net goes round the field', joined(a) and not within and not foreign(a), (len(within), len(foreign(a))))
        there = []
        for on in (False, True):
            (_n, _f, _t, res), _said = routed(bare, '', plugin=parse_kicad_pcb(bare), mask_keepouts=on)
            copper = [s for r in res['results'] for s in r.get('new_segments') or []]
            there.append((bool(copper), bool(mask_openings.rows_of(parse_kicad_pcb(bare), copper, []))))
        check('2. ...in the plugin too, and told not to keep out it goes straight on', there == [(True, True), (True, False)], there)
        from route import batch_route
        from check_connected import check_net_connectivity
        with contextlib.redirect_stdout(io.StringIO()):
            batch_route(bare, os.path.join(work, 'own.kicad_pcb'), ['B'], track_width=0.3, clearance=0.15, via_size=0.5, via_drill=0.3,
                        layers=['F.Cu', 'B.Cu'])
        got = parse_kicad_pcb(os.path.join(work, 'own.kicad_pcb'))
        nid = next(i for i, n in got.nets.items() if n.name == 'B')
        check('2. ...the net of the pad in it goes in', check_net_connectivity(
            nid, [s for s in got.segments if s.net_id == nid], [v for v in got.vias if v.net_id == nid], got.pads_by_net[nid], [],
            pcb_data=got)['connected'])
        shut = put(work, 'shut', walled(lambda b: b.items.append(zone(20, 10, 1.4, 3.4))))
        a, said = routed(shut, os.path.join(work, 'shut_out.kicad_pcb'))
        check('2. ...and a net with no other way goes through and is named', joined(a) and 'the opening a zone of the board makes on F.Mask' in said,
              said[-400:])

        # 3
        from check_drc import run_drc
        import kicad_drc_compare as kdc

        def straight(name, drawn):
            b = field(drawn)
            b.seg(3, 10, 37, 10, 'A')
            return put(work, name, b)
        through = straight('through', zone(20, 11, 8, 6))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rows = [r for r in run_drc(through, clearance=0.15) if r['type'] == 'mask-opening']
        check('3. check_drc counts the track in it, as no violation', [(r['accepted'], r['net1'], r['opening_nets'], r.get('zone')) for r in rows]
              == [('mask-opening', 'A', ['B'], True)], rows)
        check("3. ...and says that KiCad's check does not look there", "1 of them in a zone on the mask, which KiCad's check does not look at"
              in out.getvalue(), [ln for ln in out.getvalue().split('\n') if 'mask opening' in ln])
        real = kdc.run_kicad_drc
        kdc.run_kicad_drc = lambda f: (kdc.take_kicad_report({'kicad_version': '10.0.6', 'violations': []}), None)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                d = kdc.compare_board_data(through, clearance=0.15, baseline=bare)['mask_openings']
        finally:
            kdc.run_kicad_drc = real
        check('3. ...and the grade counts it apart, not as a row that KiCad lacks', (d['check_drc_only'], d.get('check_drc_in_zones')) == (0, 1), d)

        # 4
        from pour_last import bared_drawings
        pcb = parse_kicad_pcb(through)
        nets = [{pcb.nets[n].name for n in its} for _shape, its in bared_drawings(pcb, 'F.Cu')]
        check('4. a pour is told of the two nets that lie bare in it', nets == [{'A', 'B'}], nets)

        # 5
        from kicad_oracle import find_kicad_cli
        cli = find_kicad_cli(warn=False)
        if not cli:
            print('  (5 not asked: no kicad-cli)')
        else:
            found = {}
            for name, drawn in (('nothing', ''), ('zone', zone(20, 11, 8, 6)), ('rect', '  ' + rect(20, 11, 8, 6, kind='gr'))):
                board, rep, plots = straight('kicad_' + name, drawn), os.path.join(work, name + '.json'), os.path.join(work, name)
                subprocess.run([cli, 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', rep, board], capture_output=True)
                subprocess.run([cli, 'pcb', 'export', 'gerbers', '-l', 'F.Mask', '-o', plots + os.sep, board], capture_output=True)
                with open(rep, encoding='utf-8') as f:
                    bridges = sum(v['type'] == 'solder_mask_bridge' for v in json.load(f)['violations'])
                gerber = [os.path.join(plots, n) for n in os.listdir(plots) if not n.endswith('.gbrjob')]
                with open(gerber[0], encoding='utf-8') as f:
                    found[name] = (bridges, f.read().count('G36*'))
            areas = found['nothing'][1]
            check('5. KiCad names the track under a rectangle and not under a zone; the fab gets both open',
                  found == {'nothing': (0, areas), 'zone': (0, areas + 1), 'rect': (1, areas + 1)}, found)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
