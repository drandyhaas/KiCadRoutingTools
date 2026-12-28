#!/usr/bin/env python3
"""The copper a part draws is kept clear of by the net of its own pad too, where the pad has a landing beside it (check_drc.graphic_open_nets).

  python3 tests/test_a_parts_drawn_copper_and_its_own_net.py

A connector's footprint may draw a stub of copper from its round ground pin to the middle of its flat ground pad. KiCad gives
drawn copper no net and names every track and via on it, those of the ground too. The router lifted it for the net of the pads
it touches (#908), so a route of the ground ended on that very middle, or stood a via there, and most of the pad was free.

1. which shapes are closed to their pads' net as to the others: a stub to the middle of a flat pad; a tab over one side of a
   drilled pad. Which are not: a tab that covers a flat pad whole, or a drilled one on every layer; a declared net tie's; and
   none while the openings are lifted for a gap's last question. What the graders read (graphic_own_pad_nets) stays;
2. a net is led to such a pad beside the stub, by route.py and by the plugin's call, with the part turned by 45 degrees as
   well, and nothing of it touches the stub, nor stands a clearance off;
3. the vias of its supply stand off it;
4. a net with no other way goes over it all the same, and check_drc says so;
5. KiCad finds nothing on 2's boards, and the contacts on the same board routed with the copper open (where kicad-cli is
   installed).
"""
import contextlib
import copy
import dataclasses
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in ('py_router', 'py_tools', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _p))

import check_drc  # noqa: E402
import mask_openings  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from synth import RoutingBoard  # noqa: E402
from test_tracks_keep_off_mask_openings import joined, put, routed  # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail and not ok else ''))
    if not ok:
        FAILS.append(what)


def part(b, ref, x, y, pads, drawn, rot=0, more=''):
    """a footprint of PADS [(number, x, y, net, sx, sy, drill or None)] with the copper DRAWN [text]; a pin of 1 mm is round"""
    lines = [f'  (footprint "synth:J" (layer "F.Cu") (uuid "{ref}") (at {x} {y} {rot}) {more}',
             f'    (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") (uuid "{ref}r"))']
    for n, px, py, net, sx, sy, drill in pads:
        kind = f'thru_hole {"circle" if sx == 1 else "rect"} (at {px} {py} {rot}) (size {sx} {sy}) (drill {drill}) (layers "*.Cu" "*.Mask")' if drill else (
            f'smd rect (at {px} {py} {rot}) (size {sx} {sy}) (layers "F.Cu" "F.Mask")')
        lines.append(f'    (pad "{n}" {kind} (net {b.net(net)} "{net}") (uuid "{ref}{n}{px}"))')
    b.items.append('\n'.join(lines + ['    ' + d for d in drawn]) + '\n  )')


def line(x1, y1, x2, y2, w, layer='F.Cu'):
    return f'(fp_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width {w}) (type solid)) (layer "{layer}") (uuid "l{x1}{y1}{x2}{y2}{layer}"))'


def tab(x1, y1, x2, y2, layer='F.Cu'):
    return (f'(fp_poly (pts (xy {x1} {y1}) (xy {x2} {y1}) (xy {x2} {y2}) (xy {x1} {y2})) (stroke (width 0) (type solid)) (fill solid) '
            f'(layer "{layer}") (uuid "t{x1}{y1}{x2}{y2}{layer}"))')


def socket(b, x=30, y=10, rot=0):
    """a flat ground pad of 3.8 x 2.8 and a round pin 2.8 left of its middle, the stub of 0.5 from the one's middle to the other's"""
    part(b, 'J1', x, y, [('2', 0, 0, 'A', 3.8, 2.8, None), ('2', -2.8, 0, 'A', 1, 1, 0.6)], [line(0, 0, -2.8, 0, 0.5)], rot)


def ways(rot=0):
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 4, 4, 'A')
    socket(b, rot=rot)
    return b


def nearest(pcb):
    """how near a track or a via of A comes to the copper drawn (0: on it)"""
    from shapely.geometry import LineString, Point
    lines = [(getattr(s, 'graphic', False), s.layer, LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2)) for s in pcb.segments]
    ours = [(layer, shape) for drawn, layer, shape in lines if not drawn] + [(None, Point(v.x, v.y).buffer(v.size / 2)) for v in pcb.vias]
    return round(min([g.distance(o) for drawn, on, g in lines if drawn for layer, o in ours if layer in (None, on)] + [99]), 3)


def main():
    work = tempfile.mkdtemp(prefix='krt_own_copper_')
    try:
        # 1
        def told(name, pads, drawn, **kw):
            b = RoutingBoard(w=40, h=20)
            b.pad('R1', 4, 4, 'A')
            part(b, 'U1', 20, 10, pads, drawn, **kw)
            pcb = parse_kicad_pcb(put(work, name, b))
            return pcb, len(check_drc.graphic_own_pad_nets(pcb)), len(check_drc.graphic_open_nets(pcb))
        flat, pin = ('1', 0, 0, 'A', 2, 2, None), ('1', 0, 0, 'A', 1.2, 1.2, 0.6)
        pcb, own, now = told('stub', [flat], [line(0, 0, -3, 0, 0.4)])
        check('1. a stub to the middle of a flat pad is closed to its net', (own, now) == (1, 0), (own, now))
        with mask_openings.lifted(pcb):
            check('1. ...open for a gap\'s last question', len(check_drc.graphic_open_nets(pcb)) == 1)
        check('1. ...and closed again after it', len(check_drc.graphic_open_nets(pcb)) == 0)
        view = copy.copy(pcb)
        view.segments = [dataclasses.replace(s) for s in pcb.segments]
        check('1. ...on a copy of the board as well, whose pieces are other objects', len(check_drc.graphic_open_nets(view)) == 0
              and len(check_drc.graphic_own_pad_nets(view)) == 1)
        for what, pads, drawn, kw, want in (
                ('a tab over one side of a drilled pad', [pin], [tab(-0.6, -0.6, 0, 0.6)], {}, False),
                ('a tab that covers a flat pad', [flat], [tab(-1, -1, 1, 1)], {}, True),
                ('...or a drilled one on both layers', [pin], [tab(-0.6, -0.6, 0.6, 0.6), tab(-0.6, -0.6, 0.6, 0.6, 'B.Cu')], {}, True),
                ('a declared net tie\'s', [flat, ('2', 4, 0, 'B', 2, 2, None)], [line(0, 0, 4, 0, 0.4)], dict(more='(net_tie_pad_groups "1, 2")'), True)):
            _pcb, own, now = told('shape', pads, drawn, **kw)
            check(f'1. {what}: {"open" if want else "closed"} to it', own > 0 and (now == own if want else now == 0), (own, now))

        # 2
        out = {}
        for rot in (0, 45):
            f = put(work, f'to{rot}', ways(rot))
            out[rot] = f[:-10] + '_out.kicad_pcb'
            a, said = routed(f, out[rot])
            check(f'2. turned by {rot}: led to the pad beside the stub', joined(a) and nearest(a) >= 0.15 - 1e-3, (joined(a), nearest(a), said[-200:]))
        f = put(work, 'front', ways())
        got, _said = routed(f, '', plugin=parse_kicad_pcb(f))
        data = got[3] if isinstance(got, tuple) and len(got) > 3 else {}
        segs = [s for r in data.get('results', []) for s in r.get('new_segments') or ()]
        pcb = parse_kicad_pcb(f)
        pcb.segments = list(pcb.segments) + segs
        check('2. ...by the plugin\'s call as well', bool(segs) and nearest(pcb) >= 0.15 - 1e-3, (len(segs), nearest(pcb)))

        # 3
        poured = ways()
        poured.items.append(f'  (zone (net {poured.net("A")}) (net_name "A") (layer "B.Cu") (uuid "z1") (hatch edge 0.5) (connect_pads (clearance 0.15)) '
                            '(min_thickness 0.2) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 39 1) (xy 39 19) (xy 1 19))))')
        f = put(work, 'poured', poured)
        a, said = routed(f, f[:-10] + '_out.kicad_pcb')
        in_it = [v for v in a.vias if abs(v.x - 30) < 1.9 and abs(v.y - 10) < 1.4]
        check('3. a supply\'s via in the pad stands beside the stub', len(in_it) == 1 and nearest(a) >= 0.15 - 1e-3, (len(in_it), len(a.vias), nearest(a)))

        # 4
        b = RoutingBoard(w=40, h=20)
        b.pad('R1', 4, 4, 'A')
        part(b, 'J1', 20, 10, [('1', 0, 0, 'A', 2, 2, None)], [line(0, 0, -6, 0, 0.5)])
        for x1, y1, x2, y2 in ((13, 9.35, 18.6, 9.35), (18.6, 9.35, 18.6, 8.6), (18.6, 8.6, 21.4, 8.6), (21.4, 8.6, 21.4, 11.4),
                               (13, 10.65, 18.6, 10.65), (18.6, 10.65, 18.6, 11.4), (18.6, 11.4, 21.4, 11.4)):
            b.seg(x1, y1, x2, y2, 'B', w=0.3, locked=True)
        b.seg(17, 10, 23, 10, 'B', w=5, layer='B.Cu', locked=True)
        f = put(work, 'walled', b)
        through = f[:-10] + '_out.kicad_pcb'
        a, said = routed(f, through)
        check('4. walled in so that its way is the stub\'s, a net goes over it', joined(a) and nearest(a) == 0, (joined(a), nearest(a), said[-300:]))
        with contextlib.redirect_stdout(io.StringIO()):
            found = check_drc.run_drc(through, clearance=0.1, quiet=True, print_summary=False)
        named = [r for r in found if r.get('accepted') == 'footprint-own-copper' and r['net1'] == 'A']
        check('4. ...and check_drc names it, as no violation', len(named) > 0 and not [r for r in found if not r.get('accepted')], found[:3])

        # 5
        from kicad_oracle import find_kicad_cli
        cli = find_kicad_cli(warn=False)
        if cli:
            def kicad(board):
                """what it names between the copper drawn and a track or a via"""
                doc = board[:-10] + '_drc.json'
                subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', doc, board], capture_output=True)
                with open(doc, encoding='utf-8') as fh:
                    found = [[i['description'] for i in v['items']] for v in json.load(fh)['violations']]
                return sum(any('of J1 on' in d and not d.startswith(('Pad', 'PTH')) for d in its) and any(d.startswith(('Track', 'Via')) for d in its) for its in found)
            shut, check_drc.own_copper_shut = check_drc.own_copper_shut, lambda pcb: frozenset()
            try:
                f = put(work, 'open', ways())
                routed(f, f[:-10] + '_out.kicad_pcb')
            finally:
                check_drc.own_copper_shut = shut
            got = [kicad(p) for p in (out[0], out[45], f[:-10] + '_out.kicad_pcb')]
            check('5. KiCad finds nothing where the stub was kept clear of, and the contacts where it was not', got[:2] == [0, 0] and got[2] > 0, got)
        else:
            print('SKIP 5. no kicad-cli here')
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print('\n' + ('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
