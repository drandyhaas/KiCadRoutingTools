#!/usr/bin/env python3
"""route_planes.py: a plane on an outer layer keeps out of the openings of other nets' pads in the solder mask.

  python3 tests/test_planes_out_of_the_mask.py

A pour keeps its clearance from a pad, and a library that opens the mask farther than that around it leaves the pour bare in
the opening, a solder bridge away from the pad (KiCad's solder_mask_bridge). The pour laid last asks how far each pad is open
(pour_last.mask_needs); the pour step, whose plane stands while the board is routed, asks the same.

The board: 40 x 30 mm, GND poured on the back and on an inner layer at 0.127 mm. Plated pads: P1 and P2, 2 mm apart, open
0.2 mm past their copper; A 0.135; G1 and G2 are GND's own, G2 open 0.5. Two rings of pads whose openings run together, one
round a pad of GND, G3, one round nothing.

1. the back: cut out round P1's and P2's openings, not round A's, for whose sake the clearance is 0.135, nor round G2;
2. what lies between P1's cut-out and P2's stays pour: it is a way of the ground;
3. the piece inside the ring round G3 is a pour of its own, the one inside the empty ring is none;
4. the inner layer is poured as it was: whole, at 0.127;
5. a board whose pads open no farther than the clearance: poured as it was, to the byte but for the ids;
6. the results a dialog draws the pours from hold the same outlines and cut-outs as the file;
7. a pad so near the board's edge that its cut-out opens to the pour's rim: the outline has the notch, though the pour has no hole
   for it (such a pour was taken for unchanged and written whole);
8. the land of an unplated hole, whose opening reaches farther than the hole keeps free, is cut out, and a spot of bare mask with a
   pad of another net in it; not one with nothing or the ground's own pad in it;
9. the pour laid last likewise, out of such a spot where another net's track passes, and out of a drawing that another net's pour
   reaches into, by the board's mask margin farther; KiCad names none of it (where kicad-cli is installed);
10. a shield's land, the ground bare in one large drawing, keeps its ground beside a track that passes it no nearer than the router
   keeps its own off a drawing, at a corner as at a side, for KiCad names nothing there; one nearer still takes it. (Asked with
   square corners, a track 0.059 mm from the corner of such a land had cost it all of its 30 cm2.)
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read, writer                   # noqa: E402

RING = [(-1, -1), (0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0)]


def main():
    from shapely.geometry import LineString, Point, Polygon, box
    th = lambda ref, net, x, y, s=0.6: (ref, x, y, net, 'th', s, s)                          # noqa: E731
    pads = [th('G1', 'GND', 5, 25), th('G2', 'GND', 35, 5), th('P1', 'P', 10, 10), th('P2', 'P', 12, 10), th('A', 'A', 20, 5), th('G3', 'GND', 15, 20, 0.4)]
    rings = [(f'{r}{k}', x + dx, y + dy) for r, x, y in (('R', 15, 20), ('Q', 28, 20)) for k, (dx, dy) in enumerate(RING)]
    pads += [th(ref, 'R', x, y, 0.8) for ref, x, y in rings]

    def board(path, margins):
        writer()(path, pads, [], w=40, h=30)
        t = open(path, encoding='utf-8').read()
        for ref, m in margins.items():
            k = t.index('(layers "*.Cu" "*.Mask")', t.index(f'"Reference" "{ref}"'))
            t = t[:k] + f'(solder_mask_margin {m}) ' + t[k:]
        open(path, 'w', encoding='utf-8').write(t)

    def poured(src, dst):
        r = subprocess.run([sys.executable, tool('route_planes.py'), src, dst, '--nets', 'GND', 'GND', '--plane-layers', 'B.Cu', 'In1.Cu', '--clearance', '0.127'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('the pour step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
        return read(evidence(dst, 'the poured board')), r.stdout

    with tempfile.TemporaryDirectory(prefix='planes_mask_') as td:
        at = lambda n: os.path.join(td, n + '.kicad_pcb')                                   # noqa: E731
        margins = {'P1': 0.2, 'P2': 0.2, 'A': 0.135, 'G2': 0.5, **{ref: 0.2 for ref, _x, _y in rings}}
        board(at('open'), margins)
        pcb, said = poured(at('open'), at('open_out'))
        back = sorted((z for z in pcb.zones if z.layer == 'B.Cu'), key=lambda z: -Polygon(z.polygon).area)
        main_, more = back[0], back[1:]
        shape = Polygon(main_.polygon, main_.holes)
        cut = [Polygon(h) for h in main_.holes]
        round_ = lambda x, y, r: any(h.covers(Point(x, y).buffer(r, 64)) for h in cut)       # noqa: E731
        check('1. out of the openings, by the clearance where that is enough', round_(10, 10, 0.5) and round_(12, 10, 0.5) and shape.covers(Point(20, 5))
              and shape.covers(Point(35, 5)) and all(z.clearance == 0.135 for z in back) and 'kept out of other nets' in said,
              f'{len(cut)} cut-outs, clearance {[z.clearance for z in back]}')
        check('2. the way between two cut-outs', shape.covers(LineString([(11, 5), (11, 15)]).buffer(0.4)))
        check('3. the pieces', len(more) == 1 and Polygon(more[0].polygon).covers(Point(15, 20).buffer(0.2)) and not shape.covers(Point(15, 20)) and not shape.intersects(Point(28, 20).buffer(0.2)),
              f'{len(back)} pours on the back')
        inner = [z for z in pcb.zones if z.layer == 'In1.Cu']
        check('4. the inner layer', len(inner) == 1 and inner[0].clearance == 0.127 and not inner[0].holes)

        board(at('shut'), {ref: 0.1 for ref in margins})
        pcb2, said = poured(at('shut'), at('shut_out'))
        got = [(z.layer, z.clearance, len(z.holes), len(z.polygon)) for z in pcb2.zones]
        added = lambda n: len(re.findall(r'\(zone', open(at(n + '_out'), encoding='utf-8').read()))   # noqa: E731
        check('5. nothing where none opens past it', sorted(got) == [('B.Cu', 0.127, 0, 4), ('In1.Cu', 0.127, 0, 4)] and added('shut') == 2 and 'kept out' not in said, f'{got}')

        from route_planes import create_plane
        with contextlib.redirect_stdout(io.StringIO()):
            res = create_plane(at('open'), '', ['GND', 'GND'], ['B.Cu', 'In1.Cu'], clearance=0.127, return_results=True, dry_run=True)
        data = next(x for x in res if isinstance(x, list) and x and isinstance(x[0], dict) and 'polygon_points' in x[0])
        key = lambda outline, holes: (round(Polygon(outline, holes).area, 2), len(holes))      # noqa: E731
        check('6. the same for a dialog', sorted(key(z['polygon_points'], z.get('holes') or ()) for z in data if z['layer'] == 'B.Cu')
              == sorted(key(z.polygon, z.holes) for z in back) and all(z['clearance'] == 0.135 for z in data if z['layer'] == 'B.Cu'))

        # 7 to 9
        extra = lambda ref, x, y, pad: (f'  (footprint "x:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y}) (property "Reference" "{ref}" (at 0 0) '    # noqa: E731
                                        f'(layer "F.SilkS") (uuid "{ref}r"))\n    (pad "" {pad} (uuid "{ref}p")))\n')
        spot = 'smd circle (at 0 0) (size 2 2) (layers "B.Mask")'
        more_ = [('H1', 25, 25, 'np_thru_hole circle (at 0 0) (size 3 3) (drill 2.6) (layers "*.Cu" "*.Mask") (solder_mask_margin 0.4)'),
                 ('S1', 12, 25, spot), ('S2', 35, 5, spot), ('S3', 28, 10, spot)]
        pads[:] = [th('G1', 'GND', 5, 25), th('G2', 'GND', 35, 5), th('P1', 'P', 0.9, 10), th('P2', 'P', 12, 25), th('A', 'A', 20, 5)]
        board(at('rim'), {'P1': 0.4})
        text = open(at('rim'), encoding='utf-8').read().rstrip()
        with open(at('rim'), 'w', encoding='utf-8') as f:
            f.write(text[:-1] + ''.join(extra(*m) for m in more_) + ')\n')
        pcb, said = poured(at('rim'), at('rim_out'))
        back = max((z for z in pcb.zones if z.layer == 'B.Cu'), key=lambda z: Polygon(z.polygon).area)
        shape = Polygon(back.polygon, back.holes)
        check("7. the notch in the pour's rim", not shape.intersects(Point(0.9, 10).buffer(0.69)) and shape.covers(Point(3, 10)), f'{len(back.holes)} cut-outs')
        check("8. the land of a bare hole, a spot with another net's pad", not shape.intersects(Point(25, 25).buffer(1.89)) and not shape.intersects(Point(12, 25).buffer(1.0)))
        check("8. ...not one with the ground's own or with none", shape.covers(Point(35, 5).buffer(1.0)) and shape.covers(Point(28, 10).buffer(1.0)))
        # the pour laid last: tracks are there, one of A through the empty spot, on the back
        text = open(at('rim'), encoding='utf-8').read().rstrip()
        a = next(i for i, n in pcb.nets.items() if n.name == 'A')
        with open(at('last'), 'w', encoding='utf-8') as f:
            f.write(text[:-1] + ''.join(f'  (segment (start {p}) (end {q}) (width 0.2) (layer "B.Cu") (net {a}) (uuid "t{k}"))\n' for k, (p, q) in enumerate(
                (('20 5', '25 10'), ('25 10', '32 10'))))
                + '  (gr_rect (start 33 18) (end 37 22) (stroke (width 0) (type solid)) (fill solid) (layer "B.Mask") (uuid "art"))\n'
                f'  (zone (net {a}) (net_name "A") (layer "B.Cu") (uuid "za") (hatch edge 0.5) (priority 1) (connect_pads (clearance 0.127)) (min_thickness 0.1) '
                '(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 31 10) (xy 34 10) (xy 34 19) (xy 31 19))))\n)\n')
        subprocess.run([sys.executable, tool('pour_last.py'), at('last'), at('last_out'), '--net', 'GND'], capture_output=True)
        back = max((z for z in read(evidence(at('last_out'), 'the pour laid last')).zones if z.layer == 'B.Cu'), key=lambda z: Polygon(z.polygon).area)
        shape = Polygon(back.polygon, back.holes)
        check('9. the pour laid last', [shape.intersects(Point(x, y).buffer(r)) for x, y, r in ((25, 25, 1.89), (12, 25, 1.0), (28, 10, 1.0), (35, 5, 1.0))] == [
            False, False, False, True] and not shape.intersects(box(33, 18, 37, 22).buffer(0.049)), 'the drawing' if shape.intersects(box(33, 18, 37, 22)) else '')
        from kicad_oracle import find_kicad_cli
        cli = find_kicad_cli(warn=False)
        if cli:
            import json
            named = {}
            for n in ('rim_out', 'last_out'):
                subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json', '-o', at(n)[:-9] + 'json', at(n)], capture_output=True)
                with open(at(n)[:-9] + 'json', encoding='utf-8') as f:
                    named[n] = [[i['description'] for i in v['items']] for v in json.load(f)['violations'] if v['type'] == 'solder_mask_bridge']
            check('9. KiCad names no pour in an opening', not any(any('Zone' in d for d in its) for v in named.values() for its in v), named)
        else:
            print('SKIP 9. no kicad-cli here')

        # 10
        stroke, wide = 0.12, 0.2
        pads[:] = [th('G1', 'GND', 20, 15), th('G2', 'GND', 36, 5), th('A1', 'A', 3, 3), th('A2', 'A', 37, 27)]

        def land(name, off, corner):
            """the pour laid last on the back, where a land is drawn from (10, 10) to (30, 20) and a track of A passes OFF its edge"""
            far = off + stroke / 2 + wide / 2          # from the drawing's own line to the track's
            k = far / 2 ** 0.5
            ends = ((10 - k - 3, 10 - k + 3), (10 - k + 3, 10 - k - 3)) if corner else ((8, 10 - far), (32, 10 - far))
            board(at(name), {})
            text = open(at(name), encoding='utf-8').read().rstrip()
            with open(at(name), 'w', encoding='utf-8') as f:
                f.write(text[:-1] + '  (gr_poly (pts (xy 10 10) (xy 30 10) (xy 30 20) (xy 10 20)) (stroke (width %s) (type solid)) (fill solid) '
                        '(layer "B.Mask") (uuid "land"))\n  (segment (start %s %s) (end %s %s) (width %s) (layer "B.Cu") (net %s) (uuid "past"))\n)\n'
                        % (stroke, *ends[0], *ends[1], wide, a))
            assert read(at(name)).nets[a].name == 'A', 'BROKEN TEST: the track is not of A'
            subprocess.run([sys.executable, tool('pour_last.py'), at(name), at(name + '_out'), '--net', 'GND'], capture_output=True)
            back = max((z for z in read(evidence(at(name + '_out'), 'the pour')).zones if z.layer == 'B.Cu'), key=lambda z: Polygon(z.polygon).area)
            return Polygon(back.polygon, back.holes)
        board(at('names'), {})
        a = next(i for i, n in read(at('names')).nets.items() if n.name == 'A')
        inner = box(10.5, 10.5, 29.5, 19.5)
        kept = {n: land(n, *how).covers(inner) for n, how in (('past_corner', (0.059, True)), ('at_corner', (0.05, True)), ('at_side', (0.05, False)))}
        check('10. a land keeps its ground beside a track at the distance our own keep', all(kept.values()), kept)
        shape = land('too_near', 0.04, True)
        check('10. ...and loses it to one nearer', not shape.intersects(box(10, 10, 30, 20).buffer(stroke / 2 + 0.049)))
        if cli:
            for n, want in (('past_corner', 0), ('at_side', 0)):
                subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json', '-o', at(n)[:-9] + 'json', at(n + '_out')], capture_output=True)
                with open(at(n)[:-9] + 'json', encoding='utf-8') as f:
                    got = sum(v['type'] == 'solder_mask_bridge' for v in json.load(f)['violations'])
                check('10. KiCad names no bridge there', got == want, (n, got))
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
