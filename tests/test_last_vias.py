#!/usr/bin/env python3
"""pad_vias.py: more vias in the pads that lead heat, or a strong supply, into a pour, laid when every pour is there.

A two-layer board with a chip U1 on the front, its exposed pad 4 mm square on GND with one via in its middle, as a route step leaves it, and GND poured on the back.
KiCad's fill is handed in, so that the checks run without a KiCad.

1. the pad gets the grid its size asks for, nine vias 1.2 mm apart, through the one that stands: each wholly on the pad, filled and capped;
2. a track of another net on the back beneath the pad: none nearer to it than the clearance, the others as they were;
3. none where the net is poured on the pad's own layer alone, none without KiCad's fill, none beside the pour, none where the pad has them all;
4. a pad drawn as sixteen panes: each via wholly on a pane;
5. a supply's surface pad of 5 mm that hangs on one via: as many as have the copper of its length, a via of 0.3 mm for 0.73 mm; one of 2.9 mm, or of a signal: none;
6. on record that the chip makes no heat: none;
7. pour_last.py --via-size lays them once its ground is poured, and says it; autoroute hands it the board's via;
8. a hole as far from another net's copper as the board has holes stand, where a narrow ring at the clearance leaves it nearer;
9. none in the pads of a board that has on record that its vias stay off them (#581);
10. a pad that does not fill its box, turned 45 degrees or with a side cut off: as many as stand wholly on its metal near the places of the grid.

    python3 tests/test_last_vias.py
"""
import contextlib
import io
import json
import os
import re
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
import test_2063_thermal_array_same_net_pad_clearance as T                 # noqa: E402
from test_switch_patches import pour                                        # noqa: E402

FAILS = []
SHEET = [(100.5, 100.5), (123.5, 100.5), (123.5, 119.5), (100.5, 119.5)]


def check(name, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + name + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(name)


def main():
    import autoroute as AP
    import pour_guard
    import pour_last
    from circuit_record import save_circuit
    from kicad_parser import parse_kicad_pcb
    from pad_vias import more_vias
    from shapely.geometry import LineString, Point, Polygon, box
    td, real = tempfile.mkdtemp(prefix='last_vias_'), pour_guard.fill_islands
    n = [0]
    layers = ['F.Cu', 'F.Mask']
    via = lambda net, x, y: f'\t(via (at {x} {y}) (size {T.VIA}) (drill {T.DRILL}) (layers "F.Cu" "B.Cu") (net "{net}") (uuid "{T._uid()}"))\n'      # noqa: E731

    def board(pads=None, vias=((T.UX, T.UY),), more='', net='GND', zones=(('GND', 'B.Cu'),), record=None):
        """the file: U1 with PADS (else its exposed pad on NET), vias of NET at VIAS, and pours over the whole board"""
        n[0] += 1
        pads = pads or [T._pad('17', net, 0, 0, T.EP, T.EP, layers)]
        text = (T._HEAD + T._fp('U1', T.UX, T.UY, pads + [T._pad('2', 'SIGB', 2.75, 1.5, 0.5, 0.5, layers)], name='Package_DFN_QFN:QFN-16-1EP_4x4mm')
                + T._fp('TP1', 104, 104, [T._pad('1', 'GND', 0, 0, 1.0, 1.0, layers)]) + T._fp('TP2', 120, 116, [T._pad('1', 'SIGB', 0, 0, 1.0, 1.0, layers)])
                + ''.join(via(net, *at) for at in vias) + more + T._outline([(100, 100), (124, 100), (124, 120), (100, 120)]) + ''.join(pour(z, l, SHEET) for z, l in zones) + ')\n')
        path = T.stage(td, f'b{n[0]}', text)
        if record:
            with contextlib.redirect_stdout(io.StringIO()):
                save_circuit(path, record, by='analyze-power-nets')
        return path

    def run(path, source='kicad_refill', fill=SHEET):
        """(what is said of the pads, the vias of the board after it but for the first ones, the text)"""
        pour_guard.fill_islands = lambda pcb, wanted: ({k: [fill] for k in wanted}, source, '')
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                was = len(parse_kicad_pcb(path).vias)
                said = more_vias(path, T.VIA, T.DRILL)
                return said, parse_kicad_pcb(path).vias[was:], open(path, encoding='utf-8').read()
        finally:
            pour_guard.fill_islands = real
    try:
        pad = box(T.UX - 2, T.UY - 2, T.UX + 2, T.UY + 2)
        said, new, text = run(board())
        at = {(round(v.x - T.UX, 2), round(v.y - T.UY, 2)) for v in new}
        check('1. the grid through the via that stands', said == [{'pad': 'U1.17', 'net': 'GND', 'had': 1, 'laid': 8, 'of': 9}]
              and at == {(i * 1.2, j * 1.2) for i in (-1, 0, 1) for j in (-1, 0, 1)} - {(0, 0)}, f'{said} {sorted(at)}')
        marked = [v for v in re.findall(r'\n\t\(via\b.*?\n\t\)', text, re.S) if '(capping yes)' in v and '(filling yes)' in v]
        check('1. each wholly on the pad, filled and capped', all(pad.covers(Point(v.x, v.y).buffer(v.size / 2 - 1e-6)) for v in new) and len(marked) == 8, f'{len(marked)}')

        track = LineString([(T.UX - 4, T.UY + 1.2), (T.UX + 4, T.UY + 1.2)])
        seg = f'\t(segment (start {T.UX - 4} {T.UY + 1.2}) (end {T.UX + 4} {T.UY + 1.2}) (width 0.2) (layer "B.Cu") (net "SIGB") (uuid "{T._uid()}"))\n'
        said, new, _text = run(board(more=seg))
        check('2. clear of the track beneath, the others as they were', said[0]['laid'] == 5 and all(track.distance(Point(v.x, v.y)) >= 0.1 + 0.2 + T.VIA / 2 - 1e-6 for v in new), f'{said}')

        got = {'on its own layer alone': run(board(zones=(('GND', 'F.Cu'),)))[:2], 'no KiCad': run(board(), source='zone_outlines')[:2],
               'beside the pour': run(board(), fill=[(101, 101), (106, 101), (106, 106), (101, 106)])[:2],
               'all there': run(board(vias=[(T.UX + 1.2 * i, T.UY + 1.2 * j) for i in (-1, 0, 1) for j in (-1, 0, 1)]))[:2]}
        check('3. none where they would lead nowhere, nor where all are there', not any(new for _said, new in got.values()), f'{ {k: s for k, (s, _n) in got.items()} }')

        panes = [T._pad('17', 'GND', -1.5 + i, -1.5 + j, 0.9, 0.9, layers) for i in range(4) for j in range(4)]
        said, new, _text = run(board(pads=panes, vias=((104, 104),)))              # (a via of the ground elsewhere: it is no island)
        its = [box(T.UX - 1.95 + i, T.UY - 1.95 + j, T.UX - 1.05 + i, T.UY - 1.05 + j) for i in range(4) for j in range(4)]
        check('4. panes: one pad, each via wholly on a pane', len(said) == 1 and said[0]['of'] == 9 and len(new) >= 7 and all(
            any(p.covers(Point(v.x, v.y).buffer(v.size / 2 - 1e-6)) for p in its) for v in new), f'{said}')

        def large(w, net):
            return board(pads=[T._pad('1', net, 0, 0, w, 3.0 if w > 3 else 2.0, layers)], net=net, zones=(('GND', 'B.Cu'), (net, 'B.Cu')))
        got = {}
        for what, w, net in (('5 mm', 5.0, 'VCC'), ('2.9 mm', 2.9, 'VCC'), ('a signal', 5.0, 'DATA')):
            path = large(w, net)
            t = open(path, encoding='utf-8').read().replace('"Reference" "U1"', '"Reference" "J1"').replace('Package_DFN_QFN:QFN-16-1EP_4x4mm', 'Connector:Pads')
            open(path, 'w', encoding='utf-8').write(t)
            got[what] = [(s['pad'], s['had'], s['laid'], s['of']) for s in run(path)[0]]
        check("5. a supply's large pad by its copper", got == {'5 mm': [('J1.1', 1, 5, 6)], '2.9 mm': [], 'a signal': []}, f'{got}')
        check('6. on record that it makes no heat: none', run(board(record={'hot_pad': {'none': 'a level shifter'}}))[:2] == ([], []))

        # (a track beneath the middle row, 0.14 mm from its vias' copper: clear of that at 0.13, but 0.24 from their holes, where the board asks 0.25)
        y = T.UY + 0.25 + 0.14 + 0.1
        path = board(more=f'\t(segment (start {T.UX - 4} {y}) (end {T.UX + 4} {y}) (width 0.2) (layer "B.Cu") (net "SIGB") (uuid "{T._uid()}"))\n')
        pro = path[:-len('.kicad_pcb')] + '.kicad_pro'
        d = json.load(open(pro, encoding='utf-8'))
        d['net_settings']['classes'][0]['clearance'] = 0.13
        d['board'].setdefault('design_settings', {}).setdefault('rules', {})['min_hole_clearance'] = 0.25
        json.dump(d, open(pro, 'w', encoding='utf-8'))
        real_size, T.VIA = T.VIA, 0.5
        try:
            said, new, _text = run(path)
        finally:
            T.VIA = real_size
        gaps = sorted(round(abs(v.y - y) - 0.1 - T.DRILL / 2, 3) for v in new)
        check('8. no hole nearer to the track beneath than the board asks', len(new) >= 6 and gaps[0] >= 0.25 - 1e-6, f'{said} {gaps[:4]}')
        path = board()
        pro = path[:-len('.kicad_pcb')] + '.kicad_pro'
        d = json.load(open(pro, encoding='utf-8'))
        d.setdefault('kicad_routing_tools', {})['same_net_pad_clearance'] = 0.2
        json.dump(d, open(pro, 'w', encoding='utf-8'))
        check('9. none in a pad that vias stay off, by the board\'s record', run(path)[1] == [])

        # (3.5 mm square, turned: four places of the grid on it, eight more beside it. And one place on the cut pad, over a track on the back, the other beside its slant)
        turned = T._pad('17', 'GND', 0, 0, 3.5, 3.5, layers).replace('(at 0 0)', '(at 0 0 45)')
        said, new, _text = run(board(pads=[turned], vias=((104, 104),)))
        half = 3.5 / 2 ** 0.5
        metal = Polygon([(T.UX + half, T.UY), (T.UX, T.UY + half), (T.UX - half, T.UY), (T.UX, T.UY - half)])
        check('10. turned 45 degrees: eight and more, each wholly on its metal', len(new) >= 8 and all(metal.covers(Point(v.x, v.y).buffer(v.size / 2 - 1e-6)) for v in new), f'{said}')
        its = [(-1.1, -0.8), (1.1, -0.8), (0.2, 0.8), (-1.1, 0.8)]
        cut = T._pad('17', 'GND', 0, 0, 0.3, 0.3, layers).replace('smd rect', 'smd custom').replace('(uuid', '(options (clearance outline) (anchor rect)) (primitives (gr_poly (pts '
                    + ' '.join(f'(xy {x} {y})' for x, y in its) + ') (width 0) (fill yes))) (uuid')
        x = T.UX - 0.55
        seg = f'\t(segment (start {x} {T.UY - 4}) (end {x} {T.UY + 4}) (width 0.2) (layer "B.Cu") (net "SIGB") (uuid "{T._uid()}"))\n'
        said, new, _text = run(board(pads=[cut], vias=((104, 104),), more=seg))
        metal = Polygon([(T.UX + x, T.UY + y) for x, y in its])
        check('10. a side cut off: one, wholly on its metal', len(new) == 1 and metal.covers(Point(new[0].x, new[0].y).buffer(new[0].size / 2 - 1e-6)), f'{said}')

        path, out = board(vias=((T.UX, T.UY),), zones=()), os.path.join(td, 'out.kicad_pcb')
        pour_guard.fill_islands = lambda pcb, wanted: ({k: [SHEET] for k in wanted}, 'kicad_refill', '')
        argv, log = sys.argv, io.StringIO()
        sys.argv = ['pour_last.py', path, out, '--net', 'GND', '--via-size', str(T.VIA), '--via-drill', str(T.DRILL)]
        try:
            with contextlib.redirect_stdout(log):
                pour_last.main()
        finally:
            sys.argv, pour_guard.fill_islands = argv, real
        told = json.loads(re.search(r'^POUR_LAST: (.*)$', log.getvalue(), re.M)[1])
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
        check('7. the ground step lays them into the ground it has just poured, and says it', {z.layer for z in pcb.zones} == {'F.Cu', 'B.Cu'} and len(pcb.vias) == 9
              and told['vias'] == [{'pad': 'U1.17', 'net': 'GND', 'had': 1, 'laid': 8, 'of': 9}] and '1 + 8 vias of the 9' in log.getvalue(), f'{told} {len(pcb.vias)}')
        asked = []
        ch = SimpleNamespace(cur=None, run=lambda kind, args, tag, parent=None, hold=False: (asked.append(args), ('new', None, None))[1], grade=lambda board, before=None: {'open': 0, 'drc': 0}, end_step=lambda **kw: None)
        AP.pour_ground(ch, {'grounds': ['GND'], 'via': 0.45, 'drill': 0.2}, 'old', None)
        check("7. autoroute hands it the board's via", asked and asked[0][-4:] == ['--via-size', '0.45', '--via-drill', '0.2'], f'{asked}')
    finally:
        pour_guard.fill_islands = real
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
