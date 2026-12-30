#!/usr/bin/env python3
"""The ground of the layers is tied where that gains something, and nowhere else (ground_ties).

A finished board has its ground poured on every layer, joined at the ground's own pads alone. A field of it that holds no pad is dropped by KiCad's fill, and
the current that comes back under a signal has a long way round where the signal changes its layer.

The boards: 60 x 40 mm, two layers, GND poured on both, a ground pad at the left edge joined to the back by a via.

  1. a field that a track rings holds no pad: it gets one via, in the field, and the ground's fill keeps it then;
  1b. over an island of the back that stands 0.02 mm from the rest of the ground there, as the fill's least width parts them, it gets none: no pad reaches that island
     either, and the two would hang on their via alone. With a track of the ground from the island to the rest, or where the two touch, it gets its via;
  2. a signal that changes its layer far from every tie gets one near that place; with a tie there already it gets none;
  3. a stretch of ground 40 mm long hangs loose at its end: a via no farther than the pitch from any of it; with --pitch 0 none;
  4. nothing is laid: on a pad, in another net's copper, where a via's hole would come too near to it, where a pour of another net on the third layer would be
     parted; on a board with the ground on one layer, which says so;
  5. the board that comes out is the one that went in, with the vias. (In a chain they are laid by the ground's last step: test_the_ground_of_the_board_to_ship)

    python3 tests/test_ground_ties.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
from run_utils import evidence, tool                                     # noqa: E402
from test_circuit_record import pad, parse, part                         # noqa: E402
import test_circuit_record                                               # noqa: E402
import ground_ties                                                       # noqa: E402

FAILS = []
CLEAR = 0.2


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def track(x0, y0, x1, y1, net, layer='F.Cu', width=0.25):
    return f'\t(segment (start {x0} {y0}) (end {x1} {y1}) (width {width}) (layer "{layer}") (net "{net}"))\n'


def via(x, y, net, size=0.6, drill=0.3):
    return f'\t(via (at {x} {y}) (size {size}) (drill {drill}) (layers "F.Cu" "B.Cu") (net "{net}"))\n'


def pour(net, layer, box=(0.3, 0.3, 59.7, 39.7), priority=0):
    x0, y0, x1, y1 = box
    return (f'\t(zone (net "{net}") (layer "{layer}") (hatch edge 0.5)' + (f' (priority {priority})' if priority else '')
            + f'\n\t\t(connect_pads (clearance {CLEAR}))\n\t\t(min_thickness 0.25)\n\t\t(fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))\n'
            f'\t\t(polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1})))\n\t)\n')


def board(td, name, more, layers=('F.Cu', 'B.Cu')):
    """test_circuit_record's board, 60 x 40 mm, with the copper MORE; a ground pad J1 at the left edge with its via"""
    path = test_circuit_record.board(td, name, [part('J1', 2, 20, [pad(1, 0, 0, 'GND', (1, 1)), pad(2, 0, 3, 'SIG'), pad(3, 0, 6, '+5V')])] + more)
    text = open(path, encoding='utf-8').read()
    assert text.count('(end 30 20)') == 1 and text.count('(0 "F.Cu" signal)') == 1
    text = text.replace('(end 30 20)', '(end 60 40)')
    if len(layers) > 2:
        text = text.replace('(0 "F.Cu" signal)', '(0 "F.Cu" signal) ' + ' '.join(f'({4 + 2 * k} "{l}" signal)' for k, l in enumerate(layers[1:-1])))
    open(path, 'w', encoding='utf-8', newline='\n').write(text)
    return path


def fill(path):
    """{(net, layer): [polygon without a hole]}: what KiCad fills on the board of the file PATH, every field of it: the zone less the other copper at its clearance"""
    import shapely
    from geometry_utils import via_on_layer
    from shapely.geometry import LineString, Point, Polygon, box
    pcb, out = parse(path), {}
    zones = sorted(pcb.zones, key=lambda z: -(z.priority or 0))
    for n, z in enumerate(zones):
        off = [box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2) for f in pcb.footprints.values()
               for p in f.pads if p.net_id != z.net_id and (z.layer in p.layers or '*.Cu' in p.layers)]
        off += [LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2) for s in pcb.segments if s.layer == z.layer and s.net_id != z.net_id]
        off += [Point(v.x, v.y).buffer(v.size / 2) for v in pcb.vias if v.net_id != z.net_id and via_on_layer(v, z.layer)]
        off += [Polygon(o.polygon) for o in zones[:n] if o.layer == z.layer and o.net_id != z.net_id]
        left = Polygon(z.polygon).difference(shapely.union_all(off).buffer(CLEAR + 0.01) if off else Point())
        for g in getattr(left, 'geoms', [left]):
            # (KiCad's own rings have no holes: here the piece is cut at each)
            cuts = [LineString([(Polygon(r).centroid.x, -1), (Polygon(r).centroid.x, 41)]) for r in g.interiors]
            pieces = [g]
            for c in cuts:
                pieces = [q for p in pieces for q in shapely.ops.split(p, c).geoms]
            out.setdefault((z.net_name, z.layer), []).extend([list(q.exterior.coords)[:-1] for q in pieces if q.area > 0.05])
    return out


def tied(path, pitch=20.0, filled=None):
    """(the vias laid, what is said) for the board of the file PATH, on the fill of `fill`, or FILLED"""
    import kicad_exact_fill
    import shapely.ops                                                   # noqa: F401
    real, fills = kicad_exact_fill.refill_islands_ex, filled or fill(path)
    kicad_exact_fill.refill_islands_ex = lambda *a, **k: (fills, SimpleNamespace(ok=True, why=lambda: ''))
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            return ground_ties.ties(parse(path), path, 0.6, 0.3, pitch)
    finally:
        kicad_exact_fill.refill_islands_ex = real


def at(said, kind=None):
    return [(t['x'], t['y']) for t in said['ties'] if kind in (None, t['kind'])]


GROUND = [pour('GND', 'F.Cu'), pour('GND', 'B.Cu'), via(3.2, 20, 'GND'), track(2, 20, 3.2, 20, 'GND')]
RING = [track(2, 23, 15, 23, 'SIG'), track(15, 23, 15, 10, 'SIG'), track(15, 10, 35, 10, 'SIG'), track(35, 10, 35, 30, 'SIG'), track(35, 30, 15, 30, 'SIG'), track(15, 30, 15, 23, 'SIG')]
#: a signal that goes down at (50, 20), 47 mm from the ground's own via, and on along the back
TURN = [track(2, 23, 5, 20, 'SIG'), track(5, 20, 50, 20, 'SIG'), via(50, 20, 'SIG'), track(50, 20, 50, 35, 'SIG', 'B.Cu')]


def main():
    from kicad_oracle import find_kicad_cli
    with tempfile.TemporaryDirectory(prefix='ground_ties_') as td:
        print('1. a field that holds no pad')
        src = board(td, 'field', GROUND + RING)
        vias, said = tied(src, pitch=0)
        ok('one via for it', len(at(said, 'field')) == 1 and len(vias) == len(said['ties']), said['ties'])
        ok('in the field, near its middle', all(abs(x - 25) < 3 and abs(y - 20) < 3 for x, y in at(said, 'field')), at(said, 'field'))
        ok('that says how much ground it keeps', all(330 < t['mm2'] < 400 and t['layer'] == 'F.Cu' for t in said['ties'] if t['kind'] == 'field'), said['ties'])
        ok('and the run says so in words', 'keep' in ground_ties.in_words(said) and 'that the fill would drop' in ground_ties.in_words(said), ground_ties.in_words(said))
        print('1b. over an island that no pad reaches')

        def over_an_island(gap, more=()):
            """the ties of the field with the back's ground in two, GAP mm apart: an island under nearly all of it, and the rest round that"""
            from shapely.geometry import Polygon, box
            path = board(td, f'island{gap}{len(more)}', GROUND + RING + list(more))
            rest, isle, its = box(0.3, 0.3, 59.7, 39.7), box(15.6, 10.6, 34.4, 29.4), []
            for part_ in (box(0, 0, 25, 40), box(25, 0, 60, 40)):       # (without a hole, as KiCad's rings are)
                its += [part_.intersection(rest).difference(isle.buffer(gap, join_style='mitre'))]
            return at(tied(path, pitch=0, filled={**fill(path), ('GND', 'B.Cu'): [list(Polygon(g).exterior.coords)[:-1] for g in (*its, isle)]})[1], 'field')
        got = over_an_island(0.02), over_an_island(0.02, [track(25, 20, 45, 20, 'GND', 'B.Cu')]), over_an_island(0.0)
        ok('0.02 mm from the rest: no via, for it would tie two that hang on nothing', not got[0], got)
        ok('...one with a track of the ground from it to the rest, and one where the two touch', [len(q) for q in got[1:]] == [1, 1], got)
        print('2. where a signal changes its layer')
        src2 = board(td, 'turn', GROUND + TURN)
        vias, said = tied(src2, pitch=0)
        near = at(said, 'turn')
        ok('one via near that place', len(near) == 1 and (near[0][0] - 50) ** 2 + (near[0][1] - 20) ** 2 < 4 ** 2, said['ties'])
        ok('for that signal, from a long way to a short one', all(t['for'] == 'SIG' and t['was_mm'] >= 15 and t['now_mm'] <= 4 for t in said['ties']), said['ties'])
        _v, said = tied(board(td, 'turn_tied', GROUND + TURN + [via(51.5, 18, 'GND')]), pitch=0)
        ok('none where a tie stands there already', not said['ties'], said['ties'])
        cut = ground_ties.Break('gap', 1, (30.0, 20.0), [('F.Cu', 0, 0)], [('F.Cu', 900, 0)])
        one_end = SimpleNamespace(node=lambda c: c[1] if c[1] < 100 else None, ways=ground_ties._kernels().CopperWays([np.ones((9, 9), np.int32)], 0.2, [], [], 1.0))
        ok('a cut so long that one end lies outside the square it is read in: as far round as is looked at', ground_ties.Square.way(one_end, cut, True, 20.0) == (20.0, []))
        print('3. a stretch that hangs loose')
        src3 = board(td, 'loose', GROUND)
        _v, said = tied(src3)
        its = at(said, 'loose end') + [(3.2, 20)]
        far = max(min(((x - a) ** 2 + (y - b) ** 2) ** 0.5 for a, b in its) for x in range(1, 60, 2) for y in range(1, 40, 2))
        ok('ties for it alone, none of its ground farther than the pitch and a little from one', set(t['kind'] for t in said['ties']) == {'loose end'} and far < 23, (round(far, 1), its))
        ok('and no more than that asks', len(said['ties']) <= 8, len(said['ties']))
        ok('none with --pitch 0', not tied(src3, pitch=0)[1]['ties'])
        near = lambda said: max(min(((x - a) ** 2 + (y - b) ** 2) ** 0.5 for a, b in at(said) + [(3.2, 20)]) for x in range(1, 60, 2) for y in range(1, 40, 2))             # noqa: E731
        from circuit_record import save_circuit
        told = board(td, 'told_fast', GROUND)
        save_circuit(told, {'fast_line': [{'nets': ['SIG'], 'mhz': 1000, 'why': 'a test'}]}, by='a test')
        _v, fast = tied(told, pitch=None)
        ok('with a fast line on record: a twentieth of its wave in the board, and the run says so', 5 < near(fast) < 8 and '7.1 mm' in fast['pitch'] and '1000 MHz' in fast['pitch'],
           (round(near(fast), 1), fast.get('pitch')))
        told = board(td, 'told', GROUND)
        save_circuit(told, {'fast_line': [{'nets': ['SIG'], 'mhz': 250, 'why': 'a test'}, {'nets': ['+5V'], 'rise_ns': 0.7, 'why': 'a test'}]}, by='a test')
        _v, rec = tied(told, pitch=None)
        ok('by the highest of several: 0.7 ns are 500 MHz', '14.1 mm' in rec.get('pitch', '') and 'on record' in rec['pitch'] and near(said) > near(rec) > near(fast), rec.get('pitch'))
        ok('without one as ever', 'pitch' not in tied(src3, pitch=None)[1] and at(tied(src3, pitch=None)[1]) == at(said))
        print('4. where none may stand')
        # (the field full of another net's pads, 0.9 mm apart: no room for a via of 0.6 between them)
        full = [part('U1', 16, 11, [pad(1 + i + 20 * j, i * 0.95, j * 0.95, 'SIG' if (i + j) % 2 else '+5V') for i in range(20) for j in range(20)])]
        _v, said = tied(board(td, 'full', GROUND + RING + full), pitch=0)
        ok('no via between pads that leave no room', not said['ties'], said['ties'])
        # (0.14 mm from a track, at a clearance of 0.13: near enough for the copper of a via of 0.5 / 0.3, not for its hole, which asks for 0.25)
        beside = board(td, 'beside', GROUND + [track(10, 19.985, 40, 19.985, 'SIG')])
        pro = beside[:-len('.kicad_pcb')] + '.kicad_pro'
        d = json.load(open(pro, encoding='utf-8'))
        d['net_settings']['classes'][0]['clearance'], d['board']['design_settings']['rules']['min_hole_clearance'] = 0.13, 0.25
        json.dump(d, open(pro, 'w', encoding='utf-8'))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse(beside)
            may = ground_ties.ViaPlaces.of_board(pcb, beside, 0.5, 0.3)
            gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
            got = [may.open(gnd, 25.0, y) for y in (20.4, 20.5, 20.6)]
        ok('none whose hole comes nearer to a track than the board\'s rule', got == [False, False, True], got)
        # (a third layer with a supply in strips 0.5 mm wide, 0.2 apart, from pad to pad under the whole field: wherever a via stood it would cut one through)
        strips = [pour('+5V', 'In1.Cu', (16, 10.4 + 0.7 * k, 34, 10.9 + 0.7 * k)) for k in range(28)]
        feeds = [part(f'C{2 * k + (x > 20)}', x, 10.65 + 0.7 * k, [pad(1, 0, 0, '+5V', (0.4, 0.4)).replace('"F.Cu" "F.Mask" "F.Paste"', '"In1.Cu"')])
                 for k in range(28) for x in (16.4, 33.6)]
        four = ('F.Cu', 'In1.Cu', 'B.Cu')
        _v, said = tied(board(td, 'strips', GROUND + RING + strips + feeds, four), pitch=0)
        ok('none that parts a pour of another net', not said['ties'], said['ties'])
        one = [q for q in GROUND if '"B.Cu")' not in q or 'zone' not in q]
        vias, said = tied(board(td, 'one', one + RING))
        ok('none with the ground on one layer, and that is said', not vias and said['left'] == 'no ground is poured on two layers', said)
        print('4b. a second look')
        # (a signal beside each tie's likely place, a field too small for a tie of its own, a supply under it all that every tie makes a hole in)
        small = [track(42, 24, 45, 24, 'SIG'), track(45, 24, 45, 27, 'SIG'), track(45, 27, 42, 27, 'SIG'), track(42, 27, 42, 24, 'SIG')]
        near_ = [track(5, 20.6, 49, 20.6, '+5V', width=0.2), track(22, 12, 28, 28, 'SIG', 'B.Cu')]
        supply = [pour('+5V', 'In1.Cu')] + [part('C1', 50, 5, [pad(1, 0, 0, '+5V').replace('"F.Cu" "F.Mask" "F.Paste"', '"In1.Cu"')])]
        for name, more, lays in (('two layers', RING + TURN + small, ('F.Cu', 'B.Cu')), ('three', RING + TURN + small + near_ + supply, ('F.Cu', 'In1.Cu', 'B.Cu'))):
            first, said = tied(board(td, 'once_' + str(len(lays)), GROUND + more, lays))
            laid = [via(v.x, v.y, 'GND').replace('(drill 0.3)', '(drill 0.3) (free yes)') for v in first]
            _v, twice = tied(board(td, 'twice_' + str(len(lays)), GROUND + more + laid, lays))
            ok(f'{name}: {len(first)} ties, and none when the board is read with them', len(first) > 5 and not twice['ties'], twice['ties'])
        gained, real = [], ground_ties.Ground.returns
        ground_ties.Ground.returns = lambda self, *a: gained.append(-len(self.vias)) or real(self, *a) or gained.append(gained.pop() + len(self.vias))
        try:
            tied(board(td, 'rounds', GROUND + RING + TURN))
        finally:
            ground_ties.Ground.returns = real
        ok('the return currents are asked until none gains a tie more', gained[0] > 0 and gained[-1] == 0, gained)
        import kicad_exact_fill                                          # noqa: F401
        with contextlib.redirect_stdout(io.StringIO()):
            path = board(td, 'read', GROUND + TURN + small + supply + [via(30, 30, 'GND').replace('(drill 0.3)', '(drill 0.3) (free yes)'), via(12, 30, 'GND')], ('F.Cu', 'In1.Cu', 'B.Cu'))
            pcb = parse(path)
            gnd, five = (next(i for i, n in pcb.nets.items() if n.name == name) for name in ('GND', '+5V'))
            cu = ground_ties.Copper(pcb, fill(path), ['GND'])
            of = lambda x, y, layer='In1.Cu': int(cu.fill[layer][int((x - cu.x0) / cu.h), int((y - cu.y0) / cu.h)])                                 # noqa: E731
            hole = of(30, 30), of(30.45, 30), of(12, 30)
            ground = ground_ties.Ground(pcb, cu, ground_ties.ViaPlaces.of_board(pcb, path, 0.6, 0.3), {gnd})
            ground.fields()
            on = lambda x, y: int(cu.at['F.Cu'][int((x - cu.x0) / cu.g), int((y - cu.y0) / cu.g)])                                                # noqa: E731
            was, gone, back = on(44, 26), of(44, 26, 'F.Cu'), ground.back
            laid = ground.via(43.5, 25.5, gnd, {'for': '', 'kind': 'turn'})
        ok('the hole of a tie in the supply under it is no cut in the supply, that of another via is one', hole == (five, five, 0), hole)
        ok('a field too small for a tie of its own that one goes through is ground again, and the tie is on every layer',
           (was, laid, on(44, 26)) == (0, True, gnd) and list(ground.barrels[-1][3]) == ['F.Cu', 'In1.Cu', 'B.Cu'], (was, laid, on(44, 26), ground.barrels[-1]))
        ok('...in what is read of the fill too, and the breaks are read anew then: a second look would find it beside a signal', (gone, back, of(44, 26, 'F.Cu'), ground.back) == (0, False, gnd, True),
           (gone, back, of(44, 26, 'F.Cu'), ground.back))
        print('5. the board that comes out')
        out = os.path.join(td, 'out.kicad_pcb')
        r = subprocess.run([sys.executable, tool('ground_ties.py'), src, out, '--via-size', '0.6', '--via-drill', '0.3'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        ok('the tool ends well', r.returncode == 0, (r.stdout + r.stderr)[-500:])
        text, was = open(evidence(out, 'the tied board'), encoding='utf-8').read(), open(src, encoding='utf-8').read()
        m = re.search(r'^JSON_SUMMARY: (.*)$', r.stdout, re.M)
        did = json.loads(m[1]) if m else {}
        new = re.findall(r'\n[\t ]*\(via\b(?:[^()]|\((?:[^()]|\([^()]*\))*\))*\)', text)
        rest = text
        for v in new[1:]:
            rest = rest.replace(v, '', 1)
        ok('is the one that went in, and the vias', len(new) - 1 == len(did.get('ties', ())) and re.sub(r'\s+', ' ', rest) == re.sub(r'\s+', ' ', was), (len(new), len(did.get('ties', ()))))
        cli = find_kicad_cli(warn=False)
        if cli:
            ok('with KiCad\'s own fill it finds the field too', sum(t['kind'] == 'field' for t in did['ties']) == 1, did)
            kept = {}
            for name in ('field', 'out'):
                b = os.path.join(td, name + '.kicad_pcb')
                q = subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--save-board', '--severity-error', '--format', 'json', '-o', b + '.json', b], capture_output=True, text=True)
                found = json.load(open(evidence(b + '.json', 'KiCad\'s report: ' + q.stderr[-200:])))
                from kicad_exact_fill import parse_filled_islands
                from shapely.geometry import Point, Polygon
                kept[name] = (any(Polygon(p).buffer(0).contains(Point(20, 15)) for p in parse_filled_islands(open(b, encoding='utf-8').read()).get(('GND', 'F.Cu'), [])),
                              sorted(v['type'] for v in found['violations']))
            ok('KiCad drops the field without the via and keeps it with it', not kept['field'][0] and kept['out'][0], kept)
            ok('and finds nothing new', kept['out'][1] == kept['field'][1], kept)
        else:
            ok('without KiCad no via is laid, and that is said', not did['ties'] and did['left'].startswith('no KiCad'), did)
    print(f"\n{len(FAILS)} failed" if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
