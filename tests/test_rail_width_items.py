#!/usr/bin/env python3
"""The finishing step (route.py --rails-only) changes the width of the item that is there: an arc stays the arc, a track
with exposed copper keeps its solder-mask opening, a grouped track its uuid and so its group.

  python3 tests/test_rail_width_items.py

A board is read with one Segment for each chord of an arc track, and a pass that took each for a track of its own found no
block for it in the file: the arc shipped at its old width while the record counted it as done, and the GUI laid straight
pieces over it. A whole track was removed and laid again, which lost its opening and its place in a group.

1. an arc, an exposed, a grouped and a plain track with room: each at the width asked for, in its own block, everything
   else of that block as it was, and the record says what the written file holds;
2. a tight spot beside the arc and beside the exposed track: ONE width for the whole of each, clear of the neighbour.
   CONTROL: a plain track there is cut and wide beside the neck. The arc's own copper is what keeps the clearance, not
   the chords it is read as, which it bulges past by a few um;
3. an exposed track's opening keeps clear of other nets' copper too. CONTROL: the same track under the mask is wider;
4. an arc without a uuid cannot be named: it stays as it is, and the record does not count it;
5. another net's pour: a whole item is as wide as leaves the pour whole. Its last channel to a via, 0.05 mm narrower,
   is thinner than the fill model is sure to see already: it gets no thinner, the track beside it stays as it was;
6. a track cut into pieces (route.py _ship_pieces, the KiCad-dangling split's way out too): the pieces of an exposed one
   are exposed, and a chord of an arc is no track -- nothing is laid over the arc on either front.
"""
import contextlib
import io
import json
import math
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import find_matching_paren, parse_kicad_pcb  # noqa: E402
from run_utils import check, evidence  # noqa: E402
from synth import RoutingBoard  # noqa: E402

THIN, WANT = 0.2, 0.6
UID = 'aaaaaaaa-0000-4000-8000-00000000000'
NETS = ('ARC', 'BARE', 'GROUPED', 'PLAIN')
fails = []


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def write_board(path, tight=False, margin=0.05, exposed=True, uuids=True):
    """ARC: a straight track, a quarter arc of radius 3 and a straight track; BARE, GROUPED, PLAIN: one track 10 mm long
    each. `tight`: a foreign track ends beside the middle of each. The arc and GROUPED are in one group"""
    b = RoutingBoard()
    for i, (x, y, n) in enumerate(((5, 6, 'ARC'), (18, 18, 'ARC'), (5, 12, 'BARE'), (15, 12, 'BARE'), (5, 15, 'GROUPED'),
                                   (15, 15, 'GROUPED'), (5, 18, 'PLAIN'), (15, 18, 'PLAIN'))):
        b.pad(f'J{i}', x, y, n)
    b.seg(5, 6, 15, 6, 'ARC', w=THIN)
    b.seg(18, 9, 18, 18, 'ARC', w=THIN)
    b.seg(5, 18, 15, 18, 'PLAIN', w=THIN)
    c = 3 * math.sqrt(0.5)
    one = f'(net {b.net("ARC")})' + (f' (uuid "{UID}b")' if uuids else '')
    b.items.append(f'  (arc (start 15 6) (mid {15 + c:.6f} {9 - c:.6f}) (end 18 9) (width {THIN}) (layer "F.Cu") {one})')
    lay = f'(layers "F.Cu" "F.Mask") (solder_mask_margin {margin})' if exposed else '(layer "F.Cu")'
    b.items.append(f'  (segment (start 5 12) (end 15 12) (width {THIN}) {lay} (net {b.net("BARE")}) (uuid "{UID}c"))')
    b.items.append(f'  (segment (start 5 15) (end 15 15) (width {THIN}) (layer "F.Cu") (net {b.net("GROUPED")}) '
                   f'(uuid "{UID}a"))')
    b.items.append(f'  (group "mine" (uuid "{UID}d") (members "{UID}a" "{UID}b"))')
    if tight:                                   # (their round ends 0.3 mm off the centre lines)
        r = 3 + 0.35
        b.seg(15 + r * math.sqrt(0.5), 9 - r * math.sqrt(0.5), 19.5, 4.5, 'WALL', w=0.1)
        for y in (12, 18):
            b.seg(10, y - 0.35, 10, y - 1.5, 'WALL', w=0.1)
    # (KiCad's own layer numbers: it opens this board)
    text = re.sub(r'\(layers \(0 "F.Cu".*?\)\)\n', '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) '
                  '(3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n', b.text(), count=1)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': 0.1, 'min_track_width': 0.1, 'min_copper_edge_clearance': 0.2}}},
            # (with the two last entries: KiCad 10.0.0 drops a class that has not both)
            'net_settings': {'meta': {'version': 5}, 'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1,
                                                                  'via_diameter': 0.5, 'via_drill': 0.3,
                                                                  'priority': 2147483647, 'tuning_profile': ''}]},
            'kicad_routing_tools': {'power_widths': {n: WANT for n in NETS}}}, f)


def items(path):
    """[(net, kind, start, end, width, layers, the opening's margin, uuid)] of the file's tracks as they are written"""
    with open(path, encoding='utf-8') as f:
        s = f.read()
    nets, out = dict(re.findall(r'\(net (\d+) "([^"]*)"\)', s)), []

    def num(tok, block):
        m = re.search(r'\(' + tok + r' ([-\d.]+)(?: ([-\d.]+))?\)', block)
        return tuple(round(float(v), 4) for v in m.groups() if v) if m else None
    for m in re.finditer(r'\((segment|arc)\s', s):
        k = s[m.start():find_matching_paren(s, m.start())]
        if '(width' in k:
            net = re.search(r'\(net "?([^")]+)', k).group(1)
            uid = re.search(r'\(uuid "([^"]*)"', k)
            ends = sorted((num('start', k), num('end', k)))
            out.append((nets.get(net, net), m.group(1), *ends, num('width', k)[0],
                        ' '.join(re.findall(r'"([^"]*)"', re.search(r'\(layers?[^)]*\)', k).group(0))),
                        num('solder_mask_margin', k), uid.group(1) if uid else ''))
    return sorted(out, key=str)


def members(path):
    with open(path, encoding='utf-8') as f:
        return re.findall(r'"([^"]*)"', re.search(r'\(members([^)]*)\)', f.read()).group(1))


def under(path):
    """the mm of the asked nets under the width asked for, on the written board"""
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(path)
    return sum(math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in p.segments
               if p.nets[s.net_id].name in NETS and s.width < WANT - 1e-3)


def finished(td, name, **k):
    src, out, js = (os.path.join(td, name + e) for e in ('.kicad_pcb', '_out.kicad_pcb', '.json'))
    write_board(src, **k)
    check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), src, out, '--rails-only',
           '--json-out', js], accept=True)
    with open(evidence(js), encoding='utf-8') as f:
        rec = json.load(f)['rail_widths']
    return items(src), items(evidence(out)), rec, src, out


def by_a_pour(whole, channel=0.25):
    """the widths of a rail beside the last channel of GND's pour to a via of GND, CHANNEL mm wide; `whole`: read as an
    item that is not cut"""
    from rail_widths import widen_rails
    from routing_config import GridRouteConfig
    b = RoutingBoard(layers=('F.Cu', 'In1.Cu', 'B.Cu'))
    b.seg(5, 10, 15, 10, 'RAIL', w=0.1, layer='In1.Cu')
    for x in (10, 25):
        b.pad(f'U{x}', x, 11.5, 'GND')
        b.via(x, 11.5, 'GND')
    b.seg(8, 13, 13, 13, 'WALL', w=0.1, layer='In1.Cu')
    b.seg(13, 13, 13, 10.3 + channel, 'WALL', w=0.1, layer='In1.Cu')
    b.items.append('  (zone (net %d) (net_name "GND") (layer "In1.Cu") (uuid "synth-gnd") (hatch edge 0.5)\n'
                   '    (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
                   '    (polygon (pts (xy 9.4 9.9) (xy 30 9.9) (xy 30 20) (xy 9.4 20))))' % b.net('GND'))
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'pour.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(b.text())
        # (the pour is filled by what the project asks; without one it would keep the stock 0.2 mm, and the channel be shut from the start)
        with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1}]}}, f)
        with contextlib.redirect_stdout(io.StringIO()):
            p = parse_kicad_pcb(path)
        rail = next(i for i, n in p.nets.items() if n.name == 'RAIL')
        for s in p.segments:
            s.mask_exposed = whole and s.net_id == rail
        config = GridRouteConfig(layers=list(p.board_info.copper_layers), track_width=0.1, clearance=0.1,
                                 power_net_widths={rail: 0.3})
        widen_rails(p, config, [rail])
    return [round(s.width, 4) for s in sorted(p.segments, key=lambda s: s.start_x) if s.net_id == rail]


def main():
    with tempfile.TemporaryDirectory() as td:
        # ---- 1
        was, got, rec, src, out = finished(td, 'room')
        want = [(*t[:4], WANT, *t[5:]) for t in was]
        ok(got == sorted(want, key=str), '1. every item in its own block, the width alone changed')
        if got != sorted(want, key=str):
            print('     ' + '\n     '.join(map(str, got)))
        ok(sorted(members(out)) == sorted(members(src)) and set(members(out)) <= {t[-1] for t in got},
           f'1. the group holds the arc and the track it held: {members(out)}')
        ok(rec['under_mm'] == 0.0 and under(out) == 0.0 and rec['tracks'] == rec['pieces'] == len(want),
           f"1. the record is the written board's: {rec['under_mm']} and {under(out):g} mm under, {rec['tracks']} tracks")

        # ---- 2
        was, got, rec, src, out = finished(td, 'tight', tight=True)
        by = {n: [t for t in got if t[0] == n] for n in (*NETS, 'WALL')}
        arc = [t for t in by['ARC'] if t[1] == 'arc']
        ok(len(arc) == 1 and THIN < arc[0][4] <= 0.4 and arc[0][-1] == UID + 'b',
           f'2. the arc beside a track 0.3 mm off its centre line: one arc, {[t[4] for t in arc]} mm')
        ok(len(by['BARE']) == 1 and THIN < by['BARE'][0][4] <= 0.4 and by['BARE'][0][5:7] == ('F.Cu F.Mask', (0.05,)),
           f"2. the exposed track there: whole, {[t[4] for t in by['BARE']]} mm, its opening as it was")
        plain = [t[4] for t in by['PLAIN']]
        ok(len(plain) == 3 and max(plain) == WANT and min(plain) <= 0.4, f'2. CONTROL: a plain track is cut: {plain}')
        ok(abs(rec['under_mm'] - under(out)) < 0.02,
           f"2. the record is the written board's: {rec['under_mm']} and {under(out):.2f} mm under")
        d = check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), out], accept=True)
        ok('NO DRC VIOLATIONS FOUND' in d.stdout, '2. ...clean under check_drc')

        import rail_widths
        from routing_config import GridRouteConfig
        got = []
        for bulge in (rail_widths._bulge, lambda item: 0.0):
            b = RoutingBoard()
            one = f'(net {b.net("ARC")}) (uuid "{UID}b")'
            c = 3 * math.sqrt(0.5)
            b.items.append(f'  (arc (start 15 6) (mid {15 + c:.6f} {9 - c:.6f}) (end 18 9) (width {THIN}) (layer "F.Cu") {one})')
            # (beside the middle of a chord, 0.348 mm off the arc's centre line and 0.3516 off the chord)
            u = math.radians(45 + 90 / 32)
            b.seg(15 + 3.348 * math.sin(u), 9 - 3.348 * math.cos(u), 15 + 5 * math.sin(u), 9 - 5 * math.cos(u), 'WALL', w=0.1)
            path = os.path.join(td, 'bulge.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(b.text())
            with contextlib.redirect_stdout(io.StringIO()):
                p = parse_kicad_pcb(path)
            net = next(i for i, n in p.nets.items() if n.name == 'ARC')
            kept, rail_widths._bulge = rail_widths._bulge, bulge
            rail_widths.widen_rails(p, GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=THIN, clearance=0.1,
                                                       power_net_widths={net: WANT}), [net])
            rail_widths._bulge = kept
            got.append({s.width for s in p.segments if s.net_id == net}.pop())
        gap = [0.348 - 0.05 - w / 2 for w in got]
        ok(gap[0] >= 0.1 > gap[1], f'2. {got[0]:g} mm leaves {gap[0]:.4f} mm beside the arc itself; CONTROL, measured on '
           f'its chords alone {got[1]:g} mm and {gap[1]:.4f}')

        # ---- 3
        wide = {}
        for exposed in (True, False):
            _was, got, *_x = finished(td, f'bare{exposed}', tight=True, margin=0.15, exposed=exposed)
            wide[exposed] = min(t[4] for t in got if t[0] == 'BARE')
        ok(THIN < wide[True] <= 2 * (0.3 - 0.15) + 1e-6 < wide[False],
           f'3. with an opening 0.15 mm past it {wide[True]:g} mm; CONTROL, under the mask {wide[False]:g}')

        # ---- 4
        was, got, rec, src, out = finished(td, 'nameless', uuids=False)
        arc = [t for t in got if t[1] == 'arc']
        straight = [t[4] for t in got if t[0] == 'ARC' and t[1] == 'segment']
        ok([t[4] for t in arc] == [THIN] and straight == [WANT] * 2,
           f'4. an arc without a uuid stays {[t[4] for t in arc]} mm, one arc and nothing laid over it: {straight}')
        ok(abs(rec['under_mm'] - 1.5 * math.pi) < 0.02 and abs(rec['under_mm'] - under(out)) < 0.02,
           f"4. ...and the record says so: {rec['under_mm']} mm under, {under(out):.2f} on the written board")

    # ---- 5
    cut, whole = by_a_pour(False, 0.3), by_a_pour(True, 0.3)
    ok(len(cut) > 1 and max(cut) == 0.3 and len(whole) == 1 and 0.1 < whole[0] == min(cut) < 0.3,
       f"5. beside the last channel of a pour: a plain track {cut}, one that is not cut {whole}")
    cut, whole = by_a_pour(False, 0.25), by_a_pour(True, 0.25)
    ok(max(cut) == 0.3 and min(cut) == 0.1 and whole == [0.1],
       f'5. beside one that is thin already: a plain track {cut}, one that is not cut {whole}')

    # ---- 6
    import copy
    import route as rt
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'cut.kicad_pcb')
        write_board(path)
        with contextlib.redirect_stdout(io.StringIO()):
            p = parse_kicad_pcb(path)
        names = {i: n.name for i, n in p.nets.items()}

        def halves(s):
            a, b = copy.copy(s), copy.copy(s)
            a.end_x = b.start_x = (s.start_x + s.end_x) / 2
            a.end_y = b.start_y = (s.start_y + s.end_y) / 2
            return s, [a, b]
        chord = next(s for s in p.segments if s.arc)
        bare = next(s for s in p.segments if s.mask_exposed)
        rd, was = {}, items(path)
        with contextlib.redirect_stdout(io.StringIO()):
            gui = rt._ship_pieces(copy.copy(p), None, rd, [halves(chord), halves(bare)], names, 'cut', 'cut')
            cli = rt._ship_pieces(p, path, None, [halves(chord), halves(bare)], names, 'cut', 'cut')
        got = items(path)
        ok([h for h, _ps in gui] == [h for h, _ps in cli] == [bare] and rd['segments_to_remove'] == [bare]
           and [s.mask_exposed for r in rd['results'] for s in r['new_segments']] == [True, True],
           '6. the arc is left alone on both fronts, the exposed track cut in two')
        ok([t for t in got if t[0] != 'BARE'] == [t for t in was if t[0] != 'BARE']
           and [t[4:7] for t in got if t[0] == 'BARE'] == [(THIN, 'F.Cu F.Mask', (0.05,))] * 2,
           f"6. its pieces in the file: {[t[2:7] for t in got if t[0] == 'BARE']}")
    print(f'FAILED: {len(fails)}' if fails else 'PASSED')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
