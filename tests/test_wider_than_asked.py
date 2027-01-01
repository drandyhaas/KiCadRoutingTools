#!/usr/bin/env python3
"""The finishing step (route.py --rails-only) goes on where every net has the width it was asked for: a supply's, a ground's and
a load's tracks as wide as there is room and as they can be of use.

  python3 tests/test_wider_than_asked.py

The 0.3 mm asked of a supply where the board says nothing is a least width; the line from a power terminal to its fuse shipped
at it, or at a signal's.

1. HOW WIDE A TRACK CAN BE OF USE (rail_widths.useful_widths): what the pads on the side that takes less take, each its short
   side, up to the 3 mm where the table of widths ends. The trunk before a fork takes both branches, but no more than one part
   can bring in; a capacitor's and a pull-up's pad take none, so the way to one alone is of no use; a pour takes any, and a
   track inside one of its net is left out. No joint of the net goes unread, two pads that touch and two tracks that cross:
   one that did left the whole net at what was asked. WHO CARRIES A CURRENT is told by the circuit and not by the first letter of a
   reference: a fuse called R11, plugs called X4, CN1 and CON1, a net tie, the resistor a current is measured by, a pin PVIN
   typed as an input; and no capacitor array called CN3, no gate of a transistor whose source does;
2. such a line is drawn that wide, though 0.3 was asked, a supply's of a wide class too, and no signal's is; a load's line of
   a wide class keeps to that, and a net whose current is on record, but one of 5 A and more, where the table of widths ends;
3. where a signal ends beside it, it is narrow for that spot and wide on both sides of it, and check_drc finds nothing.
   CONTROL: the same track wide all along breaks the clearance. AND IT IS DRAWN EVEN: past a row of such signals it is narrow
   from the first to the last, with no wide bits between them, and one held narrow along half of its length changes its width
   once;
4. it enters a pad narrower than itself at that pad's width, for no longer than the pad is wide;
5. the ground poured beside it is not parted. CONTROL: without the pour the track is as wide as it can be of use;
6. the step's record says of each net how wide and how many mm (`wider_than_asked`), and the plugin's side gives the same;
7. A FINISHED BOARD STAYS AS IT IS WHEN IT IS FINISHED AGAIN, though its wide tracks overlap where thin ones met, its lines begin at
   other places and pours laid last lie there: a width that would save less than a change of width costs is left. CONTROL: what
   would save more is drawn, and any other pour of the net takes any width.
8. NO WIDER THAN A RULE OF THE BOARD LETS IT BE (#2353): the maximum of a track_width rule in the .kicad_dru, be it for the net, for one
   layer, or for what lies in a rule area or a part's courtyard, where only the track there is held to it. CONTROL: without it 3 mm.
   And a net whose rule sets a minimum above the run's track width is drawn as wide as any other, for it has no impedance. CONTROL: one of a
   tuning profile stays as it is.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
from run_utils import check, evidence                                   # noqa: E402
from synth import RoutingBoard                                          # noqa: E402
import pour_last                                                        # noqa: E402
import rail_widths as rw                                                # noqa: E402
import route as rt                                                      # noqa: E402
from kicad_parser import Zone, parse_kicad_pcb                          # noqa: E402

PY, ROUTE, DRC = [sys.executable, '-X', 'utf8'], os.path.join(ROOT, 'py_router', 'route.py'), os.path.join(ROOT, 'py_router', 'check_drc.py')
GAP, fails = 0.1, []


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def two(b, ref, x, y, near, far, value, size=1.0, apart=2.0):
    """a part of two pads one above the other, NEAR at (x, y)"""
    pads = ''.join(f'(pad "{k}" smd rect (at 0 {dy}) (size {size} {size}) (layers "F.Cu" "F.Mask") (net {b.net(n)} "{n}"))'
                   for k, dy, n in ((1, 0, near), (2, -apart, far)))
    b.items.append(f'  (footprint "synth:Two" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 1 0) (layer "F.SilkS"))'
                   f' (property "Value" "{value}" (at 0 2 0) (layer "F.Fab")) {pads})')


def line(net='VBUS', left=2.0, right=3.0, w=0.3):
    """a terminal's pad and a fuse's, LEFT and RIGHT across, 20 mm apart, joined by one track of 0.3"""
    b = RoutingBoard(w=40, h=30)
    b.pad('J1', 5, 15, net, sx=left, sy=left)
    b.pad('F1', 25, 15, net, sx=right, sy=right)
    b.seg(5, 15, 25, 15, net, w=w)
    return b


def written(b, td, name, pro=None, rules=None):
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': GAP}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': GAP, 'track_width': 0.2}]}, **(pro or {})}, f)
    for end in ('.kicad_dru', '_out.kicad_dru') if rules else ():
        with open(path[:-10] + end, 'w', encoding='utf-8') as f:
            f.write(rules)
    return path


def parsed(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def finished(b, td, name, net='VBUS', pro=None, rules=None):
    """({net: [(x0, x1, width)]} after the finishing step told 0.3 mm for NET, its record, the board's path). B: the board, or the path of one"""
    src, out, js = b if isinstance(b, str) else written(b, td, name, pro, rules), os.path.join(td, name + '_out.kicad_pcb'), os.path.join(td, name + '.json')
    check(PY + [ROUTE, src, out, '--rails-only', '--power-nets', *net.split(), '--power-nets-widths', *['0.3'] * len(net.split()),
                '--track-width', '0.1', '--clearance', str(GAP), '--json-out', js], accept=True)
    got = {}
    for s in (p := parsed(evidence(out))).segments:
        got.setdefault(p.nets[s.net_id].name, []).append((round(min(s.start_x, s.end_x), 3), round(max(s.start_x, s.end_x), 3), round(s.width, 3)))
    with open(evidence(js), encoding='utf-8') as f:
        return {n: sorted(v) for n, v in got.items()}, json.load(f)['rail_widths'], out


def turns(row):
    """how often the width changes along a line's pieces"""
    return sum(a[2] != b[2] for a, b in zip(row, row[1:]))


def drc(path):
    with contextlib.redirect_stdout(io.StringIO()):
        import check_drc
        return [v for v in check_drc.run_drc(path, clearance=GAP, clearance_margin=0.0, quiet=True) if v['type'].startswith('segment')]


def widths(path):
    """the tracks check_drc finds wider than a rule allows"""
    with contextlib.redirect_stdout(io.StringIO()):
        import check_drc
        return [v for v in check_drc.run_drc(path, clearance=GAP, clearance_margin=0.0, quiet=True) if v['type'] == 'track-width']


def useful(b, td, name='u'):
    p = parsed(written(b, td, name))
    use = rw.useful_widths(p, [i for i in p.nets if i])
    return {(p.nets[s.net_id].name, round(min(s.start_x, s.end_x), 1), round(min(s.start_y, s.end_y), 1)): round(use[id(s)], 3) if id(s) in use else None for s in p.segments}


def brought(td, ref, value, far, pins=None):
    """mm one part brings to VBUS, which joins a plug's pad of 3 mm to a part of pads of 2: REF, VALUE, its other pad on FAR; PINS: {pad: (name, type)}"""
    b = RoutingBoard(w=40, h=30)
    b.pad('J1', 5, 15, 'VBUS', sx=3.0, sy=3.0)
    two(b, ref, 25, 15, 'VBUS', far, value, size=2.0, apart=4.0)
    for number, (name, kind) in (pins or {}).items():
        old = f'(pad "{number}" smd rect'
        i = b.items[-1].index(old)
        j = b.items[-1].index('(net ', i)
        b.items[-1] = b.items[-1][:j] + f'(pinfunction "{name}") (pintype "{kind}") ' + b.items[-1][j:]
    p = parsed(written(b, td, 'who'))
    return round(rw.one_part_brings(p, [i for i, n in p.nets.items() if n.name == 'VBUS']).popitem()[1], 3)


def main():
    with tempfile.TemporaryDirectory(prefix='wider_') as td:
        # 1
        for ref, value, far, pins, mm in (('R11', '30A FUSE', 'BAT', None, 2.0), ('X4', 'DS1023-2x14', 'GND', None, 2.0), ('CN1', 'XT60PW-M', 'GND', None, 2.0),
                                          ('CON1', 'POWER JACK', 'GND', None, 2.0), ('NT1', 'Net-Tie_2', 'VOUT', None, 2.0), ('R7', '0R01', 'SENSE', None, 2.0),
                                          ('Q1', 'FET', 'LOAD', {1: ('S', 'passive'), 2: ('D', 'passive')}, 2.0), ('U1', 'BUCK', 'EN', {1: ('PVIN', 'input'), 2: ('EN', 'input')}, 2.0),
                                          ('Q1', 'FET', 'LOAD', {1: ('G', 'input'), 2: ('D', 'passive')}, 0.0), ('CN3', '0.1uF', 'GND', None, 0.0),
                                          ('R3', '10k', 'EN', None, 0.0), ('R4', 'R330', 'LED', None, 0.0), ('U1', 'BUCK', 'OUT', {1: ('EN', 'input'), 2: ('VOUT', 'power_out')}, 0.0)):
            got = brought(td, ref, value, far, pins)
            ok(got == mm, f"1. {ref} {value}{' by its pin ' + pins[1][0] if pins else ''} {'takes a track of 2 mm' if mm else 'takes none'} -- {got}")
        got = useful(line(), td)
        ok(got == {('VBUS', 5.0, 15.0): 2.0}, f'1. between pads 2 and 3 mm across: 2 -- {got}')
        got = useful(line(left=5.0, right=8.0), td)
        ok(got == {('VBUS', 5.0, 15.0): 3.0}, f'1. between pads 5 and 8 mm across: 3 -- {got}')
        b = line(left=1.0, right=0.8)                           # (a source of 1 mm in the middle of four loads of 0.8)
        for ref, x in (('U2', 9), ('U3', 13), ('U4', 21)):
            b.pad(ref, x, 15, 'VBUS', sx=0.8, sy=0.8)
        b.items = [i for i in b.items if '(segment' not in i]
        for x0, x1 in ((5, 9), (9, 13), (13, 21), (21, 25)):
            b.seg(x0, 15, x1, 15, 'VBUS')
        got = useful(b, td)
        ok(got == {('VBUS', 5.0, 15.0): 1.0, ('VBUS', 9.0, 15.0): 1.0, ('VBUS', 13.0, 15.0): 1.0, ('VBUS', 21.0, 15.0): 0.8}, f'1. one part of 1 mm feeds four of 0.8: 1 -- {got}')
        most = [next(iter(rw.one_part_brings(q, [i for i, n in q.nets.items() if n.name == 'VBUS']).values()))
                for q in (parsed(written(c, td, 'brings')) for c in (b, line(left=5.0, right=8.0)))]
        ok([round(m, 3) for m in most] == [1.0, 5.0], f'1. what one part brings there, and between pads of 5 and 8 mm: 1 and 5 -- {most}')
        b = line(left=3.0, right=0.8)                           # (a fork at x 25: two loads of 0.8 beside each other)
        b.pad('U2', 25, 25, 'VBUS', sx=0.8, sy=0.8)
        b.seg(15, 15, 15, 25, 'VBUS')
        b.seg(15, 25, 25, 25, 'VBUS')
        b.items = [i for i in b.items if '(end 25 15)' not in i]
        b.seg(5, 15, 15, 15, 'VBUS')
        b.seg(15, 15, 25, 15, 'VBUS')
        got = useful(b, td)
        ok(got == {('VBUS', 5.0, 15.0): 1.6, ('VBUS', 15.0, 15.0): 0.8, ('VBUS', 15.0, 25.0): 0.8}, f'1. the trunk of a fork takes both branches -- {got}')
        b = line()                                              # (a second line of the net crosses the first, and no track ends there)
        for ref, y in (('J2', 5), ('F2', 25)):
            b.pad(ref, 15, y, 'VBUS', sx=1.2, sy=1.2)
        b.seg(15, 5, 15, 25, 'VBUS')
        got = useful(b, td)
        ok(got == {('VBUS', 5.0, 15.0): 3.0, ('VBUS', 15.0, 5.0): 1.2}, f'1. two tracks of the net that cross: past the crossing it brings what 3 mm take, 3 and 1.2 -- {got}')
        b = RoutingBoard(w=40, h=30)                            # (two long pads end to end: they touch by their short sides, and the track leaves from the first)
        for ref, x, y, sx, sy in (('J1', 5, 15, 1.5, 3.0), ('J2', 5, 12.02, 1.0, 3.0), ('F1', 25, 15, 3.0, 3.0)):
            b.pad(ref, x, y, 'VBUS', sx=sx, sy=sy)
        b.seg(5, 15, 25, 15, 'VBUS')
        got = useful(b, td)
        ok(got == {('VBUS', 5.0, 15.0): 2.5}, f'1. two pads of 1.5 and 1 mm that touch: what both take, 2.5 -- {got}')
        b = line()
        b.pad('D9', 20, 25, 'LIT')
        for ref, x, y, far, value in (('C1', 15, 20, 'GND', '1u'), ('R1', 20, 20, 'LIT', '330')):
            two(b, ref, x, y, 'VBUS', far, value, apart=-2.0)
            b.seg(x, 15, x, y, 'VBUS')
        got = useful(b, td)
        ok(got[('VBUS', 15.0, 15.0)] == 0 and got[('VBUS', 20.0, 15.0)] == 0 and got[('VBUS', 5.0, 15.0)] == 2.0,
           f"1. the way to a capacitor alone, or to a lamp's resistor, is of none -- {got}")
        b = line(right=0.5)
        b.items.append('  (zone (net %d) (net_name "VBUS") (layer "F.Cu") (uuid "synth-v") (hatch edge 0.5) (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                       '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3)) (polygon (pts (xy 3 12) (xy 12 12) (xy 12 18) (xy 3 18))))' % b.net('VBUS'))
        b.items = [i for i in b.items if '(segment' not in i]
        b.seg(5, 15, 10, 15, 'VBUS')
        b.seg(10, 15, 17, 15, 'VBUS')
        b.pad('U3', 17, 15, 'VBUS', sx=1.2, sy=1.2)
        b.seg(17, 15, 25, 15, 'VBUS')
        got = useful(b, td)
        ok(got == {('VBUS', 5.0, 15.0): None, ('VBUS', 10.0, 15.0): 1.7, ('VBUS', 17.0, 15.0): 0.5}, f'1. from a pour of its own to two loads; none inside the pour -- {got}')

        # 2
        b = line()
        b.pad('U8', 5, 25, 'DATA', sx=2, sy=2)
        b.pad('U9', 25, 25, 'DATA', sx=2, sy=2)
        b.seg(5, 25, 25, 25, 'DATA', w=0.1)
        got, rec, _out = finished(b, td, 'plain', 'VBUS DATA')
        ok([w for *_x, w in got['VBUS']] == [2.0] and [w for *_x, w in got['DATA']] == [0.3], f"2. the supply's 2 mm, the signal at the 0.3 it was asked for -- {got}")
        ok(rec['wider_than_asked'] == {'VBUS': {'widest_mm': 2.0, 'mm': 20.0}}, f"6. the record: {rec['wider_than_asked']}")
        own = {'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.2}, {'name': 'Power', 'clearance': 0.1, 'track_width': 0.8}],
                                'netclass_patterns': [{'netclass': 'Power', 'pattern': 'VBUS'}]}}
        got = finished(line(), td, 'class', pro=own)[0]
        ok([w for *_x, w in got['VBUS']] == [2.0], f'2. a supply of a wide class: past it -- {got}')
        own['net_settings']['netclass_patterns'][0]['pattern'] = 'LAMP'
        for name, pro in (('load', {}), ('load of a class', own)):
            pro = {**pro, 'kicad_routing_tools': {'circuit': {'power_output': {'by': 'test', 'rows': [{'nets': ['LAMP'], 'why': 'a lamp of 3 A'}]}}}}
            got = finished(line(net='LAMP'), td, name, net='LAMP', pro=pro)[0]
            ok([w for *_x, w in got['LAMP']] == [0.3 if 'class' in name else 2.0], f"2. a {name}: {'as asked' if 'class' in name else 'as wide as it can be of use'} -- {got}")
        for ma, wide in ((400.0, 0.3), (9000.0, 2.0)):
            got, rec, _out = finished(line(), td, f'ma{ma:g}', pro={'kicad_routing_tools': {'net_current_ma': {'VBUS': ma}}})
            ok([w for *_x, w in got['VBUS']] == [wide], f'2. {ma:g} mA on record and 0.3 asked: {wide} -- {got}')

        # 3
        b = line()
        b.seg(15, 15.6, 15, 22, 'DATA', w=0.1)
        got, _rec, out = finished(b, td, 'beside')
        r = got['VBUS']
        ok(r[0][2] == r[-1][2] == 2.0 and min(w for *_x, w in r) < 1.0 and sum(x1 - x0 for x0, x1, w in r if w < 2.0) < 4.0 and not drc(out),
           f'3. narrow where a signal ends beside it, wide on both sides -- {r}, {drc(out)}')
        b = line()
        b.seg(15, 15.67, 15, 22, 'DATA', w=0.1)
        r = finished(b, td, 'room')[0]['VBUS']
        ok(1.04 / 1.2 <= min(w for *_x, w in r) <= 1.04, f'3. room for 1.04 mm there: no more than a sixth under it -- {r}')
        c = line(w=2.0)
        c.seg(15, 15.6, 15, 22, 'DATA', w=0.1)
        ok(drc(written(c, td, 'control')), '3. ...and wide all along it breaks the clearance')

        b = line(left=3.0, right=3.0)
        b.seg(5, 15.4, 15, 15.4, 'DATA', w=0.1)
        b.seg(15, 15.4, 15, 22, 'DATA', w=0.1)
        r = finished(b, td, 'half')[0]['VBUS']
        held, free = (sum(x1 - x0 for x0, x1, w in r if ok_(w)) for ok_ in (lambda w: w <= 0.6, lambda w: w == 3.0))
        ok(9 < held < 12 and free > 8 and turns(r) == 1, f'3. half of it held narrow, the other half wide: it changes its width once -- {r}')
        b = line()
        for x in range(8, 24, 3):                               # (six signals end beside it, 3 mm apart: room for 0.7 there, for 2 between)
            b.seg(x, 15.5, x, 22, 'DATA', w=0.1)
        r = finished(b, td, 'beads')[0]['VBUS']
        ok(turns(r) <= 2 and all(w <= 0.7 for x0, x1, w in r if x0 < 23 and x1 > 8),
           f'3. past six signals in a row: narrow from the first to the last, no beads on a string -- {r}')

        # 4
        b = line(left=3.0, right=3.0)
        b.items = [i for i in b.items if '(segment' not in i]
        two(b, 'C1', 15, 15, 'VBUS', 'GND', '10u', size=0.6)
        b.seg(5, 15, 15, 15, 'VBUS')
        b.seg(15, 15, 25, 15, 'VBUS')
        r = finished(b, td, 'through')[0]['VBUS']
        ok(r[0][2] == r[-1][2] == 3.0 and {w for x0, x1, w in r if x0 < 15 - 1e-6 < x1 or x0 < 15 + 1e-6 < x1} == {0.6}
           and sum(x1 - x0 for x0, x1, w in r if w < 3.0) <= 2.6, f"4. through a capacitor's pad at 0.6, for about as long -- {r}")

        # 5
        def beside_ground(pour):
            b = RoutingBoard(w=40, h=30)
            b.pad('J1', 5, 10, 'VBUS', sx=2.0, sy=2.0)
            b.pad('F1', 25, 10, 'VBUS', sx=3.0, sy=3.0)
            b.seg(5, 10, 25, 10, 'VBUS')
            for ref, x in (('U1', 15), ('U2', 35)):
                b.pad(ref, x, 12, 'GND')
            b.seg(13, 14, 17, 14, 'WALL', w=0.1)                # (U1's ground runs out between the wall and the line, to both sides)
            for x in (13, 17):
                b.seg(x, 14, x, 11.3, 'WALL', w=0.1)
            if pour:
                b.items.append('  (zone (net %d) (net_name "GND") (layer "F.Cu") (uuid "synth-gnd") (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.2)\n'
                               '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29))))' % b.net('GND'))
            return b
        (pour, _rec, out), (bare, _rec, _out) = (finished(beside_ground(p), td, f'pour{p}') for p in (True, False))
        pour, bare = pour['VBUS'], bare['VBUS']
        whole = check(PY + [os.path.join(ROOT, 'py_router', 'check_connected.py'), out, '--nets', 'GND'], accept=True).returncode == 0
        control = written(beside_ground(True), td, 'parted')
        with open(control, encoding='utf-8') as f:
            text = f.read().replace('(start 5 10) (end 25 10) (width 0.3)', '(start 5 10) (end 25 10) (width 2.0)')
        with open(control, 'w', encoding='utf-8') as f:
            f.write(text)
        parted = check(PY + [os.path.join(ROOT, 'py_router', 'check_connected.py'), control, '--nets', 'GND'], refuse='GND')
        ok(min(w for *_x, w in pour) < 2.0 == max(w for *_x, w in pour) and [w for *_x, w in bare] == [2.0] and whole and parted,
           f'5. beside the last ways of a ground pad it leaves one, and without the pour it is wide all along -- {pour}, {bare}')

        # 6
        src = written(line(), td, 'gui')
        with contextlib.redirect_stdout(io.StringIO()):
            p = parse_kicad_pcb(src)
            rd = rt.batch_route(src, '', ['VBUS'], pcb_data=p, return_results=True, clearance=GAP, track_width=0.1,
                                power_nets=['VBUS'], power_nets_widths=[0.3], rails_only=True)[3]
        ok([s.width for s in p.segments] == [2.0] and rd['rail_widths']['wider_than_asked']['VBUS']['widest_mm'] == 2.0,
           f"6. the same with no file written -- {[s.width for s in p.segments]}, {rd['rail_widths']['wider_than_asked']}")

        # 7
        def fork():                                             # (0.5 mm after the fork the branch turns away: both ends of that bit lie in the wide trunk)
            b = RoutingBoard(w=40, h=30)
            for ref, x, y, size in (('J1', 5, 15, 3.0), ('F1', 25, 15, 2.0), ('U2', 25, 20, 1.0)):
                b.pad(ref, x, y, 'VBUS', sx=size, sy=size)
            for row in ((5, 15, 12, 15), (12, 15, 25, 15), (12, 15, 12, 15.5), (12, 15.5, 16, 20), (16, 20, 25, 20)):
                b.seg(*row, 'VBUS')
            b.seg(18, 15.55, 18, 17, 'DATA', w=0.1)
            return b

        def corners():                                          # (the line changes its width inside a slanted track, which is two tracks from then on)
            b = RoutingBoard(w=40, h=30)
            for ref, x, y, size in (('J1', 5, 15, 2.0), ('F1', 25, 22, 3.0), ('U2', 25, 8, 1.0)):
                b.pad(ref, x, y, 'VBUS', sx=size, sy=size)
            for row in ((5, 15, 10, 15), (10, 15, 17, 22), (17, 22, 25, 22), (10, 15, 10.6, 14.4), (10.6, 14.4, 17, 8), (17, 8, 25, 8)):
                b.seg(*row, 'VBUS')
            b.seg(13, 17.3, 13, 14, 'DATA', w=0.1)
            return b
        for b in (fork(), corners()):
            once, _rec, out = finished(b, td, 'once')
            again, rec, _out = finished(out, td, 'again')
            ok(max(w for *_x, w in once['VBUS']) >= 2.0 and again == once and not rec['wider_than_asked'], f'7. finished again: nothing changes -- {once}, {again}')
        for w0, room, then in ((1.0, 1.2, 1.0), (1.0, 3.0, 3.0), (0.3, 0.36, 0.36)):
            piece = parsed(written(line(w=room), td, 'even')).segments[0]                     # (20 mm: 20 squares at 1 mm)
            rw._even([[piece, w0]], [1.0], 0.3)
            ok(piece.width == then, f'7. drawn {w0} before, with room for {room}: {then} -- {piece.width}')
        p = parsed(written(line(), td, 'pour'))
        p.zones = [Zone(net_id=p.segments[0].net_id, net_name='VBUS', layer='F.Cu', polygon=[(3, 12), (27, 12), (27, 18), (3, 18)])]
        for name, use in (('', {}), (pour_last.BESIDE, {id(p.segments[0]): 2.0}), (pour_last.TAB, {id(p.segments[0]): 2.0})):
            p.zones[0].name = name
            got = rw.useful_widths(p, [p.segments[0].net_id])
            ok(got == use, f"7. a pour of the net {'the last step laid: no other width for its tracks' if name else 'over the track: it leads into the pour and nowhere else'} -- {list(got.values())}")

        # 8
        def two_layers():
            b = RoutingBoard(w=40, h=30)
            b.pad('J1', 5, 15, 'VBUS', sx=3.0, sy=3.0)
            b.pad('F1', 25, 15, 'VBUS', sx=3.0, sy=3.0)
            for x0, x1, L in ((5, 12, 'F.Cu'), (12, 20, 'B.Cu'), (20, 25, 'F.Cu')):
                b.seg(x0, 15, x1, 15, 'VBUS', layer=L)
            b.via(12, 15, 'VBUS')
            b.via(20, 15, 'VBUS')
            return b

        def with_room():
            b = line(left=3.0, right=3.0)
            b.items.append('  (zone (net 0) (net_name "") (layers "F.Cu") (uuid "synth-room") (name "room") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
                           '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
                           '    (polygon (pts (xy 10 10) (xy 18 10) (xy 18 20) (xy 10 20))))')
            b.items.append('  (footprint "synth:Yard" (layer "F.Cu") (at 14 15) (property "Reference" "U7" (at 0 0) (layer "F.SilkS"))'
                           ' (fp_rect (start -4 -5) (end 4 5) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd")))')
            return b

        def rule(condition, layer='', window='(max 0.6mm)'):
            return f'(version 1)\n(rule "most" {layer}(constraint track_width {window}) (condition "{condition}"))\n'
        net = "A.NetName == 'VBUS'"
        r = finished(line(left=3.0, right=3.0), td, 'free')[0]['VBUS']
        ok([w for *_x, w in r] == [3.0], f'8. no rule: 3 mm -- {r}')
        r, rec, out = finished(line(left=3.0, right=3.0), td, 'net rule', rules=rule(net))
        ok([w for *_x, w in r['VBUS']] == [0.6] and rec['wider_than_asked']['VBUS']['widest_mm'] == 0.6 and not widths(out), f"8. a rule for the net: its 0.6 -- {r['VBUS']}, {widths(out)}")
        r, _rec, out = finished(two_layers(), td, 'layer rule', rules=rule(net, '(layer "B.Cu") '))
        ok([w for *_x, w in r['VBUS']] == [3.0, 0.6, 3.0] and not widths(out), f"8. a rule for the net on B.Cu: 0.6 there and 3 on F.Cu -- {r['VBUS']}, {widths(out)}")
        for window, wide in (('(min 0.5mm)', 3.0), ('(min 0.5mm) (max 0.8mm)', 0.8), ('(min 0.5mm) (max 0.5mm)', 0.5)):
            r, _rec, out = finished(line(left=3.0, right=3.0), td, 'window', rules=rule(net, window=window))
            ok([w for *_x, w in r['VBUS']] == [wide] and not widths(out), f"8. a rule of {window} and a track of 0.3: {wide} -- {r['VBUS']}, {widths(out)}")
        entry = {'signal_layer': 'F.Cu', 'top_reference_layer': '', 'bottom_reference_layer': 'B.Cu', 'delay': 6000000, 'diff_pair_gap': 0, 'width': 400000}
        pro = {'net_settings': {'classes': [{'name': 'Default', 'clearance': GAP, 'track_width': 0.2, 'tuning_profile': 'P50'}]},
               'tuning_profiles': {'meta': {'version': 0}, 'tuning_profiles_impedance_geometric': [
                   {'profile_name': 'P50', 'type': 0, 'target_impedance': 50.0, 'enable_time_domain_tuning': False, 'via_overrides': [], 'via_prop_delay': 0, 'layer_entries': [entry]}]}}
        r = finished(line(left=3.0, right=3.0, w=0.4), td, 'profile', pro=pro, rules=rule(net, window='(min 0.3mm)'))[0]['VBUS']
        ok([w for *_x, w in r] == [0.4], f'8. CONTROL: a net of a tuning profile stays at its 0.4 -- {r}')
        for name, condition in (('a rule area', "A.intersectsArea('room')"), ("a rule area, the net's tracks alone", f"{net} && A.intersectsArea('room')"), ('a courtyard', "A.intersectsCourtyard('U7')")):
            r, _rec, out = finished(with_room(), td, 'place', rules=rule(condition))
            r = r['VBUS']
            ok(all(w <= 0.6 for x0, x1, w in r if x1 > 10 and x0 < 18) and r[0][2] == 3.0 and r[-1][2] > 1.5 and max(w for *_x, w in r if w < 1.5) == 0.6 and not widths(out),
               f'8. a rule for {name}: 0.6 there, wide on both sides of it -- {r}, {widths(out)}')
    print(f'{len(fails)} FAILED' if fails else 'PASSED')
    sys.exit(bool(fails))


if __name__ == '__main__':
    main()
