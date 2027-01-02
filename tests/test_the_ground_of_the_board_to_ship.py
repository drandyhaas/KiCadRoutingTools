#!/usr/bin/env python3
"""ground_finish.py: the ground of the board to ship as far from the other nets as leaves it whole, its plated holes joined by spokes.

  python3 tests/test_the_ground_of_the_board_to_ship.py          (KiCad fills each board; exit 77 without one)

Boards of 30 x 20 mm with the ground poured on both faces, 0.1 mm off everything and solid on every pad, as a run leaves it.

1. nothing in the way: both stand 0.25 mm off, a hole has its spokes, 0.2 wide over 0.5, a pad on the face stays solid;
2. NECK: a pad of the ground that the pour reaches between two tracks 0.55 mm apart: that face goes to 0.2 mm, the other to 0.25;
3. PIECE: the same place without a pad, 16 mm2 of ground: the same, for no piece is given up, though nothing counts as open;
4. FEW: a hole at the board's edge with a track above it would keep one spoke: it stays solid, by its own mark, and it alone, whatever other
   holes of its part carry its number, as those of a connector's shell do;
   So does one that no spoke reaches on either face, ringed by tracks with a way out between two of their ends: KiCad calls it not joined, not
   short of spokes, and the others have theirs all the same;
5. FINGERS: between the lines of a header whose other row is ground five fingers of the pour hang on a strip between the rows: the
   spokes are 0.4 long there, which leaves the strip, and no hole is solid;
6. a hole with a word of its own (zone_connect) keeps it, a pour of the board GIVEN stays as it is, and the hole of a part that a
   supply comes in by, on the board's record, stays solid;
7. HEAT: four vias drawn as holes in one surface pad lead a part's heat into the planes and stay solid, and so do those in the ring round
   a screw's hole; a pin that has a surface pad round its one hole gets spokes;
8. TWO GROUNDS, each on a face of its own: both are set off and joined by spokes, by the same fills;
9. the command writes that board and nothing but the pours' own words and the solid holes' marks changes; it says what it did; the board stays
   as it is where no pour is the run's, and where there is no KiCad;
10. in the chain (autoroute.finish_ground) its board ships only where it grades no worse, and one that does with a tie is asked for without; how many links KiCad misses on it is said;
11. A LINE MADE FOR A GAP, an antenna's or one of a recorded coplanar gap: on its layer the ground stands no farther off than that, on the other as far as ever;
12. one KiCad at a time, and none after the answer is known: a face that goes to 0.2 mm is not asked for at 0.15, nor
    the ground with spokes where a hole has lost its hold without them;
13. STACKED: two pads of another net on one place, one with a clearance of its own, 0.05 mm. KiCad's fill stands off that one alone, and 0.15 mm off is too near to the other
    by KiCad's own check: that face stays as near as it was, the other goes to 0.25, and KiCad finds nothing on the board;
14. a fill whose corners taken out leave one hole in another is mended before anything is asked of it: no overlay with such a shape comes to an end;
15. a board with a picture of areas that forbid pours is done as any other;
16. ITS OWN SPOKES: a surface pad that asks for spokes by its own word, a track on either side of it, has one into the open and one into the strip between it and the
    next pad. At 0.2 mm the strip is gone and the pad has too few by KiCad's check: that face goes to 0.15 mm, the other to 0.25;
17. SLOT, with ties: a signal goes between two pads 4 mm wide that part the ground of its face. As near as a run pours it the ground passes there beside the line, 0.25 mm off it
    does not, and the line's return current has a way of 30 mm round by the pins of both halves. So the ties are asked for once more when the pours have changed: one then, none before. The
    board finished again stays as it is, to its pours' distances and spokes, and nobody asks about them. And KiCad is asked about the board with that second look's ties: a hole that has a
    spoke too few for one of them is joined solid then, and nothing else changes."""
import contextlib
import io
import os
import json
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import ground_finish as GF  # noqa: E402
import kicad_exact_fill as EF  # noqa: E402
from list_nets import board_grounds  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from pour_last import GROUND  # noqa: E402
from run_utils import evidence, tool  # noqa: E402
from synth import RoutingBoard  # noqa: E402

BAD, N = [], [0]
UID = {'F.Cu': 'aaaaaaaa-0000-4000-8000-000000000001', 'B.Cu': 'aaaaaaaa-0000-4000-8000-000000000002'}


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def written(path, draw, rect=False, more=''):
    b = RoutingBoard(30, 20)
    b.net('GND')
    draw(b)
    text = b.text()
    zones = ''.join(f'  (zone (net 1) (net_name "GND") (layer "{layer}") (uuid "{uid}") (name "{GROUND}") (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.1)\n'
                    '    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts (xy 0.3 0.3) (xy 29.7 0.3) (xy 29.7 19.7) (xy 0.3 19.7))))\n' for layer, uid in UID.items())
    text = text[:text.rstrip().rindex(')')] + more + zones + ')\n'
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text.replace('thru_hole circle', 'thru_hole rect') if rect else text)
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        f.write('{"board": {"design_settings": {"rules": {"min_clearance": 0.1, "min_resolved_spokes": 2}}}, "net_settings": {"classes": [{"name": "Default", "clearance": 0.1}]}}')
    return path


def settled(path, given=''):
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    text = open(path, encoding='utf-8').read()
    return (text, *GF.settle(text, pcb, set(board_grounds(pcb)), path, given))


def zone(text, layer):
    return next(text[a:b] for a, b in GF.blocks(text) if UID[layer] in text[a:b])


def pocket(b, pad):
    """a room of 4 x 4 mm on the front between tracks of T, its mouth 0.55 mm wide between their edges"""
    b.pad('J1', 5, 5, 'GND', 1.7, 1.7, tht=True)
    for a, c in (((24, 8), (20, 8)), ((20, 8), (20, 12)), ((20, 12), (24, 12)), ((24, 8), (24, 9.575)), ((24, 12), (24, 10.425))):
        b.seg(*a, *c, 'T')
    if pad:
        b.pad('S1', 22, 10, 'GND')


def header(b):
    for k in range(6):
        b.pad(f'G{k}', 10, 3 + 2.54 * k, 'GND', 1.7, 1.7, tht=True)
        b.pad(f'N{k}', 12.54, 3 + 2.54 * k, f'L{k}', 1.7, 1.7, tht=True)
        b.seg(12.54, 3 + 2.54 * k, 28, 3 + 2.54 * k, f'L{k}', w=0.2)
    b.seg(28.4, 0.4, 28.4, 19.6, 'E', w=0.2)
    for y in (0.6, 3 + 2.54 * 6):                   # (the lines' ends are closed on the right, and above and below the rows)
        b.seg(12.0, y, 28.4, y, 'E', w=0.2)


def main():
    with tempfile.TemporaryDirectory(prefix='ground_finish_') as td:
        at = lambda n: os.path.join(td, f'{n}.kicad_pcb')                                                    # noqa: E731

        def free(b):
            b.pad('J1', 5, 5, 'GND', 1.7, 1.7, tht=True)
            b.pad('J2', 15, 10, 'GND', 1.7, 1.7, tht=True)
            b.pad('S1', 22, 10, 'GND')
            b.seg(3, 15, 27, 15, 'T')
        text, new, said = settled(written(at('free'), free))
        if said['left'] == 'no KiCad to fill it':
            print('SKIP: no KiCad to fill the pours')
            return 77
        check('1. with nothing in the way both faces stand 0.25 off', said['distance'] == {'F.Cu': 0.25, 'B.Cu': 0.25} and '(clearance 0.25)' in zone(new, 'F.Cu'), said)
        check('1. ...the holes by spokes, the pads of a face solid', said['spokes'] == {'width': 0.2, 'gap': 0.5} and not said['solid'] and all(
            x in zone(new, 'B.Cu') for x in ('thru_hole_only', '(thermal_gap 0.5)', '(thermal_bridge_width 0.2)')), zone(new, 'B.Cu')[:260])
        _t, _n, said = settled(written(at('neck'), lambda b: pocket(b, True)))
        check('2. a face with a neck to a pad goes as far as leaves it', said['distance'] == {'F.Cu': 0.2, 'B.Cu': 0.25} and said['open'] == [0, 0], said)
        _t, _n, said = settled(written(at('piece'), lambda b: pocket(b, False)))
        check('3. ...and one with a neck to a piece without a pad too', said['distance'] == {'F.Cu': 0.2, 'B.Cu': 0.25}, said)
        check('12. ...by four fills: the pours as they were, 0.25, 0.2 and the spokes', said['fills'] == 4, said)

        def edge(b):
            free(b)
            b.pad('E1', 1.2, 10, 'GND', 1.7, 1.7, tht=True)
            for layer in ('F.Cu', 'B.Cu'):
                b.seg(0.6, 8.9, 6, 8.9, 'U', layer=layer)
        from circuit_record import save_circuit
        for what, record, spec in (('an antenna\'s', {'antenna': [{'part': 'J2', 'nets': ['T'], 'ohms': 50, 'why': 'a line to an antenna'}]}, None),
                                   ('one of a recorded gap', None, {'T': {'ohms': 50, 'coplanar_gap': 0.2}})):
            path = written(at('feed' + str(bool(record))), free)
            if record:
                with contextlib.redirect_stdout(io.StringIO()):
                    save_circuit(path, record, by='find-high-speed-nets')
            else:
                pro = path[:-len('kicad_pcb')] + 'kicad_pro'
                d = json.load(open(pro, encoding='utf-8'))
                d['kicad_routing_tools'] = {'net_impedance': spec}
                json.dump(d, open(pro, 'w', encoding='utf-8'))
            _t, _n, said = settled(path)
            check(f'11. {what}: its layer no farther than 0.2, the other as far as ever', said['distance'] == {'F.Cu': 0.2, 'B.Cu': 0.25}, said)
        stacked = ('  (footprint "synth:SJ" (layer "F.Cu") (uuid "synth-sj") (at 15 15)\n    (property "Reference" "SJ" (at 0 -2 0) (layer "F.SilkS") (uuid "synth-sjr"))\n'
                   + ''.join(f'    (pad "1" smd rect (at 0 0) (size 1.2 1.6) (layers "F.Cu" "F.Mask") (net 2 "T"){own} (uuid "synth-sj{k}"))\n' for k, own in enumerate((' (clearance 0.05)', ''))) + '  )\n')
        path = written(at('stacked'), free, more=stacked)
        _t, new, said = settled(path)
        check('13. a face with two pads on one place stands no nearer to them than it is to', said['distance'] == {'F.Cu': 0.1, 'B.Cu': 0.25} and said['spokes'] and said['fills'] <= 6, said)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(new)
        rows = GF.Said(new, path, ['GND'], near=True)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(new.replace(zone(new, 'F.Cu'), zone(new, 'F.Cu').replace('(clearance 0.1)', '(clearance 0.25)')))
        close = GF.Said(open(path, encoding='utf-8').read(), path, ['GND'], near=True)
        check('13. ...where KiCad finds nothing, and would have at 0.25', (dict(rows.near), dict(close.near)) == ({}, {'F.Cu': 1}), (rows.near, close.near))
        with contextlib.redirect_stdout(io.StringIO()):
            two = [GF.two_on_one_place(parse_kicad_pcb(p)) for p in (path, written(at('one'), free))]
        check('13. ...which it is asked where two pads lie on one place, and nowhere else', two == [True, False], two)
        import board_check
        import threading
        at_once, most, real = [0], [0], board_check.filled
        lock = threading.Lock()

        def counted(*a, **k):
            with lock:
                at_once[0] += 1
                most[0] = max(most[0], at_once[0])
            try:
                return real(*a, **k)
            finally:
                with lock:
                    at_once[0] -= 1
        board_check.filled = counted
        try:
            settled(written(at('one'), lambda b: pocket(b, True)))
        finally:
            board_check.filled = real
        check('12. one KiCad at a time', most[0] == 1, most[0])
        _t, new, said = settled(written(at('edge'), edge))
        check('4. a hole that would keep one spoke stays solid', said['solid'] == ['E1.1'] and new.count('(zone_connect 2)') == 1, said)
        shell = ('  (footprint "synth:P" (layer "F.Cu") (uuid "synth-e1") (at 1.2 10)\n    (property "Reference" "E1" (at 0 -2 0) (layer "F.SilkS") (uuid "synth-e1r"))\n'
                 + ''.join(f'    (pad "S1" thru_hole circle (at {a} {c}) (size 1.7 1.7) (drill 0.8) (layers "*.Cu" "*.Mask") (net 1 "GND") (uuid "synth-e1{k}"))\n'
                           for k, (a, c) in enumerate(((8, 0), (0, 0), (8, 6.5)))) + '  )\n')

        def beside(b):
            free(b)
            for layer in ('F.Cu', 'B.Cu'):
                b.seg(0.6, 8.9, 6, 8.9, 'U', layer=layer)
        _t, new, said = settled(written(at('shell'), beside, more=shell))
        solid = [m[1] for m in re.finditer(r'\(pad "S1" thru_hole circle \(at ([\d.]+ [\d.]+)\)(?:(?!\(pad )[\s\S])*?\(zone_connect 2\)', new)]
        check('4. ...and it alone of three holes with one number', said['solid'] == ['E1.S1'] and solid == ['0 0'] and new.count('(zone_connect 2)') == 1, (said, solid))

        def ringed(b):
            free(b)
            b.pad('E1', 15, 15.5, 'GND', 1.7, 1.7, tht=True)
            for layer in ('F.Cu', 'B.Cu'):
                for a, c in (((13.55, 14.05), (16.45, 14.05)), ((13.55, 14.05), (13.55, 16.95)), ((13.55, 16.95), (15.9, 16.95)), ((16.45, 14.05), (16.45, 16.4))):
                    b.seg(*a, *c, 'U', w=0.2, layer=layer)
        path = written(at('ringed'), ringed, rect=True)
        with open(path, encoding='utf-8') as f:
            text = re.sub(r'  \(segment \(start 3 15\)[^\n]*\n', '', f.read())        # (the line T would cross the ring)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
        _t, new, said = settled(path)
        check('12. ...and no ground is asked for twice, nor one with spokes that has lost a hold without them', said['fills'] == 7 + bool(EF._CHANGED_NOT_HERE), said['fills'])      # (a KiCad that cannot fill some pours alone is asked once more)
        check('4. so does one that no spoke reaches, and it alone', said['solid'] == ['E1.1'] and said['spokes'] and said['holes'] == 2 and said['open'][0] == said['open'][1] and new.count('(zone_connect 2)') == 1, said)
        _t, _n, said = settled(written(at('header'), header, rect=True))
        check('5. the spokes leave the strip that the fingers hang on', said['spokes'].get('gap') == 0.4 and not said['solid'] and set(said['distance'].values()) == {0.25}, said)

        part = ('  (footprint "synth:P" (layer "F.Cu") (uuid "synth-j9") (at 25 5)\n    (property "Reference" "J9" (at 0 -2 0) (layer "F.SilkS") (uuid "synth-j9r"))\n'
                '    (pad "1" thru_hole circle (at 0 0) (size 1.7 1.7) (drill 0.8) (layers "*.Cu" "*.Mask") (net 3 "VIN") (uuid "synth-j91"))\n'
                '    (pad "2" thru_hole circle (at 0 3) (size 1.7 1.7) (drill 0.8) (layers "*.Cu" "*.Mask") (net 1 "GND") (uuid "synth-j92"))\n  )\n')

        def words(b):
            free(b)
            b.net('VIN')
        path = written(at('words'), words, more=part)
        with open(path, encoding='utf-8') as f:
            text = f.read()
        own = re.sub(r'(\(pad "1" thru_hole circle \(at 0 0\) \(size 1\.7 1\.7\)[^\n]*?)\)\n', r'\1 (zone_connect 1))' + '\n', text, count=1)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(own)
        from circuit_record import save_circuit
        with contextlib.redirect_stdout(io.StringIO()):
            save_circuit(path, {'supply_line': [{'nets': ['VIN'], 'why': 'the board is fed by J9'}]}, by='a test')
        text, new, said = settled(path, given=zone(own, 'F.Cu'))
        check('6. a hole keeps its own word, and a supply\'s part is solid', own.count('(zone_connect 1)') == 1 and new.count('(zone_connect 1)') == 1 and said['solid'] == ['J9.2']
              and new.count('(zone_connect 2)') == 1, said)
        check('6. ...and a pour of the given board stays as it was', zone(new, 'F.Cu') == zone(own, 'F.Cu') and '(clearance 0.25)' in zone(new, 'B.Cu') and list(said['distance']) == ['B.Cu'], said['distance'])

        def chip(ref, x, holes):
            its = ''.join(f'    (pad "9" thru_hole circle (at {a} {b}) (size 0.5 0.5) (drill 0.2) (layers "*.Cu") (net 1 "GND") (uuid "synth-{ref}{k}"))\n' for k, (a, b) in enumerate(holes))
            return (f'  (footprint "synth:P" (layer "F.Cu") (uuid "synth-{ref}") (at {x} 10)\n    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS") (uuid "synth-{ref}r"))\n'
                    f'    (pad "9" smd rect (at 0 0) (size 3 3) (layers "F.Cu" "F.Mask") (net 1 "GND") (uuid "synth-{ref}p"))\n{its}  )\n')
        path = written(at('heat'), lambda b: b.pad('J1', 5, 5, 'GND', 1.7, 1.7, tht=True), more=chip('U1', 12, [(-0.8, -0.8), (0.8, -0.8), (-0.8, 0.8), (0.8, 0.8)]) + chip('X1', 22, [(0, 0)])
                       + '  (footprint "synth:H" (layer "F.Cu") (uuid "synth-h1") (at 5 15)\n    (property "Reference" "H1" (at 0 -4 0) (layer "F.SilkS") (uuid "synth-h1r"))\n'
                       + ''.join(f'    (pad "1" thru_hole circle (at {a} 0) (size {z} {z}) (drill {d}) (layers "*.Cu" "*.Mask") (net 1 "GND") (uuid "synth-h1{k}"))\n'
                                 for k, (a, z, d) in enumerate(((0, 6, 3.2), (-2.2, 0.6, 0.3), (2.2, 0.6, 0.3)))) + '  )\n')
        _t, new, said = settled(path)
        check('7. vias that lead heat stay solid, a pin in a surface pad does not', said['solid'] == ['H1.1'] * 3 + ['U1.9'] * 4 and new.count('(zone_connect 2)') == 7, said)

        def two(b):
            free(b)
            b.net('AGND')
            b.pad('A1', 5, 16, 'AGND', 1.7, 1.7, tht=True)
            b.pad('A2', 25, 16, 'AGND', 1.7, 1.7, tht=True)
        path = written(at('two'), two)
        with open(path, encoding='utf-8') as f:
            text = f.read()
        other = next(i for i, n in parse_kicad_pcb(path).nets.items() if n.name == 'AGND')
        back = zone(text, 'B.Cu')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text.replace(back, back.replace('(net 1) (net_name "GND")', f'(net {other}) (net_name "AGND")')))
        _t, new, said = settled(path)
        check('8. two grounds are set off and joined by spokes together', said['nets'] == ['AGND', 'GND'] and said['distance'] == {'F.Cu': 0.25, 'B.Cu': 0.25} and said['spokes']
              and said['holes'] == 4 and all('thru_hole_only' in zone(new, layer) for layer in UID) and said['fills'] <= 5, said)

        def run(*argv):
            r = subprocess.run([sys.executable, '-X', 'utf8', tool('ground_finish.py'), *argv], capture_output=True, text=True, encoding='utf-8', errors='replace')
            m = re.search(r'^JSON_SUMMARY: (.*)$', r.stdout, re.M)
            if r.returncode or not m:
                raise SystemExit('BROKEN TEST: ground_finish.py\n' + (r.stdout + r.stderr)[-900:])
            return json.loads(m[1]), r.stdout
        src, out = written(at('edge'), edge), at('out')
        did, said = run(src, out)
        with open(evidence(out), encoding='utf-8') as f, open(src, encoding='utf-8') as g:
            now, was = f.read(), g.read()
        bare = lambda t: re.sub(r'\s+', ' ', re.sub(r'\(zone\b[\s\S]*?\(polygon', '(polygon', t.replace('(zone_connect 2)', ''))).replace(' )', ')')     # noqa: E731
        check('9. the command changes the pours and marks the solid hole, nothing else', bare(now) == bare(was) and now.count('(zone_connect 2)') == 1 and did['solid'] == ['E1.1'] and did['holes'] == 2, did)
        check('9. ...and says so', 'Ground: F.Cu/B.Cu 0.25 mm off the other nets' in said and '2 soldered pin(s) by spokes, 1 hole(s) solid' in said, said[-400:])
        did, _said = run(src, out, '--given', src)
        with open(out, encoding='utf-8') as f:
            check('9. a board whose pours are all its own stays as it is', did['left'] and f.read() == was, did)
        import kicad_oracle
        real, kicad_oracle.find_kicad_cli = kicad_oracle.find_kicad_cli, lambda warn=True: None
        text, new, did = settled(src)
        kicad_oracle.find_kicad_cli = real
        check('9. without a KiCad it stays too', did['left'] == 'no KiCad to fill it' and new == text, did)
        import autoroute as AP
        was, a = {'open': 1, 'drc': 0}, {'grounds': ['GND'], 'via': 0.6, 'drill': 0.3}
        size, tie = ['--via-size', '0.6', '--via-drill', '0.3'], {'said': 'so', 'left': '', 'open': [1, 1], 'ties': [{'kind': 'gap'}]}

        def chain(answers):
            """(what finish_ground gives on a chain whose steps end so, [(the board, what the tool said, its grade)], what it asked for, what it told)"""
            its, asked_, told, now = list(answers), [], [], []

            def step(tool_, args, tag, parent=None, hold=False):
                asked_.append((tool_, args, tag, parent))
                now[:] = [its.pop(0)]
                return now[0][0], now[0][1], None
            ch = SimpleNamespace(cur=None, given=None, run=step, grade=lambda b, before=None: now[0][2], end_step=lambda **kw: told.append(kw), decide=lambda tag, kept, w: told.append((tag, kept, w)))
            return AP.finish_ground(ch, a, 'old', was), asked_, told
        plain = {**tie, 'ties': []}
        for why, answers, want in (('as good', [('new', tie, {'open': 1, 'drc': 0})], ('new', {'open': 1, 'drc': 0}, 1)), ('a net more open, and no tie laid', [('new', plain, {'open': 2, 'drc': 0})], ('old', was, None)),
                                   ('the step failed', [(None, None, None)], ('old', was, None)),
                                   ('a violation more with its ties, none without', [('new', tie, {'open': 1, 'drc': 1}), ('bare', plain, {'open': 1, 'drc': 0})], ('bare', {'open': 1, 'drc': 0}, 1)),
                                   ('a violation more both ways', [('new', tie, {'open': 1, 'drc': 1}), ('bare', plain, {'open': 1, 'drc': 1})], ('old', was, None))):
            got, asked_, told = chain(answers)
            rows = [('ground_finish', ['{IN}', '{OUT}', *size], 'ground_finish', None), ('ground_finish', ['{IN}', '{OUT}'], 'ground_finish_untied', 'ground_finish')][:len(answers)]
            check(f'10. {why}: the {want[0]} board ships', got == want and asked_ == rows, (got, asked_, told))
        got, _asked, told = chain([('new', {'left': 'no pour of the run on a ground net', 'ties': []}, None)])
        check('10. nothing to do: the board stays, ungraded, and that is said', got == ('old', was, None) and told == [{'result': 'no pour of the run on a ground net'}], (got, told))
        got, _asked, told = chain([('new', {'left': 'no pour of the run on a ground net', 'said': 'so', 'open': [], 'ties': [{'kind': 'gap'}]}, {'open': 1, 'drc': 0})])
        check('10. a pour that stays may get its ties: that board is graded and ships', got == ('new', {'open': 1, 'drc': 0}, None) and told[-1] == ('ground_finish', True, 'so'), (got, told))
        import math
        picture = ''.join(f'\t(zone (net 0) (net_name "") (layer "F.Cu") (uuid "{n:08d}-0000-4000-8000-000000000015") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
                          f'\t\t(keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour not_allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n\t\t(polygon (pts '
                          + ' '.join(f'(xy {9 + n % 20 * 0.5 + 0.1 * math.cos(k / 16):.4f} {1 + n // 20 * 0.3 + 0.1 * math.sin(k / 16):.4f})' for k in range(100)) + ')))\n' for n in range(200))
        path = written(at('picture'), free)
        with open(path, encoding='utf-8') as f:
            plain = f.read()
        end = plain.rindex(')')
        with contextlib.redirect_stdout(io.StringIO()):
            (now, did), (_now, other) = (GF.settle(text, parse_kicad_pcb(path), {'GND'}, path) for text in (plain[:end] + picture + plain[end:], plain))
        check('15. a board with a picture in it is done as any other', picture in now and not did['left'] and did['distance'] == other['distance'] and did['holes'] == other['holes'], (did, other))
        own = ('  (footprint "synth:SS" (layer "F.Cu") (uuid "synth-ss") (at 22 6)\n    (property "Reference" "SS" (at 0 -2 0) (layer "F.SilkS") (uuid "synth-ssr"))\n'
               '    (pad "1" smd rect (at 0 0) (size 1.6 0.8) (layers "F.Cu" "F.Mask") (net 1 "GND") (zone_connect 1) (thermal_gap 0.2) (thermal_bridge_width 0.2) (uuid "synth-ss1"))\n'
               '    (pad "2" smd rect (at 0 1.28) (size 1.6 0.8) (layers "F.Cu" "F.Mask") (net 2 "T") (uuid "synth-ss2"))\n  )\n')

        def shut_in(b):
            free(b)
            for x in (20.85, 23.15):
                b.seg(x, 5, x, 8, 'U')
        path = written(at('own'), shut_in, more=own)
        _t, new, said = settled(path)
        few = [len(GF.Said(new.replace('(clearance 0.15)', f'(clearance {mm:g})'), path, ['GND']).starved) for mm in (0.15, 0.2)]
        check('16. a face stays as near as a pad with a word of its own needs for its spokes', said['distance'] == {'F.Cu': 0.15, 'B.Cu': 0.25} and new.count('(zone_connect 1)') == 1, said)
        check('16. ...where KiCad finds nothing, and would have at 0.2', few[0] == 0 and few[1] > 0, few)
        def slot(b):
            for ref, x, y in (('J1', 2, 10), ('J2', 18.7, 12.2)):
                b.pad(ref, x, y, 'GND', 1.7, 1.7, tht=True)
            for ref, y in (('W1', 4.85), ('W2', 15.15)):        # (0.7 mm from the line's middle to the copper on either side, over 4 mm)
                b.pad(ref, 15, y, 'W', 4, 8.9)
            b.seg(5, 10, 25, 10, 'T', w=0.25)
        from ground_ties import ties as asked_once
        path = written(at('slot'), slot)
        before = asked_once(parse_kicad_pcb(path), path, 0.45, 0.2)[1]['ties']
        out, again = at('slot_out'), at('slot_again')
        did, said = run(path, out, '--via-size', '0.45', '--via-drill', '0.2')
        ties = [(t['kind'], t['for'], t['net']) for t in did['ties']]
        check('17. the ties are asked for once more when the ground stands farther off', before == [] and did['distance'] == {'F.Cu': 0.25, 'B.Cu': 0.25} and ties == [('gap', 'T', 'GND')]
              and 9 < did['ties'][0]['x'] < 13 and '1 via(s) tie the ground of the layers: 1 where one crosses a cut in the ground' in said, (before, did))
        did, _said = run(out, again, '--via-size', '0.45', '--via-drill', '0.2')
        with open(evidence(again), encoding='utf-8') as f, open(out, encoding='utf-8') as g:
            now, was = f.read(), g.read()
        check('17. ...and the board finished again is the same, its pours not asked about', now == was and did['ties'] == [] and did['fills'] == 0 and did['left'], did)
        class Told(GF.Said):
            """KiCad's answers, but for the board with the second look's tie: a hole of J1 has a spoke too few there, until it is solid"""
            def __init__(self, text_, *a, **k):
                super().__init__(text_, *a, **k)
                if '(free yes)' in text_ and '(zone_connect 2)' not in text_:
                    self.starved = {('F.Cu', (2.0, 10.0))}
        got = {}
        for name, says in (('as it is', GF.Said), ('too few', Told)):
            real, GF.Said = GF.Said, says
            try:
                with contextlib.redirect_stdout(io.StringIO()), open(path, encoding='utf-8') as f:
                    got[name] = GF.finish(f.read(), parse_kicad_pcb(path), {'GND'}, path, '', 0.45, 0.2)
            finally:
                GF.Said = real
        (one, did1), (two, did2) = got['as it is'], got['too few']
        no_ids = lambda t: re.sub(r'\(uuid "[^"]*"\)', '', t)                       # noqa: E731
        check('17. ...a hole short of a spoke by the second look\'s tie is joined solid, and that is all that changes', did1['solid'] == [] and did2['solid'] == ['J1.1'] and did2['holes'] == did1['holes'] - 1
              and did2['fills'] == did1['fills'] + 1 and two.count('(zone_connect 2)') == 1 and ''.join(no_ids(two).replace('(zone_connect 2)', '').split()) == ''.join(no_ids(one).split())
              and 'by_spokes' not in did1, ({k: did1[k] for k in ('solid', 'holes', 'fills')}, {k: did2[k] for k in ('solid', 'holes', 'fills')}, two.count('(zone_connect 2)')))
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('ground_finish.py'), path, out, '--via-size', '0.45'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('17. a size without a drill is refused', r.returncode == 2 and '--via-size and --via-drill go together' in r.stderr, r.stderr[-300:])
        import shapely
        whole, inner, hole = ([(k, k), (10 - k, k), (10 - k, 10 - k), (k, 10 - k)] for k in (0, 2, 4))
        nested, fill = shapely.Polygon(whole, [inner, hole]), GF.Said.__new__(GF.Said)
        fill._ground, fill.islands, real = {}, {'F.Cu': [whole]}, shapely.union_all
        shapely.union_all = lambda _shapes: SimpleNamespace(simplify=lambda _mm: nested)
        try:
            shape = fill.ground('F.Cu')
        finally:
            shapely.union_all = real
        check('14. a hole in a hole is mended', not nested.is_valid and shape.is_valid and abs(shape.area - 64) < 5, (shape.is_valid, shape.area))
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
