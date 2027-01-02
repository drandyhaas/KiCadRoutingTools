#!/usr/bin/env python3
"""grow_vias.py: every small via of a finished board at the size the run was asked for, or as near to it as there is room.

  python3 tests/test_grow_vias.py

THE SIZES (sizes_between), 0.45/0.20 the fab's standard class, no ring under 0.05.

1. from 0.25/0.15 to 0.6/0.3: the class's hole first, with the ring it has, then the ring in steps of 0.05 up to the class's via, the one asked
   for last; from 0.45/0.20 only that one; a wider hole alone counts; from the size asked for, or a larger one, none;
2. a hole of 0.15 with a wider ring: the class's hole fits in the same copper, but for a board that asks for that ring.

A BOARD of two layers, 0.1 mm clearance, 0.5/0.3 asked for, each net a pad on the front, a via of 0.25/0.15 and a pad on the back; a track of
another net beside the via leaves it so much room and no more.

3. nothing near: the size asked for; room for 0.42 mm: 0.40/0.20; for 0.32: 0.30/0.20; between two tracks 0.56 mm apart: it stays, and is named with
   what holds it;
4. two of two nets 0.5 mm apart: both take the same step, none the room of the other;
5. the two vias of a pair: as large as the narrower place lets the one of them be, both;
6. a pad of its own net beside it: the ring does not grow onto it;
7. a via the given board has as well stays; one it has not grows though it is locked (the bus step's lock), and stays locked; one a sense
   group holds stays;
8. nothing of the file is another but the size and the drill of those vias, the place of those that stepped aside, and the tracks led on to them; no
   violation, no net open (check_drc, check_connected);
9. a wider class: its clearance holds the via, not the Default class's.

A STEP ASIDE, for a via that has no room for the class's hole where it stands.

10. one that lacks 0.03 mm stands 0.025 mm off it afterwards and no farther, its tracks led on at 0, 45 or 90 degrees, a locked one's locked; where it has the room it
    stays where it is, though it could be larger elsewhere; and it steps into no opening of the mask of an outer layer when it is an inner one that holds it;
    From two places as near it takes the one from which no track of its net turns back sharply, though the other were nearer; none is moved off a pad's edge into such a turn;
    A track that ends beside the via's middle, in its ring, is led to it: no joint by the rims alone (check_drc's segment-endpoint-gap);
11. two of one net whose holes stand as near as they may step apart, and both grow;
12. the two vias of a pair step the same way, as far, the partner as it is where it is as large as asked for, and each keeps its distance from the place that the other one
    has then; one of a pair whose partner has none beside it does not;
13. one that stands in a pad steps aside in it, as long as its hole is whole in the pad, and else stays, whether a track of that layer comes to it or not; and one that
    touches a pad with its rim alone does not step into its edge, but over it, whole into the pad;
14. a net whose length or shape was asked for: its via does not move.

A HOLE THAT THE EDGE OF A PAD CUTS, 0.5/0.3 mm, a pad of 0.6.

19. one whose middle lies 0.1 mm inside goes in until it is whole there; one 0.1 mm outside goes 0.05 mm farther off, and as much more as the solder mask's opening reaches,
    each with its tracks; one in a pad just as wide as the hole goes to its very middle; in a pad narrower than the hole it stays; one that is whole or clear stays;
    a small one that lacks room for the class's hole where it stands gets it by the same step, and no larger hole than fits its pad;
20. one that lies on no solder afterwards loses the marks for filled and capped, one whose ring lies on the pad still keeps them, a via that did not move too;
21. the via of the other line of its pair goes with it.

A POUR of ground on the back that reaches a pad of its own only between two vias, as wide there as it may be read.

15. there both grow only as far as the neck lets them; with a second way for the pour they grow as asked;
16. a via whose step aside would squeeze the neck goes back to where it stood, and no track is left of it;
23. and so does one that has come into the room of a via that goes back;

THE CHAIN.

17. autoroute.plan_steps names the step twice, for the holes after the supplies and before the stairs are taken out, for the rings after the power tracks; the skill
    and manifest_to_plan know it, and grow_small_vias ships the board with it only where it grades no worse;
18. at the end the run names the vias that are finer still than the fab's standard class drills, none of the given board's, and none that is as
    fine as it was asked for;
22. --holes-only: every via gets the class's hole with the least copper round it, by a step aside too, and none more.

THE BOARD'S OWN LEAST VIA larger than any size of the fab's (--escalation board).

24. that one is the standard class and the finest at once, and the step runs.
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read                           # noqa: E402

LAYERS = ('\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t\t(1 "F.Mask" user)\n\t\t(3 "B.Mask" user)\n'
          '\t\t(5 "F.SilkS" user)\n\t\t(7 "B.SilkS" user)\n\t)\n')
RULES = {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_via_diameter': 0.25, 'min_through_hole_diameter': 0.15, 'min_hole_to_hole': 0.2,
         'min_hole_clearance': 0.1, 'min_via_annular_width': 0.05, 'min_copper_edge_clearance': 0.2}


def ident():
    return f'(uuid "{uuid.uuid4()}")'


class Board:
    """a board's text, 30 x 20 mm"""

    def __init__(self):
        self.parts, self.copper, self.zones, self.n = [], [], [], 0

    def pad(self, net, x, y, layer='F.Cu', size=0.6, opened=None):
        self.n += 1
        side = layer[0]
        self.parts.append(f'\t(footprint "synth:P" (layer "{layer}") {ident()} (at {x} {y})\n\t\t(property "Reference" "TP{self.n}" (at 0 -1 0) (layer "{side}.SilkS") {ident()}'
                          f' (effects (font (size 0.5 0.5) (thickness 0.08))))\n\t\t(pad "1" smd rect (at 0 0) (size {size} {size}) (layers "{layer}"'
                          + (f' "{side}.Mask") (solder_mask_margin {opened})' if opened else ')') + f' (net "{net}") {ident()})\n\t)\n')

    def track(self, net, x1, y1, x2, y2, layer='F.Cu', width=0.1):
        self.copper.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {width}) (layer "{layer}") (net "{net}") {ident()})\n')

    def via(self, net, x, y, size=0.25, drill=0.15, more=''):
        u = str(uuid.uuid4())
        self.copper.append(f'\t(via (at {x} {y}) (size {size}) (drill {drill}) (layers "F.Cu" "B.Cu"){more} (net "{net}") (uuid "{u}"))\n')
        return u

    def way(self, net, x, y, left=2.0, right=2.0, pad=0.4, **kw):
        """a pad on the front LEFT of a via at (x, y), one on the back RIGHT of it"""
        self.pad(net, round(x - left, 3), y, size=pad)
        self.track(net, round(x - left, 3), y, x, y)
        self.track(net, x, y, round(x + right, 3), y, 'B.Cu')
        self.pad(net, round(x + right, 3), y, 'B.Cu', size=pad)
        return self.via(net, x, y, **kw)

    def beside(self, net, x, y, up=1):
        """a track of NET past the via at (x, .), over it or, UP -1, under it, its two pads at the ends"""
        off = round(y - 0.9 * up, 3)
        self.pad(net, x - 1.3, off)
        self.track(net, x - 1.3, off, x - 0.4, y)
        self.track(net, x - 0.4, y, x + 0.4, y)
        self.track(net, x + 0.4, y, x + 1.3, off)
        self.pad(net, x + 1.3, off)

    def pour(self, net, layer, pts):
        self.zones.append(f'\t(zone (net "{net}") (layer "{layer}") {ident()} (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.1)'
                          ' (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pts) + ')))\n')

    def text(self, groups='', inner=0):
        between = ''.join(f'\t\t({4 + 2 * i} "In{i + 1}.Cu" signal)\n' for i in range(inner))
        return ('(kicad_pcb\n\t(version 20260206)\n\t(generator "synth")\n\t(generator_version "10.0")\n\t(general (thickness 1.6))\n\t(paper "A4")\n'
                + LAYERS.replace('\t\t(2 "B.Cu"', between + '\t\t(2 "B.Cu"')
                + '\t(setup (pad_to_mask_clearance 0))\n' + ''.join(self.parts) + ''.join(self.copper)
                + f'\t(gr_rect (start 0 0) (end 30 20) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts") {ident()})\n' + ''.join(self.zones) + groups + ')\n')


def write(path, text, classes=(), patterns=()):
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    default = {'name': 'Default', 'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.5, 'via_drill': 0.3, 'priority': 2147483647}
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': RULES}}, 'net_settings': {'classes': [default, *classes], 'netclass_patterns': list(patterns)}}, f)
    return path


def bare(text):
    """TEXT without its tracks and vias: the board as the run was given it"""
    return re.sub(r'\t\((?:segment|via) .*\n', '', text)


def grown(td, name, text, given=None, size=0.5, drill=0.3, **kw):
    """({net: [(size, drill)]}, the summary, the text) of the board after the step"""
    a, b = write(os.path.join(td, f'{name}.kicad_pcb'), text, **kw), os.path.join(td, f'{name}_out.kicad_pcb')
    g = write(os.path.join(td, f'{name}_given.kicad_pcb'), bare(text) if given is None else given, **kw)
    r = subprocess.run([sys.executable, tool('grow_vias.py'), a, b, '--given', g, '--via-size', str(size), '--via-drill', str(drill)],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    check(f'{name}: the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-1500:])
    pcb, out = read(evidence(b, 'the board with the vias')), {}
    for v in pcb.vias:
        out.setdefault(pcb.nets[v.net_id].name, []).append((v.size, v.drill))
    return out, json.loads(r.stdout.split('JSON_SUMMARY: ')[1]), open(b, encoding='utf-8').read()


def main():
    from grow_vias import sizes_between
    fab, ring = (0.45, 0.20), 0.05
    got = sizes_between((0.25, 0.15), (0.6, 0.3), fab, ring)
    check('1. the class\'s hole, its ring, the size asked for', got == [(0.3, 0.2), (0.35, 0.2), (0.4, 0.2), (0.45, 0.2), (0.6, 0.3)], f'{got}')
    got = [sizes_between(a, b, fab, ring) for a, b in (((0.45, 0.2), (0.6, 0.3)), ((0.45, 0.2), (0.45, 0.3)), ((0.6, 0.3), (0.6, 0.3)), ((0.7, 0.3), (0.6, 0.3)))]
    check('1. what is the class\'s own already, a wider hole alone, nothing to gain', got == [[(0.6, 0.3)], [(0.45, 0.3)], [], []], f'{got}')
    got = sizes_between((0.3, 0.15), (0.45, 0.2), fab, ring), sizes_between((0.3, 0.15), (0.45, 0.2), fab, 0.1)
    check('2. the hole in the copper it has, but for a board that asks for the ring', got == ([(0.3, 0.2), (0.35, 0.2), (0.4, 0.2), (0.45, 0.2)], [(0.35, 0.2), (0.4, 0.2), (0.45, 0.2)]), f'{got}')

    with tempfile.TemporaryDirectory(prefix='grow_vias_') as td:
        b = Board()
        b.way('FREE', 4, 3)
        for net, x, y, off in (('A', 12, 3, 0.36), ('B', 20, 3, 0.31)):
            b.way(net, x, y)
            b.beside(net + 'X', x, round(y - off, 3))
        b.way('C', 4, 8)
        b.beside('CX', 4, 7.72)
        b.beside('CY', 4, 8.28, up=-1)
        b.way('E1', 11.0, 8, left=2.0, right=-2.0)
        b.way('E2', 11.5, 8, left=-2.0, right=2.0)
        b.way('D_P', 20, 8)
        b.way('D_N', 20, 8.6)
        b.beside('NX', 20, 8.6 + 0.31, up=-1)
        b.way('T', 4, 13)
        b.via('T', 4, 13.37)
        b.track('T', 4, 13, 4, 13.37)
        b.way('O', 12, 13)
        b.pad('O', 12.0, 13.48, size=0.6)
        b.track('O', 12.0, 13, 12.0, 13.48)
        text = b.text()
        now, said, new = grown(td, 'room', text)
        one = {n: s[0] for n, s in now.items() if len(s) == 1}
        check('3. the size asked for, 0.40, 0.30, none', (one['FREE'], one['A'], one['B'], one['C']) == ((0.5, 0.3), (0.4, 0.2), (0.3, 0.2), (0.25, 0.15)),
              f"{one['FREE']} {one['A']} {one['B']} {one['C']}")
        left = {q['net']: q['held_by'] for q in said['left']}
        check('3. what stays is named, with what holds it', left == {'C': 'copper on F.Cu'}, f'{left}')
        check('4. two side by side share the room', one['E1'] == one['E2'] == (0.4, 0.2), f"{one['E1']} {one['E2']}")
        check('5. the vias of a pair stay alike', one['D_P'] == one['D_N'] == (0.3, 0.2), f"{one['D_P']} {one['D_N']}")
        check('6. its ring does not grow onto a pad of its net', one['O'] == (0.35, 0.2), f"{one['O']}")
        stood = {v.uuid: (v.x, v.y) for v in read(os.path.join(td, 'room.kicad_pcb')).vias}
        pcb = read(os.path.join(td, 'room_out.kicad_pcb'))
        went = {pcb.nets[v.net_id].name: (stood[v.uuid], (v.x, v.y)) for v in pcb.vias if (v.x, v.y) != stood[v.uuid]}
        check('11. two holes too near step apart, and both grow', set(went) == {'T'} and said['aside'] == 2 and now['T'] == [(0.45, 0.2)] * 2, f"{went} {now['T']}")
        had, has = text.split('\n'), new.split('\n')
        lines = [(p, q) for p, q in zip([s for s in had if s.startswith('\t(via')], [s for s in has if s.startswith('\t(via')]) if p != q]
        bare_of = lambda p, tokens: re.sub(rf'\((?:{tokens}) [-\d. ]+\)', '', p)                             # noqa: E731
        rest = iter(s for s in has if not s.startswith('\t(via'))
        check('8. the rest of the file is as it was', len(lines) == said['grown'] and all(bare_of(p, 'size|drill|at') == bare_of(q, 'size|drill|at') for p, q in lines)
              and sum(bare_of(p, 'size|drill') != bare_of(q, 'size|drill') for p, q in lines) == 2 and next((s for s in had if not s.startswith('\t(via') and s not in rest), None) is None,
              f"{len(lines)} {said['grown']} {[(p, q) for p, q in lines if bare_of(p, 'size|drill|at') != bare_of(q, 'size|drill|at')][:2]}")
        out = os.path.join(td, 'room_out.kicad_pcb')
        for tool_ in ('check_drc.py', 'check_connected.py'):
            r = subprocess.run([sys.executable, tool(tool_), out], capture_output=True, text=True, encoding='utf-8', errors='replace')
            check(f'8. {tool_} finds nothing', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-900:])
        from grow_vias import fine_vias
        ends, before = read(out), read(os.path.join(td, 'room_given.kicad_pcb'))
        got = [[q['net'] for q in fine_vias(*q)] for q in ((ends, before, 0.3), (ends, before, 0.2), (ends, ends, 0.3), (ends, before, 0.15))]
        check('18. the vias that are finer still', got == [['C']] * 2 + [[], []], f'{got}')
        import autoroute
        end = autoroute.of_the_shipped(out, dict(grid=0.1, power_widths={}, drill=0.3), os.path.join(td, 'room_given.kicad_pcb'))
        check('18. ...in what the run says of its board', [(q['net'], q['at']) for q in end['fine_vias']] == [('C', [4.0, 8.0])], f"{end['fine_vias']}")

        b = Board()
        mine = b.way('MINE', 4, 3)
        lane = b.way('LANE', 12, 3, more=' (locked yes)')
        held = b.way('HELD', 20, 3)
        b.way('NEW', 4, 8)
        text = b.text(f'\t(group "sense:TP5.1" {ident()} (members "{held}"))\n')
        keep = re.search(r'\t\(via .*"MINE".*\n', text).group(0)
        now, said, new = grown(td, 'whose', text, given=bare(text).replace('\t(gr_rect', keep + '\t(gr_rect'))
        check('7. a via of the given board, and one a sense group holds, stay', now['MINE'] == [(0.25, 0.15)] and now['HELD'] == [(0.25, 0.15)], f'{now}')
        check('7. the run\'s own grow, a lane\'s too, and that keeps its lock', now['NEW'] == now['LANE'] == [(0.5, 0.3)] and f'(locked yes) (net "LANE") (uuid "{lane}")' in new
              and mine in new, f'{now}')

        b = Board()
        for net, x in (('WIDE', 4), ('THIN', 12)):
            b.way(net, x, 3)
            b.beside(net + 'X', x, 3 - 0.4)
        now, _said, _new = grown(td, 'class', b.text(), classes=[{'name': 'far', 'clearance': 0.2, 'track_width': 0.1, 'via_diameter': 0.5, 'via_drill': 0.3, 'priority': 0}],
                                 patterns=[{'netclass': 'far', 'pattern': 'WIDEX'}])
        check('9. the neighbour\'s class holds the via off', now['WIDE'] == [(0.3, 0.2)] and now['THIN'] == [(0.5, 0.3)], f'{now}')

        def places(name):
            """({net: [(how far the via went, in x and y)]}, {net: [the tracks that came]}) of the board NAME, by its file before and after"""
            a, b = read(os.path.join(td, f'{name}.kicad_pcb')), read(os.path.join(td, f'{name}_out.kicad_pcb'))
            stood, had = {v.uuid: v for v in a.vias}, {s.uuid for s in a.segments}
            off, led = {}, {}
            for v in b.vias:
                off.setdefault(b.nets[v.net_id].name, []).append((round(v.x - stood[v.uuid].x, 4), round(v.y - stood[v.uuid].y, 4)))
            for s in b.segments:
                if s.uuid not in had:
                    led.setdefault(b.nets[s.net_id].name, []).append(s)
            return off, led
        b = Board()
        b.way('S', 4, 3, more=' (locked yes)')
        b.beside('SX', 4, 3 - 0.275)
        b.way('B', 12, 3)
        b.beside('BX', 12, 3 - 0.31)
        b.way('Q_P', 20, 3)
        b.way('Q_N', 20, 3.6)
        b.beside('QX', 20, 3.6 + 0.275, up=-1)
        b.way('L', 4, 8)
        b.beside('LX', 4, 8 - 0.275)
        # (a via in a pad of the front, a track to it on the back alone, between two others 0.56 mm apart that end beside it: it has room 0.125 mm farther on)
        for net, x, size in (('IN', 12, 0.5), ('OUT', 20, 0.4), ('WITH', 12, 0.4)):
            y0 = 13 if net == 'WITH' else 8
            b.pad(net, x, y0, size=size)
            b.track(net, x, y0, x + 2.0, y0, 'B.Cu')
            b.pad(net, x + 2.0, y0, 'B.Cu', size=0.4)
            b.via(net, x, y0)
            for dy, other in ((-0.28, 'X'), (0.28, 'Y')):
                b.track(net + other, x - 1.5, round(y0 + dy, 3), x, round(y0 + dy, 3), 'B.Cu')
                b.pad(net + other, x - 1.5, round(y0 + dy * 1.5, 3), 'B.Cu', size=0.3)
            if net == 'WITH':
                b.track(net, x, y0, x + 2.0, y0)
                b.pad(net, x + 2.0, y0, size=0.4)
        b.way('K_P', 20, 13)
        b.beside('KX', 20, 13 - 0.275)
        b.pad('K_N', 18, 15, size=0.4)
        b.track('K_N', 18, 15, 22, 15)
        b.pad('K_N', 22, 15, size=0.4)
        b.way('RIM', 4, 17, left=2.0)
        b.pad('RIM', 4, 17.3, size=0.4)
        b.track('RIMX', 2.5, 17 - 0.275, 5.5, 17 - 0.275, 'B.Cu')
        b.pad('RIMX', 5.5, 17 - 0.275, 'B.Cu', size=0.2)
        text = b.text()
        now, said, new = grown(td, 'aside', text)
        off, led = places('aside')
        at_45 = lambda s: s.start_x == s.end_x or s.start_y == s.end_y or abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y)) < 1e-6   # noqa: E731
        check('10. a via that lacks a hair steps aside by one', off['S'] == [(0.0, 0.025)] and now['S'] == [(0.3, 0.2)], f"{off['S']} {now['S']}")
        check('10. its tracks are led on to it, at 0, 45 or 90, locked as it is', sorted(s.layer for s in led['S']) == ['B.Cu', 'F.Cu'] and all(at_45(s) for ss in led.values() for s in ss)
              and all(s.locked for s in led['S']) and not any(s.locked for s in led['Q_P']), f"{led['S']}")
        check('10. one with room for the hole stays where it is', off['B'] == [(0.0, 0.0)] and now['B'] == [(0.3, 0.2)] and 'B' not in led, f"{off['B']} {now['B']}")
        check('12. the vias of a pair step aside together', off['Q_P'] == off['Q_N'] == [(0.0, -0.025)] and now['Q_P'] == now['Q_N'] == [(0.3, 0.2)], f"{off['Q_P']} {off['Q_N']} {now['Q_P']}")
        left = {q['net']: q['held_by'] for q in said['left']}
        check('12. ...and one alone stays, and that is said', off['K_P'] == [(0.0, 0.0)] and now['K_P'] == [(0.25, 0.15)]
              and left['K_P'] == 'copper on F.Cu (the other line of its pair has no via beside it)', f"{off['K_P']} {now['K_P']} {left}")
        check('13. one in a pad stays in it', off['IN'] == [(0.125, 0.0)] and now['IN'] == [(0.3, 0.2)] and off['OUT'] == off['WITH'] == [(0.0, 0.0)]
              and now['OUT'] == now['WITH'] == [(0.25, 0.15)], f"{off['IN']} {off['OUT']} {off['WITH']} {now['IN']} {now['OUT']} {now['WITH']}")
        check('13. ...and one beside a pad does not step into its edge, but over it', off['RIM'] == [(0.0, 0.2)] and now['RIM'] == [(0.45, 0.2)], f"{off['RIM']} {now['RIM']}")
        out = os.path.join(td, 'aside_out.kicad_pcb')
        for tool_ in ('check_drc.py', 'check_connected.py'):
            r = subprocess.run([sys.executable, tool(tool_), out], capture_output=True, text=True, encoding='utf-8', errors='replace')
            check(f'8. {tool_} finds nothing there either', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-900:])
        b = Board()
        for net, x, opened in (('SHUT', 4, 0.3), ('CLEAR', 12, 0.12)):
            b.way(net, x, 3)
            b.track(net + 'X', x - 1.5, 3 - 0.275, x + 1.5, 3 - 0.275, 'In1.Cu')
            b.pad(net + 'M', x, 3.45, size=0.2)
            b.copper.append(f'\t(gr_rect (start {x - opened} {3.45 - opened}) (end {x + opened} {3.45 + opened}) (stroke (width 0) (type solid)) (fill yes) (layer "F.Mask") {ident()})\n')
        now, _said, _new = grown(td, 'mask', b.text(inner=2))
        off, _led = places('mask')
        check('10. ...nor into an opening of the mask, when an inner layer holds it', off['SHUT'] == [(0.0, 0.0)] and now['SHUT'] == [(0.25, 0.15)] and off['CLEAR'] == [(0.0, 0.025)]
              and now['CLEAR'] == [(0.3, 0.2)], f'{off} {now}')

        # (a track of the front comes to it from below on the left, one of the back from the right; it lacks room above. Straight down is nearest, and turns the first back)
        b = Board()
        b.pad('H', 2.6, 4.4)
        b.track('H', 2.6, 4.4, 4, 3)
        b.track('H', 4, 3, 6, 3, 'B.Cu')
        b.pad('H', 6, 3, 'B.Cu')
        b.via('H', 4, 3)
        b.track('HX', 2.5, 3 - 0.275, 5.5, 3 - 0.275, 'B.Cu')
        b.pad('HX', 2.5, 3 - 0.275, 'B.Cu', size=0.2)
        now, _said, _new = grown(td, 'hook', b.text())
        off, _led = places('hook')
        import via_places
        pcb = read(os.path.join(td, 'hook.kicad_pcb'))
        turns = [via_places._hooks(pcb, list(pcb.vias))(*q) for q in ((1, 0), (1, -1), (0, 1), (-1, 1), (1, 1), (-1, -1), (-1, 0), (0, -1))]
        check('10. the nearest place from which no track turns back sharply', now['H'] == [(0.3, 0.2)] and off['H'] == [(-0.025, 0.025)] and turns == [0, 1, 1, 0, 1, 0, 1, 0], f"{off['H']} {turns}")

        # (it has room 0.125 mm farther to the right, out of reach of the track that ends 0.1 mm beside its middle)
        b = Board()
        b.pad('J', 2, 3.07)
        b.track('J', 2, 3.07, 3.93, 3.07)
        b.track('J', 4, 3, 6, 3, 'B.Cu')
        b.pad('J', 6, 3, 'B.Cu')
        b.via('J', 4, 3)
        for y, net in ((2.72, 'JX'), (3.28, 'JY')):
            b.track(net, 2.5, y, 4, y, 'B.Cu')
            b.pad(net, 2.5, round(3 + (y - 3) * 1.5, 3), 'B.Cu', size=0.3)
        now, _said, _new = grown(td, 'rim', b.text())
        off, led = places('rim')
        r = subprocess.run([sys.executable, tool('check_drc.py'), os.path.join(td, 'rim_out.kicad_pcb')], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('10. a track that ended beside the middle is led to it', off['J'] == [(0.125, 0.0)] and now['J'] == [(0.3, 0.2)] and r.returncode == 0
              and sorted((s.layer, s.start_x, s.start_y, s.end_x, s.end_y) for s in led['J']) == [('B.Cu', 4.0, 3.0, 4.125, 3.0), ('F.Cu', 3.93, 3.07, 4.0, 3.0), ('F.Cu', 4.0, 3.0, 4.125, 3.0)],
              f"{off['J']} {now['J']} {[(s.layer, s.start_x, s.start_y, s.end_x, s.end_y) for s in led.get('J', ())]} {r.stdout[-700:] if r.returncode else ''}")

        b = Board()
        b.way('M_P', 4, 3)
        b.way('M_N', 4, 3.75, size=0.5, drill=0.3)
        b.beside('MX', 4, 3 - 0.275)
        now, _said, _new = grown(td, 'mate', b.text())
        off, led = places('mate')
        check('12. ...and the partner goes with it as it is', off['M_P'] == off['M_N'] == [(0.0, 0.025)] and now == {'M_P': [(0.3, 0.2)], 'M_N': [(0.5, 0.3)]} and len(led['M_N']) == 2,
              f'{off} {now}')

        # (0.5 mm apart: with the larger hole they lack 5 um of their class's 0.13 mm, which are there only while one of them stands where it was)
        b = Board()
        b.way('S_N', 4, 3)
        b.way('S_P', 4, 3.5, size=0.45, drill=0.2)
        now, said, _new = grown(td, 'near', b.text(), size=0.45, drill=0.2, classes=[dict(name='wide', clearance=0.13, track_width=0.1, via_diameter=0.45, via_drill=0.2, priority=0)],
                                patterns=[dict(netclass='wide', pattern='S_*')])
        off, _led = places('near')
        check('12. ...each beside the place that the other one has then', off['S_N'] == off['S_P'] == [(0.0, 0.0)] and now['S_N'] == [(0.25, 0.15)] and said['left'][0]['held_by'] == 'copper on B.Cu',
              f"{off} {now} {said['left']}")

        filled = ' (capping yes) (filling yes)'
        b = Board()
        for net, x, y, dx, kw in (('IN', 4, 3, 0.2, {}), ('BESIDE', 12, 3, 0.4, {}), ('FAR', 20, 3, 0.4, dict(opened=0.12)), ('WHOLE', 4, 8, 0.1, {}), ('CLEAR', 12, 8, 0.47, {}),
                                  ('NARROW', 20, 8, 0.0, dict(size=0.25)), ('R_P', 4, 13, 0.2, {}), ('JUST', 12, 13, 0.018, dict(size=0.3))):
            b.pad(net, x, y, **kw)
            b.track(net, x, y, x + dx, y) if dx else None
            b.track(net, round(x + dx, 3), y, x + 3, y, 'B.Cu')
            b.pad(net, x + 3, y, 'B.Cu')
            b.via(net, round(x + dx, 3), y, size=0.5, drill=0.3, more=filled)
        b.pad('R_N', 6.5, 13.7)
        b.track('R_N', 4.2, 13.7, 6.5, 13.7)
        b.track('R_N', 4.2, 13.7, 4.2, 14.7, 'B.Cu')
        b.pad('R_N', 4.2, 14.7, 'B.Cu')
        b.via('R_N', 4.2, 13.7, size=0.5, drill=0.3)
        now, said, new = grown(td, 'edge', b.text())
        off, led = places('edge')
        check('19. a hole that the edge of a pad cuts goes in, or clear', off['IN'] == [(-0.05, 0.0)] and off['BESIDE'] == [(0.05, 0.0)] and off['FAR'] == [(0.17, 0.0)], f'{off}')
        check('19. ...and one in too narrow a pad, a whole one and a clear one stay', off['NARROW'] == off['WHOLE'] == off['CLEAR'] == [(0.0, 0.0)] and said['cut'] == [6, 1], f"{off} {said['cut']}")
        check('19. ...one in a pad just as wide as the hole goes to its very middle', off['JUST'] == [(-0.018, 0.0)], f"{off['JUST']}")
        marked = {n: 'capping' in line and 'filling' in line for line in new.split('\n') if line.startswith('\t(via') for n in re.findall(r'net "(\w+)"', line)}
        check('20. no mark for filled and capped on one that has left the solder, the others keep theirs', marked == {'IN': True, 'BESIDE': True, 'FAR': False, 'WHOLE': True, 'CLEAR': True,
              'NARROW': True, 'R_P': True, 'JUST': True, 'R_N': False}, f'{marked}')
        check('21. the other line of a pair goes with it', off['R_P'] == off['R_N'] == [(-0.05, 0.0)], f"{off['R_P']} {off['R_N']}")
        for tool_ in ('check_drc.py', 'check_connected.py'):
            r = subprocess.run([sys.executable, tool(tool_), os.path.join(td, 'edge_out.kicad_pcb')], capture_output=True, text=True, encoding='utf-8', errors='replace')
            check(f'19. {tool_} finds nothing there', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-900:])

        # (0.05 mm beside its pad, a track beyond that keeps the larger hole out there, and room in the pad)
        b = Board()
        b.pad('RIM', 4, 3)
        b.track('RIM', 4, 3, 4.35, 3)
        b.track('RIM', 4.35, 3, 4.35, 5, 'B.Cu')
        b.pad('RIM', 4.35, 5, 'B.Cu')
        b.via('RIM', 4.35, 3)
        b.track('RIMX', 4.35 + 0.275, 1.5, 4.35 + 0.275, 4.5)
        b.pad('RIMX', 4.35 + 0.275, 1.5, size=0.3)
        now, said, _new = grown(td, 'both', b.text())
        off, _led = places('both')
        check('19. a small one gets the hole and leaves the edge by one step, and grows no larger hole than fits the pad', off['RIM'] == [(-0.15, 0.0)] and now['RIM'] == [(0.45, 0.2)]
              and said['cut'] == [1, 0] and said['aside'] == 1, f"{off['RIM']} {now['RIM']} {said}")

        out = os.path.join(td, 'holes_out.kicad_pcb')
        r = subprocess.run([sys.executable, tool('grow_vias.py'), os.path.join(td, 'aside.kicad_pcb'), out, '--given', os.path.join(td, 'aside_given.kicad_pcb'), '--via-size', '0.5',
                            '--via-drill', '0.3', '--holes-only'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('22. the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-900:])
        pcb = read(evidence(out, 'the board with the holes'))
        sizes = {pcb.nets[v.net_id].name: (v.size, v.drill) for v in pcb.vias}
        check('22. the holes alone', sizes['S'] == sizes['B'] == sizes['Q_P'] == sizes['IN'] == sizes['RIM'] == (0.3, 0.2) and sizes['OUT'] == (0.25, 0.15), f'{sizes}')

        import grow_vias
        path = os.path.join(td, 'aside.kicad_pcb')
        rows = []
        for alone in (False, True):
            pcb, given = read(path), read(os.path.join(td, 'aside_given.kicad_pcb'))
            with contextlib.redirect_stdout(io.StringIO()):
                config, standard, ring = grow_vias.rules_for(pcb, path, (0.5, 0.3))
                its, _led, _said = grow_vias.grow(pcb, config, standard, ring, given, {i for i, n in pcb.nets.items() if alone and n.name == 'L'})
            rows.append(sorted(pcb.nets[v.net_id].name for v in its))
        check('14. a net whose shape was asked for keeps its via where it is', 'L' in rows[0] and rows[1] == [n for n in rows[0] if n != 'L'], f'{rows}')

        def strip(second):
            """ground on the back in two fields joined by a neck between the vias L and R, 0.8 mm apart; SECOND: by another one too"""
            b = Board()
            b.pad('GND', 10, 3, 'B.Cu')
            b.pad('GND', 10, 13, 'B.Cu')
            for net, x in (('L', 9.6), ('R', 10.4)):
                away = -1 if net == 'L' else 1
                b.pad(net, x + 2.5 * away, 8)
                b.track(net, x + 2.5 * away, 8, x, 8)
                b.track(net, x, 8, x + 2.5 * away, 8, 'B.Cu')
                b.pad(net, x + 2.5 * away, 8, 'B.Cu')
                b.via(net, x, 8)
            # (the pour is 0.45 mm wide where it passes them)
            b.pour('GND', 'B.Cu', [(8, 2), (12, 2), (12, 5), (10.23, 5), (10.23, 11), (12, 11), (12, 14), (8, 14), (8, 11), (9.77, 11), (9.77, 5), (8, 5)]
                   if not second else [(8, 2), (20, 2), (20, 14), (8, 14), (8, 11), (9.77, 11), (9.77, 5), (8, 5)])
            return b.text()
        now, said, _new = grown(td, 'neck', strip(False))
        wide = 0.8 - 0.2 - now['L'][0][0] / 2 - now['R'][0][0] / 2
        check('15. the neck of a pour is not squeezed to a thread, and the vias take what it can give', wide > 0.1 + 1e-6 and now['L'][0][0] > 0.25 < now['R'][0][0],
              f"{now['L']} {now['R']}, {wide:.3f} mm left")
        now, said, _new = grown(td, 'round', strip(True))
        check('15. with another way for the pour they grow as asked', now['L'] == now['R'] == [(0.5, 0.3)], f"{now['L']} {now['R']} {said['left']}")

        # (the pour between a via and a track of the back; a track of the front holds the via off: it has to step into the neck)
        b = Board()
        b.pad('GND', 10, 3, 'B.Cu')
        b.pad('GND', 10, 13, 'B.Cu')
        b.way('V', 9.6, 8, left=-2.5, right=-2.5)
        b.track('W', 10.1, 4, 10.1, 12, 'B.Cu')
        b.pad('W', 10.1, 4, 'B.Cu', size=0.2)
        b.pad('W', 10.1, 12, 'B.Cu', size=0.2)
        b.track('H', 9.325, 7.0, 9.325, 9.0)
        b.pad('H', 9.325, 7.0, size=0.2)
        b.pad('H', 9.325, 9.0, size=0.2)
        b.pour('GND', 'B.Cu', [(9.4, 2), (10.6, 2), (10.6, 3.5), (10.1, 3.8), (10.1, 12.2), (10.6, 12.5), (10.6, 14), (9.4, 14)])
        for second in (False, True):
            if second:
                b.zones.clear()
            now, said, _new = grown(td, f'into{second:d}', b.text())
            off, led = places(f'into{second:d}')
            if second:
                check('16. ...and without the pour it does step aside', off['V'] != [(0.0, 0.0)] and now['V'] == [(0.3, 0.2)] and 'V' in led, f"{off['V']} {now['V']}")
            else:
                check('16. a via whose step would squeeze the neck stands where it stood, no track left of it', off['V'] == [(0.0, 0.0)] and now['V'] == [(0.25, 0.15)] and not led
                      and said['left'][0]['held_by'] == "another net's pour", f"{off['V']} {now['V']} {led} {said['left']}")

        # (the hole of V, cut by the edge of its pad, steps into the neck of the pour, that of X into the room V has left)
        b = Board()
        b.pad('GND', 10, 3, 'B.Cu')
        b.pad('GND', 10, 13, 'B.Cu')
        b.pad('V', 9.15, 8, size=0.3, opened=0.12)
        b.track('V', 9.15, 8, 9.4, 8)
        b.track('V', 9.4, 8, 7, 8, 'B.Cu')
        b.pad('V', 7, 8, 'B.Cu')
        b.via('V', 9.4, 8, size=0.5, drill=0.3)
        b.pad('X', 9.35, 6.98)
        b.track('X', 9.35, 6.98, 9.35, 7.38)
        b.track('X', 9.35, 7.38, 7, 7.38, 'B.Cu')
        b.pad('X', 7, 7.1, 'B.Cu')
        b.via('X', 9.35, 7.38, size=0.5, drill=0.3)
        b.track('W', 10.1, 4, 10.1, 12, 'B.Cu')
        b.pad('W', 10.1, 4, 'B.Cu', size=0.2)
        b.pad('W', 10.1, 12, 'B.Cu', size=0.2)
        b.pour('GND', 'B.Cu', [(9.4, 2), (10.6, 2), (10.6, 3.5), (10.1, 3.8), (10.1, 12.2), (10.6, 12.5), (10.6, 14), (9.4, 14)])
        rows = []
        for name in ('taken', 'free'):
            grown(td, name, b.text())
            off, _led = places(name)
            r = subprocess.run([sys.executable, tool('check_drc.py'), os.path.join(td, name + '_out.kicad_pcb')], capture_output=True, text=True, encoding='utf-8', errors='replace')
            rows.append((off['V'][0], off['X'][0], r.returncode))
            b.zones.clear()
        check('23. one that has come into the room of a via that goes back goes back too', rows == [((0.0, 0.0), (0.0, 0.0), 0), ((0.17, 0.0), (0.0, 0.05), 0)], f'{rows}')

    here = os.path.join(ROOT, '.claude', 'skills', 'plan-pcb-routing', 'SKILL.md')
    skill = open(here, encoding='utf-8').read()
    check('17. the skill names the step', '`grow_vias.py`' in skill)
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress'))
    import manifest_to_plan
    check('17. a recorded chain knows it', 'grow_vias.py' in open(manifest_to_plan.__file__, encoding='utf-8').read())

    class Chain:
        """what grow_small_vias asks of a chain: the step answers with SAID, the board it wrote grades GOT"""

        def __init__(self, said, got):
            self.said, self.got, self.asked, self.ended, self.given, self.frame, self.cur = said, got, [], {}, '/g.kicad_pcb', None, None

        def run(self, what, args, tag, **_kw):
            self.asked.append((what, args, tag))
            return '/out.kicad_pcb', self.said, None

        def grade(self, _board, before=None):
            return self.got

        def end_step(self, **kw):
            self.ended = kw
    a, was = {'via': 0.5, 'drill': 0.3}, {'open': 0, 'drc': 1}
    said = {'asked': [0.5, 0.3], 'small': 3, 'grown': 2, 'full': 1, 'aside': 1, 'fine': [3, 1], 'cut': [2, 1], 'left': [{'net': 'C', 'at': [1, 2], 'size': 0.25, 'drill': 0.15, 'held_by': 'copper on F.Cu'}]}
    rows = []
    for got, told in (({'open': 0, 'drc': 1}, said), ({'open': 1, 'drc': 1}, said), ({'open': 0, 'drc': 2}, said), (None, said), ({'open': 0, 'drc': 0}, dict(said, grown=0, aside=0)), ({'open': 0, 'drc': 0}, dict(said, grown=0))):
        ch = Chain(told, got)
        with contextlib.redirect_stdout(io.StringIO()):
            rows.append(autoroute.grow_small_vias(ch, a, '/in.kicad_pcb', was)[0])
    check('17. the board with it ships only where it grades no worse', rows == ['/out.kicad_pcb'] + ['/in.kicad_pcb'] * 4 + ['/out.kicad_pcb'], f'{rows}')
    a = dict(planes=[('GND', 'In1.Cu')], layers=['F.Cu', 'In1.Cu', 'B.Cu'], parts=[], pair_nets=[], grid=0.1, power_nets=['VCC'], power_widths={'VCC': 0.3},
             switch_nodes=['LX'], grounds=['GND'], layer_costs=[1.0, -1.0, 1.0], congested=False, n_nets=9, clearance=0.1, track=0.127, via=0.45, drill=0.2,
             fine_via=0.25, fine_drill=0.15, pair_gap=0.1, pair_width=0.1, lengths=[{'name': 'a byte', 'nets': 11, 'declared': True}])
    for how in (False, True):
        tags = [r['tag'] for r in autoroute.plan_steps(a, finish=how)['steps']]
        check(f"17. its place in the plan{' of a board routed another way' if how else ''}", tags[tags.index('vias'):][:3] == ['vias', 'straight', 'lengths']
              and tags[tags.index('rails'):][:3] == ['rails', 'rings', 'ground'], f'{tags}')
    what, args, _tag = ch.asked[0]
    check('17. it is told the given board and the via asked for', what == 'grow_vias' and args[:6] == ['{IN}', '{OUT}', '--given', '/g.kicad_pcb', '--via-size', '0.5'], f'{args}')
    ch = Chain(said, was)
    with contextlib.redirect_stdout(io.StringIO()):
        for step in (autoroute.grow_small_vias, autoroute.grow_rings):
            step(ch, dict(via=0.5, drill=0.3), '/in.kicad_pcb', was)
    check('17. the holes first, the rings the second time', [('--holes-only' in args, tag) for _w, args, tag in ch.asked] == [(True, 'vias'), (False, 'rings')], f'{ch.asked}')
    import fab_tiers
    import grow_vias
    from types import SimpleNamespace as Its
    was = fab_tiers._ESCALATION, dict(fab_tiers._BOARD_FLOORS)
    try:
        fab_tiers.set_escalation_policy('board', {'via_diameter': 0.8, 'via_drill': 0.4})
        two = Its(board_info=Its(board_thickness=1.6, copper_layers=['F.Cu', 'B.Cu']))
        check("24. the board's own least via is larger than the fab's: that one alone", grow_vias.standard_class(two) == ((0.8, 0.4), 0.2), f'{grow_vias.standard_class(two)}')
    finally:
        fab_tiers.set_escalation_policy(*was)
    print(f'\n{N[0]} checks, {len(BAD)} failed' + (': ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
