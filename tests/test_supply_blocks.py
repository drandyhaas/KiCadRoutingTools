#!/usr/bin/env python3
"""supply_blocks.py: a supply that lies in tracks on a finished board gets a block of an inner layer.

  python3 tests/test_supply_blocks.py

The board: 60 x 40 mm, four copper layers, GND poured on the first inner one, V's sheet on the second with vias all over.
R: eight capacitors to GND and nine more pads in three groups far apart, laid as tracks on both faces with two vias. S: a
signal on the front.

1. R's block lies on the second inner layer above V's sheet, round its three groups and the ways between them, and is no
   larger than that;
2. R's tracks and vias are gone, every other line of the board is as it was; the poured nets, GND and V, are named, to go
   along when R is laid again;
3. a wall of signals across that layer, no way round: R stays in tracks, the board as it was, and the step says why;
4. V's vias dense where the block goes: those it parts from the sheet cost the tracks that join them again, half as much
   again as their least tree and a millimetre for each. R's own tracks are longer: the block lies there; they are shorter,
   if longer than that tree: R stays in tracks, and the step says what a block would cost;
5. the first inner layer free of ground, the wall on the second: the block goes to the first;
6. a locked track of R: R is left as it is;
7. autoroute.lay_supplies: the board with the supplies laid again ships where neither open nets nor violations grow; else,
   where no supply finds a place, or a step fails, the board as it was; the route names R and V alone and rips nothing; a
   supply that ends open with its pour stays in its tracks, and the step is done again for the others; one that is open on the
   board kept is asked for once more, alone, and with leave to move what lies in its way: that ships with fewer nets open and
   no violation more;
8. autoroute.ship_by_supplies: where the best board still has a net open after that, the best boards of the other starts go
   through the step too, those with the fewest open nets that are neither a supply it may pour nor a poured net first, as
   long as these are fewer than what is open; the fewest open ships, of as many the first; nothing is asked where nothing
   is open. supplies_reach: R and the poured nets, not the signal.
9. a signal through the middle of one group, a way round its end: a corridor joins the two halves, no pad is left out;
10. a corridor goes round the end of a track at 45 degrees, not through it: two cells of its grid that only have their
   corners on either side of the track are no neighbours; and round vias of the layer's own supply on the straight way;
11. the grid's cells inside a polygon with a hole are those whose centre it holds;
12. what stays: of a pad the block does not serve the via in it, or the track to a via no more than REACH_MM off, through the
   next pad of the net too; and the tracks that join such pads with each other or with one it serves;
13. a pad the block's body does not reach keeps its way out: one in a corner of the layer that signals close, the via outside
   the block; and one in the midst of a group with a ring of signals round it, the route step's own picture of the block clear
   of that via. The way out of a pad over the body goes with the rest;
14. two smaller pours of another net under a group, one across its rim, one in the midst of it: the block takes no ground of
   theirs, nor any within the clearance, goes round the second whole, and reaches every pad all the same;
15. a strip between two wide tracks with room for one block: of two supplies along it the one with more pads gets it; where
   the other's pads are balls of a chip's array, the other;
16. a small group in the midst of a ring of another supply's pads, on a layer with room for both: both get a block, the small
   one laid first, though the other has more pads;
17. a pad of another net on the straight way between two groups. A rule of the board's .kicad_dru asks 3 mm between the two nets, or the
   pad asks them for itself, or a hole without copper does, a screw's: the corridor goes round that far off, and all of R's groups stand on
   one piece of the fill as the model of it has it, which reads all three too. Where nothing asks more it goes straight on, round the pad;
18. a row of plated holes across the layer, whose copper leaves the pour its width between two of them and whose holes, by the hole
   clearance the board declares, do not: the corridor goes round the end of the row;
19. two supplies a rule keeps 3 mm apart: the block laid second stays that far from the first;
20. a gap between the ends of two tracks, the one way from side to side for two supplies, at the rim of the ground the pads of the first span:
   its corridor fills the gap, and the pads the step counts at the other's body are those that stand on one piece of its fill;
21. a supply that stays in its tracks, one of them across the other's straight way: the other's corridor goes round its end;
22. a chip senses R by a line of its own, held in a `sense:` group, that crosses the way between two groups on the block's layer: R gets its
    block all the same, the line is there as it was, and the pour meets it at its first pad alone;
23. R's own plated pins are not in its block's way, for the fill floods them: a plug's pin with a pad 2.4 mm wide, whose middle is further
    from all ground outside it than a via's reach, stands on the block, and the block goes through a row of such pins, not round its end.
    Pins of another net's plug are in its way as before: it goes round their row.
"""
import collections
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import uuid
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read, writer                   # noqa: E402

GROUPS = ((8, 8), (50, 9), (30, 32))


def cap(ref, x, y, ids):
    """a capacitor from R to GND, its pad of R at (x, y)"""
    pad = lambda k, dx, net: (f'\t\t(pad "{k}" smd rect (at {dx} 0) (size 0.6 0.6) (layers "F.Cu") (net {ids[net]} "{net}")'  # noqa: E731
                              f' (uuid "{uuid.uuid4()}"))\n')
    return (f'\t(footprint "synth:C" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at {x} {y})\n\t\t(property "Reference" "{ref}" (at 0 -1 0)'
            f' (layer "F.SilkS") (uuid "{uuid.uuid4()}") (effects (font (size 0.5 0.5) (thickness 0.08))))\n' + pad(1, 0, 'R') + pad(2, 1, 'GND') + '\t)\n')


#: the line a chip senses R by: from the capacitor at (50, 9) up and along the edge, then down the second inner layer, between the first group and the others, to a pin at (18, 36.5)
SENSE = (('F.Cu', 50, 9, 50, 3), ('F.Cu', 50, 3, 20, 3), ('In2.Cu', 20, 3, 20, 36.5), ('F.Cu', 20, 36.5, 18, 36.5))


def board(path, wall=(), sheet_vias=None, ground='In1.Cu', small=(), lock=False, sense=False, more_pads=(), own=(('R', 'F.Cu', 8, 8, 50, 9, 0.3), ('R', 'B.Cu', 30, 9, 30, 32, 0.3)), vias=((30, 9), (30, 32)), far=()):
    box = [(0.5, 0.5), (59.5, 0.5), (59.5, 39.5), (0.5, 39.5)]
    pads = [(f'U{i}{k}', x + 1.2 * k, y + 2.5, 'R', 'F.Cu', 0.6, 0.6) for i, (x, y) in enumerate(GROUPS) for k in range(3)]
    at = sheet_vias if sheet_vias is not None else [(x, y) for x in range(4, 58, 9) for y in (4, 20, 37)]
    pads += [(f'V{k}', x, y, 'V', 'th', 0.6, 0.6) for k, (x, y) in enumerate(at)] + [(f'U9{k}', x, y, 'R', 'F.Cu', 0.6, 0.6) for k, (x, y) in enumerate(far)] + list(more_pads)
    pads += [('G1', 3, 38, 'GND', 'th', 0.6, 0.6), ('S1', 20, 3, 'S', 'F.Cu', 0.6, 0.6), ('S2', 40, 3, 'S', 'F.Cu', 0.6, 0.6)]
    tracks = [*own, ('S', 'F.Cu', 20, 3, 40, 3, 0.2), *wall]
    writer()(path, pads, [('GND', ground, box), ('V', 'In2.Cu', box), *(('S', 'In2.Cu', [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]) for x0, y0, x1, y1 in small)], w=60, h=40, tracks=tracks)
    t = open(path, encoding='utf-8').read()
    ids = {n: int(i) for i, n in re.findall(r'\(net (\d+) "([^"]+)"\)', t)}
    more = ''.join(cap(f'C{i}{k}', x + 1.7 * (k + (k > 0)), y, ids) for i, (x, y) in enumerate(GROUPS) for k in range(3 if i else 2))
    more += ''.join(f'\t(via (at {x} {y}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net {ids["R"]}) (uuid "{uuid.uuid4()}"))\n' for x, y in vias)
    if lock:
        more += f'\t(segment (start 8 8) (end 8 10.5) (width 0.3) (locked yes) (layer "F.Cu") (net {ids["R"]} "R") (uuid "{uuid.uuid4()}"))\n'
    if sense:
        its = [str(uuid.uuid4()) for _ in range(6)]
        more += ''.join(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width 0.15) (layer "{l}") (net {ids["R"]} "R") (uuid "{u}"))\n' for (l, x1, y1, x2, y2), u in zip(SENSE, its))
        more += ''.join(f'\t(via (at 20 {y}) (size 0.5) (drill 0.25) (layers "F.Cu" "B.Cu") (net {ids["R"]}) (uuid "{u}"))\n' for y, u in zip((3, 36.5), its[4:]))
        more += f'\t(group "sense:C10.1" (uuid "{uuid.uuid4()}") (members {" ".join(chr(34) + u + chr(34) for u in its)}))\n'
    end = t.rindex(')')
    open(path, 'w', encoding='utf-8').write(t[:end] + more + t[end:])


def main():
    from kicad_writer import generate_zone_sexpr
    from plane_fill_model import get_zone_model
    from shapely.geometry import LineString, Point, Polygon, box

    def run(td, name, rules='', hole=None, own_clearance=None, bare=False, **kw):
        a, b = os.path.join(td, f'{name}.kicad_pcb'), os.path.join(td, f'{name}_out.kicad_pcb')
        board(a, **kw)
        if rules:
            open(a[:-3] + 'dru', 'w', encoding='utf-8').write(f'(version 1)\n{rules}\n')
        if hole is not None:
            open(a[:-3] + 'pro', 'w', encoding='utf-8').write(json.dumps({'board': {'design_settings': {'rules': {'min_hole_clearance': hole}}}}))
        if own_clearance:
            t = open(a, encoding='utf-8').read()
            k = t.index('(layers "*.Cu" "*.Mask")', t.index('"Reference" "X0"'))
            t = t[:k] + f'(clearance {own_clearance}) ' + t[k:]
            if bare:
                k = t.index('(pad ', t.index('"Reference" "X0"'))
                t = t[:k] + re.sub(r'"1" thru_hole(.*?)\(drill [\d.]+\)(.*?) \(net [^)]*\)', r'"" np_thru_hole\1(drill 0.6)\2', t[k:], count=1)
            open(a, 'w', encoding='utf-8').write(t)
        r = subprocess.run([sys.executable, tool('supply_blocks.py'), a, b, '--track', '0.15'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check(f'{name}: the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
        said = json.loads(re.search(r'^JSON_SUMMARY: (.*)$', r.stdout, re.M)[1])
        return open(a, encoding='utf-8').read(), open(evidence(b, 'the board'), encoding='utf-8').read(), read(b), said
    wall = [('S', 'In2.Cu', 22, 0.6, 22, 39.4, 0.2), ('S', 'In2.Cu', 42, 0.6, 42, 39.4, 0.2)]
    with tempfile.TemporaryDirectory(prefix='supply_blocks_') as td:
        was, now, pcb, said = run(td, 'plain')
        got = [z for z in pcb.zones if z.net_name == 'R']
        g = Polygon(got[0].polygon) if got else Polygon()
        check('1. one block, above the sheet, compact', len(got) == 1 and got[0].layer == 'In2.Cu' and got[0].priority > max(z.priority for z in pcb.zones if z.net_name != 'R')
              and all(g.contains(Point(x, y)) for x, y in GROUPS) and 120 < g.area < 420, f'{[(z.layer, z.priority) for z in got]} {g.area:.0f} mm2')
        lines = lambda t: sorted(l for l in t.split('\n') if ('(segment' in l or '(via' in l))     # noqa: E731
        other = [l for l in lines(was) if f'(net {next(i for i, n in pcb.nets.items() if n.name == "R")})' not in l]
        check("2. R's copper gone, every other piece there", lines(now) == other and len(other) == len(lines(was)) - 4 and said['rails'] == ['R'] and said['poured'] == ['GND', 'V']
              and now[:now.index('(segment')] == was[:was.index('(segment')], f"{len(lines(was))} -> {len(lines(now))}, {said['rails']} {said['poured']}")
        was, now, pcb, said = run(td, 'walled', wall=wall)
        check('3. no way round the wall: as it was, and said', now == was and said['rails'] == [] and any('R: left in tracks' in s for s in said['said']), f"{said['said']}")
        dense = [(4, 20), (56, 20), (20, 36), (44, 20)] + [(x + dx, y + dy) for x, y in GROUPS for dx in (-0.9, 0.7, 2.3) for dy in (1.25, 3.6)]
        for name, own, laid in (('dense', 0, True), ('dense, R short', 10, False), ('dense, R longer than their tree', 30, False)):
            was, now, pcb, said = run(td, name, sheet_vias=dense, **({'own': [('R', 'F.Cu', 8, 8, 8 + own, 8, 0.3)]} if own else {}))
            told = next(s for s in said['said'] if s.startswith('R: '))
            check(f"4. {name}: {'the block' if laid else 'left in tracks'}, its price said", (now != was) == laid and said['rails'] == (['R'] if laid else [])
                  and ('41 mm of track to lay where there were 65, ' if laid else f'left in tracks, {own} mm of them: a block on In2.Cu would leave 41 mm to lay, ') in told
                  and told.endswith('via(s) of V parted from the sheet'), told)
        was, now, pcb, said = run(td, 'other layer', wall=wall, ground='B.Cu')
        check('5. the other inner layer', [z.layer for z in pcb.zones if z.net_name == 'R'] == ['In1.Cu'], f"{said['said']}")
        was, now, pcb, said = run(td, 'cut group', wall=[('S', 'In2.Cu', 5, 9.25, 14.5, 9.25, 0.2)])
        check('9. both halves of a group a signal cuts', any('17 of 17 pads at its body' in s for s in said['said']), f"{said['said'][-1]}")
        small = ((4, 11.4, 20, 16), (51.4, 9.9, 52.4, 10.6))
        was, now, pcb, said = run(td, 'older pours', small=small)
        z = next(z for z in pcb.zones if z.net_name == 'R')
        g = Polygon(z.polygon, z.holes)
        near = [g.distance(box(*q)) for q in small]
        check('14. an older pour keeps its ground', len(z.holes) == 1 and all(0.15 < d < 0.16 for d in near) and any('17 of 17 pads at its body' in s for s in said['said']),
              f"{[round(d, 3) for d in near]} mm off, {len(z.holes)} hole, {said['said'][-1]}")
        x, apart = [('X0', 18, 18, 'S', 'th', 0.6, 0.6)], '(rule "apart" (constraint clearance (min 3mm)) (condition "A.NetName == \'R\' && B.NetName == \'S\'"))'
        row = [(f'X{k}', 24, 1.0 + 1.25 * k, 'S', 'th', 0.6, 0.6) for k in range(22)]

        def pieces(pcb):
            """(the pieces of R's fill its three groups stand on, how far its outline is off the pad X)"""
            z = next((z for z in pcb.zones if z.net_name == 'R'), None)
            if z is None:
                return {}, 0.0
            m = get_zone_model(pcb, z)
            return {m.query_component(x, y, size=0.6) for x, y in GROUPS}, Polygon(z.polygon, z.holes).distance(Point(*x[0][1:3])) - 0.3
        for name, kw, least in (('a pad on the way', {}, -0.31), ('a rule between the nets', {'rules': apart}, 2.99), ("the pad's own clearance", {'own_clearance': 3}, 2.99),
                                ('a bare hole with a clearance of its own', {'own_clearance': 3, 'bare': True}, 2.99)):
            was, now, pcb, said = run(td, name, more_pads=x, **kw)
            got, off = pieces(pcb)
            check(f'17. {name}: one piece', len(got) == 1 and 0 not in got and least <= off < least + 0.6, f"{got}, {off:.2f} mm off the pad, {said['said'][-1]}")
        for hole, longer in ((0.15, False), (0.45, True)):
            was, now, pcb, said = run(td, f'holes {hole}', more_pads=row, hole=hole)
            got, _off = pieces(pcb)
            z = next(z for z in pcb.zones if z.net_name == 'R')
            check(f'18. {hole} mm off a hole: ' + ('round the end of the row' if longer else 'through the row'), len(got) == 1 and 0 not in got
                  and Polygon(z.polygon, z.holes).intersects(box(23.5, 29, 24.5, 39)) == longer, f"{got}, {said['said'][-1]}")
        pin = lambda net, *at: [(f'J{k}', x, y, net, 'th', 2.4, 2.4) for k, (x, y) in enumerate(at)]     # noqa: E731
        was, now, pcb, said = run(td, "a plug's pin", more_pads=pin('R', (52, 31)))
        on = {get_zone_model(pcb, z).query_component(x, y, size=0.6) for z in pcb.zones if z.net_name == 'R' for x, y in (*GROUPS, (52, 31))}
        check("23. a plug's pin with a wide pad stands on the block", '18 of 18 pads at its body' in said['said'][-1] and len(on) == 1 and 0 not in on, f"{on}, {said['said'][-1]}")
        for net, goes in (('R', 'through'), ('S', 'round')):
            was, now, pcb, said = run(td, f'a row of pins of {net}', more_pads=pin(net, *((24, 1.8 + 2.6 * k) for k in range(12))))
            g = next((Polygon(z.polygon, z.holes) for z in pcb.zones if z.net_name == 'R'), None)
            check(f'23. {goes} a row of pins of {net}', g is not None and g.intersects(box(23.5, 5, 24.5, 20)) == (goes == 'through')
                  and f"{'17 of 17' if net == 'S' else '29 of 29'} pads at its body" in said['said'][-1], f"{said['said'][-1]}")
        was, now, pcb, said = run(td, 'locked', lock=True)
        check('6. a locked track: left', now == was and any('locked' in s for s in said['said']), f"{said['said']}")
        was, now, pcb, said = run(td, 'sensed', sense=True, more_pads=[('Q1', 18, 36.5, 'R', 'F.Cu', 0.6, 0.6)])
        g = next((Polygon(z.polygon, z.holes) for z in pcb.zones if z.net_name == 'R'), None)
        check('22. a supply a chip senses by a line of its own gets its block', g is not None and said['rails'] == ['R'], f"{said['said']}")
        line = LineString([(20, 3), (20, 36.5)]).buffer(0.075).union(Point(20, 3).buffer(0.25)).union(Point(20, 36.5).buffer(0.25))
        check('22. ...which goes round the end of the line', g is not None and 0.34 < g.distance(line) < 1 and '17 of 17 pads' in said['said'][-1], f"{None if g is None else g.distance(line)} mm off, {said['said'][-1]}")
        b = pcb.sense_branches[0] if pcb.sense_branches else None
        check('22. ...and the line is there as it was, on its first pad alone', b is not None and b.reason is None and len(b.segments) == 4 and len(b.vias) == 2 and [p.component_ref for p in b.sense_pads] == ['Q1'],
              f"{b and (b.reason, len(b.segments), len(b.vias), [p.component_ref for p in b.sense_pads])}")
    import numpy as np
    import supply_blocks as SB
    r = object.__new__(SB.Raster)
    r.x0 = r.y0 = 0.0
    r.X = r.Y = (np.arange(400) + 0.5) * SB.CELL_MM
    i, j = np.indices((400, 400))
    way = r.corridors(~((abs(i - j) <= 6) & (i + j < 500)), (0, 400, 0, 400), [(i < 40) & (j > 360), (i > 360) & (j < 40)])
    check('10. round the end of the track', len(way) == 1 and max(x + y for x, y in way[0]) > 499 * SB.CELL_MM, f'{max(x + y for x, y in way[0]):.2f} mm')
    vias = [(8, 10), (10, 10.3), (12, 9.9)]
    near = [min(Point(v).distance(Point(p)) for p in way[0] for v in vias) for way in
            [r.corridors(np.ones((400, 400), bool), (0, 400, 0, 400), [(i < 20) & (abs(j - 200) < 20), (i > 380) & (abs(j - 200) < 20)], shy) for shy in ((), vias)]]
    check('10. round the vias of the sheet', near[0] < 1 and near[1] > SB.HALF_MM - 0.2, f'{near[0]:.2f} mm from the next of them, {near[1]:.2f} where they count')
    shape = Polygon([(2, 2), (17, 4.1), (12.3, 18), (9, 8), (3, 15)], [[(6, 5), (8, 5), (7, 7)]])
    holds = np.array([[shape.contains(Point(x, y)) for y in r.Y[60:380:7]] for x in r.X[30:390:7]])
    check('11. the cells inside a polygon', (r.inside(shape, (30, 390, 60, 380))[::7, ::7] == holds).all() and 0 < holds.sum() < holds.size, f'{holds.sum()} of {holds.size}')
    with tempfile.TemporaryDirectory() as td:
        f = os.path.join(td, 'ways.kicad_pcb')
        writer()(f, [('P1', 10, 10, 'R', 'F.Cu', 0.3, 0.3), ('P2', 10, 10.4, 'R', 'F.Cu', 0.3, 0.3), ('P3', 10, 14, 'R', 'F.Cu', 0.6, 0.6), ('P4', 10, 18, 'R', 'F.Cu', 0.6, 0.6),
                     ('P5', 10, 22, 'R', 'F.Cu', 0.6, 0.6), ('Q', 20, 20, 'S', 'F.Cu', 0.6, 0.6)], [], w=30, h=30,
                 tracks=[('R', 'F.Cu', *t, 0.1) for t in ((10, 10, 10.5, 10), (10, 10.4, 10, 10), (10, 18, 13, 18), (10, 22, 10.5, 22), (10.5, 10, 14, 10), (10, 18, 10, 22))])
        t = open(f, encoding='utf-8').read()
        n = re.search(r'\(net (\d+) "R"\)', t)[1]
        vias = ''.join(f'\t(via (at {x} {y}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net {n}) (uuid "v{k}"))\n' for k, (x, y) in enumerate(((10.5, 10), (10.3, 14.2), (13, 18), (14, 10))))
        open(f, 'w', encoding='utf-8').write(t[:t.rindex(')')] + vias + ')\n')
        p, at = read(f), {'P1': (10, 10), 'P2': (10, 10.4), 'P3': (10, 14), 'P4': (10, 18), 'P5': (10, 22)}
        name = lambda c: c.uuid if hasattr(c, 'drill') else (c.start_x, c.start_y, c.end_x, c.end_y)                             # noqa: E731
        stays = lambda *pads, **k: sorted(map(name, SB.what_stays(p, int(n), {a for q, a in at.items() if q not in pads}, **k)), key=str)     # noqa: E731
        got = {q: stays(q) for q in at}
    check('12. what stays of a pad: its way out, or its track to a pad the block serves',
          got == {'P1': [(10, 10, 10.5, 10), (10, 10.4, 10, 10), 'v0'], 'P2': [(10, 10, 10.5, 10), (10, 10.4, 10, 10), 'v0'], 'P3': ['v1'], 'P4': [(10, 18, 10, 22)], 'P5': [(10, 18, 10, 22)]}, f'{got}')
    got = stays('P4', 'P5'), stays('P3', 'P4', bad=lambda c: name(c) == (10, 18, 10, 22)), stays()
    check('12. of two their track, not the longer one to a via; nothing over copper that cannot stay; nothing of a net it serves whole', got == ([(10, 18, 10, 22)], ['v1'], []), f'{got}')
    with tempfile.TemporaryDirectory(prefix='supply_blocks_') as td:
        far = [('R', 'F.Cu', 8, 8, 50, 9, 0.3), ('R', 'F.Cu', 57, 36, 57, 36.8, 0.1), ('R', 'F.Cu', 57, 36.8, 50, 30, 0.1), ('R', 'F.Cu', 50, 11.5, 50, 12.2, 0.1)]
        corner = [('S', 'In2.Cu', 53, 39.4, 53, 33, 0.2), ('S', 'In2.Cu', 53, 33, 59.4, 33, 0.2)]
        was, now, pcb, said = run(td, 'far pad', far=((57, 36),), own=far, vias=((57, 36.8), (50, 12.2)), wall=corner)
        here = lambda t: [x for x in ('(start 57 36)', '(start 57 36.8)', '(start 50 11.5)', '(at 57 36.8)', '(at 50 12.2)') if x in t]     # noqa: E731
        check('13. of its copper the way out stays that ends outside the block', len(here(was)) == 5 and here(now) == ['(start 57 36)', '(at 57 36.8)'], f"{here(now)}, {said['said'][-1]}")
        ring = [('S', 'In2.Cu', *a, *b, 0.2) for a, b in (((48.4, 10.4), (51.6, 10.4)), ((51.6, 10.4), (51.6, 13.6)), ((51.6, 13.6), (48.4, 13.6)), ((48.4, 13.6), (48.4, 10.4)))]
        was, now, pcb, said = run(td, 'pocket', own=far, vias=((57, 36.8), (50, 12.2)), wall=ring)
        z = next(z for z in pcb.zones if z.net_name == 'R')
        off, via = Polygon(z.polygon, z.holes).distance(Point(50, 12.2)), next(v for v in pcb.vias if (v.x, v.y) == (50, 12.2))
        touched = get_zone_model(pcb, z).query_component(via.x, via.y, size=via.size)
        check('13. and in a pocket of the block, which the route step sees clear of the via', here(now) == ['(start 50 11.5)', '(at 50 12.2)'] and not touched,
              f"{here(now)}, {off:.2f} mm off, {said['said'][-1]}")
    with tempfile.TemporaryDirectory() as td:
        f, got = os.path.join(td, 'strip.kicad_pcb'), []
        for ball in (False, True):
            row = [('S1', 2, 16, 'S', 'F.Cu', 0.6, 0.6), ('S2', 38, 16, 'S', 'F.Cu', 0.6, 0.6), ('G1', 2, 18, 'GND', 'th', 0.6, 0.6), ('T9', 37, 2, 'T', 'F.Cu', 0.6, 0.6)]
            row += [(f'R{k}', x, 10.4, 'R', 'F.Cu', 0.6, 0.6) for k, x in enumerate(range(5, 36, 3))] + [(f'T{k}', x, 9.6, 'T', 'F.Cu', 0.6, 0.6) for k, x in enumerate(range(12, 27, 2)) if not ball]
            writer()(f, row, [('GND', 'In1.Cu', [(0.5, 0.5), (39.5, 0.5), (39.5, 19.5), (0.5, 19.5)])], w=40, h=20, tracks=[
                ('S', 'In2.Cu', 0.5, 7.4, 39.5, 7.4, 3.0), ('S', 'In2.Cu', 0.5, 12.6, 39.5, 12.6, 3.0), ('R', 'F.Cu', 5, 10.4, 35, 10.4, 0.2), ('T', 'B.Cu', 5, 2, 35, 2, 0.2)])
            if ball:
                t = open(f, encoding='utf-8').read()
                n = re.search(r'\(net (\d+) "T"\)', t)[1]
                pads = ''.join(f'\t\t(pad "{"ABCDEFGH"[r]}{c + 1}" smd circle (at {2 * c} {-r}) (size 0.5 0.5) (layers "F.Cu")' + (f' (net {n} "T")' if not r else '') + f' (uuid "{uuid.uuid4()}"))\n'
                               for r in range(8) for c in range(8))
                open(f, 'w', encoding='utf-8').write(t[:t.rindex(')')] + f'\t(footprint "synth:BGA64" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at 12 9.6)\n\t\t(property "Reference" "U1" (at 0 1 0)'
                                                     f' (layer "F.SilkS") (uuid "{uuid.uuid4()}") (effects (font (size 0.5 0.5) (thickness 0.08))))\n' + pads + '\t)\n)\n')
            p = read(f)
            ids = {n.name: i for i, n in p.nets.items()}
            blocks, said = SB.plan(p, [ids['R'], ids['T']], 0.2, 0.2, 0.5)
            got.append((sum(len(p.pads_by_net[ids[n]]) for n in 'RT'), [p.nets[n].name for n, *_b in blocks], said))
        ring = [(x, y) for x in range(8, 33, 4) for y in (4, 16)] + [(x, y) for x in (8, 32) for y in (8, 12)]
        writer()(f, [('S1', 2, 2, 'S', 'F.Cu', 0.6, 0.6), ('G1', 2, 18, 'GND', 'th', 0.6, 0.6)] + [(f'R{k}', x, y, 'R', 'F.Cu', 0.6, 0.6) for k, (x, y) in enumerate(ring)]
                 + [(f'T{k}', x, 10, 'T', 'F.Cu', 0.6, 0.6) for k, x in enumerate(range(14, 27, 2))], [('GND', 'In1.Cu', [(0.5, 0.5), (39.5, 0.5), (39.5, 19.5), (0.5, 19.5)])], w=40, h=20,
                 tracks=[('R', 'F.Cu', 8, 4, 32, 4, 0.2), ('R', 'F.Cu', 8, 16, 32, 16, 0.2), ('R', 'F.Cu', 8, 4, 8, 16, 0.2), ('T', 'B.Cu', 14, 10, 26, 10, 0.2)])
        p = read(f)
        ids = {n.name: i for i, n in p.nets.items()}
        blocks, said = SB.plan(p, [ids['R'], ids['T']], 0.2, 0.2, 0.5)
        check('16. the small one first where that leaves room for both', [p.nets[n].name for n, *_b in blocks] == ['T', 'R'], f'{said}')
        f = os.path.join(td, 'two.kicad_pcb')
        writer()(f, [('S1', 2, 2, 'S', 'F.Cu', 0.6, 0.6), ('G1', 2, 18, 'GND', 'th', 0.6, 0.6)] + [(f'R{k}', x, 13, 'R', 'F.Cu', 0.6, 0.6) for k, x in enumerate(range(5, 36, 3))]
                 + [(f'T{k}', x, 7.5, 'T', 'F.Cu', 0.6, 0.6) for k, x in enumerate(range(8, 33, 3))], [('GND', 'In1.Cu', [(0.5, 0.5), (39.5, 0.5), (39.5, 19.5), (0.5, 19.5)])], w=40, h=20,
                 tracks=[('R', 'F.Cu', 5, 13, 35, 13, 0.2), ('T', 'B.Cu', 8, 7.5, 32, 7.5, 0.2)])
        apart = {}
        for mm in (0, 3):
            if mm:
                open(f[:-3] + 'dru', 'w', encoding='utf-8').write(f'(version 1)\n(rule "apart" (constraint clearance (min {mm}mm)) (condition "A.NetName == \'R\' && B.NetName == \'T\'"))\n')
            p = read(f)
            ids = {n.name: i for i, n in p.nets.items()}
            blocks, said = SB.plan(p, [ids['R'], ids['T']], 0.2, 0.2, 0.5)
            shapes = [Polygon(rings[0], rings[1:]) for _n, _l, rings, _s in blocks]
            apart[mm] = shapes[0].distance(shapes[1]) if len(shapes) == 2 else None, {l for _n, l, *_b in blocks}
        check('19. two supplies a rule parts', apart[0][0] is not None and apart[3][0] is not None and apart[0][0] < 2.95 <= apart[3][0], f'{apart}')
        S_ = [('S1', 20, 2, 'S', 'th', 0.6, 0.6), ('S2', 20, 18, 'S', 'th', 0.6, 0.6), ('G1', 38, 2, 'GND', 'th', 0.6, 0.6)]
        row = [(f'R{k}', x, 10, 'R', 'F.Cu', 0.6, 0.6) for k, x in enumerate((3, 5, 7, 9, 31, 33, 35, 37))]
        ring = lambda x, y: [('S', 'In2.Cu', *a, *b, 0.2) for a, b in (((x - 1.5, y - 1.5), (x + 1.5, y - 1.5)), ((x + 1.5, y - 1.5), (x + 1.5, y + 1.5)), ((x + 1.5, y + 1.5), (x - 1.5, y + 1.5)), ((x - 1.5, y + 1.5), (x - 1.5, y - 1.5)))]      # noqa: E731,E501

        def counted(name, pads, tracks):
            """({supply: how many of its pads the step counts at its body}, {supply: how many stand on one piece of its fill}, what is said) of R and T on a board of 40 x 20 mm"""
            f = os.path.join(td, name)
            writer()(f, S_ + row + pads, [('GND', 'In1.Cu', [(0.5, 0.5), (39.5, 0.5), (39.5, 19.5), (0.5, 19.5)])], w=40, h=20, tracks=[('R', 'F.Cu', 3, 10, 37, 10, 0.2), *tracks])
            p = read(f)
            ids = {n.name: i for i, n in p.nets.items()}
            blocks, said = SB.plan(p, [ids['R'], ids['T']], 0.2, 0.2, 0.5)
            t = open(f, encoding='utf-8').read()
            open(f, 'w', encoding='utf-8').write(t[:t.rindex(')')] + '\n'.join(generate_zone_sexpr(n, p.nets[n].name, l, rings[0], holes=rings[1:], clearance=0.2, min_thickness=0.2, priority=9 - k)
                                                                             for k, (n, l, rings, _s) in enumerate(blocks)) + '\n)\n')
            p, on = read(f), {}
            for z in (z for z in p.zones if z.net_name in ('R', 'T')):
                m = get_zone_model(p, z)
                on[z.net_name] = max(collections.Counter(c for q in p.pads_by_net[z.net_id] if (c := m.query_component(q.global_x, q.global_y, size=0.6))).values())
            return {s[0]: int(re.search(r'(\d+) of \d+ pads at its body', s)[1]) for s in said if 'at its body' in s}, on, said
        cnt = counted('gap.kicad_pcb', [(f'T{k}', x, 17, 'T', 'F.Cu', 0.6, 0.6) for k, x in enumerate((8, 10, 12, 14, 26, 28))],
                      [('S', 'In2.Cu', 20, 0.6, 20, 13, 0.2), ('S', 'In2.Cu', 20, 15, 20, 19.4, 0.2), ('T', 'B.Cu', 8, 17, 28, 17, 0.2)])
        check('20. what the step counts stands on one piece', cnt[0] == cnt[1] == {'R': 8, 'T': 4}, f'counted {cnt[0]}, on one piece {cnt[1]}')
        cnt = counted('stays.kicad_pcb', [(f'T{k}', x, y, 'T', 'F.Cu', 0.6, 0.6) for k, (x, y) in enumerate(((22, 2), (22, 4), (22, 6), (4, 17), (36, 17)))],
                      [*ring(4, 17), *ring(36, 17), ('T', 'In2.Cu', 20, 4, 20, 12.4, 0.2)])
        check('21. round the track of a supply that keeps its own', cnt[0] == cnt[1] == {'R': 8} and any(s.startswith('T: left in tracks') for s in cnt[2]) and len(cnt[2]) == 2, f'counted {cnt[0]}, on one piece {cnt[1]}, {cnt[2]}')
        check('15. where one block has room the balls go first, else the most pads', [g[:2] for g in got] == [(20, ['R']), (20, ['T'])], f'{got}')
    import autoroute as AP

    def G(*nets, drc=0):
        return {'open': len(nets), 'open_nets': list(nets), 'drc': drc}

    was = G('S')
    a = dict(layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], layer_costs=[1.0, -1.0, -1.0, 1.0], clearance=0.1, track=0.1, via=0.45, drill=0.2, grid=0.1, power_widths={'R': 0.4})
    for why, blocks, routed, grade, want in (
            ('as good', {'rails': ['R'], 'poured': ['V']}, 'new', G('S'), 'new'), ('a net more open', {'rails': ['R'], 'poured': []}, 'new', G('S', 'Q'), 'old'),
            ('a violation more', {'rails': ['R'], 'poured': []}, 'new', G('S', drc=1), 'old'), ('no supply', {'rails': [], 'poured': []}, 'new', was, 'old'),
            ('the route failed', {'rails': ['R'], 'poured': []}, None, None, 'old'), ('the blocks failed', None, 'new', was, 'old')):
        asked = []

        def step(kind, args, tag, hold=False, parent=None):
            asked.append((kind, args))
            return ('blocks' if blocks else None, blocks, None) if kind == 'supply_blocks' else (routed, None, None)
        ch = SimpleNamespace(cur=None, run=step, grade=lambda b, before=None: grade, end_step=lambda **kw: None, decide=lambda *x, **kw: None, started=set())
        with contextlib.redirect_stdout(io.StringIO()):
            got = AP.lay_supplies(ch, a, 'old', was)
        args = asked[-1][1] if asked[-1][0] == 'route' else None
        ok = got == (want, grade if want == 'new' else was) and (args is None) == (not blocks or not blocks['rails'])
        if why == 'as good':
            k = args.index('--nets')
            ok = ok and args[k + 1:k + 3] == ['[R/]', '[V/]'] and args[args.index('--max-ripup') + 1] == '0' and '--rip-existing-nets' not in args \
                and args[args.index('--power-nets-widths') + 1] == '0.4' and args[args.index('--layer-costs') + 2] == '3.0'
        check(f'7. {why}: {want} ships', ok, f'{got} {args if why == "as good" else ""}')

    def laps(*grades, rails=('R', 'T')):
        """(what ships, what each lap was told to leave in tracks, its steps' tags) of a board whose S is open, the laps after one another graded GRADES"""
        tags, left = [], []

        def step(kind, args, tag, hold=False, parent=None):
            tags.append(tag)
            if kind == 'supply_blocks':
                left.append(args[args.index('--leave') + 1:] if '--leave' in args else [])
                return 'blocks', {'rails': [r for r in rails if r not in left[-1]], 'poured': ['V']}, None
            return f'lap{len(left)}', None, None
        after = iter(grades)
        ch = SimpleNamespace(cur=None, run=step, grade=lambda b, before=None: next(after), end_step=lambda **kw: None, decide=lambda *x, **kw: None, started=set())
        with contextlib.redirect_stdout(io.StringIO()):
            return AP.lay_supplies(ch, a, 'old', G('S'))[0], left, tags
    got = laps(G('S', 'T'), G('S'))
    check('7. a supply ends open with its pour: it stays in tracks, the step is done again for the others',
          got == ('lap2', [[], ['T']], ['supplies', 'route_supplies', 'supplies_again', 'route_supplies_again']), got)
    got = laps(G('S', 'T'), G('S', 'R'), G('S'), rails=('R', 'T', 'U'))[:2], laps(G('S', 'R', 'T'))[:2], laps(G('S', 'V'))[:2]
    check('7. ...and so on; not where none would be left, nor where a net it did not pour is the open one',
          got == (('lap3', [[], ['T'], ['T', 'R']]), ('old', [[]]), ('old', [[]])), got)

    def once_more(*grades, was=G('R', 'S'), a=a):
        """(what ships, what it grades, [(its nets, --max-ripup, tag, the planned step it belongs to)] of each route step) of a board graded WAS, its steps GRADES"""
        ran = []

        def step(kind, args, tag, hold=False, parent=None):
            if kind == 'supply_blocks':
                return 'blocks', {'rails': ['R'], 'poured': ['V']}, None
            ran.append((args[args.index('--nets') + 1:args.index('--no-bga-zones')], args[args.index('--max-ripup') + 1], tag, parent, *(['nearer'] if 'NEARER' in args else [])))
            return f'route{len(ran)}', None, None
        after = iter(grades)
        ch = SimpleNamespace(cur=None, run=step, grade=lambda b, before=None: next(after), end_step=lambda **kw: None, decide=lambda *x, **kw: None, started=set())
        with contextlib.redirect_stdout(io.StringIO()):
            return *AP.lay_supplies(ch, a, 'old', was), ran
    got = once_more(G('R', 'S'), G('S'))
    check('7. a supply open still is asked for once more, alone, what lies in its way moved', got == ('route2', G('S'), [
        (['[R/]', '[V/]'], '0', 'route_supplies', None), (['[R/]'], '5', 'route_supplies_open', 'route_supplies')]), got)
    near = dict(a, classes_cut=['NEARER'])
    got = once_more(G('S', 'V'), G('S'), was=G('S'), a=near), once_more(G('S'), was=G('S'), a=near)
    check('7. on a board that let a net nearer than its class asks: the supplies at the distance their classes ask, and nearer only what finds no way so', got == (
        ('route2', G('S'), [(['[R/]', '[V/]'], '0', 'route_supplies', None), (['[V/]'], '0', 'route_supplies_nearer', 'route_supplies', 'nearer')]),
        ('route1', G('S'), [(['[R/]', '[V/]'], '0', 'route_supplies', None)])), got)
    got = [once_more(G('R', 'S'), g)[0] for g in (G('R', 'S'), G('S', drc=1), G('S', 'Q'), None)] + [once_more(G('S'))[0], len(once_more(G('S'))[2])]
    check('7. ...and stays where that joins none, costs a violation or another net, or cannot be graded; a signal open is not asked for',
          got == ['route1'] * 5 + [1], got)

    def ships(first, others, after):
        """(what ships, its open nets, the boards the step was run on in turn): FIRST and OTHERS (name, grade); AFTER {name: grade}; R and V in reach"""
        ran, said = [], []

        def lay(ch, a, board, grade, nth=''):
            ran.append((board, nth))
            return board + '+', after[board]
        ch = SimpleNamespace(starts=[(g, b) for b, g in (first, *others)], decide=lambda tag, kept, why, **kw: said.append((kept, why)))
        real = AP.lay_supplies, AP.supplies_reach
        AP.lay_supplies, AP.supplies_reach = lay, lambda board, track: {'R', 'V'}
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                out, g = AP.ship_by_supplies(ch, a, *first)
        finally:
            AP.lay_supplies, AP.supplies_reach = real
        return (out, g['open_nets'], [b for b, _n in ran], [n for _b, n in ran], [k for k, _w in said])
    got = ships(('a', G('S')), [('b', G('S')), ('c', G('R'))], {'a': G('S'), 'c': G()})
    check('8. a signal open on the best board, a supply on another start\'s: that one ships, joined; one with a signal open is not asked',
          got == ('c+', [], ['a', 'c'], ['', '_2'], [True]), got)
    got = ships(('a', G('S')), [('b', G('R')), ('c', G('V'))], {'a': G('S'), 'b': G('R'), 'c': G()})
    check('8. ...where the first does not come out better the next is asked', got == ('c+', [], ['a', 'b', 'c'], ['', '_2', '_3'], [False, True]), got)
    got = ships(('a', G('S', 'T')), [('b', G('R', 'V', 'T')), ('c', G('R', 'S', 'T'))], {'a': G('S', 'T'), 'b': G('T')})
    check('8. ...nor one that has as many open that the step does not lay as are open now', got == ('b+', ['T'], ['a', 'b'], ['', '_2'], [True]), got)
    got = ships(('a', G('S')), [('b', G('R'))], {'a': G('S'), 'b': G('R')})
    check('8. as many open: the first stays', got == ('a+', ['S'], ['a', 'b'], ['', '_2'], [False]), got)
    got = ships(('a', G('R')), [('b', G('V'))], {'a': G(), 'b': G()})
    check('8. nothing open after the step: nothing else is asked', got == ('a+', [], ['a'], [''], []), got)
    with tempfile.TemporaryDirectory() as td:
        f = os.path.join(td, 'reach.kicad_pcb')
        run(td, 'reach')
        check('8. the nets in the step\'s reach', AP.supplies_reach(f, 0.1) == {'GND', 'V', 'R'}, AP.supplies_reach(f, 0.1))
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
