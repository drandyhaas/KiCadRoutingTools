#!/usr/bin/env python3
"""The lines by which a chip reads a current over a resistor of a few milliohms leave from the resistor's own pad, side by side, and stay so (sense_lines).

A chip that reads a current has a pin on each end of the resistor. Both nets carry the load too, and a line that leaves from the load's track reads that track as well: of 66 such
ends on 21 routed boards 27 read more than a tenth too much, 12 more than twice the current.

  1. which lines they are, by the circuit: two pins of a chip beside one another on the two ends of a resistor of 0.2 ohm and less, straight or behind a filter resistor; one pin
     where the other end is ground; two net ties that lead to two such pins. Not a jumper, not a resistor between two supply pins, no pull-up. What is on record goes first.
  2. a route step lays them first: with the copper in the resistor's pad taken away, the chip's pin hangs on no other pad of its net, and the two lines run together. Where a
     rule of the board gives the net a width of its own, its line is left to the routing. A line whose net class asks more clearance than the other's keeps that.
  3. the file holds each in a `sense:` group, so that a later step joins the net at the resistor's pad alone.
  4. a pair that begins at two net ties standing on the resistor's pads is laid the same way (the pair step gives such a pair up).
  5. an open net is never the price: where a line stands in its only way, the line gives way, and is still a line of its own from the resistor's pad to the chip's.

    python3 tests/test_sense_lines.py
"""
import contextlib
import io
import json
import math
import os
import re
import sys
import tempfile
import uuid

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
import run_utils                                                 # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def pad(number, x, y, net, size=(0.6, 0.6), pin='', kind='', shape='rect'):
    return (f'\t\t(pad "{number}" smd {shape} (at {x} {y}) (size {size[0]} {size[1]}) (layers "F.Cu" "F.Mask" "F.Paste")' + (f' (net "{net}")' if net else '')
            + (f' (pinfunction "{pin}")' if pin else '') + (f' (pintype "{kind}")' if kind else '') + f' (uuid "{uuid.uuid4()}"))\n')


def part(ref, x, y, pads, value='', lib='lib:part', more=''):
    return (f'\t(footprint "{lib}" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at {x} {y})\n\t\t(property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS"))\n'
            f'\t\t(property "Value" "{value}" (at 0 0 0) (layer "F.Fab"))\n' + more + ''.join(pads) + '\t)\n')


def chip(ref, x, y, pins, value='amplifier'):
    """an SO-8 at X, Y: PINS {number: (net, function, type)}"""
    at = {n: ((-2.7, -1.905 + 1.27 * (n - 1)) if n < 5 else (2.7, 1.905 - 1.27 * (n - 5))) for n in range(1, 9)}
    return part(ref, x, y, [pad(n, *at[n], *(pins.get(n, ('', '', ''))[:1]), (1.5, 0.6), *(pins.get(n, ('', '', ''))[1:])) for n in at], value, 'Package_SO:SOIC-8')


def plug(ref, x, y, nets):
    return part(ref, x, y, [pad(i + 1, 0, 2.54 * i, n, (1.7, 1.7), '', 'passive') for i, n in enumerate(nets)], 'plug', 'Connector_PinHeader_2.54mm:PinHeader')


def shunt(ref, x, y, a, b, value='R010', far=3.1):
    return part(ref, x, y, [pad(1, -far, 0, a, (1.2, 3.2), '', 'passive'), pad(2, far, 0, b, (1.2, 3.2), '', 'passive')], value, 'Resistor_SMD:R_2512_6332Metric')


def resistor(ref, x, y, a, b, value):
    return part(ref, x, y, [pad(1, -0.5, 0, a, (0.55, 0.6), '', 'passive'), pad(2, 0.5, 0, b, (0.55, 0.6), '', 'passive')], value, 'Resistor_SMD:R_0402_1005Metric')


def board(td, name, parts, size=(40, 24), more=''):
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write('(kicad_pcb\n\t(version 20260206)\n\t(generator "pcbnew")\n\t(generator_version "10.0")\n\t(general (thickness 1.6))\n\t(paper "A4")\n'
                 '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user) (31 "F.Fab" user))\n'
                 '\t(setup (pad_to_mask_clearance 0))\n' + ''.join(parts) + more
                 + f'\t(gr_rect (start 0 0) (end {size[0]} {size[1]}) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))\n)\n')
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {}}}, 'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.15, 'track_width': 0.15,
                   'via_diameter': 0.6, 'via_drill': 0.3}]}}, fh)
    return run_utils.evidence(path, 'the board')


def parsed(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def the_pad(pcb, name):
    ref, number = name.split('.')
    return next(p for p in pcb.footprints[ref].pads if p.pad_number == number)


def hangs_on(pcb, end, start):
    """the pads of the net that the pad END reaches by copper when what lies in the pad START is taken away, and whether it reaches START at all"""
    from geometry_utils import pad_copper_shape, shape_geom, via_on_layer
    from shapely.geometry import LineString, Point
    a, b, layers = the_pad(pcb, end), the_pad(pcb, start), pcb.board_info.copper_layers
    shape = lambda p: shape_geom(*pad_copper_shape(p))                                           # noqa: E731
    pads = [p for p in pcb.pads_by_net[a.net_id] if p is not b]

    def reached(cut):
        things = [((s.layer,), LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2), None) for s in pcb.segments if s.net_id == a.net_id]
        things += [(tuple(l for l in layers if via_on_layer(v, l)), Point(v.x, v.y).buffer(v.size / 2), None) for v in pcb.vias if v.net_id == a.net_id]
        things += [(tuple(l for l in layers if l in p.layers or '*.Cu' in p.layers), shape(p), p) for p in pads + ([] if cut else [b])]
        if cut:
            hole = shape(b).buffer(1e-3)
            things = [(l, g.difference(hole), p) for l, g, p in things]
        seen, new = set(), [next(i for i, t in enumerate(things) if t[2] is a)]
        while new:
            i = new.pop()
            if i in seen:
                continue
            seen.add(i)
            new += [j for j, t in enumerate(things) if j not in seen and set(t[0]) & set(things[i][0]) and not t[1].is_empty and t[1].intersects(things[i][1])]
        return {f'{things[i][2].component_ref}.{things[i][2].pad_number}' for i in seen if things[i][2] is not None}
    return sorted(reached(True) - {end}), start in reached(False)


def together(pcb, nets, starts, mm=1.0):
    """the share of the way of the lines from the pads STARTS that lies within MM of the other's copper, edge to edge, on one layer"""
    from shapely.geometry import LineString, Point
    from shapely.ops import unary_union
    ids = [next(i for i, n in pcb.nets.items() if n.name == name) for name in nets]
    its = [[s for s in pcb.segments if s.net_id == i and s.held_by == f'sense:{start}'] for i, start in zip(ids, starts)]
    whole = beside = 0.0
    for mine, other in ((its[0], its[1]), (its[1], its[0])):
        for s in mine:
            n = max(1, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 0.1))
            near = [LineString([(t.start_x, t.start_y), (t.end_x, t.end_y)]) for t in other if t.layer == s.layer]
            near = unary_union(near) if near else None
            for k in range(n):
                p, long = Point(s.start_x + (s.end_x - s.start_x) * (k + 0.5) / n, s.start_y + (s.end_y - s.start_y) * (k + 0.5) / n), math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / n
                whole += long
                beside += long * (near is not None and p.distance(near) <= mm + s.width)
    return beside / whole if whole else 0.0


#: a supply over a shunt to a load, and an amplifier with one input on each end of the shunt, off the load's way
AMPLIFIER = {1: ('VIN', 'IN+', 'input'), 2: ('VOUT', 'IN-', 'input'), 3: ('GND', 'GND', 'power_in'), 5: ('OUT', 'OUT', 'output'), 6: ('+3V3', 'VS', 'power_in')}
READING = [plug('J1', 3, 12, ['VIN', 'GND']), shunt('R1', 10, 12, 'VIN', 'VOUT'), plug('J2', 37, 12, ['VOUT', 'GND']), chip('U1', 24, 5, AMPLIFIER),
           plug('J3', 37, 3, ['OUT', '+3V3', 'GND'])]


def finds(td):
    print('1. which lines they are')
    from sense_lines import legs, sensing
    row = lambda r: {k: r[k] for k in ('part', 'nets', 'chip', 'pins', 'series') if k in r}      # noqa: E731
    say = lambda name, parts: [row(r) for r in sensing(parsed(board(td, name, parts)))]          # noqa: E731
    got = say('reading', READING)
    ok('1. a shunt with two inputs of a chip on its two ends', got == [{'part': 'R1', 'chip': 'U1', 'pins': ['1', '2']}], got)
    got = say('large', [shunt('R1', 10, 12, 'VIN', 'VOUT', '10k') if p is READING[1] else p for p in READING])
    ok('1. ...not where the resistor has 10k', got == [], got)
    pins = {**AMPLIFIER, 1: ('SP', 'IN+', 'input')}
    got = say('filter', [chip('U1', 24, 5, pins) if p is READING[3] else p for p in READING] + [resistor('R2', 18, 4, 'VIN', 'SP', '10R')])
    ok('1. one of the lines leads over a filter resistor', got == [{'part': 'R1', 'chip': 'U1', 'pins': ['1', '2'], 'series': ['R2']}], got)
    beside = {}
    for where, x, y in (('the chip', 18, 4), ('the shunt', 8.6, 9)):
        pcb = parsed(board(td, 'filter', [chip('U1', 24, 5, pins) if p is READING[3] else p for p in READING] + [resistor('R2', x, y, 'VIN', 'SP', '10R')]))
        beside[where] = [f'{a.start.component_ref} to {a.end.component_ref}' for a, b in legs(pcb, sensing(pcb)[0]) if a and b]
    ok('1. ...the whole line runs beside the longer piece of that one', beside == {'the chip': ['R1 to R2'], 'the shunt': ['R2 to U1']}, beside)
    got = say('pull', [chip('U1', 24, 5, pins) if p is READING[3] else p for p in READING] + [resistor('R2', 18, 4, 'VIN', 'SP', '100k')])
    ok('1. ...and over a pull-up there is none', got == [], got)
    power = {**AMPLIFIER, 1: ('VIN', 'VIN', 'power_in'), 2: ('VOUT', 'VOUT', 'power_out')}
    got = say('supplies', [chip('U1', 24, 5, power) if p is READING[3] else p for p in READING])
    ok('1. a resistor between two supply pins is no sensor', got == [], got)
    low = [plug('J1', 3, 12, ['VIN', 'GND']), shunt('R1', 10, 12, 'LOW', 'GND'), plug('J2', 37, 12, ['VIN', 'LOW']), chip('U1', 24, 5, {**AMPLIFIER, 1: ('LOW', 'CS', 'input'), 2: ('', '', '')})]
    got = say('low', low)
    ok('1. a shunt to ground is read by one pin', got == [{'part': 'R1', 'chip': 'U1', 'pins': ['1']}], got)
    got = say('ties', tied())
    ok('1. two net ties that lead to two pins side by side', got == [{'nets': ['SP', 'SN'], 'chip': 'U1', 'pins': ['1', '2']}], got)
    signals = [plug('J1', 3, 12, ['A', 'B']), tie('JP1', 8, 12, 'SP', 'A'), tie('JP2', 8, 14, 'SN', 'B'), chip('U1', 24, 5, {1: ('SP', 'IN+', 'input'), 2: ('SN', 'IN-', 'input')})]
    got = say('jumpers', signals)
    ok('1. ...but no jumpers between signals', got == [], got)
    import circuit_record
    path = board(td, 'recorded', READING)
    with contextlib.redirect_stdout(io.StringIO()):
        circuit_record.save_circuit(path, {'sensing': [{'chip': 'U1', 'pins': [2], 'part': 'R1', 'why': 'its datasheet'}]}, 'a test')
    pcb = parsed(path)
    got = [row(r) for r in sensing(pcb)], [(a.start.component_ref, a.end.pad_number) for r in sensing(pcb) for a, _b in legs(pcb, r)]
    ok('1. what is on record goes first', got == ([{'part': 'R1', 'chip': 'U1', 'pins': ['2']}], [('R1', '2')]), got)
    try:
        circuit_record.save_circuit(path, {'sensing': [{'chip': 'U1', 'pins': ['1', '2', '3'], 'part': 'R1', 'why': 'its datasheet'}]}, 'a test')
        ok('1. a row of three pins is refused', False, 'it was taken')
    except ValueError as e:
        ok('1. a row of three pins is refused', 'the one or two that read' in str(e), str(e))


def tie(ref, x, y, line, to, side=1):
    """a net tie: a pad for the LINE and one on the net TO, SIDE (1 right, -1 left) of it, edge to edge: the part itself joins the two"""
    return part(ref, x, y, [pad(1, 0, 0, line, (0.3, 0.3)), pad(2, 0.3 * side, 0, to, (0.3, 0.3))], 'tie', 'NetTie:NetTie-2_SMD', '\t\t(net_tie_pad_groups "1, 2")\n')


def tied():
    """the same with a net tie at the inner edge of each of the shunt's pads: the lines are nets of their own"""
    pins = {**AMPLIFIER, 1: ('SP', 'IN+', 'input'), 2: ('SN', 'IN-', 'input')}
    return [chip('U1', 24, 5, pins) if p is READING[3] else p for p in READING] + [tie('NT1', 7.45, 12, 'SP', 'VIN', -1), tie('NT2', 12.55, 12, 'SN', 'VOUT')]


def routed(path, out, nets, *more):
    """the board PATH routed by a route step of the command line -> (it, what the step said)"""
    with contextlib.redirect_stdout(io.StringIO()):
        _code, said = run_utils.run_step([run_utils.tool('route.py'), path, out, '--nets', *nets, *more], outputs=[out])
    return parsed(out), said


def says(tool, path, whole=False):
    """whether a checker finds nothing on the board PATH, and what it said, the end of it or the WHOLE"""
    with contextlib.redirect_stdout(io.StringIO()):
        code, said = run_utils.run_step([run_utils.tool(tool), path], findings_ok=True)
    return code == 0, said if whole else said[-400:]


def the_lines(pcb):
    """{the pad each line is held to: (its tracks, its vias, the pads it reads by, why it is not held or None)}"""
    return {b.join_label(): (len(b.segments), len(b.vias), sorted(f'{p.component_ref}.{p.pad_number}' for p in b.sense_pads), b.reason) for b in pcb.sense_branches}


def steps(td):
    print('2. a route step lays them first')
    path, out = board(td, 'step', READING), os.path.join(td, 'step_routed.kicad_pcb')
    pcb, said = routed(path, out, ['*'])
    for end, start in (('U1.1', 'R1.1'), ('U1.2', 'R1.2')):
        others, joined = hangs_on(pcb, end, start)
        ok(f"2. {end} hangs on the resistor's pad {start} and on nothing else", joined and not others, f"joined to it: {joined}; without that pad it still reaches {others}")
    share = together(pcb, ['VIN', 'VOUT'], ['R1.1', 'R1.2'])
    ok('2. the two lines run side by side', share > 0.6, f'{share:.2f} of their way')
    for tool in ('check_connected.py', 'check_drc.py'):
        clean, words = says(tool, out)
        ok(f'2. {tool} finds nothing on the board', clean, words)

    # (a resistor with pads of its own for the lines, each between two of the load's: a track comes out between them at y = 12.05 +- 0.04 alone, and the run's grid has 12.0 and 12.1)
    four = [pad(n, x, y, net, size, '', 'passive') for n, x, y, net, size in ((1, -1, -0.4505, 'VIN', (1.2, 0.44)), (1, -1, 0.4505, 'VIN', (1.2, 0.44)), (2, -1.25, 0, 'SP', (0.5, 0.2)),
                                                                              (4, 1, -0.4505, 'VOUT', (1.2, 0.44)), (4, 1, 0.4505, 'VOUT', (1.2, 0.44)), (3, 1.25, 0, 'SN', (0.5, 0.2)))]
    narrow = [part('R1', 10, 12.05, four, 'R010', 'Resistor_SMD:R_Shunt_4T') if p is READING[1] else p for p in tied()[:-2]]
    other, said = routed(board(td, 'narrow', narrow), os.path.join(td, 'narrow_routed.kicad_pcb'), ['*'], '--grid-step', '0.1', '--track-width', '0.127', '--clearance', '0.127')
    ok('2. a pad whose way out lies between two lines of the grid is left on a finer one', sorted(the_lines(other)) == ['R1.2', 'R1.3'] and 'no way from' not in said,
       f'{the_lines(other)}; {[s for s in said.splitlines() if " at U1" in s]}')
    ruled = board(td, 'ruled', READING)
    with open(ruled[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n(rule load (condition "A.NetName == \'VOUT\'") (constraint track_width (min 0.5mm)))\n')
    other, said = routed(ruled, os.path.join(td, 'ruled_routed.kicad_pcb'), ['*'])
    ok("2. a rule for the load's tracks holds for its line too: that one is the route step's, and the step says why", sorted(the_lines(other)) == ['R1.1']
       and 'no line from R1.2 to U1.2 by the rules for its net: a width of their own for its tracks' in said, f'{the_lines(other)}; {[s for s in said.splitlines() if " at U1" in s]}')
    beside = [part(f'TP{i}', x, y, [pad(1, 0, 0, 'GND', (1.0, 1.0), '', 'passive')], 'TP', 'TestPoint:TestPoint_Pad_D1.0mm') for i, (x, y) in enumerate(((15, 8), (15, 10.6), (18, 6.2), (18, 9)))]
    path = board(td, 'classed', READING + beside)
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', encoding='utf-8') as fh:
        proj = json.load(fh)
    proj['net_settings'].update(classes=proj['net_settings']['classes'] + [dict(proj['net_settings']['classes'][0], name='Far', clearance=0.45, priority=0)],
                                netclass_patterns=[{'netclass': 'Far', 'pattern': 'VIN'}], meta={'version': 4})
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump(proj, fh)
    out_ = os.path.join(td, 'classed_routed.kicad_pcb')
    other, _said = routed(path, out_, ['*'])
    clean, words = says('check_drc.py', out_)
    ok('2. where one of the two nets is in a class that asks more, both are laid, and at its distance', clean and sorted(the_lines(other)) == ['R1.1', 'R1.2'], f'{the_lines(other)}; {words}')

    print('3. they stay so')
    held = the_lines(pcb)
    ok('3. the file holds each line in a group', {k: v[2:] for k, v in held.items()} == {'R1.1': (['U1.1'], None), 'R1.2': (['U1.2'], None)}, held)
    import sense_lines
    from sense_branch import regrouped, sense_groups_from_text
    partly = os.path.join(td, 'partly.kicad_pcb')
    whole = {n: sorted(m) for n, _u, m in sense_groups_from_text(open(out, encoding='utf-8').read())}
    with open(partly, 'w', encoding='utf-8') as f:
        f.write(regrouped(open(out, encoding='utf-8').read(), 'sense:R1.2', whole['sense:R1.2'][1:], ()))
    pcb._laid_sense_groups = sense_lines.groups_on(pcb)
    with contextlib.redirect_stdout(io.StringIO()):
        sense_lines.declare(partly, pcb)
    again = sense_groups_from_text(open(partly, encoding='utf-8').read())
    ok('3. a group the board has by that name takes the line in', len(again) == 2 and {n: sorted(m) for n, _u, m in again} == whole, again)
    from plan_together import net_pieces
    n = next(i for i, x in pcb.nets.items() if x.name == 'VOUT')
    its = net_pieces(pcb, n, ['F.Cu', 'B.Cu'], [s for s in pcb.segments if s.net_id == n], [v for v in pcb.vias if v.net_id == n])
    on_line = {(round(x, 3), round(y, 3)) for s in pcb.segments if s.held_by == 'sense:R1.2' for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))} - {(13.1, 12.0)}
    ok("3. the plan of a run begins no route on the line, nor does it look for a way to the chip's pin",
       sorted(p.component_ref for ps, _at in its for p in ps) == ['J2', 'R1'] and not any(q in on_line for _p, at in its for q, _l in at), its)
    # (a test point beside the line, put on the board after it was routed: a later step joins it to its net)
    later = os.path.join(td, 'later.kicad_pcb')
    text, line = open(out, encoding='utf-8').read(), [s for s in pcb.segments if s.held_by == 'sense:R1.2']
    long = max(line, key=lambda s: math.hypot(s.end_x - s.start_x, s.end_y - s.start_y))
    x, y = (long.start_x + long.end_x) / 2, (long.start_y + long.end_y) / 2
    d = math.hypot(long.end_x - long.start_x, long.end_y - long.start_y)
    x, y = round(x + 1.2 * (long.end_y - long.start_y) / d, 2), round(y - 1.2 * (long.end_x - long.start_x) / d, 2)
    cut = text.rstrip().rindex(')')
    with open(later, 'w', encoding='utf-8') as f:
        f.write(text[:cut] + part('TP1', x, y, [pad(1, 0, 0, 'VOUT', (0.8, 0.8), '', 'passive')], 'TP', 'TestPoint:TestPoint_Pad_D1.0mm') + text[cut:])
    pcb, _said = routed(later, os.path.join(td, 'later_routed.kicad_pcb'), ['VOUT'])
    others, joined = hangs_on(pcb, 'U1.2', 'R1.2')
    ok('3. a later step joins its net at the resistor alone', joined and not others and the_lines(pcb)['R1.2'][3] is None, f'U1.2 joined: {joined}; without R1.2 it reaches {others}; {the_lines(pcb)}')
    mine, all_ = hangs_on(pcb, 'TP1.1', 'U1.2')
    ok('3. ...and it is joined', 'J2.1' in mine, mine)


def ties(td):
    print('4. a pair that begins at two net ties')
    path, out = board(td, 'ties', tied()), os.path.join(td, 'ties_routed.kicad_pcb')
    pcb, said = routed(path, out, ['*'])
    ends = [hangs_on(pcb, end, start) for end, start in (('U1.1', 'NT1.1'), ('U1.2', 'NT2.1'))]
    ok('4. each line leads from its tie to the chip', all(joined for _o, joined in ends), ends)
    share = together(pcb, ['SP', 'SN'], ['NT1.1', 'NT2.1'])
    ok('4. the two run side by side', share > 0.6, f'{share:.2f} of their way; {the_lines(pcb)}')
    # (the chip's pin on such a line is its supply's as often as not, and the net then asked for a supply's width)
    other, _said = routed(path, os.path.join(td, 'ties_wide.kicad_pcb'), ['*'], '--power-nets', 'SP', 'SN', '--power-nets-widths', '0.6', '0.6')
    widths = {b.name: max(s.width for s in b.segments) for b in other.sense_branches}
    ok("4. ...as wide as the run's tracks, whatever its net is asked for", widths == {'sense:NT1.1': 0.15, 'sense:NT2.1': 0.15}, widths)
    clean, words = says('check_connected.py', out)
    ok('4. check_connected.py finds nothing on the board', clean, words)
    before, after = (re.findall(r'^FOUND (\d+) DRC', says('check_drc.py', b, whole=True)[1], re.M) for b in (path, out))
    ok('4. nor check_drc.py, but what the given board has: a tie on each of the pads', before == after == ['2'], f'{before} before, {after} after')


def track(net, *ends, own=None):
    return f'\t(segment (start {ends[0]} {ends[1]}) (end {ends[2]} {ends[3]}) (width 0.25) (layer "F.Cu") (net "{net}") (uuid "{own or uuid.uuid4()}"))\n'


def gives_way(td):
    """X has a pad above and one below the line from R1 to U1, on a board of one layer whose whole width the net N takes: its load's track from the left edge to R1, the line from
    there to the right edge. The line is this step's, and held"""
    print('5. an open net is never the price')
    from kicad_oracle import find_kicad_cli
    if find_kicad_cli(warn=False) is None:
        print('  --   not asked: no KiCad here to say which nets are open')
        return
    import pour_cut_exchange as X
    from routing_config import GridRouteConfig
    one = lambda ref, x, y, net, size=0.4: part(ref, x, y, [pad(1, 0, 0, net, (size, size))])          # noqa: E731
    parts = [one('X1', 10, 10.4, 'X'), one('X2', 10, 3, 'X'), one('R1', 7, 7, 'N', 1.2), one('U1', 19.65, 7, 'N'), one('L1', 0.35, 7, 'N')]
    area = ('\t(zone (net "N") (layer "F.Cu") (uuid "%s") (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))'
            ' (polygon (pts (xy 0.3 5) (xy 5 5) (xy 5 9) (xy 0.3 9))))\n' % uuid.uuid4())
    for what, more in (('in tracks', ''), ('with a pour', area)):
        own, load = str(uuid.uuid4()), track('N', 0.35, 7, 7, 7)
        given = board(td, 'given', parts, (20, 14), load + more)
        path = board(td, 'shut', parts, (20, 14), load + track('N', 7, 7, 19.65, 7, own=own) + f'\t(group "sense:R1.1" (uuid "{uuid.uuid4()}") (members "{own}"))\n' + more)
        cfg, maps = X.by_name(GridRouteConfig(layers=['F.Cu'], grid_step=0.1, clearance=0.2, track_width=0.25, via_size=0.6, via_drill=0.3), {})
        movable = X.laid_since(parsed(path), parsed(given), {'X', 'N'})
        if not more:
            movable['N'] = ({k for k in movable['N'][0] if k[1][0] >= 7 or k[2][0] > 8}, set())            # (the line alone: the load's track was there)
        log = []
        out = X.repair_cut_pieces(path, [('X',)], movable, cfg, project_from=path, net_widths_by_name=maps, log=log.append)
        now = parsed(path)
        others, joined = hangs_on(now, 'U1.1', 'R1.1')
        ok(f'5. N {what}: X is joined across the line', out['whole'] == ['X'], log)
        ok(f'5. N {what}: the line has moved, is a line of its own from the resistor to the chip, and held', joined and not others and [b.reason for b in now.sense_branches] == [None]
           and len(now.sense_branches[0].segments) > 1, f"joined: {joined}; without R1.1 it reaches {others}; {the_lines(now)}")


def main():
    with tempfile.TemporaryDirectory(prefix='sense_lines_') as td:
        finds(td)
        steps(td)
        ties(td)
        gives_way(td)
    print(f"\n{'all checks passed' if not FAILS else str(len(FAILS)) + ' FAILED: ' + '; '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
