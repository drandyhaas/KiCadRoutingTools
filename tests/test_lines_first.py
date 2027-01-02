#!/usr/bin/env python3
"""The lines of a crystal and of a radio lie before their chip's pins are led out (py_router/lines_first.py).

A fan-out led a crystal's two pins past the crystal with all others, crossed, and the router brought them back over one another with vias.

1. whole, on the chip's side, with no via, and clear of the ground straight ahead of every other pin; CONTROL: without that ground shut the same line runs across it; and as far off the
   board's edge as its project asks; no narrower than a rule of the board lets a track be in the chip's courtyard;
2. what is not laid here: a net the step was not asked for, one that has copper, an oscillator's, and a line with no way on its side; the board that was given stays as it is;
3. a radio line through its matching parts, as wide as its ohms ask, narrower only beside the pins of the chip and the ground kept ahead of them; one from chip to chip clear of that
   ground at its other end too;
4. both fan-outs: the pins with their line get no second way out, every other pin still gets its own;
5. a chip that needs no fan-out, on a board with differential pairs (a pair went between the crystal and its chip): autoroute.py asks its fan-out for the lines alone, before the pairs, and
   keeps what is whole and nothing else.

    python3 tests/test_lines_first.py
"""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer')] + [TESTS_DIR]
import lines_first                                               # noqa: E402
from test_circuit_record import board, pad, parse, part, save    # noqa: E402

FAILS = []
SIZES = dict(track_width=0.15, clearance=0.15, via_size=0.5, via_drill=0.3)


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'), flush=True)
    if not cond:
        FAILS.append(what)


def chip(nets, x=10, y=10):
    """a chip with a column of pins 0.5 mm apart on its right side, NETS from the top, and one on its left"""
    return part('U1', x, y, [pad(i + 1, 2, 0.5 * i - 2, n, (0.9, 0.25)) for i, n in enumerate(nets)] + [pad(99, -2, 0, 'GND', (0.9, 0.25))], lib='Package_SO:chip')


#: a crystal below the row its two pins stand at the top of, so that the short way runs down along the other pins; each of those goes somewhere
PINS = ['XI', 'XO', 'S3', 'S4', 'S5', 'S6', 'S7', 'S8']
CRYSTAL = part('Y1', 14, 16, [pad(1, -1, 0, 'XI', (0.8, 1)), pad(2, 1, 0, 'XO', (0.8, 1))], '12MHz', 'Crystal:synth')
FAR = part('J1', 25, 5, [pad(i, 0, 1.5 * i, n) for i, n in enumerate(PINS[2:])])


def lay(pcb, ref='U1', **more):
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        got = lines_first.lay(pcb.footprints[ref], pcb, **dict(SIZES, **more))
    out = {}
    for s in got:
        out.setdefault(pcb.nets[s.net_id].name, []).append(s)
    return out


def joined(pcb, name, tracks):
    from plan_together import net_pieces
    net = next(i for i, n in pcb.nets.items() if n.name == name)
    return len(net_pieces(pcb, net, ['F.Cu'], tracks, [])) == 1


def across(tracks, deep=1.3):
    """(mm) of TRACKS in the ground straight ahead of the pins 3 to 8"""
    from shapely.geometry import LineString, box
    ahead = box(12.45, 10 - 1 - 0.125, 12.45 + deep, 10 + 1.5 + 0.125)
    return sum(LineString([(s.start_x, s.start_y), (s.end_x + 1e-9, s.end_y)]).intersection(ahead).length for s in tracks)


def the_lines(td):
    print('1. the lines')
    pcb = parse(board(td, 'lines', [chip(PINS), CRYSTAL, FAR]))
    before = len(pcb.segments)
    got = lay(pcb)
    ok('both whole, on the chip\'s side', set(got) == {'XI', 'XO'} and all(joined(pcb, n, its) and {s.layer for s in its} == {'F.Cu'} for n, its in got.items()), {n: len(v) for n, v in got.items()})
    ok('clear of the ground ahead of the other pins', across([s for its in got.values() for s in its]) == 0, across([s for its in got.values() for s in its]))
    ok('at 0, 45 or 90 degrees alone', all(min(abs(s.end_x - s.start_x), abs(s.end_y - s.start_y), abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y))) < 1e-3 for its in got.values() for s in its if math.dist(
        (s.start_x, s.start_y), (s.end_x, s.end_y)) > 0.1))
    ok('the board that was given stays as it is', len(pcb.segments) == before)
    import area_clearance
    real = area_clearance.part_region_floors
    area_clearance.part_region_floors = lambda _pcb, fp, _layers, clearance, track, *_a: (clearance, max(track, 0.18) if fp.reference == 'U1' else track, [])
    try:
        ruled = lines_first.with_them(pcb.footprints['U1'], pcb, dict(SIZES), lambda _board, _nets: ([], []))[0]
    finally:
        area_clearance.part_region_floors = real
    ok("as wide as a rule asks in the chip's courtyard, as its escape is", ruled and {t['width'] for t in ruled} == {0.18}, sorted({t['width'] for t in ruled}))
    was, lines_first._mouths = lines_first._mouths, lambda *_a: []
    try:
        control = lay(pcb)
    finally:
        lines_first._mouths = was
    ok('CONTROL: with that ground open a line runs across it', across([s for its in control.values() for s in its]) > 0.5, across([s for its in control.values() for s in its]))


def off_the_edge(td):
    """the crystal lies along the board's upper edge: the short way runs 0.4 mm from it, and the project asks for 1 mm"""
    path = board(td, 'edge', [chip(['XI', 'XO', 'S3', 'S4'], y=2.6), part('Y1', 18, 1.6, [pad(1, -1.5, 0, 'XI', (0.8, 1.6)), pad(2, 1.5, 0, 'XO', (0.8, 1.6))], '12MHz', 'Crystal:synth'),
                              part('J1', 25, 8, [pad(i, 0, 1.5 * i, n) for i, n in enumerate(['S3', 'S4'])])])
    near = lambda: min((min(s.start_y, s.end_y) - s.width / 2 for its in lay(parse(path)).values() for s in its), default=9.0)                   # noqa: E731
    free = near()
    with open(path[:-10] + '.kicad_pro', encoding='utf-8') as fh:
        d = json.load(fh)
    d.setdefault('board', {}).setdefault('design_settings', {}).setdefault('rules', {})['min_copper_edge_clearance'] = 1.0
    with open(path[:-10] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump(d, fh)
    ok("as far off the board's edge as its project asks", 0.99 < near() < 9 and free < 0.9, (near(), free))


def not_here(td):
    print('2. what is not laid here')
    pcb = parse(board(td, 'none', [chip(PINS), CRYSTAL, FAR]))
    xo = next(i for i, n in pcb.nets.items() if n.name == 'XO')
    ok('a net the step was not asked for', set(lay(pcb, asked=lambda net: net != xo)) == {'XI'})
    from kicad_parser import Segment
    pcb.segments.append(Segment(start_x=12, start_y=8.5, end_x=13, end_y=8.5, width=0.15, layer='F.Cu', net_id=xo))
    ok('one that has copper', set(lay(pcb)) == {'XI'})
    clock = part('X2', 16, 16, [pad(1, -1, -1, 'VCC'), pad(2, 1, -1, 'GND'), pad(3, 1, 1, 'S3'), pad(4, -1, 1, 'S4')], '25MHz', 'Oscillator:synth')
    supply = part('C1', 20, 16, [pad(1, 0, 0, 'VCC'), pad(2, 1, 0, 'GND')], '100n', 'Capacitor_SMD:C_0402')
    pcb = parse(board(td, 'driven', [chip(PINS), clock, supply, part('U3', 26, 16, [pad(1, 0, 0, 'VCC'), pad(2, 0, 1, 'GND')], lib='Regulator:LDO')]))
    from crystals_and_antennas import crystals
    ok("an oscillator's, though it is on the list of clocks", [r['part'] for r in crystals(pcb)] == ['X2'] and not lay(pcb), crystals(pcb))
    from held_first import crystal_lines
    held = {name: sorted(b.nets[leg.net_id].name for leg in crystal_lines(b, None, list(b.nets))) for name, b in (('crystal', parse(board(td, 'none2', [chip(PINS), CRYSTAL, FAR]))), ('oscillator', pcb))}
    ok("the route step holds the ground of a crystal's lines, and none of an oscillator's", held == {'crystal': ['XI', 'XO'], 'oscillator': []}, held)
    wall = part('J2', 0, 13.2, [pad(i, 0.5 * i, 0, f'W{i}', (0.45, 0.6)) for i in range(61)])
    pcb = parse(board(td, 'wall', [chip(PINS), CRYSTAL, FAR, wall]))
    ok('a line with no way on its side', not lay(pcb))


def the_radio(td):
    print('3. the radio line')
    from crystals_and_antennas import feed_widths
    antenna = part('AE1', 24, 8, [pad(1, 0, 0, 'FEED', (0.8, 0.8))], '868MHz', 'RF_Antenna:synth')
    match = part('L1', 18, 8, [pad(1, -0.6, 0, 'RFIO', (0.8, 0.8)), pad(2, 0.6, 0, 'FEED', (0.8, 0.8))], '3n9', 'Inductor_SMD:L_0402')
    pcb = parse(board(td, 'radio', [chip(['RFIO', *PINS[2:]]), antenna, match, FAR]))
    want = {pcb.nets[i].name: w for i, w in feed_widths(pcb, list(pcb.nets)).items()}
    got = lay(pcb)
    ok('both its nets, on both sides of the coil', set(got) == {'RFIO', 'FEED'} == set(want) and all(joined(pcb, n, its) for n, its in got.items()), (set(got), want))
    ok('as wide as 50 ohm asks on 1.6 mm of board, with ground 0.2 mm beside it', 0.7 < min(want.values()) <= max(want.values()) < 0.85, want)
    ok('from the coil to the antenna all of it', all(abs(s.width - want['FEED']) < 1e-6 for s in got['FEED']), sorted({s.width for s in got['FEED']}))
    narrow = [s for s in got['RFIO'] if s.width < want['RFIO'] - 1e-6]
    ok('narrower only beside the pins and the ground kept ahead of them', narrow and max(max(s.start_x, s.end_x) for s in narrow) < 15.1 and any(abs(s.width - want['RFIO']) < 1e-6 for s in got['RFIO']), [(s.width, round(s.start_x, 2), round(s.end_x, 2)) for s in got['RFIO']])


def chip_to_chip(td):
    from shapely.geometry import LineString, box
    names = ['T1', 'T2', 'T3', 'RFIO', 'T5', 'T6']
    there = part('U2', 24, 12, [pad(i + 1, 2, 0.5 * i - 2, n, (0.9, 0.25)) for i, n in enumerate(names)] + [pad(99, -0.4, 0, 'GND', (3.6, 5))], lib='Package_SO:chip')
    ends = part('J1', 40, 3, [pad(i, 0, 1.5 * i, n) for i, n in enumerate([*PINS[2:], *(n for n in names if n != 'RFIO')])])
    path = board(td, 'two_chips', [chip(['RFIO', *PINS[2:]]), there, ends], size=(45, 25))
    save(path, {'antenna': [{'nets': ['RFIO'], 'chip': 'U1', 'pins': ['1'], 'why': 'a radio line from chip to chip'}]})
    pcb = parse(path)
    ahead = box(24 + 2.45, 12 - 2 - 0.125, 24 + 2.45 + 1.3, 12 - 1 + 0.125)
    mm = lambda its: sum(LineString([(s.start_x, s.start_y), (s.end_x + 1e-9, s.end_y)]).buffer(s.width / 2).intersection(ahead).area for s in its)      # noqa: E731
    got = lay(pcb)
    ok('from chip to chip: whole, and clear of the ground ahead of the other chip\'s pins', set(got) == {'RFIO'} and joined(pcb, 'RFIO', got['RFIO']) and mm(got['RFIO']) < 0.01, (list(got), mm(got.get('RFIO', []))))
    was = lines_first._mouths
    lines_first._mouths = lambda fp, *more: was(fp, *more) if fp.reference == 'U1' else []
    try:
        control = lay(pcb)
    finally:
        lines_first._mouths = was
    ok('CONTROL: with that ground open it lies there', mm(control.get('RFIO', [])) > 0.1, mm(control.get('RFIO', [])))


def the_fanouts():
    print('4. the fan-outs')
    from qfn_fanout import generate_qfn_fanout
    pcb = parse(os.path.join(ROOT, 'kicad_files', 'watchy.kicad_pcb'))
    pcb.segments, pcb.vias = [s for s in pcb.segments if s.graphic], []
    lines = {'/32K_P', '/32K_N', '/40M_P', '/40M_N', 'Net-(U4-XTAL_P)'}
    for method in ('stubs', 'lattice'):
        got = {}
        for name, lay_ in (('with', lines_first.lay), ('without', lambda *_a, **_k: [])):
            was, lines_first.lay = lines_first.lay, lay_
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    tracks, vias, failed = generate_qfn_fanout(pcb.footprints['U4'], pcb, method=method, grid_step=0.05, track_width=0.1, clearance=0.1, via_size=0.5, via_drill=0.3)
            finally:
                lines_first.lay = was
            by = {}
            for t in tracks:
                by.setdefault(pcb.nets[t['net_id']].name, []).append(t)
            got[name] = by, {pcb.nets[v['net_id']].name for v in vias}, failed
        from qfn_fanout.lattice_method import as_items
        whole = {n for n in lines if joined(pcb, n, as_items(got['with'][0].get(n, []), [])[0])}
        ok(f'{method}: the lines of both crystals whole and with no via', whole == lines and not lines & got['with'][1], (sorted(lines - whole), got['with'][1] & lines))
        ok(f'{method}: CONTROL: none is whole without it', not any(joined(pcb, n, as_items(got['without'][0].get(n, []), [])[0]) for n in lines - {'Net-(U4-XTAL_P)'}))
        ok(f'{method}: no pin fewer led out', set(got['without'][0]) - lines <= set(got['with'][0]) | got['with'][1] and len(got['with'][2]) <= len(got['without'][2]),
           (sorted(set(got['without'][0]) - set(got['with'][0])), got['with'][2], got['without'][2]))


def the_array():
    from bga_fanout import generate_bga_fanout
    from qfn_fanout.lattice_method import as_items
    pcb = parse(os.path.join(ROOT, 'kicad_files', 'interf_u_unrouted_placed.kicad_pcb'))
    lines, led = {'Net-(C3-Pad1)', 'Net-(U9-P{slash}A3)', '/8MH-OUT'}, {}
    for name, lay_ in (('with', lines_first.lay), ('without', lambda *_a, **_k: [])):
        was, lines_first.lay = lines_first.lay, lay_
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                tracks, *_rest = generate_bga_fanout(pcb.footprints['U9'], pcb, layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, via_size=0.6, via_drill=0.3)
        finally:
            lines_first.lay = was
        led[name] = {}
        for t in tracks:
            led[name].setdefault(pcb.nets[t['net_id']].name, []).append(t)
    ok('an array: the lines of the crystal whole, on one layer', all(joined(pcb, n, as_items(led['with'].get(n, []), [])[0]) and {t['layer'] for t in led['with'][n]} == {'F.Cu'} for n in lines))
    ok('CONTROL: none is whole without it', not any(joined(pcb, n, as_items(led['without'].get(n, []), [])[0]) for n in lines))
    ok('no ball fewer led out', set(led['without']) - lines <= set(led['with']), sorted(set(led['without']) - set(led['with'])))


def no_fanout(td):
    print('5. a chip that needs no fan-out')
    import autoroute as AP
    import run_utils
    from copy_board import copy_board
    from lines_first import with_no_fanout
    path = os.path.join(td, 'e.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        copy_board(os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb'), path)
        a = AP.analyze(run_utils.evidence(path, 'the example board'))
        tags = [r['tag'] for r in AP.plan_steps(a)['steps']]
        pcb = parse(path)
    lines = ['Net-(C2-Pad1)', 'Net-(C4-Pad1)']
    ok("the plan: the two lines of the crystal by the fan-out of its chip, before the pair", a['lines'] == {'U1': lines} and tags.index('fanout_U1') < tags.index('diffpairs'), (a['lines'], tags))
    ok('none of a chip with a fan-out of its own', with_no_fanout(pcb, ['U1']) == {}, with_no_fanout(pcb, ['U1']))
    radio = parse(board(td, 'radio2', [chip(['RFIO', *PINS[2:]]), part('AE1', 24, 8, [pad(1, 0, 0, 'RFIO', (0.8, 0.8))], '868MHz', 'RF_Antenna:synth'), FAR]))
    ok('a radio line is left to the route step', with_no_fanout(radio) == {} and lines_first.lines_of(radio.footprints['U1'], radio), with_no_fanout(radio))

    class Chain(AP.ChainEvents):
        """the chain with every step run for real"""

        def __init__(self, board_):
            self.cur, self.steps, self.asked = board_, [], []

        def run(self, kind, args, tag, parent=None, **_more):
            self.end_step()
            out = os.path.join(td, tag + '.kicad_pcb')
            self.asked.append([x for x in args[args.index('--nets') + 1:args.index('--width')]])
            r = subprocess.run([sys.executable, '-X', 'utf8', AP.TOOLS[kind], *(self.cur if x == '{IN}' else out if x == '{OUT}' else x for x in args)], capture_output=True, text=True,
                               env=run_utils.tool_env(), timeout=300)
            self.steps.append({'tag': tag, 'ok': r.returncode == 0})
            said = [json.loads(line.split(': ', 1)[1]) for line in r.stdout.splitlines() if line.startswith('JSON_SUMMARY: ')]
            return (out if os.path.exists(out) else None), (said or [None])[-1], {}

        def accept(self, out):
            self.cur = out or self.cur

    def step(board_, a_):
        ch, fans = Chain(board_), []
        with contextlib.redirect_stdout(io.StringIO()):
            AP.fan_out_lines(ch, a_, fans)
        got = {}
        after = parse(run_utils.evidence(ch.cur, "the step's board"))
        for s in after.segments:
            if not s.graphic:
                got.setdefault(after.nets[s.net_id].name, []).append(s)
        return ch, fans, after, got
    ch, fans, after, got = step(path, a)
    ok('both whole, nothing else on the board, and a second fan-out of another part lays them again', set(got) == set(lines) and all(joined(after, n, its) for n, its in got.items()) and not after.vias
       and len(fans) == 1 and fans[0]['best']['rung'] == 0 and ch.decisions[-1]['kept'], (sorted(got), len(after.vias), ch.decisions[-1:]))
    # the crystal's second pad behind a wall of other nets' pads
    chip2 = part('U1', 10, 10, [pad(i + 1, x, 1.27 * j - 1.9, n, (1.5, 0.6)) for i, (x, j, n) in enumerate((x, j, n) for x, side in ((2.7, ('XI', 'XO', 'S3', 'S4')), (-2.7, ('GND', 'S5', 'S6', 'S7')))
                                                                                                      for j, n in enumerate(side))], lib='Package_SO:SOIC-8')
    ring = part('J2', 19, 12, [pad(1, 0, -1.1, 'W1', (2.4, 0.5)), pad(2, 0, 1.1, 'W2', (2.4, 0.5)), pad(3, -1.0, 0, 'W3', (0.5, 1.4)), pad(4, 1.0, 0, 'W4', (0.5, 1.4))])
    crystal = part('Y1', 18, 10, [pad(1, -1, -2, 'XI', (0.8, 0.8)), pad(2, 1, 2, 'XO', (0.8, 0.8))], '12MHz', 'Crystal:synth')
    shut = board(td, 'shut', [chip2, ring, crystal, part('J1', 27, 5, [pad(i, 0, 1.5 * i, n) for i, n in enumerate(['S3', 'S4', 'S5', 'S6', 'S7', 'W1', 'W2', 'W3', 'W4'])])])
    ch, fans, after, got = step(shut, dict(a, lines=with_no_fanout(parse(shut)), track=0.15, clearance=0.15))
    ok('one that has no way on its side: the other alone, and no stub of the first', [len(x) for x in ch.asked] == [2, 1] and set(got) == {'XI'} and joined(after, 'XI', got['XI']) and fans[0]['best']['rung'] == 1,
       (ch.asked, sorted(got), ch.decisions[-1:]))


def main():
    with tempfile.TemporaryDirectory() as td:
        the_lines(td)
        off_the_edge(td)
        not_here(td)
        the_radio(td)
        chip_to_chip(td)
        the_fanouts()
        the_array()
        no_fanout(td)
    print('PASS' if not FAILS else f'FAIL ({len(FAILS)}): ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
