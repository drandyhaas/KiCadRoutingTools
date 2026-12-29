#!/usr/bin/env python3
"""No foreign track goes through a crystal, a coil or a filter, between its pads (crystals_and_antennas.quiet_areas).

The gap between the pads of such a part was ground like any other to the router: chip selects, bus lines and supplies ran straight through crystals, coils and filters, where
designers have none.

1. which parts: a crystal and an oscillator by word and circuit, a coil, a filter, a part in the line to an antenna; none of an oscillator's can on four legs, a bead, a resistor, a capacitor, a transformer's name on a test point; what the
   board's record says comes before any name, and a crystal it does not know is none;
2. the area: between the pads, on the part's own face, closed to every net but the part's own, the ground's and that of a pad which lies in it;
3. a net whose straight way leads through goes round, by the plan of all nets and by the router alone; through a resistor in the crystal's place it goes straight on;
4. it is a wish: where there is no other way the net goes through and is joined, and no report calls it a fault.

    python3 tests/test_quiet_areas.py
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer')] + [TESTS_DIR]
import run_utils                                                 # noqa: E402
from test_circuit_record import board, pad, parse, part, save    # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'), flush=True)
    if not cond:
        FAILS.append(what)


def four(ref, x, y, nets, value='', lib='Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm'):
    """a part of four pads 2.2 by 1.7 mm apart, a gap of 0.8 mm between the left and the right two"""
    return part(ref, x, y, [pad(n, dx, dy, net, (1.4, 1.2)) for n, dx, dy, net in zip((1, 2, 3, 4), (-1.1, 1.1, 1.1, -1.1), (0.85, 0.85, -0.85, -0.85), nets)], value, lib)


def two(ref, x, y, a, b, value='', lib='lib:part'):
    return part(ref, x, y, [pad(1, -1.1, 0, a, (1.0, 1.4)), pad(2, 1.1, 0, b, (1.0, 1.4))], value, lib)


CHIP = part('U1', 15, 4, [pad(n, dx, 0, net) for n, (dx, net) in enumerate(((-2, 'XI'), (0, 'S'), (2, 'XO'), (4, 'GND'), (6, 'VCC')))], lib='Package_SO:chip')
CRYSTAL = four('Y1', 15, 10, ('XI', 'GND', 'XO', 'VSS'), '12MHz')      # (two grounds: one would be joined through the gap)


def through(pcb, ref='Y1', net='S'):
    """mm of the tracks of NET between the pads of REF on their face"""
    from shapely.geometry import LineString, box
    from shapely.ops import unary_union
    fp = pcb.footprints[ref]
    area = unary_union([box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2) for p in fp.pads]).convex_hull
    return sum(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).intersection(area).length for s in pcb.segments if s.layer == fp.layer and pcb.nets[s.net_id].name == net)


def which_parts(td):
    print('1. which parts')
    from crystals_and_antennas import crystals, quiet_areas
    more = [four('X1', 5, 10, ('VCC', 'GND', 'CK', 'VCC'), '25MHz', 'lib:osc_2520'), four('X2', 5, 15, ('A', 'B', 'C', 'D'), 'Conn', 'Connector:Qwiic'),
            two('L1', 22, 5, 'SW', 'VCC', '2u2', 'Inductor_SMD:L_1210'), two('L2', 22, 9, 'VCC', 'VA', '600R@100MHz', 'Inductor_SMD:L_0603'),
            two('FB1', 22, 13, 'VCC', 'VB', '600R@100MHz', 'Inductor_SMD:L_0603'), two('R1', 26, 5, 'A', 'B', '12M'), two('C1', 26, 9, 'VCC', 'GND', '100n', 'Capacitor_SMD:C_0603'),
            two('FL1', 26, 13, 'A', 'C', 'SAW 868MHz', 'Filter:SAW_filter'), four('X3', 8, 5, ('VCC', 'GND', 'S', 'VCC'), '8MHz', 'Oscillator:DIP-14').replace(' smd rect', ' thru_hole circle').replace(
                '(layers "F.Cu" "F.Mask" "F.Paste")', '(drill 0.8) (layers "*.Cu" "*.Mask")'), two('TP1', 26, 17, 'A', 'D', 'transformer', 'TestPoint:synth')]
    chip2 = part('U2', 12, 16, [pad(n, n, 0, net) for n, net in enumerate(('CK', 'A', 'B', 'C', 'D', 'SW', 'VA', 'VB'))], lib='Package_SO:chip')
    path = board(td, 'which', [CHIP, CRYSTAL, chip2, *more])
    with contextlib.redirect_stdout(io.StringIO()):
        got = {k['quiet'][0]: k['quiet'][1] for k in quiet_areas(parse(path))}
        rows = crystals(parse(path))
    ok('a crystal, an oscillator, a coil, a filter; no can on four legs, bead, resistor, capacitor, connector or test point', got == {'Y1': 'clock', 'X1': 'clock', 'L1': 'coil', 'FL1': 'filter'}
       or got == {'Y1': 'clock', 'X1': 'clock', 'L1': 'coil', 'FL1': 'saw'}, got)
    ok("the crystal's lines and its chip, the oscillator's output alone", {r['part']: (set(r['nets']), r.get('chip')) for r in rows} == {'Y1': ({'XI', 'XO'}, 'U1'), 'X1': ({'CK'}, 'U2'), 'X3': ({'S'}, 'U1')}, rows)
    line = board(td, 'line', [part('U1', 15, 4, [pad(n, n, 0, net) for n, net in enumerate(('R', 'S', 'GND'))], lib='Package_SO:chip'), two('C7', 15, 10, 'R', 'F', '100p', 'Capacitor_SMD:C_0402'),
                              two('C8', 22, 10, 'S', 'GND', '100n', 'Capacitor_SMD:C_0402'), part('AE1', 15, 15, [pad(1, 0, 0, 'F')], '2450AT18A100', 'RF_Antenna:synth')])
    with contextlib.redirect_stdout(io.StringIO()):
        got = {k['quiet'][0]: k['quiet'][1] for k in quiet_areas(parse(line)) if k['quiet'][1] != 'antenna'}
    ok('the capacitor in the line to an antenna, and no other', got == {'C7': 'radio line'}, got)
    save(path, {'crystal': [{'part': 'X2', 'nets': ['A', 'B'], 'why': 'a resonator, by its data sheet'}]})
    with contextlib.redirect_stdout(io.StringIO()):
        got = {k['quiet'][0] for k in quiet_areas(parse(path))}
    ok('on record: that part, and no name is asked', got == {'X2', 'L1', 'FL1'}, got)
    save(path, {'crystal': {'none': 'the chip has its own'}})
    with contextlib.redirect_stdout(io.StringIO()):
        got = {k['quiet'][0] for k in quiet_areas(parse(path))}
    ok('on record that there is none: none', got == {'L1', 'FL1'}, got)


def the_area(td):
    print('2. the area')
    from crystals_and_antennas import quiet_areas
    lone = part('TP2', 15, 10, [pad(1, 0, 0, 'S', (0.4, 0.4))])
    for name, extra, shut in (('area', [], {'S', 'VCC'}), ('pad', [lone], {'VCC'})):
        with contextlib.redirect_stdout(io.StringIO()):
            (ko,) = quiet_areas(parse(board(td, name, [CHIP, CRYSTAL, two('R9', 5, 5, 'S', 'VCC'), *extra])))
        ok('a net with a pad in it keeps its way' if extra else 'closed to every net but its own and the ground', ko['nets'] == shut, ko['nets'])
    xs, ys = zip(*ko['polygon'])
    ok('between the pads, on its own face alone', tuple(round(v, 6) for v in (min(xs), max(xs), min(ys), max(ys))) == (13.2, 16.8, 8.55, 11.45) and ko['layers'] == {'F.Cu'} and not ko['tracks_allowed'] and not ko['vias_allowed'],
       (min(xs), max(xs), min(ys), max(ys), ko['layers']))


def route(path, out, plan, *layers):
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), path, out, '--nets', '*', '--layers', *layers, '--clearance', '0.2', '--track-width', '0.2',
                        '--via-size', '0.6', '--via-drill', '0.3'], capture_output=True, text=True, env=dict(run_utils.tool_env(), KICAD_PLAN_TOGETHER=plan), timeout=600)
    return parse(run_utils.evidence(out, "the route step's output")), r.stdout


def the_route(td):
    print('3. route.py')
    for plan in ('1', '0'):
        who = 'the plan' if plan == '1' else 'the router alone'
        for name, middle in (('crystal', CRYSTAL), ('resistor', four('RN1', 15, 10, ('XI', 'GND', 'XO', 'VSS'), '10k', 'Resistor_SMD:R_Array'))):
            path = board(td, f'{name}{plan}', [CHIP, middle, part('J1', 15, 16, [pad(1, 0, 0, 'S'), pad(2, 6, 0, 'VCC')])])
            pcb, _log = route(path, path[:-10] + '_out.kicad_pcb', plan, 'F.Cu')
            mm = through(pcb, 'Y1' if name == 'crystal' else 'RN1')
            ok(f"{who}: {'round the crystal' if name == 'crystal' else 'straight on through a resistor network in its place (what is measured)'}",
               any(pcb.nets[s.net_id].name == 'S' for s in pcb.segments) and (mm == 0 if name == 'crystal' else mm > 2), mm)


def only_way(td):
    print('4. no other way')
    # (a board so narrow that nothing goes beside the pads)
    parts = [part('U1', 2.2, 2, [pad(n, -1.1 + 1.1 * n, 0, net) for n, net in enumerate(('XI', 'S', 'XO'))], lib='Package_SO:chip'), four('Y1', 2.2, 7, ('GND', 'VSS', 'XO', 'XI'), '12MHz'),
             part('J1', 2.2, 12, [pad(1, 0, 0, 'S')])]
    path = board(td, 'narrow', parts, size=(4.4, 14))
    out = path[:-10] + '_out.kicad_pcb'
    pcb, log = route(path, out, '1', 'F.Cu')
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_connected.py'), out, '--nets', 'S'], capture_output=True, text=True, env=run_utils.tool_env(), timeout=600)
    ok('the net is joined, through the crystal', r.returncode == 0 and 'ALL NETS FULLY CONNECTED' in r.stdout and through(pcb) > 2, (r.stdout[-300:], through(pcb)))
    ok('... and no report calls it a fault', 'WARNING: net-filtered' not in log, log[-400:])


def main():
    with tempfile.TemporaryDirectory() as td:
        which_parts(td)
        the_area(td)
        the_route(td)
        only_way(td)
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
