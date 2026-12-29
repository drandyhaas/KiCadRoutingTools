#!/usr/bin/env python3
"""A current that the analyze-power-nets skill put on record reaches the width of the net's tracks in every route step, and the
analysis names the nets that no load has been traced through yet.

  python3 tests/test_recorded_currents.py

The record was read by the autorouter's plan alone, for the nets that are supplies by name; a route.py told nothing drew the
line to a heater at a signal's width although 9 A stood on record. And the heater hangs on a plug: nothing on the board takes
its current, so the trace gave its line none, with no word said.

1. power_paths.recorded_widths: the width of each current by the one table; none under 50 mA, none for a ground that has a
   pour, none on a board without a record;
2. route.py without --power-nets routes such a net at its current's width, says so and records it, so that the finishing
   step finds it; a width given in the call wins, and a net without a current keeps the run's track;
3. untraced_nets: the line behind the fuse and the one the transistor switches, until the plug is classified as what takes
   their current; get_power_net_recommendations warns with the same names;
4. on the output of a power stage the pin that drives it carries the load's current, typed as an output or not. CONTROL: on
   a signal's net the same pin carries none.
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import warnings

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'py_tools', 'tests')]
from run_utils import check, evidence                                   # noqa: E402
from synth import RoutingBoard                                          # noqa: E402
import analyze_power_paths as pa                                        # noqa: E402
import power_paths as pp                                                # noqa: E402
from kicad_parser import parse_kicad_pcb                                # noqa: E402

PY, ROUTE, fails = [sys.executable, '-X', 'utf8'], os.path.join(ROOT, 'py_router', 'route.py'), []


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def part(b, ref, x, y, pins, value='synth', size=1.0, apart=2.0):
    """a part of PINS, each (net, function, type), one above the other"""
    pads = ''.join(f'(pad "{k + 1}" smd rect (at 0 {k * apart}) (size {size} {size}) (layers "F.Cu" "F.Mask") (net {b.net(n)} "{n}")'
                   f'{f" (pinfunction {json.dumps(fn)})" if fn else ""} (pintype "{typ}"))' for k, (n, fn, typ) in enumerate(pins))
    b.items.append(f'  (footprint "synth:Part" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS"))'
                   f' (property "Value" "{value}" (at 0 -2 0) (layer "F.Fab")) {pads})')


def written(b, td, name, pro=None):
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1}}}, **(pro or {})}, f)
    return path


def parsed(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def heater():
    """24 V from a terminal over a fuse to a bed on a plug, switched to ground by a transistor; a stepping motor's driver; a line of data"""
    b = RoutingBoard(w=60, h=40)
    p = 'passive'
    part(b, 'J1', 5, 10, [('+24V', '1', p), ('GND', '2', p)])
    part(b, 'F1', 15, 10, [('+24V', '', p), ('V_HOT', '', p)])
    part(b, 'J2', 30, 10, [('V_HOT', '1', p), ('HOT_LOW', '2', p)])
    part(b, 'Q1', 40, 10, [('GATE', 'G', 'input'), ('HOT_LOW', 'D', p), ('GND', 'S', p)])
    part(b, 'U1', 50, 10, [('+24V', 'VM', 'power_in'), ('GATE', 'IO1', 'output'), ('GND', 'GND', 'power_in'), ('MOT_A', 'OUTA', 'output'), ('MOT_B', 'OUTB', 'output'),
                           ('DATA', 'TXD', 'output')])
    part(b, 'J3', 30, 25, [('MOT_A', '1', p), ('MOT_B', '2', p)])
    part(b, 'J4', 40, 25, [('DATA', '1', p), ('GND', '2', p)])
    return b


def main():
    with tempfile.TemporaryDirectory(prefix='currents_') as td:
        # 1
        on = {'kicad_routing_tools': {'net_current_ma': {'V_HOT': 9000.0, 'HOT_LOW': 9000.0, '+24V': 600.0, 'DATA': 20.0, 'GND': 9600.0}}}
        path = written(heater(), td, 'a', on)
        got = pp.recorded_widths(parsed(path), path)
        ok(got == {'V_HOT': 3.0, 'HOT_LOW': 3.0, '+24V': 1.0, 'GND': 3.0}, f'1. by the table, none under 50 mA -- {got}')
        p = parsed(path)
        name = {i: n.name for i, n in p.nets.items()}
        asked = {name[i]: w for i, w in pp.asked_widths(p, ['V_HOT', 'DATA'], [0.5, 0.25]).items()}
        ok(asked == {'V_HOT': 0.5, 'DATA': 0.25, 'HOT_LOW': 3.0, '+24V': 1.0, 'GND': 3.0}, f"1. what a step is asked, the call's word first (route.py, qfn_fanout.py) -- {asked}")
        b = heater()
        b.items.append('  (zone (net %d) (net_name "GND") (layer "B.Cu") (uuid "synth-gnd") (hatch edge 0.5) (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                       '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 59 1) (xy 59 39) (xy 1 39))))' % b.net('GND'))
        path = written(b, td, 'poured', on)
        ok('GND' not in pp.recorded_widths(parsed(path), path), '1. none for the ground once it has a pour')
        path = written(heater(), td, 'bare')
        ok(pp.recorded_widths(parsed(path), path) == {}, '1. none without a record')

        # 2
        def routed(name, *args):
            src, out = written(heater(), td, name, on), os.path.join(td, name + '_out.kicad_pcb')
            r = check(PY + [ROUTE, src, out, '--nets', 'V_HOT', 'DATA', '--track-width', '0.2', '--clearance', '0.1', *args], accept=True)
            p = parsed(evidence(out))
            w = {}
            for s in p.segments:
                w.setdefault(p.nets[s.net_id].name, set()).add(round(s.width, 3))
            with open(out[:-10] + '.kicad_pro', encoding='utf-8') as f:
                return w, json.load(f)['kicad_routing_tools'].get('power_widths'), r.stdout, out
        w, rec, said, out = routed('told nothing')
        ok(max(w['V_HOT']) > 0.9 and w['DATA'] == {0.2} and rec['V_HOT'] == 3.0 and 'at the width of the current' in said,
           f'2. no width given: the current\'s, the pads\' own near them, and on record for the finishing step -- {w}, {rec}')
        w, rec, _said, _out = routed('told', '--power-nets', 'V_HOT', '--power-nets-widths', '0.5')
        ok(max(w['V_HOT']) == 0.5 and rec['V_HOT'] == 0.5, f'2. told 0.5: 0.5 -- {w}, {rec}')

        # 3
        R = pa.ComponentRole
        with contextlib.redirect_stdout(io.StringIO()):
            comp, pcb = pa.analyze_pcb(written(heater(), td, 'b'))
        pa.classify_component(comp, 'J1', R.POWER_SOURCE, 10000)
        pa.classify_component(comp, 'Q1', R.PASS_THROUGH)

        def left():
            paths = pa.trace_power_paths(pcb, comp)
            with warnings.catch_warnings(record=True) as w:
                warnings.simplefilter('always')
                rec = pa.get_power_net_recommendations(pcb, comp, paths)
            return pp.untraced_nets(pcb, comp, paths), rec, ' '.join(str(x.message) for x in w)
        nets, rec, said = left()
        ok(set(nets) == {'V_HOT', 'HOT_LOW', 'MOT_A', 'MOT_B'} and 'V_HOT' not in rec and all(n in said for n in nets) and 'CURRENT_SINK' in said,
           f'3. no load named yet: {nets}')
        pa.classify_component(comp, 'J2', R.CURRENT_SINK, 9000, supply_nets=['V_HOT', 'HOT_LOW'])
        nets, rec, _said = left()
        ok(set(nets) == {'MOT_A', 'MOT_B'} and rec['V_HOT'] == rec['HOT_LOW'] == rec['+24V'] == 3.0, f'3. the bed on its plug: its line, the fuse and the terminal get its 9 A -- {rec}, left {nets}')
        pa.classify_component(comp, 'U1', R.POWER_SOURCE, 1500, supply_nets=['MOT_A', 'MOT_B'], input_nets=['+24V'])
        pa.classify_component(comp, 'J3', R.CURRENT_SINK, 1500, supply_nets=['MOT_A', 'MOT_B'])
        nets, rec, _said = left()
        ok(not nets and rec['MOT_A'] == rec['MOT_B'] == 1.2, f'3. the motor on its plug, through its driver -- {rec}, left {nets}')

        # 4
        path = written(heater(), td, 'c')
        idle = pp.pads_without_current(parsed(path), ['MOT_A', 'DATA'], input_file=path)
        ok('MOT_A' not in idle and list(idle.get('DATA', {})) == [('U1', '6')], f"4. the driver's pin carries the motor's current, the one that sends data none -- {idle}")
    print(f'{len(fails)} FAILED' if fails else 'PASSED')
    sys.exit(bool(fails))


if __name__ == '__main__':
    main()
