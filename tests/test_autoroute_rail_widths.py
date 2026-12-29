#!/usr/bin/env python3
"""autoroute asks each power net the width the board asks of it
(py_router/autoroute.py: rail_width_sources, rail_widths, rail_width).

  python3 tests/test_autoroute_rail_widths.py

Every power net used to be routed at one RAIL_WIDTH (0.3 mm) whatever the board
said: a 1.5 mm rail a route step had been asked for, a power class drawing
0.8 mm, a rail the analyze-power-nets skill traced at half an amp.

1. rail_widths: each power net at the widest width the board asks of it -- a
   recorded route-step request, its non-Default net class's track width, the
   width the skill's table gives the current it traced -- and never under
   RAIL_WIDTH; a net the board says nothing about at RAIL_WIDTH;
2. rail_width reads the plan's widths, and RAIL_WIDTH for a plan that carries
   none (one read back from an older JSON);
3. route_passes asks each power net its own width (--power-nets-widths, in the
   order of --power-nets);
4. the last widening, finish_rails, on a board another chain has routed
   (--finish), is told the supplies that no route step of that chain had a width
   for, and no other; on the run's own board, whose steps were told every one,
   it is told none. Before it the bus step's own lock comes off its lanes, so that
   it may draw them wide; a track that the board as given has locked keeps its lock;
5. wide_class_nets: a net of a class whose track is wider than the Default class's is named with that width, also where most of the
   nets are in it; none of a class as wide as Default's, less than a tenth wider or narrower, none of one pad, and none where
   Default says no width. In the plan of a board such nets
   are asked for at their class's width like the supplies, but for a differential pair's and one whose width is an
   impedance's, on record, and under --board-rules, where every class has its own, none. And no pin on such a net leaves its
   branch narrow for drawing no current (power_paths.pads_without_current).
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from kicad_parser import parse_kicad_pcb                    # noqa: E402
from list_nets import wide_class_nets                       # noqa: E402
from power_paths import pads_without_current                # noqa: E402
from power_paths import current_to_width_mm                  # noqa: E402
from protected_nets import persist_protected_nets            # noqa: E402
from test_1522_autoroute_fab_floor import OpenChain          # noqa: E402

FAILS = []
NETS = ['VMOT', 'VBAT', 'V3', 'VQ', 'VSMALL']


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def test_rail_widths(tmp):
    print("1. rail_widths")
    board = os.path.join(tmp, 'b.kicad_pcb')
    with open(board, 'w') as f:
        f.write('(kicad_pcb (version 20241229))\n')
    with open(os.path.join(tmp, 'b.kicad_pro'), 'w') as f:
        json.dump({'net_settings': {
            'classes': [{'name': 'Default', 'track_width': 0.2, 'clearance': 0.2},
                        {'name': 'Pwr', 'track_width': 0.8, 'clearance': 0.2}],
            'netclass_patterns': [{'netclass': 'Pwr', 'pattern': 'VMOT'}]},
            'kicad_routing_tools': {
                'power_widths': {'VBAT': 1.5, 'V3': 0.4, 'VSMALL': 0.2},
                'net_current_ma': {'V3': 500.0}}}, f)
    pcb = SimpleNamespace(nets={i: SimpleNamespace(net_id=i, name=n, pads=[])
                                for i, n in enumerate(NETS, 1)})
    got = AP.rail_widths(pcb, NETS, board)
    want = {'VMOT': 0.8, 'VBAT': 1.5, 'V3': max(0.4, current_to_width_mm(500.0)),
            'VQ': AP.RAIL_WIDTH, 'VSMALL': AP.RAIL_WIDTH}
    for n in NETS:
        expect(abs(got.get(n, -1) - want[n]) < 1e-9, f"{n}: {got.get(n)} mm (want {want[n]})")
    src = AP.rail_width_sources(pcb, NETS, board)
    expect('VQ' not in src, f"a net the board says nothing about has no source ({src.get('VQ')})")
    expect(any('mA traced' in why for why, _w in src.get('V3', ())),
           f"V3's traced current is a source ({src.get('V3')})")
    return got


def test_rail_width(widths):
    print("2. rail_width")
    expect(AP.rail_width({'power_widths': widths}, 'VBAT') == 1.5, "the plan's width")
    expect(AP.rail_width({}, 'VBAT') == AP.RAIL_WIDTH,
           "RAIL_WIDTH for a plan that carries no widths")


def test_route_passes(widths):
    print("3. route_passes asks each power net its own width")
    a = dict(layers=['F.Cu', 'B.Cu'], clearance=0.1, track=0.1, via=0.45, drill=0.2,
             fine_via=0.25, fine_drill=0.15, planes=[], plane_nets=[], power_nets=NETS,
             power_widths=widths, layer_costs=[1.0, 1.0], grid=0.05, congested=False,
             n_nets=10, pair_nets=[], globs={n: n for n in NETS}, parts=[])
    ch = OpenChain([0])
    ch.cur = 'start'
    AP.route_passes(ch, a, a['layers'], ['1.0'] * 2)
    args = ch.runs[0][2]
    i, j = args.index('--power-nets'), args.index('--power-nets-widths')
    names, ws = args[i + 1:i + 1 + len(NETS)], args[j + 1:j + 1 + len(NETS)]
    expect(names == NETS, f"--power-nets {names}")
    expect([float(w) for w in ws] == [widths[n] for n in NETS],
           f"--power-nets-widths {ws}, each net's own")


def test_finish_rails(tmp, widths):
    print("4. finish_rails tells the last step the supplies nobody named")
    board = os.path.join(tmp, 'b.kicad_pcb')            # (its project records VBAT, V3 and VSMALL)
    a = dict(power_nets=NETS, power_widths=widths, globs={n: n for n in NETS if n != 'VQ'}, switch_nodes=['SW'], coil_outputs=[])
    a['globs']['SW'] = 'SW'
    for finish, want in ((True, ['SW', 'VMOT']), (False, ['SW'])):
        asked = []
        ch = SimpleNamespace(cur=None, finish=finish, given=None, frame=None, unlocked=0, end_step=lambda **_kw: None,
                             run=lambda kind, args, tag, hold=False: (asked.append(args), (None, None, None))[1])
        AP.finish_rails(ch, a, board, None)
        args = asked[0]
        i, j = args.index('--power-nets'), args.index('--power-nets-widths')
        expect(args[i + 1:j] == want and [float(w) for w in args[j + 1:]] == [AP.RAIL_WIDTH, 0.8][:len(want)],
               f"{'--finish' if finish else 'the own board'}: {args[i:]}")
        expect('--clearance' not in args, "at the clearance of the project")
        AP.finish_rails(ch, dict(a, board_rules=True, clearance=0.2), board, None)
        k = asked[1].index('--clearance') if '--clearance' in asked[1] else 0
        expect(asked[1][k:k + 4] == ['--clearance', '0.2', '--escalation', 'board'], f"under --board-rules at the board's own rules: {asked[1]}")
    # (a lane of the bus step, net LANE, in two tracks: the first is the user's own and locked, the second the step's)
    def tracks(name, *its):
        path = os.path.join(tmp, name + '.kicad_pcb')
        with open(path, 'w') as f:
            f.write('(kicad_pcb (version 20241229) (generator "t") (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user)) (net 0 "") (net 1 "LANE")\n'
                    + '\n'.join(f'(segment (start {x} 1) (end {x + 5} 1) (width 0.1) (locked yes) (layer "F.Cu") (net 1) (uuid "s{x}"))' for x in its) + '\n)\n')
        with open(path[:-len('pcb')] + 'pro', 'w') as f:
            json.dump({}, f)
        return path
    given, board = tracks('given', 1), tracks('lanes', 1, 6)
    persist_protected_nets(board[:-len('pcb')] + 'pro', {'LANE': 'bus'}, verbose=False)
    seen = []
    ch = SimpleNamespace(cur=None, finish=False, given=given, frame=None, unlocked=0, end_step=lambda **_kw: None,
                         run=lambda kind, args, tag, hold=False: (seen.append({s.start_x: s.locked for s in parse_kicad_pcb(ch.cur).segments}), (None, None, None))[1])
    AP.finish_rails(ch, a, board, None)
    expect(seen == [{1.0: True, 6.0: False}] and ch.unlocked == 1, f"the step finds the lane unlocked, but for what the user locked: {seen}, {ch.unlocked}")


def test_wide_classes(tmp):
    print("5. a net of a class wider than the Default class")
    board = os.path.join(tmp, 'c.kicad_pcb')
    with open(board, 'w') as f:
        f.write('(kicad_pcb (version 20241229))\n')
    nets = {'/REL-COM': 2, '/REL-ONE': 1, '/ESD-A': 2, '/FINE-A': 2, 'SDA': 2}
    pcb = SimpleNamespace(nets={i: SimpleNamespace(net_id=i, name=n, pads=[None] * k) for i, (n, k) in enumerate(nets.items(), 1)})

    def classes(default):
        with open(os.path.join(tmp, 'c.kicad_pro'), 'w') as f:
            json.dump({'net_settings': {
                'classes': [dict({'name': 'Default', 'clearance': 0.2}, **default), {'name': 'High', 'track_width': 2.0, 'clearance': 0.2},
                            {'name': 'Esd', 'track_width': 0.5, 'clearance': 0.2}, {'name': 'Fine', 'track_width': 0.15, 'clearance': 0.1}],
                'netclass_patterns': [{'netclass': c, 'pattern': p} for c, p in (('High', '/REL*'), ('Esd', '/ESD*'), ('Fine', '/FINE*'))]}}, f)
        return wide_class_nets(pcb, board)
    got = classes({'track_width': 0.5})
    expect(got == {'/REL-COM': ('High', 2.0)}, f"wider than Default's 0.5: {got}")
    got = classes({'track_width': 0.46})
    expect(got == {'/REL-COM': ('High', 2.0)}, f"none less than a tenth wider, 0.5 for 0.46: {got}")
    got = classes({'track_width': 0.1})
    expect(got == {'/REL-COM': ('High', 2.0), '/ESD-A': ('Esd', 0.5), '/FINE-A': ('Fine', 0.15)}, f"three of four nets in such classes: {got}")
    got = classes({})
    expect(got == {}, f"nothing where Default has no width: {got}")

    def plan(name, *patterns, ohms=(), **kw):
        path = os.path.join(tmp, name + '.kicad_pcb')
        shutil.copyfile(os.path.join(ROOT, 'kicad_files', name + '.kicad_pcb'), path)
        with open(path[:-3] + 'pro', 'w') as f:
            json.dump({'net_settings': {
                'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.2}, {'name': 'Motor', 'clearance': 0.2, 'track_width': 1.0}],
                'netclass_patterns': [{'netclass': 'Motor', 'pattern': p} for p in patterns]},
                'kicad_routing_tools': {'net_impedance': {n: {'ohms': 50.0, 'differential': False} for n in ohms}}}, f)
        said = io.StringIO()
        with contextlib.redirect_stdout(said), contextlib.redirect_stderr(io.StringIO()):
            return AP.analyze(path, **kw), said.getvalue()
    motor = {f'/MOTOR_{m}_PHASE_{p}' for m in 'AB' for p in 'ABCD'}
    a, said = plan('splitflap_driver', '/MOTOR_A*', '/MOTOR_B*', '+12V')
    expect(set(a['class_nets']) == motor and all(a['power_widths'][n] == 1.0 and n in a['power_nets'] and n in a['globs'] for n in motor)
           and a['power_widths']['+12V'] == 1.0 and a['power_widths']['+3V3'] == AP.RAIL_WIDTH and 'Motor 1 mm (8)' in said,
           f"the plan asks for the class's nets at its width, the supply among them as before: {sorted(a['class_nets'])}")
    a, _said = plan('splitflap_driver', '/MOTOR_A*', ohms=['/MOTOR_A_PHASE_B'])
    expect(set(a['class_nets']) == {f'/MOTOR_A_PHASE_{p}' for p in 'ACD'} and '/MOTOR_A_PHASE_B' not in a['power_nets'],
           f"none whose width is an impedance's, on record: {sorted(a['class_nets'])}")
    a, _said = plan('splitflap_driver', '/MOTOR_A*', board_rules=True)
    expect(a['class_nets'] == {}, f"none under --board-rules: {a['class_nets']}")
    a, _said = plan('qfn_csi_underpad_diff', 'CSI_D0_?')
    expect(a['pair_nets'] and a['class_nets'] == {}, f"no pair's: {a['pair_nets']}, {a['class_nets']}")

    # (a branch to a pin that draws no current is left narrow: not in a class's net, whose width is asked of all of it)
    path = os.path.join(tmp, 'interf_u_unrouted.kicad_pcb')
    idle = {}
    for pattern in ('/NONE', '/BIT2'):
        with contextlib.redirect_stdout(io.StringIO()):
            plan('interf_u_unrouted', pattern)
            idle[pattern] = pads_without_current(parse_kicad_pcb(path), ['/BIT2', '/CS1-'], input_file=path)
    expect(set(idle['/NONE']) == {'/BIT2', '/CS1-'} and set(idle['/BIT2']) == {'/CS1-'},
           f"the whole net at its class's width, a signal's pins on it or not: {idle}")


def main():
    tmp = tempfile.mkdtemp(prefix='rail_widths_')
    try:
        widths = test_rail_widths(tmp)
        test_rail_width(widths)
        test_route_passes(widths)
        test_finish_rails(tmp, widths)
        test_wide_classes(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: test_autoroute_rail_widths")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
