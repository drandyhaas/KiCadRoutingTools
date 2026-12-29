#!/usr/bin/env python3
"""The straight ways of a converter's current are held free for their own nets (net_keepouts.derive_converter_ways): from its
supply's capacitor to the chip, from the chip to the coil, and on to what the coil feeds.

The converter's whole current goes that way, and a patch of copper is laid there when the board is routed (switch_patches).
A signal's track or a neighbour pin's via in it left the node a tenth of a millimetre round the outside.

The buck of test_switch_patches.py, fed by a connector: the pin LX of U1 ends 1.75 mm left of its coil's pad.

1. the way: from the pin's edge to the pad's, as wide as the pin, on their face, closed to every net but LX; and one from
   the coil's other pad to the output's capacitor, as wide as that; a catch diode on the node gets one too; and, after the
   nodes, the capacitor at the converter's input: of two supply pins the one with the shorter loop from LX over it to a
   capacitor, not the chip's own regulator's nor its soft start's; where another pad stands between the two, the shortest
   way round it, 0.3 mm wide; where the capacitor stands across the way from the pin to the coil, that way is the node's and straight;
2. none: the coil on the other face, a bead in its place, another net's track right across; to a capacitor farther off;
3. a net whose straight way crosses it, routed before the node, goes round it, by the router alone and by the plan of all
   nets, and the node then has it for its own track; the run says nothing of a rule broken.

    python3 tests/test_converter_ways.py
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
from test_switch_patches import BUCK, buck, part, two                   # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(what)


def read(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def main():
    from shapely.geometry import Polygon, box
    from net_keepouts import attach, audit, derive_converter_ways, graded

    def round_it(ko, *pad):
        """is the way 0.3 mm wide, and as near PAD, a box, as the clearance of 0.2 lets it"""
        way = Polygon(ko['polygon'])
        return (0.19 < way.distance(box(*pad)) < 0.21 and not way.buffer(-0.145).is_empty and way.buffer(-0.18).is_empty
                and way.area / 0.3 < 4)
    with tempfile.TemporaryDirectory(prefix='converter_way_') as td:
        feed = part('J2', 'Connector:synth', 'synth', 3, 4, [('1', 'VIN', '', 0, 0, 1, 1)])

        def put(name, more='', **kw):
            path = os.path.join(td, name + '.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(buck(more=feed + more, **kw))
            return path

        def ways(name, **kw):
            pcb = read(put(name, **kw))
            return pcb, derive_converter_ways(pcb, 0.2)
        pcb, got = ways('plain')
        ring = lambda ko: sorted((round(x, 2), round(y, 2)) for x, y in ko['polygon'])     # noqa: E731
        ok('1. from the pin to the pad, as wide as the pin; from the coil to its capacitor, as wide as that',
           [(k['name'], ring(k), k['layers']) for k in (got[0], got[2])] == [
               ('way from U1 to L1', [(12.45, 9.65), (12.45, 10.35), (14.2, 9.65), (14.2, 10.35)], {'F.Cu'}),
               ('way from L1 to C3', [(18.8, 9.6), (18.8, 10.4), (20.6, 9.6), (20.6, 10.4)], {'F.Cu'})], str(got))
        node, supply, output = names = ['way from U1 to L1', 'way from C2 to U1', 'way from L1 to C3']
        ok("1. from the supply's capacitor to its pin, round its other pad",
           got[1]['name'] == supply and round_it(got[1], 6.4, 9.6, 7.2, 10.4), str(got[1]))
        got_ = ways('pad', more=part('TP1', 'TestPoint:synth', 'TP', 13.3, 10, [('1', 'S', '', 0, 0, 0.5, 0.5)]))[1]
        ok('1. a pad in the middle of it: round that', [k['name'] for k in got_] == names
           and round_it(got_[0], 13.05, 9.75, 13.55, 10.25), str(got_))
        diode = two('D1', 'Diode_SMD:D_SMA', 'SS34', 13, 13, 'LX', 'GND', 1.2, 2.5)
        got_ = [k['name'] for k in ways('diode', more=diode)[1]]
        ok('1. and to a catch diode', got_ == ['way from D1 to L1', node, supply, output], str(got_))
        for what, net, pin, cap in (("the supply's nearest capacitor, the soft start's not", 'SS', 'SS', 'C9'),
                                    ("nor that of the chip's own regulator", 'VREG', 'VREG', 'C9'),
                                    ('of two supply pins the one with the shorter loop', 'VIN2', 'VIN2', 'C8')):
            got_ = [k['name'] for k in ways(
                'supply' + pin, pins=[('3', net, pin) if p[0] == '3' else p for p in BUCK],
                more=two('C9', 'Capacitor_SMD:C_0805', '10u', 4, 7, 'GND', 'VIN', 0.8, 1.8)
                + two('C8', 'Capacitor_SMD:C_0402', '1u', 6.1, 12, 'GND', net, 0.5, 1.0)
                + part('J3', 'Connector:synth', 'synth', 3, 16, [('1', 'VIN2', '', 0, 0, 1, 1)]))[1]]
            ok('1. ' + what, got_ == [node, f'way from {cap} to U1', output], str(got_))
        got_ = {k['name']: k for k in ways('crossed', pins=[('1', 'BST', 'BST'), ('2', 'GND', 'GND'), ('3', 'EN', 'EN'), ('4', 'VIN', 'VIN'), ('5', 'LX', 'SW')],
                                           more=two('C8', 'Capacitor_SMD:C_0402', '1u', 13.3, 12.2, 'VIN', 'GND', 0.5, 1.0))[1]}
        ok("1. the input's way across it: the node has the straight one", node in got_ and ring(got_[node]) == [(12.45, 9.65), (12.45, 10.35), (14.2, 9.65), (14.2, 10.35)],
           str({k: ring(v) for k, v in got_.items()}))
        nets = {n.name for i, n in pcb.nets.items() if i and n.name}
        ok('1. closed to every other net', [k['nets'] for k in got] == [nets - {n} for n in ('LX', 'VIN', 'VOUT')]
           and not any(k['tracks_allowed'] or k['vias_allowed'] for k in got))
        attach(pcb, [dict(k, nets=nets) for k in got])     # (the node's own track, were it another's)
        ok('1. a tap is judged by it, the finished board is not', audit(pcb, pcb.segments, pcb.vias)
           and audit(pcb, pcb.segments, pcb.vias, keepouts=graded(pcb)) is None)
        for what, left, kw in (('the coil on the other face', [supply], dict(coil_layer='B.Cu', tie=False)),
                               ('a ferrite bead', [], dict(coil=('L1', 'Inductor_SMD:L_1210', '600R@100MHz'))),
                               ("another net's track right across", [supply, output], dict(tracks=[('S', 13.3, 6, 13.3, 14, 0.1)])),
                               ('the capacitor 14 mm off', [node, supply], dict(out_cap=32))):
            got = [k['name'] for k in ways('none', **kw)[1]]
            ok(f'2. {what}: {left or "none"}', got == left, str(got))

        # a net N from above the way to below it, and one beside it (a plan is of two nets and more)
        more = ''.join(two(ref, 'Resistor_SMD:R_0402', '10k', x, y, net, to, 0.5, 1.0) for ref, x, y, net, to in (
            ('R7', 13.3, 6, 'N', 'EN'), ('R8', 13.3, 14, 'N', 'S'), ('R9', 9, 16, 'M', 'EN'), ('R10', 14, 17, 'M', 'S')))
        for plan in ('0', '1'):
            at = put(f'in{plan}', more=more, tie=False)
            for nets_ in (['N', 'M'], ['LX']):
                out = os.path.join(td, f'out{plan}{nets_[0]}.kicad_pcb')
                r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), at, out, '--nets', *nets_,
                                    '--clearance', '0.2', '--track-width', '0.2', '--via-size', '0.5', '--via-drill', '0.3', '--quick'],
                                   capture_output=True, text=True, env=dict(os.environ, KICAD_PLAN_TOGETHER=plan))
                if r.returncode or not os.path.isfile(out):
                    ok(f'3. plan {plan}: the run', False, (r.stdout + r.stderr)[-600:])
                    break
                pcb, at = read(out), out
                of = {i: n.name for i, n in pcb.nets.items()}
                inside = [s for s in pcb.segments if s.layer == 'F.Cu' and any(
                    12.45 < s.start_x + (s.end_x - s.start_x) * k / 40 < 14.2 and 9.65 < s.start_y + (s.end_y - s.start_y) * k / 40 < 10.35
                    for k in range(41))]
                who = f"{'the plan' if plan == '1' else 'the router alone'}, {' and '.join(nets_)}"
                ok(f"3. {who}: {'nothing in the way' if nets_[0] == 'N' else 'the node alone in it'}",
                   {of[s.net_id] for s in inside} == ({'LX'} if nets_ == ['LX'] else set())
                   and {n for n in nets_} <= {of[s.net_id] for s in pcb.segments},
                   f'{[(of[s.net_id], s.start_x, s.start_y, s.end_x, s.end_y) for s in inside]}')
                ok('3. no word of a broken keep-out', 'WARNING: net-filtered' not in r.stdout, r.stdout[-300:])
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
