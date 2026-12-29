#!/usr/bin/env python3
"""switch_patches.py: a patch on each switch node of a finished board; and which nets are switch nodes at all.

  python3 tests/test_switch_patches.py

THE NETS (placement.emc_roles.power_switch_nodes). A buck: U1 (five pads), its coil L1 to VOUT, a capacitor of VOUT to GND,
a bootstrap capacitor from the node back to U1. One thing is changed at a time.

1. taken: a pin named SW, PH or SW1LX; pins without functions; the node's `parts` are the chip and the coil, not the bootstrap;
2. a catch diode on the node is one of them;
3. pins without functions, and one sign of something else: a capacitor that leads on (a coupling), a coil of 12 nH, a coil on
   pads of an 0402, a second coil, a connector on the node, a far end no capacitor holds, a part that is no chip: none;
4. pins with names, none of them a switch node's: none, whatever else stands there;
5. a ferrite bead for the coil, by its reference or its value: none, though the pin is named SW;
6. a transistor for the chip: its drain with a diode on the node, or a half bridge: taken; alone, as a load switch is: none;
26. a pin called OUT, told by what stands round the coil: the far end comes back to the chip, or through the two resistors that set its voltage; a
   diode from ground stands on the node; both of the coil's ends are the chip's: taken, and of a chip called IC1 as well. None where a capacitor ties the node to ground, as every linear regulator's output is, a coil of
   12 nH, a second coil, a connector, a capacitor that leads on, or a pin that takes a supply.

THE PATCH. The same buck on a routed board, 40 x 30 mm, a track of 0.1 mm from the chip to the coil.

7. one patch on the pads' face, no larger than the hull of the pads, above every pour, more than a millimetre at its neck,
   told with the 0.1 mm that was there; every line of the board but the new pour is as it was;
8. without the track the patch alone joins the net (check_net_connectivity);
9. another net's track all across between the chip and the coil: no patch, the reason said, OUT is IN; a wide track there already: none;
   a pad that leaves the straight patch 0.3 mm at its neck: a straight patch;
25. another part's pad across the straight way: the patch goes round it, clear of it, as wide as a power track at least and wider than the
   track that goes round there now; where the way round is longer than the node's tracks are: none, and why;
10. the coil on the other face; a pour of the node's own; copper drawn for it; a locked track: none, each said;
11. a pad of another net open in the mask past the clearance: the patch is cut out round it;
12. a radio's coil in the converter's place: nothing.

THE COIL'S OTHER SIDE (outputs), VOUT, with a second capacitor and a load farther off.

13. one patch from the coil to both capacitors, not to the load 6 mm away, below the node's in priority, its vias counted;
    one plain hull, unless another net's pad stands in that;
14. another net's track parts the coil from the second capacitor: that pad is left out; from both: none, and why; so is
    a pad the node's own patch parts from it, one that asks for no pour, and the ball of an array, not a round pad. The line by which a chip
    senses the output, held in a `sense:` group, keeps no patch out: it goes round the line, and meets it at the line's first pad alone;
15. none where the coil's far side is ground, another switch node (a buck-boost), poured or drawn on that face, locked,
    or alone;
16. a bead behind the output takes no patch of its own.

THE INPUT, VIN, fed by a connector, with a capacitor at the chip's pin and another beside that.

24. one patch from the pin to both, below the node's in priority and above the output's, no via; another net's track across:
    none, and why; none where VIN is poured on that face, nor where nothing feeds it.
27. a converter that steps up, its coil fed from VIN: one from the diode on its node, or from its own output pin, to the capacitor there; one
    from the upper of two transistors to the capacitor at its other end; none from a pin that senses the net behind the coil, to a capacitor more than 4 mm away, nor where the diode comes from ground.

ITS VIAS (--via-size), on four layers, VOUT poured on one, ground on another; KiCad's fill is handed in, so that the
checks run without a KiCad.

17. one for each mm2 of the pads joined, up to eight, a via that stands there counted and taken in: inside the patch and the net's pour,
    off its pads, a web of the ground between two of them; the file has them, on the net, free;
18. the coil alone gets its own; none without a pour of the net elsewhere, nor on an island nothing of it stands on, nor
    without KiCad's fill: the patch is then what it was;
19. another net's track on an inner layer is kept clear of, and so is the last neck of the ground to a pad;
20. a patch keeps its room when the one before it grows by its vias.

ANOTHER NET'S POUR ON THE PATCH'S FACE, a strip of ground between two pads of it, no via at either.

23. the strip passes between the coil and its capacitor: the output's patch would part the two pads, and is left out with
    its vias, the reason said, while the node's stays; beside them it parts nothing, and both are laid.

THE CHAIN.

21. autoroute.analyze: the node is named, with a power net's width, and is NO power net of the route steps, whose search
    would lead a wide net round other pads, and so is the net behind its coil, and the one at the converter's input,
    where its name says nothing, not one the plan knows as a supply, nor ground; a board without one has none;
22. autoroute.finish_with_patches: the finishing step runs on the board with the patches, the nodes named to it as power
    nets, and ships it; where that board grades worse, it runs again on the board before them and ships that; no switch
    node, no patch step and none named.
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
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_placer'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, opened, read                   # noqa: E402

ID = lambda: f'(uuid "{uuid.uuid4()}")'                                  # noqa: E731
BUCK = [('1', 'VIN', 'VIN'), ('2', 'GND', 'GND'), ('3', 'EN', 'EN'), ('4', 'BST', 'BST'), ('5', 'LX', 'SW')]


def part(ref, lib, value, x, y, pads, layer='F.Cu'):
    """PADS: [(number, net, pin function, dx, dy, sx, sy)]"""
    back = layer == 'B.Cu'
    body = ''.join(f'\t\t(pad "{n}" smd rect (at {dx} {dy}) (size {sx} {sy}) (layers "{layer}") (net "{net}")'
                   + (f' (pinfunction "{fn}")' if fn else '') + f' {ID()})\n' for n, net, fn, dx, dy, sx, sy in pads)
    return (f'\t(footprint "{lib}" (layer "{layer}") {ID()} (at {x} {y})\n'
            f'\t\t(property "Reference" "{ref}" (at 0 -2 0) (layer "{"B" if back else "F"}.SilkS") {ID()} (effects (font (size 0.5 0.5) (thickness 0.08))))\n'
            f'\t\t(property "Value" "{value}" (at 0 2 0) (layer "{"B" if back else "F"}.Fab") {ID()} (effects (font (size 0.5 0.5) (thickness 0.08))))\n{body}\t)\n')


def two(ref, lib, value, x, y, a, b, size=1.0, gap=2.4, layer='F.Cu'):
    """a part of two pads, SIZE square, A at (x, y), B at GAP to its right"""
    return part(ref, lib, value, x, y, [('1', a, '', 0, 0, size, size), ('2', b, '', gap, 0, size, size)], layer)


def buck(pins=None, chip='U1', coil=('L1', 'Inductor_SMD:L_1210', '2.2uH'), coil_size=1.6, out_cap=True, more='', tracks='',
         zones='', coil_layer='F.Cu', width=0.1, tie=True, coil_to='VOUT'):
    """The board's text: U1 at (10, 10), LX its pin 5 at (12, 10), L1's first pad at (15, 10)"""
    pins = BUCK if pins is None else pins
    spots = {'1': (-2, -1), '2': (-2, 0), '3': (-2, 1), '4': (2, -1.2), '5': (2, 0), '6': (2, 1.2)}
    text = part(chip, 'Package_TO_SOT_SMD:synth', 'synth', 10, 10, [(n, net, fn, *spots[n], 0.9, 0.7) for n, net, fn in pins])
    ref, lib, value = coil
    text += two(ref, lib, value, 15, 10, 'LX', coil_to, coil_size, 3.0, coil_layer)
    text += two('C1', 'Capacitor_SMD:C_0402', '100n', 13.8, 7, 'BST', 'LX', 0.5, 1.0)
    text += two('C2', 'Capacitor_SMD:C_0805', '10u', 5, 10, 'VIN', 'GND', 0.8, 1.8)
    if out_cap:
        text += two('C3', 'Capacitor_SMD:C_0805', '22u', 21 if out_cap is True else 32, 10, 'VOUT', 'GND', 0.8, 1.8)
    text += (f'\t(footprint "synth:Hole" (layer "F.Cu") {ID()} (at 2 2)\n\t\t(property "Reference" "H1" (at 0 -2 0) (layer "F.SilkS") {ID()} (effects (font (size 0.5 0.5) (thickness 0.08))))\n'
             f'\t\t(pad "" np_thru_hole circle (at 0 0) (size 1 1) (drill 1) (layers "*.Cu" "*.Mask") {ID()})\n\t)\n')
    text += two('R1', 'Resistor_SMD:R_0402', '10k', 25, 20, 'S', 'EN', 0.5, 1.0) + two('J9', 'Connector:synth', 'synth', 30, 20, 'S', 'GND', 0.8, 2.0)
    seg = lambda net, x1, y1, x2, y2, w, layer='F.Cu': f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) (layer "{layer}") (net "{net}") {ID()})\n'  # noqa: E731
    text += seg('LX', 14.8, 7, 14.8, 10, 0.1, coil_layer)
    if tie:
        text += seg('LX', 12, 10, 15, 10, width)
    for t in tracks or ():
        text += seg(*t)
    layers = '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t\t(1 "F.Mask" user)\n\t\t(3 "B.Mask" user)\n\t\t(5 "F.SilkS" user)\n\t\t(7 "B.SilkS" user)\n\t\t(35 "F.Fab" user)\n\t\t(33 "B.Fab" user)\n\t)\n'
    return ('(kicad_pcb\n\t(version 20260206)\n\t(generator "synth")\n\t(generator_version "10.0")\n\t(general (thickness 1.6))\n\t(paper "A4")\n' + layers
            + '\t(setup (pad_to_mask_clearance 0))\n' + text + more
            + f'\t(gr_rect (start 0 0) (end 40 30) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts") {ID()})\n' + zones + ')\n')


def pour(net, layer, pts, priority=0):
    return (f'\t(zone (net "{net}") (layer "{layer}") {ID()} (hatch edge 0.5)' + (f' (priority {priority})' if priority else '')
            + ' (connect_pads yes (clearance 0.2)) (min_thickness 0.25) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))'
            ' (polygon (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pts) + ')))\n')


def main():
    from kicad_parser import parse_kicad_pcb
    from placement.emc_roles import power_switch_nodes
    from shapely.geometry import LineString, MultiPoint, Point, Polygon, box
    plain = [(n, net, '') for n, net, _f in BUCK]
    with tempfile.TemporaryDirectory(prefix='switch_patches_') as td:
        def nodes(name='n', **kw):
            path = os.path.join(td, f'{name}.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(buck(**kw))
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
            return {n['net']: n['parts'] for n in power_switch_nodes(pcb)}
        named = lambda fn: [(n, net, fn if n == '5' else f) for n, net, f in BUCK]            # noqa: E731
        got = {fn: nodes(pins=named(fn)) for fn in ('SW', 'PH', 'SW1LX', 'VREG_LX')}
        check('1. a pin that names itself the switching output', all(g == {'LX': ['L1', 'U1']} for g in got.values()), f'{got}')
        check('1. pins without functions', nodes(pins=plain) == {'LX': ['L1', 'U1']}, f'{nodes(pins=plain)}')
        diode = two('D1', 'Diode_SMD:D_SMA', 'SS34', 13, 14, 'LX', 'GND', 1.2, 2.5)
        check('2. the catch diode carries it too', nodes(more=diode) == {'LX': ['D1', 'L1', 'U1']}, f'{nodes(more=diode)}')
        wrong = {
            'a coupling capacitor': dict(more=two('C9', 'Capacitor_SMD:C_0402', '47p', 14, 14, 'LX', 'S', 0.5, 1.0)),
            'a coil of 12 nH': dict(coil=('L1', 'Inductor_SMD:L_0805', '12nH')),
            'a coil on 0402 pads': dict(coil_size=0.6),
            'a second coil': dict(more=two('L2', 'Inductor_SMD:L_1210', '2.2uH', 15, 14, 'LX', 'VIN', 1.6, 3.0)),
            'a connector': dict(more=two('J1', 'Connector_Coaxial:SMA', 'SMA', 14, 15, 'LX', 'GND', 1.5, 3.0)),
            'a far end nothing holds': dict(out_cap=False),
            'no chip': dict(chip='M1')}
        got = {k: nodes(pins=plain, **kw) for k, kw in wrong.items()}
        check('3. no names, and a sign of something else', not any(got.values()), f'{[k for k, g in got.items() if g]}')
        check('4. other names', nodes(pins=named('VOUT')) == {} and nodes(pins=named('RF_OUT')) == {})
        got = {(ref, v): nodes(coil=(ref, 'Inductor_SMD:L_1210', v)) for ref, v in (('FB1', '600R'), ('L1', 'BLM31PG601SN1L'), ('L1', 'IND_MPZ2012S601A'), ('L1', '600R'), ('L1', '120 Ohm @ 100MHz'),
                                                                                         ('L1', '2R2'), ('L1', '1uH 13.3mOhm'), ('L1', 'NRS5030T2R2NMGJ'), ('L1', ''))}
        check('5. a ferrite bead, by its reference or its value, not a coil', all(bool(g) == (k[1] in ('2R2', '1uH 13.3mOhm', 'NRS5030T2R2NMGJ', '')) for k, g in got.items()), f'{got}')
        fet = [('1', 'BST', 'G'), ('2', 'GND', 'S'), ('5', 'LX', 'D')]
        high = part('Q2', 'Package_TO_SOT_SMD:synth', 'synth', 10, 16, [('1', 'EN', 'G', -2, 0, 0.9, 0.7), ('2', 'LX', 'S', 2, 0, 0.9, 0.7), ('3', 'VIN', 'D', -2, 1, 0.9, 0.7)])
        got = [nodes(pins=fet, chip='Q1', more=diode), nodes(pins=fet, chip='Q1', more=high), nodes(pins=fet, chip='Q1')]
        check('6. a transistor needs what carries the current once it is off', got == [{'LX': ['D1', 'L1', 'Q1']}, {'LX': ['L1', 'Q1', 'Q2']}, {}], f'{got}')

        back = [('5', 'LX', 'OUT') if p[0] == '5' else ('3', 'VOUT', 'FB') if p[0] == '3' else p for p in BUCK]
        two_ends = [('5', 'LX', 'L1') if p[0] == '5' else p for p in BUCK] + [('6', 'LX2', 'L2')]
        got = [nodes(pins=back), nodes(pins=named('OUT'), more=diode), nodes(pins=two_ends, coil_to='LX2'), nodes(pins=named('OUT'))]
        check("26. the coil's far end comes back; a diode from ground; both ends the chip's; with none of these: no node",
              got == [{'LX': ['L1', 'U1']}, {'LX': ['D1', 'L1', 'U1']}, {'LX': ['L1', 'U1'], 'LX2': ['L1', 'U1']}, {}], f'{got}')
        sense = [('5', 'LX', 'OUT') if p[0] == '5' else ('3', 'MID', '') if p[0] == '3' else p for p in BUCK]
        upper, lower = two('R8', 'Resistor_SMD:R_0402', '450k', 18, 20, 'VOUT', 'MID', 0.5, 1.0), two('R9', 'Resistor_SMD:R_0402', '100k', 18, 22, 'MID', 'GND', 0.5, 1.0)
        got = [nodes(pins=sense, more=upper + lower), nodes(pins=sense, more=upper + lower, chip='IC1'), nodes(pins=sense, more=upper), nodes(pins=sense, more=lower)]
        check('26. the far end comes back through a divider; by one resistor alone it does not', got == [{'LX': ['L1', 'U1']}, {'LX': ['IC1', 'L1']}, {}, {}], f'{got}')
        wrong = {
            'a capacitor to ground': dict(more=two('C9', 'Capacitor_SMD:C_0402', '1u', 14, 14, 'LX', 'GND', 0.5, 1.0)),
            'a coil of 12 nH': dict(coil=('L1', 'Inductor_SMD:L_0805', '12nH')),
            'a second coil': dict(more=two('L2', 'Inductor_SMD:L_1210', '2.2uH', 15, 14, 'LX', 'VIN', 1.6, 3.0)),
            'a connector': dict(more=two('J1', 'Connector_Coaxial:SMA', 'SMA', 14, 15, 'LX', 'GND', 1.5, 3.0)),
            'a capacitor that leads on': dict(more=two('C9', 'Capacitor_SMD:C_0402', '47p', 14, 14, 'LX', 'S', 0.5, 1.0)),
            'a pin that takes a supply': dict(pins=[('5', 'LX', 'AVDD') if p[0] == '5' else p for p in back])}
        got = {k: nodes(**{'pins': back, **kw}) for k, kw in wrong.items()}
        check('26. and a sign of something else: none', not any(got.values()), f'{[(k, g) for k, g in got.items() if g]}')

        def run(name, **kw):
            a, b = os.path.join(td, f'{name}.kicad_pcb'), os.path.join(td, f'{name}_out.kicad_pcb')
            with open(a, 'w', encoding='utf-8') as f:
                f.write(buck(**kw))
            r = subprocess.run([sys.executable, tool('switch_patches.py'), a, b], capture_output=True, text=True, encoding='utf-8', errors='replace')
            check(f'{name}: the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-900:])
            with open(a, encoding='utf-8') as f, open(evidence(b, 'the board'), encoding='utf-8') as g:
                return f.read(), g.read(), read(b), json.loads(re.search(r'^JSON_SUMMARY: (.*)$', r.stdout, re.M)[1])
        ground = pour('GND', 'F.Cu', [(1, 1), (39, 1), (39, 29), (1, 29)], 3)
        was, now, pcb, said = run('patch', zones=ground)
        z = [z for z in pcb.zones if z.net_name == 'LX']
        hull = MultiPoint([(x + sx, y + sy) for x, y, a, b in ((12, 10, .45, .35), (15, 10, .8, .8)) for sx in (-a, a) for sy in (-b, b)]).convex_hull
        g = Polygon(z[0].polygon) if z else Polygon()
        told = said['patches'][0] if said['patches'] else {}
        check('7. one patch on the node, the hull of the pads, on top', len(z) == 1 and z[0].layer == 'F.Cu' and z[0].priority > 3 and g.symmetric_difference(hull).area < 0.05
              and told.get('was_mm') == 0.1 and 0.7 <= told.get('neck_mm', 0) <= 1.6, f'{g.area:.2f} of {hull.area:.2f} mm2, {told}')
        k = now.index(now[next(i for i, (p, q) in enumerate(zip(was, now)) if p != q):][:40]) if was != now else 0
        check('7. nothing else changed', len(z) == 1 and now.startswith(was.rstrip()[:-1].rstrip()) and now.count('(zone') == was.count('(zone') + 2, f'first difference at {k} of {len(was)}')
        _w, _n, pcb, said = run('no track', tie=False)
        from check_connected import run_connectivity_check
        with contextlib.redirect_stdout(io.StringIO()):
            left = [len(run_connectivity_check(os.path.join(td, f'no track{k}.kicad_pcb'), ['LX'], quiet=True)) for k in ('', '_out')]
        check('8. the patch alone joins the coil to the chip', len(said['patches']) == 1 and said['patches'][0]['was_mm'] == 0 and left == [1, 0], f'open nets {left}')
        wall = [('S', 13.4, 2, 13.4, 20, 0.2)]
        for name, kw, why in (('walled', dict(tracks=wall, tie=False), 'the other nets leave it'), ('wide already', dict(width=1.6), 'wide already'),
                              ('other face', dict(coil_layer='B.Cu', tie=False), 'different faces'), ('a pour of its own', dict(zones=pour('LX', 'F.Cu', [(11, 9), (16, 9), (16, 11), (11, 11)])), 'of its own'),
                              ('drawn copper', dict(more=f'\t(gr_poly (pts (xy 11 9) (xy 16 9) (xy 16 11) (xy 11 11)) (stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (net "LX") {ID()})\n'), 'of its own'),
                              ('locked', dict(tie=False, more=f'\t(segment (start 12 10) (end 15 10) (width 0.1) (locked yes) (layer "F.Cu") (net "LX") {ID()})\n'), 'locked')):
            was, now, pcb, said = run(name, **kw)
            check(f'{"9" if name in ("walled", "wide already") else "10"}. {name}: none, and why', sum(z.net_name == 'LX' for z in pcb.zones) == (name == 'a pour of its own')
                  and not said['patches'] and why in said['left'].get('LX', ''), f"{said['left']}")
        # (a pad of another net over most of the way: the hull keeps 0.3 mm above it)
        _w, _n, pcb, said = run('pad of 2.05', tie=False, more=part('U6', 'synth:P', 'synth', 13.3, 10.9, [('1', 'S', '', 0, 0, 0.3, 2.05)]))
        check('9. as wide as a power track: a patch', [p['neck_mm'] for p in said['patches']] == [0.3], f'{said}')
        # (3 mm of another net's pad all across it, and the node's track round that, 7.4 mm; without the track there are the 3 mm to the bootstrap capacitor)
        across = part('U6', 'synth:P', 'synth', 13.3, 10, [('1', 'S', '', 0, 0, 0.5, 3.0)])
        way = [('LX', 12, 10, 12, 12.2, 0.1), ('LX', 12, 12.2, 15, 12.2, 0.1), ('LX', 15, 12.2, 15, 10, 0.1)]
        _w, _n, pcb, said = run('round a pad', tie=False, tracks=way, more=across)
        z = [z for z in pcb.zones if z.net_name == 'LX']
        left = Polygon(z[0].polygon).difference(box(13.05, 8.5, 13.55, 11.5).buffer(0.2)) if z else Polygon()
        pin, coil = box(11.55, 9.65, 12.45, 10.35), box(14.2, 9.2, 15.8, 10.8)
        check('25. round the pad of another part, clear of it, wider than the track there', len(z) == 1 and z[0].layer == 'F.Cu' and said['patches'][0]['was_mm'] == 0.1
              and said['patches'][0]['neck_mm'] >= 0.3 and any(p.intersects(pin) and p.intersects(coil) for p in getattr(left, 'geoms', [left])), f'{said}')
        check('25. and nothing of it past the pads it joins', bool(z) and Polygon(z[0].polygon).bounds[0] > 11 and Polygon(z[0].polygon).bounds[2] < 16.4, f'{Polygon(z[0].polygon).bounds if z else None}')
        _w, _n, pcb, said = run('too far round', tie=False, more=across)
        check('25. no longer than the tracks there: none, and why', not said['patches'] and 'the other nets leave it 0 mm' in said['left'].get('LX', ''), f'{said}')
        near, z = part('U5', 'synth:P', 'synth', 13.6, 11.3, [('1', 'S', '', 0, 0, 0.5, 0.5)]), {}
        for name, more in (('shut', near), ('open', opened(near, 'U5', 0.6))):
            _w, _n, pcb, said = run(name, more=more)
            z[name] = [(Polygon(z.polygon, z.holes).distance(box(13.35, 11.05, 13.85, 11.55)), said['patches'][0]['neck_mm']) for z in pcb.zones if z.net_name == 'LX']
        check('11. out of the opening of the pad beside it', len(z['shut']) == len(z['open']) == 1 and z['shut'][0][0] < 0.4 and 0.6 <= z['open'][0][0] < 0.63
              and z['open'][0][1] < z['shut'][0][1], f'mm to the pad, neck: {z}')
        was, now, pcb, said = run('radio', pins=plain, coil=('L1', 'Inductor_SMD:L_0805', '12nH'))
        check("12. a radio's coil: nothing", was == now and said == {'patches': [], 'inputs': [], 'outputs': [], 'left': {}}, f'{said}')
        cap2, load = two('C4', 'Capacitor_SMD:C_0805', '22u', 21, 12.4, 'VOUT', 'GND', 0.8, 1.8), two('R7', 'Resistor_SMD:R_0805', '1', 26.5, 8, 'VOUT', 'S', 0.8, 1.8)
        via = f'\t(via (at 21 10) (size 0.5) (drill 0.25) (layers "F.Cu" "B.Cu") (net "VOUT") {ID()})\n'
        out = lambda pcb: [z for z in pcb.zones if z.net_name == 'VOUT']                       # noqa: E731
        _w, _n, pcb, said = run('output', more=cap2 + load + via)
        z, told = out(pcb), (said['outputs'] or [{}])[0]
        g = Polygon(z[0].polygon) if z else Polygon()
        check('13. from the coil to both capacitors', len(z) == 1 and z[0].priority < next(q.priority for q in pcb.zones if q.net_name == 'LX') and told.get('pads') == told.get('of') == 3
              and told.get('vias') == 1 and all(g.covers(Point(x, y)) for x, y in ((18, 10), (21, 10), (21, 12.4))) and g.distance(Point(26.5, 8)) > 3, f'{told}')
        inner = part('J5', 'synth:P', 'synth', 19.7, 11.7, [('1', 'S', '', 0, 0, 0.3, 0.3)])
        _w, _n, pcb, said = run('another pad in it', more=cap2 + load + inner)
        h = Polygon(out(pcb)[0].polygon) if out(pcb) else Polygon()
        check("13. one plain hull, unless another net's pad stands in that", g.area > 0.999 * g.convex_hull.area > 0 and g.covers(Point(19.7, 11.7)) and not h.covers(Point(19.7, 11.7))
              and said['outputs'][0]['pads'] == 3 and h.area < g.area, f'{g.area:.2f} {h.area:.2f}')
        # (a chip senses the output at the first capacitor by a line of its own, held in a `sense:` group, that leaves the pad at its corner towards the coil)
        its = [str(uuid.uuid4()) for _ in range(2)]
        line = ''.join(f'\t(segment (start 21 {a}) (end {x} {b}) (width 0.15) (layer "F.Cu") (net "VOUT") (uuid "{u}"))\n' for (a, x, b), u in zip(((10, 20.4, 9.4), (9.4, 20.4, 5)), its)).replace('(start 21 9.4)', '(start 20.4 9.4)')
        line += f'\t(group "sense:C3.1" {ID()} (members "{its[0]}" "{its[1]}"))\n' + part('U9', 'Package_TO_SOT_SMD:synth', 'synth', 20.4, 5, [('1', 'VOUT', 'VOS', 0, 0, 0.5, 0.5)])
        _w, _n, pcb, said = run('sensed', more=line)
        z, told, b = out(pcb), (said['outputs'] or [{}])[0], pcb.sense_branches[0]
        g = Polygon(z[0].polygon, z[0].holes) if z else Polygon()
        check('14. an output that a chip senses by a line of its own gets its patch, which goes round the line', len(z) == 1 and told['pads'] == 2 and b.reason is None and g.covers(Point(21, 10))
              and g.difference(box(20.6, 9.6, 21.4, 10.4).buffer(1e-3)).distance(LineString([(21, 10), (20.4, 9.4), (20.4, 5)]).buffer(0.075)) > 0.19, f"{told}, {said['left']}, {b.reason}")
        _w, _n, pcb, said = run('parted', more=cap2 + load, tracks=[('S', 19.5, 11.2, 23, 11.2, 0.2)])
        z, told = out(pcb), (said['outputs'] or [{}])[0]
        check('14. a pad behind another net is left out', len(z) == 1 and told['pads'] == 2 and told['of'] == 3 and Polygon(z[0].polygon).distance(Point(21, 12.4)) > 0.4, f'{told}')
        _w, _n, pcb, said = run('parted from both', more=cap2 + load, tracks=[('S', 19.7, 5, 19.7, 16, 0.2)])
        check('14. from both: none, and why', not out(pcb) and 'part the coil' in said['left'].get('VOUT at L1', ''), f"{said['left']}")
        dots = lambda *a: part(*a).replace('smd rect', 'smd circle')                           # noqa: E731
        test_pad = dots('TP1', 'synth:TP', 'synth', 20, 7.8, [('1', 'VOUT', '', 0, 0, 0.8, 0.8)])
        balls = dots('U7', 'synth:BGA', 'synth', 22.5, 14, [(str(i), 'S' if i else 'VOUT', '', 0.5 * (i % 8), 0.5 * (i // 8), 0.25, 0.25) for i in range(64)])
        # (three pads round the node, whose patch parts the last from the other two)
        round_it = part('J7', 'synth:P', 'synth', 13.4, 10, [('1', 'VOUT', '', 2.4, 2.2, 0.6, 0.6), ('2', 'VOUT', '', 0, 1.2, 0.5, 0.5), ('3', 'VOUT', '', 0, -1.2, 0.5, 0.5)])
        got = {}
        for name, kw in (('a round pad', dict(more=cap2 + test_pad)), ('a ball', dict(more=cap2 + balls)), ('a pad that asks for no pour', dict(more=cap2.replace('(net "VOUT")', '(net "VOUT") (zone_connect 0)'))),
                         ('a pad behind the node', dict(more=round_it, tie=False))):
            _w, _n, pcb, said = run(name, **kw)
            got[name] = [(o['pads'], o['of']) for o in said['outputs']]
        check('14. a round pad is joined; no ball of an array, no pad that asks for no pour, none behind the node\'s own patch', got == {
            'a round pad': [(4, 4)], 'a ball': [(3, 3)], 'a pad that asks for no pour': [(2, 2)], 'a pad behind the node': [(4, 5)]}, f'{got}')
        boost = [('1', 'VOUT', 'SW2'), ('2', 'GND', 'GND'), ('3', 'EN', 'EN'), ('4', 'BST', 'BST'), ('5', 'LX', 'SW1')]
        none = {}
        for name, kw in (('ground', dict(coil_to='GND', more=two('C4', 'Capacitor_SMD:C_0805', '22u', 20.4, 12.2, 'GND', 'S', 0.8, 1.8))), ('a node at either end', dict(pins=boost)), ('poured there', dict(zones=pour('VOUT', 'F.Cu', [(17, 9), (22, 9), (22, 11), (17, 11)]))),
                         ('drawn there', dict(more=f'\t(gr_poly (pts (xy 17 9) (xy 22 9) (xy 22 11) (xy 17 11)) (stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (net "VOUT") {ID()})\n')),
                         ('locked', dict(more=f'\t(segment (start 18 10) (end 21 10) (width 0.1) (locked yes) (layer "F.Cu") (net "VOUT") {ID()})\n')), ('alone', dict(out_cap='far'))):
            _w, _n, pcb, said = run(f'output {name}', **kw)
            none[name] = (len(out(pcb)) - (name == 'poured there'), len(said['outputs']), len(said['patches']) > 0 or name == 'a node at either end', [n for n in said['left'] if ' at ' in n])
        check('15. where there is nothing to join, none', all(v[:2] == (0, 0) and v[2] and not v[3] for v in none.values()), f'{none}')
        bead = two('FB1', 'Inductor_SMD:L_0805', '600R', 24.6, 10, 'VOUT', 'VF', 0.8, 2.0) + two('C8', 'Capacitor_SMD:C_0805', '10u', 28.2, 10, 'VF', 'GND', 0.8, 1.8)
        _w, _n, pcb, said = run('bead', more=bead)
        check('16. none behind a bead', len(out(pcb)) == 1 and not any(z.net_name == 'VF' for z in pcb.zones), f"{said['outputs']}")
        cap9 = two('C9', 'Capacitor_SMD:C_0805', '10u', 4, 8.6, 'GND', 'VIN', 0.8, 1.8)
        feed, got = part('J2', 'Connector:synth', 'synth', 3, 4, [('1', 'VIN', '', 0, 0, 1, 1)]), {}
        for name, kw in (('at the pin', dict(more=cap9 + feed)), ('a track across', dict(more=cap9 + feed, tracks=[('S', 7.1, 5, 7.1, 16, 0.2)])),
                         ('poured', dict(more=cap9 + feed, zones=pour('VIN', 'F.Cu', [(3, 8), (9, 8), (9, 9.4), (3, 9.4)]))), ('not fed', dict(more=cap9))):
            _w, _n, pcb, said = run(f'input {name}', **kw)
            z = {z.net_name: z for z in pcb.zones}
            got[name] = [(o['chip'], o['pads'], o['of'], sorted(o)) for o in said['inputs']], said['left'].get('VIN at U1'), 'VIN' in z
            if name == 'at the pin' and 'VIN' in z:
                g = Polygon(z['VIN'].polygon, z['VIN'].holes)
                check('24. from the pin to its capacitor and the one beside it', got[name][0] == [('U1', 3, 3, ['chip', 'layer', 'mm2', 'net', 'of', 'pads'])] and all(
                    g.covers(Point(*at)) for at in ((8, 9), (5.8, 8.6), (5, 10))) and z['LX'].priority > z['VIN'].priority > z['VOUT'].priority and g.distance(box(6.4, 9.6, 7.2, 10.4)) > 0.1, f'{got[name]}')
        check('24. none behind another net\'s track, nor where it is poured, nor of a net nothing feeds', got['a track across'][:2] == ([], 'the other nets part the chip from every other pad')
              and not got['a track across'][2] and got['poured'] == ([], None, True) and got['not fed'][0] == [] and not got['not fed'][2], f'{got}')
        # (a boost: the coil comes from VIN, and the diode, or the chip's own pin, gives on to VOUT)
        diode_out, cap6 = two('D1', 'Diode_SMD:D_SOD-123', 'SS14', 13, 13.5, 'LX', 'VOUT', 1.0, 3.0), lambda x, y: two('C6', 'Capacitor_SMD:C_0805', '10u', x, y, 'VOUT', 'GND', 0.8, 1.8)  # noqa: E731
        own, got = [*BUCK, ('6', 'VOUT', 'VOUT')], {}
        for name, kw in (('by a diode', dict(coil_to='VIN', more=diode_out + cap6(18.2, 13.5))), ("by the chip's pin", dict(coil_to='VIN', pins=own, more=cap6(12, 13.2))),
                         ('a buck that senses there', dict(pins=own, more=cap6(12, 13.2))), ('no capacitor within 4 mm', dict(coil_to='VIN', more=diode_out + cap6(21.2, 13.5))),
                         ('a diode from ground', dict(coil_to='VIN', more=diode_out.replace('"VOUT"', '"GND"') + cap6(18.2, 13.5)))):
            _w, _n, pcb, said = run(f'steps up {name}', out_cap=False, **kw)
            z = {z.net_name: z for z in pcb.zones}
            got[name] = [(o['net'], o['chip'], o['pads'], o['of']) for o in said['inputs'] if o['net'] != 'VIN'], 'VOUT' in z and Polygon(z['VOUT'].polygon).area > 1.5
        check('27. a converter that steps up gives its pulses to the capacitor at its output: that way gets the patch', got["by a diode"] == ([('VOUT', 'D1', 2, 2)], True)
              and got["by the chip's pin"] == ([('VOUT', 'U1', 2, 2)], True), f'{got}')
        check('27. none where the current is smooth: behind the coil, too far off, from ground', [got[k][0] for k in list(got)[2:]] == [[], [], []], f'{got}')
        _w, _n, pcb, said = run('two transistors', pins=fet, chip='Q1', more=high + two('C7', 'Capacitor_SMD:C_0805', '10u', 8, 18.6, 'VIN', 'GND', 0.8, 1.8))
        check('27. the upper of two transistors takes them from the capacitor at the input', [(o['net'], o['chip'], o['pads']) for o in said['inputs']] == [('VIN', 'Q2', 2)], f'{said}')
        import pour_guard
        import switch_patches as SP
        sheet, real = [(0.5, 0.5), (39.5, 0.5), (39.5, 29.5), (0.5, 29.5)], pour_guard.fill_islands
        far = [(16.5, 5), (24, 5), (24, 15), (16.5, 15)]
        cap4 = cap2.replace('"C4"', '"C5"').replace('(at 21 12.4)', '(at 21 7.6)')

        def field(name, islands, source='kicad_refill', size=(0.45, 0.2), **kw):
            """main() on the four-layer board with VOUT poured as ISLANDS on In2.Cu and ground on In1.Cu"""
            a, b = os.path.join(td, f'{name}.kicad_pcb'), os.path.join(td, f'{name}_out.kicad_pcb')
            planes = {('GND', 'In1.Cu'): kw.pop('ground', [sheet]), ('VOUT', 'In2.Cu'): islands}
            kw['zones'] = kw.get('zones', '') + ''.join(pour(n, l, p) for (n, l), ps in planes.items() for p in ps)
            with open(a, 'w', encoding='utf-8') as f:
                f.write(buck(**kw).replace('\t\t(2 "B.Cu" signal)\n', '\t\t(4 "In1.Cu" signal)\n\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)\n'))
            pour_guard.fill_islands = lambda pcb, wanted: ({k: planes.get(k, []) for k in wanted}, source, '')
            argv, out = sys.argv, io.StringIO()
            sys.argv = ['switch_patches.py', a, b] + (['--via-size', str(size[0]), '--via-drill', str(size[1])] if size else [])
            try:
                with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
                    SP.main()
            finally:
                sys.argv, pour_guard.fill_islands = argv, real
            pcb, said = read(evidence(b, 'the board')), json.loads(re.search(r'^JSON_SUMMARY: (.*)$', out.getvalue(), re.M)[1])
            vout = next(i for i, n in pcb.nets.items() if n.name == 'VOUT')
            return pcb, said, [v for v in pcb.vias if v.net_id == vout and v.free], next((Polygon(z.polygon) for z in pcb.zones if z.net_name == 'VOUT' and z.layer == 'F.Cu'), None)
        pads = [box(x - w, y - w, x + w, y + w) for x, y, w in ((18, 10, 0.8), (21, 10, 0.4), (21, 12.4, 0.4), (21, 7.6, 0.4))]
        pcb, said, new, g = field('field', [far], more=cap2 + cap4 + via.replace('(at 21 10)', '(at 21.75 10)'))
        o, at = (said['outputs'] or [{}])[0], [Point(v.x, v.y) for v in new]
        check('17. one for each mm2 of the pads', (o.get('pads'), o.get('vias'), o.get('laid'), len(new)) == (4, 1, 3, 3) and all(v.size == 0.45 and v.drill == 0.2 for v in new), f'{o} {len(new)}')
        check('17. in the patch and the pour, off the pads, a web between them', g is not None and g.covers(Point(21.75, 10).buffer(0.25)) and all(
            g.covers(q.buffer(0.22)) and Polygon(far).covers(q.buffer(0.22)) and min(q.distance(z) for z in pads) > 0.225 + 0.1 - 1e-3 for q in at)
            and all(a.distance(b) > 0.45 + 2 * 0.2 + 0.25 - 1e-3 for i, a in enumerate(at + [Point(21.75, 10)]) for b in at[:i]), f'{[(q.x, q.y) for q in at]}')
        check('17. at the pad with the most of its copper to a via, the coil\'s', all(min(pads, key=q.distance) is pads[0] for q in at) and len(at) == 3)
        large = part('C6', 'Capacitor_SMD:CP_Elec', '470u', 24, 10, [('1', 'VOUT', '', 0, 0, 4, 4), ('2', 'GND', '', 6, 0, 4, 4)])
        _p, said, new, _g = field('large', [[(16.5, 5), (28, 5), (28, 15), (16.5, 15)]], more=large + via.replace('(at 21 10)', '(at 27.5 14.5)'))
        check('17. large pads get no more than eight', [(o['pads'], o['laid']) for o in said['outputs']] == [(3, 8)] and len(new) == 8, f"{said['outputs']}")
        _p, said, new, _g = field('parted via', [far], more=via.replace('(at 21 10)', '(at 21 8.3)'), tracks=[('S', 17, 8.95, 25, 8.95, 0.1)])
        check('17. a via behind another net\'s track is none of the patch\'s', [(o['vias'], o['laid']) for o in said['outputs']] == [(0, 3)] and all(v.y > 9.2 for v in new), f"{said['outputs']}")
        stands, got = via.replace('(at 21 10)', '(at 23.5 14.5)'), {}
        for name, kw in (('alone', dict(islands=[far], out_cap='far')), ('not poured', dict(islands=[], more=cap2)), ('an island of nothing', dict(islands=[far], more=cap2)),
                         ('no KiCad', dict(islands=[far], source='zone_outlines', more=cap2)), ('not asked', dict(islands=[far], size=None, more=cap2))):
            pcb, said, new, g = field(name, more=kw.pop('more', '') + (stands if name != 'an island of nothing' else ''), **kw)
            got[name] = (len(new), len(said['outputs']), sum(o['laid'] for o in said['outputs']))
        check('18. the coil alone gets its own, and none where they lead nowhere', got == {'alone': (3, 1, 3), 'not poured': (0, 1, 0), 'an island of nothing': (0, 1, 0), 'no KiCad': (0, 1, 0), 'not asked': (0, 1, 0)}, f'{got}')
        # (free, the first site is right of the capacitor; the ground's one neck to a pad of its own passes there)
        pcb, said, new, g = field('free', [far], more=stands)
        first = Point(new[0].x, new[0].y) if new else Point(0, 0)
        lane = f'\t(segment (start {first.x} 2) (end {first.x} 28) (width 0.1) (layer "In1.Cu") (net "S") {ID()})\n'
        _p, _s, beside, _g = field('lane', [far], more=stands + lane)
        neck_at = [[(0.5, 0.5), (39.5, 0.5), (39.5, first.y - 2), (first.x + 0.3, first.y - 2), (first.x + 0.3, first.y + 2), (39.5, first.y + 2), (39.5, 29.5), (0.5, 29.5), (0.5, first.y + 2),
                    (first.x - 0.3, first.y + 2), (first.x - 0.3, first.y - 2), (0.5, first.y - 2)]]
        ties = ''.join(dots(f'J{k}', 'synth:P', 'synth', 30, y, [('1', 'GND', '', 0, 0, 1, 1)]).replace('smd circle', 'thru_hole circle').replace('(layers "F.Cu")', '(drill 0.5) (layers "*.Cu")')
                       for k, y in ((3, first.y - 4), (4, first.y + 4)))
        _p, _s, whole, _g = field('neck', [far], ground=neck_at, more=stands + ties)
        check('19. clear of a track on an inner layer, and of the ground\'s last neck to a pad', len(new) == len(beside) == len(whole) == 3 and all(abs(v.x - first.x) >= 0.225 + 0.05 + 0.1 - 1e-3 for v in beside)
              and all(abs(v.x - first.x) > 0.3 or abs(v.y - first.y) > 2 for v in whole), f'{[(v.x, v.y) for v in new]} {[(v.x, v.y) for v in beside]} {[(v.x, v.y) for v in whole]}')
        # (a second converter, its patch right below the only place of the first one's vias)
        caps = (two('C4', 'Capacitor_SMD:C_0805', '22u', 19.7, 12.6, 'VOUT', 'GND', 0.8, 1.8) + two('C5', 'Capacitor_SMD:C_0805', '22u', 19.7, 15, 'VOUT', 'GND', 0.8, 1.8)
                + via.replace('(at 21 10)', '(at 29 16)'))
        second = (part('U2', 'Package_TO_SOT_SMD:synth', 'synth', 10, 16.5, [(n, net + '2' * (net in ('BST', 'LX')), fn, dx, dy, 0.9, 0.7) for (n, net, fn), (dx, dy) in zip(BUCK, ((-2, -1), (-2, 0), (-2, 1), (2, -1.2), (2, 0)))])
                  + two('L2', 'Inductor_SMD:L_1210', '2.2uH', 15, 16.5, 'LX2', 'VOUT2', 2.2, 3.0) + two('C7', 'Capacitor_SMD:C_0805', '22u', 21, 16.5, 'VOUT2', 'GND', 0.8, 1.8))
        there, rows = [], []
        for more, size in ((caps, (0.45, 0.2)), (caps + second, (0.45, 0.2)), (caps + second, None)):
            pcb, said, new, g = field(f'second {len(rows)}', [[(18.9, 15.55), (30, 15.55), (30, 16.4), (18.9, 16.4)]], more=more, size=size)
            there.append(next((sorted(z.polygon) for z in pcb.zones if z.net_name == 'VOUT2'), None))
            rows.append([(o['net'], o['pads'], o['laid'] > 0) for o in said['outputs']])
        check('20. the next patch keeps its room', rows == [[('VOUT', 4, True)], [('VOUT', 4, False), ('VOUT2', 2, False)], [('VOUT', 4, False), ('VOUT2', 2, False)]]
              and there[1] == there[2] is not None, f'{rows} {there[1:]}')
        got = {}
        for x in (19.7, 25.0):
            strip = pour('GND', 'F.Cu', [(x - 0.7, 4), (x + 0.7, 4), (x + 0.7, 16), (x - 0.7, 16)])
            ends = ''.join(part(f'J{k}', 'synth:P', 'synth', x, y, [('1', 'GND', '', 0, 0, 0.6, 0.6)]) for k, y in ((7, 4.6), (8, 15.4)))
            pcb, said, new, g = field(f'strip at {x}', [far], more=ends + stands, zones=strip)
            got[x] = (g is not None, len(new) > 0, [p['net'] for p in said['patches']], [o['net'] for o in said['outputs']], said['left'])
        check("23. a patch that parts another net's pour on its face is left out, by itself, with its vias", got[25.0] == (True, True, ['LX'], ['VOUT'], {})
              and got[19.7][:4] == (False, False, ['LX'], []) and got[19.7][4] == {'VOUT at L1': 'a patch would part a pad of GND from its pour'}, f'{got}')
        import autoroute as AP
        seen = {}
        for name, kw in (('node', {}), ('none', dict(pins=plain, coil=('L1', 'Inductor_SMD:L_0805', '12nH'))), ('filter', dict(coil_to='N7', more=two('C4', 'Capacitor_SMD:C_0805', '22u', 21, 12.4, 'N7', 'GND', 0.8, 1.8))),
                         ('ground', dict(coil_to='GND')), ('supply', dict(coil_to='+3V3', more=(cap2 + cap4).replace('"VOUT"', '"+3V3"'))),
                         ('input', dict(pins=[('1', 'N8', 'VIN') if p[0] == '1' else p for p in BUCK], more=cap9.replace('"VIN"', '"N8"') + two('FB2', 'Inductor_SMD:L_0805', '600R', 2, 5, 'VIN', 'N8', 0.8, 2.0)))):
            path = os.path.join(td, f'plan {name}.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(buck(**kw))
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                seen[name] = AP.analyze(path)
        a, b = seen['node'], seen['none']
        got = {k: v['coil_outputs'] for k, v in seen.items()}
        n7 = seen['filter']
        check('21. the net behind the coil, and at the input, where the plan does not know it', got == {
                  'node': ['VOUT'], 'none': [], 'filter': ['N7'], 'ground': [], 'supply': [], 'input': ['VOUT']}
              # (the input behind a bead is a supply by the 10 uF on it, small_supplies)
              and 'N8' in seen['input']['power_nets']
              and AP.switch_node_nets(read(os.path.join(td, 'plan ground.kicad_pcb'))) == (['LX'], []) and '+3V3' in seen['supply']['power_nets'] and 'N7' not in n7['power_nets'] and n7['power_widths']['N7'] == AP.RAIL_WIDTH and n7['globs']['N7'] == AP._glob('N7'), f"{got} {a['power_nets']}")
        check('21. named in the plan, no power net of its route steps', a['switch_nodes'] == ['LX'] and 'LX' not in a['power_nets'] and a['power_widths']['LX'] == AP.RAIL_WIDTH
              and a['globs']['LX'] == AP._glob('LX') and b['switch_nodes'] == [], f"{a['switch_nodes']} {a['power_nets']} {a['power_widths']} {b['switch_nodes']}")
    was, behind = {'open': 1, 'drc': 0}, [{'net': 'VOUT', 'coil': 'L1', 'layer': 'F.Cu', 'mm2': 6.5, 'pads': 3, 'of': 4, 'vias': 1, 'laid': 2}]
    for why, plan, laid, grades, ship, tools in (
            ('as good', ['LX'], [{'net': 'LX', 'layer': 'F.Cu', 'mm2': 6.5, 'neck_mm': 1.2, 'was_mm': 0.3}], {'done on patched': was, 'done on old': was}, 'done on patched', ['switch_patches', 'route']),
            ('worse', ['LX'], [{'net': 'LX', 'layer': 'F.Cu', 'mm2': 6.5, 'neck_mm': 1.2, 'was_mm': 0.3}], {'done on patched': {'open': 1, 'drc': 1}, 'done on old': was}, 'done on old', ['switch_patches', 'route', 'route']),
            ('only behind the coil', ['LX'], None, {'done on patched': was, 'done on old': was}, 'done on patched', ['switch_patches', 'route']),
            ('no room for one', ['LX'], [], {'done on old': was}, 'done on old', ['switch_patches', 'route']),
            ('no switch node', [], None, {'done on old': was}, 'done on old', ['route'])):
        asked, told = [], []

        def step(kind, args, tag, hold=False, parent=None):
            asked.append(kind)
            told.append(args)
            return ('patched', {'patches': laid or [], 'outputs': [] if laid is not None else behind, 'left': {}}, None) if kind == 'switch_patches' else (f'done on {ch.cur}', None, None)
        ch = SimpleNamespace(cur=None, finish=False, given=None, frame=None, unlocked=0, run=step, grade=lambda b, before=None: grades[b], end_step=lambda **kw: None, decide=lambda *x, **kw: None, started=set())
        with contextlib.redirect_stdout(io.StringIO()):
            got = AP.finish_with_patches(ch, {'switch_nodes': plan, 'coil_outputs': ['N7'] if plan else [], 'globs': {'LX': 'LX', 'N7': 'N7'}, 'power_widths': {'LX': 0.4}, 'via': 0.45, 'drill': 0.2}, 'old', was)
        check(f'22. {why}: {ship} ships', got == (ship, was) and asked == tools and all(t[-4:] == ['--via-size', '0.45', '--via-drill', '0.2'] for k, t in zip(asked, told) if k == 'switch_patches') and all(
            t[2:] == ['--rails-only'] + (['--power-nets', 'LX', 'N7', '--power-nets-widths', '0.4', f'{AP.RAIL_WIDTH:g}'] if plan else []) for k, t in zip(asked, told) if k == 'route'), f'{got} {asked} {told[-1]}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
