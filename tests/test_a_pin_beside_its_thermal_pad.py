#!/usr/bin/env python3
"""A supply pin beside the large pad of its own part (a thermal pad) and of its own net is joined to that by a track, not
given a via of its own (py_router/plan_together.py, large_pads).

  python3 tests/test_a_pin_beside_its_thermal_pad.py

One part of five pins in a row, a quarter of a millimetre from its thermal pad: ground, a signal, ground, a signal, ground.
Ground is poured on an inner layer. The plan is the route step's own, run in this process.

1. The thermal pad with a plated hole of its own: the three pins have a track to it and no via.
2. ...and with none: it is given a via, the pins none.
3. The thermal pad of another net: each pin has a via.
4. Another net's track between the pins and the thermal pad: no pin goes round its end, they have vias.
5. A pad no larger than a pin, of the pin's net, is no such pad."""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_plan_every_net as every                                      # noqa: E402
from check_drc import point_depth_in_pad                                 # noqa: E402

check, TRACK = every.check, every.TRACK


def board(path, large='G', hole=True, side=3.0, gap=0.25, tracks=()):
    """the part in the middle of a board 20 mm square, its thermal pad of net `large`, `side` square, `gap` from the pins, with a
    `hole` or none"""
    net = {n: i + 1 for i, n in enumerate(('G', 'N', 'S1', 'S2', 'T'))}
    pad = lambda n, x, y, sx, sy, of: (f'\t\t(pad "{n}" smd rect (at {x} {y}) (size {sx} {sy}) (layers "F.Cu" "F.Mask") '    # noqa: E731
                                       f'(net {net[of]} "{of}") (uuid "{every.writer.__module__}-{n}-{x}-{y}"))')
    part = [pad(k + 1, (k - 2) * 0.65, side / 2 + gap + 0.4, 0.3, 0.8, of) for k, of in enumerate(('G', 'S1', 'G', 'S2', 'G'))] + [
        pad(9, 0, 0, side, side, large)]
    if hole:
        part.append(f'\t\t(pad "9" thru_hole circle (at 0 0) (size 0.6 0.6) (drill 0.3) (layers "*.Cu" "*.Mask") (net {net[large]} "{large}"))')
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(general (thickness 1.6))',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in net.items()]
    L += ['\t(footprint "t:U" (layer "F.Cu") (at 10 10)', '\t\t(property "Reference" "U1" (at 0 0) (layer "F.Fab"))', *part, '\t)']
    for k, (of, x, y) in enumerate((('S1', 6, 16), ('S2', 14, 16), ('G', 3, 3), ('G', 17, 3), ('T', 4, 12), ('T', 4, 14))):
        L += [f'\t(footprint "t:P" (layer "F.Cu") (at {x} {y})', f'\t\t(property "Reference" "P{k}" (at 0 0) (layer "F.Fab"))',
              pad(1, 0, 0, 0.8, 0.8, of), '\t)']
    L += [f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {TRACK}) (layer "F.Cu") (net {net[of]}))' for of, x1, y1, x2, y2 in tracks]
    L += [f'\t(zone (net {net["G"]}) (net_name "G") (layer "In1.Cu") (hatch edge 0.5) (connect_pads yes (clearance 0.15)) (min_thickness 0.2)'
          ' (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 19.5) (xy 0.5 19.5))))']
    L += [f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))'
          for a, b, c, d in ((0, 0, 20, 0), (20, 0, 20, 20), (20, 20, 0, 20), (0, 20, 0, 0))]
    with open(path, 'w') as f:
        f.write('\n'.join(L + [')']) + '\n')


def main():
    with tempfile.TemporaryDirectory() as td:
        b = os.path.join(td, 'b.kicad_pcb')

        def ways(**kw):
            """{pin: (how many vias the plan gave it, whether its copper ends on the thermal pad with all its width)}, the
            pads of G left loose with the plan laid"""
            board(b, **kw)
            pcb, got, _part, taps = every.plan(b, ['S1', 'S2'], taps=['G'])
            large = next(p for p in pcb.footprints['U1'].pads if p.pad_number == '9' and not p.drill)
            on = lambda t: any(point_depth_in_pad(x, y, large) >= TRACK / 2 - 1e-6 for s in t['new_segments']                 # noqa: E731
                               for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))
            return ({name.split('.')[-1]: (len(t['new_vias']), on(t)) for name, t in taps.items() if name.startswith('G at U1.')},
                    every.as_drawn(pcb, 'G', [*got.values(), *taps.values()]), sorted(got))
        tied, own = {k: (0, True) for k in '135'}, {k: (1, False) for k in '135'}
        got, loose, nets = ways()
        check('1. three ground pins beside their thermal pad, which has a hole: a track to it each, no via', got == tied and not loose
              and nets == ['S1', 'S2'], f'{got}, loose {loose}, planned {nets}')
        got, loose, nets = ways(hole=False)
        check('2. ...which has none: it has a via, the pins have none', {k: got.get(k) for k in '135'} == tied and got.get('9', (0,))[0] == 1
              and not loose, f'{got}, loose {loose}')
        got, loose, nets = ways(large='N')
        check('3. ...of another net: a via each', {k: (v, False) for k, (v, _on) in got.items()} == own and not loose, f'{got}, loose {loose}')
        got, loose, nets = ways(gap=0.5, tracks=[('T', 7.6, 11.75, 13.0, 11.75)])
        check('4. another net\'s track along the gap, the way round its end over 2 mm: vias', len(got) == 3 and not loose
              and sum(v for v, _on in got.values()) and not any(on for _v, on in got.values()), f'{got}, loose {loose}')
        got, loose, nets = ways(side=0.5, hole=False)
        check('5. a pad of the pin\'s size: no pin ends on it', all(k in got and not got[k][1] for k in '135') and not loose
              and sum(v for v, _on in got.values()), f'{got}, loose {loose}')
    print(f'{every.N[0] - len(every.BAD)}/{every.N[0]} checks passed')
    return 1 if every.BAD else 0


if __name__ == '__main__':
    sys.exit(main())
