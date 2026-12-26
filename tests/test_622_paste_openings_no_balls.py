#!/usr/bin/env python3
"""The openings for solder paste over a chip's exposed pad are no balls (route_bus.is_array).

  python3 tests/test_622_paste_openings_no_balls.py

A chip with pins on four sides has its exposed pad inside them, and many footprints draw the pad's openings for solder
paste as pads of their own: on the paste layer alone, with no copper and no net. A ball array is told by its inner
balls: they are on two nets or more, where a chip's exposed pad is on one. "No net" was counted as the second one, so
such a chip was a ball array; with eight nets to a connector it was the centre of a bus, the search of the ends had no
lattice for it, and the step ended there after its captures, nothing laid. On a chip and boards made up here:

1. a chip with pins on four sides, an exposed pad and four paste openings over it is no ball array, nor is it with
   thermal vias in the pad beside the openings;
2. the liveness of 1: the pads inside the pins do carry two different net ids, the ground's and "none", so that the
   reading before took it for an array;
3. a ball array stays one: with some of its inner balls on no net, and with paste openings of their own on its balls;
4. the plan of the buses: that chip with ten nets to a connector no track passes between the pins of has no bus, and
   a ball array in its place has one.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import route_bus as rb  # noqa: E402
import rules as _rules  # noqa: E402
from bga_fanout.grid import analyze_bga_grid  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

FAILS = []
NETS = ['GND', 'VCC'] + [f'D{i}' for i in range(10)]
CU = '"F.Cu" "F.Mask" "F.Paste"'


def check(what, ok, said=''):
    print(f'  {"ok  " if ok else "FAIL"} {what}' + (f' ({said})' if said and not ok else ''))
    if not ok:
        FAILS.append(what)


def pad(num, x, y, w, h, net=None, layers=CU, kind='smd', shape='rect', drill=None):
    return (f'(pad "{num}" {kind} {shape} (at {x:.3f} {y:.3f}) (size {w} {h})' + (f' (drill {drill})' if drill else '')
            + f' (layers {layers})' + (f' (net {NETS.index(net) + 1} "{net}")' if net else '') + ')')


def part(ref, x, y, pads):
    return (f'(footprint "made:{ref}" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 0) '
            f'(layer "F.SilkS"))\n  ' + '\n  '.join(pads) + ')')


def chip(openings=True, vias=False, side=12, pitch=0.5):
    """a chip with `side` pins on each of four sides, ten of its east side's on D0..D9, an exposed pad on the ground"""
    half, out = (side - 1) / 2 * pitch, (side - 1) / 2 * pitch + 0.7
    pads = []
    for k in range(side):
        a = -half + k * pitch
        pads += [pad(f'E{k}', out, a, 0.8, 0.25, f'D{k - 1}' if 1 <= k <= 10 else 'VCC'),
                 pad(f'W{k}', -out, a, 0.8, 0.25, 'GND'), pad(f'N{k}', a, -out, 0.25, 0.8, 'GND'),
                 pad(f'S{k}', a, out, 0.25, 0.8, 'VCC')]
    pads.append(pad('EP', 0, 0, 3.4, 3.4, 'GND', '"F.Cu" "F.Mask"'))
    if openings:
        pads += [pad('', a, b, 1.2, 1.2, None, '"F.Paste"') for a in (-0.75, 0.75) for b in (-0.75, 0.75)]
    if vias:
        # (on the pins' own lines, so that the part's pads still stand on a grid)
        pads += [pad('EP', a, b, 0.4, 0.4, 'GND', '"*.Cu"', 'thru_hole', 'circle', 0.2) 
                 for a in (-1.25, -0.25, 1.25) for b in (-1.25, -0.25, 1.25)]
    return pads


def balls(n=12, pitch=0.8, open_inside=0, openings=False):
    """an array of n x n balls, its east column's middle ten on D0..D9, inside it the ground and the supply in turn, the
    first `open_inside` of the inner balls on no net"""
    pads, left = [], open_inside
    for i in range(n):
        for j in range(n):
            x, y = (i - (n - 1) / 2) * pitch, (j - (n - 1) / 2) * pitch
            net = f'D{j - 1}' if i == n - 1 and 1 <= j <= 10 else ('GND', 'VCC')[(i + j) % 2]
            if left and 2 < i < n - 3 and 2 < j < n - 3:
                net, left = None, left - 1
            pads.append(pad(f'{chr(65 + i)}{j + 1}', x, y, 0.4, 0.4, net, '"F.Cu" "F.Mask"', shape='circle'))
            if openings:
                pads.append(pad('', x, y, 0.35, 0.35, None, '"F.Paste"', shape='circle'))
    return pads


def connector(at):
    """a connector of ten pins 0.4 apart, each 0.22 wide, on D0..D9"""
    return [pad(str(k + 1), at, (k - 4.5) * 0.4, 1.2, 0.22, f'D{k}') for k in range(10)]


def board(folder, name, *parts):
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20240108) (generator "made") (general (thickness 1.6))\n'
                '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n(net 0 "")\n'
                + '\n'.join(f'(net {i + 1} "{n}")' for i, n in enumerate(NETS))
                + '\n(gr_rect (start 0 0) (end 60 40) (stroke (width 0.1)) (layer "Edge.Cuts"))\n' + '\n'.join(parts) + ')\n')
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def inner_nets(fp):
    """the net ids of every pad past the outer two rings, paste openings with them: what the reading before counted"""
    g = analyze_bga_grid(fp)
    if g is None:
        raise SystemExit('BROKEN TEST: the made-up chip\'s pads stand on no grid, so nothing took it for an array')
    return {p.net_id for p in fp.pads if min(p.global_x - g.min_x, g.max_x - p.global_x) > 2 * g.pitch_x
            and min(p.global_y - g.min_y, g.max_y - p.global_y) > 2 * g.pitch_y}


def main():
    with tempfile.TemporaryDirectory() as td:
        for name, vias in (('openings', False), ('openings_vias', True)):
            fp = board(td, name, part('U1', 20, 20, chip(vias=vias))).footprints['U1']
            check(f'1. a chip with pins on four sides and paste openings{", thermal vias too" * vias}: no ball array',
                  not rb.is_array(fp))
            check('2. ...its inner pads carry two net ids, the ground\'s and none', inner_nets(fp) == {1, 0},
                  f'{sorted(inner_nets(fp))}')
        check('1. ...nor without the openings',
              not rb.is_array(board(td, 'plain', part('U1', 20, 20, chip(openings=False))).footprints['U1']))
        for name, kw in (('balls', {}), ('balls_open', {'open_inside': 20}), ('balls_paste', {'openings': True})):
            check(f'3. a ball array stays one: {name}', rb.is_array(board(td, name, part('U1', 20, 20, balls(**kw))).footprints['U1']))
        rules = _rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1, hole_to_hole=0.25, source='test')
        for name, pads, want in (('chip_bus', chip(), []), ('ball_bus', balls(), [('U1', 'J1', 10)])):
            with contextlib.redirect_stdout(io.StringIO()):
                plan = rb.bus_plan(board(td, name, part('U1', 20, 20, pads), part('J1', 40, 20, connector(0))), rules)
            got = [(b['src'], b['dest'], b['nets']) for b in plan['buses']]
            check(f'4. {"the chip" if not want else "a ball array in its place"} and a connector, ten nets: '
                  f'{"no bus" if not want else "a bus"}', got == want, f'{got}')
    if FAILS:
        print(f'FAIL: {len(FAILS)}')
        return 1
    print('PASS: paste openings over an exposed pad are no balls')
    return 0


if __name__ == '__main__':
    sys.exit(main())
