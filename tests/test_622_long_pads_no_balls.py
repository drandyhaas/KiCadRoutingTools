#!/usr/bin/env python3
"""A pad half as long again as wide is a pin and no ball (route_bus.is_array).

  python3 tests/test_622_long_pads_no_balls.py

A ball array is told by the pads past its outer two rings, on two nets or more. A chip with pins on four sides that is
turned by 45 degrees has its pins on a slanted grid of many rows and columns, nearly all of them past those rings and
on nets of their own: it was a ball array, and the centre of a bus where it shares eight nets with a connector. Balls
are about as long as wide. On parts made up here:

1. a chip with pins on four sides turned by 45 degrees is no ball array, with an exposed pad, without one, and with two
   exposed pads on two nets; it is none unturned either;
2. the liveness of 1: most pads past the outer two rings of the turned chip's grid are its pins, on many nets;
3. an array stays one with a rim of long lands round its square ones (a module), and with a few long lands inside: most
   of the inner pads decide and no single one;
4. the plan of the buses: the turned chip with ten nets to a connector has no bus, a ball array in its place has one.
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


def check(what, ok, said=''):
    print(f'  {"ok  " if ok else "FAIL"} {what}' + (f' ({said})' if said and not ok else ''))
    if not ok:
        FAILS.append(what)


def pad(num, x, y, w, h, net, turn=0, shape='rect'):
    return (f'(pad "{num}" smd {shape} (at {x:.4f} {y:.4f} {turn}) (size {w} {h}) (layers "F.Cu" "F.Mask") '
            f'(net {NETS.index(net) + 1} "{net}"))')


def part(ref, x, y, pads, turn=0):
    return (f'(footprint "made:{ref}" (layer "F.Cu") (at {x} {y} {turn}) (property "Reference" "{ref}" (at 0 0) '
            f'(layer "F.SilkS"))\n  ' + '\n  '.join(pads) + ')')


def chip(turn=0, exposed=('GND',), side=12, pitch=0.5):
    """a chip with `side` pins on each of four sides, ten of its east side's on D0..D9, an exposed pad a net of `exposed`"""
    half, out = (side - 1) / 2 * pitch, (side - 1) / 2 * pitch + 0.75
    pads = []
    for k in range(side):
        a = -half + k * pitch
        pads += [pad(f'E{k}', out, a, 0.8, 0.25, f'D{k - 1}' if 1 <= k <= 10 else 'VCC', turn),
                 pad(f'W{k}', -out, a, 0.8, 0.25, 'GND', turn), pad(f'N{k}', a, -out, 0.25, 0.8, 'VCC', turn),
                 pad(f'S{k}', a, out, 0.25, 0.8, 'GND', turn)]
    return pads + [pad(f'EP{i}', 0, (i - (len(exposed) - 1) / 2) * 1.5, 1.4, 1.3, n, turn) for i, n in enumerate(exposed)]


def balls(n=12, pitch=0.8, long_rim=0, long_inside=0):
    """an array of n x n lands, its east column's middle ten on D0..D9, the others the ground and the supply in turn; the outer
    `long_rim` rings of them long, as a module's rim, and the first `long_inside` inner ones"""
    pads, left = [], long_inside
    for i in range(n):
        for j in range(n):
            x, y = (i - (n - 1) / 2) * pitch, (j - (n - 1) / 2) * pitch
            net = f'D{j - 1}' if i == n - 1 and 1 <= j <= 10 else ('GND', 'VCC')[(i + j) % 2]
            rim, (w, h) = min(i, j, n - 1 - i, n - 1 - j), (0.4, 0.4)
            if rim < long_rim:
                w, h = (0.6, 0.3) if min(i, n - 1 - i) <= min(j, n - 1 - j) else (0.3, 0.6)
            elif rim > 2 and left:
                w, h, left = 0.6, 0.3, left - 1
            pads.append(pad(f'{chr(65 + i)}{j + 1}', x, y, w, h, net, shape='rect' if w != h else 'circle'))
    return pads


def board(folder, name, *parts):
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20240108) (generator "made") (general (thickness 1.6))\n'
                '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n(net 0 "")\n'
                + '\n'.join(f'(net {i + 1} "{n}")' for i, n in enumerate(NETS))
                + '\n(gr_rect (start 0 0) (end 60 40) (stroke (width 0.1)) (layer "Edge.Cuts"))\n' + '\n'.join(parts) + ')\n')
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def inner(fp):
    """the pads past the outer two rings of the part's grid"""
    g = analyze_bga_grid(fp)
    if g is None:
        raise SystemExit('BROKEN TEST: the made-up part\'s pads stand on no grid, so nothing took it for an array')
    return [p for p in fp.pads if min(p.global_x - g.min_x, g.max_x - p.global_x) > 2 * g.pitch_x
            and min(p.global_y - g.min_y, g.max_y - p.global_y) > 2 * g.pitch_y]


def main():
    long_ = lambda ps: sum(max(p.size_x, p.size_y) >= 1.5 * min(p.size_x, p.size_y) for p in ps)      # noqa: E731
    with tempfile.TemporaryDirectory() as td:
        for name, ex in (('one', ('GND',)), ('none', ()), ('two', ('GND', 'VCC'))):
            fp = board(td, f'turned_{name}', part('U1', 20, 20, chip(45, ex), 45)).footprints['U1']
            check(f'1. a chip with pins on four sides, turned by 45 degrees, exposed pads {len(ex)}: no ball array',
                  not rb.is_array(fp))
            ps = inner(fp)
            check('2. ...most of its inner pads are pins, on many nets',
                  2 * long_(ps) > len(ps) and len({p.net_id for p in ps}) > 5, f'{long_(ps)} of {len(ps)}')
        check('1. ...nor unturned', not rb.is_array(board(td, 'plain', part('U1', 20, 20, chip())).footprints['U1']))
        for name, kw, some in (('round', {}, 0), ('a rim of two rings of long lands', {'long_rim': 2}, 0),
                               ('ten long lands inside', {'long_inside': 10}, 10)):
            fp = board(td, 'balls_' + name.replace(' ', '_'), part('U1', 20, 20, balls(**kw))).footprints['U1']
            check(f'3. an array stays one: {name}', rb.is_array(fp) and long_(inner(fp)) == some, f'{long_(inner(fp))} long inside')
        rules = _rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1, hole_to_hole=0.25, source='test')
        conn = [pad(str(k + 1), 0, (k - 4.5) * 0.4, 1.2, 0.22, f'D{k}') for k in range(10)]
        for name, u1, want in (('the turned chip', part('U1', 20, 20, chip(45), 45), []),
                               ('a ball array in its place', part('U1', 20, 20, balls()), [('U1', 'J1', 10)])):
            with contextlib.redirect_stdout(io.StringIO()):
                plan = rb.bus_plan(board(td, 'bus_' + name.replace(' ', '_'), u1, part('J1', 40, 20, conn)), rules)
            got = [(b['src'], b['dest'], b['nets']) for b in plan['buses']]
            check(f'4. {name} and a connector, ten nets: {"a bus" if want else "no bus"}', got == want, f'{got}')
    if FAILS:
        print(f'FAIL: {len(FAILS)}')
        return 1
    print('PASS: a pad half as long again as wide is a pin and no ball')
    return 0


if __name__ == '__main__':
    sys.exit(main())
