#!/usr/bin/env python3
"""A second ground of many pads gets its part of the board (autoroute.analyze, route_planes, pour_last): an analog or a power ground beside the circuit's. The
one ground was poured over the whole outline, and the other's pads were joined by thin tracks through it. Designers pour it where its pads stand.

The board: 60 x 40 mm. Left the parts of GND, right those of GNDA; a link of 0 ohm joins the two at one point.

  1. the plan pours it on the ground's layers, from as many pads on as a supply is poured from (poured_supplies; on two layers as on four), and not below that,
     nor the ground of mounting holes, a net alone, however many pads it has;
  2. the plane step parts the layer between the two: each has its pads in its own part, and the ground that is nearer to them than to the other's; a supply beside
     the ground keeps to its pads;
  3. the last pour gives it the same part on the other layer and keeps the first ground out of it; a supply is not kept out;
  4. a board of one ground is planned and poured as before.

    python3 tests/test_second_grounds.py
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
from run_utils import evidence, tool                                     # noqa: E402
from test_circuit_record import parse                                    # noqa: E402
from test_pours_stay_on_their_side import board, chip, shapes, two       # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parts(second):
    """the board's parts: GND on 24 pads on the left, GNDA on SECOND pads on the right"""
    left = [chip(f'U{k}', 6 + 5 * k, 6, ['GND', f'S{k}', 'GND', '+5V', 'GND', f'T{k}', 'GND']) for k in range(1, 5)] + \
           [two(f'C{k}', 6 + 5 * k, 20, '+5V', 'GND') for k in range(1, 5)] + [chip('J1', 4, 30, ['GND', '+5V', 'GND', 'S1', 'GND', 'S2'])]
    n, right = second - 1, []
    for k in range(5, 12):
        its = min(3, n)
        n -= its
        right.append(chip(f'U{k}', 38 + 5 * ((k - 5) % 4), 6 + 14 * ((k - 5) // 4), ['GNDA' if j < its else f'A{k}{j}' for j in range(3)] + [f'S{k - 4}' if k < 9 else f'B{k}']))
    return left + right + [two('R9', 31, 32, 'GND', 'GNDA', 2, '0')]


def layers(path, n):
    """the board of the file PATH with N copper layers"""
    text = open(path, encoding='utf-8').read()
    inner = ' '.join(f'({4 + 2 * k} "In{k + 1}.Cu" signal)' for k in range(n - 2))
    open(path, 'w', encoding='utf-8', newline='\n').write(text.replace('(0 "F.Cu" signal)', '(0 "F.Cu" signal) ' + inner))
    return path


def planned(path):
    import autoroute as AP
    with contextlib.redirect_stdout(io.StringIO()):
        return AP.analyze(path)['planes']


def run(name, *args):
    r = subprocess.run([sys.executable, tool(name), *args], capture_output=True, text=True, encoding='utf-8', errors='replace')
    ok(f'{name} ends well', r.returncode == 0, (r.stdout + r.stderr)[-500:])
    return r.stdout


def main():
    from poured_supplies import pour_bar
    with tempfile.TemporaryDirectory(prefix='second_grounds_') as td:
        print('1. the plan')
        many, few = pour_bar(4), pour_bar(4) - 1
        src = board(td, 'many', parts(many))
        pads = {n.name: len(n.pads) for n in parse(src).nets.values()}
        ok(f'(GND on {pads["GND"]} pads, GNDA on {many})', pads['GNDA'] == many and pads['GND'] > many, pads)
        ok('both on the ground\'s layer of a board of two', planned(src) == [('GND', 'B.Cu'), ('GNDA', 'B.Cu')], planned(src))
        ok('one pad fewer: the first ground alone', planned(board(td, 'few', parts(few))) == [('GND', 'B.Cu')], planned(board(td, 'few', parts(few))))
        holes = [chip('H1', 40, 30, ['GNDCASE'] * many), two('C20', 34, 34, 'GND', 'GNDCASE'), two('R20', 34, 37, 'GND', 'GNDCASE', value='1M')]
        got = planned(board(td, 'holes', parts(few) + holes))
        ok('nor the ground of the mounting holes', got == [('GND', 'B.Cu')], got)
        four = planned(layers(board(td, 'four', parts(many)), 4))
        ok('on four layers both on every layer the ground has', {l for n, l in four if n == 'GNDA'} == {l for n, l in four if n == 'GND'} and len(four) >= 2, four)
        print('2. the plane step')
        planes = os.path.join(td, 'planes.kicad_pcb')
        run('route_planes.py', src, planes, '--nets', 'GND', 'GNDA', '--plane-layers', 'B.Cu', 'B.Cu', '--clearance', '0.2')
        half = parse(evidence(planes, 'the board with its planes'))
        got, pads = shapes(half, 'B.Cu')
        first = {z.net_name: z.priority or 0 for z in half.zones if z.layer == 'B.Cu'}
        ok('a part for each', set(got) == {'GND', 'GNDA'} and (got['GND'].intersection(got['GNDA']).area < 0.01 or first['GNDA'] > first['GND']),
           ({n: round(g.area) for n, g in got.items()}, first))
        ok('with its own pads in it', all(got[n].contains(g.centroid) for n in got for g in pads[n]),
           [(n, round(g.centroid.x, 1), round(g.centroid.y, 1)) for n in got for g in pads[n] if not got[n].contains(g.centroid)])
        # (each bare place far from its pads too: every 2 mm of the board, but where the two are as near as 3 mm to one another)
        from shapely.geometry import Point
        near = lambda x, y, n: min(Point(x, y).distance(g) for g in pads[n])                                            # noqa: E731
        spots = [(x, y, near(x, y, 'GND'), near(x, y, 'GNDA')) for x in range(1, 60, 2) for y in range(1, 40, 2)]
        spots = [(x, y, a > b) for x, y, a, b in spots if abs(a - b) > 3]
        lost = [(x, y) for x, y, second in spots if second != got['GNDA'].contains(Point(x, y))]
        ok(f'and the ground that is nearer to its pads than to the other\'s, bare or not ({len(spots)} places asked)', len(lost) <= 0.05 * len(spots) and got['GNDA'].contains(Point(58, 38)),
           (len(lost), lost[:6]))
        half_ = os.path.join(td, 'supply.kicad_pcb')
        run('route_planes.py', src, half_, '--nets', 'GND', '+5V', '--plane-layers', 'B.Cu', 'B.Cu', '--clearance', '0.2')
        its = shapes(parse(half_), 'B.Cu')[0]
        ok('a supply beside the ground keeps to its pads: the corner is the ground\'s', '+5V' in its and not its['+5V'].contains(Point(58, 38)) and its['GND'].contains(Point(58, 38)), sorted(its))
        print('3. the last pour')
        out = os.path.join(td, 'last.kicad_pcb')
        said = run('pour_last.py', planes, out, '--net', 'GND')
        done = parse(evidence(out, 'the poured board'))
        front, pads = shapes(done, 'F.Cu')
        ok('both on the front, and it says so', set(front) == {'GND', 'GNDA'} and '"GNDA": ["F.Cu"]' in said, (sorted(front), said[-300:]))
        ok('the second one over the same part', 'GNDA' in front and front['GNDA'].symmetric_difference(got['GNDA']).area < 0.02 * got['GNDA'].area,
           round(front['GNDA'].symmetric_difference(got['GNDA']).area, 1) if 'GNDA' in front else None)
        ok('and the first out of it', 'GNDA' in front and front['GND'].distance(front['GNDA']) >= 0.15, round(front['GND'].distance(front['GNDA']), 3) if 'GNDA' in front else None)
        import pour_last
        with contextlib.redirect_stdout(io.StringIO()):
            keep = pour_last.KeepOff(parse(planes), 0.2, planes)
        ids = {n.name: i for i, n in keep.pcb.nets.items()}
        ok('a supply\'s patch is not kept out of it', keep.other_side(ids['+5V']) == [] and len(keep.other_side(ids['GND'])) == 1 and keep.other_side(ids['GNDA']) == [],
           {n: len(keep.other_side(ids[n])) for n in ('+5V', 'GND', 'GNDA')})
        print('4. a board of one ground')
        one = board(td, 'one', [p.replace('"GNDA"', '"GND"') for p in parts(many)])
        ok('one plane', planned(one) == [('GND', 'B.Cu')], planned(one))
        plain = os.path.join(td, 'plain.kicad_pcb')
        run('pour_last.py', one, plain, '--net', 'GND')
        z = parse(plain).zones
        ok('one pour a layer over the whole outline', sorted((q.net_name, q.layer) for q in z) == [('GND', 'B.Cu'), ('GND', 'F.Cu')] or [(q.net_name, q.layer) for q in z] == [('GND', 'F.Cu')],
           [(q.net_name, q.layer) for q in z])
    print(f"\n{len(FAILS)} failed" if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
