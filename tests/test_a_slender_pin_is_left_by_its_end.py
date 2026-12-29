#!/usr/bin/env python3
"""A track leaves a pin by its end and not into the narrow gap to the next one (py_router/pull_straight.py, by_the_short_side).

  python3 tests/test_a_slender_pin_is_left_by_its_end.py

Pins 0.4 mm wide and 1.6 long, 1 mm apart in a row, and tracks 0.15 mm wide that leave them where a pulled line does, over the long side, and run
on in the gap of 0.6 mm between two of them, where solder creeps.

1. GAP: such a track goes out over the pin's end, 0.2 mm on, and from there to its own way, and joins what it joined;
2. SHUT: with another net's tracks at both ends of the pin it stays;
3. FREE: over the long side with nobody beside it, at the end of the row, a track may go, and so it may into a gap of 1.6 mm, and from a pad
   that is not twice as long as wide; one that leaves by the end is left as it is;
4. TURNED: a row turned by 45 degrees is left along its own pins;
5. BRIDGE: two neighbours of one net that a track joins straight across the gap are joined outside, round their ends;
6. PAIR: the two lines of a pair go out together, each by as much, up to where they run side by side, which stays; where one of them alone has
   a way, and the two would be more different in length by it than they were, both stay;
7. THE WHOLE LOOK (pull_straight.py) does it, leaves no square corner past the pin's end, and asked a second time moves nothing;
8. A SECOND LOOK finds what the first left: the way out over an end is known where the track runs through the pin from one end to the other, one track in the file and two in the
   look that laid it; past the end a line turns no other way because a third track begins there; and every round goes over the tracks in the order in which a new look would;
9. SQUARE: a square turn past the pin is cut as far as to the pin's end, of a pin at 45 degrees as of one that stands straight. Cut deeper it is no way out any more, and is pulled
   back, led out and cut again, look after look."""
import contextlib
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import pcb_modification as PM  # noqa: E402
import pull_straight as PS  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence, tool  # noqa: E402
from synth import RoutingBoard  # noqa: E402

BAD, N = [], [0]
W, L = 0.4, 1.6                                 # (a pin)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def board(path, pins, lines, turn=0, pads=(), pitch=1.0):
    """PINS {number: net} of one row that begins at (10, 10), PITCH mm apart, LINES [(net, [corners])] with a pad at the far end of each, all turned by TURN degrees round (10, 10); more PADS"""
    b = RoutingBoard(40, 30)
    a = math.radians(turn)
    at = lambda p: (round(10 + (p[0] - 10) * math.cos(a) - (p[1] - 10) * math.sin(a), 6), round(10 + (p[0] - 10) * math.sin(a) + (p[1] - 10) * math.cos(a), 6))     # noqa: E731
    ids = {n: b.net(n) for n in [*pins.values(), *(n.lstrip('+') for n, _pts in lines)]}
    row = ''.join(f'    (pad "{k}" smd rect (at {pitch * k} 0 {-turn}) (size {W} {L}) (layers "F.Cu" "F.Mask") (net {ids[n]} "{n}") (uuid "pin-{k}"))\n' for k, n in pins.items())
    for k, (net, pts) in enumerate(lines):          # ('+S': no pad at its far end)
        if net[0] != '+':
            b.pad(f'R{k}', *at(pts[-1]), net, sx=0.6, sy=0.6)
        for p, q in zip(pts, pts[1:]):
            b.seg(*at(p), *at(q), net.lstrip('+'), w=0.15)
    for p in pads:
        b.pad(*p)
    text = b.text()
    part = (f'  (footprint "synth:ROW" (layer "F.Cu") (uuid "row") (at 10 10 {-turn})\n    (property "Reference" "U1" (at 0 -3 0) (layer "F.SilkS") (uuid "row-r"))\n{row}  )\n')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text[:text.rstrip().rindex(')')] + part + ')\n')
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.15, 'track_width': 0.15, 'via_diameter': 0.5, 'via_drill': 0.3,
                                                 'diff_pair_gap': 0.15, 'diff_pair_width': 0.15}]}}, f)
    return path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(evidence(path))


def of(pcb, net):
    i = next(i for i, n in pcb.nets.items() if n.name == net)
    return sorted(tuple(sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))))) for s in pcb.segments if s.net_id == i)


def led(path, pairs=()):
    pcb = read(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    PS.by_the_short_side(pcb, PS.rules_of(pcb, path), {id(s): s for s in pcb.segments}, {(ids[a], ids[b]): 0.15 for a, b in pairs})
    return pcb


def over_the_side(pcb, net):
    """how many tracks of the net cross the long side of a pin of the row of their net"""
    n = 0
    for p in pcb.footprints['U1'].pads:
        if p.net_name != net:
            continue
        a = math.radians(pcb.footprints['U1'].rotation)
        own = lambda q: ((q[0] - p.global_x) * math.cos(a) - (q[1] - p.global_y) * math.sin(a), (q[0] - p.global_x) * math.sin(a) + (q[1] - p.global_y) * math.cos(a))     # noqa: B023, E731
        for u, v in ((own(q), own(r)) for q, r in of(pcb, net)):
            for x in (-W / 2, W / 2):
                if (u[0] - x) * (v[0] - x) < 0 and abs(u[1] + (x - u[0]) / (v[0] - u[0]) * (v[1] - u[1])) < L / 2 - 0.08:
                    n += 1
    return n


def mm(pcb, net):
    return sum(math.dist(*s) for s in of(pcb, net))


def main():
    with tempfile.TemporaryDirectory(prefix='slender_') as td:
        at = lambda n: os.path.join(td, f'{n}.kicad_pcb')                                                    # noqa: E731
        # (pin 2 of five stands at 12: a track goes to the right into the gap and down in its middle)
        row = {0: 'P0', 1: 'P1', 2: 'S', 3: 'P3', 4: 'P4'}
        gap = [('S', [(12, 10), (12.5, 10.5), (12.5, 12), (16, 15.5)])]
        path = board(at('gap'), row, gap)
        was, pcb = read(path), led(path)
        its = of(pcb, 'S')
        check('1. a track leaves by the end of its pin', over_the_side(was, 'S') == 1 and over_the_side(pcb, 'S') == 0, its)
        check('1. ...0.2 mm on before it turns, from the middle and to where it went', ((12.0, 10.0), (12.0, 11.0)) in its and any((16.0, 15.5) in s for s in its)
              and mm(pcb, 'S') < mm(was, 'S') + 0.6, f'{mm(was, "S"):.2f} > {mm(pcb, "S"):.2f} mm')
        path = board(at('shut'), row, [*gap, *(('+T', [(11.6, y), (12.1, y)]) for y in (8.9, 11.1))])
        check('2. with both ends shut it stays', of(led(path), 'S') == of(read(path), 'S'))
        for name, pins, lines, more in (('at the end of the row, over its free side', {0: 'P0', 1: 'P1', 2: 'S'}, [('S', [(12, 10), (16, 10)])], {}),
                                        ('into a gap of 1.6 mm', {0: 'P0', 1: 'S', 2: 'P2'}, [('S', [(12, 10), (13, 11), (13, 14)])], {'pitch': 2.0}),
                                        ('by its end already', row, [('S', [(12, 10), (12, 13), (15, 16)])], {})):
            path = board(at('free'), pins, lines, **more)
            check(f'3. one that goes {name} is left as it is', of(led(path), 'S') == of(read(path), 'S') and len(of(read(path), 'S')) == len(lines[0][1]) - 1)
        path = board(at('broad'), {0: 'P0'}, [('S', [(20, 10), (24, 10)])], pads=[('B1', 20, 10, 'S', 1.0, 1.2)])
        check('3. ...and so is one of a broad pad', of(led(path), 'S') == of(read(path), 'S'))
        path = board(at('turned'), row, gap, turn=45)
        pcb = led(path)
        its = of(pcb, 'S')
        check('4. a turned pin is left along its own axis', over_the_side(read(path), 'S') == 1 and over_the_side(pcb, 'S') == 0 and all(
            min(abs(q[0] - p[0]), abs(q[1] - p[1]), abs(abs(q[0] - p[0]) - abs(q[1] - p[1]))) < 2e-3 for p, q in its), its)
        path = board(at('bridge'), {**row, 3: 'S'}, [('+S', [(12, 10), (13, 10)])])
        pcb = led(path)
        its = of(pcb, 'S')
        check('5. two neighbours are joined round their ends', over_the_side(read(path), 'S') == 2 and over_the_side(pcb, 'S') == 0
              and its in ([((12.0, y), (12.0, z)), ((12.0, e), (13.0, e)), ((13.0, y), (13.0, z))] for y, z, e in ((10.0, 11.0, 11.0), (9.0, 10.0, 9.0))), its)
        # (pins 2 and 3 are a pair's: its lines go down the gaps beside the two, and run 0.15 mm apart from y 12.6 on)
        pair = [('D_P', [(12, 10), (11.5, 10.5), (11.5, 11.75), (12.35, 12.6), (12.35, 20)]), ('D_N', [(13, 10), (13.5, 10.5), (13.5, 11.75), (12.65, 12.6), (12.65, 18)])]
        two = {0: 'P0', 1: 'P1', 2: 'D_P', 3: 'D_N', 4: 'P4'}
        path = board(at('pair'), two, pair)
        was, pcb = read(path), led(path, [('D_P', 'D_N')])
        check('6. the lines of a pair go out together', [over_the_side(was, n) for n in ('D_P', 'D_N')] == [1, 1] and not over_the_side(pcb, 'D_P') and not over_the_side(pcb, 'D_N'),
              (of(pcb, 'D_P'), of(pcb, 'D_N')))
        apart = [abs(mm(p, 'D_P') - mm(p, 'D_N')) for p in (was, pcb)]
        check('6. ...no more different in length, and side by side where they were', apart[1] <= apart[0] + 1e-3 and all(
            any(s[0][1] <= 12.6 and s[1] == end for s in of(pcb, n)) for n, end in (('D_P', (12.35, 20.0)), ('D_N', (12.65, 18.0)))), [round(a, 3) for a in apart])
        path = board(at('one'), two, [*pair, *(('+T', [(11.95, y), (12.2, y)]) for y in (8.9, 11.1))])
        check('6. where one of them has no way both stay', [of(led(path, [('D_P', 'D_N')]), n) for n in ('D_P', 'D_N')] == [of(read(path), n) for n in ('D_P', 'D_N')])
        alone = led(path)
        check('6. ...the other had one', over_the_side(alone, 'D_N') == 0 and over_the_side(alone, 'D_P') == 1)
        board(at('given'), row, [])
        said = []
        # (the shortest way to there leans on the ends of the pins beside it, and begins in the gap)
        board(at('close'), row, [('S', [(12, 10), (12, 11.6), (12.6, 12.2), (16, 12.2), (17.15, 11.05)])])
        for src, dst in ((at('close'), at('once')), (at('once'), at('twice'))):
            r = subprocess.run([sys.executable, '-X', 'utf8', tool('pull_straight.py'), src, dst, '--given', at('given')], capture_output=True, text=True, encoding='utf-8', errors='replace')
            if r.returncode:
                raise SystemExit('BROKEN TEST: pull_straight.py\n' + (r.stdout + r.stderr)[-900:])
            said.append((of(read(dst), 'S'), json.loads(re.search(r'JSON_SUMMARY: (\{.*\})', r.stdout)[1])['short_side'][0]))
        its = said[0][0]
        first = next(s for s in its if (12.0, 10.0) in s)
        turn = next(p for p in first if p != (12.0, 10.0))
        on = next(p for s in its if turn in s and s != first for p in s if p != turn)
        check('7. the whole look leads it out over the end', over_the_side(read(at('once')), 'S') == 0 and said[0][1] == 1 and turn[0] == 12.0 and abs(turn[1] - 10) >= L / 2 - 1e-3, said[0])
        check('7. ...with no square corner past it', (on[1] - turn[1]) * (turn[1] - 10) > 0, its)
        check('7. ...and a second one moves nothing', said[1] == (its, 0), said)

        def ports(*pts):
            pcb = read(board(at('ports'), row, [('+S', list(pts))]))
            i = next(i for i, n in pcb.nets.items() if n.name == 'S')
            on = {}
            for s in (s for s in pcb.segments if s.net_id == i):
                for q in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                    on.setdefault((round(q[0], 3), round(q[1], 3)), []).append(s)
            return {q: round(past, 3) for q, (past, _from) in PM.pin_ports(pcb, on, pcb.pads_by_net[i]).items()}
        check('8. a way out is known from the middle of the pin and from its other end, and no line that begins beyond the middle is one',
              [ports((12, 10), (12, 11)), ports((12, 9.6), (12, 11)), ports((12, 10.9), (12, 14))] == [{(12.0, 11.0): 0.2}] * 2 + [{}])

        def pulled(name, *more):
            pcb = read(board(at(name), {0: 'P0', 1: 'P1', 2: 'S'}, [('+S', [(12, 10), (12, 11)]), ('S', [(12, 11), (12.06, 11.06), (18, 11.06), (20, 13.06), (20, 18)]), *more]))
            with contextlib.redirect_stdout(io.StringIO()):
                PS.pull(pcb, at(name))
            return of(pcb, 'S')
        alone, third = pulled('alone'), pulled('third', ('S', [(12, 11), (11, 12), (11, 16)]))
        check('8. past the end a line goes the same way with a third track there', set(alone) < set(third) and all(s in alone or max(p[0] for p in s) <= 12 for s in third), (alone, third))
        pcb, real, out = read(at('close')), PM.smooth_octolinear_chains, []

        def rounds(*a, **k):
            at_ = lambda x, y: (round(x, 4), round(y, 4))                                                    # noqa: E731
            now = [(pcb.nets[s.net_id].name, s.layer, *sorted((at_(s.start_x, s.start_y), at_(s.end_x, s.end_y)))) for s in pcb.segments]
            out.append(now == sorted(now))
            return real(*a, **k)
        PM.smooth_octolinear_chains = rounds
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                PS.pull(pcb, at('close'))
        finally:
            PM.smooth_octolinear_chains = real
        check('8. every round goes over the tracks in the order a new look would', len(out) > 2 and all(out), out)
        for turn in (0, 45):
            path = board(at('square'), {0: 'P0', 1: 'P1', 2: 'S'}, [('S', [(12, 10), (12, 11), (15, 11)])], turn=turn)
            pcb = read(path)
            PS.cut_corners(pcb, PS.rules_of(pcb, path), {id(s): s for s in pcb.segments})
            pin = next(p for p in pcb.footprints['U1'].pads if p.net_name == 'S')
            middle = (round(pin.global_x, 3), round(pin.global_y, 3))
            out = [round(math.dist(*s), 2) for s in of(pcb, 'S') if middle in s]
            check(f'9. a square turn past a pin at {turn} degrees is cut as far as to its end', out == [L / 2], (out, of(pcb, 'S')))
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
