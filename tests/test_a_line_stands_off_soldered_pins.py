#!/usr/bin/env python3
"""A line that has the room does not lean on a soldered pin (py_router/pull_straight.py, off_the_pins).

  python3 tests/test_a_line_stands_off_soldered_pins.py

Five plated pins, 1.7 mm wide, 2.54 mm apart in a row, and lines 0.2 mm wide that come from above on the left, pass along the row and leave to the
other side on the right, where a pulled line leaves them: 0.15 mm off the pins.

1. ROOM: with nothing else near it stands 0.3 mm off them afterwards, at 90 degrees as before, with as many corners, and joins what it joined;
2. CHANNEL: with another net's line 0.35 mm off on the other side it goes to where both are 0.25 away, not nearer to that than to the pins;
3. NO ROOM: with that line 0.17 mm off it stays;
4. ENDS: a line whose end lies in its own pad at the row has no corner there to move, and one with a branch on it keeps the branch: both stay;
5. POUR: between it and a line 0.6 mm off a pour passes, which takes 0.55 there: it goes 0.2 mm off the pins and no farther, 0.3 without the pour;
6. THE WHOLE LOOK (pull_straight.py) does it in a corridor that lets it be pulled no tighter, and asked a second time moves nothing."""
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
import pull_straight as PS  # noqa: E402
from check_drc import segment_to_pad_copper_distance  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence, tool  # noqa: E402
from synth import RoutingBoard  # noqa: E402

BAD, N = [], [0]
Y = 10 + 0.85 + 0.15 + 0.1                      # (the line's middle, 0.15 mm above the pins' copper)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def board(path, lines, more=(), pour=False):
    """the row, and LINES [(net, [corners])], a pad at either end of each; MORE pads [(ref, x, y, net)]; a POUR over the front"""
    b = RoutingBoard(40, 30)
    for k in range(5):
        b.pad(f'J{k}', 10 + 2.54 * k, 10, f'P{k}', sx=1.7, sy=1.7, tht=True)
    for net, pts in lines:                          # ('+S': a branch of S, a pad at its beginning alone)
        tail, net = net[0] == '+', net.lstrip('+')
        b.pad(f"{net}{'c' if tail else 'a'}", *pts[0], net)
        if not tail:
            b.pad(f'{net}b', *pts[-1], net)
        for p, q in zip(pts, pts[1:]):
            b.seg(*p, *q, net, w=0.2)
    for ref, x, y, net in more:
        b.pad(ref, x, y, net)
    with open(path, 'w', encoding='utf-8') as f:
        n, text = b.net('GND'), b.text()
        zone = (f'  (zone (net {n}) (net_name "GND") (layer "F.Cu") (uuid "aaaaaaaa-0000-4000-8000-000000000001") (hatch edge 0.5) (connect_pads yes (clearance 0.1))\n'
                '    (min_thickness 0.25) (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29))))\n') if pour else ''
        f.write(text[:text.rstrip().rindex(')')] + zone + ')\n')
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.15, 'track_width': 0.2, 'via_diameter': 0.5, 'via_drill': 0.3}]}}, f)
    return path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(evidence(path))


def of(pcb, net):
    i = next(i for i, n in pcb.nets.items() if n.name == net)
    return [s for s in pcb.segments if s.net_id == i]


def off_pins(pcb, net):
    pins = [p for ref, f in pcb.footprints.items() if re.match(r'J\d', ref) for p in f.pads]
    return min(segment_to_pad_copper_distance(s.start_x, s.start_y, s.end_x, s.end_y, p) - s.width / 2 for s in of(pcb, net) for p in pins)


def moved(path):
    pcb = read(path)
    PS.off_the_pins(pcb, PS.rules_of(pcb, path), {id(s): s for s in pcb.segments})
    return pcb


def main():
    line = lambda y=Y, x=5.0, x2=25.0: [(x, 20), (x, y), (x2, y), (x2, 3)]                                   # noqa: E731
    with tempfile.TemporaryDirectory(prefix='off_pins_') as td:
        at = lambda n: os.path.join(td, f'{n}.kicad_pcb')                                                    # noqa: E731
        pcb = moved(board(at('room'), [('S', line())]))
        its = of(pcb, 'S')
        check('1. with the room it stands 0.3 mm off the pins', 0.299 < off_pins(pcb, 'S') < 0.31, round(off_pins(pcb, 'S'), 3))
        check('1. ...square as before, no corner more, joined as before', len(its) == 3 and all(min(abs(s.start_x - s.end_x), abs(s.start_y - s.end_y)) < 1e-6 for s in its)
              and {(5.0, 20.0), (25.0, 3.0)} <= {(s.start_x, s.start_y) for s in its} | {(s.end_x, s.end_y) for s in its}, [(s.start_x, s.start_y, s.end_x, s.end_y) for s in its])
        pcb = moved(board(at('channel'), [('S', line()), ('T', [(7.0, 20), (7.0, Y + 0.55), (23.0, Y + 0.55), (23.0, 20)])]))
        gap = min(abs(s.start_y - t.start_y) for s in of(pcb, 'S') for t in of(pcb, 'T') if abs(s.start_y - s.end_y) < 1e-6 and abs(t.start_y - t.end_y) < 1e-6) - 0.2
        check('2. in a channel it stands in the middle', abs(off_pins(pcb, 'S') - 0.25) < 0.011 and gap > 0.24, f'{off_pins(pcb, "S"):.3f} off the pins, {gap:.3f} off the line')
        pcb = moved(board(at('narrow'), [('S', line()), ('T', [(7.0, 20), (7.0, Y + 0.37), (23.0, Y + 0.37), (23.0, 20)])]))
        check('3. where the channel is no wider it stays', abs(off_pins(pcb, 'S') - 0.15) < 1e-3, round(off_pins(pcb, 'S'), 3))
        pcb = moved(board(at('end'), [('S', [(5.0, 20), (5.0, Y), (23.0, Y)])]))
        check('4. one that ends in its pad at the row stays', abs(off_pins(pcb, 'S') - 0.15) < 1e-3, round(off_pins(pcb, 'S'), 3))
        pcb = moved(board(at('branch'), [('S', line()), ('+S', [(16.35, 3), (16.35, Y)])]))
        check('4. one with a branch from between the pins stays on it', abs(off_pins(pcb, 'S') - 0.15) < 1e-3, round(off_pins(pcb, 'S'), 3))

        for pour, off in ((True, 0.2), (False, 0.3)):
            pcb = moved(board(at(f'pour{pour}'), [('S', line()), ('T', [(7.0, 20), (7.0, Y + 0.8), (23.0, Y + 0.8), (23.0, 20)])], pour=pour))
            check('5. where a pour passes it leaves it the room' if pour else '5. ...and goes farther where none does', abs(off_pins(pcb, 'S') - off) < 1e-3, round(off_pins(pcb, 'S'), 3))
        # (a corridor of the given board's lines, which stay: the line can be pulled no tighter in it)
        walls = [('+T', [(5.55, 28), (5.55, Y + 0.55), (23.6, Y + 0.55)]), ('+W', [(24.45, 3), (24.45, Y - 0.55)])]
        board(at('given'), walls)
        board(at('corridor'), [('S', line()), *walls])
        said = []
        for src, dst in ((at('corridor'), at('once')), (at('once'), at('twice'))):
            r = subprocess.run([sys.executable, '-X', 'utf8', tool('pull_straight.py'), src, dst, '--given', at('given')], capture_output=True, text=True, encoding='utf-8', errors='replace')
            if r.returncode:
                raise SystemExit('BROKEN TEST: pull_straight.py\n' + (r.stdout + r.stderr)[-900:])
            said.append(sorted((s.layer, *sorted(((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))))) for s in of(read(dst), 'S')))
        check('6. the whole look puts it in the middle of its corridor', abs(off_pins(read(at('once')), 'S') - 0.25) < 1e-3, f"{off_pins(read(at('corridor')), 'S'):.3f} > {off_pins(read(at('once')), 'S'):.3f}")
        check('6. ...and a second one moves nothing', said[0] == said[1], said)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
