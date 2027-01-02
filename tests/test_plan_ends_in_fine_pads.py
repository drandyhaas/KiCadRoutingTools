#!/usr/bin/env python3
"""A planned route's end in a pad finer than its track is necked where the pad beside it asks for it.

A row of pads 0.2 mm wide, 0.4 mm apart, routed at 0.3 mm of track with the board's own rules kept (0.2 mm of clearance): pad to pad
is exactly that, so a track of 0.3 that ends in the middle of one stands 0.15 from the next. The router necks the ends of the routes it
searches (`_neck_terminal_grazes`); those of the plan of all nets are laid as wide as the rest, and the last pass over the run's copper
(`neck_wide_segments_grazing_pads`) brings such an end down to its pad's width.

1. the two outer pins, which have a way out: nothing stands nearer to the next pin than asked, for an end that would is as wide
   as its pad;
2. the rest of such a route keeps the run's width, and so does an end with nothing beside it;
3. the same where the plan can lay the net only as far as it reaches, a third pad of it standing behind others.

    python3 tests/test_plan_ends_in_fine_pads.py
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

from check_drc import point_to_pad_distance, segment_pad_gap             # noqa: E402
from kicad_parser import parse_kicad_pcb                                  # noqa: E402
from synth import RoutingBoard                                            # noqa: E402

FAILS = []


def ok(cond, what):
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def a_row(walled):
    b = RoutingBoard(24, 16)
    for i in range(6):
        b.pad(f'U{i}', 8 + 0.4 * i, 8, f'N{i}', sx=0.2, sy=0.9)
    for i, x in ((0, 3), (5, 20)):
        b.pad(f'T{i}', x, 14, f'N{i}')
    for k in (-1, 1):                                       # (a gate that only a track level with the pins goes through: N5's leaves its pad on the middle line)
        b.pad(f'G{k}', 11.8, 8 + 0.6 * k, f'G{k}', sx=1.6, sy=0.5)
    b.pad('L1', 3, 2, 'LONE', sx=0.2, sy=0.9)
    b.pad('L2', 20, 2, 'LONE')
    if walled:                                              # (a plated hole in a ring of others)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                b.pad(f'R{i}{j}', 21 + 0.95 * i, 8 + 0.95 * j, 'RING' if i or j else 'N5', sx=0.85 if i or j else 0.6, sy=0.85 if i or j else 0.6, tht=True)
    with tempfile.TemporaryDirectory() as d:
        path, out = os.path.join(d, 'b.kicad_pcb'), os.path.join(d, 'o.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(b.text())
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), path, out, '--nets', 'N0', 'N5', 'LONE',
                            '--track-width', '0.3', '--clearance', '0.2', '--escalation', 'board'], capture_output=True, text=True,
                           encoding='utf-8', errors='replace', timeout=600)
        return parse_kicad_pcb(out), r.stdout


def main():
    for walled in (False, True):
        print('with a pad out of reach' if walled else 'whole')
        pcb, said = a_row(walled)
        pads, at_pin = [p for f in pcb.footprints.values() for p in f.pads], {}
        for name in ('N0', 'N5', 'LONE'):
            own = [s for s in pcb.segments if pcb.nets[s.net_id].name == name]
            pin = next(p for p in pads if p.net_name == name and p.size_x == 0.2)
            ends = [s.width for s in own if any(point_to_pad_distance(x, y, pin) <= 1e-6 for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))]
            gap = min((segment_pad_gap(s.start_x, s.start_y, s.end_x, s.end_y, p) - s.width / 2 for s in own for p in pads if p.net_name != name), default=9)
            ok(own and gap >= 0.2 - 1e-6, f'{name}: {gap:.3f} mm from the next pad')
            at_pin[name] = min(ends, default=0.0)
            ok(max((s.width for s in own), default=0) == 0.3, f'{name}: the rest of it keeps the 0.3')
        ok(at_pin['LONE'] == 0.3 and min(at_pin['N0'], at_pin['N5']) == 0.2, f'necked to the pad where the next pin asks it, and nowhere else: {at_pin}')
        ok(('route(s) kept as far as they reach laid' in said) == walled and re.search(rf'^Plan: {3 - walled} of 3 net', said, re.M), 'laid by the plan, ' + ('one as far as it reaches' if walled else 'all three'))
    print(f'\nFAILED: {len(FAILS)}' if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
