#!/usr/bin/env python3
"""A straight track reads the same drop however many pieces it is drawn in
(#2219).

A 1.6 mm B.Cu track carries 5 A between two 0.5 x 2 mm pads on 2 mm centres.
Drawn as one segment it read 3.0 mV and one track over its rating. Drawn as
two, the joint at the midpoint was taken as a track end: 0.75 mm from each
pad, within the track's 0.8 mm half-width, it joined both pads, and the net
read 0 mV, nothing over, complete.

Checks (no routing; the expected drop is rho * L / (W * t)):
  1. 1 to 32 pieces, drawn either way round, in any order, with the joint off
     the middle, or on a diagonal: one drop, every piece at 5 A and over;
  2. what is at a joint still counts: a branch, a via, a pad over it, and a
     change of width, which keeps each width's own resistance;
  3. a bend whose copper reaches both pads is not solved, and the result says
     so by name and is INCOMPLETE; two pads that touch are one node, complete.

Run:
    python3 tests/test_2219_power_drop_split_invariant.py
"""
import math
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TESTS)
from test_1847_power_drop import (  # noqa: E402
    FAILS, _pad_b, _seg, _via, drops, load, near, ok, power_drop, r_track)

AMPS = 5.0
MV = r_track(2, 1.6) * AMPS * 1e3
PADS = _pad_b('P1', 5, 9) + _pad_b('P2', 7, 9)


def track(points, w=1.6):
    return [_seg(*a, *b, 'B.Cu', w) for a, b in zip(points, points[1:])]


def solve(td, name, copper, loads=None, source='P1.1'):
    pcb, net, _ = load(td, name, copper)
    return power_drop.solve_net(pcb, net, [source], loads or {'P2.1': AMPS})


def same(res, pieces, mv=MV):
    return (res['complete'] and near(res['max_drop_mv'], mv)
            and len(res['segments']) == pieces and res['over'] == pieces
            and all(near(s['current_a'], AMPS) for s in res['segments']))


def splits(td):
    print("1. one track, however it is drawn")
    for n in (1, 2, 4, 8, 16, 32):
        pts = [(5 + 2 * i / n, 9) for i in range(n + 1)]
        ok(same(solve(td, f'f{n}', PADS + ''.join(track(pts))), n), f"{n} piece(s)")
        ok(same(solve(td, f'r{n}', PADS + ''.join(track(pts[::-1]))), n),
           f"{n} piece(s), drawn from P2 to P1")
    pieces = track([(5 + i / 4, 9) for i in range(9)])
    ok(same(solve(td, 'order', PADS + ''.join(pieces[1::2] + pieces[::2])), 8),
       "8 pieces, listed out of order")
    ok(same(solve(td, 'mixed', PADS + ''.join(track([(5, 9), (6, 9)]) + track([(7, 9), (6, 9)]))),
            2), "2 pieces drawn towards each other")
    for x in (5.9, 6.1):
        ok(same(solve(td, f'x{x}', PADS + ''.join(track([(5, 9), (x, 9), (7, 9)]))), 2),
           f"a joint at x = {x}")
    # joints rounded to KiCad's nanometre are not exactly on the line
    diag = [(round(5 + 2 * i / 7, 6), round(9 + i / 7, 6)) for i in range(8)]
    pads = _pad_b('P1', 5, 9) + _pad_b('P2', 7, 10)
    ok(same(solve(td, 'diag', pads + ''.join(track(diag))), 7,
            r_track(math.hypot(2, 1), 1.6) * AMPS * 1e3), "7 pieces on a diagonal")


def at_a_joint(td):
    print("2. what meets the track at a joint")
    pads = _pad_b('P1', 5, 9) + _pad_b('P2', 11, 9)
    run = [(5, 9), (8, 9), (11, 9)]
    half, whole = r_track(3, 0.4) * 1e3, r_track(6, 0.4) * 1e3
    tee = pads + _pad_b('P3', 8, 13) + _seg(8, 9, 8, 13, 'B.Cu', 0.4)
    for name, pts in (('tee1', [run[0], run[2]]), ('tee2', run)):
        d = drops(solve(td, name, tee + ''.join(track(pts, 0.4)), {'P2.1': 1.0, 'P3.1': 1.0}))
        ok(near(d['P2.1'], whole + half)
           and near(d['P3.1'], 2 * half + r_track(4, 0.4) * 1e3),
           f"a branch at the middle of {len(pts) - 1} piece(s)")
    over = pads + _pad_b('P3', 8, 9)
    for name, pts in (('pad1', [run[0], run[2]]), ('pad2', run)):
        d = drops(solve(td, name, over + ''.join(track(pts, 0.4)), {'P2.1': 1.0, 'P3.1': 1.0}))
        ok(near(d['P3.1'], 2 * half) and near(d['P2.1'], 3 * half),
           f"a pad over the middle of {len(pts) - 1} piece(s)")
    for name, pts in (('via1', [run[0], run[2]]), ('via2', run)):
        res = solve(td, name, pads + _via(8, 9) + _via(11, 9) + _seg(8, 9, 11, 9, 'F.Cu', 0.4)
                    + ''.join(track(pts, 0.4)), {'P2.1': 1.0})
        ok(len(res['vias']) == 2 and half < res['max_drop_mv'] < whole,
           f"a via at the middle of {len(pts) - 1} piece(s) feeds the other layer")
    res = solve(td, 'width', pads + ''.join(track(run[:2], 0.4) + track(run[1:], 0.8)),
                {'P2.1': 1.0})
    ok(near(res['max_drop_mv'], half + r_track(3, 0.8) * 1e3),
       "a change of width keeps each width's resistance")


def unresolved(td):
    print("3. copper the model cannot resolve")
    res = solve(td, 'bend', PADS + ''.join(track([(5, 9), (6, 9.3), (7, 9)])))
    ok(not res['complete'] and any('P1.1 to P2.1' in r for r in res['incomplete'])
       and any('P1.1 to P2.1' in r for r in res['not_modelled']),
       "a bend reaching both pads is INCOMPLETE, and names them")
    res = solve(td, 'touch', _pad_b('P1', 5, 9) + _pad_b('P2', 5.5, 9))
    ok(res['complete'] and near(res['max_drop_mv'], 0), "two pads that touch are complete")


def main():
    with tempfile.TemporaryDirectory() as td:
        splits(td)
        at_a_joint(td)
        unresolved(td)
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
