#!/usr/bin/env python3
"""The bus step says how many of its tracks run at no multiple of 45 degrees, on the board it hands on (awx/route_bus.py, slanted).

  python3 tests/test_622_step_counts_odd_angles.py

The chain counts them on the board that ships. A run that ended with the bus step had two, laid by the nudge of a lane's end, and nothing had said so.

1. a track that slants is counted and named, with its layer and its length, whatever net it is of;
2. not one that lies on the board the step was given, nor one along the eight directions, nor the bit between the grid and a pad's middle;
3. none: said as well;
4. the count goes into the step's summary.
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d_ in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d_))
import route_bus as rb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(path, tracks):
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n  (general (thickness 1.6)) (paper "A4")\n'
                '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n  (net 0 "") (net 1 "LANE") (net 2 "SUPPLY")\n'
                '  (gr_rect (start 100 100) (end 128 120) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts") (uuid "e1"))\n'
                + ''.join(f'  (segment (start {x0} {y0}) (end {x1} {y1}) (width 0.1) (layer "{L}") (net {n}) (uuid "s{i}"))\n' for i, (x0, y0, x1, y1, L, n) in enumerate(tracks)) + ')\n')
    return path


GIVEN = [(110, 110, 111, 110.3, 'B.Cu', 2)]
STRAIGHT = [(102, 102, 110, 102, 'F.Cu', 1), (110, 102, 112, 104, 'F.Cu', 1), (112, 104, 112.05, 104.02, 'F.Cu', 1)]
with tempfile.TemporaryDirectory() as td:
    given = board(os.path.join(td, 'given.kicad_pcb'), GIVEN)
    said = []
    got = rb.slanted(board(os.path.join(td, 'out.kicad_pcb'), GIVEN + STRAIGHT + [(104, 104, 104.57, 104.16, 'F.Cu', 1), (106, 106, 106.44, 106.16, 'B.Cu', 2)]), given, said.append)
    check('1. the tracks that slant, each with its net, its layer and its length', got == [('LANE', 'F.Cu', 0.592), ('SUPPLY', 'B.Cu', 0.468)], got)
    check('1. ...said', len(said) == 1 and '45 degrees: 2 -- LANE F.Cu 0.592 mm, SUPPLY B.Cu 0.468 mm' in said[0], said)
    got = rb.slanted(board(os.path.join(td, 'out.kicad_pcb'), GIVEN + STRAIGHT), given, said.append)
    check('2. none of the board the step was given, of the eight directions, of the last bit to a pad', got == [], got)
    check('3. ...and none is said', '45 degrees: none' in said[-1], said)
src = open(os.path.join(ROOT, 'awx', 'route_bus.py'), encoding='utf-8').read()
check('4. counted once, on the board handed on, and written in the summary', src.count('slanted(out, board, log)') == 2 and 'odd_angle_tracks=len(slants)' in src)
print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
