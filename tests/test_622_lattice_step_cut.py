#!/usr/bin/env python3
"""The lattice ends lay no track across one the board already carries (awx/lattice_ends.py: prepare, seg_gap).

  python3 tests/test_622_lattice_step_cut.py

A track on the board closes the lattice's points within a track's bar of it. A track off the lattice's lines -- a
ball joined to its pad beneath the array by a straight track, a kept lane's diagonal -- can pass BETWEEN two points
half a pitch apart and clear them both; a lane stepping from one to the other is then laid across it. One board's
field had a ball's way out laid across another net's join that way: the lane failed its grade and shipped open from
the bus step. prepare closes the step as well (Array.cut, as for a pad off the lattice).

A track of another net on B.Cu, midway between two rows of the lattice:
1. the points of the rows either side of it stay open on its layer (each a track's bar off it);
2. every step across it is closed, both ways -- along the columns and on both diagonals;
3. the steps along the rows beside it stay open, and the steps a row farther off;
4. nothing is closed on another layer;
5. without the track none of those steps is closed;
6. a step out of a track's own end -- its net going on from there -- is not measured against that track, while a
   step across it farther along is closed all the same;
7. seg_gap: two segments that cross are 0 apart, parallel ones their distance, end to side the end's distance.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.09, track=0.15, via_size=0.45, via_drill=0.3, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH = 8, 0.8
Y_TRACK, X_A, X_B, WIDTH = 12.2, 10.6, 13.3, 0.09           # midway between the lattice's rows at 12.0 and 12.4


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(track):
    """an 8 x 8 ball array at (10, 10), a net a ball, and -- with `track` -- a track of another net on B.Cu under it"""
    names = ['AUX'] + [f'U1_{i}' for i in range(N * N)]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Mask") (net {num[f"U1_{i}"]} "U1_{i}"))' for i in range(N * N))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    seg = (f'  (segment (start {X_A} {Y_TRACK}) (end {X_B} {Y_TRACK}) (width {WIDTH}) (layer "B.Cu") (net {num["AUX"]}) '
           f'(uuid "s-aux"))\n'
           # (...and one on In2.Cu that starts ON a point of the lattice and rises off its row)
           f'  (segment (start 11.2 13.6) (end 12.9 13.75) (width {WIDTH}) (layer "In2.Cu") (net {num["AUX"]}) '
           f'(uuid "s-aux2"))\n') if track else ''
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at 10 10)
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
  (footprint "t:TP" (layer "F.Cu") (at 30 20)
    (property "Reference" "TP1" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num['AUX']} "AUX"))
  )
{seg}  (gr_rect (start 0 0) (end 42 28) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def array(track):
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(board(track))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
    R = RE.Array(pcb, 'U1', LAYERS, RULES, (30.0, 12.8))
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, set(), set(), 1.0)
    return R


R = array(True)
at = {(round(R.xy((i, j))[0], 3), round(R.xy((i, j))[1], 3)): (i, j) for i in range(R.ni) for j in range(R.nj)}
row_lo = [at[(round(x, 3), 12.0)] for x in (10.8, 11.2, 11.6, 12.0, 12.4, 12.8, 13.2)]      # the row before the track
row_hi = [at[(round(x, 3), 12.4)] for x in (10.8, 11.2, 11.6, 12.0, 12.4, 12.8, 13.2)]      # ...and the row after
cut = R.cut['B.Cu']
both = lambda a, b, c=cut: (a, b) in c and (b, a) in c                                  # noqa: E731

check('1. the points either side of the track stay open on its layer',
      all(p in R.free['B.Cu'] for p in row_lo + row_hi), [p for p in row_lo + row_hi if p not in R.free['B.Cu']])
check('2. every step across it along a column is closed, both ways',
      all(both(a, b) for a, b in zip(row_lo, row_hi)), [(a, b) for a, b in zip(row_lo, row_hi) if not both(a, b)])
check('2. ...and on both diagonals',
      all(both(a, b) for a, b in zip(row_lo, row_hi[1:])) and all(both(a, b) for a, b in zip(row_lo[1:], row_hi)))
check('3. the steps along the rows beside it stay open',
      not any((a, b) in cut for row in (row_lo, row_hi) for a, b in zip(row, row[1:])),
      [(a, b) for row in (row_lo, row_hi) for a, b in zip(row, row[1:]) if (a, b) in cut])
far_lo = [at[(round(x, 3), 11.6)] for x in (10.8, 11.2, 11.6, 12.0)]
check('3. ...and the steps a row farther off', not any((a, b) in cut for a, b in zip(far_lo, row_lo)),
      [(a, b) for a, b in zip(far_lo, row_lo) if (a, b) in cut])
check('4. nothing is closed on another layer', not any(both(a, b, R.cut['In1.Cu']) for a, b in zip(row_lo, row_hi)))

R0 = array(False)
check('5. without the track none of those steps is closed',
      not any((a, b) in R0.cut['B.Cu'] for a, b in list(zip(row_lo, row_hi)) + list(zip(row_lo, row_hi[1:]))))

c2 = R.cut['In2.Cu']
start, up, left = at[(11.2, 13.6)], at[(11.2, 14.0)], at[(10.8, 13.6)]
check("6. a step out of a track's own end is not measured against it",
      (start, up) not in c2 and (start, left) not in c2 and (up, start) not in c2, [(a, b) for a, b in c2 if start in (a, b)][:4])
check('6. ...while a step across it farther along is closed', both(at[(12.4, 13.6)], at[(12.4, 14.0)], c2))

g = FL.seg_gap
check('7. two segments that cross are 0 apart', g((0, 0), (2, 2), (0, 2), (2, 0)) == 0.0)
check('7. parallel ones their distance', abs(g((0, 0), (2, 0), (0, 0.3), (2, 0.3)) - 0.3) < 1e-12)
check("7. end to side: the end's distance", abs(g((0, 0), (2, 0), (1, 0.25), (1, 2)) - 0.25) < 1e-12)
check('7. apart and in line: the gap between their ends', abs(g((0, 0), (1, 0), (1.5, 0), (3, 0)) - 0.5) < 1e-12)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
raise SystemExit(1 if BAD else 0)
