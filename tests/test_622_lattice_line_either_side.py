#!/usr/bin/env python3
"""A ball array so fine that no track fits between two vias half a pitch either side of a ball's line, but one beside a single via
(awx/lattice_array.py: Array.gaps; one_sides.read_array).

  python3 tests/test_622_lattice_line_either_side.py

1. its lattice has two lines there, one a hair either side of the ball's line; an array with room for a track between them has the ball's line alone;
2. read by the one search: a via shuts the ball's line and the line on its own side, and leaves the other open; with a via on both sides all are shut -- so each
   two of them, a track and a via, agree by themselves;
3. every track so allowed keeps its clearance from the via, measured;
4. a strap between two balls of one net goes straight with no via beside it, along the line on the other side of one via, and nowhere between two; as drawn it keeps
   its clearance.
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import one_sides as SI  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
RULES = dict(fan_track=0.1, track=0.1, clearance=0.1, via_size=0.5, via_drill=0.3, grid=0.025, hole_to_hole=0.25)
N = 5


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def array(pitch):
    nets = '\n'.join(f'  (net {r * N + c + 1} "B{r}{c}")' for r in range(N) for c in range(N))
    balls = '\n'.join(f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - 2) * pitch:.3f} {(r - 2) * pitch:.3f}) (size 0.33 0.33) (layers "F.Cu" "F.Mask") (net {r * N + c + 1} "B{r}{c}"))'
                      for r in range(N) for c in range(N))
    far = '\n'.join(f'    (pad "{r * N + c + 1}" smd rect (at 0 {(r * N + c) * 0.5:.2f}) (size 0.3 0.3) (layers "F.Cu") (net {r * N + c + 1} "B{r}{c}"))' for r in range(N) for c in range(N))
    text = f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at 10 10)
    (property "Reference" "U1" (at 0 -4) (layer "F.SilkS"))
{balls}
  )
  (footprint "t:R" (layer "F.Cu") (at 25 4)
    (property "Reference" "J1" (at 0 -2) (layer "F.SilkS"))
{far}
  )
  (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""
    with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(text)
        pcb = parse_kicad_pcb(path)
        R = RE.Array(pcb, 'U1', LAYERS, RULES, (25.0, 10.0))
        R.inner = [l_ for l_ in LAYERS if l_ != R.pad_layer]
        FL.prepare(R, pcb, LAYERS, RULES, {('U1', p.pad_number) for p in pcb.footprints['U1'].pads}, set(), 1.0)
    return R


R, wide = array(0.75), array(0.85)
b = R.ball['C3']
side = [round(R.X[k] - R.X[b[0]], 4) for k in (b[0] - 1, b[0] + 1)]
bar = 0.25 + 0.1 + 0.05
check('1. a line a hair either side of the ball\'s', R.m == 2 and not R.tight and side[0] == -side[1] and 0.375 + side[1] >= bar and side[1] < 0.06, (R.m, R.tight, side))
check('1. ...with room for a track between two vias, the ball\'s line alone', not any(0 < abs(x - wide.X[wide.ball['C3'][0]]) < 0.1 for x in wide.X), wide.X)
S = SI.read_array(R, LAYERS)
c = lambda i, j: i * S.nj + j         # noqa: E731
row = S.row['B.Cu']
# (a track down the ball's column, past the row of via places above its ball; the via places half a pitch to its left and right)
j = b[1] + R.m
L_, R_ = c(b[0] - R.m, j), c(b[0] + R.m, j)
check('2. (two places for a via half a pitch either side)', abs(S.xy(R_)[0] - S.xy(L_)[0] - 0.75) < 1e-9, (S.xy(L_), S.xy(R_)))
lines = {n: c(b[0] + d, j) for n, d in (('left', -1), ('ball', 0), ('right', 1))}
for what, vias in (('a via on the left', (L_,)), ('on the right', (R_,)), ('on both sides', (L_, R_))):
    for k, v in enumerate(vias):
        S.lay_on(('v', k), ([], v, 50 + k, S.shadow([], v)), 1, 1.0)
    got = {n for n, q in lines.items() if S.foes([(row, q)], None, 9)}
    # (...and asked from the via's side, with the track there)
    back = {n for n, q in lines.items() if any(row * S.n + q in set(S.shadow([], v)[0].tolist()) for v in vias)}
    want = {(L_,): {'left', 'ball'}, (R_,): {'ball', 'right'}, (L_, R_): {'left', 'ball', 'right'}}[vias]
    check(f'2. {what}: shut {sorted(want)}, no other', got == want == back, (got, back))
    near = [math.dist(S.xy(lines[n]), S.xy(v)) for n in lines if n not in got for v in vias]
    check(f'3. {what}: what is open keeps its clearance', all(d >= bar - 1e-9 for d in near), near)
    for k, v in enumerate(vias):
        S.lay_on(('v', k), ([], v, 50 + k, S.shadow([], v)), -1, 1.0)

# (C3 and the ball below it on one net)
R.sup[b] = R.sup[(b[0], b[1] + 2 * R.m)] = 99
at = [(b[0] + d, b[1] + R.m) for d in (-R.m, R.m)]
for what, vias in (('no via beside it', ()), ('one on the left', at[:1]), ('one on the right', at[1:]), ('one on either side', at)):
    way = FL.strap_way(R, b, 0, 1, dict.fromkeys(vias, 50))
    off = None if way is None else {q[0] - b[0] for q in way}
    check(f'4. a strap, {what}', off == [{0}, {1} if vias == at[:1] else {-1}, None][len(vias)], way)
    if way is None:
        continue
    st = FL.state(R)
    R.vias.update(dict.fromkeys(vias, '+50'))
    # (...drawn twice over: the field is drawn again round after round)
    first, tracks = ([t for t in FL.supply_copper(R, RULES, plan=({}, {b: (b[0], b[1] + 2 * R.m)}, []))[0] if t['net_id'] == 99] for _ in range(2))
    FL.restore(R, st)
    ends = [q for t in tracks for q in (t['start'], t['end'])]
    pts = [(t['start'][0] + k / 20 * (t['end'][0] - t['start'][0]), t['start'][1] + k / 20 * (t['end'][1] - t['start'][1])) for t in tracks for k in range(21)]
    check(f'4. ...drawn from ball to ball, clear of it ({len(tracks)} tracks)', tuple(R.xy(b)) in ends and tuple(R.xy((b[0], b[1] + 2 * R.m))) in ends
          and all(math.dist(q, R.xy(v)) >= bar - 1e-9 for q in pts for v in vias) and tracks == first, tracks)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
