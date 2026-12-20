#!/usr/bin/env python3
"""A field laid again where it walls leaves every ball its copper (awx/lattice_ends.py: carry_over, rematch).

  python3 tests/test_622_lattice_rematch_served.py

A lesson rules a via site out for the net whose via the field drew there (`ban`). The round laid again where it walls
puts the field before on the array as now prepared (carry_over): the item whose site the lesson took is matched again.
Matched by the first chain of moves that ends on a free site, it took a neighbour's site and others were moved in
turn -- two of them to places a via's spacing apart, where the supply's plan can stand one via only: a ball was left
with no via and no strap, and the field was laid with it.

On a 6 x 6 ball array, every ball its own net, with pads on the far face that shut some via sites and some balls'
own pads to a via (so the sites are scarce, as under an array full of lanes), each site an item keeps is ruled out
in turn and the field before carried over:

1. (the fixture) the bare array serves every ball but those it cuts off itself, and some site's lesson asks an item
   to move;
2. after the carry-over every item has its place and no ball is cut off that the bare array serves -- for every
   site ruled out.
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

_rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.5, via_drill=0.3, fan_track=0.1, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.1, 'track': 0.1, 'via_size': 0.5, 'via_drill': 0.3, 'fan_track': 0.1, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, X0, Y0 = 6, 0.8, 10.0, 10.0
# pads on the far face: on via sites between four balls (column, row of the site's upper left ball) ...
SHUT_SITES = [(0, 0), (0, 2), (1, 0), (1, 1), (1, 3), (1, 4), (2, 1), (2, 3), (3, 0), (4, 1), (4, 4)]
# ...and under balls (column, row)
SHUT_BALLS = [(0, 0), (0, 2), (1, 1), (1, 3), (2, 0), (2, 1), (2, 2), (2, 4), (3, 0), (3, 1), (3, 2), (3, 3), (3, 4),
              (3, 5), (5, 0), (5, 4)]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board():
    num = {f'S{i}': i + 1 for i in range(N * N)}
    blk = N * N + 1
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Mask") (net {num[f"S{i}"]} "S{i}"))' for i in range(N * N))
    far = '\n'.join(f'    (pad "{i}" smd rect (at {(i % 10) * 1.0:.3f} {(i // 10) * 1.0:.3f}) (size 0.5 0.5) '
                    f'(layers "F.Cu" "F.Mask") (net {num[f"S{i}"]} "S{i}"))' for i in range(N * N))
    pts = [((i + 0.5) * PITCH, (j + 0.5) * PITCH) for i, j in SHUT_SITES] + [(i * PITCH, j * PITCH) for i, j in SHUT_BALLS]
    shut = '\n'.join(f'  (footprint "t:P" (layer "B.Cu") (at {X0 + x:.3f} {Y0 + y:.3f})\n'
                     f'    (property "Reference" "B{k}" (at 0 -1) (layer "B.SilkS"))\n'
                     f'    (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "B.Cu" "B.Mask") (net {blk} "BLK")))'
                     for k, (x, y) in enumerate(pts))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items()) + f'\n  (net {blk} "BLK")'
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at {X0} {Y0})
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
{shut}
  (footprint "t:TP" (layer "F.Cu") (at 30 10)
    (property "Reference" "J1" (at 0 -1) (layer "F.SilkS"))
{far}
  )
  (gr_rect (start 0 0) (end 50 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board())
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)


def prepared(ban=None):
    R = RE.Array(pcb, 'U1', LAYERS, RULES, (30.0, 12.0))
    if ban:
        RE.leave_sites([R], ban)
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, set(), set(), 1.0)
    return R


R0 = prepared()
before = FL.state(R0)
cut0 = FL.unserved(R0) - R0.un0
moved, cut_off = 0, []
for site, item in sorted(R0.resv.match.items()):
    # (the lesson: this site left to another net's via alone)
    ban = {tuple(round(v, 3) for v in R0.xy(site)): next(n for n in sorted(pcb.nets) if n and n != item[0])}
    R = prepared(ban)
    with contextlib.redirect_stdout(io.StringIO()):
        new, _gone, left = FL.carry_over(R, before, ban)
    moved += bool(new)
    cut = sorted(FL.unserved(R) - R.un0)
    if left or cut:
        cut_off.append((site, item, left, cut))

check('1. (the fixture) the bare array serves every ball it does not cut off itself, and the sites are scarce: an item '
      'has its place in every lesson\'s array, and some lesson asks one to move',
      not cut0 and len(R0.resv.match) >= 30 and moved >= 10, (sorted(cut0), len(R0.resv.match), moved))
check('2. carried over with a site ruled out, every item has its place and no ball the bare array serves is cut off '
      '-- whichever site', not cut_off,
      [f'site {s_}, the item {i_}: ' + (f'unmatched {l_}' if l_ else f'matched again, ball(s) {c_} left no copper')
       for s_, i_, l_, c_ in cut_off][:4])

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
if BAD:
    print(f'FAILED: {len(BAD)}')
    sys.exit(1)
