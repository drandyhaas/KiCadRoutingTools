#!/usr/bin/env python3
"""A ball that all of the field's copper shuts in has a lesson like one the bus's copper walls in (awx/group_ends.py shut_in, field_walls).

  python3 tests/test_622_ball_shut_in.py

The field asks which balls it walls in by the copper no later step moves: the bus's, the poured nets', the vias on an array's sites. What other nets' copper closes was left to the later steps to
open, and they did not: every net that ended open on a finished bus board had such a ball. Every net's copper is a wall now, in the ball's own view.

On a 5 x 5 ball array, the middle ball's net with a pad elsewhere, a via of another net on each of the four sites round it, too wide for a track to pass between two:
1. it is shut in, and has the lesson of the fewest vias: one of the four sites left to its own net;
2. with three of them it is not named; nor on a board that had all four before the field;
3. a ball of a poured net is its pour's, and not named here."""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d))
os.environ.pop('AWX_RULES', None)
import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.1, track=0.12, via_size=0.45, via_drill=0.2, fan_track=0.12, hole_to_hole=0.25, source='test'))
import group_ends as ge  # noqa: E402
import route_bus as rb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD = []
N, PITCH, X0, Y0 = 5, 0.8, 14.0, 14.0
C = (X0 + 2 * PITCH, Y0 + 2 * PITCH)
SITES = [(C[0] + a, C[1] + b) for a in (-0.4, 0.4) for b in (-0.4, 0.4)]


def check(what, ok, got=None):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(copper='', pour=''):
    names = ['SIG', 'E'] + [f'B{i}' for i in range(N * N)]
    num = {n: i + 1 for i, n in enumerate(names)}
    net = lambda i: 'SIG' if i == N * N // 2 else f'B{i}'            # noqa: E731
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {num[net(i)]} "{net(i)}"))' for i in range(N * N))
    zone = f'''  (zone (net {num['SIG']}) (net_name "SIG") (layer "In2.Cu") (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.1) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
    (polygon (pts (xy 1 1) (xy 44 1) (xy 44 31) (xy 1 31))))
''' if pour else ''
    return f'''(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
''' + '\n'.join(f'  (net {i} "{n}")' for n, i in num.items()) + f'''
  (footprint "t:A" (layer "F.Cu") (at {X0} {Y0}) (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
  (footprint "t:R" (layer "F.Cu") (at 30 16) (property "Reference" "R1" (at 0 -2) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net {num['SIG']} "SIG"))
    (pad "2" smd rect (at 1 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net {num['E']} "E"))
  )
{zone}{copper.format(**num)}
  (gr_rect (start 0 0) (end 45 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
'''


RING = [f'  (via (at {x} {y}) (size 0.6) (drill 0.2) (layers "F.Cu" "B.Cu") (net {{B{i}}}))\n' for i, (x, y) in zip((6, 16, 8, 18), SITES)]
with tempfile.TemporaryDirectory() as td:
    def read(name, *a, **k):
        path = os.path.join(td, name + '.kicad_pcb')
        with open(path, 'w') as f:
            f.write(board(*a, **k))
        with contextlib.redirect_stdout(io.StringIO()):
            return path, parse_kicad_pcb(path)
    (bare_p, bare), (shut_p, shut), (free_p, _f), (pour0_p, pour0), (pour_p, _p) = (
        read('bare'), read('shut', ''.join(RING)), read('free', ''.join(RING[1:])), read('pour0', pour=True), read('pour', ''.join(RING), pour=True))
    rung, bus = rb._cage_rung(shut), {'B0', 'B4'}
    with contextlib.redirect_stdout(io.StringIO()):
        got = {k: ge.field_walls(b, bp, p, ['U1'], bus) for k, (b, bp, p) in
               {'shut': (bare, bare_p, shut_p), 'free': (bare, bare_p, free_p), 'had': (shut, shut_p, shut_p), 'pour': (pour0, pour0_p, pour_p)}.items()}
    check('1. a ball that four vias shut in is named', ge.shut_in(bare, shut, ['U1'], bus, rung) == ['U1.12'], ge.shut_in(bare, shut, ['U1'], bus, rung))
    its = [g for g in got['shut'] if g[0] == 'U1.12']
    check('1. ...with the lesson of one of the four sites, left to its net', len(its) == 1 and its[0][1:3] == ('SIG', 'sites') and len(its[0][3]) == 1
          and any(abs(its[0][3][0][0] - x) < 1e-3 and abs(its[0][3][0][1] - y) < 1e-3 for x, y in SITES), got['shut'])
    check('2. with one of them gone it is not', not [g for g in got['free'] if g[0] == 'U1.12'], got['free'])
    check('2. ...nor where the board came so', not [g for g in got['had'] if g[0] == 'U1.12'], got['had'])
    check('3. a poured net\'s ball is its pour\'s', not [g for g in got['pour'] if g[0] == 'U1.12' and g[2] == 'sites' or g[0] == 'U1.12' and 'all of the field' in str(g[3])], got['pour'])
print('PASS' if not BAD else f'{len(BAD)} FAILURE(S)')
sys.exit(1 if BAD else 0)
