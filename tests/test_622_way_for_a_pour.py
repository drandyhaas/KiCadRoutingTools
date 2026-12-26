#!/usr/bin/env python3
"""A ball whose drop the field's runs shut off its pour is given a way for that pour (awx/group_ends.py off_pour, field_walls' lesson 'runs'; awx/lattice_array.py leave_ways).

  python3 tests/test_622_way_for_a_pour.py

A ground ball's drop on the ground's layer, a run of the bus on either side of it and another net's via above and below: the pour there is a scrap of a square millimetre, and with the bus's
copper round the ball on the other layers it has no other way. The field's lessons moved vias alone; none of these parts the two pieces, the runs do, and the net shipped open. The lesson is now a
way for the pour, straight across one run, on which no other net's track may stand when the field is laid again.

On a 5 x 5 ball array over a board-wide ground pour on In1.Cu:
1. the ball is named, its way on the pour's layer, across one of the two runs and no longer than the next column;
2. with that run on another layer the ball is not named; nor on a field whose other layers leave it a way out;
3. the lattice's points on that way are no track's any more, on that layer alone, and the search reads them so: no step leads there, and they are named (Side.kept)."""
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
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import one_search as OS  # noqa: E402
import one_sides  # noqa: E402
import route_bus as rb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD = []
RULES = {'clearance': 0.1, 'track': 0.12, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.12, 'hole_to_hole': 0.25, 'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, X0, Y0 = 5, 0.8, 14.0, 14.0
DROP = (15.2, 16.0)            # (the ground ball's, south-west of the ball in the middle)


def check(what, ok, got=None):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(copper=''):
    names = ['GND'] + [f'S{i}' for i in range(N * N)]
    num = {n: i + 1 for i, n in enumerate(names)}
    net = lambda i: 'GND' if i == N * N // 2 else f'S{i}'            # noqa: E731
    pads = lambda dx: '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {num[net(i)]} "{net(i)}"))'  # noqa: E731
                                for i in range(N * N))
    return f'''(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
''' + '\n'.join(f'  (net {i} "{n}")' for n, i in num.items()) + f'''
  (footprint "t:A" (layer "F.Cu") (at {X0} {Y0}) (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{pads(0)}
  )
  (footprint "t:B" (layer "F.Cu") (at 30 {Y0}) (property "Reference" "U2" (at 0 -2) (layer "F.SilkS"))
{pads(0)}
  )
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.1) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
    (polygon (pts (xy 1 1) (xy 44 1) (xy 44 31) (xy 1 31))))
{copper.format(**num)}
  (gr_rect (start 0 0) (end 45 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
'''


def seg(a, b, L, n):
    return f'  (segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.12) (layer "{L}") (net {{{n}}}))\n'


def via(p, n, size=0.45):
    return f'  (via (at {p[0]} {p[1]}) (size {size}) (drill 0.2) (layers "F.Cu" "B.Cu") (net {{{n}}}))\n'


x, y = DROP
BALL = (X0 + 2 * PITCH, Y0 + 2 * PITCH)
RING = [(x - 0.4, y - 1.2), (BALL[0] + 0.4, y - 1.2), (BALL[0] + 0.4, y + 0.4), (x - 0.4, y + 0.4), (x - 0.4, y - 1.2)]
OWN = via(DROP, 'GND') + seg(BALL, DROP, 'F.Cu', 'GND') + via((x, y - 0.8), 'S1') + via((x, y + 0.8), 'S2')
RUNS = {'west': seg((x - 0.4, 8), (x - 0.4, 24), 'In1.Cu', 'S3'), 'east': seg((x + 0.4, 8), (x + 0.4, 24), 'In1.Cu', 'S4')}
ROUND = ''.join(seg(a, b, L, 'S5') for L in ('F.Cu', 'In2.Cu', 'B.Cu') for a, b in zip(RING, RING[1:]))
with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
    def read(name, copper):
        path = os.path.join(td, name + '.kicad_pcb')
        with open(path, 'w') as f:
            f.write(board(copper))
        return parse_kicad_pcb(path)
    bare = read('bare', '')
    fields = {'shut': OWN + RUNS['west'] + RUNS['east'] + ROUND, 'open': OWN + RUNS['west'] + RUNS['east']}
    fields['one'] = OWN + ROUND + RUNS['east'] + RUNS['west'].replace('In1.Cu', 'In2.Cu')
    fields['other'] = OWN + ROUND + RUNS['west'] + RUNS['east'].replace('In1.Cu', 'In2.Cu')
    fields = {k: read(k, c) for k, c in fields.items()}
bus = {f'S{i}' for i in range(N * N)}


def off(f):
    fixed = {i for i, n in f.nets.items() if n.name in bus or n.name == 'GND'}
    return ge.off_pour(bare, f, ['U1', 'U2'], bus, set(), fixed, rb._cage_rung(f), rb._cage_reach(f, bus), rb._array_sites(f, ['U1', 'U2']))


got = off(fields['shut'])
way = got[0][2] if got else None
check('1. the ground ball is named, and it alone', [g[:2] for g in got] == [('U1.12', 'GND')], got)
pts = way[1] if way else [(0, 0)]
check('1. ...its way on the layer of the pour, straight across one of the two runs', way and way[0] == 'In1.Cu' and len(pts) == 2 and abs(pts[0][1] - pts[1][1]) < 0.05
      and sum(min(p[0] for p in pts) < r < max(p[0] for p in pts) for r in (x - 0.4, x + 0.4)) == 1 and abs(pts[0][0] - pts[1][0]) < 0.8, way)
check('2. with either run on another layer it is joined by the other side', off(fields['one']) == [] and off(fields['other']) == [], (off(fields['one']), off(fields['other'])))
check('2. with a way out on the other layers it is not walled in, and not named', off(fields['open']) == [], off(fields['open']))

with contextlib.redirect_stdout(io.StringIO()):
    R = RE.Array(bare, 'U1', LAYERS, RULES, (32.0, 15.6))
    R.inner = ['In1.Cu', 'In2.Cu', 'B.Cu']
    FL.prepare(R, bare, LAYERS, RULES, set(), set(), 1.0)
was = {L: set(ps) for L, ps in R.free.items()}
RE.leave_ways([R], {(15.2, 15.6): 1, (pts[0], pts[1], 'In1.Cu', way[2] if way else 0.2): 1})
gone = {L: was[L] - R.free[L] for L in was}
S = one_sides.read_array(R, LAYERS)
on = [R.xy(p) for p in gone['In1.Cu']]
check('3. the points on that way are shut, a run past it with them, on that layer alone', on and all(abs(q[1] - pts[0][1]) < way[2] for q in on) and not any(g for L, g in gone.items() if L != 'In1.Cu')
      and any(abs(q[0] - r) < 0.01 for q in on for r in (x - 0.4, x + 0.4)), on)
row = S.row['In1.Cu']
into = [S.go[k, row, i - a, j - b] for k, (a, b) in enumerate(OS.WAYS) for i, j in gone['In1.Cu'] if 0 <= i - a < S.ni and 0 <= j - b < S.nj]
check('3. ...no step of the search leads to one, and it knows them', all(v >= OS.SHUT for v in into) and S.kept == {(row, i * S.nj + j) for i, j in gone['In1.Cu']}, (min(into, default=None), S.kept))
print('PASS' if not BAD else f'{len(BAD)} FAILURE(S)')
sys.exit(1 if BAD else 0)
