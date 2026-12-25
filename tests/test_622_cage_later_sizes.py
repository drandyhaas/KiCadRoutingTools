#!/usr/bin/env python3
"""A pad is walled in where no later step gets out, at the sizes a later step draws (awx/route_bus.py _cage_rung).

  python3 tests/test_622_cage_later_sizes.py

route.py's last retry of a net narrows its track to the fab floor of the board's layer count, 0.0889 mm at four layers and more; the fab ladder's last rung has 0.0762. Asked
at that, a supply ball between two lanes had a way out by a door that no later step could pass: the bus step passed its board as clean, and the net shipped open.

One pad between two lanes, a lane beneath it on every other layer, the corridor closed at one end and pinched at the other to a door of D mm, its middle 0.02 mm off the grid:
1. D = 0.272: a track of 0.0762 at 0.09 clearance passes it on the grid and one of 0.0889 does not: the pad is walled at the sizes the grade and the remedies ask at;
2. D = 0.32: it is free at them."""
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

_rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1, hole_to_hole=0.25, source='test'))
import fab_tiers as ft  # noqa: E402
import route_bus as rb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD = []


def check(what, ok, got=None):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(D):
    seg = lambda a, b, L, n: f'  (segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.1) (layer "{L}") (net {n}))\n'       # noqa: E731
    lo, hi = 10.02 - D / 2 - 0.05, 10.02 + D / 2 + 0.05
    walls = seg((9, 9.65), (25, 9.65), 'F.Cu', 2) + seg((9, 10.35), (25, 10.35), 'F.Cu', 3) + seg((9, 9.65), (9, 10.2), 'F.Cu', 2) \
        + seg((25, 9.65), (25, lo), 'F.Cu', 2) + seg((25, 10.35), (25, hi), 'F.Cu', 3) + ''.join(seg((8, 10), (26, 10), L, 2) for L in ('In1.Cu', 'In2.Cu', 'B.Cu'))
    part = lambda ref, x: f'''  (footprint "t:{ref}" (layer "F.Cu") (at {x} 10) (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.2 0.2) (layers "F.Cu" "F.Mask") (net 1 "SIG")))
'''        # noqa: E731
    return f'''(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "") (net 1 "SIG") (net 2 "B1") (net 3 "B2")
{part('U1', 12)}{part('R1', 30)}{walls}  (gr_rect (start 0 0) (end 40 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
'''


with tempfile.TemporaryDirectory() as td:
    def caged(D, rung=None):
        path = os.path.join(td, f'd{D}.kicad_pcb')
        with open(path, 'w') as f:
            f.write(board(D))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        return rb._caged_on(pcb, {'U1': ['1']}, {2, 3}, rung or rb._cage_rung(pcb))
    last = ft.escalation_rungs(4)[-1]
    check('1. LIVENESS: a track of the ladder\'s last rung passes the door', caged(0.272, (last['track_width'], last['via_diameter'], last['clearance'])) == [])
    check('1. the pad is walled: no later step passes it', caged(0.272) == ['U1.1'])
    check('2. with a door of 0.32 mm it is free', caged(0.32) == [])
print('PASS' if not BAD else f'{len(BAD)} FAILURE(S)')
sys.exit(1 if BAD else 0)
