#!/usr/bin/env python3
"""A walled pad is excused as joined by a pour only where the fill joins THAT pad to the REST of its net (awx/route_bus.py
plane_balls_grade `ask` -> `on_pour`, read by board_grade's excuse; served_by_pour).

  python3 tests/test_622_walled_pin_on_pour.py

The walls' grade names a pad no track reaches from; a pad joined to its net's pour needs no track, so the step's
grade excuses it. The excuse was read off the net -- "its net is poured, and the pad is not among the plane balls on
no pour" -- but the plane balls are the ARRAYS' balls: a row part's pin is never among them, so a connector's ground
pin on the outer layer, its ground poured on an inner layer only, with no via in it or beside it, was excused, and
shipped open. The fill is now asked of each pad named:

1. a connector's ground pin on the back, ground poured on an inner layer only, no via: NOT on its pour -- though its
   net is poured (the change detector: what the old reading took for joined);
2. the same pin with a via of its net beside it, a short track to it: on its pour;
3. a ground pin on the front, under a front pour of ground that no via joins to the ground inside: NOT joined to its net -- a scrap of pour with nothing on it but the pin
   asked (a ball's drop between two lanes on the ground's layer stood on 0.8 mm2 of it, was read as joined, and its net shipped open; the change detector);
4. ...with a via of its net through that pour: joined; and without one, where another pin stands on it that nobody asked about, joined by that one's way out;
5. a pin of a net with no pour: not on one;
6. only the pads asked are answered.

Needs KiCad's filler (kicad_exact_fill); exits 77 without it.
"""
import contextlib
import io
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.1, track=0.15, via_size=0.45, via_drill=0.2, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import route_bus as rb  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(path, via_in_pin):
    """four layers; J1 on the back (pins 1, 3 GND, pin 2 SIG), J2 on the front (pins 1, 3 GND); GND poured on In1.Cu over
    the whole board and on F.Cu under J2; with `via_in_pin`, a GND via at the end of a short track from J1's pin 1
    (a dog-bone), and one through the front pour beside J2"""
    U = lambda: str(uuid.uuid4())  # noqa: E731

    def zone(layer, pts):
        xy = ' '.join(f'(xy {x} {y})' for x, y in pts)
        return (f'  (zone (net 1) (net_name "GND") (layer "{layer}") (uuid "{U()}") (hatch edge 0.5) '
                f'(connect_pads yes (clearance 0.2)) (min_thickness 0.2) '
                f'(fill (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts {xy})))')
    via = (f'  (segment (start 10 10) (end 10 11.2) (width 0.2) (layer "B.Cu") (net 1) (uuid "{U()}"))\n'
           f'  (via (at 10 11.2) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 1) (uuid "{U()}"))\n'
           f'  (via (at 19 12.4) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 1) (uuid "{U()}"))') if via_in_pin else ''
    text = f'''(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")
  (general (thickness 1.6) (legacy_teardrops no))
  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user)
    (1 "F.Mask" user) (3 "B.Mask" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (net 1 "GND")
  (net 2 "SIG")
  (footprint "t:Conn3" (layer "B.Cu") (uuid "{U()}") (at 10 10)
    (property "Reference" "J1" (at 0 -2) (layer "B.SilkS") (uuid "{U()}"))
    (pad "1" smd rect (at 0 0) (size 0.6 1.2) (layers "B.Cu" "B.Mask") (net 1 "GND") (uuid "{U()}"))
    (pad "2" smd rect (at 1 0) (size 0.6 1.2) (layers "B.Cu" "B.Mask") (net 2 "SIG") (uuid "{U()}"))
    (pad "3" smd rect (at 2 0) (size 0.6 1.2) (layers "B.Cu" "B.Mask") (net 1 "GND") (uuid "{U()}"))
  )
  (footprint "t:Conn2" (layer "F.Cu") (uuid "{U()}") (at 20 10)
    (property "Reference" "J2" (at 0 -2) (layer "F.SilkS") (uuid "{U()}"))
    (pad "1" smd rect (at 0 0) (size 0.6 1.2) (layers "F.Cu" "F.Mask") (net 1 "GND") (uuid "{U()}"))
    (pad "2" smd rect (at 1 0) (size 0.6 1.2) (layers "F.Cu" "F.Mask") (net 2 "SIG") (uuid "{U()}"))
    (pad "3" smd rect (at 2 0) (size 0.6 1.2) (layers "F.Cu" "F.Mask") (net 1 "GND") (uuid "{U()}"))
  )
  (footprint "t:R" (layer "F.Cu") (uuid "{U()}") (at 25 20)
    (property "Reference" "R1" (at 0 -2) (layer "F.SilkS") (uuid "{U()}"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net 2 "SIG") (uuid "{U()}"))
  )
{via}
{zone("In1.Cu", [(2, 2), (30, 2), (30, 28), (2, 28)])}
{zone("F.Cu", [(18, 7), (23, 7), (23, 13), (18, 13)])}
  (gr_rect (start 2 2) (end 30 28) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "{U()}"))
)
'''
    with open(path, 'w') as f:
        f.write(text)


ASK = ('J1.1', 'J2.1', 'J2.2', 'J2.3')
# (the rule itself, on pieces given: the main piece, a scrap of the pads asked alone, a scrap with another's pad on it, a pad on no fill)
PIECES = [({'A.1', 'A.2'}, 50.0), ({'B.1', 'B.2'}, 0.8), ({'C.1', 'C.2'}, 0.8), ({'D.1'}, 0.0)]
check('0. of the main piece, a scrap, a scrap another pad stands on, a pad on no fill: the first and the third are joined',
      rb.served_by_pour(PIECES, {'A.1', 'B.1', 'B.2', 'C.1', 'D.1'}) == {'A.1', 'C.1'}, rb.served_by_pour(PIECES, {'A.1', 'B.1', 'B.2', 'C.1', 'D.1'}))
with tempfile.TemporaryDirectory() as td:
    got = {}
    for tag, v in (('bare', False), ('via', True)):
        path = os.path.join(td, f'{tag}.kicad_pcb')
        board(path, v)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            got[tag] = rb.plane_balls_grade(path, [], log=lambda *a: None, ask=ASK)
            one = rb.plane_balls_grade(path, [], log=lambda *a: None, ask=ASK[:3]) if tag == 'bare' else one
    if any(g.get('skipped') for g in got.values()):
        print(f'SKIP: no KiCad filler ({got["bare"].get("skipped") or got["via"].get("skipped")})')
        sys.exit(77)
    bare, via = set(got['bare']['on_pour']), set(got['via']['on_pour'])
    check('1. a back-side ground pin, ground poured inside only, no via: not on its pour', 'J1.1' not in bare,
          sorted(bare))
    check('2. ...with a via of its net beside it: on its pour', 'J1.1' in via, sorted(via))
    check('3. a front ground pin under a front ground pour that nothing joins to the ground inside: not joined to its net', 'J2.1' not in bare, sorted(bare))
    check('4. ...with a via through that pour: joined; with another pin on it that is not asked: joined', 'J2.1' in via and 'J2.1' in one['on_pour'], (sorted(via), one['on_pour']))
    check('5. a pin of a net with no pour: not on one', 'J2.2' not in bare | via, sorted(bare | via))
    check('6. only the pads asked are answered', (bare | via) <= set(ASK), sorted(bare | via))

print(f'{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
