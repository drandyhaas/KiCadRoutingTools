#!/usr/bin/env python3
"""A lesson's site is left to its net's via alone, and never opened (awx/lattice_array.py: Array.leave_to,
leave_sites; read by awx/lattice_group.py's arrays and awx/lattice_ends.py solve_pair).

  python3 tests/test_622_lattice_lesson_sites.py

A walled pad's or a cut supply island's lesson names sites to leave to its net's via alone (`ban` {(x, y): net}).
The lattice stamped such a site as that net's whatever it had read there itself, so a site the board's copper shut to
every net but one -- a ground capacitor's pad on the far face under the array -- was handed to the lesson's net: a
supply ball's drop via was laid on the capacitor's pad (pad and via 0.247 mm into each other). Now a lesson only
restricts. On an 4 x 4 ball array with a ground capacitor on the back, its ground pad on the site beside a supply
ball (VS):

1. the site under the capacitor's pad is ground's alone, as the array reads it: no supply via there;
2. a lesson leaving that site to VS shuts it to every net: not VS's (the pad is there), not ground's (the lesson);
3. read on by prepare, as the group's arrays are: the site is no VS place, and the VS ball's places are its other,
   open ones;
4. a lesson on an OPEN site leaves it to that net alone: its via may stand there, another net's may not;
5. a lesson on a site already that net's alone keeps it that net's;
6. a lesson on a site shut to every net (two nets' pads too near it) leaves it shut.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.path.basename(
    os.path.dirname(os.path.abspath(__file__))) == 'tests' else os.getcwd()
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.1, track=0.15, via_size=0.45, via_drill=0.2, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.1, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, X0, Y0 = 4, 0.8, 10.0, 10.0


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board():
    """a 4 x 4 ball array: ball 5 (row 1, col 1, at (10.8, 10.8)) on VS, the rest GND and a net each; on the back C1,
    its GND pad (turned 45 degrees, as a capacitor under an array stands) on the site NW of the VS ball (10.4, 10.4),
    its other pad on AUX; C2 with its pads on AUX and VS either side of the site SE of ball 10 (12.0, 12.0) -- two
    nets' copper too near it"""
    names = ['GND', 'VS', 'AUX'] + [f'U1_{i}' for i in range(N * N)]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    net_of = {i: ('VS' if i == 5 else 'GND' if i in (0, 6, 9, 15) else f'U1_{i}') for i in range(N * N)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.45 0.45) '
                      f'(layers "F.Cu" "F.Mask") (net {num[net_of[i]]} "{net_of[i]}"))' for i in range(N * N))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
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
  (footprint "t:C0201" (layer "B.Cu") (at 10.65 10.15 45)
    (property "Reference" "C1" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd roundrect (at -0.35 0 45) (size 0.46 0.4) (layers "B.Cu" "B.Mask") (roundrect_rratio 0.25) (net {num['GND']} "GND"))
    (pad "2" smd roundrect (at 0.35 0 45) (size 0.46 0.4) (layers "B.Cu" "B.Mask") (roundrect_rratio 0.25) (net {num['AUX']} "AUX"))
  )
  (footprint "t:C0201" (layer "B.Cu") (at 12.0 12.0)
    (property "Reference" "C2" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at -0.3 0) (size 0.3 0.3) (layers "B.Cu" "B.Mask") (net {num['AUX']} "AUX"))
    (pad "2" smd rect (at 0.3 0) (size 0.3 0.3) (layers "B.Cu" "B.Mask") (net {num['VS']} "VS"))
  )
  (footprint "t:TP" (layer "F.Cu") (at 30 20)
    (property "Reference" "TP1" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num['AUX']} "AUX"))
    (pad "2" smd rect (at 1 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num['VS']} "VS"))
    (pad "3" smd rect (at 2 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num['GND']} "GND"))
  )
  (gr_rect (start 0 0) (end 42 28) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def site(R, x, y):
    return min(((i, j) for i in range(R.ni) for j in range(R.nj)),
               key=lambda n: (R.xy(n)[0] - x) ** 2 + (R.xy(n)[1] - y) ** 2)


def opened(R, s, net):
    """a via of `net` may stand on site s, as the array reads it"""
    return s in R.site_ok or R.site_nets.get(s) == net


if not hasattr(RE, 'leave_sites'):
    check('lattice_array.leave_sites -- the lessons\' sites left to their net alone, restricting the site\'s own '
          'reading -- exists (this code stamps a lesson\'s net over what the site read: a via of that net on another '
          'net\'s pad)', False)
else:
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(board())
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
    net = {n.name: i for i, n in pcb.nets.items()}
    VS, GND, AUX = net['VS'], net['GND'], net['AUX']
    nw = (X0 + 0.4, Y0 + 0.4)

    def fresh():
        return RE.Array(pcb, 'U1', LAYERS, RULES, (30.0, 12.0))
    R = fresh()
    s_ = site(R, *nw)
    check('(the fixture) C1\'s ground pad stands within a via\'s reach of the site NW of the VS ball',
          abs(R.xy(s_)[0] - nw[0]) < 1e-6 and abs(R.xy(s_)[1] - nw[1]) < 1e-6
          and RE.pad_gap(next(p for p in pcb.footprints['C1'].pads if p.pad_number == '1'), R.xy(s_))
          < RULES['via_size'] / 2 + RULES['clearance'], R.xy(s_))
    check('1. the site under C1\'s ground pad is ground\'s alone: no VS via there',
          s_ not in R.site_ok and R.site_nets.get(s_) == GND and not opened(R, s_, VS), (s_ in R.site_ok, R.site_nets.get(s_)))
    RE.leave_sites([R], {nw: VS})
    check('2. a lesson leaving it to VS shuts it to VS (the pad is there)', not opened(R, s_, VS),
          (s_ in R.site_ok, R.site_nets.get(s_)))
    check('2. ...and to ground (the lesson)', not opened(R, s_, GND), R.site_nets.get(s_))
    bus_pads = set()
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, bus_pads, set(), 1.0)
    ball = R.ball['5']
    places = [s for s in FL.sites_of(R, ball) if R.valid(s, VS)]
    check('3. read on by prepare: the site is no VS place', not R.valid(s_, VS))
    check('3. ...the VS ball keeps its other, open places', bool(places) and s_ not in places, places)

    R = fresh()
    ne = site(R, X0 + 1.2, Y0 + 0.4)
    check('4. (the fixture) the site NE of the VS ball is open to every net', ne in R.site_ok)
    RE.leave_sites([R], {R.xy(ne): VS})
    check('4. a lesson on an open site leaves it to that net alone', opened(R, ne, VS) and not opened(R, ne, AUX),
          (ne in R.site_ok, R.site_nets.get(ne)))
    R = fresh()
    RE.leave_sites([R], {nw: GND})
    check('5. a lesson on a site already that net\'s alone keeps it that net\'s', opened(R, s_, GND)
          and not opened(R, s_, VS), R.site_nets.get(s_))
    R = fresh()
    se = site(R, 12.0, 12.0)
    shut = se not in R.site_ok and se not in R.site_nets
    check('6. (the fixture) the site between C2\'s two pads is shut to every net', shut,
          (se in R.site_ok, R.site_nets.get(se)))
    RE.leave_sites([R], {R.xy(se): VS})
    check('6. a lesson there leaves it shut', not opened(R, se, VS) and not opened(R, se, AUX),
          (se in R.site_ok, R.site_nets.get(se)))

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
if BAD:
    print(f'FAILED: {len(BAD)}')
    sys.exit(1)
