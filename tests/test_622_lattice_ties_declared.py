#!/usr/bin/env python3
"""A via the group's ends lay under solder on the site of a tie is declared like any other (awx/lattice_group.py: _solve; awx/lattice_ends.py:
declare_under_solder).

  python3 tests/test_622_lattice_ties_declared.py

A destination ball with a pad of its own net beneath it on the other face is tied to it by a via in the ball. Its site stands as a via on the board the
arrays are read from, so that every other lane goes round it, and the ball's own lane may take it. The step declares each via it laid under solder
filled and capped, as against the vias the board came with -- and compared with the board that carries the stand-ins, so a via laid right on one
counted as the board's own and was left undeclared. On two arrays, one net with a pad beneath its ball, run as the bus step runs them:

1. the field carries a via of that net in the ball, and the board it began from none;
2. every via the step laid under solder is declared, that one too;
3. the witness: a via the board came with in another net's ball is left as it came.
"""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.environ.get('TIES_ROOT') or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AWX = os.path.join(ROOT, 'awx')
sys.path[:0] = [AWX, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import fab_notes  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 6, 0.8
BUS = {f'S{i}': (5 - i % 2, i) for i in range(6)}           # (net -> its ball (column, row) at U1; at U2 the column across)
TIED, OWN = 'S2', 'G0'                                      # (the net with a pad beneath its ball at U2; one whose ball the board came with a via in)
RULE = ['--clearance-ceiling', '0.1', '--fanout-track-width', '0.1', '--track-width', '0.1', '--via-drill', '0.2', '--via-size', '0.45']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def at(cx, c, r):
    return cx + (c - (N - 1) / 2) * PITCH, 15 + (r - (N - 1) / 2) * PITCH


def board():
    nets = [*BUS, OWN]
    num = {n: i + 1 for i, n in enumerate(nets)}
    tag = lambda n: f'(net {num[n]} "{n}")' if n else ''            # noqa: E731

    def array(ref, cx, of):
        balls = '\n'.join(f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {at(0, c, r)[0]:.3f} {at(0, c, r)[1] - 15:.3f}) (size 0.4 0.4) '
                          f'(layers "F.Cu" "F.Mask" "F.Paste") {tag(of.get((c, r)))})' for r in range(N) for c in range(N))
        return f'  (footprint "t:BGA" (layer "F.Cu") (at {cx} 15)\n    (property "Reference" "{ref}" (at 0 -4) (layer "F.SilkS"))\n{balls}\n  )'
    a = {b: n for n, b in BUS.items()}
    b = {(N - 1 - c, r): n for n, (c, r) in BUS.items()}
    b[4, 4] = OWN
    x, y = at(22, N - 1 - BUS[TIED][0], BUS[TIED][1])
    gx, gy = at(22, 4, 4)
    names = '\n'.join(f'  (net {i} "{n}")' for n, i in num.items())
    return f"""(kicad_pcb (version 20260206) (generator "test") (generator_version "10.0")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (1 "F.Mask" user) (3 "B.Mask" user) (13 "F.Paste" user) (15 "B.Paste" user) (5 "F.SilkS" user) (7 "B.SilkS" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{names}
{array('U1', 10, a)}
{array('U2', 22, b)}
  (footprint "t:R" (layer "B.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "R1" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "B.Cu" "B.Mask" "B.Paste") {tag(TIED)})
    (pad "2" smd rect (at 1.4 0) (size 0.5 0.5) (layers "B.Cu" "B.Mask" "B.Paste") {tag(OWN)})
  )
  (via (at {gx:.3f} {gy:.3f}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") {tag(OWN).replace(f' "{OWN}"', '')})
  (gr_rect (start 0 0) (end 34 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def step(argv, env, what, want):
    r = subprocess.run([sys.executable, '-X', 'utf8'] + argv, capture_output=True, text=True, encoding='utf-8', errors='replace', env=env, timeout=900)
    if r.returncode != 0 or not os.path.isfile(want) or not os.path.getsize(want):
        raise SystemExit(f'BROKEN TEST: {what} left no result (exit {r.returncode})\n' + ((r.stdout or '') + (r.stderr or ''))[-2500:])
    return evidence(want, what)


def quiet(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


with tempfile.TemporaryDirectory() as td:
    inp, caps, grp = (os.path.join(td, x) for x in ('in.kicad_pcb', 'caps', 'group'))
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(board())
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1', GROUP_ENDS_LATTICE='1')
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'U2', '--rounds', '1', '--json-out',
          os.path.join(td, 'bus.json'), '--inproc'] + RULE, {**env, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'U2.ends.pkl'))
    step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, 'the group\'s ends', os.path.join(grp, 'group.json'))
    was, fld = quiet(inp), quiet(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the field'))
name = {i: n.name for i, n in fld.nets.items()}
ball = next(p for p in fld.footprints['U2'].pads if p.net_name == TIED)
in_it = lambda pcb: [v for v in pcb.vias if pcb.nets[v.net_id].name == TIED and math.hypot(v.x - ball.global_x, v.y - ball.global_y) <= 0.2]      # noqa: E731
check('1. a via of the tied net in its ball, none before', len(in_it(fld)) == 1 and not in_it(was), (len(in_it(fld)), len(in_it(was))))
stamps, rec = fab_notes.via_protection_stamps(fld.vias, fab_notes.via_snapshot(was.vias, was), fld)
check('2. every via laid under solder is declared, the tie\'s too', rec['count'] > 1 and not stamps, (rec['count'], [(name[v.net_id], round(v.x, 2), round(v.y, 2)) for v, _s in stamps]))
own = [v for v in fld.vias if name[v.net_id] == OWN and math.hypot(v.x - was.vias[0].x, v.y - was.vias[0].y) < 1e-3]
check('3. the witness: the via the board came with is left as it came', len(own) == 1 and own[0].tenting_attrs == was.vias[0].tenting_attrs, [v.tenting_attrs for v in own])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
