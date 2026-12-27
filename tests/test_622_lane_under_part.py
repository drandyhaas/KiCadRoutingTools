#!/usr/bin/env python3
"""A lane laid UNDER a part in front of its own (awx/one_search.py Through, awx/lattice_group.py): the group's ends come out of
it whole.

  python3 tests/test_622_lane_under_part.py

A group bus to two connectors, one behind the other: a lane to the far one goes under the near one on a layer it leaves
open, and its end is drawn on through the near part's lattice to its near face, an end of that part to the lanes' route.
The step that draws it handed back that end in place of what the field is worth: the state found by four processes read as
"not as its own process found it", was searched again, and the group's ends died comparing the rounds -- three buses of
one board with nothing routed.

On a ball array and two two-row connectors, the far one's pins behind the middle of the near one, the bus's capture taken
as the bus step takes it and the group's ends found on it:
1. the fixture is the case: a lane of the far connector ends at the near one;
2. the state put on the arrays is worth what its own process measured: it is not searched again, and what the field is
   worth is said in numbers;
3. every net has both its ends.
"""
import json
import os
import subprocess
import sys
import tempfile

try:
    import ortools  # noqa: F401  (the group's ends import CP-SAT)
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AWX = os.path.join(ROOT, 'awx')
sys.path.insert(0, AWX)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 6, 0.8                       # the array: N x N balls
ROWS, RP = 12, 0.6                      # the connector: ROWS pins a row, RP apart
PAD_L, PAD_W, ROW_GAP = 0.66, 0.3, 2.71
UX, UY, JX, JY = 10.0, 15.0, 22.0, 15.0
VIA, CLR, TRK = 0.45, 0.1, 0.1
JX2 = JX + 7.0                          # the connector behind it
# net -> (its ball (column, row) of the array, its pin (the connector, the row of it: 0 the near one, its place in the row))
BUS = {'S_A': ((5, 2), ('J2', 0, 5)), 'S_B': ((5, 3), ('J2', 0, 6)), 'S_C': ((5, 0), ('J1', 0, 1)), 'S_D': ((5, 5), ('J1', 0, 10))}
RULE = ['--clearance-ceiling', str(CLR), '--fanout-track-width', str(TRK), '--track-width', str(TRK), '--via-drill',
        '0.2', '--via-size', str(VIA)]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


# ---- the ends
def board():
    """the board as text: the array on the front, the two connectors on the back; GND poured on In1.Cu"""
    names = list(BUS) + ['GND']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    ball_net = {b: nm for nm, (b, _p) in BUS.items()}
    pin_net = {p: nm for nm, (_b, p) in BUS.items()}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    balls = '\n'.join(
        f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} '
        f'{(r - (N - 1) / 2) * PITCH:.3f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask" "F.Paste") '
        f'{net(ball_net.get((c, r)))})'
        for r in range(N) for c in range(N))
    pins = lambda ref: '\n'.join(                                            # noqa: E731
        f'    (pad "{2 * i + 1 + row}" smd rect (at {(-1 if row == 0 else 1) * ROW_GAP / 2:.3f} '
        f'{(i - (ROWS - 1) / 2) * RP:.3f}) (size {PAD_L} {PAD_W}) (layers "B.Cu" "B.Mask" "B.Paste") '
        f'{net(pin_net.get((ref, row, i)))})' for row in (0, 1) for i in range(ROWS))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    parts = '\n'.join(f"""  (footprint "t:CONN" (layer "B.Cu") (at {x} {JY})
    (property "Reference" "{ref}" (at 0 -6) (layer "B.SilkS"))
{pins(ref)}
  )""" for ref, x in (('J1', JX), ('J2', JX2)))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at {UX} {UY})
    (property "Reference" "U1" (at 0 -4) (layer "F.SilkS"))
{balls}
  )
{parts}
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29))))
  (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def step(argv, env, what, want):
    """a step of the bus step run as it runs it: its exit 0 and the file it must leave, else a BROKEN TEST"""
    r = subprocess.run([sys.executable, '-X', 'utf8'] + argv, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', env=env, timeout=900)
    if r.returncode != 0 or not os.path.isfile(want) or not os.path.getsize(want):
        raise SystemExit(f'BROKEN TEST: {what} left no result (exit {r.returncode})\n'
                         + ((r.stdout or '') + (r.stderr or ''))[-2500:])
    evidence(want, what)
    return r.stdout


with tempfile.TemporaryDirectory() as td:
    inp, caps, grp = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'caps'), os.path.join(td, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(board())
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'J1+J2',
          '--json-out', os.path.join(td, 'bus.json'), '--inproc'] + RULE,
         {**env, 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'J1_J2.ends.pkl'))
    said = step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, 'the group\'s ends',
                os.path.join(grp, 'group.json'))
    with open(os.path.join(grp, 'group.json')) as fh:
        plan = json.load(fh)['buses']['J1_J2']['plan']
    far = {nm for nm, (_b, p) in BUS.items() if p[0] == 'J2'}
    under = {nm for nm, at in (plan.get('ends_at') or {}).items() if nm in far}
    if not under:
        raise SystemExit(f'BROKEN TEST: no lane goes under the part in front: {plan.get("ends_at")}\n{said[-1500:]}')
    check('1. the fixture: a lane of the far connector ends at the near one', bool(under), plan.get('ends_at'))
    check('2. the state put on the arrays is worth what its own process measured', 'NOT AS ITS OWN PROCESS FOUND IT' not in said,
          [ln for ln in said.splitlines() if 'START' in ln])
    check('3. every net has both its ends', set(plan['nets']) == set(BUS) and all(plan['ends'][n][0] and plan['ends'][n][1] for n in BUS),
          plan['nets'])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
