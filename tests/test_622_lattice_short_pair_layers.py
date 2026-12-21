#!/usr/bin/env python3
"""A pair too short for a change of layer has its two ends brought onto one layer (awx/lattice_ends.py: solve_pair's
pair_fix, short_two).

  python3 tests/test_622_lattice_short_pair_layers.py

Between two ball arrays whose rims stand nearer than a change of layer needs a place (short_len), a lane's two ends on
two layers have no room for the change between them, and the lanes' route lays no plan for it. A single lane's end is
brought to its other end's layer by the passes, one end laid again. A pair's cannot be: one leg laid again alone parts
the pair, and the pairs' repair took a pair only for its legs apart, a blocked front, a part between its exits or its
hands -- so a pair whose first end took the pads' layer, and whose second could only leave on another, kept its two
layers, and the bus was laid without it.

On a board made for it -- two ball arrays at 0.8 mm, 3.0 mm between their rims; a pair of balls three rows inside
the source, ringed on the pads' layer by another net's track (its via places inside the ring); the pair's balls at the
destination on its row facing the source -- the bus's capture is taken as the bus step takes it and the group's ends
are found on it. The destination's end, laid first, takes the pads' layer; the source's can only leave on another:

1. the fixture is the case: the two rims stand nearer than a pair's change of layer needs;
2. the pair leaves the source on a layer other than the pads' (the ring leaves it no other way);
3. the pair's two ends stand on ONE layer: at the destination too, its legs take the layer they leave the source on;
4. the pair is one lane at each end -- both legs on one layer there -- and every net of the bus has both ends.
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
N, PITCH = 6, 0.8                       # each array: N x N balls
UX, UY = 10.0, 15.0                     # the source's middle
GAP = 4.6                               # between the two arrays' outer rows: 3.0 mm between their rims
DX = UX + (N - 1) * PITCH + GAP         # the destination's middle
# net -> (its ball (column, row) at the source, at the destination)
BUS = {'B_P': ((2, 2), (0, 2)), 'B_N': ((2, 3), (0, 3))}
PAIR = ('B_P', 'B_N')
RULE = ['--clearance-ceiling', '0.1', '--fanout-track-width', '0.1', '--track-width', '0.1', '--via-drill', '0.2',
        '--via-size', '0.45']
RULES = {'clearance': 0.1, 'track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.1, 'grid': 0.025}


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def ball_xy(mid_x, c, r):
    return mid_x + (c - (N - 1) / 2) * PITCH, UY + (r - (N - 1) / 2) * PITCH


def board():
    """the board as text: the source U1 and the destination U2, both on the front; round the pair's two balls at the
    source, on F.Cu, a ring of another net's track (X1, its pads far off) inside the array, the via places in it"""
    names = list(BUS) + ['X1']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731

    def array(ref, mid_x, k):
        ball_net = {v[k]: nm for nm, v in BUS.items()}
        balls = '\n'.join(
            f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} '
            f'{(r - (N - 1) / 2) * PITCH:.3f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask" "F.Paste") '
            f'{net(ball_net.get((c, r)))})' for r in range(N) for c in range(N))
        return f'''  (footprint "t:BGA" (layer "F.Cu") (at {mid_x} {UY})
    (property "Reference" "{ref}" (at 0 -4) (layer "F.SilkS"))
{balls}
  )'''
    # (the ring: halfway between the balls, round columns 1-3 and rows 1-4 -- the pair's balls and six via places)
    (x0, y0), (x1, y1) = ball_xy(UX, 0, 0), ball_xy(UX, 4, 5)
    x0, y0, x1, y1 = x0 + PITCH / 2, y0 + PITCH / 2, x1 - PITCH / 2, y1 - PITCH / 2
    ring = '\n'.join(f'  (segment (start {a[0]:.3f} {a[1]:.3f}) (end {b[0]:.3f} {b[1]:.3f}) (width 0.1) (layer "F.Cu") '
                     f'{net("X1")})' for a, b in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)),
                                                  ((x0, y1), (x0, y0))))
    tp = lambda ref, x: (f'''  (footprint "t:TP" (layer "F.Cu") (at {x} 3)
    (property "Reference" "{ref}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") {net("X1")})
  )''')                                                                          # noqa: E731
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
{array('U1', UX, 0)}
{array('U2', DX, 1)}
{tp('TP1', 3)}
{tp('TP2', 27)}
{ring}
  (gr_rect (start 0 0) (end 30 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def step(argv, env, what, want):
    """a step of the bus step run as it runs it: its exit 0 and the file it must leave, else a BROKEN TEST"""
    r = subprocess.run([sys.executable, '-X', 'utf8'] + argv, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', env=env, timeout=900)
    if r.returncode != 0 or not os.path.isfile(want) or not os.path.getsize(want):
        raise SystemExit(f'BROKEN TEST: {what} left no result (exit {r.returncode})\n'
                         + ((r.stdout or '') + (r.stderr or ''))[-2500:])
    return evidence(want, what), (r.stdout or '') + (r.stderr or '')


with tempfile.TemporaryDirectory() as td:
    inp, caps, grp = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'caps'), os.path.join(td, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(board())
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    # (the bus's capture, as the step launches each bus's: negotiated_buses' job)
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'U2',
          '--rounds', '1', '--json-out', os.path.join(td, 'bus.json'), '--inproc'] + RULE,
         {**env, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'U2.ends.pkl'))
    # (...and the group's ends on it, on the lattice)
    _g, said = step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'],
                    {**env, 'GROUP_ENDS_LATTICE': '1'}, 'the group\'s ends', os.path.join(grp, 'group.json'))
    with open(os.path.join(grp, 'group.json')) as fh:
        plan = json.load(fh)['buses']['U2']['plan']
    if 'PAIR OF ARRAYS' not in said:
        raise SystemExit('BROKEN TEST: the group\'s ends were not found as one bus between two arrays (solve_pair)\n'
                         + said[-2000:])

    import lattice_ends as FL
    gap = (DX - (N - 1) / 2 * PITCH - 2 * PITCH / 2) - (UX + (N - 1) / 2 * PITCH + 2 * PITCH / 2)
    check('1. the fixture: the two rims stand nearer than a pair\'s change of layer needs',
          gap < FL.short_len(RULES, True), (round(gap, 3), round(FL.short_len(RULES, True), 3)))
    tl = {nm: plan['tooth_layer'].get(nm) for nm in PAIR}
    dl = {nm: plan['dest_layer'].get(nm) for nm in PAIR}
    check('2. the pair leaves the source on a layer other than the pads\' -- the ring shuts it',
          all(tl[nm] not in (None, 'F.Cu') for nm in PAIR) or (int(plan.get('chi') or 1) < 0
                                                               and all(tl[nm] not in (None, 'B.Cu') for nm in PAIR)),
          dict(tooth=tl, chi=plan.get('chi')))
    check('3. the pair\'s two ends stand on ONE layer: at the destination its legs take the layer they leave the source '
          'on', all(tl[nm] is not None and tl[nm] == dl[nm] for nm in PAIR), dict(tooth=tl, berth=dl))
    check('4. the pair is one lane at each end -- both legs on one layer there -- and every net of the bus has both ends',
          len(set(tl.values())) == 1 and len(set(dl.values())) == 1 and sorted(plan['nets']) == sorted(BUS),
          dict(tooth=tl, berth=dl, nets=plan.get('nets')))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
