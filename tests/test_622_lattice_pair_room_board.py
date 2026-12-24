#!/usr/bin/env python3
"""A pair's ends at a connector of one row of pins, a capacitor in front of its pins (awx/one_search.py).

  python3 tests/test_622_lattice_pair_room_board.py

A part with one row of pins is a row part, laid by a lattice of its own (lattice_array.pin_rows), and for such a part no
other part is moved aside (test_622_lattice_row_part_unmoved.py). So the ends are found on the board as it is: a pair whose
two lines a capacitor stands across, 0.8 mm past the pins, takes what room there is before it, both legs alike, and goes on
beside itself on another layer.

On a board made for it -- a ball array and, on the far face, a connector with one row of pins 0.4 mm in pitch, with a
pair and two single nets of the array's; the capacitor, and a part close behind it -- the bus's capture is taken as the
bus step takes it and the group's ends are found on it:

1. the fixture is the case: the capacitor stands across the pair's lines, and nothing moves it;
2. both legs come out toward the source on one layer, side by side, nearer one another than two pitches of the pins;
3. no copper of the pair at the connector stands nearer the capacitor than the clearance;
4. every net of the bus has both ends.
"""
import contextlib
import io
import json
import math
import os
import pickle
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
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 6, 0.8                       # the array: N x N balls
ROWS, RP = 12, 0.4                      # the connector: ROWS pins a row, RP apart
PAD_L, PAD_W, ROW_GAP = 0.66, 0.23, 2.71
UX, UY, JX, JY = 10.0, 15.0, 22.0, 15.0
# net -> (its ball (column, row) of the array, its pin (row of the connector: 0 the near one, its place in the row))
BUS = {'S0': ((4, 2), (0, 5)), 'S1': ((5, 3), (0, 6)), 'B_P': ((5, 4), (0, 8)), 'B_N': ((5, 5), (0, 9))}
PAIR = ('B_P', 'B_N')
RULE = ['--clearance-ceiling', '0.1', '--fanout-track-width', '0.1', '--track-width', '0.1', '--via-drill', '0.2',
        '--via-size', '0.45']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pin_xy(row, i):
    return (JX + (-1 if row == 0 else 1) * ROW_GAP / 2, JY + (i - (ROWS - 1) / 2) * RP)


EXIT_X = pin_xy(0, 0)[0] - PAD_L / 2 - RP / 2       # the near row's stubs' ends: half a pitch past its pads' outer ends


def board():
    """the board as text: the array on the front, the connector on the back; C1 a capacitor whose near pad stands
    across the pair's two lines 0.8 mm past their stubs' ends, and TP4 (no passive: never moved) close behind it"""
    names = list(BUS) + ['X1', 'P1', 'P2']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    ball_net = {b: nm for nm, (b, _p) in BUS.items()}
    pin_net = {p: nm for nm, (_b, p) in BUS.items()}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    balls = '\n'.join(
        f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} {(r - (N - 1) / 2) * PITCH:.3f}) '
        f'(size 0.4 0.4) (layers "F.Cu" "F.Mask" "F.Paste") {net(ball_net.get((c, r)))})'
        for r in range(N) for c in range(N))
    pins = '\n'.join(
        f'    (pad "{2 * i + 1 + row}" smd rect (at {pin_xy(row, i)[0] - JX:.3f} {pin_xy(row, i)[1] - JY:.3f}) '
        f'(size {PAD_L} {PAD_W}) (layers "B.Cu" "B.Mask" "B.Paste") {net(pin_net.get((row, i)))})'
        for row in (0,) for i in range(ROWS))
    yb = (pin_xy(*BUS[PAIR[0]][1])[1] + pin_xy(*BUS[PAIR[1]][1])[1]) / 2
    cx = EXIT_X - 0.8 - 0.27 - 0.51
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())

    def tp(ref, x, y, w, h, nm, more=''):
        return f'''  (footprint "t:TP" (layer "B.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "{ref}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size {w} {h}) (layers "B.Cu" "B.Mask") {net(nm)}){more}
  )'''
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
  (footprint "t:CONN" (layer "B.Cu") (at {JX} {JY})
    (property "Reference" "J1" (at 0 -4) (layer "B.SilkS"))
{pins}
  )
  (footprint "t:C_0402" (layer "B.Cu") (at {cx:.3f} {yb + 0.1:.3f})
    (property "Reference" "C1" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0.51 0) (size 0.54 0.64) (layers "B.Cu" "B.Mask" "B.Paste") {net('P1')})
    (pad "2" smd rect (at -0.51 0) (size 0.54 0.64) (layers "B.Cu" "B.Mask" "B.Paste") {net('P2')})
  )
{tp('TP4', cx - 0.51 - 0.27 - 0.15 - 0.4, yb + 0.1, 0.8, 2.4, 'X1')}
{tp('TP2', 34, 4, 0.8, 0.8, 'X1')}
{tp('TP3', 34, 26, 0.8, 0.8, 'P1', f'{chr(10)}    (pad "2" smd rect (at 1.5 0) (size 0.8 0.8) (layers "B.Cu" "B.Mask") {net("P2")})')}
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
    return evidence(want, what)


def quiet(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


with tempfile.TemporaryDirectory() as td:
    inp, caps, grp = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'caps'), os.path.join(td, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(board())
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    # (the bus's capture, as the step launches each bus's: negotiated_buses' job)
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'J1',
          '--rounds', '1', '--json-out', os.path.join(td, 'bus.json'), '--inproc'] + RULE,
         {**env, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'J1.ends.pkl'))
    # (...and the group's ends on it)
    step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, 'the group\'s ends',
         os.path.join(grp, 'group.json'))
    with open(os.path.join(caps, 'J1.ends.pkl'), 'rb') as fh:
        st = pickle.load(fh)['st']
    with open(os.path.join(grp, 'group.json')) as fh:
        plan = json.load(fh)['buses']['J1']['plan']
    b0, bc = quiet(inp), st['pcb']
    bp = quiet(evidence(os.path.join(grp, 'prepared.kicad_pcb'), 'the group\'s prepared board'))
    if any(math.hypot(p.global_x - q.global_x, p.global_y - q.global_y) > 1e-6
           for p, q in zip(b0.footprints['U1'].pads, bc.footprints['U1'].pads)):
        raise SystemExit('BROKEN TEST: the bus\'s frame is not the board\'s -- this test reads the plan in the board\'s')
    pad = {nm: next(p for p in b0.footprints['J1'].pads if p.net_name == nm) for nm in BUS}
    b = PAIR
    pose = lambda pcb: [(round(p.global_x, 3), round(p.global_y, 3)) for p in pcb.footprints['C1'].pads]    # noqa: E731
    lines = [pad[n].global_y for n in b]
    off = lambda pcb: all(min(abs(p.global_y - y) for y in lines) - p.size_y / 2 > 0.1         # noqa: E731
                          for p in pcb.footprints['C1'].pads)
    check('1. the capacitor stands across the pair\'s lines, on the bus\'s own board and on the one the group prepares',
          not off(b0) and pose(b0) == pose(bc) == pose(bp), dict(input=pose(b0), capture=pose(bc), prepared=pose(bp)))
    ends = {nm: (tuple(plan['ends'][nm][1]), plan['dest_layer'][nm], tuple(plan['stub_dir'][nm]))
            for nm in BUS if nm in plan['ends']}
    said = {nm: ('no end' if nm not in ends else f'{ends[nm][1]} at ({ends[nm][0][0]:.2f}, {ends[nm][0][1]:.2f}) '
                 f'out by {ends[nm][2]}') for nm in BUS}
    P_, N_ = (ends.get(n) for n in b)
    check('2. both legs come out toward the source on one layer, side by side', bool(P_ and N_) and P_[1] == N_[1] and P_[2] == N_[2] == (-1, 0)
          and P_[0][0] < EXIT_X and N_[0][0] < EXIT_X and math.dist(P_[0], N_[0]) < 2 * RP, {n: said[n] for n in b})
    drawn = quiet(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the field'))
    name = {i: n.name for i, n in drawn.nets.items()}
    room = []
    for q in drawn.footprints['C1'].pads:
        away = lambda x, y: math.hypot(max(abs(x - q.global_x) - q.size_x / 2, 0.0), max(abs(y - q.global_y) - q.size_y / 2, 0.0))  # noqa: E731, B023
        room += [min(away(t.start_x + k / 50 * (t.end_x - t.start_x), t.start_y + k / 50 * (t.end_y - t.start_y)) for k in range(51)) - t.width / 2
                 for t in drawn.segments if name[t.net_id] in b and t.layer == 'B.Cu']
        room += [away(v.x, v.y) - v.size / 2 for v in drawn.vias if name[v.net_id] in b]
    check('3. no copper of the pair stands nearer the capacitor than the clearance', room and min(room) > 0.1 - 1e-4, room and min(room))
    check('4. every net of the bus has both ends', sorted(plan['nets']) == sorted(BUS),
          sorted(set(BUS) - set(plan['nets'])))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
