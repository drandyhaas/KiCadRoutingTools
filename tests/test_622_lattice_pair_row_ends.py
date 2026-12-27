#!/usr/bin/env python3
"""A differential pair whose stubs do not serve it leaves a row part by escapes with a via, its two legs together
(awx/one_pairs.py).

  python3 tests/test_622_lattice_pair_row_ends.py

A pair leaves a row part -- a fine-pitch connector -- as one lane: its two legs by their stubs, straight out of two
pins side by side on the pads' layer. A pair's stub is offered only where the pair has room past its end, so a pair
with a part in front of its pins has none toward the source. A pair's leg took no escape with a via at all: such a
pair was left the stubs along its part's rows, out of the part's end and turned away from the source -- as many
legs as the rows have lanes for, the next leg with no end, and the whole group's ends refused for it.

On a board made for it -- a ball array and, on the far face, a two-row connector 0.4 mm in pitch with a pair and
two single nets of the array's, and a part that is no passive (never moved) in front of the pair's pins -- the bus's
capture is taken as the bus step takes it and the group's ends are found on it:

1. the fixture is the case: a stub of either leg toward the source has no room for the pair past its end;
2. the pair leaves by escapes with a via, its two legs together: on one layer, straight out toward the source, a
   via of each leg's net at the connector on the field as drawn;
3. their exits stand side by side as their pads do -- no farther apart, in the pads' order -- and the two vias a via
   and its clearance apart;
4. every net of the bus has both ends, and neither of the pair's is turned away from the source;
5. with the connector on the array's own face and nothing in front of its pins the pair leaves flat, on the pads' layer; its legs are drawn anew nearer each other, and a
   track of every net begins in the middle of its pin all the same.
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
import types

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
import fanout_from_plan as fp  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 6, 0.8                       # the array: N x N balls
ROWS, RP = 12, 0.4                      # the connector: ROWS pins a row, RP apart
PAD_L, PAD_W, ROW_GAP = 0.66, 0.23, 2.71
UX, UY, JX, JY = 10.0, 15.0, 22.0, 15.0
# net -> (its ball (column, row) of the array, its pin (row of the connector: 0 the near one, its place in the row))
BUS = {'A_P': ((5, 0), (0, 2)), 'A_N': ((5, 1), (0, 3)), 'S0': ((4, 2), (0, 5)), 'S1': ((5, 3), (1, 6))}
PAIR = ('A_P', 'A_N')
RULE = ['--clearance-ceiling', '0.1', '--fanout-track-width', '0.1', '--track-width', '0.1', '--via-drill', '0.2',
        '--via-size', '0.45']
VIA = 0.45


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pin_xy(row, i):
    return (JX + (-1 if row == 0 else 1) * ROW_GAP / 2, JY + (i - (ROWS - 1) / 2) * RP)


EXIT_X = pin_xy(0, 0)[0] - PAD_L / 2 - RP / 2       # the near row's stubs' ends: half a pitch past its pads' outer ends


def board(flat=False):
    """the board as text: the array on the front, the connector on the back; TP1 (no passive: never moved) one pad
    across the pair's two lines 0.6 mm past their stubs' ends -- clear of a via at a stub's end. `flat`: the connector on the front too and TP1 off in a corner"""
    B = 'F' if flat else 'B'
    names = list(BUS) + ['X1']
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
        f'(size {PAD_L} {PAD_W}) (layers "{B}.Cu" "{B}.Mask" "{B}.Paste") {net(pin_net.get((row, i)))})'
        for row in (0, 1) for i in range(ROWS))
    ya = (pin_xy(*BUS[PAIR[0]][1])[1] + pin_xy(*BUS[PAIR[1]][1])[1]) / 2
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())

    def tp(ref, x, y, w, h, nm):
        return f'''  (footprint "t:TP" (layer "B.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "{ref}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size {w} {h}) (layers "B.Cu" "B.Mask") {net(nm)})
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
  (footprint "t:CONN" (layer "{B}.Cu") (at {JX} {JY})
    (property "Reference" "J1" (at 0 -4) (layer "{B}.SilkS"))
{pins}
  )
{tp('TP1', 34 if flat else EXIT_X - 0.6 - 0.4, 8 if flat else ya, 0.8, 1.0, 'X1')}
{tp('TP2', 34, 4, 0.8, 0.8, 'X1')}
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


def ends_on(text, td):
    """the group's ends on the board `text`, in the folder `td`: (the board, the bus's capture's state, its plan, the field as drawn)"""
    inp, caps, grp = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'caps'), os.path.join(td, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(text)
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    # (the bus's capture, as the step launches each bus's: negotiated_buses' job)
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'J1',
          '--json-out', os.path.join(td, 'bus.json'), '--inproc'] + RULE,
         {**env, 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'J1.ends.pkl'))
    # (...and the group's ends on it)
    step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, 'the group\'s ends',
         os.path.join(grp, 'group.json'))
    with open(os.path.join(caps, 'J1.ends.pkl'), 'rb') as fh:
        st = pickle.load(fh)['st']
    with open(os.path.join(grp, 'group.json')) as fh:
        plan = json.load(fh)['buses']['J1']['plan']
    return quiet(inp), st, plan, quiet(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the group\'s field'))


with tempfile.TemporaryDirectory() as td:
    b0, st, plan, fld = ends_on(board(), td)
    bc = st['pcb']
    if any(math.hypot(p.global_x - q.global_x, p.global_y - q.global_y) > 1e-6
           for p, q in zip(b0.footprints['U1'].pads, bc.footprints['U1'].pads)):
        raise SystemExit('BROKEN TEST: the bus\'s frame is not the board\'s -- this test reads the plan in the board\'s')
    pad = {nm: next(p for p in b0.footprints['J1'].pads if p.net_name == nm) for nm in BUS}
    a = PAIR
    # (a stub toward the source: straight out of the pin, half a pin's pitch past its end; the array stands west)
    stub = lambda p: types.SimpleNamespace(direction='left', exit_pt=(p.global_x - p.size_x / 2 - 0.2, p.global_y),    # noqa: E731
                                           layer='B.Cu', kind='surface')
    nid = {n: pad[n].net_id for n in a}
    room = {n: fp.pair_exit_clear(b0, nid[n], nid[a[1 - k]], stub(pad[n]), free=set(nid.values())) for k, n in enumerate(a)}
    check('1. the fixture: a stub of either leg toward the source has no room for the pair past its end', not any(room.values()), room)

    ends = {nm: (tuple(plan['ends'][nm][1]), plan['dest_layer'][nm], tuple(plan['stub_dir'][nm]))
            for nm in BUS if nm in plan['ends']}
    said = {nm: ('no end' if nm not in ends else f'{ends[nm][1]} at ({ends[nm][0][0]:.2f}, {ends[nm][0][1]:.2f}) '
                 f'out by {ends[nm][2]}') for nm in BUS}
    vias = {nm: [(v.x, v.y) for v in fld.vias if fld.nets[v.net_id].name == nm and v.x > JX - ROW_GAP] for nm in BUS}
    apart = math.hypot(pad[a[0]].global_x - pad[a[1]].global_x, pad[a[0]].global_y - pad[a[1]].global_y)
    both = all(n in ends for n in a)
    check('2. the pair leaves by escapes with a via, its two legs together on one layer -- with no escape with a via '
          'for a pair\'s leg its ends are stubs along the rows, out of the part\'s end, turned away from the source',
          both and all(len(vias[n]) == 1 and ends[n][2] == (-1, 0) for n in a)
          and ends[a[0]][1] == ends[a[1]][1] != 'B.Cu', {n: (said[n], f'{len(vias[n])} via(s)') for n in a})
    d = (ends[a[0]][0][0] - ends[a[1]][0][0], ends[a[0]][0][1] - ends[a[1]][0][1]) if both else (9.0, 9.0)
    u = (pad[a[0]].global_x - pad[a[1]].global_x, pad[a[0]].global_y - pad[a[1]].global_y)
    check('3. their exits side by side as their pads stand: no farther apart, in the pads\' order',
          both and math.hypot(*d) <= apart + 1e-6 and d[0] * u[0] + d[1] * u[1] > 0, (d, apart))
    check('3. ...and the two vias a via and its clearance apart',
          both and all(len(vias[n]) == 1 for n in a)
          and math.hypot(vias[a[0]][0][0] - vias[a[1]][0][0], vias[a[0]][0][1] - vias[a[1]][0][1]) >= VIA + 0.1 - 1e-6,
          {n: vias[n] for n in a})
    check('4. every net of the bus has both ends', sorted(plan['nets']) == sorted(BUS),
          sorted(set(BUS) - set(plan['nets'])))
    check('4. ...and neither of the pair\'s is turned away from the source',
          all(n in ends and ends[n][2] == (-1, 0) for n in a), {n: said[n] for n in a})

with tempfile.TemporaryDirectory() as td:
    b0, st, plan, fld = ends_on(board(flat=True), td)
    pad = {nm: next(p for p in b0.footprints['J1'].pads if p.net_name == nm) for nm in BUS}
    its = {nm: [((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in fld.segments if s.net_id == pad[nm].net_id and s.layer == 'F.Cu'] for nm in BUS}
    near = math.dist(*(plan['ends'][n][1] for n in PAIR))
    check('5. on the array\'s own face, nothing in front of its pins, the pair leaves flat, its legs nearer each other than its pins stand',
          all(plan['dest_layer'][n] == 'F.Cu' for n in PAIR) and not [v for v in fld.vias if v.net_id in {pad[n].net_id for n in PAIR} and v.x > JX - ROW_GAP] and near < RP - 0.05, ({n: plan['dest_layer'][n] for n in PAIR}, near))
    off = {nm: round(min((math.dist(q, (pad[nm].global_x, pad[nm].global_y)) for two in its[nm] for q in two), default=9.0), 3) for nm in BUS}
    check('5. ...and a track of every net begins in the middle of its pin', max(off.values()) < 1e-3, off)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
