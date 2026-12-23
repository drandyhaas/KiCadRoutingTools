#!/usr/bin/env python3
"""The group's preparation moves no part for a row part a lattice lays (awx/group_ends.py: the board prepared;
awx/lattice_group.py: on_lattices).

  python3 tests/test_622_lattice_row_part_unmoved.py

The preparation draws ONE escape for each of a bus's pins at a row part -- straight out of its row, a via at each step
of its fan-out zone -- and moves the small parts beside it off that. It was written for a part whose ends are such
escapes, a list measured pin by pin: a capacitor 0.005 mm too near one of them left its net no end. A part with its
pins in rows round it is now laid by a lattice, whose lanes leave outward or inward, on their layer or by a via beside,
before or behind the pin, and go round a pad that stands in their way. The escapes cleared were none it draws: a
connector's two decoupling capacitors were moved 1.0 and 0.8 mm for vias laid elsewhere, and one landed on a ground pin
of the connector, whose own via then had no place.

On a board made for it, no lanes laid -- a ball array and, on the far face, a connector 0.4 mm in pitch with a pair and
two single nets of the array's, a capacitor straight across the pair's two pins, 0.8 mm past them, and a part close
behind it -- the bus's capture and the group's ends run as the bus step runs them:

1. the connector's pins in TWO rows, a lattice of its own: no part of the board is moved...
2. ...every net of the bus has both ends all the same...
3. ...and the ends' copper goes round the capacitor, a clearance off its pads;
4. its pins in ONE row, a lattice's too (lattice_array.pin_rows): the same;
5. THE CONTROL, one row and a lone pin across from it, no lattice: the capacitor is moved off the pins' lines as before, and
   every net has both ends;
6. the group's preparation and its lattice ask the one question (lattice_group.on_lattices): two buses, one of them at
   two parts, a part no lattice reads: read as solve reads them.
"""
import contextlib
import io
import json
import math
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
for p_ in (AWX, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')):
    sys.path.insert(0, p_)
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 6, 0.8                       # the array: N x N balls
PINS, RP = 12, 0.4                      # the connector: PINS pins a row, RP apart
PAD_L, PAD_W, ROW_GAP = 0.66, 0.23, 2.71
UX, UY, JX, JY = 10.0, 15.0, 22.0, 15.0
CLEAR = 0.1
# net -> (its ball (column, row) of the array, its pin's place in the near row)
BUS = {'S0': ((4, 2), 5), 'S1': ((5, 3), 6), 'B_P': ((5, 4), 8), 'B_N': ((5, 5), 9)}
PAIR = ('B_P', 'B_N')
RULE = ['--clearance-ceiling', str(CLEAR), '--fanout-track-width', '0.1', '--track-width', '0.1', '--via-drill', '0.2',
        '--via-size', '0.45']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pin_xy(row, i):
    return JX + (-1 if row == 0 else 1) * ROW_GAP / 2, JY + (i - (PINS - 1) / 2) * RP


def board(rows):
    """the board as text: the array on the front, the connector with `rows` rows of pins on the back -- 1.5: one, and one pin of the other --, and C1 beside it, its
    near pad across the pair's two lines, and TP4 (no passive: never moved) close behind it, so that its way off them is
    along the row"""
    names = list(BUS) + ['P1', 'P2']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    ball, pin = {b: nm for nm, (b, _p) in BUS.items()}, {p: nm for nm, (_b, p) in BUS.items()}
    balls = '\n'.join(
        f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} {(r - (N - 1) / 2) * PITCH:.3f}) '
        f'(size 0.4 0.4) (layers "F.Cu" "F.Mask" "F.Paste") {net(ball.get((c, r)))})' for r in range(N) for c in range(N))
    pins = '\n'.join(
        f'    (pad "{2 * i + 1 + row}" smd rect (at {pin_xy(row, i)[0] - JX:.3f} {pin_xy(row, i)[1] - JY:.3f}) '
        f'(size {PAD_L} {PAD_W}) (layers "B.Cu" "B.Mask" "B.Paste") {net(pin.get(i) if row == 0 else None)})'
        for row in range(2) for i in range(PINS) if row < rows and (row + 1 <= rows or i == 0))
    yb = (pin_xy(0, BUS['B_P'][1])[1] + pin_xy(0, BUS['B_N'][1])[1]) / 2
    cx = pin_xy(0, 0)[0] - PAD_L / 2 - RP / 2 - 0.8 - 0.27 - 0.51
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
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
  (footprint "t:TP" (layer "B.Cu") (at {cx - 0.51 - 0.27 - 0.15 - 0.4:.3f} {yb + 0.1:.3f})
    (property "Reference" "TP4" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.8 2.4) (layers "B.Cu" "B.Mask") {net('P2')})
  )
  (footprint "t:TP" (layer "B.Cu") (at 34 26)
    (property "Reference" "TP3" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "B.Cu" "B.Mask") {net('P1')})
    (pad "2" smd rect (at 1.5 0) (size 0.8 0.8) (layers "B.Cu" "B.Mask") {net('P2')})
  )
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


def ends(rows, td):
    """(the input board, the board as the group laid its field on it, the bus's plan) for the connector of `rows` rows"""
    inp, caps, grp = (os.path.join(td, f'{rows}{x}') for x in ('in.kicad_pcb', 'caps', 'group'))
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(board(rows))
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(td, f'{rows}bus.kicad_pcb'), '--src', 'U1', '--dest', 'J1',
          '--rounds', '1', '--json-out', os.path.join(td, f'{rows}bus.json'), '--inproc'] + RULE,
         {**env, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'J1.ends.pkl'))
    plan = step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, 'the group\'s ends',
                os.path.join(grp, 'group.json'))
    return quiet(inp), quiet(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the field')), \
        json.load(open(plan))['buses']['J1']['plan']


def moved(a, b):
    """{part: how far} the parts of board `a` that stand elsewhere on `b`"""
    d = {r: math.hypot(a.footprints[r].x - b.footprints[r].x, a.footprints[r].y - b.footprints[r].y) for r in a.footprints}
    return {r: round(x, 3) for r, x in d.items() if x > 1e-4}


def nearest(pcb, ref):
    """(mm, net, layer) the nearest copper of another net on a pad's layer to the pads of `ref`"""
    best = (9.0, None, None)
    for p in pcb.footprints[ref].pads:
        def off(x, y, p=p):
            return math.hypot(max(abs(x - p.global_x) - p.size_x / 2, 0), max(abs(y - p.global_y) - p.size_y / 2, 0))
        for s in pcb.segments:
            if s.layer in p.layers and s.net_id != p.net_id:
                n = max(1, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 0.01))
                d = min(off(s.start_x + (s.end_x - s.start_x) * k / n, s.start_y + (s.end_y - s.start_y) * k / n)
                        for k in range(n + 1)) - s.width / 2
                best = min(best, (d, pcb.nets[s.net_id].name, s.layer))
        for v in pcb.vias:
            if v.net_id != p.net_id:
                best = min(best, (off(v.x, v.y) - v.size / 2, pcb.nets[v.net_id].name, 'via'))
    return best


with tempfile.TemporaryDirectory() as td:
    b0, fld, plan = ends(2, td)
    check('1. two rows, a lattice of its own: no part is moved', moved(b0, fld) == {}, moved(b0, fld))
    check('2. ...every net of the bus has both ends', sorted(n for n in plan['nets'] if all(plan['ends'][n])) == sorted(BUS),
          sorted(set(BUS) - set(plan['nets'])))
    d, net, where = nearest(fld, 'C1')
    check('3. ...their copper a clearance off the capacitor\'s pads', d >= CLEAR - 1e-3, (round(d, 4), net, where))
    lines = [p.global_y for p in b0.footprints['J1'].pads if p.net_name in PAIR]
    across = any(p.global_x < JX and any(abs(p.global_y - y) < p.size_y / 2 for y in lines) for p in b0.footprints['C1'].pads)
    if not across:
        raise SystemExit('BROKEN TEST: the capacitor does not stand across the pair\'s pins')
    b0, fld, plan = ends(1, td)
    check('4. one row, a lattice too: no part is moved', moved(b0, fld) == {}, moved(b0, fld))
    check('4. ...and every net has both ends', sorted(n for n in plan['nets'] if all(plan['ends'][n])) == sorted(BUS), sorted(set(BUS) - set(plan['nets'])))
    b0, fld, plan = ends(1.5, td)
    off = all(min(abs(p.global_y - y) for y in lines) - p.size_y / 2 > CLEAR for p in fld.footprints['C1'].pads)
    check('5. THE CONTROL, a row and a lone pin across from it, no lattice: the capacitor is moved off the pins\' lines', off and set(moved(b0, fld)) == {'C1'},
          (moved(b0, fld), off))
    check('5. ...and every net has both ends', sorted(plan['nets']) == sorted(BUS), sorted(set(BUS) - set(plan['nets'])))

import lattice_group as LG  # noqa: E402
if hasattr(LG, 'on_lattices'):
    with tempfile.TemporaryDirectory() as td:
        read = {}
        for k_ in (2, 1, 1.5):
            with open(os.path.join(td, f'{k_}.kicad_pcb'), 'w') as fh:
                fh.write(board(k_))
            read[k_] = quiet(fh.name)
    ask = lambda k_, d: LG.on_lattices(read[k_], d)[0]              # noqa: E731
    got = (ask(2, {'a': ['J1']}), ask(1, {'a': ['J1']}), ask(1.5, {'a': ['J1']}), ask(2, {'a': ['U1']}), ask(2, {'a': ['J1', 'U1']}),
           ask(2, {'a': ['J1', 'U1'], 'b': ['J1']}), ask(1.5, {'a': ['U1', 'U1'], 'b': ['J1']}))
    check('6. on lattices: a part with two rows, one with one, a ball array, one bus at two such parts, and beside it another whose part '
          'is one; not a row with a lone pin across, nor a bus at two parts beside a bus to such a part',
          got == ({'a': True}, {'a': True}, {'a': False}, {'a': True}, {'a': True}, {'a': True, 'b': True}, {'a': False, 'b': False}), got)
else:
    check('6. the preparation and the lattice ask one question, lattice_group.on_lattices', False, 'no such function')

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
