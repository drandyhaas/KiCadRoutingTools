#!/usr/bin/env python3
"""A lane on another layer passes a row on its pins' own lines, as well as on the lines a pin pitch from its pad's
own (awx/escape_moves.py _row_inward, Grid.pins); and each bus's crossings are told as its ends count
them beside the count its lanes' solve reads (awx/lattice_group.py, awx/negotiated_buses.py tell_crossings).

  python3 tests/test_622_row_lines_under.py

A far-row pin of a two-row connector comes in toward the source by a via between the rows and a run on another
layer under the near row. On that layer the near row's pads are not in the way -- its vias are: a pin of a poured
net keeps a via place in it, and a run a via's bar from that place is set aside. The runs were offered only on
lines a whole pin pitch from the pad's own. Where the two rows stand half a pitch apart those are all gaps of the
near row, half a pitch from the pins either side: every pin that keeps a via place shut both gaps beside it, the
far pin had no way under, and its lane left the part turned away from the source -- round the part's end across
every lane between. The near row's own pins' lines stand a whole pitch from their neighbours' places.

The menu, on parts made for it (no board):
1. two rows half a pitch apart: a far pin's runs toward the source stand on the near pins' own lines as well;
2. ...and on its own line and the gaps a pitch apart, as before; a near pin's own runs a pin pitch apart, as before;
3. two rows in line (the control): the near pins' lines are the lines a pitch from the pad's own -- those, as
   before, and no line more;
4. a run out by a side face of a four-sided part keeps its places a pin pitch apart, as before.

The ends, on a board made for it -- a ball array and a two-row connector 0.6 mm in pitch, its far row half a pitch
along, three pins of its near row on a poured net -- the bus's capture taken as the bus step takes it and the
group's ends found on it:
5. the fixture is the case: every gap of the near row within reach of the far pin stands beside a pin that keeps a
   via place, and a near pin's line within reach stands a whole pitch from each; the capture's menu offers the far pin
   a run toward the source on such a line;
6. that far pin's lane leaves toward the source, under the near row between the vias of its poured pins, each of which
   has one: a connector of two rows is laid by a lattice of its own, whose lines stand closer than the menu's, so the
   run's line is the lattice's choice and its clearance off the vias as drawn what is held;
7. a far pin with free gaps leaves toward the source, as before;
8. the same board with its rows in line (the control): the far pin leaves toward the source the same way.

The crossings told:
9. the group's ends write each bus's own count of its lanes' crossings beside its plan;
10. tell_crossings says it beside the count the bus's lanes' solve reads in its frame -- the bus's first solve after
    the ends', not a later one's -- to the log and at the end of the group's own log; a bus whose lanes' solve
    built no frame is said so.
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
import escape_moves as em  # noqa: E402
import negotiated_buses as nb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 6, 0.8                       # the array: N x N balls
ROWS, RP = 12, 0.6                      # the connector: ROWS pins a row, RP apart
PAD_L, PAD_W, ROW_GAP = 0.66, 0.3, 2.71
UX, UY, JX, JY = 10.0, 15.0, 22.0, 15.0
VIA, CLR, TRK = 0.45, 0.1, 0.1
BAR = VIA / 2 + CLR + TRK / 2           # a track's centre off a via's
KEPT = (4, 6, 8)                        # the near row's pins of the poured net: each keeps a via place
# net -> (its ball (column, row) of the array, its pin (row of the connector: 0 the near one, its place in the row))
BUS = {'S_T': ((5, 2), (1, 5)), 'S_F': ((5, 4), (1, 10)), 'S_N': ((5, 0), (0, 1))}
RULE = ['--clearance-ceiling', str(CLR), '--fanout-track-width', str(TRK), '--track-width', str(TRK), '--via-drill',
        '0.2', '--via-size', str(VIA)]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


# ---- the menu
def two_rows(along):
    """a part of two rows of ten long pins on F.Cu, 0.6 mm in pitch, the far row `along` mm on along the rows"""
    pads = [types.SimpleNamespace(global_x=10 + i * RP + (along if row else 0.0), global_y=20 + row * 8.2, size_x=0.35,
                                  size_y=2.0, layers=['F.Cu'], pad_type='smd', pad_number=str(2 * i + 1 + row),
                                  net_name=f'N{row}_{i}', drill=0) for row in (0, 1) for i in range(10)]
    return types.SimpleNamespace(pads=pads, reference='X1', x=10, y=20)


def four_faces():
    """a part of four rows of eight long pins round its edge, 0.5 mm in pitch"""
    pads, k = [], 0
    for face, (dx, dy) in (('up', (0, -1)), ('down', (0, 1)), ('left', (-1, 0)), ('right', (1, 0))):
        for i in range(8):
            a = (i - 3.5) * 0.5
            k += 1
            pads.append(types.SimpleNamespace(
                global_x=30 + (a if dx == 0 else dx * 3.0), global_y=30 + (a if dy == 0 else dy * 3.0),
                size_x=0.25 if dx == 0 else 0.8, size_y=0.8 if dx == 0 else 0.25, layers=['F.Cu'], pad_type='smd',
                pad_number=str(k), net_name=f'Q{k}', drill=0))
    return types.SimpleNamespace(pads=pads, reference='X2', x=30, y=30)


def runs(fp, pad, face, along=0):
    """the places (along the row, off the pad's own line, mm) of `pad`'s runs out by `face` from a via inside the
    part; `along`: the axis the row lies along"""
    g = em.grid_of(fp)
    iw = em.Inward(face, VIA, CLR, TRK, ('In1.Cu',))
    ms = em.enumerate_moves(pad, g, ['F.Cu', 'B.Cu'], lambda a, b, L: True, lambda p, L: True, row_inward=iw)
    own = (pad.global_x, pad.global_y)[along]
    return sorted({round(m.site[along] - own, 3) for m in ms if m.inner and m.direction == face and m.site})


half, line = two_rows(RP / 2), two_rows(0.0)
far_h, far_l = half.pads[10 + 4], line.pads[10 + 4]
near_of = lambda fp, pad: sorted(round(q.global_x - pad.global_x, 3) for q in fp.pads[:10]       # noqa: E731
                                 if abs(q.global_x - pad.global_x) <= 2 * RP + 1e-9)
got_h, got_l = runs(half, far_h, 'up'), runs(line, far_l, 'up')
whole = [round(k * RP, 3) for k in range(-2, 3)]
check('1. rows half a pitch apart: a far pin\'s runs toward the source stand on the near pins\' own lines as well',
      near_of(half, far_h) == [-0.9, -0.3, 0.3, 0.9] and all(v in got_h for v in near_of(half, far_h)),
      (near_of(half, far_h), got_h))
check('2. ...and on its own line and the gaps a pitch apart, as before', all(v in got_h for v in whole), got_h)
check('2. ...a near pin\'s own runs a pin pitch apart, as before', runs(half, half.pads[4], 'up') == whole,
      runs(half, half.pads[4], 'up'))
check('3. rows in line (the control): the near pins\' lines, as before, and no line more',
      near_of(line, far_l) == whole and got_l == whole, got_l)
qfn = four_faces()
left = [p for p in qfn.pads if p.size_x > p.size_y and p.global_x < 30][3]
got_q = runs(qfn, left, 'up', along=1)
check('4. a run out by a side face keeps its places a pin pitch apart, as before',
      bool(got_q) and all(abs(v / 0.5 - round(v / 0.5)) < 1e-6 for v in got_q), got_q)


# ---- the ends
def pin_xy(row, i, along):
    return (JX + (-1 if row == 0 else 1) * ROW_GAP / 2, JY + (i - (ROWS - 1) / 2) * RP + (along if row else 0.0))


def board(along):
    """the board as text: the array on the front, the connector on the back, its far row `along` mm on along the
    rows; GND poured on In1.Cu, on three pins of the near row"""
    names = list(BUS) + ['GND']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    ball_net = {b: nm for nm, (b, _p) in BUS.items()}
    pin_net = {p: nm for nm, (_b, p) in BUS.items()}
    pin_net.update({(0, i): 'GND' for i in KEPT})
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    balls = '\n'.join(
        f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} '
        f'{(r - (N - 1) / 2) * PITCH:.3f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask" "F.Paste") '
        f'{net(ball_net.get((c, r)))})'
        for r in range(N) for c in range(N))
    pins = '\n'.join(
        f'    (pad "{2 * i + 1 + row}" smd rect (at {pin_xy(row, i, along)[0] - JX:.3f} '
        f'{pin_xy(row, i, along)[1] - JY:.3f}) (size {PAD_L} {PAD_W}) (layers "B.Cu" "B.Mask" "B.Paste") '
        f'{net(pin_net.get((row, i)))})' for row in (0, 1) for i in range(ROWS))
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
    (property "Reference" "J1" (at 0 -6) (layer "B.SilkS"))
{pins}
  )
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
    return evidence(want, what)


def quiet(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def ends_of(td, name, along):
    """(the plan of the bus to the connector, the group's result for it, the bus's menu) on the board with its far
    row `along` mm on: the bus's capture as the step launches it, and the group's ends on it"""
    d = os.path.join(td, name)
    inp, caps, grp = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'caps'), os.path.join(d, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(board(along))
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(d, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'J1',
          '--rounds', '1', '--json-out', os.path.join(d, 'bus.json'), '--inproc'] + RULE,
         {**env, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'J1.ends.pkl'))
    step([os.path.join(AWX, 'group_ends.py'), caps, grp, f'--board={inp}'], env, 'the group\'s ends',
         os.path.join(grp, 'group.json'))
    with open(os.path.join(caps, 'J1.ends.pkl'), 'rb') as fh:
        st = pickle.load(fh)['st']
    with open(os.path.join(grp, 'group.json')) as fh:
        gb = json.load(fh)['buses']['J1']
    b0, bc = quiet(inp), st['pcb']
    if any(math.hypot(p.global_x - q.global_x, p.global_y - q.global_y) > 1e-6
           for p, q in zip(b0.footprints['U1'].pads, bc.footprints['U1'].pads)):
        raise SystemExit('BROKEN TEST: the bus\'s frame is not the board\'s -- the plan is read in the board\'s')
    return gb['plan'], gb, st['dmenu'], quiet(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the field'))


def between_vias(fld, nm):
    """lane `nm` on the field `fld`, at the connector: (each near-row pin of the poured net with a via of its net in reach
    of a stub, the lane's nearest approach to such a via, less a via's bar; None with no run past the near row)"""
    pads = [p for p in fld.footprints['J1'].pads if p.net_name == 'GND']
    vias = [(v.x, v.y) for v in fld.vias if fld.nets[v.net_id].name == 'GND' and v.x > JX - ROW_GAP / 2 - RP - PAD_L]
    served = all(any(math.hypot(v[0] - p.global_x, v[1] - p.global_y) < PAD_L / 2 + 2 * RP for v in vias) for p in pads)
    near = JX - ROW_GAP / 2
    segs = [s for s in fld.segments if fld.nets[s.net_id].name == nm and min(s.start_x, s.end_x) < near + PAD_L / 2 + 1.0
            and max(s.start_x, s.end_x) > near - PAD_L / 2 - 1.0]
    if not any(min(s.start_x, s.end_x) < near < max(s.start_x, s.end_x) for s in segs):
        return served, None
    off = min(math.hypot(s.start_x + (s.end_x - s.start_x) * k / 40 - v[0], s.start_y + (s.end_y - s.start_y) * k / 40 - v[1])
              for s in segs for k in range(41) for v in vias)
    return served, round(off - BAR, 4)


def end_of(plan, nm):
    """(the place along the rows of a lane's end at the connector, the way its stub leaves the part), None with no
    end"""
    return (plan['ends'][nm][1][1], tuple(plan['stub_dir'][nm])) if nm in plan['ends'] else None


with tempfile.TemporaryDirectory() as td:
    near_y = [pin_xy(0, i, 0.0)[1] for i in range(ROWS)]
    kept_y = [near_y[i] for i in KEPT]
    t_y = pin_xy(*BUS['S_T'][1], RP / 2)[1]
    gaps = [t_y + k * RP for k in range(-2, 3)]
    free = [y for y in near_y if abs(y - t_y) <= 2 * RP + 1e-9 and all(abs(y - k) >= BAR for k in kept_y)]
    check('5. the fixture: every gap of the near row within reach of the far pin stands beside a pin that keeps a '
          'via place, and a near pin\'s line within reach stands a whole pitch from each',
          all(any(abs(y - k) < BAR for k in kept_y) for y in gaps) and len(free) >= 1
          and all(min(abs(y - k) for k in kept_y) >= RP - 1e-9 for y in free), (gaps, kept_y, free))
    plan, gb, menu, fld = ends_of(td, 'half', RP / 2)
    e_t, e_f = end_of(plan, 'S_T'), end_of(plan, 'S_F')
    offered = sorted({round(m.exit_pt[1], 2) for m in menu.get('S_T', ()) if m.vias and m.direction == 'left'})
    check('5. ...and the menu offers the far pin a run toward the source on such a near pin\'s line',
          any(abs(o - y) < 1e-3 for o in offered for y in free), (offered, free))
    got = between_vias(fld, 'S_T')
    check('6. that far pin\'s lane leaves toward the source, under the near row between the vias of its poured pins, each '
          'with one', e_t is not None and e_t[1] == (-1, 0) and got[0] and got[1] is not None and got[1] >= -1e-3, (e_t, got))
    check('7. a far pin with free gaps leaves toward the source, as before', e_f is not None and e_f[1] == (-1, 0), e_f)
    plan_l, _gb, _menu, fld_l = ends_of(td, 'line', 0.0)
    e_l, got = end_of(plan_l, 'S_T'), between_vias(fld_l, 'S_T')
    check('8. the same board with its rows in line (the control): the far pin leaves toward the source the same way',
          e_l is not None and e_l[1] == (-1, 0) and got[0] and got[1] is not None and got[1] >= -1e-3, (e_l, got))

    check('9. the group\'s ends write each bus\'s own count of its lanes\' crossings beside its plan',
          isinstance(gb.get('crossings'), int) and isinstance(gb.get('changes'), int),
          {k: gb.get(k) for k in ('crossings', 'changes')})
    # ...told: a group's result and the step's events made for it (the lanes' solves are not run here)
    g = os.path.join(td, 'told', 'group')
    os.makedirs(g)
    with open(os.path.join(g, 'group.json'), 'w') as fh:
        json.dump({'buses': {'J1': {'crossings': 20}, 'A_B': {'crossings': 3}, 'Q': {'crossings': 0}}}, fh)
    with open(g + '.log', 'w') as fh:
        fh.write('group ends: 3 buses\n')
    ev = os.path.join(td, 'told', 'events.jsonl')
    with open(ev, 'w') as fh:           # (a solve before the ends': not the lanes')
        fh.write(json.dumps({'stage': 'solve', 'kind': 'end', 'bus': 'U1:J1', 'crossings': 999}) + '\n')
    off = os.path.getsize(ev)
    with open(ev, 'a') as fh:
        for row in ({'stage': 'solve', 'kind': 'end', 'bus': 'U1:J1', 'crossings': 835, 'status': 'UNKNOWN'},
                    {'stage': 'solve', 'kind': 'progress', 'bus': 'U1:A+B'},
                    {'stage': 'solve', 'kind': 'end', 'bus': 'U1:J1', 'crossings': 2},
                    {'stage': 'solve', 'kind': 'end', 'bus': 'U1:A+B', 'crossings': 7}):
            fh.write(json.dumps(row) + '\n')
    tell = getattr(nb, 'tell_crossings', None)
    said, lines = [], []
    if tell is not None:
        os.environ['BUS_EVENTS'] = ev
        try:
            lines = tell(g, [('U1', 'J1'), ('U1', 'A+B'), ('U1', 'Q')], off, said.append)
        finally:
            del os.environ['BUS_EVENTS']
    with open(g + '.log') as fh:
        logged = fh.read().splitlines()
    by = {ln.split(':')[0].strip(): ln for ln in lines}
    check('10. each bus\'s crossings told as its ends count them beside the count its lanes\' first solve reads',
          tell is not None and '20' in by.get('J1', '') and '835' in by.get('J1', '') and '999' not in by.get('J1', '')
          and ' 2 ' not in by.get('J1', '') and '3' in by.get('A+B', '') and '7' in by.get('A+B', ''), lines)
    check('10. ...a bus whose lanes\' solve built no frame is said so', 'no frame' in by.get('Q', ''), by.get('Q'))
    check('10. ...to the log and at the end of the group\'s own log', bool(lines) and said == lines
          and logged == ['group ends: 3 buses'] + lines, (said, logged))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
