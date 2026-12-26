#!/usr/bin/env python3
"""A lane on another layer passes a row between the vias of its poured pins (awx/lattice_qfn.py, a row part's own
lattice); and each bus's crossings are told as its ends count them beside the count its lanes' solve reads
(awx/lattice_group.py, awx/negotiated_buses.py tell_crossings).

  python3 tests/test_622_row_lines_under.py

A far-row pin of a two-row connector comes in toward the source by a via between the rows and a run on another
layer under the near row. On that layer the near row's pads are not in the way -- its vias are: a pin of a poured
net keeps a via place in it, and a run a via's bar from that place is set aside. Where the two rows stand half a
pitch apart, the lines a whole pin pitch from the far pin's own are all gaps of the near row, half a pitch from the
pins either side: every pin that keeps a via place shuts both gaps beside it. Offered only those lines, the far pin
had no way under, and its lane left the part turned away from the source -- round the part's end across every lane
between. The near row's own pins' lines stand a whole pitch from their neighbours' places.

The ends, on a board made for it -- a ball array and a two-row connector 0.6 mm in pitch, its far row half a pitch
along, three pins of its near row on a poured net -- the bus's capture taken as the bus step takes it and the
group's ends found on it:
1. the fixture is the case: every gap of the near row within reach of the far pin stands beside a pin that keeps a
   via place, and a near pin's line within reach stands a whole pitch from each;
2. that far pin's lane leaves toward the source, under the near row between the vias of its poured pins, each of which
   has one: a connector of two rows is laid by a lattice of its own, so the run's line is the lattice's choice and its
   clearance off the vias as drawn what is held;
3. a far pin with free gaps leaves toward the source;
4. the same board with its rows in line (the control): the far pin leaves toward the source the same way.

The crossings told:
5. the group's ends write each bus's own count of its lanes' crossings beside its plan;
6. tell_crossings says it beside the count the bus's lanes' solve reads in its frame -- the bus's first solve after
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
    """(the plan of the bus to the connector, the group's result for it, the field) on the board with its far
    row `along` mm on: the bus's capture as the step launches it, and the group's ends on it"""
    d = os.path.join(td, name)
    inp, caps, grp = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'caps'), os.path.join(d, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as fh:
        fh.write(board(along))
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    step([os.path.join(AWX, 'route_bus.py'), inp, os.path.join(d, 'bus.kicad_pcb'), '--src', 'U1', '--dest', 'J1',
          '--json-out', os.path.join(d, 'bus.json'), '--inproc'] + RULE,
         {**env, 'ENDS_CAPTURE': caps}, 'the bus\'s capture', os.path.join(caps, 'J1.ends.pkl'))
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
    return gb['plan'], gb, quiet(evidence(os.path.join(grp, 'shared_field.kicad_pcb'), 'the field'))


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
    check('1. the fixture: every gap of the near row within reach of the far pin stands beside a pin that keeps a '
          'via place, and a near pin\'s line within reach stands a whole pitch from each',
          all(any(abs(y - k) < BAR for k in kept_y) for y in gaps) and len(free) >= 1
          and all(min(abs(y - k) for k in kept_y) >= RP - 1e-9 for y in free), (gaps, kept_y, free))
    plan, gb, fld = ends_of(td, 'half', RP / 2)
    e_t, e_f = end_of(plan, 'S_T'), end_of(plan, 'S_F')
    got = between_vias(fld, 'S_T')
    check('2. that far pin\'s lane leaves toward the source, under the near row between the vias of its poured pins, each '
          'with one', e_t is not None and e_t[1] == (-1, 0) and got[0] and got[1] is not None and got[1] >= -1e-3, (e_t, got))
    check('3. a far pin with free gaps leaves toward the source', e_f is not None and e_f[1] == (-1, 0), e_f)
    plan_l, _gb, fld_l = ends_of(td, 'line', 0.0)
    e_l, got = end_of(plan_l, 'S_T'), between_vias(fld_l, 'S_T')
    check('4. the same board with its rows in line (the control): the far pin leaves toward the source the same way',
          e_l is not None and e_l[1] == (-1, 0) and got[0] and got[1] is not None and got[1] >= -1e-3, (e_l, got))

    check('5. the group\'s ends write each bus\'s own count of its lanes\' crossings beside its plan',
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
    check('6. each bus\'s crossings told as its ends count them beside the count its lanes\' first solve reads',
          tell is not None and '20' in by.get('J1', '') and '835' in by.get('J1', '') and '999' not in by.get('J1', '')
          and ' 2 ' not in by.get('J1', '') and '3' in by.get('A+B', '') and '7' in by.get('A+B', ''), lines)
    check('6. ...a bus whose lanes\' solve built no frame is said so', 'no frame' in by.get('Q', ''), by.get('Q'))
    check('6. ...to the log and at the end of the group\'s own log', bool(lines) and said == lines
          and logged == ['group ends: 3 buses'] + lines, (said, logged))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
