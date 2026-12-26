#!/usr/bin/env python3
"""A bus that ends on a ROW OF SMALL PARTS, one pad each (awx/part_rows.py): the group's ends have the row as one part with a lattice, and names the real ones to
every step after.

  python3 tests/test_622_row_of_small_parts.py

An array of 6 x 6 balls on the front; eight resistors in a line, 1.0 mm apart but for one gap of 3 mm, each with one pad on a lane and one on another net.
1. the row's view: one footprint, its pads named part:pad, the lanes' on the outer face; the board it was read from as it was; the way back to the real parts; a part
   alone, one turned the other way, one of three pads, are no part of it; its lattice holds the places for a via beside every pin, also where the parts stand
   two millimetres apart or not all one step, and has one straight past each pad; the parts by themselves are ball arrays to nobody;
2. the row on the BACK: one part of the one search, each lane with both its ends, flat at the row or by a via past its pad and never in one; the parts' other pads
   not shut in; two lanes that are a pair end side by side; the plan names real parts alone; the field without a violation;
3. the whole step on it: every net joined, no violation, nothing walled in;
4. the control: the same row on the FRONT, the lanes' way free: no via at all;
5. the frame's box of a part of a row whose lane ends at the row's end, beside another part of it, grows by how far that end stands off the ROW: by its distance from its own
   pads it lay across the way of the lanes along the row.
"""
import contextlib
import io
import json
import math
import os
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
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), AWX]
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402
import part_rows as PT  # noqa: E402

import whole_frame as WF  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH, UX, UY = 6, 0.8, 18.0, 12.0
AT = [0.0, 1.0, 2.0, 3.0, 6.0, 7.0, 8.0, 9.0]            # the parts along their line, mm
LX, LY, BACK = 13.5, 22.0, 0.96                          # the line's start, its y; the other pads this far behind
# net -> its ball (column, row); part n's lane is the n-th, D0_P / D0_N a pair
LANES = [('A0', (0, 4)), ('D0_P', (1, 5)), ('D0_N', (2, 5)), ('A1', (2, 4)), ('A2', (3, 5)), ('A3', (4, 5)), ('A4', (4, 4)), ('A5', (5, 5))]
RULE = ['--clearance-ceiling', '0.1', '--fanout-track-width', '0.1', '--track-width', '0.1', '--via-drill', '0.2', '--via-size', '0.45']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(face):
    """the array and the row, the row on `face`"""
    far = ['GND' if n in (2, 6) else f'X{n}' for n in range(8)]
    names = [nm for nm, _b in LANES] + ['GND'] + [x for x in far if x != 'GND']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    ball_net = {b: nm for nm, b in LANES}
    balls = '\n'.join(
        f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} {(r - (N - 1) / 2) * PITCH:.3f}) '
        f'(size 0.4 0.4) (layers "F.Cu" "F.Mask" "F.Paste") {net(ball_net.get((c, r)))})' for r in range(N) for c in range(N))
    s = face[0]
    row = '\n'.join(f'''  (footprint "t:R" (layer "{face}") (at {LX + at:.3f} {LY}) (property "Reference" "R{n + 1}" (at 0 -1) (layer "{s}.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.56 0.62) (layers "{face}" "{s}.Mask" "{s}.Paste") {net(LANES[n][0])})
    (pad "2" smd rect (at 0 {BACK}) (size 0.56 0.62) (layers "{face}" "{s}.Mask" "{s}.Paste") {net(far[n])}))''' for n, at in enumerate(AT))
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "{face}") (at {LX + AT[n]:.3f} {LY + 5}) (property "Reference" "TP{n}" (at 0 -1) (layer "{s}.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "{face}" "{s}.Mask") {net(far[n])}))''' for n in range(8) if far[n] != 'GND')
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
{row}
{tps}
  (zone (net {num['GND']}) (net_name "GND") (layer "In2.Cu") (uuid "z-gnd") (hatch edge 0.5) (connect_pads yes (clearance 0.2))
    (min_thickness 0.1) (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts (xy 1 1) (xy 35 1) (xy 35 31) (xy 1 31))))
  (gr_rect (start 0 0) (end 36 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


# ---- 1. the view
def part(ref, x, y, num='1', dx=0.0, dy=0.96, n=2, layer='B.Cu'):
    pads = [types.SimpleNamespace(component_ref=ref, pad_number=str(k + 1), global_x=x + k * dx, global_y=y + k * dy, size_x=0.5, size_y=0.6, layers=[layer], drill=0.0, rect_rotation=0.0,
                                  pad_type='smd', net_id=100 * int(ref[1:]) + k) for k in range(n)]
    return types.SimpleNamespace(reference=ref, pads=pads, x=x, y=y)


def fake(ps):
    pads = [p for f in ps for p in f.pads]
    return types.SimpleNamespace(footprints={f.reference: f for f in ps}, nets={p.net_id: types.SimpleNamespace(net_id=p.net_id, name=str(p.net_id), pads=[p]) for p in pads},
                                 pads_by_net={p.net_id: [p] for p in pads})


ps = [part('R1', 5.0, 3.0), part('R2', 4.0, 3.0), part('R3', 8.0, 3.0), part('R4', 6.0, 3.0, dy=-0.96), part('R5', 7.0, 3.0, n=3), part('R6', 9.0, 3.4), part('R7', 9.5, 3.0, layer='F.Cu')]
pcb = fake(ps)
rows = PT.rows_of(pcb, {f.reference: '1' for f in ps})
check('1. one row: the three on one line, one face, turned one way, in their order along it; the others none',
      [(w.name, w.refs, w.out) for w in rows] == [('R2-R3', ['R2', 'R1', 'R3'], 'N')], rows)
view = PT.shown(pcb, rows)
fp = view.footprints['R2-R3']
check('1. the view: one footprint for the three, its pads named by part and pad, the nets\' pads the same ones; the board read left alone',
      sorted(p.pad_number for p in fp.pads) == ['R1:1', 'R1:2', 'R2:1', 'R2:2', 'R3:1', 'R3:2'] and not {'R1', 'R2', 'R3'} & set(view.footprints) and 'R4' in view.footprints
      and view.nets[100].pads[0] is next(p for p in fp.pads if p.pad_number == 'R1:1') and view.pads_by_net[100][0] is view.nets[100].pads[0]
      and pcb.footprints['R1'].pads[0].pad_number == '1' and pcb.nets[100].pads[0] is ps[0].pads[0])
g = fp.row_geometry
check('1. the lanes\' pads the row\'s one face, in order, the others the face across', [[p.pad_number for p in g['faces'][f]] for f in 'NS'] == [['R2:1', 'R1:1', 'R3:1'], ['R2:2', 'R1:2', 'R3:2']]
      and g['pitch'] == (1.0, 1.0) and abs(g['r0']['N'] - 0.78) < 1e-9, g)
check('1. back to the real parts', PT.parts(['U1', 'R2-R3'], rows) == ['U1', 'R2', 'R1', 'R3'] and PT.part_of(fp.pads[0]) == 'R2' and PT.part_of(ps[3].pads[0]) == 'R4')

import lattice_array as RE  # noqa: E402
import lattice_group as LG  # noqa: E402
RULES = {'clearance': 0.1, 'track': 0.1, 'fan_track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'hole_to_hole': 0.2, 'grid': 0.025}
for at_, why in ((AT, 'one gap'), ([0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0], 'two millimetres apart'), ([0.0, 1.18, 2.45, 3.64, 4.9, 8.72, 9.9, 11.17], 'no one step')):
    was, AT = AT, at_
    with tempfile.TemporaryDirectory() as td_:
        f_ = os.path.join(td_, 'b.kicad_pcb')
        with open(f_, 'w') as fh:
            fh.write(board('B.Cu'))
        with contextlib.redirect_stdout(io.StringIO()):
            b_ = parse_kicad_pcb(f_)
    AT = was
    rw = PT.rows_of(b_, {f'R{n + 1}': '1' for n in range(8)})
    v_ = PT.shown(b_, rw)
    with contextlib.redirect_stdout(io.StringIO()):
        A_ = RE.lattice_of(v_, rw[0].name, ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], RULES, (UX, UY), bus={p.net_id for p in v_.footprints[rw[0].name].pads if p.pad_number.endswith(':1')}, searched=True)
    off = [(p.pad_number, q) for p in A_.pads for q in A_.sites_of(A_.ball[p.pad_number]) if not (0 <= q[0] < A_.ni and 0 <= q[1] < A_.nj)]
    past = {p.pad_number: min((math.dist(A_.xy(q), (p.global_x, p.global_y)) for q in A_.site_ok if abs(A_.xy(q)[0] - p.global_x) < 0.15 and A_.xy(q)[1] < p.global_y - 0.6),
                                  default=9.0) for p in A_.pads if p.pad_number.endswith(':1')}
    check(f'1. ({why}) every pin\'s places are on the lattice, one of them straight past its pad', not off and max(past.values()) < 0.9, (off[:3], past))
# (...and every row part's: a header of two rows, its pins 2 mm apart and one place left out at either end)
hd = types.SimpleNamespace(reference='J9', x=5.0, y=5.0, layer='F.Cu', pads=[types.SimpleNamespace(
    component_ref='J9', pad_number=str(2 * n + k), net_id=1 + 2 * n + k, net_name=f'H{n}{k}', global_x=5.0 + 2.0 * n + 0.5 * k, global_y=5.0 + 3.0 * k, size_x=0.5, size_y=1.0, layers=['F.Cu'], drill=0.0,
    rect_rotation=0.0, pad_type='smd', shape='rect', local_clearance=0.0) for n in range(4) for k in (0, 1)])
b_.footprints['J9'] = hd
with contextlib.redirect_stdout(io.StringIO()):
    A_ = RE.lattice_of(b_, 'J9', ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], RULES, (UX, UY), bus=set(), searched=True)
off = [(p.pad_number, q) for p in A_.pads for q in A_.sites_of(A_.ball[p.pad_number]) if not (0 <= q[0] < A_.ni and 0 <= q[1] < A_.nj)]
check('1. ...a header\'s with wide-set pins too: no place beside a pin off its lattice', not off, off[:4])
del b_.footprints['J9']
check('1. eight parts by themselves are no lattices, shown as a row they are one', not any(LG.on_lattice(b_.footprints[f'R{n + 1}']) for n in range(8)) and LG.on_lattice(v_.footprints[rw[0].name]))


def step(argv, env, what, want):
    r = subprocess.run([sys.executable, '-X', 'utf8'] + argv, capture_output=True, text=True, encoding='utf-8', errors='replace', env=env, timeout=900)
    if r.returncode != 0 or not os.path.isfile(want) or not os.path.getsize(want):
        raise SystemExit(f'BROKEN TEST: {what} left no result (exit {r.returncode})\n' + ((r.stdout or '') + (r.stderr or ''))[-3500:])
    evidence(want, what)
    return r.stdout or ''


def laid(path, names):
    """{net: ([(x, y) of its vias], joined)} on the board at `path`"""
    from check_connected import check_net_connectivity
    with contextlib.redirect_stdout(io.StringIO()):
        b = parse_kicad_pcb(evidence(path, 'a board'))
    out = {}
    for i, n in b.nets.items():
        if n.name in names:
            out[n.name] = [(v.x, v.y) for v in b.vias if v.net_id == i], check_net_connectivity(i, [s for s in b.segments if s.net_id == i], [v for v in b.vias if v.net_id == i], n.pads, [], pcb_data=b)['connected']
    return b, out


keep = os.environ.get('KEEP')               # (a folder to leave the boards in, to look at)
with tempfile.TemporaryDirectory() as td:
    td = keep or td
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    dest = '+'.join(f'R{n + 1}' for n in range(8))
    names = [nm for nm, _b in LANES]
    for face, what in (('B.Cu', '2. on the back'), ('F.Cu', '4. on the front')):
        d = os.path.join(td, face[0])
        os.makedirs(d, exist_ok=True)
        inp, out = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'out.kicad_pcb')
        with open(inp, 'w') as fh:
            fh.write(board(face))
        said = step([os.path.join(AWX, 'route_bus.py'), inp, out, '--bus', f'U1:{dest}', '--inproc', '--keep-work'] + RULE, env, f'the step, the row {face}', out)
        grp = next(os.path.join(r_, 'group') for r_, ds, _f in os.walk(d) if 'group' in ds and os.path.isfile(os.path.join(r_, 'group', 'group.json')))
        logs = ''.join(open(os.path.join(r_, f), encoding='utf-8', errors='replace').read() for r_, _d, fs in os.walk(os.path.dirname(grp)) for f in fs if f.endswith('.log'))
        with open(os.path.join(grp, 'group.json')) as fh:
            G = json.load(fh)
        plan = next(iter(G['buses'].values()))['plan']
        check(f'{what}: one part to the one search, a lane to each of its pins', 'R1-R8 (8' in logs and 'ONE SEARCH R1-R8: 8 lanes' in logs, logs[-800:])
        check(f'{what}: every lane has both its ends, and no name but a real part\'s leaves the model', sorted(plan['ends']) == sorted(names) and 'R1-R8' not in json.dumps(G), json.dumps(G)[:300])
        fld, at_f = laid(os.path.join(grp, 'shared_field.kicad_pcb'), names)
        pads = {(p.component_ref, p.pad_number): p for f in fld.footprints.values() for p in f.pads}
        near = {nm: [round(math.dist(v, (LX + AT[n], LY)), 2) for v in at_f[nm][0] if v[1] > LY - 3] for n, nm in enumerate(names)}
        in_pad = [nm for nm in names for v in at_f[nm][0] for p in pads.values() if p.component_ref.startswith('R') and abs(v[0] - p.global_x) < p.size_x / 2 and abs(v[1] - p.global_y) < p.size_y / 2]
        check(f'{what}: no via in a pad of the row', not in_pad, (in_pad, near))
        past = [(nm, v) for n, nm in enumerate(names) for v in at_f[nm][0] if v[1] > LY - 3 and (abs(v[0] - LX - AT[n]) > 0.15 or not 0.55 < LY - v[1] < 0.9)]
        check(f'{what}: a via at the row stands straight past its pad, no farther than it need', not past, past)
        (px, py), (qx, qy) = plan['ends']['D0_P'][1], plan['ends']['D0_N'][1]
        check(f'{what}: the pair\'s two ends side by side, on one layer', math.hypot(px - qx, py - qy) < 1.05 and plan['dest_layer']['D0_P'] == plan['dest_layer']['D0_N'], (plan['ends']['D0_P'], plan['ends']['D0_N']))
        if face == 'B.Cu':
            # (what the model hands to the steps after it in the same process: the board as it is, the real parts)
            with contextlib.redirect_stdout(io.StringIO()):
                got = LG._solve(os.path.join(os.path.dirname(grp), 'caps'), inp, os.path.join(d, 'again'), {}, starts=[0])
            check('2. the board and the parts handed on for the field\'s walls are the real ones', got[2] == ['U1'] + [f'R{n + 1}' for n in range(8)] and 'R1' in got[1].footprints
                  and 'R1-R8' not in got[1].footprints, got[2])
        done, at_o = laid(out, names)
        n_via = sum(len(v) for v, _j in at_o.values())
        print(f'     {what}: vias at the row {near}; on the board {n_via}; {[l_ for l_ in said.splitlines() if "BUS U1" in l_][-1:]}')
        check(f'{"3" if face == "B.Cu" else "4"}. the whole step, {what[3:]}: every lane joined', all(j for _v, j in at_o.values()), {k: v for k, v in at_o.items() if not v[1]})
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), out, '--clearance', '0.09'], capture_output=True, text=True, encoding='utf-8', errors='replace', env=env)
        check(f'{"3" if face == "B.Cu" else "4"}. ...with no violation, nothing walled in', 'NO DRC VIOLATIONS FOUND' in r.stdout and 'WALLED IN' not in said, r.stdout[-600:])
        if face == 'F.Cu':
            check('4. the row on the array\'s own layer, the way free: no via', n_via == 0, at_o)
        else:
            check('3. on the other face: one via a lane, no more', n_via == len(names), at_o)

row = {n: (2.0 * n, 0.0, 2.0 * n + 1.0, 1.0) for n in range(3)}
grew = {n: round(row[n][0] - WF.grown(row[n], [end], row.values())[0], 6) for n, end in enumerate([(-0.2, 0.3), (-0.2, 0.8), (4.5, -0.9)])}
check('5. the box of each part of a row grows by how far its lane\'s end stands off the row', grew == {0: 0.2, 1: 0.2, 2: 0.9}, grew)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
