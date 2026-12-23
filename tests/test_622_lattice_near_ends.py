#!/usr/bin/env python3
"""Where a bus's gap between its two arrays is short, its ends on the stretch of each array's face that looks onto the
other are handed to the bus's own route a lattice point nearer their outer row; the ends are searched on the rim as
ever (awx/lattice_ends.py: near_face, near_points, short_gap_ends, on_stretch, near_trim; awx/lattice_group.py:
the field's drawing and the plan; awx/relayer.py: how the bus's route reads a via end's run).

  python3 tests/test_622_lattice_near_ends.py

Every end stands on its array's lattice rim, two points past the outer row of balls, so two arrays that face each
other lose four points of their gap to the rims: 3.2 mm between the outer rows leaves 1.6 mm between the tips. Where
the gap between the rims is under the length that leaves a single lane's change of layer a place (short_len), the
single lanes' ends on the facing stretch are handed on one point in, on the lane's own line, as far as the end's own
copper allows:

1. the face of each array turned to the other, and the stretch of it that looks onto the other array;
2. a short gap draws both arrays' facing stretches in, by one point; a longer gap changes nothing, however many lanes
   cross it;
3. the points nearer: one; none where the lanes' route would not see the board in front of the end from there (its
   walls look within three lane bars of an end, and the array's box is copper to them out to the rim) -- never two;
4. which ends are drawn in: on the stretch; not on the same face off the stretch, on another face, nor with no
   short gap -- each read from its edge point by the array's own face and place, on an array of a bus alone between
   two arrays as on a group's;
5. the search reads every end on the rim, the rule on or off: the gap's rows read the place on the edge;
6. an end's own copper: a straight run back along the face's normal on one layer is drawn in; a route whose via
   stands one point in stops on its via; a step that is not straight back stops it; nothing is drawn onto its ball;
7. an end drawn in is read as it stands by every reader after the hand-over: the relayer's run from its tip to its
   via, and the separation from a lane stacked on its row on another layer that the bus's route is told -- found
   because its copper ends at its plan's tip; copper left out to the rim past a tip drawn in reads no run at all;
8. the group's lanes are drawn and told by those rules, the ends of a board's two buses found and drawn as the bus step
   does it: each bus by its own gap, the short one's single lanes a point nearer and the long one's on the rim off the
   same face; a pair's legs keep the rim; the copper and the plan's end one trimmed route; the front's span told from
   the tip.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1, hole_to_hole=0.2,
                            source='test'))
import numpy as np  # noqa: E402
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]
RULES = {'clearance': 0.1, 'track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.1, 'hole_to_hole': 0.2,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
PITCH = 0.8


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


if not all(hasattr(FL, n_) for n_ in ('near_face', 'near_points', 'short_gap_ends', 'on_stretch', 'near_trim')):
    check('the ends of a short gap stand nearer their arrays (lattice_ends.short_gap_ends, end_xy, near_trim)', False,
          'no such rule: every end stands on its array\'s rim')
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    sys.exit(1)


def board():
    """three ball arrays at 0.8 mm: U1 8 x 8 at (10, 10); U2 6 x 4 to its east, 3.2 mm between the outer rows, standing
    across the middle of U1's east face; U3 4 x 4 far to the east (a long gap). Every ball a net of its own"""
    parts, nets, k = [], [], 0
    for ref, (x0, y0), (nx, ny) in (('U1', (10.0, 10.0), (8, 8)), ('U2', (18.8, 11.2), (6, 4)),
                                    ('U3', (40.0, 11.2), (4, 4))):
        pads = []
        for i in range(nx * ny):
            k += 1
            nets.append(f'  (net {k} "{ref}_{i}")')
            pads.append(f'    (pad "{i}" smd circle (at {(i % nx) * PITCH:.3f} {(i // nx) * PITCH:.3f}) (size 0.4 0.4) '
                        f'(layers "F.Cu" "F.Mask") (net {k} "{ref}_{i}"))')
        parts.append(f'  (footprint "t:BGA" (layer "F.Cu") (at {x0} {y0})\n    (property "Reference" "{ref}" (at 0 -2) '
                     f'(layer "F.SilkS"))\n' + '\n'.join(pads) + '\n  )')
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{chr(10).join(nets)}
{chr(10).join(parts)}
  (gr_rect (start 0 0) (end 50 28) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def pt_of(R, q):
    """the edge point of array R nearest the place q (mm)"""
    edge = [(i, j) for i in range(R.ni) for j in range(R.nj) if R.edge((i, j))]
    return min(edge, key=lambda n: (R.xy(n)[0] - q[0]) ** 2 + (R.xy(n)[1] - q[1]) ** 2)


def close(p, q, tol=1e-6):
    return abs(p[0] - q[0]) < tol and abs(p[1] - q[1]) < tol


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board())
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    cen = {r: (sum(p.global_x for p in pcb.footprints[r].pads) / len(pcb.footprints[r].pads),
               sum(p.global_y for p in pcb.footprints[r].pads) / len(pcb.footprints[r].pads)) for r in ('U1', 'U2', 'U3')}
    with contextlib.redirect_stdout(io.StringIO()):
        U1 = RE.Array(pcb, 'U1', LAYERS, RULES, cen['U2'])
        U2 = RE.Array(pcb, 'U2', LAYERS, RULES, cen['U1'])
        U3 = RE.Array(pcb, 'U3', LAYERS, RULES, cen['U1'])
    b1, b2 = FL.box_of(U1), FL.box_of(U2)
    pad_box = lambda r: (min(p.global_x for p in pcb.footprints[r].pads), min(p.global_y for p in pcb.footprints[r].pads),  # noqa: E731
                         max(p.global_x for p in pcb.footprints[r].pads), max(p.global_y for p in pcb.footprints[r].pads))
    check('0. the arrays\' rims stand a pitch past their outer rows: 1.6 mm between the facing tips, a half-pitch lattice',
          abs((b2[0] - b1[2]) - 1.6) < 1e-6 and U1.m == 1 and U2.m == 1, (b1, b2, U1.m))

    # 1. the facing faces and their stretches
    f1, f2 = FL.near_face(U1, U2), FL.near_face(U2, U1)
    check('1. the source\'s face turned to the destination, the stretch the destination\'s box spans across it',
          f1[0] == 'E' and abs(f1[1] - b2[1]) < 1e-9 and abs(f1[2] - b2[3]) < 1e-9, f1)
    check('1. ...and the destination\'s, the source\'s span across it (the whole of the face here)',
          f2[0] == 'W' and abs(f2[1] - b1[1]) < 1e-9 and abs(f2[2] - b1[3]) < 1e-9, f2)

    # 2. a short gap draws both stretches in; a longer gap changes nothing
    near = FL.short_gap_ends(U1, U2, RULES)
    check('2. a short gap (1.6 mm between the rims, under a change of layer\'s place): both facing stretches drawn in, '
          'by one point', near['U1'] == f1 + (1,) and near['U2'] == f2 + (1,)
          and FL.box_gap(b1, b2) < FL.short_len(RULES), near)
    roomy = FL.short_gap_ends(U1, U3, RULES)
    b3 = FL.box_of(U3)
    check('2. ...a gap that leaves a change of layer a place: no end of either array moves',
          roomy == {'U1': None, 'U3': None} and FL.box_gap(b1, b3) >= FL.short_len(RULES), roomy)
    SZ = FL.gap_sizes(RULES)
    G13 = FL.Gap(pad_box('U1'), pad_box('U3'))
    check('2. ...though its lanes ask more of it than it holds (gap_roomy false of 200 lanes): the gap\'s length alone',
          not FL.gap_roomy(G13, b1, b3, 200, False, SZ) and FL.short_gap_ends(U1, U3, RULES) == roomy)

    # 3. the points nearer
    A = lambda h: types.SimpleNamespace(hx=h, hy=h)  # noqa: E731
    check('3. one point at 0.8 mm', FL.near_points(A(0.4), 'E', RULES) == 1)
    check('3. ...one at 0.4 mm too, never two', FL.near_points(A(0.2), 'N', RULES) == 1 and FL.NEAR == 1)
    check('3. ...none at 1.0 mm: one point in, the route\'s walls would read the end shut in on every layer',
          FL.near_points(A(0.5), 'W', RULES) == 0)
    check('3. ...each face by its own half pitch',
          FL.near_points(types.SimpleNamespace(hx=0.5, hy=0.4), 'N', RULES) == 1
          and FL.near_points(types.SimpleNamespace(hx=0.5, hy=0.4), 'E', RULES) == 0)

    # 4. which ends are drawn in
    on_ = (b1[2], 12.4)                 # (U1's east face, across U2)
    off_ = (b1[2], b1[1] + 0.4)         # (U1's east face, past U2's box)
    north = (12.4, b1[1])
    check('4. on the stretch: drawn in', FL.on_stretch(U1, pt_of(U1, on_), near['U1']))
    check('4. ...not off the stretch on the same face', not FL.on_stretch(U1, pt_of(U1, off_), near['U1']))
    check('4. ...not on another face', not FL.on_stretch(U1, pt_of(U1, north), near['U1']))
    check('4. ...not with no short gap', not FL.on_stretch(U1, pt_of(U1, on_), None))
    check('4. ...the destination\'s end on its stretch: drawn in', FL.on_stretch(U2, pt_of(U2, (b2[0], 12.4)), near['U2']))
    every = not any(FL.on_stretch(U1, (i, j), roomy['U1']) for i in range(U1.ni) for j in range(U1.nj) if U1.edge((i, j)))
    check('4. ...a longer gap: no point of the array\'s edge', every)
    check('4. ...read by the array\'s own face and place: an array told no places round its ring (a bus alone between '
          'two arrays) is read as a group\'s', not hasattr(U1, 's_of') and not isinstance(getattr(U1, 's', None), dict))

    # 5. the search reads the rim
    check('5. the gap-room count no longer reads an end anywhere but on the edge', not hasattr(FL, 'end_xy'))

    # 6. an end's own copper (U1's east face: its edge, the site line one point in, its outer column of balls)
    ie = U1.ni - 1
    col = max(b_[0] for b_ in U1.ball.values())
    jb = sorted({b_[1] for b_ in U1.ball.values() if b_[0] == col})[3]       # (a ball row)
    jg = jb + 1                                                              # (a gap row)
    check('6. (the outer column two points in from the edge)', col == ie - 2, (col, ie))
    F_, I_ = LAYERS[0], LAYERS[1]            # (the pads' layer, another)
    straight = {'pts': [(F_, (col, jb)), (F_, (ie - 1, jb)), (F_, (ie, jb))], 'via': None}
    pts, got = FL.near_trim(U1, straight, 'E', 1)
    check('6. a stub straight out on one layer: one point in', got == 1 and pts[-1] == (F_, (ie - 1, jb)), (got, pts))
    pts, got = FL.near_trim(U1, straight, 'E', 2)
    check('6. ...asked two, its ball\'s stub stays: nothing drawn onto its ball', got == 1 and len(pts) == 2, (got, pts))
    pts, got = FL.near_trim(U1, dict(straight, hung={(F_, (ie, jb))}), 'E', 1)
    check('6. ...none where a pad of its net hangs on the point that would go', got == 0 and len(pts) == 3, (got, pts))
    via_in = {'pts': [(F_, (col, jb)), (F_, (ie - 1, jb)), (I_, (ie - 1, jb)), (I_, (ie, jb))], 'via': (ie - 1, jb)}
    pts, got = FL.near_trim(U1, via_in, 'E', 2)
    check('6. a via one point in, in the ring: the end stands on its via, never past it',
          got == 1 and pts[-1] == (I_, (ie - 1, jb)), (got, pts))
    off = FL.lane_off(RULES)
    x_, y_ = U1.xy((ie - 1, jb))
    for n_, d_, w_ in (('beside two vias as far off as the rule asks, nearer than the lanes\' route draws a lane: not drawn in', RULES['via_size'] / 2 + RULES['clearance'] + RULES['track'] / 2, 0),
                       ('as far off as that route stays: drawn in', off(x_, y_) + 0.02, 1)):
        two_ = [(x_, y_ - d_), (x_, y_ + d_)]
        pts, got = FL.near_trim(U1, straight, 'E', 1, lambda p_: max(off(*q_) - math.dist(U1.xy(p_), q_) for q_ in two_))
        check(f'6. an end {n_}', got == w_, (got, d_, off(x_, y_)))
    deep = {'pts': [(F_, (col - 2, jb)), (I_, (col - 2, jb)), (I_, (col - 2, jg)), (I_, (col - 1, jg)), (I_, (col, jg)),
                    (I_, (ie - 1, jg)), (I_, (ie, jg))], 'via': (col - 2, jb)}
    pts, got = FL.near_trim(U1, deep, 'E', 2)
    check('6. a lane on another layer along a gap row: two steps where its copper allows -- on the outer row\'s line',
          got == 2 and pts[-1] == (I_, (col, jg)), (got, pts))
    side = {'pts': [(F_, (col - 2, jb)), (I_, (col - 2, jb)), (I_, (col - 1, jb)), (I_, (col, jb)), (I_, (ie - 1, jb)),
                    (I_, (ie - 1, jg)), (I_, (ie, jg))], 'via': (col - 2, jb)}
    pts, got = FL.near_trim(U1, side, 'E', 2)
    check('6. a step that is not straight back along the normal stops it', got == 1 and pts[-1] == (I_, (ie - 1, jg)), (got, pts))

    # 7. an end drawn in, read as it stands: lane A's berth-side run on the second layer from its via across the outer
    # row to its tip, drawn in one point to the site line; lane B stacked on the same row on the first layer, from its
    # via out to the rim. Each a via end: the bus's route may move either run onto another layer (the relayer)
    import relayer
    from kicad_parser import Segment, Via
    yg = U1.xy((col, jg))[1]
    xv, xo, xs, xr = U1.xy((col - 2, jg))[0], U1.xy((col, jg))[0], U1.xy((ie - 1, jg))[0], U1.xy((ie, jg))[0]
    na, nb = (min(i_ for i_ in pcb.nets if pcb.nets[i_].name == n_) for n_ in ('U1_10', 'U1_11'))
    seg = lambda a_, b_, L, n_: Segment(start_x=a_, start_y=yg, end_x=b_, end_y=yg, width=0.1, layer=L, net_id=n_)  # noqa: E731
    via_a, via_b = Via(x=xv, y=yg, size=0.45, drill=0.2, layers=[F_, LAYERS[-1]], net_id=na), \
        Via(x=xo - 0.4, y=yg, size=0.45, drill=0.2, layers=[F_, LAYERS[-1]], net_id=nb)
    a_cu = [seg(xv, xo, I_, na), seg(xo, xs, I_, na)]                   # (A drawn in: its copper ends at its tip)
    b_cu = [seg(xo - 0.4, xo, F_, nb), seg(xo, xs, F_, nb), seg(xs, xr, F_, nb)]
    board_ = types.SimpleNamespace(segments=a_cu + b_cu, vias=[via_a, via_b], nets=pcb.nets, footprints=pcb.footprints)
    ra, rb = relayer.run_to_via(board_, na, (xs, yg), I_), relayer.run_to_via(board_, nb, (xr, yg), F_)
    check('7. a drawn-in end\'s run, read from its tip to its via, as the bus\'s route reads it',
          ra is not None and len(ra) == 2 and rb is not None, (ra, rb))
    _ban, sep = relayer.clashes(board_, {('A', 1): ({na}, ra or []), ('B', 1): ({nb}, rb or [])}, LAYERS, 0.1)
    check('7. ...and the lane stacked on its row on another layer: told to stand on another layer wherever they end',
          [('A', 1), ('B', 1)] in [sorted(p_) for p_ in sep], sep)
    board2 = types.SimpleNamespace(segments=a_cu + [seg(xs, xr, I_, na)] + b_cu, vias=[via_a, via_b], nets=pcb.nets,
                                   footprints=pcb.footprints)
    check('7. ...copper left out to the rim past its plan\'s tip: no run read from the tip at all -- the plan and the '
          'field are drawn as one', relayer.run_to_via(board2, na, (xs, yg), I_) is None)

# 8. the group's lanes drawn and told by these rules
GRP = open(os.path.join(ROOT, 'awx', 'lattice_group.py')).read()
check('8. ...a pair\'s legs keep the rim', 'return None if k in mate or k[0] not in NEAR_AT' in GRP)
check('8. ...the search\'s gap rows read every end on the edge, at both arrays',
      'G_, q_ = GAPS[k[0]], FL.ring_xy(R, s_)' in GRP and 'u2_ = GAPS[k[0]].u(FL.ring_xy(R2_, s2_))' in GRP)
check('8. ...the field draws an end on the stretch in as far as its copper allows',
      "tp_ = FL.near_trim(R, r, nr_[0], nr_[3] * R.m, " in GRP and "FL.on_stretch(R, r['exit'][1], nr_)" in GRP)

# ...and the group's ends found and drawn as the bus step does, on a board made for it: three arrays, U1's one face looking
# onto both others, U2 across a short gap and U3 across a long one, a bus to each and a pair in U2's
try:
    import ortools  # noqa: F401  (the group's ends import CP-SAT)
except ImportError as exc:
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed; SKIP: the ends found and drawn as the step does need ortools ({exc})')
    sys.exit(1 if BAD else 77)
import json  # noqa: E402
import subprocess  # noqa: E402

AT = {'U1': (10.0, 10.0, 8), 'U2': (18.8, 11.6, 4), 'U3': (34.0, 24.0, 4)}       # (the first ball's place, balls a side)
BUS = {'U2': {'S0': ((7, 2), (0, 0)), 'S1': ((6, 2), (1, 0)), 'S2': ((7, 5), (0, 3)), 'S3': ((6, 5), (1, 3)),
              'D_P': ((7, 3), (0, 1)), 'D_N': ((7, 4), (0, 2))},                 # net -> its ball (column, row) at each end
       'U3': {'L0': ((7, 0), (0, 0)), 'L1': ((7, 1), (0, 1)), 'L2': ((7, 6), (0, 2)), 'L3': ((7, 7), (0, 3))}}
RIM = {'U1': AT['U1'][0] + 8 * PITCH, 'U2': AT['U2'][0] - PITCH, 'U3': AT['U3'][0] - PITCH}     # (a pitch past the outer column)


def bus_board():
    num = {nm: i + 1 for i, nm in enumerate(nm for b in BUS.values() for nm in b)}
    ball = {ref: {} for ref in AT}
    for ref, b in BUS.items():
        for nm, (p, q) in b.items():
            ball['U1'][p], ball[ref][q] = nm, nm
    parts = []
    for ref, (x0, y0, n) in AT.items():
        pads = '\n'.join(f'    (pad "{j * n + i}" smd circle (at {i * PITCH:.3f} {j * PITCH:.3f}) (size 0.4 0.4) '
                         f'(layers "F.Cu" "F.Mask" "F.Paste")'
                         + (f' (net {num[ball[ref][(i, j)]]} "{ball[ref][(i, j)]}")' if (i, j) in ball[ref] else '') + ')'
                         for j in range(n) for i in range(n))
        parts.append(f'  (footprint "t:BGA" (layer "F.Cu") (at {x0} {y0})\n    (property "Reference" "{ref}" (at 0 -2) '
                     f'(layer "F.SilkS"))\n{pads}\n  )')
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
{chr(10).join(parts)}
  (gr_rect (start 0 0) (end 46 36) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def step(argv, env, want):
    r = subprocess.run([sys.executable, '-X', 'utf8'] + argv, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', env=env, timeout=900)
    if r.returncode != 0 or not os.path.isfile(want) or not os.path.getsize(want):
        raise SystemExit(f'BROKEN TEST: {os.path.basename(argv[0])} left no {os.path.basename(want)} (exit {r.returncode})\n'
                         + ((r.stdout or '') + (r.stderr or ''))[-2500:])


with tempfile.TemporaryDirectory() as td:
    inp, caps, grp = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'caps'), os.path.join(td, 'group')
    os.makedirs(caps)
    with open(inp, 'w') as f:
        f.write(bus_board())
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_'))}
    env.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', KRT_NO_PCBNEW='1', PYTHONDONTWRITEBYTECODE='1')
    for ref in BUS:
        step([os.path.join(ROOT, 'awx', 'route_bus.py'), inp, os.path.join(td, f'{ref}.kicad_pcb'), '--src', 'U1', '--dest', ref,
              '--rounds', '1', '--inproc', '--clearance-ceiling', '0.1', '--fanout-track-width', '0.1', '--track-width', '0.1',
              '--via-size', '0.45', '--via-drill', '0.2'], {**env, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps},
             os.path.join(caps, f'{ref}.ends.pkl'))
    step([os.path.join(ROOT, 'awx', 'group_ends.py'), caps, grp, f'--board={inp}'], env, os.path.join(grp, 'group.json'))
    with open(os.path.join(grp, 'group.json')) as f:
        plans = {ref: b['plan'] for ref, b in json.load(f)['buses'].items()}
    with contextlib.redirect_stdout(io.StringIO()):
        drawn = parse_kicad_pcb(os.path.join(grp, 'shared_field.kicad_pcb'))

# (each lane's two ends: {(its bus, net, the array): (the place, the layer, off the rim toward its array where it leaves by
# the face turned to the other -- else None)})
E_ = {}
for ref, pl in plans.items():
    for nm in pl['nets']:
        for e, (r_, d_, L_) in enumerate((('U1', pl['tooth_dir'][nm], pl['tooth_layer'][nm]), (ref, pl['stub_dir'][nm], pl['dest_layer'][nm]))):
            q = pl['ends'][nm][e]
            E_[(ref, nm, r_)] = (q, L_, abs(q[0] - RIM[r_]) if d_ == ([1, 0] if e == 0 else [-1, 0]) else None)
off = {k: round(v[2], 3) for k, v in E_.items() if v[2] is not None}
single = {k: v for k, v in off.items() if k[0] == 'U2' and not k[1].startswith('D_')}
check('8. every lane of both buses has its two ends, and ends of both buses leave the source by the one face',
      len(E_) == 20 and any(k[0] == 'U2' and k[2] == 'U1' for k in off) and any(k[0] == 'U3' and k[2] == 'U1' for k in off), sorted(off.items()))
check('8. each bus is handed on by the gap between its own two arrays: the short gap\'s single lanes one lattice point nearer '
      'at both arrays, the long gap\'s on the rim -- off the one face of the source as at their own arrays',
      {k[2] for k in single} == {'U1', 'U2'} and all(abs(v - PITCH / 2) < 1e-6 for v in single.values())
      and all(v < 1e-6 for k, v in off.items() if k[0] == 'U3'), sorted(off.items()))
check('8. ...a pair\'s legs in the short gap on the rim', sum(k[1].startswith('D_') for k in off) == 4
      and all(v < 1e-6 for k, v in off.items() if k[1].startswith('D_')), sorted(off.items()))
bad_ = []
name = {i: n.name for i, n in drawn.nets.items()}
for (ref, nm, r_), (q, L_, o_) in E_.items():
    if o_ is None:
        continue
    mid = (RIM['U1'] + RIM[ref]) / 2                # (this array's side of the gap)
    pts = [p for s in drawn.segments if name[s.net_id] == nm and s.layer == L_ for p in ((s.start_x, s.start_y), (s.end_x, s.end_y))
           if (p[0] < mid) == (r_ == 'U1')]
    past = [p for p in pts if (p[0] - q[0]) * (1 if r_ == 'U1' else -1) > 1e-4]
    if past or not any(close(p, q, 1e-4) for p in pts):
        bad_.append((nm, r_, q, L_, past or 'no copper at it'))
check('8. ...its copper and its plan\'s end one trimmed route: the lane\'s copper on that layer ends at the plan\'s end, none past it',
      len(off) > 0 and not bad_, bad_)

print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
sys.exit(1 if BAD else 0)
