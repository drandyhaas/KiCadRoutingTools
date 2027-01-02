#!/usr/bin/env python3
"""The pads of other parts in a lattice's area, each with all its ways to a via of its net (awx/pad_agents.py).

  python3 tests/test_622_lattice_pad_agents.py

A capacitor under a ball array or behind a connector is served by a straight track of its own layer to a via of its net: one a
ball or a pin has anyway, else one of its own. One list says all of it, each way with its price. On a made board -- a ball array
with small parts beneath it on the other face, and a two-row connector with a rail's capacitor behind it:

1. a pad with a ball of its net beside it: its cheapest way is a place of that ball, at the price of the track alone;
2. A REFERENCE BALL AND ITS CAPACITOR, the ball's other places shut: the one place both have is the pad's first way;
3. a ground pad with no ground ball near it: a via of its own, at a via more than its track;
4. two pads of one rail side by side, no ball of it near: tied to each other;
5. a pad a hand's track cannot reach past another net's pad: no place beyond that pad is among its ways;
6. the pads left out: a bus net's, a joined one, one of a net with no other pad; one on a pour of its own layer is asked like any other (the
   lanes cut that pour); how far a pad looks is no limit but a price;
7. behind a connector the same: a rail's pad with no pin of the rail near it a via of its own, a ground pad a pin's to share.
AS PARTIES OF THE SEARCH, no lane about (awx/one_sides.py: pads_of, told, held; awx/lattice_ends.py: serve, pads_copper):
8. every pad with a way at either part is one, the one no way of the board's leads to is named and is none; the pieces of each net
   that has a pad here and no pour each have a way on to find, no other net's; every ball that joins something is a party, one
   the array's own plan for the bare part calls cut off as the rest;
9. searched, every one is served, and the copper as it is drawn joins each pad to a via of its net by nothing but its geometry, the
   reference ball's and its capacitor's via one and the same; a poured net's via on its pour wherever it can,
   and one beside its pour with a way on to it;
10. ...no copper of two nets nearer than the clearance, no two holes nearer than the board's rule;
11. the balls' copper drawn is the search's own plan (lattice_ends.serve);
12. (one_sides.targets) a ball, and a connector's pin, whose net's next pad stands close outside its part on its own layer runs there, and
    is drawn to that pad's middle; a rail's pin with a capacitor as close wants its via instead; a pad farther off than two vias are
    worth is no such pad;
13. (field_ties.rails_before, lattice_array.sure_area) a pull's rail pad inside a searched lattice is left to the search, one outside is tied before
     it; the ground said to be a lattice's before it is read lies in it;
14. (one_sides.lane_pads, told; lattice_ends.read_back) a pad of a lane's own net that is neither of its ends is a party that hangs on the lane, whatever part of the
    board it stands in; one beneath its own ball and one its own copper joins are none; drawn, it is joined to the lane's pin, and said to be lost where it is not;
15. (pad_agents.ground, outside) the ground the search knows is its lattices and what lies between each two: a pad hangs however far on it, and off it no farther than a via's worth of
    track; one farther out, and a drilled one, gets its lane one way out, drawn, as copper of its net;
17. (one_sides.off_planes, rim_of) such a net pays for a run on a plane's layer what a lane pays, where an inner layer carries no plane: by a via and on along it, and out along it for a
    later step to take up; where every inner layer is a plane's, nothing;
16. (pad_agents._Copper) a straight track keeps off a hole with no copper, on every layer, as far as the board's own rule asks, or the fab's floor where it has none: a
    connector's locating peg, and a slot by its true shape.
19. (one_sides.agents_of) the balls a lay before this one found shut in by its lanes, and no others, go out on their own layer no more: each has a via of its own.
20. (lattice_array.RowArray, one_sides.targets, pad_via) a connector's pin whose net the board joins already -- the lane of a bus laid before on the same connector --
    asks for nothing; and the via a net brings to its pad close by keeps off every other net's track, on every layer.
"""
import contextlib
import copy
import io
import math
import os
import sys
import tempfile
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

RULES = {'clearance': 0.09, 'track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.1, 'hole_to_hole': 0.5,
         'grid': 0.025}
_rules.install(_rules.Rules(**{k: v for k, v in RULES.items() if k != 'grid'}, source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import one_search as OS  # noqa: E402
import one_sides as SI  # noqa: E402
import pad_agents as PA  # noqa: E402
from book_by_hand import stand  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
import eight_ways  # noqa: E402
import field_ties  # noqa: E402

BAD, NCHK = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, P, X0, Y0 = 9, 0.8, 5.0, 5.0             # the array: its balls a side, their pitch, the first one's place
JX, JY, ROWS, RP, GAP = 24.0, 10.0, 24, 0.4, 3.08       # the connector


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def ball_xy(c, r):
    return X0 + c * P, Y0 + r * P


def pin_xy(row, i):
    return JX + (-1 if row == 0 else 1) * GAP / 2, JY + (i - (ROWS - 1) / 2) * RP


BALL = {(1, 1): 'GND', (6, 1): 'REF', (1, 6): 'GND'}        # (column, row): net; every other ball a bus lane's
PIN = {(0, 0): 'RAIL', (0, 1): 'RAIL', (0, 12): 'GND'}      # (row, place): net; every other pin a bus lane's
at = lambda c, r, dx, dy: (ball_xy(c, r)[0] + dx, ball_xy(c, r)[1] + dy)                # noqa: E731
# the small parts' pads on the other face: name -> (x, y, width, height, net)
PADS = {'C1': (*at(1, 1, 0.55, 0.5), 0.4, 0.4, 'GND'),                      # (a ground ball's place beside it)
        'C0': (*at(1, 6, -0.45, 0.45), 0.4, 0.4, 'GND'),                    # (the other's own)
        'C2': (*at(6, 1, 0.45, 0.55), 0.4, 0.4, 'REF'),                     # (the reference ball's one open place)
        'S1': (*at(6, 1, -0.4, 0.0), 0.36, 1.2, 'SHUT'), 'S2': (*at(6, 1, 0.4, -0.45), 0.36, 0.36, 'SHUT'),
        'C3': (*at(4, 5, 0.4, 0.4), 0.4, 0.4, 'GND'),                       # (no ground ball within a via's worth of track)
        'C4': (*at(6, 6, 0.1, 0.4), 0.4, 0.4, 'VCC'), 'C5': (*at(6, 6, 1.0, 0.4), 0.4, 0.4, 'VCC'),
        'C6': (*at(1, 6, 1.6, 0.0), 0.4, 0.4, 'GND'), 'W1': (*at(1, 6, 1.0, 0.0), 0.3, 3.0, 'WALL'),
        'C7': (*at(3, 1, 0.4, 0.4), 0.3, 0.3, 'B0_0'), 'C8': (*at(4, 3, 0.4, 0.4), 0.3, 0.3, 'LONELY'),
        'C9': (*at(2, 3, 0.4, 0.4), 0.3, 0.3, 'JOINED'), 'CA': (*at(7, 4, 0.4, 0.4), 0.3, 0.3, 'POUR'),
        'CB': (*at(7, 7, 0.4, 0.4), 0.3, 0.3, 'REF'), 'W2': (*at(7, 7, 0.4, 0.0), 1.1, 0.3, 'WALL'), 'W3': (*at(7, 7, 0.4, 0.8), 1.1, 0.3, 'WALL'),
        'W4': (*at(7, 7, 0.0, 0.4), 0.3, 0.8, 'WALL'), 'W5': (*at(7, 7, 0.8, 0.4), 0.3, 0.8, 'WALL'),        # (a pad with others' round it)
        'K1': (JX, JY + 2.2, 0.5, 0.5, 'RAIL'), 'K2': (JX - 0.3, pin_xy(0, 12)[1] + 0.15, 0.4, 0.4, 'GND')}

# ...and on the parts' own face, outside them: a ball's next pad, a pin's, a rail pin's capacitor, a ball's too far off
BALL.update({(3, 0): 'HOPA', (5, 0): 'FARA'})
# ...a ball with another net's pad on each of its four places, and one whose net is poured beyond its reach alone
BALL.update({(8, 3): 'BOXED', (2, 8): 'ISLE', (8, 6): 'AWAY'})         # (AWAY's pour lies off the array altogether)
PADS.update({f'Q{i}': (*at(8, 3, dx, dy), 0.3, 0.3, 'SHUT') for i, (dx, dy) in enumerate(((-0.4, -0.4), (0.4, -0.4), (-0.4, 0.4), (0.4, 0.4)))})
ISLE = (*at(4, 8, 0.0, -0.5), *at(5, 8, 0.6, 0.6))
PIN[(1, 8)] = 'HOPJ'
PADS['CC'] = (*at(0, 8, 0.1, 0.0), 0.5, 0.5, 'B0_8')                   # (beneath a lane's own ball)
FRONT = {'H1': (ball_xy(3, 0)[0], Y0 - 1.6, 0.4, 0.4, 'HOPA'), 'H2': (ball_xy(5, 0)[0], Y0 - 4.6, 0.4, 0.4, 'FARA'),
         'H3': (pin_xy(1, 8)[0] + 2.6, pin_xy(1, 8)[1], 0.3, 0.3, 'HOPJ'), 'H4': (pin_xy(0, 0)[0] - 2.6, pin_xy(0, 0)[1], 0.3, 0.3, 'RAIL')}

FRONT['CE'] = (X0 - 6.0, Y0, 0.3, 0.3, 'B0_0')                         # (on a lane's net, off the array by less than a via is worth)

def net_of_ball(c, r):
    return BALL.get((c, r), f'B{c}_{r}')


def board():
    names = sorted({'GND', 'REF', 'RAIL', 'HOPJ'} | {v[4] for v in PADS.values()} | {net_of_ball(c, r) for c in range(N) for r in range(N)}
                   | {f'P{r}_{i}' for r in (0, 1) for i in range(ROWS) if (r, i) not in PIN})
    num = {nm: i + 1 for i, nm in enumerate(names)}
    net = lambda nm: f'(net {num[nm]} "{nm}")'                              # noqa: E731
    balls = '\n'.join(f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {c * P:.3f} {r * P:.3f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                      f'{net(net_of_ball(c, r))})' for r in range(N) for c in range(N))
    pins = '\n'.join(f'    (pad "{2 * i + 1 + r}" smd rect (at {pin_xy(r, i)[0] - JX:.3f} {pin_xy(r, i)[1] - JY:.3f}) (size 0.7 0.2) '
                     f'(layers "F.Cu" "F.Mask") {net(PIN.get((r, i), f"P{r}_{i}"))})' for r in (0, 1) for i in range(ROWS))
    small = '\n'.join(f'''  (footprint "t:C" (layer "B.Cu") (at {x:.3f} {y:.3f}) (property "Reference" "{k}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size {w} {h}) (layers "B.Cu" "B.Mask") {net(nm)}))''' for k, (x, y, w, h, nm) in PADS.items())
    small += '\n' + '\n'.join(f'''  (footprint "t:C" (layer "F.Cu") (at {x:.3f} {y:.3f}) (property "Reference" "{k}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size {w} {h}) (layers "F.Cu" "F.Mask") {net(nm)}))''' for k, (x, y, w, h, nm) in FRONT.items())
    # (every net's other pad, far from both parts: two of a rail's on one part)
    far = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {1 + (j % 36):.1f} {24 + 1.2 * (j // 36):.1f}) (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") {net(nm)}))''' for j, nm in enumerate(n for n in names if n != 'LONELY'))
    reg = '\n'.join(f'    (pad "{j + 1}" smd rect (at {j} 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") {net(nm)})'
                    for j, nm in enumerate(('RAIL', 'RAIL', 'VCC', 'VCC', 'POUR', 'POUR', 'JOINED', 'JOINED')))
    x9, y9 = PADS['C9'][:2]
    zone = lambda nm, layer, pts: f'''  (zone (net {num[nm]}) (net_name "{nm}") (layer "{layer}") (uuid "z-{nm}") (hatch edge 0.5) (connect_pads yes (clearance 0.2))
    (min_thickness 0.1) (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0)) (polygon (pts {pts})))'''       # noqa: E731
    xa, ya = PADS['CA'][:2]
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{chr(10).join(f'  (net {i} "{nm}")' for nm, i in num.items())}
  (footprint "t:BGA" (layer "F.Cu") (at {X0} {Y0}) (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
  (footprint "t:CONN" (layer "F.Cu") (at {JX} {JY}) (property "Reference" "J1" (at 0 -7) (layer "F.SilkS"))
{pins}
  )
{small}
{far}
  (footprint "t:REG" (layer "F.Cu") (at 28 3) (property "Reference" "U9" (at 0 -1) (layer "F.SilkS"))
{reg}
  )
  (segment (start {x9:.3f} {y9:.3f}) (end {x9 + 0.3:.3f} {y9:.3f}) (width 0.1) (layer "B.Cu") (net {num['JOINED']}))
  (gr_rect (start -3 0) (end 40 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
{zone('GND', 'In1.Cu', '(xy 1 1) (xy 39 1) (xy 39 31) (xy 1 31)')}
{zone('POUR', 'B.Cu', f'(xy {xa - .3:.2f} {ya - .3:.2f}) (xy {xa + .3:.2f} {ya - .3:.2f}) (xy {xa + .3:.2f} {ya + .3:.2f}) (xy {xa - .3:.2f} {ya + .3:.2f})')}
{zone('AWAY', 'In2.Cu', '(xy 15 8) (xy 17 8) (xy 17 11) (xy 15 11)')}
{zone('ISLE', 'In2.Cu', f'(xy {ISLE[0]:.2f} {ISLE[1]:.2f}) (xy {ISLE[2]:.2f} {ISLE[1]:.2f}) (xy {ISLE[2]:.2f} {ISLE[3]:.2f}) (xy {ISLE[0]:.2f} {ISLE[3]:.2f})')}
)
"""


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board())
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
nid = {n.name: i for i, n in pcb.nets.items()}
lanes = {i for nm, i in nid.items() if nm[:1] in ('B', 'P') and nm[1:2].isdigit()}


def array(ref, **how):
    with contextlib.redirect_stdout(io.StringIO()):
        R = RE.lattice_of(pcb, ref, LAYERS, RULES, (15.0, 9.0), bus=lanes, **how)
        R.inner = [l_ for l_ in LAYERS if l_ not in (R.pad_layer, 'In1.Cu')]
        FL.prepare(R, pcb, LAYERS, RULES, {(ref, p.pad_number) for p in pcb.footprints[ref].pads if p.net_id in lanes},
                   {z.net_id for z in pcb.zones}, 1.0)
    return R


R = array('U1')
balls = {}
for b, n in R.sup.items():
    balls.setdefault(n, []).append((b, FL.sites_of(R, b)))
A = {a.key.split('.')[0]: a for a in PA.pad_agents(pcb, R, RULES, lanes, R.valid, balls, FL.STEP_MM, FL.VIA)}
of = lambda c, r: R.ball[f'{chr(65 + r)}{c + 1}']                           # noqa: E731
first = {k: a.places[0] if a.places else None for k, a in A.items()}

check('1. a pad beside a ball of its net: its cheapest way a place of that ball, at the track\'s price',
      first['C1'] and first['C1'][3] == {of(1, 1)} and first['C1'][0] < 0.5 * FL.VIA, first['C1'])
check('2. a reference ball and its capacitor: the one place the ball has is the pad\'s first way',
      [s for s in FL.sites_of(R, of(6, 1)) if R.valid(s, nid['REF'])] == [first['C2'][1]] and first['C2'][3] == {of(6, 1)}, first['C2'])
c3 = A['C3']
longer = lambda a, q: float(eight_ways.length(a, q)) - math.dist(a, q)          # noqa: E731
check('3. a ground pad with no ground ball near: a via of its own, at a via more than its track',
      c3.places and not first['C3'][3] and FL.VIA <= first['C3'][0] < 2 * FL.VIA, first['C3'])
check('3. ...and the far ground balls\' places are ways of its too, at the length of the track alone',
      any(b_ for _p, _s, _q, b_, _v in c3.places) and all(p > first['C3'][0] and abs(p - FL.STEP_MM * (RE.pad_gap(pcb.footprints['C3'].pads[0], q, far=99.0) + longer(c3.at, q))) < 1e-5
                                                          for p, _s, q, b_, _v in c3.places if b_), [c for c in c3.places if c[3]][:3])
check('4. two pads of a rail side by side: tied to each other', [k for _p, k, _v in A['C4'].ties] == ['C5.1'] and [k for _p, k, _v in A['C5'].ties] == ['C4.1'],
      (A['C4'].ties, A['C5'].ties))
wall = PADS['W1'][0]
off_w1 = lambda a, b: min(RE.pad_gap(pcb.footprints['W1'].pads[0], (a[0] + (b[0] - a[0]) * k / 200, a[1] + (b[1] - a[1]) * k / 200)) for k in range(201))        # noqa: E731
legs_ = [(u, w, q) for _p, _s, q, _b, v in A['C6'].places for u, w in zip([A['C6'].at, *([v] if v else [])], [*([v] if v else []), q])]
check('5. no way of a pad passes over another net\'s pad: none to a place beyond it but by a turn round it, though the ball of its net stands there',
      A['C6'].places and all(off_w1(u, w) >= RULES['fan_track'] / 2 + RULES['clearance'] - 1e-3 for u, w, _q in legs_)
      and not any(q[0] < wall and v is None for _p, _s, q, _b, v in A['C6'].places)
      and math.dist(ball_xy(1, 6), PADS['C6'][:2]) < FL.VIA / FL.STEP_MM + 0.2, [q for _p, _s, q, _b, _v in A['C6'].places][:4])
check('6. a lane\'s pad, a joined one, one of a net with no other pad: none of them a party; one on its own layer\'s pour is',
      not {'C7', 'C8', 'C9'} & set(A) and 'CA' in A and {'C1', 'C2', 'C3', 'C4', 'C5', 'C6'} <= set(A), sorted(A))
check('6. ...the ways of a pad cheapest first', all(a.places == sorted(a.places, key=lambda c: (c[0], c[1])) for a in A.values()))
turned = [(a.at, v, q) for a in A.values() for _p, _s, q, _b, v in a.places]
check('6. ...each by a diagonal run and a straight one, a place by both orders where both are clear', all(eight_ways.straight(u, w) for a_, v, q in turned for u, w in zip([a_, *([v] if v else [])], [*([v] if v else []), q]))
      and any(q == q2 and v != v2 for (_a, v, q), (_a2, v2, q2) in zip(turned, turned[1:])), turned[:3])
cop = PA._Copper(pcb, RULES, (X0 - 1, Y0 - 1, X0 + N * P, Y0 + N * P))
# (one long track, and sixty short ones round about, more than are asked of at a time)
rnd = np.random.default_rng(3)
from_, by_ = rnd.uniform((X0 - 1, Y0 - 1), (X0 + N * P, Y0 + N * P), (60, 2)), rnd.uniform(-0.3, 0.3, (60, 2))
cop.segs = [(types.SimpleNamespace(net_id=nid['WALL'], layer=L_, start_x=x_, start_y=y_, end_x=x_ + dx_, end_y=y_ + dy_), 0.06)
            for (x_, y_), (dx_, dy_), L_ in [((X0 + 1.1, Y0 + 2.3), (2.3, 0.8), 'B.Cu'), *zip(from_.tolist(), by_.tolist(), 30 * ['B.Cu', 'F.Cu'])]]
aim = rnd.uniform((X0 - 1, Y0 - 1), (X0 + N * P, Y0 + N * P), (600, 2))
same, open__ = True, 0
for r in ('C1', 'C3', 'C4', 'C6', 'S2', 'W5'):
    q = pcb.footprints[r].pads[0]
    for layer in ('B.Cu', 'F.Cu'):
        fast = cop.seen((q.global_x, q.global_y), aim, q.net_id, layer)
        same &= fast.tolist() == [cop.clear((q.global_x, q.global_y), tuple(t), q.net_id, layer) for t in aim]
        open__ += int(fast.sum())
        T, ok_ = cop.ways((q.global_x, q.global_y), aim, q.net_id, layer)
        for k_ in (0, 1):
            # (one that needs no turn is one way, the first)
            same &= ok_[k_].tolist() == [not (k_ and np.allclose(v, t)) and cop.clear((q.global_x, q.global_y), tuple(v), q.net_id, layer) and cop.clear(tuple(v), tuple(t), q.net_id, layer)
                                         for v, t in zip(T[k_], aim)]
check('6. ...all tracks out of a pad asked at once are answered as each alone is, straight and by either turn', same and 200 < open__ < 6000, open__)

# (vias of its net the board has: one in the area, one far outside it, behind copper nobody here has read)
at3 = pcb.footprints['C3'].pads[0]
there = [types.SimpleNamespace(x=at3.global_x + dx, y=at3.global_y + dy, size=0.45, drill=0.2, net_id=at3.net_id, layers=['F.Cu', 'B.Cu']) for dx, dy in ((0.0, 0.9), (0.0, 14.0))]
pcb.vias += there
got = next(a for a in PA.pad_agents(pcb, R, RULES, lanes, R.valid, balls, FL.STEP_MM, FL.VIA) if a.key == 'C3.1').barrels
del pcb.vias[-2:]
check('6. ...a via the board has is a way only where the copper on the way to it is read', [q for _p, q, _v in got] == [(there[0].x, there[0].y)], got)

J = array('J1')
balls = {}
for b, n in J.sup.items():
    balls.setdefault(n, []).append((b, FL.sites_of(J, b)))
B = {a.key.split('.')[0]: a for a in PA.pad_agents(pcb, J, RULES, lanes, J.valid, balls, FL.STEP_MM, FL.VIA)}
check('7. behind the connector the rail\'s pad, no pin of the rail near, has a via of its own; the ground pad a pin\'s to share',
      set(B) == {'K1', 'K2'} and B['K1'].places and not B['K1'].places[0][3] and B['K2'].places[0][3] == {J.ball['25']},
      {k: a.places[:1] for k, a in B.items()})
check('7. ...the ground pad\'s via ends the matter, the rail\'s has its net still to be routed on', B['K2'].poured and not B['K1'].poured)
# ---- as parties of the search
x = types.SimpleNamespace(pcb=pcb, Rs=[R, J], rules=RULES, nid={i: i for i in lanes})
S = {q.ref: SI.read_array(q, LAYERS) for q in x.Rs}
lines = {q.ref: ([q.xy((i, 0))[0] for i in range(q.ni)], [q.xy((0, j))[1] for j in range(q.nj)]) for q in x.Rs}
R.un0 = set(R.un0) | {of(8, 3)}
x.rims = {q.ref: np.zeros((S[q.ref].nl, len(S[q.ref].edge))) for q in x.Rs}         # (every place at the rims open)
for q in x.Rs:
    S[q.ref].outline = lambda net: [c[:2] for z in pcb.zones if z.net_id == net for c in z.polygon]
    SI.agents_of(S[q.ref])
number_ = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
free_ = [a.key[1] for a in S['U1'].agents if a.flat]
gone_ = []
for b_ in free_:
    SI.agents_of(S['U1'], own={number_[b_]})
    gone_ += [(b_, {a.key[1] for a in S['U1'].agents if a.flat})]
check('19. a ball said to have a via of its own goes out on its own layer no more, whichever of them it is, and only that one', len(free_) > 2 and all(g == set(free_) - {b_} for b_, g in gone_),
      [(number_[b_], len(free_) - len(g)) for b_, g in gone_ if g != set(free_) - {b_}])
SI.agents_of(S['U1'])
said = io.StringIO()
with contextlib.redirect_stdout(said):
    parties = SI.pads_of(x, S, SI.side_bars(RULES), lines)
name = {i: nm for nm, i in nid.items()}
check('8. every ball that joins something is a party, one the array calls cut off on the bare part too', of(8, 3) in R.sup and set(R.sup) == {a.key[1] for a in S['U1'].agents},
      set(R.sup) - {a.key[1] for a in S['U1'].agents})
def ways_on():
    with contextlib.redirect_stdout(io.StringIO()):
        return {a.key: a for a in SI.pads_of(x, S, SI.side_bars(RULES), lines) if isinstance(a, OS.On)}


# (one poured net told that its pour is beside the array: its way on is asked for too, as far as the pour)
open_, was = x.rims, S['U1'].pour.get(nid['GND'])
S['U1'].pour[nid['GND']] = np.ones(S['U1'].n)
free = ways_on()
x.rims = {r: np.random.default_rng(1).uniform(0, 2, v.shape) for r, v in open_.items()}
paid = ways_on()
x.rims = open_
if was is None:
    del S['U1'].pour[nid['GND']]
else:
    S['U1'].pour[nid['GND']] = was
rims = np.random.default_rng(1).uniform(0, 2, open_['U1'].shape)
check('8. ...each pays what its end at the edge costs there, one on to its pour as one on to a pad',
      {'GND', 'REF'} <= {name[a.net] for a in paid.values()} and all(np.allclose(a.run[S['U1']] - free[k].run[S['U1']], rims) for k, a in paid.items()),
      sorted({name[a.net] for a in paid.values()}))
pads = {a.key[1].split('.')[0]: a for a in parties if isinstance(a, OS.Pad)}
ons = sorted({name[a.net] for a in parties if isinstance(a, OS.On)})
check('8. each pad with a way is a party, the one walled in by others is named and none',
      {'C1', 'C2', 'C3', 'C4', 'C5', 'C6', 'K1', 'K2'} <= set(pads) and 'CB' not in pads and 'CB.1 (REF)' in said.getvalue(), (sorted(pads), said.getvalue()))
check('8. ...a way on to find for the nets with a pad here and no pour, a poured net\'s none', {'REF', 'RAIL', 'VCC'} <= set(ons) and 'GND' not in ons, ons)
search = OS.Search(list(S.values()), [], {}, [], log=lambda *a, **k: None, pads=parties)
ok = search.rounds() or search.turns()
k = ('U1', of(8, 6))
w = search.way[('on', k)]
check('9. a via beside its net\'s pour is not the end: the ball whose pour lies off the array has a via and a way out of it from there',
      search.way[k] is not None and search.piece(k) != OS.OUT and w[4] is not None and w[4][-1][1] in S['U1'].edge and S['U1'].xy(w[4][-1][1])[0] > ball_xy(8, 6)[0]
      and all(search.piece(k2) == OS.OUT for k2, a in search.others.items() if isinstance(a, OS.Pad) and a.net == nid['GND']), (search.way[k], w))
clash = [k for k, w in search.way.items() if w is not None and (search.foes(k, w, search.cu[k][0]) or search.adrift(k))]
tracks, vias = [], []
for q in x.Rs:
    with contextlib.redirect_stdout(io.StringIO()):
        SI.write_back(S[q.ref], search, {})
    for got in (FL.supply_copper(q, RULES), FL.pads_copper(q, RULES)):
        tracks += got[0]
        vias += got[1]
    for key, r_ in q.routes.items():
        pts = [(q.pad_layer, (pd.global_x, pd.global_y)) for pd in q.others[key][1][:1]] + [(L, q.xy(p)) for L, p in r_['pts']]
        tracks += [{'start': a, 'end': b, 'layer': L2, 'net_id': q.others[key][0], 'width': 0.1} for (L1, a), (L2, b) in zip(pts, pts[1:]) if math.dist(a, b) > 1e-6]
        if r_['via'] is not None:
            v_ = q.xy(r_['via'])
            vias.append({'x': v_[0], 'y': v_[1], 'size': 0.45, 'drill': 0.2, 'net_id': q.others[key][0]})
    for net_, pts in q.told[2]:
        tracks += [{'start': q.xy(p), 'end': q.xy(p2), 'layer': L2, 'net_id': net_, 'width': 0.1} for (L1, p), (L2, p2) in zip(pts, pts[1:]) if p != p2]
want = [(k, '1', a.at[0], a.at[1], 0.0, a.layer, a.net) for k, a in pads.items()]
left = FL.joined(want, tracks, vias)
ref = [v for v in vias if v['net_id'] == nid['REF']]
isle = [v for v in vias if v['net_id'] == nid['ISLE']]
check('9. ...a ball beside which no pour of its net lies has its via where one does', len(isle) == 1 and ISLE[0] < isle[0]['x'] < ISLE[2] and ISLE[1] < isle[0]['y'] < ISLE[3], (isle, ISLE))
check('9. every party served, and every pad joined to a via of its net by the copper as drawn; one via for the reference ball and its capacitor',
      ok and not clash and not left and len(ref) == 1, (ok, clash, left, ref))
bad = []
for i, t in enumerate(tracks):
    bad += [('track', name[t['net_id']], name[u['net_id']]) for u in tracks[i + 1:] if u['net_id'] != t['net_id'] and u['layer'] == t['layer']
            and FL.seg_gap(t['start'], t['end'], u['start'], u['end']) < 0.1 + 0.09 - 1e-6]
    bad += [('via', name[t['net_id']], name[v['net_id']]) for v in vias if v['net_id'] != t['net_id'] and FL.seg_dist((v['x'], v['y']), t['start'], t['end']) < 0.225 + 0.05 + 0.09 - 1e-6]
for i, v in enumerate(vias):
    for u in vias[i + 1:]:
        d = math.dist((v['x'], v['y']), (u['x'], u['y']))
        bad += [('holes', name[v['net_id']], name[u['net_id']])] if d < (0.7 if u['net_id'] == v['net_id'] else 0.7) - 1e-6 else []
check('10. no copper of two nets nearer than the clearance, no two holes nearer than the rule', not bad and len(vias) > 8, bad[:6])
check('11. the balls\' copper as drawn is the search\'s plan', FL.serve(R)[0] == R.told[0][0], FL.serve(R)[0])

# ---- 12: a pad close by outside
R, J = array('U1'), array('J1', searched=True)
x = types.SimpleNamespace(A=R, Bs=[J], Rs=[R, J], pcb=pcb, rules=RULES, nid={i: i for i in lanes}, along=lambda q: q[0], layers=LAYERS, plane=dict.fromkeys(LAYERS, (0.0, 0.0)),
                          short=dict.fromkeys(LAYERS, (0.0, 0.0)))
S = {q.ref: SI.read_array(q, LAYERS) for q in x.Rs}
rim = {q.ref: (*q.xy((0, 0)), *q.xy((q.ni - 1, q.nj - 1))) for q in x.Rs}
import whole_frame  # noqa: E402
x.GP = types.SimpleNamespace(face=rim['U1'][2])
x.RW = types.SimpleNamespace(SB=rim['U1'], scut=9.0, cut=0.0, frame=lambda q: q, box=rim, wf=whole_frame,
                             G=types.SimpleNamespace(f0=8.0, f1=12.0, L=40.0, s=lambda q: q[1], order=lambda v, cut, p=None: v))
gap = types.SimpleNamespace(oa=np.zeros(len(S['U1'].edge)), ob={L: np.zeros(len(S['J1'].edge)) for L in LAYERS},
                            weight=lambda *a: 0.0)
lines = {q.ref: ([q.xy((i, 0))[0] for i in range(q.ni)], [q.xy((0, j))[1] for j in range(q.nj)]) for q in x.Rs}
bars = SI.side_bars(RULES)
x.rims = {q.ref: np.zeros((S[q.ref].nl, len(S[q.ref].edge))) for q in x.Rs}
shut_ = [k for k, c in enumerate(S['U1'].edge) if abs(S['U1'].xy(int(c))[0] - ball_xy(3, 0)[0]) < 0.01]
x.rims['U1'][0][shut_] = OS.SHUT         # (the place straight before the ball: the lanes' route may not stand there)
goals = SI.targets(x, S, {'J1': gap}, rim, [(S[q.ref], bars, *map(np.asarray, lines[q.ref])) for q in x.Rs])
want = {'U1': {of(3, 0)}, 'J1': {J.ball[str(2 * 8 + 2)]}}
check('12. a ball and a pin with the next pad of their net close outside, on their layer, have it to run to; no rail\'s pin, no ball with one far off',
      {k: set(v) for k, v in goals.items()} == want, ({k: sorted(v) for k, v in goals.items()}, want))
check('12. ...by no place at the edge where the lanes\' route may not stand', goals['U1'][of(3, 0)].run[shut_].min() >= OS.NONE and goals['U1'][of(3, 0)].run.min() < 2)
# (a layer a plane's, a run there priced four vias and a twentieth of one a millimetre: what every net that is no lane pays to leave its part on it, and to run on along it)
edge_, low_ = {}, {}
for L_ in (None, *goals['U1'][of(3, 0)].low):
    y_ = types.SimpleNamespace(**{k: v for k, v in vars(x).items() if k != 'rims'}, front_at=None)
    y_.short = {**x.short, L_: (4.0, 0.05)}
    edge_[L_] = SI.rim_of(y_, S['U1'])
    low_[L_] = SI.targets(y_, S, {'J1': gap}, rim, [(S[q.ref], bars, *map(np.asarray, lines[q.ref])) for q in x.Rs])['U1'][of(3, 0)]
ok_ = []
for L_ in low_:
    if L_ is None:
        continue
    r_, on_, was_ = S['U1'].row[L_], low_[L_].low[L_][0], low_[None].low[L_][0]
    at_ = was_ < OS.NONE
    mm_ = (was_ - edge_[None][r_] - FL.STEP_MM * math.dist(low_[None].end[1], FRONT['H1'][:2])) / FL.STEP_MM
    ok_ += [np.allclose(np.delete(edge_[L_] - edge_[None], r_, 0), 0) and np.allclose(edge_[L_][r_] - edge_[None][r_], 4 * FL.VIA) and at_.any()
            and np.allclose((on_ - was_)[at_], (FL.VIA * (4 + 0.05 * mm_))[at_]) and np.allclose((low_[L_].left - low_[None].left)[r_], 4 * FL.VIA) and np.allclose(low_[L_].run, low_[None].run)]
check('17. out of its part on a plane\'s layer, and on along it to its pad, a net that is no lane pays what a lane pays', ok_ and all(ok_), (ok_, list(low_)))
kinds_, got_ = SI.route_layers.plane_kinds, {}
for k_ in ('-', 'pwr'):
    SI.route_layers.plane_kinds = lambda p, ls, k_=k_: {'F.Cu': '-', 'In1.Cu': 'gnd', 'In2.Cu': k_, 'B.Cu': '-'}
    y_ = types.SimpleNamespace(pcb=pcb, layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'])
    got_[k_] = [tuple(SI.off_planes(y_)[L_]) for L_ in y_.layers], [tuple(SI.planes(y_)[L_]) for L_ in y_.layers]
SI.route_layers.plane_kinds = kinds_
check('17. ...where an inner layer carries no plane; where every one does it pays nothing, a lane its via',
      got_['-'][0] == got_['-'][1] and got_['-'][0][1][0] > 1 and set(got_['pwr'][0]) == {(0.0, 0.0)} and [q[0] for q in got_['pwr'][1]] == [0.0, 1.0, 1.0, 0.0], got_)
for q in x.Rs:
    SI.agents_of(S[q.ref], (), goals[q.ref])
search = OS.Search(list(S.values()), [], {}, [], log=lambda *a, **k: None)
ok = search.rounds() or search.turns()
ends, legs_ = {}, []
for q in x.Rs:
    with contextlib.redirect_stdout(io.StringIO()):
        SI.write_back(S[q.ref], search, {})
    for b in goals[q.ref]:
        pad_ = next(p for p in pcb.footprints[q.ref].pads if q.ball[p.pad_number] == b)
        r_ = q.routes.get('#%d.%s' % (pad_.net_id, pad_.pad_number))
        ends[name[pad_.net_id]] = r_ and (r_['via'], tuple(round(v, 3) for v in r_['on'][-1]))
        legs_ += [] if not r_ else [(b_[0] - a_[0], b_[1] - a_[1]) for a_, b_ in zip([q.xy(r_['exit'][1]), *r_['on']], r_['on'])]
rail = search.way[('J1', J.ball['1'])]
check('12. ...each laid flat, written out to the pad\'s middle, and the rail\'s pin on a via of its own or its neighbour\'s',
      ok and ends == {'HOPA': (None, tuple(round(v, 3) for v in FRONT['H1'][:2])), 'HOPJ': (None, tuple(round(v, 3) for v in FRONT['H3'][:2]))}
      and (rail[2] is not None or rail[3] is not None), (ok, ends, rail and rail[2:4]))
check('12. ...in the eight directions a track runs in, each by one turn at most', 2 <= len(legs_) <= 4 and all(min(abs(a_), abs(b_), abs(abs(a_) - abs(b_))) < 1e-6 for a_, b_ in legs_), legs_)

# (what stands on the board beside the straight way to that pad: a via of another net's, a track, a via of its own net's)
import types as _t  # noqa: E402
e_ = [S['U1'].xy(int(c)) for c in S['U1'].edge]
g_ = goals['U1'][of(3, 0)]
k_ = int(np.argmin(g_.run))
mid_ = tuple((e_[k_][i] + FRONT['H1'][i]) / 2 for i in (0, 1))
free_, vias_, segs_, runs_ = g_.run < OS.NONE, pcb.vias, pcb.segments, {}
for what_, net_, add_ in (('a via', 999, 'via'), ('a track across it', 999, 'track'), ('a via of its own net', pcb.footprints['H1'].pads[0].net_id, 'via')):
    if add_ == 'via':
        pcb.vias = [*vias_, _t.SimpleNamespace(x=mid_[0], y=mid_[1], size=0.45, drill=0.2, net_id=net_, layers=['F.Cu', 'B.Cu'])]
    else:
        pcb.segments = [*segs_, _t.SimpleNamespace(start_x=mid_[0] - 0.2, start_y=mid_[1], end_x=mid_[0] + 0.2, end_y=mid_[1], width=0.1, net_id=net_, layer='F.Cu')]
    y = copy.copy(x)
    y.A, y.Bs = array('U1'), [J]
    y.Rs = [y.A, J]
    S_ = {q.ref: SI.read_array(q, LAYERS) for q in y.Rs}
    got_ = SI.targets(y, S_, {'J1': gap}, rim, [(S_[r.ref], bars, *map(np.asarray, lines[r.ref])) for r in y.Rs])['U1'].get(of(3, 0))
    runs_[what_] = None if got_ is None else got_.run < OS.NONE
    pcb.vias, pcb.segments = vias_, segs_
shut = lambda w: runs_[w] is None or not runs_[w][k_] and not (runs_[w] & ~free_).any()          # noqa: E731
check('12. ...by no way that passes too near a via or a track that stands there; one of its own net is none to it',
      free_[k_] and shut('a via') and shut('a track across it') and runs_['a via of its own net'] is not None and np.array_equal(runs_['a via of its own net'], free_),
      {w: None if v is None else int(v.sum()) for w, v in runs_.items()})
# (a pad of its net on the back, nearer than that one: right beneath it, or beside it)
twin = copy.copy(pcb.footprints['H1'].pads[0])
twin.component_ref, twin.layers, runs_ = 'H1B', ['B.Cu', 'B.Mask'], {}
pcb.footprints['H1B'] = _t.SimpleNamespace(pads=[twin], layer='B.Cu')
for what_, by_ in (('beneath', 0.15), ('beside', 0.7)):
    twin.global_y = FRONT['H1'][1] + by_
    runs_[what_] = SI.targets(x, S, {'J1': gap}, rim, [(S[r.ref], bars, *map(np.asarray, lines[r.ref])) for r in x.Rs])['U1'].get(of(3, 0))
del pcb.footprints['H1B']
check('12. ...a pad of its net on the back right beneath that one is the same place, though it stands nearer; one beside it is another, and a via its way there',
      runs_['beneath'] is not None and np.array_equal(runs_['beneath'].run, g_.run) and runs_['beside'] is None, runs_)

# (the pad farther out than it stands aside, and a via of another net's where the way there that runs diagonally first turns: the straight run first)
pad_ = pcb.footprints['H1'].pads[0]
was_ = pad_.global_x, pad_.global_y
pad_.global_y = min(p[1] for p in e_) - 3.0
turns_ = {}
for what_ in ('free', 'a via at the turn'):
    y = copy.copy(x)
    y.A, y.Bs = array('U1'), [J]
    y.Rs = [y.A, J]
    S_ = {q.ref: SI.read_array(q, LAYERS) for q in y.Rs}
    n_ = SI.targets(y, S_, {'J1': gap}, rim, [(S_[r.ref], bars, *map(np.asarray, lines[r.ref])) for r in y.Rs])['U1'][of(3, 0)]
    if what_ == 'free':
        k_ = next(k for k, u in enumerate(e_) if n_.run[k] < OS.NONE and 0.9 < abs(u[0] - pad_.global_x) < 2.5 and u[1] == min(p[1] for p in e_))
        at_ = n_.turn[None][k_]
        pcb.vias = [*vias_, _t.SimpleNamespace(x=float(at_[0]), y=float(at_[1]), size=0.2, drill=0.1, net_id=999, layers=['F.Cu', 'B.Cu'])]
    turns_[what_] = float(n_.run[k_]), tuple(round(float(v), 6) for v in n_.turn[None][k_])
    line_ = [e_[k_], *n_.drawn((0.0, k_))]
pcb.vias = vias_
(run0_, turn0_), (run1_, turn1_) = turns_['free'], turns_['a via at the turn']
check('12. ...diagonally first, or straight first where something stands on that way, as long',
      abs(turn0_[0] - pad_.global_x) < 1e-6 and abs(turn1_[0] - e_[k_][0]) < 1e-6 and run0_ == run1_ < OS.NONE
      and len(line_) == 3 and line_[-1] == (pad_.global_x, pad_.global_y), (turns_, e_[k_], line_))
pad_.global_x, pad_.global_y = was_

# (the ball's pad moved onto the lattice of the other part, between its pins: a party there itself, whose via is its own to find)
pad_ = pcb.footprints['H1'].pads[0]
was_ = pad_.global_x, pad_.global_y
box_ = FL.box_of(J)
got_ = []
for at_ in ((box_[0] + 0.15, (box_[1] + box_[3]) / 2), was_):
    pad_.global_x, pad_.global_y = at_
    y = copy.copy(x)
    y.A, y.Bs = array('U1'), [J]
    y.Rs = [y.A, J]
    S_ = {q.ref: SI.read_array(q, LAYERS) for q in y.Rs}
    goals_ = SI.targets(y, S_, {'J1': gap}, rim, [(S_[r.ref], bars, *map(np.asarray, lines[r.ref])) for r in y.Rs])
    SI.agents_of(S_['U1'], (), goals_['U1'])
    got_.append(next((a.walk is not None, a.goal is not None and a.goal.theirs, a.goal is not None and a.goal.end) for a in S_['U1'].agents if a.key == ('U1', of(3, 0))))
there_, here_ = got_
check('12. a ball whose pad close by stands on another part\'s lattice may go down by itself, and brings that pad no via: it finds its own', there_ == (True, True, None), there_)
check('12. ...any other brings its pad the via, or has none to go down by', not here_[1] and here_[0] == (here_[2] is not None), here_)

# (the ball's pad moved straight outside its own array: the via at that pad stands a step past the array's lattice)
rim_ = FL.box_of(array('U1'))
far_, near_, kept_ = RE.via_pitch(RULES['via_size'], RULES['clearance'], RULES), 0, []
for down in (0.35, 0.6, 0.85):
    pad_.global_x, pad_.global_y = (rim_[0] + rim_[2]) / 2, rim_[1] - down
    y = copy.copy(x)
    y.A, y.Bs = array('U1'), [J]
    y.Rs = [y.A, J]
    S_ = {q.ref: SI.read_array(q, LAYERS) for q in y.Rs}
    y.rims = {k: np.zeros_like(v) for k, v in x.rims.items()}
    goals_ = SI.targets(y, S_, {'J1': gap}, rim, [(S_[r.ref], bars, *map(np.asarray, lines[r.ref])) for r in y.Rs])['U1']
    SI.agents_of(S_['U1'], (), goals_)
    a = next((a for a in S_['U1'].agents if a.key == ('U1', of(3, 0)) and a.goal is not None and a.goal.end is not None and a.walk is not None), None)
    if a is None:
        continue
    off_ = np.array([math.dist(S_['U1'].xy(c), a.goal.end[1]) for c in range(S_['U1'].n)])
    near_ += int((S_['U1'].place(a.net) & (off_ < far_ - 1e-6)).sum())
    kept_.append((bool(a.walk.any()), float(off_[a.walk].min()) if a.walk.any() else 9e9))
pad_.global_x, pad_.global_y = was_
if not near_:
    raise SystemExit('BROKEN TEST: no place of the array\'s stands near the via at the pad')
check('12. a ball that goes down by a via of its own on the way to its pad keeps it a via\'s pitch from the one at that pad: two holes of one net',
      kept_ and all(any_ and v >= far_ - 1e-6 for any_, v in kept_), (kept_, near_, far_))

# ---- 20: the pin's net joined already, by a track from its pad to the one close by, as the bus before this one leaves it
from kicad_parser import Segment  # noqa: E402
pin_, hop_ = next(p for p in pcb.footprints['J1'].pads if p.net_name == 'HOPJ'), pcb.footprints['H3'].pads[0]
at_, got_ = (hop_.global_x, hop_.global_y), []
for laid_ in ([], [Segment(pin_.global_x, pin_.global_y, *at_, 0.1, 'F.Cu', pin_.net_id)]):
    pcb.segments += laid_
    y = copy.copy(x)
    y.Bs = [array('J1', searched=True)]
    y.Rs = [y.A, *y.Bs]
    S_ = {q.ref: SI.read_array(q, LAYERS) for q in y.Rs}
    goals_ = SI.targets(y, S_, {'J1': gap}, rim, [(S_[r.ref], bars, *map(np.asarray, lines[r.ref])) for r in y.Rs])['J1']
    b_ = y.Bs[0].ball[pin_.pad_number]
    got_.append((pin_.pad_number in y.Bs[0].served, b_ in y.Bs[0].sup, b_ in goals_))
    del pcb.segments[len(pcb.segments) - len(laid_):]
check('20. a pin whose net a track of the board joins already asks for no via and no way out; without that track it has both to find',
      got_ == [(False, True, True), (True, False, False)], got_)
# (...and the via at a pad close by stands clear of another net's track, on whatever layer that runs)
wall_ = Segment(at_[0] - 2, at_[1] + 0.1, at_[0] + 2, at_[1] + 0.1, 0.1, 'B.Cu', nid['WALL'])
vias_ = []
for laid_ in ([], [wall_]):
    pcb.segments += laid_
    vias_.append(SI.pad_via(x, hop_, at_, [], SI.board_copper(x, S, [at_], 0.1), 'F.Cu'))
    del pcb.segments[len(pcb.segments) - len(laid_):]
need_ = RULES['via_size'] / 2 + RULES['clearance'] + 0.05
check('20. ...the via a net brings to its pad stands in that pad, and beside it where another net\'s track runs beneath, clear of that',
      math.dist(vias_[0][1], at_) < 1e-6 and vias_[1] and need_ - 1e-6 <= at_[1] + 0.1 - vias_[1][1][1] < need_ + 0.1, [v and v[1] for v in vias_])

# ---- 13: the pulls' rail pads: two parts given a second pad on a lane's net, one beneath the array, one far off
far_gnd = next(r for r, fp in pcb.footprints.items() if r.startswith('TP') and fp.pads[0].net_name == 'GND')
lane_ = next(p for p in pcb.footprints['U1'].pads if p.net_id in lanes)
for r in ('C3', far_gnd):
    q = copy.copy(pcb.footprints[r].pads[0])
    q.pad_number, q.net_id, q.net_name = '2', lane_.net_id, lane_.net_name
    pcb.footprints[r].pads.append(q)
said_ = [RE.sure_area(pcb, r, RULES) for r in ('U1', 'J1')]
boxes_ = [FL.box_of(q) for q in x.Rs]
names_ = lambda ps: sorted(f'{p.component_ref}.{p.pad_number}' for p in ps)             # noqa: E731
check('13. a pull\'s rail pad beneath the array is the search\'s, one far off is tied before it',
      names_(field_ties.rails_before(pcb, {'U1', 'J1'}, {lane_.net_name})) == sorted(['C3.1', far_gnd + '.1'])
      and names_(field_ties.rails_before(pcb, {'U1', 'J1'}, {lane_.net_name}, searched=said_)) == [far_gnd + '.1'])
check('13. ...the ground said to be a lattice\'s lies in it, and holds every pad of its part',
      all(b[0] <= a[0] and b[1] <= a[1] and a[2] <= b[2] and a[3] <= b[3] for a, b in zip(said_, boxes_))
      and all(a[0] <= p.global_x <= a[2] and a[1] <= p.global_y <= a[3] for a, r in zip(said_, ('U1', 'J1')) for p in pcb.footprints[r].pads), (said_, boxes_))

# ---- 14: the pads of the lanes' own nets
num_of = {(p.component_ref, p.pad_number): p for f in pcb.footprints.values() for p in f.pads}
x14 = types.SimpleNamespace(pcb=pcb, Rs=[R, J], rules=RULES, rims=x.rims, legs=['a', 'j', 'u'], nid={'a': nid['B0_0'], 'j': nid['JOINED'], 'u': nid['B0_8']},
                            pads={'a': (num_of['U1', 'A1'], num_of['J1', '30']), 'j': (num_of['U1', 'A2'], num_of['J1', '32']), 'u': (num_of['U1', 'I1'], num_of['J1', '34'])})
said = io.StringIO()
with contextlib.redirect_stdout(said):
    hangs = {a.key[1]: a for a in SI.lane_pads(x14, S, SI.side_bars(RULES), lines, {'a': ('a', 0), 'j': ('j', 0), 'u': ('u', 0)})}
check('14. the capacitor on the lane\'s net under the array hangs on its lane; the one its copper joins is none, nor the one beneath its own ball',
      'C7.1' in hangs and 'C9.1' not in hangs and 'CC.1' not in hangs and all(a.lane == 'a' and a.end == 0 for a in hangs.values() if a.net == nid['B0_0']), (sorted(hangs), said.getvalue()))
was_ = OS.Side.place
OS.Side.place = lambda self, net: np.zeros(self.n, bool)          # (beside another net's pad on that face: no via may stand in any ball)
try:
    with contextlib.redirect_stdout(io.StringIO()):
        shut_ = {a.key[1]: a for a in SI.lane_pads(x14, S, SI.side_bars(RULES), lines, {'a': ('a', 0), 'j': ('j', 0), 'u': ('u', 0)})}
    _st, more_ = SI.lane_end(S['U1'], num_of['U1', 'I1'], pcb.nets[nid['B0_8']], RULES['via_size'])
finally:
    OS.Side.place = was_
check('14. ...and where no via may stand in that ball the pad beneath it hangs on its lane like any other, the lane asked for none there',
      'CC.1' in shut_ and shut_['CC.1'].lane == 'u' and float(more_.min()) < OS.SHUT and int((more_ < OS.SHUT).sum()) > 1, (sorted(shut_), float(more_.min())))
h, R.far_keep = hangs['C7.1'], frozenset({'C7.1'})
with contextlib.redirect_stdout(io.StringIO()):
    held_ = {a.key[1]: a for a in SI.lane_pads(x14, S, SI.side_bars(RULES), lines, {'a': ('a', 0), 'j': ('j', 0), 'u': ('u', 0)})}
R.far_keep = frozenset()
check('14. ...one the field laid before walled in is left to no later step: it hangs on its lane', h.later == len(h.ways) - 1 and held_['C7.1'].later is None
      and len(held_['C7.1'].ways) == len(h.ways) - 1 and held_['CE.1'].later is not None, (h.later, held_['C7.1'].later))
ball_ = S['U1'].R.ball['A1']
c0 = ball_[0] * S['U1'].nj + ball_[1]
# (the lane out of its ball by the side of the array, on its pads' layer: two steps, and its other end nowhere)
line_ = [(0, (ball_[0] - k) * S['U1'].nj + ball_[1]) for k in range(3)]
lane = OS.Lane('a', nid['B0_0'], [(S['U1'], [(c0, 0.0, [], [])], np.zeros(S['U1'].n)), (S['J1'], [], np.zeros(S['J1'].n))], 1)
o = hangs['B0_0']
tp = next(a for k, a in hangs.items() if k == 'CE.1')
check('15. the test point far off and every lattice gets its lane one way out, no pad of its own; one a via\'s worth of track off hangs still',
      isinstance(o, OS.Out) and not isinstance(tp, OS.Out) and tp.at is not None and not any(k.startswith('TP') for k in hangs) and 'B0_0 (TP' in said.getvalue(), (sorted(hangs), said.getvalue()))
ce = next(p for p in pcb.nets[nid['B0_0']].pads if p.component_ref == 'CE')
rims_, ce.drill, x14.rims = x14.rims, 0.2, {k: v + 0.25 for k, v in x14.rims.items()}
with contextlib.redirect_stdout(io.StringIO()):
    again_ = {a.key[1]: a for a in SI.lane_pads(x14, S, SI.side_bars(RULES), lines, {'a': ('a', 0), 'j': ('j', 0), 'u': ('u', 0)})}
ce.drill, x14.rims = 0.0, rims_
off_ = [float(min(np.hypot(S['U1'].xy(int(c))[0] - p.global_x, S['U1'].xy(int(c))[1] - p.global_y) for c in S['U1'].edge)) for p in pcb.nets[nid['B0_0']].pads if p.component_ref == 'CE']
check('15. a drilled pad is one elsewhere, however near; its lane pays what a lane\'s end pays at that rim, and nothing of the way from there to it',
      'CE.1' not in again_ and abs(float(again_['B0_0'].reach[S['U1']].min()) - 0.25) < 1e-9 and off_[0] > 2.0, (sorted(again_), off_))
s14 = OS.Search(list(S.values()), [lane], {'a': types.SimpleNamespace(bus=0, room=None, passing=None, place=lambda *_a: [])}, ['a'], log=lambda *a, **k: None, pads=[h, tp, o])
s14.pen, s14.cu = True, {}
# (left to the later steps, the last way it has: too dear here, asked below)
near14, h.round = h.round, {s: v + 50.0 for s, v in h.round.items()}
got = {}
for what, v in (('flat', None), ('by a via', line_[2][1])):
    s14.set_('a', (0.0, ('F.Cu', 'F.Cu'), ((line_, v), ([(0, S['J1'].nj * 3 + 3)], None)), None, (0, 0), {'thru': None, 'via': {}, 'on': ('F.Cu',)}))
    s14.set_(h.key, s14.ask(h.key))
    w = s14.way[h.key]
    R.told = SI.told(S['U1'], s14)
    xy_ = [(L, S['U1'].R.xy(divmod(c, S['U1'].nj))) for L, c in line_]
    tr = [{'start': a, 'end': b_, 'layer': 'F.Cu', 'net_id': nid['B0_0'], 'width': 0.1} for (_l, a), (_m, b_) in zip(xy_, xy_[1:])]
    vi = [{'x': xy_[2][1][0], 'y': xy_[2][1][1], 'size': 0.45, 'drill': 0.2, 'net_id': nid['B0_0']}] if v is not None else []
    with contextlib.redirect_stdout(io.StringIO()):
        t2, v2 = FL.pads_copper(R, RULES)
    more = [{'start': R.xy(p), 'end': R.xy(q), 'layer': L2, 'net_id': n_, 'width': 0.1} for n_, pts in R.told[2] for (_L, p), (L2, q) in zip(pts, pts[1:]) if n_ == nid['B0_0']]
    keep, R.told = R.told, (R.told[0], [q for q in R.told[1] if q[0] == 'C7.1'], [], {}, {})
    sup, R.sup, R.ties, R.let = R.sup, {}, {}, {}
    with contextlib.redirect_stdout(io.StringIO()):
        lost = [FL.read_back([R], q, vi + v2) for q in (tr + t2 + more, tr + more, t2 + more)]
    R.sup, R.told = sup, keep
    got[what] = w[2] is not None, lost, [q[4] is not None for q in keep[1] if q[0] == 'C7.1'], len(SI.held(S['U1'], s14)[0])
    if v is None:
        s14.set_(tp.key, s14.ask(tp.key))
        same = s14.way[tp.key][2], [q[4] for q in SI.told(S['U1'], s14)[1] if q[0] == tp.key[1]]
        s14.off(tp.key)
        # (a lane that comes out at the rim by itself has its way out; one that stops a step short of it, one of its own)
        s14.off(h.key)
        away = []
        for n in (3, 2):
            s14.off('a')
            s14.set_('a', (0.0, ('F.Cu', 'F.Cu'), ((line_[:n], v), ([(0, S['J1'].nj * 3 + 3)], None)), None, (0, 0), {'thru': None, 'via': {}, 'on': ('F.Cu',)}))
            s14.set_(o.key, s14.ask(o.key))
            told_, w = SI.told(S['U1'], s14), s14.way[o.key]
            away.append(([q[0] for q in told_[1]], w[7] and (w[7][1][0][1] in S['U1'].edge, [p for n_, p in told_[2] if n_ == nid['B0_0']] == [[('F.Cu', divmod(c, S['U1'].nj)) for _r, c in w[7][1][::-1]]]), w[0]))
            s14.off(o.key)
    for k in (h.key, 'a'):
        s14.off(k)
h.round = near14
s14.set_('a', (0.0, ('F.Cu', 'F.Cu'), ((line_, None), ([(0, S['J1'].nj * 3 + 3)], None)), None, (0, 0), {'thru': None, 'via': {}, 'on': ('F.Cu',)}))
h.H[:h.later] += 90.0                 # (every track of its own fought over)
early = s14.ask(h.key)
s14.stuck = True
w = s14.ask(h.key)
s14.set_(h.key, w)
gap_ = min(math.dist(h.at, S['U1'].xy(c)) for s_, q in s14.cu['a'][0] if s_ is S['U1'] for _r, c in q[0]) - FL.RE.pad_reach(num_of['C7', '1'])
R.told = SI.told(S['U1'], s14)
check('17. a pad all of whose tracks are fought over is left to the later steps: two vias more than straight from the lane\'s nearest copper', w[6] == h.later and w[2] is None
      and abs(w[0] - 2 * FL.VIA - FL.STEP_MM * gap_) < 1e-6 and abs(s14.own(h.key) - w[0]) < 1e-9, (w, gap_))
check('17. ...once the queue is stuck: till then it fights on for a track, and one no track leads to is left at once', early[6] != h.later and early[0] > 90.0, early)
s14.stuck, seen_ = False, h.reach
h.reach = {s: np.full(s.n, OS.SHUT) for s in seen_}
bare_ = s14.ask(h.key)
h.reach, s14.stuck = seen_, True
check('17. ...(no track)', bare_[6] == h.later and abs(bare_[0] - w[0]) < 1e-9, bare_)
check('17. ...no copper of it in the search, none drawn, no place kept for it', s14.cu[h.key][0] == [] and s14.drawn(h.key, w) == [] and not [q for q in R.told[1] if q[0] == 'C7.1']
      and not SI.held(S['U1'], s14)[0], (s14.cu[h.key], R.told[1]))
s14.off('a')
check('17. ...and with its lane it goes', s14.adrift(h.key))
s14.off(h.key)
h.H[:] = 0.0
check('15. ...drawn as copper of its net from the lane to the rim, not as a pad\'s', away[0][:2] == ([], None) and away[1][:2] == ([], (True, True)) and away[1][2] > 0, away)
check('14. one on the lane\'s own layer hangs on its track, and is drawn with no via', same == (None, [None]), same)
check('14. on the other face it has a via of its own to a lane that has none, and none to one that has; drawn it is joined to the lane\'s pin; without its track, '
      'or without the lane\'s, it is said to be lost', got == {'flat': (True, [[], [('C7', '1')], [('C7', '1')]], [True], 1), 'by a via': (False, [[], [('C7', '1')], [('C7', '1')]], [False], 0)}, got)
# ---- 18: a pad's track, and a via of another net on no lattice, come to on another layer: each is in the other's way
i_ = max(range(len(h.ways)), key=lambda i: max(math.dist(p, q) for p, q in zip(h.track(i), h.track(i)[1:])))
from_, to_ = max(zip(h.track(i_), h.track(i_)[1:]), key=lambda t: math.dist(*t))
mid_ = tuple((u + v) / 2 for u, v in zip(from_, to_))
side_ = (-(to_[1] - from_[1]) / math.dist(from_, to_), (to_[0] - from_[0]) / math.dist(from_, to_))
bar_, far_layer = h.cast[0][1][2], 'F.Cu' if h.layer != 'F.Cu' else 'B.Cu'
seen_ = {}
for what, off in (('on it', 0.0), ('a hair too near', bar_ - 0.01), ('clear of it', bar_ + 0.01)):
    at_ = (mid_[0] + off * side_[0], mid_[1] + off * side_[1])
    z = OS.Pad(('pad', 'ZZ.1'), nid['B0_8'], [(1.0, None, None, None, at_, ())], far_layer, (at_[0] + 3.0, at_[1] + 3.0), h.cast, h.step)
    s18 = OS.Search(list(S.values()), [lane], {'a': types.SimpleNamespace(bus=0, room=None, passing=None, place=lambda *_a: [])}, ['a'], log=lambda *a, **k: None, pads=[h, z])
    s18.cu = {}
    wh, wz = (0.0, (), None, 'a', None, None, i_, None, None), (1.0, (), None, None, None, None, 0)
    s18.set_(z.key, wz, [(S['U1'], ([], None, None, (np.zeros(0, int), np.zeros(0, int)), np.zeros(0, int)))])
    one_ = s18.crosses(h.key, wh)
    s18.off(z.key)
    stand(s18, h.key, [h.net], [(h.layer, list(zip(h.track(i_), h.track(i_)[1:])))])
    seen_[what] = one_ == {z.key}, s18.crosses(z.key, wz) == {h.key}
check('18. a pad\'s track keeps off another net\'s via that stands on no lattice, on whatever layer it is come to, and such a via off the track',
      seen_ == {'on it': (True, True), 'a hair too near': (True, True), 'clear of it': (False, False)}, seen_)
line2 = [{'start': (0.0, 0.0), 'end': (2.0, 0.0), 'layer': 'F.Cu', 'net_id': 1, 'width': 0.1}, {'start': (1.0, 1.0), 'end': (1.0, 0.0), 'layer': 'F.Cu', 'net_id': 1, 'width': 0.1}]
one_ = [('A', '1', 1.0, 1.0, 0.1, 'F.Cu', 1)]
at2 = lambda **k: [dict({'x': 2.0, 'y': 0.0, 'size': 0.4, 'net_id': 1}, **k)]          # noqa: E731
check('14. a track that ends on the middle of another is joined to it; a via that is no end of it joins nobody',
      FL.joined(one_, line2, at2()) == [] and FL.joined(one_, line2, at2(on=False)) == [('A', '1')] and FL.joined(one_, line2[1:], at2()) == [('A', '1')])

# ---- 15: the ground the search knows
out = PA.ground([(0, 0, 10, 10), (20, 0, 30, 4), (12, 40, 14, 42)])
mm = lambda a, b: round(float(PA.outside(a, [b], out)[0]), 4)            # noqa: E731
check('15. a track in a lattice, between two, through both, off them, across a corner nobody has, from far off in',
      [mm((1, 1), (9, 9)), mm((12, 2), (18, 2)), mm((-3, 2), (33, 2)), mm((15, -3), (15, -1)), mm((5, -2), (5, 5)), mm((40, 2), (25, 2)), mm((13, 30), (13, 41))] ==
      [0.0, 0.0, 6.0, 2.0, 2.0, 10.0, 0.0], [mm((1, 1), (9, 9)), mm((12, 2), (18, 2)), mm((-3, 2), (33, 2)), mm((15, -3), (15, -1)), mm((5, -2), (5, 5)), mm((40, 2), (25, 2)), mm((13, 30), (13, 41))])
r_ = np.random.default_rng(2)
a_, q_ = r_.uniform(-5, 35, (30, 2)), r_.uniform(-5, 45, (30, 2))
inside = lambda p: any(all((v[0] - u[0]) * (p[1] - u[1]) - (v[1] - u[1]) * (p[0] - u[0]) >= -1e-9 for u, v in zip(P, P[1:] + P[:1])) for P in out)          # noqa: E731
by_points = [math.dist(a, q) * np.mean([not inside(a + (q - a) * (k + 0.5) / 2000) for k in range(2000)]) for a, q in zip(a_, q_)]
check('15. ...the same as counted point by point along it', all(abs(float(PA.outside(a, [q], out)[0]) - m) < 0.06 for a, q, m in zip(a_, q_, by_points)))



def peg(rule):
    """[how near a track's middle may pass the round peg (1.6 mm) on either layer, and the slot (3 x 1 mm) beside its long wall and past its end], asked both ways"""
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'peg.kicad_pcb')
        with open(f, 'w') as h:
            h.write('''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (layers (0 "F.Cu" signal) (31 "B.Cu" signal)) (net 0 "") (net 1 "A")
  (footprint "t:C" (layer "F.Cu") (at 20 20) (property "Reference" "J9" (at 0 0) (layer "F.SilkS"))
    (pad "" np_thru_hole circle (at 0 0) (size 1.6 1.6) (drill 1.6) (layers "*.Cu" "*.Mask"))
    (pad "" np_thru_hole oval (at 0 10) (size 3 1) (drill oval 3 1) (layers "*.Cu" "*.Mask"))))''')
        if rule:
            with open(f[:-3] + 'pro', 'w') as h:
                h.write('{"board": {"design_settings": {"rules": {"min_hole_clearance": %s}}}}' % rule)
        with contextlib.redirect_stdout(io.StringIO()):
            b = parse_kicad_pcb(f)
            cu = PA._Copper(b, RULES, (10, 10, 30, 40))
        near = lambda a, q, L: next(k / 100 for k in range(400) if cu.clear(*(got := [(u[0], u[1] - k / 100) for u in (a, q)]), 1, L) and cu.seen(got[0], [got[1]], 1, L)[0])     # noqa: E731
        side = next(k / 100 for k in range(400) if cu.clear((20 + k / 100, 28), (20 + k / 100, 32), 1, 'F.Cu') and cu.seen((20 + k / 100, 28), [(20 + k / 100, 32)], 1, 'F.Cu')[0])
        return [near((18, 20), (22, 20), 'F.Cu'), near((18, 20), (22, 20), 'B.Cu'), near((18, 30), (22, 30), 'F.Cu'), side]


pegs = peg(None), peg(0.25)
check('16. a straight track keeps off a peg and a slot by the fab\'s floor, by the board\'s own rule where that asks more', pegs == ([1.05, 1.05, 0.75, 1.75], [1.1, 1.1, 0.8, 1.8]), pegs)

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
