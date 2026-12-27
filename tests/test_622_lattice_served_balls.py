#!/usr/bin/env python3
"""The lattice ends ask nothing of a ball the board already joins to its net (awx/lattice_array.py Array.served;
awx/lattice_ends.py prepare).

  python3 tests/test_622_lattice_served_balls.py

A net of one ball whose only other pad stands under its array is joined whole before the array is fanned out: a
stub on the array's face to a via beside the ball, and the via down to the pad. The group's own model drops such a
ball from its menus (group_ends.served_balls: bga_fanout.ball_has_copper). The lattice read the join as copper in
the way and the ball as one that still wanted a place: the join closes the site it stands on to every net, its own
too, so the ball was kept a SECOND via site -- or, with none left, named a ball the bare array gives no via place
and given a lane of its own out of the array. Each took a place from the balls beside it, and a bus lane there was
left with no way out.

Three balls joined beneath the array, each by a stub, a via on a site beside it and its pad under the via; a fourth
ball, of a net that leaves the array, whose one free site it shares with a joined ball:
0. the fixture: the board joins the three, and the fourth is not joined;
1. the array reads the three as served, and no other ball;
2. a served ball is asked no via site: it has no item;
3. ...and no way out: it is not named a ball the bare array gives no via place;
4. ...and no site of the pattern's is kept for it;
5. ...and it is not among the balls read back off the drawn copper;
6. its copper stays in the way: the site its via stands on is no other net's, and no track's on any layer;
7. the ball beside a joined one has the site they share: it is not left without a place, and no ball of the array is;
8. the same board WITHOUT the joins' copper: no ball is served and each of the three is asked a place again -- the
   rule reads the copper, not the shape of the net.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.09, track=0.15, via_size=0.45, via_drill=0.3, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from bga_fanout import ball_has_copper  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, X0, Y0 = 8, 0.8, 10.0, 10.0
# (the joined balls, each (row, col): ONE its other three sites under another net's pads; TWO beside ball NEXT, the two
# with one free site between them; FAR its pattern's site free, its join on the site toward the array's middle)
ONE, TWO, FAR, NEXT = (3, 3), (6, 2), (2, 5), (6, 3)
JOINED = {ONE: 'J1', TWO: 'J2', FAR: 'J3'}
SW = (-0.5, 0.5)                                    # (a join's site, in pitches off its ball: (col, row))
# (the sites under another net's pads, (col, row) in pitches: ball ONE's other three; ball TWO's two to the north;
# ball NEXT's two to the east -- the one site left free between TWO and NEXT is the one they share)
COVERED = [(2.5, 2.5), (3.5, 2.5), (3.5, 3.5), (1.5, 5.5), (2.5, 5.5), (3.5, 5.5), (3.5, 6.5)]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def num_of(rc):
    return str(rc[0] * N + rc[1])


def xy(col, row):
    return X0 + col * PITCH, Y0 + row * PITCH


def board(joins):
    """an 8 x 8 ball array: GND on a diagonal lattice of balls (its pour on In1.Cu), sixteen bus nets, the rest a net
    each with a test point off the array -- but the three balls of JOINED, each of a net whose one other pad stands on
    the back under the site SW of it. `joins`: each joined as a hand joins it -- a stub on the array's face from the
    ball to that site, a via there down to the pad"""
    names = ['GND', 'AUX'] + sorted(JOINED.values()) + [f'B{i}' for i in range(16)]
    net_of, k = {}, 0
    for i in range(N * N):
        r, c = divmod(i, N)
        if (r, c) in JOINED:
            net_of[i] = JOINED[(r, c)]
        elif (r, c) != NEXT and (r + 2 * c) % 5 == 0:
            net_of[i] = 'GND'
        elif (r, c) != NEXT and k < 16 and 1 <= r < N - 1 and (r + c) % 2:
            net_of[i] = f'B{k}'
            k += 1
        else:
            names.append(f'S{i}')
            net_of[i] = names[-1]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Mask") (net {num[net_of[i]]} "{net_of[i]}"))' for i in range(N * N))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    backs, copper = [], []
    for col, row in COVERED:
        x, y = xy(col, row)
        backs.append(f'''  (footprint "t:TPB" (layer "B.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "TB{len(backs)}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.36 0.36) (layers "B.Cu" "B.Mask") (net {num['AUX']} "AUX"))
  )''')
    for (r, c), nm in sorted(JOINED.items()):
        (bx, by), (sx, sy) = xy(c, r), xy(c + SW[0], r + SW[1])
        backs.append(f'''  (footprint "t:TPB" (layer "B.Cu") (at {sx:.3f} {sy:.3f})
    (property "Reference" "TJ{nm}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.36 0.36) (layers "B.Cu" "B.Mask") (net {num[nm]} "{nm}"))
  )''')
        if joins:
            copper.append(f'  (segment (start {bx:.3f} {by:.3f}) (end {sx:.3f} {sy:.3f}) (width 0.12) (layer "F.Cu") '
                          f'(net {num[nm]}))')
            copper.append(f'  (via (at {sx:.3f} {sy:.3f}) (size 0.45) (drill 0.3) (layers "F.Cu" "B.Cu") '
                          f'(net {num[nm]}))')
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {30 + (j % 8) * 1.5} {4 + (j // 8) * 1.5})
    (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num[nm]} "{nm}"))
  )''' for j, nm in enumerate(n_ for n_ in names if n_.startswith('S') or n_ == 'AUX'))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at {X0} {Y0})
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
{chr(10).join(backs)}
{tps}
{chr(10).join(copper)}
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 50 2) (xy 50 30) (xy 2 30))))
  (gr_rect (start 0 0) (end 52 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def load(td, joins):
    path = os.path.join(td, 'joined.kicad_pcb' if joins else 'bare.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board(joins))
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def array(pcb):
    R = RE.Array(pcb, 'U1', LAYERS, RULES, (40.0, 12.8))
    bus_pads = {('U1', p.pad_number) for p in pcb.footprints['U1'].pads if pcb.nets[p.net_id].name.startswith('B')}
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, bus_pads, {z.net_id for z in pcb.zones}, 1.0)
    return R


def site(R, pad, off):
    """the lattice point of the via site `off` (col, row: half a pitch each way) of the ball of `pad`"""
    b = R.ball[pad.pad_number]
    return (b[0] + (R.m if off[0] > 0 else -R.m), b[1] + (R.m if off[1] > 0 else -R.m))


def items_of(R, pad):
    """the via sites kept for the ball of `pad` (its item's), None where it has no item"""
    b = R.ball[pad.pad_number]
    return next((ss for (net, b_), ss in R.resv.items.items() if net == pad.net_id and b_ == b), None)


def named(R, pad):
    """the ball of `pad` is named one the bare array gives no via place: a lane of its own"""
    key = '#%d.%s' % (pad.net_id, pad.pad_number)
    return key in R.cutout or key in R.others or any(net == pad.net_id and b == R.ball[pad.pad_number]
                                                     for net, b in R.unserved0)


with tempfile.TemporaryDirectory() as td:
    assert FL.OTHERS_VIA and FL.CUT_OUT and FL.PAT, 'the test reads the defaults: every other ball a via of its own'
    pcb = load(td, True)
    pad = {p.pad_number: p for p in pcb.footprints['U1'].pads}
    joined = [pad[num_of(rc)] for rc in sorted(JOINED)]
    nxt = pad[num_of(NEXT)]
    vias = [{'x': v.x, 'y': v.y, 'size': v.size, 'net_id': v.net_id} for v in pcb.vias]
    trks = [{'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y), 'layer': s.layer, 'net_id': s.net_id}
            for s in pcb.segments]
    check('0. the fixture: the board joins the three balls, and the ball beside one of them is not joined',
          all(ball_has_copper(p, vias, trks, RULES['fan_track']) for p in joined)
          and not ball_has_copper(nxt, vias, trks, RULES['fan_track']) and len(pcb.vias) == 3 and len(trks) == 3,
          (len(pcb.vias), len(trks)))

    R = array(pcb)
    check('1. the array reads the three as served, and no other ball',
          sorted(R.served) == sorted(p.pad_number for p in joined), sorted(R.served))
    check('2. a served ball is asked no via site: it has no item',
          all(items_of(R, p) is None for p in joined), {p.pad_number: items_of(R, p) for p in joined})
    check('3. ...and no way out: it is not named a ball the bare array gives no via place',
          not any(named(R, p) for p in joined), (sorted(R.cutout), R.unserved0))
    balls = {R.ball[p.pad_number] for p in joined}
    check('4. ...and no site of the pattern\'s is kept for it',
          not any(b_ in balls for b_ in R.pat_of.values()), sorted(s_ for s_, b_ in R.pat_of.items() if b_ in balls))
    check('5. ...and it is not among the balls read back off the drawn copper', not (balls & set(R.sup)),
          sorted(balls & set(R.sup)))
    sites = {p.pad_number: site(R, p, SW) for p in joined}
    other = nxt.net_id
    check('6. its copper stays in the way: the site its via stands on is no other net\'s, and no track\'s on any layer',
          all(not R.valid(s_, other) and all(s_ not in R.free[L] for L in LAYERS) for s_ in sites.values()),
          {n_: (R.valid(s_, other), [L for L in LAYERS if s_ in R.free[L]]) for n_, s_ in sites.items()})
    shared = site(R, pad[num_of(TWO)], (0.5, 0.5))
    check('7. the ball beside a joined one has the site they share: it is not left without a place, and no ball of '
          'the array is', items_of(R, nxt) == [shared] and not named(R, nxt) and not R.unserved0,
          (items_of(R, nxt), shared, R.unserved0))

    bare = load(td, False)
    bpad = {p.pad_number: p for p in bare.footprints['U1'].pads}
    Rb = array(bare)
    check('8. without the joins\' copper no ball is served and each of the three is asked a place again',
          not bare.vias and not bare.segments and not Rb.served
          and all(items_of(Rb, bpad[p.pad_number]) is not None for p in joined),
          (sorted(Rb.served), {p.pad_number: items_of(Rb, bpad[p.pad_number]) for p in joined}))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
