#!/usr/bin/env python3
"""A poured net's ball the bare array gives no via place is given its drop: a way to a via on its pour --
and A DROP IS LOCAL (awx/lattice_ends.py drop, drop_local, drop_route, drop_plan, joined_by_joins;
awx/lattice_group.py lays and draws it).

  python3 tests/test_622_lattice_drop_lane.py

Such a ball used to get a lane of its own out of the array (CUT_OUT), found to the array's edge; nothing after the
step dropped it to its pour there, so it shipped on no pour. prepare now plans its drop on the bare array -- the
route's own search to the nearest via of its net on its pour -- and lays none of it, so the array is prepared as
without the drop; drop_local lays it on the lanes as laid, every other lane and kept site held. Only where a drop
stands nowhere so are the drops planned into the array (DROP_INTO), as prepare then lays them:

1. the fixture, the drop off: the poured ball's group is a lane of its own;
2. PLANNED: prepare plans the group's drop (R.dropped, R.drop_plans: every reader sees the ball served) -- its way on
   the pads' layer from a ball of the group to a via on its net's pour, on a site the step's via test passes, on no
   kept site and none too near one -- lays none of it, and the prepared array is exactly the array without the drop;
3. LOCAL: laid on the lanes as laid (another lane of its own laid beside it), the drop takes the place of the group's
   lane of its own; every other lane's way and every item's kept site is as it was, and no ball the plan served is
   cut off; its balls leave the plan's balls;
4. PLANNED INTO the array (DROP_INTO): the group dropped as the array is prepared -- no lane of its own, its item out
   of the matching, its copper closed to the rest;
5. a ball whose net has no pour within its reach is planned no drop and keeps its lane of its own, and its end off
   its pour is reported: the nearest place a via of its net stands, not on its pour;
6. NECK: where the net's rule width is more than the room two balls leave, the way's stretch from the ball is a neck
   of pour of that room's width and the rest a track at the rule width; where the rule width passes the gap, no neck;
7. a join zone from a ball to a via of its net on the board reads that ball as one the board already joins;
8. HELD CLEAR, planned into the array: no point of its way is a via site of another net, and the supply plan puts no
   other net's via on it;
9. HELD CLEAR of other copper planned: another net's strap across its way, and the way is refused.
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
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, X0, Y0 = 8, 0.8, 10.0, 10.0
CUT, PLANE = 3 * N + 3, 5 * N + 3       # (row 3 col 3 and row 5 col 3: the four sites of each covered)
NOT_GND = {CUT} | {PLANE + a_ * N + c_ for a_ in (-1, 1) for c_ in (-1, 1)}


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(pour=True, join=None):
    """an 8 x 8 ball array: GND on a diagonal lattice of balls (its pour on In1.Cu over the board, where `pour`),
    sixteen bus nets, the rest a net each with a test point off the array; on the back, a pad of another net (AUX) on
    each of the four via sites beside ball CUT and beside ball PLANE (a GND ball, none of its net diagonally beside it,
    the ball of its net above it walled in by the two). `join`: the text of a zone and a via added"""
    names = ['GND', 'AUX'] + [f'B{i}' for i in range(16)]
    net_of, k = {}, 0
    for i in range(N * N):
        r, c = divmod(i, N)
        if i == PLANE or (i not in NOT_GND and (r + 2 * c) % 5 == 0):
            net_of[i] = 'GND'
        elif i != CUT and k < 16 and 1 <= r < N - 1 and (r + c) % 2:
            net_of[i] = f'B{k}'
            k += 1
        else:
            names.append(f'S{i}')
            net_of[i] = names[-1]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Mask") (net {num[net_of[i]]} "{net_of[i]}"))' for i in range(N * N))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    backs = []
    for b in (CUT, PLANE):
        r, c = divmod(b, N)
        for a_ in (-1, 1):
            for c_ in (-1, 1):
                x, y = X0 + (c + c_ / 2) * PITCH, Y0 + (r + a_ / 2) * PITCH
                backs.append(f'''  (footprint "t:TPB" (layer "B.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "TB{len(backs)}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.36 0.36) (layers "B.Cu" "B.Mask") (net {num['AUX']} "AUX"))
  )''')
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {30 + (j % 8) * 1.5} {4 + (j // 8) * 1.5})
    (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num[nm]} "{nm}"))
  )''' for j, nm in enumerate(n_ for n_ in names if n_.startswith('S') or n_ == 'AUX'))
    zone = f'''  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 50 2) (xy 50 30) (xy 2 30))))''' if pour else \
        f'''  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 40 20) (xy 50 20) (xy 50 30) (xy 40 30))))'''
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
{zone}
{join or ''}
  (gr_rect (start 0 0) (end 52 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def parsed(td, text, name):
    path = os.path.join(td, name)
    with open(path, 'w') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def prepared(pcb):
    """the array prepared as the lattice prepares it"""
    R = RE.Array(pcb, 'U1', LAYERS, RULES, (40.0, 12.8))
    bus_pads = {('U1', p.pad_number) for p in pcb.footprints['U1'].pads if pcb.nets[p.net_id].name.startswith('B')}
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, bus_pads, {z.net_id for z in pcb.zones}, 1.0)
    return R


def gnd_of(pcb):
    return next(i for i, n in pcb.nets.items() if n.name == 'GND')


def snapshot(R):
    """the prepared array's state, as a reader of it sees it"""
    return (sorted((L, sorted(v)) for L, v in R.free.items()), sorted((L, sorted(v)) for L, v in R.cut.items()),
            sorted(R.site_ok), sorted(R.site_nets.items()), sorted((str(k), v) for k, v in R.resv.items.items()),
            sorted((k, str(v)) for k, v in R.resv.match.items()), sorted(map(str, R.unserved0)), sorted(R.sup.items()),
            sorted(R.cutout.items()), sorted(R.pat_of.items()))


def lane_out(R, key):
    """lane of its own `key` laid out of the array on its own, as the lattice's escape lays it"""
    net, pds = R.others[key]
    pl = R.pad_layer
    r = FL.route(R, key, pds[0], net, LAYERS, pl, [l_ for l_ in LAYERS if l_ != pl], lambda L, p: 0.0, set())
    if r is not None:
        FL.put(R, key, r)
    return r


with tempfile.TemporaryDirectory() as td:
    pcb = parsed(td, board(), 'b.kicad_pcb')
    gnd = gnd_of(pcb)
    FL.DROP = False
    try:
        R0 = prepared(pcb)
    finally:
        FL.DROP = True
    it0 = [it for it in R0.unserved0 if it[0] == gnd]
    grp = R0.groups[it0[0]][0] if it0 else []
    key = next((k_ for k_ in R0.cutout if R0.others[k_][0] == gnd), None)
    check('1. the fixture, the drop off: the poured ball\'s group is a lane of its own',
          len(it0) == 1 and key is not None and not R0.dropped, (it0, R0.cutout))

    R = prepared(pcb)
    pl = R.pad_layer
    plan = R.drop_plans[R.dropped[grp[0]]] if grp and grp[0] in R.dropped else None
    s = plan['via'] if plan else None
    near = set(R.resv.match) | {(q[0] + a_, q[1] + c_) for q in R.resv.match for a_, c_ in R.vnear}
    check('2. PLANNED: the group\'s drop planned -- from a ball of the group on the pads\' layer to a via on its pour, '
          'on a site the via test passes, on no kept site and none too near one -- and the array as without it',
          plan is not None and set(R.dropped) == set(grp) and plan['pts'][0] in grp and plan['pts'][-1] == s
          and R.on_plane(s, gnd) and R.valid(s, gnd) and s not in near and not R.drop_laid
          and snapshot(R) == snapshot(R0), (plan, R.drop_laid))

    other = next(k_ for k_ in R.cutout if k_ != key)
    lane_out(R, key)
    lane_out(R, other)
    held = {k_: v_ for k_, v_ in R.routes.items() if k_ != key}
    match0, cut0 = dict(R.resv.match), FL.unserved(R)
    said, failed = FL.drop_local(R, pcb, RULES, LAYERS)
    r1 = R.routes.get(key)
    check('3. LOCAL: laid on the lanes as laid, the drop in the place of its lane of its own; every other way and '
          'every kept site as it was, no ball the plan served cut off, its balls out of the plan\'s balls',
          not failed and set(R.dropped) == set(R.drop_laid) == set(grp) and r1 is not None and r1.get('drop') and r1['via'] is not None
          and R.on_plane(r1['via'], gnd) and {k_: v_ for k_, v_ in R.routes.items() if k_ != key} == held
          and R.resv.match == match0 and not (FL.unserved(R) - cut0) and not set(grp) & set(R.sup), (said, failed))

    FL.DROP_INTO[0] = True
    try:
        Ri = prepared(pcb)
    finally:
        FL.DROP_INTO[0] = False
    pi = Ri.drop_plans[0] if Ri.drop_plans else None
    check('4. PLANNED INTO the array: the group dropped as the array is prepared -- no lane of its own, its item out of '
          'the matching, its way closed to any lane\'s track and its via\'s site to another net\'s via',
          pi is not None and set(Ri.dropped) == set(Ri.drop_laid) == set(grp) and key not in Ri.cutout and it0[0] not in Ri.resv.items
          and not set(pi['pts'][1:]) & Ri.free[pl] and not Ri.valid(pi['via'], next(n for n in pcb.nets if n not in (0, gnd))),
          (Ri.dropped, sorted(Ri.cutout)))

    Rf = prepared(parsed(td, board(pour=False), 'far.kicad_pcb'))
    off = list(Rf.drop_off.values())
    check('5. no pour within its reach: no drop planned, its lane of its own kept, its end off its pour reported',
          not Rf.dropped and not Rf.drop_laid and any(Rf.others[k_][0] == gnd for k_ in Rf.cutout)
          and set(Rf.drop_off) == set(grp) and all(not v_['on_pour'] and not Rf.on_plane(v_['via'], gnd)
                                                    and Rf.valid(v_['via'], gnd) and v_['pts'][-1] == v_['via'] for v_ in off),
          (Rf.dropped, Rf.drop_off))

    pad = next(p_ for p_ in pcb.footprints['U1'].pads if R.ball[p_.pad_number] == plan['pts'][0])
    room = min(2 * R.hx - pad.size_x, 2 * R.hy - pad.size_y) - 2 * RULES['clearance']
    way = {'pts': [(pl, p_) for p_ in plan['pts']], 'via': plan['via']}
    w0 = FL.strap_width
    try:
        FL.strap_width = lambda pcb_, net_, rules_: room * 1.5 if net_ == gnd else rules_['fan_track']
        nk = FL.drop_plan(R0, pcb, RULES, gnd, pad, way, [], [])
    finally:
        FL.strap_width = w0
    nk_off = FL.drop_plan(R0, pcb, RULES, gnd, pad, way, [], [])
    check('6. NECK: past the room, the way\'s stretch from the ball a neck of the room\'s width, the rest track at the '
          'rule width; within it, no neck',
          nk is not None and abs(nk['w'] - room) < 1e-9 and abs(nk['wr'] - room * 1.5) < 1e-9 and len(nk['zone']) >= 2
          and nk['zone'][0] == plan['pts'][0] and nk['zone'] + [b_ for _a, b_ in nk['tracks']] == plan['pts']
          and nk_off is not None and not nk_off['zone'], (nk, nk_off))

    # (7: the drop written as a join zone to its via, the board read again)
    import pour_join as pj
    outline = pj._outline(R, plan['pts'], room)
    vx, vy = R.xy(s)
    zt = pj._zone_text(pcb, gnd, pl, outline, RULES, room)
    vt = f'  (via (at {vx:.4f} {vy:.4f}) (size 0.45) (drill 0.3) (layers "F.Cu" "B.Cu") (net {gnd}))'
    Rj = prepared(parsed(td, board(join=zt + '\n' + vt), 'j.kicad_pcb'))
    check('7. a join zone from a ball to a via of its net reads that ball as one the board already joins',
          pad.pad_number in Rj.served, sorted(Rj.served))

    others_ = [n for n in pcb.nets if n not in (0, gnd)]
    vnet_i, _own_i, _left_i = FL.serve(Ri)
    on_ = [q for q in pi['pts'][1:] if vnet_i.get(q, gnd) != gnd]
    check('8. held clear, planned into the array: no point of its way a via site of another net, no other net\'s via '
          'of the supply plan on it',
          pi is not None and not on_ and not any(Ri.valid(q, n) for q in pi['pts'][1:] for n in others_),
          (on_, [q for q in pi['pts'][1:] if any(Ri.valid(q, n) for n in others_)]))

    a_, b_ = plan['pts'][0], plan['pts'][1]
    xa, ya = R.xy(a_)
    xb, yb = R.xy(b_)
    xm, ym = (xa + xb) / 2, (ya + yb) / 2
    across = [((xm - (yb - ya), ym + (xb - xa)), (xm + (yb - ya), ym - (xb - xa)), others_[0], RULES['fan_track'])]
    check('9. held clear of other copper planned: another net\'s strap across its way, the way refused',
          FL.drop_plan(R0, pcb, RULES, gnd, pad, way, [], across) is None
          and FL.drop_plan(R0, pcb, RULES, gnd, pad, way, [], []) is not None, across)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
