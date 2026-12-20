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
9. HELD CLEAR of other copper planned: another net's strap across its way, and the way is refused;
10. MEASURED WHERE DRAWN: a lane's via of another net a step from its way, the clearance asking more than the step
    leaves -- the way drawn a hair off it, as a lane is, and clear of it by the clearance, or refused;
11. MEASURED AS DRAWN, AFTER: a finer via of another net (as the supply's drawing stands one after the drop was
    measured) a step from a laid drop's only way -- named short where drawn raw, clear where drawn as the field draws
    it, and a drop named short taken up exactly: its lane of its own, the plan's balls, every kept site as before;
12. A DROP ONLY WHERE A RULE IS BROKEN: a ball's own lane, as drawn, legal and its drop with a local place -- no drop
    laid, the ball keeps its lane, and the array and its field are those without the drop by every attribute;
13. ...its own lane breaking the clearance (another net's track beside its way out) and its drop with a local place --
    the drop given back and laid there, the rule named;
14. ...its own lane legal and its drop with no local place -- no drop, no second laying;
15. ...its own lane breaking a rule of the board's (its net's track wider than the room the lane passes) and its drop
    with no local place -- the second laying, its drop planned into the array; a ball it does not name given none.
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


def drawn_field(R):
    """every lane of R drawn as lattice_group's lay() draws it -- its points a hair off each via beside them but its own
    (FL.drawn_xy), the field's track, its via: ([tracks], [vias], {lane: (its first track, past its last, its first
    via, past its last)})"""
    tracks, vias, at = [], [], {}
    for k_, r_ in sorted(R.routes.items()):
        net_, own, n0, v0 = R.others[k_][0] if k_ in R.others else -1, r_['via'], len(tracks), len(vias)
        pts = [(L_, tuple(R.xy(p_)) if (i_ == 0 or p_ == own) else FL.drawn_xy(R, RULES, p_, L_, own=own))
               for i_, (L_, p_) in enumerate(r_['pts'])]
        for (L1, a_), (L2, b_) in zip(pts, pts[1:]):
            if L1 == L2 and FL.seg_dist(a_, b_, b_) > 1e-6:
                tracks.append({'start': a_, 'end': b_, 'width': RULES['fan_track'], 'layer': L1, 'net_id': net_})
        if own is not None:
            q_ = R.xy(own)
            vias.append({'x': q_[0], 'y': q_[1], 'size': RULES['via_size'], 'drill': RULES['via_drill'], 'net_id': net_})
        at[k_] = (n0, len(tracks), v0, len(vias))
    return tracks, vias, at


def no_local_place(R, pcb):
    """drop_local on R with no way to its pour found for any drop (drop_route answering none): (said, failed)"""
    was = FL.drop_route
    FL.drop_route = lambda *a_, **k_: []
    try:
        return FL.drop_local(R, pcb, RULES, LAYERS)
    finally:
        FL.drop_route = was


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
    before = (dict(R.routes), {L_: dict(o_) for L_, o_ in R.occ.items()}, dict(R.vias), list(R.sup.items()))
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

    # (10: a lane's via of another net one step beside a point of the way, at a clearance the step alone does not
    # clear)
    pts_ = plan['pts']
    via_ = RULES['via_size']
    rules2 = dict(RULES, clearance=0.13)       # (a track between two balls clears them; one a step from a via, not)
    spot = None
    for i_, q_ in enumerate(pts_[1:-1], 1):
        for a_, c_ in FL.ORTH:
            v2 = (q_[0] + a_, q_[1] + c_)
            if v2 not in pts_ and v2 not in R0.ball.values() and v2 not in R0.vias:
                spot = v2
                break
        if spot:
            break
    bare_ = FL.drop_plan(R0, pcb, rules2, gnd, pad, way, [], [])
    R0.vias[spot] = '#beside'
    try:
        raw_ = min(FL.seg_dist(R0.xy(spot), R0.xy(a_), R0.xy(b_)) for a_, b_ in zip(pts_, pts_[1:])) - via_ / 2 \
            - RULES['fan_track'] / 2
        got_ = FL.drop_plan(R0, pcb, rules2, gnd, pad, way, [], [])
        gap_ = None if got_ is None else min(
            FL.seg_dist(R0.xy(spot), got_['drawn'][a_], got_['drawn'][b_]) for a_, b_ in got_['tracks']) - via_ / 2 \
            - got_['wr'] / 2
    finally:
        del R0.vias[spot]
    check('10. measured where drawn: a lane\'s via of another net a step from its way, closer than the clearance where '
          'the way stands -- drawn a hair off it and clear by the clearance, or refused',
          spot is not None and bare_ is not None and raw_ < rules2['clearance'] - 1e-6
          and (got_ is None or gap_ >= rules2['clearance'] - 1e-6), (spot, bare_ is not None, raw_, gap_))

    # (11: the drop laid on the lanes as laid (3), and a finer via of another net -- as the supply's drawing, after the
    # drop was measured, stands one -- a step beside a point of its only way, at a clearance the step does not clear)
    d11 = R.drop_plans[0] if R.drop_plans else None
    fine, other_net = RULES['via_size'] * 0.6, next(i_ for i_, n_ in pcb.nets.items() if n_.name == 'AUX')
    spot11, raw11 = None, None
    if d11 is not None:
        pts11 = d11['pts']
        # (a corner of a diagonal step stands between two balls, where no via fits: the lattice puts none there)
        corners = {q_ for p1, p2 in zip(pts11, pts11[1:]) if p1[0] != p2[0] and p1[1] != p2[1]
                   for q_ in ((p1[0], p2[1]), (p2[0], p1[1]))}
        for q_ in pts11[1:-1]:
            for a_, c_ in FL.ORTH:
                v2 = (q_[0] + a_, q_[1] + c_)
                if v2 not in pts11 and v2 not in corners and v2 not in R.ball.values() and v2 not in R.vias \
                        and not any(o_.get(v2) is not None for o_ in R.occ.values()):
                    spot11 = v2
                    break
            if spot11:
                break
    if spot11 is not None:
        V11 = R.xy(spot11)
        raw11 = min(FL.seg_dist(V11, d11['drawn'][a_], d11['drawn'][b_]) for a_, b_ in d11['tracks']) - fine / 2 \
            - d11['wr'] / 2
        rules3 = dict(RULES, clearance=raw11 + 0.03)
        fv = [{'x': V11[0], 'y': V11[1], 'size': fine, 'drill': fine / 2, 'net_id': other_net}]
        named = [w_ for _g, w_ in FL.drop_drawn_short(R, pcb, rules3, d11, [], fv) if 'a via of net' in w_]
        R.vias[spot11] = '#fine'
        try:
            v_ = tuple(d11['via'])
            now = {p_: (R.xy(p_) if (i_ == 0 or p_ == v_) else FL.drawn_xy(R, rules3, p_, R.pad_layer, own=v_))
                   for i_, p_ in enumerate(d11['pts'])}
        finally:
            del R.vias[spot11]
        named_now = [w_ for _g, w_ in FL.drop_drawn_short(R, pcb, rules3, dict(d11, drawn_now=now), [], fv)
                     if 'a via of net' in w_]
        gone11 = FL.undrop(R, {d11['name']})
    check('11. a finer via of another net a step from the only way of a drop already laid: measured where drawn raw, '
          'the drop is named short; drawn as the field draws it (the via standing), clear of it by the clearance -- '
          'and a drop named short is taken up exactly, its lane of its own, the plan\'s balls and every kept site as '
          'before it',
          spot11 is not None and bool(named) and not named_now and gone11 == [d11['name']]
          and (R.routes, R.occ, R.vias, list(R.sup.items())) == before and not R.dropped and not R.drop_laid
          and FL.unserved(R) == cut0, (spot11, raw11, named, named_now))

    # (12-15: A DROP ONLY WHERE A RULE IS BROKEN -- the planned drops set aside, the lanes drawn as without them, each
    # planned ball's own lane judged as drawn, and only the drops of the balls whose lane breaks a rule put back, as
    # lattice_group._solve does)
    name = f'U1.{next(p_.pad_number for p_ in pcb.footprints["U1"].pads if R0.ball[p_.pad_number] == grp[0])}' if grp else None

    def laid_out(pcb_):
        R_ = prepared(pcb_)
        lane_out(R_, key)
        lane_out(R_, other)
        return R_

    def judged(R_, pcb_, rules_, extra=()):
        """R_'s planned drops set aside, its lanes drawn, each planned ball's lane judged: (given back, legal, the
        field's tracks, its vias)"""
        FL.set_aside_drops(R_)
        t_, v_, at_ = drawn_field(R_)
        R_.lane_drawn = at_
        FL.judge_lanes(R_, pcb_, rules_, t_ + list(extra), v_)
        br_, legal_ = FL.drops_where_broken(R_)
        return br_, legal_, t_, v_

    FL.DROP = False
    try:
        Rn = laid_out(pcb)
    finally:
        FL.DROP = True
    tn, vn, _a = drawn_field(Rn)

    def as_without(R_, t_, v_):
        """R_ and its field drawn exactly as the array without the drop: every attribute a reader of the prepared
        array reads (snapshot), its lanes, points, vias and kept sites, and the copper drawn"""
        return (snapshot(R_) == snapshot(Rn) and FL.state(R_)[:4] == FL.state(Rn)[:4] and (t_, v_) == (tn, vn)
                and not R_.drop_plans and not R_.dropped and not R_.drop_laid)

    # (12: the own lane legal, and its drop a local place: no drop -- the field the field without it)
    Rx = laid_out(pcb)
    _s, fx = FL.drop_local(Rx, pcb, RULES, LAYERS)
    has_place = not fx and set(Rx.drop_laid) == set(grp)
    R12 = laid_out(pcb)
    br12, legal12, t12, v12 = judged(R12, pcb, RULES)
    check('12. its own lane legal, its drop with a local place: no drop laid -- the ball keeps its lane, and the array '
          'and its field are those without the drop, by every attribute',
          has_place and not br12 and legal12 == [name] and as_without(R12, t12, v12), (has_place, br12, legal12))

    # (13: the own lane breaking the clearance -- another net's track beside its way out, far from the drop's way --
    # and its drop a local place: the drop laid there)
    R13 = laid_out(pcb)
    plan13 = R13.drop_plans[R13.dropped[grp[0]]]
    t_, v_, at_ = drawn_field(R13)
    n0_, n1_, _v0, _v1 = at_[key]
    drop_xy = [R13.xy(p_) for p_ in plan13['pts']]
    far_ = max(t_[n0_:n1_], key=lambda t2_: min(FL.seg_dist(q_, t2_['start'], t2_['end']) for q_ in drop_xy))
    (ax_, ay_), (bx_, by_) = far_['start'], far_['end']
    ln_ = max(1e-9, ((bx_ - ax_) ** 2 + (by_ - ay_) ** 2) ** 0.5)
    off_ = RULES['fan_track'] + RULES['clearance'] / 2         # (centre to centre: a gap of half the clearance)
    nx_, ny_ = -(by_ - ay_) / ln_ * off_, (bx_ - ax_) / ln_ * off_
    aux = next(i_ for i_, n_ in pcb.nets.items() if n_.name == 'AUX')
    beside = {'start': (ax_ + nx_, ay_ + ny_), 'end': (bx_ + nx_, by_ + ny_), 'width': RULES['fan_track'],
              'layer': far_['layer'], 'net_id': aux}
    clear_of_drop = min(FL.seg_dist(q_, beside['start'], beside['end']) for q_ in drop_xy) > 1.0
    br13, legal13, _t, _v = judged(R13, pcb, RULES, [beside])
    _s, f13 = FL.drop_local(R13, pcb, RULES, LAYERS)
    r13 = R13.routes.get(key)
    check('13. its own lane breaking the clearance, its drop with a local place: the drop given back and laid there, on '
          'the lanes as laid, the rule named',
          clear_of_drop and list(br13) == [name] and 'clearance' in br13[name][1] and 'AUX' in br13[name][1]
          and not legal13 and not f13 and set(R13.drop_laid) == set(grp) and r13 is not None and r13.get('drop'),
          (clear_of_drop, br13, f13))

    # (14: the own lane legal, its drop with no local place: no drop, no second laying -- the field without the drop)
    R14 = laid_out(pcb)
    was_ = FL.drop_route
    FL.drop_route = lambda *a_, **k_: []
    try:
        br14, legal14, t14, v14 = judged(R14, pcb, RULES)
        f14 = FL.drop_local(R14, pcb, RULES, LAYERS)[1] if R14.drop_plans else []
    finally:
        FL.drop_route = was_
    check('14. its own lane legal, its drop with no local place: no drop and no second laying -- the field without the '
          'drop', not br14 and legal14 == [name] and not f14 and as_without(R14, t14, v14), (br14, legal14, f14))

    # (15: on a board whose rules ask the poured net's track wider than the room its own lane passes between two balls:
    # the lane breaks the rule (its width, or written at it the clearance); with no local place its drop stands
    # nowhere -- the second laying, on which its drop is planned into the array, and a ball it does not name given none)
    with open(os.path.join(td, 'r.kicad_dru'), 'w') as f_:
        f_.write('(version 1)\n(rule "wide" (condition "A.NetName == \'GND\'") (constraint track_width (min 0.3mm)))\n')
    pcb15 = parsed(td, board(), 'r.kicad_pcb')
    R15 = laid_out(pcb15)
    br15, legal15, _t, _v = judged(R15, pcb15, RULES)
    _s, f15 = no_local_place(R15, pcb15)
    why15 = br15.get(name, (0, ''))[1]
    FL.DROP_INTO[0] = True
    try:
        FL.DROP_FOR[0] = {name}
        R15i = prepared(pcb15)
        FL.DROP_FOR[0] = set()
        R15k = prepared(pcb15)
    finally:
        FL.DROP_INTO[0], FL.DROP_FOR[0] = False, None
    FL.DROP = False
    try:
        R15n = prepared(pcb15)
    finally:
        FL.DROP = True
    check('15. its own lane breaking a rule of the board\'s, its drop with no local place: the second laying -- its drop '
          'planned into the array there, the rule named; a ball the second laying does not name given none',
          list(br15) == [name] and ('outside the width' in why15 or 'clearance' in why15) and not legal15
          and f15 == [name] and set(R15i.drop_laid) == set(grp) and not R15k.dropped and not R15k.drop_laid
          and snapshot(R15k) == snapshot(R15n), (br15, f15, sorted(R15i.drop_laid), R15k.dropped))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
