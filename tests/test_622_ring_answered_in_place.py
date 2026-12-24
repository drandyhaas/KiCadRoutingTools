#!/usr/bin/env python3
"""A ball the lattice's field rings in is answered where it stands: a few vias moved, no lane touched
(awx/lattice_ends.py serve's `again`; awx/lattice_group.py answer_in_place).

  python3 tests/test_622_ring_answered_in_place.py

Under a fine ball array the field stands a via on nearly every site -- each supply ball's drop, each other ball's
escape -- and a ball whose own via has a via of another net on all eight sites round it has no way out. The answer
is a move of one of those vias, and it is the supply's own plan that moves it: the lanes are final when that plan is
drawn, so a plan with one via on another site leaves every lane and every lane's end as laid. Laid again for such a
ball as for a walled pad, the field moved the buses' ends, and the loops and routes after it ran on another field.

On a synthetic array (no routing): 8 x 8 balls at 0.5 mm, too small for a via in a pad, every ball on a net that goes
on to another part, a poured net (GND, on In1.Cu) on a lattice of them, six bus lanes laid out of it.

The plan with a via moved (lattice_ends.serve, `again`), asked for every via of the plan in turn:
 1. the site asked is left empty, every other ball keeps the via, the stub or the strap it had, and the array's
    lanes -- its routes, each layer's tracks, its vias, its kept sites -- stand untouched;
 2. each ball so moved has its copper: read back off the drawn copper by its geometry alone, it is joined to a via
    of its net (a drop still reaches its pour: its via stands inside its plane, or its ball hangs on a via of its net)
    -- and no ball is left unserved that was served;
 3. no two vias of the new plan stand nearer than a via and its clearance;
 4. where every site round a ball holds a via, its via takes the site of another ball's, that ball moved in turn:
    the fewest so moved (none, where a free site or a via of its net stands beside it);
 5. a plan ruled out is not given again: the next is another, and after the last there is none;
 6. with no ball's via to move in turn (MOVE_ROOM 0), a ball with no free site beside it has no plan that gives
    every ball a via;
12. ONLY WHEN NO SUCH PLAN IS LEFT is a ball left no via: every plan with a via for every ball is given before the
    first without, and the ball so left is of the array's outer row, on a net with no pour, no ball hanging on it,
    its own layer straight off the edge clear -- never a poured net's ball, whose via is its join;
13. the drawing gives that ball no copper, and the read-back names it apart from a ball lost to the lanes.

On the same array with two balls of its outer row on one net with no pour and one place inside it with no ball:
15. the via of one of the two asked away, the plan hangs it on the other by a strap -- and that other, a ball now
    hanging on it, is never left without a via, where the same ball on a net of its own is;
16. an inner ball beside the place with no ball is never left without a via: the way off it is clear, and no edge.

The field's answer (lattice_group.answer_in_place), on a field stood in for by its three callables -- the plan with
vias moved, the drawing, the walls' test:
 7. a move that frees the ball and names nothing new stands; the field is left drawn with it;
 8. a move that frees the ball by ringing in another is no answer: ruled out, the next plan asked, which stands;
 9. a move after which a bus's plan is not as it was written is no answer;
10. a ball no move answers is returned, and the field is drawn again as it stood;
11. the drawings asked for one ball are bounded (group_ends.WALL_CANDS);
14. of two balls rung in, a lesson that frees both is asked before one that frees its ball alone: one move, one
    drawing, where each ball's own first lesson took two.
"""
import contextlib
import inspect
import io
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

from run_utils import evidence  # noqa: E402
import rules as _rules  # noqa: E402

RULES = {'clearance': 0.09, 'track': 0.09, 'via_size': 0.25, 'via_drill': 0.15, 'fan_track': 0.09, 'hole_to_hole': 0.2,
         'grid': 0.025}
_rules.install(_rules.Rules(clearance=RULES['clearance'], track=RULES['track'], via_size=RULES['via_size'],
                            via_drill=RULES['via_drill'], fan_track=RULES['fan_track'],
                            hole_to_hole=RULES['hole_to_hole'], source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import lattice_group as LG  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, PAD = 8, 0.5, 0.2
BUS = [f'B{i}' for i in range(6)]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(pair=(), hole=()):
    """U1, an 8 x 8 array of 0.2 mm balls at 0.5 mm: GND on a lattice of them (its pour on In1.Cu), six bus nets on
    its east columns, every other ball a net of its own -- and J1, a row part 20 mm east with a pad on every net.
    The balls `pair` on one net of their own (P); the balls `hole` left out"""
    names, net_of, k = ['GND'] + BUS + (['P'] if pair else []), {}, 0
    for i in range(N * N):
        r, c = divmod(i, N)
        if i in hole:
            continue
        if i in pair:
            net_of[i] = 'P'
        elif (r + 3 * c) % 7 == 0:
            net_of[i] = 'GND'
        elif k < len(BUS) and c >= N - 2 and 1 <= r < N - 1:
            net_of[i] = BUS[k]
            k += 1
        else:
            names.append(f'S{i}')
            net_of[i] = names[-1]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size {PAD} {PAD}) '
                      f'(layers "F.Cu" "F.Mask") (net {num[net_of[i]]} "{net_of[i]}"))' for i in sorted(net_of))
    row = '\n'.join(f'    (pad "{i + 1}" smd rect (at 0 {i * 0.4:.3f}) (size 0.6 0.25) (layers "F.Cu" "F.Mask") '
                    f'(net {num[nm]} "{nm}"))' for i, nm in enumerate(names))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at 10 10)
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
  (footprint "t:ROW" (layer "F.Cu") (at 34 2)
    (property "Reference" "J1" (at 0 -2) (layer "F.SilkS"))
{row}
  )
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 40 2) (xy 40 30) (xy 2 30))))
  (gr_rect (start 0 0) (end 42 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def array(pair=(), hole=()):
    """(the array prepared with its six bus lanes laid, the parsed board)"""
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(board(pair, hole))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(evidence(path, 'the synthetic array'))
    by_name = {n.name: i for i, n in pcb.nets.items()}
    fp = pcb.footprints['U1']
    bus_ids = {by_name[b] for b in BUS}
    cen = tuple((min(g) + max(g)) / 2 for g in zip(*[(p.global_x, p.global_y) for p in pcb.footprints['J1'].pads]))
    R = RE.Array(pcb, 'U1', LAYERS, RULES, cen)
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, {('U1', p.pad_number) for p in fp.pads if p.net_id in bus_ids},
                   {z.net_id for z in pcb.zones}, 1.0)
    pl = R.pad_layer
    inner = [l_ for l_ in LAYERS if l_ != pl]
    flat = lambda L, p: 0.0      # noqa: E731
    laid = 0
    for p in fp.pads:
        if p.net_id not in bus_ids:
            continue
        name = pcb.nets[p.net_id].name
        r = FL.route(R, name, p, p.net_id, LAYERS, pl, inner, flat, set())
        if r is None:
            continue
        sn = FL.state(R)
        for m_ in FL.moved_by(R, name, r, LAYERS):
            FL.rip(R, m_)
        hold = FL.held_by(R, r)
        FL.put(R, name, r)
        if FL.settle(R, hold)[0]:
            laid += 1
        else:
            FL.restore(R, sn)
    return R, pcb, laid


def lanes(R):
    """the array's lanes as they stand: its routes, each layer's tracks, its vias, its kept sites"""
    return (dict(R.routes), {L: dict(o) for L, o in R.occ.items()}, dict(R.vias), dict(R.resv.match))


def read_back(R, plan):
    """the plan drawn on a copy of the array's state and read back by its geometry alone: the balls not joined to a
    via of their net ((ref, pad number)s), the vias drawn [(x, y, size, net)]"""
    sn = FL.state(R)
    with contextlib.redirect_stdout(io.StringIO()):
        tracks, vias, _left = FL.supply_copper(R, RULES, plan=plan)
    FL.restore(R, sn)
    num = {R.ball[p.pad_number]: p for p in R.pads}
    pads = [(R.ref, num[b].pad_number, num[b].global_x, num[b].global_y, min(num[b].size_x, num[b].size_y) / 2,
             R.pad_layer, net) for b, net in sorted(R.sup.items())]
    return set(FL.joined(pads, tracks, vias)), [(v['x'], v['y'], v['size'], v['net_id']) for v in vias]


def alone(R, plan, b):
    """the sites to ask empty for ball b alone to lose its via and find no empty site beside it: its via's, and each
    of its sites that holds none"""
    return {s for s in FL.sites_of(R, b) if s == plan[1].get(b) or s not in plan[0]}


def lattice_checks():
    R, pcb, laid = array()
    num = {R.ball[p.pad_number]: p for p in R.pads}
    plan = FL.serve(R)
    vnet, own, left = plan
    check(f'the array stands: {laid} bus lanes laid, every other ball served ({len(own)} balls, {len(vnet)} vias, '
          f'{len(left)} left), no via in a pad', laid == len(BUS) and len(own) == len(R.sup) and not left
          and not R.inpad and len(vnet) > 40, (laid, len(own), len(R.sup), left, len(R.inpad), len(vnet)))
    was = lanes(R)
    lost0, _v = read_back(R, plan)
    reach = RULES['via_size'] + RULES['clearance']
    kinds, bad = {}, {k: [] for k in ('site', 'kept', 'lanes', 'copper', 'plane', 'apart', 'fewest', 'bare')}
    no_via = lambda got_: sorted(b for b, (_w, p_) in got_[1].items() if p_ is None)       # noqa: E731
    full = []       # (the vias whose ball has no free site and no via of its net beside it)
    for s in sorted(vnet):
        got = FL.serve(R, again=(plan, {s}, ()))
        if got is None:
            kinds['none'] = kinds.get('none', 0) + 1
            continue
        (v2, o2, l2), how = got
        for w_, _p in how.values():
            kinds[w_] = kinds.get(w_, 0) + 1
        bare = no_via(got)
        if any(b in R.inpad or any(q != s and R.valid(q, R.sup[b]) and not FL.taken(R, q) for q in FL.sites_of(R, b)) for b in bare):
            bad['bare'].append(s)           # (a ball left without, a place beside it that no lane's copper takes)
        users = sorted(b for b, t in own.items() if t == s)
        if s in v2 or not set(users) <= set(how):
            bad['site'].append(s)
        if any(o2.get(b) != t for b, t in own.items() if b not in how) or set(l2) != {*left, *bare} \
                or any(v2.get(q) != n_ for q, n_ in vnet.items() if q != s and q not in {p_ for _w, p_ in how.values()}):
            bad['kept'].append(s)
        if lanes(R) != was:
            bad['lanes'].append(s)
        lost, drawn = read_back(R, (v2, o2, l2))
        lost -= lost0 | {(R.ref, num[b].pad_number) for b in bare}
        if lost:
            bad['copper'].append((s, sorted(lost)))
        for b, (w_, p_) in how.items():
            # (a poured net's ball that asks for its plane: its via inside it, or the ball hangs on a via of its net)
            if b in R.plane_need and p_ is not None and w_ not in ('a strap to a ball of its net',) and not R.on_plane(p_, R.sup[b]):
                bad['plane'].append((s, b))
        if any(math.hypot(a[0] - c[0], a[1] - c[1]) < reach - 1e-6 for i_, a in enumerate(drawn) for c in drawn[i_ + 1:]
               if a[3] != c[3]):
            bad['apart'].append(s)
        moved_on = sum(1 for w_, _p in how.values() if w_ == 'the site of a via moved in turn')
        if moved_on:
            full.append(s)
            # (the fewest moved in turn: with none moved, this ball has no place)
            room, FL.MOVE_ROOM = FL.MOVE_ROOM, 0
            none = FL.serve(R, again=(plan, {s}, ()))
            FL.MOVE_ROOM = room
            if none is not None and not no_via(none):
                bad['fewest'].append(s)
    check(f'1. the site asked is left empty and its balls are given places, for every via of the plan '
          f'({len(vnet) - kinds.get("none", 0)} of {len(vnet)} have a plan)', not bad['site']
          and kinds.get('none', 0) < len(vnet) // 4, (bad['site'][:4], kinds))
    check('1. every other ball keeps the via, the stub or the strap it had', not bad['kept'], bad['kept'][:4])
    check("1. the array's lanes stand untouched: its routes, each layer's tracks, its vias, its kept sites",
          not bad['lanes'] and lanes(R) == was, bad['lanes'][:4])
    check('2. each ball moved is joined to a via of its net on the drawn copper, read back by its geometry; none is '
          'lost that was served', not bad['copper'], bad['copper'][:4])
    check('2. a drop moved still stands inside its plane, or its ball hangs on a via of its net', not bad['plane'],
          bad['plane'][:4])
    check('3. no two vias of a plan with a via moved stand nearer than a via and its clearance', not bad['apart'],
          bad['apart'][:4])
    check(f'4. where every site round a ball holds a via, its via takes the site of another ball\'s, moved in turn '
          f'({len(full)} such vias); with none moved in turn those balls have no plan that gives every ball a via '
          f'-- the fewest are moved', len(full) >= 3 and not bad['fewest'], (len(full), bad['fewest'][:4], kinds))
    check('12. the plan given first leaves no ball without a via where a place beside it is free of the lanes, for every via of the plan', not bad['bare'],
          bad['bare'][:4])
    check('4. ...and where a free site stands beside the ball, no other ball\'s via is moved',
          kinds.get('a via on a free site', 0) >= 3, kinds)
    # 5. a plan ruled out is not given again
    s = full[0] if full else sorted(vnet)[0]
    seen, no = [], set()
    while len(seen) < 4000:
        got = FL.serve(R, again=(plan, {s}, no))
        if got is None:
            break
        sig = frozenset((b, p_) for b, (_w, p_) in got[1].items())
        if sig in no:
            seen.append(None)
            break
        no.add(sig)
        seen.append(sig)
    check(f'5. a plan ruled out is not given again: {len(seen)} plans in turn for one via, each another, then none',
          2 <= len(seen) < 4000 and None not in seen and len(set(seen)) == len(seen), len(seen))
    whole = [g for g in seen if g and all(p_ is not None for _b, p_ in g)]
    sizes = [len(g) for g in whole]
    check('5. ...the fewest balls moved first', sizes == sorted(sizes), sizes[:12])
    check(f'12. every plan with a via for every ball ({len(whole)}) is given before the first that leaves one none '
          f'({len(seen) - len(whole)})', seen[:len(whole)] == whole and len(whole) >= 2, (len(whole), len(seen)))
    # 6., 12., 13. with no ball's via to move in turn: of each via whose ball has no free site, the plan left
    m = R.m
    outer = lambda b: b[0] in (2 * m, R.ni - 1 - 2 * m) or b[1] in (2 * m, R.nj - 1 - 2 * m)       # noqa: E731
    room, FL.MOVE_ROOM = FL.MOVE_ROOM, 0
    left_bare, wrong, inner_plan = [], [], []
    for s2 in full:
        got = FL.serve(R, again=(plan, {s2}, ()))
        if got is None:
            continue
        (v2, o2, l2), how = got
        for b in no_via(got):
            left_bare.append((s2, b, got))
            if not outer(b) or R.sup[b] in R.plane_nets or b in o2 or any(t == b for t in o2.values()) \
                    or [w_ for b2, (w_, _p) in how.items() if b2 != b]:
                wrong.append((s2, b))
        if not no_via(got):
            inner_plan.append(s2)
    # (...and a poured net's ball of the outer row, its via's site and each empty one beside it asked empty: never
    # left without a via)
    poured_bare, poured = [], [b for b, net in sorted(R.sup.items())
                               if net in R.plane_nets and outer(b) and own.get(b) in FL.sites_of(R, b)]
    for b in poured:
        got = FL.serve(R, again=(plan, alone(R, plan, b), ()))
        if got is not None and b in no_via(got):
            poured_bare.append(b)
    FL.MOVE_ROOM = room
    check('6. with no ball\'s via to move in turn, a ball with no free site beside it has no plan that gives every '
          'ball a via', not inner_plan, inner_plan[:4])
    check(f'12. ...the plan then left ({len(left_bare)} such vias) leaves one ball no via and moves nothing else: a '
          f'ball of the outer row, on a net with no pour, no ball hanging on it', len(left_bare) >= 2 and not wrong,
          (len(left_bare), wrong[:4]))
    check(f'12. a poured net\'s ball of the outer row ({len(poured)} with a via of their own) is never left without '
          f'a via', not poured_bare and len(poured) >= 2, poured_bare[:4])
    if left_bare:
        s2, b, ((v2, o2, l2), how) = left_bare[0]
        lost, drawn = read_back(R, (v2, o2, l2))
        key = (R.ref, num[b].pad_number)
        x, y = num[b].global_x, num[b].global_y
        sn = FL.state(R)
        with contextlib.redirect_stdout(io.StringIO()):
            tracks, vias, _l = FL.supply_copper(R, RULES, plan=(v2, o2, l2))
        FL.restore(R, sn)
        touch = [t for t in tracks if t['net_id'] == R.sup[b] and min(math.hypot(t['start'][0] - x, t['start'][1] - y),
                                                                      math.hypot(t['end'][0] - x, t['end'][1] - y)) < 1e-6]
        check('13. the ball left no via is drawn no copper: no via of its net, no stub', lost - lost0 == {key}
              and not touch and not any(v[3] == R.sup[b] for v in drawn), (sorted(lost - lost0), touch[:2]))
        said = {}
        for name, balls in (('named', {b}), ('unnamed', set())):
            R.no_via = balls
            with contextlib.redirect_stdout(io.StringIO()) as out:
                said[name] = (FL.read_back([R], tracks, vias), out.getvalue())
        R.no_via = set()
        check('13. the read-back names it apart from a ball lost to the lanes: left its own layer straight off the '
              'edge, not lost', key not in said['named'][0] and 'straight off the edge' in said['named'][1]
              and key in said['unnamed'][0] and 'straight off the edge' not in said['unnamed'][1],
              (said['named'][0], said['unnamed'][0]))
    return R, plan, num


PAIR, HOLE = (1, 2), 34         # (two balls of the north row; a place of the fifth row, third column)


def edge_checks(R1, plan1):
    """15., 16.: the array with the balls PAIR on one net and no ball on HOLE, beside the array as it was (R1)"""
    R, _pcb, laid = array(pair=PAIR, hole=(HOLE,))
    m, pl = R.m, R.pad_layer
    plan = FL.serve(R)
    vnet, own, left = plan
    at = lambda R_, i: R_.ball[str(i)]      # noqa: E731
    outer = lambda b: b[0] in (2 * m, R.ni - 1 - 2 * m) or b[1] in (2 * m, R.nj - 1 - 2 * m)       # noqa: E731

    def asked(R_, plan_, b):
        """ball b's via asked away with no empty site beside it and no ball's via to move in turn: whether b alone
        is given a place, and that place is no via"""
        room, FL.MOVE_ROOM = FL.MOVE_ROOM, 0
        try:
            got = FL.serve(R_, again=(plan_, alone(R_, plan_, b), ()))
        finally:
            FL.MOVE_ROOM = room
        return got is not None and list(got[1]) == [b] and got[1][b][1] is None

    def clear(b, a_, c_, vias_=vnet):
        """the pad layer from ball b toward (a_, c_), a ball's place on: no pad, no lane's track, no via"""
        return all(q in R.free0 and R.occ[pl].get(q) is None and q not in R.vias and q not in vias_
                   for q in ((b[0] + t * a_, b[1] + t * c_) for t in range(1, 2 * m + 1)))
    # 15. the via of one ball of the pair asked away: the plan hangs it on the other
    balls = [at(R, i) for i in PAIR]
    hung = None
    for b, other in (balls, balls[::-1]):
        got = FL.serve(R, again=(plan, {own[b]}, ())) if own.get(b) in FL.sites_of(R, b) else None
        if got is not None and got[1].get(b) == ('a strap to a ball of its net', other):
            hung = (got[0], b, other)
            break
    stood = hung is not None and laid == len(BUS) and not left and all(outer(b) for b in balls) \
        and R.sup[hung[2]] not in R.plane_nets and hung[0][1].get(hung[2]) in FL.sites_of(R, hung[2]) \
        and clear(hung[2], 0, -1, hung[0][0])
    check('15. two balls of the outer row on one net with no pour: the via of one asked away, the plan hangs it on '
          'the other by a strap; that other keeps its via, its own layer off the edge clear', stood,
          (hung and hung[1:], [own.get(b) for b in balls], laid, left))
    if stood:
        i = PAIR[balls.index(hung[2])]
        check('15. the ball another ball hangs on is never left without a via -- and the same ball on a net of its '
              'own is, asked the same', not asked(R, hung[0], hung[2]) and asked(R1, plan1, at(R1, i)),
              (asked(R, hung[0], hung[2]), asked(R1, plan1, at(R1, i))))
    # 16. the inner balls beside the place with no ball
    h = (at(R, HOLE + 1)[0] - 2 * m, at(R, HOLE + 1)[1])
    beside = [(b, a_, c_) for a_, c_ in ((1, 0), (-1, 0), (0, 1), (0, -1))
              for b in [(h[0] - 2 * m * a_, h[1] - 2 * m * c_)]
              if b in R.sup and R.sup[b] not in R.plane_nets and not outer(b) and own.get(b) in FL.sites_of(R, b)
              and not any(t == b for t in own.values()) and clear(b, a_, c_)]
    check(f'16. a place of the array with no ball: {len(beside)} inner balls beside it on nets with no pour, each '
          f'with a via of its own, no ball hanging on it, its own layer clear onto that place',
          len(beside) >= 2 and str(HOLE) not in R.ball, (len(beside), h))
    bare = [b for b, _a, _c in beside if asked(R, plan, b)]
    check('16. ...none of them is ever left without a via: the way off an inner ball is no edge', beside and not bare,
          bare)


class Field:
    """a field stood in for by what answer_in_place asks of it: `plans` {the vias moved, as a frozen set of points:
    [a plan's name, ..] in the order the supply's plan gives them}, `names` {a plan's name: the keys the walls then
    name}; a plan named in `shifts` draws a bus's plan other than as written"""

    def __init__(self, plans, names, first, shifts=(), lessons=None):
        self.plans, self.names, self.first, self.shifts = plans, names, list(first), set(shifts)
        self.lessons = lessons or {}
        self.drawn, self.on_file = [], ()

    def replan(self, steps):
        picked = []
        for spots, no in steps:
            asked = self.plans.get(frozenset(spots))
            if asked is None:
                return None
            ruled = (no or {}).get('U1', set())
            name = next((nm for nm in asked if frozenset({(nm, nm)}) not in ruled), None)
            if name is None:
                return None
            picked.append(name)
        return ({'U1': tuple(picked)}, {'U1': set()}, {'U1': {picked[-1]: ('a via on a free site', picked[-1])}} if picked
                else {}, [f'plan {picked[-1]}'] if picked else [])

    def lay(self, moved=None, stood=None):
        self.on_file = tuple((moved or {}).get('U1', ()))
        self.drawn.append(self.on_file)
        return 0, ['BUS'], {'buses': {'b': {'ends': 2 if set(self.on_file) & self.shifts else 1}}}, []

    def walls(self, _bp, _refs, _bus):
        keys = list(self.names[self.on_file[-1]] if self.on_file else self.first)
        return [(k, 'NET', 'sites', [(1.0, 1.0)]) for k in keys], \
            {k: iter(self.lessons.get(k) or [[(1.0, 1.0)], [(2.0, 2.0)]]) for k in keys}

    def round(self):
        got, more = self.walls(None, None, None)
        return {'draw': (self.lay, self.replan, {'buses': {'b': {'ends': 1}}}, []), 'rc': 0, 'Bp': None, 'refs': ['U1'],
                'bus': ['BUS'], 'got': got, 'rings': [(k, 'NET', more[k]) for k, *_r in got], 'moved': None}


def answer(field):
    c = field.round()
    with contextlib.redirect_stdout(io.StringIO()) as said:
        left = LG.answer_in_place(c, os.path.join(tempfile.gettempdir(), 'no-such-field.kicad_pcb'), field.walls)
    return c, left, said.getvalue()


def field_checks():
    one = frozenset({(1.0, 1.0)})
    two = frozenset({(2.0, 2.0)})
    # 7. the first plan frees the ball and names nothing new
    f = Field({one: ['p1', 'p2']}, {'p1': []}, ['U1.A'])
    c, left, said = answer(f)
    check('7. a move that frees the ball and names nothing new stands; the field is left drawn with it',
          left == [] and f.on_file == ('p1',) and len(c['moved']) == 1 and c['got'] == []
          and 'no lane touched' in said, (left, f.on_file, c['moved'], said))
    # 8. the first plan frees it by ringing in another ball: the next plan asked
    f = Field({one: ['p1', 'p2']}, {'p1': ['U1.B'], 'p2': []}, ['U1.A'])
    c, left, said = answer(f)
    check('8. a move that frees the ball by ringing in another is no answer: the next plan is asked, and stands',
          left == [] and f.drawn[:2] == [('p1',), ('p2',)] and f.on_file == ('p2',), (left, f.drawn, said))
    f = Field({one: ['p1']}, {'p1': ['U1.B']}, ['U1.A'])
    c, left, said = answer(f)
    check('8. ...and with no other plan the ball is left, the field drawn again as it stood',
          left == ['U1.A'] and f.on_file == () and c['moved'] == [], (left, f.on_file, c['moved']))
    # 9. a bus's plan not as written
    f = Field({one: ['p1', 'p2']}, {'p1': [], 'p2': []}, ['U1.A'], shifts=['p1'])
    c, left, said = answer(f)
    check('9. a move after which a bus\'s plan is not as it was written is no answer: the next plan asked',
          left == [] and f.on_file == ('p2',), (left, f.drawn))
    # 10. no move answers: returned, the field as it stood; the second lesson asked after the first
    f = Field({one: ['p1'], two: ['q1']}, {'p1': ['U1.A'], 'q1': ['U1.A']}, ['U1.A'])
    c, left, said = answer(f)
    check('10. a ball no move answers is returned -- each of its lessons asked in turn -- and the field is drawn '
          'again as it stood', left == ['U1.A'] and f.drawn == [('p1',), ('q1',), ()] and 'no move' in said,
          (left, f.drawn, said))
    # 11. bounded
    import group_ends as ge
    many = [f'p{i}' for i in range(3 * ge.WALL_CANDS)]
    f = Field({one: many}, {nm: ['U1.A'] for nm in many}, ['U1.A'])
    c, left, said = answer(f)
    check(f'11. the drawings asked for one ball are bounded ({ge.WALL_CANDS})',
          left == ['U1.A'] and len([d for d in f.drawn if d]) == ge.WALL_CANDS, len(f.drawn))
    # 14. two balls rung in, one via in both rings: that lesson first
    three = frozenset({(3.0, 3.0)})
    f = Field({one: ['a1'], two: ['s1'], three: ['b1']}, {'a1': ['U1.B'], 's1': [], 'b1': ['U1.A']}, ['U1.A', 'U1.B'],
              lessons={'U1.A': [[(1.0, 1.0)], [(2.0, 2.0)]], 'U1.B': [[(3.0, 3.0)], [(2.0, 2.0)]]})
    c, left, said = answer(f)
    check('14. of two balls rung in, the lesson that frees both is asked first: one move, one drawing',
          left == [] and f.drawn == [('s1',)] and len(c['moved']) == 1 and c['got'] == [], (left, f.drawn, said))
    f = Field({one: ['a1'], two: ['s1']}, {'a1': [], 's1': []}, ['U1.A'],
              lessons={'U1.A': [[(1.0, 1.0)], [(2.0, 2.0)]]})
    c, left, said = answer(f)
    check('14. ...and one ball alone is asked its lessons as they come', left == [] and f.drawn == [('a1',)],
          (left, f.drawn))


have = 'again' in inspect.signature(FL.serve).parameters and hasattr(LG, 'answer_in_place')
check("the supply's plan gives a few vias other places with the rest as planned (lattice_ends.serve's `again`), and "
      'the field answers a ball it rings in where it stands (lattice_group.answer_in_place) -- without them a ringed '
      "ball's only answer is the field laid again, its lanes moved", have)
if have:
    R0, plan0, _num = lattice_checks()
    edge_checks(R0, plan0)
    field_checks()
print(f'{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
