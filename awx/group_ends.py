#!/usr/bin/env python3
"""group_ends.py CAPTURES OUT --board=BOARD [--rungs-below=TRACK:VIA,..] [--after=GROUP] --
THE GROUP'S ENDS: the ends of every bus off one shared array, and the arrays' whole fanout with them, laid as one
field for the buses' own routes.

  main           the group's step (negotiated_buses.route_grouped): the board prepared -- the balls joined beneath their
                 array, the packs' rail pads tied (field_ties) --, then every end and the field found by one search on
                 the parts' lattices (lattice_group.solve)
  field_walls    whom the field as laid walls in, and what the next laying is told for it (walled_on, ways_on,
                 shut_by_escapes, island_cuts)
  bus_nets ..    what a bus's own step reads of it (its ends handed on: bus_ends.py)

CAPTURES: a directory of DEST.ends.pkl, each bus's plan state as its own run built it on its base board
(lattice_capture under ENDS_CAPTURE): its nets and pads, its frame, its cut, its run's settings. BOARD: the board the
group is laid on. OUT: group.json (each bus's plan, its frame, its cuts) and shared_field.kicad_pcb (BOARD with the
arrays' copper on it). --rungs-below: the fab ladder's rungs under these sizes; a field that leaves a bus net without
an end then ends with NO_ROOM, and the step lays the group again a rung down. --after: the directory OUT of a lay
before this one, of the same captures, board and sizes: nothing is searched, the best start that it did not lay is laid."""
KRT_TOOL = {'scope': [], 'kind': 'actor'}   # a research tool (awx), catalogued, shown at no door

import collections
import contextlib
import copy
import io
import itertools
import json
import math
import os
import pickle
import re
import shutil
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
import awx_settings  # noqa: E402
import bus_events  # noqa: E402
import held  # noqa: E402

BARE = 2.0          # mm round an array's balls: a bus's own fanout's copper there is not the group's
# two lanes of two buses that meet with their exits nearer than this round the array (mm) leave on two layers: the
# meeting comes within a few mm of an exit, before a via fits, and no change of layer mends it (a negotiated run's
# couplings: with the exits under 8 mm apart 34 of 35 such crossings stayed broken, 8 to 16 mm half, beyond 16 none)
NEAR_EXITS = 16.0
# an exit's FRONT read this far (mm): its straight way out clear past the solve's no-change zone and a via's room --
# at 1.2 a pair left on the back layer 2 mm short of a part's pad, no room to change before it
EXIT_REACH = 2.0
# (a bus's own run's settings that name ITS fanout: not the group's)
OWN_KEYS = ('FANOUT_NETS', 'DEST', 'ENDS_CAPTURE', bus_events.BUS)


WALL_VIAS = 2       # (field_walls) the most of the field's vias round a walled pad one lesson gives other sites
WALL_CANDS = 10     # (field_walls) the field's vias nearest such a pad asked of, alone and two at a time


def walled_on(before, after, refs, bus, prot, balls=False):
    """(the walls' nets of `after`, the rung, ['REF.PAD']): the pads later routes must reach beside the arrays `refs`
    and beneath them (route_bus._cage_pads, `after`'s copper the copper near) that the step's own cage test
    (route_bus._caged_on, at the finest a later step draws: the grade's question, the far one too, on the raster: a
    remedy's selection, its lessons' own test the route grid's too) finds walled in on `after` and free on `before`
    (both parsed).
    The walls are the bus's nets (`bus`, full names), the protected ones (`prot`) and the poured ones. `balls`: the
    arrays' own balls asked instead (route_bus._cage_balls, a poured net's left to its pour), every via on an array's
    sites a wall too (route_bus._caged_on's `sites`) -- the step's grade's question of them"""
    import route_bus as rb
    bus, prot = set(bus), set(prot)

    def fixed_of(pcb):
        return {i for i, nn in pcb.nets.items() if nn.name in bus | prot} | \
            {z.net_id for z in (pcb.zones or []) if z.net_id}
    ff, fb = fixed_of(after), fixed_of(before)
    rung = rb._cage_rung(after)
    if balls:
        poured = {z.net_id for z in (after.zones or []) if z.net_id}
        asked = {r: [p.pad_number for p in ps if p.net_id not in poured]
                 for r, ps in rb._cage_balls(after, refs, bus).items()}
    else:
        asked = {r: [p.pad_number for p in ps] for r, ps in rb._cage_pads(after, refs, bus, after.segments,
                                                                             after.vias).items()}
    reach = rb._cage_reach(after, bus)
    # (a SELECTION, on the raster: the lessons' own test asks the route grid too -- route_bus._caged_on's `grid`)
    now = rb._caged_on(after, asked, ff, rung, reach=reach, sites=rb._array_sites(after, refs) if balls else None,
                       grid=False)
    if not now:
        return ff, rung, []
    was_k = collections.defaultdict(list)
    for k in now:
        was_k[k.split('.', 1)[0]].append(k.split('.', 1)[1])
    was = set(rb._caged_on(before, dict(was_k), fb, rung, reach=reach,
                           sites=rb._array_sites(before, refs) if balls else None, grid=False))
    return ff, rung, [k for k in now if k not in was]


def shut_in(before, after, refs, bus, rung):
    """['REF.PAD']: the balls of the arrays `refs` on no net of `bus` and none that pours that no track of `rung` leads out of their own view on `after`, EVERY net's copper there a
    wall (route_bus._caged_on), and did on `before` (both parsed)"""
    import route_bus as rb

    def now(pcb, keys):
        return rb._caged_on(pcb, keys, {o.net_id for o in [*pcb.segments, *pcb.vias, *(pcb.zones or [])] if o.net_id}, rung, far=False)
    poured = {z.net_id for z in (after.zones or []) if z.net_id}
    got = now(after, {r: [p.pad_number for p in ps if p.net_id not in poured] for r, ps in rb._cage_balls(after, refs, bus).items()})
    was = set(now(before, rb._by_ref(got))) if got else set()
    return [k for k in got if k not in was]


def ways_on(before, after, refs, bus, prot):
    """['REF.PAD'] THE SUPPLY PADS LEFT NO WAY: of the pads later routes must reach beside the arrays `refs` and beneath
    them (route_bus._cage_pads, `after`'s copper the copper near), each a supply pad (route_bus._supply_pad) that reaches no via site and no via of its net
    on `after` and did on `before` (both parsed; route_bus._ways_closed, at the finest a later step draws). The walls
    are walled_on's: the bus's nets (`bus`, full names), the protected ones (`prot`) and the poured ones"""
    import route_bus as rb
    bus, prot = set(bus), set(prot)

    def fixed_of(pcb):
        return {i for i, nn in pcb.nets.items() if nn.name in bus | prot} | \
            {z.net_id for z in (pcb.zones or []) if z.net_id}
    rung = rb._cage_rung(after)
    asked = {r: [p.pad_number for p in ps] for r, ps in rb._cage_pads(after, refs, bus, after.segments,
                                                                         after.vias).items()}
    now = rb._ways_closed(after, asked, fixed_of(after), rung)
    if not now:
        return []
    was = set(rb._ways_closed(before, rb._by_ref(now), fixed_of(before), rung))
    return [k for k in now if k not in was]


def _via_places(f, pad, rung, gone=()):
    """THE PLACES FOR A VIA in or beside `pad` on the board `f` (parsed), its own net's copper no wall and every other
    net's one (`gone`: ids of copper taken away): the points of the route step's tap grid within
    route_bus._site_reach of its copper where a via of `rung` stands clear on every layer and off the other vias'
    drills, reached from the pad by a straight track of `rung` on its layer. [(x, y)], the nearest first. Measured, not
    read off the cage's raster, which keeps a cell to spare: an array's own site between four balls, 0.024 mm to spare
    beside each, read closed to a capacitor's pad over it that then took its via there"""
    import check_drc
    import copper_gates
    import rules as _rules
    import route_bus as rb
    from field_ties import _seg_gap
    from geometry_utils import via_on_layer
    from net_queries import pad_on_layer
    from routing_defaults import FINE_TAP_GRID_STEP as g
    track, via, cl = rung
    layers = list(f.board_info.copper_layers)
    home = next((L for L in layers if pad_on_layer(pad, L)), layers[0])
    c = (pad.global_x, pad.global_y)
    far = math.hypot(pad.size_x, pad.size_y) / 2.0 + rb._site_reach(rung)
    near = lambda x, y, m: math.hypot(x - c[0], y - c[1]) <= far + via + cl + m                    # noqa: E731
    pads = [q for fp in f.footprints.values() for q in fp.pads if q.net_id != pad.net_id
            and near(q.global_x, q.global_y, math.hypot(q.size_x, q.size_y))]
    segs = [s for s in f.segments if s.net_id != pad.net_id and id(s) not in gone
            and _seg_gap(c, c, (s.start_x, s.start_y), (s.end_x, s.end_y)) <= far + via + cl + s.width]
    vias = [v for v in f.vias if id(v) not in gone and near(v.x, v.y, 1.0)]
    gates = copper_gates.Gates(f)
    r = _rules.active()
    hth, drill = getattr(r, 'hole_to_hole', None) or 0.0, getattr(r, 'via_drill', None) or 0.0
    eps = 1e-6
    out = []
    for i in range(int(math.floor((c[0] - far) / g)), int(math.ceil((c[0] + far) / g)) + 1):
        for j in range(int(math.floor((c[1] - far) / g)), int(math.ceil((c[1] + far) / g)) + 1):
            q = (round(i * g, 6), round(j * g, 6))
            if check_drc.point_to_pad_distance(q[0], q[1], pad) > rb._site_reach(rung) + 1e-9:
                continue
            room = via / 2.0 + cl - eps
            if any(check_drc.point_to_pad_distance(q[0], q[1], p) < room for p in pads
                   if any(pad_on_layer(p, L) for L in layers)) \
                    or any(_seg_gap(q, q, (s.start_x, s.start_y), (s.end_x, s.end_y)) - s.width / 2.0 < room
                           for s in segs) \
                    or any(math.hypot(v.x - q[0], v.y - q[1]) < max(
                        (v.size / 2.0 + room) if v.net_id != pad.net_id else 0.0,
                        (v.drill + drill) / 2.0 + hth - eps) for v in vias) \
                    or not gates.via_ok(q, via, pad.net_id, cl):
                continue
            room = track / 2.0 + cl - eps
            n = max(1, int(math.ceil(math.dist(c, q) / 0.01)))
            leg = [(c[0] + (q[0] - c[0]) * k / n, c[1] + (q[1] - c[1]) * k / n) for k in range(n + 1)]
            if any(check_drc.point_to_pad_distance(x, y, p) < room for p in pads if pad_on_layer(p, home)
                   for x, y in leg) \
                    or any(_seg_gap(c, q, (s.start_x, s.start_y), (s.end_x, s.end_y)) - s.width / 2.0 < room
                           for s in segs if s.layer == home) \
                    or any(_seg_gap(c, q, (v.x, v.y), (v.x, v.y)) - v.size / 2.0 < room for v in vias
                           if v.net_id != pad.net_id and via_on_layer(v, home)):
                continue
            out.append(q)
    return sorted(out, key=lambda q: (math.dist(c, q), q))


def _left_to_route(f, pad, sites, refs, held, walls, rung, reach):
    """whether THE ROUTE STEP CAN FREE `pad` by moving the vias at `sites` (a lesson's; the pad free with them gone): each
    is a ball's of an array of `refs`, on a net no later step holds (none of `held`), and that ball has another place
    for its via (_via_places) from which the pad stays free. Beneath an array a ball's via has its own few sites, and
    where the balls round it hold the others it is laid again where it stood: such a pad was left to the route, the
    route took the escape up, found no other place for it, and one of the two nets shipped open"""
    import copy
    import route_bus as rb
    gone = [v for v in f.vias if any(abs(v.x - x) < 1e-3 and abs(v.y - y) < 1e-3 for x, y in sites)]
    if any(v.net_id in held for v in gone):
        return False
    ids = {id(v) for v in gone}
    for v in gone:
        balls = [p for r in refs if r in f.footprints for p in f.footprints[r].pads if p.net_id == v.net_id]
        ball = min(balls, key=lambda p: math.hypot(p.global_x - v.x, p.global_y - v.y), default=None)
        if ball is None or math.hypot(ball.global_x - v.x, ball.global_y - v.y) > rb.WALL_NEAR:
            continue                        # (no ball's escape: a track's own via, the route's to lay elsewhere)
        for q in _via_places(f, ball, rung, ids | {id(s) for s in f.segments if s.net_id == v.net_id}):
            if math.dist(q, (v.x, v.y)) < 1e-3:
                continue
            g = copy.copy(f)
            w = copy.copy(v)
            w.x, w.y = q
            g.vias = [o for o in f.vias if id(o) not in ids] + [w]
            if not rb._caged_on(g, {pad.component_ref: [pad.pad_number]}, walls, rung, reach=reach):
                break
        else:
            return False
    return True


def shut_by_escapes(f, pad, sets, refs, held, walls, rung, reach):
    """whether `pad` -- walled in on `f` (parsed) by all the copper that stands (`walls`, its nets), free of it with
    each of the vias `sets` ([[(x, y)]]) gone -- STAYS SO for the route step: a supply pad, whose way is one via, with
    no place for it (_via_places), and none of the sets the route's to move (_left_to_route). A signal's way is a
    route, which no such place decides: left to the route step. Asked by the field (field_walls), which then has a
    lesson for it, and by the step's grade (route_bus.walled_grade), which names it"""
    import route_bus as rb
    if not rb._supply_pad(f, pad, rb._poured_layers(f)) or _via_places(f, pad, rung):
        return False
    return not any(_left_to_route(f, pad, at, refs, held, walls, rung, reach) for at in sets)


def field_walls(bare, bare_path, field, refs, bus, every=None, apart=None, loads=None):
    """THE PADS THE FIELD WALLS IN, and each one's lesson: the pads later routes must reach beside the arrays `refs`
    and beneath them (route_bus._cage_pads -- a decoupling capacitor's, a test point's) that the step's own cage test
    (route_bus._caged, at the finest a later step draws) finds walled in on the laid `field` and free on the bare board
    `bare` (parsed; its path `bare_path`, its project's protected nets walls as the bus step's grade reads them). The
    walls are the bus's nets (`bus`, full names), the poured nets and the protected -- under an array, the lattice of
    the plane balls' drops, each a via on a site between four balls: two vias a pitch apart leave less room than a
    track and its clearances, and a capacitor's supply pad in a cell of them with no via of its own net beside it was
    reached from nowhere, its net shipped open.
    The human board runs a short track from such a pad through sites its drops leave empty to a via of the pad's own
    net half a millimetre to a millimetre off. Each such pad's lesson:
    'sites' -- the fewest of the field's vias of other nets round it (WALL_CANDS nearest within WALL_NEAR, one, else
    WALL_VIAS of them, the nearest first; no bus net's, no locked one) whose sites, left to no other net's drop, free it
    (`what`: their centres) -- the balls dropped there take another site, share a via of their net or are strapped;
    None -- no such sites free it (`what`: why); 'ball' -- so for a ball of an array (below); 'runs' -- a way for its pour (off_pour). A SUPPLY PAD THE FIELD
    LEAVES NO WAY (ways_on: no via site its layer reaches, no via of its net) is None too -- it keeps a place for its own
    via. And each supply island the field's vias cut (island_cuts).
    `every` (a dict, filled): for each ball of an array and each island so named, its key -> EVERY such lesson in the
    order they are asked, the first the one `what` gives -- the least sets of vias whose moving frees it, as they
    are wanted (the lattice's local answer moves a few vias and asks the field again: lattice_group.solve). `apart`, `loads`: island_cuts'.
    [(the pad 'REF.PAD', its net, kind, what)]"""
    import itertools
    import route_bus as rb
    from kicad_parser import parse_kicad_pcb, is_immutable_copper
    from protected_nets import read_protected_nets, pro_path_for_board
    with contextlib.redirect_stdout(io.StringIO()):
        f = parse_kicad_pcb(field)
    bus = set(bus)
    prot = set(read_protected_nets(pro_path_for_board(bare_path)))
    ff, rung, walled = walled_on(bare, f, refs, bus, prot)
    reach = rb._cage_reach(f, bus)
    cl = rung[2]

    def gap(o, p):
        """the copper of via `o` to pad `p`'s rectangle"""
        hx, hy = p.size_x / 2, p.size_y / 2
        return math.hypot(max(abs(o.x - p.global_x) - hx, 0.0), max(abs(o.y - p.global_y) - hy, 0.0)) - o.size / 2

    def lessons(k, walls, sites=None, far=True):
        """the pad `k`'s lessons, each as it is asked for: (the pad, the sites of the fewest of the field's vias of
        other nets round it -- `walls`' nets, no bus net's, no locked one -- whose moving frees it, how many were
        asked), the first the fewest and nearest; no set that holds one given before. With `sites`
        (route_bus._array_sites), a ball's: every via on them a wall, and after the moves of `walls`' vias another
        ball's via there is asked too -- a drop moved takes another site, shares a via of its net or is strapped,
        where a ball whose escape moved loses the site it had, and one field so freed a ball by ringing in its
        neighbour's. At the end (the pad, None, how many were asked)"""
        r, n = k.split('.', 1)
        pad = next(p for p in f.footprints[r].pads if p.pad_number == n)
        crop = rb._cropped(f, f.footprints[r])
        on_site = rb._site_via(sites) if sites else None
        nc, given = 0, []
        for ok in [lambda v: v.net_id in walls] + ([lambda v: v.net_id in walls or on_site(v)] if on_site else []):
            cands = sorted(((gap(v, pad), i) for i, v in enumerate(crop.vias)
                            if v.net_id != pad.net_id and ok(v) and f.nets[v.net_id].name not in bus
                            and not is_immutable_copper(v)), key=lambda t: t[0])
            cands = [crop.vias[i] for d_, i in cands if d_ <= rb.WALL_NEAR][:WALL_CANDS]
            nc = len(cands)
            combos = sorted((c_ for size in range(1, WALL_VIAS + 1)
                             for c_ in itertools.combinations(range(len(cands)), size)),
                            key=lambda c_: (len(c_), sum(c_)))
            for c_ in combos:
                gone = {id(cands[i]) for i in c_}
                if any(g_ <= gone for g_ in given):
                    continue
                # (the grade's own question, the far one too)
                if not rb._caged_on(f, {r: [n]}, walls, rung, near={r: crop}, reach=reach, sites=sites, drop=gone, far=far):
                    given.append(gone)
                    yield pad, [(round(cands[i].x, 4), round(cands[i].y, 4)) for i in c_], nc
        yield pad, None, nc

    def lesson(k, walls, sites=None, rest=None, far=True):
        """the first of lessons(); `rest` (a list, filled): the lesson given, then those after it as they are asked"""
        it = lessons(k, walls, sites, far)
        pad, hit, nc = next(it)
        if rest is not None and hit:
            rest.append(itertools.chain([hit], (h_ for _p, h_, _n in it if h_)))
        return pad, hit, nc

    out = []
    for k in walled:
        pad, hit, nc = lesson(k, ff)
        out.append((k, pad.net_name, 'sites', hit) if hit else
                   (k, pad.net_name, None, f'no {WALL_VIAS} of the {nc} vias of other nets round it free it'))
    # (...AND A BALL OF THE ARRAYS THE FIELD WALLS IN -- the step's grade's question of it (walled_on's `balls`): every
    # via on an array's sites a wall, whatever its net. Each ball's way out under its array is its own via's, through
    # the sites the field leaves empty, and a ball whose via the field ringed with the drops and escapes of the balls
    # round it shipped open, the route step finding no way for it. Its lesson is a pad's: the sites of the fewest vias
    # round it whose moving frees it, left to no other net's via; a ball none frees is named, the field kept no place)
    sites = rb._array_sites(f, refs)
    _fb, _r, walled_b = walled_on(bare, f, refs, bus, prot, balls=True)
    for k in walled_b:
        rest = []
        pad, hit, nc = lesson(k, ff, sites, rest)
        out.append((k, pad.net_name, 'sites', hit) if hit else
                   (k, pad.net_name, 'ball', f'no {WALL_VIAS} of the {nc} vias round its own free it'))
        if every is not None and rest:
            every[k] = rest[0]
    for k, net_, way in off_pour(bare, f, refs, bus, prot, ff, rung, reach, sites):
        out.append((k, net_, 'runs', way) if way else (k, net_, 'ball', 'its drop stands on a scrap of its pour, and no way leads across the runs beside it to the rest'))
    # (...AND A PAD THE FIELD'S COPPER, ALL OF IT, WALLS IN, THAT NO MOVE OF A FEW OF ITS OTHER NETS' VIAS FREES: the
    # walls above are the copper no later step moves -- the bus's, the protected nets', the poured nets' -- and the
    # other nets' copper the field laid, their balls' escapes, is a later route's to move. Under an array it is not
    # moved: a capacitor's supply pad beneath one, between two of a bus's lanes on its own face, had its one way out
    # past another ball's escape via, and its only via site, between four balls of its net, under a lane on the
    # array's face; the route step's tap found no site and would not rip the escape, and the net shipped open. Such a
    # pad keeps a place for its own via, as one the bus's copper alone walls in. One that moving a via or two of
    # other nets frees is left to the route, their nets' own copper laid again -- but for a supply pad with no place
    # for a via of its own whose walls the route cannot move: it has the lesson of any the field walls in,
    # shut_by_escapes)
    allc = {o.net_id for o in list(f.segments) + list(f.vias) if o.net_id}
    names = {f.nets[i].name for i in allc if i in f.nets and f.nets[i].name}
    fa, _r, walled_a = walled_on(bare, f, refs, bus, prot | names)
    for k in walled_a:
        if k in walled:
            continue
        pad, hit, nc = lesson(k, fa)
        if hit is None:
            out.append((k, pad.net_name, None, f'the field\'s copper, all of it, walls it in, and no {WALL_VIAS} of the '
                                               f'{nc} vias of other nets round it free it'))
        elif shut_by_escapes(f, pad, (h_ for _p, h_, _n in lessons(k, fa) if h_), refs, ff, fa, rung, reach):
            out.append((k, pad.net_name, 'sites', hit))
    # (...AND A BALL OR A PIN THAT ALL OF THE FIELD'S COPPER SHUTS IN, in its own view: what stands round it then is not the bus's alone, and the step's grade let it pass as free
    # once a later step moves another net's escape. No later step did: over twenty-eight finished boards every net left open was one so excused, of seven pads four. Its lesson
    # is a walled ball's: the sites of the fewest vias round it, whoever's but the bus's, left to no other net's)
    named = {k_ for k_, *_r in out}
    for k in shut_in(bare, f, refs, bus, rung):
        if k in named:
            continue
        rest = []
        pad, hit, nc = lesson(k, fa, None, rest, far=False)
        out.append((k, pad.net_name, 'sites', hit) if hit else
                   (k, pad.net_name, 'ball', f'all of the field\'s copper shuts it in, and no {WALL_VIAS} of the {nc} vias round it free it'))
        if every is not None and rest:
            every[k] = rest[0]
    # (...AND A SUPPLY PAD THE FIELD LEAVES NO WAY -- no via site its layer reaches, no via of its net: ways_on. Its pour
    # is on another layer and its way to it a via, and the cage test reads the view's edge as a way out: a capacitor's
    # rail pad under an array, the field's inner teeth of three lanes across its one free site, passed every test of
    # the field and shipped open. Such a pad keeps a place for its own via, as one the cage test walls in.)
    named = {k_ for k_, *_r in out}
    for k in ways_on(bare, f, refs, bus, prot):
        if k in named:
            continue
        r, n = k.split('.', 1)
        pad = next(p for p in f.footprints[r].pads if p.pad_number == n)
        why = f'no via site its layer reaches at {rung[0]}/{rung[1]}/{rung[2]}, nor a via of its net'
        out.append((k, pad.net_name, None, why))
    cuts = island_cuts(bare, f, bus, apart, loads)
    if every is not None:
        every.update((k, [what]) for k, _n, kind, what in cuts if kind == 'sites')
    return out + cuts


def off_pour(bare, f, refs, bus, prot, fixed, rung, reach, sites):
    """THE BALLS OF A POURED NET THAT THE FIELD'S RUNS SHUT OFF THEIR POUR: each stands, by its drop, on a scrap of the pour, a piece other than its main one
    (route_bus.pour_cut), and the step's grade's cage test finds it walled in -- a ground ball's drop on the ground's layer between two runs, the drops above and below it
    another net's, had no other way either, and its net shipped open. No via at such a cut parts the two pieces; the runs do. Each one's lesson is A WAY FOR ITS POUR: the shortest
    one from the scrap to the main piece across runs of the bus alone (route_bus.pour_channel) -- one run, straight across --, on which no other net's track may stand in the
    next round (lattice_array.leave_ways). (`fixed`, `rung`, `reach`, `sites`: the cage test's.) [('REF.PAD', its net, (layer, [(x, y)], how near a track may not come) or None)]"""
    import route_bus as rb
    import rules as _rules
    poured = {z.net_id for z in (f.zones or []) if z.net_id}
    asked = {r: [p.pad_number for p in ps if p.net_id in poured] for r, ps in rb._cage_balls(f, refs, bus).items()}
    now = rb._caged_on(f, asked, fixed, rung, reach=reach, sites=sites)
    if not now:
        return []
    fb = {i for i, n in bare.nets.items() if n.name in bus | prot} | {z.net_id for z in (bare.zones or []) if z.net_id}
    was = set(rb._caged_on(bare, rb._by_ref(now), fb, rung, reach=reach, sites=rb._array_sites(bare, refs)))
    balls = collections.defaultdict(list)
    for k in now:
        if k not in was:
            r, n = k.split('.', 1)
            p = next(p_ for p_ in f.footprints[r].pads if p_.pad_number == n)
            balls[p.net_id].append(p)
    view, step = rb._pour_view(f, bus, refs)
    if not balls or view is None:
        return []
    off, _pieces = rb.pour_cut(f, balls, view, step, rung)
    soft = {id(s): f.nets[s.net_id].name for s in f.segments if s.net_id in f.nets and f.nets[s.net_id].name in bus and not s.locked}
    out = []
    for p in (p_ for ps in balls.values() for p_ in ps):
        k = f'{p.component_ref}.{p.pad_number}'
        if k not in off:
            continue
        ch = rb.pour_channel(f, p, fixed, rung, soft, bus, refs=refs, straight=True)
        ls = {L for _a, _b, L in ch['lines']} if ch else set()
        way = None
        if len(ls) == 1:
            pts = [ch['lines'][0][0]] + [b for _a, b, _L in ch['lines']]
            way = (ls.pop(), [(round(x, 3), round(y, 3)) for x, y in pts], round(ch['width'] / 2 + rung[2] + _rules.active().fan_track / 2, 4))
        out.append((k, p.net_name, way))
    return out


def island_cuts(bare, f, bus, apart=None, loads=None):
    """THE SUPPLY ISLANDS THE FIELD'S VIAS CUT IN TWO, and each one's lesson: a rail's island on a split power layer
    (route_bus.supply_islands, read on the bare board `bare`) whose pads -- its balls and its loads inside its outline
    -- the laid field `f` (both parsed) leaves in more pieces of two pads or more, its pour reckoned by the fill model
    (check_connected.check_net_connectivity on plane_fill_model), than the field does without the vias of other nets
    it laid there. Under an array the field stands a via of another net on nearly every site; where they stand across
    a neck of the island's outline no fill of its minimum width is left between them, the island pours in two, the
    loads tied to one piece are cut off the balls of the other, and the net shipped open (the step's grade,
    route_bus.supply_cuts, reads it once the field is braided and tied; the drops, each laid where its own plane is,
    never asked it). AND EVERY OTHER POUR ON AN INNER LAYER, a layer's background too, and a piece of one pad: a ball whose drop
    stands in a bay another pour's outline leaves it, vias of other nets across the bay's mouth, is joined to a scrap of
    fill and to nothing else; no tap finds it a second way out, and it shipped open.
    Each one's lesson is a pad's: the sites of the fewest of those vias (no bus net's, no locked one; among those whose
    clearance meets two pieces of its fill, one, else WALL_VIAS of the WALL_CANDS meeting the most) whose moving joins
    it again, left to no other net's via; an island none joins is named ('island'). `apart` (a dict, filled): for each so named, with a lesson or
    without, how many pieces more the field leaves it in. `loads` (a dict, filled): for each supply island so named, its loads ('REF.PAD', a pad of no array)
    that those vias part from most of its balls, where there are any.
    [(the island 'NET@LAYER', its net, kind, what)]"""
    import plane_fill_model as pfm
    import route_bus as rb
    from check_connected import check_net_connectivity
    from geometry_utils import via_on_layer
    from kicad_parser import is_immutable_copper
    had = {(round(v.x, 3), round(v.y, 3)) for v in bare.vias}
    ids = {n.name: i for i, n in f.nets.items() if n.name}
    bus = set(bus)
    out = []
    asked, cu = [(L, nid0, [poly], box) for L, nid0, poly, box in rb.supply_islands(bare)], list(bare.board_info.copper_layers or ())
    had_ = {(L, nid0) for L, nid0, _p, _b in asked}
    other = collections.defaultdict(list)
    for z in bare.zones or ():
        if z.net_id and z.layer in cu[1:-1] and (z.layer, z.net_id) not in had_:
            other[z.layer, z.net_id].append(z.polygon)
    for (L, nid0), polys in sorted(other.items(), key=lambda t: (cu.index(t[0][0]), t[0][1])):
        xs, ys = zip(*[q for poly in polys for q in poly])
        asked.append((L, nid0, polys, (min(xs), min(ys), max(xs), max(ys))))
    for L, nid0, polys, box in asked:
        nm = bare.nets[nid0].name
        nid = ids.get(nm)
        zs = [z for z in (f.zones or ()) if z.net_id == nid]
        zl = [z for z in zs if z.layer == L]
        if nid is None or not zl:
            continue
        segs = [s for s in f.segments if s.net_id == nid]
        pads = [p for p in f.nets[nid].pads if any(rb._in_poly_((p.global_x, p.global_y), poly) for poly in polys)]

        def pieces(gone):
            """(the pour's pieces, by its pads, with the vias `gone` (ids) taken off, the board so seen)"""
            vs = [v for v in f.vias if id(v) not in gone]
            view = pfm.CopperView(f, f.segments, vs)
            got = check_net_connectivity(nid, segs, [v for v in vs if v.net_id == nid], pads, zs, pcb_data=view)
            at.update((p_[:2] + p_[3:], c_) for p_, c_ in got['pad_components'].items())
            return len(set(got['pad_components'].values())), view
        grow = max((z.clearance or 0.0) + (z.min_thickness or 0.0) for z in zl)
        laid = [v for v in f.vias if v.net_id != nid and (round(v.x, 3), round(v.y, 3)) not in had
                and via_on_layer(v, L) and box[0] - grow - v.size <= v.x <= box[2] + grow + v.size
                and box[1] - grow - v.size <= v.y <= box[3] + grow + v.size]
        if len(pads) < 2 or not laid:
            continue
        at = {}

        def off_balls():
            """{'REF.PAD'} of the loads (pads of no array) that stand on another piece than the most of the pour's balls"""
            on = collections.defaultdict(list)
            for p in pads:
                on[rb.is_array(f.footprints[p.component_ref])].append((f'{p.component_ref}.{p.pad_number}', at.get((p.global_x, p.global_y, p.component_ref))))
            main = collections.Counter(c_ for _k, c_ in on[True] if c_ is not None).most_common(1)
            return {k_ for k_, c_ in on[False] if main and c_ != main[0][0]}
        ref = pieces({id(v) for v in laid})[0]
        were = off_balls()          # (with no via of the field's across it: a load that hangs on nothing yet, too)
        gone, n_c = [], 0
        while True:
            at = {}             # {(x, y, part): the piece that pad stands on}
            now, view = pieces({id(v) for v in gone})
            if apart is not None and not gone and now > ref:
                apart[f'{nm}@{L}'] = now - ref
            if loads is not None and not gone and now > ref and (L, nid0) in had_ and off_balls() - were:
                loads[f'{nm}@{L}'] = sorted(off_balls() - were)
            if now <= ref:
                break
            # (the vias whose clearance meets two pieces of the fill, those meeting the most first)
            models = [m for m in (pfm.get_zone_model(view, z) for z in zl) if m is not None]
            meet = []
            for v in laid:
                if any(v is g for g in gone) or f.nets[v.net_id].name in bus or is_immutable_copper(v):
                    continue
                for m in models:
                    r = v.size / 2 + grow + m.cell
                    lab = {m.query_component(v.x + r * math.cos(a * math.pi / 8), v.y + r * math.sin(a * math.pi / 8))
                           for a in range(16)} - {0, None}
                    if len(lab) >= 2:
                        meet.append((-len(lab), round(v.x, 4), round(v.y, 4), v))
                        break
            meet = [t[3] for t in sorted(meet, key=lambda t: t[:3])]
            n_c = max(n_c, len(meet))
            hit = next((c_ for size in range(1, WALL_VIAS + 1)
                        for c_ in itertools.combinations(meet if size == 1 else meet[:WALL_CANDS], size)
                        if pieces({id(v) for v in gone + list(c_)})[0] < now), None)
            if hit is None:
                break
            gone += list(hit)
        key = f'{nm}@{L}'
        if gone:
            out.append((key, nm, 'sites', [(round(v.x, 4), round(v.y, 4)) for v in gone]))
        elif now > ref:
            out.append((key, nm, 'island', f'no {WALL_VIAS} of the {n_c} vias of other nets at its cut join it'))
    return out


def lay_ties(out, ties_of, said):
    """THE TIE VIAS laid on the field OUT, in place: for each of `ties_of` [(a bus's nets, its destination array)], a
    via at every ball of that array with a pad of its own net under it on the other side
    (fanout_from_plan.tie_vias_under: checked clear of foreign copper and drills; a via-in-pad escape ties it by
    itself). Its lines are added to `said`. Returns the vias laid"""
    import fanout_from_plan as fp
    import ship_vias
    from kicad_parser import parse_kicad_pcb
    from kicad_writer import add_tracks_and_vias_to_pcb
    ties = []
    if ties_of:
        from coherent_nets import by_key
        with contextlib.redirect_stdout(io.StringIO()):
            pf = parse_kicad_pcb(out)
        byk = by_key(pf)
        for names_, dref in ties_of:
            nms_ = [n for n in names_ if n in byk]
            dpad_ = {n: next((p for p in byk[n][1].pads if p.component_ref == dref), None) for n in nms_}
            ties += fp.tie_vias_under(pf, nms_, byk, dpad_, ties, log=lambda *a: said.append(' '.join(map(str, a)).strip()))
        if ties:
            tmp = out[:-len('.kicad_pcb')] + '_tie.kicad_pcb'
            with contextlib.redirect_stdout(io.StringIO()):
                add_tracks_and_vias_to_pcb(out, tmp, [], ties, [], net_id_to_name={i: n.name for i, n in pf.nets.items()})
            os.replace(tmp, out)
            fp._drop_tie_siblings(tmp)
            with contextlib.redirect_stdout(io.StringIO()):
                ship_vias.stamp(out, 'group ties')
    return ties


# the model's exit where a bus has NO ROOM AT THESE SIZES and a rung below has (main: --rungs-below)
NO_ROOM = 7


def bus_key(dest):
    """a bus's name in group.json by its destination as a bus step names it: its capture's file's (lattice_capture.file_name), a bus to several parts ('A+B') 'A_B' there, and one to very
    many the beginning of it"""
    from lattice_capture import file_name
    return file_name(dest)


def source_of(caps):
    """the source of the group whose buses are captured `caps` {bus: its capture}: the group's own (GROUP_BUSES, its first bus's), or, of some of its buses without one of
    that source's, the one part no bus of them ends at. A bus from chip to chip (route_bus.chip_hops) starts at a part where another of the group's ends"""
    import negotiated_buses
    of = json.loads(next(iter(caps.values()))['env'].get(negotiated_buses.GROUP_BUSES) or '[]')
    got = {cap['st']['sref'] for cap in caps.values()}
    if of and of[0][0] in got:
        return of[0][0]
    got -= {r for cap in caps.values() for r in (cap['st'].get('dests') or [cap['st']['dref']])}
    if len(got) != 1:
        raise SystemExit(f'group_ends: the buses share one source, not {sorted(got)}')
    return got.pop()


def bus_nets(group, dest):
    """the nets the group (its directory `group`) gave bus `dest` its ends for, in the group's order"""
    g = json.load(open(os.path.join(group, 'group.json'))).get('buses') or {}
    dest = bus_key(dest)
    if dest not in g or not g[dest].get('plan'):
        raise SystemExit(f'group_ends: {os.path.join(group, "group.json")} holds no plan for the bus to {dest}')
    return list(g[dest]['plan']['nets'])


def every_net(group):
    """the nets of every bus of the group (its directory `group`), by the whole route's names; none where it wrote no field"""
    gj = os.path.join(group, 'group.json')
    if not os.path.isfile(gj):
        return set()
    with open(gj, encoding='utf-8') as fh:
        g = json.load(fh).get('buses') or {}
    return {n for b in g.values() for n in ((b.get('plan') or {}).get('nets') or ())}


def whose(group, name):
    """of bus `name` of the group (its directory `group`), of the nets another of its buses lays as well -- a line from the source to a chip and on from there to the next is two
    buses' (route_bus.line_buses) --: `nets`, those; and WHOSE THEIR COPPER ON THE FIELD IS, by its uuid (lattice_group.told_whose): `mine` this bus's lane's alone, `theirs` the
    other's alone, `both` what the two stand on, inside the part where they meet at one ball and mostly one via. What the other's lane has beyond that is no copper of this bus's
    lanes, and in the way of all of them (joint_lanes.foreign)"""
    got, gj = types.SimpleNamespace(nets=set(), mine=set(), theirs=set(), both=set()), os.path.join(group or '', 'group.json')
    if not group or not os.path.isfile(gj):
        return got
    with open(gj, encoding='utf-8') as fh:
        g = json.load(fh)
    name, nets = bus_key(name), {b: set((v.get('plan') or {}).get('nets') or ()) for b, v in (g.get('buses') or {}).items()}
    got.nets = {n for b, ns in nets.items() if b != name for n in ns & nets.get(name, set())}
    for n in got.nets:
        for u, of in (g.get('whose') or {}).get(n, {}).items():
            (got.theirs if name not in of else got.both if len(of) > 1 else got.mine).add(u)
    return got


def lock(board, uuids, on=True):
    """the tracks and vias `uuids` of the board file `board` locked, or freed again"""
    if not uuids:
        return
    txt = open(board, encoding='utf-8').read()
    for u in sorted(uuids):
        i = txt.find(f'(uuid "{u}")')
        if i < 0:
            continue
        b = max(txt.rfind('(segment', 0, i), txt.rfind('(via', 0, i))
        got = re.sub(r'\s*\(locked yes\)', '', txt[b:i])
        if on:
            got = re.sub(r'(\((?:width|layers)\b[^()]*\))', r'\1\n\t\t(locked yes)', got, count=1)
        txt = txt[:b] + got + txt[i:]
    with open(board, 'w', encoding='utf-8') as f:
        f.write(txt)


def layers_free(group, dest):
    """the group (its directory `group`) left the layers of bus `dest`'s ends to the bus's own solve, but
    the lanes its plan holds (`held_layers`: they cross another bus's lane, or run along one under an array)"""
    g = json.load(open(os.path.join(group, 'group.json'))).get('buses') or {}
    return ((g.get(bus_key(dest)) or {}).get('plan') or {}).get('held_layers') is not None


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    flags = [a for a in sys.argv[1:] if a.startswith('--')]
    if '--help' in flags or '-h' in sys.argv[1:] or len(args) < 2:
        print('usage: ' + __doc__.split(' -- ', 1)[0].strip())
        sys.exit(0 if '--help' in flags or '-h' in sys.argv[1:] else 2)
    held.stay_low()                    # (and each copy of the process for a start)
    cap_dir, out = args[0], args[1]
    board = next((a.split('=', 1)[1] for a in flags if a.startswith('--board=')), None)
    if not board:
        raise SystemExit('group_ends: --board=BOARD, the board the group is laid on')
    os.makedirs(out, exist_ok=True)
    log = lambda *a: print(*a, flush=True)   # noqa: E731
    caps = {}
    for f in sorted(os.listdir(cap_dir)):
        if f.endswith('.ends.pkl'):
            with open(os.path.join(cap_dir, f), 'rb') as fh:
                caps[f[:-len('.ends.pkl')]] = pickle.load(fh)
    t_all = time.time()
    log(f'group ends: {len(caps)} buses -- {", ".join(caps)}')
    # (WHAT THE RUN SAVES for a person to read: the code that ran, OUT/run.json)
    import run_trace
    run_trace.provenance(out, {'stage': 'group_ends', 'caps': os.path.abspath(cap_dir),
                               'board': os.path.abspath(board), 'flags': flags})
    first = next(iter(caps.values()))
    sref = source_of(caps)
    bus_events.for_group(sref)
    bus_events.doing('the board made ready for the ends')
    # (the group's own settings: the first bus's run's, without what names that bus's own fanout)
    genv = {k: v for k, v in first['env'].items() if k not in OWN_KEYS}
    with awx_settings.given(genv):
        import rules as _rules
        _rules.install_defaults()
        import escape_moves as em
        from kicad_parser import parse_kicad_pcb
        import fanout_from_plan as fp_
        fp_.PAIR_EXIT_REACH = EXIT_REACH       # (this run's alone)
        # ---- THE BOARD PREPARED, on a copy (OUT/prepared.kicad_pcb), which is then the board the field is laid on
        with contextlib.redirect_stdout(io.StringIO()):
            pcb0 = parse_kicad_pcb(board)
        prep = os.path.join(out, 'prepared.kicad_pcb')
        shutil.copyfile(board, prep)
        fp_.copy_pro(board, prep)
        bus_ = {cap['st']['byname'][n][1].name for cap in caps.values() for n in cap['st']['launch']
                if n in cap['st']['byname']}
        # ---- THE BUSES' OWN COPPER OFF IT: every lane is laid whole, both its ends the search's. An escape of a bus net
        # that an earlier step (or a hand) laid was left where it stood and the field laid over it: on a bench whose
        # source array came fanned out, 957 violations on the field, and most of the bus put back. What the board
        # locks stays
        import make_bench as _mb
        with open(prep, encoding='utf-8') as fh_o_:
            txt_o, n_o = _mb.strip_unlocked(fh_o_.read(), pcb0, bus_)
        if n_o:
            with open(prep, 'w', encoding='utf-8') as fh_o_:
                fh_o_.write(txt_o)
            board = prep
            log(f'  the buses\' own copper off the board: {n_o} track(s) and via(s) an earlier step laid them, every lane '
                'laid whole')
        # ---- ...and THE BALLS JOINED BENEATH THEIR ARRAY (field_ties.lay_beneath): a net of an array's ball whose
        # every other pad stands under that array on the far face is routed whole there, before a ball is fanned
        # out -- its balls are then served, and every lane goes round its copper
        import field_ties as _ft
        arr_ = [sref] + sorted({cap['st']['dref'] for cap in caps.values()
                                if len(cap['st'].get('dests') or [cap['st']['dref']]) == 1
                                and cap['st']['dref'] in pcb0.footprints
                                and not em.row_part(pcb0.footprints[cap['st']['dref']])} - {sref})
        with awx_settings.given(genv):
            J_ = _ft.lay_beneath(prep, arr_, bus_, log)
        if J_ and J_['nets']:
            board = prep
        # ---- ...and THE PACKS' RAIL PADS TIED (field_ties.lay_rails): a pull's supply pad whose rail pours on an inner
        # layer alone given its via beside it now, on the board every bus's ends and lanes are read on, so they go
        # round it -- tied after the lanes it had no via place left
        # (...AND THE PADS A LAY BEFORE THIS ONE TAUGHT, TIES_FIRST: the poured nets' pads of the pockets its lanes
        # left with fewer ways out than pads, written by the step for the group it lays again -- route_bus.route_buses.
        # The run's own setting, read before a capture's are given)
        first_ = []
        if awx_settings.get('TIES_FIRST'):
            with open(awx_settings.get('TIES_FIRST'), encoding='utf-8') as fh_t_:
                first_ = list(json.load(fh_t_))
        # (...and THE BALLS THAT LAY'S LANES SHUT IN, let out on their own layer: a via of their own, OWN_VIA, read here for the same reason)
        own_ = []
        if awx_settings.get('OWN_VIA'):
            with open(awx_settings.get('OWN_VIA'), encoding='utf-8') as fh_t_:
                own_ = list(json.load(fh_t_))
        # (...and whether this process's libraries have one thread each, as the step starts it: its own setting too)
        one_ = awx_settings.get('VECLIB_MAXIMUM_THREADS') == '1'
        with awx_settings.given(genv):
            ends_ = {sref} | {d_ for cap in caps.values() for d_ in (cap['st'].get('dests') or [cap['st']['dref']])}

            def searched_(a_):
                """the ground of the lattices: a rail pad there is the search's own (rails_before)"""
                import lattice_array
                r_ = _rules.active()
                now_ = {'clearance': r_.clearance, 'via_size': r_.via_size, 'via_drill': r_.via_drill, 'track': r_.track, 'fan_track': r_.fan_track,
                        'hole_to_hole': r_.hole_to_hole or 0.0}
                return [lattice_array.sure_area(a_, e_, now_) for e_ in sorted(ends_) if e_ in a_.footprints]
            P_ = _ft.lay_rails(prep, ends_, bus_, log, first=first_, searched=searched_)
        if P_ and P_['tied']:
            board = prep
        # ---- THE ENDS (lattice_group.solve): on the board prepared above, every bus's ends and the field round them found by one search on the parts'
        # lattices -- OUT/shared_field.kicad_pcb, OUT/group.json (each bus's plan, its frame, its cuts) -- for the lay
        import ends_kernels
        import lane_ways
        import lattice_group as lg_
        log(f'group ends: {ends_kernels.SAYS}')
        # (what the board was made ready with goes: the search reads the captures and the board by itself, and each of its copies would have these as well, 130 MB of 1900 on a board of
        # 2,500 pads and seven buses)
        caps = first = pcb0 = txt_o = None
        # (a lane the field gives no end at these sizes is the escalation's where it has a rung below them --
        # --rungs-below: NO_ROOM -- else handed on, the field laid with the rest: lattice_group.handed_on)
        rc_ = lg_.solve(cap_dir, board, out, own=own_, copies=lg_.may_fork(one_), below=any(
            a.startswith('--rungs-below=') and a.split('=', 1)[1] for a in flags), after=next((a.split('=', 1)[1] for a in flags if a.startswith('--after=')), None))
        lane_ways.forget()
        log(f'group ends: {time.time() - t_all:.0f} s in all -> {os.path.join(out, "group.json")} (the lattice)')
        sys.exit(rc_)


if __name__ == '__main__':
    main()
