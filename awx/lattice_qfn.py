"""lattice_qfn.py -- A ROW PART'S LANES ON ITS LATTICE: the ends at a QFN source (lattice_array.QfnArray), every signal
pin's lane from its pad to the lattice's boundary, there in the order and on a layer from which it goes to its
destination without crossing another.

The array is prepared, served and gated as a ball array is (lattice_ends.prepare, serve, settle, audit), and each lane
is routed by lattice_ends.route under a price of its exit, as an array's lanes were laid one at a time before the one search: a source's
lanes, with two that a row part's destinations ask otherwise:

  THE RUN BEYOND THE BOUNDARY. A lane leaves the boundary at its exit s and runs round it to where it is headed, its
  target t (the ray from the part's middle to its destination), then out to the destination, a depth rho past the
  boundary. Two such runs on one layer CROSS (runs_cross) where they leave in one order and arrive in the other --
  read on the runs as they go round (lattice_group.sweep) -- unless the one that must pass the other's destination can
  pass beyond it (a nested run, its depth past the inner one's by a lane), or the one overtaken can pass beneath the
  other's destination (runs side by side, the front one's destination a lane deep at least). A destination right at
  the boundary is a point on it: two runs then cross exactly where their stretches interleave.
  THE ROOM IN FRONT. A run beyond the boundary goes along it in the depth in front of the face (lattice_ends.Rooms);
  where that depth holds fewer lanes than run along it there, the run costs what the same length inside the lattice
  costs (a step's price and the layer's dearness), not the alignment's.

The two buses (or more) are cut by DESTINATION ORDER: each a stretch of the targets round the boundary, the cuts where
the targets stand furthest apart.

THE PLAN'S PLACES (PLAN_TARGETS, off by default): a lane lattice_plan.plan keeps on the pads' layer or puts in a
layer's family is headed for its place in that layer's order round the boundary, and two such lanes of one layer cross
where their exits stand in the other order than their places.
PARTNERS: a part whose nets go to another row part with a lattice of its own keeps to its half of the room between the
two (QfnArray's partners), and takes where the other's lattice left a net for that lane's destination (`ends`). The
route after the lattices joins the two ends: awx/qfn_lattice.py lays the lattices in turn and writes the board.
STACKED TWINS: a part stacked on this one from the other side (lattice_array.stacked_twins) is no destination of its
lanes, and its room -- its pads and their starts -- takes no via of this part and no track off the pads' layer
(lattice_array.twin_area, QfnArray._keep_out): the lanes leave it on the pads' layer, a pair's legs in their pins'
order, the swap and the change of layer its destination asks left to the route (left_to_route). Where the two parts'
shared nets are JOINED in the body (lattice_array.twin_joins, laid by qfn_fanout's lattice method), the twin's lane of
a joined net is no lane here, and no lane runs through the body (twin_ban).
FACING PINS: a pin of another row part close by, its pad's outer end toward this lattice, not fanned yet (no copper of
its net on it) and of a net with another pad, keeps its EXIT -- a band straight out of its pad, kept from every via of
this lattice and its tracks on the pin's layer, in its half of the room in front (lattice_array.facing_exits) -- so its
lanes, laid later, leave on its layer and turn or drop a via there."""
import collections
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import lattice_group as LG  # noqa: E402
import lattice_plan as LP  # noqa: E402
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
import grid_router as _rt  # noqa: E402

TIE = 0.005             # (exits nearer than this round the boundary are one place: whole_frame.TIE_MM)
NEAR_EXITS = 16.0       # (group_ends.NEAR_EXITS: two buses' lanes meet on one layer with their exits this near)
NBUS = 2
# (A RUN THE ROOM IN FRONT CANNOT HOLD is an end the route after the lattice must repair: it costs what an end that
# must be repaired costs, lattice_ends.RIGID, and every mm of it what a mm inside the lattice costs)
ROOM_RIGID = 2.0
# (A CROSSING WITH NO ROOM FOR ITS CHANGE: two runs crossing beyond the boundary where one of the two lanes is too short
# for a change of layer there -- its destination nearer the boundary than lattice_ends.short_len -- cost FL.TIGHT more,
# as lattice_group prices a crossing of two short lanes. 0 off)
SHORT = 1
# (A FACE WITH LESS ROOM THAN ITS FAN: where some lane's straight run out of its pad meets other copper -- a decap, a
# destination -- nearer than the fan's depth (lattice_array.fan_depth), that face's lanes get a PLAN: each its via site,
# or its way straight out where it keeps its layer and nothing stands in front of it, the sites in the room the board
# leaves, the lanes in their pins' order, no two too near (plan_face) -- and the plan HELD: no other net's via a via and
# a clearance off a planned site, no other lane's track a via's bar off it. A face with room keeps the pattern a price
# alone. 0 off)
SHORT_FACE_PLAN = 1
# (A PIN'S FAN SITE KEPT WHILE ITS LANE IS UNLAID: the via site the fan's pattern -- or a face's plan -- gives a lane
# that will dive is kept from every other way's track on the layers beneath the pads' while that lane has no way yet: a
# track a via's bar off it, and the via sites a via and a clearance off it. A lane laid first along the pins' tips on
# another layer took the dive site of every pin it passed; on the pads' layer the lanes beside it pass between the
# sites, so there they stay open. 0 off)
HOLD_UNLAID_SITES = 1
# (A RAIL'S WAY TO ITS CAP: a supply net with no pour has nothing for a via to drop to -- its pins are no supply balls of
# the plan; each run of them side by side along a face gets a way of its own out of the lattice, from the pin of the run
# nearest the net's pad on another part, toward that pad, laid before the lanes as another net's way is. 0 off: a via
# each, dropping to no plane)
RAIL_WAYS = 1
# (A DECAP'S VIA ROOM: each pad of a poured net on another part inside the lattice -- a decoupling cap's -- keeps the
# nearest via site its net may take, and the way from the pad to it, from every lane, so the route after can drop the
# pad's via there. 0 off)
CAP_ROOM = 0
# (THE BOUNDARY GROWN TOWARD THE DESTINATIONS: a side a lane's pitch further out for each lane bound for it from
# another face, where the board leaves the room -- lattice_array.QfnArray's dests. 0 off)
GROW_TOWARD = 1
# (THE PLAN'S PLACES AS THE SEARCH'S TARGETS: the plan made (lattice_plan.plan: the lanes kept on the pads' layer, and
# on each layer beneath it a FAMILY, the largest set of the lanes left whose targets stand in their pins' order), and
# the lanes laid by the search over exits as before -- but each lane the plan gives a layer it reaches with one via at
# most (a lane kept on the pads' layer, a lane of a layer's family given a track) is headed for its PLACE in that
# layer's order round the boundary, on that layer, in place of the ray to its destination and its destination's layer;
# and the lanes kept on the pads' layer by order alone are the plan's. A lane the plan leaves out of every layer's order
# keeps the ray. Where two lanes stand at places of one layer, what counts between them is THE ORDER ALONE: they cross
# where their exits stand in the other order than their places; every other run beyond the boundary (a free lane's
# against any, a planned lane's off its layer, the room in front) is read on the rays to the destinations, as the
# lanes go on from the boundary -- the place draws the exit alone. 0 off)
PLAN_TARGETS = 0
# (DIFF PAIRS LAID TOGETHER: a differential pair of the board's (pairs.on_board) whose two pins stand
# side by side on one face is ONE unit: its two lanes laid together -- the first as a lane is, the second kept within the
# pair's pitch of it (its TUBE: lay_pair), its via beside the first's where the two keep their order -- out on one
# layer, side by side at the boundary, no other lane's exit between them, with the hand its legs arrive at their
# destination with (hand(): two tracks side by side keep it end to end, so a pair whose pins stand the other way
# round crosses inside the lattice), and on its destination's layer where its destination is two bare pads on one
# (pair_dest_layer). A pair that keeps its order has its first leg kept off its mate's front (front), so the second
# is never boxed in behind the first. Every lane's exit is priced so (make_exit: PAIR_X); the state's worth counts a
# pair not so as what must not be, after a lane with no way, a pair with a leg not out the worst (est); a pair laid
# together is moved by no other lane. A pair whose pins do not stand side by side, or that cannot be laid so, is
# reported with why. Its width and gap: the step's track and clearance, or a rule's (pair_geometry). The pair so laid
# is the PLAN; its copper is drawn by qfn_lattice.leave_pairs_to_route: each leg's stub alone, the route after
# coupling the pair from there -- but for a pair dived with its vias side by side, its legs not crossing, kept as laid.
# 0 off)
PAIRS = 1
# (A PAIR WHOSE DESTINATION STANDS IN FRONT ON THE PADS' LAYER -- dest_in_front: its legs held on the pads' layer (hold),
# and never kept as laid dived by vias (qfn_lattice.kept_as_laid): a dive put two vias between the pair and a
# destination the route reaches with none, and the route after laid its launch against them. A pair whose legs must
# cross (its pins stand the other way round from its destination) is not held: its crossing stays the lattice's. 0 off)
PAIR_FRONT_FLAT = 1
PAIR_X = 50.0           # (a pair out on two layers, apart, another lane between, in the other order: in a lane's exit's
#                         price, as lattice_ends prices a pair's tips apart; in the state's worth, what must not be)
PAIR_ROOM = 5.0         # (a pair's first leg's exit with no free point beside it, on the side its mate must stand)
PAIR_APART = 2.0        # (a pair as a pair at the boundary, its legs laid apart inside: in vias, est)
# (A PIN SERVED ON ITS OWN LAYER: a lane kept on the pads' layer by order (a keeper) whose net's other pads all stand
# in front of its face, on the pads' layer -- the nearest within the face's fan depth, every one nearer its pad than a
# change of layer needs room (front_local_pins) -- a local decoupling net, a series part right in front -- takes no via
# and no lane: it is drawn its straight start alone, out of its pad on the pads' layer (flat_stub), and its FRONT -- the
# way straight on from it to the boundary -- is kept from every other way's track on the pads' layer and from every
# other net's via, so the route after joins it to the pads in front on its own layer. A via there only took the room in
# front a pin beside it needed for its own via, and the route after came back up to the pads' layer. So is every pin
# whose net a rule of the board allows no via, wherever its other pads stand: it has the pads' layer alone. 0 off)
FRONT_FLAT = 1
# (A GROUND'S WAY WITH NO VIA STOPS AT ITS PAD: a rail's way out (RAIL_WAYS) of a GROUND (list_nets.board_grounds) is
# drawn only where it takes a via -- in the fan, onto a layer beneath the pads' -- or where it ends at a pad of its net
# (within a track and a clearance of it: the cap it was headed for, joined by the route in one step). Laid on the pads'
# layer alone and ending short of its net's pads it is planned as before (the lanes laid round it) but not drawn
# (rail_stops, qfn_lattice.draw): the ground is poured, if not before the fanout then after it, and the pins left bare
# come down to that; drawn, the way ran out into the room in front with nothing to drop to and parked there, among the
# parts in front, where another net had to launch. Any other net's way is drawn as far as it goes: a net the board pours
# has none here (read_rail_runs), so nothing but a track will join the pins it left bare. Only on a board with a copper
# layer between its outer two: on a board of two the pins left bare have no inner plane to come to, and the way to the
# cap on the pads' layer is the route's own (the stub fanout lays such a board under --method auto). 0 off)
RAIL_VIA = 1
STARTS = ('by name', 'round the part', 'round the part, the other way', 'by target', 'crossers first')
#: PROGRESS (QfnLanes' `progress`): the shares of a lattice's work its preparation and its last pair fix take; each start
#: of solve an equal share of the rest -- and within a start, the share its first laying, its passes and its repairs take
PROG_PREP, PROG_PAIRS = 0.1, 0.05
PROG_LAY = (0.4, 0.8, 0.9)


def runs_cross(P, sa, da, ra, sb, db, rb, lane):
    """two runs beyond the boundary (P mm round it) on one layer -- each from its exit s, d mm round (signed), to a
    destination rho past the boundary -- CROSS: of each of the runs a (the rows) and each of the runs b, arrays (lane_runs.rs). They leave in one order and arrive in the other
    (o: read on the runs unrolled), or their stretches interleave (i):
      o and i -- one runs back past the other's exit: they cross;
      o alone -- one stretch inside the other (nested): the outer passes beyond the inner's destination where its own
                 is a lane deeper, else they cross;
      i alone -- side by side, one overtaking: the overtaken passes beneath the front one's destination where that is
                 a lane deep, else they cross"""
    return _rt.runs_cross(P, *(np.asarray(v, float) for v in (sa, da, ra, sb, db, rb)), lane, TIE)


def interleaved(P, sa, da, sb, db):
    """the design's test alone: the two stretches' ends alternate round the boundary (for the report)"""
    sa, da, sb, db = (np.asarray(v, float) for v in (sa, da, sb, db))
    la, lb = np.mod(np.minimum(sa, sa + da), P), np.mod(np.minimum(sb, sb + db), P)
    na, nb = np.abs(da), np.abs(db)

    def inside(x, lo, ln):
        u = np.mod(x - lo, P)
        return (u > TIE) & (u < ln - TIE)
    return (inside(lb, la, na) ^ inside(np.mod(lb + nb, P), la, na)) | (inside(la, lb, nb) ^ inside(np.mod(la + na, P), lb, nb))


def front_local_pins(pcb, ref, geo, pad_layer, rules, pins):
    """FRONT_FLAT: the pins of `pins` (pad numbers of row part `ref`, geometry `geo`) whose net's every pad on another
    part stands in front of the pin's face -- its pad's near side past the face's pads' outer ends -- with copper on
    `pad_layer`, nearer the pin's pad than a change of layer needs room (lattice_ends.short_len at `rules`), the nearest
    of them in the room the face's fan of vias would take (its near side within the fan's depth past the pads' outer
    ends: lattice_array.fan_depth at `rules`)"""
    out = set()
    lim = FL.short_len(rules)
    fan = {f: RE.fan_depth(len(ps), geo['pitch'][1] if f in 'WE' else geo['pitch'][0], rules)[0]
           for f, ps in geo['faces'].items()}
    cx, cy = geo['c']
    for f, ps in geo['faces'].items():
        a, c = RE._NRM[f]
        r0 = geo['r0'][f]
        for p in ps:
            if p.pad_number not in pins or not p.net_id or p.net_id not in pcb.nets:
                continue
            oth = [q for q in pcb.nets[p.net_id].pads if q.component_ref != ref]
            ok = bool(oth)
            nearest = 9e9
            for q in oth:
                if q.pad_type == 'np_thru_hole' or not (pad_layer in q.layers or '*.Cu' in q.layers):
                    ok = False
                    break
                # (its near side's depth past the face's outer ends: a, c the face's outward way)
                near = (q.global_x - cx) * a + (q.global_y - cy) * c - (abs(a) * q.size_x + abs(c) * q.size_y) / 2
                gx = max(abs(q.global_x - p.global_x) - (q.size_x + p.size_x) / 2, 0.0)
                gy = max(abs(q.global_y - p.global_y) - (q.size_y + p.size_y) / 2, 0.0)
                if near < r0 - 1e-6 or math.hypot(gx, gy) >= lim:
                    ok = False
                    break
                nearest = min(nearest, near - r0)
            if ok and nearest <= fan[f] + 1e-6:
                out.add(p.pad_number)
    return out


def split_buses(tgt, P, nbus=NBUS):
    """the lanes cut into `nbus` buses of (nearly) one size, each a stretch of the targets round the boundary, the cuts
    where the targets stand furthest apart: {lane: bus index}"""
    ks = sorted(tgt, key=lambda k: (tgt[k], k))
    n = len(ks)
    if n == 0 or nbus <= 1:
        return {k: 0 for k in ks}
    best = None
    for r in range(n):
        rot = ks[r:] + ks[:r]
        cuts = [round(b * n / nbus) for b in range(nbus)]
        gap = sum((tgt[rot[c]] - tgt[rot[c - 1]]) % P for c in cuts)
        if best is None or gap > best[0] + 1e-9:
            best = (gap, rot, cuts)
    _g, rot, cuts = best
    out = {}
    for b in range(nbus):
        lo, hi = cuts[b], cuts[b + 1] if b + 1 < nbus else n
        for k in rot[lo:hi]:
            out[k] = b
    return out


def lis_cyclic(seq, P):
    """the largest subset of `seq` (places round a ring of length P, in the pins' order round the part) in that same
    order round the ring: their indices"""
    import bisect
    n = len(seq)
    best = []
    for k in range(n):
        rot = [((seq[(k + t) % n] - seq[k]) % P, (k + t) % n) for t in range(n)]
        tails, tidx, par = [], [], {}
        for v, ix in rot:
            pos = bisect.bisect_left(tails, v)
            par[ix] = tidx[pos - 1] if pos else None
            if pos == len(tails):
                tails.append(v)
                tidx.append(ix)
            else:
                tails[pos] = v
                tidx[pos] = ix
        out, cur = [], tidx[-1] if tidx else None
        while cur is not None:
            out.append(cur)
            cur = par[cur]
        if len(out) > len(best):
            best = out[::-1]
    return best


class End:
    """where another part's lattice left a net: a point of that lattice's boundary and the layer the net stands on
    there -- a lane's destination in place of the net's pad on that part (read as a pad of no size on one layer) --
    and the face of that boundary it stands on, where given"""
    drill, size_x, size_y = 0, 0.0, 0.0

    def __init__(self, ref, x, y, layer, face=None):
        self.component_ref, self.global_x, self.global_y, self.layers, self.face = ref, x, y, [layer], face


def _seg_box_dist(s0, s1, p):
    """how far segment s0-s1 stands from pad p's copper box (its size square to the board: 0 where they meet)"""
    hx, hy = p.size_x / 2, p.size_y / 2
    x0, y0, x1, y1 = p.global_x - hx, p.global_y - hy, p.global_x + hx, p.global_y + hy

    def pt_box(q):
        return math.hypot(max(x0 - q[0], 0.0, q[0] - x1), max(y0 - q[1], 0.0, q[1] - y1))

    def pt_seg(q):
        vx, vy = s1[0] - s0[0], s1[1] - s0[1]
        L2 = vx * vx + vy * vy
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((q[0] - s0[0]) * vx + (q[1] - s0[1]) * vy) / L2))
        return math.hypot(q[0] - s0[0] - t * vx, q[1] - s0[1] - t * vy)
    # (the segment crosses the box: sampled along it at a tenth of the box's smaller side)
    n = max(2, int(math.hypot(s1[0] - s0[0], s1[1] - s0[1]) / max(1e-3, min(hx, hy) / 5)) + 1)
    if any(pt_box((s0[0] + (s1[0] - s0[0]) * i / n, s0[1] + (s1[1] - s0[1]) * i / n)) == 0.0 for i in range(n + 1)):
        return 0.0
    return min([pt_box(s0), pt_box(s1)] + [pt_seg(c) for c in ((x0, y0), (x0, y1), (x1, y0), (x1, y1))])


def hand(d, p, n):
    """the side of the way d a pair's P stands on beside its N (points p, n): +1 / -1 (lattice_ends.hand_sign's), 0
    where neither. Two tracks laid side by side keep it all along: a pair's legs leave the lattice with the hand they
    arrive at their destination with, or cross"""
    c = d[0] * (p[1] - n[1]) - d[1] * (p[0] - n[0])
    return 0 if abs(c) < 1e-6 else (1 if c > 0 else -1)


class QfnLanes:
    """the lanes of QFN `ref` on board `pcb` (parsed), prepared: its lattice (lattice_array.QfnArray), each
    signal pin's lane to its destination (the nearest pad of its net on another part), the buses, the prices.
    `partners`: the other parts with a lattice of their own -- this one's boundary keeps to its half of the room
    between the two. `ends` {net name: (part, x, y, layer)}: where a partner's lattice left a net, that lane's
    destination here: its place round the boundary and its layer are read off the partner's exit, not off the pad.
    `only` (pad numbers): those pins' lanes alone, on a board that carries the part's other copper already -- an earlier
    lattice of the part laid it (QfnArray's HELD, inside that lattice's `box`, its tracks `held_tracks`): no rail's way,
    no supply pin served"""

    def __init__(self, pcb, ref, layers, rules, nbus=NBUS, log=print, partners=None, ends=None, cross=None, only=None,
                 box=None, held_tracks=(), progress=None):
        self.pcb, self.ref, self.layers, self.rules, self.log = pcb, ref, list(layers), rules, log
        # (PROGRESS: progress(fraction of this lattice's work, stage, detail) or None -- _tick)
        self.progress, self._share, self._stage = progress, (0.0, PROG_PREP), ''
        self._tick(0.0, 'preparing the lattice')
        self.cross_asked = dict(cross or {})
        t0 = time.time()
        geo = RE.qfn_geometry(pcb.footprints[ref])
        if geo is None:
            raise ValueError(f'{ref} is not a row part: pins in rows on two faces or more')
        # (each pin's destination, the nearest pad of its net on another part: the boundary grows toward them)
        dests = {}
        for p in pcb.footprints[ref].pads:
            oth = RE.lane_dest_pads(pcb, ref, p.net_id)
            if p.net_id and oth:
                q = min(oth, key=lambda q: (math.hypot(q.global_x - p.global_x, q.global_y - p.global_y), q.component_ref))
                dests[p.pad_number] = (q.global_x, q.global_y)
                e_ = (ends or {}).get(p.net_name or str(p.net_id))
                if e_ is not None:
                    dests[p.pad_number] = (e_[1], e_[2])
        R = RE.QfnArray(pcb, ref, self.layers, rules, (0.0, 0.0), geo=geo, dests=dests if GROW_TOWARD else None, partners=partners,
                        lanes=None if only is None else set(only), held=only is not None, box=box, held_tracks=held_tracks,
                        progress=None if progress is None else (lambda at, what: self._tick(at, 'preparing the lattice: ' + what)))
        self.R = R
        self._tick(0.6, 'preparing the lattice: the lanes and their destinations')
        # ---- the lanes: each signal pin with a pad of its net on another part
        self.pad, self.dest, self.nid = {}, {}, {}
        for p in R.pads:
            if p.pad_number not in R.lane_pins or not p.net_id:
                continue
            oth = RE.lane_dest_pads(pcb, ref, p.net_id)
            if not oth:
                continue
            k = p.net_name or str(p.net_id)
            self.pad[k], self.nid[k] = p, p.net_id
            self.dest[k] = min(oth, key=lambda q: (math.hypot(q.global_x - p.global_x, q.global_y - p.global_y), q.component_ref))
            if ends and k in ends:
                self.dest[k] = End(*ends[k])
        self.lanes = sorted(self.pad)
        # (each lane's DESTINATION LAYER: its destination's one copper layer, where its destination is a bare pad of a part
        # with no lattice of its own -- the layer the route after reaches the pad on with no via in it; a partner's
        # pads and the ends its lattice left are the partner's to decide)
        self.pad_dest = {}
        for k in self.lanes:
            q = self.dest[k]
            if isinstance(q, End) or q.drill or q.component_ref in (partners or ()):
                continue
            ls = [l_ for l_ in q.layers if l_ in self.layers]
            if len(ls) == 1:
                self.pad_dest[k] = ls[0]
        # ---- PAIRS: the board's diff pairs whose two pins stand side by side here, each one unit -- of the plan too
        self.pairs, self.mate, self.pair_why, self.pair_geo, self.pair_sg, self.pair_swap = [], {}, {}, {}, {}, {}
        self.together, self.tube_for, self.only, self.pair_first, self.pair_note, self._geo = set(), {}, {}, {}, {}, {}
        self.pin_hand, self.unpin = {}, False
        # (THE LANES A RULE OF THE BOARD ALLOWS NO VIA, net_keepouts.via_ban_rule: pins served on the pads' layer, FRONT_FLAT's)
        from net_keepouts import via_ban_rule
        self.no_via = {k for k in self.lanes if via_ban_rule(pcb, self.nid[k])}
        self.pair_apart = {}                        # (a pair of two lanes here whose pins do not stand side by side)
        self.left_to_route = {}                     # (a pair in a stacked twin's room: what its legs leave to the route)
        self.hold = {}                              # (...and the layer its legs leave on, the pads')
        self.front_flat = set()                     # (a pair whose destination stands in front on the pads' layer)
        self.front_for, self._front = {}, {}         # (lay_pair: a first leg -> its mate, kept off the mate's front)
        if PAIRS:
            self.read_pairs(pcb, rules)
        self.hplan = LP.plan(pcb, ref, self.layers, rules, pairs=[(pn, nn, self.pair_sg[(pn, nn)]) for pn, nn in self.pairs]) \
            if PLAN_TARGETS else None
        plane_nets = {z.net_id for z in (pcb.zones or []) if z.net_id}
        # (the lanes that keep their layer by order alone, read before the array is prepared: their targets)
        s_of0, toward0, P0 = LG.ring(R)
        rnd = sorted(self.lanes, key=lambda k: math.atan2(self.pad[k].global_y - R.c[1], self.pad[k].global_x - R.c[0]))
        self.round_ = rnd
        t0_ = [toward0((self.dest[k].global_x, self.dest[k].global_y)) for k in rnd]
        self.keepers = {rnd[i_] for i_ in lis_cyclic(t0_, P0)}
        if self.hplan is not None:
            # (the plan's own: the lanes it keeps on the pads' layer)
            self.keepers = {k for k in self.lanes if self.hplan['lanes'].get(k, {}).get('way') == 'straight'}
        # (FRONT_FLAT: the pins served on the pads' layer alone -- no lane of the plan's: a lane kept on the pads' layer
        # by order (a keeper) whose net's other pads all stand right in front (a pair's legs are the pair's) -- each
        # its front kept: on the pads' layer the points a track and a clearance (less a step) off the way
        # straight on out of its ball to the boundary, from every other way's track; the via sites a via's bar off it
        # from every other net's via)
        self.flat, self.flat_front, self.flat_vban = [], set(), {}
        if FRONT_FLAT:
            fl_ = front_local_pins(pcb, ref, geo, R.pad_layer, rules, {self.pad[k].pad_number for k in self.lanes})
            self.flat = sorted(k for k in self.lanes if self.pad[k].pad_number in R.ball and k not in self.mate
                               and (k in self.no_via or self.pad[k].pad_number in fl_ and k in self.keepers
                                    and not isinstance(self.dest[k], End)
                                    and self.dest[k].component_ref not in (partners or ())))
            self.lanes = [k for k in self.lanes if k not in self.flat]
            self.round_ = [k for k in self.round_ if k not in self.flat]
            self.keepers -= set(self.flat)
            w_f = max(rules['fan_track'], rules['track'])
            tt_f = w_f + rules['clearance']
            vneed_f = rules['via_size'] / 2 + rules['clearance'] + w_f / 2
            corr_all = set().union(*R.corridor.values()) if R.corridor else set()
            for k in self.flat:
                pn_ = self.pad[k].pad_number
                d_ = RE._NRM[R.pin_face[pn_]]
                pts_, q_ = [], R.ball[pn_]
                while 0 <= q_[0] < R.ni and 0 <= q_[1] < R.nj:
                    pts_.append(q_)
                    q_ = (q_[0] + d_[0], q_[1] + d_[1])
                self.flat_front |= self.near_pts(pts_, tt_f - max(R.sx, R.sy)) - corr_all - {R.ball[pn_]}
                for q_ in self.near_pts(pts_, vneed_f):
                    if not (q_[0] % R.m or q_[1] % R.m):
                        self.flat_vban.setdefault(q_, set()).add(self.nid[k])
            self.flat_front -= {R.ball[self.pad[k].pad_number] for k in self.lanes}
        self.held, self.face_plan, self.held_way, self.plan_why = {}, {}, {}, {}
        self._tick(0.7, 'preparing the lattice: the faces and the rails')
        if SHORT_FACE_PLAN:
            self.plan_short_faces(pcb, rules)
        bus_pads = {(ref, self.pad[k].pad_number) for k in list(self.lanes) + list(self.flat)}
        # (RAIL_WAYS: a rail's pins -- a supply net with no pour -- are no supply balls of the plan: no via site kept for
        # them, no via to no plane; each run of them side by side gets a way of its own out, from the pin of the run
        # nearest the net's pad elsewhere, the way another net's ball gets out of a ball array)
        self.rail_runs = self.read_rail_runs(pcb, plane_nets) if RAIL_WAYS and only is None else {}
        rail_pads = {(ref, pn_) for _n, p_, _q in self.rail_runs.values() for pn_ in self._run_pins[p_.pad_number]}
        FL.prepare(R, pcb, self.layers, rules, bus_pads | rail_pads, plane_nets, 1.0)
        # (A POURED PIN THE BARE LATTICE GIVES NO VIA PLACE gets no lane of its own out to the boundary
        # (QfnArray.cut_out_poured): the cut-out lattice_ends.prepare gave it is taken back, the pin left to the route,
        # unserved -- as a pin on the part's edge its pad is open to the route from outside the part, and the lane
        # ended dead at the boundary with no via, among the parts in front)
        if not getattr(R, 'cut_out_poured', True):
            for key_ in [k_ for k_ in (getattr(R, 'cutout', None) or {}) if R.others.get(k_, (None,))[0] in plane_nets]:
                R.others.pop(key_, None)
                R.cutout.pop(key_, None)
        self._tick(0.85, 'preparing the lattice: the boundary and the targets')
        R.s_of, R.toward, R.P = LG.ring(R)
        R.s = {n: R.s_of(R.xy(n)) for i in range(R.ni) for j in range(R.nj) for n in [(i, j)] if R.edge(n)}
        R.face_of = {n: R.face(n) for n in R.s}
        cu_ = list(pcb.board_info.copper_layers)
        zl = {z.layer for z in (pcb.zones or []) if z.layer not in (cu_[0], cu_[-1])}
        # (the far side's pours count too: a layer with a pour is dearer, whichever it is -- read off the zones)
        zl |= {z.layer for z in (pcb.zones or []) if z.layer != R.pad_layer}
        R.inner = [l_ for l_ in self.layers if l_ != R.pad_layer and l_ not in zl] or [l_ for l_ in self.layers if l_ != R.pad_layer]
        R.dear = {}
        if FL.PLANE:
            pour_ = [l_ for l_ in self.layers if l_ != R.pad_layer and l_ not in R.inner]
            R.inner = R.inner + pour_
            R.dear = {l_: FL.PLANE for l_ in pour_}
        self.edge_pts = list(R.s)
        R.at = {n: i_ for i_, n in enumerate(self.edge_pts)}
        self.edge_ix = np.array([i_ * R.nj + j_ for i_, j_ in self.edge_pts], dtype=np.int64)
        R.s_row = np.array([R.s[n] for n in self.edge_pts])
        self.lays = [R.pad_layer] + list(R.inner)
        self.lay_ix = {L: i_ for i_, L in enumerate(self.lays)}
        # ---- targets, the layer each lane arrives on, how deep past the boundary its destination stands
        bx0, by0 = R.xy((0, 0))
        bx1, by1 = R.xy((R.ni - 1, R.nj - 1))
        self.tgt, self.want, self.rho = {}, {}, {}
        for k in self.lanes:
            q = self.dest[k]
            self.tgt[k] = R.toward((q.global_x, q.global_y))
            self.want[k] = None if q.drill else next((l_ for l_ in q.layers if l_ in self.layers), None)
            dx = max(bx0 - (q.global_x + q.size_x / 2), (q.global_x - q.size_x / 2) - bx1, 0.0)
            dy = max(by0 - (q.global_y + q.size_y / 2), (q.global_y - q.size_y / 2) - by1, 0.0)
            self.rho[k] = max(dx, dy)
        # (the buses are the destinations': cut by the rays to them, whatever the lanes are headed for)
        self.bus = split_buses(self.tgt, R.P, nbus)
        self.tgt_ray, self.want_ray, self.place = dict(self.tgt), dict(self.want), {}
        self.lane_w = rules['track'] + rules['clearance']
        if self.hplan is not None:
            self.plan_targets()
        self.far = {k: (self.tgt[k] + R.P / 2) % R.P for k in self.lanes}
        # (each bus's CUT: the place round the boundary facing away from the middle of its targets' stretch -- its
        # lanes' runs go round the way that does not pass it, lattice_group.sweep)
        self.cut = self.cuts(self.tgt)
        self.cut_ray = self.cuts(self.tgt_ray)
        # (what the runs beyond the boundary are read on: the lanes' targets, or the rays where lanes are headed for places)
        self.run_tgt, self.run_cut = (self.tgt_ray, self.cut_ray) if self.place else (self.tgt, self.cut)
        self.lane_w = rules['track'] + rules['clearance']
        self.short = {k: bool(SHORT) and self.rho[k] < FL.short_len(rules) for k in self.lanes}
        # ---- the room in front of each face, a layer (lattice_ends.Rooms): the lanes it holds
        self.RM = FL.Rooms(pcb, rules, {ref})
        order_ = np.argsort(R.s_row, kind='stable')
        self.s_sorted = R.s_row[order_]
        self.cap_sorted = {L: np.array([self.RM.cap(R, R.face_of[n], L) for n in self.edge_pts], float)[order_] for L in self.lays}
        # (a lane's own corridor is its alone: every other lane is kept off it)
        # (...a pin served on the pads' layer's too: FRONT_FLAT)
        self.corr = {k: set(R.corridor.get(self.pad[k].pad_number, ())) for k in list(self.lanes) + list(self.flat)}
        allc = set().union(*self.corr.values()) if self.corr else set()
        # (...and the straight start of each, to the fan's first row: every other lane's track and every other net's
        # via kept off it)
        w = max(rules['fan_track'], rules['track'])
        tt = w + rules['clearance']
        self.keep_t = {}
        for k in list(self.lanes) + list(self.flat):
            seg = R.keep_seg.get(self.pad[k].pad_number)
            kt = set()
            if seg is not None:
                (q0, q1), b = seg, R.ball[self.pad[k].pad_number]
                span = int(math.ceil((math.hypot(q1[0] - q0[0], q1[1] - q0[1]) + tt) / min(R.sx, R.sy))) + 2
                for i_ in range(b[0] - span, b[0] + span + 1):
                    for j_ in range(b[1] - span, b[1] + span + 1):
                        if 0 <= i_ < R.ni and 0 <= j_ < R.nj and FL.seg_dist(R.xy((i_, j_)), q0, q1) < tt - 1e-9:
                            kt.add((i_, j_))
            self.keep_t[k] = kt
        # (...and every held way of a planned face, a track and a clearance off it -- less a lattice step: the way is
        # laid in steps along a row or a column, a step off the line the plan drew; the compiled route's own tables
        # keep two lanes' tracks apart)
        for k, pts in self.held_way.items():
            self.keep_t[k] = self.keep_t[k] | self.near_pts(pts, tt - max(R.sx, R.sy))
        # (...and every held site of a planned face: its via's room, a lane's track off it)
        vneed_ = rules['via_size'] / 2 + rules['clearance'] + w / 2
        for k, s_ in self.held.items():
            self.keep_t[k] = self.keep_t[k] | self.near_pts([s_], vneed_)
        allk = set().union(*self.keep_t.values()) if self.keep_t else set()
        self.forbid0 = {k: (allc - self.corr[k]) | (allk - self.keep_t[k]) for k in self.lanes}
        # (STACKED TWINS JOINED IN THE BODY: the twins' body is the joins' alone -- no lane of this part through it, on
        # any layer: lattice_array.twin_join_bodies)
        self.twin_ban = set()
        if RE.TWIN_JOINS:
            X_, Y_ = np.asarray(R.X, float), np.asarray(R.Y, float)
            for bx0_, by0_, bx1_, by1_ in RE.twin_join_bodies(pcb, ref):
                ii_ = np.nonzero((X_ > bx0_ + 1e-9) & (X_ < bx1_ - 1e-9))[0]
                jj_ = np.nonzero((Y_ > by0_ + 1e-9) & (Y_ < by1_ - 1e-9))[0]
                self.twin_ban |= {(int(i_), int(j_)) for i_ in ii_ for j_ in jj_}
            if self.twin_ban:
                for k in self.lanes:
                    self.forbid0[k] |= self.twin_ban - self.corr[k]
        # (each lane's fan site -- its held site where its face is planned, else the pattern's -- and the points a
        # track or a via of another lane would take it from: HOLD_UNLAID_SITES)
        self.fan_site, self.site_zone = {}, {}
        vv_ = R.vv
        for k in self.lanes:
            s_ = self.held.get(k) or R._pat.get(R.ball[self.pad[k].pad_number])
            if s_ is None:
                continue
            self.fan_site[k] = s_
            z_ = self.near_pts([s_], vneed_)
            # (...and the via sites within a via and a clearance of it: no other lane's via there)
            z_ |= {q for q in self.near_pts([s_], vv_) if not (q[0] % R.m or q[1] % R.m)}
            self.site_zone[k] = z_ - self.corr[k]
        # (A PLANNED LANE FOLLOWS ITS PLAN: within its face's planned ways it keeps to its own -- every other lane's
        # way, a via's bar wide, kept from it -- and its via stands on its held site there, on no other)
        self.via_ban = {}
        if self.held_way:
            zone = {}
            for k, pts in self.held_way.items():
                zone[k] = self.near_pts(pts, vneed_)
            for k, pts in self.held_way.items():
                own_ = self.near_pts(pts, tt - max(R.sx, R.sy)) | {R.ball[self.pad[k].pad_number]}
                others_ = set().union(*(z for j, z in zone.items() if j != k)) if len(zone) > 1 else set()
                self.forbid0[k] |= others_ - own_ - self.corr[k]
                if k in self.held:
                    self.via_ban[self.nid[k]] = (zone[k] | others_) - {self.held[k]}
            base_valid_ = R.valid
            ban_ = self.via_ban

            def valid(s_, net, base_valid_=base_valid_, ban_=ban_):
                b = ban_.get(net)
                return base_valid_(s_, net) and (b is None or s_ not in b)
            R.valid = valid
        if self.flat_vban:
            # (FRONT_FLAT: no other net's via in a pin's front -- the pins served on the pads' layer)
            base_valid_f, fv_ = R.valid, self.flat_vban

            def valid_f(s_, net, base_valid_f=base_valid_f, fv_=fv_):
                b = fv_.get(s_)
                return base_valid_f(s_, net) and (b is None or b == {net})
            R.valid = valid_f
        self.flat_idx = np.array(sorted(q[0] * R.nj + q[1] for q in self.flat_front), dtype=np.int64) if self.flat_front else None
        self.forbid_all = allc | allk
        self.cap_sites = {}
        if CAP_ROOM:
            keep_, self.cap_sites = self.cap_rooms(pcb, plane_nets, rules, vneed_, tt)
            for k in self.lanes:
                self.forbid0[k] = self.forbid0[k] | (keep_ - self.corr[k])
            self.forbid_all = self.forbid_all | keep_
        # (the lanes kept on the pads' layer by order alone: the most whose targets stand in the pins' order)
        # ---- RAIL_WAYS: each run of a rail's pins side by side, one way out, toward its nearest other pad
        self.rail_tgt = {}
        # (RAIL_VIA: the grounds -- on a board with a copper layer between its outer two)
        self.grounds = set()
        self.rail_via = bool(RAIL_VIA) and len(pcb.board_info.copper_layers or ()) >= 3
        if self.rail_via and self.rail_runs:
            from list_nets import board_grounds
            named = board_grounds(pcb)
            self.grounds = {i_ for i_, n_ in pcb.nets.items() if n_.name in named}
        for key, (net_, p_, q_) in self.rail_runs.items():
            R.others[key] = (net_, [p_])
            self.rail_tgt[key] = R.toward((q_.global_x, q_.global_y))
        self.t_prep = time.time() - t0
        self.step_mm = R.step / min(R.sx, R.sy)            # (a lattice step's price, a mm)
        self.name = {k: 'L:' + k for k in self.lanes}
        self.key_of = {v: k for k, v in self.name.items()}
        self.EXIT_MEMO, self._straight, self._against = {}, {}, {}      # (make_exit's, `against`'s)
        self._routed, self._canon, self._ways = {}, {}, {}           # (route_k's answers, by the state and the asking)
        self._held, self._opened, self._forbid = {}, {}, {}             # (held_by's, by the sites kept and the way; _open_to's; forbid_of's)

    def rail_stops(self, key):
        """RAIL_VIA: whether rail way `key` (laid) is not drawn -- a ground's way with no via whose end stands farther than
        a track and a clearance from every pad of its net on another part, on a board with inner copper"""
        R = self.R
        r = R.routes.get(key)
        if not self.rail_via or key not in self.rail_tgt or r is None or r['via'] is not None:
            return False
        net = R.others[key][0]
        if net not in self.grounds:
            return False
        x_, y_ = R.xy(r['pts'][-1][1])
        reach = self.rules['track'] + self.rules['clearance']
        for q in RE.lane_dest_pads(self.pcb, self.ref, net):
            if R.pad_layer not in q.layers and '*.Cu' not in q.layers:
                continue
            if math.hypot(max(abs(x_ - q.global_x) - q.size_x / 2, 0.0), max(abs(y_ - q.global_y) - q.size_y / 2, 0.0)) < reach - 1e-9:
                return False
        return True

    def flat_stub(self, k):
        """FRONT_FLAT: pin k's copper, [(a, b)...] on the pads' layer -- out of its pad to its ball, then straight on as far
        as its start runs (QfnArray's keep_seg) over points the board leaves a track room (its corridor's, or free)"""
        R = self.R
        pad_ = self.pad[k]
        pn_ = pad_.pad_number
        out = []
        st = R.pad_stub(pad_)
        if st is not None and math.hypot(st[1][0] - st[0][0], st[1][1] - st[0][1]) > 1e-6:
            out.append(st)
        seg = R.keep_seg.get(pn_)
        if seg is None:
            return out
        b = R.ball[pn_]
        d_ = RE._NRM[R.pin_face[pn_]]
        reach = math.hypot(seg[1][0] - seg[0][0], seg[1][1] - seg[0][1])
        cor, fr = self.corr.get(k, ()), R.free[R.pad_layer]
        q, last = b, b
        while True:
            q = (q[0] + d_[0], q[1] + d_[1])
            if not (0 <= q[0] < R.ni and 0 <= q[1] < R.nj) or (q not in cor and q not in fr):
                break
            x_, y_ = R.xy(q)
            if math.hypot(x_ - seg[0][0], y_ - seg[0][1]) > reach + 1e-9:
                break
            last = q
        if last != b:
            out.append((R.xy(b), R.xy(last)))
        return out

    def cap_rooms(self, pcb, plane_nets, rules, vneed, tt):
        """CAP_ROOM: (points kept from every lane, {(ref, pad): site}) -- each surface pad of a poured net on another part
        inside the lattice, or just outside it within a via's reach of its boundary, keeps the via site nearest it that its net may take, outside the pad by a via's radius and
        within a track of it, and the way from the pad to that site"""
        R = self.R
        keep, sites = set(), {}
        lo, hi = R.xy((0, 0)), R.xy((R.ni - 1, R.nj - 1))
        rv = rules['via_size'] / 2
        st = min(R.sx, R.sy)
        for r_, fp in sorted(pcb.footprints.items()):
            if r_ == self.ref:
                continue
            for p in fp.pads:
                if not p.net_id or p.net_id not in plane_nets or p.drill or R.pad_layer not in p.layers:
                    continue
                reach = rv + rules['clearance'] + rules['track'] + 2 * st
                M_ = max(p.size_x, p.size_y) / 2 + reach
                if not (lo[0] - M_ <= p.global_x <= hi[0] + M_ and lo[1] - M_ <= p.global_y <= hi[1] + M_):
                    continue
                c = type(R).at(R, (p.global_x, p.global_y))     # (R.at is the boundary index once prepared)
                A = int(math.ceil((max(p.size_x, p.size_y) / 2 + reach) / st)) + 1
                best = None
                for a_ in range(-A, A + 1):
                    for b_ in range(-A, A + 1):
                        q = (c[0] + a_, c[1] + b_)
                        if q[0] % R.m or q[1] % R.m or not (0 <= q[0] < R.ni and 0 <= q[1] < R.nj):
                            continue
                        x_, y_ = R.xy(q)
                        g = math.hypot(max(abs(x_ - p.global_x) - p.size_x / 2, 0.0), max(abs(y_ - p.global_y) - p.size_y / 2, 0.0))
                        if g < rv + 1e-9 or g > reach or not R.valid(q, p.net_id):
                            continue
                        d = (round(g, 6), abs(a_) + abs(b_), q)
                        if best is None or d < best:
                            best = d
                if best is None:
                    continue
                q = best[2]
                sites[(r_, p.pad_number)] = q
                keep |= self.near_pts([q], vneed)
                n_ = max(2, int(math.hypot(q[0] - c[0], q[1] - c[1])) + 1)
                way = {(int(round(c[0] + (q[0] - c[0]) * t / n_)), int(round(c[1] + (q[1] - c[1]) * t / n_))) for t in range(n_ + 1)}
                keep |= self.near_pts(way, tt)
        return keep, sites

    def cuts(self, tgt):
        """each bus's cut for targets `tgt`: the middle of the widest gap between its lanes' targets"""
        R, out = self.R, {}
        for b in sorted(set(self.bus.values())):
            ts = sorted(tgt[k] for k in self.lanes if self.bus[k] == b)
            gaps_ = [((ts[(i_ + 1) % len(ts)] - ts[i_]) % R.P, i_) for i_ in range(len(ts))]
            g_, i_ = max(gaps_)
            out[b] = (ts[i_] + g_ / 2) % R.P if len(ts) > 1 else (ts[0] + R.P / 2) % R.P
        return out

    # ---------------------------------------------------------------- the pairs
    def pair_geometry(self, pcb, pn, nn, rules):
        """pair (pn, nn)'s geometry: {'width': its own track, 'drawn': its legs' track inside the lattice (its own, no
        wider than the lattice's), 'gap': its gap, 'pitch': the two legs' centres apart inside the lattice -- its drawn
        width and gap, no nearer than the lattice lays two tracks (a track and the clearance) --, 'near': the farthest its
        two exits stand apart and are side by side (two pitches and a step), 'source': where the width and gap were
        read}. THE STEP'S OWN PITCH: the width and gap are the step's track and clearance -- the pitch the route after
        couples the pair at, by its own sizes; at a rung finer than the step (rules 'handoff_pitch') the legs are drawn
        at the rung's track and stand at the step's pitch. A net class's diff pair width and gap are not read: no step
        of the route after is asked for them. A .kicad_dru rule that binds the pair's width or gap is the board's own
        constraint, and stands (design_rules: a custom rule's opt, else its min)"""
        from design_rules import DesignRules
        if getattr(self, '_dr', None) is None:
            self._dr = DesignRules.from_project(pcb)
        dr = self._dr
        w_lat = max(rules['fan_track'], rules['track'])
        ip, in_ = (dr.item_for_net(self.nid[x], 'track', diff_pair=True) for x in (pn, nn))
        cw, cg = dr.resolve('track_width', ip), dr.resolve('diff_pair_gap', ip, in_)
        w_rule = cw.opt if cw.source.startswith('rule') and cw.opt else None
        g_rule = (cg.opt or cg.min) if cg.source.startswith('rule') and (cg.opt or cg.min) else None
        if w_rule is None and g_rule is None:
            w = wd = w_lat
            pitch = max(rules.get('handoff_pitch') or (rules['track'] + rules['clearance']), w_lat + rules['clearance'])
            g, src = pitch - wd, 'the step\'s track and clearance'
        else:
            w, g = w_rule or rules['track'], g_rule if g_rule is not None else rules['clearance']
            src = ('width ' + (cw.source if w_rule else 'the step\'s track') + ', gap '
                   + (cg.source if g_rule is not None else 'the step\'s clearance'))
            wd = min(w, w_lat)
            pitch = max(wd + g, w_lat + rules['clearance'])
        st = max(self.R.sx, self.R.sy)
        return dict(width=round(w, 4), drawn=round(wd, 4), gap=round(g, 4), pitch=round(pitch, 4), near=round(2 * pitch + st, 4), source=src)

    def read_pairs(self, pcb, rules):
        """the board's diff pairs (pairs.on_board) both of whose nets are lanes here: those whose pins
        stand side by side on one face are units (self.pairs, self.mate), each with its geometry (pair_geometry), the
        order round the boundary its destination asks (pair_sg: +1 its N after its P, -1 before, 0 undecided -- the hand
        its legs arrive with, arrival_hand, or the one `cross` asks) and whether its pins stand the other way round
        (pair_swap: its legs cross inside the lattice); the rest are reported (pair_why)"""
        from pairs import on_board
        R = self.R
        at_ = {p.pad_number: (f, i) for f, ps in R.geo['faces'].items() for i, p in enumerate(ps)}
        for pn, nn in on_board(pcb):
            if pn not in self.pad and nn not in self.pad:
                continue
            nm_ = f'{pn}/{nn}'
            if pn not in self.pad or nn not in self.pad:
                self.pair_why[nm_] = f'{nn if pn in self.pad else pn} has no lane of {self.ref}: its other leg laid as a lane'
                continue
            a_, b_ = at_.get(self.pad[pn].pad_number), at_.get(self.pad[nn].pad_number)
            if a_ is None or b_ is None or a_[0] != b_[0] or abs(a_[1] - b_[1]) != 1:
                self.pair_why[nm_] = (f'its pins {self.pad[pn].pad_number} and {self.pad[nn].pad_number} do not stand side by '
                                      f'side on one face of {self.ref}: laid as two lanes')
                self.pair_apart[nm_] = (pn, nn)
                continue
            if {pn, nn} & self.no_via:
                self.pair_why[nm_] = 'a rule of the board allows it no via: each leg its straight start, the route after couples it'
                continue
            key = (pn, nn)
            self.pairs.append(key)
            self.mate[pn], self.mate[nn] = nn, pn
            self.pair_geo[key] = self.pair_geometry(pcb, pn, nn, rules)
            # (the hand its legs arrive with: out of the boundary they leave with it -- on a face its N after its P round
            # the boundary where the hand is -1 (hand() on the face's outward way) -- and its pins' own, out of their face)
            f_ = R.pin_face[self.pad[pn].pad_number]
            hp = hand(RE._NRM[f_], (self.pad[pn].global_x, self.pad[pn].global_y), (self.pad[nn].global_x, self.pad[nn].global_y))
            self.pin_hand[key] = hp
            # (`cross`: whether its legs cross here, asked -- else read off its destinations)
            h = (-hp if self.cross_asked[key] else hp) if key in self.cross_asked else self.arrival_hand(pn, nn)
            if self.pad[pn].pad_number in R.twin_pins and self.pad[nn].pad_number in R.twin_pins:
                # (A PAIR IN A STACKED TWIN'S ROOM -- lattice_array.twin_area: no via of this part there, so its legs
                # leave it on the pads' layer in their pins' order; the swap its destination asks, and the change to
                # its destination's layer, are the route's, past the twin's room -- reported, not a fault)
                left = (['the polarity swap'] if h * hp < 0 else []) + (
                    ['the change of layer'] if {self.pad_dest.get(pn), self.pad_dest.get(nn)} - {None, R.pad_layer} else [])
                if left:
                    self.left_to_route[key] = left
                h = hp
                self.hold[pn] = self.hold[nn] = R.pad_layer
            elif PAIR_FRONT_FLAT and h * hp >= 0 and self.dest_in_front(pn, nn):
                # (A PAIR WHOSE DESTINATION STANDS IN FRONT, ON THE PADS' LAYER: no via takes it down -- its legs are
                # held on the pads' layer, in their pins' order; a pair whose legs must cross is not held)
                self.hold[pn] = self.hold[nn] = R.pad_layer
                self.front_flat.add(key)
            self.pair_sg[key] = -h
            self.pair_swap[key] = h * hp < 0

    def dest_in_front(self, pn, nn):
        """pair (pn, nn)'s destination STANDS IN FRONT OF IT ON THE PADS' LAYER: each leg's destination a bare pad on the
        pads' layer alone (pad_dest: of a part with no lattice of its own, undrilled) and ahead of the pair's face, out of
        the part past the pair's pads, no farther to the side than ahead (its bearing from the pair's pins within 45
        degrees of their way out), and THE ROOM IN FRONT open: no pad of another net with copper on the pads' layer
        within the pair's way there -- the strip from the pair's pads' outer edge to its destination, as wide as its two
        legs and a track and a clearance either side. A leg then reaches it on the pads' layer going out of the part,
        with no turn back along the face and nothing to pass, so a via would take the pair down only for the route to
        bring it back up"""
        R = self.R
        if self.pad_dest.get(pn) != R.pad_layer or self.pad_dest.get(nn) != R.pad_layer:
            return False
        a, b = self.pad[pn], self.pad[nn]
        d = RE._NRM[R.pin_face[a.pad_number]]
        mx, my = (a.global_x + b.global_x) / 2, (a.global_y + b.global_y) / 2
        # (the pads' outer edge along the way out: the destination stands past it)
        edge = max((abs(d[0]) * p.size_x + abs(d[1]) * p.size_y) / 2 for p in (a, b))
        for q in (self.dest[pn], self.dest[nn]):
            ahead = (q.global_x - mx) * d[0] + (q.global_y - my) * d[1]
            side = abs((q.global_x - mx) * d[1] - (q.global_y - my) * d[0])
            if ahead <= edge or side > ahead:
                return False
        # (the room in front: the strip from the pads' edge to the destination's middle)
        qp, qn = self.dest[pn], self.dest[nn]
        s0 = (mx + edge * d[0], my + edge * d[1])
        s1 = ((qp.global_x + qn.global_x) / 2, (qp.global_y + qn.global_y) / 2)
        half = math.hypot(a.global_x - b.global_x, a.global_y - b.global_y) / 2 + self.rules['track'] + self.rules['clearance']
        nets = {self.nid[pn], self.nid[nn]}
        for fp in self.pcb.footprints.values():
            for p in fp.pads:
                if p.net_id in nets or p.pad_type == 'np_thru_hole' or not (p.drill or R.pad_layer in p.layers):
                    continue
                if _seg_box_dist(s0, s1, p) < half - 1e-9:
                    return False
        return True

    def arrival_hand(self, pn, nn):
        """the hand (hand()) pair (pn, nn)'s legs arrive at their destinations with, laid side by side: the way they
        arrive is into a partner's boundary across the face its exits stand on (End.face), else across the line from
        its P's destination pad to its N's, from this part's side; 0 where it is not one way (two destinations apart,
        or standing one behind the other as seen from here)"""
        qp, qn = self.dest[pn], self.dest[nn]
        a, b = (qp.global_x, qp.global_y), (qn.global_x, qn.global_y)
        g_ = self.pair_geo[(pn, nn)]
        if math.hypot(b[0] - a[0], b[1] - a[1]) > 2 * g_['near'] + max(qp.size_x, qp.size_y, qn.size_x, qn.size_y):
            return 0
        f_ = getattr(qp, 'face', None)
        if f_ is None and qp.component_ref == qn.component_ref and qp.component_ref in self.pcb.footprints:
            # (two pads of a row part: into the face they stand on -- from behind, a row turned away)
            gm = self._geo.setdefault(qp.component_ref, RE.qfn_geometry(self.pcb.footprints[qp.component_ref]))
            fs = {f: {id(x) for x in ps} for f, ps in (gm['faces'].items() if gm else ())}
            f_ = next((f for f, ids in fs.items() if id(qp) in ids and id(qn) in ids), None)
            if f_ is not None:
                return hand((-RE._NRM[f_][0], -RE._NRM[f_][1]), a, b)
        if f_ is not None and f_ == getattr(qn, 'face', None):
            d = (-RE._NRM[f_][0], -RE._NRM[f_][1])
        else:
            v = (b[0] - a[0], b[1] - a[1])
            nv = math.hypot(*v)
            if nv < 1e-9:
                return 0
            d = (-v[1] / nv, v[0] / nv)
            m = ((a[0] + b[0]) / 2 - self.R.c[0], (a[1] + b[1]) / 2 - self.R.c[1])
            dm = d[0] * m[0] + d[1] * m[1]
            if abs(dm) < 0.2 * math.hypot(*m):
                return 0
            if dm < 0:
                d = (-d[0], -d[1])
        return hand(d, a, b)

    def pair_key(self, k):
        m_ = self.mate[k]
        return (k, m_) if (k, m_) in self.pair_geo else (m_, k)

    def pair_state(self, key, E):
        """None where pair `key` stands at the boundary as a pair should (E: exits()) -- both out, on one layer, its
        pair's pitch twice apart at most, no other lane's exit between them, in the order its destination asks -- else
        what it is not"""
        pn, nn = key
        if pn not in E or nn not in E:
            return 'a leg not out'
        ep, en = E[pn], E[nn]
        if ep[0] != en[0]:
            return f'out on two layers ({ep[0]}, {en[0]})'
        P, hP = self.R.P, self.R.P / 2
        d = ((en[1] - ep[1] + hP) % P) - hP
        mid = [j for j, e in E.items() if j not in key and e[0] == ep[0] and 0 < (((e[1] - ep[1] + hP) % P) - hP) * d
               and abs(((e[1] - ep[1] + hP) % P) - hP) < abs(d) - TIE]
        if mid:
            return f'{len(mid)} lane(s) between them ({", ".join(sorted(mid)[:3])})'
        if abs(d) > self.pair_geo[key]['near'] + 1e-9:
            return f'{abs(d):.2f} mm apart'
        if self.pair_sg[key] and d * self.pair_sg[key] < 0:
            return 'in the other order than its destination'
        dl = self.pair_dest_layer(key)
        if dl is not None and ep[0] != dl:
            return f'on another layer ({ep[0]}) than its destination ({dl})'
        return None

    def pair_dest_layer(self, key):
        """THE DESTINATION'S LAYER: the layer pair `key` leaves on where it can -- its two destination pads' one copper
        layer (pad_dest), which the route after reaches with no via in a pad. A pair arriving on another has its pads
        swapped onto that layer by the route after, a via in each pad, and a pair so swapped may not couple. None where
        the pads are a partner's, drilled, on two layers or on two different ones, or where the pair must cross inside
        and they are on the pads' layer (a crossed pair's legs each take a via, out beneath it)"""
        dl = self.pad_dest.get(key[0])
        if dl is None or dl != self.pad_dest.get(key[1]) or (self.pair_swap[key] and dl == self.R.pad_layer):
            return None
        if self.pad[key[0]].pad_number in self.R.twin_pins and self.pad[key[1]].pad_number in self.R.twin_pins:
            return None             # (in a stacked twin's room: on the pads' layer, the change the route's -- read_pairs)
        return dl

    def room_beside(self, L, side, lo, hi):
        """for each edge point (R.s_row's order): a free edge point of layer L -- open to a track, no lane on it -- `lo`
        to `hi` mm round the boundary from it, on `side` (+1 on, -1 back, 0 either)"""
        R = self.R
        fr = R.free.get(L, ())
        ss = np.array(sorted(R.s[n] for n in self.edge_pts if n in fr and R.occ[L].get(n) is None))
        if not len(ss):
            return np.zeros(len(R.s_row), bool)
        ext = np.concatenate([ss - R.P, ss, ss + R.P])
        s_ = R.s_row
        out = np.zeros(len(s_), bool)
        for sd in ((1, -1) if not side else (side,)):
            a, b = (s_ + lo, s_ + hi) if sd > 0 else (s_ - hi, s_ - lo)
            out |= np.searchsorted(ext, b, side='right') > np.searchsorted(ext, a, side='left')
        return out

    def pair_price(self, k, L, E):
        """what pairs ask of lane k's exit on layer L (an array, R.s_row's order; E: the other lanes' exits): not between
        another pair's two exits there; for a pair's leg, beside its mate where the mate is out -- on its layer, in the
        order its destination asks, no other lane between, near (its pitch a pull, twice it a defect) -- else with room
        beside it for its mate"""
        R = self.R
        P, hP = R.P, R.P / 2
        s_all = R.s_row
        c = np.zeros(len(s_all))
        for key in self.pairs:
            pn, nn = key
            if k in key or pn not in E or nn not in E or E[pn][0] != L or E[nn][0] != L:
                continue
            d0 = ((E[nn][1] - E[pn][1] + hP) % P) - hP
            u = ((s_all - E[pn][1] + hP) % P) - hP
            c += PAIR_X * ((u * d0 > 0) & (np.abs(u) < abs(d0) - TIE))
        m_ = self.mate.get(k)
        if m_ is None:
            return c
        key = self.pair_key(k)
        g_ = self.pair_geo[key]
        sg = self.pair_sg[key]
        side = sg if k == key[0] else -sg           # (where its mate stands round the boundary from it)
        em = E.get(m_)
        if em is None:
            return c + PAIR_ROOM * ~self.room_beside(L, side, g_['pitch'] - TIE, g_['near'])
        c += PAIR_X * (L != em[0])
        u = ((s_all - em[1] + hP) % P) - hP          # (its exit from its mate's)
        if sg:
            c += PAIR_X * (u * side > 0)
        c += PAIR_X * (np.abs(u) > g_['near'] + 1e-9) + LG.ALIGN_MM * np.maximum(np.abs(u) - g_['pitch'], 0.0)
        so = np.array([e[1] for j, e in E.items() if j not in key and e[0] == L])
        if len(so):
            v = ((so - em[1] + hP) % P) - hP
            c += PAIR_X * ((u[:, None] * v[None, :] > 0) & (np.abs(v)[None, :] < np.abs(u)[:, None] - TIE)).sum(axis=1)
        return c

    def tube_mask(self, k):
        """lane k's TUBE, k the pair's second leg laid: the lattice's points (a flat 0/1 array) within the pair's pitch
        and a step of its mate's way as laid, on any layer -- within two vias' least spacing and a via site's pitch of its
        mate's via -- and its own start (its ball, its corridor, its straight start). A CROSSED pair's (pair_swap): within
        a via's bar off a track and a via site's pitch of its mate's way, so its via may stand beside that way where the
        two cross, on the far side; a pair that keeps its order: nothing of its mate's way, nor beneath its mate's pad"""
        R = self.R
        r = R.routes[self.name[self.tube_for[k]]]
        memo = (k, tuple(r['pts']), r['via'])
        if getattr(self, '_tube', (None,))[0] == memo:
            return self._tube[1]
        key = self.pair_key(k)
        g_ = self.pair_geo[key]
        st = max(R.sx, R.sy)
        rad = g_['pitch'] + st
        if self.pair_swap[key]:
            w_ = max(self.rules['fan_track'], self.rules['track'])
            rad = max(rad, self.rules['via_size'] / 2 + self.rules['clearance'] + w_ / 2 + R.m * st)
        out = np.zeros(R.ni * R.nj, np.uint8)

        def mark(ps, rad):
            # (every point within rad of any of ps)
            A, B = int(math.ceil(rad / R.sx)), int(math.ceil(rad / R.sy))
            I, J = np.meshgrid(np.arange(-A, A + 1), np.arange(-B, B + 1), indexing='ij')
            sel = np.hypot(I * R.sx, J * R.sy) < rad + 1e-9
            di, dj = I[sel], J[sel]
            P_ = np.array(sorted(ps), dtype=np.int64).reshape(-1, 2)
            ii, jj = (P_[:, 0:1] + di[None, :]).ravel(), (P_[:, 1:2] + dj[None, :]).ravel()
            ok_ = (ii >= 0) & (ii < R.ni) & (jj >= 0) & (jj < R.nj)
            out[ii[ok_] * R.nj + jj[ok_]] = 1
        mark({p for _L, p in r['pts']}, rad)
        if r['via'] is not None:
            # (...its via a via site's pitch past the least two vias stand apart: the ring of sites round it, a leg's way
            # round it a via's bar off)
            mark({r['via']}, R.vv + R.m * st)
        if not self.pair_swap[key]:
            # (A PAIR THAT KEEPS ITS ORDER: its second leg crosses its first nowhere, on no layer -- not its way's points, not
            # the corners its diagonal steps pass between, not beneath its pad)
            pts = [p for _L, p in r['pts']]
            off = set(pts)
            for p1, p2 in zip(pts, pts[1:]):
                if abs(p2[0] - p1[0]) == 1 and abs(p2[1] - p1[1]) == 1:
                    off |= {(p1[0], p2[1]), (p2[0], p1[1])}
            pd = self.pad[self.tube_for[k]]
            at_ = type(R).at                    # (R.at is the boundary's index once prepared)
            (i0, j0), (i1, j1) = at_(R, (pd.global_x - pd.size_x / 2, pd.global_y - pd.size_y / 2)), at_(R, (pd.global_x + pd.size_x / 2, pd.global_y + pd.size_y / 2))
            off |= {(i_, j_) for i_ in range(i0, i1 + 1) for j_ in range(j0, j1 + 1)}
            for p in off:
                if 0 <= p[0] < R.ni and 0 <= p[1] < R.nj:
                    out[p[0] * R.nj + p[1]] = 0
        for p in {R.ball[self.pad[k].pad_number]} | self.corr[k] | self.keep_t[k]:
            out[p[0] * R.nj + p[1]] = 1
        self._tube = (memo, out)
        return out

    def beside_via(self, k):
        """the via sites lane k (the pair's second leg) may take: where its mate has a via and the pair keeps its order (its
        legs are not crossed), those level with it across the way it goes there (a step either way), on its own side of
        it (the hand of its pins) -- side by side; where its mate has none, none (the pair keeps one layer); a crossed
        pair's legs, any. A predicate (site), or None"""
        R = self.R
        a = self.tube_for[k]
        r = R.routes[self.name[a]]
        if r['via'] is None:
            return lambda s_: False
        key = self.pair_key(k)
        if self.pair_swap[key]:
            return None
        pts = [p for _L, p in r['pts']]
        i_ = pts.index(r['via']) if r['via'] in pts else 0
        q0, q1 = R.xy(pts[max(0, i_ - 4)]), R.xy(pts[min(len(pts) - 1, i_ + 4)])
        dx, dy = q1[0] - q0[0], q1[1] - q0[1]
        n_ = math.hypot(dx, dy)
        if n_ < 1e-9:
            dx, dy = RE._NRM[R.pin_face[self.pad[a].pad_number]]
            n_ = math.hypot(dx, dy)
        dx, dy = dx / n_, dy / n_
        v0 = R.xy(r['via'])
        st = max(R.sx, R.sy)
        hp, k_is_p = self.pin_hand[key], k == key[0]

        def ok(s_):
            q = R.xy(s_)
            return abs((q[0] - v0[0]) * dx + (q[1] - v0[1]) * dy) <= st + 1e-9 \
                and hand((dx, dy), *((q, v0) if k_is_p else (v0, q))) == hp
        return ok

    def snap(self):
        return FL.state(self.R), set(self.together), dict(self.pair_note)

    def back(self, sn):
        FL.restore(self.R, sn[0])
        self.together, self.pair_note = set(sn[1]), dict(sn[2])

    def lay_pair(self, k, first=None, deep=0, apart_ok=True):
        """lane k's PAIR laid again together: both legs off, the first (`first`, else the one laid first last time, else
        the pair's P) laid as a lane is (do) -- its exit priced for room beside it for its mate, and, where the pair keeps
        its order, off its mate's front (front) --, then the second within the pair's tube round it (tube_mask), its via
        beside the first's (beside_via). Where the second finds no way so, the other leg first; and where neither,
        `apart_ok`: the second laid as a lane is, beside its mate's exit as its price asks, and the pair said laid apart
        (pair_note). True where both are out; laid together, no other lane moves them (together)"""
        R = self.R
        key = self.pair_key(k)
        firsts = [first] if first else [self.pair_first.get(key, key[0])]
        if not first:
            firsts.append(self.mate[firsts[0]])
        for x in key:
            self.together.discard(self.name[x])
        alone_no = set()            # (a leg that found no way laid first, alone: none beside its mate either)
        for a in firsts:
            b = self.mate[a]
            for x in key:
                FL.rip(R, self.name[x])
            if b in alone_no:
                self.do(a, deep)
                break
            # (A PAIR THAT KEEPS ITS ORDER: its first leg kept off its mate's front -- the way straight out of the mate's pin
            # to the boundary -- so it never runs across in front of the mate and boxes it in behind it, out of reach of
            # its tube; a first leg with no way so is no leg with no way alone)
            fr_ = not self.pair_swap[key]
            if fr_:
                self.front_for = {a: b}
            try:
                ok_a = self.do(a, deep)
            finally:
                self.front_for = {}
            if not ok_a:
                if not fr_:
                    alone_no.add(a)
                continue
            self.tube_for[b] = a
            try:
                ok = self.do(b, deep)
            finally:
                self.tube_for.pop(b, None)
            if ok and all(self.name[x] in R.routes for x in key):
                self.together |= {self.name[x] for x in key}
                self.pair_first[key] = a
                self.pair_note.pop(key, None)
                return True
        if not apart_ok:
            return False
        for x in key:
            if self.name[x] not in R.routes and x not in alone_no:
                self.do(x, deep)
        self.pair_note[key] = (f'{", ".join(sorted(alone_no))} found no way out even alone' if alone_no else
                               'its second leg found no way within its pitch of the first (and its via beside the first\'s), either leg first: laid apart')
        return all(self.name[x] in R.routes for x in key)

    def _tick(self, at, stage, detail=''):
        """PROGRESS: `at` of the current share of this lattice's work done (its preparation, a start of solve, the last
        pair fix: PROG_PREP, PROG_PAIRS), what it is doing and its count -- to `progress`, where one was given"""
        if self.progress is not None:
            a, b = self._share
            self.progress(a + (b - a) * at, self._stage + stage, detail)

    def relay(self, k, deep=0):
        """lane k laid again: a pair's leg with its mate (lay_pair), any other alone (do)"""
        return self.lay_pair(k, deep=deep) if k in self.mate else self.do(k, deep)

    def pair_fix(self, quick=False):
        """A PAIR NOT AS A PAIR SHOULD BE (pair_state), or laid apart: laid again together on each layer in turn, each leg
        first in turn -- the lanes it moves laid again after it -- and the best kept where the state is worth more than
        the one it came from (est): lattice_ends' pair_fix. `quick` (each start's): only a pair out but not as a pair,
        the layers its legs stand on first, the first try that mends it kept. The pairs so mended"""
        R = self.R
        n_ok = 0
        for i_, key in enumerate(self.pairs):
            if not quick:
                self._tick(i_ / len(self.pairs), 'pairs laid again together', f'pairs {i_}/{len(self.pairs)}')
            E = self.exits()
            st0 = self.pair_state(key, E)
            if not st0 and self.name[key[0]] in self.together:
                continue
            if quick and (not st0 or st0 == 'a leg not out'):
                continue
            was, sn = self.est(), self.snap()
            best, tries = None, {}
            lays = list(dict.fromkeys([E[x][0] for x in key if x in E] + list(self.lays))) if quick else self.lays
            if key[0] in self.hold:
                lays = [self.hold[key[0]]]
            for Lp in lays:
                if quick and best is not None and best[0] < was and best[3] is None:
                    break
                for first in key:
                    self.back(sn)
                    for x in key:
                        self.only[x] = Lp
                    self.budget[0] = 100
                    try:
                        ok = self.lay_pair(key[0], first=first, apart_ok=False)
                    finally:
                        for x in key:
                            self.only.pop(x, None)
                    if not ok:
                        tries.setdefault(Lp, 'a leg no way')
                        continue
                    # (the lanes the try put out laid again -- not those out of none before it: a pair's leg with no
                    # way laid again rips and lays its mate, try after try, and no try is kept for it)
                    for j in self.lanes:
                        if self.name[j] not in R.routes and self.name[j] in sn[0][0]:
                            self.relay(j)
                    w_ = self.pair_state(key, self.exits())
                    if tries.get(Lp) in (None, 'a leg no way') or w_ is None:
                        tries[Lp] = w_ or 'as a pair'
                    e_ = self.est()
                    if best is None or e_ < best[0]:
                        best = (e_, self.snap(), first, w_)
            if best is not None and best[0] < was:
                self.back(best[1])
                self.pair_first[key] = best[2]
                n_ok += 1
            else:
                self.back(sn)
            st_ = self.pair_state(key, self.exits())
            if st_ and self.pair_swap[key]:
                # (what each try came to: the legs must cross, each with one via at most)
                self.pair_note[key] = (f'its pins stand the other way round from its destination: its legs must cross inside, '
                                       f'each with a via, on one layer -- laid again on each layer, either leg first: '
                                       + '; '.join(f'{L_}: {w_}' for L_, w_ in sorted(tries.items())))
        return n_ok

    # ---------------------------------------------------------------- the plan's places as targets
    def planned(self, k, alone=False):
        """the layer the plan gives lane k where the search can lay it there in order (one via at most): the pads' for a
        lane kept on it, its family's for a lane of a family; None for a lane left out of every layer's order -- and
        for a pair's lane whose mate the plan gives no such layer, or another"""
        if k in self.mate and not alone:
            E = self.planned(k, True)
            return E if E is not None and E == self.planned(self.mate[k], True) else None
        v = self.hplan['lanes'].get(k)
        if v is None or v.get('slot') is None or v.get('exit') is None:
            return None
        if v['way'] in ('straight', 'via'):
            return v['exit']
        if v.get('fam') and v['exit'] == v['fam'] and v['way'] == 'round':
            return v['fam']
        return None

    def plan_targets(self):
        """PLAN_TARGETS: each planned lane's target its PLACE round the lattice's boundary and its layer the plan's. On
        each layer the planned lanes stand in the plan's order, a lane's pitch apart at least, each moved the least from
        where it would stand alone: a lane kept straight, straight out of its pin; a lane of a family, where the ray to
        its destination meets the boundary"""
        R, L = self.R, self.hplan['lanes']
        x0, y0 = R.xy((0, 0))
        x1, y1 = R.xy((R.ni - 1, R.nj - 1))
        Pp = self.hplan['ring']['P']
        by = {}
        for k in self.lanes:
            E = self.planned(k)
            if E is not None:
                by.setdefault(E, []).append(k)
        for E, ks in sorted(by.items()):
            ks.sort(key=lambda k: (L[k]['slot'], k))
            alone = []
            for k in ks:
                if L[k]['way'] in ('straight', 'via'):
                    p, f = self.pad[k], R.pin_face[self.pad[k].pad_number]
                    alone.append(R.s_of({'N': (p.global_x, y0), 'S': (p.global_x, y1), 'W': (x0, p.global_y), 'E': (x1, p.global_y)}[f]))
                else:
                    alone.append(self.tgt[k])
            got = LP.spread(alone, self.lane_w, R.P,
                            [L[k]['slot'] * R.P / Pp for k in ks])
            for k, s_ in zip(ks, got):
                self.tgt[k], self.want[k], self.place[k] = s_ % R.P, E, (E, s_ % R.P)

    # ---------------------------------------------------------------- a face with less room than its fan
    def room_of(self, pcb, p, f, bar):
        """how far past its face's pads' outer ends pin p's straight run out meets other copper (a track's width wide)"""
        R = self.R
        a, c = RE._NRM[f]
        cx, cy = R.c
        mine = {id(q) for q in R.pads}
        best = 1e9
        for fp in pcb.footprints.values():
            for q in fp.pads:
                if id(q) in mine or q.pad_type == 'np_thru_hole':
                    continue
                if a and abs(q.global_y - p.global_y) < q.size_y / 2 + bar:
                    d = (q.global_x - q.size_x / 2 - cx if a > 0 else cx - (q.global_x + q.size_x / 2)) - R.geo['r0'][f] - bar
                elif not a and abs(q.global_x - p.global_x) < q.size_x / 2 + bar:
                    d = (q.global_y - q.size_y / 2 - cy if c > 0 else cy - (q.global_y + q.size_y / 2)) - R.geo['r0'][f] - bar
                else:
                    continue
                if d > -bar:
                    best = min(best, d)
        return best

    def plan_short_faces(self, pcb, rules):
        """SHORT_FACE_PLAN: each face whose lanes' room is less than its fan planned (plan_face) and held"""
        R = self.R
        w = max(rules['fan_track'], rules['track'])
        bar = rules['clearance'] + w / 2
        vneed = rules['via_size'] / 2 + rules['clearance'] + w / 2
        by_pin = {self.pad[k].pad_number: k for k in self.lanes}
        for f, ps in R.geo['faces'].items():
            ks = [by_pin[p.pad_number] for p in ps if p.pad_number in by_pin]
            if not ks:
                continue
            room = {k: self.room_of(pcb, self.pad[k], f, bar) for k in ks}
            if min(room.values()) >= R.fans[f][0] - 1e-9:
                continue
            # (the face's starts kept clear no more: its plan stands in their place -- where it finds one)
            keep_ = {pn: (R.keep_seg.get(pn), set(R._keep_pts.get(pn, ()))) for pn in (self.pad[k].pad_number for k in ks)}
            pre_ = (set(R.site_ok), dict(R.site_nets))
            R.release_starts(list(keep_))
            plan = self.plan_face(f, ks, room, rules)
            self.face_plan[f] = plan if plan is not None else 'none'
            if plan is None:
                # (no plan fits: the starts kept clear as they were)
                R.site_ok, R.site_nets = pre_
                for pn, (sg, pts) in keep_.items():
                    if sg is not None:
                        R.keep_seg[pn], R._keep_pts[pn] = sg, pts
                continue
            for k, (site, pts) in sorted(plan.items()):
                # (its way held: no other lane's track a track and a clearance off it, no other net's via a via's bar)
                self.held_way[k] = pts
                for q in self.near_pts(pts, vneed):
                    if q in R.site_ok or q in R.site_nets:
                        R._keep_site(q, self.nid[k])
                if site is None:
                    continue
                self.held[k] = site
                R._pat[R.ball[self.pad[k].pad_number]] = site
                # (no other net's via near a held site: read as a pad of the lane's net is, for a via)
                for a_, c_ in R.via_near(rules['via_size'], rules['clearance']):
                    q = (site[0] + a_, site[1] + c_)
                    if q in R.site_ok:
                        R.site_ok.discard(q)
                        R.site_nets[q] = self.nid[k]
                    elif q in R.site_nets and R.site_nets[q] != self.nid[k]:
                        R.site_nets.pop(q)
        # (every planned site its own lane's still: the holds of the ways beside it, read on the lattice's points, may
        # have taken it -- the plan measured it clear; the compiled route keeps every track off a via as laid)
        for k, site in self.held.items():
            if not R._valid(site, self.nid[k]):
                R.site_ok.discard(site)
                R.site_nets[site] = self.nid[k]

    def near_pts(self, pts, r):
        """the lattice points nearer than r to any of `pts`"""
        R = self.R
        A_ = int(math.ceil(r / min(R.sx, R.sy))) + 1
        out = set()
        for p_ in set(pts):
            q0 = R.xy(p_)
            for a_ in range(-A_, A_ + 1):
                for c_ in range(-A_, A_ + 1):
                    q = (p_[0] + a_, p_[1] + c_)
                    if 0 <= q[0] < R.ni and 0 <= q[1] < R.nj and q not in out:
                        x_, y_ = R.xy(q)
                        if math.hypot(x_ - q0[0], y_ - q0[1]) < r - 1e-9:
                            out.add(q)
        return out

    def plan_face(self, f, ks, room, rules):
        """THE PLAN OF A FACE: lanes `ks` (one face's, any order) each a via site -- or none, a lane that keeps its layer
        and has its straight run clear to the boundary -- such that every lane's way (straight out of its pad, then at 45
        degrees to its via) keeps its pins' order, two lanes a track and a clearance apart, a lane passing a via a via's
        bar off it, two vias a via and a clearance apart: the plan of least cost (a via each, a millimetre of shift a
        third of one, a millimetre of depth a tenth), by dynamic programming along the face. {lane: site or None}, or None
        where no plan fits"""
        R = self.R
        pl = R.pad_layer
        a, c = RE._NRM[f]
        lat = 1 if a == 0 else 0                         # (the lateral axis: x on a N/S face, y on E/W)
        cx, cy = R.c
        r0 = R.geo['r0'][f]
        w = max(rules['fan_track'], rules['track'])
        tt = w + rules['clearance']
        vneed = rules['via_size'] / 2 + rules['clearance'] + w / 2
        vv = R.vv
        U = lambda q: q[0] if lat else q[1]                                          # noqa: E731
        Z = lambda q: ((q[0] - cx) * a + (q[1] - cy) * c) - r0                       # noqa: E731
        zb = min(Z(R.xy(n)) for n in R.s if R.face_of[n] == f) if hasattr(R, 's') else None
        if zb is None:
            x0_, y0_ = R.xy((0, 0))
            x1_, y1_ = R.xy((R.ni - 1, R.nj - 1))
            zb = {'W': cx - x0_, 'E': x1_ - cx, 'N': cy - y0_, 'S': y1_ - cy}[f] - r0
        ks = sorted(ks, key=lambda k: U((self.pad[k].global_x, self.pad[k].global_y)))
        m = R.m
        fr = R.free[pl]

        zs0 = rules['clearance'] + w / 2            # (past the pin's own pad's bar: its corridor is its own)

        def xat(op, z):
            """the lane's lateral place at depth z on option op: straight at its pin to z1, then at 45 degrees to u, then
            straight on"""
            _s, u, _ze, z1, _c, p = op
            if z <= z1:
                return p
            return p + (1 if u > p else -1) * min(z - z1, abs(u - p))

        def path_ok(k, op):
            """every point of lane k's way on option op one a track may stand on"""
            z_end = op[2]
            n_ = max(2, int((z_end - zs0) / min(R.sx, R.sy)) + 1)
            cor = R.corridor.get(self.pad[k].pad_number, ())
            for t in range(n_ + 1):
                z = zs0 + (z_end - zs0) * t / n_
                u = xat(op, z)
                q = (cx + a * (z + r0), u) if not lat else (u, cy + c * (z + r0))
                pt = R.at(q)
                if (pt not in fr and pt not in cor) or pt in self.flat_front or (sup_ and not sup_clear(R.xy(pt), vneed)):
                    return False
            return True
        step_l = R.sx if lat else R.sy
        sites = [s_ for s_ in R.site_ok | set(R.site_nets) if not (s_[0] % m or s_[1] % m)]
        # (THE SUPPLY PINS' VIAS FIRST: a supply pin served outward has its via in front of the face -- its pattern
        # site; no lane's plan stands on it, a lane's way a via's bar off it, a lane's via a via and a clearance off it)
        sup_ = [R.xy(R.pat_site(R.ball[p.pad_number])) for p in R.geo['faces'][f] if R.way.get(p.pad_number) == 'out']

        def sup_clear(q, r):
            return all(math.hypot(q[0] - x_, q[1] - y_) >= r - 1e-9 for x_, y_ in sup_)

        opts = {}
        for k in ks:
            p = U((self.pad[k].global_x, self.pad[k].global_y))
            net = self.nid[k]
            cand = []
            # (its via: on a site in front of the face, the turn early or late -- none for a lane served on the pads'
            # layer, FRONT_FLAT)
            for s_ in sites:
                if not R._valid(s_, net) or self.flat_vban.get(s_, {net}) != {net}:
                    continue
                q = R.xy(s_)
                z, u = Z(q), U(q)
                sh = abs(u - p)
                if z <= zs0 or z > zb or sh > z - zs0 or (sup_ and not sup_clear(q, vv)):
                    continue
                for z1 in sorted({zs0, z - sh}):
                    cand.append((s_, u, z, z1, 1.0 + sh / 3.0 + z / 10.0, p))
            # (...or none: straight on out to the boundary, the turn early -- a lane that keeps its layer by order costs
            # nothing, another what a change of layer later costs)
            W_ = zb - zs0
            for t in range(-int(W_ / step_l), int(W_ / step_l) + 1):
                u = p + t * step_l
                cand.append((None, u, zb, zs0, (0.0 if k in self.keepers else LG.CHANGE + 1.0) + abs(u - p) / 3.0, p))
            o = [op for op in sorted(cand, key=lambda t: t[4]) if path_ok(k, op)][:80]
            opts[k] = o
            if not o:
                self.plan_why[f] = f'{k}: no way of its own ({len(cand)} tried)'
                return None

        def fits(k1, o1, k2, o2):
            """lane k1 (before k2 along the face) on o1, k2 on o2: in order and apart"""
            zs = sorted({zs0, o1[3], o2[3], o1[3] + abs(o1[1] - o1[5]), o2[3] + abs(o2[1] - o2[5]), min(o1[2], o2[2])})
            for z in zs:
                if zs0 <= z <= min(o1[2], o2[2]) and xat(o2, z) - xat(o1, z) < tt - 1e-9:
                    return False
            if o1[0] is not None and o2[0] is not None and math.hypot(o2[1] - o1[1], o2[2] - o1[2]) < vv - 1e-9:
                return False
            if o1[0] is not None and o2[2] > o1[2] and abs(xat(o2, o1[2]) - o1[1]) < vneed - 1e-9:
                return False
            if o2[0] is not None and o1[2] > o2[2] and abs(xat(o1, o2[2]) - o2[1]) < vneed - 1e-9:
                return False
            return True

        # (along the face, the least cost of each lane's option given the lane before it)
        best = [{j: (o[4], None) for j, o in enumerate(opts[ks[0]])}]
        for i in range(1, len(ks)):
            cur = {}
            for j, o in enumerate(opts[ks[i]]):
                bj = None
                for jp, (cp, back) in best[-1].items():
                    op = opts[ks[i - 1]][jp]
                    if not fits(ks[i - 1], op, ks[i], o):
                        continue
                    if back is not None and i >= 2:
                        o2 = opts[ks[i - 2]][back]
                        if o2[0] is not None and o[0] is not None and math.hypot(o[1] - o2[1], o[2] - o2[2]) < vv - 1e-9:
                            continue
                    if bj is None or cp + o[4] < bj[0]:
                        bj = (cp + o[4], jp)
                if bj is not None:
                    cur[j] = bj
            if not cur:
                self.plan_why[f] = f'{ks[i - 1]} then {ks[i]}: no two of their ways fit ({len(opts[ks[i - 1]])} x {len(opts[ks[i]])})'
                return None
            best.append(cur)
        j = min(best[-1], key=lambda j_: best[-1][j_][0])
        out = {}
        for i in range(len(ks) - 1, -1, -1):
            o = opts[ks[i]][j]
            # (the lane's way as planned: its points, every lattice step of it, its site last)
            pts, n_ = [], max(2, int((o[2] - zs0) / min(R.sx, R.sy)) + 1)
            for t in range(n_ + 1):
                z = zs0 + (o[2] - zs0) * t / n_
                u = xat(o, z)
                pts.append(R.at((cx + a * (z + r0), u) if not lat else (u, cy + c * (z + r0))))
            out[ks[i]] = (o[0], pts)
            j = best[i][j][1]
        return out

    # ---------------------------------------------------------------- the runs beyond the boundary
    def sweep_of(self, k, s):
        R = self.R
        return LG.sweep(R.P, s, self.run_tgt[k], self.run_cut[self.bus[k]])

    def in_place(self, k, L):
        """lane k is a planned lane and L its planned layer (its place's order is that layer's)"""
        return k in self.place and self.place[k][0] == L

    def disorder(self, sa, pa, sb, pb):
        """exits sa, sb (arrays broadcast) stand in the other order round the boundary than places pa, pb -- read the
        short way round between the two"""
        P, hP = self.R.P, self.R.P / 2
        de = ((np.asarray(sa, float) - sb + hP) % P) - hP
        dp = ((np.asarray(pa, float) - pb + hP) % P) - hP
        return (de * dp < 0) & (np.abs(de) > TIE) & (np.abs(dp) > TIE)

    def exits(self):
        """{lane: (layer, s, has a via)} of the lanes routed"""
        R, out = self.R, {}
        for k in self.lanes:
            r = R.routes.get(self.name[k])
            # (a way that ends short of the edge -- a lane's dive laid alone, lattice_plan -- is no lane out)
            if r is not None and r['exit'][1] in R.s:
                out[k] = (r['exit'][0], R.s[r['exit'][1]], 1 if r['via'] is not None else 0)
        return out

    def over_runs(self, L, on, s_all, d_all, among=False):
        """for each run (s, d) of S_ALL, D_ALL on layer L: whether the room in front does not hold it -- at some place of it the runs ON the layer, [(s, d)], and it are
        more than the room holds (AMONG: it is one of them). lane_runs.rs"""
        return _rt.runs_over(self.R.P, TIE, self.s_sorted, self.cap_sorted[L], on, np.asarray(s_all, float), np.asarray(d_all, float), among)

    def run_price(self, L):
        """a mm of a run beyond the boundary the room cannot hold, on L: what a mm inside the lattice costs there"""
        R = self.R
        return self.step_mm + (R.dear.get(L, 0.0) / R.m) / min(R.sx, R.sy)

    # ---------------------------------------------------------------- a lane's exit's price
    def make_exit(self, k):
        """what it costs lane k to leave the lattice, as the other lanes' exits stand: cost(L, p) at the edge point p of layer L, cost.table(L) at all of them (R.s_row's order)"""
        R, E = self.R, self.exits()
        P, hP, s_all = R.P, R.P / 2, R.s_row
        oth = [(j, E[j]) for j in self.lanes if j != k and j in E]
        if k not in self._straight:
            d_k = LG.sweep(P, s_all, self.run_tgt[k], self.run_cut[self.bus[k]])
            base = LG.ALIGN_MM * np.abs(((s_all - self.tgt[k] + hP) % P) - hP)
            self._straight[k] = d_k, base + np.where(np.abs(((s_all - self.far[k] + hP) % P) - hP) < P / 8, 100.0, 0.0)
        d_k, base = self._straight[k]
        tables = {}

        def on_layer(L):
            """...of the lanes out on L alone"""
            same = [(j, e[1]) for j, e in oth if e[0] == L]
            key = (k, L, tuple(same))
            had = self.EXIT_MEMO.get(key)
            if had is not None:
                return had
            if len(self.EXIT_MEMO) > 4000:
                self.EXIT_MEMO.clear()
            c = base.copy()
            if self.want[k] is not None and L != self.want[k]:
                c += LG.CHANGE
            if self.in_place(k, L):
                # (THE ORDER ALONE between two lanes at places of one layer: crossing where their exits stand in the
                # other order than their places)
                mates = [(j, s) for j, s in same if self.in_place(j, L)]
                same = [(j, s) for j, s in same if not self.in_place(j, L)]
                if mates:
                    x2 = self.disorder(s_all[:, None], self.place[k][1], np.array([s for _j, s in mates])[None, :],
                                       np.array([self.place[j][1] for j, _s in mates])[None, :])
                    c += LG.CROSS * x2.sum(axis=1)
                    if SHORT:
                        sh2 = np.array([self.short[j] for j, _s in mates])
                        c += FL.TIGHT * (x2.sum(axis=1) if self.short[k] else (x2 & sh2[None, :]).sum(axis=1))
            if same:
                x = self.against(k, same)[:, 0]
                c += LG.CROSS * x.sum(axis=0)
                if SHORT:
                    sh = np.array([self.short[j] for j, _s in same])
                    c += FL.TIGHT * (x.sum(axis=0) if self.short[k] else x[sh].sum(axis=0))
            ov = self.over_runs(L, [(s, self.sweep_of(j, s)) for j, s in same], s_all, d_k)
            c += np.where(ov, ROOM_RIGID + (self.run_price(L) - LG.ALIGN_MM) * np.abs(d_k), 0.0)
            self.EXIT_MEMO[key] = c
            return c

        def table(L):
            if L in tables:
                return tables[L]
            c = on_layer(L).copy()
            # (THE OTHER BUSES' LANES IT WOULD MEET round the boundary, as lattice_group prices them: FL.MEET each;
            # on its layer with the exits near, FL.TIGHT more; on the pads' layer where neither has a via, FL.FRONT2)
            ob = [(j, e) for j, e in oth if self.bus[j] != self.bus[k]]
            if ob:
                if None not in tables:
                    its = self.against(k, [(j, e[1]) for j, e in ob])
                    tables[None] = its[:, 1].sum(axis=0), its[:, 2]
                met, nr = tables[None]
                c += FL.MEET * met + FL.TIGHT * nr[[e[0] == L for _j, e in ob]].sum(axis=0)
                if L == R.pad_layer:
                    c += (FL.FRONT2 - FL.TIGHT) * nr[[e[0] == L and not e[2] for _j, e in ob]].sum(axis=0)
            if self.pairs:
                c += self.pair_price(k, L, dict(oth))
            lim = self.only.get(k) if self.only.get(k) is not None else self.hold.get(k)
            if lim is not None and L != lim:
                c += 200.0
            tables[L] = c
            return c

        def cost(L, p):
            return float(table(L)[R.at[p]])
        cost.table = table
        return cost

    def against(self, k, those):
        """lane k's run from each edge point (R.s_row's order) against each of THOSE, [(another lane, where round the boundary it is out)]: 0 or 1, whether the two
        cross on one layer, meet round the boundary, and meet with their exits near -- [the lane, those three, the edge point]. Kept: a lane out at a place is
        asked about again and again while others are moved"""
        R, new = self.R, [q for q, (j, s) in enumerate(those) if (k, j, s) not in self._against]
        if new:
            if len(self._against) > 20000:
                self._against.clear()
                new = range(len(those))
            s_all, d_k = R.s_row, self._straight[k][0]
            sb, db, rb = (np.array(its) for its in zip(*((s, self.sweep_of(j, s), self.rho[j]) for j, s in (those[q] for q in new))))
            x = runs_cross(R.P, s_all, d_k, np.full(len(s_all), self.rho[k]), sb, db, rb, self.lane_w)
            mt = LG.meets(R.P, s_all, d_k, sb, db, TIE)
            its = np.stack([x, mt, mt & LG.near(R.P, s_all, sb, NEAR_EXITS)]).astype(np.uint8)
            self._against.update(((k, *those[q]), its[:, :, i].copy()) for i, q in enumerate(new))
        return np.array([self._against[(k, j, s)] for j, s in those])

    # ---------------------------------------------------------------- the state's worth
    def est(self):
        R = self.R
        E = self.exits()
        miss = sum(1 for k in self.lanes if k not in E)
        lost = sum(1 for key in R.others if key not in R.routes and key not in getattr(R, 'walled0', ()))
        v, fine = 0.0, 0.0
        P, hP = R.P, R.P / 2
        ks = [k for k in self.lanes if k in E]
        for k in ks:
            e = E[k]
            v += e[2] + (1 if self.want[k] is not None and e[0] != self.want[k] else 0)
            fine += LG.ALIGN_MM * abs(((e[1] - self.tgt[k] + hP) % P) - hP) + R.step * len(R.routes[self.name[k]]['pts'])
        x = 0
        if len(ks) > 1:
            s_ = np.array([E[k][1] for k in ks])
            d_ = np.array([self.sweep_of(k, E[k][1]) for k in ks])
            r_ = np.array([self.rho[k] for k in ks])
            l_ = np.array([self.lay_ix[E[k][0]] for k in ks])
            b_ = np.array([self.bus[k] for k in ks])
            xm = runs_cross(P, s_, d_, r_, s_, d_, r_, self.lane_w)
            xm = xm & (l_[:, None] == l_[None, :])
            if self.place:
                pl_ = np.array([self.in_place(k, E[k][0]) for k in ks])
                both = pl_[:, None] & pl_[None, :] & (l_[:, None] == l_[None, :])
                pp_ = np.array([self.place[k][1] if k in self.place else 0.0 for k in ks])
                xm = (xm & ~both) | (both & self.disorder(s_[:, None], pp_[:, None], s_[None, :], pp_[None, :]))
            ii, jj = np.nonzero(np.triu(xm, 1))
            edges = list(zip(ii.tolist(), jj.tolist()))
            x = len(edges)
            cover, es = 0, list(edges)
            while es:
                top = collections.Counter(n_ for ed in es for n_ in ed).most_common(1)[0][0]
                es = [ed for ed in es if top not in ed]
                cover += 1
            v += 2 * cover
            if SHORT:
                v += FL.TIGHT * sum(1 for a_, b2 in edges if self.short[ks[a_]] or self.short[ks[b2]])
            if len(set(b_.tolist())) > 1:
                mt = np.triu(LG.meets(P, s_, d_, s_, d_, TIE) & (b_[:, None] != b_[None, :]), 1)
                nr = mt & LG.near(P, s_, s_, NEAR_EXITS) & (l_[:, None] == l_[None, :])
                rg = np.array([E[k][0] == R.pad_layer and not E[k][2] for k in ks])
                v += FL.MEET * int(mt.sum()) + FL.TIGHT * int(nr.sum()) + (FL.FRONT2 - FL.TIGHT) * int((nr & rg[:, None] & rg[None, :]).sum())
            # (the runs the room in front cannot hold)
            for L in sorted(set(E[k][0] for k in ks)):
                on = [i_ for i_, k in enumerate(ks) if E[k][0] == L]
                # (each run against the others: within its own stretch the coverage less itself)
                ov = self.over_runs(L, [(s_[i_], d_[i_]) for i_ in on], s_[on], d_[on], among=True)
                for i_, o_ in zip(on, ov):
                    if o_:
                        v += ROOM_RIGID + (self.run_price(L) - LG.ALIGN_MM) * abs(d_[i_])
        if self.pairs:
            # (A PAIR NOT AS A PAIR SHOULD BE at the boundary: what must not be, after a lane with no way; laid apart inside
            # it, PAIR_APART in vias)
            # (two adjacent on one layer in the other order -- legs that must cross and found no way to, inside -- are
            # less than two apart: the route after crosses them where it can)
            # (a pair with a leg not out is the worst a pair can stand: worse than its two legs out but not as a pair, so
            # a lane's no way is never moved onto a pair's leg to spare the pair being read)
            bad = sum(0 if st_ is None else 1 if st_.startswith(('in the other order', 'on another layer')) else 3 if st_ == 'a leg not out'
                      else 2 for st_ in (self.pair_state(key, E) for key in self.pairs))
            v += PAIR_APART * sum(1 for key in self.pairs if key[0] in E and key[1] in E and self.name[key[0]] not in self.together)
            return (miss + lost, bad, round(v, 6), x, round(fine, 6))
        return (miss + lost, round(v, 6), x, round(fine, 6))

    # ---------------------------------------------------------------- laying
    def escape(self, key):
        R = self.R
        net, pds = R.others[key]
        forbid = set(self.forbid_all)
        t_ = self.rail_tgt.get(key)
        hP = R.P / 2
        # (a rail's way out: as near its cap's place round the boundary as the alignment prices a lane's)
        ex_ = (lambda L, p: LG.ALIGN_MM * abs(((R.s[p] - t_ + hP) % R.P) - hP)) if t_ is not None else (lambda L, p: 0.0)
        for _ in range(4):
            best = None
            for pad in pds:
                b_ = R.ball[pad.pad_number]
                own_ = np.array(sorted(q[0] * R.nj + q[1] for q, bb in R.own.items() if bb == b_), dtype=np.int64)
                r = self.route_k(key, pad, net, R.inner, ex_, forbid - {q for q, bb in R.own.items() if bb == b_}, open_idx=own_)
                if r is not None and (best is None or r['cost'] < best['cost']):
                    best = r
            if best is None:
                return False
            hold = self.held_by(best)
            FL.put(R, key, best)
            ok_, cut = FL.settle(R, hold)
            if ok_:
                return True
            FL.rip(R, key)
            forbid |= {p for _L, p in best['pts'][1:]} & (hold | {q_ for h_ in hold | cut for q_ in FL.around(R, h_)})
            if best['via'] is not None:
                forbid.add(best['via'])
        return False

    def read_rail_runs(self, pcb, plane_nets):
        """key -> (net, the pin its way starts from, the pad elsewhere it heads for): each run of a rail's pins side by
        side along a face -- a supply net with no pour, not the exposed pad's -- one way; none for a pin whose way out the
        board carries already"""
        R, out = self.R, {}
        self._run_pins = {}
        ep_ = R.geo['ep']
        for f, ps in R.geo['faces'].items():
            runs_, cur = [], []
            for p in ps:
                rail = p.net_id and p.net_id in R.supply_nets and p.net_id not in plane_nets \
                    and not (ep_ is not None and p.net_id == ep_.net_id) and R.way.get(p.pad_number) in ('in', 'out') \
                    and p.pad_number not in R.finished
                if rail and cur and cur[-1].net_id == p.net_id:
                    cur.append(p)
                    continue
                if cur:
                    runs_.append(cur)
                cur = [p] if rail else []
            if cur:
                runs_.append(cur)
            for run in runs_:
                oth = RE.lane_dest_pads(pcb, self.ref, run[0].net_id)
                if not oth:
                    continue
                p, q = min(((p_, q_) for p_ in run for q_ in oth),
                           key=lambda t: (math.hypot(t[0].global_x - t[1].global_x, t[0].global_y - t[1].global_y), t[0].pad_number))
                out[f'#{p.net_id}.{p.pad_number}'] = (p.net_id, p, q)
                self._run_pins[p.pad_number] = [p_.pad_number for p_ in run]
        return out

    def route_k(self, name, pad, net, inn, exit_cost, forbid, push=False, keep=(), k=None, open_idx=None):
        """lattice_ends.route for lane k (None: another net's way), with the fan sites of the lanes not laid yet kept
        from it beneath the pads' layer (HOLD_UNLAID_SITES), and `open_idx` -- points only the way's own pin keeps a
        track off -- open to it.
        ASKED ONCE: the route is a function of the state -- every way laid (its points and via), the sites kept, the pairs
        laid together -- and of the asking (the way, its lane, the layers, the points forbidden, push, the ways kept, the
        points opened; its exit's price is the lane's, read off the state and its layer asked: make_exit): an asking
        that repeats one on the same state is answered as it was (more than half of a part's do in the passes after the
        first). Counted as asked all the same (N_ROUTE)."""
        key = self._route_key(name, pad, inn, forbid, push, keep, k, open_idx)
        got = self._routed.get(key, self)
        if got is not self:
            FL.N_ROUTE[0] += 1
            return None if got is None else {'cost': got[0], 'pts': list(got[1]), 'via': got[2], 'exit': got[3]}
        r = self._route_k(name, pad, net, inn, exit_cost, forbid, push=push, keep=keep, k=k, open_idx=open_idx)
        self._routed[key] = None if r is None else (r['cost'], tuple(r['pts']), r['via'], r['exit'])
        return r

    def held_by(self, r):
        """lattice_ends.held_by for way `r`: the kept sites it stands on or beside -- on a row part's lattice (no via
        drawn beside a track: R.tight off) a function of the way and of which sites are kept alone, kept by the two:
        a do that asks a route again asks this again too"""
        R = self.R
        if R.tight:
            return FL.held_by(R, r)
        ks = frozenset(R.resv.match)
        key = (self._canon.setdefault(ks, ks), tuple(r['pts']), r['via'])
        got = self._held.get(key)
        if got is None:
            got = self._held[key] = frozenset(FL.held_by(R, r))
        return set(got)

    def _route_key(self, name, pad, inn, forbid, push, keep, k, open_idx):
        """the state and the asking route_k's answer is a function of, as one hashable key (its parts interned: one copy
        of each way and each forbidden set however often they recur)"""
        R, canon = self.R, self._canon
        ways = []
        for n_, r in R.routes.items():
            if 'way' not in r:              # (a number for each way, the same for the same: a way once laid is not changed)
                r['way'] = self._ways.setdefault((n_, tuple(r['pts']), r['via']), len(self._ways))
            ways.append(r['way'])
        ways.sort()
        fb = frozenset(forbid)
        fb = canon.setdefault(fb, fb)
        return (tuple(ways), tuple(sorted(R.resv.match.items())), tuple(sorted(R.coupled.items())) if R.coupled else (),
                tuple(sorted(self.together)), self.unpin, tuple(sorted(self.tube_for.items())),
                name, pad.pad_number, tuple(inn), fb, bool(push), tuple(keep), k,
                None if open_idx is None else tuple(open_idx.tolist()), self.only.get(k) if k is not None else None)

    def _route_k(self, name, pad, net, inn, exit_cost, forbid, push=False, keep=(), k=None, open_idx=None):
        """route_k's asking, answered"""
        R = self.R
        # (a pair laid together is moved by no other lane; a pair's second leg moves not its first, and keeps to its tube)
        if (self.together and not self.unpin) or self.tube_for:
            pin_ = (set() if self.unpin else set(self.together)) | {self.name[a_] for a_ in self.tube_for.values()}
            keep = tuple(keep) + tuple(sorted(n_ for n_ in pin_ if n_ != name and n_ in R.routes and n_ not in keep))
        tube = self.tube_mask(k) if k is not None and k in self.tube_for and self.name[self.tube_for[k]] in R.routes else None
        # (each point a track of this way would take an unlaid lane's fan site from -- a lane that will dive, not one
        # kept on the pads' layer by order)
        unlaid = tuple(j for j, z_ in self.site_zone.items() if z_ and j != k and j not in self.keepers and self.name[j] not in R.routes) \
            if HOLD_UNLAID_SITES else ()
        pl, lay = R.pad_layer, [R.pad_layer] + list(inn)
        # (what each exit costs, a layer at a time, where it is read off a table: then the search goes only where a way as cheap as the best can go)
        prices = (self.edge_ix, [exit_cost.table(L) for L in lay]) if hasattr(exit_cost, 'table') else None
        if open_idx is None and not unlaid and tube is None and self.flat_idx is None:
            return FL.route(R, name, pad, net, self.layers, R.pad_layer, inn, exit_cost, forbid, push=push, keep=keep, prices=prices)
        FL.N_ROUTE[0] += 1
        ball = R.ball[pad.pad_number]
        dear = getattr(R, 'dear', None) or {}
        lr = FL._route_static(R, list(dict.fromkeys(list(self.layers) + lay)))
        vc = lr['via'].get(net)
        if vc is None:
            vc = lr['via'][net] = np.zeros(R.ni * R.nj, np.uint8)
        free = dict(self._open_to(lr['free'], unlaid, tuple(inn)))
        if open_idx is not None and len(open_idx):
            free[pl] = free[pl].copy()
            free[pl][open_idx] = 1
        valid = R.valid
        if tube is not None:
            for L in lay:
                free[L] = free[L] & tube
            vb = self.beside_via(k)
            if vb is not None:
                # (its via beside its mate's: asked afresh, not the net's cache)
                valid, vc = (lambda s_, n_: R.valid(s_, n_) and vb(s_)), np.zeros(R.ni * R.nj, np.uint8)
        got = R.lat.route(R.ver, R.occ, R.vias, ball, lay, list(self.layers), free, lr['cut'], lr['pat'], vc, valid, net,
                          R.resv.match, forbid, keep, name, push, R.step,
                          [dear.get(L, 0.0) / R.m for L in lay], FL.RING / R.m, FL.SOFT, FL.RIP, FL.SITEC, FL.VIA, FL.INPAD, FL.PAT,
                          FL.pat_site(R, ball), FL.VIA_BESIDE, exit_cost, prices)
        if got is None:
            return None
        cost, pts, via, (xl, xi, xj) = got
        return {'cost': cost, 'pts': [(lay[li], (i, j)) for li, i, j in pts], 'via': via, 'exit': (lay[xl], (xi, xj))}

    def _open_to(self, free, unlaid, inn):
        """FREE, each layer's points that a track may stand on, without the fan sites of the lanes UNLAID on the layers INN and, on the pads' layer, without the fronts of the
        pins served there (FRONT_FLAT: closed to every way). Kept for the last few: a lane is asked of the same again while others move"""
        if self._opened.get((unlaid, inn), (None,))[0] is not free:
            while len(self._opened) > 8:
                self._opened.pop(next(iter(self._opened)))
            out, pl = dict(free), self.R.pad_layer
            at = [q[0] * self.R.nj + q[1] for j in unlaid for q in self.site_zone[j]]
            for L, its in [(L, at) for L in inn if at] + ([(pl, self.flat_idx)] if self.flat_idx is not None else []):
                out[L] = out[L].copy()
                out[L][its] = 0
            self._opened[unlaid, inn] = free, out
        return self._opened[unlaid, inn][1]

    def forbid_of(self, k):
        """the points lane k may not stand on: the other lanes' corridors and held starts and ways (forbid0), and its mate's
        front while it is laid as its pair's first leg (lay_pair)"""
        m_ = self.front_for.get(k)
        if (k, m_) not in self._forbid:         # (one set of them, asked again and again: its hash is taken once)
            self._forbid[k, m_] = frozenset(self.forbid0[k] if m_ is None else self.forbid0[k] | self.front(m_))
        return self._forbid[k, m_]

    def front(self, k):
        """lane k's FRONT: the lattice's points within a track and a clearance (less a step) of the way straight out of its
        pin to the boundary"""
        R, memo = self.R, self._front
        if k not in memo:
            b = R.ball[self.pad[k].pad_number]
            d = RE._NRM[R.pin_face[self.pad[k].pad_number]]
            pts, p = [], b
            while 0 <= p[0] < R.ni and 0 <= p[1] < R.nj:
                pts.append(p)
                p = (p[0] + d[0], p[1] + d[1])
            tt = max(self.rules['fan_track'], self.rules['track']) + self.rules['clearance']
            memo[k] = self.near_pts(pts, tt - max(R.sx, R.sy)) - self.corr[k]
        return memo[k]

    def do(self, k, deep=0, inn=None):
        """lane k laid again: its cheapest way, the lanes it stands on moved and laid
        again after it, every change through the one gate (FL.settle) -- True where it is out"""
        R = self.R
        name = self.name[k]
        old = FL.rip(R, name)
        forbid = self.forbid_of(k)
        ballp = R.ball[self.pad[k].pad_number]
        inn = R.inner if inn is None else inn
        budget = self.budget
        for attempt in range(8):
            push = attempt >= 5 and deep <= 1 and budget[0] > 0
            r = self.route_k(name, self.pad[k], self.nid[k], inn, self.make_exit(k), forbid, push=push, k=k)
            if r is None and attempt < 5 and deep <= 1 and budget[0] > 0:
                forbid = self.forbid_of(k)
                r = self.route_k(name, self.pad[k], self.nid[k], inn, self.make_exit(k), forbid, push=True, k=k)
            if r is None:
                break
            if attempt == 0 and not push and deep == 0 and budget[0] > 0 and self.want[k] is not None and r['exit'][0] != self.want[k]:
                r2 = self.route_k(name, self.pad[k], self.nid[k], inn, self.make_exit(k), forbid, push=True, k=k)
                if r2 is not None and r2['exit'][0] == self.want[k] and r2['cost'] < r['cost'] - 0.5:
                    r = r2
            if k in self.tube_for and not push and budget[0] > 0 and r['cost'] >= PAIR_X:
                # (a pair's second leg kept from its mate's side by another lane: that lane pushed aside -- lattice_ends')
                r2 = self.route_k(name, self.pad[k], self.nid[k], inn, self.make_exit(k), forbid, push=True, k=k)
                if r2 is not None and r2['cost'] < r['cost'] - 1.0:
                    r = r2
            mv = FL.moved_by(R, name, r, self.layers)
            if any(v_[0] != '#' for v_ in mv):
                budget[0] -= 1
            sn_ = FL.state(R)
            olds = {m_: FL.rip(R, m_) for m_ in mv}
            used = {p for _L, p in r['pts']} | ({r['via']} if r['via'] is not None else set())
            hold = self.held_by(r)
            FL.put(R, name, r)
            ok, cut = FL.settle(R, hold)
            if cut:
                hold = hold | {q_ for b_ in cut for q_ in FL.around(R, b_)}
            if ok:
                for m_ in sorted(mv, key=lambda v: (v[0] == '#', v)):
                    if not (self.escape(m_) if m_[0] == '#' else self.do(self.key_of[m_], deep + 1)):
                        ok = False
                        break
            if ok:
                return True
            FL.restore(R, sn_)
            clash = {p for o_ in olds.values() if o_ for _L, p in o_['pts'][1:]} | {o_['via'] for o_ in olds.values() if o_ and o_['via']}
            beside = {q_ for h_ in hold for q_ in FL.beside_site(R, h_)}
            forbid |= ((used & (hold | beside | clash)) - {ballp}) or ({r['via']} if r['via'] is not None else used - {ballp})
        if old is not None:
            FL.put(R, name, old)
        return False

    def lay(self, start=0, passes=4):
        """every lane laid from the array as prepared, in the order of start `start` (STARTS), then again in passes
        while one moves, then the lanes not out repaired; the state's worth"""
        R = self.R
        self.budget = [600]
        if start == 0:
            order = list(self.lanes)
        elif start in (1, 2):
            order = list(self.round_) if start == 1 else list(reversed(self.round_))
        elif start == 3:
            order = sorted(self.lanes, key=lambda k: (self.tgt[k], k))
        elif start == 4:
            order = [k for k in self.round_ if k not in self.keepers] + [k for k in self.round_ if k in self.keepers]
        self.order = order
        n0 = FL.N_ROUTE[0]
        # (the other nets' ways first -- a rail's to its cap -- on the bare array)
        self._tick(0.0, 'laying: the rails\' ways first')
        self.walled0 = R.walled0 = [key for key in sorted(R.others) if key not in R.routes and not self.escape(key)]
        for i_, k in enumerate(order):
            self._tick(PROG_LAY[0] * i_ / len(order), 'laying', f'lanes {i_}/{len(order)}')
            if self.name[k] not in R.routes:
                self.relay(k)
        hist = [self.est()]
        for _p in range(passes):
            moved = 0
            for i_, k in enumerate(order):
                self._tick(PROG_LAY[0] + (PROG_LAY[1] - PROG_LAY[0]) * (_p + i_ / len(order)) / passes,
                           f'pass {_p + 1}/{passes}', f'lanes {i_}/{len(order)}')
                if k in self.mate and k != self.pair_key(k)[0]:
                    continue                # (a pair laid again once, both legs, at its P)
                before = R.routes.get(self.name[k])
                was, sn = self.est(), self.snap()
                self.relay(k)
                if self.est() > was:
                    self.back(sn)
                after = R.routes.get(self.name[k])
                moved += after is not before and (before is None or after is None or after['pts'] != before['pts'])
            hist.append(self.est())
            if not moved:
                break
        # (the last repairs: a lane still in forced through the others, which are laid again)
        for _rnd in range(3):
            gone = [k for k in self.lanes if self.name[k] not in R.routes]
            if not gone:
                break
            self._tick(PROG_LAY[1] + (PROG_LAY[2] - PROG_LAY[1]) * _rnd / 3, f'repair {_rnd + 1}/3',
                       f'{len(gone)} lane(s) not out')
            self.budget[0] = 300
            kept, queue = set(), list(gone)
            for _it in range(60):
                if not queue:
                    break
                self._tick(PROG_LAY[1] + (PROG_LAY[2] - PROG_LAY[1]) * (_rnd + _it / 60) / 3, f'repair {_rnd + 1}/3',
                           f'{len(gone)} lane(s) not out, try {_it + 1}')
                k = queue.pop(0)
                if self.relay(k):
                    continue
                name = self.name[k]
                r = self.route_k(name, self.pad[k], self.nid[k], R.inner, self.make_exit(k), self.forbid_of(k), push=True,
                                 keep=kept, k=k)
                if r is None and self.together:
                    # (...through a pair laid together too, where nothing else lets it out: the pair laid again after it)
                    self.unpin = True
                    try:
                        r = self.route_k(name, self.pad[k], self.nid[k], R.inner, self.make_exit(k), self.forbid_of(k), push=True,
                                         keep=kept, k=k)
                    finally:
                        self.unpin = False
                if r is None:
                    continue
                mv = FL.moved_by(R, name, r, self.layers)
                mv |= {self.name[self.mate[self.key_of[m_]]] for m_ in mv if m_[0] != '#' and self.key_of[m_] in self.mate}
                for m_ in mv:
                    self.together.discard(m_)
                    FL.rip(R, m_)
                hold = self.held_by(r)
                FL.put(R, name, r)
                if not FL.settle(R, hold)[0]:
                    FL.rip(R, name)
                    for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                        if m_[0] != '#' and self.key_of[m_] in self.mate and m_ in R.routes:
                            continue            # (a pair's leg laid with its mate already)
                        (self.escape(m_) if m_[0] == '#' else self.relay(self.key_of[m_]))
                    continue
                kept.add(name)
                for m_ in sorted(mv, key=lambda v_: (v_[0] == '#', v_)):
                    if m_[0] == '#':
                        self.escape(m_)
                    elif self.key_of[m_] in self.mate and m_ in R.routes:
                        continue
                    elif not self.relay(self.key_of[m_]):
                        queue.append(self.key_of[m_])
        # (A LANE STILL IN, ITS NEIGHBOURHOOD LAID AGAIN WITH IT FIRST: the lanes near its ball taken off, it laid, then
        # they -- kept where the state is worth more)
        for rnd in range(3):
            bad = [k for k in self.lanes if self.name[k] not in R.routes]
            if not bad:
                break
            for i_, k in enumerate(bad):
                self._tick(PROG_LAY[2] + (1.0 - PROG_LAY[2]) * (rnd + i_ / len(bad)) / 3,
                           f'lanes not out laid with their neighbours, round {rnd + 1}/3', f'lanes {i_}/{len(bad)}')
                if self.name[k] in R.routes:
                    continue
                was, sn = self.est(), self.snap()
                b_ = R.ball[self.pad[k].pad_number]
                rad = (6 + 4 * rnd) * R.m
                near_ = [j for j in self.lanes if j != k and self.name[j] in R.routes and any(
                    abs(p_[0] - b_[0]) <= rad and abs(p_[1] - b_[1]) <= rad for _L, p_ in R.routes[self.name[j]]['pts'])]
                # (a pair's leg taken off with its mate)
                near_ += sorted({self.mate[j] for j in near_ if j in self.mate} - set(near_) - {k})
                for j in near_:
                    self.together.discard(self.name[j])
                    FL.rip(R, self.name[j])
                self.budget[0] = 300
                self.relay(k)
                for j in sorted(near_, key=lambda j_: (-min(abs(R.ball[self.pad[j_].pad_number][0] - b_[0]), 99), j_)):
                    if j not in self.mate or self.name[j] not in R.routes:
                        self.relay(j)
                if not self.est() < was:
                    self.back(sn)
        if self.pairs:
            self.pair_fix(quick=True)
        hist.append(self.est())
        self.hist = hist
        self.work = FL.N_ROUTE[0] - n0
        return hist[-1]

    def solve(self, starts=None, passes=4):
        """every start laid from the array as prepared, the best by its worth kept (lattice_group's starts, one process)"""
        base = self.snap()
        best = None
        self.by_start = {}
        names = STARTS
        sts = list(range(len(names)) if starts is None else starts)
        for i_, st in enumerate(sts):
            w_ = (1.0 - PROG_PREP - PROG_PAIRS) / len(sts)
            self._share, self._stage = (PROG_PREP + w_ * i_, PROG_PREP + w_ * (i_ + 1)), f'start {i_ + 1}/{len(sts)}: '
            self.back(base)
            t0 = time.time()
            w = self.lay(st, passes)
            self.by_start[st] = (w, time.time() - t0, self.work, list(self.hist))
            self.log(f'  start {st} ({names[st]}): (no way, vias-worth, crossings, fine) {w}  hist {[h[:3] for h in self.hist]}  '
                     f'{self.work} routes  [{time.time() - t0:.1f} s]')
            if best is None or w < best[0]:
                best = (w, st, self.snap())
        self.back(best[2])
        self.start = best[1]
        if self.pairs:
            # (the pairs not as pairs, on the best start's state: laid again together -- pair_fix)
            self._share, self._stage = (1.0 - PROG_PAIRS, 1.0), ''
            self._tick(0.0, 'pairs laid again together')
            self.budget = [600]
            self.pair_fix()
            return self.est()
        return best[0]

    # ---------------------------------------------------------------- the reading
    def grade(self):
        """the reading (read) against the rays to the destinations, whatever the lanes were headed for -- and, where the
        plan's places were the targets, how the lanes stand against them: 'places' {planned, on_layer, at_place (on its
        layer, within a lane's pitch of its place), out_of_order (pairs of planned lanes on their own layer whose exits
        stand in the other order than their places)}"""
        R = self.R
        mine = (self.tgt, self.want, self.cut, self.run_tgt, self.run_cut)
        self.tgt, self.want, self.cut, self.run_tgt, self.run_cut = self.tgt_ray, self.want_ray, self.cut_ray, self.tgt_ray, self.cut_ray
        try:
            out = self.read()
        finally:
            self.tgt, self.want, self.cut, self.run_tgt, self.run_cut = mine
        if self.place:
            E, hP = self.exits(), R.P / 2
            off = {k: ((E[k][1] - s_ + hP) % R.P) - hP for k, (L, s_) in self.place.items() if k in E and E[k][0] == L}
            ks = sorted(off)
            bad = 0
            for a_, k in enumerate(ks):
                for j in ks[a_ + 1:]:
                    if self.place[k][0] != self.place[j][0]:
                        continue
                    ds = ((self.place[j][1] - self.place[k][1] + hP) % R.P) - hP
                    de = ((E[j][1] - E[k][1] + hP) % R.P) - hP
                    bad += ds * de < 0
            kinds = collections.Counter()
            for L, v in out['layers'].items():
                for a_, b_ in v['pairs_all']:
                    kinds[('planned' if self.in_place(a_, L) else 'free') + '-' + ('planned' if self.in_place(b_, L) else 'free')] += 1
            xk = dict(both=kinds['planned-planned'], one=kinds['planned-free'] + kinds['free-planned'], none=kinds['free-free'])
            out['at_place_lanes'] = sorted(k for k, v in off.items() if abs(v) <= self.lane_w + 1e-9)
            out['places'] = dict(cross_kinds=xk, planned=len(self.place), laid=sum(1 for k in self.place if k in E), on_layer=len(off),
                                 at_place=sum(1 for v in off.values() if abs(v) <= self.lane_w + 1e-9), out_of_order=int(bad),
                                 free=len(self.lanes) - len(self.place), by_layer={L: sum(1 for v in self.place.values() if v[0] == L) for L in self.lays},
                                 lanes={k: [self.place[k][0], round(self.place[k][1], 3), E[k][0] if k in E else None, round(E[k][1], 3) if k in E else None] for k in sorted(self.place)})
        return out

    def read(self):
        """what the plan delivers: lanes with no way, vias, each layer's runs per bus round the boundary, the crossings
        left beyond it (this module's test, the interleave test alone, the order alone), lanes under the part, the
        supply pins' service"""
        R = self.R
        E = self.exits()
        P = R.P
        out = {'no_way': sorted(k for k in self.lanes if k not in E)}
        out['vias'] = sum(e[2] for e in E.values())
        out['changes'] = sum(1 for k, e in E.items() if self.want[k] is not None and e[0] != self.want[k])
        per = {}
        for L in self.lays:
            ks = sorted((e[1], k) for k, e in E.items() if e[0] == L)
            if not ks:
                continue
            labs = [self.bus[k] for _s, k in ks]
            runs = collections.Counter()
            for t_, b_ in enumerate(labs):
                if b_ != labs[t_ - 1]:
                    runs[b_] += 1
            if len(set(labs)) == 1:
                runs[labs[0]] = 1
            kk = [k for _s, k in ks]
            s_ = np.array([E[k][1] for k in kk])
            d_ = np.array([self.sweep_of(k, E[k][1]) for k in kk])
            r_ = np.array([self.rho[k] for k in kk])
            xm = np.triu(runs_cross(P, s_, d_, r_, s_, d_, r_, self.lane_w), 1)
            xi = np.triu(interleaved(P, s_[:, None], d_[:, None], s_[None, :], d_[None, :]), 1)
            per[L] = {'n': len(ks), 'seq': ''.join('AB'[b_] if b_ < 2 else str(b_) for b_ in labs), 'runs': dict(runs),
                      'cross': int(xm.sum()), 'cross_interleave': int(xi.sum()),
                      'pairs': [(kk[a], kk[b]) for a, b in zip(*np.nonzero(xm))][:12],
                      'pairs_all': [(kk[a], kk[b]) for a, b in zip(*np.nonzero(xm))]}
        out['layers'] = per
        out['cross'] = sum(v['cross'] for v in per.values())
        out['cross_interleave'] = sum(v['cross_interleave'] for v in per.values())
        out['runs_max'] = max((max(v['runs'].values()) for v in per.values()), default=0)
        # (under the part: a lane's point off the pads' layer inside the pins' rectangle)
        g = R.geo
        hx = max([g['r_in'][f] for f in 'WE' if f in g['r_in']] or [0.0])
        hy = max([g['r_in'][f] for f in 'NS' if f in g['r_in']] or [0.0])
        under = []
        for k in E:
            r = R.routes[self.name[k]]
            if any(L != R.pad_layer and abs(R.xy(p)[0] - R.c[0]) < hx and abs(R.xy(p)[1] - R.c[1]) < hy for L, p in r['pts']):
                under.append(k)
        out['under'] = sorted(under)
        vnet, own, left = FL.serve(R)
        num = {R.ball[p.pad_number]: p.pad_number for p in R.pads}
        how = collections.Counter()
        for b, t in own.items():
            how['via' if R.is_site(b, t) else 'strap'] += 1
        out['supply'] = {'balls': len(R.sup), 'vias': len(vnet), 'served_by': dict(how), 'left': sorted(num[b] for b in left),
                         'bare_cut_off': sorted(num[b] for b in R.un0), 'ways': dict(collections.Counter(R.way.values())),
                         'already_served': sorted(R.served), 'cut_off_by_lanes': sorted(num[b] for b in FL.unserved(R) - R.un0)}
        # (the lanes with no way whose fan site another lane's copper took: a track a via's bar off it, a via a via and a
        # clearance off it -- on which layer)
        took = {}
        vneed = self.rules['via_size'] / 2 + self.rules['clearance'] + max(self.rules['fan_track'], self.rules['track']) / 2
        for k in out['no_way']:
            s_ = self.fan_site.get(k)
            if s_ is None:
                continue
            q0 = R.xy(s_)
            hit = set()
            for L, occ in R.occ.items():
                for p_, o in occ.items():
                    if o != self.name[k] and abs(p_[0] - s_[0]) <= 8 and abs(p_[1] - s_[1]) <= 8:
                        x_, y_ = R.xy(p_)
                        if math.hypot(x_ - q0[0], y_ - q0[1]) < vneed - 1e-9:
                            hit.add(L)
            for p_, o in R.vias.items():
                if o != self.name[k]:
                    x_, y_ = R.xy(p_)
                    if math.hypot(x_ - q0[0], y_ - q0[1]) < R.vv - 1e-9:
                        hit.add('via')
            if hit:
                took[k] = sorted(hit)
        out['stuck_site_taken'] = took
        out['audit'] = FL.audit(R)
        if self.pairs or self.pair_why:
            out['pairs'] = self.pair_report(E)
        return out

    def apart_mm(self, a, b):
        """how far lane a's track runs inside the lattice farther than its pair's pitch (and half a step) from lane b's
        on the same layer, mm: read every 10 um"""
        R = self.R
        lim = self.pair_geo[self.pair_key(a)]['pitch'] + max(R.sx, R.sy) / 2 + 1e-6

        def segs(k):
            pts = R.routes[self.name[k]]['pts']
            return [(L1, np.array(R.xy(p1)), np.array(R.xy(p2))) for (L1, p1), (L2, p2) in zip(pts, pts[1:]) if L1 == L2 and p1 != p2]
        mine, theirs = segs(a), segs(b)
        out = 0.0
        for L, p1, p2 in mine:
            ln = float(np.hypot(*(p2 - p1)))
            n_ = max(1, int(ln / 0.01))
            x = p1[None, :] + (np.arange(n_)[:, None] + 0.5) / n_ * (p2 - p1)[None, :]
            best = np.full(n_, 1e9)
            for L2, q1, q2 in theirs:
                if L2 != L:
                    continue
                v = q2 - q1
                t = np.clip(((x - q1) @ v) / max(float(v @ v), 1e-12), 0.0, 1.0)
                best = np.minimum(best, np.hypot(*(x - q1 - t[:, None] * v).T))
            out += ln / n_ * int((best > lim).sum())
        return round(out, 3)

    def pair_report(self, E):
        """each pair laid as one: {pins, width, gap, pitch (its legs' centres apart inside the lattice), source (where
        its width and gap were read), crossed (its pins stand in the other order than its destination asks: its legs
        cross inside), together (laid together: the second leg within the first's tube), layer, apart (its exits, mm
        round the boundary), vias ('none', 'side by side', 'staggered', 'crossed', 'one'), uncoupled (mm, the more of its two legs
        runs farther than its pitch from the other inside the lattice), ok (as a pair should be at the boundary), why};
        and each pair not laid as one, with why"""
        R = self.R
        out = {}
        for key in self.pairs:
            pn, nn = key
            g_ = self.pair_geo[key]
            st_ = self.pair_state(key, E)
            rec = dict(nets=[pn, nn], pins=[self.pad[pn].pad_number, self.pad[nn].pad_number], width=g_['drawn'], gap=g_['gap'],
                       pitch=g_['pitch'], source=g_['source'], crossed=bool(self.pair_swap[key]),
                       together=self.name[pn] in self.together and self.name[nn] in self.together)
            if pn in E and nn in E:
                hP = R.P / 2
                rec['layer'] = E[pn][0] if E[pn][0] == E[nn][0] else [E[pn][0], E[nn][0]]
                rec['apart'] = round(abs(((E[nn][1] - E[pn][1] + hP) % R.P) - hP), 3)
                vp, vn = R.routes[self.name[pn]]['via'], R.routes[self.name[nn]]['via']
                if vp is None and vn is None:
                    rec['vias'] = 'none'
                elif vp is None or vn is None:
                    rec['vias'] = 'one'
                elif self.pair_swap[key]:
                    rec['vias'] = 'crossed'
                else:
                    self.tube_for[nn] = pn
                    try:
                        lvl = self.beside_via(nn)
                    finally:
                        self.tube_for.pop(nn, None)
                    rec['vias'] = 'side by side' if lvl is None or lvl(vn) else 'staggered'
                rec['uncoupled'] = max(self.apart_mm(pn, nn), self.apart_mm(nn, pn))
                if E[pn][0] == E[nn][0]:
                    # (whether its legs cross inside, as laid: the hand they leave with against their pins')
                    xy_ = [R.xy(R.routes[self.name[x]]['exit'][1]) for x in key]
                    rec['legs_cross'] = hand(RE._NRM[R.face_of[R.routes[self.name[pn]]['exit'][1]]], *xy_) * self.pin_hand[key] < 0
            if key in self.left_to_route:
                rec['left_to_route'] = list(self.left_to_route[key])
            if key in self.front_flat:
                rec['dest_in_front'] = True
            rec['ok'] = st_ is None
            if st_ or not rec['together']:
                note = self.pair_note.get(key)
                rec['why'] = (st_ + (f' -- {note}' if note else '')) if st_ else (note or 'laid apart')
            out[f'{pn}/{nn}'] = rec
        for nm_, why in sorted(self.pair_why.items()):
            out[nm_] = dict(ok=False, why=why, **({'nets': list(self.pair_apart[nm_])} if nm_ in self.pair_apart else {}))
        return out

    def legs(self):
        """{lane: {'net_id', 'pin', 'pad' [x, y], 'layer', 'reach', 'dir', 'pad_out', 'pad_across'}} for every leg of a
        pair both of whose nets
        are lanes here (laid as one, or as two lanes): its pad, the pads' layer, and how far along its copper from
        the pad's middle its STUB reaches -- to its ball, then on out to the depth its face's fan puts the first
        row of vias (its straight start's end, QfnArray._start_seg, read whether or not a face's plan released it)
        -- the copper it keeps where its pair is left to the route (qfn_lattice.leave_pairs_to_route); `dir` its
        pin's way out of the part, (x, y); `pad_out` how far its pad's copper reaches from its middle along `dir`,
        `pad_across` how wide it stands across it (None for a pad of another shape, or not square to the part)"""
        R, out = self.R, {}
        for pn, nn in list(self.pairs) + list(self.pair_apart.values()):
            for k in (pn, nn):
                p = self.pad[k]
                b = R.xy(R.ball[p.pad_number])
                f = R.pin_face[p.pad_number]
                d = RE._NRM[f]
                reach = math.hypot(b[0] - p.global_x, b[1] - p.global_y) + max(
                    0.0, R.geo['r0'][f] + R.fans[f][3] - abs((b[0] - R.c[0]) * d[0] + (b[1] - R.c[1]) * d[1]))
                # (the pad's copper: how far it reaches out from its middle along the pin's way out, and how wide it
                # stands across it -- read only for a plain pad square to the part, whose copper holds a straight
                # track from its middle out to its edge)
                plain = p.shape in ('rect', 'roundrect', 'oval', 'circle') and not (getattr(p, 'rect_rotation', 0.0) or 0.0)
                out[k] = dict(net_id=self.nid[k], pin=p.pad_number, pad=[p.global_x, p.global_y], layer=R.pad_layer,
                              reach=round(reach, 6), dir=list(d),
                              pad_out=round((abs(d[0]) * p.size_x + abs(d[1]) * p.size_y) / 2, 6) if plain else None,
                              pad_across=round(abs(d[1]) * p.size_x + abs(d[0]) * p.size_y, 6) if plain else None)
        return out
