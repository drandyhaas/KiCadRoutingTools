"""whole_ctx.py -- the bench every whole_* tool plans, read as the braid's setup reads it, and the whole route's
lanes as the router and the audit take them.

The whole-route tools read one bench from the environment, like the rest of the chain: BENCH (the board, fanned out:
teeth and berths laid), NETS (N1,N2,.. or @FILE) and DEST (the destination part's reference). plan() reads it --
braid.setup's reading of the board (its ends, layers, escape directions, pairs and taut paths, a board of the other
pair chirality turned over, a pair one member), under the chain's stage environment (BRAID_EXACT_PAGES=0, which
whole_route.py sets). The whole route's frame is built on
it (whole_frame.py).

PlanLanes(ctx, frame) holds the whole route's lanes where the router and plan_audit's checks expect a corridor, and
install(ctx, lanes, geo) puts a whole-route plan (a geometry, a polish or a snap: per-lane board polylines with
per-piece layers, via sites) into it, through the things they read from a plan: virtual_of (a lane's reserved lines on
their layers; a pair's two legs), virtual_vias_of (its planned via sites), band_of (a tube round its own lines on each
layer, both layers round its via sites; a snapped lane's just its own grid line), layer_profile (its layer runs) and
lane_xy (its search window); every lane a page lane (nothing weaves). The audit (whole_audit) and the router
(route_lanes --plan) install the same plan the same way."""
import collections
import contextlib
import hashlib
import importlib
import io
import json
import marshal
import math
import os
import awx_settings
import route_layers
import pickle
import sys
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
os.chdir(HERE)

import plan_audit as pa  # noqa: E402


def bench():
    """(board, nets, dest) from the environment, or a usage stop"""
    miss = [k for k in ('BENCH', 'NETS', 'DEST') if not awx_settings.get(k)]
    if miss:
        raise SystemExit(f'set {", ".join(miss)}: the bench board, its nets (N1,N2,.. or @FILE) and the '
                         f'destination part')
    return awx_settings.req('BENCH'), pa.read_nets(awx_settings.req('NETS')), awx_settings.req('DEST')


def part_islands(ctx, skip=(), split=None):
    """{(part, pad index): its ISLAND's label} for every pad of every part but `skip` (the arrays): a lane goes round
    an island, never through it. Pads -- one part's or several's -- whose copper stands closer on a layer they share
    than a lane can surely pass between are one island: a track, its clearance either side, the router's corner buffer
    either side (a gap between two pads runs past their corners: pairs.pad_corner_buffer) and a grid step, so that a
    grid column is free -- K35's R4 and R5 stood 0.37 mm apart, a lane through the gap asked 0.362 and the router's
    grid had no column there. The two pads of a TWO-pad part farther apart are two islands, and a lane may pass between
    them: held to one island a part, an 0402 whose pads stand 0.42 mm apart (the bar 0.387) was gone round by the lane
    its gap faced (synth_handoff btw_0402) -- where `split(ref)` allows it (the geometry: its pads ACROSS the lanes,
    corridor.pads_across); none by default. A part of more pads is one island -- BUT NOT ROUND A LANE'S OWN END: a lane
    goes round an island, and round one whose box holds a pad of the arrays (`skip`) no lane of theirs can. Such an
    island comes apart where its pads stand farthest from one another, again until no piece's box holds an end: a
    header's two rows with the arrays between them are two islands, each still one wall along its pins. The label names
    its members, sorted and joined with '+': a part whole in it by its reference, a part split between islands by its
    reference and its pads there ('C1:1', 'C1:2')."""
    import pairs as _pairs
    cfg = ctx.cfg
    g = cfg.grid_step
    need = cfg.track_width + 2 * cfg.clearance + 2 * _pairs.corner_buffer(g) + g
    boxes = []
    RL = route_layers.layers()          # (a hole's copper, or a drilled pad's, on every routing layer)
    for ref, fp in ctx.pcb.footprints.items():
        if ref in skip:
            continue
        for i, p in enumerate(fp.pads):
            drilled = bool(p.drill and p.drill > 0)
            if p.pad_type == 'np_thru_hole':
                hx = hy = (p.drill or 0) / 2
                Ls = set(RL)
            else:
                hx, hy = _pairs.pad_extent(p.size_x / 2, p.size_y / 2, _pairs.pad_tilt(p))
                Ls = set(RL) if drilled else {L for L in RL if L in p.layers}
            if Ls:
                boxes.append(((ref, i), p.global_x - hx, p.global_y - hy, p.global_x + hx, p.global_y + hy, Ls))
    up = {b[0]: b[0] for b in boxes}

    def root(r):
        while up[r] != r:
            up[r] = up[up[r]]
            r = up[r]
        return r
    # a part is ONE island unless it has two pads and `split` lets them go: decided pad by pad, a lane passed a pin
    # header's pins each on its own side and wove through the row -- down between two pins, round under one, up between
    # the next (synth_handoff pth_corner, 39 -> 121 degrees). A two-pad part has one gap, and a lane through it goes
    # through it once
    npads = collections.Counter(b[0][0] for b in boxes)
    for b in boxes:
        if npads[b[0][0]] != 2 or split is None or not split(b[0][0]):
            first = next(c[0] for c in boxes if c[0][0] == b[0][0])
            ra, rb = root(b[0]), root(first)
            if ra != rb:
                up[ra] = rb
    boxes.sort(key=lambda b: b[1])
    for i, a in enumerate(boxes):
        for b in boxes[i + 1:]:
            if b[1] - a[3] >= need:
                break
            if a[0] == b[0] or not (a[5] & b[5]):
                continue
            dx, dy = max(0.0, b[1] - a[3], a[1] - b[3]), max(0.0, b[2] - a[4], a[2] - b[4])
            if math.hypot(dx, dy) < need:
                up[root(a[0])] = root(b[0])
    members = collections.defaultdict(list)
    for r in up:
        members[root(r)].append(r)
    count = collections.Counter(r[0] for r in up)
    box = {b[0]: b for b in boxes}
    ends = [(p.global_x, p.global_y, set(RL) if p.drill else {L for L in RL if L in p.layers})
            for ref in skip if ref in ctx.pcb.footprints for p in ctx.pcb.footprints[ref].pads if p.pad_type != 'np_thru_hole']
    for r0 in list(members):
        todo, done = [sorted(members[r0])], []
        while todo:
            mem = todo.pop()
            two = _apart([box[r] for r in mem], need) if _holds([box[r] for r in mem], ends) else None
            if two is None:
                done.append(mem)
            else:
                todo += [[b[0] for b in part] for part in two]
        if len(done) > 1:
            for mem in done:
                for r in mem:
                    up[r] = mem[0]
                members[mem[0]] = mem
    out = {}
    for r in up:
        mem = members[root(r)]
        refs = sorted({m[0] for m in mem})
        out[r] = '+'.join(ref if sum(1 for m in mem if m[0] == ref) == count[ref] else
                          ref + ':' + '/'.join(sorted(str(ctx.pcb.footprints[ref].pads[m[1]].pad_number)
                                                      for m in mem if m[0] == ref)) for ref in refs)
    return out


def _holds(boxes, ends):
    """does the box round the pads `boxes` (part_islands: (key, x0, y0, x1, y1, layers)) on one of their layers hold one of `ends` (x, y, layers)?"""
    for L in set().union(*(b[5] for b in boxes)):
        on = [b for b in boxes if L in b[5]]
        x0, y0, x1, y1 = min(b[1] for b in on), min(b[2] for b in on), max(b[3] for b in on), max(b[4] for b in on)
        if any(L in Ls and x0 < x < x1 and y0 < y < y1 for x, y, Ls in ends):
            return True
    return False


def _apart(boxes, need):
    """the pads `boxes` in two where they stand farthest apart: the longest link of the shortest links that join them all left out. None where
    even that is no gap a lane passes (`need`)"""
    gap = lambda a, b: math.hypot(max(0.0, b[1] - a[3], a[1] - b[3]), max(0.0, b[2] - a[4], a[2] - b[4]))      # noqa: E731
    near = {i: (gap(boxes[0], boxes[i]), 0) for i in range(1, len(boxes))}
    links = []
    while near:
        i = min(near, key=lambda k: (near[k][0], k))
        d, j = near.pop(i)
        links.append((d, i, j))
        for k in near:
            near[k] = min(near[k], (gap(boxes[i], boxes[k]), i))
    if not links or max(links)[0] < need:
        return None
    links.remove(max(links))
    side = {0}
    while True:
        more = {i for _d, i, j in links if j in side} | {j for _d, i, j in links if i in side}
        if more <= side:
            break
        side |= more
    return [b for i, b in enumerate(boxes) if i in side], [b for i, b in enumerate(boxes) if i not in side]


def pin_fronts(pcb, kids, skip, outer, depth, parts=8, aspect=1.5):
    """[(part, layer, a, b, half width)]: THE FRONTS OF OTHER PARTS' PINS. A pin of a part of `parts` pads or more (an
    IC, a connector; none of `skip`) on one of the `outer` layers alone, `aspect` times as long as it is wide and set
    square to the board (a row's pin, not a ball), with no hole, of a net none of `kids` (net ids) with another pad
    and no copper of its own on it yet (connectivity.endpoint_reaches_pad, the graders' reading of a pad reached),
    leaves its part straight out of its row on its own layer: its front is the run from its outer end `depth` on,
    along its long side, away from its part's centre -- the room its way out to a via takes"""
    from connectivity import endpoint_reaches_pad
    from geometry_utils import via_copper_layers
    cu = list(pcb.board_info.copper_layers)
    held = collections.defaultdict(list)          # each net's copper, as the graders read a pad reached
    for s in pcb.segments:
        held[s.net_id] += [(s.start_x, s.start_y, s.width / 2, [s.layer]), (s.end_x, s.end_y, s.width / 2, [s.layer])]
    for v in pcb.vias:
        held[v.net_id].append((v.x, v.y, v.size / 2, via_copper_layers(v, cu)))
    out = []
    for ref, fp in pcb.footprints.items():
        pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
        if ref in skip or len(pads) < parts:
            continue
        cx, cy = sum(p.global_x for p in pads) / len(pads), sum(p.global_y for p in pads) / len(pads)
        for p in pads:
            net = pcb.nets.get(p.net_id) if p.net_id else None
            if net is None or p.net_id in kids or len(net.pads) < 2 or p.drill or getattr(p, 'rect_rotation', 0.0):
                continue
            on = [L for L in p.layers if L in outer]
            if len(on) != 1 or max(p.size_x, p.size_y) < aspect * min(p.size_x, p.size_y):
                continue
            if any(endpoint_reaches_pad(x, y, r, ls, p) for x, y, r, ls in held.get(p.net_id, ())):
                continue
            if p.size_x > p.size_y:
                if abs(p.global_x - cx) < 1e-6:
                    continue
                d = (math.copysign(1.0, p.global_x - cx), 0.0)
                a = (p.global_x + d[0] * p.size_x / 2, p.global_y)
            else:
                if abs(p.global_y - cy) < 1e-6:
                    continue
                d = (0.0, math.copysign(1.0, p.global_y - cy))
                a = (p.global_x, p.global_y + d[1] * p.size_y / 2)
            out.append((ref, on[0], a, (a[0] + d[0] * depth, a[1] + d[1] * depth), min(p.size_x, p.size_y) / 2))
    return out


def front_hits(P, fronts, own, reach):
    """{(part, layer): [(u from, u to, front's index)]}: where a lane's reference route `P` (rows u, x, y) passes
    within `reach` of a front of pin_fronts (beyond the pin's half width), at a part none of `own` (the parts its own
    net's pads stand on)"""
    hits = collections.defaultdict(list)
    if not fronts or not len(P):
        return hits
    FA = np.array([f[2] for f in fronts])
    FB = np.array([f[3] for f in fronts])
    gap = np.array([f[4] for f in fronts]) + reach
    lo, hi = np.minimum(FA, FB), np.maximum(FA, FB)
    x0, y0, x1, y1 = P[:, 1].min(), P[:, 2].min(), P[:, 1].max(), P[:, 2].max()
    near = np.nonzero((lo[:, 0] - gap <= x1) & (hi[:, 0] + gap >= x0) & (lo[:, 1] - gap <= y1) & (hi[:, 1] + gap >= y0))[0]
    for k in near.tolist():
        ref, L, a, b, _w = fronts[k]
        if ref in own:
            continue
        vx, vy = b[0] - a[0], b[1] - a[1]
        t = np.clip(((P[:, 1] - a[0]) * vx + (P[:, 2] - a[1]) * vy) / (vx * vx + vy * vy), 0.0, 1.0)
        hit = np.hypot(P[:, 1] - a[0] - t * vx, P[:, 2] - a[1] - t * vy) < gap[k]
        if hit.any():
            us = P[hit, 0]
            hits[(ref, L)].append((float(us.min()), float(us.max()), k))
    return hits


REGION_W = 2                           # a lane priced on a passive region's layer, in whole vias (the solve, the ends)
REGION_REACH = 3.0                     # ...a lane within this many lane pitches of the region


def passive_regions(ctx, skip, boxes, pitch):
    """([(label, box, layer indices)], {(island label, layer indices): its box}): the PASSIVE REGIONS a bus's lanes
    pass. Every part's pads but `skip` (the arrays) that stand on some routing layers only -- no hole, not every layer
    -- outside each of `boxes` (the arrays', grown to their stubs' ends), their islands (part_islands) joined into
    regions where they stand within `pitch` of each other on a layer they share, in a fixed order. whole_solve prices a
    lane on a region's layer and caps the lanes it holds there; whole_ends holds the ends to the same regions"""
    import route_layers
    LAYN = route_layers.layers()
    NL = len(LAYN)
    isl = {}
    for (ref_, i_), lab_ in part_islands(ctx, skip=tuple(skip)).items():
        p_ = ctx.pcb.footprints[ref_].pads[i_]
        if p_.pad_type == 'np_thru_hole' or (p_.drill or 0) > 0 or '*.Cu' in p_.layers:
            continue
        ls_ = frozenset(LAYN.index(L_) for L_ in p_.layers if L_ in LAYN)
        if not ls_ or len(ls_) == NL:
            continue
        b_ = isl.setdefault((lab_, ls_), [math.inf, math.inf, -math.inf, -math.inf])
        b_[0], b_[1] = min(b_[0], p_.global_x - p_.size_x / 2), min(b_[1], p_.global_y - p_.size_y / 2)
        b_[2], b_[3] = max(b_[2], p_.global_x + p_.size_x / 2), max(b_[3], p_.global_y + p_.size_y / 2)
    # ...and the board's KEEP-OUT areas on some routing layers only (the rule areas with tracks not allowed, the mask
    # artwork: whole_passages.keepout_pieces, the census's reading): no copper, but an island of those layers to a
    # lane all the same. Left out, a logo in the mask a millimetre in front of an array's face was open board to the
    # plan: it sent six lanes of the face's layer and three changes through the strip between the two, where four
    # lanes fit and no via beside them
    import whole_passages as _wp
    for _i, lab_, la_, bxs_ in _wp.keepout_pieces(ctx.pcb, LAYN, pitch):
        ls_ = frozenset(LAYN.index(L_) for L_ in la_)
        if len(ls_) == NL:
            continue
        isl[(lab_, ls_)] = [min(b_[0] for b_ in bxs_), min(b_[1] for b_ in bxs_),
                            max(b_[2] for b_ in bxs_), max(b_[3] for b_ in bxs_)]
    inbox = lambda b_, B_: b_[0] >= B_[0] and b_[2] <= B_[2] and b_[1] >= B_[1] and b_[3] <= B_[3]
    isl = {k_: b_ for k_, b_ in isl.items() if not any(inbox(b_, B_) for B_ in boxes)}
    keys = sorted(isl)
    up = list(range(len(keys)))

    def root(i_):
        while up[i_] != i_:
            up[i_] = up[up[i_]]
            i_ = up[i_]
        return i_
    gap = lambda a_, b_: math.hypot(max(0.0, b_[0] - a_[2], a_[0] - b_[2]), max(0.0, b_[1] - a_[3], a_[1] - b_[3]))
    for i_ in range(len(keys)):
        for j_ in range(i_ + 1, len(keys)):
            if keys[i_][1] & keys[j_][1] and gap(isl[keys[i_]], isl[keys[j_]]) < pitch:
                up[root(i_)] = root(j_)
    regs = collections.defaultdict(list)
    for i_ in range(len(keys)):
        regs[root(i_)].append(keys[i_])
    out = []
    for _r, mem_ in sorted(regs.items(), key=lambda kv: kv[1]):
        bx_ = [min(isl[k_][0] for k_ in mem_), min(isl[k_][1] for k_ in mem_),
               max(isl[k_][2] for k_ in mem_), max(isl[k_][3] for k_ in mem_)]
        out.append(('+'.join(sorted({k_[0].split(':')[0] for k_ in mem_}))[:40], bx_,
                    frozenset().union(*(k_[1] for k_ in mem_))))
    return out, isl


def copper_name(ctx, item):
    """the whole route's name of a base segment's or via's net (ctx.net_key); copper of NO net -- a footprint's own
    copper (#908: net 0, its part in owner_ref), which no board's nets list -- by its part"""
    n_ = ctx.pcb.nets.get(item.net_id) if item.net_id else None
    return ctx.net_key(n_.name) if n_ is not None else (getattr(item, 'owner_ref', '') or 'no net')


def joint_via_island(ctx, v):
    """the island a VIA of another bus is to the geometry and the polish -- 'svia NET X,Y', one per via (buses routed
    at once: joint_lanes.foreign's, uuid 'joint-...') -- or None for any other via. A via stands on every layer: no
    layer answers a lane run through it, only a way round it, so each is an island of its own whose side a lane passes
    the loop can flip"""
    if not str(getattr(v, 'uuid', '') or '').startswith('joint-'):
        return None
    return f'svia {copper_name(ctx, v)} {v.x:.3f},{v.y:.3f}'


def foreign_teeth(ctx, M, boxes):
    """the TEETH of the nets outside the bus M: each end of their stubs (ctx.base_segments) on an array's box line
    (`boxes`: whole_frame's pad boxes, grown to the line the stubs end on), as (x, y, the track's half width, its
    layer, the net's short name) -- copper a lane passes as it leaves its own tooth, which the geometry keeps its
    lanes off as it does a part (whole_geo) and the solve its changes (whole_solve)"""
    import braid as bd
    prs = getattr(ctx, 'pairs', {}) or {}
    tol = bd.TRACK / 6
    mem = {ctx.byname[n][0] for n in M} | {ctx.byname[leg][0] for n in M for leg in prs.get(n, ()) if leg in ctx.byname}
    out = []
    for s_ in ctx.base_segments:
        if s_.net_id in mem:
            continue
        for (x, y) in ((s_.start_x, s_.start_y), (s_.end_x, s_.end_y)):
            if any(((abs(x - b[0]) < tol or abs(x - b[2]) < tol) and b[1] - tol <= y <= b[3] + tol)
                   or ((abs(y - b[1]) < tol or abs(y - b[3]) < tol) and b[0] - tol <= x <= b[2] + tol) for b in boxes):
                out.append((x, y, s_.width / 2, s_.layer, copper_name(ctx, s_)))
    return out


def stub_dir(ctx, net, pt, layer):
    """the direction of net's stub's LAST segment at its free end pt ON THE LANE'S LAYER, pointing out of the stub (the
    way a lane leaves that end); None when the stub reaches pt on the other layer -- it ends in a via there, and the
    lane lands on the via and continues no line (SDQM1's F remnant at its berth is not its stub)"""
    tw = ctx.cfg.track_width
    nid = ctx.byname[net][0]
    if any(v_.net_id == nid and math.hypot(v_.x - pt[0], v_.y - pt[1]) < tw / 2 for v_ in ctx.base_vias):
        return None
    best = None
    for s_ in ctx.base_segments:
        if s_.net_id != nid or s_.layer != layer:
            continue
        for (ax, ay), (bx_, by_) in (((s_.start_x, s_.start_y), (s_.end_x, s_.end_y)),
                                     ((s_.end_x, s_.end_y), (s_.start_x, s_.start_y))):
            d_ = math.hypot(bx_ - pt[0], by_ - pt[1])
            L_ = math.hypot(bx_ - ax, by_ - ay)
            if L_ > 1e-6 and (best is None or d_ < best[0]):
                best = (d_, ((bx_ - ax) / L_, (by_ - ay) / L_))
    return best[1] if best is not None and best[0] < tw / 2 else None


def plan(quiet=True):
    """(ctx, []) -- braid.setup's reading of the bench, its second place empty -- planned once, and SAVED: every
    whole_* stage plans the same bench (4.5 s of each, a fifth of a loop), so the plan is kept under tmp/ctx_cache,
    keyed as a stage is
    (stage_cache: the environment, which names the bench and its nets, by content) and restored while every file the
    planning read -- the board, its siblings, every module loaded -- is unchanged and every file it looked for and did
    not find is still absent, as a stage is. Only with STAGE_CACHE=1 (a harness redoing the bench); without it every
    stage plans the bench itself."""
    board, nets, dest = bench()
    import stage_cache as sc
    if not sc.enabled():
        return _guard(_plan(board, nets, dest, quiet), nets, dest)
    key = hashlib.sha256(json.dumps({'py': [sys.version, sys.executable], 'env': sc.env_key(STAGE_VARS)},
                                    sort_keys=True).encode()).hexdigest()[:24]
    pk, mt = os.path.join(CTX_CACHE, key + '.pkl'), os.path.join(CTX_CACHE, key + '.json')
    if os.path.isfile(mt) and os.path.isfile(pk) and sc.still(json.load(open(mt))):
        with open(pk, 'rb') as f_:
            return _guard(pickle.load(f_), nets, dest)
    with sc.recording() as rec:
        out = _plan(board, nets, dest, quiet)
    ev = sc.evidence(rec)
    if ev is not None:          # (None: a file it read changed while it planned -- not saved)
        os.makedirs(CTX_CACHE, exist_ok=True)
        if os.path.exists(mt):  # the old meta out first: a half-written entry is never restored
            os.remove(mt)
        with open(pk + '.tmp', 'wb') as f_:
            _Pickler(f_, protocol=pickle.HIGHEST_PROTOCOL).dump(out)
        os.replace(pk + '.tmp', pk)
        with open(mt + '.tmp', 'w') as fh_w_:
            json.dump(ev, fh_w_, indent=0)
        os.replace(mt + '.tmp', mt)
    return _guard(out, nets, dest)


def _guard(out, nets, dest):
    """the plan, on a bench the whole route is written for -- else a stop that says why: the CANONICAL FRAME (the run's
    source-to-destination direction along +x, so the trunk arrives at the destination's west face and the rings run
    north and south of it: flow_frame.py turns a board into it) and its ROUTING LAYERS (route_layers: F.Cu and B.Cu,
    and the inner ones ROUTE_LAYERS adds; the other inner layers, where a board has them, are passed by the through
    vias)"""
    ctx, _cs = out
    import flow_frame
    k, _cx, _cy = flow_frame.quarter_of(ctx.pcb, dest, set(nets))
    if k != 0 and ctx.src_ref:
        # (a run of SOME of the bus's lanes -- whole_route's last resort leaves lanes out -- can have its balls'
        # centroids a quarter off where the whole bus's are not, on a bench turned for the whole bus: the frame's own
        # trunk decides then, the source's pad box to the destination's, as whole_frame.build draws it. Without it a
        # generated 16-lane bus on a 2.5 mm channel, five lanes left out, was refused as turned a quarter, and every
        # last-resort partial of rev8g1, rev8g2 and c4r12 was refused so, its round laying nothing)
        import whole_frame
        src = collections.Counter(ctx.src_ref.values()).most_common(1)[0][0]
        prim = flow_frame.dest_refs(dest)[0]                # (the trunk's destination: whole_frame.build's)
        if src in ctx.pcb.footprints and prim in ctx.pcb.footprints:
            sb, db = whole_frame.box_of(ctx.pcb, src), whole_frame.box_of(ctx.pcb, prim)
            dx, dy = (db[0] + db[2] - sb[0] - sb[2]) / 2, (db[1] + db[3] - sb[1] - sb[3]) / 2
            if max(range(4), key=lambda k_: (round(flow_frame._q(dx, dy, k_)[0], 6), -k_)) == 0:
                k = 0
    if k != 0:
        raise SystemExit(f'whole route: the bench is not in the canonical frame (its source-to-destination direction '
                         f'is a quarter turn {k} from +x) -- turn it with flow_frame.py first')
    cu = list(ctx.pcb.board_info.copper_layers)
    rl = route_layers.layers()
    if not set(rl) <= set(cu):
        raise SystemExit(f'whole route: the bench has copper layers {cu} -- the whole route plans on {", ".join(rl)} '
                         f'(ROUTE_LAYERS)')
    return out


def board_in_frame():
    """the bench's board as its plans are drawn: turned over when its pairs' chirality is -1 (braid.setup turns such a
    board in memory, every plan is drawn in that frame, and route_lanes.write turns the copper back)"""
    return _plan(*bench(), True)[0].pcb


def bench_with(board, nets, dest):
    """plan() for a board, its nets and destination given (route_lanes --plan); never saved"""
    return _guard(_plan(board, nets, dest, True), nets, dest)


def candidate(pcb, names, dest, plan, tracks=(), cfg=None, board=None):
    """the bench a CANDIDATE's ends make, read as braid.setup reads a board with its plan sidecar beside it -- with
    nothing written: the board `pcb` (parsed once) with the candidate's escape runs `tracks` ({start, end, width, layer,
    net_id}, and its vias {via, net_id[, size, drill]}: whole_ends.state_plan's) added in memory, and `plan` the sidecar's keys (ends, tooth_layer,
    dest_layer, tooth_dir, stub_dir, dest_cut, chi). The fields the whole frame and the solve read -- the ends (a
    pair's at its legs' midpoints), the layers (a pair's its P leg's, its N leg's beside them), the escape directions,
    the source part, the destination's cut, the copper, each lane's taut path -- as setup gives them
    (tests/test_622_candidate_ctx.py holds them to it). So the ends model asks the whole solve of its own ends before
    any of them is laid (whole_ends.solve_check). A plan made in the turned-over pair frame (chi -1) is read on the
    board turned over as setup turns it -- the candidate's copper with it -- and its plan mirrored there"""
    import copy
    import braid as bd
    import pairs as _pairs
    from kicad_parser import Segment
    chi = int(plan.get('chi') or 1)
    names, prs = _pairs.members(list(names))
    from coherent_nets import by_key, namer
    byname = by_key(pcb)
    for b_, (pn_, _nn) in prs.items():
        byname[b_] = byname[pn_]
    pcb2 = copy.copy(pcb)
    pcb2.segments = list(pcb.segments) + [
        Segment(start_x=float(t_['start'][0]), start_y=float(t_['start'][1]), end_x=float(t_['end'][0]),
                end_y=float(t_['end'][1]), width=float(t_['width']), layer=t_['layer'], net_id=int(t_['net_id']))
        for t_ in tracks if 'via' not in t_]
    # (...and the vias its ends carry, {via: (x, y), net_id}: an end's stub on a via is a via end, its layer free --
    # each once: a via the board already has there, a dog-bone's the end leaves from, is not added again, as the laid
    # board's writer drops the re-emission)
    have_ = {(v_.net_id, round(v_.x, 4), round(v_.y, 4)) for v_ in pcb.vias}
    _vs = [t_ for t_ in tracks if 'via' in t_ and (int(t_['net_id']), round(float(t_['via'][0]), 4),
                                                    round(float(t_['via'][1]), 4)) not in have_]
    if _vs:
        from kicad_parser import Via
        import route_layers
        _rl = route_layers.layers()
        pcb2.vias = list(pcb.vias) + [Via(x=float(t_['via'][0]), y=float(t_['via'][1]),
                                          size=float(t_.get('size') or bd.VIA_SIZE),
                                          drill=float(t_.get('drill') or getattr(cfg, 'via_drill', 0.0)
                                                      or bd.VIA_SIZE / 2),
                                          layers=[_rl[0], _rl[-1]], net_id=int(t_['net_id'])) for t_ in _vs]
    ctx = bd.Ctx()
    ctx.chi, ctx.M = chi, None
    CY = 0.0
    if chi < 0:
        # (THE PAIR'S FRAME, as setup takes it: the board turned over in memory about the engine's lattice line, the
        # plan mirrored into it, its cuts and ways in mirrored as setup mirrors them)
        CY = bd.mirror_axis(pcb2)
        pcb2, ctx.M = bd.to_front_frame(pcb2, bd.dest_refs(dest)[0])
        plan = bd.mirror_plan(plan, ctx.M)
        byname = by_key(pcb2)
        for b_, (pn_, _nn) in prs.items():
            byname[b_] = byname[pn_]
    my_ = (lambda y_: 2.0 * CY - float(y_)) if chi < 0 else float
    ctx.pairs = prs
    ctx.pages_first = bool(plan.get('pages_first'))
    dc_ = plan.get('dest_cut')
    if dc_ is None:
        ctx.dest_cut = None
    elif isinstance(dc_, (list, tuple)) and dc_[0] == 'P':
        ctx.dest_cut = ('P', float(dc_[1]), my_(dc_[2]))
    elif isinstance(dc_, (list, tuple)):
        f_, v_ = dc_[0], float(dc_[1])
        if chi < 0:
            f_, v_ = {'N': 'S', 'S': 'N'}.get(f_, f_), (my_(v_) if f_ == 'E' else v_)
        ctx.dest_cut = (f_, v_)
    else:
        ctx.dest_cut = my_(dc_)
    ctx.dest_entry = {nm: (float(p_[0]), my_(p_[1])) for nm, p_ in plan['dest_entry'].items()} \
        if plan.get('dest_entry') else None
    ctx.src_cut = None if plan.get('src_cut') is None else my_(plan['src_cut'])
    ctx.frame_cut = plan.get('frame_cut')
    # (the nets whose ends' layers are HELD -- a group's model's, group_ends: the lanes that cross another bus's)
    ctx.held_layers = frozenset(plan.get('held_layers') or ())
    # (...and the layers each end has room on, where that model read them: a via end's layer is chosen among them)
    ctx.end_layers = dict(plan.get('end_layers') or {})
    pe = plan['ends']
    # (each net's end at the destination part it reaches: DEST may name several, braid.net_dest)
    # (the part a lane ends at: its own, or the one its copper goes on under to its own, the ends' `ends_at`)
    at_ = plan.get('ends_at') or {}
    ends = {nm: (tuple(pe[nm][0]), tuple(pe[nm][1]), at_.get(nm) or bd.net_dest(byname[nm][1], dest)) for nm in names if nm in pe}
    for pr_ in prs.values():
        for leg in pr_:
            ends[leg] = (tuple(pe[leg][0]), tuple(pe[leg][1]), bd.net_dest(byname[leg][1], dest))
    ctx.pair_ends = {}
    for b_, (pn_, nn_) in prs.items():
        (sp_, tp_, _), (sn_, tn_, _) = ends[pn_], ends[nn_]
        ends[b_] = (_pairs.mid(sp_, sn_), _pairs.mid(tp_, tn_), ends[pn_][2])
        ctx.pair_ends[b_] = ((sp_, sn_), (tp_, tn_))
    ctx.pcb, ctx.byname, ctx.ends, ctx.plan = pcb2, byname, ends, plan
    ctx.net_key = namer(pcb)                # (a net by the whole route's name for it, coherent_nets.net_keys)
    ctx.kids = {byname[nm][0] for nm in names} | {byname[n][0] for pr_ in prs.values() for n in pr_}
    # (in the run's order, as setup keys them: the frame takes its lanes in it. A pair's are its P leg's)
    leg = lambda nm: prs[nm][0] if nm in prs else nm
    ctx.tooth_layer = {nm: plan['tooth_layer'][leg(nm)] for nm in names}
    ctx.dest_layer = {nm: plan['dest_layer'][leg(nm)] for nm in names}
    ctx.tooth_dir = {nm: tuple(plan['tooth_dir'][leg(nm)]) for nm in names}
    ctx.stub_dir = {nm: tuple(plan['stub_dir'][leg(nm)]) for nm in names}
    ctx.pair_layers = {b_: (plan['tooth_layer'][nn_], plan['dest_layer'][nn_]) for b_, (_pn, nn_) in prs.items()}
    ctx.src_ref = bd.sources(pcb2, names, byname, ends)
    ctx.cfg = cfg if cfg is not None else bd.run_config(pcb2, board)
    ctx.base_segments, ctx.base_vias = list(pcb2.segments), list(pcb2.vias)
    # each lane's TAUT path as setup draws it: round the copper on the bundle's layer, the run's own nets free. The
    # frame's reference reads it, and the solve's built-in via cuts at other parts' pads read the reference: drawn
    # straight from tooth to berth, a lane's reference stood 0.2 mm off where the round's did, and the check said a
    # plan the round's solve had none for (zynq LVDS K40: RX_D0 1.36 mm off C152.1 here, 1.15 there -- cut there alone)
    bl_ = bd.bundle_layer_of(ctx.tooth_layer)
    with contextlib.redirect_stdout(io.StringIO()):         # (taut_paths prints its TAUT VIOLATING lines)
        ctx.paths = bd.db.taut_paths(names, ends, lambda nm: bd.build_obstacles(pcb2, byname[nm][0], ctx.kids, bl_))
    return ctx


def _plan(board, nets, dest, quiet):
    """(ctx, []): braid.setup's reading of the bench (its second place empty: the callers unpack two)"""
    import braid as bd
    cm = contextlib.redirect_stdout(io.StringIO()) if quiet else contextlib.nullcontext()
    with cm:
        ctx, groups = bd.setup(board, list(nets), dest, print, pairs=True)
    return ctx, groups


class PlanLanes:
    """the whole route's lanes where the braid's lane and pair routers and plan_audit's checks expect a corridor:
    every lane of the frame (whole_frame) with its tooth and berth, the frame's trunk spine (a lane's layer runs are
    ordered along it), and -- once a plan is installed (install) -- each lane's reserved copper, band, search window
    and layer runs. Those are all they read, so they run on it unchanged"""
    idx = 0
    import braid as _bd
    route_lane = _bd.Corridor.route_lane
    route_pair_lane = _bd.Corridor.route_pair_lane
    _pair_band_slack = _bd.Corridor._pair_band_slack
    _pair_debug_image = _bd.Corridor._pair_debug_image
    del _bd

    def __init__(self, ctx, frame, log=print):
        self.ctx, self.log = ctx, log
        self.members = list(frame.M)
        self.spine = frame.spine
        self.order = list(frame.final)             # the berths' order round the destination, north to south
        self.teeth = {n: tuple(map(float, ctx.ends[n][0])) for n in self.members}
        self.stubs = {n: tuple(map(float, ctx.ends[n][1])) for n in self.members}
        self.lane_xy = {}
        self.sched_cur = types.SimpleNamespace(page={})


def lanes(ctx, dest, geo, log=print):
    """the bench's lanes (PlanLanes, on the whole frame) with the plan `geo` installed"""
    import whole_frame
    L = PlanLanes(ctx, whole_frame.build(ctx, dest), log)
    install(ctx, L, geo)
    return L

# ---- saving the plan: pickle, with the functions pickle cannot name (the braid's closures, a lambda) saved BY VALUE --
# their code, and their cells filled once the function exists, so a closure that refers back to itself or to what
# holds it comes back whole. The plan fills only caches as it goes (the braid's obstacle models, the taut memo's
# shards: pure functions of their keys, rebuilt when asked), so a restored plan is the plan.
CTX_CACHE = os.path.join(HERE, 'tmp', 'ctx_cache')
# what the loop hands one stage and not the next, read only by whole_solve, whole_geo and whole_snap once the bench is
# planned: not in the plan's key, or each stage would plan the same bench again
STAGE_VARS = ('HINT', 'CUTS', 'HIST', 'GEO_FLIPS_FROM', 'SEED_FLIPS', 'SEED_CUTS', 'SEED_HIST', 'SNAP_KEEP')


class _NoCell:
    """an empty closure cell, in a saved function"""


def _fn_new(code, module, name, ncells):
    return types.FunctionType(marshal.loads(code), importlib.import_module(module).__dict__, name, None,
                              tuple(types.CellType() for _ in range(ncells)))


def _fn_fill(fn, state):
    defaults, kwdefaults, cells, fdict, qualname = state
    fn.__defaults__, fn.__kwdefaults__, fn.__qualname__ = defaults, kwdefaults, qualname
    for c_, v_ in zip(fn.__closure__ or (), cells):
        if v_ is not _NoCell:
            c_.cell_contents = v_
    fn.__dict__.update(fdict)


class _Pickler(pickle.Pickler):
    def reducer_override(self, obj):
        if isinstance(obj, types.FunctionType) and '<' in obj.__qualname__:
            cells = []
            for c_ in obj.__closure__ or ():
                try:
                    cells.append(c_.cell_contents)
                except ValueError:
                    cells.append(_NoCell)
            return (_fn_new, (marshal.dumps(obj.__code__), obj.__module__, obj.__name__, len(obj.__closure__ or ())),
                    (obj.__defaults__, obj.__kwdefaults__, tuple(cells), dict(obj.__dict__), obj.__qualname__),
                    None, None, _fn_fill)
        return NotImplemented


def _seg_dist(X, Y, p, q):
    dx, dy = q[0] - p[0], q[1] - p[1]
    l2 = dx * dx + dy * dy
    if l2 < 1e-18:
        return np.hypot(X - p[0], Y - p[1])
    t = np.clip(((X - p[0]) * dx + (Y - p[1]) * dy) / l2, 0.0, 1.0)
    return np.hypot(X - p[0] - t * dx, Y - p[1] - t * dy)


def _simplify(pts, tol):
    """Douglas-Peucker: the fewest vertices within tol of the polyline (ends kept)"""
    if len(pts) < 3:
        return list(pts)
    a, b = np.asarray(pts[0]), np.asarray(pts[-1])
    P = np.asarray(pts[1:-1])
    d = _seg_dist(P[:, 0], P[:, 1], a, b)
    k = int(np.argmax(d))
    if d[k] <= tol:
        return [pts[0], pts[-1]]
    left = _simplify(pts[:k + 2], tol)
    return left[:-1] + _simplify(pts[k + 1:], tol)


def install(ctx, c, geo):
    import braid as bd
    import pairs as _pairs
    TUBE = bd.TRACK + bd.CLEAR           # a lane's band: a track and a clearance either side of its own line
    VZONE = bd.VIA_NEED                  # both layers open a via's room round its via site
    prs = getattr(ctx, 'pairs', {}) or {}
    half = _pairs.pitch(bd.TRACK) / 2
    P = {n: [((a, b), (cx, dy), L) for a, b, cx, dy, L in v['pieces']] for n, v in geo['lanes'].items()}
    V = collections.defaultdict(list)
    for n, x, y in geo['vias']:
        V[n].append((float(x), float(y)))

    # a pair with END CONNECTORS (whole_snap: its legs from the tips to a pose on the grid, which the pair step lays
    # as they are): its copper is its body's two legs (pose to pose; the first and last pieces join the tips'
    # midpoints to the poses and are no copper) and the end legs, exact
    ENDS = {n: v['ends'] for n, v in geo['lanes'].items() if v.get('ends')}
    CROSS = {n: v['cross'] for n, v in geo['lanes'].items() if v.get('cross')}
    END_LEGS = {n: [((a_[0], a_[1]), (b_[0], b_[1]), e_['layer']) for e_ in es for pts in e_['legs']
                    for a_, b_ in zip(pts, pts[1:])] for n, es in ENDS.items()}
    # ...and, crossed (an opposite-hands pair, whole_snap), the crossover's legs and barrels in place of the body's
    # legs between the crossover's poses
    for n, xo in CROSS.items():
        END_LEGS.setdefault(n, []).extend(((a_[0], a_[1]), (b_[0], b_[1]), L_) for v_ in xo['legs'].values()
                                          for pts, L_ in v_ for a_, b_ in zip(pts, pts[1:]))

    def body_parts(om):
        body = P[om][1:-1] if om in ENDS else P[om]
        if om not in CROSS:
            return [body]
        return list(_pairs.cut_span(body, CROSS[om]['poses'][0], CROSS[om]['poses'][1]))

    def virtual_of(unrouted):
        out = []
        for om in unrouted:
            if om not in P:
                continue
            if om in prs:
                for part in body_parts(om):
                    out.extend(bd._pair_legs(part, half))
                out.extend(END_LEGS.get(om, []))
            else:
                out.extend(P[om])
        return out

    def virtual_vias_of(unrouted):
        out = []
        for om in unrouted:
            xo = CROSS.get(om)
            for p in V.get(om, ()):
                if xo is not None and math.hypot(p[0] - xo['at'][0], p[1] - xo['at'][1]) < 1e-6:
                    out.extend((vx, vy) for vx, vy, _k in xo['vias'])    # the crossover's two barrels
                else:
                    out.append(p)
        return out

    # a SNAPPED lane (every piece but its two terminal joins on the router's grid: whole_snap) is handed a band just
    # wide enough to hold it: its own line within half a grid step, a grid step and a half round each end (the cell
    # the router starts from), its via cells. A snapped plan is legal on the grid as it stands, and a lane free to
    # roam a track and a clearance either side takes the next lane's row: all at once, 39 of 48 lanes kept their
    # band so, 43 with the singles' bands narrowed (their copper within 0.02 of the plan, from 0.23). A PAIR's band
    # runs pose to pose (its end connectors and a crossover are laid as drawn): its body, its poses, and the end cells
    # of the legs it takes over from (the pair step checks those against the band)
    g = ctx.cfg.grid_step
    snapped = {n for n, v in geo['lanes'].items()                  # (a lane of its two joins alone is not snapped)
               if len(v['pieces']) > 2
               and all(pa._on_grid(np.array(p_[:2], float), np.array(p_[2:4], float), g) for p_ in v['pieces'][1:-1])}

    def narrow(nm, slack, open_layers):
        segs, vias = P.get(nm, []), V.get(nm, [])
        w = g / 2 + slack
        ends = [segs[0][0], segs[-1][1]]
        legs = []
        if nm in ENDS:
            # a pair with END CONNECTORS: its body, its poses, its legs' end cells (the pair step checks those) and the
            # router's own run from the legs' ends onto each pose (it checks that line on this map)
            segs = segs[1:-1] + [(((e_['handover'][0][0] + e_['handover'][1][0]) / 2,
                                   (e_['handover'][0][1] + e_['handover'][1][1]) / 2), tuple(e_['pose']), e_['layer'])
                                 for e_ in ENDS[nm]]
            ends = [tuple(e_['pose']) for e_ in ENDS[nm]]
            legs = [tuple(h_) for e_ in ENDS[nm] for h_ in e_['handover']]
            if nm in CROSS:
                # the crossover's poses and its handover points, the pair router's ends either side of it
                xo = CROSS[nm]
                ends += [tuple(p_) for p_ in xo['poses']]
                legs += [tuple(xo['entry']['P']), tuple(xo['entry']['N']), tuple(xo['exit']['P']), tuple(xo['exit']['N'])]

        def band(xs, ys, L):
            X, Y = np.meshgrid(np.asarray(xs, float), np.asarray(ys, float), indexing='ij')
            ok = np.zeros(X.shape, dtype=bool)
            for (p, q, L_) in segs:
                if not open_layers and L_ != L:
                    continue
                d_ = _seg_dist(X, Y, p, q)
                ok |= d_ <= w + 1e-9
            for e in ends:
                ok |= np.hypot(X - e[0], Y - e[1]) <= 1.5 * g + slack + 1e-9
            for (vx, vy) in vias:
                ok |= np.hypot(X - vx, Y - vy) <= w + 1e-9
            for (lx, ly) in legs:
                ok |= np.hypot(X - lx, Y - ly) <= g + slack + 1e-9
            return ok
        return band

    def band_of(nm, slack=0.0, open_layers=False):
        if nm in snapped:
            return narrow(nm, slack, open_layers)
        segs, vias = P.get(nm, []), V.get(nm, [])
        w = TUBE + slack + (half if nm in prs else 0.0)

        def band(xs, ys, L):
            xs, ys = np.asarray(xs, float), np.asarray(ys, float)
            ok = np.zeros((len(xs), len(ys)), dtype=bool)
            for (p, q, L_) in segs:
                if not open_layers and L_ != L:
                    continue
                i0, i1 = np.searchsorted(xs, min(p[0], q[0]) - w), np.searchsorted(xs, max(p[0], q[0]) + w)
                j0, j1 = np.searchsorted(ys, min(p[1], q[1]) - w), np.searchsorted(ys, max(p[1], q[1]) + w)
                if i1 <= i0 or j1 <= j0:
                    continue
                X, Y = np.meshgrid(xs[i0:i1], ys[j0:j1], indexing='ij')
                ok[i0:i1, j0:j1] |= _seg_dist(X, Y, p, q) <= w
            r = VZONE + slack
            for (vx, vy) in vias:
                i0, i1 = np.searchsorted(xs, vx - r), np.searchsorted(xs, vx + r)
                j0, j1 = np.searchsorted(ys, vy - r), np.searchsorted(ys, vy + r)
                if i1 > i0 and j1 > j0:
                    X, Y = np.meshgrid(xs[i0:i1], ys[j0:j1], indexing='ij')
                    ok[i0:i1, j0:j1] |= np.hypot(X - vx, Y - vy) <= r
            return ok
        return band

    def layer_profile(nm):
        """the lane's own layer runs, [(spine s where each starts, layer)] -- what a lane's layer changes are counted
        from (route_lanes' plan vias)"""
        out = []
        for i, p_ in enumerate(geo['lanes'].get(nm, {}).get('pieces', [])):
            if i == 0 or p_[4] != geo['lanes'][nm]['pieces'][i - 1][4]:
                s_, _o = c.spine.project(np.array([p_[0]]), np.array([p_[1]]))
                out.append((float(np.asarray(s_).ravel()[0]), p_[4]))
        return out

    c.end_legs_of = lambda nm: list(END_LEGS.get(nm, []))
    c.held = frozenset(geo.get('held') or ())      # (the plan's HELD lanes: its pairs as whole_snap --pairs laid them)
    c.cross_of = lambda nm: CROSS.get(nm)
    c.ends_of = lambda nm: ENDS.get(nm)
    c.virtual_of = virtual_of
    c._virtual_of_plain = lambda unrouted: [pc for om in unrouted for pc in P.get(om, ())]   # a pair's centreline
    c.layer_profile = layer_profile
    c.virtual_vias_of = virtual_vias_of
    c.band_of = band_of
    for n, v in geo['lanes'].items():
        # the lane's search window and the pair step's connector points read RUNS off lane_xy ("about a millimetre
        # along the run leaving the end"); a polyline sampled every 0.1 mm has none, so it is simplified to real runs
        # (Douglas-Peucker, half a grid step -- far inside the band); the reservations and bands keep the exact geometry
        c.lane_xy[n] = _simplify([tuple(map(float, p)) for p in v['xy']], ctx.cfg.grid_step / 2)
    sc = getattr(c, 'sched_cur', None)
    if sc is not None:
        for n in c.members:
            if sc.page.get(n) is None:
                sc.page[n] = 0
    c._geo = geo
    return c
