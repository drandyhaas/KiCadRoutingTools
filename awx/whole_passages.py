"""whole_passages.py -- what a bus's lanes go round, and how many of them fit between: the FIXED COPPER piece by piece (fixed_copper: the layer walls, whole_cells, and
the embedding in board xy, whole_embed, read the same list; keepout_pieces and island_boxes are parts of it others read alone), and the PASSAGES it leaves
the lanes (passage_rows), which the solve holds each layer's lanes to.

A COLUMN is a line square to a frame's spine at s (whole_frame: the trunk and each ring); on a layer its free RUNS are the stretches a lane's middle may stand on
there (whole_frame.lane_room). A lane's REFERENCE route (references: the frame's taut path, a ring lane's carried to its handoff and round its ring) says
which run it crosses the column in."""
import collections
import functools
import math

import numpy as np
import shapely

import whole_frame


def keepout_pieces(pcb, layn, pmin):
    """[(its index, its label, its layers of `layn`, its boxes)] for each of the board's KEEP-OUT areas that keeps
    tracks off a routing layer (plan_audit.keepout_areas, in its order: the index is the audit's, the label the name
    the audit gives it), as the pieces a lane goes round: the box round an area that fills more than half of it (a
    logo's blob, a rounded square: straight sides for the lanes to stand along), a sparser shape in slabs `pmin` deep.
    An area whose box holds a notch or a hollow several lanes wide is first cut into the few parts that leave it open
    (shape_parts), each a piece of its own, its label the area's with the part's number: whole, an area that runs along two
    sides of a pair of arrays covered both of them and all between, and every lane the ends had put on its layer was
    taken off it, or sent round the box and across the others.
    One reading for everything that lays lanes: the walls' and the embedding's fixed copper, the frame geometry's static copper"""
    import plan_audit as _pa
    from shapely.geometry import Polygon, box as _sbox
    out = []
    for i_, (P_, H_, la_, _bb) in enumerate(_pa.keepout_areas(pcb, layn)):
        la_ = [L_ for L_ in layn if L_ in la_]
        g_ = Polygon(P_, [h_ for h_ in H_]).buffer(0)
        if not la_ or g_.is_empty:
            continue
        parts = shape_parts(g_, 2 * pmin)
        for k_, g_ in enumerate(parts):
            lab_ = f'keepout K{i_}' + (f':{k_ + 1}' if len(parts) > 1 else '')
            gx0, gy0, gx1, gy1 = g_.bounds
            if 2 * g_.area > (gx1 - gx0) * (gy1 - gy0):
                out.append((i_, lab_, la_, [(gx0, gy0, gx1, gy1)]))
                continue
            n_ = max(1, int(math.ceil((gy1 - gy0) / pmin)))
            bxs_ = []
            for j_ in range(n_):
                sl_ = g_.intersection(_sbox(gx0, gy0 + (gy1 - gy0) * j_ / n_, gx1, gy0 + (gy1 - gy0) * (j_ + 1) / n_))
                for part in getattr(sl_, 'geoms', [sl_]):
                    if not part.is_empty and part.area > 0:
                        bxs_.append(tuple(part.bounds))
            if bxs_:
                out.append((i_, lab_, la_, bxs_))
    return out


ROUND = (math.sqrt(2) - 1) / (math.sqrt(2) + 1)       # the widest round place in a corner of the box round a disc, in the disc's radius


def shape_parts(g, room):
    """the shape `g` in the parts whose boxes leave its notches and hollows open: whole, where its box adds no round place of radius
    `room`, nor one wider than the corners of a round shape its size; else cut in two, straight across, at the corner of it that leaves
    the parts' boxes the least to cover, and each part the same. (A bus's stages ask the same areas of the board again and again: worked out once)"""
    return list(_shape_parts(g.wkb, room))


@functools.lru_cache(maxsize=4096)
def _shape_parts(wkb, room):
    from shapely.geometry import box as _box
    out, todo = [], [shapely.from_wkb(wkb)]
    while todo:
        q = todo.pop()
        x0, y0, x1, y1 = b = q.bounds
        wide = max(room, 1.05 * ROUND * min(x1 - x0, y1 - y0) / 2)
        best = None
        if not _box(*b).difference(q).buffer(-wide).is_empty:
            c = np.concatenate([np.asarray(r.coords)[:, :2] for p in getattr(q, 'geoms', [q]) for r in (p.exterior, *p.interiors)])
            for k, (lo, hi) in enumerate(((x0, x1), (y0, y1))):
                at = np.unique(c[:, k])
                at = at[(at > lo + 1e-3) & (at < hi - 1e-3)]
                for v in at[np.unique(np.linspace(0, len(at) - 1, min(len(at), 24)).round().astype(int))] if len(at) else ():
                    two = (_box(x0, y0, v, y1), _box(v, y0, x1, y1)) if k == 0 else (_box(x0, y0, x1, v), _box(x0, v, x1, y1))
                    parts = [p for h in two for r in (q.intersection(h),) for p in getattr(r, 'geoms', [r]) if p.area > 1e-9]
                    cost = sum((p.bounds[2] - p.bounds[0]) * (p.bounds[3] - p.bounds[1]) for p in parts)
                    if best is None or cost < best[0] - 1e-9:
                        best = (cost, parts)
        if best is None:
            out.append(q)
        else:
            todo += best[1]
    return sorted(out, key=lambda q: q.bounds)


def island_boxes(ctx, skip, layn, clr):
    """{(label, layers' places in `layn`): [x0, y0, x1, y1]}: every ISLAND of other parts' pads (whole_ctx.part_islands: pads no lane
    passes between), one box an island and layer set, as the lanes' route goes round it: the search for the ends shuts
    them to its ways (lane_ways)"""
    import round_room
    import whole_ctx
    of, isl = whole_ctx.part_islands(ctx, skip=tuple(skip)), {}
    pads = round_room.Beside(ctx.pcb, layn, 0.0, clr, 0.0, 0.0, skip=set(skip), segments=(), vias=())
    for who, on, lo, hi in zip(pads.pads, pads.on, *(b.tolist() for b in pads.boxes())):
        b = isl.setdefault((of[who], frozenset(np.flatnonzero(on).tolist())), [math.inf, math.inf, -math.inf, -math.inf])
        b[:] = min(b[0], lo[0]), min(b[1], lo[1]), max(b[2], hi[0]), max(b[3], hi[1])
    return isl


def via_box(ctx, v):
    """the box round via v of another net at its reach for a lane: the router's ring about it (pairs.svia_reach)"""
    import pairs
    r = max(v.size / 2, pairs.svia_reach(ctx.cfg, v.x, v.y, v.size))
    return v.x - r, v.y - r, v.x + r, v.y + r


def around(a, b, width):
    """the box round a track's copper from a to b"""
    r = width / 2
    return min(a[0], b[0]) - r, min(a[1], b[1]) - r, max(a[0], b[0]) + r, max(a[1], b[1]) + r


def in_pieces(s, step):
    """track s cut no longer than `step`: [(from, to)]"""
    k = max(1, int(math.ceil(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / step)))
    at = [(s.start_x + (s.end_x - s.start_x) * j / k, s.start_y + (s.end_y - s.start_y) * j / k) for j in range(k + 1)]
    return list(zip(at, at[1:]))


def box_in(hull, tree, last=None):
    """the place in `tree` (an STRtree) of one of its axis-parallel boxes that the CONVEX polygon `hull` meets, the one farthest in; None: it meets none.
    `last`, one found before, is asked first: the next stretch of a run has the same thing inside as often as not. Of two such shapes whose boxes meet, one lies
    wholly outside the line of a side of the hull where they are apart: asked of all boxes near by arrays at once, and the shapes' own test only of a
    box within a hair of touching. (One box met is answer enough: a long stretch of a run through laid copper met a thousand, each tested in turn)"""
    if last is not None and shapely.intersects(hull, tree.geometries[last]):
        return last
    at = tree.query(hull)
    if not len(at):
        return None
    x0, y0, x1, y1 = shapely.bounds(tree.geometries[at]).T
    P = shapely.get_coordinates(hull)
    out = (P[1:] - P[:-1])[:, ::-1] * ((1, -1) if shapely.is_ccw(shapely.get_exterior_ring(hull)) else (-1, 1))
    nx, ny = (out / np.hypot(*out.T)[:, None]).T[:, :, None]
    apart = (nx * (np.where(nx > 0, x0, x1) - P[:-1, :1]) + ny * (np.where(ny > 0, y0, y1) - P[:-1, 1:])).max(0)
    if apart.min() < -1e-7:
        return int(at[apart.argmin()])
    at = at[~(apart > 1e-7)]
    at = at[shapely.intersects(hull, tree.geometries[at])]
    return int(at[0]) if len(at) else None


def on_line(x, y, boxes, reach):
    """does (x, y) stand within `reach` of the line of one of the `boxes`"""
    return any((min(abs(x - b[0]), abs(x - b[2])) < reach and b[1] - reach <= y <= b[3] + reach) or
               (min(abs(y - b[1]), abs(y - b[3])) < reach and b[0] - reach <= x <= b[2] + reach) for b in boxes)


def ends_on(s, boxes, reach):
    """[(from, to)]: the last `reach` of track s at each end of it that stands on the line of one of the `boxes`"""
    ends, ln = ((s.start_x, s.start_y), (s.end_x, s.end_y)), math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
    f = min(1.0, reach / ln) if ln > 1e-9 else 0.0
    return [(a, (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)) for a, b in (ends, ends[::-1]) if on_line(*a, boxes, reach)]


def window(ctx, trk, clr):
    """the board's bounds (x0, y0, x1, y1), less how far a lane's middle keeps off its edge"""
    x0, y0, x1, y1 = ctx.pcb.board_info.board_bounds
    e = (float(getattr(ctx.cfg, 'board_edge_clearance', 0.0) or 0.0) or clr) + trk / 2
    return x0 + e, y0 + e, x1 - e, y1 - e


def fixed_copper(ctx, Fr, layn, trk, clr, via, pitch, own=False):
    """([(x0, y0, x1, y1, its layers' places in `layn`, its name)], [each one's net, a stub's or its via's; else None]): THE FIXED COPPER a bus's lanes go
    round, piece by piece, the one list the walls (whole_cells) and the embedding (whole_embed) read:
    - the arrays' boxes, the source's on every layer. A GROUP's part stands on its pads' layers alone, as the ends and the solve have it
      (whole_frame.Group): closed on every layer, the geometry pushed each lane the plan laid under it out onto the box's edge, into the strip between two parts,
      where they crossed and stood short of a pitch
    - the board's keep-out areas (keepout_pieces), each grown by what it asks past the clearance
    - other nets' vias, at the reach the router's ring has for a lane (pairs.svia_reach), and their tracks, cut short, but what a box covers: a via one that stands on every
      layer, a track one on its own
    - every other part's pads EACH ITS OWN piece, so that no part needs deciding whole: a lane passes between two wherever there is room
    - what ends ON a box's line, which the box was grown to: a stub's last stretch, a track and a clearance long, on its layer, a via on every one. `own`: the bus's own too --
      a lane's end stands inside its own stub's piece, and is read out to the nearest free point --, and its stubs and vias under a group's part that stands open, whole.
      Without it, before the solve, the layer of a lane's via end is not chosen yet"""
    import braid as bd
    import plan_audit
    import round_room
    import whole_ctx
    prs, group, g2 = getattr(ctx, 'pairs', {}) or {}, getattr(Fr, 'group', None), ctx.cfg.grid_step / 2
    every, LI, reach = frozenset(range(len(layn))), {L: i for i, L in enumerate(layn)}, trk + clr
    bus = {ctx.byname[n][0] for n in Fr.M} | {ctx.byname[leg][0] for n in Fr.M for leg in prs.get(n, ()) if leg in ctx.byname}
    arrays = [(tuple(Fr.SB), every, f'src {Fr.src}')] + [
        (tuple(Fr.DBs[r]), frozenset(i for i, L in enumerate(layn) if group is None or L in group.own[r]), f'dest {r}') for r in Fr.DBs]
    out, nets = [(*b, ls, lab) for b, ls, lab in arrays if ls], []

    def covered(x, y, ls):
        return any(b[0] <= x <= b[2] and b[1] <= y <= b[3] for b, on, _lab in arrays if ls <= on)

    def under(x, y):
        return any(b[0] <= x <= b[2] and b[1] <= y <= b[3] for b in (Fr.DBs[r] for r in Fr.dests if group is not None and group.open[r]))

    def put(item, box, ls, kind):
        nets.extend([None] * (len(out) - len(nets)) + [item.net_id if kind in ('stub', 'svia') else None])
        out.append((*box, ls, f'{kind} {whole_ctx.copper_name(ctx, item)}'))
    asks = plan_audit.keepout_clearances(ctx.pcb, layn)
    for i, lab, la, bxs in keepout_pieces(ctx.pcb, layn, max(pitch, reach + 2 * g2)):
        m = max(0.0, asks[i] - clr) if asks[i] is not None else 0.0
        out += [(b[0] - m, b[1] - m, b[2] + m, b[3] + m, frozenset(LI[L] for L in la), lab) for b in bxs]
    tracks = [s for s in ctx.base_segments if s.layer in LI]
    boxes, standing = [a[0] for a in arrays], [v for v in ctx.base_vias if v.net_id not in bus and not covered(v.x, v.y, every)]
    for v in standing:
        put(v, via_box(ctx, v), every, 'via')
    for s in tracks:
        on = frozenset([LI[s.layer]])
        for a, b in in_pieces(s, 0.2) if s.net_id not in bus else ():
            if not (covered(*a, on) and covered(*b, on)):
                put(s, around(a, b, s.width), on, 'track')
    pads = round_room.Beside(ctx.pcb, layn, trk, clr, 0.0, 0.0, skip={Fr.src, *Fr.dests}, segments=(), vias=())
    out += [(*lo, *hi, frozenset(np.flatnonzero(on).tolist()), name) for lo, hi, on, name in zip(*(b.tolist() for b in pads.boxes()), pads.on, pads.name)]
    for s in tracks:
        for a, b in ends_on(s, boxes, reach) if own or s.net_id not in bus else ():
            put(s, around(a, b, s.width), frozenset([LI[s.layer]]), 'stub')
    have, near = {(round(v.x, 4), round(v.y, 4)) for v in standing}, via / 2 + clr + g2 + bd.VIA_NEED
    rest = [v for v in ctx.base_vias if (own or v.net_id not in bus) and (round(v.x, 4), round(v.y, 4)) not in have]
    for v in rest:
        if on_line(v.x, v.y, boxes, near):
            put(v, via_box(ctx, v), every, 'svia')
    if own:
        for s in tracks:
            for a, b in in_pieces(s, 0.2) if s.net_id in bus else ():
                if under(*a) or under(*b):
                    put(s, around(a, b, s.width), frozenset([LI[s.layer]]), 'stub')
        for v in rest:
            if v.net_id in bus and under(v.x, v.y) and not on_line(v.x, v.y, boxes, near):
                put(v, via_box(ctx, v), every, 'svia')
    return out, nets + [None] * (len(out) - len(nets))


def passage_rows(runs, lanes, pitch):
    """WHAT ONE LAYER'S FREE RUNS HOLD at one column: [(lanes, (first run, last run), room)] of the lanes `lanes` [(lane, its
    reference's offset there, its width, near one of its ends)] -- together they need more than those runs have, so not all
    of them can be on the layer there. A lane within a face zone of its own end whose reference runs in a gap is in that gap:
    its end stands there. Any other may be in any: it passes what stands between two gaps on either side, and which is the
    embedding's to choose -- one whose reference runs onto a pad steps aside, either way. Held everywhere to the gap nearest
    its reference, eight of 62 plans that were laid clean had a lane or more too many: five in one gap between two vias,
    the open board beside them"""
    if not runs:
        return []                       # (a layer shut across the lanes' way is a layer wall, whole_cells.walls)
    # (whole lanes to a run, where no pair is among them: half a lane's room in each of two gaps is no lane's)
    whole = all(abs(w - pitch) < 1e-3 for _n, _o, w, _e in lanes)          # (the solve's widths are whole microns)
    size = [(math.floor((r[1] - r[0]) / pitch + 1e-6) + 1) * pitch if whole else r[1] - r[0] + pitch for r in runs]
    room = lambda a, b: sum(size[a:b + 1])          # noqa: E731
    near, out = collections.defaultdict(list), []
    for n, o, w, at_end in lanes:
        j = next((j for j, r in enumerate(runs) if r[0] - 1e-9 <= o <= r[1] + 1e-9), None) if at_end else None
        if j is not None:
            near[j].append((n, w))
    for j, ns in sorted(near.items()):
        if sum(w for _n, w in ns) > room(j, j) + 1e-9:
            out.append(([n for n, _w in ns], (j, j), room(j, j)))
    if len(runs) > 1 or len(near.get(0, ())) < len(lanes):
        if sum(w for _n, _o, w, _e in lanes) > room(0, len(runs) - 1) + 1e-9:
            out.append(([n for n, _o, _w, _e in lanes], (0, len(runs) - 1), room(0, len(runs) - 1)))
    return out


def route_coords(Fr, G):
    """(Hn, rs, entry, end, tend, u_ring) as whole_solve reads a frame: each ring lane's ring start, each ring's route
    origin (a geometry column ahead of every handoff), each lane's entry, landing and where it leaves the trunk, and a
    ring lane's route u at ring coordinate s_b"""
    spine, bname, ring_of, Hk = Fr.spine, Fr.cls, Fr.rings, Fr.Hk
    Hn = {n: Hk[bname[n]] for n in bname}
    GG = 2 * G
    rs = {}
    for k_, b_ in ring_of.items():
        sbs = [b_.project_pt(spine.xy(Hk[k_], Fr.o_h[n]))[0] for n in Fr.M if bname.get(n) == k_]
        rs[k_] = math.ceil(max(sbs) / GG - 1e-9) * GG
    entry = {n: Fr.st[n][0] for n in Fr.M}

    def u_ring(n, s_b):
        return Hn[n] + (s_b - rs[bname[n]])
    end = {}
    for n in Fr.M:
        if n in bname:
            end[n] = u_ring(n, ring_of[bname[n]].project_pt(Fr.land[n])[0])
        else:
            end[n] = spine.project_pt(Fr.land[n])[0]
    tend = {n: (Hn[n] if n in bname else end[n]) for n in Fr.M}
    return Hn, rs, entry, end, tend, u_ring


def references(ctx, Fr, G, rs, end, pitch, trk, clr):
    """{lane: [(u, x, y)]}: each lane's REFERENCE route on the board in its route coordinate, every G of u -- the
    frame's mid path on the trunk; a ring lane's ramped at 45 degrees onto its handoff offset, then out to its ring's
    standoff (a pair: its landing's offset), held there and in to its landing (whole_geo's references)"""
    import pairs as _pairs
    prs = getattr(ctx, 'pairs', {}) or {}
    M, spine, bname, ring_of, Hk = list(Fr.M), Fr.spine, Fr.cls, Fr.rings, Fr.Hk
    Hn = {n: Hk[bname[n]] for n in bname}
    u_ring = lambda n, s_b: Hn[n] + (s_b - rs[bname[n]])
    dc_ = Fr.dpads
    DCEN_ = (sum(x_ for x_, _y in dc_) / len(dc_), sum(y_ for _x, y_ in dc_) / len(dc_))
    deps_ = [abs(ring_of[bname[n]].project_pt(Fr.land[n])[1]
                 - ring_of[bname[n]].project_pt(_pairs.mid(*ctx.pair_ends[n][1]))[1])
             for n in M if n in bname and n in prs]
    STAND_ = max(deps_) if deps_ else _pairs.turn_straight_steps(ctx.cfg) * ctx.cfg.grid_step + trk + clr

    def ref_route(n):
        ms_ = np.array([p_[0] for p_ in Fr.mid[n]])
        mo_ = np.array([p_[1] for p_ in Fr.mid[n]])
        r_ = lambda s_: float(np.interp(s_, ms_, mo_))
        s0_ = Fr.st[n][0]
        pts_ = []
        if n not in bname:
            return [(float(s_),) + spine.xy(float(s_), r_(s_)) for s_ in np.arange(s0_, end[n] + 1e-9, G)]
        k_ = bname[n]
        hk_, oh_ = Hk[k_], Fr.o_h[n]
        a_ = max(hk_ - abs(oh_ - r_(hk_)), s0_)
        for s_ in np.arange(s0_, hk_ + 1e-9, G):
            o_ = r_(s_) if s_ <= a_ else r_(a_) + (oh_ - r_(a_)) * (s_ - a_) / max(hk_ - a_, 1e-9)
            pts_.append((float(s_),) + spine.xy(float(s_), o_))
        sp_ = ring_of[k_]
        sb0_, ob0_ = (float(v_) for v_ in sp_.project_pt(spine.xy(hk_, oh_)))
        sb1_, ob1_ = (float(v_) for v_ in sp_.project_pt(Fr.land[n]))
        out_ = 1.0 if ob1_ >= sp_.project_pt(DCEN_)[1] else -1.0
        orun_ = ob1_ if n in prs else ob1_ + out_ * STAND_
        srun_ = sb1_ - (STAND_ + trk + clr)
        sout_ = sb0_ + abs(orun_ - ob0_)
        rp_ = ([(sb0_, ob0_), (sout_, orun_), (srun_, orun_), (sb1_, ob1_)] if sout_ < srun_ else
               [(sb0_, ob0_), (srun_, orun_), (sb1_, ob1_)] if srun_ > sb0_ + 1e-9 else [(sb0_, ob0_), (sb1_, ob1_)])
        for sb_ in np.arange(sb0_, sb1_ + 1e-9, G):
            o_ = float(np.interp(sb_, [q_[0] for q_ in rp_], [q_[1] for q_ in rp_]))
            pts_.append((u_ring(n, float(sb_)),) + sp_.xy(float(sb_), o_))
        return pts_
    return {n: np.array(ref_route(n)) for n in M}


def ref_at(R, u):
    """(x, y) of a reference route R (rows u, x, y) at route u, interpolated"""
    return float(np.interp(u, R[:, 0], R[:, 1])), float(np.interp(u, R[:, 0], R[:, 2]))


def frames(Fr):
    """[(key, spine, ring?)]: the trunk and each ring"""
    return [('T', Fr.spine, False)] + [(k_, sp_, True) for k_, sp_ in sorted(Fr.rings.items())]


def present(Fr, fk, s, entry, tend, end, Hn, u_ring):
    """{lane: its route u} at frame fk's coordinate s: a trunk lane between its entry and where it leaves the trunk, a
    ring lane between its handoff and its landing"""
    if fk == 'T':
        return {n: s for n in Fr.M if entry[n] < s < tend[n]}
    return {n: u_ring(n, s) for n in Fr.M if Fr.cls.get(n) == fk and Hn[n] < u_ring(n, s) < end[n]}
