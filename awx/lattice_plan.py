"""lattice_plan.py -- A ROW PART'S LANES PLANNED BEFORE ANY IS LAID: the order and the layer of every lane round a
boundary outside the part, and the way each takes from its pin to its place there.

THE RING between the part's fan and the boundary is a channel round the part. A lane is a RADIAL IN (its pin straight
out on the pads' layer to its TRACK, a rectangle ring a distance out), a ROUND along that track on a RUNNING layer,
and a RADIAL OUT from the track to its SLOT on the boundary, on its EXIT layer. Radials never cross radials; rounds on
one layer that overlap round the ring take different tracks; a round crosses a radial only on another layer. So any
order at the boundary is reachable, at the price of the ring's depth.

A LANE'S WAY, the cheapest first: 'straight' on the pads' layer (no via); 'via' -- one via at the fan, straight out on
another layer that reaches its destination; 'round' -- a via at its track, round on a running layer, a via at its
slot back to its exit layer, out. A layer REACHES a destination where the destination is drilled, where it is the
pad's own layer and no row of the pad's own part walls it there, or where there is room for a via between the
boundary and the pad (the change is then made past the boundary).

THE PLAN (plan): on every exit layer the slots stand in the order of the lanes' targets round the boundary -- no two
runs beyond it then cross. On the pads' layer the largest set of the lanes headed out of their own face whose targets
stand in their pins' order goes straight; on each layer beneath it, a FAMILY: the largest set of the lanes left whose
targets stand in their pins' order, wherever they are bound, drawn on that one layer (out to a track, round, out at
its slot) with no two crossing; every other lane goes round to a slot between the two lanes of its exit layer its
target lies between. The tracks (_assign) are given so the plan can be drawn; a lane no side's room holds a track for
is FREE, with what stood in its way. Everything is read off the board: the part's rows and pitch, the rules, the
stackup, the zones, the other parts' pads.

The plan lays nothing. lattice_qfn reads it (PLAN_TARGETS): a lane it keeps on the pads' layer, and a family's lane
given a track, is headed for its PLACE there, and the lattice's own search lays it."""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import lattice_array as RE  # noqa: E402


def lis_near(ps, ts, P):
    """the largest subset of lanes (pins at `ps` round a ring P long, ascending; targets at `ts`) whose targets stand in
    their pins' order WITHOUT WINDING: each target read the short way round from its pin, the ring cut where the pins
    stand furthest apart, the last no further than once round past the first. Their indices"""
    import bisect
    n = len(ps)
    if n == 0:
        return []
    r = max(range(n), key=lambda i: (ps[i] - ps[i - 1]) % P)
    seq = [(r + a) % n for a in range(n)]
    T = []
    for a, i in enumerate(seq):
        pu = ps[seq[0]] + ((ps[i] - ps[seq[0]]) % P)
        T.append(pu + ((ts[i] - ps[i] + P / 2) % P - P / 2))
    tails, tidx, par = [], [], {}
    for a, v in enumerate(T):
        pos = bisect.bisect_left(tails, v)
        par[a] = tidx[pos - 1] if pos else None
        if pos == len(tails):
            tails.append(v)
            tidx.append(a)
        else:
            tails[pos], tidx[pos] = v, a
    out, cur = [], tidx[-1] if tidx else None
    while cur is not None:
        out.append(cur)
        cur = par[cur]
    out = out[::-1]
    while len(out) > 1 and T[out[-1]] - T[out[0]] >= P:
        out.pop()
    return [seq[a] for a in out]


def walled(fp, q, L, c, need):
    """pad q (on layer L) stands behind a row of its own part's pads on L, seen from c: the pads between it and c
    leave no gap `need` wide beside its place across the way"""
    ux, uy = c[0] - q.global_x, c[1] - q.global_y
    ax = 0 if abs(ux) >= abs(uy) else 1
    sg = 1.0 if (ux, uy)[ax] > 0 else -1.0
    pos = lambda o: ((o.global_x, o.global_y)[ax], (o.global_x, o.global_y)[1 - ax])  # noqa: E731
    ext = lambda o: ((o.size_x, o.size_y)[ax] / 2, (o.size_x, o.size_y)[1 - ax] / 2)  # noqa: E731
    qa, qc = pos(q)
    front = sorted((pos(o)[1], ext(o)[1]) for o in fp.pads if o is not q and L in o.layers and o.pad_type != 'np_thru_hole'
                   and sg * (pos(o)[0] - qa) > ext(o)[0] + ext(q)[0])
    if not front or qc < front[0][0] - front[0][1] - need or qc > front[-1][0] + front[-1][1] + need:
        return False
    lo, hi = [f_ for f_ in front if f_[0] <= qc], [f_ for f_ in front if f_[0] > qc]
    gaps = []
    if lo and hi:
        gaps.append((hi[0][0] - hi[0][1]) - (lo[-1][0] + lo[-1][1]))
    if len(lo) > 1:
        gaps.append((lo[-1][0] - lo[-1][1]) - (lo[-2][0] + lo[-2][1]))
    if len(hi) > 1:
        gaps.append((hi[1][0] - hi[1][1]) - (hi[0][0] + hi[0][1]))
    return not any(g_ >= need - 1e-9 for g_ in gaps)


def spread(want, pitch, P, order=None, raw=False):
    """places round a ring P long, given in the order they must stand (`want`, each where its lane would stand were it
    alone; `order`: what they are ordered by, the targets -- `want` itself where none), moved the least (their squares)
    so each stands `pitch` at least past the one before: their places, unrolled from the first after the order's widest
    gap (a list in `want`'s order, not folded back onto the ring)"""
    n = len(want)
    if n == 0:
        return []
    order = want if order is None else order
    r = max(range(n), key=lambda i: (order[i] - order[i - 1]) % P) if n > 1 else 0
    u, seq = [], [(r + i) % n for i in range(n)]
    for a, i in enumerate(seq):
        u.append(want[i] % P if a == 0 else u[-1] + ((want[i] - want[seq[a - 1]] + P / 2) % P - P / 2))
    if raw:
        # (`want` as it stands: places along a line, in the order given)
        u, seq = list(want), list(range(n))
    x = [v - a * pitch for a, v in enumerate(u)]
    blocks = []
    for v in x:
        blocks.append([v, 1])
        while len(blocks) > 1 and blocks[-2][0] / blocks[-2][1] > blocks[-1][0] / blocks[-1][1]:
            s_, c_ = blocks.pop()
            blocks[-1][0] += s_
            blocks[-1][1] += c_
    fit = [s_ / c_ for s_, c_ in blocks for _ in range(c_)]
    out = [None] * n
    for a, i in enumerate(seq):
        out[i] = fit[a] + a * pitch
    return out


def plan(pcb, ref, layers, rules, pairs=None):
    """the plan of row part `ref`'s lanes: {'lanes': {net: {...}}, 'sides': {face: {...}}, 'counts': {...}, 'ring'}.
    A lane: its pin and face, p (its pin's place round the ring the fan ends on), t (its target's), its destination's
    part and layer, way ('straight', 'via', 'round', 'unplannable' with why), exit (its layer at the boundary), slot
    (its place round the ring), run (a round's running layer), track, stretch, vias (inside), beyond (changes of layer
    past the boundary).
    `pairs` [(P net, N net, order)]: each a diff pair planned as ONE unit -- one way, one exit layer, its two slots side
    by side in its order (+1 its N's slot after its P's round the ring, -1 before, 0 either), and in no straight set or
    family where its pins stand in the other order (its legs cross: it goes round); a pair whose two lanes the tracks
    part goes free whole"""
    fp = pcb.footprints[ref]
    geo = RE.qfn_geometry(fp)
    if geo is None:
        raise ValueError(f'{ref} is not a row part on four faces')
    faces, (cx, cy), r0 = geo['faces'], geo['c'], geo['r0']
    w, clr, via = max(rules['fan_track'], rules['track']), rules['clearance'], rules['via_size']
    lane_w, via_p = w + clr, via + clr
    # (the pads' copper layer: the first pad's that names one of the board's -- a first pad may be a paste aperture)
    pad_layer = next((l_ for p in fp.pads for l_ in p.layers if l_ in layers), layers[0])
    zone_nets = {z.net_id for z in (pcb.zones or []) if z.net_id}
    pour = {z.layer for z in (pcb.zones or [])}
    others = [l_ for l_ in layers if l_ != pad_layer]
    # (A POUR IS THE LAST RESORT: a lane on a pour's layer cuts the plane, so the layers without one run the lanes, and
    # a pour's only where the stack has no other layer beneath the pads')
    free_run = [l_ for l_ in others if l_ not in pour]
    run_layers = free_run + [l_ for l_ in others if l_ in pour]
    ep = geo['ep']
    cnt = {}
    for ps in faces.values():
        for p in ps:
            cnt[p.net_id] = cnt.get(p.net_id, 0) + 1
    supply = zone_nets | ({ep.net_id} if ep is not None and ep.net_id else set()) | {n for n, c_ in cnt.items() if c_ > 1}
    # ---- the ring the plan is drawn on: the rectangle the fan ends on
    fans = {f: RE.fan_depth(len(ps), geo['pitch'][0 if f in 'NS' else 1], rules)[0] for f, ps in faces.items()}
    D = {f: fans.get(f, max(fans.values())) for f in 'NESW'}
    R0x = max([r0[f] for f in 'WE' if f in r0] or [0.0])
    R0y = max([r0[f] for f in 'NS' if f in r0] or [0.0])
    Hx, Hy = R0x + max(D['W'], D['E']), R0y + max(D['N'], D['S'])
    W_, H_ = 2 * Hx, 2 * Hy
    P = 2 * (W_ + H_)
    span = {'N': (0.0, W_), 'E': (W_, H_), 'S': (W_ + H_, W_), 'W': (2 * W_ + H_, H_)}

    def u_of(x, y, f):
        return {'N': x - (cx - Hx), 'E': W_ + (y - (cy - Hy)), 'S': W_ + H_ + ((cx + Hx) - x), 'W': 2 * W_ + H_ + ((cy + Hy) - y)}[f]

    def face_at(u):
        u %= P
        return 'N' if u < W_ else 'E' if u < W_ + H_ else 'S' if u < 2 * W_ + H_ else 'W'

    def toward(x, y):
        dx, dy = x - cx, y - cy
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return 0.0
        t = min(Hx / abs(dx) if abs(dx) > 1e-12 else 9e9, Hy / abs(dy) if abs(dy) > 1e-12 else 9e9)
        px, py = cx + dx * t, cy + dy * t
        f = ('E' if dx > 0 else 'W') if abs(abs(px - cx) - Hx) < 1e-6 else ('S' if dy > 0 else 'N')
        return u_of(px, py, f) % P
    # ---- the lanes: a signal pin and the nearest pad of its net on another part
    L, dest_pads = {}, []
    for f, ps in faces.items():
        for p in ps:
            if not p.net_id or p.net_id in supply or p.net_id not in pcb.nets:
                continue
            oth = [q for q in pcb.nets[p.net_id].pads if q.component_ref != ref]
            if not oth:
                continue
            q = min(oth, key=lambda q: (math.hypot(q.global_x - p.global_x, q.global_y - p.global_y), q.component_ref))
            xy = ((p.global_x, cy - Hy) if f == 'N' else (p.global_x, cy + Hy) if f == 'S' else
                  (cx - Hx, p.global_y) if f == 'W' else (cx + Hx, p.global_y))
            dl = None if q.drill else next((l_ for l_ in q.layers if l_ in layers), None)
            gap = max(abs(q.global_x - cx) - q.size_x / 2 - Hx, abs(q.global_y - cy) - q.size_y / 2 - Hy, 0.0)
            wl = dl is not None and walled(pcb.footprints[q.component_ref], q, dl, (cx, cy), w + 2 * clr)
            dest_pads.append(q)
            L[p.net_name or str(p.net_id)] = dict(pin=p.pad_number, face=f, p=u_of(xy[0], xy[1], f) % P, t=toward(q.global_x, q.global_y),
                                                  dest=q.component_ref, dest_layer=dl, walled=wl, gap=gap, way=None)
    names = sorted(L, key=lambda k: L[k]['p'])
    # ---- THE PAIRS: each one unit (unit: a net -> its pair), crossed where its pins stand in the other order
    unit, crossed = {}, set()
    for pn, nn, sg in pairs or ():
        if pn in L and nn in L:
            unit[pn] = unit[nn] = (pn, nn, sg)
            d_ = (L[nn]['p'] - L[pn]['p'] + P / 2) % P - P / 2
            if sg and d_ * sg < 0:
                crossed.add(pn)

    def mean_(a, b):
        return (a + ((b - a + P / 2) % P - P / 2) / 2) % P

    def units(ks, ok):
        """lanes `ks` with each pair's two (both in ks, `ok` for it) as one: [(p, t, [members])]"""
        out, seen = [], set()
        for k in ks:
            u = unit.get(k)
            if u is None:
                out.append((L[k]['p'], L[k]['t'], [k]))
            elif u[0] not in seen:
                seen.add(u[0])
                if u[0] in ks and u[1] in ks and ok(u):
                    out.append((mean_(L[u[0]]['p'], L[u[1]]['p']), mean_(L[u[0]]['t'], L[u[1]]['t']), [u[0], u[1]]))
        return out
    # (where a lane stands once its face's fan has spread it: its place from the face's middle, by the fan's pitch)
    for v in L.values():
        f = v['face']
        pit = geo['pitch'][0 if f in 'NS' else 1]
        mid = span[f][0] + span[f][1] / 2
        v['pd'] = (mid + (v['p'] - mid) * max(1.0, RE.fan_depth(len(faces[f]), pit, rules)[2] / pit)) % P

    def reaches(k, E):
        """layer E reaches lane k's destination (decision A): the changes of layer it still needs past the boundary,
        None where it needs one and no via fits between the fan and the pad"""
        v = L[k]
        if v['dest_layer'] is None:
            return 0
        if E == v['dest_layer'] and not v['walled']:
            return 0
        return 1 if v['gap'] >= via_p + lane_w else None
    # ---- who goes straight: a layer at a time, the largest set already in target order that the layer reaches
    # (A LAYER CARRIES ROUNDS OR RADIALS OUT, not both, wherever the stack allows: a radial out crosses every round of
    # its own layer that passes its slot on a deeper track. So the first layer beneath the pads' without a pour is the
    # rounds'; the straight sets take the pads' layer and the other layers without a pour)
    on = {E: [] for E in layers}
    # (A LAYER'S FAMILY: on each layer beneath the pads' the largest set of the lanes left whose targets stand in their
    # pins' order, WHEREVER they are bound: such a set is drawn on that one layer with no two of them crossing -- each
    # from its dive out to a track, round, and out at its slot on that same layer, one via -- and its order at the
    # boundary is its targets'. The layers without a pour first, a pour's after)
    fam_layers = free_run + [l_ for l_ in others if l_ in pour]
    for E in [pad_layer] + fam_layers:
        # (...on the pads' layer, of the lanes headed out of their own face: a lane bound for another side leaves on
        # that side, in its place among the lanes there -- brought round inside the ring, not beyond it)
        own = E == pad_layer
        cand = [k for k in names if L[k]['way'] is None and reaches(k, E) is not None and (not own or face_at(L[k]['t']) == L[k]['face'])]
        # (a pair one unit, and in no straight set or family where its legs cross)
        cu = units(cand, lambda u: u[0] not in crossed)
        for i_ in lis_near([c_[0] for c_ in cu], [c_[1] for c_ in cu], P):
            for k in cu[i_][2]:
                if own:
                    L[k].update(way='straight' if E == pad_layer else 'via', exit=E, vias=0 if E == pad_layer else 1, beyond=reaches(k, E))
                else:
                    L[k].update(way='round', exit=E, run=E, fam=E, vias=1, beyond=reaches(k, E))
                on[E].append(k)
    # ---- the rest go round, on the rounds' layer: out on it (one via) or back on another layer at the slot (two)
    run0 = run_layers[0] if run_layers else None
    for k in names:
        v = L[k]
        if v['way'] is not None:
            continue
        # (a pair's two on one exit layer: the layer the two reach for least)
        ms = [k] if k not in unit else [m_ for m_ in unit[k][:2]]
        opts = []
        for i_, E in enumerate(layers):
            chs = [reaches(m_, E) for m_ in ms]
            if None in chs or run0 is None or (E in pour and E != run0):
                continue
            opts.append((sum((1 if E == run0 else 2) + ch for ch in chs), sum(0 if E == (L[m_]['dest_layer'] or E) else 1 for m_ in ms), i_, E, chs))
        if not opts:
            for m_ in ms:
                L[m_].update(way='unplannable', why='no layer reaches its destination: a pad on one layer'
                             + (', walled by its own part\'s row,' if L[m_]['walled'] else '') + f' {L[m_]["gap"]:.2f} mm past the fan, no room for a via before it'
                             + ('' if len(ms) == 1 else ' (or its pair\'s other)'))
            continue
        _nv, _d, _i, E, chs = min(opts)
        for m_, ch in zip(ms, chs):
            L[m_].update(way='round', exit=E, run=run0, vias=(1 if E == run0 else 2), beyond=ch)
            on[E].append(m_)
    track_need = lane_w
    # ---- THE SLOTS: on every exit layer the lanes stand in their targets' order, a lane's pitch apart -- a straight
    # lane as near straight out of its pin as that leaves it, a lane that goes round as near its target (its way round
    # is made inside the ring, where it is planned, not beyond it)
    # (a lane that goes round comes up to its exit layer by a via ON its track, at its slot -- the lanes of that layer
    # beside it pass that via on their way out, so their slots stand a via's room apart, on the via sites' own pitch:
    # half a pin's)
    vneed = max(via / 2 + clr + w / 2, via / 2 + clr + 0.005 + rules['track'] / 2 + rules.get('grid', 0.025) / 2)
    ux, uy = geo['pitch'][0] / 2, geo['pitch'][1] / 2
    up = lambda v_, u_: u_ * math.ceil(v_ / u_ - 1e-9)      # noqa: E731
    slot_p = {}
    for E in layers:
        ks = sorted(on[E], key=lambda k: (L[k]['t'], k))
        bar_ = (via / 2 + clr + w / 2) if E == pad_layer else vneed
        bar_ = max(bar_, via_p)
        slot_p[E] = max(up(bar_, ux), up(bar_, uy)) if any(L[k]['way'] == 'round' and not L[k].get('fam') for k in ks) else lane_w
        # (the slots no nearer each other than the route beyond lays two tracks: the hand-off's pitch where the lattice's own is finer)
        slot_p[E] = max(slot_p[E], rules.get('handoff_pitch', 0.0))
        if any(L[k].get('fam') == E for k in ks):
            # (a family's slots stand in its PINS' order, each moved the least from its target that order allows)
            # (...read along the ring unrolled from the pins' widest gap: a lane's target the short way from its own
            # pin, the whole family within once round)
            ks = sorted(ks, key=lambda k: (L[k]['p'], k))
            r = max(range(len(ks)), key=lambda i: (L[ks[i]]['p'] - L[ks[i - 1]]['p']) % P) if len(ks) > 1 else 0
            ks = ks[r:] + ks[:r]
            # (a crossed pair's two side by side in its order, not its pins')
            for i_ in range(len(ks) - 1):
                a_, b_ = ks[i_], ks[i_ + 1]
                if a_ in unit and unit[a_] == unit.get(b_) and unit[a_][2] and (a_ == unit[a_][1]) == (unit[a_][2] > 0):
                    ks[i_], ks[i_ + 1] = b_, a_
            pu = [L[ks[0]]['p'] + ((L[k]['p'] - L[ks[0]]['p']) % P) for k in ks]
            T = [pu[a] + ((L[k]['t'] - L[k]['p'] + P / 2) % P - P / 2) for a, k in enumerate(ks)]
            mid = sorted(T)[len(T) // 2]
            half = max((P - slot_p[E]) / 2 - len(ks) * slot_p[E] / 2, P / 8)
            T = [min(max(t_, mid - half), mid + half) for t_ in T]
            got = spread(T, slot_p[E], P, raw=True)
            for a, k in enumerate(ks):
                L[k]['unrolled'] = (pu[a], got[a])
        else:
            if unit:
                # (a pair's two at their mean target, side by side in its order)
                tu = {k: (mean_(L[unit[k][0]]['t'], L[unit[k][1]]['t']), unit[k][0], int((k == unit[k][1]) == (unit[k][2] >= 0)))
                      if k in unit and unit[k][0] in ks and unit[k][1] in ks else (L[k]['t'], k, 0) for k in ks}
                ks = sorted(ks, key=lambda k: tu[k])
                got = spread([tu[k][0] if L[k]['way'] == 'round' else L[k]['p'] for k in ks], slot_p[E], P, [tu[k][0] for k in ks])
            else:
                got = spread([L[k]['t'] if L[k]['way'] == 'round' else L[k]['p'] for k in ks], slot_p[E], P, [L[k]['t'] for k in ks])
        for k, s_ in zip(ks, got):
            L[k]['slot'] = s_ % P
    # ---- THE ROOM a side leaves the ring: a round runs beneath the pads' layer, so what stands in its way is a
    # drilled pad, a pad on a layer beneath, a destination's pad (the boundary stands short of it) and the outline
    room = {f: 9e9 for f in 'NESW'}
    block = {f: None for f in 'NESW'}
    mine = {id(p) for p in fp.pads}
    dst = {id(q) for q in dest_pads}
    for f_ in pcb.footprints.values():
        for p in f_.pads:
            if id(p) in mine or p.pad_type == 'np_thru_hole':
                continue
            if not (p.drill or id(p) in dst or any(l_ in others or l_ == '*.Cu' for l_ in p.layers)):
                continue
            for f in 'NESW':
                a_, c_ = RE._NRM[f]
                d = (a_ * (p.global_x - cx) - p.size_x / 2 - Hx) if a_ else (c_ * (p.global_y - cy) - p.size_y / 2 - Hy)
                lat = (abs(p.global_y - cy) - p.size_y / 2 - Hy) if a_ else (abs(p.global_x - cx) - p.size_x / 2 - Hx)
                # (short of a destination's pad by a via's room and a lane's: decision A's change of layer fits there)
                d -= (via_p + lane_w) if id(p) in dst else (clr + w / 2)
                if lat < 0 and -via_p - 2 * lane_w < d and d < room[f]:
                    room[f], block[f] = max(d, 0.0), p.component_ref
    bb = pcb.board_info.board_bounds
    if bb:
        for f, v_ in (('W', cx - bb[0] - Hx), ('E', bb[2] - cx - Hx), ('N', cy - bb[1] - Hy), ('S', bb[3] - cy - Hy)):
            if v_ - rules.get('edge', 0.3) - w / 2 < room[f]:
                room[f], block[f] = max(v_ - rules.get('edge', 0.3) - w / 2, 0.0), 'the outline'
    # ---- THE TRACKS (_assign): every lane that goes round gets a way round, a running layer and a track such that the
    # plan can be drawn. A lane no layer has a track for within the sides' room is laid FREE: it leaves where it can,
    # its way round left to the route beyond

    def overlap(lo1, n1, lo2, n2):
        return (lo2 - lo1) % P < n1 + via_p or (lo1 - lo2) % P < n2 + via_p
    rounds = []
    for k in names:
        v = L[k]
        if v['way'] != 'round':
            continue
        cw, ccw = (v['slot'] - v['p']) % P, (v['p'] - v['slot']) % P
        v['stretch'] = (v['p'], cw) if cw <= ccw else (v['slot'], ccw)
        rounds.append(k)
    # ---- UNDER THE PART: a lane bound for the face opposite its pin's crosses beneath the part on a running layer, where
    # the vias the board carries there (the exposed pad's) leave a channel -- it takes no track of the ring. A layer's
    # channels across, each way: the open stretches between those vias' bars, a lane's pitch a track
    hx_, hy_ = max([r0[f] for f in 'WE' if f in r0] or [0.0]), max([r0[f] for f in 'NS' if f in r0] or [0.0])
    inside_v = [(v_.x - cx, v_.y - cy, v_.size / 2 + clr + w / 2) for v_ in (pcb.vias or []) if abs(v_.x - cx) < hx_ and abs(v_.y - cy) < hy_]

    def channels(ax, half):
        bars = sorted((v_[ax] - v_[2], v_[ax] + v_[2]) for v_ in inside_v)
        n_, at = 0, -half
        for lo_, hi_ in bars + [(half, half)]:
            if lo_ - at > 0:
                n_ += int((lo_ - at) / lane_w + 1e-9)
            at = max(at, hi_)
        return n_
    chan = {R_: {'NS': channels(0, hx_), 'WE': channels(1, hy_)} for R_ in run_layers}
    chan0 = {R_: dict(c_) for R_, c_ in chan.items()}
    opposite = {'N': 'S', 'S': 'N', 'W': 'E', 'E': 'W'}
    got_ = _assign(L, names, rounds, run_layers, layers, P, span, room, block, chan, lane_w, via_p, vneed,
                   {f: up(track_need, ux if f in 'WE' else uy) for f in 'NESW'}, vneed - via / 2 - clr + max(ux, uy), opposite, face_at, on)
    cap, rp_f, off0 = got_['cap'], got_['rp'], got_['off0']
    # (a pair whose two lanes the tracks part goes free whole)
    for pn, nn, _sg in sorted(set(unit.values())):
        a_, b_ = L[pn], L[nn]
        if (a_['way'], a_.get('exit'), a_.get('fam')) != (b_['way'], b_.get('exit'), b_.get('fam')):
            whys = {id(v_): v_.get('why') or f'goes {v_["way"]}' for v_ in (a_, b_)}
            for v_, o_ in ((a_, b_), (b_, a_)):
                if v_['way'] != 'free' and v_.get('exit') in on and any(x_ in (pn, nn) for x_ in on[v_['exit']]):
                    on[v_['exit']] = [x_ for x_ in on[v_['exit']] if x_ not in (pn, nn)]
                if v_['way'] not in ('free', 'unplannable'):
                    v_.update(way='free', why='its pair\'s other lane: ' + whys[id(o_)], vias=1, beyond=None)
    # ---- the ring's depth on each side (decision B): its tracks, a lane's pitch each, and a via's room past the last
    sides = {}
    for f in 'NESW':
        over = [v['track'] for v in L.values() if v['way'] == 'round' and overlap(v['stretch'][0], v['stretch'][1], span[f][0], span[f][1] - via_p)]
        over += [v['vline'] for v in L.values() if v['way'] == 'round' and face_at(v['slot']) == f]
        nt = (max(over) + 1) if over else 0
        # (the first track a track's half and a site's step past the fan; a track's pitch each; past the last, a lane's
        # pitch to the boundary, and a site's step the boundary may stand short by)
        need = (off0 + (nt - 1) * rp_f[f] + lane_w + (ux if f in 'WE' else uy)) if nt else lane_w
        sides[f] = dict(fan=round(D[f], 3), tracks=nt, cap=cap[f], depth=round(min(need, room[f]), 3),
                        room=round(min(room[f], 99.0), 3), stands=block[f])
    ways = {}
    for v in L.values():
        ways[v['way']] = ways.get(v['way'], 0) + 1
    counts = dict(lanes=len(L), ways=ways, vias_inside=sum(v.get('vias', 0) for v in L.values() if v['way'] not in ('unplannable',)),
                  vias_beyond=sum(v.get('beyond') or 0 for v in L.values() if v['way'] != 'unplannable'),
                  on_pour=sum(1 for v in L.values() if v['way'] in ('via', 'round') and (v.get('run') in pour or v.get('exit') in pour)),
                  chords=sum(1 for v in L.values() if v.get('chord')), channels=chan0,
                  unplannable=sorted(k for k, v in L.items() if v['way'] == 'unplannable'))
    return dict(lanes=L, sides=sides, counts=counts, ring=dict(c=(cx, cy), half=(Hx, Hy), P=P, pad_layer=pad_layer, run_layers=run_layers,
                                                              pour=sorted(pour), slot_pitch=slot_p, lane_w=lane_w, via_p=via_p, track_need=track_need))


def _assign(L, names, rounds, run_layers, layers, P, span, room, block, chan, lane_w, via_p, vneed, rp, off0, opposite, face_at, on):
    """THE TRACKS, EXACT: every lane that goes round gets a way round (the shorter first), a running layer and a track
    such that the plan can be DRAWN -- on one layer, a lane whose track passes another's pin stands outside it (the
    other's way from its dive out to its own track would cross it), a lane whose track passes another's slot stands
    inside it where the other leaves on that layer; two lanes on one track of one layer never overlap, a lane's via on
    its track at its slot is no other layer's lane's track; a lane straight out on a layer (one via at the fan) is a
    wall to that layer's tracks. A layer at a time (those without a pour first): the lanes in the order that puts the
    inner before the outer, each on the lowest track that stands; a lane in a ring of such demands, or with no track
    within its sides' room, goes on to the other way round, then to the next layer, then beneath the part, and is
    FREE where none holds it -- with what stood in its way. Returns {'cap': the tracks each side holds, 'rp': their
    pitch, 'off0': the first one's offset past the fan}"""
    pad_ = lane_w / 2
    cap = {f: (int((room[f] - lane_w - off0) / rp[f] + 1e-9) + 1) if room[f] >= lane_w + off0 else 0 for f in 'NESW'}

    def inside(u, I):
        return pad_ < (u - I[0]) % P < I[1] - pad_

    def ovl(I, J):
        return (J[0] - I[0]) % P < I[1] + via_p or (I[0] - J[0]) % P < J[1] + via_p

    def near(u, I):
        return (u - I[0] + via_p) % P < I[1] + 2 * via_p

    def sides_of(I):
        return [f for f in 'NESW' if ovl(I, (span[f][0], span[f][1] - via_p))] if I[1] > 0 else [face_at(I[0])]
    radials = [(L[k]['p'], L[k]['exit']) for k in names if L[k]['way'] == 'via']
    placed = {R_: [] for R_ in run_layers}         # layer -> [(stretch, lane, track, where it leaves the fan)]
    seq = []

    def ways(k):
        v = L[k]
        cw, ccw = (v['slot'] - v['p']) % P, (v['p'] - v['slot']) % P
        a, b = ((v['p'], cw), 1), ((v['slot'], ccw), -1)
        if v.get('fam') and v.get('unrolled'):
            # (a family's lane goes the way its slot stands from its pin in the family's own unrolling)
            return [a, b] if v['unrolled'][1] >= v['unrolled'][0] else [b, a]
        return [a, b] if cw <= ccw else [b, a]

    def below_in(y, Ry, uy_, Ix, Rx):
        """...by y's way from its dive at the fan out to its track"""
        return Ry == Rx and inside(uy_, Ix)

    def below_out(y, Iy, Ry, x, Rx):
        """...by x's way from its track out to its slot (on its exit layer, and on its running layer)"""
        return (L[x]['exit'] == Ry or Rx == Ry) and inside(L[x]['slot'], Iy)

    def below(y, Iy, Ry, uy_, x, Ix, Rx):
        """lane y's track must stand beneath lane x's"""
        return below_in(y, Ry, uy_, Ix, Rx) or below_out(y, Iy, Ry, x, Rx)

    def fit(k, I, R_, u):
        v = L[k]
        if any(Lr == R_ and inside(ur, I) for ur, Lr in radials):
            return None, 'a lane straight out on its layer'
        lo_t, hi_t = 0, 10 ** 6
        for R2, lst in placed.items():
            for J, j, t_, uj in lst:
                b1, b2 = below(j, J, R2, uj, k, I, R_), below(k, I, R_, u, j, J, R2)
                if b1 and b2:
                    return None, f'{j} both inside and outside it'
                if b1:
                    lo_t = max(lo_t, t_ + 1)
                if b2:
                    hi_t = min(hi_t, t_ - 1)
        dv = max(int(math.ceil(vneed / min(rp.values()) - 1e-9)), 1)
        tight = min(sides_of(I), key=lambda f: cap[f])
        # (a lane beneath the part comes out on the fan's own line: that track stands wherever the lattice does)
        hi_c = max(cap[tight] - 1, 0 if I[1] == 0 else -1)
        via2 = v['exit'] != R_
        # (ITS VIA AT THE OUTER END: on the last track's line of its slot's side, past every track that passes its slot --
        # it goes straight out on its running layer from its own track to it. A via stands through every layer: no
        # lane of any layer passes its column but a via's room beneath it)
        vk = cap[face_at(v['slot'])] - 1
        if via2 and vk < 0:
            return None, f'side {face_at(v["slot"])} holds no track for its via ({block[face_at(v["slot"])]} stands there, {min(room[face_at(v["slot"])], 99.0):.2f} mm past the fan)'
        for t in range(lo_t, min(hi_t, hi_c) + 1):
            bad = False
            for R2, lst in placed.items():
                for J, j, t_, uj in lst:
                    vj = L[j]['exit'] != R2
                    if t_ == t and R2 == R_ and ovl(I, J):
                        bad = True
                    # (a via at the outer line: every track that passes its place beneath it)
                    elif vj and j != k and near(L[j]['slot'], I) and t > L[j]['vline'] - dv:
                        bad = True
                    elif via2 and near(v['slot'], J) and t_ > vk - dv:
                        bad = True
                    # (a via on a track beneath, on any layer, at this lane's way out of its dive; this lane's via
                    # on another's way out of its dive)
                    elif t_ < t and vj and abs((L[j]['slot'] - u + P / 2) % P - P / 2) < vneed:
                        bad = True
                    elif t_ > t and via2 and abs((v['slot'] - uj + P / 2) % P - P / 2) < vneed:
                        bad = True
                    if bad:
                        break
                if bad:
                    break
            if not bad:
                return t, None
        if hi_t < lo_t:
            return None, 'the lanes that stand leave it no track between them'
        return None, (f'side {tight} holds {cap[tight]} track(s) in {min(room[tight], 99.0):.2f} mm past the fan ({block[tight]} stands there)'
                      if lo_t > hi_c or hi_c < hi_t else 'no track free between the lanes that stand')

    def put(k, I, d, R_, t, u, chord=False):
        v = L[k]
        placed[R_].append((I, k, t, u))
        v.update(way='round', run=R_, track=t, stretch=I, dir=d, vias=1 if v['exit'] == R_ else 2, ord=len(seq), chord=chord,
                 vline=max(cap[face_at(v['slot'])] - 1, t))
        seq.append(k)
    under = {R_: [] for R_ in run_layers}          # layer -> the ways beneath the part: (pin's place, slot's place)

    def crosses(k, R_):
        a, b = L[k]['p'], L[k]['slot']
        n_ = (b - a) % P
        return any((0 < (c - a) % P < n_) != (0 < (e - a) % P < n_) for c, e in under[R_])
    why = {}

    def layer_pass(R_, ks):
        """lanes ks on layer R_, the inner before the outer; those that take no track there"""
        cand = {k: ways(k)[0] for k in ks}

        def e_in(y, x):
            return below_in(y, R_, L[y]['p'], cand[x][0], R_)

        def e_out(y, x):
            return below_out(y, cand[y][0], R_, x, R_)
        pred = {x: {y for y in cand if y != x and (e_in(y, x) or e_out(y, x))} for x in cand}
        rem, deferred = set(cand), []
        while rem:
            ready = [x for x in rem if not (pred[x] & rem)]
            if ready:
                x = min(ready, key=lambda x: (L[x].get('fam') != R_, cand[x][0][1], x))
                t, wy = fit(x, cand[x][0], R_, L[x]['p'])
                rem.discard(x)
                if t is None:
                    deferred.append(x)
                    why[x] = wy
                else:
                    put(x, cand[x][0], cand[x][1], R_, t, L[x]['p'])
                continue
            # (A RING OF DEMANDS -- lanes each to stand inside the next: the one in the most of them is put off)
            x = max(rem, key=lambda x: (len(pred[x] & rem), cand[x][0][1], x))
            rem.discard(x)
            deferred.append(x)
            why[x] = 'lanes that must each stand inside the other: ' + ', '.join(sorted(pred[x] & (rem | {x}))[:4])
        left = []
        for x in deferred:
            for I, d in ways(x):
                t, wy = fit(x, I, R_, L[x]['p'])
                if t is not None:
                    put(x, I, d, R_, t, L[x]['p'])
                    break
            else:
                left.append(x)
        return left
    # (THE FAMILIES first, each on its own layer: no two of a family cross, so each finds its track)
    todo = [k for k in rounds if not L[k].get('fam')]
    for R_ in run_layers:
        todo += layer_pass(R_, [k for k in rounds if L[k].get('fam') == R_])
    # (BENEATH THE PART then: a lane bound for the face opposite its pin's, where a channel is left -- it comes out at
    # its slot's place and takes the lowest track there)
    for k in sorted(todo, key=lambda k: (-L[k]['stretch'][1], k)):
        v = L[k]
        if face_at(v['slot']) != opposite[v['face']] or not chan:
            continue
        ax = 'NS' if v['face'] in 'NS' else 'WE'
        for R_ in run_layers:
            if chan[R_][ax] <= 0 or crosses(k, R_):
                continue
            t, _why = fit(k, (v['slot'], 0.0), R_, v['slot'])
            if t is not None:
                chan[R_][ax] -= 1
                under[R_].append((v['p'], v['slot']))
                put(k, (v['slot'], 0.0), 0, R_, t, v['slot'], chord=True)
                break
    todo = [k for k in todo if not L[k].get('chord')]
    for i_, R_ in enumerate(run_layers):
        # (a family's lane on its own layer first; on a later layer where that leaves it no track)
        now = [k for k in todo if L[k].get('fam') not in run_layers[i_ + 1:]]
        todo = layer_pass(R_, now) + [k for k in todo if k not in now]
    # (...and beneath the part at last, whichever face it is bound for)
    for k in list(todo):
        v = L[k]
        if not chan or face_at(v['slot']) == v['face']:
            continue
        ax = 'NS' if v['face'] in 'NS' else 'WE'
        for R_ in run_layers:
            if chan[R_][ax] <= 0 or crosses(k, R_):
                continue
            t, _why = fit(k, (v['slot'], 0.0), R_, v['slot'])
            if t is not None:
                chan[R_][ax] -= 1
                under[R_].append((v['p'], v['slot']))
                put(k, (v['slot'], 0.0), 0, R_, t, v['slot'], chord=True)
                todo.remove(k)
                break
    for k in todo:
        v = L[k]
        v.update(way='free', why='no track on its way round: ' + (why.get(k) or 'none'), vias=1, beyond=None)
        on[v['exit']].remove(k)
    # (each via's line at last: a via's room past the deepest track of any layer that passes its slot -- no further)
    dv = max(int(math.ceil(vneed / min(rp.values()) - 1e-9)), 1)
    for R_, lst in placed.items():
        for I, k, t, u in lst:
            v = L[k]
            if v['exit'] == R_:
                v['vline'] = t
                continue
            deep = [t_ for lst2 in placed.values() for J, j, t_, uj in lst2 if j != k and near(v['slot'], J)]
            v['vline'] = min(max([t] + [t_ + dv for t_ in deep]), v['vline'])
    return dict(cap=cap, rp=rp, off0=off0)
