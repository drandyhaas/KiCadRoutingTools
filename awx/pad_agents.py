"""pad_agents.py -- THE PADS OF OTHER PARTS THAT STAND IN A LATTICE'S AREA, each a party that needs copper there: a capacitor's
two beneath a ball array or behind a connector, a resistor's, a test point's -- on either face of the board.

A pad is served as a hand serves it: by a track of its own layer to a via of its net, one diagonal run and one straight one in either order
(eight_ways). ONE LIST SAYS ALL ITS WAYS -- every place of the lattice a via of its net may stand on that such a track reaches clear of the
board's copper, by each order that does --, and one price
ranks them: the track's length at the ends' exchange rate, and a via more only where the via would be the pad's alone. Where the
place is also one of a ball or a pin of its net, that party has a via anyway: standing there it serves both, and the pad pays the
track. So a pad shares before it asks for a place of its own, by the price and by no rule; a reference ball and its capacitors, a
ground pad with no ball of its net near it, a rail's pad behind a connector whose rail pins stand at its far end are all the one
case. HOW FAR IT LOOKS IS NOBODY'S LIMIT: its length is what a way costs, and the board ends the look -- such a track sees no further than
the next foreign pad. A pad beneath a part's thermal pad has its first place past the edge of that; one whose near places are taken goes to a far
one where that costs less than putting somebody off.

Beside the places: a pad of its net on its layer that such a track reaches (TIES: one of the two served, both are) and a plated barrel of its
net (BARRELS: the track alone).

What is static is here; what stands at the moment -- which places are taken, whether a via of the net is on one -- is the search's
(one_sides.pads_of, one_search.Pad): it takes the via off a place's price where one of the net stands there already, and a pad whose
via or whose track is in the way is put off like any other party. A pad in the areas of two arrays has its ways of both (one PadAgent
an array, one key)."""
import collections
import math

import numpy as np

import eight_ways
import lattice_array as RE
import route_layers
from board_rules import pad_ask


NOBODY = frozenset()


def _off(c, a, Q):
    """[c, q]: how far the points c stand from the segments a-q (`a` one point, or one a segment)"""
    d = Q - a
    L2 = np.maximum((d ** 2).sum(1), 1e-12)
    u = c[:, None] - np.reshape(a, (-1, 2))
    t = np.clip((u * d).sum(2) / L2, 0.0, 1.0)
    return np.hypot(u[..., 0] - t * d[:, 0], u[..., 1] - t * d[:, 1])


def _from(c, a, q):
    """[n]: how far each point c stands from its own segment a-q (one point, for all)"""
    d, u = q - a, c - a
    t = np.clip((u * d).sum(1) / np.maximum((d ** 2).sum(1), 1e-12), 0.0, 1.0)
    return np.hypot(u[:, 0] - t * d[:, 0], u[:, 1] - t * d[:, 1])


def ground(boxes):
    """THE GROUND THE SEARCH KNOWS, as convex outlines: its lattices' `boxes` [(x0, y0, x1, y1)], and what lies between each two of them (the hull of the two: the lanes run there)"""
    def hull(pts):
        o = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])          # noqa: E731

        def half(ps):
            h = []
            for p in ps:
                while len(h) > 1 and o(h[-2], h[-1], p) <= 1e-12:
                    h.pop()
                h.append(p)
            return h[:-1]
        pts = sorted(set(pts))
        return half(pts) + half(pts[::-1])
    at = [[(x0, y0), (x1, y0), (x1, y1), (x0, y1)] for x0, y0, x1, y1 in boxes]
    return at + [hull(a + b) for i, a in enumerate(at) for b in at[i + 1:]]


def outside(a, Q, outlines):
    """[q]: how many mm of the straight track a-q lie off the ground the `outlines` (convex, counter-clockwise) cover between them"""
    a, Q = np.asarray(a, float), np.asarray(Q, float).reshape(-1, 2)
    d, spans = Q - a, []
    for P in outlines:
        t0, t1 = np.zeros(len(Q)), np.ones(len(Q))
        for u, v in zip(P, P[1:] + P[:1]):
            n = np.array([u[1] - v[1], v[0] - u[0]]) / math.dist(u, v)
            s, k = float(n @ (a - u)) + 1e-6, d @ n         # (how far inside this side a stands, and what the track gains on it)
            with np.errstate(divide='ignore', invalid='ignore'):
                t = -s / k
            t0, t1 = np.where(k > 1e-12, np.maximum(t0, t), t0), np.where(k < -1e-12, np.minimum(t1, t), t1)
            t1 = np.where((np.abs(k) <= 1e-12) & (s < 0), 0.0, t1)
        spans.append((t0, np.maximum(t0, t1)))
    t0, t1 = (np.array([p[n] for p in spans]) for n in (0, 1))
    by = np.argsort(t0, axis=0, kind='stable')
    t0, t1 = np.take_along_axis(t0, by, 0), np.take_along_axis(t1, by, 0)
    till, on = np.zeros(len(Q)), np.zeros(len(Q))
    for u, v in zip(t0, t1):
        on += np.maximum(0.0, v - np.maximum(u, till))
        till = np.maximum(till, v)
    return np.hypot(*d.T) * np.maximum(0.0, 1.0 - on)


class PadAgent:
    """a pad's ways: `key` 'REF.PAD'; `net`; `poured`: its net has a pour, so that a via on it ends the matter -- else the net is still to be
    routed on from there, and a via shut in on every layer serves nobody; `layer` its copper's; `at` (x, y); `places` [(price, the lattice's
    point, its (x, y), the balls of its net it is a place of, where the track there turns)], cheapest first; `ties` [(price, the other pad's key, that turn)];
    `barrels` [(price, (x, y), that turn)]. The turn None: straight there"""
    __slots__ = ('key', 'net', 'poured', 'layer', 'at', 'places', 'ties', 'barrels')

    def __init__(self, key, net, poured, layer, at, places, ties, barrels):
        self.key, self.net, self.poured, self.layer, self.at = key, net, poured, layer, at
        self.places, self.ties, self.barrels = places, ties, barrels


def tracks_to_pad(a, Q, pad):
    """[q]: check_drc.segment_to_pad_copper_distance from the straight a-q to the pad's copper, of all the points Q at once (`a` one point, or one a track): the same
    samples along each, the same sums (a pad drawn by polygons is asked there, one track after another)"""
    from check_drc import _into_pad_frame, pad_corner_radius, segment_to_pad_copper_distance
    a = np.broadcast_to(np.asarray(a, float), Q.shape)
    if getattr(pad, 'polygons', None):
        return np.array([segment_to_pad_copper_distance(*u, *q, pad) for u, q in zip(a.tolist(), Q.tolist())])
    (x1, y1), (x2, y2), rot = a.T, Q.T, getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rot:
        cr, sr = math.cos(math.radians(rot)), math.sin(math.radians(rot))
        (x1, y1), (x2, y2) = _into_pad_frame(x1, y1, pad, cr, sr), _into_pad_frame(x2, y2, pad, cr, sr)
    hx, hy, r = pad.size_x / 2, pad.size_y / 2, pad_corner_radius(pad)
    dx, dy = x2 - x1, y2 - y1
    n = np.maximum(10, (np.sqrt(dx ** 2 + dy ** 2) / 0.05).astype(int))
    out = np.empty(len(Q))
    for m in np.unique(n):
        on = np.flatnonzero(n == m)
        t = (np.arange(m + 1) / m)[:, None]
        u, v = np.abs(x1[on] + t * dx[on] - pad.global_x), np.abs(y1[on] + t * dy[on] - pad.global_y)
        ex, ey = np.maximum(0, u - hx), np.maximum(0, v - hy)
        d = np.sqrt(ex * ex + ey * ey)
        if r > 0:
            ex, ey = u - (hx - r), v - (hy - r)
            d = np.where((ex > 0) & (ey > 0), np.maximum(0, np.sqrt(ex * ex + ey * ey) - r), d)
        out[on] = d.min(0)
    return out


class _Copper:
    """what a straight track of the run's width must clear on the board as it stands: other nets' pads, tracks and vias, the places kept for a via (lattice_ends.places_kept), holes with no copper
    (board_rules.pad_off: the bar the lanes and the router keep off their walls), the strip of a card
    edge (net_keepouts.derive_mating_keepouts): another finger's column, and what lies past its own finger's outer end;
    and the ground the board keeps tracks off: its areas (plan_audit.keepout_areas), the holes in it and its edges"""

    def __init__(self, pcb, rules, box):
        import shapely
        import board_rules
        from check_drc import copper_width
        from kicad_parser import pad_drill_circles
        from net_keepouts import derive_mating_keepouts
        self.half, self.clr = rules['fan_track'] / 2, rules['clearance']
        x0, y0, x1, y1 = box
        inside = lambda x, y, r: x0 - r <= x <= x1 + r and y0 - r <= y <= y1 + r       # noqa: E731
        cu = set(pcb.board_info.copper_layers or ())
        self.pads = [(p, RE.pad_reach(p), cu if p.drill or '*.Cu' in p.layers else {l_ for l_ in p.layers if l_ in cu})
                     for fp in pcb.footprints.values() for p in fp.pads
                     if p.pad_type != 'np_thru_hole' and inside(p.global_x, p.global_y, 2.0 + RE.pad_reach(p))]
        self.segs = [(s, copper_width(s) / 2) for s in pcb.segments if s.layer in cu
                     and (inside(s.start_x, s.start_y, 2.0) or inside(s.end_x, s.end_y, 2.0))]
        self.vias = [v for v in (*pcb.vias, *getattr(pcb, 'places', ())) if inside(v.x, v.y, 2.0)]
        self.holes = [(x, y, d / 2, self.half + self.clr + board_rules.pad_off(pcb, p, self.clr) - 1e-6)
                      for fp in pcb.footprints.values() for p in fp.pads if p.pad_type == 'np_thru_hole'
                      for x, y, d in pad_drill_circles(p) if inside(x, y, 2.0 + d / 2)]
        self.strip = [(shapely.Polygon(k['polygon']), k['layers'], {n.net_id for n in pcb.nets.values() if n.name in k['nets']})
                      for k in derive_mating_keepouts(pcb) if not k['tracks_allowed'] and k.get('finger_band') in ('column', 'tail')]
        import plan_audit
        from check_drc import board_edge_geometry
        layers, rings = list(pcb.board_info.copper_layers or ()), board_edge_geometry(pcb.board_info, rect_ring=True)[0]
        self.shut = [(shapely.Polygon(P, H), on, self.half + (self.clr if own is None else own))
                     for (P, H, on, _bb), own in zip(plan_audit.keepout_areas(pcb, layers), plan_audit.keepout_clearances(pcb, layers))]
        self.shut += [(shapely.MultiLineString([[*r, r[0]] for r in rings]), cu, self.half + RE.edge_rule(pcb, rules))] if rings else []
        self.shut = [k for k in self.shut if shapely.distance(k[0], shapely.box(x0 - 2.0, y0 - 2.0, x1 + 2.0, y1 + 2.0)) < k[2]]
        self.reads = lambda q: inside(q[0], q[1], 2.0)           # (a track between two points in here meets nothing this does not know)
        self._stands = None, None

    def strips(self, a, Q, net, layer):
        """[q]: a track a-q of `net` on `layer` (`a` one point, or one a track) keeps out of the strip's regions closed to it"""
        import shapely
        ok, Q = np.ones(len(Q), bool), np.asarray(Q, float)
        for area, on, nets in self.strip:
            if net in nets and layer in on:
                ok &= shapely.distance(area, shapely.linestrings(np.stack([np.broadcast_to(np.asarray(a, float), Q.shape), Q], 1))) >= self.half - 1e-6
        return ok

    def allowed(self, a, Q, layer):
        """[q]: a track a-q on `layer` keeps off the ground the board keeps tracks off. `a` one point is a pad's: where that stands nearer, its track comes no nearer than it does"""
        import shapely
        ok, Q, at = np.ones(len(Q), bool), np.asarray(Q, float), np.asarray(a, float)
        for ground_, on, bar in self.shut:
            if layer in on:
                off = shapely.distance(ground_, shapely.linestrings(np.stack([np.broadcast_to(at, Q.shape), Q], 1)))
                ok &= off >= (bar if at.ndim > 1 else min(bar, shapely.distance(ground_, shapely.Point(at)))) - 1e-6
        return ok

    def clear(self, a, b, net, layer, more=0.0):
        """a track a-b of `net` on `layer` clears every other net's copper"""
        if self.strip and not self.strips(a, [b], net, layer)[0] or self.shut and not self.allowed([a], [b], layer)[0]:
            return False
        from check_drc import segment_to_pad_copper_distance
        from lattice_ends import seg_dist, seg_gap
        bar = self.half + self.clr + more - 1e-6
        for p, r, on in self.pads:
            if p.net_id == net or layer not in on:
                continue
            need = max(bar, self.half + pad_ask(p, layer) - 1e-6)
            if seg_dist((p.global_x, p.global_y), a, b) - r < need \
                    and segment_to_pad_copper_distance(a[0], a[1], b[0], b[1], p) < need:
                return False
        return all(s.net_id == net or s.layer != layer or seg_gap(a, b, (s.start_x, s.start_y), (s.end_x, s.end_y)) >= bar + h
                   for s, h in self.segs) \
            and all(v.net_id == net or seg_dist((v.x, v.y), a, b) >= bar + v.size / 2 for v in self.vias) \
            and all(seg_dist((x, y), a, b) >= need + r for x, y, r, need in self.holes)


    def ways(self, a, Q, net, layer):
        """([2, q, 2], [2, q]): where a track of `net` on `layer` from `a` to each of the points Q turns, its diagonal run first and its straight one first (eight_ways.turns), and
        whether it is clear so; one that needs no turn is one way, the first, its turn the point itself"""
        Q = np.asarray(Q, float).reshape(-1, 2)
        T, one = eight_ways.turns(a, Q)
        ok = np.zeros((2, len(Q)), bool)
        for k, on in enumerate((np.arange(len(Q)), np.flatnonzero(~one))):
            if len(on):
                # (points of one row or column of a lattice turn at one place: its run from `a` is asked once)
                its, whose = np.unique(T[k, on].view(complex)[:, 0], return_inverse=True)
                on = on[self.seen(a, np.stack([its.real, its.imag], 1), net, layer)[whose]]
            if len(on):
                ok[k, on[self.seen(T[k, on], Q[on], net, layer, near=a)]] = True
        return T, ok

    def stands(self, net, layer):
        """what a track of `net` on `layer` must clear: (beside other tracks, one row a thing: its centre, the circle its copper is within, the one surely within its copper, what a track's
        middle must keep off it; [the pad]: between the two circles the check's own distance answers; the other tracks, one row each: its two ends, what a track's middle must keep off its own).
        (Asked again and again for one net and layer: the last is kept)"""
        if self._stands[0] != (net, layer):
            bar = self.half + self.clr - 1e-6
            its = [(v.x, v.y, v.size / 2, v.size / 2, bar, None) for v in self.vias if v.net_id != net] \
                + [(x, y, r, r, need, None) for x, y, r, need in self.holes] \
                + [(p.global_x, p.global_y, r, -1.0 if getattr(p, 'polygons', None) else min(p.size_x, p.size_y) / 2 - 0.005, max(bar, self.half + pad_ask(p, layer) - 1e-6), p)
                   for p, r, ls in self.pads if p.net_id != net and layer in ls]
            tracks = [(s.start_x, s.start_y, s.end_x, s.end_y, bar + h) for s, h in self.segs if s.net_id != net and s.layer == layer]
            self._stands = (net, layer), (np.array([t[:5] for t in its], float).reshape(-1, 5), [t[5] for t in its], np.array(tracks, float).reshape(-1, 5))
        return self._stands[1]

    def seen(self, a, Q, net, layer, near=None):
        """[q]: `clear` of each straight track a-q, all at once (`a` one point, or one a track): what stands nearest `a` first (`near`), a track it shuts asked no further"""
        Q = np.asarray(Q, float).reshape(-1, 2)
        A, near = np.broadcast_to(np.asarray(a, float), Q.shape), a if near is None else near
        on, (D, pads, S) = np.arange(len(Q)), self.stands(net, layer)

        def beside(lo, hi, off, far, least=24):
            """what the box round the tracks still asked comes near, `far` from its corners lo, hi; the nearest first (`off` from `near`), so many at a time, till no track is left"""
            if len(on) and len(lo):
                by = np.flatnonzero(((hi + far >= np.minimum(A[on], Q[on]).min(0)) & (lo - far <= np.maximum(A[on], Q[on]).max(0))).all(1))
                by = by[np.argsort(off[by], kind='stable')]
                for k in range(0, len(by), least):
                    if not len(on):
                        return
                    yield by[k:k + least]
        for some in beside(D[:, :2], D[:, :2], np.hypot(D[:, 0] - near[0], D[:, 1] - near[1]) - D[:, 2], (D[:, 2] + D[:, 4])[:, None]):
            c, out, into, need = D[some, :2], D[some, 2], D[some, 3], D[some, 4]
            off = _off(c, A[on], Q[on])
            shut = off - np.where(into < 0, -1e9, into)[:, None] < need[:, None]
            ask = ~shut & (off - out[:, None] < need[:, None])
            ask[:, shut.any(0)] = False
            gone = shut.any(0)
            for i in np.flatnonzero(ask.any(1)):
                j = np.flatnonzero(ask[i] & ~gone)
                if len(j):
                    gone[j] = tracks_to_pad(A[on[j]], Q[on[j]], pads[some[i]]) < need[i]
            on = on[~gone]
        # (the other tracks after what stands, which shuts most: asked first of every track, one after the other, they were half of what this costs)
        ends = S[:, :2], S[:, 2:4]
        for some in beside(np.minimum(*ends), np.maximum(*ends), _from(np.reshape(near, (1, 2)), *ends), S[:, 4:] + 1e-6):
            p, q, need = S[some, :2], S[some, 2:4], S[some, 4]
            lo, hi, far = np.minimum(p, q) - need[:, None] - 1e-6, np.maximum(p, q) + need[:, None] + 1e-6, on
            i, j = np.nonzero(((np.minimum(A[far], Q[far]) <= hi[:, None]) & (np.maximum(A[far], Q[far]) >= lo[:, None])).all(2))          # (of those alone whose boxes come so near)
            p, q, a_, q_ = p[i], q[i], A[far[j]], Q[far[j]]
            o = lambda u, v, w: (v[:, 0] - u[:, 0]) * (w[:, 1] - u[:, 1]) - (v[:, 1] - u[:, 1]) * (w[:, 0] - u[:, 0])        # noqa: E731
            shut = (o(a_, q_, p) * o(a_, q_, q) < 0) & (o(p, q, a_) * o(p, q, q_) < 0)
            shut |= np.minimum(np.minimum(_from(p, a_, q_), _from(q, a_, q_)), np.minimum(_from(a_, p, q), _from(q_, p, q))) < need[i]
            gone = np.zeros(len(far), bool)
            gone[j[shut]] = True
            on = far[~gone]
        got = np.zeros(len(Q), bool)
        got[on] = True
        if self.strip and got.any():
            got[got] = self.strips(A[got], Q[got], net, layer)
        if self.shut and got.any():
            got[got] = self.allowed(a if np.ndim(a) == 1 else A[got], Q[got], layer)
        return got


def each_way(copper, a, Q, net, layer):
    """[(q, where it turns or None, how much longer than the straight line)] of the clear ways (_Copper.ways) from `a` to the points Q"""
    Q = np.asarray(Q, float).reshape(-1, 2)
    if not len(Q):
        return []
    T, ok = copper.ways(a, Q, net, layer)
    more = eight_ways.length(Q, a) - np.hypot(*(Q - np.asarray(a, float)).T)
    return [(int(q), None if np.abs(T[k, q] - Q[q]).max() < 1e-9 else tuple(T[k, q].tolist()), float(more[q])) for q in range(len(Q)) for k in (0, 1) if ok[k, q]]


def pad_agents(pcb, R, rules, lanes, valid, balls, step_mm, via):
    """[PadAgent] of the pads in array R's area on `pcb`, but R's own part's, the lanes' nets' (`lanes`) and those the board's
    copper serves. `valid(point, net)`: a via of the net may stand there; `balls` {net: [(ball, its
    places)]}: R's own parties that will have a via; `step_mm` vias a millimetre of track, `via` a via's"""
    import field_ties
    from kicad_parser import pad_is_plated_through
    (xa, ya), (xb, yb) = R.xy((0, 0)), R.xy((R.ni - 1, R.nj - 1))
    x0, x1, y0, y1 = min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb)
    cu = set(pcb.board_info.copper_layers or ())
    count = collections.Counter(p.net_id for fp in pcb.footprints.values() for p in fp.pads)
    poured = route_layers.poured_nets(pcb)
    mine, barrels = [], collections.defaultdict(list)
    for ref, fp in pcb.footprints.items():
        for p in fp.pads:
            if p.net_id and pad_is_plated_through(p):
                barrels[p.net_id].append((p.global_x, p.global_y))
            on = [l_ for l_ in p.layers if l_ in cu]
            if ref != R.ref and p.net_id and p.net_id not in lanes and not p.drill and len(on) == 1 and count[p.net_id] > 1 \
                    and x0 <= p.global_x <= x1 and y0 <= p.global_y <= y1 \
                    and not field_ties.joined(pcb, p):         # (a pour of its own layer serves no pad: the lanes cut it)
                mine.append((f'{ref}.{p.pad_number}', p, on[0]))
    if not mine:
        return []
    of = {net: collections.defaultdict(set) for net in balls}
    for net, bs in balls.items():
        for b, ss in bs:
            for s in ss:
                of[net][s].add(b)
    # (whose place one is stands once for all the pads and places it is said of: a tuple each they were a hundred megabytes of a large board, nearly all of them alike)
    alike = {}
    of = {net: {s: alike.setdefault(bs, bs) for s, its in at.items() for bs in (frozenset(its),)} for net, at in of.items()}
    for v in pcb.vias:
        barrels[v.net_id].append((v.x, v.y))
    copper, out, stands = _Copper(pcb, rules, (x0, y0, x1, y1)), [], {}
    gap = lambda p, q: max(0.0, RE.pad_gap(p, q, far=math.inf))             # noqa: E731
    for key, p, layer in mine:
        at, net = (p.global_x, p.global_y), p.net_id
        if net not in stands:
            its = [(i, j) for i in range(R.ni) for j in range(R.nj) if valid((i, j), net)]
            stands[net] = its, [R.xy(s) for s in its]
        (its, xy), places = stands[net], []
        for k, turn, more in each_way(copper, at, xy, net, layer):
            s = its[k]
            bs = of[net].get(s, NOBODY) if net in of else NOBODY
            places.append((round(step_mm * (gap(p, xy[k]) + more) + (0.0 if bs else via), 6), s, xy[k], bs, turn))
        places.sort(key=lambda c: (c[0], c[1]))
        near = [(k2, o) for k2, o, l2 in mine if k2 != key and o.net_id == net and l2 == layer]
        mid = [(o.global_x, o.global_y) for _k, o in near]
        ties = sorted(((round(step_mm * max(0.0, math.dist(at, mid[k]) + more - min(near[k][1].size_x, near[k][1].size_y) / 2 - min(p.size_x, p.size_y) / 2), 6), near[k][0], turn)
                       for k, turn, more in each_way(copper, at, mid, net, layer)), key=lambda t: t[:2])
        # (none beyond the copper that is read: on the way there nothing would be seen)
        there = [q for q in barrels.get(net, []) if copper.reads(q)]
        bars = sorted(((round(step_mm * (gap(p, there[k]) + more), 6), there[k], turn) for k, turn, more in each_way(copper, at, there, net, layer)), key=lambda t: t[:2])
        out.append(PadAgent(key, net, net in poured, layer, at, places, ties, bars))
    return out
