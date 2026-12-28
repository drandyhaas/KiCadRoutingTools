"""The ground beside a straight piece of a track, and the meander that fits in it.

A meander stands on a straight piece of a net's own track: bumps to one side of it and the other, their arms square to the
piece and every corner cut at 45 degrees, so that a piece at 0, 45 or 90 degrees gives tracks at those alone. It makes the net
longer by twice its bumps' reach, less what the cut corners save.

  Room.beside   how far a bump may reach, place by place along the piece and to either side of it: as far as the router's own
                rules let a track stand -- the clearance of the two nets, a pad's own and its mask opening, holes, the board's
                edge, areas a rule keeps free of tracks -- off the copper as it is DRAWN, on no grid;
  bumps         the meander with the most length in that room, found over all places at once (dynamic programming);
  just          of that meander the fewest bumps that give the length asked for, and as far as they are needed;
  line_of       its corners, and beside_line a line beside it: a pair's two tracks are drawn from one meander.
"""
import math

import numpy as np

#: (mm) How finely the places along a piece are read
STEP = 0.025
#: (mm) Kept beyond every rule: a circle here is a polygon, and a board file's numbers are rounded
SPARE = 0.002
#: (mm) How far beside the piece its room begins: the piece itself may lie at the very limit of a rule
BEGINS = 0.012
#: What an arm loses at its two ends, in units of what the corners there are cut by: a diagonal for two sides of a square, twice
CUT = 2 * (2 - math.sqrt(2))


class Room:
    """What a track of the board PCB keeps off under the rules CONFIG: the tracks as they stand (`moved` says which are gone or
    new), and all that never moves. REACH: as far (mm) as a bump is mostly asked for"""

    def __init__(self, pcb, config, reach=2.0):
        import shapely
        import shapely.affinity
        from check_drc import board_edge_geometry
        from geometry_utils import via_on_layer
        from kicad_parser import pad_drill_capsule
        from net_queries import expand_pad_layers
        from obstacle_map import resolve_hole_clearance
        from pcb_modification import pad_core, track_keepouts
        from routing_defaults import NPTH_TO_TRACK_CLEARANCE
        self.pcb, self.config, self.layers = pcb, config, list(pcb.board_info.copper_layers)
        self._pair, self._seen, self._tracks, self._lines, self._wide, self.reach = {}, {}, {}, {}, {}, reach
        self.kept = {}              # {whose: [(layer, half, the piece it is beside, corners, their least and greatest x and y)]} (`keep`)
        self._known, self._alive = {}, []       # what was found for a piece with just these tracks near it; the tracks (or their identity might be given to another)
        self.far = max(1.0, config.max_pair_clearance() + 0.5)
        line = lambda a, b: shapely.Point(a) if a == b else shapely.LineString([a, b])                       # noqa: E731
        hole = max(config.clearance, resolve_hole_clearance(pcb, config), NPTH_TO_TRACK_CLEARANCE)
        edge = max(config.clearance, config.board_edge_clearance or 0.0)
        pads, fixed = {l: [] for l in self.layers}, []          # [(pad, its core, its radius)]; [(shape, mm off it, layers, net-bound)]
        for fp in pcb.footprints.values():
            for p in fp.pads:
                if p.pad_type == 'np_thru_hole':
                    a, b, r = pad_drill_capsule(p)
                    fixed += [(line(a, b), r + (hole if a == b else max(hole, edge)), None, None)] if r > 0 else []
                    continue
                if getattr(p, 'polygons', None):
                    core = shapely.union_all([shapely.Polygon(q).buffer(0) for q in p.polygons if len(q) > 2]), 0.0
                else:
                    core = pad_core(p)
                    if core and p.rect_rotation:
                        core = shapely.affinity.rotate(core[0], p.rect_rotation, origin=(p.global_x, p.global_y)), core[1]
                for l in expand_pad_layers(p.layers, self.layers) if core else ():
                    pads.setdefault(l, []).append((p, *core))
        fixed += [(shapely.LinearRing(r), edge, None, None) for r in board_edge_geometry(pcb.board_info, rect_ring=True)[0]]
        fixed += [(shapely.Polygon(rings[0], rings[1:]).buffer(0), config.clearance if own is None else own, layers, bound)
                  for rings, _box, layers, bound, own in track_keepouts(pcb, config)]
        self.regions = list(getattr(getattr(config, 'area_clearance', None), 'regions', None) or ())
        self.pads = {l: (its, shapely.STRtree([core for _p, core, _r in its])) for l, its in pads.items()}
        self.fixed = fixed, shapely.STRtree([f[0] for f in fixed])
        # (the project's hole rule, which a small ring and the clearance beyond it may fall short of)
        self.vias, rule = {}, getattr(config, 'plated_hole_clearance', 0.0) or 0.0
        for l in self.layers:
            its = [v for v in pcb.vias if via_on_layer(v, l)]
            self.vias[l] = (np.array([(v.x, v.y, v.size / 2, v.drill / 2 + rule if rule and v.drill else 0.0)
                                      for v in its]).reshape(-1, 4), np.array([v.net_id for v in its], np.int64))
            self._read(l)

    def _read(self, layer):
        its = [s for s in self.pcb.segments if s.layer == layer]
        ends = np.array([(s.start_x, s.start_y, s.end_x, s.end_y) for s in its]).reshape(-1, 4)
        self._tracks[layer] = (ends, np.array([s.width / 2 for s in its]), np.array([s.net_id for s in its], np.int64), [id(s) for s in its],
                               np.column_stack([np.minimum(ends[:, :2], ends[:, 2:]), np.maximum(ends[:, :2], ends[:, 2:])]))

    def moved(self, tracks):
        """TRACKS are gone from the board, or new on it"""
        self._alive += tracks
        for l in {s.layer for s in tracks}:
            self._read(l)
            ends, whose = np.array([(s.start_x, s.start_y, s.end_x, s.end_y) for s in tracks if s.layer == l]), {s.net_id for s in tracks if s.layer == l}
            x0, y0, x1, y1 = ends[:, ::2].min(), ends[:, 1::2].min(), ends[:, ::2].max(), ends[:, 1::2].max()
            for key, (box, nets, _got) in list(self._seen.items()):
                # (what others leave a net hangs on their tracks alone, what it leaves itself on its own)
                if key[0] == l and box[0] <= x1 and box[2] >= x0 and box[1] <= y1 and box[3] >= y0 \
                        and (not whose <= nets if key[5] is None else whose & nets):
                    del self._seen[key]

    def keep(self, whose, its=()):
        """ground that the nets WHOSE are going to draw on: no longer there for any other net, until it is said anew. ITS [(layer, mm from the middle of what they draw to its edge, the piece it
        is beside, [the four corners of a rectangle])]"""
        self.kept.pop(whose, None)
        its = [(layer, half, piece, np.array(corners)) for layer, half, piece, corners in its if corners]
        if its:
            self.kept[whose] = [(layer, half, piece, c, c.min(axis=(0, 1)), c.max(axis=(0, 1))) for layer, half, piece, c in its]

    def _less_kept(self, out, layer, a, b, nets, half, far, own_gap, without, others):
        """what is left of the ground OUT beside a piece (`beside`) once that is taken which is kept, for others or for other pieces of its own nets"""
        off, t = far + half + self.far, out[0]
        x0, y0, x1, y1 = min(a[0], b[0]) - off, min(a[1], b[1]) - off, max(a[0], b[0]) + off, max(a[1], b[1]) + off
        near, needs = [], []
        for whose, its in self.kept.items():
            own = not nets.isdisjoint(whose)
            if own and others or not without.isdisjoint(whose):
                continue
            for at_layer, r, piece, corners, low, high in its:
                # (its own on this very piece goes for what is asked)
                if at_layer != layer or low[0] >= x1 or high[0] <= x0 or low[1] >= y1 or high[1] <= y0 or own and piece[1:] == (a, b):
                    continue
                least = 0.0 if own else max((q.value for q in self.regions if q.value is not None and layer in q.layers and q.polygon.intersects(_box(low, high))), default=0.0)
                near.append(corners)
                needs += [r + half + (own_gap if own else max(least, *(self.apart(n, m, layer) for n in nets for m in whose)) + SPARE)] * len(corners)
        if not near:
            return out
        # (along the piece and aside from it)
        long, near, need = math.dist(a, b), np.concatenate(near), np.array(needs)
        ux, uy = (b[0] - a[0]) / long, (b[1] - a[1]) / long
        s, h = (near[..., 0] - a[0]) * ux + (near[..., 1] - a[1]) * uy, (near[..., 1] - a[1]) * ux - (near[..., 0] - a[0]) * uy
        on = (s.max(1) + need > 0) & (s.min(1) - need < long) & (h.min(1) - need < far) & (h.max(1) + need > -far)
        if not on.any():
            return out
        s, h, need = s[on], h[on], need[on]
        # (NEED off each: a quarter of a circle round a corner, and beside a side a line)
        w = need[:, None, None] ** 2 - (t - s[..., None]) ** 2
        ok, w = w >= 0, np.sqrt(np.maximum(w, 0.0))
        low, high = np.where(ok, h[..., None] - w, np.inf).min(1), np.where(ok, h[..., None] + w, -np.inf).max(1)
        ds, dh = np.roll(s, -1, 1) - s, np.roll(h, -1, 1) - h
        flat, length = np.abs(ds) > 1e-9, np.maximum(np.hypot(ds, dh), 1e-12)
        slope = np.where(flat, dh, 0.0) / np.where(flat, ds, 1.0)
        for sign in (1, -1):
            s_, h_ = s - sign * dh / length * need[:, None], h + sign * ds / length * need[:, None]
            ok = flat[..., None] & (t >= np.minimum(s_, s_ + ds)[..., None] - 1e-9) & (t <= np.maximum(s_, s_ + ds)[..., None] + 1e-9)
            line = h_[..., None] + (t - s_[..., None]) * slope[..., None]
            low, high = np.minimum(low, np.where(ok, line, np.inf).min(1)), np.maximum(high, np.where(ok, line, -np.inf).max(1))
        left = np.where((low <= BEGINS) & (high >= BEGINS), 0.0, np.where(low > BEGINS, low, np.inf)).min(0)
        right = np.where((low <= -BEGINS) & (high >= -BEGINS), 0.0, np.where(high < -BEGINS, -high, np.inf)).min(0)
        return t, np.minimum(out[1], left), np.minimum(out[2], right)

    def apart(self, net, other, layer, kind='track'):
        """mm between a track of NET and a KIND of the net OTHER on LAYER"""
        key = net, other, layer, kind
        if key not in self._pair:
            self._pair[key] = self.config.pair_clearance(net, other, layer, kind=kind)
        return self._pair[key]

    def _near(self, layer, a, b, nets, half, reach, own_gap, own=(), without=(), mine=None):
        """([shape that the middle of what is drawn on the piece a-b stays out of], [(what it is, its net)]) of all that lies near: a 'track' (of no
        net in WITHOUT), 'via' or 'pad' of a net, an 'area' of none. MINE: only copper of NETS, or (False) all but that"""
        import shapely
        from net_keepouts import binds
        from pcb_modification import keepout_on_layer
        piece, far = shapely.LineString([a, b]), reach + half + self.far
        x0, y0, x1, y1 = min(a[0], b[0]) - far, min(a[1], b[1]) - far, max(a[0], b[0]) + far, max(a[1], b[1]) + far
        ground = shapely.box(x0, y0, x1, y1)
        # (an area with a rule of its own that lies here: its clearance where it is the larger, and none of it where it draws tracks wider)
        areas = [r for r in self.regions if layer in r.layers and r.polygon.intersects(piece.buffer(reach + half))]
        least = max((r.value for r in areas if r.value is not None), default=0.0)
        shapes, needs, whom, names_ = [], [], [], []

        def add(shape, need, what, net=0, name=None):
            shapes.append(shape)
            needs.append(need + half)
            whom.append((what, net))
            names_.append(name)
        skip = lambda net=0: mine is not None and (net in nets) != mine                                        # noqa: E731
        keep = lambda net, asks: own_gap if net in nets else max(least, *(asks(n) for n in nets)) + SPARE      # noqa: E731
        ends, halves, whose, ids, boxes = self._tracks[layer]
        at = np.flatnonzero((boxes[:, 0] < x1) & (boxes[:, 2] > x0) & (boxes[:, 1] < y1) & (boxes[:, 3] > y0)) if len(ends) else ()
        asks, lines = {}, self._lines
        for i in at:
            net = int(whose[i])
            if ids[i] not in own and net not in without and not skip(net):
                if net not in asks:
                    asks[net] = keep(net, lambda n: self.apart(n, net, layer))                                 # noqa: B023
                if ids[i] not in lines:
                    lines[ids[i]] = shapely.LineString([ends[i, :2], ends[i, 2:]])
                add(lines[ids[i]], halves[i] + asks[net], 'track', net, ids[i])
        disc, whose = self.vias[layer]
        for i in np.flatnonzero((np.abs(disc[:, 0] - (x0 + x1) / 2) < (x1 - x0) / 2) & (np.abs(disc[:, 1] - (y0 + y1) / 2) < (y1 - y0) / 2)):
            net = int(whose[i])
            if skip(net):
                continue
            add(shapely.Point(disc[i, :2]), max(disc[i, 2] + keep(net, lambda n: self.apart(n, net, layer, 'layer')),
                                                0.0 if net in nets else disc[i, 3] + SPARE), 'via', net, (layer, 'via', i))
        its, tree = self.pads.get(layer, ((), None))
        for i in tree.query(ground) if its else ():
            p, core, r = its[i]
            if skip(p.net_id):
                continue
            add(core, r + keep(p.net_id, lambda n: self.config.pad_pair_clearance(p, n, layer, other_type='track')), 'pad', p.net_id, (layer, 'pad', i))
        its, tree = self.fixed
        names = [self.pcb.nets[n].name for n in nets if n in self.pcb.nets]
        for i in tree.query(ground) if its and not skip() else ():
            shape, need, layers, bound = its[i]
            if keepout_on_layer(layers, layer) and (bound is None or any(binds(bound, n) for n in names)):
                add(shape, need + SPARE, 'area')
        for r in areas if not skip() else ():
            if r.zone is not None and r.min_width:
                add(r.zone, 0.0, 'area')
        if not shapes:
            return [], []
        shapes, needs = np.array(shapes, object), np.array(needs)
        near = np.flatnonzero(shapely.distance(shapes, piece) < needs + reach)
        # (what lies there is asked for over and over, mostly with the same mm beside it)
        keys = [(names_[i], needs[i]) if names_[i] is not None else None for i in near]
        new = [k for k, key in enumerate(keys) if key is None or key not in self._wide]
        grown = shapely.buffer(shapes[near[new]], needs[near[new]], quad_segs=8)
        self._wide.update((keys[k], g) for k, g in zip(new, grown) if keys[k] is not None)
        fresh, out = dict(zip(new, grown)), np.empty(len(near), object)
        for k, key in enumerate(keys):
            out[k] = fresh[k] if k in fresh else self._wide[key]
        return out, [whom[i] for i in near]

    def in_the_way(self, layer, a, b, nets, half, reach, own_gap, own=()):
        """{('track', 'via', 'pad' or 'area', its net): mm2} of the ground within REACH to either side of the piece that each thing near takes from a meander"""
        import shapely
        shapes, whom = self._near(layer, a, b, nets, half, reach, own_gap, own)
        strip, out = shapely.LineString([a, b]).buffer(reach, cap_style='flat'), {}
        for g, who in zip(shapes, whom):
            out.setdefault(who, []).append(g)
        out = {who: shapely.union_all(its).intersection(strip).area for who, its in out.items()}
        return {who: mm2 for who, mm2 in out.items() if mm2 > 1e-3 and who[1] not in nets}

    def touched(self, layer, a, b, net, half, gone=()):
        """what a track of the net from A to B, HALF wide to either side, would come too near to, the tracks GONE {id} thought away"""
        return self._near(layer, a, b, (net,), half, 0.0, 0.0, gone, (), False)[1]

    def beside(self, layer, a, b, nets, half, reach, own_gap, own=(), rim=0.0, without=(), others=False):
        """(the places along the piece from A to B, how far a bump there may reach to its left, and to its right), REACH at most. NETS:
        whose piece it is; HALF: from the middle of what is drawn there to its edge; OWN_GAP: mm to the net's own other copper;
        OWN: {id} of the tracks that go for it; RIM: mm at either end of the piece where no bump is to begin; WITHOUT: nets whose tracks
        are thought away; OTHERS: only what others leave. (The piece need not be laid: a way that is only planned is asked the same, on a board with the other planned ways)"""
        # (what others leave free is the same however far the net keeps off itself, and out to `reach` what it is out to any more)
        far, out = max(reach, self.reach), None
        for gap in (None,) if others else (None, own_gap):
            key = layer, a, b, half, far, gap, without
            if key not in self._seen:
                off = far + half + self.far
                box = min(a[0], b[0]) - off, min(a[1], b[1]) - off, max(a[0], b[0]) + off, max(a[1], b[1]) + off
                # (a try that is taken back brings back the tracks that were there: what was found with them holds again)
                _ends, _halves, whose, ids, boxes = self._tracks[layer]
                mine = np.isin(whose, nets) == (gap is not None)
                there = tuple(ids[i] for i in np.flatnonzero(mine & (boxes[:, 0] < box[2]) & (boxes[:, 2] > box[0]) & (boxes[:, 1] < box[3]) & (boxes[:, 3] > box[1]))) if ids else ()
                known = key, tuple(nets), frozenset(own), there
                if known not in self._known:
                    self._known[known] = self._free(layer, a, b, far, self._near(layer, a, b, nets, half, far, own_gap, own, without, gap is not None)[0])
                self._seen[key] = box, frozenset(nets), self._known[known]
            got = self._seen[key][2]
            out = got if out is None else (got[0], np.minimum(out[1], got[1]), np.minimum(out[2], got[2]))
        t, *free = self._less_kept(out, layer, a, b, frozenset(nets), half, far, own_gap, frozenset(without), others) if self.kept else out
        end = (t < rim) | (t > math.dist(a, b) - rim) if not others else np.zeros(len(t), bool)
        # (no choice between bumps that are worth the same hangs on the last digits)
        return t, *(np.round(np.where(end, 0.0, np.minimum(f, reach)), 9) for f in free)

    @staticmethod
    def _free(layer, a, b, reach, shapes):
        """(the places along the piece from A to B, how far from it the first of SHAPES begins to its left, and to its right), REACH at most"""
        import shapely
        length = math.dist(a, b)
        t = np.linspace(0.0, length, max(2, round(length / STEP) + 1))
        (ux, uy), free = ((b[0] - a[0]) / length, (b[1] - a[1]) / length), [np.full(len(t), reach) for _ in range(2)]
        if not len(shapes):
            return t, *free
        # (each shape by itself: the first edge on the way out is one of the shape it belongs to, and a place inside any of them is inside all of them together)
        shapes = shapely.get_parts(shapes)
        rings, of = shapely.get_rings(shapes, return_index=True)
        ends, ring = shapely.get_coordinates(rings, return_index=True)
        same = ring[1:] == ring[:-1]
        # (along the piece and aside from it)
        along, aside = (ends[:, 0] - a[0]) * ux + (ends[:, 1] - a[1]) * uy, (ends[:, 1] - a[1]) * ux - (ends[:, 0] - a[0]) * uy
        low, high = np.full(len(shapes), np.inf), np.full(len(shapes), -np.inf)
        np.minimum.at(low, of[ring], aside)
        np.maximum.at(high, of[ring], aside)
        for side, off in ((0, BEGINS), (1, -BEGINS)):
            its = shapes[(low <= off) & (high >= off)]
            if len(its):
                free[side][shapely.contains_xy(its[:, None], (a[0] + ux * t - uy * off)[None], (a[1] + uy * t + ux * off)[None]).any(axis=0)] = 0.0
        s0, h0, s1, h1 = (e[same] for e in (along[:-1], aside[:-1], along[1:], aside[1:]))
        on = (np.maximum(s0, s1) >= 0) & (np.minimum(s0, s1) <= length) & (np.minimum(h0, h1) <= reach) & (np.maximum(h0, h1) >= -reach)
        s0, h0, s1, h1 = (np.where(back, y, x)[on] for back in [s1 < s0] for x, y in ((s0, s1), (h0, h1), (s1, s0), (h1, h0)))
        first, last = np.searchsorted(t, s0 - 1e-9), np.searchsorted(t, s1 + 1e-9)
        n = last - first
        edge, at = np.repeat(np.arange(len(n)), n), np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n) + np.repeat(first, n)
        long = s1 - s0 > 1e-9
        for h in (np.where(long[edge], h0[edge] + (h1 - h0)[edge] * (t[at] - s0[edge]) / np.where(long, s1 - s0, 1.0)[edge], h0[edge]), np.where(long, np.inf, h1)[edge]):
            for f, its in zip(free, (h, -h)):
                ok = (its >= BEGINS) & (its < np.inf)
                np.minimum.at(f, at[ok], its[ok])
        return t, *free


def _box(low, high):
    import shapely
    return shapely.box(*low, *high)


def _on_lattice(half, cut):
    """(the step, in how many of it HALF an arms' distance goes, in how many a corner cut by CUT)"""
    n = max(1, round(half / STEP))
    return half / n, n, max(1, math.ceil(cut * n / half - 1e-9))


def fits(length, half, cut):
    """whether a piece as long as LENGTH has the places for a single bump"""
    h, n, m = _on_lattice(half, cut)
    return int(length / h + 1e-9) >= 2 * n + 2 * m


def bumps(t, left, right, half, cut):
    """The meander that gains the most length on a piece with the room LEFT and RIGHT of it at the places T: (mm gained, [(where a
    bump begins, 1 to the left or -1 to the right, how far it reaches)]). Arms stand 2 * HALF apart; a bump begins at its first arm
    and the next, on the other side, at its second; every corner is cut by CUT.

    Place by place, the most that can be gained with the track back on its line there (`line`), and with an arm there that comes
    from a bump on either side (`arm`): each from the few states before it."""
    h, n, m = _on_lattice(half, cut)
    cut, places = m * h, int(t[-1] / h + 1e-9) + 1
    if places < 2 * n + 2 * m + 1 or max(left.max(), right.max()) < 2 * cut:
        return 0.0, []
    x = np.arange(places) * h
    # (between two places no more than at either, on the places given and on these)
    low = lambda v: np.minimum(v, np.minimum(np.r_[v[1:], v[-1]], np.r_[v[0], v[:-1]]))                      # noqa: E731
    free = {q: low(np.interp(x, t, low(v))) for q, v in ((1, left), (-1, right))}
    window = np.lib.stride_tricks.sliding_window_view
    # how far below its top a bump runs at each place between its arms; the reach of one that begins there: what is free, and that more
    below = np.maximum(np.abs(np.arange(2 * n + 1) - n) - (n - m), 0) * h
    reach = {q: (window(free[q], 2 * n + 1) + below).min(1) for q in free}
    for q in reach:
        # (one of less reach than its corners has their ends on the other side of the line)
        past = np.maximum(below[None] - np.maximum(reach[q], 0)[:, None], 0)
        reach[q] = np.where((window(free[-q], 2 * n + 1) + 1e-9 >= past).all(1), np.maximum(reach[q], 0), -1.0)
    slope = np.arange(m + 1) * h
    starts, ends = ({q: np.r_[(window(free[q], m + 1) + 1e-9 >= s).all(1), np.zeros(m, bool)] for q in free} for s in (slope, slope[::-1]))
    reach, starts, ends = ({q: v.tolist() for q, v in its.items()} for its in (reach, starts, ends))
    line, by = [0.0] * places, [None] * places
    arm, came, tall = ({q: [v] * places for q in free} for v in (-math.inf, None, 0.0))
    for i in range(places):
        if i and line[i - 1] > line[i]:
            line[i], by[i] = line[i - 1], i - 1
        for q in (1, -1):
            gained, r = arm[q][i], tall[q][i]          # (what is gained up to here, and the reach of the bump that ends here)
            if gained > -math.inf:
                k = i + 2 * n
                if k < places and reach[-q][i] >= 0 and r + reach[-q][i] >= 2 * cut - 1e-9 and gained + 2 * reach[-q][i] - CUT * cut > arm[-q][k]:
                    arm[-q][k], came[-q][k], tall[-q][k] = gained + 2 * reach[-q][i] - CUT * cut, (i, q), reach[-q][i]
                # (back on the line; another meander's first arm stands as far from this last one as any two)
                k = min(i + m + max(0, 2 * n - 2 * m), places - 1)
                if i + m < places and r >= 2 * cut - 1e-9 and ends[q][i] and gained > line[k] + 1e-12:
                    line[k], by[k] = gained, (i, q)
            k = i + m + 2 * n
            if k < places and starts[q][i] and reach[q][i + m] >= 2 * cut - 1e-9 and line[i] + 2 * reach[q][i + m] - 2 * CUT * cut > arm[q][k]:
                arm[q][k], came[q][k], tall[q][k] = line[i] + 2 * reach[q][i + m] - 2 * CUT * cut, i, reach[q][i + m]
    out, at = [], places - 1
    while at is not None:
        if isinstance(at, tuple):
            i, q = at
            out.append((i * h - 2 * half, q, float(tall[q][i])))
            at = came[q][i]
        else:
            at = by[at]
    return float(line[-1]), out[::-1]


def gained(its, half, cut):
    """mm a track is longer by the bumps ITS"""
    cut = _on_lattice(half, cut)[1:]
    cut = cut[1] * half / cut[0]
    arms = sum(1 if k and follows(its[k - 1], its[k], half) else 2 for k in range(len(its)))
    return sum(2 * r for _x, _q, r in its) - arms * CUT * cut


def follows(one, two, half):
    """whether the bump TWO begins at the second arm of ONE, on the other side"""
    return abs(one[0] + 2 * half - two[0]) < 1e-6 and one[1] != two[1]


def just(its, need, half, cut):
    """(mm, bumps): of the bumps ITS the fewest that follow one another and gain NEED mm, the longest where there are several such,
    their longest arms then cut down to it. All of them where they gain no more"""
    every = gained(its, half, cut)
    if every <= need:
        return every, its
    _h, n, m = _on_lattice(half, cut)
    least, corner = 2 * m * half / n, CUT * (m * half / n)
    # (what all up to each bump reach; how many of them follow the one before; how many places before it no arm of the full height stands on)
    tall, held, reach, on, low = [b[2] >= least - 1e-9 for b in its], [False] + [follows(a, b, half) for a, b in zip(its, its[1:])], [0.0], [0], [0]
    for i, (_x, _q, r) in enumerate(its):
        reach.append(reach[-1] + 2 * r)
        on.append(on[-1] + held[i])
        low.append(low[-1] + (i > 0 and not held[i] and not (tall[i - 1] and tall[i])))
    for k in range(1, len(its) + 1):
        best = None
        for i in range(len(its) - k + 1):
            if tall[i] and tall[i + k - 1] and low[i + k] == low[i + 1]:
                gain = reach[i + k] - reach[i] - (2 * k - on[i + k] + on[i + 1]) * corner
                if gain >= need and (best is None or gain > best[0] + 1e-12):
                    best = gain, i
        if best:
            its = its[best[1]:best[1] + k]
            break
    # (their longest arms as long as each other)
    arms, tops = (2 * len(its) - sum(follows(a, b, half) for a, b in zip(its, its[1:]))) * corner, [r for *_b, r in its]
    low, high = least, max(tops)
    for _ in range(40):
        top = (low + high) / 2
        low, high = (low, top) if 2 * sum(min(r, top) for r in tops) - arms >= need else (top, high)
    its = [(x, q, min(r, high)) for x, q, r in its]
    return gained(its, half, cut), its


def line_of(a, b, its, half, cut):
    """the corners of the piece from A to B with the bumps ITS on it"""
    h, _n, m = _on_lattice(half, cut)
    cut, length = m * h, math.dist(a, b)
    at = [(0.0, 0.0)]
    for k, (x, q, r) in enumerate(its):
        if not k or not follows(its[k - 1], its[k], half):
            at += [(x - cut, 0.0), (x, q * cut)]
        at += [(x, q * (r - cut)), (x + cut, q * r), (x + 2 * half - cut, q * r), (x + 2 * half, q * (r - cut))]
        if k == len(its) - 1 or not follows(its[k], its[k + 1], half):
            at += [(x + 2 * half, q * cut), (x + 2 * half + cut, 0.0)]
    at.append((length, 0.0))
    out = at[:1]
    for p in at[1:]:
        if math.dist(p, out[-1]) < 1e-6:
            continue
        if len(out) > 1:
            (x0, y0), (x1, y1) = out[-2:]
            if abs((x1 - x0) * (p[1] - y1) - (y1 - y0) * (p[0] - x1)) < 1e-9 and (x1 - x0) * (p[0] - x1) + (y1 - y0) * (p[1] - y1) > 0:
                out.pop()
        out.append(p)
    (ux, uy), out[-1] = ((b[0] - a[0]) / length, (b[1] - a[1]) / length), (length, 0.0)
    return [a, *((a[0] + ux * x - uy * y, a[1] + uy * x + ux * y) for x, y in out[1:-1]), b]


def beside_line(points, off):
    """the line OFF mm to the left of the one with the corners POINTS, a meander on a straight piece (line_of), corner beside corner; before
    its first point and past its last one both go on as the piece does"""
    way = lambda p, q: ((q[0] - p[0]) / math.dist(p, q), (q[1] - p[1]) / math.dist(p, q))                    # noqa: E731
    piece = way(points[0], points[-1])
    ways, out = [piece, *map(way, points, points[1:]), piece], []
    for (x, y), (ax, ay), (bx, by) in zip(points, ways, ways[1:]):
        aside = off / (1 + ax * bx + ay * by)
        out.append((x - aside * (ay + by), y + aside * (ax + bx)))
    return out
