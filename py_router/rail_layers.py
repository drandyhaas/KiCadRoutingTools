"""WHICH LAYER EACH RAIL IS POURED ON, IF ANY (autoroute.spread_pours), by what it costs in millimetres of track, a via
worth routing_defaults.VIA_COST steps of them.

Designers keep a layer for rails and give a rail a second one where its pads stand inside another rail's block: two rails
whose shortest trees cross cannot both be one piece on one layer. So a layering costs

  * THE JOINS. A rail's patches are one piece where one of its pads -- a via, a plated hole -- stands on both, on one
    layer or two. The rail's BODY is the piece its SOURCE stands on (rail_sources: the coil's pad, the regulator's
    output, the connector's pin) -- the largest where the board does not tell the source. What stands apart from the
    body -- the other pieces that hold pads, the pads on no patch -- is joined to it by the shortest tree, one join
    serving all that hangs on it: from a patch two vias and the track, one via where two lie over one another; from a
    pad alone the track, and under a ball array one via more, since no track leaves the array on the pads' layer.
    A join carries THE CURRENT OF THE PADS BEYOND IT: it is as wide as the rail's own tracks are asked, and no narrower
    than the plan's tracks of the pads beyond it side by side, with as many vias at each end as its copper needs barrel;
    and it pays for the ground it covers, a track's length for each track that would have run there. Pads that draw
    none -- a capacitor's -- ask for a plain track, and a piece with a source of its own for no more.
    A patch is judged as it will FILL: round the vias still to come -- a ball's half a pitch off it, a small supply
    pad's in it -- and with no neck under the zone's minimum width. A NECK ONE VIA CLOSES is no join either: where the
    outline is narrower than a via with its clearance and a strip of the zone's minimum width on each side, any track
    that changes layer there cuts the rail in two, so the pieces either side count as apart.
  * THE TAPS. A pad reaches a pour by a via: TAPS_PER_PAD of one for each pad of a poured rail, as the route step lays
    them.
  * THE TRACKS of a rail not poured: the shortest tree of its pads from its source, each stretch as wide as the pads
    beyond it ask, by the rule of the joins, and a via for each group of pads that straight tracks on their own layer
    join. A rail no layer holds in one piece at a price better than this is left to the route step's tracks.
  * THE LANES. A place a rail takes on a layer no plane takes is lost to the tracks. They are foretold by the signals'
    shortest trees, drawn straight, tile by tile; what fits in a tile is what the sizes let through it, under an array
    the tracks that pass between two vias. What fits nowhere pays its own length again, at most two vias a lane.
  * THE WALLS. A patch on a layer the tracks have stands in the way of each signal foretold through it, a long thin arm as
    much as a block: the signals that layer carries there -- its share of all the layers' room -- pay two vias, or the
    way round the patch where that is shorter; a signal that ends under it one via, to change layer outside. The rail
    layer carries no tracks, and a patch there is no wall.
  * A LAYER GIVEN OVER. The tracks may leave a spare layer to the rails altogether: they pay for the room of the whole
    layer, once, and no wall stands on it. Each spare layer is priced the cheaper way (whole()), and one given over is
    poured as the rail layer is, a sheet and its regions.

propose() finds a layering without pouring one (rail_search pours it, and what moves() names), every rail poured: a crossing of two trees on one layer is a link, and a rail on a spare
layer takes the band its pour takes. The dominant rail is its layer's background, a sheet that gives way, so a tree that
crosses its is not cut. price() then reads the board as poured, and moves() names the rails worth pouring elsewhere: each
that pays more for its joins than its band there would take from the lanes, and each on a spare layer that might do as
well on the rail layer -- a pour often goes round where two trees cross -- and the rails better left to tracks: for each
that is not the plan's own (FIXED) the board is read again without its outlines, which gives their ground back to the
rail beneath, so what it does to the others is counted with what it pays itself. At one price the layering that takes less of
the tracks' room is the better."""
import math
import re
from itertools import combinations

import routing_defaults

#: The side of the tiles the tracks' room is counted in (mm): a few tracks wide, a few balls long.
TILE_MM = 2.0
#: A routed net's track against its shortest tree.
TRACK_PER_TREE = 1.33
#: The vias the route step lays for a pad of a poured rail: 0.67 to 0.75 on the boards it was measured on, pads that
#: share a tap and pads that take one each together.
TAPS_PER_PAD = 0.7
#: The copper of an outer layer's track and of a via's barrel (mm): how many barrels carry what a track of a width does.
TRACK_COPPER_MM = 0.035
BARREL_COPPER_MM = 0.020
#: The pour tool's own shapes (route_planes): an octagon grown this much round a group of pads, a corridor this wide.
OCTAGON_MM = 2.0
CORRIDOR_MM = 3.0


def _pads(net):
    return [p for p in net.pads if p.pad_type != 'np_thru_hole']


def tree(points):
    """the shortest tree of POINTS: [(i, j)]"""
    import numpy as np
    if len(points) < 2:
        return []
    a = np.asarray(points, float)
    used = np.zeros(len(a), bool)
    used[0] = True
    d = np.hypot(*(a - a[0]).T)
    near = np.zeros(len(a), int)
    out = []
    for _ in range(len(a) - 1):
        j = int(np.argmin(np.where(used, np.inf, d)))
        out.append((int(near[j]), j))
        used[j] = True
        e = np.hypot(*(a - a[j]).T)
        near = np.where(e < d, j, near)
        d = np.minimum(d, e)
    return out


def _draws(part, pad):
    """whether PAD of PART draws its rail's current: a chip's, a pack's, a connector's, a series part's pad does; a
    capacitor's, a resistor's and a test point's does not"""
    pads = {p.pad_number for p in part.pads} if part is not None else ()
    return len(pads) > 2 or (len(pads) == 2 and re.match(r'^(?:F?L|FB|F|D|Q)\d', pad.component_ref or '') is not None)


def _pieces(shape):
    return [g for g in getattr(shape, 'geoms', [shape]) if g.geom_type == 'Polygon' and g.area > 0.05]


class Price:
    """a poured board's price: `total` = `joins` + `taps` + `tracks` + `lanes` + `walls` (mm), `nets` {rail: (what it pays
    for its joins, or for its tracks, its pads on its body, its pads, its patches)}, no patch for a rail not poured;
    `taken` the area it takes of the tracks' layers (mm2), `cut` {layer: the signals foretold through its patches there},
    `apart` the rails with a join that carries current, `zones` and `whole` what was priced"""

    def __init__(self, nets, lanes, walls=0.0, taken=0.0, cut=None, taps=0.0, zones=(), whole=(), apart=()):
        self.nets, self.lanes, self.walls, self.taken, self.cut = nets, lanes, walls, taken, dict(cut or {})
        self.taps, self.zones, self.whole, self.apart = taps, list(zones), tuple(whole), set(apart)
        self.joins = sum(n[0] for n in nets.values() if n[3])
        self.tracks = sum(n[0] for n in nets.values() if not n[3])
        self.total = self.joins + taps + self.tracks + lanes + walls

    def beats(self, other):
        """cheaper than OTHER by a hundredth of a millimetre, or as cheap and taking less of the tracks' room"""
        return self.total < other.total - 0.01 or (self.total < other.total + 0.01 and self.taken < other.taken - 0.01)

    def said(self, via):
        poured = [n for n in self.nets.values() if n[3]]
        on, of = sum(n[1] for n in poured), sum(n[2] for n in poured)
        return (f"{self.total / via:.1f} via(s)' worth: joins {self.joins / via:.1f}, taps {self.taps / via:.1f}, "
                f"tracks {self.tracks / via:.1f}, lanes {self.lanes / via:.1f}, walls {self.walls / via:.1f}; "
                f"{on} of {of} pad(s) on their rail's body")


class RailLayers:
    """PCB's rails RAILS (names, BACKGROUND the dominant one) on RAIL_LAYER or one of SPARES. PLANES: the layers a plane
    takes whole, RAIL_LAYER among them. CENSUS: fanout_census's; TRACK, CLEARANCE, VIA, DRILL: the plan's sizes,
    ARRAY_VIAS {ball array: the via its balls take} where that is another; FIXED: the rails the plan pours in any case,
    WIDTHS {rail: the track it is asked}"""

    def __init__(self, pcb, census, rails, background, rail_layer, spares, planes, track, clearance, via,
                 array_vias=None, drill=0.2, fixed=(), widths=None):
        import numpy as np
        import shapely
        from list_nets import power_name_kind
        from rail_sources import rail_sources
        self.pcb, self.background, self.rail_layer = pcb, background, rail_layer
        self.spares, self.via, self.clearance = list(spares), via, clearance
        self.track, self.drill, self.widths = track, drill, dict(widths or {})
        self.array_via = {ref: (array_vias or {}).get(ref, via) for ref in census}
        self.worth = routing_defaults.VIA_COST * routing_defaults.GRID_STEP
        self.copper = list(pcb.board_info.copper_layers)
        self.free = [l for l in self.copper[1:-1] if l not in planes]     # (the inner layers the tracks have)
        by_name = {n.name: n for n in pcb.nets.values() if n.name}
        self.rails = [n for n in dict.fromkeys(rails) if n in by_name]
        self.net_id = {n: by_name[n].net_id for n in self.rails}
        self.fixed = {background, *fixed}
        poured = set(self.net_id.values()) | {n.net_id for n in pcb.nets.values()
                                              if n.name and power_name_kind(n.name) == 'gnd'}
        self.arrays = {}
        for ref, (tool, pitch, _why) in census.items():
            pads = [p for p in pcb.footprints[ref].pads if p.pad_type != 'np_thru_hole'] if tool == 'bga' and pitch else []
            if pads:
                xs, ys = [p.global_x for p in pads], [p.global_y for p in pads]
                h = pitch / 2.0
                self.arrays[ref] = (pitch, shapely.box(min(xs) - h, min(ys) - h, max(xs) + h, max(ys) + h))
        boxes = [b for _p, b in self.arrays.values()]
        # each rail's pads: (its place, under an array, how far off it a via of its own stands); which of them the rail
        # comes from, and which draw current
        self.at, self.draws, self.enters = {}, {}, {}
        self.sources = rail_sources(pcb, self.rails)
        for n in self.rails:
            self.at[n] = []
            source = {id(p) for p in self.sources[n].pads} if n in self.sources else set()
            self.enters[n] = {k for k, p in enumerate(_pads(by_name[n])) if id(p) in source}
            self.draws[n] = [id(p) not in source and _draws(pcb.footprints.get(p.component_ref), p)
                             for p in _pads(by_name[n])]
            for p in _pads(by_name[n]):
                q = shapely.Point(p.global_x, p.global_y)
                pitch = self.arrays[p.component_ref][0] if p.component_ref in self.arrays else 0.0
                self.at[n].append((q, any(b.contains(q) for b in boxes), max(via, pitch) / 2.0))
        self._holes(poured)
        self._room(poured, track)
        self.trees = {n: [shapely.LineString([self.at[n][i][0], self.at[n][j][0]])
                          for i, j in tree([(q.x, q.y) for q, _a, _r in self.at[n]])] for n in self.rails}
        self.cross = {}
        for a, b in combinations(self.rails, 2):
            t = shapely.STRtree(self.trees[b]) if self.trees[b] else None
            k = 0 if t is None or not self.trees[a] else len(t.query(np.array(self.trees[a]), predicate='crosses')[0])
            self.cross[a, b] = self.cross[b, a] = k
        # (the band a rail's pour takes of a layer, tile by tile, and the wall it is)
        self.band, self.wall = {}, {}
        for n in self.rails:
            shape = shapely.union_all([shapely.union_all(self.trees[n]).buffer(CORRIDOR_MM / 2.0)]
                                      + [q.buffer(OCTAGON_MM, 2) for q, _a, _r in self.at[n]])
            self.band[n], self.wall[n] = self._share(shape), self._walls(shape)[0]
        self._cheaper, self._known, self._as_tracks, self._groups = {}, {}, {}, None

    # ------------------------------------------------------------ the board as it will be
    def _holes(self, poured):
        """what a fill keeps off: every plated hole and via, and the vias to come -- a ball's half a pitch off it, away
        from its array's middle; a small pad's of a poured net in it"""
        import shapely
        pcb, shapes, self.hole_net = self.pcb, [], []

        def hole(x, y, d, net):
            shapes.append(shapely.Point(x, y).buffer(d / 2.0, 6))
            self.hole_net.append(net)
        for v in pcb.vias:
            hole(v.x, v.y, v.size, v.net_id)
        for ref, fp in pcb.footprints.items():
            for p in fp.pads:
                if p.pad_type == 'np_thru_hole' or not p.net_id:
                    continue
                if p.drill:
                    hole(p.global_x, p.global_y, max(p.size_x, p.size_y), p.net_id)
                elif ref in self.arrays:
                    if len(pcb.nets[p.net_id].pads) > 1:
                        pitch, b = self.arrays[ref]
                        hole(p.global_x + math.copysign(pitch / 2.0, p.global_x - b.centroid.x),
                             p.global_y + math.copysign(pitch / 2.0, p.global_y - b.centroid.y), self.array_via[ref],
                             p.net_id)
                elif p.net_id in poured:
                    hole(p.global_x, p.global_y, self.via, p.net_id)
        self.hole_tree = shapely.STRtree(shapes)

    def _filled(self, shape, net_id, clearance, neck):
        """SHAPE as NET_ID's copper fills it, cut where one via would close it"""
        import shapely
        shut = self.via / 2.0 + clearance + neck
        shape = shape.buffer(-shut, 4).buffer(shut, 4).intersection(shape)
        at = [i for i in self.hole_tree.query(shape.buffer(clearance)) if self.hole_net[i] != net_id]
        if at:
            shape = shape.difference(shapely.union_all(self.hole_tree.geometries[at]).buffer(clearance, 6))
        # (round corners: a sharp one, grown back, bridges the neck it stands at)
        return shape.buffer(-neck / 2.0, 4).buffer(neck / 2.0, 4)

    # ------------------------------------------------------------ the lanes
    def _share(self, shape):
        """how much of each tile SHAPE covers"""
        import numpy as np
        import shapely
        if shape is None or shape.is_empty:
            return np.zeros(self.tiles.shape)
        shapely.prepare(shape)
        hit = shapely.intersects(self.tiles, shape)
        out = np.zeros(self.tiles.shape)
        out[hit] = shapely.area(shapely.intersection(self.tiles[hit], shape)) / TILE_MM ** 2
        return out

    def _room(self, poured, track):
        """the tracks foretold in each tile (mm) and what each layer lets through it"""
        import numpy as np
        import shapely
        x0, y0, x1, y1 = self.pcb.board_info.board_bounds
        nx, ny = int((x1 - x0) / TILE_MM) + 1, int((y1 - y0) / TILE_MM) + 1
        X, Y = np.meshgrid(x0 + TILE_MM * np.arange(nx), y0 + TILE_MM * np.arange(ny), indexing='ij')
        self.tiles = shapely.box(X, Y, X + TILE_MM, Y + TILE_MM)
        self.want = np.zeros((nx, ny))
        ways, self.way_net = [], []
        for net in self.pcb.nets.values():
            if net.net_id in poured or not net.name or net.name.lower().startswith('unconnected-'):
                continue
            at = [(p.global_x, p.global_y) for p in _pads(net)]
            for i, j in tree(at):
                (ax, ay), (bx, by) = at[i], at[j]
                length = math.hypot(ax - bx, ay - by)
                ways.append(shapely.LineString([at[i], at[j]]))
                self.way_net.append(net.net_id)
                n = max(1, int(length / 0.1))
                t = (np.arange(n) + 0.5) / n
                np.add.at(self.want, (((ax + (bx - ax) * t - x0) / TILE_MM).astype(int).clip(0, nx - 1),
                                      ((ay + (by - ay) * t - y0) / TILE_MM).astype(int).clip(0, ny - 1)),
                          TRACK_PER_TREE * length / n)
        self.ways = shapely.STRtree(ways)
        fits = np.full((nx, ny), TILE_MM ** 2 / (track + self.clearance))
        for ref, (pitch, b) in self.arrays.items():
            between = max(0, math.floor((pitch - self.array_via[ref] - self.clearance) / (track + self.clearance) + 1e-6))
            o = self._share(b)
            fits = fits * (1.0 - o) + between / pitch * TILE_MM ** 2 * o
        self.fits = fits
        grow = track + self.clearance
        self.room = len(self.free) * fits
        for layer in (self.copper[0], self.copper[-1]):
            g = np.zeros((nx, ny))
            for fp in self.pcb.footprints.values():
                for p in fp.pads:
                    if p.pad_type != 'np_thru_hole' and (p.drill or layer in p.layers or '*.Cu' in p.layers):
                        i, j = int((p.global_x - x0) / TILE_MM), int((p.global_y - y0) / TILE_MM)
                        if 0 <= i < nx and 0 <= j < ny:
                            g[i, j] += (p.size_x + grow) * (p.size_y + grow)
            self.room = self.room + (1.0 - np.clip(g / TILE_MM ** 2, 0.0, 1.0)) * fits

    def lanes(self, shares):
        """what the tracks pay (mm) with SHARES -- the tiles' shares the rails take, one array a layer -- lost to them"""
        import numpy as np
        from scipy import ndimage
        room = self.room
        for s in shares:
            room = room - np.clip(s, 0.0, 1.0) * self.fits
        over = np.maximum(0.0, self.want - room)
        label, n = ndimage.label(over > 1e-6, structure=np.ones((3, 3)))
        cost = 0.0
        for k, at in enumerate(ndimage.find_objects(label), 1):
            here = label[at] == k
            cost += over[at][here].sum() * min(1.0, 2.0 * self.worth / (TILE_MM * max(here.shape)))
        return float(cost)

    def _walls(self, shape):
        """([(tile x, tile y, mm)]: what each signal foretold through SHAPE would pay to get past it on that layer, and
        where; the signals)"""
        import shapely
        x0, y0, x1, y1 = self.pcb.board_info.board_bounds
        inside = shapely.box(x0 + 1.0, y0 + 1.0, x1 - 1.0, y1 - 1.0)
        pays, cut = [], set()
        for g in _pieces(shape):
            shapely.prepare(g)
            ring = shapely.LineString(g.exterior.coords)
            # (no way round along the board's edge: where the ring runs there, by its length along it)
            edge = [ring.project(shapely.Point(c)) for c in ring.coords if not inside.contains(shapely.Point(c))]
            for k in self.ways.query(g, predicate='intersects'):
                way = self.ways.geometries[k]
                part = way.intersection(g)
                if part.length < self.clearance:
                    continue
                a, b = (shapely.Point(c) for c in way.coords)
                ends = g.contains(a) + g.contains(b)
                if ends == 2:
                    continue
                cut.add(self.way_net[k])
                cost = self.worth if ends else 2.0 * self.worth
                if not ends:
                    at = sorted((way.project(shapely.Point(c)) for q in getattr(part, 'geoms', [part]) for c in q.coords))
                    s, e = sorted(ring.project(way.interpolate(d)) for d in (at[0], at[-1]))
                    through = at[-1] - at[0]
                    if not any(s < d < e for d in edge):
                        cost = min(cost, max(0.0, e - s - through))
                    if not any(d < s or d > e for d in edge):
                        cost = min(cost, max(0.0, ring.length - (e - s) - through))
                mid = part.centroid
                i = min(self.want.shape[0] - 1, max(0, int((mid.x - x0) / TILE_MM)))
                j = min(self.want.shape[1] - 1, max(0, int((mid.y - y0) / TILE_MM)))
                pays.append((i, j, cost))
        return pays, cut

    def _paid(self, walls, given):
        """what WALLS (_walls' first) cost with GIVEN layers left by the tracks: each signal's for the share of the
        signals there that the layer carries, its room in all the layers'"""
        import numpy as np
        if not walls:
            return 0.0
        i, j, mm = (np.array(c) for c in zip(*walls))
        i, j = i.astype(int), j.astype(int)
        return float((mm * self.fits[i, j] / np.maximum(np.maximum(
            self.room[i, j] - given * self.fits[i, j], self.fits[i, j]), 1e-9)).sum())

    # ------------------------------------------------------------ a layering not poured
    def _taken(self, on, whole):
        """what layering ON takes from the tracks with the spare layers WHOLE given over: the room its bands take, the
        whole of those layers', and the walls on the others"""
        import numpy as np
        shares = [np.ones(self.tiles.shape) if l in whole else sum(self.band[n] for n in on if on[n] == l)
                  for l in self.spares if l in on.values() or l in whole]
        return self.lanes(shares) + sum(self._paid(self.wall[n], len(whole)) for n in on
                                        if on[n] != self.rail_layer and on[n] not in whole)

    def whole(self, on):
        """the spare layers of layering ON the tracks had better leave to the rails, as a tuple"""
        return self._best_way(on)[1]

    def _best_way(self, on):
        on = {n: l for n, l in on.items() if l}
        used = [l for l in self.spares if l in on.values()]
        key = tuple(sorted((n, l) for n, l in on.items() if l != self.rail_layer))
        if key not in self._cheaper:
            ways = [c for k in range(len(used) + 1) for c in combinations(used, k)]
            self._cheaper[key] = min(((self._taken(on, w), w) for w in ways), key=lambda t: (round(t[0], 3), len(t[1])))
        return self._cheaper[key]

    def _takes(self, on):
        """what layering ON takes from the tracks, each of its spare layers priced the cheaper way"""
        return self._best_way(on)[0]

    def guess(self, on):
        """what layering ON ({rail: layer}) is likely to cost"""
        return self._cut(on) + self._takes(on)

    def _cut(self, on):
        """what the crossings of trees on one layer are likely to cost"""
        return 2.0 * self.worth * sum(self.cross[a, b] for a, b in combinations(on, 2) if on[a] == on[b]
                                      and not (self.background in (a, b) and on[a] == self.rail_layer))

    def propose(self):
        """{rail: layer}: every rail on the rail layer, then one moved at a time, the one that saves the most -- once
        with every spare layer shared, once with the first given over, and so on: a layer given over pays only when
        several rails move there together. The cheapest of the ends"""
        ends = [self._descend(lambda on, w=tuple(self.spares[:k]): self._cut(on) + self._taken(on, w))
                for k in range(len(self.spares) + 1)]
        return min((self._descend(self.guess, on) for on in ends), key=self.guess)

    def _descend(self, guess, start=None):
        on = dict(start or {n: self.rail_layer for n in self.rails})
        cost = guess(on)
        while True:
            best = None
            for n in self.rails:
                for l in [self.rail_layer] + self.spares:
                    if n != self.background and l != on[n]:
                        c = guess(dict(on, **{n: l}))
                        if c < cost - 1e-6 and (best is None or c < best[0] - 1e-6):
                            best = (c, n, l)
            if best is None:
                return on
            cost, n, l = best
            on[n] = l

    def moves(self, on, price):
        """the rails worth trying elsewhere, the likeliest gain first: [(rail, layer)], the layer None for a rail left to
        tracks -- the most a move to another layer can gain is what the rail pays now, less what its band takes from the
        tracks there (or gives back to them); a rail left to tracks gains what the board without its outlines says"""
        here, whole = self._best_way(on)
        out = []
        for n, (pays, _on, _of, _patches) in price.nets.items():
            if n == self.background:
                continue
            if not on[n]:
                continue
            if n not in self.fixed:
                gain = price.total - self.price([z for z in price.zones if z.net_name != n], price.whole).total
                if gain > 0.01:
                    out.append((-gain, True, n, None))
            for l in [self.rail_layer] + self.spares:
                if l != on[n]:
                    gain = pays - (self._takes(dict(on, **{n: l})) - here)
                    # (at one price a rail had better leave a layer the tracks share; one given over is no roomier for it)
                    if gain > 0.01 or (l == self.rail_layer and gain > -0.01 and on[n] not in whole):
                        out.append((-gain, l != self.rail_layer, n, l))
        return [(n, l) for _g, _s, n, l in sorted(out, key=lambda m: (m[0], m[1], m[2], m[3] or ''))]

    # ------------------------------------------------------------ a board as poured
    def _areas(self, poured):
        """{(net name, layer): (its area, the fill's clearance, its narrowest neck)} of the zones POURED: each outline
        less the outlines above it and the rule areas no pour enters"""
        import shapely
        from kicad_parser import pour_zones
        zones = {}
        for z in pour_zones(poured):
            if not z.in_footprint and z.net_name and len(z.polygon) >= 3:
                g = shapely.make_valid(shapely.Polygon(z.polygon, [h for h in (z.holes or ()) if len(h) >= 3]))
                zones.setdefault(z.layer, []).append((-(z.priority or 0), g.area, z, g))
        out = {}
        for layer, zs in zones.items():
            zs.sort(key=lambda t: t[:2])
            above = {}
            for k in (getattr(self.pcb.board_info, 'keepouts', None) or ()):
                poly = [tuple(q[:2]) for q in (k.get('polygon') or ())]
                on = set(k.get('layers') or ())
                if not k.get('copper_pour_allowed', True) and len(poly) >= 3 and (
                        layer in on or '*.Cu' in on or ('F&B.Cu' in on and layer in ('F.Cu', 'B.Cu'))):
                    above.setdefault(None, []).append(shapely.make_valid(shapely.Polygon(poly)))
            for _p, _a, z, g in zs:
                over = [o for n, gs in above.items() if n != z.net_name for o in gs if o.intersects(g)]
                # (its fill keeps the clearance off the fills above it)
                gap = self.clearance if z.clearance is None else z.clearance
                area = g.difference(shapely.union_all(over).buffer(gap, 2)) if over else g
                was = out.get((z.net_name, layer))
                out[z.net_name, layer] = (area if was is None else shapely.union(was[0], area),
                                          self.clearance if z.clearance is None else z.clearance,
                                          0.2 if z.min_thickness is None else z.min_thickness)
                above.setdefault(z.net_name, []).append(g)
        return out

    def _wide(self, name, draw):
        """(the tracks a join of NAME that carries the current of DRAW pads takes the ground of, the vias at each of its
        ends)"""
        w = max(self.widths.get(name, self.track), draw * self.track) if draw else self.track
        barrel = math.pi * self.drill * BARREL_COPPER_MM
        return ((w + self.clearance) / (self.track + self.clearance),
                max(1, math.ceil(w * TRACK_COPPER_MM / barrel - 1e-6)))

    def tracks(self, name):
        """what NAME costs left to tracks (mm)"""
        if name not in self._as_tracks:
            from poured_supplies import FlatGroups
            at = [(q.x, q.y) for q, _a, _r in self.at[name]]
            near = [[] for _ in at]
            for i, j in tree(at):
                near[i].append(j)
                near[j].append(i)
            order, seen = [(k, None) for k in sorted(self.enters[name])[:1] or [0]], set()
            for k, up in order:
                seen.add(k)
                order += [(j, k) for j in near[k] if j not in seen]
            draw = [int(d) for d in self.draws[name]]
            cost = 0.0
            for k, up in reversed(order):
                if up is not None:
                    cost += math.dist(at[k], at[up]) * TRACK_PER_TREE * self._wide(name, draw[k])[0]
                    draw[up] += draw[k]
            self._groups = self._groups or FlatGroups(self.pcb, self.track, self.clearance)
            self._as_tracks[name] = cost + self.worth * self._groups.count(self.pcb.nets[self.net_id[name]])
        return self._as_tracks[name]

    def taps(self, name):
        """what the taps of NAME's pads cost where it is poured (mm)"""
        return self.worth * TAPS_PER_PAD * len(self.at[name])

    def contested(self, name):
        """whether NAME's likely pour and another rail's, the background's aside, want the same ground"""
        return any(bool((self.band[name] * self.band[n] > 0).any()) for n in self.rails if n not in (name, self.background))

    def cut_off(self, on, price):
        """the rails of layering ON, the background's aside, that PRICE finds with pads that draw current off the piece
        their source stands on, on a layer with a sheet to give way"""
        return [n for n, (pays, held, of, patches) in price.nets.items()
                if patches and n != self.background and on.get(n) == self.rail_layer and n in self.sources
                and n in price.apart]

    def pieces(self, name, areas):
        """([(the pads of a piece of NAME's pours, its copper)], its body first, how many patches) on AREAS (_areas)"""
        import shapely
        patches = []
        for (n, _layer), (g, clearance, neck) in areas.items():
            if n == name:
                patches += _pieces(self._filled(g, self.net_id[name], clearance, neck))
        on = [{k for k, (q, _a, reach) in enumerate(self.at[name]) if g.distance(q) <= reach} for g in patches]
        root = list(range(len(patches)))

        def find(i):
            while root[i] != i:
                i = root[i]
            return i
        for i, j in combinations(range(len(patches)), 2):
            if on[i] & on[j]:
                root[find(i)] = find(j)
        bodies = {}
        for i in range(len(patches)):
            bodies.setdefault(find(i), []).append(i)
        enters = self.enters[name]
        return sorted(((set().union(*(on[i] for i in b)), shapely.union_all([patches[i] for i in b]))
                       for b in bodies.values()), key=lambda t: (not t[0] & enters, -len(t[0]), -t[1].area)), len(patches)

    def _joins(self, name, areas):
        """(what NAME pays for its joins, its pads on its body, its pads, its patches, whether a join of a piece's carries
        current) on AREAS (_areas); a rail with no pour there pays for its tracks, and has no patch"""
        its = tuple((l, g.wkb, c, w) for (n, l), (g, c, w) in areas.items() if n == name)
        if not its:
            return self.tracks(name), 0, len(self.at[name]), 0, False
        if (name, its) not in self._known:
            self._known[name, its] = self._joins_of(name, areas)
        return self._known[name, its]

    def _joins_of(self, name, areas):
        import shapely
        pads, enters = self.at[name], self.enters[name]
        bodies, patches = self.pieces(name, areas)
        reached = set().union(*(on for on, _g in bodies)) if bodies else set()
        if not reached:
            return self.tracks(name), 0, len(pads), max(1, patches), True
        if enters and not bodies[0][0] & enters:
            # (the source stands on no patch: every piece hangs on it)
            bodies.insert(0, (set(enters), shapely.union_all([pads[k][0] for k in enters])))
            reached |= enters
        held = bodies[0][0]
        # what stands apart from the body: the other bodies that hold a pad, and the pads on no patch
        apart = [(its, g) for its, g in bodies[1:] if its] \
            + [({k}, None) for k in range(len(pads)) if k not in reached]
        pays, current = self._shortest_joins(name, bodies[0], apart)
        return pays, len(held), len(pads), patches, current

    def _shortest_joins(self, name, body, apart):
        """(what it costs, whether a join of a patch's carries current): what joins APART [(its pads, its copper or None)]
        of NAME to BODY, the shortest tree over them, one join serving
        all that hangs on it, as wide as that asks. A pad alone goes by a track on its own layer, its via moved to the
        track's end -- one via more from under an array; a patch of several by a track from one of its pads or from under
        it, a via more at each end that drops to copper, one where two patches lie over one another"""
        import numpy as np
        import shapely
        if not apart:
            return 0.0, False
        pads, enters = self.at[name], self.enters[name]
        parts = [body] + apart
        shapes = np.array([body[1]] + [g if len(its) > 1 else pads[min(its)][0] for its, g in apart])
        gap = shapely.distance(shapes[:, None], shapes[None, :]) * TRACK_PER_TREE
        lone = np.array([len(its) == 1 for its, _g in parts])
        lone[0] = False
        vias = np.where(lone[:, None] | lone[None, :], 0.0, np.where(gap < 1e-6, 1.0, 2.0))
        cost = gap + self.worth * vias
        pays = self.worth * sum(1 for its, _g in apart if len(its) == 1 and pads[min(its)][1])
        inside = np.zeros(len(parts), bool)
        inside[0] = True
        near, up = cost[0].copy(), np.zeros(len(parts), int)
        order = []
        for _ in apart:
            k = int(np.argmin(np.where(inside, np.inf, near)))
            order.append(k)
            inside[k] = True
            nearer = ~inside & (cost[k] < near)
            up, near = np.where(nearer, k, up), np.where(nearer, cost[k], near)
        # (the current each join carries: the pads beyond it that draw some, none where a source of their own feeds them)
        draw = [0 if i and its & enters else sum(self.draws[name][k] for k in its) for i, (its, _g) in enumerate(parts)]
        for k in reversed(order):
            tracks, barrels = self._wide(name, draw[k])
            pays += float(gap[k, up[k]] * tracks + self.worth * vias[k, up[k]] * barrels)
            draw[up[k]] += draw[k]
        return pays, any(draw[k] and len(parts[k][0]) > 1 for k in order)

    def price(self, zones, whole=()):
        """what the board costs poured with ZONES, the spare layers WHOLE given over to the rails: a Price"""
        import numpy as np
        import shapely
        areas = self._areas(zones)
        taken = {layer: shapely.union_all([g for (n, l), (g, _c, _w) in areas.items() if l == layer])
                 for layer in self.free if layer not in whole and any(l == layer for _n, l in areas)}
        shares = [self._share(g) for g in taken.values()] + [np.ones(self.tiles.shape) for _l in whole]
        walls = {layer: self._walls(g) for layer, g in taken.items()}
        joins = {n: self._joins(n, areas) for n in self.rails}
        nets = {n: its[:4] for n, its in joins.items()}
        return Price(nets, self.lanes(shares), sum(self._paid(w, len(whole)) for w, _c in walls.values()),
                     float(sum(s.sum() for s in shares)) * TILE_MM ** 2, {l: c for l, (_w, c) in walls.items()},
                     sum(self.taps(n) for n, (_p, _on, _of, patches) in nets.items() if patches), zones, whole,
                     [n for n, its in joins.items() if its[4]])
