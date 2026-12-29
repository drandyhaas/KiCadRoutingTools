"""The supplies of a finished board that lie in tracks: each gets a block of an inner layer, as a designer pours it.

    python3 py_router/supply_blocks.py IN.kicad_pcb OUT.kicad_pcb [--track MM] [--leave NET ..]

A chain pours the grounds and one rail or two before it routes, and lays every other supply as tracks: forty pads of a
core supply on nine vias. Poured before the routing they would be filled again by every step and cost the arrays' lanes
their room; on the finished board the room is known, and a block that takes what the signals left costs them nothing.

WHICH: the supplies designers pour by the board's layers and the net's pads (poured_supplies), that have no pour. Not one
with copper that is locked or held (its copper is laid again), and none that --leave names. Only the line by which a chip senses such a supply
(a `sense:` group, sense_branch) keeps nobody out: it stays, no pad of its is the block's to feed, and the block goes round it, for KiCad's fill floods over
copper of its own net and the chip would read the pour.

WHERE. The board is read with those rails' tracks and vias out of it, on one raster a layer (CELL_MM): the room of a pour
of the least width, clear of the copper there, the holes, the pours there, the board's edge and the printed antennas, as far off
each as KiCad's filler will keep that rail's pour: by the board's own rules between the two nets too, and a pad's own clearance
(Raster.asked), and on the supply's side of the board's barriers. The rail's own plated pins are not in its way: the fill floods
them, a plug's by which its current comes in as well (Raster.of). So a block that is one piece here is one in KiCad. For each rail,
one after another, each inner layer that carries no ground pour is asked for the piece of room most of its pads
reach (REACH_MM: a via of the pad's own). Its block is what a designer draws: an octagon round each group of those pads,
corridors along the shortest ways through that piece between what hangs together inside the octagons: a group that the
signals of the layer cut in two is two. SHARE of the pads reach its body at least, else that layer has none. A corridor
goes round the vias of the layer's own supply where that is not far.

A layer that is one supply's SHEET (a pour of half the board and more) may be cut into: the block lies above it, and parts
vias of the sheet from it, those inside the block and those behind it. No other pour loses ground to a block: its outline
ends at theirs.

WHO GOES FIRST, where there is not room for all: the rail with the most pads on the chips' arrays of balls, for that is where
the current goes, and of as many the one with the most pads. (Of four orders tried on boards whose designers' own pours are
known this one gives an area to the most supplies that have one there, a chip's core supply before the larger one of its
connectors, and it leaves the least track to lay.) Where there is room for all of these with the least extended first, that
order is taken if it leaves less to lay: a small block can stand in the midst of a large one, not the other way round.

WHAT STAYS of a rail that gets a block is the copper of the pads its body does not reach: the way out of each -- the track to
a via, REACH_MM long at most, and the via -- and the straight joins between two of them that stand next to each other, or to a
pad the body does reach. The fan-out and the route planned it beside their neighbours'; without its own such a pin is shut in
by the via, or the track, that the pin beside it is given next. The block keeps CLEAR_MM off that copper: nothing of its net
touches it, so the route step gives every pad over it a via of its own.

WHAT IT COSTS is track: the least tree that joins the pads its body does not reach, and what the sheet needs for the vias it
parts: REACH_MM for each and DETOUR times what its own least tree grows by. (The sheet's vias stand where signals and other
supplies do, and a track to them goes round: the plain tree said 208 mm of a block round another one, and 430 were laid.) The
block goes to the layer where that is least, and is laid where it is less than the rail's own tracks, which it takes away;
else the rail stays in tracks.

OUT is the board with the blocks above every other pour and those rails' other tracks and vias gone: to be routed (route.py
--nets RAILS POURED --max-ripup 0): the other poured nets too, the ground among them, since the rails' new vias can part a
pad of theirs from its pour. The last line, JSON_SUMMARY, holds {"rails": [...], "poured": [...]}; no rail: OUT is IN.
"""
import collections
import copy
import functools
import json
import math
import os
import re
import sys
from types import SimpleNamespace

import numpy as np

from progress_stages import a_run, line_callback, ticking

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

CELL_MM = 0.05
#: pads of a rail this near one another are one group; its outline past them; half a corridor's width (mm)
LINK_MM, RIM_MM, HALF_MM = 5.0, 1.5, 1.5
#: a pad this near (mm) to a body gets into it by a via of its own
REACH_MM = 1.0
#: old copper between two pads is laid anew where it is longer than this many straight lines
DETOUR = 1.5
#: the ground of a block to the copper of its own net that stays (mm): the route step reads a pour off a raster, and takes a
#: via or a track that stands a cell or two from it, across a corner too, for one that touches it
CLEAR_MM = 0.35
#: a rail is poured where this share of its pads reaches one body
SHARE = 0.6
#: cells of the raster to a side of one of the corridors' grid
COARSE = 4


def _disc(r):
    k = int(math.ceil(r / CELL_MM))
    x = np.arange(-k, k + 1) * CELL_MM
    return np.hypot(x[:, None], x[None, :]) <= r


class Raster:
    """The board's inner layers on one grid. `centre[layer]`: where a pour of WIDTH can be centred, whatever its net, the
    tracks and vias of the nets WITHOUT gone; a pour of OWN, where one is named: no copper of its own is in its way. For a pour
    of one of the nets WITHOUT, whose plated pins are in the way of all the others: `of`."""

    def __init__(self, pcb, layers, clearance, width, edge, without=(), own=None):
        import shapely
        from crystals_and_antennas import antenna_areas
        from geometry_utils import pad_copper_shape
        from kicad_parser import pad_drill_capsule, pad_is_plated_through
        from plane_fill_model import kicad_fill_hole_clearance
        from route_planes import _layer_geometry
        from scipy import ndimage
        x0, y0, x1, y1 = pcb.board_info.board_bounds
        self.x0, self.y0 = x0, y0
        self.shape = (int((x1 - x0) / CELL_MM) + 1, int((y1 - y0) / CELL_MM) + 1)
        self.X = x0 + (np.arange(self.shape[0]) + 0.5) * CELL_MM
        self.Y = y0 + (np.arange(self.shape[1]) + 0.5) * CELL_MM
        self.whole = (0, self.shape[0], 0, self.shape[1])
        self.gap, self.clearance = clearance + width / 2 + CELL_MM / 2, clearance
        without = self.without = {*without, own}
        bare = copy.copy(pcb)
        bare.vias = [v for v in pcb.vias if v.net_id not in without or v.sense]         # (a sensing line stays, whose net's copper ever goes)
        antennas = antenna_areas(pcb)
        self.centre, self.fixed, self.pin, self.left, self.round, off = {}, {}, {}, {}, collections.defaultdict(set), None
        # (the hole clearance of the board, which KiCad keeps from the hole itself: round a via with a narrow ring it reaches past the copper's)
        self.hole = kicad_fill_hole_clearance(pcb)
        more, holes, pins = max(0.0, self.hole - clearance), [], []
        for p in (p for part in pcb.footprints.values() for p in part.pads if p.drill and p.net_id != own):
            (ax, ay), (bx, by), r = pad_drill_capsule(p)
            its = ('capsule', (ax, ay, bx, by, r + more))
            if own is None and p.net_id in without and pad_is_plated_through(p) and not p.sense:
                pins += [(p.net_id, *its), (p.net_id, *pad_copper_shape(p))]
            else:
                holes.append(its)
        holes += [('disc', (v.x, v.y, v.drill / 2 + more)) for v in bare.vias]
        of_pin = {(n, k, tuple(q)) for n, k, q in pins}
        for l in layers:
            g = _layer_geometry(bare, l, 0.0, edge)
            if off is None:
                off = ~self.inside(g['board'].buffer(-edge), self.whole)
            taken = off.copy()
            shapes = [(k, s) for n, k, s in g['copper'] if n != own and (n, k, tuple(s)) not in of_pin] + holes
            shapes += [('capsule', (s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2)) for s in pcb.segments
                       if s.layer == l and (s.net_id not in without or s.sense)]
            for kind, shape in shapes:
                w, on = self.cells(kind, shape)
                taken[w[0]:w[1], w[2]:w[3]] |= on
            areas = [a['area'] for a in antennas if l in a['pour']] + [shapely.Polygon(k['polygon'], k.get('holes') or None).buffer(0) for k in pcb.board_info.keepouts
                                if not k.get('copper_pour_allowed', True) and l in k['layers']]
            for poly in areas:
                w = self.window(*poly.bounds)
                if w[0] < w[1] and w[2] < w[3]:
                    taken[w[0]:w[1], w[2]:w[3]] |= self.inside(poly, w)
            pin = np.zeros(self.shape, np.int32)
            for n, kind, shape in pins:
                w, on = self.cells(kind, shape)
                pin[w[0]:w[1], w[2]:w[3]][on] = n
                self.round[n].add(w)
            self.fixed[l], self.pin[l], self.left[l] = taken, pin, np.ones(self.shape, bool)
            self.centre[l] = ndimage.distance_transform_edt(~taken & (pin == 0)) * CELL_MM >= self.gap
        if own is not None:
            self.centre = self.less({l: self.asked(pcb, own, l) for l in layers}).centre

    def _gaps(self, pcb, net_id, layer):
        """(what the model of a fill goes by, the mm a pour of NET_ID on LAYER keeps from everything) for plane_fill_model.copper_gap and pad_gap"""
        from plane_fill_model import zone_net_clearances
        nc = zone_net_clearances(pcb, SimpleNamespace(net_id=net_id, layer=layer))
        return nc, max(self.clearance, nc.get(net_id, 0.0))

    def asked(self, pcb, net_id, layer, pours=None):
        """The ground of LAYER that is shut to a pour of NET_ID beyond the clearance all copper has on this raster, a shape: what KiCad's filler keeps it
        from other nets' tracks, vias, pads and holes there -- or, where they are given, from the POURS [(net id, outline)] alone -- by a clearance rule of
        the board's .kicad_dru (the distance between two isolated sides stands there and nowhere else), a net class, or a pad's own clearance. It is told
        by what the model of a fill goes by, so that the two cannot disagree. None where nothing asks more"""
        import shapely
        from geometry_utils import pad_copper_shape, shape_geom
        from kicad_parser import pad_drill_capsule, pad_is_plated_through
        from plane_fill_model import copper_gap, hole_gap, pad_gap
        (nc, base), shapes, least = self._gaps(pcb, net_id, layer), [], self.clearance + 1e-6
        ruled = hasattr(nc, 'of')
        gap = functools.lru_cache(None)(lambda net, kind: copper_gap(nc, base, net, kind))

        def off(shape, mm):
            if mm > least:
                shapes.append((shape if hasattr(shape, 'geom_type') else shape_geom(*shape)).buffer(mm))
        if pours is None:
            nets = ruled or max(base, *nc.values(), 0.0) > least            # (else a pad may ask more, for itself)
            for s in pcb.segments if nets else ():
                if s.layer == layer and (s.net_id not in self.without or s.sense and s.net_id != net_id):
                    off(('capsule', (s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2)), gap(s.net_id, 'track'))
            for v in pcb.vias if nets else ():
                if v.net_id not in self.without or v.sense and v.net_id != net_id:
                    off(('disc', (v.x, v.y, v.size / 2)), gap(v.net_id, 'via'))
                    off(('disc', (v.x, v.y, v.drill / 2)), ruled and nc.of(v.net_id, 'hole') or 0.0)
            for p in (p for part in pcb.footprints.values() for p in part.pads if p.net_id != net_id and (nets or p.local_clearance)):
                if p.pad_type != 'np_thru_hole' and (layer in p.layers or pad_is_plated_through(p)):
                    off(pad_copper_shape(p), pad_gap(nc, base, p))
                if p.drill and (mm := hole_gap(nc, self.hole, p)) > self.hole:
                    (x1, y1), (x2, y2), r = pad_drill_capsule(p)
                    off(('capsule', (x1, y1, x2, y2, r)), mm)
        for n, outline in pours or ():
            off(outline, gap(n, 'zone') if n != net_id else 0.0)
        return shapely.union_all(shapes) if shapes else None

    def of(self, net_id):
        """This raster for a pour of NET_ID, one of the nets WITHOUT: its own plated pins are in its way no more, for KiCad's fill floods them"""
        from scipy import ndimage
        own, k = copy.copy(self), int(math.ceil(self.gap / CELL_MM)) + 1
        own.centre = dict(self.centre)
        for l in self.pin if self.round[net_id] else ():
            own.centre[l] = self.centre[l].copy()
            for i0, i1, j0, j1 in self.round[net_id]:
                i0, i1, j0, j1 = max(0, i0 - k), min(self.shape[0], i1 + k), max(0, j0 - k), min(self.shape[1], j1 + k)
                a0, b0 = max(0, i0 - k), max(0, j0 - k)
                around = np.s_[a0:i1 + k, b0:j1 + k]
                room = ndimage.distance_transform_edt(~self.fixed[l][around] & np.isin(self.pin[l][around], (0, net_id))) * CELL_MM >= self.gap
                own.centre[l][i0:i1, j0:j1] = room[i0 - a0:i1 - a0, j0 - b0:j1 - b0] & self.left[l][i0:i1, j0:j1]
        return own

    def less(self, shut):
        """This raster for a pour that may not lie in the ground SHUT {layer: a shape or None}"""
        shut = {l: g for l, g in shut.items() if g is not None and not g.is_empty}
        if not shut:
            return self
        own = copy.copy(self)
        own.centre = {l: a & ~self.inside(shut[l].buffer(self.gap - self.clearance), self.whole) if l in shut else a for l, a in self.centre.items()}
        return own

    def window(self, x0, y0, x1, y1):
        i0, i1 = int((x0 - self.x0) / CELL_MM), int((x1 - self.x0) / CELL_MM) + 1
        j0, j1 = int((y0 - self.y0) / CELL_MM), int((y1 - self.y0) / CELL_MM) + 1
        return max(0, i0), min(self.shape[0], i1), max(0, j0), min(self.shape[1], j1)

    def cells(self, kind, shape):
        """(window, mask) of a 'box' (x0, y0, x1, y1), a 'disc' (x, y, r) or a 'capsule' (x1, y1, x2, y2, r)"""
        if kind == 'box':
            w = self.window(*shape)
            x, y = self.X[w[0]:w[1], None], self.Y[None, w[2]:w[3]]
            return w, (x >= shape[0]) & (x <= shape[2]) & (y >= shape[1]) & (y <= shape[3])
        ax, ay, bx, by, r = (shape[0], shape[1], shape[0], shape[1], shape[2]) if kind == 'disc' else shape
        w = self.window(min(ax, bx) - r, min(ay, by) - r, max(ax, bx) + r, max(ay, by) + r)
        x, y = self.X[w[0]:w[1], None], self.Y[None, w[2]:w[3]]
        dx, dy = bx - ax, by - ay
        length = dx * dx + dy * dy
        t = np.clip(((x - ax) * dx + (y - ay) * dy) / length, 0, 1) if length > 0 else 0.0
        return w, (x - ax - t * dx) ** 2 + (y - ay - t * dy) ** 2 <= r * r

    def inside(self, poly, w):
        """which cells of window W have their centre in POLY: along each row a ring's crossings turn it on and off"""
        X, Y = self.X[w[0]:w[1]], self.Y[w[2]:w[3]]
        turns = np.zeros((len(X), len(Y) + 1), np.uint8)
        for part in getattr(poly, 'geoms', [poly]):
            for ring in ([part.exterior, *part.interiors] if part.geom_type == 'Polygon' and not part.is_empty else ()):
                xy = np.asarray(ring.coords)
                for (ax, ay), (bx, by) in zip(xy[:-1, :2], xy[1:, :2]):
                    i0, i1 = np.searchsorted(X, (min(ax, bx), max(ax, bx)))
                    if i0 < i1:
                        at = np.searchsorted(Y, ay + (X[i0:i1] - ax) * ((by - ay) / (bx - ax)))
                        turns[np.arange(i0, i1), at] ^= 1
        return np.bitwise_xor.accumulate(turns[:, :-1], axis=1).astype(bool)

    def take(self, layer, w, mask, apart=0.0):
        """MASK of window W is a pour's ground now: no other's within the clearance, or within APART (mm) where that is more"""
        from scipy import ndimage
        i0, i1, j0, j1 = w
        gap = self.gap + max(0.0, apart - self.clearance)
        p = int(math.ceil(gap / CELL_MM)) + 1
        a0, a1, b0, b1 = max(0, i0 - p), min(self.shape[0], i1 + p), max(0, j0 - p), min(self.shape[1], j1 + p)
        near = np.ones((a1 - a0, b1 - b0), bool)
        near[i0 - a0:i1 - a0, j0 - b0:j1 - b0] = ~mask
        off = ndimage.distance_transform_edt(near) * CELL_MM >= gap
        self.centre[layer][a0:a1, b0:b1] &= off
        self.left[layer][a0:a1, b0:b1] &= off

    def pieces(self, mask, w, points, reach=REACH_MM):
        """(MASK, a mask of window W, by its pieces' numbers; [(a piece's number, [which of POINTS come within REACH of
        it])], the piece most of them reach first, each point with the first it reaches; one that reaches none is in none)"""
        from scipy import ndimage
        lab, n = ndimage.label(mask, structure=np.ones((3, 3)))
        k, disc, at = int(reach / CELL_MM), _disc(reach), {}
        for m, (x, y) in enumerate(points if n else ()):
            i, j = int((x - self.x0) / CELL_MM) - w[0], int((y - self.y0) / CELL_MM) - w[2]
            a0, a1, b0, b1 = max(0, i - k), min(lab.shape[0], i + k + 1), max(0, j - k), min(lab.shape[1], j + k + 1)
            on = lab[a0:a1, b0:b1][disc[a0 - i + k:a1 - i + k, b0 - j + k:b1 - j + k]] if a0 < a1 and b0 < b1 else np.zeros(0, int)
            at[m] = {q for q in np.unique(on).tolist() if q}
        out = []
        while True:
            count = collections.Counter(q for s in at.values() for q in s)
            if not count:
                return lab, out
            best = max(count, key=lambda q: (count[q], -q))
            out.append((best, [m for m, s in at.items() if best in s]))
            at = {m: s for m, s in at.items() if best not in s}

    def near(self, mask, w, x, y, reach):
        """whether a cell of MASK, a mask of window W, lies within REACH of (X, Y)"""
        disc = _disc(reach)
        k, i, j = len(disc) // 2, int((x - self.x0) / CELL_MM) - w[0], int((y - self.y0) / CELL_MM) - w[2]
        a0, a1, b0, b1 = max(0, i - k), min(mask.shape[0], i + k + 1), max(0, j - k), min(mask.shape[1], j + k + 1)
        return a0 < a1 and b0 < b1 and bool(mask[a0:a1, b0:b1][disc[a0 - i + k:a1 - i + k, b0 - j + k:b1 - j + k]].any())

    def body(self, mask, w, points):
        """(the piece of MASK, a mask of window W, that most of POINTS reach; [which of them do])"""
        lab, got = self.pieces(mask, w, points)
        return (lab == got[0][0], got[0][1]) if got else (np.zeros(mask.shape, bool), [])

    def corridors(self, room, w, parts, shy=()):
        """[[(x, y)]]: the ways through ROOM, a mask of window W, that join its PARTS, masks of it: the shortest, a step
        counted once more for each of the points SHY within a corridor's half width of it"""
        from scipy.sparse import csr_matrix
        from scipy.sparse.csgraph import dijkstra
        n = COARSE
        nx, ny = room.shape[0] // n, room.shape[1] // n
        fine = lambda mask: mask[:nx * n, :ny * n].reshape(nx, n, ny, n).transpose(0, 2, 1, 3)   # noqa: E731 -- [i, j, a, b]
        cell = fine(room)
        free = cell.any(axis=(2, 3))
        ids = np.full(free.shape, -1)
        ids[free] = np.arange(int(free.sum()))
        X, Y = (self.x0 + (w[0] + (np.arange(nx) + 0.5) * n) * CELL_MM, self.y0 + (w[2] + (np.arange(ny) + 0.5) * n) * CELL_MM)
        count = np.ones(free.shape)
        for x, y in shy:
            (i0, i1), (j0, j1) = np.searchsorted(X, (x - HALF_MM, x + HALF_MM)), np.searchsorted(Y, (y - HALF_MM, y + HALF_MM))
            count[i0:i1, j0:j1] += np.hypot(X[i0:i1, None] - x, Y[None, j0:j1] - y) <= HALF_MM
        a, b, cost = [], [], []
        near = lambda s, t: (s & t).any(-1) | (s[..., 1:] & t[..., :-1]).any(-1) | (s[..., :-1] & t[..., 1:]).any(-1)    # noqa: E731
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            here, there = np.s_[:nx - di, max(0, -dj):ny - max(0, dj)], np.s_[di:, max(0, dj):ny - max(0, -dj)]
            p, q, s, t = ids[here], ids[there], cell[here], cell[there]
            # two cells are neighbours where their fine cells touch: a track at 45 degrees passes between two that do not
            on = (near(s[..., -1, :], t[..., 0, :]) if not dj else near(s[..., -1], t[..., 0]) if not di
                  else s[..., -1, -1] & t[..., 0, 0] if dj > 0 else s[..., -1, 0] & t[..., 0, -1])
            a.append(p[on])
            b.append(q[on])
            cost.append((math.hypot(di, dj) / 2 * (count[here] + count[there]))[on])
        size = int(free.sum())
        graph = csr_matrix((np.concatenate(cost), (np.concatenate(a), np.concatenate(b))), shape=(size, size))
        left = [c for c in (ids[fine(m).any(axis=(2, 3))] for m in parts) if len(c)]
        have, where, ways = left.pop(0) if left else [], np.argwhere(free), []
        while left:
            dist, prev, _src = dijkstra(graph, directed=False, indices=have, min_only=True, return_predecessors=True)
            k = min(range(len(left)), key=lambda q: float(dist[left[q]].min()))
            end = int(left[k][np.argmin(dist[left[k]])])
            group = left.pop(k)
            if not np.isfinite(dist[end]):
                continue
            way = [end]
            while prev[way[-1]] >= 0:
                way.append(int(prev[way[-1]]))
            ways.append([(X[where[q][0]], Y[where[q][1]]) for q in way])
            have = np.concatenate([have, way, group])
        return ways


def what_stays(pcb, net_id, served, bad=lambda copper: False):
    """The copper of net NET_ID that stays beside its block, [via or track]: of each pad that stands at none of the points
    SERVED the way out -- the shortest over its net's copper to a via, no longer than REACH_MM; a via in the pad is one, with
    no track -- and, of each link of the least tree over those pads and the ones served, which are one node of it, what joins
    the two now, where that is no longer than DETOUR straight lines. BAD(via or track): it cannot stay, no way goes over it"""
    import heapq
    from check_connected import _point_in_pad
    from geometry_utils import point_to_segment_distance, via_on_layer
    vias = [v for v in pcb.vias if v.net_id == net_id and not v.sense and not bad(v)]
    tracks = [s for s in pcb.segments if s.net_id == net_id and not s.graphic and not s.arc and not s.sense and not bad(s)]
    pads = [p for p in pcb.pads_by_net.get(net_id, ()) if p.pad_type != 'np_thru_hole' and not p.sense]
    ways = collections.defaultdict(list)            # node: [(its neighbour, mm, the copper between them)]

    def join(a, b, mm, copper=None):
        ways[a].append((b, mm, copper))
        ways[b].append((a, mm, copper))
    ends = {}
    for s in tracks:
        ends[id(s)] = a, b = [(s.layer, round(x, 3), round(y, 3)) for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
        join(a, b, math.dist(a[1:], b[1:]), s)
    at = {e for ab in ends.values() for e in ab}
    for s in tracks:                                # an end on another track, between that one's ends
        a, b = ends[id(s)]
        for e in at:
            if e[0] == s.layer and e not in (a, b) and math.dist(e[1:], a[1:]) + math.dist(e[1:], b[1:]) <= math.dist(a[1:], b[1:]) + 1e-3 \
                    and point_to_segment_distance(e[1], e[2], s.start_x, s.start_y, s.end_x, s.end_y) <= 2e-3:
                join(e, a, math.dist(e[1:], a[1:]), s)
                join(e, b, math.dist(e[1:], b[1:]), s)
    for i, v in enumerate(vias):
        for e in at:
            if math.dist((v.x, v.y), e[1:]) <= v.size / 2 and via_on_layer(v, e[0]):
                join(('via', i), e, math.dist((v.x, v.y), e[1:]), v)
    for i, p in enumerate(pads):
        for e in at:
            if (p.drill or e[0] in p.layers) and _point_in_pad(e[1], e[2], p, 1e-3):
                join(('pad', i), e, 0.0)
        for k, v in enumerate(vias):
            if _point_in_pad(v.x, v.y, p, v.size / 2):
                join(('pad', i), ('via', k), 0.0, v)

    def ways_from(i):
        """{node: (mm, the copper on the way)} of all that hangs together with pad I"""
        queue, seen, count = [(0.0, 0, ('pad', i), ())], {}, 0
        while queue:
            mm, _c, k, way = heapq.heappop(queue)
            if k in seen:
                continue
            seen[k] = mm, way
            for q, d, copper in ways[k]:
                if q not in seen:
                    count += 1
                    heapq.heappush(queue, (mm + d, count, q, way + ((copper,) if copper and copper not in way else ())))
        return seen
    left = [i for i, p in enumerate(pads) if (round(p.global_x, 3), round(p.global_y, 3)) not in served]
    at_block = [i for i in range(len(pads)) if i not in left]
    apart = lambda i, k: math.hypot(pads[i].global_x - pads[k].global_x, pads[i].global_y - pads[k].global_y)     # noqa: E731
    stay, of_tree, todo = {}, list(at_block), set(left)
    while todo:
        straight, i, k = min((apart(i, k), i, k) for i in todo for k in of_tree) if of_tree else (0.0, min(todo), None)
        todo.discard(i)
        of_tree.append(i)
        seen = ways_from(i)
        out = min(((mm, q[1]) for q, (mm, _w) in seen.items() if q[0] == 'via' and mm <= REACH_MM), default=None)
        if out and not pads[i].drill:
            stay.update({id(c): c for c in seen['via', out[1]][1]})
        ends_at = at_block if k in at_block else [k]
        now = min((seen['pad', q] for q in ends_at if ('pad', q) in seen), key=lambda t: t[0], default=None)
        if now and now[0] <= DETOUR * straight:
            stay.update({id(c): c for c in now[1]})
    return list(stay.values())


def _tree_mm(points, parts):
    """the length of the least tree that joins POINTS, those of one of PARTS ([[which of them]]) joined already"""
    from scipy.sparse.csgraph import minimum_spanning_tree
    from scipy.spatial.distance import cdist
    near = 1e-6                                 # (nothing, to the tree, is no edge at all)
    d = cdist(points, points) + near
    for part in parts:
        d[np.ix_(part, part)] = near
    return float(minimum_spanning_tree(d).sum())


class Sheet:
    """A supply's pour of most of a layer and what stands on it: its vias and plated pads. ROOM: the raster of its layer
    for a pour of its own."""

    def __init__(self, pcb, net_id, layer, room):
        vias = [v for v in pcb.vias if v.net_id == net_id]
        self.net, self.layer, self.room, self.gaps = net_id, layer, room, room._gaps(pcb, net_id, layer)
        self.at = [(v.x, v.y) for v in vias] + [(p.global_x, p.global_y) for p in pcb.pads_by_net.get(net_id, ()) if p.drill]
        self.touch = min((v.size for v in vias), default=0.4) / 2
        self.on, self.tree = None, None

    def ask(self):
        """(how many of its vias stand on its body, the length of the least tree that joins the rest to it)"""
        if not self.at:
            return 0, 0.0
        got = self.room.pieces(self.room.centre[self.layer], self.room.whole, self.at, self.touch)[1]
        return len(got[0][1]) if got else 0, _tree_mm(self.at, [m for _q, m in got])

    def under(self, w, ground, net_id):
        """(vias parted, mm its tree grows by, the room left) of a block of NET_ID with GROUND, a mask of window W, above it"""
        from plane_fill_model import copper_gap
        was = self.room.centre[self.layer]
        if self.tree is None:
            self.on, self.tree = self.ask()
        self.room.centre[self.layer] = was.copy()
        self.room.take(self.layer, w, ground, copper_gap(*self.gaps, net_id, 'zone'))
        on, tree = self.ask()
        left, self.room.centre[self.layer] = self.room.centre[self.layer], was
        return self.on - on, tree - self.tree, left

    def cut(self, left):
        """a block is laid: LEFT is its room now"""
        self.room.centre[self.layer], self.tree = left, None


def _shape(c, more=0.0):
    """a via or a track, MORE mm wider on every side"""
    from shapely.geometry import LineString, Point
    return (Point(c.x, c.y).buffer(c.size / 2 + more) if hasattr(c, 'drill')
            else LineString([(c.start_x, c.start_y), (c.end_x, c.end_y)]).buffer(c.width / 2 + more))


def _meets(raster, c, layer, w, body, width, laid):
    """whether the via or the track C meets the block with BODY, a mask of window W, on LAYER, or one LAID before,
    [(layer, outline)]: a via the body alone, for a block goes round it; a track cuts what it meets in two"""
    via = hasattr(c, 'drill')
    if not via and any(k == c.layer and o.intersects(_shape(c)) for k, o in laid):
        return True
    if not via and c.layer != layer:
        return False
    a, b, r = ((c.x, c.y), (c.x, c.y), c.size) if via else ((c.start_x, c.start_y), (c.end_x, c.end_y), c.width)
    n = 1 + int(math.dist(a, b) / (r / 2))
    return any(raster.near(body, w, a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, (r + width) / 2 + CLEAR_MM) for i in range(n + 1))


def _part_of(raster, outline, w, body):
    """the part of OUTLINE that BODY, a mask of window W, lies in: what is cut out of it may have parted it"""
    from shapely.geometry import Point
    if outline.geom_type == 'Polygon':
        return outline
    i, j = np.argwhere(body)[0]
    return min(outline.geoms, key=Point(raster.X[w[0] + i], raster.Y[w[2] + j]).distance)


def _block(raster, layer, points, width, shy=(), older=None):
    """([which of POINTS reach the block's body], its outline, its window, the body) of the block for POINTS on LAYER, or
    None where fewer than SHARE of them would. SHY: what its corridors keep from (Raster.corridors); OLDER: the ground of the
    pours that lose none to it, the clearance round them with it"""
    from plane_split_raster import mitred_band, octagon
    from route_planes import _clusters
    from shapely.geometry import Point, Polygon
    from shapely.ops import unary_union
    xs, ys = zip(*points)
    past = RIM_MM + HALF_MM + 1.0
    w = raster.window(min(xs) - past, min(ys) - past, max(xs) + past, max(ys) + past)
    room = raster.centre[layer][w[0]:w[1], w[2]:w[3]]
    piece, on = raster.body(room, w, points)
    if len(on) < SHARE * len(points):
        return None
    shapes, parts = [], []
    for g in sorted(_clusters([points[i] for i in on], LINK_MM), key=lambda g: -len(g)):
        shapes.append(octagon(g, RIM_MM))
        v = raster.window(*shapes[-1].bounds)
        at = np.s_[v[0] - w[0]:v[1] - w[0], v[2] - w[2]:v[3] - w[2]]
        lab, got = raster.pieces(piece[at] & raster.inside(shapes[-1], v), v, g)
        for q, _on in got:
            parts.append(np.zeros(piece.shape, bool))
            parts[-1][at] = lab == q
    if len(parts) > 1:
        shapes += [mitred_band(way, HALF_MM) if len(way) > 1 else Point(way[0]).buffer(HALF_MM) for way in raster.corridors(piece, w, parts, shy)]
    whole = unary_union(shapes).buffer(0)
    outline = Polygon(max(getattr(whole, 'geoms', [whole]), key=lambda g: g.area).exterior).simplify(2 * CELL_MM)
    if older is not None and (outline := outline.difference(older)).is_empty:
        return None
    # (its body is told in a window of its own: a corridor at the rim of the first one is wider than what lies in it, and ground of the block that the body
    # did not have was given to the next block, which KiCad then parted there)
    w = raster.window(*outline.bounds)
    room = raster.centre[layer][w[0]:w[1], w[2]:w[3]]
    piece, on = raster.body(room & raster.inside(outline.buffer(-width / 2), w), w, points)
    if len(on) < SHARE * len(points):
        return None
    return on, _part_of(raster, outline, w, piece), w, piece


@a_run
def plan(pcb, rails, clearance, width, edge, progress_callback=None):
    """([(net id, layer, [outline, its holes ..], the copper of the net that stays)], the first above the rest, [what is said
    of each rail]) for the RAILS (net ids) of the finished board PCB"""
    rails, left = list(rails), []
    while True:
        blocks, said = _plan(pcb, rails, clearance, width, edge, progress_callback)
        rest = [n for n in rails if n in {b[0] for b in blocks}]
        if len(rest) in (0, len(rails)):
            return blocks, left + said
        # (one that stays in its tracks keeps them, and they are in the way of the others' blocks, which are planned anew round them)
        left += [s for s in said if not any(s.startswith(pcb.nets[n].name + ': ') for n in rest)]
        rails = rest


def _plan(pcb, rails, clearance, width, edge, progress_callback=None):
    """`plan`, as if the copper of all the RAILS were gone"""
    from kicad_parser import detect_package_type, pour_zones
    from list_nets import board_grounds
    from plane_split_raster import octagon
    from scipy import ndimage
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    if progress_callback:
        progress_callback(0, 0, 'Areas for the supplies...')
    copper = pcb.board_info.copper_layers
    zones = [z for z in pour_zones(pcb.zones) if z.net_id and not z.in_footprint and len(z.polygon) > 2]
    grounds = board_grounds(pcb)
    ground = lambda z: z.net_name in grounds                                                 # noqa: E731
    layers = [l for l in copper[1:-1] if not any(z.layer == l and ground(z) for z in zones)]
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    if not layers or not rails:
        return [], []
    raster = Raster(pcb, layers, clearance, width, edge, without=set(rails))
    sheets, rest = {}, []
    for z in sorted((z for z in zones if z.layer in layers), key=lambda z: -(z.priority or 0)):
        poly = Polygon(z.polygon, [h for h in z.holes if len(h) > 2]).buffer(0)
        if poly.area >= (x1 - x0) * (y1 - y0) / 2 and z.layer not in sheets:
            sheets[z.layer] = Sheet(pcb, z.net_id, z.layer, Raster(pcb, [z.layer], clearance, width, edge, without=set(rails), own=z.net_id))
        else:
            rest.append((z.layer, poly, max(clearance, z.clearance or 0.0) + 1e-3, z.net_id))
    older = {k: unary_union([poly.buffer(gap) for l, poly, gap, _n in rest if l == k]) for k, *_z in rest}
    for l, poly, *_z in rest:
        w = raster.window(*poly.bounds)
        for r in [raster] + [s.room for k, s in sheets.items() if k == l]:
            r.take(l, w, r.inside(poly, w))
    from break_lines import shut as torn
    from domains import domains
    from sense_branch import pour_cut
    sides = domains(pcb)
    # (a block stays on its supply's side of the board's barriers, ends where the board is to be broken, and stands as far from the others' copper as the
    # board's own rules say)
    shut = {(n, l): [*whole, raster.asked(pcb, n, l), raster.asked(pcb, n, l, [(z[3], z[1]) for z in rest if z[0] == l]), pour_cut(pcb, n, l, CLEAR_MM)]
            for n in rails for whole in [[sides.closed(n), *torn(pcb, n, edge)]] for l in layers}
    joined = lambda shapes: unary_union(its) if (its := [g for g in shapes if g is not None]) else None      # noqa: E731
    points = {n: sorted({(round(p.global_x, 3), round(p.global_y, 3)) for p in pcb.pads_by_net[n] if p.pad_type != 'np_thru_hole' and not p.sense}) for n in rails}
    arrays = {ref for ref, part in pcb.footprints.items() if detect_package_type(part) in ('BGA', 'PGA')}
    balls = {n: sum(p.component_ref in arrays for p in pcb.pads_by_net[n]) for n in rails}
    mm = {n: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in pcb.segments if s.net_id == n) for n in rails}
    room, whole = (raster.centre, raster.left), {l: s.room.centre[l] for l, s in sheets.items()}

    def lay(order):
        """(the blocks, what is said, the track that is left to lay in mm) of the rails ORDER, one after another"""
        out, said, laid, to_lay = [], [], [], 0.0
        raster.centre, raster.left = ({l: a.copy() for l, a in q.items()} for q in room)
        for l, a in whole.items():
            sheets[l].cut(a.copy())
        for n in ticking(order):
            name, of, best, own = pcb.nets[n].name, len(points[n]), None, mm[n]
            closed = {l: joined([*shut[n, l], raster.asked(pcb, n, l, [(b[0], o) for b, (k, o) in zip(out, laid) if k == l])]) for l in layers}
            mine = raster.of(n).less(closed)
            for l in layers:
                b = _block(mine, l, points[n], width, sheets[l].at if l in sheets else (), joined([closed[l], older.get(l)]))
                if not b:
                    continue
                taken = ndimage.binary_dilation(b[3], _disc(width / 2 + CELL_MM / 2))
                parted, grows, left = sheets[l].under(b[2], taken, n) if l in sheets else (0, 0.0, None)
                costs = _tree_mm(points[n], [b[0]]) + REACH_MM * max(0, parted) + DETOUR * grows
                key = (round(costs, 3), l not in sheets, b[1].area)
                if best is None or key < best[0]:
                    best = key, l, b, taken, parted, left
            if not best:
                said.append(f"{name}: left in tracks, no layer has a piece of room that {SHARE:.0%} of its {of} pads reach")
                to_lay += own
                continue
            (costs, _s, area), l, (on, outline, w, body), taken, parted, left = best
            to_lay += min(costs, own)
            cut = f", {parted} via(s) of {pcb.nets[sheets[l].net].name} parted from the sheet" if parted > 0 else ''
            if costs >= own:
                said.append(f"{name}: left in tracks, {own:.0f} mm of them: a block on {l} would leave {costs:.0f} mm to lay{cut}")
                continue
            raster.take(l, w, taken)
            if left is not None:
                sheets[l].cut(left)
            stay = what_stays(pcb, n, {points[n][i] for i in on}, lambda c: _meets(raster, c, l, w, body, width, laid))
            for c in stay:
                (at, on_it), its = (raster.cells('disc', (c.x, c.y, c.size / 2)), layers) if hasattr(c, 'drill') else (
                    raster.cells('capsule', (c.start_x, c.start_y, c.end_x, c.end_y, c.width / 2)), [k for k in layers if k == c.layer])
                for k in its:
                    raster.take(k, at, on_it)
                # (in a pocket of the outline that the body does not reach: no ground of the block touches it)
                if l in its:
                    outline = _part_of(raster, outline.difference(_shape(c, CLEAR_MM)), w, body)
            laid.append((l, outline))
            rings = [[(round(x, 4), round(y, 4)) for x, y in list(ring.coords)[:-1]] for ring in (outline.exterior, *outline.interiors)]
            out.append((n, l, rings, stay))
            said.append(f"{name}: {l}, {len(on)} of {of} pads at its body, {area:.0f} mm2, {costs:.0f} mm of track to lay where there were {own:.0f}{cut}")
        return out, said, to_lay
    got = lay(sorted(rails, key=lambda n: (-balls[n], -len(points[n]), n)))
    if len(rails) > 1:
        other = lay(sorted(rails, key=lambda n: (octagon(points[n], RIM_MM).area, n)))
        if {n for n, *_b in got[0]} <= {n for n, *_b in other[0]} and other[2] < got[2]:
            got = other
    return got[:2]


def without_copper(text, names, stay=()):
    """The board's text less the tracks and vias of the nets NAMES, but for those whose uuid is in STAY"""
    from kicad_parser import find_matching_paren
    ids = {m[1] for n in names for m in [re.search(r'\(net (\d+) "%s"\)' % re.escape(n), text)] if m}
    out, i = [], 0
    for m in re.finditer(r'\n[\t ]+\((?:segment|via|arc)\b', text):
        start = text.index('(', m.start())
        end = find_matching_paren(text, start)
        net = re.search(r'\(net (?:"((?:[^"\\]|\\.)*)"|(\d+))', text[start:end])
        if net and (net[1] in names or net[2] in ids) and not any(u in stay for u in re.findall(r'\(uuid "([^"]+)"\)', text[start:end])):
            out.append(text[i:m.start()])
            i = end
    return ''.join(out) + text[i:]


def may_pour(pcb, track):
    """(the supplies of PCB designers pour that have no pour, what is said of its other nets, the nets that have one): the
    first this step may pour, and a chain lays them and the last again after it. TRACK: the width of the tracks, in mm, that
    could join a small supply on its own face"""
    from kicad_parser import pour_zones
    from pour_last import like_the_largest
    from poured_supplies import poured_supplies
    poured = {z.net_name for z in pour_zones(pcb.zones) if z.net_id and not z.in_footprint and len(z.polygon) > 2}
    return *poured_supplies(pcb, len(pcb.board_info.copper_layers), track, like_the_largest(pcb)[0], skip=poured), poured


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    import routing_defaults as RD
    from copy_board import copy_siblings
    from finish_rules import board_edge
    from kicad_parser import parse_kicad_pcb, pcb_uses_name_nets, pour_zones
    from kicad_writer import generate_zone_sexpr
    from pour_last import like_the_largest
    from poured_supplies import supplies_lines
    from sense_branch import held_elsewhere
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--track', type=float, default=RD.TRACK_WIDTH, help='the width of the tracks, in mm, that could join a small supply on its own face')
    p.add_argument('--leave', nargs='+', default=[], metavar='NET', help='supplies that stay in their tracks, by name')
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    zones = [z for z in pour_zones(pcb.zones) if z.net_id and not z.in_footprint and len(z.polygon) > 2]
    clearance, width, like = like_the_largest(pcb)
    names, why, poured = may_pour(pcb, args.track)
    held = {pcb.nets[n].name for n in held_elsewhere(pcb) if n in pcb.nets}
    said = supplies_lines([n for n in names if n not in held], why) + [f'{n}: left as it is, some of its copper is locked or held' for n in names if n in held]
    said += [f'{n}: left as it is, as asked' for n in names if n in args.leave and n not in held]
    held.update(args.leave)
    ids = {n.name: i for i, n in pcb.nets.items()}
    blocks, more = plan(pcb, [ids[n] for n in names if n not in held], clearance, width, board_edge(args.input), progress_callback=line_callback())
    said += more
    rails = [pcb.nets[n].name for n, _l, _o, _s in blocks]
    text = open(args.input, encoding='utf-8').read()
    if blocks:
        text = without_copper(text, set(rails), {c.uuid for *_b, stay in blocks for c in stay if c.uuid} | {c.uuid for c in [*pcb.segments, *pcb.vias] if c.sense and c.uuid})
        top = max((z.priority or 0 for z in zones), default=0)
        add = ''.join('\n' + generate_zone_sexpr(n, pcb.nets[n].name, l, rings[0], holes=rings[1:], clearance=clearance, min_thickness=width,
                                                 direct_connect=like is None or like.pad_connection != 'thermal',
                                                 use_net_name=pcb_uses_name_nets(pcb), priority=top + len(blocks) - i)
                      for i, (n, l, rings, _s) in enumerate(blocks))
        end = text.rstrip().rindex(')')
        text = text[:end].rstrip() + add + '\n' + text[end:]
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    print('\n'.join('  ' + s for s in said))
    print('JSON_SUMMARY: ' + json.dumps({'rails': rails, 'poured': sorted(poured), 'said': said}), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
