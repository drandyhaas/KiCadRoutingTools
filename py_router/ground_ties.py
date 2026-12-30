"""The ground of a finished board's layers tied together where the signals' return currents have a long way round.

    python3 py_router/ground_ties.py IN.kicad_pcb OUT.kicad_pcb --via-size MM --via-drill MM [--pitch MM]

The current that goes out on a track comes back in the poured copper nearest to it, beside it on its own layer or on the layer
next to it. Where that ends, cut by another net, or where the signal goes on to another layer, it runs to the next place
where the pours are joined, and back. When the last track is laid the ground of two layers is joined at the pads alone.

WHAT CARRIES IT: of the pours beside the track and over and under it, the nearest, and each no more than SHARE times as far.
Two layers that are a board's thickness apart have it in the ground beside the track; where the next layer is a fifth of a
millimetre away, both have it.

THE WAYS. The poured copper of the board (KiCad's own fill of it), the tracks and pads of its nets, their vias and plated
pads and the capacitors between a supply and a ground are one graph (Copper). Each place along a signal's track where all that
carried its return current ends and something else goes on (a gap), and each of its vias between two layers where other copper
carries it (a turn), is a pair of points in it; the way round is the shortest way between the two (breaks).

THE TIES. Every place where the router would put a via of the ground, inside the ground's fill on two layers or more, is a
way from one layer to the other too, at the price the router has for a via (TIE_MM of track). A return current that is better
off with that price paid gets the via, the one that gains most first; the next one finds it there and pays nothing. So a via
is laid only where it saves some signal more than it costs, and the run says which, and how much.

DROPPED FIELDS. Where tracks ring a field of a pour and no pad of its net stands in it, KiCad's fill leaves it out: a layer that is
ground on paper is bare. One via to the ground of another layer keeps it. Each field of LEAST_MM2 and more gets one, the
largest first, near its middle, where the ground of another layer lies over or under it.

LOOSE ENDS. A stretch of a pour farther than --pitch from every tie hangs in the air at that end. It gets one as far out as
one fits. Where the board's record has a frequency for its fast lines, the distance is a twentieth of the wave in this board, as
for the grid of route_planes.py --stitch-max-freq (via_places.pitch_at).

TWICE IN A CHAIN, both times by the ground's last step (ground_finish.finish): before the ground is set farther off the other nets, for a tie holds a field at a distance that would lose
it, and when it is, for a signal's return current finds other gaps then.

A SECOND LOOK at a board that has its ties lays none. So a return current that gained nothing at first is asked again when all
the others have theirs, for the last tie laid may be half of its short way; and the hole that a tie makes in a supply's pour is no
cut in the copper under a signal.

None is laid that would part another net's pour from a pad of its own, or leave one on a thread of it (pour_guard), nor
where no pour of the ground reaches a pad. Without a KiCad to fill the board nothing is laid. No track, via or pour of the
board changes.
"""
import collections
import heapq
import json
import math
import os
import sys
import tempfile

import numpy as np

from progress_stages import a_run, line_callback, ticking
import routing_defaults as RD
from via_places import ViaPlaces, pitch_at

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: What a tie costs, in mm of the way it saves: the router's price of a via
TIE_MM = RD.VIA_COST * RD.GRID_STEP
#: A way round is followed this far (mm); a longer one counts as this long
FAR_MM = 20.0
#: mm of way through a capacitor from one pour to another
CAP_MM = 1.5
#: Copper up to so many times as far from a track as the nearest carries its return current too; none does that is farther than REACH_MM
SHARE, REACH_MM = 2.0, 1.5
#: What carried it and carries it again no farther on along the track than this (mm), past the clearance of a via, say, carries it all the way if the way round is short
AGAIN_MM = 3.0
#: mm2: a field is worth a via from here on. On 165 boards with ground on two layers and more designers gave one to 37 % of their fields of 5 to 10 mm2, to half of
#: those of 10 to 15, to two of three up to 50 and to four of five above 75; how wide or how long a field is changes little
LEAST_MM2 = 10.0
#: mm round a via within which the hole it makes in another net's pour closes
HOLE_MM = 0.8
#: The cells (mm) the pours are read on; so many of them to a side of one of the graph's; the most of them on a board; the side of the squares it is gone
#: through by, each with as much of its surroundings as the ways in it reach (one no longer than FAR_MM strays FAR_MM / 2)
FINE_MM, TIMES, CELLS, SQUARE_MM = 0.1, 2, 9e6, 24.0


def _parity(rings, x0, y0, h, shape):
    """which cells of the raster have their centre inside RINGS, [(N, 2) array]: a row's crossings turn it on and off"""
    a = np.concatenate(rings)
    b = np.concatenate([np.roll(r, -1, axis=0) for r in rings])
    row = lambda v: np.clip(np.ceil((v - x0) / h - 0.5).astype(int), 0, shape[0])          # noqa: E731
    i0, i1 = row(np.minimum(a[:, 0], b[:, 0])), row(np.maximum(a[:, 0], b[:, 0]))
    on = i1 > i0
    a, b, i0, n = a[on], b[on], i0[on], (i1 - i0)[on]
    k = np.repeat(np.arange(len(n)), n)
    i = np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n) + i0[k]
    y = a[k, 1] + (x0 + (i + 0.5) * h - a[k, 0]) * (b[k, 1] - a[k, 1]) / (b[k, 0] - a[k, 0])
    turns = np.zeros((shape[0], shape[1] + 1), np.int32)
    np.add.at(turns, (i, np.clip(np.ceil((y - y0) / h - 0.5).astype(int), 0, shape[1])), 1)
    return (np.cumsum(turns[:, :-1], axis=1) & 1).astype(bool)


class Copper:
    """The poured copper of PCB, a raster a layer. FILLS {(net name, layer): [polygon]}: KiCad's fill of it. `fill`: the pours alone, `at`: with the tracks,
    pads and vias of their nets, every TIMES-th cell; `isles` {(net, layer): what `_isles` says of its polygons}, of the GROUNDS;
    `barrels` [(x, y, net, its layers, radius)], `caps` [(pad, pad)]"""

    def __init__(self, pcb, fills, grounds):
        import _placer_path  # noqa: F401  (placement lives in py_placer/)
        from geometry_utils import via_on_layer
        from kicad_parser import pad_is_plated_through
        from placement.groups import is_decoupling_cap
        from power_drop import layer_heights
        self.pcb, self.layers = pcb, list(pcb.board_info.copper_layers)
        x0, y0, x1, y1 = pcb.board_info.board_bounds
        self.x0, self.y0, wide, high = x0 - 0.5, y0 - 0.5, x1 - x0 + 1.0, y1 - y0 + 1.0
        self.h = max(FINE_MM, math.sqrt(wide * high / CELLS))
        self.g = self.h * TIMES
        self.shape = (int(wide / self.h) + 1, int(high / self.h) + 1)
        ids = {n.name: i for i, n in pcb.nets.items() if n.name}
        self.fill, self.isles = {l: np.zeros(self.shape, np.int32) for l in self.layers}, {}
        for (name, l), polys in sorted(fills.items(), key=lambda t: (t[0][0] not in grounds, t[0])):
            rings = [np.asarray(p, float) for p in polys if len(p) > 2]
            if rings and l in self.fill and name in ids:
                self.fill[l][_parity(rings, self.x0, self.y0, self.h, self.shape)] = ids[name]
                if name in grounds:
                    self.isles[ids[name], l] = self._isles(rings)
        self.poured = {int(n) for f in self.fill.values() for n in np.unique(f) if n}
        self._heal([v for v in pcb.vias if v.free and v.net_id in {ids[n] for n in grounds if n in ids}])
        z = layer_heights(pcb)[0]
        #: {layer: [(the layer next to it, mm between them)]}, of those with a pour
        self.next = {l: [(k, max(0.05, abs(z[l] - z[k]))) for j in (i - 1, i + 1) if 0 <= j < len(self.layers) for k in [self.layers[j]] if self.fill[k].any()]
                     for i, l in enumerate(self.layers)}
        copper = {l: f.copy() for l, f in self.fill.items()}
        for s in pcb.segments:
            if s.net_id in self.poured and s.layer in copper and not s.graphic:
                self._stroke(copper[s.layer], s.net_id, s.start_x, s.start_y, s.end_x, s.end_y, max(s.width / 2, self.h))
        self.barrels, self.caps = [], []
        for v in pcb.vias:
            if v.net_id in self.poured:
                on = [l for l in self.layers if via_on_layer(v, l)]
                self.barrels.append((v.x, v.y, v.net_id, on, v.size / 2))
                for l in on:
                    self._stroke(copper[l], v.net_id, v.x, v.y, v.x, v.y, v.size / 2)
        for f in pcb.footprints.values():
            mine = [p for p in f.pads if p.net_id in self.poured and p.pad_type != 'np_thru_hole']
            for p in mine:
                for l in self.layers:
                    if l in p.layers or '*.Cu' in p.layers:
                        self._pad(copper[l], p)
                if pad_is_plated_through(p):
                    self.barrels.append((p.global_x, p.global_y, p.net_id, self.layers, max(p.size_x, p.size_y) / 2))
            if len({p.net_id for p in mine}) == 2 and is_decoupling_cap(f, f.reference):
                self.caps.append([next(p for p in mine if p.net_id == n) for n in sorted({p.net_id for p in mine})])
        self.at = {l: c[TIMES // 2::TIMES, TIMES // 2::TIMES] for l, c in copper.items()}
        self.coarse = self.at[self.layers[0]].shape
        self.high = (pcb.board_info.board_thickness or 1.6) / max(1, len(self.layers) - 1)

    def _isles(self, rings):
        """(of every TIMES-th cell which of the polygons RINGS it lies in, 1 on, 0: none, [the pairs of them that are one piece of copper: they lie over one another or touch]). Not those
        that only come near: where the fill's least width cuts a neck there are 0.02 mm between the two"""
        import shapely
        which, met, near = np.zeros(self.shape, np.int32), set(), {}
        for k, r in enumerate(rings, 1):
            i0, i1, j0, j1 = self._window(*r.min(axis=0), *r.max(axis=0))
            if i0 < i1 and j0 < j1:
                part, on = which[i0:i1, j0:j1], _parity([r], self.x0 + i0 * self.h, self.y0 + j0 * self.h, self.h, (i1 - i0, j1 - j0))
                met |= {(int(q), k) for q in np.unique(part[on]) if q}
                part[on] = k
        for a, b in ((which[1:], which[:-1]), (which[:, 1:], which[:, :-1]), (which[1:, 1:], which[:-1, :-1]), (which[1:, :-1], which[:-1, 1:])):
            i, j = np.nonzero((a != b) & (a > 0) & (b > 0))
            for p in np.unique(np.sort(np.stack([a[i, j], b[i, j]], axis=1), axis=1), axis=0).tolist():
                here = np.isin(a[i, j], p) & np.isin(b[i, j], p)
                near.setdefault(tuple(p), []).append((i[here].min(), i[here].max(), j[here].min(), j[here].max()))
        for (a, b), at in near.items():
            if (a, b) not in met:
                (i0, _i, j0, _j), (_k, i1, _l, j1) = np.min(at, axis=0), np.max(at, axis=0)
                window = shapely.box(self.x0 + (i0 - 2) * self.h, self.y0 + (j0 - 2) * self.h, self.x0 + (i1 + 4) * self.h, self.y0 + (j1 + 4) * self.h)
                edges = []
                for r in (rings[a - 1], rings[b - 1]):
                    its = shapely.linestrings(np.stack([r, np.roll(r, -1, axis=0)], axis=1))
                    edges.append(shapely.multilinestrings(its[shapely.intersects(its, window)]))
                if shapely.distance(*edges) < 0.001:
                    met.add((a, b))
        return which[TIMES // 2::TIMES, TIMES // 2::TIMES], sorted(met)

    def _heal(self, ties):
        """the holes that the vias TIES make in the pours of other nets, filled in (the module's text)"""
        from scipy.ndimage import binary_dilation, label
        for v in ties:
            r = v.size / 2 + HOLE_MM
            for f in self.fill.values():
                i0, i1, j0, j1 = self._window(v.x - r, v.y - r, v.x + r, v.y + r)
                win = f[i0:i1, j0:j1]
                i, j = int((v.x - self.x0) / self.h) - i0, int((v.y - self.y0) / self.h) - j0
                if not (0 <= i < win.shape[0] and 0 <= j < win.shape[1]) or win[i, j]:
                    continue
                part, _n = label(win == 0)
                hole = part == part[i, j]
                if not (hole[0].any() or hole[-1].any() or hole[:, 0].any() or hole[:, -1].any()):      # (else a gap that was there)
                    round_ = np.unique(win[binary_dilation(hole) & ~hole])
                    if len(round_) == 1:
                        win[hole] = round_[0]

    def _window(self, x0, y0, x1, y1):
        i = lambda v: int((v - self.x0) / self.h)                                       # noqa: E731
        j = lambda v: int((v - self.y0) / self.h)                                       # noqa: E731
        return max(0, i(x0)), min(self.shape[0], i(x1) + 1), max(0, j(y0)), min(self.shape[1], j(y1) + 1)

    def _stroke(self, grid, net, ax, ay, bx, by, r):
        i0, i1, j0, j1 = self._window(min(ax, bx) - r, min(ay, by) - r, max(ax, bx) + r, max(ay, by) + r)
        if i0 >= i1 or j0 >= j1:
            return
        x = self.x0 + (np.arange(i0, i1)[:, None] + 0.5) * self.h
        y = self.y0 + (np.arange(j0, j1)[None, :] + 0.5) * self.h
        dx, dy = bx - ax, by - ay
        q = dx * dx + dy * dy
        t = np.clip(((x - ax) * dx + (y - ay) * dy) / q, 0, 1) if q > 0 else 0.0
        grid[i0:i1, j0:j1][(x - ax - t * dx) ** 2 + (y - ay - t * dy) ** 2 <= r * r] = net

    def _pad(self, grid, p):
        from check_pads import _copper_geometry
        g = _copper_geometry(p)
        if g.is_empty:
            return
        i0, i1, j0, j1 = self._window(*g.bounds)
        if i0 < i1 and j0 < j1:
            rings = [np.asarray(r.coords)[:-1] for q in getattr(g, 'geoms', [g]) if q.geom_type == 'Polygon' for r in (q.exterior, *q.interiors)]
            on = _parity(rings, self.x0 + i0 * self.h, self.y0 + j0 * self.h, self.h, (i1 - i0, j1 - j0))
            grid[i0:i1, j0:j1][on] = p.net_id

    def cell(self, layer, x, y, net=None, reach=0.0):
        """(layer, i, j) of the cell of NET (None: of any) on LAYER nearest to (X, Y), no farther than REACH; None: there is none"""
        i, j, k = int((x - self.x0) / self.g), int((y - self.y0) / self.g), int(math.ceil(reach / self.g)) + 1
        i0, i1, j0, j1 = max(0, i - k), min(self.coarse[0], i + k + 1), max(0, j - k), min(self.coarse[1], j + k + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        c = self.at[layer][i0:i1, j0:j1]
        on = c > 0 if net is None else c == net
        if not on.any():
            return None
        far = np.where(on, np.hypot(np.arange(i0, i1)[:, None] - i, np.arange(j0, j1)[None, :] - j), np.inf)
        p, q = np.unravel_index(int(far.argmin()), far.shape)
        return layer, i0 + int(p), j0 + int(q)

    def others_near(self, layer, x, y, r, net):
        """whether a pour of another net than NET lies on LAYER within R of (X, Y)"""
        i0, i1, j0, j1 = self._window(x - r, y - r, x + r, y + r)
        got = self.fill[layer][i0:i1, j0:j1]
        u, v = np.nonzero((got != 0) & (got != net))
        return bool((np.hypot(self.x0 + (i0 + u + 0.5) * self.h - x, self.y0 + (j0 + v + 0.5) * self.h - y) <= r).any())


class Break:
    """One place where a return current cannot run on under its track: from one of the cells FRM to one of TO. `was`, `now`: mm of its way round before and
    after the ties"""
    __slots__ = ('kind', 'net', 'at', 'frm', 'to', 'now', 'was')

    def __init__(self, kind, net, at, frm, to):
        self.kind, self.net, self.at, self.frm, self.to, self.now, self.was = kind, net, at, frm, to, 0.0, None


def _carriers(far):
    """which of the distances FAR, [array], each with inf where there is no copper, carry a return current: the least, and those no more than SHARE times it"""
    far = np.asarray(far, float)
    far = np.where(far <= REACH_MM, far, np.inf)
    least = far.min(axis=0)
    return np.isfinite(far) & (far <= SHARE * least)


def breaks(pcb, cu, signals):
    """[Break] of the nets SIGNALS on the board PCB with the poured copper CU"""
    from reference_plane import _chains, _sample
    from scipy.ndimage import distance_transform_edt
    out, segs, ends = [], collections.defaultdict(lambda: collections.defaultdict(list)), collections.defaultdict(set)
    for s in pcb.segments:
        if s.net_id in signals and not s.graphic and s.layer in cu.fill:
            segs[s.layer][s.net_id].append(s)
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                ends[s.net_id, int(x), int(y)].add((x, y, s.layer))
    turns = collections.defaultdict(list)                   # {layer: [[the vias from or to it, .. of one via]]}
    for v in pcb.vias:
        if v.net_id in signals:
            i, j = int(v.x), int(v.y)
            on = {l for a in (-1, 0, 1) for b in (-1, 0, 1) for x, y, l in ends.get((v.net_id, i + a, j + b), ()) if math.hypot(x - v.x, y - v.y) <= v.size / 2}
            on = sorted(on, key=cu.layers.index)
            for pair in zip(on, on[1:]):
                turns[pair[0]].append((v, pair, 0))
                turns[pair[1]].append((v, pair, 1))
    side = {}                                               # {(via's number, pair): [the cells that carry on the first layer, on the second]}
    for layer in cu.layers:
        if layer not in segs and layer not in turns:
            continue
        # (how far each place is from the pours of its own layer, and where the nearest of them is)
        own, near = distance_transform_edt(cu.fill[layer] == 0, return_indices=True) if cu.fill[layer].any() else (None, None)
        by = cu.next[layer]

        def carried(xs, ys, half):
            """(the distances of the copper that may carry at the points, [array]; the net of each there; its cell of the raster, [(i, j)])"""
            i = np.clip(((np.asarray(xs) - cu.x0) / cu.h).astype(int), 0, cu.shape[0] - 1)
            j = np.clip(((np.asarray(ys) - cu.y0) / cu.h).astype(int), 0, cu.shape[1] - 1)
            far, nets, at = [], [], []
            for k, high in by:
                n = cu.fill[k][i, j]
                far.append(np.where(n > 0, high, np.inf))
                nets.append(n)
                at.append((k, i, j))
            if own is not None:
                p, q = near[0][i, j], near[1][i, j]
                far.append(np.maximum(own[i, j] * cu.h - half, 0.05))
                nets.append(cu.fill[layer][p, q])
                at.append((layer, p, q))
            return far, nets, at

        def cells(at, nets, on, k):
            return [c for (l, i, j), n, y in zip(at, nets, on) if y[k]
                    for c in [cu.cell(l, cu.x0 + (i[k] + 0.5) * cu.h, cu.y0 + (j[k] + 0.5) * cu.h, int(n[k]), 0.2)] if c is not None]
        for net, its in sorted(segs[layer].items()) if by or own is not None else ():
            for chain in _chains(its):
                pts, run = _sample(chain, max(0.1, cu.h))
                far, nets, at = carried(*zip(*pts), chain[0][0].width / 2)
                on = _carriers(far)
                some = np.flatnonzero(on.any(axis=0))
                if len(some) < 2:
                    continue
                a, z = some[:-1], some[1:]
                goes_on = np.any([on[k][a] & on[k][z] & (nets[k][a] == nets[k][z]) for k in range(len(nets))], axis=0) & (z == a + 1)
                upto = -1
                for p, q in zip(a[~goes_on].tolist(), z[~goes_on].tolist()):
                    if p < upto:
                        continue
                    last = int(np.searchsorted(run, run[p] + AGAIN_MM, side='right'))
                    again = [(p + 1 + int(np.argmax(more)), k) for k in range(len(nets)) if on[k][p] for more in [on[k][p + 1:last] & (nets[k][p + 1:last] == nets[k][p])] if more.any()]
                    upto, k = min(again, default=(q, None))
                    only = on if k is None else np.arange(len(nets))[:, None] == k
                    ab = [cells(at, nets, on & only, i) for i in (p, upto)]
                    if all(ab) and not set(ab[0]) & set(ab[1]):
                        out.append(Break('gap', net, pts[(p + q) // 2], *ab))
        for v, pair, end in turns[layer]:
            # (the pours round a via stand off it: the nearest of each layer)
            got = [(cu.cell(k, v.x, v.y, None, REACH_MM), high) for k, high in by] + [(cu.cell(layer, v.x, v.y, None, REACH_MM), None)]
            got = [(c, max(0.05, math.hypot(cu.x0 + (c[1] + 0.5) * cu.g - v.x, cu.y0 + (c[2] + 0.5) * cu.g - v.y) - v.size / 2) if high is None else high) for c, high in got if c is not None]
            on = _carriers([[d] for _c, d in got]) if got else []
            side.setdefault((id(v), pair), [None, None])[end] = [c for (c, _d), y in zip(got, on) if y[0]]
    at_via = collections.defaultdict(list)
    for (i, _pair), ab in side.items():
        at_via[i].append(ab)
    for v in pcb.vias:
        for ab in at_via.get(id(v), ()):
            same = {(c[0], int(cu.at[c[0]][c[1], c[2]])) for c in ab[0] or ()} & {(c[0], int(cu.at[c[0]][c[1], c[2]])) for c in ab[1] or ()}
            if all(ab) and not same:
                out.append(Break('turn', v.net_id, (v.x, v.y), *ab))
    return out


class Square:
    """One part of the board, the cells I0 to I1 and J0 to J1 of the raster, as a graph: its copper, the BARRELS and capacitors in it, and SITES for ties
    [(x, y, net, [(layer, i, j) it joins])]. `bare`: the ways as they are; `graph`: with a way through each site at its price"""

    def __init__(self, cu, box, barrels, sites):
        from scipy.sparse import csr_matrix
        self.cu, self.box, self.sites = cu, box, sites
        i0, i1, j0, j1 = box
        self.ids, n, a, b, w = {}, 0, [], [], []
        nx, ny = i1 - i0, j1 - j0
        for l in cu.layers:
            c = cu.at[l][i0:i1, j0:j1]
            on = c > 0
            self.ids[l] = np.full((nx, ny), -1, np.int64)
            self.ids[l][on] = np.arange(n, n + int(on.sum()))
            n += int(on.sum())
            for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
                p, q = np.s_[:nx - di, max(0, -dj):ny - max(0, dj)], np.s_[di:, max(0, dj):ny - max(0, -dj)]
                join = (c[p] > 0) & (c[p] == c[q])
                a.append(self.ids[l][p][join])
                b.append(self.ids[l][q][join])
                w.append(np.full(int(join.sum()), cu.g * math.hypot(di, dj)))
        self.n, more, self.tied = n, [], []
        for x, y, net, on, r in barrels:
            got = [(cu.layers.index(l), self.node(cu.cell(l, x, y, net, r + 0.2))) for l in on]
            got = [t for t in got if t[1] is not None]
            more += [(p, q, cu.high * (j - i)) for (i, p), (j, q) in zip(got, got[1:])]
            if len(got) > 1:
                self.tied.append((net, [q for _i, q in got]))
        for one, two in cu.caps:
            ends = [next((q for l in cu.layers if l in p.layers or '*.Cu' in p.layers for q in [self.node(cu.cell(l, p.global_x, p.global_y, p.net_id, 0.2))]
                          if q is not None), None) for p in (one, two)]
            if None not in ends:
                more.append((*ends, CAP_MM))
        hubs = [(n + k, self.node(c)) for k, s in enumerate(sites) for c in s[3]]
        ints = lambda v: np.array(v, np.int64)                                              # noqa: E731
        a = np.concatenate([*a, ints([m[0] for m in more]), ints([h for h, _q in hubs])])
        b = np.concatenate([*b, ints([m[1] for m in more]), ints([q for _h, q in hubs])])
        w = np.concatenate([*w, np.array([m[2] for m in more], float), np.full(len(hubs), TIE_MM / 2)])
        size = n + len(sites)
        self.graph = csr_matrix((np.concatenate([w, w]), (np.concatenate([a, b]), np.concatenate([b, a]))), shape=(size, size))
        row = np.repeat(np.arange(size), np.diff(self.graph.indptr))
        end = np.maximum(row, self.graph.indices)
        its = np.nonzero(end >= n)[0]
        its = its[np.argsort(end[its], kind='stable')]
        self.edge = np.split(its, np.searchsorted(end[its], np.arange(n + 1, size)))
        self.bare = self.graph.copy()
        self.bare.data[its] = np.inf

    def node(self, cell):
        """the graph's number of a CELL (layer, i, j); None where it is no copper, or outside"""
        if cell is None:
            return None
        i0, i1, j0, j1 = self.box
        l, i, j = cell
        k = int(self.ids[l][i - i0, j - j0]) if i0 <= i < i1 and j0 <= j < j1 else -1
        return k if k >= 0 else None

    def shut(self, k):
        self.graph.data[self.edge[k]] = np.inf

    def lay(self, k):
        """the site K is a tie now: no more to pay"""
        for g in (self.graph, self.bare):
            g.data[self.edge[k]] = self.cu.high / 2

    def way(self, b, graph, limit=FAR_MM):
        """(mm, [the sites it goes through]) of the shortest way round the break B, (LIMIT, []) for one no shorter"""
        from scipy.sparse.csgraph import dijkstra
        frm, to = ([q for q in map(self.node, s) if q is not None] for s in (b.frm, b.to))
        if not frm or not to:               # (a cut so long that one end of it lies outside)
            return limit, []
        for lim in [m for m in (TIE_MM, 2 * TIE_MM) if m < limit] + [limit]:
            d, prev, _src = dijkstra(graph, directed=True, indices=frm, min_only=True, limit=lim, return_predecessors=True)
            q = min(to, key=lambda t: d[t])
            if d[q] < lim:
                break
        else:
            return limit, []
        mm, through = float(d[q]), []
        while prev[q] >= 0:
            if q >= self.n:
                through.append(int(q) - self.n)
            q = prev[q]
        return mm, through

    def far(self, src, limit=np.inf):
        """mm from each cell to the nearest of the cells SRC, as the ways are"""
        from scipy.sparse.csgraph import dijkstra
        return dijkstra(self.bare, directed=True, indices=src, min_only=True, limit=limit)


class Ground:
    """The ties of one board, square by square"""

    def __init__(self, pcb, cu, places, grounds):
        from scipy.ndimage import distance_transform_edt
        self.pcb, self.cu, self.places, self.vias, self.told = pcb, cu, places, [], []
        self.nets = [g for g in sorted(grounds & cu.poured) if sum(bool((f == g).any()) for f in cu.fill.values()) > 1]
        self.deep = {}                                  # {(ground, layer): the cells of the graph where a via's copper lies in its fill whole}
        r, k = places.size / 2 + cu.h / 2, TIMES // 2
        for g in self.nets:
            for l in cu.layers:
                if (cu.fill[l] == g).any():
                    self.deep[g, l] = (distance_transform_edt(np.pad(cu.fill[l] == g, 1))[1:-1, 1:-1][k::TIMES, k::TIMES] * cu.h >= r) & (cu.at[l] == g)
        self.barrels = list(cu.barrels)
        self.hung, self.piece = self._hung()
        self.every = {k: d.copy() for k, d in self.deep.items()}        # (those in the fields too that get no tie and go)
        self.gone, self.back = {}, False                # ({(ground, layer): the cells of the fill in the fields that went, numbered through}; whether one of them has come back)

    def _hung(self):
        """({(ground, layer): the cells of its copper that hang together with a pad of it}, {(ground, layer): the number of the piece each cell is of, 0: none}): a tie
        between two pieces that no pad reaches ties nothing. A piece is an island of KiCad's fill, and two are joined where they touch and by a track, a pad or a via of the net, not
        by standing side by side (Copper._isles): a tie into the one of two that no pad reaches was left alone on the board"""
        from scipy.ndimage import label
        from scipy.sparse import csr_matrix
        from scipy.sparse.csgraph import connected_components
        out, piece = {}, {}
        for g in self.nets:
            lab, n, pairs = {}, 0, []
            for l in self.cu.layers:
                on = self.cu.at[l] == g
                isle, met = self.cu.isles.get((g, l), (0, []))
                isle = np.where(on, isle, 0)
                (at, k), most = label(on & (isle == 0), structure=np.ones((3, 3))), int(isle.max(initial=0))        # (AT: the tracks, pads and vias beside the fill)
                pairs += [(a + n, b + n) for a, b in met if max(a, b) <= most]
                here = lab[l] = piece[g, l] = np.where(isle > 0, isle + n, np.where(at > 0, at + n + most, 0))
                for a, b in ((here[1:], here[:-1]), (here[:, 1:], here[:, :-1]), (here[1:, 1:], here[:-1, :-1]), (here[1:, :-1], here[:-1, 1:])):
                    touch = (a != b) & (a > 0) & (b > 0) & ((a > n + most) | (b > n + most))
                    pairs += np.unique(np.stack([a[touch], b[touch]], axis=1), axis=0).tolist()
                n += most + k
            for s in self.pcb.segments:                     # (and what a track of the net runs through, where it lies in the fill)
                if s.net_id == g and s.layer in lab and not s.graphic:
                    k = np.linspace(0, 1, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / self.cu.g * 2) + 2)
                    i, j = (np.clip(((a + k * (b - a) - c) / self.cu.g).astype(int), 0, m - 1) for a, b, c, m in (
                        (s.start_x, s.end_x, self.cu.x0, self.cu.coarse[0]), (s.start_y, s.end_y, self.cu.y0, self.cu.coarse[1])))
                    its = [int(q) for q in np.unique(lab[s.layer][i, j]) if q]
                    pairs += list(zip(its, its[1:]))

            def of(l, x, y, r):
                c = self.cu.cell(l, x, y, g, r)             # noqa: B023
                return None if c is None else int(lab[l][c[1], c[2]])       # noqa: B023
            for x, y, net, on, r in self.barrels:
                got = [q for q in (of(l, x, y, r + 0.2) for l in on) if q] if net == g else []
                pairs += list(zip(got, got[1:]))
            pads = {q for p in self.pcb.pads_by_net.get(g, ()) if p.pad_type != 'np_thru_hole' for l in self.cu.layers if l in p.layers or '*.Cu' in p.layers
                    for q in [of(l, p.global_x, p.global_y, 0.2)] if q}
            a, b = np.array(pairs, np.int64).reshape(-1, 2).T
            part = connected_components(csr_matrix((np.ones(len(a)), (a, b)), shape=(n + 1, n + 1)), directed=False)[1]
            held = np.isin(part, [part[q] for q in pads])
            held[0] = False
            for l in self.cu.layers:
                out[g, l] = held[lab[l]]
        return out, piece

    def fields(self):
        """the ties that keep the fields KiCad's fill would drop (the module's text); a field that gets none is no copper any more"""
        cu, step = self.cu, self.places.config.grid_step
        for g in self.nets:
            on = [l for l in cu.layers if (g, l) in self.deep]
            loose = [(int(n), l, int(k)) for l in on for q in [self.piece[g, l] * ~self.hung[g, l]] for k, n in zip(*np.unique(q[q > 0], return_counts=True))]
            loose, again = sorted(((n * cu.g ** 2, l, k) for n, l, k in loose), key=lambda f: (-f[0], cu.layers.index(f[1]), f[2])), True
            while again:                                    # (a field that is held now may hold the next)
                again = False
                for f in list(loose):
                    mm2, l, k = f
                    mine = self.piece[g, l] == k
                    if mm2 < LEAST_MM2 or self.hung[g, l][mine].any():
                        continue
                    over = np.any([self.deep[g, m] & self.hung[g, m] for m in on if m != l], axis=0) if len(on) > 1 else np.zeros_like(mine)
                    its, middle = np.argwhere(mine & self.deep[g, l] & over), np.argwhere(mine).mean(axis=0)
                    for i, j in its[np.argsort(np.hypot(*(its - middle).T), kind='stable')][:200].tolist():
                        x, y = (round((c + (q + 0.5) * cu.g) / step) * step for c, q in ((cu.x0, i), (cu.y0, j)))
                        if self.via(x, y, g, {'for': '', 'kind': 'field', 'mm2': round(mm2, 1), 'layer': l}):
                            again = True
                            break
            for l in on:
                bare = (self.piece[g, l] > 0) & ~self.hung[g, l]
                if bare.any():
                    cu.at[l][bare] = 0
                    self.deep[g, l] &= ~bare
                    wide = np.repeat(np.repeat(bare, TIMES, axis=0), TIMES, axis=1)[:cu.shape[0], :cu.shape[1]]
                    part = cu.fill[l][:wide.shape[0], :wide.shape[1]]
                    self.gone[g, l] = np.nonzero(wide & (part == g))
                    part[self.gone[g, l]] = 0

    def sites(self, box):
        """[(x, y, ground, [the cells it joins])] of the cells of BOX: one in each four of them"""
        i0, i1, j0, j1 = box
        cu, step, out = self.cu, self.places.config.grid_step, []
        for g in self.nets:
            on = [l for l in cu.layers if (g, l) in self.deep]
            many = sum(self.deep[g, l][i0:i1, j0:j1].astype(np.int8) for l in on) > 1
            hung = np.any([self.deep[g, l][i0:i1, j0:j1] & self.hung[g, l][i0:i1, j0:j1] for l in on], axis=0)
            its = np.argwhere(many & hung) + (i0, j0)
            seen = set()
            for i, j in its[np.lexsort((its[:, 1], its[:, 0], its[:, 0] % 2 + its[:, 1] % 2))].tolist():
                if (i // 2, j // 2) in seen:
                    continue
                x, y = (round((c + (k + 0.5) * cu.g) / step) * step for c, k in ((cu.x0, i), (cu.y0, j)))
                if self.places.open(g, x, y) and not self.places.in_band(g, x, y):
                    seen.add((i // 2, j // 2))
                    out.append((x, y, g, [(l, i, j) for l in on if self.deep[g, l][i, j]]))
        return out

    def via(self, x, y, net, why):
        """a via of NET at (X, Y), where one may stand and parts no other net's pour; whether it is laid"""
        from kicad_parser import Via
        if not self.places.open(net, x, y) or self.places.in_band(net, x, y):
            return False
        # (every pour that would draw back from it, not only one that lies under its middle)
        r = self.places.size / 2 + self.places.config.clearance
        others = [l for l in self.cu.layers if self.cu.others_near(l, x, y, r, net)]
        if others and not self.places.leaves_whole(net, x, y, others):
            return False
        self.places.take(x, y, net)
        k = math.ceil(self.places.size / 2 / self.cu.g)
        i, j = int((x - self.cu.x0) / self.cu.g), int((y - self.cu.y0) / self.cu.g)
        a, b = np.ogrid[max(0, i - k):min(self.cu.coarse[0], i + k + 1), max(0, j - k):min(self.cu.coarse[1], j + k + 1)]
        ring = np.hypot(self.cu.x0 + (a + 0.5) * self.cu.g - x, self.cu.y0 + (b + 0.5) * self.cu.g - y) <= self.places.size / 2
        for l in self.cu.layers:
            its = self.piece.get((net, l))
            # (a field too small for a tie of its own that this one meets: the fill keeps it now)
            for n in np.unique(its[a, b][ring & ~self.hung[net, l][a, b]]).tolist() if its is not None else ():
                if n:
                    mine = its == n
                    self.hung[net, l] |= mine
                    self.deep[net, l] |= mine & self.every[net, l]
                    self.cu.at[l][mine] = net
                    if (net, l) in self.gone:
                        p, q = self.gone[net, l]
                        here = mine[p // TIMES, q // TIMES]
                        self.cu.fill[l][p[here], q[here]] = net
                        self.back = True
            self.cu.at[l][a, b][ring] = net
        size, drill = self.places.size, self.places.drill
        self.vias.append(Via(x=x, y=y, size=size, drill=drill, layers=['F.Cu', 'B.Cu'], net_id=net, free=True))
        self.barrels.append((x, y, net, self.cu.layers, size / 2))
        self.told.append({'x': round(x, 4), 'y': round(y, 4), 'net': self.pcb.nets[net].name, **why})
        return True

    def put(self, sq, k, why):
        """the site K of the square SQ gets its via; whether it did"""
        x, y, net, cells = sq.sites[k]
        laid = self.via(x, y, net, why)
        (sq.lay if laid else sq.shut)(k)
        return laid

    def _in(self, box):
        """the barrels in the cells of BOX"""
        i0, i1, j0, j1 = box
        cu = self.cu
        x0, x1, y0, y1 = cu.x0 + i0 * cu.g, cu.x0 + i1 * cu.g, cu.y0 + j0 * cu.g, cu.y0 + j1 * cu.g
        return [b for b in self.barrels if x0 <= b[0] <= x1 and y0 <= b[1] <= y1]

    def returns(self, whole, its):
        """the ties for the breaks ITS, read in the square WHOLE"""
        sq = Square(self.cu, whole, self._in(whole), self.sites(whole))
        # (a way no longer than a tie costs has nothing to gain: asked first, and near)
        todo, laid = [], set()
        for n, b in enumerate(its):
            b.now = sq.way(b, sq.bare)[0]
            b.was = b.now if b.was is None else b.was
            if b.now >= TIE_MM and sq.sites:
                mm, through = sq.way(b, sq.graph, b.now)
                if through:
                    todo.append((mm - b.now, n, b))
        heapq.heapify(todo)
        while todo:
            _gain, n, b = heapq.heappop(todo)
            while True:
                b.now = sq.way(b, sq.bare, b.now)[0]
                mm, through = sq.way(b, sq.graph, b.now)
                if not through:
                    break
                if todo and mm - b.now > todo[0][0] + 1e-6:
                    heapq.heappush(todo, (mm - b.now, n, b))
                    break
                new = [k for k in through if k not in laid]
                was, now = round(b.now, 1), round(mm - TIE_MM * len(new), 1)
                got = [k for k in new if self.put(sq, k, {'for': self.pcb.nets[b.net].name, 'kind': b.kind, 'at': [round(v, 3) for v in b.at], 'was_mm': was, 'now_mm': now})]
                laid |= set(got)
                if len(got) == len(new):
                    b.now = sq.way(b, sq.bare, b.now)[0]
                    break

    def ends(self, whole, core, pitch):
        """the ties for what hangs loose in the cells CORE of the square WHOLE: the site farthest from every tie, as long as one is farther than PITCH"""
        sq, sites = Square(self.cu, whole, self._in(whole), []), self.sites(core)
        src = sorted({q for net, cells in sq.tied if net in self.nets for q in cells})
        if not sites or not src:
            return
        cells = np.array([[q[0], q[-1]] for q in ([sq.node(c) for c in s[3]] for s in sites)])
        near = np.minimum(sq.far(src, 2 * pitch), 2 * pitch)
        while True:
            far = near[cells].max(axis=1)
            k = int(far.argmax())
            if far[k] <= pitch:
                break
            then = np.minimum(near, sq.far(cells[k].tolist(), float(far[k])))
            # (a thin strip is no stretch of ground: a via is for as much of it as for a field)
            mm2 = int(((near > pitch) & (then <= pitch)).sum()) * self.cu.g ** 2
            x, y, net, on = sites[k]
            if mm2 >= LEAST_MM2 and self.via(x, y, net, {'for': '', 'kind': 'loose end', 'was_mm': round(float(far[k]), 1), 'mm2': round(mm2, 1)}):
                near = then
            else:
                near[cells[k]] = 0.0                    # (none stands there, or it is not worth one: the next)


def with_every_field(text, grounds):
    """the board's TEXT with the pours of the nets GROUNDS keeping every field, those too that no pad stands in (island_removal_mode 1)"""
    import re
    from kicad_parser import find_matching_paren
    out, i = [], 0
    for m in re.finditer(r'\n[\t ]*\(zone\b', text):
        start = text.index('(', m.start())
        head = text[start:find_matching_paren(text, start)].split('(filled_polygon', 1)[0]
        net = re.search(r'\(net(?:_name)? "((?:[^"\\]|\\.)*)"\)', head)
        fill = re.search(r'\(fill\b', head)
        if not net or net[1] not in grounds or '(keepout' in head or not fill or start < i:
            continue
        a, b = start + fill.start(), find_matching_paren(text, start + fill.start())
        block = re.sub(r'\s*\(island_(?:removal_mode|area_min) [\d.]+\)', '', text[a:b])
        out += [text[i:a], block[:-1].rstrip() + ' (island_removal_mode 1))']
        i = b
    return ''.join(out) + text[i:]


def squares(cu, rim_mm):
    """[(the cells of one square with RIM_MM of its surroundings, those of its middle)], (i0, i1, j0, j1) each, of the whole board"""
    side, rim = max(1, int(SQUARE_MM / cu.g)), int(rim_mm / cu.g)
    # (a board not much larger than one square is one)
    parts = lambda n: [(n * k // m, n * (k + 1) // m) for m in [1 if n <= side + 2 * rim else max(1, round(n / side))] for k in range(m)]      # noqa: E731
    nx, ny = cu.coarse
    return [((max(0, i0 - rim), min(nx, i1 + rim), max(0, j0 - rim), min(ny, j1 + rim)), (i0, i1, j0, j1)) for i0, i1 in parts(nx) for j0, j1 in parts(ny)]


def fastest(pcb):
    """the highest frequency (MHz) the board's record has of a fast line: said, or by its rise time (0.35 / ns); None without any"""
    from circuit_record import on_record
    said = [float(r['mhz']) if r.get('mhz') else 350.0 / float(r['rise_ns']) for r in on_record(pcb, 'fast_line') or () if r.get('mhz') or r.get('rise_ns')]
    return max(said, default=None)


def of_board(pcb, board, size, drill, text=None, places=None, progress_callback=None):
    """(the `Ground` of the finished board PCB of the file BOARD, ''), or (None, why nothing can be tied there). TEXT: the board as it stands, where that is not the file's; PLACES: where
    a via of SIZE and DRILL may stand on it, where the caller has that"""
    from kicad_parser import pour_zones
    from kicad_exact_fill import refill_islands_ex
    from list_nets import board_grounds
    grounds, on = board_grounds(pcb), collections.defaultdict(set)
    for z in pour_zones(pcb.zones):
        if z.net_id and len(z.polygon) > 2:
            on[z.net_name].add(z.layer)
    if not any(len(on.get(n, ())) > 1 for n in grounds) or not pcb.board_info.board_bounds:
        return None, 'no ground is poured on two layers'
    if progress_callback:
        progress_callback(0, 0, 'Ties between the grounds of the layers...')
    if text is None:
        with open(board, encoding='utf-8') as f:
            text = f.read()
    with tempfile.TemporaryDirectory(prefix='ground_ties_') as td:
        every = os.path.join(td, os.path.basename(board))
        with open(every, 'w', encoding='utf-8', newline='') as f:
            f.write(with_every_field(text, grounds))
        fills, state = refill_islands_ex(every, project_from=board)
    if not fills:
        return None, f'no KiCad to fill the board with: {state.why()}'
    pcb.exact_fill_provider = lambda: fills                 # (what the check of the other nets' pours reads: the same fill, not one more by KiCad)
    ids = {n.name: i for i, n in pcb.nets.items() if n.name}
    return Ground(pcb, Copper(pcb, fills, grounds), places or ViaPlaces.of_board(pcb, board, size, drill), {ids[n] for n in grounds if n in ids}), ''


@a_run
def ties(pcb, board, size, drill, pitch=None, progress_callback=None):
    """([Via], what is said of them as the module's JSON_SUMMARY has it) for the finished board PCB of the file BOARD. PITCH: `all_ties`"""
    ground, why = of_board(pcb, board, size, drill, progress_callback=progress_callback)
    if ground is None:
        return [], {**NONE, 'left': why}
    ground.fields()
    return all_ties(ground, pitch)


#: what is said where no tie is laid
NONE = {'ties': [], 'breaks': 0, 'long': [0, 0], 'mean_mm': [0.0, 0.0], 'left': ''}


def all_ties(ground, pitch=None):
    """(the vias of GROUND, what is said of them) once it has those too that a return current is better off with and those at loose ends, beside the ones that hold its fields. PITCH: the
    most mm from any place of the ground to a tie; without it by the highest frequency on record of a fast line, or RD.STITCH_PITCH"""
    from list_nets import net_roles
    pcb, cu, said = ground.pcb, ground.cu, dict(NONE)
    if pitch is None:
        by = fastest(pcb)
        pitch = pitch_at(pcb, by)[0] if by else RD.STITCH_PITCH
        if by:
            said['pitch'] = f"no ground farther than {pitch:.1f} mm from a tie: a twentieth of the wave at {by:g} MHz, the highest on record of a fast line"
    roles = {n: r[0] for n, r in net_roles(pcb).items()}
    signals = {i for i, n in pcb.nets.items() if n.name and roles.get(n.name) not in ('ground', 'supply') and i not in cu.poured}

    def by_square():
        """[(the cells of a square with its surroundings, the breaks in it)], with the copper as it is now"""
        its = [((int((b.at[0] - cu.x0) / cu.g), int((b.at[1] - cu.y0) / cu.g)), b) for b in breaks(pcb, cu, signals)]
        ground.back = False
        return [(whole, here) for whole, core in squares(cu, FAR_MM / 2) for here in [[b for (i, j), b in its if core[0] <= i < core[1] and core[2] <= j < core[3]]] if here]
    parts = first = by_square()
    for whole, its in ticking(parts):
        ground.returns(whole, its)
    for whole, core in ticking(squares(cu, pitch)) if pitch else ():
        ground.ends(whole, core, pitch)
    laid = -1
    while laid < len(ground.vias):
        laid = len(ground.vias)
        # (a tie may have gone through a field that was too small for one of its own: it is ground again, and may be the nearest to a signal)
        parts = by_square() if ground.back else parts
        for whole, its in parts:
            ground.returns(whole, its)
    was, now = [b.was for _whole, its in first for b in its], [b.now for _whole, its in parts for b in its]
    said.update(ties=ground.told, breaks=len(was), long=[sum(w > TIE_MM for w in v) for v in (was, now)], mean_mm=[round(sum(v) / max(1, len(v)), 2) for v in (was, now)])
    return ground.vias, said


def in_words(said):
    """what was SAID of the ties, in one line"""
    told, kinds = said['ties'], collections.Counter(t['kind'] for t in said['ties'])
    words = [f"{kinds['field']} keep {sum(t['mm2'] for t in told if t['kind'] == 'field'):.0f} mm2 that the fill would drop"] * bool(kinds['field'])
    words += [f"{kinds[k]} {w}" for k, w in (('turn', 'where a signal changes its layer'), ('gap', 'where one crosses a cut in the ground'), ('loose end', 'at loose ends')) if kinds[k]]
    return (f"{len(told)} via(s) tie the ground of the layers: {', '.join(words)}" if told else 'no via, ' + (said['left'] or 'none is worth its place')) + (
        f"; {said['pitch']}" if said.get('pitch') else '')


def with_vias(text, pcb, vias):
    """the board's TEXT with the VIAS in it"""
    from kicad_parser import detect_kicad_version, pcb_uses_name_nets
    from kicad_writer import generate_via_sexpr, via_net_name
    if not vias:
        return text
    names, version = {i: n.name for i, n in pcb.nets.items()} if pcb_uses_name_nets(pcb) else None, detect_kicad_version(text)
    add = ''.join('\n' + generate_via_sexpr(v.x, v.y, v.size, v.drill, v.layers, v.net_id, free=True, net_name=via_net_name(v.net_id, names),
                                            via_type=None, file_version=version) for v in vias)
    end = text.rstrip().rindex(')')
    return text[:end].rstrip() + add + '\n' + text[end:]


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from copy_board import copy_siblings
    from kicad_parser import parse_kicad_pcb
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--via-size', type=float, required=True, help='the ties\' size in mm')
    p.add_argument('--via-drill', type=float, required=True, help='their drill in mm')
    p.add_argument('--pitch', type=float, help=f'no stretch of the ground farther than this from a tie, in mm (default: {RD.STITCH_PITCH:g}, or a twentieth of the wave of the highest frequency on record of a fast line; 0: only where a signal gains)')
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    vias, said = ties(pcb, args.input, args.via_size, args.via_drill, args.pitch, progress_callback=line_callback())
    with open(args.input, encoding='utf-8') as f:
        text = with_vias(f.read(), pcb, vias)
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    said['said'] = in_words(said)
    print(f"Ground: {said['said']}", flush=True)
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
