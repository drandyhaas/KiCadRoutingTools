"""A finished board's pours joined up: a strip of ground for each piece of a pour that hangs by too little.

    python3 py_router/pour_strips.py IN.kicad_pcb OUT.kicad_pcb [--track MM]

The pours of a board are drawn before its tracks, and the tracks cut them up: a rail's pour ends in pieces, a small one
hanging on the rest of the net by a signal-width track or by nothing. Which pieces there are is known once the copper
is: so this step runs last, moves no copper, and gives such a piece the ground it needs.

THE RULE. Ground on a layer is worth something to a net where it JOINS: a piece to the rest of its net, a pad to its
net. Where it joins nothing it lies idle and any net may have it. So:
- a net's PIECES are what its fills, vias and pads make one without a track; a piece's LOADS are the pads on it and the
  ones its tracks lead to from it alone;
- a piece is served where what holds it is as wide as its loads ask: a track's width a load, the narrowest track the
  board draws (--track names another);
- one that is not gets a strip of its net's pour, over the pours that are there, from one of its vias or pads to one of
  the rest's, on the layer where that way has the least RESISTANCE, its length over its width counted along it, through
  whatever ground the tracks, vias, pads and edges of the finished board leave. It asks for a width of a track a load
  and takes what the necks on its way leave;
- it takes no ground another net NEEDS: where two things of that net (vias, pads) that its pours held together would
  come apart, that net's ground on that layer is closed to it, over its whole width, and the way is looked for again.
A layer whose pours are ground alone is a solid plane and is left as it is, unless --open-layers names it (a chain that
poured ground as the background of its signal layers knows which those are).

The strips are zones of their own above every other in priority; KiCad's filler cuts them round the copper and the other
pours round them.
"""
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

import plane_fill_model as PFM
from kicad_parser import Zone

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: The raster the ways are looked for on (mm): the fill models' finest cell is of its size, the narrowest neck a fill
#: runs through twice it.
CELL_MM = 0.05

#: How far round a piece its way is first looked for (mm); twice as far each time it might lie further out
WINDOW_MM = 4.0


class Net:
    """One poured net: its things (vias and pads), what each covers, and the runs of its tracks."""

    def __init__(self, net_id, name, zones):
        self.id, self.name = net_id, name
        self.clearance = max(z.clearance if z.clearance is not None else PFM.defaults.PLANE_ZONE_CLEARANCE for z in zones)
        self.min_thickness = max(z.min_thickness if z.min_thickness is not None else PFM.defaults.PLANE_MIN_THICKNESS
                                 for z in zones)
        self.connection = zones[0].pad_connection
        # (key, shape, the poured layers it is on, all its layers): shape (x, y, half x, half y, round)
        self.things = []
        self.widths = []


def _seams(parts):
    """The points of PARTS (a pour's fill components on the raster, 0 none) on one side of where two components meet:
    KiCad's fill does not run through there -- a neck under its minimum width --, so nothing is joined there."""
    out = np.zeros(parts.shape, bool)
    nx, ny = parts.shape
    for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
        a = (slice(0, nx - di), slice(max(0, -dj), ny - max(0, dj)))
        b = (slice(di, nx), slice(max(0, dj), ny - max(0, -dj)))
        p, q = parts[a], parts[b]
        meet = (p > 0) & (q > 0) & (p != q)
        out[a] |= meet & (p > q)
        out[b] |= meet & (q > p)
    return out


class Board:
    """The board's pours on one raster: `own`, which net's fill covers a point of a layer, and who stands where."""

    def __init__(self, pcb, open_layers=()):
        from geometry_utils import via_on_layer
        from kicad_parser import pad_is_plated_through
        from list_nets import power_name_kind
        self.pcb = pcb
        copper = pcb.board_info.copper_layers
        x0, y0, x1, y1 = pcb.board_info.board_bounds
        self.box = (x0, y0, x1, y1)
        self.shape = (int((x1 - x0) / CELL_MM) + 1, int((y1 - y0) / CELL_MM) + 1)
        self.X = x0 + (np.arange(self.shape[0]) + 0.5) * CELL_MM
        self.Y = y0 + (np.arange(self.shape[1]) + 0.5) * CELL_MM
        zones = [z for z in pcb.zones if self.pours(z)]
        self.layers = [l for l in pcb.board_info.copper_layers if any(z.layer == l for z in zones)]
        self.top = max((z.priority or 0 for z in zones), default=0)
        self.nets = {}
        for n in sorted({z.net_id for z in zones}):
            self.nets[n] = Net(n, pcb.nets[n].name, [z for z in zones if z.net_id == n])
        self.own = {l: np.zeros(self.shape, np.int32) for l in self.layers}
        self.on = {l: {z.net_id for z in zones if z.layer == l} for l in self.layers}
        for z in sorted(zones, key=lambda z: z.priority or 0):
            self.stamp(self.own[z.layer], pcb, z)
        self.solid = {l for l in self.layers if l not in open_layers
                      and all(power_name_kind(self.nets[n].name) == 'gnd' for n in self.on[l])}
        for v in pcb.vias:
            if v.net_id in self.nets and not getattr(v, 'sense', ''):
                self.nets[v.net_id].things.append(
                    (('v', round(v.x, 3), round(v.y, 3)), (v.x, v.y, v.size / 2, v.size / 2, True),
                     [l for l in self.layers if via_on_layer(v, l)], {l for l in copper if via_on_layer(v, l)}))
        for n, net in self.nets.items():
            for p in pcb.pads_by_net.get(n, ()):
                if getattr(p, 'sense', '') or p.pad_type == 'np_thru_hole':
                    continue

                def on(l, whole=pad_is_plated_through(p) or '*.Cu' in p.layers, its=p.layers):
                    return whole or l in its
                a = math.radians(p.rect_rotation or 0.0)
                hx, hy = p.size_x / 2, p.size_y / 2
                # (a turned pad: the square inside it, so nothing beside it is taken for it)
                if p.rect_rotation:
                    hx = hy = min(hx, hy) / (abs(math.cos(a)) + abs(math.sin(a)))
                net.things.append(
                    (('p', p.component_ref, p.pad_number, round(p.global_x, 3), round(p.global_y, 3)),
                     (p.global_x, p.global_y, hx, hy, p.shape == 'circle'),
                     [l for l in self.layers if on(l)], {l for l in copper if on(l)}))
            net.widths = sorted({round(s.width, 4) for s in pcb.segments if s.net_id == n}, reverse=True)
        self._room, self._runs = {}, {}

    @staticmethod
    def pours(z):
        return bool(z.net_id) and len(z.polygon) > 2 and not z.teardrop and not z.in_footprint

    def stamp(self, own, pcb, z):
        """zone Z's fill as PCB holds it, over what OWN has there"""
        m = PFM.get_zone_model(pcb, z)
        kept = PFM.kept_fill(pcb, z, m)         # (not the islands KiCad's filler deletes)
        if kept is not None:
            parts = self._on_raster(m, np.where(kept, m.labels, 0))
            own[parts > 0] = z.net_id
            own[_seams(parts)] = 0

    def _on_raster(self, m, fill):
        """FILL, an array on fill model M's grid, read at this raster's points"""
        i = np.floor((self.X - m.x0) / m.cell).astype(int)
        j = np.floor((self.Y - m.y0) / m.cell).astype(int)
        a, b = (i >= 0) & (i < m.nx), (j >= 0) & (j < m.ny)
        out = np.zeros(self.shape, fill.dtype)
        out[np.ix_(a, b)] = fill[np.ix_(i[a], j[b])]
        return out

    def cover(self, shape):
        """(i0, i1, j0, j1, mask): the points a thing covers, or None off the raster"""
        x, y, hx, hy, rnd = shape
        x0, y0 = self.box[:2]
        i0, i1 = max(0, int((x - hx - x0) / CELL_MM)), min(self.shape[0], int((x + hx - x0) / CELL_MM) + 1)
        j0, j1 = max(0, int((y - hy - y0) / CELL_MM)), min(self.shape[1], int((y + hy - y0) / CELL_MM) + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        k = ((self.X[i0:i1, None] - x) ** 2 + (self.Y[None, j0:j1] - y) ** 2 <= (hx + CELL_MM / 2) ** 2) if rnd \
            else np.ones((i1 - i0, j1 - j0), bool)
        return i0, i1, j0, j1, k

    def room(self, n, layer):
        """The ground net N could have on LAYER had it all of it: the fill a pour of it alone, over the whole board,
        would keep there."""
        import copy
        if (n, layer) not in self._room:
            net = self.nets[n]
            x0, y0, x1, y1 = self.box
            alone = copy.copy(self.pcb)
            alone.zones = []
            alone.__dict__.pop(PFM._CACHE_ATTR, None)
            m = PFM.ZoneFillModel(alone, Zone(
                net_id=n, net_name=net.name, layer=layer, polygon=[(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
                clearance=net.clearance, min_thickness=net.min_thickness))
            self._room[n, layer] = self._on_raster(m, m.labels > 0) if m.ok else np.zeros(self.shape, bool)
        return self._room[n, layer]

    def groups(self, n, own, last=None):
        """({thing: its group}, {(layer, label): its group}, {layer: labels}): what net N's fills on OWN, its barrels and
        its vias on pads make one, no track counted. LAST: what this said of the board as it is: a layer of OWN that is
        the board's still is not read again"""
        from scipy import ndimage
        from geometry_utils import UnionFind
        uf = UnionFind()
        labels = {l: last[2][l] if last and own[l] is self.own[l] and l in last[2]
                  else ndimage.label(own[l] == n, structure=np.ones((3, 3)))[0] for l in self.layers if n in self.on[l]}
        things = self.nets[n].things
        for key, shape, layers, _all in things:
            uf.find(key)
            c = self.cover(shape)
            if c is None:
                continue
            i0, i1, j0, j1, k = c
            for l in layers:
                if l in labels:
                    for q in np.unique(labels[l][i0:i1, j0:j1][k]).tolist():
                        if q:
                            uf.union(key, (l, q))
        pads = [t for t in things if t[0][0] == 'p']
        for key, (x, y, r, _r, _c), _poured, layers in things:
            if key[0] != 'v':
                continue
            for k2, (px, py, hx, hy, _rnd), _poured2, l2 in pads:
                if abs(px - x) < hx + r and abs(py - y) < hy + r and layers & l2 and \
                        max(abs(px - x) - hx, 0.0) ** 2 + max(abs(py - y) - hy, 0.0) ** 2 < r * r:
                    uf.union(key, k2)
        return ({t[0]: uf.find(t[0]) for t in things},
                {(l, q): uf.find((l, q)) for l, a in labels.items() for q in range(1, int(a.max()) + 1)}, labels)

    def runs(self, n, width=0.0):
        """[[thing]]: the vias and pads each run of net N's tracks of WIDTH and more joins, the pours aside"""
        from check_connected import check_net_connectivity
        from geometry_utils import UnionFind
        if (n, width) not in self._runs:
            segs = [s for s in self.pcb.segments if s.net_id == n and s.width >= width - 1e-6]
            vias = [v for v in self.pcb.vias if v.net_id == n]
            pads = list(self.pcb.pads_by_net.get(n, ()))
            g = check_net_connectivity(n, segs, vias, pads, [], return_graph=True, pcb_data=self.pcb).get('graph') or {}
            uf = UnionFind()
            for a, b in g.get('edges') or ():
                uf.union(a, b)
            out = defaultdict(list)
            for i, r in sorted((g.get('via_index_repr') or {}).items()):
                out[uf.find(r)].append(('v', round(vias[i].x, 3), round(vias[i].y, 3)))
            for i, r in sorted((g.get('pad_index_repr') or {}).items()):
                p = pads[i]
                out[uf.find(r)].append(('p', p.component_ref, p.pad_number, round(p.global_x, 3), round(p.global_y, 3)))
            self._runs[n, width] = [r for r in out.values() if len(r) > 1]
        return self._runs[n, width]


def pieces(board, n, state):
    """[{'group', 'things', 'loads', 'area'}]: the pieces of net N's pours that a via or pad stands on, the largest
    first"""
    of, fills, labels = state
    out = defaultdict(lambda: {'things': set(), 'loads': set(), 'area': 0.0})
    for l, a in labels.items():
        cells = np.bincount(a.ravel())
        for q in range(1, len(cells)):
            out[fills[l, q]]['area'] += float(cells[q]) * CELL_MM ** 2
    poured = set(out)
    for key, g in of.items():
        if g in poured:
            out[g]['things'].add(key)
            if key[0] == 'p':
                out[g]['loads'].add(key)
    for run in board.runs(n):
        at = {of[k] for k in run if k in of} & poured
        if len(at) == 1:
            out[at.pop()]['loads'] |= {k for k in run if k[0] == 'p'}
    rows = [dict(v, group=g) for g, v in out.items() if v['things']]
    return sorted(rows, key=lambda r: (-r['area'], min(r['things'])))


def held(board, n, state, piece, others):
    """The width of the narrowest track on the widest way from PIECE to one of the pieces OTHERS; None: nothing holds
    it"""
    from geometry_utils import UnionFind
    of = state[0]
    for w in board.nets[n].widths:
        uf = UnionFind()
        for run in board.runs(n, w):
            g = [of[k] for k in run if k in of]
            for a in g[1:]:
                uf.union(g[0], a)
        if any(uf.find(o['group']) == uf.find(piece['group']) for o in others):
            return w
    return None


class Way:
    """The least-resistance way on LAYER from the middle of a via or pad of PIECE to the middle of one of the OTHERS (sets
    of things), WIDTH wide where there is room. SHUT: nets whose ground there it keeps clear of, with its whole width.

    Looked for in a window round the piece, twice as far each time: a way that leaves the window has cost at its rim
    already what the cheapest cell of the rim does. `least`: no way costs less, inf where there is none; `found`: (its
    resistance, [((x, y), the half width it may have there)], its narrowest), None while it is not known."""

    def __init__(self, board, n, layer, piece, others, shut, width):
        self.ask = (board, n, layer, piece, others, shut, width)
        self.least, self.found, self.box = 0.0, None, None
        self.grow = int(math.ceil(WINDOW_MM / CELL_MM))
        self.ends = []
        for key, shape, layers, _all in board.nets[n].things:
            w = 1 if key in piece else 2 if key in others else 0
            c = board.cover(shape) if w and layer in layers else None
            if c is not None:
                self.ends.append((w, c))
        src = [c for w, c in self.ends if w == 1]
        if not src or len(src) == len(self.ends):
            self.least = math.inf
        else:
            self.box = (min(c[0] for c in src), max(c[1] for c in src), min(c[2] for c in src), max(c[3] for c in src))

    def look(self):
        """One window further"""
        board, n, layer, piece, others, shut, width = self.ask
        (a0, a1, b0, b1), g, (nx, ny) = self.box, self.grow, board.shape
        win = (max(0, a0 - g), min(nx, a1 + g), max(0, b0 - g), min(ny, b1 + g))
        got, rim = _way_in(board, n, layer, self.ends, shut, width, win)
        if win == (0, nx, 0, ny):
            rim = math.inf
        self.grow *= 2
        self.least = min(rim, got[0] if got else math.inf)
        if got and got[0] <= rim:
            self.found = _line(board, n, layer, piece, others, *got)


def _line(board, n, layer, piece, others, dist, path, reach, narrowest):
    """(resistance, [((x, y), half width)], narrowest) of the cells PATH, from the middle of its first thing to that of
    its last"""
    net = board.nets[n]

    def middle(cell, side):
        """the middle of the via or pad of SIDE that CELL lies on, a via first"""
        x, y = board.X[cell[0]], board.Y[cell[1]]
        on = [(key[0] != 'v', math.hypot(x - s[0], y - s[1]), (s[0], s[1])) for key, s, layers, _all in net.things
              if key in side and layer in layers and abs(x - s[0]) <= s[2] + CELL_MM and abs(y - s[1]) <= s[3] + CELL_MM]
        return min(on)[2]
    line = [((float(board.X[i]), float(board.Y[j])), h) for (i, j), h in zip(path, reach)]
    line = [(middle(path[0], piece), line[0][1]), *line, (middle(path[-1], others), line[-1][1])]
    return dist, line, narrowest


def _way_in(board, n, layer, ends, shut, width, win):
    """((the resistance, the cells of the way, the half width it may have at each, its narrowest) or None, the least any
    way costs to the rim of the window) of the way of `Way` inside WIN (i0, i1, j0, j1)"""
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import dijkstra
    net = board.nets[n]
    # (the distances are read this much past the window: further than any the way's width asks about)
    past = int(math.ceil((width / 2 + net.clearance) / CELL_MM)) + 3
    i0, i1 = max(0, win[0] - past), min(board.shape[0], win[1] + past)
    j0, j1 = max(0, win[2] - past), min(board.shape[1], win[3] + past)
    own = board.own[layer][i0:i1, j0:j1]
    free = board.room(n, layer)[i0:i1, j0:j1].copy()
    reach = np.full(free.shape, width / 2)
    if shut:
        reach = np.minimum(reach, CELL_MM * _off(~np.isin(own, sorted(shut))) - net.clearance - CELL_MM)
        free &= reach >= net.min_thickness / 2
    land = np.zeros(free.shape, np.int8)
    for w, (a0, a1, b0, b1, k) in ends:
        p0, p1, q0, q1 = max(a0, i0), min(a1, i1), max(b0, j0), min(b1, j1)
        if p0 < p1 and q0 < q1:
            k = k[p0 - a0:p1 - a0, q0 - b0:q1 - b0]
            land[p0 - i0:p1 - i0, q0 - j0:q1 - j0][k] = w
            free[p0 - i0:p1 - i0, q0 - j0:q1 - j0] |= k
    wide = np.minimum(2 * CELL_MM * _off(free), 2 * np.maximum(reach, CELL_MM / 2))
    cut = (slice(win[0] - i0, win[1] - i0), slice(win[2] - j0, win[3] - j0))
    own, free, reach, land, wide = own[cut], free[cut], reach[cut], land[cut], wide[cut]
    ok = free & (wide >= net.min_thickness - CELL_MM)
    # (its own fill is there already: next to nothing, so that the way still ends)
    cost = np.where(own == n, 1e-4, CELL_MM / np.clip(wide, CELL_MM, width))
    ids = np.full(ok.shape, -1, np.int64)
    ids[ok] = np.arange(int(ok.sum()))
    src, dst = ids[ok & (land == 1)], ids[ok & (land == 2)]
    if not len(src):
        return None, math.inf
    A, B, D = [], [], []
    nx, ny = ok.shape
    for di, dj, f in ((1, 0, 1.0), (0, 1, 1.0), (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2))):
        a = (slice(0, nx - di), slice(max(0, -dj), ny - max(0, dj)))
        b = (slice(di, nx), slice(max(0, dj), ny - max(0, -dj)))
        k = (ids[a] >= 0) & (ids[b] >= 0)
        A.append(ids[a][k])
        B.append(ids[b][k])
        D.append((cost[a][k] + cost[b][k]) / 2 * f)
    size = int(ok.sum())
    graph = csr_matrix((np.concatenate(D + D), (np.concatenate(A + B), np.concatenate(B + A))), shape=(size, size))
    dist, prev, _src = dijkstra(graph, indices=src, min_only=True, return_predecessors=True)
    at = np.full(ok.shape, math.inf)
    at[ok] = dist
    rim = min((float(at[side].min()) for side, open_ in (
        ((0, slice(None)), win[0] > 0), ((-1, slice(None)), win[1] < board.shape[0]),
        ((slice(None), 0), win[2] > 0), ((slice(None), -1), win[3] < board.shape[1])) if open_), default=math.inf)
    end = int(dst[np.argmin(dist[dst])]) if len(dst) else None
    if end is None or not np.isfinite(dist[end]):
        return None, rim
    ii, jj = np.nonzero(ok)
    path = [end]
    while prev[path[-1]] >= 0:
        path.append(int(prev[path[-1]]))
    path = [(int(ii[k]), int(jj[k])) for k in reversed(path)]
    return (float(dist[end]), [(i + win[0], j + win[2]) for i, j in path],
            [float(max(reach[c], net.min_thickness / 2)) for c in path], float(min(wide[c] for c in path))), rim


def _opened(mask, width):
    """The cells of MASK in a part of it at least WIDTH mm wide"""
    r = width / 2 / CELL_MM + 0.5           # (from cell middle to cell middle: half a cell more than to the edge)
    return _off(~(_off(mask) >= r)) < r


def _off(mask):
    """How far each cell of MASK is from the nearest that is not, in cells; without end where every one is"""
    from scipy import ndimage
    return np.full(mask.shape, np.inf) if mask.all() else ndimage.distance_transform_edt(mask)


def outline(path):
    """The polygon [(x, y)] of a strip along PATH ([((x, y), half width)])"""
    from shapely.geometry import LineString, Point
    from shapely.ops import unary_union
    pts = [q for k, q in enumerate(path) if k == 0 or q[0] != path[k - 1][0]]
    parts, k = [Point(pts[0][0]).buffer(pts[0][1])], 0
    while k < len(pts) - 1:             # (runs of one width, each a line of its own)
        e = k + 1
        while e < len(pts) - 1 and pts[e][1] == pts[k][1]:
            e += 1
        r = min(pts[k][1], pts[e][1]) if e == k + 1 else pts[k][1]
        parts.append(LineString([q for q, _r in pts[k:e + 1]]).simplify(CELL_MM / 2).buffer(r))
        k = e
    return list(unary_union(parts).simplify(CELL_MM / 10).exterior.coords)[:-1]


def lay(board, n, layer, polygon, base):
    """(net N's strip POLYGON on LAYER as a zone above every other, the raster of the layer with it, the nets it would
    part): two things of a net that were one in BASE and would no longer be. What the strip and its clearance leave of a
    pour beside it holds only where it is still as wide as a fill may be, and _PINCH_BAND to spare: within that of the
    least width the model and KiCad may read a neck differently, and no strip is worth a net left hanging on one"""
    net = board.nets[n]
    strip = Zone(net_id=n, net_name=net.name, layer=layer, polygon=polygon, clearance=net.clearance,
                 min_thickness=net.min_thickness, pad_connection=net.connection, priority=board.top + 1)
    wide = max(m.min_thickness for m in board.nets.values()) + PFM._PINCH_BAND
    past = int(math.ceil((net.clearance + 2 * wide) / CELL_MM)) + 3
    xs, ys = [x for x, _y in polygon], [y for _x, y in polygon]
    i0, i1 = (max(0, int((min(xs) - board.box[0]) / CELL_MM) - past),
              min(board.shape[0], int((max(xs) - board.box[0]) / CELL_MM) + past))
    j0, j1 = (max(0, int((min(ys) - board.box[1]) / CELL_MM) - past),
              min(board.shape[1], int((max(ys) - board.box[1]) / CELL_MM) + past))
    win = (slice(i0, i1), slice(j0, j1))
    was = board.own[layer][win]
    inside = PFM._rings_inside_rows(board.X[i0:i1], board.Y[j0:j1], [polygon]).T & board.room(n, layer)[win]
    off = CELL_MM * _off(~inside)
    now = was.copy()
    beside = {m for m in np.unique(was[off <= net.clearance + CELL_MM]).tolist() if m} | {n}
    for m in sorted(beside - {n}):
        had = was == m
        left = had & (off >= net.clearance)
        least = board.nets[m].min_thickness + PFM._PINCH_BAND
        # (what is no longer wide enough goes, where it was before or the strip took something beside it; what was narrow
        # before and away from the strip stays as it was read)
        thin = left & ~_opened(left, least) & (_opened(had, least) | (CELL_MM * _off(~(had & ~left)) <= least))
        now[had & (thin | ~left)] = 0
    now[inside] = n
    raster = board.own[layer].copy()
    raster[win] = now
    own, parted = dict(board.own, **{layer: raster}), set()
    for m in sorted(beside - {n}):
        got, after = board.groups(m, own, base[m])[0], defaultdict(set)
        for key, g in base[m][0].items():
            after[g].add(got[key])
        if any(len(q) > 1 for q in after.values()):
            parted.add(m)
    return strip, raster, parted


def join(pcb, track=None, open_layers=(), say=print):
    """[(net id, layer, polygon)], [what was done, a row a piece]: the strips of the finished board PCB (see the module);
    TRACK: the width a load is worth (mm), None: the narrowest track on the board; OPEN_LAYERS: see the module"""
    if track is None:
        track = min((s.width for s in pcb.segments if s.width > 0 and not getattr(s, 'graphic', False)),
                    default=PFM.defaults.TRACK_WIDTH)
    board = Board(pcb, open_layers)
    base = {n: board.groups(n, board.own) for n in board.nets}
    strips, rows = [], []
    behind = {n: sum(len(p['loads']) for p in pieces(board, n, base[n])[1:]) for n in board.nets}
    for n in sorted(board.nets, key=lambda n: (-behind[n], n)):
        asked = set()
        while True:
            P = pieces(board, n, base[n])
            Q = [p for p in P[1:] if p['loads'] and frozenset(p['things']) not in asked]
            if not Q:
                break
            q = max(Q, key=lambda p: (len(p['loads']), p['area']))
            asked.add(frozenset(q['things']))
            rest = [p for p in P if p is not q]
            now, need = held(board, n, base[n], q, rest), len(q['loads']) * track
            if now is not None and now >= need - 1e-6:
                continue
            width = max(need, board.nets[n].min_thickness)
            others = set().union(*(p['things'] for p in rest))
            shut = {l: set() for l in board.layers if l not in board.solid}
            open_ = {l: Way(board, n, l, q['things'], others, (), width) for l in shut}
            row = {'net': board.nets[n].name, 'loads': len(q['loads']), 'area': round(q['area'], 2), 'held_by': now,
                   'needs': round(need, 3), 'strip': None, 'kept_off': []}
            while any(w.least < math.inf for w in open_.values()):
                # (the layer that may still have the least; asked further until it has)
                l = min(open_, key=lambda l: open_[l].least)
                if open_[l].found is None:
                    open_[l].look()
                    continue
                squares, path, neck = open_[l].found
                polygon = outline(path)
                strip, raster, parted = lay(board, n, l, polygon, base)
                if parted - shut[l]:            # (one it keeps clear of loses nothing: not asked again)
                    shut[l] |= parted
                    row['kept_off'].append([l, sorted(board.nets[m].name for m in parted)])
                    open_[l] = Way(board, n, l, q['things'], others, shut[l], width)
                    continue
                touched = {m for m in np.unique(board.own[l][raster != board.own[l]]).tolist() if m} | {n}
                board.on[l].add(n)
                for m in touched:
                    base[m] = board.groups(m, dict(board.own, **{l: raster}), base[m])
                board.own[l] = raster
                board.pcb.zones.append(strip)
                board.top += 1
                strips.append((n, l, polygon, strip.priority))
                mm = sum(math.hypot(a[0] - b[0], a[1] - b[1]) for (a, _r), (b, _s) in zip(path, path[1:]))
                row['strip'] = {'layer': l, 'mm': round(mm, 2), 'width': round(width, 3),
                                'neck': round(neck, 2), 'squares': round(squares, 2)}
                break
            rows.append(row)
            say(f"  {row['net']}: a piece of {row['area']} mm2 with {row['loads']} loads, held by "
                + (f"a track of {now} mm" if now is not None else 'nothing') + ': '
                + (f"a strip on {row['strip']['layer']}, {row['strip']['mm']} mm long, {row['strip']['width']} wide, "
                   f"{row['strip']['neck']} at its narrowest" if row['strip'] else 'no way on any layer'))
    return strips, rows, board


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from kicad_parser import parse_kicad_pcb, pcb_uses_name_nets
    from copy_board import copy_siblings
    from kicad_writer import generate_zone_sexpr
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--track', type=float, default=None,
                   help='the width of track a load is worth, in mm (default: the narrowest track on the board)')
    p.add_argument('--open-layers', nargs='+', default=[], metavar='LAYER',
                   help='layers whose pour of ground alone is the background of tracks, not a solid plane')
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    strips, rows, board = join(pcb, args.track, args.open_layers)
    text = open(args.input, encoding='utf-8').read()
    add = ''.join('\n' + generate_zone_sexpr(
        n, board.nets[n].name, l, poly, clearance=board.nets[n].clearance, min_thickness=board.nets[n].min_thickness,
        direct_connect=board.nets[n].connection == 'solid', use_net_name=pcb_uses_name_nets(pcb), priority=prio)
        for n, l, poly, prio in strips)
    end = text.rstrip().rindex(')')
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text[:end].rstrip() + add + '\n' + text[end:])
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    print('POUR_STRIPS: ' + json.dumps({'strips': len(strips), 'pieces': rows}), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
