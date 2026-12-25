"""Shove escape: close a net whose pad is walled in by its neighbours' tracks.

At a fine-pitch connector a pad can be left without a path although the board
has room for one: a neighbour's track lies a tenth of a millimetre too close,
or straight across the only exit. The rescue ladder adds copper round existing
copper and the rip laps strip whole nets; neither moves one piece of one track.

This module searches the missing connection on a fine raster where the board's
fixed copper (pads, holes, locked tracks, edge, keep-outs) is a wall and other
nets' tracks and vias are only expensive: cheap to graze, dear to cross. The
new copper is then laid down, the pieces of other nets it conflicts with are
cut out, and each cut net is joined again by the same search with everything
laid so far a wall. When a net cannot be joined again, the whole attempt is
undone, that net is made a wall at that spot, and the search runs again.

Everything is a transaction on a copper list (`Board`); nothing is written
here. Distances are exact (`conflicts`), the raster only proposes. Used by
route.py under `--escalation board` only (#2244).
"""

import math
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

EPS = 1e-4                 # mm, slack of every exact comparison (KiCad: 1 nm)
STEP = 0.05                # mm, raster
STEP_FINE = 0.025          # mm, raster of a small window
FINE_WINDOW = 7.0          # mm, largest side of a window searched at STEP_FINE
VIA_COST = 1.5             # mm of track one via is worth
RING_COST = 6.0            # extra cost per mm at full shortfall of a clearance
CORE_COST = 25.0           # extra cost per mm on top of a foreign centreline
CORE_HALF = 0.06           # mm, half width of that centreline strip
VIA_MOVE_COST = 40.0       # extra cost per mm over a foreign via
VIA_HIT_COST = 2.0         # mm per track a new via would push away
CUT_REACH = 1.2            # mm of a cut net removed each side of a conflict
KEEP_PIECE = 3.0           # mm, a cut-off middle piece at least this long stays
MAX_JOINS = 14             # joins in one attempt (the target and its victims)
MAX_TRIES = 8              # attempts for one open connection
MARGIN = 4.0               # mm round the two ends that is searched
MAX_NODES = 3_000_000      # raster nodes of one search


@dataclass
class Rules:
    """The board's own limits, in mm. Every one is asked of the board."""
    clearance: float
    track_min: float
    via_size: float
    via_drill: float
    hole_clearance: float
    hole_to_hole: float
    edge_clearance: float
    track_of: Dict[int, float] = field(default_factory=dict)     # net -> width
    via_of: Dict[int, Tuple[float, float]] = field(default_factory=dict)
    pair: Optional[object] = None      # f(net_a, net_b, layer) -> clearance
    # a net's own minimum where the board's rules give it one
    track_min_of: Dict[int, float] = field(default_factory=dict)
    via_min_of: Dict[int, Tuple[float, float]] = field(default_factory=dict)
    route_layers: Optional[frozenset] = None   # layer indexes, None = all

    def track(self, net):
        """The narrowest track the board lets `net` have."""
        return self.track_min_of.get(net, self.track_min)

    def via(self, net):
        """(diameter, drill) of the smallest via the board lets `net` have."""
        return self.via_min_of.get(net, (self.via_size, self.via_drill))

    def clear(self, a, b, layer):
        if self.pair is None:
            return self.clearance
        return max(self.clearance, self.pair(a, b, layer))


class Seg:
    __slots__ = ('net', 'x1', 'y1', 'x2', 'y2', 'w', 'layer', 'locked', 'orig',
                 'new')

    def __init__(self, net, x1, y1, x2, y2, w, layer, locked=False, orig=None,
                 new=False):
        self.net, self.x1, self.y1, self.x2, self.y2 = net, x1, y1, x2, y2
        self.w, self.layer, self.locked = w, layer, locked
        self.orig, self.new = orig, new

    def length(self):
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)


class Via:
    __slots__ = ('net', 'x', 'y', 'size', 'drill', 'locked', 'orig', 'new')

    def __init__(self, net, x, y, size, drill, locked=False, orig=None,
                 new=False):
        self.net, self.x, self.y, self.size, self.drill = net, x, y, size, drill
        self.locked, self.orig, self.new = locked, orig, new


class PadCu:
    """A pad's copper as polygons grown by a radius, and its hole."""
    __slots__ = ('net', 'polys', 'r', 'layers', 'hole', 'plated', 'clear',
                 'x', 'y', 'ref', 'box', 'slack')


def _pt_seg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    d2 = dx * dx + dy * dy
    t = 0.0 if d2 == 0 else max(0.0, min(1.0, ((px - x1) * dx
                                               + (py - y1) * dy) / d2))
    return math.hypot(px - x1 - t * dx, py - y1 - t * dy)


def _seg_seg(a, b):
    """Distance between the segments a and b, each (x1, y1, x2, y2)."""
    ax, ay, bx, by = a
    cx, cy, dx, dy = b

    def side(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)
    s1, s2 = side(ax, ay, bx, by, cx, cy), side(ax, ay, bx, by, dx, dy)
    s3, s4 = side(cx, cy, dx, dy, ax, ay), side(cx, cy, dx, dy, bx, by)
    if s1 * s2 < 0 and s3 * s4 < 0:
        return 0.0
    return min(_pt_seg(ax, ay, *b), _pt_seg(bx, by, *b),
               _pt_seg(cx, cy, *a), _pt_seg(dx, dy, *a))


def _inside(px, py, poly):
    hit = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > py) != (yj > py) and \
                px < (xj - xi) * (py - yi) / (yj - yi) + xi:
            hit = not hit
        j = i
    return hit


def _seg_polys(s, polys):
    best = float('inf')
    for poly in polys:
        if len(poly) > 2 and _inside(s[0], s[1], poly):
            return 0.0
        for i in range(len(poly)):
            q = poly[(i + 1) % len(poly)]
            best = min(best, _seg_seg(s, (*poly[i], *q)))
            if best == 0.0:
                return 0.0
    return best


class Board:
    """The routed copper as a list that can be cut, added to and rolled back,
    with the fixed items of the board it lies on."""

    def __init__(self, pcb, rules: Rules, pour_islands=None, hold=None):
        """`pour_islands`: {net id: [(layer, polygon), ...]} -- the part of
        each pour net's fill its pads count as connected to. `hold`: net ids
        whose copper must not move."""
        from check_drc import _pad_copper_core
        self.pcb, self.rules = pcb, rules
        self.layers = list(pcb.board_info.copper_layers)
        self.li = {n: i for i, n in enumerate(self.layers)}
        self.pours = pour_islands or {}
        hold = hold or set()
        # An arc track is parsed into chords that share its uuid; the file
        # holds no (segment ...) for them, so they cannot be taken out.
        uses = Counter(s.uuid for s in pcb.segments if getattr(s, 'uuid', ''))
        self.segs = [Seg(s.net_id, s.start_x, s.start_y, s.end_x, s.end_y,
                         s.width, self.li[s.layer],
                         bool(getattr(s, 'locked', False)
                              or getattr(s, 'graphic', False)
                              or uses.get(getattr(s, 'uuid', ''), 0) > 1
                              or s.net_id in hold), s)
                     for s in pcb.segments if s.layer in self.li]
        self.vias = [Via(v.net_id, v.x, v.y, v.size, v.drill,
                         bool(getattr(v, 'locked', False) or v.net_id in hold),
                         v) for v in pcb.vias]
        self.pads = []
        for ref, fp in pcb.footprints.items():
            for p in fp.pads:
                q = PadCu()
                q.net = p.net_id
                q.polys, q.r = _pad_copper_core(p)
                th = bool(p.drill)
                q.plated = p.pad_type != 'np_thru_hole'
                if not q.plated:
                    q.layers = set()
                elif th or any(l.startswith('*') for l in p.layers):
                    q.layers = set(range(len(self.layers)))
                else:
                    q.layers = {self.li[l] for l in p.layers if l in self.li}
                q.hole = None
                if th:
                    dr = p.drill if not isinstance(p.drill, (tuple, list)) \
                        else max(p.drill)
                    q.hole = (getattr(p, 'hole_x', None) or p.global_x,
                              getattr(p, 'hole_y', None) or p.global_y,
                              dr / 2)
                q.clear = getattr(p, 'local_clearance', None) or 0.0
                q.x, q.y, q.ref = p.global_x, p.global_y, \
                    f'{ref}.{p.pad_number}'
                xs = [x for poly in q.polys for x, _ in poly] or [q.x]
                ys = [y for poly in q.polys for _, y in poly] or [q.y]
                q.box = (min(xs) - q.r, min(ys) - q.r,
                         max(xs) + q.r, max(ys) + q.r)
                # A drawn outline comes as a polygon; round ones have their
                # chords inside the true curve, by at most this much.
                n = max((len(poly) for poly in q.polys), default=0)
                q.slack = 0.0 if n < 12 else (1 - math.cos(math.pi / n)) \
                    * max(max(xs) - min(xs), max(ys) - min(ys)) / 2
                if q.layers or q.hole:
                    self.pads.append(q)
        info = pcb.board_info
        rings = list(info.board_outlines or []) or (
            [info.board_outline] if info.board_outline else [])
        if not rings and info.board_bounds:
            a, b, c, d = info.board_bounds
            rings = [[(a, b), (c, b), (c, d), (a, d)]]
        self.outer = rings
        self.cutouts = list(info.board_cutouts or [])
        self.edges = [(*r[i], *r[(i + 1) % len(r)])
                      for r in rings + self.cutouts
                      + list(info.board_edge_contours or [])
                      for i in range(len(r))]
        self.keepouts = [k for k in (info.keepouts or [])
                         if not (k.get('tracks_allowed', True)
                                 and k.get('vias_allowed', True))]

    # -- transactions -----------------------------------------------------
    def snapshot(self):
        return list(self.segs), list(self.vias)

    def restore(self, snap):
        self.segs, self.vias = list(snap[0]), list(snap[1])

    # -- exact checks -----------------------------------------------------
    def conflicts(self, item, movable_only=False):
        """What the new `item` (Seg or Via) is too close to: a list of the
        Seg / Via objects in the way, and None for each fixed thing."""
        R, out = self.rules, []
        is_via = isinstance(item, Via)
        if is_via:
            s, hw = (item.x, item.y, item.x, item.y), item.size / 2
            layers = range(len(self.layers))
        else:
            s, hw = (item.x1, item.y1, item.x2, item.y2), item.w / 2
            layers = (item.layer,)
        x0, x1 = min(s[0], s[2]) - hw, max(s[0], s[2]) + hw
        y0, y1 = min(s[1], s[3]) - hw, max(s[1], s[3]) + hw
        pad = 1.0

        def near(a, b, c, d):
            return not (c < x0 - pad or a > x1 + pad
                        or d < y0 - pad or b > y1 + pad)
        for o in self.segs:
            if o.net == item.net or not (is_via or o.layer == item.layer):
                continue
            if not near(min(o.x1, o.x2), min(o.y1, o.y2),
                        max(o.x1, o.x2), max(o.y1, o.y2)):
                continue
            d = _seg_seg(s, (o.x1, o.y1, o.x2, o.y2)) - o.w / 2
            bad = d < hw + R.clear(item.net, o.net, o.layer) - EPS
            if is_via and d < item.drill / 2 + R.hole_clearance - EPS:
                bad = True
            if bad:
                out.append(o)
        for v in self.vias:
            if v is item or not near(v.x, v.y, v.x, v.y):
                continue
            d = _pt_seg(v.x, v.y, *s)
            bad = False
            if is_via and d - v.drill / 2 - item.drill / 2 \
                    < R.hole_to_hole - EPS:
                bad = True
            if v.net != item.net:
                c = max(R.clear(item.net, v.net, l) for l in layers)
                if d - v.size / 2 - hw < c - EPS \
                        or d - v.drill / 2 - hw < R.hole_clearance - EPS:
                    bad = True
                if is_via and d - v.size / 2 - item.drill / 2 \
                        < R.hole_clearance - EPS:
                    bad = True
            if bad:
                out.append(v)
        if movable_only:
            return out
        for p in self.pads:
            if not near(*p.box):
                continue
            on = [l for l in layers if l in p.layers]
            if p.net != item.net or p.net == 0:
                if on:
                    d = _seg_polys(s, p.polys) - p.r - p.slack
                    c = max(p.clear, max(R.clear(item.net, p.net, l)
                                         for l in on))
                    if d - hw < c - EPS or (is_via and d - item.drill / 2
                                            < R.hole_clearance - EPS):
                        out.append(None)
                if p.hole and _pt_seg(p.hole[0], p.hole[1], *s) - p.hole[2] \
                        - hw < R.hole_clearance - EPS:
                    out.append(None)
            elif is_via and on and not p.hole and \
                    _seg_polys(s, p.polys) - p.r < hw - EPS:
                out.append(None)             # no via in a pad
            if is_via and p.hole and math.hypot(
                    p.hole[0] - item.x, p.hole[1] - item.y) - p.hole[2] \
                    - item.drill / 2 < R.hole_to_hole - EPS:
                out.append(None)
        for e in self.edges:
            if near(min(e[0], e[2]), min(e[1], e[3]),
                    max(e[0], e[2]), max(e[1], e[3])) and \
                    _seg_seg(s, e) - hw < R.edge_clearance - EPS:
                out.append(None)
        for k in self.keepouts:
            if k.get('vias_allowed' if is_via else 'tracks_allowed', True):
                continue
            if not any(self.layers[l] in k['layers'] for l in layers):
                continue
            if _seg_polys(s, [k['polygon']]) - hw < -EPS:
                out.append(None)
        return out

    # -- connectivity of one net -------------------------------------------
    def groups(self, net):
        """The net's items in connected groups: [{'segs', 'vias', 'pads',
        'pour'}]. 'pour' is True for a group on the net's pour."""
        items = ([(0, s) for s in self.segs if s.net == net]
                 + [(1, v) for v in self.vias if v.net == net]
                 + [(2, p) for p in self.pads if p.net == net and p.layers])
        parent = list(range(len(items)))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        boxes = []
        for k, o in items:
            if k == 0:
                h = o.w / 2
                boxes.append((min(o.x1, o.x2) - h, min(o.y1, o.y2) - h,
                              max(o.x1, o.x2) + h, max(o.y1, o.y2) + h))
            elif k == 1:
                h = o.size / 2
                boxes.append((o.x - h, o.y - h, o.x + h, o.y + h))
            else:
                boxes.append(o.box)
        B = np.array(boxes) if boxes else np.zeros((0, 4))
        for i in range(len(items)):
            b = B[i]
            js = np.nonzero((B[i + 1:, 0] <= b[2]) & (B[i + 1:, 2] >= b[0])
                            & (B[i + 1:, 1] <= b[3])
                            & (B[i + 1:, 3] >= b[1]))[0] + i + 1
            for j in js:
                if find(i) != find(j) and _touch(items[i], items[j]):
                    parent[find(i)] = find(j)
        out = {}
        for i, (k, o) in enumerate(items):
            g = out.setdefault(find(i), {'segs': [], 'vias': [], 'pads': [],
                                         'pour': False})
            g[('segs', 'vias', 'pads')[k]].append(o)
        isl = self.pours.get(net) or []
        if isl:
            for g in out.values():
                g['pour'] = self._on_pour(isl, g)
        return list(out.values())

    def _on_pour(self, isl, g):
        for layer, poly in isl:
            xs, ys = poly[:, 0], poly[:, 1]
            bx = (xs.min(), ys.min(), xs.max(), ys.max())
            pts = [(v.x, v.y) for v in g['vias']]
            pts += [(p.x, p.y) for p in g['pads'] if layer in p.layers]
            pts += [q for s in g['segs'] if s.layer == layer
                    for q in ((s.x1, s.y1), (s.x2, s.y2))]
            for x, y in pts:
                if bx[0] <= x <= bx[2] and bx[1] <= y <= bx[3] and \
                        _inside_np(x, y, poly):
                    return True
        return False


def _inside_np(x, y, poly):
    xi, yi = poly[:, 0], poly[:, 1]
    xj, yj = np.roll(xi, 1), np.roll(yi, 1)
    m = (yi > y) != (yj > y)
    if not m.any():
        return False
    return bool(np.count_nonzero(
        x < (xj[m] - xi[m]) * (y - yi[m]) / (yj[m] - yi[m]) + xi[m]) % 2)


def _touch(a, b):
    """Copper overlap: what KiCad's connectivity counts as joined."""
    (ka, a), (kb, b) = a, b
    if ka > kb:
        ka, a, kb, b = kb, b, ka, a
    if ka == 0 and kb == 0:
        if a.layer != b.layer:
            return False
        return _seg_seg((a.x1, a.y1, a.x2, a.y2), (b.x1, b.y1, b.x2, b.y2)) \
            < (a.w + b.w) / 2 - EPS
    if ka == 0 and kb == 1:
        return _pt_seg(b.x, b.y, a.x1, a.y1, a.x2, a.y2) \
            < (a.w + b.size) / 2 - EPS
    if ka == 0:
        return a.layer in b.layers and _seg_polys(
            (a.x1, a.y1, a.x2, a.y2), b.polys) - b.r < a.w / 2 - EPS
    if ka == 1 and kb == 1:
        return math.hypot(a.x - b.x, a.y - b.y) < (a.size + b.size) / 2 - EPS
    if ka == 1:
        return _seg_polys((a.x, a.y, a.x, a.y), b.polys) - b.r \
            < a.size / 2 - EPS
    return bool(a.layers & b.layers) and min(
        _seg_polys((*p[i], *p[(i + 1) % len(p)]), b.polys)
        for p in a.polys for i in range(len(p))) - a.r - b.r < EPS


# ---------------------------------------------------------------------------
# the raster search
# ---------------------------------------------------------------------------
class _Win:
    def __init__(self, box, step, ax, ay):
        self.step = step
        self.x0 = ax + math.floor((box[0] - ax) / step) * step
        self.y0 = ay + math.floor((box[1] - ay) / step) * step
        self.nx = int(math.ceil((box[2] - self.x0) / step)) + 1
        self.ny = int(math.ceil((box[3] - self.y0) / step)) + 1
        self.xs = self.x0 + step * np.arange(self.nx)
        self.ys = self.y0 + step * np.arange(self.ny)

    def slab(self, x0, y0, x1, y1):
        """Index slices of the cells inside the box, or None."""
        s = self.step
        i0 = max(0, int(math.ceil((x0 - self.x0) / s - 1e-9)))
        i1 = min(self.nx, int(math.floor((x1 - self.x0) / s + 1e-9)) + 1)
        j0 = max(0, int(math.ceil((y0 - self.y0) / s - 1e-9)))
        j1 = min(self.ny, int(math.floor((y1 - self.y0) / s + 1e-9)) + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        return slice(j0, j1), slice(i0, i1)

    def dist_seg(self, sl, x1, y1, x2, y2):
        X, Y = self.xs[sl[1]][None, :], self.ys[sl[0]][:, None]
        dx, dy = x2 - x1, y2 - y1
        d2 = dx * dx + dy * dy
        if d2 == 0:
            return np.hypot(X - x1, Y - y1)
        t = np.clip(((X - x1) * dx + (Y - y1) * dy) / d2, 0.0, 1.0)
        return np.hypot(X - x1 - t * dx, Y - y1 - t * dy)

    def inside(self, sl, poly):
        """Even-odd inside test of the slab's cells, by scanline."""
        P = np.asarray(poly, float)
        X, Y = self.xs[sl[1]], self.ys[sl[0]]
        out = np.zeros((len(Y), len(X)), bool)
        x1, y1 = P[:, 0], P[:, 1]
        x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
        for r, y in enumerate(Y):
            m = (y1 > y) != (y2 > y)
            if not m.any():
                continue
            xc = np.sort((x2[m] - x1[m]) * (y - y1[m]) / (y2[m] - y1[m])
                         + x1[m])
            out[r] = np.searchsorted(xc, X, side='right') % 2 == 1
        return out

    def dist_polys(self, sl, polys):
        best = None
        for poly in polys:
            for i in range(len(poly)):
                q = poly[(i + 1) % len(poly)]
                d = self.dist_seg(sl, *poly[i], *q)
                best = d if best is None else np.minimum(best, d)
            if len(poly) > 2:
                best[self.inside(sl, poly)] = 0.0
        return best


def _maps(bd: Board, net, win: _Win, walls):
    """(T, V): the cost factor of a track cell per layer and the cost of a via
    per cell, inf where the board forbids it."""
    R, nl = bd.rules, len(bd.layers)
    hw, vr, dr = R.track(net) / 2, R.via(net)[0] / 2, R.via(net)[1] / 2
    T = np.ones((nl, win.ny, win.nx), np.float32)
    if R.route_layers is not None:       # a layer this run may not route on
        for l in range(nl):
            if l not in R.route_layers:
                T[l] = np.inf
    V = np.full((win.ny, win.nx), VIA_COST, np.float32)
    X0, Y0, X1, Y1 = win.xs[0], win.ys[0], win.xs[-1], win.ys[-1]
    S = 2e-4             # the raster must not be stricter than the exact test

    def walled(o, x, y):
        return any(o.net == n and math.hypot(x - wx, y - wy) < wr
                   for n, wx, wy, wr in walls)

    def seg_walled(o):
        return any(o.net == n and _pt_seg(wx, wy, o.x1, o.y1, o.x2, o.y2) < wr
                   for n, wx, wy, wr in walls)
    for o in bd.segs:
        if o.net == net:
            continue
        ohw = o.w / 2
        c = R.clear(net, o.net, o.layer)
        nt = ohw + c + hw - S
        nv = ohw + max(c + vr, R.hole_clearance + dr) - S
        m = max(nt, nv)
        if max(o.x1, o.x2) + m < X0 or min(o.x1, o.x2) - m > X1 or \
                max(o.y1, o.y2) + m < Y0 or min(o.y1, o.y2) - m > Y1:
            continue
        sl = win.slab(min(o.x1, o.x2) - m, min(o.y1, o.y2) - m,
                      max(o.x1, o.x2) + m, max(o.y1, o.y2) + m)
        if sl is None:
            continue
        d = win.dist_seg(sl, o.x1, o.y1, o.x2, o.y2)
        t, v = T[o.layer][sl], V[sl]
        if o.locked or o.new or seg_walled(o):
            t[d < nt] = np.inf
            v[d < nv] = np.inf
        else:
            near = d < nt
            t[near] += (RING_COST * (nt - d[near]) / nt).astype(np.float32)
            t[d < CORE_HALF] += CORE_COST
            near = d < nv
            v[near] += VIA_HIT_COST
            v[d < ohw + vr] += VIA_HIT_COST
    for o in bd.vias:
        same = o.net == net
        c = max(R.clear(net, o.net, l) for l in range(nl))
        nt = max(o.size / 2 + c, o.drill / 2 + R.hole_clearance) + hw - S
        nv = max(o.size / 2 + c + vr, o.drill / 2 + R.hole_clearance + vr,
                 o.size / 2 + R.hole_clearance + dr) - S
        nh = o.drill / 2 + dr + R.hole_to_hole - S
        m = max(nt, nv, nh)
        sl = win.slab(o.x - m, o.y - m, o.x + m, o.y + m)
        if sl is None:
            continue
        d = win.dist_seg(sl, o.x, o.y, o.x, o.y)
        v = V[sl]
        if same:
            v[d < nh] = np.inf
            continue
        if o.locked or o.new or walled(o, o.x, o.y):
            for l in range(nl):
                T[l][sl][d < nt] = np.inf
            v[d < max(nv, nh)] = np.inf
        else:
            for l in range(nl):
                t = T[l][sl]
                near = d < nt
                t[near] += (RING_COST * (nt - d[near]) / nt).astype(np.float32)
                t[d < o.size / 2] += VIA_MOVE_COST
            v[d < max(nv, nh)] += 2 * VIA_HIT_COST
            v[d < o.size / 2 + vr] += 3 * VIA_HIT_COST
    for p in bd.pads:
        same = p.net == net and p.net != 0
        c = max(p.clear, max((R.clear(net, p.net, l) for l in p.layers),
                             default=0.0))
        m = max(c, R.hole_clearance) + max(vr, hw) + p.slack
        b = p.box
        sl = win.slab(b[0] - m, b[1] - m, b[2] + m, b[3] + m)
        if sl is not None and p.layers:
            d = win.dist_polys(sl, p.polys) - p.r
            v = V[sl]
            if same:
                if not p.hole:
                    v[d < vr - S] = np.inf
            else:
                d = d - p.slack
                for l in p.layers:
                    T[l][sl][d < c + hw - S] = np.inf
                v[d < max(c + vr, R.hole_clearance + dr) - S] = np.inf
        if p.hole:
            hx, hy, hr = p.hole
            m = hr + max(R.hole_clearance + max(vr, hw), R.hole_to_hole + dr)
            sl = win.slab(hx - m, hy - m, hx + m, hy + m)
            if sl is None:
                continue
            d = win.dist_seg(sl, hx, hy, hx, hy) - hr
            V[sl][d < dr + R.hole_to_hole - S] = np.inf
            if not same:
                for l in range(nl):
                    T[l][sl][d < R.hole_clearance + hw - S] = np.inf
                V[sl][d < R.hole_clearance + vr - S] = np.inf
    full = (slice(0, win.ny), slice(0, win.nx))
    if bd.outer:
        ok = np.zeros((win.ny, win.nx), bool)
        for r in bd.outer:
            ok |= win.inside(full, r)
        for r in bd.cutouts:
            ok &= ~win.inside(full, r)
        T[:, ~ok] = np.inf
        V[~ok] = np.inf
    for e in bd.edges:
        m = R.edge_clearance + max(vr, hw)
        sl = win.slab(min(e[0], e[2]) - m, min(e[1], e[3]) - m,
                      max(e[0], e[2]) + m, max(e[1], e[3]) + m)
        if sl is None:
            continue
        d = win.dist_seg(sl, *e)
        for l in range(nl):
            T[l][sl][d < R.edge_clearance + hw - S] = np.inf
        V[sl][d < R.edge_clearance + vr - S] = np.inf
    for k in bd.keepouts:
        P = np.asarray(k['polygon'], float)
        sl = win.slab(P[:, 0].min() - vr, P[:, 1].min() - vr,
                      P[:, 0].max() + vr, P[:, 1].max() + vr)
        if sl is None:
            continue
        d = win.dist_polys(sl, [list(map(tuple, P))])
        on = [l for l in range(nl) if bd.layers[l] in k['layers']]
        if not k.get('tracks_allowed', True):
            for l in on:
                T[l][sl][d < hw] = np.inf
        if on and not k.get('vias_allowed', True):
            V[sl][d < vr] = np.inf
    return T, V


def _copper_cells(bd, win, group, T, layer_ok=None):
    """Mask of the cells that lie in the group's own copper."""
    nl = len(bd.layers)
    M = np.zeros(T.shape, bool)
    for s in group['segs']:
        h = s.w / 2 - 0.005
        sl = win.slab(min(s.x1, s.x2) - h, min(s.y1, s.y2) - h,
                      max(s.x1, s.x2) + h, max(s.y1, s.y2) + h)
        if sl is not None:
            M[s.layer][sl] |= win.dist_seg(sl, s.x1, s.y1, s.x2, s.y2) < h
    for v in group['vias']:
        h = v.size / 2 * 0.6
        sl = win.slab(v.x - h, v.y - h, v.x + h, v.y + h)
        if sl is not None:
            M[:, sl[0], sl[1]] |= win.dist_seg(sl, v.x, v.y, v.x, v.y) < h
    for p in group['pads']:
        sl = win.slab(*p.box)
        if sl is not None:
            d = win.dist_polys(sl, p.polys) - p.r
            for l in p.layers:
                M[l][sl] |= d < -0.005 if p.r else d <= 0.0
    return M & np.isfinite(T)


def _search(bd, net, src, dst, box, walls, pour=False):
    """The cheapest path from group `src` to any of the groups `dst` (or,
    `pour`, to a new via on the net's pour) as [('t', layer, [(x, y), ...]),
    ('v', x, y), ...], or None."""
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import dijkstra
    nl = len(bd.layers)
    side = max(box[2] - box[0], box[3] - box[1])
    step = STEP_FINE if side <= FINE_WINDOW else STEP
    while (box[2] - box[0]) * (box[3] - box[1]) / step ** 2 * (nl + 1) \
            > MAX_NODES:
        step *= 2
    a = src['pads'][0] if src['pads'] else None
    win = _Win(box, step, a.x if a else 0.0, a.y if a else 0.0)
    T, V = _maps(bd, net, win, walls)
    A = _copper_cells(bd, win, src, T)
    Bm = np.zeros(T.shape, bool)
    for g in dst:
        Bm |= _copper_cells(bd, win, g, T)
    Bm &= ~A
    land = np.zeros((win.ny, win.nx), bool)
    if pour:
        for layer, poly in bd.pours.get(net) or ():
            sl = win.slab(poly[:, 0].min(), poly[:, 1].min(),
                          poly[:, 0].max(), poly[:, 1].max())
            if sl is not None:
                land[sl] |= win.inside(sl, poly)
        land &= np.isfinite(V)
    if not A.any() or not (Bm.any() or land.any()):
        return None
    n = win.ny * win.nx
    idx = np.arange(n, dtype=np.int32).reshape(win.ny, win.nx)
    rows, cols, vals = [], [], []

    def link(u, v, w):
        ok = np.isfinite(w)
        rows.append(u[ok].astype(np.int32))
        cols.append(v[ok].astype(np.int32))
        vals.append(w[ok].astype(np.float32))
    r2 = math.sqrt(2.0)
    for l in range(nl):
        t = T[l]
        o = l * n
        link(idx[:, :-1] + o, idx[:, 1:] + o,
             (t[:, :-1] + t[:, 1:]) * (step / 2))
        link(idx[:-1] + o, idx[1:] + o, (t[:-1] + t[1:]) * (step / 2))
        link(idx[:-1, :-1] + o, idx[1:, 1:] + o,
             (t[:-1, :-1] + t[1:, 1:]) * (step * r2 / 2) + 1e-5)
        link(idx[:-1, 1:] + o, idx[1:, :-1] + o,
             (t[:-1, 1:] + t[1:, :-1]) * (step * r2 / 2) + 1e-5)
        w = np.where(np.isfinite(t), V / 2, np.inf)
        link(idx + o, idx + nl * n, w)
    S, D = (nl + 1) * n, (nl + 1) * n + 1
    for m, node in ((A, S), (Bm, D)):
        f = np.nonzero(m.ravel())[0]
        rows.append(np.full(len(f), node, np.int32))
        cols.append(f.astype(np.int32))
        vals.append(np.full(len(f), 1e-4, np.float32))
    f = np.nonzero(land.ravel())[0]
    rows.append(np.full(len(f), D, np.int32))
    cols.append((f + nl * n).astype(np.int32))
    vals.append(V.ravel()[f] / 2 + 1e-4)
    G = csr_matrix((np.concatenate(vals), (np.concatenate(rows),
                                           np.concatenate(cols))),
                   shape=(D + 1, D + 1))
    dist, pred = dijkstra(G, directed=False, indices=S,
                          return_predecessors=True)
    if not np.isfinite(dist[D]):
        return None
    nodes, k = [], int(pred[D])
    while k != S and k >= 0:
        nodes.append(k)
        k = int(pred[k])
    nodes.reverse()
    out, run, layer = [], [], None
    for k in nodes:
        l, rest = divmod(k, n)
        x, y = win.xs[rest % win.nx], win.ys[rest // win.nx]
        if l == nl:
            if len(run) > 1:
                out.append(('t', layer, _corners(run)))
            out.append(('v', float(x), float(y)))
            run, layer = [], None
        elif l != layer:
            if len(run) > 1:
                out.append(('t', layer, _corners(run)))
            run, layer = [(float(x), float(y))], l
        else:
            run.append((float(x), float(y)))
    if len(run) > 1:
        out.append(('t', layer, _corners(run)))
    return out


def _corners(pts):
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = out[-1], pts[i], pts[i + 1]
        if abs((b[0] - a[0]) * (c[1] - b[1])
               - (b[1] - a[1]) * (c[0] - b[0])) > 1e-9:
            out.append(b)
    out.append(pts[-1])
    return out


# ---------------------------------------------------------------------------
# laying, cutting, joining again
# ---------------------------------------------------------------------------
def _box_of(groups):
    xs, ys = [], []
    for g in groups:
        for s in g['segs']:
            xs += [s.x1, s.x2]
            ys += [s.y1, s.y2]
        for o in g['vias'] + g['pads']:
            xs.append(o.x)
            ys.append(o.y)
    return min(xs), min(ys), max(xs), max(ys)


def _points(g):
    pts = [(o.x, o.y) for o in g['vias'] + g['pads']]
    for s in g['segs']:
        pts += [(s.x1, s.y1), (s.x2, s.y2)]
    return pts


def _gap_box(a, others, margin):
    """The window round the closest approach of `a` to the other groups and
    round all of `a`'s open neighbourhood."""
    A = np.array(_points(a))
    best = None
    for g in others:
        B = np.array(_points(g))
        d = np.hypot(A[:, None, 0] - B[None, :, 0],
                     A[:, None, 1] - B[None, :, 1])
        k = np.unravel_index(np.argmin(d), d.shape)
        if best is None or d[k] < best[0]:
            best = (d[k], A[k[0]], B[k[1]])
    _d, p, q = best
    return (min(p[0], q[0]) - margin, min(p[1], q[1]) - margin,
            max(p[0], q[0]) + margin, max(p[1], q[1]) + margin)


def _lay(bd, net, path):
    """Add the path to the board as frozen copper; the new items."""
    R, new = bd.rules, []
    for op in path:
        if op[0] == 'v':
            new.append(Via(net, op[1], op[2], *R.via(net), new=True))
        else:
            for a, b in zip(op[2], op[2][1:]):
                new.append(Seg(net, *a, *b, R.track(net), op[1], new=True))
    bd.segs += [o for o in new if isinstance(o, Seg)]
    bd.vias += [o for o in new if isinstance(o, Via)]
    return new


def _tie(bd, net, path, groups):
    """A path may end anywhere in the copper of the group it meets. Where that
    is a track or a via, run the end on to its centre line, and in a pad to the
    pad's centre: copper that only overlaps is a joint the connectivity checks
    do not count."""
    new = []
    w = bd.rules.track(net)
    for op, k in ((path[0], 0), (path[-1], -1)):
        lay = None if op[0] == 'v' else op[1]
        x, y = op[1:3] if op[0] == 'v' else op[2][k]
        best = None
        for g in groups:
            pad = next((p for p in g['pads'] if lay in p.layers
                        and _in_pad(p, x, y, w / 2)), None)
            if pad is not None:
                # To the pad's centre: a lookup that takes one piece of
                # copper per pad misses a second track ending at its edge.
                best = (math.hypot(x - pad.x, y - pad.y), pad.x, pad.y, lay) \
                    if _in_pad(pad, pad.x, pad.y) else None
                break
            for v in g['vias']:
                d = math.hypot(x - v.x, y - v.y)
                if d < v.size / 2 and (best is None or d < best[0]):
                    best = (d, v.x, v.y, lay)
            for s in g['segs']:
                if lay is not None and s.layer != lay:
                    continue
                d = _pt_seg(x, y, s.x1, s.y1, s.x2, s.y2)
                if d < s.w / 2 and (best is None or d < best[0]):
                    best = (d, *_foot(x, y, s), s.layer)
        if best and best[0] > 1e-4 and best[3] is not None:
            t = Seg(net, x, y, best[1], best[2], w, best[3], new=True)
            if not bd.conflicts(t):
                new.append(t)
    bd.segs += new
    return new


def _in_pad(p, x, y, reach=0.0):
    """Whether (x, y) is in the pad's copper, or within `reach` of it."""
    if any(len(q) > 2 and _inside_np(x, y, np.asarray(q, float))
           for q in p.polys):
        return True
    return any(_pt_seg(x, y, *q[i], *q[(i + 1) % len(q)]) < p.r + reach
               for q in p.polys for i in range(len(q)))


def _foot(x, y, s):
    """The point of the centre line of `s` nearest (x, y)."""
    dx, dy = s.x2 - s.x1, s.y2 - s.y1
    d2 = dx * dx + dy * dy
    t = 0.0 if d2 == 0 else max(0.0, min(1.0, (
        (x - s.x1) * dx + (y - s.y1) * dy) / d2))
    return s.x1 + t * dx, s.y1 + t * dy


def _cut(bd, item, hits):
    """Take out of the board the parts of `hits` within CUT_REACH of `item`;
    the nets that lost copper. A track keeps what lies further away."""
    nets = set()
    if isinstance(item, Via):
        s = (item.x, item.y, item.x, item.y)
    else:
        s = (item.x1, item.y1, item.x2, item.y2)
    for o in hits:
        nets.add(o.net)
        if isinstance(o, Via):
            bd.vias.remove(o)
            continue
        # The parts of the track further than CUT_REACH from the item stay.
        L = o.length()
        n = max(1, int(L / 0.05))
        far = [_pt_seg(o.x1 + (o.x2 - o.x1) * i / n,
                       o.y1 + (o.y2 - o.y1) * i / n, *s) > CUT_REACH
               for i in range(n + 1)]
        bd.segs.remove(o)
        i = 0
        while i <= n:
            if not far[i]:
                i += 1
                continue
            j = i
            while j < n and far[j + 1]:
                j += 1
            if (j - i) * L / n > 0.1:
                p = [o.x1 + (o.x2 - o.x1) * i / n,
                     o.y1 + (o.y2 - o.y1) * i / n]
                q = [o.x1 + (o.x2 - o.x1) * j / n,
                     o.y1 + (o.y2 - o.y1) * j / n]
                bd.segs.append(Seg(o.net, *p, *q, o.w, o.layer, o.locked,
                                   None))
            i = j + 1
    return nets


def _useful(g):
    """A group worth joining: it holds a pad, or enough track to keep."""
    return bool(g['pads']) or sum(s.length() for s in g['segs']) >= KEEP_PIECE


def _join(bd, net, walls, before=None, pads=None, log=None):
    """Join the net's groups. `pads`: the pads of the open connection to
    close (a target); None = every group that `before` (a map pad id -> group
    number) held together. New items, or None when a join has no path."""
    laid = []
    for _ in range(6):
        gs = bd.groups(net)
        live = [g for g in gs if _useful(g) or g['pour']]
        for g in gs:                 # copper that leads nowhere any more
            if not any(g is h for h in live) and before is not None and \
                    not any(o.locked for o in g['segs'] + g['vias']):
                for s in g['segs']:
                    bd.segs.remove(s)
                for v in g['vias']:
                    bd.vias.remove(v)
        a = None
        if pads is not None:
            for g in live:
                if any(p in pads for p in g['pads']):
                    rest = [h for h in live if h is not g]
                    if g['pour'] or not rest:
                        continue
                    a = g
                    break
            if a is not None and bd.pours.get(net):
                rest = [h for h in rest if h['pour']]
        else:
            # Groups that were one before the cut and are not any more.
            fam = defaultdict(list)
            for g in live:
                ks = {before.get(id(p)) for p in g['pads']} - {None}
                if g['pour']:
                    ks.add('pour')
                for k in ks or {'loose'}:
                    fam[k].append(g)
            if bd.pours.get(net):
                loose = [g for g in live if not g['pour'] and any(
                    before.get(id(p)) == 'pour' for p in g['pads'])]
                if loose:
                    a, rest = loose[0], [h for h in live if h['pour']]
            if a is None:
                for k, v in fam.items():
                    v = [g for i, g in enumerate(v)
                         if not any(g is h for h in v[:i])]
                    if len(v) > 1 and k != 'pour':
                        a = min(v, key=lambda g: len(_points(g)))
                        rest = [h for h in live if h is not a]
                        break
                    if k == 'loose' and len(live) > 1:
                        a = v[0]
                        rest = [h for h in live if h is not a]
                        break
        if a is None:
            return laid
        pour = bool(bd.pours.get(net))
        path = None
        for m in (MARGIN / 2, MARGIN) if before is not None else (MARGIN,):
            box = _gap_box(a, rest, m) if rest else _box_of([a])
            if pour:
                ax = [(p.x, p.y) for p in a['pads']] or _points(a)
                box = (min(x for x, _ in ax) - m, min(y for _, y in ax) - m,
                       max(x for x, _ in ax) + m, max(y for _, y in ax) + m)
            path = _search(bd, net, a, rest, box, walls, pour)
            if path:
                break
        if not path:
            return None
        laid += _lay(bd, net, path) + _tie(bd, net, path, [a] + rest)
        if pads is not None and not pour and len(live) <= 2:
            return laid
    return laid


def close(bd: Board, net, pads, name=str, log=print, max_tries=MAX_TRIES):
    """Close the open connection of `net` at `pads` (PadCu objects). True =
    the board list holds the change; False = it is as it was."""
    start = bd.snapshot()
    walls: List[Tuple[int, float, float, float]] = []
    for attempt in range(max_tries):
        moved: List[int] = []
        widths = {}
        queue = [(net, None)]
        joins, fail = 0, None
        cut_at: Dict[int, Tuple[float, float]] = {}
        first: Dict[int, dict] = {}      # what held together before any cut
        while queue and fail is None:
            m, before = queue.pop(0)
            joins += 1
            if joins > MAX_JOINS:
                fail = (m, 'too many nets to move')
                break
            laid = _join(bd, m, walls, before, pads if before is None else None)
            if laid is None:
                fail = (m, 'no path')
                break
            if before is None and not laid:
                fail = (m, 'nothing to join')
                break
            hit_by = defaultdict(list)
            for it in laid:
                for o in bd.conflicts(it):
                    if o is None:
                        fail = (m, 'raster path fails the exact check')
                        break
                    if o.new or o.locked:
                        fail = (m, f'meets fixed copper of {name(o.net)}')
                        break
                    hit_by[o.net].append((it, o))
                if fail:
                    break
            if fail:
                break
            for v, hits in hit_by.items():
                bf = _family(bd, v)
                widths.setdefault(v, max((o.w for _i, o in hits
                                          if isinstance(o, Seg)),
                                         default=bd.rules.track(v)))
                for it, _o in hits:
                    x, y = (it.x, it.y) if isinstance(it, Via) else (
                        (it.x1 + it.x2) / 2, (it.y1 + it.y2) / 2)
                    cut_at.setdefault(v, (x, y))
                    now = [o for o in bd.conflicts(it, True) if o.net == v]
                    _cut(bd, it, now)
                if v not in moved:
                    moved.append(v)
                    first[v] = bf
                for i, (q, b) in enumerate(queue):
                    if q == v:        # cut twice before it was joined again
                        bf = b
                        queue.pop(i)
                        break
                queue.append((v, bf))
        if fail is None:
            for m in [net] + moved:
                _prune(bd, m)
            split = [m for m in moved if not _whole(bd, m, first[m])]
            if split or not _joined(bd, net, pads):
                fail = (split[0] if split else net, 'came apart on clean-up')
        if fail is None:
            _widen(bd, widths)
            bd.moved = list(moved)
            log(f"  Shove escape: {name(net)} closed at "
                f"{', '.join(p.ref for p in pads)}, moving "
                f"{', '.join(name(v) for v in moved) or 'nothing'} "
                f"(attempt {attempt + 1})")
            return True
        bd.restore(start)
        who = fail[0]
        log(f"    shove try {attempt + 1}: {name(who)} {fail[1]}"
            + (f" after cuts of {', '.join(name(v) for v in moved)}"
               if moved else ''))
        if who == net or who not in cut_at:
            break
        walls.append((who, *cut_at[who], 0.4 + 0.2 * attempt))
    log(f"  Shove escape: {name(net)} at {', '.join(p.ref for p in pads)}: "
        f"no way found; board unchanged")
    return False


def _family(bd, net):
    """{id(pad): group} of the net now -- what a join must bring back."""
    out = {}
    for i, g in enumerate(bd.groups(net)):
        for p in g['pads']:
            out[id(p)] = 'pour' if g['pour'] else i
    return out


def _whole(bd, net, before):
    """True when all pads that were one group in `before` still are."""
    now, seen = _family(bd, net), {}
    return all(seen.setdefault(g, now.get(p)) == now.get(p)
               for p, g in before.items()) and all(
        now.get(p) == 'pour' for p, g in before.items() if g == 'pour')


def _joined(bd, net, pads):
    """True when the target pads are on the pour, or on a net that has none,
    not left in a group of their own."""
    gs = [g for g in bd.groups(net) if g['pads']]
    mine = [g for g in gs if any(p in pads for p in g['pads'])]
    if bd.pours.get(net):
        return all(g['pour'] for g in mine)
    return len(gs) == 1


def _prune(bd, net):
    """Take away the loose ends the cuts left on pieces of the net: a track
    end that touches nothing goes back to the last thing it touches."""
    for _ in range(40):
        mine = [s for s in bd.segs if s.net == net]
        vias = [v for v in bd.vias if v.net == net]
        pads = [p for p in bd.pads if p.net == net]
        isl = bd.pours.get(net) or []
        done = True
        for s in mine:
            if s.orig is not None or s.locked:
                continue
            for x, y, ox, oy in ((s.x1, s.y1, s.x2, s.y2),
                                 (s.x2, s.y2, s.x1, s.y1)):
                pt = (x, y, x, y)
                if any(o is not s and o.layer == s.layer and _pt_seg(
                        x, y, o.x1, o.y1, o.x2, o.y2) < (o.w + s.w) / 2 - EPS
                        for o in mine):
                    continue
                if any(math.hypot(v.x - x, v.y - y) < (v.size + s.w) / 2 - EPS
                       for v in vias) or \
                        any(s.layer in p.layers and _seg_polys(pt, p.polys)
                            - p.r < s.w / 2 - EPS for p in pads) or \
                        any(l == s.layer and _inside_np(x, y, poly)
                            for l, poly in isl):
                    continue
                # loose: back to the nearest join along the track
                L = s.length()
                ts = []
                for o in mine:
                    if o is s or o.layer != s.layer:
                        continue
                    for px, py in ((o.x1, o.y1), (o.x2, o.y2)):
                        if L and _pt_seg(px, py, s.x1, s.y1, s.x2, s.y2) \
                                < (s.w + o.w) / 2 - EPS:
                            ts.append(max(0.0, ((px - x) * (ox - x)
                                                + (py - y) * (oy - y)) / L))
                for o in vias:
                    if L and _pt_seg(o.x, o.y, s.x1, s.y1, s.x2, s.y2) \
                            < (o.size + s.w) / 2 - EPS:
                        ts.append(max(0.0, ((o.x - x) * (ox - x)
                                            + (o.y - y) * (oy - y)) / L))
                t = min(ts, default=None)
                if t is not None and t <= 1e-6:
                    continue             # met on the round cap of this end
                bd.segs.remove(s)
                if t is not None and t < L - 1e-6:
                    bd.segs.append(Seg(net, x + (ox - x) * t / L,
                                       y + (oy - y) * t / L, ox, oy, s.w,
                                       s.layer, new=s.new))
                done = False
                break
            if not done:
                break
        if done:
            return


def _widen(bd, widths):
    """Grow each new track towards its net's own width, and each new via
    towards its net's own size, as far as the exact check allows."""
    R = bd.rules
    for s in [s for s in bd.segs if s.new]:
        want = widths.get(s.net) or R.track_of.get(s.net) or R.track(s.net)
        for w in (want, (want + R.track(s.net)) / 2):
            if w <= s.w + 1e-9:
                break
            was, s.w = s.w, round(w, 4)
            if not bd.conflicts(s):
                break
            s.w = was
    for v in [v for v in bd.vias if v.new]:
        big = R.via_of.get(v.net)
        if big and big[0] > v.size:
            was = v.size, v.drill
            v.size, v.drill = big
            if bd.conflicts(v):
                v.size, v.drill = was
    for o in bd.segs + bd.vias:
        o.new = False


def changes(bd: Board):
    """(removed Segments, removed Vias, new Seg, new Via) against the parsed
    board."""
    keep_s = {id(s.orig) for s in bd.segs if s.orig is not None}
    keep_v = {id(v.orig) for v in bd.vias if v.orig is not None}
    return ([s for s in bd.pcb.segments
             if s.layer in bd.li and id(s) not in keep_s],
            [v for v in bd.pcb.vias if id(v) not in keep_v],
            [s for s in bd.segs if s.orig is None],
            [v for v in bd.vias if v.orig is None])
