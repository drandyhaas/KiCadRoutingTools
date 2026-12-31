"""Is a pad reachable at all, or is the router being blamed for geometry?

Across four recorded runs, **9 of 14** claims of the form *"no placement can fix
this"* were later refuted -- 64%. Every single claim that a pad was
unroutable-in-principle turned out to be wrong. They were made from renders, from
a router's failure to find a path, and from arithmetic on the wrong two edges.
None of them was made from a measurement of the actual free space.

This is that measurement. No physics, no heuristics, three classical steps:

  1. **Rasterise foreign copper, one grid per clearance class.** Clearance is
     PAIRWISE -- a KiCad netclass pair, plus `.kicad_dru` rules that scope a
     clearance to a layer, a net class, an item type or a net -- so one grid
     at one clearance is already the wrong model on any board with more than
     a Default class. Given a clearance model (`PairPricing`, #1625), each
     object is stamped at the value its pair with the routed net's track
     gets, through check_drc's own resolver.

  2. **Euclidean distance transform per class**, then

         slack(p) = 2 * min_k( dist_k(p) - clearance_k )

     which is the widest track that legally fits at p. Linear time, exact
     Euclidean metric (not a chamfer approximation).

  3. **Widest path is a Kruskal problem, and Kruskal solves it exactly.** The
     best route from A to B is the one maximising its own minimum slack; add
     cells in descending slack under union-find, and the slack at which A and B
     first join IS the bottleneck. No search order, no grid alignment, no
     heuristic -- so it answers a question a gridded A* cannot:

         bottleneck >= track width  ->  a route EXISTS (the router may still
                                        miss it: that is a router finding)
         bottleneck <  track width  ->  no route exists at ANY grid. A real cage.

The distinction in that last block is the whole point. A router failing is
evidence about the router. This is evidence about the board.

It is exact for the RASTER, and the raster stands up to `RESOLUTION_STEPS`
steps from the continuous answer (#2045). A margin inside that is no evidence
either way, so `pad_reachability` re-measures such a reading at halved steps
until it is decided, and reports INCONCLUSIVE when its budget runs out first.

Validated on the two cases that motivated it: a pad the router failed on at
every grid measured **PASSABLE by +5.5 um** against a hand-derived 6.4 um throat
(the "impossible" claim was false, and the hand arithmetic agreed to within a
micron), and a genuinely enclosed pad measured **CAGED**.

Needs scipy (`distance_transform_edt`, `label`). That is checked once, loudly,
because a silently-degraded reachability answer is worse than none.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from net_queries import pad_on_layer


def _open_room(view) -> float:
    """Clearance-adjusted room assigned to a cell with NO foreign copper of any
    class within reach.

    Derived from the view rather than a constant, and that is not cosmetic: a
    fixed sentinel that happens to exceed the own-copper value makes free space
    sort ABOVE own copper in the Kruskal order, so the whole open board unions
    together before the seed activates and the bottleneck comes back as the
    sentinel itself -- a number that looks like a measurement and is not. Tying
    it to the view keeps the ordering right on a sparse board and keeps the
    value geometrically meaningful (nothing in the view can be roomier than the
    view).
    """
    return max(view[2] - view[0], view[3] - view[1])


def _own_slack(view) -> float:
    """Own-net copper is a GIVEN, not a constraint: the pad and its existing
    tracks are already there and are traversable whatever the local slack says
    (a pad can score negative slack at its own centre under a rule forbidding a
    NEW track there, which says nothing about the copper already present).

    Strictly above every free-space value so own copper is always processed
    first and can never itself be the reported bottleneck.
    """
    return 2.0 * _open_room(view) + 1.0


class ScipyRequired(RuntimeError):
    """Raised when scipy is missing, rather than returning a worse answer."""


def _require_scipy():
    try:
        from scipy import ndimage
    except ImportError as exc:                    # pragma: no cover
        raise ScipyRequired(
            "reachability needs scipy (distance_transform_edt, label). It is "
            "not installed in this interpreter. Install it, or run this from "
            "an interpreter that has it -- do NOT substitute a coarser "
            "distance metric: the answer is used to say a board is "
            "unroutable, and an approximate one is worse than none.") from exc
    return ndimage


# --------------------------------------------------------------------------
# rasterisation
# --------------------------------------------------------------------------

def _centres(gx0, gx1, gy0, gy1, view, step):
    """The centres of the cells gx0 .. gx1 - 1, gy0 .. gy1 - 1: their x as a row, their y as a column"""
    return (view[0] + (np.arange(gx0, gx1) + 0.5) * step)[None], (view[1] + (np.arange(gy0, gy1) + 0.5) * step)[:, None]


def _capsule(occ, x0, y0, x1, y1, r, view, step):
    """Stamp a thick line segment (track, or via as a zero-length one)."""
    vx0, vy0 = view[0], view[1]
    h, w = occ.shape
    gx0 = max(0, int((min(x0, x1) - r - vx0) / step))
    gx1 = min(w, int((max(x0, x1) + r - vx0) / step) + 2)
    gy0 = max(0, int((min(y0, y1) - r - vy0) / step))
    gy1 = min(h, int((max(y0, y1) + r - vy0) / step) + 2)
    if gx0 >= gx1 or gy0 >= gy1:
        return
    px, py = _centres(gx0, gx1, gy0, gy1, view, step)
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        d = np.hypot(px - x0, py - y0)
    else:
        t = np.clip(((px - x0) * dx + (py - y0) * dy) / L2, 0.0, 1.0)
        d = np.hypot(px - (x0 + t * dx), py - (y0 + t * dy))
    occ[gy0:gy1, gx0:gx1] |= (d <= r)


def _rect(occ, cx, cy, sx, sy, view, step, rot_deg=0.0):
    """Stamp a pad rectangle, honouring a residual non-orthogonal tilt."""
    vx0, vy0 = view[0], view[1]
    h, w = occ.shape
    reach = math.hypot(sx, sy) / 2.0
    gx0 = max(0, int((cx - reach - vx0) / step))
    gx1 = min(w, int((cx + reach - vx0) / step) + 2)
    gy0 = max(0, int((cy - reach - vy0) / step))
    gy1 = min(h, int((cy + reach - vy0) / step) + 2)
    if gx0 >= gx1 or gy0 >= gy1:
        return
    px, py = _centres(gx0, gx1, gy0, gy1, view, step)
    px, py = px - cx, py - cy
    if abs(rot_deg) > 1e-9:
        th = math.radians(-rot_deg)
        px, py = (px * math.cos(th) - py * math.sin(th),
                  px * math.sin(th) + py * math.cos(th))
    occ[gy0:gy1, gx0:gx1] |= ((np.abs(px) <= sx / 2) & (np.abs(py) <= sy / 2))


def _region(occ, polygon, holes, view, step):
    """Stamp a polygon MINUS its holes (a rule-area keep-out, #1031), with
    check_connected's even-odd point-in-polygon on the cell centres."""
    from check_connected import cells_in_polygon_mask
    vx0, vy0 = view[0], view[1]
    h, w = occ.shape
    xs_ = [p[0] for p in polygon]
    ys_ = [p[1] for p in polygon]
    gx0 = max(0, int((min(xs_) - vx0) / step))
    gx1 = min(w, int((max(xs_) - vx0) / step) + 2)
    gy0 = max(0, int((min(ys_) - vy0) / step))
    gy1 = min(h, int((max(ys_) - vy0) / step) + 2)
    if gx0 >= gx1 or gy0 >= gy1:
        return
    px, py = _centres(gx0, gx1, gy0, gy1, view, step)
    px, py = px[0], py[:, 0]
    m = cells_in_polygon_mask(px, py, polygon)
    for hole in holes or ():
        if len(hole) >= 3 and m.any():
            m &= ~cells_in_polygon_mask(px, py, hole)
    occ[gy0:gy1, gx0:gx1] |= m


def rule_area_keepouts(pcb, layer):
    """The rule-area keep-outs on `layer` as the router reads them
    (obstacle_map.add_rule_area_keepout_obstacles): tokens expanded, no layer
    list = every layer, footprint-owned ones included (their file position is
    current). [(polygon, holes, tracks_allowed, vias_allowed)] (#1031)."""
    from net_queries import expand_pad_layers
    copper = list(getattr(pcb.board_info, 'copper_layers', None)
                  or ['F.Cu', 'B.Cu'])
    out = []
    for ko in getattr(pcb.board_info, 'keepouts', None) or ():
        poly = ko.get('polygon') or []
        if len(poly) < 3:
            continue
        toks = sorted(str(t) for t in (ko.get('layers') or ()))
        if toks and layer not in expand_pad_layers(toks, copper):
            continue
        out.append((poly, ko.get('holes') or [],
                    bool(ko.get('tracks_allowed', True)),
                    bool(ko.get('vias_allowed', True))))
    return out


def outline_edges(pcb):
    """`[((x0, y0), (x1, y1)), ...]`: every Edge.Cuts edge copper must keep
    away from (#1402) -- the outline's rings, every cutout and slot, and a
    milled inner contour -- in the DRC's own reading (`check_drc.
    board_edge_geometry`). A plain rectangle has no ring in the parser (its
    bounds ARE the outline), so its four sides are returned from the bounds."""
    from check_drc import board_edge_geometry
    rings, _outer, _cut = board_edge_geometry(pcb.board_info)
    edges = []
    for ring in rings:
        pts = list(ring)
        for a, b in zip(pts, pts[1:] + pts[:1]):
            edges.append((tuple(a), tuple(b)))
    if not rings:
        bb = getattr(pcb.board_info, 'board_bounds', None)
        if bb:
            x0, y0, x1, y1 = bb
            c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
            edges.extend(zip(c, c[1:] + c[:1]))
    return edges


class PairPricing:
    """The clearance a TRACK of the routed net must keep from each foreign
    object, as check_drc grades the pair (#1625): `legality.
    PadClearanceModel`, whose `pair` is check_drc's own resolution -- the
    larger of the two net classes, the class/type-scoped `.kicad_dru` rule
    binding the pair (which REPLACES it, raising or relaxing), the layer
    rules standing after it, the rule binding a diff pair's P against its N,
    and a pad override last. Each value is pinned up to `floor` (the fab
    clearance this tool measures at), as the router pins a rule's.

    `sources` records what set a value other than the board-wide base:
    {source: sorted values}, e.g. {"rule 'hs_to_pads'": [0.1]}, so the
    report can name a rule that changed the answer."""

    def __init__(self, model, net_id, floor=None, board_copper=()):
        self.model = model
        self.net = int(net_id or 0)
        self.floor = float(floor or 0.0)
        self.board_copper = tuple(board_copper or ())      # stack order
        self._track = {}
        self.sources: Dict[str, set] = {}

    def _routed(self, layer):
        f = self._track.get(layer)
        if f is None:
            f = self._track[layer] = self.model.item_floor(
                self.net, 'track', frozenset((layer,)))
        return f

    def _price(self, other, layer):
        mine = self._routed(layer)
        v, src = self.model.pair_with_source(mine, other)
        if (not src and v < self.model.base - 1e-9 and mine.rkey is not None
                and other.rkey is not None):
            # a rule RELAXING the pair below the base: `pair_with_source`
            # discloses only a raise (check_drc's `_mark_required`), and the
            # rule that lowered it is the one a reader needs named
            src = self.model._channel_pair(mine, other)[1]
        v = max(float(v), self.floor)
        if src:
            self.sources.setdefault(src, set()).add(round(v, 4))
        return v

    def pad(self, pad, layer):
        return self._price(self.model.pad_floor(pad), layer)

    def via(self, via, layer):
        try:
            from geometry_utils import via_copper_layers
            cu = frozenset(via_copper_layers(via, list(self.board_copper)))
        except Exception:                                       # noqa: BLE001
            cu = frozenset()
        return self._price(self.model.item_floor(
            via.net_id, 'via', cu or frozenset(self.board_copper)), layer)

    def segment(self, seg):
        return self._price(self.model.item_floor(seg.net_id, 'track',
                                                 frozenset((seg.layer,))),
                           seg.layer)


def _near_cells(occ, reach):
    """The squared distance, in cells, from each cell to the nearest one of `occ`: scipy's exact transform where that
    is `reach` cells or fewer, more than reach * reach everywhere else. (Along the columns first, then the least over
    the columns within reach: a third of the exact transform's work at the few cells a via's room is.)"""
    h, w = occ.shape
    row = np.arange(h, dtype=np.int32)[:, None]
    last = np.where(occ, row, np.int32(-reach - 1))
    np.maximum.accumulate(last, axis=0, out=last)
    next_ = np.where(occ, row, np.int32(h + reach))[::-1]
    np.minimum.accumulate(next_, axis=0, out=next_)
    up = np.minimum(np.minimum(row - last, next_[::-1] - row), reach + 1).astype(np.uint16)
    up *= up
    out, t = up.copy(), np.empty_like(up)
    for k in range(1, min(reach, w - 1) + 1):
        for near, far in ((slice(None, -k), slice(k, None)), (slice(k, None), slice(None, -k))):
            np.add(up[:, far], k * k, out=t[:, near])
            np.minimum(out[:, near], t[:, near], out=out[:, near])
    return out


def field_items(pcb):
    """What slack_field draws of `pcb`, its tracks, vias and pads, each kind with the boxes its items stand in: given to
    it (`items`) by a caller that asks about one board layer after layer, it looks at what stands in the view alone.
    Good for as long as nothing of the board moves or is laid."""
    pads = [p for fp in pcb.footprints.values() for p in fp.pads]
    out = []
    for its, ends in ((pcb.segments, lambda s: (s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2.0)),
                      (pcb.vias, lambda v: (v.x, v.y, v.x, v.y, v.size / 2.0)),
                      (pads, lambda p: (p.global_x, p.global_y, p.global_x, p.global_y, math.hypot(p.size_x, p.size_y) / 2.0))):
        x0, y0, x1, y1, r = np.array([ends(o) for o in its], dtype=np.float64).reshape(-1, 5).T
        # (a hole without copper is drawn wherever it is: a pad's box does not hold a hole that stands off it)
        r = np.where([getattr(o, 'pad_type', '') == 'np_thru_hole' for o in its], np.inf, r + 1e-6) if its is pads else r + 1e-6
        out.append((list(its), np.minimum(x0, x1) - r, np.minimum(y0, y1) - r, np.maximum(x0, x1) + r, np.maximum(y0, y1) + r))
    return out


def slack_field(pcb, target_net_id, layer, view, base_clearance,
                net_clearances=None, step=0.01, edge_clearance=None,
                pricing=None, upto=None, items=None):
    """(slack, own, D) for one layer.

    `upto` (mm): the most room the caller asks of a cell. A cell with more
    reads as open, whatever it has: only the cells near copper are measured.

    `pricing` (a `PairPricing` for the routed net, #1625) prices each
    foreign track, via and pad at the clearance the PAIR gets -- the routed
    net's track against that object's type and net, through check_drc's
    resolver, `.kicad_dru` rules included. Without it, `net_clearances` --
    {net_id: clearance_mm}, ONE number per foreign net, whatever the item or
    the routed net -- and `base_clearance` for nets absent from it.

    `edge_clearance` (#1402) is the copper-to-Edge.Cuts floor: when given, the
    outline, every cutout and slot (a mouse-bite row's drilled webs included)
    is an obstacle at that clearance, so a lane the outline closes reads
    closed. NPTH holes are obstacles either way, at the base clearance.
    None keeps the field copper-only, as before.
    """
    ndimage = _require_scipy()
    w = int(math.ceil((view[2] - view[0]) / step))
    h = int(math.ceil((view[3] - view[1]) / step))
    if w <= 0 or h <= 0:
        raise ValueError(f"empty view {view}")
    per_class: Dict[float, np.ndarray] = {}
    own = np.zeros((h, w), dtype=bool)
    nc = dict(net_clearances or {})

    def grid_at(c):
        c = round(float(c), 4)
        if c not in per_class:          # (an empty raster made for every item was a third of a field's time)
            per_class[c] = np.zeros((h, w), dtype=bool)
        return per_class[c]

    def grid_for(net_id):
        return grid_at(nc.get(net_id, base_clearance))

    segs, vias, pads = ([its[i] for i in np.flatnonzero((x0 <= view[2]) & (x1 >= view[0]) & (y0 <= view[3]) & (y1 >= view[1]))]
                        for its, x0, y0, x1, y1 in items) if items is not None else \
        (pcb.segments, pcb.vias, (p for fp in pcb.footprints.values() for p in fp.pads))
    for s in segs:
        if s.layer != layer:
            continue
        g = (own if s.net_id == target_net_id else
             grid_at(pricing.segment(s)) if pricing is not None else
             grid_for(s.net_id))
        _capsule(g, s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2.0,
                 view, step)
    for v in vias:                                # a via blocks every layer
        g = (own if v.net_id == target_net_id else
             grid_at(pricing.via(v, layer)) if pricing is not None else
             grid_for(v.net_id))
        _capsule(g, v.x, v.y, v.x, v.y, v.size / 2.0, view, step)
    for p in pads:
        if getattr(p, 'pad_type', '') == 'np_thru_hole':
            # NPTH has no copper: only its hole matters (#1402: an
            # obstacle at the base clearance, on every layer).
            if (p.drill or 0) > 0:
                from kicad_parser import pad_drill_capsule
                p1, p2, r = pad_drill_capsule(p)
                _capsule(grid_for(None), p1[0], p1[1], p2[0], p2[1], r,
                         view, step)
            continue
        if not pad_on_layer(p, layer):
            continue
        g = (own if p.net_id == target_net_id else
             grid_at(pricing.pad(p, layer)) if pricing is not None else
             grid_for(p.net_id))
        _rect(g, p.global_x, p.global_y, p.size_x, p.size_y, view, step,
              getattr(p, 'rect_rotation', 0.0) or 0.0)
    # #1402: the outline, cutouts and slots, at the copper-to-edge floor. A
    # line drawn at least one cell thick cannot be stepped across.
    if edge_clearance is not None and edge_clearance > 0:
        eg = grid_at(edge_clearance)
        for (ax, ay), (bx, by) in outline_edges(pcb):
            if (max(ax, bx) < view[0] - edge_clearance
                    or min(ax, bx) > view[2] + edge_clearance
                    or max(ay, by) < view[1] - edge_clearance
                    or min(ay, by) > view[3] + edge_clearance):
                continue
            _capsule(eg, ax, ay, bx, by, step, view, step)
    # #1031: a rule area forbidding tracks on this layer is an obstacle at the
    # base clearance, exactly as the router prices it (clearance +
    # track_width/2 from the region), so a pad seated in the band no longer
    # reads PASSABLE.
    for poly, holes, tracks_ok, _vias_ok in rule_area_keepouts(pcb, layer):
        if not tracks_ok:
            _region(grid_for(None), poly, holes, view, step)

    # D(p) = min_k(dist_k(p) - clearance_k): the clearance-adjusted room at p.
    # A track of width t fits iff D >= t/2, so track slack is 2D.
    D = np.full((h, w), np.inf)
    for c, occ in per_class.items():
        if not occ.any():
            continue
        reach = None if upto is None else int(math.ceil((upto + c) / step))
        if reach is None or reach > 40:
            D = np.minimum(D, ndimage.distance_transform_edt(~occ) * step - c)
            continue
        near = _near_cells(occ, reach)
        room = np.sqrt(np.arange(int(near.max()) + 1, dtype=np.float64)) * step - c
        room[reach * reach + 1:] = np.inf
        D = np.minimum(D, room[near])
    D[np.isinf(D)] = _open_room(view)
    D = np.minimum(D, _open_room(view))
    for occ in per_class.values():
        D[occ] = -1.0
    slack = 2.0 * D
    slack[own] = _own_slack(view)
    return slack, own, D


# --------------------------------------------------------------------------
# widest path
# --------------------------------------------------------------------------

def widest_path(slacks, targets, via_ok, seed_xy, seed_layer, view, step,
                return_throat=False):
    """Kruskal widest path over a multi-layer grid; returns mm or None.

    Nodes are (cell, layer). In-layer edges join adjacent ACTIVE cells; a via
    edge joins two layers at one cell and is permitted only where a via of the
    given diameter is legal on BOTH -- a legality that does not depend on the
    threshold, so it composes with Kruskal unchanged.

    Returns the largest t such that a path exists using only cells of slack
    >= t. Exact for the raster: no search order, no grid alignment, no
    heuristic. None means no positive-slack path exists at any width.

    `return_throat=True` returns `(value, (layer, x_mm, y_mm))` instead. The
    cell that CLOSED the path is the throat -- the narrowest point on the widest
    route -- and it was already in hand here (`lay`, `x`, `y` at the moment the
    seed joins the target) and thrown away at the bare `return float(val)`.
    Every consumer that wanted to say WHERE the bottleneck was had to go and
    find it again by eye. `None` throat when there is no path.
    """
    L = len(slacks)
    h, w = slacks[0].shape
    n = h * w
    sx = int((seed_xy[0] - view[0]) / step)
    sy = int((seed_xy[1] - view[1]) / step)
    if not (0 <= sx < w and 0 <= sy < h):
        raise ValueError(f"seed {seed_xy} is outside the view {view}")
    seed = seed_layer * n + sy * w + sx

    flat = np.concatenate([s.reshape(-1) for s in slacks])
    tgt_flat = np.concatenate([t.reshape(-1) for t in targets])
    via_flat = via_ok.reshape(-1)

    order = np.argsort(flat, kind='stable')[::-1]
    TARGET = L * n
    parent = np.arange(L * n + 1, dtype=np.int64)
    active = np.zeros(L * n, dtype=bool)

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    for idx in order:
        idx = int(idx)
        val = float(flat[idx])
        if val < 0.0:                             # never route through copper
            break
        active[idx] = True
        lay, cell = divmod(idx, n)
        if tgt_flat[idx]:
            union(idx, TARGET)
        y, x = divmod(cell, w)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w:
                j = lay * n + ny * w + nx
                if active[j]:
                    union(idx, j)
        if via_flat[cell]:
            for other in range(L):
                if other != lay and active[other * n + cell]:
                    union(idx, other * n + cell)
        if active[seed] and find(seed) == find(TARGET):
            if not return_throat:
                return float(val)
            # `lay`, `y`, `x` are this cell -- the LAST one activated, i.e. the
            # narrowest on the widest path. Cell centre, not corner.
            return float(val), (lay, view[0] + (x + 0.5) * step,
                                view[1] + (y + 0.5) * step)
    return (None, None) if return_throat else None


def _components(slacks, via_ok, thr, ndimage):
    """Global component roots of the cells with slack >= `thr`: 4-connected
    in each layer (`ndimage.label`'s default structure, the same four
    neighbours `widest_path` unions), joined across layers wherever a via is
    legal and both layers are open -- `widest_path`'s two edge kinds.

    Returns `(labs, root)`: per-layer label arrays in one id space (0 =
    closed) and `root[id]`, the component every id belongs to."""
    labs, off = [], 0
    for s in slacks:
        lab, k = ndimage.label(s >= thr)
        labs.append(np.where(lab > 0, lab + off, 0))
        off += k
    parent = np.arange(off + 1, dtype=np.int64)

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for a in range(len(labs)):
        for b in range(a + 1, len(labs)):
            m = via_ok & (labs[a] > 0) & (labs[b] > 0)
            if not m.any():
                continue
            for x, y in np.unique(np.stack([labs[a][m], labs[b][m]], 1),
                                  axis=0):
                rx, ry = find(int(x)), find(int(y))
                if rx != ry:
                    parent[rx] = ry
    root = np.array([find(i) for i in range(off + 1)], dtype=np.int64)
    return labs, root


def widest_path_by_threshold(slacks, targets, via_ok, seed_xy, seed_layer,
                             view, step):
    """`widest_path(..., return_throat=True)`'s value, found by bisection.

    The same answer by another route (#2045): the bottleneck is the largest
    slack value at which the cells at or above it join the seed to a target,
    so a bisection over the field's distinct non-negative values, each probe
    one `ndimage.label` per layer, finds exactly the value Kruskal stops at.
    Kruskal's union-find runs in Python once per cell, which is what bounds
    how fine a raster `pad_reachability` can afford; this runs in C, so the
    refinement of an uncertain reading can halve the step where the
    Kruskal pass could not.

    The throat is a cell AT the bottleneck value, in the joined component,
    beside the seed's side of the cut (the component the seed has one value
    higher) -- the cell Kruskal reports when only one cell holds that value,
    and one of the tied cells when several do."""
    ndimage = _require_scipy()
    h, w = slacks[0].shape
    sx = int((seed_xy[0] - view[0]) / step)
    sy = int((seed_xy[1] - view[1]) / step)
    if not (0 <= sx < w and 0 <= sy < h):
        raise ValueError(f"seed {seed_xy} is outside the view {view}")

    def joined(thr):
        labs, root = _components(slacks, via_ok, thr, ndimage)
        s = labs[seed_layer][sy, sx]
        if not s:
            return False, labs, root
        rs = root[s]
        for lab, t in zip(labs, targets):
            ids = lab[t]
            if ids.size and bool(np.any(root[ids[ids > 0]] == rs)):
                return True, labs, root
        return False, labs, root

    vals = np.unique(np.concatenate([s[s >= 0.0] for s in slacks]))
    if vals.size == 0 or not joined(float(vals[0]))[0]:
        return None, None
    lo, hi = 0, vals.size - 1                  # joined at vals[lo]
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if joined(float(vals[mid]))[0]:
            lo = mid
        else:
            hi = mid - 1
    b = float(vals[lo])
    _ok, labs, root = joined(b)
    rs = root[labs[seed_layer][sy, sx]]
    side = None
    if lo + 1 < vals.size:
        _j, labs_hi, root_hi = joined(float(vals[lo + 1]))
        s_hi = labs_hi[seed_layer][sy, sx]
        if s_hi:
            side = [(lab > 0) & (root_hi[lab] == root_hi[s_hi])
                    for lab in labs_hi]
    throat = None
    for lay, (s, lab) in enumerate(zip(slacks, labs)):
        at_b = (s == b) & (lab > 0) & (root[lab] == rs)
        if side is not None:
            near = ndimage.binary_dilation(side[lay])
            if (at_b & near).any():
                at_b = at_b & near
        idx = np.flatnonzero(at_b)
        if idx.size:
            y, x = divmod(int(idx[0]), w)
            throat = (lay, view[0] + (x + 0.5) * step,
                      view[1] + (y + 0.5) * step)
            break
    return b, throat


#: How far a raster bottleneck can stand from the continuous one, in raster
#: STEPS (#2045). Slack is twice a distance, so it moves up to 2 mm per mm;
#: a cell centre sits up to half a diagonal from the copper it samples
#: (sqrt(2) steps of slack), and the path's first free cell beside its own pad
#: up to a whole step past the pad's edge (2 steps): 2 + sqrt(2) = 3.41.
#: Measured on a net-tie pad between two clearance classes, sweeping the step
#: from 7.5 to 50 um: every reading stood optimistic by 0.6 to 2.7 steps, and
#: at a 46 um step that was +1 um PASSABLE for a pad the 5 um raster put
#: 89 um short.
RESOLUTION_STEPS = 3.5
#: The finest step an uncertain reading is refined to, mm.
REFINE_MIN_STEP_MM = 0.001
#: The most raster cells (every layer counted) a refinement may build. The
#: fields are float64, a few arrays a layer, so this bounds the memory too.
REFINE_CELL_BUDGET = 8_000_000


@dataclass
class Reachability:
    """What the field says about one pad reaching the rest of its net."""
    net: str
    net_id: int
    seed: Tuple[float, float]
    layers: Tuple[str, ...]
    step_mm: float
    track_mm: float
    via_mm: float
    view: Tuple[float, float, float, float]
    bottleneck_mm: Optional[float]        # None = no positive-slack path at all
    target_cells: int
    via_legal_fraction: float
    grid: Tuple[int, int]
    note: str = ''
    open_room_mm: float = 0.0     # the cap free space was clamped to
    # WHERE the bottleneck is: (layer_index, x_mm, y_mm), or None when there is
    # no path. Everything below exists because run 20 measured a throat, printed
    # the number, and then had to hand-assemble the coordinates, the blocking
    # refs and the relief distance into an English paragraph in a ledger string
    # -- three tools' stdout, none of it consumable by anything downstream.
    throat_cell: Optional[Tuple[int, float, float]] = None
    #: The base clearance the field was built at. Needed to convert between the
    #: two SPACES this class reports in -- see `gap_mm`.
    clearance_mm: float = 0.0
    #: Foreign copper nearest the throat, on the throat's OWN layer:
    #: [{ref, pad, kind, net, net_id, clearance, x, y, layer, dist}]. `dist` is
    #: to the object's edge; `clearance` is what converts `bottleneck_mm` into
    #: `gap_mm` for that blocker.
    near: Tuple[dict, ...] = ()
    #: #1625: what priced a foreign object at other than the base clearance,
    #: {source: [values]} -- "rule '<name>'", 'layer rule', 'netclass', 'pad
    #: override' -- when the field was built from a clearance model. Not in
    #: `to_dict` (its key set is pinned); the CLI publishes it.
    pricing_sources: Optional[dict] = None
    #: #2045: the coarser readings this one replaced, coarsest first --
    #: [{step_mm, bottleneck_mm, margin_um}]. Empty when the reading at the
    #: step asked for was already outside its own resolution.
    refined_from: Tuple[dict, ...] = ()

    @property
    def resolution_mm(self) -> float:
        """How far this raster's bottleneck can stand from the continuous one
        (`RESOLUTION_STEPS` steps, track space). A margin inside it is not a
        measurement of which side of the track width the throat is on."""
        return RESOLUTION_STEPS * self.step_mm

    @property
    def inconclusive(self) -> bool:
        """Measured, but the margin is inside the raster's own resolution, so
        neither PASSABLE nor CAGED is a finding (#2045). `pad_reachability`
        refines such a reading at finer steps first; this is what is left
        when the finest step its budget allows still cannot decide."""
        return (self.measured and self.bottleneck_mm is not None
                and not self.wide_open
                and abs(self.bottleneck_mm - self.track_mm)
                <= self.resolution_mm + 1e-12)

    @property
    def verdict(self) -> str:
        """'NO-TARGET' | 'INCONCLUSIVE' | 'CAGED' | 'PASSABLE'. Read this, not
        `caged`, for the finding: `caged` is the raw comparison of the raster
        bottleneck with the track width, and is True or False for an
        INCONCLUSIVE reading too."""
        if not self.measured:
            return 'NO-TARGET'
        if self.inconclusive:
            return 'INCONCLUSIVE'
        return 'CAGED' if self.caged else 'PASSABLE'

    @property
    def wide_open(self) -> bool:
        """The path never came near any foreign copper inside the view.

        Reported as such rather than as a number, because the number would be
        the view's own size -- a property of what was asked, not of the board.
        """
        return (self.bottleneck_mm is not None
                and self.bottleneck_mm >= 2.0 * self.open_room_mm - 1e-9)

    @property
    def caged(self) -> bool:
        return (self.bottleneck_mm is None
                or self.bottleneck_mm < self.track_mm)

    @property
    def measured(self) -> bool:
        """Did this run ask an answerable question at all?

        `target_cells == 0` means "no other island of this net is inside the
        view" -- the pad is already joined to everything nearby, or the margin
        is too small. That is NOT a verdict, and the CLI has always known it
        (exit 2, never 1). But `bottleneck_mm` is None in that case, so `caged`
        is True, so `to_dict()` stamped `verdict: CAGED` anyway -- and a caller
        reading the documented `--json` payload instead of the exit code got a
        confident CAGED for a question nobody answered. Measured on run 15: 7
        CAGED reported where 3 was the truth, on a classification where a single
        CAGED flips the whole loop into re-entering placement.
        """
        return self.target_cells > 0

    @property
    def margin_um(self) -> Optional[float]:
        if self.bottleneck_mm is None:
            return None
        return 1000.0 * (self.bottleneck_mm - self.track_mm)

    @property
    def binding_clearances(self) -> Tuple[float, float]:
        """The clearance in force at each of the two blockers forming the throat.

        NOT `2 * clearance_mm`. Clearance here is PAIRWISE: `slack_field` builds
        `D = min_k(dist_k - c_k)` from the per-net map the routing config
        resolves, and `check_reachability` always passes one. So the number that
        converts the bottleneck into a physical gap is the clearance of the
        copper actually at the throat, which is only the base clearance when
        every blocker happens to sit on the Default class.

        Measured, on a synthetic 1.00 mm slot at base clearance 0.05: with no
        net clearances the gap came out 1.00 (right); with the two wall nets on
        a 0.3 class it came out 0.50 for the same unchanged geometry -- off by
        `2 * (class - base)`, and in the pessimistic direction that turns a
        passable slot into a reported cage.

        Falls back to `clearance_mm` twice when no blocker is known (no `near`,
        or a caller that passed no clearance map), which is the old behaviour
        with the old assumption now stated out loud. With exactly ONE blocker
        known it duplicates that blocker's clearance -- see `gap_blockers`,
        which publishes the count so nobody reads such a `gap_mm` as an
        edge-to-edge distance between two named objects.
        """
        cs = [n['clearance'] for n in self.near
              if n.get('clearance') is not None][:2]
        if not cs:
            return (self.clearance_mm, self.clearance_mm)
        if len(cs) == 1:
            return (cs[0], cs[0])
        return (cs[0], cs[1])

    @property
    def gap_blockers(self) -> int:
        """How many blockers the gap conversion actually knew about (0, 1 or 2).

        2 is the honest case: `gap_mm` is then the distance between two named
        pieces of copper, each converted by its own clearance. With 1 the far
        side of the throat is ASSUMED to sit at the same clearance as the near
        one, and with 0 both sides are assumed at the base clearance -- the
        number is still the widest room measured at the throat, but calling it
        "the edge-to-edge distance between the two blockers" would name
        objects that were never identified. Published so a consumer can tell
        the three apart instead of trusting a label.
        """
        return min(2, sum(1 for n in self.near
                          if n.get('clearance') is not None))

    @property
    def gap_mm(self) -> Optional[float]:
        """The bottleneck in GAP space -- the physical edge-to-edge distance
        when `gap_blockers == 2`, and twice the room on the known side when it
        is less.

        `bottleneck_mm` is in SLACK space: `slack = 2 * (dist - clearance)`
        (see `slack_field`), which is the widest TRACK that fits. At the throat
        the two blockers are each exactly their own clearance beyond the widest
        track, so with `D = bottleneck / 2`::

            dist_a - c_a = dist_b - c_b = D
            gap = dist_a + dist_b = bottleneck + c_a + c_b

        which is exact when the two classes differ and collapses to the
        familiar `bottleneck + 2 * clearance` when they do not. See
        `binding_clearances` for what went wrong with the fixed `2 * clearance`.

        The two spaces are different numbers for the same throat and mixing them
        is easy: run 20's ledger recorded `0.409/0.450mm` (gap space) beside
        `-37.69um` (track space) in one sentence, as if they described the same
        measurement. Publishing both, each labelled, is why this property
        exists.

        None when there is no path, and None when the result is `wide_open`:
        there the bottleneck is the view's own size, not a distance between
        two pieces of copper, so there is no gap to report.
        """
        if self.bottleneck_mm is None or self.wide_open:
            return None
        return self.bottleneck_mm + sum(self.binding_clearances)

    @property
    def gap_need_mm(self) -> Optional[float]:
        """What the gap would have to BE for `track_mm` to fit through it.

        The partner of `gap_mm`, in the same space and converted by the same
        two clearances -- publishing one without the other leaves a reader to
        re-derive the conversion, and re-deriving it with `2 * clearance_mm` is
        exactly the bug `binding_clearances` fixes. None whenever `gap_mm` is.
        """
        if self.bottleneck_mm is None or self.wide_open:
            return None
        return self.track_mm + sum(self.binding_clearances)

    @property
    def throat(self) -> Optional[dict]:
        """The throat in world coordinates, or None."""
        if not self.throat_cell:
            return None
        lay, x, y = self.throat_cell
        return {'x': round(x, 4), 'y': round(y, 4),
                'layer': self.layers[lay] if lay < len(self.layers)
                else str(lay)}

    def to_dict(self):
        return {'net': self.net, 'seed': list(self.seed),
                'layers': list(self.layers), 'step_mm': self.step_mm,
                'track_mm': self.track_mm, 'via_mm': self.via_mm,
                'bottleneck_mm': (None if self.bottleneck_mm is None
                                  else round(self.bottleneck_mm, 5)),
                'wide_open': self.wide_open,
                # NO-TARGET is a third state, not a shade of CAGED -- see
                # `measured`. It matches the CLI's long-standing exit 2, so the
                # JSON and the exit code finally agree, and `verdict == 'CAGED'`
                # becomes safe to test directly. INCONCLUSIVE (#2045) is a
                # fourth: a margin inside the raster's own resolution.
                'verdict': self.verdict,
                'measured': self.measured,
                'margin_um': (None if self.margin_um is None
                              else round(self.margin_um, 2)),
                'target_cells': self.target_cells,
                'via_legal_fraction': round(self.via_legal_fraction, 4),
                'grid': list(self.grid), 'view': [round(v, 3)
                                                  for v in self.view],
                'note': self.note,
                # ADDITIVE. Every key above is unchanged
                # (tests/test_defect_record_reachability.py pins the set) --
                # consumers of this payload predate the defect record.
                'throat': self.throat,
                'clearance_mm': self.clearance_mm,
                'gap_mm': (None if self.gap_mm is None
                           else round(self.gap_mm, 5)),
                # Beside `gap_mm`, because `gap_mm - gap_need_mm` is no longer
                # derivable from `clearance_mm` alone: the conversion uses the
                # clearance of each blocker at the throat, and each of those is
                # published on its own entry in `near`.
                'gap_need_mm': (None if self.gap_need_mm is None
                                else round(self.gap_need_mm, 5)),
                # How many blockers that conversion knew about. With fewer
                # than 2 the far side is assumed, and `gap_mm` is NOT a
                # distance between two named objects -- see `gap_blockers`.
                'gap_blockers': self.gap_blockers,
                'near': [dict(n) for n in self.near],
                # #2045: how far this step's bottleneck can stand from the
                # continuous one, and the coarser readings refined away.
                'resolution_mm': round(self.resolution_mm, 6),
                'refined_from': [dict(x) for x in self.refined_from]}

    def defect_record(self, board=None, board_sha=None, relief=(),
                      instrument='check_reachability', floors=None):
        """This measurement as a `defect-record` document.

        Shape (version 1)::

            {kind: 'defect-record', version: 1, count: 1,
             board: <abs path, if given>, board_sha: <sha256, if given>,
             defects: [{kind: 'throat', verdict: 'CAGED', net, seed{x,y,layer},
                        at{x,y,layer}, refs[], pads[],
                        measure{space: 'track_width', have_mm, need_mm,
                                short_mm, resolution_mm, gap_mm, gap_need_mm,
                                gap_blockers, derived_from},
                        span{a, b}  (when two blockers are known; each is
                                     {x, y, layer, kind, net, clearance}),
                        view[], relief[], instrument{source, floors, step_mm,
                                                     search_view}}]}

        `measure` carries both spaces: `have_mm`/`need_mm` are track widths
        (what `bottleneck_mm` and `track_mm` are), `gap_mm`/`gap_need_mm` are
        the physical edge-to-edge distances, converted by the clearance in
        force at EACH blocker (`span.a.clearance` + `span.b.clearance`, see
        `binding_clearances`) rather than by twice the base clearance. `refs`
        and `pads` are the foreign copper nearest the throat, from `near`;
        `instrument`, `relief` and `floors` are whatever the caller passes
        through (the check_reachability CLI fills them). Everything here was
        already computed by `pad_reachability`; this only arranges it.

        Returns None when there is nothing to report: NO-TARGET (no verdict),
        INCONCLUSIVE (no finding, #2045) or PASSABLE. The only writer at
        present is `check_reachability --defect-json`, which writes this dict
        to the path it is given.
        """
        if self.verdict != 'CAGED':
            return None
        thr = self.throat
        # The two spaces, both stated, both labelled, with what converts them.
        measure = {'space': 'track_width',
                   'have_mm': (None if self.bottleneck_mm is None
                               else round(self.bottleneck_mm, 5)),
                   'need_mm': self.track_mm,
                   'short_mm': (None if self.bottleneck_mm is None else
                                round(self.track_mm - self.bottleneck_mm, 5)),
                   'resolution_mm': self.step_mm,
                   'gap_mm': (None if self.gap_mm is None
                              else round(self.gap_mm, 5)),
                   'gap_need_mm': (None if self.gap_need_mm is None
                                   else round(self.gap_need_mm, 5)),
                   'gap_blockers': self.gap_blockers,
                   # None, not a sentence: with no blocker found there is no
                   # gap to derive (`gap_mm` is null too). The severest CAGED
                   # -- a seed ringed by copper, `bottleneck_mm` None -- lands
                   # here, and a record that DESCRIBED a derivation nobody
                   # made would be the phantom this instrument exists to stop.
                   'derived_from': (
                       None if self.gap_mm is None else
                       'have_mm + span.a.clearance + span.b.clearance (the '
                       'clearance in force at each blocker forming the '
                       'throat, NOT 2 x the base clearance)'
                       if self.gap_blockers >= 2 else
                       'have_mm + 2 x the clearance of the ONE blocker found '
                       '(gap_blockers < 2: the far side of the throat was not '
                       'identified and is assumed at the same clearance)')}
        refs, pads = [], []
        for n in self.near:
            if n.get('ref') and n['ref'] not in refs:
                refs.append(n['ref'])
            if n.get('pad') and n['pad'] not in pads:
                pads.append(n['pad'])
        d = {'kind': 'throat', 'verdict': 'CAGED', 'net': self.net,
             'seed': {'x': round(self.seed[0], 4), 'y': round(self.seed[1], 4),
                      'layer': self.layers[0] if self.layers else None},
             'at': thr, 'refs': refs, 'pads': pads, 'measure': measure,
             'view': [round(v, 4) for v in self.view],
             'relief': [dict(r) for r in relief],
             'instrument': {'source': instrument, 'floors': dict(floors or {}),
                            'step_mm': self.step_mm,
                            'search_view': [round(v, 4) for v in self.view]}}
        if len(self.near) >= 2:
            _span = ('x', 'y', 'layer', 'kind', 'net', 'clearance')
            d['span'] = {'a': {k: self.near[0].get(k) for k in _span},
                         'b': {k: self.near[1].get(k) for k in _span}}
        doc = {'kind': 'defect-record', 'version': 1, 'count': 1,
               'defects': [d]}
        if board:
            doc['board'] = os.path.abspath(board)
        if board_sha:
            doc['board_sha'] = board_sha
        return doc

    def format_text(self):
        lines = [f"net        {self.net} from ({self.seed[0]}, "
                 f"{self.seed[1]}) on {self.layers[0]}",
                 f"layers     {list(self.layers)}   via {self.via_mm}mm legal "
                 f"at {100.0 * self.via_legal_fraction:.1f}% of cells",
                 f"grid       {self.grid[0]}x{self.grid[1]} @ {self.step_mm}mm"]
        if self.note:
            lines.append(f"note       {self.note}")
        if not self.measured:
            # Same third state the JSON carries, and the same one the CLI has
            # always signalled with exit 2. Printing CAGED here said the
            # opposite of what the exit code said.
            lines.append("BOTTLENECK not measured: nothing of this net to "
                         "reach inside the view")
            lines.append("VERDICT    NO-TARGET -- this is NOT a verdict. Widen "
                         "--margin, or this is not a reachability question.")
        elif self.bottleneck_mm is None:
            lines.append("BOTTLENECK none: no positive-slack path exists at "
                         "any grid")
            lines.append("VERDICT    CAGED for any track width")
        elif self.wide_open:
            lines.append(f"BOTTLENECK >= {2.0 * self.open_room_mm:.2f}mm -- the "
                         f"path never approached foreign copper inside the "
                         f"view, so this is bounded by the VIEW, not by the "
                         f"board. There is no throat here to measure.")
            lines.append(f"VERDICT    PASSABLE at track {self.track_mm}mm "
                         f"(nothing is in the way)")
        else:
            lines.append(f"BOTTLENECK {self.bottleneck_mm:.4f}mm (widest track "
                         f"that reaches the net)")
            for x in self.refined_from:
                lines.append(
                    f"refined    from {x['margin_um']:+.1f} um at step "
                    f"{x['step_mm']:g}mm, inside that raster's +/-"
                    f"{1000.0 * RESOLUTION_STEPS * x['step_mm']:.1f} um")
            if self.inconclusive:
                lines.append(
                    f"VERDICT    INCONCLUSIVE at track {self.track_mm}mm  "
                    f"(margin {self.margin_um:+.1f} um, inside this "
                    f"{self.step_mm:g}mm raster's +/-"
                    f"{1000.0 * self.resolution_mm:.1f} um) -- neither "
                    f"PASSABLE nor CAGED. Re-measure on a small --view round "
                    f"the throat at a finer --step.")
            else:
                lines.append(
                    f"VERDICT    {self.verdict} at track "
                    f"{self.track_mm}mm  (margin {self.margin_um:+.1f} um)")
        return '\n'.join(lines)


#: How many blockers `nearest_foreign` reports. TWO, and not a parameter: the
#: record's `span` is a segment between two pieces of copper and the relief
#: answer is a two-body one, so a third entry has nowhere to go. It was a
#: never-varied `k=2` argument, which read as a knob and was not one.
NEAR_K = 2
#: Search radius, in EDGE-to-edge millimetres. Also not a parameter, and this
#: one had teeth: as a never-varied `radius_mm=2.0` measured to object CENTRES
#: it silently dropped every blocker bigger than about 4 mm. A 5 mm-tall wall
#: pad 0.2 mm from the throat has its centre 2.7 mm away, so a CAGED verdict
#: shipped `near: ()`, no refs, no pads, no span and no relief -- the whole
#: point of the record. Measured edge-to-edge the same pad is 0.2 mm away and
#: is named.
NEAR_RADIUS_MM = 2.0


def _point_rect_dist(px, py, cx, cy, sx, sy, rot_deg=0.0):
    """Distance from a point to a pad RECTANGLE's edge; 0 inside.

    A rectangle, including for a round pad, because that is what `_rect`
    stamps into the field the bottleneck was measured from. Two models of the
    same pad would put the naming and the number in different geometries.
    """
    dx, dy = px - cx, py - cy
    if abs(rot_deg) > 1e-9:                       # same convention as `_rect`
        th = math.radians(-rot_deg)
        dx, dy = (dx * math.cos(th) - dy * math.sin(th),
                  dx * math.sin(th) + dy * math.cos(th))
    return math.hypot(max(abs(dx) - sx / 2.0, 0.0),
                      max(abs(dy) - sy / 2.0, 0.0))


def _point_seg_dist(px, py, x0, y0, x1, y1):
    """Distance from a point to a line SEGMENT (its centreline)."""
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return math.hypot(px - x0, py - y0)
    t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


def nearest_foreign(pcb, x, y, net_id, layers=None, net_clearances=None,
                    base_clearance=None, pricing=None):
    """The two nearest pieces of FOREIGN copper to (x, y), nearest first.

    "Which two things form this throat" is the question every reader asks
    immediately after "how wide is it", and answering it took a second tool and
    a hand-assembled sentence. Modelled on `net_forensics`' wall inventory,
    which already does exactly this inventory with `REF.PAD` naming -- this is
    the same walk with a two-nearest cut instead of a printed table.

    Each entry: {kind, ref, pad, net, net_id, clearance, x, y, layer, dist}.

    `dist` is to the object's EDGE -- the pad rectangle, the via barrel, the
    segment capsule -- not to its centre. Centre distances were the first
    version and they were wrong in the one direction that matters: a big
    object beside the throat measured FAR and was dropped, so the record that
    exists to name the blocker named nobody (see `NEAR_RADIUS_MM`).

    `x`/`y` remain the object's CENTRE: that is where the thing is, and a
    reader drawing it wants the object, not the closest point on it.

    `layers` must be the ONE layer the throat is on, not the whole analysis
    stack. Copper on another face cannot bound this throat, and naming it
    produced advice to move a part on the other side of the board. Through-hole
    pads and vias are barrels and are kept whatever the layer.

    `net_clearances` / `base_clearance`, when given, stamp each entry with the
    clearance in force for THAT blocker, which is what converts the bottleneck
    into a physical gap (see `Reachability.gap_mm`). Published per blocker so
    the conversion is auditable instead of assumed. `pricing` (#1625), when
    given, stamps each at the PAIR's value instead -- the one `slack_field`
    built the field at for that object, on the throat's layer.
    """
    lay = set(layers or ())
    nc = dict(net_clearances or {})
    _lay1 = next(iter(lay)) if len(lay) == 1 else None

    def _clr(nid, obj=None, kind=None):
        if pricing is not None and obj is not None:
            if kind == 'pad':
                return pricing.pad(obj, _lay1 or (obj.layers or [None])[0])
            if kind == 'via':
                return pricing.via(obj, _lay1)
            return pricing.segment(obj)
        if base_clearance is None:
            return None
        return float(nc.get(nid, base_clearance))

    out = []
    for fp in pcb.footprints.values():
        for p in fp.pads:
            if p.net_id == net_id:
                continue
            if getattr(p, 'pad_type', '') == 'np_thru_hole':
                continue
            # `pad_on_layer`, the SAME predicate `slack_field` stamps
            # with. A second, nearly-identical test re-created blocker 3
            # through another door: a pad declared on `*.Cu` is stamped into
            # the field and forms the throat, but `set(p.layers) & lay` does
            # not match it, so a CAGED result shipped near=[] refs=[] again.
            if lay and not any(pad_on_layer(p, l) for l in lay):
                continue
            d = _point_rect_dist(x, y, p.global_x, p.global_y,
                                 p.size_x, p.size_y,
                                 getattr(p, 'rect_rotation', 0.0) or 0.0)
            if d <= NEAR_RADIUS_MM:
                out.append({'kind': 'pad', 'ref': fp.reference,
                            'pad': f'{fp.reference}.{p.pad_number}',
                            'net': (pcb.nets[p.net_id].name
                                    if p.net_id in pcb.nets else None),
                            'net_id': p.net_id,
                            'clearance': _clr(p.net_id, p, 'pad'),
                            'x': round(p.global_x, 4), 'y': round(p.global_y, 4),
                            'layer': (p.layers or [None])[0],
                            'dist': round(d, 5)})
    for v in pcb.vias:
        if v.net_id == net_id:
            continue
        d = max(0.0, math.hypot(v.x - x, v.y - y) - (v.size or 0.0) / 2.0)
        if d <= NEAR_RADIUS_MM:
            out.append({'kind': 'via', 'ref': None, 'pad': None,
                        'net': (pcb.nets[v.net_id].name
                                if v.net_id in pcb.nets else None),
                        'net_id': v.net_id,
                        'clearance': _clr(v.net_id, v, 'via'),
                        'x': round(v.x, 4), 'y': round(v.y, 4),
                        'layer': None, 'dist': round(d, 5)})
    for s in pcb.segments:
        if s.net_id == net_id:
            continue
        if lay and s.layer not in lay:
            continue
        d = max(0.0, _point_seg_dist(x, y, s.start_x, s.start_y,
                                     s.end_x, s.end_y) - (s.width or 0.0) / 2.0)
        if d <= NEAR_RADIUS_MM:
            out.append({'kind': 'segment', 'ref': None, 'pad': None,
                        'net': (pcb.nets[s.net_id].name
                                if s.net_id in pcb.nets else None),
                        'net_id': s.net_id,
                        'clearance': _clr(s.net_id, s, 'segment'),
                        'x': round(s.start_x, 4), 'y': round(s.start_y, 4),
                        'layer': s.layer, 'dist': round(d, 5)})
    out.sort(key=lambda e: e['dist'])
    return tuple(out[:NEAR_K])


def without_routed_copper(pcb):
    """`(placement, n_segments, n_vias)`: `pcb` with its ROUTED copper set
    aside, and how much was set aside (#1347).

    Routed copper is every track and via a router could rip: not footprint
    or board GRAPHIC copper (a tab, an antenna -- part of the footprint), and
    not immutable copper (KiCad-locked, or held by a `sense:` group), which
    no pass may move and is therefore as fixed as a pad. What is left is the
    placement: pads, parts, rule areas and fixed copper.

    `slack_field` walls every segment and via it is given, which is right for the
    question "is there room now" and wrong for the one this module's verdict
    answers, "is this GEOMETRY": on gp14 StickHub U1.37 the routed board
    measured CAGED for any track width and the same placement with its
    copper stripped PASSABLE by +1030.5 um, so a congestion failure read as
    a placement defect and went back to placement.

    A shallow copy: the footprints, nets and board info are shared, only the
    two copper lists are new."""
    import copy
    from kicad_parser import is_immutable_copper
    segs = [s for s in pcb.segments
            if getattr(s, 'graphic', False) or is_immutable_copper(s)]
    vias = [v for v in pcb.vias if is_immutable_copper(v)]
    out = copy.copy(pcb)
    out.segments, out.vias = segs, vias
    return out, len(pcb.segments) - len(segs), len(pcb.vias) - len(vias)


def pad_reachability(pcb, seed_xy, net_name=None, net_id=None, *,
                     layers=None, view=None, track_mm=0.15, via_mm=0.6,
                     base_clearance=0.15, net_clearances=None, step=0.01,
                     margin_mm=4.0, edge_clearance=None,
                     clearance_model=None, clearance_floor=None) -> Reachability:
    """Can a track of `track_mm` get from `seed_xy` to the rest of its net?

    `clearance_model` (a `legality.PadClearanceModel` built for the board,
    #1625) prices each foreign object at the clearance the pair actually gets
    -- the routed net's track against that object, `.kicad_dru` rules
    included -- pinned up to `clearance_floor`; `net_clearances` is then not
    read. The result's `pricing_sources` names what set a value other than
    the base (a rule, a net class, a pad override).

    `view` defaults to a `margin_mm` box around the seed, because the answer is
    LOCAL: a throat is a property of the copper within a few millimetres, and
    rasterising a whole board at 10um to answer it costs memory for nothing. A
    view that excludes the rest of the net is reported, not silently answered --
    see `note`.

    A reading whose margin is inside its step's resolution (`inconclusive`,
    #2045) is re-measured at half the step, and again, until it is decided or
    the next step would pass `REFINE_MIN_STEP_MM` or `REFINE_CELL_BUDGET`; the
    result is the finest reading, with the ones it replaced in
    `refined_from`. Only that uncertain case pays for the refinement. Read
    the finding from `verdict`, which is INCONCLUSIVE when the budget ran out
    first.
    """
    ndimage = _require_scipy()
    if net_id is None:
        net_id = next((i for i, n in pcb.nets.items() if n.name == net_name),
                      None)
    if net_id is None:
        raise ValueError(f"no net named {net_name!r} on this board")
    name = pcb.nets[net_id].name if net_id in pcb.nets else str(net_id)

    if layers is None:
        layers = tuple(pcb.board_info.copper_layers or ('F.Cu', 'B.Cu'))
    layers = tuple(layers)
    if view is None:
        view = (seed_xy[0] - margin_mm, seed_xy[1] - margin_mm,
                seed_xy[0] + margin_mm, seed_xy[1] + margin_mm)
    view = tuple(float(v) for v in view)

    pricing = None
    if clearance_model is not None:
        pricing = PairPricing(clearance_model, net_id, clearance_floor,
                              pcb.board_info.copper_layers or layers)
    def _at(step, kruskal=True):
        """The reading at one raster step. `kruskal` False takes the
        bottleneck by bisection (`widest_path_by_threshold`), which a
        refinement can afford at steps the Python union-find cannot."""
        slacks, owns, Ds = [], [], []
        for layer in layers:
            s, o, D = slack_field(pcb, net_id, layer, view, base_clearance,
                                  net_clearances, step,
                                  edge_clearance=edge_clearance,
                                  pricing=pricing)
            slacks.append(s)
            owns.append(o)
            Ds.append(D)
        via_ok = np.ones_like(Ds[0], dtype=bool)
        for D in Ds:
            via_ok &= (D >= via_mm / 2.0)
        # #1031: a rule area forbidding VIAS on any layer the via spans refuses
        # it, at the router's via reach (clearance + via/2 from the region).
        _via_occ = np.zeros_like(via_ok)
        for layer in layers:
            for poly, holes, _t, vias_ok in rule_area_keepouts(pcb, layer):
                if not vias_ok:
                    _region(_via_occ, poly, holes, view, step)
        if _via_occ.any():
            _dv = (ndimage.distance_transform_edt(~_via_occ) * step
                   - base_clearance)
            via_ok &= (_dv >= via_mm / 2.0)

        # The seed pad IS own-net copper, so "reach the net" would be trivially
        # true unless the pad's island is separated from the rest of the net.
        # Label per layer, then stitch labels through the net's own vias.
        labs, counts = [], []
        for o in owns:
            lab, k = ndimage.label(o)
            labs.append(lab)
            counts.append(k)
        off, gid = [0], 0
        for k in counts:
            gid += k
            off.append(gid)
        par = list(range(gid + 1))

        def find(i):
            while par[i] != i:
                par[i] = par[par[i]]
                i = par[i]
            return i

        def union(i, j):
            ri, rj = find(i), find(j)
            if ri != rj:
                par[ri] = rj

        for v in pcb.vias:
            if v.net_id != net_id:
                continue
            cx = int((v.x - view[0]) / step)
            cy = int((v.y - view[1]) / step)
            if not (0 <= cx < labs[0].shape[1] and 0 <= cy < labs[0].shape[0]):
                continue
            ids = [off[i] + int(labs[i][cy, cx]) for i in range(len(layers))
                   if labs[i][cy, cx]]
            for k in range(1, len(ids)):
                union(ids[0], ids[k])

        sx = int((seed_xy[0] - view[0]) / step)
        sy = int((seed_xy[1] - view[1]) / step)
        if not (0 <= sx < labs[0].shape[1] and 0 <= sy < labs[0].shape[0]):
            raise ValueError(f"seed {seed_xy} is outside the view {view}")
        seed_lab = int(labs[0][sy, sx])
        if seed_lab == 0:
            raise ValueError(
                f"({seed_xy[0]}, {seed_xy[1]}) is not on {name}'s copper on "
                f"{layers[0]} -- pass the pad centre, and check the layer")
        seed_root = find(off[0] + seed_lab)

        targets = []
        for i, o in enumerate(owns):
            t = np.zeros_like(o)
            for lab in range(1, counts[i] + 1):
                if find(off[i] + lab) != seed_root:
                    t |= (labs[i] == lab)
            targets.append(t)
        n_t = sum(int(t.sum()) for t in targets)

        note = ''
        if n_t == 0:
            note = ("no other island of this net is inside the view -- the "
                    "pad is already joined to everything nearby. Widen "
                    "--margin, or this is not a reachability question")
        if n_t == 0:
            b, throat = None, None
        elif kruskal:
            b, throat = widest_path(slacks, targets, via_ok, seed_xy, 0, view,
                                    step, return_throat=True)
        else:
            b, throat = widest_path_by_threshold(slacks, targets, via_ok,
                                                 seed_xy, 0, view, step)
        r = Reachability(
            net=name, net_id=net_id, seed=(seed_xy[0], seed_xy[1]),
            layers=layers,
            step_mm=step, track_mm=track_mm, via_mm=via_mm, view=view,
            bottleneck_mm=b, target_cells=n_t,
            via_legal_fraction=float(via_ok.mean()),
            grid=(slacks[0].shape[1], slacks[0].shape[0]), note=note,
            open_room_mm=_open_room(view),
            throat_cell=throat, clearance_mm=base_clearance)
        return r

    r = _at(step)
    # #2045: a margin inside the raster's own resolution is no finding.
    # Measured: a 46 um step read +1 um PASSABLE where a 5 um one read
    # -89 um CAGED. Halve the step until the reading leaves its own
    # resolution, the floor or the cell budget, and say what was refined.
    # Only that uncertain reading pays for it.
    history = []
    w_mm, h_mm = view[2] - view[0], view[3] - view[1]
    while r.inconclusive:
        s2 = r.step_mm / 2.0
        cells = (math.ceil(w_mm / s2) * math.ceil(h_mm / s2)
                 * len(layers))
        if s2 < REFINE_MIN_STEP_MM - 1e-12 or cells > REFINE_CELL_BUDGET:
            break
        r2 = _at(s2, kruskal=False)
        if not r2.measured:         # the finer raster lost the target
            break
        history.append({'step_mm': r.step_mm,
                        'bottleneck_mm': round(r.bottleneck_mm, 5),
                        'margin_um': round(r.margin_um, 2)})
        r = r2
    r.refined_from = tuple(history)
    throat = r.throat_cell
    if r.wide_open:
        # The path never came near foreign copper, so the cell that closed it
        # is just the last free cell Kruskal happened to activate -- a point in
        # open board, not a throat. Reporting it (and the copper "nearest" to
        # it) would put a location and a 34 mm "gap" on a measurement that has
        # neither; `wide_open` is the whole answer.
        r.throat_cell = None
    elif throat:
        # The throat is on ONE layer. Handing `nearest_foreign` the whole
        # analysis stack let it name copper on the other face -- probed: a
        # B.Cu throat whose `near[0]` was an F.Cu SMD pad that cannot bound
        # it, which `check_reachability._relief_for` then turned into advice
        # to move a part on the other side of the board.
        r.near = nearest_foreign(pcb, throat[1], throat[2], net_id,
                                 (layers[throat[0]],),
                                 net_clearances=net_clearances,
                                 base_clearance=base_clearance,
                                 pricing=pricing)
    if pricing is not None:
        r.pricing_sources = {k: sorted(v) for k, v in pricing.sources.items()}
    return r
