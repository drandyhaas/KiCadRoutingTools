"""Plane-fragility soft routing costs (#424, planes-first chains).

A signal track only BISECTS a plane where the plane is NARROW: a crossing
through a wide pour region costs nothing (copper flows around it at fill
time), while a crossing at a neck severs the pour into islands the repair
step then has to stitch. Bisection is topological, but local narrowness is
a computable proxy: this module rasterizes the pour's copper at the routing
grid, measures every fill cell's distance to the copper boundary (iterative
erosion, no scipy), and stamps a soft per-cell cost on the zone's layer
that is negligible mid-pour and steep at necks.

The copper rasterized is the EXACT KiCad fill when available (a ZONE_FILLER
refill of the batch's input board via kicad_exact_fill -- so voids cut by
fanout barrels and earlier copper make the surviving straits expensive,
which is the "penalize what would break the plane" semantics), falling back
to the drawn zone outline when no board file / KiCad python exists (live GUI
boards). For a full-board outline the fallback prices only a board-edge
band -- near-useless; the exact fill is the real lever.

Delivery reuses the congestion-field transport (#424 Phase D): the field is
computed once at batch start into (N, 4) [layer, gx, gy, cost] rows, one
track_proximity_cache entry per pour NET (`fragility_cache_key`);
merge_track_proximity_costs re-applies them on every per-net prepare in every
path, leaving out the routed net's own pours (`without_own_fragility`): a
same-net track joins its plane, it cannot cut it. Vias in fragile cells pay
via_proximity_cost x the cell cost through the Rust via branch (the C6
coupling), which is exactly right: a via is a permanent hole in the plane.

Dynamic refresh (#466, default ON): the batch keeps each pour's rasterized
fill as live state; every committed net (and every rip/restore) carves its
foreign copper out of the affected pour windows and re-erodes ONLY those
windows, so necks CREATED by in-run copper become expensive for every later
net -- the cumulative-erosion blindness of static v1 (dozens of nets each
taking the once-cheap crossing under a BGA until the pour is confetti).
Incremental by construction: no mid-run KiCad refill, no full-board
recompute; a refresh touches a (route bbox + ramp width) window per
overlapped pour and costs ~ms. KICAD_PLANE_FRAGILITY_DYNAMIC=0 restores the
compute-once static field.

DEFAULT ON at 2.0 mm-equivalent (2026-08-01, Andy): with plane drops (#424
D2) and a planes-first chain this measured the winning composition on
ottercast (4 vs 5 conn issues, GND+power fully connected, +3V3 pour a
single intact island, GND weld segments 3075 -> 1063, 63/70 balls served
by the pour alone). Inert on boards with no zones (signals-then-planes
chains feel it only after the pour exists). Corpus A/B pending -- revert
per-run with KICAD_PLANE_FRAGILITY_COST=0.

Knobs via environment (no CLI flags; both fronts inherit the default
through batch_route, so CLI/GUI parity needs no wiring):
  KICAD_PLANE_FRAGILITY_COST   mm-equivalent per-cell cost at a zone
                               boundary cell (default 2.0; 0 = off)
  KICAD_PLANE_FRAGILITY_WIDTH  half-width in mm at which the ramp reaches
                               zero (default 2.0: cells deeper than this
                               into the pour cost nothing)

GUI caveat: a live pcbnew board has no source file, so the field falls
back to the drawn OUTLINE there (near-inert for full-board pours) -- a
known CLI/GUI fidelity gap of the same class as the other
source_path-gated exact-fill features.
"""
from __future__ import annotations

import math
import os
from typing import Dict

import numpy as np

from kicad_parser import PCBData
from routing_config import GridCoord, GridRouteConfig

def fragility_cache_key(net_id) -> tuple:
    """track_proximity_cache key of one pour net's fragility rows.

    One key per pour NET rather than one for every pour, so a builder can
    leave the routed net's OWN pours out: a plane net routed in the step (the
    #562 route step takes them, and the finalize's joins and reconnects do
    too) used to pay fragility on its own pour's necks, where it belongs, and
    its vias 10x that."""
    return ('frag', net_id)


def without_own_fragility(cache, net_ids):
    """`cache` without the fragility rows of `net_ids`' own pours -- the
    same dict when there are none, so the merge memo keeps its key."""
    own = {k for k in (fragility_cache_key(n) for n in net_ids)
           if cache.get(k) is not None and len(cache[k]) > 0}
    if not own:
        return cache
    return {k: v for k, v in cache.items() if k not in own}


def _dedup_max(out: np.ndarray) -> np.ndarray:
    """Rows of `out` reduced to one per (layer, gx, gy) cell, keeping the
    largest cost: overlapping same-layer pours of one net emit the shared
    cells once per zone, and a consumer that sums rows would double-charge
    them."""
    # Sort order is (layer, gx, gy, cost, original index). Packing the four
    # columns into one offset int64 key lets a single stable (radix) argsort
    # produce the identical permutation a 4-key lexsort does, at a fraction
    # of the cost; the lexsort fallback covers a grid so large the packing
    # would overflow.
    o64 = out.astype(np.int64)
    mins = o64.min(axis=0)
    spans = o64.max(axis=0) - mins + 1
    if int(spans[0]) * int(spans[1]) * int(spans[2]) * int(spans[3]) < (1 << 62):
        cell_key = ((o64[:, 0] - mins[0]) * spans[1]
                    + (o64[:, 1] - mins[1])) * spans[2] + (o64[:, 2] - mins[2])
        order = np.argsort(cell_key * spans[3] + (o64[:, 3] - mins[3]),
                           kind='stable')
        out = out[order]
        same = np.diff(cell_key[order]) == 0
    else:
        order = np.lexsort((out[:, 3], out[:, 2], out[:, 1], out[:, 0]))
        out = out[order]
        same = ((np.diff(out[:, 0]) == 0) & (np.diff(out[:, 1]) == 0)
                & (np.diff(out[:, 2]) == 0))
    keep = np.ones(len(out), dtype=bool)
    keep[:-1][same] = False   # the sort put the max cost last per cell
    return out[keep]


#: Coordinate types the batched carve evaluates in float64 arrays: their
#: arithmetic is IEEE double, as numpy's is.
_PLAIN = frozenset((float, int, np.float64))

#: One fragility row (layer, gx, gy, cost: four int32) as a single item.
_ROW16 = np.dtype((np.void, 16))


def _rows_kept(rows: np.ndarray, keep: np.ndarray) -> np.ndarray:
    """`rows[keep]`: the same array, taken through a one-item-per-row view
    where the rows are the C-contiguous int32 quads the field publishes.
    numpy's boolean take of a 2-D int32 array goes value by value; of 16-byte
    items it copies each row whole, ~10x faster at a refresh's million rows."""
    if (rows.dtype == np.int32 and rows.ndim == 2 and rows.shape[1] == 4
            and rows.flags.c_contiguous):
        return rows.view(_ROW16).reshape(-1)[keep].view(np.int32).reshape(-1, 4)
    return rows[keep]


def _nets_with_shared_cells(states) -> set:
    """Pour nets two of whose islands on one layer can emit the same cell --
    overlapping zones of one net. Only their rows need `_dedup_max`: a state
    emits only cells of its `mask`, which never grows past its `orig` (a
    refresh only carves), so islands whose `orig` rasters are disjoint never
    emit one cell twice."""
    out = set()
    for i, a in enumerate(states):
        for b in states[i + 1:]:
            if a.net_id != b.net_id or a.li != b.li or a.net_id in out:
                continue
            x0, x1 = max(a.gx0, b.gx0), min(a.gx0 + a.W, b.gx0 + b.W)
            y0, y1 = max(a.gy0, b.gy0), min(a.gy0 + a.H, b.gy0 + b.H)
            if x0 >= x1 or y0 >= y1:
                continue
            if (a.orig[y0 - a.gy0:y1 - a.gy0, x0 - a.gx0:x1 - a.gx0]
                    & b.orig[y0 - b.gy0:y1 - b.gy0, x0 - b.gx0:x1 - b.gx0]).any():
                out.add(a.net_id)
    return out


def _publish_by_net(cache, rows_by_net, published=()):
    """Write each pour net's deduped rows under its own key, and drop the
    keys in `published` that this publish no longer carries. Returns the
    keys written."""
    keys = set()
    for net_id, rows in rows_by_net.items():
        if rows:
            key = fragility_cache_key(net_id)
            cache[key] = _dedup_max(np.vstack(rows))
            keys.add(key)
    for key in set(published) - keys:
        cache.pop(key, None)
    return keys


def fragility_cost_mm() -> float:
    try:
        return float(os.environ.get('KICAD_PLANE_FRAGILITY_COST', '2.0') or 0)
    except ValueError:
        return 2.0


_LAYER_SCALE_CACHE = None


def fragility_layer_scale(layer: str, net_name: str = None) -> float:
    """Per-zone-per-layer fragility multiplier (#658 pour-from-birth):
    KICAD_PLANE_FRAGILITY_LAYERS='GND@F.Cu=0,B.Cu=0.3' -- entries are
    either 'NET@LAYER=v' (that net's pours on that layer) or 'LAYER=v'
    (every pour on the layer); most specific wins, unlisted = 1.0.
    Scale 0 = a pour signals may carve FREELY (fill reflows around
    routes, crossing costs nothing); sacred planes keep full price.
    Parsed once per process."""
    global _LAYER_SCALE_CACHE
    if _LAYER_SCALE_CACHE is None:
        m = {}
        raw = os.environ.get('KICAD_PLANE_FRAGILITY_LAYERS', '')
        for part in raw.split(','):
            if '=' in part:
                k, _, v = part.partition('=')
                try:
                    m[k.strip()] = max(0.0, float(v))
                except ValueError:
                    pass
        _LAYER_SCALE_CACHE = m
    if net_name is not None:
        hit = _LAYER_SCALE_CACHE.get(f"{net_name}@{layer}")
        if hit is not None:
            return hit
    return _LAYER_SCALE_CACHE.get(layer, 1.0)


def _rasterize_polygon(poly, coord, gx0, gy0, W, H) -> np.ndarray:
    """Boolean (H, W) fill mask of a polygon via even-odd crossing test,
    vectorized one scanline row at a time (grid rows are few thousand)."""
    xs = np.array([p[0] for p in poly])
    ys = np.array([p[1] for p in poly])
    mask = np.zeros((H, W), dtype=bool)
    col_x = np.array([coord.to_float(gx0 + i, 0)[0] for i in range(W)])
    x1s, y1s = xs, ys
    x2s, y2s = np.roll(xs, -1), np.roll(ys, -1)
    for j in range(H):
        y = coord.to_float(0, gy0 + j)[1]
        # edges straddling this scanline
        straddle = (y1s <= y) != (y2s <= y)
        if not straddle.any():
            continue
        xi = x1s[straddle] + (y - y1s[straddle]) / (y2s[straddle] - y1s[straddle]) \
            * (x2s[straddle] - x1s[straddle])
        # parity of crossings to the left of each column x
        mask[j] = (col_x[None, :] > xi[:, None]).sum(axis=0) % 2 == 1
    return mask


def _erode_depth(mask: np.ndarray, depth: int) -> np.ndarray:
    """Capped 4-neighbour erosion distance (int16): 0 outside fill, d = steps
    to the boundary, capped at `depth`. Pure numpy slicing, no scipy.
    (`_erode_depth_dt` makes the same numbers another way.)"""
    dist = np.zeros(mask.shape, dtype=np.int16)
    cur = mask.copy()
    for d in range(1, depth + 1):
        inner = cur.copy()
        inner[1:, :] &= cur[:-1, :]
        inner[:-1, :] &= cur[1:, :]
        inner[:, 1:] &= cur[:, :-1]
        inner[:, :-1] &= cur[:, 1:]
        band = cur & ~inner
        dist[band] = d
        cur = inner
        if not cur.any():
            break
    # Cells DEEPER than the ramp keep dist = 0 and are therefore NOT emitted
    # (`emitted = mask & (dist > 0)`), i.e. the pour interior is free -- the
    # field prices only the fragile EDGE band. Do not "complete" this with
    # `dist[cur] = depth`: that emits the whole interior at
    # frag = 1/depth, which at the 2.0mm default and a 0.1mm grid is
    # 0.05 * 20000 = 1000 units/cell -- exactly 1.00x a normal move, so
    # crossing any wide pour would cost DOUBLE. It also silently made
    # KICAD_PLANE_FRAGILITY_DYNAMIC=0 stop being a true revert, since the
    # static path shares this helper (measured: identical to the pre-#466
    # static implementation, which had no such branch).
    return dist


def _erode_depth_dt(mask: np.ndarray, depth: int) -> np.ndarray:
    """`_erode_depth`, cell for cell, from a distance transform: the d-th
    erosion by the 4-neighbour cross (cells past the array's edge count as
    fill) keeps exactly the cells whose city-block distance to the nearest
    unfilled cell of the array exceeds d, so the band it peels off is the
    cells at distance d; that distance is separable -- the nearest unfilled
    cell down each column, then a min-plus pass along each row, each a
    running min. A dozen whole-array passes whatever the depth, where the
    rounds make ~9 a round until nothing is left: the #466 refresh's windows
    (a route's box plus the 20-cell ramp, mostly deep fill) take this one,
    and windows that erode away in a few rounds keep the rounds."""
    H, W = mask.shape
    if depth <= 0 or H == 0 or W == 0:
        return np.zeros(mask.shape, dtype=np.int16)
    m = mask.astype(bool, copy=False)
    # "no unfilled cell": past any distance inside the array, and past depth
    big = max(H + W, depth) + 2
    ys = np.arange(H, dtype=np.int32)[:, None]
    # the nearest unfilled cell at or above, and at or below, in each column
    above = np.maximum.accumulate(np.where(m, np.int32(-big), ys), axis=0)
    below = np.minimum.accumulate(
        np.where(m, np.int32(2 * big), ys)[::-1], axis=0)[::-1]
    col = np.minimum(ys - above, below - ys)
    np.minimum(col, big, out=col)
    xs = np.arange(W, dtype=np.int32)[None, :]
    # min over x' of |x - x'| + col[x'], from the left and from the right
    left = np.minimum.accumulate(col - xs, axis=1) + xs
    right = np.minimum.accumulate((col + xs)[:, ::-1], axis=1)[:, ::-1] - xs
    dist = np.minimum(left, right)
    dist[dist > depth] = 0              # (deeper than the ramp: see above)
    return dist.astype(np.int16)


class _PourState:
    """Live raster of one filled pour island (dynamic mode)."""
    __slots__ = ('li', 'layer', 'net_id', 'net_name', 'gx0', 'gy0', 'W', 'H',
                 'orig', 'mask', 'dist', 'rows')

    def __init__(self, li, layer, net_id, gx0, gy0, mask, dist, rows,
                 net_name=None):
        self.li, self.layer, self.net_id = li, layer, net_id
        self.net_name = net_name
        self.gx0, self.gy0 = gx0, gy0
        self.H, self.W = mask.shape
        self.orig = mask            # fill as of batch start (never mutated)
        self.mask = mask.copy()     # fill minus in-run foreign copper
        self.dist = dist
        self.rows = rows


class FragilityField:
    """Dynamic plane-fragility field (#466). Holds every pour's raster and
    republishes the cost rows after each copper change, re-eroding only the
    dirty window (route bbox + ramp depth), never the whole board."""

    _disc_cache: Dict[int, np.ndarray] = {}

    def __init__(self, states, coord, depth, cell_cost, carve_r_mm, cache):
        self.states = states
        self.coord = coord
        self.depth = depth
        self.cell_cost = cell_cost
        self.carve_r_mm = carve_r_mm    # copper-to-pour clearance for carving
        self.cache = cache
        self.refreshes = 0
        self.refresh_s = 0.0
        self._published = {fragility_cache_key(st.net_id) for st in states}
        self._shared = _nets_with_shared_cells(states)

    @classmethod
    def _disc(cls, r: int) -> np.ndarray:
        d = cls._disc_cache.get(r)
        if d is None:
            ax = np.arange(-r, r + 1)
            d = (ax[:, None] ** 2 + ax[None, :] ** 2) <= r * r
            cls._disc_cache[r] = d
        return d

    def _stamp_disc(self, m, j, i, r):
        """OR a False-disc of cell-radius r into bool window m at (j, i)."""
        H, W = m.shape
        j0, j1 = max(0, j - r), min(H, j + r + 1)
        i0, i1 = max(0, i - r), min(W, i + r + 1)
        if j0 >= j1 or i0 >= i1:
            return
        d = self._disc(r)
        m[j0:j1, i0:i1] &= ~d[j0 - (j - r):j1 - (j - r), i0 - (i - r):i1 - (i - r)]

    def _carve_reach(self, st, wj0, wj1, wi0, wi1):
        """The board-mm box (lo_x, hi_x, lo_y, hi_y) a segment or via must
        reach to be carved into the window: its bounds plus a margin for the
        largest carve radius."""
        wx0, wy0 = self.coord.to_float(st.gx0 + wi0, st.gy0 + wj0)
        wx1, wy1 = self.coord.to_float(st.gx0 + wi1, st.gy0 + wj1)
        marg = self.carve_r_mm + 1.0
        return wx0 - marg, wx1 + marg, wy0 - marg, wy1 + marg

    @staticmethod
    def _carve_candidates(pcb_data, reaches):
        """For each (state, reach box) of `reaches`, the foreign segments on
        the state's layer and the foreign vias that reach the box, in board
        order -- what `_carve_window` stamps -- read in ONE pass over the
        board's copper for all of them. A refresh carves every pour a changed
        via's box overlaps, and each used to walk the whole board on its
        own. The box tests are the ones `_carve_window` made, with each
        `max(a, b)` written as `b if b > a else a` (`min` likewise), the
        value the builtin returns."""
        by_layer: Dict[str, list] = {}
        for k, (st, box) in enumerate(reaches):
            by_layer.setdefault(st.layer, []).append((k, st.net_id) + box)
        segs = [[] for _ in reaches]
        for s in pcb_data.segments:
            tests = by_layer.get(s.layer)
            if tests is None:
                continue
            sx, ex, sy, ey = s.start_x, s.end_x, s.start_y, s.end_y
            mxx = ex if ex > sx else sx
            mnx = ex if ex < sx else sx
            mxy = ey if ey > sy else sy
            mny = ey if ey < sy else sy
            nid = s.net_id
            for k, net, lo_x, hi_x, lo_y, hi_y in tests:
                if (nid == net or mxx < lo_x or mnx > hi_x
                        or mxy < lo_y or mny > hi_y):
                    continue
                segs[k].append(s)
        tests = [(k, st.net_id) + box for k, (st, box) in enumerate(reaches)]
        vias = [[] for _ in reaches]
        for v in pcb_data.vias:
            vx, vy, nid = v.x, v.y, v.net_id
            for k, net, lo_x, hi_x, lo_y, hi_y in tests:
                if nid == net:
                    continue
                if not (lo_x <= vx <= hi_x and lo_y <= vy <= hi_y):
                    continue
                vias[k].append(v)
        return segs, vias

    def _carve_centres(self, cand_s, cand_v):
        """Disc centres (radius, grid j, grid i) of every stamp the per-step
        carve makes: one per grid step along each segment, one per via.

        The step points are the per-step loop's own expressions, evaluated in
        float64 arrays: `start + (end - start) * t / n`, then
        `round(x * inv_step)` as `np.rint` (both round half to even). numpy
        performs the same IEEE operations in the same order, so every centre
        is bit-identical to the loop's `to_grid`. A segment whose coordinates
        are not plain floats/ints, a non-finite point, or a coord whose
        `to_grid` is not GridCoord's takes the loop itself."""
        step = self.coord.grid_step
        carve_r = self.carve_r_mm
        rs, js, iis = [], [], []
        vec = type(self.coord).to_grid is GridCoord.to_grid
        sx_l, dx_l, sy_l, dy_l, n_l, r_l = [], [], [], [], [], []
        for s in cand_s:
            r = max(1, int(round((s.width / 2.0 + carve_r) / step)))
            n = max(1, int(math.hypot(s.end_x - s.start_x,
                                      s.end_y - s.start_y) / step))
            sx, ex, sy, ey = s.start_x, s.end_x, s.start_y, s.end_y
            if vec and (type(sx) in _PLAIN and type(ex) in _PLAIN
                        and type(sy) in _PLAIN and type(ey) in _PLAIN):
                sx_l.append(sx); dx_l.append(ex - sx)
                sy_l.append(sy); dy_l.append(ey - sy)
                n_l.append(n); r_l.append(r)
                continue
            for t in range(n + 1):
                x = sx + (ex - sx) * t / n
                y = sy + (ey - sy) * t / n
                gi, gj = self.coord.to_grid(x, y)
                rs.append(r); js.append(gj); iis.append(gi)
        for v in cand_v:
            r = max(1, int(round((v.size / 2.0 + carve_r) / step)))
            gi, gj = self.coord.to_grid(v.x, v.y)
            rs.append(r); js.append(gj); iis.append(gi)
        R = np.array(rs, dtype=np.int64)
        J = np.array(js, dtype=np.int64)
        I = np.array(iis, dtype=np.int64)
        if n_l:
            n_a = np.array(n_l, dtype=np.int64)
            cnt = n_a + 1
            seg = np.repeat(np.arange(len(n_l)), cnt)
            first = np.cumsum(cnt) - cnt
            t = np.arange(int(cnt.sum()), dtype=np.int64) - first[seg]
            na = n_a[seg]
            x = np.array(sx_l, dtype=np.float64)[seg] + np.array(
                dx_l, dtype=np.float64)[seg] * t / na
            y = np.array(sy_l, dtype=np.float64)[seg] + np.array(
                dy_l, dtype=np.float64)[seg] * t / na
            gx = np.rint(x * self.coord.inv_step)
            gy = np.rint(y * self.coord.inv_step)
            if not (np.isfinite(gx).all() and np.isfinite(gy).all()):
                raise ValueError('non-finite carve point')
            R = np.concatenate([R, np.array(r_l, dtype=np.int64)[seg]])
            J = np.concatenate([J, gy.astype(np.int64)])
            I = np.concatenate([I, gx.astype(np.int64)])
        return R, J, I

    def _carve_window(self, st, wj0, wj1, wi0, wi1, cand_s, cand_v):
        """Rebuild st.mask in the window from orig minus ALL foreign copper
        (segments on the pour's layer + via barrels) intersecting it: the
        segments `cand_s` and vias `cand_v` `_carve_candidates` found for it.
        Idempotent: pre-existing copper is already a hole in orig.

        Every disc (`_carve_centres`) clears cells, and clearing commutes and
        is idempotent, so the discs are stamped in one batch: centres deduped
        per radius, those whose disc misses the window dropped, and every
        covered cell set in one hole raster padded by the largest diameter;
        the window then keeps orig AND NOT hole -- the cells the
        disc-by-disc `win &= ~disc` stamps would have kept."""
        win = st.orig[wj0:wj1, wi0:wi1].copy()
        if cand_s or cand_v:
            R, J, I = self._carve_centres(cand_s, cand_v)
            J -= st.gy0 + wj0
            I -= st.gx0 + wi0
            H, W = win.shape
            # a disc reaches the window only from centres within r of it
            hit = (J >= -R) & (J < H + R) & (I >= -R) & (I < W + R)
            if hit.any():
                R, J, I = R[hit], J[hit], I[hit]
                pad = 2 * int(R.max())
                Wp = W + 2 * pad
                hole = np.zeros((H + 2 * pad, Wp), dtype=bool)
                flat = hole.reshape(-1)
                for r in np.unique(R).tolist():
                    sel = R == r
                    base = np.unique((J[sel] + pad) * Wp + (I[sel] + pad))
                    dj, di = np.nonzero(self._disc(r))
                    off = (dj - r) * Wp + (di - r)
                    chunk = max(1, (1 << 21) // len(off))
                    for c in range(0, len(base), chunk):
                        flat[(base[c:c + chunk, None] + off[None, :]).reshape(-1)] = True
                win &= ~hole[pad:pad + H, pad:pad + W]
        st.mask[wj0:wj1, wi0:wi1] = win

    def _regen_rows(self, st):
        emitted = st.mask & (st.dist > 0)
        if not emitted.any():
            st.rows = None
            return
        jj, ii = np.nonzero(emitted)
        frag = 1.0 - (st.dist[jj, ii].astype(np.float64) - 1) / self.depth
        costs = np.maximum(1, (frag * self.cell_cost
                                * fragility_layer_scale(
                                    st.layer, st.net_name)).astype(np.int32))
        st.rows = np.column_stack([
            np.full(len(jj), st.li, dtype=np.int32),
            (ii + st.gx0).astype(np.int32),
            (jj + st.gy0).astype(np.int32),
            costs,
        ])

    def _regen_rows_window(self, st, wj0, wj1, wi0, wi1):
        """`_regen_rows` over one window of the state, for `refresh`.

        Reproduces the whole-state rebuild cell for cell: every grid cell in
        [wj0,wj1) x [wi0,wi1) is re-evaluated from the CURRENT mask/dist, and
        rows outside it are kept -- `_carve_window` writes st.mask only inside
        its window and refresh writes st.dist only inside the write window, so
        nothing outside moved. `_regen_rows` reads st.dist, so the caller
        passes the COMPUTE window (mask window plus the erosion depth margin).

        The result is the kept old rows, then the window's rows in row-major
        order, written straight into one array (no column stack, no
        concatenate). Rows are always the (N, 4) int32 quads `_regen_rows`
        and the batch-start build make."""
        sub_mask = st.mask[wj0:wj1, wi0:wi1]
        sub_dist = st.dist[wj0:wj1, wi0:wi1]
        emitted = sub_mask & (sub_dist > 0)
        jj, ii = np.nonzero(emitted)
        nn = len(jj)
        old = st.rows
        if old is None or len(old) == 0:
            keep, nk = None, 0
            if nn == 0:
                st.rows = None
                return
        else:
            gx_lo, gy_lo = st.gx0 + wi0, st.gy0 + wj0
            # lo <= v < hi as one unsigned compare: v - lo wraps past hi
            # when v < lo (grid values are far inside int32)
            keep = ~(((old[:, 2] - np.int32(gy_lo)).view(np.uint32)
                      < np.uint32(wj1 - wj0))
                     & ((old[:, 1] - np.int32(gx_lo)).view(np.uint32)
                        < np.uint32(wi1 - wi0)))
            nk = int(np.count_nonzero(keep))
        out = np.empty((nk + nn, 4), dtype=np.int32)
        if nk:
            out[:nk] = _rows_kept(old, keep)
        if nn:
            frag = 1.0 - (sub_dist[jj, ii].astype(np.float64) - 1) / self.depth
            new = out[nk:]
            new[:, 0] = st.li
            np.add(ii, wi0 + st.gx0, out=new[:, 1], casting='unsafe')
            np.add(jj, wj0 + st.gy0, out=new[:, 2], casting='unsafe')
            new[:, 3] = np.maximum(1, (frag * self.cell_cost
                                       * fragility_layer_scale(
                                           st.layer, st.net_name)).astype(np.int32))
        st.rows = out

    def refresh(self, pcb_data, segments, vias):
        """Copper changed (commit, rip, or restore): re-carve + re-erode the
        affected window of every overlapped pour and republish the rows."""
        import time as _time
        t0 = _time.perf_counter()
        # dirty bbox per layer-index from the changed copper (vias hit all)
        boxes: Dict[int, list] = {}
        allv = []
        for s in (segments or ()):
            li = None
            for st in self.states:
                if st.layer == s.layer:
                    li = st.li
                    break
            if li is None:
                continue
            b = boxes.setdefault(li, [np.inf, np.inf, -np.inf, -np.inf])
            b[0] = min(b[0], s.start_x, s.end_x); b[1] = min(b[1], s.start_y, s.end_y)
            b[2] = max(b[2], s.start_x, s.end_x); b[3] = max(b[3], s.start_y, s.end_y)
        for v in (vias or ()):
            allv.append((v.x, v.y))
        if not boxes and not allv:
            return
        pad_mm = self.carve_r_mm + self.depth * self.coord.grid_step
        changed = set()
        work = []
        for st in self.states:
            bb = [np.inf, np.inf, -np.inf, -np.inf]
            if st.li in boxes:
                b = boxes[st.li]
                bb = [min(bb[0], b[0]), min(bb[1], b[1]),
                      max(bb[2], b[2]), max(bb[3], b[3])]
            for (vx, vy) in allv:
                bb = [min(bb[0], vx), min(bb[1], vy),
                      max(bb[2], vx), max(bb[3], vy)]
            if bb[0] is np.inf or bb[0] == np.inf:
                continue
            gi0, gj0 = self.coord.to_grid(bb[0] - pad_mm, bb[1] - pad_mm)
            gi1, gj1 = self.coord.to_grid(bb[2] + pad_mm, bb[3] + pad_mm)
            # inner write window (state-local), compute window adds one more
            # depth margin so erosion distances at the write edge are exact
            wi0 = max(0, gi0 - st.gx0); wi1 = min(st.W, gi1 - st.gx0 + 1)
            wj0 = max(0, gj0 - st.gy0); wj1 = min(st.H, gj1 - st.gy0 + 1)
            if wi0 >= wi1 or wj0 >= wj1:
                continue
            ci0 = max(0, wi0 - self.depth); ci1 = min(st.W, wi1 + self.depth)
            cj0 = max(0, wj0 - self.depth); cj1 = min(st.H, wj1 + self.depth)
            work.append((st, wi0, wi1, wj0, wj1, ci0, ci1, cj0, cj1))
        # Nothing below changes the board, so every window's carve copper is
        # read in one pass before any is carved.
        cand_s, cand_v = (self._carve_candidates(
            pcb_data, [(w[0], self._carve_reach(w[0], w[7], w[8], w[5], w[6]))
                       for w in work]) if work else ([], []))
        for k, (st, wi0, wi1, wj0, wj1, ci0, ci1, cj0, cj1) in enumerate(work):
            self._carve_window(st, cj0, cj1, ci0, ci1, cand_s[k], cand_v[k])
            dist = _erode_depth_dt(st.mask[cj0:cj1, ci0:ci1], self.depth)
            st.dist[wj0:wj1, wi0:wi1] = dist[wj0 - cj0:wj1 - cj0,
                                             wi0 - ci0:wi1 - ci0]
            # The COMPUTE window: _carve_window rebuilt st.mask out to cj0/cj1
            # and dist moved only inside it, so the rows outside are exact.
            # A whole-state rebuild here (mask & dist over W*H) cost ~58 ms
            # per copper change on a 165-part board.
            self._regen_rows_window(st, cj0, cj1, ci0, ci1)
            changed.add(st.net_id)
        if changed:
            self.publish(changed)
            self.refreshes += 1
        self.refresh_s += _time.perf_counter() - t0

    def publish(self, nets=None):
        """Write the rows of the pour nets in `nets` (every pour net when
        None) under their keys, dropping a key whose net emits nothing now.
        A refresh republishes only the nets it re-eroded: the others' rows
        are unchanged, and re-sorting a board-sized pour's ~10^6 rows after
        every commit, rip and restore was the largest cost of a route step
        on boards with planes."""
        if nets is None:
            nets = {st.net_id for st in self.states}
        by_net: Dict[int, list] = {}
        for st in self.states:
            if st.net_id in nets and st.rows is not None:
                by_net.setdefault(st.net_id, []).append(st.rows)
        for net_id in nets:
            key = fragility_cache_key(net_id)
            rows = by_net.get(net_id)
            if not rows:
                self.cache.pop(key, None)
                self._published.discard(key)
                continue
            if net_id in self._shared:
                self.cache[key] = _dedup_max(np.vstack(rows))
            else:
                self.cache[key] = rows[0] if len(rows) == 1 else np.vstack(rows)
            self._published.add(key)


def carve_in_memory_copper(config, pcb_data) -> None:
    """Carve ALL of pcb_data's copper out of a just-registered dynamic field.

    The field is rasterized from a fill of the board FILE (or the live board
    as filled when the GUI started routing), so a batch handed an in-memory
    PCBData -- a reconcile lap or plane-finalize sub-run (GUI and CLI), the
    GUI's own runs -- would price pour necks as they were before this run's
    copper landed. One full refresh brings it to the copper as it is;
    idempotent for copper the fill already has."""
    fragility_on_copper_change(config, pcb_data, pcb_data.segments,
                               pcb_data.vias)


def fragility_on_copper_change(config, pcb_data, segments, vias) -> None:
    """Hook for commit/rip/restore sites: incremental #466 refresh. No-op
    (one getattr) unless the dynamic field is active on this batch."""
    fld = getattr(config, '_fragility_field', None)
    if fld is None or (not segments and not vias):
        return
    try:
        fld.refresh(pcb_data, segments, vias)
    except Exception as e:  # soft cost only -- never kill a route over it
        print(f"Plane fragility: dynamic refresh failed ({e}); "
              f"field frozen at last state")
        config._fragility_field = None


#: The geometry sources `compute_plane_fragility_cells_ex` can report, in
#: fidelity order. Exactly one of them -- `zone_outlines` -- is the one the
#: module docstring calls "near-useless" for a full-board pour, and the record
#: says WHY it was reached, because the why decides whether the answer is a
#: fact about the board (no pcbnew, the refill failed, the pour is empty) or
#: about THIS MACHINE (the refill timed out).
GEOMETRY_SOURCES = ('live_board', 'live_board_in_process', 'kicad_refill',
                    'zone_outlines', 'none')


def _geometry(source: str, islands: int = 0, refill_status=None,
              why: str = '', machine_dependent: bool = False) -> dict:
    """The record `register_plane_fragility` publishes (#831): which copper
    the field was rasterized from, and why.

    `machine_dependent` is True when a FASTER machine would have produced a
    different `source` -- the exact-fill timeout is the one such cause on the
    CLI path, and the GUI's UI-thread save timeout is its twin. Every other
    fallback reason is a property of the board or the install and would
    repeat on any machine. A downstream grader reading the JSON summary can
    then tell "this board was priced on outlines because it HAS no fill" from
    "because pcbnew did not finish in 300 s here", which the printed notice
    alone could not carry past the log.
    """
    assert source in GEOMETRY_SOURCES, source
    return {'source': source, 'islands': int(islands),
            'refill_status': refill_status, 'why': why,
            'machine_dependent': bool(machine_dependent)}


def compute_plane_fragility_cells(pcb_data: PCBData,
                                  config: GridRouteConfig) -> np.ndarray:
    """(N, 4) [layer, gx, gy, cost] rows for every filled-zone cell within
    the fragility half-width of its zone's boundary. Empty when disabled or
    the board has no filled zones on routing layers."""
    return compute_plane_fragility_cells_ex(pcb_data, config)[0]


def compute_plane_fragility_cells_ex(pcb_data: PCBData,
                                     config: GridRouteConfig):
    """(cells, geometry): the rows of `compute_plane_fragility_cells` plus the
    `_geometry` record saying which copper they were rasterized from."""
    cells, _states, geometry, _by_net = _compute_cells_and_states(
        pcb_data, config, want_states=False)
    return cells, geometry


def _compute_cells_and_states(pcb_data: PCBData, config: GridRouteConfig,
                              want_states: bool):
    cost_mm = fragility_cost_mm()
    if cost_mm <= 0:
        return (np.empty((0, 4), dtype=np.int32), [],
                _geometry('none', why='KICAD_PLANE_FRAGILITY_COST=0'), {})
    if not pcb_data.zones:
        return (np.empty((0, 4), dtype=np.int32), [],
                _geometry('none', why='the board has no zones'), {})
    try:
        width_mm = float(os.environ.get('KICAD_PLANE_FRAGILITY_WIDTH', '2.0') or 2.0)
    except ValueError:
        width_mm = 2.0

    coord = GridCoord(config.grid_step)
    layer_index = {l: i for i, l in enumerate(config.layers)}
    depth = max(1, int(round(width_mm / config.grid_step)))
    rows = []

    # Exact fill polygons (KiCad truth): the GUI's live-board provider first
    # (#424: an in-process ZONE_FILLER refill of the board object itself --
    # no save, no staleness), then a refill of the source file (CLI), then
    # the drawn zone outlines as the last resort. Each entry: (layer, poly).
    name_to_id = {n.name: n.net_id for n in pcb_data.nets.values()}
    polys = []
    geometry = None
    # A pour on a layer the run prices as plain is nobody's reference: a track
    # may cut it, and what it cuts off is joined through the net's vias on
    # another layer. Only the layers the run closes or prices are planes to
    # keep whole, and only they are filled -- a run that prices none keeps the
    # field on every pour.
    kept = tuple(l for l, c in zip(config.layers, getattr(config, 'layer_costs', None) or ()) if c != 1.0)
    provider = getattr(pcb_data, 'exact_fill_provider', None)
    if provider is not None:
        try:
            fills = provider()
            polys = [(name_to_id.get(_net, -1), layer, poly)
                     for (_net, layer), pp in fills.items() for poly in pp]
            if polys:
                # #831: the GUI provider (`kicad_parser._live_fill`) returns
                # an IN-PROCESS fill -- live copper, clearances as of board
                # load -- when its staged refill did not yield one, and said
                # so only on the console. Read its own account of which fill
                # this was; a provider that keeps no account is reported as
                # the live board with no claim about how it was filled.
                _ls = getattr(provider, 'last_status', None) or {}
                geometry = _geometry(
                    _ls.get('source', 'live_board'), len(polys),
                    refill_status=_ls.get('refill_status'),
                    why=_ls.get('why', ''),
                    machine_dependent=_ls.get('machine_dependent', False))
                print(f"Plane fragility: exact-fill geometry "
                      f"({len(polys)} filled island(s) from the LIVE board"
                      f"{'; ' + geometry['why'] if geometry['why'] else ''})")
        except Exception as e:
            print(f"Plane fragility: live-board fill unavailable ({e}); "
                  f"trying the source file")
            polys = []
    src = getattr(pcb_data, 'source_path', None)
    if not polys and src and os.path.isfile(src):
        try:
            from kicad_exact_fill import refill_islands_ex
            fills, _st = refill_islands_ex(src, layers=kept)
            geometry = _geometry('zone_outlines', refill_status=_st.reason,
                                 why=_st.why(),
                                 machine_dependent=_st.is_timeout)
            if fills is None:
                # None is refill_islands' DOCUMENTED "unavailable" return, not
                # an error. Calling .items() on it raised an AttributeError
                # that this except reported as a mystery "'NoneType' object
                # has no attribute 'items'" (#647) -- which read like a quirk
                # of one board while it was really a whole-platform capability
                # gap (no Windows install was ever found), on every invocation.
                #
                # #713 item 4: the reason now comes from the refill itself
                # rather than being re-derived here. The old form re-probed
                # for a pcbnew interpreter and, on every other cause, printed
                # a bare refill-failed line -- so a 300 s TIMEOUT, the
                # one arm that depends on how fast this machine is, was
                # reported as a fact about the board. That sends the reader to
                # the wrong repair, and it is the whole of the item.
                print(f"Plane fragility: exact fill unavailable ({_st.why()}); "
                      f"using zone outlines")
                fills = {}
            elif not fills:
                # The refill RAN and poured nothing. Distinct from every
                # unavailability above -- it is an answer about the board --
                # and it was previously the one path that printed nothing at
                # all before silently substituting outlines below.
                print(f"Plane fragility: {_st.why()}; using zone outlines")
            polys = [(name_to_id.get(_net, -1), layer, poly)
                     for (_net, layer), pp in fills.items() for poly in pp]
            if polys:
                geometry = _geometry('kicad_refill', len(polys),
                                     refill_status=_st.reason, why=_st.why())
                print(f"Plane fragility: exact-fill geometry "
                      f"({len(polys)} filled island(s) from KiCad refill)")
        except Exception as e:
            print(f"Plane fragility: exact refill unavailable ({e}); "
                  f"using zone outlines")
            polys = []
            geometry = _geometry('zone_outlines', refill_status='error',
                                 why=f'{type(e).__name__}: {e}')
    if not polys:
        polys = [(z.net_id, z.layer, z.polygon) for z in pcb_data.zones]
        if geometry is None or geometry['source'] != 'zone_outlines':
            # No file to refill (a live GUI board whose provider gave nothing,
            # or an in-memory PCBData): a fact about the input, not the clock.
            geometry = _geometry(
                'zone_outlines',
                why=('no board file to refill'
                     if not (src and os.path.isfile(src))
                     else 'the exact fill produced no islands'))
        if geometry['machine_dependent']:
            # LOUD, and in the summary too (see register_plane_fragility):
            # a faster machine would have priced this board on its real fill.
            print(f"WARNING: plane fragility is priced on the drawn zone "
                  f"OUTLINES because {geometry['why']} -- this depends on "
                  f"machine speed, not on the board; a faster machine "
                  f"routes against the exact fill here (#831).")

    if kept:
        polys = [p for p in polys if p[1] in kept]

    if os.environ.get('KICAD_FRAGILITY_DEBUG') == '1':
        # The field is a raster of the exact fill, so a GUI/CLI cell-count
        # difference is either the POLYGON or the GRID -- print both rather
        # than guessing which. (A 795-cell gap between the fronts on
        # splitflap_driver cost a long bisect that static file comparison
        # could not settle: every saved board agreed, only the live one did
        # not.)
        def _a(p):
            s = 0.0
            for i in range(len(p)):
                x1, y1 = p[i]
                x2, y2 = p[(i + 1) % len(p)]
                s += x1 * y2 - x2 * y1
            return abs(s) / 2.0
        print(f"  [frag-debug] grid_step={config.grid_step} depth={depth} "
              f"layers={config.layers} polys={len(polys)}")
        for _n, _l, _p in polys[:4]:
            xs = [q[0] for q in _p]
            ys = [q[1] for q in _p]
            print(f"  [frag-debug]   net={_n} layer={_l} verts={len(_p)} "
                  f"area={_a(_p):.4f} bbox=({min(xs):.4f},{min(ys):.4f})-"
                  f"({max(xs):.4f},{max(ys):.4f})")

    states = []
    rows_by_net: Dict[int, list] = {}
    for znet, zlayer, zpoly in polys:
        li = layer_index.get(zlayer)
        if li is None or len(zpoly) < 3:
            continue
        xs = [p[0] for p in zpoly]
        ys = [p[1] for p in zpoly]
        gx0, gy0 = coord.to_grid(min(xs), min(ys))
        gx1, gy1 = coord.to_grid(max(xs), max(ys))
        W, H = int(gx1 - gx0 + 1), int(gy1 - gy0 + 1)
        if W <= 2 or H <= 2 or W * H > 40_000_000:
            continue  # degenerate or absurdly large raster
        mask = _rasterize_polygon(zpoly, coord, gx0, gy0, W, H)
        if not mask.any():
            continue
        # distance-to-boundary in grid steps by iterative 4-neighbour erosion,
        # capped at `depth` (cells deeper than the ramp are never emitted)
        dist = _erode_depth(mask, depth)
        emitted = mask & (dist > 0)
        if not emitted.any():
            continue
        jj, ii = np.nonzero(emitted)
        frag = 1.0 - (dist[jj, ii].astype(np.float64) - 1) / depth  # 1 at edge -> ~0 deep
        _zname = getattr(pcb_data.nets.get(znet), 'name', None)
        _lscale = fragility_layer_scale(zlayer, _zname)
        if _lscale <= 0:
            continue  # freely-carvable pour: no fragility rows, no state
        cell_cost = config.cell_cost(cost_mm) * _lscale
        costs = np.maximum(1, (frag * cell_cost).astype(np.int32))
        zone_rows = np.column_stack([
            np.full(len(jj), li, dtype=np.int32),
            (ii + gx0).astype(np.int32),
            (jj + gy0).astype(np.int32),
            costs,
        ])
        rows.append(zone_rows)
        rows_by_net.setdefault(znet, []).append(zone_rows)
        if want_states:
            states.append(_PourState(li, zlayer, znet, gx0, gy0,
                                     mask, dist, zone_rows,
                                     net_name=_zname))

    if not rows:
        return np.empty((0, 4), dtype=np.int32), [], geometry, {}
    # overlapping zones on one layer: keep the max cost per cell
    return _dedup_max(np.vstack(rows)), states, geometry, rows_by_net


def register_plane_fragility(pcb_data: PCBData, config: GridRouteConfig,
                             track_proximity_cache: Dict,
                             dynamic: bool = None) -> None:
    """Compute and register the field under the reserved cache key (no-op
    when disabled or no zones). With KICAD_PLANE_FRAGILITY_DYNAMIC on (the
    default), also arm the #466 incremental field on `config` so the
    commit/rip/restore hooks keep it current as in-run copper lands.

    Always leaves `config._plane_fragility_geometry` set (#831) -- the
    `_geometry` record of which copper the field came from -- so
    `batch_route`'s JSON summary can disclose an outline fallback, and
    above all a MACHINE-DEPENDENT one, to whatever grades the run. Set even
    when the field is empty, so a summary never has to guess between "no
    zones" and "nobody recorded it".

    `dynamic` False registers the static field whatever the environment says,
    for an engine with no commit hooks to keep a dynamic one current."""
    if getattr(config, 'quick', 0) >= 2:
        # --quick 2, the seed judge: no field, as with COST=0 -- it steers
        # tracks off the pours' edges, polish a placement ranking never reads.
        config._plane_fragility_geometry = _geometry('none', why='--quick 2')
        return
    if dynamic is None:
        dynamic = os.environ.get('KICAD_PLANE_FRAGILITY_DYNAMIC', '1') != '0'
    cells, states, geometry, rows_by_net = _compute_cells_and_states(
        pcb_data, config, want_states=dynamic)
    config._plane_fragility_geometry = geometry
    if not len(cells):
        return
    _publish_by_net(track_proximity_cache, rows_by_net)
    n_zones = len({(z.layer, z.net_id) for z in pcb_data.zones})
    mode = 'static'
    if dynamic and states:
        try:
            width_mm = float(os.environ.get('KICAD_PLANE_FRAGILITY_WIDTH',
                                            '2.0') or 2.0)
        except ValueError:
            width_mm = 2.0
        coord = GridCoord(config.grid_step)
        depth = max(1, int(round(width_mm / config.grid_step)))
        config._fragility_field = FragilityField(
            states, coord, depth, config.cell_cost(fragility_cost_mm()),
            carve_r_mm=config.clearance, cache=track_proximity_cache)
        mode = 'DYNAMIC #466 (=0 via KICAD_PLANE_FRAGILITY_DYNAMIC reverts)'
    print(f"Plane fragility field: {len(cells)} cells near the edges of "
          f"{n_zones} pour(s) (KICAD_PLANE_FRAGILITY_COST="
          f"{fragility_cost_mm()}mm-equiv, {mode})")
