"""#1843: route at the clearance a rule area sets.

A `.kicad_dru` clearance rule whose condition is one rule-area predicate
(`A.insideArea('ROOM')`, `intersectsArea`) binds a pair when either ITEM's
copper intersects the area on the layer the pair is on, and its value
REPLACES the class value (kicad-cli 10.0.6, probe boards): a track partly
inside the area is bound along its whole length, a track that stops short of
it (round cap included) is not, and a via in an area drawn on F.Cu only is
bound against F.Cu copper only. `design_rules.AreaIndex` grades the same way.

The obstacle map prices a keep-out per obstacle, not per position, so the
rule is honoured by COMPOSING two stamps of everything:

  * outside the area, the stamp at the class values, as without the rule;
  * inside it, the stamp at the rule's value.

A track cell is inside on the layers the area is drawn on; a via cell is
inside where the area covers every copper layer of the board. Around an area
whose rule is ABOVE the run's base clearance (a TIGHT area) a ring keeps both
stamps, wide enough to hold every item the run can lay that touches the area
at the rule's value; laid copper (pads, input tracks and vias) whose shape
touches a tight area is held at the rule's value along its whole extent (the
ring is widened around it on its layers).

The run's own tracks are SPLIT where they leave a tight area's split zone
(`split_reach` beyond the area: half the widest track the run draws plus
`SPLIT_MARGIN`), so the piece outside is an item of its own that KiCad does
not bind (`split_segments_at_zones`, run at the start and end of the cleanup
pipeline and once more on the board a route run ships). The cleanup passes
price each pair through `pair_excess`: the region an item binds, by the same
reading, own copper and foreign copper alike.

Every add and every remove of a keep-out goes through the same filter
(`outside` / `inside`), so the map's reference counts balance exactly as they
do without a rule.

A rule conditioned on a part's COURTYARD (`A.insideCourtyard('U1')`, the
usual way a board states its fan-out sizes under one part) binds the same
way -- an item whose copper overlaps the courtyard, whatever its layer
(`design_rules.CourtyardIndex`) -- so each courtyard such a rule names is a
region here too (`courtyard_eligible`), on the layers the rule's own clause
leaves.

Every keep-out row goes through the filter once per side, so it reads its
answer off a table (`_KeptTable`: `_classify` for every grid cell the masks
cover, built once per grid step, side and layer list) and keeps a span of
cells whole wherever the whole span is on one side.

A region's `track_width` rule is a window. Where its width is below the
run's, a track may neck to it (`narrow_tracks`); where its MINIMUM is above
a width the run draws, the region's keep-outs reserve the wider track, out
to the ring a tight region keeps, and a track of the run is drawn at the
minimum inside the region's split zone (`raise_tracks`, and
`raised_run_copper` for the copper laid without the per-route pass).
"""

from dataclasses import replace
from functools import wraps
import copy as _copy
import inspect
import math
import time
from typing import Dict, List, Optional

import numpy as np

#: how far past a tight area's edge a run's track is split, beyond its half
#: width: the piece outside then stops this far short of the area, round cap
#: included, so KiCad does not read it as in the area
SPLIT_MARGIN = 0.01
#: no split leaves a piece shorter than this
MIN_PIECE = 1e-3

# method name -> (row kind, index of the row argument)
_ROW_METHODS = {}
for _n in ('add_blocked_cells_batch', 'remove_blocked_cells_batch',
           'add_static_blocked_cells_batch'):
    _ROW_METHODS[_n] = ('cells', 0)
for _n in ('add_blocked_cell_spans_batch', 'remove_blocked_cell_spans_batch',
           'add_static_blocked_cell_spans_batch'):
    _ROW_METHODS[_n] = ('cell_spans', 0)
for _n in ('add_blocked_vias_batch', 'remove_blocked_vias_batch',
           'add_blocked_vias_small_batch', 'remove_blocked_vias_small_batch',
           'add_static_blocked_vias_batch'):
    _ROW_METHODS[_n] = ('vias', 0)
for _n in ('add_blocked_vias_rung_batch', 'remove_blocked_vias_rung_batch'):
    _ROW_METHODS[_n] = ('vias', 1)
for _n in ('add_blocked_via_spans_batch', 'remove_blocked_via_spans_batch',
           'add_static_blocked_via_spans_batch'):
    _ROW_METHODS[_n] = ('via_spans', 0)
# one cell / one via: (kind, index of gx)
_POINT_METHODS = {
    'add_blocked_cell': ('cell', 0), 'add_static_blocked_cell': ('cell', 0),
    'add_blocked_via': ('via', 0), 'add_static_blocked_via': ('via', 0),
    'add_blocked_via_small': ('via', 0), 'remove_blocked_via_small': ('via', 0),
    'add_blocked_via_rung': ('via', 1), 'remove_blocked_via_rung': ('via', 1),
}
# what a sub-build may ask the parent's map; every other call it makes
# (cost fields, zones, source/target cells) goes to a map of its own
_QUERY_PREFIXES = ('is_', 'get_', 'blocked_', 'rung_', 'segment_blocked',
                   'open_via', 'populated')


_ANNOUNCED = set()


class Region:
    """One rule area the router honours: ``value`` the clearance its rule
    sets (None: the class values stay), ``width`` the track width (None: the
    run's), ``min_width`` the least track width its rule allows where that
    is above a width the run draws (None: no track is widened there).
    ``ring`` > 0 marks a TIGHT region (its clearance is above the run's base
    clearance) -- or, with ``width_ring``, one held only for its
    ``min_width``: its keep-outs reserve the wider track out to the ring and
    the run's tracks are split at its zone, but its clearance is read as a
    relaxing region's is. ``courtyard``: the region is a part's courtyard (a
    rule conditioned on `A.insideCourtyard('REF')`), not a drawn rule area.
    ``rule_min_width``: the minimum behind ``min_width`` as the rules file
    says it, before the fab floor raised it (`part_rule_width_minimum`)."""
    __slots__ = ('rule', 'area', 'value', 'polygon', 'layers', 'ring', 'width', 'order',
                 'width_order', 'zone', 'bounds', 'min_width', 'courtyard', 'width_ring',
                 'names', 'parts', 'rule_min_width', 'pairwise')

    def __init__(self, rule, area, value, polygon, layers, ring, width=None, order=0,
                 courtyard=False):
        self.rule, self.area, self.value = rule, area, value
        self.polygon, self.layers, self.ring = polygon, layers, ring
        self.width = width
        self.min_width = None
        self.rule_min_width = None
        self.width_ring = False
        self.courtyard = courtyard
        self.pairwise = False
        self.names = (area,)      # the areas / courtyards it is made of
        self.parts = ((area, rule, polygon),)   # ... each with its rule and outline
        self.order = order        # the clearance rule's position in the file
        self.width_order = order  # the track_width rule's position in the file
        self.zone = None          # the split zone (tight regions)
        self.bounds = polygon.bounds

    @property
    def tight(self) -> bool:
        return self.ring > 0 and not self.width_ring

    @property
    def where(self) -> str:
        """The region as a message names it."""
        return _where(self.names, self.courtyard)


#: `_KeptTable` is built up to this many entries (grid cells of the masks'
#: bounding box x (layers + 1): three bytes each with the running sums, so
#: 48 MB); a board past it is classified row by row
KEPT_TABLE_MAX = 16_000_000
#: ... and this many tables are held per board (grid step, side, layer
#: list), the least recently read dropped first
KEPT_TABLES = 8


class _KeptTable:
    """`AreaClearance._classify` for every grid cell of the masks' bounding
    box: ``cells[layer, gx - x0, gy - y0]`` and ``vias[gx - x0, gy - y0]``,
    with their running sums along y, so a row is one read and a span of
    cells one subtraction. A cell outside the box is outside every mask:
    kept on the outside of the composition, dropped for a region."""

    def __init__(self, x0, y0, cells, vias):
        self.x0, self.y0 = x0, y0
        self.cells, self.vias = cells, vias
        ny = vias.shape[1]
        dt = np.uint16 if ny < 65535 else np.int32
        self.cells_sum = np.zeros(cells.shape[:2] + (ny + 1,), dtype=dt)
        np.cumsum(cells, axis=2, dtype=dt, out=self.cells_sum[:, :, 1:])
        self.vias_sum = np.zeros((vias.shape[0], ny + 1), dtype=dt)
        np.cumsum(vias, axis=1, dtype=dt, out=self.vias_sum[:, 1:])

    def read(self, gx, gy, layer_idx, outside: bool) -> np.ndarray:
        """Per row: is it kept? ``outside``: the answer off the table."""
        ix = np.asarray(gx, dtype=np.int64) - self.x0
        iy = np.asarray(gy, dtype=np.int64) - self.y0
        nx, ny = self.vias.shape
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        if layer_idx is None:
            if ok.all():
                return self.vias[ix, iy]
            out = np.full(len(ix), outside, dtype=bool)
            out[ok] = self.vias[ix[ok], iy[ok]]
            return out
        lay = np.asarray(layer_idx)
        if ok.all():
            return self.cells[lay, ix, iy]
        out = np.full(len(ix), outside, dtype=bool)
        out[ok] = self.cells[lay[ok], ix[ok], iy[ok]]
        return out

    def spans(self, spans, layer_idx, outside: bool):
        """(kept whole, cut) per span (gx, gy0, gy1): every cell of it is
        kept, or only some are. A span with no cell is neither."""
        ix = spans[:, 0].astype(np.int64) - self.x0
        y0 = spans[:, 1].astype(np.int64)
        y1 = spans[:, 2].astype(np.int64)
        length = y1 - y0 + 1
        nx, ny = self.vias.shape
        lo = np.maximum(y0 - self.y0, 0)
        hi = np.minimum(y1 - self.y0, ny - 1)
        on = (length > 0) & (ix >= 0) & (ix < nx) & (lo <= hi)
        kept = np.zeros(len(spans), dtype=np.int64)
        inside = np.zeros(len(spans), dtype=np.int64)
        if on.any():
            x, a, b = ix[on], lo[on], hi[on] + 1
            if layer_idx is None:
                kept[on] = (self.vias_sum[x, b].astype(np.int64) - self.vias_sum[x, a])
            else:
                lay = np.asarray(layer_idx)[on]
                kept[on] = (self.cells_sum[lay, x, b].astype(np.int64)
                            - self.cells_sum[lay, x, a])
            inside[on] = b - a
        if outside:
            kept += length - inside
        whole = (length > 0) & (kept == length)
        return whole, (length > 0) & (kept > 0) & ~whole


def _where(names, courtyard: bool) -> str:
    """Regions as a message names them: "rule area 'ROOM'", "the courtyard
    of U1", "the courtyards of U1, U7"."""
    names = list(dict.fromkeys(names))
    if not courtyard:
        return "rule area " + ', '.join(f"'{n}'" for n in names)
    head = 'courtyard of '
    if len(names) > 1 and all(n.startswith(head) for n in names):
        return "the courtyards of " + ', '.join(n[len(head):] for n in names)
    return ', '.join(f"the {n}" for n in names)


class AreaClearance:
    """The board's area-scoped clearance rules, as the obstacle map reads
    them. ``regions`` are in the file order of their clearance rule (a
    width-only region first; a width reads ``width_order``): where two overlap, the later one
    owns the cell, as KiCad's last matching rule does, and a tight region's
    ring keeps its stamp over an earlier region's core.

    ``split_reach``: the distance from a tight area within which a run's
    track piece is read as in it (and beyond which a track is split off).
    ``extensions``: {region index: {layer: shape}} -- the laid copper on that
    layer that touches the tight region, grown by the rule's reach; the ring
    of the region covers it, so that copper is held at the rule's value along
    its whole extent."""

    def __init__(self, regions: List[Region], copper_layers, skipped=(),
                 layer_orders=None, split_reach: float = 0.0, extensions=None,
                 via_reach: float = 0.0):
        self.regions = list(regions)
        self.copper = list(copper_layers)
        self.skipped = list(skipped)
        #: {layer: file position of the rule its layer clearance comes from}
        self.layer_orders = dict(layer_orders or {})
        self.split_reach = float(split_reach)
        #: a via within this of a tight area (its radius, plus the margin)
        #: touches it; no via of the run may straddle a tight area's edge
        self.via_reach = float(via_reach or split_reach)
        self.extensions = dict(extensions or {})
        for r in self.regions:
            if r.ring > 0:
                r.zone = r.polygon.buffer(self.split_reach)
        self._masks = {}
        self._kept_memo = {}
        self._later = {}
        self._rows = {}
        self._zones = None
        self._own_memo = {}
        self._item_memo = {}
        self._band = {}

    # ------------------------------------------------------------- masks
    def _region_masks(self, step: float):
        """Per region: (core, ring, {layer: ring with that layer's laid
        copper}, ring for via cells), each a raster or None."""
        key = round(float(step), 9)
        got = self._masks.get(key)
        if got is None:
            got = []
            for i, r in enumerate(self.regions):
                core = _raster(r.polygon, step)
                ring = ring_layers = ring_via = None
                ring_layers = {}
                if r.ring > 0:
                    shape = r.polygon.buffer(r.ring)
                    ring = _raster(shape, step)
                    ext = self.extensions.get(i) or {}
                    for lname, g in ext.items():
                        ring_layers[lname] = _raster(shape.union(g), step)
                    if ext:
                        from shapely.ops import unary_union
                        ring_via = _raster(unary_union([shape] + list(ext.values())), step)
                    else:
                        ring_via = ring
                got.append((core, ring, ring_layers, ring_via))
            self._masks[key] = got
        return got

    def _classify(self, step, gx, gy, layer_idx, layers, want: Optional[int]):
        """Rows kept: with ``want`` None the rows no region owns, else the
        rows region ``want`` owns plus the rows in its ring that no region
        LATER in the file owns. ``layer_idx`` None reads the rows as via
        cells.

        KiCad holds a pair at the last matching rule in file order, so a
        tight region's ring (and the laid copper it is widened over) keeps
        its stamp over an EARLIER region's core too: copper there that
        touches the later area is held at the later rule's value. Only a
        later region's core outranks the ring (a track there is in that
        area, whose rule comes last)."""
        n = len(gx)
        owner = np.full(n, -1, dtype=np.int32)
        masks = self._region_masks(step)
        for i, r in enumerate(self.regions):
            on = self._on_layers(r, layer_idx, layers, n, core=True)
            if on is None:
                continue
            hit = _lookup(masks[i][0], gx, gy)
            if on is not True:
                hit &= on
            owner[hit] = i
        if want is None:
            return owner < 0
        keep = owner == want
        _core, ring, ring_layers, ring_via = masks[want]
        if ring is not None:
            on = self._on_layers(self.regions[want], layer_idx, layers, n, core=False)
            if on is not None:
                if layer_idx is None:
                    hit = _lookup(ring_via, gx, gy)
                else:
                    hit = _lookup(ring, gx, gy)
                    for lname, m in ring_layers.items():
                        if lname not in layers:
                            continue
                        sel = np.asarray(layer_idx) == layers.index(lname)
                        if sel.any():
                            hit[sel] = _lookup(m, np.asarray(gx)[sel], np.asarray(gy)[sel])
                hit &= owner < want
                if on is not True:
                    hit &= on
                keep |= hit
        return keep

    def _on_layers(self, region, layer_idx, layers, n, core: bool):
        """True (every row), a row mask, or None (no row) for the rows on a
        layer ``region`` reads."""
        if layer_idx is None:                       # via cells
            if core:
                return True if set(self.copper) <= region.layers else None
            return True
        idx = [k for k, name in enumerate(layers) if name in region.layers]
        if not idx:
            return None
        if len(idx) == len(layers):
            return True
        # (a table read, not np.isin: this runs for every batch of rows a
        # build stamps, and was a seventh of a composed build)
        table = np.zeros(len(layers), dtype=bool)
        table[idx] = True
        return table[np.asarray(layer_idx)]

    # ----------------------------------------------------------- filters
    def keep(self, kind: str, rows, config, want: Optional[int]):
        """``rows`` of ``kind`` ('cells', 'cell_spans', 'vias', 'via_spans')
        cut down to one side of the composition. A span that lies on one
        side whole is kept or dropped whole; one a region's edge crosses is
        cut into the runs of cells on this side."""
        a = np.asarray(rows, dtype=np.int32)
        if a.size == 0:
            return a
        step, layers = config.grid_step, config.layers
        if kind == 'cells':
            a = a.reshape(-1, 3)
            return np.ascontiguousarray(
                a[self._kept(step, a[:, 0], a[:, 1], a[:, 2], layers, want)])
        if kind == 'vias':
            a = a.reshape(-1, 2)
            return np.ascontiguousarray(
                a[self._kept(step, a[:, 0], a[:, 1], None, layers, want)])
        width = 4 if kind == 'cell_spans' else 3
        a = a.reshape(-1, width)
        table = self._kept_table(step, layers, want)
        if table is not None:
            whole, mixed = table.spans(a, a[:, 3] if width == 4 else None, want is None)
            far, cut = a[whole], a[mixed]
        else:
            near = self._spans_near(step, a, want)
            far = a[~near] if want is None else a[:0]
            cut = a[near]
        if len(cut) == 0:
            return np.ascontiguousarray(far)
        lo = cut[:, 1].astype(np.int64)
        counts = np.maximum(cut[:, 2].astype(np.int64) - lo + 1, 0)
        total = int(counts.sum())
        if total == 0:
            return np.ascontiguousarray(far)
        starts = np.zeros(len(counts), dtype=np.int64)
        np.cumsum(counts[:-1], out=starts[1:])
        span = np.repeat(np.arange(len(counts), dtype=np.int64), counts)
        gx = np.repeat(cut[:, 0], counts)
        gy = (np.repeat(lo, counts)
              + (np.arange(total, dtype=np.int64) - np.repeat(starts, counts))).astype(np.int32)
        lay = np.repeat(cut[:, 3], counts) if width == 4 else None
        k = self._kept(step, gx, gy, lay, layers, want)
        # the runs of kept cells along each span: a cell opens one when the
        # cell before it (of the same span) is not kept, and closes one when
        # the cell after it is not
        same = span[1:] == span[:-1]
        opens, closes = k.copy(), k.copy()
        opens[1:] &= ~(k[:-1] & same)
        closes[:-1] &= ~(k[1:] & same)
        out = np.empty((int(opens.sum()), width), dtype=np.int32)
        out[:, 0] = gx[opens]
        out[:, 1] = gy[opens]
        out[:, 2] = gy[closes]
        if width == 4:
            out[:, 3] = lay[opens]
        return np.ascontiguousarray(np.concatenate([far, out]) if len(far) else out)

    def _kept(self, step, gx, gy, layer_idx, layers, want: Optional[int]):
        """`_classify`, read off the answer table where there is one."""
        table = self._kept_table(step, layers, want)
        if table is None:
            return self._classify(step, gx, gy, layer_idx, layers, want)
        return table.read(gx, gy, layer_idx, want is None)

    def _kept_table(self, step, layers, want: Optional[int]) -> Optional['_KeptTable']:
        """`_classify` for every grid cell the masks cover, per layer of
        ``layers`` and for via cells, built once per grid step, side and
        layer list (`_KeptTable`); None past `KEPT_TABLE_MAX` entries, where
        every batch is classified row by row. A build stamps thousands of
        batches of rows and each walked the regions and their masks: on a
        board whose rescue rebuilds a window map per attempt, that walk was
        two fifths of the route step."""
        key = (round(float(step), 9), want, tuple(layers))
        if key in self._kept_memo:
            table = self._kept_memo.pop(key)        # read last: kept longest
            self._kept_memo[key] = table
            return table
        boxes = []
        for core, ring, ring_layers, ring_via in self._region_masks(step):
            for m in [core, ring, ring_via] + list(ring_layers.values()):
                if m is not None:
                    boxes.append((m[0], m[1], m[0] + m[2].shape[0], m[1] + m[2].shape[1]))
        table = None
        if boxes:
            x0, y0 = min(b[0] for b in boxes), min(b[1] for b in boxes)
            nx, ny = max(b[2] for b in boxes) - x0, max(b[3] for b in boxes) - y0
            if nx * ny * (len(layers) + 1) <= KEPT_TABLE_MAX:
                cells = np.empty((len(layers), nx, ny), dtype=bool)
                vias = np.empty((nx, ny), dtype=bool)
                cols = max(1, 1_000_000 // max(1, ny))        # a million cells at a time
                ys = np.arange(y0, y0 + ny, dtype=np.int32)
                for c in range(0, nx, cols):
                    w = min(cols, nx - c)
                    gx = np.repeat(np.arange(x0 + c, x0 + c + w, dtype=np.int32), ny)
                    gy = np.tile(ys, w)
                    for k in range(len(layers)):
                        cells[k, c:c + w] = self._classify(
                            step, gx, gy, np.full(len(gx), k, dtype=np.int32), layers,
                            want).reshape(w, ny)
                    vias[c:c + w] = self._classify(step, gx, gy, None, layers,
                                                   want).reshape(w, ny)
                table = _KeptTable(x0, y0, cells, vias)
        while len(self._kept_memo) >= KEPT_TABLES:
            self._kept_memo.pop(next(iter(self._kept_memo)))
        self._kept_memo[key] = table
        return table

    def _spans_near(self, step, spans, want):
        """Spans that reach the bounding box of a region's mask."""
        near = np.zeros(len(spans), dtype=bool)
        masks = self._region_masks(step)
        for i, (core, ring, ring_layers, ring_via) in enumerate(masks):
            ms = [core]
            if want is None or want == i:
                ms += [ring, ring_via] + list(ring_layers.values())
            for m in ms:
                if m is None:
                    continue
                gx0, gy0, arr = m
                near |= ((spans[:, 0] >= gx0) & (spans[:, 0] < gx0 + arr.shape[0])
                         & (spans[:, 2] >= gy0) & (spans[:, 1] < gy0 + arr.shape[1]))
        return near

    def keep_point(self, kind: str, gx, gy, layer, config, want) -> bool:
        lay = None if kind == 'via' else np.array([layer], dtype=np.int32)
        return bool(self._classify(config.grid_step, np.array([gx], dtype=np.int32),
                                   np.array([gy], dtype=np.int32), lay,
                                   config.layers, want)[0])

    # ----------------------------------------------------------- configs
    def outside_config(self, config):
        """``config`` as the stamp outside the areas reads it."""
        return replace(config, area_clearance=None)

    def region_config(self, config, want: int):
        """``config`` as the stamp inside region ``want`` reads it: the
        rule's clearance in place of every class value and of every rule
        BEFORE it in the file, and the room's track width where it is
        narrower than the run's. KiCad's last matching rule wins, so a layer
        rule or a class/net-scoped rule that comes after the area's still
        replaces it for what it binds; the track-to-track raises stay as
        they are (they only widen)."""
        r = self.regions[want]
        cfg = replace(config, area_clearance=None)
        if r.value is not None:
            layers = {l: v for l, v in (config.layer_clearances or {}).items()
                      if self.layer_orders.get(l, -1) > r.order}
            cfg = replace(cfg, clearance=r.value,
                          net_clearances={}, net_clearance_floor=None,
                          layer_clearances=layers,
                          scoped_clearance=self._scoped_after(config, r.order))
        if r.width is not None and r.width < cfg.track_width:
            cfg = replace(cfg, track_width=r.width)
        if r.min_width is not None:
            # a track of the run is drawn at the rule's minimum there
            # (`raise_tracks`), so the keep-outs reserve that width
            if r.min_width > cfg.track_width:
                cfg = replace(cfg, track_width=r.min_width)
            lw = {l: (r.min_width if l in r.layers and w < r.min_width else w)
                  for l, w in (cfg.layer_widths or {}).items()}
            if lw != (cfg.layer_widths or {}):
                cfg = replace(cfg, layer_widths=lw)
        return cfg

    def _scoped_after(self, config, order: int):
        """The scoped channel of ``config`` cut down to the rules after file
        position ``order``, or None when none is."""
        inst = getattr(config, 'scoped_clearance', None)
        if inst is None:
            return None
        got = self._later.get((id(inst), order))
        if got is not None and got[0] is inst:
            return got[1]
        later = None
        try:
            from kicad_dru import ScopedClearanceInstall, ScopedClearanceRules
            rules = [x for x in inst.sc.rules if x.order > order]
            if rules:
                later = ScopedClearanceInstall(
                    ScopedClearanceRules(inst.sc.dr, rules, inst.sc.layer_orders),
                    inst.reps, {}, inst.fab_floor)
        except Exception:                                       # noqa: BLE001
            later = inst      # unreadable: keep every scoped rule (the wider side)
        self._later[(id(inst), order)] = (inst, later)
        return later

    def min_width(self, layer: str) -> Optional[float]:
        """The narrowest room track width on ``layer``, or None."""
        ws = [r.width for r in self.regions if r.width is not None and layer in r.layers]
        return min(ws) if ws else None

    def via_band_cells(self, step: float) -> np.ndarray:
        """(N, 2) via grid cells whose via would straddle a tight area's edge
        (its centre within `via_reach` of the edge, on either side). The run
        places no via there: a via is then wholly inside a tight area or
        clear of it, so its copper never reaches past the ring."""
        key = round(float(step), 9)
        got = self._band.get(key)
        if got is None:
            parts = []
            for r in self.regions:
                if not r.tight:
                    continue
                b = self.via_reach + step / 2.0
                band = r.polygon.buffer(b).difference(r.polygon.buffer(-b))
                if band.is_empty:
                    continue
                gx0, gy0, arr = _raster(band, step)
                ix, iy = np.nonzero(arr)
                parts.append(np.column_stack([ix + gx0, iy + gy0]).astype(np.int32))
            got = (np.unique(np.concatenate(parts), axis=0) if parts
                   else np.empty((0, 2), dtype=np.int32))
            self._band[key] = np.ascontiguousarray(got)
        return got

    # ------------------------------------------------ nearness (speed)
    def influence_bounds(self, i):
        """The bounding box of every grid row region ``i`` keeps (its area,
        ring and the laid copper its ring is widened over)."""
        r = self.regions[i]
        x0, y0, x1, y1 = r.bounds
        g = r.ring
        x0, y0, x1, y1 = x0 - g, y0 - g, x1 + g, y1 + g
        for shape in (self.extensions.get(i) or {}).values():
            a, b, c, d = shape.bounds
            x0, y0, x1, y1 = min(x0, a), min(y0, b), max(x1, c), max(y1, d)
        return x0, y0, x1, y1

    def stamp_reach(self, config, extra_clearance=0.0) -> float:
        """A bound on how far a keep-out row reaches past the copper it is
        stamped for, at any value a region or class sets."""
        vals = [float(config.clearance)] + [r.value for r in self.regions
                                            if r.value is not None]
        vals += [float(v) for v in (getattr(config, 'net_clearances', None) or {}).values()]
        vals += [float(v) for v in (getattr(config, 'layer_clearances', None) or {}).values()]
        tw, vs = _run_sizes(config)
        return max(vals) + 2.0 * max(tw, vs) + float(extra_clearance or 0.0) + 1.0

    @staticmethod
    def net_bounds(pcb_data, net_id):
        """The bounding box of a net's pads, tracks and vias, or None."""
        xs, ys = [], []
        for p in (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id, ()):
            hx = max(p.size_x, p.size_y) / 2.0
            xs += [p.global_x - hx, p.global_x + hx]
            ys += [p.global_y - hx, p.global_y + hx]
        for sg in getattr(pcb_data, 'segments', None) or ():
            if sg.net_id == net_id:
                hw = sg.width / 2.0
                xs += [min(sg.start_x, sg.end_x) - hw, max(sg.start_x, sg.end_x) + hw]
                ys += [min(sg.start_y, sg.end_y) - hw, max(sg.start_y, sg.end_y) + hw]
        for v in getattr(pcb_data, 'vias', None) or ():
            if v.net_id == net_id:
                xs += [v.x - v.size / 2.0, v.x + v.size / 2.0]
                ys += [v.y - v.size / 2.0, v.y + v.size / 2.0]
        if not xs:
            return None
        return min(xs), min(ys), max(xs), max(ys)

    def regions_near(self, bounds, margin) -> set:
        """The regions whose rows a stamp of copper inside ``bounds``, reaching
        ``margin`` past it, can touch. ``bounds`` None: every region."""
        if bounds is None:
            return set(range(len(self.regions)))
        x0, y0, x1, y1 = bounds
        out = set()
        for i in range(len(self.regions)):
            a, b, c, d = self.influence_bounds(i)
            if not (x1 + margin < a or x0 - margin > c or y1 + margin < b or y0 - margin > d):
                out.add(i)
        return out

    # ------------------------------------------------- the item reading
    # One reading of "the region an item binds", shared by every pass that
    # prices a pair after routing. It errs to the safe side either way:
    #   * a TIGHT region binds own copper whose centreline comes within
    #     `split_reach` of the area (wider than KiCad's half-width test, so it
    #     binds everything KiCad binds), and foreign copper by KiCad's test;
    #   * a RELAXING region binds a track or via whose centreline meets the
    #     area, and a pad whose centre is inside it -- each a case KiCad binds
    #     (its test reads the copper's full width).
    def own_index(self, x1, y1, x2, y2, layer) -> int:
        """The last region binding the moving copper (a track on ``layer``,
        or a via probed as a zero-length one), or -1."""
        key = (x1, y1, x2, y2, layer)
        got = self._own_memo.get(key)
        if got is not None:
            return got
        if len(self._own_memo) > 200000:
            self._own_memo.clear()
        found = self._own_memo[key] = self._own_index(x1, y1, x2, y2, layer)
        return found

    def _own_index(self, x1, y1, x2, y2, layer) -> int:
        found = -1
        lo_x, hi_x = min(x1, x2), max(x1, x2)
        lo_y, hi_y = min(y1, y2), max(y1, y2)
        # a zero-length probe is a via: it touches within its own reach
        reach = self.via_reach if (x1, y1) == (x2, y2) else self.split_reach
        geom = None
        for i, r in enumerate(self.regions):
            if layer not in r.layers or r.value is None:
                continue
            bx0, by0, bx1, by1 = r.bounds
            d = reach if r.tight else 0.0
            if hi_x < bx0 - d or lo_x > bx1 + d or hi_y < by0 - d or lo_y > by1 + d:
                continue
            if geom is None:
                geom = _line(x1, y1, x2, y2)
            if r.tight:
                if r.polygon.distance(geom) < reach:
                    found = i
            elif r.polygon.intersects(geom):
                found = i
        return found

    def rows_index(self, kind: str, layer, arrays) -> np.ndarray:
        """The last region binding each foreign row (-1 for none) of one of
        the distance kernels' cached arrays: kind 'seg' (`_foreign_seg_arrays`:
        net, ax, ay, bx, by, half width -- vias folded in), 'pad'
        (`_foreign_pad_arrays`) or 'via' (`_foreign_via_arrays`). Cached on the
        identity of the arrays."""
        key = (kind, layer)
        got = self._rows.get(key)
        if got is not None and got[0] is arrays[0]:
            return got[1]
        if kind == 'seg':
            _n, ax, ay, bx, by, hw = arrays[:6]
        elif kind == 'via':
            _n, ax, ay, hw = arrays[:4]
            bx, by = ax, ay
        else:
            _n, ax, ay = arrays[0], arrays[1], arrays[2]
            bx, by = ax, ay
            ex, ey = arrays[8], arrays[9]
        out = self.index_arrays(kind, layer, ax, ay, bx, by,
                                None if kind == 'pad' else hw,
                                *((ex, ey) if kind == 'pad' else (None, None)))
        self._rows[key] = (arrays[0], out)
        return out

    def index_arrays(self, kind, layer, ax, ay, bx, by, hw=None, ex=None, ey=None):
        """`rows_index` over plain arrays, uncached: tracks (ax,ay)-(bx,by) of
        half width ``hw`` (kind 'seg' / 'via'), or pads centred at (ax, ay) of
        board-axis half extents ``ex``, ``ey`` (kind 'pad')."""
        ax, ay = np.asarray(ax, dtype=float), np.asarray(ay, dtype=float)
        bx, by = np.asarray(bx, dtype=float), np.asarray(by, dtype=float)
        n = len(ax)
        out = np.full(n, -1, dtype=np.int64)
        import shapely
        for i, r in enumerate(self.regions):
            if layer not in r.layers or n == 0 or r.value is None:
                continue
            x0, y0, x1, y1 = r.bounds
            if kind == 'pad':
                cand = ((ax + ex >= x0) & (ax - ex <= x1) & (ay + ey >= y0) & (ay - ey <= y1))
            else:
                cand = ((np.maximum(ax, bx) + hw >= x0) & (np.minimum(ax, bx) - hw <= x1)
                        & (np.maximum(ay, by) + hw >= y0) & (np.minimum(ay, by) - hw <= y1))
            idx = np.nonzero(cand)[0]
            if not idx.size:
                continue
            if kind == 'pad':
                if r.tight:      # the pad's bounding box touches it (a superset)
                    g = shapely.box(ax[idx] - ex[idx], ay[idx] - ey[idx],
                                    ax[idx] + ex[idx], ay[idx] + ey[idx])
                    hit = shapely.intersects(r.polygon, g)
                else:            # its centre is inside (a subset)
                    hit = shapely.covers(r.polygon, shapely.points(ax[idx], ay[idx]))
            else:
                g = _lines(ax[idx], ay[idx], bx[idx], by[idx])
                if r.tight:
                    hit = shapely.distance(r.polygon, g) < hw[idx] - 1e-9
                else:
                    hit = shapely.intersects(r.polygon, g)
            out[idx[hit]] = i
        return out

    def item_index(self, x1, y1, x2, y2, hw, layer) -> int:
        """`rows_index` for one foreign track (or via: a zero-length one,
        ``hw`` its radius) of half width ``hw`` on ``layer``."""
        key = (x1, y1, x2, y2, hw, layer)
        got = self._item_memo.get(key)
        if got is not None:
            return got
        if len(self._item_memo) > 200000:
            self._item_memo.clear()
        found = self._item_memo[key] = self._item_index(x1, y1, x2, y2, hw, layer)
        return found

    def _item_index(self, x1, y1, x2, y2, hw, layer) -> int:
        found = -1
        geom = None
        for i, r in enumerate(self.regions):
            if layer not in r.layers or r.value is None:
                continue
            bx0, by0, bx1, by1 = r.bounds
            if (max(x1, x2) + hw < bx0 or min(x1, x2) - hw > bx1
                    or max(y1, y2) + hw < by0 or min(y1, y2) - hw > by1):
                continue
            if geom is None:
                geom = _line(x1, y1, x2, y2)
            if (r.polygon.distance(geom) < hw - 1e-9) if r.tight else r.polygon.intersects(geom):
                found = i
        return found

    def pair_value(self, own: int, row: int, default: float, layer) -> float:
        """`pair_excess` for one pair, as a clearance: the region's value
        where one binds it, else ``default``."""
        i = max(own, row)
        if i < 0:
            return default
        r = self.regions[i]
        if self.layer_orders.get(layer, -1) > r.order:
            return default
        return r.value

    def pad_index(self, pad, layer) -> int:
        """`rows_index` for one pad (a custom pad the kernels measure apart)."""
        from shapely.geometry import Point, box
        found = -1
        hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
        if getattr(pad, 'rect_rotation', 0.0):
            hx = hy = math.hypot(hx, hy)
        for i, r in enumerate(self.regions):
            if layer not in r.layers or r.value is None:
                continue
            if r.tight:
                if r.polygon.intersects(box(pad.global_x - hx, pad.global_y - hy,
                                            pad.global_x + hx, pad.global_y + hy)):
                    found = i
            elif r.polygon.covers(Point(pad.global_x, pad.global_y)):
                found = i
        return found

    def pair_excess(self, own: int, rows, base: float, layer) -> np.ndarray:
        """Per foreign row, the clearance the pair is held to minus ``base``
        where a region binds it (own copper or the row), else NaN. ``rows``
        is a `rows_index` slice. A layer rule later in the file than the
        region's rule replaces it there (NaN: the caller's own value)."""
        rows = np.asarray(rows)
        pair = np.maximum(rows, own)
        out = np.full(len(rows), np.nan)
        lo = self.layer_orders.get(layer, -1)
        for i in np.unique(pair[pair >= 0]):
            r = self.regions[int(i)]
            if lo > r.order:
                continue
            out[pair == i] = r.value - base
        return out

    def order_of(self, idx) -> np.ndarray:
        """The file position of each region index (-1 where none)."""
        idx = np.asarray(idx)
        orders = np.array([r.order for r in self.regions] + [-1])
        return orders[np.where(idx >= 0, idx, len(self.regions))]

    def region_of_segment(self, x1, y1, x2, y2, layer, width=0.0,
                          kind: str = 'any') -> Optional[int]:
        """The region whose rule binds a track by KiCad's reading (its
        copper intersects the area), the last one in the file, or None.
        ``kind`` 'clearance' / 'width' reads only the regions that set one."""
        geom = _line(x1, y1, x2, y2)
        found = None
        for i, r in enumerate(self.regions):
            if kind == 'clearance' and r.value is None:
                continue
            if kind == 'width' and r.width is None:
                continue
            if layer in r.layers and r.polygon.distance(geom) < width / 2.0 + 1e-9:
                # the list is in CLEARANCE-rule order; a width reads its own
                if (kind != 'width' or found is None
                        or r.width_order >= self.regions[found].width_order):
                    found = i
        return found

    def segment_clearance(self, seg, default: float) -> float:
        i = self.region_of_segment(seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                                   seg.layer, float(getattr(seg, 'width', 0.0) or 0.0),
                                   kind='clearance')
        return default if i is None else self.regions[i].value

    def drawn_sizes(self, x1, y1, x2, y2, layer, clearance: float, width: float):
        """(clearance, width) a track laid outside the search -- a cleanup
        pass's shortcut -- is checked at where a region will draw it wider:
        ``width`` raised to the track_width minimum of a region whose split
        zone the track meets (`raised_run_copper` draws its piece there at
        the minimum once the pass has run), and ``clearance`` raised by half
        of that gain, for a neighbour in the region that is still to be
        drawn at the minimum too. The values as given away from every such
        region. (A region's CLEARANCE is the pass's own to hold, pair by
        pair.)"""
        w, geom = width, None
        for r in self.regions:
            if (r.min_width is None or r.zone is None or layer not in r.layers
                    or r.min_width <= w + 1e-9):
                continue
            b = r.zone.bounds
            if (max(x1, x2) < b[0] or min(x1, x2) > b[2]
                    or max(y1, y2) < b[1] or min(y1, y2) > b[3]):
                continue
            if geom is None:
                geom = _line(x1, y1, x2, y2)
            if r.zone.intersects(geom):
                w = r.min_width
        if w > width:
            return clearance + (w - width) / 2.0, w
        return clearance, width

    def via_clearance(self, via, default: float) -> float:
        """The clearance a via is held to: a region's where its disc meets
        the area on a layer the area is drawn on, else ``default`` (the
        largest such value: a via is in the area on each of those layers)."""
        from shapely.geometry import Point
        disc = Point(via.x, via.y).buffer(float(getattr(via, 'size', 0.0) or 0.0) / 2.0)
        found = None
        for r in self.regions:
            if r.value is not None and r.polygon.intersects(disc):
                found = r.value if found is None else max(found, r.value)
        return default if found is None else found

    # -------------------------------------------------------------- split
    def split_zones(self) -> Dict[str, object]:
        """{layer: the union of the tight regions' split zones on it}: where a
        run's track is split so its piece outside is not in the area."""
        if self._zones is None:
            from shapely.ops import unary_union
            by = {}
            for r in self.regions:
                if r.zone is None:
                    continue
                for l in r.layers:
                    by.setdefault(l, []).append(r.zone)
            self._zones = {l: unary_union(g) for l, g in by.items()}
        return self._zones

    def outside(self, obstacles, config):
        return _FilterProxy(obstacles, self, config, None, None)

    def inside(self, obstacles, config, want: int, other=None):
        return _FilterProxy(obstacles, self, config, want, other)


def _line(x1, y1, x2, y2):
    from shapely.geometry import LineString, Point
    return Point(x1, y1) if (x1, y1) == (x2, y2) else LineString([(x1, y1), (x2, y2)])


def _lines(ax, ay, bx, by):
    import shapely
    coords = np.stack([np.stack([ax, ay], axis=1), np.stack([bx, by], axis=1)], axis=1)
    out = shapely.linestrings(coords)
    pt = (ax == bx) & (ay == by)
    if pt.any():
        out[pt] = shapely.points(ax[pt], ay[pt])
    return out


def split_points(x1, y1, x2, y2, zone, min_piece: float = MIN_PIECE) -> List[float]:
    """The parameters t in (0, 1), sorted, where segment (x1,y1)-(x2,y2)
    crosses the boundary of ``zone`` (a shapely area), none closer than
    ``min_piece`` to an end or to each other."""
    seg_len = math.hypot(x2 - x1, y2 - y1)
    if seg_len <= 2 * min_piece or zone is None or zone.is_empty:
        return []
    from shapely.geometry import LineString
    line = LineString([(x1, y1), (x2, y2)])
    bx0, by0, bx1, by1 = zone.bounds
    if (max(x1, x2) < bx0 or min(x1, x2) > bx1 or max(y1, y2) < by0
            or min(y1, y2) > by1):
        return []
    hit = line.intersection(zone.boundary)
    if hit.is_empty:
        return []
    pts = []
    for g in getattr(hit, 'geoms', [hit]):
        pts.extend(g.coords)
    ts = sorted({min(1.0, max(0.0, ((px - x1) * (x2 - x1) + (py - y1) * (y2 - y1))
                                  / (seg_len * seg_len))) for px, py in pts})
    out = []
    for t in ts:
        if t * seg_len < min_piece or (1.0 - t) * seg_len < min_piece:
            continue
        if out and (t - out[-1]) * seg_len < min_piece:
            continue
        out.append(t)
    return out


def split_segment(seg, ts):
    """``seg`` cut at parameters ``ts`` (sorted), as copies in order; the
    pieces meet at bit-identical points, so their joints are exact."""
    if not ts:
        return [seg]
    x1, y1, x2, y2 = seg.start_x, seg.start_y, seg.end_x, seg.end_y
    verts = [(x1, y1)] + [(x1 + t * (x2 - x1), y1 + t * (y2 - y1)) for t in ts] + [(x2, y2)]
    out = []
    for (ax, ay), (bx, by) in zip(verts, verts[1:]):
        p = _copy.copy(seg)
        p.start_x, p.start_y, p.end_x, p.end_y = ax, ay, bx, by
        if hasattr(p, 'uuid'):
            p.uuid = ''
        for f in ('start_x_str', 'start_y_str', 'end_x_str', 'end_y_str'):
            if hasattr(p, f):
                setattr(p, f, '')
        out.append(p)
    return out


def split_segments_at_zones(segments, zones_by_layer, skip=None,
                            margin_of=None, min_piece: float = MIN_PIECE):
    """Split every segment where it crosses the boundary of its layer's zone
    (``zones_by_layer``: {layer: shapely area}). ``skip(seg)`` True leaves a
    segment whole; ``margin_of(seg)`` (optional) grows the zone for that
    segment by the given distance. Returns ``[(host, pieces), ...]`` for the
    segments that were split. Reusable by any pass that must keep a track's
    pieces on either side of an area apart (#1843)."""
    out = []
    for s in segments:
        zone = zones_by_layer.get(getattr(s, 'layer', None))
        if zone is None or getattr(s, 'graphic', False) or (skip is not None and skip(s)):
            continue
        if margin_of is not None:
            m = margin_of(s)
            if m > 0:
                zone = zone.buffer(m)
        ts = split_points(s.start_x, s.start_y, s.end_x, s.end_y, zone, min_piece)
        if ts:
            out.append((s, split_segment(s, ts)))
    return out


def split_run_copper(area, segments, skip=None):
    """`split_segments_at_zones` over the area's split zones: a track wider
    than the run's widest (2 x (split_reach - SPLIT_MARGIN)) is split at its
    own half width plus the margin instead."""
    zones = area.split_zones()
    if not zones:
        return []

    def _margin(s):
        return max(0.0, float(s.width) / 2.0 + SPLIT_MARGIN - area.split_reach)
    return split_segments_at_zones(segments, zones, skip=skip, margin_of=_margin)


def raised_run_copper(area, config, segments, pairs, net_id_of=None, board=None,
                      kept=None):
    """``pairs`` (`split_run_copper` of ``segments``: [(host, pieces)]) with
    every piece a region's track_width minimum binds drawn at it
    (`raise_pieces`), and a pair added for each whole track it widens. The
    copper a pass laid without the per-route width pass -- a coupled pair, a
    tap, a rescue -- is drawn inside the rule's window here. ``net_id_of``
    (segment -> the net id ``config`` knows it by) when the segments come
    from another parse of the board.

    That copper was laid with no search on a map whose keep-outs reserve the
    wider track, so with ``board`` -- the board ``segments`` stand on, in the
    net ids ``config`` reads -- a piece is drawn at the minimum only where it
    keeps, that wide, the clearance KiCad holds it to from every other net's
    copper, the other pieces widened with it (`_hold_clearance`). One that
    does not is drawn as it was and added to ``kept`` (a list, when given):
    a shortfall of the rule's minimum, for the caller to disclose. A graze
    KiCad grades is never traded for a width, and a width is never given up
    for one it does not (`_widen_fits`)."""
    if not any(r.min_width is not None for r in area.regions):
        return pairs
    split = {id(h): ps for h, ps in pairs}
    out, widened = [], []
    for s in segments:
        nid = s.net_id if net_id_of is None else net_id_of(s)
        base = run_base_width(config, nid, s.layer) if nid is not None else float(s.width)
        got, changed = [], False
        for p in split.get(id(s), [s]):
            w0 = float(p.width)
            ps = raise_pieces(area, p, base)
            changed = changed or ps is not None
            got.extend(ps if ps is not None else [p])
            # (raise_pieces draws new pieces: ``p`` and the host keep their width)
            widened += [(q, w0, s.net_id) for q in (ps or ()) if q.width > w0 + 1e-9]
        if changed or id(s) in split:
            out.append((s, got))
    if board is not None and widened:
        still = _hold_clearance(board, config, out, widened)
        if kept is not None:
            kept.extend(still)
        # (a track whose widening was all taken back, no split zone splitting
        # it and every piece of it at its width: as it was)
        back = {id(h) for h in _hosts_of(out, still)}
        out = [(s, ps) for s, ps in out
               if id(s) not in back or id(s) in split
               or any(abs(p.width - s.width) > 1e-9 for p in ps)]
    return out


def _hosts_of(out, pieces):
    """The hosts of ``out`` ([(host, pieces)]) one of ``pieces`` is a piece of."""
    ids = {id(p) for p in pieces}
    return [h for h, ps in out if any(id(p) in ids for p in ps)]


def _widen_fits(board, config, piece, net_id, hole) -> bool:
    """``piece``, at its width, keeps the clearance KiCad holds it to on
    ``board`` as KiCad grades it: from the other nets' pads, tracks and vias
    (`_terminal_room`, each pair priced through ``config``, a rule region's
    value where one binds it), the board edge and, by the copper-to-hole
    floor ``hole``, every foreign hole -- no shortfall KiCad's DRC reports
    (`net_queries.kicad_grades_shortfall`: in whole nm, beyond its epsilon).
    A shortfall inside the epsilon is no reason to ship the piece narrow:
    KiCad grades the narrow piece as a track_width error, and the wide one
    as nothing."""
    from single_ended_routing import _terminal_room
    from net_queries import kicad_grades_shortfall
    w = float(piece.width)
    own, d, edge_room, _sd = _terminal_room(piece, (), board, net_id, config)
    return not any(kicad_grades_shortfall(s) for s in (
        own - (d - w / 2.0), w / 2.0 - edge_room, -_hole_room(board, net_id, piece, hole)))


def _hold_clearance(board, config, out, widened) -> list:
    """The pieces `raised_run_copper` widened (``widened``: [(piece, its
    width before, net id)]) held to their clearance on ``board``: each is
    graded at the minimum with every piece of ``out`` laid as drawn (the
    others widened too), and one that does not keep its clearance is drawn
    at its width before. Then each of those is graded again, in turn, with
    the copper as it then stands -- the narrow ones that made it fail may
    have stayed narrow -- and widened where it now keeps it. Returns the
    pieces left narrow. ``board``'s copper is as it was after."""
    from obstacle_map import resolve_hole_clearance
    from single_ended_routing import fixed_copper
    hole = float(resolve_hole_clearance(board, config) or 0.0)
    pieces = {id(h): ps for h, ps in out}
    saved = board.segments
    board.segments = [p for x in saved for p in pieces.get(id(x), [x])]
    board._foreign_seg_arr_cache = None
    try:
        with fixed_copper(board):
            failed = [(p, w0, nid, float(p.width)) for p, w0, nid in widened
                      if not _widen_fits(board, config, p, nid, hole)]
        for p, w0, _nid, _wide in failed:
            p.width = w0
        board._foreign_seg_arr_cache = None
        still = []
        for p, w0, nid, wide in failed:
            p.width = wide
            board._foreign_seg_arr_cache = None
            if not _widen_fits(board, config, p, nid, hole):
                p.width = w0
                board._foreign_seg_arr_cache = None
                still.append(p)
        return still
    finally:
        board.segments = saved
        board._foreign_seg_arr_cache = None


def split_results(results, pcb_data, config, scope_net_ids=None) -> int:
    """Split the routed copper of ``results`` (their `new_segments`, which
    are the same objects as in ``pcb_data.segments``) at the tight areas'
    split zones, in both lists, and draw each piece a region's track_width
    minimum binds at it where it keeps its clearance that wide
    (`raised_run_copper`; one that would not is said on the console, and the
    run's census discloses it, `width_shortfall_census`). Locked and
    sense-held copper stays whole.
    Returns the number of tracks split or widened; 0 (and nothing touched)
    without a tight area."""
    area = getattr(config, 'area_clearance', None)
    if area is None or not area.split_zones():
        return 0
    try:
        from kicad_parser import is_immutable_copper
    except Exception:                                           # noqa: BLE001
        def is_immutable_copper(_s):
            return bool(getattr(_s, 'locked', False))
    scope = set(scope_net_ids) if scope_net_ids is not None else None
    segs = [s for r in results for s in (r.get('new_segments') or [])
            if (scope is None or s.net_id in scope)]
    pairs = split_run_copper(area, segs, skip=is_immutable_copper)
    kept = []
    pairs = raised_run_copper(area, config, segs, pairs, board=pcb_data, kept=kept)
    if kept:
        print(f"  {shortfall_line(len(kept))}")
    if not pairs:
        return 0
    pieces = {id(h): ps for h, ps in pairs}
    for r in results:
        if r.get('new_segments'):
            r['new_segments'] = [p for x in r['new_segments'] for p in pieces.get(id(x), [x])]
    pcb_data.segments = [p for x in pcb_data.segments for p in pieces.get(id(x), [x])]
    if hasattr(pcb_data, '_foreign_seg_arr_cache'):
        pcb_data._foreign_seg_arr_cache = None
    return len(pairs)


class _FilterProxy:
    """A map that keeps one side of the composition of every keep-out row
    added to or removed from it. ``other`` (a sub-build's own map) takes the
    calls that are not keep-out rows or questions about the map."""
    __slots__ = ('_real', '_area', '_config', '_want', '_other')

    def __init__(self, real, area, config, want, other):
        object.__setattr__(self, '_real', real)
        object.__setattr__(self, '_area', area)
        object.__setattr__(self, '_config', config)
        object.__setattr__(self, '_want', want)
        object.__setattr__(self, '_other', other)

    def __getattr__(self, name):
        spec = _ROW_METHODS.get(name)
        if spec is not None:
            kind, at = spec
            fn = getattr(self._real, name)

            def rows(*args):
                kept = self._area.keep(kind, args[at], self._config, self._want)
                if len(kept):
                    fn(*args[:at], kept, *args[at + 1:])
            return rows
        spec = _POINT_METHODS.get(name)
        if spec is not None:
            kind, at = spec
            fn = getattr(self._real, name)

            def point(*args):
                layer = args[at + 2] if kind == 'cell' else None
                if self._area.keep_point(kind, args[at], args[at + 1], layer,
                                         self._config, self._want):
                    fn(*args)
            return point
        if self._other is not None and not name.startswith(_QUERY_PREFIXES):
            return getattr(self._other, name)
        return getattr(self._real, name)


def _pairwise_regions(area) -> List[int]:
    return [i for i, r in enumerate(area.regions)
            if getattr(r, 'pairwise', False) and r.value is not None]


def copper_hits_region(obj, region) -> bool:
    """True when ``obj``'s copper overlaps ``region``'s outline."""
    from shapely.geometry import Point, LineString, box
    poly = region.polygon
    if poly is None or poly.is_empty or obj is None:
        return False
    if hasattr(obj, 'global_x') and hasattr(obj, 'size_x') and hasattr(obj, 'pad_number'):
        hx = float(getattr(obj, 'size_x', 0.0) or 0.0) / 2.0
        hy = float(getattr(obj, 'size_y', 0.0) or 0.0) / 2.0
        if getattr(obj, 'rect_rotation', 0.0):
            hx = hy = math.hypot(hx, hy)
        x, y = float(obj.global_x), float(obj.global_y)
        return bool(poly.intersects(box(x - hx, y - hy, x + hx, y + hy)))
    if hasattr(obj, 'start_x') and hasattr(obj, 'end_x'):
        geom = _line(obj.start_x, obj.start_y, obj.end_x, obj.end_y)
        hw = float(getattr(obj, 'width', 0.0) or 0.0) / 2.0
        return bool(poly.distance(geom) < hw + 1e-9)
    if hasattr(obj, 'x') and hasattr(obj, 'y') and hasattr(obj, 'size'):
        rad = float(getattr(obj, 'size', 0.0) or 0.0) / 2.0
        return bool(poly.intersects(Point(float(obj.x), float(obj.y)).buffer(rad)))
    return False


def pairwise_region_of(area, obj) -> int:
    """The last pairwise region whose outline ``obj``'s copper overlaps, or -1."""
    found = -1
    for i in _pairwise_regions(area):
        if copper_hits_region(obj, area.regions[i]):
            found = i
    return found


class _PcbCopperView:
    """``pcb_data`` with pads, tracks and vias filtered by ``keep``."""

    def __init__(self, pcb, keep):
        object.__setattr__(self, '_pcb', pcb)
        pads = {}
        for nid, plist in (getattr(pcb, 'pads_by_net', None) or {}).items():
            kept = [p for p in plist if keep(p)]
            if kept:
                pads[nid] = kept
        object.__setattr__(self, 'pads_by_net', pads)
        object.__setattr__(self, 'segments',
                           [s for s in (getattr(pcb, 'segments', None) or ()) if keep(s)])
        object.__setattr__(self, 'vias',
                           [v for v in (getattr(pcb, 'vias', None) or ()) if keep(v)])

    def __getattr__(self, name):
        return getattr(self._pcb, name)

    def __setattr__(self, name, value):
        # Lift records a stamp writes belong on the real board, not on this
        # view: the next pass reads them off the board the caller holds.
        if name in ('pads_by_net', 'segments', 'vias', '_pcb'):
            object.__setattr__(self, name, value)
        else:
            setattr(self._pcb, name, value)


def _split_stamp_copper(area, bound):
    """(rest mapping, {region: mapping}) for a stamp call's copper arguments.

    ``rest`` keeps copper that hits no pairwise courtyard. Each pairwise
    region gets the copper whose last overlapping pairwise courtyard is that
    region. None when the call has no copper argument to split."""
    args = dict(bound.arguments)
    changed = False
    groups = {i: dict(args) for i in _pairwise_regions(area)}
    rest = dict(args)

    def take_list(key):
        nonlocal changed
        items = args.get(key)
        if not items:
            return
        changed = True
        rest[key] = [o for o in items if pairwise_region_of(area, o) < 0]
        for i in groups:
            groups[i][key] = [o for o in items if pairwise_region_of(area, o) == i]

    take_list('pads')
    take_list('vias')
    take_list('segments')
    pcb = args.get('pcb_data')
    if pcb is not None:
        changed = True
        rest['pcb_data'] = _PcbCopperView(
            pcb, lambda o: pairwise_region_of(area, o) < 0)
        for i in groups:
            groups[i]['pcb_data'] = _PcbCopperView(
                pcb, lambda o, i=i: pairwise_region_of(area, o) == i)
    if not changed:
        return None
    return rest, groups


def _compose_plain(fn, obstacles, config, area, call):
    out = call(area.outside(obstacles, config), area.outside_config(config))
    for i in range(len(area.regions)):
        call(area.inside(obstacles, config, i), area.region_config(config, i))
    return out


def composed(fn):
    """A stamp (or unstamp) of clearance-priced copper, composed over the
    board's area rules: once at the class values outside the areas, once per
    area at its rule's value inside. Without an area rule the call is the
    function itself.

    A pairwise courtyard clearance (`A` or `B` in the courtyard) prices
    copper that overlaps the courtyard at the rule's value on every cell, so
    a track just outside still keeps that value from the courtyard's pads."""
    sig = inspect.signature(fn)

    @wraps(fn)
    def stamp(obstacles, *args, **kwargs):
        bound = sig.bind(obstacles, *args, **kwargs)
        bound.apply_defaults()
        config = bound.arguments['config']
        area = getattr(config, 'area_clearance', None)
        if area is None:
            return fn(obstacles, *args, **kwargs)

        def invoke(target, cfg, mapping=None):
            a = dict(bound.arguments if mapping is None else mapping)
            a['obstacles'] = target
            a['config'] = cfg
            return fn(**a)

        pairwise = _pairwise_regions(area)
        split = _split_stamp_copper(area, bound) if pairwise else None
        if split is None:
            return _compose_plain(fn, obstacles, config, area,
                                  lambda t, c: invoke(t, c))
        rest, groups = split
        out = _compose_plain(fn, obstacles, config, area,
                             lambda t, c: invoke(t, c, rest))
        for i, mapping in groups.items():
            invoke(area.outside(obstacles, config), area.region_config(config, i),
                   mapping)
            for j in range(len(area.regions)):
                invoke(area.inside(obstacles, config, j),
                       area.region_config(config, j), mapping)
        return out
    return stamp


def composed_builder(layers_of=None, via_band: bool = False):
    """A BUILDER that makes its own map (`obstacles = _into or
    GridObstacleMap(n)`, so it must take an ``_into`` keyword), composed
    over the board's area rules as `composed` composes a stamp: run once at
    the class values into the real map through the outside filter, then once
    per area at its rule's value through that area's filter. The area passes
    send every call that is not a keep-out row (cost fields, zones, source
    cells) to a scratch map, so only the keep-outs compose. ``layers_of``
    (bound arguments -> layer names) names the map's layers when they are
    not ``config.layers`` (a one-layer routing map, a plane connector's
    routing layers). Without an area rule the call is the builder itself."""
    def deco(fn):
        sig = inspect.signature(fn)

        @wraps(fn)
        def build(*args, **kwargs):
            b = sig.bind(*args, **kwargs)
            b.apply_defaults()
            config = b.arguments['config']
            area = getattr(config, 'area_clearance', None)
            if area is None or b.arguments.get('_into') is not None:
                return fn(*args, **kwargs)
            from obstacle_map import GridObstacleMap
            names = list(layers_of(b.arguments) if layers_of else config.layers)
            fcfg = config if names == list(config.layers) else replace(config, layers=names)
            real = GridObstacleMap(len(names))

            def call(target, cfg, quiet, mapping=None):
                a = dict(b.arguments if mapping is None else mapping)
                a['config'], a['_into'] = cfg, target
                if quiet and 'verbose' in a:
                    a['verbose'] = False
                return fn(**a)
            pairwise = _pairwise_regions(area)
            split = _split_stamp_copper(area, b) if pairwise else None
            if split is None:
                out = call(area.outside(real, fcfg), area.outside_config(config), False)
                for i in range(len(area.regions)):
                    call(area.inside(real, fcfg, i, other=GridObstacleMap(len(names))),
                         area.region_config(config, i), True)
            else:
                rest, groups = split
                out = call(area.outside(real, fcfg), area.outside_config(config),
                           False, rest)
                for i in range(len(area.regions)):
                    call(area.inside(real, fcfg, i, other=GridObstacleMap(len(names))),
                         area.region_config(config, i), True, rest)
                for i, mapping in groups.items():
                    call(area.outside(real, fcfg), area.region_config(config, i),
                         True, mapping)
                    for j in range(len(area.regions)):
                        call(area.inside(real, fcfg, j, other=GridObstacleMap(len(names))),
                             area.region_config(config, j), True, mapping)
            if via_band:
                band = area.via_band_cells(config.grid_step)
                if len(band):
                    real.add_blocked_vias_batch(band)
            return (real,) + tuple(out[1:]) if isinstance(out, tuple) else real
        return build
    return deco


def compose_route_stamp(fn, obstacles, config, layers, clearance, **kwargs):
    """`fn(obstacles, ..., clearance=..., config=...)` -- a stamp priced at an
    explicit ``clearance`` (a plane connector's routed connection) -- composed
    over the area rules: ``clearance`` outside the areas, each area's rule
    value inside it. ``layers`` names the map's layer indices."""
    area = getattr(config, 'area_clearance', None)
    if area is None:
        return fn(obstacles, clearance=clearance, config=config, **kwargs)
    names = list(layers)
    fcfg = config if names == list(config.layers) else replace(config, layers=names)
    fn(area.outside(obstacles, fcfg), clearance=clearance,
       config=area.outside_config(config), **kwargs)
    for i, r in enumerate(area.regions):
        fn(area.inside(obstacles, fcfg, i),
           clearance=clearance if r.value is None else r.value,
           config=area.region_config(config, i), **kwargs)


def compose_via_placement(area, config, layers, outer, inner):
    """#1843: `obstacle_cache.ViaPlacementObstacleData` composed as
    `build_via_obstacle_map` / `build_routing_obstacle_map` compose their
    stamps: ``outer`` at the class values, ``inner[i]`` at region i's value
    (None: no row of it reaches the region). ``layers`` are the layers of
    its `blocked_cells_by_layer`."""
    names = list(layers)
    fcfg = config if names == list(config.layers) else replace(config, layers=names)
    outer.blocked_vias = compose_rows(area, fcfg, 'vias', outer.blocked_vias,
                                      [d.blocked_vias if d is not None else None
                                       for d in inner])
    for k, L in enumerate(names):
        def _cells(arr):
            if arr is None or not len(arr):
                return None
            a = np.asarray(arr, dtype=np.int32).reshape(-1, 2)
            return np.column_stack([a, np.full(len(a), k, dtype=np.int32)])
        rows = compose_rows(area, fcfg, 'cells', _cells(outer.blocked_cells_by_layer.get(L)),
                            [_cells(d.blocked_cells_by_layer.get(L)) if d is not None else None
                             for d in inner])
        outer.blocked_cells_by_layer[L] = np.ascontiguousarray(rows[:, :2])
    return outer


def pair_gap_plan(area, pcb_data, pairs, gap_of, width_of=None) -> List[dict]:
    """#1843: how each coupled pair keeps a tightened rule area it would
    otherwise break. KiCad's custom rule outranks the pair's implicit gap
    rule inside the area, so a pair built at a gap below the area's value
    violates P against N wherever it runs there. A coupled pair is laid at
    one gap, so per pair and area:

      * 'widened': the area meets the hull of the pair's pads (a pad in it,
        or the area between them), so the pair has to pass it: it is built
        at the area's value for the run (its impedance changes, which the
        run discloses);
      * 'around': otherwise the pair's two nets are kept out of the area (a
        net-filtered keep-out, `keepouts_for`), which only takes a detour
        through it away, so the gap the designer set -- its impedance --
        holds wherever the pair runs.

    A pair is laid at one WIDTH too: with ``width_of(pair)`` (the track
    width it is built at), an area whose track_width rule sets a minimum
    above that width (`Region.min_width`) is planned the same way, and its
    row carries ``width``, the minimum a 'widened' pair is built at.

    ``pairs`` is `[(name, pair)]`, ``gap_of(pair)`` the gap it is built at.
    Rows {pair, p_net_id, n_net_id, region, rule, area, where, value, gap,
    width, how}; ``value`` is None where only the width binds."""
    if area is None or not any(r.ring > 0 for r in area.regions):
        return []
    from shapely.geometry import box
    from shapely.ops import unary_union
    out = []
    for name, pair in pairs:
        g = float(gap_of(pair))
        w = float(width_of(pair)) if width_of is not None else None
        hull = None
        for i, r in enumerate(area.regions):
            gap_short = r.tight and r.value is not None and g < r.value - 1e-9
            thin = (w is not None and r.min_width is not None and r.zone is not None
                    and w < r.min_width - 1e-9)
            if not gap_short and not thin:
                continue
            if hull is None:
                shapes = []
                for nid in (pair.p_net_id, pair.n_net_id):
                    for pad in (getattr(pcb_data, 'pads_by_net', None) or {}).get(nid, ()):
                        hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
                        if getattr(pad, 'rect_rotation', 0.0):
                            hx = hy = math.hypot(hx, hy)
                        shapes.append(box(pad.global_x - hx, pad.global_y - hy,
                                          pad.global_x + hx, pad.global_y + hy))
                hull = unary_union(shapes).convex_hull if shapes else None
            crosses = hull is not None and r.polygon.intersects(hull)
            out.append({'pair': name, 'p_net_id': pair.p_net_id, 'n_net_id': pair.n_net_id,
                        'region': i, 'rule': r.rule, 'area': r.area, 'where': r.where,
                        'value': r.value if gap_short else None,
                        'gap': round(g, 4), 'width': r.min_width if thin else None,
                        'how': 'widened' if crosses else 'around'})
    return out


def keepouts_for(area, pcb_data, plan) -> List[dict]:
    """The net-filtered keep-outs (`net_keepouts` region dicts) that keep the
    'around' pairs of a `pair_gap_plan` out of their areas."""
    out = []
    for row in plan:
        if row['how'] != 'around':
            continue
        r = area.regions[row['region']]
        nets = {getattr(pcb_data.nets.get(n), 'name', '') for n in
                (row['p_net_id'], row['n_net_id'])}
        polys = getattr(r.polygon, 'geoms', [r.polygon])
        for g in polys:
            out.append({'name': r.area,
                        'rule': (f"{r.rule} (pair gap {row['gap']:g} mm)"
                                 if row.get('value') is not None
                                 else f"{r.rule} (pair track width)"),
                        'polygon': [tuple(c) for c in g.exterior.coords][:-1],
                        'holes': [[tuple(c) for c in h.coords][:-1] for h in g.interiors],
                        'layers': set(r.layers), 'tracks_allowed': False,
                        'vias_allowed': False, 'nets': nets, 'area_pair_gap': True})
    return out


def pair_gaps_below(area, pcb_data, pairs) -> List[dict]:
    """#1843: the routed diff pairs whose OWN P-to-N gap is below a tightened
    rule area's value where either member's copper is in the area. KiCad's
    custom rule outranks the pair's implicit gap rule there, so it grades
    P against N at the area's value, and a coupled pair is laid at one gap,
    which the composition cannot widen inside the area. ``pairs`` is
    `[(name, pair with p_net_id / n_net_id)]`. One row per pair and area:
    {pair, rule, area, value, gap}."""
    if area is None or not any(r.tight for r in area.regions):
        return []
    from geometry_utils import segment_to_segment_distance
    out = []
    for name, pair in pairs:
        p = [x for x in pcb_data.segments if x.net_id == pair.p_net_id]
        n = [x for x in pcb_data.segments if x.net_id == pair.n_net_id]
        for i, r in enumerate(area.regions):
            if not r.tight or r.value is None:
                continue
            worst = None
            for a in p:
                ai = area.item_index(a.start_x, a.start_y, a.end_x, a.end_y,
                                     a.width / 2.0, a.layer)
                for b in n:
                    if b.layer != a.layer:
                        continue
                    if ai != i and area.item_index(b.start_x, b.start_y, b.end_x, b.end_y,
                                                   b.width / 2.0, b.layer) != i:
                        continue
                    g = segment_to_segment_distance(
                        a.start_x, a.start_y, a.end_x, a.end_y,
                        b.start_x, b.start_y, b.end_x, b.end_y) - (a.width + b.width) / 2.0
                    if worst is None or g < worst:
                        worst = g
            if worst is not None and worst < r.value - 1e-4:
                out.append({'pair': name, 'rule': r.rule, 'area': r.area, 'where': r.where,
                            'value': r.value, 'gap': round(worst, 4)})
    return out


def compose_rows(area, config, kind, outer, inner_by_region):
    """One record of rows (``kind``) from the stamp at the class values
    (``outer``) and the stamps at each region's value."""
    parts = []
    if outer is not None and len(outer):
        parts.append(area.keep(kind, outer, config, None))
    for i, rows in enumerate(inner_by_region):
        if rows is not None and len(rows):
            parts.append(area.keep(kind, rows, config, i))
    parts = [p for p in parts if len(p)]
    if not parts:
        width = {'cells': 3, 'cell_spans': 4, 'vias': 2, 'via_spans': 3}[kind]
        return np.empty((0, width), dtype=np.int32)
    return np.ascontiguousarray(parts[0] if len(parts) == 1 else np.concatenate(parts))


def _raster(polygon, step: float):
    """(gx0, gy0, mask[gx - gx0, gy - gy0]) of the grid cells whose centre
    lies inside ``polygon``."""
    import shapely
    x0, y0, x1, y1 = polygon.bounds
    gx0, gy0 = int(np.floor(x0 / step)), int(np.floor(y0 / step))
    gx1, gy1 = int(np.ceil(x1 / step)), int(np.ceil(y1 / step))
    xs = np.arange(gx0, gx1 + 1) * step
    ys = np.arange(gy0, gy1 + 1) * step
    mask = np.empty((len(xs), len(ys)), dtype=bool)
    rows = max(1, 2_000_000 // max(1, len(ys)))
    for a in range(0, len(xs), rows):
        X, Y = np.meshgrid(xs[a:a + rows], ys, indexing='ij')
        mask[a:a + rows] = shapely.contains_xy(polygon, X, Y)
    return gx0, gy0, mask


def _lookup(mask, gx, gy):
    gx0, gy0, arr = mask
    ix = np.asarray(gx, dtype=np.int64) - gx0
    iy = np.asarray(gy, dtype=np.int64) - gy0
    ok = (ix >= 0) & (ix < arr.shape[0]) & (iy >= 0) & (iy < arr.shape[1])
    out = np.zeros(len(ix), dtype=bool)
    out[ok] = arr[ix[ok], iy[ok]]
    return out


def _area_names(ast):
    """The areas a condition names when it is one insideArea /
    intersectsArea predicate or an OR of them, else None."""
    if not isinstance(ast, tuple) or not ast:
        return None
    if (len(ast) == 4 and ast[0] == 'area'
            and ast[2] in ('insidearea', 'intersectsarea')):
        return [ast[3]]
    if ast[0] == 'or':
        out = []
        for part in ast[1:]:
            got = _area_names(part)
            if got is None:
                return None
            out += [n for n in got if n not in out]
        return out or None
    return None


def _fab_floor(copper, key: str) -> float:
    """The floor an area rule's value is raised to: the one every other
    rule channel uses (`fab_tiers.rule_fab_floors`, as the class/type-scoped
    rules and `DesignRules` read it, #1630), so a room at a value routes as
    the same value in a layer or class rule would, and a hard `--fab-tier`
    holds it."""
    try:
        from fab_tiers import rule_fab_floors
        return float(rule_fab_floors(len(copper) or 2).get(key) or 0.0)
    except Exception:                                           # noqa: BLE001
        return 0.0


KINDS = ('clearance', 'track_width')


def _rule_value(rule, kind) -> Optional[float]:
    c = rule.constraints.get(kind) or {}
    if kind == 'clearance':
        return c.get('min')
    return c.get('opt', c.get('min'))


def eligible(rules, pcb_data):
    """(the board's area index, [(rule, kind, area names, None) | (rule,
    kind, None, why it is not routed to)]) for the clearance and track_width
    rules scoped by a rule area the board has."""
    # a rule with another constraint beside those two (a `disallow`) is
    # applied whole or not at all: it stays with the reader of that constraint
    cands = [(r, k) for r in rules.rules for k in KINDS
             if getattr(r, 'area_scoped_condition', None) is not None
             and _rule_value(r, k) is not None
             and set(r.constraints) <= set(KINDS)]
    if not cands:
        return None, []
    index = rules.area_index(pcb_data)
    if index is None:
        return None, []
    out = []
    for r, kind in cands:
        ast = r.area_scoped_condition
        if ast is None:            # names an area the board does not have
            continue
        names = _area_names(ast)
        if names is None:
            out.append((r, kind, None, 'its condition is more than rule-area predicates'))
            continue
        if kind == 'track_width':
            # a later width rule that wants a WIDER track than the room's
            # would be broken by narrowing the nets it binds
            v = _rule_value(r, kind)
            later = [o.name for o in rules.rules
                     if o.order > r.order and o.unsupported is None
                     and ((o.constraints.get('track_width') or {}).get('min') or 0.0) > v]
            if later:
                out.append((r, kind, None,
                            f"track_width rule '{later[0]}' after it asks for a wider track"))
                continue
        out.append((r, kind, names, None))
    return index, out


def _later_width_rule(rules, rule, value, field) -> Optional[str]:
    """The name of a track_width rule after ``rule`` in the file that a
    track drawn at ``value`` for ``rule`` would break: one whose ``field``
    ('min': it asks for a wider track; 'max': for a narrower one) excludes
    ``value``. None without one."""
    for o in rules.rules:
        if o.order <= rule.order or o.unsupported is not None:
            continue
        lim = (o.constraints.get('track_width') or {}).get(field)
        if lim is not None and (lim > value + 1e-9 if field == 'min' else lim < value - 1e-9):
            return o.name
    return None


def courtyard_eligible(rules, pcb_data, board_path=None):
    """`eligible` for the clearance and track_width rules scoped by a part's
    COURTYARD (`A.insideCourtyard('U1')`, `intersectsCourtyard`, and the
    Front / Back forms): ([(name, layers, outline)], rows). KiCad binds such
    a rule to an item whose copper overlaps the courtyard, whatever layer
    the item is on (`design_rules.CourtyardIndex`), so each courtyard a rule
    names is a region on every copper layer, which the rule's own `(layer
    ...)` clause then cuts down. ``name`` is what a message calls the region
    ("courtyard of U1"); a row's names are the regions its rule reads. ([],
    []) when no rule binds that way or the outlines cannot be read."""
    from design_rules import courtyard_scope
    cands = [(r, k) for r in rules.rules for k in KINDS
             if getattr(r, 'courtyard_condition', None) is not None
             and _rule_value(r, k) is not None
             and set(r.constraints) <= set(KINDS)]
    if not cands:
        return [], []
    path = (board_path or getattr(rules, 'source', '') or getattr(pcb_data, 'source_path', '')
            or '')
    index = rules.courtyard_index(pcb_data, path or None, kinds=KINDS)
    if index is None:
        return [], [(r, kind, None, "the board's courtyards could not be read")
                    for r, kind in cands]
    copper = frozenset(getattr(getattr(pcb_data, 'board_info', None), 'copper_layers', None)
                       or rules.copper_layers or ())
    entries, names_of, out = [], {}, []
    for r, kind in cands:
        scope = courtyard_scope(r.courtyard_condition)
        if scope is None:
            out.append((r, kind, None,
                        'its condition is more than courtyard predicates on A'))
            continue
        names = []
        for pattern, side in scope:
            key = (pattern, side)
            if key not in names_of:
                found = []
                for ref, s, g in index.outlines(pattern, side):
                    name = f"courtyard of {ref}" + (' (the other side)' if s == 'back' else '')
                    if not any(e[0] == name for e in entries):
                        entries.append((name, copper, g))
                    found.append(name)
                names_of[key] = found
            names += [n for n in names_of[key] if n not in names]
        if not names:
            continue                   # names no part of this board: it binds nothing
        if kind == 'track_width':
            later = _later_width_rule(rules, r, _rule_value(r, kind), 'min')
            if later:
                out.append((r, kind, None,
                            f"track_width rule '{later}' after it asks for a wider track"))
                continue
        out.append((r, kind, names, None))
    return entries, out


def mark_honoured(rules, pcb_data, config=None) -> None:
    """Name, for the rules report, the area rules a routing step routes to
    (`Rule.honoured`). A rule is named only when its region was actually
    built: the report must not say "routed to" for a setup that failed, so
    the regions are derived here, as `install` derives them, and a failure
    names nothing (the report then reads NOT honoured, which is what the run
    will do)."""
    from types import SimpleNamespace
    probe = config if config is not None else SimpleNamespace(
        clearance=0.0, layer_clearances={}, track_width=0.0, via_size=0.0,
        grid_step=0.1, layers=list(getattr(getattr(pcb_data, 'board_info', None),
                                           'copper_layers', None) or []))
    try:
        _index, picked = eligible(rules, pcb_data)
        _entries, cy_picked = courtyard_eligible(rules, pcb_data)
        built = derive(rules, pcb_data, probe)
    except Exception as e:                                      # noqa: BLE001
        print(f"  ERROR: the board's area rules could not be set up "
              f"({type(e).__name__}: {e}); this run routes WITHOUT them")
        return
    regions = built.regions if built is not None else []
    copper = list(getattr(getattr(pcb_data, 'board_info', None), 'copper_layers', None) or [])
    said = {}
    for rows, is_courtyard in ((picked, False), (cy_picked, True)):
        for r, kind, names, _why in rows:
            if names is None:
                continue
            # the region of one of the rule's areas carries this kind's value
            mine = [reg for reg in regions
                    if reg.courtyard == is_courtyard and set(names) & set(reg.names)
                    and (reg.value if kind == 'clearance' else reg.width) is not None]
            if not mine:
                continue
            v = float(_rule_value(r, kind))
            floor = _fab_floor(copper, kind)
            pinned = (f" (below the fab floor: {floor:g} mm is used; --fab-tier / "
                      f"--fab-overrides set the floor)" if v < floor - 1e-9 else '')
            if kind == 'clearance':
                part = f"clearance min {v:g} mm: tracks and vias are routed to it there{pinned}"
            else:
                part = (f"track_width {v:g} mm: a track no wider than the run's may neck "
                        f"to it there{pinned}")
                lo = max([reg.min_width for reg in mine if reg.min_width is not None],
                         default=None)
                if lo is not None:
                    part = (f"track_width min {lo:g} mm: a narrower track of the run is "
                            f"drawn at it there")
            where = _where(names if not is_courtyard else
                           [n for n in names if any(n in reg.names for reg in mine)],
                           is_courtyard)
            said.setdefault(id(r), (r, where, []))[2].append(part)
    for r, where, parts in said.values():
        if not r.honoured:
            r.honoured = f"in {where}, " + '; '.join(parts)


def _layer_orders(rules, copper) -> dict:
    """{layer: file position of the rule its layer clearance comes from}."""
    try:
        import os
        from kicad_dru import _parse_dru_full
        src = getattr(rules, 'source', '') or ''
        dru = os.path.splitext(src)[0] + '.kicad_dru' if src else ''
        if dru and os.path.isfile(dru):
            with open(dru, encoding='utf-8') as fh:
                return dict(_parse_dru_full(fh.read(), list(copper))[4])
    except Exception:                                           # noqa: BLE001
        pass
    return {}


def _run_sizes(config):
    """(widest track, largest via) the run may draw: the config's own and
    every per-net / per-layer width and via it carries."""
    tw = [float(getattr(config, 'track_width', 0.0) or 0.0)]
    for name in ('power_net_widths', 'net_track_widths', 'layer_widths',
                 'coplanar_layer_widths'):
        tw += [float(v) for v in (getattr(config, name, None) or {}).values() if v]
    for d in (getattr(config, 'net_layer_widths', None) or {}).values():
        tw += [float(v) for v in (d or {}).values() if v]
    vs = [float(getattr(config, 'via_size', 0.0) or 0.0)]
    vs += [float(v[0]) for v in (getattr(config, 'net_via_sizes', None) or {}).values()
           if v and v[0]]
    return max(tw), max(vs)


def _laid_copper_extensions(regions, pcb_data, copper, hold, inner):
    """{region index: {layer: shape}}: per TIGHT region, the laid copper
    (pads, tracks, vias) on each of its layers whose shape touches the area
    and reaches further from it than ``inner``, grown by ``hold`` (the
    rule's value plus the reach of the copper routed past it, set per region
    by the caller as hold[i]). KiCad binds such an item along its whole
    extent, so the ring is widened over it."""
    from shapely.geometry import LineString, Point, box
    from shapely import affinity
    from shapely.ops import unary_union
    try:
        from net_queries import expand_pad_layers
    except Exception:                                           # noqa: BLE001
        expand_pad_layers = None
    tight = [(i, r) for i, r in enumerate(regions) if r.tight]
    if not tight or pcb_data is None:
        return {}
    items = []                                     # (layers, shape)
    for pads in (getattr(pcb_data, 'pads_by_net', None) or {}).values():
        for pad in pads:
            if getattr(pad, 'pad_type', '') == 'np_thru_hole':
                continue
            hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
            g = box(pad.global_x - hx, pad.global_y - hy, pad.global_x + hx, pad.global_y + hy)
            rot = getattr(pad, 'rect_rotation', 0.0) or 0.0
            if rot:
                g = affinity.rotate(g, rot, origin=(pad.global_x, pad.global_y))
            lay = (expand_pad_layers(pad.layers, copper) if expand_pad_layers
                   else [l for l in pad.layers if l in copper])
            items.append((set(lay), g))
    for s in getattr(pcb_data, 'segments', None) or []:
        w = float(getattr(s, 'width', 0.0) or 0.0)
        if (s.start_x, s.start_y) == (s.end_x, s.end_y):
            g = Point(s.start_x, s.start_y).buffer(w / 2.0)
        else:
            g = LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(w / 2.0)
        items.append(({s.layer}, g))
    for v in getattr(pcb_data, 'vias', None) or []:
        items.append((set(copper), Point(v.x, v.y).buffer(float(v.size) / 2.0)))
    out = {}
    for i, r in tight:
        x0, y0, x1, y1 = r.bounds
        limit = r.polygon.buffer(inner)
        per = {}
        for lay, g in items:
            on = lay & r.layers
            if not on:
                continue
            gx0, gy0, gx1, gy1 = g.bounds
            if gx1 < x0 or gx0 > x1 or gy1 < y0 or gy0 > y1:
                continue
            if not r.polygon.intersects(g) or limit.contains(g):
                continue
            grown = g.buffer(hold[i])
            for l in on:
                per.setdefault(l, []).append(grown)
        if per:
            out[i] = {l: unary_union(gs) for l, gs in per.items()}
    return out


def _run_min_width(config) -> float:
    """The narrowest width the run draws a track at when nothing necks it:
    the call's and every per-layer / per-net width it carries."""
    tw = [float(getattr(config, 'track_width', 0.0) or 0.0)]
    for name in ('net_track_widths', 'layer_widths', 'coplanar_layer_widths'):
        tw += [float(v) for v in (getattr(config, name, None) or {}).values() if v]
    for d in (getattr(config, 'net_layer_widths', None) or {}).values():
        tw += [float(v) for v in (d or {}).values() if v]
    return min(tw)


def _merge_courtyards(regions, rules):
    """``regions`` with the courtyard regions that read alike made ONE
    region each: the same layers, clearance, widths and ring, and no other
    clearance or track_width rule between their rules in the file -- so
    KiCad's last-match order and every stamp are the same for each of them
    (the usual three "BGA fan-out" rules, one per part, with one set of
    values). Its outline is their union; every keep-out is then composed
    once for them, not once per part. Rule areas are left as they are (the
    fan-out's room view names one)."""
    from shapely.ops import unary_union

    def own_orders(r):
        return {o for o, v in ((r.order, r.value), (r.width_order, r.width)) if v is not None}
    others = sorted(x.order for x in rules.rules
                    if {'clearance', 'track_width'} & set(x.constraints))
    groups, out = {}, []
    for r in regions:
        if not r.courtyard:
            out.append([r])
            continue
        key = (r.layers, r.value, r.width, r.min_width, round(r.ring, 9), r.width_ring,
               bool(getattr(r, 'pairwise', False)))
        run = groups.get(key)
        if run is not None:
            mine = set().union(*(own_orders(m) for m in run + [r]))
            lo, hi = min(mine), max(mine)
            if not any(lo < o < hi and o not in mine for o in others):
                run.append(r)
                continue
        run = groups[key] = [r]
        out.append(run)
    merged = []
    for run in out:
        if len(run) == 1:
            merged.append(run[0])
            continue
        first = run[0]
        m = Region("', '".join(dict.fromkeys(r.rule for r in run)),
                   ', '.join(r.area for r in run), first.value,
                   unary_union([r.polygon for r in run]), first.layers, first.ring,
                   width=first.width, order=max(r.order for r in run), courtyard=True)
        m.width_order = max(r.width_order for r in run)
        m.min_width, m.width_ring = first.min_width, first.width_ring
        m.rule_min_width = max((r.rule_min_width for r in run if r.rule_min_width is not None),
                               default=None)
        m.names = tuple(n for r in run for n in r.names)
        m.parts = tuple(p for r in run for p in r.parts)
        m.pairwise = bool(getattr(first, 'pairwise', False))
        merged.append(m)
    return merged


def derive(rules, pcb_data, config) -> Optional[AreaClearance]:
    """The area rules the board declares, or None when none is routed to.
    ``rules`` is the board's `DesignRules`. Rules on one area make one
    region; the later rule's value wins per kind. A part's courtyard a rule
    is conditioned on is a region like a drawn rule area
    (`courtyard_eligible`)."""
    if rules is None or pcb_data is None:
        return None
    index, picked = eligible(rules, pcb_data)
    cy_entries, cy_picked = courtyard_eligible(rules, pcb_data)
    if not picked and not cy_picked:
        return None
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or config.layers)
    base = min([config.clearance] + list((config.layer_clearances or {}).values()))
    tw_max, vs_max = _run_sizes(config)
    tw_min = _run_min_width(config)
    reach = max(tw_max, vs_max) / 2.0
    # a run's track piece within split_reach of a tight area is in it; the
    # rest is split off (SPLIT_MARGIN past the round cap)
    split_reach = tw_max / 2.0 + SPLIT_MARGIN
    via_reach = vs_max / 2.0 + SPLIT_MARGIN
    # the furthest the copper of anything the run lays touching a tight area
    # reaches past it: a track piece's far edge, split_reach plus its half
    # width (no via of the run straddles the edge: `via_band_cells`)
    inner = split_reach + tw_max / 2.0
    found, skipped = {}, []
    # (rows, [(name, layers, polygon)], the regions are courtyards)
    sources = ((picked, list(index.areas) if index is not None else [], False),
               (cy_picked, cy_entries, True))
    for rows, entries, is_courtyard in sources:
        what = 'courtyard ' if is_courtyard else ''      # as `install` says it
        for r, kind, names, why in rows:
            if names is None:
                skipped.append((r.name, f"{what}{kind}: {why}"))
                continue
            on = r.layers_for(copper)
            value = max(float(_rule_value(r, kind)), _fab_floor(copper, kind))
            for k, entry in enumerate(entries):
                # (name, layers, polygon, ...): the index may carry more per area
                aname, alayers, poly = entry[0], entry[1], entry[2]
                if aname not in names:
                    continue
                layers = frozenset(alayers if on is None else set(alayers) & set(on))
                if not layers:
                    continue
                reg = found.get((is_courtyard, k, layers))
                if reg is None:
                    reg = found[(is_courtyard, k, layers)] = Region(
                        r.name, aname, None, poly, layers, 0.0, courtyard=is_courtyard)
                if kind == 'clearance':
                    reg.value, reg.order = value, r.order
                    if is_courtyard:
                        from design_rules import courtyard_pairwise
                        if courtyard_pairwise(getattr(r, 'courtyard_condition', None)):
                            reg.pairwise = True
                else:
                    reg.width, reg.width_order = value, r.order
                    # the rule's MINIMUM, where a width the run draws is below
                    # it and no track_width rule after it caps a track under it
                    lo = (r.constraints.get('track_width') or {}).get('min')
                    if lo is not None:
                        asked = float(lo)
                        lo = max(asked, _fab_floor(copper, kind))
                        if lo > tw_min + 1e-9:
                            later = _later_width_rule(rules, r, lo, 'max')
                            if later:
                                skipped.append((
                                    r.name, f"{what}track_width minimum: track_width rule "
                                            f"'{later}' after it asks for a narrower track"))
                            else:
                                reg.min_width, reg.rule_min_width = lo, asked
    if not found and not skipped:
        return None
    for reg in found.values():
        # the ring holds, at the rule's value, the stamp of anything the run
        # lays touching the area: reach past the copper itself, then the
        # value and the half size of what is routed past it. A region that
        # widens the run's track is held the same way: its stamps reserve
        # the wider track as far as a piece of it reaches.
        if reg.value is not None and reg.value > base + 1e-9:
            reg.ring = inner + reg.value + reach + config.grid_step
        elif reg.min_width is not None:
            reg.ring = inner + (reg.value if reg.value is not None else base) \
                + reach + config.grid_step
            reg.width_ring = True
    # the list index is the clearance precedence every reader compares
    # (`_classify`, `pair_excess`, `pair_value`): KiCad's last matching rule
    # in file order. A region is made by the first rule naming its area, so
    # a width rule ahead of the clearance rules would put it out of place;
    # order by the clearance rule (stable: one rule's areas keep theirs), a
    # width-only region below every clearance region
    regions = sorted(_merge_courtyards(list(found.values()), rules),
                     key=lambda g: g.order if g.value is not None else -1)
    hold = [((r.value + reach + config.grid_step) if r.value is not None else 0.0)
            for r in regions]
    ext = _laid_copper_extensions(regions, pcb_data, copper, hold, inner)
    return AreaClearance(regions, copper, skipped, _layer_orders(rules, copper),
                         split_reach=split_reach, extensions=ext, via_reach=via_reach)


_DERIVED = {}


def _derive_key(rules, pcb_data, config):
    """What `derive` reads: the rules and board objects, and the config
    fields that size the regions."""
    tw, vs = _run_sizes(config)
    return (id(rules), id(pcb_data), round(float(config.clearance), 9),
            tuple(sorted((config.layer_clearances or {}).items())),
            round(tw, 9), round(vs, 9), round(_run_min_width(config), 9),
            round(float(config.grid_step), 9),
            tuple(getattr(config, 'layers', None) or ()))


def _width_rule_areas(rules) -> set:
    """The rule-area names a `track_width` rule of ``rules`` binds by (its
    condition is rule-area predicates alone, `_area_names`)."""
    out = set()
    for r in rules:
        ast = getattr(r, 'area_scoped_condition', None)
        if ast is None or 'track_width' not in (r.constraints or {}):
            continue
        out |= set(_area_names(ast) or ())
    return out


def room_width_test(pcb_data=None, *, board_path=None, copper=None):
    """`held(x1, y1, x2, y2, layer, width)`: is this track bound by a
    `.kicad_dru` track_width rule conditioned on a rule area? KiCad grades
    such a track at the rule and not at Board Setup's `min_track_width`
    (kicad-cli 10.0.6: a 0.1 mm track bound by a rule of min 0.1 on a board
    whose minimum is 0.2 is clean), so it says nothing about the board's
    minimum, whatever its width. The binding is KiCad's: the track's copper
    meets the area on a layer the area is drawn on (`AreaIndex.of_track`,
    what check_drc grades by). None when the board has no such rule.

    Read from the rules file and the board's rule areas alone -- from
    ``pcb_data``, or (the GUI's live scan, which must not parse a board)
    from the text of ``board_path`` with the board's ``copper`` layers.
    A board that has such a rule and cannot be read RAISES: a test that
    quietly said "no rule" would let the DRC writeback lower the board's
    minimum to the rule's width."""
    import os
    from types import SimpleNamespace
    from design_rules import DesignRules, parse_dru
    path = board_path or getattr(pcb_data, 'source_path', '') or ''
    dru = os.path.splitext(path)[0] + '.kicad_dru' if path else ''
    if not dru or not os.path.isfile(dru):
        return None
    with open(dru, encoding='utf-8') as fh:
        text = fh.read()
    if 'track_width' not in text or 'Area(' not in text:
        return None
    rules, _notes = parse_dru(text)
    if not _width_rule_areas(rules):
        return None
    if pcb_data is None:
        from kicad_parser import extract_keepouts
        with open(path, encoding='utf-8') as fh:
            pcb_data = SimpleNamespace(board_info=SimpleNamespace(
                keepouts=extract_keepouts(fh.read()), copper_layers=list(copper or [])))
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or copper or [])
    if not copper:
        raise ValueError(f"{path}: no copper layers to read its rule areas on")
    dr = DesignRules()
    dr.rules = rules
    dr.copper_layers = copper
    index = dr.area_index(pcb_data)
    names = _width_rule_areas(dr.rules)       # a rule naming no drawn area is cleared
    if index is None or not names:
        return None

    def held(x1, y1, x2, y2, layer, width) -> bool:
        over, _inside = index.of_track(SimpleNamespace(
            start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=width, layer=layer))
        return any(name in names for name, _l in over)
    return held


#: how far past a room's edge a neck may start, in grid steps: the narrow
#: piece reaches a little outside the room, so the gap a track squeezes
#: through at the room's edge is inside the narrow piece
NECK_REACH_STEPS = 1.5
#: the spare a stretch must keep at full width to be put back to it -- the
#: 1e-4 mm `_neck_terminal_grazes` aims inside a rule by (the writer emits
#: 1 nm coordinates; every later pass that moves copper re-checks it at its
#: own width, so no grid-sized spare is needed)
WIDEN_SPARE = 1e-4


def room_width_of(area, seg) -> Optional[float]:
    """The track width of the last room (in file order) whose track_width
    rule binds ``seg`` by KiCad's reading (its copper meets the room), or
    None."""
    i = area.region_of_segment(seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                               seg.layer, float(seg.width or 0.0), kind='width')
    return None if i is None else area.regions[i].width


def is_room_neck(area, seg) -> bool:
    """``seg`` is drawn at the width of the room whose rule binds it: copper
    delivered at the board's own rule, not narrowed below a request."""
    if area is None or getattr(seg, 'graphic', False):
        return False
    w = room_width_of(area, seg)
    return w is not None and abs(float(seg.width) - w) <= 1e-6


def neck_census(segments, area, name_of, input_keys=None, full_width_of=None) -> List[dict]:
    """#1843: every neck the run ships, one row per (net, room): ``{net,
    rule, area, layer, width_mm, length_mm}``, from the shipped copper
    (``segments``; a segment whose `routing_common.segment_identity` is in
    ``input_keys`` was on the input board and is not this run's). A neck is a
    track drawn at the width of the room whose track_width rule binds it
    (`is_room_neck`): the board's own rule, so the shipped-width censuses
    (power, impedance / class width, pair widths) do not count it as narrowed
    below a request, and this row is where it is disclosed. A track the
    room's MINIMUM widened (`raise_tracks`) is no neck: with
    ``full_width_of`` (net name, layer -> the width the run draws the net
    at, or None) a track at least that wide is left out. [] without a room
    width."""
    if area is None or not any(r.width is not None for r in area.regions):
        return []
    import math
    from routing_common import segment_identity
    rows = {}
    for s in segments:
        if not s.net_id or not is_room_neck(area, s):
            continue
        name = name_of(s.net_id)
        if input_keys and segment_identity(s, name) in input_keys:
            continue
        if full_width_of is not None:
            full = full_width_of(name, s.layer)
            if full is not None and float(s.width) >= full - 1e-9:
                continue
        i = area.region_of_segment(s.start_x, s.start_y, s.end_x, s.end_y, s.layer,
                                   float(s.width), kind='width')
        r = area.regions[i]
        row = rows.setdefault((name, r.rule, r.area, s.layer), {
            'net': name, 'rule': r.rule, 'area': r.area, 'layer': s.layer,
            'width_mm': round(float(r.width), 4), 'length_mm': 0.0})
        row['length_mm'] += math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
    out = sorted(rows.values(), key=lambda r: (r['net'], r['area'], r['layer']))
    for r in out:
        r['length_mm'] = round(r['length_mm'], 3)
    return out


def shortfall_line(n: int) -> str:
    """The console clause for ``n`` pieces `raised_run_copper` left below a
    region's track_width minimum."""
    return (f"Rule-area track_width (#1843): {n} piece(s) left below a region's "
            f"minimum: drawn at it they would not keep their clearance -- "
            f"JSON_SUMMARY area_width_shortfalls")


def width_shortfall_census(segments, area, name_of, input_keys=None) -> List[dict]:
    """#1843: every track the run ships below the track_width MINIMUM of the
    region whose rule binds it by KiCad's reading (its copper meets the
    area; the last width rule in the file), one row per (rule, net, layer):
    ``{rule, area, net, layer, width_mm, min_mm, count, length_mm}`` -- the
    tracks KiCad grades as a track_width error: a piece the end-of-run
    widening left narrow because it would not keep its clearance at the
    minimum (`raised_run_copper`), a neck. Measured on the shipped copper
    (``segments``; one whose `routing_common.segment_identity` is in
    ``input_keys`` was on the input board, and locked, sense-held and
    graphic copper is not the run's either). [] without a minimum."""
    if area is None or not any(r.min_width is not None for r in area.regions):
        return []
    import math
    from kicad_parser import is_immutable_copper
    from routing_common import segment_identity
    rows = {}
    for s in segments:
        if (not s.net_id or getattr(s, 'graphic', False) or is_immutable_copper(s)):
            continue
        i = area.region_of_segment(s.start_x, s.start_y, s.end_x, s.end_y, s.layer,
                                   float(s.width), kind='width')
        if i is None:
            continue
        r = area.regions[i]
        lo = r.rule_min_width if r.rule_min_width is not None else r.min_width
        if lo is None or float(s.width) >= lo - 1e-9:
            continue
        name = name_of(s.net_id)
        if input_keys and segment_identity(s, name) in input_keys:
            continue
        # (the rule and the area / courtyard of the region the track meets)
        geom = _line(s.start_x, s.start_y, s.end_x, s.end_y)
        hit = [(n_, ru) for n_, ru, outline in r.parts
               if outline.distance(geom) < float(s.width) / 2.0 + 1e-9] or \
            [(n_, ru) for n_, ru, _o in r.parts]
        rule = "', '".join(dict.fromkeys(ru for _n, ru in hit))
        where = _where([n_ for n_, _ru in hit], r.courtyard)
        row = rows.setdefault((rule, where, name, s.layer), {
            'rule': rule, 'area': where, 'net': name, 'layer': s.layer,
            'width_mm': round(float(s.width), 4), 'min_mm': round(float(lo), 4),
            'count': 0, 'length_mm': 0.0})
        row['count'] += 1
        row['width_mm'] = min(row['width_mm'], round(float(s.width), 4))
        row['length_mm'] += math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
    out = sorted(rows.values(), key=lambda r: (r['rule'], r['net'], r['layer']))
    for r in out:
        r['length_mm'] = round(r['length_mm'], 3)
    return out


def width_shortfall_lines(rows) -> List[str]:
    """The console lines of `width_shortfall_census` rows (both engines
    print them)."""
    if not rows:
        return []
    return ["Rule-area track_width shortfalls: " + "; ".join(
        f"rule '{r['rule']}' {r['net']}: {r['count']} track(s), {r['length_mm']:g} mm "
        f"down to {r['width_mm']:g} mm under its {r['min_mm']:g} mm minimum on "
        f"{r['layer']} in {r['area']}" for r in rows)
        + " -- JSON_SUMMARY area_width_shortfalls"]


def neck_lines(rows) -> List[str]:
    """The console lines of `neck_census` rows (both engines print them)."""
    if not rows:
        return []
    return ["Rule-area necks: " + "; ".join(
        f"{r['net']} {r['length_mm']:g} mm at {r['width_mm']:g} mm on {r['layer']} "
        f"in '{r['area']}' (rule '{r['rule']}')" for r in rows)
        + " -- JSON_SUMMARY area_necks"]


def _neck_zone(area, layer, width, reach):
    """{rooms narrower than ``width`` on ``layer``} grown by ``reach``, as
    one shape (cached), or None."""
    key = ('neck', layer, round(float(width), 9), round(float(reach), 9))
    memo = area.__dict__.setdefault('_neck_zones', {})
    if key not in memo:
        from shapely.ops import unary_union
        gs = [r.polygon.buffer(reach) for r in area.regions
              if r.width is not None and layer in r.layers and r.width < width - 1e-9]
        memo[key] = unary_union(gs) if gs else None
    return memo[key]


def _raise_region(area, seg) -> Optional[Region]:
    """The region whose track_width minimum a piece of the run is drawn at:
    the last one in the file (by its width rule) that sets one on the
    piece's layer and holds the piece's middle within the area's split reach
    -- the router's reading of "in the area", which takes in every piece
    KiCad binds (its copper overlaps the area) and whose keep-outs reserve
    that width (`AreaClearance.region_config`). None without one."""
    from shapely.geometry import Point
    mid = None
    found = None
    for r in area.regions:
        if r.min_width is None or r.zone is None or seg.layer not in r.layers:
            continue
        x0, y0, x1, y1 = r.bounds
        d = area.split_reach
        mx, my = (seg.start_x + seg.end_x) / 2.0, (seg.start_y + seg.end_y) / 2.0
        if mx < x0 - d or mx > x1 + d or my < y0 - d or my > y1 + d:
            continue
        if mid is None:
            mid = Point(mx, my)
        if r.zone.covers(mid) and (found is None or r.width_order >= found.width_order):
            found = r
    return found


def _raise_zone(area, layer, width):
    """{the split zones of the regions on ``layer`` whose track_width
    minimum is above ``width``} as one shape (cached), or None."""
    key = ('raise', layer, round(float(width), 9))
    memo = area.__dict__.setdefault('_raise_zones', {})
    if key not in memo:
        from shapely.ops import unary_union
        gs = [r.zone for r in area.regions
              if r.min_width is not None and r.zone is not None and layer in r.layers
              and r.min_width > width + 1e-9]
        memo[key] = unary_union(gs) if gs else None
    return memo[key]


def raise_pieces(area, seg, base_width: float):
    """``seg`` as the pieces it ships as where a region's track_width
    MINIMUM is above its width: split where it enters and leaves the area's
    split zone, each piece inside drawn at the minimum of the last region
    binding it, the rest as it was. None when nothing changes. A track
    narrower than ``base_width`` (the width the run draws its net at) was
    necked by the pass that laid it, to keep a clearance, and stays as it
    is; so does locked and sense-held copper."""
    from kicad_parser import is_immutable_copper
    if (getattr(seg, 'graphic', False) or is_immutable_copper(seg)
            or float(seg.width) < base_width - 1e-9):
        return None
    zone = _raise_zone(area, seg.layer, seg.width)
    if zone is None:
        return None
    ts = split_points(seg.start_x, seg.start_y, seg.end_x, seg.end_y, zone)
    pieces = split_segment(seg, ts) if ts else [seg]
    changed = bool(ts)
    for p in pieces:
        r = _raise_region(area, p)
        if r is not None and r.min_width > p.width + 1e-9:
            if p is seg:
                p = pieces[0] = _copy.copy(seg)
                if hasattr(p, 'uuid'):
                    p.uuid = ''
            p.width = r.min_width
            changed = True
    return pieces if changed else None


def run_base_width(config, net_id, layer) -> float:
    """The width the run draws ``net_id`` at on ``layer`` when nothing necks
    it: the net's own, or the layer's reserve width where that is narrower
    (a power trunk necked to the layer's width)."""
    return min(config.get_net_track_width(net_id, layer), config.route_reserve_width(layer))


def raise_tracks(segments, config, net_id) -> int:
    """Draw each of ``segments`` at a region's track_width minimum where the
    region binds it and the track is narrower (in place: ``segments`` is
    rewritten with the pieces, so pass the list that holds the route). The
    mirror of `narrow_tracks`: a `.kicad_dru` track_width rule is a window,
    and a track of the run is drawn inside it wherever the rule binds.
    Returns the pieces widened. Safe to call again on its own output."""
    area = getattr(config, 'area_clearance', None)
    if area is None or not segments or not any(
            r.min_width is not None for r in area.regions):
        return 0
    out, n = [], 0
    for seg in segments:
        pieces = raise_pieces(area, seg, run_base_width(config, net_id, seg.layer))
        if pieces is None:
            out.append(seg)
            continue
        n += sum(1 for p in pieces if p.width > seg.width + 1e-9)
        out.extend(pieces)
    segments[:] = out
    return n


def narrow_tracks(segments, config, net_id, pcb_data=None) -> int:
    """Neck each of ``segments`` to a room's track width where it needs it
    (in place: ``segments`` is rewritten with the pieces, so pass the list
    that holds the route, never a subset of it). A track is split where it
    enters and leaves the room grown by `NECK_REACH_STEPS` grid steps
    (`split_points` / `split_segment`, the helpers the tightened-area split
    uses), and each piece whose copper meets a room is drawn at the width of
    the last such room's rule; every other piece keeps the track's own width.
    Then, given the board (``pcb_data``), every stretch of a narrow piece
    where the net's own width keeps the clearance KiCad would hold it to is
    put back to that width -- so a track is narrow between the balls it
    squeezes past and full width elsewhere. A net routed wider than the
    run's reserve width keeps its width throughout: its search margin covers
    it in the room too. Locked and sense-held copper stays as drawn. Returns
    the pieces left narrow. Safe to call again on its own output.

    First, a track below a room's track_width MINIMUM is drawn at it there
    (`raise_tracks`): this is the one width pass of a route, and a rule's
    window binds on both sides."""
    area = getattr(config, 'area_clearance', None)
    if area is None or not segments:
        return 0
    raise_tracks(segments, config, net_id)
    if not any(r.width is not None for r in area.regions):
        return 0
    from kicad_parser import is_immutable_copper
    reach = NECK_REACH_STEPS * config.grid_step
    out, n = [], 0
    for seg in segments:
        zone = None
        if not getattr(seg, 'graphic', False) and not is_immutable_copper(seg) and (
                config.get_net_track_width(net_id, seg.layer)
                <= config.route_reserve_width(seg.layer) + 1e-9):
            zone = _neck_zone(area, seg.layer, seg.width, reach)
        if zone is None:
            out.append(seg)
            continue
        ts = split_points(seg.start_x, seg.start_y, seg.end_x, seg.end_y, zone)
        for piece in (split_segment(seg, ts) if ts else [seg]):
            w = room_width_of(area, _probe(piece, 0.0))
            if w is not None and w < piece.width - 1e-9:
                piece.width = w
                n += 1
            out.append(piece)
    segments[:] = out
    if pcb_data is not None:
        return _widen_where_fits(segments, config, net_id, pcb_data, area)
    return n


def _probe(seg, width):
    """A copy of ``seg`` at ``width``."""
    p = _copy.copy(seg)
    p.width = width
    return p


def _hole_room(pcb_data, net_id, seg, hole: float) -> float:
    """The edge gap of track ``seg`` to the nearest hole it must keep the
    board's copper-to-hole floor ``hole`` from (a foreign via's or plated
    pad's drill, any non-plated drill), minus that floor; 1e9 without one."""
    if hole <= 0.0:
        return 1e9
    from geometry_utils import point_to_segment_distance
    x0, x1 = sorted((seg.start_x, seg.end_x))
    y0, y1 = sorted((seg.start_y, seg.end_y))
    reach = hole + seg.width / 2.0 + 2.0
    best = 1e9
    holes = [(v.x, v.y, v.drill) for v in getattr(pcb_data, 'vias', None) or ()
             if v.net_id != net_id and getattr(v, 'drill', 0)]
    for pads in (getattr(pcb_data, 'pads_by_net', None) or {}).values():
        for p in pads:
            d = float(getattr(p, 'drill', 0) or 0.0)
            if d and (p.net_id != net_id or getattr(p, 'pad_type', '') == 'np_thru_hole'):
                hx = p.hole_x if getattr(p, 'hole_x', None) is not None else p.global_x
                hy = p.hole_y if getattr(p, 'hole_y', None) is not None else p.global_y
                holes.append((hx, hy, d))
    for hx, hy, d in holes:
        if hx < x0 - reach - d or hx > x1 + reach + d or hy < y0 - reach - d or hy > y1 + reach + d:
            continue
        g = (point_to_segment_distance(hx, hy, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
             - d / 2.0 - seg.width / 2.0 - hole)
        best = min(best, g)
    return best


def _widen_where_fits(segments, config, net_id, pcb_data, area) -> int:
    """Put the narrow pieces of a room back to the net's width wherever
    that width keeps, by `WIDEN_SPARE`, the clearance KiCad holds the piece
    to there, judged one grid step of track at a time -- priced per item through ``config`` (the room's value where
    the room binds the piece or its neighbour, the class value elsewhere),
    and the board's copper-to-hole floor against holes. Returns the pieces
    still narrow."""
    import math
    from single_ended_routing import _terminal_room
    from obstacle_map import resolve_hole_clearance
    hole = float(resolve_hole_clearance(pcb_data, config) or 0.0)
    # one grid step: the router's own resolution, so a neck ends within a
    # step of where the full width stops fitting
    step = config.grid_step
    out, narrow = [], 0
    for seg in segments:
        full = config.get_net_track_width(net_id, seg.layer)
        a, b = (seg.start_x, seg.start_y), (seg.end_x, seg.end_y)
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if (getattr(seg, 'graphic', False) or seg.width >= full - 1e-9
                or not is_room_neck(area, seg)):
            out.append(seg)
            continue
        if length < 1e-6:
            narrow += 1
            out.append(seg)
            continue
        k = max(1, int(math.ceil(length / step)))
        ts = [j / k for j in range(1, k)]
        chunks = split_segment(seg, ts) if ts else [_copy.copy(seg)]
        widths = []
        for c in chunks:
            probe = _probe(c, full)
            own, d, edge_room, _sd = _terminal_room(probe, (), pcb_data, net_id, config)
            fits = (d - full / 2.0 >= own + WIDEN_SPARE
                    and edge_room - full / 2.0 >= WIDEN_SPARE
                    and _hole_room(pcb_data, net_id, probe, hole) >= WIDEN_SPARE)
            widths.append(full if fits else seg.width)
        # merge runs of one width back into one piece
        runs, t0 = [], 0.0
        for j, w in enumerate(widths):
            t1 = 1.0 if j == k - 1 else ts[j]
            if runs and abs(runs[-1][2] - w) < 1e-9:
                runs[-1] = (runs[-1][0], t1, w)
            else:
                runs.append((t0, t1, w))
            t0 = t1
        cuts = [r[1] for r in runs[:-1]]
        pieces = split_segment(seg, cuts) if cuts else [seg]
        for piece, (_t0, _t1, w) in zip(pieces, runs):
            piece.width = w
            narrow += int(w < full - 1e-9)
            out.append(piece)
    segments[:] = out
    return narrow


_PART_FLOORS = {}


def part_region_floors(pcb_data, footprint, layers, clearance: float,
                       track_width: float, what: str = 'escape'):
    """(clearance, track width, lines) a generator that lays copper from one
    part's pads -- a fan-out, a bus between two parts -- holds that copper
    to, floored at the rule regions the part's pad field stands in on
    ``layers``: the largest clearance a region sets above ``clearance`` and
    the largest track_width minimum above ``track_width``. Such an engine
    spaces its copper at one clearance and draws it at one width, so it
    composes as it does over a layer rule: tighten only (a region that
    RELAXES leaves the values as they are, the wider side). ``lines`` say
    what was raised and by which rule, ``what`` naming the copper (the
    part's "escape", its "bus"). The values come back unchanged without a
    region there. Never raises."""
    key = (id(pcb_data), getattr(footprint, 'reference', None), tuple(layers or ()),
           round(float(clearance), 9), round(float(track_width), 9), what)
    got = _PART_FLOORS.get(key)
    if got is not None and got[0] is pcb_data:
        return got[1]
    out = (clearance, track_width, [])
    try:
        out = _part_region_floors(pcb_data, footprint, layers, clearance, track_width,
                                  what)
    except Exception as e:                                      # noqa: BLE001
        out = (clearance, track_width,
               [f"Rule regions over {getattr(footprint, 'reference', '?')}'s pads could "
                f"not be read ({type(e).__name__}: {e}); the {what} keeps its values"])
    if len(_PART_FLOORS) > 16:
        _PART_FLOORS.clear()
    _PART_FLOORS[key] = (pcb_data, out)
    return out


def _part_regions(pcb_data, footprint, layers, clearance, track_width):
    """[(region, [(area or courtyard, its rule)])]: the rule regions a run at
    ``clearance`` and ``track_width`` reads on ``layers``, each with the
    areas / courtyards of it that ``footprint``'s pad field stands in."""
    import contextlib
    import io
    from shapely.geometry import box
    import os
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    pads = [p for p in footprint.pads if getattr(p, 'pad_type', '') != 'np_thru_hole']
    path = getattr(pcb_data, 'source_path', '') or ''
    if (not copper or not pads or not path
            or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru')):
        return []
    from routing_config import GridRouteConfig
    from kicad_dru import install_layer_clearances
    cfg = GridRouteConfig(layers=copper, clearance=clearance, track_width=track_width)
    with contextlib.redirect_stdout(io.StringIO()):
        install_layer_clearances(cfg, None, None, pcb_data)
    area = getattr(cfg, 'area_clearance', None)
    if area is None:
        return []
    field = box(min(p.global_x - p.size_x / 2.0 for p in pads),
                min(p.global_y - p.size_y / 2.0 for p in pads),
                max(p.global_x + p.size_x / 2.0 for p in pads),
                max(p.global_y + p.size_y / 2.0 for p in pads))
    on = set(layers or copper)
    out = []
    for r in area.regions:
        if not (set(r.layers) & on):
            continue
        # the areas / courtyards of the region the field itself stands in
        hit = [(name, rule) for name, rule, outline in r.parts if outline.intersects(field)]
        if hit:
            out.append((r, hit))
    return out


def part_rule_width_minimum(pcb_data, footprint, layers, clearance: float,
                            above: float):
    """The largest track_width MINIMUM above ``above`` that a rule region
    ``footprint``'s pad field stands in sets on ``layers``, as the board's
    rules file says it -- not raised to the fab floor, as the region's own
    `min_width` is: what a generator that steps its width down a ladder of
    its own must not go below there (`part_region_floors` floors the width
    it starts at). None where no region sets one. Never raises."""
    try:
        got = [r.rule_min_width for r, _hit in
               _part_regions(pcb_data, footprint, layers, clearance, above)
               if r.rule_min_width is not None and r.rule_min_width > above + 1e-9]
    except Exception:                                           # noqa: BLE001
        return None
    return max(got, default=None)


def _part_region_floors(pcb_data, footprint, layers, clearance, track_width,
                        what='escape'):
    c, w, lines = clearance, track_width, []
    ref = getattr(footprint, 'reference', '?')
    for r, hit in _part_regions(pcb_data, footprint, layers, clearance, track_width):
        rule = "', '".join(dict.fromkeys(ru for _n, ru in hit))
        where = _where([n for n, _ru in hit], r.courtyard)
        if r.value is not None and r.value > c + 1e-9:
            lines.append(f".kicad_dru rule '{rule}': {ref}'s {what} is spaced at its "
                         f"clearance in {where}, {c:g} -> {r.value:g} mm")
            c = r.value
        if r.min_width is not None and r.min_width > w + 1e-9:
            lines.append(f".kicad_dru rule '{rule}': {ref}'s {what} is drawn at its "
                         f"track_width minimum in {where}, {w:g} -> {r.min_width:g} mm")
            w = r.min_width
    return c, w, lines


def install(config, pcb_data) -> None:
    """Read the board's area clearance rules onto ``config`` (both fronts,
    from `kicad_dru.install_layer_clearances`). Never raises into an engine."""
    rules = getattr(config, 'rules', None)
    key = _derive_key(rules, pcb_data, config)
    held = getattr(config, 'area_clearance', None)
    if held is not None and getattr(held, '_key', None) == key:
        return          # installed already: the maps built on it must keep it
    try:
        got = _DERIVED.get(key)
        if got is not None and got[0] is rules and got[1] is pcb_data:
            area = got[2]
        else:
            area = derive(rules, pcb_data, config)
            if area is not None:
                area._key = key
            if len(_DERIVED) > 8:
                _DERIVED.clear()
            _DERIVED[key] = (rules, pcb_data, area)
    except Exception as e:                                      # noqa: BLE001
        print(f"  ERROR: the board's area clearance rules could not be set up "
              f"({type(e).__name__}: {e}); this run routes WITHOUT them")
        area = None
    # every rule the report named as routed to must have its region here
    named = {r.name for r in (getattr(rules, 'rules', None) or [])
             if 'tracks and vias are routed to it there' in (r.honoured or '')}
    missing = sorted(named) if not (area and area.regions) else []
    if missing:
        print(f"  ERROR: area clearance rule(s) {', '.join(repr(n) for n in missing)} "
              f"were reported as routed to but have no region in this step; it "
              f"routes WITHOUT them")
    if area is not None:
        key = (getattr(pcb_data, 'source_path', '') or '', tuple(area.skipped))
        if area.skipped and key not in _ANNOUNCED:
            _ANNOUNCED.add(key)
            for name, why in area.skipped:
                kind, _, why = why.partition(': ')
                if not kind.startswith('courtyard '):
                    kind = f"area {kind}"
                print(f"  .kicad_dru rule '{name}': its {kind} is NOT routed "
                      f"to ({why}); check_drc grades it")
        if not area.regions:
            area = None
    config.area_clearance = area


def _ast_netclasses(node, out):
    """Net-class names an AST compares with ``A.NetClass == '...'``."""
    if not isinstance(node, tuple) or not node:
        return
    if (node[0] == 'cmp' and node[1] == '=='
            and isinstance(node[2], tuple) and node[2][:2] == ('prop', 'A')
            and len(node[2]) > 2 and node[2][2] == 'netclass'
            and isinstance(node[3], tuple) and node[3][0] == 'lit'):
        out.add(str(node[3][1]))
        return
    for child in node[1:]:
        _ast_netclasses(child, out)


def _ast_courtyards(node, out, negated=False, want_negated=True):
    """Courtyard patterns on A. ``want_negated`` selects ``!intersects``."""
    if not isinstance(node, tuple) or not node:
        return
    if node[0] == 'not':
        _ast_courtyards(node[1], out, not negated, want_negated)
        return
    if (node[0] == 'courtyard' and node[1] == 'A'
            and bool(negated) == bool(want_negated)):
        out.add((node[3], node[2]))
        return
    for child in node[1:]:
        _ast_courtyards(child, out, negated, want_negated)


def _ast_negated_courtyards(node, out, negated=False):
    """Courtyard patterns under ``!A.intersectsCourtyard(...)``."""
    _ast_courtyards(node, out, negated, want_negated=True)


def inside_courtyard_track_min(config, net_id, layer=None) -> float:
    """Lowest inside-courtyard track_width min that binds ``net_id``.

    0.0 when no such rule binds the net. This is the neck floor: outside the
    courtyard the outside rule still holds the design width."""
    rules = getattr(config, 'rules', None)
    if rules is None:
        return 0.0
    held = getattr(config, '_inside_courtyard_width', None)
    key_rules = id(rules)
    if held is None or held[0] != key_rules:
        held = (key_rules, {})
        config._inside_courtyard_width = held
    cache = held[1]
    key = (net_id, layer)
    if key in cache:
        return cache[key]
    members = set((getattr(rules, 'memberships', None) or {}).get(net_id) or ())
    copper = list(getattr(config, 'layers', None) or ())
    best = None
    for rule in getattr(rules, 'rules', ()) or ():
        if 'track_width' not in (rule.constraints or {}):
            continue
        ast = getattr(rule, 'courtyard_condition', None)
        if ast is None:
            continue
        classes, patterns = set(), set()
        _ast_netclasses(ast, classes)
        _ast_courtyards(ast, patterns, want_negated=False)
        if not classes or not patterns or not (classes & members):
            continue
        lo = (rule.constraints.get('track_width') or {}).get('min')
        if lo is None:
            continue
        on = rule.layers_for(copper) if hasattr(rule, 'layers_for') else None
        layers = copper if on is None else [l for l in copper if l in on]
        if layer is not None and layer not in layers:
            continue
        best = float(lo) if best is None else min(best, float(lo))
    cache[key] = float(best or 0.0)
    return cache[key]


def outside_courtyard_width(config, pcb_data, net_id) -> Optional[Dict[str, float]]:
    """``{layer: min width}`` a net-class ``!intersectsCourtyard`` track_width
    rule holds ``net_id`` to outside those courtyards. None when no such rule
    binds the net. The inside rule (neck allowed where the copper overlaps a
    courtyard) is left alone: this floor is only the outside half."""
    rules = getattr(config, 'rules', None)
    if rules is None or pcb_data is None:
        return None
    held = getattr(config, '_outside_courtyard_width', None)
    key_rules = id(rules)
    if held is None or held[0] != key_rules:
        held = (key_rules, {})
        config._outside_courtyard_width = held
    cache = held[1]
    if net_id in cache:
        return cache[net_id]
    members = set((getattr(rules, 'memberships', None) or {}).get(net_id) or ())
    copper = list(getattr(config, 'layers', None) or ())
    found = {}
    for rule in getattr(rules, 'rules', ()) or ():
        if 'track_width' not in (rule.constraints or {}):
            continue
        ast = getattr(rule, 'courtyard_condition', None)
        if ast is None:
            continue
        classes, patterns = set(), set()
        _ast_netclasses(ast, classes)
        _ast_negated_courtyards(ast, patterns)
        if not classes or not patterns or not (classes & members):
            continue
        lo = (rule.constraints.get('track_width') or {}).get('min')
        if lo is None:
            continue
        on = rule.layers_for(copper) if hasattr(rule, 'layers_for') else None
        layers = copper if on is None else [l for l in copper if l in on]
        for layer in layers:
            found[layer] = max(found.get(layer, 0.0), float(lo))
        found.setdefault('_patterns', set()).update(patterns)
    if not found:
        cache[net_id] = None
        return None
    cache[net_id] = found
    return found


def _courtyard_union(config, pcb_data, patterns):
    """Union of the courtyards ``patterns`` name, cached on ``config``."""
    key = tuple(sorted(patterns))
    held = getattr(config, '_courtyard_width_union', None)
    if held is not None and held[0] == key:
        return held[1]
    rules = getattr(config, 'rules', None)
    path = (getattr(pcb_data, 'source_path', '') or getattr(rules, 'source', '')
            or '')
    union = None
    try:
        index = rules.courtyard_index(pcb_data, path or None,
                                      kinds=('track_width', 'clearance'))
        if index is not None and index.available:
            from shapely.ops import unary_union
            geoms = []
            for pattern, side in patterns:
                for _ref, _s, geom in index.outlines(pattern, side):
                    geoms.append(geom)
            if geoms:
                union = unary_union(geoms)
    except Exception:                                          # noqa: BLE001
        union = None
    config._courtyard_width_union = (key, union)
    return union


def _gate_occupancy(obstacles, gx0, gy0, gx1, gy1, layer):
    """Boolean occupancy of ``is_blocked`` over the board grid window."""
    nx = gx1 - gx0 + 1
    ny = gy1 - gy0 + 1
    occ = np.zeros((nx, ny), dtype=np.bool_)
    sure = getattr(obstacles, 'rect_surely_free', None)
    blocked = obstacles.is_blocked
    tile = 32
    gx = gx0
    while gx <= gx1:
        hx = min(gx + tile - 1, gx1)
        gy = gy0
        while gy <= gy1:
            hy = min(gy + tile - 1, gy1)
            free = False
            if sure is not None:
                try:
                    free = bool(sure(gx, hx, gy, hy, layer))
                except Exception:                              # noqa: BLE001
                    free = False
            if not free:
                for cx in range(gx, hx + 1):
                    ix = cx - gx0
                    for cy in range(gy, hy + 1):
                        if blocked(cx, cy, layer):
                            occ[ix, cy - gy0] = True
            gy = hy + 1
        gx = hx + 1
    return occ


def _gate_dilate(occ, margin):
    """Cells whose Euclidean disc of ``margin`` hits an occupied cell."""
    radius = float(margin or 0.0)
    if radius <= 0.0:
        return occ
    rc = int(math.ceil(radius))
    yy, xx = np.ogrid[-rc:rc + 1, -rc:rc + 1]
    footprint = (xx * xx + yy * yy) <= (radius * radius + 1e-9)
    try:
        from scipy.ndimage import binary_dilation
        return binary_dilation(occ, structure=footprint)
    except Exception:                                          # noqa: BLE001
        out = occ.copy()
        xs, ys = np.nonzero(footprint)
        xs = xs - rc
        ys = ys - rc
        nx, ny = occ.shape
        for dx, dy in zip(xs.tolist(), ys.tolist()):
            if dx == 0 and dy == 0:
                continue
            src_x0 = max(0, -dx)
            src_x1 = nx - max(0, dx)
            src_y0 = max(0, -dy)
            src_y1 = ny - max(0, dy)
            dst_x0 = max(0, dx)
            dst_y0 = max(0, dy)
            out[dst_x0:dst_x0 + (src_x1 - src_x0),
                dst_y0:dst_y0 + (src_y1 - src_y0)] |= occ[src_x0:src_x1, src_y0:src_y1]
        return out


def _wide_illegal_mask(obstacles, config, gx0, gy0, gx1, gy1, layer, margin):
    """Wide-track illegality for one layer, cached while the map is unchanged."""
    try:
        stamp = obstacles.get_stats()[0]
    except Exception:                                          # noqa: BLE001
        stamp = None
    key = (id(obstacles), stamp, layer, round(float(margin or 0.0), 6),
           gx0, gy0, gx1, gy1)
    held = getattr(config, '_wide_illegal_cache', None)
    if held is not None and held[0] == key:
        return held[1], held[2]
    occ = _gate_occupancy(obstacles, gx0, gy0, gx1, gy1, layer)
    illegal = _gate_dilate(occ, margin)
    config._wide_illegal_cache = (key, occ, illegal)
    return occ, illegal


def install_outside_width_gate(obstacles, config, pcb_data, net_id, neck_w,
                               wide_margin):
    """Block neck cells where the design width is required and does not fit.

    A neck is allowed only where its copper still overlaps a courtyard (the
    inside width rule). Outside that halo the outside width must fit.
    Returns the cell array for `release_outside_width_gate`, or None when no
    rule binds this net."""
    spec = outside_courtyard_width(config, pcb_data, net_id)
    if not spec or obstacles is None or pcb_data is None:
        return None
    patterns = spec.get('_patterns') or ()
    union = _courtyard_union(config, pcb_data, patterns)
    if union is None:
        return None
    step = float(config.grid_step)
    bounds = getattr(getattr(pcb_data, 'board_info', None), 'board_bounds', None)
    if not bounds:
        return None
    # Halo is the inside-rule neck, not the current ladder rung. A 0.60 mm
    # rung must not treat copper that no longer overlaps the courtyard as a
    # legal neck: KiCad binds that copper to the outside minimum.
    inside_w = inside_courtyard_track_min(config, net_id)
    halo_w = inside_w if inside_w > 0.0 else float(neck_w)
    halo = max(halo_w, 0.0) / 2.0
    try:
        from shapely import contains_xy
        neck_zone = union.buffer(halo + 1e-6)
    except Exception:                                          # noqa: BLE001
        return None
    x0, y0, x1, y1 = bounds
    gx0 = int(math.floor(x0 / step)) - 1
    gy0 = int(math.floor(y0 / step)) - 1
    gx1 = int(math.ceil(x1 / step)) + 1
    gy1 = int(math.ceil(y1 / step)) + 1
    layers = list(config.layers)
    parts = []
    t0 = time.perf_counter()
    nx = gx1 - gx0 + 1
    ny = gy1 - gy0 + 1
    xs = (np.arange(gx0, gx1 + 1, dtype=np.float64) * step)[:, None]
    ys = (np.arange(gy0, gy1 + 1, dtype=np.float64) * step)[None, :]
    xx = np.broadcast_to(xs, (nx, ny))
    yy = np.broadcast_to(ys, (nx, ny))
    halo_mask = contains_xy(neck_zone, xx, yy)
    neck_ok = halo_mask
    for li, layer in enumerate(layers):
        need = spec.get(layer)
        if need is None or float(neck_w) >= float(need) - 1e-9:
            continue
        margin = wide_margin
        if isinstance(wide_margin, (list, tuple)):
            margin = wide_margin[li] if li < len(wide_margin) else 0.0
        margin = float(margin or 0.0)
        occ, illegal = _wide_illegal_mask(
            obstacles, config, gx0, gy0, gx1, gy1, li, margin)
        stamp = (~occ) & illegal & (~neck_ok)
        ix, iy = np.nonzero(stamp)
        if len(ix):
            parts.append(np.column_stack((
                ix.astype(np.int32) + gx0,
                iy.astype(np.int32) + gy0,
                np.full(ix.shape, li, dtype=np.int32))))
    arr = (np.vstack(parts) if parts
           else np.zeros((0, 3), dtype=np.int32))
    elapsed = time.perf_counter() - t0
    if elapsed >= 0.5 or len(arr):
        print(f"  outside-width gate: {len(arr)} cell(s) in {elapsed:.2f}s")
    if not len(arr):
        return arr
    obstacles.add_blocked_cells_batch(arr)
    return arr


def release_outside_width_gate(obstacles, cells) -> None:
    """Drop the cells `install_outside_width_gate` added."""
    if obstacles is None or cells is None or len(cells) == 0:
        return
    obstacles.remove_blocked_cells_batch(cells)
