"""
Obstacle map building functions for PCB routing.

Builds GridObstacleMap objects from PCB data, adding obstacles for segments,
vias, pads, BGA exclusion zones, and routed paths.
"""
from __future__ import annotations

from typing import List, Optional, Tuple, Dict, Set, Union
from dataclasses import dataclass, field
import env_knobs
import numpy as np
from collections import OrderedDict
import math

from kicad_parser import PCBData, Segment, Via, Pad, pad_drill_circles, pad_drill_capsule, \
    plated_drill_exposed, flush_drill_peg
from routing_config import GridRouteConfig, GridCoord, extra_on_layer, extra_layer_groups, own_net_hole_spacing
import routing_defaults as defaults
import rules_said
from mask_openings import keep as mask_keep
from routing_utils import build_layer_map, iter_pad_blocked_cells, pad_blocked_cells_array, \
    circle_offsets, segment_blocked_cells_array, segment_blocked_spans, GRID_TIE_EPS, \
    capsule_axis_gap_cells, disc_shape, kept_shape, pad_shape
from net_queries import expand_pad_layers
from progress_stages import tick

# Import Rust router
import sys
import os
import time
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from geometry_utils import via_span_layer_indices
from area_clearance import composed as _area_composed

try:
    from grid_router import GridObstacleMap
except ImportError:
    # Will fail at runtime if not available
    GridObstacleMap = None


class _StaticViaRecord:
    """A Python-side copy of the via cells a ``_StaticStampProxy`` put in the
    static via bitmap, over the board's grid box (cells outside it are simply
    not recorded). #530 rung sub-builds use it to leave out via cells the
    parent already blocks statically: ``is_via_blocked_rung`` ORs the static
    bitmap into every rung, and that bitmap is never cleared, so such a cell
    is blocked at every rung whether or not the rung map holds it. On a large
    board that was ~30M redundant refcounted rows per rung -- copied through a
    Python list of tuples into the base and carried by every working clone."""
    __slots__ = ("ox", "oy", "grid")

    def __init__(self, gx_lo, gy_lo, nx, ny):
        self.ox, self.oy = int(gx_lo), int(gy_lo)
        self.grid = np.zeros((int(ny), int(nx)), dtype=bool)

    @classmethod
    def for_board(cls, pcb_data, coord, margin_cells=400):
        bb = getattr(pcb_data.board_info, 'board_bounds', None)
        if not bb:
            return None
        x0, y0 = coord.to_grid(bb[0], bb[1])
        x1, y1 = coord.to_grid(bb[2], bb[3])
        gx_lo, gy_lo = min(x0, x1) - margin_cells, min(y0, y1) - margin_cells
        nx = abs(x1 - x0) + 2 * margin_cells + 1
        ny = abs(y1 - y0) + 2 * margin_cells + 1
        if nx * ny > 400_000_000:     # >400 MB of bools: not worth it
            return None
        return cls(gx_lo, gy_lo, nx, ny)

    def _idx(self, xy):
        xy = np.asarray(xy).reshape(-1, 2)
        ix = xy[:, 0].astype(np.int64) - self.ox
        iy = xy[:, 1].astype(np.int64) - self.oy
        ok = (ix >= 0) & (iy >= 0) & (ix < self.grid.shape[1]) & (iy < self.grid.shape[0])
        return ix, iy, ok

    def add_cells(self, xy):
        ix, iy, ok = self._idx(xy)
        self.grid[iy[ok], ix[ok]] = True

    def add_spans(self, spans):
        from obstacle_cache import expand_via_spans
        a = np.asarray(spans, dtype=np.int32).reshape(-1, 3)
        if len(a):
            self.add_cells(expand_via_spans(a))

    def covered(self, xy):
        """Bool mask: which (gx, gy) rows are in the recorded static set."""
        ix, iy, ok = self._idx(xy)
        out = np.zeros(len(ix), dtype=bool)
        out[ok] = self.grid[iy[ok], ix[ok]]
        return out


def _builds_rung_passes(config, pcb_data) -> bool:
    """True when ``build_base_obstacle_map`` will run at least one #530 rung
    sub-build for this config -- the only reader of a ``_StaticViaRecord``, so
    a board with no per-net via rung never pays for one (up to 400 MB)."""
    try:
        from obstacle_cache import via_rungs, _small_via_pair
        n = len(via_rungs(config, pcb_data))
        if n and _small_via_pair(config, pcb_data) is not None:
            n -= 1          # the #568 small rung is not sub-built
        return n > 0
    except Exception:       # noqa: BLE001 -- the rung loop reports its own failure
        return False


class _StaticStampProxy:
    """#422: transparent wrapper that redirects every blocked-cell/via ADD to the
    permanent static keep-out bitmap (``add_static_blocked_*``) instead of the
    refcount hashmaps. Used to build a BASE obstacle map whose cells are all
    permanent for the run (non-target, non-rippable copper + board geometry; base
    is never mutated after construction, and target/rippable nets live in the
    per-net caches added to a CLONE of base). Stamping straight to the bitmap
    avoids ever materialising the multi-million-entry dynamic hashmap for base,
    so its later working clone carries base as ~1 bit/cell. All other methods
    (cost maps, BGA zones, source/target, is_blocked, ...) pass through unchanged.
    Byte-identical: is_blocked/is_via_blocked OR the static bitmap, so a
    statically stamped cell blocks exactly as a refcount entry would."""
    __slots__ = ("_real", "via_record")

    def __init__(self, real, via_record=None):
        object.__setattr__(self, "_real", real)
        object.__setattr__(self, "via_record", via_record)

    def unwrap(self):
        return self._real

    def add_blocked_cell(self, gx, gy, layer):
        self._real.add_static_blocked_cell(gx, gy, layer)

    def add_blocked_via(self, gx, gy):
        self._real.add_static_blocked_via(gx, gy)
        if self.via_record is not None:
            self.via_record.add_cells([[gx, gy]])

    def add_blocked_cells_batch(self, cells):
        self._real.add_static_blocked_cells_batch(cells)

    def add_blocked_vias_batch(self, vias):
        self._real.add_static_blocked_vias_batch(vias)
        if self.via_record is not None:
            self.via_record.add_cells(vias)

    def add_blocked_cell_spans_batch(self, spans):
        self._real.add_static_blocked_cell_spans_batch(spans)

    def add_blocked_via_spans_batch(self, spans):
        self._real.add_static_blocked_via_spans_batch(spans)
        if self.via_record is not None:
            self.via_record.add_spans(spans)

    # Static via adds made by name (board edge / cutout bands) go to the same
    # bitmap, so they are recorded too.
    def add_static_blocked_via(self, gx, gy):
        self._real.add_static_blocked_via(gx, gy)
        if self.via_record is not None:
            self.via_record.add_cells([[gx, gy]])

    def add_static_blocked_vias_batch(self, vias):
        self._real.add_static_blocked_vias_batch(vias)
        if self.via_record is not None:
            self.via_record.add_cells(vias)

    def add_static_blocked_via_spans_batch(self, spans):
        self._real.add_static_blocked_via_spans_batch(spans)
        if self.via_record is not None:
            self.via_record.add_spans(spans)

    def __getattr__(self, name):
        return getattr(self._real, name)


class _Stamps:
    """WHAT A BUILD BLOCKS, kept to be stamped in one call: shapes, columns of cells each (rows x, y from, y to: a track's
    keep-out as it lies on the grid, a round via's or a pad's as seen from its middle: routing_utils.columns_of), at their places
    on a layer, or at PLACES, where a via may not stand. The counts of a map are sums, so the order they are stamped in is
    immaterial."""
    PLACES = -1

    def __init__(self):
        self.shapes, self.at, self._number = [], [], {}

    def add(self, shape, layer_idx, gx=0, gy=0):
        k = self._number.get(id(shape))
        if k is None:
            k = self._number[id(shape)] = len(self.shapes)     # (kept in the list: no other has its id)
            self.shapes.append(shape)
        self.at.append((k, gx, gy, layer_idx))

    def stamp_all(self, obstacles):
        """all of it on the map, or on what stands before it (a rule region's filter, a rung's sub-build) or in its place: columns
        to one that takes them, cells to one that keeps those (a net's cache)"""
        if not self.at:
            return
        at = np.array(self.at, dtype=np.int32)
        if type(obstacles) is GridObstacleMap:
            obstacles.add_blocked_shapes(self.shapes, at)
        elif type(obstacles) is _StaticStampProxy and obstacles.via_record is None:
            obstacles.unwrap().add_static_blocked_shapes(self.shapes, at)
        else:
            for layer_idx in np.unique(at[:, 3]).tolist():
                rows = np.concatenate([self.shapes[k] + np.array([x, y, y], dtype=np.int32)
                                       for k, x, y, layer in self.at if layer == layer_idx])
                if layer_idx == self.PLACES and not hasattr(obstacles, 'add_blocked_via_spans_batch'):
                    from obstacle_cache import expand_via_spans
                    obstacles.add_blocked_vias_batch(expand_via_spans(rows))
                elif layer_idx == self.PLACES:
                    obstacles.add_blocked_via_spans_batch(np.ascontiguousarray(rows))
                else:
                    obstacles.add_blocked_cell_spans_batch(np.ascontiguousarray(
                        np.column_stack([rows, np.full(len(rows), layer_idx, dtype=np.int32)])))
        self.__init__()


class _RungPassStampProxy:
    """#1226: the map of a #530 rung sub-build. The sub-build's DYNAMIC via
    cells are what get copied into rung r, but the board edge, cutout and
    milled-contour bands stamp the STATIC bitmap directly -- and a rung-r
    query reads the PARENT's static bitmap, stamped at the run via. A larger
    per-net via could then sit (rung - run)/2 inside the edge clearance. Here
    every static VIA add lands in the dynamic map instead, so the copy carries
    the band at the rung's own via (track cells do not depend on the via and
    stay static).

    ``parent_static`` (a _StaticViaRecord, or None): the parent build stamped
    its copper into the STATIC bitmap, which every rung query ORs in
    (``is_via_blocked_rung``) and which is never cleared. A via cell the
    parent holds statically is then blocked at every rung already, so the
    via adds below leave it out of this map -- same answer at every rung, far
    fewer refcounted rows. ``add_pour_barrier_obstacles`` also skips island
    interiors outright (``parent_static_covers``)."""
    __slots__ = ("_real", "parent_static", "offered")

    def __init__(self, real, parent_static=None):
        object.__setattr__(self, "_real", real)
        object.__setattr__(self, "parent_static", parent_static)
        object.__setattr__(self, "offered", [0])   # via rows offered, filtered or not

    @property
    def parent_static_covers(self):
        return self.parent_static is not None

    def _uncovered(self, vias):
        a = np.asarray(vias, dtype=np.int32).reshape(-1, 2)
        self.offered[0] += len(a)
        if self.parent_static is None or not len(a):
            return a
        return np.ascontiguousarray(a[~self.parent_static.covered(a)])

    def add_blocked_via(self, gx, gy):
        self.offered[0] += 1
        if self.parent_static is None or not self.parent_static.covered([[gx, gy]])[0]:
            self._real.add_blocked_via(gx, gy)

    def add_blocked_vias_batch(self, vias):
        a = self._uncovered(vias)
        if len(a):
            self._real.add_blocked_vias_batch(a)

    def add_blocked_via_spans_batch(self, spans):
        if self.parent_static is None:
            self._real.add_blocked_via_spans_batch(spans)
            return
        from obstacle_cache import expand_via_spans
        sp = np.asarray(spans, dtype=np.int32).reshape(-1, 3)
        if len(sp):
            self.add_blocked_vias_batch(expand_via_spans(sp))

    def add_static_blocked_via(self, gx, gy):
        self.add_blocked_via(gx, gy)

    def add_static_blocked_vias_batch(self, vias):
        self.add_blocked_vias_batch(vias)

    # Track cells are DROPPED. The parent reads only this sub-map's rung-0
    # via cells (`blocked_via_cells_at_rung(0)`), and a track keep-out does not
    # depend on the via size, so every track row here was refcounted into a
    # hashmap that was then discarded: ~82M rows (~90 s) on a 1226-via 6-layer
    # board at a 0.025 mm grid, for nothing. Same discipline as _RungViaSink.
    def add_blocked_cell(self, gx, gy, layer):
        pass

    def add_blocked_cells_batch(self, cells):
        pass

    def add_blocked_cell_spans_batch(self, spans):
        pass

    def add_static_blocked_cell(self, gx, gy, layer):
        pass

    def add_static_blocked_cells_batch(self, cells):
        pass

    def add_static_blocked_cell_spans_batch(self, spans):
        pass

    def add_static_blocked_via_spans_batch(self, spans):
        self._real.add_blocked_via_spans_batch(spans)

    def __getattr__(self, name):
        return getattr(self._real, name)


#: Shared empty set for the #908 own-pad lift lookup, so the hot segment
#: loop allocates nothing per row.
_EMPTY_NETS = frozenset()

def _obstacle_progress_reporter(progress_callback, label: str = ""):
    """Throttled sub-phase progress for the base obstacle build (#556).

    Returns ``report(phase, i, n, force=False)``: forwards to
    ``progress_callback(i, n, "Obstacles: <phase>")`` at most ~4x/s (the GUI
    renders (i, n) as a percentage and the repeated calls keep its gauge
    alive), and prints a throttled log line at most every ~5s so a
    minutes-long build is visibly progressing in the logfile without
    spamming fast builds (sub-second builds print nothing). Reporting only:
    the map contents are untouched."""
    t0 = time.time()
    last_cb = [0.0]
    last_print = [t0]
    # Per-phase wall clock: a phase runs from its first report to the next
    # phase's first report. Phases of 1 s or more are logged as they end and
    # summarised by ``report.finish()``, so a slow stage says which one it was
    # (the throttled i/n lines alone could not: a phase with no inner loop
    # printed nothing at all).
    cur = [None, t0]          # [phase, its start time]
    spent: List[Tuple[str, float]] = []
    tag = f"obstacles[{label}]" if label else "obstacles"

    def _close(now):
        if cur[0] is not None:
            dt = now - cur[1]
            spent.append((cur[0], dt))
            if dt >= 1.0:
                print(f"  {tag}: {cur[0]} done in {dt:.1f}s "
                      f"({now - t0:.0f}s elapsed)", flush=True)
                last_print[0] = now

    def report(phase: str, i: int, n: int, force: bool = False):
        now = time.time()
        if phase != cur[0]:
            _close(now)
            cur[0], cur[1] = phase, now
        if not progress_callback:
            tick()          # (a map a pass deep in a run builds: a rescue's window)
        elif force or now - last_cb[0] >= 0.25:
            last_cb[0] = now
            progress_callback(i, n, f"Obstacles: {phase}")
        if now - last_print[0] >= 5.0:
            last_print[0] = now
            print(f"  {tag}: {phase} {i}/{n} ({now - t0:.0f}s elapsed)",
                  flush=True)

    def finish():
        now = time.time()
        _close(now)
        cur[0] = None
        total = now - t0
        if total >= 1.0:
            parts = ", ".join(f"{p} {dt:.1f}s" for p, dt in spent if dt >= 0.5)
            print(f"  {tag}: built in {total:.1f}s"
                  + (f" ({parts})" if parts else ""), flush=True)

    report.finish = finish
    return report


class DeltaIneligible(Exception):
    """A net whose map `incremental_net_map` cannot derive from a shared base."""


def net_map_clearance_floor(config, net_clearances, net_id) -> float:
    """The routing-side clearance floor of a build for `net_id` alone."""
    return max(config.clearance, (net_clearances or {}).get(net_id, config.clearance))


def incremental_net_eligible(pcb_data, config, extra_clearance=0.0,
                             stamp_pads=True) -> bool:
    """Whether a single-net map may be derived from a no-net base at all
    (`incremental_net_map`); the per-net checks raise DeltaIneligible."""
    if extra_clearance or not stamp_pads:
        return False
    # (A rule area's or a courtyard's clearance rule, `config.area_clearance`,
    # is no bar: a composed stamp is a row filter with fixed masks, additive
    # per piece of copper, and the delta builds run the regions' passes too
    # -- `_area_delta_passes`.)
    if getattr(config, 'via_span', None):
        return False
    # #1491 scoped .kicad_dru rules: a stamp is read off the config's install
    # (the routed groups it was made for), never off the build's own net list,
    # so a no-net base prices foreign copper as a build for [net_id] does --
    # provided a stamp only READS. One that can record a held-up relaxing
    # rule (`ScopedClearanceInstall.stamp`) is recorded per obstacle a build
    # stamps, and a base stamps the net's own copper too.
    _sc = getattr(config, 'scoped_clearance', None)
    if _sc is not None:
        _pure = getattr(_sc, 'stamps_never_hold', None)
        if _pure is None or not _pure(config):
            return False
    # #530 per-net rungs are sub-builds at their own via geometry, which no
    # single-net delta reproduces. The #568 small rung (slot 1) is never
    # stamped by a build (it keeps its static discipline), so a board whose
    # only rung is that one builds the same rung-free map either way.
    from obstacle_cache import via_rungs as _via_rungs, _small_via_pair
    _rungs = _via_rungs(config, pcb_data)
    if _rungs and _small_via_pair(config, pcb_data) is not None:
        _rungs = _rungs[1:]
    return not _rungs


def incremental_net_map(base, pcb_data, config, net_id, net_clearances=None):
    """The map `build_base_obstacle_map(pcb_data, config, [net_id], net_clearances)`
    returns, derived from `base` = the same build for NO net at that net's
    clearance floor (`_clearance_floor=net_map_clearance_floor(...)`):

        map(N) = base - stamps(N) + sense branches(N)

    Every stamp is a refcount increment from the same call a full build makes,
    so the result equals a fresh build cell for cell (`content_digest`;
    KICAD_NET_MAP_VERIFY=1 checks every derived map against one). The caller
    gates on `incremental_net_eligible`; a net this cannot derive raises
    DeltaIneligible and the caller builds it in full. `base` is not modified;
    the lift records on `pcb_data` are left as the base build set them (they
    do not depend on the routed nets for an eligible net).

    A base holding a saturated refcount (a cell stamped 65,535 times or more,
    `has_saturated_counts`) raises DeltaIneligible too: that count is no
    longer exact, so the subtraction would not give a fresh build's map."""
    if base.has_saturated_counts():
        raise DeltaIneligible('base holds a saturated refcount')
    minus, plus = build_base_obstacle_map(
        pcb_data, config, [], net_clearances=net_clearances,
        _clearance_floor=net_map_clearance_floor(config, net_clearances, net_id),
        _only_nets={net_id})
    out = base.clone_fresh()
    out.subtract_counts(minus)
    out.merge_blocked_from(plus)
    if env_knobs.NET_MAP_VERIFY:
        _records = {_k: getattr(pcb_data, _k, None) for _k in (
            '_net_tie_lift', '_graphic_own_pad_lift', '_graphic_own_pad_via_lift')}
        try:
            fresh = build_base_obstacle_map(pcb_data, config, [net_id],
                                            net_clearances=net_clearances)
        finally:
            for _k, _v in _records.items():
                setattr(pcb_data, _k, _v)
        if fresh.content_digest() != out.content_digest():
            raise AssertionError(f'incremental_net_map: net {net_id} map differs from a fresh build')
    return out


def _segment_copper_key(seg):
    return ('s', seg.net_id, seg.layer, seg.start_x, seg.start_y, seg.end_x, seg.end_y,
            seg.width, getattr(seg, 'graphic', False), getattr(seg, 'owner_ref', ''),
            getattr(seg, 'drawn_width', None))


def _via_copper_key(via):
    return ('v', via.net_id, via.x, via.y, via.size, via.drill, tuple(via.layers or ()),
            getattr(via, 'via_type', None))


def copper_snapshot(pcb_data, previous=None) -> dict:
    """The board's tracks and vias as a multiset {stamp-relevant fields: [copies]}.

    Copies, so copper a later pass edits in place still diffs as removed with
    the values it was stamped at; entries unchanged since `previous` reuse
    its copies. A copper graphic is input art no pass edits (#337), so it
    stands for its own copy (a large board's art was ~89k copies a call)."""
    import copy
    pool = {k: list(v) for k, v in previous.items()} if previous else {}
    out: dict = {}
    for objs, keyf in ((pcb_data.segments, _segment_copper_key),
                       (pcb_data.vias, _via_copper_key)):
        for o in objs:
            k = keyf(o)
            lst = pool.get(k)
            out.setdefault(k, []).append(
                lst.pop() if lst else (o if getattr(o, 'graphic', False) else copy.copy(o)))
    return out


def _copper_delta(old: dict, new: dict):
    removed, added = ([], []), ([], [])
    for k in old.keys() | new.keys():
        a, b = old.get(k, ()), new.get(k, ())
        d = len(b) - len(a)
        if d:
            tgt = (added if d > 0 else removed)[0 if k[0] == 's' else 1]
            tgt.extend(b[:d] if d > 0 else a[:-d])
    return removed, added


def rebase_no_net_map(base, snapshot, pcb_data, config, net_clearances=None,
                      clearance_floor=None):
    """Bring `base` -- `build_base_obstacle_map(pcb_data, config, [], ...)` as
    the board stood at `snapshot` (`copper_snapshot`) -- up to the board's
    current tracks and vias, in place, and return the new snapshot:

        base(now) = base(then) - stamps(removed copper) + stamps(added copper)

    Each stamp is the call a full no-net build makes for that copper, so the
    map equals a fresh build cell for cell (KICAD_NET_MAP_VERIFY=1 checks).
    Raises DeltaIneligible (base untouched) for a change no copper stamp
    covers: a copper graphic. The caller holds the lift records: a no-net
    build's records come from pads and graphics, never from routed copper.

    A base holding a saturated refcount (`has_saturated_counts`) raises
    DeltaIneligible as well, base untouched: that count is no longer exact,
    so it cannot be carried forward."""
    if base.has_saturated_counts():
        raise DeltaIneligible('base holds a saturated refcount')
    new_snap = copper_snapshot(pcb_data, snapshot)
    removed, added = _copper_delta(snapshot, new_snap)
    kw = dict(net_clearances=net_clearances, _clearance_floor=clearance_floor)
    minus = (build_base_obstacle_map(pcb_data, config, [], _only_copper=removed, **kw)
             if removed[0] or removed[1] else None)
    plus = (build_base_obstacle_map(pcb_data, config, [], _only_copper=added, **kw)
            if added[0] or added[1] else None)
    if minus is not None:
        base.subtract_counts(minus)
    if plus is not None:
        base.merge_blocked_from(plus)
    if env_knobs.NET_MAP_VERIFY:
        _records = {_k: getattr(pcb_data, _k, None) for _k in (
            '_net_tie_lift', '_graphic_own_pad_lift', '_graphic_own_pad_via_lift')}
        try:
            fresh = build_base_obstacle_map(pcb_data, config, [], **kw)
        finally:
            for _k, _v in _records.items():
                setattr(pcb_data, _k, _v)
        if fresh.content_digest() != base.content_digest():
            raise AssertionError('rebase_no_net_map: base differs from a fresh build')
    return new_snap


def build_base_obstacle_map(pcb_data: PCBData, config: GridRouteConfig,
                            nets_to_route: List[int],
                            extra_clearance: float = 0.0,
                            net_clearances: dict = None,
                            static_base: bool = False,
                            progress_callback=None,
                            _rung_pass: bool = False,
                            stamp_pads: bool = True,
                            _area_pass=None,
                            _clearance_floor: Optional[float] = None,
                            _only_nets=None,
                            _only_copper=None,
                            _rung_parent_static=None,
                            _rung_proxy_out=None,
                            via_exact: bool = False) -> GridObstacleMap:
    """Build base obstacle map with static obstacles (BGA zones, pads, pre-existing tracks/vias).

    Excludes all nets that will be routed (nets_to_route) - their stubs will be added
    per-net in the routing loop (excluding the current net being routed).

    Args:
        extra_clearance: Additional clearance to add for routing (e.g., for diff pair centerline routing)
        net_clearances: Optional dict mapping net_id to that net's net-class clearance (mm).
            KiCad's pairwise clearance between nets of different classes is max(classA, classB),
            so each pre-placed obstacle is priced at max(the routing-side clearance floor, the
            obstacle net's own class clearance). The floor maxes over the ROUTED nets only, so a
            foreign class cannot inflate it (that would over-block every routed net). An empty/
            absent map reproduces plain config.clearance behaviour exactly.
        stamp_pads: False leaves pad COPPER off the map (their drill holes are
            still stamped). Only for a caller that measures every pad itself,
            exactly: qfn_fanout's stub test. Routing maps keep the default.
        _clearance_floor: the routing-side clearance floor, given instead of
            derived from `nets_to_route` -- so a map built for no net prices
            every obstacle exactly as a build for a net of that floor would.
        _only_nets: stamp ONLY these nets' copper (segments, filled graphics,
            vias, pads, and their pads' hole-rule holes), and nothing else --
            no board edge, keep-outs, drills, rungs or lift records. It is the
            part of a base built for no net that a build for these nets leaves
            out, so `incremental_net_map` can subtract it (see there). Raises
            `DeltaIneligible` on copper whose stamp is not that simple.
        _only_copper: (segments, vias) -- stamp ONLY these routed tracks and
            vias (their copper keep-outs and the vias' hole-to-hole drill
            keep-outs), exactly as a build for no net stamps them, and return.
            The difference between two no-net builds whose boards differ only
            in such copper (`rebase_no_net_map`). Raises `DeltaIneligible` on
            a copper graphic, whose stamp depends on the pads around it.
        via_exact: stamp each via's keep-outs EXACTLY -- the cells nearer its
            true centre than the reach, a cell at exactly the reach open, as
            a track's capsule is stamped (`_add_via_obstacle`'s `exact`) --
            instead of the disc of whole cells with its diagonal margin. For
            a map read by a search that tests a diagonal step's two side
            cells itself (plan_together's). Such a search takes an AXIS step
            on its two ends alone, so on this map a via's and a track's
            keep-out also close both ends of an axis step that passes inside
            the reach between two centres it leaves open (a round end off the
            grid: routing_utils.axis_gap_cells). The router's own maps keep the
            default: its search tests a diagonal on its two end cells alone,
            which is what the margin is for.
            Or a FUNCTION of the reach, mm -> mm: the vias alone, each about its TRUE centre at what
            it makes of the reach -- for a search that tests a diagonal step on its two end cells
            only and brings the room its middle needs with it (awx's lanes: pairs.via_stamp).
    """
    # #1842: under a via span this reads the board as the span sees it
    # (via_span.obstacle_board), at every call -- the run's first build and
    # each rebuild after a rip or a route alike.
    if getattr(config, 'via_span', None):
        from via_span import obstacle_board as _span_board
        pcb_data = _span_board(pcb_data, config)
    if net_clearances is None:
        net_clearances = {}
    coord = GridCoord(config.grid_step)
    num_layers = len(config.layers)
    layer_map = build_layer_map(config.layers)
    nets_to_route_set = set(nets_to_route)

    # Cross-class clearance (KiCad semantics): the required spacing between two nets of
    # different net classes is max(classA, classB). effective_clearance is the routing-side
    # (classA) floor: the largest clearance among the nets being routed in THIS call. Obstacles
    # of OTHER classes must not inflate that floor (it would over-block every routed net), so the
    # max is taken over the ROUTED nets only; per obstacle we then raise it to that obstacle net's
    # own class clearance via _obstacle_clearance() below.
    _routed_clearances = [net_clearances[nid] for nid in nets_to_route_set if nid in net_clearances]
    max_net_clearance = max(_routed_clearances) if _routed_clearances else config.clearance
    effective_clearance = max(config.clearance, max_net_clearance)
    if _clearance_floor is not None:
        effective_clearance = _clearance_floor
    _only = frozenset(_only_nets) if _only_nets is not None else None

    def _skip(nid):
        return (nid not in _only) if _only is not None else (nid in nets_to_route_set)

    def _obstacle_clearance(net_id, pad=None, graphic=False):
        # KiCad pairwise clearance: max(routing-side floor classA, this obstacle net's own class
        # clearance classB). A net not in the map falls back to config.clearance, so an EMPTY map
        # reproduces the prior behaviour exactly (inert until a per-net clearance map is supplied).
        # #1491: a class/type-scoped .kicad_dru rule replaces it where it binds
        # (a pad by its pad type, copper graphic as KiCad's Graphic, #1931);
        # without one the value is unchanged.
        v = max(effective_clearance, net_clearances.get(net_id, config.clearance))
        if pad is not None:
            return config.pad_obstacle_clearance(pad, v)
        if config.scoped_clearance is None:
            return v
        return config.scoped_stamp(net_id, config._graphic_key(graphic), v)

    # #1843: a board with a clearance rule scoped by a rule area is stamped
    # twice -- this build at the class values, kept outside the areas, and
    # one sub-build per area at its rule's value, kept inside it
    # (`_area_pass` = (the area clearance, the region, the parent's stamp
    # target, the parent's config, the parent's real map)). Both write the
    # SAME map.
    _area = getattr(config, 'area_clearance', None) if _area_pass is None else None
    _area_config = config
    if _area is not None:
        config = _area.outside_config(config)
    _real_obstacles = GridObstacleMap(num_layers)
    # #422: when static_base, stamp every base blocked cell/via into the permanent
    # static bitmap (they are all immutable for the run) via a transparent proxy,
    # so the multi-million-entry dynamic hashmap is never materialised for base.
    # Guarded by hasattr so an older Rust binary (no static API) falls back to the
    # normal dynamic path. Byte-identical either way.
    obstacles = (_StaticStampProxy(
                     _real_obstacles,
                     # recorded only where a rung sub-build can use it
                     via_record=(_StaticViaRecord.for_board(pcb_data, coord)
                                 if (not _rung_pass and _area_pass is None
                                     and _area is None
                                     and _builds_rung_passes(config, pcb_data))
                                 else None))
                 if static_base and hasattr(_real_obstacles, "add_static_blocked_cells_batch")
                 else _real_obstacles)
    if _rung_pass:
        obstacles = _RungPassStampProxy(
            _real_obstacles,
            parent_static=_rung_parent_static if _area is None else None)
        if _rung_proxy_out is not None:
            _rung_proxy_out.append(obstacles)
    _stamp_target = obstacles
    if _area_pass is not None:
        obstacles = _area_pass[0].inside(_area_pass[2], _area_pass[3], _area_pass[1],
                                         other=_real_obstacles)
    elif _area is not None:
        obstacles = _area.outside(obstacles, _area_config)
    # Where the LIFTABLE rows go: the real map, past the static proxy, so a
    # lift's remove_* can reach them -- and through the same side of the area
    # composition as every other row, since the lift record is cut that way
    # (`_compose_area_passes`). Stamped whole, a net tie in a rule area held
    # the rows of the class value while its lift took off the area's.
    _lift_target = _real_obstacles
    if _area_pass is not None:
        _lift_target = _area_pass[0].inside(_area_pass[4], _area_pass[3], _area_pass[1],
                                            other=_real_obstacles)
    elif _area is not None:
        _lift_target = _area.outside(_real_obstacles, _area_config)

    # Set BGA proximity radius for is_in_bga_proximity() checks -- armed only
    # when the COST knob is on, so --bga-proximity-cost 0 is a real off-switch.
    # (This used to arm unconditionally; with the old pose-router binary via
    # cliff keyed on the radius alone, zeroing the cost silently left a 10x
    # via multiplier active across the whole 7mm ring for diff pairs.)
    bga_prox_radius_grid = (coord.to_grid_dist(config.bga_proximity_radius)
                            if config.bga_proximity_cost > 0 else 0)
    obstacles.set_bga_proximity_radius(bga_prox_radius_grid)

    # Set BGA exclusion zones - block vias AND tracks on ALL layers.
    # set_bga_zone alone enforces this in Rust (is_blocked / is_via_blocked
    # both block in-zone cells unless in allowed_cells). Do NOT also stamp the
    # rectangle into blocked_cells: blocked_cells takes precedence over
    # allowed_cells, so the hard stamp made every allowed-cells window (the
    # +/-10 endpoint windows, the #189 via-in-pad unblock's +/-5) dead code --
    # a boxed pad INSIDE a QFN/BGA zone could never be rescued even with a
    # legally-placed via in it (ottercast Net-(C61-Pad1) under U6).
    for zone in config.bga_exclusion_zones:
        min_x, min_y, max_x, max_y = zone[:4]
        gmin_x, gmin_y = coord.to_grid(min_x, min_y)
        gmax_x, gmax_y = coord.to_grid(max_x, max_y)
        obstacles.set_bga_zone(gmin_x, gmin_y, gmax_x, gmax_y)

    # Add BGA proximity costs (penalize routing near BGA edges)
    # BGA proximity costs are NOT stamped here anymore (soft-knobs review
    # B1): the base-map stub_proximity stamp was wiped by
    # prepare_obstacles_inplace before every single-ended net. They now
    # live in track_proximity_cache[BGA_PROXIMITY_CACHE_KEY] (registered
    # by the batch flows) and re-merge on every prepare in every path.

    # Net-tie corridors (Kelvin shunts / net-tie parts, see
    # _compute_net_tie_corridors): per tied net, the cells where the tied
    # net's copper may pass its PARTNER PAD. Only the partner PAD's stamp is
    # recorded and lifted -- the partner NET's trunk tracks are never exempt
    # (kicad-cli flags track-track contact between tied nets), and blocking
    # from sibling routes / third nets stays intact, which a query-time
    # overlay cannot express (measured: an overlay let two sense routes
    # short each other). An enclosed sense tab cannot be exited without pad
    # contact -- the human-routed originals carry the same one-per-shunt
    # kicad shorting_items, which grading treats as the accepted net-tie
    # class (like #408's edge-band items).
    _tie_corridors = (_compute_net_tie_corridors(pcb_data, config, coord)
                      if _only_copper is None else {})
    _tie_partner_pad_ids = {pid for c in _tie_corridors.values() for pid in c}
    # ... and the pads of other parts that a net's own pads lie on as the board
    # is given (PCBData.overlaid_pads): recorded whole, and stamped where a
    # lift can reach them (`_lift_target`).
    _overlaid_nets = ({nid for nid in pcb_data.pads_by_net if pcb_data.overlaid_pads(nid)}
                      if _only_copper is None else set())
    _overlaid_pad_ids = {pid for nid in _overlaid_nets for pid in pcb_data.overlaid_pads(nid)}
    _tie_recorded: List[tuple] = []  # ('pad', pad_id, cells array)
    if _only is not None and _only & (set(_tie_corridors) | _overlaid_nets):
        raise DeltaIneligible('net-tie corridor')

    # #556: sub-phase progress (GUI percentage + throttled log lines) so a
    # minutes-long build on a big board is distinguishable from a hang.
    _report = _obstacle_progress_reporter(
        None if (_rung_pass or _area_pass is not None) else progress_callback,
        label=(f"via rung {config.via_size:g}/{config.via_drill:g}" if _rung_pass
               else "rule area" if _area_pass is not None else ""))

    # Add segments as obstacles (excluding nets we'll route - their stubs added per-net)
    # Use actual segment width for obstacle, and layer-specific width for routing track
    _stamps = _Stamps()
    # (a track's net, layer, width, whether it is drawn copper) -> how far its keep-outs reach from its line, in mm: a track's, a via's
    _track_reach: Dict[tuple, Tuple[float, float]] = {}
    # #908: rows that the own-pad lift may later REMOVE must be stamped into
    # the DYNAMIC refcount map, never the #422 static bitmap. `_StaticStampProxy`
    # redirects add_blocked_* to add_static_blocked_* but leaves remove_blocked_*
    # passing through to the dynamic layer, so a statically stamped cell can be
    # added and never taken away -- the lift called remove, removed nothing, and
    # reported success. Measured on cparti_fpga: a 9x9 window on F.Cu around a
    # net-tie pad was solid blocked AFTER the lift, while the same window on the
    # same board with the polys demoted off copper was open. These batches are
    # tiny (16 segments there), so the #422 memory win is untouched.
    _lift_cell_batch: Dict[int, list] = {}
    _lift_via_batch: list = []
    # #908: copper a FOOTPRINT draws (an SOT89 tab, a solder-jumper bridge, a
    # PCB antenna) carries no net, so it is foreign copper to every net --
    # including the net of the pad it was drawn around. Stamped whole, U2's tab
    # SEALS esp_prog pad 2, which is #907's failure mode manufactured by #908's
    # fix. The lift is per SEGMENT and own-footprint only: the edges that
    # actually touch the pad stop blocking that pad's net, the rest of the
    # shape keeps blocking everything. Never the whole cluster -- see
    # check_drc.graphic_own_pad_nets for why (watchy's antenna).
    #
    # It is PER NET, and the base map is built for a whole BATCH: skipping the
    # stamp when the lift net is anywhere in `nets_to_route_set` would drop the
    # copper for EVERY net in the run -- measured, on `route.py`'s default
    # all-nets call: tigard 4/4 and ulx3s 24/24 footprint-copper edges
    # unmodelled, i.e. #908 nullified on the shipping path. So the segment is
    # always stamped and its rows are RECORDED per net, for the single-net
    # shortcut below and for `prepare_obstacles_inplace` to lift and restore
    # exactly the way the net-tie corridor lift already does.
    _own_pad_nets = {}
    _segments = pcb_data.segments if _only_copper is None else _only_copper[0]
    _vias = pcb_data.vias if _only_copper is None else _only_copper[1]
    if _only_copper is not None:
        if any(getattr(s, 'graphic', False) for s in _segments):
            raise DeltaIneligible('copper graphic in a copper delta')
    elif any(getattr(s, 'graphic', False) and getattr(s, 'owner_ref', '')
             for s in pcb_data.segments):
        from check_drc import graphic_open_nets
        # NOT wrapped: this decides whether a pad is REACHABLE, not what gets
        # printed. Losing it silently reinstates the seal it exists to prevent,
        # indistinguishable from a routing failure.
        _own_pad_nets = graphic_open_nets(pcb_data)
        # ...and where a part's bridging shape COVERS one of its pads, the edges of that pad that run inside the
        # shape, never lifted: the pad's net comes in through the pieces lifted within the pad and keeps its
        # clearance from the shape beyond it, as check_drc measures it (check_drc.forced_pad_windows)
        from check_drc import forced_window_edges
        _segments = list(_segments) + forced_window_edges(pcb_data)
    # What the own-pad lift may NOT lift on a NET TIE: the via's DRILL off
    # the bridge. The bridge has no net, and KiCad's net-tie exemption covers
    # the tied nets' COPPER touching it, not a via's hole: it grades the hole
    # against the bridge at min_hole_clearance, and one that cuts into it at
    # any floor -- unless the via sits ON the tied pad (a via in a tie's pad,
    # drill overlapping the bridge, is accepted). Held at drill/2 + the drawn
    # half-width + the board's copper-to-hole floor, never lifted. A part
    # whose copper serves ONE net (a SOT89 tab) is left as it was: that
    # contact is the accepted #995 own-copper row.
    _fps_by_ref = getattr(pcb_data, 'footprints', None) or {}

    def _is_tie(ref):
        fp = _fps_by_ref.get(ref) if ref else None
        return bool(fp is not None and getattr(fp, 'net_tie_groups', None))
    _lift_hole_clr = (resolve_hole_clearance(pcb_data, config)
                      if _own_pad_nets else 0.0)
    # ... or the board's `.kicad_dru` hole_clearance rules where they ask
    # more (#1853): the bridge has no net, so a rule between different nets
    # binds a tied net's via against it as it binds any other copper.
    if _own_pad_nets and getattr(config, 'hole_rules', None) is not None:
        _rule_hole = config.hole_rules.new_via_value('track')
        if _rule_hole is not None and _rule_hole > _lift_hole_clr:
            _lift_hole_clr = _rule_hole
    _own_pad_rows: Dict[int, list] = {}
    _own_pad_via_rows: Dict[int, list] = {}
    _n_segs = len(_segments)
    for _seg_i, seg in enumerate(_segments):
        if (_seg_i & 511) == 0:
            _report("copper", _seg_i, _n_segs)
        if _skip(seg.net_id):
            continue
        _lift_nets = _own_pad_nets.get(id(seg)) if _own_pad_nets else None
        if _only is not None and _lift_nets:
            raise DeltaIneligible('own-pad lift copper')
        layer_idx = layer_map.get(seg.layer)
        if layer_idx is None:
            # Copper on a layer OUTSIDE config.layers (a 6/8-layer board routed
            # with a subset): tracks cannot go there, but a VIA spans the whole
            # stack and must still respect it -- without this, a rescue/retry
            # via lands straight on the unseen copper (butterstick DQ11: via on
            # In3 +3V3 tap copper, a real kicad clearance violation). Stamp the
            # via keep-out only.
            if seg.layer.endswith('.Cu'):
                seg_width = seg.width if getattr(seg, 'width', 0) > 0 else config.track_width
                # #498: the via meets this copper ON seg.layer, so a .kicad_dru
                # rule for that layer replaces the net/class value.
                _gr = getattr(seg, 'graphic', False)
                seg_clearance = config.layer_clearance(
                    seg.layer, _obstacle_clearance(seg.net_id, graphic=_gr), seg.net_id,
                    graphic=_gr)
                via_block_mm = (config.via_size / 2 + seg_width / 2 + seg_clearance + extra_clearance
                        + config.via_hole_extra(seg_clearance))
                _stamps.add(segment_blocked_spans(
                    seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                    via_block_mm, coord.grid_step), _stamps.PLACES)
            continue
        _kind = (seg.net_id, seg.layer, getattr(seg, 'width', 0), getattr(seg, 'graphic', False))
        seg_width = seg.width if _kind[2] > 0 else config.get_track_width(seg.layer)
        if _kind not in _track_reach:
            # Compute expansion: routing-side reserve half-width (#156: nominal for
            # the single-ended engine -- impedance/power extra rides the per-net
            # track_margin; full layer width when reserve_layer_widths, diff engine)
            # + obstacle half-width + clearance
            reserve_width = config.route_reserve_width(seg.layer)
            # #498: a .kicad_dru layer rule REPLACES the pair clearance on seg.layer.
            # #1931: a scoped rule reads copper graphic as a Graphic, not a Track.
            _gr = _kind[3]
            seg_clearance = config.layer_clearance(
                seg.layer, _obstacle_clearance(seg.net_id, graphic=_gr), seg.net_id, graphic=_gr)
            # A track-scoped DRU rule RAISES the seg-vs-seg requirement only (#735)
            # (the track capsule); via_block keeps the resolved value.
            trk_clearance = config.track_obstacle_clearance(seg.net_id, seg_clearance, graphic=_gr)
            _track_reach[_kind] = (
                reserve_width / 2 + seg_width / 2 + trk_clearance + extra_on_layer(extra_clearance, seg.layer),
                # For via blocking by segments: via half-size + segment half-width + clearance
                config.via_size / 2 + seg_width / 2 + seg_clearance + extra_clearance + config.via_hole_extra(seg_clearance))
        expansion_mm, via_block_mm = _track_reach[_kind]
        # (memoized, read-only arrays, stamped once per build below)
        cells_arr = segment_blocked_spans(
            seg.start_x, seg.start_y, seg.end_x, seg.end_y,
            expansion_mm, coord.grid_step)
        if via_exact is True:
            # the map of a search that takes an axis step on its two ends
            # alone (the module's `via_exact`): an end cap off the grid closes
            # both ends of a step that passes inside it, as the via's does
            _gap = capsule_axis_gap_cells(seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                                          expansion_mm, coord.grid_step)
            if len(_gap):
                cells_arr = np.vstack([cells_arr, np.column_stack(
                    [_gap[:, 0], _gap[:, 1], _gap[:, 1]])]).astype(np.int32)
        if len(cells_arr) and not _lift_nets:
            _stamps.add(cells_arr, layer_idx)
        elif len(cells_arr):
            _lift_cell_batch.setdefault(layer_idx, []).append(cells_arr)
            # The exact rows this segment contributes, in the 4-column
            # (span + layer) form the flush below uses, so the lift is a
            # balanced remove/re-add of THIS copper's own stamp and can
            # never desync a refcount.
            _rows = np.empty((len(cells_arr), 4), dtype=np.int32)
            _rows[:, :3] = cells_arr
            _rows[:, 3] = layer_idx
            for _ln in _lift_nets:
                _own_pad_rows.setdefault(_ln, []).append(_rows)
        vias_arr = segment_blocked_spans(
            seg.start_x, seg.start_y, seg.end_x, seg.end_y,
            via_block_mm, coord.grid_step)
        if len(vias_arr) and not _lift_nets:
            _stamps.add(vias_arr, _stamps.PLACES)
        elif len(vias_arr):
            _lift_via_batch.append(vias_arr)
            # #908: the VIA half of the own-pad lift. The track half above
            # has been lifted since the original fix; this was stamped for
            # every net and lifted for none, so a footprint's own copper
            # kept a via keep-out (via/2 + seg/2 + clearance -- 0.465mm on
            # cparti_fpga's ties) sitting over the very pad it was drawn
            # around. A pad that needs a via to be reached was therefore
            # unreachable however clear the track layer was, which is why
            # lifting only the cells did not free the tie pads.
            for _ln in _lift_nets:
                _own_pad_via_rows.setdefault(_ln, []).append(vias_arr)
        if _lift_nets and _is_tie(seg.owner_ref):
            _dw = getattr(seg, 'drawn_width', None)
            _hole_arr = segment_blocked_spans(
                seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                config.via_drill / 2 + (seg_width if _dw is None else _dw) / 2
                + _lift_hole_clr + extra_clearance, coord.grid_step)
            if len(_hole_arr):
                _hole_arr = _drop_own_pad_via_sites(
                    _hole_arr, pcb_data, seg.owner_ref, _lift_nets, coord)
            if len(_hole_arr):
                _stamps.add(np.ascontiguousarray(_hole_arr, dtype=np.int32), _stamps.PLACES)

    # The liftable rows go to the REAL map, bypassing the static proxy, so the
    # lift's remove_* can actually reach them (`_lift_target`).
    for _li, _arrs in sorted(_lift_cell_batch.items()):
        _sp = np.concatenate(_arrs) if len(_arrs) > 1 else _arrs[0]
        _rows = np.empty((len(_sp), 4), dtype=np.int32)
        _rows[:, :3] = _sp
        _rows[:, 3] = _li
        _lift_target.add_blocked_cell_spans_batch(np.ascontiguousarray(_rows))
    if _lift_via_batch:
        _vl = (np.concatenate(_lift_via_batch)
               if len(_lift_via_batch) > 1 else _lift_via_batch[0])
        _lift_target.add_blocked_via_spans_batch(
            np.ascontiguousarray(_vl.astype(np.int32)))

    # #1181: the INTERIOR of every filled copper graphic. The loop above
    # stamps only the perimeter, so a via wholly inside a filled shape touched
    # no obstacle (One-Air-Max USB1's shield, esp_prog U2's tab). Graphics are
    # immutable, so the interior is permanent -- except the rows a shape's ONE
    # own-pad net may lift, which are recorded beside the perimeter's own-pad
    # rows and stamped on the real map so the lift can reach them.
    from check_drc import filled_graphic_shapes, filled_graphic_lift_nets
    _filled = filled_graphic_shapes(pcb_data) if _only_copper is None else None
    if _filled:
        _clip = getattr(pcb_data.board_info, 'board_bounds', None)
        _fps = getattr(pcb_data, 'footprints', None) or {}
        # One stamp per target map and kind at the end, not two per shape:
        # the adds are refcount increments, so their order is immaterial.
        _int_batches: Dict[tuple, tuple] = {}

        def _int_add(target, kind, rows):
            _int_batches.setdefault((id(target), kind), (target, kind, []))[2].append(rows)
        for _sh in _filled:
            if _skip(_sh.net_id):
                continue
            if _only is not None:
                raise DeltaIneligible('filled copper graphic')
            _vrows = filled_graphic_interior_runs(pcb_data, coord, _sh, _clip)
            if not len(_vrows):
                continue
            _lift = (filled_graphic_lift_nets(_sh, _own_pad_nets, _fps)
                     if _own_pad_nets else frozenset())
            _target = _lift_target if _lift else obstacles
            _li = layer_map.get(_sh.layer)
            if _li is not None:
                _rows = _interior_run_rows(_vrows, _li)
                _int_add(_target, 'cells', _rows)
                for _ln in _lift:
                    _own_pad_rows.setdefault(_ln, []).append(_rows)
            # A via spans the stack, so the interior blocks one on any layer --
            # on a net tie for the tied nets too: a drill there cuts the bridge
            # (see _lift_hole_clr above), so those rows are never lifted.
            if _is_tie(_sh.owner_ref):
                _int_add(obstacles, 'vias', _vrows)
            else:
                _int_add(_target, 'vias', _vrows)
                for _ln in _lift:
                    _own_pad_via_rows.setdefault(_ln, []).append(_vrows)
        for _target, _kind, _arrs in _int_batches.values():
            _all = np.ascontiguousarray(np.concatenate(_arrs) if len(_arrs) > 1 else _arrs[0])
            if _kind == 'cells':
                _target.add_blocked_cell_spans_batch(_all)
            else:
                _target.add_blocked_via_spans_batch(_all)

    # Add vias as obstacles (excluding nets we'll route)
    _n_vias = len(_vias)
    _via_reach = {}       # (a via's net and size -> its keep-outs' reaches; a rule on holes reads the via itself)
    for _via_i, via in enumerate(_vias):
        if (_via_i & 255) == 0:
            _report("vias", _via_i, _n_vias)
        if _skip(via.net_id):
            continue
        # Compute expansion based on actual via size:
        via_size = via.size if hasattr(via, 'size') and via.size > 0 else config.via_size
        _kind = (via.net_id, via_size) if getattr(config, 'hole_rules', None) is None else id(via)
        if _kind not in _via_reach:
            # Cross-class: price this obstacle via's keepout at max(routing-side clearance, this via's
            # own net-class clearance). A pre-placed POWER_HI via (0.25) that a Default net (0.15) is
            # routed past must keep 0.25, not 0.15, or a new via lands (0.25-0.15) too close (the
            # via-to-via cross-class clearance under-model).
            via_clearance = _obstacle_clearance(via.net_id)
            # For track blocking by vias: via half-size + max routing track half-width + clearance
            via_track_expansion_grid = _via_track_expansion_per_layer(via_size, config, coord, via_clearance, extra_clearance,
                                                                      net_id=via.net_id, via=via)
            # For via-to-via: via size + routing via size + clearance. #498: two via
            # barrels meet on EVERY stack layer, so the requirement is the stack max.
            via_via_mm = via_size / 2 + config.via_size / 2 + config.stack_clearance(via_clearance, via.net_id)
            via_via_mm += config.via_hole_extra(config.stack_clearance(via_clearance, via.net_id), via)
            # True via-via clearance radius in cells as a FLOAT (no floor): the disc
            # threshold is radius**2, so this blocks exactly the cells within the real
            # clearance. Flooring (to_grid_dist) lost up to ~1 cell and let two vias sit
            # a diagonal cell-offset too close (e.g. (3,2) cells = 0.36mm when 0.39mm is
            # required) -- a real cross-net via-via DRC violation the router never saw.
            via_via_expansion_grid = max(1.0, via_via_mm * coord.inv_step)
            _reach_mm = _via_track_reach_mm_per_layer(via_size, config, via_clearance, extra_clearance,
                                                      net_id=via.net_id, via=via) if via_exact else None
            _via_reach[_kind] = via_track_expansion_grid, via_via_expansion_grid, _reach_mm, via_via_mm
        via_track_expansion_grid, via_via_expansion_grid, _reach_mm, via_via_mm = _via_reach[_kind]
        # diagonal_margin=DIAGONAL_MARGIN to MATCH the per-net cache (_collect_via_obstacles):
        # the base map holds the excluded nets' (GND/P3.3V) fanout vias, and without
        # the diagonal margin a 45deg track grazes them a sub-cell under clearance.
        _add_via_obstacle(obstacles, via, coord, num_layers, via_track_expansion_grid,
                          via_via_expansion_grid, diagonal_margin=defaults.DIAGONAL_MARGIN, routing_layers=config.layers,
                          exact=None if not via_exact else (_reach_mm, via_via_mm) if via_exact is True
                          else ([via_exact(r) for r in _reach_mm], via_via_mm, False), stamps=_stamps)
    if _only_copper is not None:
        _stamps.stamp_all(obstacles)
        # The vias' drills, as add_drill_hole_obstacles stamps every via's
        # (net-independent, one additive disc per hole); nothing else a
        # no-net build stamps depends on routed tracks or vias.
        _drills = [(v.x, v.y, v.drill) for v in _vias if v.drill > 0]
        if config.hole_to_hole_clearance > 0 and _drills:
            block_via_cells_near_drills(obstacles, _drills, config.via_drill,
                                        config.hole_to_hole_clearance, config.grid_step)
        if _area is not None:
            _area_delta_passes(_area, _area_config, _stamp_target, pcb_data,
                               extra_clearance, stamp_pads, _real_obstacles, via_exact,
                               _only_copper=_only_copper)
        return _real_obstacles

    # Add pads as obstacles (excluding nets we'll route - their pads added per-net)
    # Priced per obstacle: max(routing-side clearance, the pad net's own class clearance)
    _n_pad_nets = len(pcb_data.pads_by_net)
    for _pn_i, (net_id, pads) in enumerate(pcb_data.pads_by_net.items()):
        if (_pn_i & 63) == 0:
            _report("pads", _pn_i, _n_pad_nets)
        if _skip(net_id) or not stamp_pads:
            continue
        for pad in pads:
            _shared = id(pad) in _overlaid_pad_ids
            if _only is not None and (_shared or id(pad) in _tie_partner_pad_ids):
                raise DeltaIneligible('net-tie partner pad')
            if _shared or id(pad) in _tie_partner_pad_ids:
                _rec = _RecordingObstacles(_lift_target if _shared else obstacles)
                _add_pad_obstacle(_rec, pad, coord, layer_map, config, extra_clearance,
                                  clearance_override=_obstacle_clearance(net_id, pad))
                if _rec.cell_batches:
                    _tie_recorded.append(('pad', id(pad), _rec.merged_cells()))
                continue
            _add_pad_obstacle(obstacles, pad, coord, layer_map, config, extra_clearance,
                              clearance_override=_obstacle_clearance(net_id, pad), stamps=_stamps)
    _stamps.stamp_all(obstacles)
    if _only is not None:
        # The rest of a build for no net, less a build for `_only`, is these
        # nets' hole-rule pad holes (add_drill_hole_obstacles); everything
        # else below is the same in both builds.
        _own_pads = [p for nid in _only for p in pcb_data.pads_by_net.get(nid, ())]
        if any(p.drill > 0 and _pad_has_copper(p) and plated_drill_exposed(p)
               for p in _own_pads):
            raise DeltaIneligible('exposed plated drill')
        if getattr(config, 'hole_rules', None) is not None and _own_pads:
            stamp_hole_rule_pad_holes(obstacles, _own_pads, config, extra_clearance)
        # ... and what a build for `_only` adds that one for no net does not:
        # their protected sense branches (#1279), stamped as foreign copper.
        from sense_branch import stamp_base_obstacles as _sense_stamp
        if _area is not None or _area_pass is not None:
            # `_plus` is a map of its own, which no rule region's filter
            # composes: a net with a protected branch is built in full
            from sense_branch import protected_branches as _branches
            if any(_b.net_id in _only for _b in _branches(pcb_data)):
                raise DeltaIneligible('a net with a protected sense branch, on a board '
                                      'with a rule region')
        _plus = GridObstacleMap(num_layers)
        _sense_stamp(_plus, pcb_data, config, set(_only), coord, layer_map,
                     _obstacle_clearance, extra_clearance)
        if _area is not None:
            _area_delta_passes(_area, _area_config, _stamp_target, pcb_data,
                               extra_clearance, stamp_pads, _real_obstacles, via_exact,
                               _only_nets=_only_nets)
        return _real_obstacles, _plus

    # #1279: a protected Kelvin sense branch of a net this map is built to
    # route is foreign copper to that net too, except on its join pad.
    from sense_branch import stamp_base_obstacles
    stamp_base_obstacles(obstacles, pcb_data, config, nets_to_route_set, coord,
                         layer_map, _obstacle_clearance, extra_clearance)

    # Intersect each tied net's corridor with the recorded tie-copper stamps:
    # the per-net lift arrays are EXACT subsets of what the base build added
    # for that copper, so prepare/restore's balanced remove/re-add can never
    # desync a refcount (pads are never ripped; partner trunk copper is
    # pre-existing and excluded from rip candidates while its stamps are
    # lifted only during the tied net's own route).
    pcb_data._net_tie_lift = _assemble_net_tie_lifts(
        _tie_corridors, _tie_recorded, layer_map)
    # NOTE (#908): this bake is UNGUARDED, so `prepare_obstacles_inplace`
    # lifts the same rows a second time when a base built for ONE net is then
    # prepared for that net. Left as it is deliberately -- fixing it changes
    # routing on net-tie boards and is owed its own measurement -- but do NOT
    # copy this shape onto a new lift. The own-pad lift below used to have the
    # same shape plus a marker to arbitrate the second lift; #977 deleted both
    # halves, which is the direction a fix here should take too.
    if len(nets_to_route_set) == 1:
        for _arr in pcb_data._net_tie_lift.get(next(iter(nets_to_route_set)), []):
            if len(_arr):
                obstacles.remove_blocked_cells_batch(_arr)
    # The same record carries, under ('overlaid', the pad's id), the stamp of
    # each pad that a net's own lies on. Lifted nowhere here: each path that
    # routes a net lifts it on the map it routes on (obstacle_cache.overlaid_cells).
    pcb_data._net_tie_lift.update({('overlaid', _pid): [_arr] for _kind, _pid, _arr in _tie_recorded
                                   if _pid in _overlaid_pad_ids})

    # #908 own-pad lift rows, per net. A footprint's own copper carries no
    # net, so the loops above stamp it as foreign copper to EVERY net --
    # including the net of the pad it was drawn around. These are the rows
    # that have to come back off for that ONE net, on the map that net is
    # actually routed on.
    #
    # Recorded here and lifted NOWHERE here (#977). Every path that routes a
    # net lifts these rows on the map it routes on, and owns the undo:
    # `prepare_obstacles_inplace` (in place on the shared working map,
    # re-added by `restore_obstacles_inplace`), `build_single_ended_obstacles`
    # (on its own clone, discarded after the route),
    # `routing_context.ensure_own_pad_lift` (multipoint phase 3, released in a
    # finally) and `net_rescue._pristine_rescue_map` (on the clone it hands
    # out). ONE lift site per map, so there is nothing to arbitrate and no
    # marker to consult.
    #
    # This build used to lift them too, into the map it returns, whenever it
    # was built for a single net -- and then record WHICH net, so the four
    # sites above could skip their own lift rather than take a cell that two
    # obstacles blocked from 2 -> 0 instead of 2 -> 1. That record was keyed
    # by `id(map)`, which stops identifying a map the moment the map dies:
    # measured on macOS, twenty maps built and dropped in a row all landed on
    # ONE address, so a batch map built after a single-net map inherited
    # "already baked" and prepare then freed 0 of esp_prog U2.2's 310 own-pad
    # cells where a clean batch map frees 282 -- the pad sealed by its own
    # footprint, which is the #908 failure this lift exists to prevent. The
    # same record went missing in the other direction too (`clone_fresh()`,
    # 17 call sites, never carried it, and one of the three consumers read a
    # superseded marker on pcb_data instead), so the second lift it was meant
    # to suppress happened anyway. Deleting the bake deletes the question
    # instead of re-keying it; do not reintroduce either half.
    pcb_data._graphic_own_pad_lift = {
        _nid: np.ascontiguousarray(np.concatenate(_rws))
        for _nid, _rws in _own_pad_rows.items() if _rws}
    pcb_data._graphic_own_pad_via_lift = {
        _nid: np.ascontiguousarray(np.concatenate(_rws))
        for _nid, _rws in _own_pad_via_rows.items() if _rws}
    if _area is not None:
        _compose_area_passes(_area, _area_config, _stamp_target, pcb_data,
                             nets_to_route, extra_clearance, stamp_pads,
                             _real_obstacles, via_exact=via_exact)
        # #1843: no via of the run straddles a tight area's edge
        _band = _area.via_band_cells(config.grid_step)
        if len(_band):
            _stamp_target.add_blocked_vias_batch(_band)
    # Add board edge clearance
    _report("board edge", 0, 0, force=True)
    add_board_edge_obstacles(obstacles, pcb_data, config, extra_clearance,
                             progress=_report)

    # Add user-drawn User-layer keepout polygons (issue #27) - block all copper layers.
    # Both keep-out passes take the map's extra clearance like every other
    # obstacle here: on a diff-pair CENTRELINE map (extra = the member offset)
    # the members, not just the centreline, must stay out (found reviewing #1278).
    _report("keepouts", 0, 0, force=True)
    add_user_keepout_obstacles(obstacles, pcb_data, config, coord, num_layers,
                               extra_clearance)

    # Block KiCad native keep-out rule areas (zone (keepout ...)), per-layer (PR #25)
    _report("rule-area keepouts", 0, 0, force=True)
    add_rule_area_keepout_obstacles(obstacles, pcb_data, config,
                                    extra_clearance=extra_clearance)

    # Pour islands of out-of-scope nets that this run could only cut (#1260)
    _report("pour barriers", 0, 0, force=True)
    add_pour_barrier_obstacles(obstacles, pcb_data, config, extra_clearance,
                               _obstacle_clearance)

    # Add hole-to-hole clearance blocking for existing drills
    _report("drill holes", 0, 0, force=True)
    add_drill_hole_obstacles(obstacles, pcb_data, config, nets_to_route_set,
                             extra_clearance, axis_steps=via_exact is True)
    _report.finish()

    # #422: return the real map (never the stamp proxy) so downstream clone/
    # cache/rip-up all operate on the genuine GridObstacleMap with its normal
    # dynamic add/remove methods.
    # #530 decision 4: one via-legality rung per distinct per-net via geometry.
    # The base is rebuilt at that geometry (its blocked_vias are the cells a
    # via of THAT size may not sit on) and the result copied into rung r of
    # this map. Rung 0 stays this map's own blocked_vias / static bitmap; the
    # search consults rung r when routing a net at that size.
    if not _rung_pass and _area_pass is None:
        _parent_static = (getattr(_stamp_target, 'via_record', None)
                          if isinstance(_stamp_target, _StaticStampProxy) and _area is None
                          else None)
        if _area is not None:
            config = _area_config    # each rung's sub-build composes the areas itself
        # The sub-builds below are handed THIS pcb_data, and every build
        # rebinds the per-build lift records on the board object it is given
        # -- so a sub-build's answer, computed at ITS via geometry, would be
        # what `prepare_obstacles_inplace` later lifts off the map THIS build
        # returns. Measured on esp_prog with one per-net via size: the parent
        # records 78 own-pad via rows at via 0.25 and the 0.6 rung left 93
        # behind, so prepare would have decremented 15 rows' worth of via
        # cells this map never stamped for that copper. Same defect class as
        # #977 -- a record that describes a different build than the map it is
        # read against -- so the same rule: the record a map is read with must
        # be that map's own.
        _build_records = {_k: getattr(pcb_data, _k, None) for _k in (
            '_net_tie_lift',
            '_graphic_own_pad_lift', '_graphic_own_pad_via_lift')}
        try:
            from obstacle_cache import via_rungs as _via_rungs, _small_via_pair
            _rungs = _via_rungs(config, pcb_data)
            _env_small = _small_via_pair(config, pcb_data)
            for _r, (_d, _h) in enumerate(_rungs, 1):
                if _env_small is not None and _r == 1:
                    continue   # the #568 small rung keeps its base-less (static) discipline
                from dataclasses import replace as _dc_replace
                _proxy_out = []
                _sub = build_base_obstacle_map(
                    pcb_data, _dc_replace(config, via_size=_d, via_drill=_h),
                    nets_to_route, extra_clearance, net_clearances,
                    static_base=False, _rung_pass=True, stamp_pads=stamp_pads,
                    _rung_parent_static=_parent_static,
                    _rung_proxy_out=_proxy_out, via_exact=via_exact)
                _cells = np.asarray(_sub.blocked_via_cells_at_rung(0),
                                    dtype=np.int32).reshape(-1, 2)
                del _sub
                if _parent_static is not None:
                    _offered = len(_cells) or (_proxy_out[0].offered[0]
                                               if _proxy_out else 1)
                    if len(_cells):
                        _cells = _cells[~_parent_static.covered(_cells)]
                    if not len(_cells) and _offered:
                        # An EMPTY rung map reads as "no rung" (is_via_blocked_rung
                        # falls back to rung 0's rules), so a rung filtered down to
                        # nothing keeps one cell the static bitmap already blocks:
                        # the rung exists and answers exactly as unfiltered.
                        # argmax finds the first recorded cell without
                        # materialising every one (argwhere would: ~0.5 GB
                        # on a large board).
                        _flat = _parent_static.grid.ravel()
                        _i = int(_flat.argmax())
                        if _flat[_i]:
                            _iy, _ix = divmod(_i, _parent_static.grid.shape[1])
                            _cells = np.array([[_ix + _parent_static.ox,
                                                _iy + _parent_static.oy]],
                                              dtype=np.int32)
                    print(f"  obstacles[via rung {_d:g}/{_h:g}]: {len(_cells)} via "
                          f"cell(s) beyond the run via's static keep-out",
                          flush=True)
                if len(_cells):
                    _real_obstacles.add_blocked_vias_rung_batch(_r, _cells)
        except Exception as _re:                              # noqa: BLE001
            print(f"  WARNING: per-net via rungs not stamped on the base map ({_re}); "
                  f"nets with their own via size route at the run's via legality")
        finally:
            for _k, _v in _build_records.items():
                setattr(pcb_data, _k, _v)
    return _real_obstacles


_LIFT_RECORDS = (('_net_tie_lift', 'cells'), ('_graphic_own_pad_lift', 'cell_spans'),
                 ('_graphic_own_pad_via_lift', 'via_spans'))


def _area_delta_passes(area, config, target, pcb_data, extra_clearance, stamp_pads,
                       real, via_exact, _only_nets=None, _only_copper=None) -> None:
    """The rule regions' half of a DELTA build (`_only_nets` / `_only_copper`):
    the same copper stamped inside each region at the region's values, through
    the region's filter, exactly as `_compose_area_passes` stamps it for a
    whole build -- so a derived map subtracts (or adds) what the whole build
    holds for that copper, region by region. A delta build writes no lift
    record, so there is none to compose."""
    for i in range(len(area.regions)):
        build_base_obstacle_map(
            pcb_data, area.region_config(config, i), [], extra_clearance, {},
            stamp_pads=stamp_pads, _area_pass=(area, i, target, config, real),
            via_exact=via_exact, _only_nets=_only_nets, _only_copper=_only_copper)


def _compose_area_passes(area, config, target, pcb_data, nets_to_route,
                         extra_clearance, stamp_pads, real, via_exact=False) -> None:
    """#1843: stamp ``target`` inside each rule area at the area's
    clearance, and compose the lift records the same way -- a record names
    the rows a map holds for one piece of copper, so it is cut exactly as
    the rows were."""
    from area_clearance import compose_rows
    outer = {k: getattr(pcb_data, k, None) or {} for k, _ in _LIFT_RECORDS}
    inner = []
    try:
        for i in range(len(area.regions)):
            build_base_obstacle_map(
                pcb_data, area.region_config(config, i), nets_to_route,
                extra_clearance, {}, stamp_pads=stamp_pads,
                _area_pass=(area, i, target, config, real), via_exact=via_exact)
            inner.append({k: getattr(pcb_data, k, None) or {} for k, _ in _LIFT_RECORDS})
    finally:
        for key, kind in _LIFT_RECORDS:
            merged = {}
            for nid in set(outer[key]).union(*[set(d[key]) for d in inner]):
                if key == '_net_tie_lift':
                    def _cat(rows):
                        rows = [r for r in (rows or []) if len(r)]
                        return np.concatenate(rows) if rows else None
                    merged[nid] = [compose_rows(
                        area, config, kind, _cat(outer[key].get(nid)),
                        [_cat(d[key].get(nid)) for d in inner])]
                else:
                    merged[nid] = compose_rows(
                        area, config, kind, outer[key].get(nid),
                        [d[key].get(nid) for d in inner])
            setattr(pcb_data, key, merged)


# Cap the size of the (points, edges) float64 broadcast temporaries used by the
# polygon kernels below. Without chunking, a many-vertex board outline times a
# fine grid wants gigabytes in one allocation (issue #81: 432-vertex keyboard
# outline x 2M cells = ~7 GB) and OOMs the machine before routing starts.
_POLY_CHUNK_BYTES = 32 * 1024 * 1024


def _poly_chunk_rows(n_edges: int) -> int:
    """Number of points per chunk so one (chunk, n_edges) float64 fits the cap."""
    return max(1024, _POLY_CHUNK_BYTES // (8 * max(n_edges, 1)))


def _points_inside_polygon(px, py, x1, y1, x2, y2):
    """Even-odd ray cast of points against polygon edges, chunked over points.

    px/py: (N,) point coords in mm. x1/y1/x2/y2: (E,) edge endpoint arrays.
    Returns (N,) bool.
    """
    n = px.shape[0]
    inside = np.empty(n, dtype=bool)
    safe_dy = np.where(y2 - y1 == 0, 1.0, y2 - y1)
    chunk = _poly_chunk_rows(x1.shape[0])
    for s in range(0, n, chunk):
        e = min(s + chunk, n)
        px_col = px[s:e, np.newaxis]
        py_col = py[s:e, np.newaxis]
        cond_y = (y1 > py_col) != (y2 > py_col)
        x_intercept = (x2 - x1) * (py_col - y1) / safe_dy + x1
        inside[s:e] = (np.sum(cond_y & (px_col < x_intercept), axis=1) % 2) == 1
    return inside


def _points_edge_distance(px, py, x1, y1, x2, y2):
    """Min distance from each point to any polygon edge, chunked over points.

    px/py: (N,) point coords in mm. x1/y1/x2/y2: (E,) edge endpoint arrays.
    Returns (N,) float64 distances (vertex distance for zero-length edges).
    """
    n = px.shape[0]
    out = np.empty(n, dtype=np.float64)
    dx_e, dy_e = x2 - x1, y2 - y1
    seg_len_sq = dx_e * dx_e + dy_e * dy_e
    safe_len_sq = np.where(seg_len_sq < 1e-10, 1.0, seg_len_sq)
    degen = seg_len_sq < 1e-10
    any_degen = bool(degen.any())
    chunk = _poly_chunk_rows(x1.shape[0])
    for s in range(0, n, chunk):
        e = min(s + chunk, n)
        px_col = px[s:e, np.newaxis]
        py_col = py[s:e, np.newaxis]
        t = np.clip(((px_col - x1) * dx_e + (py_col - y1) * dy_e) / safe_len_sq, 0.0, 1.0)
        closest_x = x1 + t * dx_e
        closest_y = y1 + t * dy_e
        dist_sq = (px_col - closest_x) ** 2 + (py_col - closest_y) ** 2
        if any_degen:
            degen_dist_sq = (px_col - x1) ** 2 + (py_col - y1) ** 2
            dist_sq = np.where(degen, degen_dist_sq, dist_sq)
        out[s:e] = np.sqrt(np.min(dist_sq, axis=1))
    return out


# Rows x max(columns, edges) up to which `_scanline_inside_rows` evaluates
# every row at once (a few int64 arrays of that size); larger polygons -- a
# whole-board ring keep-out -- keep the per-row scan.
_SCANLINE_DENSE_MAX = 4_000_000


def _scanline_inside_rows(px_axis, py_axis, x1, y1, x2, y2):
    """Even-odd inside test for a (rows x cols) cell grid, one scanline per
    row: O(rows x edges) instead of the dense (cells x edges) ray cast (#546
    -- crkbd's 12M-cell x ~500-edge maps put 97s of a 360s profile window in
    the broadcast kernel). Bit-identical to _points_inside_polygon at the
    same cell centres: per edge the x-intercept is the same expression on the
    same operands, and a point is inside iff the number of qualifying
    intercepts STRICTLY greater than its px is odd -- counted here with
    searchsorted on the sorted intercepts (side='right' counts xi <= px, so
    ties are excluded exactly like the kernel's strict `px < xi`).
    px_axis/py_axis must be ascending. Returns (ny, nx) bool."""
    nx = px_axis.size
    ny = py_axis.size
    out = np.zeros((ny, nx), dtype=bool)
    if nx == 0 or x1.size == 0:
        return out
    safe_dy = np.where(y2 - y1 == 0, 1.0, y2 - y1)
    if (ny * max(nx, x1.size) <= _SCANLINE_DENSE_MAX
            and (nx < 2 or not (px_axis[1:] < px_axis[:-1]).any())):
        # Every row at once instead of a Python loop per row (a pad array's
        # ~5 mm diamonds are ~100 rows each, 7,564 of them): the same
        # intercept expression per element; each qualifying intercept c is
        # placed at the first cell centre >= c, and a running sum along the
        # row counts the intercepts <= each centre, so `total - that` is the
        # count strictly greater -- what `size - searchsorted(side='right')`
        # counts below. Placing by searchsorted needs ascending centres; an
        # unsorted px_axis takes the loop, which never relied on it.
        pyc = py_axis[:, np.newaxis]
        cond = (y1 > pyc) != (y2 > pyc)                       # (ny, edges)
        xi = (x2 - x1) * (pyc - y1) / safe_dy + x1            # (ny, edges)
        rows, cols = np.nonzero(cond)
        first = np.searchsorted(px_axis, xi[rows, cols], side='left')
        le = np.bincount(rows * (nx + 1) + first,
                         minlength=ny * (nx + 1)).reshape(ny, nx + 1)
        le = np.cumsum(le[:, :nx], axis=1)
        gt = cond.sum(axis=1)[:, np.newaxis] - le
        return (gt & 1).astype(bool)
    for j in range(ny):
        py = py_axis[j]
        cond = (y1 > py) != (y2 > py)
        if not cond.any():
            continue
        xi = ((x2 - x1) * (py - y1) / safe_dy + x1)[cond]
        xi.sort()
        gt = xi.size - np.searchsorted(xi, px_axis, side='right')
        out[j] = (gt & 1).astype(bool)
    return out


def _banded_edge_distance_rows(px_axis, py_axis, x1, y1, x2, y2, threshold):
    """Min distance from each cell centre to the nearest polygon edge,
    computed only where it can be < `threshold` (#546): each edge stamps
    exact distances into the cells of its bbox expanded by threshold;
    everywhere else the result stays +inf. For a cell whose TRUE min distance
    is < threshold the value is bit-identical to _points_edge_distance -- the
    minimizing edge's expanded bbox necessarily contains the cell (the
    closest point lies on the segment, so |px - closest_x| <= dist <
    threshold bounds px inside bbox_x +- threshold, same for y), the
    per-element arithmetic is the same expression on the same operands, and
    min over the containing-edge subset equals min over all edges. For a cell
    at >= threshold the result is some value >= threshold (possibly inf), so
    every consumer comparison against a clearance <= threshold -- `< clr`
    and `>= clr` alike -- answers exactly like the dense kernel. Cost is
    O(perimeter-band cells) instead of (cells x edges).
    px_axis/py_axis must be ascending. Returns (ny, nx) float64."""
    ny, nx = py_axis.size, px_axis.size
    out_sq = np.full((ny, nx), np.inf)
    if nx == 0 or ny == 0 or x1.size == 0:
        return out_sq
    for k in range(x1.size):
        ex1, ey1, ex2, ey2 = x1[k], y1[k], x2[k], y2[k]
        i0 = int(np.searchsorted(px_axis, min(ex1, ex2) - threshold, side='left'))
        i1 = int(np.searchsorted(px_axis, max(ex1, ex2) + threshold, side='right'))
        j0 = int(np.searchsorted(py_axis, min(ey1, ey2) - threshold, side='left'))
        j1 = int(np.searchsorted(py_axis, max(ey1, ey2) + threshold, side='right'))
        if i0 >= i1 or j0 >= j1:
            continue
        pxw = px_axis[i0:i1][np.newaxis, :]
        pyw = py_axis[j0:j1][:, np.newaxis]
        dx_e = ex2 - ex1
        dy_e = ey2 - ey1
        seg_len_sq = dx_e * dx_e + dy_e * dy_e
        if seg_len_sq < 1e-10:
            dist_sq = (pxw - ex1) ** 2 + (pyw - ey1) ** 2
        else:
            t = np.clip(((pxw - ex1) * dx_e + (pyw - ey1) * dy_e) / seg_len_sq,
                        0.0, 1.0)
            closest_x = ex1 + t * dx_e
            closest_y = ey1 + t * dy_e
            dist_sq = (pxw - closest_x) ** 2 + (pyw - closest_y) ** 2
        np.minimum(out_sq[j0:j1, i0:i1], dist_sq, out=out_sq[j0:j1, i0:i1])
    return np.sqrt(out_sq)


# Exact-key memo for polygon rasterization (2026-08-14 orangecrab
# profiling: 123k calls / 52s -- the 830 rescue/escalation map builds
# re-rasterize every keepout/cutout polygon each time, and those polygons
# are net-independent, so escalation's board-global builds hit across ALL
# nets and reconcile laps). Keyed on the exact polygon bytes + grid +
# margin + clip (absolute-frame math, so translation canonicalization is
# NOT bit-safe -- the #493 class); a hit returns the identical arrays by
# construction, shared READ-ONLY (all consumers build masks / index; none
# mutate -- audited). LRU-evicted on a byte budget (a board-ring keepout
# at a fine grid is millions of cells).
#
# #818: the cache stores the BOX (gx_lo, gy_lo, nx, ny) plus the two
# per-cell arrays, NOT the per-cell gx/gy meshgrid. The meshgrid is a pure
# function of the box -- 8 of the old 17 bytes/cell were recomputable, and
# a glasgow route measured 15,318 misses of which 15,299 (99.9%) were
# evictions against only 11,122 distinct keys, i.e. 37.7% more
# rasterization than the keyspace requires. Consumers want the coordinates
# of the MASKED cells only, which `_box_masked_cells` derives by divmod --
# so the meshgrid is never materialized on the hot paths at all.
_POLY_RASTER_CACHE: "OrderedDict[tuple, tuple]" = OrderedDict()
_POLY_RASTER_BYTES = 0
_POLY_CELL_BYTES = 9    # inside bool + edist float64 (gx/gy derived from the box)
_POLY_EMPTY_BOX = (0, 0, 0, 0, None, None)


def _poly_raster_byte_budget() -> int:
    # 30% of the shared KICAD_RASTER_CACHE_MB budget (#815 rebalance: the three
    # raster memos sum to 100% -- capsule spans 65%, capsule cells 5%, here
    # 30%). Cut from 40% because this cache cannot use the memory: #818
    # measured it 58x oversubscribed, and DOUBLING it moved the hit rate 59.6%
    # -> 60.6% for +100 MB of RSS. The span memo it was given to was pinned at
    # exactly 100% of its budget for an entire route.
    # LRU-evicted, never wholesale-cleared.
    return int(env_knobs.RASTER_CACHE_MB * 0.30 * 1e6)


def _box_masked_cells(gx_lo: int, gy_lo: int, nx: int, mask):
    """Grid coordinates of the True cells of a box raster's `mask`.

    #818: the box raster is stored WITHOUT its gx/gy meshgrid, because the
    meshgrid is `gx_lo + idx % nx`, `gy_lo + idx // nx` under the flattened
    (ny, nx) layout `_rasterize_polygon_box` produces (gx fastest). Deriving
    only the masked cells is both exact and cheaper than materializing the
    full grid and then indexing it with the mask.
    """
    idx = np.flatnonzero(mask)
    gy_off, gx_off = np.divmod(idx, nx)
    return (gx_off.astype(np.int32) + np.int32(gx_lo),
            gy_off.astype(np.int32) + np.int32(gy_lo))


def _box_full_cells(gx_lo: int, gy_lo: int, nx: int, ny: int):
    """The full (gx_flat, gy_flat) meshgrid of a box raster (compat path)."""
    gx_grid, gy_grid = np.meshgrid(
        np.arange(gx_lo, gx_lo + nx, dtype=np.int32),
        np.arange(gy_lo, gy_lo + ny, dtype=np.int32))
    return gx_grid.ravel(), gy_grid.ravel()


def _rasterize_polygon_box(poly_points, coord: GridCoord, margin: float, clip_bounds=None):
    """Rasterize a closed polygon over its grid bounding box (expanded by `margin` mm).

    Returns ``(gx_lo, gy_lo, nx, ny, inside, edge_dist)`` -- the grid-space
    bounding box of the raster plus two flattened per-cell arrays in (ny, nx)
    row-major order with **gx fastest**, so cell ``i`` is
    ``(gx_lo + i % nx, gy_lo + i // nx)``. Use :func:`_box_masked_cells` to
    recover the coordinates of a masked subset.

    ``inside``   : bool, cell centre inside the polygon (even-odd ray cast)
    ``edge_dist``: float, mm distance from the cell centre to the nearest edge

    ``clip_bounds`` (min_x, min_y, max_x, max_y) restricts the rasterized region
    to the obstacle map's actual extent. Without it, a large polygon -- e.g. a
    whole-board ring keep-out -- rasterizes the entire board on EVERY build, even
    a tiny local-window build, dominating repair_planes and the
    via-in-pad unblock (the map only covers the window, so cells outside it are
    never blocked anyway). Clipping is a pure optimisation: no cell inside the map
    changes. A full-board build passes the board bounds, so nothing is clipped.

    Shared geometry kernel for the polygon obstacle passes (board cutouts, KiCad
    keep-out rule areas, and user-drawn keepout zones). Returns
    ``_POLY_EMPTY_BOX`` (``inside is None``) if the polygon is degenerate
    (< 3 points) or the bounding box is empty. Callers threshold ``edge_dist``
    by their own clearance to decide which cells to block.
    """
    global _POLY_RASTER_BYTES
    if len(poly_points) < 3:
        return _POLY_EMPTY_BOX
    poly = np.array(poly_points, dtype=np.float64)
    _mkey = (poly.tobytes(), coord.grid_step, margin,
             tuple(clip_bounds) if clip_bounds is not None else None)
    _mhit = _POLY_RASTER_CACHE.get(_mkey)
    if _mhit is not None:
        _POLY_RASTER_CACHE.move_to_end(_mkey)
        return _mhit
    x1 = poly[:, 0]
    y1 = poly[:, 1]
    x2 = np.roll(poly[:, 0], -1)
    y2 = np.roll(poly[:, 1], -1)

    cmin_x, cmax_x = poly[:, 0].min() - margin, poly[:, 0].max() + margin
    cmin_y, cmax_y = poly[:, 1].min() - margin, poly[:, 1].max() + margin
    if clip_bounds is not None:
        cmin_x = max(cmin_x, clip_bounds[0]); cmin_y = max(cmin_y, clip_bounds[1])
        cmax_x = min(cmax_x, clip_bounds[2]); cmax_y = min(cmax_y, clip_bounds[3])
        if cmin_x > cmax_x or cmin_y > cmax_y:
            _POLY_RASTER_CACHE[_mkey] = _POLY_EMPTY_BOX
            return _POLY_EMPTY_BOX  # polygon doesn't overlap the map
    gx_lo, gy_lo = coord.to_grid(cmin_x, cmin_y)
    gx_hi, gy_hi = coord.to_grid(cmax_x, cmax_y)
    gx_range = np.arange(gx_lo, gx_hi + 1, dtype=np.int32)
    gy_range = np.arange(gy_lo, gy_hi + 1, dtype=np.int32)
    if gx_range.size == 0 or gy_range.size == 0:
        _POLY_RASTER_CACHE[_mkey] = _POLY_EMPTY_BOX
        return _POLY_EMPTY_BOX

    # #546: row-scanline inside test + threshold-banded edge distance instead
    # of the dense (cells x edges) kernels. edge_dist is exact wherever the
    # true distance is < margin + grid_step and >= that bound (up to +inf)
    # elsewhere; every caller thresholds it against a clearance <= margin, so
    # the blocked sets are identical to the dense kernels'.
    px_axis = gx_range.astype(np.float64) * coord.grid_step
    py_axis = gy_range.astype(np.float64) * coord.grid_step
    inside = _scanline_inside_rows(px_axis, py_axis, x1, y1, x2, y2).ravel()
    edge_dist = _banded_edge_distance_rows(
        px_axis, py_axis, x1, y1, x2, y2, margin + coord.grid_step).ravel()

    result = (int(gx_lo), int(gy_lo), int(gx_range.size), int(gy_range.size),
              inside, edge_dist)
    inside.setflags(write=False)
    edge_dist.setflags(write=False)
    _POLY_RASTER_CACHE[_mkey] = result
    _POLY_RASTER_BYTES += inside.size * _POLY_CELL_BYTES
    budget = _poly_raster_byte_budget()
    while _POLY_RASTER_BYTES > budget and _POLY_RASTER_CACHE:
        _, old_res = _POLY_RASTER_CACHE.popitem(last=False)
        if old_res[4] is not None:
            _POLY_RASTER_BYTES -= old_res[4].size * _POLY_CELL_BYTES
    return result


def _polygon_convex_corners(poly) -> "np.ndarray":
    """(K, 2) float64: the vertices where a closed polygon's outline turns
    OUTWARD -- its convex corners. A repeated point is no corner, nor is a
    point on a straight run; a degenerate polygon (no area) is all corners."""
    P = np.asarray(poly, dtype=np.float64).reshape(-1, 2)
    if len(P) == 0:
        return P
    P = P[np.any(P != np.roll(P, 1, axis=0), axis=1)]
    if len(P) < 3:
        return P
    x, y = P[:, 0], P[:, 1]
    area2 = float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    if area2 == 0.0:
        return P
    e_in = P - np.roll(P, 1, axis=0)
    e_out = np.roll(P, -1, axis=0) - P
    turn = e_in[:, 0] * e_out[:, 1] - e_in[:, 1] * e_out[:, 0]
    return P[turn * area2 > 0.0]


def _steps_to_polygon_distance(ax, ay, bx, by, poly) -> "np.ndarray":
    """(K,) the least distance from each segment (ax, ay)-(bx, by) to the
    closed polygon's outline: 0 where a segment crosses it."""
    P = np.asarray(poly, dtype=np.float64).reshape(-1, 2)
    px, py = P[:, 0][None, :], P[:, 1][None, :]
    qx, qy = np.roll(P[:, 0], -1)[None, :], np.roll(P[:, 1], -1)[None, :]
    ax, ay, bx, by = ax[:, None], ay[:, None], bx[:, None], by[:, None]

    def _pt_seg(x, y, x1, y1, x2, y2):
        dx, dy = x2 - x1, y2 - y1
        ll = dx * dx + dy * dy
        t = ((x - x1) * dx + (y - y1) * dy) / np.where(ll > 0.0, ll, 1.0)
        t = np.clip(np.where(ll > 0.0, t, 0.0), 0.0, 1.0)
        return np.hypot(x - (x1 + t * dx), y - (y1 + t * dy))

    d = np.minimum(np.minimum(_pt_seg(ax, ay, px, py, qx, qy), _pt_seg(bx, by, px, py, qx, qy)),
                   np.minimum(_pt_seg(px, py, ax, ay, bx, by), _pt_seg(qx, qy, ax, ay, bx, by)))

    def _orient(x1, y1, x2, y2, x3, y3):
        return (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1)
    crosses = ((_orient(ax, ay, bx, by, px, py) * _orient(ax, ay, bx, by, qx, qy) < 0.0)
               & (_orient(px, py, qx, qy, ax, ay) * _orient(px, py, qx, qy, bx, by) < 0.0))
    return np.where(crosses, 0.0, d).min(axis=1)


#: The router's moves: a step to each of the 8 neighbouring cells.
_GRID_STEPS = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))


#: polygon_pad_track_mask's cells closed past the exact keep-out, per (polygon, grid, reach, buffer): a route asks
#: for the same few keys thousands of times (one call per pad per map build), and they are few cells or none. LRU.
_POLY_TRACK_MORE: "OrderedDict[tuple, np.ndarray]" = OrderedDict()
_POLY_TRACK_MORE_CAP = 16384


def _polygon_track_more(poly, g, margin, extra, band, gx_lo, gy_lo, nx, ny, mask, edist) -> "np.ndarray":
    """The raster indices polygon_pad_track_mask closes past the exact keep-out `mask`: round each convex corner by
    `extra`, then the nearer end of every step between two open cells that passes inside `margin`."""
    more = np.zeros(mask.size, dtype=bool)
    if extra > 0.0:
        ring = np.flatnonzero(~mask & (edist < margin + extra - GRID_TIE_EPS))
        corners = _polygon_convex_corners(poly) if ring.size else ()
        if len(corners):
            gy_off, gx_off = np.divmod(ring, nx)
            cx = (gx_off + gx_lo).astype(np.float64) * g
            cy = (gy_off + gy_lo).astype(np.float64) * g
            r2 = (margin + extra - GRID_TIE_EPS) ** 2
            near = np.zeros(ring.size, dtype=bool)
            for k in range(0, len(corners), 256):
                V = corners[k:k + 256]
                d2 = (cx[:, None] - V[None, :, 0]) ** 2 + (cy[:, None] - V[None, :, 1]) ** 2
                near |= (d2 < r2).any(axis=1)
            more[ring[near]] = True
    shut = mask | more
    cand = np.flatnonzero(~shut & (edist < band))
    if cand.size:
        cy_off, cx_off = np.divmod(cand, nx)
        for dx, dy in _GRID_STEPS:
            jx, jy = cx_off + dx, cy_off + dy
            ok = (jx >= 0) & (jx < nx) & (jy >= 0) & (jy < ny)
            i, j = cand[ok], jy[ok] * nx + jx[ok]
            ok = ~shut[j]
            i, j = i[ok], j[ok]
            if not i.size:
                continue
            iy, ix = np.divmod(i, nx)
            ax = (ix + gx_lo).astype(np.float64) * g
            ay = (iy + gy_lo).astype(np.float64) * g
            d = _steps_to_polygon_distance(ax, ay, ax + dx * g, ay + dy * g, poly)
            bad = d < margin - GRID_TIE_EPS
            # the end nearer the outline (both on a tie) -- every intruding
            # step is met from that end, which lies in `cand`
            more[i[bad & (edist[i] <= edist[j])]] = True
            more[j[bad & (edist[j] <= edist[i])]] = True
    idx = np.flatnonzero(more)
    idx.setflags(write=False)
    return idx


def polygon_pad_track_mask(poly, coord: GridCoord, margin: float, corner_buffer: float):
    """A custom pad polygon's TRACK keep-out on the grid: ``(gx_lo, gy_lo,
    nx, mask)`` in `_rasterize_polygon_box`'s layout (read the cells with
    `_box_masked_cells`), or None for an empty raster.

    A cell is closed where its centre is inside the polygon or nearer its
    outline than `margin` -- and where a STEP the router can take from it, to
    a neighbouring cell that is open, passes nearer the outline than `margin`
    (the step's end nearer the polygon is closed). The router's search takes a
    base-width track's step on its end cells alone, so a diagonal step between
    two centres the exact keep-out leaves open can pass nearer a corner than
    either centre -- 1.8 um inside a 0.09 mm clearance at a 0.1 mm grid,
    measured, and KiCad grades it. Every step is measured, so the one row of
    cells a track runs along between two fine-pitch pads, whose every step
    clears both, stays open.

    `corner_buffer` is the buffer the other pad shapes carry on this map: half
    a cell is the step's own reach, measured here; what it holds beyond that
    (a diff-pair centreline map's allowance for its legs' sub-grid offset) is
    kept as a buffer round each CONVEX corner. Along a straight edge the
    distance changes linearly over a step and a concave corner pulls no outline
    toward it, so a comb's finger channels (#188) keep their exact width."""
    g = coord.grid_step
    if corner_buffer <= 0.0:
        gx_lo, gy_lo, nx, _ny, inside, edist = _rasterize_polygon_box(poly, coord, margin)
        if inside is None:
            return None
        return gx_lo, gy_lo, nx, inside | (edist <= margin - GRID_TIE_EPS)
    extra = max(corner_buffer - 0.5 * g, 0.0)
    # The end of an intruding step nearer the outline lies within half a
    # diagonal step (0.71 cell) of its closest approach; its other end one
    # step further.
    band = margin + extra + 0.75 * g
    reach = band + 1.5 * g
    gx_lo, gy_lo, nx, ny, inside, edist = _rasterize_polygon_box(poly, coord, reach)
    if inside is None:
        return None
    mask = inside | (edist <= margin - GRID_TIE_EPS)
    key = (np.asarray(poly, dtype=np.float64).tobytes(), g, margin, corner_buffer)
    more = _POLY_TRACK_MORE.get(key)
    if more is None:
        more = _polygon_track_more(poly, g, margin, extra, band, gx_lo, gy_lo, nx, ny, mask, edist)
        _POLY_TRACK_MORE[key] = more
        while len(_POLY_TRACK_MORE) > _POLY_TRACK_MORE_CAP:
            _POLY_TRACK_MORE.popitem(last=False)
    else:
        _POLY_TRACK_MORE.move_to_end(key)
    if more.size:
        mask[more] = True
    return gx_lo, gy_lo, nx, mask


def _rasterize_polygon(poly_points, coord: GridCoord, margin: float, clip_bounds=None):
    """Compat wrapper: :func:`_rasterize_polygon_box` with the gx/gy meshgrid
    materialized, as ``(gx_flat, gy_flat, inside, edge_dist)`` (or four ``None``
    for a degenerate/empty raster).

    #818: prefer the box form on hot paths -- this rebuilds 8 bytes/cell of
    coordinates the box already implies, and every in-tree consumer only needs
    the coordinates of its MASKED cells (see :func:`_box_masked_cells`).
    """
    gx_lo, gy_lo, nx, ny, inside, edge_dist = _rasterize_polygon_box(
        poly_points, coord, margin, clip_bounds=clip_bounds)
    if inside is None:
        return None, None, None, None
    gx_flat, gy_flat = _box_full_cells(gx_lo, gy_lo, nx, ny)
    return gx_flat, gy_flat, inside, edge_dist



def _block_cells_on_layers(obstacles: GridObstacleMap, gx_flat, gy_flat, mask, layer_idxs,
                           static: bool = False):
    """Block the masked (gx, gy) cells on each layer in `layer_idxs`.

    #422: with static=True the cells go into the permanent static keep-out bitmap
    (1 bit/cell) instead of the refcount hashmap -- used for board geometry
    (cutouts) that never changes during routing.
    """
    if not mask.any():
        return
    cells = np.column_stack([gx_flat[mask], gy_flat[mask]])
    add = (obstacles.add_static_blocked_cells_batch if static
           else obstacles.add_blocked_cells_batch)
    for li in layer_idxs:
        layer_col = np.full((cells.shape[0], 1), li, dtype=np.int32)
        add(np.hstack([cells, layer_col]))


def _stamps_spans(obstacles) -> bool:
    """Whether `obstacles` stamps a span row exactly as it stamps that
    span's cells one by one: the map itself (one count per cell either way)
    and the static-base proxy (one bit per cell either way, and the same via
    record). Any other sink -- a recorder, a filtered view, a rung pass --
    keeps the cell form it was written for."""
    return type(obstacles) in (GridObstacleMap, _StaticStampProxy)


def _block_cells_sel(obstacles: GridObstacleMap, gx_sel, gy_sel, layer_idxs,
                     static: bool = False):
    """:func:`_block_cells_on_layers` for cells already reduced by their mask
    (#818: the box raster derives only the masked coordinates)."""
    if gx_sel.size == 0:
        return
    cells = np.column_stack([gx_sel, gy_sel])
    add = (obstacles.add_static_blocked_cells_batch if static
           else obstacles.add_blocked_cells_batch)
    for li in layer_idxs:
        layer_col = np.full((cells.shape[0], 1), li, dtype=np.int32)
        add(np.hstack([cells, layer_col]))


def filled_graphic_interior_cells(pcb_data, coord: GridCoord, shape,
                                  clip_bounds=None):
    """``(gx, gy)`` int32 arrays: the cells a FILLED copper graphic's interior
    covers (#1181), minus the cells under its own footprint's pads.

    The perimeter segments already stamp a band around the outline; this is
    the rest of the copper, which was free to every net, so a via could sit
    wholly inside the shape. Cells under the owning part's pads are never
    stamped here: a pad lying inside its own tab is its own obstacle for every
    other net and its net's target, and stamping its cells would seal it --
    #907's failure mode, which #908's per-segment lift exists to avoid.
    """
    box = _filled_graphic_interior_box(pcb_data, coord, shape, clip_bounds)
    if box is None:
        return np.empty(0, np.int32), np.empty(0, np.int32)
    gx_lo, gy_lo, nx, _ny, mask = box
    return _box_masked_cells(gx_lo, gy_lo, nx, mask)


def _filled_graphic_interior_box(pcb_data, coord: GridCoord, shape, clip_bounds=None):
    """`filled_graphic_interior_cells` as its raster box: ``(gx_lo, gy_lo,
    nx, ny, mask)`` (the flattened (ny, nx) layout of `_rasterize_polygon_box`),
    or None when the shape covers no cell centre."""
    from check_pads import pad_outline_polygon
    gx_lo, gy_lo, nx, ny, inside, _ = _rasterize_polygon_box(
        shape.ring, coord, 0.0, clip_bounds=clip_bounds)
    if inside is None or not inside.any():
        return None
    mask = inside
    fp = ((getattr(pcb_data, 'footprints', None) or {}).get(shape.owner_ref)
          if shape.owner_ref else None)
    if fp is not None:
        from net_queries import expand_pad_layers
        for pad in fp.pads:
            if shape.layer not in expand_pad_layers(pad.layers or [], [shape.layer]):
                continue
            for poly in (getattr(pad, 'polygons', None) or [pad_outline_polygon(pad)]):
                p_lo_x, p_lo_y, p_nx, _p_ny, p_in, _ = _rasterize_polygon_box(
                    poly, coord, 0.0, clip_bounds=clip_bounds)
                if p_in is None or not p_in.any():
                    continue
                pgx, pgy = _box_masked_cells(p_lo_x, p_lo_y, p_nx, p_in)
                sel = ((pgx >= gx_lo) & (pgx < gx_lo + nx)
                       & (pgy >= gy_lo) & (pgy < gy_lo + ny))
                if not sel.any():
                    continue
                if mask is inside:
                    mask = inside.copy()
                mask[(pgy[sel].astype(np.int64) - gy_lo) * nx
                     + (pgx[sel].astype(np.int64) - gx_lo)] = False
    return gx_lo, gy_lo, nx, ny, mask


def _box_column_runs(gx_lo: int, gy_lo: int, nx: int, ny: int, mask):
    """A box raster's True cells as maximal column runs, ``(K, 3)`` int32
    [gx, gy_lo, gy_hi] ordered by (gx, gy_lo) -- what
    `filled_graphic_interior_spans` makes of `_box_masked_cells`, without
    materializing a row per cell."""
    edges = np.zeros((nx, ny + 2), dtype=np.int8)
    edges[:, 1:-1] = np.asarray(mask, dtype=bool).reshape(ny, nx).T
    d = np.diff(edges, axis=1)
    s_col, s_row = np.nonzero(d == 1)        # run starts, by column then row
    _e_col, e_row = np.nonzero(d == -1)      # run ends (exclusive), same order
    return np.column_stack([s_col + gx_lo, s_row + gy_lo,
                            e_row - 1 + gy_lo]).astype(np.int32)


def _drop_own_pad_via_sites(spans, pcb_data, owner_ref, net_ids,
                            coord: GridCoord):
    """``spans`` (#815 form) less the cells ON a pad of ``owner_ref`` of one
    of ``net_ids`` -- the via in that pad, which a footprint-copper hole
    keep-out leaves open (KiCad accepts a via on a net tie's pad, drill
    overlapping the bridge, and grades one beside the pad).
    Returned as one-cell span rows when anything is dropped."""
    from check_drc import point_to_pad_distance, _pad_reach_box
    fp = (getattr(pcb_data, 'footprints', None) or {}).get(owner_ref)
    pads = [p for p in (fp.pads if fp is not None else ()) if p.net_id in net_ids]
    if not pads:
        return spans
    # Every cell of the spans in order (column by column, rows ascending), at
    # the coordinates GridCoord.to_float gives it. A cell is on a pad only
    # inside the box holding all that pad's copper, so only those cells get
    # the exact test; a scalar polygon distance per cell per pad was most of a
    # rescue map build on a board with custom-pad net ties.
    sp = np.asarray(spans, dtype=np.int64).reshape(-1, 3)
    lens = sp[:, 2] - sp[:, 1] + 1
    if not len(sp) or lens.sum() <= 0:
        return spans
    gx = np.repeat(sp[:, 0], lens)
    gy = np.repeat(sp[:, 1], lens) + (np.arange(int(lens.sum()))
                                     - np.repeat(np.cumsum(lens) - lens, lens))
    xs = gx * coord.grid_step
    ys = gy * coord.grid_step
    on = np.zeros(len(gx), dtype=bool)
    for p in pads:
        bx0, by0, bx1, by1 = _pad_reach_box(p)
        for i in np.flatnonzero(~on & (xs >= bx0) & (xs <= bx1) & (ys >= by0) & (ys <= by1)):
            if point_to_pad_distance(float(xs[i]), float(ys[i]), p) <= 0.0:
                on[i] = True
    if not on.any():
        return spans
    keep = ~on
    return np.column_stack([gx[keep], gy[keep], gy[keep]]).astype(np.int32).reshape(-1, 3)


def filled_graphic_interior_spans(gx, gy, layer_idx=None):
    """Cells as SPAN rows (#815 form): ``(K, 3)`` [gx, gy_lo, gy_hi], or
    ``(K, 4)`` with the layer when `layer_idx` is given.

    Each column's consecutive cells are ONE row, so a map stamps exactly the
    cells it was given (the same multiset: a repeated cell stays its own row)
    in about a hundredth of the rows a one-cell-per-row form takes -- a board
    whose copper art covers most of its area is tens of millions of interior
    cells at a fine grid."""
    gx = np.asarray(gx, dtype=np.int32)
    gy = np.asarray(gy, dtype=np.int32)
    if len(gx):
        order = np.lexsort((gy, gx))
        gx, gy = gx[order], gy[order]
        brk = np.flatnonzero((np.diff(gx) != 0) | (np.diff(gy) != 1)) + 1
        lo = np.concatenate(([0], brk))
        hi = np.concatenate((brk, [len(gx)])) - 1
        gx, ylo, yhi = gx[lo], gy[lo], gy[hi]
    else:
        ylo = yhi = gy
    return _interior_run_rows(np.column_stack([gx, ylo, yhi]).astype(np.int32),
                              layer_idx)


def _interior_run_rows(runs, layer_idx=None):
    """``runs`` ((K, 3) [gx, gy_lo, gy_hi]) as a fresh contiguous span array
    (never the memo's own), with the layer column appended when `layer_idx`
    is given."""
    if layer_idx is None:
        return np.array(runs, dtype=np.int32, order='C', copy=True)
    out = np.empty((len(runs), 4), dtype=np.int32)
    out[:, :3] = runs
    out[:, 3] = layer_idx
    return out


# Interior runs of board-level filled graphics, memoized: a shape with no
# owning footprint has nothing to subtract, so its interior is a pure function
# of (ring, grid step, clip box), and every obstacle build of a run re-derives
# the same answer otherwise (a pad array of 7,564 filled shapes is ~10 s of
# rasterizing per build at 0.05 mm, and a route step builds dozens of maps).
# Shapes a footprint owns are computed every time (their pads are subtracted).
_INTERIOR_RUNS: "OrderedDict[tuple, np.ndarray]" = OrderedDict()
_INTERIOR_RUNS_ROWS = 0
_INTERIOR_RUNS_MAX_ROWS = 8_000_000      # ~96 MB of int32 runs


def filled_graphic_interior_runs(pcb_data, coord: GridCoord, shape, clip_bounds=None,
                                 layer_idx=None):
    """`filled_graphic_interior_cells` as span rows (`filled_graphic_interior_spans`).
    Empty when the shape covers no cell centre."""
    global _INTERIOR_RUNS_ROWS
    key = None
    if not shape.owner_ref:
        key = (shape.ring, coord.grid_step,
               tuple(clip_bounds) if clip_bounds is not None else None)
        runs = _INTERIOR_RUNS.get(key)
        if runs is not None:
            _INTERIOR_RUNS.move_to_end(key)
            return _interior_run_rows(runs, layer_idx)
    box = _filled_graphic_interior_box(pcb_data, coord, shape, clip_bounds)
    runs = (_box_column_runs(*box) if box is not None
            else np.empty((0, 3), dtype=np.int32))
    if key is not None:
        runs.setflags(write=False)
        _INTERIOR_RUNS[key] = runs
        _INTERIOR_RUNS_ROWS += len(runs)
        while _INTERIOR_RUNS_ROWS > _INTERIOR_RUNS_MAX_ROWS and len(_INTERIOR_RUNS) > 1:
            _INTERIOR_RUNS_ROWS -= len(_INTERIOR_RUNS.popitem(last=False)[1])
    return _interior_run_rows(runs, layer_idx)


def _polygon_grid_cells(points_mm, coord: GridCoord):
    """Return the set of (gx, gy) grid cells whose centre is inside the polygon."""
    gx_lo, gy_lo, nx, ny, inside, _ = _rasterize_polygon_box(
        points_mm, coord, margin=0.0)
    if inside is None:
        return set()
    gx_sel, gy_sel = _box_masked_cells(gx_lo, gy_lo, nx, inside)
    return set(zip(gx_sel.tolist(), gy_sel.tolist()))


# #2096: the production keep-out path keeps cells as ONE packed int64 per cell
# instead of boxed Python tuples in a set. Bias makes the signed coordinates
# non-negative; the stride exceeds any (gy_max - gy_min) of a keep-out raster,
# so numeric key order is the (gx, gy) lexicographic order of sorted tuples.
_KEY_OFFSET = 1 << 24      # grid coords stay within +/-2^23
_KEY_STRIDE = 1 << 25      # > any (gy_max - gy_min), so key sort == (gx, gy) sort


def _pack_cells(gx, gy):
    return ((gx.astype(np.int64) + _KEY_OFFSET) * _KEY_STRIDE
            + gy.astype(np.int64) + _KEY_OFFSET)


def _unpack_keys(keys):
    gx = keys // _KEY_STRIDE - _KEY_OFFSET
    gy = keys % _KEY_STRIDE - _KEY_OFFSET
    return np.column_stack([gx, gy]).astype(np.int32)


def _polygon_grid_cells_packed(points_mm, coord: GridCoord):
    """Packed-key counterpart of _polygon_grid_cells for the production path."""
    gx_lo, gy_lo, nx, ny, inside, _ = _rasterize_polygon_box(
        points_mm, coord, margin=0.0)
    if inside is None:
        return np.empty(0, dtype=np.int64)
    gx_sel, gy_sel = _box_masked_cells(gx_lo, gy_lo, nx, inside)
    return _pack_cells(gx_sel, gy_sel)


def add_user_keepout_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                               config: GridRouteConfig, coord: GridCoord, num_layers: int,
                               extra_clearance: float = 0.0):
    """Block all grid cells inside user-drawn keepout polygons on every copper layer.

    Keepout zones (issue #27) are hard blocks: routed tracks cannot enter them. The
    block applies to every net routed in the run. Because cells are blocked
    unconditionally, a zone drawn over a routed net's pad can make that net
    unroutable -- zones are meant for open board area, not over pads.

    ``extra_clearance`` (a diff-pair centreline map: the member offset) also
    blocks the cells within that distance of the polygon, so each member's
    centreline stays out as a single track's does. 0 leaves the cell set
    exactly the polygon's interior. Where it differs by layer (a pair
    centreline's member half-pitch, #1729) each layer takes its own band, and
    the via cells the scalar's.
    """
    if not config.keepout_enabled or not pcb_data.keepout_zones:
        return

    interior = np.empty(0, dtype=np.int64)
    for zone in pcb_data.keepout_zones:
        zone_keys = _polygon_grid_cells_packed(zone.points, coord)
        if len(zone_keys):
            interior = np.union1d(interior, zone_keys)

    _memo = {}

    def _cells(extra):
        extra = float(extra)
        if extra in _memo:
            return _memo[extra]
        keys = interior
        if extra > 0:
            for zone in pcb_data.keepout_zones:
                gx_lo, gy_lo, nx, _ny, inside, edge_dist = _rasterize_polygon_box(
                    zone.points, coord, extra + coord.grid_step)
                if inside is not None:
                    band_x, band_y = _box_masked_cells(
                        gx_lo, gy_lo, nx, edge_dist < extra - GRID_TIE_EPS)
                    keys = np.union1d(keys, _pack_cells(band_x, band_y))
        _memo[extra] = _unpack_keys(keys)
        return _memo[extra]

    names = [config.layers[i] if i < len(config.layers) else None
             for i in range(num_layers)]
    for extra, layer_idxs in extra_layer_groups(extra_clearance, names).items():
        xy_arr = _cells(extra)
        if not len(xy_arr):
            continue
        for layer_idx in layer_idxs:
            layer_col = np.full((xy_arr.shape[0], 1), layer_idx, dtype=np.int32)
            obstacles.add_blocked_cells_batch(np.hstack([xy_arr, layer_col]))
    # Block vias inside the zone too (vias span all layers)
    xy_arr = _cells(float(extra_clearance))
    if len(xy_arr):
        obstacles.add_blocked_vias_batch(xy_arr)


def point_in_polygon(x: float, y: float, polygon: List[Tuple[float, float]]) -> bool:
    """Test if a point is inside a polygon using ray casting algorithm.

    Args:
        x, y: Point coordinates
        polygon: List of (x, y) vertices defining the polygon

    Returns:
        True if point is inside the polygon
    """
    n = len(polygon)
    if n < 3:
        return False

    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]

        # Check if ray from point crosses this edge
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
        j = i

    return inside


def point_to_segment_distance(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    """Calculate minimum distance from point to line segment.

    Args:
        px, py: Point coordinates
        x1, y1, x2, y2: Line segment endpoints

    Returns:
        Minimum distance from point to the line segment
    """
    # Vector from p1 to p2
    dx = x2 - x1
    dy = y2 - y1

    # Handle degenerate case (segment is a point)
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq < 1e-10:
        return math.sqrt((px - x1) ** 2 + (py - y1) ** 2)

    # Project point onto line, clamping to segment
    t = max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / seg_len_sq))

    # Find closest point on segment
    closest_x = x1 + t * dx
    closest_y = y1 + t * dy

    return math.sqrt((px - closest_x) ** 2 + (py - closest_y) ** 2)


def point_to_polygon_edge_distance(x: float, y: float, polygon: List[Tuple[float, float]]) -> float:
    """Calculate minimum distance from point to any polygon edge.

    Args:
        x, y: Point coordinates
        polygon: List of (x, y) vertices

    Returns:
        Minimum distance to any edge
    """
    min_dist = float('inf')
    n = len(polygon)

    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        dist = point_to_segment_distance(x, y, x1, y1, x2, y2)
        min_dist = min(min_dist, dist)

    return min_dist


def add_rule_area_keepout_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                                    config: GridRouteConfig,
                                    layers: Optional[List[str]] = None,
                                    extra_clearance: float = 0.0,
                                    track_cells: bool = True):
    """Block tracks/vias inside KiCad keep-out rule areas.

    Each keepout (parsed from `(zone ... (keepout ...))`) blocks track cells on its
    listed copper layers where tracks are not allowed, and via placement where vias
    are not allowed. Mirrors _add_cutout_obstacles but is per-layer and gated on the
    keepout flags. A keepout with no layer list applies to all routing layers.

    Cells whose centre is inside the polygon are blocked, as are cells just outside
    whose track/via copper (half-width plus clearance) would intrude past the keep-out
    boundary, so the copper itself stays out of the region rather than just the centre.

    ``extra_clearance`` widens both bands, as it does every other obstacle: on a
    diff-pair CENTRELINE map it is the member offset, without which a member's
    copper reached into the area (lvds_converter_dualclk /CLK+: KiCad
    items_not_allowed; found reviewing #1278). Where it differs by layer (the
    member half-pitch, #1729) each layer's track band takes its own.

    ``track_cells=False`` stamps the via cells alone, for a map that is read
    for via sites only (`plane_pad_tap.SharedViaMaps`): the via cells are the
    ones the full call stamps (same box, same holes), the track bands are
    left out.
    """
    from mask_artwork import routing_keepouts
    keepouts = routing_keepouts(pcb_data)
    if not keepouts:
        return

    coord = GridCoord(config.grid_step)
    layer_list = layers if layers is not None else config.layers
    layer_map = build_layer_map(layer_list)
    track_clear_of = {_ex: config.clearance + config.track_width / 2 + _ex
                      for _ex in extra_layer_groups(extra_clearance, layer_list)}
    via_clear = config.clearance + config.via_size / 2 + extra_clearance
    # Restrict rasterization to the map's extent: on a local-window build a
    # whole-board ring keep-out would otherwise rasterize the entire board per
    # call (the dominant cost of repair_planes and the via-in-pad
    # unblock). Full-board builds set board_bounds to the whole board -> no clip.
    clip = getattr(pcb_data.board_info, 'board_bounds', None)

    for ko in keepouts:
        poly = ko.get('polygon') or []
        if len(poly) < 3:
            continue
        block_tracks = not ko.get('tracks_allowed', True)
        block_vias = not ko.get('vias_allowed', True)
        if not (block_tracks or block_vias):
            continue

        ko_layers = ko.get('layers') or set()
        if ko_layers:
            # #369 A5: expand composite copper tokens -- KiCad writes rule
            # areas with (layers "*.Cu") or (layers F&B.Cu), and resolving
            # only literal layer names left layer_idxs empty, which DISABLED
            # track blocking below: the router routed straight through the
            # user's all-copper keep-out.
            resolved = set()
            for ln in ko_layers:
                if ln in layer_map:
                    resolved.add(layer_map[ln])
                elif ln == '*.Cu':
                    resolved.update(layer_map.values())
                elif ln in ('F&B.Cu', 'F&B'):
                    resolved.update(layer_map[l] for l in ('F.Cu', 'B.Cu')
                                    if l in layer_map)
            layer_idxs = sorted(resolved)
        else:
            layer_idxs = list(range(len(layer_list)))
        if block_tracks and not layer_idxs:
            block_tracks = False
        if not (block_tracks or block_vias):
            continue

        # A keep-out may carry its own clearance: mask artwork is no copper,
        # so its copper keeps only the mask registration margin.
        ko_clr = ko.get('clearance')
        if ko_clr is None:
            ko_track_of, ko_via = track_clear_of, via_clear
        else:
            ko_track_of = {_ex: ko_clr + config.track_width / 2 + _ex
                           for _ex in track_clear_of}
            ko_via = ko_clr + config.via_size / 2 + extra_clearance

        # The keep-out's track layers by the track band each takes: one entry
        # unless the extra clearance differs by layer.
        track_groups: Dict[float, List[int]] = {}
        for _li in (layer_idxs if block_tracks and track_cells else ()):
            _tc = ko_track_of[extra_on_layer(extra_clearance, layer_list[_li])]
            track_groups.setdefault(_tc, []).append(_li)

        # Bounding box gets a clearance margin so we also catch cells just outside
        # the polygon whose track/via copper would still intrude past the boundary.
        margin = max(max(ko_track_of.values()), ko_via) + coord.grid_step
        o_gx_lo, o_gy_lo, o_nx, o_ny, inside, edge_dist = _rasterize_polygon_box(
            poly, coord, margin, clip_bounds=clip)
        if inside is None:
            continue

        # Boundary cells resolve OPEN (GRID_TIE_EPS): a cell centre sitting
        # EXACTLY at the clearance is decided by float rounding otherwise, and
        # since edge_dist is measured in absolute board coordinates the answer
        # varied with the polygon's POSITION (measured: 8 different cell sets
        # for one rectangle at clearance 0.2 on a 0.1 grid).
        track_masks = {_tc: inside | (edge_dist < _tc - GRID_TIE_EPS)
                       for _tc in track_groups}
        via_mask = inside | (edge_dist < ko_via - GRID_TIE_EPS)

        # Holes: the keep-out is the outer polygon MINUS its holes (a ring).
        # Cells deep inside a hole (>= the relevant clearance from the hole
        # edge) are routable; cells in the ring, or in the hole but within
        # clearance of the ring copper, stay blocked (issue #95).
        # #556: evaluated on the HOLE's own raster (scanline inside + banded
        # edge distance, like every other polygon pass) and mapped back into
        # the outer meshgrid arithmetically. The previous dense
        # (_points_inside_polygon + _points_edge_distance over the whole OUTER
        # array) was the last cells-x-edges kernel in the build: a whole-board
        # ring keep-out paid outer_cells x hole_edges PER HOLE. Byte-identical:
        # a cell outside the hole raster has h_inside False (no mask change),
        # and inside it the banded distance is exact below the threshold while
        # values at/above it still satisfy `>= clear` exactly as the true
        # distance would (threshold strictly exceeds both clearances).
        holes = ko.get('holes') or []
        if holes:
            for hole in holes:
                if len(hole) < 3:
                    continue
                h_margin = max(max(ko_track_of.values()), ko_via)
                h_gx_lo, h_gy_lo, h_nx, h_ny, h_inside, h_edge = _rasterize_polygon_box(
                    hole, coord, h_margin, clip_bounds=clip)
                if h_inside is None:
                    continue
                hgx, hgy = _box_masked_cells(h_gx_lo, h_gy_lo, h_nx, h_inside)
                sel = ((hgx >= o_gx_lo) & (hgx < o_gx_lo + o_nx)
                       & (hgy >= o_gy_lo) & (hgy < o_gy_lo + o_ny))
                if not sel.any():
                    continue
                idx = ((hgy[sel].astype(np.int64) - o_gy_lo) * o_nx
                       + (hgx[sel].astype(np.int64) - o_gx_lo))
                h_sel_edge = h_edge[h_inside][sel]
                # Complement of the blocking test above -- shift by the same
                # epsilon or a ring cell could be both blocked and unblocked.
                for _tc, track_mask in track_masks.items():
                    track_mask[idx[h_sel_edge >= _tc - GRID_TIE_EPS]] = False
                via_mask[idx[h_sel_edge >= ko_via - GRID_TIE_EPS]] = False

        # A keep-out is a filled region, so its cells are stamped as column
        # runs where the map takes them (`_stamps_spans`): the same cells,
        # each once, in a row per run instead of a row per cell and layer --
        # a whole-board mask artwork is millions of cells at every build.
        _as_spans = _stamps_spans(obstacles)
        for _tc, _idxs in track_groups.items():
            track_mask = track_masks[_tc]
            if track_mask.any():
                if _as_spans:
                    _runs = _box_column_runs(o_gx_lo, o_gy_lo, o_nx, o_ny, track_mask)
                    for _li in _idxs:
                        obstacles.add_blocked_cell_spans_batch(
                            _interior_run_rows(_runs, _li))
                else:
                    t_gx, t_gy = _box_masked_cells(o_gx_lo, o_gy_lo, o_nx, track_mask)
                    _block_cells_sel(obstacles, t_gx, t_gy, _idxs)
        if block_vias and via_mask.any():
            if _as_spans:
                obstacles.add_blocked_via_spans_batch(_interior_run_rows(
                    _box_column_runs(o_gx_lo, o_gy_lo, o_nx, o_ny, via_mask)))
            else:
                v_gx, v_gy = _box_masked_cells(o_gx_lo, o_gy_lo, o_nx, via_mask)
                obstacles.add_blocked_vias_batch(np.column_stack([v_gx, v_gy]))


def add_pour_barrier_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                               config: GridRouteConfig,
                               extra_clearance: float = 0.0,
                               obstacle_clearance=None):
    """Block tracks and vias on the pour islands this run must not cut (#1260).

    `config.pour_barriers` (pour_guard.install_pour_barriers) holds the fill
    islands of zone nets outside the run that no routed net has a terminal
    inside. Each is stamped like the copper it is: track cells within half a
    track width plus the clearance of the fill, and via cells within half a
    via plus the clearance, on the island's layer, at the larger of the pair
    clearance and the zone's own clearance (KiCad grades the written fill
    against the zone's clearance). An empty list stamps nothing.

    Not filtered by the map's `nets_to_route`: the zone nets of a run's
    pours are always in it (tap relocation caches them per net), and the
    list already holds only nets the run does not route."""
    barriers = getattr(config, 'pour_barriers', None)
    if not barriers:
        return
    name_to_id = {n.name: nid for nid, n in pcb_data.nets.items()}
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)
    clip = getattr(pcb_data.board_info, 'board_bounds', None)
    # A #530 rung sub-build whose parent holds these islands in the static
    # bitmap: the interior is via-blocked at every rung already, so only the
    # edge band (which grows with the rung's via) is stamped. The interiors of
    # large pours were tens of millions of refcounted rows (~250 s and GBs of
    # RAM on a 6-layer 192x124 mm board at a 0.025 mm grid).
    band_only = bool(getattr(obstacles, 'parent_static_covers', False))
    for b in barriers:
        li = layer_map.get(b.get('layer'))
        if li is None:
            continue
        nid = name_to_id.get(b.get('net'))
        pair = (obstacle_clearance(nid)
                if obstacle_clearance is not None and nid is not None
                else config.clearance)
        clear = max(pair, b.get('clearance') or 0.0) + extra_clearance
        # the track band on the island's layer takes that layer's extra (#1729)
        track_clear = (max(pair, b.get('clearance') or 0.0)
                       + extra_on_layer(extra_clearance, b.get('layer'))
                       + config.track_width / 2)
        via_clear = clear + config.via_size / 2
        margin = max(track_clear, via_clear) + coord.grid_step
        for poly in b.get('polygons') or []:
            gx_lo, gy_lo, nx, _ny, inside, edge_dist = _rasterize_polygon_box(
                poly, coord, margin, clip_bounds=clip)
            if inside is None:
                continue
            # Boundary cells resolve OPEN, as the rule-area stamp does.
            track_mask = inside | (edge_dist < track_clear - GRID_TIE_EPS)
            via_mask = inside | (edge_dist < via_clear - GRID_TIE_EPS)
            if band_only:
                obstacles.offered[0] += int(np.count_nonzero(inside))
                via_mask = via_mask & ~inside
            if track_mask.any():
                t_gx, t_gy = _box_masked_cells(gx_lo, gy_lo, nx, track_mask)
                _block_cells_sel(obstacles, t_gx, t_gy, [li])
            if via_mask.any():
                v_gx, v_gy = _box_masked_cells(gx_lo, gy_lo, nx, via_mask)
                obstacles.add_blocked_vias_batch(np.column_stack([v_gx, v_gy]))


def add_board_edge_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                              config: GridRouteConfig, extra_clearance: float = 0.0,
                              layers: Optional[List[str]] = None,
                              track_width: Optional[float] = None,
                              progress=None):
    """Block tracks and vias near the board edge.

    Supports both rectangular and non-rectangular board outlines. For non-rectangular
    boards (defined by a polygon in board_outline), uses point-in-polygon testing
    to properly block areas outside the board shape.

    Args:
        obstacles: The obstacle map to add to
        pcb_data: PCB data containing board bounds and optional board_outline polygon
        config: Routing configuration
        extra_clearance: Additional clearance to add
        layers: Optional list of layer names (overrides config.layers if provided)
    """
    board_bounds = pcb_data.board_info.board_bounds
    if not board_bounds:
        return

    coord = GridCoord(config.grid_step)
    layer_list = layers if layers is not None else config.layers
    num_layers = len(layer_list)
    min_x, min_y, max_x, max_y = board_bounds

    # Use board_edge_clearance if set, otherwise use track clearance
    edge_clearance = config.board_edge_clearance if config.board_edge_clearance > 0 else config.clearance
    # #1678: with a .kicad_dru rule the shared band is each kind's LOWEST floor
    # over the nets, and a net above it gets the rest while it routes
    # (net_keepouts.derive_edge_bands). A caller that replaced the scalar for
    # one search asked for that number, and gets it.
    _floors = getattr(config, 'edge_floors', None)
    via_edge = edge_clearance
    if _floors is not None and abs(edge_clearance - _floors.strictest) < 1e-9:
        edge_clearance, via_edge = _floors.track_band, _floors.via_band
    # Add track half-width to clearance (tracks need to stay away from edge).
    # #447: the edge band must use the width the map is STAMPED at -- build_base_obstacles
    # (repair_planes plane connections) stamps every obstacle at
    # min_track_width, wider than config.track_width, and routes the narrowest
    # connection with track_margin=0; a config.track_width band lets that wider copper
    # graze the outline sub-fab (crkbd/dilemma). Callers pass the stamped width here.
    # The track band per layer group: one band on every layer unless the
    # map's extra clearance differs by layer (a pair centreline's member
    # half-pitch, #1729) or the width it is stamped at does (the diff
    # engine's layer width, `stamp_track_width`, #1736). The via band spans
    # the stack at the scalar.
    _bands = {}
    for _i, _l in enumerate(layer_list):
        _tw = track_width if track_width is not None else config.stamp_track_width(_l)
        _bands.setdefault(edge_clearance + _tw / 2 + extra_on_layer(extra_clearance, _l),
                          []).append(_i)
    track_groups = list(_bands.items())
    via_edge_clearance = via_edge + config.via_size / 2 + extra_clearance

    # Convert to grid coordinates. Use to_grid_dist_safe (ceil) for the via
    # keep-out so grid quantization can't leave a via inside the edge clearance
    # (#170) - mirrors the via-clearance rounding in the obstacle cache.
    track_expand = max(coord.to_grid_dist(_t) for _t, _ in track_groups)
    via_expand = coord.to_grid_dist_safe(via_edge_clearance)

    # Get grid bounds
    gmin_x, gmin_y = coord.to_grid(min_x, min_y)
    gmax_x, gmax_y = coord.to_grid(max_x, max_y)

    # Check if we have a non-rectangular board outline. Multi-outline boards
    # (#304: split keyboards / panels carry several disjoint outer rings) pass
    # ALL outers so cells inside ANY of them stay routable.
    board_outlines = [o for o in (getattr(pcb_data.board_info, 'board_outlines', None) or [])
                      if len(o) >= 3]
    if not board_outlines:
        board_outline = pcb_data.board_info.board_outline
        if board_outline and len(board_outline) >= 3:
            board_outlines = [board_outline]
    # #441: a pad whose own copper reaches into the edge-clearance band (an edge
    # connector / edge-mounted part -- core1106_cam's U1, whose pads sit 0.05mm
    # from the edge) must stay landable, or every net on it becomes unroutable.
    # Exempt from the TRACK keep-out ONLY the pad's own copper cells, on the pad's
    # OWN layer, that lie ON the board (never a cell past the actual edge). This is
    # self-net-scoped: a foreign net on those cells would short the pad, so it
    # cannot ride the hole, and no edge-parallel corridor is exposed (the reach-
    # exemption disk that let chocofi's row0 hug the edge is gone).
    layer_exempt = _edge_band_pad_layer_exemption(
        pcb_data, coord, edge_clearance, layer_list, board_outlines, board_bounds,
        max(track_expand, via_expand) + 5)

    if board_outlines:
        # Use polygon-based blocking for non-rectangular boards
        _add_polygon_edge_obstacles(obstacles, board_outlines, coord, num_layers,
                                     track_groups, via_edge_clearance,
                                     gmin_x, gmin_y, gmax_x, gmax_y, track_expand, via_expand,
                                     layer_exempt=layer_exempt, progress=progress)
    else:
        # Use simple rectangular blocking
        for _gi, (_t, _idxs) in enumerate(track_groups):
            _add_rectangular_edge_obstacles(obstacles, coord, num_layers,
                                             board_bounds,
                                             _t, via_edge_clearance,
                                             layer_exempt=layer_exempt,
                                             layer_idxs=_idxs, stamp_vias=_gi == 0)

    # Block areas inside board cutouts (e.g., connector/switch openings)
    board_cutouts = pcb_data.board_info.board_cutouts
    if board_cutouts:
        for cutout in board_cutouts:
            if len(cutout) >= 3:
                _add_cutout_obstacles(obstacles, cutout, coord, track_groups,
                                      via_edge_clearance)

    # Milled inner contours (#505): Edge.Cuts boundaries that are neither holes
    # nor outer rings -- a pad-containing inner outline reclassified by
    # drop_pad_containing_cutouts. Only a BAND around the boundary is blocked,
    # never the interior: these enclose pads by definition (crkbd's encloses the
    # whole board), so a cutout-style `inside` fill would block everything.
    for contour in (getattr(pcb_data.board_info, 'board_edge_contours', None) or []):
        if len(contour) >= 3:
            _add_edge_contour_obstacles(obstacles, contour, coord, track_groups,
                                        via_edge_clearance)


def track_edge_point_test(pcb_data: PCBData, config: GridRouteConfig,
                          track_width: Optional[float] = None):
    """`ok(x, y)`: may a track of `track_width` END at the float point (x, y)?

    The same keep-out `add_board_edge_obstacles` stamps -- board edge
    clearance (else the track clearance) plus half the track width, off every
    boundary it stamps: the outer outline(s), else the bounds rectangle, the
    cut-outs and the milled inner contours -- measured exactly at the point
    rather than at a grid cell. For a sub-cell weld the router draws from a
    grid point it reached to a float it did not search: a pour-launch weld on
    fill copper at the zone's edge clearance ends a track half its width
    nearer the edge than the A* grid would ever let it go (smartknob GND
    0.042 mm into the 0.5 mm band). None when the board has no outline."""
    bi = pcb_data.board_info
    rings = [o for o in (getattr(bi, 'board_outlines', None) or []) if len(o) >= 3]
    if not rings and bi.board_outline and len(bi.board_outline) >= 3:
        rings = [bi.board_outline]
    if not rings and bi.board_bounds:
        x0, y0, x1, y1 = bi.board_bounds
        rings = [[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]]
    rings += [c for c in (bi.board_cutouts or []) if len(c) >= 3]
    rings += [c for c in (getattr(bi, 'board_edge_contours', None) or []) if len(c) >= 3]
    if not rings:
        return None
    a = np.array([p for r in rings for p in r], dtype=float)
    b = np.array([p for r in rings for p in (list(r[1:]) + [r[0]])], dtype=float)
    d = b - a
    ll = np.maximum((d * d).sum(axis=1), 1e-18)
    edge_clearance = (config.board_edge_clearance if config.board_edge_clearance > 0
                      else config.clearance)
    need = edge_clearance + (track_width if track_width is not None
                             else config.track_width) / 2

    def ok(x: float, y: float) -> bool:
        t = np.clip(((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / ll, 0.0, 1.0)
        dx = a[:, 0] + t * d[:, 0] - x
        dy = a[:, 1] + t * d[:, 1] - y
        return float(np.min(dx * dx + dy * dy)) >= (need - 1e-6) ** 2

    ok.need = need
    return ok


def _edge_band_pad_layer_exemption(pcb_data, coord: GridCoord, edge_clearance: float,
                                   layer_list, board_outlines, bounds, margin: int):
    """Per-layer cells of an in-band pad's OWN copper that lie ON the board --
    exempt from the board-edge TRACK keep-out (#441). A pad whose copper reaches
    into the edge-clearance band (an edge connector / edge-mounted part) must stay
    landable, but ONLY the pad's own copper on ITS layer is opened, and never a
    cell past the actual board edge -- so a foreign net cannot ride the hole (it
    would short the pad) and no edge-parallel corridor is exposed. Returns
    ``{layer_idx: set(packed gx<<32 | gy&0xFFFFFFFF)}``; ``{}`` when no pad reaches
    the band (the common edge-honoring board).

    `margin`: how many cells past the bounds the band is stamped. A pad farther
    out has no cell in it: of a window that is every pad of the board but the
    few on it or beside it."""
    min_x, min_y, max_x, max_y = bounds
    layer_index = {name: i for i, name in enumerate(layer_list)}
    step = coord.grid_step
    rings = [np.asarray(o, dtype=np.float64) for o in (board_outlines or []) if len(o) >= 3]
    gmnx, gmny = coord.to_grid(min_x, min_y)
    gmxx, gmxy = coord.to_grid(max_x, max_y)
    exempt: Dict[int, set] = {}
    far_x0, far_x1 = (gmnx - margin - 2) * step, (gmxx + margin + 2) * step
    far_y0, far_y1 = (gmny - margin - 2) * step, (gmxy + margin + 2) * step
    for fp in pcb_data.footprints.values():
        for pad in fp.pads:
            if getattr(pad, 'pad_type', '') == 'np_thru_hole':
                continue
            hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
            if not (far_x0 - hx - hy < pad.global_x < far_x1 + hx + hy
                    and far_y0 - hx - hy < pad.global_y < far_y1 + hx + hy):
                continue
            half = max(hx, hy)
            # Coarse pre-filter: only pads whose copper can reach the band matter.
            if not (pad.global_x - half < min_x + edge_clearance or
                    pad.global_x + half > max_x - edge_clearance or
                    pad.global_y - half < min_y + edge_clearance or
                    pad.global_y + half > max_y - edge_clearance):
                continue
            pad_layers = [layer_index[L] for L in expand_pad_layers(pad.layers, layer_list)
                          if L in layer_index]
            if not pad_layers:
                continue
            pgx, pgy = coord.to_grid(pad.global_x, pad.global_y)
            cells = pad_blocked_cells_array(
                pgx, pgy, hx, hy, 0.0, step,
                off_x=pad.global_x - pgx * step, off_y=pad.global_y - pgy * step,
                rotation_deg=getattr(pad, 'rect_rotation', 0.0) or 0.0)
            if len(cells) == 0:
                continue
            gx = cells[:, 0].astype(np.int64)
            gy = cells[:, 1].astype(np.int64)
            # ON-board only: a cell past the actual edge stays hard-blocked.
            if rings:
                onb = None
                px, py = gx * step, gy * step
                for r in rings:
                    ins = _points_inside_polygon(px, py, r[:, 0], r[:, 1],
                                                 np.roll(r[:, 0], -1), np.roll(r[:, 1], -1))
                    onb = ins if onb is None else (onb | ins)
            else:
                onb = (gx >= gmnx) & (gx <= gmxx) & (gy >= gmny) & (gy <= gmxy)
            keys = ((gx[onb] << 32) + (gy[onb] & 0xFFFFFFFF))
            if len(keys) == 0:
                continue
            kset = set(int(k) for k in keys)
            for li in pad_layers:
                exempt.setdefault(li, set()).update(kset)
    return exempt


# #423: max grid cells rasterized at once in the banded board-geometry keep-out
# passes (edge/off-board and cutouts). Bounds the transient numpy temporaries
# (px/py float64 + inside/edge_dist + where-index arrays) to roughly this many
# cells per band instead of the whole board, which on a large sparse board at a
# fine grid was ~2 GB. ~2M cells ≈ a few hundred MB of transient arrays per band;
# the whole bbox is covered in ceil(area/this) bands with byte-identical results.
_EDGE_BAND_CELLS = 2_000_000


def _rasterize_polygon_banded(poly_points, coord: GridCoord, margin: float,
                              clip_bounds=None, band_cells: int = _EDGE_BAND_CELLS):
    """Row-banded generator variant of :func:`_rasterize_polygon` (#423).

    Yields the same ``(gx_flat, gy_flat, inside, edge_dist)`` tuples, but one
    horizontal row-band at a time, so a whole-board-scale polygon never
    materialises tens of millions of cells of numpy temporaries at once. crkbd
    carries a 214x97 mm board-region cutout that rasterized to ~33 M cells
    (~1.2 GB) at grid_step 0.025 -- the dominant build peak after the edge pass.
    Byte-identical: the bands partition the bbox rows so every cell appears in
    exactly one band, with the same per-cell inside/edge_dist as the unbanded
    kernel. Yields nothing for a degenerate polygon or an empty/clipped bbox.
    """
    if len(poly_points) < 3:
        return
    poly = np.array(poly_points, dtype=np.float64)
    x1 = poly[:, 0]
    y1 = poly[:, 1]
    x2 = np.roll(poly[:, 0], -1)
    y2 = np.roll(poly[:, 1], -1)
    cmin_x, cmax_x = poly[:, 0].min() - margin, poly[:, 0].max() + margin
    cmin_y, cmax_y = poly[:, 1].min() - margin, poly[:, 1].max() + margin
    if clip_bounds is not None:
        cmin_x = max(cmin_x, clip_bounds[0]); cmin_y = max(cmin_y, clip_bounds[1])
        cmax_x = min(cmax_x, clip_bounds[2]); cmax_y = min(cmax_y, clip_bounds[3])
        if cmin_x > cmax_x or cmin_y > cmax_y:
            return
    gx_lo, gy_lo = coord.to_grid(cmin_x, cmin_y)
    gx_hi, gy_hi = coord.to_grid(cmax_x, cmax_y)
    gx_range = np.arange(gx_lo, gx_hi + 1, dtype=np.int32)
    nx = int(gx_range.size)
    if nx == 0 or gy_hi < gy_lo:
        return
    rows_per_band = max(1, band_cells // nx)
    px_axis = gx_range.astype(np.float64) * coord.grid_step
    for band_lo in range(gy_lo, gy_hi + 1, rows_per_band):
        band_hi = min(band_lo + rows_per_band - 1, gy_hi)
        gy_range = np.arange(band_lo, band_hi + 1, dtype=np.int32)
        gx_grid, gy_grid = np.meshgrid(gx_range, gy_range)
        gx_flat = gx_grid.ravel()
        gy_flat = gy_grid.ravel()
        # #546: scanline + threshold-banded kernels (see _rasterize_polygon);
        # both consumers threshold edge_dist against clearances < margin.
        py_axis = gy_range.astype(np.float64) * coord.grid_step
        inside = _scanline_inside_rows(px_axis, py_axis, x1, y1, x2, y2).ravel()
        edge_dist = _banded_edge_distance_rows(
            px_axis, py_axis, x1, y1, x2, y2,
            margin + coord.grid_step).ravel()
        yield gx_flat, gy_flat, inside, edge_dist


def _add_cutout_obstacles(obstacles: GridObstacleMap, cutout: List[Tuple[float, float]],
                          coord: GridCoord, track_groups, via_edge_clearance: float):
    """Block tracks and vias inside a board cutout and within clearance of its edges.

    Cells whose centre is inside the cutout polygon are blocked on all layers; cells
    just outside whose track/via copper would intrude past the edge are blocked too.
    `track_groups` is [(track keep-out reach, layer indices)], one entry unless
    the reach differs by layer. #423: rasterized in row bands so a
    whole-board-scale cutout polygon does not spike memory (byte-identical to
    the unbanded stamp).
    """
    margin = max(max(t for t, _ in track_groups), via_edge_clearance) + coord.grid_step
    for gx_flat, gy_flat, inside, edge_dist in _rasterize_polygon_banded(cutout, coord, margin):
        ring_via = (~inside) & (edge_dist < via_edge_clearance - GRID_TIE_EPS)
        for track_edge_clearance, layer_idxs in track_groups:
            ring_track = (~inside) & (edge_dist < track_edge_clearance - GRID_TIE_EPS)
            # #422: cutouts are permanent board geometry -> static keep-out bitmap.
            _block_cells_on_layers(obstacles, gx_flat, gy_flat,
                                   inside | ring_track, layer_idxs, static=True)
        via_mask = inside | ring_via
        if via_mask.any():
            obstacles.add_static_blocked_vias_batch(
                np.column_stack([gx_flat[via_mask], gy_flat[via_mask]]))


def _add_edge_contour_obstacles(obstacles: GridObstacleMap, contour: List[Tuple[float, float]],
                                coord: GridCoord, track_groups, via_edge_clearance: float):
    """Block a clearance BAND on both sides of a milled inner contour (#505).

    Unlike :func:`_add_cutout_obstacles` this never blocks the polygon interior.
    These contours are pad-containing by construction -- that is exactly why
    drop_pad_containing_cutouts refused to treat them as holes -- so filling the
    inside would blank the board (crkbd's contour encloses all 870+ pads). What
    the geometry does demand is edge clearance: KiCad mills along the line and
    grades copper against it, so a track may not come within the edge clearance
    from EITHER side. `_points_edge_distance` is unsigned, so one distance test
    covers both sides. `track_groups` as `_add_cutout_obstacles`'.
    """
    margin = max(max(t for t, _ in track_groups), via_edge_clearance) + coord.grid_step
    for gx_flat, gy_flat, _inside, edge_dist in _rasterize_polygon_banded(
            contour, coord, margin):
        band_via = edge_dist < via_edge_clearance - GRID_TIE_EPS
        for track_edge_clearance, layer_idxs in track_groups:
            band_track = edge_dist < track_edge_clearance - GRID_TIE_EPS
            # #422: board geometry is permanent -> static keep-out bitmap.
            _block_cells_on_layers(obstacles, gx_flat, gy_flat, band_track,
                                   layer_idxs, static=True)
        if band_via.any():
            obstacles.add_static_blocked_vias_batch(
                np.column_stack([gx_flat[band_via], gy_flat[band_via]]))


def _add_rectangular_edge_obstacles(obstacles: GridObstacleMap, coord: GridCoord, num_layers: int,
                                     bounds, track_edge_clearance: float,
                                     via_edge_clearance: float, layer_exempt=None,
                                     layer_idxs=None, stamp_vias: bool = True):
    """Add obstacles for simple rectangular board outline.

    ``bounds`` is the rectangle in mm and the two clearances are the keep-out
    reaches in mm. Each band is measured from the EXACT edge
    (``GridCoord.edge_band_limits``), never from the edge rounded to the grid:
    an edge between grid lines that rounded OUTWARD let a track centre sit on
    the first cell inside it, up to half a cell short of the clearance (#1519).

    The via keep-out band (via_expand) reaches FURTHER inboard than the track
    band (track_expand) because a via is wider than a track. Each edge sweep must
    therefore cover max(track_expand, via_expand) cells in from the edge and block
    track layers / vias per-cell: sweeping only track_expand (the old behaviour)
    never visited the inner via-only band, so route.py dropped vias up to
    (via_expand - track_expand) cells past the via keep-out, intruding into the
    board-edge clearance (#170). The track keep-out and the parallel corner
    handoff to the left/right sweeps are unchanged. ``layer_exempt`` (#441) keeps
    an in-band pad's own copper cells landable on its own layer.
    ``layer_idxs`` (default every layer) are the layers the track band is
    stamped on, and ``stamp_vias`` False leaves the via band to another call:
    a caller whose track reach differs by layer calls once per reach.
    """
    if layer_idxs is None:
        layer_idxs = range(num_layers)
    _le = layer_exempt or {}
    min_x, min_y, max_x, max_y = bounds
    gmin_x, gmin_y = coord.to_grid(min_x, min_y)
    gmax_x, gmax_y = coord.to_grid(max_x, max_y)
    track_expand = coord.to_grid_dist(track_edge_clearance)
    via_expand = coord.to_grid_dist_safe(via_edge_clearance)
    edge_expand = max(track_expand, via_expand)
    grid_margin = edge_expand + 5
    # Band limits per axis: a cell is in the band iff g <= lo or g >= hi.
    # The track band also blocks a cell exactly at its reach, the via band
    # does not -- the tie rules the two bands have always had.
    t_lo_x, t_hi_x = coord.edge_band_limits(min_x, max_x, track_edge_clearance, False)
    t_lo_y, t_hi_y = coord.edge_band_limits(min_y, max_y, track_edge_clearance, False)
    v_lo_x, v_hi_x = coord.edge_band_limits(min_x, max_x, via_edge_clearance, True)
    v_lo_y, v_hi_y = coord.edge_band_limits(min_y, max_y, via_edge_clearance, True)

    # Sweep item 8 (#625 follow-up): the four edge sweeps called
    # add_static_blocked_cell/add_static_blocked_via once PER CELL per layer
    # (~300k+ FFI calls per build on a bbox-outline board). The bands are
    # rectangles, so each sweep is one meshgrid + the same per-axis masks,
    # exempt keys filtered with packed-int np.isin (the exact key packing the
    # scalar used, including the & 0xFFFFFFFF wrap), and two _batch calls.
    # The static bitmaps are idempotent sets, so equal cell sets = equal
    # state, regardless of add order.
    _le_packed = {li: np.sort(np.fromiter(s, dtype=np.int64, count=len(s)))
                  for li, s in _le.items() if s}

    def _sweep(gx_lo, gx_hi, gy_lo, gy_hi, track_mask_fn, via_mask_fn, by_x):
        xs = np.arange(gx_lo, gx_hi + 1, dtype=np.int64)
        ys = np.arange(gy_lo, gy_hi + 1, dtype=np.int64)
        if not len(xs) or not len(ys):
            return
        axis = xs if by_x else ys
        tmask = track_mask_fn(axis)
        vmask = via_mask_fn(axis)
        GX, GY = np.meshgrid(xs, ys, indexing='ij')
        gxf, gyf = GX.ravel(), GY.ravel()
        cell_t = np.repeat(tmask, len(ys)) if by_x else np.tile(tmask, len(xs))
        cell_v = np.repeat(vmask, len(ys)) if by_x else np.tile(vmask, len(xs))
        if cell_t.any():
            tx, ty = gxf[cell_t], gyf[cell_t]
            keys = (tx << 32) + (ty & 0xFFFFFFFF)
            for layer_idx in layer_idxs:
                ex = _le_packed.get(layer_idx)
                keep = ~np.isin(keys, ex) if ex is not None else slice(None)
                kx, ky = tx[keep], ty[keep]
                if len(kx):
                    obstacles.add_static_blocked_cells_batch(np.column_stack(
                        [kx, ky, np.full(len(kx), layer_idx, dtype=np.int64)]
                    ).astype(np.int32))
        if stamp_vias and cell_v.any():
            obstacles.add_static_blocked_vias_batch(np.column_stack(
                [gxf[cell_v], gyf[cell_v]]).astype(np.int32))

    # Left edge (full height, so it also covers the via band at both left
    # corners); right edge (full height); top/bottom middle spans.
    _sweep(gmin_x - grid_margin, max(t_lo_x, v_lo_x),
           gmin_y - grid_margin, gmax_y + grid_margin,
           lambda gx: gx <= t_lo_x,
           lambda gx: gx <= v_lo_x, True)
    _sweep(min(t_hi_x, v_hi_x), gmax_x + grid_margin,
           gmin_y - grid_margin, gmax_y + grid_margin,
           lambda gx: gx >= t_hi_x,
           lambda gx: gx >= v_hi_x, True)
    _sweep(t_lo_x + 1, t_hi_x - 1,
           gmin_y - grid_margin, max(t_lo_y, v_lo_y),
           lambda gy: gy <= t_lo_y,
           lambda gy: gy <= v_lo_y, False)
    _sweep(t_lo_x + 1, t_hi_x - 1,
           min(t_hi_y, v_hi_y), gmax_y + grid_margin,
           lambda gy: gy >= t_hi_y,
           lambda gy: gy >= v_hi_y, False)


def _add_polygon_edge_obstacles(obstacles: GridObstacleMap, polygons,
                                 coord: GridCoord, num_layers: int,
                                 track_groups, via_edge_clearance: float,
                                 gmin_x: int, gmin_y: int, gmax_x: int, gmax_y: int,
                                 track_expand: int, via_expand: int, layer_exempt=None,
                                 progress=None):
    """Add obstacles for non-rectangular board outline using polygon testing.

    ``polygons`` is one outer ring or a LIST of outer rings (#304): a cell is
    on-board if inside ANY ring, and the edge distance is the minimum over all
    rings. For each grid cell in the bounding box area, checks if it's outside
    the board or too close to an edge (within clearance distance). Uses numpy
    vectorization for all geometry computations.
    """
    if polygons and isinstance(polygons[0], tuple):
        polygons = [polygons]
    grid_margin = max(track_expand, via_expand) + 5

    gx_lo = gmin_x - grid_margin
    gx_hi = gmax_x + grid_margin
    gy_lo = gmin_y - grid_margin
    gy_hi = gmax_y + grid_margin
    gx_range = np.arange(gx_lo, gx_hi + 1, dtype=np.int32)
    nx = int(gx_range.size)
    if nx == 0 or gy_hi < gy_lo:
        return

    # Per-ring edge arrays (computed once). on-board = inside ANY ring; edge
    # distance is the min over all rings' edges concatenated.
    ring_edges = []
    for polygon in polygons:
        poly_arr = np.array(polygon, dtype=np.float64)
        ring_edges.append((poly_arr[:, 0], poly_arr[:, 1],
                           np.roll(poly_arr[:, 0], -1), np.roll(poly_arr[:, 1], -1)))
    x1, y1, x2, y2 = (np.concatenate([e[i] for e in ring_edges]) for i in range(4))

    # (a window well inside the board: no edge within reach of it, and one cell on the board as all the others are)
    away = max(max(t for t, _ in track_groups), via_edge_clearance) + coord.grid_step
    if not np.any((np.maximum(x1, x2) >= gx_lo * coord.grid_step - away) & (np.minimum(x1, x2) <= gx_hi * coord.grid_step + away)
                  & (np.maximum(y1, y2) >= gy_lo * coord.grid_step - away) & (np.minimum(y1, y2) <= gy_hi * coord.grid_step + away)):
        at = np.array([gx_lo * coord.grid_step]), np.array([gy_lo * coord.grid_step])
        if any(_scanline_inside_rows(*at, *edges).any() for edges in ring_edges):
            return

    # #423: process the bounding box in horizontal ROW BANDS instead of one
    # whole-board array. On a large sparse board (split keyboard) the off-board
    # keep-out spans nearly the whole bbox, so the full-board (px, py, inside,
    # where-index) temporaries were ~2 GB of numpy at grid_step 0.025 -- the
    # dominant peak of the entire route (build_base_obstacle_map alone hit
    # ~1.8 GB). Banding bounds the transient set to ~_EDGE_BAND_CELLS cells and
    # is byte-identical: each cell falls in exactly one band and is stamped with
    # the same rule (outside -> all layers + via; inside within clearance ->
    # track/via), just in row-band order.
    rows_per_band = max(1, _EDGE_BAND_CELLS // nx)
    px_axis = gx_range.astype(np.float64) * coord.grid_step
    # #546: threshold for the banded distance kernel -- strictly above both
    # consumer clearances so their `<` comparisons are exact.
    _dist_thr = (max(max(t for t, _ in track_groups), via_edge_clearance)
                 + coord.grid_step)
    # #556: per-band progress (the edge pass is the long pole on complex
    # outlines; the band index gives the GUI a real percentage).
    _n_bands = (gy_hi - gy_lo) // rows_per_band + 1 if gy_hi >= gy_lo else 0
    for _band_i, band_lo in enumerate(range(gy_lo, gy_hi + 1, rows_per_band)):
        if progress is not None:
            progress("board edge", _band_i, _n_bands)
        band_hi = min(band_lo + rows_per_band - 1, gy_hi)
        gy_range = np.arange(band_lo, band_hi + 1, dtype=np.int32)
        gx_grid, gy_grid = np.meshgrid(gx_range, gy_range)  # (nband, nx)
        gx_flat = gx_grid.ravel()
        gy_flat = gy_grid.ravel()
        py_axis = gy_range.astype(np.float64) * coord.grid_step

        inside = None
        for (rx1, ry1, rx2, ry2) in ring_edges:
            ins = _scanline_inside_rows(px_axis, py_axis,
                                        rx1, ry1, rx2, ry2).ravel()
            inside = ins if inside is None else (inside | ins)

        outside_idx = np.where(~inside)[0]
        inside_idx = np.where(inside)[0]

        # Block all outside (off-board) points (all layers + vias). #422: board
        # geometry is PERMANENT, so stamp it into the static keep-out bitmap
        # (1 bit/cell). (A band-only variant that skips the deep off-board was
        # measured net-negative -- computing each cell's edge distance to decide
        # band membership cost more than the stamping it saved, and it perturbed
        # a few routes -- so the full off-board fill is kept.)
        if outside_idx.size > 0:
            out_cells = np.column_stack([gx_flat[outside_idx], gy_flat[outside_idx]])
            for layer_idx in range(num_layers):
                layer_col = np.full((out_cells.shape[0], 1), layer_idx, dtype=np.int32)
                obstacles.add_static_blocked_cells_batch(np.hstack([out_cells, layer_col]))
            obstacles.add_static_blocked_vias_batch(out_cells)

        # Compute edge distances for inside points (#546: banded kernel --
        # exact below _dist_thr, which caps both consumer clearances)
        if inside_idx.size > 0:
            min_dist = _banded_edge_distance_rows(
                px_axis, py_axis, x1, y1, x2, y2,
                _dist_thr).ravel()[inside_idx]
            in_gx = gx_flat[inside_idx]
            in_gy = gy_flat[inside_idx]

            # Block tracks if too close to edge (one band per track reach)
            for track_edge_clearance, layer_idxs in track_groups:
                track_mask = min_dist < track_edge_clearance
                if not np.any(track_mask):
                    continue
                track_gx = in_gx[track_mask]
                track_gy = in_gy[track_mask]
                track_cells = np.column_stack([track_gx, track_gy])
                # #441: keys for per-layer pad-own-copper exemption (see
                # _edge_band_pad_layer_exemption). Only layers with an exempt set
                # pay the filter; every other layer stamps the full band.
                _le = layer_exempt or {}
                track_keys = ((track_gx.astype(np.int64) << 32)
                              + (track_gy.astype(np.int64) & 0xFFFFFFFF)) if _le else None
                for layer_idx in layer_idxs:
                    ex = _le.get(layer_idx)
                    if ex:
                        keep = ~np.isin(track_keys, np.fromiter(ex, dtype=np.int64, count=len(ex)))
                        cells_L = track_cells[keep]
                    else:
                        cells_L = track_cells
                    if cells_L.shape[0] == 0:
                        continue
                    layer_col = np.full((cells_L.shape[0], 1), layer_idx, dtype=np.int32)
                    obstacles.add_static_blocked_cells_batch(np.hstack([cells_L, layer_col]))

            # Block vias if too close to edge
            via_mask = min_dist < via_edge_clearance
            if np.any(via_mask):
                via_gx = in_gx[via_mask]
                via_gy = in_gy[via_mask]
                obstacles.add_static_blocked_vias_batch(np.column_stack([via_gx, via_gy]))


def block_via_cells_near_drills(obstacles: GridObstacleMap,
                                 drill_holes, via_drill: float,
                                 hole_to_hole_clearance: float, grid_step: float):
    """Block via-placement cells within the hole-to-hole drill minimum of each
    drill hole.

    A via placed on the grid sits at its cell's real center; block the cell when
    that center is within the required center-to-center distance of the REAL
    drill center, tested in mm -- NOT as a floored/quantized integer-cell disk.
    Flooring the radius (or centering the disk on the quantized drill cell) lets
    a via land a sub-cell inside the hole-to-hole minimum (issue #70 / #125:
    PAD-DRILL-VIA-DRILL at the default 0.1mm grid). Being exact in mm avoids both
    the under-block (a real fab violation) and the over-block (lost routability).

    Shared by the signal router (add_drill_hole_obstacles) and route_planes
    (_add_drill_hole_via_obstacles) so both enforce the keepout identically.

    Args:
        obstacles: the obstacle map to add via-blocks to
        drill_holes: iterable of (x_mm, y_mm, drill_diameter_mm)
        via_drill: drill diameter of the via being placed (mm)
        hole_to_hole_clearance: minimum drill edge-to-edge clearance (mm)
        grid_step: grid resolution (mm)
    """
    if hole_to_hole_clearance <= 0:
        return
    coord = GridCoord(grid_step)
    stamps = _Stamps()

    def cells(hx, hy, required_dist):
        # Boundary cells resolve OPEN (GRID_TIE_EPS): required_dist is often an
        # exact multiple of grid_step (drill 0.4 + via 0.2 + clearance 0.3 = 0.6
        # = 6 x a 0.1 grid), which put cell centres exactly on the disc edge and
        # made the blocked set depend on the hole's board position (measured: 8
        # different sets for one hole).
        req_sq = (required_dist - GRID_TIE_EPS) ** 2
        gx, gy = coord.to_grid(hx, hy)
        expand = coord.to_grid_dist_safe(required_dist) + 1  # ceil + 1-cell bbox margin
        # #546: vectorized disc (was a Python double loop per drill). Same
        # cell-center-in-mm test, same per-drill cell multiset.
        exs = np.arange(gx - expand, gx + expand + 1, dtype=np.int64)
        eys = np.arange(gy - expand, gy + expand + 1, dtype=np.int64)
        dx = exs.astype(np.float64) * grid_step - hx
        dy = eys.astype(np.float64) * grid_step - hy
        mask = (dx * dx)[:, np.newaxis] + (dy * dy)[np.newaxis, :] < req_sq
        ii, jj = np.nonzero(mask)
        return np.column_stack([exs[ii], eys[jj]])
    for hx, hy, drill_dia in drill_holes:
        # Required center-to-center distance = drill/2 + via_drill/2 + clearance.
        at = (hx, hy, drill_dia / 2.0 + via_drill / 2.0 + hole_to_hole_clearance)
        # (a board's holes stay: the same in every map of it)
        stamps.add(kept_shape(('drill', *at, grid_step), lambda: cells(*at)), stamps.PLACES)     # noqa: B023
    stamps.stamp_all(obstacles)


def _pad_has_copper(pad) -> bool:
    """True if the pad has copper on any layer (so its track clearance is enforced
    by the copper-pad obstacle). NPTH mounting holes return False -- they need the
    separate drill track keep-out (issue #233). Most list only *.Mask/*.Paste, but
    some libraries write *.Cu on an np_thru_hole pad (hole keep-out), so trust the
    pad type first: an NPTH pad never carries a copper ring (issue #260)."""
    if getattr(pad, 'pad_type', '') == 'np_thru_hole':
        return False
    return any(l == '*.Cu' or l.endswith('.Cu') for l in pad.layers)


def block_track_cells_near_drills(obstacles: GridObstacleMap, drill_holes,
                                  track_width: float, clearance: float,
                                  grid_step: float, layer_idxs, axis_steps: bool = False):
    """Block TRACK cells on each layer in ``layer_idxs`` within
    ``drill/2 + track/2 + clearance`` of every drill hole, so a routed track
    cannot cross an NPTH mounting hole or a foreign PTH barrel (issue #233).

    NPTH mounting holes parse as ``drill>0`` with only a ``*.Mask`` layer, so the
    copper-pad blocker (_add_pad_obstacle / the plane pad loop) stamps NO cell for
    them and nothing else stops a track running straight over the hole -- a real
    fab short, which the drill removes. This mirrors block_via_cells_near_drills
    (exact mm-distance disc, not a floored integer disk -- issue #70/#125) but
    stamps track cells on copper layers and uses the copper-to-hole ``clearance``
    rather than the hole-to-hole drill minimum. A drill goes through every layer,
    so the multi-layer signal map passes all copper layer indices; the single-layer
    plane map passes just its own. ``axis_steps`` (the map of a search that takes
    an axis step on its two ends alone, build_base_obstacle_map's `via_exact`):
    a hole off the grid also closes both ends of an axis step that passes inside
    its disc (routing_utils.capsule_axis_gap_cells).
    """
    if clearance < 0 or not layer_idxs:
        return
    coord = GridCoord(grid_step)
    chunks = []
    for hx, hy, drill_dia in drill_holes:
        # A track centerline must stay this far from the real drill centre.
        required_dist = drill_dia / 2.0 + track_width / 2.0 + clearance
        req_sq = (required_dist - GRID_TIE_EPS) ** 2   # tie -> OPEN, see above
        gx, gy = coord.to_grid(hx, hy)
        expand = coord.to_grid_dist_safe(required_dist) + 1  # ceil + 1-cell bbox margin
        # #546: vectorized disc (was a Python double loop per drill). Same
        # cell-center-in-mm test, same per-drill cell multiset.
        exs = np.arange(gx - expand, gx + expand + 1, dtype=np.int64)
        eys = np.arange(gy - expand, gy + expand + 1, dtype=np.int64)
        dx = exs.astype(np.float64) * grid_step - hx
        dy = eys.astype(np.float64) * grid_step - hy
        mask = (dx * dx)[:, np.newaxis] + (dy * dy)[np.newaxis, :] < req_sq
        ii, jj = np.nonzero(mask)
        if ii.size:
            chunks.append(np.column_stack([exs[ii], eys[jj]]).astype(np.int32))
        if axis_steps:
            _gap = capsule_axis_gap_cells(hx, hy, hx, hy, required_dist, grid_step)
            if len(_gap):
                chunks.append(_gap)
    if not chunks:
        return
    arr = np.vstack(chunks)
    for li in layer_idxs:
        layer_col = np.full((arr.shape[0], 1), li, dtype=np.int32)
        obstacles.add_blocked_cells_batch(np.hstack([arr, layer_col]))


def override_pad_hole_track_cells(pcb_data: PCBData, track_width: float,
                                  base_clearance: float, grid_step: float,
                                  extra_clearance: float = 0.0,
                                  include_plated: bool = True) -> np.ndarray:
    """Grid cells a routed TRACK must stay out of around the drill holes of
    pads carrying a per-pad clearance OVERRIDE (``pad.local_clearance``) --
    the #326 residual hole_clearance class (ghoul).

    KiCad's hole-clearance rule is NET-INDEPENDENT and honors the pad's
    clearance override, so copper of ANY net -- including the pad's own --
    must stay ``local_clearance`` off the hole wall unless it actually lands
    on (connects to) the pad's copper. Two classes need cells beyond the
    normal keep-outs:

    * NPTH pads (no copper): the standard NPTH keep-out enforces only the
      fab floor (NPTH_TO_TRACK_CLEARANCE, 0.20); an override above that
      (ghoul's zero-ring switch holes carry 0.3) widens the required disc.
    * PTH pads (``include_plated``): own-net pads are skipped by the
      copper-pad blockers entirely (exclude_net_id), so nothing keeps a
      same-net track off the hole of a zero-annular-ring pad. Stamp the
      override radius, but leave cells whose center lies inside the pad
      copper (bounding-disc approximation, ``max(size)/2``) free so a
      direct landing on the pad stays routable -- KiCad exempts copper
      that touches the pad.

    Pads without an override (or whose override is already covered by the
    existing keep-outs) contribute nothing, so behavior for normal pads is
    unchanged. Returns an (N, 2) int32 array of (gx, gy) cells; callers
    stamp them on every routing layer -- a drill goes through the board.
    """
    coord = GridCoord(grid_step)
    npth_floor = max(base_clearance, defaults.NPTH_TO_TRACK_CLEARANCE)
    cells = []
    for pads in pcb_data.pads_by_net.values():
        for pad in pads:
            if pad.drill <= 0:
                continue
            lc = getattr(pad, 'local_clearance', 0.0) or 0.0
            has_copper = _pad_has_copper(pad)
            # Below this, the existing keep-outs (NPTH floor stamp / the
            # copper-pad blocker, whose disc always reaches past the hole
            # since size >= drill) already cover the requirement.
            already_covered = base_clearance if has_copper else npth_floor
            if lc <= already_covered:
                continue
            if has_copper and not include_plated:
                continue
            exempt_r_sq = None
            if has_copper:
                exempt_r = max(pad.size_x, pad.size_y) / 2.0
                # Note the SIGN: this radius exempts cells from being blocked,
                # so resolving its boundary tie OPEN means growing it, not
                # shrinking it like every other epsilon here. Both edges of this
                # predicate therefore move the same way -- toward fewer blocked
                # cells -- which is what "tie -> OPEN" means for the outcome.
                exempt_r_sq = (exempt_r + GRID_TIE_EPS) ** 2
            for hx, hy, drill_dia in pad_drill_circles(pad):
                required = drill_dia / 2.0 + track_width / 2.0 + lc + extra_clearance
                req_sq = (required - GRID_TIE_EPS) ** 2   # tie -> OPEN, see above
                gx, gy = coord.to_grid(hx, hy)
                expand = coord.to_grid_dist_safe(required) + 1
                for ex in range(-expand, expand + 1):
                    cx = (gx + ex) * grid_step
                    for ey in range(-expand, expand + 1):
                        cy = (gy + ey) * grid_step
                        if (cx - hx) ** 2 + (cy - hy) ** 2 >= req_sq:
                            continue
                        if exempt_r_sq is not None and \
                           (cx - pad.global_x) ** 2 + (cy - pad.global_y) ** 2 < exempt_r_sq:
                            continue
                        cells.append((gx + ex, gy + ey))
    if not cells:
        return np.zeros((0, 2), dtype=np.int32)
    return np.array(cells, dtype=np.int32)


def block_track_cells_near_override_pad_holes(obstacles: GridObstacleMap,
                                              pcb_data: PCBData, track_width: float,
                                              base_clearance: float, grid_step: float,
                                              layer_idxs, extra_clearance: float = 0.0,
                                              include_plated: bool = True):
    """Stamp override_pad_hole_track_cells on each layer in ``layer_idxs``."""
    arr = override_pad_hole_track_cells(pcb_data, track_width, base_clearance,
                                        grid_step, extra_clearance, include_plated)
    if arr.shape[0] == 0 or not layer_idxs:
        return
    for li in layer_idxs:
        layer_col = np.full((arr.shape[0], 1), li, dtype=np.int32)
        obstacles.add_blocked_cells_batch(np.hstack([arr, layer_col]))


_HOLE_CLR_CACHE = {}          # board path -> (project stamp, (rule, origin))
_HOLE_CLR_ANNOUNCED = set()   # (board path, floor) pairs already printed (rules_said.once)
_HOLE_CLR_ORIGIN = set()      # paths whose CURRENT floor came from
                              # fab_floor_origin, i.e. a later step's writeback
                              # had relaxed the rule below what the board declared


def _project_stamp(path: str):
    """What identifies the CONTENT of ``path``'s sibling ``.kicad_pro`` and of
    the board file without reading them: an ``(mtime_ns, size, inode)`` per
    file, or None when neither exists.

    The hole-clearance cache is keyed on this, not on the path alone. A path
    key served the FIRST value for the life of the process, and the GUI plugin
    is one process for a whole KiCad session: a user who saved a new Board
    Setup min hole clearance kept routing at the old one. The inode is in the
    stamp because every writer here replaces the project atomically
    (tmp + ``os.replace``), which gives the file a new inode even when the
    write lands in the same mtime tick at the same size.
    """
    out = []
    # The project, and the board file: the origin record may live on the
    # board itself (tool_records), where a GUI session's survives KiCad's save.
    # Not a sibling-copy list (copy_board.SIBLING_EXTS): exactly these two.
    stem = os.path.splitext(path)[0]
    for stamped in (stem + '.kicad_pro', stem + '.kicad_pcb'):
        try:
            st = os.stat(stamped)
            out.append((st.st_mtime_ns, st.st_size, st.st_ino))
        except (OSError, ValueError, TypeError):
            out.append(None)
    return tuple(out) if any(out) else None


def _file_hole_floor(path: str):
    """``(rule, origin)`` the board's sibling project declares, in mm.

    ``rule`` is ``design_settings.rules.min_hole_clearance`` exactly as
    :func:`list_nets.board_constraint` reads it -- None when the project does
    not declare the key, a float (possibly 0.0) when it does -- and ``origin``
    is ``kicad_routing_tools.fab_floor_origin.min_hole_clearance``
    (:func:`fix_kicad_drc_settings.declared_fab_floor`, None when absent).

    Cached per path and re-read whenever the project's stamp changes. The read
    itself is not cheap enough to repeat: ``read_design_rules`` reads the whole
    ``.kicad_pcb`` to count its copper layers, measured 0.07-3.4 ms per call on
    the tracked boards (2.3 MB kit-dev-coldfire), and while a route step asks
    a handful of times, ``plane_region_connector.npth_floor_ok`` asks once per
    plane seed point. The stamp costs about 1 us.
    """
    stamp = _project_stamp(path)
    hit = _HOLE_CLR_CACHE.get(path)
    if hit is not None and hit[0] == stamp:
        return hit[1]
    try:
        from list_nets import board_constraint
        from fix_kicad_drc_settings import declared_fab_floor
        rec = (board_constraint(path, 'min_hole_clearance'),
               declared_fab_floor(path, 'min_hole_clearance'))
    except Exception:                                           # noqa: BLE001
        rec = (None, None)
    _HOLE_CLR_CACHE[path] = (stamp, rec)
    return rec


def _live_hole_rule(pcb_data):
    """The ``min_hole_clearance`` (mm) the LIVE board declares, when
    ``pcb_data`` was built from a pcbnew board (``build_pcb_data_from_board``)
    and the board declares one; else None, which leaves the file to decide.

    Read through ``PCBData.live_rules_provider`` -- the #1187 channel, asked
    NOW rather than captured at build, because mid-plan the floors the GUI's
    writers lowered live only in pcbnew's memory and a PCBData built before a
    step is still in use after it. The provider answers only DECLARED rules
    (``fix_kicad_drc_settings.live_declared_rules``): pcbnew holds a project-
    less board at a factory 0.25 that its file does not declare, and that
    stand-in is not a floor."""
    provider = getattr(pcb_data, 'live_rules_provider', None)
    if not callable(provider):
        return None
    try:
        live = provider()
    except Exception:                                           # noqa: BLE001
        return None
    v = (live or {}).get('min_hole_clearance')
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return None
    return float(v)


def declared_hole_clearance(pcb_data: PCBData, pcb_file: str = None):
    """``(floor_mm, source)``: the copper-to-HOLE floor this board declares.

    The computation behind :func:`resolve_hole_clearance` -- no explicit
    config override, no announcement -- shared with ``compare_pcb_data``, which
    checks that a board built from pcbnew and the same board parsed from its
    file declare the same floor. ``source`` is ``'fab_floor_origin'``,
    ``'live board'``, ``'project'`` or ``''`` (declares nothing, floor 0.0).

    THE FILE (every CLI, and any PCBData parsed from disk): the sibling
    project's ``rules.min_hole_clearance`` when positive, raised to its
    ``fab_floor_origin`` when that is larger -- exactly what this read before
    the live branch existed.

    THE LIVE BOARD (a PCBData from ``build_pcb_data_from_board``): the rule is
    pcbnew's in-memory ``m_HoleClearance`` when the live board DECLARES it
    (``fix_kicad_drc_settings.live_declared_rules``), so a Board Setup edit
    counts before it is saved and a board with no file at all (#1238) is
    still priced. pcbnew holds every project-less board -- 19 of the 22
    tracked boards -- at a factory 0.25 its file does not declare; pricing
    that would hold the GUI's tracks 0.25 off every NPTH wall and switch on
    the #1038 via keep-out, where the CLI, which reads no rule from the same
    file, holds tracks at the 0.20 fab floor (or the routing clearance, when
    larger) and lays no via keep-out. A board that declares no rule live
    reads the file, which then declares none either. The origin is the
    file's either way: it is a record in the project, which pcbnew's design
    settings do not carry.
    """
    path = pcb_file or getattr(pcb_data, 'source_path', "") or ""
    rule, origin = _file_hole_floor(path) if path else (None, None)
    # A live board's records are its own (what the session wrote, saved or
    # not, and on a board with no file): PCBData.live_records_provider.
    _records = getattr(pcb_data, 'live_records_provider', None)
    if callable(_records):
        try:
            _o = ((_records() or {}).get('fab_floor_origin') or {}).get(
                'min_hole_clearance')
            origin = float(_o) if isinstance(_o, (int, float)) and _o > 0 else None
        except Exception:                                       # noqa: BLE001
            pass
    live = _live_hole_rule(pcb_data)
    if live is not None:
        v, src = (live, 'live board') if live > 0 else (0.0, '')
    else:
        v = float(rule) if rule and rule > 0 else 0.0
        src = 'project' if v > 0 else ''
    if origin and origin > v:
        v, src = float(origin), 'fab_floor_origin'
    return v, src


def resolve_hole_clearance(pcb_data: PCBData, config,
                           pcb_file: str = None) -> float:
    """The copper-to-HOLE floor this board declares, in mm (0.0 = none).

    Resolved ENGINE-SIDE off ``PCBData.source_path`` (the #498 mechanism built
    for exactly this), so both fronts inherit it with no wiring. An explicit
    ``config.hole_clearance`` wins and stops the read.

    ``pcb_file`` overrides the parsed ``source_path`` when a caller holds the
    authoritative path -- the #498 rule the rest of the toolchain follows,
    "the CALLER's path when it has one, else ``PCBData.source_path``". Added
    for #761: a board staged into a temp dir and parsed from there carries a
    ``source_path`` that is not the board the caller means, and
    ``grade_pad_legality``/``QuenchState`` already thread ``pcb_file`` to
    ``PadClearanceModel.for_board`` for exactly that reason. Default ``None``
    keeps every existing caller bit-identical.

    TWO sources, and the larger wins: ``design_settings.rules`` (what the
    project declares NOW) and ``kicad_routing_tools.fab_floor_origin`` (what it
    declared before this chain touched it). The second is needed because the
    first is not durable -- each writeback clamps the live rule down to the
    clearance that step routed at, so a chain ERASES the author's declaration
    after step 1. Measured on a tigard pour+route chain declaring 0.25: the
    pour left ``rules`` at 0.15 and the route step read 0.15, i.e. below the
    0.20 fab floor, and stopped honouring the board without saying anything.
    Reading the origin too makes the declaration survive the whole chain, which
    is the only reading under which "the board declares 0.25" means what a user
    would expect. See :func:`fix_kicad_drc_settings.declared_fab_floor`.

    WHO ACTUALLY INHERITS IT, precisely -- everything routed through
    ``add_drill_hole_obstacles`` (signal, diff pairs, BGA/QFN fanout, via
    ``build_base_obstacle_map``), plus ``plane_obstacle_builder`` which builds
    its own map and therefore needed the call adding separately. #617 added the
    call at every site that DECIDES WHERE COPPER GOES in the three engines this
    docstring used to name as uncovered: ``plane_region_connector``
    (``npth_floor_ok`` seeds, ``wide_route_clear`` legs, ``build_base_obstacles``
    stamps), ``pcb_modification`` (``_seg_worst_offender``'s shortfall ranking
    and ``nudge_grazing_microshift``'s detector + acceptance gate) and
    ``placement/fanout_clearance`` (``_Repair``'s NPTH keep-out rects). #1038
    added ``pcb_modification.smooth_octolinear_chains`` (a shortcut CHOOSES
    where copper goes; refusing one keeps the original copper) and the VIA-
    copper keep-out around NPTH holes in ``add_drill_hole_obstacles``. That
    one is NOT floored at the fab floor, so any value above 0 turns it on --
    including the ``min_hole_clearance`` route.py's writeback puts in each
    route step's output project (see the comment there).

    STILL AT THE FLAT ``NPTH_TO_TRACK_CLEARANCE``, and deliberately so -- read
    this before "finishing the job":

    * ``pcb_modification.close_soft_joints`` and ``_connector_clear`` gate a
      BRIDGE between two pieces of copper that already exist (a soft joint's
      caps already overlap; a stub snap spans at most 1.5 track widths). When
      such a bridge violates a declared floor the flanking copper almost always
      does too, so raising the gate drops the repair without removing the
      violation -- measured, 99.96% of the refusals it would add.
    * ``pcb_modification.nudge_grazing_octolinear`` and
      ``placement/fanout_clearance.nudge_vias_for_unresolved`` are all-or-
      nothing repairs: refusing their one clearing candidate abandons the
      defect they exist to fix (measured: a -0.1 mm net-to-net overlap left in
      place; a #130 pad-via graze left unrelocated) rather than routing around
      the hole.

      **This bullet survived #756, which tried to raise a floor there and
      found out why not.** That change wanted
      ``nudge_vias_for_unresolved``'s via-DRILL-to-via-DRILL floor to follow
      the board's ``min_hole_to_hole`` (a different key from this helper's --
      ``list_nets._FLOOR_SOURCES``' ``hole_to_hole`` rather than
      ``hole_clearance``), because ``check_drc`` ``_pin_up``s exactly that
      value and both of its drill arms add it, so the pass was emitting drill
      pairs its own grader then flagged.

      A ONE-RUNG RAISE WAS MEASURED AND REJECTED, by this bullet's own
      argument: a review swept 8673 configurations of that pass's rig shape and
      625 lost the repair at the shipped 0.6 mm budget, 13 of them abandoning a
      landing ``check_drc`` grades CLEAN. What shipped is a two-rung ladder --
      prefer the declared floor, re-sweep at the fab floor when nothing clears
      -- whose second rung is the pre-#756 behaviour exactly. So the site
      stopped being all-or-nothing for that floor rather than the rule being
      bent for it, and the copper-to-hole floors this helper serves are
      untouched and still flat.

      **The lesson to carry, and it cost two reviews to get right:** "the
      grader raises this floor too" is a reason to WANT a raise, never on its
      own a licence to take one here. The question this bullet asks -- what
      happens when the one candidate is refused -- still has to be answered,
      and a ladder is how you answer it without giving up either.
    * ``placement/legality.PartPads`` builds its NPTH keep-out radii from a bare
      ``fp``/``clearance`` pair with no board pointer in hand. **#761 threaded
      the parameter rather than the board**: ``legality.resolve_npth_floor``
      calls this helper ONCE in the caller and passes the resolved float down,
      so ``PartPads`` still holds no board pointer while the two call sites
      that read hole keep-outs (``grade_pad_legality``, ``QuenchState``) do
      carry the declared floor. The four that read only pad rects, extents or
      silk deliberately do not. This bullet is kept, corrected rather than
      deleted, because "it cannot reach here" was true for two issues and a
      reader who remembers it needs to see that it stopped being true.

    The rule the first three encode: raise this floor on passes that CHOOSE
    where new copper goes or that MOVE copper by a measured shortfall, not on
    passes whose only alternative to their one candidate is doing nothing.

    Why it exists: this keep-out was priced at a hardcoded
    ``max(clearance, NPTH_TO_TRACK_CLEARANCE)`` -- a flat 0.20 fab floor -- and
    never read the board, while `check_drc` DOES read `min_hole_clearance`
    (:2390). So on a board declaring 0.25 the router would route into a band its
    own checker then flagged. Measured: a route came within 0.2263 mm of BUS1's
    NPTH against a declared 0.25, a real 0.0237 mm violation, routing-introduced
    and confirmed independently by kicad-cli. It was the single DRC failure on
    that board.

    Where the value comes from -- the project file, or on the GUI the live
    board's design settings -- is :func:`declared_hole_clearance`. The file
    read is cached per path and re-read when the project changes
    (:func:`_project_stamp`): the obstacle map is rebuilt per net, and a
    path-only key kept a KiCad session on the first value it read.
    """
    explicit = getattr(config, 'hole_clearance', 0.0) or 0.0
    if explicit > 0:
        return float(explicit)
    path = pcb_file or getattr(pcb_data, 'source_path', "") or ""
    # The DECLARED floor outranks the CURRENT rule, because the rule is not
    # durable: every writeback clamps `rules.min_hole_clearance` down to the
    # clearance that step routed at, so from step 2 onward the author's
    # declaration is gone from the only place this used to look. Measured on a
    # tigard pour+route chain declaring 0.25 -- the pour's writeback left rules
    # at 0.15 and the route step then read 0.15, below the 0.20 fab floor, and
    # silently stopped honouring the board. The original survives in
    # `fab_floor_origin` (seeded at the first writeback, carried down with the
    # project), so declared_hole_clearance takes the larger of the two.
    # Raise-only, exactly like the rest of this helper: a board with no
    # origin, or an origin at or below the rule, is bit-identical.
    v, _source = declared_hole_clearance(pcb_data, pcb_file)
    if _source == 'fab_floor_origin':
        _HOLE_CLR_ORIGIN.add(path)
    else:
        _HOLE_CLR_ORIGIN.discard(path)
    if v > defaults.NPTH_TO_TRACK_CLEARANCE \
            and rules_said.once(_HOLE_CLR_ANNOUNCED, (path, v)):
        _src = ("the floor the board ORIGINALLY declared, which a later step's "
                "writeback relaxed in the project"
                if _source == 'fab_floor_origin' else "the board's own "
                "min_hole_clearance")
        # #1217: the floor holds copper off NPTH walls only; a via drill and a
        # PTH barrel are held at copper clearance. Say so where the number is
        # announced, or it reads as a promise for every hole.
        print(f"Copper-to-hole {v:g}mm for NPTH holes (from {_src}, above the "
              f"{defaults.NPTH_TO_TRACK_CLEARANCE}mm fab floor); plated holes "
              f"and vias: copper clearance")
    return v


def _hole_stamp_widths(config: GridRouteConfig,
                       extra_clearance: float) -> Dict[Tuple[float, float], List[int]]:
    """{(track width a hole keep-out stamps at, extra clearance on the layer):
    its layer indices}.

    A hole keep-out is written for the call's `track_width`, which holds on a
    map that leaves the rest of a wider track to its margin. A map that bakes
    each layer's width (`reserve_layer_widths`, the diff engine) gives such a
    track no margin, so the stamp itself has to reach for it: half of what the
    layer's width exceeds the call's by.

    A pair's CENTRELINE map (`extra_clearance` > 0) has more to cover. A
    member rides the layer's half-pitch off the centreline (`extra_on_layer`,
    #1729), and at a 45-degree bend the outer member's corner stands off it by
    half-pitch / cos(22.5 deg). Grazing pads and tracks are necked afterwards
    (`_neck_terminal_grazes`), but a neck looks at copper, not at holes, so
    here the stamp is the only thing holding the board's copper-to-hole
    clearance.

    One entry at (`track_width`, `extra_clearance`) on a single-ended map with
    no such layer."""
    groups: Dict[Tuple[float, float], List[int]] = {}
    for idx, layer in enumerate(config.layers):
        over = max(0.0, config.route_reserve_width(layer) - config.track_width)
        width = config.track_width + over
        extra = extra_on_layer(extra_clearance, layer)
        if extra > 0:
            width += 2.0 * extra * (1.0 / math.cos(math.radians(22.5)) - 1.0)
        groups.setdefault((width, extra), []).append(idx)
    return groups


def stamp_hole_rule_pad_holes(obstacles, pads, config: GridRouteConfig,
                              extra_clearance: float = 0.0) -> None:
    """#1853: hold copper off the HOLES of ``pads`` -- plated or not -- at the
    board's `.kicad_dru` hole_clearance rules (`config.hole_rules`): track
    cells on each layer the rule binds at the rule's value, and via cells
    where a new via's copper (hole_r + value + via_size/2 from the hole's
    centre, the #1038 idiom) reaches past the hole-to-hole stamp. A plated
    hole's only other keep-out is its pad's copper, which a rule wider than
    the ring plus the copper clearance reaches past.

    ``obstacles`` is anything with `add_blocked_cells_batch` /
    `add_blocked_vias_batch`: the base map (pads of the nets a step does not
    route), a routed net's map (`add_net_pads_as_obstacles`), or the per-net
    cache's collector (`precompute_net_obstacles`). No-op with no such rule,
    so a board without one builds the same map."""
    hr = getattr(config, 'hole_rules', None)
    if hr is None:
        return
    by_layer: Dict[tuple, list] = {}
    by_via: Dict[float, list] = {}
    for pad in pads:
        if not (getattr(pad, 'drill', 0) or 0) > 0:
            continue
        circles = None
        for li, layer in enumerate(config.layers):
            v = hr.pad_value(pad, layer)
            if v is None:
                continue
            if circles is None:
                circles = pad_drill_circles(pad)
            by_layer.setdefault((li, v), []).extend(circles)
        # a new via's copper, read as a via, on the layers it is on
        vals = [hr.pad_value(pad, l, 'via') for l in hr.new_via_layers]
        vals = [x for x in vals if x is not None]
        if vals:
            c = max(vals) + (config.via_size - config.via_drill) / 2.0
            if c > config.hole_to_hole_clearance + 1e-9:
                if circles is None:
                    circles = pad_drill_circles(pad)
                by_via.setdefault(round(c, 9), []).extend(circles)
    if not by_layer and not by_via:
        return
    widths = _hole_stamp_widths(config, extra_clearance)
    for (li, v), holes in by_layer.items():
        for (stamp_w, stamp_ex), stamp_layers in widths.items():
            if li in stamp_layers:
                block_track_cells_near_drills(obstacles, holes, stamp_w,
                                              v + stamp_ex, config.grid_step, [li])
    for c, holes in by_via.items():
        block_via_cells_near_drills(obstacles, holes, config.via_drill, c, config.grid_step)


def add_drill_hole_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                              config: GridRouteConfig, nets_to_route_set: set,
                              extra_clearance: float = 0.0, axis_steps: bool = False):
    """Keep routed copper off existing drill holes -- vias, PTH pad barrels, and
    NPTH mounting holes alike (excluding the net(s) being routed, which must still
    reach their own through-holes).

    Two keep-outs:
      - TRACK crossing of NPTH (no-copper) holes on ALL copper layers, uses
        ``config.clearance`` -- a track can't be routed across a mounting hole
        whose only layer is *.Mask (issue #233). PTH pads and vias carry copper,
        so their track clearance is already enforced by the pad/via copper
        obstacles (with the real pad shape, not a round-drill approximation);
      - VIA placement (hole-to-hole drill minimum) near EVERY drill, uses
        ``config.hole_to_hole_clearance``.

    Args:
        obstacles: The obstacle map to add to
        pcb_data: PCB data containing vias and pads with drills
        config: Routing configuration
        nets_to_route_set: Set of net IDs being routed (excluded from blocking)
        axis_steps: the holes' track keep-outs also close an axis step that
            passes inside them (block_track_cells_near_drills)
    """
    # The board's own copper-to-hole floor, once per call (cached per board).
    _hole_clr = resolve_hole_clearance(pcb_data, config)

    drill_holes = []   # every drill -> via (hole-to-hole) keep-out
    npth_holes = []    # no-copper holes only -> track keep-out
    npth_slot_holes = []  # milled SLOT subset: board-edge clearance applies (#448)
    peg_holes = []     # #1753 net-less pads whose copper equals the drill

    # Via drills. The hole-to-hole keep-out is NET-INDEPENDENT (#335): a drill
    # does not care about net membership, and the old own-net exemption let the
    # router drill a new via within h2h of its own fanout via (cparti SPIm_SCK/
    # MOSI, zynq). Ref-count safe: drill keep-outs live only in the static base
    # map -- per-net caches (precompute_net_obstacles) never stamp or remove
    # them. The exemption survives ONLY for the track keep-out below, which is
    # what "reach your own through-holes" actually needs.
    for via in pcb_data.vias:
        if via.drill > 0:
            drill_holes.append((via.x, via.y, via.drill))

    # Add pad drills (through-hole AND NPTH mounting pads carry drills)
    for net_id, pads in pcb_data.pads_by_net.items():
        for pad in pads:
            if pad.drill > 0:
                # Slot drills expand to circles along the slot axis (short-
                # dimension diameter) instead of one long-dimension disc --
                # a 30.2x1mm milled slot must not become a 30mm round keep-out.
                circles = pad_drill_circles(pad)
                drill_holes.extend(circles)
                if not _pad_has_copper(pad):
                    # NPTH holes have no copper: the track keep-out applies to
                    # every net -- including the pad's own nominal net (#328
                    # net-tied mounting holes; copper across one's "own" NPTH
                    # hole is just as cut by the drill).
                    npth_holes.extend(circles)
                    # Milled SLOTS are board edge to KiCad's DRC (#448):
                    # copper near a slot wall is graded at copper_edge_clearance,
                    # not the NPTH hole floor. Track them separately so the
                    # slot keep-out can grow to the edge clearance below.
                    (_c1, _c2, _r) = pad_drill_capsule(pad)
                    if abs(_c2[0] - _c1[0]) > 1e-9 or abs(_c2[1] - _c1[1]) > 1e-9:
                        npth_slot_holes.extend(circles)
                elif (plated_drill_exposed(pad)
                      and net_id not in nets_to_route_set):
                    # #441: a PLATED pad whose copper ring does NOT span its drill
                    # (a near-zero annular mounting hole -- vfo_ctrl's U4 "MH":
                    # 0.001mm copper over a 2.5mm drill) leaves the hole exposed,
                    # so _pad_has_copper is True but the pad-copper obstacle is a
                    # ~1um speck that never keeps a track off the real 2.5mm drill.
                    # Treat it as NPTH for the TRACK keep-out too. Scoped to pads
                    # FOREIGN to the nets being routed so a genuinely reachable (if
                    # degenerate) signal pad is never made unroutable.
                    npth_holes.extend(circles)
                elif flush_drill_peg(pad):
                    # #1753: copper EQUAL to the drill on a net-less pad. Its
                    # copper obstacle already holds tracks `clearance` off the
                    # wall; the board's copper-to-hole floor is stamped below.
                    peg_holes.extend(circles)

    _hole_widths = _hole_stamp_widths(config, extra_clearance)

    # Track keep-out for NPTH holes on every copper layer (issue #233). The
    # copper-to-NPTH-hole floor is the JLC "NPTH to Track" fab value, never below
    # the routing clearance.
    if npth_holes:
        # extra_clearance covers geometry offset from the routed centerline
        # (diff-pair P/N tracks ride +-(gap+width)/2 off it), matching how every
        # other obstacle in that base map is inflated (issue #268).
        # `_hole_clr` is the BOARD's own min_hole_clearance -- raise-only, so a
        # board declaring nothing is byte-identical (see resolve_hole_clearance).
        for (_stamp_w, _stamp_ex), _stamp_layers in _hole_widths.items():
            npth_clr = (max(config.clearance, defaults.NPTH_TO_TRACK_CLEARANCE,
                            _hole_clr) + _stamp_ex)
            block_track_cells_near_drills(obstacles, npth_holes, _stamp_w,
                                          npth_clr, config.grid_step, _stamp_layers, axis_steps=axis_steps)

    # #1853: a .kicad_dru hole_clearance rule holds copper off the HOLE of
    # another net's pad (`stamp_hole_rule_pad_holes`). The pads of the nets
    # this step routes are stamped with the rest of their net's keep-outs
    # (the per-net cache and `add_net_pads_as_obstacles`), so that a net
    # still reaches its own holes while every other net is held off them.
    if getattr(config, 'hole_rules', None) is not None:
        stamp_hole_rule_pad_holes(
            obstacles, [p for nid, ps in pcb_data.pads_by_net.items()
                        if nid not in nets_to_route_set for p in ps],
            config, extra_clearance)

    # #1753: a net-less pad whose copper EQUALS its drill has no ring, so its
    # copper clearance is the whole distance to the hole and KiCad's
    # copper-to-hole rule binds whenever the board declares more. Held at
    # max(clearance, that floor) -- KiCad's rule, not the NPTH 0.20 track fab
    # floor -- and only when it reaches past the copper obstacle, so a board
    # declaring no more than its clearance builds the same map.
    if peg_holes and _hole_clr > config.clearance + 1e-9:
        for (_stamp_w, _stamp_ex), _stamp_layers in _hole_widths.items():
            block_track_cells_near_drills(obstacles, peg_holes, _stamp_w,
                                          _hole_clr + _stamp_ex,
                                          config.grid_step, _stamp_layers, axis_steps=axis_steps)

    # Milled NPTH SLOTS are board edge to KiCad (#448): its DRC grades copper
    # proximity to the slot wall at copper_edge_clearance (sofle_pico SW25),
    # which is usually ABOVE the NPTH hole floor stamped above. Grow the slot
    # keep-out to the effective edge clearance for tracks, and keep via COPPER
    # (not just its drill) the same distance off the slot wall. No-op when the
    # edge clearance doesn't exceed the NPTH floor (byte-identical maps).
    if npth_slot_holes:
        edge_eff = (config.board_edge_clearance if config.board_edge_clearance > 0
                    else config.clearance)
        if edge_eff + extra_clearance > max(config.clearance, defaults.NPTH_TO_TRACK_CLEARANCE,
                                            _hole_clr) + extra_clearance:
            for (_stamp_w, _stamp_ex), _stamp_layers in _hole_widths.items():
                block_track_cells_near_drills(obstacles, npth_slot_holes, _stamp_w,
                                              edge_eff + _stamp_ex, config.grid_step,
                                              _stamp_layers, axis_steps=axis_steps)
        # Via-copper edge band: block_via_cells_near_drills builds its radius as
        # hole_r + clearance + via_drill/2, so passing
        # edge_eff + (via_size - via_drill)/2 yields hole_r + edge_eff + via_size/2
        # -- the via COPPER edge held edge_eff off the slot wall.
        via_slot_clr = edge_eff + (config.via_size - config.via_drill) / 2.0
        if via_slot_clr > config.hole_to_hole_clearance:
            block_via_cells_near_drills(obstacles, npth_slot_holes, config.via_drill,
                                        via_slot_clr, config.grid_step)

    # NPTH holes whose pad carries a clearance OVERRIDE above the fab floor
    # (KiCad's hole_clearance honors it, #326 residual). Plated pads are left
    # to the copper-pad blockers here: stamping their hole annulus would make
    # zero-annular-ring pads unreachable for their own signal net.
    for (_stamp_w, _stamp_ex), _stamp_layers in _hole_widths.items():
        block_track_cells_near_override_pad_holes(
            obstacles, pcb_data, _stamp_w, config.clearance,
            config.grid_step, _stamp_layers,
            extra_clearance=_stamp_ex, include_plated=False)

    # Via keep-out (hole-to-hole drill minimum) near every drill.
    if config.hole_to_hole_clearance > 0 and drill_holes:
        block_via_cells_near_drills(obstacles, drill_holes, config.via_drill,
                                    config.hole_to_hole_clearance, config.grid_step)

    # #1038: via COPPER off an NPTH hole wall at the copper-to-hole floor. The
    # h2h stamp above holds the via's DRILL off the hole, which leaves its
    # annulus (via_size - via_drill)/2 closer: a 0.5/0.3 via at h2h 0.25 puts
    # copper 0.15 mm from the hole, inside the board's declared 0.25 that
    # check_drc's via-hole arm grades (run 32 routed_c3: J5 and J1). It reads
    # the same resolved floor as the TRACK keep-out above (but not its 0.20
    # fab floor, below), held by the same idiom as the #448/#505 via bands
    # (hole_r + clr + via_drill/2 == copper edge `clr` off the wall), and only
    # when it is wider than the h2h stamp already laid.
    #
    # It fires whenever `_hole_clr` > 0 -- an explicit config.hole_clearance,
    # the board's fab_floor_origin, or ANY `rules.min_hole_clearance` in its
    # project -- at max(clearance, that), which is what check_drc's via-hole
    # arm grades. NOT at the flat NPTH_TO_TRACK 0.20: that is a TRACK routing
    # policy, not a KiCad rule, and grading or stamping vias at it invents
    # phantoms (#505/crkbd).
    #
    # SCOPE, precisely: route.py's DRC writeback writes rules.min_hole_clearance
    # into each route step's output project (at the clearance the step routed
    # at), so from step 2 of any chain on, every board reads as declaring a
    # floor and this stamp holds via copper at least `clearance` off every NPTH
    # wall. Only a board with no project, or one declaring nothing -- in a
    # chain, step 1 of such a board -- keeps its pre-#1038 via map
    # byte-identical (test_505's no-override case pins that). `npth_holes`
    # also carries #441's ring-uncovered plated holes, which check_drc's via
    # arm does not grade, and the #1753 pegs join it here: this arm's floor,
    # max(clearance, _hole_clr), is already the one they are held to.
    #
    # Both via arms (this one and the #505 override arm) live in
    # block_via_cells_near_npth_floors, which the plane engines' map
    # (plane_region_connector.build_base_obstacles) calls too.
    block_via_cells_near_npth_floors(
        obstacles, pcb_data, npth_holes + peg_holes, config.via_size,
        config.via_drill, config.clearance, config.hole_to_hole_clearance, _hole_clr,
        config.grid_step)


def block_via_cells_near_npth_floors(obstacles: GridObstacleMap,
                                     pcb_data: PCBData, npth_holes,
                                     via_size: float, via_drill: float,
                                     clearance: float,
                                     hole_to_hole_clearance: float,
                                     hole_clr: float, grid_step: float):
    """The two VIA keep-outs around no-copper holes that the hole-to-hole
    drill stamp does not cover, shared by every map that places vias.

    1. #1038: via COPPER off every hole in ``npth_holes`` at
       ``max(clearance, hole_clr)``, the board's copper-to-hole floor
       (``hole_clr`` = :func:`resolve_hole_clearance`; 0 = none declared,
       and the arm stays off).
    2. #505: via COPPER off an NPTH pad's hole at its ``local_clearance``
       override (#326), read off ``pcb_data`` for every NPTH pad of every net.

    Each arm only stamps when it reaches past the h2h drill stamp the caller
    already laid at ``hole_to_hole_clearance``. ``npth_holes`` is the
    caller's list of (x, y, drill) circles, net-independent (a drill does not
    care whose net it nominally is).

    The plane engines' map (``plane_region_connector.build_base_obstacles``:
    region joins, the KiCad-oracle links, repair_planes) used to have neither
    arm: on neo6502 the finalize's oracle links put two 0.7 mm vias 0.10 and
    0.15 mm inside MH3's 1.85 mm override.
    """
    if npth_holes and hole_clr > 0:
        _via_hole_clr = max(clearance, hole_clr) + (via_size - via_drill) / 2.0
        if _via_hole_clr > hole_to_hole_clearance + 1e-9:
            block_via_cells_near_drills(obstacles, npth_holes, via_drill,
                                        _via_hole_clr, grid_step)

    # VIA arm of the #326 override (#505). KiCad's hole_clearance holds a via's
    # COPPER -- not merely its drill -- `local_clearance` off the hole wall. For
    # an NPTH pad nothing enforced that: the pad has no copper, so the pad-copper
    # blocker never stamps it, and the only via keep-out is the caller's
    # hole-to-hole DRILL minimum, which is measured drill-to-drill at a much smaller
    # value. pinci shipped 5 vias 0.76-1.13mm from 0.9/1.3mm-override mounting
    # holes, every one satisfying h2h (1.427mm) while KiCad wanted 2.225/2.625mm.
    # Scoped to NPTH like the track arm: a plated pad's own copper obstacle
    # already keeps vias off, and stamping its annulus would strand
    # zero-annular-ring pads.
    # block_via_cells_near_drills builds hole_r + clearance + via_drill/2, so
    # passing lc + (via_size - via_drill)/2 yields hole_r + lc + via_size/2 --
    # the via COPPER edge held `lc` off the hole wall (same idiom as the #448
    # slot band in add_drill_hole_obstacles).
    _via_override: Dict[float, list] = {}
    for _pads in pcb_data.pads_by_net.values():
        for _pad in _pads:
            if _pad.drill <= 0 or _pad_has_copper(_pad):
                continue
            _lc = getattr(_pad, 'local_clearance', 0.0) or 0.0
            if _lc <= 0:
                continue
            _via_clr = _lc + (via_size - via_drill) / 2.0
            if _via_clr <= hole_to_hole_clearance:
                continue          # the h2h stamp already covers this override
            _via_override.setdefault(round(_via_clr, 9), []).extend(
                pad_drill_circles(_pad))
    for _clr, _circles in _via_override.items():
        block_via_cells_near_drills(obstacles, _circles, via_drill,
                                    _clr, grid_step)


def via_floor_npth_holes(pcb_data: PCBData, routed_net_ids) -> list:
    """The ``npth_holes`` a via map hands :func:`block_via_cells_near_npth_floors`:
    every NPTH hole of every net (a drill does not care whose net it is), plus
    #441's ring-uncovered plated holes FOREIGN to ``routed_net_ids`` and
    #1753's net-less pegs -- the population ``add_drill_hole_obstacles`` hands
    its own via arm, so
    the plane maps that place vias (``plane_region_connector``'s base map and
    ``plane_obstacle_builder``'s via map, #1514) hold the same holes."""
    holes = []
    for _nid, _pads in pcb_data.pads_by_net.items():
        for _pad in _pads:
            if _pad.drill <= 0:
                continue
            if not _pad_has_copper(_pad):
                holes.extend(pad_drill_circles(_pad))
            elif ((plated_drill_exposed(_pad) and _nid not in routed_net_ids)
                  or flush_drill_peg(_pad)):
                holes.extend(pad_drill_circles(_pad))
    return holes


@_area_composed
def add_net_stubs_as_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                                net_id: int, config: GridRouteConfig,
                                extra_clearance: float = 0.0, _shapes=None):
    """Add a net's stub segments as obstacles to the map.

    ``_shapes`` (internal): this net's #1181 filled graphic shapes, handed to
    the #1226 rung re-run so it does not rescan the board for them."""
    if getattr(config, 'via_span', None):                # #1842: the span's view
        from via_span import obstacle_board as _span_board
        pcb_data = _span_board(pcb_data, config)
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)
    # Cross-class clearance (PR392): price this net's stub copper at its own KiCad
    # pairwise clearance = max(routing-side floor, its netclass). obstacle_clearance
    # is a superset of #326 B5's per-net clearance (identical when the routing-side
    # floor isn't elevated), so a foreign routed net keeps max(classA, classB).
    obs_clearance = config.obstacle_clearance(net_id)

    # Add segments - use actual segment width and the routing-side reserve width (#156)
    # FFI batching (2026-08-14): accumulate + stamp once per layer, byte-identical.
    _via_only = isinstance(obstacles, _RungViaSink)   # #1226 rung re-run: vias only
    _nb_cells: Dict[int, list] = {}
    _nb_vias: list = []
    for seg in pcb_data.segments:
        if seg.net_id != net_id:
            continue
        layer_idx = layer_map.get(seg.layer)
        if layer_idx is None:
            continue
        reserve_width = config.route_reserve_width(seg.layer)
        seg_width = seg.width if hasattr(seg, 'width') and seg.width > 0 else config.get_track_width(seg.layer)
        # #498: a .kicad_dru layer rule REPLACES the pair clearance on seg.layer.
        # #1931: a net's copper graphic is a Graphic to a scoped rule.
        if getattr(seg, 'graphic', False) and config.scoped_clearance is not None:
            seg_clearance = config.layer_clearance(
                seg.layer, config.obstacle_clearance(net_id, graphic=True), net_id,
                graphic=True)
        else:
            seg_clearance = config.layer_clearance(seg.layer, obs_clearance, net_id)
        # A track-scoped DRU rule RAISES the seg-vs-seg requirement only (#735).
        trk_clearance = config.track_obstacle_clearance(
            seg.net_id, seg_clearance, graphic=getattr(seg, 'graphic', False))
        expansion_mm = (reserve_width / 2 + seg_width / 2 + trk_clearance
                        + extra_on_layer(extra_clearance, seg.layer))
        via_block_mm = (config.via_size / 2 + seg_width / 2 + seg_clearance + extra_clearance
                        + config.via_hole_extra(seg_clearance))
        if not _via_only:
            _c = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                             seg.end_x, seg.end_y,
                                             expansion_mm, coord.grid_step)
            if len(_c):
                _nb_cells.setdefault(layer_idx, []).append(_c)
        _v = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                         seg.end_x, seg.end_y,
                                         via_block_mm, coord.grid_step)
        if len(_v):
            _nb_vias.append(_v)
    for _li, _arrs in sorted(_nb_cells.items()):
        _call = np.concatenate(_arrs) if len(_arrs) > 1 else _arrs[0]
        _rows = np.empty((len(_call), 3), dtype=np.int32)
        _rows[:, :2] = _call
        _rows[:, 2] = _li
        obstacles.add_blocked_cells_batch(np.ascontiguousarray(_rows))
    if _nb_vias:
        _vall = np.concatenate(_nb_vias) if len(_nb_vias) > 1 else _nb_vias[0]
        obstacles.add_blocked_vias_batch(np.ascontiguousarray(_vall.astype(np.int32)))
    # #1181: a net-tagged filled graphic of this net is copper inside too.
    if _shapes is None:
        from check_drc import filled_graphic_shapes
        _shapes = [_sh for _sh in filled_graphic_shapes(pcb_data) if _sh.net_id == net_id]
    for _sh in _shapes:
        _runs = filled_graphic_interior_runs(
            pcb_data, coord, _sh, getattr(pcb_data.board_info, 'board_bounds', None))
        if not len(_runs):
            continue
        _li = layer_map.get(_sh.layer)
        if _li is not None:
            obstacles.add_blocked_cell_spans_batch(_interior_run_rows(_runs, _li))
        obstacles.add_blocked_via_spans_batch(_runs)
    # #1226: a net searched at its own via size reads only its rung, so this
    # copper must be there too, at that rung's via. These per-net adds build
    # the maps routing_context.build_single_ended_obstacles returns; without
    # this, every via of a routed net's search was legal on foreign copper.
    _stamp_rungs_at_own_via(obstacles, config, lambda s, c: add_net_stubs_as_obstacles(
        s, pcb_data, net_id, c, extra_clearance, _shapes=_shapes), populated_only=True)


@_area_composed
def add_diff_pair_own_stubs_as_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                                          p_net_id: int, n_net_id: int,
                                          config: GridRouteConfig,
                                          exclude_endpoints: List[Tuple[float, float]] = None,
                                          extra_clearance: float = 0.0,
                                          exclude_cells: Set[Tuple[int, int]] = None):
    """Add a diff pair's own stub segments as obstacles to prevent centerline from crossing them.

    This is different from add_net_stubs_as_obstacles which adds OTHER nets' stubs.
    Here we add the SAME pair's stubs so the centerline route avoids crossing them,
    but we exclude the stub endpoints where we need to connect.

    Args:
        obstacles: The obstacle map to modify
        pcb_data: PCB data containing segments
        p_net_id: Net ID of P net
        n_net_id: Net ID of N net
        config: Routing configuration
        exclude_endpoints: List of (x, y) positions to exclude from blocking (stub connection points)
        extra_clearance: Additional clearance to add
        exclude_cells: Additional grid cells to exclude from blocking (e.g.
            connector corridors of a multi-point leg, so a previous leg's
            tracks at a shared terminal don't block the opposite-side setback)
    """
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)

    # Convert exclude endpoints to grid coordinates with some radius
    # Use max track width for exclusion radius
    exclude_grid_cells = set(exclude_cells) if exclude_cells else set()
    max_track_width = config.get_max_track_width()
    exclude_radius = max(2, coord.to_grid_dist(max_track_width * 2))  # 2x track width radius
    if exclude_endpoints:
        for ex, ey in exclude_endpoints:
            gex, gey = coord.to_grid(ex, ey)
            for dx in range(-exclude_radius, exclude_radius + 1):
                for dy in range(-exclude_radius, exclude_radius + 1):
                    if dx*dx + dy*dy <= exclude_radius * exclude_radius:
                        exclude_grid_cells.add((gex + dx, gey + dy))

    # Add segments - use actual segment width and layer-specific routing track width
    for seg in pcb_data.segments:
        if seg.net_id != p_net_id and seg.net_id != n_net_id:
            continue
        layer_idx = layer_map.get(seg.layer)
        if layer_idx is None:
            continue

        # Compute expansion based on actual segment width and the routing-side reserve (#156)
        reserve_width = config.route_reserve_width(seg.layer)
        seg_width = seg.width if hasattr(seg, 'width') and seg.width > 0 else config.get_track_width(seg.layer)
        # #498: a .kicad_dru layer rule REPLACES the pair clearance on seg.layer.
        seg_clearance = config.layer_clearance(seg.layer, config.clearance)
        expansion_mm = (reserve_width / 2 + seg_width / 2 + seg_clearance
                        + extra_on_layer(extra_clearance, seg.layer))
        via_block_mm = (config.via_size / 2 + seg_width / 2 + seg_clearance + extra_clearance
                        + config.via_hole_extra(seg_clearance))
        _add_segment_obstacle_with_exclusion(
            obstacles, seg, coord, layer_idx, exclude_grid_cells, expansion_mm, via_block_mm
        )


@_area_composed
def add_diff_pair_own_pads_as_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                                         p_net_id: int, n_net_id: int,
                                         config: GridRouteConfig,
                                         exempt_capsules: List[Tuple[float, float, float, float, float]] = None,
                                         extra_clearance: float = 0.0,
                                         exempt_pads: set = None):
    """Add a diff pair's own pads as obstacles for centerline routing.

    The diff pair's nets are excluded from the base obstacle map so the route can
    reach its own pads - but that also lets the centerline (and its offset P/N
    tracks) cross the partner polarity's pads mid-route, creating shorts. This
    blocks the pair's own pads everywhere EXCEPT inside the given exempt capsules,
    which carve out the connector corridors at the route endpoints (from the
    pad-pair center out past the setback position) where the route legitimately
    approaches and fans out to the pads.

    Args:
        obstacles: The obstacle map to modify
        pcb_data: PCB data containing pads
        p_net_id: Net ID of P net
        n_net_id: Net ID of N net
        config: Routing configuration
        exempt_capsules: List of (x1, y1, x2, y2, radius_mm) capsules in mm where
            pad blocking is skipped
        extra_clearance: Additional clearance to add (diff pair half-spacing)
        exempt_pads: Optional set of id(pad) allowed to be opened by the capsules.
            A capsule only carves out the corridor of the leg that built it, so on
            a multi-point pair another terminal's pad that happens to fall inside
            this corridor must stay fully blocked - otherwise the partner-polarity
            track grazes it (castor_pollux: J2's corridor clipped the bottom of
            J11's 4mm connector pad). When None, every own pad is exemptable
            (the old behavior, correct for a single-terminal corridor set).
    """
    # #1842: under a via span an own pad with no copper on the span's layers
    # (and no drill) blocks no via site of the span, as a foreign one does.
    # (The own STUBS need no view: a stub off the span is off config.layers.)
    if getattr(config, 'via_span', None):                # #1842: the span's view
        from via_span import obstacle_board as _span_board
        pcb_data = _span_board(pcb_data, config)
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)

    # Convert capsules to grid units once
    capsules_grid = []
    for (x1, y1, x2, y2, radius_mm) in (exempt_capsules or []):
        ax, ay = coord.to_grid(x1, y1)
        bx, by = coord.to_grid(x2, y2)
        capsules_grid.append((ax, ay, bx, by, radius_mm / config.grid_step))

    def in_exempt_capsule(gx: int, gy: int) -> bool:
        for (ax, ay, bx, by, radius_grid) in capsules_grid:
            abx, aby = bx - ax, by - ay
            apx, apy = gx - ax, gy - ay
            ab_len_sq = abx * abx + aby * aby
            if ab_len_sq == 0:
                t = 0.0
            else:
                t = max(0.0, min(1.0, (apx * abx + apy * aby) / ab_len_sq))
            dx = apx - t * abx
            dy = apy - t * aby
            if dx * dx + dy * dy <= radius_grid * radius_grid:
                return True
        return False

    for net_id in (p_net_id, n_net_id):
        for pad in pcb_data.pads_by_net.get(net_id, []):
            # A foreign pad (one this leg's corridors don't serve) stays fully
            # blocked; only this leg's own terminal pads may be opened.
            skip = (in_exempt_capsule if (exempt_pads is None or id(pad) in exempt_pads)
                    else None)
            _add_pad_obstacle(obstacles, pad, coord, layer_map, config,
                              extra_clearance=extra_clearance,
                              skip_cell=skip)


def _add_segment_obstacle_with_exclusion(obstacles: GridObstacleMap, seg, coord: GridCoord,
                                          layer_idx: int, exclude_cells: Set[Tuple[int, int]],
                                          expansion_mm: float, via_block_mm: float):
    """Add a segment as obstacle (exact capsule keep-out from the true float
    segment), excluding certain grid cells (the stub-endpoint connection cells).
    Track keep-out at `expansion_mm`, via keep-out at `via_block_mm`."""
    for cgx, cgy in segment_blocked_cells_array(seg.start_x, seg.start_y,
                                                seg.end_x, seg.end_y, expansion_mm, coord.grid_step):
        c = (int(cgx), int(cgy))
        if c not in exclude_cells:
            obstacles.add_blocked_cell(c[0], c[1], layer_idx)
    for cgx, cgy in segment_blocked_cells_array(seg.start_x, seg.start_y,
                                                seg.end_x, seg.end_y, via_block_mm, coord.grid_step):
        c = (int(cgx), int(cgy))
        if c not in exclude_cells:
            obstacles.add_blocked_via(c[0], c[1])


@_area_composed
def add_net_pads_as_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                               net_id: int, config: GridRouteConfig,
                               extra_clearance: float = 0.0):
    """Add a net's pads as obstacles to the map."""
    if getattr(config, 'via_span', None):                # #1842: the span's view
        from via_span import obstacle_board as _span_board
        pcb_data = _span_board(pcb_data, config)
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)

    # Cross-class clearance (PR392): price this net's pads at its own KiCad
    # pairwise clearance so a foreign routed net keeps max(classA, classB).
    pads = pcb_data.pads_by_net.get(net_id, [])
    for pad in pads:
        # #1491: by the pad's own type (a scoped rule may bind pads alone)
        _add_pad_obstacle(obstacles, pad, coord, layer_map, config, extra_clearance,
                          clearance_override=config.pad_obstacle_clearance(pad))
    # #1853: and off their holes at a hole_clearance rule, as the base map
    # holds the pads of the nets a step does not route
    stamp_hole_rule_pad_holes(obstacles, pads, config, extra_clearance)
    # #1226: into each per-net via rung too, at that rung's via.
    _stamp_rungs_at_own_via(obstacles, config, lambda s, c: add_net_pads_as_obstacles(
        s, pcb_data, net_id, c, extra_clearance), populated_only=True)


def _via_h2h_cells(via, config: GridRouteConfig, coord: GridCoord):
    """int32 (N,2) cells of the net-INDEPENDENT drill hole-to-hole keepout around
    a via (#441): a future ROUTE via must clear this via's DRILL by the fab
    hole-to-hole floor, IN ADDITION to the copper via-via disc (which is
    copper-only). Float-centre, strict < -- mirrors block_via_cells_near_drills /
    the plane path exactly. Returns None when h2h is off or the via has no drill,
    so add/remove twins short-circuit identically and stay ref-count balanced."""
    h2h = getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0
    if h2h <= 0 or getattr(via, 'drill', 0) <= 0:
        return None
    gx, gy = coord.to_grid(via.x, via.y)
    req = via.drill / 2.0 + config.via_drill / 2.0 + h2h
    de = coord.to_grid_dist_safe(req) + 1  # ceil + 1-cell bbox margin
    off = np.arange(-de, de + 1)
    dxg, dyg = np.meshgrid(off, off, indexing="ij")
    cx = (gx + dxg) * config.grid_step
    cy = (gy + dyg) * config.grid_step
    # tie -> OPEN (GRID_TIE_EPS), like the three other implementations of this
    # same keep-out: block_via_cells_near_drills and obstacle_cache's two. All
    # four must agree cell-for-cell or the incremental via maps desync from a
    # fresh rebuild (that is exactly how test_shared_via_maps failed when only
    # one of them had the epsilon).
    dm = ((cx - via.x) ** 2 + (cy - via.y) ** 2) < (req - GRID_TIE_EPS) ** 2
    if not dm.any():
        return None
    return np.column_stack([(gx + dxg)[dm], (gy + dyg)[dm]]).astype(np.int32)


@_area_composed
def add_net_vias_as_obstacles(obstacles: GridObstacleMap, pcb_data: PCBData,
                               net_id: int, config: GridRouteConfig,
                               extra_clearance: float = 0.0,
                               diagonal_margin: float = 0.0):
    """Add a net's vias as obstacles to the map.

    Args:
        diagonal_margin: Extra margin (in grid units) for track blocking to catch diagonal
                        segments that pass between grid points. Use 0.25 for single-ended routing.
    """
    if getattr(config, 'via_span', None):                # #1842: the span's view
        from via_span import obstacle_board as _span_board
        pcb_data = _span_board(pcb_data, config)
    coord = GridCoord(config.grid_step)
    num_layers = len(config.layers)

    # Cross-class clearance (PR392): price this net's vias at its own KiCad
    # pairwise clearance so a foreign routed net/via keeps max(classA, classB).
    obs_clearance = config.obstacle_clearance(net_id)

    # Add vias - use actual via size and max track width (vias span all layers).
    # obstacle_clearance carries this net's own netclass clearance (#326 B5) plus
    # PR392's routing-side cross-class floor.
    for via in pcb_data.vias:
        if via.net_id != net_id:
            continue
        via_size = via.size if hasattr(via, 'size') and via.size > 0 else config.via_size
        via_track_expansion_grid = _via_track_expansion_per_layer(via_size, config, coord, obs_clearance, extra_clearance,
                                                                  net_id=net_id, via=via)
        # #498: via barrels meet on every stack layer -> stack max.
        via_via_mm = via_size / 2 + config.via_size / 2 + config.stack_clearance(obs_clearance, net_id)
        via_via_mm += config.via_hole_extra(config.stack_clearance(obs_clearance, net_id), via)
        # True via-via clearance radius in cells as a FLOAT (no floor): the disc
        # threshold is radius**2, so this blocks exactly the cells within the real
        # clearance. Flooring (to_grid_dist) lost up to ~1 cell and let two vias sit
        # a diagonal cell-offset too close (e.g. (3,2) cells = 0.36mm when 0.39mm is
        # required) -- a real cross-net via-via DRC violation the router never saw.
        via_via_expansion_grid = max(1.0, via_via_mm * coord.inv_step)
        _add_via_obstacle(obstacles, via, coord, num_layers, via_track_expansion_grid, via_via_expansion_grid, diagonal_margin, routing_layers=config.layers)
        # #441: net-independent drill hole-to-hole disc (add-only: every caller of
        # this fn stamps a fresh/clone map that is discarded, never rip-removed).
        _h2h = _via_h2h_cells(via, config, coord)
        if _h2h is not None:
            obstacles.add_blocked_vias_batch(_h2h)
    # #1226: into each per-net via rung too, at that rung's via and drill.
    _stamp_rungs_at_own_via(obstacles, config, lambda s, c: add_net_vias_as_obstacles(
        s, pcb_data, net_id, c, extra_clearance, diagonal_margin), populated_only=True)


def _ledger_bracket(obstacles):
    """(cells, vias) counts if the #309 obstacle ledger is armed for this map,
    else None. Zero cost when KICAD_OBSTACLE_LEDGER is off."""
    import obstacle_cache as _oc
    L = _oc._LEDGER
    if L is None or L.get("wid") != id(obstacles):
        return None
    st = obstacles.get_stats()
    return st[0], st[1]


def _ledger_close(obstacles, pre, tag: str):
    if isinstance(obstacles, _RungViaSink):
        return   # a #1226 rung re-run, not a map: nothing to account or watch
    import obstacle_cache as _oc
    # The cell watch is armed by its own env var and must see RAW ops too --
    # they are the other half of a cell's history -- so it runs before the
    # ledger's own early return.
    if _oc._CELL_WATCH != []:
        _oc.ledger_cell_watch(obstacles, f"raw {tag} @ "
                              + _oc._ledger_site(depth=3, frames=2))
    if pre is None:
        return
    st = obstacles.get_stats()
    site = _oc._ledger_site(depth=3, frames=2)
    _oc.ledger_raw_delta(obstacles, f"{tag} @ {site}", st[0] - pre[0], st[1] - pre[1])


def _per_net_rungs(obstacles) -> range:
    """#530: the PER-NET via-legality rungs the working map carries (empty on
    a single-rung map or a 0.21.x binary). Rung 0 is the run's via; when the
    #568 small map is armed it holds rung 1 (obstacle_cache.via_rungs keeps
    that slot for it) and its own mirror stamps it, so per-net rungs start at
    2 -- otherwise at 1. FOREIGN copper must not be copied this way: a
    per-net via is usually larger than the run via, so run-size cells leave
    it short of the copper (#1226) -- raw copper adds use
    _stamp_rungs_at_own_via instead.

    Armed is not the same as HAVING a small slot: with no fab via smaller
    than the run's (the run's is the ladder bottom, or --escalation off), a
    per-net rung sits in slot 1 and this range misses it. Where the layout
    matters, read it with _per_net_rung_geometry, as
    prepare_obstacles_inplace does."""
    try:
        n = int(obstacles.rung_count())
    except Exception:                                          # noqa: BLE001
        return range(0)
    return range(2 if _rung_small_armed() else 1, n)


def _mirror_rungs_add(obstacles, cells) -> None:
    rs = _per_net_rungs(obstacles)
    if len(rs) and len(cells):
        arr = np.asarray(cells, dtype=np.int32)
        for r in rs:
            obstacles.add_blocked_vias_rung_batch(r, arr)


def _mirror_rungs_remove(obstacles, cells) -> None:
    rs = _per_net_rungs(obstacles)
    if len(rs) and len(cells):
        arr = np.asarray(cells, dtype=np.int32)
        for r in rs:
            obstacles.remove_blocked_vias_rung_batch(r, arr)


class _RungViaSink:
    """#1226: the map a raw stamp is RE-RUN against to learn its via-block
    rows at another via geometry. Records every via-block row the stamp adds
    and drops every track-cell row (a track keep-out does not depend on the
    via size). Reports a single-rung map, so the re-run mirrors nothing of
    its own. A method not listed here raises, so a stamp that grows a new map
    call fails loudly instead of being silently left out of the rungs."""
    __slots__ = ('rows',)

    def __init__(self):
        self.rows = []

    def add_blocked_via(self, gx, gy):
        self.rows.append(np.array([[gx, gy]], dtype=np.int32))

    def add_blocked_vias_batch(self, vias):
        a = np.asarray(vias, dtype=np.int32).reshape(-1, 2)
        if len(a):
            self.rows.append(a.copy())

    def add_blocked_via_spans_batch(self, spans):
        from obstacle_cache import expand_via_spans
        a = np.asarray(spans, dtype=np.int32).reshape(-1, 3)
        if len(a):
            self.rows.append(np.asarray(expand_via_spans(a), dtype=np.int32).reshape(-1, 2))

    def add_blocked_cell(self, gx, gy, layer):
        pass

    def add_blocked_cells_batch(self, cells):
        pass

    def add_blocked_cell_spans_batch(self, spans):
        pass

    def add_blocked_vias_small_batch(self, vias):
        pass

    def rung_count(self):
        return 1

    def cells(self) -> np.ndarray:
        if not self.rows:
            return np.empty((0, 2), dtype=np.int32)
        return np.ascontiguousarray(
            self.rows[0] if len(self.rows) == 1 else np.concatenate(self.rows))


def _per_net_rung_geometry(obstacles, config) -> List[Tuple[int, float, float]]:
    """#1226: ``[(rung, via_size, via_drill)]`` for every per-net via rung
    (#530) the map carries, at the geometry a search at that rung places.

    A rung r >= 1 is read on its own (``is_via_blocked_rung`` never consults
    rung 0's dynamic map), so raw copper must be stamped into it at that
    rung's via, not the run's: a per-net via is usually LARGER than the run
    via, and run-size cells leave it (rung - run)/2 short of every edge.

    The layout comes from ``obstacle_cache.via_rungs``: the #568 small rung
    (armed by default) takes slot 1 when the board HAS a smaller fab via, and
    the per-net geometries follow, largest first. The raw adds see only
    (map, config) -- not the board the small pair is read from -- so the
    layout is recovered from the map's rung count:
      * n == len(per-net)     : no small slot, rungs 1..n are per-net;
      * n == len(per-net) + 1 : small slot at 1, per-net rungs 2..n.
    The first reading is ambiguous only when a per-net via is SMALLER than
    the run via, since that one may BE the small pair (via_rungs then merges
    it into slot 1). There, and on any count that fits neither reading, each
    rung is stamped at the largest geometry it could hold: every via keep-out
    grows with the via and its drill, so that is a superset -- it can
    over-block a rung, never under-block one. Rung 1 of the second reading
    is the small rung's own and is left to its own mirror."""
    try:
        n = int(obstacles.rung_count()) - 1
    except Exception:                                          # noqa: BLE001
        return []
    if n <= 0:
        return []
    run = (config.via_size, config.via_drill)
    # via_rungs sorts every net_via_sizes entry; the raw adds ask once per net
    # per stamp, so keep the answer on the config, keyed by what it reads.
    _nvs = getattr(config, 'net_via_sizes', None) or {}
    _key = (run, id(_nvs), len(_nvs))
    _memo = config.__dict__.get('_rung_layout_memo')
    if _memo is not None and _memo[0] == _key:
        per = _memo[1]
    else:
        from obstacle_cache import via_rungs
        per = via_rungs(config, None)
        config.__dict__['_rung_layout_memo'] = (_key, per)
    if n == len(per) + 1:
        return [(r, per[r - 2][0], per[r - 2][1]) for r in range(2, n + 1)]
    if n == len(per):
        cands = {r: [per[r - 1]] for r in range(1, n + 1)}
        for k, p in enumerate(per):
            if p[0] < run[0] - 1e-9:   # may be the #568 small pair, merged to slot 1
                rest = per[:k] + per[k + 1:]
                cands[1].append(p)
                for r in range(2, n + 1):
                    cands[r].append(rest[r - 2])
        return [(r, max(g[0] for g in cs), max(g[1] for g in cs))
                for r, cs in sorted(cands.items())]
    pool = per + [run]
    d, h = max(g[0] for g in pool), max(g[1] for g in pool)
    return [(r, d, h) for r in range(1, n + 1)]


def _stamp_rungs_at_own_via(obstacles, config, stamp, remove: bool = False,
                            populated_only: bool = False) -> None:
    """#1226: re-run ``stamp(sink, rung_config)`` once per per-net rung at that
    rung's own via geometry (see _per_net_rung_geometry) and add -- or, for a
    remove twin, remove -- the via-block rows it records to rung r. The same
    computation as precompute_net_obstacles' rung passes and
    build_base_obstacle_map's rung sub-builds, so raw copper reaches every
    rung exactly as cached copper does.

    A remove twin passes the ADD stamp, so both sides derive a rung's rows
    from one function at one geometry and stay ref-count balanced; such
    twins stamp every rung of the layout, a set that cannot change between
    the add and the remove.

    ``populated_only`` is for add-only stamps on a per-route CLONE (the
    per-net adds behind build_single_ended_obstacles): they reach only rungs
    that already hold copper (populated_via_rungs, the #1070 rule), and with
    it the #568 small rung, at the run's own via -- a superset for the
    smaller fab via, as the list twins' small mirror stamps it. An
    unpopulated rung falls back to rung 0 and already sees this copper there;
    populating it with this copper ALONE would hide the base's (the small
    rung of an unfrozen map holds no base copper at all)."""
    geos = _per_net_rung_geometry(obstacles, config)
    small = None
    if populated_only:
        pop = set(populated_via_rungs(obstacles))
        geos = [g for g in geos if g[0] in pop]
        if (1 in pop and _rung_small_armed() and not any(g[0] == 1 for g in geos)
                and not isinstance(obstacles, _RungViaSink)):
            small = (config.via_size, config.via_drill)
    if not geos and small is None:
        return
    from dataclasses import replace as _dc_replace
    rows_at = {}

    def _rows(d, h):
        if (d, h) not in rows_at:
            sink = _RungViaSink()
            stamp(sink, config if (d, h) == (config.via_size, config.via_drill)
                  else _dc_replace(config, via_size=d, via_drill=h))
            rows_at[(d, h)] = sink.cells()
        return rows_at[(d, h)]

    for r, d, h in geos:
        cells = _rows(d, h)
        if len(cells):
            if remove:
                obstacles.remove_blocked_vias_rung_batch(r, cells)
            else:
                obstacles.add_blocked_vias_rung_batch(r, cells)
    if small is not None:
        cells = _rows(*small)
        if len(cells):
            obstacles.add_blocked_vias_small_batch(cells)


def _rung_small_armed():
    """#568 rust mode (KICAD_VIA_RUNG=2): the working map carries a second
    via-legality map at the small fab rung. Raw (non-cache) copper adds must
    not be invisible to it -- a rung-1 search would treat their surroundings
    as small-legal. Raw adds mirror their FULL-size via cells into the small
    map (conservative over-blocking near raw copper; never wrong), and the
    remove twins mirror the same cells so refcounts balance per rung.

    Delegates to obstacle_cache.rung_small_armed() so the raw mirrors honor
    the SAME interlock the cache path does: arming on the env var alone let a
    run with an unfrozen base (the vis branch, which marks itself unsafe)
    stamp a small map containing ONLY raw copper, so rung-1 searches saw
    neither the base nor the caches -- under-blocking, the exact failure the
    interlock exists to prevent."""
    from obstacle_cache import rung_small_armed
    return rung_small_armed()


def _via_raw_block_cells(via, config, coord, num_layers, extra_clearance,
                         diagonal_margin):
    """The (gx, gy) via-block cells add_vias_list_as_obstacles stamps for one
    via (via-via disc + #441 h2h disc), rebuilt exactly like the remove twin.
    Used only for the #568 small-map mirror."""
    gx, gy = coord.to_grid(via.x, via.y)
    via_size = via.size if hasattr(via, 'size') and via.size > 0 else config.via_size
    via_clearance = config.obstacle_clearance(getattr(via, 'net_id', 0))
    via_via_mm = (via_size / 2 + config.via_size / 2
                  + config.stack_clearance(via_clearance, getattr(via, 'net_id', 0)))
    via_via_mm += config.via_hole_extra(
        config.stack_clearance(via_clearance, getattr(via, 'net_id', 0)), via)
    via_via_expansion_grid = max(1.0, via_via_mm * coord.inv_step)
    off_cells = math.hypot(via.x - gx * coord.grid_step,
                           via.y - gy * coord.grid_step) / coord.grid_step
    out = []
    via_radius = via_via_expansion_grid + off_cells
    vr_range = int(math.ceil(via_radius))
    vr_sq = via_radius * via_radius
    for ex in range(-vr_range, vr_range + 1):
        for ey in range(-vr_range, vr_range + 1):
            if ex * ex + ey * ey <= vr_sq:
                out.append((gx + ex, gy + ey))
    _h2h = _via_h2h_cells(via, config, coord)
    if _h2h is not None:
        out.extend((int(a), int(b)) for a, b in _h2h)
    return out


@_area_composed
def add_vias_list_as_obstacles(obstacles: GridObstacleMap, vias: list,
                                config: GridRouteConfig,
                                extra_clearance: float = 0.0,
                                diagonal_margin: float = 0.0):
    """Add a list of Via objects as obstacles to the map.

    This is useful for adding vias from a route result before it's committed to pcb_data.

    Args:
        obstacles: The obstacle map to add to
        vias: List of Via objects to add as obstacles
        config: Routing configuration
        extra_clearance: Additional clearance to add (for diff pairs)
        diagonal_margin: Extra margin (in grid units) for track blocking
    """
    coord = GridCoord(config.grid_step)
    num_layers = len(config.layers)
    _pre = _ledger_bracket(obstacles)

    # Add vias - use actual via size and max track width (vias span all layers).
    # Cross-class clearance (PR392): price each via at ITS OWN net's KiCad pairwise
    # clearance (max(routing-side floor, that via net's class)); the REMOVE twin
    # derives the same per-via value from via.net_id so the ref-counts stay in sync.
    for via in vias:
        via_size = via.size if hasattr(via, 'size') and via.size > 0 else config.via_size
        via_clearance = config.obstacle_clearance(getattr(via, 'net_id', 0))
        via_track_expansion_grid = _via_track_expansion_per_layer(
            via_size, config, coord, via_clearance, extra_clearance,
            net_id=getattr(via, 'net_id', 0), via=via)
        via_via_mm = (via_size / 2 + config.via_size / 2
                      + config.stack_clearance(via_clearance,
                                               getattr(via, 'net_id', 0)))  # #498 stack max
        via_via_mm += config.via_hole_extra(
            config.stack_clearance(via_clearance, getattr(via, 'net_id', 0)), via)
        # True via-via clearance radius in cells as a FLOAT (no floor): the disc
        # threshold is radius**2, so this blocks exactly the cells within the real
        # clearance. Flooring (to_grid_dist) lost up to ~1 cell and let two vias sit
        # a diagonal cell-offset too close (e.g. (3,2) cells = 0.36mm when 0.39mm is
        # required) -- a real cross-net via-via DRC violation the router never saw.
        via_via_expansion_grid = max(1.0, via_via_mm * coord.inv_step)
        _add_via_obstacle(obstacles, via, coord, num_layers, via_track_expansion_grid, via_via_expansion_grid, diagonal_margin, routing_layers=config.layers)
        # #441: net-independent drill hole-to-hole disc, MIRRORED in
        # remove_vias_list_from_obstacles so rip-up stays ref-count balanced.
        _h2h = _via_h2h_cells(via, config, coord)
        if _h2h is not None:
            obstacles.add_blocked_vias_batch(_h2h)
    # #568 small-map mirror (see _rung_small_armed): full-size cells, a
    # superset for the smaller fab via.
    if vias and _rung_small_armed() and not isinstance(obstacles, _RungViaSink):
        _small = []
        for via in vias:
            _small.extend(_via_raw_block_cells(via, config, coord, num_layers,
                                               extra_clearance, diagonal_margin))
        if _small:
            obstacles.add_blocked_vias_small_batch(np.array(_small, dtype=np.int32))
    # #530 per-net rungs, at each rung's OWN via and drill (#1226): run-size
    # cells left a larger per-net via (rung - run)/2 inside this copper.
    if vias:
        _stamp_rungs_at_own_via(obstacles, config, lambda s, c: add_vias_list_as_obstacles(
            s, vias, c, extra_clearance, diagonal_margin))
    _ledger_close(obstacles, _pre, "add_vias_list")


@_area_composed
def add_segments_list_as_obstacles(obstacles: GridObstacleMap, segments: list,
                                    config: GridRouteConfig,
                                    extra_clearance: float = 0.0):
    """Add a list of Segment objects as obstacles to the map.

    This is useful for adding segments from a route result before it's committed to pcb_data.

    Args:
        obstacles: The obstacle map to add to
        segments: List of Segment objects to add as obstacles
        config: Routing configuration
        extra_clearance: Additional clearance to add (for diff pairs)
    """
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)
    _pre = _ledger_bracket(obstacles)

    # Add segments - use actual segment width and layer-specific routing track width.
    # Cross-class clearance (PR392): price each segment at ITS OWN net's KiCad
    # pairwise clearance; the REMOVE twin recomputes the same value from seg.net_id.
    # FFI batching (2026-08-14): accumulate the memoized capsule arrays and
    # stamp once per layer after the loop (byte-identical: same rows, same
    # order, commuting inserts). The remove twin below was already batched.
    _via_only = isinstance(obstacles, _RungViaSink)   # #1226 rung re-run: vias only
    _cells_by_layer: Dict[int, list] = {}
    _via_arrs: list = []
    _small_arrs: list = []
    for seg in segments:
        layer_idx = layer_map.get(seg.layer)
        if layer_idx is not None:
            # Routing-side reserve width for the future track (#156)
            reserve_width = config.route_reserve_width(seg.layer)
            seg_width = seg.width if hasattr(seg, 'width') and seg.width > 0 else config.get_track_width(seg.layer)
            seg_clearance = config.layer_clearance(  # #498: layer rule replaces
            seg.layer, config.obstacle_clearance(getattr(seg, 'net_id', 0)),
            getattr(seg, 'net_id', 0))
            # The track rule raises the seg-vs-seg capsule; identical line in
            # the REMOVE twin below (ref-count symmetry).
            trk_clearance = config.track_obstacle_clearance(
                getattr(seg, 'net_id', 0), seg_clearance)
            expansion_mm = (reserve_width / 2 + seg_width / 2 + trk_clearance
                            + extra_on_layer(extra_clearance, seg.layer))
            via_block_mm = (config.via_size / 2 + seg_width / 2 + seg_clearance
                        + config.via_hole_extra(seg_clearance))
            if not _via_only:
                _c = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                                 seg.end_x, seg.end_y,
                                                 expansion_mm, coord.grid_step)
                if len(_c):
                    _cells_by_layer.setdefault(layer_idx, []).append(_c)
            _v = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                             seg.end_x, seg.end_y,
                                             via_block_mm, coord.grid_step)
            if len(_v):
                _via_arrs.append(_v)
            # #568 small-map mirror (see _rung_small_armed): same via capsule.
            if len(_v) and _rung_small_armed():
                _small_arrs.append(_v)
    for _li, _arrs in sorted(_cells_by_layer.items()):
        _call = np.concatenate(_arrs) if len(_arrs) > 1 else _arrs[0]
        _rows = np.empty((len(_call), 3), dtype=np.int32)
        _rows[:, :2] = _call
        _rows[:, 2] = _li
        obstacles.add_blocked_cells_batch(np.ascontiguousarray(_rows))
    if _via_arrs:
        _vall = np.concatenate(_via_arrs) if len(_via_arrs) > 1 else _via_arrs[0]
        obstacles.add_blocked_vias_batch(np.ascontiguousarray(_vall.astype(np.int32)))
    if _small_arrs:
        _sall = (np.concatenate(_small_arrs) if len(_small_arrs) > 1
                 else _small_arrs[0])
        obstacles.add_blocked_vias_small_batch(np.asarray(_sall, dtype=np.int32))
    # #530 per-net rungs, at each rung's OWN via (#1226; see add_vias_list).
    if segments:
        _stamp_rungs_at_own_via(obstacles, config, lambda s, c: add_segments_list_as_obstacles(
            s, segments, c, extra_clearance))
    _ledger_close(obstacles, _pre, "add_segments_list")


@_area_composed
def remove_segments_list_from_obstacles(obstacles: GridObstacleMap, segments: list,
                                         config: GridRouteConfig,
                                         extra_clearance: float = 0.0):
    """Remove a list of Segment objects from the obstacle map.

    This reverses the effect of add_segments_list_as_obstacles. It collects all cells
    that would be blocked and removes them using batch operations.

    Args:
        obstacles: The obstacle map to remove from
        segments: List of Segment objects to remove as obstacles
        config: Routing configuration
        extra_clearance: Additional clearance that was used when adding (for diff pairs)
    """
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)
    _pre = _ledger_bracket(obstacles)

    # Collect all cells and vias to remove
    cells_to_remove = []  # (gx, gy, layer_idx) tuples
    vias_to_remove = []   # (gx, gy) tuples

    # Remove segments - use actual segment width and layer-specific track width (same as add function)
    for seg in segments:
        layer_idx = layer_map.get(seg.layer)
        if layer_idx is None:
            continue

        # Must match the ADD shape exactly (same capsule from the true float
        # segment, same per-net cross-class clearance, same #156 reserve width)
        # or the Rust ref-counts desync on rip-up.
        reserve_width = config.route_reserve_width(seg.layer)
        seg_width = seg.width if hasattr(seg, 'width') and seg.width > 0 else config.get_track_width(seg.layer)
        seg_clearance = config.layer_clearance(  # #498: layer rule replaces
            seg.layer, config.obstacle_clearance(getattr(seg, 'net_id', 0)),
            getattr(seg, 'net_id', 0))
        # Identical track-rule raise to the ADD twin, or ref-counts desync.
        trk_clearance = config.track_obstacle_clearance(
            getattr(seg, 'net_id', 0), seg_clearance)
        expansion_mm = (reserve_width / 2 + seg_width / 2 + trk_clearance
                        + extra_on_layer(extra_clearance, seg.layer))
        via_block_mm = (config.via_size / 2 + seg_width / 2 + seg_clearance
                        + config.via_hole_extra(seg_clearance))

        # Sweep item 2 (#625 follow-up): the arrays already exist -- stack a
        # layer column instead of per-row int() tuple appends (this runs on
        # EVERY rip/restore; the batch rows are the identical multiset).
        cell_arr = segment_blocked_cells_array(
            seg.start_x, seg.start_y, seg.end_x, seg.end_y, expansion_mm, coord.grid_step)
        if len(cell_arr):
            cells_to_remove.append(np.column_stack(
                [cell_arr.astype(np.int32),
                 np.full(len(cell_arr), layer_idx, dtype=np.int32)]))
        via_arr = segment_blocked_cells_array(
            seg.start_x, seg.start_y, seg.end_x, seg.end_y, via_block_mm, coord.grid_step)
        if len(via_arr):
            vias_to_remove.append(via_arr.astype(np.int32))

    # Batch remove cells and vias
    if cells_to_remove:
        obstacles.remove_blocked_cells_batch(np.concatenate(cells_to_remove))
    if vias_to_remove:
        vias_array = np.concatenate(vias_to_remove)
        obstacles.remove_blocked_vias_batch(vias_array)
        if _rung_small_armed():  # #568: mirror of the add-side small stamp
            obstacles.remove_blocked_vias_small_batch(vias_array)
    # #530 per-net rungs: the rows the ADD twin stamped at each rung's own via
    # (#1226), derived from the add itself so both sides agree by construction.
    if segments:
        _stamp_rungs_at_own_via(obstacles, config, lambda s, c: add_segments_list_as_obstacles(
            s, segments, c, extra_clearance), remove=True)
    _ledger_close(obstacles, _pre, "remove_segments_list")


@_area_composed
def remove_vias_list_from_obstacles(obstacles: GridObstacleMap, vias: list,
                                     config: GridRouteConfig,
                                     extra_clearance: float = 0.0,
                                     diagonal_margin: float = 0.0):
    """Remove a list of Via objects from the obstacle map.

    This reverses the effect of add_vias_list_as_obstacles. It collects all cells
    that would be blocked and removes them using batch operations.

    Args:
        obstacles: The obstacle map to remove from
        vias: List of Via objects to remove as obstacles
        config: Routing configuration
        extra_clearance: Additional clearance that was used when adding (for diff pairs)
        diagonal_margin: Extra margin that was used when adding
    """
    coord = GridCoord(config.grid_step)
    num_layers = len(config.layers)
    _pre = _ledger_bracket(obstacles)

    # Collect all cells and vias to remove
    cells_to_remove = []  # (gx, gy, layer_idx) tuples
    vias_to_remove = []   # (gx, gy) tuples

    for via in vias:
        gx, gy = coord.to_grid(via.x, via.y)
        via_size = via.size if hasattr(via, 'size') and via.size > 0 else config.via_size

        # Mirror add_vias_list_as_obstacles EXACTLY: same per-via cross-class
        # clearance from via.net_id, or rip-up over/under-decrements the ref-counts.
        via_clearance = config.obstacle_clearance(getattr(via, 'net_id', 0))
        via_track_expansion_grid = _via_track_expansion_per_layer(
            via_size, config, coord, via_clearance, extra_clearance,
            net_id=getattr(via, 'net_id', 0), via=via)
        via_via_mm = (via_size / 2 + config.via_size / 2
                      + config.stack_clearance(via_clearance,
                                               getattr(via, 'net_id', 0)))  # #498 stack max
        via_via_mm += config.via_hole_extra(
            config.stack_clearance(via_clearance, getattr(via, 'net_id', 0)), via)
        # True via-via clearance radius in cells as a FLOAT (no floor): the disc
        # threshold is radius**2, so this blocks exactly the cells within the real
        # clearance. Flooring (to_grid_dist) lost up to ~1 cell and let two vias sit
        # a diagonal cell-offset too close (e.g. (3,2) cells = 0.36mm when 0.39mm is
        # required) -- a real cross-net via-via DRC violation the router never saw.
        via_via_expansion_grid = max(1.0, via_via_mm * coord.inv_step)

        # Mirror _add_via_obstacle EXACTLY (incl. the sub-grid offset and float
        # radius) so rip-up removes precisely the cells the add placed -- otherwise
        # blocked cells leak across rip/reroute cycles and corrupt the map.
        off_cells = math.hypot(via.x - gx * coord.grid_step,
                               via.y - gy * coord.grid_step) / coord.grid_step

        # Track blocking - PER LAYER (mirror _add_via_obstacle's per-layer list).
        # Sweep item 2 (#625 follow-up): disc enumeration via a mask over the
        # integer offset grid. The threshold stays the scalar's `radius ** 2`
        # (libm pow -- radius*radius rounds 1 ULP apart on rare values and
        # would flip borderline cells); integer ex*ex+ey*ey against that
        # scalar is an exact comparison, so the cell multiset is identical.
        for layer_idx in via_span_layer_indices(via, config.layers, num_layers):
            radius = via_track_expansion_grid[layer_idx] + diagonal_margin + off_cells
            effective_track_block_sq = radius ** 2
            track_block_range = int(math.ceil(radius))
            ax = np.arange(-track_block_range, track_block_range + 1, dtype=np.int32)
            EX, EY = np.meshgrid(ax, ax, indexing='ij')
            m = EX * EX + EY * EY <= effective_track_block_sq
            if m.any():
                cells_to_remove.append(np.column_stack(
                    [EX[m] + gx, EY[m] + gy,
                     np.full(int(m.sum()), layer_idx, dtype=np.int32)]))

        # Via blocking cells
        via_radius = via_via_expansion_grid + off_cells
        vr_range = int(math.ceil(via_radius))
        vr_sq = via_radius * via_radius
        ax = np.arange(-vr_range, vr_range + 1, dtype=np.int32)
        EX, EY = np.meshgrid(ax, ax, indexing='ij')
        m = EX * EX + EY * EY <= vr_sq
        if m.any():
            vias_to_remove.append(np.column_stack([EX[m] + gx, EY[m] + gy]))

        # #441: mirror the drill hole-to-hole disc add_vias_list_as_obstacles
        # stamped (same _via_h2h_cells), so rip-up removes exactly what it added.
        _h2h = _via_h2h_cells(via, config, coord)
        if _h2h is not None and len(_h2h):
            vias_to_remove.append(np.asarray(_h2h, dtype=np.int64))

    # Batch remove cells and vias
    if cells_to_remove:
        cells_array = np.concatenate(cells_to_remove).astype(np.int32)
        obstacles.remove_blocked_cells_batch(cells_array)
    if vias_to_remove:
        vias_array = np.concatenate(vias_to_remove).astype(np.int32)
        obstacles.remove_blocked_vias_batch(vias_array)
        if _rung_small_armed():  # #568: mirror of the add-side small stamp
            obstacles.remove_blocked_vias_small_batch(vias_array)
    # #530 per-net rungs: the add twin's rows at each rung's own via (#1226).
    if vias:
        _stamp_rungs_at_own_via(obstacles, config, lambda s, c: add_vias_list_as_obstacles(
            s, vias, c, extra_clearance, diagonal_margin), remove=True)
    _ledger_close(obstacles, _pre, "remove_vias_list")


def _aperture_keepout_cells(ap, coord: "GridCoord", margin: float) -> "np.ndarray":
    """(N, 2) grid cells whose centre lies within `margin` mm of a paste
    opening (#962). The shape decides the rasteriser:
    - a pad opening uses the pad rasteriser the #581 pad branch uses, over
      the inflated pad;
    - a closed graphic uses `_rasterize_polygon_box`: its area when filled,
      plus a band of half the stroke;
    - a circle is exact;
    - an open stroke is rasterised by its segment distance.
    """
    from routing_utils import pad_blocked_cells_array
    step = coord.grid_step
    sp = ap.shape_pad
    if sp is not None:
        gx, gy = coord.to_grid(sp.global_x, sp.global_y)
        hw, hh = sp.size_x / 2, sp.size_y / 2
        if sp.shape in ('circle', 'oval'):
            cr = min(hw, hh)
        elif sp.shape == 'roundrect':
            cr = getattr(sp, 'roundrect_rratio', 0.25) * min(sp.size_x, sp.size_y)
        else:
            cr = 0
        return pad_blocked_cells_array(
            gx, gy, hw, hh, margin, step, cr,
            off_x=sp.global_x - gx * step, off_y=sp.global_y - gy * step,
            rotation_deg=getattr(sp, 'rect_rotation', 0.0) or 0.0)
    reach = margin + ap.width / 2.0
    if ap.circle is not None:
        cx, cy, r = ap.circle
        gx0, gy0 = coord.to_grid(cx - r - reach, cy - r - reach)
        gx1, gy1 = coord.to_grid(cx + r + reach, cy + r + reach)
        gxs, gys = np.meshgrid(np.arange(gx0, gx1 + 1, dtype=np.int32),
                               np.arange(gy0, gy1 + 1, dtype=np.int32))
        d = np.hypot(gxs * step - cx, gys * step - cy)
        edge = np.maximum(d - r, 0.0) if ap.filled else np.abs(d - r)
        m = edge < reach
        return np.stack([gxs[m], gys[m]], axis=1).astype(np.int32)
    chunks = []
    for ring in ap.rings:
        if ap.closed and len(ring) >= 3:
            gx_lo, gy_lo, nx, ny, inside, edge_dist = _rasterize_polygon_box(
                ring, coord, reach)
            if inside is None:
                continue
            mask = edge_dist < reach
            if ap.filled:
                mask = mask | inside
            cx_, cy_ = _box_masked_cells(gx_lo, gy_lo, nx, mask)
            if len(cx_):
                chunks.append(np.stack([cx_, cy_], axis=1))
        else:
            pts = np.asarray(ring, dtype=np.float64)
            xs, ys = pts[:, 0], pts[:, 1]
            gx0, gy0 = coord.to_grid(xs.min() - reach, ys.min() - reach)
            gx1, gy1 = coord.to_grid(xs.max() + reach, ys.max() + reach)
            gxs, gys = np.meshgrid(np.arange(gx0, gx1 + 1, dtype=np.int32),
                                   np.arange(gy0, gy1 + 1, dtype=np.int32))
            px, py = gxs * step, gys * step
            best = np.full(px.shape, np.inf)
            for (x1, y1), (x2, y2) in zip(ring, ring[1:]):
                dx, dy = x2 - x1, y2 - y1
                L2 = dx * dx + dy * dy
                t = np.clip(((px - x1) * dx + (py - y1) * dy) / L2, 0, 1) if L2 > 0 else 0.0
                best = np.minimum(best, np.hypot(px - (x1 + t * dx), py - (y1 + t * dy)))
            m = best < reach
            if m.any():
                chunks.append(np.stack([gxs[m], gys[m]], axis=1))
    if not chunks:
        return np.empty((0, 2), dtype=np.int32)
    return np.concatenate(chunks).astype(np.int32)


def paste_keepout_apertures(pcb_data: PCBData, net_id: int):
    """The paste openings a net-`net_id` via must keep out of under
    `--same-net-pad-clearance` (#962).

    These are `paste_apertures.apertures_for_net` minus pad openings the pad
    keep-out already covers: a copper pad whose margin is <= 0 on both axes
    (its opening lies inside the pad), and a through-hole pad (exempt from
    #581, like its copper). What remains is the part the pad rectangle cannot
    see: graphic openings (esp_prog U2's tab), paste-only windowpanes, and a
    pad opening LARGER than its pad.
    """
    try:
        from paste_apertures import apertures_for_net
    except ImportError:
        return []
    out = []
    for ap in apertures_for_net(pcb_data, net_id):
        if ap.source == 'pad':
            sp = ap.shape_pad
            if getattr(sp, 'drill', 0):
                continue
            if max(ap.margin) <= 0:
                continue
        out.append(ap)
    return out


def paste_aperture_keepout_cells(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                                 same_net_pad_clearance: float,
                                 apertures=None) -> "np.ndarray":
    """(N, 2) via-block cells over the paste openings a net's vias must keep
    out of, at via/2 + `same_net_pad_clearance` + grid/2 from the opening's edge.
    That is the same margin the #581 pad branch uses, so an opening and its
    pad are kept clear alike. `apertures` restricts the answer (the #907 seal
    diagnosis), and defaults to `paste_keepout_apertures`."""
    if same_net_pad_clearance is None or same_net_pad_clearance < 0:
        return np.empty((0, 2), dtype=np.int32)
    coord = GridCoord(config.grid_step)
    margin = config.via_size / 2 + same_net_pad_clearance + config.grid_step / 2
    aps = paste_keepout_apertures(pcb_data, net_id) if apertures is None else apertures
    chunks = [c for c in (_aperture_keepout_cells(ap, coord, margin) for ap in aps) if len(c)]
    if not chunks:
        return np.empty((0, 2), dtype=np.int32)
    return np.concatenate(chunks)


def same_net_pad_via_keepout_cells(pcb_data: PCBData, net_id: int,
                                   config: GridRouteConfig,
                                   pads=None, apertures=None) -> "np.ndarray":
    """#581: (N, 2) via-block cells over the net's own SMD pads when an active
    (> 0) same_net_pad_clearance is on the config; empty otherwise.

    Blocks VIA placement only (never tracks) at pad-edge + via/2 + clearance,
    mirroring plane_obstacle_builder._add_pad_via_obstacle's geometry.
    Through-hole pads are exempt (their barrel is the layer transition, and
    the #581 concern is SMD reflow).

    `pads` restricts the answer to those pads (#907): the seal diagnosis needs
    to know which cells around ONE pad this flag is responsible for, without
    rebuilding or mutating the map. Defaults to every pad of the net, which is
    what the stampers ask for.

    #962: the net's solder-paste OPENINGS are kept clear too (see
    `paste_keepout_apertures`). The pad rectangle is not where solder goes:
    esp_prog U2's pad 2 is F.Cu-only inside a 4.5 x 1.6 mm F.Paste opening, and
    a via 0.55 mm off the pad still sat in the paste. `apertures` restricts
    that half the way `pads` restricts this one. With neither given, both
    halves are included; with only one given, only that half is."""
    snpc = getattr(config, 'same_net_pad_clearance', -1.0)
    if snpc is None or snpc <= 0:
        return np.empty((0, 2), dtype=np.int32)
    from routing_utils import pad_blocked_cells_array
    coord = GridCoord(config.grid_step)
    margin = config.via_size / 2 + snpc + config.grid_step / 2
    chunks = []
    if pads is None and apertures is not None:
        pads = []
    if apertures is None and pads is None:
        _ap_cells = paste_aperture_keepout_cells(pcb_data, net_id, config, snpc)
    elif apertures:
        _ap_cells = paste_aperture_keepout_cells(pcb_data, net_id, config, snpc,
                                                 apertures=apertures)
    else:
        _ap_cells = np.empty((0, 2), dtype=np.int32)
    if len(_ap_cells):
        chunks.append(_ap_cells)
    for pad in (pcb_data.pads_by_net.get(net_id, []) if pads is None else pads):
        if getattr(pad, 'drill', 0):
            continue
        gx, gy = coord.to_grid(pad.global_x, pad.global_y)
        hw, hh = pad.size_x / 2, pad.size_y / 2
        if pad.shape in ('circle', 'oval'):
            cr = min(hw, hh)
        elif pad.shape == 'roundrect':
            cr = getattr(pad, 'roundrect_rratio', 0.25) * min(pad.size_x,
                                                              pad.size_y)
        else:
            cr = 0
        cells = pad_blocked_cells_array(
            gx, gy, hw, hh, margin, config.grid_step, cr,
            off_x=pad.global_x - gx * coord.grid_step,
            off_y=pad.global_y - gy * coord.grid_step,
            rotation_deg=getattr(pad, 'rect_rotation', 0.0) or 0.0)
        if len(cells):
            chunks.append(cells)
    if not chunks:
        return np.empty((0, 2), dtype=np.int32)
    return np.concatenate(chunks)


def same_net_new_via_drill(config: GridRouteConfig, net_id: int) -> float:
    """Drill of a NEW via a search for `net_id` may drop (#1070): the run's
    via, or the net's own #530 geometry (``config.net_via_sizes``) when that is
    larger. The larger of the two, because one same-net ring is stamped and
    then read at every rung the net searches at -- its own rung, rung 0 when
    that rung is unpopulated, and the smaller #568 fab rung -- so sizing it
    for the biggest drill it guards is exact for that drill and conservative
    (never under-blocking) for the others."""
    drill = config.via_drill
    sizes = getattr(config, 'net_via_sizes', None)
    if sizes:
        own = sizes.get(net_id)
        if own:
            drill = max(drill, float(own[1]))
    return drill


def same_net_via_ring_mm(config: GridRouteConfig, net_id: int,
                         existing_drill: float) -> float:
    """Centre-to-centre distance (mm) a NEW via of `net_id` must keep from an
    EXISTING via of the same net whose drill is `existing_drill` (#1070).

    Two rules, and the larger binds:
      * copper: ``via_size + clearance`` -- the same-net via-via spacing every
        same-net ring has always kept, left exactly as it was;
      * drill:  ``(existing_drill + new_drill) / 2 + hole_to_hole`` -- the
        fab's drill-to-drill minimum, which KiCad applies to every pair of
        holes whatever their nets.
    On standard vias the copper rule is the larger (0.5/0.3, clearance 0.2,
    h2h 0.25: 0.70 vs 0.55), so the rings are unchanged there. On fine vias
    it is not (0.25/0.15, clearance 0.09, h2h 0.3: 0.34 vs 0.45).
    """
    ring = config.via_size + config.clearance
    h2h = own_net_hole_spacing(config)
    if h2h > 0 and (existing_drill or 0.0) > 0:
        ring = max(ring, (existing_drill + same_net_new_via_drill(config, net_id)) / 2.0
                   + h2h)
    return ring


def same_net_via_ring_cells(vias, net_id: int, config: GridRouteConfig,
                            coord: Optional[GridCoord] = None) -> np.ndarray:
    """(N, 2) int32 via-block cells keeping a NEW via of `net_id` off every
    via of that net in `vias` by ``same_net_via_ring_mm`` (#1070), measured
    from each via's TRUE centre: the ring grows by the via's sub-grid offset
    (issue #70 -- otherwise a route via lands a sub-cell too close to an
    off-grid BGA fanout via-in-pad). A cell is blocked when its distance is
    <= the radius, centre included. Rows repeat across overlapping vias on
    purpose: callers stamp them ref-counted, one count per via."""
    if coord is None:
        coord = GridCoord(config.grid_step)
    chunks = []
    for via in vias:
        if via.net_id != net_id:
            continue
        gx, gy = coord.to_grid(via.x, via.y)
        ring_mm = same_net_via_ring_mm(config, net_id,
                                       getattr(via, 'drill', 0.0) or 0.0)
        expansion = max(1.0, ring_mm * coord.inv_step)
        off_cells = math.hypot(via.x - gx * coord.grid_step,
                               via.y - gy * coord.grid_step) / coord.grid_step
        radius = expansion + off_cells
        rng = int(math.ceil(radius))
        radius_sq = radius * radius
        # Sweep item 3 (#625): integer-mask disc, one array per via instead
        # of one FFI call per cell.
        ax = np.arange(-rng, rng + 1, dtype=np.int32)
        EX, EY = np.meshgrid(ax, ax, indexing='ij')
        m = EX * EX + EY * EY <= radius_sq
        if m.any():
            chunks.append(np.column_stack([EX[m] + gx, EY[m] + gy])
                          .astype(np.int32))
    if not chunks:
        return np.empty((0, 2), dtype=np.int32)
    return chunks[0] if len(chunks) == 1 else np.concatenate(chunks)


def add_same_net_via_clearance(obstacles: GridObstacleMap, pcb_data: PCBData,
                                net_id: int, config: GridRouteConfig):
    """Block via placement (never track routing) near the net's own existing
    vias, at the larger of the copper via-via spacing and the drill
    hole-to-hole minimum (#1070, see same_net_via_ring_mm).

    The ring is stamped into the run's via map and MIRRORED into every
    POPULATED rung map (the #568 small rung, the #530 per-net rungs; see
    populated_via_rungs): a search at another rung reads only that rung's map
    for dynamic copper, so without the mirror a net routed at its own via
    class saw no same-net ring at all. Callers stamp CLONED per-route maps, so
    nothing has to be removed afterwards.
    """
    coord = GridCoord(config.grid_step)

    # #581: keep every new via off this net's own SMD pads when the board
    # carries an active same-net pad via clearance. Callers of this function
    # stamp CLONED per-route maps (Phase 3 taps, the non-incremental builder),
    # so no balanced removal is needed. MIRROR into the small-rung map (#568):
    # a rung-1 search consults ONLY blocked_vias_small for dynamic copper, so
    # without the mirror it drops a small fab-rung via straight into the pad
    # this keep-out exists to protect (neo6502: 0.45mm vias in R14/U6 pads).
    _pad_cells = same_net_pad_via_keepout_cells(pcb_data, net_id, config)
    if len(_pad_cells):
        obstacles.add_blocked_vias_batch(_pad_cells)
        # #1226: each per-net rung at ITS via (the keep-out is sized by the
        # via that may land), and only rungs that hold copper -- the small
        # rung included, at the run's via. Mirroring it unconditionally
        # populated an unfrozen map's empty small rung with these cells ALONE,
        # and a rung-1 retry there then saw no base copper at all.
        try:
            _stamp_rungs_at_own_via(
                obstacles, config,
                lambda s, c: s.add_blocked_vias_batch(
                    same_net_pad_via_keepout_cells(pcb_data, net_id, c)),
                populated_only=True)
        except (AttributeError, NameError):
            pass

    # Same-net via spacing: only via placement is blocked (tracks may pass
    # through same-net vias).
    ring = same_net_via_ring_cells(pcb_data.vias, net_id, config, coord)
    if len(ring):
        obstacles.add_blocked_vias_batch(ring)
        for r in populated_via_rungs(obstacles):
            obstacles.add_blocked_vias_rung_batch(r, ring)


def populated_via_rungs(obstacles) -> List[int]:
    """The via-legality rungs >= 1 (the #568 small rung and the #530 per-net
    rungs) whose maps are POPULATED -- the only ones a same-net keep-out may
    be mirrored into (#1070).

    An unpopulated rung map is not "nothing blocked": is_via_blocked_rung
    falls back to rung 0 for it. Stamping a keep-out into one populates it
    with that keep-out ALONE, and a search at that rung then stops seeing every
    other via block the map carries (the net rescue's clone maps, for one,
    carry no small rung at all). A populated rung already carries the board's
    copper at its own via size, so the keep-out is added beside it. [] on a
    binary without the rung API (the rings then stay in rung 0 only)."""
    try:
        n = int(obstacles.rung_count())
    except Exception:                                          # noqa: BLE001
        return []
    out = []
    for r in range(1, n):
        try:
            if obstacles.rung_len(r) > 0:
                out.append(r)
        except Exception:                                      # noqa: BLE001
            pass
    return out


def add_same_net_pad_drill_via_clearance(obstacles: GridObstacleMap, pcb_data: PCBData,
                                          net_id: int, config: GridRouteConfig):
    """Add via blocking near same-net pad drill holes (hole-to-hole clearance).

    This blocks via placement near through-hole pads on the same net,
    enforcing manufacturing hole-to-hole clearance even within a single net.
    New vias must maintain hole_to_hole_clearance from existing pad drill holes.

    IMPORTANT: The pad center itself is NOT blocked - the router can use existing
    through-hole pads for layer transitions without placing a new via. Only the
    area around the pad (within clearance distance) is blocked for new vias.
    """
    if config.hole_to_hole_clearance <= 0:
        return

    coord = GridCoord(config.grid_step)
    # #1070: the drill of the via this net's searches may drop (its own #530
    # geometry when larger than the run's), as the via ring above uses.
    new_drill = same_net_new_via_drill(config, net_id)

    pads = pcb_data.pads_by_net.get(net_id, [])
    for pad in pads:
        if pad.drill <= 0:
            continue  # SMD pad, no drill hole

        # Keep-out radius = (drill_radius) + (new_via_drill/2) + clearance, measured
        # to the drill's real CAPSULE axis (a milled slot is a capsule, not a round
        # hole -- pad.drill/2 as a plain circle mis-models it). mm-distance test (not
        # floored cells) so a via cannot land a sub-cell inside the hole-to-hole
        # minimum (issue #70 / #125). Round drills degenerate to the old centre test.
        (p1x, p1y), (p2x, p2y), prad = pad_drill_capsule(pad)
        required_dist = prad + new_drill / 2 + config.hole_to_hole_clearance
        gx, gy = coord.to_grid(pad.global_x, pad.global_y)  # pad centre = capsule midpoint
        step = config.grid_step
        half_len = math.hypot(p2x - p1x, p2y - p1y) / 2.0
        expand = coord.to_grid_dist_safe(required_dist + half_len) + 1  # ceil + 1-cell margin

        # Sweep item 3 (#625): broadcast the capsule distance over the offset
        # grid and batch the adds (was one scalar distance + one FFI call per
        # cell, per net per prepare). The multiply-squared kernel NOMINATES:
        # clearly-inside cells pass, cells within a few ULP of the strict
        # `< required_dist` boundary are re-judged with the scalar (its **2 =
        # libm pow rounds 1 ULP apart on rare values) -- identical cell set.
        ax = np.arange(-expand, expand + 1, dtype=np.int64)
        EX, EY = np.meshgrid(ax, ax, indexing='ij')
        exf, eyf = EX.ravel(), EY.ravel()
        cxs = (gx + exf) * step
        cys = (gy + eyf) * step
        dx_, dy_ = p2x - p1x, p2y - p1y
        len_sq = dx_ * dx_ + dy_ * dy_
        d2 = _pt_seg_d2_arr(cxs, cys, p1x, p1y, dx_, dy_, len_sq)
        req2 = required_dist * required_dist
        lo = req2 * (1 - 1e-12)
        hi = req2 * (1 + 1e-12)
        take = d2 < lo
        border = np.nonzero((d2 >= lo) & (d2 <= hi))[0]
        for i in border:
            take[i] = point_to_segment_distance(
                float(cxs[i]), float(cys[i]), p1x, p1y, p2x, p2y) < required_dist
        take &= ~((exf == 0) & (eyf == 0))  # keep the pad centre landable
        if take.any():
            _cells = np.column_stack([exf[take] + gx, eyf[take] + gy]).astype(np.int32)
            obstacles.add_blocked_vias_batch(_cells)
            # #1226: hole-to-hole is net-agnostic at the fab, and a net
            # searched at its own via reads only its rung -- mirror into the
            # POPULATED rungs as the same-net via ring above does (#1070).
            # Already sized for this net's own drill (new_drill), so the cells
            # are exact for its rung and conservative for any other.
            for _r in populated_via_rungs(obstacles):
                obstacles.add_blocked_vias_rung_batch(_r, _cells)


def get_same_net_through_hole_positions(pcb_data: PCBData, net_id: int,
                                        config: GridRouteConfig) -> Set[Tuple[int, int]]:
    """Get grid positions where this net already has a hole spanning all layers.

    A layer change at one of these cells needs NO new via: an existing through-hole
    pad OR an existing same-net via (fanout via-in-pad, a prior route's via, a board
    via) already connects the layers. The router reuses the hole (see the free-via
    override in the Rust router), and route conversion must SUPPRESS emitting its own
    via there -- otherwise it stacks a second, near-coincident via beside the existing
    one (an un-manufacturable hole-to-hole short). Each cell is to_grid(x, y), matching
    the free-via registration, so the suppressed cell is exactly where the router
    transitions.

    Args:
        pcb_data: PCB data with pads_by_net and vias
        net_id: Net ID to get hole positions for
        config: Grid routing config (for grid_step)

    Returns:
        Set of (gx, gy) grid coordinates where a same-net through-hole exists
    """
    coord = GridCoord(config.grid_step)
    positions = set()

    pads = pcb_data.pads_by_net.get(net_id, [])
    from kicad_parser import pad_is_plated_through
    for pad in pads:
        # pad_is_plated_through, NOT bare drill>0 (#328): a net-tied NPTH
        # mounting hole has no barrel -- suppressing a via there would ship a
        # broken layer transition.
        if pad_is_plated_through(pad):
            # Offset pads (#325): the reusable BARREL is at the hole anchor,
            # not the (possibly offset) copper centre.
            hx = getattr(pad, 'hole_x', None)
            hy = getattr(pad, 'hole_y', None)
            positions.add(coord.to_grid(hx if hx is not None else pad.global_x,
                                        hy if hy is not None else pad.global_y))
            # The COPPER-centre cell suppresses too (#335): endpoints -- and
            # therefore the router's layer transitions -- land on the copper
            # centre, and a plated pad's copper spans every layer, so a
            # transition there needs no via. For offset-drill pads the two
            # cells differ, and suppressing only the hole cell let the router
            # emit a via ON the pad copper within hole-to-hole of the offset
            # barrel (caravel U8.45 vdda / U8.36 UART8_RX).
            positions.add(coord.to_grid(pad.global_x, pad.global_y))

    # Existing same-net vias are reusable holes too (see free-via reuse). Without
    # this, only the multipoint tap path augmented the set, so the Phase-1 main edge
    # and single-ended routes dropped a duplicate via onto an existing via-in-pad.
    # NOT a blind/micro via whose copper stops short of the stack: a layer
    # change there joins only the layers it spans (same_net_partial_via_spans).
    for via in pcb_data.vias:
        if via.net_id == net_id and not via_stops_short(via, pcb_data):
            positions.add(coord.to_grid(via.x, via.y))

    return positions


def via_stops_short(via, pcb_data) -> bool:
    """Is this a via KiCad types blind/buried/micro whose copper misses at
    least one of the board's copper layers? Such a via is NOT a reusable hole
    for an arbitrary layer change (found reviewing #1268): the router rode an
    F.Cu->In1.Cu microvia to B.Cu at zero cost and emitted no via."""
    from geometry_utils import PARTIAL_VIA_TYPES, via_copper_layers
    if getattr(via, 'via_type', 'through') not in PARTIAL_VIA_TYPES:
        return False
    cu = list(getattr(getattr(pcb_data, 'board_info', None), 'copper_layers',
                      None) or ['F.Cu', 'B.Cu'])
    return len(via_copper_layers(via, cu)) < len(cu)


def same_net_partial_via_spans(pcb_data, net_id: int,
                               config: GridRouteConfig) -> Dict[Tuple[int, int], frozenset]:
    """{(gx, gy): copper layer names} for this net's vias that stop short of
    the stack (`via_stops_short`). A layer change at such a cell rides the via
    only between two layers of its span; any other layer change there needs a
    via of its own. Stacked partial vias at one cell pool their spans."""
    from geometry_utils import via_copper_layers
    coord = GridCoord(config.grid_step)
    cu = list(getattr(getattr(pcb_data, 'board_info', None), 'copper_layers',
                      None) or ['F.Cu', 'B.Cu'])
    spans: Dict[Tuple[int, int], frozenset] = {}
    for via in pcb_data.vias:
        if via.net_id == net_id and via_stops_short(via, pcb_data):
            cell = coord.to_grid(via.x, via.y)
            spans[cell] = spans.get(cell, frozenset()) | frozenset(
                via_copper_layers(via, cu))
    return spans


def _batch_cells_one_layer(obstacles, cells_xy: "np.ndarray", layer_idx: int,
                           blocked_cells=None):
    """Block an (N, 2) array of cells on one layer via the batch API."""
    if len(cells_xy) == 0:
        return
    rows = np.empty((len(cells_xy), 3), dtype=np.int32)
    rows[:, :2] = cells_xy
    rows[:, 2] = layer_idx
    obstacles.add_blocked_cells_batch(np.ascontiguousarray(rows))
    if blocked_cells is not None:
        blocked_cells[layer_idx].update(map(tuple, cells_xy.tolist()))


def _batch_vias(obstacles, vias_xy: "np.ndarray", blocked_vias=None):
    """Block an (N, 2) array of via positions via the batch API."""
    if len(vias_xy) == 0:
        return
    obstacles.add_blocked_vias_batch(np.ascontiguousarray(vias_xy.astype(np.int32)))
    if blocked_vias is not None:
        blocked_vias.update(map(tuple, vias_xy.tolist()))


def _add_segment_obstacle(obstacles: GridObstacleMap, seg, coord: GridCoord,
                          layer_idx: int, expansion_mm: float, via_block_mm: float,
                          blocked_cells: List[Set[Tuple[int, int]]] = None,
                          blocked_vias: Set[Tuple[int, int]] = None):
    """Add a segment as obstacle: an exact point-to-segment (capsule) keep-out
    measured from the TRUE float segment -- the track keep-out at `expansion_mm`
    and the via keep-out at `via_block_mm`. Matches the obstacle cache
    (`segment_blocked_cells_array`, issue #70/B); replaced the square/bresenham
    stamp that over-reached sqrt(2) in diagonal corners (#197) and under-covered
    off-grid lines (#173).

    Args:
        obstacles: The obstacle map to add to
        seg: Segment object with start_x, start_y, end_x, end_y
        coord: GridCoord for coordinate conversion
        layer_idx: Layer index for track blocking
        expansion_mm: track keep-out distance (mm) from the segment centreline
        via_block_mm: via keep-out distance (mm) from the segment centreline
        blocked_cells: Optional per-layer sets to collect blocked cells for visualization
        blocked_vias: Optional set to collect blocked via positions for visualization
    """
    cells = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                        seg.end_x, seg.end_y, expansion_mm, coord.grid_step)
    _batch_cells_one_layer(obstacles, cells, layer_idx, blocked_cells)

    vias = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                       seg.end_x, seg.end_y, via_block_mm, coord.grid_step)
    _batch_vias(obstacles, vias, blocked_vias)


def _via_track_expansion_per_layer(via_size: float, config: GridRouteConfig,
                                   coord: GridCoord, clearance: float,
                                   extra_clearance: float = 0.0,
                                   net_id: Optional[int] = None, via=None):
    """Per-layer via->track keep-out radius (cells): a via blocks tracks on EACH
    layer at THAT layer's routing-side reserve width (#156: nominal for the
    single-ended engine, where impedance/power extra width rides the routed
    net's own track_margin; the full layer width for the diff engine). Replaces
    a single max_track_width value, which over-covered thinner layers and
    double-counted the router's per-net track_margin for wide nets. Matches the
    cache (_collect_via_obstacles) and the segment stamp.

    #498: `clearance` is the caller's net/class-resolved fallback; each layer
    a .kicad_dru rule covers uses the rule value instead (the via meets that
    layer's copper ON that layer), or -- the via's `net_id` given -- a
    class/type-scoped rule later in the file (#1491). Add/remove twins share
    this helper, so the per-layer values cannot desync ref-counts."""
    out = [max(1, coord.to_grid_dist_safe(
               via_size / 2 + config.route_reserve_width(layer) / 2
               + config.layer_clearance(layer, clearance, net_id)
               + extra_on_layer(extra_clearance, layer)))
           for layer in config.layers]
    if via is not None and getattr(config, 'hole_rules', None) is not None:
        # #1853: a .kicad_dru hole_clearance rule holds the track off the
        # via's HOLE; where that reaches past the ring's keep-out it sets it
        from hole_rule_routing import via_track_reach
        for i, layer in enumerate(config.layers):
            reach = via_track_reach(config, via, layer, config.route_reserve_width(layer),
                                    extra_on_layer(extra_clearance, layer))
            if reach is not None:
                out[i] = max(out[i], coord.to_grid_dist_safe(reach))
    return out


def _via_track_reach_mm_per_layer(via_size: float, config: GridRouteConfig,
                                  clearance: float, extra_clearance: float = 0.0,
                                  net_id: Optional[int] = None, via=None):
    """`_via_track_expansion_per_layer`'s reach in MILLIMETRES, per layer, before
    it is rounded up to whole cells: the radius of the exact stamp
    (`_add_via_obstacle`'s `exact`). The same terms in the same order -- the
    cells that helper returns are max(1, ceil(this / grid step))."""
    out = [via_size / 2 + config.route_reserve_width(layer) / 2
           + config.layer_clearance(layer, clearance, net_id)
           + extra_on_layer(extra_clearance, layer)
           for layer in config.layers]
    if via is not None and getattr(config, 'hole_rules', None) is not None:
        from hole_rule_routing import via_track_reach
        for i, layer in enumerate(config.layers):
            reach = via_track_reach(config, via, layer, config.route_reserve_width(layer),
                                    extra_on_layer(extra_clearance, layer))
            if reach is not None:
                out[i] = max(out[i], reach)
    return out


def _add_via_obstacle(obstacles: GridObstacleMap, via, coord: GridCoord,
                      num_layers: int, via_track_expansion_grid, via_via_expansion_grid: int,
                      diagonal_margin: float = 0.0,
                      blocked_cells: List[Set[Tuple[int, int]]] = None,
                      blocked_vias: Set[Tuple[int, int]] = None,
                      routing_layers=None, exact=None, stamps=None):
    """Add a via as obstacle to the map.

    Args:
        via_track_expansion_grid: Either a single int (same for all layers) or a list of ints
                                 (per-layer expansion) for impedance-controlled routing.
        diagonal_margin: Extra margin (in grid units) for track blocking to catch diagonal
                        segments that pass between grid points. Use 0.25 for single-ended routing.
        blocked_cells: Optional per-layer sets to collect blocked cells for visualization
        blocked_vias: Optional set to collect blocked via positions for visualization
        stamps: a build's _Stamps the keep-outs go to, not the map
        exact: (track reach in mm per layer, via-to-via reach in mm) -- THE EXACT STAMP
               (build_base_obstacle_map's `via_exact`): the cells whose centre is nearer the
               via's TRUE centre than the reach, a cell at exactly the reach OPEN. A via is a
               capsule of no length, and this is the predicate a track's capsule is stamped by
               (segment_blocked_cells_array, GRID_TIE_EPS). The reach is not rounded up to whole
               cells, carries no diagonal margin and is not grown for a centre off the grid:
               those three belong to a search that tests a diagonal step on its two end cells
               alone, and the exact stamp is for one that tests the two side cells as well.
               The track keep-out also closes both cells of an axis step whose two ends the
               disc leaves open and which passes inside it (capsule_axis_gap_cells: a via off
               the grid, its chord along a grid line between two centres) -- such a search
               takes an axis step on its two ends alone -- unless a third member is False: a
               reach that is wide enough for both kinds of step already (`via_exact` a
               function). The other three arguments of the stamp are not read then.
    """
    if exact is not None:
        track_mm, via_mm, *_steps = exact
        span = via_span_layer_indices(via, routing_layers, num_layers)
        if not isinstance(obstacles, _RungViaSink):
            for layer_idx in span:
                _batch_cells_one_layer(obstacles, segment_blocked_cells_array(
                    via.x, via.y, via.x, via.y, track_mm[layer_idx], coord.grid_step), layer_idx, blocked_cells)
                _gap = () if _steps == [False] else capsule_axis_gap_cells(via.x, via.y, via.x, via.y, track_mm[layer_idx],
                                                                           coord.grid_step)
                if len(_gap):
                    _batch_cells_one_layer(obstacles, _gap, layer_idx, blocked_cells)
        _batch_vias(obstacles, segment_blocked_cells_array(via.x, via.y, via.x, via.y, via_mm, coord.grid_step),
                    blocked_vias)
        return
    gx, gy = coord.to_grid(via.x, via.y)

    # Sub-grid offset: an off-grid via (e.g. a BGA fanout via-in-pad whose ball
    # centre is not on the routing grid) has its blocked region centred on the
    # ROUNDED cell, so foreign copper that clears the rounded centre still grazes
    # the TRUE centre by up to the offset. Grow every blocking radius by this
    # offset (in cells) so the blocked disc covers the real via position. On-grid
    # vias (router-placed, at to_float of a cell) have offset ~0 and are unchanged,
    # so routability is barely perturbed -- only off-grid pre-existing vias expand.
    off_cells = math.hypot(via.x - gx * coord.grid_step,
                           via.y - gy * coord.grid_step) / coord.grid_step

    span = via_span_layer_indices(via, routing_layers, num_layers)
    if stamps is not None:
        for layer_idx in span:
            radius = (via_track_expansion_grid[layer_idx] if isinstance(via_track_expansion_grid, list)
                      else via_track_expansion_grid) + diagonal_margin + off_cells
            stamps.add(disc_shape(int(math.ceil(radius)), radius ** 2), layer_idx, gx, gy)
        via_radius = via_via_expansion_grid + off_cells
        stamps.add(disc_shape(int(math.ceil(via_radius)), via_radius * via_radius), stamps.PLACES, gx, gy)
        return
    # Batched rasterization (issue #35) - emits the same cell multiset as the
    # per-cell loops it replaces (each layer gets the full circle pattern).
    center = np.array([gx, gy], dtype=np.int32)
    if isinstance(obstacles, _RungViaSink):
        pass   # #1226 rung re-run: via cells only (track cells do not depend on the via)
    elif isinstance(via_track_expansion_grid, list):
        # Per-layer blocking (impedance-controlled routing)
        for layer_idx in span:
            layer_expansion = via_track_expansion_grid[layer_idx]
            radius = layer_expansion + diagonal_margin + off_cells
            effective_track_block_sq = radius ** 2
            track_block_range = int(math.ceil(radius))
            offs = circle_offsets(track_block_range, effective_track_block_sq)
            _batch_cells_one_layer(obstacles, center + offs, layer_idx, blocked_cells)
    else:
        # Single value for all layers (legacy behavior)
        radius = via_track_expansion_grid + diagonal_margin + off_cells
        effective_track_block_sq = radius ** 2
        track_block_range = int(math.ceil(radius))
        offs = circle_offsets(track_block_range, effective_track_block_sq)
        cells = center + offs
        for layer_idx in span:
            _batch_cells_one_layer(obstacles, cells, layer_idx, blocked_cells)

    # Block cells for via placement (also grown by the sub-grid offset).
    via_radius = via_via_expansion_grid + off_cells
    via_offs = circle_offsets(int(math.ceil(via_radius)), via_radius * via_radius)
    _batch_vias(obstacles, center + via_offs, blocked_vias)


class _RecordingObstacles:
    """Forwarding proxy that records the exact TRACK-cell batches a stamp
    adds to the map (via blocking passes through unrecorded). The recorded
    arrays are the precise multiset for a later balanced remove/re-add
    (net-tie corridor lift)."""

    def __init__(self, real):
        self._real = real
        self.cell_batches = []

    def add_blocked_cells_batch(self, cells):
        self.cell_batches.append(np.array(cells, copy=True))
        self._real.add_blocked_cells_batch(cells)

    def add_blocked_cell(self, gx, gy, layer):
        self.cell_batches.append(np.array([[gx, gy, layer]], dtype=np.int32))
        self._real.add_blocked_cell(gx, gy, layer)

    def merged_cells(self):
        if not self.cell_batches:
            return np.empty((0, 3), dtype=np.int32)
        return np.vstack(self.cell_batches).astype(np.int32)

    def __getattr__(self, name):
        return getattr(self._real, name)


# #625: cache of the expensive per-(own, partner) pad sampling below --
# the partner-minus-own bad region reduced to its boundary points. It is a
# pure function of the two pads' geometry (fine is a constant), yet it was
# recomputed inside EVERY build_base_obstacle_map call: ~48 s per pass on
# core64_logic's 14 custom-pad solder jumpers (2.16M point_to_pad_distance
# calls -> 134M segment distances), multiplied by every rescue-rung window,
# plane-finalize leg and reconcile sub-run rebuild -- hours of CPU on
# 1.5 mm jumpers. Keyed by pad identity + position + size so a GUI process
# that reloads an edited board never reuses stale samples. Value:
# (bad_x, bad_y, bad_keys) post-boundary-reduction, or None when the
# partner sampling found no in-pad points.
_TIE_PAIR_SAMPLE_CACHE: Dict[tuple, object] = {}


def _tie_pad_key(pad):
    return (pad.component_ref, pad.pad_number, tuple(pad.layers or ()),
            round(pad.global_x, 6), round(pad.global_y, 6),
            round(pad.size_x, 6), round(pad.size_y, 6))


def _pt_seg_d2_arr(px, py, x1, y1, dx, dy, len_sq):
    """Squared point-to-segment distance over point arrays vs ONE segment --
    the point_to_segment_distance formula with its exact proj association
    (multiply-squared: nominate with it, judge borderline cells with the
    scalar, whose **2 is libm pow)."""
    if len_sq < 1e-10:
        ddx = px - x1
        ddy = py - y1
        return ddx * ddx + ddy * ddy
    t = np.clip(((px - x1) * dx + (py - y1) * dy) / len_sq, 0.0, 1.0)
    ddx = px - (x1 + t * dx)
    ddy = py - (y1 + t * dy)
    return ddx * ddx + ddy * ddy


def _pad_dist_le_batch(xs, ys, pad, tol):
    """Vectorized `point_to_pad_distance(x, y, pad) <= tol` over coordinate
    arrays -- the same geometry as check_drc's scalar (custom polygons,
    rounded/rect/circle/oval, rect_rotation frames), without the per-point
    Python. #625: the corridor sampler below ran the scalar ~2M times per
    cold pass (134M segment distances) -- ~44 s that this brings to ~1 s."""
    xs = np.asarray(xs, dtype=np.float64)
    ys = np.asarray(ys, dtype=np.float64)
    polys = getattr(pad, 'polygons', None)
    if polys:
        out = np.zeros(xs.shape, dtype=bool)
        tol_sq = tol * tol
        for poly in polys:
            P = np.asarray(poly, dtype=np.float64)
            if len(P) < 2:
                continue
            x1, y1 = P[:, 0], P[:, 1]
            x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
            ex, ey = x2 - x1, y2 - y1
            len_sq = ex * ex + ey * ey
            # Chunk the (points x edges) broadcasts to bound temporaries.
            _B = 8192
            for s in range(0, xs.size, _B):
                px = xs[s:s + _B, None]
                py = ys[s:s + _B, None]
                # Even-odd ray cast, the scalar _point_in_poly comparisons
                # (its (i, j=i-1) vertex pairs are this same edge set).
                cond = (y1[None, :] > py) != (y2[None, :] > py)
                with np.errstate(divide='ignore', invalid='ignore'):
                    xint = ex[None, :] * (py - y1[None, :]) / (y2 - y1)[None, :] + x1[None, :]
                    crossing = cond & (px < xint)
                inside = (np.count_nonzero(crossing, axis=1) & 1).astype(bool)
                # Min point-segment distance over edges, the scalar
                # point_to_segment_distance formula (degenerate edge -> p1).
                apx = px - x1[None, :]
                apy = py - y1[None, :]
                with np.errstate(divide='ignore', invalid='ignore'):
                    t = np.clip((apx * ex[None, :] + apy * ey[None, :]) / len_sq[None, :],
                                0.0, 1.0)
                t = np.where(len_sq[None, :] < 1e-10, 0.0, t)
                ddx = apx - t * ex[None, :]
                ddy = apy - t * ey[None, :]
                d2 = (ddx * ddx + ddy * ddy).min(axis=1)
                out[s:s + _B] |= inside | (d2 <= tol_sq)
        return out
    # Rounded/rect/circle/oval path, the scalar point_to_pad_distance tail.
    if pad.shape in ('circle', 'oval'):
        corner_radius = min(pad.size_x, pad.size_y) / 2
    elif pad.shape == 'roundrect':
        corner_radius = pad.roundrect_rratio * min(pad.size_x, pad.size_y)
    else:
        corner_radius = 0.0
    x, y = xs, ys
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        cos_r, sin_r = math.cos(rad), math.sin(rad)
        dx0 = xs - pad.global_x
        dy0 = ys - pad.global_y
        x = pad.global_x + dx0 * cos_r + dy0 * sin_r
        y = pad.global_y - dx0 * sin_r + dy0 * cos_r
    rel_x = np.abs(x - pad.global_x)
    rel_y = np.abs(y - pad.global_y)
    half_x, half_y = pad.size_x / 2, pad.size_y / 2
    dxe = np.maximum(0.0, rel_x - half_x)
    dye = np.maximum(0.0, rel_y - half_y)
    dist = np.sqrt(dxe * dxe + dye * dye)
    if corner_radius > 0:
        inner_x = half_x - corner_radius
        inner_y = half_y - corner_radius
        corner = (rel_x > inner_x) & (rel_y > inner_y)
        cdx = rel_x - inner_x
        cdy = rel_y - inner_y
        dist = np.where(
            corner,
            np.maximum(0.0, np.sqrt(cdx * cdx + cdy * cdy) - corner_radius),
            dist)
    return dist <= tol


_TIE_CORRIDOR_MEMO: "OrderedDict[tuple, dict]" = OrderedDict()


def _tie_corridor_key(pcb_data, config, coord):
    """Everything `_compute_net_tie_corridors_impl` reads, or None when it
    raises before reading it: per tie group member pad with a partner, in
    the order the build visits them, the pad (identity and geometry), its
    net and track half width, and each partner's identity, geometry, net
    and pad-override clearance; plus the clearance and the grid step."""
    rows = []
    for fp in pcb_data.footprints.values():
        if not getattr(fp, 'net_tie_groups', None):
            continue
        by_num = {}
        for p in fp.pads:
            by_num.setdefault(p.pad_number, []).append(p)
        for group in fp.net_tie_groups:
            members = [p for num in group for p in by_num.get(num, [])]
            for own in members:
                if own.net_id == 0:
                    continue
                partners = [p for p in members if p.net_id not in (0, own.net_id)]
                if not partners:
                    continue
                half_w = (config.get_net_track_width(own.net_id, config.layers[0]) / 2
                          if hasattr(config, 'get_net_track_width')
                          else config.track_width / 2)
                prow = []
                for partner in partners:
                    try:
                        pcl = config.pad_override_clearance(
                            config.obstacle_clearance(partner.net_id), partner)
                    except Exception:                         # noqa: BLE001
                        pcl = config.clearance
                    prow.append((id(partner), _tie_pad_key(partner), partner.shape,
                                 partner.rect_rotation, partner.net_id, pcl))
                rows.append((id(own), _tie_pad_key(own), own.shape, own.rect_rotation,
                             own.net_id, half_w, tuple(prow)))
    return (tuple(rows), config.clearance, coord.grid_step)


def _compute_net_tie_corridors(pcb_data, config, coord):
    """`_compute_net_tie_corridors_impl`, memoised on everything it reads
    (`_tie_corridor_key`): a rescue run rebuilds its maps hundreds of times
    with the same tie pads and rules, and each rebuild re-measured every
    corridor (160 s of a 600 s route step on a board with custom-pad net
    ties). The result is read, never edited, by the base build. Each corridor's
    cells are held as the sorted packed keys `_assemble_net_tie_lifts` reads
    them as ((gx << 32) + gy): a set of tuples per entry was most of the
    memo's memory."""
    try:
        key = _tie_corridor_key(pcb_data, config, coord)
    except Exception:                                          # noqa: BLE001
        return _compute_net_tie_corridors_impl(pcb_data, config, coord)
    hit = _TIE_CORRIDOR_MEMO.get(key)
    if hit is not None:
        _TIE_CORRIDOR_MEMO.move_to_end(key)
        return hit
    out = {n: {pid: _pack_tie_cells(cells) for pid, cells in e.items()}
           for n, e in _compute_net_tie_corridors_impl(pcb_data, config, coord).items()}
    _TIE_CORRIDOR_MEMO[key] = out
    while len(_TIE_CORRIDOR_MEMO) > 64:
        _TIE_CORRIDOR_MEMO.popitem(last=False)
    return out


def _pack_tie_cells(cells):
    """A corridor's (gx, gy) cells as sorted packed int64 keys."""
    return np.sort(np.fromiter(((gx << 32) + gy for gx, gy in cells),
                               dtype=np.int64, count=len(cells)))


def _compute_net_tie_corridors_impl(pcb_data, config, coord):
    """Per tied net and PARTNER pad: the (gx, gy) cells where KiCad's net-tie
    exemption lets that net's copper pass that pad, whose stamp the corridor
    lifts there.

    KiCad (DRC_ENGINE::IsNetTieExclusion) waives a (track, partner) pair when
    the pair's deepest contact lies on the track's OWN pad of the group --
    shallower grazes of the same pair are then not re-flagged (the human
    cynthion escape leaves the sense tab with an 11um graze past the
    partner's edge, accepted by kicad-cli). Cell-level equivalent: a
    centerline cell is corridor-legal iff its copper disc cannot touch
    partner copper OUTSIDE the own pad (but at a rectangle, where the point
    of contact below is KiCad's own question and decides alone: an own pad no
    wider than the track had no way in left) --

        dist(cell, partner_minus_own_pad) >= track_half_width

    -- full overlap inside the own pad, graze-only passage beyond it, hard
    block anywhere the copper would reach partner copper off the own pad.
    The partner-minus-own region is sampled at 0.01mm (guard = one step).
    And (#1728) a cell within the partner stamp's reach is legal only when
    the partner point its copper meets lies on the own pad
    (check_drc.net_tie_contact_point, the grader's own question): a graze
    along the partner's side away from the own pad is not waived by KiCad,
    so the corridor does not open it.

    A tie of three pads (one side of it drawn as a circle and a rectangle) has
    two partners for the third, and a cell that is right by the far one may lie
    against the near one: one set of cells for both took the near one's
    keep-out off as well, and a track was laid along it, a short.

    Returns {tied_net_id: {id(partner pad): set[(gx,gy)]}}.
    """
    corridors: Dict[int, dict] = {}
    fine = 0.01
    try:
        from check_drc import (point_to_pad_distance, net_tie_contact_point, tie_contact_on_edge,
                               KICAD_DRC_EPSILON_MM, NET_TIE_CONTACT_EPS)
    except Exception:
        return corridors
    for fp in pcb_data.footprints.values():
        if not getattr(fp, 'net_tie_groups', None):
            continue
        by_num = {}
        for p in fp.pads:
            by_num.setdefault(p.pad_number, []).append(p)
        for group in fp.net_tie_groups:
            members = [p for num in group for p in by_num.get(num, [])]
            for own in members:
                if own.net_id == 0:
                    continue
                partners = [p for p in members if p.net_id not in (0, own.net_id)]
                if not partners:
                    continue
                half_w = (config.get_net_track_width(own.net_id, config.layers[0]) / 2
                          if hasattr(config, 'get_net_track_width')
                          else config.track_width / 2)
                entry = corridors.setdefault(own.net_id, {})
                for partner in partners:
                    pex = partner.size_x / 2 + partner.size_y / 2
                    x0, x1 = partner.global_x - pex, partner.global_x + pex
                    y0, y1 = partner.global_y - pex, partner.global_y + pex
                    # #625: the (bad_x, bad_y, bad_keys) sampling below is a
                    # pure function of the two pads -- serve repeat builds
                    # (rescue windows, finalize legs, reconcile sub-runs)
                    # from the cache instead of re-sampling ~63k points
                    # through custom-pad polygon distances every time.
                    _ck = (_tie_pad_key(own), _tie_pad_key(partner))
                    if _ck in _TIE_PAIR_SAMPLE_CACHE:
                        _cv = _TIE_PAIR_SAMPLE_CACHE[_ck]
                        if _cv is None:
                            continue
                        bad_x, bad_y, _bad_packed = _cv
                    else:
                        sx = np.arange(x0, x1 + fine, fine)
                        sy = np.arange(y0, y1 + fine, fine)
                        SX, SY = np.meshgrid(sx, sy)
                        SXf, SYf = SX.ravel(), SY.ravel()
                        in_p = _pad_dist_le_batch(SXf, SYf, partner, 1e-9)
                        if not in_p.any():
                            _TIE_PAIR_SAMPLE_CACHE[_ck] = None
                            continue
                        px, py = SXf[in_p], SYf[in_p]
                        out_o = ~_pad_dist_le_batch(px, py, own, 1e-9)
                        bad_x, bad_y = px[out_o], py[out_o]
                        # Memory: the dense cells x bad-points distance matrix hit
                        # GB-scale temporaries (a 1.5mm pad sampled at 0.01mm is
                        # ~20k points; 7GB footprint on hackrf's NT jumpers).
                        # Split the test: (a) a cell whose disc CENTER falls in
                        # the bad region fails by set membership (no distances
                        # needed); (b) for the rest, the nearest bad point is on
                        # the region BOUNDARY, so the distance matrix only needs
                        # boundary points -- identical results, ~100x smaller.
                        _bad_packed = None
                        if bad_x.size > 256:
                            _kx = np.round(bad_x / fine).astype(np.int64)
                            _ky = np.round(bad_y / fine).astype(np.int64)
                            # Interior = all 4 lattice neighbors present; test
                            # via packed int64 keys (np.isin) instead of 4 set
                            # probes per point. The packed key array replaces
                            # the old tuple set (item 13): its only other
                            # consumer, the center-in-region kill below, is
                            # an np.isin too.
                            _pk = (_kx << 32) + _ky
                            _bad_packed = np.sort(_pk)
                            _boundary = ~(np.isin(_pk + (1 << 32), _bad_packed)
                                          & np.isin(_pk - (1 << 32), _bad_packed)
                                          & np.isin(_pk + 1, _bad_packed)
                                          & np.isin(_pk - 1, _bad_packed))
                            bad_x, bad_y = bad_x[_boundary], bad_y[_boundary]
                        _TIE_PAIR_SAMPLE_CACHE[_ck] = (bad_x, bad_y, _bad_packed)
                    # Candidate cells: everything a stamp of this partner's
                    # copper could have blocked (bbox + keep-out reach + 1).
                    reach = half_w + config.clearance + coord.grid_step
                    gx0, gy0 = coord.to_grid(x0 - reach, y0 - reach)
                    gx1, gy1 = coord.to_grid(x1 + reach, y1 + reach)
                    xs = np.arange(gx0, gx1 + 1, dtype=np.int32)
                    ys = np.arange(gy0, gy1 + 1, dtype=np.int32)
                    GX, GY = np.meshgrid(xs, ys)
                    cxm = GX.ravel() * coord.grid_step
                    cym = GY.ravel() * coord.grid_step
                    if bad_x.size and not tie_contact_on_edge(partner):
                        # Chunked min-distance: bounds the temporaries to
                        # ~chunk x boundary-points instead of one dense
                        # cells x points matrix.
                        thr = (half_w + fine) ** 2
                        ok = np.empty(cxm.shape, dtype=bool)
                        _B = 2048
                        for _s in range(0, cxm.size, _B):
                            d2 = ((cxm[_s:_s + _B, None] - bad_x[None, :]) ** 2 +
                                  (cym[_s:_s + _B, None] - bad_y[None, :]) ** 2).min(axis=1)
                            ok[_s:_s + _B] = d2 >= thr
                        if _bad_packed is not None:
                            # (a) center-in-region kill (boundary points alone
                            # under-measure distances for interior cells).
                            _ckx = np.round(cxm / fine).astype(np.int64)
                            _cky = np.round(cym / fine).astype(np.int64)
                            _inside = np.isin((_ckx << 32) + _cky, _bad_packed)
                            ok &= ~_inside
                    else:
                        ok = np.ones(cxm.shape, dtype=bool)
                    # #1728: the waiver is LOCAL. A cell inside the partner
                    # stamp's reach is lifted only when the partner point its
                    # copper meets (or grazes) lies on the own pad, as the
                    # grader asks it (check_drc.net_tie_contact_point); off
                    # it, the copper rides the partner sub-clearance and
                    # KiCad grades every such segment.
                    try:
                        _pcl = config.pad_override_clearance(
                            config.obstacle_clearance(partner.net_id), partner)
                    except Exception:                         # noqa: BLE001
                        _pcl = config.clearance
                    _near_idx = np.flatnonzero(ok & _pad_dist_le_batch(
                        cxm, cym, partner, half_w + _pcl + coord.grid_step))
                    if _near_idx.size:
                        _cp = np.array([net_tie_contact_point(partner, cxm[i], cym[i])
                                        for i in _near_idx], dtype=np.float64)
                        # (at a rectangle this very point is KiCad's question; at the other
                        # shapes it asks where the track goes on to: net_tie_contacts)
                        ok[_near_idx[~_pad_dist_le_batch(_cp[:, 0], _cp[:, 1], own, KICAD_DRC_EPSILON_MM if tie_contact_on_edge(partner)
                                                         else NET_TIE_CONTACT_EPS)]] = False
                    if not ok.any():
                        continue
                    entry.setdefault(id(partner), set()).update(
                        zip(GX.ravel()[ok].tolist(), GY.ravel()[ok].tolist()))
    return {n: e for n, e in corridors.items() if e}


def _assemble_net_tie_lifts(corridors, recorded, layer_map):
    """{tied_net_id: [cell arrays]} -- for each tied net, the rows of each
    partner pad's RECORDED stamp that fall inside the net's corridor past that
    pad. Exact subsets of what the base build added, so remove/re-add stays
    refcount-balanced."""
    lifts: Dict[int, List["np.ndarray"]] = {}
    if not corridors or not recorded:
        return lifts
    for net_id, entry in corridors.items():
        for _kind, key, arr in recorded:
            cells = entry.get(key)
            if cells is None or not len(arr):
                continue
            # Item 13: packed-int membership instead of a tuple-set probe per row
            # (the memo hands the cells over packed already).
            packed_cells = (cells if isinstance(cells, np.ndarray)
                            else _pack_tie_cells(cells))
            a = np.asarray(arr, dtype=np.int64)
            mask = np.isin((a[:, 0] << 32) + a[:, 1], packed_cells)
            if mask.any():
                lifts.setdefault(net_id, []).append(arr[mask])
    return lifts


def _add_pad_obstacle(obstacles: GridObstacleMap, pad, coord: GridCoord,
                      layer_map: Dict[str, int], config: GridRouteConfig,
                      extra_clearance: float = 0.0,
                      blocked_cells: List[Set[Tuple[int, int]]] = None,
                      blocked_vias: Set[Tuple[int, int]] = None,
                      clearance_override: float = None,
                      skip_cell=None, stamps=None):
    """Add a pad as obstacle to the map.

    Uses rectangular-with-rounded-corners pattern matching other pad blocking functions.

    Args:
        obstacles: The obstacle map to add to
        pad: Pad object with global_x, global_y, size_x, size_y, layers
        coord: GridCoord for coordinate conversion
        layer_map: Mapping of layer names to layer indices
        config: Routing configuration
        extra_clearance: Additional clearance to add
        blocked_cells: Optional per-layer sets to collect blocked cells for visualization
        blocked_vias: Optional set to collect blocked via positions for visualization
        clearance_override: If provided, use this clearance instead of config.clearance
        skip_cell: Optional (gx, gy) -> bool predicate; cells for which it returns
            True are left unblocked (used for connector-region exemptions)
        stamps: a build's _Stamps the keep-outs go to, not the map (a pad of an
            outline of its own goes to the map all the same)
    """
    gx, gy = coord.to_grid(pad.global_x, pad.global_y)
    # Sub-cell offset of the real pad center from its quantized cell, so blocking
    # is measured from the real center, not the grid cell (issue #70).
    off_x = pad.global_x - gx * coord.grid_step
    off_y = pad.global_y - gy * coord.grid_step
    half_width = pad.size_x / 2
    half_height = pad.size_y / 2
    clearance = clearance_override if clearance_override is not None else config.clearance
    # A pad's own local clearance (e.g. fiducial keep-clear rings) is a hard
    # keep-out floor -- honor it even when an inter-net effective-clearance
    # override was supplied (the main signal-routing loop always passes one),
    # so signal routes also stay outside it, not just plane copper.
    lc = getattr(pad, 'local_clearance', 0.0) or 0.0

    # #498 per-layer .kicad_dru rules: resolve the pair clearance PER LAYER (a
    # layer rule REPLACES the net/class fallback). A pad OVERRIDE then
    # REPLACES that, floored at rules.min_clearance -- KiCad returns before it
    # looks at a class or a rule (design_rules.override_clearance, measured on
    # KiCad 10). Layers sharing a resolved value share one rasterization, so a
    # board without rules or overrides takes exactly the old single-margin path.
    def _layer_clr(layer_name):
        return config.pad_override_clearance(
            config.layer_clearance(layer_name, clearance, pad=pad), pad, layer=layer_name)

    def _clr_groups(expanded):
        # keyed by the track keep-out's two per-layer terms: its reach past
        # the pad copper (the stamped track's half-width plus the clearance;
        # the layer's width on the diff engine's maps, `stamp_track_width`,
        # #1736) and the map's extra clearance on that layer (a pair
        # centreline's member half-pitch, #1729)
        groups = {}
        for l in expanded:
            if l in layer_map:
                groups.setdefault((config.stamp_track_width(l) / 2 + _layer_clr(l),
                                   extra_on_layer(extra_clearance, l)),
                                  []).append(layer_map[l])
        return groups

    def _via_clr(expanded):
        # A via barrel meets this pad's copper on every layer the pad carries
        # it -> stack max of the per-layer resolution; its DRILL keeps the
        # board's copper-to-hole floor off the pad even where the pad's own
        # override relaxes copper clearance (_via_hole_copper_floor).
        # (and it reaches both outer sides, where the pad's mask may open,
        # whichever layers the run routes)
        return max(max((_layer_clr(l) for l in expanded if l.endswith('.Cu')),
                       default=max(clearance, lc)),
                   _via_hole_copper_floor(config), mask_keep(pad))

    if lc > clearance:
        clearance = lc

    # Custom comb/finger pads (issue #188): block the REAL copper polygon(s)
    # expanded by margin, leaving the finger channels open, instead of the
    # size_x x size_y bounding box (which fills the notches and the empty side of
    # an off-anchor pad, walling in the pads that route through them).
    pad_polys = getattr(pad, 'polygons', None)
    if pad_polys:
        expanded_layers = expand_pad_layers(pad.layers, config.layers)
        clr_groups = _clr_groups(expanded_layers)
        on_copper = any(l.endswith('.Cu') for l in expanded_layers)
        via_margin = (config.via_size / 2 + _via_clr(expanded_layers) + extra_clearance
                      + config.via_hole_extra(_via_clr(expanded_layers), pad=pad))
        # the track keep-out's corner buffer, as the other pad shapes' below
        # (a via stands at a cell centre, so the via keep-out needs none)
        poly_corner_buffer = config.grid_step * (0.75 if extra_clearance > 0 else 0.5)

        def _emit(poly, m, via_pass, layer_idxs=None):
            if via_pass:
                gx_lo, gy_lo, nx, ny, inside, edist = _rasterize_polygon_box(poly, coord, m)
                if inside is None:
                    return
                mask = inside | (edist <= m - GRID_TIE_EPS)
            else:
                _raster = polygon_pad_track_mask(poly, coord, m, poly_corner_buffer)
                if _raster is None:
                    return
                gx_lo, gy_lo, nx, mask = _raster
            if not mask.any():
                return
            gxs, gys = _box_masked_cells(gx_lo, gy_lo, nx, mask)
            if skip_cell is not None:
                keep = np.fromiter(
                    (not skip_cell(int(gxs[i]), int(gys[i])) for i in range(gxs.size)),
                    dtype=bool, count=gxs.size)
                gxs = gxs[keep]; gys = gys[keep]
                if gxs.size == 0:
                    return
            if via_pass:
                _batch_vias(obstacles, np.column_stack([gxs, gys]), blocked_vias)
            else:
                _block_cells_sel(obstacles, gxs, gys, layer_idxs)
                if blocked_cells is not None:
                    for li in layer_idxs:
                        if li < len(blocked_cells):
                            blocked_cells[li].update(zip(gxs.tolist(), gys.tolist()))

        for poly in pad_polys:
            for (g_clr, g_ex), g_idxs in (() if isinstance(obstacles, _RungViaSink)   # #1226
                                          else clr_groups.items()):
                _emit(poly, g_clr + g_ex,
                      via_pass=False, layer_idxs=g_idxs)
            if on_copper:
                _emit(poly, via_margin, via_pass=True)
        return

    # Compute corner radius based on pad shape:
    # - circle/oval: use min dimension to model as stadium/capsule shape
    # - roundrect: use the roundrect_rratio from pad
    # - rect: no rounding
    if pad.shape in ('circle', 'oval'):
        corner_radius = min(half_width, half_height)
    elif pad.shape == 'roundrect':
        corner_radius = pad.roundrect_rratio * min(pad.size_x, pad.size_y)
    else:
        corner_radius = 0

    # Expand wildcard layers like "*.Cu" to actual routing layers
    expanded_layers = expand_pad_layers(pad.layers, config.layers)

    # Diff pair routing (extra_clearance > 0) generates the P/N tracks as
    # sub-grid offsets from the centerline, which adds a few um of deviation
    # on top of grid discretization - use a larger corner buffer so diagonal
    # passes by round pads cannot shave below the clearance
    corner_buffer = config.grid_step * 0.75 if extra_clearance > 0 else None

    # Batched rasterization (issue #35): pad_blocked_cells_array produces the
    # exact cell set of iter_pad_blocked_cells (verified bit-identical). The
    # rare skip_cell path (per-cell Python predicate, used for connector
    # exemptions) filters the array with the same predicate.
    _buffer = config.grid_step / 2 if corner_buffer is None else corner_buffer
    for (g_clr, g_ex), g_idxs in (() if isinstance(obstacles, _RungViaSink)   # #1226: vias only
                                  else _clr_groups(expanded_layers).items()):
        if stamps is not None:
            shape = pad_shape(half_width, half_height, g_clr + g_ex, config.grid_step, corner_radius, _buffer, off_x, off_y,
                              pad.rect_rotation)
            for layer_idx in g_idxs:
                stamps.add(shape, layer_idx, gx, gy)
            continue
        cells = pad_blocked_cells_array(gx, gy, half_width, half_height,
                                        g_clr + g_ex,
                                        config.grid_step, corner_radius, corner_buffer,
                                        off_x, off_y, rotation_deg=pad.rect_rotation)
        if skip_cell is not None and len(cells):
            keep = np.fromiter((not skip_cell(int(cx), int(cy)) for cx, cy in cells),
                               dtype=bool, count=len(cells))
            cells = cells[keep]
        for layer_idx in g_idxs:
            _batch_cells_one_layer(obstacles, cells, layer_idx, blocked_cells)

    # Via blocking near pads - block vias if pad is on any copper layer
    if any(layer.endswith('.Cu') for layer in expanded_layers):
        via_margin = (config.via_size / 2 + _via_clr(expanded_layers) + extra_clearance
                      + config.via_hole_extra(_via_clr(expanded_layers), pad=pad))
        if stamps is not None:
            stamps.add(pad_shape(half_width, half_height, via_margin, config.grid_step, corner_radius, _buffer, off_x, off_y,
                                 pad.rect_rotation), stamps.PLACES, gx, gy)
            return
        via_cells = pad_blocked_cells_array(gx, gy, half_width, half_height, via_margin,
                                            config.grid_step, corner_radius, corner_buffer,
                                            off_x, off_y, rotation_deg=pad.rect_rotation)
        if skip_cell is not None and len(via_cells):
            keep = np.fromiter((not skip_cell(int(cx), int(cy)) for cx, cy in via_cells),
                               dtype=bool, count=len(via_cells))
            via_cells = via_cells[keep]
        _batch_vias(obstacles, via_cells, blocked_vias)


def graded_via_hole_clearance(pcb_data, input_file) -> float:
    """The copper-to-hole floor KiCad grades the INPUT board's vias at, when
    the run must route to it (fab_tiers.routes_to_graded_rules: no project
    written under --no-fix-drc-settings, or the rules promised under
    --escalation off): the board's declared ``min_hole_clearance``
    (obstacle_map.declared_hole_clearance), else KiCad's factory 0.25 mm,
    which is what it loads for a rule the project leaves out. 0.0 otherwise:
    the writeback records the hole clearance the run routed to, so the
    shipped board is graded at that (_via_hole_copper_floor holds the least it
    can record). Both routing engines install it on
    their config (route.batch_route, route_diff.batch_route_diff_pairs)."""
    import fab_tiers
    if not fab_tiers.routes_to_graded_rules():
        return 0.0
    v, _src = declared_hole_clearance(pcb_data, input_file)
    if v and v > 0:
        return float(v)
    from plane_fill_model import KICAD_FACTORY_HOLE_CLEARANCE
    return float(KICAD_FACTORY_HOLE_CLEARANCE)


def shipped_hole_rule(config) -> float:
    """The copper-to-hole distance KiCad grades a via's own DRILL at on the
    board as this run ships it, at the least, for copper laid at ``config``.

    ``config.via_hole_clearance`` where the run routes to the declared rules
    (graded_via_hole_clearance). Otherwise the writeback lowers the declared
    rule to what the run routed at, and never below that
    (fix_kicad_drc_settings.held_hole_clearance): the clearance of ``config``
    -- a rung's own, where a rung descends -- or the declared rule where that
    is smaller still."""
    hc = getattr(config, 'via_hole_clearance', 0.0) or 0.0
    if hc > 0:
        return hc
    rule = getattr(config, 'board_hole_rule', 0.0) or 0.0
    return min(rule, config.clearance) if rule > 0 else config.clearance


def _via_hole_copper_floor(config) -> float:
    """The via-copper to foreign-pad-copper distance that keeps a via's DRILL
    the shipped board's hole rule (shipped_hole_rule) off the pad: that rule
    less the via's annular ring.

    Copper held at the clearance keeps the hole that far off by itself, so
    this binds only where a pad's own clearance override lets the via nearer:
    KiCad grades the hole apart from the copper."""
    ring = max(0.0, (config.via_size - config.via_drill) / 2.0)
    return max(0.0, shipped_hole_rule(config) - ring)


def _pad_via_keepout_cells(pad, coord: GridCoord, config: GridRouteConfig,
                           extra_clearance: float = 0.0):
    """The grid cells a via CENTER must avoid to clear `pad` (via half-size +
    clearance from the pad copper). Mirrors the via pass in _add_pad_obstacle so
    the keep-out geometry matches exactly. Returns an Nx2 int array, or None if the
    pad is on no copper layer (so it can't conflict with a through-via)."""
    expanded_layers = expand_pad_layers(pad.layers, config.layers)
    if not any(layer.endswith('.Cu') for layer in expanded_layers):
        return None
    gx, gy = coord.to_grid(pad.global_x, pad.global_y)
    off_x = pad.global_x - gx * coord.grid_step
    off_y = pad.global_y - gy * coord.grid_step
    half_width = pad.size_x / 2
    half_height = pad.size_y / 2
    # Cross-class clearance (PR392): price the keep-out at this pad net's KiCad
    # pairwise clearance. add/remove call this helper identically, so the derived
    # value is the same on both sides -> ref-counts stay balanced.
    clearance = config.pad_obstacle_clearance(pad)               # #1491
    # #498: a via barrel meets the pad's copper on every layer it carries ->
    # stack max of the per-layer .kicad_dru resolution (fallback = the value
    # above on unruled layers).
    clearance = max((config.layer_clearance(l, clearance, pad=pad)
                     for l in expanded_layers if l.endswith('.Cu')),
                    default=clearance)
    # A pad override REPLACES the resolved value (floored at the board
    # minimum), it is not a floor on top of it -- KiCad semantics, measured.
    clearance = config.pad_override_clearance(clearance, pad)
    clearance = max(clearance, _via_hole_copper_floor(config))
    if pad.shape in ('circle', 'oval'):
        corner_radius = min(half_width, half_height)
    elif pad.shape == 'roundrect':
        corner_radius = pad.roundrect_rratio * min(pad.size_x, pad.size_y)
    else:
        corner_radius = 0
    corner_buffer = coord.grid_step * 0.75 if extra_clearance > 0 else None
    via_margin = (config.via_size / 2 + clearance + extra_clearance
                  + config.via_hole_extra(clearance, pad=pad))
    return pad_blocked_cells_array(gx, gy, half_width, half_height, via_margin,
                                   config.grid_step, corner_radius, corner_buffer,
                                   off_x, off_y, rotation_deg=pad.rect_rotation)


@_area_composed
def add_pads_via_keepout(obstacles: GridObstacleMap, pads: list,
                         config: GridRouteConfig, extra_clearance: float = 0.0):
    """Stamp a VIA-ONLY keep-out (no track keep-out) around each pad, so the
    router won't DROP a via within clearance of it while tracks may still pass.

    Issue #241: the diff-pair obstacle map excludes BOTH pair nets, so a coupled
    pair's single-ended leg can't see the PARTNER net's pads and parks its
    layer-transition via on one (the /SYZYGY1.C2P_CLK leg via grazing C2P_CLK_N's
    J4.36 pad). Adding the partner pads as a via keep-out for the duration of leg
    routing makes the leg A* place that via clear of them, while the coupled trace
    still runs close. Ref-counted -> pair with remove_pads_via_keepout."""
    coord = GridCoord(config.grid_step)
    for pad in pads:
        cells = _pad_via_keepout_cells(pad, coord, config, extra_clearance)
        if cells is not None and len(cells):
            obstacles.add_blocked_vias_batch(np.ascontiguousarray(cells.astype(np.int32)))


@_area_composed
def remove_pads_via_keepout(obstacles: GridObstacleMap, pads: list,
                            config: GridRouteConfig, extra_clearance: float = 0.0):
    """Undo add_pads_via_keepout (decrements the ref-counted via keep-out)."""
    coord = GridCoord(config.grid_step)
    for pad in pads:
        cells = _pad_via_keepout_cells(pad, coord, config, extra_clearance)
        if cells is not None and len(cells):
            obstacles.remove_blocked_vias_batch(np.ascontiguousarray(cells.astype(np.int32)))


# ============================================================================
# Line/clearance geometry helpers
# ============================================================================

def check_line_clearance(obstacles: GridObstacleMap,
                         x1: float, y1: float,
                         x2: float, y2: float,
                         layer_idx: int,
                         config: GridRouteConfig) -> bool:
    """Check if a line segment from (x1,y1) to (x2,y2) is clear of track obstacles on the given layer.

    Uses fine sampling (half grid step) to ensure complete coverage.
    Returns True if the path is clear, False if any cell is blocked.
    """
    coord = GridCoord(config.grid_step)

    dx = x2 - x1
    dy = y2 - y1
    length = (dx * dx + dy * dy) ** 0.5

    if length < 0.001:
        # Point check only
        gx, gy = coord.to_grid(x1, y1)
        return not obstacles.is_blocked(gx, gy, layer_idx)

    # Normalize direction
    dir_x = dx / length
    dir_y = dy / length

    # Sample at half grid step for better coverage
    step = config.grid_step / 2
    checked = set()

    dist = 0.0
    while dist <= length:
        x = x1 + dir_x * dist
        y = y1 + dir_y * dist
        gx, gy = coord.to_grid(x, y)

        if (gx, gy) not in checked:
            checked.add((gx, gy))
            if obstacles.is_blocked(gx, gy, layer_idx):
                return False

        dist += step

    return True


def add_connector_region_via_blocking(obstacles: GridObstacleMap,
                                       center_x: float, center_y: float,
                                       dir_x: float, dir_y: float,
                                       setback_distance: float,
                                       spacing_mm: float,
                                       config: GridRouteConfig,
                                       debug: bool = False,
                                       cells_out: Optional[list] = None):
    """Block vias in the connector region between stub center and setback position.

    The connector region extends from the stub center in the stub direction
    to the setback distance plus margin. This region needs to remain clear
    for the angled connector segments that will be added after routing.
    Vias in this region cause DRC errors due to conflicts with the turn segments.

    Args:
        obstacles: The obstacle map to add via blocking to
        center_x, center_y: Center point between P and N stubs (in mm)
        dir_x, dir_y: Normalized direction from stubs toward route
        setback_distance: Distance from stub center to route start (in mm)
        spacing_mm: Half-spacing between P and N tracks (in mm)
        config: Routing configuration
        debug: If True, print debug info about blocked region
        cells_out: Optional list the blocked (gx, gy) cells are appended to,
            for a map built later that keeps the same region clear (a hybrid
            pair's leg map, `routing_context.build_diff_pair_leg_obstacles`)
    """
    coord = GridCoord(config.grid_step)

    # Block from stub center to setback + margin for via geometry
    # The margin accounts for via size and clearance requirements
    margin = config.via_size + config.clearance
    total_distance = setback_distance + margin

    # Corridor width should accommodate both P and N tracks plus clearance
    # The turn segments extend perpendicular to the stub direction
    corridor_half_width = spacing_mm + config.track_width / 2 + config.via_size / 2 + config.clearance

    # Perpendicular direction for corridor width
    perp_x = -dir_y
    perp_y = dir_x

    if debug:
        print(f"    Blocking corridor: center=({center_x:.2f},{center_y:.2f}), "
              f"dir=({dir_x:.2f},{dir_y:.2f}), dist={total_distance:.2f}mm, "
              f"half_width={corridor_half_width:.3f}mm")

    # Sample points along the connector region and block vias
    # Use half grid step for better coverage of diagonal corridors
    # (diagonal directions can miss grid cells when using full grid step)
    step = config.grid_step / 2
    dist = 0.0
    blocked_set = set()  # Track unique grid positions to avoid duplicates
    while dist <= total_distance:
        # Center of corridor at this distance
        cx = center_x + dir_x * dist
        cy = center_y + dir_y * dist

        # Block vias across the corridor width (also using half step for width)
        width_step = config.grid_step / 2
        width_steps = int(corridor_half_width / width_step) + 1
        for w in range(-width_steps, width_steps + 1):
            px = cx + perp_x * w * width_step
            py = cy + perp_y * w * width_step
            gx, gy = coord.to_grid(px, py)
            if (gx, gy) not in blocked_set:
                blocked_set.add((gx, gy))
                obstacles.add_blocked_via(gx, gy)
                if cells_out is not None:
                    cells_out.append((gx, gy))

        dist += step

    if debug:
        print(f"    Blocked {len(blocked_set)} via positions")


def get_net_bounds(pcb_data: PCBData, net_ids: List[int], padding: float = 5.0) -> Tuple[float, float, float, float]:
    """Get bounding box around all the nets' components.

    Returns (min_x, min_y, max_x, max_y) in mm.
    """
    xs = []
    ys = []

    for net_id in net_ids:
        pads = pcb_data.pads_by_net.get(net_id, [])
        segments = [s for s in pcb_data.segments if s.net_id == net_id]

        for pad in pads:
            xs.append(pad.global_x)
            ys.append(pad.global_y)

        for seg in segments:
            xs.extend([seg.start_x, seg.end_x])
            ys.extend([seg.start_y, seg.end_y])

    if not xs or not ys:
        return (0, 0, 100, 100)

    return (min(xs) - padding, min(ys) - padding, max(xs) + padding, max(ys) + padding)


def draw_exclusion_zones_debug(config: GridRouteConfig,
                                unrouted_stubs: List[Tuple[float, float]] = None) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Get exclusion zone outline lines for User.5 layer debugging.

    Returns line segments for:
    - Circles around stub proximity zones
    - Rectangles around BGA exclusion zones (inner and outer with proximity radius)

    Args:
        config: Routing configuration with exclusion zone settings
        unrouted_stubs: List of (x, y) or (x, y, layer) tuples for stub positions

    Returns:
        List of ((x1, y1), (x2, y2)) line segment tuples
    """
    import math

    lines = []

    # Draw BGA exclusion zone rectangles and proximity rectangles
    prox_radius = config.bga_proximity_radius
    for zone in config.bga_exclusion_zones:
        min_x, min_y, max_x, max_y = zone[:4]
        # Draw inner rectangle (BGA zone itself)
        corners = [
            (min_x, min_y), (max_x, min_y),
            (max_x, max_y), (min_x, max_y)
        ]
        for i in range(4):
            x1, y1 = corners[i]
            x2, y2 = corners[(i + 1) % 4]
            lines.append(((x1, y1), (x2, y2)))

        # Draw outer rectangle (BGA zone expanded by proximity radius)
        if prox_radius > 0:
            outer_corners = [
                (min_x - prox_radius, min_y - prox_radius),
                (max_x + prox_radius, min_y - prox_radius),
                (max_x + prox_radius, max_y + prox_radius),
                (min_x - prox_radius, max_y + prox_radius)
            ]
            for i in range(4):
                x1, y1 = outer_corners[i]
                x2, y2 = outer_corners[(i + 1) % 4]
                lines.append(((x1, y1), (x2, y2)))

    # Draw stub proximity circles
    if unrouted_stubs and config.stub_proximity_radius > 0:
        radius = config.stub_proximity_radius
        num_segments = 16  # Circle approximation segments

        for stub in unrouted_stubs:
            cx, cy = stub[0], stub[1]

            # Draw circle as connected line segments
            for i in range(num_segments):
                angle1 = 2 * math.pi * i / num_segments
                angle2 = 2 * math.pi * (i + 1) / num_segments
                x1 = cx + radius * math.cos(angle1)
                y1 = cy + radius * math.sin(angle1)
                x2 = cx + radius * math.cos(angle2)
                y2 = cy + radius * math.sin(angle2)
                lines.append(((x1, y1), (x2, y2)))

    return lines
