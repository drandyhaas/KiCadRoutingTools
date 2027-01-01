"""
Single-pad plane tap placement with fine-pitch parameter escalation.

Shared by repair_planes.py (per-pad repair pass, issue #99 -- run in-run by
route.py's #562 plane finalize) and the route-side rungs (#189 via-in-pad
unblock, net_rescue, phase-3 inflight copper). route_planes.py's fine-pitch
tap retry (#104) was deleted with the tap loop (#562); only
clamp_tap_via_to_edge is still imported there.

A "tap" is a stitching via near a pad plus an optional short trace from the
via to the pad on the pad's layer. The default route_planes parameters
(grid 0.1mm, clearance 0.25mm, track 0.3mm) cannot thread between the pads
of 0.4-0.65mm pitch QFN/LQFP parts; the proven fine parameters from the
castor_pollux stress run (grid 0.05mm, clearance 0.15mm, track <= 0.15mm)
recover those pads. The fine retry is scoped to a single pad: obstacle maps
are built on a small window around the pad so a fine grid stays cheap even
on large boards.
"""
from __future__ import annotations

import contextlib
import copy
import heapq
import math
import os
import dataclasses
import hashlib
import marshal
from collections import OrderedDict
from dataclasses import dataclass, replace, field
from typing import List, Dict, Optional, Tuple, Set

from kicad_parser import PCBData, Pad, Via, Segment, pad_is_plated_through
from routing_config import GridRouteConfig, GridCoord
from routing_utils import point_in_pad_rect
from geometry_utils import closest_point_on_segment
from mask_artwork import routing_keepouts
from plane_obstacle_builder import (
    build_via_obstacle_map,
    build_routing_obstacle_map,
    via_place_open,
    _smd_pad_reaches_layer,
)

# Fine-pitch detection thresholds and fine-tap escalation parameters are
# centralized in routing_defaults (issues #104/#226).
from routing_defaults import (
    FINE_PITCH_NEIGHBOR_DIST,
    FINE_PITCH_MIN_PAD_DIM,
    FINE_TAP_GRID_STEP,
    FINE_TAP_CLEARANCE_STEPS,
    FINE_TAP_SEARCH_RADIUS,
)
from list_nets import fab_floors
from design_rules import DesignRules

_DIST_TOL = 1e-3                  # mm - tolerance so exactly-0.65mm pitch qualifies

# Window half-size margin beyond the via search radius
_WINDOW_MARGIN = 3.0              # mm
_ITEM_MARGIN = 2.0                # mm - include items slightly outside the window


def pad_is_fine_pitch(pad: Pad, pcb_data: PCBData) -> bool:
    """Return True if a pad qualifies for the fine-parameter tap retry.

    A pad is fine-pitch when a neighboring pad of the same component is
    within FINE_PITCH_NEIGHBOR_DIST (center-to-center), or the pad's
    smaller dimension is below FINE_PITCH_MIN_PAD_DIM.
    """
    if min(pad.size_x, pad.size_y) < FINE_PITCH_MIN_PAD_DIM:
        return True
    footprint = pcb_data.footprints.get(pad.component_ref)
    if footprint is None:
        return False
    for other in footprint.pads:
        if other.pad_number == pad.pad_number:
            continue
        d = math.hypot(other.global_x - pad.global_x,
                       other.global_y - pad.global_y)
        if 0.0 < d <= FINE_PITCH_NEIGHBOR_DIST + _DIST_TOL:
            return True
    return False


def note_clearance_used(pcb_data: PCBData, clearance: float, net_id=None,
                        requested=None, site=None) -> None:
    """Record that a routing step used ``clearance`` mm of copper clearance, so
    the board's running minimum (``board_info.min_clearance_used``) tracks the
    tightest clearance any step actually routed to. Downstream the routers fold
    this into the .kicad_pro DRC floor and JSON_SUMMARY so check_drc grades at
    the true routed clearance rather than the looser nominal one.

    A DESCENT site also passes the net, the clearance it was asked for and its
    own name (#1160): the descent is then a ``clearance`` row in
    JSON_SUMMARY design_rules like every other narrowing, which is how the
    writeback tells a Default class lowered by a rescue from one lowered by
    the step's own request."""
    if clearance is None or clearance <= 0:
        return
    if net_id is not None and requested is not None:
        from fab_tiers import note_narrowing
        _net = (getattr(pcb_data, 'nets', None) or {}).get(net_id)
        note_narrowing(net_id, 'clearance', requested, clearance,
                       site or 'clearance descent',
                       net_name=getattr(_net, 'name', None))
    bi = pcb_data.board_info
    cur = getattr(bi, 'min_clearance_used', None)
    if cur is None or clearance < cur:
        bi.min_clearance_used = clearance
    # Bridge engine -> main (main holds a different PCBData): see clearance_ledger.
    import clearance_ledger
    clearance_ledger.record(clearance)


def _cap_move_within_pad(x0: float, y0: float, x1: float, y1: float,
                         pad: Pad) -> Tuple[float, float]:
    """Farthest point on the segment (x0,y0)->(x1,y1) still inside the pad
    copper. (x0,y0) is assumed in-pad; returns (x1,y1) when it too is in-pad,
    otherwise the in-pad boundary point (binary search)."""
    if point_in_pad_rect(x1, y1, pad, 1e-6):
        return x1, y1
    lo, hi = 0.0, 1.0
    for _ in range(24):
        mid = (lo + hi) / 2.0
        mx, my = x0 + (x1 - x0) * mid, y0 + (y1 - y0) * mid
        if point_in_pad_rect(mx, my, pad, 1e-6):
            lo = mid
        else:
            hi = mid
    return x0 + (x1 - x0) * lo, y0 + (y1 - y0) * lo


def clamp_tap_via_to_edge(via_pos: Tuple[float, float], pad: Pad,
                          pcb_data: PCBData, config: GridRouteConfig,
                          via_size: float) -> Tuple[Tuple[float, float], bool]:
    """Nudge an in-pad tap via toward the board interior so its copper clears
    the project's min_copper_edge_clearance (``config.board_edge_clearance``),
    capped to stay inside the pad copper so the via-in-pad connection holds.

    The grid-resolution board-edge keep-out in the via obstacle map blocks via
    CELLS, but a via-in-pad is placed at the pad's true (off-grid) centre, which
    can sit a fraction of a grid step closer to the edge than the blocked band
    and slip a #338-style copper_edge_clearance violation past the map. This
    float-exact clamp closes that gap, measuring against the REAL Edge.Cuts
    outline (the same geometry check_drc / the KiCad oracle use).

    Returns ``(new_pos, moved)``. Inert (returns ``via_pos, False``) when the
    project records no edge rule (``board_edge_clearance<=0``), when the via is
    not inside the pad (grid-aligned via sites already clear at the map's
    resolution), or when the via already clears the edge. For a pad whose OWN
    copper is inside the band (the board's own design, mirroring the #338
    in-band-pad reach exemption) it moves the via as far interior as the pad
    allows -- best effort -- and never fails the tap.
    """
    edge_clr = config.board_edge_clearance
    if not edge_clr or edge_clr <= 0:
        return via_pos, False
    # Only in-pad vias reach here off-grid; grid-aligned via sites clear the
    # map's edge band by construction, so leave them untouched.
    if not point_in_pad_rect(via_pos[0], via_pos[1], pad, 1e-6):
        return via_pos, False

    from check_drc import (board_edge_geometry, _point_to_rings_distance,
                           _point_on_board)
    bi = pcb_data.board_info
    required = edge_clr + via_size / 2.0
    rings, outer, cutouts = board_edge_geometry(bi)
    bb = getattr(bi, 'board_bounds', None)

    def edist(x: float, y: float) -> float:
        """Signed distance to the board edge: + inside, - off-board/in-cutout."""
        if rings:
            d = _point_to_rings_distance(x, y, rings)
            return d if _point_on_board(x, y, outer, cutouts) else -d
        if bb:
            return min(x - bb[0], bb[2] - x, y - bb[1], bb[3] - y)
        return float('inf')

    vx, vy = via_pos
    if edist(vx, vy) >= required:
        return via_pos, False

    # Walk along the gradient of the edge-distance field (toward the interior),
    # capping each step to stay inside the pad. Numeric gradient handles
    # rectangular and polygonal outlines uniformly; iterate so a corner (two
    # nearby edges) converges.
    h = 1e-3
    for _ in range(6):
        d0 = edist(vx, vy)
        if d0 >= required:
            break
        gx = (edist(vx + h, vy) - edist(vx - h, vy)) / (2.0 * h)
        gy = (edist(vx, vy + h) - edist(vx, vy - h)) / (2.0 * h)
        glen = math.hypot(gx, gy)
        if glen < 1e-9:
            break
        step = required - d0
        cx = vx + gx / glen * step
        cy = vy + gy / glen * step
        cx, cy = _cap_move_within_pad(vx, vy, cx, cy, pad)
        if abs(cx - vx) < 1e-9 and abs(cy - vy) < 1e-9:
            break  # pad boundary reached -- in-band pad, best effort
        vx, vy = cx, cy

    moved = abs(vx - via_pos[0]) > 1e-9 or abs(vy - via_pos[1]) > 1e-9
    return (vx, vy), moved


def _clearance_ladder(nominal: float, fab_floor: float, n_steps: int) -> List[float]:
    """Descending clearances from just below ``nominal`` down to ``fab_floor``
    (inclusive) in ``n_steps`` even steps. If ``nominal`` is already at/below the
    fab floor, the single ``min(nominal, fab_floor)`` value is returned. Replaces
    the old hard-coded 0.15 mm jump: the floor is the manufacturing limit, and the
    caller stops at the first clearance that routes so the loosest one wins (#226)."""
    floor = min(nominal, fab_floor)
    if nominal <= floor or n_steps < 1:
        return [round(floor, 4)]
    step = (nominal - floor) / n_steps
    return [round(nominal - step * i, 4) for i in range(1, n_steps + 1)]


def fab_floor_clearance_track(pcb_data: PCBData):
    """(clearance, track_width) manufacturing floor for this board's layer count."""
    n_layers = len(pcb_data.board_info.copper_layers) or 2
    floors = fab_floors(n_layers)
    return floors['clearance'], floors['track_width']


def fine_tap_configs(config: GridRouteConfig, pad: Pad, pcb_data: PCBData, pad_layer=None):
    """Yield progressively tighter tap configs for a fine-pitch pad: a finer grid
    and a narrowed track (floored at the fab track minimum), with the clearance
    stepped DOWN from the caller's value toward the fab clearance floor for the
    board's layer count. Never coarser/wider than the caller already uses. The via
    is NOT shrunk here -- the caller chooses the via, so fab-capability via gating
    lives in one place. Replaces the single hard-coded fine-parameter jump (#226).
    ``pad_layer``: the layer the tap is laid on, whose rules hold its width."""
    fab_clear, fab_track = fab_floor_clearance_track(pcb_data)
    fine_grid = min(config.grid_step, FINE_TAP_GRID_STEP)
    from fab_tiers import may_narrow, note_narrowing
    if not may_narrow():
        # --escalation off: the finer grid is the only retry; width and
        # clearance stay exactly what the caller asked for.
        yield replace(config, grid_step=fine_grid)
        return
    # Narrow the tap track to fit between fine-pitch pads, never below the fab
    # floor (raised to the board's own minimum under --escalation board).
    fab_track = config.track_floor(getattr(pad, 'net_id', 0) or 0, pad_layer, fab_track)  # #530
    # #530: the tap's clearance may step down only to the tapped net's own
    # floors (its class clearance for a non-Default net, .kicad_dru rules).
    try:
        fab_clear = max(fab_clear, config.rule_floors(getattr(pad, 'net_id', 0) or 0)
                        .get('clearance', 0.0))
    except Exception:                                          # noqa: BLE001
        pass
    fine_track = max(fab_track, min(min(pad.size_x, pad.size_y), config.track_width))
    # #1033: the requested width is the NET's (a power net asked for its
    # --power-nets-widths), not the call's signal width -- measured against
    # track_width, a 0.3 power tap delivered at 0.127 recorded nothing.
    _tap_net = getattr(pad, 'net_id', 0) or 0
    try:
        _req_w = max(config.track_width,
                     config.get_net_track_width(_tap_net, pad_layer or config.layers[0]))
    except Exception:                                          # noqa: BLE001
        _req_w = config.track_width
    note_narrowing(getattr(pad, 'net_id', None), 'track_width', _req_w,
                   fine_track, 'fine-pitch tap')
    for clearance in _clearance_ladder(config.clearance, fab_clear, FINE_TAP_CLEARANCE_STEPS):
        yield replace(config, grid_step=fine_grid, clearance=clearance,
                      track_width=fine_track)


def _segment_overlaps_window(seg: Segment, min_x: float, min_y: float,
                             max_x: float, max_y: float) -> bool:
    r = seg.width / 2
    return not (max(seg.start_x, seg.end_x) + r < min_x or
                min(seg.start_x, seg.end_x) - r > max_x or
                max(seg.start_y, seg.end_y) + r < min_y or
                min(seg.start_y, seg.end_y) - r > max_y)


def _polygon_overlaps_window(points, min_x, min_y, max_x, max_y) -> bool:
    if not points:
        return False
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return not (max(xs) < min_x or min(xs) > max_x or
                max(ys) < min_y or min(ys) > max_y)


# --- Spatial index for make_local_window (speedup 3) ---------------------------
# make_local_window filters every board segment/via/pad to a small window around
# one pad. Doing that as an O(all-board) scan per call is fine once, but the
# plane-repair sweep and the via-in-pad escape call it for many pads; a coarse
# bucket index makes each window query O(window) instead of O(board). The index
# is cached on pcb_data and rebuilt only when the copper count changes, so it is
# correct as routing adds/removes copper (the signature catches every mutation
# that changes a count) while being reused across the many static-copper queries
# of the repair sweep.
_TAP_INDEX_CELL = 8.0  # mm bucket size


def _filled_ring_bbox(seg):
    """The bounding box of the FILLED shape `seg` traces (`graphic_ring`,
    #1181), or None for any other segment."""
    ring = getattr(seg, 'graphic_ring', None)
    if not ring or len(ring) < 3:
        return None
    xs = [p[0] for p in ring]
    ys = [p[1] for p in ring]
    return (min(xs), min(ys), max(xs), max(ys))


def _cells_for_bbox(min_x, min_y, max_x, max_y):
    cell = _TAP_INDEX_CELL
    cx0, cy0 = int(math.floor(min_x / cell)), int(math.floor(min_y / cell))
    cx1, cy1 = int(math.floor(max_x / cell)), int(math.floor(max_y / cell))
    for cx in range(cx0, cx1 + 1):
        for cy in range(cy0, cy1 + 1):
            yield (cx, cy)


def _seg_index_cells(s):
    """The index cells segment `s` is filed under."""
    r = s.width / 2
    bb = (min(s.start_x, s.end_x) - r, min(s.start_y, s.end_y) - r,
          max(s.start_x, s.end_x) + r, max(s.start_y, s.end_y) + r)
    ring_bb = _filled_ring_bbox(s)
    if ring_bb is not None:
        # #1545: a filled shape's edge is found by every window its
        # interior reaches (see make_local_window).
        bb = (min(bb[0], ring_bb[0]), min(bb[1], ring_bb[1]),
              max(bb[2], ring_bb[2]), max(bb[3], ring_bb[3]))
    return _cells_for_bbox(*bb)


def _tap_art_buckets(pcb_data: PCBData, art):
    """The cell -> segments map of the board's copper ART (`art`, its graphic
    segments in board order): input graphics no pass moves or edits (#337),
    so it is built once and kept while the same objects stand in the same
    order. A board with tens of thousands of art segments (a strip-array
    detector board: 89k, 7,564 filled shapes) rebuilt them all at every copper
    change: 236 rebuilds, 616 s of one route step."""
    key = tuple(map(id, art))
    memo = getattr(pcb_data, '_tap_art_index', None)
    if memo is not None and memo[0] == key:
        return memo[1]
    art_b: Dict[Tuple[int, int], list] = {}
    for s in art:
        for k in _seg_index_cells(s):
            art_b.setdefault(k, []).append(s)
    # the memo holds the segments, so their ids cannot be reused while it lives
    pcb_data._tap_art_index = (key, art_b, art)
    return art_b


class _SplitSegBuckets:
    """A cell -> segments map kept as two -- the art's (`_tap_art_buckets`)
    and every other segment's -- and read as one: a cell's list is both maps'
    rows merged in board list order, which is exactly the list one map built
    over every segment held."""
    __slots__ = ('art', 'rest', 'segs', '_pos', '_merged')

    def __init__(self, art, rest, segs):
        self.art, self.rest, self.segs = art, rest, segs
        self._pos = None
        self._merged = {}

    def get(self, k, default=()):
        m = self._merged.get(k)
        if m is not None:
            return m
        a, b = self.art.get(k), self.rest.get(k)
        if not a and not b:
            return default
        if not b:
            m = a
        elif not a:
            m = b
        else:
            if self._pos is None:
                self._pos = {id(s): i for i, s in enumerate(self.segs)}
            pos = self._pos
            m = list(heapq.merge(a, b, key=lambda s: pos[id(s)]))
        self._merged[k] = m
        return m


def _build_tap_spatial_index(pcb_data: PCBData):
    return _tap_index_build(pcb_data)[0]


def _seg_index_key(s):
    """What a segment is filed under the index by: itself (its id) and the
    values `_seg_index_cells` reads."""
    return (id(s), s.start_x, s.start_y, s.end_x, s.end_y, s.width,
            getattr(s, 'graphic_ring', None))


def _via_index_key(v):
    return (id(v), v.x, v.y, v.size)


def _via_index_cells(v):
    r = v.size
    return _cells_for_bbox(v.x - r, v.y - r, v.x + r, v.y + r)


def _pads_index_key(pcb_data):
    return tuple((nid, tuple((id(p), p.global_x, p.global_y, p.size_x, p.size_y)
                             for p in pads))
                 for nid, pads in pcb_data.pads_by_net.items())


def _pad_buckets(pcb_data):
    pad_b: Dict[Tuple[int, int], list] = {}
    for nid, pads in pcb_data.pads_by_net.items():
        for p in pads:
            entry = (nid, p)  # ONE tuple per pad, shared across its cells, so
            hw = max(p.size_x, p.size_y)  # _query_bucket's id()-dedup works
            for k in _cells_for_bbox(p.global_x - hw, p.global_y - hw,
                                     p.global_x + hw, p.global_y + hw):
                pad_b.setdefault(k, []).append(entry)
    return pad_b


class _TapIndexState:
    """What one tap index was built from, for `_tap_index_update`: the board's
    segment list (by id), the art buckets, the other segments' and the vias'
    buckets with the rows filed (objects, held so their ids stay unique, and
    their index keys), and the pads' key."""
    __slots__ = ('seg_ids', 'art_b', 'rest_b', 'rest', 'rest_keys', 'via_b',
                 'vias', 'via_keys', 'pad_b', 'pad_key')


def _tap_index_build(pcb_data: PCBData):
    """(index, state): the index from nothing."""
    segs = pcb_data.segments
    art = [s for s in segs if getattr(s, 'graphic', False)]
    rest = [s for s in segs if not getattr(s, 'graphic', False)]
    rest_b: Dict[Tuple[int, int], list] = {}
    for s in rest:
        for k in _seg_index_cells(s):
            rest_b.setdefault(k, []).append(s)
    art_b = _tap_art_buckets(pcb_data, art) if art else None
    seg_b = _SplitSegBuckets(art_b, rest_b, segs) if art else rest_b
    vias = list(pcb_data.vias)
    via_b: Dict[Tuple[int, int], list] = {}
    for v in vias:
        for k in _via_index_cells(v):
            via_b.setdefault(k, []).append(v)
    pad_b = _pad_buckets(pcb_data)
    st = _TapIndexState()
    st.seg_ids = list(map(id, segs))
    st.art_b, st.rest_b, st.rest = art_b, rest_b, rest
    st.rest_keys = [_seg_index_key(s) for s in rest]
    st.via_b, st.vias = via_b, vias
    st.via_keys = [_via_index_key(v) for v in vias]
    st.pad_b, st.pad_key = pad_b, _pads_index_key(pcb_data)
    return (seg_b, via_b, pad_b), st


def _appended(old_ids, objs):
    """The objects of ``objs`` after the ones ``old_ids`` lists, when ``objs``
    starts with those very objects in that order; None when it does not."""
    n = len(old_ids)
    if len(objs) < n or list(map(id, objs[:n])) != old_ids:
        return None
    return objs[n:]


def _buckets_appended(old_b, came, cells_of):
    """``old_b`` with the rows ``came`` put at the end of their cells, in
    order: the buckets a build over the old rows and then these makes.
    ``old_b`` and its lists are not changed."""
    b = dict(old_b)
    copied = set()
    for o in came:
        for k in cells_of(o):
            lst = b.get(k)
            if lst is None:
                b[k] = [o]
                copied.add(k)
            else:
                if k not in copied:
                    lst = b[k] = list(lst)
                    copied.add(k)
                lst.append(o)
    return b


def _tap_index_update(pcb_data: PCBData, st: _TapIndexState):
    """(index, state) for the board's copper now, from the state of an index
    built earlier, or None when it cannot be had that way: when the board's
    segments and vias are not the ones indexed, in order, with new ones after
    them (a tap laid), when a new segment is art, or when an indexed track or
    via no longer has the values it was filed by (an edit in place). The art
    is then the art indexed (input graphics no pass moves, #337, held by
    `_tap_art_buckets` on the same terms), every other row is filed where a
    build files it, and the new rows come last in each cell as they come last
    in the lists: the index a build makes."""
    segs, vias = pcb_data.segments, pcb_data.vias
    tail = _appended(st.seg_ids, segs)
    if tail is None or any(getattr(s, 'graphic', False) for s in tail):
        return None
    vtail = _appended([id(v) for v in st.vias], vias)
    if vtail is None:
        return None
    rest = st.rest + tail
    rest_keys = [_seg_index_key(s) for s in rest]
    if rest_keys[:len(st.rest_keys)] != st.rest_keys:
        return None
    via_keys = [_via_index_key(v) for v in vias]
    if via_keys[:len(st.via_keys)] != st.via_keys:
        return None
    rest_b = _buckets_appended(st.rest_b, tail, _seg_index_cells)
    via_b = _buckets_appended(st.via_b, vtail, _via_index_cells)
    pad_key = _pads_index_key(pcb_data)
    pad_b = st.pad_b if pad_key == st.pad_key else _pad_buckets(pcb_data)
    seg_b = (_SplitSegBuckets(st.art_b, rest_b, segs) if st.art_b is not None
             else rest_b)
    nst = _TapIndexState()
    nst.seg_ids = st.seg_ids + [id(s) for s in tail]
    nst.art_b, nst.rest_b, nst.rest, nst.rest_keys = st.art_b, rest_b, rest, rest_keys
    nst.via_b, nst.vias, nst.via_keys = via_b, list(vias), via_keys
    nst.pad_b, nst.pad_key = pad_b, pad_key
    return (seg_b, via_b, pad_b), nst


def _tap_spatial_index(pcb_data: PCBData):
    # #803: the signature must be CONTENT-sensitive, not count-only.
    #
    # Counts alone are safe only while copper is exclusively ADDED -- then the
    # lengths strictly increase and every mutation changes the signature. Any
    # pass that REMOVES copper breaks that: the in-loop stub-debris trim, and
    # rip_up_net/restore_net cycles. Remove k items, add k others, and the
    # counts return to a cached value with completely different content, so
    # this returns a STALE index. make_local_window builds the rescue/tap
    # window FROM this index, so the window silently omits copper that exists
    # -- and the rescue then drops a fab-ladder via straight through a foreign
    # track. Measured on glasgow_revC: a /~{ALERT} rescue via (0.30/0.15, the
    # fine rung) landed on /RD's B.Cu track, 0.100mm centre-to-axis against a
    # 0.250mm touch distance. The working obstacle map was CORRECT throughout
    # -- the rescue never consults it, which is why every ref-count audit of
    # that map came back clean.
    #
    # Summing id()s is O(n) per call, but building the index is O(n) too and
    # this only replaces a hit that was silently wrong. Identity of the list
    # objects is included so a REBIND is caught even if the contents' ids
    # happen to sum the same.
    segs, vias = pcb_data.segments, pcb_data.vias
    sig = (len(segs), len(vias),
           sum(map(len, pcb_data.pads_by_net.values())),
           id(segs), id(vias),
           sum(map(id, segs)), sum(map(id, vias)))
    cached = getattr(pcb_data, '_tap_spatial_index_cache', None)
    if cached is not None and cached[0] == sig:
        return cached[1]
    # The copper changed: bring the last index up to it where the change is
    # rows taken out and rows put after (a tap laid, a net ripped), the
    # index a build makes, else build it.
    got = (_tap_index_update(pcb_data, cached[2])
           if cached is not None and len(cached) > 2 else None)
    idx, st = got if got is not None else _tap_index_build(pcb_data)
    pcb_data._tap_spatial_index_cache = (sig, idx, st)
    return idx


def _query_bucket(bucket, min_x, min_y, max_x, max_y):
    seen = set()
    out = []
    for k in _cells_for_bbox(min_x, min_y, max_x, max_y):
        for item in bucket.get(k, ()):
            i = id(item)
            if i not in seen:
                seen.add(i)
                out.append(item)
    return out


def make_local_window(pcb_data: PCBData, cx: float, cy: float,
                      half_size: float, half_y: Optional[float] = None) -> PCBData:
    """Build a shallow PCBData copy restricted to a square window around (cx, cy).

    Used so per-pad obstacle maps (especially at fine grid steps) only pay for
    geometry near the pad instead of the whole board. The window's bounds are
    installed as board_bounds, so the obstacle builders treat the window edge
    as a board edge - callers must keep the via search radius comfortably
    inside half_size. `half_y` makes it a rectangle: `half_size` across x,
    `half_y` across y.
    """
    bb = pcb_data.board_info.board_bounds
    hy = half_size if half_y is None else half_y
    min_x, min_y = cx - half_size, cy - hy
    max_x, max_y = cx + half_size, cy + hy
    if bb:
        min_x = max(min_x, bb[0])
        min_y = max(min_y, bb[1])
        max_x = min(max_x, bb[2])
        max_y = min(max_y, bb[3])

    m = _ITEM_MARGIN
    wmin_x, wmin_y, wmax_x, wmax_y = min_x - m, min_y - m, max_x + m, max_y + m

    def in_window(x: float, y: float, reach: float = 0.0) -> bool:
        return (wmin_x - reach <= x <= wmax_x + reach and
                wmin_y - reach <= y <= wmax_y + reach)

    # Query the cached spatial index for candidates whose bbox overlaps the
    # window, then apply the same precise filters (speedup 3). Falls back to the
    # full board only via the index, which is built from the full board, so the
    # result is identical to the old O(board) scan.
    seg_b, via_b, pad_b = _tap_spatial_index(pcb_data)
    pcb_data.overlaid_pads(0)       # (read once, off the board: every window has it from there)
    routing_keepouts(pcb_data)      # (likewise the artwork in its mask: read by each window anew, off the board's file, it was
                                    # most of the time a window's map took)
    if getattr(pcb_data, '_own_copper_shut', None) is None:
        from check_drc import own_copper_shut
        own_copper_shut(pcb_data)   # (likewise)
    local = copy.copy(pcb_data)
    local.vias = [v for v in _query_bucket(via_b, wmin_x, wmin_y, wmax_x, wmax_y)
                  if in_window(v.x, v.y, v.size)]
    # A FILLED shape the window reaches comes whole (#1545): its interior is
    # copper (#1181), and the obstacle builders find a shape by its perimeter
    # segments, which can all lie outside a window inside the shape.
    _ring_hit: Dict[tuple, bool] = {}

    def _keep(s):
        if _segment_overlaps_window(s, wmin_x, wmin_y, wmax_x, wmax_y):
            return True
        ring = getattr(s, 'graphic_ring', None)
        if not ring or len(ring) < 3:
            return False
        hit = _ring_hit.get(ring)
        if hit is None:
            hit = _ring_hit[ring] = _polygon_overlaps_window(
                ring, wmin_x, wmin_y, wmax_x, wmax_y)
        return hit
    local.segments = [s for s in _query_bucket(seg_b, wmin_x, wmin_y, wmax_x, wmax_y)
                      if _keep(s)]
    pads_by_net: Dict[int, List[Pad]] = {}
    for nid, p in _query_bucket(pad_b, wmin_x, wmin_y, wmax_x, wmax_y):
        if in_window(p.global_x, p.global_y, max(p.size_x, p.size_y)):
            pads_by_net.setdefault(nid, []).append(p)
    local.pads_by_net = pads_by_net
    # #665: a shallow copy SHARES the parent's derived-geometry caches; the
    # window rebinds pads/segments/vias/board_info, so any cache the window
    # rebuilds must live on ITS OWN attribute or it poisons the parent (the
    # pad-array cache did exactly that -- 24 through-pad DRC violations).
    # The pad/seg/via caches are signature-versioned now; drop the rest of
    # the geometry-derived caches so the window rebuilds them locally.
    # `_foreign_seg_arr_trust` rides along, though it is not a cache but a
    # CALLER's promise (smooth_octolinear_chains) that it drops the seg cache
    # itself at every splice of its own. The window is a DIFFERENT object with
    # rebound segments, so it inherits no such promise and must re-earn the
    # #803 digest.
    for _cattr in ('_foreign_pad_arr_cache', '_foreign_seg_arr_cache',
                   '_foreign_seg_arr_trust', '_foreign_seg_arr_fixed', '_foreign_seg_arr_pin',
                   '_foreign_via_arr_cache', '_foreign_hole_cap_cache',
                   '_edge_columns_cache',
                   '_cutout_mask_cache', '_tap_spatial_index_cache',
                   '_net_tie_lift', '_attach_pts_memo', '_tap_map_cache',
                   # the keep-outs' cells: the window's are clipped to it, so
                   # kept on the board they stayed there after the window
                   '_net_keepout_cells'):
        if _cattr in local.__dict__:
            del local.__dict__[_cattr]

    board_info = copy.copy(pcb_data.board_info)
    board_info.board_bounds = (min_x, min_y, max_x, max_y)
    # Real board bounds: a window side strictly inside them is synthetic, and
    # on a polygonal board (whose outline the window keeps) the track edge
    # band fences exactly those sides (_add_board_edge_track_obstacles).
    board_info.parent_board_bounds = (getattr(pcb_data.board_info,
                                              'parent_board_bounds', None)
                                      or bb)
    # A rectangular board's outline is no longer rectangular W.R.T. the window's
    # clamped bounds, so the edge-blocking rectangularity test would send the
    # WINDOW build down the polygon path while the whole-board map uses the
    # integer rect band. At a row EXACTLY at the edge clearance the two paths
    # break the float tie differently (one-cell disagreement), making window
    # maps inconsistent with the shared map (TAP_MAP_VERIFY, #309 hunt). Drop
    # the outline from the window copy for genuinely rectangular boards so both
    # builds use the same rect-band semantics; polygonal boards keep the
    # outline and use the polygon path in both builds.
    from plane_obstacle_builder import _is_rectangular_outline
    if (bb and pcb_data.board_info.board_outline
            and len(getattr(pcb_data.board_info, 'board_outlines', None) or []) <= 1
            and _is_rectangular_outline(pcb_data.board_info.board_outline, bb)):
        board_info.board_outline = []
        board_info.board_outlines = []
    board_info.board_cutouts = [
        c for c in pcb_data.board_info.board_cutouts
        if _polygon_overlaps_window(c, wmin_x, wmin_y, wmax_x, wmax_y)
    ]
    keepouts = getattr(pcb_data.board_info, 'keepouts', None)
    if keepouts:
        board_info.keepouts = [
            k for k in keepouts
            if _polygon_overlaps_window(k.get('polygon') or [],
                                        wmin_x, wmin_y, wmax_x, wmax_y)
        ]
    local.board_info = board_info
    if getattr(pcb_data, 'keepout_zones', None):
        local.keepout_zones = [
            z for z in pcb_data.keepout_zones
            if _polygon_overlaps_window(z.points, wmin_x, wmin_y, wmax_x, wmax_y)
        ]
    return local


# Tap window-map memo. try_tap_pad builds a via map and a routing map for a
# window around every pad it tries, and the ladder (escalation steps, retries,
# rounds over pending pads) rebuilds the same window with the same inputs again
# and again: on watchy ~75% of the window builds repeat an earlier identical
# input. The memo keys a build on everything the builders read from the
# window -- copper values, pad identity and placement, board_info, the other
# window attributes -- plus config, net and arguments, and hands back a clone
# of the stored map, so callers may mutate the result (corridor ghosts do).
# KRT_TAP_MAP_CACHE sets the number of maps kept (0 disables the memo).
# Default 16, not 96: every kept entry is a full cloned obstacle map held for
# the rest of the run, and the repeats are temporally local (ladder retries
# rebuild the same window back-to-back), so a small LRU keeps ~96% of the
# hits (watchy: 3348 builds at 16 vs 3204 at 96 over 6844 memo calls) while
# holding ~1/6 of the clones. Measured peak RSS (wait4, interleaved):
# esp_prog 220MB@96 -> 200MB@16, watchy 439MB@96 -> 398MB@16.
_TAP_MAP_CACHE_SIZE = int(os.environ.get('KRT_TAP_MAP_CACHE', '16'))
_SCALARS = (int, float, str, bool, type(None))


# The config part of a memo key. repr(config) is megabytes of text on a board
# with many keep-outs, nearly all of it rules.net_keepouts. The key is the same
# per-field reprs (so equal keys still mean equal reprs), except that the
# keep-out list's goes in as its digest, kept against a fingerprint of the
# list: marshal walks it ~10x faster than repr and yields different bytes for
# any edit, a nested in-place one included (a polygon point, an appended
# keep-out). A frozen set -- the nets a keep-out binds -- is told by identity:
# it cannot be edited, and the memo holds those it saw, so no other has theirs.
# (Walked, hundreds of keep-outs of hundreds of nets each were 14 MB a key, a
# tenth of a second.) Equal content can fingerprint differently (other sets,
# another order); that only costs one more repr.
_KEEPOUTS_REPR: tuple = (b'', '', ())


def _keepouts_repr(ko) -> str:
    global _KEEPOUTS_REPR
    if not ko:
        return repr(ko)
    frozen: list = []

    def told(v):
        if type(v) is not frozenset:
            return v
        frozen.append(v)
        return 'frozenset', id(v)
    try:
        fp = marshal.dumps([{n: told(v) for n, v in k.items()} if type(k) is dict else k for k in ko], 2)
    except ValueError:              # a value marshal cannot take: no memo
        return repr(ko)
    if _KEEPOUTS_REPR[0] != fp:
        _KEEPOUTS_REPR = (fp, hashlib.blake2b(repr(ko).encode('utf-8', 'surrogatepass'),
                                              digest_size=20).hexdigest(), frozen)
    return _KEEPOUTS_REPR[1]


def _fields_key(obj, special) -> tuple:
    out = [type(obj).__qualname__]
    for f in dataclasses.fields(obj):
        if not f.repr:
            continue
        v = getattr(obj, f.name)
        fn = special.get(f.name)
        out.append((f.name, fn(v) if fn is not None else repr(v)))
    return tuple(out)


def _config_key(config):
    rules = getattr(config, 'rules', None)
    if type(config) is not GridRouteConfig or type(rules) is not DesignRules:
        return repr(config)
    # (a net's or a pair's own settings hold the run's: written out, 15 MB of a large board's keep-outs a key)
    return _fields_key(config, {'rules': _rules_key, 'run_config': _config_key})


def _rules_key(rules):
    return _fields_key(rules, {'net_keepouts': _keepouts_repr})


def _attr_key(v, parent_v, refs):
    """Key for one window attribute. A value the window shares with the parent
    board keys on identity and size; a list the window rebuilt (filtered) keys
    on its elements' identities, held alive in refs so ids stay unique."""
    if isinstance(v, _SCALARS):
        return v
    if isinstance(v, tuple):
        try:
            hash(v)
            return v
        except TypeError:
            pass
    refs.append(v)
    if v is parent_v or not isinstance(v, (list, tuple)):
        return ('id', id(v), len(v) if hasattr(v, '__len__') else None)
    refs.extend(v)
    return ('elems', tuple(map(id, v)))


def _tap_window_key(local: PCBData, parent: PCBData):
    """Exact-input key of a tap window, as (key, refs). Segments and vias key on
    values (in order), so fresh extra copper with equal values hits too."""
    refs: list = []
    segs = tuple(
        (s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, s.net_id,
         s.graphic, s.locked, s.owner_ref, s.drawn_width,
         id(getattr(s, 'graphic_ring', None)))
        for s in local.segments)
    refs.extend(getattr(s, 'graphic_ring', None) for s in local.segments)
    vias = tuple(
        (v.x, v.y, v.size, v.drill, tuple(v.layers or ()), v.net_id, v.free, v.locked)
        for v in local.vias)
    pads = []
    for nid, plist in local.pads_by_net.items():
        refs.extend(plist)
        pads.append((nid, tuple(
            (id(p), p.net_id, p.global_x, p.global_y, p.size_x, p.size_y,
             p.rotation) for p in plist)))
    bi, pbi = local.board_info, parent.board_info
    bkey = tuple((k, _attr_key(v, getattr(pbi, k, None), refs))
                 for k, v in sorted(vars(bi).items()))
    pvars = vars(parent)
    rest = tuple((k, _attr_key(v, pvars.get(k), refs))
                 for k, v in sorted(vars(local).items())
                 if not k.startswith('_')
                 and k not in ('segments', 'vias', 'pads_by_net', 'board_info'))
    # In-place edits the identities above cannot see: a keep-out rule area
    # changed where it stands in the list.
    # ... a board cutout's vertices moved, or a sense branch's fields changed.
    from net_rescue import _branches_digest, _value_digest
    kov = (_keepouts_value(bi),
           _value_digest(getattr(bi, 'board_cutouts', None) or None, refs),
           _branches_digest(getattr(local, 'sense_branches', None), refs))
    return (segs, vias, tuple(pads), bkey, rest, kov), refs


def _keepouts_value(board_info):
    """board_info.keepouts by content (a digest), or the list itself where it
    cannot be digested (it then compares by value in the key)."""
    ko = getattr(board_info, 'keepouts', None)
    if not ko:
        return None
    try:
        return hashlib.blake2b(marshal.dumps(ko, 2), digest_size=20).digest()
    except ValueError:
        return repr(ko)


def _read_beside(local: PCBData, config) -> tuple:
    """What a map of the window `local` reads that neither the window nor the
    config holds: the copper-to-hole floor, off the project file (or the live
    design settings) -- a writeback changes it under an unchanged board --, and
    the mask default a board with mask_keepouts unset falls back to."""
    from obstacle_map import resolve_hole_clearance
    import routing_defaults
    return resolve_hole_clearance(local, config), routing_defaults.MASK_KEEPOUTS


def _memo_window_build(parent: PCBData, builder, wkey, local: PCBData, config,
                       net_id: int, *args, **kwargs):
    """builder(local, config, net_id, *args, **kwargs), memoized on the parent
    board by the window key from _tap_window_key. Returns a fresh clone."""
    if _TAP_MAP_CACHE_SIZE <= 0 or wkey is None:
        return builder(local, config, net_id, *args, **kwargs)
    cache = parent.__dict__.get('_tap_map_cache')
    if cache is None:
        cache = parent.__dict__['_tap_map_cache'] = OrderedDict()
    key = (builder.__name__, wkey[0], _config_key(config), net_id, args,
           tuple(sorted(kwargs.items())), *_read_beside(local, config))
    hit = cache.get(key)
    if hit is not None:
        cache.move_to_end(key)
        return hit[0].clone()
    m = builder(local, config, net_id, *args, **kwargs)
    cache[key] = (m.clone(), wkey[1])
    if len(cache) > _TAP_MAP_CACHE_SIZE:
        cache.popitem(last=False)
    return m


# --- In-flight copper registry (issue #310) ------------------------------------
# Phase-3 tap rip-up retries stamp their tap copper into the WORKING obstacle
# map while the ripped victims re-route, and only commit it to pcb_data
# afterwards (phase3_routing). During that window the copper is invisible to
# anything that rebuilds obstacles from pcb_data - in particular the #189
# via-in-pad unblock, whose local via map let a fab-floor via drill straight
# through a pending foreign track (snapdragon ETH_ISOLATEB via on PCIE1_WAKE_N
# In2.Cu, #308/#310). Producers push the pending copper here for the window's
# duration; try_tap_pad callers merge it via extra_vias/extra_segments so via
# placement sees the same copper the A* does.

def push_inflight_copper(pcb_data: PCBData, segments, vias):
    """Register copper that is stamped in the working obstacle map but not yet
    in pcb_data. Returns a token for pop_inflight_copper. Nestable (rip-up
    cascades push their own windows)."""
    entry = (list(segments), list(vias))
    stack = getattr(pcb_data, '_inflight_copper', None)
    if stack is None:
        stack = []
        pcb_data._inflight_copper = stack
    stack.append(entry)
    return entry


def pop_inflight_copper(pcb_data: PCBData, entry) -> None:
    """Unregister a push_inflight_copper window (copper was committed to
    pcb_data or removed from the obstacle map)."""
    stack = getattr(pcb_data, '_inflight_copper', None)
    if not stack:
        return
    for i in range(len(stack) - 1, -1, -1):
        if stack[i] is entry:
            del stack[i]
            return


def copper_with_inflight(pcb_data: PCBData):
    """(segments, vias) of the board plus every in-flight window, for a check
    that walks the copper lists itself. The board's own lists (not copies)
    when no window is open; read-only either way."""
    stack = getattr(pcb_data, '_inflight_copper', None)
    if not stack:
        return pcb_data.segments, pcb_data.vias
    segments, vias = list(pcb_data.segments), list(pcb_data.vias)
    for _segs, _vias in stack:
        segments.extend(_segs)
        vias.extend(_vias)
    return segments, vias


@contextlib.contextmanager
def inflight_on_board(pcb_data: PCBData, net_id: int):
    """pcb_data with the in-flight copper of every net but `net_id` on it, for
    checks that read the board and take no extra copper. It comes off again on
    exit, by identity; copper the block itself laid stays."""
    segs, vias = ([o for entry in getattr(pcb_data, '_inflight_copper', None) or () for o in entry[k]
                   if o.net_id != net_id] for k in (0, 1))
    if not segs and not vias:
        yield
        return
    have = {id(o) for o in (*pcb_data.segments, *pcb_data.vias)}
    segs, vias = ([o for o in its if id(o) not in have] for its in (segs, vias))
    guests = {id(o) for o in (*segs, *vias)}
    pcb_data.segments.extend(segs)
    pcb_data.vias.extend(vias)
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    try:
        yield
    finally:
        pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in guests]
        pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in guests]
        pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1


def inflight_copper_dicts(pcb_data: PCBData):
    """All currently in-flight copper as (extra_vias, extra_segments) dict
    lists in try_tap_pad's format; (None, None) when no window is open."""
    stack = getattr(pcb_data, '_inflight_copper', None)
    if not stack:
        return None, None
    extra_vias, extra_segments = [], []
    for segments, vias in stack:
        for v in vias:
            extra_vias.append({'x': v.x, 'y': v.y, 'size': v.size,
                               'drill': v.drill, 'layers': list(v.layers),
                               'net_id': v.net_id,
                               'via_type': getattr(v, 'via_type', 'through')})
        for s in segments:
            extra_segments.append({'start': (s.start_x, s.start_y),
                                   'end': (s.end_x, s.end_y),
                                   'width': s.width, 'layer': s.layer,
                                   'net_id': s.net_id})
    return (extra_vias or None), (extra_segments or None)


# --- Cross-pad via-obstacle-map reuse (issue #263) -----------------------------
# In a plane-repair net-pass every tapped pad excludes the SAME plane net, so
# build_via_obstacle_map yields an identical map for every pad at a given
# parameter set (only other-net copper blocks vias, and the grid is absolute).
# Rebuilding a ~15k-segment window map per pad (~0.29s x hundreds of taps on
# daisho) dominated the repair pass; instead build the map ONCE on the whole
# board per parameter set and reuse it across pads, applying copper changes
# incrementally. Query results are identical: within the via search radius the
# window map and the whole-board map block the same cells (the window pulls in
# every item whose keep-out can reach the search area, and the window-edge band
# sits beyond the search radius) -- asserted per tap under TAP_MAP_VERIFY=1.
_TAP_MAP_VERIFY = os.environ.get('TAP_MAP_VERIFY') == '1'


class SharedViaMaps:
    """Whole-board via-placement obstacle maps shared across the pads of one
    plane-net repair pass, keyed by the config fields the via map depends on.

    Correctness invariants:
    - Maps are refcounted (issue #208): every incremental add/remove must stamp
      the exact cell multiset build_via_obstacle_map stamps for that copper.
      Every update delegates to obstacle_cache.precompute_via_placement_
      obstacles, the builder's verified mirror (tests/test_plane_via_map_sync.py).
    - Every cached map holds the stamps of exactly the copper in ``_held``
      (the board's track and via objects as they stood at the last update;
      plus ``_kept``, below). An update is a DIFF of the board against
      ``_held`` by object: the stamps of the copper that left come off,
      computed from the very objects that were stamped, and the copper that
      came on is stamped. So a stamp is only ever taken off copper the maps
      hold, and copper laid without a notice is taken in at the next update
      or get() (#2131). The old count-only bookkeeping took a ripped net's
      stamps off from the copper it had on the board NOW: a net routed again
      without a notice and then ripped a second time had cells taken off the
      maps that they never held, which opened via sites on the locked tracks
      and other nets' pads round it; and the stamps of the net's graphic
      copper, which a rip leaves on the board, came off with the rest.
    - The notices (note_pass_copper, note_net_ripped + resync, note_net_
      restored) say WHEN to update; what changed is read off the board.
      Copper EDITED IN PLACE is not seen by an object diff: whoever does that
      (a transaction undone in place) calls drop_maps().

    A key's whole-board map (~0.7s build) is only built once the key has been
    requested _REUSE_THRESHOLD times -- rarely-used fine-escalation configs
    stay on the cheaper per-pad window build. _MAX_MAPS bounds memory (a
    whole-board map at grid 0.05 is tens of MB); least-recently-used maps are
    evicted and rebuilt on demand.
    """

    _REUSE_THRESHOLD = 3
    _MAX_MAPS = 6

    def __init__(self, pcb_data: PCBData, exclude_net_id: int):
        self.pcb_data = pcb_data
        self.exclude_net_id = exclude_net_id
        # key -> [config, same_net_pad_clearance, map, last_use_tick]
        self._maps: Dict[Tuple, list] = {}
        self._use_counts: Dict[Tuple, int] = {}
        self._tick = 0
        # (segments, vias): the copper every cached map holds the stamps of;
        # None while no map is cached
        self._held: Optional[Tuple[list, list]] = None
        # id -> object: copper off the board whose stamps the maps keep
        # (note_net_ripped(keep_stamps=True), #517 arm 2 hard mode)
        self._kept: Dict[int, object] = {}

    @staticmethod
    def _key(config: GridRouteConfig, same_net_pad_clearance: float) -> Tuple:
        return (config.grid_step, config.clearance, config.via_size,
                config.via_drill, config.hole_to_hole_clearance,
                config.hole_clearance,  # #1514: the via map's NPTH floor
                config.board_edge_clearance, same_net_pad_clearance)

    def get(self, config: GridRouteConfig, same_net_pad_clearance: float = -1.0):
        """Whole-board via map for this config, or None when the caller should
        build its own per-pad window map (key below the reuse threshold)."""
        self._sync()        # (copper laid or taken up without a notice)
        self._tick += 1
        key = self._key(config, same_net_pad_clearance)
        entry = self._maps.get(key)
        if entry is not None:
            entry[3] = self._tick
            return entry[2]
        n = self._use_counts.get(key, 0) + 1
        self._use_counts[key] = n
        if n < self._REUSE_THRESHOLD:
            return None
        if len(self._maps) >= self._MAX_MAPS:
            lru = min(self._maps, key=lambda k: self._maps[k][3])
            del self._maps[lru]
        # Read for via sites only (find_via_position, the verify passes, the
        # via-cell updates below): the keep-outs' track bands are left out.
        m = build_via_obstacle_map(self.pcb_data, config, self.exclude_net_id,
                                   verbose=False,
                                   same_net_pad_clearance=same_net_pad_clearance,
                                   keepout_track_cells=False)
        if self._held is None:
            self._held = (list(self.pcb_data.segments), list(self.pcb_data.vias))
        if self._kept:
            # the other maps keep these stamps; so does this one
            kept = list(self._kept.values())
            cells = self._stamp_cells([o for o in kept if isinstance(o, Segment)],
                                      [o for o in kept if isinstance(o, Via)], config)
            if len(cells):
                m.add_blocked_vias_batch(cells)
        self._maps[key] = [config, same_net_pad_clearance, m, self._tick]
        return m

    def resync(self):
        """Bring every cached map to the board's copper as it stands (after a
        rip: the stamps of the copper it took up come off)."""
        self._sync()

    def drop_maps(self):
        """The board's copper was put back wholesale (a tap's transaction
        undone): every cached map is stale. They are built again on demand."""
        self._maps.clear()
        self._held = None
        self._kept.clear()

    def _sync(self):
        """Diff the board's copper against what the maps hold (``_held``) and
        stamp the difference into every cached map: what left comes off, from
        the objects that were stamped; what came on goes in. Nothing to do
        when the board still holds the same copper."""
        if not self._maps:
            self._held = None
            self._kept.clear()
            return
        segs, vias = self.pcb_data.segments, self.pcb_data.vias
        hs, hv = self._held
        if segs == hs and vias == hv:
            return
        if (len(segs) >= len(hs) and len(vias) >= len(hv)
                and segs[:len(hs)] == hs and vias[:len(hv)] == hv):
            gone_s, gone_v = [], []                     # (copper appended)
            new_s, new_v = list(segs[len(hs):]), list(vias[len(hv):])
        else:
            on_s, on_v = set(map(id, segs)), set(map(id, vias))
            had_s, had_v = set(map(id, hs)), set(map(id, hv))
            gone_s = [o for o in hs if id(o) not in on_s]
            gone_v = [o for o in hv if id(o) not in on_v]
            new_s = [o for o in segs if id(o) not in had_s]
            new_v = [o for o in vias if id(o) not in had_v]
        if any(getattr(o, 'graphic', False) for o in gone_s + new_s):
            # copper art is input that no pass moves (#337); its filled
            # interiors are stamped apart from its strokes. Built again.
            self.drop_maps()
            return
        if self._kept:
            # kept copper keeps its stamps off the board, and back on it
            back = [o for o in new_s + new_v if id(o) in self._kept]
            gone_s = [o for o in gone_s if id(o) not in self._kept]
            gone_v = [o for o in gone_v if id(o) not in self._kept]
            new_s = [o for o in new_s if id(o) not in self._kept]
            new_v = [o for o in new_v if id(o) not in self._kept]
            for o in back:
                del self._kept[id(o)]
        for entry in self._maps.values():
            if gone_s or gone_v:
                cells = self._stamp_cells(gone_s, gone_v, entry[0])
                if len(cells):
                    entry[2].remove_blocked_vias_batch(cells)
            if new_s or new_v:
                cells = self._stamp_cells(new_s, new_v, entry[0])
                if len(cells):
                    entry[2].add_blocked_vias_batch(cells)
        self._held = (list(segs), list(vias))

    # TAP_MAP_VERIFY: number of note_pass_copper (add-side) updates that get the
    # expensive full-map divergence check. The add path stamps the same
    # single-via multiset every time, so a handful of checks covers it; rips
    # (the #208-risk remove path) are ALWAYS checked via verify_maps_full().
    _VERIFY_ADD_BUDGET = 5

    def verify_maps_full(self):
        """TAP_MAP_VERIFY=1: assert each cached map's blocked-status agrees
        EVERYWHERE with a fresh whole-board rebuild from the current pcb_data.

        The per-tap check in try_tap_pad only covers cells that tap queries; a
        refcount desync from an incremental add/remove (issue #208 risk class)
        could hide where no later tap happens to look. This sweeps the whole
        board, so a count driven to zero early (wrongly unblocked) or a stale
        leftover (wrongly blocked) is caught at the update that caused it."""
        bb = self.pcb_data.board_info.board_bounds
        if not bb:
            return
        for key, (config, snpc, m, _t) in self._maps.items():
            fresh = build_via_obstacle_map(self.pcb_data, config,
                                           self.exclude_net_id, verbose=False,
                                           same_net_pad_clearance=snpc)
            coord = GridCoord(config.grid_step)
            cx, cy = coord.to_grid((bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2)
            r = int(max(bb[2] - bb[0], bb[3] - bb[1]) / config.grid_step / 2) + 50
            a = m.open_via_cells_within(cx, cy, r)
            b = fresh.open_via_cells_within(cx, cy, r)
            assert a == b, (
                f"TAP_MAP_VERIFY: shared via map diverged from a fresh rebuild "
                f"after an incremental update (key={key}, {len(a)} vs {len(b)} "
                f"open cells)")

    def _stamp_cells(self, segments, vias, config) -> "np.ndarray":
        """Via-map cell multiset build_via_obstacle_map stamps for these items,
        via the #208-verified builder mirror. Items may span several nets."""
        from obstacle_cache import precompute_via_placement_obstacles
        import numpy as np

        class _Shim:
            pass

        shim = _Shim()
        # (the builder stamps no track of the plane net, and no non-copper one)
        shim.segments = [s for s in segments if s.net_id != self.exclude_net_id
                         and s.layer.endswith('.Cu')]
        shim.vias = list(vias)
        chunks = []
        for nid in ({s.net_id for s in shim.segments} | {v.net_id for v in shim.vias}):
            # #543: exclude_net_id so the plane net's OWN tap vias price at the
            # run clearance and foreign copper at its class, like the builder.
            d = precompute_via_placement_obstacles(
                shim, nid, config, [], exclude_net_id=self.exclude_net_id)
            if len(d.blocked_vias):
                chunks.append(d.blocked_vias)
        if not chunks:
            return np.empty((0, 2), dtype=np.int32)
        return np.concatenate(chunks)

    def note_pass_copper(self, new_vias, new_segments=()):
        """Copper was just appended to pcb_data: stamp it into every cached
        map (with anything else the board gained or lost since the last
        update). New vias block via placement regardless of net; the plane
        net's own segments never enter the via map."""
        self._sync()
        if _TAP_MAP_VERIFY and self._VERIFY_ADD_BUDGET > 0:
            self._VERIFY_ADD_BUDGET -= 1  # instance attr shadows the class default
            self.verify_maps_full()

    def note_net_ripped(self, rip_net_id: int, keep_stamps: bool = False):
        """A net's copper is about to be taken up: call this BEFORE, and
        resync() after the removal, which takes the stamps of what actually
        left off every cached map (copper the rip leaves, the net's graphic
        art, keeps its stamps). ``keep_stamps`` (#517 arm 2 hard mode): the
        net's copper keeps its stamps while it is off the board."""
        self._sync()        # (anything the maps were not told of, first)
        if keep_stamps and self._maps:
            for o in self.pcb_data.segments:
                if o.net_id == rip_net_id and not getattr(o, 'graphic', False):
                    self._kept[id(o)] = o
            for o in self.pcb_data.vias:
                if o.net_id == rip_net_id:
                    self._kept[id(o)] = o

    def note_net_restored(self, net_id: int):
        """Inverse of note_net_ripped for a rip-up that put the net's copper
        back (#329). Must run AFTER the copper is restored to pcb_data."""
        self._sync()
        if _TAP_MAP_VERIFY:
            self.verify_maps_full()


def _verify_shared_via_map(shared_obs, local, config, net_id,
                           same_net_pad_clearance, pad, max_search_radius,
                           full_pcb_data=None):
    """TAP_MAP_VERIFY=1: assert the shared whole-board map answers this tap's
    queries exactly like a freshly built per-pad window map (the pre-#263
    behavior). find_via_position reads only via_place_open(pad centre) and
    open_via_cells_within(centre, radius); the open list covers every other
    cell it can look at, so list equality proves the tap sees identical maps
    (the Rust query is a deterministic stable sort over a fixed scan order)."""
    ref = build_via_obstacle_map(local, config, net_id, verbose=False,
                                 same_net_pad_clearance=same_net_pad_clearance)
    coord = GridCoord(config.grid_step)
    gx, gy = coord.to_grid(pad.global_x, pad.global_y)
    assert via_place_open(shared_obs, pad.global_x, pad.global_y, coord) == \
        via_place_open(ref, pad.global_x, pad.global_y, coord), \
        f"TAP_MAP_VERIFY: pad-centre blocked mismatch at {pad.component_ref}.{pad.pad_number}"
    radius = coord.to_grid_dist(max_search_radius)
    a = shared_obs.open_via_cells_within(gx, gy, radius)
    b = ref.open_via_cells_within(gx, gy, radius)
    if a != b:
        sa, sb = set(a), set(b)
        only_shared = sorted(sa - sb)   # open in shared, blocked in window
        only_window = sorted(sb - sa)   # open in window, blocked in shared
        print(f"TAP_MAP_VERIFY divergence at {pad.component_ref}.{pad.pad_number} "
              f"pad=({pad.global_x:.3f},{pad.global_y:.3f}) radius={radius} cells:")
        for label, cells in (("open-in-SHARED-only (shared missing a block)", only_shared),
                             ("open-in-WINDOW-only (window missing a block)", only_window)):
            print(f"  {label}: {len(cells)}")
            for cgx, cgy in cells[:10]:
                print(f"    grid ({cgx},{cgy}) = mm ({cgx * coord.grid_step:.3f},"
                      f"{cgy * coord.grid_step:.3f})")
        dump = os.environ.get("TAP_MAP_VERIFY_DUMP")
        if dump:
            with open(dump, "w") as fh:
                for tag, cells in (("shared_only", only_shared), ("window_only", only_window)):
                    for cgx, cgy in cells:
                        fh.write(f"{tag} {cgx} {cgy}\n")
            # Diagnose: does a fresh WHOLE-BOARD build block these cells?
            if full_pcb_data is not None:
                fresh_full = build_via_obstacle_map(full_pcb_data, config, net_id,
                                                    verbose=False,
                                                    same_net_pad_clearance=same_net_pad_clearance)
                sample = (only_shared or only_window)[:5]
                for cgx, cgy in sample:
                    print(f"    cell ({cgx},{cgy}): shared={shared_obs.is_via_blocked(cgx, cgy)} "
                          f"window={ref.is_via_blocked(cgx, cgy)} "
                          f"fresh_whole_board={fresh_full.is_via_blocked(cgx, cgy)}")
                print(f"    local board_bounds={local.board_info.board_bounds} "
                      f"real={full_pcb_data.board_info.board_bounds} "
                      f"edge_clr={config.board_edge_clearance} clr={config.clearance} "
                      f"grid={config.grid_step} via={config.via_size}")
    assert a == b, (
        f"TAP_MAP_VERIFY: open-via-cell mismatch at {pad.component_ref}."
        f"{pad.pad_number} (shared {len(a)} vs window {len(b)} cells)")


@dataclass
class TapResult:
    """Result of a single-pad tap attempt."""
    success: bool
    via: Optional[Dict] = None          # New via dict, or None if an existing via was reused
    segments: List[Dict] = field(default_factory=list)
    reused_via_pos: Optional[Tuple[float, float]] = None
    params_label: str = ""              # 'default' or 'fine'
    clearance_used: float = 0.0         # copper clearance this tap was routed at
    # Failure diagnostics for rip-up (repair_planes --rip-blocker-nets):
    via_blocked: bool = False           # True if NO via position could be found
    blocked_cells: List = field(default_factory=list)  # frontier from a failed via->pad route


def _try_distant_pad_trace(pad, pad_layer, net_id, local, routing_obs, config,
                           route_multi_fn, radius: float, plane_oracle=None):
    """Last-resort connection: route a trace from `pad` to the nearest same-net
    via or same-net pad reachable on `pad_layer`, like a human routing a USB
    connector's GND pin to its adjacent shield pad. Used when no via can be
    placed in/near the pad (e.g. a tiny B.Cu connector pin amid congestion) and
    no same-net via is within the close-reuse radius.

    Returns a successful TapResult, a failure TapResult carrying the blocked
    frontier (so the caller can rip the blocker and retry), or None if there is
    no same-net target within `radius` (then the caller reports via_blocked)."""
    if not pad_layer:
        return None
    px, py = pad.global_x, pad.global_y
    cands: List[Tuple[float, Tuple[float, float]]] = []
    for v in local.vias:
        if v.net_id == net_id:
            # T6 island guard: only target vias the oracle ties to the MAIN
            # plane component -- a floating same-net via would "connect" the
            # pad to nothing (mutual-floating-strap false success).
            if plane_oracle is not None and not plane_oracle.via_on_plane(v.x, v.y):
                continue
            d = math.hypot(v.x - px, v.y - py)
            if 1e-6 < d <= radius:
                cands.append((d, (v.x, v.y)))
    for opad in local.pads_by_net.get(net_id, []):
        if (opad.component_ref == pad.component_ref
                and opad.pad_number == pad.pad_number):
            continue
        reachable = (pad_layer in opad.layers
                     or any(l.startswith('*') for l in opad.layers)
                     or pad_is_plated_through(opad))  # any-layer / plated barrel (#328)
        if not reachable:
            continue
        # T6 island guard: a same-net pad is only a valid target when it is
        # itself on the main plane (a fellow floating pad would just bond two
        # disconnected pads and report success for both).
        if plane_oracle is not None and not plane_oracle.pad_on_plane(opad):
            continue
        d = math.hypot(opad.global_x - px, opad.global_y - py)
        if 1e-6 < d <= radius:
            cands.append((d, (opad.global_x, opad.global_y)))
    if not cands:
        return None
    # One multi-source A* over ALL candidates (issue #259) instead of one A* per
    # candidate: the router routes the pad to whichever same-net target is
    # shortest-routable, and a genuinely boxed-in pad is proven unreachable in a
    # single frontier exhaustion (whose blocked cells drive the rip-up retry).
    positions = [pos for _d, pos in cands]
    rr, pos = route_multi_fn(positions, pad, pad_layer, net_id, routing_obs, config,
                             verbose=False, return_blocked_cells=True)
    if rr.success and rr.segments:
        return TapResult(success=True, via=None, segments=rr.segments,
                         reused_via_pos=pos)
    return TapResult(success=False, blocked_cells=rr.blocked_cells or [])


def _pad_has_same_net_copper(opad, net_id, local, tol: float = 0.2) -> bool:
    """True if a same-net via or segment endpoint sits on `opad` -- i.e. the pad has
    already been escaped/routed, a cheap proxy for "connected to the plane" (the
    authoritative graph check is in find_unconnected_plane_pads; this stays local)."""
    ox, oy = opad.global_x, opad.global_y
    for v in local.vias:
        if v.net_id == net_id and abs(v.x - ox) < tol and abs(v.y - oy) < tol:
            return True
    for s in local.segments:
        if s.net_id == net_id and (
                (abs(s.start_x - ox) < tol and abs(s.start_y - oy) < tol) or
                (abs(s.end_x - ox) < tol and abs(s.end_y - oy) < tol)):
            return True
    return False


def _track_to_plane(opad, net_id, local, limit: float, plane_oracle=None,
                    tol: float = 0.2) -> Optional[float]:
    """Shortest same-net track length from `opad` to a plane connection (a
    same-net via, or a plated through-hole pad, the oracle's main component when
    one is given), walking `local.segments` endpoint to endpoint; None when
    there is none within `limit`. A pad whose copper is only another pad's strap
    is as far from the plane as that pad's own path."""
    import heapq
    ox, oy = opad.global_x, opad.global_y

    def plane_at(x, y):
        for v in local.vias:
            if (v.net_id == net_id and abs(v.x - x) < tol and abs(v.y - y) < tol
                    and (plane_oracle is None or plane_oracle.via_on_plane(v.x, v.y))):
                return True
        for p in local.pads_by_net.get(net_id, []):
            if (pad_is_plated_through(p) and abs(p.global_x - x) < tol
                    and abs(p.global_y - y) < tol
                    and (plane_oracle is None or plane_oracle.pad_on_plane(p))):
                return True
        return False

    segs = [s for s in local.segments if s.net_id == net_id]
    best = {(ox, oy): 0.0}
    q = [(0.0, ox, oy)]
    while q:
        d, x, y = heapq.heappop(q)
        if d > limit:
            return None
        if d > best.get((x, y), math.inf):
            continue
        if plane_at(x, y):
            return d
        for s in segs:
            for (ax, ay), (bx, by) in (((s.start_x, s.start_y), (s.end_x, s.end_y)),
                                       ((s.end_x, s.end_y), (s.start_x, s.start_y))):
                if abs(ax - x) < tol and abs(ay - y) < tol:
                    nd = d + math.hypot(bx - ax, by - ay)
                    if nd <= limit and nd < best.get((bx, by), math.inf):
                        best[(bx, by)] = nd
                        heapq.heappush(q, (nd, bx, by))
    return None


def _try_trace_to_plane_connected(pad, pad_layer, net_id, local, routing_obs, config,
                                  route_multi_fn, radius: float, plane_oracle=None):
    """Issue #180: before dropping a NEW via, connect the pad by a trace to the
    nearest EXISTING same-net copper within `radius`:
      - a same-net via (spans to the plane layer) or through-hole pad -- always
        plane-connected; or
      - a same-net SMD pad that has already been escaped (same-net via/segment on
        it), e.g. an adjacent BGA ball -- ottercast U1.N4 GND connects to its
        neighbour ball U1.L4 this way.
    Such copper already reaches the plane, so a new via would be redundant -- and a
    redundant via can box in a neighbouring foreign pad (castor_pollux U11 -12V).

    Unlike step-1 close-via reuse (radius via_size*2.5 ~1.25mm), this reaches the
    full distant-trace radius so a slightly-farther existing target is preferred
    over a brand-new via. Returns a successful TapResult (via=None) or None."""
    if not pad_layer or radius <= 0:
        return None
    px, py = pad.global_x, pad.global_y
    cands: List[Tuple[float, Tuple[float, float]]] = []
    # escaped SMD neighbours reached through their own track: position -> that
    # track's length to the plane (#1915)
    chained = {}
    for v in local.vias:
        if v.net_id == net_id:
            # T6 island guard: "always plane-connected" only holds for a via
            # the oracle ties to the MAIN plane component; a floating same-net
            # via (another tap's island strap, a stale input via) is not a
            # plane connection at all.
            if plane_oracle is not None and not plane_oracle.via_on_plane(v.x, v.y):
                continue
            d = math.hypot(v.x - px, v.y - py)
            if 1e-6 < d <= radius:
                cands.append((d, (v.x, v.y)))
    for opad in local.pads_by_net.get(net_id, []):
        if opad.component_ref == pad.component_ref and opad.pad_number == pad.pad_number:
            continue
        # Through-hole same-net pads are always plane-connected. An SMD same-net pad
        # is a valid target only if it is already escaped (has same-net copper on
        # it) -- a bare ball would itself be unconnected and tracing to it would
        # just bond two floating pads -- AND it lies on the tap's OWN layer: a
        # same-layer trace cannot join an SMD pad on the opposite side without a via,
        # so tracing to a cross-layer pad's (x,y) lands the tap on a floating island,
        # not the plane (glasgow +3V3: an F.Cu U27.1 tap traced to B.Cu C69.1,
        # leaving orphaned F.Cu copper that grazed a signal track). Mirrors the
        # layer-reachability guard in _try_distant_pad_trace.
        same_layer = (pad_layer in opad.layers
                      or any(l.startswith('*') for l in opad.layers))
        # The radius bounds the whole track from this pad to the plane, not one
        # link: an escaped SMD neighbour counts only when its own track to a
        # plane via plus this strap fits in it. Otherwise each new strap makes
        # the next pad's target, and a row of same-net pads chains into one web
        # several mm from its only via (a BGA's ground balls: 5.6 mm through 7
        # pads). The straight-line distance only screens here; the strap as
        # ROUTED is checked against the same budget below.
        d_opad = math.hypot(opad.global_x - px, opad.global_y - py)
        d_plane = None
        if same_layer and d_opad <= radius and _pad_has_same_net_copper(opad, net_id, local):
            d_plane = _track_to_plane(opad, net_id, local, radius - d_opad, plane_oracle)
        escaped = d_plane is not None
        if pad_is_plated_through(opad) or escaped:
            # T6 island guard: the "already escaped" proxy above only proves
            # the pad has copper ON it, not that the copper reaches the plane
            # -- and even a plated through-hole can float (outside every zone
            # outline). Require the oracle's main-component membership.
            if plane_oracle is not None and not plane_oracle.pad_on_plane(opad):
                continue
            d = math.hypot(opad.global_x - px, opad.global_y - py)
            if 1e-6 < d <= radius:
                cands.append((d, (opad.global_x, opad.global_y)))
                if d_plane and not pad_is_plated_through(opad):
                    chained[(opad.global_x, opad.global_y)] = d_plane
    if not cands:
        return None
    # One multi-source A* over all existing-copper candidates (issue #259): route
    # the pad to whichever same-net copper is shortest-routable, building the trace
    # directly from the winning path.
    positions = [pos for _d, pos in cands]
    while positions:
        segs, pos = route_multi_fn(positions, pad, pad_layer, net_id, routing_obs,
                                   config, verbose=False)
        if not segs:
            return None
        # #1915: a strap to a neighbour that reaches the plane through its own
        # track must keep the whole path inside the radius as ROUTED; one that
        # detoured past it drops that target and the rest are tried again.
        beyond = chained.get(tuple(pos) if pos is not None else None)
        if beyond is not None:
            strap = sum(math.hypot(e[0] - a[0], e[1] - a[1])
                        for a, e in (((s['start'], s['end']) if isinstance(s, dict)
                                      else ((s.start_x, s.start_y), (s.end_x, s.end_y)))
                                     for s in segs))
            if strap + beyond > radius + 1e-6:
                positions = [p for p in positions if tuple(p) != tuple(pos)]
                continue
        # non-empty trace: the pad now reaches the existing plane copper
        return TapResult(success=True, via=None, segments=segs, reused_via_pos=pos)
    return None


def _same_net_copper_targets(pad, pad_layer, net_id, local, pcb_data, config,
                             radius: float,
                             plane_oracle=None) -> List[Tuple[float, float]]:
    """Target (x, y) points on ``pad_layer`` for a last-resort plane-pad track
    (issue #373): the nearest point on each same-net SEGMENT within ``radius``,
    plus points stepping out from the pad that sit on REAL same-net zone FILL --
    validated by the island-join fill test (``_real_fill_point``) so the track
    lands on genuine pour copper, not a modelled-but-absent fill gap. Nearest
    targets first; capped so the single multi-source A* stays cheap."""
    px, py = pad.global_x, pad.global_y
    targets: List[Tuple[float, Tuple[float, float]]] = []

    # 1. Same-net segment copper on the pad's own layer.
    for s in local.segments:
        if s.net_id != net_id or s.layer != pad_layer:
            continue
        # T6 island guard: a floating same-net segment (another pad's island
        # strap) is not plane copper -- tracking to it just bonds two
        # disconnected pads. Only main-component segments are targets.
        if plane_oracle is not None and not plane_oracle.segment_on_plane(s):
            continue
        cx, cy = closest_point_on_segment(px, py, s.start_x, s.start_y,
                                          s.end_x, s.end_y)
        d = math.hypot(cx - px, cy - py)
        if 1e-6 < d <= radius:
            targets.append((d, (cx, cy)))

    # 2. Same-net pour on the pad's layer: step outward in rings and keep the
    #    first ring's points that provably sit on real fill. The pad is boxed
    #    out of the pour by its clearance cutout; a short track across that gap
    #    onto the fill connects it (the human plane-pad fix). A disconnected
    #    zone fragment's outline is skipped when an oracle is provided (T6).
    zone_polys = [z.polygon for z in (getattr(pcb_data, 'zones', None) or [])
                  if z.net_id == net_id and z.layer == pad_layer
                  and getattr(z, 'polygon', None)
                  and (plane_oracle is None or plane_oracle.zone_on_plane(z))]
    if zone_polys:
        from plane_region_connector import _real_fill_point
        track_half = config.track_width / 2
        pad_reach = max(pad.size_x, pad.size_y) / 2
        step = max(config.grid_step, 0.1)
        r = pad_reach + config.clearance + track_half
        while r <= radius:
            ring = []
            for k in range(16):
                ang = 2 * math.pi * k / 16
                tx, ty = px + r * math.cos(ang), py + r * math.sin(ang)
                if _real_fill_point((tx, ty), net_id, pcb_data, zone_polys,
                                    pad_layer, track_half, npth_track_half=track_half):
                    ring.append((math.hypot(tx - px, ty - py), (tx, ty)))
            if ring:                       # nearest fill ring found -- stop here
                targets.extend(ring)
                break
            r += step

    targets.sort(key=lambda t: t[0])
    return [pos for _d, pos in targets[:24]]


def _try_trace_to_same_net_copper(pad, pad_layer, net_id, local, routing_obs,
                                  config, route_multi_fn, pcb_data, radius: float,
                                  plane_oracle=None):
    """Last-resort plane-pad connection (issue #373): when no via can tie the
    pad to the plane, route a plain track from the pad to the nearest same-net
    copper (segment) or its own pour fill on the pad's layer, using the existing
    pad-tap multi-source A*. Returns a successful TapResult (via=None) or None."""
    if not pad_layer or radius <= 0:
        return None
    positions = _same_net_copper_targets(pad, pad_layer, net_id, local, pcb_data,
                                         config, radius, plane_oracle=plane_oracle)
    if not positions:
        return None
    segs, pos = route_multi_fn(positions, pad, pad_layer, net_id, routing_obs,
                               config, verbose=False)
    if segs:
        return TapResult(success=True, via=None, segments=segs, reused_via_pos=pos)
    return None


def _site_reaches_other_layer(pos, pad_layer, zones) -> bool:
    """Does a through via at `pos` meet this net's pour on any layer OTHER
    than the pad's own (#1179)? By zone outline, the credit the grader and
    the oracle give a via there. `zones` are the net's own zones."""
    from check_connected import point_in_polygon
    for z in zones:
        if (getattr(z, 'layer', None) != pad_layer
                and point_in_polygon(pos[0], pos[1], z.polygon)):
            return True
    return False


def try_tap_pad(
    pad: Pad,
    pad_layer: Optional[str],
    net_id: int,
    pcb_data: PCBData,
    config: GridRouteConfig,
    max_search_radius: float,
    via_size: float,
    via_drill: float,
    same_net_pad_clearance: float = -1.0,
    pending_pads: Optional[List[Dict]] = None,
    extra_vias: Optional[List[Dict]] = None,
    extra_segments: Optional[List[Dict]] = None,
    verbose: bool = False,
    routing_clearance_cushion: bool = False,
    distant_trace_radius: float = 0.0,
    disable_reuse: bool = False,
    shared_via_maps: Optional[SharedViaMaps] = None,
    pour_trace_only: bool = False,
    plane_oracle=None,
    corridor_ghosts=None,
    ghost_exclude_ids=(),
    plane_tap: bool = False,
) -> TapResult:
    """Attempt to connect one pad to the plane with the given parameters.

    ``plane_tap`` (#1179): the tap exists to reach the PLANE, so a via whose
    site meets the net's pour on no layer but the pad's own is dropped (see
    the end of this function). Escape callers -- the single-ended last-resort
    via, the plan's escapes, the fanout rescue -- leave it False: their via is
    a layer change the router routes on next, useful with no pour at all.

    ``corridor_ghosts`` (#517 arm 2): a plane_corridor_ghosts.CorridorGhosts
    registry of vacated ripped-net corridors. In soft mode its cost stamps are
    merged into this tap's trace-routing map and its clear-site predicate is
    passed to find_via_position as a SOFT preference. ``ghost_exclude_ids``
    names nets ripped for THIS tap's own transaction -- the rip exists so this
    tap can use the corridor, so their ghosts must not repel it.

    ``disable_reuse`` skips the "route a trace to existing same-net copper
    instead of dropping a via" shortcuts (steps 1 and 1b) and goes straight to
    placing a NEW via. The caller uses it to force a real via when a prior
    reuse-tap reported success but the pad turned out not to actually reach the
    plane (a stale/ripped or not-itself-plane-connected reuse target).

    ``plane_oracle`` (plane_component_oracle.PlaneComponentOracle, T6): when
    provided, every reuse/trace TARGET must belong to the net's MAIN plane
    component (floating islands/straps are rejected), new vias are constrained
    to MAIN zone outlines, and a would-be success that the oracle cannot tie to
    the main component is returned as an honest failure instead.

    Builds via-placement and routing obstacle maps on a local window around
    the pad (cheap even at fine grid steps), then tries:
      1. routing a trace to a close same-net via (reuse),
      2. placing a new via (pad center / in-pad / spiral search) and routing
         a trace to the pad if the via is off-center.

    extra_vias/extra_segments are dicts for copper placed earlier in this
    session that is not yet part of pcb_data.

    Returns a TapResult; on success the caller is responsible for adding
    result.via / result.segments to its output lists and to pcb_data.
    """
    # Imported lazily: route_planes imports this module at top level.
    from route_planes import (find_via_position, route_via_to_pad,
                              route_multi_source_to_pad)

    # The tap trace runs on ``pad_layer`` at config.track_width, a scalar the
    # caller (or a fine rung) chose layer-blind. A .kicad_dru width rule is
    # per layer (0.18 outside, 0.102 inside): clamp the scalar into the pad
    # layer's window BEFORE the search, so the A* clearance matches the drawn
    # width. No rules: unchanged.
    if pad_layer:
        try:
            _tw = config.rule_width_bounds(net_id, pad_layer, config.track_width)
        except Exception:                                      # noqa: BLE001
            _tw = config.track_width
        if abs(_tw - config.track_width) > 1e-9:
            config = replace(config, track_width=_tw)

    def _gate(res: TapResult) -> TapResult:
        """T6 oracle-strict terminal rung: a success the oracle cannot tie to
        the main plane component becomes an honest failure (the caller falls
        through its ladder / reports the pad failed)."""
        if plane_oracle is not None and res.success and not plane_oracle.verify_tap(res):
            return TapResult(success=False)
        return res

    if max_search_radius > 0:
        half_size = max_search_radius + _WINDOW_MARGIN
    else:
        # Via-IN-pad only (no spiral): the window need only cover the pad plus a
        # via's clearance halo -- any foreign copper farther than that can't block
        # a via placed inside the pad. Sizing it to the pad instead of the fixed
        # 3mm spiral margin shrinks the Rust obstacle-map build ~8x at grid 0.05
        # (#189 via-in-pad unblock). Conservative: full via diameter + clearance +
        # a couple grid cells of slack, and make_local_window still pulls in items
        # within its _ITEM_MARGIN beyond the window, so no near obstacle is missed.
        half_size = (max(pad.size_x, pad.size_y) / 2 + via_size
                     + config.clearance + 2 * config.grid_step)
    local = make_local_window(pcb_data, pad.global_x, pad.global_y, half_size)

    if extra_vias:
        for v in extra_vias:
            if abs(v['x'] - pad.global_x) <= half_size + _ITEM_MARGIN and \
               abs(v['y'] - pad.global_y) <= half_size + _ITEM_MARGIN:
                local.vias.append(Via(x=v['x'], y=v['y'], size=v['size'],
                                      drill=v['drill'], layers=v['layers'],
                                      net_id=v['net_id']))
    if extra_segments:
        for s in extra_segments:
            seg = Segment(start_x=s['start'][0], start_y=s['start'][1],
                          end_x=s['end'][0], end_y=s['end'][1],
                          width=s['width'], layer=s['layer'],
                          net_id=s['net_id'])
            bbx = (pad.global_x - half_size - _ITEM_MARGIN,
                   pad.global_y - half_size - _ITEM_MARGIN,
                   pad.global_x + half_size + _ITEM_MARGIN,
                   pad.global_y + half_size + _ITEM_MARGIN)
            if _segment_overlaps_window(seg, *bbx):
                local.segments.append(seg)

    wkey = _tap_window_key(local, pcb_data) if _TAP_MAP_CACHE_SIZE > 0 else None

    # Cross-pad via-map reuse (#263): use the pass-shared whole-board map when
    # available. Equivalent to the per-pad window map for every cell this tap
    # can query (see SharedViaMaps); the window path is kept for callers with
    # session-local extra copper (not in pcb_data, so not in the shared map)
    # and for the tiny via-in-pad-only window (max_search_radius == 0), whose
    # window-edge band sits close enough to the pad to matter.
    obstacles = None
    if (shared_via_maps is not None and max_search_radius > 0
            and shared_via_maps.exclude_net_id == net_id
            and not extra_vias and not extra_segments):
        obstacles = shared_via_maps.get(config, same_net_pad_clearance)
        if obstacles is not None and _TAP_MAP_VERIFY:
            _verify_shared_via_map(obstacles, local, config, net_id,
                                   same_net_pad_clearance, pad, max_search_radius,
                                   full_pcb_data=pcb_data)
    if obstacles is None:
        obstacles = _memo_window_build(
            pcb_data, build_via_obstacle_map, wkey, local, config, net_id,
            verbose=False, same_net_pad_clearance=same_net_pad_clearance)
    routing_obs = None
    # The routing-obstacle map is consulted ONLY to route a via->pad TRACE -- i.e.
    # when reusing nearby same-net copper (steps 1/1b, gated on not disable_reuse),
    # for the distant-trace fallback (distant_trace_radius>0), or when
    # find_via_position lands a via OUTSIDE the pad (possible only with
    # max_search_radius>0, since the in-pad ring search ignores it). A pure
    # via-IN-pad placement (max_search_radius=0, disable_reuse, no distant trace)
    # connects by copper overlap and never routes a trace, so its routing map is
    # built-but-unused -- skip the ~0.5s Rust build entirely (#189 perf; the
    # via-in-pad unblock hits this path). find_via_position tolerates a None
    # routing map (it only does the routability check when one is provided).
    _needs_trace_map = (not disable_reuse) or distant_trace_radius > 0 or max_search_radius > 0 or pour_trace_only
    if pad_layer and _needs_trace_map:
        # Optional half-grid clearance cushion: build_routing_obstacle_map
        # blocks cells by center distance, so routed traces can end up a
        # fraction of a grid step (~0.015mm at 0.05 grid) closer to other
        # copper than the configured clearance. Used for the fine-parameter
        # retry, where the clearance is checked with zero margin.
        routing_config = config
        if routing_clearance_cushion:
            routing_config = replace(
                config, clearance=config.clearance + config.grid_step / 2)
        routing_obs = _memo_window_build(
            pcb_data, build_routing_obstacle_map, wkey, local, routing_config,
            net_id, pad_layer, skip_pad_blocking=False, verbose=False)
        if corridor_ghosts is not None:
            # #517 arm 2: steer this tap's trace away from OTHER rips'
            # vacated corridors (single-layer map: this layer is index 0).
            corridor_ghosts.merge_into_routing_map(
                routing_obs, routing_config, {pad_layer: 0},
                exclude_net_ids=ghost_exclude_ids)

    coord = GridCoord(config.grid_step)

    # #373 last resort: the via ladder is exhausted; route a plain track from the
    # pad to the nearest same-net copper / own pour on the pad's layer, reusing
    # the multi-source A* and this window's routing map. No via placement.
    if pour_trace_only:
        if not (pad_layer and routing_obs is not None):
            return TapResult(success=False)
        r = _try_trace_to_same_net_copper(
            pad, pad_layer, net_id, local, routing_obs, config,
            route_multi_source_to_pad, pcb_data,
            distant_trace_radius or max_search_radius,
            plane_oracle=plane_oracle)
        return _gate(r) if r is not None else TapResult(success=False)

    # 1. Try reusing a close same-net via (mirrors route_planes' close-via path)
    close_radius = via_size * 2.5
    best = None
    for v in local.vias:
        if v.net_id != net_id:
            continue
        # T6 island guard: never reuse a via the oracle says is FLOATING (not
        # in the main plane component) -- that is the mutual-floating-strap
        # false success: the trace lands, the tap reports success, and the pad
        # stays disconnected from the plane.
        if plane_oracle is not None and not plane_oracle.via_on_plane(v.x, v.y):
            continue
        d2 = (v.x - pad.global_x) ** 2 + (v.y - pad.global_y) ** 2
        if d2 <= close_radius * close_radius and (best is None or d2 < best[0]):
            best = (d2, (v.x, v.y))
    if best is not None and pad_layer and not disable_reuse:
        segs = route_via_to_pad(best[1], pad, pad_layer, net_id,
                                routing_obs, config, verbose=False)
        if segs:  # non-empty trace: actually connects the pad to the via
            r = _gate(TapResult(success=True, via=None, segments=segs,
                                reused_via_pos=best[1]))
            if r.success:
                return r
            # oracle rejected the reuse target: fall through the ladder

    # 1b. Before placing a NEW via, prefer a trace to an existing same-net via /
    # through-hole pad within the distant-trace radius -- that copper already
    # reaches the plane, so a new via would be redundant and can box a neighbouring
    # foreign pad (issue #180, castor_pollux U11). Gated on distant_trace_radius>0
    # (the rip-blocker plane repair), same as the distant-trace fallback below.
    if pad_layer and distant_trace_radius > 0 and not disable_reuse:
        r = _try_trace_to_plane_connected(
            pad, pad_layer, net_id, local, routing_obs, config,
            route_multi_source_to_pad, distant_trace_radius,
            plane_oracle=plane_oracle)
        if r is not None:
            r = _gate(r)
            if r.success:
                return r
            # oracle rejected the trace target: fall through to via placement

    _net_zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
                  if z.net_id == net_id and getattr(z, 'polygon', None)
                  and len(z.polygon) >= 3]

    # 2. Place a new via near the pad. When the net has zone outline(s), the
    # via must land INSIDE one of them (issue #287, neptune): on a Voronoi-
    # shared plane layer a via in the gap between cells touches no fill --
    # DRC-clean but electrically floating -- while the tap reports success.
    # Nets without zones (pure trace/via repair) are unconstrained as before.
    zone_filter = None
    _net_zone_polys = [z.polygon for z in _net_zones]
    if plane_oracle is not None and not plane_oracle.inert:
        # T6: constrain new vias to the MAIN plane component's zone outlines --
        # a via inside a floating zone fragment's outline taps the island, not
        # the plane. Falls back to all outlines when no zone has credited
        # copper yet (nothing provably main; don't brick via placement).
        _main_polys = plane_oracle.main_zone_polygons()
        if _main_polys:
            _net_zone_polys = _main_polys
    if _net_zone_polys:
        from check_connected import point_in_polygon

        def zone_filter(x, y):
            return any(point_in_polygon(x, y, poly) for poly in _net_zone_polys)

    # A net-filtered keep-out that forbids the net's vias (net_keepouts): this
    # search places on maps of its own, which the per-route region stamp never
    # reaches, so skip the sites inside such a region and go on to the next
    # one. The pour islands this run must not cut (#1260) likewise, by a filter
    # of their own: it takes all the sites of the search at once (#2346).
    # tap_pad_with_escalation still audits the result, which also covers
    # the via -> pad trace and the edge clamp's move.
    from net_keepouts import via_site_filter
    from pour_guard import barrier_via_site_filter
    _site_oks = [f for f in (via_site_filter(pcb_data, net_id, via_size, grid_step=coord.grid_step, via_drill=via_drill),
                             zone_filter) if f is not None]
    if len(_site_oks) == 1:
        zone_filter = _site_oks[0]
    elif _site_oks:
        def zone_filter(x, y):
            return all(ok(x, y) for ok in _site_oks)

    ghost_pref = None
    if corridor_ghosts is not None:
        # #517 arm 2: soft preference for via sites OUTSIDE vacated ripped
        # corridors (never excludes -- find_via_position's contract).
        _gx_ids = ghost_exclude_ids

        def ghost_pref(x, y):
            return corridor_ghosts.via_site_clear(x, y, via_size,
                                                  exclude_net_ids=_gx_ids)

    failed_positions: Set[Tuple[int, int]] = set()
    via_pos = find_via_position(
        pad, obstacles, coord, max_search_radius,
        routing_obstacles=routing_obs,
        config=config,
        pad_layer=pad_layer,
        net_id=net_id,
        verbose=verbose,
        failed_route_positions=failed_positions,
        pending_pads=pending_pads,
        position_filter=zone_filter,
        barrier_filter=barrier_via_site_filter(config, pcb_data, via_size),
        position_preference=ghost_pref,
    )
    if via_pos is None:
        # No via site anywhere in the search radius. Before giving up, try
        # connecting to a nearby same-net pad/via with a trace (the human's
        # connector-pin-to-shield-pad strategy) - this is the only way a tiny
        # pad amid congestion can connect, and its blocked frontier lets a
        # rip-up caller free the path.
        if distant_trace_radius > 0:
            r = _try_distant_pad_trace(pad, pad_layer, net_id, local, routing_obs,
                                       config, route_multi_source_to_pad, distant_trace_radius,
                                       plane_oracle=plane_oracle)
            if r is not None:
                gated = _gate(r)
                if gated.success or not r.success:
                    # A success, or the helper's own failure (keeps its
                    # blocked_cells diagnostics for rip-up callers).
                    return gated
                # oracle rejected a false success: report blocked placement
        # No via site anywhere in the search radius - via placement is blocked.
        return TapResult(success=False, via_blocked=True)

    # Board-edge clamp: a via-in-pad placed at the pad's true (off-grid) centre
    # can sit sub-grid closer to the edge than the obstacle map's grid keep-out
    # blocks; pull it interior to honor min_copper_edge_clearance (inert when
    # the project sets no edge rule / the via already clears). See
    # clamp_tap_via_to_edge.
    via_pos, _edge_moved = clamp_tap_via_to_edge(
        via_pos, pad, pcb_data, config, via_size)

    segments: List[Dict] = []
    # A via landing inside the pad's own copper connects it directly (via-in-pad)
    # -- no trace needed. find_via_position may return an off-centre but still
    # in-pad position when the exact centre is blocked (issue #99).
    in_pad = point_in_pad_rect(via_pos[0], via_pos[1], pad, 1e-6)
    if pad_layer and not in_pad:
        # The via landed OUTSIDE the pad copper, so a via->pad trace IS needed --
        # but _needs_trace_map can be False (e.g. find_via_position returns an
        # in-bbox ring spot that point_in_pad_rect rejects on a rotated/non-rect
        # pad), leaving routing_obs None. Build it lazily here instead of
        # dereferencing None in route_via_to_pad.
        if routing_obs is None:
            routing_obs = _memo_window_build(
                pcb_data, build_routing_obstacle_map, wkey, local, config,
                net_id, pad_layer, skip_pad_blocking=False, verbose=False)
        # Capture the search frontier on failure so a caller doing rip-up can
        # identify which net is blocking the via->pad trace (route_disconnected_
        # planes --rip-blocker-nets).
        route_result = route_via_to_pad(via_pos, pad, pad_layer, net_id,
                                        routing_obs, config, verbose=False,
                                        return_blocked_cells=True)
        if not route_result.success:
            return TapResult(success=False, blocked_cells=route_result.blocked_cells or [])
        segments = route_result.segments

    # #1179: a via joins layers, so one whose site meets this net's copper on
    # the pad's layer ONLY joins nothing. That is a net poured on the pad's own
    # layer and on no other layer here: sonde_xilinx's GND is a B.Cu pour, and
    # its B.Cu pads J1.20/J1.25 (fill contact pinched) were tapped with a B.Cu
    # trace to a through via inside the B.Cu pour -- `via_dangling` x2 in
    # KiCad, a 1.65 mm disc of F.Cu routing space and a drill each, while the
    # trace's end, inside the pour, is the whole connection. Ship the trace
    # alone, its end recorded so the oracle still proves it lands on the main
    # fill. A via landed IN the pad there reaches nothing the pad does not, so
    # it is no tap at all: fail honestly and let the ladder go on.
    if plane_tap and pad_layer and _net_zones and not _site_reaches_other_layer(
            via_pos, pad_layer, _net_zones):
        if not segments:
            return TapResult(success=False)
        return _gate(TapResult(success=True, via=None, segments=segments,
                               reused_via_pos=via_pos))

    via = {'x': via_pos[0], 'y': via_pos[1], 'size': via_size,
           'drill': via_drill, 'layers': ['F.Cu', 'B.Cu'], 'net_id': net_id}
    return _gate(TapResult(success=True, via=via, segments=segments))


def _tap_in_net_keepout(pcb_data: PCBData, net_id: int, result: TapResult) -> List[Dict]:
    """The net-filtered keep-outs (net_keepouts) that a tap's new copper (its
    via and traces) puts `net_id` inside, as `net_keepouts.audit` rows; []
    when it is clean. Judged by net_keepouts.audit, the geometry KiCad's DRC
    grades.

    The tap places on maps of its own, which the per-route region stamp
    (net_keepouts.stamp) never reaches, and its callers lay the copper
    outside any stamped route: the #189 via-in-pad unblock (a free via in an
    allowed block), the #666 bare-ball escape of the net rescue, plane taps.
    A boxed power pad beside a mask opening only GND may cross got such an
    escape via 0.13 mm inside the region; a bottom-side pad under it got an
    in-pad dogbone whose barrel reached the region's top-side copper. KiCad
    grades both items_not_allowed (and, there, solder_mask_bridge).
    try_tap_pad's via search already skips sites inside such a region
    (net_keepouts.via_site_filter); this also judges the via -> pad trace and
    a via the edge clamp moved."""
    if not getattr(pcb_data, '_net_keepouts', None):
        return []
    from net_keepouts import audit
    segs, vias = _tap_copper(net_id, result)
    return audit(pcb_data, segs, vias) or []


def _tap_copper(net_id: int, result: TapResult) -> Tuple[List[Segment], List[Via]]:
    vias = []
    if result.via is not None:
        v = result.via
        vias.append(Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                        layers=v.get('layers', ['F.Cu', 'B.Cu']), net_id=net_id))
    segs = [Segment(start_x=sd['start'][0], start_y=sd['start'][1],
                    end_x=sd['end'][0], end_y=sd['end'][1],
                    width=sd['width'], layer=sd['layer'], net_id=net_id)
            for sd in (result.segments or [])]
    return segs, vias


def _tap_breaks_hole_rule(config: GridRouteConfig, pcb_data: PCBData, net_id: int,
                          result: TapResult) -> str:
    """Why a tap's new copper breaks a `.kicad_dru` hole_clearance rule (#1853),
    '' when it does not: `check_drc.hole_rule_refusal`, the grader's own
    measurement. The tap places on maps of its own, which do not read those
    rules. Free on a board without one."""
    dr = getattr(config, 'rules', None)
    if dr is None or getattr(config, 'hole_rules', None) is None:
        return ''
    from check_drc import hole_rule_refusal
    return hole_rule_refusal(pcb_data, dr, *_tap_copper(net_id, result))


def _tap_cuts_barrier(config: GridRouteConfig, pcb_data: PCBData, net_id: int,
                      result: TapResult, pad: Optional[Pad] = None) -> Optional[str]:
    """The net of a pour barrier (#1260) a tap's new copper enters, else None.
    The part of the via -> pad trace lying on `pad`'s own copper is not
    measured: the pour already clears the pad there."""
    if not getattr(config, 'pour_barriers', None):
        return None
    from pour_guard import barrier_entered
    return barrier_entered(config, pcb_data, *_tap_copper(net_id, result),
                           own_pads=(pad,) if pad is not None else ())


def tap_pad_with_escalation(
    pad: Pad,
    pad_layer: Optional[str],
    net_id: int,
    pcb_data: PCBData,
    config: GridRouteConfig,
    max_search_radius: float,
    via_size: float,
    via_drill: float,
    same_net_pad_clearance: float = -1.0,
    pending_pads: Optional[List[Dict]] = None,
    extra_vias: Optional[List[Dict]] = None,
    extra_segments: Optional[List[Dict]] = None,
    verbose: bool = False,
    try_default: bool = True,
    fine_for_all: bool = False,
    distant_trace_radius: float = 0.0,
    disable_reuse: bool = False,
    shared_via_maps: Optional[SharedViaMaps] = None,
    pour_trace_only: bool = False,
    plane_oracle=None,
    corridor_ghosts=None,
    ghost_exclude_ids=(),
    plane_tap: bool = False,
) -> TapResult:
    """Tap a pad, escalating to scoped fine parameters for fine-pitch pads.

    Escalation (issue #104): try the caller's parameters first (skippable via
    try_default=False when they are already known to fail); if that fails and
    the pad is fine-pitch, retry with grid 0.05 / clearance 0.15 /
    track = min(pad min dimension, 0.15) and a smaller via search radius.

    fine_for_all=True drops the fine-pitch gate and escalates every failed
    pad (used by the repair_planes repair pass, where only a
    handful of last-resort pads remain and small pads in congested
    fine-pitch neighborhoods also benefit from the fine parameters).

    THE TAPPED NET'S OWN CLASS is held whatever config the caller hands: a run's
    holds the least that the classes of its nets ask (classes_net_by_net), and a
    net what its own asks more while it routes. This search builds maps of its
    own, so it asks for the net itself, as the run's search does (for_nets). An
    escape of a 0.6 mm class was laid at the run's 0.2 (#2339).
    """
    config = config.for_nets((net_id,))
    last_failure = TapResult(success=False)
    ko_refused: List[Dict] = []     # the last rung a net keep-out refused
    barrier_refused: Optional[str] = None
    hole_refused = ''               # #1853: the last rung a hole rule refused
    if try_default:
        result = try_tap_pad(
            pad, pad_layer, net_id, pcb_data, config, max_search_radius,
            via_size, via_drill, same_net_pad_clearance,
            pending_pads, extra_vias, extra_segments, verbose,
            distant_trace_radius=distant_trace_radius, disable_reuse=disable_reuse,
            shared_via_maps=shared_via_maps, pour_trace_only=pour_trace_only,
            plane_oracle=plane_oracle, corridor_ghosts=corridor_ghosts,
            ghost_exclude_ids=ghost_exclude_ids, plane_tap=plane_tap)
        if result.success:
            _ko = _tap_in_net_keepout(pcb_data, net_id, result)
            if _ko:
                ko_refused, result = _ko, TapResult(success=False)
        if result.success:
            _cut = _tap_cuts_barrier(config, pcb_data, net_id, result, pad)
            if _cut:
                barrier_refused, result = _cut, TapResult(success=False)
        if result.success:
            _hole = _tap_breaks_hole_rule(config, pcb_data, net_id, result)
            if _hole:
                hole_refused, result = _hole, TapResult(success=False)
        if result.success:
            result.params_label = 'default'
            result.clearance_used = config.clearance
            note_clearance_used(pcb_data, config.clearance)
            return result
        last_failure = result

    if fine_for_all or pad_is_fine_pitch(pad, pcb_data):
        # Step the clearance down toward the fab floor (finer grid + narrower
        # track), trying each rung until one routes so the LOOSEST working
        # clearance wins (#226). The fine pass searches for a NEW via site at a
        # thin trace / fine grid; keep its NEW-via search capped
        # (FINE_TAP_SEARCH_RADIUS) rather than the full max_search_radius: placing
        # a brand-new via far from the pad at fine width is disruptive (it
        # butterflies neighbouring plane pads -- measured on castor_pollux).
        # Reaching a far EXISTING via is handled separately and safely by
        # distant_trace_radius (= max_search_radius); see try_tap_pad step 1b.
        #
        # Shrink the tap via to fit INSIDE a fine-pitch pad (via-in-pad),
        # borrowing the underpad-fanout clamp (#360). A default 0.5 mm via cannot
        # drop into a 0.4 mm-pitch WLCSP ball: its ring grazes the neighbour balls
        # so no via site exists however fine the grid (the 6-pad completion
        # ceiling on rp2350_fpga_eensy). Clamping the via to the pad's smallest
        # dimension -- down to the fab via floor, escalating standard→advanced
        # (0.25/0.15) with the SAME warning the fanout emits, and honouring an
        # explicit --fab-tier / --fab-overrides pin -- lets the fine pass place a
        # via-in-pad tap where a full via never fit. clamp_via_to_pad is a no-op
        # ('fits') for pads a full via already fits, so normal taps are unchanged.
        # Shrink BOTH the emitted via (scalar args) AND config.via_size, which
        # find_via_position / build_via_obstacle_map use for the placement halo.
        from bga_fanout.geometry import clamp_via_to_pad
        from list_nets import escalation_rungs, warn_fab_escalation
        fine_via_size, fine_via_drill = via_size, via_drill
        n_layers = len(pcb_data.board_info.copper_layers) or 2
        # escalation_rungs: empty under --escalation off (the via then stays
        # at the caller's size), raised to the board's minimums under board.
        _net_floors = config.rule_floors(getattr(pad, 'net_id', 0) or 0)
        cvs, cvd, vstatus, vrung = clamp_via_to_pad(
            via_size, via_drill, pad,
            escalation_rungs(n_layers, extra_floors=_net_floors),
            rule_floors=_net_floors)
        # Only adopt the clamp when it genuinely produces a SMALLER via than the
        # caller's -- a pad the caller's via already fits ('fits'), or a pad so
        # small the clamp can't shrink below the fab floor it's already at, leaves
        # the via unchanged and must not emit a misleading escalation warning.
        if cvs < via_size - 1e-9:
            fine_via_size, fine_via_drill = cvs, cvd
            if vrung > 0:
                warn_fab_escalation(f"plane tap {pad.component_ref}.{pad.pad_number}")
        via_config = replace(config, via_size=fine_via_size, via_drill=fine_via_drill)
        for fine_config in fine_tap_configs(via_config, pad, pcb_data, pad_layer):
            result = try_tap_pad(
                pad, pad_layer, net_id, pcb_data, fine_config,
                min(max_search_radius, FINE_TAP_SEARCH_RADIUS),
                fine_via_size, fine_via_drill, same_net_pad_clearance,
                pending_pads, extra_vias, extra_segments, verbose,
                routing_clearance_cushion=True,
                distant_trace_radius=distant_trace_radius, disable_reuse=disable_reuse,
                shared_via_maps=shared_via_maps, pour_trace_only=pour_trace_only,
                plane_oracle=plane_oracle, corridor_ghosts=corridor_ghosts,
                ghost_exclude_ids=ghost_exclude_ids, plane_tap=plane_tap)
            if result.success:
                _ko = _tap_in_net_keepout(pcb_data, net_id, result)
                if _ko:
                    ko_refused, result = _ko, TapResult(success=False)
            if result.success:
                _cut = _tap_cuts_barrier(fine_config, pcb_data, net_id, result,
                                         pad)
                if _cut:
                    barrier_refused, result = _cut, TapResult(success=False)
            if result.success:
                _hole = _tap_breaks_hole_rule(fine_config, pcb_data, net_id, result)
                if _hole:
                    hole_refused, result = _hole, TapResult(success=False)
            if result.success:
                result.params_label = 'fine'
                result.clearance_used = fine_config.clearance
                note_clearance_used(pcb_data, fine_config.clearance,
                                    net_id=getattr(pad, 'net_id', None),
                                    requested=config.clearance,
                                    site='fine-pitch plane tap')
                return result
            last_failure = result

    if ko_refused:
        print(f"    tap of {pad.component_ref}.{pad.pad_number} refused: its copper "
              f"is inside net keep-out(s) " + '; '.join(
                  f"{r['region']}: {r['net']} ({r['tracks']} track(s), {r['vias']} via(s))"
                  for r in ko_refused))
    if barrier_refused:
        print(f"    tap of {pad.component_ref}.{pad.pad_number} refused: its copper "
              f"would cut the {barrier_refused} pour (#1260)")
    if hole_refused:
        print(f"    tap of {pad.component_ref}.{pad.pad_number} refused: {hole_refused}")
    # Return the last failure so a rip-up caller sees its via_blocked /
    # blocked_cells diagnostics.
    return last_failure


def find_unconnected_plane_pads(
    pcb_data: PCBData,
    net_id: int,
    zone_layers: Set[str],
) -> List[Tuple[Pad, str]]:
    """Find pads of a plane net with no connection to the plane (issue #99).

    A pad is considered connected when any of these geometric conditions hold:
    - it is a through-hole pad (the zone fill connects it on the plane layer),
    - it sits on a zone layer (or '*.Cu'), so the fill reaches it directly,
    - existing same-net copper (segments/vias/through-hole pads, including
      vias landed inside the pad's own copper) gives it an electrical path
      to a zone layer.

    Zone-fill islands are NOT considered here - the island repair pass in
    repair_planes handles those.

    Returns list of (pad, pad_layer) for pads needing repair.
    """
    # A pad clearly outside the Edge.Cuts outline can never reach the plane and
    # a repair trace toward it (or between two off-board same-net pads) ships as
    # board-edge DRC (issue #291, framework_dock: 170 off-board GND segments) --
    # skip it instead of "repairing" it.
    from check_drc import make_off_board_test
    off_board = make_off_board_test(pcb_data.board_info)
    skipped_off_board = 0

    unconnected: List[Tuple[Pad, str]] = []
    for pad in pcb_data.pads_by_net.get(net_id, []):
        if off_board is not None and off_board(pad.global_x, pad.global_y):
            skipped_off_board += 1
            continue
        if pad.sense:
            continue    # #1279: a sense pad joins its net at the join pad only
        if pad_is_plated_through(pad):
            continue
        if '*.Cu' in pad.layers or any(zl in pad.layers for zl in zone_layers):
            continue
        pad_layer = None
        for layer in pad.layers:
            if layer.endswith('.Cu') and not layer.startswith('*'):
                pad_layer = layer
                break
        if pad_layer is None:
            continue
        if any(_smd_pad_reaches_layer(pad, zl, net_id, pcb_data)
               for zl in zone_layers):
            continue
        unconnected.append((pad, pad_layer))

    # Validator-parity second opinion: the geometric test above credits a pad
    # whose via merely REACHES a zone layer -- but a via landing in a pinched
    # fill island (the ottercast dogbone class: pour physically cannot thread
    # to the barrel) is NOT plane-connected, and the island repair pass's
    # coarse raster cannot see a 0.2mm ring either, so those balls shipped
    # open at fab with no repair attempted. The fill-component-aware
    # connectivity check (check_net_connectivity + plane_fill_model) grades
    # exactly like KiCad; any pad it reports disconnected joins the repair
    # list. Additive only -- it never removes a geometrically-found pad.
    try:
        from check_connected import check_net_connectivity
        _segs = [s for s in pcb_data.segments if s.net_id == net_id]
        _vias = [v for v in pcb_data.vias if v.net_id == net_id]
        _pads = pcb_data.pads_by_net.get(net_id, [])
        _zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
                  if z.net_id == net_id]
        if _zones:
            _res = check_net_connectivity(net_id, _segs, _vias, _pads, _zones,
                                          tolerance=0.02, pcb_data=pcb_data)
            # #513 item 8 (idempotency): the geometric walk above is exact-
            # endpoint / zone-LAYER-goal based, so it re-flags a pad whose
            # existing repair web reaches the plane through a T-junction or
            # through copper the walk cannot chain -- and each rerun then laid
            # ANOTHER identical repair web on an already-connected pad
            # (peaksat: 8 GND pads re-repaired per pass on a board the
            # authoritative grader calls fully connected). The fill-aware
            # grader is the SAME check that later declares the net complete:
            # a pad it does not report disconnected needs no repair. Prune.
            # Each pad by its LAYER, off the checker's own components: a net's
            # pads can stand at one point on both faces. Told by x and y the
            # joined one was tapped for the open one, and `disconnected_pads`
            # names a part's pads joined at one point once.
            # (The main part is the largest of those it calls no pad of open.)
            _comps = _res.get('pad_components') or {}
            _named = {_comps.get(_d) for _d in (_res.get('disconnected_pads') or [])}
            _held: Dict[object, int] = {}
            for _root in _comps.values():
                if _root not in _named:
                    _held[_root] = _held.get(_root, 0) + 1
            _main = max(_held, key=lambda r: _held[r]) if _held else None
            _open = [_at for _at, _root in _comps.items() if _root != _main]
            _dis_keys = {(round(_d[0], 3), round(_d[1], 3), _d[2]) for _d in _open}
            _keep = [(p, l) for (p, l) in unconnected
                     if (round(p.global_x, 3), round(p.global_y, 3), l)
                     in _dis_keys]
            _skipped = len(unconnected) - len(_keep)
            if _skipped:
                print(f"    {_skipped} geometrically-flagged pad(s) are "
                      f"already plane-connected per the fill-aware grader "
                      f"-- skipped (idempotent rerun, #513 item 8)")
            unconnected = _keep
            _have = {(round(p.global_x, 3), round(p.global_y, 3), l)
                     for p, l in unconnected}
            for _dp in _open:
                # entries are (x, y, layer, component_ref) tuples
                _dx_, _dy_, _dl_ = _dp[0], _dp[1], _dp[2]
                _key = (round(_dx_, 3), round(_dy_, 3), _dl_)
                if _key in _have:
                    continue
                _pad = next((p for p in _pads
                             if abs(p.global_x - _dx_) < 1e-3
                             and abs(p.global_y - _dy_) < 1e-3
                             and (_dl_ in p.layers or '*.Cu' in p.layers)), None)
                if _pad is None or pad_is_plated_through(_pad):
                    continue
                if off_board is not None and off_board(_pad.global_x, _pad.global_y):
                    continue
                _pl = next((l for l in _pad.layers
                            if l.endswith('.Cu') and not l.startswith('*')),
                           None)
                if _pl is None:
                    continue
                print(f"    fill-model: pad {_pad.component_ref}.{_pad.pad_number} "
                      f"reaches only a pinched fill island -- queued for repair")
                unconnected.append((_pad, _pl))
                _have.add(_key)
    except Exception as _e:
        print(f"    (fill-model pad check skipped: {_e})")
    if skipped_off_board:
        print(f"  Skipped {skipped_off_board} pad(s) OUTSIDE the board outline "
              f"(unreachable, no repair copper drawn, #291)")
    return unconnected
