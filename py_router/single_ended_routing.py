"""
Single-ended net routing functions.

Routes individual nets using A* pathfinding on a grid obstacle map.
"""
from __future__ import annotations

import env_knobs
import itertools
import math
import time
import numpy as np
from contextlib import contextmanager
from operator import attrgetter
from typing import Dict, List, Optional, Set, Tuple
from terminal_colors import YELLOW, GREEN, RESET
from mask_openings import keep as mask_keep, pad_asks
from routing_defaults import PAD_ENTRY_NECK_MM

from dataclasses import replace
from kicad_parser import (PCBData, Segment, Via, pad_is_plated_through,
                          plated_drill_exposed, flush_drill_peg, segment_layer_edits)
from routing_config import GridRouteConfig, GridCoord, own_net_hole_spacing
from via_span import via_layer_pair, via_kind
from routing_utils import build_layer_map, pad_rect_halfspan
from connectivity import (
    get_net_endpoints,
    get_multipoint_net_pads,
    get_copper_connected_terminal_groups,
    compute_component_mst_edges,
    on_grid_point,
)
from obstacle_map import get_same_net_through_hole_positions, same_net_partial_via_spans
from bresenham_utils import walk_line
import eight_ways
import open_ground
from geometry_utils import BoxIndex, pad_corner_radius, simplify_path
from area_clearance import (has_track_minimum as _area_has_track_minimum,
                            narrow_tracks as _area_narrow_tracks, track_minimum_at as _area_track_minimum)

# Import Rust router
import sys
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
from progress_stages import tick
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads

try:
    from grid_router import GridObstacleMap, GridRouter
except ImportError:
    GridObstacleMap = None
    GridRouter = None

def _unblock_debug() -> bool:
    """KICAD_UNBLOCK_DEBUG, from the read-once env_knobs cache.

    History: a module-level constant frozen at import (stale for a GUI process
    that set the var after load), then a per-call os.environ read (#382 E10) --
    which put an environ lookup inside hot per-via-record emit paths. The
    cache is the resolution of that tension: hot paths read a Python
    attribute, and an in-process setter calls env_knobs.refresh() to be seen
    (children spawned with a modified environment re-read at import).
    """
    return env_knobs.UNBLOCK_DEBUG


# Pads farther than this from a query point can't change a neck/merge decision:
# every caller thresholds the distance against a clearance/track-width margin that
# is well under a millimetre. Windowing to this radius keeps the result identical
# where it matters (the exact min for anything closer) while letting the numpy
# kernels skip the bulk of the board's pads. Generous (~10x the largest realistic
# margin) so routing stays byte-for-byte identical.
_FOREIGN_PAD_WINDOW = 5.0  # mm
_LAYER_OF = attrgetter('layer')
_GRAPHIC_OF = attrgetter('graphic')
_NET_OF = attrgetter('net_id')
_SEG_NUM_FIELDS = (attrgetter('start_x'), attrgetter('start_y'),
                   attrgetter('end_x'), attrgetter('end_y'))
_WIDTH_OF = attrgetter('width')
_VIA_NUM_FIELDS = (attrgetter('x'), attrgetter('y'), attrgetter('size'))
_DRILL_OF = attrgetter('drill')
# The sample-by-foreign sweeps below (_seg_foreign_pad_dist,
# _seg_foreign_seg_dist) run in ROW CHUNKS so that no matrix exceeds this
# many elements (512 KB of float64). Every element is computed from its own
# sample and its own foreign item, and the result is the min, so the chunked
# sweep is bit-identical to one matrix; what changes is what the allocator
# keeps. Each call's matrix was a different size, and macOS's malloc keeps a
# freed large block for reuse only by a block of its own size: a braid's
# smoother (41,000 calls) left 230 MB of freed matrices resident, and a
# probe of 300 sweep-shaped calls left 636 MB (random sizes) against 39 MB
# at this cap -- and ran faster (1.9 s vs 2.1 s; 64 KB chunks: 3.1 s).
# A call under the cap takes exactly the one-matrix path it always did.
_SWEEP_CHUNK = 65536


class _OutlinePads(list):
    """The (net id, pad) rows of a layer's pads with an outline of their own, and the box round each one's copper."""

    def __init__(self, rows):
        super().__init__(rows)
        self.boxes = []
        for _, p in self:
            xs = [p.global_x - p.size_x / 2.0, p.global_x + p.size_x / 2.0] + [q[0] for poly in p.polygons for q in poly]
            ys = [p.global_y - p.size_y / 2.0, p.global_y + p.size_y / 2.0] + [q[1] for poly in p.polygons for q in poly]
            self.boxes.append((min(xs), min(ys), max(xs), max(ys)))
        self.sides = np.asarray(self.boxes, dtype=float).reshape(-1, 4).T

    def reached(self, x1, y1, x2, y2):
        """(net id, pad, box) of the rows a straight piece comes within _FOREIGN_PAD_WINDOW of, in order: a few
        too many (its own box is asked), never one too few. A board can have such pads by the thousand."""
        rows = range(len(self))
        if len(self) > 8:       # (fewer are asked one by one sooner)
            lx, ly, hx, hy = self.sides
            R = _FOREIGN_PAD_WINDOW + 1e-6
            rows = np.nonzero((lx - max(x1, x2) <= R) & (min(x1, x2) - hx <= R)
                              & (ly - max(y1, y2) <= R) & (min(y1, y2) - hy <= R))[0]
        return [(*self[i], self.boxes[i]) for i in rows]


def _apart_at_least(box, x1, y1, x2, y2):
    """No point of a straight piece is nearer to a box than this (0 where it may touch it)."""
    lx, ly, hx, hy = box
    apart = math.hypot(max(lx - max(x1, x2), min(x1, x2) - hx, 0.0), max(ly - max(y1, y2), min(y1, y2) - hy, 0.0))
    vx, vy = x2 - x1, y2 - y1
    length = math.hypot(vx, vy)
    if length > 0.0:
        side = abs(vy * ((lx + hx) / 2.0 - x1) - vx * ((ly + hy) / 2.0 - y1))
        apart = max(apart, (side - ((hx - lx) * abs(vy) + (hy - ly) * abs(vx)) / 2.0) / length)
    return apart


def _pad_count(pcb_data):
    """How many pads the nets have, by which the arrays read of them are known to be the board's. Inside `spliced_copper`, where no pad comes or goes, it is
    counted once and not at each question."""
    its, read = pcb_data.pads_by_net, getattr(pcb_data, '_read_tracks', None)
    if read is None:
        return sum(map(len, its.values()))
    if read.pads[0] is not its:
        read.pads = its, sum(map(len, its.values()))
    return read.pads[1]


def _foreign_pad_arrays(pcb_data, layer):
    """Cached per-layer numpy arrays (net_id, cx, cy, half_x, half_y, corner_r,
    rot_cos, rot_sin, ext_x, ext_y) for every pad on `layer`. Pads never change
    during a route, so this is built once per board and reused across the
    millions of foreign-pad distance queries (the terminal graze/merge checks).
    `corner_r` makes the distance kernels model the pad as a rounded rect
    (accurate for circle/oval/roundrect, exact rect at r=0). `rot_cos`/`rot_sin`
    are the pad's rect_rotation (issue #356: kernels rotate query points into the
    pad's local frame, so tilted pads use their TRUE outline -- the old
    board-axis rect under-covered a tilted oval by up to half its long axis and
    the nudge passes re-bent tracks INTO the pad). `ext_x`/`ext_y` are the
    global-axis half-extents of the (possibly tilted) rect for windowing; equal
    to half_x/half_y for axis-aligned pads. Returns ten parallel arrays."""
    # #665: version the cache on the pads_by_net IDENTITY (+ pad count).
    # The docstring's "pads never change" was true of the FULL board, but a
    # windowed shallow copy (plane_pad_tap) REBINDS pads_by_net to a subset
    # while SHARING this cache dict -- its per-layer rebuild then poisoned
    # the parent's cache with window-only pad arrays, and later full-board
    # clearance checks (the cleanup passes' clears()) accepted copper
    # STRAIGHT THROUGH the invisible pads (the 24 pad-segment violations on
    # the iteration boards). Mirror the seg/via caches: signature tuple +
    # setattr REBIND on mismatch, so each pcb_data view owns its arrays.
    _sig = (id(pcb_data.pads_by_net), _pad_count(pcb_data))
    cache = getattr(pcb_data, '_foreign_pad_arr_cache', None)
    if cache is None or not isinstance(cache, tuple) or cache[0] != _sig:
        cache = (_sig, {})
        pcb_data._foreign_pad_arr_cache = cache
    cache = cache[1]
    arr = cache.get(layer)
    if arr is None:
        # #1046: a pad's layer list keeps KiCad's `F&B.Cu` token as written,
        # which is neither `layer` nor `*.Cu`, so the old membership test left
        # every such pad (a through-hole pad on F and B only) out of every
        # sampled foreign-pad check. Expanding against [layer] alone keeps the
        # old answer for `*.Cu` (every copper layer, so this one) and needs no
        # board layer list, which a hand-built PCBData may not carry.
        from net_queries import expand_pad_layers
        nids, cx, cy, hx, hy, cr = [], [], [], [], [], []
        rc, rs, ex, ey, lc = [], [], [], [], []
        custom = []  # (net_id, pad) -- exact-outline pads handled per-pad
        for nid, pads in pcb_data.pads_by_net.items():
            for pad in pads:
                if layer in expand_pad_layers(pad.layers, [layer]):
                    if getattr(pad, 'polygons', None):
                        # CUSTOM pad with real polygon outline(s): the rounded
                        # rect model would use its bounding box, which both
                        # over-blocks gating (phantom grazes, #232 family) and
                        # blinds remediation -- the re-bend/prune passes saw a
                        # 59um "deficit" where KiCad measures 1.5um and could
                        # not find any clearing bend (orangecrab U9). These
                        # pads are rare; they get the exact check_drc distance
                        # in the query kernels instead.
                        custom.append((nid, pad))
                        continue
                    nids.append(nid)
                    cx.append(pad.global_x); cy.append(pad.global_y)
                    half_x = pad.size_x / 2.0; half_y = pad.size_y / 2.0
                    hx.append(half_x); hy.append(half_y)
                    cr.append(pad_corner_radius(pad))
                    rot = getattr(pad, 'rect_rotation', 0.0) or 0.0
                    if rot:
                        c = math.cos(math.radians(rot)); s = math.sin(math.radians(rot))
                        rc.append(c); rs.append(s)
                        ex.append(abs(half_x * c) + abs(half_y * s))
                        ey.append(abs(half_x * s) + abs(half_y * c))
                    else:
                        rc.append(1.0); rs.append(0.0)
                        ex.append(half_x); ey.append(half_y)
                    lc.append(getattr(pad, 'local_clearance', 0.0) or 0.0)
        arr = (np.asarray(nids, dtype=np.int64), np.asarray(cx), np.asarray(cy),
               np.asarray(hx), np.asarray(hy), np.asarray(cr),
               np.asarray(rc), np.asarray(rs), np.asarray(ex), np.asarray(ey),
               np.asarray(lc), _OutlinePads(custom))
        cache[layer] = arr
    return arr


def _others(pcb_data, nids, net_id):
    """Which of the rows of an array of net ids are another net's: not NET_ID's, nor of the net whose copper counts as its own on this view of the board
    (`_own_too`: the partner of a pair, beside which the other is drawn, pull_straight._BesidePartner)."""
    too = getattr(pcb_data, '_own_too', None)
    return nids != net_id if too is None else (nids != net_id) & (nids != too)


def _near_of_others(pcb_data, net_id, nets, index, x1, y1, x2, y2, reach):
    """The rows of INDEX within REACH of a segment, and maybe some more, that are another net's (`_others`; NETS: the net of each row); None: ask them all (BoxIndex.along)"""
    near, own = index.along(x1, y1, x2, y2, reach), (net_id, getattr(pcb_data, '_own_too', None))
    return None if near is None else [k for k in near if nets[k] not in own]


def _custom_pad_min_dist(custom, net_id, pts, base_clearance=None,
                         net_clearances=None, area=None, layer=None, need=None, scoped=None, own_too=None):
    """Exact min edge distance from the sample points of one straight piece (its
    ends first and last) to the CUSTOM pads of other
    nets (check_drc.point_to_pad_distance -- the model kicad-cli agrees with to
    ~0.1um). Windowed by each pad's bbox + _FOREIGN_PAD_WINDOW; same
    base_clearance local-override and #436 net-class excess adjustments as
    the vectorized kernels. `need`: as _seg_foreign_pad_dist's, a pad whose box
    alone keeps the piece, or a point of it, that far away is not measured.

    Vectorised per pad: every windowed sample point against every
    polygon edge in one broadcast (the scalar point_to_segment_distance's
    formula, so the value is the walk's), the even-odd inside test the same
    way, so the answer is the per-point walk's minimum without visiting the
    points one by one (the per-sample loop dominated the smoothing pass on a
    board with custom pads: 20k calls, 8.4M abs() and 20k polygon walks for
    eight custom pads). Of an outline of very many sides those alone are asked
    that can be the nearest (check_drc._sides_near_box) or lie across the points'
    heights: the same answer. A single point (the point
    callers) keeps the scalar path: numpy set-up costs more than one walk.
    `layer`: the pads' mask openings there count too. `scoped` (config, own_type):
    a rule by net class or kind of item takes the class's place, as for the
    plain pads (_fold_scoped_pad_excess). Left out, a track was moved to 0.175 mm
    of such a pad where the board's rule for tracks asks 0.2."""
    if not custom:
        return 1e9
    line = tuple(float(v) for end in (pts[0], pts[-1]) for v in end)
    custom = custom.reached(*line)
    if not custom:
        return 1e9
    from check_drc import _MANY_SIDES, _polys_edge_arrays, _sides_near_box, _sides_of, point_to_pad_distance

    def _area_adj(pad, adj):
        # #1843: `area` = (AreaClearance, the moving copper's region, layer)
        if area is None or base_clearance is None:
            return adj
        a, own, layer = area
        ex_ = a.pair_excess(own, np.array([a.pad_index(pad, layer)]), base_clearance, layer)[0]
        if math.isnan(ex_):
            return adj
        lc = getattr(pad, 'local_clearance', 0.0) or 0.0
        return lc - base_clearance if lc > 0 else ex_

    def _past_base(nid, pad):
        """what the moving net keeps from the pad past `base_clearance`"""
        if base_clearance is None:
            return 0.0
        lc = getattr(pad, 'local_clearance', 0.0) or 0.0
        adj = max(lc - base_clearance, 0.0)
        if net_clearances and lc <= 0:          # (a pad's own clearance replaces its class's)
            adj = max(adj, net_clearances.get(nid, base_clearance) - base_clearance)
        if scoped is not None:
            ruled = _scoped_excess(scoped[0], net_id, (nid,), 'pad', base_clearance, layer, pad_types=(pad_kind(pad),), own_type=scoped[1])[0]
            if not math.isnan(ruled):
                adj = lc - base_clearance if lc > 0 else ruled
        return max(_area_adj(pad, adj), mask_keep(pad, layer) - base_clearance)
    if scoped is not None:
        from kicad_dru import pad_kind
    R = _FOREIGN_PAD_WINDOW
    best = 1e9
    if len(pts) <= 2:
        for nid, pad, _ in custom:
            if nid in (net_id, own_too):
                continue
            ex = pad.size_x / 2.0
            ey = pad.size_y / 2.0
            adj = _past_base(nid, pad)
            for (px, py) in pts:
                if abs(px - pad.global_x) > R + ex or abs(py - pad.global_y) > R + ey:
                    continue
                d = point_to_pad_distance(px, py, pad) - adj
                if d < best:
                    best = d
        return best
    PX = PY = None
    for nid, pad, box in custom:
        if nid in (net_id, own_too):
            continue
        ex = pad.size_x / 2.0
        ey = pad.size_y / 2.0
        adj = _past_base(nid, pad)
        if need is not None and _apart_at_least(box, *line) - adj >= need + 1e-9:
            continue
        if PX is None:
            P = np.asarray(pts, dtype=float).reshape(-1, 2)
            PX, PY = P[:, 0], P[:, 1]
        near = (np.abs(PX - pad.global_x) <= R + ex) & (np.abs(PY - pad.global_y) <= R + ey)
        if need is not None:                # (of a long piece past a large pad the points no nearer to its copper than what is asked say nothing)
            r = need + adj + 1e-9
            near &= (PX >= box[0] - r) & (PX <= box[2] + r) & (PY >= box[1] - r) & (PY <= box[3] + r)
        if not near.any():
            continue
        qx, qy = PX[near], PY[near]
        polys = getattr(pad, 'polygons', None)
        arrays = _polys_edge_arrays(polys) if polys else None
        if arrays is None:
            for px, py in zip(qx, qy):
                d = point_to_pad_distance(float(px), float(py), pad) - adj
                if d < best:
                    best = d
            continue
        many = len(arrays[0]) >= _MANY_SIDES
        if many:
            k = _sides_near_box(arrays, qx.min(), qy.min(), qx.max(), qy.max())
            arrays = [a[k] for a in arrays]
        ex1, ey1, edx, edy, el2 = arrays
        qx2, qy2 = qx[:, None], qy[:, None]
        degenerate = (el2 < 1e-10)[None, :]
        safe = np.where(degenerate, 1.0, el2[None, :])
        t = ((qx2 - ex1[None, :]) * edx[None, :] + (qy2 - ey1[None, :]) * edy[None, :]) / safe
        t = np.where(degenerate, 0.0, np.clip(t, 0.0, 1.0))
        ddx = qx2 - (ex1[None, :] + t * edx[None, :])
        ddy = qy2 - (ey1[None, :] + t * edy[None, :])
        d = np.sqrt(ddx * ddx + ddy * ddy).min(axis=1)
        for poly in polys:
            if len(poly) == 1:  # the walk measures a one-vertex polygon as a point; the edge arrays skip it
                d = np.minimum(d, np.sqrt((qx - poly[0][0]) ** 2 + (qy - poly[0][1]) ** 2))
        # inside any polygon = 0 (check_drc._point_in_poly's even-odd test over the vertex pairs (i, i-1))
        inside = np.zeros(qx.shape[0], dtype=bool)
        for poly in polys:
            if len(poly) < 2:
                continue
            if many and len(poly) >= _MANY_SIDES:
                xi, yi, _dx, _dy, _l, xj, yj = _sides_of(poly)
                k = np.nonzero((np.maximum(yi, yj) > qy.min()) & (np.minimum(yi, yj) <= qy.max()))[0]
                xi, yi, xj, yj = (a[k][None, :] for a in (xi, yi, xj, yj))
            else:
                Pp = np.asarray(poly, dtype=float)
                xi, yi = Pp[:, 0][None, :], Pp[:, 1][None, :]
                xj, yj = np.roll(Pp[:, 0], 1)[None, :], np.roll(Pp[:, 1], 1)[None, :]
            cond = (yi > qy2) != (yj > qy2)
            with np.errstate(divide='ignore', invalid='ignore'):
                xint = (xj - xi) * (qy2 - yi) / (yj - yi) + xi
            inside |= (np.count_nonzero(cond & (qx2 < xint), axis=1) & 1).astype(bool)
        d = np.where(inside, 0.0, d) - adj
        m = float(d.min())
        if m < best:
            best = m
    return best


def _pt_foreign_pad_dist(pcb_data, net_id, x, y, layer, base_clearance=None,
                         net_clearances=None, config=None, own_type='track'):
    """Min edge distance from point (x,y) on `layer` to any pad of a DIFFERENT net.
    The pad is modelled as a rounded rect (accurate for circle/oval/roundrect,
    exact rect at corner_r=0), so a round BGA ball is not over-approximated by its
    bounding-box corner. Vectorized + windowed (see _FOREIGN_PAD_WINDOW); exact
    for any distance within the window, which is all the callers ever look at.

    `base_clearance` (#326 B6): the clearance the CALLER will compare against
    (its config.clearance). When given, each pad's local/footprint clearance
    override above that base is SUBTRACTED from its distance, so the caller's
    unchanged `dist >= base + X` threshold enforces the pad's own requirement
    (an "effective distance"). Overrides are bounded well below the 5mm
    window, so windowing stays exact.

    `net_clearances` (#436, net_id -> class clearance mm): folds each foreign
    pad's netclass EXCESS over `base_clearance` into the effective distance the
    same way local_clearance is (whichever is larger wins), so a caller check
    `dist >= base_clearance + w/2` enforces KiCad's pairwise max(base, classF)
    against a pad in a wider (e.g. controlled-impedance) class. Inert when None.

    `config` / `own_type` (#1491): as `_seg_foreign_pad_dist`."""
    nids, cx, cy, hx, hy, cr, rc, rs, ex, ey, plc, custom = \
        _foreign_pad_arrays(pcb_data, layer)
    best_custom = _custom_pad_min_dist(custom, net_id, ((x, y),), base_clearance,
                                       net_clearances,
                                       area=_custom_area_ctx(config, x, y, x, y, layer),
                                       layer=layer, scoped=_custom_scoped_ctx(config, own_type),
                                       own_too=getattr(pcb_data, '_own_too', None))
    if cx.size == 0:
        return best_custom
    R = _FOREIGN_PAD_WINDOW
    # Expand the window by each pad's own half-extent (global axes, so tilted
    # pads window by their true bbox): a large pad's EDGE can be within R even
    # when its centre is past R. Then min edge distance is exact for anything
    # <= R (any excluded pad is > R away, beyond every caller's margin).
    near = (np.abs(cx - x) <= R + ex) & (np.abs(cy - y) <= R + ey) & _others(pcb_data, nids, net_id)
    if not near.any():
        return best_custom
    fcr = cr[near]
    # Rotate the query offset into each pad's local frame (R(-rot)); identity
    # for axis-aligned pads (cos=1, sin=0), exact tilted outline otherwise.
    ddx = x - cx[near]; ddy = y - cy[near]
    frc, frs = rc[near], rs[near]
    lx = np.abs(ddx * frc + ddy * frs)
    ly = np.abs(-ddx * frs + ddy * frc)
    dx = np.maximum(lx - (hx[near] - fcr), 0.0)
    dy = np.maximum(ly - (hy[near] - fcr), 0.0)
    d = np.hypot(dx, dy) - fcr
    if base_clearance is not None:
        excess = np.maximum(plc[near] - base_clearance, 0.0)
        if net_clearances:
            fcls = _net_excess(nids[near], net_clearances, None, base_clearance)
            # KiCad: a pad's own clearance replaces its net class's, below it as well (design_rules.override_clearance)
            excess = np.maximum(excess, np.where(plc[near] > 0, 0.0, fcls))
        excess = _fold_scoped_pad_excess(config, pcb_data, net_id, layer, near, nids,
                                         plc, excess, base_clearance, own_type)
        excess = _fold_area_pad_excess(config, pcb_data, net_id, x, y, x, y, layer,
                                       near, plc, excess, base_clearance, own_type)
        excess = _fold_bare_holes(config, pcb_data, layer, near, plc, excess, base_clearance, net_clearances)
        excess = _fold_mask_excess(pcb_data, layer, near, excess, base_clearance)
        d = d - excess
    return min(float(np.min(d)), best_custom)


def _foreign_pad_types(pcb_data, layer):
    """The pad types of `_foreign_pad_arrays(pcb_data, layer)`'s rows, in its
    order (#1491: a class/type-scoped rule may bind pads of one type), as an
    array of names cached on the same signature."""
    _sig = (id(pcb_data.pads_by_net), _pad_count(pcb_data))
    cache = getattr(pcb_data, '_foreign_pad_type_cache', None)
    if cache is None or cache[0] != _sig:
        cache = (_sig, {})
        pcb_data._foreign_pad_type_cache = cache
    got = cache[1].get(layer)
    if got is None:
        from kicad_dru import pad_kind
        from net_queries import expand_pad_layers
        got = np.array([pad_kind(pad)
                        for _nid, pads in pcb_data.pads_by_net.items() for pad in pads
                        if layer in expand_pad_layers(pad.layers, [layer])
                        and not getattr(pad, 'polygons', None)], dtype=object)
        cache[1][layer] = got
    return got


def _scoped_excess(config, net_id, nids, foreign_type, base_clearance, layer=None,
                   pad_types=None, own_type='track', orders=None):
    """#1491: per foreign item of `foreign_type` ('track', 'via' or 'pad',
    with `pad_types` per row for pads), the scoped rule's requirement for the
    moving net's `own_type` item against it, minus `base_clearance` (negative
    where the rule relaxes), or NaN where no scoped rule binds the pair -- or
    where a layer rule later in the file replaces it on `layer`, whose value
    `base_clearance` already is. All NaN without a scoped channel."""
    s = getattr(config, 'scoped_clearance', None)
    out = np.full(len(nids), np.nan)
    if s is None:
        return out
    lmap = getattr(config, 'layer_clearances', None) or {}
    own = int(net_id or 0)
    for i, nid in enumerate(nids):
        if int(nid) == own:
            continue
        pt = pad_types[i] if pad_types is not None else None
        if layer is not None and layer in s.sc.layered_layers:
            # #1897: a scoped rule whose (layer ...) clause names this layer,
            # where it is the pair's last match there
            lv = s.sc.layer_pair_value(own, own_type, int(nid), foreign_type,
                                       None, pt, layer)
            if lv is not None and layer in getattr(s.sc.resolve_pair(
                    own, own_type, int(nid), foreign_type, None, pt, 0.0, lmap,
                    s.fab_floor)[1], 'names', ()):
                out[i] = max(lv[0], s.fab_floor) - base_clearance
                if orders is not None:
                    orders[i] = lv[2]
                continue
        got = s.sc.pair_value(own, own_type, int(nid), foreign_type, None, pt)
        if got is None:
            continue
        if layer is not None and layer in s.sc.layer_rules_after(lmap, got[2]):
            continue
        out[i] = max(got[0], s.fab_floor) - base_clearance
        if orders is not None:
            orders[i] = got[2]
    return out


def _area_excess(config, pcb_data, net_id, x1, y1, x2, y2, layer, kind, arrays,
                 near, base_clearance, foreign_type, own_type='track',
                 pad_types=None, plc=None):
    """#1843: per `near` row of one of the cached foreign arrays (`kind`
    'seg', 'pad' or 'via', see `AreaClearance.rows_index`), the clearance a
    rule area binds the pair at minus `base_clearance` -- the moving copper
    (x1,y1)-(x2,y2) on `layer` or the row standing in the area -- else NaN.
    A class/type-scoped rule LATER in the file than the area's still binds
    its own pairs (NaN there, so its fold stands), and a pad's own override
    outranks every rule (`plc`). None without an area rule or when none
    binds, so callers stay on their own path."""
    area = getattr(config, 'area_clearance', None) if config is not None else None
    if area is None or base_clearance is None:
        return None
    own = area.own_index(x1, y1, x2, y2, layer)
    rows = area.rows_index(kind, layer, arrays)[near]
    if own < 0 and not (rows >= 0).any():
        return None
    ax = area.pair_excess(own, rows, base_clearance, layer)
    bound = ~np.isnan(ax)
    if not bound.any():
        return None
    if getattr(config, 'scoped_clearance', None) is not None:
        nids = np.asarray(arrays[0])[near]
        orders = np.full(len(nids), -1, dtype=np.int64)
        _scoped_excess(config, net_id, nids, foreign_type, base_clearance, layer,
                       pad_types=pad_types, own_type=own_type, orders=orders)
        pair = np.maximum(rows, own)
        ax = np.where(orders > area.order_of(pair), np.nan, ax)
    if plc is not None:
        ax = np.where(bound & (plc > 0), plc - base_clearance, ax)
    return ax


def _hole_rule_via_reach(pcb_data, hr, layer):
    """#1853: per row of `_foreign_via_arrays`, how far from the via's BODY
    another net's track must stand on `layer` for the board's hole_clearance
    rules: the rule's value less the via's ring, NaN where no rule binds its
    hole. Cached with the arrays' own signature."""
    vt = pcb_data.vias[-1] if pcb_data.vias else None
    sig = (len(pcb_data.vias), (vt.x, vt.y, vt.net_id) if vt is not None else None,
           id(hr))
    cache = getattr(pcb_data, '_hole_rule_via_cache', None)
    if cache is None or cache[0] != sig:
        cache = pcb_data._hole_rule_via_cache = (sig, {})
    got = cache[1].get(layer)
    if got is None:
        vals = []
        for v in pcb_data.vias:
            drill = float(getattr(v, 'drill', 0.0) or 0.0)
            rule = hr.via_value(v, layer) if drill > 0 else None
            size = float(getattr(v, 'size', 0.0) or 0.0)
            vals.append(math.nan if rule is None
                        else rule - max(0.0, (size - drill) / 2.0))
        got = cache[1][layer] = np.asarray(vals, dtype=float)
    return got


def _open_via_excess(config, base_clearance, layer, two_vias=False):
    """What the openings of vias ask over `base_clearance` of a via and a
    track on `layer`, or of TWO_VIAS, where the board leaves its vias open
    (mask_openings.OpenVias); None on every other board, and where they ask
    no more."""
    sc = getattr(config, 'scoped_clearance', None) if config is not None else None
    asked = sc.sc.open_vias if sc is not None and base_clearance is not None else None
    if asked is None or layer is not None and layer not in asked.layers:
        return None
    more = (asked.via if two_vias else asked.track) - base_clearance
    return more if more > 0 else None


def _hole_via_excess(config, pcb_data, near, base_clearance, layer, own_type='track'):
    """#1853: per `near` row of the foreign via arrays, what the board's
    hole_clearance rules ask between the moving copper and the via's body
    over `base_clearance`; NaN where they ask no more. The router holds a
    track off another net's via hole at the rule (`hole_rule_routing`), so a
    pass that measures the pair at the copper clearance alone moves the track
    back inside it. A moving VIA (`own_type` 'via') brings a hole of its own:
    the foreign via's copper stands off it at the rule too. And what the
    openings of vias ask on a board that leaves them open
    (`_open_via_excess`). None where neither does, so callers stay on their
    own path."""
    hr = getattr(config, 'hole_rules', None) if config is not None else None
    opened = _open_via_excess(config, base_clearance, layer, own_type == 'via')
    if hr is None or base_clearance is None:
        return None if opened is None else np.full(len(_foreign_via_arrays(pcb_data)[0][near]), opened)
    out = _hole_rule_via_reach(pcb_data, hr, layer)[near] - base_clearance
    if opened is not None:
        out = np.fmax(out, opened)
    own = _own_via_hole_excess(config, hr, base_clearance) if own_type == 'via' else None
    if own is not None:
        out = np.fmax(out, own)
    out = np.where(out > 0, out, np.nan)
    return out if (~np.isnan(out)).any() else None


def _pad_hole_rows(pcb_data, hr, layer, kind):
    """(net id, both ends of the hole's axis, its radius, the rule's value) as
    arrays: the drilled pads whose hole a hole_clearance rule of the board
    holds another net's ``kind`` of copper off on `layer`
    (`RoutedHoleRules.pad_value`). Cached per rule set, layer and kind."""
    from kicad_parser import pad_drill_capsule
    sig = (_pad_count(pcb_data), id(hr))
    cache = getattr(pcb_data, '_pad_hole_rule_cache', None)
    if cache is None or cache[0] != sig:
        cache = pcb_data._pad_hole_rule_cache = (sig, {})
    got = cache[1].get((layer, kind))
    if got is None:
        rows = []
        for nid, pads in pcb_data.pads_by_net.items():
            for pad in pads:
                far = hr.pad_value(pad, layer, kind) if (getattr(pad, 'drill', 0) or 0) > 0 else None
                if far is not None:
                    a, b, r = pad_drill_capsule(pad)
                    rows.append((nid, *a, *b, r, far))
        got = cache[1][(layer, kind)] = np.asarray(rows, dtype=float).reshape(-1, 7).T
    return got


def _seg_pad_hole_rule_dist(config, pcb_data, net_id, x1, y1, x2, y2, layer, base_clearance, own_type='track'):
    """How far a segment's axis stands from the nearest HOLE of another net's
    pad that a hole_clearance rule of the board binds, less what the rule asks
    above `base_clearance` (the pad's copper is `_seg_foreign_pad_dist`'s own):
    the router holds a track off that hole at the rule (`stamp_hole_rule_pad_
    holes`), and round a pad with a narrow ring that is more than the
    clearance. 1e9 without such a rule."""
    hr = getattr(config, 'hole_rules', None) if config is not None else None
    if hr is None or base_clearance is None:
        return 1e9
    nid, ax, ay, bx, by, r, far = _pad_hole_rows(pcb_data, hr, layer, own_type)
    R = _FOREIGN_PAD_WINDOW
    near = ((np.maximum(ax, bx) + r >= min(x1, x2) - R) & (np.minimum(ax, bx) - r <= max(x1, x2) + R) &
            (np.maximum(ay, by) + r >= min(y1, y2) - R) & (np.minimum(ay, by) - r <= max(y1, y2) + R) & _others(pcb_data, nid, net_id))
    if not near.any():
        return 1e9
    d = _seg_capsule_axis_dist(x1, y1, x2, y2, ax[near], ay[near], bx[near], by[near])
    return float(np.min(d - r[near] - far[near] + base_clearance))


def _own_via_hole_excess(config, hr, base_clearance):
    """#1853: what the rules ask between the body of a via this run lays and
    another net's copper over `base_clearance` (its hole to that copper at
    the rule, less its own ring), or None."""
    rule = hr.new_via_value()
    if rule is None or base_clearance is None:
        return None
    ring = max(0.0, (float(config.via_size) - float(config.via_drill)) / 2.0)
    more = rule - ring - base_clearance
    return more if more > 0 else None


def _raise_excess(excess, more):
    """#1853: a hole rule is one more floor on the pair, beside its copper
    clearance: where `more` binds (not NaN) the larger of it and `excess`
    stands. `excess` unchanged for `more` None."""
    if more is None:
        return excess
    base = excess if excess is not None else np.zeros(len(more))
    return np.where(np.isnan(more), base, np.maximum(base, more))


def _coupled_excess(config, net_id, nids, kind, base_clearance, layer=None):
    """#1630: per foreign item, where it is `net_id`'s own diff-pair partner
    and a rule binding the pair sets their clearance (config.
    coupled_pair_clearances: #1293, #1526, #1542), that value minus
    `base_clearance` (negative where it relaxes); NaN elsewhere. `kind` is
    'track' (a track), 'layer' (a via) or 'pad', as `coupled_pair_value`
    reads it. All NaN without such a rule -- the router builds the pair at
    that value, so a pass that measures it at the class moves it off."""
    out = np.full(len(nids), np.nan)
    cpc = getattr(config, 'coupled_pair_clearances', None) if config is not None else None
    if not cpc or not len(nids):
        return out
    own = int(net_id or 0)
    nids = np.asarray(nids)
    for key in cpc:
        if own not in key or len(key) != 2:
            continue
        other = next(iter(key - {own}))
        v = config.coupled_pair_value(own, other, kind, layer)
        if v is not None:
            out[nids == other] = v - base_clearance
    return out


def _fold_scoped_excess(excess, scoped):
    """#1491/#1561: where a scoped rule binds (`scoped` not NaN) its value
    REPLACES the class term in `excess` (None = no class term); elsewhere
    `excess` stands. Returns `excess` unchanged when nothing binds."""
    bound = ~np.isnan(scoped)
    if not bound.any():
        return excess
    base = excess if excess is not None else np.zeros(len(scoped))
    return np.where(bound, scoped, base)


def _fold_scoped_pad_excess(config, pcb_data, net_id, layer, near, nids, plc,
                            excess, base_clearance, own_type='track'):
    """#1491: a class/type-scoped rule REPLACES the class term in `excess` for
    the foreign pads (`near` rows of the pad arrays) it binds; a pad's own
    override still outranks it. `excess` unchanged without a scoped channel
    or a binding rule."""
    if config is None or getattr(config, 'scoped_clearance', None) is None:
        return excess
    types = _foreign_pad_types(pcb_data, layer)[near]
    sx_ = _scoped_excess(config, net_id, nids[near], 'pad', base_clearance, layer,
                         pad_types=types, own_type=own_type)
    bound = ~np.isnan(sx_)
    if not bound.any():
        return excess
    # KiCad: a pad override returns before any rule is read
    scoped_x = np.where(plc[near] > 0, plc[near] - base_clearance, np.nan_to_num(sx_))
    return np.where(bound, scoped_x, excess)


def _fold_area_pad_excess(config, pcb_data, net_id, x1, y1, x2, y2, layer, near,
                          plc, excess, base_clearance, own_type='track'):
    """#1843: `_area_excess` over the foreign pads (`near` rows of the pad
    arrays), folded into `excess`: the area's value replaces the class term
    where it binds. `excess` unchanged without an area rule."""
    if config is None or getattr(config, 'area_clearance', None) is None:
        return excess
    types = None
    if getattr(config, 'scoped_clearance', None) is not None:
        types = _foreign_pad_types(pcb_data, layer)[near]
    ax = _area_excess(config, pcb_data, net_id, x1, y1, x2, y2, layer, 'pad',
                      _foreign_pad_arrays(pcb_data, layer), near, base_clearance, 'pad',
                      own_type=own_type, pad_types=types, plc=plc[near])
    return excess if ax is None else _fold_scoped_excess(excess, ax)


def _fold_mask_excess(pcb_data, layer, near, excess, base_clearance):
    """What the foreign pads' mask openings ask past `base_clearance`
    (mask_openings), beside `excess`: no clearance rule, so none replaces it
    and it replaces none -- the larger of the two."""
    from mask_openings import pad_rows
    rows = pad_rows(pcb_data, layer)
    return excess if rows is None else np.maximum(excess, rows[near] - base_clearance)


def _fold_bare_holes(config, pcb_data, layer, near, plc, excess, base_clearance, net_clearances):
    """#2304: the unplated holes with no copper round them ask the run's own
    clearance of the moving net, whatever its class or theirs asks of copper
    (`base_clearance` holds the moving net's class): KiCad grades them by the
    hole clearance alone, which the passes ask of the holes themselves. A
    clearance the pad itself carries stands."""
    if config is None or not (net_clearances or base_clearance > config.clearance + 1e-9):
        return excess
    from kicad_dru import BARE_HOLE
    bare = _foreign_pad_types(pcb_data, layer)[near] == BARE_HOLE
    return np.where(bare & (plc[near] <= 0), config.clearance - base_clearance, excess) if bare.any() else excess


def _custom_scoped_ctx(config, own_type):
    """What `_custom_pad_min_dist` needs to hold a custom pad to a rule by net class or kind of item; None where the board has none."""
    return (config, own_type) if getattr(config, 'scoped_clearance', None) is not None else None


def _custom_area_ctx(config, x1, y1, x2, y2, layer):
    """#1843: what `_custom_pad_min_dist` needs to hold a custom pad to a
    rule area's value: (the area, the moving copper's region, layer)."""
    area = getattr(config, 'area_clearance', None) if config is not None else None
    if area is None:
        return None
    return (area, area.own_index(x1, y1, x2, y2, layer), layer)


def _pad_index(pcb_data, layer):
    """(the net of each row of _foreign_pad_arrays, the index of their boxes, the most that a pad's own clearance or its mask opening asks), kept with the rows"""
    nids, cx, cy, *_shape, ex, ey, plc, _custom = _foreign_pad_arrays(pcb_data, layer)
    kept, key = pcb_data._foreign_pad_arr_cache[1], ('by place', layer)
    if key not in kept:
        from mask_openings import pad_rows
        index, asked = BoxIndex(0.0), [a for a in (plc, pad_rows(pcb_data, layer)) if a is not None and a.size]
        for x, y, u, v in zip(*(a.tolist() for a in (cx, cy, ex, ey))):
            index.add(x - u, y - v, x + u, y + v)
        kept[key] = nids.tolist(), index, max((float(a.max()) for a in asked), default=0.0)
    return kept[key]


def _seg_foreign_pad_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                          base_clearance=None, net_clearances=None, config=None,
                          own_type='track', need=None, near_to=None, classes_ask=None):
    """Min foreign-pad edge distance sampled along a (short, terminal) segment.
    Pads are modelled as rounded rects (corner_r), so round/oval/roundrect pads --
    e.g. BGA balls -- use their true outline, not the bounding-box corner that
    manufactures phantom grazes (#315). Vectorized: windows pads to the segment's
    bbox + margin, then evaluates ALL sample points against them in one matrix op.
    `base_clearance` (#326 B6): see _pt_foreign_pad_dist -- subtracts each pad's
    local-clearance excess so unchanged caller thresholds honor overrides.
    `net_clearances` (#436): see _pt_foreign_pad_dist -- also folds each foreign
    pad's netclass excess so cross-class pad grazes are enforced.
    `config` (#1491): its class/type-scoped .kicad_dru rules replace the class
    term for the pads they bind against the moving net's `own_type` item
    ('track', or 'via' for a via probed as a zero-length segment).
    `near_to`, with `need`: a list that is told which pad came nearer than
    `need`: (ax, ay, bx, by, far, of), a line inside the pad's copper, how far
    round it the pad and its excess reach at the least, and the array it was
    read from (_foreign_pad_arrays' second).
    `classes_ask`, with `need`: _seg_foreign_via_dist's."""
    nids, cx, cy, hx, hy, cr, rc, rs, ex, ey, plc, custom = \
        _foreign_pad_arrays(pcb_data, layer)
    n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.02) + 1)
    _t = np.linspace(0.0, 1.0, n + 1)
    sx = x1 + (x2 - x1) * _t
    sy = y1 + (y2 - y1) * _t
    best_custom = min(_custom_pad_min_dist(
        custom, net_id, np.column_stack((sx, sy)), base_clearance, net_clearances,
        area=_custom_area_ctx(config, x1, y1, x2, y2, layer), layer=layer, need=need,
        scoped=_custom_scoped_ctx(config, own_type), own_too=getattr(pcb_data, '_own_too', None)),
        # #1853: the holes of the pads at the rules binding them
        _seg_pad_hole_rule_dist(config, pcb_data, net_id, x1, y1, x2, y2, layer, base_clearance, own_type))
    if cx.size == 0:
        return best_custom
    near = None
    if classes_ask is not None:
        nets, index, asks = _pad_index(pcb_data, layer)
        near = _near_of_others(pcb_data, net_id, nets, index, x1, y1, x2, y2, need + max(0.0, max(asks, classes_ask) - base_clearance))
        if near == []:
            return best_custom
    if near is None:
        R = _FOREIGN_PAD_WINDOW
        # Pad bbox (centre +/- global half-extent, true bbox for tilted pads) must
        # reach within R of the segment bbox; a pad excluded here is > R from every
        # sample point on the segment.
        near = ((cx + ex >= min(x1, x2) - R) & (cx - ex <= max(x1, x2) + R) &
                (cy + ey >= min(y1, y2) - R) & (cy - ey <= max(y1, y2) + R) & _others(pcb_data, nids, net_id))
        if not near.any():
            return best_custom
    fcx, fcy, fhx, fhy, fcr = cx[near], cy[near], hx[near], hy[near], cr[near]
    frc, frs = rc[near], rs[near]
    excess = None
    if base_clearance is not None:
        excess = np.maximum(plc[near] - base_clearance, 0.0)
        if net_clearances:
            fcls = _net_excess(nids[near], net_clearances, None, base_clearance)
            # KiCad: a pad's own clearance replaces its net class's, below it as well (design_rules.override_clearance)
            excess = np.maximum(excess, np.where(plc[near] > 0, 0.0, fcls))
        excess = _fold_scoped_pad_excess(config, pcb_data, net_id, layer, near, nids,
                                         plc, excess, base_clearance, own_type)
        excess = _fold_area_pad_excess(config, pcb_data, net_id, x1, y1, x2, y2, layer,
                                       near, plc, excess, base_clearance, own_type)
        excess = _fold_bare_holes(config, pcb_data, layer, near, plc, excess, base_clearance, net_clearances)
        # #1630: the partner's pad at the rule binding the pair; a pad's own
        # override still outranks it
        cx_ = _coupled_excess(config, net_id, nids[near], 'pad', base_clearance, layer)
        excess = _fold_scoped_excess(
            excess, np.where(plc[near] > 0, np.nan, cx_))
        excess = _fold_mask_excess(pcb_data, layer, near, excess, base_clearance)
    if need is not None:
        # A caller that only compares with `need` (see _seg_dist_need): a pad whose exact lower bound (the bound of
        # the prune below) is need + 1e-9 or more cannot take the minimum below need, so only the others are swept;
        # below need the value is bit-identical to the full sweep's.
        vx, vy = x2 - x1, y2 - y1
        L2 = vx * vx + vy * vy
        if L2 > 0.0:
            t = np.clip(((fcx - x1) * vx + (fcy - y1) * vy) / L2, 0.0, 1.0)
            lb = np.hypot(fcx - (x1 + t * vx), fcy - (y1 + t * vy))
        else:
            lb = np.hypot(fcx - x1, fcy - y1)
        lb = lb - (np.hypot(np.maximum(fhx - fcr, 0.0), np.maximum(fhy - fcr, 0.0)) + fcr)
        if excess is not None:
            lb = lb - excess
        keep = lb < need + 1e-9
        if not keep.any():
            return min(float(np.min(lb)), best_custom)
        fcx, fcy, fhx, fhy, fcr = fcx[keep], fcy[keep], fhx[keep], fhy[keep], fcr[keep]
        frc, frs = frc[keep], frs[keep]
        if excess is not None:
            excess = excess[keep]
    elif fcx.size > 4 and sx.size > 4:
        # Exact prune: a
        # pad's rounded rect lies within hypot(hx-r, hy-r) + r of its centre
        # (inner extents floored at 0), so the segment-to-centre distance
        # minus that radius (minus its excess) is
        # a lower bound on every sampled distance to it. Evaluate the pad of
        # least bound in full; a pad whose bound exceeds that pad's sampled
        # minimum cannot hold the minimum, so the result is unchanged.
        vx, vy = x2 - x1, y2 - y1
        L2 = vx * vx + vy * vy
        if L2 > 0.0:
            t = np.clip(((fcx - x1) * vx + (fcy - y1) * vy) / L2, 0.0, 1.0)
            lb = np.hypot(fcx - (x1 + t * vx), fcy - (y1 + t * vy))
        else:
            lb = np.hypot(fcx - x1, fcy - y1)
        lb = lb - (np.hypot(np.maximum(fhx - fcr, 0.0), np.maximum(fhy - fcr, 0.0)) + fcr)
        if excess is not None:
            lb = lb - excess
        j = int(np.argmin(lb))
        ddx = sx - fcx[j]
        ddy = sy - fcy[j]
        lx = np.abs(ddx * frc[j] + ddy * frs[j])
        ly = np.abs(-ddx * frs[j] + ddy * frc[j])
        dj = np.hypot(np.maximum(lx - (fhx[j] - fcr[j]), 0.0),
                      np.maximum(ly - (fhy[j] - fcr[j]), 0.0)) - fcr[j]
        if excess is not None:
            dj = dj - excess[j]
        keep = lb <= float(np.min(dj)) + 1e-9
        keep[j] = True
        fcx, fcy, fhx, fhy, fcr = fcx[keep], fcy[keep], fhx[keep], fhy[keep], fcr[keep]
        frc, frs = frc[keep], frs[keep]
        if excess is not None:
            excess = excess[keep]
    # Rounded-rect signed distance in each pad's LOCAL frame (query offsets
    # rotated by R(-rot); identity for axis-aligned pads): shrink the
    # half-extents by the corner radius, take the outside distance to that
    # inner rect, then subtract the radius.
    rows = max(1, _SWEEP_CHUNK // fcx.size)     # see _SWEEP_CHUNK
    best = math.inf
    for r0 in range(0, sx.size, rows):
        sxc, syc = sx[r0:r0 + rows], sy[r0:r0 + rows]
        ddx = sxc[:, None] - fcx[None, :]
        ddy = syc[:, None] - fcy[None, :]
        lx = np.abs(ddx * frc[None, :] + ddy * frs[None, :])
        ly = np.abs(-ddx * frs[None, :] + ddy * frc[None, :])
        dx = np.maximum(lx - (fhx[None, :] - fcr[None, :]), 0.0)
        dy = np.maximum(ly - (fhy[None, :] - fcr[None, :]), 0.0)
        d = np.hypot(dx, dy) - fcr[None, :]
        if excess is not None:
            d = d - excess[None, :]
        least = float(np.min(d))
        if near_to is not None and least < min(need, best):
            k = int(np.argmin(d)) % fcx.size
            half, r = abs(fhx[k] - fhy[k]), min(fhx[k], fhy[k])
            ux, uy = (frc[k] * half, frs[k] * half) if fhx[k] >= fhy[k] else (-frs[k] * half, frc[k] * half)
            near_to[:] = [*map(float, (fcx[k] - ux, fcy[k] - uy, fcx[k] + ux, fcy[k] + uy, r + (0.0 if excess is None else excess[k]))), cx]
        best = min(best, least)
    return min(best, best_custom)


def _foreign_seg_arrays(pcb_data, layer, net_id=None):
    """Cached per-layer numpy arrays (net_id, x1, y1, x2, y2, half_width) for every
    routed SEGMENT on `layer`, plus every VIA folded in as a degenerate (zero-length)
    segment of half_width = via radius. Unlike pads, copper changes as nets route, so
    the cache is keyed on the (segment, via) counts and rebuilt when they change.
    Counts alone go stale across rip-reroute (#339: a ripped net re-adds the SAME
    number of segments at new coordinates -- cynthion's refit judged a via against
    MEZZANINE5's OLD track), so the tail elements' geometry joins the signature."""
    # #803: count + TAIL is not enough either. It cannot see an IN-PLACE field
    # mutation of a segment ALREADY in the list -- apply_stub_layer_switch
    # rewrites seg.layer in place ("segments will be modified in place", see
    # stub_layer_switching), which changes which layer's array a segment belongs
    # to while leaving lengths and the tail object identical. It also omitted
    # end_y, layer and width outright. This cache feeds _seg_foreign_seg_dist,
    # hence _unblock_via_refit, which decides the SIZE of a shipped via -- the
    # #339 failure it was hardened against ("cynthion's refit judged a via
    # against MEZZANINE5's OLD track") in a form the #339 fix still admits.
    # Fold the mutable geometry of the tail in, and a cheap whole-list digest of
    # the fields the arrays are BUILT from, so an in-place edit moves the
    # signature.
    segs, vias = pcb_data.segments, pcb_data.vias
    cache = getattr(pcb_data, '_foreign_seg_arr_cache', None)
    # A pass that edits only one net's copper may pin the cache to that net
    # (`_foreign_seg_arr_pin`, smooth_octolinear_chains): for a query about
    # that net its arrays are
    # still exact -- the net's own rows are the ones every query masks out,
    # and nothing else moved -- so they serve without a check or a rebuild.
    if (net_id is not None and cache is not None
            and getattr(pcb_data, '_foreign_seg_arr_pin', None) == net_id):
        sig = cache[0]
    else:
        sig = _foreign_seg_base_sig(pcb_data)
    # The whole-list digest below is O(segments) per call. A caller that
    # never edits copper in place and DROPS the cache itself at every
    # splice (smooth_octolinear_chains: `_foreign_seg_arr_cache = None`
    # per commit) may declare the cache TRUSTED between its own
    # invalidations, and the digest is skipped: 23.6k calls on a
    # 2.5k-segment board spent 16 s of a 46 s braid validating a cache
    # that was never stale (2026-09-06). The identity of the list, its
    # length and its tail are still checked. Unset (the default), every
    # call pays the #803 digest as before.
    # Inside a `fixed_copper` scope the digest was taken once, at its entry,
    # and the copper has not changed since: the cache built or checked there
    # is current while the cheap part above still matches it.
    if cache is not None and sig is cache[0]:
        pass                                    # pinned (above)
    elif getattr(pcb_data, '_foreign_seg_arr_trust', False):
        pass
    elif (cache is not None and getattr(pcb_data, '_foreign_seg_arr_fixed', None) == sig
          and cache[0][:len(sig)] == sig):
        sig = cache[0]
    else:
        sig = sig + _foreign_seg_digest(segs, vias)
    if cache is None or cache[0] != sig:
        cache = (sig, {})
        pcb_data._foreign_seg_arr_cache = cache
    per_layer = cache[1]
    arr = per_layer.get(layer)
    if arr is None:
        # One pass over the copper per cache drop, every layer's rows at once:
        # the smoothing pass drops the cache at every splice and
        # then asks for the layers of the chain it moved one by one, so each
        # splice paid one full Python pass over the segments PER LAYER (777
        # rebuilds, 6.4M list appends, about a third of a dense board's
        # smoothing pass). The rows of a layer are its segments in list
        # order, then every via, exactly as before.
        snap = per_layer.get('_all')
        if snap is None:
            snap = _copper_snapshot(pcb_data)
            if snap is not None:
                per_layer['_all'] = snap
        if snap is None:
            segs = pcb_data.segments
            lay = np.asarray([s.layer for s in segs], dtype=object)
            s_nid = np.asarray([s.net_id for s in segs], dtype=np.int64)
            s_ax = np.asarray([s.start_x for s in segs], dtype=float)
            s_ay = np.asarray([s.start_y for s in segs], dtype=float)
            s_bx = np.asarray([s.end_x for s in segs], dtype=float)
            s_by = np.asarray([s.end_y for s in segs], dtype=float)
            s_hw = np.asarray([(s.width if s.width > 0 else 0.0) / 2.0 for s in segs], dtype=float)
            vias = pcb_data.vias
            v_nid = np.asarray([v.net_id for v in vias], dtype=np.int64)
            v_x = np.asarray([v.x for v in vias], dtype=float)
            v_y = np.asarray([v.y for v in vias], dtype=float)
            # A via spans its drilled layers; treat every via as present on every copper
            # layer (a conservative over-approximation -- it only ever necks MORE).
            v_hw = np.asarray([(v.size if getattr(v, 'size', 0) and v.size > 0 else 0.0) / 2.0
                               for v in vias], dtype=float)
            # #908: which rows are a FOOTPRINT'S OWN copper, and which nets that
            # copper is the intended conductor for. A net tie's bridge is net 0, so
            # the plain `nid != net_id` test below calls it foreign to the very
            # nets it exists to join -- and the terminal SHORT gate then rejects
            # every rescue that lands on the tie pad ("terminal copper would
            # OVERLAP a foreign track/via"). Recorded per layer as the row
            # indices of the lifted graphic segments, and dies with these arrays.
            g_idx = [i for i, s in enumerate(segs) if getattr(s, 'graphic', False)]
            g_lift = []
            if g_idx:
                _own_pad_nets = _cached_own_pad_nets(pcb_data, (id(segs), id(getattr(pcb_data, 'footprints', None)),
                                                                len(g_idx), sum(id(segs[i]) for i in g_idx)))
                for i in g_idx:
                    _lift = _own_pad_nets.get(id(segs[i]))
                    if _lift:
                        g_lift.append((i, _lift))
            snap = (lay, s_nid, s_ax, s_ay, s_bx, s_by, s_hw, v_nid, v_x, v_y, v_hw, g_lift)
            per_layer['_all'] = snap
        lay, s_nid, s_ax, s_ay, s_bx, s_by, s_hw, v_nid, v_x, v_y, v_hw, g_lift = snap
        mask = (lay == layer) if lay.size else np.zeros(0, dtype=bool)
        if g_lift:
            pos = np.cumsum(mask) - 1
            _g_rows = [int(pos[i]) for i, _ in g_lift if mask[i]]
            _g_nets = [_lift for i, _lift in g_lift if mask[i]]
        else:
            _g_rows, _g_nets = [], []
        per_layer[(layer, 'giftrows')] = (_g_rows, _g_nets)
        arr = (np.concatenate((s_nid[mask], v_nid)), np.concatenate((s_ax[mask], v_x)),
               np.concatenate((s_ay[mask], v_y)), np.concatenate((s_bx[mask], v_x)),
               np.concatenate((s_by[mask], v_y)), np.concatenate((s_hw[mask], v_hw)))
        per_layer[layer] = arr
        # the per-item bounding boxes _seg_foreign_seg_dist windows on,
        # once per rebuild instead of four array ops per query (23.6k
        # queries per braid smoothing pass, 2026-09-06)
        _n, _ax, _ay, _bx, _by, _hw = arr
        per_layer[(layer, 'bbox')] = (np.minimum(_ax, _bx) - _hw,
                                      np.maximum(_ax, _bx) + _hw,
                                      np.minimum(_ay, _by) - _hw,
                                      np.maximum(_ay, _by) + _hw)
    return arr


def _foreign_seg_base_sig(pcb_data):
    """The cheap part of _foreign_seg_arrays' cache key: the copper lists'
    identity and lengths, and their last items' geometry."""
    segs, vias = pcb_data.segments, pcb_data.vias
    tail = segs[-1] if segs else None
    vtail = vias[-1] if vias else None
    return (len(segs), len(vias), id(segs), id(vias),
            (tail.start_x, tail.start_y, tail.end_x, tail.end_y,
             tail.layer, tail.width, tail.net_id) if tail is not None else None,
            (vtail.x, vtail.y, vtail.size, vtail.net_id) if vtail is not None else None)


def _foreign_seg_digest(segs, vias):
    """The O(copper) part (#803): which items, and how many in-place layer
    rewrites the board's segments have had. A layer rewritten in place keeps
    every list, length, tail and id, which is why #803 added this part; the
    rewrites now announce themselves (kicad_parser.note_segment_layer_edit),
    so the count stands for the hash of every segment's layer it replaces
    (6.5 ms a check on a 100k-segment board, ~5,400 checks a route step)."""
    return (sum(map(id, segs)), sum(map(id, vias)), segment_layer_edits())


def _seg_columns(seq):
    """(layer, net, x1, y1, x2, y2, half_width) arrays of the segments `seq`,
    each read at C speed: the values the per-item comprehensions read, the
    half width `(w if w > 0 else 0.0) / 2.0` as the same float operations."""
    n = len(seq)
    lay = np.fromiter(map(_LAYER_OF, seq), dtype=object, count=n)
    nid = np.fromiter(map(_NET_OF, seq), dtype=np.int64, count=n)
    ax, ay, bx, by = (np.fromiter(map(f, seq), dtype=float, count=n)
                      for f in _SEG_NUM_FIELDS)
    w = np.fromiter(map(_WIDTH_OF, seq), dtype=float, count=n)
    return lay, nid, ax, ay, bx, by, np.where(w > 0, w, 0.0) / 2.0


def _via_columns(seq):
    """(net, x, y, radius, drill's radius) arrays of the vias SEQ, each read at C speed"""
    n = len(seq)
    nid = np.fromiter(map(_NET_OF, seq), dtype=np.int64, count=n)
    x, y, size = (np.fromiter(map(f, seq), dtype=float, count=n) for f in _VIA_NUM_FIELDS)
    drill = np.fromiter((d or 0.0 for d in map(_DRILL_OF, seq)), dtype=float, count=n)
    return nid, x, y, size / 2, drill / 2


class _ReadTracks:
    """What was read of each track, for as long as none is changed where it stands (`spliced_copper`): `columns` has _seg_columns' answer of a list of tracks, and reads those of them it has not
    had before. `pads`: (pads_by_net, how many pads those are), _pad_count's."""

    def __init__(self):
        self.row, self.tracks, self.cols, self.pads = {}, [], None, (None, 0)

    def columns(self, seq):
        rows = np.fromiter(map(self.row.get, map(id, seq), itertools.repeat(-1)), dtype=np.int64, count=len(seq))
        at = np.flatnonzero(rows < 0)
        if at.size or self.cols is None:
            new = [seq[k] for k in at.tolist()]
            its, n = _seg_columns(new), len(self.tracks)
            m = n + len(new)
            if self.cols is None:
                self.cols = [np.empty(0, c.dtype) for c in its]
            if m > len(self.cols[0]):       # (with room for those to come: an array of its own size for each would be left lying by the allocator, see _SWEEP_CHUNK)
                self.cols = [np.concatenate((c[:n], np.empty(m - n + m // 4, c.dtype))) for c in self.cols]
            for c, v in zip(self.cols, its):
                c[n:m] = v
            rows[at] = np.arange(n, m)
            self.row.update((id(s), k) for k, s in enumerate(new, n))
            self.tracks += new              # (kept, so that no later track gets the id of one)
        return [c[rows] for c in self.cols]


def _copper_snapshot(pcb_data):
    """_foreign_seg_arrays' whole-board snapshot, the copper ART read once.

    Copper art is input no pass edits (#337; `_net_stub_ends_key` relies on
    the same), so its rows are a function of which art objects the list holds,
    in order: they are kept on pcb_data (`_foreign_art_cols_cache`, keyed on the art's
    ids, holding the objects so no id is reused under it) and only the routed
    segments are read per rebuild. On a board whose 89k art segments stand
    beside 11k routed ones a rebuild read 100k segments seven times per copper
    change. Inside `spliced_copper` only the tracks that are new, and no via. The
    rows come out in list order, as before. None when a segment
    lacks a field (the caller then builds the snapshot per item)."""
    read = getattr(pcb_data, '_read_tracks', None)
    segs = pcb_data.segments
    n = len(segs)
    try:
        gflag = np.fromiter(map(_GRAPHIC_OF, segs), dtype=bool, count=n)
        art = list(itertools.compress(segs, gflag))
        art_ids = tuple(map(id, art))
        memo = getattr(pcb_data, '_foreign_art_cols_cache', None)
        if memo is None or memo[0] != art_ids:
            art_k = {i: k for k, i in enumerate(art_ids)}
            memo = (art_ids, tuple(art), _seg_columns(art), sum(art_ids),
                    art_k if len(art_k) == len(art_ids) else None)
            pcb_data._foreign_art_cols_cache = memo
        routed = list(itertools.compress(segs, ~gflag))
        rcols = _seg_columns(routed) if read is None else read.columns(routed)
    except (AttributeError, TypeError, ValueError):
        return None
    cols = []
    for a, r in zip(memo[2], rcols):
        out = np.empty(n, dtype=a.dtype)
        out[gflag] = a
        out[~gflag] = r
        cols.append(out)
    lay, s_nid, s_ax, s_ay, s_bx, s_by, s_hw = cols
    if read is not None:
        v_nid, v_x, v_y, v_hw = _foreign_via_arrays(pcb_data)
    else:
        vias = pcb_data.vias
        v_nid = np.asarray([v.net_id for v in vias], dtype=np.int64)
        v_x = np.asarray([v.x for v in vias], dtype=float)
        v_y = np.asarray([v.y for v in vias], dtype=float)
        v_hw = np.asarray([(v.size if getattr(v, 'size', 0) and v.size > 0 else 0.0) / 2.0
                           for v in vias], dtype=float)
    # #908's own-copper lift rows, as the per-item build finds them: the art
    # positions in list order whose own-pad lift is non-empty.
    g_lift = []
    gpos = np.flatnonzero(gflag)
    if len(gpos):
        # (it hangs on the art and the pads: inside spliced_copper a new list of the segments is no reason to ask again)
        _own_pad_nets = _cached_own_pad_nets(
            pcb_data, (id(segs) if read is None else 0, id(getattr(pcb_data, 'footprints', None)),
                       len(gpos), memo[3]))
        art_k = memo[4]
        if art_k is None:       # an art object listed twice: walk it per item
            for i in gpos.tolist():
                _lift = _own_pad_nets.get(id(segs[i]))
                if _lift:
                    g_lift.append((i, _lift))
        else:
            hits = sorted((art_k[i_], lift) for i_, lift in _own_pad_nets.items()
                          if lift and i_ in art_k)
            g_lift = [(int(gpos[k]), lift) for k, lift in hits]
    return (lay, s_nid, s_ax, s_ay, s_bx, s_by, s_hw, v_nid, v_x, v_y, v_hw, g_lift)


@contextmanager
def fixed_copper(pcb_data):
    """A stretch of code that QUERIES the copper and never edits it: the
    foreign-segment cache's digest is taken once, here, instead of on every
    query. On a 104k-segment board 63k queries spent 590 s of a route step
    re-taking it, between edits that never came. The cheap part of the key
    (the lists, their lengths and tails) is still compared on every query,
    and any mismatch there falls back to the full check. Nests."""
    if getattr(pcb_data, '_foreign_seg_arr_fixed', None) is not None or getattr(pcb_data, '_foreign_seg_arr_trust', False):
        yield                               # (no digest is taken there as it is)
        return
    base = _foreign_seg_base_sig(pcb_data)
    full = base + _foreign_seg_digest(pcb_data.segments, pcb_data.vias)
    cache = getattr(pcb_data, '_foreign_seg_arr_cache', None)
    if cache is None or cache[0] != full:
        pcb_data._foreign_seg_arr_cache = (full, {})
    pcb_data._foreign_seg_arr_fixed = base
    try:
        yield
    finally:
        pcb_data._foreign_seg_arr_fixed = None


@contextmanager
def spliced_copper(pcb_data):
    """A stretch of code that takes tracks out of the board's list and puts new ones in, drops the arrays (`_foreign_seg_arr_cache`) each time, and changes no track, no via
    and no pad where it stands. Between two drops no digest of the list is taken (`_foreign_seg_arr_trust`), and after one the tracks that stayed are not read again
    (`_ReadTracks`): on a board of 17,000 that was 10 ms for every track that moved. Nests."""
    was = getattr(pcb_data, '_foreign_seg_arr_trust', False), getattr(pcb_data, '_read_tracks', None)
    pcb_data._foreign_seg_arr_cache, pcb_data._foreign_seg_arr_trust, pcb_data._read_tracks = None, True, was[1] or _ReadTracks()
    try:
        yield
    finally:
        pcb_data._foreign_seg_arr_cache, pcb_data._foreign_seg_arr_trust, pcb_data._read_tracks = None, *was


def _queries_copper(fn):
    """Run FN, which reads the copper and never edits it, in a `fixed_copper`
    scope on its `pcb_data` argument."""
    import functools
    import inspect
    pos = list(inspect.signature(fn).parameters).index('pcb_data')

    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        pcb = kwargs.get('pcb_data') if 'pcb_data' in kwargs else (
            args[pos] if pos < len(args) else None)
        if pcb is None:
            return fn(*args, **kwargs)
        with fixed_copper(pcb):
            return fn(*args, **kwargs)
    return wrapper


def _cached_own_pad_nets(pcb_data, sig):
    """`check_drc.graphic_open_nets` memoised on pcb_data, keyed on the graphic
    segments and the footprints it reads (`sig`: the segment list's identity,
    the footprints' identity, the graphic segments' count and the sum of
    their ids). Routing never adds, removes or moves a footprint's own copper,
    so the lift survives the splices that drop the segment arrays (it was
    keyed on their signature and recomputed after every splice)."""
    sig = (*sig, getattr(pcb_data.board_info, 'own_copper_open', False))
    hit = getattr(pcb_data, '_gopn_cache', None)
    if hit is not None and hit[0] == sig:
        return hit[1]
    try:
        from check_drc import graphic_open_nets
        out = graphic_open_nets(pcb_data)
    except Exception:
        out = {}
    pcb_data._gopn_cache = (sig, out)
    return out


def _foreign_seg_exempt(pcb_data, layer, net_id, n_rows, validated=False):
    """Boolean mask of foreign-array rows that are NOT foreign to `net_id`.

    #908: a footprint's own copper carries no net, so it is foreign to every
    net including the pad it was drawn around -- and for a NET TIE it is the
    conductor between the two nets it ties. Overlapping it is the intended
    connection, not a short. The obstacle map already lifts it; this is the
    same exemption for the geometric terminal-graze / short gate, which reads
    copper directly rather than the map. Foreign nets are untouched: a row is
    exempt only for the nets its own footprint's pads put on it.

    `validated`: the caller called _foreign_seg_arrays for this layer just
    now, so the cache is current and its signature need not be recomputed.
    """
    if not validated:
        _foreign_seg_arrays(pcb_data, layer)
    per_layer = pcb_data._foreign_seg_arr_cache[1]
    key = (layer, 'exempt', net_id)
    hit = per_layer.get(key)
    if hit is not None and len(hit) == n_rows:
        return hit
    rows, nets = per_layer.get((layer, 'giftrows'), ([], []))
    mask = np.zeros(n_rows, dtype=bool)
    for _i, _lift in zip(rows, nets):
        if _i < n_rows and net_id in _lift:
            mask[_i] = True
    per_layer[key] = mask
    return mask


#: Grid buckets over a layer's foreign-copper rows (_RowGrid): the bucket edge
#: in mm, the most buckets one row is entered in (a longer row is read by every
#: query instead), the fewest rows worth bucketing, and how many window queries
#: one copper state answers by reading every row before its rows are bucketed
#: (copper changes rebuild the arrays, and a state asked a handful of times is
#: cheaper read whole than bucketed).
_ROW_GRID_MM = 2.5
_ROW_GRID_MAX_CELLS = 64
_ROW_GRID_MIN_ROWS = 4096
_ROW_GRID_AFTER = 16


def _row_bucket(v, origin, n):
    """The bucket of coordinate `v` (the arrays' own formula), clamped to
    [0, n - 1]."""
    return min(n - 1, max(0, int(math.floor((v - origin) / _ROW_GRID_MM))))


class _RowGrid:
    """Grid buckets over the boxes of one layer's foreign-copper rows.

    `candidates` returns, in ascending order, a superset of the rows whose box
    meets a window: a row is entered in every bucket its box spans, and a box
    and a window that meet share a point, whose bucket -- by one monotone
    formula on both sides -- lies in both bucket ranges. A row spanning more
    than _ROW_GRID_MAX_CELLS buckets is returned for every window. The caller
    applies its own box test to the candidates, so what it selects is exactly
    what that test over every row selects, in the same order."""

    def __init__(self, lo_x, hi_x, lo_y, hi_y):
        g = _ROW_GRID_MM
        self.x0 = float(lo_x.min())
        self.y0 = float(lo_y.min())
        bx0 = np.floor((lo_x - self.x0) / g).astype(np.int64)
        bx1 = np.floor((hi_x - self.x0) / g).astype(np.int64)
        by0 = np.floor((lo_y - self.y0) / g).astype(np.int64)
        by1 = np.floor((hi_y - self.y0) / g).astype(np.int64)
        self.nbx = int(bx1.max()) + 1
        self.nby = int(by1.max()) + 1
        sx = bx1 - bx0 + 1
        cells = sx * (by1 - by0 + 1)
        wide = cells > _ROW_GRID_MAX_CELLS
        self.wide = np.flatnonzero(wide)
        rows = np.flatnonzero(~wide)
        c = cells[rows]
        rep = np.repeat(rows, c)
        k = np.arange(int(c.sum()), dtype=np.int64) - np.repeat(np.cumsum(c) - c, c)
        sxr = np.repeat(sx[rows], c)
        bid = ((np.repeat(bx0[rows], c) + k % sxr) * self.nby
               + np.repeat(by0[rows], c) + k // sxr)
        order = np.argsort(bid, kind='stable')
        self.bid = bid[order]
        self.rows = rep[order]

    def candidates(self, lo_x, hi_x, lo_y, hi_y):
        """Ascending candidate rows for the window, or None when the window
        covers so much of the grid that reading every row is cheaper."""
        i0 = _row_bucket(lo_x, self.x0, self.nbx)
        i1 = _row_bucket(hi_x, self.x0, self.nbx)
        j0 = _row_bucket(lo_y, self.y0, self.nby)
        j1 = _row_bucket(hi_y, self.y0, self.nby)
        if (i1 - i0 + 1) * (j1 - j0 + 1) * 4 > self.nbx * self.nby:
            return None
        parts = [self.wide]
        for i in range(i0, i1 + 1):
            col = i * self.nby
            a = int(np.searchsorted(self.bid, col + j0, side='left'))
            b = int(np.searchsorted(self.bid, col + j1, side='right'))
            if b > a:
                parts.append(self.rows[a:b])
        got = np.concatenate(parts)                     # (np.unique, which hashes, takes three times as long on so few)
        got.sort()
        return got[np.append(got[1:] != got[:-1], True)] if got.size else got


def _foreign_seg_rows(pcb_data, layer, nid, net_id, lo_x, hi_x, lo_y, hi_y):
    """Ascending indices of the foreign-copper rows of `layer` (arrays the
    caller just validated with _foreign_seg_arrays; `nid` their net column)
    whose box meets [lo_x, hi_x] x [lo_y, hi_y] and whose net is not
    `net_id` (`_others`) -- np.flatnonzero of that test over every row, the same rows in
    the same order. Once a copper state has answered _ROW_GRID_AFTER windows,
    its rows are bucketed (_RowGrid) and only the candidates are tested."""
    per_layer = pcb_data._foreign_seg_arr_cache[1]
    bb = per_layer[(layer, 'bbox')]
    fminx, fmaxx, fminy, fmaxy = bb
    ent = per_layer.get((layer, 'rowgrid'))
    if ent is None or ent[0] is not bb:
        ent = per_layer[(layer, 'rowgrid')] = [bb, 0, None]
    grid = ent[2]
    if grid is None and nid.size >= _ROW_GRID_MIN_ROWS:
        ent[1] += 1
        if ent[1] > _ROW_GRID_AFTER:
            grid = ent[2] = _RowGrid(fminx, fmaxx, fminy, fmaxy)
    cand = grid.candidates(lo_x, hi_x, lo_y, hi_y) if grid is not None else None
    if cand is None:
        return np.flatnonzero((fmaxx >= lo_x) & (fminx <= hi_x) & (fmaxy >= lo_y)
                              & (fminy <= hi_y) & _others(pcb_data, nid, net_id))
    return cand[(fmaxx[cand] >= lo_x) & (fminx[cand] <= hi_x) & (fmaxy[cand] >= lo_y)
                & (fminy[cand] <= hi_y) & _others(pcb_data, nid[cand], net_id)]


_NET_EXCESS_CACHE = {}


def _net_excess(fnid, net_clearances, track_clearances, base_clearance):
    """Per-row #436/#735 excess max(0, max(nc.get(f, base), tc.get(f, 0)) - base) for the foreign net ids fnid.
    The values are the per-row Python expression, evaluated once per net id and looked up (the per-row
    list was a hot spot of the smoothing pass). An entry holds copies of the two maps it was built from and is
    used only while both maps still equal them, so a map edited in place (same object, same length, new value)
    rebuilds the table instead of returning the old one."""
    _nc = net_clearances or {}
    _tc = track_clearances or {}
    if fnid.size == 0 or int(fnid.min()) < 0:
        return np.array([max(0.0, max(_nc.get(int(f), base_clearance), _tc.get(int(f), 0.0)) - base_clearance)
                         for f in fnid], dtype=float)
    key = (id(_nc), len(_nc), id(_tc), len(_tc), base_clearance)
    hit = _NET_EXCESS_CACHE.get(key)
    top = int(fnid.max())
    if hit is None or hit[0] != _nc or hit[1] != _tc or hit[2].size <= top:
        try:
            size = max(top + 1, max((int(k) for k in _nc), default=0) + 1, max((int(k) for k in _tc), default=0) + 1)
        except (TypeError, ValueError):     # a non-integer key: the per-row expression
            return np.array([max(0.0, max(_nc.get(int(f), base_clearance), _tc.get(int(f), 0.0)) - base_clearance)
                             for f in fnid], dtype=float)
        arr = np.array([max(0.0, max(_nc.get(f, base_clearance), _tc.get(f, 0.0)) - base_clearance)
                        for f in range(size)], dtype=float)
        if len(_NET_EXCESS_CACHE) > 256:
            _NET_EXCESS_CACHE.clear()
        hit = _NET_EXCESS_CACHE[key] = (dict(_nc), dict(_tc), arr)
    return hit[2][fnid]


def _seg_dist_need(x1, y1, x2, y2, sx, sy, ax, ay, bx, by, abx, aby, L2, safe_L2, hw, excess, need, near_to=None):
    """_seg_foreign_seg_dist's sampled sweep for a caller that only compares the result with `need`: the value is
    exact whenever it is below need, and some value >= need otherwise. A column whose exact segment-to-segment lower
    bound (every sample lies on the moving segment, so no sampled distance is below it) is need + 1e-9 or more
    cannot take the minimum below need, so only the other columns are swept, each computed as in the full sweep:
    `result < need` and the value below need are bit-identical to the full sweep's. `near_to`: _seg_foreign_seg_dist's."""
    pax_ = x1 - ax; pay_ = y1 - ay
    tt_ = np.where(L2 > 0, np.clip((pax_ * abx + pay_ * aby) / safe_L2, 0.0, 1.0), 0.0)
    lb = np.hypot(x1 - (ax + tt_ * abx), y1 - (ay + tt_ * aby))
    pax_ = x2 - ax; pay_ = y2 - ay
    tt_ = np.where(L2 > 0, np.clip((pax_ * abx + pay_ * aby) / safe_L2, 0.0, 1.0), 0.0)
    lb = np.minimum(lb, np.hypot(x2 - (ax + tt_ * abx), y2 - (ay + tt_ * aby)))
    ux, uy = x2 - x1, y2 - y1
    UL2 = ux * ux + uy * uy
    if UL2 > 0:
        for qx, qy in ((ax, ay), (bx, by)):
            tt_ = np.clip(((qx - x1) * ux + (qy - y1) * uy) / UL2, 0.0, 1.0)
            lb = np.minimum(lb, np.hypot(qx - (x1 + tt_ * ux), qy - (y1 + tt_ * uy)))
        c1 = ux * (ay - y1) - uy * (ax - x1)
        c2 = ux * (by - y1) - uy * (bx - x1)
        c3 = abx * (y1 - ay) - aby * (x1 - ax)
        c4 = abx * (y2 - ay) - aby * (x2 - ax)
        lb = np.where((c1 * c2 < 0) & (c3 * c4 < 0), 0.0, lb)
    lb = lb - hw - (excess if excess is not None else 0.0)
    keep = lb < need + 1e-9
    if not keep.any():
        return float(np.min(lb))
    ax, ay, abx, aby, L2, safe_L2, hw = ax[keep], ay[keep], abx[keep], aby[keep], L2[keep], safe_L2[keep], hw[keep]
    if excess is not None:
        excess = excess[keep]
    rows = max(1, _SWEEP_CHUNK // ax.size)
    best = math.inf
    for r0 in range(0, sx.size, rows):
        sxc, syc = sx[r0:r0 + rows], sy[r0:r0 + rows]
        pax = sxc[:, None] - ax[None, :]
        pay = syc[:, None] - ay[None, :]
        tt = (pax * abx[None, :] + pay * aby[None, :]) / safe_L2[None, :]
        tt = np.where(L2[None, :] > 0, np.clip(tt, 0.0, 1.0), 0.0)
        projx = ax[None, :] + tt * abx[None, :]
        projy = ay[None, :] + tt * aby[None, :]
        dist = np.hypot(sxc[:, None] - projx, syc[:, None] - projy) - hw[None, :]
        if excess is not None:
            dist = dist - excess[None, :]
        least = float(np.min(dist))
        if near_to is not None and least < min(need, best):
            k = int(np.argmin(dist)) % ax.size
            near_to[:] = [float(v) for v in (ax[k], ay[k], ax[k] + abx[k], ay[k] + aby[k], hw[k] + (0.0 if excess is None else excess[k]))]
        best = min(best, least)
    return best


def _seg_foreign_seg_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                          net_clearances=None, base_clearance=0.0,
                          track_clearances=None, exact=None, config=None,
                          own_type='track', need=None, near_to=None):
    """Min edge distance from a (short, terminal) segment to any OTHER-net segment or
    via on `layer` -- the segment analogue of _seg_foreign_pad_dist. Distance is from
    the terminal centreline to the foreign copper EDGE (point-to-segment distance to
    the foreign centreline minus the foreign half-width), sampled along the terminal
    and vectorized over windowed foreign segments. A negative result (centreline
    inside foreign copper) is returned as-is so the caller necks to the floor.

    #436: when `net_clearances` (net_id -> class clearance mm) is given, each
    foreign segment's netclass EXCESS over `base_clearance` (max(0, classF -
    base)) is SUBTRACTED from its distance, so a uniform caller check
    `dist >= base_clearance + w/2` enforces KiCad's pairwise max(base, classF)
    per foreign net. base_clearance should be the moving net's own floor
    (max(global, own class)). Inert when net_clearances is None.

    #735: `track_clearances` (config.track_clearances, {obstacle_net_id: mm})
    folds the SAME way, raise-only on top of the class value -- this channel is
    seg-vs-seg ONLY, which is exactly what this helper measures, so a caller
    passing it here must NOT pass it to the pad/via helpers (KiCad's
    Type=='track' binds tracks to tracks). Inert when the map is empty.

    `exact`: True takes the exact segment-to-segment distance, else the
    sampled sweep (the default). A caller
    whose verdict ADMITS copper the routing map refused passes True (#1318):
    the sweep can read up to half a sample step long.

    `config` (#1491, #1561): its class/type-scoped .kicad_dru rules replace
    the class term for the foreign tracks they bind against the moving net's
    `own_type` item ('track', or 'via' for a via probed as a zero-length
    segment). A pass that MOVES copper must pass it, or it can lay copper
    inside a rule the router held (a 0.6 mm HV-to-HV rule smoothed to 0.2).

    `near_to`, with `need`: a list that is told which track or via came nearer
    than `need`, as _seg_foreign_pad_dist tells a pad (`of`: _foreign_seg_arrays' second)."""
    nid, fax, fay, fbx, fby, fhw = _foreign_seg_arrays(pcb_data, layer, net_id)
    if nid.size == 0:
        return 1e9
    n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.02) + 1)
    R = _FOREIGN_PAD_WINDOW
    # The arrays were validated just above; the helpers would each pay the
    # cache signature again (two thirds of a query's time, 2026-10-08).
    # The rows near the segment, ascending (_foreign_seg_rows: the box test
    # over every row, bucketed once a copper state is asked often).
    near = _foreign_seg_rows(pcb_data, layer, nid, net_id,
                             min(x1, x2) - R, max(x1, x2) + R,
                             min(y1, y2) - R, max(y1, y2) + R)
    if near.size:
        near = near[~_foreign_seg_exempt(pcb_data, layer, net_id, nid.size,
                                         validated=True)[near]]
    if not near.size:
        return 1e9
    ax, ay, bx, by, hw = fax[near], fay[near], fbx[near], fby[near], fhw[near]
    t = np.linspace(0.0, 1.0, n + 1)
    sx = x1 + (x2 - x1) * t
    sy = y1 + (y2 - y1) * t
    abx = bx - ax; aby = by - ay                      # (M,)
    L2 = abx * abx + aby * aby                         # (M,)
    safe_L2 = np.where(L2 > 0, L2, 1.0)
    excess = None
    if net_clearances or track_clearances:
        # #436: fold each foreign net's class-excess into its distance.
        # The track-rule value raises the same per-foreign requirement (#735).
        excess = _net_excess(nid[near], net_clearances, track_clearances, base_clearance)
    if config is not None and getattr(config, 'scoped_clearance', None) is not None:
        # #1491/#1561: a class/type-scoped rule REPLACES the class term for
        # the foreign tracks it binds; a track rule (#735) still raises it.
        fnid = nid[near]
        sx_ = _scoped_excess(config, net_id, fnid, 'track', base_clearance, layer,
                             own_type=own_type)
        if track_clearances:
            sx_ = np.where(np.isnan(sx_), sx_, np.maximum(
                sx_, np.array([track_clearances.get(int(f), -math.inf)
                               for f in fnid], dtype=float) - base_clearance))
        excess = _fold_scoped_excess(excess, sx_)
    if config is not None and getattr(config, 'area_clearance', None) is not None:
        # #1843: a rule area binding the moving track or the foreign copper
        _near_mask = np.zeros(nid.size, dtype=bool)
        _near_mask[near] = True
        _ax = _area_excess(config, pcb_data, net_id, x1, y1, x2, y2, layer, 'seg',
                           (nid, fax, fay, fbx, fby, fhw), _near_mask, base_clearance,
                           'track', own_type=own_type)
        if _ax is not None:
            excess = _fold_scoped_excess(excess, _ax)
    if config is not None and getattr(config, 'coupled_pair_clearances', None):
        # #1630: the pair's own partner at the rule binding the pair
        excess = _fold_scoped_excess(excess, _coupled_excess(
            config, net_id, nid[near], 'track', base_clearance, layer))
    if own_type == 'via' and config is not None:
        # #1853: the moving via's hole against the foreign tracks, and the
        # opening of the mask round it
        for _own in (_own_via_hole_excess(config, config.hole_rules, base_clearance)
                     if getattr(config, 'hole_rules', None) is not None else None,
                     _open_via_excess(config, base_clearance, layer)):
            if _own is not None:
                excess = _raise_excess(excess, np.full(int(near.size), _own))
    if need is not None and not exact:
        got = _seg_dist_need(x1, y1, x2, y2, sx, sy, ax, ay, bx, by, abx, aby, L2, safe_L2, hw, excess, need, near_to)
        if near_to and got < need:
            near_to.append(fax)
        return got
    if exact:
        # The exact segment-to-segment distance (2026-09-11): the minimum
        # between two segments is attained at an endpoint of one of them
        # unless they cross, so four point-to-segment distances over the
        # M foreign segments replace the (n + 1) x M sampled sweep -- the
        # sampled minimum was never below the truth by more than the
        # 0.02 mm step, this one IS the truth (so it can only be tighter).
        # Profiled: 27,900 calls, 25 s of a 149 s K41 braid at write time.
        def _p2ab(px, py):
            pax_ = px - ax; pay_ = py - ay
            tt_ = np.where(L2 > 0, np.clip((pax_ * abx + pay_ * aby) / safe_L2, 0.0, 1.0), 0.0)
            return np.hypot(px - (ax + tt_ * abx), py - (ay + tt_ * aby))
        d = np.minimum(_p2ab(x1, y1), _p2ab(x2, y2))
        ux, uy = x2 - x1, y2 - y1
        UL2 = ux * ux + uy * uy
        if UL2 > 0:
            for qx, qy in ((ax, ay), (bx, by)):
                tt_ = np.clip(((qx - x1) * ux + (qy - y1) * uy) / UL2, 0.0, 1.0)
                d = np.minimum(d, np.hypot(qx - (x1 + tt_ * ux), qy - (y1 + tt_ * uy)))
            # a proper crossing: distance zero
            c1 = ux * (ay - y1) - uy * (ax - x1)
            c2 = ux * (by - y1) - uy * (bx - x1)
            c3 = abx * (y1 - ay) - aby * (x1 - ax)
            c4 = abx * (y2 - ay) - aby * (x2 - ax)
            d = np.where((c1 * c2 < 0) & (c3 * c4 < 0), 0.0, d)
        dist = d - hw
        if excess is not None:
            dist = dist - excess
        return float(np.min(dist))
    if ax.size > 4 and sx.size > 4:
        # Prune, value-identical: a column's sampled minimum is never below the exact
        # segment-to-segment distance (every sample lies on the moving segment), so a column whose exact lower
        # bound exceeds one column's sampled value cannot hold the minimum. Columns are computed independently,
        # so the kept ones give bit-identical values.
        def _p2ab_lb(px, py):
            pax_ = px - ax; pay_ = py - ay
            tt_ = np.where(L2 > 0, np.clip((pax_ * abx + pay_ * aby) / safe_L2, 0.0, 1.0), 0.0)
            return np.hypot(px - (ax + tt_ * abx), py - (ay + tt_ * aby))
        lb = np.minimum(_p2ab_lb(x1, y1), _p2ab_lb(x2, y2))
        ux, uy = x2 - x1, y2 - y1
        UL2 = ux * ux + uy * uy
        if UL2 > 0:
            for qx, qy in ((ax, ay), (bx, by)):
                tt_ = np.clip(((qx - x1) * ux + (qy - y1) * uy) / UL2, 0.0, 1.0)
                lb = np.minimum(lb, np.hypot(qx - (x1 + tt_ * ux), qy - (y1 + tt_ * uy)))
            c1 = ux * (ay - y1) - uy * (ax - x1)
            c2 = ux * (by - y1) - uy * (bx - x1)
            c3 = abx * (y1 - ay) - aby * (x1 - ax)
            c4 = abx * (y2 - ay) - aby * (x2 - ax)
            lb = np.where((c1 * c2 < 0) & (c3 * c4 < 0), 0.0, lb)
        lb = lb - hw - (excess if excess is not None else 0.0)
        j = int(np.argmin(lb))
        tj = (((sx - ax[j]) * abx[j] + (sy - ay[j]) * aby[j]) / safe_L2[j])
        tj = np.clip(tj, 0.0, 1.0) if L2[j] > 0 else np.zeros_like(tj)
        dj = np.hypot(sx - (ax[j] + tj * abx[j]), sy - (ay[j] + tj * aby[j])) - hw[j]
        if excess is not None:
            dj = dj - excess[j]
        keep = lb <= float(np.min(dj)) + 1e-9
        keep[j] = True
        if not keep.all():
            ax, ay, abx, aby, L2, safe_L2, hw = (ax[keep], ay[keep], abx[keep], aby[keep], L2[keep],
                                                 safe_L2[keep], hw[keep])
            if excess is not None:
                excess = excess[keep]
    rows = max(1, _SWEEP_CHUNK // ax.size)      # see _SWEEP_CHUNK
    best = math.inf
    for r0 in range(0, sx.size, rows):
        sxc, syc = sx[r0:r0 + rows], sy[r0:r0 + rows]
        pax = sxc[:, None] - ax[None, :]                   # (rows, M)
        pay = syc[:, None] - ay[None, :]
        tt = (pax * abx[None, :] + pay * aby[None, :]) / safe_L2[None, :]
        tt = np.where(L2[None, :] > 0, np.clip(tt, 0.0, 1.0), 0.0)
        projx = ax[None, :] + tt * abx[None, :]
        projy = ay[None, :] + tt * aby[None, :]
        dist = np.hypot(sxc[:, None] - projx, syc[:, None] - projy) - hw[None, :]
        if excess is not None:
            dist = dist - excess[None, :]
        best = min(best, float(np.min(dist)))
    return best


def _via_index(pcb_data):
    """(the net of each row of _foreign_via_arrays, the index of their boxes), kept while the arrays are the same"""
    arrays = _foreign_via_arrays(pcb_data)
    had = getattr(pcb_data, '_foreign_via_index', None)
    if had is None or had[0] is not arrays:
        index = BoxIndex(0.0)
        for x, y, r in zip(*(a.tolist() for a in arrays[1:])):
            index.add(x - r, y - r, x + r, y + r)
        had = pcb_data._foreign_via_index = arrays, arrays[0].tolist(), index
    return had[1:]


def _foreign_via_arrays(pcb_data):
    """Cached (net_id, x, y, radius) numpy arrays for every via on the board. Vias
    are treated as present on ALL layers (a through-hole conservative over-
    approximation, matching the obstacle map / _foreign_seg_arrays). Rebuilt when
    the via count OR tail via changes (count alone goes stale across rip-reroute,
    #339)."""
    vt = pcb_data.vias[-1] if pcb_data.vias else None
    sig = (len(pcb_data.vias), (vt.x, vt.y, vt.net_id) if vt is not None else None)
    cache = getattr(pcb_data, '_foreign_via_arr_cache', None)
    if cache is None or cache[0] != sig:
        nids, cx, cy, rad = [], [], [], []
        for v in pcb_data.vias:
            nids.append(v.net_id)
            cx.append(v.x); cy.append(v.y)
            rad.append((v.size if getattr(v, 'size', 0) and v.size > 0 else 0.0) / 2.0)
        cache = (sig, (np.asarray(nids, dtype=np.int64), np.asarray(cx, dtype=float),
                       np.asarray(cy, dtype=float), np.asarray(rad, dtype=float)))
        pcb_data._foreign_via_arr_cache = cache
    return cache[1]


def _seg_foreign_via_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                          net_clearances=None, base_clearance=0.0, config=None,
                          own_type='track', need=None, classes_ask=None):
    """Min edge distance from a segment to any OTHER-net VIA (body), exact point-to-
    segment minus via radius. The via analogue of _seg_foreign_pad_dist; a negative
    result (centreline inside the via) is returned as-is. #436: `net_clearances`
    subtracts each foreign via's netclass excess over `base_clearance` (see
    _seg_foreign_seg_dist), and `config` / `own_type` fold its scoped rules
    the same way (#1491, #1561).
    `need`, `classes_ask`: of a caller who asks only whether the distance is less
    than `need`, on a board whose vias stay where they are and on which nothing but
    a net class asks more of a pair than `base_clearance`, `classes_ask` at the
    most. Then the vias so near are looked up by place and no other is asked: a
    distance below `need` is exact, any other is no less than `need`."""
    nids, cx, cy, rad = _foreign_via_arrays(pcb_data)
    if cx.size == 0:
        return 1e9
    near = None
    if classes_ask is not None:
        near = _near_of_others(pcb_data, net_id, *_via_index(pcb_data), x1, y1, x2, y2, need + max(0.0, classes_ask - base_clearance))
        if near == []:
            return 1e9
    if near is None:
        R = _FOREIGN_PAD_WINDOW
        mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        near = ((np.abs(cx - mx) <= R + abs(x2 - x1) / 2.0 + rad) &
                (np.abs(cy - my) <= R + abs(y2 - y1) / 2.0 + rad) & _others(pcb_data, nids, net_id))
        if not near.any():
            return 1e9
    fcx, fcy, fr = cx[near], cy[near], rad[near]
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 0.0:
        d = np.hypot(fcx - x1, fcy - y1) - fr
    else:
        tt = np.clip(((fcx - x1) * dx + (fcy - y1) * dy) / l2, 0.0, 1.0)
        d = np.hypot(fcx - (x1 + tt * dx), fcy - (y1 + tt * dy)) - fr
    excess = None
    if net_clearances:
        fnid = nids[near]
        excess = _net_excess(fnid, net_clearances, None, base_clearance)
    if config is not None and getattr(config, 'scoped_clearance', None) is not None:
        excess = _fold_scoped_excess(excess, _scoped_excess(
            config, net_id, nids[near], 'via', base_clearance, layer, own_type=own_type))
    if config is not None and getattr(config, 'area_clearance', None) is not None:
        # #1843: a rule area binding the moving copper or the foreign via
        _ax = _area_excess(config, pcb_data, net_id, x1, y1, x2, y2, layer, 'via',
                           (nids, cx, cy, rad), near, base_clearance, 'via',
                           own_type=own_type)
        if _ax is not None:
            excess = _fold_scoped_excess(excess, _ax)
    if config is not None and getattr(config, 'coupled_pair_clearances', None):
        # #1630: the partner's via at the rule binding the pair
        excess = _fold_scoped_excess(excess, _coupled_excess(
            config, net_id, nids[near], 'layer', base_clearance, layer))
    # #1853: the hole of the foreign via (and of a moving via) at its rule
    excess = _raise_excess(excess, _hole_via_excess(
        config, pcb_data, near, base_clearance, layer, own_type))
    if excess is not None:
        d = d - excess
    return float(np.min(d))


def _foreign_hole_capsules(pcb_data):
    """Cached EXPOSED drill capsules: (net_id, ax, ay, bx, by, r, lc) numpy
    arrays, one row per pad whose drill is not covered by its own copper ring.
    Two populations:

      * no copper at all -- np_thru_hole mechanical / mounting holes, or a pad
        declaring no copper layer; and
      * #441 RING-UNCOVERED PLATED pads (``plated_drill_exposed``), whose
        copper ring is SMALLER than their drill (vfo_ctrl's U4 "MH": 0.001mm
        of copper over a 2.5mm drill), and #1753's net-less pegs whose copper
        equals it (``flush_drill_peg``; a caller's flat NPTH floor holds them
        at least as far as the router does). These
        have copper, so `_pad_has_no_copper` is False and the copper distance
        functions "see" them -- as a ~1um speck that keeps nothing off the real
        2.5mm hole. They were therefore invisible to every caller of this
        function: measured on vfo_ctrl, a board with FOUR 2.5mm mounting holes
        reported 0 foreign-hole capsules, and a track through a hole centre
        scored 1e9. Three tracks crossed U4.MH at v0.22.0 (one by 0.857mm,
        clean through) and four at HEAD. check_drc grades this population
        (its copper-to-hole branch names this pad) and
        add_drill_hole_obstacles stamps it; this list is the third consumer and
        was the one that did not, so the passes that MOVE copper could put it
        back over a hole the router had kept clear.

    The pad / segment / via distance trio all measure to COPPER, so they never
    see these holes; but a track crossing one is a real fab short (check_drc's
    track-hole rule, issue #233), gated by the higher NPTH-to-track floor. Holes
    are through, so the distance is layer-agnostic. Round drills degenerate to a
    zero-length capsule (a=b). Rebuilt when the board's pad count changes (pads
    are static during routing, so this almost never refires).

    `lc` is the hole pad's OWN resolved `local_clearance` (#760). check_drc
    grades this same geometry at `max(npth_clr, lc)` (#326/#505), so a consumer
    that prices every hole at one flat floor decides below what the grader
    requires on a pad carrying an override above the fab floor (corpus: ulx3s
    AUDIO1, drill 1.700, override 0.400 vs the 0.20 floor). Callers opt in via
    `_seg_foreign_hole_dist(..., base_clearance=...)`; the array is inert for
    the 0.0 that every other corpus NPTH pad carries."""
    from check_drc import _pad_has_no_copper
    from kicad_parser import pad_drill_capsule
    sig = _pad_count(pcb_data)
    cache = getattr(pcb_data, '_foreign_hole_cap_cache', None)
    if cache is None or cache[0] != sig:
        nid, ax, ay, bx, by, r, lc = [], [], [], [], [], [], []
        for pad_net, pads in pcb_data.pads_by_net.items():
            for pad in pads:
                if (getattr(pad, 'drill', 0) or 0) <= 0:
                    continue
                # #441: ring-uncovered PLATED pads join the no-copper ones --
                # same test add_drill_hole_obstacles and check_drc use, so the
                # map, the grader and the movers agree on what an exposed drill
                # is.
                if not (_pad_has_no_copper(pad) or plated_drill_exposed(pad)
                        or flush_drill_peg(pad)):
                    continue
                (p1x, p1y), (p2x, p2y), hr = pad_drill_capsule(pad)
                nid.append(pad_net)
                ax.append(p1x); ay.append(p1y); bx.append(p2x); by.append(p2y)
                r.append(hr)
                lc.append(getattr(pad, 'local_clearance', 0.0) or 0.0)
        cache = (sig, (np.asarray(nid, dtype=np.int64), np.asarray(ax, dtype=float),
                       np.asarray(ay, dtype=float), np.asarray(bx, dtype=float),
                       np.asarray(by, dtype=float), np.asarray(r, dtype=float),
                       np.asarray(lc, dtype=float)))
        pcb_data._foreign_hole_cap_cache = cache
    return cache[1]


def _seg_foreign_hole_dist(pcb_data, net_id, x1, y1, x2, y2,
                           base_clearance=None):
    """Min edge distance from a segment to any OTHER-net NPTH drill hole (the
    hole analogue of _seg_foreign_via_dist). Exact segment-to-capsule distance
    minus the hole radius; a negative result (segment over the hole) is returned
    as-is. Own-net holes are excluded (a track legitimately reaches its own
    mounting-hole pad). 1e9 when there are no foreign holes.

    #760: with `base_clearance` (the caller's flat NPTH floor), each hole's own
    `local_clearance` EXCESS over that floor is subtracted from its distance --
    the same trick #436 uses for foreign net-class clearance, so the single
    returned number stays directly comparable against the flat floor while
    honoring check_drc's per-hole `max(npth_clr, lc)`. Omitted (the default)
    keeps every existing caller bit-identical, so the sites #617 deliberately
    left flat stay flat."""
    nid, hax, hay, hbx, hby, hr, hlc = _foreign_hole_capsules(pcb_data)
    if nid.size == 0:
        return 1e9
    R = _FOREIGN_PAD_WINDOW
    hminx = np.minimum(hax, hbx) - hr; hmaxx = np.maximum(hax, hbx) + hr
    hminy = np.minimum(hay, hby) - hr; hmaxy = np.maximum(hay, hby) + hr
    near = ((hmaxx >= min(x1, x2) - R) & (hminx <= max(x1, x2) + R) &
            (hmaxy >= min(y1, y2) - R) & (hminy <= max(y1, y2) + R) & _others(pcb_data, nid, net_id))
    if not near.any():
        return 1e9
    ax, ay, bx, by, rr = hax[near], hay[near], hbx[near], hby[near], hr[near]
    d = _seg_capsule_axis_dist(x1, y1, x2, y2, ax, ay, bx, by) - rr
    if base_clearance is not None:
        d = d - np.maximum(0.0, hlc[near] - base_clearance)
    return float(np.min(d))


def _seg_capsule_axis_dist(x1, y1, x2, y2, ax, ay, bx, by):
    """Exact distance from segment (x1,y1)-(x2,y2) to each capsule AXIS segment
    (ax,ay)-(bx,by) (vectorized over the capsule arrays), returned per capsule.
    Segment-to-segment distance = min of the four endpoint-to-other-segment
    distances, or 0 where the two segments properly cross -- the same measure
    check_drc uses for track-hole."""
    def pt_to_seg(px, py, qx1, qy1, qx2, qy2):
        dx = qx2 - qx1; dy = qy2 - qy1
        L2 = dx * dx + dy * dy
        safe = np.where(L2 > 0, L2, 1.0)
        t = np.clip(((px - qx1) * dx + (py - qy1) * dy) / safe, 0.0, 1.0)
        return np.hypot(px - (qx1 + t * dx), py - (qy1 + t * dy))
    d = np.minimum(pt_to_seg(ax, ay, x1, y1, x2, y2),
                   pt_to_seg(bx, by, x1, y1, x2, y2))
    d = np.minimum(d, pt_to_seg(x1, y1, ax, ay, bx, by))
    d = np.minimum(d, pt_to_seg(x2, y2, ax, ay, bx, by))
    # Proper crossing -> distance 0 (orientation sign test, per capsule).
    sdx, sdy = x2 - x1, y2 - y1
    hdx, hdy = bx - ax, by - ay
    o1 = sdx * (ay - y1) - sdy * (ax - x1)
    o2 = sdx * (by - y1) - sdy * (bx - x1)
    o3 = hdx * (y1 - ay) - hdy * (x1 - ax)
    o4 = hdx * (y2 - ay) - hdy * (x2 - ax)
    crossing = (o1 * o2 < 0) & (o3 * o4 < 0)
    return np.where(crossing, 0.0, d)


def _pair_floor(config, net_id, layer=None):
    """`(base_clearance, net_clearances)` for the foreign-distance helpers
    above, so a caller's uniform `dist >= base + w/2` check enforces the
    clearance check_drc grades each pair at (#1136): the moving net's own
    floor (`pair_clearance(net, net)`, max(clearance, its class)) with each
    foreign net's class excess folded in by the helper; on a layer a
    .kicad_dru rule governs, the rule REPLACES the pair value, so the base is
    the rule and no class excess is folded. With nothing declared this is
    `(config.clearance, None)`, the arguments these callers always passed."""
    pc = getattr(config, 'pair_clearance', None)
    if pc is None:
        return config.clearance, None
    own = pc(net_id, net_id)
    rules = getattr(config, 'layer_clearances', None) or {}
    if layer is not None and layer in rules:
        return config.layer_clearance(layer, own), None
    return own, (getattr(config, 'net_clearances', None) or None)


@_queries_copper
def _unblock_via_refit(pcb_data, net_id, x, y, rec, config):
    """Re-validate a registered #189 unblock via against CURRENT copper (#339).

    The registration was validated against the copper of ITS moment; a later
    rip-reroute cascade can move foreign copper closer (cynthion: MEZZANINE5's
    re-route landed 0.35mm from a cell registered when it was legal, and the
    emitted 0.45 via grazed it by 39um). Try the registered size first, then
    the fab-floor ladder's smaller vias (shrink-to-fit, same spirit as #189's
    escalation); return the first that clears foreign copper mm-exactly, or
    None when nothing fits (caller keeps the registered size -- honest DRC).

    Each foreign item is priced at the clearance check_drc grades the pair at
    (#1136, `_pair_floor`): per copper layer against tracks and pads, the
    stack against vias. A board that declares no class and no .kicad_dru
    rule reads `config.clearance` throughout."""
    from fab_tiers import escalation_rungs
    import routing_defaults as defaults
    eps = defaults.UNBLOCK_REFIT_MARGIN_MM
    layers = [l for l in (pcb_data.board_info.copper_layers or []) if l.endswith('.Cu')]
    ncu = len(layers) or 2
    cands = [rec]
    # escalation_rungs, not the ladder: empty under --escalation off, raised
    # to the board's own minimums under board (#857) and the net's rule
    # minimums (#530).
    for f in escalation_rungs(ncu, extra_floors=config.rule_floors(net_id)):
        pair = (round(f['via_diameter'], 3), round(f['via_drill'], 3))
        if pair[0] < rec[0] - 1e-9 and pair not in cands:
            cands.append(pair)
    _own, _ncl = _pair_floor(config, net_id)
    _stack = (config.stack_clearance(_own)
              if hasattr(config, 'stack_clearance') else _own)
    _per_layer = {layer: _pair_floor(config, net_id, layer) for layer in layers}
    for vs, dr in cands:
        ok = True
        for layer in layers:
            _base, _lncl = _per_layer[layer]
            need = vs / 2.0 + _base - eps
            if _seg_foreign_seg_dist(pcb_data, net_id, x, y, x, y, layer,
                                     net_clearances=_lncl,
                                     base_clearance=_base,
                                     config=config, own_type='via') < need:
                ok = False
                break
            if _pt_foreign_pad_dist(pcb_data, net_id, x, y, layer,
                                    base_clearance=_base,
                                    net_clearances=_lncl,
                                    config=config, own_type='via') < need:
                ok = False
                break
        if ok and _seg_foreign_via_dist(
                pcb_data, net_id, x, y, x, y,
                layers[0] if layers else 'F.Cu', net_clearances=_ncl,
                base_clearance=_stack, config=config,
                own_type='via') < vs / 2.0 + _stack - eps:
            ok = False
        # #671: _seg_foreign_via_dist is FOREIGN-only, and copper clearance
        # should be -- two same-net barrels may touch. The DRILL hole-to-hole
        # minimum may not: it is a mechanical fab rule that applies to every
        # pair of holes regardless of net (_via_drill_exclusion_radius:
        # "same-net vias may touch copper but not drills"). Without this a
        # shrunk via-in-pad could be approved inside hole-to-hole of its own
        # net's via -- the class #671 reports.
        if ok:
            _h2h = own_net_hole_spacing(config)
            if _h2h > 0:
                for _v in (pcb_data.vias or ()):
                    if _v.net_id != net_id:
                        continue          # foreign handled above, at clearance
                    if math.hypot(_v.x - x, _v.y - y) < \
                            dr / 2.0 + (_v.drill or 0.0) / 2.0 + _h2h:
                        ok = False
                        break
        if ok:
            return (vs, dr)
    return None


def _emit_via_site(pcb_data, gx, gy, x, y, net_id):
    """Where route conversion drills a via net ``net_id``'s path places at
    cell (gx, gy): the exact site a #189/#535 unblock validated for that cell
    FOR THIS NET, else the cell centre (x, y). The unblock places its via on a
    0.05 mm fine pass and the claim it leaves is a grid cell, so the centre
    can be up to half a cell from the site that was checked: a GND tap edge
    into U1.4 placed its escape via legally at (147.65, 111.35), dropped it
    with the edge, and the orphan fallback that changed layer on the cell
    drilled at (147.6, 111.4), 8.5 um inside U1.5's clearance. The track ends
    stay at the centre, inside the barrel.

    The registration is the NET's (keyed (net_id, gx, gy)): a site is checked
    against the copper foreign to the net that placed it, so its own pad may
    sit inside the clearance another net needs. Read cell-wide, a power net's
    escape via beside its own BGA ball moved a signal net's later via on the
    same cell onto that ball, 0.06 mm from it."""
    sites = getattr(pcb_data, '_unblock_via_sites', None)
    site = sites.get((net_id, gx, gy)) if sites is not None else None
    return site if site is not None else (x, y)


def _emit_via_size(pcb_data, gx, gy, config, net_id=None, x=None, y=None):
    """(size, drill) for a via the route conversion emits at cell (gx, gy). If a #189
    via-in-pad unblock placed a DRC-legal shrunk via here for this net, return THAT
    size so the emitted via matches it -- a full config.via_size via at the same cell
    would graze the neighbouring foreign pad the shrunk via was sized to clear (issue
    #212). Registrations are per net, as _emit_via_site's are: another net's size was
    never searched by this path, and can be larger than the via it was. With net_id
    + mm coords, the registered size is RE-VALIDATED against current copper and
    shrunk to fit (#339) -- registrations go stale across rip-reroute. Otherwise
    return the configured via size."""
    sizes = getattr(pcb_data, '_unblock_via_sizes', None)
    rec = sizes.get((net_id, gx, gy)) if sizes is not None else None
    if rec is None:
        rec = (config.via_size, config.via_drill)
    # Re-validate EVERY emitted via against current copper (#339): the #189
    # unblock retry's allowed-cell window lets A* place a via on a cell whose
    # via-blocking says no (that is the window's purpose -- reaching a boxed
    # pad), and rip-reroute can move foreign copper toward any cell after its
    # blocking was computed. A via that would ship grazing shrinks to the
    # largest fab-ladder size that clears; clean vias return unchanged (the
    # first candidate fits). If even the smallest grazes, ship rec -- honest.
    if net_id is not None and x is not None and y is not None:
        refit = _unblock_via_refit(pcb_data, net_id, x, y, rec, config)
        if _unblock_debug():
            print(f"      EMIT-REFIT: cell=({gx},{gy}) {rec} -> {refit} net={net_id} at ({x},{y})")
        if refit is not None:
            return refit
    return rec


def _fab_track_floor(pcb_data) -> float:
    """Smallest manufacturable track width for this board (issue #176): the JLC
    fab minimum for the board's copper-layer count (0.0889 mm on 4+ layers,
    0.127 mm on 2). Necking a grazing terminal must not emit copper below this --
    the old 0.05 mm grid-step floor produced sub-fab tracks that pass our
    clearance-only DRC but would fail KiCad's built-in track-width rule."""
    from list_nets import fab_floors
    n = 2
    try:
        n = len(pcb_data.board_info.copper_layers) or 2
    except (AttributeError, TypeError):
        pass
    return fab_floors(n)['track_width']


def _neck_floor(config, seg, width):
    """`width` as the track `seg` may be necked to it (config.neck_floor; a
    caller's bare namespace of sizes has no rules)."""
    ask = getattr(config, 'neck_floor', None)
    return ask(seg.net_id, seg.layer, width, seg) if ask is not None else width


#: An edge gap within this of the rule is AT the rule (#1159). 1 nm: the writer
#: emits coordinates to 1 nm, so nothing finer survives into the file.
NECK_GRAZE_TOL = 1e-6


def _terminal_board_edge_dist(pcb_data, net_id, s, term_pts):
    """Distance from terminal segment `s`'s centreline to the board edge, for
    the terminal neck (#1519); ``inf`` when it does not apply.

    The endpoint region a route lands on is obstacle-exempt, so a terminal on
    a fanout stub end that lies inside the board-edge band of the route's
    WIDER track arrives at full width, short of the edge clearance. It does
    not apply to a terminal on the net's own pad: such a pad's copper is
    exempt from the band by design (#441) and the track it lands adds no new
    edge copper. Measured against the real Edge.Cuts rings, or the board's
    rectangle when it has none -- the REAL board's, on a local window, whose
    own bounds are not an edge.
    """
    from check_drc import (board_edge_geometry, _segment_to_rings_distance,
                           _point_on_board, point_to_pad_distance)
    bi = getattr(pcb_data, 'board_info', None)
    if bi is None:
        return float('inf')
    own_pads = (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id, ())
    for tx, ty in term_pts:
        if not ((abs(s.start_x - tx) < 1e-6 and abs(s.start_y - ty) < 1e-6) or
                (abs(s.end_x - tx) < 1e-6 and abs(s.end_y - ty) < 1e-6)):
            continue
        for p in own_pads:
            if ((s.layer in p.layers or '*.Cu' in p.layers)
                    and getattr(p, 'pad_type', '') != 'np_thru_hole'
                    and point_to_pad_distance(tx, ty, p) <= 1e-6):
                return float('inf')
    rings, outer, cutouts = board_edge_geometry(bi, rect_ring=True)
    if not rings:
        return float('inf')
    for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
        if not _point_on_board(x, y, outer, cutouts):
            return 0.0
    return _segment_to_rings_distance(s.start_x, s.start_y, s.end_x, s.end_y, rings)


def _joined_track_width(pcb_data, net_id, s, term_pts, segments):
    """Width of the net's own existing track that terminal segment `s` welds
    to, for the terminal neck's floor (#1546); ``inf`` when `s` welds to no
    such track (a pad, a via, a fresh route).

    Per terminal point `s` ends on: the widest own-net track on `s.layer`
    ending there (the copper already at that point). Over several such points
    the narrowest, since the neck sets one width for the whole segment.
    `segments` (the route being laid) are not existing copper.
    """
    fresh = {id(x) for x in segments}
    best = float('inf')
    for tx, ty in term_pts:
        if not ((abs(s.start_x - tx) < 1e-6 and abs(s.start_y - ty) < 1e-6) or
                (abs(s.end_x - tx) < 1e-6 and abs(s.end_y - ty) < 1e-6)):
            continue
        here = 0.0
        for o in getattr(pcb_data, 'segments', ()):
            if (o.net_id != net_id or o.layer != s.layer or id(o) in fresh
                    or getattr(o, 'graphic', False)):
                continue
            if ((abs(o.start_x - tx) < 1e-6 and abs(o.start_y - ty) < 1e-6) or
                    (abs(o.end_x - tx) < 1e-6 and abs(o.end_y - ty) < 1e-6)):
                here = max(here, o.width)
        if here > 0.0:
            best = min(best, here)
    return best


def _hard_terminal_why(entry):
    """What a `_neck_terminal_grazes` hard entry is, for the refusal message.

    An entry is ``(segment, raw edge distance, short_by)``: `short_by` is None
    for a physical overlap and the clearance shortfall (mm) for a graze that
    only a narrower terminal could clear under ``--escalation off`` (#1159 --
    a 0.5 mm gap is not an overlap). A fourth item, 'narrowest', says that no
    width the terminal may have clears it, 'far' that the segment is a line
    of `raw edge distance` mm nobody looked for (_far_bridge)."""
    s, d_raw, short_by = entry[:3]
    if entry[3:] == ('far',):
        return (f"a straight line of {d_raw:.2f}mm on {s.layer} from the route's end to its "
                f"terminal, which no search asked for", "it")
    if short_by is None:
        return (f"terminal copper on {s.layer} would OVERLAP a foreign track, via or pad "
                f"(edge dist {d_raw:.3f}mm < floor half-width)", "a short")
    if entry[3:] == ('narrowest',):
        return (f"terminal copper on {s.layer} runs {short_by * 1000:.1f}um inside a "
                f"foreign object's clearance at its narrowest, nearer than the "
                f"net's own pad or stub stands", "a clearance violation")
    return (f"terminal copper on {s.layer} is {short_by * 1000:.1f}um inside a "
            f"foreign object's or the board edge's clearance and --escalation "
            f"off forbids necking it",
            "a clearance violation")


def _touches_terminal(s, term_pts):
    """Whether segment `s` ends on one of `term_pts`."""
    for tx, ty in term_pts:
        if (abs(s.start_x - tx) < 1e-6 and abs(s.start_y - ty) < 1e-6) or \
           (abs(s.end_x - tx) < 1e-6 and abs(s.end_y - ty) < 1e-6):
            return True
    return False


def _inflight_dist(pcb_data, net_id, s):
    """From the centre line of `s` to the nearest edge of other nets' copper in flight on its layer: laid by a phase-3
    retry and not in pcb_data before its caller commits it (plane_pad_tap.push_inflight_copper)"""
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance, via_on_layer
    d = 1e9
    for segs, vias in getattr(pcb_data, '_inflight_copper', None) or ():
        for o in segs:
            if o.net_id != net_id and o.layer == s.layer:
                d = min(d, segment_to_segment_distance(s.start_x, s.start_y, s.end_x, s.end_y, o.start_x, o.start_y,
                                                       o.end_x, o.end_y) - o.width / 2.0)
        for v in vias:
            if v.net_id != net_id and via_on_layer(v, s.layer):
                d = min(d, point_to_segment_distance(v.x, v.y, s.start_x, s.start_y, s.end_x, s.end_y) - v.size / 2.0)
    return d


def _leaving(pcb_data, net_id):
    """`pcb_data` for a track of the net on its way out of its own pad: without
    the pads of other parts that one of its own lies on as the board is given
    (PCBData.overlaid_pads). Asked at the pad's end alone: a pass that looks for
    another way for a track finds those pads in it, across them is no way to
    choose."""
    over = getattr(pcb_data, 'overlaid_pads', lambda _n: {})(net_id)
    if not over:
        return pcb_data
    import copy
    board = copy.copy(pcb_data)
    board.pads_by_net = {n: [p for p in pads if id(p) not in over] for n, pads in pcb_data.pads_by_net.items()}
    return board


@_queries_copper
def _terminal_room(s, term_pts, pcb_data, net_id, config):
    """The room terminal segment `s` has, for `_neck_terminal_grazes` and the
    forced-link graze test: ``(own_l, d, edge_room, sense_d)``.

    `own_l` is the moving net's clearance on `s.layer`; `d` the nearest
    foreign EDGE on that layer -- pad or track/via, whichever is closer, the
    net's own protected sense copper included; `edge_room` the gap past the
    board-edge clearance; `sense_d` the distance to the sense copper and to
    the copper in flight alone (RAW: it joins the short test). A graze is ``max(own_l - (d - w/2),
    w/2 - edge_room) > 0``."""
    # #436: measure against the moving net's own class floor, folding each
    # foreign object's class excess, so a terminal grazing a wider
    # (controlled-impedance) neighbour is held to the pairwise
    # max(classOwn, classForeign), not the flat global clearance. Inert on an
    # all-Default board.
    nc = getattr(config, 'net_clearances', None) or None
    own = (config.obstacle_clearance(net_id)
           if hasattr(config, 'obstacle_clearance') else config.clearance)
    # The edge clearance the board-edge band is stamped at
    # (obstacle_map.add_board_edge_obstacles).
    edge_clr = (config.board_edge_clearance
                if getattr(config, 'board_edge_clearance', 0) > 0 else config.clearance)
    # Pad distances are override-adjusted (#326): a pad's local/footprint
    # clearance above the base is subtracted, so a neck lands on the pad's
    # OWN required clearance.
    # #498: a .kicad_dru layer rule replaces the pair clearance on s.layer.
    own_l = (config.layer_clearance(s.layer, own)
             if hasattr(config, 'layer_clearance') else own)
    d = min(_seg_foreign_pad_dist(_leaving(pcb_data, net_id), net_id, s.start_x, s.start_y, s.end_x, s.end_y,
                                  s.layer, base_clearance=own_l, net_clearances=nc,
                                  config=config),
            _seg_foreign_seg_dist(pcb_data, net_id, s.start_x, s.start_y, s.end_x, s.end_y, s.layer,
                                  net_clearances=nc, base_clearance=own_l,
                                  config=config))
    # #1279: the net's own protected sense copper is foreign here too,
    # except where the terminal lies on the branch's join pad.
    from sense_branch import terminal_sense_dist
    sense_d = terminal_sense_dist(pcb_data, net_id, s.start_x, s.start_y,
                                  s.end_x, s.end_y, s.layer, s.width / 2.0)
    # (and what a retry has laid and not committed yet, which pcb_data does not show)
    sense_d = min(sense_d, _inflight_dist(pcb_data, net_id, s))
    d = min(d, sense_d)
    # #1519: the board edge is a neighbour too. Its room is the gap past
    # the edge clearance, folded in beside the foreign room.
    d_edge = _terminal_board_edge_dist(pcb_data, net_id, s, term_pts)
    return own_l, d, d_edge - edge_clr, sense_d


@_queries_copper
def _terminal_short_by(s, term_pts, pcb_data, net_id, config):
    """(short_by, own_l, d, edge_room, sense_d) of terminal segment `s`, the
    worst over the pieces it ships as (#1843: a track that leaves a tightened
    rule area is split at its edge, and each piece is the item KiCad grades;
    the distance helpers fold the area per piece). One piece, `s` itself,
    without such an area."""
    area = getattr(config, 'area_clearance', None)
    pieces = [s]
    if area is not None:
        from area_clearance import split_run_copper
        got = split_run_copper(area, [s])
        if got:
            pieces = got[0][1]
    worst = None
    for p in pieces:
        own_l, d, edge_room, sense_d = _terminal_room(p, term_pts, pcb_data, net_id, config)
        short_by = max(own_l - (d - s.width / 2.0), s.width / 2.0 - edge_room)
        if worst is None or short_by > worst[0]:
            worst = (short_by, own_l, d, edge_room, sense_d)
    return worst


@_queries_copper
def terminal_graze(segments, term_pts, pcb_data, net_id, config):
    """The worst clearance graze a route's terminal copper still has, AFTER
    its neck: ``(short_by mm, segment)``, or None when every terminal segment
    keeps its rule.

    `_neck_terminal_grazes` leaves a graze its floor width cannot clear for
    the DRC report, which is right for copper whose ends are the net's own
    pads. A forced oracle link (#572) is different: its anchors are KiCad's
    nearest approach between two islands, its terminal cells are obstacle-
    exempt, and the clearance it lands inside belongs to copper that may have
    been laid AFTER the fill the oracle read -- so this is what decides
    whether such a link may ship (`route_oracle_links`)."""
    worst = None
    for s in segments:
        if not _touches_terminal(s, term_pts):
            continue
        short_by = _terminal_short_by(s, term_pts, pcb_data, net_id, config)[0]
        if short_by > NECK_GRAZE_TOL and (worst is None or short_by > worst[0]):
            worst = (short_by, s)
    return worst


def _bare_points(s, pcb_data, net_id):
    """The points of terminal segment `s`, 0.02 mm apart, that lie in no pad
    of its own net on its layer. In such a pad the track adds no copper: what
    comes near there comes near the pad, where the footprint has it."""
    from check_drc import point_to_pad_distance
    from net_queries import expand_pad_layers
    own = [p for p in (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id, ())
           if getattr(p, 'pad_type', '') != 'np_thru_hole'
           and s.layer in expand_pad_layers(p.layers, [s.layer])]
    n = max(2, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 0.02) + 1)
    pts = [(s.start_x + (s.end_x - s.start_x) * i / n,
            s.start_y + (s.end_y - s.start_y) * i / n) for i in range(n + 1)]
    return [q for q in pts
            if not any(point_to_pad_distance(*q, p) <= 1e-9 for p in own)]


def _far_from(cell, x, y, coord):
    """Whether grid cell (gx, gy, ..) stands farther from the exact point
    (x, y) than the corners of the grid square that holds the point."""
    gx, gy = coord.to_float(cell[0], cell[1])
    return math.hypot(gx - x, gy - y) > math.sqrt(2.0) * coord.grid_step + 1e-6


def _weld_point(cell, terminal, pcb_data, net_id, coord, layer_names):
    """Where a path that ends on `cell`, a cell its terminal's copper does not
    list, is joined: to the `terminal` (x, y, layer) it was sent to, or, where
    that stands far from the cell and the cell in a pad of the net on its
    layer, on that pad as it stands there."""
    from check_drc import point_to_pad_distance
    from net_queries import expand_pad_layers
    if not _far_from(cell, terminal[0], terminal[1], coord):
        return terminal
    (x, y), layer = coord.to_float(cell[0], cell[1]), layer_names[cell[2]]
    on = any(getattr(p, 'pad_type', '') != 'np_thru_hole' and layer in expand_pad_layers(p.layers, layer_names)
             and point_to_pad_distance(x, y, p) <= 1e-9 for p in pcb_data.pads_by_net.get(net_id, ()))
    return (x, y, layer) if on else terminal


def _far_bridge(segments, path, end, coord, exact, pcb_data, net_id, config):
    """The `hard` entry for the line a converter laid from the END (0 or -1)
    of `path` to the `exact` point (x, y) of its terminal, where that is no
    last bit to a point off the grid but a way nobody looked for: the point
    stands far from the cell, and more than a grid step of the line lies in
    no pad of the net. None where it is short, or was not laid."""
    if not exact or not _far_from(path[end], exact[0], exact[1], coord):
        return None
    layer, (x, y) = config.layers[path[end][2]], coord.to_float(path[end][0], path[end][1])
    laid = [s for s in segments if s.layer == layer and _touches_terminal(s, [exact[:2]])]
    beside = simplify_path(path)[1 if end == 0 else -2] if len(path) > 1 else None
    if not laid or (beside is not None and beside[2] == path[end][2] and _exact_end_on_terminal_leg(
            coord.to_float(beside[0], beside[1]), (x, y), exact[:2])):
        return None
    line = Segment(start_x=x, start_y=y, end_x=exact[0], end_y=exact[1], width=laid[0].width,
                   layer=layer, net_id=net_id)
    if 0.02 * len(_bare_points(line, pcb_data, net_id)) <= coord.grid_step:
        return None
    return line, math.hypot(exact[0] - x, exact[1] - y), None, 'far'


def _pads_as_checked(s, pcb_data, net_id):
    """`pcb_data` with those pads near terminal segment `s` that check_drc
    holds a track of the net to: not an unplated hole's, whose size is a mask
    opening without copper, and not one that a footprint ties to a pad of
    the net (net_tie_pad_groups) where `s` touches it on that pad -- a sense
    pad in the corner of the current pad it is tied to has no other way
    out -- nor another part's that a pad of the net lies on (_leaving)."""
    import copy
    from check_drc import _net_tie_span_waived, _pad_has_no_copper
    x, y = (s.start_x + s.end_x) / 2, (s.start_y + s.end_y) / 2
    reach = math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 2 + _FOREIGN_PAD_WINDOW
    tied = pcb_data.net_tie_exempt_pad_ids(net_id)
    board = copy.copy(pcb_data)
    board.pads_by_net = {nid: [
        p for p in pads
        if (getattr(p, 'polygons', None) or max(abs(p.global_x - x), abs(p.global_y - y)) <= reach + p.size_x + p.size_y)
        and not _pad_has_no_copper(p) and not (id(p) in tied and _net_tie_span_waived(pcb_data, s, net_id, p, 0.0))]
        for nid, pads in _leaving(pcb_data, net_id).pads_by_net.items()}
    return board


def _bare_pad_dist(s, pcb_data, net_id, need):
    """RAW distance from terminal segment `s`, where it lies in no pad of its
    own (_bare_points), to the nearest pad (_pads_as_checked) or unplated hole
    of another net; where that is `need` or more, some distance no less than
    it."""
    line = (s.start_x, s.start_y, s.end_x, s.end_y)
    d = min(_seg_foreign_pad_dist(pcb_data, net_id, *line, s.layer),
            _seg_foreign_hole_dist(pcb_data, net_id, *line))
    if d >= need:
        return d
    board = _pads_as_checked(s, pcb_data, net_id)
    return min((min(_seg_foreign_pad_dist(board, net_id, *q, *q, s.layer),
                    _seg_foreign_hole_dist(pcb_data, net_id, *q, *q))
                for q in _bare_points(s, pcb_data, net_id)), default=1e9)


def _nearer_than_its_end(s, term_pts, pcb_data, net_id, config, own_l, half):
    """How far (mm) terminal segment `s`, `half` its width at the narrowest it
    may have, comes inside the clearance `own_l` of another net's copper
    where it lies in no pad of its own and nearer than the terminal it
    starts from stands: 0.0 where it does not. A stub's tip or a pad placed
    that near is no route's to mend. Asked of the last bit alone, from an
    exact end off the grid to the grid, both of them in `term_pts`: a leg on
    the grid is the search's, which has asked the map."""
    ends, coord = ((s.start_x, s.start_y), (s.end_x, s.end_y)), GridCoord(config.grid_step)
    if (not all(any(abs(x - tx) < 1e-6 and abs(y - ty) < 1e-6 for tx, ty in term_pts) for x, y in ends)
            or all(on_grid_point(x, y, *coord.to_grid(x, y), coord) for x, y in ends)):
        return 0.0
    nc = getattr(config, 'net_clearances', None) or None

    def short_by(board):
        def near(x, y):
            rules = dict(base_clearance=own_l, net_clearances=nc, config=config)
            return min(_seg_foreign_pad_dist(board, net_id, x, y, x, y, s.layer, **rules),
                       _seg_foreign_seg_dist(pcb_data, net_id, x, y, x, y, s.layer, **rules))
        d = min((near(*q) for q in _bare_points(s, pcb_data, net_id)), default=1e9)
        by = own_l + half - d
        return 0.0 if by <= NECK_GRAZE_TOL or d >= min(near(*q) for q in ends) - 1e-4 else by
    return short_by(pcb_data) and short_by(_pads_as_checked(s, pcb_data, net_id))


@_queries_copper
def _neck_terminal_grazes(segments, term_pts, pcb_data, net_id, config, floor=None,
                          area_neck=True):
    """Neck a TERMINAL-connection segment that grazes foreign copper, down to `floor`.

    A route's terminal connects to an off-grid pad / fanout escape: the
    exact-endpoint stub and the first/last on-grid leg are laid geometrically and
    the endpoint region is obstacle-exempt (so the net can reach its own pad), so a
    full-width terminal can sit sub-clearance to NEIGHBOURING foreign copper -- a pad
    (#157, e.g. tigard Net-(R7-Pad2) grazing the VREG pad by 8um) OR another net's
    track/via (#212: a +1V2 terminal into a cap pad grazing a wide +3V3 trace by
    ~15um) -- OR the board edge, when the terminal is a fanout stub end inside
    the wider route's edge band (#1519; see `_terminal_board_edge_dist`).
    Narrowing the offending terminal segment restores clearance without
    moving the centreline, so connectivity is preserved. Only segments touching a terminal
    point are considered (the A* body keep-outs already enforce clearance mid-route).

    Returns ``(necked, hard)``; each `hard` entry is ``(segment, raw edge
    distance, short_by)`` (see `_hard_terminal_why`). `hard` lists terminal segments whose RAW
    geometric centreline sits closer than floor/2 to foreign track or via
    copper, or, where they lie in no pad of their own, to a foreign pad or
    hole: even at the fab-floor width the copper physically OVERLAPS the foreign net
    -- a shipped SHORT no neck can fix (ux pf8/pf9: a GND terminal bridge into
    C61 slashed across SDRAM_A2's In1.Cu trunk; the neck took it to the 0.0889
    floor and the crossing shipped). And a last bit, from the exact end to
    the grid, that the floor width still leaves inside a clearance, nearer
    than either of its ends stands (_nearer_than_its_end): a graze the terminal has where
    it stands is left for the DRC report. Both are necked all the same, for a
    caller that reads no `hard`. Callers at route-attempt boundaries treat
    a non-empty `hard` as route failure -- an honest failure beats a shipped
    short -- while clearance-only grazes stay in the neck regime. The hard test
    uses RAW distances (no #436 class excess, no #326 pad-override adjustment):
    those model CLEARANCE rules, and folding them in would reject legal copper
    that merely violates clearance (which stays a visible DRC flag).

    `floor` defaults to the board's fab track-width minimum (issue #176): necking
    to the grid step (0.05 mm) used to emit sub-fab-floor copper. A rule of the
    board raises it track by track, on the layer each is on (config.neck_floor).

    ``area_neck`` (#1843) first necks ``segments`` to a rule area's track
    width (`area_clearance.narrow_tracks`), which SPLITS tracks and rewrites
    the list: pass False when ``segments`` is a subset of the route's list
    (the pieces would land in the subset only), after necking the whole."""
    if floor is None:
        floor = _fab_track_floor(pcb_data)
    necked = 0
    hard = []
    # #1843: the width passes before this one rebuild every width
    if area_neck:
        _area_narrow_tracks(segments, config, net_id, pcb_data)
    for s in segments:
        if not _touches_terminal(s, term_pts):
            continue
        # #1843: a terminal in a rule area is held to the area's rule, per
        # piece it ships as (the helpers fold the area)
        short_by, own_l, d, edge_room, _sense_d = _terminal_short_by(
            s, term_pts, pcb_data, net_id, config)
        # #1159: a graze is an edge gap BELOW the rule. Copper exactly at the
        # rule is legal (the writer emits 1 nm coordinates, so 1 nm is the
        # only tolerance the test needs); the 1e-4 margin belongs to the neck
        # TARGET, once a real graze exists, and never to the trigger.
        if short_by > NECK_GRAZE_TOL:
            # 1e-4: stay just inside the rule
            allowed_half = min(d - own_l, edge_room) - 1e-4
            # #1546: a terminal welded to the net's own track (a fanout or
            # diff-pair stub end) may neck to that track's width: copper that
            # wide already ends there, so a terminal no wider adds nothing at
            # the junction, where the graze sits.
            # Whatever it welds to, no neck goes below the minimum a rule sets
            # the net on this layer, or the rule area the track lies in does
            # (config.neck_floor): `segments` has just been drawn at it there.
            s_floor = _neck_floor(config, s, min(floor, _joined_track_width(
                pcb_data, net_id, s, term_pts, segments)))
            # Hard test BEFORE necking, on the RAW distance: a
            # centreline within floor/2 of a foreign copper EDGE overlaps it
            # at any emittable width -- a physical short, not a graze.
            d_raw = min(_seg_foreign_seg_dist(pcb_data, net_id, s.start_x,
                                              s.start_y, s.end_x, s.end_y, s.layer),
                        _sense_d)
            if d_raw < s_floor / 2.0 - 1e-6:
                hard.append((s, d_raw, None))
                continue
            d_pad = _bare_pad_dist(s, pcb_data, net_id, s_floor / 2.0 - 1e-6)
            if d_pad < s_floor / 2.0 - 1e-6:
                hard.append((s, d_pad, None))
            elif own_l + s_floor / 2.0 - d > NECK_GRAZE_TOL:
                inside = _nearer_than_its_end(s, term_pts, pcb_data, net_id, config,
                                              own_l, s_floor / 2.0)
                if inside:
                    hard.append((s, min(d_raw, d_pad), inside, 'narrowest'))
            new_w = max(s_floor, 2.0 * allowed_half)
            if new_w < s.width - 1e-9:
                # --escalation off: a graze that only a narrower terminal can
                # clear is a refusal, not narrower copper. It joins the hard
                # list so the caller fails the route and reports it (#842),
                # carrying how far short of the rule it is (#1159): it is a
                # clearance graze, not a short.
                from fab_tiers import may_narrow, note_narrowing
                if not may_narrow():
                    hard.append((s, d_raw, short_by))
                    continue
                note_narrowing(net_id, 'track_width', s.width, new_w, 'terminal neck')
                s.width = round(new_w, 4)
                necked += 1
    return necked, hard


def _neck_route_terminal_grazes(segments, path, coord, start_original, end_original,
                                pcb_data, net_id, config):
    """Run _neck_terminal_grazes for a converted multipoint edge/tap, recomputing the
    terminal points from the path endpoints + original pad positions. Called AFTER
    _apply_neckdown_widths / uniform_width so the graze-neck is authoritative: those
    passes rebuild every width from the pad-distance taper and would otherwise restore
    a grazing terminal to full/base width, undoing the neck (issue #212).

    Returns the `hard` list from _neck_terminal_grazes: terminal copper that
    physically OVERLAPS a foreign track, via or pad even at the fab floor, and
    before it the lines to a far terminal (_far_bridge). Callers must
    treat a non-empty return as edge/route FAILURE (shipped-short class, ux
    pf9) -- the neck alone cannot fix a crossing."""
    if pcb_data is None or not path:
        return []
    term_pts = [coord.to_float(path[0][0], path[0][1]),
                coord.to_float(path[-1][0], path[-1][1])]
    if start_original:
        term_pts.append((start_original[0], start_original[1]))
    if end_original:
        term_pts.append((end_original[0], end_original[1]))
    _necked, _hard = _neck_terminal_grazes(segments, term_pts, pcb_data,
                                           net_id, config)
    far = [_far_bridge(segments, path, end, coord, exact, pcb_data, net_id, config)
           for end, exact in ((0, start_original), (-1, end_original))]
    return [h for h in far if h] + _hard


def _exact_end_on_terminal_leg(n, f, o, tol=1e-6):
    """Does `o` lie on the leg from `n` to `f`, strictly past `n` and before
    `f`? (Then a stub from `f` to `o` doubles back along the leg.)"""
    dx, dy = f[0] - n[0], f[1] - n[1]
    L2 = dx * dx + dy * dy
    if L2 < 1e-18:
        return False
    t = ((o[0] - n[0]) * dx + (o[1] - n[1]) * dy) / L2
    if not (0.0 < t < 1.0):
        return False
    return abs((o[0] - n[0]) * dy - (o[1] - n[1]) * dx) / math.sqrt(L2) <= tol


def _straight_where_no_neck_may(way, cell, layer, pcb_data, net_id, config):
    """Whether a terminal leg runs its `way` [(x, y), ..] from its exact end to the point
    beyond its grid `cell`, the cell left out: over the cell it comes inside
    the clearance of what stands beside it, the neck that clears it
    (`_neck_terminal_grazes`) is narrower than the track_width minimum of the
    rule area there, and the straight leg keeps the clearance at that minimum,
    as KiCad grades it. A cell stands up to half a grid step nearer than the
    end does: 6 um beside two escapes laid at exactly the rule. False without
    an area that sets a minimum."""
    if not _area_has_track_minimum(config):
        return False
    from net_queries import kicad_grades_shortfall
    w = config.get_net_track_width(net_id, layer)
    exact, beyond = way[0], way[-1]

    def piece(a, b):
        """(how far a piece from a to b comes inside the clearance, drawn as the area has it; the area's minimum there; its width)"""
        s = Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=w, layer=layer, net_id=net_id)
        low = _area_track_minimum(config, s)
        s.width = max(w, low)
        return _terminal_short_by(s, [exact, cell], pcb_data, net_id, config)[0], low, s.width
    over = [piece(exact, cell), piece(cell, beyond)]
    # (the width _neck_terminal_grazes would take it to)
    if not any(by > NECK_GRAZE_TOL and wide - 2.0 * by - 2e-4 < low - 1e-9 for by, low, wide in over):
        return False
    return not any(kicad_grades_shortfall(piece(a, b)[0]) for a, b in zip(way, way[1:]))


def _merge_terminal_to_exact(path, term_idx, neighbor_idx, original, pts,
                             pcb_data, net_id, config, layer_names):
    """#4: route.py is on-grid, but a route's TERMINAL connects to an off-grid pad
    or fanout escape. When the terminal grid cell lands inside a foreign pad's
    clearance (a quantised stand-in for the real, off-grid endpoint) but the EXACT
    endpoint -- and the segment from the neighbour point to it -- clear that pad,
    replace pts[term_idx] with the exact endpoint so the terminal segment runs to
    the clean point and the grazing grid-cell vertex disappears. Returns True if
    merged (caller then skips the separate connection stub). Uses explicit path
    indices, not coordinate matching, so float noise can't pick the wrong segment.

    Also merged, whatever the grid cell clears: an exact endpoint lying ON the
    terminal leg short of the grid cell (an off-grid pad centre the on-grid leg
    runs through), where the stub would only double back along the leg.

    ...and a terminal whose grid cell stands inside the clearance of other
    copper that no neck may clear there (_straight_where_no_neck_may).

    The leg to the exact end runs at multiples of 45 degrees unless it is no
    longer than a grid step: its corner goes into PATH and PTS beside the end
    (PATH's cell there names the layer alone)."""
    if original is None or len(path) < 2:
        return False
    if path[term_idx][2] != path[neighbor_idx][2]:
        return False  # via at the very endpoint -> leave it on grid
    ox, oy, ol = original
    if layer_names[path[term_idx][2]] != ol:
        return False
    fx, fy = pts[term_idx]
    if abs(ox - fx) < 1e-9 and abs(oy - fy) < 1e-9:
        return False  # exact endpoint already is the grid cell
    if _exact_end_on_terminal_leg(pts[neighbor_idx], (fx, fy), (ox, oy)):
        # The off-grid endpoint lies on the terminal leg itself, short of the
        # grid cell: the leg overshoots it and the connecting stub would run
        # straight back along the leg. End the leg there instead -- a sub-span
        # of copper the route already cleared.
        pts[term_idx] = (ox, oy)
        return True
    # #1136: each foreign pad at the clearance check_drc grades the pair at
    # on this layer (the base, with the foreign class excess folded per pad).
    _base, _ncl = _pair_floor(config, net_id, ol)
    margin = _base + config.get_net_track_width(net_id, ol) / 2.0
    def lay(way):
        """the terminal leg along WAY (the exact end's last point to the neighbour), its corner into the path"""
        pts[term_idx] = (ox, oy)
        for corner in way[1:-1]:
            at = max(term_idx, neighbor_idx)
            path.insert(at, path[term_idx])
            pts.insert(at, corner)
        return True

    ways = ([[(ox, oy), pts[neighbor_idx]]] if math.dist((ox, oy), pts[neighbor_idx]) <= config.grid_step
            else eight_ways.ways((ox, oy), pts[neighbor_idx]))
    if _pt_foreign_pad_dist(pcb_data, net_id, fx, fy, ol,
                            base_clearance=_base,
                            net_clearances=_ncl, config=config) >= margin:
        for way in ways:
            if _straight_where_no_neck_may(way, (fx, fy), ol, pcb_data, net_id, config):
                return lay(way)
        return False  # grid cell already clear -> nothing to fix
    if _pt_foreign_pad_dist(pcb_data, net_id, ox, oy, ol,
                            base_clearance=_base,
                            net_clearances=_ncl, config=config) < margin:
        return False  # exact endpoint also too close (placement) -> can't fix here
    nx, ny = pts[neighbor_idx]
    # Only relocate the endpoint of a SHORT terminal segment. simplify_path (caller,
    # before this) collapses collinear runs, so the terminal segment can be long;
    # moving its far end to an off-grid point would tilt the whole run into a long
    # diagonal that cuts across cells reserved for other copper (keks #158). When the
    # terminal segment is longer than ~1 grid cell, keep the grid endpoint and let the
    # caller's short connecting stub run out to the exact point instead.
    if math.hypot(nx - fx, ny - fy) > 1.5 * config.grid_step:
        return False  # long terminal segment -> keep grid end + short stub
    for way in ways:
        if all(_seg_foreign_pad_dist(pcb_data, net_id, *a, *b, ol,
                                     base_clearance=_base,
                                     net_clearances=_ncl, config=config) >= margin - 1e-6
               for a, b in zip(way, way[1:])):
            return lay(way)
    return False  # merged terminal segment would graze -> keep grid + stub


def print_route_stats(stats: dict, print_prefix: str = "  "):
    """Print A* routing statistics in a readable format.

    Args:
        stats: Dictionary of statistics from route_multi_with_stats
        print_prefix: Prefix for each line (default: "  ")
    """
    print(f"{print_prefix}A* Search Statistics:")
    print(f"{print_prefix}  Cells expanded:  {int(stats.get('cells_expanded', 0)):,} (popped from open set)")
    print(f"{print_prefix}  Cells pushed:    {int(stats.get('cells_pushed', 0)):,} (added to open set)")
    print(f"{print_prefix}  Cells revisited: {int(stats.get('cells_revisited', 0)):,} (path improvements)")
    print(f"{print_prefix}  Duplicate skips: {int(stats.get('duplicate_skips', 0)):,} (already in closed)")
    print(f"{print_prefix}  Path length:     {int(stats.get('path_length', 0)):,} grid steps")
    print(f"{print_prefix}  Path cost:       {int(stats.get('path_cost', 0)):,}")
    print(f"{print_prefix}  Via count:       {int(stats.get('via_count', 0)):,}")
    print(f"{print_prefix}  Initial h:       {int(stats.get('initial_h', 0)):,}")
    print(f"{print_prefix}  Final g:         {int(stats.get('final_g', 0)):,}")
    print(f"{print_prefix}  Open set size:   {int(stats.get('open_set_size', 0)):,} (at termination)")
    print(f"{print_prefix}  Closed set size: {int(stats.get('closed_set_size', 0)):,} (unique visited)")

    # Computed ratios
    h_ratio = stats.get('heuristic_ratio', 0)
    if h_ratio > 0:
        # Note: h_ratio > 1.0 is expected when using weighted A* (h_weight > 1.0)
        # The heuristic is multiplied by h_weight to trade optimality for speed
        if abs(h_ratio - 1.0) < 0.01:
            quality = "perfect heuristic"
        elif h_ratio < 1.0:
            quality = "admissible (underestimate)"
        else:
            quality = f"weighted A* (h_weight ~{h_ratio:.1f})"
        print(f"{print_prefix}  Heuristic ratio: {h_ratio:.3f} (h/g, {quality})")

    exp_ratio = stats.get('expansion_ratio', 0)
    if exp_ratio > 0:
        quality = "excellent" if exp_ratio < 2 else "good" if exp_ratio < 5 else "poor" if exp_ratio < 20 else "very poor"
        print(f"{print_prefix}  Expansion ratio: {exp_ratio:.1f}x path length ({quality})")

    revisit_ratio = stats.get('revisit_ratio', 0)
    if revisit_ratio >= 0:
        print(f"{print_prefix}  Revisit ratio:   {revisit_ratio:.3f} (path improvements / expanded)")

    skip_ratio = stats.get('skip_ratio', 0)
    if skip_ratio >= 0:
        print(f"{print_prefix}  Skip ratio:      {skip_ratio:.3f} (duplicates / total pops)")


def _print_obstacle_map(obstacles: 'GridObstacleMap', center_gx: int, center_gy: int, layer: int, radius: int = 20, print_prefix: str = ""):
    """Print a visual map of blocking around a center point."""
    print(f"{print_prefix}  Obstacle map around ({center_gx}, {center_gy}) layer={layer} (radius={radius}):")
    for dy in range(-radius, radius + 1):
        row = []
        for dx in range(-radius, radius + 1):
            cx, cy = center_gx + dx, center_gy + dy
            if dx == 0 and dy == 0:
                row.append('T')
            elif obstacles.is_blocked(cx, cy, layer):
                row.append('#')
            else:
                row.append('.')
        print(f"{print_prefix}    {''.join(row)}")


def _near_blocked_masks(blocked, segs, vias, pads, expansion_grid,
                        via_expansion_grid):
    """Row masks (segments, vias, pads) of the rows
    `grid_router.identify_blocking_obstacles` can count against `blocked`.

    The scan counts a segment when a cell of its grid line has a blocked
    cell within `expansion_grid` (Chebyshev), a via within
    `via_expansion_grid` of its centre, a pad within its own (exp_x, exp_y)
    box. Every cell of a segment's line lies in the box of its two ends, so a
    row whose box, grown by its reach, misses the box of the blocked cells is
    counted for none of them: leaving it out changes no count. The masks keep
    row order, and with nothing blocked every row is kept (the scan then
    counts nothing either way)."""
    if not len(blocked):
        return (np.ones(len(segs), dtype=bool), np.ones(len(vias), dtype=bool),
                np.ones(len(pads), dtype=bool))
    bx0, by0 = int(blocked[:, 0].min()), int(blocked[:, 1].min())
    bx1, by1 = int(blocked[:, 0].max()), int(blocked[:, 1].max())
    e, ve = expansion_grid, via_expansion_grid
    if len(segs):
        near_s = ((np.maximum(segs[:, 0], segs[:, 2]) >= bx0 - e)
                  & (np.minimum(segs[:, 0], segs[:, 2]) <= bx1 + e)
                  & (np.maximum(segs[:, 1], segs[:, 3]) >= by0 - e)
                  & (np.minimum(segs[:, 1], segs[:, 3]) <= by1 + e))
    else:
        near_s = np.ones(0, dtype=bool)
    if len(vias):
        near_v = ((vias[:, 0] >= bx0 - ve) & (vias[:, 0] <= bx1 + ve)
                  & (vias[:, 1] >= by0 - ve) & (vias[:, 1] <= by1 + ve))
    else:
        near_v = np.ones(0, dtype=bool)
    if len(pads):
        near_p = ((pads[:, 0] + pads[:, 2] >= bx0) & (pads[:, 0] - pads[:, 2] <= bx1)
                  & (pads[:, 1] + pads[:, 3] >= by0) & (pads[:, 1] - pads[:, 3] <= by1))
    else:
        near_p = np.ones(0, dtype=bool)
    return near_s, near_v, near_p


def _identify_blocking_obstacles(
    blocked_positions: List[Tuple[int, int, int]],
    pcb_data: PCBData,
    config: GridRouteConfig,
    current_net_id: int = -1
) -> Dict[int, Tuple[str, int]]:
    """Identify which nets are blocking specific grid positions; net_id -> (name, count).

    The per-cell neighbourhood scan over every foreign segment/via/pad is done in
    Rust (grid_router.identify_blocking_obstacles, 0.16.1+). We build the
    grid-integer arrays for the foreign geometry and call it. There is no Python
    fallback: rebuild the router if the loaded binary predates 0.16.1."""
    try:
        import grid_router
        rust_fn = grid_router.identify_blocking_obstacles
    except (ImportError, AttributeError) as e:
        raise RuntimeError(
            "grid_router.identify_blocking_obstacles is unavailable -- rebuild the "
            "Rust router to 0.16.1+ (python3 build_router.py --from-source)") from e

    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)
    num_layers = len(config.layers)
    expansion_grid = max(1, coord.to_grid_dist(config.track_width + config.clearance))
    via_expansion_grid = max(1, coord.to_grid_dist(
        config.via_size / 2 + config.track_width / 2 + config.clearance))

    blocked = np.asarray(blocked_positions, dtype=np.int64) if blocked_positions \
        else np.empty((0, 3), dtype=np.int64)

    # Geometry-array memo (2026-08-14 profiling: 4,522 calls / 53s, each
    # rebuilding these arrays from a full board scan). The ALL-NETS arrays
    # depend only on (copper epoch, grid, layers, clearance/track/via
    # geometry); the per-call net exclusion is a STABLE boolean filter, so
    # the filtered arrays hold the same rows in the same order as the
    # original per-call build -- byte-identical inputs to the Rust scan.
    # (pad.net_id == 0 is excluded unconditionally in the base arrays,
    # exactly as the original loop did.)
    _gkey = (getattr(pcb_data, '_copper_epoch', 0), config.grid_step,
             tuple(config.layers), config.track_width, config.clearance,
             config.via_size)
    _gmemo = getattr(pcb_data, '_blockid_geom_memo', None)
    if _gmemo is not None and _gmemo[0] == _gkey:
        segs_all, vias_all, pads_all, seg_lifts = _gmemo[1:5]
    else:
        # #908: footprint copper the obstacle map lifts for a net is not a
        # blocker of that net; naming it sends the reader after copper the
        # router already ignores. {row: nets the row is lifted for}. Called
        # directly, not through _cached_own_pad_nets: that memo keys on
        # _foreign_seg_arr_cache, which the octolinear post-passes set to
        # None, and this memo already caches the answer per copper epoch.
        # The board's segments and vias in list order, as the foreign-copper
        # cache's whole-board snapshot holds them (coordinates, net ids, and
        # the graphic rows the obstacle map lifts with the nets they are
        # lifted for, from the same graphic_own_pad_nets), rounded onto the
        # grid as GridCoord.to_grid rounds: np.rint of the same product is
        # Python's round, half to even. A rebuild per copper epoch walked
        # every segment in Python, two to_grid calls each.
        if config.layers:
            _foreign_seg_arrays(pcb_data, config.layers[0])
        snap = (pcb_data._foreign_seg_arr_cache[1].get('_all')
                if config.layers and getattr(pcb_data, '_foreign_seg_arr_cache', None) else None)
        inv = coord.inv_step
        if snap is not None:
            lay, s_nid, s_ax, s_ay, s_bx, s_by, _hw, v_nid, v_x, v_y, _vhw, g_lift = snap
            li = np.fromiter((layer_map.get(l, -1) for l in lay), dtype=np.int64, count=len(lay))
            keep = li >= 0
            segs_all = np.stack([np.rint(s_ax[keep] * inv), np.rint(s_ay[keep] * inv),
                                 np.rint(s_bx[keep] * inv), np.rint(s_by[keep] * inv),
                                 li[keep], s_nid[keep]], axis=1).astype(np.int64) \
                if keep.any() else np.empty((0, 6), dtype=np.int64)
            row_of = np.cumsum(keep) - 1
            seg_lifts = {int(row_of[i]): lift for i, lift in g_lift if keep[i]}
            vias_all = (np.stack([np.rint(v_x * inv), np.rint(v_y * inv), v_nid],
                                 axis=1).astype(np.int64) if len(v_x)
                        else np.empty((0, 3), dtype=np.int64))
        else:                       # no routing layer: vias only, as before
            segs_all = np.empty((0, 6), dtype=np.int64)
            seg_lifts = {}
            via_rows = [(*coord.to_grid(via.x, via.y), via.net_id) for via in pcb_data.vias]
            vias_all = (np.asarray(via_rows, dtype=np.int64) if via_rows
                        else np.empty((0, 3), dtype=np.int64))

        pad_rows = []
        for ref, footprint in pcb_data.footprints.items():
            for pad in footprint.pads:
                if pad.net_id == 0:
                    continue
                gx, gy = coord.to_grid(pad.global_x, pad.global_y)
                if hasattr(pad, 'size_x'):
                    pad_half_x, pad_half_y = pad_rect_halfspan(pad)
                else:
                    pad_half_x = pad_half_y = 0.5
                ex_x = max(1, coord.to_grid_dist(pad_half_x + config.clearance + config.track_width / 2))
                ex_y = max(1, coord.to_grid_dist(pad_half_y + config.clearance + config.track_width / 2))
                if pad.drill and pad.drill > 0:
                    mask = (1 << num_layers) - 1  # through-hole: all layers
                else:
                    mask = 0
                    for layer_name in pad.layers:
                        if layer_name in layer_map:
                            mask |= 1 << layer_map[layer_name]
                if mask:
                    pad_rows.append((gx, gy, ex_x, ex_y, pad.net_id, mask))
        pads_all = (np.asarray(pad_rows, dtype=np.int64) if pad_rows
                    else np.empty((0, 6), dtype=np.int64))
        pcb_data._blockid_geom_memo = (_gkey, segs_all, vias_all, pads_all,
                                       seg_lifts)

    # Only the rows that can reach a blocked cell go to the scan
    # (`_near_blocked_masks`): it walks every row it is given, and a board
    # carries its whole copper here for a frontier a few cells wide.
    near_s, near_v, near_p = _near_blocked_masks(
        blocked, segs_all, vias_all, pads_all,
        int(expansion_grid), int(via_expansion_grid))
    if len(segs_all):
        keep = segs_all[:, 5] != current_net_id
        for row, lift in seg_lifts.items():
            if current_net_id in lift:
                keep[row] = False
        segs = segs_all[keep & near_s]
    else:
        segs = segs_all
    vias = vias_all[(vias_all[:, 2] != current_net_id) & near_v] if len(vias_all) \
        else vias_all
    pads = pads_all[(pads_all[:, 4] != current_net_id) & near_p] if len(pads_all) \
        else pads_all

    # Two calls, split by obstacle KIND (run-6 fix): copper (segments+vias,
    # rippable) versus pads (static). The merged count sent the operator on
    # named-rip goose chases -- measured on test-board run 5: GPIO7 kept being
    # cited AFTER its rip because the residue was its unrippable PAD, and the
    # decisive 1-cell track wall ranked under big-perimeter bystanders.
    _no_segs = np.empty((0, 6), dtype=np.int64)
    _no_vias = np.empty((0, 3), dtype=np.int64)
    _no_pads = np.empty((0, 6), dtype=np.int64)
    counts_copper = rust_fn(blocked, segs, vias, _no_pads,
                            int(expansion_grid), int(via_expansion_grid),
                            int(num_layers))
    counts_pads = rust_fn(blocked, _no_segs, _no_vias, pads,
                          int(expansion_grid), int(via_expansion_grid),
                          int(num_layers))
    blockers: Dict[int, Tuple[str, int, int, int]] = {}
    for nid in set(counts_copper) | set(counts_pads):
        net_name = pcb_data.nets[nid].name if nid in pcb_data.nets else f"net_{nid}"
        tc = int(counts_copper.get(nid, 0))
        pc = int(counts_pads.get(nid, 0))
        blockers[nid] = (net_name, tc + pc, tc, pc)
    return blockers


# --- deferred search diagnostics ---------------------------------------------
# The blocked-start dump and the probe/stuck chatter explain why an A* search
# STALLED. A stall is usually recovered moments later (neck-down retry, the
# other direction, rip-up), so these lines mostly narrate nets that route fine:
# over a 15-board corpus run, ~35% of these bytes sat on nets that ended in
# SUCCESS, and the category as a whole was ~50% of all routing output.
#
# So buffer them for the duration of one net's routing attempt and emit only if
# that net actually fails -- which is the moment they are worth reading, and
# where they now appear, directly above the FAILED line. `--verbose` streams
# them live as before.
_DEFERRED_DIAG: Optional[List[str]] = None


def _diag(msg: str) -> None:
    """Emit a search diagnostic: live, or into the active per-net capture."""
    if _DEFERRED_DIAG is None:
        print(msg)
    else:
        _DEFERRED_DIAG.append(msg)


@contextmanager
def deferred_diagnostics(config: GridRouteConfig = None):
    """Capture search diagnostics for one net instead of printing them.

    Yields the buffer (a list of lines), or None when diagnostics stream live --
    under `--verbose`, or when an outer capture is already active and owns them.
    The buffer stays readable after the block exits; pass it to
    `flush_diagnostics()` on the failure path.
    """
    global _DEFERRED_DIAG
    if (config is not None and getattr(config, 'verbose', False)) or _DEFERRED_DIAG is not None:
        yield None
        return
    buf: List[str] = []
    _DEFERRED_DIAG = buf
    try:
        yield buf
    finally:
        _DEFERRED_DIAG = None


def flush_diagnostics(buf: Optional[List[str]]) -> None:
    """Print diagnostics captured by `deferred_diagnostics` (no-op if empty).

    Repeated attempts on one net (wide then neck-down, the #189 via-unblock
    retry) re-run the same probe and re-report the same stall, verbatim. An
    exactly identical line says nothing new the second time, so identical lines
    collapse to their first occurrence, tagged with a repeat count.
    """
    if not buf:
        return
    counts: Dict[str, int] = {}
    order: List[str] = []
    for line in buf:
        if line in counts:
            counts[line] += 1
        else:
            counts[line] = 1
            order.append(line)
    for line in order:
        n = counts[line]
        print(f"{line}  [x{n}]" if n > 1 else line)
    del buf[:]


def _diagnose_blocked_start(obstacles: 'GridObstacleMap', cells: List, label: str, print_prefix: str = "", track_margin=0,
                            pcb_data: PCBData = None, config: GridRouteConfig = None, current_net_id: int = -1):
    """
    Diagnose why routing couldn't start from the given cells.

    Checks blocking status of start cells and their immediate neighbors.
    If pcb_data and config are provided, also identifies which nets are blocking.
    """
    if not cells:
        _diag(f"{print_prefix}  {label}: no cells to check")
        return

    # Check a sample of cells. One is enough to characterize a boxed-in
    # endpoint -- the sampled cells are neighbors of each other and report
    # near-identical blockage; --verbose keeps the wider sample.
    sample_n = 3 if (config is not None and getattr(config, 'verbose', False)) else 1
    sample_cells = cells[:sample_n]

    for gx, gy, layer in sample_cells:
        # Diagnostic sweep radius: the layer's margin, rounded UP to whole cells
        # (#156 margins are fractional and possibly per-layer; ceil is fine for
        # a why-blocked report)
        cell_margin = int(math.ceil(_margin_at(track_margin, layer)))
        # Check if the cell itself is blocked
        cell_blocked = obstacles.is_blocked(gx, gy, layer)

        # Check neighbors (8-connected)
        blocked_neighbors = 0
        total_neighbors = 0
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                if dx == 0 and dy == 0:
                    continue
                total_neighbors += 1
                # Check with margin if specified
                if cell_margin > 0:
                    neighbor_blocked = False
                    for mx in range(-cell_margin, cell_margin + 1):
                        for my in range(-cell_margin, cell_margin + 1):
                            if obstacles.is_blocked(gx + dx + mx, gy + dy + my, layer):
                                neighbor_blocked = True
                                break
                        if neighbor_blocked:
                            break
                else:
                    neighbor_blocked = obstacles.is_blocked(gx + dx, gy + dy, layer)
                if neighbor_blocked:
                    blocked_neighbors += 1

        status = "BLOCKED" if cell_blocked else "ok"
        margin_str = f" (margin={cell_margin})" if cell_margin > 0 else ""
        _diag(f"{print_prefix}  {label} cell ({gx}, {gy}, layer={layer}): {status}, {blocked_neighbors}/{total_neighbors} neighbors blocked{margin_str}")
        # The individual blocked-neighbor coordinates used to be listed here,
        # but only when ALL of them were blocked -- i.e. exactly when they are
        # the eight neighbors of the cell just printed, and so derivable from
        # it. That line alone was 18% of all routing output.

        # Identify what's blocking if pcb_data and config are provided
        if blocked_neighbors > 0 and pcb_data is not None and config is not None:
            # Collect blocked neighbor positions
            blocked_positions = []
            for dx in [-1, 0, 1]:
                for dy in [-1, 0, 1]:
                    if dx == 0 and dy == 0:
                        continue
                    if cell_margin > 0:
                        for mx in range(-cell_margin, cell_margin + 1):
                            for my in range(-cell_margin, cell_margin + 1):
                                if obstacles.is_blocked(gx + dx + mx, gy + dy + my, layer):
                                    blocked_positions.append((gx + dx + mx, gy + dy + my, layer))
                    else:
                        if obstacles.is_blocked(gx + dx, gy + dy, layer):
                            blocked_positions.append((gx + dx, gy + dy, layer))

            if blocked_positions:
                blockers = _identify_blocking_obstacles(blocked_positions, pcb_data, config, current_net_id)
                if blockers:
                    # Sort by count descending; say WHICH KIND of copper blocks.
                    # "GPIO7(1 pad)" is not a rip candidate; "GPIO7(2 track)"
                    # is -- the merged count used to read identically.
                    sorted_blockers = sorted(blockers.items(),
                                             key=lambda x: x[1][1], reverse=True)
                    blocker_strs = []
                    for _bnid, (name, _tot, tc, pc) in sorted_blockers[:5]:
                        parts = ([f"{tc} track"] if tc else []) \
                            + ([f"{pc} pad"] if pc else [])
                        blocker_strs.append(f"{name}({', '.join(parts) or 0})")
                    _diag(f"{print_prefix}    Blocking obstacles: {', '.join(blocker_strs)}")
                    # NOTE (1a903195, reverted here): this used to ALSO feed the
                    # track-blocking identities into `pcb_data._stuck_wall_blame`,
                    # which phase3_routing.try_phase3_ripup consumes as
                    # validator-named blockers -- and those sort ahead of every
                    # frontier-inferred tier. That made a DIAGNOSTIC pass a live
                    # input to rip VICTIM SELECTION, which is why the commit
                    # titled "diagnostics:" changed routing.
                    #
                    # Measured on neo6502 (set1): promoting stuck-probe walls
                    # left 8 nets disconnected (+3.3V, /A8, /D7, /D6, /D0, /A1,
                    # /A4, GND -- mostly one stranded pad each) where main
                    # finished clean, and the final --rip-existing-nets '*' step
                    # then repaired NONE of them, against 4-of-4 on main.
                    # It did buy 1 DRC violation -> 0. Keep the split-by-kind
                    # DIAGNOSTICS above (a pad is not a rip candidate, and the
                    # merged count hid that); drop only the rip-cascade feed.


def _via_drill_exclusion_radius(config: 'GridRouteConfig') -> int:
    """Grid-cell radius for the Rust router's same-path via-spacing guard, sized
    from the DRILL hole-to-hole minimum (same-net vias may touch copper but not
    drills). The router's check blocks Chebyshev dist <= 2*radius (issue #230)."""
    spacing = own_net_hole_spacing(config)
    if spacing <= 0 or config.grid_step <= 0:
        return 0
    return max(1, int(math.ceil((config.via_drill + spacing) / config.grid_step / 2.0)))


def _path_has_close_vias(path: Optional[List], config: 'GridRouteConfig') -> bool:
    """True if the path drops two of its OWN vias closer than the drill hole-to-hole
    minimum (a same-net VIA-DRILL-HOLE the obstacle map can't prevent within one
    A* path). A via is a layer change at a fixed (gx, gy)."""
    spacing = own_net_hole_spacing(config)
    if not path or spacing <= 0:
        return False
    via_cells = []
    for i in range(1, len(path)):
        if path[i][0] == path[i - 1][0] and path[i][1] == path[i - 1][1] \
                and path[i][2] != path[i - 1][2]:
            via_cells.append((path[i][0], path[i][1]))
    if len(via_cells) < 2:
        return False
    min_cc = (config.via_drill + spacing) / config.grid_step
    min_cc_sq = min_cc * min_cc
    seen = set()
    for gx, gy in via_cells:
        if (gx, gy) in seen:
            continue
        seen.add((gx, gy))
        for ox, oy in seen:
            if (ox, oy) != (gx, gy) and (gx - ox) ** 2 + (gy - oy) ** 2 < min_cc_sq:
                return True
    return False


# #529 absolute ceiling for dynamic iteration extension: bounds the open-set
# heap (~24-32 B/push) and wall clock even when every tranche keeps earning.
DYNAMIC_ITERATIONS_CEILING = 10_000_000


def _dynamic_iterations(config: 'GridRouteConfig') -> Tuple[int, dict]:
    """#529 dynamic iterations (DEFAULT ON; KICAD_DYNAMIC_ITERATIONS=0 reverts to
    static caps): (effective_base, kwargs) for a FULL search. The base is
    min(config.max_iterations, KICAD_DYNAMIC_ITERATIONS_CLAMP) -- CLAMP defaults
    to 1e7, i.e. no clamping (corpus: -29 incomplete nets over 150 boards); set
    CLAMP=200000 as the deliberate speed-over-completion dial. The search may then
    earn +1x base tranches while its closest approach (best_h, tracked in the Rust
    core) keeps improving, up to a flat 1e7 ceiling.
    Scope: probe-scale budgets never extend -- fast-fail retry configs clone the
    config with max_iterations = (2x) max_probe_iterations (5k default) precisely
    to give up early, so any base at or below 10k keeps its static cap. Oracle,
    plane, and pose (diff-pair centerline) searches don't go through this helper
    at all.
    With the knob OFF no kwarg is passed, so such runs are byte-identical to the
    pre-#529 caps and predate-0.19.2 grid_router binaries keep working."""
    if not env_knobs.DYNAMIC_ITERATIONS or config.max_iterations <= 10_000:
        return config.max_iterations, {}
    base = min(config.max_iterations, env_knobs.DYNAMIC_ITERATIONS_CLAMP)
    kwargs = {'max_iterations_ceiling': DYNAMIC_ITERATIONS_CEILING}
    # Quantum/grace dials (#529 A/B): only pass when non-default (they
    # postdate the ceiling kwarg; older binaries lack them).
    cells = env_knobs.DYNAMIC_ITERATIONS_QUANTUM_CELLS
    pct = env_knobs.DYNAMIC_ITERATIONS_QUANTUM_PCT
    if cells != 2.0 or pct != 2.0:
        kwargs['quantum_cells'] = cells
        kwargs['quantum_pct'] = pct
    if env_knobs.DYNAMIC_ITERATIONS_GRACE > 0:
        kwargs['grace_tranches'] = env_knobs.DYNAMIC_ITERATIONS_GRACE
    return base, kwargs


def _note_dynamic_extension(iters: int, base: int,
                            print_prefix: str = "") -> None:
    """One line of attribution when a full search ran past the static cap."""
    if iters > base:
        _diag(f"{print_prefix}dynamic iterations (#529): search extended to "
              f"{iters} (base {base})")


def _probe_route_with_frontier(
    router: 'GridRouter',
    obstacles: 'GridObstacleMap',
    forward_sources: List,
    forward_targets: List,
    config: 'GridRouteConfig',
    print_prefix: str = "",
    direction_labels: Tuple[str, str] = ("forward", "backward"),
    track_margin=0,
    pcb_data: PCBData = None,
    current_net_id: int = -1
) -> Tuple[Optional[List], int, List, List, bool, int, int]:
    """Two-pass wrapper: route with the same-path via-spacing guard OFF (fast),
    and only re-route the same leg with the guard ON if the result actually drops
    two same-net vias closer than the drill floor (#230). The vast majority of
    legs never trip it, so they pay nothing; only the rare offender pays one extra
    route. Falls back to the first (DRC-flawed but connected) path if the guarded
    re-route fails to connect at all."""
    result = _probe_route_with_frontier_once(
        router, obstacles, forward_sources, forward_targets, config,
        print_prefix, direction_labels, track_margin, pcb_data, current_net_id,
        via_exclusion_radius=0)
    path = result[0]
    if path is not None and _path_has_close_vias(path, config):
        ver = _via_drill_exclusion_radius(config)
        if ver > 0:
            retry = _probe_route_with_frontier_once(
                router, obstacles, forward_sources, forward_targets, config,
                print_prefix, direction_labels, track_margin, pcb_data, current_net_id,
                via_exclusion_radius=ver)
            if retry[0] is not None:
                return retry  # re-routed with manufacturable via spacing
    return result


class Rim(list):
    """The closed cells that stopped a search from one side which RAN OUT OF GROUND: all that is round the pocket it stands in. (A search that came
    to its budget leaves a plain list, the cells it happened to meet.)"""


def _probe_route_with_frontier_once(
    router: 'GridRouter',
    obstacles: 'GridObstacleMap',
    forward_sources: List,
    forward_targets: List,
    config: 'GridRouteConfig',
    print_prefix: str = "",
    direction_labels: Tuple[str, str] = ("forward", "backward"),
    track_margin=0,
    pcb_data: PCBData = None,
    current_net_id: int = -1,
    via_exclusion_radius: int = 0
) -> Tuple[Optional[List], int, List, List, bool, int, int]:
    """
    Probe routing with fail-fast on stuck directions.

    Uses bidirectional probing to detect if either endpoint is blocked early,
    avoiding expensive full searches that will fail anyway.

    Args:
        router: GridRouter instance
        obstacles: Obstacle map
        forward_sources: Source cells for forward direction
        forward_targets: Target cells for forward direction
        config: Routing configuration
        print_prefix: Prefix for print messages (e.g., "  " or "      ")
        direction_labels: Names for forward/backward directions
        track_margin: Extra FRACTIONAL margin in grid cells for wide tracks
            (power/impedance widths); scalar or per-layer list (#156)
        pcb_data: Optional PCB data for blocking obstacle identification
        current_net_id: Current net ID (for excluding from blocking analysis)

    Returns:
        (path, total_iterations, forward_blocked, backward_blocked, reversed_path, forward_iters, backward_iters)
        - path: The found path or None
        - total_iterations: Total iterations used
        - forward_blocked: Blocked cells from forward direction (for rip-up analysis)
        - backward_blocked: Blocked cells from backward direction (for rip-up analysis)
        - reversed_path: Whether path was found going backwards
        - forward_iters: Iterations used in forward direction
        - backward_iters: Iterations used in backward direction
    """
    first_label, second_label = direction_labels
    probe_iterations = config.max_probe_iterations
    _ver = via_exclusion_radius
    # #568: rung-aware via legality for THIS search only (set via a config
    # clone by the escalation retry; 0 = baseline, byte-identical in Rust).
    _vrung = getattr(config, 'via_rung', 0)

    # Track iterations per direction (first/second maps to forward/backward based on labels)
    first_total_iters = 0
    second_total_iters = 0

    # Probe forward direction
    tick()
    path, iterations, blocked_cells = router.route_with_frontier(
        obstacles, forward_sources, forward_targets, probe_iterations, track_margin=track_margin, via_exclusion_radius=_ver, via_rung=_vrung,
        collinear_vias=env_knobs.COLLINEAR_VIAS)
    first_probe_iters = iterations
    first_total_iters = first_probe_iters
    first_blocked = blocked_cells
    total_iterations = first_probe_iters
    reversed_path = False

    # Track blocked cells for both directions
    forward_blocked = first_blocked
    backward_blocked = []

    # Helper to map first/second to forward/backward based on labels
    def get_fwd_bwd_iters():
        if first_label == "forward":
            return first_total_iters, second_total_iters
        else:
            return second_total_iters, first_total_iters

    if path is not None:
        # Found in first probe
        forward_blocked = []  # Success - clear blocked cells
        fwd_iters, bwd_iters = get_fwd_bwd_iters()
        return path, total_iterations, forward_blocked, backward_blocked, reversed_path, fwd_iters, bwd_iters

    # Probe backward direction
    tick()
    path, iterations, blocked_cells = router.route_with_frontier(
        obstacles, forward_targets, forward_sources, probe_iterations, track_margin=track_margin, via_exclusion_radius=_ver, via_rung=_vrung,
        collinear_vias=env_knobs.COLLINEAR_VIAS)
    second_probe_iters = iterations
    second_total_iters = second_probe_iters
    second_blocked = blocked_cells
    total_iterations += second_probe_iters
    backward_blocked = second_blocked

    if path is not None:
        # Found in second probe
        backward_blocked = []  # Success - clear blocked cells
        fwd_iters, bwd_iters = get_fwd_bwd_iters()
        return path, total_iterations, forward_blocked, backward_blocked, True, fwd_iters, bwd_iters

    # Both probes failed to find a path - check if both reached max iterations
    # Only try full search if BOTH probes reached max-probe-iterations (meaning both directions are worth exploring)
    first_reached_max = first_probe_iters >= probe_iterations
    second_reached_max = second_probe_iters >= probe_iterations

    if not (first_reached_max and second_reached_max):
        # At least one probe didn't reach max - that direction is stuck, skip full search
        if not first_reached_max and not second_reached_max:
            _diag(f"{print_prefix}Both directions stuck ({first_label}={first_probe_iters}, {second_label}={second_probe_iters} < {probe_iterations})")
            _diagnose_blocked_start(obstacles, forward_sources, first_label, print_prefix, track_margin,
                                    pcb_data=pcb_data, config=config, current_net_id=current_net_id)
            _diagnose_blocked_start(obstacles, forward_targets, second_label, print_prefix, track_margin,
                                    pcb_data=pcb_data, config=config, current_net_id=current_net_id)
        elif not first_reached_max:
            _diag(f"{print_prefix}{first_label} stuck ({first_probe_iters} < {probe_iterations}), {second_label}={second_probe_iters}")
            _diagnose_blocked_start(obstacles, forward_sources, first_label, print_prefix, track_margin,
                                    pcb_data=pcb_data, config=config, current_net_id=current_net_id)
        else:
            _diag(f"{print_prefix}{second_label} stuck ({second_probe_iters} < {probe_iterations}), {first_label}={first_probe_iters}")
            _diagnose_blocked_start(obstacles, forward_targets, second_label, print_prefix, track_margin,
                                    pcb_data=pcb_data, config=config, current_net_id=current_net_id)
            # Print visual obstacle map around the stuck target
            if forward_targets and config.debug_lines:
                tgt = forward_targets[0]
                _print_obstacle_map(obstacles, tgt[0], tgt[1], tgt[2], radius=15, print_prefix=print_prefix)
        fwd_iters, bwd_iters = get_fwd_bwd_iters()
        if not first_reached_max:
            forward_blocked = Rim(forward_blocked)
        if not second_reached_max:
            backward_blocked = Rim(backward_blocked)
        return None, total_iterations, forward_blocked, backward_blocked, False, fwd_iters, bwd_iters

    # Both probes reached max iterations - do full search on forward direction
    _diag(f"{print_prefix}Probe: {first_label}={first_probe_iters}, {second_label}={second_probe_iters} iters, trying {first_label} with full iterations...")

    _dyn_base, _dyn_kw = _dynamic_iterations(config)

    def _full(src, tgt):
        tick()
        return router.route_with_frontier(
            obstacles, src, tgt, _dyn_base, track_margin=track_margin, via_exclusion_radius=_ver, via_rung=_vrung,
            collinear_vias=env_knobs.COLLINEAR_VIAS, **_dyn_kw)

    if not _ver and not env_knobs.COLLINEAR_VIAS:
        # Whether there is a way at all is asked of the map before a whole
        # search looks for one: where there is none it would go through all the
        # ground it can reach before it said so, or end at its budget.
        tick()
        joined, here, there = open_ground.between(obstacles, forward_sources, forward_targets,
                                                  config.get_layer_costs(), track_margin, _vrung)
        if not joined:
            _diag(f"{print_prefix}No way: the ground of the two sides is apart ({here} and {there} cells)")
            only_path = getattr(config, 'path_only', False)
            if not only_path or getattr(config, 'closed_by', False) and min(here, there) < _dyn_base:
                # (all that closes the side with less ground: its search goes through it, and ends. What the
                # other's would meet, going through the rest of the board, is in nobody's way, and a net that
                # has to be taken up is read from the side that ends first: the other one's steps count as more)
                ends = forward_sources, forward_targets
                _none, its_iters, its_blocked = _full(*(ends if here <= there else ends[::-1]))
                total_iterations += its_iters
                if min(here, there) < _dyn_base:
                    its_blocked = Rim(its_blocked)
                if here <= there:
                    first_total_iters += its_iters
                    forward_blocked = its_blocked
                    second_total_iters = second_total_iters if only_path else max(second_total_iters, first_total_iters + 1)
                else:
                    second_total_iters += its_iters
                    backward_blocked = its_blocked
                    first_total_iters = first_total_iters if only_path else max(first_total_iters, second_total_iters + 1)
            fwd_iters, bwd_iters = get_fwd_bwd_iters()
            return None, total_iterations, forward_blocked, backward_blocked, False, fwd_iters, bwd_iters

    path, full_iters, full_blocked = _full(forward_sources, forward_targets)
    _note_dynamic_extension(full_iters, _dyn_base, print_prefix)
    first_total_iters += full_iters
    total_iterations += full_iters

    if path is not None:
        forward_blocked = []
        fwd_iters, bwd_iters = get_fwd_bwd_iters()
        return path, total_iterations, forward_blocked, backward_blocked, False, fwd_iters, bwd_iters

    # Forward failed, try backward
    _diag(f"{print_prefix}No route found after {full_iters} iterations ({first_label}), trying {second_label}...")
    forward_blocked = full_blocked

    path, backward_full_iters, backward_full_blocked = _full(forward_targets, forward_sources)
    _note_dynamic_extension(backward_full_iters, _dyn_base, print_prefix)
    second_total_iters += backward_full_iters
    total_iterations += backward_full_iters

    if path is not None:
        backward_blocked = []
        fwd_iters, bwd_iters = get_fwd_bwd_iters()
        return path, total_iterations, forward_blocked, backward_blocked, True, fwd_iters, bwd_iters

    backward_blocked = backward_full_blocked
    fwd_iters, bwd_iters = get_fwd_bwd_iters()
    return None, total_iterations, forward_blocked, backward_blocked, False, fwd_iters, bwd_iters


def _free_on_pad_cells(pad, layer_idx, config, obstacles, coord,
                       skip_cell=None):
    """Grid cells on `pad`'s copper that are FREE for tracks on `layer_idx`,
    keeping the whole track cross-section inside the copper (half-dims minus
    track/2) so a landing there adds no copper edge nearer any obstacle than
    the pad itself already has. Non-axis-aligned (rect_rotation) pads yield
    nothing. Part of the #479 blocked-terminal seeding (see callers)."""
    # The landing rule is shared with placement's keep-out channel (#1031),
    # which must not accept a pose this function would find no cell on.
    from net_queries import pad_landing_extent
    # The pad's copper on THIS layer (a per-layer padstack's smaller layer):
    # a landing seeded from the max-over-layers model ends a track on copper
    # only another layer has, which KiCad grades open.
    from kicad_parser import pad_on_layer
    _lname = (config.layers[layer_idx]
              if 0 <= layer_idx < len(getattr(config, 'layers', ()) or ()) else None)
    pad = pad_on_layer(pad, _lname, joins=True)
    # getattr: connectivity._EndpointStub (zero size, no `shape`) reaches
    # here from the end-of-run reconciliation; it must yield no cells, not
    # raise.
    _ext = pad_landing_extent(pad.size_x, pad.size_y,
                              getattr(pad, 'shape', None),
                              getattr(pad, 'rect_rotation', 0.0),
                              config.track_width)
    if _ext is None:
        return []
    half_x, half_y, round_outline = _ext
    gx0, gy0 = coord.to_grid(pad.global_x - half_x, pad.global_y - half_y)
    gx1, gy1 = coord.to_grid(pad.global_x + half_x, pad.global_y + half_y)
    cells = []
    for cgx in range(gx0, gx1 + 1):
        cx = cgx * coord.grid_step
        if abs(cx - pad.global_x) > half_x:
            continue
        for cgy in range(gy0, gy1 + 1):
            if skip_cell is not None and (cgx, cgy) == skip_cell:
                continue
            cy = cgy * coord.grid_step
            if abs(cy - pad.global_y) > half_y:
                continue
            if round_outline:
                rx = max(half_x, 1e-9)
                ry = max(half_y, 1e-9)
                if (((cx - pad.global_x) / rx) ** 2
                        + ((cy - pad.global_y) / ry) ** 2) > 1.0:
                    continue
            if obstacles.is_blocked(cgx, cgy, layer_idx):
                continue
            cells.append((cgx, cgy))
    return cells


def _keepout_clear_cells(cells, gate, net_id, config, layer, coord):
    """The (gx, gy) of `cells` whose grid point takes a track end of the net
    on `layer` without reaching into a keep-out forbidding it (#1777)."""
    if gate is None or not cells:
        return list(cells)
    clear = gate.ends_clear(net_id, layer, config.get_net_track_width(net_id, layer),
                            *zip(*(coord.to_float(*c) for c in cells)))
    return [c for c, ok in zip(cells, clear.tolist()) if ok]


def _augment_blocked_pad_terminals(endpoints, pcb_data, net_id, config,
                                   obstacles):
    """#479 (kbic65 stabilizer NPTH): when a PAD endpoint's grid cell is
    hard-blocked -- a foreign NPTH keep-out reaching over the pad centre --
    add the pad's FREE on-copper cells as extra endpoint cells, so the route
    can terminate on copper it is allowed to touch instead of failing at an
    unsteppable start. No-op for the overwhelmingly common case of a free
    endpoint cell. Endpoint rows are (gx, gy, layer_idx, orig_x, orig_y).
    A seeded cell welds to its own grid point, and is offered only where a
    track end there stays out of every keep-out forbidding tracks on the
    layer (#1777): the map's stamps can leave a cell free whose disc still
    reaches into the area."""
    coord = GridCoord(config.grid_step)
    gate = _keepout_gate(pcb_data)
    out = list(endpoints)
    seen = set()
    for ep in endpoints:
        gx, gy, layer_idx, ox, oy = ep[0], ep[1], ep[2], ep[3], ep[4]
        try:
            if not obstacles.is_blocked(gx, gy, layer_idx):
                continue
        except Exception:
            continue
        for pad in pcb_data.pads_by_net.get(net_id, []):
            if abs(pad.global_x - ox) > 1e-3 or abs(pad.global_y - oy) > 1e-3:
                continue
            key = (round(pad.global_x, 4), round(pad.global_y, 4), layer_idx)
            if key not in seen:
                seen.add(key)
                free = _free_on_pad_cells(pad, layer_idx, config, obstacles,
                                          coord, skip_cell=(gx, gy))
                free = _keepout_clear_cells(free, gate, net_id, config,
                                            config.layers[layer_idx], coord)
                if free:
                    print(f"    endpoint cell blocked for {pad.component_ref}."
                          f"{pad.pad_number} -- seeded {len(free)} free "
                          f"on-pad cell(s)")
                    out.extend((cgx, cgy, layer_idx,
                                cgx * coord.grid_step, cgy * coord.grid_step)
                               for cgx, cgy in free)
            break
    return out


def _augment_all_blocked_pad_side(cells, pad, config, obstacles,
                                  pcb_data=None, net_id=None):
    """Multipoint-edge variant of the #479 blocked-terminal seeding: `cells`
    is one side's (gx, gy, layer_idx) set for a pad (possibly island-widened).
    Only when EVERY cell is blocked -- the route cannot start anywhere -- seed
    the pad's free on-copper cells on each candidate layer, each one clear of
    the keep-outs forbidding tracks there (#1777; the route welds to the
    seeded cell itself, see route_multipoint_main)."""
    if pad is None or not cells:
        return cells
    try:
        if any(not obstacles.is_blocked(gx, gy, li) for gx, gy, li in cells):
            return cells
    except Exception:
        return cells
    coord = GridCoord(config.grid_step)
    gate = _keepout_gate(pcb_data)
    if net_id is None:
        net_id = getattr(pad, 'net_id', None)
    extra = []
    for li in sorted({li for _, _, li in cells}):
        extra.extend((cgx, cgy, li) for cgx, cgy in _keepout_clear_cells(
            _free_on_pad_cells(pad, li, config, obstacles, coord),
            gate, net_id, config, config.layers[li], coord))
    if extra:
        print(f"    endpoint cell blocked for {pad.component_ref}."
              f"{pad.pad_number} -- seeded {len(extra)} free on-pad cell(s)")
        return list({*cells, *extra})
    return cells


def oracle_link_end_layers(pcb_data: PCBData, net_id: int, x: float, y: float,
                           layer, routing_layers) -> List[str]:
    """The routing layers one forced-link end (#572) is copper on.

    A named layer in the stack is the answer. KiCad anchors a VIA or a plated
    barrel with no layer (kicad-cli's "Via ... on F.Cu - B.Cu" parses to None)
    and the exact source spells a through-hole pad '*.Cu': such an end is
    copper on every layer it spans, so it is resolved against the net's own
    via or plated pad at that point -- the via's span (blind/buried included),
    the pad's expanded layers. Nothing of the net there: [] (the end is not
    routable here). Measured: an FPGA pin's link to a drop via was refused
    outright as 'layer not in the routing stack (F.Cu / None)'."""
    if layer in routing_layers:
        return [layer]
    if layer is not None and '*' not in str(layer) and '&' not in str(layer):
        return []
    from geometry_utils import via_on_layer
    from net_queries import expand_pad_layers
    for v in pcb_data.vias:
        if v.net_id == net_id and \
                math.hypot(v.x - x, v.y - y) <= v.size / 2.0 + 1e-3:
            return [l for l in routing_layers if via_on_layer(v, l)]
    for p in pcb_data.pads_by_net.get(net_id, []):
        if not pad_is_plated_through(p):
            continue
        if math.hypot(p.global_x - x, p.global_y - y) \
                <= max(p.size_x, p.size_y) / 2.0 + 1e-3:
            cu = set(expand_pad_layers(p.layers, list(routing_layers)))
            return [l for l in routing_layers if l in cu]
    return []


def _on_own_copper(pcb_data: PCBData, net_id: int, x: float, y: float,
                   layer: str) -> bool:
    """Whether (x, y) lies on the net's own pad, via or track on `layer`."""
    from geometry_utils import point_to_segment_distance, via_on_layer
    from net_queries import expand_pad_layers
    for v in pcb_data.vias:
        if v.net_id == net_id and via_on_layer(v, layer) \
                and math.hypot(v.x - x, v.y - y) <= v.size / 2.0:
            return True
    for s in pcb_data.segments:
        if s.net_id == net_id and s.layer == layer and \
                point_to_segment_distance(x, y, s.start_x, s.start_y,
                                          s.end_x, s.end_y) <= s.width / 2.0:
            return True
    cu = list(pcb_data.board_info.copper_layers)
    for p in pcb_data.pads_by_net.get(net_id, []):
        if layer in expand_pad_layers(p.layers, cu) and \
                abs(p.global_x - x) <= p.size_x / 2.0 and \
                abs(p.global_y - y) <= p.size_y / 2.0:
            return True
    return False


def step_link_end_into_fill(pcb_data: PCBData, net_id: int, end, other,
                            layer: str, layer_index: int,
                            config: GridRouteConfig,
                            obstacles: GridObstacleMap, reach: float = 0.5):
    """A forced-link end (#572) on fill, moved to where a track may start.

    The oracle's anchors are the two clusters' nearest approach, so an end
    that is not on the net's own pad, via or track sits on its island's
    EDGE -- and that edge stands at clearance from the foreign copper that
    carved it. A track centred there reaches half its width past the fill,
    into that clearance, and the end's grid cell is one the obstacle map
    blocks (a source cell is stamped free all the same). Walk from the end
    away from the other end -- into its own island, the direction the
    nearest-approach pair points -- and return the first point on the net's
    fill whose grid cell the map leaves free. The end unchanged when it is on
    own copper or no such point lies within `reach`: it then routes as it
    always did."""
    x, y = end
    dx, dy = x - other[0], y - other[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return end
    from plane_fill_model import get_fill_models
    models = get_fill_models(pcb_data, net_id).get(layer, [])
    if not models or _on_own_copper(pcb_data, net_id, x, y, layer):
        return end
    coord = GridCoord(config.grid_step)
    ux, uy = dx / d, dy / d
    step = config.grid_step / 2.0
    t = config.track_width / 2.0
    while t <= reach:
        px, py = x + ux * t, y + uy * t
        gx, gy = coord.to_grid(px, py)
        if not obstacles.is_blocked(gx, gy, layer_index) and \
                any((m.query_component(px, py) or 0) > 0 for m in models):
            return (px, py)
        t += step
    return end


def _forced_link_graze(result, a, b, pcb_data, net_id, config, coord):
    """`terminal_graze` of one routed forced link: its terminals are the
    path's two grid ends and the link's two anchors. None for a failed or
    copper-less result."""
    if not result or result.get('failed') or not result.get('new_segments'):
        return None
    path = result.get('path') or []
    term_pts = [a, b] + [coord.to_float(p[0], p[1]) for p in path[:1] + path[-1:]]
    return terminal_graze(result['new_segments'], term_pts, pcb_data, net_id,
                          config)


#: How far from a forced link's anchor (mm) `island_launch_rows` looks for
#: free cells of the anchor's own island.
ISLAND_LAUNCH_REACH = 1.0


def island_launch_rows(pcb_data: PCBData, net_id: int, end, other,
                       layer: str, layer_index: int, config: GridRouteConfig,
                       obstacles: GridObstacleMap,
                       reach: float = ISLAND_LAUNCH_REACH):
    """Launch rows for a forced-link end (#572) on fill, off its anchor: every
    grid point within `reach` of the end that lies on the SAME fill island
    and whose cell the map leaves free, nearest first.

    The anchor pair is the two islands' nearest approach, which is where the
    foreign copper that cut them apart stands closest: a link between the
    anchors themselves can only be laid through obstacle-exempt cells. From
    these rows the search starts and ends on cells a track may occupy, so
    the copper it lays keeps its clearance or no route is found. The island
    is the first one met walking from the end away from the other end (the
    anchor sits on its edge, where the model may read no fill). [] when the
    end is on the net's own pad, via or track, or no such cell exists: that
    side then keeps its anchor row."""
    from plane_fill_model import get_fill_models
    x, y = end
    models = get_fill_models(pcb_data, net_id).get(layer, [])
    if not models or _on_own_copper(pcb_data, net_id, x, y, layer):
        return []
    dx, dy = x - other[0], y - other[1]
    d = math.hypot(dx, dy)
    ux, uy = (dx / d, dy / d) if d > 1e-6 else (0.0, 0.0)
    island = None
    t = 0.0
    while island is None and t <= config.track_width + config.grid_step:
        px, py = x + ux * t, y + uy * t
        for m in models:
            c = m.query_component(px, py) or 0
            if c > 0:
                island = (m, c)
                break
        t += config.grid_step / 4.0
    if island is None:
        return []
    model, comp = island
    coord = GridCoord(config.grid_step)
    r = int(math.ceil(reach / config.grid_step))
    cx, cy = coord.to_grid(x, y)
    rows = []
    for gx in range(cx - r, cx + r + 1):
        for gy in range(cy - r, cy + r + 1):
            px, py = coord.to_float(gx, gy)
            dist = math.hypot(px - x, py - y)
            if dist > reach or obstacles.is_blocked(gx, gy, layer_index):
                continue
            if (model.query_component(px, py) or 0) != comp:
                continue
            rows.append((dist, gx, gy, px, py))
    rows.sort()
    return [(gx, gy, layer_index, px, py) for _d, gx, gy, px, py in rows]


def route_oracle_links(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                       obstacles: GridObstacleMap, links) -> Optional[dict]:
    """Route the plane-finalize oracle's EXACT remaining links (#572, fix
    direction 2). `links` are remaining_links-shaped endpoint pairs
    ((ax, ay, layer, kind), (bx, by, layer, kind)) whose coordinates are
    KiCad's own exact-fill nearest-approach anchors: (ax,ay) sits on cluster
    A's copper (pad/track) or fill ('zone'), likewise (bx,by), so copper
    welded to those floats joins the true clusters. Endpoint derivation is
    deliberately NOT used: the fill-model zone credit merges the two
    clusters into one component, which made every net-level retry of an
    oracle-punted link vacuously "succeed" with zero copper (measured on
    ghoul GND). Each link routes point-to-point via sources/targets
    overrides; a failure is returned VERBATIM (its blocked_cells_* feed the
    caller's frontier analysis, so the standard rip ladder aims at the real
    wall and retries re-enter here) -- which is why this lives in the main
    loop rather than the oracle's own (authority-less) link router.

    Returns a merged result dict over all links, or a failed result on the
    first link that cannot route. A 0-copper "success" is refused as failed:
    on an exact-fill-OPEN link it is the #572 false-weld fingerprint."""
    coord = GridCoord(config.grid_step)
    layer_idx = {name: i for i, name in enumerate(config.layers)}
    merged = None
    for link in links:
        (ax, ay, al, _ak), (bx, by, bl, _bk) = link
        las = oracle_link_end_layers(pcb_data, net_id, ax, ay, al,
                                     config.layers)
        lbs = oracle_link_end_layers(pcb_data, net_id, bx, by, bl,
                                     config.layers)
        if not las or not lbs:
            print(f"    forced link endpoint layer not in the routing stack "
                  f"({al} / {bl}) -- link unroutable here")
            uncommit_dropped_result(pcb_data, merged)
            return {'failed': True, 'iterations': 0,
                    'failed_link': ((ax, ay), (bx, by))}
        # An end on one named layer may sit on its island's edge: start the
        # track inside the fill, on a cell the map leaves free.
        if len(las) == 1:
            ax, ay = step_link_end_into_fill(pcb_data, net_id, (ax, ay),
                                             (bx, by), las[0],
                                             layer_idx[las[0]], config,
                                             obstacles)
        if len(lbs) == 1:
            bx, by = step_link_end_into_fill(pcb_data, net_id, (bx, by),
                                             link[0][:2], lbs[0],
                                             layer_idx[lbs[0]], config,
                                             obstacles)
        for (ox, oy), (nx, ny) in ((link[0][:2], (ax, ay)),
                                   (link[1][:2], (bx, by))):
            if (ox, oy) != (nx, ny):
                print(f"    forced link end ({ox:.3f},{oy:.3f}) is on its "
                      f"fill's edge -- starts at ({nx:.3f},{ny:.3f}), "
                      f"{math.hypot(nx - ox, ny - oy):.3f} mm into the island")
        gax, gay = coord.to_grid(ax, ay)
        gbx, gby = coord.to_grid(bx, by)
        print(f"    forced oracle link: ({ax:.3f},{ay:.3f})"
              f"[{'/'.join(las)}] <-> ({bx:.3f},{by:.3f})[{'/'.join(lbs)}]")
        rows_a = [(gax, gay, layer_idx[l], ax, ay) for l in las]
        rows_b = [(gbx, gby, layer_idx[l], bx, by) for l in lbs]
        result = route_net_with_obstacles(
            pcb_data, net_id, config, obstacles,
            sources_override=rows_a, targets_override=rows_b)
        # The anchors' cells are obstacle-exempt, so the copper between them
        # can land inside the clearance of foreign copper beside the gap --
        # copper that may postdate the fill the oracle read. A graze the
        # terminal neck cannot clear relaunches the link from free cells of
        # each end's own island (SHIFT); with no clear route from there the
        # link is DECLINED -- failed, as a link that cannot route is.
        graze = _forced_link_graze(result, (ax, ay), (bx, by), pcb_data,
                                   net_id, config, coord)
        if graze:
            short_by, gseg = graze
            print(f"    forced link copper on {gseg.layer} lands "
                  f"{short_by * 1000:.1f}um inside a foreign object's "
                  f"clearance -- relaunching from free cells of each end's "
                  f"own island")
            uncommit_dropped_result(pcb_data, result)
            isl_a = (island_launch_rows(pcb_data, net_id, (ax, ay), (bx, by),
                                        las[0], layer_idx[las[0]], config,
                                        obstacles) if len(las) == 1 else [])
            isl_b = (island_launch_rows(pcb_data, net_id, (bx, by), (ax, ay),
                                        lbs[0], layer_idx[lbs[0]], config,
                                        obstacles) if len(lbs) == 1 else [])
            print(f"    island launch cells within {ISLAND_LAUNCH_REACH} mm: "
                  f"{len(isl_a)} / {len(isl_b)}")
            if isl_a or isl_b:
                result = route_net_with_obstacles(
                    pcb_data, net_id, config, obstacles,
                    sources_override=isl_a or rows_a,
                    targets_override=isl_b or rows_b)
                graze = _forced_link_graze(result, (ax, ay), (bx, by),
                                           pcb_data, net_id, config, coord)
                if graze:
                    print(f"    relaunched copper on {graze[1].layer} is "
                          f"{graze[0] * 1000:.1f}um inside a foreign "
                          f"object's clearance too")
                    uncommit_dropped_result(pcb_data, result)
            else:
                result = None
            if result and not result.get('failed') and not graze:
                print(f"    forced link relaunched clear: "
                      f"{len(result.get('new_segments') or [])} "
                      f"segment(s), {len(result.get('new_vias') or [])} "
                      f"via(s)")
            else:
                print(f"    forced link DECLINED: no route between the two "
                      f"islands keeps its clearance (the anchors' copper was "
                      f"{short_by * 1000:.1f}um inside) -- the link stays "
                      f"open")
                # A relaunch that found no route keeps its search frontier
                # for the rip ladder; a grazing one is refused outright.
                if not result or graze:
                    result = {'failed': True,
                              'iterations': (result or {}).get('iterations', 0),
                              'blocked_cells_forward': [],
                              'blocked_cells_backward': []}
        if not result or result.get('failed'):
            if merged and merged.get('new_segments'):
                print(f"    ({len(merged['new_segments'])} segment(s) from "
                      f"earlier forced link(s) discarded with this failure; "
                      f"a retry re-routes every link)")
            # ...and so is their #189 unblock copper, already in pcb_data.
            uncommit_dropped_result(pcb_data, merged)
            result = result if result else {'failed': True, 'iterations': 0}
            # The link this failure is about: the #103 blocker hint anchors
            # there, not on the net's derived endpoints (#1324).
            result['failed_link'] = ((ax, ay), (bx, by))
            return result
        if not (result.get('new_segments') or result.get('new_vias')):
            print(f"    forced link claimed success with ZERO copper -- "
                  f"refused (#572 false-weld fingerprint)")
            uncommit_dropped_result(pcb_data, merged)
            result['failed'] = True
            result['failed_link'] = ((ax, ay), (bx, by))
            return result
        if merged is None:
            merged = result
        else:
            merged['new_segments'].extend(result.get('new_segments') or [])
            merged['new_vias'].extend(result.get('new_vias') or [])
            merged['iterations'] = (merged.get('iterations', 0)
                                    + result.get('iterations', 0))
            if result.get('path'):
                merged['path'] = (merged.get('path') or []) + result['path']
    return merged


def _per_net_via_config(config: GridRouteConfig, pcb_data, net_id: int) -> GridRouteConfig:
    """#530 decision 4: the config this net is searched and emitted with --
    its own via geometry (config.net_via_sizes) and the obstacle map's
    via-legality rung for that geometry (obstacle_cache.rung_for_net). The
    run config is returned untouched for a net at the run's via."""
    sizes = getattr(config, 'net_via_sizes', None)
    if not sizes or net_id not in sizes:
        return config
    try:
        from obstacle_cache import rung_for_net
        d, h = sizes[net_id]
        return replace(config, via_size=float(d), via_drill=float(h),
                       via_rung=rung_for_net(config, pcb_data, net_id),
                       run_via=(getattr(config, 'run_via', None)
                                or (config.via_size, config.via_drill)))
    except Exception:                                          # noqa: BLE001
        return config


def route_net_with_obstacles(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                              obstacles: GridObstacleMap, *args, **kwargs) -> Optional[dict]:
    """Route a single net on `obstacles`; see `_route_net_with_obstacles_impl`.

    Net-filtered keep-outs binding this net are stamped for the
    duration of the route and removed afterwards (`net_keepouts.stamp`), and
    the layers a track ban forbids it are forbidden layers of the route
    (`net_keepouts.config_for_nets`, #1527)."""
    from net_keepouts import stamp as _nk_stamp, config_for_nets
    with _nk_stamp(obstacles, pcb_data, (net_id,), config):
        cfg = config_for_nets(pcb_data, (net_id,), config)
        # #2020: a pour of this net no copper touches gets one tap first --
        # on a whole-board route only: a scoped one (a rescue's window or
        # gap, `bounds` / the endpoint overrides) sees part of the copper,
        # and would read a pour the rest of the board touches as untouched
        _scope = dict(zip(('bounds', 'sources_override', 'targets_override'), args))
        _scope.update(kwargs)
        _whole = all(_scope.get(k) is None for k in
                     ('bounds', 'sources_override', 'targets_override'))
        with _bare_pour_taps(pcb_data, net_id, cfg, obstacles,
                             enabled=_whole) as taps:
            if taps and _net_connected(pcb_data, net_id):
                # the taps joined both sides through the pour: they are the
                # route (the endpoint deriver groups by copper alone, and
                # would weld a sliver inside the fill)
                res = {'new_segments': [], 'new_vias': [], 'iterations': 0,
                       'path_length': 0, 'path': []}
            else:
                res = _route_net_with_obstacles_impl(
                    pcb_data, net_id, cfg, obstacles, *args, **kwargs)
        return _with_tap_copper(res, taps)


def _price_vias_off_ends(obstacles, prices, ends, r):
    """THE PRICE OF A VIA OVER GROUND THAT IS ONLY PRICED (`prices`, rows (x, y, price), all the stub proximity on the map)
    taken off within `r` cells of one of `ends`. Left on the map (set_endpoint_exempt), each look at a priced cell asks
    one end after the other whether it is near, and the rest of a pour has an end on every bit of its fill: with 48,000 of
    them a step of the search cost forty times what it does."""
    near = np.arange(-r, r + 1)
    near = np.argwhere(near[:, None] ** 2 + near ** 2 <= r * r)
    at = np.array(sorted(set(ends)), dtype=np.int64)
    x0, y0 = at.min(axis=0) - r
    w, h = at.max(axis=0) + r + 1 - (x0, y0)
    free = np.zeros((w, h), dtype=bool)
    for i, j in near.tolist():
        free[at[:, 0] - r - x0 + i, at[:, 1] - r - y0 + j] = True
    x, y = prices[:, 0] - x0, prices[:, 1] - y0
    inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    keep = ~inside
    keep[inside] = ~free[x[inside], y[inside]]
    obstacles.clear_stub_proximity()
    obstacles.set_stub_proximity_batch(prices[keep])
    obstacles.clear_endpoint_exempt()


def _route_net_with_obstacles_impl(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                              obstacles: GridObstacleMap,
                              bounds: Optional[Tuple[int, int, int, int]] = None,
                              sources_override: Optional[List[Tuple]] = None,
                              targets_override: Optional[List[Tuple]] = None,
                              via_prices=None) -> Optional[dict]:
    """Route a single net using pre-built obstacles (for incremental routing).

    Args:
        pcb_data: PCB data
        net_id: Net ID to route
        config: Routing configuration
        obstacles: Pre-built obstacle map
        bounds: Optional (gmin_x, gmin_y, gmax_x, gmax_y) grid-cell window the route
                must stay inside (the scoped net_rescue window, #396). When set,
                endpoints outside it are dropped (a long trunk segment pulled into a
                small window contributes a free end OUTSIDE the window bounds, and
                routing to it drags the A* through the un-modelled exterior), and the
                source/target overrides below are never stamped outside it -- so the
                window fence stays SOLID instead of being punched at the exempt cell.
        sources_override/targets_override: When BOTH are given, use them as the
                route's two sides instead of deriving them (get_net_endpoints
                row shape). The scoped rescue passes an anchor split here: the
                window crop severs copper, and the standard largest-two-groups
                derivation then aims at two fragments of the same trunk while
                the rescued island is dropped entirely.
        via_prices: what a via pays over ground that is only priced, as
                net_rescue._price_lifted has put it on the map.
    """
    # #530 decision 4: this net's own via geometry + legality rung.
    config = _per_net_via_config(config, pcb_data, net_id)
    # Find endpoints (segments or pads)
    if sources_override is not None and targets_override is not None:
        sources, targets, error = list(sources_override), list(targets_override), None
    else:
        sources, targets, error = get_net_endpoints(pcb_data, net_id, config)
    if error:
        print(f"  {error}")
        return None

    if not sources or not targets:
        print(f"  No valid source/target endpoints found")
        return None

    # #479 (kbic65): a PAD endpoint whose own grid cell is hard-blocked -- a
    # neighboring footprint's stabilizer-NPTH keep-out reaching over the pad
    # centre -- can never take the first step, though free routable cells
    # exist ON the pad's own copper outside the keep-out (the human route
    # lands there). Seed those free on-pad cells as extra endpoint cells: the
    # route terminates on pad copper (a real connection, credited by
    # endpoint-in-pad / mid-span / KiCad alike) without laying copper through
    # the keep-out band. No-op when the endpoint cell is free.
    sources = _augment_blocked_pad_terminals(sources, pcb_data, net_id,
                                             config, obstacles)
    targets = _augment_blocked_pad_terminals(targets, pcb_data, net_id,
                                             config, obstacles)

    # Clamp endpoints to the scoped window: nothing outside the fence may be a
    # source/target, so the A* is never pulled past the fence into un-modelled space.
    if bounds is not None:
        bgx0, bgy0, bgx1, bgy1 = bounds
        sources = [s for s in sources if bgx0 <= s[0] <= bgx1 and bgy0 <= s[1] <= bgy1]
        targets = [t for t in targets if bgx0 <= t[0] <= bgx1 and bgy0 <= t[1] <= bgy1]
        if not sources or not targets:
            return None

    coord = GridCoord(config.grid_step)

    # #544: 2-pad fill anchors -- offer the far side's proven fill regions as
    # extra near-side terminal rows so a pour-covered partner doesn't force a
    # full-span route (the deriver above is fill-blind). Added BEFORE the
    # exemption/allowed/source-target marking so anchors flow through every
    # downstream consumer as ordinary endpoint rows; the start/end-original
    # lookup then welds to the anchor's own fill float (sub-cell bridge).
    # Scoped rescue keeps its exact override split untouched.
    if sources_override is None:
        _pl_src, _pl_tgt = _pour_launch_pair_anchors(
            pcb_data, net_id, sources, targets, config.layers, coord,
            config, bounds)
        if _pl_src or _pl_tgt:
            print(f"  POUR-LAUNCH pair anchors: +{len(_pl_src)} source, "
                  f"+{len(_pl_tgt)} target fill cells")
            sources = sources + _pl_src
            targets = targets + _pl_tgt

    # #1546: a stub tip's blocked grid snap launches from a free corner.
    sources = _clear_launch_rows(sources, obstacles, coord, pcb_data, net_id,
                                 config, bounds)
    targets = _clear_launch_rows(targets, obstacles, coord, pcb_data, net_id,
                                 config, bounds)

    # Endpoint stub-proximity exemption (soft-knobs C5): a target that sits
    # beside ANOTHER net's stub paid full stub cost on the final approach
    # cells; exempt a one-track disk around each endpoint, mirroring the
    # diff-pair caller. Cleared per net in prepare/restore_obstacles_inplace.
    _exempt_r = coord.to_grid_dist(config.track_width + config.clearance)
    _ends = [(s0[0], s0[1]) for s0 in sources] + [(t0[0], t0[1]) for t0 in targets]
    if via_prices is None:
        obstacles.set_endpoint_exempt(_ends, _exempt_r)
    else:
        _price_vias_off_ends(obstacles, via_prices, _ends, _exempt_r)
    layer_names = config.layers

    sources_grid = [(s[0], s[1], s[2]) for s in sources]
    targets_grid = [(t[0], t[1], t[2]) for t in targets]

    # Get stub free ends for proximity zone checking (where routing actually starts/ends)
    free_end_sources, free_end_targets, _ = get_net_endpoints(pcb_data, net_id, config, use_stub_free_ends=True)
    if free_end_sources:
        prox_check_sources = [(s[0], s[1], s[2]) for s in free_end_sources]
    else:
        prox_check_sources = sources_grid
    if free_end_targets:
        prox_check_targets = [(t[0], t[1], t[2]) for t in free_end_targets]
    else:
        prox_check_targets = targets_grid

    # Add source and target positions as allowed cells to override BGA zone blocking
    # This only affects BGA zone blocking, not regular obstacle blocking (tracks, stubs, pads)
    # When a window `bounds` is given, never exempt a cell in/beyond the fence: the
    # allowed/source-target overrides are the only thing that can breach the fence, so
    # keeping them strictly inside the window keeps the fence solid (#396).
    def _exempt_ok(gx, gy):
        return bounds is None or (bounds[0] <= gx <= bounds[2] and bounds[1] <= gy <= bounds[3])
    allow_radius = 10
    # The exemption block is a rectangle and `bounds` is a rectangle, so CLIP the
    # ranges once per terminal instead of testing every cell. Same cells in the
    # same order -- the predicate was a pure bounds test, so intersecting the
    # ranges admits exactly the set it admitted -- but it removes one Python call
    # per cell. Measured on rp2350: 510,339,830 _exempt_ok calls, 48.6 s, against
    # 723 s for the whole route; the 21x21 block per terminal is what makes it
    # the largest per-cell cost left after the underpad work (#786).
    for gx, gy, _ in sources_grid + targets_grid:
        if bounds is None:
            lo_x, hi_x = gx - allow_radius, gx + allow_radius
            lo_y, hi_y = gy - allow_radius, gy + allow_radius
        else:
            lo_x = gx - allow_radius
            if lo_x < bounds[0]:
                lo_x = bounds[0]
            hi_x = gx + allow_radius
            if hi_x > bounds[2]:
                hi_x = bounds[2]
            lo_y = gy - allow_radius
            if lo_y < bounds[1]:
                lo_y = bounds[1]
            hi_y = gy + allow_radius
            if hi_y > bounds[3]:
                hi_y = bounds[3]
        # #800: ONE crossing for the whole clipped block. The ranges above are
        # already the exact cell set the per-cell loop admitted, and
        # add_allowed_rect is inclusive of both bounds and no-ops on an
        # inverted range -- so a terminal clipped wholly outside `bounds`
        # still adds nothing. 509,109,266 crossings per route on rp2350 became
        # one per terminal.
        obstacles.add_allowed_rect(lo_x, lo_y, hi_x, hi_y)

    # Mark exact source/target cells so routing can start/end there even if blocked by
    # adjacent track expansion (but NOT blocked by BGA zones - use allowed_cells for that)
    # NOTE: Must pass layer to only allow override on the specific layer of the endpoint
    for gx, gy, layer in sources_grid + targets_grid:
        if _exempt_ok(gx, gy):
            obstacles.add_source_target_cell(gx, gy, layer)

    # Calculate vertical attraction parameters
    attraction_radius_grid = coord.to_grid_dist(config.vertical_attraction_radius) if config.vertical_attraction_radius > 0 else 0
    attraction_bonus = config.cell_cost(config.vertical_attraction_cost) if config.vertical_attraction_cost > 0 else 0

    # Check which proximity zones the stub free ends are in for precise heuristic estimate
    src_in_stub = any(obstacles.get_stub_proximity_cost(gx, gy) > 0 for gx, gy, _ in prox_check_sources)
    src_in_bga = any(obstacles.is_in_bga_proximity(gx, gy) for gx, gy, _ in prox_check_sources)
    tgt_in_stub = any(obstacles.get_stub_proximity_cost(gx, gy) > 0 for gx, gy, _ in prox_check_targets)
    tgt_in_bga = any(obstacles.is_in_bga_proximity(gx, gy) for gx, gy, _ in prox_check_targets)
    prox_h_cost = config.get_proximity_heuristic_for_zones(src_in_stub, src_in_bga, tgt_in_stub, tgt_in_bga)
    if config.verbose:
        zones = []
        if src_in_stub: zones.append("src:stub")
        if src_in_bga: zones.append("src:bga")
        if tgt_in_stub: zones.append("tgt:stub")
        if tgt_in_bga: zones.append("tgt:bga")
        print(f"  proximity_heuristic_cost={prox_h_cost} zones=[{', '.join(zones) if zones else 'none'}]")

    router = GridRouter(via_cost=config.via_cost_units(), h_weight=config.heuristic_weight,
                        turn_cost=config.turn_cost, via_proximity_cost=config.via_proximity_cost_int(),
                        vertical_attraction_radius=attraction_radius_grid,
                        vertical_attraction_bonus=attraction_bonus,
                        layer_costs=config.get_layer_costs(),
                        proximity_heuristic_cost=prox_h_cost,
                        layer_direction_preferences=config.get_layer_direction_preferences(),
                        direction_preference_cost=config.direction_preference_cost)

    # Per-layer fractional track margins (#156): the net's extra half-width --
    # power override OR impedance layer width -- over what the obstacle stamps
    # reserved, exact (no ceil, no +1; the swept capsule covers diagonals).
    track_margin = config.track_margins_for_net(net_id)

    # Determine direction order (always deterministic)
    start_backwards = config.direction_order in ("backwards", "backward")

    # Set up forward/backward based on direction preference
    if start_backwards:
        forward_sources, forward_targets = targets_grid, sources_grid
        direction_labels = ("backward", "forward")
    else:
        forward_sources, forward_targets = sources_grid, targets_grid
        direction_labels = ("forward", "backward")

    # Use probe routing helper
    if config.verbose:
        print(f"    GridRouter sources: {forward_sources[:3]}{'...' if len(forward_sources) > 3 else ''}")
        print(f"    GridRouter targets: {forward_targets[:3]}{'...' if len(forward_targets) > 3 else ''}")
    (path, total_iterations, forward_blocked, backward_blocked, reversed_path,
     fwd_iters, bwd_iters, necked_down, uniform_width, unblock_vias,
     unblock_segments) = _route_with_via_unblock(
        router, obstacles, config, forward_sources, forward_targets, track_margin,
        pcb_data, net_id, print_prefix="", direction_labels=direction_labels
    )

    # Adjust reversed_path based on start direction
    if start_backwards and path is not None:
        reversed_path = not reversed_path

    if path is None:
        _diag(f"No route found after {total_iterations} iterations (both directions)")
        _failed = {
            'failed': True,
            'iterations': total_iterations,
            'blocked_cells_forward': forward_blocked,
            'blocked_cells_backward': backward_blocked,
            'iterations_forward': fwd_iters,
            'iterations_backward': bwd_iters,
        }
        # #1452: --escalation off refused a neck this net needed (this run);
        # the failure hint names the pad-entry allowance, not a smaller track.
        _refused = _PAD_ENTRY_REFUSALS.get(net_id)
        if _refused:
            _failed['pad_entry_refused'] = _refused
        return _failed

    _diag(f"Route found in {total_iterations} iterations, path length: {len(path)}")

    # Collect and print stats if enabled
    if config.collect_stats:
        # Re-run with stats collection on the same direction that succeeded
        # Use the actual source/target that worked
        if reversed_path:
            stats_sources, stats_targets = forward_targets, forward_sources
        else:
            stats_sources, stats_targets = forward_sources, forward_targets
        _stats_base, _stats_kw = _dynamic_iterations(config)
        _, _, stats = router.route_multi(
            obstacles, stats_sources, stats_targets, _stats_base, track_margin=track_margin,
            collinear_vias=env_knobs.COLLINEAR_VIAS, **_stats_kw)
        print_route_stats(stats)

    if reversed_path:
        sources, targets = targets, sources

    path_start = path[0]
    path_end = path[-1]

    # Several rows can share the cell the path starts or ends on (a stub tip
    # and the end of the segment before it, both snapping to one grid cell):
    # weld to the row ON the cell's grid point when there is one
    # (`_terminal_row`, #1556).
    start_original = _terminal_row(sources, path_start, layer_names, coord)
    end_original = _terminal_row(targets, path_end, layer_names, coord)

    # Get through-hole pad positions for this net (layer transitions without via)
    through_hole_positions = get_same_net_through_hole_positions(pcb_data, net_id, config)
    # ...and the net's blind/micro vias, which carry a layer change only
    # between layers they span.
    partial_spans = same_net_partial_via_spans(pcb_data, net_id, config)

    # Simplify path by removing collinear intermediate points
    path = simplify_path(path)

    new_segments = []
    new_vias = []

    # An off-grid terminal ON its leg, short of the grid end: end the leg
    # there rather than overshoot and stub back (see _merge_terminal_to_exact).
    pts = [coord.to_float(p[0], p[1]) for p in path]

    def _on_leg(orig, ti, ni):
        if not orig or len(path) < 2 or path[ti][2] != path[ni][2] \
                or layer_names[path[ti][2]] != orig[2]:
            return False
        if _exact_end_on_terminal_leg(pts[ni], pts[ti], (orig[0], orig[1])):
            pts[ti] = (orig[0], orig[1])
            return True
        return False
    merge_start = _on_leg(start_original, 0, 1)
    merge_end = _on_leg(end_original, len(path) - 1, len(path) - 2)

    start_bridge = None
    if start_original and not merge_start:
        first_grid_x, first_grid_y = coord.to_float(path_start[0], path_start[1])
        orig_x, orig_y, orig_layer = start_original
        if abs(orig_x - first_grid_x) > 0.001 or abs(orig_y - first_grid_y) > 0.001:
            seg = Segment(
                start_x=orig_x, start_y=orig_y,
                end_x=first_grid_x, end_y=first_grid_y,
                width=config.get_net_track_width(net_id, orig_layer),
                layer=orig_layer,
                net_id=net_id
            )
            # judged again once the path's own vias exist (the keep-out
            # drop below counts a via this path drills at its start)
            start_bridge = seg
            new_segments.append(seg)

    for i in range(len(path) - 1):
        gx1, gy1, layer1 = path[i]
        gx2, gy2, layer2 = path[i + 1]

        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]

        if layer1 != layer2:
            # Check if layer change is at an existing through-hole pad
            # If so, skip creating a via - the pad provides the layer transition
            if ((gx1, gy1) not in through_hole_positions
                    and not {layer_names[layer1], layer_names[layer2]}
                    <= partial_spans.get((gx1, gy1), frozenset())):
                _vx, _vy = _emit_via_site(pcb_data, gx1, gy1, x1, y1, net_id)
                _vsz, _vdr = _emit_via_size(pcb_data, gx1, gy1, config,
                                            net_id=net_id, x=_vx, y=_vy)
                via = Via(
                    x=_vx, y=_vy,
                    size=_vsz,
                    drill=_vdr,
                    layers=via_layer_pair(config),  # #1842: the step's span
                    via_type=via_kind(config),
                    net_id=net_id
                )
                new_vias.append(via)
        else:
            if (x1, y1) != (x2, y2):
                layer_name = layer_names[layer1]
                seg = Segment(
                    start_x=x1, start_y=y1,
                    end_x=x2, end_y=y2,
                    width=config.get_net_track_width(net_id, layer_name),
                    layer=layer_name,
                    net_id=net_id
                )
                new_segments.append(seg)

    # #1777: a terminal bridge reaching into a keep-out that forbids it,
    # from a grid end already on the terminal's own copper, adds nothing.
    _gate = _keepout_gate(pcb_data)
    if start_bridge is not None and _bridge_adds_nothing_in_keepout(
            pcb_data, net_id, config, start_bridge.layer,
            (start_bridge.end_x, start_bridge.end_y),
            (start_bridge.start_x, start_bridge.start_y),
            path_vias=new_vias, gate=_gate):
        new_segments = [sg for sg in new_segments if sg is not start_bridge]

    if end_original and not merge_end:
        last_grid_x, last_grid_y = coord.to_float(path_end[0], path_end[1])
        orig_x, orig_y, orig_layer = end_original
        if (abs(orig_x - last_grid_x) > 0.001 or abs(orig_y - last_grid_y) > 0.001) \
                and not _bridge_adds_nothing_in_keepout(
                    pcb_data, net_id, config, orig_layer,
                    (last_grid_x, last_grid_y), (orig_x, orig_y),
                    path_vias=new_vias, gate=_gate):
            seg = Segment(
                start_x=last_grid_x, start_y=last_grid_y,
                end_x=orig_x, end_y=orig_y,
                width=config.get_net_track_width(net_id, orig_layer),
                layer=orig_layer,
                net_id=net_id
            )
            new_segments.append(seg)

    # Both endpoints are pads: a neck-down necks the start side too.
    new_segments = _assign_wide_route_widths(
        new_segments, config, net_id, obstacles, coord, layer_names,
        track_margin, necked_down, uniform_width, neck_start=True, pcb_data=pcb_data)

    # Neck any terminal-connection segment that grazes a foreign pad (#157): the
    # endpoint stub is laid geometrically with the endpoint region obstacle-exempt,
    # so a full-width terminal can sit sub-clearance to a neighbouring foreign pad.
    # The returned `hard` list is the terminal-bridge SHORT gate (ux pf8/pf9):
    # terminal copper whose centreline overlaps a foreign track/via even at the
    # fab floor is a shipped short no neck can fix -- fail the route instead,
    # so callers (rescue rungs, reroutes, rip ladders) fall to their next
    # option. Clearance-only grazes stay in the neck regime.
    term_pts = [coord.to_float(path[0][0], path[0][1]), coord.to_float(path[-1][0], path[-1][1])]
    if start_original:
        term_pts.append((start_original[0], start_original[1]))
    if end_original:
        term_pts.append((end_original[0], end_original[1]))
    _necked157, _hard157 = _neck_terminal_grazes(new_segments, term_pts,
                                                 pcb_data, net_id, config)
    _hard157 = [h for h in (_far_bridge(new_segments, path, end, coord, exact, pcb_data, net_id, config)
                            for end, exact in ((0, start_original), (-1, end_original))) if h] + _hard157
    # #589: a plan probe's result is a hint, never shipped copper -- its
    # terminals legitimately overlap future nets' stubs (the probe map
    # excluded them), so the short gate must not veto the prediction.
    # Keep-outs are the board's own and stand for a probe too (#1777).
    _hard157 = _hard157 if not config.plan_probe else []
    _ko157 = None if _hard157 else _route_keepout_refusal(
        pcb_data, list(new_segments) + list(unblock_segments),
        list(new_vias) + list(unblock_vias))
    if _hard157 or _ko157:
        _why, _ships = (_hard_terminal_why(_hard157[0]) if _hard157
                        else _ko157)
        print(f"  {YELLOW}{_why} -- rejecting the route rather than shipping "
              f"{_ships}{RESET}")
        # The rejected route's #189 unblock copper goes with it: it is already
        # in pcb_data (#803) and no result will carry it, so the net's next
        # route landed on it as the pad's own via, which the file never gets
        # (found reviewing #1273).
        _uncommit_unblock_copper(pcb_data, unblock_vias, unblock_segments)
        return {
            'failed': True,
            'iterations': total_iterations,
            'blocked_cells_forward': [],
            'blocked_cells_backward': [],
            'iterations_forward': fwd_iters,
            'iterations_backward': bwd_iters,
        }

    # Fab-floor via dropped inside a boxed source/target pad to unblock this route
    # (issue #189); connects the inner-layer path end to the pad by copper overlap.
    new_vias = list(new_vias) + unblock_vias
    # #535 off-pad escape rung: the pad->via stub ships with its via.
    new_segments = list(new_segments) + unblock_segments

    return {
        'new_segments': new_segments,
        'new_vias': new_vias,
        'iterations': total_iterations,
        'path_length': len(path),
        'path': path,
    }


# ---------------------------------------------------------------------------
# Guide corridor (waypoint) routing (issue #7)
# ---------------------------------------------------------------------------

def build_corridor_waypoints(pcb_data: PCBData, config: GridRouteConfig) -> List[Tuple[int, int]]:
    """Convert user-drawn guide polylines into ordered grid waypoint cells.

    By default the waypoints are just the endpoints of each drawn line segment
    (the polyline vertices); A* routes near-straight between them, hugging the
    drawn line. If guide_corridor_spacing > 0, long segments are subdivided so
    no two consecutive waypoints are farther apart than that spacing (useful to
    follow a curve more tightly). Returns [] when no guide paths are present.
    """
    if not getattr(config, 'guide_corridor_enabled', False) or not pcb_data.guide_paths:
        return []

    coord = GridCoord(config.grid_step)
    spacing_mm = getattr(config, 'guide_corridor_spacing', 0.0) or 0.0
    spacing = coord.to_grid_dist(spacing_mm) if spacing_mm > 0 else 0

    cells: List[Tuple[int, int]] = []
    for gp in pcb_data.guide_paths:
        pts = list(gp.points)
        if gp.is_closed and len(pts) >= 2:
            pts.append(pts[0])
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            g1 = coord.to_grid(x1, y1)
            g2 = coord.to_grid(x2, y2)
            cells.append(g1)
            # Optionally subdivide a long segment into intermediate waypoints.
            if spacing > 0:
                seg_len = max(abs(g2[0] - g1[0]), abs(g2[1] - g1[1]))
                n = seg_len // spacing
                for k in range(1, int(n) + 1):
                    t = (k * spacing) / seg_len if seg_len else 0
                    if t >= 1.0:
                        break
                    cells.append((round(g1[0] + t * (g2[0] - g1[0])),
                                  round(g1[1] + t * (g2[1] - g1[1]))))
        cells.append(coord.to_grid(*pts[-1]))  # final vertex of this chain

    # Drop consecutive duplicates
    out: List[Tuple[int, int]] = []
    for c in cells:
        if not out or out[-1] != c:
            out.append(c)
    return out


def _cell_margin_clear(obstacles, x, y, layer, margin):
    """True if (x, y) and every cell within `margin` (Chebyshev) is unblocked on layer."""
    if margin <= 0:
        return not obstacles.is_blocked(x, y, layer)
    for ox in range(-margin, margin + 1):
        for oy in range(-margin, margin + 1):
            if obstacles.is_blocked(x + ox, y + oy, layer):
                return False
    return True


def _nearest_free_cell(obstacles, gx, gy, num_layers, max_radius=80, margin=0):
    """BFS for the nearest (gx, gy) unblocked on at least one layer.

    When margin > 0, the cell only qualifies if every cell within `margin`
    (Chebyshev) is also unblocked on that layer, so a track centered there
    clears nearby obstacles instead of clipping them (grid quantization).
    Falls back to margin=0 if no clearer cell is found, so it never fails to
    return when something is free. Returns (gx, gy, layer) or None.
    """
    from collections import deque

    def clear_on_layer(x, y, layer):
        return _cell_margin_clear(obstacles, x, y, layer, margin)

    q = deque([(gx, gy)])
    seen = {(gx, gy)}
    fallback = None  # nearest cell free at margin=0, used if no margin-clear cell exists
    while q:
        x, y = q.popleft()
        for layer in range(num_layers):
            if not obstacles.is_blocked(x, y, layer):
                if fallback is None:
                    fallback = (x, y, layer)
                if clear_on_layer(x, y, layer):
                    return (x, y, layer)
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            nx, ny = x + dx, y + dy
            if (nx, ny) not in seen and abs(nx - gx) + abs(ny - gy) <= max_radius:
                seen.add((nx, ny))
                q.append((nx, ny))
    return fallback


def _route_leg(router, obstacles, config, sources, targets, track_margin, pcb_data, net_id):
    """Route one leg (sources -> targets). Returns (path, iterations).

    The path is normalized to run from a source to a target (the bidirectional
    probe may return it reversed), so legs chain correctly end-to-start.
    """
    path, iters, _fb, _bb, reversed_path, _fi, _bi = _probe_route_with_frontier(
        router, obstacles, sources, targets, config,
        print_prefix="      ", track_margin=track_margin,
        pcb_data=pcb_data, current_net_id=net_id)
    if path is not None and reversed_path:
        path = path[::-1]
    return path, iters


def _point_segment_dist2(px, py, ax, ay, bx, by):
    """Squared distance from point (px,py) to segment (ax,ay)-(bx,by)."""
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return (px - ax) ** 2 + (py - ay) ** 2
    t = ((px - ax) * dx + (py - ay) * dy) / float(dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    cx, cy = ax + t * dx, ay + t * dy
    return (px - cx) ** 2 + (py - cy) ** 2


def assign_waypoints_to_mst_edges(waypoints, pad_grid, mst_edges):
    """Bucket corridor waypoints onto the MST edge each is nearest to (issue #7).

    Each MST segment then follows the contiguous run of waypoints "in its middle";
    a waypoint lands in exactly one bucket, so once a segment uses it the others
    need not care. Corridor order is preserved within each bucket.

    Args:
        waypoints: ordered list of (gx, gy) grid waypoints.
        pad_grid: list of (gx, gy) grid positions indexed by pad index.
        mst_edges: list of (idx_a, idx_b, dist) MST edges.

    Returns:
        dict mapping frozenset({idx_a, idx_b}) -> ordered list of (gx, gy).
    """
    buckets = {frozenset((ia, ib)): [] for ia, ib, _ in mst_edges}
    if not mst_edges:
        return buckets
    for (wx, wy) in waypoints:
        best_key, best_d = None, None
        for ia, ib, _ in mst_edges:
            ax, ay = pad_grid[ia]
            bx, by = pad_grid[ib]
            d = _point_segment_dist2(wx, wy, ax, ay, bx, by)
            if best_d is None or d < best_d:
                best_d, best_key = d, frozenset((ia, ib))
        buckets[best_key].append((wx, wy))
    return buckets


# Issue #180: a SHORT power-net connection (span <= this, ~max_search_radius) that
# can't fit the full power width is routed at the widest width that DOES fit --
# full -> /2 -> /4 -> ... -> fab floor -- instead of failing. This lets a power
# ball daisy-chain to an adjacent same-net ball with a thin escape, while long
# trunks keep the full power width (current capacity).
SHORT_POWER_EDGE_MM = 10.0


# A wide net entering a pad narrower than its class cannot keep its width for
# the last stretch: a 2 mm rail meets a 0.2 mm connector pin. Under
# ``--escalation off`` only that pad-entry stretch may neck; a rail that needs
# to be narrow for longer fails and is reported instead. The bound,
# PAD_ENTRY_NECK_MM, lives in routing_defaults (imported at the top), shared
# with the tap router (route_planes._bound_tap_neck).


def _path_length_mm(path, grid_step):
    """Copper length of an A* cell path in mm (layer changes add nothing)."""
    total = 0.0
    for a, b in zip(path, path[1:]):
        total += math.hypot(a[0] - b[0], a[1] - b[1]) * grid_step
    return total


def _neck_path_ok(path, grid_step):
    """Under ``--escalation off`` a necked edge may only be a pad-entry stretch:
    its routed LENGTH must stay within PAD_ENTRY_NECK_MM, not just the span
    between its endpoints (a short span can be routed as a long detour)."""
    from fab_tiers import may_narrow
    if may_narrow():
        return True
    return _path_length_mm(path, grid_step) <= PAD_ENTRY_NECK_MM + 1e-9


def _neckdown_allowed(config, span_mm=None):
    """May a wide (power or impedance) net's failed full-width edge retry
    narrower? The config knob is the caller's choice. ``--escalation off``
    (fab_tiers.may_narrow) confines necking to a pad-entry stretch of at most
    PAD_ENTRY_NECK_MM (``span_mm`` is the edge's source->target span; None
    means unknown, i.e. a trunk) -- this ladder was the one descent site that
    never asked, and cm5-io shipped 95 of 115 mm of a 1 mm rail at 0.15 mm
    under a policy that promised exact sizes."""
    from fab_tiers import may_narrow
    if not config.power_tap_neckdown:
        return False
    if may_narrow():
        return True
    return span_mm is not None and span_mm <= PAD_ENTRY_NECK_MM + 1e-9


def _pad_entry_zone_mm(config):
    """Length of the pad-entry zone _neck_pass lays at the pad-capped width
    (config.neckdown_length). Under ``--escalation off`` the zone and the
    taper beyond it together stay within PAD_ENTRY_NECK_MM (#1452): a zone
    longer than the allowance would ship more narrow copper at a pad than the
    policy lets any edge carry."""
    from fab_tiers import may_narrow
    if may_narrow():
        return config.neckdown_length
    taper = max(0.0, config.neckdown_taper_length)
    return max(0.0, min(config.neckdown_length, PAD_ENTRY_NECK_MM - taper))


# #1452: nets an edge of which failed this run because ``--escalation off``
# refused the neck a narrow route needed (net_id -> details). The failed
# result of _route_net_with_obstacles_impl carries it so the failure hint
# names the pad-entry allowance instead of advising a smaller track. Cleared
# at the outermost batch_route entry; a pad-entry neck that lands drops it.
_PAD_ENTRY_REFUSALS = {}


def _oriented(res):
    """The path of a _route_connection_at_margin result, sources -> targets."""
    path = [tuple(c) for c in res[0]]
    if res[4]:
        path.reverse()
    return path


# #1452: landing cells tried per pad end before a pad-entry neck gives up.
_PAD_ENTRY_LANDING_TRIES = 4


def _pad_entry_neck_route(router, obstacles, config, sources, targets, track_margin,
                          narrow_margins, pcb_data, net_id, print_prefix,
                          direction_labels, waypoints, pad_sources):
    """Under ``--escalation off``: a route at the net's width everywhere but
    a narrow pad entry no longer than the pad-entry zone (#1452).

    The neck-down ladder narrows a whole edge, which ``off`` allows only on
    an edge no longer than PAD_ENTRY_NECK_MM, so a long edge to a fine-pitch
    pin -- a pin a wide track cannot pass between its neighbours to reach --
    was left open. Instead the edge is routed in two legs: at full width from
    the sources to a LANDING cell near the target (any cell within the zone
    of a target cell the wide track can reach), then at the narrow width from
    that cell into the target, kept only when that leg is no longer than the
    zone. A landing whose narrow leg is too long (the far side of a part) is
    dropped with its neighbourhood and the next one tried. With
    ``pad_sources`` (both ends are terminals, not trunk copper) the same is
    tried from the other end, for a fine-pitch pad at the source end.

    Returns (path or None, iterations). The path runs sources -> targets;
    every narrow cell lies within the zone of the pad end it enters, which
    _neck_pass lays from that end at the pad-capped width.
    """
    step = config.grid_step
    budget = _pad_entry_zone_mm(config) - step
    if budget <= 0:
        return None, 0
    radius = int(budget * 0.75 / step)
    iters = 0

    def _len(path):
        return sum(math.hypot(p[0] - q[0], p[1] - q[1])
                   for p, q in zip(path, path[1:])) * step

    def _one_end(srcs, tgts, wps):
        nonlocal iters
        landing = set()
        r2 = radius * radius
        for (tx, ty, tl) in {(t[0], t[1], t[2]) for t in tgts[:16]}:
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if dx * dx + dy * dy <= r2:
                        landing.add((tx + dx, ty + dy, tl))
        landing -= {(t[0], t[1], t[2]) for t in tgts}
        # Only cells the wide track can stand on: an unreachable target set
        # would send the wide leg's search over the whole board.
        landing = {q for q in landing
                   if not obstacles.segment_blocked(
                       q[0], q[1], q[0], q[1], q[2],
                       float(_margin_at(track_margin, q[2])))}
        excl = max(2, int(round(0.25 / step)))
        for _ in range(_PAD_ENTRY_LANDING_TRIES):
            if not landing:
                return None
            wide = _route_connection_at_margin(
                router, obstacles, config, srcs, sorted(landing), track_margin,
                pcb_data, net_id, print_prefix, direction_labels, wps)
            iters += wide[1]
            if wide[0] is None:
                return None
            w = _oriented(wide)
            c = w[-1]
            narrow = _route_connection_at_margin(
                router, obstacles, config, [c], tgts, narrow_margins,
                pcb_data, net_id, print_prefix, direction_labels, None)
            iters += narrow[1]
            if narrow[0] is not None:
                nl = _oriented(narrow)
                if nl[0] == c and _len(nl) <= budget + 1e-9:
                    return w + nl[1:]
            landing = {q for q in landing
                       if q[2] != c[2] or abs(q[0] - c[0]) > excl
                       or abs(q[1] - c[1]) > excl}
        return None

    path = _one_end(list(sources), list(targets), waypoints)
    if path is None and pad_sources:
        back = _one_end(list(targets), list(sources), waypoints)
        if back is not None:
            path = list(reversed(back))
    return path, iters


def _impedance_neckdown_allowed():
    """#156 follow-up: may an impedance-width net neck down to the NOMINAL
    track width when its full-width route fails? Completion-first default:
    ALLOW (a nominal-width segment with slightly-off impedance beats a failed
    net). Set KICAD_IMPEDANCE_NECKDOWN=0 to forbid (strict impedance: the net
    fails instead of narrowing). Env-gated experiment -- flag promotion is
    tracked on #465."""
    return env_knobs.IMPEDANCE_NECKDOWN


def _track_margin_for_width(width, layer_width, grid_step):
    """Extra FRACTIONAL grid-cell margin the A* needs for a track of `width`
    over the map's reserved `layer_width` (#156): the exact extra half-width.
    Callers add the #268 stamp-shell quantization guard on top.

    Deliberately NOT lattice-snapped, unlike the single-ended margin
    (routing_config._snap_to_lattice_reach). The snap was tried here (#505) and
    reverted on evidence: this margin feeds the PLANE width-upgrade ladders in
    plane_region_connector / kicad_oracle, where `wide_route_clear` re-checks
    the widened route against the real geometry before accepting it -- so the
    margin is a search heuristic, not the correctness gate. Snapping raised it
    by up to +3 cells on wide straps and bought nothing: sechzig's plane repair
    graded IDENTICALLY (8 kicad / 6 check_drc / 9 connection_width) while
    losing trunk copper (2.0mm straps 9 -> 4, 1.6mm 8 -> 6, absorbed into
    0.8mm). Pure cost. The single-ended path has no such re-check, which is why
    the snap belongs there and not here."""
    extra_half = (width - layer_width) / 2
    return extra_half / grid_step if extra_half > 0 else 0.0


def _margin_at(track_margin, layer_idx):
    """Per-layer value of a track margin that may be a scalar (uniform) or a
    per-layer list (#156 impedance widths)."""
    if isinstance(track_margin, (list, tuple)):
        return track_margin[layer_idx] if 0 <= layer_idx < len(track_margin) else 0.0
    return float(track_margin)


def _power_width_ladder(net_width, layer_width):
    """Widths BELOW the full power width to try, descending: net/2, net/4, ... down
    to the fab floor (layer_width). The full width is tried first by the caller."""
    floor = layer_width
    out = []
    w = net_width / 2
    while w > floor + 1e-9:
        out.append(w)
        w /= 2
    if net_width > floor + 1e-9:
        out.append(floor)
    return out


# _via_rung_retry REMOVED 2026-08-05: the mid-retry "Via rung retry" that
# re-searched a failing wide-net edge with a one-step-smaller via at floor
# width. Measured on a full set5 wave (ab_rip0805/new4 _replay.log): 459
# firings, ~2 wins (<~1% hit rate), with attempts concentrated on the slow
# tail boards (ecp5 236, sechzig 220) where each firing was an expensive
# doomed re-search. Terminal geometry escalation in batch_route (the
# post-rescue whole-net width+via ladder toward the fab floor) replaces it
# at the only point it ever paid: a net that would otherwise ship failed or
# open. The boxed-endpoint rung search below (_rung_search_pair /
# _register_rung_path_vias, #568/#189) is a DIFFERENT mechanism and stays.


def _register_rung_path_vias(pcb_data, obstacles, path, vs, dr, own_rung: int = 0,
                             *, net_id):
    """#568: register the small (dia, drill) for the path's via cells where
    the FULL size is blocked -- those transitions exist only by rung-1
    legality, so emission must ship the small rung (#339 re-validates).
    Cells legal at full size are NOT registered (they ship the configured
    via; registering small there would shrink vias needlessly).

    "Full size" is the via the net ships, judged at ITS rung (#1226): for a
    net at its own #530 via that is `own_rung`, not rung 0 -- the run's via
    is smaller, so a cell legal for it but not for the net's own via was
    left unregistered and shipped full size after only a rung-1 check.

    Registered for ``net_id`` only (see _emit_via_site)."""
    sizes = getattr(pcb_data, '_unblock_via_sizes', None)
    if sizes is None:
        sizes = pcb_data._unblock_via_sizes = {}
    for a, b in zip(path, path[1:]):
        if a[2] != b[2] and obstacles.is_via_blocked_rung(a[0], a[1], own_rung):
            sizes.setdefault((net_id, a[0], a[1]), (vs, dr))


def _rung_search_pair(config, pcb_data):
    """The (dia, drill) a via_rung=1 search would ship, or None when rust
    mode (KICAD_VIA_RUNG=2) is off or no smaller fab rung exists. Shared
    selection rule with the obstacle-cache dual stamping by construction.

    #1226: on a net's own-via clone (#530, `config.run_via` set) rung 1 is
    still the small rung of the RUN's via -- that is what the map stamped --
    so the pair is derived from the run's via, and a retry is offered only
    when it is smaller than the net's own. Deriving it from the net's via
    shipped, say, a 0.45 via that had been checked only at the 0.30 the map
    holds; and with no small slot at all (the run via is the smallest fab
    via) rung 1 is another net class's rung, not a smaller via."""
    from obstacle_cache import _small_via_pair
    run = getattr(config, 'run_via', None)
    if not run:
        return _small_via_pair(config, pcb_data)
    pair = _small_via_pair(replace(config, via_size=run[0], via_drill=run[1]),
                           pcb_data)
    if pair is None or pair[0] >= config.via_size - 1e-9:
        return None
    return pair


def _edge_span_mm(sources, targets, grid_step):
    """Min source->target span (mm): a cheap 'is this a short escape vs a trunk' proxy. Both are grid cells, so the squares
    are whole numbers; a pour offers thousands of them on either side, so they are taken as arrays, some rows at a time."""
    a, b = (np.array([c[:2] for c in cells], dtype=np.float64).reshape(-1, 2) for cells in (sources, targets))
    if not len(a) or not len(b):
        return float('inf')
    rows = max(1, 1_000_000 // len(b))
    best = min(float(((a[i:i + rows, :1] - b[:, 0]) ** 2 + (a[i:i + rows, 1:] - b[:, 1]) ** 2).min())
               for i in range(0, len(a), rows))
    return math.sqrt(best) * grid_step


def _place_shrunk_via_in_pad(pad_obj, obstacles, config, pcb_data, net_id,
                             coord, layer_names, pending_vias=None):
    """FAILURE-ONLY memo over the #189 in-pad via placement (2026-08-14
    profiling: 2,693 attempts x a windowed plane-map build each, ~95s --
    the same boxed pads re-fail across rescue rungs and rounds).

    Only None results are cached, which is monotone-safe: a geometric
    "no via fits" is pure in (pad, net, via geometry, copper epoch) -- rips
    that could un-fail it bump the epoch -- and the _via_unblock_failed set
    only ever ADDS Nones, so it cannot invalidate a cached failure.
    Successes are never cached (they carry mutable Via/Segment objects and
    the tap path's note_clearance_used side effect -- the exact two hazards
    that sank the full-result memo, reverted same day). Phase-3 in-flight
    copper and the caller's ``pending_vias`` (this net's own uncommitted
    vias, see the impl) change placement legality WITHOUT an epoch bump, so
    a failure under them is keyed on their exact content as well: it answers
    only the identical in-flight/pending state, never a later different one.
    (They used to bypass the memo; the same boxed pad then re-failed with the
    same pending via on every rescue rung, tigard 191 calls / 74 s.)"""
    # #1842: a via-span step lays copper on its span only. This via and its
    # stub start on the PAD's layer, so a pad with copper outside the span
    # (an F.Cu ball in an In1-In6 step) is not this step's to escape.
    _span = getattr(config, 'via_span', None)
    if _span:
        from check_drc import pad_copper_layers
        _on = set(pad_copper_layers(pad_obj, list(pcb_data.board_info.copper_layers)))
        if not _on <= set(_span):
            return None

    from plane_pad_tap import inflight_copper_dicts
    _iv, _isg = inflight_copper_dicts(pcb_data)
    _memo = getattr(pcb_data, '_via_place_fail_memo', None)
    if _memo is None:
        _memo = pcb_data._via_place_fail_memo = set()
    # Exact content of the copper the impl adds on top of pcb_data (empty
    # tuples when none is in flight): the impl's extra_vias/extra_segments.
    _transient = (
        tuple((v['x'], v['y'], v['size'], v['drill'], tuple(v['layers']),
               v['net_id'], v['via_type']) for v in (_iv or ())),
        tuple((s['start'], s['end'], s['width'], s['layer'], s['net_id'])
              for s in (_isg or ())),
        tuple((v.x, v.y, v.size, v.drill, tuple(v.layers), v.net_id,
               getattr(v, 'via_type', 'through')) for v in (pending_vias or ())))
    _mkey = (net_id, pad_obj.component_ref, pad_obj.pad_number,
             pad_obj.global_x, pad_obj.global_y,
             getattr(pcb_data, '_copper_epoch', 0),
             config.via_size, config.via_drill, config.clearance,
             config.board_edge_clearance, config.same_net_pad_clearance,
             tuple(layer_names), _transient)
    if _mkey in _memo:
        return None
    r = _place_shrunk_via_in_pad_impl(pad_obj, obstacles, config, pcb_data,
                                      net_id, coord, layer_names, pending_vias)
    if r is None:
        _memo.add(_mkey)
    return r


def _place_shrunk_via_in_pad_impl(pad_obj, obstacles, config, pcb_data, net_id, coord, layer_names,
                                  pending_vias=None):
    """Issue #189: drop a DRC-legal fab-floor via INSIDE a boxed-in SMD pad so a
    stuck A* can reach the pad on an inner layer. Returns
    (Via, (gx, gy), pad_layer_idx, stub_segments) or None; stub_segments is
    [] for an in-pad via.

    Escalation rung (PR #535's idea): when no in-pad via fits -- or #581's
    same-net pad via clearance forbids via-in-pad entirely -- search
    KICAD_ESCAPE_STUB_RADIUS mm (default 1.0; 0 disables) around the pad for
    the first spot where a through-via is legal on every layer and inject a
    pad->via escape stub. Same tap machinery, nonzero search radius: the tap
    routes the pad->via trace at fine grid / capped clearance, and its via map
    honors #581 automatically (the off-pad via keeps the required distance
    from same-net pads while the TRACE may leave the pad).

    Uses the dedicated local via-obstacle map at EXACT clearance (the ae2069
    plane-tap machinery), NOT the big routing grid, which carries an extra search
    margin and over-blocks a via that is actually fab-legal. Escalates the via
    down the fab floors (deduped by diameter -- the dimension that decides the
    fit) so a tighter pad still gets the largest via that fits. Failures are
    memoised per (net, pad) on pcb_data so a genuinely-boxed pad pays the
    (windowed) board scan at most once per run instead of every reroute pass.
    """
    # SMD pads only: a through-hole pad already reaches every layer, so a stuck
    # route there is not a layer-access problem a via-in-pad would fix.
    if pad_obj is None or getattr(pad_obj, 'drill', 0):
        return None
    # #581: an active (> 0) same-net pad via clearance forbids the IN-PAD arm;
    # the off-pad escape-stub arm below is the compliant rescue.
    _allow_in_pad = getattr(config, 'same_net_pad_clearance', -1.0) <= 0
    _escape_radius = max(0.0, env_knobs.ESCAPE_STUB_RADIUS)
    if not _allow_in_pad and _escape_radius <= 0:
        # #907 filed this as "no fallback by design". There IS a fallback --
        # the off-pad escape-stub rung below -- and this is the one
        # configuration that has none: the flag forbids the in-pad arm and
        # KICAD_ESCAPE_STUB_RADIUS=0 turns off the compliant replacement. Say
        # so; a bare `return None` here reads as "no site fits", which sends
        # the reader looking at geometry instead of at two settings.
        print("    (no via-in-pad rescue: --same-net-pad-clearance forbids "
              "the in-pad arm and KICAD_ESCAPE_STUB_RADIUS=0 disables the "
              "off-pad escape stub that replaces it)")
        return None
    if hasattr(pad_obj, 'layers') and '*.Cu' in pad_obj.layers:
        return None
    pad_layer = next((l for l in pad_obj.layers
                      if l.endswith('.Cu') and not l.startswith('*')), None)
    if pad_layer is None or pad_layer not in layer_names:
        return None

    cache = getattr(pcb_data, '_via_unblock_failed', None)
    if cache is None:
        cache = set()
        pcb_data._via_unblock_failed = cache
    key = (net_id, round(pad_obj.global_x, 3), round(pad_obj.global_y, 3))
    if key in cache:
        return None

    from plane_pad_tap import tap_pad_with_escalation, inflight_copper_dicts
    from list_nets import fab_floor_ladder, warn_fab_escalation

    # Board-edge floor for the in-pad via (#448): the old blanket
    # board_edge_clearance=0.0 let the via ring land closer to the milled
    # outline than even the pad's own copper (crkbd rJ1 VBUSR: ring 0.141mm
    # from the edge, sub-fab). Demand the normal edge clearance; where no via
    # holds it, in the pad or off it, and the pad itself overhangs the band,
    # RELAXED to the pad's own copper-to-outline distance -- the via then never
    # adds edge exposure beyond what the placed (edge-exempt) pad already
    # establishes. The relaxation is the IN-PAD arm's only (#1547): an off-pad
    # escape via and its stub are new copper away from the pad, and keep the
    # full edge clearance.
    _edge_full = (config.board_edge_clearance if config.board_edge_clearance > 0
                  else config.clearance)
    _edge_eff, _rings = _edge_full, None
    try:
        from check_drc import (board_edge_geometry, _point_to_rings_distance,
                               _pad_perimeter_points)
        _rings, _, _ = board_edge_geometry(pcb_data.board_info)
        if _rings:
            _pad_edge_d = min(_point_to_rings_distance(px, py, _rings)
                              for px, py in _pad_perimeter_points(pad_obj))
            _edge_eff = min(_edge_eff, max(0.0, _pad_edge_d))
    except Exception:  # noqa: BLE001 -- fall back to the plain edge clearance
        pass
    # Copper stamped in the working obstacle map but not yet committed to
    # pcb_data (phase-3 tap rip-up windows) must block this via too, or it is
    # drilled straight through a pending foreign track (#310, snapdragon
    # ETH_ISOLATEB via on PCIE1_WAKE_N In2.Cu).
    inflight_vias, inflight_segments = inflight_copper_dicts(pcb_data)
    # ...and so must this NET's own vias the current routing call has laid
    # but not committed (``pending_vias``): the earlier tap edges' vias, and
    # an unblock via the same _route_with_via_unblock call just dropped for
    # the route's other end. Same-net copper is no obstacle, but a drill is
    # a drill: the via map holds a new via hole-to-hole off every via it is
    # shown (KiCad grades hole_to_hole whatever the nets), and a pcb_data-only
    # window cannot show it these. glasgow_revC on main: two /GNDPLL0 #535
    # escape vias 0.05 mm apart (target end, then source end, one call), and
    # a +3V3 in-pad via 0.071 mm from an earlier tap edge's via.
    if pending_vias:
        inflight_vias = list(inflight_vias or []) + [
            {'x': v.x, 'y': v.y, 'size': v.size, 'drill': v.drill,
             'layers': list(v.layers), 'net_id': v.net_id,
             'via_type': getattr(v, 'via_type', 'through')}
            for v in pending_vias]
    ncu = len([l for l in layer_names if l.endswith('.Cu')]) or 2
    # Forced last-resort via sizes, largest first: the configured via, then the
    # rungs the escalation policy allows (nominal floor, then any escalation
    # rung; nothing under --escalation off; raised to the board's own minimums
    # under board). The advanced rung is the more-costly small via 'auto'
    # escalates to (#237/#857).
    from fab_tiers import escalation_rungs, note_narrowing, rung_tier
    ladder = escalation_rungs(ncu, extra_floors=config.rule_floors(net_id))
    candidates = [(config.via_size, config.via_drill, False)]
    # rung_tier: the tier rung each was made from (#1914), so the nominal
    # rung's ring-holding and last-resort vias are not escalations
    candidates += [(f['via_diameter'], f['via_drill'], rung_tier(ladder, i) > 0)
                   for i, f in enumerate(ladder)]
    via_pairs, seen_dia, escalated_pair = [], set(), set()
    for vd, dr, is_esc in candidates:
        vd, dr = round(vd, 3), round(dr, 3)
        if dr < vd <= config.via_size + 1e-9 and vd not in seen_dia:
            seen_dia.add(vd)
            via_pairs.append((vd, dr))
            if is_esc:
                escalated_pair.add((vd, dr))
    # Rung order: in-pad (radius 0, unless #581 forbids it), then the off-pad
    # escape stub (PR #535) at KICAD_ESCAPE_STUB_RADIUS. The off-pad rung runs
    # the SAME fab ladder -- a tighter pocket may only fit the smaller via.
    # Last, for a pad that overhangs the edge band, in-pad as near to the edge as
    # the pad: a pad 1.3 mm long with its end 0.10 mm from the edge got its via
    # at that end, 0.12 mm from it, with room for one at 0.2 right beside.
    _tries = [(0.0, _edge_full)] if _allow_in_pad else []
    if _escape_radius > 0:
        _tries.append((_escape_radius, _edge_full))
    if _allow_in_pad and _edge_eff < _edge_full - 1e-6:
        _tries.append((0.0, _edge_eff))
    tap_res = None
    _used_radius = 0.0
    for _radius, _edge in _tries:
        for vd, dr in via_pairs:
            # try_default=False: skip the default-parameter pass and go straight to
            # the fine (grid 0.05 / capped clearance) placement. Each pass builds via
            # + routing obstacle maps (the profiled bottleneck, ~0.5s each in Rust);
            # the default pass is redundant here -- fine uses min(grid)/min(clearance)
            # so it is strictly >= permissive, and a via-in-pad needs no via->pad
            # trace, so the fine pass never fails where the default would succeed.
            tap_res = tap_pad_with_escalation(
                pad_obj, pad_layer, net_id, pcb_data,
                replace(config, via_size=vd, via_drill=dr, board_edge_clearance=_edge),
                max_search_radius=_radius, via_size=vd, via_drill=dr,
                extra_vias=inflight_vias, extra_segments=inflight_segments,
                try_default=False, fine_for_all=True,
                distant_trace_radius=0.0, disable_reuse=True)
            if tap_res.success and tap_res.via is not None:
                # mm-exact re-check at FULL clearance vs CURRENT copper (#339): the
                # tap's fine pass places at capped clearance, which approved a 0.45
                # via 39um short of a fellow-ripped net's fresh track (cynthion
                # MEZZANINE6 vs MEZZANINE5). A graze at this size falls through to
                # the next (smaller) ladder rung, whose tap may also relocate it.
                _tv = tap_res.via
                # (moved off the edge as far as the pad allows, clamp_tap_via_to_edge, it may still stand too near)
                if _edge == _edge_full and _rings and _point_to_rings_distance(
                        _tv['x'], _tv['y'], _rings) < _edge + _tv['size'] / 2 - 1e-6:
                    tap_res = None
                    continue
                if _unblock_via_refit(pcb_data, net_id, _tv['x'], _tv['y'],
                                      (_tv['size'], _tv['drill']), config) != (_tv['size'], _tv['drill']):
                    tap_res = None
                    continue
                if (vd, dr) in escalated_pair:
                    warn_fab_escalation(f"last-resort via for net {net_id} ({vd}/{dr}mm)")
                note_narrowing(net_id, 'via_diameter', config.via_size, vd,
                               'last-resort via-in-pad')
                _used_radius = _radius
                break
        if tap_res is not None and tap_res.success and tap_res.via is not None:
            break
    if tap_res is None or not tap_res.success or tap_res.via is None:
        # Don't memoise a failure caused (possibly) by TRANSIENT in-flight
        # copper: once that window closes the pad may be genuinely tappable.
        if not (inflight_vias or inflight_segments):
            cache.add(key)
            # #331 item 3 (#189): name the committed copper that boxed this
            # pad. The A* frontier never reaches copper directly under the
            # pad (the ottercast SDC0_D3 In1 trace), so frontier attribution
            # blames adjacent bystanders while the decisive blocker stays
            # invisible. The rip-up ladder consumes this to rip the keystone.
            from plane_blocker_detection import find_via_position_blocker
            blocker = find_via_position_blocker(
                pad_obj.global_x, pad_obj.global_y, pcb_data, config,
                net_id, protected_net_ids={0}, quiet=True)
            if blocker is not None:
                blame = getattr(pcb_data, '_via_unblock_blame', None)
                if blame is None:
                    blame = {}
                    pcb_data._via_unblock_blame = blame
                blame.setdefault(net_id, set()).add(blocker)
        return None
    v = tap_res.via
    via = Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
              layers=v.get('layers', ['F.Cu', 'B.Cu']), net_id=net_id)
    vgx, vgy = coord.to_grid(v['x'], v['y'])
    # Record this cell's DRC-legal shrunk via size, and the site it was checked
    # at, so route conversion drills THAT via THERE (not the full
    # config.via_size at the cell centre) if a path later changes layer on the
    # cell through the free via _register_unblock_via leaves; a full via at the
    # cell grazes a neighbouring foreign pad (only the shrunk via fits) --
    # issue #212, a via beside a resistor network's pad.
    # #589 probe hygiene: plan probes route on a throwaway map and emit no
    # copper, but this registry lives on pcb_data and steers the REAL run's
    # via emission -- seq probes place ~10x more unblock vias than blind
    # ones and the leak measurably changed routing (oc null-control 37 vs
    # 33 with the plan off). Probes keep the unblock via for their own
    # path; they just must not leave a persistent size or site registration.
    if not getattr(config, 'plan_probe', False):
        sizes = getattr(pcb_data, '_unblock_via_sizes', None)
        if sizes is None:
            sizes = {}
            pcb_data._unblock_via_sizes = sizes
        # Keyed by net: the site was checked against THIS net's foreign
        # copper only (_emit_via_site).
        sizes[(net_id, vgx, vgy)] = (v['size'], v['drill'])
        sites = getattr(pcb_data, '_unblock_via_sites', None)
        if sites is None:
            sites = pcb_data._unblock_via_sites = {}
        sites[(net_id, vgx, vgy)] = (v['x'], v['y'])    # _emit_via_site drills here
    # Off-pad rung: the tap's pad->via trace is the escape stub -- it ships
    # with the via (both kept or both dropped by the caller's used-via check).
    stub_segments = []
    if _used_radius > 0:
        for sd in (tap_res.segments or []):
            stub_segments.append(Segment(
                start_x=sd['start'][0], start_y=sd['start'][1],
                end_x=sd['end'][0], end_y=sd['end'][1],
                width=sd['width'], layer=sd['layer'], net_id=net_id))
    return via, (vgx, vgy), layer_names.index(pad_layer), stub_segments


def _pad_via_conflict_cells(pcb_data, pad, config, coord, layer_names):
    """Frontier-style blocked cells ON the foreign copper that vetoes a
    fab-floor via in `pad` (#424 rip-integrated terminal access).

    The placement validator computes exactly which copper conflicts with the
    via ring -- micron-accurate -- then throws the identity away and returns
    None. Emit synthetic (gx, gy, layer) cells on that copper so the EXISTING
    tap rip-up attribution names and rips the hugging net; the retry re-runs
    the pad-via rung, where placement then succeeds in the freed space. The
    frontier report can't provide this: in a saturated pocket the search dies
    against the first wall, not the copper touching the pad."""
    from list_nets import fab_floor_min
    li_of = {l: i for i, l in enumerate(layer_names)}
    ncu = (len(pcb_data.board_info.copper_layers)
           if pcb_data.board_info.copper_layers else len(layer_names))
    try:
        vmin = fab_floor_min(ncu)['via_diameter']
    except Exception:
        vmin = config.via_size
    need = vmin / 2.0 + config.clearance
    px, py = pad.global_x, pad.global_y
    cells = []
    for s in pcb_data.segments:
        if s.net_id == pad.net_id or s.layer not in li_of:
            continue
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - s.start_x) * dx
                                                   + (py - s.start_y) * dy) / L2))
        cx, cy = s.start_x + dx * t, s.start_y + dy * t
        if math.hypot(px - cx, py - cy) < need + (s.width or 0.0) / 2.0:
            g = coord.to_grid(cx, cy)
            cells.append((g[0], g[1], li_of[s.layer]))
    for v in pcb_data.vias:
        if v.net_id == pad.net_id:
            continue
        if math.hypot(v.x - px, v.y - py) < need + v.size / 2.0:
            g = coord.to_grid(v.x, v.y)
            cells.extend((g[0], g[1], li) for li in range(len(layer_names)))
    return cells


def _net_pad_near(pcb_data, net_id, cells, coord, layer_names):
    """The net's SMD pad that one of the grid `cells` sits inside (a boxed
    endpoint), or None. Tight in-pad test so a tap source on a mid-trace point
    (not a pad) returns None and never gets a spurious via.

    Scans EVERY endpoint cell, not just cells[0]: a boxed side often lists a
    stub tip first (ottercast Net-(C61-Pad1): tip at (114.3, 90.0), 0.1mm
    OUTSIDE the U6.20 pad), and the cells[0]-only lookup returned None there --
    so the #189 via-in-pad unblock silently never fired for a pad the
    placement machinery could in fact tap (a hand-routed 0.45/0.2 via-in-pad
    connects it trivially)."""
    pads = _net_pads_near(pcb_data, net_id, cells, coord, layer_names)
    return pads[0] if pads else None


def _net_pads_near(pcb_data, net_id, cells, coord, layer_names):
    """All of the net's SMD pads that some grid cell in `cells` sits inside,
    on a layer the pad has copper on, nearest-first. The via-in-pad second rung iterates these: the closest pad
    (e.g. a cap pad crowded by its neighbours) may refuse a via while another
    endpoint pad of the same side (ottercast C69.1) accepts one.

    A cell of a side's own pour may lie UNDER a pad on another layer, and that
    pad is not the side's: it can be the pad the route comes from. Taken for
    the side's boxed pad, a via in it was an arrival, and the route a hop
    inside the pad it had started in, joined to the far side by a straight
    line across whatever stood between."""
    from net_queries import expand_pad_layers
    found = {}
    pads = [(p, set(expand_pad_layers(p.layers, layer_names)))
            for p in pcb_data.pads_by_net.get(net_id, []) if not getattr(p, 'drill', 0)]
    for cell in cells:
        x, y = coord.to_float(cell[0], cell[1])
        for p, on in pads:
            if layer_names[cell[2]] not in on:
                continue
            if (abs(p.global_x - x) <= p.size_x / 2 + 0.05 and
                    abs(p.global_y - y) <= p.size_y / 2 + 0.05):
                d = abs(p.global_x - x) + abs(p.global_y - y)
                if id(p) not in found or d < found[id(p)][0]:
                    found[id(p)] = (d, p)
    # Geometric tie-break: equidistant pads fell back to `found` insertion
    # order (the pad walk), which follows board order.
    return [p for _d, p in sorted(found.values(),
                                  key=lambda t: (t[0], t[1].global_x, t[1].global_y,
                                                 str(t[1].pad_number)))]


# _SCOPE_OVERRIDES_NOTE. A source/target override is the one thing that lets
# the A* into a cell another net's copper blocks (an allowed cell only lifts a
# BGA zone), and the multipoint main loop and the tap loop route every edge of
# a net on ONE map. Overrides used to accumulate there: an earlier edge's
# endpoints, and its #189 unblock via -- overridden on EVERY layer, and still
# committed to the board after the edge failed -- stayed open for every later
# edge, which could then pass THROUGH them. Measured on esp_prog: /+3.3V's tap
# into U2.3 failed the short check, and the fallback retry reached the
# leftover unblock via on B.Cu through /RTS's clearance, changed layer there,
# and shipped a 0.3 mm approach 0.200 mm from /RTS -- an interior point of the
# retry, so neither the terminal neck nor the short check saw it. Each edge
# (each main-edge attempt) now clears the overrides before marking its own;
# an unblock via registered DURING the edge stays for that edge's retry.


def _register_unblock_via(obstacles, vgx, vgy, layer_names, via=None,
                          net_id=None, config=None, coord=None, rings=None):
    """Expose a placed via cell on every layer as a retry endpoint (the
    caller adds the cell on every layer to its sources or targets), so the
    retry A* reaches the pad through the via.

    It also registers a FREE VIA there: the search may change layer on the
    cell at zero cost and through the via-blocked veto (router.rs), and the
    claim outlives a via the route drops. That is how a later search reaches
    a boxed pad through the shrunk via an earlier, failed retry found legal
    (#212): an orphan fallback into the same pad routes through the cell.
    Conversion drills such a via at the site the unblock checked, not at the
    cell centre (_emit_via_site).

    With ``via`` (and net_id/config/coord) it also holds the retry searches
    hole-to-hole off the via's drill: the via is in neither pcb_data nor
    any via map until its route commits, so nothing else keeps the retry's
    OWN layer-change vias away from it. Measured: SJ1.1 is walled
    in by its own tied bridge, the in-pad unblock drops a 0.25/0.15 via at
    the pad corner, and the retry A* came up beside it with a 0.45/0.3 via
    0.18 mm away -- drills overlapping against a 0.25 hole-to-hole rule.
    The ring is the one a tap edge's in-progress via gets
    (inprogress_via_ring_cells: the via's own cell stays open, so the retry
    can still end there), stamped ref-counted into the via map and every
    populated rung, and appended to ``rings`` for
    _release_unblock_via_rings, which the caller runs on every exit."""
    obstacles.add_free_via(vgx, vgy)
    for li in range(len(layer_names)):
        obstacles.add_source_target_cell(vgx, vgy, li)
    obstacles.add_allowed_rect(vgx - 5, vgy - 5, vgx + 5, vgy + 5)   # #800
    if via is None or rings is None:
        return
    cells = inprogress_via_ring_cells(via, net_id, config, coord)
    if not cells:
        return
    arr = np.array(cells, dtype=np.int32)
    try:
        from obstacle_map import populated_via_rungs
        rungs = tuple(populated_via_rungs(obstacles))
    except ImportError:
        rungs = ()
    obstacles.add_blocked_vias_batch(arr)
    for r in rungs:
        obstacles.add_blocked_vias_rung_batch(r, arr)
    rings.append((arr, rungs))


def _release_unblock_via_rings(obstacles, rings) -> None:
    """Take the rings _register_unblock_via stamped back off `obstacles`,
    from exactly the rungs each was stamped into. A via the route keeps gets
    its lasting keep-out from its caller (a tap edge's in-progress ring, or
    the net's same-net ring once it is in pcb_data)."""
    while rings:
        arr, rungs = rings.pop()
        obstacles.remove_blocked_vias_batch(arr)
        for r in rungs:
            obstacles.remove_blocked_vias_rung_batch(r, arr)


def _pending_now(pending_vias, placed):
    """The same-net vias an unblock placement must hold hole-to-hole off:
    the caller's uncommitted ones plus those this unblock call has placed
    (``placed`` rows start with the Via)."""
    out = list(pending_vias or [])
    out.extend(p[0] for p in placed)
    return out or None


def _route_with_via_unblock(router, obstacles, config, sources, targets, track_margin,
                            pcb_data, net_id, print_prefix="",
                            direction_labels=("forward", "backward"),
                            waypoints=None, pending_vias=None, pad_sources=True):
    """_route_main_connection plus a via-in-pad unblock (issue #189), generic over
    single-ended, multipoint-main and tap routes.

    If the route fails because an ENDPOINT pad is boxed in -- its probe frontier
    is exhausted BELOW the probe limit (the "stuck (N < 5000)" signal), meaning
    the A* walled itself in at that pad rather than running out of budget -- drop
    a DRC-legal fab-floor via INSIDE that pad so the SAME A* can reach it on an
    open inner layer, and retry. Returns _route_main_connection's 9-tuple plus a
    trailing list of the vias actually used (to append to the caller's output).

    ``pending_vias``: this net's vias the caller has laid but not committed
    (a tap call's earlier edges). Each placement here is shown those AND the
    vias this call already placed, so it holds hole-to-hole off them (see
    _place_shrunk_via_in_pad_impl).
    """
    res = _route_main_connection(router, obstacles, config, sources, targets, track_margin,
                                 pcb_data, net_id, print_prefix, direction_labels,
                                 waypoints, pad_sources=pad_sources)
    if res[0] is not None:
        return res + ([], [])
    layer_names = config.layers
    if len(layer_names) < 2:
        return res + ([], [])
    fwd_i, bwd_i = res[5], res[6]
    lim = config.max_probe_iterations
    coord = GridCoord(config.grid_step)

    # #568 rust mode: before COMMITTING copper (the #189 pre-placed in-pad
    # via), let the search itself try the small rung -- a boxed pad is often
    # boxed only at the configured via reserve, and a rung-1 via the A* places
    # where it wants beats a forced in-pad via (no free-via cost softness, no
    # windowed board scan, no IPC-4761 via-in-pad note). Capped at the probe
    # budget, same fail-fast rationale as the placement retry below.
    # Pre-placement remains the fallback for genuinely small-rung-boxed pads.
    # #1228: only when rung 1 itself holds copper. An empty rung 1 falls back
    # to rung 0 -- the search that just failed -- and a rung 1 holding only
    # in-progress via rings would let the search through every foreign
    # track. (get_stats()[7] sums EVERY rung, so a populated per-net rung
    # used to wave this through on an empty small rung.)
    try:
        _rung1_held = obstacles.rung_len(1) > 0
    except (AttributeError, TypeError):
        _rung1_held = obstacles.get_stats()[7] > 0
    if (((bwd_i and bwd_i < lim) or (fwd_i and fwd_i < lim))
            and _rung1_held):
        _rp = _rung_search_pair(config, pcb_data)
        if _rp is not None:
            _rcfg = replace(config, via_rung=1,
                            max_iterations=config.max_probe_iterations)
            _r1 = _route_main_connection(
                router, obstacles, _rcfg, sources, targets, track_margin,
                pcb_data, net_id, print_prefix, direction_labels,
                waypoints, pad_sources=pad_sources)
            if _r1[0] is not None:
                print(f"{print_prefix}{GREEN}Boxed endpoint unblocked by "
                      f"rung-{_rp[0]}/{_rp[1]} via search (no pre-placed "
                      f"via){RESET}")
                # #589 probe hygiene: no persistent registration from plan
                # probes (see _place_shrunk_via_in_pad_impl).
                if not getattr(config, 'plan_probe', False):
                    _register_rung_path_vias(pcb_data, obstacles, _r1[0],
                                             _rp[0], _rp[1],
                                             own_rung=getattr(config, 'via_rung', 0),
                                             net_id=net_id)
                return _r1 + ([], [])

    # Each placed unblock via holds the retry searches hole-to-hole off its
    # drill (_register_unblock_via); the rings come off on every exit.
    # What it was placed at -- a finer clearance, a smaller via -- goes on the
    # run's books as it is placed, and off them where no via is laid.
    rings = []
    from clearance_ledger import undo_from_here
    nothing_laid = undo_from_here(pcb_data.board_info)
    try:
        _dbg = _unblock_debug()
        placed = []  # (via, vgx, vgy, pad_layer_idx)
        new_sources, new_targets = sources, targets
        # backward probe (from targets) exhausted -> the TARGET pad is boxed
        if bwd_i and bwd_i < lim:
            pad = _net_pad_near(pcb_data, net_id, targets, coord, layer_names)
            if _dbg:
                print(f"      UNBLOCK: bwd stuck ({bwd_i}<{lim}), target pad="
                      f"{pad.component_ref}.{pad.pad_number}" if pad else
                      f"      UNBLOCK: bwd stuck ({bwd_i}<{lim}), NO pad at targets")
            r = (_place_shrunk_via_in_pad(pad, obstacles, config, pcb_data, net_id, coord, layer_names,
                                          pending_vias=_pending_now(pending_vias, placed))
                 if pad is not None else None)
            if _dbg and pad is not None:
                print(f"      UNBLOCK: placement {'OK ' + str(r[0]) if r else 'DECLINED'}")
            if r is not None:
                via, (vgx, vgy), pli, stub_segs = r
                _register_unblock_via(obstacles, vgx, vgy, layer_names, via,
                                      net_id, config, coord, rings)
                new_targets = list(targets) + [(vgx, vgy, li) for li in range(len(layer_names))]
                placed.append((via, vgx, vgy, pli, pad, stub_segs))
        # forward probe (from sources) exhausted -> the SOURCE pad is boxed
        if fwd_i and fwd_i < lim:
            pad = _net_pad_near(pcb_data, net_id, sources, coord, layer_names)
            r = (_place_shrunk_via_in_pad(pad, obstacles, config, pcb_data, net_id, coord, layer_names,
                                          pending_vias=_pending_now(pending_vias, placed))
                 if pad is not None else None)
            if r is not None:
                via, (vgx, vgy), pli, stub_segs = r
                _register_unblock_via(obstacles, vgx, vgy, layer_names, via,
                                      net_id, config, coord, rings)
                new_sources = list(sources) + [(vgx, vgy, li) for li in range(len(layer_names))]
                placed.append((via, vgx, vgy, pli, pad, stub_segs))
        if not placed:
            nothing_laid()
            return res + ([], [])

        # Cap the retry's full A* at the same budget as the stuck threshold we trigger
        # on (max_probe_iterations): if dropping the via opened the pad, the inner
        # layer beside it is clear and the route is found within the probe budget;
        # if it isn't, grinding to the full max_iterations (1e6 at grid 0.05) just to
        # fail again is wasted -- fail fast and report the pad honestly.
        if _dbg:
            for (via, vgx, vgy, pli, pad, _ss) in placed:
                for li in range(len(layer_names)):
                    nb = sum(1 for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx or dy)
                             and obstacles.is_blocked(vgx + dx, vgy + dy, li))
                    print(f"      UNBLOCK map: via@({vgx},{vgy}) {layer_names[li]}: "
                          f"cell_blocked={obstacles.is_blocked(vgx, vgy, li)} neighbors_blocked={nb}/8")
        retry_config = replace(config, max_iterations=config.max_probe_iterations)
        res2 = _route_main_connection(router, obstacles, retry_config, new_sources, new_targets, track_margin,
                                      pcb_data, net_id, print_prefix, direction_labels,
                                      waypoints, pad_sources=pad_sources)
        if res2[0] is None:
            # Second rung: the stuck side got its via but the retry still failed --
            # the OTHER side often needs layer access too. Its probe burns the full
            # budget wandering the walled outer layer ("forward=5000", not stuck),
            # so it never qualifies above; if it terminates on an SMD pad, via it
            # as well and retry once at a doubled budget. On Net-(C61-Pad1):
            # the hand-routed fix is exactly a via in C69.1 AND U6.20 joined on an
            # inner layer -- one-ended unblock can never find that route.
            second = []
            if new_sources is sources:  # source side never got a via
                side_cells, is_source = sources, True
            elif new_targets is targets:  # target side never got a via
                side_cells, is_source = targets, False
            else:
                side_cells = None
            if side_cells is not None:
                for pad2 in _net_pads_near(pcb_data, net_id, side_cells, coord, layer_names):
                    r2 = _place_shrunk_via_in_pad(pad2, obstacles, config, pcb_data,
                                                  net_id, coord, layer_names,
                                                  pending_vias=_pending_now(pending_vias, placed))
                    if _dbg:
                        print(f"      UNBLOCK rung2: {'source' if is_source else 'target'} "
                              f"pad {pad2.component_ref}.{pad2.pad_number} -> "
                              f"{'OK' if r2 else 'DECLINED'}")
                    if r2 is None:
                        continue
                    via2, (vgx2, vgy2), pli2, stub_segs2 = r2
                    _register_unblock_via(obstacles, vgx2, vgy2, layer_names,
                                          via2, net_id, config, coord, rings)
                    ext = [(vgx2, vgy2, li) for li in range(len(layer_names))]
                    if is_source:
                        new_sources = list(side_cells) + ext
                    else:
                        new_targets = list(side_cells) + ext
                    placed.append((via2, vgx2, vgy2, pli2, pad2, stub_segs2))
                    second.append(via2)
                    break
            if second:
                retry_config = replace(config, max_iterations=2 * config.max_probe_iterations)
                res2 = _route_main_connection(router, obstacles, retry_config, new_sources, new_targets,
                                              track_margin, pcb_data, net_id, print_prefix,
                                              direction_labels, waypoints,
                                              pad_sources=pad_sources)
        if res2[0] is None:
            # The via placed but didn't rescue the route. Memoise the pad as failed so
            # route_multipoint_taps' next rip-reroute pass doesn't redo the expensive
            # placement + retry for it -- without this the unblock is re-attempted
            # every pass for a pad it can't help (the cap above makes that more likely).
            cache = pcb_data._via_unblock_failed
            for (_v, _gx, _gy, _pli, pad, _ss) in placed:
                cache.add((net_id, round(pad.global_x, 3), round(pad.global_y, 3)))
            nothing_laid()
            return res + ([], [])  # unblock didn't help; report the original failure
        # Keep only the vias the retry actually used: the new path must terminate on
        # the via cell at a NON-pad layer (it reached the pad through the via). Drop
        # any the route didn't need, so no floating copper is added.
        p2 = res2[0]
        ends = (p2[0], p2[-1])
        used, used_stub_segs, n_offpad = [], [], 0
        for (via, vgx, vgy, pli, pad, stub_segs) in placed:
            if any(e[0] == vgx and e[1] == vgy and (e[2] != pli or stub_segs)
                   for e in ends):
                used.append(via)
                used_stub_segs.extend(stub_segs)
                if stub_segs:
                    n_offpad += 1
        # #803: COMMIT the kept unblock copper to pcb_data now.
        #
        # _register_unblock_via's map entries are permissive (a free via, a
        # source/target override on every layer + an 11x11 allowed block; its
        # hole-to-hole ring holds only the retry's own vias, and comes off on
        # return) and
        # the via was not in pcb_data, because a multipoint tap result is
        # deferred. Until that result commits the barrel therefore blocks
        # NOBODY. Measured on one board at
        # the moment a phase-3 ripped net re-routes:
        #     in_pcb_data=0  via_blocked=True  cells=T,F,F,F   (only the PAD blocks)
        #     in_pcb_data=1  via_blocked=True  cells=T,T,T,T   (committed)
        # so a foreign track routes straight through it on an inner/back layer --
        # /RD over /~{ALERT}'s 0.30/0.15 via, 0.100mm centre-to-axis against 0.250mm
        # to touch, four contact violations.
        #
        # Commit rather than STAMP. A raw add_vias_list_as_obstacles stamp is not
        # net-aware: the obstacle map cannot tell the via's owner from a stranger,
        # so the stamp blocks the net that placed it (its own later MST edges), and
        # it double-counts when the caller's commit recomputes the net's cache --
        # measured, +10588 blocked_cells unaccounted and a broken net. #309's
        # in-progress rings say the same thing in their docstring: the rings are
        # per-route scaffolding because "the committed route's vias get their real
        # keep-outs from the net's recomputed obstacle cache". The cache IS the
        # net-aware channel -- prepare_obstacles_inplace lifts the owner's own
        # copper and leaves it for everyone else -- so put the via where the cache
        # will find it.
        #
        # Safe against double-add: add_route_to_pcb_data dedupes by id() (#195), so
        # the caller's later commit skips objects already present.
        if used and not getattr(config, 'plan_probe', False):
            # plan_probe: probes route on a throwaway map and must emit no copper
            # (the same rule the _unblock_via_sizes registry above obeys -- a leak
            # there measurably changed routing, oc null-control 37 vs 33).
            _have_v = {id(v) for v in pcb_data.vias}
            for _v in used:
                if id(_v) not in _have_v:
                    pcb_data.vias.append(_v)
            _have_s = {id(sg) for sg in pcb_data.segments}
            for _sg in used_stub_segs:
                if id(_sg) not in _have_s:
                    pcb_data.segments.append(_sg)
            pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
        if used:
            _off = (f" ({n_offpad} off-pad escape stub(s), #535)" if n_offpad else "")
            print(f"{print_prefix}{GREEN}Via-in-pad unblock: dropped {len(used)} fab-floor "
                  f"via(s) to reach a boxed endpoint{_off}{RESET}")
        return res2 + (used, used_stub_segs)
    finally:
        _release_unblock_via_rings(obstacles, rings)


def _unblock_via_weld(cell, pad_layer, vias, stub_segments, coord, layer_names):
    """(x, y, layer) of the via among an unblock's VIAS that a path which begins or ends on CELL is welded to, or None
    where the pad it unblocked (on the layer of index PAD_LAYER) is the place to weld to.

    The via is joined to its pad already. One OFF the pad (#535) by the stub laid with it, round whatever lies between:
    welded to the pad's centre the path got a second join, a straight connector no map was asked about, across what the
    stub had gone round. One IN the pad by the pad's own copper: on another layer the connector ran under a pad that is
    not there, to a via of the net's at the pad's centre, across whatever stood between the two."""
    for v in vias:
        if coord.to_grid(v.x, v.y) == (cell[0], cell[1]) and (cell[2] != pad_layer or any(
                math.hypot(x - v.x, y - v.y) < v.size / 2.0 for s in stub_segments
                for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))):
            return v.x, v.y, layer_names[cell[2]]
    return None


def _uncommit_unblock_copper(pcb_data, vias, segments) -> None:
    """Take back the unblock copper _route_with_via_unblock committed to
    pcb_data (#803) for a route its caller then DISCARDS. By identity only:
    a plan probe committed nothing, and a look-alike is not this route's."""
    on_v = {id(v) for v in pcb_data.vias}
    on_s = {id(s) for s in pcb_data.segments}
    drop_v = {id(v) for v in vias or () if id(v) in on_v}
    drop_s = {id(s) for s in segments or () if id(s) in on_s}
    if not drop_v and not drop_s:
        return
    pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in drop_v]
    pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in drop_s]
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1


def uncommit_dropped_result(pcb_data, dropped, kept=None) -> None:
    """A caller DROPPING a routing result it never committed (a probe, a
    rejected retry, a result another one replaces) takes back the #189
    unblock copper the router committed for it ahead of time (#803). Left
    in pcb_data that copper is never written -- the writer reads results
    -- yet every later route of the net reads it as the net's own (found
    reviewing #1273).

    A never-committed result's only copper already in pcb_data is that
    unblock copper, EXCEPT what it shares with a committed result: a tap
    result carries its main route as a prefix. So a dropped tap result
    names the result kept in its place (``kept``), whose copper is spared;
    a result built fresh by route_net_with_obstacles needs none."""
    if not dropped:
        return
    spare = set()
    if kept:
        spare = ({id(v) for v in kept.get('new_vias') or ()}
                 | {id(s) for s in kept.get('new_segments') or ()})
    _uncommit_unblock_copper(
        pcb_data,
        [v for v in dropped.get('new_vias') or () if id(v) not in spare],
        [s for s in dropped.get('new_segments') or () if id(s) not in spare])


def _union_frontier_cells(first, second):
    """`first` then the cells of `second` it lacks (order kept, no repeats): a Rim where that, the narrower track's, is one."""
    if not first or not second and not isinstance(first, Rim):
        return second or first
    seen = set()
    out = []
    for c in list(first) + list(second):
        k = tuple(c) if isinstance(c, (list, tuple)) else c
        if k in seen:
            continue
        seen.add(k)
        out.append(c)
    return Rim(out) if isinstance(second, Rim) else out


def _route_main_connection(router, obstacles, config, sources, targets, track_margin,
                           pcb_data, net_id, print_prefix="",
                           direction_labels=("forward", "backward"),
                           waypoints=None, pad_sources=True):
    """Route sources->targets; wide routes that fail retry narrow (issue #72/#180).

    Under ``--escalation off`` a wide edge the ladder may not narrow (or a
    short one it could not) gets a pad-entry neck instead (#1452,
    _pad_entry_neck_route): full width up to the last stretch into the pad.
    ``pad_sources`` False (a tap from trunk copper) keeps the source end wide.

    "Wide" covers POWER-configured nets (neck floor = the layer routing width)
    and, when KICAD_IMPEDANCE_NECKDOWN allows (default yes, #465),
    IMPEDANCE-width nets (neck floor = the nominal track width).

    Same return shape as _route_connection_at_margin plus a trailing
    (necked_down, uniform_width):
      - necked_down=True (long trunk): the wide route failed and it re-routed at the
        neck floor; the caller necks down the segments near the pad
        (_neck_width_for_net picks the floor per net class).
      - uniform_width=W (short edge, necked_down=False): a short wide edge routed
        at width W (full -> /2 -> ... -> neck floor); the caller sets EVERY segment
        to W so the trace -- and the obstacle map (which reads seg.width) and the
        written output -- is genuinely that width, not the configured width.
      - both None/False: full width, no rewidthing.
    """
    result = _route_connection_at_margin(
        router, obstacles, config, sources, targets, track_margin,
        pcb_data, net_id, print_prefix, direction_labels, waypoints)
    # Two net classes may enter the neck-down ladder when the full-width route
    # fails (#156):
    #   - POWER-wide nets (configured wider than the layer's routing width):
    #     neck toward the LAYER width, exactly as before.
    #   - IMPEDANCE-width nets (layer width above the nominal track_width):
    #     neck toward the NOMINAL width -- completion over strict impedance;
    #     default ALLOW, forbid with KICAD_IMPEDANCE_NECKDOWN=0 (#465).
    # Gate on width comparisons, not margin>0 (#156 gives impedance nets a
    # nonzero track_margin too).
    net_w = config.get_net_track_width(net_id, config.layers[0])
    layer_w = config.get_track_width(config.layers[0])
    power_wide = net_w > layer_w + 1e-9
    imp_wide = (not power_wide and net_w > config.track_width + 1e-9
                and _impedance_neckdown_allowed())
    if result[0] is not None or not (power_wide or imp_wide):
        return result + (False, None)
    # A neck that the net's own rule minimum forbids on every layer gains
    # nothing: the route keeps its width and fails honestly instead of
    # shipping copper below the rule (a 0.18 mm DDR rule necked to the
    # 0.1016 mm nominal: every neck and taper piece a DRC violation).
    _neck_ws = [(config.get_track_width(l) if power_wide else config.track_width)
                for l in config.layers]
    if all(_floored_neck_width(config, net_id, l, w)
           >= config.get_net_track_width(net_id, l) - 1e-9
           for l, w in zip(config.layers, _neck_ws)):
        return result + (False, None)
    span_mm = _edge_span_mm(sources, targets, config.grid_step)
    neck_floor = layer_w if power_wide else config.track_width
    # The ladder's bottom rung is the LOWEST per-layer floor: each rung is
    # drawn and priced at its own layer's floor (_neck_margins, the
    # _apply_neckdown_widths pass), so a layer whose rule minimum sits under
    # another's still necks all the way down.
    neck_floor = min(_floored_neck_width(config, net_id, l, neck_floor)
                     for l in config.layers)

    def _pad_entry_neck(prior):
        # #1452: --escalation off refused (or could not use) the ladder.
        # Keep the edge at its width and narrow only a pad-entry stretch.
        from fab_tiers import may_narrow
        if may_narrow() or not config.power_tap_neckdown:
            return prior + (False, None)
        n_margins = _neck_margins(config, net_id, _neck_ws)
        path, it = _pad_entry_neck_route(
            router, obstacles, config, sources, targets, track_margin, n_margins,
            pcb_data, net_id, print_prefix, direction_labels, waypoints,
            pad_sources)
        iters = prior[1] + it
        if path is not None:
            _PAD_ENTRY_REFUSALS.pop(net_id, None)
            print(f"{print_prefix}{YELLOW}Wide {'power' if power_wide else 'impedance'} "
                  f"route blocked - kept at {net_w:.4f}mm with a pad-entry neck "
                  f"to {neck_floor:.4f}mm (at most the {PAD_ENTRY_NECK_MM:g}mm "
                  f"pad-entry allowance, --escalation off){RESET}")
            return ((path, iters) + prior[2:4] + (False,) + prior[5:7]
                    + (True, None))
        # Would the edge route at the neck width at all? Only then did the
        # policy refuse something.
        narrow = _route_connection_at_margin(
            router, obstacles, config, sources, targets, n_margins,
            pcb_data, net_id, print_prefix, direction_labels, waypoints)
        iters += narrow[1]
        if narrow[0] is None:
            # No route even at the neck width: the policy refused nothing.
            # Rip-up reads both frontiers, as on the long-trunk retry (#1400).
            fwd = _union_frontier_cells(prior[2], narrow[2])
            bwd = _union_frontier_cells(prior[3], narrow[3])
            return (prior[0], iters, fwd, bwd) + prior[4:] + (False, None)
        _PAD_ENTRY_REFUSALS[net_id] = {
            'span_mm': round(span_mm, 3), 'allowance_mm': PAD_ENTRY_NECK_MM,
            'net_width_mm': net_w, 'neck_width_mm': neck_floor}
        print(f"{print_prefix}{YELLOW}Neck-down refused (--escalation off): the "
              f"edge spans {span_mm:.2f}mm and only a {neck_floor:.4f}mm track "
              f"reaches it, but no route keeps {net_w:.4f}mm outside the "
              f"{PAD_ENTRY_NECK_MM:g}mm pad-entry allowance{RESET}")
        return (prior[0], iters) + prior[2:] + (False, None)

    if not _neckdown_allowed(config, span_mm):
        return _pad_entry_neck(result)

    if span_mm <= SHORT_POWER_EDGE_MM:
        # Short edge: step the width down, widest-that-fits wins; segments use it.
        total_iters = result[1]
        fwd, bwd = result[2], result[3]
        _seen_tm = set()
        for w in _power_width_ladder(net_w, neck_floor):
            _fw = tuple(_floored_neck_width(config, net_id, l, w) for l in config.layers)
            if _fw in _seen_tm:
                continue    # a rung the rule floor lifted onto an earlier one
            _seen_tm.add(_fw)
            tm = _neck_margins(config, net_id, [w] * len(config.layers))
            r = _route_connection_at_margin(
                router, obstacles, config, sources, targets, tm,
                pcb_data, net_id, print_prefix, direction_labels, waypoints)
            total_iters += r[1]
            if r[0] is not None and not _neck_path_ok(r[0], config.grid_step):
                # A 2 mm span routed as a 12 mm detour is a narrow trunk, not a
                # pad entry (cm5-io USBH1_VBUS 0.2 mm x 12.1 mm, USB30_DN half
                # width on In2 under --escalation off). Refuse it; the edge
                # fails honestly at the requested width.
                print(f"{print_prefix}{YELLOW}Neck-down at {w:.4f}mm rejected: path "
                      f"{_path_length_mm(r[0], config.grid_step):.1f}mm exceeds the "
                      f"{PAD_ENTRY_NECK_MM:g}mm pad-entry allowance{RESET}")
                continue
            if r[0] is not None:
                print(f"{print_prefix}{YELLOW}Wide {'power' if power_wide else 'impedance'} route blocked - routed short edge at "
                      f"{w:.4f}mm (down from {net_w:.4f}){RESET}")
                return (r[0], total_iters) + r[2:] + (False, w)
            # What stood in this width's way too, as on the long trunk below
            # (#1400): the full width is stopped where the pads beside it
            # stand, before it meets the track that shuts the edge in at any
            # width, and the rip-up then took up nets it named by chance.
            fwd = _union_frontier_cells(fwd, r[2])
            bwd = _union_frontier_cells(bwd, r[3])
        # (The mid-retry _via_rung_retry that used to fire here was removed
        # 2026-08-05 -- see the note above _rung_search_pair.)
        return _pad_entry_neck((result[0], total_iters, fwd, bwd) + result[4:])

    # Long trunk: keep the existing single wide->narrow retry + neck-down.
    # Power necks to the LAYER width (base_track_margins: the impedance extra
    # on impedance runs, 0 on plain runs); an impedance net necks to the
    # NOMINAL width (its margins vs the stamps' reserve, usually all-zero).
    print(f"{print_prefix}{YELLOW}Wide route blocked - retrying at default track width (neck-down){RESET}")
    retry_margins = _neck_margins(config, net_id, _neck_ws)
    retry = _route_connection_at_margin(
        router, obstacles, config, sources, targets, retry_margins,
        pcb_data, net_id, print_prefix, direction_labels, waypoints)
    if retry[0] is None:
        # Rip-up analysis reads the UNION of both attempts' frontiers (#1400).
        # The wide attempt alone cannot see a wall the narrow route meets: it
        # cannot leave a narrow pad entry past its static neighbours, so its
        # frontier never reaches the cells a narrower track would. The net
        # then routes at the neck-down width, so the walls THAT search meets
        # are the ones a rip must clear. The wide frontier stays first, so a
        # blocker both searches meet ranks as it did before.
        # (The mid-retry _via_rung_retry that used to fire here was removed
        # 2026-08-05 -- see the note above _rung_search_pair.)
        fwd = _union_frontier_cells(result[2], retry[2])
        bwd = _union_frontier_cells(result[3], retry[3])
        return ((result[0], result[1] + retry[1], fwd, bwd) + result[4:]
                + (False, None))
    return (retry[0], result[1] + retry[1]) + retry[2:] + (True, None)


def _route_connection_at_margin(router, obstacles, config, sources, targets, track_margin,
                                pcb_data, net_id, print_prefix="",
                                direction_labels=("forward", "backward"),
                                waypoints=None):
    """Route sources->targets, steering through the guide corridor (issue #7).

    A drop-in replacement for _probe_route_with_frontier with the SAME return
    shape. When a guide corridor is configured (config.corridor_waypoints) it
    routes sources -> waypoints -> targets as concatenated A* legs; otherwise it
    behaves exactly like _probe_route_with_frontier.

    The waypoints only steer the path BETWEEN the given sources and targets -
    endpoint/pad/MST selection is the caller's and is left untouched. It is
    strictly best-effort: a waypoint that can't be reached (or that would strand
    the target) is dropped, and if no waypoints can be followed it falls back to
    the direct sources->targets route. So a corridor can never make a connection
    fail that would otherwise route, and the worst it can do is be ignored.
    """
    def direct():
        return _probe_route_with_frontier(
            router, obstacles, sources, targets, config,
            print_prefix=print_prefix, direction_labels=direction_labels,
            track_margin=track_margin, pcb_data=pcb_data, current_net_id=net_id)

    # `waypoints` may be a per-segment bucket (multi-point MST edge); when not
    # given, fall back to the whole corridor (single-segment / 2-pad nets).
    if waypoints is None:
        waypoints = getattr(config, 'corridor_waypoints', None)
    if not waypoints or not sources or not targets:
        return direct()

    # Legs use the SAME track_margin the direct route would - inflating it can make
    # a leg unroutable where a direct route succeeds, violating "a corridor never
    # makes a route worse than no corridor".
    num_layers = len(config.layers)
    net_track_width = config.get_net_track_width(net_id, config.layers[0])
    snap_margin = max(1, int(math.ceil((net_track_width / 2 + config.clearance) / config.grid_step)))

    # Orient waypoints to enter at the end nearest the sources.
    def d2(a, b):
        return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2
    s0 = sources[0]
    wp = list(waypoints)
    if d2(s0, wp[0]) > d2(s0, wp[-1]):
        wp.reverse()

    # Drop waypoints sitting essentially on this segment's own endpoints. The user
    # usually draws the guide starting/ending at the pads, but a waypoint right next
    # to a pad is redundant (the route reaches the pad anyway) and, because the pad's
    # clearance halo blocks the current layer there, can force a needless via/detour.
    endpoint_cells = list(sources) + list(targets)
    skip_d = 2 * snap_margin
    wp = [(wx, wy) for (wx, wy) in wp
          if not any(abs(wx - c[0]) + abs(wy - c[1]) <= skip_d for c in endpoint_cells)]
    if not wp:
        return direct()

    def _waypoint_cells(wgx, wgy, prefer_layer):
        """Candidate target cell(s) for a waypoint.

        Each leg is an independent A* that can't see the via cost at a leg
        boundary, so switching layers between waypoints would leave spurious
        vias. Once the route is committed to a layer we therefore only steer to a
        waypoint that's clear on THAT layer; if it isn't, we skip the waypoint
        (return []) rather than change layers - the leg to the next waypoint still
        follows the corridor, and a leg only vias when it genuinely must. Before a
        layer is committed (e.g. a through-hole start spanning layers) we pick any
        clear layer, snapping to the nearest clear cell if the vertex isn't clear.
        """
        if prefer_layer is not None:
            if _cell_margin_clear(obstacles, wgx, wgy, prefer_layer, snap_margin):
                return [(wgx, wgy, prefer_layer)]
            return []
        free = [(wgx, wgy, L) for L in range(num_layers)
                if _cell_margin_clear(obstacles, wgx, wgy, L, snap_margin)]
        if free:
            return free
        nf = _nearest_free_cell(obstacles, wgx, wgy, num_layers, margin=snap_margin)
        return [nf] if nf is not None else []

    spine: List[Tuple[int, int, int]] = []
    total = 0
    current = list(sources)
    # checkpoints[i] = (len(spine), current_sources) after accepting i waypoints.
    checkpoints = [(0, list(sources))]

    def _extend(path):
        if spine and spine[-1] == path[0]:
            spine.extend(path[1:])
        else:
            spine.extend(path)

    for (wgx, wgy) in wp:
        # The committed layer is the one all current sources share (a single cell,
        # or e.g. tap points all on the same track layer); None until committed
        # (a through-hole start spans both). _waypoint_cells keeps the route on the
        # committed layer (skipping waypoints not clear there) to avoid boundary vias.
        cur_layers = set(c[2] for c in current)
        prefer_layer = next(iter(cur_layers)) if len(cur_layers) == 1 else None
        tgts = _waypoint_cells(wgx, wgy, prefer_layer)
        if not tgts:
            continue
        path, iters = _route_leg(router, obstacles, config, current, tgts,
                                 track_margin, pcb_data, net_id)
        total += iters
        if path is None:
            continue  # waypoint unreachable from here -> drop it
        _extend(path)
        current = [path[-1]]
        checkpoints.append((len(spine), current))

    if len(checkpoints) == 1:
        # No waypoints could be placed/followed -> behave exactly like no corridor.
        return direct()

    # Reach the targets, backing off trailing waypoints if the approach is stranded.
    while True:
        path, iters = _route_leg(router, obstacles, config, current, targets,
                                 track_margin, pcb_data, net_id)
        total += iters
        if path is not None:
            _extend(path)
            break
        if len(checkpoints) > 1:
            checkpoints.pop()
            trunc, current = checkpoints[-1]
            del spine[trunc:]
            continue
        # No waypoints could be followed to the target; use the authoritative
        # direct route (also returns blocking info the caller needs for rip-up).
        return direct()

    kept = len(checkpoints) - 1
    dropped = len(wp) - kept
    if dropped > 0:
        print(f"{print_prefix}Guide corridor: followed {kept}/{len(wp)} waypoints "
              f"(dropped {dropped} that would have blocked this segment)")
    elif kept > 0:
        print(f"{print_prefix}Guide corridor: following {kept} waypoint(s)")

    return (spine, total, [], [], False, total, 0)


def _pad_all_layer_reach(pcb_data: PCBData, pad_obj) -> bool:
    """True when the pad is reachable on EVERY routing layer: a through-hole
    pad ('*.Cu'), or an SMD pad with a same-net via whose barrel covers the
    pad center (a stub-layer-switch or via-in-pad escape via). Arriving at
    that cell on ANY layer lands the connection -- if the target set does
    not say so, a route ending on the via under the pad reads as a miss and
    the pad stays 'failed' with its own escape sitting right there."""
    if pad_obj is None or not hasattr(pad_obj, 'layers'):
        return False
    if '*.Cu' in pad_obj.layers:
        return True
    nid = getattr(pad_obj, 'net_id', None)
    if not nid:
        return False
    px, py = pad_obj.global_x, pad_obj.global_y
    for v in pcb_data.vias:
        if v.net_id == nid and \
                math.hypot(v.x - px, v.y - py) <= (v.size or 0) / 2 + 1e-3:
            return True
    return False


def _dense_fanout_refs(pcb_data: PCBData) -> set:
    """References of high-density fanned-out packages (BGA/QFN/QFP with a
    real ball/pin field). Computed once per board and cached on pcb_data --
    package classification walks every footprint's pads."""
    refs = getattr(pcb_data, '_dense_fanout_refs', None)
    if refs is None:
        from kicad_parser import detect_package_type
        refs = {ref for ref, fp in pcb_data.footprints.items()
                if len(fp.pads) >= 16
                and detect_package_type(fp) in ('BGA', 'QFN', 'QFP')}
        pcb_data._dense_fanout_refs = refs
    return refs


def _track_forbidden_layers(config, layer_names):
    """Indices into layer_names of the layers `config` forbids track on (a
    negative layer cost: outside --layers, or a per-net power override). The
    route stands on such a layer only at a via or a through-hole pad."""
    routable = set(config.routable_layers())
    return frozenset(i for i, name in enumerate(layer_names)
                     if name in config.layers and name not in routable)


def _keepout_gate(pcb_data):
    """`check_drc.copper_keepout_gate` for this board (#1777), or None when
    nothing on it forbids copper (or there is no board): the one "may this
    copper be laid" keep-out test, so a terminal the router lays is refused
    exactly where check_drc and KiCad's items_not_allowed would flag it.

    Built once for the keep-outs the board has: every path that is made into
    tracks asks for it, some thousands a run, and building it walks all of
    them. (Kept with all it reads of the board, not with the board: a view of a
    part of it takes its attributes along, and one that held itself was freed
    by the garbage collector alone, with all the obstacle maps it knew of.)"""
    if pcb_data is None:
        return None
    info = getattr(pcb_data, 'board_info', None)
    of = (getattr(info, 'keepouts', None), getattr(pcb_data, '_net_keepouts', None), info, getattr(pcb_data, 'nets', None))
    many = [len(its or ()) for its in of[:2]]
    kept = getattr(pcb_data, '_keepout_gate_kept', None)
    if kept is None or kept[1] != many or any(a is not b for a, b in zip(kept[0], of)):
        from check_drc import copper_keepout_gate
        kept = pcb_data._keepout_gate_kept = of, many, copper_keepout_gate(pcb_data)
    return kept[2]


def _track_refused(gate, net_id, config, layer, a, b) -> str:
    """Why a track a->b on `layer` at the net's width may not be laid ('' when
    it may; a == b is the disc a track end puts at a point)."""
    if gate is None:
        return ''
    return gate(segments=[Segment(
        start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
        width=config.get_net_track_width(net_id, layer),
        layer=layer, net_id=net_id)])


def _launch_weld_test(pcb_data, net_id, config, coord, layer_names, forbid):
    """Whether a fill launch cell's TERMINAL copper clears foreign copper.

    A launch cell becomes a source/target override for the A* (it may start
    or end in a cell another net's clearance blocks), and the converter draws
    the sub-cell bridge from the cell's grid point to the weld point. No
    keep-out the map stamps applies to that copper, and the terminal neck can
    only narrow it, so a graze the fab floor still leaves ships. A pad has to
    be reached wherever it sits; a launch cell is one choice among the many
    cells of its region. So a cell is offered only when its terminal copper
    -- the grid point and the bridge to the weld point, at the floor width the
    neck can narrow it to -- clears every foreign pad, track and via at the
    pair clearance the neck grades. A fill cell is not enough on its own: the
    fill model is a raster at the zone clearance, so a weld point at its rim
    puts half a track width past it.

    The same terminal copper -- the grid point and the bridge, at the width
    the converter lays -- must also stay out of every keep-out that forbids
    tracks on the layer (#1777, `copper_keepout_gate`): the override exempts
    the cell from the map's keep-out stamps too, and a launch cell inside a
    rule area laid a GND stub KiCad grades items_not_allowed.

    Returns ok(fx, fy, layer_idx) -> bool, memoised per weld point. A layer
    the config forbids track on draws no bridge (#1292), so it always passes.
    A bridge with an end inside a rule area forbidding tracks on its layer is
    turned down before the distance scans (`track_banned_at`): the gate would
    refuse it whatever they measured, and a pour under such an area offers
    every cell of it.
    """
    floor = _fab_track_floor(pcb_data)
    nc = getattr(config, 'net_clearances', None) or None
    own = (config.obstacle_clearance(net_id)
           if hasattr(config, 'obstacle_clearance') else config.clearance)
    gate = _keepout_gate(pcb_data)
    banned = getattr(gate, 'track_banned_at', None)
    memo = {}

    def ok(fx, fy, li):
        if li in forbid:
            return True
        key = (round(fx, 6), round(fy, 6), li)
        hit = memo.get(key)
        if hit is not None:
            return hit
        layer = layer_names[li]
        gx, gy = coord.to_float(*coord.to_grid(fx, fy))
        if banned is not None and banned(layer, (gx, fx), (gy, fy)).any():
            memo[key] = False
            return False
        own_l = (config.layer_clearance(layer, own)
                 if hasattr(config, 'layer_clearance') else own)
        d = min(_seg_foreign_pad_dist(pcb_data, net_id, gx, gy, fx, fy, layer,
                                      base_clearance=own_l, net_clearances=nc,
                                      config=config),
                _seg_foreign_seg_dist(pcb_data, net_id, gx, gy, fx, fy, layer,
                                      net_clearances=nc, base_clearance=own_l,
                                      exact=True, config=config))
        low = _neck_floor(config, Segment(start_x=gx, start_y=gy, end_x=fx, end_y=fy, width=floor,
                                          layer=layer, net_id=net_id), floor)
        res = own_l - (d - low / 2.0) <= NECK_GRAZE_TOL
        if res and gate is not None:
            res = not _track_refused(gate, net_id, config, layer, (gx, gy),
                                     (fx, fy))
        memo[key] = res
        return res
    return ok


def _terminal_layer_test(pcb_data, net_id, layer_names):
    """`on(row, layer)`: whether a terminal row `(gx, gy, layer_idx, x, y
    [, obj])` has copper on `layer`, the layer a pour-coverage probe reads
    (#1777).

    A fill model is one zone on ONE layer, and query_component answers for
    the point alone: probed at an F.Cu pad's centre, the B.Cu pour under it
    credited that pad's component with a region the pad does not touch. The
    launch cells keyed to it then sat next to the pad on its own layer, and
    Phase 1 "routed" a 0.03 mm stub that joined nothing, reporting success.
    A terminal is on `layer` when its row is, when its pad's (or stub's)
    copper layers include it, or when a plated barrel of the net -- a
    through-hole pad or a via spanning `layer` -- stands at its point."""
    from net_queries import expand_pad_layers
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None)
                  or layer_names)
    own_vias = [v for v in pcb_data.vias if v.net_id == net_id]

    def on(row, layer):
        if layer_names[row[2]] == layer:
            return True
        obj = row[5] if len(row) > 5 else None
        if obj is not None and getattr(obj, 'layers', None) and \
                layer in expand_pad_layers(obj.layers, copper):
            return True
        return _terminal_copper_on_layer(pcb_data, net_id, row[3], row[4],
                                         layer, vias=own_vias)
    return on


def _bare_pour_regions(pcb_data, net_id, layer_names):
    """#2020: the fill regions of this net's zones (on `layer_names`) that
    no copper of the net touches on the zone's layer and that KiCad ships
    anyway, each with the net's own SMD pads that stand over it on another
    routing layer, as ``[(zone, model, label, [pad, ...]), ...]``.

    A pour step leaves every pad not on its plane's layer to the route step
    (route_planes, #562). KiCad keeps the fill of a zone nothing joins and
    reports it as isolated copper (kicad-cli 10.0.6, the #2020 board): the
    split under SMD parts. An untouched island of a zone something does
    join is removed under island_removal_mode 0, KiCad's default, and is
    left alone here; modes 1 and 2 keep it, so it counts."""
    zones = [z for z in (pcb_data.zones or []) if z.net_id == net_id
             and z.layer in layer_names]
    if not zones:
        return []
    from plane_fill_model import get_zone_model
    from net_queries import expand_pad_layers
    from geometry_utils import via_on_layer
    from connectivity import routable
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None)
                  or layer_names)
    pads = [p for p in routable(pcb_data.pads_by_net.get(net_id, []))
            if getattr(p, 'pad_type', '') != 'np_thru_hole']
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    segs = [s for s in pcb_data.segments if s.net_id == net_id]
    out = []
    for z in zones:
        try:
            m = get_zone_model(pcb_data, z)
        except Exception:                                   # noqa: BLE001
            m = None
        if m is None or not getattr(m, 'ok', True):
            continue
        labels = m.label_set() if hasattr(m, 'label_set') else \
            set(int(x) for x in np.unique(m.labels) if x > 0)
        if not labels:
            continue
        touched = set()

        def _hit(x, y, size):
            c = m.query_component(x, y, size=size)
            if c and c > 0:
                touched.add(c)
        over = []
        for p in pads:
            if z.layer in expand_pad_layers(p.layers, copper):
                _hit(p.global_x, p.global_y, max(p.size_x, p.size_y))
            else:
                over.append(p)
        for v in vias:
            if via_on_layer(v, z.layer):
                _hit(v.x, v.y, v.size)
        for s in segs:
            if s.layer == z.layer:
                for t in (0.0, 0.5, 1.0):
                    _hit(s.start_x + t * (s.end_x - s.start_x),
                         s.start_y + t * (s.end_y - s.start_y), s.width)
        bare = labels - touched
        if not bare or (touched and
                        getattr(z, 'island_removal_mode', 0) not in (1, 2)):
            continue
        by_label = {}
        for p in over:
            pl = next((l for l in p.layers
                       if l.endswith('.Cu') and not l.startswith('*')), None)
            if pl is None or pl not in layer_names:
                continue
            c = m.query_component(p.global_x, p.global_y)
            if c in bare:
                by_label.setdefault(c, []).append(p)
        for c in sorted(by_label):
            out.append((z, m, c, sorted(
                by_label[c], key=lambda p: (p.component_ref or '',
                                            str(p.pad_number)))))
    return out


def _tap_bare_pours(pcb_data, net_id, config):
    """#2020: tap each `_bare_pour_regions` region from ONE pad of every
    group of the net's copper that has a pad over it (the first pad, in
    order, that the plane tap -- plane_pad_tap, the machinery the plane
    finalize taps with -- joins to the region), and return the tap copper
    as ``(segments, vias)``.

    The pour-launch ladders key a region to the component whose copper
    covers it (#1777), and nothing covers a region no copper touches, so
    the route joined such a split's pads on the surface and the zone
    shipped isolated. The pour step defers each of those pads to the route
    step to be welded into its plane (route_planes, #562); the taps weld
    one per group, and the region then joins the groups over it as their
    own copper would, and is fill the ladder offers every other terminal.
    A tap's via stands no farther than FINE_TAP_SEARCH_RADIUS from its pad: a
    group with no place for one there is another terminal, which the route
    joins to the fill or to the pad next to it, whichever is shorter. Only
    where no group over a region has a place that near is ONE tapped from
    farther off.
    A probe route (``plan_probe``) and a via span narrower than the stack
    (the tap drills a through via) tap nothing."""
    if getattr(config, 'plan_probe', False) or getattr(config, 'via_span', None):
        return [], []
    regions = _bare_pour_regions(pcb_data, net_id, config.layers)
    if not regions:
        return [], []
    from plane_pad_tap import (tap_pad_with_escalation, inflight_copper_dicts,
                               _tap_copper)
    from connectivity import get_terminal_component_info
    import routing_defaults as _rd
    cfg = _per_net_via_config(config, pcb_data, net_id)
    segs_out, vias_out = [], []
    try:
        for z, m, label, pads in regions:
            # the net's existing copper groups, as the router groups its
            # terminals (rows: (gx, gy, layer_idx, x, y, pad))
            comps = get_terminal_component_info(
                pcb_data, net_id,
                [(0, 0, 0, p.global_x, p.global_y, p) for p in pads])[0]
            groups = {}
            for i, p in enumerate(pads):
                groups.setdefault(comps.get(i, i), []).append(p)
            tap = lambda group, radius: _tap_one(                  # noqa: E731
                pcb_data, net_id, cfg, z, m, label, group, segs_out,
                vias_out, tap_pad_with_escalation, inflight_copper_dicts,
                _tap_copper, radius)
            if not any([tap(g, _rd.FINE_TAP_SEARCH_RADIUS)
                        for g in groups.values()]):
                any(tap(g, _rd.PLANE_MAX_SEARCH_RADIUS)
                    for g in groups.values())
    finally:
        _remove_copper(pcb_data, segs_out, vias_out)
    return segs_out, vias_out


def _tap_one(pcb_data, net_id, cfg, z, m, label, pads, segs_out, vias_out,
             tap_pad_with_escalation, inflight_copper_dicts, _tap_copper,
             radius):
    """The first of `pads` the plane tap joins to fill region `label` of
    `m`, its copper added to `pcb_data` (so the next tap sees it) and to
    the out lists. False when none could be."""
    for pad in pads:
        pl = next(l for l in pad.layers
                  if l.endswith('.Cu') and not l.startswith('*'))
        iv, isg = inflight_copper_dicts(pcb_data)
        res = tap_pad_with_escalation(
            pad, pl, net_id, pcb_data, cfg, max_search_radius=radius,
            via_size=cfg.via_size, via_drill=cfg.via_drill,
            extra_vias=iv, extra_segments=isg, fine_for_all=True,
            disable_reuse=True, plane_tap=True)
        v = res.via if res.success else None
        if v is None or m.query_component(
                v['x'], v['y'], size=v['size']) != label:
            continue
        segs, vias = _tap_copper(net_id, res)
        pcb_data.segments.extend(segs)
        pcb_data.vias.extend(vias)
        segs_out.extend(segs)
        vias_out.extend(vias)
        print(f"  POUR-TAP (#2020): {pad.component_ref}.{pad.pad_number} "
              f"tapped into its {z.layer} pour, which no copper of the net "
              f"touched (via at ({v['x']:.2f}, {v['y']:.2f}))")
        return True
    return False


def _remove_copper(pcb_data, segs, vias):
    if not (segs or vias):
        return
    _s, _v = set(map(id, segs)), set(map(id, vias))
    pcb_data.segments = [s for s in pcb_data.segments if id(s) not in _s]
    pcb_data.vias = [v for v in pcb_data.vias if id(v) not in _v]
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb_data)


@contextmanager
def _bare_pour_taps(pcb_data, net_id, config, obstacles, enabled=True):
    """Hold `_tap_bare_pours`' copper in `pcb_data` for one route call
    (with each via's same-net ring in `obstacles`, as an unblock via's, so
    the route drops no via of its own hole-to-hole into it), then take it
    out again; the wrappers below hand it back in the route's result."""
    segs, vias = (_tap_bare_pours(pcb_data, net_id, config) if enabled
                  else ([], []))
    if not (segs or vias):
        yield None
        return
    pcb_data.segments.extend(segs)
    pcb_data.vias.extend(vias)
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb_data)
    rings = []
    coord = GridCoord(config.grid_step)
    try:
        for v in vias:
            cells = inprogress_via_ring_cells(v, net_id, config, coord)
            if not cells:
                continue
            arr = np.array(cells, dtype=np.int32)
            try:
                from obstacle_map import populated_via_rungs
                rungs = tuple(populated_via_rungs(obstacles))
            except ImportError:
                rungs = ()
            obstacles.add_blocked_vias_batch(arr)
            for r in rungs:
                obstacles.add_blocked_vias_rung_batch(r, arr)
            rings.append((arr, rungs))
        yield (segs, vias)
    finally:
        _release_unblock_via_rings(obstacles, rings)
        _remove_copper(pcb_data, segs, vias)


def _net_connected(pcb_data, net_id) -> bool:
    """Whether the fill-aware checker grades the net's pads connected."""
    from check_connected import check_net_connectivity
    try:
        return bool(check_net_connectivity(
            net_id, [s for s in pcb_data.segments if s.net_id == net_id],
            [v for v in pcb_data.vias if v.net_id == net_id],
            pcb_data.pads_by_net.get(net_id, []),
            [z for z in (pcb_data.zones or []) if z.net_id == net_id],
            pcb_data=pcb_data).get('connected'))
    except Exception:                                        # noqa: BLE001
        return False


def _with_tap_copper(result, taps):
    """A route result carrying `_bare_pour_taps`' copper, which it ships
    with; a failed or empty result ships none of it."""
    if not taps or not isinstance(result, dict) or result.get('failed'):
        return result
    segs, vias = taps
    result['new_segments'] = list(segs) + list(result.get('new_segments') or [])
    result['new_vias'] = list(vias) + list(result.get('new_vias') or [])
    # Phase 3 launches every edge from the main route's copper; the tap is
    # the tapped pad's own island (its component's, as a stub an earlier
    # step laid would be), never the main route's
    result['pour_tap_ids'] = frozenset(map(id, list(segs) + list(vias)))
    return result


def _best_first(cells, copper, sx, sy, r, frag_mm, deep_mm, cell, layer):
    """The launch candidates of one straggler at (sx, sy) in the order of
    (score, x, y, layer), lazily: COPPER, tuples of that form, and the fill
    CELLS (x, y, depth in cells: arrays) no further than `r` off, scored by
    the distance and up to `frag_mm` for lying nearer the fill's edge than
    `deep_mm`.

    A window holds tens of thousands of cells and the caller takes a dozen,
    so the ranking is done on arrays, a stretch at a time, and what is handed
    out is measured and ranked by the scalar arithmetic: an array's square or
    root may differ from the scalar power in the last bit, and two cells as
    far off as each other would then change places. Only what scores clearly
    less than every cell still to come is handed out."""
    import numpy as _np
    x, y, dep = cells
    d2 = (x - sx) ** 2 + (y - sy) ** 2
    near = d2 <= r * r * (1.0 + 1e-12)
    x, y, dep, d2 = x[near], y[near], dep[near], d2[near]
    score = _np.sqrt(d2) + frag_mm * _np.maximum(0.0, 1.0 - dep * cell / deep_mm)
    left = _np.arange(len(x))
    ready, want = list(copper), 64
    while len(left):
        s = score[left]
        if len(left) > want:
            sure = _np.partition(s, want)[want]
            here = s <= sure + 1e-9
        else:
            sure, here = math.inf, _np.ones(len(left), bool)
        for i in left[here].tolist():
            fx, fy = float(x[i]), float(y[i])
            q = (fx - sx) ** 2 + (fy - sy) ** 2
            if q > r * r:
                continue
            frag = max(0.0, 1.0 - float(dep[i]) * cell / deep_mm)
            ready.append((q ** 0.5 + frag_mm * frag, fx, fy, layer))
        left = left[~here]
        ready.sort()
        n = len(ready) if not len(left) else sum(c[0] <= sure for c in ready)
        yield from ready[:n]
        ready, want = ready[n:], want * 8
    yield from sorted(ready)


class _CopperNear:
    """A component's copper cells near a straggler: ``(distance, x, y, layer)``
    of the cells no further than a rung's radius from it. Every region of the
    component asks the same of the same copper for each straggler, so an
    answer is kept; the cells are sifted as an array, those let through
    measured by the scalar arithmetic."""

    def __init__(self, cells):
        import numpy as _np
        self._np = _np
        self.cells = [(fx, fy, k[2]) for k, (fx, fy) in cells.items()]
        self.x = _np.array([c[0] for c in self.cells], dtype=_np.float64)
        self.y = _np.array([c[1] for c in self.cells], dtype=_np.float64)
        self._d2, self._near = {}, {}

    def __call__(self, sx, sy, r):
        got = self._near.get((sx, sy, r))
        if got is None:
            got = []
            if self.cells:
                d2 = self._d2.get((sx, sy))
                if d2 is None:
                    d2 = self._d2[sx, sy] = (self.x - sx) ** 2 + (self.y - sy) ** 2
                for i in self._np.flatnonzero(
                        d2 <= r * r * (1.0 + 1e-12)).tolist():
                    fx, fy, fl = self.cells[i]
                    q = (fx - sx) ** 2 + (fy - sy) ** 2
                    if q <= r * r:
                        got.append((q ** 0.5, fx, fy, fl))
            self._near[sx, sy, r] = got
        return got


@_queries_copper
def _pour_launch_region_cells(pcb_data, net_id, pad_info, pad_components,
                              layer_names, coord, island_cells, config):
    """#544/#562 POUR-LAUNCH ladder v3: per-REGION fill launch cells.

    Every pad-covered fill REGION of this net's zones contributes laddered
    launch cells keyed to the component its covered pads belong to. The
    fill-aware grouping (check_net_connectivity) already unioned those pads
    with their region, so the keying is exact -- no majority vote, no
    cross-region credit: attaching to a region unions you with THAT
    region's component only, and the MST plans the region's own join edge.

    A region no terminal covers is keyed to the component whose copper on
    the zone's layer lies in it (#2020: the tap via `_tap_bare_pours`
    drops beside a pad). A region nothing of the net touches follows the
    zone's own island policy: under island_removal_mode 0 (KiCad's default,
    remove isolated) it is phantom copper -- never a node, never attach
    surface. Modes 1/2 keep them at fill time; their pseudo-terminal
    nodehood is deferred (counted + noted, not offered).

    Per straggler, expanding rungs (1/2.5/6/15 mm); candidates = the
    region's fill cells scored dist + fragility (strait/boundary attach
    pays up to _FRAG_MM; fill deeper than _DEEP_MM is free) plus the
    owning component's existing copper cells (no fragility penalty); first
    rung with any candidate wins, best _NBEST kept.

    A cell's weld point is its fill float, so the converter's sub-cell
    terminal bridge lands ON fill copper -- except on a layer the config
    forbids track on (#1292). The route reaches such a cell only by a via at
    the grid point, whose copper covers the fill point a sub-cell away, so
    the weld point is the grid point and no bridge is drawn: one would be a
    20-56 um track on a layer left out of --layers.

    Returns {component_id: {(gx, gy, layer_idx): (fx, fy)}} for the caller
    to merge into its island-cell map (Phase 1's _island_cells AND Phase
    3's _p3_island_cells -- v2 only fed Phase 1, so the straggler edges
    Phase 3 routes never saw fill targets at all). {} when unavailable.
    """
    import os as _os
    # Same-invocation memo: Phase 1 and Phase 3 call this back-to-back with
    # the IDENTICAL pad_components object (main_result carries it), and every
    # rescue reroute of a big plane net repeats the pair -- the scan is pure
    # in (net, grouping), so keying on (net_id, id(pad_components), #pads)
    # halves the ladder cost per invocation and per reroute. The forbidden
    # layers join the key because they change the weld points, and Phase 3's
    # per-net power config can forbid a layer Phase 1 allowed.
    _forbid = _track_forbidden_layers(config, layer_names)
    # A weld point is where the converter ENDS a track off the grid, so it
    # must clear the board edge as a grid cell would (track_edge_point_test);
    # the width joins both memo keys, since a per-net power config changes it.
    from obstacle_map import track_edge_point_test
    _edge_ok = track_edge_point_test(pcb_data, config)
    _edge_need = round(_edge_ok.need, 6) if _edge_ok else None
    # ...and its terminal copper clears foreign copper (_launch_weld_test).
    _weld_clear = _launch_weld_test(pcb_data, net_id, config, coord,
                                    layer_names, _forbid)
    _mk = (net_id, id(pad_components), len(pad_info), _forbid, _edge_need)
    try:
        from plane_fill_model import get_zone_model
        from plane_fill_model import box_meets_window as _box_meets
        from plane_fragility import _erode_depth
        import numpy as _np
    except Exception:
        return {}
    try:
        _zones = [z for z in (pcb_data.zones or []) if z.net_id == net_id
                  and z.layer in layer_names]
        _models = [get_zone_model(pcb_data, _z) for _z in _zones]
    except Exception as _e:
        print(f"  POUR-LAUNCH unavailable ({_e})")
        return {}
    _memo = getattr(pcb_data, '_pour_launch_memo', None)
    # The memo HOLDS pad_components (id() alone is unsafe: a freed dict's id
    # can be reused by a different grouping -- the memo's strong ref pins it)
    # and the fill models its cells came from: copper other nets laid since
    # rebuilds a model (plane_fill_model._model_is_current), and cells read
    # off the old fill would launch from where KiCad no longer pours.
    if (_memo is not None and _memo[0] == _mk
            and _memo[1] is pad_components
            and len(_memo[3]) == len(_models)
            and all(_a is _b for _a, _b in zip(_memo[3], _models))):
        # A model that did not change can still have had copper laid beside
        # a cell the memo kept (its own net's, or a foreign track outside the
        # zone's layer): test each one again.
        return {_c: {_k: _v for _k, _v in _cm.items()
                     if _weld_clear(_v[0], _v[1], _k[2])}
                for _c, _cm in _memo[2].items()}
    _RUNGS = (1.0, 2.5, 6.0, 15.0)   # mm
    _NBEST = 12
    try:
        _FRAG_MM = env_knobs.POUR_LAUNCH_FRAG
    except ValueError:
        _FRAG_MM = 1.0
    _DEEP_MM = 0.5
    out = {}
    _copper_of = {}
    _bare_kept = 0
    _on_layer = _terminal_layer_test(pcb_data, net_id, layer_names)
    # A fill cell inside a rule area forbidding tracks on its layer fails the
    # weld test whatever else it measures (_launch_weld_test), so it is never
    # kept: dropped from the windows in one call instead of tested one by
    # one -- a pour under such an area held every candidate of every rung.
    _gate = _keepout_gate(pcb_data)
    _banned = getattr(_gate, 'track_banned_at', None)
    try:
        for _z, _m in zip(_zones, _models):
            if _m is None:
                continue
            _li = layer_names.index(_z.layer)
            _ban_here = _banned if _li not in _forbid else None
            # region -> covered terminal indices; a terminal covers a region
            # only on a layer it has copper on (#1777)
            _cov = {}
            for _idx, _info in enumerate(pad_info):
                if not _on_layer(_info, _z.layer):
                    continue
                _c = _m.query_component(_info[3], _info[4])
                if _c and _c > 0:
                    _cov.setdefault(_c, []).append(_idx)
            from collections import Counter as _Ctr
            _keyed = {_lb: _Ctr(pad_components.get(_i, _i)
                                for _i in _idxs).most_common(1)[0][0]
                      for _lb, _idxs in _cov.items()}
            _labels = _m.label_set()
            # A region no terminal covers is still a component's where that
            # component's copper on the zone's layer lies in it (#2020: the
            # via _tap_bare_pours drops beside a pad, which is no terminal).
            if _labels - set(_keyed):
                _by_cu = {}
                for _cid, _cmap in island_cells.items():
                    for _k, (_fx, _fy) in _cmap.items():
                        if _k[2] != _li:
                            continue
                        _c = _m.query_component(_fx, _fy)
                        if _c and _c > 0 and _c not in _keyed:
                            _by_cu.setdefault(_c, _Ctr())[_cid] += 1
                for _lb, _cnt in _by_cu.items():
                    _keyed[_lb] = _cnt.most_common(1)[0][0]
            # bare-region census (island policy; nodehood deferred)
            for _lb in _labels - set(_keyed):
                if getattr(_z, 'island_removal_mode', 0) in (1, 2):
                    _bare_kept += 1
            for _lb, _comp in _keyed.items():
                _cells_out = out.setdefault(_comp, {})
                _copper = _copper_of.get(_comp)
                if _copper is None:
                    _copper = _copper_of[_comp] = _CopperNear(
                        island_cells.get(_comp) or {})
                _stragglers = [(_info[3], _info[4])
                               for _i, _info in enumerate(pad_info)
                               if pad_components.get(_i, _i) != _comp]
                _dc = max(1, int(round(_DEEP_MM / _m.cell)))
                _depth_cache = {}
                # A window that misses this region's box holds none of its
                # cells: nothing to erode, nothing to offer. A pour of many
                # islands asked every straggler's four windows of each one.
                _box = (getattr(_m, 'label_boxes', lambda: None)() or {}).get(_lb)
                for _sx, _sy in _stragglers:
                    _kept = []
                    for _r in _RUNGS:
                        _cu = _copper(_sx, _sy, _r)
                        _none = _np.empty(0)
                        _cells = (_none, _none, _none)
                        _i0 = max(0, int((_sx - _r - _m.x0) / _m.cell) - _dc)
                        _i1 = min(_m.nx, int((_sx + _r - _m.x0) / _m.cell) + 1 + _dc)
                        _j0 = max(0, int((_sy - _r - _m.y0) / _m.cell) - _dc)
                        _j1 = min(_m.ny, int((_sy + _r - _m.y0) / _m.cell) + 1 + _dc)
                        if (_i0 < _i1 and _j0 < _j1
                                and (_box is None
                                     or _box_meets(_box, _i0, _i1, _j0, _j1))):
                            if _box is not None:
                                # no further than the region goes, and one
                                # cell on: what bounds it is then in the
                                # window, so its cells' depths are the same
                                _i0, _i1 = max(_i0, _box[0] - 1), min(_i1, _box[1] + 1)
                                _j0, _j1 = max(_j0, _box[2] - 1), min(_j1, _box[3] + 1)
                            _ck = (_i0, _i1, _j0, _j1)
                            _cells = _depth_cache.get(_ck)
                            if _cells is None:
                                _here = _m.labels[_i0:_i1, _j0:_j1] == _lb
                                _dep = _erode_depth(_here, _dc)
                                # labels is [x, y] (query_component's indexing)
                                _xi, _yi = _np.nonzero(_here)
                                _px = _m.x0 + (_xi + _i0).astype(_np.float64) * _m.cell
                                _py = _m.y0 + (_yi + _j0).astype(_np.float64) * _m.cell
                                _pd = _dep[_xi, _yi].astype(_np.float64)
                                if _ban_here is not None and _xi.size:
                                    _free = ~_ban_here(_z.layer, _px, _py)
                                    _px, _py, _pd = _px[_free], _py[_free], _pd[_free]
                                _cells = _depth_cache[_ck] = (_px, _py, _pd)
                        # A rung counts once a candidate's weld clears the
                        # edge and foreign copper; tested best-first, only
                        # as far as needed.
                        _kept = list(itertools.islice(
                            (_c for _c in _best_first(
                                _cells, _cu, _sx, _sy, _r, _FRAG_MM,
                                _DEEP_MM, _m.cell, _li)
                             if (_c[3] in _forbid or _edge_ok is None
                                 or _edge_ok(_c[1], _c[2]))
                             and _weld_clear(_c[1], _c[2], _c[3])), _NBEST))
                        if _kept:
                            break
                    for _sc, _fx, _fy, _fl in _kept:
                        _g = coord.to_grid(_fx, _fy)
                        _k = (_g[0], _g[1], _fl)
                        if _k not in _cells_out:
                            _cells_out[_k] = (coord.to_float(_g[0], _g[1])
                                              if _fl in _forbid
                                              else (_fx, _fy))
    except Exception as _e:
        print(f"  POUR-LAUNCH unavailable ({_e})")
        return {}
    if _bare_kept:
        print(f"  POUR-LAUNCH: {_bare_kept} bare fill region(s) kept by the "
              f"zone island policy are not yet nodes (deferred)")
    pcb_data._pour_launch_memo = (_mk, pad_components, out, _models)
    return out


@_queries_copper
def _pour_launch_pair_anchors(pcb_data, net_id, sources, targets,
                              layer_names, coord, config, bounds=None):
    """#544: fill anchors for the 2-group endpoint path.

    The endpoint deriver is fill-blind: a route to a pad that already sits
    on this net's pour crosses the whole span even though reaching the
    pour's fill ANYWHERE would connect it. Offer laddered cells of the FAR
    side's fill regions as extra terminal rows for the near side,
    region-honest like the multipoint ladder: a region is offered only when
    a far-side terminal provably touches it, probed exactly like the
    fill-aware checker (query_component at the terminal float, size = the
    pad's copper for pad rows -- a thermal-relieved pad's centre cell is
    eroded but its spokes within the radius prove contact -- else the track
    width for stub rows). Each anchor row carries the fill cell's own float
    as its weld point, so the terminal bridge the converter draws is
    sub-cell and lands ON fill copper -- never the any-angle slash back to
    the distant pad that the multipoint owner map exists to prevent. On a
    layer the config forbids track on, the row carries the grid point
    instead and no bridge is drawn (#1292, see _pour_launch_region_cells).

    When both sides carry regions, a route may weld anchor to anchor: a
    short region-to-region joint connecting the pads through their pours.

    Returns (extra_source_rows, extra_target_rows) in the get_net_endpoints
    row shape (gx, gy, layer_idx, fx, fy). ([], []) when there are no
    zones, or unavailable.
    """
    import os as _os
    try:
        from plane_fill_model import get_zone_model
        from plane_fragility import _erode_depth
        import numpy as _np
    except Exception:
        return [], []
    _zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
              if z.net_id == net_id and z.layer in layer_names]
    if not _zones:
        return [], []
    _RUNGS = (1.0, 2.5, 6.0, 15.0)   # mm, same ladder as the multipoint side
    _NBEST = 12
    try:
        _FRAG_MM = env_knobs.POUR_LAUNCH_FRAG
    except ValueError:
        _FRAG_MM = 1.0
    _DEEP_MM = 0.5
    _models = []
    for _z in _zones:
        try:
            _models.append(get_zone_model(pcb_data, _z))
        except Exception:
            _models.append(None)
    if not any(_m is not None for _m in _models):
        return [], []
    _net_pads = pcb_data.pads_by_net.get(net_id, [])
    _forbid = _track_forbidden_layers(config, layer_names)
    # A weld ends a track off the grid: it clears the edge as a cell would
    # (see _pour_launch_region_cells).
    from obstacle_map import track_edge_point_test
    _edge_ok = track_edge_point_test(pcb_data, config)
    # ...and its terminal copper clears foreign copper (_launch_weld_test).
    _clear_ok = _launch_weld_test(pcb_data, net_id, config, coord,
                                  layer_names, _forbid)

    def _weld_ok(c):
        return ((c[3] in _forbid or _edge_ok is None or _edge_ok(c[1], c[2]))
                and _clear_ok(c[1], c[2], c[3]))

    def _probe_size(fx, fy):
        for _p in _net_pads:
            if abs(_p.global_x - fx) < 0.01 and abs(_p.global_y - fy) < 0.01:
                return max(_p.size_x, _p.size_y)
        return config.track_width

    _on_layer = _terminal_layer_test(pcb_data, net_id, layer_names)

    def _regions(rows):
        got = set()
        for _zi, _m in enumerate(_models):
            if _m is None:
                continue
            for _row in rows:
                # only on a layer the terminal has copper on (#1777)
                if not _on_layer(_row, _zones[_zi].layer):
                    continue
                _c = _m.query_component(_row[3], _row[4],
                                        size=_probe_size(_row[3], _row[4]))
                if _c and _c > 0:
                    got.add((_zi, _c))
        return got

    def _scan(near_rows, far_regions, taken):
        if not far_regions or not near_rows:
            return []
        _cx = sum(r[3] for r in near_rows) / len(near_rows)
        _cy = sum(r[4] for r in near_rows) / len(near_rows)
        _found = []
        for _r in _RUNGS:
            for _zi, _lb in far_regions:
                _m = _models[_zi]
                if _m is None:
                    continue
                _li = layer_names.index(_zones[_zi].layer)
                _dc = max(1, int(round(_DEEP_MM / _m.cell)))
                _i0 = max(0, int((_cx - _r - _m.x0) / _m.cell) - _dc)
                _i1 = min(_m.nx, int((_cx + _r - _m.x0) / _m.cell) + 1 + _dc)
                _j0 = max(0, int((_cy - _r - _m.y0) / _m.cell) - _dc)
                _j1 = min(_m.ny, int((_cy + _r - _m.y0) / _m.cell) + 1 + _dc)
                if _i0 >= _i1 or _j0 >= _j1:
                    continue
                _win = _m.labels[_i0:_i1, _j0:_j1]
                _mask = _win == _lb
                if not _mask.any():
                    continue
                _dep = _erode_depth(_mask, _dc)
                # labels is [x, y] (query_component's indexing)
                _xi, _yi = _np.nonzero(_mask)
                for _a, _b in zip(_xi, _yi):
                    _fx = _m.x0 + float(_a + _i0) * _m.cell
                    _fy = _m.y0 + float(_b + _j0) * _m.cell
                    _d2 = (_fx - _cx) ** 2 + (_fy - _cy) ** 2
                    if _d2 > _r * _r:
                        continue
                    _dmm = float(_dep[_a, _b]) * _m.cell
                    _frag = max(0.0, 1.0 - _dmm / _DEEP_MM)
                    _found.append((_d2 ** 0.5 + _FRAG_MM * _frag,
                                   _fx, _fy, _li))
            _found.sort()
            if any(_weld_ok(_c) for _c in _found):
                break
        _out = []
        for _c in _found:
            if not _weld_ok(_c):
                continue
            _sc, _fx, _fy, _li = _c
            _g = coord.to_grid(_fx, _fy)
            _k = (_g[0], _g[1], _li)
            if _k in taken:
                continue
            if bounds is not None and not (
                    bounds[0] <= _g[0] <= bounds[2]
                    and bounds[1] <= _g[1] <= bounds[3]):
                continue
            taken.add(_k)
            if _li in _forbid:
                _fx, _fy = coord.to_float(_g[0], _g[1])
            _out.append((_g[0], _g[1], _li, _fx, _fy))
            if len(_out) >= _NBEST:
                break
        return _out

    try:
        _src_regions = _regions(sources)
        _tgt_regions = _regions(targets)
        _taken = set((r[0], r[1], r[2]) for r in sources)
        _taken.update((r[0], r[1], r[2]) for r in targets)
        _extra_t = _scan(sources, _tgt_regions, _taken)
        _extra_s = _scan(targets, _src_regions, _taken)
        return _extra_s, _extra_t
    except Exception as _e:
        print(f"  POUR-LAUNCH pair anchors unavailable ({_e})")
        return [], []


def _noncurrent_terminals(pcb_data, net_id, config, pad_info):
    """{pad_info index: why} for the terminals of a WIDE power net (one
    asked wider than the layer's routing width) that carry no current, by
    the power analysis the analyze-power-nets skill uses
    (power_paths.pads_without_current: the recorded classification over the
    automatic one; when unsure a pad carries current). {} for any other net,
    and for a terminal that is no footprint pad (a stub's free end)."""
    widths = getattr(config, 'power_net_widths', None) or {}
    if net_id not in widths or net_id not in pcb_data.nets:
        return {}
    layer = config.layers[0]
    if config.get_net_track_width(net_id, layer) <= config.get_track_width(layer) + 1e-9:
        return {}
    try:
        from power_paths import pads_without_current
        asked = [pcb_data.nets[n].name for n in widths if n in pcb_data.nets]
        name = pcb_data.nets[net_id].name
        judged = pads_without_current(pcb_data, asked, asked).get(name) or {}
    except Exception as e:                                       # noqa: BLE001
        print(f"  (power analysis skipped for {net_id}: {type(e).__name__}: {e})")
        return {}
    out = {}
    for i, info in enumerate(pad_info):
        p = info[5] if len(info) > 5 else None
        ref = getattr(p, 'component_ref', None)
        if ref is None:
            continue
        why = judged.get((ref, getattr(p, 'pad_number', None)))
        if why is not None:
            out[i] = why
    return out


def _branch_config(config, net_id):
    """``config`` with ``net_id`` out of the power widths: a branch of a
    power net to a pad that carries no current routes at the net's own
    default width (its class's, else the layer's), not the power width."""
    widths = dict(getattr(config, 'power_net_widths', None) or {})
    if net_id not in widths:
        return config
    widths.pop(net_id)
    return replace(config, power_net_widths=widths)


def _select_multipoint_main_edge(pcb_data, pad_info, pad_components,
                                 mst_edges):
    """Pick which MST edge Phase 1 routes NOW; the rest defer to Phase 3.

    Phase 3 runs after every other net's main route, so the deferred
    terminals route into whatever copper the neighbors left -- WHICH edge
    goes first decides which terminal still has open ground around it.
    Longest-first is the default. KICAD_MULTIPOINT_DENSE_FIRST=1
    (experimental): edges landing on a fanned-out high-density package
    (BGA/QFN/QFP) go first -- left for later, the ball's tap waits until its
    neighbours seal the ball field.

    Returns the reordered edge list; element 0 is the main-edge candidate.
    """
    if not mst_edges:
        return mst_edges

    def comp(i):
        return pad_components.get(i, i)

    if env_knobs.MULTIPOINT_DENSE_FIRST:
        dense_refs = _dense_fanout_refs(pcb_data)
        if dense_refs:
            def on_dense(i):
                p = pad_info[i][5] if len(pad_info[i]) > 5 else None
                return (p is not None
                        and getattr(p, 'component_ref', None) in dense_refs)
            dense_edges, other = [], []
            for e in mst_edges:
                (dense_edges if on_dense(e[0]) or on_dense(e[1])
                 else other).append(e)
            if dense_edges and other and mst_edges[0] is not dense_edges[0]:
                print(f"  Dense-first: {len(dense_edges)} MST edge(s) on a"
                      f" fanned-out package promoted ahead of {len(other)}")
            if dense_edges:
                return dense_edges + other

    return mst_edges


def _draw_at_own_via(vias, pcb_data, net_id: int, config, obstacles) -> None:
    """#530 decision 4 for a multipoint net: draw each via it just placed at
    the net's OWN via (config.net_via_sizes) wherever that is legal at the
    net's own via-legality rung.

    A multipoint net is SEARCHED at the run's via, so its paths -- and
    whether it completes -- are what they would be with no class via; only
    the vias change. A via whose cell is legal for the class via is drawn at
    it; the rest keep the run's via and are disclosed as a descent in the
    design_rules ledger. A via another mechanism already sized (an in-pad or
    rung-1 shrink) keeps its size."""
    sizes = getattr(config, 'net_via_sizes', None) or {}
    own = sizes.get(net_id)
    if not own or not vias:
        return
    own = (float(own[0]), float(own[1]))
    if abs(own[0] - config.via_size) < 1e-9 and abs(own[1] - config.via_drill) < 1e-9:
        return
    try:
        from obstacle_cache import rung_for_net
        rung = rung_for_net(config, pcb_data, net_id)
    except Exception:                                          # noqa: BLE001
        return
    if not rung:
        return
    coord = GridCoord(config.grid_step)
    kept = 0
    for v in vias:
        if getattr(v, 'net_id', net_id) != net_id:
            continue
        if abs(v.size - config.via_size) > 1e-9 or abs(v.drill - config.via_drill) > 1e-9:
            continue                      # sized by another mechanism, or already drawn
        gx, gy = coord.to_grid(v.x, v.y)
        if obstacles.is_via_blocked_rung(gx, gy, rung):
            kept += 1
        else:
            v.size, v.drill = own
    if kept:
        from fab_tiers import note_narrowing
        note_narrowing(net_id, 'via_diameter', own[0], config.via_size,
                       'multipoint via kept at the run size', count=kept)


def route_multipoint_main(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                          obstacles: 'GridObstacleMap', *args, **kwargs) -> Optional[dict]:
    """Phase 1 of multi-point routing; see `_route_multipoint_main_impl`.

    Net-filtered keep-outs binding this net are stamped for the
    duration of the route and removed afterwards (`net_keepouts.stamp`), and
    the layers a track ban forbids it are forbidden layers of the route
    (`net_keepouts.config_for_nets`, #1527)."""
    from net_keepouts import stamp as _nk_stamp, config_for_nets
    with _nk_stamp(obstacles, pcb_data, (net_id,), config):
        cfg = config_for_nets(pcb_data, (net_id,), config)
        # #2020: a pour of this net no copper touches gets one tap first
        with _bare_pour_taps(pcb_data, net_id, cfg, obstacles) as taps:
            res = _route_multipoint_main_impl(
                pcb_data, net_id, cfg, obstacles, *args, **kwargs)
        return _with_tap_copper(res, taps)


def _route_multipoint_main_impl(
    pcb_data: PCBData,
    net_id: int,
    config: GridRouteConfig,
    obstacles: 'GridObstacleMap',
    pad_info: List[Tuple],
    state=None,
    _stub_switch_round: bool = False,
    _deferred_main_edges: frozenset = frozenset(),
) -> Optional[dict]:
    """
    Route only the main (longest MST segment) connection of a multi-point net.

    This is Phase 1 of multi-point routing. It computes an MST between all pads
    and routes the longest segment first, creating a clean 2-point route
    suitable for length matching.

    After length matching is applied, call route_multipoint_taps() to
    complete the remaining connections using the remaining MST edges.

    Args:
        pcb_data: PCB data
        net_id: Net ID to route
        config: Grid routing configuration
        obstacles: Pre-built obstacle map
        pad_info: List of (gx, gy, layer_idx, orig_x, orig_y, pad) from get_multipoint_net_pads()

    Returns:
        Routing result dict with:
        - 'new_segments', 'new_vias', 'iterations', 'path_length', 'path'
        - 'is_multipoint': True (flag for Phase 3)
        - 'multipoint_pad_info': Full pad_info list for Phase 3
        - 'routed_pad_indices': Set of indices already routed (the longest MST edge)
        - 'mst_edges': List of (idx_a, idx_b, length) for all MST edges
        Or {'failed': True, 'iterations': N} on failure
    """
    if GridRouter is None:
        print("  GridRouter not available")
        return None

    if len(pad_info) < 3:
        print(f"  Multi-point routing requires 3+ pads, got {len(pad_info)}")
        return None

    coord = GridCoord(config.grid_step)
    layer_names = config.layers

    # Extract pad positions for MST computation
    pad_positions = [(info[3], info[4]) for info in pad_info]  # (orig_x, orig_y)

    # Component-based multipoint (issue #317): group the terminals by the
    # net's EXISTING copper using the authoritative overlap-aware definition
    # (check_net_connectivity -- cap overlap, T-junctions, zones, pad
    # outlines), then span the COMPONENTS with an MST realized by the nearest
    # terminal pair between each pair of components. N components take
    # exactly N-1 routed connections; copper the checker already grades
    # connected is never re-tapped (the old pad-position MST + 0.02mm
    # coincidence filter routed redundant loops between overlap-joined
    # escapes -- butterstick DQ5).
    # Island-wide launch sets: Phase 1 used to launch each edge from
    # TERMINAL cells only (pad centers / stub free ends), so a route needing
    # its own via 0.9mm behind the launch point paid for fresh copper
    # alongside its own stub to physically reach it (WL_SDIO_D1 retraced its
    # In1 escape with a parallel twin to get to the ball via). Seeding each
    # component's launch set with ALL of its copper -- sampled segment points
    # plus the island's vias on every layer, the same machinery Phase 3 taps
    # already use -- lets the route start at the best point of the island
    # (e.g. directly at the via on B.Cu), and the dead-end sweep then retires
    # whatever stub the route no longer uses.
    from connectivity import get_terminal_component_info
    pad_components, _isl_copper, _segs_by_comp, _vias_by_comp = \
        get_terminal_component_info(pcb_data, net_id, pad_info)
    num_components = len(set(pad_components.values()))
    if num_components < len(pad_info):
        print(f"  Existing copper joins {len(pad_info)} terminals into "
              f"{num_components} group(s)")
    if net_id in (getattr(pcb_data, '_zone_blob_fallback_nets', None) or ()):
        # strict view: the grouping above fell back to zone-outline credit
        # for a zone with no fill model (scipy absent / oversize) -- the
        # fragment view for this net is DEGRADED, disclose it.
        print("  (fragment view degraded to zone-outline credit: no fill "
              "model for a zone on this net)")
    # #479 multi-board: never ATTEMPT an MST edge between two board outlines
    # -- no copper can join them (grading exempts them, and
    # filter_already_routed skips the net entirely once each outline is
    # internally connected). Run the component MST per outline so every
    # edge stays on one board; cross-board "links" are simply not edges.
    _outs = getattr(pcb_data.board_info, 'board_outlines', None) or []
    if len(_outs) >= 2:
        from check_connected import point_in_polygon as _pip

        def _oid(_pt):
            for _i, _poly in enumerate(_outs):
                if _pip(_pt[0], _pt[1], _poly):
                    return _i
            return None
        _by_out: Dict = {}
        for _i, _pt in enumerate(pad_positions):
            _by_out.setdefault(_oid(_pt), []).append(_i)
        mst_edges = []
        for _idxs in _by_out.values():
            if len(_idxs) < 2:
                continue
            _sub_pos = [pad_positions[_i] for _i in _idxs]
            _sub_comp = {_j: pad_components.get(_idxs[_j], _idxs[_j])
                         for _j in range(len(_idxs))}
            mst_edges.extend(
                (_idxs[_a], _idxs[_b], _d) for _a, _b, _d in
                compute_component_mst_edges(_sub_pos, _sub_comp))
    else:
        mst_edges = compute_component_mst_edges(pad_positions, pad_components)

    # A wide power net's TRUNK first: the pads that carry current are spanned
    # by their own MST and routed at the net's width; a component whose every
    # pad carries none (a sense input, a divider, a pull-up, an enable) hangs
    # off it as a BRANCH, routed after the trunk at the default width
    # (route_multipoint_taps). Pads judged by the power analysis
    # (_noncurrent_terminals), conservatively.
    _branch_comps = frozenset()
    _noncur = _noncurrent_terminals(pcb_data, net_id, config, pad_info) if mst_edges else {}
    if _noncur:
        _all_c = {pad_components.get(i, i) for i in range(len(pad_info))}
        _cur_c = {pad_components.get(i, i) for i in range(len(pad_info))
                  if i not in _noncur}
        if len(_cur_c) >= 2:
            _branch_comps = frozenset(_all_c - _cur_c)
            _passive = frozenset(_noncur)
            if len(_outs) >= 2:
                mst_edges = []
                for _idxs in _by_out.values():
                    if len(_idxs) < 2:
                        continue
                    _sub_pos = [pad_positions[_i] for _i in _idxs]
                    _sub_comp = {_j: pad_components.get(_idxs[_j], _idxs[_j])
                                 for _j in range(len(_idxs))}
                    mst_edges.extend(
                        (_idxs[_a], _idxs[_b], _d) for _a, _b, _d in
                        compute_component_mst_edges(
                            _sub_pos, _sub_comp, deferred=_branch_comps,
                            passive=frozenset(_j for _j in range(len(_idxs))
                                              if _idxs[_j] in _passive)))
            else:
                mst_edges = compute_component_mst_edges(
                    pad_positions, pad_components, deferred=_branch_comps,
                    passive=_passive)

            def _nm(i):
                p = pad_info[i][5]
                return f"{p.component_ref}.{p.pad_number}"
            _shown = sorted(_noncur.items(), key=lambda kv: _nm(kv[0]))
            print(f"  Power trunk first: {len(_noncur)} pad(s) carry no current"
                  + (f", {len(_branch_comps)} branch(es) at the default width"
                     if _branch_comps else "") + ": "
                  + "; ".join(f"{_nm(i)} ({w})" for i, w in _shown[:4])
                  + (f"; +{len(_shown) - 4} more" if len(_shown) > 4 else ""))

    def _is_branch(e):
        return (pad_components.get(e[0], e[0]) in _branch_comps
                or pad_components.get(e[1], e[1]) in _branch_comps)

    if not mst_edges:
        print(f"  All pads already connected by existing copper - nothing to route")
        return {
            'new_segments': [],
            'new_vias': [],
            'iterations': 0,
            'path_length': 0,
            'path': [],
            'is_multipoint': True,
            'multipoint_pad_info': pad_info,
            'routed_pad_indices': set(range(len(pad_info))),
            'pad_components': pad_components,
            'original_segments': [],
            'mst_edges': [],
            'waypoint_buckets': {},
            'already_connected': True,
            'tap_edges_routed': 0,
            'tap_edges_failed': 0,
            'tap_pads_connected': len(pad_info),
            'tap_pads_total': len(pad_info),
            # #578: the STRICT component count behind this verdict --
            # with the planner on the strict view, an "already connected"
            # return now really means one fragment per outline.
            'strict_fragments': num_components,
        }

    # Launch sets are built only for a net with edges left to route.
    _island_cells = {}
    # Launch cells are read against the map's own blocking (#1546); every
    # attempt below marks its overrides afresh.
    obstacles.clear_source_target_cells()
    for _cid, _segs in _segs_by_comp.items():
        # #545 F9: the island's vias come from the connectivity graph's
        # own membership (vias_by_component), not a rounded-endpoint-key
        # equality match -- which missed a via 5um across a 0.01-rounding
        # bucket boundary (the COINCIDENCE_TOL soft-joint class the
        # checker grades connected) and every via T-tapped into a
        # segment's MIDDLE (stitching vias, prior tap junctions). Those
        # islands' cells existed only on one layer, so the route paid a
        # fresh via to reach copper the island already spans.
        _vs = _vias_by_comp.get(_cid, [])
        _pts = _clear_launch_rows(
            get_all_segment_tap_points(_segs, coord, layer_names, vias=_vs),
            obstacles, coord, pcb_data, net_id, config)
        # Keyed by cell, valued by the OWNER float point of that cell --
        # the conversion below welds the route to the owner of the cell
        # the router actually launched from (Phase 3's tap_point_map
        # contract). Discarding the owners and welding to the terminal
        # anchor drew a 1.5mm any-angle slash from the anchor to a route
        # that started elsewhere on the island (SDC0_CMD, busstop7).
        _island_cells[_cid] = {(p[0], p[1], p[2]): (p[3], p[4])
                               for p in _pts}

    # POUR AS LAUNCH SURFACE, ladder v3: shared per-region builder
    # (_pour_launch_region_cells); Phase 3 merges the same cells into ITS
    # map -- v2 fed only this phase-1 map, so the straggler edges Phase 3
    # routes never saw fill targets.
    _pl_cells = _pour_launch_region_cells(
        pcb_data, net_id, pad_info, pad_components, layer_names, coord,
        _island_cells, config)
    _pl_added = 0
    for _cid, _cmap in _pl_cells.items():
        _cells = _island_cells.setdefault(_cid, {})
        for _k, _v in _cmap.items():
            if _k not in _cells:
                _cells[_k] = _v
                _pl_added += 1
    if _pl_added:
        print(f"  POUR-LAUNCH v3: +{_pl_added} region-laddered target(s) "
              f"across {len(_pl_cells)} component(s) (phase 1)")

    # Sort MST edges by length (longest first), then let the dense-first
    # override pick which edge Phase 1 actually routes now
    # (everything else waits for Phase 3, AFTER all other nets' mains).
    # Tie-break on the pad indices, not on input order. Sorting by length alone
    # is STABLE, so equal-length edges kept whatever order
    # compute_component_mst_edges produced -- which follows pad/segment order,
    # and the GUI and CLI hold copper in different orders. Measured on eth_tap:
    # two edges both 2.10mm, one front picked "pads 0 and 3", the other
    # "pads 3 and 1", and the whole multi-point route diverged from there.
    # Pad indices are a stable geometric identity here (pads_by_net order is
    # verified identical across fronts), so this is deterministic without
    # changing which edge wins on length.
    # (a wide power net's trunk edges first, its branches after: _is_branch)
    mst_edges = sorted(mst_edges, key=lambda e: (_is_branch(e), -e[2], e[0], e[1]))
    _edges_before = list(mst_edges)
    mst_edges = _select_multipoint_main_edge(pcb_data, pad_info,
                                             pad_components, mst_edges)
    # A main edge whose terminal copper overlapped foreign copper on an earlier
    # pass goes to the back, not away: Phase 1 tries the next edge first and
    # Phase 3 still routes this one as a tap.
    _selected_front = mst_edges[0] if mst_edges else None
    if _deferred_main_edges:
        mst_edges = ([e for e in mst_edges if (e[0], e[1]) not in _deferred_main_edges]
                     + [e for e in mst_edges if (e[0], e[1]) in _deferred_main_edges])
    # Net-story note: how the main edge was chosen (longest-first default,
    # dense-first reorder, or the
    # terminal gate deferring the edge that would have gone first).
    if mst_edges and _edges_before and mst_edges[0] != _edges_before[0]:
        _sel_note = {'mode': ('terminal-gate-deferred'
                              if mst_edges[0] != _selected_front
                              else 'dense-first'),
                     'main_edge': list(mst_edges[0][:2]),
                     'displaced_longest': list(_edges_before[0][:2])}
    else:
        _sel_note = {'mode': 'longest-first',
                     'main_edge': list(mst_edges[0][:2]) if mst_edges else None}
    if _deferred_main_edges:
        _sel_note['deferred_by_terminal_gate'] = sorted(
            list(e) for e in _deferred_main_edges)

    # Distribute guide-corridor waypoints across the MST edges: each waypoint
    # steers the edge it's nearest to, so the net follows the drawn line across
    # its whole topology, not just one edge (issue #7). Buckets are passed to the
    # main edge here and to the tap edges in route_multipoint_taps.
    pad_grid = [(info[0], info[1]) for info in pad_info]
    waypoint_buckets = assign_waypoints_to_mst_edges(
        getattr(config, 'corridor_waypoints', None) or [], pad_grid, mst_edges)

    # Get stub free ends for proximity zone checking
    free_end_sources, free_end_targets, _ = get_net_endpoints(pcb_data, net_id, config, use_stub_free_ends=True)
    # Fallback to the net's pad grid positions when there are no stub free ends
    # (a multipoint net with no prior copper, e.g. a fresh all-pad power net).
    # The old code referenced undefined locals `sources`/`targets` here, which
    # crashed route_multipoint_main with UnboundLocalError on exactly those
    # nets (stress test: confirmed on 5+ boards). pad_info rows are
    # (gx, gy, layer_idx, orig_x, orig_y, endpoint_obj).
    pad_prox = [(info[0], info[1], info[2]) for info in pad_info]
    if free_end_sources:
        prox_check_sources = [(s[0], s[1], s[2]) for s in free_end_sources]
    else:
        prox_check_sources = pad_prox
    if free_end_targets:
        prox_check_targets = [(t[0], t[1], t[2]) for t in free_end_targets]
    else:
        prox_check_targets = pad_prox

    # Calculate vertical attraction parameters
    attraction_radius_grid = coord.to_grid_dist(config.vertical_attraction_radius) if config.vertical_attraction_radius > 0 else 0
    attraction_bonus = config.cell_cost(config.vertical_attraction_cost) if config.vertical_attraction_cost > 0 else 0

    # Check which proximity zones the stub free ends are in for precise heuristic estimate
    src_in_stub = any(obstacles.get_stub_proximity_cost(gx, gy) > 0 for gx, gy, _ in prox_check_sources)
    src_in_bga = any(obstacles.is_in_bga_proximity(gx, gy) for gx, gy, _ in prox_check_sources)
    tgt_in_stub = any(obstacles.get_stub_proximity_cost(gx, gy) > 0 for gx, gy, _ in prox_check_targets)
    tgt_in_bga = any(obstacles.is_in_bga_proximity(gx, gy) for gx, gy, _ in prox_check_targets)
    prox_h_cost = config.get_proximity_heuristic_for_zones(src_in_stub, src_in_bga, tgt_in_stub, tgt_in_bga)
    if config.verbose:
        zones = []
        if src_in_stub: zones.append("src:stub")
        if src_in_bga: zones.append("src:bga")
        if tgt_in_stub: zones.append("tgt:stub")
        if tgt_in_bga: zones.append("tgt:bga")
        print(f"  proximity_heuristic_cost={prox_h_cost} zones=[{', '.join(zones) if zones else 'none'}]")

    # Route farthest pair with probe routing (same as single-ended)
    router = GridRouter(via_cost=config.via_cost_units(), h_weight=config.heuristic_weight,
                        turn_cost=config.turn_cost, via_proximity_cost=config.via_proximity_cost_int(),
                        vertical_attraction_radius=attraction_radius_grid,
                        vertical_attraction_bonus=attraction_bonus,
                        layer_costs=config.get_layer_costs(),
                        proximity_heuristic_cost=prox_h_cost,
                        layer_direction_preferences=config.get_layer_direction_preferences(),
                        direction_preference_cost=config.direction_preference_cost)

    # Per-layer fractional track margins (#156): exact extra half-width over
    # the stamps' reserve, no ceil, no +1 (see track_margins_for_net).
    track_margin = config.track_margins_for_net(net_id)

    # Route the main edge: try MST edges longest-first until one routes.
    # Issue #101: one boxed pad must not abandon the whole net - the old code
    # gave up entirely when the single longest edge failed, zeroing 55-pad
    # power nets whose other 54 pads had clear connections. A failed edge now
    # falls through to the next candidate; Phase 3 later handles every
    # remaining edge individually with honest failed-pad reporting.
    # (the main edge is a trunk edge while the net has one)
    max_main_attempts = min(sum(1 for e in mst_edges if not _is_branch(e))
                            or len(mst_edges), 8)
    path = None
    total_iterations = 0
    cumulative_iterations = 0
    last_failure = None
    routed_edge_pos = None
    for attempt in range(max_main_attempts):
        idx_a, idx_b, edge_len = mst_edges[attempt]
        if attempt:
            label = f"retrying with next MST edge ({attempt + 1}/{max_main_attempts})"
        elif _deferred_main_edges:
            label = (f"routing the next MST edge ({len(_deferred_main_edges)} "
                     f"deferred by the terminal gate)")
        else:
            label = "routing longest MST edge"
        print(f"  Multi-point net Phase 1: {label} (pads {idx_a} and {idx_b}, length={edge_len:.2f}mm)")

        # Build source/target for this pad pair
        pad_a = pad_info[idx_a]
        pad_b = pad_info[idx_b]

        # For through-hole pads, create sources/targets on ALL layers (router
        # can reach any layer) - avoids unnecessary vias
        pad_a_obj = pad_a[5] if len(pad_a) > 5 else None
        pad_b_obj = pad_b[5] if len(pad_b) > 5 else None

        _rows_a, _rows_b = (_terminal_rows(p, obstacles, coord, pcb_data, net_id, config) for p in (pad_a, pad_b))
        sources, targets = ([r[:3] for r in rows] for rows in (_rows_a, _rows_b))       # (gx, gy, layer_idx)

        # Island-wide launch: every cell of each endpoint's copper island is
        # a legal start/land (its stubs, trunks, and vias on all layers) --
        # the route begins at the island's best point instead of paying
        # duplicate copper to walk back to its own via.
        _isl = _island_cells.get(pad_components.get(idx_a, idx_a))
        if _isl:
            sources = list({*sources, *_isl})
        _isl = _island_cells.get(pad_components.get(idx_b, idx_b))
        if _isl:
            targets = list({*targets, *_isl})

        # #479: a pad centre hard-blocked on every candidate layer (foreign
        # stabilizer-NPTH keep-out over the pad) cannot take the first step;
        # seed the pad's free on-copper cells as extra terminals.
        _pre = set(sources) | set(targets)
        sources = _augment_all_blocked_pad_side(sources, pad_a_obj, config,
                                                obstacles, pcb_data, net_id)
        targets = _augment_all_blocked_pad_side(targets, pad_b_obj, config,
                                                obstacles, pcb_data, net_id)
        # the seeded cells weld to their own grid point (below, #1777), as do
        # those beside a via's middle (_off_near_middles)
        _seeded = (set(sources) | set(targets)) - _pre | {
            r[:3] for p, rows in ((pad_a, _rows_a), (pad_b, _rows_b)) for r in rows if r[3:5] != tuple(p[3:5])}

        # Mark source/target cells -- THIS attempt's only. An override lets
        # the A* enter a cell another net's clearance blocks, so it belongs to
        # the endpoints it was made for; left on the map it is a hole a later
        # attempt can route THROUGH, as interior copper the terminal neck and
        # short check never examine (_SCOPE_OVERRIDES_NOTE).
        obstacles.clear_source_target_cells()
        for gx, gy, layer in sources + targets:
            obstacles.add_source_target_cell(gx, gy, layer)

        # Use probe routing helper, steered through this edge's bucket of
        # corridor waypoints (tap edges follow their own buckets later).
        (path, total_iterations, forward_blocked, backward_blocked, reversed_path,
         fwd_iters, bwd_iters, necked_down, uniform_width, main_unblock_vias,
         main_unblock_segments) = _route_with_via_unblock(
            router, obstacles, config, sources, targets, track_margin,
            pcb_data, net_id, print_prefix="  ", direction_labels=("forward", "backward"),
            waypoints=waypoint_buckets.get(frozenset((idx_a, idx_b)), [])
        )
        cumulative_iterations += total_iterations

        if path is not None:
            routed_edge_pos = attempt
            break

        print(f"  Phase 1 edge (pads {idx_a},{idx_b}) failed after {total_iterations} iterations"
              + (" - trying next MST edge" if attempt + 1 < max_main_attempts else ""))
        last_failure = {
            'failed': True,
            'blocked_cells_forward': forward_blocked,
            'blocked_cells_backward': backward_blocked,
            'iterations_forward': fwd_iters,
            'iterations_backward': bwd_iters,
        }

    if path is None and state is not None and not _stub_switch_round:
        # Stub layer switch retry for the main edge (for a net with a lane,
        # the edge that SPANS it -- the leg that must route first) when a
        # terminal's escape stub is walled in on its own layer. Move the
        # stubs at the first edges' endpoints to an open layer (the pad via
        # sizes itself down the fab ladder) and re-run Phase 1 once on
        # freshly-derived terminals. Kept only when the retry routes real
        # main copper; reverted exactly otherwise.
        from stub_layer_switching import (switch_boxed_stub_near,
                                          revert_stub_layer_switch)
        from connectivity import get_multipoint_net_pads
        switched = []
        seen_xy = set()
        moved_tips = set()
        for (ia, ib, _elen) in mst_edges[:2]:
            for idx in (ia, ib):
                x, y = pad_info[idx][3], pad_info[idx][4]
                key = (round(x, 2), round(y, 2))
                if key in seen_xy:
                    continue
                seen_xy.add(key)
                sw = switch_boxed_stub_near(pcb_data, net_id, config, x, y,
                                            moved_tips=moved_tips)
                if sw is not None:
                    switched.append(sw)
        if switched:
            new_pad_info = get_multipoint_net_pads(pcb_data, net_id, config)
            retry = None
            if new_pad_info:
                retry = route_multipoint_main(
                    pcb_data, net_id, config, obstacles, new_pad_info,
                    state=state,
                    _stub_switch_round=True)
            if retry and not retry.get('failed') and retry.get('path'):
                print(f"  MULTIPOINT STUB SWITCH: main edge routed after "
                      f"moving {len(switched)} stub(s)")
                for _mods, _vias, _f, _d in switched:
                    state.all_segment_modifications.extend(_mods)
                    state.all_swap_vias.extend(_vias)
                retry['iterations'] = retry.get('iterations', 0) + cumulative_iterations
                return retry
            for _mods, _vias, _f, _d in reversed(switched):
                revert_stub_layer_switch(pcb_data, _mods, _vias)

    if path is None:
        # #348 (ottercast RESETn): every main-edge attempt launches from PAD
        # cells, so a terminal boxed in by static obstacles fails Phase 1
        # outright even when its ISLAND has open copper (a free inner-layer
        # stub end) a human routes from in seconds. When existing copper
        # already joins terminals into fewer groups, don't fail the net:
        # hand Phase 3 a synthetic empty main result rooted at the LARGEST
        # copper-joined component -- its tap loop seeds sources from the
        # island's copper (get_all_segment_tap_points over the existing base
        # copper, see route_multipoint_taps) and has the orphan-pad fallback.
        _has_copper = any(s.net_id == net_id for s in pcb_data.segments) or \
            any(v.net_id == net_id for v in pcb_data.vias)
        if _has_copper:
            # Base = the component whose island carries the most existing
            # copper (RESETn: three 1-terminal components, each its own
            # island -- terminal count can't break the tie, copper can).
            # Stub terminals resolve inside the helper.
            from connectivity import get_terminal_component_info
            _comps, _copper, _, _ = get_terminal_component_info(
                pcb_data, net_id, pad_info)
            # Tie-break geometrically: equal-copper components fell back to
            # the first pad index, i.e. to pad walk order.
            _best = max(range(len(pad_info)),
                        key=lambda i: (_copper.get(_comps.get(i), 0),
                                       -pad_info[i][0], -pad_info[i][1]))
            _best_copper = _copper.get(_comps.get(_best), 0)
            _base_comp = _comps.get(_best)
            _base_idx = [i for i in range(len(pad_info))
                         if _comps.get(i) == _base_comp]
            if _base_idx and mst_edges and _best_copper > 0:
                print(f"  Phase 1 exhausted from the pads; deferring "
                      f"{len(mst_edges)} edge(s) to Phase 3's island-copper "
                      f"sources (base component: {len(_base_idx)} terminal(s))")
                _dummy = (_base_idx[0], _base_idx[0], 0.0)
                return {
                    'new_segments': [],
                    'new_vias': [],
                    'iterations': cumulative_iterations,
                    'path_length': 0,
                    'path': [],
                    'is_multipoint': True,
                    'multipoint_pad_info': pad_info,
                    'routed_pad_indices': set(_base_idx),
                    'pad_components': pad_components,
                    'original_segments': [],
                    'mst_edges': [_dummy] + mst_edges,
                    'branch_comps': _branch_comps,
                    'edge_selection_note': _sel_note,
                    'waypoint_buckets': waypoint_buckets,
                    'phase1_exhausted': True,
                    'tap_edges_routed': 0,
                    'tap_edges_failed': 0,
                }
        print(f"  Failed to route a main edge after {cumulative_iterations} iterations "
              f"({max_main_attempts} edge(s) tried)")
        # Name pre-existing blockers (#103) for MULTIPOINT failures too: the
        # single-ended loop records this event for the reconciliation's rip
        # escalation, but multipoint edge failures never did -- so a custody
        # plane net (GND-class, always multipoint) could not feed the
        # plane-weld escalation round (0804-wave finding).
        if state is not None and last_failure:
            try:
                from routing_diagnostics import preexisting_blocker_hint
                from routing_state import record_net_event as _rne103
                _cells103 = (
                    (last_failure.get('blocked_cells_forward') or [])
                    + (last_failure.get('blocked_cells_backward') or []))
                _h103, _b103 = preexisting_blocker_hint(
                    _cells103, config, pcb_data, net_id,
                    routed_net_ids=state.routed_net_ids, return_names=True)
                if _h103:
                    from routing_diagnostics import condense_hint as _ch
                    _c103 = _ch(_h103)
                    if _c103:
                        print(f"  {_c103}")
                    _rne103(state, net_id, "preexisting_blockers",
                            {"hint": _h103, "blockers": _b103})
            except Exception:
                pass
        failure = dict(last_failure or {'failed': True})
        failure['iterations'] = cumulative_iterations
        return failure

    # Phase 3 assumes mst_edges[0] is the edge Phase 1 routed - move the
    # successful edge to the front when a fallback edge won.
    if routed_edge_pos:
        mst_edges = ([mst_edges[routed_edge_pos]] + mst_edges[:routed_edge_pos]
                     + mst_edges[routed_edge_pos + 1:])
    total_iterations = cumulative_iterations

    # If path was found in reverse direction, swap pad_a/pad_b for segment generation
    if reversed_path:
        pad_a, pad_b = pad_b, pad_a
        idx_a, idx_b = idx_b, idx_a

    # Get through-hole pad positions for this net (layer transitions without via)
    through_hole_positions = get_same_net_through_hole_positions(pcb_data, net_id, config)

    # Convert path to segments/vias. The originals default to the terminal
    # anchors, but with island-wide launch the route may begin/end at ANY
    # cell of the terminal's island -- weld to the owner point of the cell
    # actually used (Phase 3's tap_point_map contract), never across the
    # island back to the anchor.
    _start_orig = (pad_a[3], pad_a[4], layer_names[pad_a[2]])
    _end_orig = (pad_b[3], pad_b[4], layer_names[pad_b[2]])
    if path:
        _own = _island_cells.get(pad_components.get(idx_a, idx_a), {}).get(tuple(path[0]))
        if _own is not None:
            _start_orig = (_own[0], _own[1], layer_names[path[0][2]])
        elif tuple(path[0]) in _seeded:
            # a #479 seeded on-pad cell: its grid point is on the pad's
            # copper, so it welds there -- the bridge back to the pad centre
            # crossed the keep-out that blocked the centre (#1777)
            _start_orig = (*coord.to_float(path[0][0], path[0][1]),
                           layer_names[path[0][2]])
        _own = _island_cells.get(pad_components.get(idx_b, idx_b), {}).get(tuple(path[-1]))
        if _own is not None:
            _end_orig = (_own[0], _own[1], layer_names[path[-1][2]])
        elif tuple(path[-1]) in _seeded:
            _end_orig = (*coord.to_float(path[-1][0], path[-1][1]),
                         layer_names[path[-1][2]])
        if main_unblock_vias:
            _start_orig = _unblock_via_weld(path[0], pad_a[2], main_unblock_vias, main_unblock_segments, coord,
                                            layer_names) or _start_orig
            _end_orig = _unblock_via_weld(path[-1], pad_b[2], main_unblock_vias, main_unblock_segments, coord,
                                          layer_names) or _end_orig
        _start_orig = _weld_point(path[0], _start_orig, pcb_data, net_id, coord, layer_names)
        _end_orig = _weld_point(path[-1], _end_orig, pcb_data, net_id, coord, layer_names)
    # Barrel-in-fill completion (#562), Phase-1 parity with the tap edges.
    path, _fill_end = _trim_after_fill_via(path, coord, layer_names,
                                           pcb_data, net_id)
    if _fill_end is not None:
        _end_orig = _fill_end
    segments, vias = _path_to_segments_vias(
        path, coord, layer_names, net_id, config,
        _start_orig,
        _end_orig,
        through_hole_positions,
        pcb_data
    )
    # Both endpoints are pads: a neck-down necks the start side too.
    segments = _assign_wide_route_widths(
        segments, config, net_id, obstacles, coord, layer_names,
        track_margin, necked_down, uniform_width, neck_start=True, pcb_data=pcb_data)
    # Re-neck terminal grazes AFTER width assignment (#212): the neckdown/uniform
    # passes above rebuild widths and would otherwise restore a grazing terminal leg
    # to base/power width, undoing the graze-neck applied during conversion.
    _hard_p1 = _neck_route_terminal_grazes(segments, path, coord,
                                           _start_orig[:2], _end_orig[:2],
                                           pcb_data, net_id, config)
    # ...and the keep-out backstop (#1777): copper inside a keep-out that
    # forbids it fails the edge the same way.
    _ko_p1 = None if _hard_p1 else _route_keepout_refusal(
        pcb_data, list(segments) + list(main_unblock_segments),
        list(vias) + list(main_unblock_vias))
    if _hard_p1 or _ko_p1:
        # Terminal-bridge SHORT gate (ux pf9): the main edge's terminal copper
        # overlaps a foreign track/via at any width -- fail the edge so the
        # rip/retry ladder finds another approach instead of shipping a short.
        _why, _ships = (_hard_terminal_why(_hard_p1[0]) if _hard_p1
                        else _ko_p1)
        print(f"  {YELLOW}Phase 1 {_why} -- failing the edge rather than "
              f"shipping {_ships}{RESET}")
        # The discarded attempt's #189 unblock copper goes with it: it was
        # COMMITTED to pcb_data already (#803) and no result carries it now,
        # so left there it is never written, yet the retry below reads it as
        # the net's own copper.
        _uncommit_unblock_copper(pcb_data, main_unblock_vias,
                                 main_unblock_segments)
        # #101 holds here too: one overlapping terminal must not abandon the
        # whole net. Defer this edge (keyed as mst_edges holds it, not by the
        # possibly-reversed idx_a/idx_b) and rerun Phase 1 on the next one,
        # under the edge loop's own cap. An already-deferred edge means every
        # other candidate failed first: nothing is left to try.
        _edge = (mst_edges[0][0], mst_edges[0][1])
        _deferred = _deferred_main_edges | {_edge}
        if _edge not in _deferred_main_edges and len(_deferred) < min(len(mst_edges), 8):
            print(f"  Deferring MST edge (pads {_edge[0]},{_edge[1]}) to Phase 3; "
                  f"Phase 1 tries the next edge")
            retry = route_multipoint_main(
                pcb_data, net_id, config, obstacles, pad_info,
                state=state,
                _stub_switch_round=_stub_switch_round,
                _deferred_main_edges=frozenset(_deferred))
            if retry is not None:
                retry['iterations'] = retry.get('iterations', 0) + total_iterations
            return retry
        return {'failed': True, 'iterations': total_iterations}
    # Fab-floor via dropped inside a boxed main-edge pad to unblock it (#189);
    # a #535 off-pad escape ships its pad->via stub alongside.
    vias = list(vias) + main_unblock_vias
    segments = list(segments) + main_unblock_segments

    print(f"  Phase 1 routed in {total_iterations} iterations, {len(segments)} segments")
    _draw_at_own_via(vias, pcb_data, net_id, config, obstacles)

    return {
        'new_segments': segments,
        'new_vias': vias,
        'iterations': total_iterations,
        'path_length': len(path),
        'path': path,
        'is_multipoint': True,
        'multipoint_pad_info': pad_info,
        'routed_pad_indices': {idx_a, idx_b},
        'pad_components': pad_components,  # Zone-connected component for each pad
        # Store main pad positions for Phase 3 tap filtering
        'main_pad_a': (pad_a[3], pad_a[4]),  # (orig_x, orig_y) of first main pad
        'main_pad_b': (pad_b[3], pad_b[4]),  # (orig_x, orig_y) of second main pad
        # Store original segments for identifying meanders in Phase 3
        'original_segments': segments,
        # Store MST edges for Phase 3 (sorted longest first)
        'mst_edges': mst_edges,
        # A wide power net's components that carry no current (Phase 1's
        # labeling): Phase 3 routes their branches at the default width
        'branch_comps': _branch_comps,
        'edge_selection_note': _sel_note,
        # Per-edge guide-corridor waypoint buckets (issue #7), for Phase 3 taps
        'waypoint_buckets': waypoint_buckets,
        # Initial tap stats (Phase 1 connects 2 pads via 1 edge)
        'tap_edges_routed': 1,
        'tap_edges_failed': 0,
        'tap_pads_connected': 2,
        'tap_pads_total': len(pad_info),
    }


def _terminal_row(rows, cell, layer_names, coord):
    """``(orig_x, orig_y, layer)`` of the endpoint row a path end on ``cell``
    welds to, or None: the row lying exactly on the cell's grid point when
    there is one, else the first row on the cell.

    Every row on a cell is copper of the terminal the router reached, so any
    of them is a legal weld -- but `_path_to_segments_vias` lays a connector
    from the grid point to the row's original point. Taking the first row in
    board order welded a route launching from a fanout stub to the off-grid
    end of the segment BEFORE the stub's own grid-snap connector (both snap
    to one cell), re-laying that connector at the route's width on top of the
    existing one (#1556: a 0.0762 and a 0.1 twin over one 23 um span). The
    row on the grid point is the stub tip itself, which needs no connector.
    """
    gx, gy, li = cell[0], cell[1], cell[2]
    first = None
    for r in rows:
        if r[0] == gx and r[1] == gy and r[2] == li:
            if on_grid_point(r[3], r[4], gx, gy, coord):
                return (r[3], r[4], layer_names[li])
            if first is None:
                first = (r[3], r[4], layer_names[li])
    return first


def _off_near_middles(rows, obstacles, coord, pcb_data, net_id, config):
    """The launch rows, those of a via's middle that has no room for a track on their layer led off it.

    A via gives a route every layer to begin or to end on, and the bit of track from its middle to the grid is on no map.
    Another net's copper may stand so near a via of the given board, on one of its layers, that a track at that very middle
    comes inside the clearance, however narrow: the route laid that bit. But the via's ring is copper of the net on every
    layer, and a track may begin on any point of it. So the row starts from the grid point of the ring nearest to the middle
    where a track has room, welded to that point itself: no bit is drawn. A layer whose ring has no such point is no start
    while a layer a track may take has one (its middle or a point of its ring); where none has, its rows stay as they are: what
    is wrong there is the via's place, and no route's to mend.

    Asked of a point offered on several layers, and there of those on which the map closes the row's cell or one beside it (with
    these nine open nothing stands as near as that). The answers are kept while the board's copper and the sizes asked with stand."""
    offered = {}
    for r in rows:
        offered.setdefault((r[3], r[4]), {}).setdefault(r[2], (r[0], r[1]))
    asked = {(x, y, tuple(li for li, (gx, gy) in at.items()
                          if any(obstacles.is_blocked(gx + i, gy + j, li) for i in (-1, 0, 1) for j in (-1, 0, 1)))): at
             for (x, y), at in offered.items() if len(at) > 1}
    if not any(layers for _x, _y, layers in asked):
        return rows
    key = (net_id, coord.grid_step, config.obstacle_clearance(net_id), *(config.get_net_track_width(net_id, name) for name in config.layers),
           *_foreign_seg_base_sig(pcb_data))
    kept = getattr(pcb_data, '_near_middles', None)
    if kept is None or kept[0] != key:
        kept = pcb_data._near_middles = (key, {})
    more = [q for q in asked if q[2] and q not in kept[1]]
    if more:
        kept[1].update(_starts_on_the_rings(more, coord, pcb_data, net_id, config))
    may, led = {i for i, name in enumerate(config.layers) if name in config.routable_layers()}, {}
    for q, at in asked.items():
        near = kept[1].get(q)                            # ({layer with no room at the middle: its start on the ring, or None})
        if near and any(li in may and near.get(li, 1) is not None for li in at):
            led.update({(li, *q[:2]): to for li, to in near.items()})
    if not led:
        return rows
    out, taken = [], {(r[0], r[1], r[2]) for r in rows if (r[2], r[3], r[4]) not in led}
    for r in rows:
        to = led.get((r[2], r[3], r[4]), r)
        if to is r:
            out.append(r)
        elif to is not None and (*to, r[2]) not in taken:
            taken.add((*to, r[2]))
            out.append((*to, r[2], *coord.to_float(*to), *r[5:]))
    return out


@_queries_copper
def _starts_on_the_rings(points, coord, pcb_data, net_id, config):
    """{(x, y, layers) of `points`: {a layer (index) of `layers` on which a track of the net that ends at (x, y), in a via of the
    net, comes inside the clearance of another net's copper or of the board's edge, as narrow as it may be drawn: the grid point
    (gx, gy) nearest to (x, y), in that via's ring, where one that ends there does not -- at the net's width, else at that
    narrowest --, or None}}"""
    from fab_tiers import may_narrow
    from geometry_utils import via_on_layer
    vias = [v for v in pcb_data.vias if v.net_id == net_id]

    def dot(x, y, layer, width):
        return Segment(start_x=x, start_y=y, end_x=x, end_y=y, width=width, layer=layer, net_id=net_id)

    def room(x, y, layer, width):
        return _terminal_short_by(dot(x, y, layer, width), [(x, y)], pcb_data, net_id, config)[0] <= NECK_GRAZE_TOL

    out = {}
    for x, y, layers in points:
        near = out[x, y, layers] = {}
        for li in layers:
            layer = config.layers[li]
            wide = low = config.get_net_track_width(net_id, layer)
            if may_narrow():
                low = min(wide, _neck_floor(config, dot(x, y, layer, wide), _fab_track_floor(pcb_data)))
            if room(x, y, layer, low):
                continue
            ring, mine = set(), [v for v in vias if math.hypot(v.x - x, v.y - y) < v.size / 2.0 and via_on_layer(v, layer)]
            if not mine:
                continue            # (a plated hole under copper its own part draws, an antenna's: its layers are as before)
            for v in mine:
                (cx, cy), k = coord.to_grid(v.x, v.y), int(v.size / 2.0 / coord.grid_step) + 1
                ring.update((math.hypot(px - x, py - y), gx, gy) for gx in range(cx - k, cx + k + 1) for gy in range(cy - k, cy + k + 1)
                            for px, py in (coord.to_float(gx, gy),) if math.hypot(px - v.x, py - v.y) < v.size / 2.0 - 1e-6)
            near[li] = next(((gx, gy) for width in (wide, low) for _d, gx, gy in sorted(ring)
                             if room(*coord.to_float(gx, gy), layer, width)), None)
    return out


def _terminal_rows(terminal, obstacles, coord, pcb_data, net_id, config):
    """A terminal of a net of several pads (an entry of its pad_info: gx, gy, layer_idx, x, y, pad) as launch rows: on its own layer, or on every one
    where its hole or a via at its middle leads to them (_pad_all_layer_reach), from beside a middle with no room (_off_near_middles)."""
    gx, gy, layer_idx, x, y = terminal[:5]
    if not _pad_all_layer_reach(pcb_data, terminal[5] if len(terminal) > 5 else None):
        return [(gx, gy, layer_idx, x, y)]
    return _off_near_middles([(gx, gy, li, x, y) for li in range(len(config.layers))], obstacles, coord, pcb_data, net_id, config)


def _clear_launch_rows(rows, obstacles, coord, pcb_data, net_id, config, bounds=None):
    """Move each launch row whose cell another net's clearance blocks onto
    the nearest FREE grid point of the square around its owner point (#1546).

    A row ``(gx, gy, layer_idx, x, y)`` launches a route from the grid point
    of cell (gx, gy), welded to the owner point (x, y) by a connector. Its
    cell is the NEAREST grid point, which for an off-grid owner -- a stub's
    tip, a sample of an any-angle segment -- can lie toward foreign copper:
    the cell is then blocked, the A* enters it only through the endpoint
    override, and the connector and the first leg land closer to that copper
    than the owner sat (a diff-pair stub continued 0.07 mm from its
    partner). The other corners of the owner's grid square are as close a
    weld; the nearest one the map leaves free is taken. A row with no free
    corner, one already on its grid point, and one whose owner lies on the
    net's own pad (whose terminal the neck and the pad-entry checks own) are
    kept. A corner another row already launches from drops the row: that
    launch is kept with its own owner. Order is kept. With `bounds` (a
    route's grid window) a corner outside it is not a candidate.

    Before that the rows of a via's middle that has no room for a track on
    their layer are led off it (`_off_near_middles`).

    Query the map with no endpoint overrides on it: an overridden cell reads
    free, and its row is then kept as it was.
    """
    if not rows:
        return rows
    rows = _off_near_middles(rows, obstacles, coord, pcb_data, net_id, config)
    own_pads = None
    taken = {(r[0], r[1], r[2]) for r in rows}
    step = coord.grid_step
    out = []
    for r in rows:
        gx, gy, li, ox, oy = r[0], r[1], r[2], r[3], r[4]
        if (on_grid_point(ox, oy, gx, gy, coord)
                or not obstacles.is_blocked(gx, gy, li)):
            out.append(r)
            continue
        if own_pads is None:
            from check_drc import point_to_pad_distance
            own_pads = [p for p in (getattr(pcb_data, 'pads_by_net', None)
                                    or {}).get(net_id, ())
                        if getattr(p, 'pad_type', '') != 'np_thru_hole']
        if any(point_to_pad_distance(ox, oy, p) <= 1e-6 for p in own_pads):
            out.append(r)
            continue
        x0, y0 = math.floor(ox / step), math.floor(oy / step)
        corners = sorted(((cx, cy) for cx in (x0, x0 + 1) for cy in (y0, y0 + 1)
                          if (cx, cy) != (gx, gy)),
                         key=lambda c: (math.hypot(c[0] * step - ox,
                                                   c[1] * step - oy), c))
        for cx, cy in corners:
            if bounds is not None and not (bounds[0] <= cx <= bounds[2]
                                           and bounds[1] <= cy <= bounds[3]):
                continue
            if obstacles.is_blocked(cx, cy, li):
                continue
            if (cx, cy, li) not in taken:
                taken.add((cx, cy, li))
                out.append((cx, cy, li, ox, oy) + tuple(r[5:]))
            break
        else:
            out.append(r)
    return out


def get_all_segment_tap_points(
    segments: List[Segment],
    coord: GridCoord,
    layer_names: List[str],
    vias: List = None
) -> List[Tuple[int, int, int, float, float]]:
    """
    Get all grid points along existing segments and vias as potential tap sources.

    Returns list of (gx, gy, layer_idx, orig_x, orig_y) for each point.
    Points are sampled at grid resolution along each segment; an axial or
    45-degree segment between grid points yields its cells' exact grid
    points (#1291).
    Vias are added on ALL layers (they connect all copper layers).
    Sorted by grid coordinates for deterministic iteration.
    """
    # Use dict keyed by (gx, gy, layer_idx) to deduplicate while keeping original coords
    tap_points = {}  # (gx, gy, layer_idx) -> (orig_x, orig_y)
    layer_map = build_layer_map(layer_names)

    def _offer(key, x, y):
        # First sample to reach a cell owns it -- unless a later one lies
        # exactly on the cell's grid point and the owner does not: the route
        # welds to the owner by a connector from the grid point, so a stub's
        # own grid-snap tip must win over the off-grid end before it, or the
        # tap re-lays that stub's connector on top of it (#1556).
        old = tap_points.get(key)
        if old is not None and not (
                on_grid_point(x, y, key[0], key[1], coord)
                and not on_grid_point(old[0], old[1], key[0], key[1], coord)):
            return
        tap_points[key] = (x, y)

    for seg in segments:
        layer_idx = layer_map.get(seg.layer, 0)

        # Sample points along the segment at grid resolution
        dx = seg.end_x - seg.start_x
        dy = seg.end_y - seg.start_y
        length = (dx*dx + dy*dy) ** 0.5

        if length < 0.001:
            # Point segment
            gx, gy = coord.to_grid(seg.start_x, seg.start_y)
            _offer((gx, gy, layer_idx), seg.start_x, seg.start_y)
        else:
            # #1291: an axial or 45-degree segment between grid points is
            # sampled once per cell it crosses, each sample on its cell's grid
            # point. The length-based count below spaced its samples off grid
            # (every diagonal; an axial span whose float length fell just
            # under a whole number of steps), and a route tapping one welded
            # in through a 35-71 um T stub KiCad reports as track_dangling.
            # Other copper (off grid, any angle) keeps that count unchanged.
            g0 = coord.to_grid(seg.start_x, seg.start_y)
            g1 = coord.to_grid(seg.end_x, seg.end_y)
            gdx, gdy = g1[0] - g0[0], g1[1] - g0[1]
            f0, f1 = coord.to_float(*g0), coord.to_float(*g1)
            if ((gdx == 0 or gdy == 0 or abs(gdx) == abs(gdy))
                    and abs(seg.start_x - f0[0]) <= 1e-6
                    and abs(seg.start_y - f0[1]) <= 1e-6
                    and abs(seg.end_x - f1[0]) <= 1e-6
                    and abs(seg.end_y - f1[1]) <= 1e-6):
                num_steps = max(1, abs(gdx), abs(gdy))
            else:
                num_steps = max(1, int(length / coord.grid_step))
            for i in range(num_steps + 1):
                t = i / num_steps
                x = seg.start_x + t * dx
                y = seg.start_y + t * dy
                gx, gy = coord.to_grid(x, y)
                _offer((gx, gy, layer_idx), x, y)

    # Add vias on ALL layers (vias connect all copper layers)
    if vias:
        for via in vias:
            gx, gy = coord.to_grid(via.x, via.y)
            for layer_idx in range(len(layer_names)):
                _offer((gx, gy, layer_idx), via.x, via.y)

    # Return sorted list for deterministic iteration
    return sorted([(gx, gy, layer_idx, ox, oy)
                   for (gx, gy, layer_idx), (ox, oy) in tap_points.items()])


def _free_via_cells_on_entry(obstacles, pcb_data, net_id: int, config,
                             main_result: dict) -> Optional[List[Tuple[int, int]]]:
    """The free-via cells `obstacles` holds as route_multipoint_taps starts,
    or None when they cannot all be named.

    Free vias are a plain set with no remove, so the only undo is
    clear_free_vias() and re-adding what was there: the entry set must be
    known exactly. A map handed to this call gets its free vias from the net's
    plated holes and existing vias (_add_free_via_positions, at build or
    prepare time) and from its main route's vias, so those cells are probed,
    and the answer is trusted only when they account for EVERY free via the
    map holds (get_stats()[6]). One more -- a leftover of an earlier route on
    the same map -- and the set cannot be put back in place."""
    coord = GridCoord(config.grid_step)
    cand = set()
    for pad in pcb_data.pads_by_net.get(net_id, []):
        if pad.drill and pad.drill > 0:
            cand.add(coord.to_grid(pad.global_x, pad.global_y))
            hx, hy = getattr(pad, 'hole_x', None), getattr(pad, 'hole_y', None)
            if hx is not None and hy is not None:
                cand.add(coord.to_grid(hx, hy))
    for v in pcb_data.vias:
        if v.net_id == net_id:
            cand.add(coord.to_grid(v.x, v.y))
    for v in main_result.get('new_vias') or ():
        cand.add(coord.to_grid(v.x, v.y))
    held = [c for c in sorted(cand) if obstacles.is_free_via(c[0], c[1])]
    return held if len(held) == obstacles.get_stats()[6] else None


def _restore_tap_scaffolding(obstacles,
                             free_vias: Optional[List[Tuple[int, int]]]) -> None:
    """Take route_multipoint_taps' per-route state off `obstacles` (see its
    contract): the overrides, allowed rects and endpoint exemption are
    emptied, the free-via set is put back to `free_vias`. None = the taps
    routed on a scoped copy, which took their free vias with it; the map's
    own are left as they were."""
    obstacles.clear_source_target_cells()
    obstacles.clear_endpoint_exempt()
    obstacles.clear_allowed_cells()
    if free_vias is None:
        return
    if (obstacles.get_stats()[6] != len(free_vias)
            or not all(obstacles.is_free_via(gx, gy) for gx, gy in free_vias)):
        obstacles.clear_free_vias()
        if free_vias:
            obstacles.add_free_vias_batch(free_vias)


def route_multipoint_taps(
    pcb_data: PCBData,
    net_id: int,
    config: GridRouteConfig,
    obstacles: 'GridObstacleMap',
    main_result: dict,
    global_offset: int = 0,
    global_total: int = 0,
    global_failed: int = 0
) -> Optional[dict]:
    """Phase 3 of a multipoint net (_route_multipoint_taps_impl), with a
    contract on the map: nothing the tap edges stamp on `obstacles` for their
    own searches survives the call, on any exit path, so a caller may route
    anything else on it afterwards, or hand it to a second call, and inherit
    nothing.

    The tap edges route on `obstacles` itself. Each stamp comes off again here:
      * the in-progress via rings (#309), in rung 0 and every populated rung:
        removed exactly, cell by cell. They matter most on the PERSISTENT
        working map (reroute_loop's in-place mode), where
        restore_obstacles_inplace removes only its own same-net-via cells;
      * free vias -- every in-progress via (a kept #189 unblock via among
        them). A free via is a zero-cost layer change that also overrides the
        via-blocked veto (router.rs), so one left where no barrel is lets a
        later search drill there through any keep-out. The set is put back to
        what it held on entry;
      * the source/target overrides, the terminal allowed-cell rects (#800)
        and the endpoint exemption: per-route scaffolding that no map builder
        adds (prepare/restore_obstacles_inplace empty them on the working map),
        so they are EMPTY on return;
      * the #908 own-pad lift and the net keep-outs: released.
    Until this, the free vias, the allowed rects and the last edge's overrides
    stayed behind: the Phase-3 stub-switch retry, while it was handed the first
    pass's map, started from that pass's leftovers.

    When the entry free-via set cannot be named (_free_via_cells_on_entry),
    the taps route on a scoped copy instead -- exact by construction, at the
    price of one map clone -- and the map's own free vias are left as they
    were; the scaffolding above is still emptied. The routes themselves are
    the same either way. Measured on glasgow_revC's release chain: 5 of 399
    calls took the copy, each a reroute whose main route had run the #189
    via-in-pad unblock on the same map (an unblock via registered there and
    not committed to pcb_data was a free via no probe here could name;
    _register_unblock_via registers none any more)."""
    ring_cells: list = []
    # Ledger-only (KICAD_OBSTACLE_LEDGER=1): checks the contract above on
    # whatever map this is, which the ref-count ledger cannot (it books only
    # the working map, and only ref-counted cells).
    from obstacle_cache import ledger_scaffold_begin, ledger_scaffold_end
    _audit = ledger_scaffold_begin(obstacles)
    # #908: Phase 3 routes on a map built elsewhere, which had neither
    # prepare's lift nor the single-net bake -- so a footprint's own copper
    # sealed the pad it was drawn around here even when every other path was
    # correct. Idempotent, and released on every exit beside the via rings.
    from routing_context import ensure_own_pad_lift, release_own_pad_lift
    _oplift = ensure_own_pad_lift(obstacles, pcb_data, net_id)
    # #1228: the via rungs the rings reach -- those that already hold copper,
    # snapshotted once so the removal below hits exactly what was stamped.
    # An EMPTY rung (the #568 small rung of a map with no net cache) falls
    # back to rung 0, which carries the rings; stamping the rings into it
    # made them its ONLY entries, and a rung-1 search then saw no foreign
    # copper at all.
    try:
        from obstacle_map import populated_via_rungs
        ring_rungs = tuple(populated_via_rungs(obstacles))
    except ImportError:
        ring_rungs = ()
    free_vias = _free_via_cells_on_entry(obstacles, pcb_data, net_id, config,
                                         main_result)
    result = None
    # Net-filtered keep-outs binding this net, removed on every exit.
    from net_keepouts import stamp as _nk_stamp, config_for_nets
    try:
        with _nk_stamp(obstacles, pcb_data, (net_id,), config):
            # The scoped copy is taken AFTER the lift and the keep-outs: the
            # #977 lift registry is keyed by map, so a copy taken first would
            # be lifted a second time.
            work = obstacles if free_vias is not None else obstacles.clone()
            result = _route_multipoint_taps_impl(
                pcb_data, net_id, config_for_nets(pcb_data, (net_id,), config),
                work, main_result,
                global_offset, global_total, global_failed, ring_cells, ring_rungs)
            return result
    finally:
        release_own_pad_lift(obstacles, net_id, _oplift)
        if ring_cells and free_vias is not None:   # in place (a copy took its rings with it)
            _rc = np.array(ring_cells, dtype=np.int32)
            obstacles.remove_blocked_vias_batch(_rc)
            for _r in ring_rungs:   # the same rungs the rings were stamped into
                obstacles.remove_blocked_vias_rung_batch(_r, _rc)
        _restore_tap_scaffolding(obstacles, free_vias)
        ledger_scaffold_end(_audit, obstacles, pcb_data, net_id, config,
                            result or main_result)


def inprogress_via_ring_cells(v, net_id: int, config: GridRouteConfig,
                              coord: GridCoord) -> List[Tuple[int, int]]:
    """Via-block cells around an IN-PROGRESS via `v` of `net_id` (a via this
    net's main route or an earlier tap edge just placed, not yet in pcb_data),
    so a later edge of the same net cannot drop a second via too close to it.

    The radius is ``obstacle_map.same_net_via_ring_mm``: the larger of the
    copper via-via spacing and the drill hole-to-hole minimum (#1070 -- the
    copper term alone is SMALLER on fine vias: 0.25/0.15, clearance 0.09,
    h2h 0.3 gives 0.34 vs 0.45), measured from the via's TRUE centre, exactly
    (obstacle_map.same_net_via_ring_cells' predicate). The cell its centre
    rounds to is left out so a later edge can still REUSE the barrel."""
    from obstacle_map import same_net_via_ring_mm
    from routing_utils import segment_blocked_cells_array
    own = coord.to_grid(v.x, v.y)
    ring = same_net_via_ring_mm(config, net_id, getattr(v, 'drill', 0.0) or 0.0)
    return [(int(gx), int(gy)) for gx, gy in
            segment_blocked_cells_array(v.x, v.y, v.x, v.y, ring, coord.grid_step)
            if (int(gx), int(gy)) != own]


def _route_multipoint_taps_impl(
    pcb_data: PCBData,
    net_id: int,
    config: GridRouteConfig,
    obstacles: 'GridObstacleMap',
    main_result: dict,
    global_offset: int = 0,
    global_total: int = 0,
    global_failed: int = 0,
    _ring_cells: list = None,
    _ring_rungs: tuple = ()
) -> Optional[dict]:
    """
    Route the remaining MST edges for a multi-point net.

    This is Phase 3 of multi-point routing - called AFTER length matching
    has been applied to the main route. It routes the remaining MST edges
    in order of length (longest first), connecting unrouted pads to the
    growing routed network.

    Args:
        pcb_data: PCB data
        net_id: Net ID to route
        config: Grid routing configuration
        obstacles: Pre-built obstacle map (should include length-matched segments)
        main_result: Result from route_multipoint_main() with meanders applied

    Returns:
        Updated result dict with tap segments/vias added, or None on failure
    """
    if GridRouter is None:
        print("  GridRouter not available")
        return None

    pad_info = main_result['multipoint_pad_info']
    routed_indices = set(main_result['routed_pad_indices'])
    mst_edges = main_result.get('mst_edges', [])
    pad_components = main_result.get('pad_components', {i: i for i in range(len(pad_info))})
    waypoint_buckets = main_result.get('waypoint_buckets', {})  # per-edge corridor waypoints
    # A wide power net's components whose pads carry no current (Phase 1,
    # _noncurrent_terminals): their edges route after the trunk's (the edge
    # list holds them last) at the default width, and a trunk edge never
    # launches from their copper -- the current would then run through it.
    branch_comps = main_result.get('branch_comps') or frozenset()
    branch_cfg = _branch_config(config, net_id) if branch_comps else config
    branch_copper = set()   # id() of the copper this call's branch edges laid

    # Build set of "routed components" - components with at least one explicitly routed pad
    # Pads in zone-connected components are effectively routed if any pad in that component is routed
    routed_components = {pad_components.get(idx, idx) for idx in routed_indices}

    # Get the current segments (which may have meanders from length matching)
    all_segments = list(main_result['new_segments'])
    all_vias = list(main_result.get('new_vias', []))
    # #2020: a pour tap is its pad's island, not the main route (see
    # _with_tap_copper); a ROUTED component's island launches through
    # _p3_island_cells below
    _pour_taps = main_result.get('pour_tap_ids') or frozenset()

    coord = GridCoord(config.grid_step)
    layer_names = config.layers

    # Cells needing NO new via on a layer change: same-net through-hole pads and
    # same-net vias (each already connects all layers). Seeding with the net's
    # current vias (the main edge + pre-existing) and updating it as each tap edge
    # places vias lets a later edge REUSE a via the main edge already dropped at
    # the same cell, instead of stacking a second coincident one (EPHY_TX_N).
    through_hole_positions = set(get_same_net_through_hole_positions(pcb_data, net_id, config))
    from obstacle_map import via_stops_short
    for _v in pcb_data.vias:
        if _v.net_id == net_id and not via_stops_short(_v, pcb_data):
            through_hole_positions.add(coord.to_grid(_v.x, _v.y))

    # In-progress vias (this net's main + earlier tap edges) are NOT yet in
    # pcb_data, so the per-net obstacle clone doesn't know about them. Register
    # each one in the live map so a LATER edge (1) REUSES it as a zero-cost free
    # via when its path lands on the cell, and (2) cannot drop a SECOND via within
    # hole-to-hole of it. Without this, a later branch dropped a via a sub-mm away
    # -- the VTT multipoint junction double-via (hole_to_hole DRC). The ring skips
    # the via's own cell so reuse stays open (sized by inprogress_via_ring_cells).
    # Both are for THIS call's edges only: route_multipoint_taps takes the free
    # vias and the rings off the map again on return.

    def _register_inprogress_via(v):
        vgx, vgy = coord.to_grid(v.x, v.y)
        obstacles.add_free_via(vgx, vgy)
        for cgx, cgy in inprogress_via_ring_cells(v, net_id, config, coord):
            obstacles.add_blocked_via(cgx, cgy)
            # #568/#530 MIRROR: a search at rung r >= 1 trusts ONLY that
            # rung's map for dynamic copper, so without this it could drop a
            # via inside the ring of a via this very net just placed -- a
            # real same-net hole-to-hole violation. Only the rungs that hold
            # copper (the wrapper's snapshot, #1228); the wrapper's finally
            # removes from exactly those (#309).
            for _r in _ring_rungs:
                obstacles.add_blocked_via_rung(_r, cgx, cgy)
            # Ref-counted raw add: the wrapper removes these on exit so they
            # can't leak into a persistent working map (#309).
            if _ring_cells is not None:
                _ring_cells.append((cgx, cgy))

    for _v in all_vias:
        _register_inprogress_via(_v)

    # #545 F1/F2: Phase 3 gets the SAME island machinery Phase 1 has. Tap
    # sources used to be only the copper Phase 1 just created plus the single
    # src_pad cell -- every pre-existing fanout stub, prior-pass partial
    # route and existing via of the routed islands was invisible, so taps
    # re-walked copper that already exists (the WL_SDIO_D1 class; the
    # island-launch fix at Phase 1 was never applied here). Tap TARGETS were
    # one cell on one layer -- a tap landing on an existing island could only
    # hit its representative point. Per-component cell->owner maps, computed
    # once (the same get_all_segment_tap_points machinery Phase 1 uses; vias
    # from the graph's authoritative membership, #545 F9). Sources take only
    # ROUTED components' islands (#189: launching from an unconnected island
    # would join the target to that island and mark it routed while the base
    # stays split); targets take exactly the TARGET pad's own island. This
    # subsumes the old phase-1-exhausted-only seeding (#348) -- the islands
    # are seeded on that branch unconditionally, as before.
    from connectivity import get_terminal_component_info
    _p3_comps, _p3_copper, _p3_segs_by_comp, _p3_vias_by_comp = \
        get_terminal_component_info(pcb_data, net_id, pad_info)
    _p3_island_cells: Dict[int, Dict] = {}
    # Launch cells against the map's own blocking (#1546); each edge below
    # marks its overrides afresh.
    obstacles.clear_source_target_cells()
    for _cid, _segs in _p3_segs_by_comp.items():
        _pts = _clear_launch_rows(
            get_all_segment_tap_points(_segs, coord, layer_names,
                                       vias=_p3_vias_by_comp.get(_cid, [])),
            obstacles, coord, pcb_data, net_id, config)
        # Keyed by cell, valued by the OWNER float point (Phase 3's
        # tap_point_map / end-weld contract: weld to the owner of the cell
        # the router actually used, never to a distant anchor).
        _p3_island_cells[_cid] = {(p[0], p[1], p[2]): (p[3], p[4])
                                  for p in _pts}
    # POUR-LAUNCH ladder v3 (#544/#562): fill-region launch cells, keyed by
    # the SAME component-id space the lookups below use -- which in Phase 3
    # is the FRESH labeling (_p3_comps), NOT Phase 1's pad_components.
    # Component ids are union-find roots over graph point ids, so committing
    # Phase-1 copper rewrites the whole id space; keying these cells with the
    # stale map made them either invisible here (every lookup below goes
    # through _p3_comps) or, on a numeric collision, attached to the WRONG
    # island -- the df55059 class, one function over. Sources union across
    # routed_components as the tree grows (#545 F1), so a joined region's
    # fill becomes launchable for every later edge.
    _pl_cells = _pour_launch_region_cells(
        pcb_data, net_id, pad_info, _p3_comps, layer_names, coord,
        _p3_island_cells, config)
    _pl_added = 0
    for _cid, _cmap in _pl_cells.items():
        _cells = _p3_island_cells.setdefault(_cid, {})
        for _k, _v in _cmap.items():
            if _k not in _cells:
                _cells[_k] = _v
                _pl_added += 1
    if _pl_added:
        print(f"  POUR-LAUNCH v3: +{_pl_added} region-laddered target(s) "
              f"across {len(_pl_cells)} component(s) (phase 3)")
    _p3_use_islands = bool(_p3_island_cells)
    if _p3_use_islands and main_result.get('phase1_exhausted'):
        _n_cells = sum(len(_m) for _c, _m in _p3_island_cells.items())
        print(f"  Seeding tap sources from the base island's existing "
              f"copper ({_n_cells} cell(s) across "
              f"{len(_p3_island_cells)} island(s))")

    # Get remaining MST edges (skip the first one which was routed in Phase 1)
    # MST edges are already sorted longest-first
    remaining_edges = mst_edges[1:] if len(mst_edges) > 1 else []

    if not remaining_edges:
        print(f"  No remaining MST edges to route in Phase 3")
        return main_result

    print(f"  Multi-point net Phase 3: routing {len(remaining_edges)} remaining MST edges (longest first)")

    # Calculate vertical attraction parameters
    attraction_radius_grid = coord.to_grid_dist(config.vertical_attraction_radius) if config.vertical_attraction_radius > 0 else 0
    attraction_bonus = config.cell_cost(config.vertical_attraction_cost) if config.vertical_attraction_cost > 0 else 0

    router = GridRouter(via_cost=config.via_cost_units(), h_weight=config.heuristic_weight,
                        turn_cost=config.turn_cost, via_proximity_cost=config.via_proximity_cost_int(),
                        vertical_attraction_radius=attraction_radius_grid,
                        vertical_attraction_bonus=attraction_bonus,
                        layer_costs=config.get_layer_costs(),
                        proximity_heuristic_cost=0,  # Set per-route below
                        layer_direction_preferences=config.get_layer_direction_preferences(),
                        direction_preference_cost=config.direction_preference_cost)

    # Per-layer fractional track margins (#156): exact extra half-width over
    # the stamps' reserve, no ceil, no +1 (see track_margins_for_net).
    track_margin = config.track_margins_for_net(net_id)
    branch_margin = (branch_cfg.track_margins_for_net(net_id)
                     if branch_cfg is not config else track_margin)

    total_iterations = 0

    # Route remaining MST edges in order (longest first)
    # Each edge connects a routed pad to an unrouted pad
    edges_routed = 0
    failed_edges = set()  # Track edges that failed to route
    from blocking_analysis import Cells
    failed_edge_blocking = {}  # edge_key -> (blocked_cells, tgt_xy, {'fwd','bwd','extra'} dir split)
    fallback_attempted = set()  # Pads attempted directly after their MST edge chain failed
    max_passes = len(remaining_edges) * 2 + len(pad_info)  # Safety limit

    for pass_num in range(max_passes):
        if len(routed_indices) == len(pad_info):
            break  # All pads connected

        # Find an edge that connects routed to unrouted (skip failed edges)
        edge_to_route = None
        for edge in remaining_edges:
            idx_a, idx_b, length = edge
            edge_key = (min(idx_a, idx_b), max(idx_a, idx_b))
            if edge_key in failed_edges:
                continue

            # Check if pad is effectively routed (either explicitly or via zone-connected component)
            a_component = pad_components.get(idx_a, idx_a)
            b_component = pad_components.get(idx_b, idx_b)
            a_routed = idx_a in routed_indices or a_component in routed_components
            b_routed = idx_b in routed_indices or b_component in routed_components

            if a_routed and not b_routed:
                edge_to_route = (idx_a, idx_b, length)  # Route from a to b
                break
            elif b_routed and not a_routed:
                edge_to_route = (idx_b, idx_a, length)  # Route from b to a
                break

        if edge_to_route is None:
            # Fallback: a failed MST edge orphans its entire downstream
            # subtree - those pads' edges are never eligible because their
            # source side never becomes routed. Since tap routing launches
            # from ALL existing copper anyway (the MST edge is only an
            # ordering), attempt each orphaned pad directly once. Even when
            # the attempt fails, its blocked frontier feeds the Phase 3
            # rip-up analysis with the pads' ACTUAL blockers (issues
            # #101/#103: previously a walled-off region produced no frontier
            # data at all, so nothing was ever ripped).
            best = None
            for i in range(len(pad_info)):
                if i in routed_indices or pad_components.get(i, i) in routed_components:
                    continue
                if i in fallback_attempted:
                    continue
                xi, yi = pad_info[i][3], pad_info[i][4]
                for j in routed_indices:
                    d = abs(xi - pad_info[j][3]) + abs(yi - pad_info[j][4])
                    if best is None or d < best[2]:
                        best = (j, i, d)
            if best is not None:
                fallback_attempted.add(best[1])
                edge_to_route = best
                print(f"    Fallback: attempting orphaned pad {best[1]} directly from connected copper")

        if edge_to_route is None:
            # Count effectively unrouted pads (not in routed_indices AND not in a routed component)
            unrouted_pads = sum(1 for i in range(len(pad_info))
                               if i not in routed_indices and pad_components.get(i, i) not in routed_components)
            if unrouted_pads > 0:
                print(f"  {YELLOW}Warning: {unrouted_pads} pad(s) not connected ({len(failed_edges)} MST edge(s) failed){RESET}")
            break

        src_idx, tgt_idx, edge_len = edge_to_route

        src_pad = pad_info[src_idx]
        tgt_pad = pad_info[tgt_idx]
        # A branch to a component that carries no current: the default width
        _branch = pad_components.get(tgt_idx, tgt_idx) in branch_comps
        ecfg = branch_cfg if _branch else config
        emargin = branch_margin if _branch else track_margin

        # Show progress: [current/total] with failure count (global across all nets)
        current_global = global_offset + edges_routed + len(failed_edges) + 1
        total_failed = global_failed + len(failed_edges)
        fail_str = f" ({total_failed} failed)" if total_failed > 0 else ""
        print(f"    [{current_global}/{global_total}]{fail_str} Routing MST edge: pad {src_idx} -> pad {tgt_idx} (length={edge_len:.2f}mm) target=({tgt_pad[3]:.2f}, {tgt_pad[4]:.2f})")

        # Get target pad coordinates
        tgt_x, tgt_y = tgt_pad[3], tgt_pad[4]

        # Get ALL points along existing segments and vias as potential tap sources
        # The router will find the shortest path from ANY of these points
        # Vias are included on ALL layers since they connect all copper layers
        obstacles.clear_source_target_cells()
        all_tap_points = _clear_launch_rows(
            get_all_segment_tap_points(
                [_s for _s in all_segments if id(_s) not in _pour_taps
                 and (_branch or id(_s) not in branch_copper)],
                coord, layer_names,
                vias=[_v for _v in all_vias if id(_v) not in _pour_taps
                      and (_branch or id(_v) not in branch_copper)]),
            obstacles, coord, pcb_data, net_id, ecfg)

        # Always include the designated source pad position as a potential source
        # This is critical for zone-connected pads that have no segments to them yet
        src_x, src_y = src_pad[3], src_pad[4]
        src_gx, src_gy = coord.to_grid(src_x, src_y)
        src_pad_obj = src_pad[5]

        # Build initial tap point map from segment/via tap points
        if all_tap_points:
            sources = [(gx, gy, layer_idx) for gx, gy, layer_idx, _, _ in all_tap_points]
            tap_point_map = {(gx, gy, layer_idx): (ox, oy, layer_names[layer_idx])
                            for gx, gy, layer_idx, ox, oy in all_tap_points}
        else:
            sources = []
            tap_point_map = {}

        # Add source pad position as a valid source (on all layers for
        # through-hole pads and pads with a same-net via at their center)
        for _r in _terminal_rows((src_gx, src_gy, src_pad[2], src_x, src_y, src_pad_obj), obstacles, coord, pcb_data, net_id, ecfg):
            if _r[:3] not in tap_point_map:
                sources.append(_r[:3])
                tap_point_map[_r[:3]] = (_r[3], _r[4], layer_names[_r[2]])

        # #545 F1: every cell of every ROUTED component's existing island is
        # a legal launch (its stubs, trunks, vias on all layers), exactly
        # like Phase 1's island-wide launch. Restricted to routed components
        # (#189). sorted() for GUI/CLI order-independence.
        # The ids MUST come from the same labeling that keys
        # _p3_island_cells: `routed_components` is Phase-1's labeling, and
        # get_terminal_component_info renumbers densely after Phase-1 copper
        # merges pads -- indexing the fresh map with the stale ids collided
        # a routed pad's old singleton label with an UNROUTED island's fresh
        # label, seeding sources on the target's own island. A* then popped
        # a source that was the goal on iteration 1 and credited a
        # zero-length phantom "routed" edge -- the exact #189 violation this
        # branch guards against (test_432 scenario C: 2/0 edges where the
        # truth was 1/1, and on real boards a suppressed failure record).
        if _p3_use_islands:
            for _cid in sorted({_p3_comps.get(i, i) for i in routed_indices}):
                _isl = _p3_island_cells.get(_cid)
                if not _isl:
                    continue
                for _cell, _owner in _isl.items():
                    if _cell not in tap_point_map:
                        sources.append(_cell)
                        tap_point_map[_cell] = (_owner[0], _owner[1],
                                                layer_names[_cell[2]])

        if not sources:
            print(f"      ERROR: No sources available for routing")
            continue

        # Targets on ALL layers for through-hole pads AND pads with a
        # same-net via at their center (the router can land on any layer)
        tgt_gx, tgt_gy = tgt_pad[0], tgt_pad[1]
        tgt_pad_obj = tgt_pad[5]
        _tgt_rows = _terminal_rows(tgt_pad, obstacles, coord, pcb_data, net_id, ecfg)
        targets = [_r[:3] for _r in _tgt_rows]

        # #545 F2: the TARGET pad's whole island is a legal landing -- a tap
        # reaching any cell of the island connects the component (the pad is
        # on it by the graph's own membership). The old single-cell,
        # single-layer target made the rip ladder rip neighbours a better
        # landing set would never have needed. The end-weld below maps a
        # landing cell back to ITS owner point, never the distant pad centre.
        _tgt_isl = {}
        if _p3_use_islands:
            # Same ID-space rule as the source seeding above: look the
            # target's island up through the FRESH labeling, not Phase-1's
            # pad_components (the stale id usually missed entirely, so #545
            # F2 target-island landing silently never worked).
            _tgt_isl = _p3_island_cells.get(
                _p3_comps.get(tgt_idx, tgt_idx), {})
            if _tgt_isl:
                _tset = set(targets)
                for _cell in _tgt_isl:
                    if _cell not in _tset:
                        targets.append(_cell)
                        _tset.add(_cell)

        # (a cell beside a via's middle welds to its own point: _off_near_middles)
        _tgt_isl = {**{_r[:3]: _r[3:5] for _r in _tgt_rows if _r[3:5] != (tgt_x, tgt_y)}, **_tgt_isl}

        # Mark source/target cells -- THIS edge's only (_SCOPE_OVERRIDES_NOTE).
        obstacles.clear_source_target_cells()
        for gx, gy, layer in sources + targets:
            obstacles.add_source_target_cell(gx, gy, layer)

        # Add allowed cells around target to escape blocked areas
        allow_radius = 5
        tgt_gx, tgt_gy = tgt_pad[0], tgt_pad[1]
        obstacles.add_allowed_rect(tgt_gx - allow_radius, tgt_gy - allow_radius,
                                   tgt_gx + allow_radius, tgt_gy + allow_radius)  # #800

        # Check which proximity zones the endpoints are in for precise heuristic estimate
        src_in_stub = any(obstacles.get_stub_proximity_cost(gx, gy) > 0 for gx, gy, _ in sources)
        src_in_bga = any(obstacles.is_in_bga_proximity(gx, gy) for gx, gy, _ in sources)
        tgt_in_stub = any(obstacles.get_stub_proximity_cost(gx, gy) > 0 for gx, gy, _ in targets)
        tgt_in_bga = any(obstacles.is_in_bga_proximity(gx, gy) for gx, gy, _ in targets)
        prox_h_cost = config.get_proximity_heuristic_for_zones(src_in_stub, src_in_bga, tgt_in_stub, tgt_in_bga)
        router.set_proximity_heuristic_cost(prox_h_cost)
        if config.verbose:
            zones = []
            if src_in_stub: zones.append("src:stub")
            if src_in_bga: zones.append("src:bga")
            if tgt_in_stub: zones.append("tgt:stub")
            if tgt_in_bga: zones.append("tgt:bga")
            print(f"      proximity_heuristic_cost={prox_h_cost} zones=[{', '.join(zones) if zones else 'none'}]")

        # Route from ANY tap point to target - router finds shortest path
        # Use probe routing helper to detect stuck directions early
        tap_start_time = time.time()

        _via_conflict_extra = []
        # C5 parity for taps (#424): the tap edge's TARGET pad pays full stub
        # proximity on its final approach cells if a foreign stub sits beside
        # it -- single-ended routes got the endpoint exemption, tap edges
        # never did. Replaced per edge; cleared after the loop.
        obstacles.set_endpoint_exempt(
            [(t[0], t[1]) for t in targets[:8]],
            coord.to_grid_dist(config.track_width + config.clearance))

        # Hold this edge's search diagnostics until its outcome is known:
        # the via-in-pad rescue below often turns a stalled edge into a
        # routed one, and then nothing needs explaining.
        with deferred_diagnostics(config) as _edge_diag:
            (path, tap_iterations, forward_blocked, backward_blocked, reversed_tap_path,
             _, _, necked_down, uniform_width, unblock_vias,
             unblock_segments) = _route_with_via_unblock(
                router, obstacles, ecfg, sources, targets, emargin,
                pcb_data, net_id, print_prefix="      ", direction_labels=("forward", "backward"),
                waypoints=waypoint_buckets.get(frozenset((src_idx, tgt_idx)), []),
                pending_vias=all_vias, pad_sources=False
            )

            if path is None:
                # Multipoint parity rung (#424): the #189 unblock inside the
                # wrapper fires only on the walled-in signature (probe stuck
                # BELOW its limit); a CONGESTION failure burns the full budget
                # and is never offered the via a human would drop (ottercast
                # R86: both pads of a series resistor stranded in the U1 pocket
                # while the net routes fine alone). Place a validated fab-floor
                # via in the target pad UNCONDITIONALLY and retry once at the
                # probe budget; the memoisation cache in _place_shrunk_via_in_pad
                # keeps repeated failures cheap.
                _pad_obj = pad_info[tgt_idx][5] if len(pad_info[tgt_idx]) > 5 else None
                # Real pads only: tap targets can be _EndpointStub pseudo-pads
                # (mid-trace tap points) -- no copper of their own to via into.
                if getattr(_pad_obj, 'component_ref', None) is None:
                    _pad_obj = None
                _r189 = (_place_shrunk_via_in_pad(_pad_obj, obstacles, config,
                                                  pcb_data, net_id, coord, layer_names,
                                                  pending_vias=all_vias or None)
                         if _pad_obj is not None and not getattr(_pad_obj, 'drill', 0)
                         else None)
                if _unblock_debug():
                    _pname = (f"{_pad_obj.component_ref}.{_pad_obj.pad_number}"
                              if _pad_obj is not None else "NO-PAD-OBJ")
                    print(f"      TAP-RESCUE rung: tgt {_pname} -> "
                          f"{'placed' if _r189 else 'DECLINED'}")
                if _r189 is None and _pad_obj is not None:
                    # Rip-integrated terminal access (#424): name the copper the
                    # validator saw and feed it to the rip cascade as synthetic
                    # frontier cells (see _pad_via_conflict_cells).
                    _via_conflict_extra = _pad_via_conflict_cells(
                        pcb_data, _pad_obj, config, coord, layer_names)
                    if _unblock_debug() and _via_conflict_extra:
                        print(f"      TAP-RESCUE rung: {len(_via_conflict_extra)} "
                              f"conflict cell(s) fed to rip attribution")
                if _r189 is not None:
                    _via189, (_vgx, _vgy), _pli, _stub189 = _r189
                    _rings189 = []
                    _register_unblock_via(obstacles, _vgx, _vgy, layer_names,
                                          _via189, net_id, config, coord,
                                          _rings189)
                    _retry_cfg = replace(ecfg, max_iterations=config.max_probe_iterations)
                    _tgts2 = list(targets) + [(_vgx, _vgy, li)
                                              for li in range(len(layer_names))]
                    try:
                        (path, _it2, _fb2, _bb2, reversed_tap_path, _, _,
                         necked_down, uniform_width) = _route_main_connection(
                            router, obstacles, _retry_cfg, sources, _tgts2,
                            emargin, pcb_data, net_id, print_prefix="      ",
                            pad_sources=False)
                    finally:
                        # A kept via gets its lasting ring as this edge's
                        # in-progress via (_register_inprogress_via below).
                        _release_unblock_via_rings(obstacles, _rings189)
                    total_iterations += _it2
                    if path is not None:
                        unblock_vias = list(unblock_vias) + [_via189]
                        unblock_segments = list(unblock_segments) + _stub189
                        # #803: same as the _route_with_via_unblock keep-path --
                        # commit the kept copper to pcb_data NOW. _register_
                        # unblock_via above is purely permissive, and this via is
                        # not in pcb_data until the tap result commits, so until
                        # then it blocks nobody and a foreign track routes
                        # through it. add_route_to_pcb_data dedupes by id()
                        # (#195), so the caller's later commit skips these.
                        if not getattr(config, 'plan_probe', False):
                            _hv = {id(v) for v in pcb_data.vias}
                            if id(_via189) not in _hv:
                                pcb_data.vias.append(_via189)
                            _hs = {id(sg) for sg in pcb_data.segments}
                            for _sg in _stub189:
                                if id(_sg) not in _hs:
                                    pcb_data.segments.append(_sg)
                            pcb_data._copper_epoch = getattr(
                                pcb_data, '_copper_epoch', 0) + 1
                        print(f"      {GREEN}TAP PAD-VIA RESCUE: edge routed after "
                              f"unconditional via-in-pad at "
                              f"{_pad_obj.component_ref}.{_pad_obj.pad_number}{RESET}")

        # If path was found in reverse direction, reverse it so it goes sources -> targets
        if path is not None and reversed_tap_path:
            path = list(reversed(path))

        # Combine blocked cells from both directions for rip-up analysis
        blocked_cells = forward_blocked + backward_blocked

        tap_elapsed = time.time() - tap_start_time
        total_iterations += tap_iterations

        if path is None:
            flush_diagnostics(_edge_diag)
            print(f"      {YELLOW}Failed to route MST edge after {tap_iterations} iterations ({tap_elapsed:.2f}s){RESET}")
            edge_key = (min(src_idx, tgt_idx), max(src_idx, tgt_idx))
            failed_edges.add(edge_key)
            # Store blocking info for potential rip-up analysis; the synthetic
            # via-conflict cells ride along so the cascade can name the
            # pad-hugging copper the frontier never reaches (#424).
            blocked_cells = list(blocked_cells) + _via_conflict_extra
            if blocked_cells:
                # Element 2 keeps the directions SEPARATE (audit #2ii): the
                # backward probe from a walled-in pad drains in dozens of
                # iterations and its frontier is precisely the pocket wall --
                # pooling buried it under the forward flood. The cascade
                # picks the tighter side per edge; 'extra' carries the
                # synthetic via-conflict cells either way.
                failed_edge_blocking[edge_key] = (
                    Cells(blocked_cells), (tgt_x, tgt_y),
                    {'fwd': Cells(forward_blocked), 'bwd': Cells(backward_blocked),
                     'extra': Cells(_via_conflict_extra)})
            continue

        print(f"      Routed in {tap_iterations} iterations ({tap_elapsed:.2f}s)")

        # Get the actual tap point used (first point of path)
        path_start = path[0]  # (gx, gy, layer_idx)
        if path_start in tap_point_map:
            tap_x, tap_y, tap_layer = tap_point_map[path_start]
        else:
            # Fallback: convert grid coords back to original
            tap_x, tap_y = coord.to_float(path_start[0], path_start[1])
            tap_layer = layer_names[path_start[2]]

        # Convert path to segments/vias
        # Use the actual end layer from the path (router may reach through-hole pad on any layer)
        path_end_layer = layer_names[path[-1][2]]
        # #545 F2 end-weld: a path that landed on a cell of the target's
        # island welds to THAT cell's owner float point -- welding an island
        # landing to the pad centre would draw a long any-angle slash to a
        # route that ended elsewhere on the island (the SDC0_CMD class,
        # tap_point_map contract mirrored on the target side).
        if path[-1] in _tgt_isl:
            _ex, _ey = _tgt_isl[path[-1]]
            end_original = (_ex, _ey, path_end_layer)
        else:
            end_original = (_unblock_via_weld(path[-1], tgt_pad[2], unblock_vias, unblock_segments, coord, layer_names)
                            or _weld_point(path[-1], (tgt_x, tgt_y, _tap_target_layer(tgt_pad, layer_names, path_end_layer)),
                                           pcb_data, net_id, coord, layer_names))
        # Barrel-in-fill completion (#562): the edge is done at the first via
        # piercing the landing region -- truncate the tail before emission.
        path, _fill_end = _trim_after_fill_via(path, coord, layer_names,
                                               pcb_data, net_id)
        if _fill_end is not None:
            end_original = _fill_end
            path_end_layer = _fill_end[2]
        segments, vias = _path_to_segments_vias(
            path, coord, layer_names, net_id, ecfg,
            (tap_x, tap_y, tap_layer),  # start_original (actual tap point used)
            end_original,
            through_hole_positions,
            pcb_data
        )
        segments = _assign_wide_route_widths(
            segments, ecfg, net_id, obstacles, coord, layer_names,
            emargin, necked_down, uniform_width, neck_start=False, pcb_data=pcb_data)
        # Re-neck terminal grazes AFTER width assignment (#212): the neckdown/uniform
        # passes rebuild widths and would otherwise restore a grazing terminal leg to
        # base/power width, undoing the graze-neck applied during conversion.
        _hard_tap = _neck_route_terminal_grazes(segments, path, coord,
                                                (tap_x, tap_y), end_original[:2],
                                                pcb_data, net_id, ecfg)
        # ...and the keep-out backstop (#1777), failed the same way.
        _ko_tap = None if _hard_tap else _route_keepout_refusal(
            pcb_data, list(segments) + list(unblock_segments),
            list(vias) + list(unblock_vias))
        if _hard_tap or _ko_tap:
            # Terminal-bridge SHORT gate (ux pf9: GND's tap edge into C61 --
            # the anchor cell was blocked, the A* ended a cell short, and the
            # bridge slashed across SDRAM_A2's In1.Cu trunk; the #157 neck
            # took it to the fab floor and the crossing SHIPPED). Terminal
            # copper overlapping a foreign track/via at any width is a short
            # no neck can fix: fail the edge like an unroutable one so the
            # rip/retry ladder finds another approach.
            _why, _ships = (_hard_terminal_why(_hard_tap[0]) if _hard_tap
                            else _ko_tap)
            print(f"      {YELLOW}{_why} -- failing the MST edge rather than "
                  f"shipping {_ships}{RESET}")
            # The edge's #189 unblock copper (and a pad-via rescue's) goes
            # with it: it is already in pcb_data (#803) and no result will
            # carry it. Left there, the orphan fallback below landed on it as
            # the pad's own via and reported the pad connected while the file
            # had no via there (found reviewing #1273). It leaves no free via
            # behind either (_register_unblock_via registers none): a later
            # edge changes layer on that cell only where the via map allows a
            # via, never through the veto a barrel that is gone would lift.
            _uncommit_unblock_copper(pcb_data, unblock_vias, unblock_segments)
            edge_key = (min(src_idx, tgt_idx), max(src_idx, tgt_idx))
            failed_edges.add(edge_key)
            blocked_cells = list(blocked_cells) + _via_conflict_extra
            if blocked_cells:
                failed_edge_blocking[edge_key] = (
                    Cells(blocked_cells), (tgt_x, tgt_y),
                    {'fwd': Cells(forward_blocked),
                     'bwd': Cells(backward_blocked),
                     'extra': Cells(_via_conflict_extra)})
            continue
        # Any fab-floor via dropped INSIDE the boxed target pad to unblock this
        # edge (issue #189) -- it connects the inner-layer path end to the pad by
        # copper overlap, no extra trace needed. A #535 off-pad escape via
        # instead ships its pad->via stub alongside.
        vias = list(vias) + unblock_vias
        segments = list(segments) + unblock_segments
        # A tap edge that launches from an off-grid tap point an earlier edge
        # already bridged re-emits that edge's endpoint connector (path[0]
        # maps through tap_point_map back to the sampled copper's ORIGINAL
        # float point, and _path_to_segments_vias bridges original->grid
        # again). Emit only copper the net does not already have, so no
        # duplicate coincident segment ships to the output. Runs last, after
        # the width passes above, since the twin key includes seg.width.
        segments = _drop_segments_already_present(segments, all_segments)
        all_segments.extend(segments)
        all_vias.extend(vias)
        if _branch:
            branch_copper.update(id(_x) for _x in list(segments) + list(vias))
        # Make this edge's vias reusable by later edges of the same net, so a
        # later edge changing layers at one of these cells reuses the via, and
        # block a hole-to-hole ring so a later edge can't drop a via beside it.
        for _v in vias:
            through_hole_positions.add(coord.to_grid(_v.x, _v.y))
            _register_inprogress_via(_v)

        # Note: We don't add segments as obstacles since they're the same net
        # and future tap routes can overlap with our own traces

        # Mark target pad as routed and its component as routed
        routed_indices.add(tgt_idx)
        tgt_component = pad_components.get(tgt_idx, tgt_idx)
        routed_components.add(tgt_component)
        remaining_edges = [e for e in remaining_edges if not (
            (e[0] == src_idx and e[1] == tgt_idx) or (e[0] == tgt_idx and e[1] == src_idx)
        )]
        edges_routed += 1

    # C5 parity cleanup: no stale endpoint disks on the shared map.
    obstacles.clear_endpoint_exempt()

    # Count pads that are effectively connected (either explicitly routed or zone-connected to a routed pad)
    pads_connected = sum(1 for i in range(len(pad_info))
                         if i in routed_indices or pad_components.get(i, i) in routed_components)
    pads_total = len(pad_info)
    pads_failed = pads_total - pads_connected

    # Collect detailed info about failed (unconnected) pads
    failed_pads_info = []
    for i in range(len(pad_info)):
        if i not in routed_indices and pad_components.get(i, i) not in routed_components:
            pad = pad_info[i]
            pad_obj = pad[5] if len(pad) > 5 else None
            failed_pads_info.append({
                'pad_idx': i,
                'x': pad[3],  # orig_x
                'y': pad[4],  # orig_y
                'component_ref': getattr(pad_obj, 'component_ref', '?') if pad_obj else '?',
                'pad_number': getattr(pad_obj, 'pad_number', '?') if pad_obj else '?',
            })

    print(f"  Phase 3 routing complete: {edges_routed} edges, {len(all_segments)} total segments, {len(all_vias)} total vias")

    _draw_at_own_via(all_vias, pcb_data, net_id, config, obstacles)
    # Update result - preserve original fields, update segments/vias
    updated_result = dict(main_result)
    updated_result['new_segments'] = all_segments
    updated_result['new_vias'] = all_vias
    updated_result['iterations'] = main_result['iterations'] + total_iterations
    updated_result['routed_pad_indices'] = routed_indices
    # Tap routing stats (add Phase 3 to Phase 1 counts)
    updated_result['tap_edges_routed'] = main_result.get('tap_edges_routed', 0) + edges_routed
    updated_result['tap_edges_failed'] = main_result.get('tap_edges_failed', 0) + len(failed_edges)
    updated_result['tap_pads_connected'] = pads_connected
    updated_result['tap_pads_total'] = pads_total
    # Detailed info about unconnected pads (for summary)
    updated_result['failed_pads_info'] = failed_pads_info
    # Blocking info for failed edges (for rip-up analysis)
    updated_result['failed_edge_blocking'] = failed_edge_blocking

    return updated_result


def _drop_segments_already_present(segments: List[Segment],
                                   existing: List[Segment]) -> List[Segment]:
    """Drop segments that exactly duplicate one already in ``existing``
    (same endpoints in either orientation, same layer, width and net).

    The Phase-3 tap flow launches from points ON the net's existing copper
    (get_all_segment_tap_points). When the A* start cell maps back through
    tap_point_map to an off-grid original point that an earlier edge already
    bridged to that same grid cell, _path_to_segments_vias re-emits the
    identical endpoint connector -- a second coincident copy of a tiny
    (~0.02 mm) segment at the stub tip. A geometric twin adds no copper, so
    dropping it changes neither connectivity nor DRC.
    """
    def _key(s):
        return ((round(s.start_x, 6), round(s.start_y, 6)),
                (round(s.end_x, 6), round(s.end_y, 6)),
                s.layer, round(s.width, 6), s.net_id)

    existing_keys = set()
    for s in existing:
        k = _key(s)
        existing_keys.add(k)
        existing_keys.add((k[1], k[0]) + k[2:])
    return [s for s in segments if _key(s) not in existing_keys]


def _terminal_copper_on_layer(pcb_data, net_id, x, y, layer,
                              vias=None) -> bool:
    """True if this net already has copper at (x, y) on `layer`.

    The terminal connectors below project the ORIGINAL endpoint XY onto the
    layer the A* actually finished on. That is correct for a plated-through
    pad or a via -- the barrel carries own-net copper on every layer it spans,
    so the stub lands on real copper. It is a fabrication when the terminal
    only exists on its own layer: the projected stub then joins nothing, and
    because terminal cells are obstacle-EXEMPT it can be stamped straight
    through foreign copper (#505 cparti_fpga: a +3V3 plane-repair stub laid
    along an FPGA_CFG_D3 track on In2.Cu, a dead short at 0.000mm).
    """
    if pcb_data is None:
        return False
    tol = 1e-6
    pads = (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id) or ()
    for p in pads:
        if not pad_is_plated_through(p):
            continue
        hw = (getattr(p, 'size_x', 0) or 0) / 2.0
        hh = (getattr(p, 'size_y', 0) or 0) / 2.0
        if abs(x - p.global_x) <= hw + tol and abs(y - p.global_y) <= hh + tol:
            return True
    copper_layers = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    for v in (pcb_data.vias if vias is None else vias):
        if v.net_id != net_id or len(v.layers or ()) < 2:
            continue
        radius = max((getattr(v, 'size', 0) or 0) / 2.0, tol)
        if math.hypot(x - v.x, y - v.y) > radius + tol:
            continue
        span = list(v.layers)
        if copper_layers and span[0] in copper_layers and span[1] in copper_layers:
            i, j = copper_layers.index(span[0]), copper_layers.index(span[1])
            spanned = copper_layers[min(i, j):max(i, j) + 1]
        else:
            spanned = span
        if layer in spanned:
            return True
    return False


def _tap_target_layer(tgt_pad, layer_names, path_end_layer) -> str:
    """The layer a phase-3 tap edge's end connector is judged on: the TARGET's
    own layer (``pad_info``'s layer index), as the single-ended route and the
    multipoint main edge pass theirs -- never the layer the path happened to
    end on.

    ``_path_to_segments_vias`` draws the connector from the path's last cell
    to the target on the path's end layer only when that IS the original's
    layer, or when ``_terminal_copper_on_layer`` finds the net's copper under
    the target on it (a through-hole pad, a via covering it -- #505). Passing
    the path's own layer as the original's made that test vacuous: a tap that
    reached an SMD pad through a #189/#535 unblock via -- in the pad off its
    centre, or off the pad with its escape stub -- ended on the via's inner or
    back layer, and a connector was drawn on that layer to the centre of a pad
    with no copper there. The via already joins the pad (by overlap, or by its
    stub), so the connector joined nothing; it dangled, and being terminal
    copper it was obstacle-exempt. glasgow_revC: GND In1.Cu (86.70,91.90)-
    (86.785,92.50) to C24.2, a B.Cu-only pad; on main, GND B.Cu
    (95.20,105.40)-(95.15,105.30) to U25.2, an F.Cu pad."""
    try:
        li = int(tgt_pad[2])
    except (IndexError, TypeError, ValueError):
        return path_end_layer
    if 0 <= li < len(layer_names):
        return layer_names[li]
    return path_end_layer


def _on_terminal_copper(pcb_data, net_id, layer, grid_pt, orig_pt,
                        path_vias=()) -> bool:
    """Whether `grid_pt` already lies on the copper that holds the terminal
    point `orig_pt` on `layer`: one pad, via (on the board or drilled by the
    same path), track or fill region of the net holding both. A terminal
    bridge between the two then joins nothing that copper does not."""
    from geometry_utils import point_to_segment_distance, via_on_layer
    from net_queries import expand_pad_layers
    tol = 1e-6
    pts = (grid_pt, orig_pt)
    for v in list(pcb_data.vias) + list(path_vias):
        if v.net_id == net_id and via_on_layer(v, layer):
            r = (getattr(v, 'size', 0) or 0) / 2.0 + tol
            if all(math.hypot(x - v.x, y - v.y) <= r for x, y in pts):
                return True
    cu = list(getattr(pcb_data.board_info, 'copper_layers', None) or [layer])
    for p in pcb_data.pads_by_net.get(net_id, []):
        if (getattr(p, 'rect_rotation', 0.0) or 0.0) or \
                layer not in expand_pad_layers(p.layers, cu) or \
                getattr(p, 'pad_type', '') == 'np_thru_hole':
            continue    # a tilted pad is not measured here: under-claim
        hx, hy = p.size_x / 2.0, p.size_y / 2.0
        if getattr(p, 'shape', '') == 'rect':
            inside = all(abs(x - p.global_x) <= hx + tol
                         and abs(y - p.global_y) <= hy + tol for x, y in pts)
        else:
            # the capsule inscribed in the pad: exact for a circle or an
            # oval, inside a rounded rectangle's corners
            r = min(hx, hy)
            ax, ay = hx - r, hy - r
            inside = all(point_to_segment_distance(
                x, y, p.global_x - ax, p.global_y - ay,
                p.global_x + ax, p.global_y + ay) <= r + tol for x, y in pts)
        if inside:
            return True
    for sg in pcb_data.segments:
        if sg.net_id == net_id and sg.layer == layer and all(
                point_to_segment_distance(x, y, sg.start_x, sg.start_y,
                                          sg.end_x, sg.end_y) <= sg.width / 2.0 + tol
                for x, y in pts):
            return True
    try:
        from plane_fill_model import get_fill_models
        models = get_fill_models(pcb_data, net_id).get(layer, [])
    except Exception:
        models = []
    for m in models:
        c = m.query_component(*orig_pt) or 0
        if c > 0 and (m.query_component(*grid_pt) or 0) == c:
            return True
    return False


def _bridge_adds_nothing_in_keepout(pcb_data, net_id, config, layer, grid_pt,
                                    orig_pt, path_vias=(), gate=None) -> bool:
    """True when a terminal bridge grid_pt->orig_pt on `layer` would reach
    into a keep-out forbidding tracks there (`copper_keepout_gate`) while its
    grid end already sits on the terminal's own copper (#1777): the bridge
    adds nothing, so it is dropped rather than shipped as items_not_allowed.
    A refused bridge that DOES join something is kept, and the route's
    keep-out backstop (`_route_keepout_refusal`) fails the edge instead."""
    if pcb_data is None or layer not in config.routable_layers():
        return False
    if gate is None:
        gate = _keepout_gate(pcb_data)
    if gate is None or not _track_refused(gate, net_id, config, layer,
                                          grid_pt, orig_pt):
        return False
    return _on_terminal_copper(pcb_data, net_id, layer, grid_pt, orig_pt,
                               path_vias)


def _route_keepout_refusal(pcb_data, segments, vias):
    """The keep-out backstop of a converted route (#1777): why its copper
    (`copper_keepout_gate`) may not be laid, as ``(why, ships)`` for the
    refusal message, or None when it may. The launch and seeded cells are
    gated before the search, but the A* may still step between two endpoint
    overrides inside an area (a 0.1 mm grid step on the issue's board), so
    the edge FAILS here and the caller's rip/retry ladder runs."""
    gate = _keepout_gate(pcb_data)
    if gate is None:
        return None
    why = gate(segments=list(segments), vias=list(vias))
    if not why:
        return None
    return (f"route copper: {why}", "items_not_allowed")


def _bridge_inside_own_through_via(pcb_data, net_id, config, layer, a, b,
                                   path_vias=()) -> bool:
    """True when a terminal bridge a->b would be a track on `layer`, a layer
    `config` forbids track on, and both ends lie in the copper of ONE through
    via of this net (#1294).

    The route stands on a forbidden layer only at a barrel, and a one-cell
    path does so with no copper of its own: the source island and the
    target share that cell, both offered on every layer because a via spans
    every layer (glasgow_revC's plane taps: the via a pad-via rescue just
    dropped in U4.1, and the target pad that via sits in; C57.2, D21.5,
    D21.10, D23.10 and U30.D6 alike). Each bridge was then a 50-100 um track
    on the plane layer, inside the via. A through via's disc is on every
    copper layer, so it already overlaps the copper at both ends wherever
    that copper is, and the bridge joins nothing it does not. A blind or
    micro via, or an end outside the disc, keeps its bridge.

    The same holds on a ROUTABLE layer where the bridge would reach into a
    keep-out rule area forbidding tracks there (#1442): the via already joins
    both ends, and the stub is copper check_drc reports (as it measures it,
    `keepout_refusal`). There the via may be one the same path places
    (`path_vias`: a path whose first move is a layer change drills at its
    own end), not yet on the board."""
    if pcb_data is None or layer not in config.layers:
        return False
    if layer in config.routable_layers():
        if not getattr(getattr(pcb_data, 'board_info', None), 'keepouts', None):
            return False
        from check_drc import keepout_refusal
        if not keepout_refusal(pcb_data, segments=[Segment(
                start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                width=config.get_net_track_width(net_id, layer),
                layer=layer, net_id=net_id)]):
            return False
    from geometry_utils import via_on_layer
    tol = 1e-6
    cands = list(pcb_data.vias)
    if layer in config.routable_layers():
        cands += list(path_vias)
    for v in cands:
        if v.net_id != net_id:
            continue
        radius = (getattr(v, 'size', 0) or 0) / 2.0
        if radius <= 0:
            continue
        if (math.hypot(a[0] - v.x, a[1] - v.y) > radius + tol
                or math.hypot(b[0] - v.x, b[1] - v.y) > radius + tol):
            continue
        if all(via_on_layer(v, name) for name in config.layers):
            return True
    return False


def _trim_after_fill_via(path, coord, layer_names, pcb_data, net_id):
    """#562 barrel-in-fill completion (the U2-class tail trim).

    A weld edge is electrically complete at the first VIA whose barrel
    pierces the same surviving fill region its landing cell lies in -- the
    barrel spans every layer, so fill contact at the via IS the connection
    (#424 pour-direct's economy, mirrored on the route side). Without this,
    the A* must run on to stand on an explicit sampled ladder cell, paying
    ~2mm + a second via per affected weld (measured on an SDRAM rail
    cluster). Truncate the path just after that via and weld the end to the
    via's own float point.

    Only fires when the path's end cell resolves to a fill region of this
    net (i.e. this IS a pour-launch weld);
    the trim keeps the via pair itself, and the same-region requirement
    keeps completion honest (piercing an unrelated island is not arrival).
    Returns (possibly-truncated path, end_original override or None).
    """
    import os as _os
    if len(path) < 4:
        return path, None
    try:
        from plane_fill_model import get_fill_models
        models = get_fill_models(pcb_data, net_id)
    except Exception:
        return path, None
    if not models:
        return path, None
    egx, egy, eli = path[-1]
    ex, ey = coord.to_float(egx, egy)
    end_model = end_label = None
    for _m in models.get(layer_names[eli], []):
        _c = _m.query_component(ex, ey) or 0
        if _c > 0:
            end_model, end_label = _m, _c
            break
    if end_model is None:
        return path, None
    for i in range(len(path) - 2):
        a, b = path[i], path[i + 1]
        # A via is emitted on ANY consecutive layer change, placed at the
        # FIRST node's cell (_path_to_segments_vias contract) -- the path
        # never duplicates a cell across the transition.
        if a[2] != b[2]:
            vx, vy = coord.to_float(a[0], a[1])
            if (end_model.query_component(vx, vy) or 0) == end_label:
                print(f"      barrel-in-fill: weld complete at via "
                      f"({vx:.2f},{vy:.2f}); trimmed {len(path) - i - 2} "
                      f"tail node(s)")
                return path[:i + 2], (vx, vy, layer_names[b[2]])
    return path, None


def _reusable_same_net_via(pcb_data, net_id, x, y, new_drill, config,
                           layers=None):
    """An existing same-net via this path can RIDE instead of drilling beside it
    (#671), or None.

    Two conditions, and both matter:

      1. A new drill here would be ILLEGAL against it -- centres closer than
         (new_drill + its_drill)/2 + hole_to_hole. Outside that, a fresh via is
         perfectly legal and reusing would silently move the transition.
      2. The path point still lands on its COPPER (dist <= its_size/2), so the
         track that meets here is actually connected to the barrel.

    Condition 2 is the one the issue does not state and the one that keeps this
    from trading a DRC violation for an OPEN: an offset large enough to clear
    the pad would leave the track ending in space beside a via it never touches.

    #671: the iteration/weld and tap passes re-place a same-net via a few tens
    of um from a surviving copy instead of reusing it, and the writer's dedup
    cannot merge them -- its key is exact ON PURPOSE, because two barrels with
    different drill/size are not interchangeable and dropping either would be a
    silent geometry change. So the merge has to happen HERE, at emission, where
    the alternative (ride the existing barrel) is still available.
    Measured on glasgow_revC: /~{ALERT} 0.28/0.18 at (73.80,96.70) and 0.25/0.15
    at (73.85,96.75) -- 0.071mm apart, from two separate phase-3 tap passes,
    against a 0.25mm hole-to-hole rule.
    """
    if pcb_data is None or not getattr(pcb_data, 'vias', None):
        return None
    from geometry_utils import via_on_layer
    h2h = own_net_hole_spacing(config) or 0.25
    best = None
    for v in pcb_data.vias:
        if v.net_id != net_id:
            continue
        # `layers`: the two layers this transition joins. A blind/micro
        # barrel that misses either joins nothing here (found reviewing #1268).
        if layers and not all(via_on_layer(v, name) for name in layers):
            continue
        d = math.hypot(v.x - x, v.y - y)
        if d >= (new_drill + (v.drill or 0.0)) / 2.0 + h2h:
            continue                      # a fresh drill here is legal
        if d > (v.size or 0.0) / 2.0:
            continue                      # too far to be connected by its pad
        if best is None or d < best[0]:
            best = (d, v)
    return best[1] if best else None


@_queries_copper
def _path_to_segments_vias(
    path: List[Tuple[int, int, int]],
    coord: GridCoord,
    layer_names: List[str],
    net_id: int,
    config: GridRouteConfig,
    start_original: Tuple[float, float, str],
    end_original: Tuple[float, float, str],
    through_hole_positions: Set[Tuple[int, int]] = None,
    pcb_data: PCBData = None
) -> Tuple[List[Segment], List[Via]]:
    """
    Convert a grid path to Segment and Via objects.

    Args:
        path: List of (gx, gy, layer_idx) grid points
        coord: Grid coordinate converter
        layer_names: List of layer names
        net_id: Net ID for segments/vias
        config: Routing config with track width, via size
        start_original: (x, y, layer) of path start in float coords
        end_original: (x, y, layer) of path end in float coords
        through_hole_positions: Optional set of (gx, gy) positions where through-hole
            pads exist on this net. Layer changes at these positions don't need a
            new via since the existing through-hole provides the layer transition.

    Returns:
        (segments, vias): Lists of Segment and Via objects
    """
    segments = []
    vias = []

    if not path:
        return segments, vias

    # Simplify path by removing collinear intermediate points
    path = simplify_path(path)

    path_start = path[0]
    path_end = path[-1]
    # The net's blind/micro vias carry a layer change only between layers
    # they span (found reviewing #1268).
    partial_spans = (same_net_partial_via_spans(pcb_data, net_id, config)
                     if pcb_data is not None else {})

    # Per-point float positions. Route the two TERMINAL segments to the EXACT
    # off-grid endpoint instead of its grid-cell stand-in when that cell grazes a
    # foreign pad but the exact endpoint clears it (#4 off-grid connection graze).
    pts = [coord.to_float(p[0], p[1]) for p in path]
    merge_start = merge_end = False
    if pcb_data is not None:
        merge_start = _merge_terminal_to_exact(path, 0, 1, start_original, pts,
                                               pcb_data, net_id, config, layer_names)
        merge_end = _merge_terminal_to_exact(path, len(path) - 1, len(path) - 2, end_original, pts,
                                             pcb_data, net_id, config, layer_names)

    # Add connecting segment from original start to first path point if needed
    # (skipped when merged: the first path segment now ends at the exact point)
    start_bridge = None
    if start_original and not merge_start:
        first_grid_x, first_grid_y = pts[0]
        orig_x, orig_y, orig_layer = start_original
        # Use the actual path layer, not the original pad layer
        # (through-hole pads may have orig_layer=F.Cu but router chose In1.Cu)
        path_start_layer = layer_names[path_start[2]]
        # ...but only when the terminal really has copper there (#505): a
        # layer-specific target projected onto a layer the A* merely ended on
        # joins nothing and can short whatever occupies that layer.
        if ((abs(orig_x - first_grid_x) > 0.001 or abs(orig_y - first_grid_y) > 0.001)
                and (orig_layer == path_start_layer or pcb_data is None
                     or _terminal_copper_on_layer(pcb_data, net_id, orig_x, orig_y,
                                                  path_start_layer))):
            # decided after the path's own vias exist (the bridge guard
            # counts a via this path drills at its start)
            start_bridge = (Segment(
                start_x=orig_x, start_y=orig_y,
                end_x=first_grid_x, end_y=first_grid_y,
                width=config.get_net_track_width(net_id, path_start_layer),
                layer=path_start_layer,
                net_id=net_id
            ), path_start_layer, (orig_x, orig_y), (first_grid_x, first_grid_y))

    # Convert path points to segments and vias
    for i in range(len(path) - 1):
        gx1, gy1, layer1 = path[i]
        gx2, gy2, layer2 = path[i + 1]

        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]

        if layer1 != layer2:
            # Check if layer change is at an existing through-hole pad
            # If so, skip creating a via - the pad provides the layer transition
            if through_hole_positions and (gx1, gy1) in through_hole_positions:
                # No via needed - existing through-hole pad connects all layers
                pass
            elif {layer_names[layer1], layer_names[layer2]} <= \
                    partial_spans.get((gx1, gy1), frozenset()):
                pass    # a blind/micro via of the net spans both layers
            else:
                # the grid cell, or the site an unblock checked for it
                vx, vy = _emit_via_site(pcb_data, gx1, gy1,
                                        *coord.to_float(gx1, gy1), net_id)
                _vsz, _vdr = _emit_via_size(pcb_data, gx1, gy1, config,
                                            net_id=net_id, x=vx, y=vy)
                # #671: ride an existing same-net barrel rather than drilling a
                # second one a few tens of um away. Same idea as the
                # through_hole_positions skip above -- an existing conductor
                # already provides this transition.
                _reuse = _reusable_same_net_via(pcb_data, net_id, vx, vy,
                                                _vdr, config,
                                                (layer_names[layer1],
                                                 layer_names[layer2]))
                if _reuse is not None:
                    if os.environ.get('KICAD_VIA_REUSE_DEBUG') == '1':
                        print(f"      via reuse (#671): net {net_id} rides the "
                              f"existing via at ({_reuse.x:.3f},{_reuse.y:.3f}) "
                              f"instead of drilling at ({vx:.3f},{vy:.3f}) "
                              f"({math.hypot(_reuse.x - vx, _reuse.y - vy)*1000:.0f} um)")
                else:
                    via = Via(
                        x=vx, y=vy,
                        size=_vsz,
                        drill=_vdr,
                        layers=via_layer_pair(config),  # #1842: the step's span
                    via_type=via_kind(config),
                        net_id=net_id
                    )
                    vias.append(via)
        else:
            if (x1, y1) != (x2, y2):
                layer_name = layer_names[layer1]
                seg = Segment(
                    start_x=x1, start_y=y1,
                    end_x=x2, end_y=y2,
                    width=config.get_net_track_width(net_id, layer_name),
                    layer=layer_name,
                    net_id=net_id
                )
                segments.append(seg)

    _gate = _keepout_gate(pcb_data)
    if start_bridge is not None and not _bridge_inside_own_through_via(
            pcb_data, net_id, config, start_bridge[1], start_bridge[2],
            start_bridge[3], path_vias=vias) and \
            not _bridge_adds_nothing_in_keepout(
                pcb_data, net_id, config, start_bridge[1], start_bridge[3],
                start_bridge[2], path_vias=vias, gate=_gate):
        segments.insert(0, start_bridge[0])

    # Add connecting segment from last path point to original end if needed
    # (skipped when merged: the last path segment now ends at the exact point)
    if end_original and not merge_end:
        last_grid_x, last_grid_y = pts[-1]
        orig_x, orig_y, orig_layer = end_original
        # Use the actual path layer, not the original pad layer
        path_end_layer = layer_names[path_end[2]]
        # ...but only when the terminal really has copper there (#505) -- see
        # the start-side note above.
        if ((abs(orig_x - last_grid_x) > 0.001 or abs(orig_y - last_grid_y) > 0.001)
                and (orig_layer == path_end_layer or pcb_data is None
                     or _terminal_copper_on_layer(pcb_data, net_id, orig_x, orig_y,
                                                  path_end_layer))
                and not _bridge_inside_own_through_via(
                    pcb_data, net_id, config, path_end_layer,
                    (last_grid_x, last_grid_y), (orig_x, orig_y),
                    path_vias=vias)
                and not _bridge_adds_nothing_in_keepout(
                    pcb_data, net_id, config, path_end_layer,
                    (last_grid_x, last_grid_y), (orig_x, orig_y),
                    path_vias=vias, gate=_gate)):
            seg = Segment(
                start_x=last_grid_x, start_y=last_grid_y,
                end_x=orig_x, end_y=orig_y,
                width=config.get_net_track_width(net_id, path_end_layer),
                layer=path_end_layer,
                net_id=net_id
            )
            segments.append(seg)

    # Neck any terminal-connection segment that grazes a foreign pad (#157): the
    # exact-endpoint stub / first-last leg is obstacle-exempt at the endpoint, so a
    # full-width terminal can sit sub-clearance to a neighbouring foreign pad.
    if pcb_data is not None:
        term_pts = [pts[0], pts[-1]]
        if start_original:
            term_pts.append((start_original[0], start_original[1]))
        if end_original:
            term_pts.append((end_original[0], end_original[1]))
        # Neck-only here (hard overlaps deliberately not consumed): this
        # converter cannot fail a route, and every caller re-runs the neck via
        # _neck_route_terminal_grazes AFTER its width passes -- THAT call is
        # the authoritative short gate.
        _neck_terminal_grazes(segments, term_pts, pcb_data, net_id, config)

    _area_narrow_tracks(segments, config, net_id, pcb_data)   # #1843: a room's track width
    return segments, vias


def _seg_length(seg) -> float:
    return math.hypot(seg.end_x - seg.start_x, seg.end_y - seg.start_y)


def _split_segment_at(seg, dist_from_end: float):
    """Split a segment at dist_from_end mm before its end point.

    Returns (near_part, far_part) where far_part is the dist_from_end-long
    piece touching seg's end. Returns (None, seg) if the segment is shorter
    than dist_from_end.
    """
    length = _seg_length(seg)
    if length <= dist_from_end:
        return None, seg
    t = 1.0 - dist_from_end / length
    mx = seg.start_x + (seg.end_x - seg.start_x) * t
    my = seg.start_y + (seg.end_y - seg.start_y) * t
    near = Segment(start_x=seg.start_x, start_y=seg.start_y, end_x=mx, end_y=my,
                   width=seg.width, layer=seg.layer, net_id=seg.net_id)
    far = Segment(start_x=mx, start_y=my, end_x=seg.end_x, end_y=seg.end_y,
                  width=seg.width, layer=seg.layer, net_id=seg.net_id)
    return near, far


def _segment_fits_wide(seg, obstacles, coord: GridCoord, layer_idx: int, margin: float) -> bool:
    """True if the segment's swept body clears the wide-track margin (#156:
    fractional, checked with the same Euclidean capsule the A* uses -- the old
    per-cell Chebyshev walk both over-covered corners and missed the swept
    body of diagonal segments)."""
    gx1, gy1 = coord.to_grid(seg.start_x, seg.start_y)
    gx2, gy2 = coord.to_grid(seg.end_x, seg.end_y)
    if margin > 0:
        return not obstacles.segment_blocked(gx1, gy1, gx2, gy2, layer_idx, float(margin))
    # Zero margin (base-width): segment_blocked's r<=0 fast path only checks the
    # endpoint, so keep the per-cell walk for whole-line coverage.
    for gx, gy in walk_line(gx1, gy1, gx2, gy2):
        if obstacles.is_blocked(gx, gy, layer_idx):
            return False
    return True


def _flip_segments(segments):
    """Reverse a connected segment run end-to-end (order and direction)."""
    return [Segment(start_x=s.end_x, start_y=s.end_y, end_x=s.start_x, end_y=s.start_y,
                    width=s.width, layer=s.layer, net_id=s.net_id)
            for s in reversed(segments)]


def _end_pad_caps(segments, pcb_data, net_id):
    """``(start, end)``: the short side of the same-net pad each end of a run
    lands on (#1318), None for an end on no pad (a via, a tap point on a
    track) or with no board to look in. The width a neck zone tries first is
    capped at it, so a run never enters its pad wider than the pad; an end
    with no pad is tried at the run's own width (fit-checked like the rest)."""
    if not segments or pcb_data is None:
        return (None, None)
    from routing_utils import point_in_pad_rect
    pads = (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id) or ()

    def _cap(x, y, layer):
        best = None
        for p in pads:
            if not (layer in (p.layers or ()) or '*.Cu' in (p.layers or ())
                    or (p.drill or 0) > 0):
                continue
            if point_in_pad_rect(x, y, p, 1e-3):
                w = min(p.size_x, p.size_y)
                if w > 0 and (best is None or w < best):
                    best = w
        return best
    s0, s1 = segments[0], segments[-1]
    return (_cap(s0.start_x, s0.start_y, s0.layer), _cap(s1.end_x, s1.end_y, s1.layer))


def _neck_exact_pads(pcb_data, layer):
    """Every pad with copper on `layer`, with global bounding boxes for
    windowing and the largest pad clearance override among them, cached per
    board view the way _foreign_pad_arrays is (keyed on the pads_by_net
    identity, so a windowed shallow copy owns its own index)."""
    sig = (id(pcb_data.pads_by_net),
           sum(len(v) for v in pcb_data.pads_by_net.values()))
    cache = getattr(pcb_data, '_neck_exact_pad_cache', None)
    if cache is None or cache[0] != sig:
        cache = (sig, {})
        pcb_data._neck_exact_pad_cache = cache
    hit = cache[1].get(layer)
    if hit is None:
        from net_queries import expand_pad_layers
        from check_drc import _pad_has_no_copper
        pads, bb = [], []
        max_lc = 0.0
        for plist in pcb_data.pads_by_net.values():
            for p in plist:
                if _pad_has_no_copper(p) or \
                        layer not in expand_pad_layers(p.layers, [layer]):
                    continue
                polys = getattr(p, 'polygons', None)
                vs = [v for poly in (polys or ()) for v in poly]
                if vs:
                    bb.append((min(v[0] for v in vs), min(v[1] for v in vs),
                               max(v[0] for v in vs), max(v[1] for v in vs)))
                else:
                    r = 0.5 * math.hypot(p.size_x, p.size_y)  # any tilt
                    bb.append((p.global_x - r, p.global_y - r,
                               p.global_x + r, p.global_y + r))
                pads.append(p)
                max_lc = max(max_lc, pad_asks(p, layer))
        a = np.asarray(bb, dtype=float).reshape(-1, 4)
        hit = (pads, a[:, 0], a[:, 1], a[:, 2], a[:, 3], max_lc)
        cache[1][layer] = hit
    return hit


def _neck_exact_standoffs(pcb_data):
    """What _neck_zone_exact_fits does NOT measure, as bounding boxes
    ``(layer or None, x0, y0, x1, y1[, 'bare'])`` (None = every layer; 'bare' =
    no copper, so no net pair's clearance applies): drill holes no
    copper ring covers (NPTH, slots, plated_drill_exposed / flush_drill_peg pads --
    the hole keep-outs of add_drill_hole_obstacles) and filled copper graphics
    (#1181 interiors). Fixed for a board, so cached on it."""
    sig = (id(pcb_data.pads_by_net), id(pcb_data.board_info))
    hit = getattr(pcb_data, '_neck_exact_standoff_cache', None)
    if hit is not None and hit[0] == sig:
        return hit[1]
    from kicad_parser import pad_drill_capsule
    from obstacle_map import _pad_has_copper
    boxes = []
    for plist in pcb_data.pads_by_net.values():
        for p in plist:
            if (p.drill or 0) <= 0:
                continue
            if (_pad_has_copper(p) and not plated_drill_exposed(p)
                    and not flush_drill_peg(p)):
                continue
            (ax, ay), (bx, by), r = pad_drill_capsule(p)
            boxes.append((None, min(ax, bx) - r, min(ay, by) - r,
                          max(ax, bx) + r, max(ay, by) + r, 'bare'))
    try:
        from check_drc import filled_graphic_shapes
        for sh in filled_graphic_shapes(pcb_data):
            boxes.append((sh.layer,) + tuple(sh._bbox))
    except Exception:                                          # noqa: BLE001
        # Unreadable graphics: no exact verdict anywhere on this board.
        boxes.append((None, -1e9, -1e9, 1e9, 1e9))
    pcb_data._neck_exact_standoff_cache = (sig, boxes)
    return boxes


def _neck_keepouts(pcb_data, config):
    """`pcb_modification.keepout_clears_fn` at the run's clearance, as the map
    holds a track off a keep-out; made once for a board and its keep-outs."""
    bi = pcb_data.board_info
    of = (getattr(bi, 'keepouts', None), getattr(bi, 'mask_artwork', None),
          getattr(pcb_data, '_net_keepouts', None), getattr(pcb_data, 'keepout_zones', None))
    at = (config.clearance, config.keepout_enabled, getattr(bi, 'mask_keepouts', None))
    kept = getattr(pcb_data, '_neck_keepouts_kept', None)
    if kept is None or kept[1] != at or any(a is not b for a, b in zip(kept[0], of)):
        from pcb_modification import keepout_clears_fn
        kept = pcb_data._neck_keepouts_kept = of, at, keepout_clears_fn(pcb_data, config, config.clearance)
    return kept[2]


def _neck_zone_exact_fits(seg, pcb_data, net_id: int, config) -> bool:
    """Does piece `seg` of a run, at its own width, clear every foreign
    copper item by the clearance check_drc grades that pair at -- measured
    exactly rather than on the routing grid (#1318)?

    The grid test refuses copper that clears: its cells round, and a piece
    whose end is off the grid (the pad centre it lands on) carries a
    _OFFGRID_FIT_GUARD of 0.7 cell -- 35 um at a 0.05 mm grid, against slack
    of 14 um measured on a rejected 0.3 mm rp2040_motorctrl GND entry. Here:

    * foreign pads by check_drc.segment_pad_gap (true shape: round corners,
      tilt, custom polygons) at `config.pad_pair_clearance` (classes, the
      .kicad_dru layer rule, the pad's own override);
    * foreign tracks, vias and footprint copper by the exact segment
      distance of _seg_foreign_seg_dist at _pair_floor's pair value (vias
      on every layer, track rules folded in -- both conservative);
    * the holes of foreign pads and vias at what a rule of the board asks of
      them (#1853);
    * every keep-out that keeps this net's tracks out, on its layers;
    * the net's own protected sense copper (#1279), as the terminal gate.

    It returns False -- the grid's verdict stands -- wherever the routing map
    holds something these measures do not model within reach: the board
    edge, a drill hole with no copper ring around it, a pour
    barrier, a BGA zone, a filled copper graphic; on a net with a pair-exact
    rule (#1293/#1295); and with no board to measure against."""
    if (pcb_data is None or getattr(pcb_data, 'board_info', None) is None
            or not hasattr(pcb_data, 'segments') or not hasattr(pcb_data, 'vias')
            or not hasattr(pcb_data, 'pads_by_net')):
        return False
    for m in (getattr(config, 'coupled_pair_clearances', None),
              getattr(config, 'track_partner_clearances', None)):
        if m and any(net_id in k for k in m):
            return False
    from check_drc import (segment_pad_gap, board_edge_geometry,
                           _segment_to_rings_distance, _point_on_board)
    from geometry_utils import segment_to_segment_distance
    from kicad_parser import pad_drill_capsule
    from obstacle_map import resolve_hole_clearance
    from routing_defaults import NPTH_TO_TRACK_CLEARANCE
    x1, y1, x2, y2 = seg.start_x, seg.start_y, seg.end_x, seg.end_y
    layer = seg.layer
    hw = seg.width / 2.0
    edge_clr = (config.board_edge_clearance if config.board_edge_clearance > 0
                else config.clearance)
    reach = hw + 2.0 * config.grid_step + max(
        config.max_pair_clearance(), edge_clr, NPTH_TO_TRACK_CLEARANCE,
        resolve_hole_clearance(pcb_data, config))
    lo_x, hi_x = min(x1, x2) - reach, max(x1, x2) + reach
    lo_y, hi_y = min(y1, y2) - reach, max(y1, y2) + reach

    def _near(lyr, bx0, by0, bx1, by1):
        return ((lyr is None or lyr == layer) and bx1 >= lo_x and bx0 <= hi_x
                and by1 >= lo_y and by0 <= hi_y)
    # A bare hole has no net, so no net pair's clearance reaches it: within
    # `reach` (the widest pair on the board, 3 mm of high voltage) a
    # connector's peg 1.1 mm off had every USB pin beside it necked. Its own
    # reach is what the map stamps it at. Copper graphics keep the pair reach,
    # and so does a board whose rules say how far copper stands off a hole.
    bare = reach if getattr(config, 'hole_rules', None) is not None else (
        hw + 2.0 * config.grid_step + max(
            config.obstacle_clearance(net_id), NPTH_TO_TRACK_CLEARANCE,
            resolve_hole_clearance(pcb_data, config)))
    for b in _neck_exact_standoffs(pcb_data):
        if _near(*b[:5]) and (len(b) < 6 or (
                b[3] >= min(x1, x2) - bare and b[1] <= max(x1, x2) + bare
                and b[4] >= min(y1, y2) - bare and b[2] <= max(y1, y2) + bare)):
            return False
    for z in getattr(config, 'bga_exclusion_zones', None) or ():
        if _near(None, z[0], z[1], z[2], z[3]):
            return False
    # In-flight copper (#1488, plane_pad_tap.push_inflight_copper) is stamped
    # in the routing map but not yet in pcb_data, which every measure below
    # reads: a phase-3 rip-up retry's tap copper, while the nets it ripped
    # re-route. Measured against pcb_data alone, open_weather_station's +3V3
    # pad entry read clear of Net-(U8-CRS_DV/MODE2)'s retry tap and shipped
    # 0.0275 mm under the clearance the grid had refused it at.
    for _segs, _vias in getattr(pcb_data, '_inflight_copper', None) or ():
        for s in _segs:
            if s.net_id != net_id and _near(s.layer, min(s.start_x, s.end_x),
                                            min(s.start_y, s.end_y),
                                            max(s.start_x, s.end_x),
                                            max(s.start_y, s.end_y)):
                return False
        for v in _vias:
            if v.net_id != net_id and _near(None, v.x, v.y, v.x, v.y):
                return False
    for b in getattr(config, 'pour_barriers', None) or ():
        for poly in b.get('polygons') or ():
            if poly and _near(b.get('layer'), min(p[0] for p in poly),
                              min(p[1] for p in poly), max(p[0] for p in poly),
                              max(p[1] for p in poly)):
                return False
    rings, outer, cutouts = board_edge_geometry(pcb_data.board_info)
    if rings:
        if not (_point_on_board(x1, y1, outer, cutouts)
                and _point_on_board(x2, y2, outer, cutouts)):
            return False
        if _segment_to_rings_distance(x1, y1, x2, y2, rings) < reach:
            return False
    else:
        bounds = getattr(pcb_data.board_info, 'board_bounds', None)
        if not bounds or lo_x < bounds[0] or lo_y < bounds[1] \
                or hi_x > bounds[2] or hi_y > bounds[3]:
            return False

    if not _neck_keepouts(pcb_data, config)(x1, y1, x2, y2, layer, seg.width, net_id):
        return False

    holes = getattr(config, 'hole_rules', None)
    pads, px0, py0, px1, py1, max_lc = _neck_exact_pads(pcb_data, layer)
    if pads:
        pr = hw + max(config.max_pair_clearance(), max_lc,
                      *(mn for _r, _ast, mn in (holes.walk if holes else ()))) + 1e-3
        near = ((px1 >= min(x1, x2) - pr) & (px0 <= max(x1, x2) + pr)
                & (py1 >= min(y1, y2) - pr) & (py0 <= max(y1, y2) + pr))
        for i in np.nonzero(near)[0]:
            p = pads[int(i)]
            if p.net_id == net_id:
                continue
            need = config.pad_pair_clearance(p, net_id, layer)
            if segment_pad_gap(x1, y1, x2, y2, p) - hw < need - NECK_GRAZE_TOL:
                return False
            if holes and p.drill:
                a, b, r = pad_drill_capsule(p)
                if (segment_to_segment_distance(x1, y1, x2, y2, *a, *b) - r - hw
                        < (holes.pad_value(p, layer) or 0.0) - NECK_GRAZE_TOL):
                    return False

    base, nc = _pair_floor(config, net_id, layer)
    if holes and _seg_foreign_via_dist(
            pcb_data, net_id, x1, y1, x2, y2, layer, net_clearances=nc, base_clearance=base,
            config=config) - hw < base - NECK_GRAZE_TOL:
        return False
    d = _seg_foreign_seg_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                              net_clearances=nc, base_clearance=base,
                              track_clearances=getattr(config, 'track_clearances', None) or None,
                              exact=True, config=config)
    if d - hw < base - NECK_GRAZE_TOL:
        return False

    from sense_branch import terminal_sense_dist
    own_l = config.layer_clearance(layer, config.obstacle_clearance(net_id), net_id)
    if terminal_sense_dist(pcb_data, net_id, x1, y1, x2, y2, layer, hw) - hw \
            < own_l - NECK_GRAZE_TOL:
        return False
    return True


def _assign_wide_route_widths(segments, config: GridRouteConfig, net_id: int,
                              obstacles, coord: GridCoord, layer_names,
                              track_margin, necked_down, uniform_width,
                              neck_start: bool, pcb_data=None):
    """Give a wide (power / impedance) route its final widths (#1033).

    `necked_down` (a long trunk re-routed at the neck floor) goes through
    _apply_neckdown_widths, which keeps the net's width wherever it fits --
    capped at the pad's short side within neckdown_length of a pad (#1318) --
    and necks only where it does not. `uniform_width` (a short edge that only routed at a
    stepped-down width, #180) is laid at the net's own width and necked to
    `uniform_width` only where the full width does not fit. Anything else is
    returned unchanged.

    It records nothing in the `design_rules` ledger: it runs per routing
    ATTEMPT (retries, rescues), so a row here would count attempts rather
    than shipped copper. route.py records one
    row per power net from the shipped board instead
    (fab_tiers.replace_power_track_rows).
    """
    _caps = _end_pad_caps(segments, pcb_data, net_id)
    if necked_down:
        segments = _apply_neckdown_widths(segments, config, net_id, obstacles,
                                          coord, layer_names, track_margin,
                                          neck_start=neck_start, end_caps=_caps,
                                          pcb_data=pcb_data)
    elif uniform_width is not None:
        # #1033: the stepped-down width is the width the WHOLE edge could be
        # routed at, not the width every piece of it needs. Lay it at the
        # net's own width and let the neck pass narrow only where the full
        # width does not fit -- the same rule as a long trunk, with the neck
        # at `uniform_width` instead of the layer width. Every piece it keeps
        # wide has passed the same swept-capsule check against the obstacle
        # map that the long-trunk widen-back uses.
        for _s in segments:
            _s.width = config.get_net_track_width(net_id, _s.layer)
        segments = _apply_neckdown_widths(segments, config, net_id, obstacles,
                                          coord, layer_names, track_margin,
                                          neck_start=neck_start,
                                          neck_w=uniform_width, end_caps=_caps,
                                          pcb_data=pcb_data)
    return segments


def _floored_neck_width(config: GridRouteConfig, net_id: int, layer: str,
                        width: float) -> float:
    """`width` as a neck of the net may be drawn on `layer`: inside the
    window of the rule that binds it there (config.rule_width_bounds)."""
    return config.rule_width_bounds(net_id, layer, width)


def _neck_margins(config: GridRouteConfig, net_id: int, widths) -> List[float]:
    """Per-layer A* margins for a neck at `widths` (one per config.layers
    entry), each floored at the net's rule minimum on that layer."""
    return [config._phase_exact_margin(l, _floored_neck_width(config, net_id, l, w))
            for l, w in zip(config.layers, widths)]


def _neck_width_for_net(config: GridRouteConfig, net_id: int, layer: str) -> float:
    """The width a neck-down narrows to on `layer` for this net: a POWER net
    (configured wider than the layer routing width) necks to the LAYER width,
    exactly as always; an IMPEDANCE-width net (layer width above nominal,
    KICAD_IMPEDANCE_NECKDOWN allow, #465) necks to the NOMINAL track width.
    Never below the net's own rule minimum on the layer: a 0.18 mm DDR rule
    is not necked to a 0.1016 mm nominal."""
    lw = config.get_track_width(layer)
    if config.get_net_track_width(net_id, layer) > lw + 1e-9:
        return _floored_neck_width(config, net_id, layer, lw)
    return _floored_neck_width(config, net_id, layer, min(lw, config.track_width))


# #1033: granularity of the piecewise widen-back. A segment that does not fit
# at full width along its whole length is cut into pieces of about this
# length and each piece is tested on its own; consecutive pieces with the
# same verdict are merged back, so a straight run costs at most one extra
# segment per pinch it crosses.
_WIDEN_PIECE_MM = 0.5
# Fit-check guard, in cells, for a piece whose endpoints are NOT grid points:
# rounding an endpoint to its cell can move it by up to sqrt(0.5) ~ 0.7071
# cell (diagonally), so the guard must cover that whole displacement. 0.5 was
# measured insufficient (12/4804 any-angle on-grid and 11/4904 off-grid pieces
# still outside the cell-centre model, worst 0.158 cell); 0.7072 measured 0.
_OFFGRID_FIT_GUARD = 0.7072


def _widen_fitting_pieces(seg, fits, narrow_w, coord=None):
    """`seg` (at its wide width) as a list of collinear pieces: wide where the
    wide body fits, `narrow_w` where it does not, in start->end order.

    Before #1033 the verdict was per SEGMENT, so one pinch anywhere along a
    long straight segment narrowed all of it: a 22 mm pad-to-pad run through
    a single 0.4 mm gap shipped entirely at the 0.127 neck width, and run 32's
    +3V3 carried pad-to-pad runs up to 59 mm at the signal width.

    The fit check rounds endpoints to cells, so:

    * the WHOLE segment is checked unguarded only when both endpoints are
      grid points (then it is tested exactly); an off-grid segment (a pad
      stub, the neck-boundary split) is checked with `_OFFGRID_FIT_GUARD`
      cells of extra margin -- unguarded, 149 of 1516 kept wide were up to
      0.487 cell outside the cell-centre model;
    * a segment running grid point to grid point on an octolinear bearing
      (every A* path segment) is cut only at grid points along it, so each
      piece is tested exactly, unguarded;
    * anything else is cut into equal pieces, each checked with the guard.
      A half-cell guard was not enough (a rounded endpoint can move
      sqrt(0.5) cell); see _OFFGRID_FIT_GUARD."""
    L = _seg_length(seg)
    on_grid = False
    ga = gb = None
    if coord is not None:
        ga = coord.to_grid(seg.start_x, seg.start_y)
        gb = coord.to_grid(seg.end_x, seg.end_y)
        fa = coord.to_float(*ga)
        fb = coord.to_float(*gb)
        on_grid = (abs(fa[0] - seg.start_x) < 1e-6 and abs(fa[1] - seg.start_y) < 1e-6
                   and abs(fb[0] - seg.end_x) < 1e-6 and abs(fb[1] - seg.end_y) < 1e-6)
    if fits(seg, 0.0 if on_grid else _OFFGRID_FIT_GUARD):
        return [seg]
    wide_w = seg.width
    pts = None
    guard = 0.0
    if coord is not None and L > 0:
        dgx, dgy = gb[0] - ga[0], gb[1] - ga[1]
        steps = max(abs(dgx), abs(dgy))
        if on_grid and steps > 1 and (dgx == 0 or dgy == 0 or abs(dgx) == abs(dgy)):
            k = max(1, int(round(_WIDEN_PIECE_MM / (L / steps))))
            ux, uy = dgx // steps, dgy // steps
            idx = list(range(0, steps, k)) + [steps]
            pts = [coord.to_float(ga[0] + ux * i, ga[1] + uy * i) for i in idx]
    if pts is None:
        n = int(math.ceil(L / _WIDEN_PIECE_MM)) if L > 0 else 1
        if n <= 1:
            seg.width = narrow_w
            return [seg]
        dx = (seg.end_x - seg.start_x) / n
        dy = (seg.end_y - seg.start_y) / n
        pts = [(seg.start_x + dx * i, seg.start_y + dy * i) for i in range(n)]
        pts.append((seg.end_x, seg.end_y))
        guard = _OFFGRID_FIT_GUARD
    n = len(pts) - 1
    if n <= 1:
        seg.width = narrow_w
        return [seg]
    flags = [fits(Segment(start_x=pts[i][0], start_y=pts[i][1],
                          end_x=pts[i + 1][0], end_y=pts[i + 1][1],
                          width=wide_w, layer=seg.layer, net_id=seg.net_id),
                  guard)
             for i in range(n)]
    out = []
    i = 0
    while i < n:
        j = i
        while j < n and flags[j] == flags[i]:
            j += 1
        out.append(Segment(start_x=pts[i][0], start_y=pts[i][1],
                           end_x=pts[j][0], end_y=pts[j][1],
                           width=wide_w if flags[i] else narrow_w,
                           layer=seg.layer, net_id=seg.net_id))
        i = j
    return out


def _neck_pass(segments, config: GridRouteConfig, obstacles, coord: GridCoord,
               layer_map: Dict[str, int], track_margin, net_id: int,
               neck_w=None, zone_cap=None, pcb_data=None):
    """Narrow the last neckdown_length mm of the run (the pad is at the list
    END; under ``--escalation off`` at most the pad-entry allowance less the
    taper, _pad_entry_zone_mm, #1452) only where the pad-entry width does not
    fit; beyond that, keep the
    wide width only where the wide clearance fits -- piece by piece (#1033),
    not all-or-nothing per segment. Never re-widens an already-narrow segment
    (so a second pass from the other end preserves the first pass's neck).
    track_margin may be a scalar or a per-layer list (#156). `neck_w`
    overrides the neck width (the short-edge path necks to the width its edge
    routed at, #1033).

    #1318: the neck zone used to be narrowed WHOLE, fit or not, so a short
    edge -- a 1 mm pin-to-pin run or a 1.2 mm pad-to-via drop at a 0.5 mm
    LQFP, all of it inside 2.5 mm of a pad -- shipped at the neck width end
    to end. In the zone the run is now laid at the pad-entry width,
    min(its width, `zone_cap`) (`zone_cap` is the short side of the pad the
    run lands on at this end, None for a via or track end), and necked only
    where that width does not fit, by the same swept-capsule test as the
    widen-back beyond it. A piece that test refuses, in the zone or beyond it,
    is kept wide when it clears exactly (_neck_zone_exact_fits, given
    `pcb_data`): the grid test rounds, so it refused pad entries that clear,
    and a track 0.01 mm wider than its neck had its own width and the neck's
    by turns along its whole way."""
    def _asks(margin):
        def f(s, guard=0.0):
            li = layer_map.get(s.layer, 0)
            return (_segment_fits_wide(s, obstacles, coord, li, _margin_at(margin, li) + guard)
                    or (pcb_data is not None
                        and _neck_zone_exact_fits(s, pcb_data, net_id, config)))
        return f

    fits, _zone_fits = _asks(track_margin), {}

    def _zone(seg, narrow_w):
        zw = seg.width if zone_cap is None else min(seg.width, zone_cap)
        if zw <= narrow_w + 1e-9:
            seg.width = narrow_w
            return [seg]
        if zw not in _zone_fits:
            _zone_fits[zw] = (fits if abs(zw - seg.width) <= 1e-9
                              else _asks(config.track_margins_for_width(zw)))
        seg.width = zw
        return _widen_fitting_pieces(seg, _zone_fits[zw], narrow_w, coord)

    zone_len = _pad_entry_zone_mm(config)
    out = []  # built in reverse (pad-first)
    cum = 0.0
    for seg in reversed(segments):
        narrow_w = (_floored_neck_width(config, net_id, seg.layer, neck_w)
                    if neck_w is not None
                    else _neck_width_for_net(config, net_id, seg.layer))
        length = _seg_length(seg)
        if seg.width <= narrow_w:
            out.append(seg)
        elif cum >= zone_len:
            out.extend(reversed(_widen_fitting_pieces(seg, fits, narrow_w, coord)))
        elif cum + length > zone_len:
            # Straddles the neck boundary: split there (the far piece,
            # touching the pad side, is zone_len - cum long)
            near, far = _split_segment_at(seg, zone_len - cum)
            out.extend(reversed(_zone(far, narrow_w)))
            out.extend(reversed(_widen_fitting_pieces(near, fits, narrow_w, coord)))
        else:
            out.extend(reversed(_zone(seg, narrow_w)))
        cum += length
    out.reverse()
    return out


def _apply_neckdown_widths(segments, config: GridRouteConfig, net_id: int,
                           obstacles, coord: GridCoord, layer_names: List[str],
                           track_margin, neck_start: bool = False,
                           neck_w=None, end_caps=(None, None), pcb_data=None):
    """Assign widths to a neck-down route (issue #72).

    The path was routed at the layer's default width because the power width
    did not fit. Segments within config.neckdown_length of the target pad
    (the END of the list; also the start when neck_start is set, for routes
    that end on pads at both ends) go to the pad-entry width -- the power
    width capped at that end's pad short side (`end_caps`, #1318) -- where it
    fits and stay narrow where it does not; farther segments return to the
    power width wherever the wide clearance fits, with an optional stepped
    taper at each narrow->wide transition. With `pcb_data`, a zone piece the
    grid test refuses is kept at the pad-entry width where it clears exactly
    (_neck_zone_exact_fits).

    Returns a new segment list (segments may be split for the taper).
    """
    layer_map = {name: i for i, name in enumerate(layer_names)}

    def _nw(layer):
        return (_floored_neck_width(config, net_id, layer, neck_w)
                if neck_w is not None
                else _neck_width_for_net(config, net_id, layer))

    out = _neck_pass(segments, config, obstacles, coord, layer_map, track_margin,
                     net_id, neck_w=neck_w, zone_cap=end_caps[1], pcb_data=pcb_data)
    if neck_start:
        out = _flip_segments(_neck_pass(_flip_segments(out), config, obstacles,
                                        coord, layer_map, track_margin, net_id,
                                        neck_w=neck_w, zone_cap=end_caps[0],
                                        pcb_data=pcb_data))
    wide_flags = [s.width > _nw(s.layer) for s in out]

    # Suppress short wide islands (a wide run between narrow pinches that is
    # barely longer than its tapers just adds notch noise)
    min_island = 2 * config.neckdown_taper_length
    i = 0
    while i < len(out):
        if not wide_flags[i]:
            i += 1
            continue
        j = i
        run_len = 0.0
        while j < len(out) and wide_flags[j]:
            run_len += _seg_length(out[j])
            j += 1
        is_island = i > 0 and j < len(out)  # narrow (or pad) on both sides
        if is_island and run_len <= min_island:
            for k in range(i, j):
                out[k].width = _nw(out[k].layer)
                wide_flags[k] = False
        i = j

    if config.neckdown_taper_length <= 0:
        return out

    # Stepped taper wherever a wide segment meets a narrow one on the same
    # layer: carve the wide segment's adjoining end into width steps. It is
    # for the eye alone (at 10 GHz half a millimetre of it leaves 99 % of the
    # reflection), so a change by up to a fifth, what a fab may miss a track's
    # width by, is drawn as one. A short track gets fewer steps, not shorter
    # ones.
    TAPER_STEPS = 4
    step_len = config.neckdown_taper_length / TAPER_STEPS

    def _taper_pieces(seg, narrow_end: str):
        """Split seg into [body + taper steps]; narrow_end is 'start' or 'end'."""
        narrow_w = _nw(seg.layer)
        wide_w = seg.width
        steps = min(TAPER_STEPS, int(_seg_length(seg) / 3 / step_len + 1e-9))
        if not steps or narrow_w > 0.8 * wide_w - 1e-9:
            return [seg]
        taper_len = steps * step_len
        flipped = narrow_end == 'start'
        if flipped:  # work as if the narrow side is at the end
            seg = Segment(start_x=seg.end_x, start_y=seg.end_y,
                          end_x=seg.start_x, end_y=seg.start_y,
                          width=seg.width, layer=seg.layer, net_id=seg.net_id)
        body, taper = _split_segment_at(seg, taper_len)
        if body is None:
            return [seg]
        pieces = [body]
        remaining = taper
        for s in range(steps):
            if s < steps - 1 and _seg_length(remaining) > step_len:
                piece, remaining = _split_segment_at(remaining, _seg_length(remaining) - step_len)
            else:
                piece, remaining = remaining, None
            piece.width = wide_w + (narrow_w - wide_w) * (s + 1) / (steps + 1)
            pieces.append(piece)
            if remaining is None:
                break
        if flipped:  # restore original direction and order
            pieces = [Segment(start_x=p.end_x, start_y=p.end_y,
                              end_x=p.start_x, end_y=p.start_y,
                              width=p.width, layer=p.layer, net_id=p.net_id)
                      for p in reversed(pieces)]
        return pieces

    tapered = []
    for i, seg in enumerate(out):
        if not wide_flags[i]:
            tapered.append(seg)
            continue
        narrow_after = (i + 1 < len(out) and not wide_flags[i + 1]
                        and out[i + 1].layer == seg.layer)
        narrow_before = (i > 0 and not wide_flags[i - 1]
                         and out[i - 1].layer == seg.layer)
        pieces = [seg]
        if narrow_after:
            pieces = _taper_pieces(seg, 'end')
        if narrow_before:
            head = _taper_pieces(pieces[0], 'start')
            pieces = head + pieces[1:]
        tapered.extend(pieces)
    return tapered
