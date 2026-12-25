"""
Plane Region Connector - Detects and routes between disconnected plane regions.

After power planes are created, regions may be effectively split due to vias and
traces from other nets cutting through the plane. This module detects disconnected
regions and routes wide, short tracks between them to ensure electrical continuity.
"""
from __future__ import annotations

import env_knobs
from typing import List, Optional, Tuple, Dict, Set
from collections import deque
import math

import numpy as np

from kicad_parser import (PCBData, Via, Segment, Pad, POSITION_DECIMALS,
                          pad_drill_circles, pad_is_plated_through)
from routing_config import GridRouteConfig, GridCoord
from routing_utils import (point_in_pad_rect, pad_rect_halfspan, filter_cells_in_pad_rect,
                           segment_blocked_cells_array)
from geometry_utils import UnionFind
from bresenham_utils import walk_line
from obstacle_map import (add_board_edge_obstacles, add_user_keepout_obstacles,
                          add_rule_area_keepout_obstacles, add_pour_barrier_obstacles,
                          _batch_cells_one_layer, _batch_vias, _interior_run_rows,
                          block_track_cells_near_drills, resolve_hole_clearance,
                          block_track_cells_near_override_pad_holes, _pad_has_copper,
                          block_via_cells_near_npth_floors, via_floor_npth_holes)
from plane_obstacle_builder import (
    _precompute_circle_offsets, _foreign_filled_graphic_interiors,
    _batch_block_circles_via, _batch_block_circles_cell
)

import sys
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from grid_router import GridObstacleMap, GridRouter
from single_ended_routing import _track_margin_for_width
from area_clearance import (composed_builder as _area_composed_builder,
                            compose_route_stamp as _area_compose_route_stamp)
import routing_defaults as defaults


def _collect_anchor_points(
    net_id: int,
    zone_bounds: Tuple[float, float, float, float],
    pcb_data: PCBData,
    coord: GridCoord,
    zone_layers: Set[str],
    routing_layers: List[str]
) -> Tuple[List[Tuple[float, float]], List[Tuple[int, int]]]:
    """
    Collect anchor points (vias and pads) for flood fill connectivity analysis.

    Args:
        net_id: Net ID of the plane
        zone_bounds: (min_x, min_y, max_x, max_y) of the zone area
        pcb_data: PCB data with vias and pads
        coord: Grid coordinate converter
        zone_layers: Layers that have zones for this net
        routing_layers: All copper layers for routing

    Returns:
        Tuple of (anchor_points, anchor_grid_points)
    """
    min_x, min_y, max_x, max_y = zone_bounds
    anchor_points: List[Tuple[float, float]] = []
    anchor_grid_points: List[Tuple[int, int]] = []
    seen_anchors: Set[Tuple[float, float]] = set()

    def via_connects_layer(via, layer: str) -> bool:
        """Check if a via connects to a given layer -- by its TYPE (found
        reviewing #1268): a through via on every routing layer whatever pair
        it carries, a typed blind/micro via on the run between its ends."""
        from geometry_utils import via_on_layer
        return via_on_layer(via, layer) and (
            layer in routing_layers or layer in (via.layers or ()))

    # Add vias of our net that touch any zone layer
    for via in pcb_data.vias:
        # #1279: a protected sense branch joins its net at its join pad only,
        # so its member vias and sense pads never anchor a region.
        if via.net_id != net_id or getattr(via, 'sense', ''):
            continue
        touches_zone = any(via_connects_layer(via, zl) for zl in zone_layers)
        if not touches_zone:
            continue
        if min_x <= via.x <= max_x and min_y <= via.y <= max_y:
            key = (round(via.x, POSITION_DECIMALS), round(via.y, POSITION_DECIMALS))
            if key not in seen_anchors:
                seen_anchors.add(key)
                anchor_points.append((via.x, via.y))
                anchor_grid_points.append(coord.to_grid(via.x, via.y))

    # Add pads of our net on any zone layer
    for pad in pcb_data.pads_by_net.get(net_id, []):
        if getattr(pad, 'sense', ''):
            continue    # #1279 (see the vias above)
        touches_zone = '*.Cu' in pad.layers or any(zl in pad.layers for zl in zone_layers)
        if not touches_zone:
            continue
        if min_x <= pad.global_x <= max_x and min_y <= pad.global_y <= max_y:
            key = (round(pad.global_x, POSITION_DECIMALS), round(pad.global_y, POSITION_DECIMALS))
            if key not in seen_anchors:
                seen_anchors.add(key)
                anchor_points.append((pad.global_x, pad.global_y))
                anchor_grid_points.append(coord.to_grid(pad.global_x, pad.global_y))

    return anchor_points, anchor_grid_points


def _collect_cross_layer_points(
    net_id: int,
    pcb_data: PCBData,
    routing_layers: List[str]
) -> List[Tuple[float, float, Set[str]]]:
    """
    Collect cross-layer connection points (vias and through-hole pads) for connectivity analysis.

    Args:
        net_id: Net ID of the plane
        pcb_data: PCB data with vias and pads
        routing_layers: All copper layers for routing

    Returns:
        List of (x, y, connected_layers) tuples
    """
    def get_via_connected_layers(via) -> Set[str]:
        """Get all layers a via connects to -- by its TYPE (found reviewing
        #1268): every routing layer for a through via whatever pair it carries,
        the run between the ends of a typed blind/micro via (not just its two
        ends)."""
        from geometry_utils import via_copper_layers
        return set(via_copper_layers(via, routing_layers))

    cross_layer_points: List[Tuple[float, float, Set[str]]] = []

    # #1279: a protected sense branch's member vias and sense pads never carry
    # the plane from one layer to another (they join the net at the join pad).
    for via in pcb_data.vias:
        if via.net_id == net_id and not getattr(via, 'sense', ''):
            cross_layer_points.append((via.x, via.y, get_via_connected_layers(via)))

    for pad in pcb_data.pads_by_net.get(net_id, []):
        if getattr(pad, 'sense', ''):
            continue
        if '*.Cu' in pad.layers:  # Through-hole pad
            cross_layer_points.append((pad.global_x, pad.global_y, set(routing_layers)))

    return cross_layer_points


def _zone_interior_cells(
    net_id: int,
    layer: str,
    pcb_data: PCBData,
    coord: GridCoord,
    bounds_grid: Tuple[int, int, int, int],
) -> Optional[Set[Tuple[int, int]]]:
    """Grid cells whose centers lie inside ANY of this net's zone OUTLINES on
    `layer` (scanline rasterization, O(rows x edges) per polygon).

    The connectivity flood used to traverse every unblocked cell in the zone
    BOUNDS -- including empty space with no copper at all -- so a plane split
    into multiple outline islands (castor_pollux +3.3V: 3 outlines sharing
    In2.Cu with +3.3VA) graded as ONE region and the repair never bridged it
    (#217/#189 false 'fully connected'). Zone-layer traversal must stay
    inside the net's own outlines; same-net tracks crossing the gaps remain
    traversable via net_segment_cells.

    Returns None when the net has no zone polygons on the layer (caller keeps
    the legacy unrestricted flood -- e.g. zones not present in pcb_data).
    """
    polys = [z.polygon for z in (getattr(pcb_data, 'zones', None) or [])
             if z.net_id == net_id and z.layer == layer
             and getattr(z, 'polygon', None) and len(z.polygon) >= 3]
    if not polys:
        return None
    min_gx, max_gx, min_gy, max_gy = bounds_grid
    inside: Set[Tuple[int, int]] = set()
    for poly in polys:
        for gy in range(min_gy, max_gy + 1):
            _, y = coord.to_float(0, gy)
            xs = []
            n = len(poly)
            for i in range(n):
                x1, y1 = poly[i]
                x2, y2 = poly[(i + 1) % n]
                if (y1 <= y < y2) or (y2 <= y < y1):
                    xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
            xs.sort()
            for k in range(0, len(xs) - 1, 2):
                gx_lo, _ = coord.to_grid(xs[k], y)
                gx_hi, _ = coord.to_grid(xs[k + 1], y)
                for gx in range(max(gx_lo, min_gx), min(gx_hi, max_gx) + 1):
                    inside.add((gx, gy))
    return inside


def _build_layer_blocked_set(
    layer: str,
    net_id: int,
    pcb_data: PCBData,
    coord: GridCoord,
    layer_clearance: float
) -> Tuple[Set[Tuple[int, int]], Set[Tuple[int, int]]]:
    """
    Build blocked set and net segment cells for a single layer.

    Args:
        layer: Layer name to build blocked set for
        net_id: Net ID of the plane (excluded from blocking)
        pcb_data: PCB data
        coord: Grid coordinate converter
        layer_clearance: Clearance for zone fill

    Returns:
        Tuple of (blocked_cells, net_segment_cells)
    """
    blocked: Set[Tuple[int, int]] = set()

    # Block cells for other nets' vias
    for via in pcb_data.vias:
        if via.net_id == net_id:
            continue
        via_block_radius = max(1, coord.to_grid_dist(via.size / 2 + layer_clearance))
        gx, gy = coord.to_grid(via.x, via.y)
        for dx in range(-via_block_radius, via_block_radius + 1):
            for dy in range(-via_block_radius, via_block_radius + 1):
                if dx * dx + dy * dy <= via_block_radius * via_block_radius:
                    blocked.add((gx + dx, gy + dy))

    # Block cells for other nets' segments on this layer
    for seg in pcb_data.segments:
        if seg.net_id == net_id:
            continue
        if seg.layer != layer:
            continue
        seg_block_radius = max(1, coord.to_grid_dist(seg.width / 2 + layer_clearance))
        _block_segment_cells(blocked, seg, coord, seg_block_radius)

    # Block cells for other nets' pads that touch this layer
    for pad_net_id, pads in pcb_data.pads_by_net.items():
        if pad_net_id == net_id:
            continue
        for pad in pads:
            if layer not in pad.layers and '*.Cu' not in pad.layers:
                continue
            _block_pad_cells(blocked, pad, coord, layer_clearance)

    # Mark cells along same-net segments as connected
    net_segment_cells: Set[Tuple[int, int]] = set()
    for seg in pcb_data.segments:
        if seg.net_id != net_id:
            continue
        if seg.layer != layer:
            continue
        _add_segment_cells(net_segment_cells, seg, coord)

    return blocked, net_segment_cells


def _point_in_copperpour_keepout(pcb_data, x: float, y: float,
                                 plane_layer: str) -> bool:
    """Is (x,y) inside a (copperpour not_allowed) rule area on `plane_layer`?

    Even-odd over outline + holes, the same rule ZoneFillModel stamps with.
    """
    from check_connected import point_in_polygon
    for ko in (getattr(pcb_data.board_info, 'keepouts', None) or []):
        if ko.get('copper_pour_allowed', True):
            continue
        kls = ko.get('layers') or set()
        if kls and plane_layer not in kls and '*.Cu' not in kls and \
                not (plane_layer in ('F.Cu', 'B.Cu') and
                     ({'F&B.Cu', 'F&B'} & kls)):
            continue
        outline = ko.get('polygon') or []
        if len(outline) < 3 or not point_in_polygon(x, y, outline):
            continue
        inside = True
        for hole in (ko.get('holes') or []):
            if len(hole) >= 3 and point_in_polygon(x, y, hole):
                inside = not inside
        if inside:
            return True
    return False


def _net_has_pourable_anchor(pcb_data, net_id: int, plane_layer: str) -> bool:
    """Can the pour on `plane_layer` reach ANY same-net anchor? (#499)

    KiCad's island removal only runs when at least one fill island is anchored.
    With nothing anchored it keeps EVERY island rather than deleting the whole
    fill -- verified against KiCad 10 on a kbic65-geometry board: with a GND pad
    F.Cu fills as 1 island (4 unanchored strips deleted), with the pad removed
    the same board fills as 5 (none deleted).

    kbic65 is exactly that case: GND has 3 pads and 0 vias, and ALL THREE sit
    inside the board's copperpour keep-out band (y 35.7-67.5), so no island can
    ever touch an anchor. All 482 of its islands survive and 199 are DRC-flagged
    isolated_copper -- while we assumed mode 0 had deleted them, so plane repair
    skipped them and the post-write kicad-oracle inherited 483 links to weld one
    at a time (the board's 6905s chain).

    An anchor inside a copperpour keep-out anchors NOTHING: no copper is poured
    there to touch it.
    """
    # #803: this answer is COPPER-DEPENDENT -- it tallies pcb_data.vias and
    # pcb_data.segments below -- and the comment further down says so outright
    # ("the ordinary mid-chain state of an inner plane BEFORE its stitching vias
    # exist"). It was cached with NO invalidation at all, so the first answer,
    # computed before that copper existed, was frozen for the rest of the run.
    # Token it on copper content, exactly like _tap_spatial_index and
    # _net_conn_graph: counts alone are not enough because the stub-debris trim
    # and rip/restore both REMOVE copper, so a count can return to a cached
    # value with different content.
    segs, vias = pcb_data.segments, pcb_data.vias
    token = (len(segs), len(vias), id(segs), id(vias),
             sum(map(id, segs)), sum(map(id, vias)))
    cache = getattr(pcb_data, '_pourable_anchor_cache', None)
    if cache is None or cache[0] != token:
        cache = (token, {})
        try:
            pcb_data._pourable_anchor_cache = cache
        except Exception:
            pass
    cache = cache[1]
    key = (net_id, plane_layer)
    if key in cache:
        return cache[key]

    # Count anchors on this layer, and how many are POURABLE (outside every
    # copperpour keep-out). The distinction matters: a net with NO anchors at
    # all on this layer is the ordinary mid-chain state of an inner plane
    # before its stitching vias exist, and must keep the existing behaviour --
    # flipping it would enable orphan joining across the corpus (measured: 24
    # of 176 net/layer pairs, on boards with no keep-outs at all) and ship the
    # copper clutter the mode-0 policy exists to avoid. Only a net whose
    # anchors ALL sit inside a keep-out is the kbic65 case.
    total = pourable = 0

    def _tally(x, y):
        nonlocal total, pourable
        total += 1
        if not _point_in_copperpour_keepout(pcb_data, x, y, plane_layer):
            pourable += 1

    for v in getattr(pcb_data, 'vias', []) or []:
        if v.net_id == net_id:
            _tally(v.x, v.y)
    for pad in (pcb_data.pads_by_net.get(net_id, []) or []):
        lay = pad.layers or []
        if pad.drill > 0 or plane_layer in lay or '*.Cu' in lay:
            _tally(pad.global_x, pad.global_y)
    for sg in getattr(pcb_data, 'segments', []) or []:
        if sg.net_id == net_id and sg.layer == plane_layer:
            _tally(sg.start_x, sg.start_y)

    # "Has a pourable anchor" is True when there is nothing to judge (total 0),
    # so callers fall back to the existing mode-0 policy in that case.
    found = pourable > 0 or total == 0
    cache[key] = found
    return found


def _island_kept_by_filler(pcb_data, net_id: int, plane_layer: str, patch,
                           coord, analysis_grid_step: float,
                           own_copper=None, touched=None) -> bool:
    """Would KiCad's filler KEEP the fill at this modeled orphan patch? (#350)

    island_removal_mode deletes only ISOLATED fragments -- a fragment touching
    even one same-net pad/via/track is kept (and then DRC-flagged against the
    rest of the net). The sweep's real-world catch (#217 castor +3.3VA, a
    mode-0 zone!) is exactly that class: the anchor exists physically but its
    cells are blocked in the coarse model, so the flood never seeds and the
    patch LOOKS bare. So: a patch with a same-net item on or near it is
    joinable under ANY mode; only a truly bare patch follows the zone's
    removal mode (mode 0, the KiCad default, deletes it -- joining would ship
    copper to fill that will never be poured; mode 1 keeps it; mode 2 keeps
    it at or above island_area_min). The owning zone is the highest-priority
    own-net zone containing the patch; a patch outside every parsed outline
    keeps the old always-join behavior.

    ``own_copper`` = (vias, segments): the net's own, in board order, from a
    caller that asks about many patches of one board (`_net_copper`); the
    board's whole lists otherwise. Only the net's items are read either way.

    ``touched``: whether a same-net item stands on the patch, from a caller
    that has the fill itself to ask (`own_copper_components`). The probe
    below reads the coarse grid, two cells round: a via beyond a foreign
    track is "on" the island this side of it.
    """
    from check_connected import point_in_polygon

    # Same-net item on/near the patch => not an isolated island, always kept.
    # Anchors sit in cells the model BLOCKS (that is why the flood never saw
    # them), so probe a 2-cell neighborhood around each item, not membership.
    def _near_patch(x, y) -> bool:
        cgx, cgy = coord.to_grid(x, y)
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                if (cgx + dx, cgy + dy) in patch:
                    return True
        return False

    if touched:
        return True
    _vias, _segs = (((), ()) if touched is not None else own_copper
                    if own_copper is not None
                    else (pcb_data.vias, pcb_data.segments))
    for v in _vias:
        if v.net_id == net_id and _near_patch(v.x, v.y):
            return True
    for p in (pcb_data.pads_by_net.get(net_id, []) if touched is None else ()):
        if (p.drill > 0 or plane_layer in (p.layers or [])
                or '*.Cu' in (p.layers or [])) and _near_patch(p.global_x, p.global_y):
            return True
    for s in _segs:
        if s.net_id == net_id and s.layer == plane_layer and (
                _near_patch(s.start_x, s.start_y) or _near_patch(s.end_x, s.end_y)):
            return True

    # Owner lookup samples SEVERAL spread cells, not one arbitrary cell
    # (#612): raster patches include cells rounded onto the zone outline,
    # where point_in_polygon returns False -- an unlucky single sample then
    # found no owner and defaulted to "keep", promoting filler-erased
    # islands to joinable regions. The median-of-sorted cells are interior.
    _cells = sorted(patch)
    _samples = {_cells[len(_cells) // 2], _cells[len(_cells) // 4],
                _cells[(3 * len(_cells)) // 4], _cells[0], _cells[-1]}
    owner = None
    for (sgx, sgy) in _samples:
        x, y = coord.to_float(sgx, sgy)
        for z in (getattr(pcb_data, 'zones', []) or []):
            if z.net_id == net_id and z.layer == plane_layer \
                    and getattr(z, 'polygon', None) \
                    and point_in_polygon(x, y, z.polygon):
                if owner is None or getattr(z, 'priority', 0) > getattr(owner, 'priority', 0):
                    owner = z
        if owner is not None:
            break
    if owner is None:
        return True
    mode = getattr(owner, 'island_removal_mode', 0)
    if mode == 1:
        return True
    if mode == 2:
        patch_area = len(patch) * analysis_grid_step * analysis_grid_step
        return patch_area >= getattr(owner, 'island_area_min', 0.0)
    # mode 0 deletes truly isolated islands -- but ONLY when the net has an
    # island to keep. KiCad's removal is relative to the net's anchored fill;
    # with NO reachable anchor it keeps every island instead of erasing the
    # whole pour (#499, verified on KiCad 10). Assuming deletion there hides
    # real disconnected copper from plane repair.
    if not _net_has_pourable_anchor(pcb_data, net_id, plane_layer):
        return True
    return False  # mode 0: the filler deletes truly isolated islands


def _net_copper(pcb_data, net_id):
    """(vias, segments) of ``net_id``, in board order: what
    `_island_kept_by_filler` reads of the board's copper, found once for the
    many patches one region discovery asks about (it lays no copper)."""
    return ([v for v in pcb_data.vias if v.net_id == net_id],
            [s for s in pcb_data.segments if s.net_id == net_id])


def _anchor_key(x, y):
    return round(x, POSITION_DECIMALS), round(y, POSITION_DECIMALS)


def _anchor_layers(pcb_data, net_id, layers):
    """{_anchor_key: the ones of `layers`, in their order, on which the net's
    vias and pads at that place have copper}."""
    from geometry_utils import via_on_layer
    from kicad_parser import pad_is_plated_through
    on: Dict[Tuple[float, float], Set[str]] = {}
    for v in pcb_data.vias:
        if v.net_id == net_id:
            on.setdefault(_anchor_key(v.x, v.y), set()).update(
                l for l in layers if via_on_layer(v, l))
    for p in pcb_data.pads_by_net.get(net_id, []):
        whole = pad_is_plated_through(p) or '*.Cu' in (p.layers or ())
        on.setdefault(_anchor_key(p.global_x, p.global_y), set()).update(
            l for l in layers if whole or l in (p.layers or ()))
    return {k: [l for l in layers if l in s] for k, s in on.items()}


def _conductors(pcb_data, net_id):
    """The net's own copper by what touches what, the pour aside, as the
    connectivity check reads it: ({_anchor_key of a via or pad: conductor},
    [(segment, conductor)]), copper art left out."""
    from check_connected import check_net_connectivity
    segs = [s for s in pcb_data.segments if s.net_id == net_id]
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    pads = list(pcb_data.pads_by_net.get(net_id, []))
    graph = check_net_connectivity(net_id, segs, vias, pads, [], return_graph=True,
                                   pcb_data=pcb_data).get('graph') or {}
    uf = UnionFind()
    for a, b in graph.get('edges') or ():
        uf.union(a, b)
    at = {}
    for items, repr_, where in (
            (pads, graph.get('pad_index_repr') or {}, lambda p: (p.global_x, p.global_y)),
            (vias, graph.get('via_index_repr') or {}, lambda v: (v.x, v.y))):
        for i in sorted(repr_):
            k = _anchor_key(*where(items[i]))
            if k in at:             # (two at one place: one conductor)
                uf.union(at[k], repr_[i])
            at[k] = repr_[i]
    return ({k: uf.find(r) for k, r in at.items()},
            [(s, uf.find(2 * i)) for i, s in enumerate(segs)
             if not getattr(s, 'graphic', False)])


def _labels_along(m, seg):
    """The fill components of model `m` on the way of `seg`'s centre line,
    read a cell apart."""
    n = max(1, int(math.ceil(math.hypot(seg.end_x - seg.start_x,
                                        seg.end_y - seg.start_y) / m.cell)))
    t = np.arange(n + 1) / n
    i = np.floor((seg.start_x + (seg.end_x - seg.start_x) * t - m.x0)
                 / m.cell).astype(np.int64)
    j = np.floor((seg.start_y + (seg.end_y - seg.start_y) * t - m.y0)
                 / m.cell).astype(np.int64)
    ok = (i >= 0) & (i < m.nx) & (j >= 0) & (j < m.ny)
    return [int(k) for k in np.unique(m.labels[i[ok], j[ok]]) if k > 0]


def _regions_from_fill_models(net_id, pcb_data, coord, plane_layer,
                              zone_layers, models_by_layer, anchor_points,
                              zone_bounds, analysis_grid_step):
    """Regions from the cached ZoneFillModel components (#479): fill-fidelity
    islands, unioned through same-net copper (segments on zone layers, vias,
    plated THT barrels), with anchors grouped by island and pad-less orphan
    islands kept above the same area bar as the raster path. Returns
    (region_anchors, region_cells) or None to fall back to the raster floods.
    Perf: models are already cached (the _comp_at gate builds them); the
    coarse region-cell sets come from one vectorized label gather per model.
    """
    from kicad_parser import pad_is_plated_through
    plane_models = models_by_layer.get(plane_layer) or []
    if not plane_models:
        return None

    # A fixed layer order (#1398). The caller hands a set of layer-name
    # strings, whose iteration order follows PYTHONHASHSEED; the anchor
    # attribution below takes the FIRST layer whose island an anchor touches,
    # so a hash-ordered walk made the discovered regions (and the joins
    # routed from them) differ from one process to the next.
    zone_layers = sorted(zone_layers)

    min_x, min_y, max_x, max_y = zone_bounds
    min_gx, min_gy = coord.to_grid(min_x, min_y)
    max_gx, max_gy = coord.to_grid(max_x, max_y)

    def _comp_key_at(layer, x, y, size=0.7):
        for m in models_by_layer.get(layer, []):
            c = m.query_component(x, y, size=size)
            if c is not None and c > 0:
                return (id(m), c)
        return None

    gxs = np.arange(min_gx, max_gx + 1)
    gys = np.arange(min_gy, max_gy + 1)
    if gxs.size == 0 or gys.size == 0:
        return None

    def _gather_cells(models, colocated=None):
        """Coarse-grid cells per fill component: one vectorized gather of
        each model's label array at the analysis-grid cell centres.

        `colocated`, when given, also collects (key_a, key_b) pairs for
        components that share a coarse cell: on ONE net and ONE layer that is
        one conductor split across two fills, so the caller unions them.
        Storing the first key per cell (union is transitive) instead of a set
        per cell costs ~60MB less on a board-wide pour, for the same answer.
        Coarse sampling can only MISS an overlap -- the over-split direction
        this module already prefers -- never invent one. Off for the #612
        raster-fallback sweep, which only needs the cell map.
        """
        out: Dict[tuple, Set[Tuple[int, int]]] = {}
        first_key_by_cell: Dict[Tuple[int, int], tuple] = {}
        for m in models:
            ix = ((gxs * coord.grid_step - m.x0) / m.cell).astype(np.int64)
            iy = ((gys * coord.grid_step - m.y0) / m.cell).astype(np.int64)
            ok_x = (ix >= 0) & (ix < m.nx)
            ok_y = (iy >= 0) & (iy < m.ny)
            lab = np.zeros((gxs.size, gys.size), dtype=m.labels.dtype)
            sel_x = np.where(ok_x)[0]
            sel_y = np.where(ok_y)[0]
            if sel_x.size == 0 or sel_y.size == 0:
                continue
            lab[np.ix_(sel_x, sel_y)] = m.labels[ix[sel_x][:, None], iy[sel_y]]
            nz = np.nonzero(lab)
            for ii, jj in zip(nz[0].tolist(), nz[1].tolist()):
                _key = (id(m), int(lab[ii, jj]))
                _cell = (int(gxs[ii]), int(gys[jj]))
                out.setdefault(_key, set()).add(_cell)
                if colocated is not None:
                    _prev = first_key_by_cell.setdefault(_cell, _key)
                    if _prev != _key:
                        colocated.append((_prev, _key))
        return out

    # Coarse-grid cells per plane-layer fill component. Regions/join seeds
    # are built from THESE only; other poured layers are gathered later for
    # the #611 report-only orphan scan.
    colocated_pairs: List[Tuple[tuple, tuple]] = []
    cells_by_comp = _gather_cells(plane_models, colocated_pairs)

    if not cells_by_comp:
        return None

    # Union islands through same-net copper: every island one CONDUCTOR of the
    # net touches is one with the others it touches. The conductors are the
    # connectivity check's (_conductors), so two vias on one pad, a track that
    # ends in the side of another and a strap of many segments over a gap
    # (#513 item 8) join what they join on the board. Read off end points that
    # coincide they did not, and a net joined through a part's pad was
    # "split": a strap laid over it, and again at the next pass.
    uf = UnionFind()

    # CO-LOCATED islands are ONE piece of copper. A ZoneFillModel is built per
    # ZONE and labels that zone's fill in isolation, but KiCad merges the fills
    # of same-net zones on the same layer into a single pour -- so a patch pour
    # dropped inside a board-wide pour yields two island keys over the very same
    # copper, and nothing below ever unions them (the segment-chain and barrel
    # passes both credit one key per layer). The join loop then sees a split
    # that does not exist: it picks the pair at distance ~0, the A* answers with
    # a zero-length or 0.1mm "strap", and the pair is burned as UNVERIFIED.
    # Measured on neo6502 GND (27 sub-mm priority-16962 patch pours inside the
    # board-wide F.Cu pour): 42 model regions where the fill-aware grader counts
    # 13 components. Two models predicting fill at the SAME point means copper
    # exists there in both fills, which on one net and one layer is one
    # conductor -- so union them. Coarse sampling can only MISS an overlap
    # (the over-split direction this module already prefers), never invent one.
    # KEPT (with the material-predicate seeding below, deliberately as a PAIR).
    # Both answer "what counts as one region": this unions two fills that
    # predict copper at the same point on one net and one layer, and the
    # `validity`/`_on_material` predicates gate a join seed on being ON that
    # region. They were developed and tuned together; reverting one half
    # leaves the predicate judging a more-fragmented region view than it was
    # measured against -- a combination that existed in neither branch.
    _colo_uf = UnionFind()          # co-located unions ONLY, for the log line
    for _ka, _kb in colocated_pairs:
        uf.union(_ka, _kb)
        _colo_uf.union(_ka, _kb)
    n_islands = len({_colo_uf.find(_ck) for _ck in cells_by_comp})

    _layer_order = [plane_layer] + [l for l in zone_layers if l != plane_layer]
    _on = _anchor_layers(pcb_data, net_id, _layer_order)
    _conductor_of, _net_segs = _conductors(pcb_data, net_id)
    _islands_of: Dict[int, Set[tuple]] = {}

    def _touch(conductor, key):
        if key is not None:
            _islands_of.setdefault(conductor, set()).add(key)

    for s, _c in _net_segs:
        if s.layer not in zone_layers:
            continue  # island-touch tests only make sense on zone layers
        for (ex, ey) in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            _touch(_c, _comp_key_at(s.layer, ex, ey, size=s.width))
        # (and what it crosses between its ends: own copper is no gap in the
        # pour, so the track lies in every island on its way)
        for m in models_by_layer.get(s.layer, []):
            for lb in _labels_along(m, s):
                _touch(_c, (id(m), lb))
    for v in pcb_data.vias:
        if v.net_id == net_id:
            _k = _anchor_key(v.x, v.y)
            for layer in _on.get(_k, ()):
                _touch(_conductor_of.get(_k), _comp_key_at(
                    layer, v.x, v.y, size=v.size))
    for p in pcb_data.pads_by_net.get(net_id, []):
        _k = _anchor_key(p.global_x, p.global_y)
        for layer in _on.get(_k, ()):
            _touch(_conductor_of.get(_k), _comp_key_at(
                layer, p.global_x, p.global_y,
                size=0.7 if pad_is_plated_through(p) else 0.15))
    _islands_of.pop(None, None)
    for _ik in _islands_of.values():
        _il = sorted(_ik)
        for _k2 in _il[1:]:
            uf.union(_il[0], _k2)

    # Group anchors by the island their conductor touches. An anchor stands on
    # the layers its via or pad has copper on: a pad of one face says nothing
    # about the fill of another under it, and a bare island there is KiCad's
    # to delete, not to join. A conductor no fill of its own layers reaches is
    # credited to what lies on another layer at its place only where something
    # does stand on that (whether such a pad is joined at all is the pad
    # repair's question); else it is a region of its own, which the join pass
    # must still reach.
    groups: Dict[tuple, Dict] = {}
    singletons: Dict[object, List[Tuple[float, float]]] = {}
    _off_fill = []
    for (ax, ay) in anchor_points:
        _k = _anchor_key(ax, ay)
        if _k in _conductor_of:
            _ik = _islands_of.get(_conductor_of[_k])
        else:       # (a point with no copper known: what fill lies there)
            _ik = {k for k in (_comp_key_at(layer, ax, ay, size=0.15)
                               for layer in _on.get(_k, _layer_order))
                   if k is not None}
        if not _ik:
            _off_fill.append((ax, ay))
            continue
        g = groups.setdefault(uf.find(min(_ik)), {'anchors': [], 'cells': set()})
        # (a join is seeded on the primary layer: at a point with copper there)
        if plane_layer in _on.get(_k, _layer_order):
            g['anchors'].append((ax, ay))
    for (ax, ay) in _off_fill:
        for layer in _layer_order:
            k = _comp_key_at(layer, ax, ay, size=0.15)
            if k is not None and uf.find(k) in groups:
                if layer == plane_layer:
                    groups[uf.find(k)]['anchors'].append((ax, ay))
                break
        else:
            singletons.setdefault(_conductor_of.get(_anchor_key(ax, ay), (ax, ay)),
                                  []).append((ax, ay))
    # Attach coarse cells to their group (plane layer only, as before).
    for ck, cset in cells_by_comp.items():
        root = uf.find(ck)
        if root in groups:
            groups[root]['cells'] |= cset

    region_anchors: List[List[Tuple[float, float]]] = []
    region_cells: List[Set[Tuple[int, int]]] = []
    # Per-region fill-island keys ((id(model), component)) so the join's
    # endpoint verification can test landings against the MODEL itself --
    # the coarse 0.5mm cell gather starves thin-but-real islands of cells,
    # and a legitimate strap onto real fill then failed the material test
    # (quickfeather U6.29's island joins died UNVERIFIED for exactly this).
    region_islands: List[Set[tuple]] = []
    islands_by_root: Dict[tuple, Set[tuple]] = {}
    for ck in cells_by_comp:
        islands_by_root.setdefault(uf.find(ck), set()).add(ck)
    for root, g in groups.items():
        # (a region with nothing on the primary layer, no fill and no
        # anchor's copper, is its own layer's to join: the follow-up flagged
        # below. A join seeded from here would lie on the wrong layer)
        if not g['cells'] and not g['anchors']:
            continue
        region_anchors.append(g['anchors'])
        region_cells.append(g['cells'])
        region_islands.append(islands_by_root.get(root, set()))
    for pts in singletons.values():
        region_anchors.append(list(pts))
        region_cells.append({coord.to_grid(ax, ay) for ax, ay in pts})
        region_islands.append(set())

    # Orphan policy follows the ZONE's island-removal mode: mode 0 (the
    # KiCad default, and what route_planes writes) DELETES pad-less islands
    # on refill, so joining them only rescues copper KiCad would drop --
    # pure clutter (duodyne: 23 orphan joins for islands that would never
    # survive). Mode 1 keeps islands; mode 2 keeps those above
    # island_area_min -- join orphans only then, above the bar.
    _zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
              if z.net_id == net_id and z.layer == plane_layer]
    _modes = {getattr(z, 'island_removal_mode', 0) or 0 for z in _zones} or {0}
    # ...but mode 0 only DELETES when the net has an island worth keeping.
    # KiCad's removal is relative to the anchored fill; with no reachable
    # anchor it keeps EVERY island rather than erasing the pour (#499,
    # verified on KiCad 10). kbic65 is that case -- GND's only 3 pads sit
    # inside the copperpour keep-out band, so all 482 of its islands survive
    # and 199 are DRC-flagged isolated_copper, while we skipped every one as
    # "the filler will delete it" and left them to the post-write oracle.
    # #609: decide PER ISLAND with the same filler-aware test the raster path
    # uses, instead of a blanket mode-0 skip. The old gate was
    # `if _modes != {0} or _unanchored:` -- under the KiCad-DEFAULT mode 0
    # (which is also what route_planes writes) it appended NOTHING, so every
    # pad-less island vanished from the region list with no area bar and no
    # per-island judgement. `len(region_anchors) < 2` then printed "Zone is
    # fully connected" over a plane the model had just found split: a signal
    # net routed across a pour islands it, and the pass whose job is to find
    # exactly that reported the zone whole and exited satisfied.
    #
    # _island_kept_by_filler answers the real question -- would KiCad KEEP this
    # fill? An island with any same-net pad/via/track on or near it is not
    # isolated, so the filler keeps it under ANY mode (the #217 castor +3.3VA
    # class, itself a mode-0 zone) and it must be joined. Only a TRULY bare
    # island follows the zone's removal mode, which preserves the duodyne
    # finding that joining islands the filler deletes is pure clutter.
    _amin = max([getattr(z, 'island_area_min', 0.0) or 0.0
                 for z in _zones] + [0.0])
    orphan_min_mm2 = max(25.0, _amin)
    anchored_roots = set(groups.keys())
    min_patch_cells = max(100, int(orphan_min_mm2
                                   / (analysis_grid_step * analysis_grid_step)))
    orphan_cells: Dict[tuple, Set[Tuple[int, int]]] = {}
    for ck, cset in cells_by_comp.items():
        root = uf.find(ck)
        if root in anchored_roots:
            continue
        orphan_cells.setdefault(root, set())
        orphan_cells[root] |= cset
    # Islands the filler will DELETE are still skipped -- but they are counted
    # and reported, because "the filler will erase this" is not the same claim
    # as "the zone is whole", and the caller was making the second one.
    dropped_cells = 0
    dropped_islands = 0
    # #611: KEPT islands that are real KiCad missing-connections but not
    # join-eligible from THIS analysis -- below the join area bar, or on a
    # non-primary poured layer (joins seed from plane_layer geometry only).
    # KiCad keeps them on refill and flags 'Missing connection between
    # items'; they must at least be REPORTED. Report-only: never appended to
    # the region list, so routed copper is unchanged.
    _cell_mm2 = analysis_grid_step * analysis_grid_step
    kept_unjoined = 0
    kept_unjoined_mm2 = 0.0
    kept_layers: Set[str] = set()
    kept_details: List[Tuple[str, float, float, float]] = []  # (layer, mm2, x, y)

    def _kept_note(layer, cset):
        cx = sum(c[0] for c in cset) / len(cset) * analysis_grid_step
        cy = sum(c[1] for c in cset) / len(cset) * analysis_grid_step
        kept_details.append((layer, len(cset) * _cell_mm2,
                             round(cx, 1), round(cy, 1)))
    # A kept island is a DRC item at any size, but sub-mm^2 patches are model
    # quantization noise -- floor the report at 1 mm^2.
    kept_floor_cells = max(4, int(round(1.0 / _cell_mm2)))

    def _connected_through_a_via(layer, cset):
        """#611 false-alarm guard (the #217 blocked-anchor class): a same-net
        via ON/NEAR this island that also lands on ANCHORED fill of another
        poured layer means the island is genuinely connected through the
        stack -- the union gate just missed it because the model blocks cells
        at the barrel. Suppress the split report for it."""
        for v in _own_copper[0]:
            if v.net_id != net_id:
                continue
            cgx, cgy = coord.to_grid(v.x, v.y)
            if not any((cgx + dx, cgy + dy) in cset
                       for dx in range(-2, 3) for dy in range(-2, 3)):
                continue
            for l2 in zone_layers:
                if l2 == layer:
                    continue
                k2 = _comp_key_at(l2, v.x, v.y)
                if k2 is not None and uf.find(k2) in anchored_roots:
                    return True
        return False

    # (the net's copper, read once for every patch below, and the islands it
    # stands on, asked of the fill)
    _own_copper = _net_copper(pcb_data, net_id)
    from plane_fill_model import own_copper_components
    _touched_roots = {
        uf.find((id(m), lb)) for _layer in zone_layers
        for m in models_by_layer.get(_layer) or []
        for lb in own_copper_components(pcb_data, net_id, _layer, m)}
    for root, cset in orphan_cells.items():
        if len(cset) < min_patch_cells:
            # Below the JOIN bar. A bare sliver is noise (the filler deletes
            # it silently, as KiCad itself does), but a KEPT one is a real
            # missing connection KiCad will flag forever -- make it a REGION
            # so the join runs (#611 follow-up). The area bar exists to stop
            # clutter joins for copper the filler ERASES (duodyne); that
            # argument does not apply to kept islands, and the join here is
            # cheaper and more exact than leaving it to the post-write
            # kicad-cli oracle (a last resort).
            if (len(cset) >= kept_floor_cells
                    and _island_kept_by_filler(pcb_data, net_id, plane_layer,
                                               cset, coord, analysis_grid_step,
                                               own_copper=_own_copper,
                                               touched=root in _touched_roots)
                    and not _connected_through_a_via(plane_layer, cset)):
                region_anchors.append([])
                region_cells.append(cset)
                region_islands.append(islands_by_root.get(root, set()))
            continue
        if _island_kept_by_filler(pcb_data, net_id, plane_layer, cset,
                                  coord, analysis_grid_step,
                                  own_copper=_own_copper,
                                  touched=root in _touched_roots):
            region_anchors.append([])
            region_cells.append(cset)
            region_islands.append(islands_by_root.get(root, set()))
        else:
            dropped_islands += 1
            dropped_cells += len(cset)

    # #611: the scan above only sees plane_layer's fill. On a multi-layer
    # plane the repair pass makes ONE call with plane_layer = the first
    # poured layer, so a pad-less island cut off on any OTHER poured layer
    # was structurally invisible -- no region, no tally -- and the caller
    # printed "Zone is fully connected" while KiCad flagged the missing link
    # (the #611 5-layer GND). Scan the remaining layers' models too.
    # REPORT-ONLY: kept islands go into the kept_unjoined tally, and
    # filler-deleted ones above the area bar into the dropped tally.
    _judged_roots = set(orphan_cells.keys())
    # #611 audit gap 4: an ANCHORED region whose fill lives entirely on
    # non-primary layers (groups[root]['cells'] empty -- e.g. an SMD-pad
    # island on another poured layer when pad repair is off) gets no join
    # seeds and no model-island verification from THIS call, and a non-via
    # seed is stamped on the PRIMARY layer, so its strap lands on the wrong
    # layer's copper. Flag its layer(s) for the per-layer follow-up join,
    # which analyses with that layer primary and joins it correctly.
    followup_layers: Set[str] = set()
    _off_primary: Dict[tuple, Dict[str, Set[Tuple[int, int]]]] = {}
    for _layer in sorted(set(zone_layers) - {plane_layer}):
        for ck, cset in _gather_cells(
                models_by_layer.get(_layer) or []).items():
            root = uf.find(ck)
            if root in _judged_roots:
                continue     # already judged via its plane_layer fragment
            if root in anchored_roots:
                if not groups.get(root, {}).get('cells'):
                    followup_layers.add(_layer)
                continue     # connected (or an anchored region handled above)
            _lay = _off_primary.setdefault(root, {})
            _lay.setdefault(_layer, set()).update(cset)

    _all_net_zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
                      if z.net_id == net_id]

    def _drop_bar_cells(layers_involved):
        # #611 audit gap 8: the dropped-island area bar follows the involved
        # LAYERS' zones' island_area_min, not the primary layer's.
        amin = 0.0
        for z in _all_net_zones:
            if z.layer in layers_involved:
                amin = max(amin, getattr(z, 'island_area_min', 0.0) or 0.0)
        return max(100, int(max(25.0, amin) / _cell_mm2))

    for root, bylayer in _off_primary.items():
        total_cells = sum(len(c) for c in bylayer.values())
        if total_cells < kept_floor_cells:
            continue
        kept = any(_island_kept_by_filler(pcb_data, net_id, l, c, coord,
                                          analysis_grid_step,
                                          own_copper=_own_copper,
                                          touched=root in _touched_roots)
                   and not _connected_through_a_via(l, c)
                   for l, c in bylayer.items())
        if kept:
            kept_unjoined += 1
            kept_unjoined_mm2 += total_cells * _cell_mm2
            kept_layers.update(bylayer.keys())
            for l, c in bylayer.items():
                _kept_note(l, c)
        elif total_cells >= _drop_bar_cells(bylayer.keys()):
            dropped_islands += 1
            dropped_cells += total_cells

    # dropped = islands the FILLER will erase. Carried out (not just skipped)
    # so the caller can say what actually happened instead of "fully
    # connected" -- see the #609 note above. kept_report = kept-but-unjoined
    # islands (#611), same reason.
    dropped = (dropped_islands, dropped_cells * _cell_mm2)
    # Layers may include follow-up-only entries (anchored regions with no
    # primary cells, audit gap 4) beyond the kept-island count -- the repair
    # loop keys its per-layer follow-up joins off this tuple's layer list.
    kept_report = (kept_unjoined, kept_unjoined_mm2,
                   tuple(sorted(kept_layers | followup_layers)),
                   tuple(kept_details[:8]))
    if len(region_anchors) < 2:
        return ([region_anchors[0] if region_anchors else []],
                [region_cells[0] if region_cells else set()],
                [region_islands[0] if region_islands else set()],
                dropped, kept_report)
    # Report the island count AFTER the co-located union -- the raw
    # len(cells_by_comp) counts one key per (zone model, label), so overlapping
    # same-net zones inflate it next to a region count that already merged them.
    _colo = len(cells_by_comp) - n_islands
    _colo_note = f", {_colo} co-located key(s) fused" if _colo > 0 else ""
    print(f"  Region discovery from fill model: {len(region_anchors)} "
          f"region(s) ({n_islands} fill island(s){_colo_note}, "
          f"{len(singletons)} off-fill anchor(s), "
          f"{sum(1 for a in region_anchors if not a)} orphan island(s))")
    return region_anchors, region_cells, region_islands, dropped, kept_report


def find_disconnected_zone_regions(
    net_id: int,
    plane_layer: str,
    zone_bounds: Tuple[float, float, float, float],  # min_x, min_y, max_x, max_y
    pcb_data: PCBData,
    config: GridRouteConfig,
    zone_clearance: float = 0.2,
    analysis_grid_step: float = 0.5,  # Coarser grid for faster analysis
    routing_layers: Optional[List[str]] = None,  # All copper layers to check for cross-layer connectivity
    zone_layers: Optional[Set[str]] = None,  # Layers that have zones for this net (allow flood fill)
    debug: bool = False,  # If True, return debug paths showing connectivity
    zone_clearances: Optional[Dict[str, float]] = None  # Per-layer zone clearances (layer -> clearance)
) -> Tuple[List[List[Tuple[float, float]]], List[Set[Tuple[int, int]]], List[Tuple[List[Tuple[float, float]], str]]]:
    """
    Find disconnected regions within a zone using flood fill on a grid.

    Checks connectivity across copper layers - regions are considered connected if
    they can reach each other through vias, through-hole pads, or segments.

    On layers WITH zones: flood fill through unblocked copper
    On layers WITHOUT zones: only traverse along same-net segments

    Args:
        net_id: Net ID of the plane
        plane_layer: Layer of the plane (e.g., 'B.Cu')
        zone_bounds: (min_x, min_y, max_x, max_y) of the zone area
        pcb_data: PCB data with vias, segments, pads
        config: Routing configuration
        zone_clearance: Default clearance for zone fill around obstacles
        analysis_grid_step: Grid step for connectivity analysis (coarser = faster)
        routing_layers: All copper layers to check for cross-layer connectivity
        zone_layers: Layers that have zones for this net (if None, only plane_layer)
        debug: If True, return debug paths showing how regions are connected
        zone_clearances: Per-layer zone clearances (layer -> clearance). Falls back to zone_clearance if not specified.

    Returns:
        Tuple of:
        - List of anchor point lists (vias/pads positions) per region
        - List of grid cell sets per region (for finding closest points)
        - List of (path, layer) tuples showing connectivity paths (if debug=True, else empty)
    """
    # #609: cleared per call -- this is a function attribute and one run
    # analyses many (net, layer) pairs, so a previous zone's dropped-island
    # tally must never be read as this one's. #611: same for the
    # kept-but-unjoined tally (islands KiCad KEEPS -- below the join bar or
    # on a non-primary poured layer). #612: the raster fallback sets both
    # too (its own per-layer orphan sweep), at a coarser 25mm^2 floor.
    find_disconnected_zone_regions._last_dropped = (0, 0.0)
    find_disconnected_zone_regions._last_kept_unjoined = (0, 0.0, (), ())

    # Use a coarser grid for connectivity analysis (much faster)
    coord = GridCoord(analysis_grid_step)
    min_x, min_y, max_x, max_y = zone_bounds

    # Convert bounds to grid
    min_gx, min_gy = coord.to_grid(min_x, min_y)
    max_gx, max_gy = coord.to_grid(max_x, max_y)

    # If no routing layers specified, just use the plane layer (legacy behavior)
    if routing_layers is None:
        routing_layers = [plane_layer]

    # If no zone layers specified, only the plane_layer has a zone
    if zone_layers is None:
        zone_layers = {plane_layer}

    # Fill-COMPONENT gate (#region-joiner upgrade): the coarse analysis grid
    # cannot represent a sub-cell pour pinch, so the floods below POURED
    # THROUGH it and falsely merged a pinched island's anchors into the main
    # region -- no join was ever attempted for exactly the islands that need
    # one (ottercast N4/R5 GND balls). When the validator-parity fill model
    # is available, a flood step on a zone layer may only enter fill cells
    # of the SAME component it started on (own segment cells stay exempt --
    # tracks are real copper regardless of fill).
    try:
        from plane_fill_model import get_fill_models
        _models_by_layer = get_fill_models(pcb_data, net_id)
    except Exception:
        _models_by_layer = {}

    def _comp_at(_layer, _x, _y, _size=0.0):
        for _m in _models_by_layer.get(_layer, []):
            _c = _m.query_component(_x, _y, size=_size)
            if _c is not None and _c > 0:
                return (id(_m), _c)
        return None

    def _make_thick(blocked_set, inside_set):
        """#479 conservative thickness: a fill cell CONDUCTS connectivity
        only when some fully-filled 2x2 block contains it, so a single-cell
        neck -- which KiCad's real pour may not even fill (duodyne: 15
        island pairs the coarse raster merged and KiCad separates) -- can
        never merge two islands. The model over-splits rather than
        over-merges: a real split always gets a join planned, and an
        unnecessary extra strap is harmless same-net copper. Net SEGMENT
        cells stay exempt in the callers -- tracks are exact copper and
        legitimately conduct at any width."""
        cache: Dict[Tuple[int, int], bool] = {}

        def _fill(c):
            return (c not in blocked_set
                    and (inside_set is None or c in inside_set))

        def _thick(c):
            v = cache.get(c)
            if v is None:
                cx, cy = c
                v = any(
                    _fill((cx + ox, cy + oy))
                    and _fill((cx + ox + 1, cy + oy))
                    and _fill((cx + ox, cy + oy + 1))
                    and _fill((cx + ox + 1, cy + oy + 1))
                    for ox in (0, -1) for oy in (0, -1))
                cache[c] = v
            return v
        return _thick

    # Collect anchor points using helper function
    anchor_points, anchor_grid_points = _collect_anchor_points(
        net_id, zone_bounds, pcb_data, coord, zone_layers, routing_layers
    )

    if len(anchor_points) < 2:
        # Not enough anchors to have disconnected regions
        return [anchor_points], [set(anchor_grid_points)], [], None

    # Fill-model-based discovery (#479 duodyne over-joining): the coarse
    # 0.5mm raster floods below over-split badly relative to the real pour
    # (duodyne: 45 raster regions vs KiCad's 19 surviving islands; the join
    # pass then stitched copper the pour already provides). When the
    # validator-parity fill models are available -- ALREADY built and cached
    # for the _comp_at gate, so this costs no extra model build -- derive
    # regions directly from their components at fill fidelity (~0.05mm)
    # instead of flooding the raster. Region CELLS stay on the coarse
    # analysis grid (vectorized label gather, no giant Python sets), so the
    # joiner's seed machinery is unchanged. The raster floods remain the
    # fallback when no model built (and for debug path tracing).
    if _models_by_layer.get(plane_layer) and not debug:
        _res = _regions_from_fill_models(
            net_id, pcb_data, coord, plane_layer, zone_layers,
            _models_by_layer, anchor_points, zone_bounds,
            analysis_grid_step)
        if _res is not None:
            # #609/#611: stash what the FILLER will erase (dropped) and what
            # it KEEPS but this pass cannot join (kept_unjoined) so the
            # caller reports the split instead of "fully connected".
            # Attributes, not extra return values: this function's 4-tuple
            # is consumed positionally.
            find_disconnected_zone_regions._last_dropped = _res[3]
            find_disconnected_zone_regions._last_kept_unjoined = _res[4]
            return _res[0], _res[1], [], _res[2]

    # Collect cross-layer connection points using helper function
    cross_layer_points = _collect_cross_layer_points(net_id, pcb_data, routing_layers)

    # Build map from grid position to cross-layer point index
    grid_to_crosslayer: Dict[Tuple[int, int], List[int]] = {}
    for i, (x, y, layers) in enumerate(cross_layer_points):
        gp = coord.to_grid(x, y)
        if gp not in grid_to_crosslayer:
            grid_to_crosslayer[gp] = []
        grid_to_crosslayer[gp].append(i)

    # Union-find for cross-layer points
    cl_uf = UnionFind()

    # Union-find for anchors (will merge based on cross-layer connectivity)
    anchor_uf = UnionFind()

    # Debug paths: list of (path_points, layer_name) showing connectivity
    debug_paths: List[Tuple[List[Tuple[float, float]], str]] = []

    # First pass: connect cross-layer points that are at the same location
    # (e.g., a via and a pad at the same spot)
    for gp, indices in grid_to_crosslayer.items():
        for i in range(1, len(indices)):
            cl_uf.union(indices[0], indices[i])

    # Connect cross-layer points via same-net segments (segments directly connect points)
    for seg in pcb_data.segments:
        if seg.net_id != net_id:
            continue
        # Find cross-layer points at segment endpoints
        start_gp = coord.to_grid(seg.start_x, seg.start_y)
        end_gp = coord.to_grid(seg.end_x, seg.end_y)
        start_cls = grid_to_crosslayer.get(start_gp, [])
        end_cls = grid_to_crosslayer.get(end_gp, [])
        # Union any cross-layer points at start with any at end (if segment is on their layer)
        for si in start_cls:
            if seg.layer in cross_layer_points[si][2]:
                for ei in end_cls:
                    if seg.layer in cross_layer_points[ei][2]:
                        cl_uf.union(si, ei)

    # For each layer, do flood fill to find connectivity through the plane
    # Cache the blocked set and segment cells for plane_layer to reuse later
    blocked_plane: Optional[Set[Tuple[int, int]]] = None
    net_plane_segment_cells: Optional[Set[Tuple[int, int]]] = None
    inside_plane: Optional[Set[Tuple[int, int]]] = None

    bounds_grid = (min_gx, max_gx, min_gy, max_gy)
    for layer in routing_layers:
        # Get layer-specific clearance (fall back to default zone_clearance)
        layer_clearance = zone_clearance
        if zone_clearances and layer in zone_clearances:
            layer_clearance = zone_clearances[layer]

        # Build blocked set and net segment cells using helper function
        blocked, net_segment_cells = _build_layer_blocked_set(
            layer, net_id, pcb_data, coord, layer_clearance
        )
        # Zone copper only exists inside this net's own outlines (#217).
        inside_zone = (_zone_interior_cells(net_id, layer, pcb_data, coord,
                                            bounds_grid)
                       if layer in zone_layers else None)
        _thick_layer = _make_thick(blocked, inside_zone)

        # Cache plane_layer data for reuse in anchor flood fill
        if layer == plane_layer:
            blocked_plane = blocked
            net_plane_segment_cells = net_segment_cells
            inside_plane = inside_zone

        # Find cross-layer points on this layer
        layer_cls: List[int] = []
        for i, (x, y, layers) in enumerate(cross_layer_points):
            if layer in layers:
                layer_cls.append(i)

        if not layer_cls:
            continue

        # Map grid position to cross-layer indices on this layer
        layer_grid_to_cl: Dict[Tuple[int, int], List[int]] = {}
        for i in layer_cls:
            x, y, _ = cross_layer_points[i]
            gp = coord.to_grid(x, y)
            if gp not in layer_grid_to_cl:
                layer_grid_to_cl[gp] = []
            layer_grid_to_cl[gp].append(i)

        # Flood fill from each cross-layer point to find which ones connect on this layer
        layer_visited: Set[Tuple[int, int]] = set()
        # Track parent pointers for path reconstruction (only if debug)
        layer_parent: Dict[Tuple[int, int], Tuple[int, int]] = {} if debug else {}

        for start_cl_idx in layer_cls:
            x, y, _ = cross_layer_points[start_cl_idx]
            start_gx, start_gy = coord.to_grid(x, y)
            _start_comp = (_comp_at(layer, x, y, _size=0.7)
                           if layer in zone_layers else None)

            if (start_gx, start_gy) in layer_visited:
                # Already visited by a previous flood fill - that flood fill
                # already unioned this point with any reachable cross-layer points.
                continue

            # Flood fill
            queue = deque([(start_gx, start_gy)])
            layer_visited.add((start_gx, start_gy))
            if debug:
                layer_parent[(start_gx, start_gy)] = (start_gx, start_gy)  # Self-parent for start

            while queue:
                gx, gy = queue.popleft()

                # Check if we reached other cross-layer points
                if (gx, gy) in layer_grid_to_cl:
                    for cl_idx in layer_grid_to_cl[(gx, gy)]:
                        # Before union, check if this connects previously disconnected components
                        if debug and cl_uf.find(start_cl_idx) != cl_uf.find(cl_idx):
                            # Reconstruct path from start to this point
                            path_points = []
                            curr = (gx, gy)
                            while curr != layer_parent.get(curr, curr) or curr == (start_gx, start_gy):
                                path_points.append(coord.to_float(curr[0], curr[1]))
                                parent = layer_parent.get(curr)
                                if parent is None or parent == curr:
                                    break
                                curr = parent
                            path_points.reverse()
                            if len(path_points) > 1:
                                debug_paths.append((path_points, layer))
                        cl_uf.union(start_cl_idx, cl_idx)

                # Expand to neighbors: 4-connected through zone copper, plus
                # diagonal steps ALONG the net's own segment cells -- segment
                # rasterization is a Bresenham line, so a 45-degree repair
                # route is a diagonal cell chain a 4-connected flood cannot
                # walk. The previous repair invocation's region-connection
                # routes were therefore invisible to the next invocation's
                # model, which re-routed the SAME connections onto identical
                # coordinates (castor_pollux: 293 stacked duplicate GND
                # segments). A diagonal into own-copper cells is physically
                # real copper continuity, never a corner-cut through a gap.
                for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0),
                               (1, 1), (1, -1), (-1, 1), (-1, -1)]:
                    nx, ny = gx + dx, gy + dy
                    if dx != 0 and dy != 0 and (nx, ny) not in net_segment_cells:
                        continue
                    if (nx, ny) in layer_visited:
                        continue
                    if nx < min_gx or nx > max_gx or ny < min_gy or ny > max_gy:
                        continue
                    if layer in zone_layers:
                        # Layer has a zone: flood through unblocked cells INSIDE
                        # this net's own zone outlines (zone copper), or through
                        # same-net segments anywhere. Unrestricted bounds-wide
                        # flooding unioned separate outline islands through
                        # copper-free space (#217 castor_pollux +3.3V).
                        if ((nx, ny) in blocked
                                or (inside_zone is not None
                                    and (nx, ny) not in inside_zone)):
                            if (nx, ny) not in net_segment_cells:
                                continue
                        elif ((nx, ny) not in net_segment_cells
                              and not _thick_layer((nx, ny))):
                            # Conservative thickness (#479): single-cell necks
                            # do not conduct -- see _make_thick.
                            continue
                        elif (_start_comp is not None
                              and (nx, ny) not in net_segment_cells):
                            # Component gate: fill continuity only within the
                            # start's fill component (the pinch the coarse
                            # grid can't see).
                            _fx, _fy = coord.to_float(nx, ny)
                            if _comp_at(layer, _fx, _fy) != _start_comp:
                                continue
                    else:
                        # Layer has no zone: only traverse along same-net segments
                        if (nx, ny) not in net_segment_cells:
                            continue
                    layer_visited.add((nx, ny))
                    if debug:
                        layer_parent[(nx, ny)] = (gx, gy)
                    queue.append((nx, ny))

    # Now map anchor connectivity based on cross-layer point connectivity
    # Build map from anchor grid position to anchor indices
    grid_to_anchors: Dict[Tuple[int, int], List[int]] = {}
    for i, gp in enumerate(anchor_grid_points):
        if gp not in grid_to_anchors:
            grid_to_anchors[gp] = []
        grid_to_anchors[gp].append(i)

    # For each anchor, find which cross-layer point(s) it corresponds to
    anchor_to_cl: Dict[int, int] = {}
    for i, gp in enumerate(anchor_grid_points):
        if gp in grid_to_crosslayer:
            # Anchor is at a cross-layer point position
            anchor_to_cl[i] = grid_to_crosslayer[gp][0]

    # Union anchors that share the same cross-layer component
    for i in range(len(anchor_points)):
        for j in range(i + 1, len(anchor_points)):
            cl_i = anchor_to_cl.get(i)
            cl_j = anchor_to_cl.get(j)
            if cl_i is not None and cl_j is not None:
                if cl_uf.find(cl_i) == cl_uf.find(cl_j):
                    anchor_uf.union(i, j)

    # Flood fill on plane layer to connect anchors not at cross-layer points
    # (in case there are SMD pads or other anchors that aren't vias)
    # Use cached blocked_plane and net_plane_segment_cells from the layer loop above
    assert blocked_plane is not None, "plane_layer should have been processed in the loop"
    _thick_plane = _make_thick(blocked_plane, inside_plane)
    assert net_plane_segment_cells is not None, "plane_layer should have been processed in the loop"
    plane_visited: Set[Tuple[int, int]] = set()
    # Per-flood fill cells, keyed by the starting anchor index: these ARE the
    # region's modeled fill on the plane layer, and the join uses them as
    # pseudo-anchor material (castor +3.3VA: the region's only real anchor
    # sat 20mm from where its island nearly touches the neighbour).
    flood_cells_by_start: Dict[int, Set[Tuple[int, int]]] = {}
    for start_anchor_idx in range(len(anchor_points)):
        start_gx, start_gy = anchor_grid_points[start_anchor_idx]
        _ax, _ay = anchor_points[start_anchor_idx]
        _a_start_comp = (_comp_at(plane_layer, _ax, _ay, _size=0.7)
                         if plane_layer in zone_layers else None)

        if (start_gx, start_gy) in plane_visited:
            # Already visited by a previous flood fill - skip this anchor.
            # The flood fill that visited this cell already handled union
            # with any reachable anchors.
            continue

        queue = deque([(start_gx, start_gy)])
        plane_visited.add((start_gx, start_gy))
        this_flood: Set[Tuple[int, int]] = {(start_gx, start_gy)}
        flood_cells_by_start[start_anchor_idx] = this_flood

        while queue:
            gx, gy = queue.popleft()
            this_flood.add((gx, gy))

            if (gx, gy) in grid_to_anchors:
                for anchor_idx in grid_to_anchors[(gx, gy)]:
                    anchor_uf.union(start_anchor_idx, anchor_idx)

            for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)]:
                nx, ny = gx + dx, gy + dy
                # Diagonals only along own segment copper (Bresenham chains),
                # same as the cross-layer flood above.
                if dx != 0 and dy != 0 and (nx, ny) not in net_plane_segment_cells:
                    continue
                if (nx, ny) in plane_visited:
                    continue
                if nx < min_gx or nx > max_gx or ny < min_gy or ny > max_gy:
                    continue
                # Same inside-own-outline gate as the cross-layer flood (#217).
                if ((nx, ny) in blocked_plane
                        or (inside_plane is not None
                            and (nx, ny) not in inside_plane)):
                    if (nx, ny) not in net_plane_segment_cells:
                        continue
                elif ((nx, ny) not in net_plane_segment_cells
                      and not _thick_plane((nx, ny))):
                    # Conservative thickness (#479): see _make_thick.
                    continue
                elif (_a_start_comp is not None
                      and (nx, ny) not in net_plane_segment_cells):
                    _fx, _fy = coord.to_float(nx, ny)
                    if _comp_at(plane_layer, _fx, _fy) != _a_start_comp:
                        continue
                plane_visited.add((nx, ny))
                queue.append((nx, ny))

    # Anchor-less fill islands (#217 castor +3.3VA): a bare patch of modeled
    # fill with no via/pad/track anywhere on it never seeds a flood, so it
    # stayed invisible to region detection -- yet KiCad fills it and its DRC
    # connectivity flags it against the rest of the net. Sweep the leftover
    # inside-outline unblocked cells into anchor-less regions (cells only,
    # walked with the same gates as the anchor flood); the join's validated
    # fill-cell pseudo-anchors give them connectable points. Tiny slivers
    # (<1mm^2 at the analysis grid) are model noise, not real islands.
    orphan_patches: List[Set[Tuple[int, int]]] = []
    _cell_mm2 = analysis_grid_step * analysis_grid_step
    # High bar: >=25mm^2. The raster's fill is approximate (thermal spokes,
    # coarse carves) and a low bar manufactured DOZENS of phantom 0-anchor
    # regions on zone-heavy boards -- 75 join edges of copper spam on the
    # kit board. Small REAL islands are the kicad-oracle recheck's job (it
    # sees the authoritative fill).
    min_patch_cells = max(100, int(25.0 / _cell_mm2))
    _drop612_n, _drop612_mm2 = 0, 0.0
    if inside_plane is not None:
        for start in inside_plane:
            if start in plane_visited or start in blocked_plane:
                continue
            patch: Set[Tuple[int, int]] = {start}
            plane_visited.add(start)
            queue = deque([start])
            while queue:
                gx, gy = queue.popleft()
                for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
                    nx, ny = gx + dx, gy + dy
                    if (nx, ny) in plane_visited:
                        continue
                    if nx < min_gx or nx > max_gx or ny < min_gy or ny > max_gy:
                        continue
                    if (nx, ny) in blocked_plane or (nx, ny) not in inside_plane:
                        continue
                    plane_visited.add((nx, ny))
                    patch.add((nx, ny))
                    queue.append((nx, ny))
            if len(patch) < min_patch_cells:
                continue
            if _island_kept_by_filler(pcb_data, net_id, plane_layer, patch,
                                      coord, analysis_grid_step):
                orphan_patches.append(patch)
            else:
                # #612: filler-erased islands were silently skipped on this
                # path (the fill-model path counts them since #609), so the
                # caller printed "fully connected" over an erased-copper
                # split whenever the raster fallback ran.
                _drop612_n += 1
                _drop612_mm2 += len(patch) * _cell_mm2

    # #612: the sweep above covers plane_layer only -- the raster fallback
    # had the whole #611 blind spot. Re-derive blocked/inside per OTHER
    # poured layer (no fill models on this path), mark copper reachable
    # from the net's vias/THT barrels/on-layer pads, and sweep the leftovers
    # into orphan patches: KEPT ones land in the #611 kept tally (so
    # repair_planes runs its per-layer follow-up joins here too), bare ones
    # in the dropped tally. Anchored-but-split islands on non-primary
    # layers remain coarser on this path than on the fill-model path.
    _kept612_n, _kept612_mm2 = 0, 0.0
    _kept612_layers: Set[str] = set()
    _kept612_details: List[Tuple[str, float, float, float]] = []
    for _olayer in sorted(set(zone_layers) - {plane_layer}):
        _oclr = (zone_clearances or {}).get(_olayer, zone_clearance)
        _oblocked, _oseg = _build_layer_blocked_set(
            _olayer, net_id, pcb_data, coord, _oclr)
        _oinside = _zone_interior_cells(net_id, _olayer, pcb_data, coord,
                                        bounds_grid)
        if not _oinside:
            continue
        _ovis: Set[Tuple[int, int]] = set()
        _oseeds: List[Tuple[int, int]] = []
        for (_vx, _vy, _vlayers) in cross_layer_points:
            if _olayer in _vlayers:
                _oseeds.append(coord.to_grid(_vx, _vy))
        for _p in pcb_data.pads_by_net.get(net_id, []):
            if _olayer in (_p.layers or []) or '*.Cu' in (_p.layers or []):
                _oseeds.append(coord.to_grid(_p.global_x, _p.global_y))
        for _s0 in _oseeds:
            if _s0 in _ovis:
                continue
            _ovis.add(_s0)
            _q = deque([_s0])
            while _q:
                _gx, _gy = _q.popleft()
                for _dx, _dy in ((0, 1), (0, -1), (1, 0), (-1, 0),
                                 (1, 1), (1, -1), (-1, 1), (-1, -1)):
                    _n = (_gx + _dx, _gy + _dy)
                    if _n in _ovis:
                        continue
                    if not (min_gx <= _n[0] <= max_gx
                            and min_gy <= _n[1] <= max_gy):
                        continue
                    if _dx != 0 and _dy != 0 and _n not in _oseg:
                        continue
                    if (_n in _oblocked or _n not in _oinside) \
                            and _n not in _oseg:
                        continue
                    _ovis.add(_n)
                    _q.append(_n)
        for _start in _oinside:
            if _start in _ovis or _start in _oblocked:
                continue
            _patch = {_start}
            _ovis.add(_start)
            _q = deque([_start])
            while _q:
                _gx, _gy = _q.popleft()
                for _dx, _dy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
                    _n = (_gx + _dx, _gy + _dy)
                    if _n in _ovis or _n in _oblocked or _n not in _oinside:
                        continue
                    if not (min_gx <= _n[0] <= max_gx
                            and min_gy <= _n[1] <= max_gy):
                        continue
                    _ovis.add(_n)
                    _patch.add(_n)
                    _q.append(_n)
            if len(_patch) < min_patch_cells:
                continue   # raster noise floor stays high, unlike the
                           # fill-model path's 1mm^2 kept floor
            if _island_kept_by_filler(pcb_data, net_id, _olayer, _patch,
                                      coord, analysis_grid_step):
                _kept612_n += 1
                _amm2 = len(_patch) * _cell_mm2
                _kept612_mm2 += _amm2
                _kept612_layers.add(_olayer)
                _kept612_details.append((
                    _olayer, _amm2,
                    round(sum(c[0] for c in _patch) / len(_patch)
                          * analysis_grid_step, 1),
                    round(sum(c[1] for c in _patch) / len(_patch)
                          * analysis_grid_step, 1)))
            else:
                _drop612_n += 1
                _drop612_mm2 += len(_patch) * _cell_mm2
    find_disconnected_zone_regions._last_dropped = (_drop612_n, _drop612_mm2)
    if _kept612_n:
        find_disconnected_zone_regions._last_kept_unjoined = (
            _kept612_n, _kept612_mm2, tuple(sorted(_kept612_layers)),
            tuple(_kept612_details[:8]))

    # Group anchors by their root
    groups: Dict[int, List[int]] = {}
    for i in range(len(anchor_points)):
        root = anchor_uf.find(i)
        if root not in groups:
            groups[root] = []
        groups[root].append(i)

    # Build result lists
    region_anchors: List[List[Tuple[float, float]]] = []
    region_cells: List[Set[Tuple[int, int]]] = []

    for root, indices in groups.items():
        anchors = [anchor_points[i] for i in indices]
        # The region's modeled FILL cells: union of its member anchors' plane
        # floods (previously just the anchor grid points, which starved the
        # join of pseudo-anchor material).
        cells = set(anchor_grid_points[i] for i in indices)
        for i in indices:
            cells |= flood_cells_by_start.get(i, set())
        region_anchors.append(anchors)
        region_cells.append(cells)

    # Anchor-less islands become regions with cells only; the join seeds
    # them purely from validated fill-cell pseudo-anchors.
    # Largest few only: each extra region is an MST edge someone must route.
    orphan_patches.sort(key=len, reverse=True)
    for patch in orphan_patches[:4]:
        region_anchors.append([])
        region_cells.append(patch)

    # Raster path: no model island keys (endpoint verification falls back
    # to cells/anchors).
    return region_anchors, region_cells, debug_paths, None


def _add_segment_cells(
    cells: Set[Tuple[int, int]],
    seg: Segment,
    coord: GridCoord
):
    """Add grid cells along a segment (no expansion, just the segment path)."""
    gx1, gy1 = coord.to_grid(seg.start_x, seg.start_y)
    gx2, gy2 = coord.to_grid(seg.end_x, seg.end_y)

    for gx, gy in walk_line(gx1, gy1, gx2, gy2):
        cells.add((gx, gy))


def _block_segment_cells(
    blocked: Set[Tuple[int, int]],
    seg: Segment,
    coord: GridCoord,
    block_radius: int
):
    """Block grid cells along a segment with given radius."""
    gx1, gy1 = coord.to_grid(seg.start_x, seg.start_y)
    gx2, gy2 = coord.to_grid(seg.end_x, seg.end_y)
    radius_sq = block_radius * block_radius

    for gx, gy in walk_line(gx1, gy1, gx2, gy2):
        for ex in range(-block_radius, block_radius + 1):
            for ey in range(-block_radius, block_radius + 1):
                if ex * ex + ey * ey <= radius_sq:
                    blocked.add((gx + ex, gy + ey))


def _block_pad_cells(
    blocked: Set[Tuple[int, int]],
    pad: Pad,
    coord: GridCoord,
    clearance: float
):
    """Block grid cells for a pad with clearance (honors pad rotation)."""
    half_w, half_h = pad_rect_halfspan(pad, clearance)

    min_gx, _ = coord.to_grid(pad.global_x - half_w, 0)
    max_gx, _ = coord.to_grid(pad.global_x + half_w, 0)
    _, min_gy = coord.to_grid(0, pad.global_y - half_h)
    _, max_gy = coord.to_grid(0, pad.global_y + half_h)

    rotated = bool(getattr(pad, 'rect_rotation', 0.0))
    for gx in range(min_gx, max_gx + 1):
        for gy in range(min_gy, max_gy + 1):
            if rotated:
                bx, by = coord.to_float(gx, gy)
                if not point_in_pad_rect(bx, by, pad, clearance):
                    continue
            blocked.add((gx, gy))


def _interior_cells(cells):
    """Cells eroded by one analysis cell: the flood model approximates the
    fill at coarse resolution, so interior cells are far likelier to carry
    real copper -- a pseudo-anchor on a boundary cell can land where the
    actual fill was carved away, emitting a join that connects to nothing.
    Erosion ladder: 8-neighbor interior, else 4-neighbor (thin strip
    islands at a coarse grid have no 8-interior at all), else nothing (the
    join falls back to plain anchors)."""
    full = []
    ortho = []
    for (gx, gy) in cells:
        ok4 = all((gx + dx, gy + dy) in cells
                  for dx, dy in ((0, 1), (0, -1), (1, 0), (-1, 0)))
        if not ok4:
            continue
        ortho.append((gx, gy))
        if all((gx + dx, gy + dy) in cells
               for dx in (-1, 0, 1) for dy in (-1, 0, 1)):
            full.append((gx, gy))
    return full or ortho


def _interior_points(cells, coord, cache=None):
    """INTERIOR region fill cells as float points (before subsampling).

    Pure function of `cells`. `_interior_cells` erosion + `to_float` is the
    expensive part (~90 ms on a 40k-cell GND pour) and it is recomputed for the
    SAME region on every region-join edge that touches it (#351). `cache` (a dict
    the caller scopes to one route_disconnected_regions call, so its keys stay
    live and it is GC'd afterwards) memoizes the result per cells-set identity.
    The value keeps a reference to `cells`, so its id() cannot be recycled while
    cached -- guarding the id()-key reuse footgun."""
    if cache is not None:
        hit = cache.get(id(cells))
        if hit is not None and hit[0] is cells:
            return hit[1]
    pts = [coord.to_float(gx, gy) for gx, gy in _interior_cells(cells)]
    if cache is not None:
        cache[id(cells)] = (cells, pts)
    return pts


def _subsample_cell_points(cells, coord, max_pts: int = 400, interior_cache=None):
    """INTERIOR region fill cells as float points, subsampled. Always returns a
    FRESH list (never the cached interior) so callers may sort/extend it freely."""
    pts = _interior_points(cells, coord, interior_cache)
    if len(pts) > max_pts:
        stride = len(pts) // max_pts + 1
        return pts[::stride]
    return list(pts)


def _npth_holes(pcb_data):
    """(x, y, drill) of every no-copper hole on the board, cached on pcb_data.
    Net-tied NPTH mounting holes (#328) are included: no copper ring means the
    NPTH-to-track floor applies whatever net the hole claims."""
    holes = getattr(pcb_data, '_npth_holes_cache_390', None)
    if holes is None:
        from obstacle_map import _pad_has_copper
        from kicad_parser import pad_drill_circles
        holes = []
        for pads in pcb_data.pads_by_net.values():
            for p in pads:
                if p.drill > 0 and not _pad_has_copper(p):
                    holes.extend(pad_drill_circles(p))
        pcb_data._npth_holes_cache_390 = holes
    return holes


def npth_floor_ok(x, y, pcb_data, track_half: float, config=None) -> bool:
    """False when track copper of half-width `track_half` centered at (x, y)
    would violate the NPTH-to-track fab floor of a no-copper drill (#390).

    Route seed/anchor points are stamped source/target cells, which OVERRIDE
    the obstacle map's (correct) NPTH drill keep-out -- so every fill-derived
    seed must respect the floor itself. The fill-validity margin ladder must
    never relax below this: zone fill lawfully sits closer to an NPTH than
    track copper may (crkbd GNDR strap seeded 0.15 from the rEXSW1 hole edge).

    #617: the floor is raised to the BOARD's own `min_hole_clearance` when it
    declares one above the 0.20 fab value (`resolve_hole_clearance`, raise-only
    and cached per board path). `config` is optional -- the read is driven by
    ``pcb_data.source_path``, so seed callers with no config in hand still get
    the board's value; passing one only adds the explicit override."""
    floor = max(defaults.NPTH_TO_TRACK_CLEARANCE,
                resolve_hole_clearance(pcb_data, config)) + track_half
    for hx, hy, hdia in _npth_holes(pcb_data):
        if math.hypot(x - hx, y - hy) < hdia / 2.0 + floor:
            return False
    return True


class _FillPointCopper:
    """The foreign copper `_real_fill_point` tests a point against -- every
    other net's vias, its segments on the plane layer, its pads with copper
    there -- held as reach boxes, so a point reads only the items whose box
    its margin meets and runs the exact tests on those. The per-point scan of
    the whole board was 348 s of one route step on a board with 89k copper art
    segments. Valid while the board's copper stands still:
    route_disconnected_regions keeps its straps in its own lists."""
    _EPS = 1e-9

    def __init__(self, pcb_data, net_id, plane_layer):
        from check_drc import _pad_reach_box
        self.vias = [v for v in pcb_data.vias if v.net_id != net_id]
        self.v_x = np.array([v.x for v in self.vias], dtype=float)
        self.v_y = np.array([v.y for v in self.vias], dtype=float)
        self.v_r = np.array([v.size / 2 for v in self.vias], dtype=float)
        self.segs = [s for s in pcb_data.segments
                     if s.net_id != net_id and s.layer == plane_layer]
        hw = np.array([s.width / 2 for s in self.segs], dtype=float)
        ax = np.array([s.start_x for s in self.segs], dtype=float)
        ay = np.array([s.start_y for s in self.segs], dtype=float)
        bx = np.array([s.end_x for s in self.segs], dtype=float)
        by = np.array([s.end_y for s in self.segs], dtype=float)
        self.s_box = (np.minimum(ax, bx) - hw, np.minimum(ay, by) - hw,
                      np.maximum(ax, bx) + hw, np.maximum(ay, by) + hw)
        self.pads = [p for pads in pcb_data.pads_by_net.values() for p in pads
                     if p.net_id != net_id
                     and not (p.drill <= 0 and plane_layer not in p.layers
                              and '*.Cu' not in p.layers)]
        boxes = np.array([_pad_reach_box(p) for p in self.pads], dtype=float).reshape(-1, 4)
        self.p_box = (boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3])

    def _near(self, box, x, y, m):
        m = m + self._EPS
        return np.nonzero((box[0] - m <= x) & (x <= box[2] + m)
                          & (box[1] - m <= y) & (y <= box[3] + m))[0]

    def vias_near(self, x, y, m):
        r = self.v_r + (m + self._EPS)
        idx = np.nonzero((np.abs(self.v_x - x) <= r) & (np.abs(self.v_y - y) <= r))[0]
        return [self.vias[i] for i in idx]

    def segs_near(self, x, y, m):
        return [self.segs[i] for i in self._near(self.s_box, x, y, m)]

    def pads_near(self, x, y, m):
        return [self.pads[i] for i in self._near(self.p_box, x, y, m)]


def _real_fill_point(pt, net_id, pcb_data, zone_polys, plane_layer,
                     margin: float, npth_track_half: float = 0.0,
                     copper: Optional[_FillPointCopper] = None) -> bool:
    """True when a disc of radius `margin` around pt provably sits in REAL
    zone fill: fully inside one outline and at least `margin` clear of every
    foreign copper item on the plane layer (the coarse flood model blurs the
    fill's clearance carving; joins attached to modeled-but-absent fill ship
    floating vias -- kicad-cli 'Via | Zone unconnected').

    `npth_track_half` is the half-width of the track that will terminate at
    an accepted point: the NPTH-to-track fab floor is enforced at that width
    and is NOT subject to the caller's margin relaxation (#390).

    `copper`: the foreign copper of (net_id, plane_layer) as a
    `_FillPointCopper` built on this board's current copper; the items
    tested are then those whose reach meets the margin, the verdict the same."""
    if not npth_floor_ok(pt[0], pt[1], pcb_data, npth_track_half):
        return False
    from check_connected import point_in_polygon
    # A point inside a FOREIGN zone outline on this layer may be copper owned
    # by that pour. Priority-exact (#350): KiCad gives overlap to the HIGHER
    # priority zone, so reject only when the foreign zone outranks (or ties)
    # every own-net zone containing the point -- an own island zone poured at
    # higher priority than a board-wide foreign pour legitimately owns its
    # copper and must not be starved of pseudo-anchors. Equal priority stays
    # conservative: KiCad calls equal-priority different-net overlap
    # undefined/DRC-flagged, so we keep the old rejection there.
    _own_priority = None  # lazy: only computed when a foreign outline hits
    for z in (getattr(pcb_data, 'zones', []) or []):
        if z.net_id != net_id and z.layer == plane_layer \
                and getattr(z, 'polygon', None) \
                and point_in_polygon(pt[0], pt[1], z.polygon):
            if _own_priority is None:
                _own_priority = max(
                    (getattr(oz, 'priority', 0)
                     for oz in (getattr(pcb_data, 'zones', []) or [])
                     if oz.net_id == net_id and oz.layer == plane_layer
                     and getattr(oz, 'polygon', None)
                     and point_in_polygon(pt[0], pt[1], oz.polygon)),
                    default=0)
            if getattr(z, 'priority', 0) >= _own_priority:
                return False
    x, y = pt
    probes = ((x, y), (x + margin, y), (x - margin, y),
              (x, y + margin), (x, y - margin))
    if not any(all(point_in_polygon(px, py, poly) for px, py in probes)
               for poly in zone_polys):
        return False
    m2 = margin
    for v in (pcb_data.vias if copper is None else copper.vias_near(x, y, m2)):
        if v.net_id != net_id and \
                math.hypot(x - v.x, y - v.y) < v.size / 2 + m2:
            return False
    for s in (pcb_data.segments if copper is None else copper.segs_near(x, y, m2)):
        if s.net_id == net_id or s.layer != plane_layer:
            continue
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        L2 = dx * dx + dy * dy
        t = max(0.0, min(1.0, ((x - s.start_x) * dx + (y - s.start_y) * dy) / L2)) if L2 else 0.0
        if math.hypot(x - (s.start_x + t * dx), y - (s.start_y + t * dy)) < s.width / 2 + m2:
            return False
    from check_drc import point_to_pad_distance
    for pads in (pcb_data.pads_by_net.values() if copper is None
                 else (copper.pads_near(x, y, m2),)):
        for p in pads:
            if p.net_id == net_id:
                continue
            if p.drill <= 0 and plane_layer not in p.layers and '*.Cu' not in p.layers:
                continue
            # Exact outline distance: the radial max-dim/2 test over-rejects
            # near rectangular pads and starved thin lobes of pseudo-anchors.
            if point_to_pad_distance(x, y, p) < m2:
                return False
    return True


def _nearest_cell_points(cells, coord, near_pt, k: int = 8,
                         validity=None, interior_cache=None):
    """The k INTERIOR region fill cells closest to near_pt, as float points.
    A deep fill cell is electrically the region (new copper starting there
    lands in the zone fill), so these serve as pseudo-anchors. `validity`
    (optional callable) filters candidates to provably-real fill points."""
    pts = _subsample_cell_points(cells, coord, max_pts=2000,
                                 interior_cache=interior_cache)
    pts = sorted(pts, key=lambda p: (p[0] - near_pt[0]) ** 2 + (p[1] - near_pt[1]) ** 2)
    if validity is None:
        return pts[:k]
    out = []
    for p in pts:
        if validity(p):
            out.append(p)
            if len(out) >= k:
                break
    return out


def find_region_connection_points(
    region_anchors: List[List[Tuple[float, float]]],
    region_cells: List[Set[Tuple[int, int]]],
    coord: GridCoord,
    interior_cache=None
) -> List[Tuple[int, int, Tuple[float, float], Tuple[float, float], float]]:
    """
    Find MST edges connecting disconnected regions using closest anchor points.

    Args:
        region_anchors: List of anchor point lists per region
        region_cells: List of grid cell sets per region (unused for now, anchors suffice)
        coord: Grid coordinate converter

    Returns:
        List of (region_i, region_j, point_i, point_j, distance) for MST edges
    """
    n_regions = len(region_anchors)
    if n_regions < 2:
        return []

    # Closest approach between regions is measured over the regions' FILL
    # CELLS (subsampled) plus their anchors -- not anchors alone. A region's
    # only anchor can sit 20mm from where its island nearly touches the
    # other region (castor +3.3VA: RV1's pad at (58.5,66.9) vs the 4mm hop
    # at (55,87) Andy bridged by hand); anchor-only selection then asks the
    # router for the long way through the dense middle and fails.
    region_pts: List[List[Tuple[float, float]]] = []
    for i in range(n_regions):
        pts = list(region_anchors[i])
        pts.extend(_subsample_cell_points(
            region_cells[i] if i < len(region_cells) else (), coord,
            interior_cache=interior_cache))
        region_pts.append(pts)

    # Per-region float coordinate arrays for the vectorized closest-approach
    # query below. Built once (not per region PAIR) so the O(n_regions^2) pass
    # reuses them.
    region_np = [np.asarray(pts, dtype=np.float64).reshape(-1, 2)
                 for pts in region_pts]

    edges: List[Tuple[float, int, int, Tuple[float, float], Tuple[float, float]]] = []

    for i in range(n_regions):
        Pi = region_np[i]
        if Pi.shape[0] == 0:
            continue
        for j in range(i + 1, n_regions):
            Pj = region_np[j]
            if Pj.shape[0] == 0:
                continue
            # Closest approach between the two point sets. The old pure-Python
            # double loop was O(N_i x N_j) per region pair (each region up to
            # ~100 anchors + 400 subsampled fill cells), the dominant cost of the
            # region-join MST on big multi-region plane nets (#351). np.argmin
            # over the row-major dist^2 matrix returns the FIRST global minimum in
            # (i-outer, j-inner) order -- bit-identical to the brute force's
            # strict-`<` first-minimum tie-break -- so the selected points, and
            # thus the routed edges, are unchanged; only the inner scan moves to C.
            dx = Pi[:, 0][:, None] - Pj[:, 0][None, :]
            dy = Pi[:, 1][:, None] - Pj[:, 1][None, :]
            flat = int((dx * dx + dy * dy).argmin())
            ii, jj = divmod(flat, Pj.shape[0])
            # Return the ORIGINAL tuple objects (not numpy scalars) so downstream
            # identity/`in` checks on the points behave exactly as before.
            best_pi = region_pts[i][ii]
            best_pj = region_pts[j][jj]
            best_dist = math.sqrt((best_pi[0] - best_pj[0]) ** 2
                                  + (best_pi[1] - best_pj[1]) ** 2)
            edges.append((best_dist, i, j, best_pi, best_pj))

    # Sort by distance and build MST using Kruskal's algorithm
    edges.sort(key=lambda e: e[0])

    mst_uf = UnionFind()
    mst_edges: List[Tuple[int, int, Tuple[float, float], Tuple[float, float], float]] = []

    for dist, i, j, pi, pj in edges:
        if not mst_uf.connected(i, j):
            mst_uf.union(i, j)
            mst_edges.append((i, j, pi, pj, dist))
            if len(mst_edges) == n_regions - 1:
                break

    return mst_edges


# How many open-space candidates are material-tested before giving up (a model
# query per probe is not free). The probe ORDER is what makes this bound safe:
# candidates are ranked most-open first and then NEAREST THE REGION'S CENTROID.
# Ranking by raw grid order instead is a trap -- the net's own copper is
# excluded from the obstacle map, so clearance saturates across most of the
# +-search_radius box and the tie-break decides everything; grid order then
# probes only the far-left columns (2.5% of the box at a 0.1mm routing grid,
# every one of them ~5mm off the region), so the search reports "no valid open
# point" while hundreds sit next to the region, and the fallback silently stops
# rescuing exactly the hemmed-in shards it exists for.
_OPEN_SPACE_VALIDITY_PROBES = 256


def find_open_space_point(
    anchors: List[Tuple[float, float]],
    base_obstacles: GridObstacleMap,
    plane_layer_idx: int,
    coord: GridCoord,
    search_radius: float = 5.0,
    bounds: Optional[Tuple[float, float, float, float]] = None,
    validity=None
) -> Optional[Tuple[float, float]]:
    """
    Find the most open space near a region's anchors - a point with maximum clearance from obstacles.

    Args:
        anchors: List of anchor points in the region
        base_obstacles: Obstacle map to check clearance against
        plane_layer_idx: Layer index to check for obstacles
        coord: Grid coordinate converter
        search_radius: How far from anchors to search (mm)
        validity: Optional callable(x, y) -> bool the returned point must
            satisfy. WITHOUT it this function answers "where is the emptiest
            cell within search_radius of the region's centroid", which is a
            question about the OBSTACLE MAP and says nothing about the
            region's own copper -- the emptiest cell is typically a bare gap
            metres of grid away from any fill. Fed to the connection A* as an
            extra seed (see _try_route_between_regions) that point is the
            cheapest cell in the neighbourhood, so the search lands on it and
            the strap's end connects nothing (neo6502 GND: 15 joins routed
            open-space-to-open-space, one of them a 0.1mm strap between two
            regions' open points, all correctly rejected by the #479 endpoint
            verification -- which then burned each pair's whole try
            allowance). Callers that use the result as a seed MUST pass the
            same material predicate the join is verified against.

    Returns:
        (x, y) of the most open point, or None if no good point found
    """
    if not anchors:
        return None

    # Find centroid of anchors as search center
    cx = sum(a[0] for a in anchors) / len(anchors)
    cy = sum(a[1] for a in anchors) / len(anchors)

    search_radius_grid = coord.to_grid_dist(search_radius)
    center_gx, center_gy = coord.to_grid(cx, cy)

    best_clearance = 0
    best_point = None
    candidates: List[Tuple[int, int, int, int]] = []

    # Search in a grid around the centroid
    for dx in range(-search_radius_grid, search_radius_grid + 1):
        for dy in range(-search_radius_grid, search_radius_grid + 1):
            gx, gy = center_gx + dx, center_gy + dy

            # Skip cells outside the board (bounds = board area minus edge
            # clearance). Empty space beyond the outline scores maximum clearance,
            # so without this the "most open" point lands off-board, placing the
            # open-space via and its route outside the edge (issue #119).
            if bounds is not None:
                fx, fy = coord.to_float(gx, gy)
                if not (bounds[0] <= fx <= bounds[2] and bounds[1] <= fy <= bounds[3]):
                    continue

            # Skip if this cell is blocked
            if base_obstacles.is_blocked(gx, gy, plane_layer_idx):
                continue

            # Skip if via placement is blocked here
            if base_obstacles.is_via_blocked(gx, gy):
                continue

            # Calculate clearance - distance to nearest blocked cell
            clearance = _calculate_clearance(gx, gy, base_obstacles, plane_layer_idx, max_check=10)

            if validity is None:
                if clearance > best_clearance:
                    best_clearance = clearance
                    best_point = coord.to_float(gx, gy)
            elif clearance >= 2:
                # Deterministic order: most open first, then nearest the
                # region, then grid order (see _OPEN_SPACE_VALIDITY_PROBES).
                candidates.append((-clearance,
                                   (gx - center_gx) ** 2 + (gy - center_gy) ** 2,
                                   gx, gy))

    if validity is None:
        # Only return if we found a point with meaningful clearance (at least 2 grid steps)
        if best_clearance >= 2:
            return best_point
        return None

    candidates.sort()
    for _c, _d2, gx, gy in candidates[:_OPEN_SPACE_VALIDITY_PROBES]:
        fx, fy = coord.to_float(gx, gy)
        if validity(fx, fy):
            return (fx, fy)
    return None


def _calculate_clearance(
    gx: int, gy: int,
    obstacles: GridObstacleMap,
    layer_idx: int,
    max_check: int = 10
) -> int:
    """Calculate clearance from a grid cell to nearest obstacle.

    #546: walk each Chebyshev ring's PERIMETER directly. The old loop scanned
    the full (2r+1)^2 square and filtered with `abs(dx) == r or abs(dy) == r`
    -- ~1500 wasted iterations per call at max_check=10, 795M abs() calls in
    a 6-minute crkbd profile (65s, the hottest Python frame after the edge
    kernels). The result only depends on WHICH ring first contains a blocked
    cell, so perimeter order does not matter."""
    is_blocked = obstacles.is_blocked
    for r in range(1, max_check + 1):
        for dx in range(-r, r + 1):
            if is_blocked(gx + dx, gy - r, layer_idx) or \
                    is_blocked(gx + dx, gy + r, layer_idx):
                return r - 1
        for dy in range(-r + 1, r):
            if is_blocked(gx - r, gy + dy, layer_idx) or \
                    is_blocked(gx + r, gy + dy, layer_idx):
                return r - 1
    return max_check


from terminal_colors import GREEN, RED, YELLOW, RESET


def join_width_ladder(min_w: float, max_w: float,
                      base: Optional[float] = None) -> List[float]:
    """The widths a region join tries, narrowest first: ``min_w``, then
    base*2, base*4, ... above ``min_w`` up to ``max_w``, then ``max_w``.
    ``base`` None is ``min_w`` (min, 2min, 4min, ...)."""
    widths = [min_w]
    w = (base or min_w) * 2
    while w <= max_w:
        if w > min_w + 1e-9:
            widths.append(w)
        w = w * 2
    if widths[-1] < max_w:
        widths.append(max_w)
    return widths


def _try_route_between_regions(
    anchors_i: List[Tuple[float, float]],
    anchors_j: List[Tuple[float, float]],
    base_obstacles: GridObstacleMap,
    plane_layer_idx: int,
    routing_layers: List[str],
    config: GridRouteConfig,
    net_vias: List[Tuple[float, float]],
    max_track_width: float,
    min_track_width: float,
    max_iterations: int,
    coord: GridCoord,
    verbose: bool = False,
    router: Optional[GridRouter] = None,
    bounds: Optional[Tuple[float, float, float, float]] = None,
    pcb_data=None,
    net_id: Optional[int] = None,
    open_ok_i=None,
    open_ok_j=None,
    widen_obstacles: Optional[GridObstacleMap] = None,
    widen_map_width: Optional[float] = None,
) -> Tuple[Optional[Tuple[List[Tuple[float, float, str]], List[Tuple[float, float]]]], float, Optional[Tuple[float, float]]]:
    """
    Try to route between two regions, attempting multiple track widths.

    Tries track widths from max to min, then falls back to open-space routing.

    Args:
        anchors_i: Anchor points in source region
        anchors_j: Anchor points in target region
        base_obstacles: Obstacle map
        plane_layer_idx: Index of the plane layer
        routing_layers: All routing layer names
        config: Routing configuration
        net_vias: Existing via positions on this net
        max_track_width: Maximum track width to try
        min_track_width: Minimum track width to try
        max_iterations: Max routing iterations
        coord: Grid coordinate converter
        verbose: Print debug info
        open_ok_i / open_ok_j: material predicates callable(x, y) -> bool for
            the two regions. The open-space fallback below seeds the A* with a
            point that is merely EMPTY, not on either region -- these gate it
            so a fallback seed can only be a point the join's endpoint
            verification would accept as that region's material. Omitted
            (None) restores the pre-fix behavior of seeding any open cell.
        widen_obstacles / widen_map_width: a map stamped at a width below
            min_track_width (a caller that raised the min, e.g. --escalation
            off), and that width. The min-width route uses base_obstacles;
            the widening steps use this map, with margins from its width,
            and that width's doublings -- the steps a run starting at it
            tries -- so a raised min never ends a join narrower than that
            run would. None = widen on base_obstacles, as before.

    Returns:
        Tuple of (route_result, track_width_used, open_space_via_if_used)
    """
    import time as _time
    _attempt_count = 0
    _total_route_time = 0.0
    _attempt_details = []
    _any_exhausted = False

    # #612 gap 6: a bare (x, y) seed that is an SMD pad of this net on some
    # OTHER layer must stamp on the PAD's layer -- _stamp puts 2-tuple
    # non-via seeds on plane_layer_idx, so a strap "joining" a cross-layer
    # region landed on copper that isn't the island's. Convert such seeds to
    # the (x, y, layer) form _stamp already understands. Fill pseudo-anchors
    # (not pads) correctly stay on the plane layer.
    _smd_lname: Dict[Tuple[float, float], str] = {}
    if pcb_data is not None and net_id is not None:
        from kicad_parser import pad_is_plated_through as _pipt612
        _plname = routing_layers[plane_layer_idx] \
            if 0 <= plane_layer_idx < len(routing_layers) else None
        for _p in pcb_data.pads_by_net.get(net_id, []):
            if _pipt612(_p) or (_p.drill or 0) > 0:
                continue
            _pls = [l for l in (_p.layers or []) if l in routing_layers]
            if _pls and _plname not in _pls:
                _smd_lname[(round(_p.global_x, 3),
                            round(_p.global_y, 3))] = _pls[0]

    def _lift(pts):
        if not _smd_lname:
            return pts
        out = []
        for pt in pts:
            if len(pt) == 2:
                _ln = _smd_lname.get((round(pt[0], 3), round(pt[1], 3)))
                if _ln is not None:
                    out.append((pt[0], pt[1], _ln))
                    continue
            out.append(pt)
        return out

    def _try_route(src, tgt, margin, iters, label, obstacles=None):
        """Helper to attempt one route and track stats."""
        nonlocal _attempt_count, _total_route_time
        _t0 = _time.time()
        result, used_iters = route_plane_connection_wide(
            _lift(src), _lift(tgt),
            plane_layer_idx=plane_layer_idx,
            routing_layers=routing_layers,
            base_obstacles=(base_obstacles if obstacles is None
                            else obstacles),
            config=config,
            net_vias=net_vias,
            track_margin=margin,
            max_iterations=iters,
            verbose=verbose,
            router=router
        )
        _dt = _time.time() - _t0
        _attempt_count += 1
        _total_route_time += _dt
        nonlocal _any_exhausted
        if not result and used_iters >= iters * 0.95:
            _any_exhausted = True
        _attempt_details.append(f"{label} {'OK' if result else 'fail'} {_dt:.2f}s/{used_iters}it")
        return result, used_iters

    if not anchors_i or not anchors_j:
        return None, min_track_width, None, False

    if widen_obstacles is not None and widen_map_width:
        wide_map, wide_map_w = widen_obstacles, widen_map_width
    else:
        wide_map, wide_map_w = base_obstacles, min_track_width
    track_widths_narrow_first = join_width_ladder(
        min_track_width, max_track_width, wide_map_w)

    result = None
    track_width = min_track_width
    open_space_via = None
    base_iterations = 0  # iterations used by narrowest successful route

    # Route from the region with FEWER anchors as SOURCES. A multi-source A* with
    # many sources and few targets floods a broad, weakly-guided frontier and often
    # exhausts the whole budget WITHOUT finding a path, whereas few-sources ->
    # many-targets beelines: its heuristic (distance to the NEAREST of many targets)
    # is far more informative and the frontier stays focused. On daisho, routing the
    # 299-anchor GND region as ~128 source cells toward a 1-anchor region exhausted
    # 200k iterations and FAILED, while the reverse (few sources -> that big region
    # as target) found the same connection in ~2k -- and edges list the giant region
    # first, so the old fixed A->B order paid the 200k failure on ~every big-region
    # edge before the reverse succeeded. Ordering cheap-direction-first is purely a
    # search-efficiency choice: same obstacle map, same connectivity (#263).
    if len(anchors_i) <= len(anchors_j):
        lo_src, hi_tgt = anchors_i, anchors_j
    else:
        lo_src, hi_tgt = anchors_j, anchors_i

    def _try_route_clear(src, tgt, iters, label):
        """_try_route at min_track_width, kept only where the legs that
        stand on its seeds are clear (wide_route_clear, the predicate the
        widening step below gates on).

        Why: the search's source/target seed cells are exemption-cleared
        (clone_fresh / add_source_target_cell), so its last step may enter a
        seed that stands inside another net's keep-out. A region's seeds are
        points of its FILL, and fill stands nearer a foreign track than a
        strap's centre may -- by half the strap's width where the zone's
        clearance is the track's. The map is exact for every other cell, and
        the minimum-width route was taken as validated on that ground; the
        leg INTO such a seed was never measured. Measured on a 4-layer
        board: a 0.2 mm join strap ended on a fill seed 0.054 mm, copper to
        copper, from a signal track the same plane pass had just re-laid.

        ONLY THE END LEGS are measured: the first and the last same-layer
        step of the route, the two that stand on a seed. Every other cell is
        one the map let the search onto, and a whole-route measurement could
        refuse there only by its own finer tolerance against the grid --
        copper that ships graded clean, and a join the plane would lose. A
        route whose end legs are clear is kept as it always was.

        A refused end leg drops the seed it stands on and the route is tried
        again -- the region is one conductor, another of its anchors serves
        -- at most once per seed. With no other seed left there is no route:
        the join is reported unjoined, as any join that finds no way is."""
        if pcb_data is None or net_id is None:
            return _try_route(src, tgt, 0, iters, label)
        src, tgt = list(src), list(tgt)
        used = 0
        for _ in range(len(src) + len(tgt)):
            res, used = _try_route(src, tgt, 0, iters, label)
            if res is None:
                return res, used
            pts = res[0]
            bad = None
            for end, nxt in ((0, 1), (len(pts) - 1, len(pts) - 2)):
                if not 0 <= nxt < len(pts) or pts[end][2] != pts[nxt][2]:
                    continue
                if not wide_route_clear([pts[nxt], pts[end]], min_track_width,
                                        pcb_data, net_id, config):
                    bad = pts[end]
                    break
            if bad is None:
                return res, used
            cell = coord.to_grid(bad[0], bad[1])
            keep_s = [a for a in src if coord.to_grid(a[0], a[1]) != cell]
            keep_t = [a for a in tgt if coord.to_grid(a[0], a[1]) != cell]
            if (len(keep_s), len(keep_t)) == (len(src), len(tgt)) \
                    or not keep_s or not keep_t:
                break
            _attempt_details.append(
                f"seed ({bad[0]:.2f}, {bad[1]:.2f}) in a keep-out: dropped")
            src, tgt = keep_s, keep_t
        return None, used

    # Step 1: Try minimum width first (both directions) with full budget
    result, base_iterations = _try_route_clear(
        lo_src, hi_tgt, max_iterations, f"w={min_track_width:.2f}mm few->many")

    if result is None:
        result, base_iterations = _try_route_clear(
            hi_tgt, lo_src, max_iterations, f"w={min_track_width:.2f}mm many->few")

    if result is None:
        # Can't route even at min width - try open-space fallback
        _t0 = _time.time()
        open_i = find_open_space_point(anchors_i, base_obstacles, plane_layer_idx, coord,
                                       bounds=bounds, validity=open_ok_i)
        open_j = find_open_space_point(anchors_j, base_obstacles, plane_layer_idx, coord,
                                       bounds=bounds, validity=open_ok_j)
        _dt_open = _time.time() - _t0
        _attempt_details.append(f"open-search {_dt_open:.2f}s")
        _total_route_time += _dt_open

        open_attempts = []
        if open_i:
            open_attempts.append((anchors_i + [open_i], anchors_j, open_i))
        if open_j:
            open_attempts.append((anchors_i, anchors_j + [open_j], open_j))
        if open_i and open_j:
            open_attempts.append((anchors_i + [open_i], anchors_j + [open_j], open_i))

        for src, tgt, via_candidate in open_attempts:
            result, base_iterations = _try_route_clear(src, tgt, max_iterations, "open")
            if result:
                route_pts = result[0]
                for pt in route_pts:
                    if abs(pt[0] - via_candidate[0]) < 0.01 and abs(pt[1] - via_candidate[1]) < 0.01:
                        open_space_via = via_candidate
                        break
                break

    # Step 2: If we found a route at min width, try wider widths with bounded budget
    if result is not None and len(track_widths_narrow_first) > 1:
        narrow_result = result
        # Wider width is an OPTIONAL upgrade over the already-successful narrow
        # route, so cap its budget at the standard max_iterations: a widening that
        # can't fit the corridor then fails fast instead of exhausting up to 3x a
        # large base. On daisho base_iterations reached ~200k, so the old 3x gave
        # ~600k-iteration FAILING searches per edge (2-8s each, x every edge that
        # routed narrow) -- a dominant slice of the multi-minute region-connect
        # phase (#263). Never below base_iterations, so a legitimate widening
        # through the same corridor (needs ~base) still succeeds; only the trace
        # WIDTH is affected on a miss, never whether the regions connect.
        iter_budget = min(max(base_iterations * 3, 1000), max_iterations)

        # Try wider widths (skip min_track_width which we already did)
        for try_width in track_widths_narrow_first[1:]:
            # +1.0 cell quantization guard (issue #268): the obstacle stamp
            # blocks cell CENTERS strictly inside the keep-out radius, so the
            # outermost blocked cell sits up to ~one cell inside it; a bare
            # margin measured from that shell lets a widened trunk land tens of
            # um inside the NPTH/copper floor. #156 made the base margin the
            # exact FRACTIONAL extra half-width (no ceil); one full extra cell
            # on top is provably sufficient for any obstacle phase, and a
            # widened plane join is upgrade-only copper in open space, so the
            # cushion costs nothing that matters here. Replacing this with the
            # #505 lattice snap was tried and REVERTED: wide_route_clear below
            # is the real gate, so the bigger margin only refused good
            # corridors (sechzig: identical DRC, 2.0mm trunks 9 -> 4).
            track_margin = 1.0 + _track_margin_for_width(
                try_width, wide_map_w, config.grid_step)

            wider, _ = _try_route(
                lo_src, hi_tgt, track_margin, iter_budget,
                f"w={try_width:.2f}mm few->many", wide_map)

            if wider is None:
                wider, _ = _try_route(
                    hi_tgt, lo_src, track_margin, iter_budget,
                    f"w={try_width:.2f}mm many->few", wide_map)

            if wider is not None:
                # Seed cells are exemption-cleared (clone_fresh), so the
                # width margin cannot protect upgraded copper anchored on
                # them -- verify the wide route's real geometry (foreign
                # copper, board edge, NPTH) and stop upgrading on conflict
                # (crkbd: 22 repair straps 0.05mm inside the edge band).
                if pcb_data is not None and net_id is not None and \
                        not wide_route_clear(wider[0], try_width, pcb_data,
                                             net_id, config):
                    break
                result = wider
                track_width = try_width
            else:
                break  # If this width fails, wider ones will too

    if verbose:
        print(f"({_attempt_count} attempts, {_total_route_time:.1f}s: {'; '.join(_attempt_details)}) ", end="", flush=True)

    return result, track_width, open_space_via, _any_exhausted


# Cap on how many anchors of a region are fed into the connection A* as
# source/target seeds. A giant plane region (e.g. daisho's GND Region 0 has
# 320 anchors) otherwise pushes thousands of source/target cells into EVERY A*
# attempt, across N track widths x N region pairs -- the dominant cost of
# repair_planes on dense boards. Regions are internally connected,
# so routing between the anchors nearest each region's connection point is
# optimal; the full anchor set is retried as a fallback if the reduced route
# fails, so no connection is lost.
ANCHOR_SEED_CAP = 16


def _nearest_anchors(anchors, point, k=ANCHOR_SEED_CAP):
    """The <=k anchors nearest `point`. Returns `anchors` unchanged when there
    are <= k of them (no behavior change for small regions) or `point` is None."""
    if point is None or len(anchors) <= k:
        return anchors
    px, py = point
    return sorted(anchors, key=lambda a: (a[0] - px) ** 2 + (a[1] - py) ** 2)[:k]


def route_disconnected_regions(
    net_id: int,
    net_name: str,
    plane_layer: str,
    zone_bounds: Tuple[float, float, float, float],
    pcb_data: PCBData,
    config: GridRouteConfig,
    base_obstacles: GridObstacleMap,
    layer_map: Dict[str, int],
    zone_clearance: float = 0.2,
    max_track_width: float = 2.0,
    min_track_width: float = 0.2,
    track_via_clearance: float = defaults.PLANE_TRACK_VIA_CLEARANCE,
    hole_to_hole_clearance: float = 0.3,
    analysis_grid_step: float = 0.5,
    max_iterations: int = 200000,
    verbose: bool = False,
    zone_layers: Optional[Set[str]] = None,
    debug_connectivity: bool = False,
    zone_clearances: Optional[Dict[str, float]] = None,
    progress_callback=None,
    cancel_check=None,
    split_report: bool = True,
    narrow_track_width: Optional[float] = None,
    widen_map_width: Optional[float] = None
) -> Tuple[List[Dict], List[Dict], int, List[List[Tuple[float, float]]], List[Tuple[List[Tuple[float, float]], str]]]:
    """
    Detect and route between disconnected zone regions.

    Args:
        net_id: Net ID of the plane
        net_name: Net name for logging
        plane_layer: Layer of the plane
        zone_bounds: (min_x, min_y, max_x, max_y) of the zone area
        pcb_data: PCB data
        config: Routing configuration
        base_obstacles: Pre-built obstacle map (will be modified with new routes)
        layer_map: Dict mapping layer names to indices
        zone_clearance: Clearance for zone fill
        max_track_width: Maximum track width for connections (mm)
        min_track_width: Minimum track width for connections (mm)
        track_via_clearance: Clearance from track to other nets' vias
        max_iterations: Maximum A* iterations per route attempt
        verbose: Print debug info
        zone_layers: Layers that have zones for this net (for cross-layer connectivity)
        debug_connectivity: If True, return connectivity paths from flood fill analysis
        zone_clearances: Per-layer zone clearances (layer -> clearance)
        progress_callback: Optional callable(current, total, label) invoked at
            region discovery and per connection attempt (issue #364)
        cancel_check: Optional callable returning True to abort; checked
            before each region connection (issue #364)
        split_report: False suppresses the red Zone SPLIT banners (#609
            dropped-island, #611 kept-island). Used by the per-layer
            follow-up joins so the banners the primary call already printed
            are not repeated; the tallies are still recorded.
        narrow_track_width: The width of the last-resort narrow bridge
            (#217), tried when no join fits at min_track_width. None = the
            run's --track-width (config.track_width).
        widen_map_width: The run's own minimum join width, when the caller
            raised min_track_width above it. The joins then widen on a map
            stamped at this width (built lazily, like the narrow map), with
            its doublings, as a run starting at it would. None = widen on
            base_obstacles from min_track_width, as before.

    Returns:
        Tuple of (list of segment dicts, list of via dicts, number of routes added,
                  list of route paths for debug, list of connectivity paths (path, layer))
    """
    coord = GridCoord(config.grid_step)
    # region_cells below are ANALYSIS-grid lattice points (find_disconnected_
    # zone_regions floods at analysis_grid_step, not the routing step) -- every
    # cell->float conversion must use this coord, or the points shrink by
    # analysis/routing (5x) toward the origin and the closest-pair scan feeds
    # the join router off-board targets.
    cell_coord = GridCoord(analysis_grid_step)

    # Find disconnected regions (checking connectivity across all layers)
    if progress_callback:
        progress_callback(0, 0, f"{net_name}: finding disconnected regions...")
    routing_layers = list(layer_map.keys())
    region_anchors, region_cells, connectivity_paths, region_islands = \
        find_disconnected_zone_regions(
            net_id, plane_layer, zone_bounds, pcb_data, config, zone_clearance,
            analysis_grid_step, routing_layers, zone_layers, debug_connectivity,
            zone_clearances=zone_clearances
        )

    n_regions = len(region_anchors)
    # #611: islands KiCad KEEPS on refill (they carry same-net copper) that
    # this pass cannot join -- below the join area bar, or cut off on a
    # poured layer other than the primary analysis layer (a 5-layer GND is
    # analysed in ONE call with plane_layer = the first poured layer, and
    # these used to be structurally invisible: no region, no tally, "Zone is
    # fully connected" over a plane KiCad grades as missing a connection).
    # Report-only -- copper is unchanged; the post-write kicad-cli oracle
    # recheck is what attempts these.
    _kept_n, _kept_mm2, _kept_layers, _kept_details = getattr(
        find_disconnected_zone_regions, '_last_kept_unjoined',
        (0, 0.0, (), ()))
    if _kept_n and split_report:
        print(f"  {RED}Zone SPLIT: {_kept_n} island(s) ({_kept_mm2:.1f} mm^2) "
              f"on {', '.join(_kept_layers)} carry same-net copper, so KiCad "
              f"KEEPS them on refill and flags the missing connection "
              f"(#611){RESET}")
        for (_kl, _kmm2, _kx, _ky) in _kept_details:
            print(f"    - {_kl} near ({_kx}, {_ky}): {_kmm2:.1f} mm^2")
        print(f"    Joins from this call seed from the primary analysis "
              f"layer ({plane_layer}); a follow-up join runs with each "
              f"flagged layer primary (#611).")
    if n_regions < 2:
        n_anchors = len(region_anchors[0]) if region_anchors else 0
        # #609: do NOT claim "fully connected" when the discovery just found
        # pour islands and discarded them. They are skipped because KiCad's
        # filler will DELETE them (island_removal_mode 0 + a truly bare
        # island), which is a different statement from "the zone is whole" --
        # the pour IS split, the copper is about to disappear, and the
        # reference plane under whatever crosses it has a hole. Saying
        # "fully connected" here is what let a split plane ship: the summary
        # was clean, the zone check was clean, and the break only appeared
        # once the zones were refilled.
        _drop_n, _drop_mm2 = getattr(
            find_disconnected_zone_regions, '_last_dropped', (0, 0.0))
        if _drop_n and split_report:
            print(f"  {RED}Zone SPLIT: 1 anchored region plus {_drop_n} "
                  f"stranded island(s) ({_drop_mm2:.1f} mm^2) with no pad, "
                  f"via or track on them{RESET}")
            print(f"    Not joined: the zone's island_removal_mode deletes "
                  f"isolated islands, so KiCad ERASES this copper on refill "
                  f"-- strapping it would ship copper that is never poured.")
            print(f"    But the pour IS cut here. Grade with "
                  f"'kicad-cli pcb drc --refill-zones' (without the refill "
                  f"the check reads a stale fill and reports 0), and treat a "
                  f"split reference plane as a return-path/impedance defect, "
                  f"not just a connectivity one (#609).")
        elif not _kept_n and not _drop_n:
            # Only claim it when BOTH tallies are empty -- a kept-unjoined
            # island (#611) is a split even though the region list has one
            # entry. (split_report=False keeps a follow-up call from
            # re-printing banners the primary call already showed.)
            print(f"  Zone is fully connected ({n_anchors} anchors in 1 region)")
        return [], [], 0, [], connectivity_paths

    # #513 item 8 (idempotency): the region model can read a plane as split
    # when existing copper it cannot chain (T-junction straps, prior-run
    # repairs) in fact bridges it -- and each rerun then re-laid the same
    # joins (peaksat, rc2014, nesora; din41612 even re-introduced a fixed
    # pinch via the recomputed multi-net Voronoi). When EVERY detected region
    # carries anchors (no pad-less orphan islands, which the net-level check
    # cannot speak for) and the authoritative fill-aware grader says the net
    # is fully connected, the split is a model artifact: skip the joins.
    if all(region_anchors):
        try:
            from check_connected import check_net_connectivity as _cnc8
            _segs8 = [s for s in pcb_data.segments if s.net_id == net_id]
            _vias8 = [v for v in pcb_data.vias if v.net_id == net_id]
            _pads8 = pcb_data.pads_by_net.get(net_id, [])
            _zones8 = [z for z in (getattr(pcb_data, 'zones', None) or [])
                       if z.net_id == net_id]
            _res8 = _cnc8(net_id, _segs8, _vias8, _pads8, _zones8,
                          tolerance=0.02, pcb_data=pcb_data)
            if _res8.get('connected'):
                print(f"  {len(region_anchors)} model region(s) already "
                      f"bridged by existing copper per the fill-aware grader "
                      f"-- skipping joins (idempotent rerun, #513 item 8)")
                return [], [], 0, [], connectivity_paths
        except Exception:
            pass

    # Count total anchors per region for display
    total_anchors = sum(len(anchors) for anchors in region_anchors)
    print(f"  Found {n_regions} disconnected regions ({total_anchors} total anchors)")
    if verbose:
        for i, anchors in enumerate(region_anchors):
            print(f"    Region {i}: {len(anchors)} anchor(s)")

    # Per-region interior-fill-point memo, scoped to this join: the closest-
    # pair scan and every join's pseudo-anchor lookup erode + float-convert
    # the SAME region's cells repeatedly (~90 ms per 40k-cell pour), so
    # memoize per region (#351).
    interior_cache: Dict[int, tuple] = {}

    # Prim-style incremental joining (#479 duodyne, 40-shard GND pour): the
    # old up-front Kruskal MST froze every (region pair, landing point) before
    # any routing happened, so a region that merged early still funneled every
    # later join through its own few anchors (duodyne's region 14, 2 anchors,
    # served as forced hub for 4 joins), and join copper was never reusable.
    # Instead: repeatedly pick the geometrically-closest pair of CURRENT
    # components, route it, merge, and append the routed strap's vertices to
    # the merged component's point set -- every later join may land on any
    # member region OR any earlier strap, so the blob grows like Prim's tree
    # and straps are reused instead of paralleled. A pair that fails to route
    # is excluded and the next-closest pair is tried (the old MST lost that
    # tree edge outright).
    planned = n_regions - 1
    comp_roots: Set[int] = set(range(n_regions))
    comp_members: Dict[int, List[int]] = {i: [i] for i in range(n_regions)}
    comp_pts: Dict[int, List[Tuple[float, float]]] = {}
    for i in range(n_regions):
        pts = list(region_anchors[i])
        pts.extend(_subsample_cell_points(
            region_cells[i] if i < len(region_cells) else (), cell_coord,
            interior_cache=interior_cache))
        comp_pts[i] = pts
    # Full (unsubsampled) cell sets per component, for endpoint verification.
    comp_cells: Dict[int, Set[Tuple[int, int]]] = {
        i: set(region_cells[i]) if i < len(region_cells) else set()
        for i in range(n_regions)}
    comp_strikes: Dict[int, int] = {}   # failed ladders per component
    comp_success: Dict[int, int] = {}   # successful joins per component
    # Fill-island keys per component (fill-path discovery only): the
    # endpoint verification tests strap landings against the MODEL, which
    # sees thin real fill the coarse cell gather misses.
    comp_islands: Dict[int, Set[tuple]] = {
        i: set(region_islands[i]) if region_islands and i < len(region_islands)
        else set()
        for i in range(n_regions)}
    try:
        from plane_fill_model import get_fill_models as _gfm_join
        _join_models = _gfm_join(pcb_data, net_id)
    except Exception:
        _join_models = {}
    comp_np: Dict[int, np.ndarray] = {}
    _PAIR_PTS_CAP = 2000   # bound the closest-pair matrices on merged blobs

    def _comp_sampled_pts(root):
        pts = comp_pts[root]
        if len(pts) > _PAIR_PTS_CAP:
            step = (len(pts) + _PAIR_PTS_CAP - 1) // _PAIR_PTS_CAP
            pts = pts[::step]
        return pts

    def _comp_arr(root):
        arr = comp_np.get(root)
        if arr is None:
            arr = np.asarray(_comp_sampled_pts(root),
                             dtype=np.float64).reshape(-1, 2)
            comp_np[root] = arr
        return arr

    # ENDPOINT / SEED MATERIAL TEST (#479 duodyne): a point counts as a
    # component's own copper when it sits on one of the component's fill
    # ISLANDS per the model, within one analysis cell of its fill cells, or
    # within 0.75mm of an anchor / earlier strap vertex. Used for BOTH the
    # post-route endpoint verification below AND (since neo6502 GND) the
    # open-space fallback seed, so the search can no longer be handed a seed
    # the gate will reject.
    #
    # `strict` drops the 0.75mm branch. That branch is a post-hoc ACCEPTANCE
    # tolerance -- fine for judging a strap the router already committed to,
    # wrong as the objective a seed SEARCH optimizes against, because the
    # search would then hunt for a point that barely passes it and hand back a
    # strap ending up to 0.75mm of bare board short of the pour (#479's own
    # failure mode at a smaller radius). It also admits earlier straps'
    # vertices, which comp_pts stores LAYER-STRIPPED, so a B.Cu vertex would
    # vouch for an F.Cu point. Seed gating and the coincident-merge guard use
    # strict; the endpoint verification keeps the tolerance it shipped with.
    def _on_material(_root, _pt, strict=False):
        # Exact test first: does the landing point sit on one of the
        # component's fill ISLANDS per the model? (The coarse cell sets
        # below starve thin real islands -- quickfeather U6.29's joins
        # died UNVERIFIED on legitimate landings.)
        _keys = comp_islands.get(_root)
        if _keys:
            for _ms in _join_models.values():
                for _m in _ms:
                    _c = _m.query_component(_pt[0], _pt[1],
                                            size=min_track_width)
                    if _c is not None and _c > 0 \
                            and (id(_m), _c) in _keys:
                        return True
        _gx, _gy = cell_coord.to_grid(_pt[0], _pt[1])
        _cs = comp_cells.get(_root, ())
        for _dx in (-1, 0, 1):
            for _dy in (-1, 0, 1):
                if (_gx + _dx, _gy + _dy) in _cs:
                    return True
        if strict:
            return False
        _arr = _comp_arr(_root)
        if _arr.size:
            _d2 = ((_arr[:, 0] - _pt[0]) ** 2
                   + (_arr[:, 1] - _pt[1]) ** 2)
            if float(_d2.min()) <= 0.75 * 0.75:
                return True
        return False

    pair_cache: Dict[frozenset, Optional[tuple]] = {}
    # A failed pair is retried ONLY when a later merge meaningfully shrinks
    # its gap (< 0.75x the distance it failed at), and at most 3 times total:
    # without the gate, every unrelated merge revived the same impossible
    # pair and re-burned the full escalation ladder (duodyne comp 25: 14
    # budget-x5 attempts at the same walled 0-distance neck).
    failed_at: Dict[frozenset, Tuple[float, int]] = {}   # key -> (dist, tries)
    _RETRY_SHRINK = 0.75
    _MAX_PAIR_TRIES = 3
    # Every iteration either merges (components shrink) or burns fail budget /
    # marks a pair failed, so the loop terminates; the budget bounds the
    # pathological all-walls case well above any real board's needs.
    fail_budget = max(8, 3 * n_regions)

    def _invalidate_pairs(*gone):
        _g = set(gone)
        for k in [k for k in pair_cache if k & _g]:
            pair_cache.pop(k, None)
        # Failed marks survive under a REKEYED identity: the merged blob keeps
        # root min(i,j), so a failed pair {blob, X} keeps its key and its
        # distance gate; only distances are recomputed.

    def _merge_components(root_i, root_j, route_points):
        """Merge two components. The union's points PLUS the strap's vertices
        become landing space for every later join (trace reuse): a later join
        Ts into the strap instead of paralleling it. `route_points` may be
        empty (a coincident pair merged without emitting copper)."""
        _keep = min(root_i, root_j)
        _gone = root_j if _keep == root_i else root_i
        comp_members[_keep] = comp_members[root_i] + comp_members[root_j]
        comp_pts[_keep] = (comp_pts[root_i] + comp_pts[root_j]
                           + [(p[0], p[1]) for p in route_points])
        comp_cells[_keep] = (comp_cells.get(root_i, set())
                             | comp_cells.get(root_j, set())
                             | {cell_coord.to_grid(p[0], p[1])
                                for p in route_points})
        comp_success[_keep] = (comp_success.get(root_i, 0)
                               + comp_success.get(root_j, 0) + 1)
        comp_strikes[_keep] = (comp_strikes.get(root_i, 0)
                               + comp_strikes.get(root_j, 0))
        comp_islands[_keep] = (comp_islands.get(root_i, set())
                               | comp_islands.get(root_j, set()))
        if _gone != _keep:
            comp_members.pop(_gone, None)
            comp_pts.pop(_gone, None)
            comp_cells.pop(_gone, None)
            comp_strikes.pop(_gone, None)
            comp_success.pop(_gone, None)
            comp_islands.pop(_gone, None)
            comp_roots.discard(_gone)
        comp_np.pop(root_i, None)
        comp_np.pop(root_j, None)
        # Rekey failure gates onto the merged root (tightest distance, most
        # tries survive), then drop stale cached distances to the blob --
        # they get recomputed, and the retry gate decides eligibility.
        for _k in [k for k in failed_at if k & {root_i, root_j}]:
            _other = next(iter(_k - {root_i, root_j}), None)
            _e = failed_at.pop(_k)
            if _other is None or _other == _keep:
                continue
            _nk = frozenset((_keep, _other))
            _p = failed_at.get(_nk)
            failed_at[_nk] = _e if _p is None else (min(_e[0], _p[0]),
                                                   max(_e[1], _p[1]))
        _invalidate_pairs(root_i, root_j)

    def _pair_closest(ra, rb):
        Pa, Pb = _comp_arr(ra), _comp_arr(rb)
        if Pa.shape[0] == 0 or Pb.shape[0] == 0:
            return None
        dx = Pa[:, 0][:, None] - Pb[:, 0][None, :]
        dy = Pa[:, 1][:, None] - Pb[:, 1][None, :]
        d2 = dx * dx + dy * dy
        flat = int(d2.argmin())
        ii, jj = divmod(flat, Pb.shape[0])
        return (math.sqrt(float(d2.reshape(-1)[flat])),
                _comp_sampled_pts(ra)[ii], _comp_sampled_pts(rb)[jj])

    def _closest_component_pair():
        """Closest eligible pair of current components; deterministic
        (sorted roots, strict-< with root-tuple tie-break). A pair that
        failed before is eligible only if its gap shrank meaningfully since
        (merges added points) and its try budget remains. A component with
        >= 3 failed ladders and ZERO successful joins is walled (duodyne's
        7 pad islands each probed partner after partner, ~full escalation
        ladder apiece) -- stop pairing it and leave it to the gate."""
        best = None
        rs = sorted(r for r in comp_roots
                    if comp_success.get(r, 0) > 0
                    or comp_strikes.get(r, 0) < 3)
        for ai in range(len(rs)):
            for bi in range(ai + 1, len(rs)):
                key = frozenset((rs[ai], rs[bi]))
                if key not in pair_cache:
                    pair_cache[key] = _pair_closest(rs[ai], rs[bi])
                ent = pair_cache[key]
                if ent is None:
                    continue
                _f = failed_at.get(key)
                if _f is not None:
                    _fdist, _tries = _f
                    if _tries >= _MAX_PAIR_TRIES:
                        continue
                    if ent[0] >= _fdist * _RETRY_SHRINK:
                        continue
                cand = (ent, (rs[ai], rs[bi]))
                if best is None or ent[0] < best[0][0] \
                        or (ent[0] == best[0][0] and cand[1] < best[1]):
                    best = cand
        return best

    def _cap_near(pts, ref, cap):
        if len(pts) <= cap:
            return pts
        return sorted(pts, key=lambda p: ((p[0] - ref[0]) ** 2
                                          + (p[1] - ref[1]) ** 2, p))[:cap]

    def _cap_cover(pts, ref, cap):
        """Half nearest `ref`, half strided across the WHOLE set: the full-
        fallback must keep launch points far from the closest approach --
        a walled pocket is often reachable only by a long detour that starts
        elsewhere on the blob (duodyne comp 25: the old MST's successful
        126mm join launched ~30mm from the closest-approach point)."""
        if len(pts) <= cap:
            return pts
        near = _cap_near(pts, ref, cap // 2)
        step = (len(pts) + cap // 2 - 1) // (cap // 2)
        cover = pts[::step]
        return near + [p for p in cover if p not in near]

    print(f"  Joining {n_regions} regions incrementally "
          f"(closest components first, {planned} join(s) needed)...")
    if progress_callback:
        progress_callback(0, planned,
                          f"{net_name}: {n_regions} regions, "
                          f"{planned} join(s) needed")

    # Get plane layer index and routing layers from layer_map
    plane_layer_idx = layer_map.get(plane_layer)
    if plane_layer_idx is None:
        print(f"  Error: plane_layer '{plane_layer}' not in layer_map")
        return [], [], 0, []
    routing_layers = [l for l, _ in sorted(layer_map.items(),
                                           key=lambda kv: kv[1])]

    # Build list of existing vias and through-hole pads from this net (can be
    # reused as layer transitions). pad_is_plated_through, not "'*.Cu' in
    # layers": explicit-layer THT pads were missed (their barrels are legal
    # transitions too) and a net-tied NPTH has no copper barrel at all (#328)
    # -- a "transition" there would be an open.
    net_vias: List[Tuple[float, float]] = [(v.x, v.y) for v in pcb_data.vias if v.net_id == net_id]
    # Real drill diameter per reusable barrel, for the drill-aware emission
    # filter below: a THT pad's drill is typically 2-3x via_drill, so the old
    # `via_drill + h2h` shortcut under-checked against barrels by the drill-
    # radius difference (#274 fixed the MAP's version; U12.10 escaped through
    # this filter).
    net_via_drills: Dict[Tuple[float, float], float] = {
        (round(v.x, POSITION_DECIMALS), round(v.y, POSITION_DECIMALS)): v.drill
        for v in pcb_data.vias if v.net_id == net_id}
    if net_id in pcb_data.pads_by_net:
        for pad in pcb_data.pads_by_net[net_id]:
            if pad_is_plated_through(pad):
                net_vias.append((pad.global_x, pad.global_y))
                net_via_drills[(round(pad.global_x, POSITION_DECIMALS),
                                round(pad.global_y, POSITION_DECIMALS))] = pad.drill

    segments: List[Dict] = []
    vias: List[Dict] = []
    routes_added = 0
    routes_failed = 0
    routes_coincident = 0   # pairs that turned out to be the same copper
    previous_routes: List[List[Tuple[float, float]]] = []

    # Create a single reusable router for all MST edges
    if narrow_track_width is None:
        narrow_track_width = config.track_width
    narrow_obstacles = None       # lazily-built map stamped at narrow_track_width
    routes_added_replay = []      # connections added this loop, replayed onto it
    if widen_map_width is not None and widen_map_width >= min_track_width - 1e-9:
        widen_map_width = None
    widen_obstacles = None

    def _widen_map():
        nonlocal widen_obstacles
        if widen_map_width is None:
            return None
        if widen_obstacles is None:
            widen_obstacles, _ = build_base_obstacles(
                exclude_net_ids={net_id},
                routing_layers=routing_layers,
                pcb_data=pcb_data,
                config=config,
                track_width=widen_map_width,
                track_via_clearance=track_via_clearance,
                hole_to_hole_clearance=hole_to_hole_clearance)
            for (_rp, _vp, _tw) in routes_added_replay:
                add_route_to_obstacles(
                    widen_obstacles, _rp, _vp, layer_map, _tw,
                    config.clearance, track_via_clearance, config,
                    hole_to_hole_clearance)
        return widen_obstacles
    plane_router = GridRouter(
        via_cost=config.via_cost_units(),
        h_weight=config.heuristic_weight,
        turn_cost=config.turn_cost,
        via_proximity_cost=0,
        # One cost per layer_map index, by NAME (#1185).
        layer_costs=config.layer_costs_for(routing_layers),
        proximity_heuristic_cost=config.get_proximity_heuristic_cost()
    )

    _fill_copper: Dict[str, _FillPointCopper] = {}
    while len(comp_roots) > 1 and fail_budget > 0:
        if cancel_check and cancel_check():
            print("    (cancelled)")
            break
        _pick = _closest_component_pair()
        if _pick is None:
            break   # every remaining component pair already failed to route
        (dist, point_i, point_j), (root_i, root_j) = _pick
        edge_idx = routes_added + routes_failed + routes_coincident
        # The merged component point sets play the per-region anchor role:
        # member anchors + fill subsamples + earlier straps' vertices.
        anchors_i = comp_pts[root_i]
        anchors_j = comp_pts[root_j]

        # Seed the A* only from the anchors nearest each region's connection
        # point (fix: giant regions otherwise feed thousands of seeds per attempt).
        seed_i = _nearest_anchors(anchors_i, point_i)
        seed_j = _nearest_anchors(anchors_j, point_j)
        # Pseudo-anchors on the fill nearest the closest approach: a new via
        # anywhere on a region's fill IS the region (castor +3.3VA -- the
        # human's bridge started at a bare fill spot 20mm from the anchor).
        _plane_layer_name = [l for l, i in layer_map.items()
                             if i == plane_layer_idx][0]
        # #611 audit gap 5: only THIS layer's outlines. The obstacle tests
        # inside _real_fill_point are already plane_layer-scoped; an
        # unfiltered outline list accepted pseudo-anchors that sit only in
        # ANOTHER layer's zone (split power planes with different outlines
        # per layer), validated against the wrong layer's obstacles.
        _zone_polys = [z.polygon for z in (getattr(pcb_data, 'zones', []) or [])
                       if z.net_id == net_id and z.layer == _plane_layer_name
                       and getattr(z, 'polygon', None)]
        _margin = zone_clearance + min_track_width / 2

        # the board's copper stands still through this loop: one set of
        # arrays per plane layer serves every join
        _fcopper = _fill_copper.get(_plane_layer_name)
        if _fcopper is None:
            _fcopper = _fill_copper[_plane_layer_name] = _FillPointCopper(
                pcb_data, net_id, _plane_layer_name)

        def _valid_fill(pt):
            return _real_fill_point(pt, net_id, pcb_data, _zone_polys,
                                    _plane_layer_name, _margin,
                                    npth_track_half=min_track_width / 2,
                                    copper=_fcopper)

        def _valid_fill_relaxed(pt):
            # Relaxes the fill margin only -- the NPTH fab floor inside
            # _real_fill_point stays enforced at full track width (#390).
            return _real_fill_point(pt, net_id, pcb_data, _zone_polys,
                                    _plane_layer_name, zone_clearance,
                                    npth_track_half=min_track_width / 2,
                                    copper=_fcopper)

        def _cells_for(root, near_pt):
            # Nearest fill cells across ALL member regions of the component.
            pts = []
            for _ridx in comp_members[root]:
                cells = region_cells[_ridx] \
                    if _ridx < len(region_cells) else ()
                got = _nearest_cell_points(cells, cell_coord, near_pt,
                                           validity=_valid_fill,
                                           interior_cache=interior_cache)
                if not got:
                    # The track-width-padded margin starves thin pockets of
                    # seeds entirely ('seed 16x0' -> guaranteed FAILED edge);
                    # fall back to the bare zone clearance -- the A* still
                    # routes against the real obstacle map either way.
                    got = _nearest_cell_points(cells, cell_coord, near_pt,
                                               validity=_valid_fill_relaxed,
                                               interior_cache=interior_cache)
                pts.extend(p for p in got if p not in pts)
            return pts

        cells_i = _cells_for(root_i, point_i)
        cells_j = _cells_for(root_j, point_j)
        seed_i = _cap_near(seed_i + [p for p in cells_i if p not in seed_i],
                           point_i, 48)
        seed_j = _cap_near(seed_j + [p for p in cells_j if p not in seed_j],
                           point_j, 48)
        full_i = _cap_cover(anchors_i + [p for p in cells_i
                                         if p not in anchors_i], point_i, 512)
        full_j = _cap_cover(anchors_j + [p for p in cells_j
                                         if p not in anchors_j], point_j, 512)
        reduced = (len(seed_i) < len(full_i)) or (len(seed_j) < len(full_j))

        # Material predicates for THIS pair's open-space fallback seeds: the
        # fallback point must be copper the endpoint verification will credit
        # to that component, or the strap it produces connects nothing.
        _open_ok_i = (lambda _x, _y, _r=root_i:
                      _on_material(_r, (_x, _y), strict=True))
        _open_ok_j = (lambda _x, _y, _r=root_j:
                      _on_material(_r, (_x, _y), strict=True))

        # Progress indicator
        seed_note = f" (seed {len(seed_i)}x{len(seed_j)})" if reduced else ""
        print(f"    [{edge_idx+1}/{planned}] Component {root_i} ({len(comp_members[root_i])} region(s), {len(anchors_i)} pts) <-> Component {root_j} ({len(comp_members[root_j])} region(s), {len(anchors_j)} pts){seed_note}...", end=" ", flush=True)
        if progress_callback:
            progress_callback(min(edge_idx + 1, planned), planned,
                              f"{net_name}: connecting plane regions")

        def _connect(a_i, a_j):
            return _try_route_between_regions(
                a_i, a_j,
                base_obstacles=base_obstacles,
                plane_layer_idx=plane_layer_idx,
                routing_layers=routing_layers,
                config=config,
                bounds=zone_bounds,
                net_vias=net_vias,
                max_track_width=max_track_width,
                min_track_width=min_track_width,
                widen_obstacles=_widen_map(),
                widen_map_width=widen_map_width,
                max_iterations=max_iterations,
                coord=coord,
                verbose=verbose,
                router=plane_router,
                pcb_data=pcb_data,
                net_id=net_id,
                open_ok_i=_open_ok_i,
                open_ok_j=_open_ok_j,
            )

        # Try routing with multiple track widths using helper function
        result, track_width, open_space_via, _exhausted = _connect(seed_i, seed_j)

        # Fallback: if the reduced-anchor route failed, retry with the full
        # region anchor sets (the original, slower behavior) so we never miss a
        # connection that the full set would have found.
        if result is None and reduced:
            print(f"{YELLOW}retry-full{RESET} ", end="", flush=True)
            result, track_width, open_space_via, _ex2 = _connect(full_i, full_j)
            _exhausted = _exhausted or _ex2

        # Budget escalation (#217 castor +3.3VA): every failing attempt above
        # exhausted the default 200k cap without exhausting the SPACE -- at
        # 1M the same edges route. Boost once before giving up; a join is a
        # rare last-resort event, so the extra budget costs nothing on
        # healthy boards.
        # Escalate ONLY when some attempt actually ran out of budget: a
        # fast fail means walls, and 5x the budget just burns ~12M
        # iterations per genuinely-impossible edge (review finding).
        if result is None and max_iterations < 1_000_000 and _exhausted:
            print(f"{YELLOW}budget-x5{RESET} ", end="", flush=True)
            result, track_width, open_space_via, _ = _try_route_between_regions(
                full_i, full_j,
                base_obstacles=base_obstacles,
                plane_layer_idx=plane_layer_idx,
                routing_layers=routing_layers,
                config=config,
                bounds=zone_bounds,
                net_vias=net_vias,
                max_track_width=max_track_width,
                min_track_width=min_track_width,
                widen_obstacles=_widen_map(),
                widen_map_width=widen_map_width,
                max_iterations=min(max_iterations * 5, 1_000_000),
                coord=coord,
                verbose=verbose,
                router=plane_router,
                pcb_data=pcb_data,
                net_id=net_id,
                open_ok_i=_open_ok_i,
                open_ok_j=_open_ok_j,
            )

        # Last resort (#217 castor +3.3VA): the corridor between two regions
        # can be narrower than REPAIR_MIN_TRACK_WIDTH while still fitting the
        # run's own signal --track-width (Andy hand-bridged the failing edge
        # at exactly 0.127). The base map's keep-outs are stamped at
        # min_track_width, so a narrower attempt needs a map stamped at the
        # narrow width -- built lazily once per net and kept in sync with the
        # connections already added this loop. A narrow bridge beats a split
        # plane.
        if result is None and narrow_track_width < min_track_width - 1e-9:
            if narrow_obstacles is None:
                print(f"{YELLOW}narrow-map{RESET} ", end="", flush=True)
                narrow_obstacles, _ = build_base_obstacles(
                    exclude_net_ids={net_id},
                    routing_layers=routing_layers,
                    pcb_data=pcb_data,
                    config=config,
                    track_width=narrow_track_width,
                    track_via_clearance=track_via_clearance,
                    hole_to_hole_clearance=hole_to_hole_clearance)
                for (_rp, _vp, _tw) in routes_added_replay:
                    add_route_to_obstacles(
                        narrow_obstacles, _rp, _vp, layer_map, _tw,
                        config.clearance, track_via_clearance, config,
                        hole_to_hole_clearance)
            print(f"{YELLOW}narrow-width {narrow_track_width:.3f}{RESET} ",
                  end="", flush=True)
            result, track_width, open_space_via, _ = _try_route_between_regions(
                full_i, full_j,
                base_obstacles=narrow_obstacles,
                plane_layer_idx=plane_layer_idx,
                routing_layers=routing_layers,
                config=config,
                bounds=zone_bounds,
                net_vias=net_vias,
                max_track_width=narrow_track_width,
                min_track_width=narrow_track_width,
                max_iterations=min(max_iterations * 5, 1_000_000),
                coord=coord,
                verbose=verbose,
                router=plane_router,
                pcb_data=pcb_data,
                net_id=net_id,
                open_ok_i=_open_ok_i,
                open_ok_j=_open_ok_j,
            )

        if result is None:
            print(f"{RED}FAILED{RESET}")
            routes_failed += 1
            # Gate this pair behind the distance-shrink retry policy and try
            # the next-closest pair -- the two blobs may still connect
            # through different partners (the old frozen MST lost the tree
            # edge outright).
            _key = frozenset((root_i, root_j))
            _prev = failed_at.get(_key)
            failed_at[_key] = (dist if _prev is None else min(dist, _prev[0]),
                              1 if _prev is None else _prev[1] + 1)
            comp_strikes[root_i] = comp_strikes.get(root_i, 0) + 1
            comp_strikes[root_j] = comp_strikes.get(root_j, 0) + 1
            fail_budget -= 1
            if verbose:
                print(f"      Tried {len(seed_i)}x{len(seed_j)} seed + full + open-space combinations, no path found")
            continue

        route_points, via_positions = result
        # Collapse same-layer collinear grid steps into long segments (the
        # oracle's emission got this; joins shipped raw 0.05mm stubs). Via
        # positions stay as vertices.
        from kicad_oracle import _merge_collinear
        route_points = _merge_collinear(
            route_points,
            keep={(round(vx, 3), round(vy, 3)) for vx, vy in via_positions})

        # COINCIDENT PAIR: the A* reached a target cell from a source cell in
        # ZERO steps, so one grid cell on one layer is claimed by BOTH
        # components' seed sets -- typically because the model split ONE piece
        # of copper (overlapping same-net zones on a layer are labelled per
        # zone, so a patch pour inside a board-wide pour becomes a second
        # component over the same fill). Merge and emit NOTHING: a zero-length
        # strap is not copper, and the old path reported it as UNVERIFIED
        # "ends=None/None", which burned the pair's whole try allowance and
        # left the phantom region in the tally forever (neo6502 GND).
        #
        # A shared seed CELL is not by itself proof of shared copper: seed
        # lists also carry earlier straps' vertices (layer-stripped) and a
        # gated open-space point, and two seeds within one grid step quantize
        # together. So demand the meeting point be STRICT material for BOTH
        # components before fusing them -- otherwise fall through to the
        # endpoint verification, which refuses and re-queues the pair. Merging
        # on the weaker evidence would be exactly the silent false "joined"
        # that #479's verification exists to stop.
        if len(route_points) < 2:
            _mp = route_points[0] if route_points else None
            if _mp is not None and _on_material(root_i, _mp, strict=True) \
                    and _on_material(root_j, _mp, strict=True):
                print(f"{GREEN}COINCIDENT{RESET} (same copper at "
                      f"({_mp[0]:.2f},{_mp[1]:.2f}) -- merged, no join needed)")
                routes_coincident += 1
                _merge_components(root_i, root_j, route_points)
                continue

        # ENDPOINT VERIFICATION (#479 duodyne): join success was previously
        # self-reported by the A* against its obstacle map -- the open-space
        # fallback in particular drops a via at "the most open point near the
        # centroid", which is open, not necessarily ON the region's fill, so
        # 5 of duodyne's 23 joins shipped dangling vias/stubs while Prim
        # recorded the pair as merged (7 pad islands reached the gate
        # floating behind an all-OK report). Require each strap end to land
        # on its component's MATERIAL (see _on_material above the loop). An
        # unverified join is a FAILED join: no copper is emitted and the pair
        # re-enters the retry policy.
        _verified = False
        if len(route_points) >= 2:
            _e0, _e1 = route_points[0], route_points[-1]
            _verified = ((_on_material(root_i, _e0)
                          and _on_material(root_j, _e1))
                         or (_on_material(root_i, _e1)
                             and _on_material(root_j, _e0)))
        if not _verified and os.environ.get('KRT_JOIN_VERIFY_DEBUG'):
            def _dbg(_root, _pt):
                if _pt is None:
                    return 'pt=None'
                _keys = comp_islands.get(_root)
                _hits = []
                for _lay, _ms in _join_models.items():
                    for _m in _ms:
                        _c = _m.query_component(_pt[0], _pt[1],
                                                size=min_track_width)
                        if _c is not None and _c > 0:
                            _hits.append((_lay, id(_m), _c,
                                          (id(_m), _c) in (_keys or ())))
                _gx, _gy = cell_coord.to_grid(_pt[0], _pt[1])
                _cs = comp_cells.get(_root, ())
                _cellhit = any((_gx + _dx, _gy + _dy) in _cs
                               for _dx in (-1, 0, 1) for _dy in (-1, 0, 1))
                _arr = _comp_arr(_root)
                _dmin = None
                if _arr.size:
                    _dmin = float(np.sqrt(((_arr[:, 0] - _pt[0]) ** 2
                                           + (_arr[:, 1] - _pt[1]) ** 2).min()))
                return (f'root={_root} nkeys={len(_keys or ())} '
                        f'ncells={len(_cs)} npts={_arr.shape[0]} '
                        f'cellhit={_cellhit} dmin={_dmin} '
                        f'modelhits={_hits[:6]}')
            _d0, _d1 = (route_points[0], route_points[-1]) \
                if len(route_points) >= 2 else (None, None)
            print(f"\n      VERIFY-DEBUG pair=({root_i},{root_j}) dist={dist:.3f}"
                  f" pi={point_i} pj={point_j} npts={len(route_points)}")
            print(f"        e0 {_d0} vs i: {_dbg(root_i, _d0)}")
            print(f"        e0 {_d0} vs j: {_dbg(root_j, _d0)}")
            print(f"        e1 {_d1} vs i: {_dbg(root_i, _d1)}")
            print(f"        e1 {_d1} vs j: {_dbg(root_j, _d1)}")
            if len(route_points) < 6:
                print(f"        route={route_points}")
        if not _verified:
            _e0, _e1 = (route_points[0], route_points[-1]) \
                if len(route_points) >= 2 else (None, None)
            def _efmt(_e):
                return (f"({_e[0]:.2f},{_e[1]:.2f},{_e[2]})"
                        if _e is not None else "None")
            print(f"{RED}UNVERIFIED{RESET} (strap end misses region material"
                  f" -- treated as failed; ends={_efmt(_e0)}/{_efmt(_e1)})")
            routes_failed += 1
            # Terminal for this pair: the A* DID find a path -- its seeds
            # just aren't on real material (relaxed-validity or open-space
            # seeds), and a retry with a bigger budget re-finds the same
            # path. Burn the pair's full try allowance so the shrink-retry
            # gate never revives it; transitive merges can still connect
            # the two blobs through other partners.
            _key = frozenset((root_i, root_j))
            _prev = failed_at.get(_key)
            failed_at[_key] = (dist if _prev is None else min(dist, _prev[0]),
                              _MAX_PAIR_TRIES)
            comp_strikes[root_i] = comp_strikes.get(root_i, 0) + 1
            comp_strikes[root_j] = comp_strikes.get(root_j, 0) + 1
            fail_budget -= 1
            continue

        # Calculate actual route length
        route_length = 0.0
        for k in range(len(route_points) - 1):
            p1, p2 = route_points[k], route_points[k + 1]
            route_length += math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)

        # Count layers used
        layers_used = set(p[2] for p in route_points)
        layer_info = f", {len(layers_used)} layer(s)" if len(layers_used) > 1 else ""
        total_vias = len(via_positions) + (1 if open_space_via else 0)
        via_info = f", {total_vias} via(s)" if total_vias > 0 else ""
        open_info = " (via open-space)" if open_space_via else ""

        print(f"{GREEN}OK{RESET} width={track_width:.2f}mm, length={route_length:.1f}mm, {len(route_points)-1} seg(s){layer_info}{via_info}{open_info}")

        # Incrementally add this route to base obstacles for subsequent routes
        add_route_to_obstacles(
            base_obstacles, route_points, via_positions, layer_map,
            track_width, config.clearance, track_via_clearance, config,
            hole_to_hole_clearance
        )
        routes_added_replay.append((route_points, via_positions, track_width))
        for _m in (narrow_obstacles, widen_obstacles):
            if _m is not None:
                add_route_to_obstacles(
                    _m, route_points, via_positions, layer_map,
                    track_width, config.clearance, track_via_clearance, config,
                    hole_to_hole_clearance
                )

        # Keep track of route for debug output
        previous_routes.append([(p[0], p[1]) for p in route_points])

        # Generate segments from route points (with layer info)
        for k in range(len(route_points) - 1):
            p1, p2 = route_points[k], route_points[k + 1]
            # Only create segment if on same layer
            if p1[2] == p2[2]:
                segments.append({
                    'start': (p1[0], p1[1]),
                    'end': (p2[0], p2[1]),
                    'width': track_width,
                    'layer': p1[2],
                    'net_id': net_id
                })

        # Generate vias and add to net_vias for reuse by subsequent routes
        # Check against existing net_vias for both duplicates AND hole-to-hole clearance
        # Required minimum distance between via centers = via_drill + hole_to_hole_clearance
        min_via_distance = config.via_drill + hole_to_hole_clearance

        def _min_dist_to(ex, ey):
            # Drill-aware: a barrel entry's REAL drill (pad drills run 2-3x
            # via_drill) sets the h2h distance to it, not the via-via shortcut.
            other = net_via_drills.get(
                (round(ex, POSITION_DECIMALS), round(ey, POSITION_DECIMALS)),
                config.via_drill)
            return (config.via_drill + other) / 2 + hole_to_hole_clearance

        # #508 finding 14: a via suppressed below is a layer TRANSITION the
        # route depends on -- both layers' strap segments still ship, so
        # without its transition the strap is severed at that point (the
        # #479 verification checks only strap ENDS on region material, never
        # interior continuity). The nearby surviving via/barrel spans the
        # copper layers, but sits up to drill+h2h away: bridge the orphaned
        # transition point to the survivor on BOTH transition layers so the
        # electrical path survives the suppression.
        def _transition_layers(vx, vy):
            for _k in range(len(route_points) - 1):
                _p1, _p2 = route_points[_k], route_points[_k + 1]
                if (_p1[2] != _p2[2]
                        and abs(_p1[0] - vx) < 1e-6
                        and abs(_p1[1] - vy) < 1e-6):
                    return (_p1[2], _p2[2])
            return None

        def _bridge_to_survivor(vx, vy, sx, sy):
            if math.hypot(sx - vx, sy - vy) < 0.05:
                return  # touching: the barrel already carries the joint
            _tl = _transition_layers(vx, vy)
            if not _tl:
                return
            # This bridge is NOT a route_points leg, so wide_route_clear --
            # which only ever sees same-layer legs of the routed path -- never
            # saw it, and it is drawn on the TRANSITION layers, which are not
            # the layers the strap was routed and gated on. Measured on
            # zynq_ad9364: the strap ran on In1.Cu/In2.Cu (gated clear there),
            # while this bridge put a 0.8mm-wide, 0.057mm-long disc on F.Cu
            # straight through TX_D1_N -- a protected diff-pair member whose
            # copper is in the step's own input. Nine violations, and not
            # grazes: the copper OVERLAPS by up to 160um, a hard short.
            #
            # Two things are wrong and both are fixed here. The WIDTH: this
            # joint ties two barrels a fraction of a via apart, so the strap's
            # full width buys nothing electrically (the barrels dominate) and
            # only widens the keep-out -- cap it at the via diameter. And the
            # CHECK: run the same predicate the widening path uses, per layer,
            # narrowing to min_track_width before giving up.
            #
            # If no width is clear the bridge is SKIPPED on that layer rather
            # than drawn illegally. That can leave the strap's transition
            # unbridged (#508 finding 14) and the plane region split, which the
            # run reports -- strictly better than shipping copper shorted to a
            # signal net, which nothing downstream would have caught.
            # Floored at `min_track_width` (or at the strap's own width, when
            # the #217 last resort drew it narrower): the cap is about not
            # drawing a disc where a joint belongs, not about going under the
            # caller's declared minimum. Without the floor an advanced-tier via
            # (--via-size below min_track_width) would silently emit a bridge
            # thinner than the run asked for -- a narrowing with no disclosure,
            # which is not how this repo reports them (design_rules.narrowed).
            for _l in set(_tl):
                _w_ok = via_bridge_width(
                    [(vx, vy, _l), (sx, sy, _l)], track_width,
                    config.via_size, min_track_width, pcb_data, net_id, config)
                if _w_ok is None:
                    print(f"    via-suppression bridge on {_l} at "
                          f"({vx:.3f}, {vy:.3f}) SKIPPED: no width clears "
                          f"foreign copper (strap stays split here)")
                    continue
                segments.append({
                    'start': (vx, vy), 'end': (sx, sy),
                    'width': _w_ok, 'layer': _l, 'net_id': net_id})

        # First filter via_positions to remove vias too close to each other within this route
        filtered_via_positions = []
        for vx, vy in via_positions:
            _near = next(
                ((fx, fy) for fx, fy in filtered_via_positions
                 if math.sqrt((fx - vx)**2 + (fy - vy)**2) < min_via_distance),
                None)
            if _near is None:
                filtered_via_positions.append((vx, vy))
            else:
                _bridge_to_survivor(vx, vy, _near[0], _near[1])

        for vx, vy in filtered_via_positions:
            _near = next(
                ((ex, ey) for ex, ey in net_vias
                 if math.sqrt((ex - vx)**2 + (ey - vy)**2) < _min_dist_to(ex, ey)),
                None)
            if _near is None:
                vias.append({
                    'x': vx,
                    'y': vy,
                    'size': config.via_size,
                    'drill': config.via_drill,
                    'net_id': net_id
                })
                net_vias.append((vx, vy))  # Available for reuse
            else:
                _bridge_to_survivor(vx, vy, _near[0], _near[1])

        # Add open-space via if one was used and not too close to existing vias
        if open_space_via:
            _near = next(
                ((ex, ey) for ex, ey in net_vias
                 if math.sqrt((ex - open_space_via[0])**2
                              + (ey - open_space_via[1])**2)
                 < _min_dist_to(ex, ey)),
                None)
            if _near is None:
                vias.append({
                    'x': open_space_via[0],
                    'y': open_space_via[1],
                    'size': config.via_size,
                    'drill': config.via_drill,
                    'net_id': net_id
                })
                net_vias.append(open_space_via)
            else:
                # #508 finding 14: same orphaned-transition bridge as above.
                _bridge_to_survivor(open_space_via[0], open_space_via[1],
                                    _near[0], _near[1])

        routes_added += 1
        _merge_components(root_i, root_j, route_points)

    # Summary for this net
    _coin_note = (f", {routes_coincident} coincident pair(s) merged without copper"
                  if routes_coincident else "")
    if routes_failed > 0:
        print(f"  {YELLOW}Result: {routes_added}/{planned} join(s) succeeded, {routes_failed} attempt(s) failed{_coin_note}{RESET}")
    elif routes_added > 0 or routes_coincident:
        print(f"  {GREEN}Result: All {routes_added} route(s) succeeded{_coin_note}{RESET}")

    return segments, vias, routes_added, previous_routes, connectivity_paths


def via_bridge_width(leg, track_width, via_size, min_track_width,
                     pcb_data, net_id, config):
    """Width for a via-suppression bridge on one layer, or None to skip it.

    When two vias on a region-join strap land closer than
    `via_drill + hole_to_hole`, one is suppressed and a bridge joins the
    orphaned transition to the survivor -- on BOTH transition layers (#508
    finding 14), so the strap is not severed there.

    Two things this decides, both of which the bridge used to get wrong:

    WIDTH. It was drawn at the strap's full `track_width`. The joint ties two
    barrels a fraction of a via apart, so the strap width buys nothing
    electrically (the barrels dominate) and only widens the keep-out. Measured
    on zynq_ad9364: a 0.057mm bridge at 0.8mm put a disc on F.Cu straight
    through TX_D1_N -- a protected diff-pair member whose copper is in the
    step's own INPUT -- overlapping by up to 160um. Nine segment-segment
    violations, and shorts rather than grazes. Capped at the via diameter, and
    FLOORED at `min_track_width` so an advanced-tier via cannot silently emit a
    bridge thinner than the run asked for -- or at the strap's own width when
    that is narrower. The #217 last resort draws a strap at the run's
    --track-width when its corridor refuses `min_track_width`; holding that
    strap's bridge to `min_track_width` asked the same corridor for the width
    it had just refused, so the bridge was skipped and the plane left split
    (#1112). The run's own track width is not thinner than the run asked for.

    CLEARANCE. The bridge is not a `route_points` leg, so `wide_route_clear` --
    which only ever sees same-layer legs of the routed path -- never saw it,
    and it lands on the TRANSITION layers, which are not the layers the strap
    was routed and gated on. It now runs the same predicate, per layer,
    narrowing to `min_track_width` before giving up.

    Returns None when no width clears. The caller skips that layer rather than
    drawing illegal copper: the strap's transition may then be unbridged and
    the region stays split, which the run reports -- strictly better than
    copper shorted to a signal net, which nothing downstream catches.
    """
    floor = (min(min_track_width, track_width) if track_width > 0
             else min_track_width)
    cap = max(floor, min(track_width, via_size))
    for w in (cap, floor):
        if w <= 0:
            continue
        if pcb_data is None or net_id is None or wide_route_clear(
                leg, w, pcb_data, net_id, config):
            return w
    return None


def wide_route_clear(route_points, width, pcb_data, net_id, config,
                     board_edge_clearance=None):
    """True iff every same-layer leg of `route_points`, emitted at `width`,
    keeps the required clearance from foreign copper, the board edge, and
    NPTH drills.

    Why: source/target seed cells are exemption-cleared (clone_fresh), so
    a strap anchored on a seed can stand in a keep-out the obstacle map
    holds every other cell of the route out of. The width UPGRADE re-routes
    the narrow strap wider with an obstacle margin, and its copper on a seed
    bulges further (orangecrab: 0.8mm oracle straps overlapping RAM vias by
    0.29mm; crkbd: 22 repair straps 0.05mm inside the board edge band); the
    upgrade is OPTIONAL copper -- callers reject it on any conflict and keep
    the narrow route. The MINIMUM-width strap's legs into its seeds are
    measured the same way (_try_route_between_regions' _try_route_clear):
    they are no more validated by the map than the wide one's, and a strap
    refused there is routed again from the region's other anchors.
    Checks (same geometry as check_drc): foreign vias (all layers), foreign
    same-layer segments, pads (exact rotated-rect distance + local
    override), Edge.Cuts rings incl. cutouts, NPTH drill floors, and (#1782)
    the keep-outs `check_drc.copper_keepout_gate` judges: a board rule area
    forbidding tracks and a net-filtered keep-out binding `net_id`. Every
    leg is measured, the ones anchored on a seed cell included."""
    import math
    from check_drc import (board_edge_geometry, segment_to_pad_copper_distance,
                           _segment_to_rings_distance, copper_keepout_gate)
    from kicad_parser import pad_drill_circles
    half = width / 2.0
    EPS = 1e-4

    def _seg_pt(x1, y1, x2, y2, px, py):
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x1) * dx
                                                   + (py - y1) * dy) / L2))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    # The shared distance, which is 0 for segments that CROSS: the four
    # endpoint distances alone read a leg crossing a foreign track mid-span
    # as clear (#2004).
    from geometry_utils import segment_to_segment_distance as _seg_seg

    legs = []
    for k in range(len(route_points) - 1):
        x1, y1, l1 = route_points[k]
        x2, y2, l2 = route_points[k + 1]
        if l1 != l2 or (abs(x1 - x2) < 1e-9 and abs(y1 - y2) < 1e-9):
            continue
        legs.append((x1, y1, x2, y2, l1))
    if not legs:
        return True

    # #1782: the keep-outs. The map stamps them, but a seed cell is exempt
    # from the stamp and a widened leg's corner can cut past a stamped cell
    # on a diagonal; the copper as it would be written is what KiCad grades.
    _ko_refuses = copper_keepout_gate(pcb_data)
    if _ko_refuses is not None:
        from kicad_parser import Segment
        if _ko_refuses(segments=[
                Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2,
                        width=width, layer=l1, net_id=net_id)
                for (x1, y1, x2, y2, l1) in legs]):
            return False

    # rect_ring: a plain rectangle has no outline ring, and without one this
    # gate measured no edge at all (an oracle strap widened into the edge band)
    rings, _outer, _cuts = board_edge_geometry(pcb_data.board_info, rect_ring=True)
    edge_clr = board_edge_clearance
    if edge_clr is None:
        edge_clr = getattr(config, 'board_edge_clearance', 0.0) or 0.0

    # #546: conservative numpy bbox PREFILTERS over the board's vias/segments/
    # pads, so each leg's exact scalar checks below run over a handful of
    # nearby items instead of every item on the board (the old loops made
    # this the second-hottest Python frame of the crkbd repair profile).
    # The filters use an upper bound of every per-item `req` (max net-class
    # clearance + max item half-size), so they pass a SUPERSET of what the
    # exact per-item bbox tests accept -- the scalar bodies are unchanged and
    # every survivor still runs the original bbox + distance math, keeping
    # the predicate's decisions bit-identical.
    _vias_l = [v for v in pcb_data.vias if v.net_id != net_id]
    _segs_l = [s for s in pcb_data.segments if s.net_id != net_id]
    _pads_l = [p for pnid, pads in pcb_data.pads_by_net.items()
               if pnid != net_id for p in pads]
    _vx = np.array([v.x for v in _vias_l])
    _vy = np.array([v.y for v in _vias_l])
    _vhalf = np.array([v.size / 2.0 for v in _vias_l])
    _sxlo = np.array([min(s.start_x, s.end_x) for s in _segs_l])
    _sxhi = np.array([max(s.start_x, s.end_x) for s in _segs_l])
    _sylo = np.array([min(s.start_y, s.end_y) for s in _segs_l])
    _syhi = np.array([max(s.start_y, s.end_y) for s in _segs_l])
    _shalf = np.array([s.width / 2.0 for s in _segs_l])
    _slay = np.array([hash(s.layer) for s in _segs_l], dtype=np.int64)
    _px = np.array([p.global_x for p in _pads_l])
    _py = np.array([p.global_y for p in _pads_l])
    # Pad reach bound: copper extent, plus the FULL drill dimension -- an NPTH
    # slot's circles can extend past the copper (and their req adds hdia/2),
    # so the drill term keeps the gate a strict superset of every check the
    # body can fire. Overshoot only adds candidates.
    _pext = np.array([max(p.size_x, p.size_y) / 2.0 for p in _pads_l])
    _pdrill = np.array([p.drill if (p.drill and p.drill > 0) else 0.0
                        for p in _pads_l])
    _plocal = np.array([getattr(p, 'local_clearance', 0.0) or 0.0
                        for p in _pads_l])

    def _max_layer_clearance(layer):
        """Upper bound of layer_clearance(layer, obstacle_clearance(net))
        over every foreign net present (exact per-item values are <= this)."""
        nids = {v.net_id for v in _vias_l} | {s.net_id for s in _segs_l} \
            | {p.net_id for p in _pads_l if hasattr(p, 'net_id')} \
            | {pnid for pnid in pcb_data.pads_by_net if pnid != net_id}
        best = 0.0
        for nid in nids:
            best = max(best, config.layer_clearance(
                layer, config.obstacle_clearance(nid), nid))
        if config.scoped_clearance is not None:
            # #1931: and copper graphic as a Graphic
            for nid in {s.net_id for s in _segs_l if getattr(s, 'graphic', False)}:
                best = max(best, config.layer_clearance(
                    layer, config.obstacle_clearance(nid, graphic=True), nid, graphic=True))
            # #1491: a pad may be priced apart from its net's tracks
            _one = {}
            for p in _pads_l:
                _one.setdefault((p.net_id, p.pad_type), p)
            for _p in _one.values():
                best = max(best, config.layer_clearance(
                    layer, config.pad_obstacle_clearance(_p), pad=_p))
        return best

    _clr_max_by_layer = {}
    # the widest #735 track rule: the segment prefilter must reach it (#1135)
    _trk = getattr(config, 'track_clearances', None) or {}
    _trk_max = max(_trk.values()) if _trk else 0.0
    # #617: the board's own copper-to-hole floor, resolved once per call
    # (cached per board path inside the helper). Raise-only, so a board that
    # declares nothing keeps this predicate's decisions bit-identical.
    _hole_clr = resolve_hole_clearance(pcb_data, config)
    # #1279: the net's own protected sense branches are foreign copper off
    # their join pad. The map stamps them (build_base_obstacles), but a width
    # upgrade anchored on an exemption-cleared seed, or one widened past the
    # join pad's cut-out, can still bulge into them -- so measure them here
    # with the Phase-1 terminal gate's own measure (terminal_sense_dist).
    from sense_branch import protected_branches, terminal_sense_dist
    _sense_live = bool(protected_branches(pcb_data, net_id))

    for (x1, y1, x2, y2, layer) in legs:
        bb = (min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2))
        if _sense_live and terminal_sense_dist(
                pcb_data, net_id, x1, y1, x2, y2, layer, half) < half + \
                config.layer_clearance(layer, config.obstacle_clearance(net_id), net_id) - EPS:
            return False
        clr_max = _clr_max_by_layer.get(layer)
        if clr_max is None:
            clr_max = _max_layer_clearance(layer)
            _clr_max_by_layer[layer] = clr_max
        vreq = half + _vhalf + clr_max
        for vi in np.nonzero((bb[0] - vreq <= _vx) & (_vx <= bb[2] + vreq)
                             & (bb[1] - vreq <= _vy)
                             & (_vy <= bb[3] + vreq))[0]:
            v = _vias_l[vi]
            req = half + v.size / 2.0 + config.layer_clearance(  # #498
                layer, config.obstacle_clearance(v.net_id), v.net_id)
            if not (bb[0] - req <= v.x <= bb[2] + req
                    and bb[1] - req <= v.y <= bb[3] + req):
                continue
            if _seg_pt(x1, y1, x2, y2, v.x, v.y) < req - EPS:
                return False
        sreq = half + _shalf + max(clr_max, _trk_max)
        _lh = hash(layer)
        for si in np.nonzero((_slay == _lh)
                             & (bb[0] - sreq <= _sxhi)
                             & (_sxlo <= bb[2] + sreq)
                             & (bb[1] - sreq <= _syhi)
                             & (_sylo <= bb[3] + sreq))[0]:
            s = _segs_l[si]
            if s.layer != layer:
                continue
            # #498 layer rule, then the #735 track rule (#1135): the leg is a
            # track, and so is this foreign segment
            _gr = getattr(s, 'graphic', False)  # #1931: a Graphic to a scoped rule
            req = half + s.width / 2.0 + config.track_obstacle_clearance(
                s.net_id, config.layer_clearance(
                    layer, config.obstacle_clearance(s.net_id, graphic=_gr), s.net_id,
                    graphic=_gr), graphic=_gr)
            if not (bb[0] - req <= max(s.start_x, s.end_x)
                    and min(s.start_x, s.end_x) <= bb[2] + req
                    and bb[1] - req <= max(s.start_y, s.end_y)
                    and min(s.start_y, s.end_y) <= bb[3] + req):
                continue
            if _seg_seg(x1, y1, x2, y2, s.start_x, s.start_y,
                        s.end_x, s.end_y) < req - EPS:
                return False
        # Pads: the copper check bbox-gates below exactly as before; the NPTH
        # drill check had NO gate (every through pad paid per-drill distance
        # math per leg), so both share this superset gate. NPTH's req is
        # half + hdia/2 + npth_clr with the drill inside the pad body, so
        # pext + max(local, clr_max, config.clearance, NPTH floor) bounds it.
        _npth_bound = max(config.clearance, defaults.NPTH_TO_TRACK_CLEARANCE,
                          _hole_clr)
        preq = half + _pext + _pdrill + np.maximum(_plocal,
                                                   max(clr_max, _npth_bound))
        for pi in np.nonzero((bb[0] - preq <= _px) & (_px <= bb[2] + preq)
                             & (bb[1] - preq <= _py)
                             & (_py <= bb[3] + preq))[0]:
            p = _pads_l[pi]
            pnid = p.net_id
            if True:
                on_layer = ('*.Cu' in p.layers or layer in p.layers)
                is_th = bool(p.drill and p.drill > 0)
                if p.pad_type != 'np_thru_hole' and (on_layer or is_th):
                    clr = config.pad_override_clearance(
                        config.layer_clearance(  # #498: meet on the leg's layer
                            layer, config.pad_obstacle_clearance(p), pad=p),  # #1491
                        p)
                    pext = max(p.size_x, p.size_y) / 2.0
                    req = half + pext + clr
                    if (bb[0] - req <= p.global_x <= bb[2] + req
                            and bb[1] - req <= p.global_y <= bb[3] + req):
                        # The pad's copper as check_drc measures it: a
                        # round pad read as its bounding square refused
                        # copper clear of the circle (#2004).
                        d = segment_to_pad_copper_distance(x1, y1, x2, y2, p)
                        if d < half + clr - EPS:
                            return False
                if is_th:
                    npth_clr = max(config.clearance,
                                   defaults.NPTH_TO_TRACK_CLEARANCE,
                                   _hole_clr) \
                        if p.pad_type == 'np_thru_hole' else None
                    if npth_clr is not None:
                        for hx, hy, hdia in pad_drill_circles(p):
                            req = half + hdia / 2.0 + npth_clr
                            if _seg_pt(x1, y1, x2, y2, hx, hy) < req - EPS:
                                return False
        if rings and edge_clr > 0:
            if _segment_to_rings_distance(x1, y1, x2, y2, rings) \
                    < half + edge_clr - EPS:
                return False
    return True


@_area_composed_builder(layers_of=lambda a: list(a['routing_layers']), via_band=True)
def build_base_obstacles(
    exclude_net_ids: Set[int],
    routing_layers: List[str],
    pcb_data: PCBData,
    config: GridRouteConfig,
    track_width: float,
    track_via_clearance: float,
    hole_to_hole_clearance: float = 0.3,
    proximity_radius: float = 3.0,
    proximity_cost: float = 2.0,
    _into=None,
) -> Tuple[GridObstacleMap, Dict[str, int]]:
    """
    Build base obstacle map with all static obstacles, excluding specified nets.

    Args:
        exclude_net_ids: Set of net IDs to exclude from obstacles (the plane nets being routed)
        routing_layers: List of layer names available for routing
        pcb_data: PCB data
        config: Routing configuration
        track_width: Track width for clearance calculations
        track_via_clearance: Clearance from tracks to vias
        hole_to_hole_clearance: Minimum clearance between drill holes (mm)
        proximity_radius: Radius for proximity costs
        proximity_cost: Cost multiplier for proximity

    Returns:
        Tuple of (obstacle_map, layer_map)
    """
    coord = GridCoord(config.grid_step)
    # Half-cell discretization cushion (matches build_via_obstacle_map /
    # build_routing_obstacle_map): the keep-out cells are grid-snapped, but the
    # router's own connection/merge geometry can land OFF grid between cells, so
    # without this margin an off-grid connector segment grazes foreign copper
    # sub-cell (issue #173). Far smaller than the old flat 0.8mm over-block.
    cushion = config.grid_step / 2

    num_layers = len(routing_layers)
    layer_map = {layer: idx for idx, layer in enumerate(routing_layers)}

    # #1843: `_into` is the composition's filtered view of the real map
    obstacles = _into if _into is not None else GridObstacleMap(num_layers)

    # Block other nets' vias (issue #173 parity with route.py): a foreign via
    # blocks TRACK routing within foreign_via_radius + our_track_half + clearance
    # on every layer, and new-VIA placement within foreign_via_radius +
    # our_via_radius + clearance -- both scaling with the foreign via's ACTUAL
    # size. The old code used a single flat track_via_clearance constant (0.8mm)
    # for all vias, which over-blocked typical vias, ignored their real size, and
    # added no copper via-via placement clearance. our_track_half uses track_width
    # (== min connection width): the region router routes at the min width against
    # this base map and adds its own extra margin when it widens.
    # #434: price each foreign net at config.obstacle_clearance(net_id) --
    # max(run clearance, that net's netclass clearance) -- so repair copper
    # honors KiCad's pairwise max(classA, classB) like batch_route does
    # (cparti: repair joins landed 0.2mm from SMA-class copper whose class
    # demands 0.35). Group by (size, clearance) so batching stays intact;
    # all-Default boards collapse to the old single-clearance groups.
    foreign_centers_by_size: Dict[Tuple[float, float], List[Tuple[int, int]]] = {}
    for via in pcb_data.vias:
        if via.net_id in exclude_net_ids:
            continue
        # #498: one grouped value stamps ALL layers here, so take the stack max
        # -- conservative on relaxed layers (over-blocks a repair join near a
        # foreign via), never under the rule on tightened ones.
        _clr = config.stack_clearance(config.obstacle_clearance(via.net_id), via.net_id)
        foreign_centers_by_size.setdefault((via.size, _clr), []).append(
            coord.to_grid(via.x, via.y))
    for (vsize, _clr), centers in foreign_centers_by_size.items():
        track_keepout_mm = vsize / 2 + track_width / 2 + _clr + cushion
        track_offs = _precompute_circle_offsets((track_keepout_mm / coord.grid_step) ** 2)
        for layer_idx in range(num_layers):
            _batch_block_circles_cell(obstacles, centers, track_offs, layer_idx)
        via_keepout_mm = vsize / 2 + config.via_size / 2 + _clr + cushion
        via_offs = _precompute_circle_offsets((via_keepout_mm / coord.grid_step) ** 2)
        _batch_block_circles_via(obstacles, centers, via_offs)

    # Add proximity costs around other nets' vias (on all layers)
    proximity_radius_grid = coord.to_grid_dist(proximity_radius)
    proximity_cost_grid = config.cell_cost(proximity_cost)

    all_other_vias = []
    for via in pcb_data.vias:
        if via.net_id not in exclude_net_ids:
            gx, gy = coord.to_grid(via.x, via.y)
            all_other_vias.append((gx, gy))

    if all_other_vias:
        obstacles.add_stub_proximity_costs_batch(
            all_other_vias,
            proximity_radius_grid,
            proximity_cost_grid
        )

    # Block via placement near ALL vias (including same-net) for hole-to-hole
    # clearance, using each EXISTING via's actual drill: required centre distance
    # is existing_drill/2 + new_drill/2 + h2h, not the equal-drill shortcut
    # h2h + config.via_drill, which let a 0.15-drill repair via land 0.354mm from
    # a 0.3-drill stitching via (needs 0.425 -- issue #274).
    # Via reuse is handled separately by snapping routes to existing vias
    via_centers_by_radius: Dict[int, List[Tuple[int, int]]] = {}
    for via in pcb_data.vias:
        r = _base_via_hole_radius(via, coord, config, hole_to_hole_clearance)
        via_centers_by_radius.setdefault(r, []).append(coord.to_grid(via.x, via.y))
    for radius, centers in via_centers_by_radius.items():
        hole_circle_offsets = _precompute_circle_offsets(radius * radius)
        _batch_block_circles_via(obstacles, centers, hole_circle_offsets)

    # Block via placement near ALL through-hole pad holes (including same-net)
    # Via reuse at pads is handled separately by snapping routes to pad positions
    # Group pads by clearance radius for batch processing
    pad_centers_by_radius: Dict[int, List[Tuple[int, int]]] = {}
    for pad_net_id, pads in pcb_data.pads_by_net.items():
        for pad in pads:
            # Any drilled pad: PTH barrels AND NPTH mounting holes (which often
            # list only *.Mask) -- the drill goes through every layer (#268).
            # A milled SLOT drill is a capsule, not a round hole: sample it as
            # circles along its axis (pad_drill_circles) so the whole slot is
            # kept clear, not just a circle at its centre. Round drills yield one
            # circle == the old behaviour.
            if pad.drill > 0:
                for hx, hy, hdia in pad_drill_circles(pad):
                    gx, gy = coord.to_grid(hx, hy)
                    r_grid = max(1, coord.to_grid_dist_safe(
                        hole_to_hole_clearance + hdia / 2 + config.via_drill / 2))
                    pad_centers_by_radius.setdefault(r_grid, []).append((gx, gy))

    for radius, centers in pad_centers_by_radius.items():
        pad_circle_offsets = _precompute_circle_offsets(radius * radius)
        _batch_block_circles_via(obstacles, centers, pad_circle_offsets)

    # Block existing segments from other nets on each layer
    # Also block vias along segments (vias span all layers, so can't place via where segment exists)
    for seg in pcb_data.segments:
        if seg.net_id in exclude_net_ids:
            continue
        _stamp_base_segment(obstacles, seg, coord, layer_map, config, track_width, cushion)

    # The inside of a filled graphic of another net; its outline is among the segments
    for _layer, _runs in _foreign_filled_graphic_interiors(pcb_data, coord, exclude_net_ids):
        if _layer in layer_map:
            obstacles.add_blocked_cell_spans_batch(_interior_run_rows(_runs, layer_map[_layer]))
        if _layer.endswith('.Cu'):
            obstacles.add_blocked_via_spans_batch(_runs)

    # Block pads from non-plane nets on their respective layers
    # (plane net pads are excluded here - they're anchors; other plane nets' pads
    # will be blocked per-net in route_disconnected_regions)
    npth_holes = []  # (x, y, drill) of no-copper holes -> NPTH track keep-out
    for pad_net_id, pads in pcb_data.pads_by_net.items():
        if pad_net_id in exclude_net_ids:
            continue
        for pad in pads:
            # NPTH mounting holes have NO copper (even when the library lists
            # *.Cu): the pad-rect block below would only enforce the routing
            # clearance, but copper must stay the NPTH-to-track fab floor from
            # the DRILL (issue #268) -- handled by the drill keep-out after
            # this loop instead.
            if pad.drill > 0 and not _pad_has_copper(pad):
                npth_holes.append((pad.global_x, pad.global_y, pad.drill))
                continue
            # Determine which layers this pad is on
            pad_layers_on = []
            if '*.Cu' in pad.layers:
                pad_layers_on = list(range(num_layers))
            else:
                for pl in pad.layers:
                    if pl in layer_map:
                        pad_layers_on.append(layer_map[pl])

            # A pad with copper only OUTSIDE routing_layers (an F.Cu SMD pad
            # while repair joins route the inner plane layers) can't collide
            # with tracks, but a repair THROUGH via's outer annulus can still
            # land on it (audit H8) -- fall through to the via block below
            # whenever the pad has copper anywhere on the stack.
            if not pad_layers_on and not any(
                    pl.endswith('.Cu') for pl in pad.layers):
                continue

            # Block rectangular area around pad with clearance for track routing.
            # Honor a per-pad local clearance override (fiducial keep-clear etc.)
            # and the pad net's netclass clearance (#434 cross-class).
            # #498: one value stamps every layer the pad is on -> max over the
            # pad's per-layer resolution (conservative on relaxed layers).
            _pc = config.pad_obstacle_clearance(pad)              # #1491
            if getattr(config, 'layer_clearances', None):
                _pls = [l for l in (pad.layers or [])
                        if l.endswith('.Cu') and l != '*.Cu']
                _pc = (config.stack_clearance(_pc, pad=pad)
                       if ('*.Cu' in (pad.layers or []) or not _pls)
                       else max(config.layer_clearance(l, _pc, pad=pad) for l in _pls))
            pad_clr = config.pad_override_clearance(_pc, pad)
            pad_expansion_mm = track_width / 2 + pad_clr + cushion
            half_w, half_h = pad_rect_halfspan(pad, pad_expansion_mm)
            min_gx, _ = coord.to_grid(pad.global_x - half_w, 0)
            max_gx, _ = coord.to_grid(pad.global_x + half_w, 0)
            _, min_gy = coord.to_grid(0, pad.global_y - half_h)
            _, max_gy = coord.to_grid(0, pad.global_y + half_h)
            gx_range = np.arange(min_gx, max_gx + 1, dtype=np.int32)
            gy_range = np.arange(min_gy, max_gy + 1, dtype=np.int32)
            if gx_range.size > 0 and gy_range.size > 0:
                gx_grid, gy_grid = np.meshgrid(gx_range, gy_range)
                rect_cells = np.column_stack([gx_grid.ravel(), gy_grid.ravel()])
                rect_cells = filter_cells_in_pad_rect(rect_cells, coord.grid_step, pad, pad_expansion_mm)
                for layer_idx in pad_layers_on:
                    layer_col = np.full((rect_cells.shape[0], 1), layer_idx, dtype=np.int32)
                    obstacles.add_blocked_cells_batch(np.hstack([rect_cells, layer_col]))
            # Also block vias around pad - new via radius + clearance from pad edge
            # (issue #173 parity: was config.via_size/2 + the flat 0.8 constant).
            via_expansion_mm = config.via_size / 2 + pad_clr + cushion
            via_half_w, via_half_h = pad_rect_halfspan(pad, via_expansion_mm)
            via_min_gx, _ = coord.to_grid(pad.global_x - via_half_w, 0)
            via_max_gx, _ = coord.to_grid(pad.global_x + via_half_w, 0)
            _, via_min_gy = coord.to_grid(0, pad.global_y - via_half_h)
            _, via_max_gy = coord.to_grid(0, pad.global_y + via_half_h)
            via_gx_range = np.arange(via_min_gx, via_max_gx + 1, dtype=np.int32)
            via_gy_range = np.arange(via_min_gy, via_max_gy + 1, dtype=np.int32)
            if via_gx_range.size > 0 and via_gy_range.size > 0:
                via_gx_grid, via_gy_grid = np.meshgrid(via_gx_range, via_gy_range)
                via_rect_cells = np.column_stack([via_gx_grid.ravel(), via_gy_grid.ravel()])
                via_rect_cells = filter_cells_in_pad_rect(via_rect_cells, coord.grid_step, pad, via_expansion_mm)
                obstacles.add_blocked_vias_batch(via_rect_cells)

    # Track keep-out around NPTH (no-copper) drills on every layer at exactly
    # the NPTH-to-track fab floor (issues #268/#233). No cushion: the floor is
    # the hard fab requirement and cell centers at >= the radius stay free, so
    # this blocks the minimum area that avoids real copper-to-hole violations.
    if npth_holes:
        # #617: raised to the board's own min_hole_clearance when it declares
        # one above the fab floor (raise-only; inert on a silent board).
        npth_clr = max(config.clearance, defaults.NPTH_TO_TRACK_CLEARANCE,
                       resolve_hole_clearance(pcb_data, config))
        block_track_cells_near_drills(obstacles, npth_holes, track_width,
                                      npth_clr, config.grid_step,
                                      list(range(num_layers)))

    # Holes of pads carrying a clearance OVERRIDE (pad.local_clearance): KiCad's
    # hole_clearance rule is net-independent and honors the override, so even
    # the plane net's own repair copper must keep the override off the hole
    # unless it lands on the pad copper itself (#326 residual, ghoul: zero-ring
    # switch NPTHs at 0.3 were stamped only at the 0.20 NPTH floor above).
    block_track_cells_near_override_pad_holes(
        obstacles, pcb_data, track_width, config.clearance,
        config.grid_step, list(range(num_layers)))

    # The VIA arms around no-copper holes (#1038 copper-to-hole floor, #505 pad
    # override), the same helper the signal map calls. The h2h stamp above only
    # holds a via's DRILL off a hole, so without these an oracle link or region
    # join dropped a via's annulus inside an NPTH pad's override (neo6502 MH3,
    # 1.85 mm) or the board's declared floor. Net-independent like that stamp:
    # every NPTH hole of every net, plus #441's ring-uncovered plated holes
    # foreign to the nets this map routes -- the same population
    # add_drill_hole_obstacles hands it.
    block_via_cells_near_npth_floors(
        obstacles, pcb_data, via_floor_npth_holes(pcb_data, exclude_net_ids),
        config.via_size, config.via_drill,
        config.clearance, hole_to_hole_clearance,
        resolve_hole_clearance(pcb_data, config), config.grid_step)

    # Block areas outside the board outline (supports non-rectangular boards).
    # #447: size the edge band at the width this map is stamped at (track_width =
    # min_track_width here), not config.track_width, so wide plane connections
    # routed with track_margin=0 do not graze the outline sub-fab.
    add_board_edge_obstacles(obstacles, pcb_data, config, 0.0, layers=routing_layers,
                             track_width=track_width)

    # Keep plane-repair routes out of user-drawn keepouts (#27) and KiCad
    # keep-out rule areas (#25), on the plane routing layers.
    add_user_keepout_obstacles(obstacles, pcb_data, config, coord, num_layers)
    add_rule_area_keepout_obstacles(obstacles, pcb_data, config, layers=routing_layers)
    # and the .kicad_dru's net-filtered keep-outs (net_keepouts) that bind
    # the nets this map is built for
    from dataclasses import replace
    from net_keepouts import block as block_net_keepouts
    asked = replace(config, layers=list(routing_layers), track_width=track_width)
    block_net_keepouts(obstacles, pcb_data, exclude_net_ids, asked)
    # and the pours the run is not to cut (#1260)
    add_pour_barrier_obstacles(obstacles, pcb_data, asked,
                               obstacle_clearance=config.obstacle_clearance)

    # #1279: the excluded nets' own copper is free to this map, so a protected
    # Kelvin sense branch of one of them is stamped back in as foreign copper
    # (tracks and vias, join pad cut out): a region join, an oracle link or
    # the guaranteed join reaches that branch only at its join pad.
    from sense_branch import stamp_plane_obstacles
    for _nid in sorted(exclude_net_ids):
        stamp_plane_obstacles(obstacles, pcb_data, config, _nid, routing_layers,
                              tracks=True, vias=True, extra_clearance=cushion)

    # Excluded nets remain reachable by tracks, but their SMD pads/paste
    # still forbid NEW vias when the same-net clearance is active. This
    # shared map serves region joins and every oracle routing rung.
    from obstacle_map import same_net_pad_via_keepout_cells
    for net_id in exclude_net_ids:
        cells = same_net_pad_via_keepout_cells(pcb_data, net_id, config)
        if len(cells):
            obstacles.add_blocked_vias_batch(cells)

    return obstacles, layer_map


def _stamp_base_segment(obstacles, seg, coord, layer_map, config, track_width, cushion):
    """build_base_obstacles' stamp of one foreign segment (track keep-out on its
    routing layer, via keep-out along it). Shared with extend_base_obstacles."""
    layer_idx = layer_map.get(seg.layer)
    _gr = getattr(seg, 'graphic', False)    # #1931: a Graphic to a scoped rule
    _seg_clr = config.layer_clearance(  # #498 (#434 cross-class)
        seg.layer, config.obstacle_clearance(seg.net_id, graphic=_gr), seg.net_id,
        graphic=_gr)
    if layer_idx is None:
        # Copper on a layer OUTSIDE routing_layers (repair joins route on
        # the plane layers only): tracks cannot go there, but a repair
        # via is a THROUGH via whose annulus spans the whole stack, so it
        # must still respect it (audit H8; obstacle_map.py grew the same
        # guard for butterstick DQ11). Stamp the via keep-out only.
        if seg.layer.endswith('.Cu'):
            via_seg_expansion_mm = (config.via_size / 2 + seg.width / 2
                                    + _seg_clr + cushion)
            _block_segment_via_obstacle(obstacles, seg, coord,
                                        via_seg_expansion_mm)
        return
    # #1135: the track stamp also takes the .kicad_dru track-to-track rule
    # (#735, raise-only; the via stamp below does not -- it binds tracks)
    seg_expansion_mm = (track_width / 2 + seg.width / 2
                        + config.track_obstacle_clearance(seg.net_id, _seg_clr,
                                                          graphic=_gr)
                        + cushion)
    _block_segment_obstacle(obstacles, seg, coord, layer_idx, seg_expansion_mm)
    # Also block vias along this segment - must include segment width for proper clearance
    via_seg_expansion_mm = config.via_size / 2 + seg.width / 2 + _seg_clr + cushion
    _block_segment_via_obstacle(obstacles, seg, coord, via_seg_expansion_mm)


def _base_via_hole_radius(via, coord, config, hole_to_hole_clearance):
    """Grid radius of build_base_obstacles' hole-to-hole via keep-out around an
    existing via (every net). Shared with extend_base_obstacles."""
    vdrill = via.drill if via.drill and via.drill > 0 else config.via_drill
    return max(1, coord.to_grid_dist_safe(
        hole_to_hole_clearance + vdrill / 2 + config.via_drill / 2))


def extend_base_obstacles(obstacles, new_segments, new_vias, exclude_net_ids,
                          routing_layers, config, track_width,
                          hole_to_hole_clearance=0.3) -> bool:
    """Stamp copper ADDED since `obstacles` was built by build_base_obstacles
    with the same arguments, so the result equals a fresh build on the grown
    board. Every add is a per-cell refcount increment, so the order and the
    batching do not matter.

    Returns False (map untouched) when the delta needs a full build: a new
    foreign via (its proximity costs are not split-safe) or an area-clearance
    composition. The caller guarantees nothing was removed or changed and
    that no excluded net has a protected sense branch (#1279 stamps them).
    """
    if getattr(config, 'area_clearance', None):
        return False
    if any(v.net_id not in exclude_net_ids for v in new_vias):
        return False
    coord = GridCoord(config.grid_step)
    cushion = config.grid_step / 2
    layer_map = {layer: idx for idx, layer in enumerate(routing_layers)}
    for via in new_vias:
        r = _base_via_hole_radius(via, coord, config, hole_to_hole_clearance)
        _batch_block_circles_via(obstacles, [coord.to_grid(via.x, via.y)],
                                 _precompute_circle_offsets(r * r))
    for seg in new_segments:
        if seg.net_id in exclude_net_ids:
            continue
        _stamp_base_segment(obstacles, seg, coord, layer_map, config, track_width, cushion)
    return True


def _seg_value(seg):
    return (seg.start_x, seg.start_y, seg.end_x, seg.end_y, seg.width, seg.layer,
            seg.net_id, getattr(seg, 'graphic', False))


def _via_value(via):
    return (via.x, via.y, via.size, via.drill, tuple(via.layers or ()), via.net_id)


class IncrementalBaseMap:
    """One live base obstacle map for one net on one board object, kept current
    as copper lands (oracle_reconnect's per-link map).

    get() returns the map for `pcb_data` NOW. When the board only GREW since the
    last call (the old segments and vias are a value prefix of the new ones),
    the cached map is extended with the new copper (`extend`, which returns
    False when it cannot do that exactly); anything else -- another net,
    another board object, another `stamp` (what the map depends on besides
    copper: base_map_stamp), a removed or edited item, a protected sense branch of
    the net (#1279 stamps those from the net's own copper), or
    KICAD_ORACLE_BASE_INCREMENTAL=0 -- rebuilds it with `build`. The map is
    mutated in place, so callers must clone it (route_plane_connection_wide
    does, clone_fresh) and must not keep it across get() calls.
    """

    def __init__(self):
        self.key = None
        self.board = None
        self.stamp = None
        self.keep = None
        self.obstacles = None
        self.segs = None
        self.vias = None
        self.builds = 0
        self.extends = 0

    def get(self, net_id, pcb_data, build, extend, stamp=None, keep=None):
        import env_knobs
        from sense_branch import protected_branches
        segs = [_seg_value(s) for s in pcb_data.segments]
        vias = [_via_value(v) for v in pcb_data.vias]
        same = (self.key == net_id and self.board is pcb_data
                and self.stamp == stamp)
        if same and segs == self.segs and vias == self.vias:
            return self.obstacles
        if (env_knobs.ORACLE_BASE_INCREMENTAL and same
                and len(segs) >= len(self.segs) and len(vias) >= len(self.vias)
                and segs[:len(self.segs)] == self.segs
                and vias[:len(self.vias)] == self.vias
                and not protected_branches(pcb_data, net_id)
                and extend(self.obstacles, pcb_data.segments[len(self.segs):],
                           pcb_data.vias[len(self.vias):])):
            self.extends += 1
        else:
            self.obstacles = None   # keep exactly one map alive
            self.obstacles = build()
            self.builds += 1
        self.key, self.board, self.segs, self.vias = net_id, pcb_data, segs, vias
        self.stamp, self.keep = stamp, keep
        return self.obstacles


def _rules_digest(rules, keep):
    """A design-rule table by the content of its declared fields. The private
    ones are left out: the resolver's memos fill on a read-only query, and a
    graded table holds its board, which does not pickle."""
    import dataclasses
    from net_rescue import _value_digest
    if not dataclasses.is_dataclass(rules) or isinstance(rules, type):
        return _value_digest(rules, keep)
    return tuple((f.name, _value_digest(getattr(rules, f.name), keep))
                 for f in dataclasses.fields(rules) if not f.name.startswith('_'))


def base_map_stamp(pcb_data, config, *args):
    """What build_base_obstacles reads besides tracks and vias, as (stamp,
    keep) for IncrementalBaseMap.get: the config by field, the pads by
    content, the copper-to-hole floor (read off the project file or the live
    design settings, so a writeback changes it under an unchanged board
    object), the mask flag and the keep-outs by value, the zones and
    footprints by identity (net_rescue's base fingerprint), and the call's
    own arguments. `keep` holds the objects compared by identity."""
    from net_rescue import _branches_digest, _non_copper_fingerprint, _value_digest
    import routing_defaults
    cfg_fp, board_fp, keep = _non_copper_fingerprint(pcb_data, config)
    # Edited in place under an unchanged object, so compared by value: the
    # design rules (a class or board minimum), the board cutouts, the
    # net-specific keep-outs and the sense branches (a branch dropped while
    # its copper stays leaves its blocks in an extended map). The mask flag
    # None means the module default, so that is part of the value too.
    bi = getattr(pcb_data, 'board_info', None)
    more = (_rules_digest(getattr(config, 'rules', None), keep),
            _value_digest(getattr(bi, 'board_cutouts', None), keep),
            _value_digest(getattr(pcb_data, '_net_keepouts', None), keep),
            _branches_digest(getattr(pcb_data, 'sense_branches', None), keep),
            routing_defaults.MASK_KEEPOUTS)
    return (cfg_fp, board_fp, more, args), keep


def add_route_to_obstacles(
    obstacles: GridObstacleMap,
    route_points: List[Tuple[float, float, str]],
    via_positions: List[Tuple[float, float]],
    layer_map: Dict[str, int],
    track_width: float,
    clearance: float,
    via_clearance: float,
    config: GridRouteConfig,
    hole_to_hole_clearance: float = 0.3
):
    """Add a completed route (segments and vias) to the obstacle map for subsequent routes to avoid."""
    if getattr(config, 'area_clearance', None) is not None:
        # #1843: `clearance` outside the rule areas, each area's value inside
        return _area_compose_route_stamp(
            add_route_to_obstacles, obstacles, config,
            sorted(layer_map, key=layer_map.get), clearance,
            route_points=route_points, via_positions=via_positions,
            layer_map=layer_map, track_width=track_width,
            via_clearance=via_clearance,
            hole_to_hole_clearance=hole_to_hole_clearance)
    coord = GridCoord(config.grid_step)
    num_layers = len(layer_map)
    cushion = config.grid_step / 2  # half-cell discretization margin (issue #173)

    # Block segments on their layers and also block vias along segments.
    # Exact capsule keep-out from the TRUE float route points (issue #173),
    # shared with route.py's obstacle builder -- no grid snapping of the
    # newly-routed connection geometry, which is exactly the off-grid copper
    # that the old bresenham stamp under-covered sub-cell.
    route_expansion_mm = track_width + clearance + cushion
    via_seg_expansion_mm = config.via_size / 2 + track_width / 2 + clearance + cushion

    for i in range(len(route_points) - 1):
        p1, p2 = route_points[i], route_points[i + 1]
        # Only block if on same layer (segments)
        if p1[2] == p2[2]:
            layer_idx = layer_map.get(p1[2], 0)
            cells = segment_blocked_cells_array(p1[0], p1[1], p2[0], p2[1],
                                                route_expansion_mm, coord.grid_step)
            _batch_cells_one_layer(obstacles, cells, layer_idx)
            # Also block vias along this segment
            vias = segment_blocked_cells_array(p1[0], p1[1], p2[0], p2[1],
                                               via_seg_expansion_mm, coord.grid_step)
            _batch_vias(obstacles, vias)

    # Newly-placed connection vias (all config.via_size) block TRACK routing at
    # via_size/2 + our_track_half + clearance, new-VIA placement at copper
    # clearance (via_size + clearance), and drill placement at hole-to-hole.
    # (issue #173 parity: was a flat via_clearance constant for track + hole-to-
    # hole only, with no copper via-via placement clearance.)
    track_keepout_mm = config.via_size / 2 + track_width / 2 + clearance + cushion
    via_copper_keepout_mm = config.via_size + clearance + cushion
    hole_clearance_radius = coord.to_grid_dist_safe(hole_to_hole_clearance + config.via_drill)

    if via_positions:
        via_grid_centers = [coord.to_grid(vx, vy) for vx, vy in via_positions]
        # Block track routing around vias on all layers
        via_cell_offsets = _precompute_circle_offsets((track_keepout_mm / coord.grid_step) ** 2)
        for layer_idx in range(num_layers):
            _batch_block_circles_cell(obstacles, via_grid_centers, via_cell_offsets, layer_idx)
        # Block new-via placement: copper clearance AND drill hole-to-hole.
        via_copper_offsets = _precompute_circle_offsets((via_copper_keepout_mm / coord.grid_step) ** 2)
        _batch_block_circles_via(obstacles, via_grid_centers, via_copper_offsets)
        hole_offsets = _precompute_circle_offsets(hole_clearance_radius * hole_clearance_radius)
        _batch_block_circles_via(obstacles, via_grid_centers, hole_offsets)


def route_plane_connection_wide(
    source_points: List[Tuple[float, float]],
    target_points: List[Tuple[float, float]],
    plane_layer_idx: int,
    routing_layers: List[str],
    base_obstacles: GridObstacleMap,
    config: GridRouteConfig,
    net_vias: List[Tuple[float, float]],
    track_margin: float = 0.0,
    max_iterations: int = 200000,
    verbose: bool = False,
    router: Optional[GridRouter] = None
) -> Optional[Tuple[List[Tuple[float, float, str]], List[Tuple[float, float]]]]:
    """
    Route a wide trace between any source point and any target point.

    The router will find the best path from ANY source to ANY target,
    allowing flexible connection between disconnected regions.

    Args:
        source_points: List of (x, y) anchor points in source region
        target_points: List of (x, y) anchor points in target region
        plane_layer_idx: Index of the plane layer in routing_layers
        routing_layers: List of layer names for routing
        base_obstacles: Pre-built obstacle map (will be cloned)
        config: Routing configuration
        net_vias: List of existing via positions from this net (to avoid duplicates)
        track_margin: Extra margin in grid cells for wide tracks
        max_iterations: Max routing iterations
        verbose: Print debug info

    Returns:
        Tuple of:
        - List of (x, y, layer) tuples for route segments
        - List of (x, y) tuples for NEW via positions (excluding reused ones)
        Or None if routing failed.
    """
    coord = GridCoord(config.grid_step)

    # Clone the base obstacles for this route (clone_fresh clears source/target cells)
    obstacles = base_obstacles.clone_fresh()
    n_layers = len(routing_layers)

    # Build set of via positions for quick lookup
    via_positions = set((round(vx, POSITION_DECIMALS), round(vy, POSITION_DECIMALS)) for vx, vy in net_vias)

    def is_at_via(x: float, y: float) -> bool:
        """Check if a point is at a via location (connects all layers)."""
        return (round(x, POSITION_DECIMALS), round(y, POSITION_DECIMALS)) in via_positions

    # #479 (a): every existing same-net via and plated THT barrel is a FREE
    # layer transition for the search -- zero via cost, and a transition is
    # allowed there even where a NEW drill would be blocked (h2h). The
    # emitter below already skips adding a via at these positions
    # (is_at_via / via_positions), so search and emission agree: the join
    # rides the barrel lattice instead of paying fresh drills beside it
    # (duodyne: 99 THT GND barrels, yet 106 new join vias).
    if net_vias:
        obstacles.add_free_vias_batch(
            [coord.to_grid(vx, vy) for vx, vy in net_vias])

    # Set up sources - all anchor points from source region.
    # Points are (x, y) -- stamped on the plane layer, or all layers when at
    # a via -- or (x, y, layer_name) for an explicit layer (the kicad-oracle
    # reconnect feeds endpoints on arbitrary layers).
    layer_name_to_idx = {name: i for i, name in enumerate(routing_layers)}

    def _stamp(points, out):
        for pt in points:
            if len(pt) == 3:
                sx, sy, lname = pt
                li = layer_name_to_idx.get(lname)
                gx, gy = coord.to_grid(sx, sy)
                if li is None:
                    continue
                obstacles.add_source_target_cell(gx, gy, li)
                out.append((gx, gy, li))
                continue
            sx, sy = pt
            gx, gy = coord.to_grid(sx, sy)
            if is_at_via(sx, sy):
                # Via connects all layers - set on all layers
                for layer_idx in range(n_layers):
                    obstacles.add_source_target_cell(gx, gy, layer_idx)
                    out.append((gx, gy, layer_idx))
            else:
                # SMD pad - only on plane layer
                obstacles.add_source_target_cell(gx, gy, plane_layer_idx)
                out.append((gx, gy, plane_layer_idx))

    sources = []
    _stamp(source_points, sources)
    targets = []
    _stamp(target_points, targets)

    # Create router if not provided
    if router is None:
        router = GridRouter(
            via_cost=config.via_cost_units(),
            h_weight=config.heuristic_weight,
            turn_cost=config.turn_cost,
            via_proximity_cost=0,
            # One cost per routing_layers index, by NAME (#1185).
            layer_costs=config.layer_costs_for(routing_layers),
            proximity_heuristic_cost=config.get_proximity_heuristic_cost()
        )

    path, iterations, _ = router.route_with_frontier(
        obstacles, sources, targets, max_iterations,
        env_knobs.COLLINEAR_VIAS,  # collinear_vias (#487: KICAD_COLLINEAR_VIAS=1)
        0,      # via_exclusion_radius
        None,   # start_direction
        None,   # end_direction
        0,      # direction_steps
        track_margin  # extra margin for wide tracks
    )

    if path is None:
        if verbose:
            print(f"    Route failed after {iterations} iterations")
        return None, iterations

    if verbose:
        print(f"    Route found in {iterations} iterations, {len(path)} points")

    # Convert path to float coordinates with layer info
    route_points: List[Tuple[float, float, str]] = []
    for i, (gx, gy, layer_idx) in enumerate(path):
        x, y = coord.to_float(gx, gy)
        layer_name = routing_layers[layer_idx]
        route_points.append((x, y, layer_name))

    # Find layer transitions and add vias where needed
    # Routes can now start/end at existing vias on any layer, so we only need to add
    # new vias where the route transitions between layers at a new location
    new_via_positions: List[Tuple[float, float]] = []
    added_via_keys: Set[Tuple[float, float]] = set()

    for i in range(1, len(route_points)):
        if route_points[i][2] != route_points[i-1][2]:
            # Layer transition - check if we need a new via
            via_x, via_y = route_points[i - 1][0], route_points[i - 1][1]
            via_key = (round(via_x, POSITION_DECIMALS), round(via_y, POSITION_DECIMALS))

            # Only add a new via if there isn't already one at this position
            if via_key not in via_positions and via_key not in added_via_keys:
                new_via_positions.append((via_x, via_y))
                added_via_keys.add(via_key)

    # Remove duplicate consecutive points (same x,y) keeping layer transitions
    cleaned_points: List[Tuple[float, float, str]] = []
    for pt in route_points:
        if cleaned_points:
            last = cleaned_points[-1]
            if pt[0] == last[0] and pt[1] == last[1] and pt[2] == last[2]:
                continue  # Skip duplicate
        cleaned_points.append(pt)

    return (cleaned_points, new_via_positions), iterations


def _block_segment_obstacle(
    obstacles: GridObstacleMap,
    seg: Segment,
    coord: GridCoord,
    layer_idx: int,
    expansion_mm: float
):
    """Block cells along a segment: exact point-to-segment (capsule) keep-out
    from the TRUE float segment, shared with route.py's obstacle builder (issue
    #173). The previous bresenham stamp snapped the endpoints to the grid and
    under-covered off-grid/diagonal copper sub-cell."""
    cells = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                        seg.end_x, seg.end_y, expansion_mm, coord.grid_step)
    _batch_cells_one_layer(obstacles, cells, layer_idx)


def _block_segment_via_obstacle(
    obstacles: GridObstacleMap,
    seg: Segment,
    coord: GridCoord,
    expansion_mm: float
):
    """Block via placement along a segment (vias span all layers): exact capsule
    keep-out from the TRUE float segment (issue #173)."""
    vias = segment_blocked_cells_array(seg.start_x, seg.start_y,
                                       seg.end_x, seg.end_y, expansion_mm, coord.grid_step)
    _batch_vias(obstacles, vias)
