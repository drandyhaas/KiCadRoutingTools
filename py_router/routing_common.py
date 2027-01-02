"""
Shared utilities for route.py and route_diff.py.

This module contains common functions used by both single-ended and differential
pair routing to avoid code duplication.
"""
from __future__ import annotations

import time
from typing import List, Optional, Tuple, Dict, Set

from kicad_parser import (
    PCBData, find_components_by_type, get_footprint_bounds, detect_bga_pitch,
    auto_detect_bga_exclusion_zones
)
from routing_config import GridRouteConfig
from connectivity import get_net_endpoints, _point_in_polygon
from check_drc import OFF_BOARD_TOLERANCE
from obstacle_map import build_base_obstacle_map
from obstacle_cache import (
    precompute_all_net_obstacles, build_working_obstacle_map, precompute_net_obstacles,
    add_net_obstacles_from_cache, remove_net_obstacles_from_cache
)
from memory_debug import (
    get_process_memory_mb, format_memory_stats,
    estimate_net_obstacles_cache_mb
)
from length_matching import (
    apply_length_matching_to_group, apply_time_matching_to_group,
    find_nets_matching_patterns, auto_group_ddr4_nets
)


def package_proximity_zones(pcb_data, bga_proximity_radius: float):
    """(min_x, min_y, max_x, max_y, radius_mm) proximity-field rects for
    EVERY fine-pitch package -- BGA, QFN, QFP (#585 item 4). Unlike the hard
    exclusion zones (BGA-only: a QFN's interior stays routable, just priced),
    these feed only the SOFT proximity field, with a per-package radius
    scaled by escape demand: r = bga_proximity_radius * sqrt(n_pads / 1000),
    clamped to [2.0 mm, bga_proximity_radius] -- a 1000+-ball monster earns
    the full radius, a 100-ball BGA ~2.2 mm, any QFN the 2 mm floor.
    Rects are pad-bounding-box anchored (margin 0), like the hard zones."""
    from kicad_parser import find_components_by_type, get_footprint_bounds
    zones = []
    for pkg in ('BGA', 'QFN', 'QFP'):
        for fp in find_components_by_type(pcb_data, pkg):
            n = len(fp.pads) if fp.pads else 0
            if n < 4:
                continue
            r = bga_proximity_radius * (n / 1000.0) ** 0.5
            r = min(bga_proximity_radius, max(2.0, r))
            bounds = get_footprint_bounds(fp, margin=0.0)
            zones.append((*bounds, r))
    return zones


def setup_bga_exclusion_zones(
    pcb_data: PCBData,
    disable_bga_zones: Optional[List[str]],
    existing_zones: Optional[List[Tuple[float, float, float, float]]] = None,
    selected_net_ids: Optional[List[int]] = None
) -> List[Tuple[float, float, float, float, float]]:
    """
    Handle --no-bga-zones argument and auto-detect BGA exclusion zones.

    Args:
        pcb_data: Parsed PCB data
        disable_bga_zones: List from --no-bga-zones argument (None=auto-detect,
                          []=disable all, ['U1','U3']=disable specific)
        existing_zones: Pre-configured zones (if any)

    Returns:
        List of BGA exclusion zone tuples (x1, y1, x2, y2, edge_tolerance)
    """
    if disable_bga_zones is not None:
        if len(disable_bga_zones) == 0:
            # --no-bga-zones with no args: disable all
            print("BGA exclusion zones disabled (all)")
            return []
        else:
            # --no-bga-zones U1 U3: disable only those components
            bga_components = find_components_by_type(pcb_data, 'BGA')
            bga_exclusion_zones = []
            disabled_refs = set(disable_bga_zones)
            for fp in bga_components:
                if fp.reference not in disabled_refs:
                    # Zone ends at the pad edge (get_footprint_bounds is pad-based);
                    # fanout stubs exit past it, so the keep-out doesn't bury the
                    # escape tips (issue #243). Keep in sync with
                    # auto_detect_bga_exclusion_zones (margin=0).
                    bounds = get_footprint_bounds(fp, margin=0.0)
                    pitch = detect_bga_pitch(fp)
                    edge_tolerance = pitch * 1.1
                    bga_exclusion_zones.append((*bounds, edge_tolerance))
            if bga_exclusion_zones:
                print(f"Auto-detected {len(bga_exclusion_zones)} BGA exclusion zone(s) (excluding {', '.join(disable_bga_zones)}):")
                enabled_fps = [fp for fp in bga_components if fp.reference not in disabled_refs]
                for fp, zone in zip(enabled_fps, bga_exclusion_zones):
                    edge_tol = zone[4] if len(zone) > 4 else 1.6
                    print(f"  {fp.reference}: ({zone[0]:.1f}, {zone[1]:.1f}) to ({zone[2]:.1f}, {zone[3]:.1f}), edge_tol={edge_tol:.2f}mm")
            else:
                print(f"BGA exclusion zones disabled for: {', '.join(disable_bga_zones)}")
            return bga_exclusion_zones

    elif existing_zones is None:
        # margin=0: zone ends at the BGA pad edge so fanout stubs (which exit past
        # the pads) stay in open copper for leg attachment (issue #243).
        bga_exclusion_zones = auto_detect_bga_exclusion_zones(pcb_data, margin=0.0)
        if bga_exclusion_zones:
            bga_components = find_components_by_type(pcb_data, 'BGA')
            # #472 bare-ball exemption: a zone that entombs a BARE ball (no
            # attached copper) of a net THIS run must route makes that net
            # unroutable -- the deferred-fanout (direct-route) balls, and any
            # net whose fanout dropped it. Auto-disable that component's zone.
            # Engine-level (batch_route/batch_route_diff_pairs), so the GUI
            # inherits; board-state-driven, so no sidecar file is load-bearing.
            if selected_net_ids:
                _sel = set(selected_net_ids)
                # Only nets that can actually be ROUTED (>=2 pads): a
                # single-pad net's ball is trivially bare and disabled
                # U6/U7's zones spuriously on ottercast.
                _sel = {n for n in _sel
                        if len(pcb_data.pads_by_net.get(n, [])) >= 2}
                _pts_by_net = {}
                for _s in pcb_data.segments:
                    if _s.net_id in _sel:
                        _pts_by_net.setdefault(_s.net_id, []).append(
                            (_s.start_x, _s.start_y))
                        _pts_by_net[_s.net_id].append((_s.end_x, _s.end_y))
                for _v in pcb_data.vias:
                    if _v.net_id in _sel:
                        _pts_by_net.setdefault(_v.net_id, []).append((_v.x, _v.y))

                def _ball_bare(_p):
                    for (_x, _y) in _pts_by_net.get(_p.net_id, ()):
                        if abs(_x - _p.global_x) < 0.05 and abs(_y - _p.global_y) < 0.05:
                            return False
                    return True
                # ...and that of a part without any fan-out where a selected net ends
                # in it: no stub leads out of it, so the zone shuts its pads in (a
                # connector of four rows, none of them as deep inside as that)
                _spot = lambda x, y: (round(x, 1), round(y, 1))                                                 # noqa: E731
                _ends = {_spot(x, y) for q in pcb_data.segments for x, y in ((q.start_x, q.start_y), (q.end_x, q.end_y))}
                _ends |= {_spot(v.x, v.y) for v in pcb_data.vias}
                _poured = {z.net_id for z in getattr(pcb_data, 'zones', None) or ()}

                def _without_fanout(fp):
                    own = [_p for _p in fp.pads if not _p.drill and _p.net_id not in _poured
                           and len(pcb_data.pads_by_net.get(_p.net_id, ())) >= 2]
                    return any(_p.net_id in _sel for _p in own) and not any(_spot(_p.global_x, _p.global_y) in _ends for _p in own)
                _keep, _keep_fps = [], []
                for fp, zone in zip(bga_components, bga_exclusion_zones):
                    if _without_fanout(fp):
                        print(f"  {fp.reference}: zone DISABLED -- it has no fan-out, and nets of this run end in it")
                        continue
                    # Only balls ENTOMBED beyond the zone's edge-tolerance
                    # band trigger: outer-ring bare balls (the #472 deferral
                    # targets) are reachable through the band + the endpoint
                    # exemption machinery (MIPI has routed bare-ball for the
                    # whole record history with zones ON).
                    _x0, _y0, _x1, _y1, _tol = zone
                    _bare = sorted({_p.net_name for _p in fp.pads
                                    if _p.net_id in _sel and not _p.drill
                                    and min(_p.global_x - _x0, _x1 - _p.global_x,
                                            _p.global_y - _y0, _y1 - _p.global_y)
                                    > _tol + 0.65
                                    and _ball_bare(_p)})
                    if _bare:
                        print(f"  {fp.reference}: zone DISABLED -- bare ball(s) of "
                              f"selected net(s) inside it ({', '.join(_bare[:6])}"
                              f"{', ...' if len(_bare) > 6 else ''}) (#472)")
                    else:
                        _keep.append(zone)
                        _keep_fps.append(fp)
                bga_exclusion_zones = _keep
                bga_components = _keep_fps
            if bga_exclusion_zones:
                print(f"Auto-detected {len(bga_exclusion_zones)} BGA exclusion zone(s):")
                for i, (fp, zone) in enumerate(zip(bga_components, bga_exclusion_zones)):
                    edge_tol = zone[4] if len(zone) > 4 else 1.6
                    print(f"  {fp.reference}: ({zone[0]:.1f}, {zone[1]:.1f}) to ({zone[2]:.1f}, {zone[3]:.1f}), edge_tol={edge_tol:.2f}mm")
        else:
            print("No BGA components detected - no exclusion zones needed")
        return bga_exclusion_zones

    return existing_zones or []


def dominant_net_widths(segments) -> Dict[int, float]:
    """Per-net DOMINANT track width, weighted by copper length (#513 item 5).

    A net's design width is the width most of its copper runs at -- max() would
    be skewed by a single wide blob, an unweighted mode by many short neck
    stubs. Used to preserve a ripped net's routed width across a same-run
    reconciliation (a rip-reconcile must not silently change a power net's
    width). Graphic and net-0 segments are ignored."""
    acc = net_width_lengths(segments)
    return {nid: max(wl.items(), key=lambda kv: kv[1])[0]
            for nid, wl in acc.items() if wl}


def net_width_lengths(segments) -> Dict[int, Dict[float, float]]:
    """{net_id: {width (4dp): copper length mm}} -- the width PROFILE of each
    net, the measurement under dominant_net_widths and power_width_report.
    Graphic and net-0 segments are ignored."""
    import math as _math
    acc: Dict[int, Dict[float, float]] = {}
    for s in segments:
        if getattr(s, 'graphic', False) or not s.net_id:
            continue
        L = _math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
        if L <= 0:
            continue
        acc.setdefault(s.net_id, {})
        w = round(s.width, 4)
        acc[s.net_id][w] = acc[s.net_id].get(w, 0.0) + L
    return acc


def power_width_report(segments, requested: Dict[int, float],
                       name_of, branch_ids=None) -> Dict[str, Dict]:
    """Per requested-width net, how much of its copper is at that width (#1033).

    `requested` is {net_id: width asked for} -- the run's --power-nets-widths
    as resolved onto net ids (GridRouteConfig.power_net_widths, floored UP to
    the track width exactly as get_net_track_width does). Measured on the
    copper the run SHIPS, not on what any one pass requested: a request is not
    a result (run 32: +3V3 asked 0.3, 34% of its length shipped at the 0.127
    signal width, and nothing in the summary said so).

    `branch_ids` (id() of segments, branch_segment_ids): copper that runs only
    to pads which carry no current -- a sense input, a divider, a pull-up --
    is measured apart, as `branch_mm`, and is never under width: the width
    request is for the current, and none flows there.

    Returns {net_name: {requested_mm, length_mm, under_mm, under_share,
    min_mm, by_width_mm, branch_mm}}. `under_mm` counts copper narrower than
    requested by more than 1 um, so the taper steps of a neck-down count as
    narrow -- they are. `min_mm` is the narrowest copper that carries current.
    Nets with no copper are listed with length 0 (asked, not laid).
    """
    import math as _math
    branch_ids = branch_ids or set()
    acc = net_width_lengths(segments)
    trunk = net_width_lengths([s for s in segments if id(s) not in branch_ids])
    branch: Dict[int, float] = {}
    for s in segments:
        if id(s) in branch_ids and s.net_id and not getattr(s, 'graphic', False):
            branch[s.net_id] = branch.get(s.net_id, 0.0) + _math.hypot(
                s.end_x - s.start_x, s.end_y - s.start_y)
    out: Dict[str, Dict] = {}
    for nid, req in sorted(requested.items()):
        prof = acc.get(nid, {})
        tprof = trunk.get(nid, {})
        total = sum(prof.values())
        under = sum(L for w, L in tprof.items() if w < req - 1e-3)
        out[name_of(nid)] = {
            'requested_mm': round(float(req), 4),
            'length_mm': round(total, 2),
            'under_mm': round(under, 2),
            'under_share': round(under / total, 4) if total > 0 else 0.0,
            'min_mm': (round(min(tprof), 4) if tprof else None),
            'by_width_mm': {f'{w:g}': round(L, 2)
                            for w, L in sorted(prof.items())},
            'branch_mm': round(branch.get(nid, 0.0), 2),
        }
    return out


def power_branch_ids(board, segments, power_names, input_file=None,
                     memo=None):
    """id()s of the power nets' segments that run only to pads carrying no
    current (branch_segment_ids over power_paths.
    pads_without_current, read from ``board``'s parts and its records:
    ``input_file``'s on the CLI, the live board's on the GUI). Measured on the
    board the run ships, so it is the same on both fronts; set() when the
    analysis cannot run.

    ``memo`` (a dict): what a net's copper gave, kept by all of that copper as
    it lies, for a second reading of the same board later in the run (a file
    parsed again has new objects)."""
    def _lies(x):
        return (x.layer, x.start_x, x.start_y, x.end_x, x.end_y, x.width,
                bool(getattr(x, 'graphic', False)))
    try:
        from power_paths import pads_without_current
        from pour_last import before
        judged = pads_without_current(board, power_names, power_names,
                                      input_file=input_file)
        if not judged:
            return set()
        by_name = {n.name: nid for nid, n in board.nets.items()}
        segs_by, vias_by, zones_by = {}, {}, {}
        for s in segments:
            segs_by.setdefault(s.net_id, []).append(s)
        for v in board.vias:
            vias_by.setdefault(v.net_id, []).append(v)
        for z in before(getattr(board, 'zones', None)):
            zones_by.setdefault(z.net_id, []).append(z)
        out = set()
        for name, nc in judged.items():
            nid = by_name.get(name)
            if nid is None or not segs_by.get(nid):
                continue
            key = None if memo is None else (
                name, frozenset(nc), tuple(sorted(map(_lies, segs_by[nid]))),
                tuple(sorted((v.x, v.y, v.size, tuple(v.layers or ()))
                             for v in vias_by.get(nid, ()))))
            if key is not None and key in memo:
                out |= {id(s) for s in segs_by[nid] if _lies(s) in memo[key]}
                continue
            got = branch_segment_ids(
                nid, segs_by[nid], vias_by.get(nid, ()),
                board.nets[nid].pads, zones_by.get(nid, ()), set(nc),
                copper_layers=board.board_info.copper_layers)
            if key is not None:
                memo[key] = {_lies(s) for s in segs_by[nid] if id(s) in got}
            out |= got
        return out
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (power branch measurement skipped: {type(_e).__name__}: {_e})")
        return set()


def _current_tree(net_id, segments, vias, pads, zones, noncurrent, copper_layers=None):
    """The graph branch_segment_ids describes, cut at its bridges: (the net's tracks, their edges [(node, node, track index)],
    the piece a node is of (a function), the tree {piece: [(piece, edge index)]}, the pieces that are anchors, the piece of a
    pad ('p', its index) or a pour ('z', its index), None where no track meets it) -- or None where the net has no track or
    check_net_connectivity cannot read it"""
    import math as _math
    from collections import defaultdict
    segs = [s for s in segments if not getattr(s, 'graphic', False)]
    if not segs:
        return None
    pads = list(pads)
    vias = list(vias)
    zones = [z for z in (zones or ()) if getattr(z, 'polygon', None)]
    layers = list(copper_layers or ())
    if not layers:
        def _order(l):        # stack order: F.Cu, In1.Cu .. InN.Cu, B.Cu
            if l == 'F.Cu':
                return (0, 0)
            if l == 'B.Cu':
                return (2, 0)
            try:
                return (1, int(l[2:-3]))
            except ValueError:
                return (1, 999)
        layers = sorted({s.layer for s in segs}
                        | {l for v in vias for l in (v.layers or ())
                           if l.endswith('.Cu')}
                        | {l for p in pads for l in (p.layers or ())
                           if l.endswith('.Cu') and not l.startswith('*')},
                        key=_order)
    from net_queries import expand_pad_layers
    from check_connected import _point_in_pad, point_in_polygon
    from geometry_utils import via_copper_layers

    parent = {}

    def node(k):
        parent.setdefault(k, k)
        return k

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def join(a, b):
        ra, rb = find(node(a)), find(node(b))
        if ra != rb:
            parent[ra] = rb

    CELL = 1.0
    ends = defaultdict(list)          # (layer, cx, cy) -> [(x, y, w, key)]
    for i, s in enumerate(segs):
        for e, (x, y) in enumerate(((s.start_x, s.start_y), (s.end_x, s.end_y))):
            node(('e', i, e))
            ends[(s.layer, int(x // CELL), int(y // CELL))].append((x, y, s.width, ('e', i, e)))

    def near_ends(layer, x, y, r):
        for cx in range(int((x - r) // CELL), int((x + r) // CELL) + 1):
            for cy in range(int((y - r) // CELL), int((y + r) // CELL) + 1):
                yield from ends.get((layer, cx, cy), ())
    # track ends whose caps overlap
    for i, s in enumerate(segs):
        for e, (x, y) in enumerate(((s.start_x, s.start_y), (s.end_x, s.end_y))):
            for (ox, oy, ow, k) in near_ends(s.layer, x, y, s.width):
                if k[1] != i and _math.hypot(ox - x, oy - y) <= 0.5 * max(s.width, ow) + 1e-6:
                    join(('e', i, e), k)
    # T-junctions and pads over a track's body split it
    cuts = defaultdict(list)          # segment index -> [(t, node key)]
    grid = defaultdict(list)          # (layer, cx, cy) -> [segment index]
    for i, s in enumerate(segs):
        r = s.width / 2.0
        for cx in range(int((min(s.start_x, s.end_x) - r) // CELL),
                        int((max(s.start_x, s.end_x) + r) // CELL) + 1):
            for cy in range(int((min(s.start_y, s.end_y) - r) // CELL),
                            int((max(s.start_y, s.end_y) + r) // CELL) + 1):
                grid[(s.layer, cx, cy)].append(i)

    def hosts(layer, x, y, reach):
        seen = set()
        for cx in range(int((x - reach) // CELL), int((x + reach) // CELL) + 1):
            for cy in range(int((y - reach) // CELL), int((y + reach) // CELL) + 1):
                for i in grid.get((layer, cx, cy), ()):
                    if i not in seen:
                        seen.add(i)
                        yield i

    def body_hit(i, x, y, reach):
        s = segs[i]
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        L2 = dx * dx + dy * dy
        if L2 <= 1e-12:
            return None
        tt = ((x - s.start_x) * dx + (y - s.start_y) * dy) / L2
        if tt <= 0.0 or tt >= 1.0:
            return None
        px, py = s.start_x + tt * dx, s.start_y + tt * dy
        return tt if _math.hypot(px - x, py - y) <= reach + 1e-6 else None
    for j, s in enumerate(segs):
        for e, (x, y) in enumerate(((s.start_x, s.start_y), (s.end_x, s.end_y))):
            for i in hosts(s.layer, x, y, 0.0):
                if i == j:
                    continue
                tt = body_hit(i, x, y, (segs[i].width + s.width) / 2.0)
                if tt is not None:
                    cuts[i].append((tt, ('e', j, e)))
    pad_layers = []
    for k, p in enumerate(pads):
        pl = [l for l in expand_pad_layers(list(p.layers or ()), layers) if l in layers]
        pad_layers.append(pl)
        pk = node(('p', k))
        for l in pl:
            r = max(p.size_x, p.size_y) / 2.0
            for (ox, oy, w, ek) in near_ends(l, p.global_x, p.global_y, r + 2.0):
                if _point_in_pad(ox, oy, p, margin=w / 2.0):
                    join(pk, ek)
            for i in hosts(l, p.global_x, p.global_y, min(p.size_x, p.size_y) / 2.0):
                tt = body_hit(i, p.global_x, p.global_y,
                              segs[i].width / 2.0 + min(p.size_x, p.size_y) / 2.0)
                if tt is not None:
                    cuts[i].append((tt, pk))
    pad_grid = defaultdict(list)
    for kp, p in enumerate(pads):
        r = max(p.size_x, p.size_y) / 2.0 + 0.5
        for cx in range(int((p.global_x - r) // CELL), int((p.global_x + r) // CELL) + 1):
            for cy in range(int((p.global_y - r) // CELL), int((p.global_y + r) // CELL) + 1):
                pad_grid[(cx, cy)].append(kp)

    def pads_near(x, y):
        return pad_grid.get((int(x // CELL), int(y // CELL)), ())
    # pads whose copper overlaps (a thermal pad's vias, a split pad)
    for kp, p in enumerate(pads):
        for kq in pads_near(p.global_x, p.global_y):
            if kq == kp or not set(pad_layers[kp]) & set(pad_layers[kq]):
                continue
            q = pads[kq]
            if (_point_in_pad(q.global_x, q.global_y, p, margin=min(q.size_x, q.size_y) / 2.0)
                    or _point_in_pad(p.global_x, p.global_y, q,
                                     margin=min(p.size_x, p.size_y) / 2.0)):
                join(('p', kp), ('p', kq))
    for k, v in enumerate(vias):
        vk = node(('v', k))
        for l in (via_copper_layers(v, layers) or layers):
            for (ox, oy, _w, ek) in near_ends(l, v.x, v.y, v.size / 2.0):
                if _math.hypot(ox - v.x, oy - v.y) <= v.size / 2.0 + 1e-6:
                    join(vk, ek)
            for i in hosts(l, v.x, v.y, v.size / 2.0):
                tt = body_hit(i, v.x, v.y, (segs[i].width + v.size) / 2.0)
                if tt is not None:
                    cuts[i].append((tt, vk))
            for kp in pads_near(v.x, v.y):
                if l in pad_layers[kp] and _point_in_pad(v.x, v.y, pads[kp],
                                                         margin=v.size / 2.0):
                    join(vk, ('p', kp))
    current_pad = [(getattr(p, 'component_ref', None), getattr(p, 'pad_number', None))
                   not in noncurrent for p in pads]
    # Edges: each track, split at its cuts
    edges = []                        # (node a, node b, segment index)
    for i, s in enumerate(segs):
        chain = [('e', i, 0)] + [k for _t, k in sorted(cuts.get(i, ()))] + [('e', i, 1)]
        for a, b in zip(chain, chain[1:]):
            edges.append((a, b, i))
    # WHAT check_connected JOINS AND THE READING ABOVE MISSED is joined as its graph says: two pads that touch, two tracks that cross, a
    # wide track's side on a pad. (Of 4301 supplies and outputs of finished boards 55 had such a joint. One unread, and the whole net had
    # no tree: none of its tracks was drawn as wide as it could be of use, 113 pads of a supply on 0.3 mm)
    try:
        from check_connected import check_net_connectivity
        graph = check_net_connectivity(net_id, segs, vias, pads, [], return_graph=True)['graph']
    except Exception:                                            # noqa: BLE001
        return None
    whose, beside, whole = {}, defaultdict(list), dict(parent)
    for i in range(len(segs)):
        whose[2 * i], whose[2 * i + 1] = ('e', i, 0), ('e', i, 1)
    whose.update({n: ('p', k) for k, n in graph['pad_index_repr'].items()})
    whose.update({n: ('v', k) for k, ns in graph['via_point_ids'].items() for n in ns})
    for a, b in graph['edges']:
        beside[a].append(b)
        beside[b].append(a)
    todo = list(whose)
    for a in todo:                    # (a point of its own, a pad's on another layer, is the item's that it hangs on)
        for b in beside[a]:
            if b not in whose:
                whose[b] = whose[a]
                todo.append(b)

    def root(a):
        while whole[a] != a:
            whole[a] = whole[whole[a]]
            a = whole[a]
        return a
    for a, b, _i in edges:
        whole[root(a)] = root(b)
    for a, b in graph['edges']:
        a, b = node(whose[a]), node(whose[b])
        whole.setdefault(a, a)
        whole.setdefault(b, b)
        if root(a) != root(b):
            whole[root(a)] = root(b)
            join(a, b)
    # Where a pour joins: vias, current pads, a track's free end
    incid = defaultdict(int)
    for a, b, _i in edges:
        incid[find(a)] += 1
        incid[find(b)] += 1
    has_pad = {find(('p', k)) for k in range(len(pads))}
    anchors_keys = [('p', k) for k in range(len(pads)) if current_pad[k]]
    for k, z in enumerate(zones):
        zk = node(('z', k))
        anchors_keys.append(zk)
        holes = getattr(z, 'holes', None) or ()

        def inside(x, y, z=z, holes=holes):
            return (point_in_polygon(x, y, z.polygon)
                    and not any(point_in_polygon(x, y, h) for h in holes))
        for i, s in enumerate(segs):
            if s.layer != z.layer:
                continue
            for e, (x, y) in enumerate(((s.start_x, s.start_y), (s.end_x, s.end_y))):
                r = find(('e', i, e))
                if incid[r] == 1 and r not in has_pad and inside(x, y):
                    join(zk, ('e', i, e))
        for kv, v in enumerate(vias):
            if z.layer in (via_copper_layers(v, layers) or layers) and inside(v.x, v.y):
                join(zk, ('v', kv))
        for kp, p in enumerate(pads):
            if current_pad[kp] and z.layer in pad_layers[kp] \
                    and inside(p.global_x, p.global_y):
                join(zk, ('p', kp))
    edges = [(find(a), find(b), i) for a, b, i in edges]
    # Bridges (Tarjan, iterative; a parallel edge is never a bridge)
    ids = {}
    for a, b, _i in edges:
        ids.setdefault(a, len(ids))
        ids.setdefault(b, len(ids))
    n = len(ids)
    adj = [[] for _ in range(n)]
    E = [(ids[a], ids[b], i) for a, b, i in edges]
    for k, (a, b, _i) in enumerate(E):
        if a != b:
            adj[a].append((b, k))
            adj[b].append((a, k))
    disc = [-1] * n
    low = [0] * n
    bridge = [False] * len(E)
    timer = 0
    for root in range(n):
        if disc[root] != -1:
            continue
        disc[root] = low[root] = timer
        timer += 1
        stack = [(root, -1, iter(adj[root]))]
        while stack:
            v, pe, it = stack[-1]
            for w, k in it:
                if k == pe:
                    continue
                if disc[w] == -1:
                    disc[w] = low[w] = timer
                    timer += 1
                    stack.append((w, k, iter(adj[w])))
                    break
                low[v] = min(low[v], disc[w])
            else:
                stack.pop()
                if stack:
                    u = stack[-1][0]
                    low[u] = min(low[u], low[v])
                    if low[v] > disc[u]:
                        bridge[pe] = True
    piece = list(range(n))

    def pf(a):
        while piece[a] != a:
            piece[a] = piece[piece[a]]
            a = piece[a]
        return a
    for k, (a, b, _i) in enumerate(E):
        if not bridge[k] and a != b:
            ra, rb = pf(a), pf(b)
            if ra != rb:
                piece[ra] = rb
    anchors = {pf(ids[find(k)]) for k in anchors_keys if find(k) in ids}
    tree = defaultdict(list)
    for k, (a, b, _i) in enumerate(E):
        if bridge[k]:
            tree[pf(a)].append((pf(b), k))
            tree[pf(b)].append((pf(a), k))

    def at(key):
        return pf(ids[find(key)]) if key in parent and find(key) in ids else None
    return segs, E, pf, tree, anchors, at


def branch_segment_ids(net_id: int, segments, vias, pads, zones,
                       noncurrent, copper_layers=None) -> Set[int]:
    """id()s of the net's SEGMENTS that carry no current: copper whose every
    path leads only to pads in ``noncurrent`` ({(ref, pad number)}, power_paths.
    pads_without_current) -- the branch to a sense input, a divider, a pull-up.

    The copper is read as a graph of where current can flow: a node where
    track ends meet (on one layer, an end inside the other's end cap), at a
    via (every layer it spans), at a pad (an end on its copper, a via barrel
    on it, a pad overlapping it, or a track passing over it), and a track
    that another track's end or a via meets mid-length is split there. A pour
    joins the nodes where current enters or leaves it -- a via, a pad that
    carries current, and a track's free end (a tap ending in the fill) --
    inside its outline on its layer. It is credited by outline (a pour only
    ever joins more), and never at a pad that carries no current nor where
    one track simply continues into the next, so a branch laid across a pour
    stays a branch.
    Its bridges split it into 2-edge-connected pieces, which form a tree; a
    piece holding a pad that carries current, or a pour, is an anchor, and
    pieces that are no anchor and hang from the tree by at most one bridge are
    pruned until none is left. A track whose every piece is pruned is a
    branch. A loop is never pruned unless all of it leads nowhere, and copper
    between two anchors never is.

    Guard: the copper graph must join the pads at least as check_net_
    connectivity's copper graph does. A join it missed would make the far
    side look like a dead end, so otherwise nothing is called a branch."""
    if not noncurrent:
        return set()
    got = _current_tree(net_id, segments, vias, pads, zones, noncurrent, copper_layers)
    if got is None:
        return set()
    segs, E, pf, tree, anchors, _at = got
    pieces = {pf(a) for e in E for a in e[:2]}
    deg = {p_: len(tree.get(p_, ())) for p_ in pieces}
    pruned = set()
    dead = set()
    queue = [p_ for p_ in pieces if deg[p_] <= 1 and p_ not in anchors]
    while queue:
        q = queue.pop()
        if q in pruned:
            continue
        pruned.add(q)
        for m, k in tree.get(q, ()):
            if k in dead:
                continue
            dead.add(k)
            deg[m] -= 1
            if deg[m] <= 1 and m not in anchors and m not in pruned:
                queue.append(m)
    # A track is live while a stretch of it between two distinct nodes is
    # unpruned; a stretch that starts and ends in one node (inside a pad it
    # passes over) carries nothing, and counts only for a track that is all
    # such stretches.
    live, spans = set(), set()
    for a, b, i in E:
        pa, pb = pf(a), pf(b)
        if pa != pb:
            spans.add(i)
            if pa not in pruned and pb not in pruned:
                live.add(i)
    for a, b, i in E:
        if i not in spans and pf(a) not in pruned:
            live.add(i)
    return {id(segs[i]) for i in range(len(segs)) if i not in live}


def segment_loads(net_id, segments, vias, pads, zones, takes, copper_layers=None):
    """{id(track): mm}: HOW WIDE EACH TRACK OF A NET CAN BE OF USE. What comes along it enters the net by the pads on its one side
    and leaves it by those on its other, so no more than the side that takes less. TAKES: {a pad's index in PADS: the mm it
    takes}, one that is not in it takes none; a pour of the net takes any. A track of a ring has no two sides: there it is what
    the widest way out of the ring takes, or all the others together where that is less. {} where the copper cannot be read"""
    pads, zones = list(pads), [z for z in (zones or ()) if getattr(z, 'polygon', None)]
    none = {(getattr(p, 'component_ref', None), getattr(p, 'pad_number', None)) for k, p in enumerate(pads) if k not in takes}
    got = _current_tree(net_id, segments, vias, pads, zones, none, copper_layers)
    if got is None:
        return {}
    segs, E, pf, tree, _anchors, at = got
    here, any_ = {}, 1e6                            # {piece: what its own pads and pours take}
    for key, mm in [(('p', k), mm) for k, mm in takes.items()] + [(('z', k), any_) for k in range(len(zones))]:
        if at(key) is not None:
            here.setdefault(at(key), []).append(mm)
    up, order, below, whole = {}, [], {}, {}
    for root in sorted({pf(a) for e in E for a in e[:2]}):
        if root in up:
            continue
        up[root], start, todo = None, len(order), [root]
        while todo:
            p = todo.pop()
            order.append(p)
            for q, _k in tree.get(p, ()):
                if q not in up:
                    up[q] = p
                    todo.append(q)
        for p in reversed(order[start:]):
            below[p] = sum(here.get(p, ())) + sum(below[q] for q, _k in tree.get(p, ()) if up[q] == p)
        whole.update(dict.fromkeys(order[start:], below[root]))
    out, inside = {}, {}
    for a, b, i in E:
        p, q = pf(a), pf(b)
        if p != q:
            child = q if up[q] == p else p
            mm = min(below[child], whole[child] - below[child])
        else:
            ways = [*here.get(p, ()), *(below[c] for c, _k in tree.get(p, ()) if up[c] == p), whole[p] - below[p]]
            mm = min(max(ways), whole[p] - max(ways))
        # (a track that other copper meets on its way is as wide as its widest stretch asks. One that ends in the joint it begins
        # in is no way: a neighbour's end lies over the first bit of the track. It speaks only where the track has no other)
        into = inside if a == b else out
        into[id(segs[i])] = max(into.get(id(segs[i]), 0.0), mm)
    return {**inside, **out}


def segment_identity(s, net_name):
    """A segment's geometry as a hashable key, orientation-free: net (by NAME,
    so a re-parsed board's renumbered nets still match), layer, width and the
    two endpoints to 0.1 um. Two boards' segments with equal keys are the same
    copper; a key the input board lacks is copper the run laid (or re-laid)."""
    a = (round(s.start_x, 4), round(s.start_y, 4))
    b = (round(s.end_x, 4), round(s.end_y, 4))
    return (net_name, s.layer, round(s.width, 4)) + ((a, b) if a <= b else (b, a))


def new_copper_width_shortfall(segments, name_of, input_keys, requested_of):
    """Per net, the copper THIS run laid that ships narrower than the width it
    requested on that copper's layer (found reviewing #1282).

    `segments` is the shipped copper (the written board, or the GUI's write
    model); a segment whose :func:`segment_identity` is in `input_keys` was on
    the input board and is not this run's. `requested_of(net_name, layer)` is
    the width asked for there, or None for a net this report does not cover.
    Graphic and net-0 copper is ignored.

    Returns {net_name: {requested_mm, length_mm, under_mm, min_mm}} for every
    covered net with new copper -- `requested_mm` the widest layer request,
    `min_mm` the narrowest new segment, `under_mm` the new copper more than
    1 um narrower than its own layer's request (the same tolerance as
    power_width_report)."""
    import math as _math
    out: Dict[str, Dict] = {}
    for s in segments:
        if getattr(s, 'graphic', False) or not s.net_id:
            continue
        name = name_of(s.net_id)
        req = requested_of(name, s.layer)
        if req is None or segment_identity(s, name) in input_keys:
            continue
        L = _math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
        if L <= 0:
            continue
        r = out.setdefault(name, {'requested_mm': 0.0, 'length_mm': 0.0,
                                  'under_mm': 0.0, 'min_mm': None})
        r['requested_mm'] = max(r['requested_mm'], round(float(req), 4))
        r['length_mm'] += L
        if s.width < req - 1e-3:
            r['under_mm'] += L
        w = round(s.width, 4)
        r['min_mm'] = w if r['min_mm'] is None else min(r['min_mm'], w)
    for r in out.values():
        r['length_mm'] = round(r['length_mm'], 2)
        r['under_mm'] = round(r['under_mm'], 2)
    return out


def via_identity(v, net_name):
    """A via's geometry as a hashable key: net (by NAME, so a re-parsed
    board's renumbered nets still match), position to 1 um and diameter. Equal
    keys are the same barrel; a key the input board lacks is a via the run
    laid (or re-laid)."""
    return (net_name, round(v.x, 3), round(v.y, 3), round(v.size, 3))


def new_via_shortfall(vias, name_of, input_keys, requested_of):
    """Per net, the vias THIS run laid that ship smaller than the diameter
    requested for the net (#1371), read off the shipped board rather than
    recorded per placement attempt.

    `vias` is the shipped copper (the written board, or the GUI's write
    model); a via whose :func:`via_identity` is in `input_keys` was on the
    input board and is not this run's. `requested_of(net_name)` is the
    diameter asked for, or None for a net this report does not cover.

    Returns {net_name: {requested_mm, min_mm, count, sizes}} for every net
    with at least one new via more than 1 um under its request -- `count`
    those vias, `sizes` {diameter: how many}, `pairs` {(diameter, drill):
    how many} (#1914: what fab_tiers.replace_hole_ring_rows reads)."""
    out: Dict[str, Dict] = {}
    for v in vias:
        if not v.net_id:
            continue
        name = name_of(v.net_id)
        req = requested_of(name)
        if req is None or via_identity(v, name) in input_keys:
            continue
        if v.size >= req - 1e-3:
            continue
        r = out.setdefault(name, {'requested_mm': round(float(req), 4),
                                  'min_mm': None, 'count': 0, 'sizes': {},
                                  'pairs': {}})
        d = round(float(v.size), 4)
        r['count'] += 1
        r['sizes'][d] = r['sizes'].get(d, 0) + 1
        drill = getattr(v, 'drill', None)
        if drill:
            pair = (d, round(float(drill), 4))
            r['pairs'][pair] = r['pairs'].get(pair, 0) + 1
        r['min_mm'] = d if r['min_mm'] is None else min(r['min_mm'], d)
    return out


def resolve_net_ids(pcb_data: PCBData, net_names: List[str]) -> List[Tuple[str, int]]:
    """
    Resolve net names to (name, id) tuples.

    Checks both pcb.nets and pads_by_net for net ID resolution.

    Args:
        pcb_data: Parsed PCB data
        net_names: List of net names to resolve

    Returns:
        List of (net_name, net_id) tuples for found nets
    """
    net_ids = []
    for net_name in net_names:
        net_id = None
        # First check pcb.nets
        for nid, net in pcb_data.nets.items():
            if net.name == net_name:
                net_id = nid
                break
        # If not found, check pads_by_net (for nets not in pcb.nets)
        if net_id is None:
            for nid, pads in pcb_data.pads_by_net.items():
                for pad in pads:
                    if pad.net_name == net_name:
                        net_id = nid
                        break
                if net_id is not None:
                    break
        if net_id is None:
            print(f"Warning: Net '{net_name}' not found, skipping")
        else:
            net_ids.append((net_name, net_id))

    return net_ids


def _dist_point_to_polygon(x: float, y: float, polygon: List[Tuple[float, float]]) -> float:
    """Minimum distance from (x, y) to the closest edge of a closed polygon."""
    best = float('inf')
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq <= 1e-12:
            d = ((x - x1) ** 2 + (y - y1) ** 2) ** 0.5
        else:
            t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / seg_len_sq))
            cx, cy = x1 + t * dx, y1 + t * dy
            d = ((x - cx) ** 2 + (y - cy) ** 2) ** 0.5
        if d < best:
            best = d
    return best


def entombed_bare_pads(pcb_data, net_ids, *, reach: float = 0.05,
                       min_net_pads: int = 2, min_package_pads: int = 8,
                       inset: float = 0.65):
    """Pads a package's own pad field encloses that own NO escape copper (#652).

    This is the geometry behind "the fanout dropped this ball": a pad deep
    inside a fine-pitch package, with nothing of its net attached to it, cannot
    be reached by any later routing step -- and the step that reports the
    failure says `no rippable blockers found`, which is true and useless.

    Re-derived from the board on purpose. A fanout's ``unescaped_nets`` is
    printed and then lost -- nothing persists it, and #472 already settled that
    this machinery is board-state-driven so no sidecar file is load-bearing --
    so a later ``route.py`` process can only see the geometry.

    NOT keyed on ``auto_detect_bga_exclusion_zones``. That helper walks
    ``find_components_by_type(pcb_data, 'BGA')`` only, and measured on this
    repo's own boards it returns 3 zones for routed_output (IC1, U3, U1) and
    none for its QFN-76 U2, and ZERO zones for tigard -- so a zone-keyed
    diagnosis would stay silent on exactly the fine-pitch parts that drop
    balls. Entombment is computed from the footprint's own pad bounding box
    instead, which works for any package.

    Returns ``[(pad, footprint_ref), ...]``.

    NOTE ON WHAT THIS POPULATION LOOKS LIKE, measured before trusting it: on a
    pre-plane board it is dominated by power and ground. orangecrab_ext_pll
    gives 120 hits of which 118 are GND / P1.1V / P1.35V / P3.3V; ulx3s gives
    305, 141 of them GND / +1V1 / +3V3. Those balls are not wrong -- they
    really do own no copper -- but their FIX is a plane drop, not a re-run of
    the fanout, and `pcb_data.zones` is empty at that point in the chain so the
    pour exemption above cannot tell them apart. Callers that turn this into
    advice must say so: `routing_diagnostics.fanout_dropped_ball_hint` names
    the plane route for a net with `plane_like_pads` or more pads.

    Arguments that are deliberately explicit rather than shared constants:

    * ``reach`` -- how close copper must be to count as attached. This repo
      asks that question at two different tolerances for two different
      questions: 0.05mm for "is there copper AT this pad" (the #472 zone
      exemption, route.py's direct-first ordering) and
      ``max(size)/2 + 0.35`` for "is there copper NEAR it" (net_rescue's #666
      rung). Collapsing them into one constant would be the bug, so the caller
      states which it means.
    * ``min_net_pads`` -- a single-pad net's ball is trivially bare, and
      counting it disabled U6/U7's zones spuriously on ottercast (#472).
    * ``inset`` -- how far past the pitch band a pad must sit to count as
      entombed. Outer-ring bare balls are reachable through the band.

    A pad served by a POUR is not bare: ``pcb_data.zones`` is consulted, which
    the #472 closure this generalises never did -- it built its attachment set
    from segments and vias only, so an interior ball connected solely by a
    plane read as BARE, and the entombment filter selects exactly the region
    where plane-served balls live.
    """
    import math
    from check_connected import point_in_polygon

    want = set()
    for n in (net_ids or ()):
        want.add(n[1] if isinstance(n, (tuple, list)) else n)
    want = {n for n in want
            if n and len(pcb_data.pads_by_net.get(n, [])) >= min_net_pads}
    if not want:
        return []

    attached = {}
    for seg in pcb_data.segments:
        if seg.net_id in want:
            attached.setdefault(seg.net_id, []).append((seg.start_x,
                                                        seg.start_y))
            attached[seg.net_id].append((seg.end_x, seg.end_y))
    for via in pcb_data.vias:
        if via.net_id in want:
            attached.setdefault(via.net_id, []).append((via.x, via.y))
    zones_by_net = {}
    for z in (getattr(pcb_data, 'zones', None) or ()):
        if z.net_id in want and z.polygon:
            zones_by_net.setdefault(z.net_id, []).append(z.polygon)

    out = []
    for fp in pcb_data.footprints.values():
        pads = [p for p in fp.pads if p.net_id is not None]
        if len(pads) < min_package_pads:
            continue
        # Nothing below can report a pad of a net this footprint does not
        # carry, and the pitch sweep is the expensive part -- so ask first.
        # Without this the cost is O(failing nets x whole board): measured
        # 3-5 ms per call on corpus boards, and it scales with FOOTPRINT
        # count, not with the net being asked about.
        if not any(p.net_id in want for p in pads):
            continue
        xs = [p.global_x for p in pads]
        ys = [p.global_y for p in pads]
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        # The band an outer ring occupies, as a pitch: the smallest non-zero
        # centre-to-centre between pads of this footprint.
        #
        # Swept over ALL pads, in x order, with early exit -- not over the
        # first 60 in FILE order, which an earlier draft did. That was
        # measurably wrong: on glasgow_revC U1 (87 pads) the truncated prefix
        # gives 0.5000 where the true minimum is 0.4031, a 24% overestimate
        # that widens `band` and silences the hint on pads it should reach.
        # And it was order-dependent, which a geometric predicate must not be.
        pitch = 0.0
        order = sorted(pads, key=lambda p: (p.global_x, p.global_y))
        for i, a in enumerate(order):
            for b in order[i + 1:]:
                dx = b.global_x - a.global_x
                if pitch and dx >= pitch:
                    break          # x-sorted: no later pad can be closer
                d = math.hypot(dx, a.global_y - b.global_y)
                if d > 1e-6 and (pitch == 0.0 or d < pitch):
                    pitch = d
        band = pitch * 1.1 + inset
        for pad in pads:
            if pad.net_id not in want or (pad.drill or 0) > 0:
                continue      # a barrel already reaches every layer
            if min(pad.global_x - x0, x1 - pad.global_x,
                   pad.global_y - y0, y1 - pad.global_y) <= band:
                continue      # outer ring: reachable through the band
            if any(abs(x - pad.global_x) < reach and abs(y - pad.global_y) < reach
                   for (x, y) in attached.get(pad.net_id, ())):
                continue      # this pass or an earlier one attached copper
            if any(point_in_polygon(pad.global_x, pad.global_y, poly)
                   for poly in zones_by_net.get(pad.net_id, ())):
                continue      # served by a pour, not bare
            out.append((pad, fp.reference))
    return out


def warn_targets_outside_board(pcb_data: PCBData,
                               net_ids: List[Tuple[str, int]],
                               edge_margin: float = 0.0,
                               label: str = "target") -> List[Tuple]:
    """Warn about pads of the nets being routed that sit at/over the board edge.

    A pad whose centre falls outside the board outline is unroutable -- the
    router blocks routing beyond the edge -- and the only symptom is a silent
    exhaustive-search failure (issue #195: a connector footprint hanging off the
    bottom of the board). A pad just inside but within the edge keep-out is
    likely unroutable too. Both are flagged here, before routing, so the cause is
    obvious instead of looking like a router failure.

    Returns the list of (net_name, where, x, y, kind) flagged pads ('outside' or
    'near-edge'); also prints a human-readable warning block when non-empty.
    """
    from art_terminals import EDGE_REF_PREFIX
    bounds = getattr(pcb_data.board_info, 'board_bounds', None)
    if not bounds:
        return []
    outlines = [o for o in (getattr(pcb_data.board_info, 'board_outlines', None) or [])
                if len(o) >= 3]
    if not outlines:
        outline = getattr(pcb_data.board_info, 'board_outline', None)
        outlines = [outline] if outline and len(outline) >= 3 else []
    has_poly = bool(outlines)
    min_x, min_y, max_x, max_y = bounds

    flagged = []
    seen = set()
    for net_name, net_id in net_ids:
        for pad in pcb_data.pads_by_net.get(net_id, []):
            key = (round(pad.global_x, 3), round(pad.global_y, 3), net_id)
            if key in seen:
                continue
            seen.add(key)
            x, y = pad.global_x, pad.global_y
            if has_poly:
                # multi-outline boards (#304): on-board = inside ANY outer ring
                inside = any(_point_in_polygon(x, y, o) for o in outlines)
                dist = (min(_dist_point_to_polygon(x, y, o) for o in outlines)
                        if inside else -1.0)
            else:
                dist = min(x - min_x, max_x - x, y - min_y, max_y - y)
                inside = dist >= 0
            ref = getattr(pad, 'component_ref', '') or ''
            padnum = getattr(pad, 'pad_number', '')
            where = f"{ref}.{padnum}" if ref else f"pad {padnum}"
            if not inside and f'{EDGE_REF_PREFIX}{where}' in pcb_data.footprints:
                continue        # (its copper reaches onto the board, and the run routes to that: art_terminals)
            if not inside:
                # Distinguish pads the router will actually SKIP (clearly
                # outside, issue #291) from pads grazing the outline (kept
                # routable -- castellated / edge-connector pads). Measure to the
                # NEAREST outer ring (multi-outline boards, #304); `outline`
                # (singular) is only bound on the bbox-fallback path, so use the
                # `outlines` list that `has_poly`/`inside` were computed from --
                # referencing `outline` here was an unbound-local crash whenever
                # a pad fell outside a real polygon outline (issue #475).
                out_dist = (min(_dist_point_to_polygon(x, y, o) for o in outlines)
                            if has_poly else -dist)
                kind = 'outside' if out_dist > OFF_BOARD_TOLERANCE else 'near-edge'
                flagged.append((net_name, where, x, y, kind))
            elif edge_margin > 0 and dist < edge_margin:
                flagged.append((net_name, where, x, y, 'near-edge'))

    if flagged:
        print(f"\nWARNING: {len(flagged)} {label} pad(s) at/over the board outline:")
        for net_name, where, x, y, kind in flagged:
            if kind == 'outside':
                print(f"    {net_name} ({where}) at ({x:.2f}, {y:.2f}) is OUTSIDE the board "
                      f"outline -- unreachable, SKIPPED (no copper will be drawn toward it, #291)")
            else:
                print(f"    {net_name} ({where}) at ({x:.2f}, {y:.2f}) is at/near the board "
                      f"edge (inside the edge keep-out) -- may be unroutable")
    return flagged


def filter_already_routed(
    pcb_data: PCBData,
    net_ids: List[Tuple[str, int]],
    config: GridRouteConfig,
    assume_open: Optional[Set[str]] = None,
    fragment_gate: bool = False,
) -> Tuple[List[Tuple[str, int]], List[Tuple[str, str]]]:
    """
    Filter out nets that are already fully connected.

    Uses check_net_connectivity for robust connectivity checking that handles:
    - Track-based connectivity with T-junctions
    - Via connections across layers
    - Zone/plane connectivity
    - Through-hole pads acting as vias

    Args:
        pcb_data: Parsed PCB data
        net_ids: List of (net_name, net_id) tuples
        config: Routing configuration
        assume_open: Net names carrying an exact-fill OPEN verdict (#572):
            the plane-finalize oracle proved these disconnected with KiCad's
            own fill, so the fill-MODEL zone credit below must not skip them
            -- the model accepts pad<->zone kisses the exact fill denies
            (the ~0.10% residual FP class), which false-cleared oracle-punted
            custody nets as "Already fully connected".
        fragment_gate: #578 -- a ZONE-LESS net whose pads grade connected
            but whose copper is multiple strict fragments within one outline
            is NOT already routed: a plain --nets call must route the joins
            (run 6's VCC3V3 sat in 7 KiCad islands while this filter said
            "Already fully connected"). Zone-owning nets keep today's exact
            behavior (their truth channel is the oracle reconciliation and
            route_planes).

    Returns:
        Tuple of (nets_to_route, already_routed) where:
        - nets_to_route: List of (net_name, net_id) needing routing
        - already_routed: List of (net_name, reason) for skipped nets
    """
    from check_connected import (check_net_connectivity,
                                 net_break_within_outlines)

    # Group data by net for quick lookup
    zones_by_net: Dict[int, List] = {}
    for zone in pcb_data.zones:
        if zone.net_id not in zones_by_net:
            zones_by_net[zone.net_id] = []
        zones_by_net[zone.net_id].append(zone)

    segments_by_net: Dict[int, List] = {}
    for seg in pcb_data.segments:
        if seg.net_id not in segments_by_net:
            segments_by_net[seg.net_id] = []
        segments_by_net[seg.net_id].append(seg)

    vias_by_net: Dict[int, List] = {}
    for via in pcb_data.vias:
        if via.net_id not in vias_by_net:
            vias_by_net[via.net_id] = []
        vias_by_net[via.net_id].append(via)

    already_routed = []
    nets_to_route = []

    for net_name, net_id in net_ids:
        if assume_open and net_name in assume_open:
            print(f"  {net_name}: exact-fill verdict OPEN -- bypassing the "
                  f"model-credit already-routed skip (#572)")
            nets_to_route.append((net_name, net_id))
            continue
        net_segments = segments_by_net.get(net_id, [])
        net_vias = vias_by_net.get(net_id, [])
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_zones = zones_by_net.get(net_id, [])

        # Need at least 2 pads to route
        if len(net_pads) < 2:
            already_routed.append((net_name, f"Only {len(net_pads)} pad(s)"))
            continue

        # No segments and no zones means not connected
        if len(net_segments) == 0 and len(net_zones) == 0:
            nets_to_route.append((net_name, net_id))
            continue

        # Use check_net_connectivity for robust connectivity check
        # pcb_data => fill-component-aware zone credit: without it a net
        # whose only "connection" is a pinched pour island graded already-
        # routed and was SKIPPED by every later step (validator parity).
        result = check_net_connectivity(
            net_id, net_segments, net_vias, net_pads, net_zones,
            tolerance=0.02, pcb_data=pcb_data
        )

        # #479 multi-board: a net whose only missing links run BETWEEN board
        # outlines needs no routing -- no copper can ever join them (the
        # board-to-board connector does, at assembly). Grading exempts them
        # (net_break_within_outlines); skipping here keeps the router from
        # burning iterations on impossible edges and reporting phantom fails.
        _broken, _ = net_break_within_outlines(pcb_data, result)
        if not _broken and fragment_gate and not net_zones and net_segments:
            # #578 fragment gate: pads connected != copper whole.
            from check_connected import net_copper_fragments
            frag = net_copper_fragments(net_id, net_segments, net_vias,
                                        net_pads, net_zones,
                                        pcb_data=pcb_data)
            n = _max_fragments_within_one_outline(
                pcb_data, frag['fragment_anchors'])
            # ...but ROUTING only helps when there is live copper to join
            # (#659). Dead copper -- a cluster tied to no pad and no pour --
            # cannot improve connectivity no matter what the router welds to
            # it, and the late orphan sweep deletes it at the end of the run
            # (unless it holds locked or sense-held copper, which is kept).
            # Measured on spartan6_4layer, three such nets cost 448s, 2.0M A*
            # iterations on one link and 28 neighbours pulled in by the rip
            # escalation, fixed NONE of them, and bred three more debris nets.
            #
            # `frag['padless_fragments']` is the WRONG test here and using it
            # broke this gate's own fixture: STRICT pad-less-ness only says
            # the fragment misses the pad's copper, which is exactly what a
            # phantom split looks like -- the net's real route ending a hair
            # short of the pad, the case #578 was built to route. Ask the
            # authoritative graph which copper is dead, drop it, and re-count:
            # only if the REMAINDER is whole is there nothing left to route.
            #
            # A net whose copper is ALL KiCad-locked or sense-held is not a
            # route either (#1261, #1781). Its pads grade connected; the strict
            # fragments are the
            # designer's pinned copper, which no pass may move or remove, so
            # "routing to join them" can only lay new copper beside it, and
            # puts a net the user pinned in front of every rip ladder and
            # stub-switch rung of the run.
            if n > 1 and _all_copper_locked(net_segments, net_vias):
                print(f"  {net_name}: pads grade connected and every segment "
                      f"and via is KiCad-locked or sense-held -- its {n} "
                      f"strict fragment(s) "
                      f"are pinned copper, not a route to finish (#1261)")
                n = 1
            if n > 1:
                from check_connected import net_dead_copper, dead_copper_fate
                _dead_s, _dead_v = net_dead_copper(
                    pcb_data, net_id, net_segments, net_vias, net_pads,
                    net_zones)
                if _dead_s or _dead_v:
                    _ds_ids = {id(s) for s in _dead_s}
                    _dv_ids = {id(v) for v in _dead_v}
                    _frag2 = net_copper_fragments(
                        net_id,
                        [s for s in net_segments if id(s) not in _ds_ids],
                        [v for v in net_vias if id(v) not in _dv_ids],
                        net_pads, net_zones, pcb_data=pcb_data)
                    _n2 = _max_fragments_within_one_outline(
                        pcb_data, _frag2['fragment_anchors'])
                    if _n2 <= 1:
                        print(f"  {net_name}: pads grade connected and every "
                              f"extra fragment is DEAD copper "
                              f"({len(_dead_s)} segment(s), {len(_dead_v)} "
                              f"via(s) tied to no pad or pour) -- not a route "
                              f"(#659); "
                              f"{dead_copper_fate(_dead_s, _dead_v)}")
                        n = _n2
            if n > 1:
                print(f"  {net_name}: pads grade connected, but its copper "
                      f"is {n} separate track fragment(s)"
                      + (f" ({frag['padless_fragments']} pad-less)"
                         if frag['padless_fragments'] else "")
                      + " -- routing to join them")
                nets_to_route.append((net_name, net_id))
                continue
        if not _broken:
            already_routed.append(
                (net_name, "Already fully connected" if result['connected']
                 else "Connected within each board outline"))
        else:
            nets_to_route.append((net_name, net_id))

    if already_routed:
        # Summarize by reason. This list is usually most of the board (a
        # 158-net run skipped 82) and carries only a handful of distinct
        # reasons, so the roster pushed the actual run configuration off the
        # top of the log while telling the reader nothing per line.
        by_reason: Dict[str, List[str]] = {}
        for net_name, reason in already_routed:
            by_reason.setdefault(reason, []).append(net_name)
        # Reason strings are reproduced VERBATIM (not lowercased to read as
        # prose): they are the vocabulary other readers grep these logs for.
        if len(by_reason) == 1:
            breakdown = next(iter(by_reason))
        else:
            breakdown = ", ".join(f"{len(names)} x {reason}"
                                  for reason, names in sorted(by_reason.items()))
        print(f"\nSkipping {len(already_routed)} already-routed net(s): {breakdown}")
        if getattr(config, 'verbose', False):
            for net_name, reason in already_routed:
                print(f"  {net_name}: {reason}")

    return nets_to_route, already_routed


def _all_copper_locked(segments, vias) -> bool:
    """True when a net has copper and every track and via of it is
    immutable: KiCad-locked, or held by a `sense:` group (#1279), which no
    pass may move or remove either (is_immutable_copper; graphics are not
    the net's track copper)."""
    from kicad_parser import is_immutable_copper
    items = [s for s in segments if not getattr(s, 'graphic', False)]
    items += list(vias)
    return bool(items) and all(is_immutable_copper(x) for x in items)


def _max_fragments_within_one_outline(pcb_data, anchors):
    """How many strict fragments share a single board outline (#479 parity:
    fragments split only ACROSS outlines are not joinable by copper)."""
    outlines = getattr(pcb_data.board_info, 'board_outlines', None) or []
    if len(outlines) <= 1:
        return len(anchors)
    from check_connected import point_in_polygon
    counts: Dict[int, int] = {}
    for (x, y) in anchors:
        for i, poly in enumerate(outlines):
            if point_in_polygon(x, y, poly):
                counts[i] = counts.get(i, 0) + 1
                break
    return max(counts.values()) if counts else len(anchors)


def run_length_matching(
    routed_results: Dict[int, Dict],
    length_match_groups: List[List[str]],
    config: GridRouteConfig,
    pcb_data: PCBData,
    scope_net_ids: Optional[Set[int]] = None,
    report: Optional[Dict] = None,
) -> Dict[str, Dict]:
    """
    Apply length or time matching to all configured groups.

    If config.time_matching is True, matches propagation time instead of length,
    accounting for different signal speeds on different layers.

    Args:
        routed_results: Dict of net_id -> routing result
        length_match_groups: List of pattern groups to match
        config: Routing configuration
        pcb_data: Parsed PCB data
        scope_net_ids: the nets THIS call was asked to route (its --nets,
            resolved before the already-connected filter). An `auto` group is
            formed from these only (#1247): routed_results also holds every
            pre-existing net the run registered as a rip candidate
            (is_existing_route), and feeding those to the name grouper let
            /power/*, JTAG and SD nets join -- and get meandered and recorded
            as protected. A member the call names that an earlier step routed
            still joins, measured from the board (#489 section 7). None: every
            result that is not an is_existing_route registration.
            Named-pattern groups are unchanged: they match every result.
        report: when given, receives 'groups' -- one record per group formed,
            {'name', 'source': 'auto'|'patterns', 'members'[, 'patterns']} --
            and, when `auto` ran, 'auto' -- what the grouper left out and why
            (the same lists it prints). Both fronts carry it in JSON_SUMMARY.

    Returns:
        Updated net_name_to_result mapping
    """
    # Select matching function based on config
    if config.time_matching:
        matching_func = apply_time_matching_to_group
        print("\n" + "=" * 60)
        print("Time matching (propagation delay)")
        print("=" * 60)
    else:
        matching_func = apply_length_matching_to_group
        print("\n" + "=" * 60)
        print("Length matching")
        print("=" * 60)

    # Build net_name -> result mapping
    net_name_to_result = {}
    for net_id, result in routed_results.items():
        if net_id in pcb_data.nets:
            net_name = pcb_data.nets[net_id].name
            net_name_to_result[net_name] = result

    all_routed_names = list(net_name_to_result.keys())
    # #1391: a named-pattern group also takes the board's own copper -- a member
    # an earlier step routed and left protected is not in this run's results
    # (protected nets are never registered as rip candidates), yet it belongs to
    # the group and sets its target. The group matcher measures it from the
    # board (`_seed_group_members_from_board`).
    _have = set(all_routed_names)
    _board_copper_names = []
    _with_copper = ({s.net_id for s in pcb_data.segments}
                    | {v.net_id for v in pcb_data.vias})
    for _nid in _with_copper:
        _n = pcb_data.nets.get(_nid)
        if _n is not None and _n.name and _n.name not in _have:
            _board_copper_names.append(_n.name)
    _board_copper_names.sort()
    # #1247: the `auto` grouper's input is this call's scope, never the
    # pre-existing nets registered as rip candidates.
    auto_input_names = []
    for net_id, result in routed_results.items():
        if net_id not in pcb_data.nets:
            continue
        if scope_net_ids is not None:
            if net_id not in scope_net_ids:
                continue
        elif result and result.get('is_existing_route'):
            continue
        auto_input_names.append(pcb_data.nets[net_id].name)
    board_net_names = [n.name for n in pcb_data.nets.values() if n.name]
    formed_groups: List[Dict] = []

    # Track all segments/vias from previously processed groups
    all_processed_segments = []
    all_processed_vias = []

    for group in length_match_groups:
        # Handle "auto" for DDR4 grouping
        if len(group) == 1 and group[0].lower() == 'auto':
            _auto_report: Dict = {}
            auto_groups = auto_group_ddr4_nets(
                auto_input_names, context_names=board_net_names,
                report=_auto_report)
            for _key, _members in _auto_report.get('groups', {}).items():
                formed_groups.append({'name': _key, 'source': 'auto',
                                      'members': sorted(_members)})
            if report is not None:
                report['auto'] = {
                    'scope_nets': len(auto_input_names),
                    'interfaces': _auto_report.get('interfaces', {}),
                    'channels': _auto_report.get('channels', {}),
                    'lane_undeterminable': sorted(
                        _auto_report.get('lane_undeterminable', [])),
                    'no_group_token': sorted(
                        _auto_report.get('no_group_token', [])),
                    'not_dram_interface': sorted(
                        _auto_report.get('not_dram_interface', [])),
                    'variants': _auto_report.get('variants', {}),
                }
            for auto_group in auto_groups:
                if len(auto_group) >= 2:
                    net_name_to_result = matching_func(
                        net_name_to_result, auto_group, config, pcb_data,
                        all_processed_segments, all_processed_vias
                    )
                    # Collect segments/vias from this group for subsequent groups
                    for net_name in auto_group:
                        if net_name in net_name_to_result:
                            result = net_name_to_result[net_name]
                            if result.get('new_segments'):
                                all_processed_segments.extend(result['new_segments'])
                            if result.get('new_vias'):
                                all_processed_vias.extend(result['new_vias'])
        else:
            # Find nets matching the patterns in this group
            matching_nets = find_nets_matching_patterns(
                all_routed_names + _board_copper_names, group)
            formed_groups.append({'name': ' '.join(group), 'source': 'patterns',
                                  'patterns': list(group),
                                  'members': sorted(matching_nets)})
            if len(matching_nets) >= 2:
                match_type = "Time match" if config.time_matching else "Length match"
                print(f"\n{match_type} group: {group}")
                print(f"  Matched nets: {matching_nets}")
                net_name_to_result = matching_func(
                    net_name_to_result, matching_nets, config, pcb_data,
                    all_processed_segments, all_processed_vias
                )
                # Collect segments/vias from this group for subsequent groups
                for net_name in matching_nets:
                    if net_name in net_name_to_result:
                        result = net_name_to_result[net_name]
                        if result.get('new_segments'):
                            all_processed_segments.extend(result['new_segments'])
                        if result.get('new_vias'):
                            all_processed_vias.extend(result['new_vias'])

    # #444: Phase 3 runs after this pass, and its seam re-ask must never
    # re-ask a member -- the meanders are the route. It reads the members
    # the groups were FORMED with (the same lists as JSON_SUMMARY's
    # length_match_groups), never the patterns: an `auto` group has none
    # that names its members (#1247).
    try:
        config._length_matched_names = (
            frozenset(getattr(config, '_length_matched_names', None) or ())
            | {n for g in formed_groups for n in g['members']})
    except AttributeError:
        pass
    if report is not None:
        # #1391: each member's verdict (matched / over_target / unmatched /
        # unmeanderable / unmatched_board_copper, with the shortfall and the
        # .kicad_dru window it was graded against).
        _status = getattr(config, '_length_match_status', None) or {}
        for g in formed_groups:
            _ms = {m: _status[m] for m in g['members'] if m in _status}
            if _ms:
                g['member_status'] = _ms
        report['groups'] = formed_groups
    return net_name_to_result


def regrade_late_group_members(
    report: Dict,
    length_match_groups: List[List[str]],
    routed_results: Dict[int, Dict],
    config: GridRouteConfig,
    pcb_data: PCBData,
    scope_net_ids: Optional[Set[int]] = None,
    recovered_by: Optional[Dict[str, str]] = None,
) -> List[Dict]:
    """#1801: route.py matches its length groups ONCE, before the phases that
    recover nets its main loop failed (own-requirement retry, rescue,
    terminal escalation). A member one of them routed was not routed when
    the groups formed, so it was in no group, unmatched and unnamed.

    Form every configured group again from the run's results now -- the same
    inputs as `run_length_matching` (a pattern group's matches among routed
    and board-copper nets, the `auto` grouper over the call's scope) -- and
    for each group that gained a member whose copper now connects its pads,
    match it when that is safe (#1828, `rematch_late_member`: one late 2-pad
    member, and no member the first pass finished is lengthened -- the
    record then carries `rematched`, and the caller must sync pcb_data with
    the meandered results); otherwise grade every member from the board
    (`grade_late_group_members`), changing no copper and noting no
    protection, and record why in `not_rematched`. Either way the late ones join `members`, and one line names
    them, the phase that routed each (`recovered_by`, name -> phase) and the
    verdict. Updates `report['groups']` in place; returns the records it
    changed."""
    from length_matching import (grade_late_group_members, _board_net_connected,
                                 rematch_late_member, LATE_MEMBER_REASON)
    records = report.get('groups')
    if records is None:
        return []
    recovered_by = recovered_by or {}
    nets = pcb_data.nets
    names_now = [nets[nid].name for nid in routed_results
                 if nid in nets and nets[nid].name]
    have = set(names_now)
    with_copper = ({s.net_id for s in pcb_data.segments}
                   | {v.net_id for v in pcb_data.vias})
    board_names = sorted(nets[nid].name for nid in with_copper
                         if nid in nets and nets[nid].name
                         and nets[nid].name not in have)
    nid_of = {n.name: i for i, n in nets.items() if n.name}

    def routed_now(name):
        nid = nid_of.get(name)
        r = routed_results.get(nid)
        if r is None or r.get('failed') or r.get('is_existing_route'):
            return False
        return _board_net_connected(
            pcb_data, nid, [s for s in pcb_data.segments if s.net_id == nid],
            [v for v in pcb_data.vias if v.net_id == nid])

    current = []          # (name, source, patterns, members now)
    for group in length_match_groups:
        if len(group) == 1 and group[0].lower() == 'auto':
            auto_in = [nets[nid].name for nid, r in routed_results.items()
                       if nid in nets and nets[nid].name
                       and (nid in scope_net_ids if scope_net_ids is not None
                            else not (r and r.get('is_existing_route')))]
            _rep: Dict = {}
            auto_group_ddr4_nets(auto_in, context_names=[
                n.name for n in nets.values() if n.name], report=_rep)
            for key, members in _rep.get('groups', {}).items():
                current.append((key, 'auto', None, set(members)))
        else:
            current.append((' '.join(group), 'patterns', list(group),
                            set(find_nets_matching_patterns(
                                names_now + board_names, group))))
    by_name = {(g['name'], g['source']): g for g in records}
    changed = []
    laid: List = []       # meanders re-matched groups lay before the sync
    for name, source, patterns, members in current:
        rec = by_name.get((name, source))
        before = set(rec['members']) if rec else set()
        late = {m: recovered_by.get(m, 'a late phase')
                for m in sorted(members - before) if routed_now(m)}
        if not late:
            continue
        if rec is None:
            rec = {'name': name, 'source': source, 'members': []}
            if patterns is not None:
                rec['patterns'] = patterns
            records.append(rec)
        # #1828: one late 2-pad member the group takes without lengthening a
        # member the first pass finished is matched now; anything else is
        # graded and named as it stands (#1801).
        why_not = rematch_late_member(rec, late, routed_results, config,
                                      pcb_data, laid=laid)
        if not why_not:
            changed.append(rec)
            ms = rec['member_status']
            ok = all((ms.get(m) or {}).get('status') == 'matched'
                     for m in rec['members'])
            print(f"  Length match group '{name}': "
                  + ', '.join(f"{m} {ms[m]['length_mm']:.2f}mm"
                              for m in rec['members'] if m in ms)
                  + (" -- all within tolerance" if ok else " -- NOT matched"))
            continue
        ok = grade_late_group_members(rec, late, config, pcb_data)
        rec['not_rematched'] = why_not
        changed.append(rec)
        ms = rec.get('member_status') or {}
        lens = ', '.join(f"{m} {ms[m]['length_mm']:.2f}mm" for m in rec['members']
                         if m in ms and 'length_mm' in ms[m])
        tgt = next((r['target_mm'] for r in ms.values() if 'target_mm' in r), None)
        print(f"  Length match group '{name}': "
              + ', '.join(f"{m} (routed by {p})" for m, p in late.items())
              + f" joined it after matching ran, so it was not matched (#1801; "
              + f"{why_not}). "
              + (f"Graded from the board against target {tgt:.2f}mm: " if tgt
                 is not None else "Lengths: ")
              + lens + (" -- all within tolerance" if ok else
                        f" -- NOT matched ({LATE_MEMBER_REASON})"))
    return changed


def sync_pcb_data_segments(
    pcb_data: PCBData,
    routed_results: Dict[int, Dict],
    original_segment_ids: Set[int],
    state=None,
    config: GridRouteConfig = None,
    original_via_ids: Set[int] = None
) -> None:
    """
    Sync routed copper back to pcb_data and update the obstacle cache.

    Preserves original copper (from the input file) and replaces only the
    routed copper, for BOTH segments and vias (#874).

    Vias matter here for the same reason segments do, and the asymmetry was a
    real bug: the output is written from "input file text + the RESULTS", never
    from ``pcb_data.vias``, so the two lists say different things about the same
    board the moment a result's via list is rebuilt after it was committed --
    which ``apply_meanders_to_diff_pair`` does on every meandered coupled pair,
    replacing ``new_vias`` wholesale with fresh objects. That leaves

      * a result via absent from ``pcb_data`` -- SHIPPED copper that no obstacle
        map can see, so the Phase 3 taps routed immediately after this call
        drive straight through a barrel that is on the board (measured on
        ddr5_testbed: one VDDQ via at (139.300, 89.200), present in the written
        output and missing from ``pcb_data`` at the sync point); and
      * a superseded via still in ``pcb_data`` -- a phantom that BLOCKS the map
        at a place no copper will be written.

    Both are the under/over-block class #806 fixed for the diff-pair loop. The
    removal keeps anything an input-file original OR referenced by any current
    result, so it can only drop genuinely superseded barrels; measured over
    ddr5_testbed and orangecrab that population is 0 except where a meander
    rebuild actually happened.

    Args:
        pcb_data: Parsed PCB data (modified in place)
        routed_results: Dict of net_id -> routing result
        original_segment_ids: Set of id() for original segments to preserve
        state: Optional RoutingState for cache updates
        config: Optional config for cache recomputation
        original_via_ids: Set of id() for vias to preserve. Omit it and
            the via half is skipped entirely -- callers that hold no via
            keep-alive cannot tell an input-file barrel from a superseded one,
            and guessing would strip real copper off the map. It is "vias the
            writer will emit that no result carries", not literally "vias from
            the input file": both callers union in the run's STUB LAYER-SWAP
            vias, which ship through output_writer's own all_swap_vias channel
            and appear in no result's new_vias. Leave them out and this call
            deletes shipped copper from pcb_data -- measured on ecp5_mini,
            where the dead-end sweep immediately after it then read two hybrid
            pairs' legs as unsupported and trimmed them off the board.
    """
    if not routed_results:
        return

    # Rebuilds the copper lists in place (no add/remove_route): invalidate
    # what was cached against the old ones.
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb_data)
    routed_net_ids_set = set(routed_results.keys())
    seg_count_before = len(pcb_data.segments)

    # Remove only ROUTED segments (not original stubs) for routed nets
    _old_segments = pcb_data.segments
    pcb_data.segments = [s for s in pcb_data.segments
                         if s.net_id not in routed_net_ids_set or id(s) in original_segment_ids]
    seg_count_after_remove = len(pcb_data.segments)

    # Add current (possibly meandered) segments. Never add an OBJECT that is
    # already present: if a stale/aliased id survived the removal filter (id()
    # of a garbage-collected original recycled onto a new segment), appending
    # it again would put the same object in the list twice -- duplicate graph
    # nodes then defeat the cleanup passes' connectivity gates (#195).
    present = set(id(s) for s in pcb_data.segments)
    total_added = 0
    for net_id, result in routed_results.items():
        for seg in result.get('new_segments', []):
            if id(seg) in present:
                continue
            present.add(id(seg))
            pcb_data.segments.append(seg)
            total_added += 1
    print(f"\nSync pcb_data: {seg_count_before} -> {seg_count_after_remove} (kept stubs) -> {len(pcb_data.segments)} (after adding {total_added})")
    # #466: the meanders moved copper the plane-fragility field has carved;
    # refresh the windows of what left and what arrived.
    if config is not None:
        from plane_fragility import fragility_on_copper_change
        _kept = set(id(s) for s in pcb_data.segments)
        _moved = ([s for s in _old_segments if id(s) not in _kept]
                  + [s for s in pcb_data.segments if s.net_id in routed_net_ids_set
                     and id(s) not in original_segment_ids])
        fragility_on_copper_change(config, pcb_data, _moved, [])
        # The meandered nets' track-proximity fields follow their copper.
        _tpc = getattr(state, 'track_proximity_cache', None) if state else None
        _lm = getattr(state, 'layer_map', None) if state else None
        if _tpc is not None and _lm is not None:
            from obstacle_costs import compute_track_proximity_for_net
            for _nid in routed_results:
                if _nid in _tpc:
                    _tpc[_nid] = compute_track_proximity_for_net(
                        pcb_data, _nid, config, _lm)

    # Same reconciliation for VIAS (#874). Identity, not geometry: two distinct
    # objects at one point are two real barrels, and the writer holds each once.
    touched_net_ids = set(routed_net_ids_set)
    if original_via_ids is not None:
        result_via_ids = set()
        for result in routed_results.values():
            for via in result.get('new_vias', []):
                result_via_ids.add(id(via))
        via_count_before = len(pcb_data.vias)
        pcb_data.vias = [v for v in pcb_data.vias
                         if v.net_id not in routed_net_ids_set
                         or id(v) in original_via_ids
                         or id(v) in result_via_ids]
        via_count_after_remove = len(pcb_data.vias)
        present_vias = set(id(v) for v in pcb_data.vias)
        vias_added = 0
        for result in routed_results.values():
            for via in result.get('new_vias', []):
                if id(via) in present_vias:
                    continue
                present_vias.add(id(via))
                pcb_data.vias.append(via)
                # A pair result carries its partner's and its GND vias too, so
                # the net a via lands on is not always a key of routed_results.
                touched_net_ids.add(via.net_id)
                vias_added += 1
        if via_count_before != via_count_after_remove or vias_added:
            print(f"Sync pcb_data vias: {via_count_before} -> "
                  f"{via_count_after_remove} (kept originals) -> "
                  f"{len(pcb_data.vias)} (after adding {vias_added})")

    # Sync working_obstacles with the updated pcb_data
    if state is not None and config is not None:
        if state.working_obstacles is not None and state.net_obstacles_cache is not None:
            # A net the cache never held keeps its copper in the BASE map, so
            # computing a cache for it here and ADDING it would stamp that net
            # twice (#874: the pair results carry GND barrels). Refresh only
            # what is already cached, plus the routed nets as before.
            for net_id in sorted(routed_net_ids_set
                                 | (touched_net_ids & set(state.net_obstacles_cache))):
                # Remove old cache from working
                if net_id in state.net_obstacles_cache:
                    remove_net_obstacles_from_cache(state.working_obstacles, state.net_obstacles_cache[net_id])
                # Recompute cache from current pcb_data
                state.net_obstacles_cache[net_id] = precompute_net_obstacles(pcb_data, net_id, config)
                # Add new cache to working
                add_net_obstacles_from_cache(state.working_obstacles, state.net_obstacles_cache[net_id])


def get_common_config_kwargs(
    track_width: float,
    clearance: float,
    via_size: float,
    via_drill: float,
    grid_step: float,
    via_cost: int,
    layers: List[str],
    max_iterations: int,
    max_probe_iterations: int,
    heuristic_weight: float,
    turn_cost: int,
    direction_preference_cost: int,
    proximity_heuristic_factor: float,
    bga_exclusion_zones: List,
    stub_proximity_radius: float,
    stub_proximity_cost: float,
    via_proximity_cost: float,
    bga_proximity_radius: float,
    bga_proximity_cost: float,
    track_proximity_distance: float,
    track_proximity_cost: float,
    debug_lines: bool,
    verbose: bool,
    max_rip_up_count: int,
    crossing_penalty: float,
    crossing_layer_check: bool,
    routing_clearance_margin: float,
    hole_to_hole_clearance: float,
    board_edge_clearance: float,
    vertical_attraction_radius: float,
    vertical_attraction_cost: float,
    ripped_route_avoidance_radius: float,
    ripped_route_avoidance_cost: float,
    length_match_groups: Optional[List[List[str]]],
    length_match_tolerance: float,
    meander_amplitude: float,
    time_matching: bool,
    time_match_tolerance: float,
    debug_memory: bool,
    layer_costs: Optional[List[float]] = None,
    meander_spacing: float = 2.0,
    guide_corridor_enabled: bool = False,
    guide_corridor_layer: str = "User.1",
    guide_corridor_spacing: float = 0.0,
    keepout_enabled: bool = False,
    keepout_layer: str = "User.2",
    ripup_abandon_metric: str = 'stranded',
    ripup_blocker_select: str = 'count',
) -> Dict:
    """
    Build config kwargs dict from common parameters.

    Returns a dict that can be passed to GridRouteConfig constructor,
    with additional diff-pair or single-ended specific kwargs added by caller.
    """
    return dict(
        track_width=track_width,
        clearance=clearance,
        via_size=via_size,
        via_drill=via_drill,
        grid_step=grid_step,
        via_cost=via_cost,
        layers=layers,
        max_iterations=max_iterations,
        max_probe_iterations=max_probe_iterations,
        heuristic_weight=heuristic_weight,
        turn_cost=turn_cost,
        direction_preference_cost=direction_preference_cost,
        guide_corridor_enabled=guide_corridor_enabled,
        guide_corridor_layer=guide_corridor_layer,
        guide_corridor_spacing=guide_corridor_spacing,
        keepout_enabled=keepout_enabled,
        keepout_layer=keepout_layer,
        proximity_heuristic_factor=proximity_heuristic_factor,
        bga_exclusion_zones=bga_exclusion_zones,
        stub_proximity_radius=stub_proximity_radius,
        stub_proximity_cost=stub_proximity_cost,
        via_proximity_cost=via_proximity_cost,
        bga_proximity_radius=bga_proximity_radius,
        bga_proximity_cost=bga_proximity_cost,
        track_proximity_distance=track_proximity_distance,
        track_proximity_cost=track_proximity_cost,
        debug_lines=debug_lines,
        verbose=verbose,
        max_rip_up_count=max_rip_up_count,
        ripup_blocker_select=ripup_blocker_select,
        ripup_abandon_metric=ripup_abandon_metric,
        target_swap_crossing_penalty=crossing_penalty,
        crossing_layer_check=crossing_layer_check,
        routing_clearance_margin=routing_clearance_margin,
        hole_to_hole_clearance=hole_to_hole_clearance,
        board_edge_clearance=board_edge_clearance,
        vertical_attraction_radius=vertical_attraction_radius,
        vertical_attraction_cost=vertical_attraction_cost,
        ripped_route_avoidance_radius=ripped_route_avoidance_radius,
        ripped_route_avoidance_cost=ripped_route_avoidance_cost,
        length_match_groups=length_match_groups,
        length_match_tolerance=length_match_tolerance,
        meander_amplitude=meander_amplitude,
        meander_spacing=meander_spacing,
        time_matching=time_matching,
        time_match_tolerance=time_match_tolerance,
        debug_memory=debug_memory,
        layer_costs=layer_costs,
    )
