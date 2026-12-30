"""
Routing context helpers for PCB routing.

This module provides helper functions for common routing operations
like building obstacle maps and recording route results.
"""
from __future__ import annotations

from collections import OrderedDict, defaultdict
from operator import attrgetter
from typing import List, Set, Dict, Optional, Tuple, TYPE_CHECKING
import contextlib
import math
import env_knobs
import numpy as np
from routing_config import GridCoord, GridRouteConfig
from obstacle_map import (
    add_net_stubs_as_obstacles, add_net_vias_as_obstacles, add_net_pads_as_obstacles,
    add_same_net_via_clearance, add_same_net_pad_drill_via_clearance,
    get_same_net_through_hole_positions
)
from obstacle_costs import (
    add_stub_proximity_costs, apply_stub_proximity,
    merge_track_proximity_costs,
    add_cross_layer_tracks, compute_track_proximity_for_net
)
from obstacle_cache import (
    NetObstacleData, add_net_obstacles_from_cache, open_overlaid_cells, overlaid_cells,
    remove_net_obstacles_from_cache
)
from connectivity import get_stub_endpoints
from net_queries import get_chip_pad_positions, return_net_ids
from pcb_modification import add_route_to_pcb_data


def _add_free_via_positions(obstacles, pcb_data, net_ids: List[int], config):
    """Add through-hole pads as free via positions (zero-cost layer change).

    Args:
        obstacles: GridObstacleMap to add free via positions to
        pcb_data: PCB data with pads_by_net
        net_ids: List of net IDs to add through-hole positions for
        config: Routing config with grid_step

    Returns the (N, 3) [gx, gy, layer] cells it BLOCKED on `obstacles` (see the
    blind/micro via note below); a caller that keeps its map past this route
    removes them again (prepare/restore_obstacles_inplace do).
    """
    from geometry_utils import via_on_layer
    from obstacle_map import via_stops_short
    coord = GridCoord(config.grid_step)
    free_via_positions = []
    full_cells = set()
    for net_id in net_ids:
        for pad in pcb_data.pads_by_net.get(net_id, []):
            if pad.drill and pad.drill > 0:
                gx, gy = coord.to_grid(pad.global_x, pad.global_y)
                free_via_positions.append((gx, gy))
                full_cells.add((gx, gy))
    # Every EXISTING same-net via (fanout via-in-pad, a prior route's via, or a
    # board via) is a reusable zero-cost layer transition, so the router reuses it
    # instead of dropping its own beside it. The emitted layer-change via at such a
    # position must be REUSED, not added (see via dedup at route conversion).
    net_id_set = set(net_ids)
    partial = []
    for v in pcb_data.vias:
        if v.net_id in net_id_set:
            cell = coord.to_grid(v.x, v.y)
            free_via_positions.append(cell)
            if via_stops_short(v, pcb_data):
                partial.append((cell, v))
            else:
                full_cells.add(cell)
    if free_via_positions:
        obstacles.add_free_vias_batch(free_via_positions)
    # A blind/micro via is free only BETWEEN the layers it spans (found
    # reviewing #1268). The Rust free via is one cell on every layer, so the
    # cell is closed on the layers the via never reaches: a layer change there
    # can then only land on its span, and the route rides an F.Cu->In1.Cu
    # microvia to In1.Cu but drills its own via to reach B.Cu. Not where a
    # plated hole or a full via of the net already joins every layer.
    rows = [(cell[0], cell[1], li) for cell, v in partial if cell not in full_cells
            for li, name in enumerate(config.layers)
            if not via_on_layer(v, name)]
    if not rows:
        return np.empty((0, 3), dtype=np.int32)
    cells = np.asarray(rows, dtype=np.int32)
    obstacles.add_blocked_cells_batch(cells)
    return cells


def filter_ripped_ghosts(ghost_dict, config: GridRouteConfig, routed_net_ids=None,
                         own_net_ids=()):
    """C1 filter for ripped-route ghost dicts (layer costs OR via positions).

    A ghost RESERVES a ripped net's former corridor for its reroute (the
    feature's own statement, 1841cf9c: "encourages the current route to avoid
    that area, increasing the chance the ripped net can be successfully
    re-routed later"). So the net(s) being routed (`own_net_ids`) never pay
    their own ghost: charging a victim's reroute for the corridor reserved for
    it pushed it OFF that corridor, the opposite of the reservation, and no
    builder excluded it until now.

    Nets that have ROUTED again since being ripped are skipped (soft-knobs
    review C1): once the net has real copper down, the reserved corridor is
    either re-occupied (the real obstacles suffice) or empty and useful, and
    the ghost would repel every remaining net from it for the rest of the run.
    Returns {} when the avoidance feature is off. Both composition entry
    points (merge_track_proximity_costs for the layer ghosts,
    apply_stub_proximity for the via ghosts) require pre-filtered dicts so
    each source is counted exactly once.
    """
    if not ghost_dict or config.ripped_route_avoidance_cost <= 0:
        return {}
    done = set(routed_net_ids or ()) | set(own_net_ids or ())
    return {nid: v for nid, v in ghost_dict.items()
            if nid not in done and v is not None and len(v) > 0}


def _prices(rows) -> bool:
    """A cache entry that puts at least one cost row on the map."""
    return rows is not None and len(rows) > 0


# (id of the run's cache, the keys a derived view drops) -> (that cache, the
# view last handed out). See _per_net_cost_sources.
_DERIVED_SOURCES: "OrderedDict[tuple, tuple]" = OrderedDict()
_DERIVED_SOURCES_MAX = 64


def _per_net_cost_sources(track_proximity_cache, net_ids):
    """The track_proximity_cache entries the net(s) being routed are priced
    with: all of them but their own pours' plane-fragility rows (a same-net
    track joins its plane, it cannot cut it) and their own track-proximity
    entry (a multipoint net's Phase 3 taps were pushed off its own main
    route).

    The merge memo (SUM mode) is keyed on this dict's identity, so a view equal to the
    one handed out last time for the same drop (same keys, same arrays) is
    THAT object again: a fresh dict per prepare would never hit the memo, and
    each miss would pin another stacked copy of every source. The same dict
    as the cache when nothing is dropped."""
    from plane_fragility import without_own_fragility
    cache = without_own_fragility(track_proximity_cache, net_ids)
    # Only entries that price something: at the default track proximity cost
    # 0 every routed net holds an EMPTY array, and dropping it would build a
    # new dict (a memo miss and one more pinned stack) for nothing.
    drop = {n for n in set(net_ids) if _prices(cache.get(n))}
    if drop:
        cache = {k: v for k, v in cache.items() if k not in drop}
    if cache is track_proximity_cache or not env_knobs.PROXIMITY_SUM:
        return cache                    # (no memo to hit: kept, 64 of these held the prices of as many runs before)
    key = (id(track_proximity_cache),
           tuple(sorted(repr(k) for k in track_proximity_cache if k not in cache)))
    prev = _DERIVED_SOURCES.get(key)
    if (prev is not None and prev[0] is track_proximity_cache
            and prev[1].keys() == cache.keys()
            and all(prev[1][k] is v for k, v in cache.items())):
        _DERIVED_SOURCES.move_to_end(key)
        return prev[1]
    # The entry holds the cache, so its id cannot be reused while it is live.
    _DERIVED_SOURCES[key] = (track_proximity_cache, cache)
    while len(_DERIVED_SOURCES) > _DERIVED_SOURCES_MAX:
        _DERIVED_SOURCES.popitem(last=False)
    return cache


def _stub_proximity_source_ids(config, pcb_data, all_unrouted_net_ids,
                               routed_net_ids, exclude):
    """Nets whose stub free ends and unescaped chip pads repel the net(s)
    being routed (`exclude`).

    Every unrouted net, as before, plus two the batch-start list misses:
    - a multipoint net whose Phase 1 main route is in but whose taps Phase 3
      has not routed yet -- it joins routed_net_ids after Phase 1, which used
      to strip its unconnected tap pads of escape protection for the rest of
      Phase 1 and all of Phase 3 (`config._pending_multipoint`, the run's
      pending dict, less `config._multipoint_taps_done`: the pending dict
      keeps a net after its taps are done, because the Phase 3 reroute of a
      ripped net reads it);
    - a pre-existing net ripped this run and not yet back
      (`pcb_data._preexisting_rips`): its pads are bare again, but it was
      routed when the list was made."""
    routed = set(routed_net_ids)
    done = getattr(config, '_multipoint_taps_done', None) or ()
    pending = {n for n in (getattr(config, '_pending_multipoint', None) or {})
               if n not in done}
    ripped = getattr(pcb_data, '_preexisting_rips', None) or {}
    ids = list(all_unrouted_net_ids)
    if ripped:
        listed = set(ids)
        ids += [n for n in ripped if n not in listed]
    return [n for n in ids
            if n not in exclude and (n not in routed or n in pending)]


# Run state a batch hangs on its config for the builders to read.
# dataclasses.replace() copies only the dataclass fields, so a clone routing
# through a builder carries these over (carry_run_state).
_RUN_STATE_ATTRS = ('_pending_multipoint', '_multipoint_taps_done',
                    '_fragility_field', '_length_matched_names')


def carry_run_state(src, dst):
    """`dst` (a dataclasses.replace clone of `src` at the same grid) with the
    run state `src` carries: the pending multipoint taps the stub-proximity
    sources read, the live plane-fragility field its commits refresh, and
    the length-matched members Phase 3's seam re-ask must leave alone."""
    for a in _RUN_STATE_ATTRS:
        if hasattr(src, a):
            setattr(dst, a, getattr(src, a))
    return dst


def _relocation_plane_ids(pcb_data, skip):
    """Plane nets armed for tap relocation (#424): left out of the base map and
    of routed_net_ids, so a builder that starts from the base must stamp them
    itself or a casualty re-route lays copper straight through their vias."""
    skip = set(skip)
    return [n for n in getattr(pcb_data, '_tap_relocation_plane_ids', ()) or ()
            if n not in skip]


# What `_with_routed` laid last on the two maps a pair is routed on, its centreline's and its legs': by the map's identity, the config's content (a
# pair with sizes of its own has a config of its own each time) and the extra clearance -> (map and config, {net: its copper as it was laid},
# {source of cost: its rows}, the map with them on it)
_LAID: "OrderedDict[tuple, tuple]" = OrderedDict()
_LAID_MAX = 2
_TRACK_AT = attrgetter('start_x', 'start_y', 'end_x', 'end_y', 'width', 'layer', 'graphic')
_VIA_AT = attrgetter('x', 'y', 'size', 'drill', 'via_type')


def _copper_of(pcb_data, config, nets, grounds=()):
    """({net: its tracks on the board}, {net: its vias, of the GROUNDS too}), as the maps read the board (a step with vias of a span its view)"""
    if getattr(config, 'via_span', None):                # #1842
        from via_span import obstacle_board
        pcb_data = obstacle_board(pcb_data, config)
    out = []
    for items, its in ((pcb_data.segments, set(nets)), (pcb_data.vias, {*nets, *grounds})):
        out.append(defaultdict(list))
        for item in items:
            if item.net_id in its:
                out[-1][item.net_id].append(item)
    return out


def _with_routed(base, pcb_data, config, routed_net_ids, grounds, extra_clearance, costs):
    """A copy of the map `base` with all copper of the routed nets, the vias of the GROUNDS and the rows of `costs`, {source: its rows}, on it.

    One pair is asked for some ten times over, and nothing of that changes in between; from one pair to the next one route has
    come, with its return vias. So the map laid last is kept and given what has come since. Only where copper of it went, or was
    laid otherwise, or a source has other rows, all of it is laid anew."""
    nets = set(routed_net_ids)
    tracks, vias = _copper_of(pcb_data, config, nets, grounds)
    tracks_at = {n: [_TRACK_AT(s) for s in tracks[n]] for n in nets}
    vias_at = {n: [(*_VIA_AT(v), *(v.layers or ())) for v in vias[n]] for n in nets | set(grounds)}
    # {what is laid of a net: (its tracks, its vias, its pads)}; a ground's vias are there for themselves, routed or not
    now = {**{n: (tracks_at[n], vias_at[n], [id(p) for p in pcb_data.pads_by_net.get(n, ())]) for n in nets},
           **{('vias', g): ([], vias_at[g], []) for g in grounds}}

    def grown(was, its):
        """whether `its` is what was laid and at most more tracks and vias"""
        return its is not None and was[2] == its[2] and all(b[:len(a)] == a for a, b in zip(was[:2], its))
    from plane_pad_tap import _config_key
    key = id(base), _config_key(config), extra_clearance
    _held, laid, priced, out = _LAID.get(key) or (None, {}, {}, None)
    if out is None or not all(grown(was, now.get(k)) for k, was in laid.items()) or any(costs.get(k) is not rows for k, rows in priced.items()):
        laid, priced, out = {}, {}, base.clone_fresh()
        _LAID[key] = (base, config), laid, priced, out       # (held: nothing else gets the identity of the map, or of what the config holds)
        while len(_LAID) > _LAID_MAX:
            _LAID.popitem(last=False)
    _LAID.move_to_end(key)
    for k, its in now.items():
        n, was = k[1] if isinstance(k, tuple) else k, laid.get(k)
        more = tracks[n][len(was[0]) if was else 0:] if its[0] else [], vias[n][len(was[1]) if was else 0:]
        if more[0]:
            add_net_stubs_as_obstacles(out, pcb_data, n, config, extra_clearance, own=more[0])
        if more[1]:
            add_net_vias_as_obstacles(out, pcb_data, n, config, extra_clearance, own=more[1])
        if its[2] and was is None:
            add_net_pads_as_obstacles(out, pcb_data, n, config, extra_clearance)
        laid[k] = its
    new = {k: rows for k, rows in costs.items() if k not in priced}
    merge_track_proximity_costs(out, new)
    priced.update(new)
    return out.clone_fresh()


def build_diff_pair_obstacles(
    diff_pair_base_obstacles,
    pcb_data,
    config,
    routed_net_ids: List[int],
    remaining_net_ids: List[int],
    all_unrouted_net_ids: List[int],
    p_net_id: int,
    n_net_id: int,
    gnd_net_id: Optional[int],
    track_proximity_cache: Dict,
    layer_map: Dict,
    extra_clearance: float,
    add_own_stubs_func=None,
    net_obstacles_cache: Optional[Dict[int, NetObstacleData]] = None,
    ripped_route_layer_costs: Dict[int, np.ndarray] = None,
    ripped_route_via_positions: Dict[int, List[Tuple[int, int]]] = None
):
    """
    Build complete obstacle map for diff pair routing.

    Args:
        diff_pair_base_obstacles: Base obstacle map with extra clearance
        pcb_data: PCB data structure
        config: Routing configuration
        routed_net_ids: List of already routed net IDs
        remaining_net_ids: List of remaining net IDs to route
        all_unrouted_net_ids: All unrouted net IDs for stub proximity
        p_net_id: P net ID of the diff pair
        n_net_id: N net ID of the diff pair
        gnd_net_id: GND net ID (for via obstacles)
        track_proximity_cache: Cache of track proximity costs
        layer_map: Layer name to index mapping
        extra_clearance: Extra clearance for diff pair routing
        add_own_stubs_func: Optional function to add own stubs as obstacles
        net_obstacles_cache: Optional pre-computed net obstacles for fast batch adding
        ripped_route_layer_costs: Optional dict of ripped route layer-specific costs
        ripped_route_via_positions: Optional dict of ripped route via positions

    Returns:
        Tuple of (obstacles, unrouted_stubs)
    """
    # The routed nets, the return vias of the grounds, and what it costs to go
    # along a routed net (summed up, all sources of cost go on in one pass, below)
    costs = _per_net_cost_sources(track_proximity_cache, (p_net_id, n_net_id))
    obstacles = _with_routed(diff_pair_base_obstacles, pcb_data, config, routed_net_ids, return_net_ids(pcb_data, gnd_net_id),
                             extra_clearance, {} if env_knobs.PROXIMITY_SUM else costs)

    # Add other unrouted nets as obstacles (can use cache since they haven't changed)
    other_unrouted = [nid for nid in remaining_net_ids
                     if nid != p_net_id and nid != n_net_id]
    other_unrouted += _relocation_plane_ids(
        pcb_data, set(other_unrouted) | set(routed_net_ids) | {p_net_id, n_net_id})
    tracks, vias = _copper_of(pcb_data, config, other_unrouted)
    for other_net_id in other_unrouted:
        if net_obstacles_cache and other_net_id in net_obstacles_cache:
            add_net_obstacles_from_cache(obstacles, net_obstacles_cache[other_net_id])
        else:
            add_net_stubs_as_obstacles(obstacles, pcb_data, other_net_id, config, extra_clearance, own=tracks[other_net_id])
            add_net_vias_as_obstacles(obstacles, pcb_data, other_net_id, config, extra_clearance, own=vias[other_net_id])
            add_net_pads_as_obstacles(obstacles, pcb_data, other_net_id, config, extra_clearance)

    # Add stub proximity costs (includes chip pads as pseudo-stubs)
    stub_proximity_net_ids = _stub_proximity_source_ids(
        config, pcb_data, all_unrouted_net_ids, routed_net_ids,
        {p_net_id, n_net_id})
    unrouted_stubs = get_stub_endpoints(pcb_data, stub_proximity_net_ids)
    chip_pads = get_chip_pad_positions(pcb_data, stub_proximity_net_ids)
    all_stubs = unrouted_stubs + chip_pads
    if config.verbose:
        print(f"    stub proximity: {len(stub_proximity_net_ids)} nets, {len(unrouted_stubs)} stubs, {len(chip_pads)} chip pads")
    _ghost_vias = filter_ripped_ghosts(ripped_route_via_positions, config, routed_net_ids, (p_net_id, n_net_id))
    _stub_surplus = apply_stub_proximity(obstacles, pcb_data, stub_proximity_net_ids,
                                         all_stubs, config,
                                         ghost_via_groups=_ghost_vias,
                                         layer_map=layer_map)

    # Add track proximity costs (+ ripped-corridor layer ghosts + layer-aware
    # stub surplus, one composition pass). Congestion v2 stays out of the
    # diff-pair path (it never stamped here -- its owner exemption is
    # single-net).
    from history_congestion import add_history_source
    from keep_away import add_keepaway_source
    merge_track_proximity_costs(
        obstacles, costs,
        ghost_costs=add_keepaway_source(add_history_source(
            {**filter_ripped_ghosts(ripped_route_layer_costs, config, routed_net_ids, (p_net_id, n_net_id)),
             **(_stub_surplus or {})}, config),
            config, pcb_data, (p_net_id, n_net_id),
            # No extra clearance = build_diff_pair_leg_obstacles: the hybrid
            # pair's one-track legs, not the coupled centreline.
            single_track=not extra_clearance),
        config=config, priced=not env_knobs.PROXIMITY_SUM)

    # Add cross-layer track data
    add_cross_layer_tracks(obstacles, pcb_data, config, layer_map,
                           exclude_net_ids={p_net_id, n_net_id})

    # Add same-net via clearance
    add_same_net_via_clearance(obstacles, pcb_data, p_net_id, config)
    add_same_net_via_clearance(obstacles, pcb_data, n_net_id, config)

    # Add same-net pad drill hole-to-hole clearance
    add_same_net_pad_drill_via_clearance(obstacles, pcb_data, p_net_id, config)
    add_same_net_pad_drill_via_clearance(obstacles, pcb_data, n_net_id, config)

    # Add through-hole pads as free via positions (zero-cost layer change)
    _add_free_via_positions(obstacles, pcb_data, [p_net_id, n_net_id], config)

    # Add own stubs as obstacles if function provided
    if add_own_stubs_func:
        add_own_stubs_func(obstacles, pcb_data, p_net_id, n_net_id, config, extra_clearance)

    # The ways on of nets still to be routed that this pair would shut, held
    # while it is routed again (ways_on.leave_ways_on)
    if getattr(pcb_data, '_held_ways', None):
        from ways_on import stamp_held_ways
        stamp_held_ways(obstacles, pcb_data, config, extra_clearance)

    return obstacles, all_stubs


def build_diff_pair_leg_obstacles(base_obstacles, pcb_data, config, routed_net_ids,
                                  remaining_net_ids, all_unrouted_net_ids,
                                  p_net_id, n_net_id, gnd_net_id,
                                  track_proximity_cache, layer_map):
    """Obstacle map for a hybrid pair's SINGLE-ENDED legs (issue #246 review).

    The legs are one-track point-to-point routes, so they must use single-ended
    clearance -- NOT the coupled diff-pair clearance:

    - base = ``base_obstacles`` (no extra clearance baked in), NOT
      ``diff_pair_base_obstacles`` (which bakes in the half-pair-width the coupled
      CENTERLINE needs for its offsets); that inflation over-blocks a one-track leg.
    - ``extra_clearance=0`` for the same reason (over-blocks a leg's escape via --
      watchy USB_D).
    - no ``add_own_stubs_func`` / ``ripped_route_*``: the leg's own near-pad stub must
      not block it, and the partner net's copper is re-added per-leg inside
      ``_route_hybrid_leg``.

    - no via in another pair's connector region while that pair is not routed
      (``pcb_data._pair_launch_via_cells``, recorded where route_diff blocks
      those regions on the centreline map): a leg drops its own escape via,
      and one in front of a neighbouring pair's pads seals that pair's launch.
      The centreline map has always kept vias out of these regions; the leg
      map is built from the other base and did not.

    Every hybrid call site (``_maybe_swap_to_hybrid``, the main-loop and reroute-loop
    last-resort hybrids, and the multipoint leg hybrid) builds the leg map through this
    one helper so it means the SAME thing regardless of entry path.
    """
    obstacles, _ = build_diff_pair_obstacles(
        base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
        all_unrouted_net_ids, p_net_id, n_net_id, gnd_net_id,
        track_proximity_cache, layer_map, 0.0)
    regions = getattr(pcb_data, '_pair_launch_via_cells', None) or {}
    unrouted = set(remaining_net_ids)
    for (rp, rn), cells in regions.items():
        if (rp, rn) != (p_net_id, n_net_id) and (rp in unrouted or rn in unrouted):
            obstacles.add_blocked_vias_batch(np.asarray(cells, dtype=np.int32))
    return obstacles


def hybrid_leg_maps(base_obstacles, pcb_data, config, routed_net_ids,
                    remaining_net_ids, all_unrouted_net_ids,
                    p_net_id, n_net_id, gnd_net_id,
                    track_proximity_cache, layer_map):
    """A hybrid pair's leg map, and a callable for its FALLBACK leg map (#1736).

    The run's maps stamp pads and the board edge at each layer's width
    (`stamp_track_width`), so a leg at that width clears them exactly. On a
    fine-pitch part whose layer width is wider than its pads, the one legal
    leg runs along its own pad's centreline. The fallback
    map stamps pads and the edge at the call's track width, as before #1736;
    `_route_direct_coupled_middle` routes the legs on it only when none
    attached on the first, and its assembled-route gate grades every leg at
    its real width against foreign pads, vias and tracks, so a leg that
    grazes is rejected, not shipped.

    The fallback's base map is built at most once per run, the first time it
    is asked for (`pcb_data._call_width_leg_base`, set where the run builds
    its base map). The callable is None on a run whose stamps are the call's
    width on every layer: there both maps are the same."""
    legs = build_diff_pair_leg_obstacles(
        base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
        all_unrouted_net_ids, p_net_id, n_net_id, gnd_net_id,
        track_proximity_cache, layer_map)
    build = getattr(pcb_data, '_call_width_leg_base', None)
    if build is None:
        return legs, None

    def fallback():
        base = build()
        if base is None:
            return None
        from dataclasses import replace
        return build_diff_pair_leg_obstacles(
            base, pcb_data, replace(config, stamp_pads_at_call_width=True),
            routed_net_ids, remaining_net_ids, all_unrouted_net_ids,
            p_net_id, n_net_id, gnd_net_id, track_proximity_cache, layer_map)
    return legs, fallback


@contextlib.contextmanager
def _run_lift_records_kept(pcb_data):
    """Put the board's per-build lift records back after a nested base build.
    A base build rebinds them on the board it is given, and the run's own maps
    are the ones they are read against later."""
    keys = ('_net_tie_lift', '_graphic_own_pad_lift', '_graphic_own_pad_via_lift')
    records = {k: getattr(pcb_data, k, None) for k in keys}
    try:
        yield
    finally:
        for k, v in records.items():
            setattr(pcb_data, k, v)


def call_width_leg_base(pcb_data, config, nets_to_route, net_clearances):
    """The builder `hybrid_leg_maps` reads off `pcb_data._call_width_leg_base`:
    the run's base map rebuilt with pads and the board edge stamped at the
    call's track width, built on first call and kept. None when no layer's
    stamp is wider than the call's width (the maps would be identical).

    The build leaves the run's lift records on the board
    (`_run_lift_records_kept`); the leg map is built through
    `build_diff_pair_obstacles`, which reads none."""
    if not any(config.stamp_track_width(layer) > config.track_width + 1e-9
               for layer in config.layers):
        return None
    held = {}

    def build_leg_base():
        if 'map' not in held:
            from dataclasses import replace
            from obstacle_map import build_base_obstacle_map
            print("Building call-width leg map for the hybrid leg fallback...")
            with _run_lift_records_kept(pcb_data):
                held['map'] = build_base_obstacle_map(
                    pcb_data, replace(config, stamp_pads_at_call_width=True),
                    nets_to_route, net_clearances=net_clearances, static_base=True)
        return held['map']
    return build_leg_base


def build_single_ended_obstacles(
    base_obstacles,
    pcb_data,
    config,
    routed_net_ids: List[int],
    remaining_net_ids: List[int],
    all_unrouted_net_ids: List[int],
    net_id: int,
    gnd_net_id: Optional[int],
    track_proximity_cache: Dict,
    layer_map: Dict,
    diagonal_margin: float = 0.25,
    net_obstacles_cache: Optional[Dict[int, NetObstacleData]] = None,
    ripped_route_layer_costs: Dict[int, np.ndarray] = None,
    ripped_route_via_positions: Dict[int, List[Tuple[int, int]]] = None
):
    """
    Build complete obstacle map for single-ended routing.

    Args:
        base_obstacles: Base obstacle map
        pcb_data: PCB data structure
        config: Routing configuration
        routed_net_ids: List of already routed net IDs
        remaining_net_ids: List of remaining net IDs to route
        all_unrouted_net_ids: All unrouted net IDs for stub proximity
        net_id: Current net ID being routed
        gnd_net_id: GND net ID (for via obstacles)
        track_proximity_cache: Cache of track proximity costs
        layer_map: Layer name to index mapping
        diagonal_margin: Margin for diagonal segment clearance
        net_obstacles_cache: Optional pre-computed net obstacles for fast batch adding
        ripped_route_layer_costs: Optional dict of ripped route layer-specific costs
        ripped_route_via_positions: Optional dict of ripped route via positions

    Returns:
        Tuple of (obstacles, unrouted_stubs)
    """
    obstacles = base_obstacles.clone_fresh()

    # #908: the own-pad lift has to ride THIS path too, or a footprint's own
    # copper seals the pad it was drawn around on every net routed through
    # here. `prepare_obstacles_inplace` lifts it for the map it mutates, and
    # `build_base_obstacle_map` BAKES it when the base was built for a single
    # net -- but this builder clones a base built for the whole batch and was
    # covered by neither, so the lift simply never happened.
    #
    # Measured on cparti_fpga's net ties: with the lift correct but absent
    # here, HF_Bn_50Ohm routed 3 of 4 pads and failed at the tie pad; the same
    # board with the tie copper physically removed routed 4 of 4. The lift was
    # being computed, recorded and then not applied on the map the net was
    # actually routed on.
    #
    # No restore, unlike prepare_obstacles_inplace: this is a `clone_fresh()`
    # built for ONE net and discarded after it, so there is no shared map to
    # put the rows back into.
    #
    # Unconditional, because the base this clones NEVER lifts (#977): the base
    # build records the rows and applies none of them, so this clone carries
    # every own-pad row blocked and is the only thing that can take them off.
    # It used to be guarded -- by `pcb_data._graphic_own_pad_lift_baked`, a
    # marker shared by every build on that board, which a NESTED single-net
    # build (`net_rescue._pristine_rescue_map` laps the run's own pcb_data
    # into its build) sets to its own net. This clone would then skip the lift
    # for a net its base never baked and hand the router a sealed pad, or find
    # the marker cleared and lift rows a second time, taking a cell two
    # obstacles blocked from 2 -> 0 on the very map the net routes on.
    _op_lift = (getattr(pcb_data, '_graphic_own_pad_lift', None)
                or {}).get(net_id)
    _op_via = (getattr(pcb_data, '_graphic_own_pad_via_lift', None)
               or {}).get(net_id)
    if _op_lift is not None and len(_op_lift):
        obstacles.remove_blocked_cell_spans_batch(_op_lift)
    if _op_via is not None and len(_op_via):
        obstacles.remove_blocked_via_spans_batch(_op_via)

    # Add other unrouted nets as obstacles (can use cache since they haven't changed).
    # FIRST, ahead of the raw adds below (#1226): a cache entry stamps every via
    # rung, including the #568 small rung, which the base leaves empty; the raw
    # adds then reach exactly the rungs that hold copper (populated_via_rungs),
    # so they must see those rungs populated. Rung 0 is order-independent.
    other_unrouted = [nid for nid in remaining_net_ids if nid != net_id]
    other_unrouted += _relocation_plane_ids(
        pcb_data, set(other_unrouted) | set(routed_net_ids) | {net_id})
    _raw_unrouted = []
    for other_net_id in other_unrouted:
        if net_obstacles_cache and other_net_id in net_obstacles_cache:
            add_net_obstacles_from_cache(obstacles, net_obstacles_cache[other_net_id])
        else:
            _raw_unrouted.append(other_net_id)

    # Add previously routed nets as obstacles
    # Note: Cannot use cache for routed nets because their segments have changed
    laid, grounds = list(routed_net_ids) + _raw_unrouted, return_net_ids(pcb_data, gnd_net_id)
    tracks, vias = _copper_of(pcb_data, config, laid, grounds)
    for routed_id in laid:
        add_net_stubs_as_obstacles(obstacles, pcb_data, routed_id, config, own=tracks[routed_id])
        add_net_vias_as_obstacles(obstacles, pcb_data, routed_id, config, diagonal_margin=diagonal_margin, own=vias[routed_id])
        add_net_pads_as_obstacles(obstacles, pcb_data, routed_id, config)

    # Add GND vias as obstacles
    for ground in grounds:
        add_net_vias_as_obstacles(obstacles, pcb_data, ground, config, diagonal_margin=diagonal_margin, own=vias[ground])

    # The pad of another part that one of this net's own lies on (this map is a
    # clone for one net: nothing to put back)
    _laid = {n: net_obstacles_cache[n] for n in {*other_unrouted, *routed_net_ids}
             if n in (net_obstacles_cache or {})}
    open_overlaid_cells(obstacles, overlaid_cells(obstacles, pcb_data, net_id, config, _laid),
                        config.track_margins_for_net(net_id))

    # Add stub proximity costs (includes chip pads as pseudo-stubs)
    stub_proximity_net_ids = _stub_proximity_source_ids(
        config, pcb_data, all_unrouted_net_ids, routed_net_ids, {net_id})
    unrouted_stubs = get_stub_endpoints(pcb_data, stub_proximity_net_ids)
    chip_pads = get_chip_pad_positions(pcb_data, stub_proximity_net_ids)
    all_stubs = unrouted_stubs + chip_pads
    _ghost_vias = filter_ripped_ghosts(ripped_route_via_positions, config, routed_net_ids, (net_id,))
    _stub_surplus = apply_stub_proximity(obstacles, pcb_data, stub_proximity_net_ids,
                                         all_stubs, config,
                                         ghost_via_groups=_ghost_vias,
                                         layer_map=layer_map)

    # Add track proximity costs (+ ripped-corridor layer ghosts + layer-aware
    # stub surplus, one composition pass)
    from congestion_field import congestion2_rows
    from history_congestion import add_history_source
    from keep_away import add_keepaway_source
    _c2 = congestion2_rows(config, net_id, routed_net_ids)
    merge_track_proximity_costs(
        obstacles,
        _per_net_cost_sources(track_proximity_cache, (net_id,)),
        ghost_costs=add_keepaway_source(add_history_source(
            {**filter_ripped_ghosts(ripped_route_layer_costs, config, routed_net_ids, (net_id,)),
             **(_stub_surplus or {}),
             **({('congestion2',): _c2} if _c2 is not None else {})}, config),
            config, pcb_data, net_id),
        config=config)
    # Congestion v2 (#424): demand/capacity field, owner-exempt (no-op
    # unless KICAD_CONGESTION2_COST > 0 and the field was built).


    # Add cross-layer track data
    add_cross_layer_tracks(obstacles, pcb_data, config, layer_map,
                           exclude_net_ids={net_id})

    # Add same-net via clearance
    add_same_net_via_clearance(obstacles, pcb_data, net_id, config)

    # Add same-net pad drill hole-to-hole clearance
    add_same_net_pad_drill_via_clearance(obstacles, pcb_data, net_id, config)

    # Add through-hole pads as free via positions (zero-cost layer change)
    _add_free_via_positions(obstacles, pcb_data, [net_id], config)

    return obstacles, all_stubs


def build_incremental_obstacles(
    working_obstacles,
    pcb_data,
    config,
    net_id: int,
    all_unrouted_net_ids: List[int],
    routed_net_ids: List[int],
    track_proximity_cache: Dict,
    layer_map: Dict,
    net_obstacles_cache: Dict[int, NetObstacleData],
    ripped_route_layer_costs: Dict[int, np.ndarray] = None,
    ripped_route_via_positions: Dict[int, List[Tuple[int, int]]] = None
):
    """
    Build obstacle map for single-ended routing using incremental approach.

    This is MUCH faster than build_single_ended_obstacles because it:
    1. Clones the working map (which already has all net obstacles)
    2. Only removes the current net's obstacles
    3. Adds dynamic costs (proximity, cross-layer tracks)

    Per-route cost is O(current_net_size) instead of O(all_nets_size).

    Args:
        working_obstacles: Pre-built working map with all net obstacles
        pcb_data: PCB data structure
        config: Routing configuration
        net_id: Current net ID being routed
        all_unrouted_net_ids: All unrouted net IDs for stub proximity
        routed_net_ids: List of already routed net IDs
        track_proximity_cache: Cache of track proximity costs
        layer_map: Layer name to index mapping
        net_obstacles_cache: Pre-computed net obstacles for removal

    Returns:
        Tuple of (obstacles, unrouted_stubs)
    """
    # Clone the working map (has all net obstacles already)
    obstacles = working_obstacles.clone_fresh()

    # Remove current net's obstacles so we can route through our own stubs
    if net_id in net_obstacles_cache:
        remove_net_obstacles_from_cache(obstacles, net_obstacles_cache[net_id])

    # The pad of another part that one of this net's own lies on (this map is a
    # clone for one net: nothing to put back)
    open_overlaid_cells(obstacles, overlaid_cells(
        obstacles, pcb_data, net_id, config, net_obstacles_cache), config.track_margins_for_net(net_id))

    # Add stub proximity costs (includes chip pads as pseudo-stubs)
    stub_proximity_net_ids = _stub_proximity_source_ids(
        config, pcb_data, all_unrouted_net_ids, routed_net_ids, {net_id})
    unrouted_stubs = get_stub_endpoints(pcb_data, stub_proximity_net_ids)
    chip_pads = get_chip_pad_positions(pcb_data, stub_proximity_net_ids)
    all_stubs = unrouted_stubs + chip_pads
    # Ripped-route ghosts and congestion v2, as the main pass prices them:
    # Phase 3 used to route taps and rip victims blind to the corridors of
    # pending victims, and differently depending on whether length matching
    # sent it to the slow builder (which has them).
    _ghost_vias = filter_ripped_ghosts(ripped_route_via_positions, config,
                                       routed_net_ids, (net_id,))
    _stub_surplus = apply_stub_proximity(obstacles, pcb_data,
                                         stub_proximity_net_ids, all_stubs,
                                         config, ghost_via_groups=_ghost_vias,
                                         layer_map=layer_map)

    # Add track proximity costs (+ ripped-corridor layer ghosts + layer-aware
    # stub surplus + congestion v2, #590 history, one composition pass)
    from congestion_field import congestion2_rows
    from history_congestion import add_history_source
    from keep_away import add_keepaway_source
    # Phase 3 hands this builder routed_net_ids WITH net_id in it (its main
    # route is in); congestion2_rows already takes the owner out of its own
    # demand, so it gets the list without it, as the slow builder does.
    _c2 = congestion2_rows(config, net_id,
                           [r for r in routed_net_ids if r != net_id])
    merge_track_proximity_costs(
        obstacles,
        _per_net_cost_sources(track_proximity_cache, (net_id,)),
        ghost_costs=add_keepaway_source(add_history_source(
            {**filter_ripped_ghosts(ripped_route_layer_costs, config, routed_net_ids, (net_id,)),
             **(_stub_surplus or {}),
             **({('congestion2',): _c2} if _c2 is not None else {})}, config),
            config, pcb_data, net_id) or None,
        config=config)

    # Add cross-layer track data
    add_cross_layer_tracks(obstacles, pcb_data, config, layer_map,
                           exclude_net_ids={net_id})

    # Add same-net via clearance
    add_same_net_via_clearance(obstacles, pcb_data, net_id, config)

    # Add same-net pad drill hole-to-hole clearance
    add_same_net_pad_drill_via_clearance(obstacles, pcb_data, net_id, config)

    # Add through-hole pads as free via positions (zero-cost layer change)
    _add_free_via_positions(obstacles, pcb_data, [net_id], config)

    return obstacles, all_stubs


def prepare_obstacles_inplace(
    working_obstacles,
    pcb_data,
    config,
    net_id: int,
    all_unrouted_net_ids: List[int],
    routed_net_ids: List[int],
    track_proximity_cache: Dict,
    layer_map: Dict,
    net_obstacles_cache: Dict[int, NetObstacleData],
    ripped_route_layer_costs: Dict[int, np.ndarray] = None,
    ripped_route_via_positions: Dict[int, List[Tuple[int, int]]] = None
) -> Tuple[List[Tuple[float, float]], List[Tuple[int, int]]]:
    """
    Prepare working_obstacles IN-PLACE for routing a single-ended net.

    This modifies working_obstacles directly instead of cloning, saving significant memory.
    Returns data needed for restore_obstacles_inplace after routing.

    Args:
        working_obstacles: Working obstacle map (modified in place)
        pcb_data: PCB data structure
        config: Routing configuration
        net_id: Current net ID being routed
        all_unrouted_net_ids: All unrouted net IDs for stub proximity
        routed_net_ids: List of already routed net IDs
        track_proximity_cache: Cache of track proximity costs
        layer_map: Layer name to index mapping
        net_obstacles_cache: Pre-computed net obstacles
        ripped_route_layer_costs: Optional dict of ripped route layer-specific costs
        ripped_route_via_positions: Optional dict of ripped route via positions

    Returns:
        Tuple of (unrouted_stubs, same_net_via_clearance_cells) for use by restore
    """
    from routing_config import GridCoord

    # Clear per-route data from previous route
    working_obstacles.clear_stub_proximity()
    working_obstacles.clear_endpoint_exempt()   # C5: previous net's endpoint disks
    working_obstacles.clear_layer_proximity()
    working_obstacles.clear_cross_layer_tracks()
    working_obstacles.clear_free_vias()
    working_obstacles.clear_source_target_cells()  # Clear source/target overrides from previous route
    # Terminal escape rects (route_net_with_obstacles, the #189 via unblock)
    # are per route too; left on the map they opened BGA-zone cells for every
    # later net, and clone_fresh() copied them into Phase 3's maps.
    working_obstacles.clear_allowed_cells()

    # Remove current net's obstacles so we can route through our own stubs
    if net_id in net_obstacles_cache:
        remove_net_obstacles_from_cache(working_obstacles, net_obstacles_cache[net_id])

    # Net-tie corridor lift (footprint net_tie_pad_groups): remove exactly
    # the PARTNER copper's recorded stamp rows inside this net's corridor
    # (KiCad's IsNetTieExclusion locality -- see _compute_net_tie_corridors).
    # Only the tie copper's own contributions are removed, so blocking from
    # sibling routes and third nets stays intact; pads are never ripped and
    # the partner trunk's base stamps are only mutated by this balanced
    # remove / restore re-add pair. Via blocking is not recorded, not lifted.
    # #908: a footprint's own copper must not seal the pad it was drawn
    # around. The base map stamps it for everyone (it IS foreign copper to
    # every other net); here the rows it contributed are lifted for the ONE
    # net whose pad it touches, and restore_obstacles_inplace puts them back.
    # Recorded rows, not recomputed geometry, so the remove/re-add is exactly
    # balanced and cannot desync a refcount.
    # Unconditional: no obstacle map arrives here with any net's own-pad rows
    # already off, because the base build records them and lifts none (#977).
    _op_lift = (getattr(pcb_data, '_graphic_own_pad_lift', None)
                or {}).get(net_id)
    if _op_lift is not None and len(_op_lift):
        working_obstacles.remove_blocked_cell_spans_batch(_op_lift)
        _lift_record(_OWNPAD_LIFTED, working_obstacles, net_id, _op_lift)
    # #908 VIA half. Stamped for every net and, until now, lifted for none --
    # so a footprint's own copper kept a via keep-out over the pad it was drawn
    # around and a pad needing a via stayed unreachable however clear the track
    # layer was. Same balanced remove/restore.
    _op_via = (getattr(pcb_data, '_graphic_own_pad_via_lift', None)
               or {}).get(net_id)
    if _op_via is not None and len(_op_via):
        working_obstacles.remove_blocked_via_spans_batch(_op_via)
        _lift_record(_OWNPAD_VIA_LIFTED, working_obstacles, net_id, _op_via)

    # ... and the pad of another part that one of its own lies on.
    _tie_lift = getattr(pcb_data, '_net_tie_lift', None) or {}
    _lifted = [a for a in _tie_lift.get(net_id, []) if len(a)]
    for _arr in _lifted:
        working_obstacles.remove_blocked_cells_batch(_arr)
    _over = overlaid_cells(working_obstacles, pcb_data, net_id, config, net_obstacles_cache)
    open_overlaid_cells(working_obstacles, _over, config.track_margins_for_net(net_id))
    if _lifted or _over:
        _lift_record(_TIE_LIFTED, working_obstacles, net_id, _lifted + _over)

    # Add stub proximity costs (includes chip pads as pseudo-stubs)
    stub_proximity_net_ids = _stub_proximity_source_ids(
        config, pcb_data, all_unrouted_net_ids, routed_net_ids, {net_id})
    unrouted_stubs = get_stub_endpoints(pcb_data, stub_proximity_net_ids)
    chip_pads = get_chip_pad_positions(pcb_data, stub_proximity_net_ids)
    all_stubs = unrouted_stubs + chip_pads
    _ghost_vias = filter_ripped_ghosts(ripped_route_via_positions, config, routed_net_ids, (net_id,))
    _stub_surplus = apply_stub_proximity(working_obstacles, pcb_data,
                                         stub_proximity_net_ids, all_stubs,
                                         config, ghost_via_groups=_ghost_vias,
                                         layer_map=layer_map)

    # Add track proximity costs (+ ripped-corridor layer ghosts + layer-aware
    # stub surplus, one composition pass)
    from congestion_field import congestion2_rows
    from history_congestion import add_history_source
    from keep_away import add_keepaway_source
    _c2 = congestion2_rows(config, net_id, routed_net_ids)
    merge_track_proximity_costs(
        working_obstacles,
        _per_net_cost_sources(track_proximity_cache, (net_id,)),
        ghost_costs=add_keepaway_source(add_history_source(
            {**filter_ripped_ghosts(ripped_route_layer_costs, config, routed_net_ids, (net_id,)),
             **(_stub_surplus or {}),
             **({('congestion2',): _c2} if _c2 is not None else {})}, config),
            config, pcb_data, net_id),
        config=config)


    # Add cross-layer track data
    add_cross_layer_tracks(working_obstacles, pcb_data, config, layer_map,
                           exclude_net_ids={net_id})

    # Add same-net via clearance and track which cells were added
    coord = GridCoord(config.grid_step)
    same_net_via_cells = []

    # Same-net via spacing: the larger of the copper via-via spacing and the
    # drill hole-to-hole minimum (#1070), from each via's TRUE centre (#70).
    # The one ring add_same_net_via_clearance stamps -- shared, so the in-place
    # path and the clone builders cannot drift apart again.
    from obstacle_map import same_net_via_ring_cells, same_net_new_via_drill
    _ring = same_net_via_ring_cells(pcb_data.vias, net_id, config, coord)
    if len(_ring):
        same_net_via_cells.extend(map(tuple, _ring.tolist()))

    # Pad drill hole clearance
    # Skip the pad center - the router can use existing through-holes for layer transitions
    if config.hole_to_hole_clearance > 0:
        _new_drill = same_net_new_via_drill(config, net_id)
        for pad in pcb_data.pads_by_net.get(net_id, []):
            if pad.drill and pad.drill > 0:
                # Include pad drill radius in clearance calculation. Float radius +
                # ceil bound (not the flooring to_grid_dist) so this circular hole-to-
                # hole keep-out reserves the full clearance instead of ~1 cell short
                # (same grid-quantization fix as the via-via keep-out above / #154).
                required_dist = pad.drill / 2 + _new_drill / 2 + config.hole_to_hole_clearance
                radius = required_dist * coord.inv_step
                expand = int(math.ceil(radius))
                radius_sq = radius * radius
                gx, gy = coord.to_grid(pad.global_x, pad.global_y)
                # Sweep item 3 (#625): integer-mask disc; the pad centre stays
                # landable (layer transitions at through-holes), identical set.
                _ax = np.arange(-expand, expand + 1, dtype=np.int64)
                _EX, _EY = np.meshgrid(_ax, _ax, indexing='ij')
                _m = (_EX * _EX + _EY * _EY <= radius_sq) & ~((_EX == 0) & (_EY == 0))
                same_net_via_cells.extend(
                    zip((_EX[_m] + gx).tolist(), (_EY[_m] + gy).tolist()))

    # #581: same-net pad via keep-out. When the board carries an active
    # same_net_pad_clearance (flag / persisted .kicad_pro record), the CURRENT
    # net's own SMD pads block via placement at pad-edge + that clearance --
    # so escape vias land off-pad. Rides same_net_via_cells so the restore
    # stays balanced. Track blocking is untouched -- the route may still REACH
    # its pad; only a via may not land on/near it.
    from obstacle_map import same_net_pad_via_keepout_cells
    _n_before_581 = len(same_net_via_cells)
    _pad_cells_581 = same_net_pad_via_keepout_cells(pcb_data, net_id, config)
    if len(_pad_cells_581):
        same_net_via_cells.extend(map(tuple, _pad_cells_581.tolist()))

    # Batch add same-net via clearance (convert to numpy for Rust FFI)
    if same_net_via_cells:
        same_net_via_arr = np.array(same_net_via_cells, dtype=np.int32)
        working_obstacles.add_blocked_vias_batch(same_net_via_arr)
        # The rung mirrors below. Which rung is the #568 small one is a fact
        # of the LAYOUT, not of the env switch: armed, but with no fab via
        # smaller than the run's (the run's is the ladder bottom, or
        # --escalation off), the board has no small slot and a #530 per-net
        # rung sits in slot 1. _per_net_rung_geometry reads the layout, as
        # _stamp_rungs_at_own_via does. Every stamp is RECORDED, and the
        # restore removes exactly those: a rung populated between prepare and
        # restore must not lose a count it never received.
        _stamped = []
        try:
            from obstacle_map import _per_net_rung_geometry
            _geo = {r: (d, h) for r, d, h in
                    _per_net_rung_geometry(working_obstacles, config)}
        except (AttributeError, ImportError):
            _geo = {}
        # #568 MIRROR: these are same-net via-via and pad-drill hole-to-hole
        # keep-outs (#70/#154). A rung-1 search consults ONLY the small map
        # for dynamic copper, so without this mirror it could drop a small
        # via inside its own net's h2h ring -- and hole-to-hole is
        # net-agnostic at the fab, so that is a REAL drill violation, not a
        # bookkeeping leak. The emission backstop cannot catch it either: it
        # checks foreign copper only. Mirrored at FULL size (conservative).
        try:
            from obstacle_map import _rung_small_armed
            if _rung_small_armed() and 1 not in _geo:
                working_obstacles.add_blocked_vias_small_batch(same_net_via_arr)
                _stamped.append((1, same_net_via_arr))
        except (AttributeError, ImportError):
            pass
        # #530 per-net rungs, the same mirror (#1070): a net searched at its
        # own via class reads only its rung's map, so it saw none of these.
        # POPULATED rungs only (see populated_via_rungs).
        #
        # #1226: the #581 pad keep-out is sized by the via that may land, so a
        # rung carries it at THAT rung's via (a per-net via is usually larger
        # than the run's); the rings and pad-drill discs above are not
        # via-size dependent here and ride along unchanged. One array per
        # rung. A per-net rung in slot 1 used to get the small mirror's
        # run-size keep-out instead, so a larger per-net via could land
        # inside --same-net-pad-clearance of its own pad.
        try:
            from obstacle_map import populated_via_rungs
            for _r in populated_via_rungs(working_obstacles):
                if _r not in _geo:
                    continue
                _arr = same_net_via_arr
                if len(_pad_cells_581) and \
                        _geo[_r] != (config.via_size, config.via_drill):
                    from dataclasses import replace as _dc_replace
                    _c581 = same_net_pad_via_keepout_cells(
                        pcb_data, net_id, _dc_replace(
                            config, via_size=_geo[_r][0], via_drill=_geo[_r][1]))
                    _arr = np.concatenate([same_net_via_arr[:_n_before_581],
                                           np.asarray(_c581, dtype=np.int32)
                                           .reshape(-1, 2)])
                working_obstacles.add_blocked_vias_rung_batch(_r, _arr)
                _stamped.append((_r, _arr))
        except (AttributeError, ImportError):
            pass
        if _stamped:
            _lift_record(_SAME_NET_RUNG_MIRROR, working_obstacles, net_id,
                         tuple(_stamped))
    else:
        same_net_via_arr = np.empty((0, 2), dtype=np.int32)

    # Add through-hole pads as free via positions (zero-cost layer change)
    _fv_cells = _add_free_via_positions(working_obstacles, pcb_data, [net_id],
                                        config)
    if len(_fv_cells):
        _lift_record(_FREE_VIA_SPAN, working_obstacles, net_id, _fv_cells)

    return all_stubs, same_net_via_arr


# Rows lifted by prepare_obstacles_inplace / ensure_own_pad_lift and re-added
# by their matching restore/release. Keyed by (map id, net id): the lift and
# its undo are strictly paired per net route on one thread, so entries live
# only across that window, and keying by map keeps cloned maps independent.
#
# Each value PINS the map (#977). `id()` names an object only while that object
# is alive; a freed map's address is handed straight back to the next map
# (measured on macOS: twenty maps built and dropped in a row all landed on ONE
# address), so an entry that outlives its map -- a lift whose undo an exception
# skipped -- would answer for whatever map lands there next and suppress that
# map's own lift. Holding the map in the value makes its address unavailable
# for as long as the entry exists, so a key cannot come to mean a different
# map. It pins nothing beyond the lift's own bracket, where the caller is
# holding the map anyway. All three registries, because they share the key:
# an id() that lies lies for every table built on it.
_TIE_LIFTED: Dict[tuple, tuple] = {}
#: #908 own-pad lift, same lifetime, keying and pin as _TIE_LIFTED.
_OWNPAD_LIFTED: Dict[tuple, tuple] = {}
_OWNPAD_VIA_LIFTED: Dict[tuple, tuple] = {}
#: #1070 same-net via keep-outs mirrored by prepare into the #568 small rung
#: and the #530 per-net rungs: ((rung, cells), ...), removed by the matching
#: restore. Same lifetime, keying and pin as _TIE_LIFTED.
_SAME_NET_RUNG_MIRROR: Dict[tuple, tuple] = {}
#: The cells _add_free_via_positions closed around a blind/micro via of the
#: net (its non-span layers), removed by the matching restore. Same lifetime,
#: keying and pin as _TIE_LIFTED.
_FREE_VIA_SPAN: Dict[tuple, tuple] = {}


def _lift_record(registry, obstacles, net_id, rows):
    """Record `rows` as lifted from `obstacles` for `net_id`, pinning the map."""
    registry[(id(obstacles), net_id)] = (obstacles, rows)


def _lift_take(registry, obstacles, net_id):
    """Pop and return the rows recorded for (`obstacles`, `net_id`), else None."""
    entry = registry.pop((id(obstacles), net_id), None)
    return None if entry is None else entry[1]


def restore_obstacles_inplace(
    working_obstacles,
    net_id: int,
    net_obstacles_cache: Dict[int, NetObstacleData],
    same_net_via_cells: np.ndarray
):
    """
    Restore working_obstacles after routing attempt.

    This clears per-route data and restores the current net's obstacles.
    Should be called after prepare_obstacles_inplace, whether routing succeeded or failed.

    Args:
        working_obstacles: Working obstacle map (modified in place)
        net_id: Net ID that was routed
        net_obstacles_cache: Pre-computed net obstacles (for restoring)
        same_net_via_cells: Numpy array of cells added for same-net via clearance (to remove)
    """
    # Clear per-route data
    working_obstacles.clear_stub_proximity()
    working_obstacles.clear_endpoint_exempt()   # C5 hygiene: no stale disks for Phase-3 clones
    working_obstacles.clear_layer_proximity()
    working_obstacles.clear_cross_layer_tracks()
    working_obstacles.clear_free_vias()
    working_obstacles.clear_allowed_cells()

    # Remove same-net via clearance cells
    if len(same_net_via_cells) > 0:
        working_obstacles.remove_blocked_vias_batch(same_net_via_cells)
    # ...and the cells closed around the net's own blind/micro vias.
    _fvs = _lift_take(_FREE_VIA_SPAN, working_obstacles, net_id)
    if _fvs is not None and len(_fvs):
        working_obstacles.remove_blocked_cells_batch(_fvs)
    # The rung mirrors -- the #568 small one and the #530 per-net ones
    # (#1070) -- from exactly the rungs prepare stamped.
    _mir = _lift_take(_SAME_NET_RUNG_MIRROR, working_obstacles, net_id)
    if _mir is not None:
        for _r, _cells in _mir:   # (rung, the exact array stamped there)
            working_obstacles.remove_blocked_vias_rung_batch(_r, _cells)

    # Re-add the net-tie corridor stamps lifted by prepare (see there).
    _lifted = _lift_take(_TIE_LIFTED, working_obstacles, net_id)
    if _lifted:
        for _arr in _lifted:
            working_obstacles.add_blocked_cells_batch(_arr)

    # #908: and the own-pad graphic lift, the same balanced way.
    _op = _lift_take(_OWNPAD_LIFTED, working_obstacles, net_id)
    if _op is not None and len(_op):
        working_obstacles.add_blocked_cell_spans_batch(_op)
    _opv = _lift_take(_OWNPAD_VIA_LIFTED, working_obstacles, net_id)
    if _opv is not None and len(_opv):
        working_obstacles.add_blocked_via_spans_batch(_opv)

    # Restore current net's obstacles (from cache - original stubs)
    # Note: If routing succeeded, caller should update cache first with new route data
    if net_id in net_obstacles_cache:
        add_net_obstacles_from_cache(working_obstacles, net_obstacles_cache[net_id])



def ensure_own_pad_lift(obstacles, pcb_data, net_id):
    """Apply the #908 own-pad lift to `obstacles` if it is not there already.

    prepare_obstacles_inplace lifts the map IT mutates, and the single-net base
    build bakes the map IT returns -- but a net can be routed on a map that had
    neither: multipoint Phase 3 receives a map built elsewhere, and measured on
    cparti_fpga its view of a net-tie pad was sealed (the approach solid on
    F.Cu) while the same board with the tie copper removed had it open. The
    lift rows were sitting on pcb_data, unapplied, the whole time.

    IDEMPOTENT, because double-lifting is the hazard #908 already paid for: a
    cell two obstacles blocked would go 2 -> 0 instead of 2 -> 1 and the
    restore would hand it back at 1, leaving the map describing copper that is
    not there. The (map, net) registry prepare already keeps is the same one
    consulted here, so a map prepare is holding open is not lifted twice. No
    base map is ever consulted, because none of them lift (#977).

    Returns a token for `release_own_pad_lift`, or None when nothing was done.
    """
    key = (id(obstacles), net_id)
    if key in _OWNPAD_LIFTED or key in _OWNPAD_VIA_LIFTED:
        return None
    cells = (getattr(pcb_data, '_graphic_own_pad_lift', None) or {}).get(net_id)
    vias = (getattr(pcb_data, '_graphic_own_pad_via_lift', None) or {}).get(net_id)
    did = False
    if cells is not None and len(cells):
        obstacles.remove_blocked_cell_spans_batch(cells)
        _lift_record(_OWNPAD_LIFTED, obstacles, net_id, cells)
        did = True
    if vias is not None and len(vias):
        obstacles.remove_blocked_via_spans_batch(vias)
        _lift_record(_OWNPAD_VIA_LIFTED, obstacles, net_id, vias)
        did = True
    return key if did else None


def release_own_pad_lift(obstacles, net_id, token):
    """Undo `ensure_own_pad_lift`. Safe to call with None."""
    if token is None:
        return
    cells = _lift_take(_OWNPAD_LIFTED, obstacles, net_id)
    if cells is not None and len(cells):
        obstacles.add_blocked_cell_spans_batch(cells)
    vias = _lift_take(_OWNPAD_VIA_LIFTED, obstacles, net_id)
    if vias is not None and len(vias):
        obstacles.add_blocked_via_spans_batch(vias)


def record_pair_paths(routed_net_paths: Dict, pair, result: Dict) -> None:
    """Record a routed pair's members in `routed_net_paths`, the set of routed
    nets the blocking analysis can name (`analyze_frontier_blocking`, which
    reads each member's copper off the board). A hybrid escape (#766) has no
    grid path, but its middle, legs and vias are copper a later pair can be
    blocked by, so its members are recorded with an empty path (#1736):
    unrecorded, a pair it sealed was told no routed net blocked it."""
    for nid, key in ((pair.p_net_id, 'p_path'), (pair.n_net_id, 'n_path')):
        path = result.get(key)
        if path:
            routed_net_paths[nid] = path
        elif result.get('hybrid_escape'):
            routed_net_paths[nid] = []


def record_diff_pair_success(
    pcb_data,
    result: Dict,
    pair,
    pair_name: str,
    config,
    remaining_net_ids: List[int],
    routed_net_ids: List[int],
    routed_net_paths: Dict,
    routed_results: Dict,
    diff_pair_by_net_id: Dict,
    track_proximity_cache: Dict,
    layer_map: Dict,
    working_obstacles=None,
    net_obstacles_cache: Dict = None,
):
    """
    Record a successful diff pair route.

    Args:
        pcb_data: PCB data structure
        result: Routing result dict
        pair: DiffPairNet object
        pair_name: Name of the diff pair
        config: Routing configuration
        remaining_net_ids: List of remaining net IDs (modified in place)
        routed_net_ids: List of routed net IDs (modified in place)
        routed_net_paths: Dict of routed paths (modified in place)
        routed_results: Dict of routed results (modified in place)
        diff_pair_by_net_id: Dict mapping net ID to (pair_name, pair)
        track_proximity_cache: Cache of track proximity costs
        layer_map: Layer name to index mapping
        working_obstacles / net_obstacles_cache: the run's persistent map and
            per-net cache (#806). When given, both members' entries are
            refreshed from the committed copper, the same contract
            record_single_ended_success's callers keep. None = no map.
    """
    add_route_to_pcb_data(pcb_data, result, debug_lines=config.debug_lines)
    # Every net the result put copper on: the pair's GND return vias ride
    # it on the return net (#806, committed_net_ids).
    from obstacle_cache import refresh_net_obstacles, committed_net_ids
    refresh_net_obstacles(working_obstacles, net_obstacles_cache, pcb_data,
                          config, committed_net_ids(result, (pair.p_net_id, pair.n_net_id)))

    if pair.p_net_id in remaining_net_ids:
        remaining_net_ids.remove(pair.p_net_id)
    if pair.n_net_id in remaining_net_ids:
        remaining_net_ids.remove(pair.n_net_id)

    routed_net_ids.append(pair.p_net_id)
    routed_net_ids.append(pair.n_net_id)

    # Compute and cache track proximity costs
    track_proximity_cache[pair.p_net_id] = compute_track_proximity_for_net(
        pcb_data, pair.p_net_id, config, layer_map)
    track_proximity_cache[pair.n_net_id] = compute_track_proximity_for_net(
        pcb_data, pair.n_net_id, config, layer_map)

    # Track paths for blocking analysis
    record_pair_paths(routed_net_paths, pair, result)

    # Track result for rip-up
    routed_results[pair.p_net_id] = result
    routed_results[pair.n_net_id] = result

    # Track pair mapping
    diff_pair_by_net_id[pair.p_net_id] = (pair_name, pair)
    diff_pair_by_net_id[pair.n_net_id] = (pair_name, pair)

    # #466: refresh the dynamic fragility field (no-op unless armed)
    from plane_fragility import fragility_on_copper_change
    fragility_on_copper_change(config, pcb_data,
                               result.get('new_segments'),
                               result.get('new_vias'))


def record_single_ended_success(
    pcb_data,
    result: Dict,
    net_id: int,
    config,
    remaining_net_ids: List[int],
    routed_net_ids: List[int],
    routed_net_paths: Dict,
    routed_results: Dict,
    track_proximity_cache: Dict,
    layer_map: Dict
):
    """
    Record a successful single-ended route.

    Args:
        pcb_data: PCB data structure
        result: Routing result dict
        net_id: Net ID that was routed
        config: Routing configuration
        remaining_net_ids: List of remaining net IDs (modified in place)
        routed_net_ids: List of routed net IDs (modified in place)
        routed_net_paths: Dict of routed paths (modified in place)
        routed_results: Dict of routed results (modified in place)
        track_proximity_cache: Cache of track proximity costs
        layer_map: Layer name to index mapping
    """
    add_route_to_pcb_data(pcb_data, result, debug_lines=config.debug_lines)

    if net_id in remaining_net_ids:
        remaining_net_ids.remove(net_id)

    routed_net_ids.append(net_id)

    # Track result
    routed_results[net_id] = result

    # Track path for blocking analysis
    if result.get('path'):
        routed_net_paths[net_id] = result['path']

    # Compute and cache track proximity costs
    track_proximity_cache[net_id] = compute_track_proximity_for_net(
        pcb_data, net_id, config, layer_map)

    # #466: the committed copper may have narrowed a pour -- refresh the
    # dynamic fragility field's dirty window (no-op unless armed).
    from plane_fragility import fragility_on_copper_change
    fragility_on_copper_change(config, pcb_data,
                               result.get('new_segments'),
                               result.get('new_vias'))

