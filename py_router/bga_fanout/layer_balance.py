"""
Layer rebalancing for BGA fanout routing.

Distributes routes evenly across available layers after initial assignment.
"""
from __future__ import annotations

from typing import List, Dict, Set, Tuple
from bga_fanout.types import FanoutRoute, edge_pair_barred, route_uid
from bga_fanout.collision import check_segment_collision, spacing_to
from bga_fanout.constants import MAX_REBALANCE_ITERATIONS, MAX_EDGE_PAIR_ITERATIONS


def _build_route_segments(route: FanoutRoute) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Build segment list for a route, including channel points for half-edge routes."""
    segs = []
    if route.channel_point:
        segs.append((route.pad_pos, route.channel_point))
        if route.channel_point2:
            segs.append((route.channel_point, route.channel_point2))
            segs.append((route.channel_point2, route.stub_end))
        else:
            segs.append((route.channel_point, route.stub_end))
    else:
        segs.append((route.pad_pos, route.stub_end))
    segs.append((route.stub_end, route.exit_pos))
    # The decorative end-jog (#149) is real emitted copper and moves with the
    # route: leaving it out let rebalance_layers place a route whose jog
    # (computed for the OLD layer's left/right convention) lands within
    # clearance of another net's jog on the destination layer -- two adjacent
    # 0.4mm-pitch balls' jogs converged to a 0.08mm gap (#254, eis U1).
    jog_end = getattr(route, 'jog_end', None)
    if jog_end:
        jog_ext = getattr(route, 'jog_extension', None)
        if jog_ext:
            segs.append((route.exit_pos, jog_ext))
            segs.append((jog_ext, jog_end))
        else:
            segs.append((route.exit_pos, jog_end))
    return segs


def _check_conflicts_on_layer(
    pair_routes_to_check: List[FanoutRoute],
    all_route_segs: List[Tuple[Tuple[float, float], Tuple[float, float]]],
    all_net_ids: Set[int],
    target_layer: str,
    routes: List[FanoutRoute],
    tracks: List[Dict],
    existing_tracks: List[Dict],
    min_spacing: float,
) -> bool:
    """Check if routes can move to target_layer without conflicts."""
    # Check against other routes on target layer
    for other in routes:
        if other in pair_routes_to_check or other.layer != target_layer:
            continue
        other_segs = _build_route_segments(other)
        for rs, re in all_route_segs:
            for os, oe in other_segs:
                if check_segment_collision(rs, re, os, oe, min_spacing):
                    return True

    # Check against existing tracks on target layer
    existing_on_layer = [e for e in existing_tracks if e['layer'] == target_layer]
    for existing in existing_on_layer:
        if existing.get('net_id') in all_net_ids:
            continue  # the nets' own copper (#1551)
        for seg_start, seg_end in all_route_segs:
            if check_segment_collision(seg_start, seg_end,
                                       existing['start'], existing['end'],
                                       spacing_to(existing, min_spacing)):
                return True

    # Check against new tracks already on target layer (from other nets)
    for track in tracks:
        if track['layer'] != target_layer:
            continue
        if track.get('net_id') in all_net_ids:
            continue  # Skip our own tracks
        for seg_start, seg_end in all_route_segs:
            if check_segment_collision(seg_start, seg_end,
                                       track['start'], track['end'],
                                       min_spacing):
                return True

    return False


def _move_route_tracks(moved: List[FanoutRoute], new_layer: str,
                       tracks: List[Dict]) -> None:
    """Move exactly these routes' tracks to new_layer, matched by route_uid
    (#508 finding 6), as their routes' layer has just moved.

    This used to flood-fill the net's copper from the routes' pads, which
    walks on into any same-net escape that touches it -- a neighbour link
    ends on its anchor's ball -- and moved that copper while its route kept
    the old layer. manage_vias places vias from the ROUTE's layer, so a link
    whose track had been carried off the top layer shipped with no via in
    its ball: copper connected to nothing, counted as escaped.
    """
    uids = {route_uid(r) for r in moved}
    for track in tracks:
        if track.get('route_uid') in uids:
            track['layer'] = new_layer


def rebalance_layers(
    routes: List[FanoutRoute],
    tracks: List[Dict],
    existing_tracks: List[Dict],
    layers: List[str],
    min_spacing: float,
    no_inner_top_layer=False,
) -> int:
    """
    Rebalance routes across layers for even distribution.

    Args:
        routes: List of FanoutRoute objects (will be modified in place)
        tracks: List of track dicts (will be modified in place)
        existing_tracks: List of existing track dicts (read-only)
        layers: List of available layer names
        min_spacing: Minimum spacing between tracks
        no_inner_top_layer: the inner balls kept off the top layer
            (types.top_layer_barred); a pair with one ball on the outer ring
            is not moved onto it when its inner ball is one of them

    Returns:
        Number of routes that were moved to different layers
    """
    if len(layers) <= 1:
        return 0

    all_layers = layers

    # Track original layers to count net changes at the end
    original_layers = {id(route): route.layer for route in routes}

    # Identify edge/half-edge pairs BEFORE rebalancing to protect some on F.Cu
    edge_pair_ids = set()
    for route in routes:
        if route.pair_id and route.is_edge:
            edge_pair_ids.add(route.pair_id)
    for route in routes:
        if route.pair_id:
            partner_routes = [r for r in routes if r.pair_id == route.pair_id and r is not route]
            if any(r.is_edge for r in partner_routes):
                edge_pair_ids.add(route.pair_id)
    off_top = {pid for pid in edge_pair_ids
               if edge_pair_barred(no_inner_top_layer, [r for r in routes if r.pair_id == pid])}

    # Categorize edge pairs by their escape direction (which edge they're on)
    edge_pairs_by_dir: Dict[str, List[Tuple[float, str]]] = {'left': [], 'right': [], 'up': [], 'down': []}
    seen_pairs = set()
    for route in routes:
        if route.pair_id in edge_pair_ids and route.is_edge and route.pair_id not in seen_pairs \
                and route.pair_id not in off_top:
            esc_dir = route.escape_dir
            if esc_dir and esc_dir in edge_pairs_by_dir:
                seen_pairs.add(route.pair_id)
                if esc_dir in ['left', 'right']:
                    pos = route.pad_pos[1]  # Y position
                else:
                    pos = route.pad_pos[0]  # X position
                edge_pairs_by_dir[esc_dir].append((pos, route.pair_id))

    # Sort each direction's pairs by position along the edge
    for d in edge_pairs_by_dir:
        edge_pairs_by_dir[d].sort(key=lambda x: x[0])

    # Calculate how many edge pairs should stay on F.Cu for balanced total routes
    total_routes = len(routes)
    avg_routes_per_layer = total_routes / len(all_layers)
    target_pairs_on_fcu = int(avg_routes_per_layer / 2 + 0.5)

    # Distribute target pairs evenly across edge directions
    directions = [d for d in ['up', 'down', 'left', 'right'] if edge_pairs_by_dir[d]]
    pairs_to_keep_per_dir = {}
    if directions:
        base_per_dir = target_pairs_on_fcu // len(directions)
        remainder = target_pairs_on_fcu % len(directions)
        for i, d in enumerate(directions):
            pairs_to_keep_per_dir[d] = min(base_per_dir + (1 if i < remainder else 0),
                                           len(edge_pairs_by_dir[d]))

    # Mark which pairs should stay on F.Cu - select evenly spaced pairs along each edge
    pairs_to_keep_on_fcu = set()
    for d, keep_count in pairs_to_keep_per_dir.items():
        pairs_on_edge = edge_pairs_by_dir[d]
        n = len(pairs_on_edge)
        if keep_count >= n:
            for _, pair_id in pairs_on_edge:
                pairs_to_keep_on_fcu.add(pair_id)
        elif keep_count > 0:
            for i in range(keep_count):
                idx = (i * (n - 1)) // (keep_count - 1) if keep_count > 1 else n // 2
                pairs_to_keep_on_fcu.add(pairs_on_edge[idx][1])

    # Cycle through target layers for better spatial distribution
    target_layer_idx = 0

    # Phase 1: General rebalancing
    for iteration in range(MAX_REBALANCE_ITERATIONS):
        # Count routes per layer
        layer_counts = {layer: 0 for layer in all_layers}
        for route in routes:
            if route.layer in layer_counts:
                layer_counts[route.layer] += 1

        if not any(layer_counts.values()):
            break

        # Find most crowded layer and check if balanced
        max_layer = max(all_layers, key=lambda l: layer_counts[l])
        min_count = min(layer_counts.values())
        max_count = layer_counts[max_layer]

        if max_count - min_count <= 1:
            break

        moved_one = False
        processed_pairs = set()

        for route in routes:
            if route.layer != max_layer:
                continue

            if route.pair_id:
                if route.pair_id in processed_pairs:
                    continue
                processed_pairs.add(route.pair_id)
                if route.pair_id in pairs_to_keep_on_fcu and max_layer == layers[0]:
                    continue
                pair_routes = [r for r in routes if r.pair_id == route.pair_id]
                if not all(r.layer == max_layer for r in pair_routes):
                    continue
            else:
                pair_routes = [route]

            # Build segments for all routes being moved
            all_route_segs = []
            all_net_ids = set()
            for r in pair_routes:
                all_route_segs.extend(_build_route_segments(r))
                all_net_ids.add(r.net_id)

            avg_count = sum(layer_counts.values()) / len(all_layers)

            for i in range(len(all_layers)):
                try_layer = all_layers[(target_layer_idx + i) % len(all_layers)]

                if try_layer == max_layer:
                    continue
                if layer_counts[try_layer] >= avg_count:
                    continue
                if try_layer == layers[0] and (not route.is_edge or route.pair_id in off_top):
                    continue

                if _check_conflicts_on_layer(pair_routes, all_route_segs, all_net_ids, try_layer,
                                             routes, tracks, existing_tracks, min_spacing):
                    continue

                for r in pair_routes:
                    r.layer = try_layer
                _move_route_tracks(pair_routes, try_layer, tracks)
                moved_one = True
                target_layer_idx = (target_layer_idx + 1) % len(all_layers)
                break

            if moved_one:
                break

        if not moved_one:
            break

    # Phase 2: Distribute remaining edge/half-edge pairs evenly across all layers
    if edge_pair_ids:
        for iteration in range(MAX_EDGE_PAIR_ITERATIONS):
            total_layer_counts = {layer: 0 for layer in all_layers}
            for route in routes:
                if route.layer in total_layer_counts:
                    total_layer_counts[route.layer] += 1

            # A pair on a layer outside the balance set (an overflow route the
            # greedy pass put on a costlier --layer-costs tier) is neither
            # counted nor moved, as in phase 1.
            edge_layer_counts = {layer: 0 for layer in all_layers}
            processed = set()
            for route in routes:
                if route.pair_id in edge_pair_ids and route.pair_id not in processed:
                    processed.add(route.pair_id)
                    if route.layer in edge_layer_counts:
                        edge_layer_counts[route.layer] += 1

            max_edge_layer = max(all_layers, key=lambda l: edge_layer_counts[l])
            min_edge_count = min(edge_layer_counts.values())

            if edge_layer_counts[max_edge_layer] - min_edge_count <= 1:
                break

            avg_total = sum(total_layer_counts.values()) / len(all_layers)

            moved_one = False
            processed_pairs = set()

            for route in routes:
                if route.pair_id not in edge_pair_ids:
                    continue
                if route.pair_id in processed_pairs:
                    continue
                if route.layer != max_edge_layer:
                    continue
                if route.pair_id in pairs_to_keep_on_fcu and max_edge_layer == layers[0]:
                    continue

                processed_pairs.add(route.pair_id)
                pair_routes = [r for r in routes if r.pair_id == route.pair_id]
                if not all(r.layer == max_edge_layer for r in pair_routes):
                    continue

                all_route_segs = []
                all_net_ids = set()
                for r in pair_routes:
                    all_route_segs.extend(_build_route_segments(r))
                    all_net_ids.add(r.net_id)

                candidate_layers = [l for l in all_layers if l != max_edge_layer and
                                    edge_layer_counts[l] < edge_layer_counts[max_edge_layer] and
                                    not (l == layers[0] and route.pair_id in off_top)]
                candidate_layers.sort(key=lambda l: (edge_layer_counts[l], total_layer_counts[l]))

                for try_layer in candidate_layers:
                    if total_layer_counts[try_layer] + len(pair_routes) > avg_total + 2:
                        continue

                    if not _check_conflicts_on_layer(pair_routes, all_route_segs, all_net_ids, try_layer,
                                                     routes, tracks, existing_tracks, min_spacing):
                        for r in pair_routes:
                            r.layer = try_layer
                        _move_route_tracks(pair_routes, try_layer, tracks)
                        moved_one = True
                        break

                if moved_one:
                    break

            if not moved_one:
                break

    # Count routes that ended up on a different layer than they started
    rebalanced_count = sum(1 for route in routes if route.layer != original_layers[id(route)])
    return rebalanced_count
