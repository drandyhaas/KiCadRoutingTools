"""
BGA Fanout Strategy - Creates escape routing for BGA packages.

The BGA fanout creates:
1. 45-degree stubs from each pad to a routing channel
2. Horizontal or vertical channel segments to exit the BGA boundary
3. Smart layer assignment to avoid collisions on same channel

Key features:
- Generic: works with any BGA package
- Collision-free: tracks on same channel use different layers
- Assumes pads have vias connecting all layers (so any layer can be used)
- Validates no overlapping segments are created
- Differential pair support: P/N pairs routed together on same layer
"""
from __future__ import annotations

import functools
import math
from typing import List, Dict, Tuple, Optional, Set
from collections import defaultdict, Counter
from contextlib import contextmanager

import sys
import os
import env_knobs
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import eight_ways
import routing_defaults as defaults
from kicad_parser import parse_kicad_pcb, Pad, Footprint, PCBData, find_components_by_type, pad_surface_layer
from net_queries import matches_net_filter, board_net_names
from mask_openings import laid_at, pad_asks
from list_nets import fab_floors, fab_floor_ladder, fab_floor_min, warn_fab_escalation  # noqa: F401
from list_nets import escalation_rungs
from kicad_writer import add_tracks_and_vias_to_pcb
from bga_fanout.types import (
    create_track,
    Channel,
    BGAGrid,
    DiffPairPads,
    FanoutRoute,
    route_uid,
    top_layer_barred,
)
from bga_fanout.layer_balance import rebalance_layers
from bga_fanout.layer_assignment import assign_layers_smart
from bga_fanout.grid import (
    analyze_bga_grid,
    ball_row_gap,
    dominant_ball,
    in_own_frame,
    staggered_lattice_diagnosis,
    calculate_channels,
    is_edge_pad,
)
from bga_fanout.geometry import (
    create_45_stub,
    calculate_exit_point,
    calculate_jog_end,
    clamp_via_to_pad,
    immovable_foreign_pads,
    resolve_immovable_refs,
    via_clears_pad_rects,
    PendingVias,
    thin_drill_to_clear,
    via_anchors_route,
)
from bga_fanout.escape import (
    find_escape_channel,
    find_diff_pair_escape,
    assign_pair_escapes,
)
from bga_fanout.reroute import (
    find_existing_fanouts,
    resolve_collisions,
    repair_pad_crossings,
    route_clear_of_foreign_pads,
    route_segments,
    clear_escapes_of_foreign_pads,
    pairs_in_the_way,
    segments_clear_of_pads,
    OwnBalls,
)
from obstacle_map import build_base_obstacle_map, build_layer_map
import rules_said
from progress_stages import a_run, loops, tick, upto
from routing_config import GridRouteConfig
from bga_fanout.collision import check_segment_collision
from bga_fanout.diff_pair import find_differential_pairs, own_pairs

# #472: nets deferred from fanout by the last generate_bga_fanout entry call
_direct_route_nets: Set[str] = set()
from bga_fanout.tracks import (
    detect_collisions,
    pair_self_collisions,
    board_copper_tracks,
    generate_tracks_from_routes,
)


# Public API
__all__ = [
    'generate_bga_fanout',
    'main',
    # Types re-exported for external use
    'BGAGrid',
    'Channel',
    'FanoutRoute',
    'DiffPairPads',
]


def calculate_jog_ends_for_routes(
    routes: List[FanoutRoute],
    layers: List[str],
    jog_length: float,
    track_width: float,
    diff_pair_gap: float,
    grid_step: float = 0.0,
    obstacles=None,
    cfg=None,
    layer_map: Dict[str, int] = None
) -> None:
    """
    Calculate jog_end positions for each route based on layer.

    For differential pairs, determines which track is on the outside of the bend
    and extends it appropriately to maintain spacing through the 45° turn.

    Modifies routes in-place, setting jog_end and jog_extension attributes.

    Args:
        routes: List of routes to process
        layers: Available routing layers
        jog_length: Length of the 45° jog at exit
        track_width: Track width
        diff_pair_gap: Gap between P and N traces
    """
    pair_spacing = track_width + diff_pair_gap  # Center-to-center spacing
    outside_leg = {}

    for route in routes:
        is_outside = False

        if route.pair_id:
            # Determine jog direction for this layer
            try:
                layer_idx = layers.index(route.layer)
            except ValueError:
                layer_idx = 0
            num_layers = len(layers)
            if num_layers <= 1:
                jog_direction = -1  # left
            else:
                layer_factor = layer_idx / (num_layers - 1)
                jog_direction = 2 * layer_factor - 1  # -1 = left, +1 = right

            # Determine if this route is on the outside of the bend
            if route.escape_dir in ['left', 'right']:
                # Horizontal escape, jog is in Y direction
                for other in routes:
                    if other.pair_id == route.pair_id and other is not route:
                        if route.escape_dir == 'right':
                            if jog_direction < 0:  # Jog goes up (-Y)
                                is_outside = route.exit_pos[1] > other.exit_pos[1]
                            else:  # Jog goes down (+Y)
                                is_outside = route.exit_pos[1] < other.exit_pos[1]
                        else:  # left
                            if jog_direction < 0:  # Jog goes down (+Y)
                                is_outside = route.exit_pos[1] < other.exit_pos[1]
                            else:  # Jog goes up (-Y)
                                is_outside = route.exit_pos[1] > other.exit_pos[1]
                        break
            else:
                # Vertical escape, jog is in X direction
                for other in routes:
                    if other.pair_id == route.pair_id and other is not route:
                        if route.escape_dir == 'down':
                            if jog_direction < 0:  # Jog goes right (+X)
                                is_outside = route.exit_pos[0] < other.exit_pos[0]
                            else:  # Jog goes left (-X)
                                is_outside = route.exit_pos[0] > other.exit_pos[0]
                        else:  # up
                            if jog_direction < 0:  # Jog goes left (-X)
                                is_outside = route.exit_pos[0] > other.exit_pos[0]
                            else:  # Jog goes right (+X)
                                is_outside = route.exit_pos[0] < other.exit_pos[0]
                        break

        jog_end, extension = calculate_jog_end(
            route.exit_pos,
            route.escape_dir,
            route.layer,
            layers,
            jog_length,
            is_diff_pair=route.pair_id is not None,
            is_outside_track=is_outside,
            pair_spacing=pair_spacing,
            grid_step=grid_step
        )
        route.jog_end = jog_end
        route.jog_extension = extension
        outside_leg[id(route)] = is_outside

    # A pair's two jog ends are snapped to the grid one at a time, so a pair
    # at pair spacing -- closer together than a grid step -- can have its
    # legs rounded toward each other. Such a pair keeps its exact jogs, whose
    # spacing the outside leg's extension holds through the 45.
    if grid_step > 0:
        from geometry_utils import segment_to_segment_distance
        from bga_fanout.reroute import route_segments
        legs_by_pair = defaultdict(list)
        for route in routes:
            if route.pair_id and route.jog_end is not None:
                legs_by_pair[route.pair_id].append(route)
        for legs in legs_by_pair.values():
            if len(legs) != 2 or legs[0].layer != legs[1].layer:
                continue
            gap = min(segment_to_segment_distance(*a['start'], *a['end'],
                                                  *b['start'], *b['end'])
                      for a in route_segments(legs[0])
                      for b in route_segments(legs[1]))
            if gap >= pair_spacing - 1e-6:
                continue
            for route in legs:
                route.jog_end, route.jog_extension = calculate_jog_end(
                    route.exit_pos, route.escape_dir, route.layer, layers,
                    jog_length, is_diff_pair=True,
                    is_outside_track=outside_leg[id(route)],
                    pair_spacing=pair_spacing, grid_step=0.0)

    for route in routes:
        jog_end, extension = route.jog_end, route.jog_extension
        # Issue #149 part 2: validate the decorative end-jog against the FULL
        # obstacle map (foreign pads + existing copper + vias) AT CREATION, and
        # drop it if it would extend into a foreign obstacle. The jog does not
        # affect connectivity, so dropping it is connectivity-safe and avoids the
        # reroute cascade of rejecting whole candidates.
        if obstacles is not None and jog_end is not None:
            tail = []
            if extension is not None:
                tail.append({'start': route.exit_pos, 'end': extension})
                tail.append({'start': extension, 'end': jog_end})
            else:
                tail.append({'start': route.exit_pos, 'end': jog_end})
            if not segments_clear_of_pads(tail, route.layer, obstacles, cfg, layer_map):
                route.jog_end = None
                route.jog_extension = None


def print_route_statistics(routes: List[FanoutRoute]) -> None:
    """Print statistics about the generated routes."""
    print(f"  Found {len(routes)} pads to fanout")
    paired_count = sum(1 for r in routes if r.pair_id is not None)
    print(f"    {paired_count} are part of differential pairs")

    # Print escape direction distribution
    escape_counts = defaultdict(int)
    for r in routes:
        escape_counts[r.escape_dir] += 1
    print(f"  Escape direction distribution:")
    for direction in ['left', 'right', 'up', 'down']:
        if escape_counts[direction] > 0:
            print(f"    {direction}: {escape_counts[direction]}")

    # Print all net names being fanned out
    net_names = sorted(set(r.pad.net_name for r in routes if r.pad.net_name))
    print(f"  Nets being fanned out:")
    for name in net_names:
        print(f"    {name}")


POSITION_TOLERANCE = 0.01  # mm tolerance for position comparisons


def count_diff_pair_shorts(tracks: List[Dict], min_spacing: float) -> Tuple[int, Set[str]]:
    """Count diff-pair-vs-diff-pair (Z-Z) shorts among fanout tracks.

    A Z-Z short is an overlap between segments of two DIFFERENT diff-pair
    pair_ids (both non-None) on the SAME layer, within min_spacing.

    Returns (count_of_unordered_pair_id_combinations, set_of_involved_pair_ids).
    """
    short_combos: Set[Tuple[str, str]] = set()
    involved: Set[str] = set()
    for i, t1 in enumerate(tracks):
        pid1 = t1.get('pair_id')
        if not pid1:
            continue
        for t2 in tracks[i + 1:]:
            pid2 = t2.get('pair_id')
            if not pid2 or pid1 == pid2:
                continue
            if t1['layer'] != t2['layer']:
                continue
            if check_segment_collision(t1['start'], t1['end'],
                                       t2['start'], t2['end'],
                                       min_spacing):
                short_combos.add(tuple(sorted((pid1, pid2))))
                involved.add(pid1)
                involved.add(pid2)
    return len(short_combos), involved


def reassign_on_channel_pads(
    routes: List[FanoutRoute],
    channels: List[Channel],
    grid: BGAGrid,
    num_layers: int,
    exit_margin: float,
    footprint: 'Footprint' = None
) -> int:
    """
    Reassign on-channel pads to adjacent channels when their straight path is blocked.

    When a pad is exactly on a channel (stub_end == pad_pos), a straight track
    to the exit may pass through other pads. This function checks each on-channel
    pad for blocking pads and assigns jogs to adjacent channels as needed.

    Through-hole pads (including unconnected ones) block tracks on all layers,
    so we need to consider ALL pads in the footprint as potential blockers.

    Args:
        routes: List of routes (modified in-place)
        channels: Available routing channels
        grid: BGA grid info
        num_layers: Number of available layers (unused but kept for API compatibility)
        exit_margin: Distance past BGA boundary
        footprint: The footprint containing all pads (including unconnected)

    Returns:
        Number of routes reassigned to adjacent channels
    """
    reassigned = 0

    # Build a set of all pad positions - use footprint pads if available (includes unconnected)
    # otherwise fall back to route pad positions
    all_pad_positions = set()
    if footprint is not None:
        for pad in footprint.pads:
            px = round(pad.global_x, 3)
            py = round(pad.global_y, 3)
            all_pad_positions.add((px, py))
    else:
        for route in routes:
            # Round to avoid floating point issues
            px = round(route.pad_pos[0], 3)
            py = round(route.pad_pos[1], 3)
            all_pad_positions.add((px, py))

    # Find on-channel pads (zero-length stubs) that need to be reassigned
    routes_to_reassign = []
    for route in routes:
        if route.is_edge or route.pair_id is not None:
            continue
        dx = abs(route.stub_end[0] - route.pad_pos[0])
        dy = abs(route.stub_end[1] - route.pad_pos[1])
        if dx >= POSITION_TOLERANCE or dy >= POSITION_TOLERANCE:
            continue  # Not an on-channel pad

        if route.channel is None:
            continue

        # Check if there are any pads blocking the straight path to exit
        has_blocking_pad = False
        px, py = route.pad_pos

        if route.escape_dir == 'left':
            # Check for pads at same Y but smaller X (between pad and left exit)
            for other_x, other_y in all_pad_positions:
                if abs(other_y - py) < POSITION_TOLERANCE and other_x < px - POSITION_TOLERANCE:
                    has_blocking_pad = True
                    break
        elif route.escape_dir == 'right':
            # Check for pads at same Y but larger X
            for other_x, other_y in all_pad_positions:
                if abs(other_y - py) < POSITION_TOLERANCE and other_x > px + POSITION_TOLERANCE:
                    has_blocking_pad = True
                    break
        elif route.escape_dir == 'up':
            # Check for pads at same X but smaller Y
            for other_x, other_y in all_pad_positions:
                if abs(other_x - px) < POSITION_TOLERANCE and other_y < py - POSITION_TOLERANCE:
                    has_blocking_pad = True
                    break
        else:  # down
            # Check for pads at same X but larger Y
            for other_x, other_y in all_pad_positions:
                if abs(other_x - px) < POSITION_TOLERANCE and other_y > py + POSITION_TOLERANCE:
                    has_blocking_pad = True
                    break

        if has_blocking_pad:
            routes_to_reassign.append(route)

    if not routes_to_reassign:
        return 0

    # Reassign each blocked route to an adjacent channel
    # Sort h_channels and v_channels once for efficiency
    h_channels = sorted([c for c in channels if c.orientation == 'horizontal'],
                       key=lambda c: c.position)
    v_channels = sorted([c for c in channels if c.orientation == 'vertical'],
                       key=lambda c: c.position)

    for route in routes_to_reassign:
        orientation = route.channel.orientation
        channel_pos = route.channel.position
        escape_dir = route.escape_dir

        if orientation == 'horizontal':
            # Find current channel index
            current_idx = None
            for i, c in enumerate(h_channels):
                if abs(c.position - channel_pos) < POSITION_TOLERANCE:
                    current_idx = i
                    break

            if current_idx is None:
                continue

            # Determine which adjacent channel to use based on pad position relative to grid center
            # Pads above center jog down, pads below center jog up
            if route.pad_pos[1] < grid.center_y:
                # Pad is above center, jog down (higher Y = higher index)
                new_idx = current_idx + 1
            else:
                # Pad is below center, jog up (lower Y = lower index)
                new_idx = current_idx - 1

            # Bounds check and fallback
            if new_idx < 0:
                new_idx = current_idx + 1
            elif new_idx >= len(h_channels):
                new_idx = current_idx - 1

            if new_idx < 0 or new_idx >= len(h_channels):
                continue  # No valid adjacent channel

            new_channel = h_channels[new_idx]

            # Create 45° jog from pad to new channel
            dy = new_channel.position - route.pad_pos[1]
            if escape_dir == 'right':
                dx = abs(dy)  # Move right while jogging
            else:  # left
                dx = -abs(dy)  # Move left while jogging

            jog_point = (route.pad_pos[0] + dx, new_channel.position)

            # Calculate new exit position
            if escape_dir == 'right':
                new_exit = (grid.max_x + exit_margin, new_channel.position)
            else:  # left
                new_exit = (grid.min_x - exit_margin, new_channel.position)

            # Update route
            route.stub_end = route.pad_pos  # No initial stub
            route.pre_channel_jog = jog_point
            route.exit_pos = new_exit
            route.channel = new_channel
            reassigned += 1

        else:  # vertical channels
            # Find current channel index
            current_idx = None
            for i, c in enumerate(v_channels):
                if abs(c.position - channel_pos) < POSITION_TOLERANCE:
                    current_idx = i
                    break

            if current_idx is None:
                continue

            # Determine which adjacent channel to use based on pad position relative to grid center
            # Pads left of center jog right, pads right of center jog left
            if route.pad_pos[0] < grid.center_x:
                # Pad is left of center, jog right (higher X = higher index)
                new_idx = current_idx + 1
            else:
                # Pad is right of center, jog left (lower X = lower index)
                new_idx = current_idx - 1

            # Bounds check and fallback
            if new_idx < 0:
                new_idx = current_idx + 1
            elif new_idx >= len(v_channels):
                new_idx = current_idx - 1

            if new_idx < 0 or new_idx >= len(v_channels):
                continue

            new_channel = v_channels[new_idx]

            # Create 45° jog from pad to new channel
            dx = new_channel.position - route.pad_pos[0]
            if escape_dir == 'down':
                dy = abs(dx)  # Move down while jogging
            else:  # up
                dy = -abs(dx)  # Move up while jogging

            jog_point = (new_channel.position, route.pad_pos[1] + dy)

            # Calculate new exit position
            if escape_dir == 'down':
                new_exit = (new_channel.position, grid.max_y + exit_margin)
            else:  # up
                new_exit = (new_channel.position, grid.min_y - exit_margin)

            # Update route
            route.stub_end = route.pad_pos
            route.pre_channel_jog = jog_point
            route.exit_pos = new_exit
            route.channel = new_channel
            reassigned += 1

    return reassigned


def connect_adjacent_same_net_pads(
    routes: List[FanoutRoute],
    grid: BGAGrid,
    track_width: float,
    clearance: float
) -> int:
    """
    Connect adjacent pads on the same net directly instead of separate fanouts.

    When two pads on the same net are adjacent (within 1 pitch), one can connect
    directly to the other's fanout instead of having its own full fanout to the
    BGA boundary. This simplifies routing by avoiding disconnected stubs.

    Args:
        routes: List of routes (modified in-place)
        grid: BGA grid info
        track_width: Track width for clearance calculations
        clearance: Minimum clearance between tracks

    Returns:
        Number of routes modified to connect to neighbors
    """
    # Group routes by net_id
    routes_by_net: Dict[int, List[FanoutRoute]] = {}
    for route in routes:
        net_id = route.net_id
        if net_id not in routes_by_net:
            routes_by_net[net_id] = []
        routes_by_net[net_id].append(route)

    connected = 0
    pitch = max(grid.pitch_x, grid.pitch_y)
    adjacency_threshold = pitch * 1.5  # Adjacent = within ~1.5 pitch

    for net_id, net_routes in routes_by_net.items():
        if len(net_routes) < 2:
            continue

        # Find adjacent pairs
        # Keep track of which routes have been connected as "secondary"
        connected_as_secondary = set()

        for i, route1 in enumerate(net_routes):
            if i in connected_as_secondary:
                continue

            for j, route2 in enumerate(net_routes[i+1:], i+1):
                if j in connected_as_secondary:
                    continue

                # Check if pads are adjacent
                dx = abs(route1.pad_pos[0] - route2.pad_pos[0])
                dy = abs(route1.pad_pos[1] - route2.pad_pos[1])
                dist = (dx**2 + dy**2) ** 0.5

                if dist > adjacency_threshold:
                    continue

                # Pads are adjacent - connect route2 directly to route1's pad
                # Use a simple direct connection (may be diagonal)
                # The "secondary" route just goes pad2 -> pad1 (no fanout)

                # Mark route2 as connecting to route1
                # Set route2's exit to route1's pad position
                # This creates a short link between the two pads, by one turn
                # where they stand at no multiple of 45°
                route2.stub_end = eight_ways.turn_of(route2.pad_pos, route1.pad_pos)[0]
                route2.exit_pos = route1.pad_pos
                route2.channel = None  # No channel needed
                route2.is_edge = True  # Treat as edge (direct connection)
                route2.neighbor_connection = True  # Mark as neighbor connection
                route2.neighbor_pad = route1.pad
                # Use same layer as route1 for the connection
                route2.layer = route1.layer

                connected_as_secondary.add(j)
                connected += 1

    return connected


def link_via_site(route: FanoutRoute, top_layer: str):
    """(pad, position) of the ball a neighbour link ENDS on, when the link
    needs a via there: it runs off the top layer, where that ball's copper
    is only reachable through a via. None for every other route."""
    if route.layer == top_layer or not getattr(route, 'neighbor_connection', False) \
            or getattr(route, 'neighbor_pad', None) is None:
        return None
    return route.neighbor_pad, route.exit_pos


def create_single_ended_route(
    pad: Pad,
    grid: BGAGrid,
    channels: List[Channel],
    layers: List[str],
    exit_margin: float,
    force_orientation: Optional[str] = None,
    preferred_dir: Optional[str] = None
) -> FanoutRoute:
    """
    Create a route for a single-ended (non-differential) signal.

    Args:
        pad: The pad to route
        grid: BGA grid parameters
        channels: Available routing channels
        layers: Available routing layers
        exit_margin: Distance past BGA boundary
        force_orientation: If set, force 'horizontal' or 'vertical' escape

    Returns:
        FanoutRoute for this pad
    """
    channel, escape_dir = find_escape_channel(
        pad.global_x, pad.global_y, grid, channels,
        force_orientation=force_orientation,
        preferred_dir=preferred_dir
    )
    is_edge = channel is None

    if is_edge:
        if escape_dir == 'right':
            exit_pos = (grid.max_x + exit_margin, pad.global_y)
        elif escape_dir == 'left':
            exit_pos = (grid.min_x - exit_margin, pad.global_y)
        elif escape_dir == 'down':
            exit_pos = (pad.global_x, grid.max_y + exit_margin)
        else:  # up
            exit_pos = (pad.global_x, grid.min_y - exit_margin)
        stub_end = exit_pos
    else:
        stub_end = create_45_stub(pad.global_x, pad.global_y, channel, escape_dir)
        exit_pos = calculate_exit_point(stub_end, channel, escape_dir, grid, exit_margin)

    return FanoutRoute(
        pad=pad,
        pad_pos=(pad.global_x, pad.global_y),
        stub_end=stub_end,
        exit_pos=exit_pos,
        channel=channel,
        escape_dir=escape_dir,
        is_edge=is_edge,
        layer=layers[0],
        pair_id=None,
        is_p=True
    )


#: #2106: the hole-to-hole floor(s) this run's via sites were spaced at,
#: ``(floor, declared, source)`` per distinct floor
#: (`list_nets.resolve_fanout_hole_to_hole`), in the order first resolved.
#: Cleared per call; `list_nets.hole_floor_used` of it is what the step's
#: writeback records as min_hole_to_hole (fanout_fix_kwargs), on both fronts.
#: Also the once-per-run announcement record: `manage_vias` runs once per
#: RETRY pass and the floor cannot change between them.
LAST_HOLE_TO_HOLE: List[Tuple[float, float, str]] = []

#: the clearance and the track width the last fan-out laid its copper at, raised
#: to the rules it raises them to, for its report (`fanout_rules`)
LAST_LAID_AT: Dict[str, float] = {}


#: What `manage_vias` said of the nets a rule allows no via (`rules_said.once`)
_BAN_SAID: Set[tuple] = set()


def _board_copper(pcb_data, net_ids):
    """(vias, tracks) as ball_has_copper takes them: the BOARD's copper of these nets. A rescue asking whether a ball
    is still bare must count it with its own call's -- in the escape-priority second pass the first pass's copper is
    on the board, and a ball it escaped read as bare there and was escaped again (zynq_ad9364 U1: VCC_3V3's B6, two
    exits side by side)."""
    vs = [{'x': v.x, 'y': v.y, 'size': v.size, 'net_id': v.net_id} for v in pcb_data.vias if v.net_id in net_ids]
    ts = [{'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y), 'layer': s.layer, 'net_id': s.net_id}
          for s in pcb_data.segments if s.net_id in net_ids]
    return vs, ts


def ball_has_copper(pad, vias, tracks, track_width: float = 0.0) -> bool:
    """Is this ball connected by copper THIS PASS placed?

    Layer-aware: an SMD ball is connected by a net VIA that REACHES it (a via
    spans every layer) or by a net track ENDPOINT on its own layer -- copper
    merely crossing the pad on an inner layer is not a connection. Drilled or
    '*.Cu' balls conduct on every layer.

    The two arms ask different questions on purpose, and the difference is the
    #854 fix:

    * The VIA arm asks REACH (``via_anchors_route``). It used to ask
      ``max(size_x, size_y) / 2 + 0.01`` in BOTH axes -- the scalar-radius shape
      PR #852's review removed from ``PendingVias.verdict``, surviving here as
      the DOWNSTREAM ball-anchor test that rule appeals to by name. Two graders
      agreeing in the wrong direction is why the stranding was silent: on the
      issue's own repro that tolerance is 0.51mm, so a ball whose only via sat
      0.4mm away read as ANCHORED and ``_strap_unescaped_extras`` never strapped
      it.
    * The TRACK arm keeps the pad-box tolerance. "Is there a track endpoint at
      this pad" is a different question, and an endpoint anywhere on the pad
      copper does connect it.

    Module-level rather than a closure because a predicate nothing can call is
    a predicate nothing tests: as a closure it survived a mutation that reverted
    the via arm to the old box.
    """
    if any(v['net_id'] == pad.net_id
           and via_anchors_route(v['x'], v['y'], v.get('size') or 0.0,
                                 (pad.global_x, pad.global_y), track_width)
           for v in vias):
        return True
    tol = max(pad.size_x, pad.size_y) / 2 + 0.01
    pad_layer = None
    for lay in (pad.layers or []):
        if lay.endswith('.Cu') and not lay.startswith('*'):
            pad_layer = lay
            break
    any_layer = pad_layer is None or (pad.drill or 0) > 0
    return any(
        t['net_id'] == pad.net_id
        and (any_layer or t['layer'] == pad_layer) and (
            (abs(t['start'][0] - pad.global_x) < tol
             and abs(t['start'][1] - pad.global_y) < tol)
            or (abs(t['end'][0] - pad.global_x) < tol
                and abs(t['end'][1] - pad.global_y) < tol))
        for t in tracks)



def unserved_nets(footprint, pcb_data, names, tracks, vias,
                  track_width: float = 0.0) -> List[str]:
    """The nets of `names` (a fanout's failed list) still UNESCAPED: one of
    their pads on `footprint` has no copper (ball_has_copper, over this run's
    `tracks`/`vias` and the board's own copper of those nets). In first-seen
    order, once each.

    The engines record a failure per ROUTE, so a multi-ball net (a rail)
    whose one given-up route's ball is still served -- by another route, a
    strap, a via -- was reported unescaped: daisho U1's summary listed V1P2,
    every one of whose 50 balls had copper, and counted it as both escaped
    and failed. A name with no pad on the part is kept (nothing says it
    escaped)."""
    if not names:
        return []
    want = set(names)
    pads: Dict[str, List] = {}
    for p in footprint.pads:
        if p.net_id and p.net_name in want:
            pads.setdefault(p.net_name, []).append(p)
    ids = {p.net_id for ps in pads.values() for p in ps}
    t_all = [t for t in tracks if t.get('net_id') in ids] + [
        {'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y),
         'layer': s.layer, 'net_id': s.net_id}
        for s in pcb_data.segments if s.net_id in ids]
    v_all = [v for v in vias if v.get('net_id') in ids] + [
        {'x': v.x, 'y': v.y, 'size': v.size, 'net_id': v.net_id}
        for v in pcb_data.vias if v.net_id in ids]
    out: List[str] = []
    for n in names:
        if n in out:
            continue
        ps = pads.get(n)
        if not ps or not all(ball_has_copper(p, v_all, t_all, track_width) for p in ps):
            out.append(n)
    return out

def manage_vias(
    routes: List[FanoutRoute],
    pcb_data: 'PCBData',
    top_layer: str,
    via_size: float,
    via_drill: float,
    clearance: float,
    track_width: float = 0.0,
    hole_to_hole_clearance: Optional[float] = None,
    ask: bool = False,
) -> Tuple[List[Dict], List[Dict], List['FanoutRoute']]:
    """
    Manage vias for fanout routes.

    Determines which vias need to be added (for routes on non-top layers)
    and which can be removed (for routes on top layer).

    Args:
        routes: List of FanoutRoute objects
        pcb_data: PCB data containing existing vias
        top_layer: Name of the top layer (e.g., 'F.Cu')
        via_size: Size of vias to add
        via_drill: Drill size for vias
        clearance: Minimum clearance between vias
        track_width: Width of the tracks these routes emit. Only the same-net
            via-merge (#854) uses it: a committed via serves another route
            when it reaches that route's track start at via_radius +
            track_width / 2. 0 (the default) means "the via's copper only" --
            the conservative reading, correct for a caller that does not know
            the width.
        ask: Only whether the vias may stand: nothing is said or recorded.

    Returns:
        Tuple of (vias_to_add, vias_to_remove, via_blocked_routes)

    D10's SELF-BLINDNESS, CLOSED HERE (#620). `vias_to_add` was appended to
    below and never read back, and BOTH guards that gate an append iterate
    `pcb_data.vias` only: `would_overlap_existing_via` and
    `via_in_pad_conflict`'s drill loop. So two vias added in ONE call were
    never tested against each other. `PendingVias` (bga_fanout/geometry.py) is
    the missing half, and its docstring argues what it tests -- the drill
    always, the ring only for a via the clamp could not fit inside its pad --
    from a sweep rather than from first principles.

    The impact, which the issue deliberately left UNMEASURED, is measured now:
    on an empty board two 0.30mm-pitch balls with 0.25mm pads ship holes
    0.15mm apart against a 0.20mm fab floor, `added=2 blocked=0`, and two
    coincident same-net balls ship TWO `(via ...)` s-exprs at one point. The
    issue's own worked example -- 0.5mm pitch, via 0.45, clearance 0.1 -- was
    right to hedge: `clamp_via_to_pad` shrinks that via to the ball pad first
    and the pair is legal. **No board in this repo reaches the refusal branch
    at CLI defaults**, which is why the evidence is a constructed fixture and
    the corpus arms are a safety check, not a headline.

    The cost is stated where it is paid: a refusal drops the escape (see the
    #756 block below), so the conflict branch descends the fab drill ladder
    before giving one up, and `--fab-overrides` -- which collapses that ladder
    to one hard rung -- cannot descend at all. That is the configuration the
    #620 contributor measured as pure loss, and their measurement is why this
    has a ladder and a same-site rule at all.

    THREE RESIDUALS, named rather than hidden. An adversarial review found the
    second and third; all are deterministic, none is a correctness bug, and
    each costs escapes in a case no in-repo board reaches.

    1. A conflict is resolved against the vias committed SO FAR, while the two
       whole-net drops that run after this function returns (`esc_dropped`, and
       the via-vs-foreign-track pass) can later delete a via a refusal was
       measured against. Twins are immune -- same net, dropped together -- but
       a distinct-pair loser is not recoverable once its tracks are gone.
    2. The loser of a conflict is whichever route arrives LATER, with no
       tiebreak. Route order is a deterministic list order, so the output is
       reproducible, but it is not escape-maximising: three balls in a row at
       0.30mm pitch keep 2 escapes in four of six route permutations and 1 in
       the two that place the middle ball first.
    3. A refusal costs the net's WHOLE fanout, not the one ball, because the
       caller drops every route of a blocked net (the #508 coherence rule at
       this function's call site). The disclosure below says so.

    `via_in_pad_conflict`'s drill floor was the OTHER gap here -- priced at
    the flat `routing_defaults.HOLE_TO_HOLE_CLEARANCE` rather than the
    board's own `min_hole_to_hole`, the D9/D11 substitute-a-constant class.
    **Closed by #756**, in the shape `qfn_fanout` and `underpad.py` already
    use: board-first through `list_nets.board_floor`, wrapped raise-only at
    the fab floor. Both of its arms take that one number; it deliberately does
    NOT adopt the 0.45 `pad_hole_to_hole` the via-nudge charges for the same
    via-drill-to-pad-drill pair (see the comment at the resolution site).

    **The cost, which the via-nudge half does not pay:** a refusal here
    DROPS the escape rather than searching again, so a tighter floor can
    turn an escaped ball into a failed net. The via-nudge answers that with
    a two-rung ladder; this pass had no second rung to descend to. Stated
    at the resolution site with the numbers. #620 gives the SAME-CALL arm one
    (`thin_drill_to_clear`); the board-facing arm above still has none, so a
    board declaration can still refuse an escape outright.
    """
    def find_nearby_via(x: float, y: float, net_id: int, max_dist: float):
        """Find an existing via on the same net within max_dist of position."""
        for via in pcb_data.vias:
            if via.net_id != net_id:
                continue
            dist = math.sqrt((via.x - x)**2 + (via.y - y)**2)
            if dist <= max_dist:
                return via
        return None

    def would_overlap_existing_via(x: float, y: float, new_via_size: float) -> bool:
        """Check if a new via at (x,y) would overlap within clearance of any existing via."""
        for via in pcb_data.vias:
            dist = math.sqrt((via.x - x)**2 + (via.y - y)**2)
            min_dist = (via.size / 2) + (new_via_size / 2) + clearance
            if dist < min_dist:
                return True
        return False

    # #370 B4: physical validation the body-overlap test above misses,
    # mirroring check_drc / _bare_pad_pair_vias_fit. Precomputed once: pads
    # are static and manage_vias runs before any of ITS vias exist.
    from kicad_parser import pad_drill_capsule
    # #756: DRILL FLOOR, board-first and RAISE-only. `via_in_pad_conflict`
    # below spaced every drill it places at the flat HOLE_TO_HOLE_CLEARANCE and
    # read the board nowhere -- the gap this function's own docstring named as
    # "the D9/D11 substitute-a-constant class, unclosed here". So a board
    # declaring min_hole_to_hole 0.3 got its via-in-pad drills spaced at 0.2,
    # while check_drc graded them at 0.3 (`_pin_up`, check_drc.py:3686) and
    # flagged the pairs this pass had just placed.
    #
    # One rule for this pass, `underpad.py` and qfn_fanout's underpad escape
    # since #2106 (`list_nets.resolve_fanout_hole_to_hole`).
    # RAISE-ONLY IN THE CODE, not only in this comment: `board_floor`
    # is board-AUTHORITATIVE and will happily hand back a declared 0.10, so
    # the fab floor is wrapped in explicitly.
    #
    # A REFUSAL HERE DROPS THE ESCAPE, and that is the cost of the
    # board-first read. Unlike the via-nudge -- which re-sweeps at the fab
    # floor rather than abandon a repair -- `via_in_pad_conflict`'s reason
    # sends the route to `via_blocked_routes`, whose tracks are removed and
    # whose net joins `failed_nets`. So a tighter floor can turn an escaped
    # ball into a failed net whenever it is the only thing refusing it.
    # Measured on this file's own rig shape: a foreign 0.30 pad drill at
    # 0.45mm separation is ADDED on a board declaring nothing and BLOCKED on
    # one declaring 0.25.
    #
    # ON A REAL BOARD IT IS INERT, and the honest way to say that is a
    # HEAD-vs-BASE comparison rather than a 0.20-vs-0.30 one. An independent
    # re-measurement ran `bga_fanout.py -c U4` on orangecrab_ext_pll with a
    # planted project at 0.20 and at 0.30: the two DECLARATIONS differ (2
    # tracks / 12 vias vs 1 / 12), but that difference is PRE-EXISTING --
    # `underpad.py` already read the board -- and running the same pair on
    # the base tree gives byte-identical summaries on both arms. So #756's
    # change to THIS function is inert there. An earlier version of this
    # comment cited '9 tracks, 20 vias on both arms', which does not
    # reproduce and compared the wrong pair.
    #
    # A ladder like the via-nudge's would need this pass to have a second
    # rung to descend to, and it does not.
    #
    # NARROW ON PURPOSE. Both arms keep the 0.20 `hole_to_hole` fab term; this
    # does NOT adopt the 0.45 `pad_hole_to_hole` that
    # placement/fanout_clearance's via-nudge charges for the very same
    # via-drill-to-pad-drill pair. The two passes disagree by 0.25mm about that
    # pair and #756 reconciles neither: doing so would move keep-outs on every
    # fine-pitch BGA via-in-pad escape and needs its own before/after. Named
    # here rather than silently unified.
    #
    # Layer count off `board_info`, matching the `copper` this function already
    # derives for `fab_floor_ladder` below -- one board, one count.
    #
    # #2106: ONE resolver for every fan-out engine (`list_nets.
    # resolve_fanout_hole_to_hole`): the caller's floor (#1070: the route
    # step's rescue; the fanout CLIs' --hole-to-hole-clearance and the GUI
    # tab's), else the board's own min_hole_to_hole, else the fixed default,
    # raised to the fab floor. An unsaved board (`source_path` "") is not read:
    # `board_floor("")` would read a project beside the process CWD. Recorded
    # in LAST_HOLE_TO_HOLE, which the step's writeback reads, and announced
    # once per run with its source -- only when there are routes to place
    # (`manage_vias([])` is a real call shape).
    from list_nets import resolve_fanout_hole_to_hole
    _cu_n = len(getattr(pcb_data.board_info, 'copper_layers', None) or []) or 4
    _h2h, _h2h_decl, _h2h_src = resolve_fanout_hole_to_hole(
        pcb_data, hole_to_hole_clearance, _cu_n,
        said=LAST_HOLE_TO_HOLE if routes and not ask else None)
    drill_capsules = []
    for _pads in pcb_data.pads_by_net.values():
        for _p in _pads:
            if (getattr(_p, 'drill', 0) or 0) > 0:
                drill_capsules.append(pad_drill_capsule(_p))

    from check_drc import (BoardEdgeGate, FilledCopperGate,
                           laid_copper_edge_clearance)
    _edge_gate = BoardEdgeGate(pcb_data, laid_copper_edge_clearance(pcb_data, clearance))
    _filled_gate = FilledCopperGate(pcb_data)
    from check_drc import HoleRuleGate
    from bga_fanout.geometry import moved_later
    _hole_gate = HoleRuleGate(pcb_data, later=moved_later(pcb_data))        # #1853
    from net_keepouts import via_ban_rule
    _banned = {}                               # {net name: the rule that allows its net no via}

    def via_in_pad_conflict(x, y, v_size, v_drill, net_id):
        """Reason a via physically cannot go at (x, y), or None (#370 B4):

        * drill hole-to-hole vs EVERY existing via and TH/NPTH pad drill --
          net-INDEPENDENT, exactly the fab floor (same-net drill overlap is
          still a fab violation, #282); slot/offset drills via the capsule;
        * the via ring vs foreign tracks on ANY layer (a through via's
          barrel spans every copper layer).
        """
        vdr = (v_drill or 0.0) / 2.0
        for ov in pcb_data.vias:
            if math.hypot(ov.x - x, ov.y - y) < \
                    vdr + (getattr(ov, 'drill', 0) or 0) / 2.0 \
                    + _h2h - 1e-6:
                return "drill hole-to-hole vs an existing via"
        for (c1x, c1y), (c2x, c2y), prad in drill_capsules:
            ddx, ddy = c2x - c1x, c2y - c1y
            L2 = ddx * ddx + ddy * ddy
            if L2 > 0:
                t = max(0.0, min(1.0, ((x - c1x) * ddx + (y - c1y) * ddy) / L2))
                d = math.hypot(x - (c1x + t * ddx), y - (c1y + t * ddy))
            else:
                d = math.hypot(x - c1x, y - c1y)
            if d < vdr + prad + _h2h - 1e-6:
                return "drill hole-to-hole vs a pad drill"
        vr = v_size / 2.0
        # #1677, #1682: the board's edges and a filled graphic's interior,
        # which the stroke loop below cannot see.
        if _edge_gate.via_refused(x, y, v_size):
            return "via ring vs the board edge"
        if _filled_gate.via_hit(x, y, v_size, net_id, clearance) is not None:
            return "via in a foreign filled graphic"
        if _hole_gate and _hole_gate.via_why(x, y, v_size, v_drill or 0.0, net_id):
            return "via vs a hole_clearance rule"
        for s in pcb_data.segments:
            if s.net_id == net_id:
                continue
            need = vr + (s.width or 0.0) / 2.0 + clearance - 1e-6
            if (x < min(s.start_x, s.end_x) - need or
                    x > max(s.start_x, s.end_x) + need or
                    y < min(s.start_y, s.end_y) - need or
                    y > max(s.start_y, s.end_y) + need):
                continue
            ddx, ddy = s.end_x - s.start_x, s.end_y - s.start_y
            L2 = ddx * ddx + ddy * ddy
            if L2 > 0:
                t = max(0.0, min(1.0, ((x - s.start_x) * ddx
                                       + (y - s.start_y) * ddy) / L2))
                d = math.hypot(x - (s.start_x + t * ddx),
                               y - (s.start_y + t * ddy))
            else:
                d = math.hypot(x - s.start_x, y - s.start_y)
            if d < need:
                return "via ring grazes a foreign track"
        return None

    vias_to_add: List[Dict] = []
    vias_to_remove: List[Dict] = []
    via_blocked_routes: List['FanoutRoute'] = []
    if _hole_gate:
        _hole_gate.watch(vias=vias_to_add)     # #1853: a later via sees their holes

    # Pads no later step can move (locked parts, connectors, test points --
    # #253): a via-in-pad must clear them on EVERY layer, because a through
    # via's ring exists on all of them (a back-side connector pad under the
    # ball field is invisible to the per-layer track checks). Movable caps are
    # deliberately absent: place_fanout_clearance moves them off the vias.
    exclude_ref = routes[0].pad.component_ref if routes else ''
    immovable_pads = immovable_foreign_pads(pcb_data, exclude_ref)
    # ...and an NPTH hole among them holds the via's copper off its wall at
    # the board's declared copper-to-hole floor, as check_drc grades it.
    from obstacle_map import resolve_hole_clearance
    _hole_clr = resolve_hole_clearance(pcb_data, None)

    # Fab floors for the via-in-pad clamp (#202): floor is a board property
    # (2- vs 4-layer), so key off the board's total copper count. Pass the active
    # fab-tier ladder so the clamp escalates standard->advanced when a sub-0.45mm
    # pad can't take the standard via (issue #237).
    copper = len(getattr(pcb_data.board_info, 'copper_layers', None) or []) or 4
    # escalation_rungs: empty under --escalation off (the clamp then holds the
    # nominal via), raised to the board's own minimums under board (#857).
    floors = escalation_rungs(copper)
    clamped_count = 0
    floor_pads = 0
    escalated_count = 0
    _esc_vias, _floor_vias = [], []    # #1579: what the warnings state

    # #620: this run's OWN output, queryable as it grows. Every guard above
    # scans `pcb_data`, and `vias_to_add` was appended to and never read back,
    # so two vias placed in one call were spaced against the input board and
    # against nothing else. `PendingVias` is the missing half; what it tests
    # and what it deliberately does not is argued at its definition.
    _pending = PendingVias(_h2h, clearance)
    _twin_shared = 0       # routes an already-placed via REACHES (#854)
    _thinned = []          # (from, to) drills a deeper fab rung rescued
    _pending_refused = []  # (net name, reason) escapes no rung could place

    # Check distance threshold: via is "at pad" if within via radius + small tolerance
    via_proximity_threshold = via_size / 2 + 0.1

    def _via_at(route, site_pad, pad_x, pad_y):
        """Give `route` a via in the ball `site_pad` at (pad_x, pad_y): the
        dict this call added, True when the ball needs none (a drilled ball,
        a board via already there, a twin this call committed), or None when
        no via can go there."""
        nonlocal clamped_count, floor_pads, escalated_count, _twin_shared
        # Through-hole pads (drill > 0) already connect all layers
        if site_pad.drill > 0 or find_nearby_via(
                pad_x, pad_y, route.net_id, via_proximity_threshold):
            return True
        by = via_ban_rule(pcb_data, route.net_id)
        if by:
            _banned[route.pad.net_name or f"net{route.net_id}"] = by
            return None
        # Size the via to fit its pad up front (#202) so it never bulges
        # past the pad edge into a neighbouring different-net trace.
        v_size, v_drill, status, rung = clamp_via_to_pad(
            via_size, via_drill, site_pad, floors)
        if status == 'clamped':
            clamped_count += 1
        elif status == 'floor':
            floor_pads += 1
            _floor_vias.append((v_size, v_drill))
        if rung > 0:
            escalated_count += 1
            _esc_vias.append((v_size, v_drill))
        if not via_clears_pad_rects(pad_x, pad_y, v_size / 2.0,
                                    clearance, immovable_pads,
                                    hole_clearance=_hole_clr):
            # No via can go here: an immovable foreign pad (locked
            # part / connector / test point) overlaps the through
            # via's ring on some layer (#253, ottercast J2 connector,
            # orangecrab TP20 test pad). Fail this escape honestly --
            # the main router can still route the net from the bare
            # ball on the pad's own layer.
            return None
        # #370 B4: drill hole-to-hole (net-independent) and foreign
        # tracks -- fail the escape honestly like the #253 case above
        # rather than ship a via check_drc / the fab would flag.
        if via_in_pad_conflict(pad_x, pad_y, v_size, v_drill,
                               route.net_id) is not None:
            return None
        # #620: the pair test the input-board guards above cannot do.
        # Placed AFTER them so the board keeps its present precedence
        # -- this only decides among sites THIS call is creating.
        _bulges = status == 'floor'
        # A committed via is this ball's only when it REACHES the
        # track this route starts at the pad centre. Testing the
        # candidate's pad RECTANGLE instead let a large pad swallow a
        # smaller overlapping same-net pad's via and strand the
        # loser's route (#854) -- see `via_anchors_route`.
        _v, _detail = _pending.verdict(pad_x, pad_y, v_size, v_drill,
                                       route.net_id, _bulges,
                                       track_width=track_width)
        if _v == 'twin':
            # Two routes, one physical hole. Both keep their tracks and
            # both anchor to the via already committed here, because
            # 'twin' means that via REACHES this route's track start
            # (#854), and the downstream ball-anchor test
            # (`ball_has_copper`) asks the same question of the same
            # via. Today's code appends a second identical dict and the
            # writer, which does not dedupe, emits both as stacked
            # copper.
            #
            # The SURVIVOR must be the tighter pad's clamp. Which via
            # survived used to be whichever route arrived first, so two
            # coincident same-net pads of 0.25 and 0.60 kept a 0.45 via
            # bulging past the 0.25 pad -- the #202 violation
            # `clamp_via_to_pad` exists to prevent, re-created by the
            # merge. Tighten instead.
            #
            # BUT TIGHTENING CAN BREAK THE REACH THAT JUSTIFIED THE
            # MERGE, and only since #854: `verdict` decided 'twin' from
            # the COMMITTED via's size, and `tighten` then replaces it
            # with min(that, this route's clamp) -- a smaller barrel
            # reaches less far. Under the old pad-BOX rule this could
            # not happen, because a box test does not depend on via
            # size, so the interaction is new. A pre-push review found
            # it before any board did (no corpus twin is far enough
            # from its pad for the shrink to matter -- every one sits
            # at distance 0). Re-check after the shrink and fall
            # through to the normal path, where this route gets its own
            # via. Skipping the tighten instead would ship the #202
            # bulge; refusing the merge is the honest half.
            _tx, _ty, _ts, _td = _detail
            if not via_anchors_route(_tx, _ty, min(_ts, v_size),
                                     (pad_x, pad_y), track_width):
                _v = 'clear'
            else:
                if _pending.tighten(_tx, _ty, v_size, v_drill):
                    for _v_dict in vias_to_add:
                        if (_v_dict['x'] == _tx and _v_dict['y'] == _ty
                                and _v_dict['net_id'] == route.net_id):
                            _v_dict['size'] = min(_v_dict['size'],
                                                  v_size)
                            _v_dict['drill'] = min(_v_dict['drill'],
                                                   v_drill)
                            break
                _twin_shared += 1
                return True
        if _v == 'conflict':
            # A refusal here drops the escape -- there is no re-sweep
            # -- so descend the fab ladder's drill floors first. The
            # twin branch above cannot re-fire for a thinner drill, so
            # 'clear' is the right predicate.
            _thin = thin_drill_to_clear(
                v_drill, floors, rung,
                lambda cand: _pending.verdict(
                    pad_x, pad_y, v_size, cand, route.net_id,
                    _bulges, track_width=track_width)[0] == 'clear')
            if _thin is None:
                _pending_refused.append(
                    (route.pad.net_name or f"net{route.net_id}",
                     _detail[0]))
                return None
            _thinned.append((v_drill, _thin))
            v_drill = _thin
        if would_overlap_existing_via(pad_x, pad_y, v_size):
            # #620, second half: this used to be `if not ...: append`,
            # so a refusal here dropped the VIA and kept the route --
            # its inner-layer track shipped anyway, connected to
            # nothing, while the ball still counted as escaped. The
            # sibling guard two lines up does the opposite, and the
            # #508 comment at this function's call site says why: the
            # old code "left the sibling routes in `routes` -- still
            # counted escaped, shipping via-in-pad balls with no
            # track". This is the same defect with the halves swapped.
            #
            # THE REFUSAL SET IS UNCHANGED -- only the bookkeeping is.
            # `would_overlap_existing_via` stays net-BLIND (a same-net
            # via inside the pad is already handled by the
            # `existing_via` branch above); making it foreign-only
            # would change WHICH sites get a via, which is not this
            # issue.
            #
            # Measured on orangecrab_ext_pll U3 at defaults, the one
            # in-repo board that reaches this branch: it fires 11
            # times over the retry passes (4 distinct nets, every
            # blocker foreign), and the output board is UNCHANGED --
            # each stranded route was removed by a later filter
            # anyway, and its net already reported unescaped. So this
            # ships as a coherence fix with no measured board effect,
            # said plainly rather than dressed up.
            return None
        placed = {
            'x': pad_x,
            'y': pad_y,
            'size': v_size,
            'drill': v_drill,
            'layers': ['F.Cu', 'B.Cu'],
            'net_id': route.net_id
        }
        vias_to_add.append(placed)
        _pending.add(pad_x, pad_y, v_size, v_drill, route.net_id,
                     _bulges)
        return placed

    # A neighbour link (connect_adjacent_same_net_pads) runs ball to ball on
    # its own layer, so off the top layer it reaches EACH ball through a via:
    # its own, and one in the ball it ends on. That second via used to come
    # only from the anchor ball's own route, while that route was off the top
    # layer too -- but the layer passes (assignment, collision resolution,
    # rebalancing, the pad-aware repair) move the two routes independently,
    # and a link left on an inner layer under an anchor moved to the top
    # shipped a stub from its own via to a ball with none, connected to
    # nothing, while its ball counted as escaped. The link places that via
    # itself; it is the anchor route's own when that one needs it too.
    _link_sites = set()
    for route in routes:
        _ls = link_via_site(route, top_layer)
        if _ls is not None:
            _link_sites.add((route.net_id, _ls[1]))

    for route in routes:
        pad_x, pad_y = route.pad_pos

        if route.layer == top_layer:
            # Routing on top layer - no via needed at pad, unless a link
            # still reaches this ball through it
            existing_via = find_nearby_via(pad_x, pad_y, route.net_id,
                                           via_proximity_threshold)
            if existing_via and (route.net_id, route.pad_pos) not in _link_sites:
                vias_to_remove.append({
                    'x': existing_via.x,
                    'y': existing_via.y,
                    # #369 A9: lets the writer's removal refuse to delete a
                    # DIFFERENT net's via coincidentally at this position
                    'net_id': existing_via.net_id
                })
            continue
        # Routing on inner/bottom layer - a via in each ball it reaches. All
        # or none: a route refused one site gives back the via it placed.
        sites = [(route.pad, route.pad_pos)]
        _ls = link_via_site(route, top_layer)
        if _ls is not None:
            sites.append(_ls)
        placed = []
        for site_pad, (sx, sy) in sites:
            got = _via_at(route, site_pad, sx, sy)
            if got is None:
                for d in placed:
                    vias_to_add[:] = [v for v in vias_to_add if v is not d]
                    _pending.discard(d['x'], d['y'], d['net_id'])
                via_blocked_routes.append(route)
                break
            if isinstance(got, dict):
                placed.append(got)

    if ask:
        return vias_to_add, vias_to_remove, via_blocked_routes
    if vias_to_add:
        print(f"  Adding {len(vias_to_add)} vias at pads on non-top layers")
    if clamped_count:
        print(f"  Clamped {clamped_count} via-in-pad(s) to fit their pad edge (#202)")
    if escalated_count:
        warn_fab_escalation(f"{escalated_count} via-in-pad(s) (sub-0.45mm pads)",
                            vias=_esc_vias)
    if floor_pads:
        # #1579: the via actually HELD -- the deepest fab rung, or the request
        # itself when no rung is smaller (--escalation off, or a board ring
        # that raises every rung above it)
        _floor_dia = fab_floor_min(copper)['via_diameter']
        _held = min(_floor_vias)[0] if _floor_vias else _floor_dia
        if abs(_held - _floor_dia) < 1e-9:
            print(f"  WARNING: {floor_pads} pad(s) smaller than the fab via floor "
                  f"({_floor_dia:.2f}mm dia); via held at the "
                  f"floor and still bulges past the pad edge")
        else:
            print(f"  WARNING: {floor_pads} pad(s) smaller than the via, and no "
                  f"via the escalation policy allows is smaller than the "
                  f"{_held:.2f}mm asked for; via kept at {_held:.2f}mm and still "
                  f"bulges past the pad edge")
    # #620 disclosure. Separate from the #253/#370 line below because these are
    # this run's own vias meeting each other, which the reader cannot act on in
    # the same way: the levers are the pitch, the drill and the fab tier.
    if _twin_shared:
        print(f"  #620: {_twin_shared} same-net route(s) reached an already "
              f"placed via instead of stacking a second one")
    if _thinned:
        # The SET of drills, not min(): several rungs can be used in one run
        # and "thinned to 0.15mm" would misdescribe a via thinned to 0.17.
        _to = ', '.join(f"{d:g}" for d in sorted({t[1] for t in _thinned}))
        warn_fab_escalation(
            f"{len(_thinned)} via-in-pad drill(s) thinned to {_to}mm to hold "
            f"the {_h2h:g}mm hole-to-hole floor ({_h2h_src}) against this "
            f"run's own vias")
    if _pending_refused:
        _names = sorted({n for n, _r in _pending_refused})
        _reasons = sorted({r for _n, r in _pending_refused})
        print(f"  WARNING: {len(_pending_refused)} escape(s) dropped: this "
              f"run's own via-in-pads cannot be spaced at the {_h2h:g}mm "
              f"hole-to-hole floor ({_h2h_src}) on this pitch, and no fab rung "
              f"is thin enough ({'; '.join(_reasons)}); retry with "
              f"--escape-method underpad, a smaller --via-drill, or a fab tier "
              f"whose floor this pitch can meet: {', '.join(_names)}")
        # The caller drops the whole NET of a blocked route (#508 coherence:
        # `blocked_net_ids` removes every route of that net plus its tracks),
        # so one refused ball costs its net's entire fanout. Named here
        # because the count above reads like a per-ball cost and is not.
        print(f"           each of those nets loses its WHOLE fanout, not "
              f"just the refused ball ({len(_names)} net(s))")
    if vias_to_remove:
        print(f"  Removing {len(vias_to_remove)} unnecessary vias at pads on top layer")
    for by in sorted(set(_banned.values())):
        names = tuple(sorted(n for n, r in _banned.items() if r == by))
        if rules_said.once(_BAN_SAID, (by, names)):         # (this runs once per pass)
            print(f"  .kicad_dru rule '{by}' allows no via: {len(names)} net(s) with no way out on "
                  f"{top_layer} are not laid: {', '.join(names)}")
    _hit = [r for r in via_blocked_routes if (r.pad.net_name or f"net{r.net_id}") not in _banned]
    if _hit:
        names = sorted(r.pad.net_name or f"net{r.net_id}" for r in _hit)
        print(f"  WARNING: {len(_hit)} escape(s) dropped: via-in-pad "
              f"would hit an immovable foreign pad (locked part/connector/test "
              f"point, #253), a drill within hole-to-hole of another hole, a "
              f"foreign track (#370), or an existing via's ring (#620): "
              f"{', '.join(names)}")

    return vias_to_add, vias_to_remove, via_blocked_routes


def select_adjacent_channels(
    channel: 'Channel',
    escape_dir: str,
    p_pad: Pad,
    n_pad: Pad,
    channels: List[Channel],
    use_adjacent_channels_h: bool,
    use_adjacent_channels_v: bool,
    is_cross_escape: bool,
    is_edge: bool,
) -> Tuple[Optional['Channel'], Optional['Channel']]:
    """Choose the two channels (p_channel, n_channel) for a diff pair.

    For adjacent-channel mode, returns two channels straddling the pads (one on
    each side), so each track is centered in its own channel. Otherwise both
    legs share the single assigned channel. Behavior identical to the inlined
    logic it replaces.
    """
    p_channel = channel
    n_channel = channel
    needs_adjacent = ((escape_dir in ['left', 'right'] and use_adjacent_channels_h) or
                      (escape_dir in ['up', 'down'] and use_adjacent_channels_v))
    if needs_adjacent and channel and not is_cross_escape and not is_edge:
        # Find two adjacent channels for the diff pair - one above, one below the pads
        if channel.orientation == 'horizontal':
            # Horizontal pads escaping left/right - use channels on OPPOSITE sides of pads
            # One track goes UP to channel above, other goes DOWN to channel below
            h_channels = [c for c in channels if c.orientation == 'horizontal']
            h_channels_sorted = sorted(h_channels, key=lambda c: c.position)
            pad_y = (p_pad.global_y + n_pad.global_y) / 2

            # Find channels above and below the pads
            channels_above = [c for c in h_channels_sorted if c.position < pad_y]
            channels_below = [c for c in h_channels_sorted if c.position > pad_y]

            if channels_above and channels_below:
                # Use closest channel above for one pad, closest below for the other
                ch_above = channels_above[-1]  # closest above
                ch_below = channels_below[0]   # closest below
                # P/t goes to channel below, N/c goes to channel above -- unless
                # P sits above N (a diagonal pair), when that would cross (#1684)
                if p_pad.global_y < n_pad.global_y - POSITION_TOLERANCE:
                    p_channel, n_channel = ch_above, ch_below
                else:
                    p_channel, n_channel = ch_below, ch_above
            elif channels_above:
                # Only channels above - use two adjacent ones
                ch_above = channels_above[-1]
                idx = h_channels_sorted.index(ch_above)
                if idx > 0:
                    p_channel = h_channels_sorted[idx - 1]
                    n_channel = ch_above
                else:
                    p_channel = channel
                    n_channel = channel
            elif channels_below:
                # Only channels below - use two adjacent ones
                ch_below = channels_below[0]
                idx = h_channels_sorted.index(ch_below)
                if idx < len(h_channels_sorted) - 1:
                    p_channel = ch_below
                    n_channel = h_channels_sorted[idx + 1]
                else:
                    p_channel = channel
                    n_channel = channel
            else:
                p_channel = channel
                n_channel = channel
        else:
            # Vertical pads escaping up/down - use channels on OPPOSITE sides of pads
            v_channels = [c for c in channels if c.orientation == 'vertical']
            v_channels_sorted = sorted(v_channels, key=lambda c: c.position)
            pad_x = (p_pad.global_x + n_pad.global_x) / 2

            # Find channels left and right of the pads
            channels_left = [c for c in v_channels_sorted if c.position < pad_x]
            channels_right = [c for c in v_channels_sorted if c.position > pad_x]

            if channels_left and channels_right:
                ch_left = channels_left[-1]   # closest left
                ch_right = channels_right[0]  # closest right
                # P/t goes right, N/c goes left (consistent with horizontal) --
                # unless P sits left of N (a diagonal pair), when that would
                # cross (#1684)
                if p_pad.global_x < n_pad.global_x - POSITION_TOLERANCE:
                    p_channel, n_channel = ch_left, ch_right
                else:
                    p_channel, n_channel = ch_right, ch_left
            elif channels_left:
                ch_left = channels_left[-1]
                idx = v_channels_sorted.index(ch_left)
                if idx > 0:
                    p_channel = v_channels_sorted[idx - 1]
                    n_channel = ch_left
                else:
                    p_channel = channel
                    n_channel = channel
            elif channels_right:
                ch_right = channels_right[0]
                idx = v_channels_sorted.index(ch_right)
                if idx < len(v_channels_sorted) - 1:
                    p_channel = ch_right
                    n_channel = v_channels_sorted[idx + 1]
                else:
                    p_channel = channel
                    n_channel = channel
            else:
                p_channel = channel
                n_channel = channel

    return p_channel, n_channel


def compute_pair_offsets(
    p_channel: Optional['Channel'],
    n_channel: Optional['Channel'],
    channel: Optional['Channel'],
    is_cross_escape: bool,
    escape_dir: str,
    p_pad: Pad,
    n_pad: Pad,
    half_pair_spacing: float,
) -> Tuple[float, float]:
    """Compute the per-leg P/N offsets from channel center.

    In adjacent-channel mode each track is centered in its own channel (0
    offset). Otherwise the pad closer to the escape edge gets the inner offset
    and the farther pad the outer offset. Edge/cross-escape legs use 0 (they
    converge via 45 stubs). Behavior identical to the inlined logic.
    """
    if p_channel != n_channel:
        # Adjacent channel mode - each track centered in its own channel
        p_offset = 0
        n_offset = 0
    elif channel and channel.orientation == 'horizontal' and not is_cross_escape:
        # Horizontal channel - pads are horizontally adjacent, escaping left/right
        # Traces will be offset in Y (one above, one below channel center)
        # Rule: pad closer to escape edge goes to inner side (closer to pads),
        #       pad further from edge goes to outer side (away from pads)
        channel_above = channel.position < p_pad.global_y
        p_is_left = p_pad.global_x < n_pad.global_x

        if escape_dir == 'left':
            # Escaping left - pad on left (smaller X) is closer to edge
            pad_closer_to_edge_is_p = p_is_left
        else:  # right
            # Escaping right - pad on right (larger X) is closer to edge
            pad_closer_to_edge_is_p = not p_is_left

        if channel_above:
            # Channel is above pads - inner side is below (positive offset)
            if pad_closer_to_edge_is_p:
                p_offset = half_pair_spacing   # P closer to edge -> inner (below)
                n_offset = -half_pair_spacing  # N further -> outer (above)
            else:
                p_offset = -half_pair_spacing  # P further -> outer (above)
                n_offset = half_pair_spacing   # N closer to edge -> inner (below)
        else:
            # Channel is below pads - inner side is above (negative offset)
            if pad_closer_to_edge_is_p:
                p_offset = -half_pair_spacing  # P closer to edge -> inner (above)
                n_offset = half_pair_spacing   # N further -> outer (below)
            else:
                p_offset = half_pair_spacing   # P further -> outer (below)
                n_offset = -half_pair_spacing  # N closer to edge -> inner (above)
    elif channel and channel.orientation == 'vertical' and not is_cross_escape:
        # Vertical channel - pads are vertically adjacent, escaping up/down
        # Traces will be offset in X (one left, one right of channel center)
        # Rule: pad closer to escape edge goes to inner side (closer to pads),
        #       pad further from edge goes to outer side (away from pads)
        channel_right = channel.position > p_pad.global_x
        p_is_above = p_pad.global_y < n_pad.global_y

        if escape_dir == 'up':
            # Escaping up - pad above (smaller Y) is closer to edge
            pad_closer_to_edge_is_p = p_is_above
        else:  # down
            # Escaping down - pad below (larger Y) is closer to edge
            pad_closer_to_edge_is_p = not p_is_above

        if channel_right:
            # Channel is right of pads - inner side is left (negative offset)
            if pad_closer_to_edge_is_p:
                p_offset = -half_pair_spacing  # P closer to edge -> inner (left)
                n_offset = half_pair_spacing   # N further -> outer (right)
            else:
                p_offset = half_pair_spacing   # P further -> outer (right)
                n_offset = -half_pair_spacing  # N closer to edge -> inner (left)
        else:
            # Channel is left of pads - inner side is right (positive offset)
            if pad_closer_to_edge_is_p:
                p_offset = half_pair_spacing   # P closer to edge -> inner (right)
                n_offset = -half_pair_spacing  # N further -> outer (left)
            else:
                p_offset = -half_pair_spacing  # P further -> outer (left)
                n_offset = half_pair_spacing   # N closer to edge -> inner (right)
    else:
        # Edge pads or cross-escape - no offset needed, they converge with 45 stubs
        p_offset = 0
        n_offset = 0

    return p_offset, n_offset


def build_half_edge_route(
    pad_info: Pad,
    is_p_route: bool,
    p_pad: Pad,
    n_pad: Pad,
    actual_escape_dir: str,
    grid: BGAGrid,
    channels: List[Channel],
    layers: List[str],
    exit_margin: float,
    half_pair_spacing: float,
    pair_id: str,
) -> FanoutRoute:
    """Build one leg of a half-edge diff pair (one pad on edge, one inner).

    The edge pad goes straight out; the inner pad makes a tent (45 up to a
    channel, one pitch along it, 45 back down) to converge with the edge pad at
    pair spacing. Behavior identical to the inlined logic.
    """
    # Half-edge pair: one pad on edge, one inner
    # Edge pad: goes straight out to BGA edge
    # Inner pad: 45 up to channel center, then 45 back down to converge
    #            with edge pad at pair spacing
    #
    # The inner pad makes a "tent" shape to go around the via pad

    is_edge_p_check, _ = is_edge_pad(p_pad.global_x, p_pad.global_y, grid)
    is_edge_n_check, _ = is_edge_pad(n_pad.global_x, n_pad.global_y, grid)

    # Identify which pad is edge and which is inner
    if is_edge_p_check:
        edge_pad_info = p_pad
        inner_pad_info = n_pad
        edge_is_p = True
    else:
        edge_pad_info = n_pad
        inner_pad_info = p_pad
        edge_is_p = False

    this_pad_is_edge = (is_p_route and edge_is_p) or (not is_p_route and not edge_is_p)
    pair_spacing_full = 2 * half_pair_spacing

    if actual_escape_dir in ['left', 'right']:
        # Find channel between inner pad and edge pad (horizontally adjacent)
        h_channels = [c for c in channels if c.orientation == 'horizontal']
        inner_y = inner_pad_info.global_y
        edge_y = edge_pad_info.global_y

        # Channel should be between the two pads OR closest to inner going away from edge
        # Since they're on same row, find channel above or below
        channels_above = [c for c in h_channels if c.position < inner_y]
        channels_below = [c for c in h_channels if c.position > inner_y]

        # Choose channel direction based on distance to BGA edge (only used by
        # the same-row tent below; diagonal pairs converge directly).
        dist_to_top = inner_y - grid.min_y
        dist_to_bottom = grid.max_y - inner_y

        if dist_to_top <= dist_to_bottom and channels_above:
            inner_channel = max(channels_above, key=lambda c: c.position)
            channel_above = True
        elif channels_below:
            inner_channel = min(channels_below, key=lambda c: c.position)
            channel_above = False
        else:
            inner_channel = max(channels_above, key=lambda c: c.position)
            channel_above = True

        if this_pad_is_edge:
            # Edge pad: straight out horizontally
            # stub_end = pad position (no stub needed)
            stub_end = (edge_pad_info.global_x, edge_pad_info.global_y)
            if actual_escape_dir == 'right':
                exit_pos = (grid.max_x + exit_margin, edge_pad_info.global_y)
            else:
                exit_pos = (grid.min_x - exit_margin, edge_pad_info.global_y)
            route_channel = None
            channel_pt = None
            channel_pt2 = None
        else:
            # Inner pad tent: 45 to a channel, 1 pitch toward the edge, then 45
            # to converge with the edge pad at pair spacing.
            #
            # Converge on the inner pad's OWN side of the edge pad so the P/N
            # stubs don't cross (#242), and route the tent through the channel
            # BETWEEN the two pads (toward the edge pad) so the return stub
            # doesn't overshoot the BGA edge and loop back toward the BGA
            # (#242). For a same-row pair (no "between" channel) keep the
            # nearest-edge heuristic computed above.
            if inner_y > edge_y + POSITION_TOLERANCE and channels_above:
                inner_channel = max(channels_above, key=lambda c: c.position)
                target_exit_y = edge_pad_info.global_y + pair_spacing_full
            elif inner_y < edge_y - POSITION_TOLERANCE and channels_below:
                inner_channel = min(channels_below, key=lambda c: c.position)
                target_exit_y = edge_pad_info.global_y - pair_spacing_full
            elif channel_above:
                target_exit_y = edge_pad_info.global_y - pair_spacing_full
            else:
                target_exit_y = edge_pad_info.global_y + pair_spacing_full

            channel_y = inner_channel.position
            dy_to_channel = channel_y - inner_pad_info.global_y

            if actual_escape_dir == 'right':
                channel_pt_x = inner_pad_info.global_x + abs(dy_to_channel)
                channel_pt = (channel_pt_x, channel_y)
                channel_pt2_x = channel_pt_x + grid.pitch_x
                channel_pt2 = (channel_pt2_x, channel_y)
                dy_return = target_exit_y - channel_y
                stub_end_x = channel_pt2_x + abs(dy_return)
                stub_end = (stub_end_x, target_exit_y)
                exit_pos = (grid.max_x + exit_margin, target_exit_y)
            else:  # left
                channel_pt_x = inner_pad_info.global_x - abs(dy_to_channel)
                channel_pt = (channel_pt_x, channel_y)
                channel_pt2_x = channel_pt_x - grid.pitch_x
                channel_pt2 = (channel_pt2_x, channel_y)
                dy_return = target_exit_y - channel_y
                stub_end_x = channel_pt2_x - abs(dy_return)
                stub_end = (stub_end_x, target_exit_y)
                exit_pos = (grid.min_x - exit_margin, target_exit_y)

            route_channel = inner_channel

    else:
        # Vertical escape - similar logic but X/Y swapped
        v_channels = [c for c in channels if c.orientation == 'vertical']
        inner_x = inner_pad_info.global_x
        edge_x = edge_pad_info.global_x

        channels_left = [c for c in v_channels if c.position < inner_x]
        channels_right = [c for c in v_channels if c.position > inner_x]

        # Choose channel direction based on distance to BGA edge (only used by
        # the same-column tent below; diagonal pairs converge directly).
        dist_to_left = inner_x - grid.min_x
        dist_to_right = grid.max_x - inner_x

        if dist_to_left <= dist_to_right and channels_left:
            inner_channel = max(channels_left, key=lambda c: c.position)
            channel_left = True
        elif channels_right:
            inner_channel = min(channels_right, key=lambda c: c.position)
            channel_left = False
        else:
            inner_channel = max(channels_left, key=lambda c: c.position)
            channel_left = True

        if this_pad_is_edge:
            stub_end = (edge_pad_info.global_x, edge_pad_info.global_y)
            if actual_escape_dir == 'down':
                exit_pos = (edge_pad_info.global_x, grid.max_y + exit_margin)
            else:
                exit_pos = (edge_pad_info.global_x, grid.min_y - exit_margin)
            route_channel = None
            channel_pt = None
            channel_pt2 = None
        else:
            # Inner pad tent (X/Y swapped vs the horizontal case). Converge on
            # the inner pad's own side of the edge pad and route through the
            # channel between the two pads so the return stub doesn't overshoot
            # and loop back toward the BGA (#242).
            if inner_x > edge_x + POSITION_TOLERANCE and channels_left:
                inner_channel = max(channels_left, key=lambda c: c.position)
                target_exit_x = edge_pad_info.global_x + pair_spacing_full
            elif inner_x < edge_x - POSITION_TOLERANCE and channels_right:
                inner_channel = min(channels_right, key=lambda c: c.position)
                target_exit_x = edge_pad_info.global_x - pair_spacing_full
            elif channel_left:
                target_exit_x = edge_pad_info.global_x - pair_spacing_full
            else:
                target_exit_x = edge_pad_info.global_x + pair_spacing_full

            channel_x = inner_channel.position
            dx_to_channel = channel_x - inner_pad_info.global_x

            if actual_escape_dir == 'down':
                channel_pt_y = inner_pad_info.global_y + abs(dx_to_channel)
                channel_pt = (channel_x, channel_pt_y)
                channel_pt2_y = channel_pt_y + grid.pitch_y
                channel_pt2 = (channel_x, channel_pt2_y)
                dx_return = target_exit_x - channel_x
                stub_end_y = channel_pt2_y + abs(dx_return)
                stub_end = (target_exit_x, stub_end_y)
                exit_pos = (target_exit_x, grid.max_y + exit_margin)
            else:  # up
                channel_pt_y = inner_pad_info.global_y - abs(dx_to_channel)
                channel_pt = (channel_x, channel_pt_y)
                channel_pt2_y = channel_pt_y - grid.pitch_y
                channel_pt2 = (channel_x, channel_pt2_y)
                dx_return = target_exit_x - channel_x
                stub_end_y = channel_pt2_y - abs(dx_return)
                stub_end = (target_exit_x, stub_end_y)
                exit_pos = (target_exit_x, grid.min_y - exit_margin)

            route_channel = inner_channel

    return FanoutRoute(
        pad=pad_info,
        pad_pos=(pad_info.global_x, pad_info.global_y),
        stub_end=stub_end,
        exit_pos=exit_pos,
        channel_point=channel_pt if not this_pad_is_edge else None,
        channel_point2=channel_pt2 if not this_pad_is_edge else None,
        channel=route_channel,
        escape_dir=actual_escape_dir,
        is_edge=this_pad_is_edge,
        layer=layers[0],
        pair_id=pair_id,
        is_p=is_p_route
    )


def build_converge_route(
    pad_info: Pad,
    is_p_route: bool,
    p_pad: Pad,
    n_pad: Pad,
    pads_horizontal: bool,
    escape_dir: str,
    is_edge: bool,
    channel: Optional['Channel'],
    grid: BGAGrid,
    channels: List[Channel],
    layers: List[str],
    exit_margin: float,
    half_pair_spacing: float,
    use_adjacent_channels_h: bool,
    pair_layer_assignments: Dict,
    pair_id: str,
) -> FanoutRoute:
    """Build one leg of an edge / cross-escape diff pair (converging 45 stubs).

    Pads converge to pair spacing via 45 stubs. Handles the horizontal-pads and
    vertical-pads (cross-escape) cases, including the adjacent-channel cross
    variant. Behavior identical to the inlined logic.
    """
    # Edge pads or cross-escape: converge with 45 stubs to meet at pair spacing
    # Cross-escape: horizontal pads escaping vertically, or vertical pads escaping horizontally
    # Calculate the center point between P and N pads
    center_x = (p_pad.global_x + n_pad.global_x) / 2
    center_y = (p_pad.global_y + n_pad.global_y) / 2

    route_ch = channel

    if pads_horizontal:
        # Pads are side by side horizontally (like T9 and T10 in screenshot)
        # They need to converge to pair spacing using 45 stubs
        # Final X positions: center_x +/- half_pair_spacing

        # Determine which pad is on the left vs right
        p_is_left = p_pad.global_x < n_pad.global_x

        # Target X for converged pair - left pad goes to left target, right pad to right target
        if (is_p_route and p_is_left) or (not is_p_route and not p_is_left):
            # This pad is on the left, target is left of center
            target_x = center_x - half_pair_spacing
        else:
            # This pad is on the right, target is right of center
            target_x = center_x + half_pair_spacing

        # Distance each trace needs to move in X (towards center)
        dx_needed = target_x - pad_info.global_x

        # At 45, dy = dx (in absolute terms, direction depends on escape)
        if escape_dir == 'down':
            # Going down: Y increases, stub goes at 45 down
            stub_end_y = pad_info.global_y + abs(dx_needed)
            stub_end_x = target_x
        elif escape_dir == 'up':
            # Going up: Y decreases, stub goes at 45 up
            stub_end_y = pad_info.global_y - abs(dx_needed)
            stub_end_x = target_x
        else:
            # For left/right edge with horizontal pads, shouldn't happen normally
            stub_end_x = target_x
            stub_end_y = pad_info.global_y

        stub_end = (stub_end_x, stub_end_y)

        # Exit position continues in escape direction
        if escape_dir == 'down':
            exit_pos = (stub_end[0], grid.max_y + exit_margin)
        elif escape_dir == 'up':
            exit_pos = (stub_end[0], grid.min_y - exit_margin)
        elif escape_dir == 'right':
            exit_pos = (grid.max_x + exit_margin, stub_end[1])
        else:  # left
            exit_pos = (grid.min_x - exit_margin, stub_end[1])
    else:
        # Pads are vertically adjacent, escaping horizontally (cross-escape)
        # Determine which pad is on the top vs bottom (smaller Y = top in KiCad)
        p_is_top = p_pad.global_y < n_pad.global_y

        if use_adjacent_channels_h and escape_dir in ['left', 'right'] and not is_edge:
            # Adjacent-channel mode for cross-escape: use two ADJACENT channels.
            # Not for an EDGE pair: it leaves the array with no ball ahead of
            # it, so it converges on its own pads' axes (below), as
            # select_adjacent_channels already reads it. A channel beside an
            # outermost pad is no wider than the gap between two pads, which
            # a long perimeter pad leaves too narrow for a track.
            # Find the channel between the two pads, then use it and the next one
            # on the escape side (both tracks go same direction, different adjacent channels)
            h_channels = [c for c in channels if c.orientation == 'horizontal']
            h_channels_sorted = sorted(h_channels, key=lambda c: c.position)

            # Find the channel between the two pads (between their Y positions)
            top_pad_y = min(p_pad.global_y, n_pad.global_y)
            bot_pad_y = max(p_pad.global_y, n_pad.global_y)
            channels_between = [c for c in h_channels_sorted
                               if top_pad_y < c.position < bot_pad_y]

            if channels_between:
                # Use the channel between pads and one adjacent to it
                between_ch = channels_between[0]
                between_idx = h_channels_sorted.index(between_ch)

                # Determine which pad is closer to the escape edge
                if escape_dir == 'left':
                    p_closer_to_edge = p_pad.global_x < n_pad.global_x
                else:  # right
                    p_closer_to_edge = p_pad.global_x > n_pad.global_x

                # Each pad's next channel on its OWN side of the pair. A pad
                # taking the channel on its partner's side has to cross the
                # partner's stub to get there (#1684), so the top pad always
                # ends above the bottom pad.
                ch_above = h_channels_sorted[between_idx - 1] if between_idx > 0 else None
                ch_below = (h_channels_sorted[between_idx + 1]
                            if between_idx < len(h_channels_sorted) - 1 else None)
                p_side_ch = ch_above if p_is_top else ch_below
                n_side_ch = ch_below if p_is_top else ch_above

                # Pad closer to edge uses between_ch (normal routing) and the
                # pad farther from edge jogs to the channel on its own side.
                # An outermost-row pad has no channel there, so the two swap:
                # it takes between_ch and its partner its own side's channel.
                # With neither (a two-row array) the pair has one channel and
                # takes the convergence fallback below.
                if p_closer_to_edge:
                    p_target_ch, n_target_ch = (
                        (between_ch, n_side_ch) if n_side_ch else
                        (p_side_ch, between_ch) if p_side_ch else (None, None))
                else:
                    p_target_ch, n_target_ch = (
                        (p_side_ch, between_ch) if p_side_ch else
                        (between_ch, n_side_ch) if n_side_ch else (None, None))
            else:
                # No channel between pads - the top pad takes the channel above
                # and the bottom pad the one below, or the fallback below
                channels_above = [c for c in h_channels_sorted if c.position < top_pad_y]
                channels_below = [c for c in h_channels_sorted if c.position > bot_pad_y]
                top_ch = channels_above[-1] if channels_above else None
                bot_ch = channels_below[0] if channels_below else None
                p_target_ch, n_target_ch = (top_ch, bot_ch) if p_is_top else (bot_ch, top_ch)
                if p_target_ch is None or n_target_ch is None:
                    p_target_ch = n_target_ch = None

            # Initialize route_ch with default before conditional assignment
            route_ch = channel
            if is_p_route and p_target_ch:
                target_y = p_target_ch.position
                route_ch = p_target_ch
            elif not is_p_route and n_target_ch:
                target_y = n_target_ch.position
                route_ch = n_target_ch
            else:
                # Fallback to convergence if no separate channel available
                target_y = center_y - half_pair_spacing if (is_p_route and p_is_top) or (not is_p_route and not p_is_top) else center_y + half_pair_spacing
                # route_ch already initialized to channel above

            # Route to target channel via 45 stub
            dy_needed = target_y - pad_info.global_y
            if escape_dir == 'right':
                stub_end_x = pad_info.global_x + abs(dy_needed)
            else:  # left
                stub_end_x = pad_info.global_x - abs(dy_needed)
            stub_end_y = target_y
            stub_end = (stub_end_x, stub_end_y)

            # Exit continues horizontally to BGA edge
            if escape_dir == 'right':
                exit_pos = (grid.max_x + exit_margin, stub_end[1])
            else:  # left
                exit_pos = (grid.min_x - exit_margin, stub_end[1])
        elif escape_dir in ('up', 'down'):
            # Vertical escape: converge in X (perpendicular to the escape) and
            # keep Y monotonic toward the edge. Converging in Y here would send
            # the pad on the escape side *back* toward the BGA before it exits
            # (a loop-back, #242) and leave the pair uncoupled.
            p_is_left = p_pad.global_x < n_pad.global_x
            if (is_p_route and p_is_left) or (not is_p_route and not p_is_left):
                target_x = center_x - half_pair_spacing
            else:
                target_x = center_x + half_pair_spacing

            # At 45, the Y advance toward the edge equals the X convergence.
            dx_needed = target_x - pad_info.global_x
            if escape_dir == 'down':
                stub_end = (target_x, pad_info.global_y + abs(dx_needed))
                exit_pos = (target_x, grid.max_y + exit_margin)
            else:  # up
                stub_end = (target_x, pad_info.global_y - abs(dx_needed))
                exit_pos = (target_x, grid.min_y - exit_margin)

        else:
            # Horizontal escape: converge in Y, keep X monotonic toward the edge.
            # Top pad goes to the top target, bottom pad to the bottom target.
            if (is_p_route and p_is_top) or (not is_p_route and not p_is_top):
                target_y = center_y - half_pair_spacing
            else:
                target_y = center_y + half_pair_spacing

            # At 45, dx = dy (in absolute terms)
            dy_needed = target_y - pad_info.global_y
            if escape_dir == 'right':
                stub_end = (pad_info.global_x + abs(dy_needed), target_y)
                exit_pos = (grid.max_x + exit_margin, target_y)
            else:  # left
                stub_end = (pad_info.global_x - abs(dy_needed), target_y)
                exit_pos = (grid.min_x - exit_margin, target_y)

    # Use pre-assigned layer if available, otherwise default to layers[0]
    assigned_layer = pair_layer_assignments.get(pair_id, layers[0]) if pair_layer_assignments else layers[0]

    return FanoutRoute(
        pad=pad_info,
        pad_pos=(pad_info.global_x, pad_info.global_y),
        stub_end=stub_end,
        exit_pos=exit_pos,
        channel=route_ch,
        escape_dir=escape_dir,
        is_edge=is_edge,
        layer=assigned_layer,
        pair_id=pair_id,
        is_p=is_p_route
    )


def build_inner_aligned_route(
    pad_info: Pad,
    is_p_route: bool,
    offset: float,
    route_ch: Optional['Channel'],
    escape_dir: str,
    is_edge: bool,
    grid: BGAGrid,
    layers: List[str],
    exit_margin: float,
    pair_layer_assignments: Dict,
    pair_id: str,
) -> FanoutRoute:
    """Build one leg of an inner diff pair with aligned escape.

    45 stub to the channel with the per-leg offset, then channel to exit.
    Behavior identical to the inlined logic.
    """
    # Inner pads with aligned escape: 45 stub to channel with offset, then channel to exit
    # In adjacent-channel mode, route_ch is the pad-specific channel
    stub_end = create_45_stub(pad_info.global_x, pad_info.global_y,
                             route_ch, escape_dir, offset)
    exit_pos = calculate_exit_point(stub_end, route_ch, escape_dir,
                                   grid, exit_margin, offset)

    # Use pre-assigned layer if available, otherwise default to layers[0]
    assigned_layer = pair_layer_assignments.get(pair_id, layers[0]) if pair_layer_assignments else layers[0]

    return FanoutRoute(
        pad=pad_info,
        pad_pos=(pad_info.global_x, pad_info.global_y),
        stub_end=stub_end,
        exit_pos=exit_pos,
        channel=route_ch,
        escape_dir=escape_dir,
        is_edge=is_edge,
        layer=assigned_layer,
        pair_id=pair_id,
        is_p=is_p_route
    )


def route_centreline(route: FanoutRoute) -> List[Tuple[float, float]]:
    """A route's points from its pad to its exit, before any jog."""
    return [p for p in (route.pad_pos, route.pre_channel_jog, route.channel_point,
                        route.channel_point2, route.stub_end, route.exit_pos)
            if p is not None]


def route_legs_gap(routes: List[FanoutRoute]) -> float:
    """The smallest centreline distance between a pair's two routes."""
    from geometry_utils import segment_to_segment_distance
    lines = [route_centreline(r) for r in routes]
    return min(segment_to_segment_distance(*a0, *a1, *b0, *b1)
               for a0, a1 in zip(lines[0], lines[0][1:])
               for b0, b1 in zip(lines[1], lines[1][1:]))


def pair_between_channel(p_pad: Pad, n_pad: Pad, channel: 'Channel',
                         channels: List[Channel]) -> Optional['Channel']:
    """The channel of `channel`'s orientation lying strictly between the pads."""
    horizontal = channel.orientation == 'horizontal'
    lo, hi = sorted((p_pad.global_y, n_pad.global_y) if horizontal
                    else (p_pad.global_x, n_pad.global_x))
    return next((c for c in channels if c.orientation == channel.orientation
                 and lo + POSITION_TOLERANCE < c.position < hi - POSITION_TOLERANCE),
                None)


def build_diff_pair_routes(
    pair_id: str,
    pair: DiffPairPads,
    pass_escape_assignments: Dict,
    grid: BGAGrid,
    channels: List[Channel],
    layers: List[str],
    exit_margin: float,
    half_pair_spacing: float,
    use_adjacent_channels_h: bool,
    use_adjacent_channels_v: bool,
    pair_layer_assignments: Dict,
) -> List[FanoutRoute]:
    """Build both P and N routes for one differential pair.

    Resolves the assigned (channel, escape_dir), classifies the pair
    (horizontal/vertical pads, cross-escape, half-edge), selects adjacent
    channels and per-leg offsets, then dispatches each leg to the appropriate
    leg builder (half-edge, converge, or inner-aligned). Behavior identical to
    the inlined per-pad loop body it replaces.
    """
    p_pad = pair.p_pad
    n_pad = pair.n_pad

    # Use pre-assigned escape direction if available, otherwise compute
    if pair_id in pass_escape_assignments:
        channel, escape_dir = pass_escape_assignments[pair_id]
    else:
        channel, escape_dir = find_diff_pair_escape(
            p_pad.global_x, p_pad.global_y,
            n_pad.global_x, n_pad.global_y,
            grid, channels
        )
    is_edge = channel is None

    # Determine if pads are horizontally or vertically adjacent
    pads_horizontal = abs(p_pad.global_x - n_pad.global_x) > abs(p_pad.global_y - n_pad.global_y)

    # Check if escape direction is "cross" to pad orientation
    # Cross case: horizontal pads escaping vertically, or vertical pads escaping horizontally
    # In cross case, pads converge with 45 stubs (like edge pairs)
    is_cross_escape = False
    if channel:
        if pads_horizontal and escape_dir in ['up', 'down']:
            is_cross_escape = True
        elif not pads_horizontal and escape_dir in ['left', 'right']:
            is_cross_escape = True

    # For adjacent-channel mode: find two channels, one on each side of the pads
    p_channel, n_channel = select_adjacent_channels(
        channel, escape_dir, p_pad, n_pad, channels,
        use_adjacent_channels_h, use_adjacent_channels_v,
        is_cross_escape, is_edge
    )

    # Determine which pad is "positive" offset and which is "negative"
    p_offset, n_offset = compute_pair_offsets(
        p_channel, n_channel, channel, is_cross_escape, escape_dir,
        p_pad, n_pad, half_pair_spacing
    )

    # Check for half-edge case
    is_half_edge = escape_dir.startswith('half_edge_')
    if is_half_edge:
        actual_escape_dir = escape_dir.replace('half_edge_', '')
    else:
        actual_escape_dir = escape_dir

    routes: List[FanoutRoute] = []

    # Create routes for both P and N
    # In adjacent-channel mode, p_channel and n_channel are different
    legs = [(p_pad, p_offset, True, p_channel), (n_pad, n_offset, False, n_channel)]
    for pad_info, offset, is_p_route, route_ch in legs:
        if is_half_edge:
            routes.append(build_half_edge_route(
                pad_info, is_p_route, p_pad, n_pad, actual_escape_dir,
                grid, channels, layers, exit_margin, half_pair_spacing, pair_id
            ))
            continue  # Skip the normal edge/inner handling below

        if is_edge or is_cross_escape:
            routes.append(build_converge_route(
                pad_info, is_p_route, p_pad, n_pad, pads_horizontal,
                escape_dir, is_edge, channel, grid, channels, layers,
                exit_margin, half_pair_spacing, use_adjacent_channels_h,
                pair_layer_assignments, pair_id
            ))
        else:
            routes.append(build_inner_aligned_route(
                pad_info, is_p_route, offset, route_ch, escape_dir, is_edge,
                grid, layers, exit_margin, pair_layer_assignments, pair_id
            ))

    # A diagonal pair sharing a channel on one side of both pads: the far pad's
    # 45 passes the near pad on its way there, and lands on or across it
    # (#1684). The channel BETWEEN the two pads needs neither to pass the other.
    if channel and not (is_half_edge or is_edge or is_cross_escape) \
            and p_channel == n_channel:
        between = pair_between_channel(p_pad, n_pad, channel, channels)
        if between is not None and route_legs_gap(routes) < 2 * half_pair_spacing - 1e-6:
            sign = 1 if ((p_pad.global_y > n_pad.global_y)
                         if channel.orientation == 'horizontal'
                         else (p_pad.global_x > n_pad.global_x)) else -1
            routes = [
                build_inner_aligned_route(
                    pad_info, is_p_route,
                    (sign if is_p_route else -sign) * half_pair_spacing,
                    between, escape_dir, is_edge, grid, layers, exit_margin,
                    pair_layer_assignments, pair_id)
                for pad_info, _, is_p_route, _ in legs]

    return routes


def escape_budget(half_pitch: float, via_size: float, via_drill: float,
                  track_width: float, clearance: float,
                  copper_layers: int) -> Optional[Dict]:
    """What it would take for a channel escape to clear the vias beside it, or
    None when it already does. Each size is read against the floor that would
    pin it back up (fab_tiers.enforce_fab_floors), so `advice` only names a
    value that can take effect (#1685); --escape-method dogbone is named
    always, because it does not run tracks between the via columns."""
    from fab_tiers import fab_floor_for_param, min_via_annular_ring
    need = via_size / 2.0 + track_width / 2.0 + clearance
    if need <= half_pitch + 1e-6:
        return None

    def _down(x):           # to 1 um, never up: the value is a ceiling
        return math.floor(x * 1000.0 + 1e-6) / 1000.0

    def _floor(name):
        return fab_floor_for_param(name, copper_layers) or 0.0

    ring = min_via_annular_ring(copper_layers) or 0.0
    via_max = _down(2.0 * (half_pitch - track_width / 2.0 - clearance))
    # the smallest via the floors let through: its own floor, and a ring round
    # the smallest drill
    via_min = max(_floor('via_size'), _floor('via_drill') + 2.0 * ring)
    track_max = _down(2.0 * (half_pitch - via_size / 2.0 - clearance))
    clearance_max = _down(half_pitch - via_size / 2.0 - track_width / 2.0)
    can = []
    if via_max >= via_min - 1e-9:
        drill = via_drill if (via_max - via_drill) / 2.0 >= ring - 1e-9 \
            else _floor('via_drill')
        can.append(f"--via-size {via_max:.3f}"
                   + ('' if drill == via_drill else f" --via-drill {drill:.3f}"))
    if track_max >= _floor('track_width') - 1e-9:
        can.append(f"--track-width {track_max:.3f}")
    if clearance_max >= _floor('clearance') - 1e-9:
        can.append(f"--clearance {clearance_max:.3f}")
    cannot = []
    if via_max < via_min - 1e-9:
        cannot.append(f"a via of {via_max:.3f} (fab floor {via_min:.4g})")
    if track_max < _floor('track_width') - 1e-9:
        cannot.append(f"a track of {track_max:.3f} (fab floor {_floor('track_width'):.4g})")
    if clearance_max < _floor('clearance') - 1e-9:
        cannot.append(f"a clearance of {clearance_max:.3f} (fab floor {_floor('clearance'):.4g})")
    said = ", ".join(can + ["--escape-method dogbone (another escape, which may drop "
                            "balls this one does not)"])
    can.append("--escape-method dogbone")
    return {
        'half_pitch_mm': round(half_pitch, 6),
        'need_mm': round(need, 6),
        'overrun_mm': round(need - half_pitch, 6),
        'can_take_effect': can,
        'advice': ("It would take " + " or ".join(cannot) + ". " if cannot else "")
                  + "What can take effect: " + said + ".",
    }


def single_pad_net_ids(footprint: Footprint, pcb_data: PCBData) -> Set[int]:
    """Net IDs on `footprint` that have only one pad board-wide, i.e. nothing to
    connect to (spare/NC pins). Fanning these out is pointless and burns escape
    channels that real signals need on a dense BGA (issue #122) - the human
    ulx3s board leaves all 25 of its NC balls unrouted."""
    nc = set()
    for pad in footprint.pads:
        if not pad.net_id or pad.net_id == 0:
            continue
        if len(pcb_data.pads_by_net.get(pad.net_id, [])) < 2:
            nc.add(pad.net_id)
    return nc


#: #1641: why a --nets pattern selected no pad to fan out, by
#: net_filter_misses' `reason`. `no_such_net` is the one a CLI refuses (exit
#: 2) when every pattern has it, as route.py refuses a net list naming no net.
FILTER_MISS_TEXT = {
    'no_such_net': "no net of that name on this board",
    'not_on_part': "no pad of {part} is on {nets}",
    'unconnected': "{pads} {are} on a no-connect (unconnected-*) net",
    'single_pad': ("{pads} {are} on a net with one pad board-wide, nothing "
                   "to connect to (counted in skipped_nc)"),
}


def net_filter_misses(footprint: Footprint, pcb_data: PCBData,
                      net_filter: Optional[List[str]]) -> List[Dict]:
    """The --nets patterns that select NO pad of FOOTPRINT to fan out (#1641).

    One dict per include pattern that selects nothing -- `pattern`,
    `reason` (a FILTER_MISS_TEXT key), `part` (the footprint's reference),
    `nets` (the board nets it names) and `pads` ("U1.33") -- in the
    filter's order; [] with no filter, or when
    every pattern selects a pad. A pattern's pads are judged as the fanouts'
    own loops judge them: a no-connect or single-pad net is skipped (a QFN
    run's interior pads are escaped by its via-drop, #1717, so they are
    selected like any other). Exclusions only narrow what a pattern
    names. Without this a filter that selected nothing printed "Found 0 pads"
    and a summary of `requested: 0, failed: 0`, which reads the same as a
    part with nothing to do.
    """
    from net_queries import split_net_patterns, net_pattern_matches, board_net_names
    if not net_filter:
        return []
    known = frozenset(board_net_names(pcb_data))
    includes, excludes = split_net_patterns(net_filter, known)
    nc = single_pad_net_ids(footprint, pcb_data)
    ref = getattr(footprint, 'reference', '?')
    misses = []
    for pat in includes:
        nets = sorted(n for n in known if net_pattern_matches(n, pat, known)
                      and not any(net_pattern_matches(n, e, known)
                                  for e in excludes))
        if not nets:
            misses.append({'pattern': pat, 'reason': 'no_such_net',
                           'part': ref, 'nets': [], 'pads': []})
            continue
        named = set(nets)
        pads = [p for p in footprint.pads if p.net_id and p.net_name in named]
        if not pads:
            misses.append({'pattern': pat, 'reason': 'not_on_part',
                           'part': ref, 'nets': nets, 'pads': []})
            continue
        why = []
        for p in pads:
            if p.net_name.lower().startswith('unconnected-'):
                why.append('unconnected')
            elif p.net_id in nc:
                why.append('single_pad')
            else:
                break                           # this pattern selects a pad
        else:
            reason = 'single_pad' if 'single_pad' in why else why[0]
            misses.append({'pattern': pat, 'reason': reason, 'part': ref,
                           'nets': nets,
                           'pads': sorted({f"{ref}.{p.pad_number}" for p in pads})})
    return misses


def filter_miss_lines(misses: List[Dict], flag: str = '--nets ') -> List[str]:
    """Console lines for net_filter_misses' list, one per pattern; FLAG
    prefixes the pattern (the GUI passes '', it has no --nets)."""
    lines = []
    for m in misses:
        pads = m['pads']
        shown = ', '.join(pads[:6]) + (f" (+{len(pads) - 6} more)" if len(pads) > 6 else '')
        nets = ', '.join(m['nets'][:4]) + (' ...' if len(m['nets']) > 4 else '')
        text = FILTER_MISS_TEXT.get(m['reason'], m['reason']).format(
            part=m['part'], nets=nets or '-', pads=f"pad(s) {shown}",
            are='is' if len(pads) == 1 else 'are',
            them='it' if len(pads) == 1 else 'them')
        lines.append(f"  {flag}{m['pattern']!r} selects no pad to fan out: {text}")
    return lines


def refuse_unknown_nets(misses: List[Dict], pcb_data: PCBData,
                        net_filter) -> Optional[str]:
    """The CLI's refusal when NOT ONE include pattern names a board net, as
    route.py refuses a net list that names none (#1641); None otherwise.
    MISSES is net_filter_misses' list for the same filter."""
    from net_queries import split_net_patterns, board_net_names
    if not net_filter:
        return None
    includes = split_net_patterns(net_filter, board_net_names(pcb_data))[0]
    if includes and len(misses) == len(includes) \
            and all(m['reason'] == 'no_such_net' for m in misses):
        return (f"None of the {len(includes)} requested --nets pattern(s) "
                f"names a net on this board -- nothing was fanned out and no "
                f"board was written. First few: "
                f"{', '.join(repr(p) for p in includes[:5])}")
    return None



def _strap_unescaped_extras(footprint: Footprint, pcb_data: PCBData,
                            balls: List, tracks: List[Dict],
                            vias_to_add: List[Dict],
                            track_width: float, clearance: float,
                            via_size: float, via_drill: float,
                            grid_step: float) -> Tuple[int, List[str]]:
    """Issue #129: quick intra-BGA A* for EXTRA same-net balls whose own escape
    failed. Routes each ball on its ball layer to the nearest point of its
    net's fanned copper (the primary escape or an already-strapped sibling),
    free to run inside the BGA area -- the same assumption as routing later
    with --no-bga-zones, just done now while the interior is uncongested.
    A ball that still can't connect is left bare for the main router and
    reported. Returns (strapped_count, still_bare_labels)."""
    if not balls:
        return 0, []
    from route_planes import route_multi_source_to_pad
    from plane_obstacle_builder import build_routing_obstacle_map
    from kicad_parser import Segment, Via

    n_seg0, n_via0 = len(pcb_data.segments), len(pcb_data.vias)
    strapped = 0
    still_bare: List[str] = []
    # Short local routes: a finer grid threads the tight inter-ball corridors.
    strap_grid = min(grid_step if grid_step and grid_step > 0 else 0.1, 0.05)
    # ONLY-BGA zone: a strap must never leave the ball field -- outside it,
    # strap copper occupies the escape corridors and can block the escape
    # stubs themselves. Blocking an impassable ring just outside the field
    # makes everything beyond it unreachable (equivalent to blocking all
    # outside cells, at a fraction of the stamping cost). 3 cells thick so a
    # diagonal step cannot hop it.
    grid = analyze_bga_grid(footprint)

    def _block_outside_field(obs):
        if grid is None:
            return
        # Quarter-pitch margin past the outermost BALL CENTERS: enough for a
        # strap to hug the outer row/column, but keeps the outer half-channel
        # (where the escape runs exit the array) strictly off-limits.
        inv = 1.0 / strap_grid
        g0x = int(math.floor((grid.min_x - grid.pitch_x / 4) * inv))
        g1x = int(math.ceil((grid.max_x + grid.pitch_x / 4) * inv))
        g0y = int(math.floor((grid.min_y - grid.pitch_y / 4) * inv))
        g1y = int(math.ceil((grid.max_y + grid.pitch_y / 4) * inv))
        t = 3
        for gx in range(g0x - t, g1x + t + 1):
            for gy in list(range(g0y - t, g0y)) + list(range(g1y + 1, g1y + t + 1)):
                obs.add_blocked_cell(gx, gy, 0)
        for gy in range(g0y, g1y + 1):
            for gx in list(range(g0x - t, g0x)) + list(range(g1x + 1, g1x + t + 1)):
                obs.add_blocked_cell(gx, gy, 0)
    try:
        for t in tracks:
            pcb_data.segments.append(Segment(
                start_x=t['start'][0], start_y=t['start'][1],
                end_x=t['end'][0], end_y=t['end'][1],
                width=t['width'], layer=t['layer'], net_id=t['net_id']))
        for v in vias_to_add:
            pcb_data.vias.append(Via(
                x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                layers=v.get('layers') or ['F.Cu', 'B.Cu'], net_id=v['net_id']))

        by_net: Dict[int, List] = {}
        for b in balls:
            by_net.setdefault(b.net_id, []).append(b)
        for net_id, net_balls in by_net.items():
            net_name = net_balls[0].net_name or f"net{net_id}"
            ball_layer = None
            for l in net_balls[0].layers:
                if l.endswith('.Cu') and not l.startswith('*'):
                    ball_layer = l
                    break
            if ball_layer is None:
                # A through-hole ball ('*.Cu') conducts on every layer; strap
                # on the footprint's own layer.
                ball_layer = footprint.layer if (footprint.layer or '').endswith('.Cu') else 'F.Cu'
            # Anchors: the net's OTHER balls that carry copper (an escape stub
            # starts on its ball; a strap ends on its ball).
            bare_keys = {(b.global_x, b.global_y) for b in net_balls}
            anchors = [
                (p.global_x, p.global_y) for p in footprint.pads
                if p.net_id == net_id
                and (p.global_x, p.global_y) not in bare_keys]
            if not anchors:
                still_bare.extend(f"{net_name} ball {b.pad_number}" for b in net_balls)
                continue
            cfg = GridRouteConfig(
                layers=[ball_layer], track_width=track_width,
                clearance=clearance, via_size=via_size, via_drill=via_drill,
                grid_step=strap_grid)
            from kicad_dru import install_layer_clearances
            install_layer_clearances(cfg, None, None, pcb_data)  # #498
            routing_obs = build_routing_obstacle_map(
                pcb_data, cfg, net_id, ball_layer,
                skip_pad_blocking=False, verbose=False)
            _block_outside_field(routing_obs)

            def _straight_strap(ball):
                """#1217: the exact segment to a same-net anchor ball (two where
                the balls stand at no multiple of 45 degrees), nearest first,
                when it clears every other net's
                copper as check_drc prices it. The 0.05-grid A* alone missed
                rp2350's C4 -> D5 diagonal, which has 23 um of slack against
                D4's via and grades clean."""
                from stub_layer_switching import (stub_clear_of_foreign_tracks,
                                                  stub_clear_of_foreign_pads)
                bx, by = ball.global_x, ball.global_y
                for ax, ay in sorted(anchors, key=lambda a: (a[0] - bx) ** 2
                                     + (a[1] - by) ** 2):
                    for way in eight_ways.ways((ax, ay), (bx, by)):
                        segs = [Segment(start_x=u[0], start_y=u[1], end_x=v[0], end_y=v[1],
                                        width=track_width, layer=ball_layer, net_id=net_id)
                                for u, v in zip(way, way[1:])]
                        if (stub_clear_of_foreign_tracks(segs, ball_layer, net_id,
                                                         pcb_data, cfg, set())[0]
                                and stub_clear_of_foreign_pads(segs, ball_layer,
                                                               net_id, pcb_data,
                                                               cfg, set())[0]):
                            return [{'start': u, 'end': v,
                                     'width': track_width, 'layer': ball_layer,
                                     'net_id': net_id} for u, v in zip(way, way[1:])]
                return None

            pending = list(net_balls)
            while pending:
                pending.sort(key=lambda b: min(
                    (b.global_x - ax) ** 2 + (b.global_y - ay) ** 2
                    for ax, ay in anchors))
                ball = pending.pop(0)
                segs = _straight_strap(ball)
                if segs is None:
                    segs, _pos = route_multi_source_to_pad(
                        anchors, ball, ball_layer, net_id, routing_obs, cfg)
                if not segs:
                    still_bare.append(f"{net_name} ball {ball.pad_number}")
                    continue
                # The A* emits one segment per grid cell; merge collinear runs.
                merged = [dict(segs[0])]
                for sg in segs[1:]:
                    pm = merged[-1]
                    if (pm['layer'] == sg['layer'] and pm['width'] == sg['width']
                            and pm['end'] == sg['start']):
                        dx1 = pm['end'][0] - pm['start'][0]
                        dy1 = pm['end'][1] - pm['start'][1]
                        dx2 = sg['end'][0] - sg['start'][0]
                        dy2 = sg['end'][1] - sg['start'][1]
                        if (abs(dx1 * dy2 - dy1 * dx2) < 1e-9
                                and dx1 * dx2 + dy1 * dy2 >= 0):
                            pm['end'] = sg['end']
                            continue
                    merged.append(dict(sg))
                tracks.extend(merged)
                for sg in merged:
                    pcb_data.segments.append(Segment(
                        start_x=sg['start'][0], start_y=sg['start'][1],
                        end_x=sg['end'][0], end_y=sg['end'][1],
                        width=sg['width'], layer=sg['layer'],
                        net_id=sg['net_id']))
                anchors.append((ball.global_x, ball.global_y))
                strapped += 1
    finally:
        # Appended copper was working state for this pass only; the caller
        # owns pcb_data (the GUI passes a live board's data).
        del pcb_data.segments[n_seg0:]
        del pcb_data.vias[n_via0:]
    return strapped, still_bare


def _rung_track_minimum(pcb_data, footprint, sizes, rungs) -> float:
    """The least width a rung of the fan-out's ladder may draw `footprint`'s
    escapes at under the board's track_width rules, at the call's `sizes`
    (design_rules.fanout_track_minimum); 0.0 without rungs or rules."""
    from design_rules import fanout_track_minimum
    if not rungs:
        return 0.0
    w = sizes['track_width']
    return fanout_track_minimum(pcb_data, footprint, w, sizes['clearance'],
                                min([w] + [f['track_width'] for f in rungs]))


def _underpad_shrink_rescue(footprint, pcb_data, grid, layers, up_kw,
                            tracks, vias_to_add, failed_nets, clearance_floor=0.0):
    """Retry balls the under-pad escape DROPPED, at the FAB FLOOR (#505).

    One rung, the tightest. Walking the whole ladder costs a full escape
    rebuild per rung -- ~200s each on a 285-ball 0.5mm array, and the
    escape-priority machinery already calls this more than once -- while an
    intermediate rung cannot fit where the floor does not.

    A dropped ball is an unrouted net the downstream router usually cannot
    rescue either -- it has no copper to pick up. The nominal width is a
    preference, not a constraint: the fab floor is what the board can actually
    be built to, so shrink toward it rather than shipping a hole. Each rung
    re-routes ONLY the still-failed balls, against the copper already
    committed (appended to pcb_data so the retry's obstacle build and its
    existing-copper checks both see it), so a narrower escape can thread a
    channel the nominal width could not while never grazing what shipped.

    Track, via AND clearance shrink together, because on a fine-pitch array the
    binding constraint is usually the CLEARANCE, not the track: between adjacent
    0.23mm pads on a 0.5mm pitch the gap is 0.27mm and a track needs
    `track + 2*clearance`, so orangecrab U3 does not fit at 0.1/0.1 (0.30), nor
    even at the 0.0762 track floor (0.276) -- only dropping clearance to the
    0.09 floor (0.256) opens it. Shrinking track/via alone rescued nothing
    there. Each rung is a real fab floor, and the caller's `--clearance` is a
    preference the ladder is explicitly allowed to escalate below (the same
    standard->advanced escalation the via clamp and the plane taps already do);
    the routed floor is what the .kicad_pro writeback records, so the board is
    graded at what actually shipped.

    `clearance_floor` (#1529): a class re-escape's class -- the ladder's
    clearance never goes below it, because KiCad grades the net there.
    """
    from bga_fanout.underpad import generate_underpad_escape
    from kicad_parser import Segment as _Seg, Via as _Via
    from bga_fanout.class_clearance import mark_laid

    ncu = (len(pcb_data.board_info.copper_layers)
           if pcb_data.board_info.copper_layers else 4)
    tw0 = up_kw['track_width']
    vs0, vd0 = up_kw['via_size'], up_kw['via_drill']
    cl0 = up_kw['clearance']
    # Ladder rungs strictly smaller than what we just tried (none under
    # --escalation off; raised to the board's minimums under board). No rung
    # draws a track below what a rule of the board asks of the part's nets.
    rungs = []
    _all = escalation_rungs(ncu)
    tw_least = _rung_track_minimum(pcb_data, footprint, up_kw, _all)
    for f in _all:
        tw = max(min(tw0, f['track_width']), tw_least)
        vs, vd = min(vs0, f['via_diameter']), min(vd0, f['via_drill'])
        cl = max(min(cl0, f['clearance']), clearance_floor)
        if (tw, vs, vd, cl) != (tw0, vs0, vd0, cl0) and (tw, vs, vd, cl) not in rungs:
            rungs.append((tw, vs, vd, cl))
    # Only the TIGHTEST rung (the fab floor). Walking the whole ladder costs a
    # full escape rebuild per rung -- on a 285-ball 0.5mm array that is ~200s
    # EACH, and the escape-priority machinery already calls us more than once.
    # An intermediate rung that fits where the floor does not cannot exist
    # (the floor is a subset of every rung's freedom), so the extra passes buy
    # only slightly wider copper on the rescued balls, at multiples of the cost.
    # Sort so the tightest (smallest track/via/clearance) is last, whatever
    # order the ladder yielded.
    rungs.sort(reverse=True)
    rungs = rungs[-1:]
    if not rungs:
        return tracks, vias_to_add, failed_nets

    _cc = up_kw.get('cancel_check')          # #621: rescue-pass head
    for (tw, vs, vd, cl) in rungs:
        if _cc and _cc():
            break
        still = set(failed_nets)
        # the failed nets' BARE balls only, counted per ball: only_pad_keys is
        # authoritative, so a multi-ball net's escaped balls were re-escaped
        # beside their own copper, and one ball's rescue cleared the whole net
        _twb = up_kw['track_width']
        _bv, _bt = _board_copper(pcb_data, {p.net_id for p in footprint.pads if p.net_name in still})
        _bare = [p for p in footprint.pads if p.net_id and p.net_name in still
                 and not ball_has_copper(p, vias_to_add + _bv, tracks + _bt, _twb)]
        keys = {(p.global_x, p.global_y) for p in _bare}
        if not keys:
            break
        _pcb = up_kw.get('progress_callback')
        if _pcb:
            _pcb(0, 0, f"BGA fanout {getattr(footprint, 'reference', '?')}: "
                       f"fab-floor rescue of {len(still)} dropped ball(s)...")
        n_seg0, n_via0 = len(pcb_data.segments), len(pcb_data.vias)
        try:
            for t in tracks:
                pcb_data.segments.append(_Seg(
                    start_x=t['start'][0], start_y=t['start'][1],
                    end_x=t['end'][0], end_y=t['end'][1],
                    width=t['width'], layer=t['layer'], net_id=t['net_id']))
            for v in vias_to_add:
                pcb_data.vias.append(_Via(
                    x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                    layers=v.get('layers') or ['F.Cu', 'B.Cu'],
                    net_id=v['net_id']))
            kw = dict(up_kw)
            kw.update(track_width=tw, via_size=vs, via_drill=vd, clearance=cl,
                      only_pad_keys=keys, verbose=False)
            t2, v2, f2 = generate_underpad_escape(
                footprint, pcb_data, grid, layers, **kw)
        finally:
            del pcb_data.segments[n_seg0:]
            del pcb_data.vias[n_via0:]
        # #1567: copper laid below the run clearance says so, for the class check
        mark_laid(t2 + v2, cl, cl0)
        _left = [p for p in _bare if not ball_has_copper(p, vias_to_add + v2 + _bv, tracks + t2 + _bt, _twb)]
        rescued = len(_bare) - len(_left)
        # Always report the attempt: a silent no-op rung is indistinguishable
        # from "the rescue never ran", which cost a debugging round.
        print(f"  Under-pad shrink rescue @ track {tw:.4f}mm / via {vs:.2f}mm / "
              f"clearance {cl:.4f}mm (nominal {tw0:.4f}/{vs0:.2f}/{cl0:.4f}): "
              f"rescued {rescued} of {len(_bare)} dropped ball(s)")
        if rescued:
            tracks = tracks + t2
            vias_to_add = vias_to_add + v2
            failed_nets = [p.net_name for p in _left]
            warn_fab_escalation('under-pad escape rescue')
        if not failed_nets:
            break
    return tracks, vias_to_add, failed_nets


#: the concrete copper layer a ball's surface escape is drawn on, or None
ball_surface_layer = pad_surface_layer


class _Laid:
    """Copper a surface walk keeps off: ITS, a row each (x1, y1, x2, y2, how far from its middle the walk's own middle has to stay, net). `near`: those of other
    nets (`and_none`: of none too) that a straight piece of the walk can be too near to, by their boxes, for the exact measure"""

    def __init__(self, its):
        import numpy as np
        self.its, a = its, np.array(its, dtype=float).reshape(-1, 6).T
        far = a[4] + 1e-6
        self.box, self.net = (np.minimum(a[0], a[2]) - far, np.minimum(a[1], a[3]) - far, np.maximum(a[0], a[2]) + far, np.maximum(a[1], a[3]) + far), a[5]

    def near(self, ax, ay, bx, by, net_id, and_none=False):
        (x0, y0, x1, y1), other = self.box, self.net != net_id
        if and_none:
            other |= self.net == 0
        return ((x0 <= max(ax, bx)) & (x1 >= min(ax, bx)) & (y0 <= max(ay, by)) & (y1 >= min(ay, by)) & other).nonzero()[0].tolist()


def _surface_gap_escape(footprint, pcb_data, tracks, vias_to_add,
                        failed_nets, track_width, clearance, exit_margin, pads_kept=None):
    """Vialess surface escape for terminally dropped balls (#652 directive 1).

    When the fab-floor via cannot fit the array pitch at all (orangecrab U3:
    0.25mm floor via on 0.5mm pitch busts the half-pitch budget by 3um, so
    every via site AND via-in-pad is illegal), the only legal escape is a
    TRACK threading the pad gaps on the ball's own layer -- how humans route
    outer-row balls. The legal band for the corridor centerline can be a few
    um wide and off-grid (161.393..161.397 for RAM_LDM), so this is exact
    interval arithmetic over obstacle projections, verified segment-by-
    segment against every pad/track/via -- never the router grid.

    Path shape per attempt: 45-degree jog from the ball centre to the
    corridor line one half-pitch over, then straight along the inter-column
    (or inter-row) corridor to the array edge + exit_margin. Emits plain
    tracks; no via. Tried toward each of the four array edges, nearest
    first. PADS_KEPT: a dict that holds the board's pads as rows from one
    walk to the next, where a caller asks for many."""
    import numpy as np
    from geometry_utils import (point_to_segment_distance as _p2s,
                                segment_to_segment_distance as _s2s)

    failed_nets = list(failed_nets)      # one entry per failed ball; removed one per ball served
    own_pads = list(footprint.pads)
    from check_drc import (BoardEdgeGate, FilledCopperGate,
                           laid_copper_edge_clearance)
    _edge_gate = BoardEdgeGate(pcb_data, laid_copper_edge_clearance(pcb_data, clearance))
    _filled_gate = FilledCopperGate(pcb_data)
    xs = sorted({round(p.global_x, 4) for p in own_pads})
    ys = sorted({round(p.global_y, 4) for p in own_pads})
    if len(xs) < 2 or len(ys) < 2:
        return tracks, failed_nets

    def _pitch(v):
        steps = [b - a for a, b in zip(v, v[1:]) if b - a > 1e-3]
        return min(steps) if steps else 0.0
    px, py = _pitch(xs), _pitch(ys)
    if px <= 0 or py <= 0:
        return tracks, failed_nets
    minx, maxx, miny, maxy = xs[0], xs[-1], ys[0], ys[-1]
    tw2 = track_width / 2.0
    eps = 1e-6

    pads_kept, _stands = {} if pads_kept is None else pads_kept, {}
    bands_of = lambda its: np.array(its, dtype=float).reshape(-1, 4).T       # noqa: E731

    def _pads(lay):
        """the pads with copper or a hole on LAY: (`_Laid`, [(x, y, half the band it takes of a corridor, net)] as columns, the pads themselves)"""
        key = lay, track_width, clearance
        if key not in pads_kept:
            rows, band, its = [], [], []
            for p in (p for fp2 in pcb_data.footprints.values() for p in fp2.pads if p.drill > 0 or lay in (p.layers or ())):
                hole = p.pad_type == 'np_thru_hole'
                need_half = p.drill / 2.0 if hole else max(p.size_x, p.size_y) / 2.0
                cl = max(clearance, pad_asks(p, lay))
                cx = p.hole_x if hole and p.hole_x is not None else p.global_x
                cy = p.hole_y if hole and p.hole_y is not None else p.global_y
                rows.append((cx, cy, cx, cy, need_half + tw2 + cl - eps, p.net_id))
                band.append((p.global_x, p.global_y, need_half + tw2 + (clearance if hole else cl), p.net_id))
                its.append(p)
            pads_kept[key] = _Laid(rows), bands_of(band), its
        return pads_kept[key]

    def _vias():
        """the vias as `_pads` has the pads: the board's and this call's write list (through barrels, all layers)"""
        if 'vias' not in _stands:
            its = [*((v.x, v.y, v.size, v.net_id) for v in pcb_data.vias), *((v['x'], v['y'], v['size'], v['net_id']) for v in vias_to_add)]
            _stands['vias'] = (_Laid([(x, y, x, y, size / 2.0 + tw2 + clearance - eps, n) for x, y, size, n in its]),
                               bands_of([(x, y, size / 2.0 + tw2 + clearance, n) for x, y, size, n in its]))
        return _stands['vias']

    def _tracks(lay):
        """the tracks on LAY: the board's and the write list's, as it stands"""
        if _stands.get(lay, (None,))[0] is not tracks:
            its = [*((s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.net_id) for s in pcb_data.segments if s.layer == lay),
                   *((*t['start'], *t['end'], t['width'], t['net_id']) for t in tracks if t['layer'] == lay)]
            _stands[lay] = tracks, _Laid([(*ends, w / 2.0 + tw2 + clearance - eps, n) for *ends, w, n in its])
        return _stands[lay][1]

    def _seg_clear(ax, ay, bx, by, net_id, lay, skip_pad):
        """Exact clearance check of candidate segment AB (width track_width,
        layer lay) against every foreign pad / track / via, committed write
        lists included. Returns True if legal at `clearance`."""
        # #1677, #1682: the board's edges and a filled graphic's interior.
        if _edge_gate.segment_refused(ax, ay, bx, by, track_width) \
                or _filled_gate.segment_hit(ax, ay, bx, by, track_width, lay, net_id,
                                            clearance) is not None:
            return False
        at = ax, ay, bx, by
        pads, _band, whose = _pads(lay)
        for k in pads.near(*at, net_id, and_none=True):
            if whose[k] is not skip_pad and _p2s(*pads.its[k][:2], *at) < pads.its[k][4]:
                return False
        vias, trk = _vias()[0], _tracks(lay)
        return not (any(_p2s(*vias.its[k][:2], *at) < vias.its[k][4] for k in vias.near(*at, net_id))
                    or any(_s2s(*at, *trk.its[k][:4]) < trk.its[k][4] for k in trk.near(*at, net_id)))

    def _corridor_band(c0, horiz, lo, hi, net_id, lay):
        """Feasible interval for the corridor centerline coordinate around
        c0 (a half-pitch line): project every pad/via within the corridor's
        run [lo, hi] (the along-axis range) onto the cross axis and subtract
        forbidden bands. Tracks are left to the exact verify. Returns the
        centre of the widest surviving sub-interval, or None."""
        half = (px if horiz else py) / 2.0
        lo_b, hi_b = c0 - half * 0.49, c0 + half * 0.49
        bands = []
        for (x, y, need, net), and_none in ((_pads(lay)[1], True), (_vias()[1], False)):
            along, cross = (x, y) if horiz else (y, x)
            a, b = cross - need, cross + need
            on = (lo - 0.3 <= along) & (along <= hi + 0.3) & (net != net_id if not and_none else (net != net_id) | (net == 0)) & (b > lo_b) & (a < hi_b)
            bands += zip(a[on].tolist(), b[on].tolist())
        # Sweep: collect candidate centre points = midpoints of free gaps
        # between overlapping forbidden bands, clipped to [lo_b, hi_b].
        bands.sort()
        free = []
        cur = lo_b
        for a, b in bands:
            if a > cur:
                free.append((cur, min(a, hi_b)))
            cur = max(cur, b)
            if cur >= hi_b:
                break
        if cur < hi_b:
            free.append((cur, hi_b))
        free = [(a, b) for (a, b) in free if b - a > eps]
        if not free:
            return None
        # Widest gap, width to a nanometre: two equal slivers either
        # side of a via sitting on the corridor line are a tie, and the
        # first (lower coordinate) wins rather than the last bit.
        a, b = max(free, key=lambda ab: round(ab[1] - ab[0], 6))
        return (a + b) / 2.0

    # Each failed net once, and every one of its BARE balls: a net's escaped
    # balls were walked again beside their own copper, and one ball served
    # cleared every entry of the net (a VCC_3V3 with three failed balls:
    # its escaped ball re-walked three times, no bare ball served, the
    # failed list emptied -- a false success)
    for fnet in list(dict.fromkeys(failed_nets)):
        _bv, _bt = _board_copper(pcb_data, {p.net_id for p in own_pads if p.net_name == fnet})
        fpads = [p for p in own_pads if p.net_name == fnet
                 and not ball_has_copper(p, vias_to_add + _bv, tracks + _bt, track_width)]
        for p in fpads:
            done = False
            lay = ball_surface_layer(p, footprint)
            if lay is None:
                continue
            bx, by = p.global_x, p.global_y
            nid = p.net_id
            # Four exits, nearest edge first -- distances rounded to a
            # nanometre, so a corner ball's two equal edges stay equal and
            # the list order decides (the last bit used to, and the same
            # board shifted in memory took the other edge)
            exits = sorted([
                ('S', maxy - by), ('N', by - miny),
                ('E', maxx - bx), ('W', bx - minx)], key=lambda t: round(t[1], 6))
            for d, _dist in exits:
                horiz = d in ('E', 'W')
                sgn = 1 if d in ('S', 'E') else -1
                pit = px if horiz else py
                cpit = py if horiz else px
                end = ((maxx if d == 'E' else minx) if horiz
                       else (maxy if d == 'S' else miny))
                end += sgn * max(exit_margin, 0.5)
                along0 = (bx if horiz else by) + sgn * pit / 2.0
                for side in (-1, 1):
                    c0 = (by if horiz else bx) + side * cpit / 2.0
                    lo, hi = sorted((along0, end))
                    c = _corridor_band(c0, horiz, lo, hi, nid, lay)
                    import os as _dbg2
                    if _dbg2.environ.get('KICAD_FANOUT_RESCUE_DEBUG'):
                        print(f"  [rescue-debug] {fnet} dir={d} side={side} "
                              f"c0={c0:.3f} run=[{lo:.2f},{hi:.2f}] band={c}")
                    if c is None:
                        continue
                    # onto the band's own line at 45 degrees
                    turn = (bx if horiz else by) + sgn * abs(c - (by if horiz else bx))
                    if horiz:
                        j = (turn, c)
                        e = (end, c)
                    else:
                        j = (c, turn)
                        e = (c, end)
                    _ok1 = _seg_clear(bx, by, j[0], j[1], nid, lay, p)
                    _ok2 = _ok1 and _seg_clear(j[0], j[1], e[0], e[1], nid, lay, p)
                    if _dbg2.environ.get('KICAD_FANOUT_RESCUE_DEBUG'):
                        print(f"  [rescue-debug]   diag_ok={_ok1} corridor_ok={_ok2}")
                    if not _ok2:
                        continue
                    tracks = tracks + [
                        {'start': (bx, by), 'end': j, 'width': track_width,
                         'layer': lay, 'net_id': nid},
                        {'start': j, 'end': e, 'width': track_width,
                         'layer': lay, 'net_id': nid}]
                    if fnet in failed_nets:
                        failed_nets.remove(fnet)
                    print(f"  Surface rescue (#652): {fnet} ball {p.pad_number} escaped {d} with "
                          f"a vialess pad-gap track (corridor "
                          f"{'y' if horiz else 'x'}={c:.4f}, band found by "
                          f"exact geometry)")
                    done = True
                    break
                if done:
                    break
    return tracks, failed_nets


def _underpad_rip_rescue(footprint, pcb_data, grid, layers, up_kw,
                         tracks, vias_to_add, failed_nets, max_victims=4,
                         clearance_floor=0.0):
    """Rip-swap rescue (#652 directive 2). A terminally dropped ball at the
    fab floor is usually boxed in by a NEIGHBOUR's committed escape via, not
    by fixed board copper (orangecrab U3 RAM_LDM: the 0.25mm via floor on a
    0.5mm pitch leaves ~one legal gap site per neighbourhood, and whichever
    ball claims it first strands the next). For each dropped ball, evict the
    nearest same-component escaped neighbours one at a time and re-run the
    under-pad escape for the PAIR (failed ball + victim) at the fab floor
    against everything else -- the pair search can trade sites in a way two
    independent single-ball runs never see. Accept only a strict win (both
    escape); otherwise the eviction is reverted, so the swap never ships
    fewer escapes than it started with. Diff-pair halves are never victims
    (a pair re-run would fall back single-ended)."""
    from bga_fanout.underpad import generate_underpad_escape
    from kicad_parser import Segment as _Seg, Via as _Via
    from bga_fanout.class_clearance import mark_laid

    ncu = (len(pcb_data.board_info.copper_layers)
           if pcb_data.board_info.copper_layers else 4)
    # Pair re-runs go straight to the tightest rung (same reasoning as the
    # shrink rescue: an intermediate rung cannot fit where the floor does not).
    floor = None
    for f in escalation_rungs(ncu):
        floor = f
    tw = up_kw['track_width']
    if floor:
        tw = max(min(tw, floor['track_width']),
                 _rung_track_minimum(pcb_data, footprint, up_kw, [floor]))
    vs = min(up_kw['via_size'], floor['via_diameter']) if floor else up_kw['via_size']
    vd = min(up_kw['via_drill'], floor['via_drill']) if floor else up_kw['via_drill']
    cl0 = up_kw['clearance']
    cl = min(cl0, floor['clearance']) if floor else cl0
    cl = max(cl, clearance_floor)       # #1529: never below a re-escape's class

    dp_nets = set()
    for _pr in (up_kw.get('diff_pairs') or {}).values():
        for _pp in (getattr(_pr, 'p_pad', None), getattr(_pr, 'n_pad', None)):
            if _pp is not None and _pp.net_name:
                dp_nets.add(_pp.net_name)

    pads_by_net = {}
    for p in footprint.pads:
        if p.net_name:
            pads_by_net.setdefault(p.net_name, []).append(p)
    nid2name = {p.net_id: p.net_name for p in footprint.pads if p.net_name}
    _prio_names = {nid2name.get(i) for i in (up_kw.get('priority_nets') or ())}   # a bus's: never a victim
    # a victim is a net this call escapes: the joint escape lays planned plane
    # drops in the escape result, and evicting their net took every drop of
    # it (zynq U1: GND evicted three times, 6 plane balls left undropped)
    _nf = up_kw.get('net_filter_fn')
    escaped_via_nets = {}   # net_name -> [(x, y)] of its committed escape vias
    for v in vias_to_add:
        nm = nid2name.get(v['net_id'])
        if nm:
            escaped_via_nets.setdefault(nm, []).append((v['x'], v['y']))

    from geometry_utils import point_to_segment_distance as _p2s_r
    from itertools import groupby as _groupby
    pads_kept = {}      # (_surface_gap_escape's: no pad moves meanwhile)

    for fnet in list(dict.fromkeys(failed_nets)):
        if fnet not in failed_nets:
            continue
        # the net's BARE balls: only_pad_keys is authoritative, so its escaped
        # balls were re-escaped beside their own copper
        _bv, _bt = _board_copper(pcb_data, {p.net_id for p in pads_by_net.get(fnet, [])})
        fpads = [p for p in pads_by_net.get(fnet, [])
                 if not ball_has_copper(p, vias_to_add + _bv, tracks + _bt, tw)]
        if not fpads:
            continue
        fx = sum(p.global_x for p in fpads) / len(fpads)
        fy = sum(p.global_y for p in fpads) / len(fpads)
        # Rank victims by their COPPER's distance to the failed ball --
        # tracks included, not just vias: the binding blocker can be a
        # neighbour's escape track snaking through the ball's only surface
        # corridor while its via sits far away (orangecrab U3: USER_BUTTON's
        # stub passes 0.09mm from RAM_LDM's corridor; its via is >0.8mm out).
        cand_d = {}
        for nm, vlist in escaped_via_nets.items():
            if nm == fnet or nm in dp_nets or nm in failed_nets or nm in _prio_names \
                    or (_nf is not None and not _nf(nm)):
                continue
            if not vlist:
                # A net can be enrolled with an EMPTY via list (a vialess
                # surface escape, or a drop recorded before its via
                # landed) -- min() over it crashed the whole fanout on
                # daisho + orangecrab in the set3 screen.
                continue
            d = min(math.hypot(vx - fx, vy - fy) for (vx, vy) in vlist)
            cand_d[nm] = min(cand_d.get(nm, 9e9), d)
        for t in tracks:
            nm = nid2name.get(t['net_id'])
            if not nm or nm == fnet or nm in dp_nets or nm in failed_nets or nm in _prio_names \
                    or (_nf is not None and not _nf(nm)):
                continue
            d = _p2s_r(fx, fy, t['start'][0], t['start'][1],
                       t['end'][0], t['end'][1])
            if d < 1.5:
                cand_d[nm] = min(cand_d.get(nm, 9e9), d)
        # Distance to a nanometre: two neighbours equally far (the
        # symmetric pair on a regular pitch) are an exact tie, and the
        # last bit used to order them -- the same board moved 10 mm
        # evicted the other one (0.42499 vs 0.42500 printed as 0.42 and
        # 0.43) and the whole pass followed it. Ties go by name.
        cands = sorted((round(d, 6), nm) for nm, d in cand_d.items())

        def _attempt(victim, d):
            """One eviction, three shapes in turn: the pair re-run through
            the engine; the failed ball's vialess surface walk with the
            victim re-escaped around it; both by surface walks. Returns the
            write lists it would ship (plus the escape-via bookkeeping and
            the log line), or None. Touches nothing outside."""
            vic_nids = {p.net_id for p in pads_by_net.get(victim, ())}
            t2base = [t for t in tracks if nid2name.get(t['net_id']) != victim]
            v2base = [v for v in vias_to_add if nid2name.get(v['net_id']) != victim]
            keys = ({(p.global_x, p.global_y) for p in fpads}
                    | {(p.global_x, p.global_y)
                       for p in pads_by_net.get(victim, ())})
            n_seg0, n_via0 = len(pcb_data.segments), len(pcb_data.vias)
            try:
                for t in t2base:
                    pcb_data.segments.append(_Seg(
                        start_x=t['start'][0], start_y=t['start'][1],
                        end_x=t['end'][0], end_y=t['end'][1],
                        width=t['width'], layer=t['layer'], net_id=t['net_id']))
                for v in v2base:
                    pcb_data.vias.append(_Via(
                        x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                        layers=v.get('layers') or ['F.Cu', 'B.Cu'],
                        net_id=v['net_id']))
                kw = dict(up_kw)
                kw.update(track_width=tw, via_size=vs, via_drill=vd,
                          clearance=cl, only_pad_keys=keys, verbose=False)
                t2, v2, f2 = generate_underpad_escape(
                    footprint, pcb_data, grid, layers, **kw)
            finally:
                del pcb_data.segments[n_seg0:]
                del pcb_data.vias[n_via0:]
            mark_laid(t2 + v2, cl, cl0)           # #1567
            if fnet not in f2 and victim not in f2:
                return {
                    'tracks': t2base + t2, 'vias': v2base + v2,
                    'evn': {victim: [(v['x'], v['y']) for v in v2
                                     if v['net_id'] in vic_nids],
                            fnet: [(v['x'], v['y']) for v in v2
                                   if nid2name.get(v['net_id']) == fnet]},
                    'msg': (f"  Rip-swap rescue (#652): evicted {victim} "
                            f"(copper {d:.2f}mm away), re-escaped BOTH it and "
                            f"{fnet} at the fab floor")}
            # Attempt B: the via world may be closed regardless (the fab-
            # floor via can bust the half-pitch budget outright) -- with
            # this victim evicted, try the vialess SURFACE walk for the
            # failed ball, then re-escape the victim through the engine
            # against the surface track.
            if not env_knobs.FANOUT_SURFACE_RESCUE:
                return None
            t_surf, f_surf = _surface_gap_escape(
                footprint, pcb_data, t2base, v2base, [fnet],
                tw, cl, up_kw.get('exit_margin', 0.5), pads_kept)
            if fnet in f_surf:
                return None
            _had = {id(t) for t in t2base}
            mark_laid([t for t in t_surf if id(t) not in _had], cl, cl0)   # #1567
            n_seg0, n_via0 = len(pcb_data.segments), len(pcb_data.vias)
            try:
                for t in t_surf:
                    pcb_data.segments.append(_Seg(
                        start_x=t['start'][0], start_y=t['start'][1],
                        end_x=t['end'][0], end_y=t['end'][1],
                        width=t['width'], layer=t['layer'], net_id=t['net_id']))
                for v in v2base:
                    pcb_data.vias.append(_Via(
                        x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                        layers=v.get('layers') or ['F.Cu', 'B.Cu'],
                        net_id=v['net_id']))
                kw = dict(up_kw)
                kw.update(track_width=tw, via_size=vs, via_drill=vd,
                          clearance=cl, verbose=False,
                          only_pad_keys={(p.global_x, p.global_y)
                                         for p in pads_by_net.get(victim, ())})
                t3, v3, f3 = generate_underpad_escape(
                    footprint, pcb_data, grid, layers, **kw)
            finally:
                del pcb_data.segments[n_seg0:]
                del pcb_data.vias[n_via0:]
            mark_laid(t3 + v3, cl, cl0)           # #1567
            if victim not in f3:
                return {
                    'tracks': t_surf + t3, 'vias': v2base + v3,
                    'evn': {victim: [(v['x'], v['y']) for v in v3
                                     if v['net_id'] in vic_nids]},
                    'msg': (f"  Rip-swap rescue (#652): evicted {victim} "
                            f"(copper {d:.2f}mm away); {fnet} escaped by VIALESS "
                            f"surface walk, {victim} re-escaped around it")}
            # The victim may ALSO be surface-escapable (the classic shape:
            # a last-row ball whose original escape was a long surface
            # walkabout through the failed ball's corridor -- orangecrab
            # USER_BUTTON J17). Single-ball victims only: the walk serves
            # one ball per net.
            if len(pads_by_net.get(victim, ())) == 1:
                t_surf2, f_surf2 = _surface_gap_escape(
                    footprint, pcb_data, t_surf, v2base, [victim],
                    tw, cl, up_kw.get('exit_margin', 0.5), pads_kept)
                if victim not in f_surf2:
                    _had = {id(t) for t in t_surf}
                    mark_laid([t for t in t_surf2 if id(t) not in _had], cl, cl0)   # #1567
                    return {
                        'tracks': t_surf2, 'vias': v2base,
                        'evn': {victim: None},
                        'msg': (f"  Rip-swap rescue (#652): evicted {victim} "
                                f"(copper {d:.2f}mm away); BOTH it and {fnet} "
                                f"re-escaped by vialess surface walks")}
            return None

        def _copper(tl):
            return sum(math.hypot(t['end'][0] - t['start'][0],
                                  t['end'][1] - t['start'][1]) for t in tl)

        # Nearest victim first, one at a time -- except that victims at the
        # SAME distance (the symmetric pair on a regular pitch, an exact tie
        # to the nanometre) are all tried and the RESULT decides: fewest
        # vias, least copper, then name. The last bit of the distance used
        # to pick one, and the same board moved 10 mm picked the other.
        rescued = False
        for d, grp in _groupby(cands[:max_victims], key=lambda t: t[0]):
            outs = []
            for _d, victim in grp:
                o = _attempt(victim, d)
                if o is not None:
                    outs.append((o, victim))
            if not outs:
                continue
            o, victim = min(outs, key=lambda ov: (
                len(ov[0]['vias']), round(_copper(ov[0]['tracks']), 6), ov[1]))
            tracks = o['tracks']
            vias_to_add = o['vias']
            # per ball: a surface walk serves one ball, so a net with more bare
            # balls keeps an entry for each still bare
            failed_nets = [n for n in failed_nets if n != fnet] + [
                fnet for p in pads_by_net.get(fnet, [])
                if not ball_has_copper(p, vias_to_add + _bv, tracks + _bt, tw)]
            for nm, lst in o['evn'].items():
                if lst is None:
                    escaped_via_nets.pop(nm, None)
                else:
                    escaped_via_nets[nm] = lst
            print(o['msg'] + (f" [{len(outs)} equally near victims tried, "
                              f"judged by vias then copper]" if len(outs) > 1 else ""))
            warn_fab_escalation('rip-swap escape rescue')
            rescued = True
            break
        if not rescued and cands:
            print(f"  Rip-swap rescue (#652): {fnet} still dropped after "
                  f"trying {min(len(cands), max_victims)} eviction(s)")
    return tracks, vias_to_add, failed_nets


def _bus_frame(bus, layer_map=None):
    """`bus` (see generate_bga_fanout) carried into another routing frame: every layer name renamed (its nets and
    their layers are all it holds, and a turn moves neither)"""
    if not bus:
        return bus
    out = dict(bus)
    if layer_map:
        out['net_layers'] = {n: [layer_map(L) for L in ls] for n, ls in (bus.get('net_layers') or {}).items()}
    return out


def _bus_engine_args(bus, pcb_data):
    """`bus` as the joint escape engine takes it: net ids"""
    if not bus:
        return {}
    byname = {n.name: i for i, n in pcb_data.nets.items()}
    return dict(net_layers={byname[n]: list(ls) for n, ls in (bus.get('net_layers') or {}).items() if n in byname},
                priority_nets={byname[n] for n in (bus.get('priority') or ()) if n in byname})


@contextmanager
def _on_the_board(pcb_data, tracks, vias):
    """TRACKS and VIAS of this fan-out as copper of the board for the block"""
    from kicad_parser import Segment, Via
    n_seg, n_via = len(pcb_data.segments), len(pcb_data.vias)
    pcb_data.segments += [Segment(start_x=t['start'][0], start_y=t['start'][1], end_x=t['end'][0], end_y=t['end'][1], width=t['width'],
                                  layer=t['layer'], net_id=t['net_id']) for t in tracks]
    pcb_data.vias += [Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'], layers=v.get('layers') or ['F.Cu', 'B.Cu'], net_id=v['net_id'])
                      for v in vias]
    try:
        yield
    finally:
        del pcb_data.segments[n_seg:]
        del pcb_data.vias[n_via:]


def _lay_pairs_first(footprint, pcb_data, patterns, net_filter, layers, layer_costs, track_width, clearance, gap, via_size, via_drill,
                     exit_margin, net_clearances, hole_to_hole, vias_too, no_inner_top_layer, tell, grid_step=0.0):
    """(tracks, vias, [the pairs laid]): pair_ways for the pairs of FOOTPRINT that PATTERNS name, both of whose balls this call
    fans out and none has copper yet"""
    from bga_fanout.pair_ways import Room, pairs_first
    from kicad_dru import install_layer_clearances, install_pair_rule_channels
    names = own_pairs(footprint, pcb_data, net_filter, patterns)
    pairs = {i: q for i, q in find_differential_pairs(footprint, names, pcb_data).items()
             if not (_direct_route_nets & {q.p_pad.net_name, q.n_pad.net_name})} if names else {}
    if pairs:
        had = _board_copper(pcb_data, {p.net_id for q in pairs.values() for p in (q.p_pad, q.n_pad)})
        pairs = {i: q for i, q in pairs.items() if not any(ball_has_copper(p, *had, track_width) for p in (q.p_pad, q.n_pad))}
    grid = analyze_bga_grid(footprint) if pairs else None
    if grid is None:
        return [], [], []
    tell(f"ways out for {len(pairs)} pair(s)...")
    costs = dict(zip(layers, layer_costs)) if layer_costs else {}
    open_ = [l for l in layers if costs.get(l, 1.0) >= 0]
    config = GridRouteConfig(layers=open_, track_width=track_width, clearance=clearance, via_size=via_size, via_drill=via_drill)
    install_layer_clearances(config, None, None, pcb_data)
    config.set_net_clearances({int(n): float(c) for n, c in (net_clearances or {}).items()}, ())
    nets = {p.net_id for q in pairs.values() for p in (q.p_pad, q.n_pad)}
    install_pair_rule_channels(config, pcb_data, nets)
    others = {p.net_id for p in footprint.pads if p.net_id and p.net_id not in nets and len(pcb_data.pads_by_net.get(p.net_id, ())) > 1
              and (not net_filter or matches_net_filter(p.net_name, net_filter, board_net_names(pcb_data)))}
    tracks, vias, on = pairs_first(Room(footprint, pcb_data, grid, open_, costs, config, gap, exit_margin, nets, others, grid_step), pairs, via_drill,
                                   hole_to_hole, vias_too, lambda net: top_layer_barred(no_inner_top_layer, net))
    if on:
        print(f"  {len(on)} of {len(pairs)} differential pair(s) laid first, side by side: " + ', '.join(
            f'{n} on {l}' for l, n in sorted(Counter(on.values()).items(), key=lambda t: open_.index(t[0]))))
    return tracks, vias, [pairs[i] for i in on]


def _generate_bga_fanout_core(footprint: Footprint,
                        pcb_data: PCBData,
                        net_filter: Optional[List[str]] = None,
                        diff_pair_patterns: Optional[List[str]] = None,
                        layers: List[str] = None,
                        track_width: float = 0.1,
                        clearance: float = 0.1,
                        diff_pair_gap: float = 0.101,
                        exit_margin: float = 0.5,
                        primary_escape: str = 'horizontal',
                        force_escape_direction: bool = False,
                        rebalance_escape: bool = False,
                        via_size: float = 0.5,
                        via_drill: float = 0.3,
                        check_for_previous: bool = False,
                        no_inner_top_layer: bool = False,
                        escape_method: str = 'auto',
                        grid_step: float = 0.0,
                        layer_costs: Optional[List[float]] = None,
                        escape_dir_hints: Optional[Dict[Tuple[float, float],
                                                        str]] = None,
                        _pad_filter: Optional[Set[Tuple[float, float]]] = None,
                        _ignore_prefanned: bool = False,
                        _single_pass: bool = False,
                        # #581: > 0 forbids via-in-pad (underpad escapes run
                        # dog-bone); None auto-reads the .kicad_pro record.
                        same_net_pad_clearance: Optional[float] = None,
                        # #1070: the drill hole-to-hole floor to space this
                        # engine's vias at. None = the board's own
                        # min_hole_to_hole (else the fixed default); either
                        # way raised to the fab floor.
                        hole_to_hole_clearance: Optional[float] = None,
                        # progress_callback(current, total, label): forwarded
                        # into every recursion (rotated frame, #129 passes,
                        # the underpad retry) and the underpad engine's
                        # per-ball loops, so the GUI status line moves during
                        # the minutes a large array takes. None = silent.
                        progress_callback=None,
                        cancel_check=None,
                        bus=None,
                        # #1529: {net_id: class clearance}, resolved and capped
                        # by generate_bga_fanout. Inert when no class stands
                        # above `clearance`.
                        net_clearances: Optional[Dict[int, float]] = None,
                        # #1529: a class re-escape's own class -- no rescue
                        # rung goes below it. 0: the fab ladder as before.
                        _clearance_floor: float = 0.0,
                        # #1529: this call's escape is the one the class
                        # check grades (set by that check; never by a caller).
                        _class_checked: bool = False,
                        # the nets of the pairs whose own ways are laid (the call
                        # that laid them): their balls are done
                        _pairs_laid: frozenset = frozenset()) -> Tuple[List[Dict], List[Dict], List[Dict]]:
    """
    Generate BGA fanout tracks for a footprint.

    Creates:
    1. 45-degree stubs from pads to channels
    2. Channel segments extending to BGA boundary exit
    3. Differential pairs routed together on same layer
    4. Vias at pads where routing starts on non-top layer

    Args:
        footprint: The BGA footprint
        pcb_data: Full PCB data
        net_filter: Optional list of net patterns to include
        diff_pair_patterns: Glob patterns for differential pair nets (e.g., '*lvds*')
        layers: Available routing layers (all connected via pad vias)
        track_width: Width of fanout tracks
        clearance: Minimum clearance between tracks
        diff_pair_gap: Gap between P and N traces of a differential pair
        exit_margin: How far past BGA boundary to extend
        primary_escape: Primary escape direction preference ('horizontal' or 'vertical')
        via_size: Size of vias to add at pads (default 0.5mm)
        via_drill: Drill size for vias (default 0.3mm)
        check_for_previous: If True, skip pads that already have fanout tracks
        no_inner_top_layer: If True, inner pads cannot use F.Cu (top layer)
        escape_method: 'auto' (default) runs the channel router and, if it drops
            any ball, retries with the under-pad grid escape and keeps whichever
            escapes more (issue #288).
            'channel' is the 45-stub + channel router (with
            differential-pair support). 'underpad' is the dense-array grid escape
            (issue #122): every signal ball drops a via in its pad and routes
            straight UNDER the pad field on an inner layer, jogging into a
            between-ball channel only to dodge a via. It escapes fully-populated
            arrays the channel router can't (ulx3s 22x22). When diff_pair_patterns
            are given it escapes those pairs COUPLED (issue #182) - via-free on
            the top layer for edge pairs, on an inner layer with via-in-pad for
            deeper ones - so route_diff picks them up. Power/plane nets are
            skipped (they tap their plane). 'jointescape' is the under-pad
            engine laying a whole-array PLAN (escape_dir_hints full moves,
            plane drops and straps) before its generic phases, with `bus`'s
            per-net layers and priority; no step of the tools asks for it.

    Returns:
        Tuple of (tracks, vias_to_add, vias_to_remove, failed_nets)
    """
    _entry_args = dict(locals())   # the call as made, for the face wrapper below
    _bnames = board_net_names(pcb_data)     # (a literal names the net it is: net_queries.named_net)
    if bus and escape_method != 'jointescape':
        raise ValueError("bga_fanout: `bus` is the joint escape engine's (escape_method='jointescape'); another "
                         "engine would lay the balls without its constraints")
    # #621 escape-pass head. EVERY escape pass -- the rotated-frame recursion,
    # both escape-priority passes, the single-pass coverage probe and the
    # under-pad auto-fallback -- is a call to THIS function, so one check here
    # is the head of all of them. It returns an empty result rather than
    # raising: an exception here would be eaten by the `except Exception`
    # swallowers this package is full of -- which is the reason the cancel
    # contract is cooperative. Nothing is added to
    # failed_nets: no ball was tried, so nothing failed.
    if cancel_check and cancel_check():
        return [], [], [], []

    if layers is None:
        layers = ["F.Cu", "B.Cu"]

    _ref_prog = getattr(footprint, 'reference', '?')

    def _prog(what):
        if progress_callback:
            progress_callback(0, 0, f"BGA fanout {_ref_prog}: {what}")

    # #581: an active (> 0) same-net pad via clearance forbids via-in-pad, so
    # the escape runs in DOG-BONE mode (#128: via in the diagonal inter-ball
    # gap): the under-pad one, and the channel engine's, which puts a via in
    # each ball it leads out on another layer and laid them there all the
    # same. Explicit param wins; None auto-reads the record a chain step
    # persisted into the sibling .kicad_pro.
    if same_net_pad_clearance is None:
        from protected_nets import read_snpc_for_pcb_data as _read_snpc581
        same_net_pad_clearance = _read_snpc581(pcb_data)
    # #621 head-of-all-escape-work. Every path into this engine -- the
    # rotated-frame recursion, both escape-priority passes, the single-pass
    # probe, the under-pad auto-fallback -- is a call to THIS function, so one
    # check here is the head of all of them. It returns an empty result rather
    # than raising: an exception would be eaten by the `except Exception`
    # swallowers this package is full of -- which is the reason the cancel
    # contract is cooperative. Nothing is added to failed_nets: no ball was
    # tried, so nothing failed.
    if cancel_check and cancel_check():
        return [], [], [], []

    if same_net_pad_clearance > 0 and escape_method in ('auto', 'channel', 'underpad'):
        print(f"  Same-net pad via clearance {same_net_pad_clearance:g}mm "
              f"(#581): the escape runs dog-bone (no via-in-pad)")
        escape_method = 'dogbone'
    # the joint escape engine takes the same rule as its own dog-bone mode:
    # the method stays 'jointescape', so the frames and passes below keep it
    _joint_dogbone = same_net_pad_clearance > 0 and escape_method == 'jointescape'
    if _joint_dogbone:
        print(f"  Same-net pad via clearance {same_net_pad_clearance:g}mm "
              f"(#581): joint escape runs dog-bone (no via-in-pad)")

    # Non-orthogonally-placed parts (issue #137): the grid/escape logic below is
    # global-axis-bound, so rotate the whole board into this footprint's frame
    # (where its balls are axis-aligned), run the pipeline, and map the resulting
    # tracks/vias back. Orthogonal placements skip this and are unaffected.
    # #498: fanout copper must obey the board's per-layer .kicad_dru clearance
    # rules. The channel/under-pad engines are scalar-clearance throughout, so
    # compose CONSERVATIVELY: floor the scalar at the largest rule on any layer
    # this fanout may use (tighten only -- taking a relaxing rule from one
    # layer would under-space the others). The obstacle maps below get the
    # exact per-layer map; exact per-layer self-spacing inside the escape
    # engines is future work. Placed BEFORE the rotated-frame recursion so the
    # rotated run inherits the floored value (idempotent: re-floor is a no-op).
    from kicad_dru import board_layer_clearance_map
    _lcl_498 = board_layer_clearance_map(pcb_data)
    # A rule area holding the whole ball field (bga_fanout.area_view): its
    # rule replaces the net classes and every rule before it in the file, so
    # only the layer rules after it floor the scalar, the classes go, and the
    # run clearance rises to the room's value where the room tightens it. The
    # room's rule binds every ball, so a fab-floor rescue stops at its value,
    # as it stops at a scoped rule's (#1565).
    from bga_fanout.area_view import part_view
    _room = part_view(pcb_data, footprint)
    if _room is not None:
        _lcl_498 = _room.layer_map(_lcl_498)
        clearance = _room.clearance(clearance)
        net_clearances = {}
        _clearance_floor = max(_clearance_floor, _room.value)
    _mx_498 = max((v for l, v in _lcl_498.items() if l in (layers or [])),
                  default=None)
    if _mx_498 is not None and _mx_498 > clearance:
        print(f"  .kicad_dru: fanout clearance floored {clearance} -> {_mx_498} "
              f"(largest per-layer rule on the escape layers, #498)")
        clearance = _mx_498
    # A rule region the ball field stands in -- the part's own courtyard a
    # rule is conditioned on, a rule area on some of the layers -- floors
    # the scalars the same way: the clearance at the region's where it is
    # above the run's, the track width at its track_width minimum.
    from area_clearance import part_region_floors
    _rc, _rw, _rlines = part_region_floors(pcb_data, footprint, layers, clearance,
                                           track_width)
    for _l in _rlines:
        print(f"  {_l}")
    if _rc > clearance:
        _clearance_floor = max(_clearance_floor, _rc)
    clearance, track_width = _rc, _rw
    LAST_LAID_AT.setdefault('clearance', clearance)     # (the call's own; its passes follow)
    LAST_LAID_AT.setdefault('track_width', track_width)

    from bga_fanout.flip_frame import (is_back_side, to_front_frame, flip_hints,
                                       flip_results, other_layer)
    if is_back_side(footprint):
        # a part on the BACK fans out as the mirror of the same part on
        # the front: the board turned over in memory, the core run again
        # on the part now on F (so the rotation wrapper below still
        # applies), the copper mirrored back
        print(f"  {footprint.reference} sits on {footprint.layer} - routing the board "
              f"turned over and mirroring back (flip_frame)")
        rp, back = to_front_frame(pcb_data, footprint.reference)
        _args = dict(_entry_args)
        _args['footprint'] = rp.footprints[footprint.reference]
        _args['pcb_data'] = rp
        # the rule floors above were read on the board as it is drawn (a
        # region's layers and outline are the real board's): the turned run
        # takes them as its own, and can only raise them again
        _args['clearance'] = clearance
        _args['track_width'] = track_width
        _args['_clearance_floor'] = _clearance_floor
        _args['escape_dir_hints'] = flip_hints(escape_dir_hints, footprint, rp, back)
        from bga_fanout.flip_frame import _FLIP_FACE
        _args['bus'] = _bus_frame(bus, layer_map=other_layer)
        # ...AND EVERY ARGUMENT THAT NAMES A LAYER (2026-09-17). The frame
        # renames F.Cu<->B.Cu on every pad, segment, via, zone and
        # footprint, so a name the caller passed still means the side it
        # meant on the REAL board -- which inside the frame is the other
        # one. Forwarded unmapped, a back part told to avoid F.Cu laid 14
        # tracks ON F.Cu and none on its own B.Cu (4-layer fixture,
        # awx/repro/repro_flip_layer_args.py).
        #
        # TWO STEPS, and the second is why a plain rename is not enough.
        # `layer_costs` is POSITIONAL (aligned with `layers`, #519), so the
        # rename alone keeps costs on the right layers -- but the engine
        # ALSO reads `layers[0]` as "the top escape layer" (:3236 refuses
        # to have it forbidden) while underpad instead resolves
        # `layers.index(footprint.layer)`. Under the symmetric default
        # ['F.Cu','B.Cu'] the rename REORDERS the pair and moves layers[0]
        # off the face the part is on, which broke the back==mirror(front)
        # guarantee (test_fanout_flip_frame 16/16 -> 15/16). So after
        # renaming, bring the part's own (turned) layer back to the front,
        # permuting `layer_costs` by the SAME permutation so costs stay on
        # their layers. A caller who already leads with the part's layer
        # (the 4-layer case) is unaffected -- it is already at index 0.
        if layers:
            _m = [other_layer(_L) for _L in layers]
            _c = list(layer_costs) if layer_costs else None
            _own = str(_args['footprint'].layer or '')
            if _own in _m and _m.index(_own) != 0:
                _i = _m.index(_own)
                _perm = [_i] + [_j for _j in range(len(_m)) if _j != _i]
                _m = [_m[_j] for _j in _perm]
                if _c is not None and len(_c) == len(_perm):
                    _c = [_c[_j] for _j in _perm]
            _args['layers'] = _m
            if _c is not None:
                _args['layer_costs'] = _c
        for _a in ('_fanout_all_foreign_immovable',):
            if hasattr(pcb_data, _a):
                setattr(rp, _a, getattr(pcb_data, _a))
        _res = _generate_bga_fanout_core(**_args)
        if hasattr(rp, '_fanout_plan_report'):
            pcb_data._fanout_plan_report = rp._fanout_plan_report
        tracks, vias_to_add, vias_to_remove, failed_nets = _res
        flip_results(tracks, vias_to_add, vias_to_remove, back)
        return tracks, vias_to_add, vias_to_remove, failed_nets

    from bga_fanout.rotate_frame import (needs_frame, to_axis_aligned_frame,
                                         back_transform_results)
    if needs_frame(footprint.rotation):
        print(f"  {footprint.reference} placed at {footprint.rotation:.1f}° - routing "
              f"in the footprint frame and mapping back (issue #137; every "
              f"rotation since #622's pose gate)")
        rp, back = to_axis_aligned_frame(pcb_data, footprint.reference)
        # escape_dir_hints are keyed by BOARD pad position and name
        # BOARD directions; the core runs in the footprint frame, so
        # re-key each hint to the rotated pad and rotate its direction
        _hints = escape_dir_hints
        if _hints:
            import math as _m
            _rot = {p.pad_number: p for p in rp.footprints[
                footprint.reference].pads}
            _vec = {'right': (1.0, 0.0), 'left': (-1.0, 0.0),
                    'down': (0.0, 1.0), 'up': (0.0, -1.0)}
            from bga_fanout.rotate_frame import forward_transform
            _fwd = forward_transform(pcb_data, footprint.reference)
            # a face turns exactly as the geometry does: the same map,
            # applied to a unit vector. (It used to turn by MINUS the
            # angle, the opposite sense to the frame; the chain's first
            # quarter-turn array then asked for the face opposite its
            # exit point and every escape fell back to via-in-pad.)
            _o = _fwd(footprint.x, footprint.y)
            _moved = {}
            for p in footprint.pads:
                d = _hints.get((round(p.global_x, 3), round(p.global_y, 3)))
                q = _rot.get(p.pad_number)
                if d is None or q is None:
                    continue
                if escape_method == 'jointescape' and isinstance(d, dict) and d.get('kind') in ('strap', 'drop'):
                    # a joint plan's strap or drop has no face: the ball a
                    # strap joins and a drop's via site are BOARD points,
                    # carried into the frame
                    _moved[(round(q.global_x, 3), round(q.global_y, 3))] = (
                        dict(d, to=_fwd(*d['to'])) if d['kind'] == 'strap' else dict(d, site=_fwd(*d['site'])))
                    continue
                _full = d if isinstance(d, dict) else None
                d = _full['face'] if _full else d
                if d not in _vec:
                    continue
                vx, vy = _vec[d]
                _r = _fwd(footprint.x + vx, footprint.y + vy)
                rx, ry = _r[0] - _o[0], _r[1] - _o[1]
                nd = min(_vec, key=lambda k: (_vec[k][0] - rx) ** 2
                         + (_vec[k][1] - ry) ** 2)
                if _full:
                    # a full move's exit and via site are BOARD points: carry
                    # them into the routing frame with the pads
                    _m = dict(_full)
                    _m['face'] = nd
                    if _m.get('exit') is not None:
                        _m['exit'] = _fwd(*_m['exit'])
                    if _m.get('site') is not None:
                        _m['site'] = _fwd(*_m['site'])
                    if _m.get('path'):
                        _m['path'] = [_fwd(*q) for q in _m['path']]
                    if escape_method == 'jointescape' and _m.get('legs'):
                        # a joint plan's move is laid on its own legs
                        _m['legs'] = [(_fwd(*a), _fwd(*b), L) for (a, b, L) in _m['legs']]
                    nd = _m
                _moved[(round(q.global_x, 3), round(q.global_y, 3))] = nd
            _hints = _moved
        _bus_rot = bus
        tracks, vias_to_add, vias_to_remove, failed_nets = _generate_bga_fanout_core(
            rp.footprints[footprint.reference], rp,
            net_filter=net_filter, diff_pair_patterns=diff_pair_patterns, layers=layers,
            track_width=track_width, clearance=clearance, diff_pair_gap=diff_pair_gap,
            exit_margin=exit_margin, primary_escape=primary_escape,
            force_escape_direction=force_escape_direction, rebalance_escape=rebalance_escape,
            via_size=via_size, via_drill=via_drill, check_for_previous=check_for_previous,
            no_inner_top_layer=no_inner_top_layer, escape_method=escape_method,
            grid_step=grid_step, layer_costs=layer_costs,
            escape_dir_hints=_hints,
            same_net_pad_clearance=same_net_pad_clearance,
            hole_to_hole_clearance=hole_to_hole_clearance,
            cancel_check=cancel_check,
            progress_callback=progress_callback,
            bus=_bus_rot,
            net_clearances=net_clearances,
            _clearance_floor=_clearance_floor,
            _class_checked=_class_checked)
        back_transform_results(tracks, vias_to_add, vias_to_remove, back)
        return tracks, vias_to_add, vias_to_remove, failed_nets

    # #1529: net classes. The escape engines space a run at ONE clearance;
    # KiCad grades each pair at max(clearance, class A, class B). The
    # engines price the obstacle's class themselves (the obstacle maps, the
    # pad map, the under-pad registries); the ESCAPING ball's class is priced
    # here: the escape runs as before, every pair of its copper is graded at
    # the pair's class, and a ball whose escape falls short is re-escaped
    # with its class as the run clearance (bga_fanout.class_clearance). Here,
    # in the part's own frame, so the re-escape's ball keys are this frame's.
    # #1565: a class/type-scoped or track-scoped .kicad_dru rule binding a
    # net of the part is priced the same way (rules_bind: a board with no
    # such rule never reaches it).
    # #1567: a class counts when it stands above the lowest clearance this
    # escape may lay copper at (laid_floor: the fab-floor rescue's), not
    # above the run clearance -- the rescue lays copper below a class
    # between the two.
    from bga_fanout.class_clearance import rules_bind, laid_floor
    if (not _class_checked and _pad_filter is None and not _single_pass
            and ((net_clearances
                  and max(net_clearances.values())
                  > laid_floor(pcb_data, clearance, _clearance_floor) + 1e-9)
                 or rules_bind(pcb_data, footprint, clearance))):
        from bga_fanout.class_clearance import class_reescape
        _args = dict(_entry_args, _class_checked=True, clearance=clearance)
        return class_reescape(_generate_bga_fanout_core, _args,
                              _generate_bga_fanout_core(**_args))

    # #472 direct-route deferral (KICAD_FANOUT_DIRECT=1): balls whose nearest
    # target is surface-reachable get NO stub -- the stub carpet is itself the
    # wall that seals the pocket (human ottercast: USB_D pure F.Cu, 0 vias).
    # Applied ONCE at entry as '!' net-filter exclusions so both engines and
    # both escape-priority passes inherit; qualifying diff pairs are dropped
    # at the pair-discovery sites via _direct_route_nets. The route steps'
    # bare-ball zone exemption (setup_bga_exclusion_zones) keeps the deferred
    # balls routable.
    global _direct_route_nets
    if (_pad_filter is None and not _single_pass
            and env_knobs.FANOUT_DIRECT):
        from bga_fanout.escape import direct_route_candidates
        _dp_probe = (find_differential_pairs(footprint, diff_pair_patterns, pcb_data)
                     if diff_pair_patterns else None)
        _names, _notes = direct_route_candidates(
            pcb_data, footprint, net_filter=net_filter,
            diff_pairs=_dp_probe, clearance=clearance)
        if _names:
            print(f"  #472 direct-route deferral: {len(_names)} net(s) skip "
                  f"fanout (surface-reachable):")
            for _nm, _pn, _why in _notes:
                print(f"    {_nm} (ball {_pn}): {_why}")
            net_filter = list(net_filter or ['*']) + ['!' + n for n in _names]
            _direct_route_nets = set(_names)
    elif _pad_filter is None and not _single_pass:
        _direct_route_nets = set()
    # served-under-the-part deferral (KICAD_FANOUT_SKIP_UNDER=1, 2026-09-19):
    # a ball whose net's every off-footprint pad lies inside the ball field
    # (a ZQ resistor, a decoupling cap on the far side) gets NO stub -- its
    # connection is a via at the ball and a short far-side track, never an
    # escape to the edge. Same plumbing as #472: '!' exclusions inherited by
    # both engines and both passes, the balls kept routable by the route
    # steps' bare-ball zone exemption through _direct_route_nets.
    if (_pad_filter is None and not _single_pass
            and env_knobs.FANOUT_SKIP_UNDER):
        from bga_fanout.escape import under_part_candidates
        _u_names, _u_notes = under_part_candidates(
            pcb_data, footprint, net_filter=net_filter)
        if _u_names:
            print(f"  served-under-the-part deferral: {len(_u_names)} net(s) skip "
                  f"fanout (their targets lie inside the ball field):")
            for _nm, _pn, _why in _u_notes:
                print(f"    {_nm} (ball {_pn}): {_why}")
            net_filter = list(net_filter or ['*']) + ['!' + n for n in _u_names]
            _direct_route_nets = set(_direct_route_nets) | set(_u_names)

    # The pairs first, each by the cheapest way out for the two of them together (pair_ways); then this same call for all
    # other balls, round their copper. A pair with no way of that kind is left to the methods below.
    if diff_pair_patterns and _pad_filter is None and not _single_pass and not _pairs_laid and escape_method != 'jointescape':
        _pt, _pv, _on = _lay_pairs_first(footprint, pcb_data, diff_pair_patterns, net_filter, layers, layer_costs, track_width, clearance,
                                         diff_pair_gap, via_size, via_drill, exit_margin, net_clearances, hole_to_hole_clearance,
                                         vias_too=escape_method != 'dogbone' and not same_net_pad_clearance > 0,
                                         no_inner_top_layer=no_inner_top_layer, tell=_prog, grid_step=grid_step)
        if _on:
            _names = frozenset(p.net_name for q in _on for p in (q.p_pad, q.n_pad))
            _args = dict(_entry_args, _class_checked=True, _pairs_laid=_names, clearance=clearance, track_width=track_width,
                         _clearance_floor=_clearance_floor, net_clearances=net_clearances, net_filter=net_filter,
                         diff_pair_patterns=[n for n in own_pairs(footprint, pcb_data, net_filter, diff_pair_patterns) if n not in _names])
            with _on_the_board(pcb_data, _pt, _pv):
                _t, _v, _gone, _failed = _generate_bga_fanout_core(**_args)
            return _pt + _t, _pv + _v, _gone, _failed

    # Escape priority for multi-ball nets (issue #129). Escape channels are
    # the scarce resource on a dense array (#122), and a net only NEEDS one
    # escape -- later routing can pick up its other balls inside the BGA
    # (--no-bga-zones). So instead of letting every ball compete at once:
    #   pass 1: fan ONE ball per net (the first in pad order) plus all
    #           single-ball nets and diff pairs -- net coverage first;
    #   pass 2: fan the remaining EXTRA balls with pass-1 copper committed --
    #           they take whatever escape room is left. An extra that fails
    #           is a SOFT failure (its net escaped); an extra that succeeds
    #           for a net whose pass-1 ball failed RESCUES the net.
    #   pass 3: extras that could not escape get a quick intra-BGA A* strap
    #           to their net's fanned copper; still-bare balls are left for
    #           the main router and reported.
    # Boards without multi-ball nets take a single pass, byte-identical to
    # the old behavior. The joint escape engine takes none of it: its plan
    # already chose which of a net's balls escape and which strap to them.
    if _pad_filter is None and not _single_pass and escape_method != 'jointescape':
        _nc_ids = single_pad_net_ids(footprint, pcb_data)
        _pair_nets: Set[str] = set()
        if diff_pair_patterns:
            for _pr in find_differential_pairs(footprint, diff_pair_patterns, pcb_data).values():
                if _pr.p_pad and _pr.p_pad.net_name:
                    _pair_nets.add(_pr.p_pad.net_name)
                if _pr.n_pad and _pr.n_pad.net_name:
                    _pair_nets.add(_pr.n_pad.net_name)
        # Nets whose balls already carry copper (a prior fanout / partial
        # route) are the existing check_for_previous machinery's business.
        _ball_pts: Dict[int, List[Tuple[float, float]]] = {}
        for _p in footprint.pads:
            if _p.net_id:
                _ball_pts.setdefault(_p.net_id, []).append((_p.global_x, _p.global_y))
        _prefanned: Set[int] = set()
        for _s in pcb_data.segments:
            for (_px, _py) in _ball_pts.get(_s.net_id, ()):
                if ((abs(_s.start_x - _px) < 0.05 and abs(_s.start_y - _py) < 0.05)
                        or (abs(_s.end_x - _px) < 0.05 and abs(_s.end_y - _py) < 0.05)):
                    _prefanned.add(_s.net_id)
                    break
        _seen_nets: Set[int] = set()
        _extras: List = []
        for _p in footprint.pads:
            if not _p.net_name or _p.net_id == 0:
                continue
            if _p.net_name.lower().startswith('unconnected-'):
                continue
            if _p.net_id in _nc_ids or _p.net_id in _prefanned:
                continue
            if _p.net_name in _pair_nets:
                continue
            if net_filter and not matches_net_filter(_p.net_name, net_filter, _bnames):
                continue
            if _p.net_id in _seen_nets:
                _extras.append(_p)
            else:
                _seen_nets.add(_p.net_id)
        if _extras:
            _kw = dict(
                net_filter=net_filter, diff_pair_patterns=diff_pair_patterns,
                layers=layers, track_width=track_width, clearance=clearance,
                diff_pair_gap=diff_pair_gap, exit_margin=exit_margin,
                primary_escape=primary_escape,
                force_escape_direction=force_escape_direction,
                rebalance_escape=rebalance_escape, via_size=via_size,
                via_drill=via_drill, no_inner_top_layer=no_inner_top_layer,
                escape_method=escape_method, grid_step=grid_step,
                layer_costs=layer_costs, escape_dir_hints=escape_dir_hints,
                same_net_pad_clearance=same_net_pad_clearance,
                hole_to_hole_clearance=hole_to_hole_clearance,
                cancel_check=cancel_check,
                progress_callback=progress_callback,
                bus=bus, net_clearances=net_clearances,
                _clearance_floor=_clearance_floor, _pairs_laid=_pairs_laid)
            # Coverage gate (issue #367): the legacy single pass runs FIRST.
            # When it escapes every ball there is nothing for prioritization
            # to improve -- reshuffling the escape competition only butterflies
            # the downstream chain (ottercast_audio: 4 needlessly strapped
            # balls cascaded into +10 disconnected nets). Escape priority is
            # strictly a RESCUE for boards where the single pass drops balls.
            t0, v0, vr0, f0 = _generate_bga_fanout_core(
                footprint, pcb_data, check_for_previous=check_for_previous,
                _single_pass=True, **_kw)
            if not f0:
                return t0, v0, vr0, f0
            _n_nets = len({_p.net_id for _p in _extras})
            print(f"  Escape priority (issue #129): single pass dropped "
                  f"{len(f0)} ball(s) and {_n_nets} multi-ball net(s) have "
                  f"{len(_extras)} extra ball(s) -- retrying with one escape "
                  f"per net first, extra escapes second")
            _prog("escape priority pass 1 (one ball per net)...")
            # The fab-floor track clamp (issue #223) lives below this block;
            # the strap helper and cross-pass guard must use the CLAMPED width
            # (each recursive pass clamps its own escape copper internally).
            from list_nets import fab_floors as _ff
            _ncu = (len(pcb_data.board_info.copper_layers)
                    if pcb_data.board_info.copper_layers else 2)
            _tw = max(track_width, _ff(_ncu)['track_width'])
            # never a ball whose net already carries copper: only_pad_keys is
            # authoritative, so pass 1 re-fanned every PREFANNED net (a board
            # fanned after the bus step: new stubs on 34 of the 45 routed bus
            # nets); their copper stays an obstacle, as the single pass keeps it
            _all_keys = {(_p.global_x, _p.global_y) for _p in footprint.pads
                         if _p.net_id not in _prefanned}
            _extra_keys = {(_p.global_x, _p.global_y) for _p in _extras}
            _prog("escape priority pass 1 (one ball per net)...")
            tracks, vias_to_add, vias_to_remove, failed_nets = _generate_bga_fanout_core(
                footprint, pcb_data, check_for_previous=check_for_previous,
                _pad_filter=_all_keys - _extra_keys, **_kw)
            # Pass 2: extras route against pass-1 copper (check_for_previous
            # turns on existing-track collision checks; filter membership
            # overrides its net-level "already fanned" skip).
            _n_seg0, _n_via0 = len(pcb_data.segments), len(pcb_data.vias)
            try:
                from kicad_parser import Segment as _Seg, Via as _Via
                for _t in tracks:
                    pcb_data.segments.append(_Seg(
                        start_x=_t['start'][0], start_y=_t['start'][1],
                        end_x=_t['end'][0], end_y=_t['end'][1],
                        width=_t['width'], layer=_t['layer'], net_id=_t['net_id']))
                for _v in vias_to_add:
                    pcb_data.vias.append(_Via(
                        x=_v['x'], y=_v['y'], size=_v['size'], drill=_v['drill'],
                        layers=_v.get('layers') or ['F.Cu', 'B.Cu'],
                        net_id=_v['net_id']))
                _prog(f"escape priority pass 2 ({len(_extras)} extra ball(s))...")
                # Pass 2 routes AROUND pass-1 copper, which the channel engine
                # does not see: under 'auto' its extras crossed pass-1 tracks
                # outright (zynq_ad9364 U1: VCC_1V0 extras at 0.000 mm from
                # three other nets' pass-1 escapes), and since it dropped fewer
                # balls than the under-pad retry, auto kept it -- then the guard
                # below threw away 5 whole chains (14 balls). The under-pad
                # engine builds its grid from the board's copper, so pass 2
                # takes it whenever the caller left the choice to auto.
                _kw2 = dict(_kw, escape_method='underpad') if escape_method == 'auto' else _kw
                t2, v2, vr2, f2 = _generate_bga_fanout_core(
                    footprint, pcb_data, check_for_previous=True,
                    _pad_filter=_extra_keys, _ignore_prefanned=True, **_kw2)
            finally:
                del pcb_data.segments[_n_seg0:]
                del pcb_data.vias[_n_via0:]
            # Cross-pass DRC guard: the channel engine's collision primitive
            # misses diagonal-vs-straight grazes, its post-validation passes
            # recheck only foreign PADS, and the underpad engine's via-in-pad
            # placement can land on pass-1 copper -- so a pass-2 escape can
            # ship sub-clearance to pass-1 copper. Extras are best-effort:
            # drop the offending BALL's connected copper (its chain of tracks
            # + via); the ball joins the strap pool below. Grazes within the
            # sub-grid rounding tolerance (#70) are left alone.
            from geometry_utils import (segment_to_segment_distance,
                                        point_to_segment_distance)
            _guard_tol = 0.02

            def _k(pt):
                return (round(pt[0], 3), round(pt[1], 3))

            # Connected components of pass-2 copper (endpoint adjacency,
            # per net): the drop unit for a graze.
            _parent = {}

            def _find(a):
                while _parent[a] != a:
                    _parent[a] = _parent[_parent[a]]
                    a = _parent[a]
                return a

            def _union(a, b):
                _parent.setdefault(a, a)
                _parent.setdefault(b, b)
                ra, rb = _find(a), _find(b)
                if ra != rb:
                    _parent[ra] = rb

            for _i, _t in enumerate(t2):
                a = (_t['net_id'],) + _k(_t['start'])
                b = (_t['net_id'],) + _k(_t['end'])
                _parent.setdefault(a, a)
                _parent.setdefault(b, b)
                _union(a, b)
            _bad_comps = set()
            for _t in t2:
                node = (_t['net_id'],) + _k(_t['start'])
                hit = False
                for _o in tracks:
                    if _o['layer'] == _t['layer'] and _o['net_id'] != _t['net_id']:
                        d = segment_to_segment_distance(
                            _t['start'][0], _t['start'][1], _t['end'][0], _t['end'][1],
                            _o['start'][0], _o['start'][1], _o['end'][0], _o['end'][1])
                        if d < _t['width'] / 2 + _o['width'] / 2 + clearance - _guard_tol:
                            hit = True
                            break
                if not hit:
                    for _ov in vias_to_add:
                        if _ov['net_id'] != _t['net_id']:
                            d = point_to_segment_distance(
                                _ov['x'], _ov['y'], _t['start'][0], _t['start'][1],
                                _t['end'][0], _t['end'][1])
                            if d < _ov['size'] / 2 + _t['width'] / 2 + clearance - _guard_tol:
                                hit = True
                                break
                if hit:
                    _bad_comps.add(_find(node))
            for _v in v2:
                node = (_v['net_id'],) + _k((_v['x'], _v['y']))
                # A bare via-in-pad (no adjacent pass-2 track) is its own
                # drop unit.
                _parent.setdefault(node, node)
                for _o in tracks:
                    if _o['net_id'] == _v['net_id']:
                        continue
                    d = point_to_segment_distance(
                        _v['x'], _v['y'], _o['start'][0], _o['start'][1],
                        _o['end'][0], _o['end'][1])
                    if d < _v['size'] / 2 + _o['width'] / 2 + clearance - _guard_tol:
                        _bad_comps.add(_find(node))
                        break
            if _bad_comps:
                def _t_bad(_t):
                    return _find((_t['net_id'],) + _k(_t['start'])) in _bad_comps

                def _v_bad(_v):
                    node = (_v['net_id'],) + _k((_v['x'], _v['y']))
                    return node in _parent and _find(node) in _bad_comps
                _dropped_balls = sorted({
                    f"{_p.net_name} ball {_p.pad_number}" for _p in _extras
                    if ((_p.net_id,) + _k((_p.global_x, _p.global_y))) in _parent
                    and _find((_p.net_id,) + _k((_p.global_x, _p.global_y))) in _bad_comps})
                print(f"  Escape priority: dropped {len(_bad_comps)} extra "
                      f"escape chain(s) grazing pass-1 copper (balls go to "
                      f"the strap pool): {', '.join(_dropped_balls)}")
                t2 = [_t for _t in t2 if not _t_bad(_t)]
                v2 = [_v for _v in v2 if not _v_bad(_v)]
            _rescued = {_p.net_name for _p in _extras
                        if _p.net_name in failed_nets and _p.net_name not in f2
                        and any(_t['net_id'] == _p.net_id for _t in t2)}
            if _rescued:
                print(f"  Escape priority: extra-ball escape rescued "
                      f"{len(_rescued)} net(s): {', '.join(sorted(_rescued))}")
            tracks.extend(t2)
            vias_to_add.extend(v2)
            vias_to_remove.extend(vr2)
            failed_nets = [n for n in failed_nets if n not in _rescued]
            # Extras whose ball still carries no copper: soft failures if the
            # net escaped -- strap them to the net's copper (pass 3); a net
            # with NO escape at all stays in failed_nets.
            _escaped_names = {n for n in ({_p.net_name for _p in _extras}
                                          | set())
                              if n not in failed_nets}
            _bare = [_p for _p in _extras
                     if _p.net_name in _escaped_names
                     and not ball_has_copper(_p, vias_to_add, tracks, _tw)]
            if _bare:
                _prog(f"strapping {len(_bare)} unescaped extra ball(s)...")
                _n_strap, _still = _strap_unescaped_extras(
                    footprint, pcb_data, _bare, tracks, vias_to_add,
                    _tw, clearance, via_size, via_drill, grid_step)
                print(f"  Escape priority: {len(_bare)} extra ball(s) had no "
                      f"escape room; strapped {_n_strap} to their net's fanout "
                      f"inside the BGA ({len(_still)} left for the router)"
                      + (f": {', '.join(_still)}" if _still else ""))
            # #621: a CANCELLED pass has not measured anything, so it must
            # never win this comparison. Its loops broke early, which makes
            # `failed_nets` artificially SHORT (untried balls are not failures)
            # -- so "fewer dropped balls" would read a truncated pass as the
            # better result and throw away the completed single pass's copper.
            # Measured by neutering this guard and re-running ulx3s U1 with a
            # cancel fired ~4s in: the truncated pass WINS (`Under-pad escape wins:
            # 185 -> 0 dropped ball(s)`) and the run ships 0 signal escapes;
            # with the guard it ships 26. Keep the incumbent.
            if cancel_check and cancel_check():
                print(f"  Escape priority: cancelled mid-pass -- keeping the "
                      f"single-pass result ({len(f0)} dropped ball(s)); a "
                      f"truncated pass has measured nothing to compare. Those "
                      f"balls are UNRESCUED, not clearance failures -- and this "
                      f"copper is kept on the strength of a comparison that "
                      f"never ran, so a completed run may ship a different set.")
                return t0, v0, vr0, f0
            # Keep whichever result covers more nets; ties keep the single
            # pass (issue #367 -- mirror the channel/underpad auto-retry's
            # "ties keep the incumbent").
            # #621: a CANCELLED pass has an artificially SHORT failed list --
            # its loops broke early, so balls it never tried are absent from
            # both ledgers. Comparing lengths would then let a truncated pass
            # look like the better result and throw away the completed pass's
            # copper. Measured by neutering this guard and re-running ulx3s U1
            # with a cancel ~4s in: the truncated pass WINS and the run ships 0
            # signal escapes where it otherwise ships 26. Keep the incumbent.
            if cancel_check and cancel_check():
                print("  Escape priority: cancelled mid-pass -- keeping the "
                      "single-pass result")
                return t0, v0, vr0, f0
            # Both results counted on the SAME terms, in this pass's own order:
            # NETS left with no escaped ball first (net coverage -- a net needs
            # one escape, its other balls are reached inside the array), then
            # BARE BALLS. The two lists compared here before were not on the
            # same terms: pass 1's failed NETS (an extra that stayed bare is a
            # soft failure, absent from it) against the single pass's failed
            # BALLS -- so a priority result that covered no more nets and left
            # more balls bare could win (zynq_ad9364 U1 under-pad: a single
            # pass with every net covered and 1 ball bare lost to one with 3).
            _cands = [_p for _p in footprint.pads if _p.net_id and _p.net_name
                      and not _p.net_name.lower().startswith('unconnected-')
                      and _p.net_id not in _nc_ids and _p.net_id not in _prefanned
                      and (not net_filter or matches_net_filter(_p.net_name, net_filter, _bnames))]

            def _score(vs, ts):
                bare, cov = 0, {}
                for _p in _cands:
                    _c = ball_has_copper(_p, vs, ts, _tw)
                    bare += not _c
                    cov[_p.net_id] = cov.get(_p.net_id, False) or _c
                return sum(1 for _c in cov.values() if not _c), bare
            _s0, _s1 = _score(v0, t0), _score(vias_to_add, tracks)
            if _s1 < _s0:
                print(f"  Escape priority wins: {_s0[0]} -> {_s1[0]} net(s) with no "
                      f"escape, {_s0[1]} -> {_s1[1]} bare ball(s); using it")
                return tracks, vias_to_add, vias_to_remove, failed_nets
            print(f"  Escape priority did not improve ({_s1[0]} vs {_s0[0]} net(s) "
                  f"with no escape, {_s1[1]} vs {_s0[1]} bare ball(s)) - keeping "
                  f"the single-pass result")
            return t0, v0, vr0, f0

    # --layer-costs (issue #288): same semantics as route.py -- a NEGATIVE cost
    # forbids the layer (no escape copper placed there; e.g. a soon-to-be-plane
    # inner layer), a positive cost >= 1.0 is a preference weight. The channel
    # engine tries layers in list order, so its non-top layers are re-sorted
    # cheapest-first (the top layer stays first: edge escapes are hardwired to
    # it). The under-pad engine keeps the user's physical order (its via spans
    # use layers[0]/layers[-1]) and applies only the forbidden-layer exclusion.
    underpad_layers = layers
    underpad_layer_costs = None  # costs aligned with underpad_layers (#519)
    balance_layers = layers
    if layer_costs:
        if len(layer_costs) != len(layers):
            raise ValueError(f"--layer-costs needs one value per layer "
                             f"({len(layers)} layers, got {len(layer_costs)})")
        for lname, cost in zip(layers, layer_costs):
            if cost >= 0 and (cost < 1.0 or cost > 1000):
                raise ValueError(f"Layer cost for {lname} must be negative "
                                 f"(forbidden) or between 1.0 and 1000, got {cost}")
        if layer_costs[0] < 0:
            raise ValueError(f"The top escape layer ({layers[0]}) cannot be "
                             f"forbidden - edge escapes are placed on it")
        keep = [(l, c) for l, c in zip(layers, layer_costs) if c >= 0]
        dropped_layers = [l for l, c in zip(layers, layer_costs) if c < 0]
        if dropped_layers:
            print(f"  Layer costs: excluding forbidden layer(s) "
                  f"{', '.join(dropped_layers)} from the fanout")
        underpad_layers = [l for l, _ in keep]
        # #519: hand the auto-fallback retry the costs for the SURVIVING
        # layers (len-aligned with underpad_layers, all >= 0) so the recursive
        # call sees exactly what a direct --escape-method underpad run sees.
        # MEASURED INERT today (529-ball A/B: identical copper): the under-pad
        # engine ignores positive weights by design -- its via spans need the
        # physical layer order (see above) -- so only the forbidden-layer
        # exclusion shapes its copper. This is consistency, not behavior;
        # weighted under-pad layer assignment would be a new measured feature.
        underpad_layer_costs = [c for _, c in keep]
        # The even-distribution rebalance would spread escapes right back onto
        # the costly layers the greedy assignment just avoided, so it only
        # balances across the cheapest tier; costlier layers keep only the
        # overflow routes the greedy pass could not fit elsewhere.
        min_cost = min(c for _, c in keep)
        balance_layers = [l for l, c in keep if c <= min_cost + 1e-9]
        if keep[0][0] not in balance_layers:
            # rebalance treats its first entry as the top layer (edge escapes)
            balance_layers = [keep[0][0]] + balance_layers
        if escape_method in ('underpad', 'dogbone', 'jointescape'):
            layers = underpad_layers
        else:
            layers = [keep[0][0]] + [l for l, _ in
                                     sorted(keep[1:], key=lambda lc: lc[1])]
            if layers != underpad_layers:
                print(f"  Layer costs: channel escape layer preference: "
                      f"{' > '.join(layers)}")

    # Fab-floor clamp (issue #223): an escape stub thinner than the board's
    # minimum manufacturable track width is un-routable at the stated fab class
    # (usb_sniffer's /T_USB_* bus was emitted at 0.100mm against a 0.127mm
    # 2-layer floor -> a whole bus of TRACK-WIDTH violations). The width is a
    # parameter, not a search outcome, so clamp it up to the fab floor here --
    # mirroring the same clamp route.py / check_drc.py already apply.
    from list_nets import fab_floors
    ncu = len(pcb_data.board_info.copper_layers) if pcb_data.board_info.copper_layers else 2
    fab_min_track = fab_floors(ncu)['track_width']
    if track_width < fab_min_track - 1e-9:
        print(f"  Track width {track_width:.4f}mm is below the {ncu}-layer fab "
              f"floor {fab_min_track:.4f}mm - clamping escape stubs up (issue #223)")
        track_width = fab_min_track

    grid = analyze_bga_grid(footprint)
    if grid is None:
        print(f"Warning: {footprint.reference} doesn't appear to be a BGA")
        print(f"  For a perimeter/2-row connector or staggered package, try: "
              f"qfn_fanout.py --component {footprint.reference} "
              f"--escape-method underpad --allow-via-in-pad")
        return [], [], [], []

    # Sanity-check pad geometry before escaping (see qfn_fanout): overlapping
    # same-footprint pads mean the pad rotation/size is modelled wrong.
    from check_pads import find_pad_overlaps
    try:
        _ov = find_pad_overlaps(pcb_data, component=footprint.reference)
    except Exception as _exc:                                # noqa: BLE001
        # #1111: the check measures a custom pad's copper with shapely now;
        # a geometry failure on one odd pad must not abort a fanout over
        # what is only a warning.
        print(f"  WARNING: the pad-geometry check for {footprint.reference} "
              f"could not run ({type(_exc).__name__}: {_exc})")
        _ov = []
    if _ov:
        print(f"  WARNING: {footprint.reference} has {len(_ov)} overlapping "
              f"different-net pad pair(s) - pad geometry looks wrong, fanout "
              f"may be placed across pads. Run: python3 py_router/check_pads.py <board> "
              f"--component {footprint.reference}")

    print(f"BGA Grid Analysis for {footprint.reference}:")
    print(f"  Pitch: {grid.pitch_x:.2f} x {grid.pitch_y:.2f} mm")
    print(f"  Grid: {len(grid.rows)} rows x {len(grid.cols)} columns")
    print(f"  Center: ({grid.center_x:.2f}, {grid.center_y:.2f})")
    print(f"  Boundary: X[{grid.min_x:.2f}, {grid.max_x:.2f}], Y[{grid.min_y:.2f}, {grid.max_y:.2f}]")

    # Escape-budget guard (issue #158). The channel engine runs one escape track down
    # the half-pitch between adjacent via columns, so via/2 + track/2 + clearance must
    # fit the half-pitch or an escape grazes the neighbouring column's via by the
    # deficit -- and the run still reports failed:0, since the success metric ignores
    # sub-clearance grazes. We have all four numbers here, so warn (don't silently
    # ship the graze). Doesn't apply to underpad, which routes under the pad field.
    if escape_method not in ('underpad', 'dogbone', 'jointescape'):
        _budget = escape_budget(
            min(grid.pitch_x, grid.pitch_y) / 2.0, via_size, via_drill, track_width,
            clearance, len(pcb_data.board_info.copper_layers or []) or 2)
        if _budget:
            print(f"  WARNING: escape via {via_size:.3f}mm busts the half-pitch budget "
                  f"(need {_budget['need_mm']:.4f} > half-pitch "
                  f"{_budget['half_pitch_mm']:.4f}mm) -> an escape track beside a via "
                  f"column grazes its vias by ~{_budget['overrun_mm'] * 1000:.0f}um at "
                  f"clearance {clearance:.3f}. {_budget['advice']} See issue #158.")
            if _budget['overrun_mm'] > LAST_ESCAPE_BUDGET.get('overrun_mm', 0.0):
                LAST_ESCAPE_BUDGET.update(_budget)

    # Under-pad grid escape (issue #122) - a separate engine for dense arrays.
    # Dog-bone (#128) is the same engine with gap-site vias instead of
    # via-in-pad: ball -> 45-stub -> via in the diagonal inter-ball gap. The
    # joint escape is the same engine laying a whole-array plan (joint=True,
    # see underpad.py), and takes the same rescues.
    if escape_method in ('underpad', 'dogbone', 'jointescape'):
        from bga_fanout.underpad import generate_underpad_escape
        net_filter_fn = None
        if net_filter:
            net_filter_fn = functools.cache(lambda name: matches_net_filter(name, net_filter, _bnames))
        # Differential pairs (issue #182): escape each pair coupled so route_diff
        # can pick the two halves up (without this they go single-ended).
        up_diff_pairs = (find_differential_pairs(footprint, diff_pair_patterns, pcb_data)
                         if diff_pair_patterns else {})
        if _direct_route_nets:
            up_diff_pairs = {k: v for k, v in up_diff_pairs.items()
                             if not ((v.p_pad and v.p_pad.net_name in _direct_route_nets)
                                     or (v.n_pad and v.n_pad.net_name in _direct_route_nets))}
        if up_diff_pairs:
            print(f"  Found {len(up_diff_pairs)} differential pair(s) to escape coupled")
        _up_kw = dict(
            track_width=track_width, clearance=clearance,
            via_size=via_size, via_drill=via_drill, exit_margin=exit_margin,
            net_filter_fn=net_filter_fn,
            diff_pairs=up_diff_pairs, diff_pair_gap=diff_pair_gap,
            grid_step=grid_step,
            only_pad_keys=_pad_filter,
            dogbone=(escape_method == 'dogbone' or _joint_dogbone),
            escape_dir_hints=escape_dir_hints,
            no_via_in_pad=(same_net_pad_clearance is not None
                           and same_net_pad_clearance > 0),  # #581
            hole_to_hole_clearance=hole_to_hole_clearance,  # #1070
            # Rides _up_kw so the shrink rescue's re-run reports too.
            progress_callback=progress_callback,
            cancel_check=cancel_check,
            joint=(escape_method == 'jointescape'),
            # #1529: obstacles of a wider net class held at it
            net_clearances=net_clearances,
            **_bus_engine_args(bus, pcb_data),
        )
        tracks, vias_to_add, failed_nets = generate_underpad_escape(
            footprint, pcb_data, grid, layers, **_up_kw)
        # #505 fab-floor rescue. NOT during the _single_pass coverage probe:
        # that run's only job is to answer "did the legacy pass drop anything",
        # and rescuing there both wastes a full escape build and changes the
        # gate's answer. The escape-priority passes below it get the rescue.
        import os as _dbgos
        if _dbgos.environ.get('KICAD_FANOUT_RESCUE_DEBUG'):
            print(f"  [rescue-debug] dogbone branch end: failed={failed_nets} "
                  f"single_pass={_single_pass}")
        # An EXACT-ONLY plan (an 'exact_only' hint, the plan-follow's ladder stopped at its own move): a ball its move
        # cannot be laid for stays bare, for its caller to keep the copper it had -- none of the rescues below lays it
        # some other way, nor evicts a ball laid as asked to make room (an awx bus's realize: rescued balls laid as long
        # surface runs across the face from the one asked, banned as refusals the next pass)
        _rescue = not _single_pass and not any((h or {}).get('exact_only') for h in (escape_dir_hints or {}).values())
        if failed_nets and _rescue:
            tracks, vias_to_add, failed_nets = _underpad_shrink_rescue(
                footprint, pcb_data, grid, layers, _up_kw,
                tracks, vias_to_add, failed_nets,
                clearance_floor=_clearance_floor)
        # #652 directive 2: whatever the floor could not fit alongside the
        # committed escapes, try again with the nearest neighbour evicted.
        if failed_nets and _rescue and env_knobs.FANOUT_RIP_RESCUE:
            tracks, vias_to_add, failed_nets = _underpad_rip_rescue(
                footprint, pcb_data, grid, layers, _up_kw,
                tracks, vias_to_add, failed_nets,
                clearance_floor=_clearance_floor)
        # #652 directive 1: the last rung is the SURFACE. A ball the via
        # floor cannot serve at this pitch (a 0.25mm via on a 0.5mm pitch
        # busts the half-pitch budget by 3um, closing every via site AND
        # via-in-pad) may still thread the pad gaps on its own layer with a
        # vialess track -- outer-row territory, the way humans escape it.
        # Exact interval geometry, not the router grid: the legal corridor
        # band can be a few um wide and off-grid.
        if failed_nets and _rescue and env_knobs.FANOUT_SURFACE_RESCUE:
            tracks, failed_nets = _surface_gap_escape(
                footprint, pcb_data, tracks, vias_to_add, failed_nets,
                track_width, clearance, exit_margin)
        # The joint escape takes none of #129's passes, and its third is one it needs too: a bare ball of a net whose
        # other balls carry copper, strapped to that copper inside the array (zynq_ad9364 U1: DDR3_VREF H6, its other
        # ball escaped, left bare with no escape room of its own)
        if failed_nets and escape_method == 'jointescape' and _rescue:
            _still = set(failed_nets)
            _bv, _bt = _board_copper(pcb_data, {p.net_id for p in footprint.pads if p.net_name in _still})
            _bare = [p for p in footprint.pads if p.net_id and p.net_name in _still
                     and not ball_has_copper(p, vias_to_add + _bv, tracks + _bt, track_width)]
            if _bare:
                _n_strap, _left = _strap_unescaped_extras(
                    footprint, pcb_data, _bare, tracks, vias_to_add, track_width, clearance, via_size,
                    via_drill, grid_step)
                if _n_strap:
                    failed_nets = [p.net_name for p in _bare
                                   if not ball_has_copper(p, vias_to_add + _bv, tracks + _bt, track_width)]
                print(f"  Joint escape: {len(_bare)} bare ball(s); strapped {_n_strap} to their net's copper "
                      f"inside the array" + (f" ({', '.join(_left)} left)" if _left else ""))
        return tracks, vias_to_add, [], failed_nets

    channels = calculate_channels(grid)
    h_count = len([c for c in channels if c.orientation == 'horizontal'])
    v_count = len([c for c in channels if c.orientation == 'vertical'])
    print(f"  Channels: {h_count} horizontal, {v_count} vertical")
    print(f"  Available layers: {layers}")

    # What a channel runs between (#2287): the other balls' vias, off the
    # balls' own layer. Where every layer this run has is the balls' own -- a
    # single layer, or drilled balls -- it is the balls themselves.
    _ball_x, _ball_y, _ball_drill = dominant_ball(
        footprint, lambda p: p.size_x, lambda p: p.size_y, lambda p: p.drill or 0.0)
    _only_ball_layers = len(layers) == 1 or _ball_drill > 0
    _beside_h, _beside_v = (_ball_y, _ball_x) if _only_ball_layers else (via_size, via_size)

    # Check for existing fanouts if requested
    fanned_out_nets: Set[int] = set()
    # The balls skipped below: a ball is skipped when it is fanned ITSELF,
    # not when its net is -- a ground net with copper on one ball still has
    # every other ball to escape.
    fanned_out_balls: Set[Tuple[float, float]] = set()
    pre_occupied_exits: Dict[Tuple[str, str, float], str] = {}
    if check_for_previous:
        fanned_out_nets, pre_occupied_exits, fanned_out_balls = find_existing_fanouts(
            pcb_data, footprint, grid, channels, return_balls=True
        )
        if fanned_out_nets:
            print(f"  Found {len(fanned_out_nets)} nets with existing fanouts "
                  f"({len(fanned_out_balls)} fanned ball(s) will be skipped)")
        if pre_occupied_exits:
            print(f"  Found {len(pre_occupied_exits)} occupied exit positions")

    # Find differential pairs if patterns specified
    diff_pairs: Dict[str, DiffPairPads] = {}
    pair_escape_assignments: Dict[str, Tuple[Optional[Channel], str]] = {}
    _pair_toward: Dict[str, str] = {}  # #469 pair target-side preference
    if diff_pair_patterns:
        diff_pairs = find_differential_pairs(footprint, diff_pair_patterns, pcb_data)
        if _direct_route_nets:
            diff_pairs = {k: v for k, v in diff_pairs.items()
                          if not ((v.p_pad and v.p_pad.net_name in _direct_route_nets)
                                  or (v.n_pad and v.n_pad.net_name in _direct_route_nets))}
        original_pair_count = len(diff_pairs)

        # Filter out pairs that already have fanouts
        if check_for_previous and fanned_out_nets:
            pairs_to_remove = []
            for pair_id, pair in diff_pairs.items():
                p_fanned = pair.p_pad and pair.p_pad.net_id in fanned_out_nets
                n_fanned = pair.n_pad and pair.n_pad.net_id in fanned_out_nets
                if p_fanned or n_fanned:
                    pairs_to_remove.append(pair_id)
            for pair_id in pairs_to_remove:
                del diff_pairs[pair_id]
            if pairs_to_remove:
                print(f"  Found {original_pair_count} differential pairs ({len(pairs_to_remove)} already fanned out)")
            else:
                print(f"  Found {len(diff_pairs)} differential pairs")
        else:
            print(f"  Found {len(diff_pairs)} differential pairs")

        # Pre-assign escape directions for all pairs to avoid overlaps
        force_str = " (forced)" if force_escape_direction else ""
        print(f"  Assigning escape directions (primary: {primary_escape}{force_str})...")
        # Target-side preference for PAIRS (#469): one shared direction per
        # pair (coupling untouched), biasing which direction the assigner
        # tries first. Same env gate as the single-ended preference.
        _pair_toward = {}
        if env_knobs.FANOUT_TOWARD_TARGETS:
            from bga_fanout.escape import preferred_pair_dirs
            _pair_toward = preferred_pair_dirs(pcb_data, footprint, diff_pairs)
            if _pair_toward:
                print(f"  Target-side pair escape preference active for "
                      f"{len(_pair_toward)} pair(s)")
        pair_escape_assignments, pair_layer_assignments = assign_pair_escapes(
            diff_pairs, grid, channels, layers,
            primary_orientation=primary_escape,
            track_width=track_width,
            clearance=clearance,
            diff_pair_gap=diff_pair_gap,
            via_size=max(_beside_h, _beside_v),
            rebalance=rebalance_escape,
            pre_occupied=pre_occupied_exits,
            force_escape_direction=force_escape_direction,
            pair_preferred=_pair_toward
        )

    # Build lookup from net_name to pair info
    net_to_pair: Dict[str, Tuple[str, bool]] = {}  # net_name -> (pair_id, is_p)
    for pair_id, pair in diff_pairs.items():
        if pair.p_pad:
            net_to_pair[pair.p_pad.net_name] = (pair_id, True)
        if pair.n_pad:
            net_to_pair[pair.n_pad.net_name] = (pair_id, False)

    # Calculate half-spacing for differential pairs
    # Each trace is offset from channel center by this amount
    half_pair_spacing = (track_width + diff_pair_gap) / 2
    _pair_spacing = track_width + min(diff_pair_gap, clearance)

    # Check if channels are wide enough for both tracks of a diff pair
    # If not, route P and N in adjacent channels instead of same channel with offsets
    # The track at offset from channel center must maintain clearance from what
    # stands beside the channel: the vias (not the pads), except where the
    # balls are on every layer of the run

    # Calculate maximum allowed track offset from channel center
    # Channel is midway between via rows, so distance to nearest via center = pitch/2
    # For track to clear via: track_center_offset + track_width/2 + clearance <= pitch/2 - via_radius
    max_offset_h = grid.pitch_y / 2 - _beside_h / 2 - track_width / 2 - clearance
    max_offset_v = grid.pitch_x / 2 - _beside_v / 2 - track_width / 2 - clearance

    # Determine per-direction whether adjacent channels are needed
    # For horizontal escape (left/right): tracks in horizontal channels, constrained by pitch_y
    # For vertical escape (up/down): tracks in vertical channels, constrained by pitch_x
    use_adjacent_channels_h = half_pair_spacing > max_offset_h
    use_adjacent_channels_v = half_pair_spacing > max_offset_v

    if use_adjacent_channels_h and use_adjacent_channels_v:
        print(f"  Using adjacent-channel routing for diff pairs in both directions")
    elif use_adjacent_channels_h:
        print(f"  Using adjacent-channel routing for horizontal escape (half_pair_spacing {half_pair_spacing:.3f}mm > max_offset_h {max_offset_h:.3f}mm)")
    elif use_adjacent_channels_v:
        print(f"  Using adjacent-channel routing for vertical escape (half_pair_spacing {half_pair_spacing:.3f}mm > max_offset_v {max_offset_v:.3f}mm)")

    # Build a shared obstacle map (reuses obstacle_map.py) so fanout stubs avoid
    # foreign component pads, existing copper, and vias. All fanned-out net_ids
    # are passed as nets_to_route so their OWN pads/copper are NOT obstacles
    # (a stub legitimately starts on its own ball), while every foreign pad,
    # track and via IS an obstacle. extra_clearance=track_width/2 keeps the
    # stub's edge (not just its centerline) off pads. Through-hole pads block
    # all layers; SMD pads block their layer.
    # Single-pad / NC balls have nothing to connect to; fanning them just burns
    # escape channels real signals need on a dense BGA (issue #122). Skip them.
    nc_net_ids = single_pad_net_ids(footprint, pcb_data)
    if nc_net_ids:
        print(f"  Skipping {len(nc_net_ids)} single-pad/NC net(s) (nothing to connect to)")

    fanned_net_ids: Set[int] = set()
    for pad in footprint.pads:
        if not pad.net_name or pad.net_id == 0:
            continue
        if pad.net_name.lower().startswith('unconnected-'):
            continue
        if pad.net_id in nc_net_ids or pad.net_name in _pairs_laid:
            continue
        if net_filter and not matches_net_filter(pad.net_name, net_filter, _bnames):
            continue
        # Escape-priority pass restriction (issue #129): only the pass's own
        # balls are routed; _ignore_prefanned makes pass 2's filter
        # membership authoritative over the "already fanned" skip.
        if _pad_filter is not None and (pad.global_x, pad.global_y) not in _pad_filter:
            continue
        if check_for_previous and (pad.global_x, pad.global_y) in fanned_out_balls \
                and not _ignore_prefanned:
            continue
        fanned_net_ids.add(pad.net_id)

    obstacle_cfg = GridRouteConfig(
        layers=list(layers),
        track_width=track_width,
        clearance=clearance,
        via_size=via_size,
        via_drill=via_drill,
    )
    from kicad_dru import install_layer_clearances
    install_layer_clearances(obstacle_cfg, None, None, pcb_data)  # #498
    obstacle_layer_map = build_layer_map(obstacle_cfg.layers)
    # #1529: the net classes. The pad map holds a pad of a wider class at it,
    # and the obstacle map stamps a foreign track or via at max(clearance,
    # its class) -- the fanned nets left out of the map's floor, where they
    # would over-block every escape. The escaping ball's own class is the
    # class check's (class_clearance.class_reescape).
    _nc = {int(n): float(c) for n, c in (net_clearances or {}).items()}
    obstacle_cfg.set_net_clearances(_nc, ())
    _nc_foreign = {n: c for n, c in _nc.items() if n not in fanned_net_ids}
    # #1565: the class/type-scoped and track-scoped .kicad_dru rules -- the
    # obstacle map's stamps here, the escaping ball's side in the class check
    from kicad_dru import install_pair_rule_channels
    _rules = install_pair_rule_channels(obstacle_cfg, pcb_data, fanned_net_ids)
    if _room is not None:
        # inside the room: its view of the classes and the rules (the class
        # map is already empty, `net_clearances` was cleared above)
        _room.apply(obstacle_cfg, clearance)
    _priced = bool(_nc) or _rules.live

    def _pair_cl(net_a, net_b, layer=None, types=None):
        """KiCad's pair clearance between two nets' copper on `layer` (#1529):
        max(clearance, class A, class B), a .kicad_dru rule replacing it, and
        a scoped rule for the items' types (#1565)."""
        if not _priced:
            return clearance
        return _rules(net_a, net_b, layer, base=clearance, types=types)

    # #1518: an inner ball's escape on the top layer -- the balls' own layer
    # -- runs down a channel BETWEEN two rows of balls, so the track and its
    # clearance to the ball on either side must fit the copper gap between
    # them. Where they cannot (0.5 mm pitch, 0.35 mm balls: a 0.15 mm gap
    # against 0.1 + 2 x 0.09) every such escape is a clearance violation
    # against its own package, so inner balls escape on the other layers
    # (through their via), exactly as --no-inner-top-layer asks. Edge balls
    # exit outward and cross no gap, so they keep the top layer. A pair with
    # one ball on the outer ring has its other ball's leg between two balls of
    # that ring, and leaves the top layer with the inner ones (#2287).
    _gap = ball_row_gap(footprint, grid)
    # (the balls' own clearance or mask opening where it is the wider)
    _top_cl = max(obstacle_cfg.layer_clearance(layers[0], clearance),
                  *dominant_ball(footprint, lambda p: pad_asks(p, layers[0])))
    _need = track_width + 2.0 * _top_cl
    _gap_holds = _gap >= _need - 1e-6
    if not no_inner_top_layer and len(layers) > 1:
        if not _gap_holds:
            no_inner_top_layer = True
            print(f"  Inner balls stay off {layers[0]}: the gap between its "
                  f"balls ({_gap:.3f}mm) cannot hold a {track_width:.3f}mm "
                  f"track at clearance {_top_cl:.3f} (needs {_need:.3f}mm)")
        elif _nc and (obstacle_cfg.layer_clearances or {}).get(layers[0]) is None:
            # #1529: the same test at the pair clearance a ball's own class
            # sets -- that ball's escape stays off the top layer when its class
            # cannot fit the gap, the others keep it. (A .kicad_dru rule on the
            # top layer replaces the classes there, so it is not read then.)
            _off = frozenset(n for n in fanned_net_ids
                             if track_width + 2.0 * max(_top_cl, _nc.get(n, 0.0))
                             > _gap + 1e-6)
            if _off:
                no_inner_top_layer = _off
                _cls = max(_nc[n] for n in _off)
                print(f"  Inner balls of {len(_off)} net(s) in a wider net class stay "
                      f"off {layers[0]}: the gap between its balls ({_gap:.3f}mm) "
                      f"cannot hold a {track_width:.3f}mm track at their class "
                      f"(up to {_cls:.3f}mm, needs {track_width + 2 * _cls:.3f}mm)")
    print(f"  Building pad-aware obstacle map ({len(fanned_net_ids)} fanned nets excluded)...")
    _prog("building obstacle map...")
    # Pad copper is measured exactly, not stamped (reroute.PadFreeMap): the
    # stamps carry the track half-width twice (once in the stamp, once as
    # this extra clearance) and cut back escapes that clear a pad.
    from bga_fanout.reroute import PadFreeMap
    obstacles = PadFreeMap(build_base_obstacle_map(
        pcb_data, obstacle_cfg,
        nets_to_route=list(fanned_net_ids),
        extra_clearance=track_width / 2,
        net_clearances=_nc_foreign,                    # #1529
        stamp_pads=False,
    ), pcb_data, set(fanned_net_ids), obstacle_cfg)

    # Foreign-component pads on copper layers. These supplement the shared map:
    # a foreign pad that shares a net with a BGA ball is dropped from the map
    # (its net is a fanned net) yet a DIFFERENT net's stub must still not cross
    # it (e.g. C83.1 on Net-(C82-Pad1) vs the MIPI_D1_N stub). The per-route
    # checks skip pads on the route's own net, so same-net taps stay legal.
    bga_ref = footprint.reference
    copper_layer_set = set(obstacle_cfg.layers)
    foreign_pads = [
        p for fp in pcb_data.footprints.values() if fp.reference != bga_ref
        for p in fp.pads
        if p.drill > 0 or any(l in copper_layer_set for l in (p.layers or []))
    ]
    # The BGA's OWN balls are pads too. The channel geometry keeps a stub off
    # every ball, but the reroute helpers build theirs freely: a jogged or
    # alternate-channel stub runs at 45 degrees from its ball to a channel up
    # to 1.5 pitches away, straight across the diagonal neighbour (daisho U1:
    # a V1P2 stub through the centre of NC ball N8, shipped and graded as a
    # pad-segment short). Every RAW-SHORT check therefore reads them -- the
    # collision resolver's candidates, the pad-aware trigger and its repairs.
    # The per-route checks skip pads on the route's own net, so a stub still
    # starts on its own ball. The clearance-margin escape trim keeps the
    # foreign list; the own balls are held at their clearance by `_balls`.
    short_pads = foreign_pads + [
        p for p in footprint.pads
        if p.drill > 0 or any(l in copper_layer_set for l in (p.layers or []))
    ]
    _balls = OwnBalls(footprint, obstacle_cfg, track_width)

    # The copper already on the board, as obstacles for every collision check
    # (#1551). It used to enter them only with check_for_previous -- an
    # unrelated "skip balls already fanned" option -- and its vias never did,
    # so on a board that already carried copper by the array (a second fanout,
    # a few balls left bare by an earlier step, a fanout after a bus step) the
    # escapes were validated against each other only: a channel track was laid
    # through another net's escape and the step printed "No collisions". Only
    # the copper an escape can reach is read, so the checks stay as cheap as
    # the board around the array.
    _reach = exit_margin + 2.0 * max(grid.pitch_x, grid.pitch_y) \
        + via_size + track_width + 2.0 * clearance
    _board_bounds = (grid.min_x - _reach, grid.min_y - _reach,
                     grid.max_x + _reach, grid.max_y + _reach)
    _board_tracks = board_copper_tracks(pcb_data, layers, track_width,
                                        _board_bounds, clearance)

    # Build routes - process differential pairs together
    def _run_pass(force_secondary_pairs):
        """Run one full route-build + collision-resolution pass.

        Builds routes, assigns layers, generates tracks, and resolves
        collisions. Returns (tracks, vias_to_add, vias_to_remove,
        failed_nets, routes). Reruns are isolated: fresh routes/processed_pairs
        and a private copy of pair_escape_assignments (the caller's copy is
        never mutated).

        force_secondary_pairs: set of pair_ids to force to their orthogonal
        (secondary) escape direction.
        """
        # Private copy so retries don't accumulate / mutate caller state.
        pass_escape_assignments = dict(pair_escape_assignments)

        # Force requested pairs onto their orthogonal (secondary) orientation.
        for fp in force_secondary_pairs:
            if fp not in diff_pairs:
                continue
            cur = pass_escape_assignments.get(fp)
            if not cur:
                continue
            _, cur_dir = cur
            # Skip edge / half-edge pairs (fixed escapes, no orthogonal retry).
            if cur_dir is None or cur_dir.startswith('half_edge_'):
                continue
            cur_orientation = 'horizontal' if cur_dir in ('left', 'right') else 'vertical'
            secondary_orientation = 'vertical' if cur_orientation == 'horizontal' else 'horizontal'
            fpair = diff_pairs[fp]
            # The forced-orientation retry picks the SIDE within the
            # orthogonal orientation; the target-side preference (#469 v3)
            # chooses it when the preference lies in that orientation.
            new_ch, new_dir = find_diff_pair_escape(
                fpair.p_pad.global_x, fpair.p_pad.global_y,
                fpair.n_pad.global_x, fpair.n_pad.global_y,
                grid, channels, secondary_orientation,
                preferred_dir=_pair_toward.get(fp)
            )
            # Only overwrite if we actually got a usable orthogonal direction.
            new_orientation = None
            if new_dir in ('left', 'right'):
                new_orientation = 'horizontal'
            elif new_dir in ('up', 'down'):
                new_orientation = 'vertical'
            if new_orientation == secondary_orientation:
                pass_escape_assignments[fp] = (new_ch, new_dir)

        routes: List[FanoutRoute] = []
        processed_pairs: Set[str] = set()

        # Target-side escape preference (#469, KICAD_FANOUT_TOWARD_TARGETS=1):
        # each pad's escape direction biases toward its net's nearest
        # off-footprint pad; the smart layer assignment then spreads the
        # extra same-direction competition across layers.
        # the caller's planned directions (escape_dir_hints, keyed by
        # pad position) take precedence; the target-side preference
        # fills in the rest when it is on
        # a hint may be a bare face or a FULL planned move (a dict, see
        # underpad._move_of); the channel engine reads the face of either
        _toward_targets = {_k: (_v['face'] if isinstance(_v, dict) else _v)
                           for _k, _v in (escape_dir_hints or {}).items()}
        _n_planned = len(_toward_targets)
        if env_knobs.FANOUT_TOWARD_TARGETS:
            from bga_fanout.escape import preferred_escape_dirs
            for _k, _v in preferred_escape_dirs(pcb_data, footprint).items():
                _toward_targets.setdefault(_k, _v)
        if _toward_targets:
            print(f"  Escape direction preference active for "
                  f"{len(_toward_targets)} pad(s)"
                  + (f" ({_n_planned} from the caller's plan)"
                     if _n_planned else ""))

        for pad in footprint.pads:
            if not pad.net_name or pad.net_id == 0:
                continue

            # Skip unconnected nets (KiCad pins not connected in schematic)
            if pad.net_name.lower().startswith('unconnected-'):
                continue

            # Skip single-pad/NC balls - nothing to route to (issue #122)
            if pad.net_id in nc_net_ids or pad.net_name in _pairs_laid:
                continue

            if net_filter and not matches_net_filter(pad.net_name, net_filter, _bnames):
                continue

            # Escape-priority pass restriction (issue #129): only this pass's
            # balls are routed.
            if _pad_filter is not None and (pad.global_x, pad.global_y) not in _pad_filter:
                continue

            # Skip if this pad already has a fanout (check_for_previous mode).
            # _ignore_prefanned: pass 2's filter membership is authoritative.
            if check_for_previous and (pad.global_x, pad.global_y) in fanned_out_balls \
                    and not _ignore_prefanned:
                continue

            # Check if this pad is part of a differential pair
            pair_id = None
            is_p = True
            if pad.net_name in net_to_pair:
                pair_id, is_p = net_to_pair[pad.net_name]

            # Skip if we already processed this pair
            if pair_id and pair_id in processed_pairs:
                continue

            if pair_id:
                # Process differential pair together
                processed_pairs.add(pair_id)
                pair = diff_pairs[pair_id]
                routes.extend(build_diff_pair_routes(
                    pair_id, pair, pass_escape_assignments, grid, channels,
                    layers, exit_margin, half_pair_spacing,
                    use_adjacent_channels_h, use_adjacent_channels_v,
                    pair_layer_assignments,
                ))
            else:
                # Single-ended signal (not part of a pair)
                force_orient = primary_escape if force_escape_direction else None
                route = create_single_ended_route(
                    pad, grid, channels, layers, exit_margin, force_orient,
                    preferred_dir=_toward_targets.get(
                        (round(pad.global_x, 3), round(pad.global_y, 3)))
                )
                routes.append(route)

        print_route_statistics(routes)

        if not routes:
            # 5-tuple like the normal return below -- the caller unpacks
            # (tracks, vias_to_add, vias_to_remove, failed_nets, routes); the
            # old 4-tuple crashed any pass whose net filter matched no
            # escapable ball (caught by the #498 e2e's single-net BGA probe).
            return [], [], [], [], []

        # Connect adjacent same-net pads directly (before layer assignment)
        neighbor_connections = connect_adjacent_same_net_pads(routes, grid, track_width, clearance)
        if neighbor_connections > 0:
            print(f"  Connected {neighbor_connections} adjacent same-net pads directly")

        # The board's copper near the array, for every collision check (#1551)
        existing_tracks = _board_tracks

        # Reassign on-channel pads to adjacent channels when too many share the same channel
        reassigned_count = reassign_on_channel_pads(routes, channels, grid, len(layers), exit_margin, footprint)
        if reassigned_count > 0:
            print(f"  Reassigned {reassigned_count} on-channel pads to adjacent channels")

        # Where the gap does not hold a track and every layer of the run is the
        # balls' own, an inner escape has no other to go to. It is not laid at
        # all, nor is its pair, nor a link that ends on its ball: laid, it would
        # only take the room of the escapes that can stay (#2287).
        shut_nets: List[str] = []
        if _only_ball_layers and not _gap_holds:
            _no_way = {id(r) for r in routes if not any(
                _balls.clear(route_segments(r), L, r.net_id, classes=False) for L in layers)}
            _pairs = {r.pair_id for r in routes if id(r) in _no_way and r.pair_id}
            _no_way |= {id(r) for r in routes if r.pair_id in _pairs}
            _bare = {(r.net_id, r.pad_pos) for r in routes if id(r) in _no_way}
            shut = [r for r in routes if id(r) in _no_way
                    or (r.neighbor_connection and (r.net_id, r.exit_pos) in _bare)]
            if shut:
                shut_nets = sorted({r.pad.net_name for r in shut if r.pad.net_name})
                _shut = {id(r) for r in shut}
                routes = [r for r in routes if id(r) not in _shut]
                print(f"  {len(shut)} ball(s) have no way out between the others at "
                      f"clearance on {'/'.join(layers)}: not laid")
                if not routes:
                    return [], [], [], shut_nets, []

        # Smart layer assignment (keeps diff pairs together, avoids existing tracks)
        _prog(f"assigning layers to {len(routes)} route(s)...")
        assign_layers_smart(routes, layers, track_width, clearance, diff_pair_gap, existing_tracks, no_inner_top_layer)

        # Calculate jog length = distance from BGA edge to first pad row/col
        # This is half the pitch (since edge is pitch/2 from first pad)
        jog_length = min(grid.pitch_x, grid.pitch_y) / 2
        print(f"  Jog length: {jog_length:.2f} mm")

        # Calculate jog_end for each route based on layer (snapped to the routing
        # grid when grid_step is set, issue #149); the obstacle map drops a
        # decorative end-jog that would extend into a foreign pad/track/via.
        calculate_jog_ends_for_routes(routes, layers, jog_length, track_width, diff_pair_gap,
                                      grid_step, obstacles, obstacle_cfg, obstacle_layer_map)

        # Generate tracks
        tracks, edge_count, inner_count = generate_tracks_from_routes(routes, track_width, layers[0])

        # Validate no collisions
        min_spacing = track_width + clearance
        collision_count, collision_pairs = detect_collisions(tracks, existing_tracks, min_spacing)
        failed_nets: List = []  # populated by resolve_collisions if there are collisions

        if collision_count > 0:
            print(f"  INFO: {collision_count} potential collisions detected (will attempt to resolve)")
            for t1, t2 in collision_pairs:
                existing_marker = " (existing)" if t2.get('is_existing') else ""
                print(f"    {t1['layer']} net{t1['net_id']}: {t1['start']}->{t1['end']}")
                print(f"    {t2['layer']} net{t2['net_id']}: {t2['start']}->{t2['end']}{existing_marker}")

            # Try to resolve collisions by reassigning layers or using alternate channels
            print(f"  Attempting to resolve collisions...")
            _prog(f"resolving {collision_count} collision(s)...")
            # Build net_id -> net_name mapping for error reporting
            net_id_to_name = {r.net_id: r.pad.net_name for r in routes if r.pad.net_name}
            reassigned, failed_nets = resolve_collisions(routes, tracks, layers, track_width, clearance, diff_pair_gap,
                                            existing_tracks, grid, channels, exit_margin, net_id_to_name, no_inner_top_layer,
                                            obstacles, obstacle_cfg, obstacle_layer_map, short_pads)

            if failed_nets:
                print(f"\n  ERROR: Failed to route {len(failed_nets)} net(s):")
                for net_name in failed_nets:
                    print(f"    - {net_name}")
                print(f"  These nets have been removed from the output.\n")

            # Recount UNCONDITIONALLY: resolve_collisions also strips failed
            # nets' tracks, so the count changes even when reassigned == 0 --
            # and the reassigned-only recount left collisions_remaining
            # UNBOUND on that path, crashing the whole fanout at the
            # rebalance check below (hit by the #519 verification run:
            # collisions found, zero routes reassignable).
            new_collision_count, _ = detect_collisions(tracks, existing_tracks, min_spacing, max_pairs=0)
            print(f"  After resolution: {new_collision_count} collisions remaining")
            collisions_remaining = new_collision_count
        else:
            collisions_remaining = 0
        # What was checked is tracks against tracks; a pad or a via is graded
        # on the written board (JSON_SUMMARY drc_grazes).
        _self_hits = pair_self_collisions(tracks, _pair_spacing)
        if _self_hits:
            print(f"  Validated: the two legs of {len({t[0]['pair_id'] for t in _self_hits})} "
                  f"diff pair(s) run closer than their spacing")
        elif collision_count == 0:
            print(f"  Validated: no track-to-track collisions")

        # Post-resolution layer rebalancing for even distribution. With
        # --layer-costs this only balances across the cheapest tier so costly
        # (soon-to-be-plane) layers keep only the greedy pass's overflow (#288).
        if collisions_remaining == 0 and len(balance_layers) > 1 \
                and not _ignore_prefanned:  # pass-2 extras keep their validated layers (#129)
            rebalanced_count = rebalance_layers(routes, tracks, existing_tracks, balance_layers, min_spacing,
                                                no_inner_top_layer)
            if rebalanced_count > 0:
                print(f"  Rebalanced {rebalanced_count} routes for even layer distribution")

        # NOTE: pad-aware repair runs ONCE on the selected best result (after the
        # orthogonal re-escape retry loop below), not per-pass: repairing inside
        # a pass would perturb that pass's Z-Z short count and steer the retry
        # loop into worse layer choices.

        # Stats by layer
        layer_counts = defaultdict(int)
        for route in routes:
            layer_counts[route.layer] += 1
        for layer, count in sorted(layer_counts.items()):
            print(f"    {layer}: {count} routes")

        # Via management: add vias where needed, remove unnecessary ones
        _prog("placing vias...")
        vias_to_add, vias_to_remove, via_blocked_routes = manage_vias(
            routes, pcb_data, layers[0], via_size, via_drill, clearance,
            track_width=track_width,
            hole_to_hole_clearance=hole_to_hole_clearance
        )

        # Routes whose required via-in-pad would hit an immovable foreign pad
        # (#253) are dropped: without the via their inner-layer copper is
        # disconnected decoration. Remove their tracks and report the nets as
        # failed so the main router picks them up from the bare ball.
        # #508 finding 6: THOSE routes, tracks and all. The blocked via is one
        # ball's; the net's other balls keep their own vias and escapes (this
        # used to drop every route of the net, a whole rail for one ball).
        if via_blocked_routes:
            from bga_fanout.reroute import _remove_route_tracks
            for r in via_blocked_routes:
                _remove_route_tracks(tracks, r)
            _blk = {id(r) for r in via_blocked_routes}
            routes = [r for r in routes if id(r) not in _blk]
            for r in via_blocked_routes:
                name = r.pad.net_name or f"net{r.net_id}"
                if name not in failed_nets:
                    failed_nets.append(name)

        return (tracks, vias_to_add, vias_to_remove,
                shut_nets + [n for n in failed_nets if n not in shut_nets], routes)

    # Outer orthogonal re-escape retry loop.
    # Run the pass; if diff-pair-vs-diff-pair (Z-Z) shorts remain, re-run with
    # the offending pairs forced to their orthogonal escape direction. Keep the
    # result with the fewest Z-Z shorts (ties -> earliest pass).
    # A Z-Z "short" means copper actually overlaps: two tracks whose centerlines
    # come within a track width (each contributes half a width). Using
    # track_width here (rather than track_width + clearance) detects genuine
    # shorts instead of mere clearance violations, which keeps the retry from
    # chasing legally-spaced neighbors.
    zz_min_spacing = track_width
    forced_pairs: Set[str] = set()
    best_result = None
    best_zz = None
    prev_zz = None
    for attempt in range(3):  # 1 initial pass + up to 2 retries
        result = _run_pass(set(forced_pairs))
        pass_tracks = result[0]
        zz_count, zz_involved = count_diff_pair_shorts(pass_tracks, zz_min_spacing)

        if attempt > 0:
            orientation_desc = 'vertical' if primary_escape == 'horizontal' else 'horizontal'
            print(f"  Orthogonal re-escape: forced {len(forced_pairs)} pair(s) to "
                  f"{orientation_desc}, Z-Z shorts {prev_zz} -> {zz_count}")

        if best_result is None or zz_count < best_zz:
            best_result = result
            best_zz = zz_count

        prev_zz = zz_count
        if zz_count == 0:
            break

        # Accumulate offenders and retry with them forced to secondary.
        new_offenders = zz_involved - forced_pairs
        if not new_offenders:
            break  # nothing new to flip; further retries won't help
        forced_pairs |= zz_involved

    tracks, vias_to_add, vias_to_remove, failed_nets, best_routes = best_result

    # Pad-aware repair pass (runs ONCE on the chosen best result). Reroutes any
    # fanout stub whose copper crosses a foreign component pad - the obstacle map
    # / foreign-pad list catch crossings the channel-based fanout would otherwise
    # short across (e.g. MIPI_D1 stubs over C83.1). Reuses the same jog/reroute
    # machinery as collision resolution.
    failed_nets = list(failed_nets)
    n_bad = sum(1 for r in best_routes
                if not route_clear_of_foreign_pads(r, short_pads, obstacle_layer_map)
                or not _balls.clear(route_segments(r), r.layer, r.net_id))
    if n_bad > 0:
        print(f"  Pad-aware check: {n_bad} route(s) cross a foreign pad or pass a ball of "
              f"{footprint.reference} too near; repairing...")
        existing_tracks = _board_tracks
        net_id_to_name_all = {r.net_id: r.pad.net_name for r in best_routes if r.pad.net_name}
        pad_repaired, pad_failed = repair_pad_crossings(
            best_routes, tracks, layers, track_width, clearance, diff_pair_gap,
            existing_tracks, grid, channels, exit_margin, net_id_to_name_all,
            no_inner_top_layer, obstacles, obstacle_cfg, obstacle_layer_map, short_pads,
            _balls)
        if pad_repaired:
            print(f"  Pad-aware: repaired {pad_repaired} route(s)")
        if pad_failed:
            for nm in pad_failed:
                if nm not in failed_nets:
                    failed_nets.append(nm)
            print(f"  Pad-aware: removed {len(pad_failed)} unroutable net(s): {pad_failed}")

        # #508 finding 7: vias_to_add/vias_to_remove were derived from the
        # PRE-repair route layers, and repair_pad_crossings mutates
        # route.layer -- a route moved to the top layer shipped its (now
        # pointless) via-in-pad next to top-layer-only copper
        # (spartan6_6layer step1: 7 F.Cu balls, via + seglayers=['F.Cu']
        # from a via-less input), and a route moved OFF the top layer never
        # got the via its inner copper needs. Re-derive both lists from the
        # FINAL routes; newly via-blocked routes are dropped exactly like
        # the in-pass path. This also un-stales the via-vs-foreign-track
        # guard below, which previously scanned pre-repair vias against
        # post-repair tracks.
        vias_to_add, vias_to_remove, _reblocked = manage_vias(
            best_routes, pcb_data, layers[0], via_size, via_drill, clearance,
            track_width=track_width,
            hole_to_hole_clearance=hole_to_hole_clearance)
        if _reblocked:
            from bga_fanout.reroute import _remove_route_tracks
            for r in _reblocked:            # those routes only (#508 finding 6)
                _remove_route_tracks(tracks, r)
            _rb = {id(r) for r in _reblocked}
            best_routes[:] = [r for r in best_routes if id(r) not in _rb]
            for r in _reblocked:
                name = r.pad.net_name or f"net{r.net_id}"
                if name not in failed_nets:
                    failed_nets.append(name)
            print(f"  Pad-aware: {len(_reblocked)} repaired route(s) newly "
                  f"via-blocked; dropped (#253 semantics)")

    # Clearance-aware escape clearing (issue #123 PAD-SEGMENT). The repair above
    # fires only on true crossings; a route's outer escape can still graze a
    # breakout-region passive within clearance. Trim the decorative jog and/or
    # shorten the escape (without pulling its free end inside the BGA zone) to
    # clear the pad; if even the minimum escape grazes, drop the ball and warn.
    from bga_fanout.reroute import _remove_route_tracks

    def _via_users(x, y, net_id):
        """The routes whose copper reaches a ball through the via at (x, y)
        (manage_vias): the ball's own route off the top layer, and every
        neighbour link off the top layer that ends on that ball."""
        def _at(pos):
            return abs(pos[0] - x) < 1e-6 and abs(pos[1] - y) < 1e-6
        out = []
        for r in best_routes:
            if r.net_id != net_id:
                continue
            _ls = link_via_site(r, layers[0])
            if (r.layer != layers[0] and _at(r.pad_pos)) or (
                    _ls is not None and _at(_ls[1])):
                out.append(r)
        return out

    def _drop_escape(r):
        """Take ONE ball's escape off the board: its route's tracks, the
        route, and its vias-in-pad (manage_vias puts one at the route's pad,
        and a neighbour link one more in the ball it ends on) that no
        surviving route still reaches its ball through (#508 finding 6).
        These drops used to go by NET, so one ball took every escape of a
        multi-ball rail with it while the rail's routes stayed in best_routes
        as escaped."""
        _remove_route_tracks(tracks, r)
        if r in best_routes:
            best_routes.remove(r)
        _ls = link_via_site(r, layers[0])
        for (x, y) in [r.pad_pos] + ([_ls[1]] if _ls is not None else []):
            if not _via_users(x, y, r.net_id):
                vias_to_add[:] = [v for v in vias_to_add
                                  if not (v['net_id'] == r.net_id
                                          and abs(v['x'] - x) < 1e-6
                                          and abs(v['y'] - y) < 1e-6)]

    esc_net_name = {r.net_id: r.pad.net_name for r in best_routes if r.pad.net_name}
    _esc_routes: List = []
    n_escfix, esc_dropped = clear_escapes_of_foreign_pads(
        best_routes, tracks, grid, track_width, clearance,
        foreign_pads, obstacle_layer_map, esc_net_name,
        dropped_routes=_esc_routes,
        pair_clearance=_pair_cl if _priced else None)   # #1529
    if n_escfix:
        print(f"  Pad-clearance: cleared {n_escfix} escape(s) grazing a foreign "
              f"pad by jog-trim/shorten (issue #123)")
    if esc_dropped:
        for r in _esc_routes:
            _drop_escape(r)
        for nm in esc_dropped:
            if nm not in failed_nets:
                failed_nets.append(nm)
        print(f"  WARNING: dropped {len(esc_dropped)} ball(s) that cannot escape "
              f"the BGA zone without grazing a foreign pad (issue #123): {esc_dropped}")

    # Via-barrel vs foreign-track clearance (issue #123). A fanout via is a
    # through-hole spanning every copper layer, so the track-vs-track layer
    # assignment can't keep it clear of another net's escape track on an inner
    # layer. When the via/track are too large for the BGA pitch the inter-via
    # channel is narrower than track + 2*clearance and the via copper overlaps a
    # neighbour's track (e.g. ottercast_audio 0.5mm via / 0.2mm track on 0.65mm
    # pitch -> 77 VIA-SEGMENT shorts). Rather than silently emit the short, drop
    # those balls and report them unescaped; a smaller --via-size/--track-width/
    # --clearance retry escapes them cleanly (0.3/0.1 -> 0 VIA-SEGMENT). A small
    # tolerance keeps sub-grid rounding (#70) from triggering spurious drops.
    from geometry_utils import point_to_segment_distance
    via_net_name = {r.net_id: r.pad.net_name for r in best_routes if r.pad.net_name}
    via_clear_tol = 0.02
    via_drop = []
    for via in vias_to_add:
        vr = via['size'] / 2
        for t in tracks:
            if t['net_id'] == via['net_id']:
                continue
            d = point_to_segment_distance(via['x'], via['y'],
                                          t['start'][0], t['start'][1],
                                          t['end'][0], t['end'][1])
            if d < vr + _pair_cl(via['net_id'], t['net_id'], t['layer'],
                                 (('via',), ('track',))) \
                    + t['width'] / 2 - via_clear_tol:
                via_drop.append(via)
                break
    if via_drop:
        # Drop THAT ball's escape -- its via and its route's tracks -- and the
        # route with it (#508 finding 6). This used to drop by NET: one ball's
        # via took every escape of a multi-ball rail with it, while the rail's
        # routes stayed in best_routes as escaped. Every route that reaches
        # its ball through the via goes with it: a via-less route off the top
        # layer is copper connected to nothing.
        _dropped = {id(v) for v in via_drop}
        for via in via_drop:
            for r in _via_users(via['x'], via['y'], via['net_id']):
                _drop_escape(r)
            nm = via_net_name.get(via['net_id'])
            if nm and nm not in failed_nets:
                failed_nets.append(nm)
        vias_to_add[:] = [v for v in vias_to_add if id(v) not in _dropped]
        print(f"  Via-clearance: dropped {len(via_drop)} ball(s) whose via "
              f"would short a foreign track (issue #123); retry with smaller "
              f"--via-size / --track-width / --clearance")

    # A pair whose two legs still touch (#1684) is a short no layer move can
    # resolve, so both escapes go and the route step takes the pair from its
    # bare balls. Legs merely closer than their spacing ship, as any graze does,
    # and drc_grazes counts them.
    _self_pairs = {t[0]['pair_id'] for t in pair_self_collisions(tracks, track_width)}
    if _self_pairs:
        for r in [r for r in best_routes if r.pair_id in _self_pairs]:
            _drop_escape(r)
            if r.pad.net_name and r.pad.net_name not in failed_nets:
                failed_nets.append(r.pad.net_name)
        print(f"  WARNING: dropped the escapes of {len(_self_pairs)} diff pair(s) "
              f"whose P and N touch (#1684): {sorted(_self_pairs)}")

    # The last word (#2287): a pair that still runs into another escape or the
    # board's copper, and copper that comes nearer to one of the part's own
    # balls than its clearance, is no escape, whatever laid it. It comes off,
    # a pair whole, and counts as failed -- before `auto` asks the under-pad
    # engine: counted as escaped, it kept that engine from being asked.
    def _take_off(rs, why):
        pids = {r.pair_id for r in rs if r.pair_id}
        rs = [r for r in best_routes if r in rs or r.pair_id in pids]
        for r in rs:
            _drop_escape(r)
            if r.pad.net_name and r.pad.net_name not in failed_nets:
                failed_nets.append(r.pad.net_name)
        if rs:
            print(f"  WARNING: dropped {len(rs)} escape(s) that {why} (#2287): "
                  f"{sorted({r.pad.net_name for r in rs if r.pad.net_name})}")

    _crossed = set(pairs_in_the_way(best_routes, tracks, _board_tracks, track_width + clearance, grid))
    _take_off([r for r in best_routes if r.pair_id in _crossed],
              "run into another escape or the board's copper on every layer")
    _short = {t.get('route_uid') for t in tracks
              if not _balls.clear([t], t['layer'], t['net_id'], classes=False)}
    _near = [r for r in best_routes if route_uid(r) in _short]
    for v in vias_to_add:
        if not _balls.via_clear(v['x'], v['y'], v['size'], v['net_id'], classes=False):
            _near += [r for r in _via_users(v['x'], v['y'], v['net_id']) if r not in _near]
    _take_off(_near, f"come nearer to a ball of {footprint.reference} than the clearance")

    # Under-pad auto-fallback (issue #288). On dense/locked-neighbour arrays the
    # channel engine deterministically drops balls the grid escapes handle
    # (ecp5_mini HyperRAM 11/14 -> 14/14, icepi_zero ECP5 120/124 ->
    # 124/124). When the channel pass dropped any ball, re-run with underpad
    # and keep whichever escapes strictly more; ties keep the channel result
    # (surface routing, no via-in-pad). Explicit --escape-method dogbone is
    # the populated-array doctrine when the chain's params are chosen for it.
    if failed_nets and escape_method == 'auto':
        def _auto_retry(method):
            return _generate_bga_fanout_core(
                footprint, pcb_data, net_filter=net_filter,
                diff_pair_patterns=diff_pair_patterns, layers=underpad_layers,
                layer_costs=underpad_layer_costs,  # filtered to match (#519)
                track_width=track_width, clearance=clearance,
                diff_pair_gap=diff_pair_gap, exit_margin=exit_margin,
                primary_escape=primary_escape,
                force_escape_direction=force_escape_direction,
                rebalance_escape=rebalance_escape,
                via_size=via_size, via_drill=via_drill,
                check_for_previous=check_for_previous,
                no_inner_top_layer=no_inner_top_layer, escape_method=method,
                grid_step=grid_step, escape_dir_hints=escape_dir_hints,
                _pad_filter=_pad_filter,
                _ignore_prefanned=_ignore_prefanned, _single_pass=_single_pass,
                same_net_pad_clearance=same_net_pad_clearance,
                hole_to_hole_clearance=hole_to_hole_clearance,
                progress_callback=progress_callback,
                cancel_check=cancel_check,
                net_clearances=net_clearances,
                _clearance_floor=_clearance_floor,
                _class_checked=_class_checked, _pairs_laid=_pairs_laid)

        label = 'Under-pad'
        print(f"\n  Channel escape dropped {len(failed_nets)} ball(s) "
              f"({', '.join(failed_nets)}) - retrying with the "
              f"{label.lower()} escape (issue #288)...")
        _prog(f"channel escape dropped {len(failed_nets)} ball(s) - "
              f"retrying {label.lower()}...")
        res = _auto_retry('underpad')
        # #621: same rule as the escape-priority comparison above -- a
        # retry the budget cut short reports a short failed list because
        # untried balls are not failures, so it must not be allowed to
        # displace a completed result on that basis. cancel_check is
        # level-triggered (once true it stays true), so checking after
        # the pass attributes the truncation to it.
        if cancel_check and cancel_check():
            # No fall-through print here: the "did not improve (0 dropped)"
            # line reads as the retry pass having succeeded perfectly,
            # which is the opposite of what a truncated pass measured.
            #
            # The guard prefers the incumbent's copper over a truncated
            # pass's silence. Measured on ulx3s U1 (cancel ~4s in) by
            # neutering it: with the guard 26 balls escape (96 segments,
            # 10 vias); without it the truncated pass wins and 0 do (29
            # segments, 144 plane barrels). It is WRONG when the completed
            # engine would itself have discarded the incumbent --
            # orangecrab_ext_pll U4, where the under-pad pass legitimately
            # concludes "0/0 signals escaped, 54 already-fanned skipped"
            # and its EMPTY result wins, so the finished run ships no
            # signal escape at all (drc total 937, matching this guard
            # turned OFF) while a cancelled run keeps 22 channel escapes
            # (1108). A cancelled pass and a legitimately-empty one return
            # the same ([], []) from here, so the divergence is DISCLOSED,
            # not guessed.
            print(f"  {label} escape: cancelled mid-pass -- keeping "
                  f"the channel result and its {len(failed_nets)} "
                  f"dropped ball(s); a truncated pass has measured "
                  f"nothing. Those balls are UNRESCUED, not clearance "
                  f"failures -- and this copper is kept on the "
                  f"strength of a comparison that never ran, so a "
                  f"completed run may legitimately ship less of it.")
        else:
            if len(res[3]) < len(failed_nets):
                print(f"  {label} escape wins: {len(failed_nets)} -> "
                      f"{len(res[3])} dropped ball(s); using it")
                return res
            print(f"  {label} escape did not improve ({len(res[3])} "
                  f"dropped) - keeping the channel result")

    # Write-list invariant (#508 findings 6/7): every surviving FanoutRoute
    # must have at least one track in the write list -- a route still counted
    # as escaped but with no copper ships a via-in-pad ball with NO track (a
    # dead drill that consumes hole-to-hole budget downstream; cparti_fpga
    # +1V8/+1V0). This divergence lives entirely inside the write lists
    # (tracks vs routes vs vias_to_add), so no pcb_data-vs-file ledger can
    # see it -- it is asserted here instead.
    from bga_fanout.types import route_uid as _ruid
    _names_by_net = {r.net_id: (r.pad.net_name or f"net{r.net_id}")
                     for r in best_routes}
    _tracked_uids = {t.get('route_uid') for t in tracks}
    _failed_set = set(failed_nets)
    _orphans = [r for r in best_routes
                if _ruid(r) not in _tracked_uids
                and _names_by_net.get(r.net_id) not in _failed_set]
    if _orphans:
        print(f"  WARNING (#508 invariant): {len(_orphans)} escaped route(s) "
              f"have no track in the write list -- their balls would ship a "
              f"dead via-in-pad: "
              f"{sorted({_names_by_net[r.net_id] for r in _orphans})}")

    return tracks, vias_to_add, vias_to_remove, failed_nets


# Per-call report of the plane-ball drop pass (#424 D2), for JSON_SUMMARY /
# the GUI results panel. Refreshed by every top-level generate_bga_fanout call.
LAST_PLANE_DROP_REPORT: Dict = {}

# #621: balls whose escape was never ATTEMPTED because this run's own
# `cancel_check` stopped it -- in practice the GUI's Cancel button or the plan
# executor's Stop, the only cancel sources there are (the CLI passes None).
# Refreshed by every top-level generate_bga_fanout call and EMPTY unless a
# cancel actually fired, so it is published the same way LAST_PLANE_DROP_REPORT
# is.
#
# Deliberately a separate ledger from failed_nets/unescaped_nets: an unfinished
# search has measured nothing about a ball, and folding untried balls into the
# failure list reports a cancel as a routing defect -- which would send the
# planner (or the user) into a pointless tighter-clearance retry.
LAST_CANCEL_SKIPPED: List[str] = []

# #1641: the --nets patterns the last generate_bga_fanout call selected no
# ball with (net_filter_misses' dicts); EMPTY with no filter or when every
# pattern selected one. JSON_SUMMARY `unmatched` and the fanout tab read it.
LAST_FILTER_MISSES: List[Dict] = []

# #1685: the worst half-pitch overrun the last generate_bga_fanout warned of
# (escape_budget's dict, {} when none). JSON_SUMMARY `escape_budget` reads it.
LAST_ESCAPE_BUDGET: Dict = {}

# #1775: the vias the last generate_bga_fanout call laid below the board's own
# Board Setup via minimums with the project writeback off
# (`design_rules.board_setup_via_grade` rows); EMPTY when every via meets them.
# JSON_SUMMARY `board_setup_vias` and the fanout tab read it.
LAST_BOARD_SETUP_VIAS: List[Dict] = []

# #1853: the .kicad_dru hole_clearance rules the last generate_bga_fanout
# call's copper breaks, per rule (`check_drc.hole_rule_step_grade`): an
# escape kept below its rule as the last rung. EMPTY when it breaks none.
# JSON_SUMMARY `design_rules.hole_rules` and the fanout tab read it.
LAST_HOLE_RULES: List[Dict] = []


def fanout_candidate_nets(footprint: Footprint, pcb_data: PCBData,
                          net_filter: Optional[List[str]] = None,
                          plane_min_pads: int = 6) -> List[str]:
    """Net names this BGA fanout would ATTEMPT to escape on `footprint`.

    The requested ledger, reconstructed from the board rather than from a
    finished run -- which is what a CANCELLED run needs, since it has no
    finished run to read. Mirrors the two engines' own intake rules: a ball is
    a candidate when it has a net, is not `unconnected-*`, is not a single-pad /
    NC net (`single_pad_net_ids`), and passes `net_filter`. On an UNFILTERED run
    the under-pad plane rule also applies: a net with >= plane_min_pads balls on
    this part is a plane -- it taps its plane and was never requested (#218).
    With a filter, the EXCLUSIONS are the plane declaration (`--nets '!GND'`),
    so every filter-passing net is a candidate and no pad-count heuristic
    applies -- the same asymmetry `underpad.is_plane` encodes.

    Verified against the finished ledger it has to agree with: on
    interf_u_unrouted_placed U9 this returns 75 names, and an uncancelled run of
    the same command reports `requested: 75`.
    """
    nc_net_ids = single_pad_net_ids(footprint, pcb_data)
    fp_net_counts = Counter(p.net_name for p in footprint.pads if p.net_id)
    _bnames = board_net_names(pcb_data)     # (a literal names the net it is: net_queries.named_net)
    names: Set[str] = set()
    for pad in footprint.pads:
        if not pad.net_name or pad.net_id == 0:
            continue
        if pad.net_name.lower().startswith('unconnected-'):
            continue
        if pad.net_id in nc_net_ids:
            continue
        if net_filter and not matches_net_filter(pad.net_name, net_filter, _bnames):
            continue
        if not net_filter and fp_net_counts[pad.net_name] >= plane_min_pads:
            continue                                   # plane / dense rail ball
        names.add(pad.net_name)
    return sorted(names)


def _supply_names(pcb_data) -> Set[str]:
    """The names of the board's grounds and supplies, by the one answer every
    step asks (list_nets.net_roles); read once a board. Not by the types of
    the part's own pins: a symbol with power pins on a memory's address balls
    makes supplies of seven signals, and one with none on +1V2 hides it."""
    got = getattr(pcb_data, '_supply_names_memo', None)
    if got is None:
        from list_nets import net_roles
        got = pcb_data._supply_names_memo = {
            n for n, (role, _why) in net_roles(pcb_data).items()
            if role in ('ground', 'supply')}
    return got


def plane_drop_net_ids(footprint: Footprint, pcb_data: PCBData,
                       net_filter: Optional[List[str]] = None,
                       plane_min_pads: int = 6,
                       plane_net_layers: Optional[Dict[str, List[str]]] = None
                       ) -> Set[int]:
    """The nets whose balls on `footprint` the drop pass gives a via (#424 D2).

    With no filter, a net with >= `plane_min_pads` balls on the part: the
    escape engines skip exactly those. With a filter, a net the filter leaves
    out (it is not escaped) when it is a plane by any of: >= `plane_min_pads`
    balls on the part; a copper zone of its own; a plane declared for it in
    `plane_net_layers` (--plane-net-layers); a ground or a supply of the board
    (`_supply_names`), however few its balls. The last two catch a small
    rail -- a few balls, its pour not drawn yet -- that the count and the
    zone miss, and which was then neither escaped nor dropped. A left-out net
    that is none of these (a signal another step escapes) gets no via, and is
    named by the audit after the pass (`unserved_plane_balls`).
    """
    fp_pads = [p for p in footprint.pads if p.net_id]
    counts = Counter(p.net_name for p in fp_pads)
    from kicad_parser import pour_zones
    # A net that POURS (a teardrop, #1164, is routing output, not a pour).
    zone_ids = {z.net_id for z in pour_zones(pcb_data.zones) if z.net_id}
    declared = set(plane_net_layers or ())
    supplies = _supply_names(pcb_data) if net_filter is not None else ()
    drop_ids: Set[int] = set()
    _bnames = board_net_names(pcb_data)     # (a literal names the net it is: net_queries.named_net)
    for p in fp_pads:
        if net_filter is not None:
            if matches_net_filter(p.net_name, net_filter, _bnames):
                continue                      # fanned as a signal, not a plane
            if (counts[p.net_name] >= plane_min_pads or p.net_id in zone_ids
                    or p.net_name in declared or p.net_name in supplies):
                drop_ids.add(p.net_id)
        elif counts[p.net_name] >= plane_min_pads:
            drop_ids.add(p.net_id)
    return drop_ids


def generate_plane_drops(footprint: Footprint,
                         pcb_data: PCBData,
                         layers: Optional[List[str]] = None,
                         track_width: float = 0.1,
                         clearance: float = 0.1,
                         via_size: float = 0.5,
                         via_drill: float = 0.3,
                         net_filter: Optional[List[str]] = None,
                         grid_step: float = 0.0,
                         plane_min_pads: int = 6,
                         verbose: bool = True,
                         plane_net_layers: Optional[Dict[str, List[str]]] = None,
                         no_via_in_pad: bool = False,
                         hole_to_hole_clearance: Optional[float] = None,
                         net_clearances: Optional[Dict[int, float]] = None,
                         net_ok=None
                         ) -> Tuple[List[Dict], List[Dict], Dict]:
    """Drop a via for every plane-net ball of `footprint` (#424 D2).

    Plane nets are auto-detected by `plane_drop_net_ids`: a net the caller
    EXCLUDED via `net_filter` with >= `plane_min_pads` balls on this footprint
    (with no filter, the pad-count heuristic alone), or an excluded net that
    already owns a copper zone, is declared in `plane_net_layers`, or is a
    ground or a supply -- so a small rail drops before its pour exists. Each
    such SMD
    ball gets a dog-bone stub + via in a free inter-ball gap (#128 allocator),
    falling back to an exact-checked, pad-clamped via-in-pad tap; the ball is
    not routed anywhere -- the plane poured later picks the via up at fill.
    This kills the tap-behind-the-ball-wall class (#360) by claiming the tap
    while the under-package space is still open.

    Returns (tracks, vias_to_add, report). Existing same-net connections are
    respected (idempotent re-runs); failures are reported, never fatal -- the
    plane step's tap search remains the fallback.

    #1529: `net_clearances` holds every obstacle of a wider net class at it,
    and `net_ok(net_id)` (None: all) admits only the drop nets of one class,
    so the caller can lay each class at its own clearance.
    """
    _bnames = board_net_names(pcb_data)     # (a literal names the net it is: net_queries.named_net)
    drop_ids = plane_drop_net_ids(footprint, pcb_data, net_filter,
                                  plane_min_pads, plane_net_layers)
    if net_ok is not None:
        drop_ids = {n for n in drop_ids if net_ok(n)}
    if not drop_ids:
        return [], [], {}
    try:
        grid = analyze_bga_grid(footprint)
    except Exception as e:
        if verbose:
            print(f"  Plane drops skipped: grid analysis failed ({e})")
        return [], [], {}
    if grid is None:
        # Run-6: analyze_bga_grid returns None (not raises) for perimeter
        # packages -- a QFN's corner gap fails the dominant-pitch vote --
        # and the None then crashed generate_underpad_escape at
        # underpad grid.pitch_x. Same advisory as the escape path.
        print(f"  Plane drops skipped: {footprint.reference} has no BGA "
              f"grid (perimeter package?). For a QFN/QFP use "
              f"qfn_fanout.py --component {footprint.reference}")
        return [], [], {}
    from bga_fanout.underpad import generate_underpad_escape
    net_filter_fn = None
    if net_filter:
        net_filter_fn = functools.cache(lambda name: matches_net_filter(name, net_filter, _bnames))
    rep: Dict = {}
    d_tracks, d_vias, _failed = generate_underpad_escape(
        footprint, pcb_data, grid, layers or ['F.Cu', 'B.Cu'],
        track_width, clearance, via_size, via_drill, exit_margin=0.5,
        plane_min_pads=plane_min_pads, net_filter_fn=net_filter_fn,
        grid_step=grid_step, only_pad_keys=frozenset(),
        plane_drop_nets=drop_ids, plane_drop_report=rep, verbose=verbose,
        plane_net_layers=plane_net_layers, no_via_in_pad=no_via_in_pad,
        hole_to_hole_clearance=hole_to_hole_clearance,
        net_clearances=net_clearances)
    return d_tracks, d_vias, rep


def _plane_drop_pass(footprint, pcb_data, new_tracks, new_vias, net_filter,
                     layers, track_width, clearance, via_size, via_drill,
                     grid_step, plane_net_layers=None, no_via_in_pad=False,
                     hole_to_hole_clearance=None, net_clearances=None,
                     net_ok=None):
    """Plane-ball drops against the board PLUS this call's fresh copper.

    The signal escape's tracks/vias are only result dicts at this point, so
    they are materialized into pcb_data for the duration of the drop pass
    (the #129 escape-priority pattern) -- the drop-only underpad invocation
    then sees them as ordinary obstacles regardless of which engine (channel,
    underpad, dog-bone) produced them. Rotated parts (#137) run the pass in
    their axis-aligned frame like everything else.
    """
    from kicad_parser import Segment as _Seg, Via as _Via
    n_seg0, n_via0 = len(pcb_data.segments), len(pcb_data.vias)
    try:
        for t in new_tracks:
            pcb_data.segments.append(_Seg(
                start_x=t['start'][0], start_y=t['start'][1],
                end_x=t['end'][0], end_y=t['end'][1],
                width=t['width'], layer=t['layer'], net_id=t['net_id']))
        for v in new_vias:
            pcb_data.vias.append(_Via(
                x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                layers=v.get('layers') or ['F.Cu', 'B.Cu'],
                net_id=v['net_id']))
        from bga_fanout.flip_frame import (is_back_side, to_front_frame,
                                           flip_results, other_layer)
        if is_back_side(footprint):
            # RECURSE, do not call generate_plane_drops directly: the
            # rotation frame (#137) is applied by the block BELOW this one,
            # and returning from here skipped it for back-side parts. The
            # signal path at _generate_bga_fanout_core recurses for exactly
            # this reason. A bottom-mounted BGA at a non-orthogonal angle
            # otherwise had its plane-drop vias computed on a grid not
            # aligned to its ball array -- the original #137 bug, back for
            # back-side parts only. (The copper this pass already
            # materialised into pcb_data travels into the turned frame with
            # it, so the drops still see the signal escape.)
            rp, back = to_front_frame(pcb_data, footprint.reference)
            # the layer NAMES travel with the frame, exactly as the signal
            # path above: inside the turned board a caller's 'B.Cu' is the
            # real F.Cu. Unmapped, a DECLARED PLANE was modelled on the
            # wrong face, and a ball could skip its drop via on the
            # strength of fill that is on the other side of the board --
            # a #678 pour-served promise the post-route audit would then
            # fail on the real board.
            _rpf = rp.footprints[footprint.reference]
            _lay_f = layers
            if layers:
                _lay_f = [other_layer(_L) for _L in layers]
                _own = str(_rpf.layer or '')
                if _own in _lay_f and _lay_f.index(_own) != 0:
                    _i = _lay_f.index(_own)
                    _lay_f = [_lay_f[_i]] + [_lay_f[_j]
                                             for _j in range(len(_lay_f)) if _j != _i]
            _pnl_f = ({_n: [other_layer(_L) for _L in _ls]
                       for _n, _ls in plane_net_layers.items()}
                      if plane_net_layers else plane_net_layers)
            d_tracks, d_vias, rep = _plane_drop_pass(
                _rpf, rp, [], [], net_filter,
                _lay_f, track_width, clearance, via_size, via_drill,
                grid_step, plane_net_layers=_pnl_f,
                no_via_in_pad=no_via_in_pad,
                hole_to_hole_clearance=hole_to_hole_clearance,
                net_clearances=net_clearances, net_ok=net_ok)
            flip_results(d_tracks, d_vias, [], back)
            return d_tracks, d_vias, rep
        from bga_fanout.rotate_frame import (needs_frame,
                                             to_axis_aligned_frame,
                                             back_transform_results)
        if needs_frame(footprint.rotation):
            rp, back = to_axis_aligned_frame(pcb_data, footprint.reference)
            d_tracks, d_vias, rep = generate_plane_drops(
                rp.footprints[footprint.reference], rp, layers,
                track_width=track_width, clearance=clearance,
                via_size=via_size, via_drill=via_drill,
                net_filter=net_filter, grid_step=grid_step,
                plane_net_layers=plane_net_layers, no_via_in_pad=no_via_in_pad,
                hole_to_hole_clearance=hole_to_hole_clearance,
                net_clearances=net_clearances, net_ok=net_ok)
            back_transform_results(d_tracks, d_vias, [], back)
            return d_tracks, d_vias, rep
        return generate_plane_drops(
            footprint, pcb_data, layers,
            track_width=track_width, clearance=clearance,
            via_size=via_size, via_drill=via_drill,
            net_filter=net_filter, grid_step=grid_step,
            plane_net_layers=plane_net_layers, no_via_in_pad=no_via_in_pad,
            hole_to_hole_clearance=hole_to_hole_clearance,
            net_clearances=net_clearances, net_ok=net_ok)
    finally:
        del pcb_data.segments[n_seg0:]
        del pcb_data.vias[n_via0:]


def dropped_ball_neighbourhood(footprint, pcb_data, failed_nets, tracks, vias,
                               layers, clearance, via_size, limit=12):
    """Per dropped ball, the copper around it: one console line each (#1217).

    The log named a dropped ball ("still dropped after trying 4 eviction(s)")
    and never said what was in its way, so a retry at a smaller --clearance
    was the only lever offered -- and on rp2350 two of them changed nothing,
    while a different placement escaped all 30 balls. This names, per escape
    layer, the nearest foreign copper within one ball pitch (board copper
    and this run's escapes, tracks and vias), and whether a via of the run's
    size has room at the ball. It is a pointer to what crowds the ball, not
    a proof of what stopped the search, which can fail farther out.
    """
    import math as _m
    from geometry_utils import point_to_segment_distance
    names = set(failed_nets)
    pads = [p for p in footprint.pads if p.net_name in names
            and not (p.drill and p.drill > 0)]
    if not pads:
        return []
    xs = [(p.global_x, p.global_y) for p in footprint.pads]
    pitch = min((_m.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(xs)
                 for b in xs[i + 1:] if _m.hypot(a[0] - b[0], a[1] - b[1]) > 1e-6),
                default=1.0)
    nid_name = {nid: n.name for nid, n in pcb_data.nets.items()}
    segs, seen = [], set()
    for s in pcb_data.segments:
        k = (round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4),
             round(s.end_y, 4), s.layer, s.net_id)
        if k not in seen and not getattr(s, 'graphic', False):
            seen.add(k)
            segs.append((s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, s.net_id))
    for t in tracks or ():
        k = (round(t['start'][0], 4), round(t['start'][1], 4), round(t['end'][0], 4),
             round(t['end'][1], 4), t['layer'], t.get('net_id'))
        if k not in seen:
            seen.add(k)
            segs.append((t['start'][0], t['start'][1], t['end'][0], t['end'][1],
                         t['width'], t['layer'], t.get('net_id')))
    vs, vseen = [], set()
    for x, y, size, net in ([(v.x, v.y, v.size, v.net_id) for v in pcb_data.vias]
                            + [(v['x'], v['y'], v['size'], v.get('net_id'))
                               for v in (vias or ())]):
        k = (round(x, 4), round(y, 4), net)
        if k not in vseen:
            vseen.add(k)
            vs.append((x, y, size, net))
    out = []
    for p in sorted(pads, key=lambda q: (q.net_name, q.pad_number))[:limit]:
        px, py = p.global_x, p.global_y
        # A through via meets every layer: foreign vias AND tracks bound it.
        site = []
        for vx, vy, vsz, vn in vs:
            if vn == p.net_id:
                continue
            gap = _m.hypot(vx - px, vy - py) - vsz / 2 - via_size / 2
            if gap < clearance - 1e-6:
                site.append((gap, f"{nid_name.get(vn, vn)} via"))
        for x0, y0, x1, y1, w, sl, sn in segs:
            if sn == p.net_id:
                continue
            gap = (point_to_segment_distance(px, py, x0, y0, x1, y1) - w / 2
                   - via_size / 2)
            if gap < clearance - 1e-6:
                site.append((gap, f"{nid_name.get(sn, sn)} track on {sl}"))
        per_layer = []
        for L in layers:
            near = []
            for x0, y0, x1, y1, w, sl, sn in segs:
                if sl != L or sn == p.net_id:
                    continue
                d = point_to_segment_distance(px, py, x0, y0, x1, y1)
                if d - w / 2 <= pitch:
                    near.append((d - w / 2, f"{nid_name.get(sn, sn)} track"))
            for vx, vy, vsz, vn in vs:
                if vn == p.net_id:
                    continue
                d = _m.hypot(vx - px, vy - py) - vsz / 2
                if d <= pitch:
                    near.append((d, f"{nid_name.get(vn, vn)} via"))
            near.sort()
            if near:
                per_layer.append(f"{L}: " + ', '.join(
                    (f"{nm} over the ball" if g <= 0 else f"{nm} {g:.2f}mm")
                    for g, nm in near[:2]))
            else:
                per_layer.append(f"{L}: clear within {pitch:.2f}mm")
        site_txt = ("no room for a {:g}mm via at the ball ({})".format(
            via_size, ', '.join((f"{nm} overlapping" if g <= 0
                                 else f"{nm} {g:.2f}mm from it")
                                for g, nm in sorted(site)[:2]))
            if site else f"room for a {via_size:g}mm via at the ball")
        out.append(f"    {footprint.reference}.{p.pad_number} {p.net_name}: "
                   f"{site_txt}; nearest foreign copper (edge to ball centre): "
                   + '; '.join(per_layer))
    if len(pads) > limit:
        out.append(f"    (+{len(pads) - limit} more dropped ball(s))")
    return out


def _resolve_classes(pcb_data, net_clearances, ceiling):
    """#1529: qfn_fanout's resolver (route.py's map, capped at the ceiling),
    its line printed. Returns {net_id: class clearance}."""
    from qfn_fanout import resolve_class_clearances
    nc, lines = resolve_class_clearances(pcb_data, net_clearances, ceiling)
    for line in lines:
        print(f"  {line}")
    return nc


@a_run
def generate_bga_fanout(footprint: Footprint, pcb_data: PCBData, *args,
                        via_span: Optional[List[str]] = None,
                        via_span_type: Optional[str] = None, **kwargs):
    """`_generate_bga_fanout_all`, on a via span when one is given (#1842):
    ``via_span`` (top and bottom layer) makes the fan-out escape on that run
    of neighbouring copper layers, with vias that join exactly it. The part's
    own layer must be one end of the span. Every engine measures its via
    sites off the board, so for the call the board carries only the copper
    the span has (`via_span.only_span_copper`): a pad or track on another
    layer blocks no site, drilled pads still do.

    Its report on the board's rules comes at the end, of the copper it laid
    (`fanout_rules`), whichever engine laid it; a fan-out that another step
    calls makes none."""
    from net_keepouts import no_vias_held
    speaks = rules_said.speaks()
    if speaks:                              # (a step of its own; a route run holds the drawn openings as regions)
        from mask_artwork import reach_as_drawn
        reach_as_drawn(pcb_data)
    with no_vias_held(pcb_data, via_span, via_span_type):
        with rules_said.spoken_for():       # (the engines' own reads leave the report to the end)
            result = _bga_fanout_ruled(footprint, pcb_data, args, kwargs, via_span, via_span_type)
        if speaks:
            import inspect
            import fanout_rules
            from list_nets import hole_floor_used
            _b = inspect.signature(_generate_bga_fanout_all).bind(footprint, pcb_data, *args, **kwargs)
            _b.apply_defaults()
            fanout_rules.say(pcb_data, [footprint], result[0], result[1],
                             layers=_b.arguments['layers'] or ['F.Cu', 'B.Cu'],
                             clearance=LAST_LAID_AT.get('clearance', _b.arguments['clearance']),
                             track_width=LAST_LAID_AT.get('track_width', _b.arguments['track_width']),
                             hole_rows=LAST_HOLE_RULES, hole_to_hole=hole_floor_used(LAST_HOLE_TO_HOLE))
    return result


def _bga_fanout_ruled(footprint, pcb_data, args, kwargs, via_span, via_span_type):
    """`generate_bga_fanout` without its report: the array spaced for the widest
    minimum a custom rule sets one of its nets, where a track of that width
    passes between two of its balls (`design_rules.fanout_at_rule_width`)."""
    import glob
    import inspect
    from design_rules import fanout_at_rule_width
    from lines_first import with_them
    bound = inspect.signature(_generate_bga_fanout_all).bind(footprint, pcb_data, *args, **kwargs)
    bound.apply_defaults()
    every = {k: v for k, v in bound.arguments.items() if k not in ('footprint', 'pcb_data')}

    def passes(width):
        grid = analyze_bga_grid(footprint)
        return grid is None or width + 2 * every['clearance'] <= 1e-6 + max(
            ball_row_gap(footprint, grid), min(grid.pitch_x, grid.pitch_y) - every['via_size'])

    def lay(width):
        laid_at(pcb_data, width)
        its = (args, kwargs) if width == every['track_width'] else ((), dict(every, track_width=width))

        def fan(board, nets):
            # (a crystal's lines lie before the balls are led out, and theirs get no way of their own: lines_first)
            if nets:
                left_out = ['!' + glob.escape(pcb_data.nets[n].name) for n in sorted(nets)]
                its_ = (), dict(every, track_width=width, net_filter=list(every['net_filter'] or ['*']) + left_out)
            return _bga_fanout_held(footprint, board, *(its_ if nets else its), via_span, via_span_type)
        return with_them(footprint, pcb_data, dict(every, track_width=width, via_span=via_span), fan)
    return fanout_at_rule_width(pcb_data, footprint, every['net_filter'], every['track_width'],
                                lay, passes, tool='bga_fanout')


def _bga_fanout_held(footprint, pcb_data, args, kwargs, via_span, via_span_type):
    """`_bga_fanout_ruled` at the call's width: the nets a custom rule holds
    above it left out, the call on its via span."""
    import inspect
    from design_rules import hold_fanout_nets
    _b = inspect.signature(_generate_bga_fanout_all).bind(footprint, pcb_data, *args, **kwargs)
    _b.apply_defaults()
    _nf, _held = hold_fanout_nets(pcb_data, footprint, _b.arguments.get('net_filter'),
                                  _b.arguments.get('track_width'), tool='bga_fanout')
    if _held:
        # the nets a custom rule holds above this call's width are the route step's
        _b.arguments['net_filter'] = _nf
        args, kwargs = (), {k: v for k, v in _b.arguments.items()
                            if k not in ('footprint', 'pcb_data')}
    if not via_span:
        return _generate_bga_fanout_all(footprint, pcb_data, *args, **kwargs)
    from types import SimpleNamespace
    from via_span import apply_span, step_span, only_span_copper
    bound = inspect.signature(_generate_bga_fanout_all).bind(
        footprint, pcb_data, *args, **kwargs)
    asked = bound.arguments.get('layers') or ['F.Cu', 'B.Cu']
    span, kind, layers, costs = step_span(
        pcb_data, list(asked), bound.arguments.get('layer_costs'), via_span, via_span_type)
    if not span:
        return _generate_bga_fanout_all(footprint, pcb_data, *args, **kwargs)
    if footprint.layer not in (span[0], span[-1]):
        from via_span import SpanError
        raise SpanError(f"--via-span {span[0]} {span[-1]}: {footprint.reference} is on "
                         f"{footprint.layer}, which is not an end of the span")
    # the part's layer first: the engines read layers[0] as the ball layer
    layers = [footprint.layer] + [l for l in layers if l != footprint.layer]
    bound.arguments['layers'] = layers
    if 'layer_costs' in bound.arguments:
        bound.arguments['layer_costs'] = None if costs is None else costs
    with only_span_copper(pcb_data, span, kind):
        result = _generate_bga_fanout_all(*bound.args, **bound.kwargs)
    n = apply_span(result[1], SimpleNamespace(via_span=list(span), via_span_type=kind))
    print(f"  Via span: {n} fan-out via(s) written as {kind} {span[0]}-{span[-1]}")
    return result


def _generate_bga_fanout_all(footprint: Footprint,
                        pcb_data: PCBData,
                        net_filter: Optional[List[str]] = None,
                        diff_pair_patterns: Optional[List[str]] = None,
                        layers: List[str] = None,
                        track_width: float = 0.1,
                        clearance: float = 0.1,
                        diff_pair_gap: float = 0.101,
                        exit_margin: float = 0.5,
                        primary_escape: str = 'horizontal',
                        force_escape_direction: bool = False,
                        rebalance_escape: bool = False,
                        via_size: float = 0.5,
                        via_drill: float = 0.3,
                        check_for_previous: bool = False,
                        no_inner_top_layer: bool = False,
                        escape_method: str = 'auto',
                        grid_step: float = 0.0,
                        layer_costs: Optional[List[float]] = None,
                        escape_dir_hints: Optional[Dict[Tuple[float, float],
                                                        str]] = None,
                        plane_drop: str = 'auto',
                        plane_net_layers: Optional[Dict[str, List[str]]] = None,
                        _pad_filter: Optional[Set[Tuple[float, float]]] = None,
                        _ignore_prefanned: bool = False,
                        _single_pass: bool = False,
                        # #581: > 0 forbids via-in-pad (dog-bone escapes/
                        # drops only); None auto-reads the .kicad_pro record.
                        same_net_pad_clearance: Optional[float] = None,
                        # #1070: drill hole-to-hole floor for every via this
                        # call places. None = the board's own
                        # min_hole_to_hole, else the fixed default; the
                        # route step's rescue passes its
                        # --hole-to-hole-clearance, the fanout CLI its own
                        # and the GUI tab the Basic tab's (#2106). The floor
                        # used is in LAST_HOLE_TO_HOLE.
                        hole_to_hole_clearance: Optional[float] = None,
                        # progress_callback(current, total, label) -- the fanout
                        # tab used to pulse ONE static "Running BGA fanout..."
                        # for the whole run (minutes on a big BGA). Phase-level
                        # here; (0, 0, label) means indeterminate.
                        progress_callback=None,
                        cancel_check=None,
                        # a BUS laid with the array's other balls in this one call (awx route_bus's joint
                        # fanout): {'net_layers': {net name: [layer names]} -- the layers a net's escape may use
                        # (the bus's F/B; the other signal nets' the board's non-plane layers), 'priority': [net
                        # names] -- escaped first in every phase and never evicted by a rescue}. The joint
                        # escape engine only (escape_method='jointescape').
                        # None: as before.
                        bus=None,
                        # #1529: {net_id: class clearance} for every net in a
                        # NON-Default class (route.py's map). None reads the
                        # board's .kicad_pro (pcb_data.source_path); the GUI
                        # passes the live board's; {} prices every pair at
                        # `clearance`. Capped at `clearance_ceiling`
                        # (--clearance-ceiling) as route.py caps it.
                        net_clearances: Optional[Dict[int, float]] = None,
                        clearance_ceiling: Optional[float] = None,
                        # references of movable passives the fanout must clear
                        # like locked parts (#1521): a chain whose clearance
                        # step could not move a part off this fanout's vias
                        # re-fans with it named. None: none held.
                        immovable_refs: Optional[List[str]] = None
                        ) -> Tuple[List[Dict], List[Dict], List[Dict]]:
    """BGA fanout: the signal escape engines plus the plane-ball drop pass.

    See _generate_bga_fanout_core for the escape-engine parameters. After the
    signal escape completes (whichever engine won), every skipped plane-net
    ball is dropped to a via -- dog-bone gap site preferred, exact-checked
    via-in-pad fallback -- so the plane poured later picks it up directly
    (#424 D2 / #360). `plane_drop='auto'` (default) detects plane nets from
    the fanout's own exclusions and any existing zones; 'off' disables. The
    KICAD_FANOUT_PLANE_DROP env knob overrides both ('0'/'off' or '1'/'auto'),
    so recorded manifests can A/B the pass without editing. The per-net drop
    report is published as bga_fanout.LAST_PLANE_DROP_REPORT.

    `cancel_check` (#621) is the standard zero-arg cooperative predicate
    (`batch_route` / `create_plane` take the same one). It is honoured at every
    escape pass head and at the under-pad engine's four escape loop heads.
    Balls escaped before it fired keep their tracks and vias; balls it never got
    to are published as bga_fanout.LAST_CANCEL_SKIPPED and are NOT in
    failed_nets. Passing None (the default, and what the CLI passes) is fully
    inert. Its only caller is the GUI's Cancel button / the plan executor's
    Stop.

    Net classes (#1529): every pair the escape and the drops lay is spaced at
    KiCad's max(clearance, class A, class B), read as route.py reads it
    (`net_clearances`, `clearance_ceiling`): the engines hold an obstacle at
    its class, and a ball whose escape falls short of its own class is
    re-escaped at it (bga_fanout.class_clearance). Plane drops are laid one
    class at a time, lowest first, each at its class.

    Progress: its passes each count their balls from 1, so the callback hears
    them as one rising fraction (progress_stages.loops), each report's label
    still `label (i/N)`.
    """
    progress_callback = loops(progress_callback)
    # #1676: the rungs below start at the board's own via rules
    from design_rules import install_board_via_rule_floors
    install_board_via_rule_floors(pcb_data)
    # #1529: the classes first, so the probe below dumps the map the engine
    # runs at on both fronts (the CLI's is read from the file here, the GUI
    # hands its live board's).
    net_clearances = _resolve_classes(pcb_data, net_clearances, clearance_ceiling)
    # Config-parity probe (#493). The plane engines have dumped their kwargs
    # since #362; fanout did not, which is why a GUI/CLI escape divergence here
    # had to be chased by eye. Same contract: only active under
    # KICAD_DUMP_BATCH_KWARGS + ..._CONTINUE=1, never alters routing. footprint
    # and pcb_data are dropped (board payload); the component ref is kept so
    # calls pair up across the two captures. Lives on the public wrapper so
    # plane_drop is part of the compared set; core-internal recursions
    # (escape priority, auto retry, rotation) no longer dump -- symmetrically
    # on both fronts, so pairing is unaffected.
    # cancel_check is dropped alongside the board payload (#621): it is a live
    # closure, not a routing parameter -- it cannot serialise, and the two
    # fronts legitimately hold DIFFERENT objects there (None on the CLI vs the
    # GUI's Cancel button), so comparing it would report a permanent phantom
    # divergence. Dropping it also keeps the dumped key set byte-identical to
    # before this change.
    try:
        from route import _dump_engine_config as _dump
        # cancel_check is dropped alongside the board payload (#621): it is a
        # live closure, not a routing parameter -- it cannot serialise, and the
        # two fronts legitimately hold DIFFERENT objects there (None on the CLI
        # vs the GUI's Cancel button), so comparing it would report a permanent
        # phantom divergence. Dropping it also keeps the dumped key set
        # byte-identical to before this change.
        _cfg = {k: v for k, v in locals().items()
                if k not in ('footprint', 'pcb_data', '_dump', 'cancel_check',
                             'progress_callback')}
        _cfg['component'] = getattr(footprint, 'reference', None)
        _dump('bga_fanout', _cfg)
    except Exception as _e:
        # A missing dep / stale Rust router must NOT be swallowed here (#457):
        # startup failures raise StartupCheckError, which IS an Exception.
        from startup_checks import StartupCheckError
        if isinstance(_e, StartupCheckError):
            raise

    # Every call states its own held set, so a board object the GUI fans
    # out again does not carry the last call's. #1562: split on commas too,
    # and a ref that is not on the board is refused (ValueError), here in the
    # engine so the GUI's Hold parts field is checked like the CLI flag.
    immovable_refs = resolve_immovable_refs(pcb_data, immovable_refs)
    pcb_data._fanout_immovable_refs = frozenset(immovable_refs)
    if immovable_refs:
        print(f"  Holding {len(pcb_data._fanout_immovable_refs)} part(s) immovable: "
              f"{', '.join(sorted(pcb_data._fanout_immovable_refs))}")

    # #581: resolve once in the wrapper so the core and the plane-drop pass
    # share the same value (the core's own auto-read then no-ops).
    if same_net_pad_clearance is None:
        from protected_nets import read_snpc_for_pcb_data as _read_snpc581
        same_net_pad_clearance = _read_snpc581(pcb_data)
    # ... or a rule of the board against vias in or beside its pads (#2303)
    from net_keepouts import own_pad_spacing
    same_net_pad_clearance = max(same_net_pad_clearance, own_pad_spacing(pcb_data, footprint, via_size, via_drill))
    _ref = getattr(footprint, 'reference', '?')
    # The plane under the array (plane_lattice): a pour over it that cannot
    # pass between two of this fanout's vias one pitch apart is islands under
    # the array, every drop on it serves nothing, and the route step's plane
    # repair rips signals to tap those balls. The pour's own clearance is the
    # first lever (route_planes lowers it to what threads); when it stands
    # too wide, the via steps down the same ladder the rescues and drops walk
    # -- even below an explicit via size, and disclosed as they are.
    from plane_lattice import plane_web_via
    _ncu_pw = len(pcb_data.board_info.copper_layers or []) or 4
    # #1842: a laser-drilled micro via of a span (the board is set aside to
    # it for this call) has no mechanical fab ladder to step down
    from via_span import laser_drilled as _laser1842, set_aside as _aside1842
    _laser_pw = _laser1842(pcb_data.board_info.copper_layers,
                           _aside1842(pcb_data).get('span'), _aside1842(pcb_data).get('type'))
    _pw = plane_web_via(footprint, pcb_data, via_size, via_drill, clearance,
                        [] if _laser_pw else escalation_rungs(_ncu_pw))
    if _pw is not None and _pw['threads']:
        print(f"  Plane web under {_ref} ({_pw['pitch']:g}mm pitch; "
              f"{', '.join(_pw['nets'])} poured at clearance {_pw['clearance']:g}, "
              f"min width {_pw['min_width']:g}): no plane passes between "
              f"{via_size:g}mm vias -- fanning out at {_pw['via']:g}/{_pw['drill']:g}")
        if _pw['via'] < fab_floors(_ncu_pw)['via_diameter'] - 1e-9:
            warn_fab_escalation(f'plane web under {_ref}')
        via_size, via_drill = _pw['via'], _pw['drill']
    elif _pw is not None:
        print(f"  WARNING: plane web under {_ref} ({_pw['pitch']:g}mm pitch; "
              f"{', '.join(_pw['nets'])} poured at clearance {_pw['clearance']:g}, "
              f"min width {_pw['min_width']:g}): "
              + (f"the {via_size:g}mm micro via does not let "
                 if _laser_pw else "no via on the fab ladder lets ")
              + "the plane pass between its vias -- its drops there may be "
              "islands; lower the pour's clearance")
    if progress_callback:
        _nballs = sum(1 for _p in footprint.pads if _p.net_id)
        progress_callback(0, 0, f"BGA fanout {_ref}: escaping {_nballs} ball(s)...")
    # #1641: each --nets pattern that selects no ball, and why; then every
    # pattern that spells a board net verbatim is made literal, so a bus
    # member 'D[3]' fans out itself rather than 'D3' in every pass below.
    LAST_ESCAPE_BUDGET.clear()
    LAST_BOARD_SETUP_VIAS.clear()   # #1775
    LAST_HOLE_RULES.clear()         # #1853
    LAST_HOLE_TO_HOLE.clear()       # #2106
    LAST_LAID_AT.clear()
    LAST_FILTER_MISSES.clear()
    LAST_FILTER_MISSES.extend(net_filter_misses(footprint, pcb_data, net_filter))
    for _line in filter_miss_lines(LAST_FILTER_MISSES):
        print(_line)
    from net_queries import literal_net_patterns
    net_filter = literal_net_patterns(net_filter, board_net_names(pcb_data))
    if diff_pair_patterns is None:
        # A pair leaves the array side by side or the pair step finds no two ends of it to go on from: so the part's
        # pairs are taken from the names of their nets unless the caller says which ([]: none)
        diff_pair_patterns = own_pairs(footprint, pcb_data, net_filter)
    # #621: wrap the caller's predicate so we learn whether a cancel actually
    # FIRED, rather than re-asking afterwards -- re-asking would report a run
    # whose loops all completed as cut short if the flag flipped during the
    # bounded tail. `_fired` is the durable record of a real cancel.
    _fired = [False]
    _cc = None
    if cancel_check is not None:
        def _cc():                                    # noqa: F811
            if cancel_check():
                _fired[0] = True
                return True
            return False

    _core_kw = dict(
        footprint=footprint, pcb_data=pcb_data, net_filter=net_filter,
        diff_pair_patterns=diff_pair_patterns, layers=layers,
        track_width=track_width, clearance=clearance,
        diff_pair_gap=diff_pair_gap, exit_margin=exit_margin,
        primary_escape=primary_escape,
        force_escape_direction=force_escape_direction,
        rebalance_escape=rebalance_escape,
        via_size=via_size, via_drill=via_drill,
        check_for_previous=check_for_previous,
        no_inner_top_layer=no_inner_top_layer, escape_method=escape_method,
        grid_step=grid_step, layer_costs=layer_costs, cancel_check=_cc,
        escape_dir_hints=escape_dir_hints,
        progress_callback=progress_callback,
        _pad_filter=_pad_filter, _ignore_prefanned=_ignore_prefanned,
        _single_pass=_single_pass,
        same_net_pad_clearance=same_net_pad_clearance,
        hole_to_hole_clearance=hole_to_hole_clearance,
        bus=bus, net_clearances=net_clearances)
    # the footprint and board go positionally, as they always have (tests
    # wrap the core and read them as a[0], a[1])
    tracks, vias_to_add, vias_to_remove, failed_nets = _generate_bga_fanout_core(
        footprint, pcb_data, **{k: v for k, v in _core_kw.items()
                                if k not in ('footprint', 'pcb_data')})

    # #621 partial ledger, computed ONLY when a cancel actually fired (so an
    # ordinary run does not even build the sets). A candidate ball that carries
    # no copper from this call AND is not in failed_nets was never concluded:
    # that complement is the untried set, and it is published separately so an
    # unfinished search is never counted as a measured escape failure.
    LAST_CANCEL_SKIPPED.clear()
    if _fired[0]:
        _live_ids = ({t.get('net_id') for t in tracks}
                     | {v.get('net_id') for v in vias_to_add})
        _live_names = {n.name for nid, n in pcb_data.nets.items()
                       if nid in _live_ids}
        _failed_names = set(failed_nets)
        LAST_CANCEL_SKIPPED.extend(
            n for n in fanout_candidate_nets(footprint, pcb_data, net_filter)
            if n not in _live_names and n not in _failed_names)

    # #621 partial ledger, computed ONLY when a cancel actually fired (so an
    # ordinary run does not even build the sets). A candidate ball that carries
    # no copper from this call AND is not in failed_nets was never concluded:
    # that complement is the untried set, and it is published separately so an
    # unfinished search is never counted as a measured escape failure.
    LAST_CANCEL_SKIPPED.clear()
    if _fired[0]:
        _live_ids = ({t.get('net_id') for t in tracks}
                     | {v.get('net_id') for v in vias_to_add})
        _live_names = {n.name for nid, n in pcb_data.nets.items()
                       if nid in _live_ids}
        _failed_names = set(failed_nets)
        LAST_CANCEL_SKIPPED.extend(
            n for n in fanout_candidate_nets(footprint, pcb_data, net_filter)
            if n not in _live_names and n not in _failed_names)

    LAST_PLANE_DROP_REPORT.clear()
    _knob = (env_knobs.FANOUT_PLANE_DROP or '').strip().lower()
    _enabled = {'0': False, 'off': False, 'no': False,
                '1': True, 'on': True, 'auto': True}.get(
                    _knob, plane_drop != 'off')
    # #621: the drop pass is a TAIL pass that deliberately runs after the
    # signal escape so signals keep first claim (the measured F-plan ordering).
    # On a cancelled run there is no finished signal escape for it to come
    # after, so running it anyway inverts that ordering and ships a board of
    # plane barrels with no escapes -- measured on ulx3s U1 (cancel ~4s in):
    # 115 via-in-pad drops, 0 escapes, 47 pad-via grazes. Skip it and say so.
    if _enabled and _fired[0]:
        print("  Plane drops (#424): SKIPPED -- the signal escape was "
              "cancelled, and the drop pass must not claim under-package "
              "space ahead of escapes that never ran")
        _enabled = False
    if _enabled and _pad_filter is None and not _single_pass:
        if progress_callback:
            progress_callback(
                0, 0, f"BGA fanout {_ref}: dropping plane balls to vias...")

        # #1565: a scoped or track .kicad_dru rule binding a drop net is held
        # on the obstacle side, as a class is -- folded into the class map the
        # drop passes take (the same map on a board with no such rule)
        from bga_fanout.class_clearance import mark_laid, rule_class_map
        _drop_nc = rule_class_map(
            pcb_data, clearance, net_clearances,
            sorted({p.net_id for p in footprint.pads if p.net_id and not (
                net_filter and matches_net_filter(p.net_name, net_filter,
                                                  board_net_names(pcb_data)))}))

        from area_clearance import part_region_floors
        _drop_cl, _drop_tw, _drop_lines = part_region_floors(
            pcb_data, footprint, layers, clearance, track_width)

        # and a custom rule may hold one net off that width on the part's layer
        from design_rules import ruled_drop_widths
        _drop_w = ruled_drop_widths(pcb_data, footprint, _drop_tw)

        def _drops_at(cl_run, net_ok, cl_floor, track_width, have_t, have_v):
            """One drop pass at clearance `cl_run` and `track_width` over the
            drop nets `net_ok` admits (None: all), against the copper laid so
            far, with its fab-floor retry -- whose clearance stops at
            `cl_floor`."""
            # a rule region the ball field stands in floors a drop as it
            # floors an escape (`part_region_floors`)
            if _drop_cl > cl_run + 1e-9:
                cl_run = _drop_cl
            if _drop_cl > clearance + 1e-9:
                cl_floor = max(cl_floor, _drop_cl)
            d_tracks, d_vias, rep = _plane_drop_pass(
                footprint, pcb_data, have_t, have_v, net_filter,
                layers, track_width, cl_run, via_size, via_drill, grid_step,
                plane_net_layers=plane_net_layers,
                no_via_in_pad=(same_net_pad_clearance is not None
                               and same_net_pad_clearance > 0),
                hole_to_hole_clearance=hole_to_hole_clearance,
                net_clearances=_drop_nc, net_ok=net_ok)
            # A drop that failed at the call's via is retried ONCE at the fab-floor
            # rung the signal rescues escalate to (the same ladder, the same
            # disclosure): a rescue's re-run reserves the plane balls at ITS shrunk
            # via, and the rescued tracks then take tap room the nominal drop via
            # needed (zynq_ad9364 U1 fanned on F/B: 21 balls undropped, every one
            # served at the floor).
            if rep.get('failed'):
                _ncu = len(pcb_data.board_info.copper_layers or []) or 4
                _now = (track_width, via_size, via_drill, cl_run)
                _all = escalation_rungs(_ncu)
                _twl = _rung_track_minimum(pcb_data, footprint, dict(
                    track_width=track_width, clearance=cl_run), _all)
                _fl = sorted({(max(min(track_width, f['track_width']), _twl), min(via_size, f['via_diameter']),
                               min(via_drill, f['via_drill']),
                               max(min(cl_run, f['clearance']), cl_floor))
                              for f in _all} - {_now})
                if _fl:
                    _tw, _vs, _vd, _cl = _fl[0]
                    # #1567: a drop net's retry never goes below its own class
                    # or scoped/track rule (`_drop_nc`, as far as the run
                    # clearance -- above it the net's class pass holds it):
                    # one retry per clearance that leaves among the failed
                    # nets, lowest first, each against the drops laid before
                    # it. One retry, as before, when no failed drop net stands
                    # between the rung and `cl_run`.
                    def _cl_of(n):
                        return max(_cl, min(_drop_nc.get(n, 0.0), cl_run))
                    _id_of = {_nn.name: _ni for _ni, _nn in pcb_data.nets.items()}
                    _cls = sorted({round(_cl_of(_id_of.get(_nm)), 6)
                                   for _nm, _r in (rep.get('nets') or {}).items()
                                   if _r.get('failed')}) or [round(_cl, 6)]
                    _rungs = ([(_cls[0], net_ok)] if len(_cls) == 1 else
                              [(_c, (lambda n, _c=_c: (net_ok is None or net_ok(n))
                                     and round(_cl_of(n), 6) == _c)) for _c in _cls])
                    _rungs = [(_cl if abs(_c - _cl) < 1e-9 else _c, _ok) for _c, _ok in _rungs]
                    _failed0 = rep['failed']
                    _left = 0             # still failed, summed over the retries
                    for _c, _ok in _rungs:
                        if (_tw, _vs, _vd, _c) == _now:     # no rung below its floor
                            _left += sum(_r.get('failed', 0)
                                         for _nm, _r in (rep.get('nets') or {}).items()
                                         if _ok is None or _ok(_id_of.get(_nm)))
                            continue
                        d2_tracks, d2_vias, rep2 = _plane_drop_pass(
                            footprint, pcb_data, have_t + d_tracks, have_v + d_vias, net_filter,
                            layers, _tw, _c, _vs, _vd, grid_step,
                            plane_net_layers=plane_net_layers,
                            no_via_in_pad=(same_net_pad_clearance is not None
                                           and same_net_pad_clearance > 0),
                            hole_to_hole_clearance=hole_to_hole_clearance,
                            net_clearances=_drop_nc, net_ok=_ok)
                        print(f"  Plane drops at the fab floor (track {_tw:.4f} / via {_vs:.2f} / "
                              f"clearance {_c:.4f}): {len(d2_vias)} more drop via(s), "
                              f"{rep2.get('failed', 0)} of {_failed0} still failed")
                        if d2_tracks or d2_vias:
                            mark_laid(d2_tracks + d2_vias, _c, clearance)
                            d_tracks = d_tracks + d2_tracks
                            d_vias = d_vias + d2_vias
                            warn_fab_escalation('plane drop')
                            for _k in ('gap_vias', 'pad_vias', 'track_connects', 'pour_tracks'):
                                rep[_k] = rep.get(_k, 0) + rep2.get(_k, 0)
                            rep['failed'] = rep2.get('failed', 0)
                            for _n, _r2 in (rep2.get('nets') or {}).items():
                                _r = (rep.get('nets') or {}).get(_n)
                                if _r is not None:
                                    _r['gap'] = _r.get('gap', 0) + _r2.get('gap', 0)
                                    _r['in_pad'] = _r.get('in_pad', 0) + _r2.get('in_pad', 0)
                                    _r['failed'] = _r2.get('failed', 0)
                        _left += rep2.get('failed', 0)
                        # the latest attempt's reason for each ball it failed
                        rep.setdefault('failed_balls', {}).update(
                            rep2.get('failed_balls') or {})
                    if len(_rungs) > 1:
                        rep['failed'] = _left
            return d_tracks, d_vias, rep

        # #1529: one pass per net class, lowest first, each at its class and
        # against the copper laid before it -- a drop's via is priced at its
        # own class as well as at its neighbours'. One pass (as before) when
        # no class stands above the run clearance.
        _hot = {n: round(c, 6) for n, c in (net_clearances or {}).items()
                if c > clearance + 1e-9}
        _groups = [(clearance, None if not _hot else (lambda n: n not in _hot), 0.0)]
        for _c in sorted(set(_hot.values())):
            _groups.append((_c, (lambda n, _c=_c: _hot.get(n) == _c), _c))
        # ... and one per width where a rule sets a net's apart (`_drop_w`)
        _groups = [(_c, (_ok if not _drop_w else
                         (lambda n, _ok=_ok, _w=_w: _drop_w.get(n, _drop_tw) == _w
                          and (_ok is None or _ok(n)))), _fl0, _w)
                   for _c, _ok, _fl0 in _groups
                   for _w in sorted({_drop_tw, *_drop_w.values()}, reverse=True)]
        d_tracks, d_vias, rep = [], [], {}
        for _cl_run, _ok, _cl_floor, _w in _groups:
            g_t, g_v, g_rep = _drops_at(_cl_run, _ok, _cl_floor, _w,
                                        tracks + d_tracks, vias_to_add + d_vias)
            d_tracks, d_vias = d_tracks + g_t, d_vias + g_v
            for _k, _v in g_rep.items():
                if isinstance(_v, dict):
                    rep.setdefault(_k, {}).update(_v)
                elif isinstance(_v, (int, float)) and not isinstance(_v, bool):
                    rep[_k] = rep.get(_k, 0) + _v
                else:
                    rep[_k] = _v
        _ruled = {_n.name: _drop_w[_i] for _i, _n in pcb_data.nets.items()
                  if _i in _drop_w and _n.name in (rep.get('nets') or {})}
        if _ruled:
            print(f"  Plane drops drawn at the width the board's track_width rules ask on "
                  f"{footprint.layer}: " + ', '.join(f"{_n} {_w:g} mm" for _n, _w in sorted(_ruled.items())))
        tracks = tracks + d_tracks
        vias_to_add = vias_to_add + d_vias
        LAST_PLANE_DROP_REPORT.update(rep)
    # #1853: a .kicad_dru hole_clearance rule. The engines ask the via gate
    # before they drill; the tracks they lay, and every via, are graded here
    # with the grader against the board and each other. A ball whose escape
    # falls short is escaped again at a copper clearance that holds the rule,
    # and keeps its first escape, disclosed, where that does not escape it
    # (fanout_hole_rule). Free without such a rule.
    if _pad_filter is None and not _single_pass and not _fired[0]:
        from check_drc import board_design_rules, _hole_rule_reach
        _dr1853 = board_design_rules(pcb_data)
        if _hole_rule_reach(_dr1853) > 0.0:
            from fanout_hole_rule import hole_reescape
            tracks, vias_to_add, vias_to_remove, failed_nets, _hg1853 = hole_reescape(
                _generate_bga_fanout_core, _core_kw,
                (tracks, vias_to_add, vias_to_remove, failed_nets), _dr1853)
            LAST_HOLE_RULES[:] = _hg1853
    if _pw is not None and _pw['threads']:
        from fab_tiers import note_narrowing
        note_narrowing(None, 'via_diameter', _pw['asked'], _pw['via'],
                       f'plane web under {_ref}',
                       count=sum(1 for _v in vias_to_add
                                 if (_v.get('size') or 0) <= _pw['via'] + 1e-9) or 1)
    # #962: via-in-pad needs IPC-4761 Type VII, DECLARED on each via rather
    # than only printed: (capping yes) (filling yes). Once, here, over EVERY
    # via this fanout returns -- the channel escape's in-pad vias (manage_vias
    # centres inner-layer escapes on the ball), the under-pad escape's and the
    # plane drops. The dicts carry it to the CLI writer and to the GUI fanout
    # tab, which both honour `tenting_attrs`. The input snapshot is empty
    # because every via in `vias_to_add` is this call's own: the engine appends
    # them to pcb_data.vias as it goes, so a snapshot taken now would call them
    # pre-existing.
    from fab_notes import (via_protection_stamps, apply_stamps_in_memory,
                           print_via_protection_record)
    _st962, _rec962 = via_protection_stamps(vias_to_add, [], pcb_data)
    apply_stamps_in_memory(_st962)
    print_via_protection_record(_rec962, "BGA fanout")
    # #1775: the vias laid below the board's Board Setup via minimums
    from design_rules import disclose_board_setup_vias
    LAST_BOARD_SETUP_VIAS[:] = disclose_board_setup_vias(pcb_data, vias_to_add)
    # #1914: and the vias only the ladder's last-resort rungs fitted, below
    # the copper-to-hole ring the board's hole clearance needs
    from fab_tiers import disclose_hole_ring_vias
    disclose_hole_ring_vias(pcb_data, vias_to_add, via_size,
                            f"BGA fanout {footprint.reference}")
    # What both fronts report (the CLI's failed / unescaped_nets, the GUI
    # tab's failed list) is the nets still unescaped, not every route the
    # passes gave up: those per-route lists drove the retries above and stay
    # theirs.
    if failed_nets:
        from list_nets import fab_floors as _ffl
        _ncu = len(pcb_data.board_info.copper_layers or []) or 2
        failed_nets = unserved_nets(
            footprint, pcb_data, failed_nets, tracks, vias_to_add,
            max(track_width, _ffl(_ncu)['track_width']))
    if failed_nets and not _fired[0]:
        try:
            _nb = dropped_ball_neighbourhood(
                footprint, pcb_data, failed_nets, tracks, vias_to_add,
                layers, clearance, via_size)
        except Exception as _e:                     # noqa: BLE001 -- a report
            _nb = [f"    (dropped-ball report unavailable: {_e})"]
        if _nb:
            print(f"  Dropped ball(s) on {footprint.reference}, and what crowds "
                  f"each (#1217):")
            for _l in _nb:
                print(_l)
    # Every plane ball this call leaves with no copper, named with why, on
    # the copper it returns (after the hole_clearance re-escape, which can
    # take a drop off): JSON_SUMMARY plane_drop.unserved and both fronts' log.
    # And the nets --nets leaves out that are no plane, by name alone.
    if _enabled and _pad_filter is None and not _single_pass:
        _uns, _others = unserved_plane_balls(
            footprint, pcb_data, net_filter, tracks, vias_to_add,
            plane_drop_net_ids(footprint, pcb_data, net_filter, 6,
                               plane_net_layers),
            LAST_PLANE_DROP_REPORT, track_width)
        LAST_PLANE_DROP_REPORT['unserved'] = _uns
        LAST_PLANE_DROP_REPORT['left_out'] = _others
        for _l in unserved_plane_ball_lines(_uns, footprint.reference, _others):
            print(_l)
    return tracks, vias_to_add, vias_to_remove, failed_nets


def unserved_plane_balls(footprint, pcb_data, net_filter, tracks, vias,
                         drop_ids, report, track_width: float = 0.0,
                         plane_min_pads: int = 6
                         ) -> Tuple[List[Dict[str, str]], List[str]]:
    """(the plane balls of `footprint` a fanout leaves with no copper, each
    {'ball': 'REF.PAD', 'net', 'reason'}, in pad order; the names of the other
    nets with a ball it leaves with none, because `net_filter` leaves them out).

    A plane ball is one of `drop_ids`, the nets the drop pass covers
    (`plane_drop_net_ids`): the escape engines do not escape it, so a via of
    that pass is all it gets here. The other nets left out are signals as far
    as the board tells, for another step to escape: with hundreds of them on
    a part of which a few nets are fanned out, their balls are not named one
    by one. Single-pad, `unconnected-*` and drilled balls are not counted (a
    barrel already spans every layer). A ball is served when it has copper of
    its net (`ball_has_copper`, over `tracks`/`vias` and the board's own
    copper) or a pour promise (`report['pour_served_pads']`, #678).
    `report['failed_balls']` holds the pass's reason per ball."""
    nc = single_pad_net_ids(footprint, pcb_data)
    counts = Counter(p.net_name for p in footprint.pads if p.net_id)
    _bnames = board_net_names(pcb_data)
    cand = []
    for p in footprint.pads:
        if not p.net_id or p.net_id in nc or (p.drill or 0) > 0:
            continue
        if (p.net_name or '').lower().startswith('unconnected-'):
            continue
        if net_filter:
            if matches_net_filter(p.net_name, net_filter, _bnames):
                continue
        elif counts[p.net_name] < plane_min_pads:
            continue
        cand.append(p)
    if not cand:
        return [], []
    ids = {p.net_id for p in cand}
    t_all = [t for t in tracks if t.get('net_id') in ids]
    v_all = [v for v in vias if v.get('net_id') in ids]
    b_v, b_t = _board_copper(pcb_data, ids)
    t_all += b_t
    v_all += b_v
    promised = (report or {}).get('pour_served_pads') or {}
    failed = (report or {}).get('failed_balls') or {}
    out, others = [], set()
    for p in cand:
        key = f"{footprint.reference}.{p.pad_number}"
        if key in promised or ball_has_copper(p, v_all, t_all, track_width):
            continue
        if p.net_id not in drop_ids:
            others.add(p.net_name)
            continue
        if key in failed:
            why = failed[key]['reason']
        else:
            why = "its drop via was taken off by a later pass"
        out.append({'ball': key, 'net': p.net_name, 'reason': why})
    return out, sorted(others)


def unserved_plane_ball_lines(unserved, ref: str, left_out=()) -> List[str]:
    """Console lines for `unserved_plane_balls`: of the plane balls a header,
    then one line per reason naming every ball it covers; of the other nets
    `left_out` how many, and the first of them. [] when there are none."""
    lines = []
    if unserved:
        by: Dict[str, List[str]] = {}
        for u in unserved:
            by.setdefault(u['reason'], []).append(f"{u['ball']} {u['net']}")
        lines.append(f"  Plane balls left with no via on {ref}: {len(unserved)} "
                     f"(the route step must reach each another way)")
        for why, balls in by.items():
            lines.append(f"    {why}: {', '.join(balls)}")
    if left_out:
        lines.append(f"  Left out of --nets on {ref}, neither ground nor supply, so given no via: "
                     f"{len(left_out)} net(s) ({', '.join(left_out[:6])}{', ...' if len(left_out) > 6 else ''}). "
                     f"A supply among them: name it in --plane-net-layers, or in --nets")
    return lines


def main():
    """Run BGA fanout generation."""
    import argparse

    parser = argparse.ArgumentParser(description='Generate BGA fanout routing')
    parser.add_argument('pcb', help='Input PCB file')
    parser.add_argument('--output', '-o', default='kicad_files/fanout_test.kicad_pcb',
                        help='Output PCB file')
    parser.add_argument('--component', '-c', default=None,
                        help='Component reference (auto-detected if not specified)')
    parser.add_argument('--layers', '-l', nargs='+', default=['F.Cu', 'B.Cu'],
                        help='Routing layers (default: F.Cu B.Cu)')
    # --width is an ALIAS (see the qfn_fanout twin): the two fanout CLIs used
    # to disagree on the name for the same concept. dest stays `track_width`.
    parser.add_argument('--track-width', '--width', '-w', type=float,
                        default=defaults.BGA_TRACK_WIDTH,
                        help=f'Track width in mm '
                             f'(default: {defaults.BGA_TRACK_WIDTH}; '
                             f'--width is an alias)')
    parser.add_argument('--clearance', type=float, default=defaults.BGA_CLEARANCE,
                        help=f'Track clearance in mm (default: {defaults.BGA_CLEARANCE})')
    __import__('via_span').add_cli_flags(parser, "Escape the part")
    parser.add_argument('--via-size', type=float, default=None,
                        help="Via outer diameter in mm (default: the board's Default "
                             f"net-class via, else {defaults.BGA_VIA_SIZE})")
    parser.add_argument('--via-drill', type=float, default=None,
                        help="Via drill size in mm (default: the board's Default "
                             f"net-class drill, else {defaults.BGA_VIA_DRILL})")
    # #2106: as route.py's; the floor used is recorded in the output project
    parser.add_argument('--hole-to-hole-clearance', type=float, default=None,
                        help="Minimum clearance between drill holes in mm "
                             "(default: the board min_hole_to_hole, else "
                             f"{defaults.HOLE_TO_HOLE_CLEARANCE}); written to "
                             "the output project when the step places a via")
    parser.add_argument('--nets', '-n', nargs='*',
                        help='Net patterns to include')
    parser.add_argument('--diff-pairs', '-d', nargs='*',
                        help='Which differential pairs leave side by side on one layer, as net patterns '
                             '(e.g., "*lvds*"). Default: every pair of the part, by the names of its '
                             'nets; given with no pattern, none.')
    parser.add_argument('--diff-pair-gap', type=float, default=defaults.BGA_DIFF_PAIR_GAP,
                        help=f"Gap between a pair's two traces in mm (default: {defaults.BGA_DIFF_PAIR_GAP}); "
                             "give the pair step's")
    parser.add_argument('--exit-margin', type=float, default=defaults.BGA_EXIT_MARGIN,
                        help=f'Distance past BGA boundary (default: {defaults.BGA_EXIT_MARGIN})')
    parser.add_argument('--primary-escape', '-p', choices=['horizontal', 'vertical'],
                        default='horizontal',
                        help='Primary escape direction preference (default: horizontal). '
                             'Pairs will use this direction first, then switch if channels are full.')
    parser.add_argument('--force-escape-direction', action='store_true',
                        help='Only use the primary escape direction (horizontal or vertical). '
                             'Do not fall back to the secondary direction.')
    parser.add_argument('--rebalance-escape', action='store_true',
                        help='Rebalance escape directions after initial assignment. '
                             'Pairs near secondary edge but far from primary edge will be '
                             'reassigned to secondary direction for more even distribution.')
    parser.add_argument('--check-for-previous', action='store_true',
                        help='Check for existing fanout tracks and skip pads that are already '
                             'fanned out. Also avoids occupied channel positions.')
    parser.add_argument('--no-inner-top-layer', action='store_true',
                        help='Prevent inner pads from using F.Cu (top layer), and with them '
                             'the differential pairs they belong to. '
                             'Automatic when the gap between balls cannot hold the track at '
                             'clearance (#1518).')
    parser.add_argument('--same-net-pad-clearance', type=float, default=None,
                        help='#581: > 0 forbids via-in-pad entirely (every escape and the '
                             'plane drops run dog-bone; balls with no legal off-pad via site '
                             'fail visibly) and is recorded in the sibling .kicad_pro so later '
                             'chain steps inherit it. -1 explicitly allows via-in-pad. '
                             'Default: the project record, else allowed.')
    parser.add_argument('--escape-method', choices=['auto', 'channel', 'underpad', 'dogbone'], default='auto',
                        help='Fanout engine (default: auto). "channel" = 45-stub + '
                             'channel router with diff-pair support. "underpad" = dense-array '
                             'grid escape (issue #122): each signal vias in its pad and routes '
                             'under the pad field on inner layers, escaping fully-populated '
                             'arrays (e.g. ulx3s 22x22) the channel router cannot. Use a small '
                             'via/track for dense pitches (e.g. via 0.35, track 0.12 at 0.8mm). '
                             '"dogbone" = underpad with the escape via in the diagonal '
                             'inter-ball gap instead of in the pad (issue #128): ball -> 45 '
                             'stub -> staggered gap via, keeping ball-grid positions free of '
                             'barrels on the inner layers (the standard hand-layout escape). '
                             '"auto" = channel first, and if it drops any ball, retry with '
                             'underpad and keep whichever escapes more (issue #288).')
    parser.add_argument('--plane-net-layers', nargs='+', default=None,
                        metavar='NET:LAYER[,LAYER...]',
                        help="Declare the FUTURE plane plan: "
                             "for each plane net, the layer(s) it will be poured "
                             "on, e.g. GND:In1.Cu,In4.Cu P3.3V:In2.Cu. Balls whose "
                             "OWN layer is declared get a synthetic-fill reach "
                             "prediction; balls the future pour will reach skip "
                             "their drop via entirely (fanout-time pour-direct).")
    parser.add_argument('--immovable-refs', nargs='+', default=None, metavar='REF',
                        help='Parts to keep the fanout off as if they were locked (#1521), '
                             'separated by spaces or commas; a ref not on the board is an '
                             'error (#1562). '
                             'The fanout may lay vias and escapes on an unlocked 2-pad C/R/FB '
                             'part, which place_fanout_clearance.py then moves; name a part '
                             'that step could not clear and the fanout keeps its copper off '
                             'the part, dropping a ball it cannot escape instead.')
    parser.add_argument('--plane-drop', choices=['auto', 'off'], default='auto',
                        help='Drop a via for every plane-net ball after the signal escape '
                             '(#424): dog-bone gap via where free, else via-in-pad, so the '
                             'plane poured later picks the ball up directly instead of the '
                             'plane step tapping through the finished ball field (#360). '
                             '"auto" (default) detects plane nets from the --nets exclusions '
                             '(>= 6 balls, or an excluded net that owns a zone, is in '
                             '--plane-net-layers, or is a ground or a supply); every '
                             'plane ball left with no copper is named in plane_drop.unserved; '
                             '"off" disables. KICAD_FANOUT_PLANE_DROP=0/1 overrides both '
                             '(the recorded-manifest A/B switch).')
    parser.add_argument('--grid-step', type=float, default=defaults.GRID_STEP,
                        help='Routing grid step in mm (default: 0.1). Escape stub ends are '
                             'snapped to this grid so the router gets on-grid terminals (issue '
                             '#149); MATCH the --grid-step you pass to route.py.')
    parser.add_argument('--layer-costs', type=float, nargs='+', default=None,
                        help='Per-layer cost, one value per --layers entry, matching '
                             'route.py semantics (issue #288): negative = forbidden (no '
                             'escape copper on that layer, e.g. a soon-to-be-plane inner '
                             'layer), otherwise a weight in [1.0, 1000] - the channel '
                             'engine fills cheaper layers first. Pass the same values '
                             'you give route.py --layer-costs.')
    # #489 section 9: fanout is where a teardrop matters most (a 0.1mm trace
    # meeting a 0.25mm via pad), and this step had no way to ask for one.
    parser.add_argument('--add-teardrops', action='store_true',
                        help='Add teardrop settings to all pads and vias in the output file')
    from fab_tiers import (add_fab_tier_args, fab_tier_from_args, set_default_fab_tier,
                           enforce_fab_floors, count_copper_layers_in_file)
    add_fab_tier_args(parser)
    # #381 D8: the post-engine DRC-floor writeback below already reads
    # getattr(args, 'no_fix_drc_settings', False), but the flag was never
    # defined -- so --no-fix-drc-settings silently did nothing. Define it (and
    # the shared DRC-fix flags) via the same helper the routing scripts use.
    # Default (store_true) keeps no_fix_drc_settings=False => writeback ON =>
    # identical behavior for existing commands.
    from fix_kicad_drc_settings import add_drc_fix_args
    add_drc_fix_args(parser)
    args = __import__("cli_nets").pin_dash_digit_values(parser).parse_args()
    from fix_kicad_drc_settings import warn_if_missing_project_floor
    warn_if_missing_project_floor(args.pcb)  # #441: a dropped sibling .kicad_pro strands the DRC floor
    # BEFORE enforce_fab_floors below, which reads args.clearance: capping
    # after it would pin the UNCAPPED value up to a tier floor and then cap a
    # number nothing routed to. This front registers --clearance-ceiling and
    # used to ignore it.
    __import__('fab_tiers').apply_clearance_ceiling(args, 'bga_fanout')
    # #1795: a via nobody asked for starts at the board's Default net-class via,
    # as on route.py and the GUI's BGA panel; #1676: raised to its .kicad_dru rules
    # #1842: --via-span against the board's own stack; a micro span draws the
    # class's micro via, which the mechanical fab floor does not pin
    _span_layers, _span_type, _micro_span = __import__('via_span').resolve_cli(
        parser, args, args.pcb)
    _vs_explicit = args.via_size is not None or args.via_drill is not None
    # #2113: an EXPLICIT pair (both given) -- its own ring caps the board
    # ring held when the fab floor pins it (fab_tiers.resolve_via_pair)
    _vp_explicit = args.via_size is not None and args.via_drill is not None
    from list_nets import board_default_netclass_param
    for _pname, _nckey, _fallback in (('via_size', 'via_diameter', defaults.BGA_VIA_SIZE),
                                      ('via_drill', 'via_drill', defaults.BGA_VIA_DRILL)):
        if getattr(args, _pname) is None:
            _v = board_default_netclass_param(args.pcb, _nckey)
            setattr(args, _pname, _v if _v else _fallback)
            print(f"--{_pname.replace('_', '-')} not given; using "
                  f"{'the board Default net-class' if _v else 'the fallback'} "
                  f"{getattr(args, _pname)}mm.")
    if not _vs_explicit:
        from design_rules import run_via_for_rules
        args.via_size, args.via_drill = run_via_for_rules(args.pcb, None, args.via_size,
                                                          args.via_drill, board_setup=False)
    set_default_fab_tier(*fab_tier_from_args(args))
    __import__('fab_tiers').set_policy_from_args(args, args.pcb)  # #857
    if not _vs_explicit:
        # #1775: and, under --escalation board, at its Board Setup minimums
        from design_rules import via_for_board_setup
        args.via_size, args.via_drill = via_for_board_setup(args.via_size, args.via_drill)
    _pinned_floors = enforce_fab_floors(
        count_copper_layers_in_file(args.pcb),
        via_explicit=_vp_explicit,
        track_width=getattr(args, 'track_width', None),
        clearance=getattr(args, 'clearance', None),
        clearance_ceiling=getattr(args, 'clearance_ceiling', None),
        via_size=None if _micro_span else getattr(args, 'via_size', None),
        via_drill=None if _micro_span else getattr(args, 'via_drill', None),
        hole_to_hole_clearance=getattr(args, 'hole_to_hole_clearance', None))
    # Below-floor params are pinned up to the fab floor (warned); apply the clamps
    # (#513 item 1: discarding this dict shipped sub-floor vias after the warning).
    for _pname, _pfloor in _pinned_floors.items():
        setattr(args, _pname, _pfloor)

    print(f"Parsing {args.pcb}...")
    pcb_data = parse_kicad_pcb(args.pcb)
    # the copper this board ARRIVED with: the graze audit below counts only
    # what this step laid (the engine appends its own copper to pcb_data)
    from check_drc import copper_keys
    input_copper = copper_keys(pcb_data)

    # Auto-detect BGA component if not specified
    if args.component is None:
        bga_components = find_components_by_type(pcb_data, 'BGA')
        if bga_components:
            args.component = bga_components[0].reference
            print(f"Auto-detected BGA component: {args.component}")
            if len(bga_components) > 1:
                print(f"  (Other BGAs found: {[fp.reference for fp in bga_components[1:]]})")
        else:
            print("Error: No BGA components found in PCB")
            print(f"Available components: {list(pcb_data.footprints.keys())[:20]}...")
            return 1

    if args.component not in pcb_data.footprints:
        print(f"Error: Component {args.component} not found")
        print(f"Available: {list(pcb_data.footprints.keys())[:20]}...")
        return 1

    # #1562: refused before any work, like an unknown --component above.
    try:
        args.immovable_refs = resolve_immovable_refs(
            pcb_data, args.immovable_refs) or None
    except ValueError as exc:
        print(f"Error: {exc}")
        return 1

    footprint = pcb_data.footprints[args.component]
    print(f"\nFound {args.component}: {footprint.footprint_name}")
    print(f"  Position: ({footprint.x:.2f}, {footprint.y:.2f})")
    print(f"  Rotation: {footprint.rotation}deg")
    print(f"  Pads: {len(footprint.pads)}")

    # Staggered-lattice guard (#500). bga_fanout models a BALL GRID. A staggered
    # multi-row no-lead package (AQFN and friends) is not one: its two offset
    # rows project onto each axis at HALF the real pad spacing, so the detected
    # pitch is half the truth and every downstream escape budget is computed
    # against it. osprey_kb's Nordic_AQFN-73 reports pitch 0.25 where no two
    # pads are closer than 0.5, its escape budget evaluates to `via <= -0.20mm`
    # (impossible for any via), and the run took 2967s of dropping balls and
    # retrying under-pad before finishing. qfn_fanout does the same chip in
    # 2.4s, 39/39, DRC-clean. Fail in a second with that command instead.
    # Asked in the part's own frame, where the engine routes it (rotate_frame):
    # an ordinary ball array placed at 45 degrees is none.
    _own = in_own_frame(footprint)
    _stagger_why = staggered_lattice_diagnosis(_own, analyze_bga_grid(_own))
    if _stagger_why and not env_knobs.ALLOW_STAGGERED_BGA:
        print(f"\nERROR: {footprint.reference} ({footprint.footprint_name}) is "
              f"not a grid array: {_stagger_why}.")
        print("  bga_fanout models a ball grid; on a staggered package its "
              "pitch reads half the real pad spacing, so the escape budget is "
              "impossible and the run takes minutes to hours.")
        print("  Use qfn_fanout, which handles these:")
        print(f"    python3 py_router/qfn_fanout.py <board> --component "
              f"{footprint.reference} --escape-method underpad "
              f"--allow-via-in-pad ...")
        print("  Set KICAD_ALLOW_STAGGERED_BGA=1 to run anyway.")
        return 1

    # #621: the CLI passes no cancel_check. The engine's cooperative cancel is
    # the GUI's (its Cancel button / the plan executor's Stop); a CLI-side
    # wall-clock budget was removed deliberately -- no result this tool produces
    # may depend on timing, or the same command stops producing the same board.
    # #1842: a part on neither end of the span is refused before any work
    if _span_layers and footprint.layer not in (_span_layers[0], _span_layers[-1]):
        print(f"Error: --via-span {args.via_span[0]} {args.via_span[1]}: {args.component} "
              f"is on {footprint.layer}, which is not an end of the span")
        return 1
    from progress_stages import line_callback
    tracks, vias_to_add, vias_to_remove, _failed_nets = generate_bga_fanout(
        footprint,
        pcb_data,
        # (KRT_PROGRESS lines for a front-end running this as a child)
        progress_callback=line_callback(),
        via_span=args.via_span, via_span_type=args.via_span_type,   # #1842
        same_net_pad_clearance=args.same_net_pad_clearance,  # #581
        net_filter=args.nets,
        diff_pair_patterns=args.diff_pairs,
        layers=args.layers,
        track_width=args.track_width,
        clearance=args.clearance,
        diff_pair_gap=args.diff_pair_gap,
        exit_margin=args.exit_margin,
        primary_escape=args.primary_escape,
        force_escape_direction=args.force_escape_direction,
        rebalance_escape=args.rebalance_escape,
        via_size=args.via_size,
        via_drill=args.via_drill,
        check_for_previous=args.check_for_previous,
        no_inner_top_layer=args.no_inner_top_layer,
        escape_method=args.escape_method,
        grid_step=args.grid_step,
        layer_costs=args.layer_costs,
        plane_drop=args.plane_drop,
        immovable_refs=args.immovable_refs,
        plane_net_layers=(
            {spec.split(':', 1)[0]: spec.split(':', 1)[1].split(',')
             for spec in args.plane_net_layers}
            if args.plane_net_layers else None),
        # #1529: the board's classes (read from pcb_data.source_path), capped
        # at the ceiling when one was given, as route.py's map is.
        clearance_ceiling=getattr(args, 'clearance_ceiling', None),
        # #2106: None = the board's own min_hole_to_hole, else the default
        hole_to_hole_clearance=args.hole_to_hole_clearance,
    )
    # #1641: a --nets list naming no net on the board is refused, as route.py
    # refuses one; a pattern naming a net with no ball here is in `unmatched`.
    _refusal = refuse_unknown_nets(LAST_FILTER_MISSES, pcb_data, args.nets)
    if _refusal:
        print(f"Error: {_refusal}")
        return 2

    if tracks:
        print(f"\nWriting {len(tracks)} tracks to {args.output}...")
        if vias_to_add:
            print(f"  Adding {len(vias_to_add)} vias")
        if vias_to_remove:
            print(f"  Removing {len(vias_to_remove)} vias")
        net_names = {nid: net.name for nid, net in pcb_data.nets.items()}
        add_tracks_and_vias_to_pcb(args.pcb, args.output, tracks, vias_to_add,
                                   vias_to_remove, net_id_to_name=net_names,
                                   add_teardrops=args.add_teardrops)
        print("Done!")
    else:
        print("\nNo fanout tracks generated")
        # Still produce the output file (board unchanged) so a multi-step
        # pipeline can continue - otherwise a fanout that finds nothing to do
        # (e.g. all balls already fanned on a retry) leaves the next step with
        # no input file.
        if getattr(args, 'output', None):
            from pcb_io_utils import passthrough_copy
            passthrough_copy(args.pcb, args.output)
            print(f"Wrote board through to {args.output} (unchanged)")

    # Structured summary so downstream tooling (plan-pcb-routing skill, stress
    # harness) can reliably detect when not all requested balls escaped - and
    # retry at a tighter clearance - instead of scraping per-net FAILED lines.
    # `requested` = balls actually attempted (escaped + dropped); skipped power
    # balls and already-fanned nets are not counted. (issue #122)
    import json as _json
    # #424 D2: plane-drop stubs are taps, not escapes -- keep their nets out
    # of the requested/escaped ledger (they were never requested).
    _drop_names = set((LAST_PLANE_DROP_REPORT.get('nets') or {}).keys())
    _drop_ids = {nid for nid, net in pcb_data.nets.items()
                 if net.name in _drop_names}
    # (nor a net of a radio line that begins at the part and goes on behind
    # its matching parts: lines_first)
    from lines_first import LAID
    escaped_net_ids = {t['net_id'] for t in tracks
                       if t.get('net_id') is not None
                       and t['net_id'] not in _drop_ids} & {p.net_id for p in footprint.pads}
    unescaped = sorted(set(_failed_nets))
    # a net with a bare ball is unescaped, not also escaped: requested counts
    # each net once
    _un = set(unescaped)
    escaped = len(escaped_net_ids - {nid for nid, net in pcb_data.nets.items()
                                     if net.name in _un})
    # The CLI never cancels (#621: no --deadline, no other CLI cancel source),
    # so LAST_CANCEL_SKIPPED is empty here by construction and every ball was
    # concluded one way or the other. The partial-ledger arithmetic lives in the
    # engine for the GUI, which does have a cancel.
    requested = escaped + len(unescaped)
    if unescaped:
        print(f"\n  {len(unescaped)} of {requested} requested ball(s) could NOT be "
              f"escaped at --clearance {args.clearance}mm / --track-width "
              f"{args.track_width}mm and were DROPPED from the output. The "
              f"'Dropped ball(s)' lines above name what crowds each one: a "
              f"smaller --clearance helps when that copper is a clearance away; "
              f"when the count does not move, the lever is a layer, a "
              f"neighbour's escape or the placement (#1217).")
    out_path = getattr(args, 'output', None)

    # Establish this fanout's clearance floor in the output .kicad_pro so the next
    # pipeline step (route.py etc.) and check_drc grade at the clearance the
    # fanout actually used -- only lowers, never tightens (issue #160). The
    # fanout routes uniformly at --clearance, but read the run ledger too so a
    # tighter clearance from any shared sub-step is honoured.
    import clearance_ledger as _cl
    eff_clearance = _cl.effective(args.clearance)
    if out_path and os.path.isfile(out_path) \
            and not getattr(args, 'no_fix_drc_settings', False):
        try:
            from fix_kicad_drc_settings import (fix_project_for_output,
                                                fanout_fix_kwargs,
                                                step_hole_clearance)
            from list_nets import hole_floor_used
            # The one fanout writeback decision, which the GUI fanout tab
            # applies to the live board. #1529: the escape is spaced at the
            # net classes, so they are kept -- or capped at
            # --clearance-ceiling when one was given -- as route.py's
            # writeback does.
            fix_project_for_output(
                out_path, input_pcb=args.pcb,
                **fanout_fix_kwargs('bga', tracks, vias_to_add,
                                    clearance=eff_clearance,
                                    track_width=args.track_width,
                                    # #1842: a micro via's size is no statement
                                    # about the board's via minimums
                                    via_size=None if _micro_span else getattr(args, 'via_size', None),
                                    via_drill=None if _micro_span else getattr(args, 'via_drill', None),
                                    clearance_ceiling=getattr(args, 'clearance_ceiling',
                                                              None),
                                    # #1568: the copper-to-hole floor this step
                                    # HELD, lowered only to what its own copper
                                    # needs (route.py's #1493 writeback)
                                    hole_clearance=step_hole_clearance(
                                        args.pcb, out_path, eff_clearance),
                                    # #2106: the drill floor its vias were
                                    # spaced at, as the engine resolved it;
                                    # a micro via is no statement about it
                                    hole_to_hole=None if _micro_span else
                                    hole_floor_used(LAST_HOLE_TO_HOLE)))
        except Exception as _e:
            print(f"  (skipped DRC-settings fix: {_e})")
        # #581: record an ACTIVE same-net pad via clearance so later chain
        # steps keep their vias off same-net pads too.
        try:
            from protected_nets import (persist_same_net_pad_clearance,
                                        pro_path_for_board)
            if args.same_net_pad_clearance is not None \
                    and args.same_net_pad_clearance > 0:
                persist_same_net_pad_clearance(
                    pro_path_for_board(out_path), args.same_net_pad_clearance)
        except Exception as _e:
            print(f"  (skipped same-net pad clearance record: {_e})")
    # #678: the balls this fanout promised to serve by fill contact -- a later
    # route step's plane finalize defends them (pour_promise.py). Merged into
    # the project, so a chain of several fanouts accumulates every component's
    # promises. NOT gated on --no-fix-drc-settings: that flag is about the DRC
    # floor, and a promise is owed whether or not the floor was written.
    if out_path and os.path.isfile(out_path):
        try:
            from protected_nets import (consume_pour_served_pads,
                                        persist_pour_served_pads,
                                        pro_path_for_board as _ppb678)
            persist_pour_served_pads(_ppb678(out_path),
                                     consume_pour_served_pads())
        except Exception as _e:
            print(f"  (skipped pour-served ball record: {_e})")
    # DRC the written output at the routed clearance so downstream tooling can
    # detect sub-clearance grazes the escape left behind even when every ball
    # escaped (failed==0): via-over-track / via-over-pad (#130). The planner uses
    # this to retry the fanout with a smaller via / thinner track toward the fab
    # floor, so only the rows THIS step's copper takes part in count
    # (check_drc.fanout_drc_grazes). After the writeback, so it reads the net
    # classes the output project is written with (#1529), as check_drc does.
    # Best-effort: a DRC hiccup must never fail the fanout.
    drc_grazes = {}
    if out_path:
        # #1560: the escapes and vias are laid on the unlocked 2-pad C/R/FB
        # parts place_fanout_clearance moves off them (movable_passive), so
        # the grazes on the parts that step moves are disclosed apart from
        # the rest (geometry.decap_deferred_refs).
        deferred = None
        try:
            from bga_fanout.geometry import decap_deferred_refs
            deferred = decap_deferred_refs(pcb_data, out_path, args.immovable_refs)
        except Exception as _e:
            print(f"  (skipped deferred-to-decap split of drc_grazes: {_e})")
        try:
            from check_drc import fanout_drc_grazes
            drc_grazes = fanout_drc_grazes(out_path, args.clearance, input_copper,
                                           net_classes=True, deferred_refs=deferred)
        except Exception as _e:
            drc_grazes = {'error': str(_e)}
    summary = {
        'component': args.component,
        'requested': requested,
        # the lines of a crystal or a radio laid whole before the balls were led out
        'whole_lines': LAID.get(args.component, []),
        'escaped': escaped,
        'failed': len(unescaped),
        'unescaped_nets': unescaped,
        'skipped_nc': len(single_pad_net_ids(footprint, pcb_data)),
        # #1775: the vias laid below the board's own Board Setup via
        # minimums, with the project writeback off. Disclosure only.
        'board_setup_vias': list(LAST_BOARD_SETUP_VIAS),
        # #1641: each --nets pattern that selected no ball, with its reason
        'unmatched': list(LAST_FILTER_MISSES),
        'clearance': args.clearance,
        'track_width': args.track_width,
        'layers': list(args.layers) if args.layers else None,
        # grazes graded at --clearance and the written project's net classes
        # (#1529), scoped to the copper this step laid ('scope'): 'total' is
        # every such row, the via_*/pad_* keys are the fanout-relevant #130
        # classes.
        'drc_grazes': drc_grazes,
        # #1685: why the channel escape grazes its vias and what can take effect
        # ({} when via, track and clearance fit the half-pitch). Not a failure:
        # every ball escaped, and drc_grazes counts what shipped.
        'escape_budget': dict(LAST_ESCAPE_BUDGET),
        # Smallest copper clearance any step actually routed at; downstream steps
        # and check_drc grade the board at this floor.
        'min_clearance_used': eff_clearance,
        # #2106: the drill hole-to-hole floor this step's vias were spaced
        # at (None: no via site was resolved), recorded in the project
        'hole_to_hole_used': __import__('list_nets').hole_floor_used(LAST_HOLE_TO_HOLE),
        # #472: nets deliberately DEFERRED from fanout (surface-reachable,
        # direct-routed by a later step). Not failures. The route steps'
        # bare-ball zone exemption keeps them routable automatically.
        'deferred_fanout_nets': sorted(_direct_route_nets),
        # #424 D2: per-net plane-ball drop counts (gap/in_pad/existing/failed);
        # empty when the pass is off or the part has no plane balls.
        'plane_drop': dict(LAST_PLANE_DROP_REPORT),
    }
    try:                       # #653: env knobs into the machine-readable
        import env_knobs as _ek653   # summary, so a harness can detect a
        summary['env_knobs'] = _ek653.active_env_knobs()   # dirty baseline
    except Exception:          # without re-reading logs
        pass
    # #857: what this run delivered below a requested size (route.py's
    # key), when it delivered anything there.
    from fab_tiers import narrowed_summary, finish_design_rules
    _dr857 = narrowed_summary()
    if _dr857 is not None:
        summary['design_rules'] = _dr857
    if LAST_HOLE_RULES:        # #1853: an escape kept below its hole_clearance rule
        summary.setdefault('design_rules', {})['hole_rules'] = list(LAST_HOLE_RULES)
    print(f"JSON_SUMMARY: {_json.dumps(summary)}")
    return finish_design_rules(args, 0)


if __name__ == '__main__':
    exit(main())
