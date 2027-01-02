"""
Differential pair routing functions.

Routes differential pairs (P and N nets) together using centerline + offset approach.
"""
from __future__ import annotations

import contextvars as _contextvars
import env_knobs
import math
from contextlib import contextmanager as _contextmanager
from dataclasses import replace as _replace
import numpy as np
from typing import List, Optional, Tuple, Dict

from kicad_parser import PCBData, Segment, Via
from routing_config import GridRouteConfig, GridCoord, DiffPairNet, REFERENCE_GRID_STEP
from routing_utils import segment_blocked_cells_array, segment_length, build_layer_map, pos_key
from connectivity import (
    find_connected_groups, find_stub_free_ends, get_stub_direction, get_net_endpoints,
    get_stub_segments, get_stub_vias, calculate_stub_via_barrel_length
)
from obstacle_map import check_line_clearance, shipped_hole_rule
import eight_ways
from geometry_utils import simplify_path, segments_intersect_tuple
from net_queries import KICAD_DRC_EPSILON_MM, resolve_gnd_net_id, resolve_return_net_id
from net_keepouts import stamping as _nk_stamping
from via_span import via_layer_pair as _via_layer_pair, via_kind as _via_kind
# Note: Layer switching is now done upfront in route.py, not during routing

# Import Rust router
import sys
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
from progress_stages import tick
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads

try:
    from grid_router import GridObstacleMap, GridRouter, PoseGuide, PoseRouter
except ImportError:
    GridObstacleMap = None
    GridRouter = None
    PoseRouter = None


def direction_to_theta_idx(dx: float, dy: float) -> int:
    """Convert a direction vector (dx, dy) to a theta_idx (0-7) for pose-based routing."""
    if abs(dx) < 0.01 and abs(dy) < 0.01:
        return 0  # Default to East if no direction

    # Normalize
    length = math.sqrt(dx*dx + dy*dy)
    ndx = dx / length
    ndy = dy / length

    # Find the angle and map to nearest 45-degree direction
    angle = math.atan2(-ndy, ndx)  # Note: negate y because grid y increases downward
    # Convert to [0, 2*pi) range
    if angle < 0:
        angle += 2 * math.pi

    # Map angle to theta_idx (each sector is 45 degrees = pi/4)
    # Add pi/8 to center each sector around the direction
    theta_idx = int((angle + math.pi/8) / (math.pi/4)) % 8
    return theta_idx


def _footprint_pad_centroid(pcb_data: PCBData, net_id: int, x: float, y: float,
                            tolerance: float = 0.05) -> Optional[Tuple[float, float]]:
    """Find the pad of net_id at (x, y) and return the centroid of all pads on its footprint."""
    for pad in pcb_data.pads_by_net.get(net_id, []):
        if abs(pad.global_x - x) < tolerance and abs(pad.global_y - y) < tolerance:
            footprint = pcb_data.footprints.get(pad.component_ref)
            if footprint and footprint.pads:
                cx = sum(p.global_x for p in footprint.pads) / len(footprint.pads)
                cy = sum(p.global_y for p in footprint.pads) / len(footprint.pads)
                return (cx, cy)
    return None


def get_pair_end_direction(pcb_data: PCBData, p_net_id: int, n_net_id: int,
                           p_segments: List[Segment], n_segments: List[Segment],
                           p_x: float, p_y: float, n_x: float, n_y: float,
                           layer_name: str,
                           other_center: Optional[Tuple[float, float]] = None
                           ) -> Tuple[float, float, bool]:
    """
    Compute the escape direction for one end of a differential pair.

    Normally this is the average of the P and N stub directions. When both
    endpoints are bare pads (no stub segments), the stub directions are (0,0)
    and the setback machinery would degenerate to the pad-pair center, letting
    the offset P/N tracks cross the partner net's pads. In that case we
    synthesize a direction perpendicular to the P-N pad axis, pointing away
    from the owning component's pad centroid (falling back to "toward the
    other end of the route").

    Returns (dir_x, dir_y, synthesized). The direction is normalized, or (0,0)
    if no direction could be determined. synthesized is True when the direction
    came from pad geometry rather than stub segments.
    """
    p_dir = get_stub_direction(p_segments, p_x, p_y, layer_name)
    n_dir = get_stub_direction(n_segments, n_x, n_y, layer_name)

    dir_x = (p_dir[0] + n_dir[0]) / 2
    dir_y = (p_dir[1] + n_dir[1]) / 2
    dir_len = math.sqrt(dir_x * dir_x + dir_y * dir_y)
    if dir_len > 1e-6:
        dir_x, dir_y = dir_x / dir_len, dir_y / dir_len
        # get_stub_direction expects the stub FREE END; the multipoint diff-pair
        # path passes the PAD position instead, so for a pad with an escape stub
        # (e.g. a fanned-out QFN pin) it returns the direction reversed - pointing
        # INTO the component body, which backs the centerline setback into the
        # chip and the route dies on the pad field.
        #
        # Correct it ONLY when the query point IS a pad of the owning component
        # (_footprint_pad_centroid returns non-None), which is exactly the buggy
        # case. A true free-end terminal is not at a pad -> centroid is None -> no
        # orientation, so a genuine stub that legitimately doesn't point straight
        # outward is left untouched (avoids false-flipping free-end stubs).
        #
        # When the query point is a pad: orient the escape away from the
        # component's pad centroid; but if that centroid coincides with the
        # terminal center (a 2-pad component - resistor/2-pin part - whose two pads
        # ARE the pair), there is no "body" to point away from, so orient toward
        # the other terminal instead.
        centroid = (_footprint_pad_centroid(pcb_data, p_net_id, p_x, p_y) or
                    _footprint_pad_centroid(pcb_data, n_net_id, n_x, n_y))
        if centroid:
            cx, cy = (p_x + n_x) / 2, (p_y + n_y) / 2
            if math.hypot(cx - centroid[0], cy - centroid[1]) > 0.05:
                away = (cx - centroid[0], cy - centroid[1])          # away from body
            elif other_center is not None:
                away = (other_center[0] - cx, other_center[1] - cy)  # toward other end
            else:
                away = None
            if away is not None and dir_x * away[0] + dir_y * away[1] < 0:
                dir_x, dir_y = -dir_x, -dir_y
        return (dir_x, dir_y, False)

    # Bare pads (or cancelling stub directions): synthesize from pad geometry.
    axis_x, axis_y = p_x - n_x, p_y - n_y
    axis_len = math.sqrt(axis_x * axis_x + axis_y * axis_y)
    if axis_len < 1e-6:
        return (0.0, 0.0, False)
    perp_x, perp_y = -axis_y / axis_len, axis_x / axis_len

    center_x, center_y = (p_x + n_x) / 2, (p_y + n_y) / 2

    # Prefer escaping away from the owning component's body (pad centroid)
    centroid = (_footprint_pad_centroid(pcb_data, p_net_id, p_x, p_y) or
                _footprint_pad_centroid(pcb_data, n_net_id, n_x, n_y))
    if centroid:
        dot = perp_x * (center_x - centroid[0]) + perp_y * (center_y - centroid[1])
        if abs(dot) > 0.05:
            return (perp_x, perp_y, True) if dot > 0 else (-perp_x, -perp_y, True)

    # Symmetric component (e.g. 2-pad resistor): escape toward the other end
    if other_center is not None:
        dot = perp_x * (other_center[0] - center_x) + perp_y * (other_center[1] - center_y)
        if abs(dot) > 0.05:
            return (perp_x, perp_y, True) if dot > 0 else (-perp_x, -perp_y, True)

    return (perp_x, perp_y, True)


def _setback_ladder(setback, spacing_mm, pad_gap_half, config, launch_shift=0.0):
    """Candidate setback radii to scan, preferred first (issue #90).

    The old single fixed-radius search failed whole pairs whenever every
    angle on that one ring was blocked - dense terminals (0402 resistor
    rows, SOT-23s, USB-C) often have an open ring nearer or farther.

    The geometric floor is the longitudinal room the P/N connector fan
    needs to taper from the pad separation down to the pair spacing at
    <= ~45 degrees: |pad_gap/2 - spacing| plus a grid step of margin,
    never less than 2*spacing. Below that the connectors would kink.
    Above the configured setback, 1.5x and 2x are also tried - sometimes
    the neighborhood only opens up farther out.

    `launch_shift` (#1736) is how far a pad-edge launch (#165) pulled
    `setback` in from the configured one, which #166 does so the setback
    POINT stands where a centre launch would put it. Scaled off the
    pulled-in value, the 1.5x and 2x rungs cannot leave a long pad's
    neighbourhood -- 2x of a setback pulled in to 0.16 mm is 0.32 mm, short
    of where a pair stamped at its layer width clears the pads beside its
    own. Such a launch has two FAR rungs as well, where a centre launch's
    1.5x and 2x stand: half and one configured setback past `setback`.

    Returns (ladder, far): `far` holds the far rungs the ladder does not
    already have, and is tried only after the ladder has failed in every
    direction (`_find_open_positions_laddered`): tried with the ladder, a
    far launch wins over the rotated launch that routes such a pair better.
    """
    floor = max(2 * spacing_mm,
                abs(pad_gap_half - spacing_mm) + config.grid_step)
    # Pinch retry (#246): route at EXACTLY the configured setback, no expansion, so the
    # caller's chosen radius is the one actually used (the scan drives the radius itself).
    if getattr(config, 'diff_pair_setback_no_ladder', False):
        return [setback], []
    # The configured/default setback is always rung 1, even below the floor -
    # an explicit --diff-pair-centerline-setback must be honored as given.
    ladder = [setback]
    for s in (0.75 * setback, 0.5 * setback, floor, 1.5 * setback, 2 * setback):
        s = max(s, floor)
        if all(abs(s - e) > 1e-6 for e in ladder):
            ladder.append(s)
    far = []
    if launch_shift > 0:
        for s in (1.5 * setback + 0.5 * launch_shift, 2 * setback + launch_shift):
            s = max(s, floor)
            if all(abs(s - e) > 1e-6 for e in ladder + far):
                far.append(s)
    return ladder, far


def _launch_assoc_tol(config):
    """Distance within which a via/THT pad is treated as belonging to (escaping)
    a diff-pair terminal: hand- or auto-placed escape vias sit at/near the pad or
    stub tip, offset by up to ~a via radius, not grid-coincident (watchy USB_D).
    Stays below a fine pad pitch so it can't grab a neighbour terminal's via."""
    return max(config.grid_step * 1.5, config.via_size * 0.75 + config.track_width / 2)


def _endpoint_launch_layer_indices(pcb_data, net_id, x, y, config, tol=None):
    """Routing-layer indices a coupled launch may use at endpoint (x, y) of `net_id`.

    A diff-pair terminal that sits on a through-via or a through-hole pad can
    launch on ANY routing layer that copper spans, not just the stub's layer --
    the existing barrel already ties the layers together (issue #195). Returns
    the set of indices into config.layers that an existing via/THT pad of this
    net at (x, y) connects. The router uses this to retry the setback search on
    an open inner layer when the stub layer's corridor is jammed.
    """
    if tol is None:
        tol = _launch_assoc_tol(config)
    copper = getattr(pcb_data.board_info, 'copper_layers', None) or list(config.layers)
    cu_index = {name: i for i, name in enumerate(copper)}
    routing_idx = {name: i for i, name in enumerate(config.layers)}

    def _span_all():
        return {ridx for lname, ridx in routing_idx.items() if lname in cu_index}

    spanned = set()
    # Through-vias: span from their top to bottom copper layer.
    for via in pcb_data.vias:
        if via.net_id != net_id:
            continue
        if abs(via.x - x) > tol or abs(via.y - y) > tol:
            continue
        # The via's copper by its TYPE (found reviewing #1268): every layer
        # for a through via whatever its pair, the run between the ends of a
        # typed blind/micro one.
        from geometry_utils import via_on_layer
        for lname, ridx in routing_idx.items():
            if lname in cu_index and via_on_layer(via, lname):
                spanned.add(ridx)
    # PLATED through-hole pads span every copper layer, like a via barrel
    # (NPTH holes have no copper -- #328).
    from kicad_parser import pad_is_plated_through
    for pad in pcb_data.pads_by_net.get(net_id, []):
        if pad_is_plated_through(pad) and \
                abs(pad.global_x - x) <= tol and abs(pad.global_y - y) <= tol:
            spanned |= _span_all()
            break
    return spanned


def _on_its_barrel(pcb_data, net_id, point, end, config):
    """Where a launch from POINT stands on a layer the pad there has no copper on: POINT itself where that lies on the net's
    via or plated hole, else the middle of the nearest one that belongs to the terminal, whose middle is END
    (`_launch_assoc_tol`). From the end of a longer pad, which is where the pair leaves it on its own layer, a leg on another
    layer joined nothing."""
    from kicad_parser import pad_is_plated_through
    tol = _launch_assoc_tol(config)
    at = [(math.dist(b[:2], point), *b) for b in
          [(v.x, v.y, v.size / 2) for v in pcb_data.vias if v.net_id == net_id]
          + [(p.global_x, p.global_y, min(p.size_x, p.size_y) / 2) for p in pcb_data.pads_by_net.get(net_id, []) if pad_is_plated_through(p)]
          if any(max(abs(b[0] - q[0]), abs(b[1] - q[1])) <= tol for q in (point, end))]
    if not at or min(at)[0] <= min(at)[3]:
        return point
    return min(at)[1:3]


def _via_routable_layer_indices(via, layer_names, config):
    """Indices into `layer_names` of the ROUTABLE layers a via's copper
    reaches -- where a leg may arrive on it.

    By NAME and by the via's type (found reviewing #1268): this used to take
    the index range between the via's two stored layers, which is wrong twice
    over -- a through via spans every layer whatever pair it carries, and a
    full-stack run's layer_names is not in stack order (`--layers F.Cu B.Cu`
    on 4 layers is [F.Cu, B.Cu, In1.Cu, In2.Cu], so an F.Cu..B.Cu range never
    reached In1.Cu). FORBIDDEN layers take no track, so they are left out."""
    from geometry_utils import via_on_layer
    ok = set(config.routable_layers())
    return [i for i, name in enumerate(layer_names)
            if name in ok and via_on_layer(via, name)]


def _pt_seg_dist(px, py, ax, ay, bx, by):
    """Distance from point (px,py) to segment (ax,ay)-(bx,by)."""
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _terminal_escape_vias(pcb_data, p_net_id, n_net_id, p_term, n_term, config):
    """The pair's own escape/terminal vias sitting at the P/N launch terminals.

    These are excluded from the routing obstacle map (own-net), so the setback
    search is blind to them -- a per-half offset connector can then graze the
    PARTNER half's escape via (issue #165 / watchy USB_D). Returns a list of
    (x, y, size, net_id) for vias of either net within the launch-association
    tolerance of either terminal.
    """
    tol = _launch_assoc_tol(config)
    out = []
    for via in getattr(pcb_data, 'vias', None) or []:
        if via.net_id not in (p_net_id, n_net_id):
            continue
        if (math.hypot(via.x - p_term[0], via.y - p_term[1]) <= tol or
                math.hypot(via.x - n_term[0], via.y - n_term[1]) <= tol):
            # Guard size like obstacle_map does, so a 0/missing size can't shrink
            # the graze clearance and let a real partner-via graze slip through.
            out.append((via.x, via.y, via.size if via.size > 0 else config.via_size, via.net_id))
    return out


def _make_offset_connector_check(p_term, n_term, escape_vias, spacing_mm, config,
                                 p_net_id=None, n_net_id=None):
    """Build an offset_check(launch_x, launch_y, dir_x, dir_y) -> bool closure.

    For a candidate setback launch point, the P and N tracks sit at +-spacing
    perpendicular to the launch direction; each terminal runs a short connector
    to its offset launch point, one of the leg's ways (`eight_ways.ways`). This
    returns False where no two of them, P's and N's, are clear of each other on
    to the pair's own tracks, or where each of a leg's would clip the *partner*
    terminal's escape via (the obstacle map holds neither): the setback search
    passes over such a start and picks a clearing one. `turned_away` on it says
    whether it has passed over one for the pair's own legs: there is a launch
    then where it is free, and copper laid beside it may be what closes it.
    """
    # A via this close to a terminal IS that terminal's own launch via (it need
    # not sit exactly on the stub tip) -- the connector legitimately starts on
    # it, so don't count it as a graze of its own leg.
    own_tol = _launch_assoc_tol(config)
    _nets = p_net_id is not None and n_net_id is not None

    def _via_clr(leg_net, via_net, layer):
        # A leg grazing the PARTNER's via is a P/N pair, graded at the pair's
        # class value and the rule of the layer they meet on (#1134); the max
        # over the stack bounds it when the caller does not say which layer.
        # A via of the leg's OWN net keeps the flat value it was always
        # tested at (KiCad grades no clearance between them).
        if not _nets or via_net == leg_net:
            return config.clearance
        pc = config.pair_clearance(p_net_id, n_net_id, layer)
        return pc if layer is not None else config.stack_clearance(pc)

    def _leg_grazes(term, off, leg_net, layer):
        ways = eight_ways.ways(term, off)
        for vx, vy, vsize, via_net in escape_vias:
            # skip the via at this terminal (its own launch via)
            if math.hypot(vx - term[0], vy - term[1]) <= own_tol:
                continue
            need = (_via_clr(leg_net, via_net, layer)
                    + config.track_width / 2 + vsize / 2)
            if all(any(_pt_seg_dist(vx, vy, *a, *b) < need for a, b in zip(w, w[1:])) for w in ways):
                return True
        return False

    def legs_from(lx, ly, dx, dy):
        """((P's point, where its leg ends), (N's, ..)) for the start (lx, ly) towards (dx, dy), and the way the pair sets
        out from there: at the multiple of 45 degrees nearest to that"""
        turn = round(math.atan2(dy, dx) / (math.pi / 4)) * (math.pi / 4)
        dx, dy = math.cos(turn), math.sin(turn)
        px, py = -dy, dx  # perpendicular
        off_a = (lx + px * spacing_mm, ly + py * spacing_mm)
        off_b = (lx - px * spacing_mm, ly - py * spacing_mm)
        # Assign each terminal to its nearer offset launch point (the route's
        # likely polarity). Rejecting both assignments over-rejects tight-but-
        # legal launches (e.g. #195's 0.5mm-pitch escape vias), so use the
        # nearest assignment only.
        def d2(a, b):
            return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2
        if d2(p_term, off_a) + d2(n_term, off_b) <= d2(p_term, off_b) + d2(n_term, off_a):
            return ((p_term, off_a), (n_term, off_b)), (dx, dy)
        return ((p_term, off_b), (n_term, off_a)), (dx, dy)

    def legs_clear(lx, ly, dx, dy, clear):
        """Has each leg a way there whose pieces are all CLEAR(from, to)?"""
        return all(any(all(clear(a, b) for a, b in zip(w, w[1:])) for w in eight_ways.ways(*leg)) for leg in legs_from(lx, ly, dx, dy)[0])

    def check(lx, ly, dx, dy, layer=None):
        legs, (dx, dy) = legs_from(lx, ly, dx, dy)
        if _leg_grazes(*legs[0], p_net_id, layer) or _leg_grazes(*legs[1], n_net_id, layer):
            return False
        if not _nets:
            return True
        # (no nearer than the pair's clearance, or than the terminals stand)
        apart = min(_via_clr(p_net_id, n_net_id, layer) + config.track_width,
                    math.hypot(p_term[0] - n_term[0], p_term[1] - n_term[1])) - 1e-4
        on = [(off[0] + 4.0 * spacing_mm * dx, off[1] + 4.0 * spacing_mm * dy) for _term, off in legs]

        def clear(*ways):
            p, n = ([*way, o] for way, o in zip(ways, on))
            return all(_seg_seg_distance(*a, *b, *c, *d) >= apart for a, b in zip(p, p[1:]) for c, d in zip(n, n[1:]))
        if _joint_ways(*legs, *on, clear) is None:
            check.turned_away = True
            return False
        return True
    check.turned_away, check.legs_clear = False, legs_clear
    return check


def _find_open_positions_multilayer(center_x, center_y, dir_x, dir_y, layer_idx,
                                    alt_layers, setback, pad_gap_half, label,
                                    layer_names, spacing_mm, config, obstacles,
                                    connector_obstacles, coord, neighbor_stubs,
                                    offset_check=None, quiet=False, launch_shift=0.0, behind=0.0,
                                    alt_from=None):
    """_find_open_positions_laddered, but free to launch on an alternate routing
    layer reachable through the endpoint's via/THT barrel (issue #195), from
    ALT_FROM there: (x, y, setback, launch_shift, behind, offset_check).

    Tries the stub layer first and keeps it when it yields a clean (non-rotated)
    launch -- unchanged behaviour. Only when the stub layer is fully blocked or
    can launch solely by rotating sideways does it retry the alternate layers
    (e.g. an open inner layer under a chip) for a clean launch. Returns
    (candidates, used_setback, rotated, launch_layer_idx).
    """
    cands, used, rotated = _find_open_positions_laddered(
        center_x, center_y, dir_x, dir_y, layer_idx, setback, pad_gap_half,
        label, layer_names, spacing_mm, config, obstacles, connector_obstacles,
        coord, neighbor_stubs, offset_check=offset_check, quiet=quiet,
        launch_shift=launch_shift, behind=behind)
    if cands and not rotated:
        return cands, used, rotated, layer_idx

    fallback = (cands, used, rotated, layer_idx) if cands else None
    if alt_from is not None:
        center_x, center_y, setback, launch_shift, behind, offset_check = alt_from
    for alt in alt_layers:
        if alt == layer_idx:
            continue
        a_cands, a_used, a_rot = _find_open_positions_laddered(
            center_x, center_y, dir_x, dir_y, alt, setback, pad_gap_half,
            label, layer_names, spacing_mm, config, obstacles,
            connector_obstacles, coord, neighbor_stubs, offset_check=offset_check,
            quiet=quiet, launch_shift=launch_shift, behind=behind)
        if a_cands and not a_rot:
            if not quiet:
                print(f"      {label}: {layer_names[layer_idx]} corridor jammed - "
                      f"launching on {layer_names[alt]} (reachable through the endpoint via)")
            return a_cands, a_used, a_rot, alt
        if fallback is None and a_cands:
            fallback = (a_cands, a_used, a_rot, alt)

    if fallback is not None:
        return fallback
    return [], setback, False, layer_idx


def _net_name(pcb_data, net_id):
    net = (getattr(pcb_data, 'nets', None) or {}).get(net_id)
    return getattr(net, 'name', None) or f"<net {net_id}>"


def _terminal_array_context(pcb_data, x, y, tol):
    """(reference, pitch_mm, pad_count, has_interior) for the footprint whose pad
    sits at (x, y), else None.

    `has_interior` marks a true 2-D array -- the shape whose inner pads a surface
    fan cannot reach, and so the shape that needs an under-pad escape (#764).
    The pitch is a MINIMUM pad spacing (detect_bga_pitch), which reads half the
    true pitch on a staggered array -- it is reported, never acted on.
    """
    from kicad_parser import detect_bga_pitch
    for fp in (getattr(pcb_data, 'footprints', None) or {}).values():
        for pad in fp.pads:
            if abs(pad.global_x - x) > tol or abs(pad.global_y - y) > tol:
                continue
            xs = sorted({round(q.global_x, 3) for q in fp.pads})
            ys = sorted({round(q.global_y, 3) for q in fp.pads})
            interior = (len(xs) > 2 and len(ys) > 2 and any(
                xs[0] < round(q.global_x, 3) < xs[-1] and
                ys[0] < round(q.global_y, 3) < ys[-1] for q in fp.pads))
            return fp.reference, detect_bga_pitch(fp), len(fp.pads), interior
    return None


def _own_pad_reach(pcb_data, net_id, term, config):
    """Half-extent of the terminal's own pad at `term`, or 0 when the terminal is
    not a pad (a stub tip, which has no own-copper shadow to hide in)."""
    tol = _launch_assoc_tol(config)
    best = 0.0
    for pad in (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id, []):
        if abs(pad.global_x - term[0]) <= tol and abs(pad.global_y - term[1]) <= tol:
            best = max(best, max(pad.size_x, pad.size_y) / 2)
    return best


def _coupled_launch_needs_fanout(center_x, center_y, dir_x, dir_y, layer_idx,
                                 alt_layers, setback, pad_gap_half, label,
                                 layer_names, config, connector_obstacles,
                                 coord, neighbor_stubs, pcb_data, p_term, n_term,
                                 p_net_id, n_net_id):
    """Tell "there is no room here" apart from "this needs a fanout I do not build" (#764).

    Called only once the coupled sweep has failed at every rung AND every
    rotation. Re-probes the identical ladder with the pair collapsed to a SINGLE
    track: the un-inflated obstacle map (`base_obstacles`, no diff-pair extra
    clearance), no P/N offset, and no partner-via offset check. A hit means the
    copper fits and only the PAIR does not -- the terminal needs a coupled escape
    (fanout), which no setback radius can substitute for. Returns a diagnosis
    dict, or None when nothing launches here at all: that is a genuine
    no-escape-path and is left classified as one.

    This is the experiment #764's reporter ran by hand -- route.py routed all six
    nets single-ended on the board where every pair reported no-escape-path --
    done automatically on the already-failed path, so it costs nothing on a run
    that routes.
    """
    single, _, _, _ = _find_open_positions_multilayer(
        center_x, center_y, dir_x, dir_y, layer_idx, alt_layers,
        setback, pad_gap_half, label, layer_names,
        0.0,  # single track: no P/N offset from the centerline
        config, connector_obstacles, connector_obstacles, coord, neighbor_stubs,
        offset_check=None, quiet=True)
    # A launch buried inside the terminal's OWN pad is not an escape, it is the
    # pad: own-net copper is excluded from the obstacle map, so the pad's own
    # footprint always reads "free" and any dense-enough board would answer
    # "a single track fits" from the pad centre. Require a launch that has
    # actually left the pad before believing it (negative control: 0.42mm pads
    # on 0.5mm pitch, where nothing escapes at all, used to report needs-fanout).
    reach = max(_own_pad_reach(pcb_data, p_net_id, p_term, config),
                _own_pad_reach(pcb_data, n_net_id, n_term, config))
    if reach > 0:
        single = [c for c in single
                  if min(math.hypot(coord.to_float(c[0], c[1])[0] - t[0],
                                    coord.to_float(c[0], c[1])[1] - t[1])
                         for t in (p_term, n_term)) > reach]
    if not single:
        return None
    diag = {
        'endpoint': label,
        'corridor_mm': 2 * config.track_width + config.diff_pair_gap + 2 * config.clearance,
        'track_width': config.track_width,
        'diff_pair_gap': config.diff_pair_gap,
        'clearance': config.clearance,
        'launch_layer': layer_names[layer_idx],
    }
    ctx = _terminal_array_context(pcb_data, p_term[0], p_term[1],
                                  _launch_assoc_tol(config))
    if ctx:
        diag['component'], diag['pitch_mm'], diag['pad_count'], diag['interior'] = ctx
    return diag


def _format_fanout_advice(diag, pcb_data, config, p_net_name, n_net_name):
    """The user-facing #764 block: what was measured, then what to run.

    Reports the corridor arithmetic and the pitch budget with the run's OWN
    numbers substituted -- it never invents a via/track size, because the fab
    floor is not knowable from here (see the budget rule in the routing skill).
    """
    label = diag['endpoint']
    out = [f"  {label}: coupled launch needs a FANOUT, not more setback (#764)",
           f"    a single track launches at this terminal; the coupled pair does not.",
           f"    pair corridor = 2x{diag['track_width']:.3f} track + {diag['diff_pair_gap']:.3f} gap "
           f"+ 2x{diag['clearance']:.3f} clearance = {diag['corridor_mm']:.3f}mm"]
    pitch = diag.get('pitch_mm')
    if diag.get('component'):
        out.append(f"    terminal sits on {diag['component']}: {diag['pad_count']} pads, "
                   f"min pad spacing {pitch:.3f}mm"
                   f"{', interior pads present' if diag.get('interior') else ''}")
    if pitch:
        budget = config.via_size + config.track_width + 2 * config.clearance
        verdict = "BUSTS the pitch" if budget > pitch else "fits"
        out.append(f"    escape budget (via + track + 2x clearance <= pitch): "
                   f"{config.via_size:.3f} + {config.track_width:.3f} + 2x{config.clearance:.3f} "
                   f"= {budget:.3f}mm vs {pitch:.3f}mm pitch -- {verdict}")
    if abs(diag['diff_pair_gap'] - diag['clearance']) < 1e-9:
        out.append(f"    note: the P/N gap is {diag['diff_pair_gap']:.3f}mm because #441 floors it at "
                   f"--clearance. A tighter --clearance lowers BOTH, and is the")
        out.append(f"          cheapest thing to try first -- omitting --clearance takes the "
                   f"board net-class value, which is often far looser than the fab floor.")
    if diag.get('interior'):
        board = getattr(pcb_data, 'source_path', None) or '<board>.kicad_pcb'
        out += [f"    build a COUPLED escape before route_diff (P and N land on the same layer):",
                f"      python3 py_router/bga_fanout.py {board} -o fanned.kicad_pcb \\",
                f"        --component {diag.get('component', '<ref>')} --escape-method underpad "
                f"--check-for-previous \\",
                f'        --nets "{p_net_name}" "{n_net_name}" '
                f'--diff-pairs "{p_net_name}" "{n_net_name}" \\',
                f"        --track-width {config.track_width:.3f} --clearance {config.clearance:.3f} "
                f"--via-size {config.via_size:.3f} --via-drill {config.via_drill:.3f}",
                f"      (add this component's other pairs to --nets/--diff-pairs; size via/track to "
                f"the budget above if it busts)"]
    else:
        out.append(f"    this terminal is not a 2-D array -- give the pair room, or route these "
                   f"nets single-ended.")
    return "\n".join(out)


def _record_needs_fanout(diag, pcb_data, config, p_net_name, n_net_name, sink):
    """Stamp the diagnosis (with its rendered advice) on the caller's sink.

    Deliberately does NOT print. `_try_route_direction` runs several times per
    pair -- both probe directions plus the full searches -- so a terminal whose
    coupled launch fails in one attempt is routinely reached another way in the
    next. Printing here cried fanout at pairs that went on to route. The advice
    is rendered now (while the geometry is in hand) and printed by the caller
    only once the pair has actually failed.
    """
    if sink is None or sink.get('needs_fanout'):
        return
    diag['advice'] = _format_fanout_advice(diag, pcb_data, config,
                                           p_net_name, n_net_name)
    sink['needs_fanout'] = True
    sink['fanout_diag'] = diag


def _find_open_positions_laddered(center_x, center_y, dir_x, dir_y, layer_idx,
                                  setback, pad_gap_half, label, layer_names,
                                  spacing_mm, config, obstacles,
                                  connector_obstacles, coord, neighbor_stubs,
                                  offset_check=None, quiet=False, launch_shift=0.0, behind=0.0):
    """_find_open_positions over a ladder of setback radii (issue #90).

    Returns (candidates, used_setback, rotated); `rotated` is True when the
    position was only found by rotating the launch direction away from the
    escape direction (the centerline route must then wrap around the
    endpoint, like a flipped attempt). `behind`: how far (mm) the terminal's
    own pads reach back from where it launches; no launch backwards ends there.
    """
    ladder, far = _setback_ladder(setback, spacing_mm, pad_gap_half, config,
                                  launch_shift)
    # The ladder, then (#1736) a pad-edge launch's far rungs once the ladder
    # has failed in every direction
    for rungs in (ladder, far):
        for s in rungs:
            candidates = _find_open_positions(
                center_x, center_y, dir_x, dir_y, layer_idx, s, label,
                layer_names, spacing_mm, config, obstacles,
                connector_obstacles, coord, neighbor_stubs,
                quiet_failure=True, offset_check=offset_check)
            if candidates:
                if s != ladder[0] and not quiet:
                    print(f"      {label}: setback {ladder[0]:.2f}mm blocked, "
                          f"using {s:.2f}mm")
                return candidates, s, False

        # Full-sweep fallback: the angle fan only covers +-max_setback_angle
        # around the escape direction, but buried terminals (SOT-23 chains,
        # USB-C row-to-row legs) often only open sideways or backwards.
        # Re-run the ladder with the launch direction rotated 90/180/270 deg -
        # together with the fan this covers the whole circle.
        for rot_deg in (90, -90, 180):
            rot = math.radians(rot_deg)
            rdx = dir_x * math.cos(rot) - dir_y * math.sin(rot)
            rdy = dir_x * math.sin(rot) + dir_y * math.cos(rot)
            for s in rungs:
                if rot_deg == 180 and s <= behind:
                    continue
                candidates = _find_open_positions(
                    center_x, center_y, rdx, rdy, layer_idx, s, label,
                    layer_names, spacing_mm, config, obstacles,
                    connector_obstacles, coord, neighbor_stubs,
                    quiet_failure=True, offset_check=offset_check)
                if candidates:
                    if not quiet:
                        print(f"      {label}: escape direction blocked at every "
                              f"setback - launching rotated {rot_deg:+d}deg at {s:.2f}mm")
                    return candidates, s, True

    if not quiet:
        print(f"  Error: {label} - no valid position at any setback/direction "
              f"(ladder {', '.join(f'{s:.2f}' for s in ladder + far)}mm x full sweep)")
    return [], setback, False


def _find_open_positions(center_x, center_y, dir_x, dir_y, layer_idx, setback,
                         label, layer_names, spacing_mm, config, obstacles,
                         connector_obstacles, coord, neighbor_stubs,
                         quiet_failure=False, offset_check=None):
    """Find open position for setback, preferring 0° but angling away from nearby stubs if needed.

    Only angles away from 0° if the nearest unrouted stub is too close (within
    required diff pair clearance). Returns list with best candidate first.

    Each candidate is (gx, gy, dx, dy, angle_deg, dist_to_nearest_stub).
    """
    current_layer = layer_names[layer_idx]

    # Required clearance from centerline to neighboring stub
    # P/N tracks are at ±spacing_mm from centerline, need config.clearance to other stub
    # Add factor of 2 for extra margin to ensure future routes have room
    required_clearance = 2 * (spacing_mm + config.clearance)

    # Generate angles: 0, then ±max/4, ±max/2, ±3*max/4, ±max
    max_angle = config.max_setback_angle
    angles_deg = [0,
                  max_angle / 4, -max_angle / 4,
                  max_angle / 2, -max_angle / 2,
                  3 * max_angle / 4, -3 * max_angle / 4,
                  max_angle, -max_angle]

    def check_angle_valid(angle_deg):
        """Check if angle is valid (not blocked). Returns (gx, gy, dx, dy, x, y) or None."""
        angle_rad = math.radians(angle_deg)
        cos_a = math.cos(angle_rad)
        sin_a = math.sin(angle_rad)
        dx = dir_x * cos_a - dir_y * sin_a
        dy = dir_x * sin_a + dir_y * cos_a

        x = center_x + dx * setback
        y = center_y + dy * setback
        gx, gy = coord.to_grid(x, y)

        if obstacles.is_blocked(gx, gy, layer_idx):
            return None
        # The line from the terminal's middle to the start -- or, where that is
        # another pad (a connector whose P and N have one between them), the
        # two legs, which go round it
        if not check_line_clearance(connector_obstacles, center_x, center_y, x, y, layer_idx, config) and not (
                offset_check is not None and offset_check.legs_clear(
                    *coord.to_float(gx, gy), dx, dy, lambda a, b: check_line_clearance(connector_obstacles, *a, *b, layer_idx, config))):
            return None
        # Probe ahead
        probe_dist = config.grid_step * 3
        probe_x = x + dx * probe_dist
        probe_y = y + dy * probe_dist
        probe_gx, probe_gy = coord.to_grid(probe_x, probe_y)
        if obstacles.is_blocked(probe_gx, probe_gy, layer_idx):
            return None
        # Reject if a per-half offset connector from this launch would clip a
        # partner escape via (the own-net via the obstacle map excludes) -- #165,
        # or the two could not run clear of each other. The route starts on the grid.
        if offset_check is not None and not offset_check(
                *coord.to_float(gx, gy), dx, dy, layer=current_layer):
            return None
        return (gx, gy, dx, dy, x, y)

    def find_nearest_stub(x, y):
        """Find nearest same-layer stub from position (x, y). Returns (dist, stub_x, stub_y) or (inf, None, None)."""
        min_dist = float('inf')
        closest = (None, None)
        if neighbor_stubs:
            for stub_x, stub_y, stub_layer in neighbor_stubs:
                if stub_layer != current_layer:
                    continue
                dist = math.sqrt((x - stub_x)**2 + (y - stub_y)**2)
                if dist < min_dist:
                    min_dist = dist
                    closest = (stub_x, stub_y)
        return min_dist, closest[0], closest[1]

    # Check 0° first
    zero_result = check_angle_valid(0)
    if zero_result:
        gx, gy, dx, dy, x, y = zero_result
        dist, stub_x, stub_y = find_nearest_stub(x, y)

        # Collect all valid angles as fallbacks (sorted by angle magnitude)
        other_candidates = []
        for angle_deg in sorted(angles_deg, key=abs):
            if angle_deg == 0:
                continue
            result = check_angle_valid(angle_deg)
            if result:
                ax, ay, adx, ady, ax_pos, ay_pos = result
                a_dist, _, _ = find_nearest_stub(ax_pos, ay_pos)
                other_candidates.append((ax, ay, adx, ady, angle_deg, a_dist))

        if dist >= required_clearance:
            # 0° is valid and has enough clearance - use it as primary
            if config.verbose:
                if stub_x is not None:
                    print(f"      {label} 0.0°: OK (nearest stub at ({stub_x:.1f},{stub_y:.1f}) dist={dist:.2f}mm >= {required_clearance:.2f}mm)")
                else:
                    print(f"      {label} 0.0°: OK (no nearby stubs on {current_layer})")
            return [(gx, gy, dx, dy, 0.0, dist)] + other_candidates

        # 0° is valid but too close to stub - need to angle away
        if config.verbose:
            print(f"      {label} 0.0°: too close to stub at ({stub_x:.1f},{stub_y:.1f}) dist={dist:.2f}mm < {required_clearance:.2f}mm")

        # Determine which direction to angle based on stub position
        # Cross product: positive means stub is on left (+angle side)
        stub_vec_x = stub_x - center_x
        stub_vec_y = stub_y - center_y
        cross = dir_x * stub_vec_y - dir_y * stub_vec_x
        # Angle away from stub: if stub on left (cross > 0), go negative angle
        preferred_sign = -1 if cross > 0 else 1

        # Find the best angle that clears
        best_clearing_angle = None
        for cand in other_candidates:
            if cand[4] * preferred_sign > 0 and cand[5] >= required_clearance:
                best_clearing_angle = cand
                if config.verbose:
                    print(f"      {label} {cand[4]:+.1f}°: OK (cleared to {cand[5]:.2f}mm)")
                break

        if best_clearing_angle:
            # Put clearing angle first, then 0°, then others
            remaining = [c for c in other_candidates if c != best_clearing_angle]
            return [best_clearing_angle, (gx, gy, dx, dy, 0.0, dist)] + remaining
        else:
            # No angle clears - use 0° as primary anyway
            if config.verbose:
                print(f"      {label} using 0.0° (no angle clears {required_clearance:.2f}mm)")
            return [(gx, gy, dx, dy, 0.0, dist)] + other_candidates

    # 0° is blocked - find any valid angle, prefer smaller angles
    if config.verbose:
        print(f"      {label} 0.0°: blocked")

    valid_candidates = []
    for angle_deg in sorted(angles_deg, key=abs):
        if angle_deg == 0:
            continue
        result = check_angle_valid(angle_deg)
        if result:
            gx, gy, dx, dy, x, y = result
            dist, _, _ = find_nearest_stub(x, y)
            valid_candidates.append((gx, gy, dx, dy, angle_deg, dist))
            if config.verbose:
                print(f"      {label} {angle_deg:+.1f}°: OK (dist={dist:.2f}mm)")

    if not valid_candidates:
        if not quiet_failure:
            print(f"  Error: {label} - no valid position at setback={setback:.2f}mm (all angles blocked)")
        return []

    # Sort by clearance (larger better), then by angle magnitude (smaller better)
    valid_candidates.sort(key=lambda c: (c[5], -abs(c[4])), reverse=True)
    return valid_candidates


def _collect_setback_blocked_cells(center_x, center_y, dir_x, dir_y, layer_idx, setback,
                                    config, obstacles, connector_obstacles, coord):
    """Collect blocked cells at setback positions for rip-up analysis.
    Called only after _find_open_positions returns empty list.
    """
    max_angle = config.max_setback_angle
    angles_deg = [0,
                  max_angle / 4, -max_angle / 4,
                  max_angle / 2, -max_angle / 2,
                  3 * max_angle / 4, -3 * max_angle / 4,
                  max_angle, -max_angle]
    blocked = []
    step = config.grid_step / 2

    for angle_deg in angles_deg:
        angle_rad = math.radians(angle_deg)
        cos_a = math.cos(angle_rad)
        sin_a = math.sin(angle_rad)
        dx = dir_x * cos_a - dir_y * sin_a
        dy = dir_x * sin_a + dir_y * cos_a

        x = center_x + dx * setback
        y = center_y + dy * setback
        gx, gy = coord.to_grid(x, y)

        # Collect blocked setback position
        if obstacles.is_blocked(gx, gy, layer_idx):
            if (gx, gy, layer_idx) not in blocked:
                blocked.append((gx, gy, layer_idx))

        # Collect blocked cells along connector path
        length = math.sqrt((x - center_x)**2 + (y - center_y)**2)
        if length > 0:
            path_dx = (x - center_x) / length
            path_dy = (y - center_y) / length
            dist = 0.0
            while dist <= length:
                px = center_x + path_dx * dist
                py = center_y + path_dy * dist
                pgx, pgy = coord.to_grid(px, py)
                if connector_obstacles.is_blocked(pgx, pgy, layer_idx):
                    if (pgx, pgy, layer_idx) not in blocked:
                        blocked.append((pgx, pgy, layer_idx))
                dist += step

        # Also collect "probe ahead" blocked cells (3 grid cells ahead of setback)
        # This catches cases where setback and connector are clear but routing direction is blocked
        probe_dist = config.grid_step * 3
        probe_x = x + dx * probe_dist
        probe_y = y + dy * probe_dist
        probe_gx, probe_gy = coord.to_grid(probe_x, probe_y)
        if obstacles.is_blocked(probe_gx, probe_gy, layer_idx):
            if (probe_gx, probe_gy, layer_idx) not in blocked:
                blocked.append((probe_gx, probe_gy, layer_idx))

    return blocked


def _xo_natural(centerline_mm, p_sign, original_src, original_tgt,
                forced_source_dir, forced_target_dir, crossings=()):
    """What a rejected route found, for the polarity ladder's crossover rung
    (diff_pair_crossover.try_crossover): its simplified centreline in mm with
    layer indices, in ROUTE order, the endpoint tuples it ran between in that
    order, the physical-end directions forced at those ends, P's side at its
    start, and the end its legs crossed at ('src' / 'tgt' in route order;
    None where they did not cross, or crossed at both). The route runs from
    whichever original end its first point is nearer, so the ends are matched
    to it by distance, not assumed.

    `crossings` are the points where the lay's P and N cross. The lay keeps
    one hand from end to end, so where it crosses is the end that needs the
    other hand: the end whose hand the route started from was misread when
    that is its own start."""
    if not centerline_mm or len(centerline_mm) < 2:
        return None
    x0, y0 = centerline_mm[0][0], centerline_mm[0][1]

    def mid(ep):
        return ((ep[5] + ep[7]) / 2, (ep[6] + ep[8]) / 2)

    def d(ep, q=(x0, y0)):
        m = mid(ep)
        return math.hypot(m[0] - q[0], m[1] - q[1])
    if d(original_src) <= d(original_tgt):
        src_ep, tgt_ep, src_dir, tgt_dir = original_src, original_tgt, forced_source_dir, forced_target_dir
    else:
        src_ep, tgt_ep, src_dir, tgt_dir = original_tgt, original_src, forced_target_dir, forced_source_dir
    ends = {'src' if d(src_ep, q) <= d(tgt_ep, q) else 'tgt' for q in crossings}
    return {'centerline': [(float(x), float(y), int(L)) for x, y, L in centerline_mm],
            'p_sign': int(p_sign), 'src_ep': src_ep, 'tgt_ep': tgt_ep,
            'src_forced': src_dir, 'tgt_forced': tgt_dir,
            'crossed_end': ends.pop() if len(ends) == 1 else None}


def _crossover_for_crossing_lay(pcb_data, diff_pair, config, obstacles, base_obstacles,
                                unrouted_stubs, natural, spent_iterations):
    """The polarity crossover (#1055) for a lay refused because its legs CROSS
    -- each other, or the pair's own copper already on the board (a stub, a
    swap stub's via) -- when the detector saw no mismatch. The detector reads
    a hand from the cross product at an end, and at two pads stacked in line
    with the route that reading is noise, so a pair whose two ends need
    opposite hands can reach no rung of the ladder. The crossing is the
    evidence the detector lacks; the crossover is the rung that answers it.

    Only in the crossover's second search (`diff_pair_crossover.second_search`:
    a pair the hybrid escape left uncoupled, tried again at the end of the
    run); everywhere else the refusal stands as it always has. A success
    result, or None (the caller's refusal stands)."""
    from diff_pair_crossover import try_crossover, second_search_on
    if not natural or not second_search_on():
        return None
    print("  The lay's legs cross: trying a crossover (the pair's ends need opposite hands)")
    xo = try_crossover(pcb_data, diff_pair, config, obstacles, base_obstacles,
                       unrouted_stubs, natural, route_diff_pair_with_obstacles)
    if xo is not None:
        xo['iterations'] = spent_iterations + xo.get('iterations', 0)
    return xo


def _detect_polarity(simplified_path, coord,
                     p_src_x, p_src_y, n_src_x, n_src_y,
                     p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y,
                     config):
    """
    Detect which side of the centerline P should be on and whether polarity swap is needed.

    Detection only - whether the mismatch is resolved by a pad swap, an
    opposite-side connector flip, or a skip is decided by the caller.

    Args:
        simplified_path: List of (gx, gy, layer) representing simplified centerline
        coord: GridCoord for coordinate conversion
        p_src_x, p_src_y: P source position in mm
        n_src_x, n_src_y: N source position in mm
        p_tgt_x, p_tgt_y: P target position in mm
        n_tgt_x, n_tgt_y: N target position in mm
        config: Routing config

    Returns:
        (p_sign, polarity_swap_needed, has_layer_change)
        - p_sign: +1 or -1, which perpendicular side P should be offset to
        - polarity_swap_needed: True if source and target polarities differ
        - has_layer_change: True if path has vias (layer changes)
    """
    # Determine which side of the centerline P is on
    # Use the first segment direction of the simplified path
    if len(simplified_path) >= 2:
        first_gx, first_gy, _ = simplified_path[0]
        second_gx, second_gy, _ = simplified_path[1]
        first_x, first_y = coord.to_float(first_gx, first_gy)
        second_x, second_y = coord.to_float(second_gx, second_gy)
        path_dir_x = second_x - first_x
        path_dir_y = second_y - first_y
    else:
        path_dir_x, path_dir_y = 1.0, 0.0

    # Vector from source midpoint to P source position
    src_midpoint_x = (p_src_x + n_src_x) / 2
    src_midpoint_y = (p_src_y + n_src_y) / 2
    to_p_dx = p_src_x - src_midpoint_x
    to_p_dy = p_src_y - src_midpoint_y

    # Cross product: determines which side of the path direction P is on at source
    src_cross = path_dir_x * to_p_dy - path_dir_y * to_p_dx
    src_p_sign = +1 if src_cross >= 0 else -1

    # Calculate target polarity using path direction at target end
    # Path arrives at target, so use negative of last segment direction
    if len(simplified_path) >= 2:
        last_gx1, last_gy1, _ = simplified_path[-2]
        last_gx2, last_gy2, _ = simplified_path[-1]
        last_cx1, last_cy1 = coord.to_float(last_gx1, last_gy1)
        last_cx2, last_cy2 = coord.to_float(last_gx2, last_gy2)
        last_len = math.sqrt((last_cx2 - last_cx1)**2 + (last_cy2 - last_cy1)**2)
        if last_len > 0.001:
            tgt_path_dir_x = (last_cx2 - last_cx1) / last_len
            tgt_path_dir_y = (last_cy2 - last_cy1) / last_len
        else:
            tgt_path_dir_x, tgt_path_dir_y = path_dir_x, path_dir_y
    else:
        tgt_path_dir_x, tgt_path_dir_y = path_dir_x, path_dir_y

    # Vector from target midpoint to P target position
    tgt_midpoint_x = (p_tgt_x + n_tgt_x) / 2
    tgt_midpoint_y = (p_tgt_y + n_tgt_y) / 2
    tgt_to_p_dx = p_tgt_x - tgt_midpoint_x
    tgt_to_p_dy = p_tgt_y - tgt_midpoint_y

    # Cross product: determines which side of the path direction P is on at target
    tgt_cross = tgt_path_dir_x * tgt_to_p_dy - tgt_path_dir_y * tgt_to_p_dx
    tgt_p_sign = +1 if tgt_cross >= 0 else -1

    # Check if polarity differs between source and target
    polarity_swap_needed = (src_p_sign != tgt_p_sign)

    # Check if path has layer changes (vias)
    has_layer_change = False
    for i in range(len(simplified_path) - 1):
        if simplified_path[i][2] != simplified_path[i + 1][2]:
            has_layer_change = True
            break

    # Always use source polarity
    p_sign = src_p_sign

    return p_sign, polarity_swap_needed, has_layer_change


# -- every piece of a leg at a multiple of 45 degrees -------------------------
#
# The pose router's path and its offsets run at multiples of 45 degrees. What
# joins them to a terminal or to a via is planned as one or two such pieces
# (eight_ways), for both legs together, against each other and all that stands.

_TAN = math.tan(math.radians(22.5))

#: (mm) A shorter piece is dropped when a route is laid and the shorter track
#: beside it moved onto the other (`add_route_to_pcb_data`), which would tilt it.
_PIECE = 0.01


def _turn(a, b, c):
    """The turn at B on the way A, B, C in eighths of a circle, 0 to 4 (back)."""
    u, v = (b[0] - a[0], b[1] - a[1]), (c[0] - b[0], c[1] - b[1])
    if math.hypot(*u) < 1e-6 or math.hypot(*v) < 1e-6:
        return 0
    return int(round(math.degrees(abs(math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]))) / 45.0))


def _joint_ways(p_ends, n_ends, p_on, n_on, clear):
    """The ways of the two legs at one end of a pair, planned together: P's from
    P_ENDS[0] to P_ENDS[1] and N's likewise, each going on to the points P_ON /
    N_ON (none: it ends there). The softest corners first (a turn of 90 degrees
    or more costs more than any number of 45s), the first for which
    CLEAR(p_way, n_way) holds; None where none does. A way that turns within
    _PIECE of where it starts starts at the turn: two ends that near are joined."""
    price = (0, 1, 10, 100, 1000)

    def of(ends, on):
        out = []
        for w in eight_ways.ways(*ends):
            if len(w) > 2 and math.dist(w[1], w[2]) <= _PIECE:
                continue                # (the other way has that piece where it starts)
            w = w[1:] if len(w) > 2 and math.dist(w[0], w[1]) <= _PIECE else w
            q = w + ([on[:2]] if on is not None else [])
            out.append((sum(price[_turn(*q[k:k + 3])] for k in range(len(q) - 2)), w))
        return out
    pairs = sorted(((cp + cn, i, wp, wn) for i, (cp, wp, cn, wn) in enumerate(
        (*p, *n) for p in of(p_ends, p_on) for n in of(n_ends, n_on))), key=lambda t: t[:2])
    return next(((wp, wn) for _c, _i, wp, wn in pairs if clear(wp, wn)), None)


def _jogs(far, beside, d):
    """The corners two legs side by side take from their lanes to where they run
    BESIDE a pair of vias: a lane shifted sideways there by the same amount goes
    over at 45 degrees, just before, each leg's corners as far along as keeps
    the two as near each other as they were. FAR: the last corner of each lane
    before it (None: none), BESIDE: (P's, N's point), D: the direction they
    come in. [[] or [two corners] a leg]; a lane too short for it goes over
    from its last corner on (one)."""
    if None in far:
        return [], []
    side = (-d[1], d[0])
    at = [((b[0] - f[0]) * side[0] + (b[1] - f[1]) * side[1], (b[0] - f[0]) * d[0] + (b[1] - f[1]) * d[1]) for f, b in zip(far, beside)]
    shift = (at[0][0] + at[1][0]) / 2.0
    if max(abs(x) for x, _l in at) <= 1e-4:
        return [], []
    # (the leg on the side they go to turns first: by the tangent of half the turn, from the middle between them)
    apart = ((beside[0][0] - beside[1][0]) * side[0] + (beside[0][1] - beside[1][1]) * side[1]) / 2.0
    out = []
    for f, b, (x, length), lane in zip(far, beside, at, (apart, -apart)):
        back = abs(apart) * _TAN + lane * _TAN * (1.0 if shift > 0 else -1.0)      # (from the point beside the vias to the second corner)
        if abs(x) <= 1e-4:
            out.append([])
        elif length < back + abs(x) + 1e-6:
            w = eight_ways.ways(f, b)
            out.append(list(w[-1][1:-1]))
        else:
            second = (b[0] - d[0] * back, b[1] - d[1] * back)
            first = (second[0] - d[0] * abs(x) - side[0] * x, second[1] - d[1] * abs(x) - side[1] * x)
            out.append([first, second])
    return out


def _leg_width(config, net_id, layer_name):
    """The width a member is drawn at off the coupled run: the call's track
    width, to match the stub it starts on, or the layer's own where the board
    sizes the pair layer by layer (#1936); inside the window a rule of the
    board sets the net on that layer."""
    return config.drawn_width(net_id, layer_name,
                              config.get_track_width(layer_name) if config.legs_at_layer_width
                              else config.track_width)


def _way_segments(way, net_id, layer_name, width):
    return [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=width, layer=layer_name, net_id=net_id)
            for a, b in zip(way, way[1:]) if abs(a[0] - b[0]) > 1e-6 or abs(a[1] - b[1]) > 1e-6]


def _end_ways(p_term, n_term, p_path, n_path, layer_names, config, pcb_data, p_net_id, n_net_id):
    """The ways from the two terminals of a pair to its legs' own tracks, at one
    end: (P's, N's), each from the terminal on. P_PATH / N_PATH: the legs'
    points from that end on. Clear: P against N, over the ways and the legs'
    first edges, and both against every other net's copper as check_drc grades
    it (`_connector_grazes_foreign_copper`; PCB_DATA None: not asked). Where no
    choice of ways is clear the checks on the finished legs refuse the route,
    and the caller takes out the net it names or tries another start: it gets
    the softest whose legs are clear of each other, which names the net that
    stands in the way, else the softest."""
    layer = layer_names[p_path[0][2]]
    on = [next((q for q in path[1:] if q[2] == path[0][2] and math.hypot(q[0] - path[0][0], q[1] - path[0][1]) > 1e-6), None)
          for path in (p_path, n_path)]
    firsts = [path[0][:2] for path in (p_path, n_path)]
    w = max(_leg_width(config, n, layer) for n in (p_net_id, n_net_id))
    need = config.pair_clearance(p_net_id, n_net_id, layer)

    def clear(wp, wn, others=True):
        P, N = _way_segments(wp, p_net_id, layer, w), _way_segments(wn, n_net_id, layer, w)
        P_, N_ = (its + ([] if o is None else _way_segments([f, o[:2]], n, layer, w))
                  for its, f, o, n in ((P, firsts[0], on[0], p_net_id), (N, firsts[1], on[1], n_net_id)))
        if any(_seg_to_seglist_min_edge(s.start_x, s.start_y, s.end_x, s.end_y, w, layer, N_) < need - 1e-4 for s in P_):
            return False
        return not others or pcb_data is None or not _connector_grazes_foreign_copper(P + N, pcb_data, p_net_id, n_net_id, config)
    ends = (p_term, firsts[0]), (n_term, firsts[1])
    return next(filter(None, (_joint_ways(*ends, *on, ok) for ok in (
        clear, lambda wp, wn: clear(wp, wn, others=False), lambda *_w: True))))


def _pair_ends(p_start, n_start, p_end, n_end, p_path, n_path, layer_names, config, pcb_data, p_net_id, n_net_id):
    """((P's, N's way at the start), (theirs at the end)) (`_end_ways`)."""
    return tuple(_end_ways(p, n, pp, np_, layer_names, config, pcb_data, p_net_id, n_net_id)
                 for p, n, pp, np_ in ((p_start, n_start, p_path, n_path), (p_end, n_end, p_path[::-1], n_path[::-1])))


def _routing_copper_layers(pcb_data, config) -> List[str]:
    """Copper layer names for check_drc's pad/via layer-wildcard expansion: the
    board's copper segment layers unioned with the configured routing layers."""
    layers = {s.layer for s in pcb_data.segments if s.layer.endswith('.Cu')}
    layers.update(config.layers)
    return list(layers)


def _rect_ray_exit(hx: float, hy: float, dx: float, dy: float) -> float:
    """Distance from an axis-aligned rectangle's center to its boundary along the
    unit direction (dx, dy). hx, hy are the half-extents."""
    tx = hx / abs(dx) if abs(dx) > 1e-9 else float('inf')
    ty = hy / abs(dy) if abs(dy) > 1e-9 else float('inf')
    return min(tx, ty)


def _ellipse_ray_exit(a: float, b: float, dx: float, dy: float) -> float:
    """Distance from an ellipse center (semi-axes a, b) to its boundary along the
    unit direction (dx, dy). For a circle (a == b) this is just the radius."""
    denom = (dx / a) ** 2 + (dy / b) ** 2 if a > 1e-9 and b > 1e-9 else 0.0
    return 1.0 / math.sqrt(denom) if denom > 1e-12 else float('inf')


def _pad_edge_launch(pcb_data, net_id, cx, cy, route_x, route_y, config, tol=0.05):
    """Issue #165 (tier-2 root-cause 2): move a bare-pad connector launch point
    from the pad CENTER to the pad edge facing the route, so the connector leaves
    the pad toward the route instead of cutting back across the (long) pad field
    - e.g. a 1.45mm USB-C pad whose center-launched connector grazes a neighbour.

    Only fires when (cx, cy) actually sits on a pad of net_id (a bare-pad
    endpoint - its coords ARE the pad center); a stub-tip launch point is away
    from any pad center, so no pad is found and the launch is left untouched
    (the connector must stay attached to the existing stub). Returns
    (x, y, shift): the shifted launch point (clamped to stay inside the pad copper
    and never past the route start) and how far along the route direction it
    moved (0.0 when no pad / no move) -- the caller subtracts that from the
    centerline setback so the setback point stays put instead of being pushed
    past the pad into a downstream blockage (issue #166).
    """
    pad, best = None, tol
    for p in pcb_data.pads_by_net.get(net_id, []):
        d = math.hypot(p.global_x - cx, p.global_y - cy)
        if d <= best:
            best, pad = d, p
    if pad is None:
        return cx, cy, 0.0

    dx, dy = route_x - cx, route_y - cy
    norm = math.hypot(dx, dy)
    if norm < 1e-6:
        return cx, cy, 0.0
    dx, dy = dx / norm, dy / norm

    # Rotate the direction into the pad's local frame for diagonal pads, matching
    # check_drc's R(-rect_rotation) convention, so the axis-aligned exit applies.
    ldx, ldy = dx, dy
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        cr, sr = math.cos(rad), math.sin(rad)
        ldx, ldy = dx * cr + dy * sr, -dx * sr + dy * cr

    # Round pads use the ellipse boundary so the launch stays on copper (the rect
    # bounding box would put it in a corner outside a circle/oval).
    if pad.shape in ('circle', 'oval'):
        reach = _ellipse_ray_exit(pad.size_x / 2, pad.size_y / 2, ldx, ldy)
    else:
        reach = _rect_ray_exit(pad.size_x / 2, pad.size_y / 2, ldx, ldy)
    if not math.isfinite(reach) or reach <= 0:
        return cx, cy, 0.0
    # A pad without rings on the layers it does not use (KiCad's unconnected-layer
    # mode) is its hole alone there: a leg that ends between the hole and the
    # ring's edge joins nothing, so it launches from inside the hole.
    from connectivity import copper_reaches_pad_hole, pad_unflashed_layers
    if pad_unflashed_layers(pad, config.layers):
        reach = max((d for d in (reach * k / 40 for k in range(41))
                     if copper_reaches_pad_hole(cx + dx * d, cy + dy * d, 0.0, pad)), default=0.0)
        if reach <= 0:
            return cx, cy, 0.0

    # Stay just inside the pad edge so the track endpoint lands on pad copper,
    # and never launch past the route's first point (very short connectors).
    margin = min(config.track_width / 2, reach * 0.25)
    shift = min(reach - margin, max(0.0, norm - config.track_width / 2))
    if shift <= 1e-6:
        return cx, cy, 0.0
    return cx + dx * shift, cy + dy * shift, shift


def pads_reach(pcb_data, net_ids, points, direction, config) -> float:
    """How far (mm) from the middle of a pair's two pads towards DIRECTION the pair sets out: to the end of the pads there
    (`_pad_edge_launch`), 0 from the end of a stub. NET_IDS and POINTS: P's and N's."""
    dx, dy = direction
    return max(_pad_edge_launch(pcb_data, n, x, y, x + 10.0 * dx, y + 10.0 * dy, config)[2] for n, (x, y) in zip(net_ids, points))


def _own_hole_floor(config, net_a, net_b):
    """The ring-to-copper distance the board's copper-to-hole rules ask between
    a new via of one of these nets and the other's track or new via (0.0
    without one). The maps hold a route off other nets' holes, but the copper
    one route lays (P, N and their GND vias) is in no map while it is placed,
    so its own spacing has to keep it."""
    hole = config.hole_rules.new_via_pair_value(net_a, net_b) if config.hole_rules is not None else None
    return 0.0 if hole is None else max(0.0, hole - (config.via_size - config.via_drill) / 2)


def _own_via_clearance(config, net_a, net_b, layer=None):
    """`pair_clearance` of a route's own via on LAYER (None: the stack), or
    `_own_hole_floor` where that is more."""
    return max(config.pair_clearance(net_a, net_b, layer, kind='layer' if layer else 'stack'),
               _own_hole_floor(config, net_a, net_b))


def _min_via_center_distance(config, net_a=None, net_b=None):
    """Minimum centre-to-centre distance between two via drills (#491).

    Two INDEPENDENT rules bind here and the code used only the first:
      copper: via_size + clearance
      drill : drill/2 + drill/2 + hole_to_hole  ==  via_drill + hole_to_hole
    On lvds_rx1_10 (0.3 via / 0.2 drill / 0.09 clearance, board
    min_hole_to_hole 0.3) the copper rule asks 0.39mm and the drill rule 0.5mm,
    so a pair placed to the copper rule ships 0.088mm inside the fab's drill
    spacing -- legal copper, unmanufacturable holes. The router READ the board
    constraint correctly and then never applied it to via placement.

    The rule itself now lives in `fab_tiers.min_via_center_distance`, so the
    placement escape ledger can price a via slot by the SAME arithmetic without
    importing this module (which drags in grid_router, numpy and the parser).
    This stays as the config-shaped adapter its three callers already use.

    The copper rule's clearance is the one check_drc grades the two vias' nets
    at (#1218): ``pair_clearance(net_a, net_b, kind='stack')``, since two
    through vias meet on every layer. A pair in a 0.25 class over a 0.13
    Default placed its P/N vias 0.58 apart (0.45 + 0.13) where the class asks
    0.70. With no nets given it is the run's base clearance.
    """
    from fab_tiers import min_via_center_distance
    clr = (_own_via_clearance(config, net_a, net_b)
           if net_a is not None and net_b is not None else config.clearance)
    return min_via_center_distance(
        config.via_size, clr, config.via_drill,
        getattr(config, 'hole_to_hole_clearance', 0.0))


def _pair_via_offset(config, spacing_mm, p_net=None, n_net=None):
    """Perpendicular offset of each P/N transition via from the centerline.

    Shared by the via placer and the companion-GND placer so the two cannot
    drift: the GND placer previously measured its gap from `spacing_mm`, which
    is NOT where the vias land (0.100 assumed vs 0.206 actual), and so
    under-estimated its own clearance by exactly the overlap it shipped.

    Both terms price P against N (#1218): the via-to-via distance and the
    via-to-partner-track offset, at ``pair_clearance(p_net, n_net,
    kind='stack')`` -- a via meets the partner's track on whichever layer it
    runs. With no nets given they are the run's base clearance.
    """
    max_track_width = config.get_max_track_width()
    pn_clr = (_own_via_clearance(config, p_net, n_net)
              if p_net is not None and n_net is not None else config.clearance)
    track_via_clearance = (pn_clr + max_track_width / 2
                           + config.via_size / 2) * config.routing_clearance_margin
    return max(spacing_mm, _min_via_center_distance(config, p_net, n_net) / 2.0,
               track_via_clearance - spacing_mm,
               _layer_track_via_offset(config, pn_clr))


def _layer_track_via_offset(config, pn_clr):
    """Smallest P/N via offset at which every routable layer's tracks clear the
    partner via when each layer runs at its own pitch (layer_pair_spacing).

    _process_via_positions sets the tracks on a layer at that layer's
    half-pitch (w + gap) / 2 and clears the partner via at pn_clr + w/2 +
    via/2 on that layer, so the via must sit the difference off the
    centerline. The scalar term above prices the widest layer at the call's
    pitch, which covers this unless every layer is narrower than the call's
    track width. 0 with no per-layer widths."""
    if not getattr(config, 'layer_widths', None):
        return 0.0
    costs = config.get_layer_costs()
    gaps = getattr(config, 'pair_layer_gaps', None) or {}
    need = 0.0
    for i, name in enumerate(config.layers):
        if i < len(costs) and costs[i] < 0:
            continue                        # forbidden: carries no track
        w = config.get_track_width(name)
        need = max(need, (pn_clr + w / 2 + config.via_size / 2)
                   * config.routing_clearance_margin
                   - (w + gaps.get(name, config.diff_pair_gap)) / 2)
    return need


def _gnd_via_offsets(config, spacing_mm, gnd_net_id, pair_net_ids):
    """(perpendicular, along-heading, clearance) of a companion GND via, in mm.

    Perpendicular to the centerline: the pair's outer track edge + clearance +
    via radius. Along the heading: one via + clearance from the P/N via. The
    clearance is the one check_drc grades GND against the pair at (#1207):
    `pair_clearance`, so a 90-ohm class at 0.2 over a 0.13 Default holds the
    via 0.2 off the pair -- at the base it put 12 GND vias inside it. A through
    via meets the pair on every layer, hence 'stack'. Shared by the placer and
    the router's reservation so the two cannot drift.
    """
    gnd_pair_clr = max(_own_via_clearance(config, gnd_net_id, n)
                       for n in pair_net_ids)
    max_track_width = config.get_max_track_width()
    return (spacing_mm + max_track_width / 2 + gnd_pair_clr + config.via_size / 2,
            config.via_size + gnd_pair_clr, gnd_pair_clr)


# Furthest a companion GND via is moved off a candidate site to clear the
# pair's tracks as drawn. The planned site is where the router checked it
# against foreign copper; a longer move is re-checked here instead.
_GND_SETTLE_MAX_MM = 0.25
# Moves the settle may take inside that distance. A track at 45 degrees to
# the move closes only sin(45) of each step, so the shortfall falls ~3.4x a
# step: the 0.051 mm a 45-degree turn of the pair leaves needs FOUR moves
# and a fifth look to see it cleared.
_GND_SETTLE_MOVES = 8


def _gnd_via_pair_shortfall(x, y, config, gnd_net_id, pair_segs, pair_vias=(),
                            board_copper=()):
    """How far a GND via at (x, y) sits inside the clearance of the pair's
    own copper, in mm (<= 0 when it clears all of it), and the item.

    `pair_segs` / `pair_vias`: the copper this route lays (not on the board
    yet); `board_copper`: the pair's copper already on the board (stubs,
    earlier vias, pads), as ('seg'|'via'|'pad', item). Each item is priced
    at the value check_drc grades the GND via against it: `pair_clearance`
    on a track's layer, the stack against a via (a through via meets it on
    every layer), `pad_pair_clearance` to the pad's copper as check_drc
    measures it (`point_to_pad_distance`: round, rounded and custom pads
    are not their bounding rectangle)."""
    from geometry_utils import point_to_segment_distance_seg
    r = config.via_size / 2
    worst, what = 0.0, None

    def _note(need, have, item):
        nonlocal worst, what
        if need - have > worst or what is None:
            worst, what = need - have, item

    for seg in pair_segs:
        _note(r + seg.width / 2 + _own_via_clearance(config, gnd_net_id, seg.net_id, seg.layer),
              point_to_segment_distance_seg(x, y, seg), seg)
    for v in pair_vias:
        _note(r + v.size / 2 + _own_via_clearance(config, gnd_net_id, v.net_id),
              math.hypot(v.x - x, v.y - y), v)
    if board_copper:
        from check_drc import point_to_pad_distance
        for kind, item in board_copper:
            if kind == 'seg':
                _note(r + item.width / 2
                      + _own_via_clearance(config, gnd_net_id, item.net_id, item.layer),
                      point_to_segment_distance_seg(x, y, item), item)
            elif kind == 'via':
                _note(r + item.size / 2
                      + config.pair_clearance(gnd_net_id, item.net_id, kind='stack'),
                      math.hypot(item.x - x, item.y - y), item)
            else:
                _note(r + config.pad_pair_clearance(item, gnd_net_id),
                      point_to_pad_distance(x, y, item), item)
    return worst, what


def _gnd_vias_clear(config, gnd_net_id, pair_segs, pair_vias=(), board_copper=()):
    """`_gnd_via_pair_shortfall` of many sites at once: a function of their x and their y, arrays, that gives the numbers of those
    that clear the pair's own copper"""
    r = config.via_size / 2
    segs = [*pair_segs, *(i for kind, i in board_copper if kind == 'seg')]
    vias = [(v, _own_via_clearance(config, gnd_net_id, v.net_id)) for v in pair_vias]
    vias += [(v, config.pair_clearance(gnd_net_id, v.net_id, kind='stack')) for kind, v in board_copper if kind == 'via']
    pads = [('pad', i) for kind, i in board_copper if kind == 'pad']
    # (a via as a track from its middle to its middle)
    lines = np.array([(s.start_x, s.start_y, s.end_x, s.end_y, r + s.width / 2 + _own_via_clearance(config, gnd_net_id, s.net_id, s.layer)) for s in segs]
                     + [(v.x, v.y, v.x, v.y, r + v.size / 2 + need) for v, need in vias], dtype=float).reshape(-1, 5)
    x1, y1, need = lines[:, 0], lines[:, 1], lines[:, 4]
    dx, dy = lines[:, 2] - x1, lines[:, 3] - y1
    square = dx * dx + dy * dy
    dot = square < 1e-10
    dx, dy, square = np.where(dot, 0.0, dx), np.where(dot, 0.0, dy), np.where(dot, 1.0, square)

    def clear(x, y):
        px, py = x[:, None], y[:, None]
        t = np.clip(((px - x1) * dx + (py - y1) * dy) / square, 0.0, 1.0)
        far = np.sqrt((px - (x1 + t * dx)) ** 2 + (py - (y1 + t * dy)) ** 2)
        return [i for i in np.nonzero((need - far <= 1e-6).all(axis=1))[0].tolist()
                if not pads or _gnd_via_pair_shortfall(float(x[i]), float(y[i]), config, gnd_net_id, (), (), pads)[0] <= 1e-6]
    return clear


def _settle_gnd_via(x, y, ux, uy, pair_segs, config, gnd_net_id, pcb_data,
                    pair_net_ids, pair_vias=(), board_copper=()):
    """Move a companion GND via outward along (ux, uy) until it clears the
    pair's own copper AS DRAWN (#1207). Returns the site, or None when no
    site within `_GND_SETTLE_MAX_MM` clears it.

    The offsets are measured from the grid centerline, but the tracks follow
    the smoothed float path, which can sit tens of microns off it beside the
    via (measured 0.035 mm on a converging exit), and the pair may turn
    toward the via right after it (see `_create_gnd_vias`). The pair's own
    copper is `_gnd_via_pair_shortfall`'s. The site must also clear every
    other net's copper (`via_barrel_clear_of_foreign_copper`), or it is
    refused: the router checked the planned one on its grid alone, up to half a
    step beside the place the via stands at, and vias shipped 0.014 mm inside
    the clearance of another part's pad.

    Before this returned None the planned site came back whenever the settle
    failed, and was placed: one board shipped 5 GND vias up to 0.050 mm
    into their own pair's tracks (9 check_drc / KiCad clearance items).
    The position after the LAST move was never looked at either, so a site
    the fourth move had cleared was thrown away for the grazing one.
    """
    moved = 0.0
    for i in range(_GND_SETTLE_MOVES + 1):
        deficit, _item = _gnd_via_pair_shortfall(x, y, config, gnd_net_id, pair_segs,
                                                 pair_vias, board_copper)
        if deficit <= 1e-6:
            break
        if i == _GND_SETTLE_MOVES:
            return None
        step = deficit + 1e-3
        x, y, moved = x + ux * step, y + uy * step, moved + step
        if moved > _GND_SETTLE_MAX_MM:
            return None
    if pcb_data is not None:
        from stub_layer_switching import via_barrel_clear_of_foreign_copper
        ok, _why = via_barrel_clear_of_foreign_copper(
            x, y, gnd_net_id, _board_window(pcb_data, [(x, y)], 2.0), config,
            {n for n in pair_net_ids if n is not None})
        if not ok:
            return None
    return x, y


# Last resort before a companion GND via is dropped: rings 0.05 mm apart out
# to _GND_SETTLE_MAX_MM round the planned site and its mirror, 16 bearings
# each. On an Ethernet pair, neither the outward move nor the mirror
# cleared, and a site 0.10 mm off the planned one -- nearer the signal via --
# did.
_GND_RING_STEP_MM = 0.025
_GND_RING_BEARINGS = 64


def _board_window(pcb_data, centres, reach):
    """pcb_data restricted to copper within `reach` of any of `centres`
    (by bounding box), for repeated point checks near them."""
    from types import SimpleNamespace
    xs = [c[0] for c in centres]
    ys = [c[1] for c in centres]
    x0, x1, y0, y1 = min(xs) - reach, max(xs) + reach, min(ys) - reach, max(ys) + reach
    segs = [s for s in pcb_data.segments
            if max(s.start_x, s.end_x) >= x0 and min(s.start_x, s.end_x) <= x1
            and max(s.start_y, s.end_y) >= y0 and min(s.start_y, s.end_y) <= y1]
    vias = [v for v in pcb_data.vias if x0 <= v.x <= x1 and y0 <= v.y <= y1]
    return SimpleNamespace(segments=segs, vias=vias, nets=pcb_data.nets,
                           pads_by_net=getattr(pcb_data, 'pads_by_net', {}),
                           # the keep-out rule areas the via checks honour,
                           # and the holes of the parts, for a hole_clearance rule
                           board_info=getattr(pcb_data, 'board_info', None),
                           footprints=getattr(pcb_data, 'footprints', None) or {})


def _gnd_via_ring_site(centres, anchor, config, gnd_net_id, pcb_data,
                       pair_net_ids, pair_segs, pair_vias, board_copper):
    """The clear site nearest `anchor` (the signal via the GND via serves)
    on the first ring round `centres` that has one, or None.

    Clear: `_gnd_via_pair_shortfall` <= 0 and every other net's copper
    clear (`via_barrel_clear_of_foreign_copper`, priced only for the
    candidates the pair leaves, nearest the anchor first, on the board
    windowed to the rings -- pads keep their own window)."""
    from stub_layer_switching import via_barrel_clear_of_foreign_copper
    exclude = {n for n in pair_net_ids if n is not None}
    if pcb_data is not None:
        pcb_data = _board_window(pcb_data, centres, _GND_SETTLE_MAX_MM + 2.0)
    rings = int(round(_GND_SETTLE_MAX_MM / _GND_RING_STEP_MM))
    clear = _gnd_vias_clear(config, gnd_net_id, pair_segs, pair_vias, board_copper)
    around = [(math.cos(a), math.sin(a)) for a in (2.0 * math.pi * j / _GND_RING_BEARINGS for j in range(_GND_RING_BEARINGS))]
    for k in range(1, rings + 1):
        rad = k * _GND_RING_STEP_MM
        sites = [(x0 + rad * cos, y0 + rad * sin) for x0, y0 in centres for cos, sin in around]
        cands = [(math.hypot(x - anchor[0], y - anchor[1]), x, y) for x, y in (sites[i] for i in clear(*np.array(sites).T))]
        for _d, x, y in sorted(cands):
            if pcb_data is None or via_barrel_clear_of_foreign_copper(
                    x, y, gnd_net_id, pcb_data, config, exclude)[0]:
                return x, y
    return None


def _gnd_via_drill_conflict(x, y, config, pcb_data, placed=(), ignore=frozenset()):
    """Why a companion GND via's drill at (x, y) breaks hole-to-hole, or None.

    Hole-to-hole is net-independent at the fab (#282), so EVERY drill counts:
    each board via (another pair's GND via included -- same net, and the one
    the old checks skipped), each pad hole (plated or not, slots as capsules)
    and the GND vias this call already placed (`placed`). The required edge
    gap is the config's hole_to_hole_clearance (0 still forbids overlap).
    `ignore` holds (x, y, net_id) keys of vias being REPLACED (a re-created
    pair's own vias, still on the board), which are skipped. (#1341)"""
    from geometry_utils import point_to_segment_distance
    h2h = max(getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0, 0.0)
    r = (config.via_drill or 0.0) / 2.0
    vias = list(getattr(pcb_data, 'vias', None) or []) + list(placed)
    for v in vias:
        if (round(v.x, 6), round(v.y, 6), v.net_id) in ignore:
            continue
        vr = (getattr(v, 'drill', 0.0) or 0.0) / 2.0
        gap = math.hypot(v.x - x, v.y - y) - r - vr
        if vr > 0 and gap < h2h - 1e-6:
            net = getattr(pcb_data, 'nets', {}).get(v.net_id)
            name = net.name if net is not None else f'net {v.net_id}'
            return (f"its drill would sit {gap:.3f}mm from the {name} via drill "
                    f"at ({v.x:.3f},{v.y:.3f}) (hole-to-hole {h2h:.3f}mm)")
    if pcb_data is not None:
        from kicad_parser import pad_drill_capsule
        for pads in (getattr(pcb_data, 'pads_by_net', None) or {}).values():
            for p in pads:
                if not (p.drill and p.drill > 0):
                    continue
                (ax, ay), (bx, by), pr = pad_drill_capsule(p)
                gap = point_to_segment_distance(x, y, ax, ay, bx, by) - r - pr
                if gap < h2h - 1e-6:
                    return (f"its drill would sit {gap:.3f}mm from pad "
                            f"{p.component_ref}.{p.pad_number}'s hole "
                            f"(hole-to-hole {h2h:.3f}mm)")
    return None


def _pair_board_copper(pcb_data, pair_net_ids, ignore_vias=frozenset(),
                       ignore_segments=frozenset()):
    """The pair's own copper already on the board -- its stubs, vias and
    copper pads -- as ('seg'|'via'|'pad', item) for `_gnd_via_pair_shortfall`.
    `ignore_*` hold the keys of items the call REPLACES (a meandered pair's
    current route, still in pcb_data)."""
    nets = {n for n in pair_net_ids if n is not None}
    if pcb_data is None or not nets:
        return []
    out = [('seg', s) for s in getattr(pcb_data, 'segments', None) or ()
           if s.net_id in nets and _seg_key(s) not in ignore_segments]
    out += [('via', v) for v in getattr(pcb_data, 'vias', None) or ()
            if v.net_id in nets and (round(v.x, 6), round(v.y, 6), v.net_id) not in ignore_vias]
    by_net = getattr(pcb_data, 'pads_by_net', None) or {}
    out += [('pad', p) for n in nets for p in by_net.get(n, ())
            if p.pad_type != 'np_thru_hole'
            and any(l.endswith('.Cu') for l in (p.layers or ()))]
    return out


def _seg_key(s):
    return (round(s.start_x, 6), round(s.start_y, 6), round(s.end_x, 6),
            round(s.end_y, 6), s.layer, s.net_id)


def _copper_label(item, nets):
    """'<net> track on <layer>' / '<net> via' / '<net> pad <REF>.<n>'."""
    if item is None:
        return 'its copper'
    net = nets[item.net_id].name if item.net_id in nets else f'net {item.net_id}'
    if hasattr(item, 'start_x'):
        return f'{net} track on {item.layer}'
    if hasattr(item, 'pad_number'):
        return f'{net} pad {item.component_ref}.{item.pad_number}'
    return f'{net} via'


def _create_gnd_vias(simplified_path, coord, config, layer_names, spacing_mm, gnd_net_id, gnd_via_dirs,
                     pair_net_ids=(None,), pair_segs=(), pcb_data=None, ignore_vias=(),
                     pair_vias=(), ignore_segments=(), not_placed=None):
    """Create GND vias at layer changes in the centerline path.

    Args:
        simplified_path: List of (gx, gy, layer_idx) grid points
        coord: GridCoord for conversions
        config: GridRouteConfig
        layer_names: List of layer names
        spacing_mm: P/N offset from centerline
        gnd_net_id: Net ID for GND vias
        gnd_via_dirs: List of directions (+1=ahead, -1=behind) from Rust router
        pair_net_ids: (P, N) net ids, which price the via's clearance (#1207)
        pair_segs: the pair's tracks as drawn; each via is settled clear of them
        pcb_data: the board, against which a settled site is re-checked
        ignore_vias: vias this call REPLACES (a meandered pair's own, still in
            pcb_data); their drills are not obstacles to the new ones (#1341)
        pair_vias: the pair's signal vias this route lays (not on the board
            yet); a GND via clears their copper and their drills
        ignore_segments: segments this call REPLACES, still in pcb_data
        not_placed: a list to append one record per GND via NOT placed
            ({'x', 'y', 'pair', 'reason', 'detail'}), for the run's summary

    Returns:
        List of Via objects for GND connections
    """
    gnd_vias = []
    if gnd_net_id is None or len(simplified_path) < 2:
        return gnd_vias
    _ignore = frozenset((round(v.x, 6), round(v.y, 6), v.net_id)
                        for v in (ignore_vias or ()))
    pair_vias = list(pair_vias or ())
    _settles = bool(pair_segs) or bool(pair_vias)
    _board_copper = (_pair_board_copper(pcb_data, pair_net_ids, _ignore,
                                        frozenset(_seg_key(s) for s in ignore_segments or ()))
                     if _settles else [])
    _nets = getattr(pcb_data, 'nets', None) or {}
    _names = [_nets[n].name if n in _nets else f'net {n}'
              for n in pair_net_ids if n is not None]
    # The pair as route_diff names it: /X.TX2_P + /X.TX2_N -> /X.TX2
    _pair_name = (os.path.commonprefix(_names).rstrip('_+-.') or ', '.join(_names)
                  if len(_names) == 2 else ', '.join(_names))

    gnd_via_perp_mm, via_via_dist_mm, _gnd_clr = _gnd_via_offsets(
        config, spacing_mm, gnd_net_id, pair_net_ids)
    # #491: keep the companion GND via clear of the P/N vias on the DRILL rule
    # too, measured from where those vias actually land (_pair_via_offset), not
    # from spacing_mm. Scaling the offset pair preserves the placement
    # direction the Rust router chose.
    from fab_tiers import min_via_center_distance
    _need_c2c = min_via_center_distance(
        config.via_size, _gnd_clr, config.via_drill,
        getattr(config, 'hole_to_hole_clearance', 0.0))
    _pn = tuple(pair_net_ids)[:2] if len(tuple(pair_net_ids)) >= 2 else (None, None)
    _pn_off = _pair_via_offset(config, spacing_mm, *_pn)
    _perp_gap = gnd_via_perp_mm - _pn_off
    _cur_c2c = math.hypot(_perp_gap, via_via_dist_mm)
    if 0.0 < _cur_c2c < _need_c2c:
        _k = _need_c2c / _cur_c2c
        gnd_via_perp_mm = _pn_off + _perp_gap * _k
        via_via_dist_mm *= _k

    # Track which layer change we're processing to get direction from gnd_via_dirs
    via_idx = 0

    # Find layer changes in centerline path
    for i in range(len(simplified_path) - 1):
        gx1, gy1, layer1 = simplified_path[i]
        gx2, gy2, layer2 = simplified_path[i + 1]

        if layer1 != layer2:
            # Layer change - calculate centerline position and direction
            cx, cy = coord.to_float(gx1, gy1)

            # Get heading direction (from via to next point)
            next_cx, next_cy = coord.to_float(gx2, gy2)
            dx = next_cx - cx
            dy = next_cy - cy
            length = math.sqrt(dx*dx + dy*dy)
            if length > 0.001:
                dx /= length
                dy /= length
            else:
                # Fallback: use direction from previous point
                if i > 0:
                    prev_gx, prev_gy, _ = simplified_path[i - 1]
                    prev_cx, prev_cy = coord.to_float(prev_gx, prev_gy)
                    dx = cx - prev_cx
                    dy = cy - prev_cy
                    length = math.sqrt(dx*dx + dy*dy)
                    if length > 0.001:
                        dx /= length
                        dy /= length
                    else:
                        dx, dy = 1.0, 0.0
                else:
                    dx, dy = 1.0, 0.0

            # Perpendicular direction: rotate 90° -> (-dy, dx)
            perp_x = -dy
            perp_y = dx

            # Get GND via direction from Rust router (1=ahead, -1=behind)
            gnd_dir = gnd_via_dirs[via_idx] if via_idx < len(gnd_via_dirs) else 1
            via_idx += 1

            # One GND via each side of the pair: perpendicular offset (sgn
            # picks the side) + along-heading offset. The router checked the
            # site on the GRID, at the floored offsets (0.49 mm along -> 4
            # cells on a 0.1 grid), and lets the pair turn 45 degrees after
            # that many cells + 2; the via lands at the float offset, so a
            # turn toward it passes its inner track 0.289 mm from the via
            # centre against 0.340 (a 0.4 via, a 0.1/0.1 pair, 0.09
            # clearance). The settle moves the via outward off such a turn;
            # where the pair wraps round the site (a U-turn) nothing outward
            # clears and the site MIRRORED across the signal via -- the
            # router's other candidate, as near the signal via -- is tried,
            # then any site within the settle distance of either, nearest
            # the signal via. A via none of them clears is NOT placed, and
            # said so: the planned site used to come back from a failed
            # settle and ship grazing.
            for sgn in (1.0, -1.0):
                ox, oy = sgn * perp_x, sgn * perp_y
                site, short, tried = None, None, []
                for along in ((gnd_dir, -gnd_dir) if _settles else (gnd_dir,)):
                    sx = cx + ox * gnd_via_perp_mm + dx * via_via_dist_mm * along
                    sy = cy + oy * gnd_via_perp_mm + dy * via_via_dist_mm * along
                    if not _settles:
                        site = (sx, sy)
                        break
                    tried.append((sx, sy))
                    if short is None:
                        short = (sx, sy) + _gnd_via_pair_shortfall(
                            sx, sy, config, gnd_net_id, pair_segs, pair_vias,
                            _board_copper)
                    site = _settle_gnd_via(sx, sy, ox, oy, pair_segs, config,
                                           gnd_net_id, pcb_data, pair_net_ids,
                                           pair_vias=pair_vias,
                                           board_copper=_board_copper)
                    if site is not None:
                        break
                if site is None and tried:
                    site = _gnd_via_ring_site(
                        tried, (cx + ox * _pn_off, cy + oy * _pn_off), config,
                        gnd_net_id, pcb_data, pair_net_ids, pair_segs, pair_vias,
                        _board_copper)
                if site is None:
                    px_, py_, d_, item = short
                    why = (f"no site clears the pair's own copper: the planned one is "
                           f"{d_:.3f}mm inside {_copper_label(item, _nets)}, and "
                           f"neither it, its mirror across the signal via nor any "
                           f"site within {_GND_SETTLE_MAX_MM}mm of either clears")
                    print(f"  GND return via at ({px_:.3f},{py_:.3f}) not placed: {why}")
                    if not_placed is not None:
                        not_placed.append({'x': round(px_, 4), 'y': round(py_, 4),
                                           'pair': _pair_name, 'reason': 'pair-copper',
                                           'detail': why})
                    continue
                gx, gy = site

                # The router checked each site on the GRID (the floored offset);
                # the via lands at the float offset and the settle may move it
                # further, and neither re-check looked at a drill -- another
                # pair's GND via is the same net, so it was skipped outright.
                # CM5 DPHY0_P.C's GND via shipped 0.21mm hole-to-hole from
                # DPHY0_P.D2's against 0.25 (#1341). The final site is checked
                # against every drill -- the pair's own signal vias too, which
                # are not on the board yet; one that fails is not placed. The
                # blocker is usually a GND via already there.
                why = _gnd_via_drill_conflict(gx, gy, config, pcb_data,
                                              gnd_vias + pair_vias, _ignore)
                if why is None:     # a keep-out; #1682: a filled graphic's interior
                    from check_drc import filled_graphic_refusal
                    from single_ended_routing import _keepout_gate
                    gate = _keepout_gate(pcb_data)
                    site = [Via(x=gx, y=gy, size=config.via_size, drill=config.via_drill,
                                layers=["F.Cu", "B.Cu"], net_id=gnd_net_id)]
                    why = (gate(vias=site) if gate else '') or filled_graphic_refusal(
                        pcb_data, vias=site, clearance=lambda sh: config.pair_clearance(
                            gnd_net_id, sh.net_id, sh.layer)) or None
                if why is not None:
                    print(f"  GND return via at ({gx:.3f},{gy:.3f}) not placed: "
                          f"{why} (#1341)")
                    if not_placed is not None:
                        not_placed.append({'x': round(gx, 4), 'y': round(gy, 4),
                                           'pair': _pair_name, 'reason': 'drill',
                                           'detail': why})
                    continue
                # free=True prevents KiCad auto-assigning net
                gnd_vias.append(Via(
                    x=gx, y=gy,
                    size=config.via_size,
                    drill=config.via_drill,
                    layers=_via_layer_pair(config),   # through, or the step's span (#1842)
                    net_id=gnd_net_id,
                    free=True,
                    via_type=_via_kind(config)
                ))

    return gnd_vias


def _make_route_data(pose_path, p_src_x, p_src_y, n_src_x, n_src_y,
                     p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y,
                     src_dir_x, src_dir_y, tgt_dir_x, tgt_dir_y,
                     src_actual_dir, tgt_actual_dir,
                     center_src_x, center_src_y, center_tgt_x, center_tgt_y,
                     via_spacing, src_angle, tgt_angle, gnd_via_dirs=None):
    """Build route_data dictionary with all routing result info."""
    return {
        'pose_path': pose_path,
        'p_src_x': p_src_x, 'p_src_y': p_src_y,
        'n_src_x': n_src_x, 'n_src_y': n_src_y,
        'p_tgt_x': p_tgt_x, 'p_tgt_y': p_tgt_y,
        'n_tgt_x': n_tgt_x, 'n_tgt_y': n_tgt_y,
        'src_dir_x': src_dir_x, 'src_dir_y': src_dir_y,
        'tgt_dir_x': tgt_dir_x, 'tgt_dir_y': tgt_dir_y,
        'src_actual_dir_x': src_actual_dir[0], 'src_actual_dir_y': src_actual_dir[1],
        'tgt_actual_dir_x': tgt_actual_dir[0], 'tgt_actual_dir_y': tgt_actual_dir[1],
        'center_src_x': center_src_x, 'center_src_y': center_src_y,
        'center_tgt_x': center_tgt_x, 'center_tgt_y': center_tgt_y,
        'via_spacing': via_spacing,
        'best_src_angle': src_angle, 'best_tgt_angle': tgt_angle,
        'gnd_via_dirs': gnd_via_dirs if gnd_via_dirs is not None else [],
    }


def _generate_debug_arrows(center_src_x, center_src_y, src_dir_x, src_dir_y,
                           center_tgt_x, center_tgt_y, tgt_dir_x, tgt_dir_y):
    """Generate stub direction arrows for debug visualization (User.4 layer).

    Returns list of ((start_x, start_y), (end_x, end_y)) line segments.
    """
    arrows = []
    arrow_length = 1.0  # mm
    head_length = 0.2  # mm
    head_angle = 0.5  # radians (~30 degrees)

    for mid_x, mid_y, dir_x, dir_y in [
        (center_src_x, center_src_y, src_dir_x, src_dir_y),
        (center_tgt_x, center_tgt_y, tgt_dir_x, tgt_dir_y)
    ]:
        # Arrow shaft
        tip_x = mid_x + dir_x * arrow_length
        tip_y = mid_y + dir_y * arrow_length
        arrows.append(((mid_x, mid_y), (tip_x, tip_y)))

        # Arrowhead lines (two lines from tip, angled back)
        cos_a = math.cos(head_angle)
        sin_a = math.sin(head_angle)
        for sign in [1, -1]:
            rot_x = dir_x * cos_a - sign * dir_y * sin_a
            rot_y = sign * dir_x * sin_a + dir_y * cos_a
            head_end_x = tip_x - rot_x * head_length
            head_end_y = tip_y - rot_y * head_length
            arrows.append(((tip_x, tip_y), (head_end_x, head_end_y)))

    return arrows


def _vias_as_layer_copper(vias, layer):
    """Each via that spans `layer`, as a zero-length track of its own
    diameter there: a pair member's via is partner copper on every layer it
    spans (#318)."""
    from geometry_utils import via_on_layer
    from kicad_parser import Segment
    return [Segment(start_x=v.x, start_y=v.y, end_x=v.x, end_y=v.y,
                    width=v.size, layer=layer, net_id=v.net_id)
            for v in vias if via_on_layer(v, layer)]


def _neck_pair_partner_grazes(p_segs, n_segs, config, pcb_data,
                              p_vias=(), n_vias=()):
    """#318: neck a polarity's segment that sits sub-clearance to its PARTNER's
    just-created copper, and REPORT what necking cannot fix.

    `p_vias` / `n_vias` are the members' just-created vias. A via is partner
    copper on every layer it spans: a segment is necked against it like
    against a track, and a via on or near the partner's track or via is a hard
    violation. Without them a route that loops back over its own via pair
    (rp2040_motorctrl /CAN1 leg 1, a polarity-fix route out the target's
    opposite side) shipped each via sitting on the partner's diagonal -- a
    P/N short graded clean here because only tracks were compared.

    Returns ``(necked, hard)``: `hard` lists (seg, partner, gap) still inside
    clearance after necking, which the caller must treat as a failed route --
    an intra-pair short is not a pair.

    Emission-time necking against pcb_data cannot see the partner's legs: both
    polarities are assembled in ONE commit, so neither is on the board when the
    other converts. The un-necked full-impedance-width leg (e.g. 0.3mm at
    100 ohm) then sits a few um inside clearance of the partner's base-width
    fanout jog or leg; the downstream graze prune deletes the thin jog
    (overlap-gated) and close_soft_joints cannot re-bridge across the pair gap,
    shipping a soft joint (sechzig DDMI/USBH/DS0, #318).

    Applied to EVERY segment pairwise: the coupled middle keeps the pair gap
    (>= clearance) by construction, so only genuine attach-region violations
    neck. Widths only shrink (floored at the fab minimum), the centreline never
    moves, so coupling and connectivity are untouched. P is necked against N
    first, then N against P's (possibly necked) widths -- one side clearing the
    mutual gap is enough, so this settles in one pass. Returns segments necked.

    A segment whose edge gap EQUALS the pair clearance is not a graze and keeps
    its width; a neck of a pair the hard gate passes is recorded in the
    design-rules ledger (site 'pair partner neck').
    """
    from single_ended_routing import _fab_track_floor, _neck_floor, NECK_GRAZE_TOL
    from pcb_modification import _seg_seg_min_dist
    from fab_tiers import note_narrowing
    floor = _fab_track_floor(pcb_data)
    necked = 0

    # P and N are DIFFERENT NETS, so KiCad grades them at the pair's own
    # value on the layer they meet on (#1134, `config.pair_clearance`):
    # max(clearance, class P, class N), then the .kicad_dru layer rule. The
    # coupled run is built at a gap raised to that value (#1145), so on a
    # ruled layer only the attach regions neck. This used to price the
    # obstacle STAMP value,
    # max(obstacle_clearance(P), obstacle_clearance(N)), which sees no layer
    # rule and is floored at the widest class routed anywhere in the call
    # (#1136). On a board that declares no class and no rule both are
    # `config.clearance`.
    _pcf = getattr(config, 'pair_clearance', None)
    _pc_memo = {}

    def _pair_clearance(a_nid, b_nid, layer):
        if _pcf is None:
            return config.clearance
        key = (a_nid, b_nid, layer)
        hit = _pc_memo.get(key)
        if hit is None:
            hit = _pc_memo[key] = _pcf(a_nid, b_nid, layer)
        return hit

    _via_copper = _vias_as_layer_copper

    # Segments necked here and the width each was asked for, disclosed once
    # the hard gate below has passed (a pair it refuses ships nothing).
    requested = {}

    def neck_side(own, partner, partner_vias):
        nonlocal necked
        for s in own:
            for o in list(partner) + _via_copper(partner_vias, s.layer):
                if o.layer != s.layer:
                    continue
                d = _seg_seg_min_dist(s.start_x, s.start_y, s.end_x, s.end_y,
                                      o.start_x, o.start_y, o.end_x, o.end_y)
                clr = _pair_clearance(s.net_id, o.net_id, s.layer)
                # A graze is an edge gap BELOW the pair clearance (#1159's
                # rule, here against the partner): copper AT it is legal. The
                # 2e-4 margin sat in this trigger and necked every coupled run
                # built at a gap equal to the clearance -- which is every run
                # whose requested gap was at or below it, since the gap is
                # raised to exactly the clearance -- by 0.4 um: a 0.2 pair
                # shipped P at 0.1996 and the project's track floor followed
                # it down. The margin belongs to the neck TARGET only.
                if clr - (d - o.width / 2.0 - s.width / 2.0) <= NECK_GRAZE_TOL:
                    continue
                # never below what a rule of the board asks of the net on the
                # layer, or in the rule area the piece is in: a neck that would
                # be stays a graze, and the caller fails the pair
                new_w = max(_neck_floor(config, s, floor), 2.0 * (d - o.width / 2.0 - clr - 2e-4))
                if new_w < s.width - 1e-9:
                    requested.setdefault(id(s), (s, s.width))
                    s.width = round(new_w, 4)
                    necked += 1

    neck_side(p_segs, n_segs, n_vias)
    neck_side(n_segs, p_segs, p_vias)

    # HARD violations -- what necking cannot reach. `neck_side` floors every
    # width at the fab minimum, so when `allowed_half` goes NEGATIVE it quietly
    # ships copper that is still sub-clearance. Two collinear members are the
    # case that cannot be necked at all: their gap is measured END TO END, so
    # narrowing the tracks barely moves it. Measured on icepi_zero, /USB/D1 at
    # x=143.100: the two members sit 0.100mm apart centre-to-centre against a
    # 0.09mm clearance, which needs a track width of ~0.01mm to clear -- the
    # geometry has to change, and the only honest answer at emission time is to
    # refuse the pair rather than write a short.
    #
    # Reported, not fixed, here: the caller fails the route so the ladder takes
    # another option, exactly as the terminal SHORT gate (#157 `hard` list) does
    # for single-ended terminals.
    hard = []

    def _hard(a_list, b_list):
        for s in a_list:
            for o in b_list:
                if o.layer != s.layer:
                    continue
                d = _seg_seg_min_dist(s.start_x, s.start_y, s.end_x, s.end_y,
                                      o.start_x, o.start_y, o.end_x, o.end_y)
                gap = d - s.width / 2.0 - o.width / 2.0
                if gap < _pair_clearance(s.net_id, o.net_id, s.layer) - 1e-6:
                    hard.append((s, o, gap))
    _hard(p_segs, n_segs)
    if p_vias or n_vias:
        # Tracks against the partner's vias, on every layer each via spans,
        # then via against via on every layer both span.
        for lyr in {s.layer for s in list(p_segs) + list(n_segs)}:
            _hard([s for s in p_segs if s.layer == lyr], _via_copper(n_vias, lyr))
            _hard([s for s in n_segs if s.layer == lyr], _via_copper(p_vias, lyr))
        _stack = (getattr(config, 'board_copper_layers', None)
                  or getattr(config, 'layers', None)
                  or {l for v in list(p_vias) + list(n_vias) for l in (v.layers or ())})
        for lyr in set(_stack):
            _hard(_via_copper(p_vias, lyr), _via_copper(n_vias, lyr))
    if not hard:
        # A neck is a narrowing like any other (#857): into the design-rules
        # ledger, so JSON_SUMMARY.design_rules, the Design rules line and
        # --strict-sizes see it. The row is this CANDIDATE's, which a later
        # gate or a rip-up can still discard: batch_route_diff_pairs replaces
        # it with the member's shipped copper at the end (#1725).
        for s, asked in requested.values():
            note_narrowing(s.net_id, 'track_width', asked, s.width,
                           'pair partner neck')
    return necked, hard


def _float_path_to_geometry(float_path, net_id, start_way, end_way, config, layer_names,
                            pcb_data=None, edge_widths=None, edge_segs=None):
    """Convert floating-point path (x, y, layer) to segments and vias.

    START_WAY / END_WAY: the points from a terminal to the path's first / last
    point, the terminal first, each piece at a multiple of 45 degrees
    (`_end_ways`); None: only the path is drawn, leaving clean stub free-ends
    for a later point-to-point single-ended pass to join to the terminal
    (hybrid diff routing -- watchy USB_D).

    `edge_widths` (#1742), one per float_path edge, overrides an edge's
    width where it is not None (a pair narrowed to fit, widened back where
    it fits); the layer's width otherwise. `edge_segs`, a dict, collects
    {edge index: segment} for the path's own edges (not the terminal ways).

    Returns:
        (segments, vias, connector_lines) tuple
    """
    segs = []
    vias = []
    connector_lines = []  # Debug lines for connectors
    num_segments = len(float_path) - 1

    def terminal(way, layer):
        got = _way_segments(way, net_id, layer_names[layer],
                            _leg_width(config, net_id, layer_names[layer])) if way else []
        segs.extend(got)
        if config.debug_lines:
            connector_lines.extend(((q.start_x, q.start_y), (q.end_x, q.end_y)) for q in got)
    if float_path:
        terminal(start_way, float_path[0][2])

    # Convert path segments
    for i in range(num_segments):
        x1, y1, layer1 = float_path[i]
        x2, y2, layer2 = float_path[i + 1]

        if layer1 != layer2:
            # Layer change - add via
            vias.append(Via(
                x=x1, y=y1,
                size=config.via_size,
                drill=config.via_drill,
                layers=_via_layer_pair(config),   # through, or the step's span (#1842)
                net_id=net_id,
                via_type=_via_kind(config)
            ))
        elif abs(x1 - x2) > 0.001 or abs(y1 - y2) > 0.001:
            # Always use actual layer for segment
            layer_name = layer_names[layer1]
            _ew = edge_widths[i] if edge_widths is not None else None
            segs.append(Segment(
                start_x=x1, start_y=y1,
                end_x=x2, end_y=y2,
                width=_ew if _ew is not None else config.get_track_width(layer_name),
                layer=layer_name,
                net_id=net_id
            ))
            if edge_segs is not None:
                edge_segs[i] = segs[-1]

    if float_path:
        terminal(end_way[::-1] if end_way else None, float_path[-1][2])

    # #318 fix: neck a TERMINAL leg segment that grazes foreign copper -- the
    # impedance-width (e.g. 0.3mm) leg attaches coincident to a base-width
    # fanout jog, and the PARTNER polarity's jog can sit sub-clearance to the
    # fat leg (sechzig DDMI/USBH/DS0: ~0.07mm edge gap at 0.09 clearance).
    # Left un-necked, the downstream graze prune deletes the partner's jog
    # (overlap-gated) and close_soft_joints cannot re-bridge across the pair
    # gap, shipping a soft joint. Same proportional, fab-floored neck the
    # single-ended terminals get (#212); only segments touching a route
    # terminal are considered, so the coupled middle (which keeps the pair
    # gap >= clearance by construction) is never touched.
    if pcb_data is not None and float_path:
        from single_ended_routing import _neck_terminal_grazes
        term_pts = [(float_path[0][0], float_path[0][1]),
                    (float_path[-1][0], float_path[-1][1])]
        term_pts += [tuple(way[0][:2]) for way in (start_way, end_way) if way]
        _neck_terminal_grazes(segs, term_pts, pcb_data, net_id, config)

        # A layer wider than the call's track width runs at its own wider
        # pitch (layer_pair_spacing), while the centreline obstacle map
        # reserves one half-pitch, the call's, on every layer: the outer track
        # there can reach (layer width - track width) / 2 into a neighbour's
        # clearance. Neck such a segment where it does, the same way.
        wide = [s for s in segs if s.width > config.track_width + 1e-9]
        if wide and getattr(config, 'layer_widths', None):
            # (a subset of segs, already necked to a rule area's width by
            # the call above: the area neck splits, so it runs on segs only)
            _neck_terminal_grazes(
                wide, [p for s in wide for p in ((s.start_x, s.start_y), (s.end_x, s.end_y))],
                pcb_data, net_id, config, area_neck=False)

    return segs, vias, connector_lines


def get_diff_pair_endpoints(pcb_data: PCBData, p_net_id: int, n_net_id: int,
                             config: GridRouteConfig) -> Tuple[List, List, str]:
    """
    Find source and target endpoints for a differential pair.

    Returns:
        (sources, targets, error_message)
        - sources: List of (p_gx, p_gy, n_gx, n_gy, layer_idx)
        - targets: List of (p_gx, p_gy, n_gx, n_gy, layer_idx)
        - error_message: None if successful, otherwise describes why routing can't proceed
    """
    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)

    # Get endpoints for P and N nets separately
    # Use stub free ends for diff pairs to get the actual stub tips
    p_sources, p_targets, p_error = get_net_endpoints(pcb_data, p_net_id, config, use_stub_free_ends=True)
    n_sources, n_targets, n_error = get_net_endpoints(pcb_data, n_net_id, config, use_stub_free_ends=True)

    if p_error:
        return [], [], f"P net: {p_error}"
    if n_error:
        return [], [], f"N net: {n_error}"

    if not p_sources or not p_targets:
        return [], [], "P net has no valid source/target endpoints"
    if not n_sources or not n_targets:
        return [], [], "N net has no valid source/target endpoints"

    # Determine source vs target based on proximity between P and N endpoints.
    # The "source" side is where P and N endpoints are closest together,
    # and "target" side is where the other P and N endpoints are closest.
    # This ensures P and N agree on which end is source vs target.

    # Combine all P endpoints and all N endpoints (ignoring the source/target
    # classification from get_net_endpoints since it may differ between P and N)
    p_all = p_sources + p_targets
    n_all = n_sources + n_targets

    def find_closest_pair(p_endpoints, n_endpoints, ref=None):
        """Find a same-layer P-N endpoint pair. The third return value is always
        the pair's own P-N gap (used by matching_cost).

        ref=None: pick the pair whose P and N sit tightest together (the source
        cluster). ref=(gx, gy): pick the pair whose midpoint is NEAREST ref (the
        source), P-N gap only breaking ties -- so a multi-point net picks its
        target terminal CLOSEST to the source, not the terminal whose own +/- pads
        happen to sit tightest (fpga_sdram /CLK: J3 at ~8mm on F.Cu, not U7 at
        ~10mm on B.Cu whose pads are 0.5mm apart vs J3's 1.0mm). #261."""
        best_p, best_n = None, None
        best_gap = float('inf')
        best_key = None
        for p in p_endpoints:
            p_gx, p_gy, p_layer = p[0], p[1], p[2]
            for n in n_endpoints:
                n_gx, n_gy, n_layer = n[0], n[1], n[2]
                if n_layer != p_layer:
                    continue
                gap = abs(p_gx - n_gx) + abs(p_gy - n_gy)
                if ref is None:
                    key = (gap,)
                else:
                    mx, my = (p_gx + n_gx) / 2.0, (p_gy + n_gy) / 2.0
                    key = (abs(mx - ref[0]) + abs(my - ref[1]), gap)
                if best_key is None or key < best_key:
                    best_key = key
                    best_gap = gap
                    best_p, best_n = p, n
        return best_p, best_n, best_gap

    # Honor get_net_endpoints' source/target split so a multi-point cluster on
    # one end (e.g. a BGA diff-pair escape stub, returned as many clustered
    # points) can't be picked for BOTH terminals - the old "two closest P-N
    # pairs over the merged set" landed both terminals inside that one cluster,
    # collapsing the pair to a degenerate ~0.1mm corridor that downstream then
    # refused. Each terminal is now the closest P-N pair WITHIN one labeled
    # group, so the two terminals stay on opposite ends.
    #
    # P/N agreement: get_net_endpoints labels each net independently, so N's
    # "source" group may be the end P calls "target" (asymmetric copper). Try
    # both ways of matching P's sides to N's sides and keep the one whose two
    # P-N pairs are tighter (each P endpoint actually adjacent to its N) - the
    # wrong matching pairs opposite ends and comes back far apart.
    def labeled_pair(p_grp, n_grp, ref=None):
        p, n, d = find_closest_pair(p_grp, n_grp, ref)
        return (p, n, d) if p is not None and n is not None else None

    def matching_cost(src_pair, tgt_pair):
        if src_pair is None or tgt_pair is None:
            return None
        return src_pair[2] + tgt_pair[2]  # sum of the two P-N gaps; smaller = P/N agree

    def _pair_center(pr):
        return ((pr[0][0] + pr[1][0]) / 2.0, (pr[0][1] + pr[1][1]) / 2.0)

    # Pick the source (tightest P-N cluster) first, then the target NEAREST that
    # source -- ordering multi-point targets by distance, not by their own P-N gap
    # (#261). The source group is a single cluster here, so ref only steers the
    # multi-candidate target group; a 2-terminal pair (one candidate per side) is
    # unaffected.
    def _sided(p_src_grp, n_src_grp, p_tgt_grp, n_tgt_grp):
        src = labeled_pair(p_src_grp, n_src_grp)
        tgt = labeled_pair(p_tgt_grp, n_tgt_grp,
                           ref=_pair_center(src) if src is not None else None)
        return (src, tgt)

    aligned = _sided(p_sources, n_sources, p_targets, n_targets)
    crossed = _sided(p_sources, n_targets, p_targets, n_sources)
    cost_a, cost_c = matching_cost(*aligned), matching_cost(*crossed)

    chosen = None
    if cost_a is not None and (cost_c is None or cost_a <= cost_c):
        chosen = aligned
    elif cost_c is not None:
        chosen = crossed

    if chosen is not None:
        (p_src, n_src, _), (p_tgt, n_tgt, _) = chosen
    else:
        # Labels unusable (e.g. a net has no separable target group): fall back
        # to the original two-closest-pairs search over the merged endpoint set.
        p_src, n_src, src_dist = find_closest_pair(p_all, n_all)
        if p_src is None or n_src is None:
            return [], [], "Could not find matching P and N endpoints on same layer"
        p_remaining = [p for p in p_all if p != p_src]
        n_remaining = [n for n in n_all if n != n_src]
        if not p_remaining or not n_remaining:
            return [], [], "Not enough endpoints for source and target"
        p_tgt, n_tgt, tgt_dist = find_closest_pair(p_remaining, n_remaining)
        if p_tgt is None or n_tgt is None:
            return [], [], "Could not find matching P and N target endpoints on same layer"

    # Build the paired source and target tuples
    paired_sources = [(
        p_src[0], p_src[1],  # P grid coords
        n_src[0], n_src[1],  # N grid coords
        p_src[2],  # layer
        p_src[3], p_src[4],  # P original coords
        n_src[3], n_src[4]  # N original coords
    )]

    paired_targets = [(
        p_tgt[0], p_tgt[1],  # P grid coords
        n_tgt[0], n_tgt[1],  # N grid coords
        p_tgt[2],  # layer
        p_tgt[3], p_tgt[4],  # P original coords
        n_tgt[3], n_tgt[4]  # N original coords
    )]

    return paired_sources, paired_targets, None


def layer_pair_spacing(config):
    """Half the P/N centre pitch on each layer: (layer width + gap) / 2.

    With per-layer widths (impedance solve or a layer-scoped design rule) a pair
    on a stripline layer is narrower than on the outer microstrip; keeping the
    outer pitch there widens the edge gap and misses the declared impedance.
    A layer in `config.pair_layer_gaps` (a pair narrowed to fit, #1747, or one
    the board gives a gap of its own on each layer, #1936) takes that gap.
    Returns a float when every layer shares one width."""
    if not getattr(config, 'layer_widths', None):
        return (config.track_width + config.diff_pair_gap) / 2
    names = list(config.layers)
    gaps = getattr(config, 'pair_layer_gaps', None) or {}

    def spacing(layer):
        name = names[layer] if isinstance(layer, int) and 0 <= layer < len(names) else layer
        return (config.get_track_width(name) + gaps.get(name, config.diff_pair_gap)) / 2
    return spacing


def centreline_extra_clearance(config):
    """The extra clearance a pair's CENTRELINE map stamps obstacles with: on
    each layer that layer's member half-pitch (`layer_pair_spacing`).

    A member rides (layer width + gap) / 2 off the centreline, and the
    centreline map's track stamps already reserve the layer's own width
    (`reserve_layer_widths`), so the half-pitch is the one term left. At the
    call's pitch, (track_width + gap) / 2, a layer wider than the track width
    let the outer member reach (layer width - track width) / 2 into a
    neighbour's clearance, and the graze neck then narrowed that member alone
    (#1729). One value for every layer cannot serve them all: the widest
    layer's on a stripline layer far narrower than the outer microstrip
    reserved room no member there needs, and a pair could no longer leave
    its pads. So each layer's stamps take its own half-pitch
    (`routing_config.LayerExtraClearance`); a stamp that is not on one layer
    (a via barrel) keeps the call's. A plain float, the call's half-pitch,
    when every layer shares one width."""
    from routing_config import LayerExtraClearance
    base = (config.track_width + config.diff_pair_gap) / 2
    sp = layer_pair_spacing(config)
    if not callable(sp):
        return sp
    by_layer = {layer: sp(layer) for layer in config.layers}
    if all(v == base for v in by_layer.values()):
        return base
    return LayerExtraClearance(base, by_layer)


#: #1742: while a pair routes narrowed to fit, (full-width config, full-width
#: centreline map) -- the members go back to their layer width on every
#: stretch where the full pair fits (`_widen_where_full_fits`). Set only by
#: `narrowed_pair_widening`, for the length of one narrowed attempt.
_PAIR_WIDEN = _contextvars.ContextVar('pair_widen', default=None)


@_contextmanager
def narrowed_pair_widening(full_config, full_obstacles):
    """Within the block, a pair route laid on a NARROWED config (a pair that
    did not fit at its layer widths, #1742) puts both members back at the
    full config's widths wherever the full pair fits: the centreline on
    `full_obstacles` (the pair's map at full width) and the widened copper
    against every foreign pad, via and track. So only the stretch that does
    not fit stays narrow, both members together."""
    token = _PAIR_WIDEN.set((full_config, full_obstacles))
    try:
        yield
    finally:
        _PAIR_WIDEN.reset(token)


def _widen_where_full_fits(widen, centerline_float, simplified_path, coord, config,
                           p_sign, n_sign, start_dir, end_dir,
                           p_float_path, n_float_path, p_net_id, n_net_id, pcb_data):
    """#1742: per member path, (points, edge widths) with every edge put back
    at its full layer width where the full-width pair fits there.

    `p_float_path` / `n_float_path` are the members of a pair routed at a
    narrowed width (`config`). The full pair's members are the same
    centreline offset at the full config's per-layer pitch and processed for
    vias the same way, so point i of each corresponds. An edge goes back to
    full width when both its endpoints are plain points (not a via, whose
    position the narrowed pitch fixes), its layer is wider at full width, the
    full pair's centreline along it is free on the full-width map, and both
    full-width member edges clear every foreign pad, via and track
    (`_connector_grazes_foreign_copper`). Where a full edge meets a narrow
    one each member steps across at the narrow width, outward from the
    narrow offset to the full one, so P and N change width at the same
    point and stay matched. Returns None when nothing widens."""
    full_config, full_map = widen
    names = list(config.layers)
    sp_full = layer_pair_spacing(full_config)
    pf = create_parallel_path_from_float(centerline_float, p_sign, sp_full, start_dir, end_dir)
    nf = create_parallel_path_from_float(centerline_float, n_sign, sp_full, start_dir, end_dir)
    pf, nf = _process_via_positions(
        simplified_path, pf, nf, coord, full_config, p_sign, n_sign,
        (full_config.track_width + full_config.diff_pair_gap) / 2, p_net_id, n_net_id, alike=True)
    if len(pf) != len(p_float_path) or len(nf) != len(n_float_path) \
            or len(pf) != len(nf) or len(pf) < 2:
        return None
    n_pts = len(pf)
    via_pts = set()
    for k in range(n_pts - 1):
        if p_float_path[k][2] != p_float_path[k + 1][2]:
            # the via and the approach and exit points either side of it,
            # which _process_via_positions places off the narrowed pitch's vias
            via_pts.update(range(k - _VIA_SIDE, k + 2 + _VIA_SIDE))

    def _wide(k, full):
        return full_config.get_track_width(names[p_float_path[k][2]]) if full \
            else config.get_track_width(names[p_float_path[k][2]])

    def _centre_free(k):
        layer = p_float_path[k][2]
        ax, ay = (pf[k][0] + nf[k][0]) / 2, (pf[k][1] + nf[k][1]) / 2
        bx, by = (pf[k + 1][0] + nf[k + 1][0]) / 2, (pf[k + 1][1] + nf[k + 1][1]) / 2
        steps = max(1, int(math.hypot(bx - ax, by - ay) / (config.grid_step / 2)) + 1)
        for t in range(steps + 1):
            gx, gy = coord.to_grid(ax + (bx - ax) * t / steps, ay + (by - ay) * t / steps)
            if full_map.is_blocked(gx, gy, layer):
                return False
        return True

    def _clear(segs):
        return _connector_grazes_foreign_copper(segs, pcb_data, p_net_id, n_net_id,
                                                full_config) is None

    def _seg(a, b, w, net):
        return Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=w,
                       layer=names[a[2]], net_id=net)

    full = [False] * (n_pts - 1)
    for k in range(n_pts - 1):
        if (k in via_pts or k + 1 in via_pts or p_float_path[k][2] != p_float_path[k + 1][2]
                or _wide(k, True) <= _wide(k, False) + 1e-9):
            continue
        if not _centre_free(k):
            continue
        w = _wide(k, True)
        if _clear([_seg(pf[k], pf[k + 1], w, p_net_id), _seg(nf[k], nf[k + 1], w, n_net_id)]):
            full[k] = True
    if not any(full):
        return None

    def _assemble(narrow, wide_pts):
        pts, widths = [narrow[0]], []
        for k in range(n_pts - 1):
            src = wide_pts if full[k] else narrow
            if (pts[-1][0], pts[-1][1]) != (src[k][0], src[k][1]):
                # step across at the narrow width (from the narrow offset to the
                # full one, or back)
                widths.append(_wide(k, False))
                pts.append(src[k])
            widths.append(_wide(k, True) if full[k] else None)
            pts.append(src[k + 1])
        if (pts[-1][0], pts[-1][1]) != (narrow[-1][0], narrow[-1][1]):
            widths.append(_wide(n_pts - 2, False))
            pts.append(narrow[-1])
        return pts, widths

    # A step that grazes puts the full edges beside it back to narrow
    for _ in range(n_pts):
        p_pts, p_w = _assemble(p_float_path, pf)
        n_pts_, n_w = _assemble(n_float_path, nf)
        bad = False
        for pts, ws, net, wide_pts, narrow in ((p_pts, p_w, p_net_id, pf, p_float_path),
                                               (n_pts_, n_w, n_net_id, nf, n_float_path)):
            for i, w in enumerate(ws):
                if w is None or w > config.get_track_width(names[pts[i][2]]) + 1e-9:
                    continue
                a, b = pts[i], pts[i + 1]
                if a[2] != b[2] or not _is_step(a, b, narrow, wide_pts):
                    continue
                if not _clear([_seg(a, b, w, net)]):
                    for k in range(n_pts - 1):
                        if full[k] and (_same(wide_pts[k], a) or _same(wide_pts[k], b)
                                        or _same(wide_pts[k + 1], a) or _same(wide_pts[k + 1], b)):
                            full[k] = False
                    bad = True
        if not bad:
            break
    if not any(full):
        return None
    p_pts, p_w = _assemble(p_float_path, pf)
    n_pts_, n_w = _assemble(n_float_path, nf)
    return p_pts, n_pts_, p_w, n_w


def _match_member_necks(p_segs, n_segs, p_edge_segs, n_edge_segs, config):
    """#1742: a narrowed pair's members neck together. Where a graze neck
    narrowed one member's segment, the partner's segment beside it (the same
    centreline edge, or the same connector in order at that end) is drawn at
    that width too, or at what a rule of the board asks of the partner alone.
    A narrower partner only gains clearance, so this cannot create a graze; it
    keeps P and N at one width at every point."""
    from single_ended_routing import _neck_floor

    def match(a, b):
        if a.layer == b.layer and abs(a.width - b.width) > 1e-9:
            w = min(a.width, b.width)
            for s in (a, b):
                s.width = min(s.width, _neck_floor(config, s, w))
    for i in set(p_edge_segs) & set(n_edge_segs):
        match(p_edge_segs[i], n_edge_segs[i])
    p_mid = {id(v) for v in p_edge_segs.values()}
    n_mid = {id(v) for v in n_edge_segs.values()}

    def ends(segs, mid):
        idx = [k for k, g in enumerate(segs) if id(g) in mid]
        if not idx:
            return None, None
        return segs[:idx[0]], segs[idx[-1] + 1:]
    (ps, pe), (ns, ne) = ends(p_segs, p_mid), ends(n_segs, n_mid)
    for a_list, b_list in ((ps, ns), (pe, ne)):
        if a_list is not None and b_list is not None and len(a_list) == len(b_list):
            for a, b in zip(a_list, b_list):
                match(a, b)


def _same(a, b, tol=1e-9):
    return abs(a[0] - b[0]) <= tol and abs(a[1] - b[1]) <= tol


def _is_step(a, b, narrow, wide_pts):
    """True when edge a->b steps between one point's narrow and full offsets."""
    for k in range(len(narrow)):
        if (_same(narrow[k], a) and _same(wide_pts[k], b)) or \
                (_same(wide_pts[k], a) and _same(narrow[k], b)):
            return True
    return False


def create_parallel_path_from_float(centerline_path, sign, spacing_mm=0.1, start_dir=None, end_dir=None):
    """
    Create a path parallel to centerline from float coordinates (no grid conversion).

    Uses bisector-based offsets at corners for smooth parallel paths.

    Args:
        centerline_path: List of (x, y, layer) floating-point coordinates
        sign: +1 for one track, -1 for the other
        spacing_mm: Distance from centerline in mm
        start_dir: Optional (dx, dy) direction to use at start point for perpendicular calc
        end_dir: Optional (dx, dy) direction to use at end point for perpendicular calc

    Returns:
        List of (x, y, layer) floating-point coordinates
    """
    if len(centerline_path) < 2:
        return list(centerline_path)

    result = []

    for i in range(len(centerline_path)):
        x, y, layer = centerline_path[i]

        use_corner_scale = True  # Only apply corner scaling for bisector calculations
        if i == 0:
            # First point: bisector between start_dir (if provided) and first segment
            next_x, next_y, _ = centerline_path[1]
            seg_dx, seg_dy = next_x - x, next_y - y
            seg_len = math.sqrt(seg_dx*seg_dx + seg_dy*seg_dy) or 1
            seg_dx, seg_dy = seg_dx/seg_len, seg_dy/seg_len

            if start_dir is not None:
                # Normalize start_dir
                dir_len = math.sqrt(start_dir[0]**2 + start_dir[1]**2) or 1
                norm_start_dx = start_dir[0] / dir_len
                norm_start_dy = start_dir[1] / dir_len
                # Bisector between start_dir and first segment direction
                dx = norm_start_dx + seg_dx
                dy = norm_start_dy + seg_dy
                use_corner_scale = True  # Apply corner scaling at junction
            else:
                dx, dy = seg_dx, seg_dy
                use_corner_scale = False  # Single segment, no corner scaling
        elif i == len(centerline_path) - 1:
            # Last point: bisector between last segment and end_dir (if provided)
            prev_x, prev_y, _ = centerline_path[i-1]
            seg_dx, seg_dy = x - prev_x, y - prev_y
            seg_len = math.sqrt(seg_dx*seg_dx + seg_dy*seg_dy) or 1
            seg_dx, seg_dy = seg_dx/seg_len, seg_dy/seg_len

            if end_dir is not None:
                # Normalize end_dir
                dir_len = math.sqrt(end_dir[0]**2 + end_dir[1]**2) or 1
                norm_end_dx = end_dir[0] / dir_len
                norm_end_dy = end_dir[1] / dir_len
                # Bisector between last segment direction and end_dir
                dx = seg_dx + norm_end_dx
                dy = seg_dy + norm_end_dy
                use_corner_scale = True  # Apply corner scaling at junction
            else:
                dx, dy = seg_dx, seg_dy
                use_corner_scale = False  # Single segment, no corner scaling
        else:
            # Corner: use bisector of incoming and outgoing directions
            prev = centerline_path[i-1]
            next_pt = centerline_path[i+1]

            if prev[2] != layer or next_pt[2] != layer:
                # Layer change - use incoming direction
                prev_x, prev_y, _ = prev
                dx, dy = x - prev_x, y - prev_y
            else:
                prev_x, prev_y, _ = prev
                next_x, next_y, _ = next_pt

                dx_in, dy_in = x - prev_x, y - prev_y
                dx_out, dy_out = next_x - x, next_y - y

                len_in = math.sqrt(dx_in*dx_in + dy_in*dy_in) or 1
                len_out = math.sqrt(dx_out*dx_out + dy_out*dy_out) or 1

                # Bisector direction (sum of unit vectors)
                dx = dx_in/len_in + dx_out/len_out
                dy = dy_in/len_in + dy_out/len_out

                if abs(dx) < 0.01 and abs(dy) < 0.01:
                    dx, dy = dx_in, dy_in

        # Normalize and compute perpendicular offset
        length = math.sqrt(dx*dx + dy*dy) or 1
        ndx, ndy = dx/length, dy/length

        # Corner compensation: scale offset by 2/length to maintain perpendicular distance
        # When summing two unit vectors, length = 2*cos(theta/2) where theta is angle between them
        # To maintain spacing_mm perpendicular to each segment, multiply by 2/length
        # Cap the scaling to avoid extreme miter extensions at very sharp corners (>135 deg turn)
        # Only apply at actual corners (bisector calculations), not at endpoints
        if use_corner_scale:
            corner_scale = min(2.0 / length, 3.0) if length > 0.1 else 1.0
        else:
            corner_scale = 1.0

        sp = spacing_mm(layer) if callable(spacing_mm) else spacing_mm
        perp_x = -ndy * sign * sp * corner_scale
        perp_y = ndx * sign * sp * corner_scale

        result.append((x + perp_x, y + perp_y, layer))

    return _drop_reversed_offset_segments(centerline_path, result, start_dir, end_dir)


def _drop_reversed_offset_segments(centerline_path, offset, start_dir=None, end_dir=None):
    """The inner offset of a centerline segment shorter than its two corners'
    miters runs BACKWARDS (#1441): the leg overshoots the corner and doubles
    back, and the doubled-back point sits closer to the partner's outer leg
    than the pair spacing. Each such segment is removed the way an offset
    curve is cleaned: its two ends move to where its neighbours' offset lines
    meet -- the stub direction at a leg's end -- so the leg turns where its
    own lines cross. One point per centerline point is kept (the caller zips
    them by index); the collapsed pair becomes a zero-length segment."""
    n = len(offset)
    if n < 2:
        return offset
    out = list(offset)

    def _line(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        return (a[0], a[1], dx, dy) if dx * dx + dy * dy > 1e-18 else None

    def _meet(l1, l2):
        x1, y1, dx1, dy1 = l1
        x2, y2, dx2, dy2 = l2
        den = dx1 * dy2 - dy1 * dx2
        if abs(den) < 1e-12 * math.hypot(dx1, dy1) * math.hypot(dx2, dy2):
            return None
        t = ((x2 - x1) * dy2 - (y2 - y1) * dx2) / den
        return (x1 + t * dx1, y1 + t * dy1)

    def _same_layer(*idx):
        return len({centerline_path[i][2] for i in idx}) == 1

    for j in range(n - 1):
        if not _same_layer(j, j + 1):
            continue
        cdx = centerline_path[j + 1][0] - centerline_path[j][0]
        cdy = centerline_path[j + 1][1] - centerline_path[j][1]
        odx, ody = out[j + 1][0] - out[j][0], out[j + 1][1] - out[j][1]
        if cdx * odx + cdy * ody >= 0.0:
            continue
        if j > 0 and _same_layer(j - 1, j):
            before = _line(out[j - 1], out[j])
        elif j == 0 and start_dir is not None:
            before = (out[0][0], out[0][1], start_dir[0], start_dir[1])
        else:
            continue
        if j + 2 < n and _same_layer(j + 1, j + 2):
            after = _line(out[j + 1], out[j + 2])
        elif j + 1 == n - 1 and end_dir is not None:
            after = (out[-1][0], out[-1][1], end_dir[0], end_dir[1])
        else:
            continue
        if before is None or after is None:
            continue
        x = _meet(before, after)
        if x is None:
            continue
        # a meeting point far from the segment is a near-parallel accident,
        # not a corner: leave such a leg as it was
        span = math.hypot(cdx, cdy) + math.hypot(odx, ody)
        if min(math.hypot(x[0] - out[j][0], x[1] - out[j][1]),
               math.hypot(x[0] - out[j + 1][0], x[1] - out[j + 1][1])) > 2.0 * span + 1e-9:
            continue
        layer = out[j][2]
        out[j] = (x[0], x[1], layer)
        out[j + 1] = (x[0], x[1], layer)
    return out


def get_diff_pair_connector_regions(pcb_data: PCBData, diff_pair: DiffPairNet,
                                     config: GridRouteConfig) -> Optional[dict]:
    """Compute connector region parameters for a differential pair (see by-ids variant)."""
    return get_diff_pair_connector_regions_by_ids(
        pcb_data, diff_pair.p_net_id, diff_pair.n_net_id, config)


def get_diff_pair_connector_regions_by_ids(pcb_data: PCBData, p_net_id: int, n_net_id: int,
                                            config: GridRouteConfig,
                                            endpoints: Optional[Tuple] = None) -> Optional[dict]:
    """
    Compute connector region parameters for a differential pair.

    endpoints: optional (source, target) endpoint tuples to compute regions for
    a specific multi-point leg instead of the closest P/N endpoint pair.

    Returns dict with:
        - src_center: (x, y) center between P and N source stubs
        - src_dir: (dx, dy) normalized direction from stubs toward route
        - src_dir_synthesized: True if src_dir was derived from pad geometry
          (bare-pad endpoint); the route may use either +src_dir or -src_dir
        - src_setback: distance from stub center to route start
        - src_reach: (mm to the end of the pads towards src_dir, and towards
          the other side), 0 for the end of a stub (`pads_reach`)
        - tgt_center: (x, y) center between P and N target stubs
        - tgt_dir: (dx, dy) normalized direction from stubs toward route
        - tgt_dir_synthesized: True if tgt_dir was derived from pad geometry
        - tgt_setback: distance from stub center to route start
        - tgt_reach: as src_reach
        - spacing_mm: half-spacing between P and N tracks

    Returns None if endpoints cannot be determined.
    """
    # Find endpoints (or use explicit leg endpoints)
    if endpoints is not None:
        sources, targets = [endpoints[0]], [endpoints[1]]
    else:
        sources, targets, error = get_diff_pair_endpoints(pcb_data, p_net_id, n_net_id, config)
        if error or not sources or not targets:
            return None

    coord = GridCoord(config.grid_step)
    layer_names = config.layers

    src = sources[0]
    tgt = targets[0]

    # Get original stub positions (in mm)
    p_src_x, p_src_y = src[5], src[6]
    n_src_x, n_src_y = src[7], src[8]
    p_tgt_x, p_tgt_y = tgt[5], tgt[6]
    n_tgt_x, n_tgt_y = tgt[7], tgt[8]

    # Calculate spacing from config (track_width + diff_pair_gap is center-to-center)
    spacing_mm = (config.track_width + config.diff_pair_gap) / 2

    # Get segments for P and N nets to find stub directions
    p_segments = [s for s in pcb_data.segments if s.net_id == p_net_id]
    n_segments = [s for s in pcb_data.segments if s.net_id == n_net_id]

    src_layer_name = layer_names[src[4]]
    tgt_layer_name = layer_names[tgt[4]]

    # Calculate centerline midpoints
    center_src_x = (p_src_x + n_src_x) / 2
    center_src_y = (p_src_y + n_src_y) / 2
    center_tgt_x = (p_tgt_x + n_tgt_x) / 2
    center_tgt_y = (p_tgt_y + n_tgt_y) / 2

    # Get escape directions (averaged stub directions, or synthesized from pad
    # geometry for bare-pad endpoints) - must match _try_route_direction
    src_dir_x, src_dir_y, src_dir_synth = get_pair_end_direction(
        pcb_data, p_net_id, n_net_id, p_segments, n_segments,
        p_src_x, p_src_y, n_src_x, n_src_y, src_layer_name,
        other_center=(center_tgt_x, center_tgt_y))
    tgt_dir_x, tgt_dir_y, tgt_dir_synth = get_pair_end_direction(
        pcb_data, p_net_id, n_net_id, p_segments, n_segments,
        p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y, tgt_layer_name,
        other_center=(center_src_x, center_src_y))

    # Calculate setback (default to 4x spacing = 2x total P-N distance)
    if config.diff_pair_centerline_setback is not None:
        setback = config.diff_pair_centerline_setback
    else:
        setback = spacing_mm * 4
    src_setback = setback
    tgt_setback = setback

    def reach(dx, dy, p, n):
        return tuple(pads_reach(pcb_data, (p_net_id, n_net_id), (p, n), (s * dx, s * dy), config) for s in (1, -1))

    return {
        'src_center': (center_src_x, center_src_y),
        'src_dir': (src_dir_x, src_dir_y),
        'src_dir_synthesized': src_dir_synth,
        'src_setback': src_setback,
        'src_reach': reach(src_dir_x, src_dir_y, (p_src_x, p_src_y), (n_src_x, n_src_y)),
        'tgt_center': (center_tgt_x, center_tgt_y),
        'tgt_dir': (tgt_dir_x, tgt_dir_y),
        'tgt_dir_synthesized': tgt_dir_synth,
        'tgt_setback': tgt_setback,
        'tgt_reach': reach(tgt_dir_x, tgt_dir_y, (p_tgt_x, p_tgt_y), (n_tgt_x, n_tgt_y)),
        'spacing_mm': spacing_mm,
    }


def _try_route_direction(src, tgt, pcb_data, config, obstacles, base_obstacles,
                         coord, layer_names, spacing_mm, p_net_id, n_net_id,
                         max_iterations_override=None, neighbor_stubs=None,
                         preferred_angles=None, direction_label=None, is_backward=False,
                         prox_h_cost=0, flip_source=False, flip_target=False,
                         forced_source_dir=None, forced_target_dir=None,
                         corridor_diag=None, steps=None):
    """
    Attempt to route a diff pair in one direction, in no more than STEPS by what the ground says; without, straight for the target for
    LOOK_STEPS, to see who stands in the way.

    corridor_diag: optional dict the caller owns; when the coupled launch fails
    at a terminal that a SINGLE track could still launch from, it is stamped with
    needs_fanout/fanout_diag (#764); and with seen where a whole search ended
    before its steps did: 'no way' where the ground of the two ends is apart,
    'all' where it went through all it could reach. Callers that omit it are unaffected.

    Args:
        preferred_angles: Optional (src_candidate, tgt_candidate) to use specific angles
                         from a previous probe instead of trying all combinations.
        flip_source/flip_target: Force the escape direction at the physical
                         source/target end to the opposite side (only valid for
                         bare-pad endpoints with synthesized directions). Used to
                         resolve polarity mismatches geometrically when polarity
                         fixing is disabled.
        forced_source_dir/forced_target_dir: Explicit (dx, dy) escape direction
                         for the physical source/target end, overriding stub or
                         synthesized directions. Used by multi-point diff pair
                         routing to continue a chain out the opposite side of a
                         terminal already used by a previous leg. A forced end
                         is never auto-flipped.

    Returns (route_data, iterations, blocked_cells, best_probe_combo) where:
        - route_data: dict with route info on success, None on failure
        - iterations: total iterations used
        - blocked_cells: list of blocked cells on failure
        - best_probe_combo: (src_idx, tgt_idx, src_candidate, tgt_candidate) when probing fails
    """
    p_src_gx, p_src_gy = src[0], src[1]
    n_src_gx, n_src_gy = src[2], src[3]
    src_layer = src[4]

    p_tgt_gx, p_tgt_gy = tgt[0], tgt[1]
    n_tgt_gx, n_tgt_gy = tgt[2], tgt[3]
    tgt_layer = tgt[4]

    # Get original stub positions (in mm)
    p_src_x, p_src_y = src[5], src[6]
    n_src_x, n_src_y = src[7], src[8]
    p_tgt_x, p_tgt_y = tgt[5], tgt[6]
    n_tgt_x, n_tgt_y = tgt[7], tgt[8]

    # Calculate via exclusion radius in grid units
    # When centerline places a via, P/N vias are offset by via_spacing perpendicular to path
    # via_spacing is larger than spacing_mm to ensure via-via clearance
    # We need to prevent centerline from returning near the via such that offset tracks would conflict
    # Use max track width for clearance since via connects layers with potentially different widths
    max_track_width = config.get_max_track_width()
    # P against N, as check_drc grades the pair's own vias and tracks (#1218)
    pn_clr = _own_via_clearance(config, p_net_id, n_net_id)
    track_via_clearance = (pn_clr + max_track_width / 2 + config.via_size / 2) * config.routing_clearance_margin
    min_via_spacing = config.via_size + pn_clr  # Minimum via center-to-center distance
    # ...and every layer's tracks at their own pitch (_layer_track_via_offset),
    # where the via placer will put them.
    min_via_spacing_for_track = max(track_via_clearance - spacing_mm,
                                    _layer_track_via_offset(config, pn_clr))
    via_spacing = max(spacing_mm, min_via_spacing / 2, min_via_spacing_for_track)
    # Exclusion calculation: if centerline is at position X, the N track is at X + spacing_mm
    # N via is at centerline_via + via_spacing
    # For N track to clear N via: (X + spacing_mm) must be track_via_clearance from (centerline_via + via_spacing)
    # So X must be (track_via_clearance + via_spacing - spacing_mm) away from centerline_via
    # Use larger radius to ensure escape path also keeps offset tracks clear of offset vias
    via_exclusion_mm = (track_via_clearance + via_spacing) * 2
    via_exclusion_radius = max(1, int(via_exclusion_mm / config.grid_step + 0.5))  # Round up

    # Get segments for P and N nets to find stub directions
    p_segments = [s for s in pcb_data.segments if s.net_id == p_net_id]
    n_segments = [s for s in pcb_data.segments if s.net_id == n_net_id]

    src_layer_name = layer_names[src_layer]
    tgt_layer_name = layer_names[tgt_layer]

    # Calculate centerline midpoints between P and N stubs
    center_src_x = (p_src_x + n_src_x) / 2
    center_src_y = (p_src_y + n_src_y) / 2
    center_tgt_x = (p_tgt_x + n_tgt_x) / 2
    center_tgt_y = (p_tgt_y + n_tgt_y) / 2

    # Degenerate pair: both terminal centers (nearly) coincide, so no pair
    # corridor exists - the centerline can only leave and loop back to its
    # own start, and the offset/connector geometry necessarily tangles
    # (neo6502 /D_P //D_N: USB-C row-join nets whose A and B pad pairs share
    # one midpoint). Refuse pair routing with a clear message; these nets
    # are jumpers and should be routed single-ended.
    center_dist = math.hypot(center_tgt_x - center_src_x, center_tgt_y - center_src_y)
    if center_dist < 2 * spacing_mm + config.grid_step:
        print(f"  Pair terminals nearly coincide (centers {center_dist:.2f}mm apart "
              f"< pair width {2 * spacing_mm:.2f}mm) - no pair corridor exists. "
              f"Route these nets single-ended (connector row-join).")
        return None, 0, [], None

    # Get escape directions at source and target (averaged stub directions, or
    # synthesized from pad geometry when the endpoints are bare pads)
    src_dir_x, src_dir_y, src_dir_synth = get_pair_end_direction(
        pcb_data, p_net_id, n_net_id, p_segments, n_segments,
        p_src_x, p_src_y, n_src_x, n_src_y, src_layer_name,
        other_center=(center_tgt_x, center_tgt_y))
    tgt_dir_x, tgt_dir_y, tgt_dir_synth = get_pair_end_direction(
        pcb_data, p_net_id, n_net_id, p_segments, n_segments,
        p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y, tgt_layer_name,
        other_center=(center_src_x, center_src_y))

    # Apply forced directions (physical source/target; this call's src/tgt are
    # swapped when routing backward). Forced ends are not synthesized and are
    # never auto-flipped.
    src_forced = forced_target_dir if is_backward else forced_source_dir
    tgt_forced = forced_source_dir if is_backward else forced_target_dir
    if src_forced is not None:
        src_dir_x, src_dir_y = src_forced
        src_dir_synth = False
    if tgt_forced is not None:
        tgt_dir_x, tgt_dir_y = tgt_forced
        tgt_dir_synth = False

    # Apply forced direction flips (physical source/target; this call's src/tgt
    # are swapped when routing backward). Only bare-pad (synthesized) ends can
    # flip - stub directions are fixed by existing copper.
    src_flip = flip_target if is_backward else flip_source
    tgt_flip = flip_source if is_backward else flip_target
    if src_flip:
        if not src_dir_synth:
            return None, 0, [], None
        src_dir_x, src_dir_y = -src_dir_x, -src_dir_y
    if tgt_flip:
        if not tgt_dir_synth:
            return None, 0, [], None
        tgt_dir_x, tgt_dir_y = -tgt_dir_x, -tgt_dir_y

    # Calculate setback distance (default to 4x spacing = 2x total P-N distance).
    # Computed BEFORE the pad-edge launch so the launch shift can be subtracted
    # from it (issue #166).
    if config.diff_pair_centerline_setback is not None:
        setback = config.diff_pair_centerline_setback
    else:
        setback = spacing_mm * 4  # Default: 4x the P-N half-spacing = 2x total P-N distance

    # Issue #165 root-cause 2 (routing side): for a long pad (USB-C, 1.45mm) the
    # terminal CENTER sits deep inside the pad, so the centerline setback point
    # lands within the pad's own copper (added as an obstacle) and the route can't
    # reach it. Launch the routing terminal from the pad EDGE nearest the escape
    # direction, so the setback sits in open space just past the pad. No-op for
    # stub/small terminals (their launch point isn't a pad center, or the edge ~
    # the center).
    # The launch moved toward the pad edge; pull the centerline setback in by the
    # same (averaged) amount so the setback POINT stays where a centre launch
    # would have put it, instead of being pushed a full pad-length further out
    # into a downstream blockage (issue #166 esp_prog). Floored so the setback
    # still clears the pad edge it launched from.
    _FAR = 10.0
    _setback_floor = getattr(config, 'diff_pair_setback_floor', None)
    if _setback_floor is None:
        _setback_floor = config.track_width / 2 + config.clearance

    def sets_out(ends, direction):
        """(P's point, N's point, the middle of the two, the setback from there,
        how far the pads reach back from there) of the pair that leaves the
        terminal ENDS towards DIRECTION."""
        at = [_pad_edge_launch(pcb_data, net, x, y, x + direction[0] * _FAR, y + direction[1] * _FAR, config)
              for net, (x, y) in zip((p_net_id, n_net_id), ends)]
        (px, py, p_shift), (nx, ny, n_shift) = at
        return ((px, py), (nx, ny), ((px + nx) / 2, (py + ny) / 2),
                max(_setback_floor, setback - (p_shift + n_shift) / 2), p_shift + n_shift)

    if direction_label and config.verbose:
        print(f"  Probing {direction_label}...")

    # Use base_obstacles for connector clearance checks if available
    # (connectors are single tracks that don't need diff pair extra clearance)
    connector_obstacles = base_obstacles if base_obstacles is not None else obstacles

    # Allow radius for finding open positions near blocked cells
    allow_radius = 2

    def legs_check(p, n):
        """Reject setback candidates whose per-half offset connector would clip
        the PARTNER terminal's escape via -- the own-net via the obstacle map
        excludes, which #165 would otherwise catch only after a full route
        (watchy USB_D)."""
        return _make_offset_connector_check(
            p, n, _terminal_escape_vias(pcb_data, p_net_id, n_net_id, p, n, config),
            spacing_mm, config, p_net_id, n_net_id)

    def launch(label, ends, direction, layer, may_turn):
        """All valid setback positions where the pair leaves the terminal ENDS
        towards DIRECTION, sorted by preference, scanning a ladder of radii
        (issue #90), free to switch to an open inner layer through the endpoint
        via (issue #195): (P's point, N's point, the middle of the two, the
        direction, the positions, found only by rotating it, the layer), and
        None; or None, and the cells that shut it in. MAY_TURN: where it cannot
        leave straight on that side it is asked for the opposite one, from the
        end of the pads there, before it leaves sideways."""
        aside = None
        for d in (direction, (-direction[0], -direction[1]))[:2 if may_turn else 1]:
            p, n, middle, near, behind = sets_out(ends, d)
            half = math.hypot(p[0] - n[0], p[1] - n[1]) / 2     # (for the ladder's geometric floor)
            check, shift = legs_check(p, n), max(0.0, setback - near)
            # Alternate launch layers reachable through the terminal's via/THT barrel,
            # common to both P and N so the pair can launch coupled there (issue #195).
            # Empty when the terminal isn't via-backed -> multilayer search degenerates
            # to the single-layer ladder (no behaviour change).
            both = list(zip((p_net_id, n_net_id), (p, n), ends))
            others = sorted(set.intersection(*(
                _endpoint_launch_layer_indices(pcb_data, net, *q, config) | _endpoint_launch_layer_indices(pcb_data, net, *end, config)
                for net, q, end in both)) - {layer})
            tips = [_on_its_barrel(pcb_data, net, q, end, config) for net, q, end in both] if others else [p, n]
            alt_from = None
            if tips != [p, n]:
                alt_from = ((tips[0][0] + tips[1][0]) / 2, (tips[0][1] + tips[1][1]) / 2, setback, 0.0, 0.0, legs_check(*tips))
            found, _, rotated, on = _find_open_positions_multilayer(
                *middle, *d, layer, others, near, half, label,
                layer_names, spacing_mm, config, obstacles, connector_obstacles, coord, neighbor_stubs,
                offset_check=check, launch_shift=shift, behind=behind, alt_from=alt_from)
            if found:
                at = (p, n, middle) if on == layer or alt_from is None else (*tips, alt_from[:2])
                aside = aside or (*at, d, found, rotated, on)
                if not rotated:
                    return (*at, d, found, rotated, on), None
        if aside is not None:
            return aside, None
        # #764: is this "no room" or "a fanout I do not build"? Re-probe single-ended.
        _diag = None if check.turned_away else _coupled_launch_needs_fanout(
            *middle, *d, layer, others, near, half, label,
            layer_names, config, connector_obstacles, coord, neighbor_stubs,
            pcb_data, p, n, p_net_id, n_net_id)
        if _diag:
            _record_needs_fanout(_diag, pcb_data, config,
                                 _net_name(pcb_data, p_net_id),
                                 _net_name(pcb_data, n_net_id), corridor_diag)
        return None, _collect_setback_blocked_cells(
            *middle, *d, layer, near, config, obstacles, connector_obstacles, coord)

    out, blocked = launch("source", ((p_src_x, p_src_y), (n_src_x, n_src_y)), (src_dir_x, src_dir_y), src_layer,
                          src_dir_synth and not src_flip)
    if out is None:
        return None, 0, blocked, None
    ((p_src_x, p_src_y), (n_src_x, n_src_y), (center_src_x, center_src_y), (src_dir_x, src_dir_y),
     src_candidates, src_rotated, src_layer) = out
    src_layer_name = layer_names[src_layer]
    out, blocked = launch("target", ((p_tgt_x, p_tgt_y), (n_tgt_x, n_tgt_y)), (tgt_dir_x, tgt_dir_y), tgt_layer,
                          tgt_dir_synth and not tgt_flip)
    if out is None:
        return None, 0, blocked, None
    ((p_tgt_x, p_tgt_y), (n_tgt_x, n_tgt_y), (center_tgt_x, center_tgt_y), (tgt_dir_x, tgt_dir_y),
     tgt_candidates, tgt_rotated, tgt_layer) = out
    tgt_layer_name = layer_names[tgt_layer]

    # Calculate turning radius in grid units
    min_radius_grid = config.min_turning_radius / config.grid_step

    # Calculate turn cost: arc length for 45° turn = r * π/4, scaled by 1000
    turn_cost = int(min_radius_grid * math.pi / 4 * 1000)

    # Create pose-based router for centerline
    # Double via cost since diff pairs place two vias per layer change
    # via_proximity_cost multiplies the graded (stub + layer) proximity cost at
    # via placement, same formula as the single-ended router (0 = no extra cost)
    # diff_pair_spacing is the P/N offset from centerline in grid units (for self-intersection prevention)
    # Use 2*spacing to prevent P/N tracks from crossing when centerline loops.
    # Flipped (opposite-side) attempts wrap around their endpoints, so give the
    # centerline extra self-clearance to keep the offset tracks from crossing
    # in the hairpin.
    # Flipped or forced-direction ends (multi-point chain continuations) may
    # need to wrap around their endpoint to approach from the far side
    wrapping = (src_flip or tgt_flip or src_rotated or tgt_rotated or
                src_forced is not None or tgt_forced is not None)
    spacing_multiplier = 3 if wrapping else 2
    diff_pair_spacing_grid = max(1, int(spacing_multiplier * spacing_mm / config.grid_step + 0.5))
    # Convert max_turn_angle from degrees to 45° units
    max_turn_units = int(config.max_turn_angle / 45.0 + 0.5)
    if wrapping:
        # Allow a full loop of cumulative turn so the smooth wrap is reachable
        # (the P/N crossing check rejects bad geometry)
        max_turn_units = max(max_turn_units, 8)

    # Calculate GND via spacing if enabled
    # GND via center = P/N track outer edge + clearance + via_radius
    # Use max track width for clearance since track width varies by layer
    gnd_via_perp_grid = 0
    gnd_via_along_grid = 0
    # (none is laid, and no room kept for one, where the pair's side of the board has no ground)
    _gnd_id = resolve_return_net_id(pcb_data, p_net_id)[0] if config.gnd_via_enabled else None
    if _gnd_id is not None:
        gnd_via_perp_mm, via_via_dist_mm, _ = _gnd_via_offsets(
            config, spacing_mm, _gnd_id, (p_net_id, n_net_id))
        gnd_via_perp_grid = coord.to_grid_dist(gnd_via_perp_mm)
        gnd_via_along_grid = coord.to_grid_dist(via_via_dist_mm)

    # Calculate vertical attraction parameters
    attraction_radius_grid = coord.to_grid_dist(config.vertical_attraction_radius) if config.vertical_attraction_radius > 0 else 0
    attraction_bonus = config.cell_cost(config.vertical_attraction_cost) if config.vertical_attraction_cost > 0 else 0

    # prox_h_cost is now passed as a parameter (checked before endpoint exemptions are set)

    pose_kwargs = dict(
        via_cost=config.via_cost_units() * 2,
        h_weight=config.heuristic_weight,
        turn_cost=turn_cost,
        min_radius_grid=min_radius_grid,
        via_proximity_cost=config.via_proximity_cost_int(),
        diff_pair_spacing=diff_pair_spacing_grid,
        max_turn_units=max_turn_units,
        gnd_via_perp_offset=gnd_via_perp_grid,
        gnd_via_along_offset=gnd_via_along_grid,
        vertical_attraction_radius=attraction_radius_grid,
        vertical_attraction_bonus=attraction_bonus,
        proximity_heuristic_cost=prox_h_cost,
    )
    # Per-layer bias (issue #193). Only pass layer_costs when they're non-uniform:
    # a default (all 1.0x) run then omits the kwarg, so it still works on an older
    # grid_router binary that predates PoseRouter layer-cost support (build_router.py
    # installs a prebuilt by default). 1000 == 1.0x in the int cost units.
    _layer_costs = config.get_layer_costs()
    if any(c != 1000 for c in _layer_costs):
        pose_kwargs['layer_costs'] = _layer_costs
    # #658 diff parity: forward the per-layer H/V direction preference the
    # single-ended router has always applied. Only passed when armed, so an
    # older grid_router binary (pre-0.21.1) still constructs.
    _dirs = config.get_layer_direction_preferences()
    if _dirs and config.direction_preference_cost > 0:
        pose_kwargs['layer_direction_preferences'] = _dirs
        pose_kwargs['direction_preference_cost'] = \
            config.direction_preference_cost
    import os as _dbgos
    if _dbgos.environ.get('KICAD_DIFF_DIRS_DEBUG'):
        print(f"  [dirs-debug] PoseRouter site1: dirs={_dirs} "
              f"cost={config.direction_preference_cost}")
    pose_router = PoseRouter(**pose_kwargs)

    # Route using pose-based A* with Dubins heuristic
    # Use 8x iterations for diff pairs due to larger pose-based search space
    # Pass via spacing in grid units so router can check P/N via positions
    via_spacing_grid = _via_probe_cells(via_spacing, config)
    max_iters = max_iterations_override if max_iterations_override is not None else steps or min(LOOK_STEPS, config.max_iterations)

    # Try angle combinations - only during probe phase (max_iterations_override set)
    # During full search, use preferred_angles if provided, otherwise best angle
    is_probe = max_iterations_override is not None
    total_iterations = 0
    last_blocked_cells = []

    # Determine which angle combinations to try
    if preferred_angles is not None:
        # Full search with specific angles from probe
        src_combos = [preferred_angles[0]]
        tgt_combos = [preferred_angles[1]]
    elif is_probe:
        # Probe: try angles in order, stop when one works (succeeds or reaches max iter)
        src_combos = src_candidates[:3]
        tgt_combos = tgt_candidates[:3]
    else:
        # Full search without preferred angles: use best by separation
        src_combos = src_candidates[:1]
        tgt_combos = tgt_candidates[:1]

    # Helper to build route_data dict (wraps module-level function with closure vars)
    def make_route_data(pose_path, src_actual_dir, tgt_actual_dir, src_angle, tgt_angle, gnd_via_dirs=None):
        rd = _build_route_data(pose_path, src_actual_dir, tgt_actual_dir, src_angle, tgt_angle, gnd_via_dirs)
        # Record which physical ends have synthesized (flippable) directions,
        # for the polarity flip retry in route_diff_pair_with_obstacles, and
        # the base escape directions actually used (after any flips), for
        # multi-point chain side tracking
        if is_backward:
            rd['source_dir_synthesized'] = tgt_dir_synth
            rd['target_dir_synthesized'] = src_dir_synth
            rd['source_base_dir'] = (tgt_dir_x, tgt_dir_y)
            rd['target_base_dir'] = (src_dir_x, src_dir_y)
        else:
            rd['source_dir_synthesized'] = src_dir_synth
            rd['target_dir_synthesized'] = tgt_dir_synth
            rd['source_base_dir'] = (src_dir_x, src_dir_y)
            rd['target_base_dir'] = (tgt_dir_x, tgt_dir_y)
        return rd

    def _build_route_data(pose_path, src_actual_dir, tgt_actual_dir, src_angle, tgt_angle, gnd_via_dirs=None):
        return _make_route_data(
            pose_path, p_src_x, p_src_y, n_src_x, n_src_y,
            p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y,
            src_dir_x, src_dir_y, tgt_dir_x, tgt_dir_y,
            src_actual_dir, tgt_actual_dir,
            center_src_x, center_src_y, center_tgt_x, center_tgt_y,
            via_spacing, src_angle, tgt_angle, gnd_via_dirs
        )

    # Helper to setup and run a single route attempt
    def try_route(src_cand, tgt_cand, is_probe_attempt=False):
        s_gx, s_gy, s_dx, s_dy, s_ang, _ = src_cand
        t_gx, t_gy, t_dx, t_dy, t_ang, _ = tgt_cand

        # During probe, clear previous attempt's cells to keep each attempt independent
        if is_probe_attempt:
            obstacles.clear_allowed_cells()
            obstacles.clear_source_target_cells()

        # Add allowed cells around source and target
        # #800: two crossings instead of 2*(2r+1)^2. The two blocks were
        # interleaved cell-by-cell; `allowed_cells` is a SET, so emitting one
        # block then the other admits the identical set.
        obstacles.add_allowed_rect(s_gx - allow_radius, s_gy - allow_radius,
                                   s_gx + allow_radius, s_gy + allow_radius)
        obstacles.add_allowed_rect(t_gx - allow_radius, t_gy - allow_radius,
                                   t_gx + allow_radius, t_gy + allow_radius)
        obstacles.add_source_target_cell(s_gx, s_gy, src_layer)
        obstacles.add_source_target_cell(t_gx, t_gy, tgt_layer)

        s_theta = direction_to_theta_idx(s_dx, s_dy)
        t_theta = direction_to_theta_idx(-t_dx, -t_dy)

        asked = (s_gx, s_gy, src_layer, s_theta, t_gx, t_gy, tgt_layer, t_theta, max_iters, bool(steps), via_spacing_grid, src[:4], tgt[:4],
                 tuple((k, tuple(v) if isinstance(v, list) else v) for k, v in pose_kwargs.items()))
        got = None if _searched is None else _searched.get(asked)
        if got is None:
            tick()
            # (a whole search goes by what the ground leaves to the target; a probe only looks whether the ends open, a look who shuts them in)
            guide = PoseGuide(t_gx, t_gy, tgt_layer, s_gx, s_gy, src_layer, via_spacing_grid, GUIDE_WEIGHT) if steps else None
            path, iters, blocked, gnd_via_dirs = pose_router.route_pose_with_frontier(
                obstacles, s_gx, s_gy, src_layer, s_theta,
                t_gx, t_gy, tgt_layer, t_theta,
                max_iters, diff_pair_via_spacing=via_spacing_grid, guide=guide
            )
            seen = None if guide is None or path is not None or iters >= max_iters else 'no way' if iters == 0 else 'all'
            got = path, iters + (guide.size() if guide is not None else 0), blocked, gnd_via_dirs, seen       # (the guide's steps cost what the search's do)
            if _searched is not None:
                _searched[asked] = got
        path, iters, blocked, gnd_via_dirs, seen = got[0] and list(got[0]), *got[1:]
        if seen and corridor_diag is not None:
            corridor_diag['seen'] = seen
        return path, iters, blocked, (s_dx, s_dy), (t_dx, t_dy), s_ang, t_ang, gnd_via_dirs

    # Select best angles - during probe, try angles sequentially until one works
    selected_src = src_combos[0]
    selected_tgt = tgt_combos[0]

    # When routing backward, the "source" in routing terms is the physical target
    # Use physical terminology: source = physical source end, target = physical target end
    first_label = "target" if is_backward else "source"
    second_label = "source" if is_backward else "target"

    if is_probe:
        # Probe angles at the routing source (first endpoint we're routing from)
        # Track the best individual iteration count (not sum) for accurate reporting
        found_first = False
        first_blocked_cells = []
        best_first_iters = 0
        if len(src_combos) > 1:
            for src_cand in src_combos:
                path, iters, blocked, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs = try_route(src_cand, tgt_combos[0], is_probe_attempt=True)
                total_iterations += iters
                best_first_iters = max(best_first_iters, iters)

                if path is not None:
                    return make_route_data(path, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs), iters, [], None
                if iters >= max_iters:
                    selected_src = src_cand
                    found_first = True
                    if config.verbose:
                        print(f"    {first_label} {src_cand[4]:+.1f}° OK ({iters} iters)")
                    break
                if config.verbose:
                    print(f"    {first_label} {src_cand[4]:+.1f}° blocked ({iters} iters)")
                # Collect blocked cells from this attempt
                first_blocked_cells.extend(blocked)

            if not found_first:
                # All source angles blocked - return probe_blocked state for rip-up
                # Return best individual iteration count, not sum
                return None, best_first_iters, first_blocked_cells, ('probe_blocked', 'first', selected_src, selected_tgt)
        else:
            # Only one source option - still need to test it (don't assume it works)
            path, iters, blocked, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs = try_route(src_combos[0], tgt_combos[0], is_probe_attempt=True)
            total_iterations += iters
            best_first_iters = iters

            if path is not None:
                return make_route_data(path, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs), iters, [], None
            if iters >= max_iters:
                if config.verbose:
                    print(f"    {first_label} {src_combos[0][4]:+.1f}° OK ({iters} iters)")
                found_first = True
            else:
                if config.verbose:
                    print(f"    {first_label} {src_combos[0][4]:+.1f}° blocked ({iters} iters)")
                first_blocked_cells.extend(blocked)
                return None, iters, first_blocked_cells, ('probe_blocked', 'first', selected_src, selected_tgt)

        # Probe angles at the routing target (second endpoint)
        found_second = False
        second_blocked_cells = []
        best_second_iters = 0
        if len(tgt_combos) > 1:
            for tgt_cand in tgt_combos:
                path, iters, blocked, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs = try_route(selected_src, tgt_cand, is_probe_attempt=True)
                total_iterations += iters
                best_second_iters = max(best_second_iters, iters)

                if path is not None:
                    return make_route_data(path, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs), best_first_iters + iters, [], None
                if iters >= max_iters:
                    selected_tgt = tgt_cand
                    found_second = True
                    if config.verbose:
                        print(f"    {second_label} {tgt_cand[4]:+.1f}° OK ({iters} iters)")
                    break
                if config.verbose:
                    print(f"    {second_label} {tgt_cand[4]:+.1f}° blocked ({iters} iters)")
                # Collect blocked cells from this attempt
                second_blocked_cells.extend(blocked)

            if not found_second:
                # All target angles blocked - return probe_blocked state for rip-up
                # Return best individual iteration count (min of source success and best target attempt)
                return None, min(best_first_iters, best_second_iters), second_blocked_cells, ('probe_blocked', 'second', selected_src, selected_tgt)
        else:
            # Only one target option - if source had multiple combos, we need to test selected_src with this target
            if len(src_combos) > 1:
                path, iters, blocked, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs = try_route(selected_src, tgt_combos[0], is_probe_attempt=True)
                total_iterations += iters
                best_second_iters = iters

                if path is not None:
                    return make_route_data(path, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs), best_first_iters + iters, [], None
                if iters >= max_iters:
                    if config.verbose:
                        print(f"    {second_label} {tgt_combos[0][4]:+.1f}° OK ({iters} iters)")
                else:
                    if config.verbose:
                        print(f"    {second_label} {tgt_combos[0][4]:+.1f}° blocked ({iters} iters)")
                    second_blocked_cells.extend(blocked)
                    return None, min(best_first_iters, iters), second_blocked_cells, ('probe_blocked', 'second', selected_src, selected_tgt)
            else:
                # Both source and target have only 1 option - we already tested this in source section
                # best_first_iters already has the iteration count from that test
                best_second_iters = best_first_iters
                if config.verbose:
                    print(f"    {second_label} {tgt_combos[0][4]:+.1f}° OK ({best_first_iters} iters)")

        # Return selected angles for full search
        # Return the best iteration count from the successful probes (min of source and target)
        # This represents what the selected combo achieved
        best_probe_iters = min(best_first_iters, best_second_iters)
        return None, best_probe_iters, [], (0, 0, selected_src, selected_tgt)

    # Non-probe: run single route attempt with selected angles
    # Clear any leftover cells from probing and set up fresh for full search
    obstacles.clear_allowed_cells()
    obstacles.clear_source_target_cells()

    src_gx, src_gy, src_actual_dir_x, src_actual_dir_y, src_angle, src_dist = selected_src
    tgt_gx, tgt_gy, tgt_actual_dir_x, tgt_actual_dir_y, tgt_angle, tgt_dist = selected_tgt

    if src_angle != 0 or tgt_angle != 0:
        # Use physical terminology (routing src/tgt swap when backward)
        src_label = "target" if is_backward else "source"
        tgt_label = "source" if is_backward else "target"
        print(f"  {src_label.capitalize()} setback: {src_angle:+.1f}°, {tgt_label} setback: {tgt_angle:+.1f}°")

    src_theta_idx = direction_to_theta_idx(src_actual_dir_x, src_actual_dir_y)
    tgt_theta_idx = direction_to_theta_idx(-tgt_actual_dir_x, -tgt_actual_dir_y)
    print(f"  Pose routing: src_theta={src_theta_idx} ({src_actual_dir_x:.2f},{src_actual_dir_y:.2f}), tgt_theta={tgt_theta_idx} (arriving from {-tgt_actual_dir_x:.2f},{-tgt_actual_dir_y:.2f})")

    path, iters, blocked, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs = try_route(selected_src, selected_tgt)
    total_iterations += iters

    if path is not None:
        return make_route_data(path, src_dir, tgt_dir, s_ang, t_ang, gnd_dirs), total_iterations, [], None
    return None, total_iterations, blocked, None


def _routed_length(result: dict) -> float:
    """Total length of a route result's new segments, for comparing polarity
    resolution candidates."""
    return sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
               for s in result.get('new_segments', []))


def _ladder_failure_text(result, pcb_data=None) -> str:
    """Why one polarity-resolution candidate (#142) failed, from its route
    result, for the ladder's verdict line (#1576): the rejection the
    candidate printed above it, in a few words."""
    if not result:
        return 'no usable endpoints'
    if result.get('intra_pair_short'):
        gap = result.get('intra_pair_gap')
        return 'intra-pair clearance' + (f' (P and N {gap:.4f}mm apart)'
                                         if gap is not None else '')
    if result.get('pn_crossing'):
        return 'P/N tracks cross'
    if result.get('graze_area'):
        return result['graze_area']
    if result.get('connector_graze'):
        nid = result.get('graze_net_id')
        net = (getattr(pcb_data, 'nets', None) or {}).get(nid) if nid is not None else None
        return f"grazes foreign copper{f' (net {net.name})' if net is not None else ''}"
    if result.get('needs_fanout'):
        return 'no escape for the pair (needs a coupled fanout)'
    if result.get('probe_blocked'):
        return 'no escape path'
    return 'no route found'


def _pn_tracks_cross(new_segments, p_net_id: int, n_net_id: int) -> bool:
    """Check whether any P segment crosses (or touches) any N segment on the
    same layer. Used to validate flipped-polarity retry routes, which can wrap
    around far enough that the offset tracks cross."""
    p_segs = [s for s in new_segments if s.net_id == p_net_id]
    n_segs = [s for s in new_segments if s.net_id == n_net_id]
    for ps in p_segs:
        for ns in n_segs:
            if ps.layer != ns.layer:
                continue
            if segments_intersect_tuple((ps.start_x, ps.start_y), (ps.end_x, ps.end_y),
                                        (ns.start_x, ns.start_y), (ns.end_x, ns.end_y)):
                return True
    return False


def _pn_tracks_cross_full(new_segments, pcb_data, p_net_id, n_net_id,
                          p_swap_positions=None, n_swap_positions=None):
    """Crossing check over the pair's FULL copper: the route's new segments PLUS
    the existing pcb_data segments it connects to (source escape stubs and the
    synthesized bare-pad target stubs). A bare-pad target swap injects P/N stubs
    into pcb_data before routing, so a crossing between the route and one of those
    stubs is invisible to new_segments alone (issue #142).

    When p_swap_positions / n_swap_positions are given, segments touching those
    positions are evaluated with P/N EXCHANGED - i.e. as the PENDING polarity swap
    (apply_polarity_swap, run later by the caller) will leave them. That lets a
    swap route's post-relabel self-crossing be detected here, before the swap is
    physically applied to the segments."""
    seg_ids = {id(s) for s in new_segments}
    segs = list(new_segments) + [s for s in pcb_data.segments
                                 if s.net_id in (p_net_id, n_net_id) and id(s) not in seg_ids]
    pp = p_swap_positions or set()
    nn = n_swap_positions or set()

    def eff_net(s):
        sk = pos_key(s.start_x, s.start_y)
        ek = pos_key(s.end_x, s.end_y)
        if s.net_id == p_net_id and (sk in pp or ek in pp):
            return n_net_id
        if s.net_id == n_net_id and (sk in nn or ek in nn):
            return p_net_id
        return s.net_id

    p_segs = [s for s in segs if eff_net(s) == p_net_id]
    n_segs = [s for s in segs if eff_net(s) == n_net_id]
    for ps in p_segs:
        for ns in n_segs:
            if ps.layer != ns.layer:
                continue
            if segments_intersect_tuple((ps.start_x, ps.start_y), (ps.end_x, ps.end_y),
                                        (ns.start_x, ns.start_y), (ns.end_x, ns.end_y)):
                return True
    return False


def _pn_crossing_points(new_segments, pcb_data, p_net_id, n_net_id):
    """Where P and N cross on one layer, over the pair's full copper as
    _pn_tracks_cross_full reads it (the new segments and the pair's copper
    already on the board): one point per crossing pair of segments."""
    seg_ids = {id(s) for s in new_segments}
    segs = list(new_segments) + [s for s in pcb_data.segments
                                 if s.net_id in (p_net_id, n_net_id) and id(s) not in seg_ids]
    p_segs = [s for s in segs if s.net_id == p_net_id]
    n_segs = [s for s in segs if s.net_id == n_net_id]
    out = []
    for ps in p_segs:
        a, b = (ps.start_x, ps.start_y), (ps.end_x, ps.end_y)
        for ns in n_segs:
            if ps.layer != ns.layer:
                continue
            c, d = (ns.start_x, ns.start_y), (ns.end_x, ns.end_y)
            if not segments_intersect_tuple(a, b, c, d):
                continue
            rx, ry = b[0] - a[0], b[1] - a[1]
            sx, sy = d[0] - c[0], d[1] - c[1]
            den = rx * sy - ry * sx
            if abs(den) < 1e-12:
                # collinear touch: midway between the nearest two endpoints
                q, r = min(((q, r) for q in (a, b) for r in (c, d)),
                           key=lambda qr: math.hypot(qr[0][0] - qr[1][0], qr[0][1] - qr[1][1]))
                out.append(((q[0] + r[0]) / 2, (q[1] + r[1]) / 2))
                continue
            u = ((c[0] - a[0]) * sy - (c[1] - a[1]) * sx) / den
            out.append((a[0] + u * rx, a[1] + u * ry))
    return out


def _pending_swap(pcb_data, swap_info):
    """A pending polarity pad swap (`apply_polarity_swap`, run later by the
    caller), read before it is applied: (P positions, N positions, view).

    The stub copper at the P positions takes N's net and the reverse. `view`
    is a shallow copy of `pcb_data` showing the board as the swap leaves it --
    that copper and the two target pads carry their post-swap nets, as
    copies, and the view owns its run caches -- so a check that judges the
    swap route's copper against foreign copper reads the nets the board will
    have (#1830). None when the route carries no swap."""
    if not swap_info:
        return None
    import copy
    from polarity_swap import pending_swap_targets
    from bga_fanout.rotate_frame import _is_run_cache
    p_net_id, n_net_id = swap_info['p_net_id'], swap_info['n_net_id']
    pp, nn, pad_p, pad_n = pending_swap_targets(pcb_data, swap_info)

    def _after(item, net_id):
        out = copy.copy(item)
        out.net_id = net_id
        return out

    def _seg_net(s):
        if s.net_id == p_net_id and (pos_key(s.start_x, s.start_y) in pp
                                     or pos_key(s.end_x, s.end_y) in pp):
            return n_net_id
        if s.net_id == n_net_id and (pos_key(s.start_x, s.start_y) in nn
                                     or pos_key(s.end_x, s.end_y) in nn):
            return p_net_id
        return s.net_id

    def _via_net(v):
        if v.net_id == p_net_id and pos_key(v.x, v.y) in pp:
            return n_net_id
        if v.net_id == n_net_id and pos_key(v.x, v.y) in nn:
            return p_net_id
        return v.net_id

    view = copy.copy(pcb_data)
    for k in [k for k in vars(view) if _is_run_cache(k)]:
        delattr(view, k)
    view.segments = [s if _seg_net(s) == s.net_id else _after(s, _seg_net(s))
                     for s in pcb_data.segments]
    view.vias = [v if _via_net(v) == v.net_id else _after(v, _via_net(v))
                 for v in pcb_data.vias]
    if pad_p is not None and pad_n is not None:
        pads_by_net = dict(pcb_data.pads_by_net)
        for net in (p_net_id, n_net_id):
            pads_by_net[net] = [q for q in pads_by_net.get(net, ())
                                if q is not pad_p and q is not pad_n]
        for pad, other in ((pad_p, pad_n), (pad_n, pad_p)):
            after = _after(pad, other.net_id)
            after.net_name = other.net_name
            pads_by_net[other.net_id].append(after)
        view.pads_by_net = pads_by_net
    return pp, nn, view


class _Near:
    """Items standing in boxes, asked for the ones near a track.

    A new piece of a pair is measured against foreign copper item by item, and
    all but a few of a board's items are nowhere near it. ``boxes``: per item
    (x0, y0, x1, y1, how far out it is measured, half a track's width not
    counted). `of` gives every item within that of the track's own box, in the
    order they came; which of them are too near is the caller's to say."""

    def __init__(self, items, boxes):
        self.items = items
        self.boxes = np.array(boxes, dtype=float).reshape(-1, 5)

    def of(self, seg):
        x0, y0, x1, y1, out = self.boxes.T
        out = out + seg.width / 2 + 1e-6
        return [self.items[i] for i in np.flatnonzero(
            (x0 - out <= max(seg.start_x, seg.end_x)) & (x1 + out >= min(seg.start_x, seg.end_x))
            & (y0 - out <= max(seg.start_y, seg.end_y)) & (y1 + out >= min(seg.start_y, seg.end_y)))]


def _connector_grazes_foreign_copper(new_segments, pcb_data, p_net_id, n_net_id, config):
    """Issue #165: the pair's connector/setback segments are clearance-checked
    during routing against an obstacle map that excludes BOTH halves of the pair,
    so a connector can graze the PARTNER net's pad/via (or other foreign copper)
    completely unseen (e.g. a USB-C P connector cutting across the adjacent N pad,
    or grazing the partner's underpad escape via).

    Re-validate the final P/N geometry against every foreign pad, via AND track (any
    not on this pair's own nets, which includes the partner net's copper) using
    check_drc's geometry at KiCad's own tolerance (0.5 um), so a graze reported here
    is one KiCad would also flag - not tight-but-legal packing sitting at clearance.
    (5 % of the clearance was forgiven, and 0.05 MM at a track: over eleven
    boards six routes passed that KiCad would have reported.)

    The TRACK check (issue #246) matters because the pose router only validates the
    diff-pair CENTERLINE cell during routing -- the P/N OFFSET tracks are generated
    geometrically (create_parallel_path_from_float) and the standard connector/setback
    is centerline-only -- so an offset or a hybrid leg can graze or CROSS an already-
    committed foreign track unseen (D2's offset across D3's committed leg). A foreign
    TRACK excludes BOTH pair nets (the pair's own P/N legitimately run at diff_pair_gap,
    tighter than clearance); the pad/via checks instead exclude only the segment's own
    net so the PARTNER's pad/via is still caught (#165/#241).

    A pad-swap route is judged on the board its pending swap leaves (#1830):
    pass `_pending_swap`'s view as `pcb_data`. P lands on the pad that is N's
    until the swap, so judged on the board as it stands every such route
    grazed the partner's pad; on the view P passing the pad N will own still
    grazes.

    Asked last: the areas where the board allows no track (`_keepout_gate`, as
    every other track is asked). The pair map keeps the CENTRELINE out of one,
    but the ways from the pads to it are laid here: from a wide pad's edge one ran
    5 mm straight through a part's area.

    Returns (kind, obj, segment, overlap_mm) where kind is 'pad', 'via', 'track'
    or 'area' (its obj has no net and says why), or None.
    """
    from types import SimpleNamespace
    from check_drc import check_pad_segment_overlap, check_via_segment_overlap
    from single_ended_routing import _keepout_gate
    from geometry_utils import via_on_layer

    own = (p_net_id, n_net_id)
    pair_segs = [s for s in new_segments if s.net_id in own]
    if not pair_segs:
        return None

    again = getattr(config, 'pair_laid_again', False)
    routing_layers = _routing_copper_layers(pcb_data, config)
    clearance = config.clearance
    # Cross-class aware (#439): the required spacing to a foreign via/track is
    # config.obstacle_clearance(foreign_net), not the flat base clearance -- so a
    # foreign WIDER-class via/track is validated at its real spacing (this gate
    # previously used only config.clearance). Falls back to the base clearance
    # when the config carries no net-clearance map.
    # A foreign PAD is priced as check_drc grades this track against it
    # (#1574): `pad_pair_clearance` -- the two nets' classes, a class/type-
    # scoped .kicad_dru rule that names the pad (`B.Type == 'Pad'`, #1491)
    # with the layer rule in file order, then the pad's override. The stamp
    # value `obstacle_clearance` asks the scoped channel about tracks and
    # vias only, so it priced a class-to-pad rule at the class value: a pair
    # at class 0.5 under a 0.2 pad rule was rejected for copper KiCad
    # accepts, and a 0.4 pad rule over a 0.2 class went unseen.
    _oc = getattr(config, 'obstacle_clearance', None)
    _lc = getattr(config, 'layer_clearance', None)
    _cpv = getattr(config, 'coupled_pair_value', None)
    # The coarse pad prefilter's radius: every pair value is at most this,
    # and a pad's override (which replaces it) is added per pad.
    _pad_reach = config.max_pair_clearance()

    def _pair_value(net_a, net_b, kind, layer):
        return _cpv(net_a, net_b, kind, layer) if _cpv is not None else None

    def _obs_clr(net_id, layer=None):
        v = _oc(net_id) if _oc is not None else clearance
        # #498: the pair copper meets every foreign obstacle ON the seg's layer,
        # so a .kicad_dru rule for that layer replaces the net/class value.
        if layer is not None and _lc is not None:
            v = _lc(layer, v)
        return v
    pads_by_net = getattr(pcb_data, 'pads_by_net', None) or {}
    vias = getattr(pcb_data, 'vias', None) or []
    # Foreign tracks (not on either pair net), by layer.
    foreign_tracks_by_layer = {seg.layer: [] for seg in pair_segs}
    for o in (getattr(pcb_data, 'segments', None) or []):
        if o.net_id not in own and o.layer in foreign_tracks_by_layer:
            foreign_tracks_by_layer[o.layer].append(o)

    # The items near each piece, picked by their boxes: no value a piece is held
    # to is above `_most`, and a pad's override is counted per pad.
    _most = max([_pad_reach, *(_obs_clr(n, layer) for layer, its in foreign_tracks_by_layer.items()
                               for n in {o.net_id for o in (*vias, *its)})])
    _wide = max(s.width for s in pair_segs)
    near_pads = _Near(
        [(net, pad) for net, pads in pads_by_net.items() for pad in pads],
        [(pad.global_x, pad.global_y, pad.global_x, pad.global_y,
          max(_most, config.pad_override_clearance(0.0, pad)) + max(pad.size_x, pad.size_y) / 2)
         for pads in pads_by_net.values() for pad in pads])
    near_vias = _Near(vias, [(v.x, v.y, v.x, v.y, _most + v.size / 2) for v in vias])
    near_tracks = {
        layer: _Near(its, [(min(o.start_x, o.end_x), min(o.start_y, o.end_y), max(o.start_x, o.end_x),
                            max(o.start_y, o.end_y), _most + (getattr(o, 'width', 0) or _wide) / 2) for o in its])
        for layer, its in foreign_tracks_by_layer.items()}

    for seg in pair_segs:
        sxmin, sxmax = min(seg.start_x, seg.end_x), max(seg.start_x, seg.end_x)
        symin, symax = min(seg.start_y, seg.end_y), max(seg.start_y, seg.end_y)
        # vs foreign pads (includes the partner net's pads)
        for pad_net, pad in near_pads.of(seg):
            if pad_net == seg.net_id:
                continue  # the connector legitimately lands on its own-net pad
            # Coarse bounding-box reject before pricing the pad and the
            # exact rect-distance test.
            pm = (max(_pad_reach, config.pad_override_clearance(0.0, pad))
                  + seg.width / 2 + max(pad.size_x, pad.size_y) / 2)
            if (pad.global_x < sxmin - pm or pad.global_x > sxmax + pm or
                    pad.global_y < symin - pm or pad.global_y > symax + pm):
                continue
            # the partner's pad: at a rule binding P against N where one
            # does (#1293 / #1526 / #1542), as check_drc grades it
            _cv = (_pair_value(seg.net_id, pad_net, 'pad', seg.layer)
                   if pad_net in own else None)
            # per-pad override (#326) REPLACES the pair value (KiCad, measured)
            pc = (config.pad_override_clearance(_cv, pad, layer=seg.layer) if _cv is not None
                  else config.pad_pair_clearance(pad, seg.net_id, seg.layer,
                                                 other_type='track'))
            hit, overlap, _ = check_pad_segment_overlap(
                pad, seg, pc, routing_layers, 0.05 if again else KICAD_DRC_EPSILON_MM / max(pc, 1e-9))
            if hit:
                return ('pad', pad, seg, overlap)
        # vs foreign vias (includes the partner net's escape/underpad vias)
        for via in near_vias.of(seg):
            if via.net_id == seg.net_id:
                continue  # the connector legitimately lands on its own-net via
            if not via_on_layer(via, seg.layer):
                continue  # a blind/micro via has no copper on this layer
            vclr = _obs_clr(via.net_id, seg.layer)
            if via.net_id in own:
                _cv = _pair_value(seg.net_id, via.net_id, 'layer', seg.layer)
                if _cv is not None:
                    vclr = _cv
            vm = vclr + seg.width / 2 + via.size / 2
            if (via.x < sxmin - vm or via.x > sxmax + vm or
                    via.y < symin - vm or via.y > symax + vm):
                continue
            hit, overlap = check_via_segment_overlap(
                via, seg, vclr, 0.05 if again else KICAD_DRC_EPSILON_MM / max(vclr, 1e-9))
            if hit:
                return ('via', via, seg, overlap)
        # vs foreign tracks on the same layer (issue #246)
        for o in near_tracks[seg.layer].of(seg):
            ow = o.width if getattr(o, 'width', 0) else seg.width
            need = _obs_clr(o.net_id, seg.layer) + seg.width / 2 + ow / 2 - (0.05 if again else KICAD_DRC_EPSILON_MM)
            if need <= 0:
                continue
            if (max(o.start_x, o.end_x) < sxmin - need or
                    min(o.start_x, o.end_x) > sxmax + need or
                    max(o.start_y, o.end_y) < symin - need or
                    min(o.start_y, o.end_y) > symax + need):
                continue
            d = _seg_seg_distance(seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                                  o.start_x, o.start_y, o.end_x, o.end_y)
            if d < need:
                return ('track', o, seg, need - d)
    gate = _keepout_gate(pcb_data)
    if gate is not None and gate(segments=pair_segs):
        for seg in pair_segs:
            why = gate(segments=[seg])
            if why:
                return ('area', SimpleNamespace(net_id=None, why=why), seg, 0.0)
    return None


# #2077: a P/N transition via is graded where it LANDS, to KiCad's own
# epsilon. The pose router clears each via site on the grid (whole cells off
# the centreline), but _process_via_positions lays the vias at the exact
# _pair_via_offset, off the grid, so a site the router cleared can put a via
# inside a foreign item's clearance. There is no grid quantisation left to
# forgive at the landing: the positions are the ones written.
_VIA_LANDING_TOL = 0.0005

#: Re-routes a pair may take with its rejected via sites blocked (#2077)
#: before the rejection stands.
_VIA_SITE_ROUNDS = 4


def _via_item_shortfall(x, y, via, kind, obj, config, routing_layers, own=()):
    """mm by which ``via`` (its size, drill, net and layer span), laid at
    (x, y), falls short of what check_drc / KiCad grade it at against one
    board item -- ``kind`` 'via', 'pad' or 'track' -- or 0.0 (#2077). Only
    an item with copper on a layer the via spans meets it: a micro via's
    span (#1842) is not the whole stack.

    Copper is priced as the segment gate prices it (`pair_clearance`, a pad's
    `pad_pair_clearance`, the partner at a rule binding the pair), plus the
    `.kicad_dru` hole_clearance growth (`via_hole_extra`) and the board's
    copper-to-hole floor from either hole. Hole-to-hole is net-blind, as the
    fab rule is (#671): an own-net drill counts too, unless it is the via's
    own position (a re-emitted via)."""
    from check_drc import point_to_pad_distance, npth_via_clearance, _expand_cu
    from geometry_utils import via_on_layer, point_to_segment_distance
    h2h = max(getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0, 0.0)
    hc = max(getattr(config, 'via_hole_clearance', 0.0) or 0.0,
             getattr(config, 'hole_clearance', 0.0) or 0.0)
    net_id = via.net_id
    r, dr = via.size / 2.0, (via.drill or 0.0) / 2.0
    short = 0.0
    if kind == 'via':
        if not any(via_on_layer(obj, l) and via_on_layer(via, l)
                   for l in routing_layers):
            return short
        d = math.hypot(x - obj.x, y - obj.y)
        odr = (getattr(obj, 'drill', 0.0) or 0.0) / 2.0
        osz = (getattr(obj, 'size', 0.0) or 0.0) / 2.0
        if obj.net_id != net_id:
            clr = config.pair_clearance(net_id, obj.net_id, kind='stack')
            clr += config.via_hole_extra(clr, other_via=obj)
            short = max(short, r + osz + clr - d)
            if hc > 0:
                short = max(short, dr + hc + osz - d, odr + hc + r - d)
        if odr > 0 and (obj.net_id != net_id or d > 1e-3):
            short = max(short, dr + odr + h2h - d)
        return short
    if kind == 'pad':
        pad = obj
        if not any(l.endswith('.Cu') and via_on_layer(via, l)
                   for l in _expand_cu(pad.layers or [], routing_layers)):
            return short
        if pad.drill and pad.drill > 0:
            from kicad_parser import pad_drill_capsule
            (ax, ay), (bx, by), prad = pad_drill_capsule(pad)
            dh = point_to_segment_distance(x, y, ax, ay, bx, by)
            if pad.net_id != net_id or dh > 1e-3:
                short = max(short, dr + prad + h2h - dh)
            if pad.pad_type == 'np_thru_hole' and pad.net_id != net_id:
                clr = config.pair_clearance(net_id, pad.net_id, kind='stack')
                short = max(short, r + prad + npth_via_clearance(
                    getattr(pad, 'local_clearance', 0.0), clr, hc) - dh)
        if pad.pad_type == 'np_thru_hole' or pad.net_id == net_id:
            return short
        cv = (config.coupled_pair_value(net_id, pad.net_id, 'stack')
              if pad.net_id in own else None)
        pc = (config.pad_override_clearance(cv, pad) if cv is not None else
              config.pad_pair_clearance(pad, net_id, other_type='via'))
        pc += config.via_hole_extra(pc, pad=pad)
        dp = point_to_pad_distance(x, y, pad)
        short = max(short, r + pc - dp)
        # (a pad's own clearance override lets the copper nearer than the
        # hole may stand: the shipped board's hole rule, as the maps hold it)
        return max(short, dr + max(hc, shipped_hole_rule(config)) - dp)
    # a track (or graphic stroke) on a layer the via spans
    from check_drc import copper_width
    if (obj.net_id == net_id or not obj.layer.endswith('.Cu')
            or not via_on_layer(via, obj.layer)):
        return short
    d = point_to_segment_distance(x, y, obj.start_x, obj.start_y,
                                  obj.end_x, obj.end_y) - copper_width(obj) / 2.0
    clr = config.pair_clearance(net_id, obj.net_id, obj.layer)
    clr += config.via_hole_extra(clr)
    short = max(short, r + clr - d)
    if hc > 0:
        short = max(short, dr + hc - d)
    return short


def _pair_via_landing_conflicts(new_vias, pcb_data, p_net_id, n_net_id, config):
    """Every P/N via in ``new_vias`` that lands inside the clearance of a board
    item, as [(via, kind, item, shortfall_mm)], worst item per via (#2077).

    The board items are ``pcb_data``'s -- foreign vias, pads and tracks, the
    partner's own included, as `_connector_grazes_foreign_copper` reads them
    for the pair's segments. The pair's other new copper is not an item here:
    its spacing is the via placer's (`_pair_via_offset`)."""
    own = (p_net_id, n_net_id)
    pvias = [v for v in new_vias if v.net_id in own]
    if not pvias or pcb_data is None:
        return []
    routing_layers = _routing_copper_layers(pcb_data, config)
    reach = config.max_pair_clearance() + max(
        getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0,
        shipped_hole_rule(config),
        getattr(config, 'hole_clearance', 0.0) or 0.0, 0.0)
    pads = [p for ps in (getattr(pcb_data, 'pads_by_net', None) or {}).values()
            for p in ps]
    out = []
    for v in pvias:
        worst = None
        vr = v.size / 2.0 + reach

        def _try(kind, item, x0, y0, x1, y1, ext):
            # coarse box reject before the exact measure
            nonlocal worst
            m = vr + ext
            if (max(x0, x1) < v.x - m or min(x0, x1) > v.x + m
                    or max(y0, y1) < v.y - m or min(y0, y1) > v.y + m):
                return
            s = _via_item_shortfall(v.x, v.y, v, kind, item, config,
                                    routing_layers, own)
            if s > _VIA_LANDING_TOL and (worst is None or s > worst[3]):
                worst = (v, kind, item, s)

        for o in (getattr(pcb_data, 'vias', None) or ()):
            _try('via', o, o.x, o.y, o.x, o.y, (getattr(o, 'size', 0.0) or 0.0) / 2.0)
        for p in pads:
            _try('pad', p, p.global_x, p.global_y, p.global_x, p.global_y,
                 max(p.size_x, p.size_y, p.drill or 0.0)
                 + (getattr(p, 'local_clearance', 0.0) or 0.0))
        for s in (getattr(pcb_data, 'segments', None) or ()):
            if s.net_id != v.net_id:
                _try('track', s, s.start_x, s.start_y, s.end_x, s.end_y,
                     (s.width or 0.0) / 2.0)
        if worst is not None:
            out.append(worst)
    return out


def chain_via_landing_conflicts(pcb_data, leg_results, p_net_id, n_net_id, config):
    """`_pair_via_landing_conflicts` for a multipoint chain's committed legs,
    after the chain seam re-ask (#2077). The legs are already on the board, so
    the board is read without them: the pair's own new copper is not an item
    here, as for one leg."""
    from types import SimpleNamespace
    mine = {id(x) for r in leg_results
            for x in (r.get('new_vias') or []) + (r.get('new_segments') or [])}
    view = SimpleNamespace(
        vias=[v for v in (getattr(pcb_data, 'vias', None) or ()) if id(v) not in mine],
        segments=[s for s in (getattr(pcb_data, 'segments', None) or ())
                  if id(s) not in mine],
        pads_by_net=getattr(pcb_data, 'pads_by_net', None) or {})
    return _pair_via_landing_conflicts(
        [v for r in leg_results for v in (r.get('new_vias') or [])], view,
        p_net_id, n_net_id, config)


def _via_probe_cells(via_spacing, config):
    """The whole cells off the centreline at which the pose router tests each
    P/N via site (its ``diff_pair_via_spacing``), along the heading's grid
    perpendicular -- so sqrt(2) times as far on a diagonal. The vias land at
    the exact ``via_spacing`` instead (#2077)."""
    return max(1, int(via_spacing / config.grid_step + 0.5))


def _via_site_block_cells(conflicts, simplified_path, coord, config, own,
                          routing_layers, probe_cells):
    """The centreline cells to forbid a layer change at, for the via
    conflicts `_pair_via_landing_conflicts` found (#2077).

    Each rejected via belongs to one layer change of the centreline; its cell
    is always forbidden. Around it, so a re-route does not step one cell
    along and land on the same item again, every cell is forbidden whose via
    along the same axis would land on that item while the router's probe
    for it (``probe_cells`` whole cells along the heading's grid
    perpendicular) clears it -- the cells the router cannot tell apart. A
    cell whose probe meets the item is the router's own to refuse, and is
    left alone: a forbidden cell is forbidden to every via the router tests
    there, a P/N probe of another site included."""
    sites = [simplified_path[i][:2] for i in range(len(simplified_path) - 1)
             if simplified_path[i][2] != simplified_path[i + 1][2]]
    if not sites:
        return []
    cells = []
    seen = set()
    for via, kind, item, _s in conflicts:
        gx, gy = min(sites, key=lambda c: math.hypot(
            coord.to_float(*c)[0] - via.x, coord.to_float(*c)[1] - via.y))
        cx, cy = coord.to_float(gx, gy)
        ux, uy = via.x - cx, via.y - cy
        if (gx, gy) not in seen:
            seen.add((gx, gy))
            cells.append((gx, gy))
        if math.hypot(ux, uy) < 1e-9:
            continue
        ext = (getattr(item, 'size', 0.0) or 0.0 if kind == 'via' else
               max(item.size_x, item.size_y, item.drill or 0.0) if kind == 'pad'
               else (item.width or 0.0))
        # the router's probe for this via: the heading's grid perpendicular
        m = max(abs(ux), abs(uy))
        px = round(ux / m) * probe_cells * config.grid_step
        py = round(uy / m) * probe_cells * config.grid_step
        span = via.size + 2 * config.max_pair_clearance() + ext
        w = min(20, int(math.ceil(span / config.grid_step)) + 1)

        def _hit(x, y):
            return _via_item_shortfall(x, y, via, kind, item, config,
                                       routing_layers, own) > _VIA_LANDING_TOL
        for dx in range(-w, w + 1):
            for dy in range(-w, w + 1):
                c = (gx + dx, gy + dy)
                if c in seen:
                    continue
                fx, fy = coord.to_float(*c)
                if _hit(fx + ux, fy + uy) and not _hit(fx + px, fy + py):
                    seen.add(c)
                    cells.append(c)
    return cells


def _pad_obstacle_segments(pad, layer_names):
    """Represent a pad as capsule segment(s) -- one per copper layer -- so it can be
    fed to a leg's TRACK-obstacle list (add_segments_list_as_obstacles). A coupled
    hybrid's single-ended leg must keep clearance from a PARTNER-net pad, not just
    keep its via off it (add_pads_via_keepout is via-only), or the leg track grazes
    the partner pad (keks /CK_N leg under the /CK_P pad R41.2). The capsule runs
    along the pad's long axis, width = its short side, approximating the rounded
    rect the same way a track segment is blocked."""
    cx, cy = pad.global_x, pad.global_y
    sx, sy = pad.size_x, pad.size_y
    long_, short = (sx, sy) if sx >= sy else (sy, sx)
    # Capsule spine is inset by short/2 so the end caps sit FLUSH with the pad
    # ends. For circle/oval pads that stadium IS the exact copper. For rect/
    # roundrect the flush caps round the corners off (keks /CK_N grazed 0.046mm
    # into R41.2's corner), so widen the capsule to short*sqrt(2): the cap
    # radius then reaches the square corners exactly, at a ~0.21*short bulge.
    # (The previous full-long-axis capsule bulged short/2 past BOTH ends -- for
    # a square pad that DOUBLES its footprint, and on ecp5_mini's 1.27mm header
    # a partner 1.7x1.7 pin pad sealed the only escape corridor, failing every
    # hybrid leg, #289.)
    # The cap must reach the pad's farthest corner copper. A corner of radius r
    # (roundrect: rratio * short; rect: 0; circle/oval: short/2) has its centre
    # (short/2 - r) from the spine end along both axes, so the enclosing cap
    # radius is sqrt(2)*(short/2 - r) + r. Sharp rect keeps the short*sqrt(2)
    # of #289; a 0.25-rratio roundrect gets 1.21*short, not 1.41*short (the
    # 1.41 bulge of the partner pad of a 0.5 mm pitch QFN closed the only
    # exit of the other member's single-ended leg on the neighbouring pin).
    half = max(long_ / 2.0 - short / 2.0, 0.0)
    if pad.shape in ('circle', 'oval'):
        r = short / 2.0
    elif pad.shape == 'roundrect':
        r = min(max(getattr(pad, 'roundrect_rratio', 0.0) or 0.0, 0.0), 0.5) * short
    else:
        r = 0.0
    w = 2.0 * max(short / 2.0, math.sqrt(2.0) * (short / 2.0 - r) + r)
    if sx >= sy:
        a = [cx - half, cy, cx + half, cy, w]
    else:
        a = [cx, cy - half, cx, cy + half, w]
    # A pad with a drawn outline (a chamfered rect, #1450, keeps shape
    # 'roundrect' and its rratio on the uncut corners; a custom pad) is not
    # the rounded box above: a shallow chamfer reaches past the roundrect
    # corner. Distance to the spine is convex, so the outline's farthest
    # copper is a vertex; its arcs are inscribed at 1 um sagitta, added back.
    polys = getattr(pad, 'polygons', None)
    if polys:
        reach = max(_pt_seg_dist(px, py, a[0], a[1], a[2], a[3])
                    for poly in polys for px, py in poly)
        a[4] = 2.0 * max(short / 2.0, reach + 0.001)
    cu = [L for L in (pad.layers or []) if L.endswith('.Cu')]
    if (getattr(pad, 'drill', 0) or 0) > 0 or not cu:
        cu = list(layer_names)  # THT / unknown copper -> block every routing layer
    else:
        cu = [L for L in cu if L in layer_names]
    # (owner_ref: this is a part's copper, no track, `_route_hybrid_leg`)
    return [Segment(start_x=a[0], start_y=a[1], end_x=a[2], end_y=a[3], width=a[4], layer=L, net_id=pad.net_id,
                    owner_ref=getattr(pad, 'component_ref', '') or 'pad') for L in cu]


#: #1542: how many times a layer combination whose coupled middle crossed its
#: own partner's pad or via is retried with that end's launch one step further in.
LAUNCH_RETRIES_PARTNER_PAD = 4

#: How far a pair's search trusts what the ground leaves to the target (PoseGuide): a third more than it says, so that of ways about
#: as good it follows one and does not open them all.
GUIDE_WEIGHT = 1.3

#: Steps of a search that only looks who stands in the way of a pair: straight for the target, without what the ground says, so that whoever stands between
#: stops it. (By what the ground says a search opens no cell that leads nowhere, so it cannot tell.)
LOOK_STEPS = 50000

#: Steps of a whole search from one end of a pair before the other end has had as many
FEW_STEPS = 100000

#: Steps of the search for one line of a pair that is laid, asked for once more as a whole beside the other. Off its partner every step costs sixteen, so
#: where it has to leave it for a stretch the search goes through the board: 250 of the 290 million steps of a board's pairs, for one way better than the one it had.
REASK_STEPS = 200000


# Net-filtered keep-outs: the hybrid's coupled middle is laid for BOTH members,
# so a region binding either is stamped into its map at the centreline
# geometry, as for the standard route (its legs stamp their own net, above).
_LEGS_UNATTACHED = "terminal legs could not attach to the coupled middle"


def pose_router_of(config, spacing_mm):
    """the router of a pair's middle line, its two lines SPACING_MM either side of it, with no ground vias to find room for"""
    min_radius_grid = config.min_turning_radius / config.grid_step
    turn_cost = int(min_radius_grid * math.pi / 4 * 1000)
    diff_pair_spacing_grid = max(1, int(2 * spacing_mm / config.grid_step + 0.5))
    max_turn_units = max(int(config.max_turn_angle / 45.0 + 0.5), 1)
    pose_kwargs = dict(
        via_cost=config.via_cost_units() * 2, h_weight=config.heuristic_weight,
        turn_cost=turn_cost, min_radius_grid=min_radius_grid,
        via_proximity_cost=config.via_proximity_cost_int(),
        diff_pair_spacing=diff_pair_spacing_grid, max_turn_units=max_turn_units)
    _lc = config.get_layer_costs()
    if any(c != 1000 for c in _lc):
        pose_kwargs['layer_costs'] = _lc
    _dirs2 = config.get_layer_direction_preferences()
    if _dirs2 and config.direction_preference_cost > 0:
        pose_kwargs['layer_direction_preferences'] = _dirs2
        pose_kwargs['direction_preference_cost'] = config.direction_preference_cost
    return PoseRouter(**pose_kwargs)


def _beside_now(pcb_data, diff_pair, config) -> bool:
    """Is it time for the last resort of a pair, its two lines side by side (`config.lines_beside`)?"""
    if config.lines_beside is not None:
        return config.lines_beside
    from diff_pair_loop import narrow_pair_rungs
    return not narrow_pair_rungs(config, pcb_data, diff_pair)


@_nk_stamping(lambda a: (a['diff_pair'].p_net_id, a['diff_pair'].n_net_id),
              lambda a: () if a.get('leg_obstacles') is a['obstacles'] else (a.get('leg_obstacles'),))
@_nk_stamping(lambda a: (a['diff_pair'].p_net_id, a['diff_pair'].n_net_id),
              lambda a: (a['obstacles'],), centerline=True)
def _route_direct_coupled_middle(pcb_data, diff_pair, config, obstacles, layer_names,
                                 leg_obstacles=None, endpoints=None, terminal_pads=None,
                                 leg_fallback=None, defer_via_landing=False):
    """Hybrid coupled middle (last resort): route a clean parallel P/N pair
    straight from the source via-midpoint to the target via-midpoint on the
    open layer -- no escape-direction setback, no connectors, no polarity stage.

    Both terminals carry through-vias (or THT pads), so the centerline can start
    and end as close as possible to each terminal on whichever spanned layer is
    open. Each terminal is then attached to its middle near-end with a
    point-to-point single-ended leg (_route_hybrid_leg), which routes around the
    partner copper -- that is where polarity is resolved, at the pads. Returns a
    complete (fully-connected) route dict, or None if no clean route was found.
    """
    if PoseRouter is None:
        return None
    from diff_pair_multipoint import _leg_asks, get_diff_pair_terminals, its_due_mm
    coord = GridCoord(config.grid_step)
    p_net_id, n_net_id = diff_pair.p_net_id, diff_pair.n_net_id
    spacing_mm = (config.track_width + config.diff_pair_gap) / 2

    if endpoints is not None:
        src, tgt = endpoints
    else:
        srcs, tgts, err = get_diff_pair_endpoints(pcb_data, p_net_id, n_net_id, config)
        if err or not srcs or not tgts:
            return None
        src, tgt = srcs[0], tgts[0]
    p_src_x, p_src_y, n_src_x, n_src_y = src[5], src[6], src[7], src[8]
    p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y = tgt[5], tgt[6], tgt[7], tgt[8]
    csx, csy = (p_src_x + n_src_x) / 2, (p_src_y + n_src_y) / 2
    ctx, cty = (p_tgt_x + n_tgt_x) / 2, (p_tgt_y + n_tgt_y) / 2

    # Terminal ESCAPE directions (issue #244): the pose A* must launch/arrive at each
    # terminal along the heading the stub/pad actually points, exactly as the standard
    # route's try_route does (s_theta=dir(src_escape), t_theta=dir(-tgt_escape)).
    # Feeding the straight src->tgt line instead makes the coupled A* dead-end on a
    # terminal whose fingers point ACROSS the route (J4's vertical connector pads ->
    # arriving horizontally burns the full iter cap). Computed once here from terminal
    # geometry; the dot-guard below applies them only when they point toward the route.
    nL = len(config.layers)

    def _safe_layer_name(idx):
        return layer_names[idx] if isinstance(idx, int) and 0 <= idx < nL else layer_names[0]
    _p_segs_all = [s for s in (getattr(pcb_data, 'segments', None) or []) if s.net_id == p_net_id]
    _n_segs_all = [s for s in (getattr(pcb_data, 'segments', None) or []) if s.net_id == n_net_id]
    src_ex, src_ey, _ = get_pair_end_direction(
        pcb_data, p_net_id, n_net_id, _p_segs_all, _n_segs_all,
        p_src_x, p_src_y, n_src_x, n_src_y, _safe_layer_name(src[4]),
        other_center=(ctx, cty))
    tgt_ex, tgt_ey, _ = get_pair_end_direction(
        pcb_data, p_net_id, n_net_id, _p_segs_all, _n_segs_all,
        p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y, _safe_layer_name(tgt[4]),
        other_center=(csx, csy))

    # The coupled middle may run on ANY routing layer: each terminal leg is a
    # single-ended A* from the pad's layer to the middle, and it drops a via for
    # the layer change itself -- so an inner-layer middle is reachable even when
    # no via exists yet (stock surface fanout). Prefer the layers an existing
    # via/THT barrel already spans (no extra escape via needed), then inner
    # layers (most likely open under the parts), then F.Cu/B.Cu.
    spanned = ((_endpoint_launch_layer_indices(pcb_data, p_net_id, p_src_x, p_src_y, config) &
                _endpoint_launch_layer_indices(pcb_data, n_net_id, n_src_x, n_src_y, config)) &
               (_endpoint_launch_layer_indices(pcb_data, p_net_id, p_tgt_x, p_tgt_y, config) &
                _endpoint_launch_layer_indices(pcb_data, n_net_id, n_tgt_x, n_tgt_y, config)))
    # TODO1 layer scheme (issue #243): try each terminal's OWN layer first so the
    # coupled middle stays where the terminal already sits -- a terminal carrying an
    # all-layer via-in-pad (e.g. a bare-pad target swap) is then reached with NO
    # extra transition via, instead of detouring to an inner layer and dropping a
    # gratuitous via that can block a neighbour (eis DDMI_D1 -> blocked CK). Order
    # of (start_layer, end_layer) candidates, each a FULL attempt (middle + legs),
    # first that fully routes wins:
    #   1. source layer the whole way
    #   2. target layer the whole way
    #   3. source -> target (one coupled layer change mid-middle; A* drops the via)
    #   4. every remaining single layer (old spanned/inner/outer order)
    # (Shared by the 2-terminal hybrid and each multipoint-leg hybrid. A full
    # remaining-cross-combo sweep is deliberately omitted -- it is nL^2 middle A*
    # runs on already-hard pairs; #3 covers the one useful cross case.)
    #
    # GATE (issue #244): front-load a terminal's own layer ONLY when that terminal
    # actually carries an own-net via (a bare-pad target swap / hand via-in-pad) --
    # the case the scheme was built for, where own-layer coupling saves a transition
    # via (butterstick CK1 on B.Cu). For a plain SURFACE connector terminal with no
    # such via (butterstick GIGABIT ETH_D on F.Cu), front-loading the own layer does
    # NOT save a via and just keeps the coupled pair on the congested escape layer,
    # which boxed out neighbours' reroutes (ETH_B/D1 failed only under --layer-costs,
    # which the #243 stress -- run without layer-costs -- never exercised). Without a
    # terminal via, fall back to the congestion-ordered single_order (pre-#243).
    s_lyr = src[4] if isinstance(src[4], int) and 0 <= src[4] < nL else None
    t_lyr = tgt[4] if isinstance(tgt[4], int) and 0 <= tgt[4] < nL else None
    # A FORBIDDEN layer (negative --layer-cost) must never carry track: the Rust A*
    # already skips it, but the coupled-middle layer fall-through below is Python, so
    # exclude forbidden layers here too (#277) -- both ends of a candidate must be
    # routable for the middle to run there.
    _layer_cost = config.get_layer_costs()

    def _forbidden(i):
        return i is not None and 0 <= i < len(_layer_cost) and _layer_cost[i] < 0
    single_order = [i for i in sorted(
        range(nL),
        key=lambda i: (i not in spanned, layer_names[i] in ('F.Cu', 'B.Cu'), i))
        if not _forbidden(i)]

    layer_pairs = []

    def _add_pair(a, b):
        if (a is not None and b is not None and not _forbidden(a) and not _forbidden(b)
                and (a, b) not in layer_pairs):
            layer_pairs.append((a, b))

    # #261: prefer a coupled middle that STARTS on the source terminal's own layer
    # and ENDS on the target's own layer -- collapsing to a via-free single-layer
    # middle when both terminals share a layer, else one coupled via mid-middle. The
    # middle then joins the terminal stubs (or a stub's swap via) directly instead of
    # dropping to an inner layer and paying a via down + back at each end.
    #
    # These candidates were previously gated behind a _terminal_has_via() check
    # (front-load the own layer ONLY when the terminal carries a detectable via).
    # That gate misfired: it looks for a via within ~0.4mm of the launch point (the
    # stub free-end), but a solo stub layer swap drops its via at the PAD ~1mm
    # inboard, so a source swapped to B.Cu was missed and fell through to the
    # inner-first fallback (fpga_sdram /CLK -> a gratuitous In1.Cu detour with two
    # via sets instead of staying on B.Cu). Drive the order off the ENDPOINT LAYER
    # unconditionally; the congestion-ordered single_order still backs it up.
    _add_pair(s_lyr, s_lyr)             # 1. source layer the whole way
    _add_pair(t_lyr, t_lyr)             # 2. target layer the whole way
    _add_pair(s_lyr, t_lyr)             # 3. source -> target (one coupled via)
    for _L in single_order:             # 4. every remaining single layer
        _add_pair(_L, _L)

    pr = pose_router_of(config, spacing_mm)
    via_spacing_grid = max(1, int(max(spacing_mm, (config.via_size + _own_via_clearance(
        config, p_net_id, n_net_id)) / 2) / config.grid_step + 0.5))
    max_iters = config.max_iterations * 8

    s_gx, s_gy = coord.to_grid(csx, csy)
    t_gx, t_gy = coord.to_grid(ctx, cty)

    # Couple as far as possible: if an endpoint centre is unreachable on EVERY
    # layer (a multipoint terminal whose P/N fanned out far apart, so their
    # midpoint is buried inside the part), shorten the coupled middle toward the
    # other end until it reaches open copper. The single-ended legs span the rest.
    _nlay = len(config.layers)

    def _relax(gx, gy, ox, oy):
        steps = max(int(math.hypot(ox - gx, oy - gy)), 1)
        for k in range(1, steps + 1):
            cx = int(round(gx + (ox - gx) * k / steps))
            cy = int(round(gy + (oy - gy) * k / steps))
            if any(not obstacles.is_blocked(cx, cy, li) for li in range(_nlay)):
                return cx, cy
        return None

    if all(obstacles.is_blocked(s_gx, s_gy, li) for li in range(_nlay)):
        r = _relax(s_gx, s_gy, t_gx, t_gy)
        if r is None:
            return None
        s_gx, s_gy = r
        csx, csy = coord.to_float(s_gx, s_gy)
    if all(obstacles.is_blocked(t_gx, t_gy, li) for li in range(_nlay)):
        r = _relax(t_gx, t_gy, s_gx, s_gy)
        if r is None:
            return None
        t_gx, t_gy = r
        ctx, cty = coord.to_float(t_gx, t_gy)

    # Base (un-setback) endpoints: each candidate couples as close to these as its
    # wide corridor allows (see _closest_launch in the loop).
    s_gx0, s_gy0 = s_gx, s_gy
    t_gx0, t_gy0 = t_gx, t_gy
    # The coupled pair occupies a swath ~diff_pair_spacing_grid wide; a launch point
    # must have that swath clear or the A* dead-ends between the tightly-spaced stub
    # ends. Search inward from the terminal for the CLOSEST cell whose swath is clear.
    _swath_r = max(1, int(2 * spacing_mm / config.grid_step + 0.5))

    def _closest_launch(gx0, gy0, ox, oy, layer, k0=0):
        """Closest cell to (gx0,gy0), stepping toward (ox,oy), whose
        diff-pair-wide swath is clear on `layer` -- couple as far as possible, the
        single-ended leg spans the small remaining gap. Returns (cx,cy) or None.
        ``k0`` skips the first k0 steps (a launch already tried, see #1542 in the
        layer loop); ``_launch_step`` records the step each end was found at."""
        steps = max(int(math.hypot(ox - gx0, oy - gy0)), 1)
        for k in range(k0, steps + 1):
            cx = int(round(gx0 + (ox - gx0) * k / steps))
            cy = int(round(gy0 + (oy - gy0) * k / steps))
            if not any(obstacles.is_blocked(cx + dxx, cy + dyy, layer)
                       for dxx in range(-_swath_r, _swath_r + 1)
                       for dyy in range(-_swath_r, _swath_r + 1)):
                _launch_step[(gx0, gy0)] = k
                return cx, cy
        return None
    _launch_step = {}

    def _theta_options(ex, ey, slx, sly, arrival):
        """Ordered candidate pose headings (theta_idx) for one coupled-middle end.
        The best launch/arrival heading depends on local congestion and is hard to
        know a priori (issue #244), so SCAN rather than pick one: the terminal
        escape heading first (when it points toward the route), then the straight
        src->tgt line, then a +-45/+-90 fan around it. ``arrival`` flips the escape
        for the target end (the path ARRIVES heading -escape, valid when the escape
        points back toward the source)."""
        opts = []

        def _add(vx, vy):
            if abs(vx) < 1e-9 and abs(vy) < 1e-9:
                return
            t = direction_to_theta_idx(vx, vy)
            if t not in opts:
                opts.append(t)
        _add(slx, sly)                       # straight line FIRST (historical default)
        if ex or ey:
            ehx, ehy = (-ex, -ey) if arrival else (ex, ey)
            if ehx * slx + ehy * sly > 0:    # escape agrees with the straight line
                _add(ehx, ehy)
        # +-45deg fan around the straight line. theta_idx is quantised to 8 dirs (45deg
        # steps), so +-45 is the only meaningful off-axis launch; +-90 was too divergent
        # and produced worse middle geometry (finer angles aren't representable).
        for deg in (45.0, -45.0):
            r = math.radians(deg)
            _add(slx * math.cos(r) - sly * math.sin(r),
                 slx * math.sin(r) + sly * math.cos(r))
        return opts

    probe_cap = max(int(config.max_probe_iterations), 1)

    # Hybrid step logging: the hybrid is a silent last resort -- a failed/rejected
    # attempt printed nothing, so a pair that fell back to single-ended looked like
    # a correct "electrically short" decision. Record WHY each layer-combo is
    # rejected (and, for a graze, WHAT foreign copper and by how much) so the final
    # failure says so. Per-combo lines under --debug-lines; a one-line summary always.
    _p_nm = (getattr(pcb_data, 'nets', {}) or {}).get(p_net_id)
    _p_nm = getattr(_p_nm, 'name', None) or f"net{p_net_id}"
    _hyb_label = _p_nm[:-1] if _p_nm and _p_nm[-1] in '+-' else _p_nm
    _hyb_rej = []

    def _net_nm(nid):
        n = (getattr(pcb_data, 'nets', {}) or {}).get(nid)
        return getattr(n, 'name', None) or f"net{nid}"

    def _combo_nm(a, b):
        return layer_names[a] if a == b else f"{layer_names[a]}->{layer_names[b]}"

    def _graze_reason(gz):
        kind, obj, _seg, ov = gz
        if kind == 'area':
            return obj.why
        return (f"grazes foreign {kind} (net {_net_nm(getattr(obj, 'net_id', None))}) "
                f"by {ov * 1000:.0f}um")

    def _rej(a, b, reason):
        _hyb_rej.append(reason)
        if getattr(config, 'debug_lines', False):
            print(f"    hybrid {_combo_nm(a, b)}: rejected -- {reason}")

    # #269: least-self-grazing (best, msg, result) kept across layers, so a layer
    # whose coupled middle pinches its own P/N below clearance is skipped in favour
    # of a cleaner (usually inner) layer, but a pair that self-grazes on EVERY layer
    # still couples on its least-bad layer instead of dropping to single-ended.
    _selfgraze_fallback = None
    def _comes_to(a, b):
        """what a middle that starts on layer A and ends on B comes to by what the ground says, with its legs: their way to it, and the
        vias of an end that has nothing on that layer; inf where the ground lets none through"""
        s, t = _closest_launch(s_gx0, s_gy0, t_gx0, t_gy0, a), _closest_launch(t_gx0, t_gy0, s_gx0, s_gy0, b)
        if s is None or t is None or s == t:
            return math.inf
        left = PoseGuide(*t, b, *s, a, via_spacing_grid, GUIDE_WEIGHT).left(pr, obstacles, *s, a)
        legs = 2000 * (math.dist(s, (s_gx0, s_gy0)) + math.dist(t, (t_gx0, t_gy0)))
        return math.inf if left is None else left + legs + 2 * config.via_cost_units() * sum(l not in its for l, its in ((a, s_has), (b, t_has)))

    s_has, t_has = ({end[4]} | (_endpoint_launch_layer_indices(pcb_data, p_net_id, end[5], end[6], config)
                                & _endpoint_launch_layer_indices(pcb_data, n_net_id, end[7], end[8], config)) for end in (src, tgt))
    worth = {ab: _comes_to(*ab) for ab in layer_pairs}
    near = min(worth.values(), default=0.0) + 2 * config.via_cost_units()
    layer_pairs.sort(key=lambda ab: max(worth[ab], near))   # (those no dearer than the least by more than a change of layer first, in the order above)
    ends = get_diff_pair_terminals(pcb_data, p_net_id, n_net_id) if terminal_pads is None else ()
    lines, due = its_due_mm(*ends) if len(ends) == 2 else (0.0, math.inf)
    via_mm = config.via_cost * REFERENCE_GRID_STEP
    _as_it_is, _dear = [], None             # (what two single lines cost; the least dear way of those over their due: what it costs, its message, its result)

    def as_hybrid(segs, vias, iters, steps_long):
        """the result of such a route. #766: it is a coupled MIDDLE plus point-to-point (single-ended) terminal legs -- the terminals are NOT
        coupled. Without `hybrid_escape` the pair reported the outcome 'coupled', which is defined as "both members routed coupled", and nothing downstream
        could tell it apart from a pair that really is coupled end to end. The terminals are exactly where P/N geometry breaks, so it is said"""
        return {'new_segments': segs, 'new_vias': vias, 'iterations': iters, 'path_length': steps_long, 'hybrid_escape': True}

    def _whole_line(net_id, partner_segs, partner_vias, own_vias, room, beside_mm):
        """one line of the pair from end to end, beside its partner's copper (obstacle + attractor) -> (its tracks, its vias), None without a way
        (`_both_lines_again`)"""
        mate = n_net_id if net_id == p_net_id else p_net_id
        a, b = (((p_src_x, p_src_y, src[4]), (p_tgt_x, p_tgt_y, tgt[4])) if net_id == p_net_id else
                ((n_src_x, n_src_y, src[4]), (n_tgt_x, n_tgt_y, tgt[4])))
        vias = [v for v in getattr(pcb_data, 'vias', None) or () if v.net_id in (p_net_id, n_net_id)]
        segs, pads = getattr(pcb_data, 'segments', None) or (), (getattr(pcb_data, 'pads_by_net', None) or {}).get(mate, [])
        # (launch and land anywhere on the copper each terminal has already, a stub, a via, a pad: passing through its via serves it)
        taps = [_terminal_island_taps(t[:2], [q for q in segs if q.net_id == net_id], [v for v in vias if v.net_id == net_id], coord, layer_names) for t in (a, b)]
        line, drilled, *_rest = _route_hybrid_leg(
            pcb_data, net_id, config, obstacles if leg_obstacles is None else leg_obstacles, layer_names, coord, b, a,
            partner_segs + [q for q in segs if q.net_id == mate] + [q for p in pads for q in _pad_obstacle_segments(p, layer_names)],
            partner_vias + [v for v in vias if v.net_id == mate], vias, partner_pads=pads, mid_vias=own_vias,
            attract_path=(None if room else _ordered_grid_path(partner_segs, a[:2], coord, layer_names)) or None,
            sibling_margin=_room_for_partner(config) if room else 0,
            source_taps=taps[0] or None, target_taps=taps[1] or None, steps=REASK_STEPS, beside_mm=beside_mm)
        return None if line is None else (line, drilled)

    def _two_lines():
        """what two single lines cost as the ground is, each for itself and so a mm twice (pair_way_costs), and a change of layer more, which a pair is
        worth; inf where one has no way"""
        if not _as_it_is:
            mm = 0.0
            for net_id, mate, a, b in ((p_net_id, n_net_id, (p_src_x, p_src_y, src[4]), (p_tgt_x, p_tgt_y, tgt[4])),
                                       (n_net_id, p_net_id, (n_src_x, n_src_y, src[4]), (n_tgt_x, n_tgt_y, tgt[4]))):
                segs, vias, *_rest = _route_hybrid_leg(
                    pcb_data, net_id, config, obstacles if leg_obstacles is None else leg_obstacles, layer_names, coord, b, a, [], [],
                    [v for v in pcb_data.vias if v.net_id in (p_net_id, n_net_id)], partner_pads=pcb_data.pads_by_net.get(mate, []))
                mm += math.inf if segs is None else 2 * sum(math.dist((q.start_x, q.start_y), (q.end_x, q.end_y)) for q in segs) + via_mm * len(vias)
            _as_it_is.append(mm + 2 * via_mm)
        return _as_it_is[0]
    # #1542: (layers, source / target launch steps skipped, retries so far).
    _attempts = [(a, b, 0, 0, 0) for a, b in layer_pairs]
    _partner_pad_graze = [None]
    while _attempts:
        a_layer, b_layer, _sk0, _tk0, _tries = _attempts.pop(0)
        _partner_pad_graze[0] = None
        # Couple as close to each terminal as this candidate's launch layer allows.
        _sl = _closest_launch(s_gx0, s_gy0, t_gx0, t_gy0, a_layer, _sk0)
        _tl = _closest_launch(t_gx0, t_gy0, s_gx0, s_gy0, b_layer, _tk0)
        _sk, _tk = _launch_step.get((s_gx0, s_gy0), 0), _launch_step.get((t_gx0, t_gy0), 0)
        if _sl is None or _tl is None:
            _rej(a_layer, b_layer, "no clear diff-pair-wide launch swath at a terminal")
            continue
        s_gx, s_gy = _sl
        t_gx, t_gy = _tl
        csx, csy = coord.to_float(s_gx, s_gy)
        ctx, cty = coord.to_float(t_gx, t_gy)
        if (s_gx, s_gy) == (t_gx, t_gy):
            _rej(a_layer, b_layer, "source and target launch collapse to one cell")
            continue
        _dxc, _dyc = ctx - csx, cty - csy
        _Lc = math.hypot(_dxc, _dyc) or 1.0
        _slx, _sly = _dxc / _Lc, _dyc / _Lc
        src_thetas = _theta_options(src_ex, src_ey, _slx, _sly, arrival=False)
        tgt_thetas = _theta_options(tgt_ex, tgt_ey, _slx, _sly, arrival=True)
        obstacles.clear_allowed_cells()
        obstacles.clear_source_target_cells()
        obstacles.add_allowed_rect(s_gx - 2, s_gy - 2, s_gx + 2, s_gy + 2)  # #800
        obstacles.add_allowed_rect(t_gx - 2, t_gy - 2, t_gx + 2, t_gy + 2)  # #800
        obstacles.add_source_target_cell(s_gx, s_gy, a_layer)
        obstacles.add_source_target_cell(t_gx, t_gy, b_layer)
        # Middle angle selection (issue #244). The straight src->tgt line is the
        # HISTORICAL heading -- route it FIRST. Only if it finds NO path in a few
        # steps do we scan the escape heading and a +-45 fan, at the cheap probe
        # budget so a WRONG heading can't burn the full iter cap (a bad launch
        # dead-ended D1 for 1.6M iters); then the straight line and the first of the
        # fan get all their steps, each where its few ran out.
        straight_t = direction_to_theta_idx(_slx, _sly)
        guide = PoseGuide(t_gx, t_gy, b_layer, s_gx, s_gy, a_layer, via_spacing_grid, GUIDE_WEIGHT)      # (one for all headings: the map stays as it is)

        def _pose(st, tt, budget):
            # S4 (#385): this theta-fan never reads the blocked-cell frontier,
            # so call the non-frontier variant and skip the tracker inserts +
            # the 10k-cell sort/marshal every failed probe used to pay. Same
            # search, same path/iterations (both wrap the same Rust core).
            tick()
            return pr.route_pose(
                obstacles, s_gx, s_gy, a_layer, st, t_gx, t_gy, b_layer, tt,
                budget, diff_pair_via_spacing=via_spacing_grid, guide=guide)
        few = min(FEW_STEPS, max_iters)
        path, iters, _g = _pose(straight_t, straight_t, few)
        if path is None and guide.left(pr, obstacles, s_gx, s_gy, a_layer) is not None:
            unspent = [(straight_t, straight_t)] if iters >= few else []
            for st, tt in ((st, tt) for st in src_thetas for tt in tgt_thetas if not st == tt == straight_t):
                path, it, _g = _pose(st, tt, probe_cap)
                iters += it
                if path:
                    break
                if it >= probe_cap and len(unspent) < 2:
                    unspent.append((st, tt))
            for st, tt in unspent if path is None else ():
                path, it, _g = _pose(st, tt, max_iters)
                iters += it
                if path:
                    break
        obstacles.clear_allowed_cells()
        obstacles.clear_source_target_cells()
        if not path:
            _rej(a_layer, b_layer, "coupled middle A* found no path")
            continue
        grid_path = []
        for gx, gy, _th, lyr in path:
            if grid_path and grid_path[-1] == (gx, gy, lyr):
                continue
            grid_path.append((gx, gy, lyr))
        simplified = simplify_path(grid_path)
        if len(simplified) < 2:
            _rej(a_layer, b_layer, "coupled middle degenerate (<2 points)")
            continue
        centerline_float = [(coord.to_float(gx, gy)[0], coord.to_float(gx, gy)[1], lyr)
                            for gx, gy, lyr in simplified]
        mm = sum(math.dist(a[:2], b[:2]) for a, b in zip(centerline_float, centerline_float[1:]))
        if mm > due:                    # (a pair at any price is none: route_diff_pair_with_obstacles)
            least = 2 * mm + 2 * via_mm * sum(a[2] != b[2] for a, b in zip(centerline_float, centerline_float[1:]))
            if least > _two_lines():
                _rej(a_layer, b_layer, f"coupled middle of {mm:.1f} mm costs {least:.1f}, two single lines {_two_lines():.1f} as the ground is")
                continue
        # Choose which offset side is P (no coupled polarity stage here). Pick the
        # assignment that minimises terminal-leg crossings: put the P track on the
        # side P's vias are actually on. A genuine side-swap (P-via on opposite
        # sides at the two ends) costs one crossing either way, but this never
        # crosses BOTH legs gratuitously.
        off_plus = create_parallel_path_from_float(centerline_float, sign=1,
                                                   spacing_mm=layer_pair_spacing(config))
        off_minus = create_parallel_path_from_float(centerline_float, sign=-1,
                                                    spacing_mm=layer_pair_spacing(config))

        # Choose which offset track is P by the SIDE the P pad sits on relative to the
        # local centerline direction at each end -- NOT raw distance to the middle's
        # offset endpoints. Distance is unreliable when the middle couples far from the
        # pad (a stepped-back / dense-source launch): the two offset endpoints are only
        # ~diff-pair-spacing apart, so a pad ~1mm away is nearly equidistant to both and
        # noise picks the side, putting P on the WRONG side of the middle and forcing
        # both legs to cross (issue #244, butterstick D1). The side (cross product of
        # the centerline tangent with pad-minus-endpoint) is sign-stable at any range.
        def _cross(ax, ay, bx, by):
            return ax * by - ay * bx

        def _p_on_plus(c_near, c_dir, ppx, ppy, off_pt):
            # True if the P pad is on the same side of the directed centerline as the
            # +offset track at this end.
            dx, dy = c_dir
            plus_side = _cross(dx, dy, off_pt[0] - c_near[0], off_pt[1] - c_near[1])
            pad_side = _cross(dx, dy, ppx - c_near[0], ppy - c_near[1])
            if abs(plus_side) < 1e-9 or abs(pad_side) < 1e-9:
                return None
            return (plus_side > 0) == (pad_side > 0)
        c0 = centerline_float[0]
        c1 = centerline_float[1] if len(centerline_float) > 1 else centerline_float[-1]
        cN = centerline_float[-1]
        cM = centerline_float[-2] if len(centerline_float) > 1 else centerline_float[0]
        src_plus = _p_on_plus(c0, (c1[0] - c0[0], c1[1] - c0[1]),
                              p_src_x, p_src_y, off_plus[0])
        tgt_plus = _p_on_plus(cN, (cN[0] - cM[0], cN[1] - cM[1]),
                              p_tgt_x, p_tgt_y, off_plus[-1])
        votes = [v for v in (src_plus, tgt_plus) if v is not None]
        if votes:
            # Majority of the two ends; a genuine end-to-end side-swap (one True, one
            # False) costs one crossing either way -- default to P=+ there.
            p_sign = 1 if sum(votes) * 2 >= len(votes) else -1
        else:
            # Degenerate (both ends co-linear): fall back to the distance heuristic.
            def _d2(a, b):
                return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2
            cost_plus = ((_d2((p_src_x, p_src_y), off_plus[0]) > _d2((p_src_x, p_src_y), off_minus[0])) +
                         (_d2((p_tgt_x, p_tgt_y), off_plus[-1]) > _d2((p_tgt_x, p_tgt_y), off_minus[-1])))
            p_sign = 1 if cost_plus <= 1 else -1
        # ---- Assemble BOTH polarities and keep the cleaner/cheaper legs (#248) --
        # The coupled middle is geometrically identical for either polarity: the two
        # offset ribbons occupy the same copper, only which one is labelled P vs N
        # swaps. The LEGS differ, because each leg attaches its pad to THAT net's
        # middle end. The heuristic side-choice above can pick the orientation whose
        # legs CROSS at a terminal, jogging one leg into a sub-clearance graze of its
        # OWN partner -- a #248 self-overlap the cross/graze gates don't catch. So
        # always assemble both p_sign and -p_sign and select the better legs by
        # (fewest intra-pair P/N overlaps, then fewest vias, then shortest copper).
        pair_vias = [v for v in (getattr(pcb_data, 'vias', None) or [])
                     if v.net_id in (p_net_id, n_net_id)]
        leg_obs = leg_obstacles if leg_obstacles is not None else obstacles
        board_segs = getattr(pcb_data, 'segments', None) or []
        pads_by_net = getattr(pcb_data, 'pads_by_net', None) or {}

        def _pn_overlap_count(all_segs):
            # Intra-pair P/N segments closer than clearance (the #248/#215
            # self-graze), at the pair's own value (#1134).
            ps = [s for s in all_segs if s.net_id == p_net_id]
            ns = [s for s in all_segs if s.net_id == n_net_id]
            return sum(1 for s in ps
                       if _seg_to_seglist_min_edge(s.start_x, s.start_y, s.end_x, s.end_y,
                                                   s.width, s.layer, ns)
                       < config.pair_clearance(p_net_id, n_net_id, s.layer) - 1e-6)

        def _assemble(pol):
            """Build the full hybrid (coupled middle + 4 legs) for polarity `pol`.
            Returns (candidate_dict, None) on success or (None, reject_reason)."""
            ps, ns = pol, -pol
            # _process_via_positions mutates the float paths in place, so copy the
            # shared off_plus/off_minus (else the second polarity sees corrupted input).
            p_float = list(off_plus if ps == 1 else off_minus)
            n_float = list(off_minus if ps == 1 else off_plus)
            p_float, n_float = _process_via_positions(simplified, p_float, n_float, coord, config, ps, ns, spacing_mm,
                                                      p_net_id, n_net_id)
            p_segs, p_vias, _ = _float_path_to_geometry(
                p_float, p_net_id, None, None, config, layer_names,
                pcb_data=pcb_data)
            n_segs, n_vias, _ = _float_path_to_geometry(
                n_float, n_net_id, None, None, config, layer_names,
                pcb_data=pcb_data)
            mid_segs = p_segs + n_segs
            if _pn_tracks_cross_full(mid_segs, pcb_data, p_net_id, n_net_id):
                return None, "coupled middle P/N tracks cross"
            _gz = _connector_grazes_foreign_copper(mid_segs, pcb_data, p_net_id, n_net_id, config)
            if _gz:
                if _gz[0] in ('pad', 'via') and getattr(_gz[1], 'net_id', None) in (p_net_id, n_net_id):
                    _partner_pad_graze[0] = _gz[2]
                return None, "coupled middle " + _graze_reason(_gz)

            # Attach each terminal to its middle near-end with point-to-point single-ended
            # legs. The partner net's copper (its middle + already-committed legs + fanout
            # stub + pads) is an obstacle, so a side-swap leg routes AROUND it -- polarity
            # is fixed at the pads. The legs are SINGLE-ENDED, so route them on a single-
            # ended-clearance map (leg_obstacles) when supplied -- the diff-pair map's
            # coupled extra clearance over-blocks a leg's escape via (watchy USB_D).
            #
            # Try leg-attachment ORDER PLANS in sequence, first that routes all four legs
            # wins (issue #244). Plan 0 is the historical net-by-net order (P fully, then
            # N) -- kept FIRST so already-routable pairs attach identically (no DRC drift).
            # The fallbacks free a convergent leg that the default order boxes out in a
            # dense terminal field (butterstick D1's FPGA source): routing the OTHER net
            # first, or both SRC legs before either TGT leg so a leg isn't blocked by its
            # own pair's far-end leg committed too early.
            mid_segs_by_net = {p_net_id: p_segs, n_net_id: n_segs}
            mid_vias_by_net = {p_net_id: p_vias, n_net_id: n_vias}
            term_by = {
                (p_net_id, 'src'): ((p_src_x, p_src_y, src[4]), p_float[0]),
                (p_net_id, 'tgt'): ((p_tgt_x, p_tgt_y, tgt[4]), p_float[-1]),
                (n_net_id, 'src'): ((n_src_x, n_src_y, src[4]), n_float[0]),
                (n_net_id, 'tgt'): ((n_tgt_x, n_tgt_y, tgt[4]), n_float[-1]),
            }
            # Mutable per-net committed leg copper, reset per plan; a leg sees the PARTNER's
            # committed legs as obstacles, never its own.
            leg_state = {'s': {p_net_id: [], n_net_id: []}, 'v': {p_net_id: [], n_net_id: []}}

            def _leg_partner_copper(net_id):
                partner = n_net_id if net_id == p_net_id else p_net_id
                ppads = pads_by_net.get(partner, [])
                pseg = (mid_segs_by_net[partner] + leg_state['s'][partner]
                        + [s for s in board_segs if s.net_id == partner]
                        + [seg for pad in ppads for seg in _pad_obstacle_segments(pad, layer_names)])
                pvia = ([v for v in pair_vias if v.net_id == partner]
                        + mid_vias_by_net[partner] + leg_state['v'][partner])
                return pseg, pvia, ppads
            P, N = p_net_id, n_net_id
            leg_plans = [
                [(P, 'src'), (P, 'tgt'), (N, 'src'), (N, 'tgt')],   # 0: historical default
                [(N, 'src'), (N, 'tgt'), (P, 'src'), (P, 'tgt')],   # 1: other net first
                [(P, 'src'), (N, 'src'), (P, 'tgt'), (N, 'tgt')],   # 2: per-side (both src first)
                [(N, 'src'), (P, 'src'), (N, 'tgt'), (P, 'tgt')],   # 3: per-side, swapped
            ]
            ok = False
            leg_iters = 0
            leg_segs, leg_vias = [], []
            # Escape coupling (#444 follow-up, KICAD_HYBRID_COUPLE=0 disables):
            # the second leg of a side is strongly attracted to its partner's
            # just-routed leg (same layer only); the FIRST leg of a side routes
            # with sibling-room margin so the lane it claims can actually hold
            # both tracks -- the bus corridor trick. Prevents the P/N
            # split-around-the-keepout class (EPHY_TX shipped 13% coupled).
            _couple = env_knobs.HYBRID_COUPLE
            _sib_margin = _room_for_partner(config)

            # Best-of over leg plans (accept-first-success shipped the
            # EPHY_TX split: the P-leads plan succeeds with N forced around
            # the other side of the keepout, and the N-leads plans -- where
            # the sibling CAN follow, hand-verified DRC-clean -- never ran).
            # Legs are not committed to pcb_data here, so trying every plan
            # is cheap; score = length + heavy weight on uncoupled mm. A
            # plan with essentially no uncoupled copper is taken on the spot.
            best_plan = None  # (score, legs, vias, iters, split)
            bypassed = 0
            for plan in leg_plans:
                leg_state['s'] = {p_net_id: [], n_net_id: []}
                leg_state['v'] = {p_net_id: [], n_net_id: []}
                leg_state['path'] = {}
                plan_iters = 0
                good = True
                for net_id, _side in plan:
                    term, mid_pt = term_by[(net_id, _side)]
                    pseg, pvia, ppads = _leg_partner_copper(net_id)
                    _partner = n_net_id if net_id == p_net_id else p_net_id
                    _apath = leg_state['path'].get((_partner, _side)) if _couple else None
                    ls, lv, it, lpath = _route_hybrid_leg(
                        pcb_data, net_id, config, leg_obs, layer_names, coord,
                        mid_pt, term, pseg, pvia, pair_vias, partner_pads=ppads,
                        mid_vias=mid_vias_by_net[net_id] + leg_state['v'][net_id],
                        attract_path=_apath,
                        sibling_margin=0 if _apath else _sib_margin)
                    plan_iters += it
                    if ls is None:
                        good = False
                        break
                    leg_state['s'][net_id] += ls
                    leg_state['v'][net_id] += lv
                    leg_state['path'][(net_id, _side)] = lpath or []
                if not good:
                    continue
                # #1303: each net's signal must run THROUGH its coupled
                # middle (`_middle_bypassed`).
                if any(_middle_bypassed(pcb_data, _nid, mid_vias_by_net[_nid],
                                        leg_state['s'][_nid], leg_state['v'][_nid],
                                        terminal_pads=terminal_pads)
                       for _nid in (p_net_id, n_net_id)):
                    bypassed += 1
                    continue
                _lp = leg_state['s'][p_net_id]
                _ln = leg_state['s'][n_net_id]
                _len = sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
                           for s in _lp + _ln)
                _split = _split_len(_lp, _ln) if _couple else 0.0
                _score = _len + 3.0 * _split
                if best_plan is None or _score < best_plan[0]:
                    best_plan = (_score, _lp + _ln,
                                 leg_state['v'][p_net_id] + leg_state['v'][n_net_id],
                                 plan_iters, _split)
                if not _couple or _split < 1.0:
                    break  # fully coupled (or coupling off): no need to try more
            if best_plan is not None:
                ok = True
                _score, leg_segs, leg_vias, leg_iters, _split = best_plan
                if _couple and _split >= 1.0:
                    print(f"      leg couple: best plan still ships "
                          f"{_split:.1f}mm uncoupled leg copper")
            if not ok:
                if bypassed:
                    return None, (f"{bypassed} leg plan(s) joined the terminals "
                                  f"without the coupled middle")
                return None, _LEGS_UNATTACHED
            # #1873: a leg that ran back along its own middle joins it where
            # the two first meet
            mid_segs, leg_segs, _folded = _fold_legs_onto_middle(
                mid_segs, leg_segs, p_vias + n_vias + leg_vias + list(pair_vias),
                (p_net_id, n_net_id))
            if _folded:
                print("      leg fold (#1873): "
                      + ", ".join(f"net {_n} joins its coupled middle {_mm:.3f} mm "
                                  f"short of the middle's end" for _n, _mm in
                                  sorted(_folded.items()))
                      + "; the doubled copper is not laid")
            all_segs = mid_segs + leg_segs
            all_vias = p_vias + n_vias + leg_vias
            # The legs are single-ended grid routes attracted to each other:
            # lay what runs alongside at the pair rule's gap (#1542).
            for _mover in (n_net_id, p_net_id):
                all_segs = pull_to_pair_gap(all_segs, pcb_data, p_net_id,
                                            n_net_id, _mover, config,
                                            cand_vias=all_vias)
            if _pn_tracks_cross_full(all_segs, pcb_data, p_net_id, n_net_id):
                return None, "assembled route P/N tracks cross"
            # Airtight foreign-copper gate (#246): the assembled route (coupled-middle
            # offsets + legs) must not graze/cross a foreign pad, via OR track, or the
            # hybrid emits a DRC short unseen (D3_N offset x D2_N). Reject -> try next layer.
            _gz2 = _connector_grazes_foreign_copper(all_segs, pcb_data, p_net_id, n_net_id, config)
            if _gz2:
                return None, "assembled route " + _graze_reason(_gz2)
            # Connectivity gate: the hybrid validates crossings/grazes but never that
            # the assembled route actually JOINS terminal-to-terminal -- a leg can fail
            # to bridge to the middle (e.g. a layer-mismatch at a coincident cell) and
            # still be committed, so the pair reports "routed" with one half open
            # (#215 false-success, RX3_N). Re-verify with the copper-aware connectivity
            # check (new copper + the pair's existing fanout stubs) and reject if either
            # half isn't fully connected -- then this layer is retried / the pair fails
            # honestly instead of counting as routed.
            if not _hybrid_route_connects(pcb_data, p_net_id, n_net_id, all_segs, all_vias,
                                          terminal_pads=terminal_pads):
                return None, "assembled route leaves a terminal unconnected"
            # #444 seam dissolution: each net's assembled copper is a
            # 3-piece composition (escape -> middle -> escape) welded at
            # seeded handoff points; the composition carries detours no
            # single A* would emit (EPHY_TX_P's climb to the handoff). Re-ask each net's WHOLE connection with ONE A* --
            # partner's final copper as obstacle AND attractor -- and swap it
            # in only when strictly better and every assembly gate passes.
            if getattr(config, 'quick', 0) < 2:
                _best_joint, _split1303 = _both_lines_again(
                    pcb_data, (p_net_id, n_net_id), config, all_segs, all_vias, _whole_line, terminal_pads)
                if _split1303 is not None:
                    print(f"      #444 seam re-ask rejected: it splits the pair "
                          f"({_split1303[0]:.0%} -> {_split1303[1]:.0%} of the "
                          f"route alongside its partner)")
                if _best_joint is not None:
                    print(f"      #444 seam re-ask: joint whole-connection A* "
                          f"replaces composed pair (score {_best_joint[2]:.1f} -> "
                          f"{_best_joint[3]:.1f})")
                    all_segs, all_vias = _best_joint[:2]
            # #2077: the vias this candidate ships, where they land -- judged
            # on the finished candidate, since the seam re-ask above can
            # replace the middle's own vias. A chain leg defers it: the chain
            # seam re-ask can still replace the leg, so the chain judges its
            # legs once that has run (`chain_via_landing_conflicts`).
            _vz = (None if defer_via_landing else
                   _pair_via_landing_conflicts(all_vias, pcb_data, p_net_id,
                                               n_net_id, config))
            if _vz:
                _v, _k, _o, _sh = _vz[0]
                return None, "assembled route via " + _graze_reason((_k, _o, _v, _sh))
            length = sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in all_segs)
            return {'p_sign': ps, 'all_segs': all_segs, 'all_vias': all_vias,
                    'leg_segs': leg_segs, 'iters': iters + leg_iters,
                    'overlaps': _pn_overlap_count(all_segs),
                    # #269: self-graze count of the coupled MIDDLE only (the parallel
                    # ribbon), used to reject a layer whose middle pinches its own P/N
                    # below clearance. Excludes the terminal legs -- a leg touching a
                    # pad at a tightly-coupled (gap==clearance) terminal grazes by
                    # design and must not force a layer change (lvds impedance pairs).
                    'mid_selfgraze': _pn_overlap_count(mid_segs),
                    'vias': len(all_vias), 'length': length}, None

        cands = []
        _reject_reason = None
        for _pol in (p_sign, -p_sign):
            _res, _why = _assemble(_pol)
            if _res is not None:
                cands.append(_res)
            elif _reject_reason is None:
                _reject_reason = _why
        if not cands:
            _rej(a_layer, b_layer, _reject_reason or "hybrid assembly failed")
            _gseg = _partner_pad_graze[0]
            if _gseg is not None and _tries < LAUNCH_RETRIES_PARTNER_PAD:
                # #1542: the swath may be clear BETWEEN the pair's own two
                # pads, or beside their vias, where the middle then crosses
                # its partner's pad or comes too near its via. Launch that
                # end a step further in and try the same layers again.
                _gx = (_gseg.start_x + _gseg.end_x) / 2
                _gy = (_gseg.start_y + _gseg.end_y) / 2
                if math.hypot(_gx - csx, _gy - csy) <= math.hypot(_gx - ctx, _gy - cty):
                    _attempts.insert(0, (a_layer, b_layer, _sk + 1, _tk0, _tries + 1))
                else:
                    _attempts.insert(0, (a_layer, b_layer, _sk0, _tk + 1, _tries + 1))
            continue
        # Select the better legs: fewest intra-pair P/N overlaps first (a clean
        # polarity always beats a self-grazing one -- flip-if-dirty), then lowest
        # via-weighted copper length. A via is scored at the router's OWN cost knob
        # (config.via_cost grid-steps at REFERENCE_GRID_STEP -> mm), so the length-vs-
        # vias trade matches how the A* itself values a via (default 5mm) and honours
        # a user's --via-cost. Rounded to 1um so float noise can't force a churny
        # swap; min() keeps the FIRST on a tie (the heuristic polarity), so an
        # already optimal pair is byte-identical to before this change.
        best = min(cands, key=lambda c: (c['overlaps'], round(c['length'] + c['vias'] * via_mm, 3)))
        leg_segs = best['leg_segs']
        # #318: pairwise partner neck on the assembled candidate (see helper).
        _n318, _h318 = _neck_pair_partner_grazes(
            [s for s in best['all_segs'] if s.net_id == p_net_id],
            [s for s in best['all_segs'] if s.net_id == n_net_id],
            config, pcb_data,
            p_vias=[v for v in best['all_vias'] if v.net_id == p_net_id],
            n_vias=[v for v in best['all_vias'] if v.net_id == n_net_id])
        if _h318:
            # An intra-pair short is not a pair. This loop already RANKS
            # candidates by `overlaps`, so a self-grazing polarity loses to a
            # clean one -- but when every candidate for this layer combination
            # grazes, the winner was still written. Reject it the way any other
            # unusable combination is rejected and let the next one be tried.
            #
            # Necking has already had its go: `hard` is what survives it, and
            # the collinear case cannot be necked at all (the gap is end to
            # end, so narrowing the tracks barely moves it). Measured on
            # icepi_zero /USB/D1: the two members 0.100mm apart centre to
            # centre against 0.09mm clearance would need a ~0.01mm track.
            _gs, _go, _g = min(_h318, key=lambda t: t[2])
            _rej(a_layer, b_layer,
                 f"intra-pair clearance {_g:.4f}mm < "
                 f"{config.pair_clearance(p_net_id, n_net_id, _gs.layer):.4f}mm")
            continue
        _mid_desc = (layer_names[a_layer] if a_layer == b_layer
                     else f"{layer_names[a_layer]}->{layer_names[b_layer]}")
        _pol_note = "" if best['p_sign'] == p_sign else " [polarity flipped: cleaner/shorter legs]"
        _result = as_hybrid(best['all_segs'], best['all_vias'], best['iters'], len(simplified))
        _msg = (f"  DIRECT HYBRID: coupled middle on {_mid_desc} + "
                f"{len(leg_segs)} leg seg(s) ({best['iters']} iters){_pol_note}")
        over = _leg_asks(_result, diff_pair, *ends, config) if len(ends) == 2 else None
        if over:                        # (laid after all where no layer has a nearer way and two single lines have none either)
            costs, _beside = pair_way_costs(_result, (p_net_id, n_net_id), config, config.diff_pair_gap)
            _rej(a_layer, b_layer, over[2])
            if costs <= _two_lines() and best['mid_selfgraze'] == 0 and (_dear is None or costs < _dear[0]):
                _dear = costs, f"{_msg}: it {over[2]}, and two single lines are no cheaper as the ground is ({costs:.1f} mm, {_two_lines():.1f})", _result
            continue
        # #269: reject a coupled middle that self-grazes (its own P/N pinch below
        # clearance at a tight bend) and fall through to the next (inner) layer,
        # which usually has room to couple cleanly -- fpga_sdram USB_D pinched 8x on
        # the congested F.Cu surface but couples clean on In1.Cu. Keep the
        # least-self-grazing candidate so an all-layers-self-graze pair still couples.
        if best['mid_selfgraze'] == 0:
            print(_msg)
            return _result
        if _selfgraze_fallback is None or best['mid_selfgraze'] < _selfgraze_fallback[0]:
            _selfgraze_fallback = (best['mid_selfgraze'], _msg, _result)
        _rej(a_layer, b_layer, f"coupled middle self-grazes (P/N overlap x{best['mid_selfgraze']})")
        continue
    if _dear is not None and _selfgraze_fallback is None:
        print(_dear[1])
        return _dear[2]
    if _selfgraze_fallback is not None:
        print(_selfgraze_fallback[1] + "  [least self-graze; no clean layer]")
        # #906: mark the COMPROMISE. This is not a rejection -- the copper is
        # kept, deliberately, because a self-grazing coupled middle beats no
        # middle at all -- but it ships P/N below clearance, so it is NOT the
        # invariant #521 protects. Protecting it would make the chain step
        # whose job is to fix it skip the pair instead. Disclosure only: no
        # routing code branches on this key.
        _selfgraze_fallback[2]['selfgraze'] = _selfgraze_fallback[0]
        return _selfgraze_fallback[2]
    if _hyb_rej:
        from collections import Counter
        counts = Counter(_hyb_rej)
        print(f"  HYBRID failed ({_hyb_label}): {len(_hyb_rej)} layer-combo(s) rejected -- "
              + "; ".join(f"{r} (x{n})" if n > 1 else r
                          for r, n in counts.most_common(4)))
    # #1736: legs that could not attach on the layer-width pad stamps get one
    # more try on the call-width ones (routing_context.hybrid_leg_maps); the
    # assembled-route gate above still rejects a leg that grazes.
    if leg_fallback is not None and _LEGS_UNATTACHED in _hyb_rej:
        fallback_legs = leg_fallback()
        if fallback_legs is not None:
            print(f"  HYBRID ({_hyb_label}): retrying the legs on call-width pad stamps")
            return _route_direct_coupled_middle(
                pcb_data, diff_pair, config, obstacles, layer_names,
                leg_obstacles=fallback_legs, endpoints=endpoints,
                terminal_pads=terminal_pads)
    # WHERE NO COUPLED MIDDLE IS FOUND, or none that the ends' single legs reach: the two lines from end to end, the second beside the first as far as
    # there is room. Left to the route step they go each its own way (19 pairs of one board's connector, 30 mm long, were beside each other for none of
    # it). Not where they are no cheaper so than each by itself, and not before a narrower pair was tried.
    if terminal_pads is None and len(ends) == 2 and env_knobs.HYBRID_COUPLE and _beside_now(pcb_data, diff_pair, config):
        both, _none = _both_lines_again(pcb_data, (p_net_id, n_net_id), config, None, None, _whole_line, None)
        if both is not None and both[3] <= _two_lines() and not _pair_via_landing_conflicts(both[1], pcb_data, p_net_id, n_net_id, config):
            print(f"  TWO LINES SIDE BY SIDE ({_hyb_label}): {both[3]:.1f} mm, two by themselves {_two_lines():.1f}")
            return as_hybrid(both[0], both[1], 0, len(both[0]))
    return None


def _hybrid_route_connects(pcb_data, p_net_id, n_net_id, new_segs, new_vias,
                           terminal_pads=None, replaces=None) -> bool:
    """True only if BOTH halves of the pair connect terminal-to-terminal with the
    new hybrid copper added to the pair's existing (fanout-stub) copper. Used to
    reject a hybrid route that left a terminal orphaned (#215).

    ``terminal_pads`` ({net_id: [Pad, ...]}) restricts the check to ONE leg's two
    terminals -- the multipoint case: ``_route_direct_coupled_middle`` routes a
    single leg of a 3+-terminal net, and the OTHER terminals (the deferred
    electrically-short ESD/series legs) are routed by later passes, so a whole-net
    check would wrongly fail because those aren't connected yet (HDMI TMDS on
    fpga_sdram: the U1<->J3 leg coupled fine but the deferred J3->U7 ESD tap left
    U7 'unconnected', rejecting the good coupled leg). When None (the 2-terminal
    hybrid) the whole net IS the leg, so all pads are checked as before.

    ``replaces`` (id()s of board segments and vias): copper already on the board
    that ``new_segs``/``new_vias`` would REPLACE, left out of the check. The
    chain seam re-ask (`seam_reask_chain_leg`) runs on a committed leg, so
    without this the leg's own old copper joined the pads for any candidate --
    an EMPTY one included: daisy_pedal_board /USBCONN-D's leg 1 was "replaced"
    by no copper (score 18.2 -> 9.0) and the pair shipped disconnected."""
    from check_connected import check_net_connectivity
    _gone = replaces or ()
    board_segs = [s for s in (getattr(pcb_data, 'segments', None) or [])
                  if id(s) not in _gone]
    board_vias = [v for v in (getattr(pcb_data, 'vias', None) or [])
                  if id(v) not in _gone]
    pads_by_net = getattr(pcb_data, 'pads_by_net', None) or {}
    for nid in (p_net_id, n_net_id):
        pads = (terminal_pads.get(nid, []) if terminal_pads is not None
                else pads_by_net.get(nid, []))
        segs = [s for s in board_segs if s.net_id == nid] + [s for s in new_segs if s.net_id == nid]
        vias = [v for v in board_vias if v.net_id == nid] + [v for v in new_vias if v.net_id == nid]
        r = check_net_connectivity(nid, segs, vias, pads)
        if not r.get('connected') or r.get('disconnected_pads'):
            return False
    return True


def _middle_bypassed(pcb_data, net_id, mid_vias, leg_segs, leg_vias,
                     terminal_pads=None) -> bool:
    """#1303: True when ``net_id``'s terminals are joined by its legs (plus
    the board's copper) WITHOUT its coupled middle.

    The net's own copper is no obstacle to its legs, so a leg that cannot
    reach the middle's near end directly can reach the FAR end and run back
    along the middle. On imx6ulz DQS0 the N leg from U2 ran In2.Cu -> B.Cu to
    the via at the middle's far end (where the U1 leg also lands), rose to
    F.Cu there and ran back beside the middle to its near end. Both pads then
    met at that via, and the middle hung off the signal path as a loop: the
    post-route cleanup broke the loop (cycle prune) and removed the dangling
    middle (strict collapse), so DQS0 shipped 0 mm coupled with 12 mm of
    skew. The cleanup was right -- copper the signal does not pass through
    couples nothing -- so the plan is refused here instead, and the next
    plan, polarity or layer pair is tried.

    ``mid_vias`` (the middle's own layer changes) stay in: a leg reusing one
    to reach the far side bypasses the middle as surely. Board copper that
    joins the terminals by itself is not the legs' doing: False."""
    from check_connected import check_net_connectivity
    pads = (terminal_pads.get(net_id, []) if terminal_pads is not None
            else (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id, []))
    if len(pads) < 2:
        return False
    segs = [s for s in (getattr(pcb_data, 'segments', None) or []) if s.net_id == net_id]
    vias = [v for v in (getattr(pcb_data, 'vias', None) or []) if v.net_id == net_id]

    def _joined(extra_segs, extra_vias):
        r = check_net_connectivity(net_id, segs + list(extra_segs),
                                   vias + list(extra_vias), pads)
        return bool(r.get('connected')) and not r.get('disconnected_pads')
    if _joined([], []):
        return False
    return _joined(leg_segs, list(mid_vias) + list(leg_vias))


def _seg_to_seglist_min_edge(x1, y1, x2, y2, width, layer, other_segs):
    """Min EDGE gap (centre distance minus the two half-widths) from segment
    (x1,y1)-(x2,y2) of the given ``width`` to any same-layer segment in
    ``other_segs``. inf if there are none on this layer."""
    best = math.inf
    for o in other_segs:
        if o.layer != layer:
            continue
        d = _seg_seg_distance(x1, y1, x2, y2, o.start_x, o.start_y, o.end_x, o.end_y)
        ow = o.width if getattr(o, 'width', 0) else width
        best = min(best, d - width / 2.0 - ow / 2.0)
    return best


def _seg_seg_distance(ax, ay, bx, by, cx, cy, dx, dy):
    """Minimum Euclidean distance between segments AB and CD. Returns 0.0 when the
    segments properly intersect; otherwise endpoint sampling, which is exact for
    the non-crossing (grazing) case.

    The intersection test is load-bearing: endpoint sampling alone reports the
    nearest-ENDPOINT gap, so two CROSSING segments (an "X") read as a positive
    distance (D2 x CLK crossed at 0 but sampled 0.3mm apart) -- which made the
    foreign-copper graze check ``_connector_grazes_foreign_copper`` blind to
    crossings while it caught near-miss grazes. A crossing is the tightest possible
    violation (edge overlap), so it must return 0."""
    # Proper segment intersection: AB straddles line CD and CD straddles line AB.
    def _orient(ox, oy, px, py, qx, qy):
        return (px - ox) * (qy - oy) - (py - oy) * (qx - ox)
    o1 = _orient(cx, cy, dx, dy, ax, ay)
    o2 = _orient(cx, cy, dx, dy, bx, by)
    o3 = _orient(ax, ay, bx, by, cx, cy)
    o4 = _orient(ax, ay, bx, by, dx, dy)
    if ((o1 > 0) != (o2 > 0)) and ((o3 > 0) != (o4 > 0)):
        return 0.0

    def pt_seg(px, py, x1, y1, x2, y2):
        vx, vy = x2 - x1, y2 - y1
        l2 = vx * vx + vy * vy
        if l2 <= 0.0:
            return math.hypot(px - x1, py - y1)
        t = ((px - x1) * vx + (py - y1) * vy) / l2
        t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
        return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))
    return min(pt_seg(ax, ay, cx, cy, dx, dy), pt_seg(bx, by, cx, cy, dx, dy),
               pt_seg(cx, cy, ax, ay, bx, by), pt_seg(dx, dy, ax, ay, bx, by))


def _collapse_leg_attach_join(leg_segs, attach_xy, config, pcb_data, net_id, partner_segs,
                              partner_vias=()):
    """Collapse a hybrid leg's short grid->float "join" at the coupled-middle
    attach end when it pinches the partner track below clearance (#215).

    The leg's single-ended A* lands on the GRID cell nearest the coupled-middle
    near-end; ``_path_to_segments_vias`` then emits a short join segment from that
    grid stand-in out to the exact off-grid near-end (``attach_xy``). At a tight
    P/N junction the two legs' grid stand-in vertices quantise toward each other
    (the float near-ends are a clean diff-pair-gap apart, but their grid cells
    round ~half a step closer), so the P and N corners at those stand-ins sit
    below clearance even though the float near-ends do not -- the SEGMENT-SEGMENT
    overlaps in #215.

    Fix: drop the join and move the penultimate segment's far vertex onto the
    exact float near-end, so the leg corner sits at the (farther-apart) float
    point. This only fires when (a) the original grid corner is actually
    sub-clearance to the partner copper -- so clean junctions are left untouched
    and downstream pairs are not perturbed -- and (b) the relocated segment
    provably clears the partner (and any foreign pad) by the full clearance, so
    the tilt can never introduce a new graze. Mutates ``leg_segs`` in place.

    ``partner_vias`` are partner copper too, on every layer each spans: watchy
    USB_D's N leg landed its stand-in 0.088 mm from P's middle via, which the
    float near-end clears by 0.101, and #318's gate (which counts vias)
    refused every layer pair for it."""
    if len(leg_segs) < 2:
        return leg_segs
    ax, ay = attach_xy
    join = leg_segs[-1]
    if abs(join.end_x - ax) > 1e-6 or abs(join.end_y - ay) > 1e-6:
        return leg_segs  # last seg doesn't terminate at the exact near-end
    if math.hypot(join.end_x - join.start_x, join.end_y - join.start_y) > 1.5 * config.grid_step:
        return leg_segs  # not a short grid->float join (don't relocate a real run)
    pen = leg_segs[-2]
    if pen.layer != join.layer:
        return leg_segs  # via between leg body and attach -> can't merge across it
    if abs(pen.end_x - join.start_x) > 1e-6 or abs(pen.end_y - join.start_y) > 1e-6:
        return leg_segs  # join doesn't continue the penultimate segment

    w = config.get_net_track_width(net_id, pen.layer)
    partner_segs = list(partner_segs) + _vias_as_layer_copper(partner_vias, pen.layer)
    # partner_segs is the OTHER half of the SAME pair, so the requirement is the
    # INTRA-PAIR floor min(clearance, diff_pair_gap) -- the coupled trace runs at
    # the design gap by construction, and the clearance ledger grades the board
    # at that floor. Gating on the full clearance made the collapse a no-op
    # whenever gap < clearance (#357 open_weather_station RD+/RD-: the join sat
    # 0.10 from the partner, the collapsed corner 0.15 -- a real fix at the
    # 0.15 floor, but the 0.2 full-clearance gate rejected it). The clearance
    # side of the min is the PAIR's own (#1134): KiCad grades P against N at
    # max(clearance, class P, class N) and the layer rule, and route_diff
    # raises a pair's gap to its class (#530), so a wide-class pair's floor is
    # its class, not the flat Default.
    _pn = (config.pair_clearance(net_id, partner_segs[0].net_id, pen.layer)
           if partner_segs else config.clearance)   # min'd with the gap below
    intra = min(_pn, config.pair_gap(pen.layer))
    # Only act on a REAL local violation: the grid corner (penultimate's far end)
    # must currently sit below the intra-pair floor to the partner copper.
    before = _seg_to_seglist_min_edge(pen.start_x, pen.start_y, pen.end_x, pen.end_y,
                                      w, pen.layer, partner_segs)
    if before >= intra - 1e-6:
        return leg_segs  # corner already clears the partner -> nothing to fix
    # The relocated segment must clear the partner by the full intra-pair floor,
    # or we'd just trade one graze for another (the butterstick D4
    # tilt-into-partner case). It runs to the near-end at multiples of 45
    # degrees, in two pieces, unless it is no longer than a grid step.
    a, b = (pen.start_x, pen.start_y), (ax, ay)
    for way in ([[a, b]] if math.dist(a, b) <= config.grid_step else eight_ways.ways(a, b)):
        its = _way_segments(way, net_id, pen.layer, pen.width)
        after = min((_seg_to_seglist_min_edge(s.start_x, s.start_y, s.end_x, s.end_y, w, pen.layer, partner_segs)
                     for s in its), default=0.0)
        if after < intra - 1e-6 or after <= before + 1e-9:
            continue        # collapse doesn't help (or makes it worse)
        if pcb_data is not None:
            from single_ended_routing import _seg_foreign_pad_dist, _pair_floor
            # #1136: a FOREIGN pad at the clearance check_drc grades the pair at
            # on this layer (the base, with each pad's class excess folded in).
            # The intra-pair floor above is #1134's and stays as it is.
            _base, _ncl = _pair_floor(config, net_id, pen.layer)
            fmargin = _base + w / 2.0
            if any(_seg_foreign_pad_dist(pcb_data, net_id, s.start_x, s.start_y,
                                         s.end_x, s.end_y, pen.layer, base_clearance=_base,
                                         net_clearances=_ncl, config=config) < fmargin - 1e-6 for s in its):
                continue    # collapsed segment would graze a foreign pad
        leg_segs[-2:] = its
        break
    return leg_segs


def _ordered_grid_path(segs, start_xy, coord, layer_names):
    """Order a net's segment copper into one polyline of (gx, gy, layer_idx)
    points, walking adjacency from the endpoint nearest start_xy. Used as the
    seam re-ask's attraction path (direction gating needs travel order).
    Branches: follows the longest continuation greedily."""
    if not segs:
        return []
    lmap = {n: i for i, n in enumerate(layer_names)}
    def k(x, y):
        return (round(x, 2), round(y, 2))
    from collections import defaultdict
    adj = defaultdict(list)
    for s in segs:
        adj[k(s.start_x, s.start_y)].append((s, k(s.end_x, s.end_y)))
        adj[k(s.end_x, s.end_y)].append((s, k(s.start_x, s.start_y)))
    start = min(adj, key=lambda n: (n[0] - start_xy[0]) ** 2 + (n[1] - start_xy[1]) ** 2)
    out, seen, node = [], set(), start
    while True:
        nxt = None
        for s, other in adj[node]:
            if id(s) in seen:
                continue
            if nxt is None:
                nxt = (s, other)
        if nxt is None:
            break
        s, other = nxt
        seen.add(id(s))
        li = lmap.get(s.layer, 0)
        L = math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
        n = max(1, int(L / coord.grid_step))
        # orient the sample run from `node` toward `other`
        if k(s.start_x, s.start_y) == node:
            x0, y0, x1, y1 = s.start_x, s.start_y, s.end_x, s.end_y
        else:
            x0, y0, x1, y1 = s.end_x, s.end_y, s.start_x, s.start_y
        for t in range(n + 1):
            gx, gy = coord.to_grid(x0 + (x1 - x0) * t / n, y0 + (y1 - y0) * t / n)
            if not out or out[-1] != (gx, gy, li):
                out.append((gx, gy, li))
        node = other
    return out


def _terminal_island_taps(term_xy, own_segs, own_vias, coord, layer_names):
    """Island tap set for a terminal: BFS over the net's PRE-EXISTING copper
    (endpoint adjacency + via jumps) from the terminal point, then sample
    every island cell -- (gx, gy, layer, owner_x, owner_y) tuples, vias on
    every layer. Gives the seam re-ask multipoint awareness: any island cell
    is a legal launch/land, so wiring through a terminal's via serves it."""
    TOL = 0.06
    def _touch(x0, y0, x1, y1):
        return math.hypot(x0 - x1, y0 - y1) <= TOL
    in_s = [False] * len(own_segs)
    in_v = [False] * len(own_vias)
    pts = [term_xy]
    changed = True
    while changed:
        changed = False
        for i, s in enumerate(own_segs):
            if in_s[i]:
                continue
            if any(_touch(s.start_x, s.start_y, px, py)
                   or _touch(s.end_x, s.end_y, px, py) for px, py in pts):
                in_s[i] = True
                changed = True
                pts.append((s.start_x, s.start_y))
                pts.append((s.end_x, s.end_y))
        for i, v in enumerate(own_vias):
            if in_v[i]:
                continue
            if any(_touch(v.x, v.y, px, py) for px, py in pts):
                in_v[i] = True
                changed = True
                pts.append((v.x, v.y))
    isl_s = [s for i, s in enumerate(own_segs) if in_s[i]]
    isl_v = [v for i, v in enumerate(own_vias) if in_v[i]]
    if not isl_s and not isl_v:
        return []
    from single_ended_routing import get_all_segment_tap_points
    return get_all_segment_tap_points(isl_s, coord, layer_names, vias=isl_v)


#: #1873: two pieces of one net run along each other when they are within
#: this sine of parallel (5 degrees, `net_queries.net_self_overlap`'s reading).
_FOLD_SIN = 0.0872


def _fold_legs_onto_middle(mid_segs, leg_segs, own_vias, net_ids):
    """#1873: where a terminal leg runs back along its own coupled middle to
    reach the middle's end, join the two where they first meet instead.

    A leg is routed to the END of its net's coupled middle. When the terminal
    lies beside the middle short of that end, the cheapest path runs beside
    the middle, on the same layer and inside its copper, up to the end: one
    strip of copper laid twice (measured: 0.85 mm of an N member, 0.05 mm
    off a 0.2 mm track). The net's length counts that stretch twice, so the
    pair's skew reads matched while the signal's path is that much shorter.

    For each net in `net_ids` and each free end of its middle: the middle is
    walked back from that end. A leg segment that overlaps a middle segment
    there (same layer, within `_FOLD_SIN` of parallel, centre lines closer
    than half the two widths together, over more than the narrower width),
    from that segment's end nearest the free end, marks the doubled stretch.
    The middle is cut where the overlap stops, the leg is cut at the same
    place, and a join the width of their offset connects them; the middle's
    tail and the leg copper lying on it (the turn back) are not laid. Only
    the end's first `2 x reach` of middle may lie before the overlap (the
    middle's own end stub). Left alone: a tail that carries one of the net's
    vias (a via beside the join is the leg's own, and its link to the leg is
    kept), and any fold that would leave the net's copper in more pieces.

    Returns (mid_segs, leg_segs, {net_id: mm of doubled copper removed})."""
    from dataclasses import replace as _rep
    folded = {}

    def _k(x, y):
        return (round(x, 4), round(y, 4))

    def _pieces(segs, vias):
        par = {}

        def find(k):
            while par.setdefault(k, k) != k:
                par[k] = par[par[k]]
                k = par[k]
            return k
        for s in segs:
            par[find(_k(s.start_x, s.start_y))] = find(_k(s.end_x, s.end_y))
        for v in vias:
            find(_k(v.x, v.y))
        return len({find(k) for k in list(par)})

    for nid in net_ids:
        mine_v = [v for v in own_vias if v.net_id == nid]
        for _round in range(4):
            M = [s for s in mid_segs if s.net_id == nid]
            L = [s for s in leg_segs if s.net_id == nid]
            at = {}
            for s in M:
                at.setdefault(_k(s.start_x, s.start_y), []).append(s)
                at.setdefault(_k(s.end_x, s.end_y), []).append(s)
            best = None
            for end, touching in at.items():
                if len(touching) != 1:
                    continue                      # not a free end of the middle
                # walk the middle back from this end: (segment, its end nearest
                # the free end, the path length from the free end to that point)
                walk, cur, seg, d0 = [], end, touching[0], 0.0
                seen = set()
                while seg is not None and id(seg) not in seen:
                    seen.add(id(seg))
                    a, b = _k(seg.start_x, seg.start_y), _k(seg.end_x, seg.end_y)
                    near = (seg.start_x, seg.start_y) if a == cur else (seg.end_x, seg.end_y)
                    far = (seg.end_x, seg.end_y) if a == cur else (seg.start_x, seg.start_y)
                    walk.append((seg, near, far, d0))
                    d0 += math.hypot(far[0] - near[0], far[1] - near[1])
                    cur = _k(*far)
                    nxt = [s for s in at.get(cur, ()) if id(s) not in seen]
                    seg = nxt[0] if len(nxt) == 1 else None
                for idx, (m, near, far, lead) in enumerate(walk):
                    lm = math.hypot(far[0] - near[0], far[1] - near[1])
                    if lm < 1e-9:
                        continue
                    ux, uy = (far[0] - near[0]) / lm, (far[1] - near[1]) / lm
                    for l in L:
                        if l.layer != m.layer:
                            continue
                        lx, ly = l.end_x - l.start_x, l.end_y - l.start_y
                        ll = math.hypot(lx, ly)
                        if ll < 1e-9 or abs(ux * ly - uy * lx) / ll > _FOLD_SIN:
                            continue
                        reach = ((m.width or 0.0) + (l.width or 0.0)) / 2.0
                        w = min(m.width or 0.0, l.width or 0.0)
                        if w <= 0 or lead > 2.0 * reach:
                            continue
                        t0 = (l.start_x - near[0]) * ux + (l.start_y - near[1]) * uy
                        t1 = (l.end_x - near[0]) * ux + (l.end_y - near[1]) * uy
                        o0 = (l.start_x - near[0]) * uy - (l.start_y - near[1]) * ux
                        o1 = (l.end_x - near[0]) * uy - (l.end_y - near[1]) * ux
                        if max(abs(o0), abs(o1)) >= reach - 1e-9:
                            continue
                        lo, hi = max(0.0, min(t0, t1)), min(lm, max(t0, t1))
                        if hi - lo <= w or lo > reach:
                            continue
                        if best is None or lead + hi > best[0]:
                            best = (lead + hi, walk[:idx], m, near, (ux, uy), lm, hi,
                                    l, t0, t1, reach)
            if best is None:
                break
            total, before_m, m, near, (ux, uy), lm, hi, l, t0, t1, reach = best
            jx, jy = near[0] + ux * hi, near[1] + uy * hi      # the join, on the middle
            tail = [(s_near, s_far) for _s, s_near, s_far, _d in before_m] + [(near, (jx, jy))]

            def _to_tail(px, py):
                return min(_pt_seg_dist(px, py, a[0], a[1], b[0], b[1]) for a, b in tail)

            def _at_via(px, py):
                return any(math.hypot(px - v.x, py - v.y) < 1e-6 for v in mine_v)
            # A via the tail runs over is the tail's: leave it. A via whose
            # nearest point on the tail is the join is beside the copper that
            # stays (the leg's own via, its link landing where the overlap
            # began), and the fold does not take its copper.
            if any(_to_tail(v.x, v.y) < (v.size or 0.0) / 2.0
                   and _to_tail(v.x, v.y) < math.hypot(v.x - jx, v.y - jy) - 1e-6
                   for v in mine_v):
                break                             # the tail carries a via: leave it
            # the leg: keep the part beyond the overlap, cut where it stops
            far_is_start = t0 >= t1
            fx, fy = (l.start_x, l.start_y) if far_is_start else (l.end_x, l.end_y)
            t_far, t_near = max(t0, t1), min(t0, t1)
            f = 0.0 if t_far - t_near < 1e-12 else (t_far - hi) / (t_far - t_near)
            nx_, ny_ = (l.end_x, l.end_y) if far_is_start else (l.start_x, l.start_y)
            cx, cy = fx + (nx_ - fx) * f, fy + (ny_ - fy) * f      # the cut, on the leg
            gone_m = {id(s) for s, _n, _f, _d in before_m} | {id(m)}
            new_mid = [s for s in mid_segs if id(s) not in gone_m]
            if lm - hi > 1e-6:
                far_pt = (near[0] + ux * lm, near[1] + uy * lm)
                new_mid.append(_rep(m, start_x=jx, start_y=jy,
                                    end_x=far_pt[0], end_y=far_pt[1]))
            new_leg = [s for s in leg_segs
                       if s is not l and not (
                           s.net_id == nid and s.layer == m.layer
                           and _to_tail(s.start_x, s.start_y) < reach
                           and _to_tail(s.end_x, s.end_y) < reach
                           and not _at_via(s.start_x, s.start_y)
                           and not _at_via(s.end_x, s.end_y))]
            if math.hypot(cx - fx, cy - fy) > 1e-6:
                new_leg.append(_rep(l, start_x=fx, start_y=fy, end_x=cx, end_y=cy))
            if math.hypot(cx - jx, cy - jy) > 1e-6:
                new_leg.append(_rep(l, start_x=cx, start_y=cy, end_x=jx, end_y=jy))
            before = _pieces(M + L, mine_v)
            after = _pieces([s for s in new_mid + new_leg if s.net_id == nid], mine_v)
            if after > before:
                break                             # the fold would open the net
            mid_segs, leg_segs = new_mid, new_leg
            folded[nid] = folded.get(nid, 0.0) + hi
    return mid_segs, leg_segs, folded


# Net-filtered keep-outs (net_keepouts.py): a hybrid leg is ONE net's track,
# laid on its own map, so the regions binding that net are stamped into it.
@_nk_stamping(lambda a: (a['net_id'],), lambda a: (a['obstacles'],))
def _route_hybrid_leg(pcb_data, net_id, config, obstacles, layer_names, coord,
                      mid_pt, term, partner_segs, partner_vias, pair_vias,
                      partner_pads=None, mid_vias=None,
                      attract_path=None, sibling_margin=0,
                      source_taps=None, target_taps=None, apart_cost=None, steps=None, beside_mm=None):
    """Route ONE point-to-point single-ended leg joining a terminal to the coupled
    middle's near end (term -> mid_pt), routing around partner copper, in no more than STEPS steps where given. Returns
    (segs, vias, iters), ([], [], 0) when the terminal already coincides with the
    middle end (nothing to route), or (None, None, 0) if the leg can't be routed.

    mid_vias: this net's OWN freshly-placed vias (its coupled-middle vias plus any
    already-committed sibling legs). They are not in pcb_data yet, so without them
    the leg is blind to the middle's near-end via and drops its own transition via
    right beside it -- a same-net hole-to-hole bust (schoko /CK_N, 0.3mm apart).
    They are registered as reuse holes, and when the middle near-end carries a via
    spanning a layer range the leg may ARRIVE on any layer in that span and reuse
    the via for its layer change instead of stacking a second, too-close one.

    Routing one leg at a time (vs both ends of a net at once) lets the caller
    interleave the two nets' legs PER SIDE and retry the order, so a first leg
    can't gratuitously box out its partner's convergent leg in a dense terminal
    field (issue #244).

    partner_pads: the OTHER pair-net's pads. The diff-pair obstacle map excludes
    both pair nets, so without re-adding them as a VIA keep-out the leg would drop
    its layer-transition via on top of a partner pad (issue #241). Track passage
    is left open (the coupled trace legitimately runs close); only via drops are
    kept clear.

    Escape coupling (#444 seam follow-up): the two nets' same-side escape legs
    used to be routed fully independently -- on ottercast EPHY_TX they split
    around opposite sides of the U1 keepout, shipping a 13%-coupled "pair".
    `attract_path` (the partner's already-routed same-side leg, grid path)
    pulls this leg alongside it with a strong same-layer-only attraction (the
    bus-member mechanism; `apart_cost`: its price a step, PARTNER_LANE_COST; `beside_mm`: from middle to middle how far off it costs nothing); `sibling_margin` (grid cells) makes the FIRST leg
    of a side route with room reserved for its sibling (the bus corridor
    wide-probe trick), retried without the margin if it fails outright."""
    from single_ended_routing import _route_leg, _path_to_segments_vias
    from obstacle_map import (add_segments_list_as_obstacles, remove_segments_list_from_obstacles,
                              add_vias_list_as_obstacles, remove_vias_list_from_obstacles,
                              add_pads_via_keepout, remove_pads_via_keepout,
                              get_same_net_through_hole_positions)
    partner_pads = partner_pads or []
    config = _replace(config, path_only=True, **(dict(max_iterations=min(steps, config.max_iterations), hard_cap=True) if steps else {}))
    _lane = (0, 0, None)
    _pts = [(int(p[0]), int(p[1]), int(p[2])) for p in attract_path] if attract_path else []
    if _pts:
        # The partner leg as this leg's lane, tight and dear: free out to the
        # leg's place beside it (half the reach), the price rising over the
        # other half to the full one -- the sibling's side must win against
        # everything short of a hard obstacle, on its layer.
        try:
            _att_mm = env_knobs.HYBRID_COUPLE_RADIUS
        except ValueError:
            _att_mm = 1.0
        from lane_price import lane_terms
        from routing_defaults import PARTNER_LANE_COST
        _lane = lane_terms(config, _pts, cost=PARTNER_LANE_COST if apart_cost is None else apart_cost,
                           free_mm=_att_mm / 2 if beside_mm is None else beside_mm, ramp_mm=_att_mm / 2)
    router = GridRouter(
        via_cost=config.via_cost_units(), h_weight=config.heuristic_weight,
        turn_cost=config.turn_cost, via_proximity_cost=config.via_proximity_cost_int(),
        layer_costs=config.get_layer_costs(),
        lane_free=_lane[0], lane_ramp=_lane[1], lane_prices=_lane[2])
    if attract_path:
        router.set_lane_path(_pts)
        if config.verbose:
            # Mechanism narration, not an outcome: the coupling heuristic
            # engaging is the normal case, once per leg.
            print(f"      leg couple: net {net_id} kept beside its partner leg "
                  f"({len(attract_path)} pts, free {_lane[0]} + ramp {_lane[1]} grid)")
    nlayers = len(config.layers)
    own_tol = _launch_assoc_tol(config)
    # An existing same-net through-hole (the net's THT pads + any pre-placed via,
    # e.g. a hand-placed escape via) already connects all layers, so a leg whose
    # path lands on that cell must REUSE it -- not stack a second coincident via a
    # hole-to-hole bust. Mirror the multipoint router's reuse set.
    reuse_holes = set(get_same_net_through_hole_positions(pcb_data, net_id, config))
    from obstacle_map import via_stops_short
    for _v in (getattr(pcb_data, 'vias', None) or []):
        # A blind/micro via is not an every-layer hole (found reviewing #1268);
        # _path_to_segments_vias rides it within its span on its own.
        if _v.net_id == net_id and not via_stops_short(_v, pcb_data):
            reuse_holes.add(coord.to_grid(_v.x, _v.y))

    # Register the coupled middle's OWN (this-net) vias as reuse holes, and if the
    # near-end via spans a layer range, let the leg arrive on any layer in that span
    # (see the mid_vias note in the docstring). This kills the redundant transition
    # via that otherwise lands beside the middle via a hole-to-hole bust.
    mid_vias = mid_vias or []
    mid_target_layers = None
    for _v in mid_vias:
        if _v.net_id != net_id:
            continue
        if not via_stops_short(_v, pcb_data):
            reuse_holes.add(coord.to_grid(_v.x, _v.y))
        if math.hypot(_v.x - mid_pt[0], _v.y - mid_pt[1]) <= own_tol:
            _sp = _via_routable_layer_indices(_v, layer_names[:nlayers], config)
            if len(_sp) >= 2:
                mid_target_layers = _sp

    # The leg endpoint: the terminal's own-net through-via (its access to the middle
    # layer) if one sits at the terminal, else the pad itself.
    ax, ay, alayer, on_via = term[0], term[1], term[2], False
    best = None
    for v in pair_vias:
        if v.net_id != net_id:
            continue
        # #369 A11: only a THROUGH via lets the leg start on any layer --
        # crediting a blind/micro via here opened sources on layers the via
        # never reaches (empty layers = unknown/through, this tool's own vias).
        _lys = getattr(v, 'layers', None) or []
        if _lys and not ('F.Cu' in _lys and 'B.Cu' in _lys):
            continue
        d = math.hypot(v.x - term[0], v.y - term[1])
        if d <= own_tol and (best is None or d < best[0]):
            best = (d, v.x, v.y, mid_pt[2])
    if best:
        ax, ay, alayer, on_via = best[1], best[2], best[3], True
    else:
        # A plated through-hole terminal pad (a connector pin) connects every
        # copper layer exactly like an own-net via: let the leg start on any
        # layer (#289 -- ecp5_mini's 1.27mm headers: an F.Cu-only start is
        # boxed in by the neighbouring pins' clearance, so every hybrid combo
        # failed even though the pin's own barrel reaches the middle's layer;
        # its position is already in reuse_holes so no second hole is drilled).
        from kicad_parser import pad_is_plated_through
        for _pad in (getattr(pcb_data, 'pads_by_net', {}) or {}).get(net_id, []):
            if not pad_is_plated_through(_pad):
                continue
            if math.hypot(_pad.global_x - term[0], _pad.global_y - term[1]) <= own_tol:
                on_via = True
                break

    # Same-net hole-to-hole gate (#300): reuse_holes lets the leg change layers
    # ON an own-net via, but nothing stopped A* from dropping a FRESH transition
    # via a couple of cells away from one (thunderscope M2_PER0_N: leg via
    # 0.284mm from its own coupled-middle via, vs drill/2+drill/2+h2h = 0.403).
    # Hole-to-hole is net-independent at the fab (#282), so block via placement
    # inside each own-net via's ring -- the via CELL itself stays open for
    # reuse, and only cells we actually flipped are un-blocked afterwards.
    h2h = getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0
    ring_cells = []
    if h2h > 0:
        own_vias = [v for v in (mid_vias or []) if v.net_id == net_id]
        own_vias += [v for v in (getattr(pcb_data, 'vias', None) or [])
                     if v.net_id == net_id]
        seen_ring = set()
        for _v in own_vias:
            vdrill = getattr(_v, 'drill', 0.0) or config.via_drill
            required = vdrill / 2.0 + config.via_drill / 2.0 + h2h
            gr = int(math.ceil(required / config.grid_step)) + 1
            cgx, cgy = coord.to_grid(_v.x, _v.y)
            for dgx in range(-gr, gr + 1):
                for dgy in range(-gr, gr + 1):
                    gx2, gy2 = cgx + dgx, cgy + dgy
                    if (gx2, gy2) == (cgx, cgy) or (gx2, gy2) in seen_ring:
                        continue
                    # mm-exact test (mirrors block_via_cells_near_drills)
                    cxm, cym = gx2 * config.grid_step, gy2 * config.grid_step
                    if math.hypot(cxm - _v.x, cym - _v.y) >= required:
                        continue
                    seen_ring.add((gx2, gy2))
                    if not obstacles.is_via_blocked(gx2, gy2):
                        ring_cells.append((gx2, gy2))
        if ring_cells:
            obstacles.add_blocked_vias_batch(np.array(ring_cells, dtype=np.int32))

    # The partner's copper is stamped at the rule KiCad grades P against N at
    # where one binds the pair (#1293 / #1526 / #1542), not at the partner's
    # class clearance: the coupled middle is laid at that rule's gap, so at a
    # gap below the class value the leg's own middle end and every cell around
    # it sat inside the partner middle's class halo and no leg could attach.
    # A pair the board gives a gap of its own on a layer (#1936) keeps it here
    # too: a leg attracted to its partner else runs beside it at the clearance.
    # The gap is one between tracks; a pad of the partner's (owner_ref) keeps
    # the clearance, whatever the parts' pitch.
    _partner_groups = []
    for _s in partner_segs:
        _cpv = config.coupled_pair_value(net_id, _s.net_id, 'track', _s.layer)
        _extra = 0.0
        _own_gap = config.legs_at_layer_width and not _s.owner_ref
        if _cpv is not None or _own_gap:
            _base = config.track_obstacle_clearance(
                _s.net_id, config.layer_clearance(
                    _s.layer, config.obstacle_clearance(_s.net_id), _s.net_id))
            _want = _base if _cpv is None else _cpv
            if _own_gap:
                _want = max(_want, config.pair_gap(_s.layer))
            _extra = _want - _base
        if _partner_groups and _partner_groups[-1][0] == _extra:
            _partner_groups[-1][1].append(_s)
        else:
            _partner_groups.append((_extra, [_s]))
    if not any(_e for _e, _ in _partner_groups):
        _partner_groups = [(0.0, partner_segs)]   # no pair rule: one stamp, as before
    for _extra, _grp in _partner_groups:
        add_segments_list_as_obstacles(obstacles, _grp, config, extra_clearance=_extra)
    add_vias_list_as_obstacles(obstacles, partner_vias, config)
    add_pads_via_keepout(obstacles, partner_pads, config)
    try:
        tgx, tgy = coord.to_grid(ax, ay)
        mgx, mgy = coord.to_grid(mid_pt[0], mid_pt[1])
        if (tgx, tgy) == (mgx, mgy) and (on_via or alayer == mid_pt[2]):
            # Truly coincident: the terminal already sits on the middle's end cell on
            # the SAME layer (or carries a through-via that spans all layers). If the
            # cell coincides but the LAYERS differ (a bare F.Cu escape end vs an
            # inner-layer middle), do NOT skip -- the leg must still drop the
            # F.Cu->inner transition via, or the terminal is left orphaned (#215).
            return [], [], 0, []
        # On a through-via the leg may leave on any layer; off a bare pad it must
        # start on the pad's own layer.
        sources = ([(tgx, tgy, l) for l in range(nlayers)] if on_via
                   else [(tgx, tgy, alayer)])
        # Multipoint awareness (#444): island tap sets replace the single
        # anchor -- the route may launch from / land on ANY cell of the
        # terminal's existing copper island (its stub, pad, or via on every
        # layer it spans), so wiring THROUGH a terminal's via in passing
        # serves the terminal instead of forcing a separate spur. Taps are
        # (gx, gy, layer, owner_x, owner_y); the weld below uses the OWNER
        # of the cell actually chosen (never a distant anchor).
        obstacles.clear_allowed_cells()
        obstacles.clear_source_target_cells()
        # A tap is a legal launch / land only where this net's track may stand
        # (#1487): marked source/target it would be exempt from clearance like
        # the one exact endpoint cell below, and an island cell inside the
        # partner's (or a neighbour's) halo then carried the leg's last cell,
        # and its weld to the owner, below clearance -- smartknob /STRAIN_S-
        # landed on (80.70, 80.60), 0.07 mm from /STRAIN_S+, and welded back to
        # its island at (80.679, 80.621). A blocked tap is dropped; the island
        # offers its free cells, and the exact endpoints keep their exemption.
        _src_own = {}
        _tgt_own = {}
        if source_taps:
            for _t in source_taps:
                _c = (int(_t[0]), int(_t[1]), int(_t[2]))
                if not obstacles.is_blocked(*_c):
                    _src_own[_c] = (_t[3], _t[4])
            sources = list({*sources, *_src_own.keys()})
        if target_taps:
            for _t in target_taps:
                _c = (int(_t[0]), int(_t[1]), int(_t[2]))
                if not obstacles.is_blocked(*_c):
                    _tgt_own[_c] = (_t[3], _t[4])
        targets = ([(mgx, mgy, l) for l in mid_target_layers] if mid_target_layers
                   else [(mgx, mgy, mid_pt[2])])
        if target_taps:
            targets = list({*targets, *_tgt_own.keys()})
        # Mark ONLY the exact endpoint cells as source/target so the A* can start/end
        # ON them even when foreign clearance blocks them (the terminal pad / coupled-
        # middle end sits in a neighbour's keep-out). Issue #244: do NOT add a +-2
        # allowed-cell HALO -- that exempted a whole 5x5 block near each junction from
        # clearance, letting a leg graze/cross a neighbour pair's leg there (butterstick
        # D3_N x D2_N on In2.Cu). Without the halo the leg must honour every clearance,
        # so it can't create a DRC violation; it just declines to route if truly boxed.
        for sgx, sgy, slayer in sources:
            obstacles.add_source_target_cell(sgx, sgy, slayer)
        for tgt_l in (mid_target_layers or [mid_pt[2]]):
            obstacles.add_source_target_cell(mgx, mgy, tgt_l)
        for _tgx, _tgy, _tl in (_tgt_own or {}):
            obstacles.add_source_target_cell(_tgx, _tgy, _tl)
        path, it = _route_leg(router, obstacles, config, sources, targets,
                              sibling_margin, pcb_data, net_id)
        if path is None and sibling_margin:
            # Reserved sibling room doesn't fit here -- route at normal width
            # (the sibling leg then finds its own way; completion beats room).
            if config.verbose:
                print(f"      leg couple: sibling-room margin ({sibling_margin} cells) "
                      f"unroutable for net {net_id}; retrying without")
            path, _it2 = _route_leg(router, obstacles, config, sources, targets,
                                    0, pcb_data, net_id)
            it += _it2
        obstacles.clear_allowed_cells()
        obstacles.clear_source_target_cells()
        if path is None:
            import os as _os
            if env_knobs.HYBRID_LEG_DEBUG:
                print(f"      LEG FAIL net={net_id} term=({term[0]:.2f},{term[1]:.2f},L{term[2]}) "
                      f"anchor=({ax:.2f},{ay:.2f},L{alayer},via={on_via}) "
                      f"mid=({mid_pt[0]:.2f},{mid_pt[1]:.2f},L{mid_pt[2]}) "
                      f"src_cells={sources} tgt_layers={mid_target_layers or [mid_pt[2]]} iters={it}")
                if env_knobs.HYBRID_LEG_DEBUG == '2':
                    for lyr in range(nlayers):
                        print(f"        map L{lyr} around term (x: {tgx-20}..{tgx+20}, y: {tgy-10}..{tgy+70}):")
                        for gy2 in range(tgy - 10, tgy + 71, 2):
                            row = ''.join(
                                ('S' if (gx2, gy2) == (tgx, tgy) else
                                 'T' if (gx2, gy2) == (mgx, mgy) else
                                 '#' if obstacles.is_blocked(gx2, gy2, lyr) else '.')
                                for gx2 in range(tgx - 20, tgx + 21))
                            print(f"          {gy2:5d} {row}")
            return None, None, 0, None
        _start_orig = (ax, ay, layer_names[path[0][2]])
        _own = _src_own.get(tuple(path[0]))
        if _own is not None:
            _start_orig = (_own[0], _own[1], layer_names[path[0][2]])
        _end_orig = (mid_pt[0], mid_pt[1], layer_names[mid_pt[2]])
        _own = _tgt_own.get(tuple(path[-1]))
        if _own is not None:
            _end_orig = (_own[0], _own[1], layer_names[path[-1][2]])
        ps, pv = _path_to_segments_vias(
            path, coord, layer_names, net_id, config,
            _start_orig, _end_orig,
            through_hole_positions=reuse_holes, pcb_data=pcb_data)
        _collapse_leg_attach_join(ps, (mid_pt[0], mid_pt[1]), config, pcb_data, net_id,
                                  partner_segs, partner_vias=partner_vias)
        return ps, pv, it, path
    finally:
        for _extra, _grp in _partner_groups:
            remove_segments_list_from_obstacles(obstacles, _grp, config,
                                                extra_clearance=_extra)
        remove_vias_list_from_obstacles(obstacles, partner_vias, config)
        remove_pads_via_keepout(obstacles, partner_pads, config)
        if ring_cells:
            obstacles.remove_blocked_vias_batch(np.array(ring_cells, dtype=np.int32))


#: #1303: a re-ask candidate SPLITS the pair when the share of its route that
#: runs alongside the partner falls below this fraction of the composed
#: pair's share.
SEAM_SPLIT_SHARE = 0.5


def seam_coupling(segs, p_net_id, n_net_id, max_gap=None):
    """#1303: (alongside mm, route mm) of a seam re-ask's copper: the length
    of P and N side by side -- KiCad's coupling geometry
    (`net_queries.diff_pair_coupling`): parallel facing spans on one layer, at
    any distance (or up to MAX_GAP), as KiCad counts them when the board sets no
    maximum gap -- and the route's length, max(P, N). No obstruction test: a candidate is not
    on the board. Distance is the re-ask score's business (`_split_len`)."""
    from net_queries import diff_pair_coupling
    p_tracks = [s for s in segs if s.net_id == p_net_id]
    n_tracks = [s for s in segs if s.net_id == n_net_id]
    c = diff_pair_coupling(None, p_net_id, n_net_id, None, max_gap,
                           p_tracks=p_tracks, n_tracks=n_tracks,
                           obstruction=False)

    def _len(tracks):
        return sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
                   for s in tracks)
    return c['coupled_mm'], max(_len(p_tracks), _len(n_tracks))


def seam_splits_pair(base_segs, cand_segs, p_net_id, n_net_id, config):
    """#1303: does a #444 re-ask candidate SPLIT the pair the composed route
    keeps together? Returns None when it does not, else (base share,
    candidate share) for the rejection message.

    Both re-asks priced a candidate by length, vias and `_split_len` alone,
    so on imx6ulz DQS0 the joint re-ask swapped a coupled middle for P on
    In2.Cu and N on B.Cu (0 mm alongside) because the composed pair's long
    legs scored worse (185.0 -> 100.4); CLK0's candidate put P on F.Cu and
    N on B.Cu the same way.

    The test is the SHARE of the route that runs alongside the partner
    (`seam_coupling`, capped at 1: KiCad's measure counts a span once per
    facing partner segment), never its absolute length: a re-ask exists to
    remove the composed route's detours, and a shorter route carries less
    coupled length by construction (ottercast EPHY_TX: a 44 mm composed leg,
    95% alongside, against a 6 mm re-ask 69% alongside). Nor is it measured
    at the gap the pair was routed at: a re-ask is one single-ended A* per
    net attracted to its partner, so it runs alongside at the routing
    clearance or wider -- at 1.5x the gap nearly every candidate reads 0 mm
    coupled. Gating there refused every re-ask on a coupled middle, shipped
    the composed detours instead, and cost 13 corpus boards a net or more
    (esp32s3_m2_som 1 -> 6: SPICLK's F.Cu middle swung across the U3 -> J2
    corridor its GPIOs need; the straight re-ask ran on B.Cu at a 0.3 mm
    gap).

    A composed route with less than one pitch alongside has no coupled run
    to lose."""
    b_al, b_len = seam_coupling(base_segs, p_net_id, n_net_id)
    if b_len <= 0 or b_al < config.track_width + config.diff_pair_gap:
        return None
    c_al, c_len = seam_coupling(cand_segs, p_net_id, n_net_id)
    b_share = min(1.0, b_al / b_len)
    c_share = min(1.0, c_al / c_len) if c_len > 0 else 0.0
    if c_share >= SEAM_SPLIT_SHARE * b_share:
        return None
    return b_share, c_share


def _hole_spread_uncouples(base_segs, cand_segs, p_net_id, n_net_id, config):
    """Does a #444 re-ask leave a coupled pair standing apart, where the hole
    rule holds its vias wider than the clearance (`_own_hole_floor`)? The
    single-ended re-ask runs on from via to via at the vias' distance, past
    what reads coupled, and in a narrow channel no later pass brings the two
    together. Asked only there: at the clearance's own spacing the same test
    refuses good re-asks (`seam_splits_pair`)."""
    if _own_hole_floor(config, p_net_id, n_net_id) <= config.pair_clearance(p_net_id, n_net_id, None, kind='stack'):
        return False
    from diff_pair_custody import COUPLED_GAP_FACTOR, coupled_floor_mm, meets_coupled_floor
    gap = config.diff_pair_gap
    floor = coupled_floor_mm(config.track_width, gap)

    def coupled(segs):
        return meets_coupled_floor(*seam_coupling(segs, p_net_id, n_net_id, COUPLED_GAP_FACTOR * gap), floor)
    return coupled(base_segs) and not coupled(cand_segs)


def pull_to_pair_gap(cand_segs, pcb_data, p_net_id, n_net_id, mover,
                     config, cand_vias=None, replaces=None):
    """#1542: lay the single-ended pieces of a pair -- a hybrid's terminal
    legs, a #444 seam re-ask -- AT the gap the pair is routed at where they
    run alongside, when a rule binding P against N governs the pair.

    Those pieces are single-ended grid A* routes attracted to the partner, so
    P and N run alongside at the nearest grid pitch the rule allows, never at
    the routed gap: under a 0.1 mm pair rule with 0.13 mm tracks on a 0.1 mm
    grid the pitch is 0.3 (a 0.17 gap) on an axis and 4 diagonal cells (0.153)
    at 45 degrees, while the coupled middle sits at 0.1 -- and such copper
    reads uncoupled (`diff_pair_custody.COUPLED_GAP_FACTOR` x the gap). Under
    the class clearance the same quantum is a fraction of the gap and the run
    reads coupled, which is why only a pair rule exposes it.

    Each of ``mover``'s tracks that runs parallel to a partner track
    on its layer, at an edge gap above the routed gap by no more than one grid
    step, is translated toward the partner to the routed gap. A vertex between
    two such tracks moves to the intersection of their shifted lines; a vertex
    joining one to an unshifted track slides along that track; an end, a
    junction, a via or a pad stays put, and a track shifted beside one goes
    over at 45 degrees there and runs parallel from it. Each connected run of moved vertices
    is kept only when every P/N edge on its moved tracks clears the pair rule,
    the pair does not cross, and no moved track grazes foreign copper
    (`_connector_grazes_foreign_copper`); a run that fails stays where the A*
    laid it. With no pair rule on any layer it returns ``cand_segs`` itself."""
    import dataclasses
    layers = {s.layer for s in cand_segs if s.net_id in (p_net_id, n_net_id)}
    rule = {l: config.coupled_pair_value(p_net_id, n_net_id, 'track', l)
            for l in layers}
    rule = {l: v for l, v in rule.items() if v is not None}
    if not rule:
        return cand_segs
    fixed = n_net_id if mover == p_net_id else p_net_id
    gstep = config.grid_step
    eps = 1e-6
    mov = [s for s in cand_segs if s.net_id == mover]
    fix = [s for s in cand_segs if s.net_id == fixed]

    def _target(layer):
        # A micron above a least gap, for the rounding. A tuning profile's gap
        # is the greatest one too (#1936): that is met as it stands.
        own = config.legs_at_layer_width
        return max(rule[layer], config.pair_gap(layer) or 0.0) + (0.0 if own else 0.001)

    # Per-segment shift vector toward the partner (absent = not shifted).
    shift = {}
    for s in mov:
        if s.layer not in rule:
            continue
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        L = math.hypot(dx, dy)
        if L < 1e-6:
            continue
        ux, uy = dx / L, dy / L
        best = None
        for f in fix:
            if f.layer != s.layer:
                continue
            fdx, fdy = f.end_x - f.start_x, f.end_y - f.start_y
            fL = math.hypot(fdx, fdy)
            if fL < 1e-6 or abs(ux * fdy - uy * fdx) / fL > 0.02:
                continue  # not parallel
            # signed perpendicular offsets of f's endpoints from s's line
            o1 = -(f.start_x - s.start_x) * uy + (f.start_y - s.start_y) * ux
            o2 = -(f.end_x - s.start_x) * uy + (f.end_y - s.start_y) * ux
            if abs(o1 - o2) > 1e-3:
                continue
            # the two tracks must face each other along s (a grid step is just
            # enough: not one more or less by the last bit of a length)
            t1 = (f.start_x - s.start_x) * ux + (f.start_y - s.start_y) * uy
            t2 = (f.end_x - s.start_x) * ux + (f.end_y - s.start_y) * uy
            if min(max(t1, t2), L) - max(min(t1, t2), 0.0) < min(0.5 * L, 0.1) - eps:
                continue
            gap = abs(o1) - s.width / 2 - f.width / 2
            excess = gap - _target(s.layer)
            if excess <= 1e-4 or excess > gstep + 1e-3:
                continue
            if best is None or gap < best[0] - eps:
                sgn = 1.0 if o1 > 0 else -1.0
                best = (gap, (-uy * sgn * excess, ux * sgn * excess))
        if best is not None:
            shift[id(s)] = best[1]
    if not shift:
        return cand_segs

    def _key(x, y, layer):
        return (round(x, 4), round(y, 4), layer)

    # Vertices that must not move: ends, junctions, vias, pads, and points the
    # mover's other copper (board stubs, other layers' vias) lands on.
    deg = {}
    for s in mov:
        for k in (_key(s.start_x, s.start_y, s.layer), _key(s.end_x, s.end_y, s.layer)):
            deg.setdefault(k, []).append(s)
    pinned = set()
    for s in (getattr(pcb_data, 'segments', None) or []):
        if s.net_id == mover and id(s) not in (replaces or ()):
            pinned.add(_key(s.start_x, s.start_y, s.layer))
            pinned.add(_key(s.end_x, s.end_y, s.layer))
    pin_pts = [(v.x, v.y) for v in list(getattr(pcb_data, 'vias', None) or [])
               + list(cand_vias or []) if v.net_id == mover]
    pin_pts += [(p.global_x, p.global_y)
                for p in (getattr(pcb_data, 'pads_by_net', None) or {}).get(mover, [])]
    # a layer change of the re-asked copper itself sits where its own
    # segments on two layers meet
    by_xy = {}
    for (x, y, l) in deg:
        by_xy.setdefault((x, y), set()).add(l)
    for (x, y), ls in by_xy.items():
        if len(ls) > 1:
            pin_pts.append((x, y))

    def _pinned(k):
        if k in pinned or len(deg.get(k, ())) != 2:
            return True
        return any(abs(k[0] - px) < 1e-3 and abs(k[1] - py) < 1e-3 for px, py in pin_pts)

    def _line(s, d):
        return (s.start_x + d[0], s.start_y + d[1], s.end_x - s.start_x, s.end_y - s.start_y)

    def _meet(a, b):
        ax, ay, adx, ady = a
        bx, by, bdx, bdy = b
        den = adx * bdy - ady * bdx
        if abs(den) < 1e-9:
            return None
        t = ((bx - ax) * bdy - (by - ay) * bdx) / den
        return ax + t * adx, ay + t * ady

    new_pt = {}
    for k, segs in deg.items():
        if not any(id(s) in shift for s in segs) or _pinned(k):
            continue
        a, b = segs
        da, db = shift.get(id(a), (0.0, 0.0)), shift.get(id(b), (0.0, 0.0))
        mag = max(math.hypot(*da), math.hypot(*db))
        pt = _meet(_line(a, da), _line(b, db))
        if pt is None or math.hypot(pt[0] - k[0], pt[1] - k[1]) > 3.0 * mag:
            d = da if id(a) in shift else db
            pt = (k[0] + d[0], k[1] + d[1])
        new_pt[k] = pt
    if not new_pt:
        return cand_segs

    # Each run of moved vertices (joined through the segments they share) is
    # applied and judged on its own, so one tight spot does not cost the rest.
    seg_keys = {id(s): (_key(s.start_x, s.start_y, s.layer), _key(s.end_x, s.end_y, s.layer))
                for s in mov}
    parent = {k: k for k in new_pt}

    def _find(k):
        while parent[k] != k:
            parent[k] = parent[parent[k]]
            k = parent[k]
        return k
    for s in mov:
        ks, ke = seg_keys[id(s)]
        if ks in new_pt and ke in new_pt:
            parent[_find(ks)] = _find(ke)
    runs = {}
    for k in new_pt:
        runs.setdefault(_find(k), []).append(k)

    out = list(cand_segs)
    for run in runs.values():
        run_pts = set(run)
        trial, moved = [], []
        for s in out:
            if s.net_id != mover:
                trial.append(s)
                continue
            ks = _key(s.start_x, s.start_y, s.layer)
            ke = _key(s.end_x, s.end_y, s.layer)
            if ks not in run_pts and ke not in run_pts:
                trial.append(s)
                continue
            a = new_pt[ks] if ks in run_pts else (s.start_x, s.start_y)
            b = new_pt[ke] if ke in run_pts else (s.end_x, s.end_y)
            way = [a, b]
            if eight_ways.straight((s.start_x, s.start_y), (s.end_x, s.end_y)):
                # (the piece across at the end that stays, the run at the pair's gap from there)
                way = min(eight_ways.ways(a, b), key=lambda w: round(math.dist(*(w[:2] if ke in run_pts else w[-2:])), 6))
            for u, v in zip(way, way[1:]):
                ns = dataclasses.replace(s, start_x=u[0], start_y=u[1], end_x=v[0], end_y=v[1],
                                         start_x_str='', start_y_str='',
                                         end_x_str='', end_y_str='')
                trial.append(ns)
                moved.append(ns)
        if any(_seg_to_seglist_min_edge(s.start_x, s.start_y, s.end_x, s.end_y,
                                        s.width, s.layer, fix)
               < config.pair_clearance(p_net_id, n_net_id, s.layer) - eps
               for s in moved):
            continue
        if _pn_tracks_cross_full(trial, pcb_data, p_net_id, n_net_id):
            continue
        if _connector_grazes_foreign_copper(moved, pcb_data, p_net_id, n_net_id, config):
            continue
        out = trial   # runs share no segment, so later keys still match
    return out


def _split_len(p_segs, n_segs):
    """mm of the two lines' track farther than 1 mm from every track of the other on the same layer: what ships uncoupled"""
    out = 0.0
    for own, other in ((p_segs, n_segs), (n_segs, p_segs)):
        for s in own:
            L = math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
            if L < 1e-9:
                continue
            n = max(1, int(L / 0.2))
            far = sum(_seg_to_seglist_min_edge(x, y, x, y, 0.0, s.layer, other) > 1.0
                      for x, y in ((s.start_x + (s.end_x - s.start_x) * t / n, s.start_y + (s.end_y - s.start_y) * t / n) for t in range(n + 1)))
            out += L * far / (n + 1)
    return out


def _pair_pitch(config):
    """mm from the middle of one line of a pair to the middle of the other that still reads as beside each other (diff_pair_custody.COUPLED_GAP_FACTOR), and
    leaves a line of the grid to run on"""
    from diff_pair_custody import COUPLED_GAP_FACTOR
    return config.track_width + max(COUPLED_GAP_FACTOR * config.diff_pair_gap, config.diff_pair_gap + config.grid_step)


def _room_for_partner(config):
    """grid cells that the first line of a pair's leg leaves beside it, so that the lane it takes holds both"""
    return int(math.ceil(max(0.0, config.track_width + config.diff_pair_gap - config.clearance) / config.grid_step)) if env_knobs.HYBRID_COUPLE else 0


def _both_lines_again(pcb_data, own, config, segs, vias, ask, terminal_pads, replaces=()):
    """THE TWO LINES OF A PAIR'S WAY (SEGS, VIAS), put together from a coupled middle and the single legs of its ends, EACH ASKED FOR ONCE MORE AS A WHOLE:
    such a way carries detours that no single search makes (#444). The cheapest that lays clean is taken, where it is cheaper (`pair_way_costs`).

    Asked four ways. BESIDE THE PARTNER as it lies, either line first: so a good middle stays. AFRESH, either first as though the pair were not laid, with
    room for the other, which then goes beside it: so a bad one goes. (Beside a middle that is led round, the first line goes round with it. On six boards'
    pairs the fresh ways came to a third less than the best of the others, and take a few hundredths of a second.)

    ASK(net, its partner's tracks, its partner's vias, its own vias, whether it is to leave room for its partner, mm off its partner that cost nothing, None:
    as the legs of a pair go) -> (tracks, vias), None without a way.
    TERMINAL_PADS: {net: pads} to be joined, None: all of the net's. REPLACES: the ids of copper on the board that this stands for. SEGS None: no such way was
    found, and the pair is asked for afresh alone.
    -> (tracks, vias, what the way came to, what it comes to now) or None; the share beside the partner (before, then) that the best of those refused for
    it would have left, or None"""
    cost = lambda ss, vv: pair_way_costs({'new_segments': ss, 'new_vias': vv}, own, config, config.diff_pair_gap)[0]                    # noqa: E731
    was, best, split = math.inf if segs is None else cost(segs, vias), None, None
    for fresh in (False, True) if segs is not None else (True,):
        for first, second in (own, own[::-1]):
            laid, drilled, asked = list(segs or ()), list(vias or ()), []
            for net, mate in ((first, second), (second, first)):
                alone = fresh and net == first
                its = [v for v in drilled if v.net_id == net and not fresh]
                got = ask(net, *(([], []) if alone else ([q for q in laid if q.net_id == mate], [v for v in drilled if v.net_id == mate])), its, alone,
                          _pair_pitch(config) if fresh else None)
                if got is None:
                    if fresh:
                        break
                    continue
                # (a via of its own that the line changes layers at again is not among those it lays)
                used = [v for v in its if len({q.layer for q in got[0] for x, y in ((q.start_x, q.start_y), (q.end_x, q.end_y))
                                               if math.hypot(x - v.x, y - v.y) < v.size / 2}) > 1]
                laid = [q for q in laid if q.net_id != net] + got[0]
                drilled = [v for v in drilled if v.net_id != net] + got[1] + used
                asked.append(net)
            if not asked or fresh and len(asked) < 2:
                continue
            for mover in asked[::-1]:
                laid = pull_to_pair_gap(laid, pcb_data, *own, mover, config, cand_vias=drilled, replaces=replaces or None)
            if (_pn_tracks_cross_full(laid, pcb_data, *own) or _connector_grazes_foreign_copper(laid, pcb_data, *own, config)
                    or not _hybrid_route_connects(pcb_data, *own, laid, drilled, terminal_pads=terminal_pads, replaces=replaces or None)):
                continue
            if segs is not None:
                # #1303: this dissolves the seams of a coupled pair; it never splits the pair
                apart = seam_splits_pair(segs, laid, *own, config)
                if apart:
                    split = apart if split is None or apart[1] > split[1] else split
                    continue
                if _hole_spread_uncouples(segs, laid, *own, config):
                    continue
            now = cost(laid, drilled)
            if best is None or now < best[3]:
                best = laid, drilled, was, now
    return (best if best and best[3] < was - 0.2 else None), (split if best is None else None)


def seam_reask_chain_leg(pcb_data, pair, config, leg_obstacles, layer_names,
                         leg_result):
    """#444 chain-completion seam re-ask for ONE committed chain leg.

    Runs after the whole chain routed (pose, hybrid, or relocated legs alike):
    each net's leg copper is re-asked as ONE island-aware A*, and the pair of
    replacements is accepted or reverted JOINTLY (`_both_lines_again`). Mutates pcb_data and leg_result in place on accept. Returns True
    when the leg was replaced."""
    import os as _os
    if getattr(config, 'quick', 0) >= 2:
        return False
    terms = leg_result.get('_leg_terms')
    if not terms:
        return False
    term_a, term_b = terms
    coord = GridCoord(config.grid_step)
    nlayers = len(config.layers)
    p_id, n_id = pair.p_net_id, pair.n_net_id

    def _pad_layer_idx(pad):
        for i, l in enumerate(config.layers):
            if l in pad.layers:
                return i
        return 0

    _term_pt = {
        (p_id, 'src'): (term_a[0].global_x, term_a[0].global_y, _pad_layer_idx(term_a[0])),
        (p_id, 'tgt'): (term_b[0].global_x, term_b[0].global_y, _pad_layer_idx(term_b[0])),
        (n_id, 'src'): (term_a[1].global_x, term_a[1].global_y, _pad_layer_idx(term_a[1])),
        (n_id, 'tgt'): (term_b[1].global_x, term_b[1].global_y, _pad_layer_idx(term_b[1])),
    }
    def _and_those_beyond(net, pads):
        """the leg's two pads and every other of the net's that hangs together with them as the chain lies: another leg may
        have set out from the copper of this one, and a way that left it was taken for good because these two pads were joined"""
        from check_connected import check_net_connectivity
        segs, vias = [s for s in pcb_data.segments if s.net_id == net], [v for v in pcb_data.vias if v.net_id == net]
        return pads + [q for q in pcb_data.pads_by_net.get(net, ()) if not any(q is p for p in pads)
                       and check_net_connectivity(net, segs, vias, [*pads, q]).get('connected')]

    _leg_pads = {p_id: _and_those_beyond(p_id, [term_a[0], term_b[0]]), n_id: _and_those_beyond(n_id, [term_a[1], term_b[1]])}
    _leg_seg_ids = {id(s) for s in leg_result.get('new_segments') or []}
    _leg_via_ids = {id(v) for v in leg_result.get('new_vias') or []}

    def _reask(net, par_leg, par_v, own_v, room, beside_mm):
        partner = n_id if net == p_id else p_id
        par_all = par_leg + [s for s in pcb_data.segments
                             if s.net_id == partner and id(s) not in _leg_seg_ids]
        par_v = par_v + [v for v in pcb_data.vias
                         if v.net_id == partner and id(v) not in _leg_via_ids]
        src_t = _term_pt[(net, 'src')]
        tgt_t = _term_pt[(net, 'tgt')]
        own_isl_s = [s for s in pcb_data.segments
                     if s.net_id == net and id(s) not in _leg_seg_ids]
        own_isl_v = [v for v in pcb_data.vias
                     if v.net_id == net and id(v) not in _leg_via_ids]
        staps = _terminal_island_taps((src_t[0], src_t[1]), own_isl_s, own_isl_v,
                                      coord, layer_names)
        ttaps = _terminal_island_taps((tgt_t[0], tgt_t[1]), own_isl_s, own_isl_v,
                                      coord, layer_names)
        attract = None if room else _ordered_grid_path(
            par_leg or par_all, (src_t[0], src_t[1]), coord, layer_names)
        ppads = pcb_data.pads_by_net.get(partner, [])
        obs_s = par_all + [seg for pad in ppads
                           for seg in _pad_obstacle_segments(pad, layer_names)]
        pair_vias_all = [v for v in pcb_data.vias if v.net_id in (p_id, n_id)]
        got = _route_hybrid_leg(
            pcb_data, net, config, leg_obstacles, layer_names, coord,
            tgt_t, src_t, obs_s, par_v, pair_vias_all, partner_pads=ppads,
            mid_vias=own_v,
            attract_path=attract if attract else None, sibling_margin=_room_for_partner(config) if room else 0,
            source_taps=staps or None, target_taps=ttaps or None, steps=REASK_STEPS, beside_mm=beside_mm)
        if got[0] is None:
            return None
        return got[0], got[1]

    old_segs = list(leg_result.get('new_segments') or [])
    old_vias = list(leg_result.get('new_vias') or [])
    best, split = _both_lines_again(pcb_data, (p_id, n_id), config, old_segs, old_vias, _reask, _leg_pads, _leg_seg_ids | _leg_via_ids)
    if split is not None:
        print(f"      #444 chain seam re-ask rejected: it splits the pair "
              f"({split[0]:.0%} -> {split[1]:.0%} of the route alongside "
              f"its partner)")
    if best is None:
        return False
    print(f"      #444 chain seam re-ask: leg replaced "
          f"(score {best[2]:.1f} -> {best[3]:.1f})")
    from pcb_modification import add_route_to_pcb_data, remove_route_from_pcb_data
    remove_route_from_pcb_data(pcb_data, {'new_segments': old_segs,
                                          'new_vias': old_vias})
    leg_result['new_segments'] = best[0]
    leg_result['new_vias'] = best[1]
    add_route_to_pcb_data(pcb_data, leg_result, debug_lines=config.debug_lines)
    return True


def route_diff_pair_with_obstacles(pcb_data: PCBData, diff_pair: DiffPairNet,
                                    config: GridRouteConfig,
                                    obstacles: GridObstacleMap,
                                    *args, **kwargs) -> Optional[dict]:
    """Route a differential pair; see `_route_diff_pair_with_obstacles_impl`.

    THE WAY OF A PAIR THAT OTHER NETS ARE TIMED TO (`config.timed_pairs`: a
    memory's strobe or clock) is worth what it makes of them too. Each is
    drawn out to the pair afterwards (match_lengths), so a mm of the pair
    beyond the longest straight way in its group costs one more for each of
    them. A strobe led 38 mm round three sides of a memory, to save two vias
    a line, had nine nets drawn out to it by 227 mm. So where the way found is
    longer than that straight way the pair is asked for once more, its vias as
    much cheaper as its length is dearer, and of the two the way is taken that
    comes to less in all (`_worth_with_its_group`).

    A PAIR AT ANY PRICE IS NONE: asked for as a whole, between its two terminals, a way that asks for much more track than two single lines
    would (`asks_too_much`) is refused as one that was not found, with who stands in the way of a nearer one: once those are taken up the
    pair has its short way and they have theirs. (A search that finds every way there is led two pairs of a card's edge 90 mm round all the
    others, for 43.) Where that helps nothing either, the last resort lays it all the same if two single lines are no cheaper, as the
    ground is (`_route_direct_coupled_middle`).
    """
    result = _with_its_group(pcb_data, diff_pair, config, obstacles, *args, **kwargs)
    over = None if kwargs or not _is_a_way(result) else asks_too_much(pcb_data, diff_pair, result, config)
    if over is None:
        return result
    print(f"  The pair {over}: not laid at that price")
    look = _route_diff_pair_via_sites(pcb_data, diff_pair, config, obstacles, *args, look=True)
    if _is_a_way(look):
        if asks_too_much(pcb_data, diff_pair, look, config) is None:
            return look
        look = {'failed': True, 'iterations': look.get('iterations', 0), 'blocked_cells_forward': [], 'blocked_cells_backward': []}
    return look and {**look, 'asks_too_much': True}


def asks_too_much(pcb_data, diff_pair, result, config) -> Optional[str]:
    """how much more the way of a pair of two terminals asks for than two single lines would, in words (diff_pair_multipoint._leg_asks);
    None where it is no more than its due"""
    from diff_pair_multipoint import _leg_asks, get_diff_pair_terminals
    ends = get_diff_pair_terminals(pcb_data, diff_pair.p_net_id, diff_pair.n_net_id)
    over = _leg_asks(result, diff_pair, *ends, config) if len(ends) == 2 else None
    return over and over[2]


def _with_its_group(pcb_data, diff_pair, config, obstacles, *args, **kwargs):
    """the way of a pair, or a shorter one with more vias where the nets that are timed to it gain more by that (`route_diff_pair_with_obstacles`)"""
    others, longest = config.timed_pairs.get(diff_pair.p_net_id, (0, 0.0))
    if not others:
        return _route_diff_pair_via_sites(pcb_data, diff_pair, config, obstacles, *args, **kwargs)
    own = (diff_pair.p_net_id, diff_pair.n_net_id)
    alone = _replace(config, timed_pairs={})        # (what asks for the pair again inside a search asks for that one way)
    first = _route_diff_pair_via_sites(pcb_data, diff_pair, alone, obstacles, *args, **kwargs)
    if not _is_a_way(first) or max(_mm_of(first, own)) <= longest:
        return first
    cheap = _replace(alone, via_cost=max(1, round(config.via_cost * 2 / (2 + others))))
    second = _route_diff_pair_via_sites(pcb_data, diff_pair, cheap, obstacles, *args, **kwargs)
    if not _is_a_way(second):
        return first
    worth = [_worth_with_its_group(r, own, others, longest, config) for r in (first, second)]
    said = [f"{max(_mm_of(r, own)):.1f} mm with {sum(v.net_id in own for v in r.get('new_vias') or ())} via(s)" for r in (first, second)]
    better = worth[1] < worth[0] - 1e-6
    if said[0] != said[1]:
        print(f"  {others} net(s) are timed to this pair, their longest straight way {longest:.1f} mm: "
              f"{said[better]} rather than {said[not better]}")
    return second if better else first


def _is_a_way(result) -> bool:
    return isinstance(result, dict) and not (result.get('failed') or result.get('probe_blocked') or result.get('connector_graze'))


def _mm_of(result, own):
    """[mm of new track of each net of OWN]"""
    return [sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in result.get('new_segments') or () if s.net_id == n) for n in own]


def _worth_with_its_group(result, own, others, longest, config) -> float:
    """mm of track that a pair's way comes to with the OTHERS timed to it: its two lines, its vias as the router prices them, and what each of
    the others is drawn out by where the pair is longer than the LONGEST straight way in its group. Shorter than that is no gain: no net of
    the group can be, so the pair would be drawn out to it again"""
    mm = [max(m, longest) for m in _mm_of(result, own)]
    vias = sum(v.net_id in own for v in result.get('new_vias') or ())
    return sum(mm) + vias * config.via_cost * REFERENCE_GRID_STEP + others * (max(mm) - longest)


#: {what a search of the pair on hand was asked: what it gave}, None while no pair is routed (_route_diff_pair_via_sites)
_searched = None


def pair_way_costs(way, own, config, gap):
    """(what the WAY of a pair costs: the mm of its two lines, a mm counting twice where they do not run side by side, its vias as the router prices them,
    and what the nets timed to it are drawn out by; how the two lie beside each other at that GAP (net_queries.diff_pair_coupling))"""
    from diff_pair_custody import COUPLED_GAP_FACTOR
    from net_queries import diff_pair_coupling
    p, n = ([s for s in way.get('new_segments') or () if s.net_id == i] for i in own)
    got = diff_pair_coupling(None, *own, gap_max=COUPLED_GAP_FACTOR * gap, p_tracks=p, n_tracks=n, obstruction=False)
    apart = max(0.0, got['uncoupled_mm']) + way.get('left_mm', 0.0)
    return _worth_with_its_group(way, own, *config.timed_pairs.get(own[0], (0, 0.0)), config) + 2 * apart, got


def _route_diff_pair_via_sites(pcb_data: PCBData, diff_pair: DiffPairNet,
                               config: GridRouteConfig,
                               obstacles: GridObstacleMap,
                               *args, **kwargs) -> Optional[dict]:
    """`_route_diff_pair_keepouts`, a via site at a time.

    A route whose P/N transition via lands inside foreign copper's clearance
    is rejected with the centreline cells that put it there
    (``via_site_cells``, #2077). Those cells are forbidden to vias in
    ``obstacles`` and the pair is routed again, up to `_VIA_SITE_ROUNDS`
    times -- a failed via site, as the router treats one it sees -- and the
    cells are released when the pair is done. A route with no such via is
    never re-routed.

    The pair's searches on the map as it stands are kept, each is made once
    (`_searched`): the polarity ladder asks for the same centreline under each
    of its ways to resolve it.
    """
    global _searched
    outer, _searched = _searched, {} if _searched is None else _searched
    blocked = []
    spent = 0
    try:
        for _round in range(_VIA_SITE_ROUNDS + 1):
            result = _route_diff_pair_keepouts(pcb_data, diff_pair, config, obstacles,
                                               *args, **kwargs)
            cells = result.pop('via_site_cells', None) if isinstance(result, dict) else None
            if isinstance(result, dict):
                spent += result.get('iterations', 0) or 0
                result['iterations'] = spent
            if not cells or _round == _VIA_SITE_ROUNDS:
                return result
            have = set(blocked)
            new = [c for c in cells if c not in have]
            if not new:
                return result
            print(f"  Re-routing the pair with {len(new)} via site(s) forbidden "
                  f"(issue #2077)")
            obstacles.add_blocked_vias_batch(np.array(new, dtype=np.int32))
            blocked.extend(new)
            _searched.clear()
        return result
    finally:
        if blocked:
            obstacles.remove_blocked_vias_batch(np.array(blocked, dtype=np.int32))
            _searched.clear()
        _searched = outer


def _between_own_pads(pcb_data, diff_pair, config):
    """(N, 3) cells (x, y, layer index) of the straight lines from each pad of the pair to its partner's nearest one, where the
    two tracks do not fit between them. Both sides of such pads are open to the pair, and from one side to the other a
    search led it through between them, one track over the other's pad, round in a loop and in from the far side: the pair
    was thrown away for that short."""
    both = [[p for p in pcb_data.pads_by_net.get(n, []) if any(l.endswith('.Cu') for l in p.layers)]
            for n in (diff_pair.p_net_id, diff_pair.n_net_id)]
    lines, out = {}, []
    for its, mates in (both, both[::-1]):
        for p in its if mates else ():
            q = min(mates, key=lambda m: math.dist((p.global_x, p.global_y), (m.global_x, m.global_y)))
            lines[frozenset((id(p), id(q)))] = p, q
    for p, q in lines.values():
        mm = math.dist((p.global_x, p.global_y), (q.global_x, q.global_y))
        ux, uy = ((q.global_x - p.global_x) / mm, (q.global_y - p.global_y) / mm) if mm > 1e-6 else (0.0, 0.0)
        room = mm - sum(_rect_ray_exit(m.size_x / 2, m.size_y / 2, ux, uy) for m in (p, q)) if mm > 1e-6 else math.inf
        cells = segment_blocked_cells_array(p.global_x, p.global_y, q.global_x, q.global_y, 0.75 * config.grid_step, config.grid_step)
        out += [np.column_stack([cells, np.full(len(cells), k)]) for k, l in enumerate(config.layers)
                if all(l in m.layers or '*.Cu' in m.layers or (m.drill or 0) > 0 for m in (p, q))
                and room < 2 * config.get_track_width(l) + config.pair_gap(l) + 2 * config.pair_clearance(p.net_id, q.net_id, l)]
    return np.vstack(out).astype(np.int32) if out else None


def _route_diff_pair_keepouts(pcb_data: PCBData, diff_pair: DiffPairNet,
                              config: GridRouteConfig,
                              obstacles: GridObstacleMap,
                              *args, **kwargs) -> Optional[dict]:
    """`_route_diff_pair_bound`, the room between the pair's own two pads closed for the duration (`_between_own_pads`)"""
    closed = _between_own_pads(pcb_data, diff_pair, config)
    if closed is None:
        return _route_diff_pair_bound(pcb_data, diff_pair, config, obstacles, *args, **kwargs)
    obstacles.add_blocked_cells_batch(closed)
    try:
        return _route_diff_pair_bound(pcb_data, diff_pair, config, obstacles, *args, **kwargs)
    finally:
        obstacles.remove_blocked_cells_batch(closed)


def _route_diff_pair_bound(pcb_data: PCBData, diff_pair: DiffPairNet,
                           config: GridRouteConfig,
                           obstacles: GridObstacleMap,
                           *args, **kwargs) -> Optional[dict]:
    """One route of the pair (`_route_diff_pair_with_obstacles_impl`).

    Net-filtered keep-outs binding EITHER member are stamped for the
    duration of the route (the pair is laid as one centreline, so a region
    forbidden to one member is forbidden to the pair) and removed afterwards
    -- into the pair map at the centreline geometry (centerline_config), and
    into `base_obstacles`, the map the terminal connectors are checked
    against (_try_route_direction), at the plain one: a connector is one
    member's track."""
    from net_keepouts import stamp as _nk_stamp, centerline_config, config_for_nets, may_bind
    if not may_bind(pcb_data, config):
        return _route_diff_pair_with_obstacles_impl(pcb_data, diff_pair, config, obstacles,
                                                    *args, **kwargs)
    pair = (diff_pair.p_net_id, diff_pair.n_net_id)
    base = args[0] if args else kwargs.get('base_obstacles')
    with _nk_stamp(obstacles, pcb_data, pair, centerline_config(config)), \
            _nk_stamp(None if base is obstacles else base, pcb_data, pair, config):
        # #1527: a track ban binding either member forbids its layers to the pair
        return _route_diff_pair_with_obstacles_impl(
            pcb_data, diff_pair, config_for_nets(pcb_data, pair, config), obstacles,
            *args, **kwargs)


def _route_diff_pair_with_obstacles_impl(pcb_data: PCBData, diff_pair: DiffPairNet,
                                    config: GridRouteConfig,
                                    obstacles: GridObstacleMap,
                                    base_obstacles: GridObstacleMap = None,
                                    unrouted_stubs: List[Tuple[float, float]] = None,
                                    flip_source: bool = False,
                                    flip_target: bool = False,
                                    endpoints: Optional[Tuple] = None,
                                    forced_source_dir: Optional[Tuple[float, float]] = None,
                                    forced_target_dir: Optional[Tuple[float, float]] = None,
                                    swap_allowed_ends: Tuple[str, ...] = ('source', 'target'),
                                    force_swap: bool = False,
                                    force_no_swap: bool = False,
                                    force_hand: Optional[int] = None,
                                    look: bool = False,
                                    ) -> Optional[dict]:
    """
    Route a differential pair using centerline + offset approach.

    1. Routes a single centerline path using A* (GridRouter)
    2. Simplifies the path by removing collinear points
    3. Creates P and N paths using perpendicular offsets from centerline

    flip_source/flip_target force the escape direction at one end to the
    opposite side (bare-pad endpoints only) - used to resolve a polarity
    mismatch geometrically when polarity fixing is disabled.

    endpoints: optional (source, target) endpoint tuples (same format as
    get_diff_pair_endpoints returns) to route a specific leg instead of the
    closest P/N endpoint pair - used by multi-point diff pair routing.

    forced_source_dir/forced_target_dir: explicit escape directions for the
    physical source/target end (multi-point chain continuation).

    swap_allowed_ends: physical ends ('source'/'target') where a polarity pad
    swap may be applied. Multi-point legs restrict this to chain-fresh
    terminals - swapping a terminal that already has a routed leg attached
    would break that leg. The swap lands at the ROUTING-target end, so the
    permission is checked against the routing direction. Pass () to forbid
    swaps entirely.

    force_swap: internal - re-route committing to the pad-swap resolution
    (used to generate the swap candidate for length comparison).

    force_hand: internal - lay P on this side (+1 left, -1 right) of the way
    from the source endpoint to the target, whichever way the route is
    searched, and do not read a hand off the ends. The polarity crossover
    routes its spans with it: each span's hand is the crossover's, which
    the end it joins cannot misread (#1055).

    look: internal - only see who stands in the way (LOOK_STEPS).
    """
    p_net_id = diff_pair.p_net_id
    n_net_id = diff_pair.n_net_id

    # Find GND net ID for GND via placement (if enabled). Robust GND-family
    # match ('/GND', 'GNDA', 'DGND', ...) so return vias aren't silently
    # skipped on boards that don't spell the net literally 'GND' (#379). Quiet
    # here: this runs per-pair; batch_route_diff_pairs warns once if unresolved.
    # On a split-ground board, return to THIS pair's own ground domain instead of
    # one board-global net (#489 §5) -- stitching an analog pair's vias to DGND
    # bridges the split while DRC and connectivity both stay green. Identical to
    # the old behaviour on a single-domain board.
    gnd_net_id = None
    if config.gnd_via_enabled:
        gnd_net_id, _ = resolve_return_net_id(pcb_data, p_net_id)

    # Find endpoints (or use explicit leg endpoints for multi-point routing)
    if endpoints is not None:
        sources, targets = [endpoints[0]], [endpoints[1]]
    else:
        sources, targets, error = get_diff_pair_endpoints(pcb_data, p_net_id, n_net_id, config)
        if error:
            print(f"  {error}")
            return None

        if not sources or not targets:
            print(f"  No valid source/target endpoints found")
            return None

    coord = GridCoord(config.grid_step)
    layer_names = config.layers

    # Get P and N source/target coordinates
    original_src = sources[0]
    original_tgt = targets[0]

    # Check proximity zones BEFORE setting endpoint exemptions (which would zero them out)
    p_src_gx, p_src_gy = original_src[0], original_src[1]
    n_src_gx, n_src_gy = original_src[2], original_src[3]
    p_tgt_gx, p_tgt_gy = original_tgt[0], original_tgt[1]
    n_tgt_gx, n_tgt_gy = original_tgt[2], original_tgt[3]
    p_src_prox = obstacles.get_stub_proximity_cost(p_src_gx, p_src_gy)
    n_src_prox = obstacles.get_stub_proximity_cost(n_src_gx, n_src_gy)
    p_tgt_prox = obstacles.get_stub_proximity_cost(p_tgt_gx, p_tgt_gy)
    n_tgt_prox = obstacles.get_stub_proximity_cost(n_tgt_gx, n_tgt_gy)
    src_in_stub = (p_src_prox > 0 or n_src_prox > 0)
    src_in_bga = (obstacles.is_in_bga_proximity(p_src_gx, p_src_gy) or
                  obstacles.is_in_bga_proximity(n_src_gx, n_src_gy))
    tgt_in_stub = (p_tgt_prox > 0 or n_tgt_prox > 0)
    tgt_in_bga = (obstacles.is_in_bga_proximity(p_tgt_gx, p_tgt_gy) or
                  obstacles.is_in_bga_proximity(n_tgt_gx, n_tgt_gy))
    # Diff pairs use 1/10th of the heuristic factor
    prox_h_cost = config.get_proximity_heuristic_for_zones(src_in_stub, src_in_bga, tgt_in_stub, tgt_in_bga) // 10
    if config.verbose:
        zones = []
        if src_in_stub: zones.append("src:stub")
        if src_in_bga: zones.append("src:bga")
        if tgt_in_stub: zones.append("tgt:stub")
        if tgt_in_bga: zones.append("tgt:bga")
        print(f"  proximity_heuristic_cost={prox_h_cost} zones=[{', '.join(zones) if zones else 'none'}] (diff_pair 1/10th)")

    # Set endpoint exempt positions for stub proximity costs
    # This allows routes to reach endpoints without being penalized by nearby stubs
    min_stub_pair_spacing = config.track_width + config.diff_pair_gap + config.clearance
    exempt_radius_grid = coord.to_grid_dist(min_stub_pair_spacing)
    endpoint_positions = [
        coord.to_grid(original_src[5], original_src[6]),  # Source P
        coord.to_grid(original_src[7], original_src[8]),  # Source N
        coord.to_grid(original_tgt[5], original_tgt[6]),  # Target P
        coord.to_grid(original_tgt[7], original_tgt[8]),  # Target N
    ]
    obstacles.set_endpoint_exempt(endpoint_positions, exempt_radius_grid)

    # Calculate spacing from config (track_width + diff_pair_gap is center-to-center)
    spacing_mm = (config.track_width + config.diff_pair_gap) / 2

    # Determine direction order (always deterministic)
    if config.direction_order in ("backwards", "backward"):
        start_backwards = True
    else:  # "forward" or default
        start_backwards = False

    # Set up first and second direction
    if start_backwards:
        first_src, first_tgt, first_label = original_tgt, original_src, "backward"
        second_src, second_tgt, second_label = original_src, original_tgt, "forward"
    else:
        first_src, first_tgt, first_label = original_src, original_tgt, "forward"
        second_src, second_tgt, second_label = original_tgt, original_src, "backward"

    # Quick probe phase: test both directions with limited iterations to detect if stuck
    probe_iterations = config.max_probe_iterations

    # Probe first direction
    # #764: stamped when a terminal's coupled launch fails somewhere a single
    # track could still launch -- "needs a fanout", not "no room".
    _corridor_diag = {}

    route_data, first_probe_iters, first_blocked, first_best_combo = _try_route_direction(
        first_src, first_tgt, pcb_data, config, obstacles, base_obstacles,
        coord, layer_names, spacing_mm, p_net_id, n_net_id,
        max_iterations_override=probe_iterations, neighbor_stubs=unrouted_stubs,
        direction_label=first_label, is_backward=(first_label == "backward"),
        prox_h_cost=prox_h_cost,
        flip_source=flip_source, flip_target=flip_target,
        forced_source_dir=forced_source_dir, forced_target_dir=forced_target_dir,
        corridor_diag=_corridor_diag
    )

    # Check if first probe was blocked (all angles failed)
    if first_best_combo and isinstance(first_best_combo[0], str) and first_best_combo[0] == 'probe_blocked':
        # Map 'first'/'second' to physical 'source'/'target'
        blocked_endpoint = first_best_combo[1]  # 'first' or 'second'
        if first_label == 'backward':
            # backward: first=target, second=source
            physical_endpoint = 'target' if blocked_endpoint == 'first' else 'source'
        else:
            # forward: first=source, second=target
            physical_endpoint = 'source' if blocked_endpoint == 'first' else 'target'
        print(f"  Probe {first_label} blocked at {physical_endpoint} after {first_probe_iters} iterations")
        return {
            'probe_blocked': True,
            'blocked_at': physical_endpoint,
            'blocked_cells': first_blocked,
            'iterations': first_probe_iters,
            'direction': first_label,
        }

    if route_data is not None:
        # Found route in probe phase
        first_blocked_cells = []
        first_iterations = first_probe_iters
        second_blocked_cells = []
        second_iterations = 0
        total_iterations = first_probe_iters
        routing_backwards = (first_label == "backward")
    else:
        # Probe second direction
        route_data, second_probe_iters, second_blocked, second_best_combo = _try_route_direction(
            second_src, second_tgt, pcb_data, config, obstacles, base_obstacles,
            coord, layer_names, spacing_mm, p_net_id, n_net_id,
            max_iterations_override=probe_iterations, neighbor_stubs=unrouted_stubs,
            direction_label=second_label, is_backward=(second_label == "backward"),
            prox_h_cost=prox_h_cost,
            flip_source=flip_source, flip_target=flip_target,
        forced_source_dir=forced_source_dir, forced_target_dir=forced_target_dir,
        corridor_diag=_corridor_diag
        )

        # Check if second probe was blocked (all angles failed)
        if second_best_combo and isinstance(second_best_combo[0], str) and second_best_combo[0] == 'probe_blocked':
            # Map 'first'/'second' to physical 'source'/'target'
            blocked_endpoint = second_best_combo[1]  # 'first' or 'second'
            if second_label == 'backward':
                # backward: first=target, second=source
                physical_endpoint = 'target' if blocked_endpoint == 'first' else 'source'
            else:
                # forward: first=source, second=target
                physical_endpoint = 'source' if blocked_endpoint == 'first' else 'target'
            print(f"  Probe {second_label} blocked at {physical_endpoint} after {second_probe_iters} iterations")
            return {
                'probe_blocked': True,
                'blocked_at': physical_endpoint,
                'blocked_cells': second_blocked,
                'iterations': first_probe_iters + second_probe_iters,
                'direction': second_label,
            }

        if route_data is not None:
            # Found route in second probe
            first_blocked_cells = first_blocked
            first_iterations = first_probe_iters
            second_blocked_cells = []
            second_iterations = second_probe_iters
            total_iterations = first_probe_iters + second_probe_iters
            routing_backwards = (second_label == "backward")
        else:
            # Both probes failed - only try full search if BOTH probes reached max iterations
            first_reached_max = first_probe_iters >= probe_iterations
            second_reached_max = second_probe_iters >= probe_iterations

            if not (first_reached_max and second_reached_max):
                # At least one probe didn't reach max - that direction is stuck, skip full search
                if not first_reached_max and not second_reached_max:
                    print(f"  Both directions stuck ({first_label}={first_probe_iters}, {second_label}={second_probe_iters} < {probe_iterations})")
                elif not first_reached_max:
                    print(f"  {first_label} stuck ({first_probe_iters} < {probe_iterations}), {second_label}={second_probe_iters}")
                else:
                    print(f"  {second_label} stuck ({second_probe_iters} < {probe_iterations}), {first_label}={first_probe_iters}")
                return {
                    'failed': True,
                    # #764: a setback failure exits HERE (0 iterations = stuck), not
                    # via the both-directions-failed return below.
                    'needs_fanout': bool(_corridor_diag.get('needs_fanout')),
                    'fanout_diag': _corridor_diag.get('fanout_diag'),
                    'iterations': first_probe_iters + second_probe_iters,
                    'blocked_cells_forward': first_blocked if first_label == "forward" else second_blocked,
                    'blocked_cells_backward': second_blocked if first_label == "forward" else first_blocked,
                    'iterations_forward': first_probe_iters if first_label == "forward" else second_probe_iters,
                    'iterations_backward': second_probe_iters if first_label == "forward" else first_probe_iters,
                }

            # Both probes reached max: the whole search from either end, with few steps each at first. What shuts a search in at one end is
            # mostly soon passed from the other, and one that finds a way finds it soon: of 370 searches of a board's pairs 15 ran to the end
            # of their steps, three quarters of all steps, where the other end had a way in a few thousand. Where neither finds one, both
            # look who stands in the way.
            # (Each starts at the angle that served its own end best, and ends at the one that served the other's:
            # best_combo is (src_idx, tgt_idx, src_candidate, tgt_candidate))
            print(f"  Probe: {first_label}={first_probe_iters}, {second_label}={second_probe_iters} iters, trying {first_label} with full iterations...")
            combos = [first_best_combo, second_best_combo]
            both = [(first_src, first_tgt, first_label), (second_src, second_tgt, second_label)]
            spent, met = [first_probe_iters, second_probe_iters], [first_blocked, second_blocked]
            seen = set()
            for steps in ((min(FEW_STEPS, config.max_iterations * 8), config.max_iterations * 8) if not look else ()) + (None,):
                for k, (src, tgt, label) in enumerate(both):
                    own, other = combos[k], combos[1 - k]
                    if steps and ('no way' in seen or 'all' in seen and steps > FEW_STEPS):
                        continue            # (what one end cannot come to when it has seen all it can, the other finds in few steps or not at all)
                    route_data, more, cells, _ = _try_route_direction(
                        src, tgt, pcb_data, config, obstacles, base_obstacles,
                        coord, layer_names, spacing_mm, p_net_id, n_net_id,
                        neighbor_stubs=unrouted_stubs,
                        preferred_angles=(own[2], other[2] if other else own[3]) if own else None,
                        direction_label=None, is_backward=(label == "backward"),
                        prox_h_cost=prox_h_cost,
                        flip_source=flip_source, flip_target=flip_target,
                        forced_source_dir=forced_source_dir, forced_target_dir=forced_target_dir,
                        corridor_diag=_corridor_diag, steps=steps)
                    spent[k] += more
                    if route_data is not None:
                        routing_backwards = (label == "backward")
                        break
                    met[k] = cells
                    seen.add(_corridor_diag.pop('seen', None))
                    if k == 0 and steps:
                        print(f"  No route found after {more} iterations ({label}), trying {second_label}...")
                if route_data is not None:
                    break
            (first_iterations, second_iterations), (first_blocked_cells, second_blocked_cells) = spent, met
            total_iterations = sum(spent)

    if route_data is None:
        print(f"  No route found after {total_iterations} iterations (both directions)")
        return {
            'failed': True,
            'needs_fanout': bool(_corridor_diag.get('needs_fanout')),
            'fanout_diag': _corridor_diag.get('fanout_diag'),
            'iterations': total_iterations,
            'blocked_cells_forward': first_blocked_cells if first_label == "forward" else second_blocked_cells,
            'blocked_cells_backward': second_blocked_cells if first_label == "forward" else first_blocked_cells,
            'iterations_forward': first_iterations if first_label == "forward" else second_iterations,
            'iterations_backward': second_iterations if first_label == "forward" else first_iterations,
        }

    # Extract route data
    pose_path = route_data['pose_path']
    p_src_x, p_src_y = route_data['p_src_x'], route_data['p_src_y']
    n_src_x, n_src_y = route_data['n_src_x'], route_data['n_src_y']
    p_tgt_x, p_tgt_y = route_data['p_tgt_x'], route_data['p_tgt_y']
    n_tgt_x, n_tgt_y = route_data['n_tgt_x'], route_data['n_tgt_y']
    src_dir_x, src_dir_y = route_data['src_dir_x'], route_data['src_dir_y']
    tgt_dir_x, tgt_dir_y = route_data['tgt_dir_x'], route_data['tgt_dir_y']
    src_actual_dir_x, src_actual_dir_y = route_data['src_actual_dir_x'], route_data['src_actual_dir_y']
    tgt_actual_dir_x, tgt_actual_dir_y = route_data['tgt_actual_dir_x'], route_data['tgt_actual_dir_y']
    center_src_x, center_src_y = route_data['center_src_x'], route_data['center_src_y']
    center_tgt_x, center_tgt_y = route_data['center_tgt_x'], route_data['center_tgt_y']
    via_spacing = route_data['via_spacing']
    gnd_via_dirs = route_data.get('gnd_via_dirs', [])

    # Convert pose path (gx, gy, theta_idx, layer) to grid path (gx, gy, layer)
    # Filter out in-place turns (same position, different theta)
    path = []
    for i, (gx, gy, theta_idx, layer) in enumerate(pose_path):
        # Skip if same position as previous (in-place turn)
        if path and path[-1][0] == gx and path[-1][1] == gy and path[-1][2] == layer:
            continue
        path.append((gx, gy, layer))

    # Simplify path by removing collinear points
    simplified_path = simplify_path(path)
    print(f"Route found in {total_iterations} iterations, path: {len(pose_path)} poses -> {len(path)} points -> {len(simplified_path)} simplified")

    # Store paths for debug output (converted to float coordinates)
    raw_astar_path = [(coord.to_float(gx, gy)[0], coord.to_float(gx, gy)[1], layer)
                      for gx, gy, layer in path]
    simplified_path_float = [(coord.to_float(gx, gy)[0], coord.to_float(gx, gy)[1], layer)
                             for gx, gy, layer in simplified_path]

    # Detect polarity (which side of centerline P should be on)
    p_sign, polarity_swap_needed, has_layer_change = _detect_polarity(
        simplified_path, coord,
        p_src_x, p_src_y, n_src_x, n_src_y,
        p_tgt_x, p_tgt_y, n_tgt_x, n_tgt_y,
        config
    )
    if force_hand is not None:
        # the detector reads the routing direction; the hand is given along
        # the endpoints' order, which a backward search runs against
        p_sign = -force_hand if routing_backwards else force_hand
        polarity_swap_needed = False
    n_sign = -p_sign

    # Resolve a polarity mismatch. Two mechanisms:
    # - pad swap: swap the P/N pad nets at the routing-target end (only when
    #   polarity fixing is on AND that physical end permits swaps - multi-point
    #   legs forbid swapping terminals that already have a routed leg)
    # - connector flip: take the connectors out the opposite side at ONE end
    #   (bare-pad ends with synthesized directions only; flipping both ends
    #   would reintroduce the mismatch)
    # When both mechanisms are available, route all candidates and keep the
    # shortest - either one can resolve polarity with a needlessly long route
    # (e.g. a flip that wraps all the way around its own terminal).
    polarity_fixed = False
    # force_swap also enters when the detector saw NO mismatch: _detect_polarity
    # is blind to a route's winding, so the crossing guard at the success exit
    # can request an explicit swap for an undetected odd pad permutation.
    # force_no_swap is the inverse: lay the natural (un-swapped) geometry and
    # skip swap resolution, so the caller can compare it against the swap route.
    if (polarity_swap_needed or force_swap) and not force_no_swap:
        swap_end = 'source' if routing_backwards else 'target'
        # Per-pair policy gate (#279: only pairs an endpoint can compensate
        # may swap - set from --polarity-swap-nets) AND per-end integrity gate
        # (multi-point legs forbid swapping terminals that already carry a
        # routed leg).
        swap_allowed = (diff_pair.polarity_swap_allowed
                        and swap_end in swap_allowed_ends)
        # A swap was wanted but the per-pair POLICY forbids it: surface this
        # on whatever result wins so the caller can report it (JSON_SUMMARY
        # polarity_swap_denied_pairs).
        policy_denied = polarity_swap_needed and not diff_pair.polarity_swap_allowed

        if force_swap:
            # This recursion IS the committed swap route.
            print(f"  Polarity swap needed - will swap target pad and stub nets in output")
            polarity_fixed = True
        elif not (flip_source or flip_target):
            # _detect_polarity only SUSPECTS a swap, and it false-positives on
            # routes that turn (it compares P's side at the first vs last
            # centerline segment). So route every legal option to completion and
            # keep the SHORTEST crossing-free one: the no-swap natural geometry,
            # the pad swap, and any opposite-side connector flip. Comparing by
            # length means a genuine mismatch still wins (its swap is shorter),
            # while a false positive keeps the shorter no-swap route (issue #142).
            spent_iterations = total_iterations
            candidates = []
            # (candidate, why it did not make it) for each one that ran or
            # could not, in ladder order: the verdict line below (#1576)
            not_made = []
            # the nets a candidate was refused for coming too near
            refused = set()

            # No-swap candidate: the natural geometry, valid when its P/N
            # (incl. bare-pad target stubs) do not actually cross. It lays
            # the pair as the schematic has it, so the swap policy has
            # nothing to forbid here: a pair whose swap is denied gets it too,
            # or a false-positive verdict sends it single-ended (#1802).
            no_swap = route_diff_pair_with_obstacles(
                pcb_data, diff_pair, config, obstacles, base_obstacles,
                unrouted_stubs, endpoints=endpoints,
                forced_source_dir=forced_source_dir,
                forced_target_dir=forced_target_dir,
                swap_allowed_ends=swap_allowed_ends, force_no_swap=True)
            refused.add((no_swap or {}).get('graze_net_id'))
            if not no_swap or no_swap.get('failed') or no_swap.get('probe_blocked'):
                not_made.append(('no swap', _ladder_failure_text(no_swap, pcb_data)))
            elif _pn_tracks_cross_full(no_swap.get('new_segments', []),
                                       pcb_data, p_net_id, n_net_id):
                not_made.append(('no swap', 'P/N tracks cross'))
            else:
                spent_iterations += no_swap.get('iterations', 0)
                candidates.append(('no swap', no_swap))

            if swap_allowed:
                # Swap candidate: same centerline, completed with the pad swap
                swap_result = route_diff_pair_with_obstacles(
                    pcb_data, diff_pair, config, obstacles, base_obstacles,
                    unrouted_stubs, endpoints=endpoints,
                    forced_source_dir=forced_source_dir,
                    forced_target_dir=forced_target_dir,
                    swap_allowed_ends=swap_allowed_ends, force_swap=True)
                refused.add((swap_result or {}).get('graze_net_id'))
                if swap_result and not swap_result.get('failed') and not swap_result.get('probe_blocked'):
                    spent_iterations += swap_result.get('iterations', 0)
                    candidates.append(('pad swap', swap_result))
                else:
                    not_made.append(('pad swap', _ladder_failure_text(swap_result, pcb_data)))
            elif swap_end in swap_allowed_ends:
                not_made.append(('pad swap', 'not allowed for this pair (--polarity-swap-nets)'))
            else:
                not_made.append(('pad swap', f'not possible at the {swap_end} end '
                                             f'(a routed leg is attached there)'))

            fixed_ends = []
            for flip_kwargs, end_name, synth_key in (
                    ({'flip_source': True}, 'source', 'source_dir_synthesized'),
                    ({'flip_target': True}, 'target', 'target_dir_synthesized')):
                if not route_data.get(synth_key):
                    fixed_ends.append(end_name)
                    continue
                flip_name = f'flipped {end_name}'
                print(f"  Polarity mismatch - trying {end_name} connectors out the opposite side")
                retry = route_diff_pair_with_obstacles(
                    pcb_data, diff_pair, config, obstacles, base_obstacles,
                    unrouted_stubs, endpoints=endpoints,
                    forced_source_dir=forced_source_dir,
                    forced_target_dir=forced_target_dir,
                    swap_allowed_ends=(), **flip_kwargs)
                refused.add((retry or {}).get('graze_net_id'))
                if not retry:
                    not_made.append((flip_name, _ladder_failure_text(retry, pcb_data)))
                    continue
                spent_iterations += retry.get('iterations', 0)
                if retry.get('failed') or retry.get('probe_blocked'):
                    not_made.append((flip_name, _ladder_failure_text(retry, pcb_data)))
                    continue
                if retry.get('polarity_swap_needed') and not retry.get('polarity_fixed'):
                    print(f"  Flipped {end_name} route still has mismatched polarity - rejecting")
                    not_made.append((flip_name, 'polarity still mismatched'))
                    continue
                # The flipped route can wrap around to reach the far side; verify
                # the offset P/N tracks did not end up crossing anywhere
                if _pn_tracks_cross(retry.get('new_segments', []), p_net_id, n_net_id):
                    print(f"  Flipped {end_name} route crosses itself - rejecting")
                    not_made.append((flip_name, 'P/N tracks cross'))
                    continue
                candidates.append((flip_name, retry))
            # Only a bare-pad end, whose escape direction was synthesized, can
            # flip; a stub end or a chain's forced direction is fixed.
            if len(fixed_ends) == 2:
                not_made.append(('no opposite-side option',
                                 'neither end can flip (only a bare-pad end can)'))
            else:
                not_made.extend((f'flipped {e}', 'not possible (only a bare-pad end can flip)')
                                for e in fixed_ends)

            # The last rung: cross the legs at a layer change, the way a
            # designer does (#1055), on a site along the centreline the
            # rejected no-swap route found. Where a rung above has a way it is
            # asked only if that one costs more than the no-swap route would
            # with a layer there and back to cross at (2 of 127 pairs: one was
            # led 270 mm round for 22).
            own = p_net_id, n_net_id
            xo_nat = no_swap.get('xo_natural') if isinstance(no_swap, dict) else None
            line = (xo_nat or {}).get('centerline') or ()
            cross = None
            if xo_nat and (not candidates or min(pair_way_costs(c[1], own, config, config.diff_pair_gap)[0] for c in candidates) > 2 * (
                    sum(math.dist(a[:2], b[:2]) for a, b in zip(line, line[1:]))
                    + config.via_cost * REFERENCE_GRID_STEP * (2 + sum(a[2] != b[2] for a, b in zip(line, line[1:]))))):
                from diff_pair_crossover import try_crossover
                cross = try_crossover(pcb_data, diff_pair, config, obstacles, base_obstacles,
                                      unrouted_stubs, xo_nat, route_diff_pair_with_obstacles)
                if cross is not None and candidates and pair_way_costs(cross, own, config, config.diff_pair_gap)[0] < min(
                        pair_way_costs(c[1], own, config, config.diff_pair_gap)[0] for c in candidates):
                    candidates = []
            if candidates:
                best_name, best = min(candidates, key=lambda c: _routed_length(c[1]))
                if len(candidates) > 1:
                    lengths = ", ".join(f"{name}={_routed_length(r):.2f}mm"
                                        for name, r in candidates)
                    print(f"  Using {best_name} route ({lengths})")
                best['iterations'] = spent_iterations
                # The no-swap route winning shows the detector's verdict was
                # a false positive: no swap was wanted, so none was denied.
                if policy_denied and best_name != 'no swap':
                    best['polarity_swap_denied'] = True
                best['refused_at'] = sorted(refused - {None})
                return best

            if cross is not None:
                cross['iterations'] = spent_iterations + cross.get('iterations', 0)
                cross['refused_at'] = sorted(refused - {None})
                return cross
            not_made.append(('crossover', 'no site along the path routed' if xo_nat else 'no centreline to place one on'))

            if policy_denied and swap_end in swap_allowed_ends:
                # Every candidate the policy allows failed. Whether the
                # denied swap is what is missing is a question of geometry,
                # so route it as a probe, never shipped: the pair is reported
                # polarity-swap-denied only when the swap would have coupled
                # it, and a polarity mismatch when it fails like the rest
                # (#1802).
                probe = route_diff_pair_with_obstacles(
                    pcb_data, diff_pair, config, obstacles, base_obstacles,
                    unrouted_stubs, endpoints=endpoints,
                    forced_source_dir=forced_source_dir,
                    forced_target_dir=forced_target_dir,
                    swap_allowed_ends=swap_allowed_ends, force_swap=True)
                spent_iterations += (probe or {}).get('iterations', 0)
                probe_ok = bool(probe and not probe.get('failed')
                                and not probe.get('probe_blocked'))
                not_made = [
                    (name, (why + ('; probed, the swap would route' if probe_ok else
                                   '; probed, the swap fails too: '
                                   + _ladder_failure_text(probe, pcb_data)))
                     if name == 'pad swap' else why)
                    for name, why in not_made]
                policy_denied = probe_ok
            else:
                # No swap is possible at that end whatever the policy says.
                policy_denied = False

            # Every candidate failed: say which ran and why each did not make
            # it, rather than a cause the lines above contradict (#1576). The
            # caller words what happens next (the hybrid escape).
            print("  WARNING: Polarity mismatch not resolved by any coupled candidate:")
            for name, why in not_made:
                print(f"    {name}: {why}")
            return {
                'refused_at': sorted(refused - {None}),
                'failed': True,
                'polarity_skip': True,
                'polarity_swap_denied': policy_denied,
                'iterations': spent_iterations,
                'blocked_cells_forward': [],
                'blocked_cells_backward': [],
            }

    # Create P and N paths using perpendicular offsets from centerline
    # Use actual setback directions at endpoints so perpendicular offsets maintain
    # proper spacing along the connector segments (especially when setback angle is used)
    start_stub_dir = (src_actual_dir_x, src_actual_dir_y)
    end_stub_dir = (-tgt_actual_dir_x, -tgt_actual_dir_y)  # Negate because we arrive at target stubs

    # (the ends stay on the grid, so that every edge runs at a multiple of 45
    # degrees; what the pads' middle stands off it the terminal ways take up)
    centerline_float = [(coord.to_float(gx, gy)[0], coord.to_float(gx, gy)[1], layer)
                        for gx, gy, layer in simplified_path]

    p_float_path = create_parallel_path_from_float(centerline_float, sign=p_sign,
                                                   spacing_mm=layer_pair_spacing(config),
                                                   start_dir=start_stub_dir, end_dir=end_stub_dir)
    n_float_path = create_parallel_path_from_float(centerline_float, sign=n_sign,
                                                   spacing_mm=layer_pair_spacing(config),
                                                   start_dir=start_stub_dir, end_dir=end_stub_dir)

    # Process via positions
    p_float_path, n_float_path = _process_via_positions(
        simplified_path, p_float_path, n_float_path, coord, config,
        p_sign, n_sign, spacing_mm, p_net_id, n_net_id, alike=_PAIR_WIDEN.get() is not None
    )

    # A pad-swap route: the pads to swap are at the ROUTING target end (the
    # original target routing forward, the original source routing backward).
    # Its copper is judged against foreign copper -- the terminal neck, the
    # widening and the #165 graze check -- on the board as the swap will
    # leave it (#1830): judged on the board as it stands, P landing on the pad
    # the swap gives it read as grazing the partner's pad.
    swap_target_pads = None
    if polarity_fixed:
        routing_tgt_end = sources[0] if routing_backwards else targets[0]
        swap_target_pads = {
            'p_pos': (routing_tgt_end[5], routing_tgt_end[6]),  # P target stub position
            'n_pos': (routing_tgt_end[7], routing_tgt_end[8]),  # N target stub position
            'p_net_id': p_net_id,  # P net ID to find target pad
            'n_net_id': n_net_id,  # N net ID to find target pad
        }
    pending_swap = _pending_swap(pcb_data, swap_target_pads)
    swap_view = pending_swap[2] if pending_swap else pcb_data

    # #1742: a pair narrowed to fit goes back to full width wherever it fits
    p_edge_w = n_edge_w = None
    _widen = _PAIR_WIDEN.get()
    p_edge_segs = n_edge_segs = None
    if _widen is not None:
        p_edge_segs, n_edge_segs = {}, {}
    if _widen is not None:
        _wd = _widen_where_full_fits(
            _widen, centerline_float, simplified_path, coord, config, p_sign, n_sign,
            start_stub_dir, end_stub_dir, p_float_path, n_float_path,
            p_net_id, n_net_id, swap_view)
        if _wd is not None:
            p_float_path, n_float_path, p_edge_w, n_edge_w = _wd

    # Convert floating-point paths to segments and vias
    new_segments = []
    new_vias = []
    debug_connector_lines = []  # For User.3 layer (connectors)

    # Get original coordinates for P and N nets
    p_start = (p_src_x, p_src_y)
    n_start = (n_src_x, n_src_y)
    # Swap target coordinates if polarity was fixed - routes go to opposite stub positions
    # After output file swap, the stub at n_tgt will have P net, stub at p_tgt will have N net
    if polarity_fixed:
        p_end = (n_tgt_x, n_tgt_y)  # P route goes to original N position (will be P after swap)
        n_end = (p_tgt_x, p_tgt_y)  # N route goes to original P position (will be N after swap)
    else:
        p_end = (p_tgt_x, p_tgt_y)
        n_end = (n_tgt_x, n_tgt_y)

    # Prepare stub direction tuples for extension calculation
    src_stub_dir_tuple = (src_dir_x, src_dir_y)
    tgt_stub_dir_tuple = (tgt_dir_x, tgt_dir_y)

    # The ways from the terminals to the route's first/last points, the setback
    # positions, for both legs together.
    # The terminal launch points (p_src_x/p_tgt_x etc.) are already shifted to the
    # pad EDGE facing the route by _try_route_direction (issue #165), so the
    # ways leave the pad toward the route - nothing to re-shift here.
    ways = _pair_ends(p_start, n_start, p_end, n_end, p_float_path, n_float_path, layer_names, config, swap_view, p_net_id, n_net_id)

    # Convert P path
    p_segs, p_vias, p_conn_lines = _float_path_to_geometry(
        p_float_path, p_net_id, ways[0][0], ways[1][0],
        config, layer_names, pcb_data=swap_view, edge_widths=p_edge_w,
        edge_segs=p_edge_segs
    )
    new_segments.extend(p_segs)
    new_vias.extend(p_vias)
    debug_connector_lines.extend(p_conn_lines)

    # Convert N path
    n_segs, n_vias, n_conn_lines = _float_path_to_geometry(
        n_float_path, n_net_id, ways[0][1], ways[1][1],
        config, layer_names, pcb_data=swap_view, edge_widths=n_edge_w,
        edge_segs=n_edge_segs
    )
    new_segments.extend(n_segs)
    new_vias.extend(n_vias)
    debug_connector_lines.extend(n_conn_lines)

    # #318: pairwise partner neck -- emission-time necking cannot see the
    # partner's copper (assembled in the same commit), see helper docstring.
    _necked318, _hard318 = _neck_pair_partner_grazes(p_segs, n_segs, config, pcb_data,
                                                     p_vias=p_vias, n_vias=n_vias)
    if _hard318:
        # An intra-pair short is not a pair. Necking has already tried and the
        # gap is still inside clearance, so writing this would ship P and N
        # touching -- refuse and let the ladder pick another route, the way the
        # single-ended terminal SHORT gate does (#157).
        _s, _o, _gap = min(_hard318, key=lambda t: t[2])
        _need = config.pair_clearance(p_net_id, n_net_id, _s.layer)
        print(f"  WARNING: intra-pair clearance: P and N would sit "
              f"{_gap:.4f}mm apart on {_s.layer} (need {_need:.4f}mm) "
              f"at ({_s.start_x:.3f},{_s.start_y:.3f}) -- rejecting the pair "
              f"rather than shipping a short")
        # where the legs cross -- each other, or the pair's copper already on
        # the board -- if they do: the end that needs the other hand
        _x318 = ([] if swap_target_pads else
                 _pn_crossing_points(p_segs + n_segs, pcb_data, p_net_id, n_net_id))
        refused = {
            'failed': True,
            'intra_pair_short': True,
            'intra_pair_gap': round(_gap, 5),
            'xo_natural': _xo_natural(simplified_path_float, p_sign, original_src, original_tgt,
                                      forced_source_dir, forced_target_dir, crossings=_x318),
            'iterations': 0,
            'blocked_cells_forward': [],
            'blocked_cells_backward': [],
        }
        if (_x318 and not force_swap and not force_no_swap and force_hand is None
                and not (flip_source or flip_target)):
            xo = _crossover_for_crossing_lay(pcb_data, diff_pair, config, obstacles, base_obstacles,
                                             unrouted_stubs, refused['xo_natural'], total_iterations)
            if xo is not None:
                return xo
        return refused
    if _widen is not None:
        _match_member_necks(p_segs, n_segs, p_edge_segs, n_edge_segs, config)

    # Create GND vias at layer changes if enabled
    gnd_not_placed = []
    gnd_vias = _create_gnd_vias(
        simplified_path, coord, config, layer_names, spacing_mm, gnd_net_id, gnd_via_dirs,
        pair_net_ids=(p_net_id, n_net_id), pair_segs=p_segs + n_segs,
        pcb_data=pcb_data, pair_vias=p_vias + n_vias, not_placed=gnd_not_placed
    )
    new_vias.extend(gnd_vias)

    # Convert float paths back to grid format for return value
    p_path = [(coord.to_grid(x, y)[0], coord.to_grid(x, y)[1], layer)
              for x, y, layer in p_float_path]
    n_path = [(coord.to_grid(x, y)[0], coord.to_grid(x, y)[1], layer)
              for x, y, layer in n_float_path]

    # Build stub direction arrows for debug visualization (User.4)
    debug_stub_arrows = []
    if config.debug_lines:
        debug_stub_arrows = _generate_debug_arrows(
            center_src_x, center_src_y, src_dir_x, src_dir_y,
            center_tgt_x, center_tgt_y, tgt_dir_x, tgt_dir_y
        )

    # Calculate source and target stub lengths for each net
    # These are based on ORIGINAL positions (before polarity swap affects route targets)
    src_layer_name = layer_names[original_src[4]]
    tgt_layer_name = layer_names[original_tgt[4]]

    p_src_stub_segs = get_stub_segments(pcb_data, p_net_id, p_src_x, p_src_y, src_layer_name)
    p_tgt_stub_segs = get_stub_segments(pcb_data, p_net_id, p_tgt_x, p_tgt_y, tgt_layer_name)
    n_src_stub_segs = get_stub_segments(pcb_data, n_net_id, n_src_x, n_src_y, src_layer_name)
    n_tgt_stub_segs = get_stub_segments(pcb_data, n_net_id, n_tgt_x, n_tgt_y, tgt_layer_name)

    # Get stub vias (e.g., pad vias from layer switching) and include their barrel length
    p_src_stub_vias = get_stub_vias(pcb_data, p_net_id, p_src_stub_segs)
    p_tgt_stub_vias = get_stub_vias(pcb_data, p_net_id, p_tgt_stub_segs)
    n_src_stub_vias = get_stub_vias(pcb_data, n_net_id, n_src_stub_segs)
    n_tgt_stub_vias = get_stub_vias(pcb_data, n_net_id, n_tgt_stub_segs)

    p_src_via_len = calculate_stub_via_barrel_length(p_src_stub_vias, src_layer_name, pcb_data)
    p_tgt_via_len = calculate_stub_via_barrel_length(p_tgt_stub_vias, tgt_layer_name, pcb_data)
    n_src_via_len = calculate_stub_via_barrel_length(n_src_stub_vias, src_layer_name, pcb_data)
    n_tgt_via_len = calculate_stub_via_barrel_length(n_tgt_stub_vias, tgt_layer_name, pcb_data)

    p_src_stub_length = sum(segment_length(s) for s in p_src_stub_segs) + p_src_via_len
    p_tgt_stub_length = sum(segment_length(s) for s in p_tgt_stub_segs) + p_tgt_via_len
    n_src_stub_length = sum(segment_length(s) for s in n_src_stub_segs) + n_src_via_len
    n_tgt_stub_length = sum(segment_length(s) for s in n_tgt_stub_segs) + n_tgt_via_len

    if config.verbose:
        print(f"  Stub via barrel lengths (stub_layer->pad):")
        print(f"    P_src ({src_layer_name}): {len(p_src_stub_vias)} vias = {p_src_via_len:.3f}mm")
        print(f"    P_tgt ({tgt_layer_name}): {len(p_tgt_stub_vias)} vias = {p_tgt_via_len:.3f}mm")
        print(f"    N_src ({src_layer_name}): {len(n_src_stub_vias)} vias = {n_src_via_len:.3f}mm")
        print(f"    N_tgt ({tgt_layer_name}): {len(n_tgt_stub_vias)} vias = {n_tgt_via_len:.3f}mm")

    # Build result with polarity fix info
    result = {
        'new_segments': new_segments,
        'new_vias': new_vias,
        'iterations': total_iterations,
        'path_length': len(simplified_path),
        'p_path': p_path,
        'n_path': n_path,
        'raw_astar_path': raw_astar_path,
        'simplified_path': simplified_path_float,
        'debug_connector_lines': debug_connector_lines,  # For User.3 layer
        'debug_stub_arrows': debug_stub_arrows,  # For User.4 layer
        # Additional data for length matching meander regeneration
        'is_diff_pair': True,
        'centerline_path_grid': simplified_path,  # Grid coords for meander insertion
        'p_sign': p_sign,
        'n_sign': n_sign,
        'spacing_mm': spacing_mm,
        'start_stub_dir': start_stub_dir,
        'end_stub_dir': end_stub_dir,
        'p_net_id': p_net_id,
        'n_net_id': n_net_id,
        # Connector segment data for regeneration
        'p_start': p_start,
        'n_start': n_start,
        'p_end': p_end,
        'n_end': n_end,
        'src_stub_dir': src_stub_dir_tuple,
        'tgt_stub_dir': tgt_stub_dir_tuple,
        'layer_names': layer_names,
        # Stub layer names for length matching (original source/target, not affected by routing direction)
        'src_layer_name': layer_names[original_src[4]],
        'tgt_layer_name': layer_names[original_tgt[4]],
        # Pre-calculated stub lengths for intra-pair matching (based on original positions, not affected by polarity swap)
        'p_src_stub_length': p_src_stub_length,
        'p_tgt_stub_length': p_tgt_stub_length,
        'n_src_stub_length': n_src_stub_length,
        'n_tgt_stub_length': n_tgt_stub_length,
        # GND via data for regeneration after length matching
        'gnd_net_id': gnd_net_id,
        'gnd_via_dirs': gnd_via_dirs,
        # Companion GND vias this route could not place, one record each
        # (_create_gnd_vias); the run's summary totals the shipped routes'.
        'gnd_vias_not_placed': gnd_not_placed,
        # True when source/target polarities differ (used by the flip retry to
        # verify a flipped route actually resolved the mismatch)
        'polarity_swap_needed': polarity_swap_needed,
        # Physical escape directions used at each end (after any flips), for
        # multi-point chain side tracking
        'source_base_dir': route_data.get('source_base_dir'),
        'target_base_dir': route_data.get('target_base_dir'),
    }

    # If polarity was fixed, include info about which target pads need net swaps
    if polarity_fixed:
        result['polarity_fixed'] = True
        result['swap_target_pads'] = swap_target_pads

    def _swap_positions(swap_info):
        """Positions a pending polarity swap (apply_polarity_swap) will relabel,
        so the crossing check can evaluate the FINAL (post-swap) net assignment."""
        if not swap_info:
            return None, None
        from polarity_swap import pending_swap_targets
        pp, nn, _pad_p, _pad_n = pending_swap_targets(pcb_data, swap_info)
        return pp, nn

    # Issue #102 / #142: never report a pair routed whose P and N copper crosses.
    # Check the FULL geometry (route + source/bare-pad stubs) with the pending
    # polarity swap applied VIRTUALLY, so a swap route's post-relabel self-crossing
    # is caught here, before apply_polarity_swap touches the segments. Without the
    # bare-pad stubs + virtual swap, such pairs shipped as claimed-good output with
    # genuine P-to-N shorts (neo6502 /D_P //D_N; eis /DDMI_CK #142).
    res_pp, res_nn = (pending_swap[0], pending_swap[1]) if pending_swap else (None, None)
    if _pn_tracks_cross_full(result.get('new_segments', []), pcb_data, p_net_id, n_net_id,
                             p_swap_positions=res_pp, n_swap_positions=res_nn):
        print("  P/N tracks cross in final geometry - rejecting pair route")
        # _detect_polarity is path-local and blind to a route's net winding,
        # so an undetected odd pad permutation can land here. Before failing,
        # try the polarity pad swap explicitly - it untangles interleaved
        # terminals (e.g. USB-C rows) that the detector missed. (Skip for the
        # no-swap probe: its caller checks the crossing and falls back to a swap.)
        swap_end = 'source' if routing_backwards else 'target'
        swap_result = None
        if (not force_swap and not force_no_swap
                and diff_pair.polarity_swap_allowed
                and swap_end in swap_allowed_ends):
            print("  Retrying with a polarity pad swap to untangle the crossing...")
            swap_result = route_diff_pair_with_obstacles(
                pcb_data, diff_pair, config, obstacles, base_obstacles,
                unrouted_stubs, endpoints=endpoints,
                forced_source_dir=forced_source_dir,
                forced_target_dir=forced_target_dir,
                swap_allowed_ends=swap_allowed_ends, force_swap=True)
            # Re-verify: the swap retry must not cross either (with ITS pending
            # swap applied virtually) - else we'd just ship the same short relabeled.
            sw_pp, sw_nn = _swap_positions(swap_result.get('swap_target_pads')) if swap_result else (None, None)
            if (swap_result and not swap_result.get('failed')
                    and not swap_result.get('probe_blocked')
                    and not _pn_tracks_cross_full(swap_result.get('new_segments', []),
                                                  pcb_data, p_net_id, n_net_id,
                                                  p_swap_positions=sw_pp, n_swap_positions=sw_nn)):
                swap_result['iterations'] = (swap_result.get('iterations', 0)
                                             + result.get('iterations', 0))
                return swap_result
            print("  Pad-swap retry did not produce a clean route either")
        x_nat = _xo_natural(simplified_path_float, p_sign, original_src, original_tgt,
                            forced_source_dir, forced_target_dir,
                            crossings=([] if pending_swap else _pn_crossing_points(
                                result.get('new_segments', []), pcb_data, p_net_id, n_net_id)))
        if (not force_swap and not force_no_swap and force_hand is None
                and not (flip_source or flip_target)):
            xo = _crossover_for_crossing_lay(
                pcb_data, diff_pair, config, obstacles, base_obstacles, unrouted_stubs, x_nat,
                result.get('iterations', 0) + ((swap_result or {}).get('iterations', 0) or 0))
            if xo is not None:
                return xo
        print("  (terminals likely have opposite P/N pad order; needs a polarity "
              "swap, a layer change, or opposite-side joins)")
        out = {
            'failed': True,
            'iterations': result.get('iterations', 0),
            'pn_crossing': True,
            'xo_natural': x_nat,
            # The untangling swap retry never ran because the per-pair policy
            # forbids swaps for this pair (#279) - report it as wanted-but-denied.
            'polarity_swap_denied': (not force_swap and not force_no_swap
                                     and not diff_pair.polarity_swap_allowed),
        }
        # If the swap retry was itself rejected for grazing a committed foreign net,
        # propagate that so the caller can rip the grazed net and route this pair
        # first, then re-route the ripped net later (#246) -- the crossing is only
        # resolvable once the neighbour is out of the way.
        if (swap_result and swap_result.get('connector_graze')
                and swap_result.get('graze_net_id') is not None):
            out['connector_graze'] = True
            out['graze_net_id'] = swap_result['graze_net_id']
        return out

    # Issue #165: the connector/setback segments are clearance-checked during
    # routing against an obstacle map that excludes BOTH halves of the pair, so a
    # connector can graze the PARTNER net's pad (or other foreign copper) unseen.
    # Validate the final geometry against foreign pads with the SAME geometry and
    # tolerance as check_drc, so a reject here is a graze check_drc would also flag
    # (not tight-but-legal packing). Honest minimum: don't emit a known short.
    graze = _connector_grazes_foreign_copper(result.get('new_segments', []),
                                             swap_view, p_net_id, n_net_id, config)
    if graze and graze[0] == 'area':
        # no net stands in the way, so there is none to take out: the pair tries its other ways and orders
        print(f"  {graze[1].why} - rejecting pair route")
        return {'failed': True, 'iterations': result.get('iterations', 0), 'connector_graze': True,
                'graze_net_id': None, 'graze_area': graze[1].why}
    if graze:
        kind, obj, seg, overlap = graze
        if kind == 'pad':
            what = f"pad {obj.component_ref}.{obj.pad_number} (net {obj.net_name})"
        elif kind == 'track':
            net = pcb_data.nets.get(obj.net_id)
            what = (f"track ({obj.start_x:.2f},{obj.start_y:.2f})-({obj.end_x:.2f},"
                    f"{obj.end_y:.2f}) (net {net.name if net else obj.net_id})")
        else:
            net = pcb_data.nets.get(obj.net_id)
            what = f"via at ({obj.x:.2f},{obj.y:.2f}) (net {net.name if net else obj.net_id})"
        print(f"  Connector grazes foreign {what} by {overlap:.3f}mm on {seg.layer} - "
              f"rejecting pair route (issue #165)")
        print("  (a connector/setback segment violates clearance to the partner or "
              "foreign copper; needs a cleaner connector route or a different "
              "terminal join)")
        return {
            'failed': True,
            'iterations': result.get('iterations', 0),
            'connector_graze': True,
            # The foreign net this route would graze/cross. The caller can rip it as
            # a blocker and re-route this pair clean, then re-route the ripped net
            # later (#246): there are no blocked cells to analyse here -- the route
            # SUCCEEDED but was rejected post-hoc -- so name the blocker explicitly.
            'graze_net_id': getattr(obj, 'net_id', None),
        }

    # #2077: the P/N transition vias, where they land. The router cleared each
    # via site on the grid, but the vias sit at the exact _pair_via_offset off
    # the centreline, which is not where it looked. A via that lands inside a
    # foreign item's clearance fails its site: the caller re-routes with that
    # site (and its neighbours that would land on the same item) forbidden
    # (`route_diff_pair_with_obstacles`).
    via_hits = _pair_via_landing_conflicts(result.get('new_vias', []), swap_view,
                                           p_net_id, n_net_id, config)
    if via_hits:
        via, kind, obj, short = via_hits[0]
        if kind == 'pad':
            what = f"pad {obj.component_ref}.{obj.pad_number} (net {obj.net_name})"
        else:
            net = pcb_data.nets.get(obj.net_id)
            what = (f"{kind} (net {net.name if net else obj.net_id}) at "
                    f"({getattr(obj, 'x', getattr(obj, 'start_x', 0.0)):.3f},"
                    f"{getattr(obj, 'y', getattr(obj, 'start_y', 0.0)):.3f})")
        print(f"  Layer-change via at ({via.x:.3f},{via.y:.3f}) lands {short:.3f}mm "
              f"inside the clearance of {what}"
              + (f" (+{len(via_hits) - 1} more)" if len(via_hits) > 1 else "")
              + " - rejecting the via site (issue #2077)")
        return {
            'failed': True,
            'iterations': result.get('iterations', 0),
            'connector_graze': True,
            'graze_net_id': getattr(obj, 'net_id', None),
            'via_site_cells': _via_site_block_cells(
                via_hits, simplified_path, coord, config, (p_net_id, n_net_id),
                _routing_copper_layers(swap_view, config),
                _via_probe_cells(via_spacing, config)),
        }

    return result


#: The points a leg has on either side of a via with ALIKE: the two corners of
#: its jog, the one beside the vias, the corner on the way to its own via.
_VIA_SIDE = 4


def _process_via_positions(simplified_path, p_float_path, n_float_path, coord, config,
                           p_sign, n_sign, spacing_mm, p_net_id=None, n_net_id=None, alike=False):
    """
    Process via positions at layer changes to be perpendicular to centerline direction.

    Adds approach and exit tracks to keep main P/N tracks parallel while routing to vias.
    Handles multiple layer changes by processing in reverse order.

    A leg that has to run a little to the side beside the vias goes over at 45
    degrees just before them (`_jogs`) and keeps to the pair's gap along the
    rest. ALIKE: every leg gets the
    same points at every via, some of them in one place, so that two versions of
    a path can be compared point by point (`_widen_where_full_fits`).
    """
    # #491: the drill rule (hole-to-hole) binds independently of the copper rule.
    min_via_spacing = _min_via_center_distance(config, p_net_id, n_net_id)
    # Use max track width for clearance since via connects layers with potentially different widths
    max_track_width = config.get_max_track_width()
    # P against N, as check_drc grades them (#1218); the run's base without nets
    pn_clr = (_own_via_clearance(config, p_net_id, n_net_id)
              if p_net_id is not None and n_net_id is not None else config.clearance)
    track_via_clearance = (pn_clr + max_track_width / 2 + config.via_size / 2) * config.routing_clearance_margin

    if not p_float_path or not n_float_path or len(simplified_path) < 2:
        return p_float_path, n_float_path

    # With per-layer widths the P/N paths run at each layer's own pitch
    # (layer_pair_spacing), so the approach and exit points must too: at the
    # call's scalar pitch the whole segment into and out of every via tapered
    # back to it, and on a layer wider than the call's track width it closed
    # the P/N gap there. Each side then clears the partner via at its own
    # width; _pair_via_offset spaces the vias so that fits on every layer.
    _layer_sp = layer_pair_spacing(config)
    _layer_names = list(config.layers)

    def _side_geometry(layer):
        """(P/N centre pitch, track-to-partner-via offset) on `layer`."""
        if not callable(_layer_sp):
            return spacing_mm * 2, track_via_clearance
        name = (_layer_names[layer] if isinstance(layer, int)
                and 0 <= layer < len(_layer_names) else layer)
        w = config.get_track_width(name)
        return (_layer_sp(layer) * 2,
                (pn_clr + w / 2 + config.via_size / 2) * config.routing_clearance_margin)

    # Find all layer change indices first
    layer_change_indices = []
    for i in range(len(simplified_path) - 1):
        if simplified_path[i][2] != simplified_path[i + 1][2]:
            layer_change_indices.append(i)

    # Process in reverse order so insertions don't affect earlier indices
    for i in reversed(layer_change_indices):
        gx1, gy1, layer1 = simplified_path[i]
        gx2, gy2, layer2 = simplified_path[i + 1]

        # Layer change detected - calculate centerline position
        cx, cy = coord.to_float(gx1, gy1)

        # Get incoming direction (from previous point to via)
        if i > 0:
            prev_gx, prev_gy, _ = simplified_path[i - 1]
            prev_x, prev_y = coord.to_float(prev_gx, prev_gy)
            in_dir_x, in_dir_y = cx - prev_x, cy - prev_y
            in_len = math.sqrt(in_dir_x**2 + in_dir_y**2)
            if in_len > 0.001:
                in_dir_x, in_dir_y = in_dir_x / in_len, in_dir_y / in_len
            else:
                in_dir_x, in_dir_y = 1.0, 0.0
        else:
            in_dir_x, in_dir_y = 1.0, 0.0

        # Get outgoing direction (from via to next point after layer change)
        if i + 2 < len(simplified_path):
            next_gx, next_gy, _ = simplified_path[i + 2]
            next_x, next_y = coord.to_float(next_gx, next_gy)
            out_dir_x, out_dir_y = next_x - cx, next_y - cy
            out_len = math.sqrt(out_dir_x**2 + out_dir_y**2)
            if out_len > 0.001:
                out_dir_x, out_dir_y = out_dir_x / out_len, out_dir_y / out_len
            else:
                out_dir_x, out_dir_y = in_dir_x, in_dir_y
        else:
            out_dir_x, out_dir_y = in_dir_x, in_dir_y

        # Calculate perpendicular direction for via-via axis (average of in/out perpendiculars)
        perp_x = (-in_dir_y + -out_dir_y) / 2
        perp_y = (in_dir_x + out_dir_x) / 2
        perp_len = math.sqrt(perp_x**2 + perp_y**2)
        if perp_len > 0.001:
            perp_x, perp_y = perp_x / perp_len, perp_y / perp_len
        else:
            perp_x, perp_y = -in_dir_y, in_dir_x

        # Use larger spacing for vias if needed
        via_spacing = _pair_via_offset(config, spacing_mm, p_net_id, n_net_id)

        # Calculate P and N via positions perpendicular to centerline
        p_via_x = cx + perp_x * p_sign * via_spacing
        p_via_y = cy + perp_y * p_sign * via_spacing
        n_via_x = cx + perp_x * n_sign * via_spacing
        n_via_y = cy + perp_y * n_sign * via_spacing

        # Calculate approach and exit positions to keep main tracks parallel,
        # each at its own layer's pitch
        in_pitch, in_tvc = _side_geometry(layer1)
        out_pitch, out_tvc = _side_geometry(layer2)
        in_perp_x, in_perp_y = -in_dir_y, in_dir_x
        out_perp_x, out_perp_y = -out_dir_y, out_dir_x

        # Determine which via is on the "inner" side of a turn (if any)
        cross = in_dir_x * out_dir_y - in_dir_y * out_dir_x
        if cross < 0:
            inner_is_p = (p_sign < 0)
        else:
            inner_is_p = (p_sign > 0)

        if inner_is_p:
            inner_via_x, inner_via_y = p_via_x, p_via_y
            outer_via_x, outer_via_y = n_via_x, n_via_y
        else:
            inner_via_x, inner_via_y = n_via_x, n_via_y
            outer_via_x, outer_via_y = p_via_x, p_via_y

        inner_to_outer_x = outer_via_x - inner_via_x
        inner_to_outer_y = outer_via_y - inner_via_y

        # Calculate approach positions (before via, on layer1)
        perp_dot = inner_to_outer_x * in_perp_x + inner_to_outer_y * in_perp_y
        perp_sign = 1 if perp_dot >= 0 else -1

        if inner_is_p:
            n_approach_x = inner_via_x + in_perp_x * perp_sign * in_tvc
            n_approach_y = inner_via_y + in_perp_y * perp_sign * in_tvc
            p_approach_x = n_approach_x - in_perp_x * perp_sign * in_pitch
            p_approach_y = n_approach_y - in_perp_y * perp_sign * in_pitch
        else:
            p_approach_x = inner_via_x + in_perp_x * perp_sign * in_tvc
            p_approach_y = inner_via_y + in_perp_y * perp_sign * in_tvc
            n_approach_x = p_approach_x - in_perp_x * perp_sign * in_pitch
            n_approach_y = p_approach_y - in_perp_y * perp_sign * in_pitch

        # Calculate exit positions (after via, on layer2)
        out_perp_dot = inner_to_outer_x * out_perp_x + inner_to_outer_y * out_perp_y
        out_perp_sign = 1 if out_perp_dot >= 0 else -1

        if inner_is_p:
            n_exit_x = inner_via_x + out_perp_x * out_perp_sign * out_tvc
            n_exit_y = inner_via_y + out_perp_y * out_perp_sign * out_tvc
            p_exit_x = n_exit_x - out_perp_x * out_perp_sign * out_pitch
            p_exit_y = n_exit_y - out_perp_y * out_perp_sign * out_pitch
        else:
            p_exit_x = inner_via_x + out_perp_x * out_perp_sign * out_tvc
            p_exit_y = inner_via_y + out_perp_y * out_perp_sign * out_tvc
            n_exit_x = p_exit_x - out_perp_x * out_perp_sign * out_pitch
            n_exit_y = p_exit_y - out_perp_y * out_perp_sign * out_pitch

        # Each leg: its path up to the approach position, from there to its via; on the other side its via, the exit position, its path on.
        # Where a leg shifts sideways for the vias, and where the via does not stand square to it (a turn there), at 45 degrees
        vias = ((p_via_x, p_via_y), (n_via_x, n_via_y))
        sides = []
        for path, k, beside, d, layer, tvc in (
                ((p_float_path, n_float_path), i - 1, ((p_approach_x, p_approach_y), (n_approach_x, n_approach_y)), (in_dir_x, in_dir_y), layer1, in_tvc),
                ((p_float_path, n_float_path), i + 2, ((p_exit_x, p_exit_y), (n_exit_x, n_exit_y)), (-out_dir_x, -out_dir_y), layer2, out_tvc)):
            far = [q[k][:2] if 0 <= k < len(q) and q[k][2] == layer else None for q in path]
            if k == i - 1 and i >= 2 and simplified_path[k - 1][2] != layer:
                # (the lane comes from another via pair, whose points are still to be placed: where it leaves the middle between those)
                far = [(prev_x + in_perp_x * sign * in_pitch / 2, prev_y + in_perp_y * sign * in_pitch / 2) for sign in (p_sign, n_sign)]
            jogs = _jogs(far, beside, d)

            def clear(wp, wn, tvc=tvc):
                return all(min(_seg_seg_distance(*a, *b, *v, *v) for a, b in zip(way, way[1:])) >= tvc - 1e-4
                           for way, v in ((wp, vias[1]), (wn, vias[0])))
            to_via = [(beside[q], vias[q]) for q in (0, 1)]
            ways = _joint_ways(*to_via, None, None, clear) or _joint_ways(*to_via, None, None, lambda *_w: True)
            if alike:
                jogs = [(*j, *(j[-1:] or [beside[q]]) * 2)[:2] for q, j in enumerate(jogs)]
                ways = [[*w[:-1], *[w[-1]] * (4 - len(w))] for w in ways]
            sides.append([[(*pt, layer) for pt in (*jogs[q], *ways[q])] for q in (0, 1)])
        # (the via's own two points, on either layer, end the one side and begin the other)
        for q, path in enumerate((p_float_path, n_float_path)):
            path[i:i + 2] = sides[0][q] + sides[1][q][::-1]

    return p_float_path, n_float_path
