"""
Shared base utilities for PCB routing.

This module contains the core position and geometry utilities used by all routing modules.
The bulk of routing functionality has been split into:
- connectivity.py: Endpoint finding, stub analysis, MST algorithms
- net_queries.py: Pad/net queries, MPS ordering, route length calculations
- pcb_modification.py: Add/remove routes, segment cleanup
"""
from __future__ import annotations

import math
from typing import Dict, List, Tuple

import numpy as np

import env_knobs
from collections import OrderedDict
from kicad_parser import Segment, POSITION_DECIMALS


# --- Rotation-aware pad-rectangle geometry -------------------------------------
# A pad's size_x/size_y are board-resolved (axis-aligned for orthogonal pads);
# any residual tilt is carried in pad.rect_rotation (0 for the common case, a
# value in (-90,90] for non-orthogonally-placed pads). These helpers test the
# pad's TRUE rectangle at any angle. All reduce to the plain axis-aligned test
# when rect_rotation == 0, so orthogonal pads are unaffected.

def _to_pad_frame(x: float, y: float, pad) -> Tuple[float, float]:
    """Offset of (x, y) from the pad centre, expressed in the pad's own frame."""
    dx = x - pad.global_x
    dy = y - pad.global_y
    rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rr:
        rad = math.radians(rr)
        c, s = math.cos(rad), math.sin(rad)
        return dx * c + dy * s, -dx * s + dy * c
    return dx, dy


def point_in_pad_rect(x: float, y: float, pad, margin: float = 0.0) -> bool:
    """True if (x, y) lies within the pad rectangle expanded by `margin`."""
    lx, ly = _to_pad_frame(x, y, pad)
    return abs(lx) <= pad.size_x / 2 + margin and abs(ly) <= pad.size_y / 2 + margin


def point_to_pad_rect_dist(x: float, y: float, pad, margin: float = 0.0) -> float:
    """Distance from (x, y) to the pad rectangle (+margin); 0.0 if inside."""
    lx, ly = _to_pad_frame(x, y, pad)
    ox = max(abs(lx) - (pad.size_x / 2 + margin), 0.0)
    oy = max(abs(ly) - (pad.size_y / 2 + margin), 0.0)
    return math.hypot(ox, oy)


def into_pad_frame_point(x: float, y: float, pad) -> Tuple[float, float]:
    """Rotate a board point about the pad centre into the pad's axis-aligned
    frame, returned in absolute board coordinates. Lets a routine that tests an
    axis-aligned pad rectangle (e.g. segment_to_rect_distance) stay exact for a
    tilted pad: rotate the query geometry with this, keep the pad axis-aligned."""
    lx, ly = _to_pad_frame(x, y, pad)
    return pad.global_x + lx, pad.global_y + ly


def filter_cells_in_pad_rect(cells: "np.ndarray", grid_step: float, pad,
                             margin: float = 0.0) -> "np.ndarray":
    """Filter an (N, 2+) int grid-cell array to rows whose board position lies in
    the pad rectangle (+margin), honoring rect_rotation. No-op (returns the input)
    for axis-aligned pads, so orthogonal keepouts are unchanged."""
    rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if not rr or len(cells) == 0:
        return cells
    bx = cells[:, 0] * grid_step - pad.global_x
    by = cells[:, 1] * grid_step - pad.global_y
    rad = math.radians(rr)
    c, s = math.cos(rad), math.sin(rad)
    lx = bx * c + by * s
    ly = -bx * s + by * c
    mask = (np.abs(lx) <= pad.size_x / 2 + margin) & (np.abs(ly) <= pad.size_y / 2 + margin)
    return cells[mask]


def pad_rect_halfspan(pad, margin: float = 0.0) -> Tuple[float, float]:
    """Axis-aligned bounding-box half-extents (in x, y) of the pad rectangle
    rotated by rect_rotation, plus `margin`. Used to size a search/keepout box
    that fully contains the (possibly tilted) pad."""
    hx, hy = pad.size_x / 2, pad.size_y / 2
    rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rr:
        rad = math.radians(rr)
        c, s = abs(math.cos(rad)), abs(math.sin(rad))
        return hx * c + hy * s + margin, hx * s + hy * c + margin
    return hx + margin, hy + margin


def build_layer_map(layers: List[str]) -> Dict[str, int]:
    """
    Build a mapping from layer names to indices.

    Args:
        layers: List of layer names (e.g., ['F.Cu', 'In1.Cu', 'B.Cu'])

    Returns:
        Dict mapping layer name to its index in the list
    """
    return {name: idx for idx, name in enumerate(layers)}


def pos_key(x: float, y: float) -> Tuple[float, float]:
    """
    Normalize coordinates for position-based lookups.

    Use this consistently when building position sets or checking position membership
    to avoid floating-point comparison issues.
    """
    return (round(x, POSITION_DECIMALS), round(y, POSITION_DECIMALS))


def segment_length(seg: Segment) -> float:
    """Calculate the length of a single segment."""
    return math.sqrt((seg.end_x - seg.start_x)**2 + (seg.end_y - seg.start_y)**2)


def dist_sq_to_rounded_rect(
    point_x: float, point_y: float,
    half_width: float, half_height: float,
    corner_radius: float = 0.0
) -> float:
    """
    Calculate squared distance from a point to a rounded rectangle centered at origin.

    The rectangle extends from (-half_width, -half_height) to (half_width, half_height).
    Corner radius creates rounded corners (0 for sharp corners).

    Args:
        point_x, point_y: Point coordinates (relative to rectangle center)
        half_width, half_height: Rectangle half-dimensions
        corner_radius: Radius of rounded corners (0 for sharp corners)

    Returns:
        Squared distance from point to rectangle edge (0 if inside)
    """
    abs_x, abs_y = abs(point_x), abs(point_y)

    if corner_radius > 0:
        # Inner rectangle bounds (where corners start)
        inner_half_w = half_width - corner_radius
        inner_half_h = half_height - corner_radius

        # Check if point is in a corner region
        if abs_x > inner_half_w and abs_y > inner_half_h:
            # Distance to corner arc center
            dx = abs_x - inner_half_w
            dy = abs_y - inner_half_h
            dist_to_corner_center = math.sqrt(dx * dx + dy * dy)
            # Distance to arc edge
            dist = dist_to_corner_center - corner_radius
            return dist * dist if dist > 0 else 0.0

    # Point is along a flat edge - rectangular distance
    closest_x = max(-half_width, min(point_x, half_width))
    closest_y = max(-half_height, min(point_y, half_height))
    dx = point_x - closest_x
    dy = point_y - closest_y
    return dx * dx + dy * dy


#: the steps a search takes on their two end cells alone, one of each two opposite ones: to the next cell of the row and
#: of the column, and across the corner of a cell either way
ALL_STEPS = ((1, 0), (0, 1), (1, 1), (1, -1))
#: ...and of a search that looks at the two cells beside a diagonal step as well, which are nearer any corner than the
#: step itself (plan_together's)
AXIS_STEPS = ALL_STEPS[:2]


def shut_by_steps(steps, x, y, shut, dist, margin, inner_w, inner_h, radius) -> "np.ndarray":
    """THE CELLS WITH A STEP THAT PASSES A PAD'S CORNER TOO NEAR, among those `shut` leaves open -> their mask. `x`, `y`: the
    cells' centres in the pad's own frame, by [column, row], `dist` their distances from it, `margin` what a track's
    middle keeps; the pad: the rectangle of the half sides `inner_w`, `inner_h`, grown by its corners' `radius`.

    The search takes a step on its two end cells alone. Along a flat side that is enough, for the distance changes evenly
    from one end to the other. Round a corner it is not: of two points that stand R = margin + radius from the corner's
    centre, L apart, the middle stands at sqrt(R * R - L * L / 4). The longest step goes from corner to corner of a cell,
    L = grid * sqrt(2): at R = 0.25 mm its middle is 0.0102 mm nearer than its ends on a 0.1 mm grid, 0.0025 on 0.05,
    0.0006 on 0.025. So every step between two open cells is measured, and of one that comes nearer than `margin` the end
    nearer the pad is closed, both where they are as near. A run at 45 degrees is such steps, one after the other.

    `steps`: ALL_STEPS or AXIS_STEPS. A via takes no step, and what stands on its cell is as near as the cell: nothing is
    added for it."""
    out = np.zeros_like(shut)
    if x.shape[0] < 2 or x.shape[1] < 2:
        return out
    step = max(float(np.hypot(x[1, 0] - x[0, 0], y[1, 0] - y[0, 0])), float(np.hypot(x[0, 1] - x[0, 0], y[0, 1] - y[0, 0])))
    near = ~shut & (dist < margin + step)
    n0, n1 = shut.shape
    for di, dj in steps:
        a = np.s_[0:n0 - di, max(0, -dj):n1 - max(0, dj)]
        b = np.s_[di:n0, max(0, dj):n1 - max(0, -dj)]
        i, j = np.nonzero(near[a] & near[b])
        if not len(i):
            continue
        ax, ay, bx, by = x[a][i, j], y[a][i, j], x[b][i, j], y[b][i, j]
        dx, dy = bx - ax, by - ay
        got = np.full(len(i), np.inf)
        for cx, cy in ((inner_w, inner_h), (inner_w, -inner_h), (-inner_w, inner_h), (-inner_w, -inner_h)):
            u = np.clip(((cx - ax) * dx + (cy - ay) * dy) / (dx * dx + dy * dy), 0.0, 1.0)
            got = np.minimum(got, np.hypot(ax + u * dx - cx, ay + u * dy - cy))
        # (or from side to side of a pad thinner than the step is long)
        through = (np.maximum(np.abs(ax), np.abs(bx)) <= inner_w) & (ay * by < 0) \
            | (np.maximum(np.abs(ay), np.abs(by)) <= inner_h) & (ax * bx < 0)
        bad = through | (got - radius < margin - GRID_TIE_EPS)
        da, db = dist[a][i, j], dist[b][i, j]
        ka, kb = bad & (da <= db + GRID_TIE_EPS), bad & (db <= da + GRID_TIE_EPS)
        out[a][i[ka], j[ka]] = True
        out[b][i[kb], j[kb]] = True
    return out


def iter_pad_blocked_cells(
    pad_gx: int, pad_gy: int,
    half_width: float, half_height: float,
    margin: float,
    grid_step: float,
    corner_radius: float = 0.0,
    corner_buffer: float = 0.0,
    off_x: float = 0.0,
    off_y: float = 0.0,
    rotation_deg: float = 0.0,
    steps: Tuple = ()
):
    """
    Generate grid cells that should be blocked for a pad.

    Yields (gx, gy) tuples for all cells within margin distance of the pad edge.
    Uses rectangular-with-rounded-corners shape matching the actual pad geometry.
    `steps` (ALL_STEPS, AXIS_STEPS): and those from which such a step of a track
    would pass the pad's corner too near (shut_by_steps). For a track's
    keep-out alone: a via takes no step.

    rotation_deg rotates the rectangle in the global frame (pad.rect_rotation)
    for diagonal pads; 0 (the common axis-aligned case) is unchanged.

    Args:
        pad_gx, pad_gy: Pad center in grid coordinates
        half_width, half_height: Pad half-dimensions in mm
        margin: Blocking margin in mm (e.g., track_width/2 + clearance)
        grid_step: Grid step size in mm
        corner_radius: Corner radius for roundrect pads (0 for rectangular)
        corner_buffer: this much more round the corners, for a caller whose
            copper stands off the cells (the legs of a diff pair's centreline)
        off_x, off_y: pad center's sub-cell offset in mm
            (pad.global_x - pad_gx*grid_step). Measures distance from the REAL
            pad center, not the quantized cell, so a track can't sit a sub-cell
            inside the clearance on the rounding side (issue #70). 0 = legacy.

    Yields:
        (gx, gy) tuples for each blocked cell
    """
    # The sub-cell offset to a nanometre, as in pad_blocked_cells_array
    # (its bit-identical twin): the one absolute-coordinate input.
    off_x = round(off_x, 9)
    off_y = round(off_y, 9)
    # DELIBERATELY NOT MEMOIZED -- do not paste the _PAD_OFFSETS_CACHE
    # fast-path from pad_blocked_cells_array in here. Two reasons:
    #   1. This is a GENERATOR. `return <array>` inside one is not a result,
    #      it is a bare StopIteration -- the fast path would yield NOTHING
    #      and the pad would silently get no keep-out at all. That shipped
    #      once (02f5375a, v0.20.4) and emptied this function on every warm
    #      cache; tests/test_pad_offset_keepout.py pins it.
    #   2. Even done correctly it would be wrong to share: this scalar
    #      rasterizer is the INDEPENDENT reference implementation that
    #      test_pad_offset_keepout.py grades the vectorized twin against.
    #      Serving it from the twin's cache makes that cross-check vacuous
    #      (and only when the cache happens to be warm, so it would pass or
    #      fail by call order). The perf case for the memo is entirely
    #      pad_blocked_cells_array's -- that is the twin every obstacle
    #      builder actually calls.
    rotated = abs(rotation_deg) > 1e-9 and abs(abs(rotation_deg) - 180.0) > 1e-9
    if rotated:
        _rrad = math.radians(rotation_deg)
        _rc, _rs = math.cos(_rrad), math.sin(_rrad)
        gext_x = abs(half_width * _rc) + abs(half_height * _rs)
        gext_y = abs(half_width * _rs) + abs(half_height * _rc)
    else:
        gext_x, gext_y = half_width, half_height
    # +1 cell so the bbox still covers the region once shifted by the sub-cell offset.
    expand_x = int(math.ceil((gext_x + margin + corner_buffer) / grid_step)) + 1
    expand_y = int(math.ceil((gext_y + margin + corner_buffer) / grid_step)) + 1
    margin_sq = margin * margin
    buffered_margin_sq = (margin + corner_buffer) * (margin + corner_buffer)

    # Inner rectangle bounds (where corners start)
    # For rectangular pads (corner_radius=0), define corner region with a threshold
    corner_threshold = grid_step / 2 if corner_radius == 0 else 0
    inner_half_w = half_width - corner_radius - corner_threshold
    inner_half_h = half_height - corner_radius - corner_threshold

    held = {}
    for ex in range(-expand_x, expand_x + 1):
        for ey in range(-expand_y, expand_y + 1):
            # Cell center relative to the REAL pad center (issue #70).
            cell_x = ex * grid_step - off_x
            cell_y = ey * grid_step - off_y
            if rotated:
                # Rotate global offset into the pad's local frame: R(-rotation).
                cell_x, cell_y = (cell_x * _rc + cell_y * _rs,
                                  -cell_x * _rs + cell_y * _rc)
            abs_x, abs_y = abs(cell_x), abs(cell_y)

            in_corner = abs_x > inner_half_w and abs_y > inner_half_h
            effective_margin_sq = buffered_margin_sq if in_corner else margin_sq

            dist_sq = dist_sq_to_rounded_rect(cell_x, cell_y, half_width, half_height, corner_radius)
            held[ex, ey] = cell_x, cell_y, math.sqrt(dist_sq), dist_sq < effective_margin_sq
    too_near = set()
    w, h = half_width - corner_radius, half_height - corner_radius
    for (ex, ey), (ax, ay, da, shut) in held.items() if steps else ():
        for dx, dy in steps:
            bx, by, db, shut_b = held.get((ex + dx, ey + dy), (0.0, 0.0, 0.0, True))
            if shut or shut_b:
                continue
            nearest = min(math.hypot(ax + u * (bx - ax) - cx, ay + u * (by - ay) - cy) for cx in (w, -w) for cy in (h, -h)
                          for u in (max(0.0, min(1.0, ((cx - ax) * (bx - ax) + (cy - ay) * (by - ay))
                                                 / ((bx - ax) ** 2 + (by - ay) ** 2))),))
            through = max(abs(ax), abs(bx)) <= w and ay * by < 0 or max(abs(ay), abs(by)) <= h and ax * bx < 0
            if through or nearest - corner_radius < margin - GRID_TIE_EPS:
                too_near.update([(ex, ey)] if da <= db + GRID_TIE_EPS else [])
                too_near.update([(ex + dx, ey + dy)] if db <= da + GRID_TIE_EPS else [])
    for (ex, ey), (_x, _y, _d, shut) in held.items():
        if shut or (ex, ey) in too_near:
            yield (pad_gx + ex, pad_gy + ey)


# Relative-offset memo for the pad rasterizer (see docstring below).
_PAD_OFFSETS_CACHE: Dict[Tuple, "np.ndarray"] = {}
_PAD_OFFSETS_ROWS = 0
_PAD_OFFSETS_ROW_CAP = 2_000_000


def pad_blocked_cells_array(
    pad_gx: int, pad_gy: int,
    half_width: float, half_height: float,
    margin: float,
    grid_step: float,
    corner_radius: float = 0.0,
    corner_buffer: float = 0.0,
    off_x: float = 0.0,
    off_y: float = 0.0,
    rotation_deg: float = 0.0,
    steps: Tuple = (),
):
    """Vectorized twin of iter_pad_blocked_cells: returns an (N, 2) int32
    array of blocked (gx, gy) cells.

    Memoized (2026-08-14 orangecrab profiling: 2.04M calls / 84s, the pad
    twin of the capsule memo below): unlike the capsule, the ENTIRE
    computation here lives in the pad-relative frame -- pad_gx/pad_gy enter
    only as a final INTEGER shift -- so caching the relative offsets keyed
    by geometry alone and adding the position per call is bit-identical by
    construction (integer adds are exact; the #493 float-translation hazard
    does not apply). One cache entry serves every same-geometry pad on the
    board (a BGA field is one entry per sub-cell offset class).

    off_x/off_y are the pad center's sub-cell offset in mm
    (real_center - quantized_cell, i.e. pad.global_x - pad_gx*grid_step). When
    given, cell distances are measured from the REAL pad center rather than the
    quantized grid cell, so a track centerline cannot sit a sub-cell closer to
    the pad than the clearance on the side the pad rounds toward -- the residual
    sub-cell PAD-SEGMENT violations of issue #70. With off_x=off_y=0 the result
    is unchanged (bit-identical to iter_pad_blocked_cells).

    rotation_deg rotates the (half_width x half_height) rectangle in the global
    frame -- for diagonal pads (pad.rect_rotation). 0 (axis-aligned, the common
    case) takes the original bit-identical code path.
    """
    # The sub-cell offset is the one input that comes from ABSOLUTE
    # coordinates (pad.global_x - pad_gx*grid_step), and it carries their
    # last-bit noise: the same pad on the same board moved 10 mm arrives
    # with an offset a few 1e-15 different, and a cell sitting exactly on
    # the keep-out boundary (dist_sq == margin_sq, a 3-4-5 cell of a
    # roundrect's corner arc) is then blocked in one frame and open in the
    # other -- three via cells on the #622 bench, one A* iteration, and a
    # different braid (2026-09-08). To a nanometre the offset is the same
    # number in every frame, so the whole computation below is.
    off_x = round(off_x, 9)
    off_y = round(off_y, 9)
    key = (half_width, half_height, margin, grid_step, corner_radius,
           corner_buffer, off_x, off_y, rotation_deg, steps)
    offs = _PAD_OFFSETS_CACHE.get(key)
    if offs is not None:
        out = np.empty_like(offs)
        np.add(offs, np.array([[pad_gx, pad_gy]], dtype=np.int32), out=out)
        return out
    rotated = abs(rotation_deg) > 1e-9 and abs(abs(rotation_deg) - 180.0) > 1e-9
    if rotated:
        _rrad = math.radians(rotation_deg)
        _rc, _rs = math.cos(_rrad), math.sin(_rrad)
        # Global half-extent of the rotated rect, so the search bbox covers it.
        gext_x = abs(half_width * _rc) + abs(half_height * _rs)
        gext_y = abs(half_width * _rs) + abs(half_height * _rc)
    else:
        gext_x, gext_y = half_width, half_height
    # +1 cell so the bbox still covers the disk once shifted by the <=half-cell
    # sub-cell offset.
    expand_x = int(math.ceil((gext_x + margin + corner_buffer) / grid_step)) + 1
    expand_y = int(math.ceil((gext_y + margin + corner_buffer) / grid_step)) + 1
    margin_sq = margin * margin
    buffered_margin_sq = (margin + corner_buffer) * (margin + corner_buffer)

    corner_threshold = grid_step / 2 if corner_radius == 0 else 0
    inner_half_w = half_width - corner_radius - corner_threshold
    inner_half_h = half_height - corner_radius - corner_threshold

    ex = np.arange(-expand_x, expand_x + 1, dtype=np.int64)
    ey = np.arange(-expand_y, expand_y + 1, dtype=np.int64)
    if margin == 0 and not rotated and not steps:
        # (a margin of nothing shuts the cells at the corners alone -- in_corner, below --: those columns and rows are asked, not
        # the pad. A shield drawn as one pad, 177 mm wide, was 16 million cells for eight: 2 GB, and a second for every map)
        ex = ex[np.abs(ex.astype(np.float64) * grid_step - off_x) > inner_half_w]
        ey = ey[np.abs(ey.astype(np.float64) * grid_step - off_y) > inner_half_h]
    # Match the generator's loop order: ex outer, ey inner
    exg, eyg = np.meshgrid(ex, ey, indexing="ij")
    # Cell center relative to the REAL pad center: a cell sits at (gx+ex)*step,
    # and the real pad center is pad_gx*step + off_x, so the offset along the
    # axis is ex*step - off_x.
    cell_x = exg.astype(np.float64) * grid_step - off_x
    cell_y = eyg.astype(np.float64) * grid_step - off_y
    if rotated:
        # Rotate global cell offsets into the pad's local frame: R(-rotation).
        lx = cell_x * _rc + cell_y * _rs
        ly = -cell_x * _rs + cell_y * _rc
        cell_x, cell_y = lx, ly
    abs_x = np.abs(cell_x)
    abs_y = np.abs(cell_y)

    in_corner = (abs_x > inner_half_w) & (abs_y > inner_half_h)
    effective_margin_sq = np.where(in_corner, buffered_margin_sq, margin_sq)

    # dist_sq_to_rounded_rect, vectorized with the same operations
    if corner_radius > 0:
        cr_inner_w = half_width - corner_radius
        cr_inner_h = half_height - corner_radius
        corner_region = (abs_x > cr_inner_w) & (abs_y > cr_inner_h)
        dxc = abs_x - cr_inner_w
        dyc = abs_y - cr_inner_h
        dist = np.sqrt(dxc * dxc + dyc * dyc) - corner_radius
        corner_dist_sq = np.where(dist > 0, dist * dist, 0.0)
    else:
        corner_region = np.zeros_like(abs_x, dtype=bool)
        corner_dist_sq = np.zeros_like(abs_x)

    closest_x = np.maximum(-half_width, np.minimum(cell_x, half_width))
    closest_y = np.maximum(-half_height, np.minimum(cell_y, half_height))
    dx = cell_x - closest_x
    dy = cell_y - closest_y
    rect_dist_sq = dx * dx + dy * dy

    dist_sq = np.where(corner_region, corner_dist_sq, rect_dist_sq)
    mask = dist_sq < effective_margin_sq
    if steps:
        mask |= shut_by_steps(steps, cell_x, cell_y, mask, np.sqrt(dist_sq), margin, half_width - corner_radius,
                              half_height - corner_radius, corner_radius)

    global _PAD_OFFSETS_ROWS
    offs = np.empty((int(mask.sum()), 2), dtype=np.int32)
    offs[:, 0] = exg[mask].astype(np.int32)
    offs[:, 1] = eyg[mask].astype(np.int32)
    offs.setflags(write=False)
    if _PAD_OFFSETS_ROWS + len(offs) > _PAD_OFFSETS_ROW_CAP:
        _PAD_OFFSETS_CACHE.clear()
        _PAD_OFFSETS_ROWS = 0
    _PAD_OFFSETS_CACHE[key] = offs
    _PAD_OFFSETS_ROWS += len(offs)
    cells = np.empty_like(offs)
    np.add(offs, np.array([[pad_gx, pad_gy]], dtype=np.int32), out=cells)
    return cells


# Exact-key memo for the capsule rasterizer. Profiling the orangecrab rescue
# tail (2026-08-14): the rescue/escalation ladders rebuild windowed obstacle
# maps per rung (826 full builds in one step), re-rasterizing the same ~13k
# segments ~800x each -- 10.8M calls / 332s of a 1228s profiled step, most
# of it per-call meshgrid allocation. Keys are the EXACT input floats:
# translation canonicalization is NOT bit-safe ((ax+k)*step float-rounds
# differently per cell -- the #493 one-ULP class), so a hit returns the
# byte-identical cell set by construction and cached-vs-computed behavior
# cannot diverge. Arrays are returned READ-ONLY and shared (consumers stamp
# or copy, never mutate -- audited: obstacle_map._add_segment_obstacle,
# obstacle_cache._collect_segment_obstacles, plane_obstacle_builder,
# blocking_analysis). Bounded by total cached rows; wholesale clear on
# overflow (the keyspace only churns via per-rung clearance margins).
_SEG_CAPSULE_CACHE: "OrderedDict[Tuple[float, float, float, float, float, float], np.ndarray]" = OrderedDict()
_SEG_CAPSULE_ROWS = 0

# Span twin of the capsule memo (#: 5.2x denser, so it holds a working set the
# cell form evicted). The two SHARE the raster budget: spans take the bulk
# because every stamping consumer uses them, and the cell form keeps a small
# slice for the few consumers that iterate cells.
_SEG_SPAN_CACHE: "OrderedDict[Tuple[float, float, float, float, float, float], np.ndarray]" = OrderedDict()
_SEG_SPAN_ROWS = 0


def _seg_span_row_budget() -> int:
    # 12 bytes per (gx, lo, hi) int32 row.
    #
    # #815: 65% of the shared raster budget, up from 40%. A call-site census on
    # glasgow_revC put 7,433,001 of 7,585,865 capsule calls (98.0%) in the span
    # form once the plane builder's two loops migrated, so the cell memo below
    # no longer needs a large slice -- and the span memo was the one starved,
    # sitting at 100% of its old budget all run.
    #
    # The three raster memos SUM TO 100% of KICAD_RASTER_CACHE_MB and must keep
    # doing so -- spans 65% + cells 5% + polygons 30% (obstacle_map.
    # _poly_raster_byte_budget). The polygon share pays for the increase: #818
    # measured it 58x oversubscribed at 40%, where DOUBLING it bought 1.0 point
    # of hit rate, so budget moved out of it costs almost nothing and budget
    # moved into the span memo -- the one starved at exactly 100% all run --
    # buys the working set outright.
    return int(env_knobs.RASTER_CACHE_MB * 0.65 * 1e6 / 12)


def _seg_capsule_row_budget() -> int:
    # 8 bytes per (N,2) int32 row. 5% of the shared budget (#815), down from
    # 10% and originally 50%: every stamping consumer now takes spans, and what
    # is left here is the ~2% of traffic that genuinely ITERATES cells --
    # _add_segment_obstacle_with_exclusion (tests each cell against an
    # exclusion set) and blocking_analysis. Those have a small keyspace, so the
    # slice they need is small; the memory belongs to the span memo, which is
    # where the working set actually lives.
    #
    # LRU-evicted, never wholesale-cleared: profiling showed the old 64MB
    # clear-all cap cycling ~40x on orangecrab (69% hit rate where the keyspace
    # supports ~99%).
    return int(env_knobs.RASTER_CACHE_MB * 0.05 * 1e6 / 8)


_CIRCLE_OFFSETS_CACHE: Dict[Tuple[int, float], "np.ndarray"] = {}


# Tie epsilon for every grid keep-out boundary (mm). A cell centre whose
# distance to the blocking geometry is within this of the threshold is treated
# as OPEN. Shared by the capsule (here), the polygon rasterizer's consumers and
# the drill discs (obstacle_map), so the three cannot drift apart.
#
# Why this exists: cell centres are computed in ABSOLUTE board coordinates
# (`gx * grid_step`), and grid_step has no exact binary form, so the same
# geometry rounds differently at different board positions. Where a cell sits
# EXACTLY on the boundary the strict `<` is then decided by the last bit --
# and the repo's own defaults put it there (track 0.3/2 + clearance 0.25 = 0.4
# = exactly 4 x a 0.1 grid; ~20% of realistic track/clearance/grid combinations
# do). Measured before this epsilon: the IDENTICAL capsule shape produced up to
# 25 different cell sets depending only on where it sat on the board, 115 to
# 138 cells for one shape. That is not a correctness bug -- a cell at exactly
# `margin` is at exactly the clearance, which DRC passes either way -- but it
# is arbitrary, and it is why the memo cannot key on shape (identical shapes
# genuinely disagreed).
#
# 1e-6 mm = 1 nm = KiCad's own internal resolution, chosen with headroom
# measured on both sides:
#   * float noise to swamp, over a 600 mm board:      0.000034 nm  (29,000x smaller)
#   * nearest GENUINE non-tie cell to the boundary:    1,498 nm    (1,498x larger)
# so it deterministically resolves every tie and can never open a cell that is
# really inside. Opening (rather than blocking) the tie is the safe direction:
# the resulting gap is exactly the clearance, which passes DRC, and KiCad
# stores nm integers so a sub-nm violation is not even representable.
GRID_TIE_EPS = 1e-6


_GRID_ROUTER = None


def _kernels():
    """grid_router, imported on first use so modules that never build a
    capsule do not need the extension. Both capsule forms are computed there
    (geometry_kernels.capsule_spans / capsule_cells): the same predicate as
    _capsule_mask below, bit for bit, without the per-call numpy setup that
    dominated a cache miss."""
    global _GRID_ROUTER
    if _GRID_ROUTER is None:
        # The extension lives in rust_router/; put it on the path the way
        # obstacle_map does, so callers that never import a routing module
        # (check_connected, the cleanup passes, tests) can load it too.
        import os
        import sys
        rust_dir = os.path.abspath(os.path.join(
            os.path.dirname(__file__), '..', 'rust_router'))
        if rust_dir not in sys.path:
            sys.path.insert(0, rust_dir)
        import rust_alloc  # noqa: F401  # issue #419: before grid_router loads
        import grid_router
        _GRID_ROUTER = grid_router
    return _GRID_ROUTER


def _capsule_mask(x1: float, y1: float, x2: float, y2: float,
                  margin: float, grid_step: float):
    """(xs, ys, mask) for the capsule around (x1,y1)-(x2,y2).

    THE predicate, as the reference: segment_blocked_cells_array and
    segment_blocked_spans compute it in grid_router (capsule_cells /
    capsule_spans, one shared Rust loop, so the cell form and the span form
    can never disagree about membership); tests/test_geometry_kernels.py
    holds both to this function bit for bit.

    Boundary cells are resolved OPEN via `GRID_TIE_EPS` (see above), which
    makes membership independent of where the capsule sits on the board.
    """
    inv = 1.0 / grid_step
    glo_x = int(math.floor((min(x1, x2) - margin) * inv))
    ghi_x = int(math.ceil((max(x1, x2) + margin) * inv))
    glo_y = int(math.floor((min(y1, y2) - margin) * inv))
    ghi_y = int(math.ceil((max(y1, y2) + margin) * inv))
    xs = np.arange(glo_x, ghi_x + 1, dtype=np.int32)
    ys = np.arange(glo_y, ghi_y + 1, dtype=np.int32)
    gxg, gyg = np.meshgrid(xs, ys, indexing="ij")
    cx = gxg.astype(np.float64) * grid_step
    cy = gyg.astype(np.float64) * grid_step
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 0.0:
        t = np.zeros_like(cx)
    else:
        t = ((cx - x1) * dx + (cy - y1) * dy) / l2
        np.clip(t, 0.0, 1.0, out=t)
    ddx = cx - (x1 + t * dx)
    ddy = cy - (y1 + t * dy)
    # Shrink by the tie epsilon rather than comparing `< margin` exactly, so a
    # cell sitting on the boundary is OPEN at every board position instead of
    # being decided by float rounding.
    m_eff = margin - GRID_TIE_EPS
    mask = (ddx * ddx + ddy * ddy) < m_eff * m_eff
    return xs, ys, gxg, gyg, mask


def segment_blocked_spans(x1: float, y1: float, x2: float, y2: float,
                          margin: float, grid_step: float) -> "np.ndarray":
    """(M, 3) int32 SPANS (gx, gy_lo, gy_hi -- both inclusive) covering exactly
    the cells segment_blocked_cells_array returns.

    Same membership, ~5.2x less memory. A capsule is CONVEX, so each column's
    cells are one contiguous run: storing (col, lo, hi) costs 12 bytes per
    column against 8 bytes x ~8.3 cells (measured over 400 representative
    capsules). That is what lets the memo hold a working set the cell form
    could not -- on glasgow the cell cache sat pinned at its 16M-row ceiling
    with 2,270,477 of its 2,317,497 misses being EVICTIONS, i.e. keys that
    would have hit in a cache that fit.

    Consumers stamp these through GridObstacleMap.add_blocked_cell_spans_batch
    / add_blocked_via_spans_batch, which expand in Rust. Expanding in Python
    instead measures 7.44 us against a 0.17 us cache hit (~65 s per route), so
    the span form only pays when the CONSUMER takes spans.

    Read-only and shared, exactly like the cell form.
    """
    global _SEG_SPAN_ROWS
    key = (x1, y1, x2, y2, margin, grid_step)
    cached = _SEG_SPAN_CACHE.get(key)
    if cached is not None:
        _SEG_SPAN_CACHE.move_to_end(key)
        return cached
    out = _kernels().capsule_spans(x1, y1, x2, y2, margin, grid_step, GRID_TIE_EPS)
    out.setflags(write=False)
    _SEG_SPAN_CACHE[key] = out
    _SEG_SPAN_ROWS += len(out)
    budget = _seg_span_row_budget()
    while _SEG_SPAN_ROWS > budget and _SEG_SPAN_CACHE:
        _, old_arr = _SEG_SPAN_CACHE.popitem(last=False)
        _SEG_SPAN_ROWS -= len(old_arr)
    return out


def segment_blocked_cells_array(x1: float, y1: float, x2: float, y2: float,
                                margin: float, grid_step: float) -> "np.ndarray":
    """(N, 2) int32 cells whose centre is within ``margin`` mm of the TRUE float
    segment (x1,y1)-(x2,y2) -- a capsule (fat line with rounded ends).

    Prefer ``segment_blocked_spans`` for anything that stamps into a
    GridObstacleMap; this cell form remains for consumers that iterate cells.

    Replaces the walk_line(rounded endpoints) + square_offsets box stamp, which
    rounded the endpoints to the grid and used a Chebyshev box: an off-grid track
    (terminal connection to an off-grid pad, ~31% of segments) had its keep-out
    shifted up to a half cell off its real centreline, and a diagonal track's box
    staircase under-covered the perpendicular direction between steps. A foreign
    track cleared the rounded stamp but grazed the real track (issue #70/B). Here
    distances are measured from the real segment, so off-grid + diagonal are exact.

    The result is memoized (exact float key) and READ-ONLY -- callers must not
    mutate it.
    """
    global _SEG_CAPSULE_ROWS
    key = (x1, y1, x2, y2, margin, grid_step)
    cached = _SEG_CAPSULE_CACHE.get(key)
    if cached is not None:
        _SEG_CAPSULE_CACHE.move_to_end(key)
        return cached
    out = _kernels().capsule_cells(x1, y1, x2, y2, margin, grid_step, GRID_TIE_EPS)
    out.setflags(write=False)
    _SEG_CAPSULE_CACHE[key] = out
    _SEG_CAPSULE_ROWS += len(out)
    budget = _seg_capsule_row_budget()
    while _SEG_CAPSULE_ROWS > budget and _SEG_CAPSULE_CACHE:
        _, old_arr = _SEG_CAPSULE_CACHE.popitem(last=False)
        _SEG_CAPSULE_ROWS -= len(old_arr)
    return out


_NO_CELLS = np.empty((0, 2), dtype=np.int32)


def axis_gap_cells(points, margin: float, grid_step: float, is_open) -> "np.ndarray":
    """(N, 2) int32: the cells at BOTH ends of every axis step between two
    neighbouring cell centres that passes nearer one of `points` than
    `margin`, where `is_open(gx, gy)` (int arrays -> bool array: the centre
    stands outside the stamp) holds for both ends.

    A stamp that closes the cells whose CENTRE is nearer its copper than the
    reach (the capsule below, a via stamped at its exact reach, a plan's
    paint) is exact at the centres and nowhere between them. Where the
    reach's outline is ROUND -- round a via, a track's end, a pad's corner --
    and its centre stands off the grid, the outline's chord along a grid line
    can fall between two centres: both cells read open, and the step between
    them passes inside the reach by up to the chord's sagitta (grid^2 / 8r:
    3 um for a via's 0.375 mm reach on a 0.1 mm grid). A search that takes an
    axis step between two open cells lays that copper, and KiCad grades it.
    These cells close such a step. A point ON the grid has no such chord (its
    foot on every grid line is a cell centre, closed by the stamp itself), so
    on-grid copper gets none.

    `points` are the centres of the outline's round parts, which are the only
    parts that can make such a step: along a straight part the distance
    changes linearly over a step, so its nearest approach is one of its ends
    -- given a reach of more than half a cell, as every routing reach is. A
    step at exactly `margin` is legal, as a centre at exactly the reach is
    open (GRID_TIE_EPS)."""
    m_eff = margin - GRID_TIE_EPS
    if m_eff <= 0.0 or not len(points):
        return _NO_CELLS
    m2 = m_eff * m_eff
    inv = 1.0 / grid_step
    a, b = [], []
    for ex, ey in points:
        fx, fy = ex * inv, ey * inv
        if abs(fy - round(fy)) > 1e-9:
            # steps along a column: each crosses the point's row at (i*h, ey)
            j0 = math.floor(fy)
            for i in range(math.floor((ex - m_eff) * inv), math.ceil((ex + m_eff) * inv) + 1):
                d = i * grid_step - ex
                if d * d < m2:
                    a.append((i, j0))
                    b.append((i, j0 + 1))
        if abs(fx - round(fx)) > 1e-9:
            # steps along a row: each crosses the point's column at (ex, j*h)
            i0 = math.floor(fx)
            for j in range(math.floor((ey - m_eff) * inv), math.ceil((ey + m_eff) * inv) + 1):
                d = j * grid_step - ey
                if d * d < m2:
                    a.append((i0, j))
                    b.append((i0 + 1, j))
    if not a:
        return _NO_CELLS
    A = np.asarray(a, dtype=np.int32)
    B = np.asarray(b, dtype=np.int32)
    keep = np.asarray(is_open(A[:, 0], A[:, 1]), dtype=bool) & \
        np.asarray(is_open(B[:, 0], B[:, 1]), dtype=bool)
    if not keep.any():
        return _NO_CELLS
    return np.unique(np.vstack([A[keep], B[keep]]), axis=0).astype(np.int32)


def capsule_axis_gap_cells(x1: float, y1: float, x2: float, y2: float,
                           margin: float, grid_step: float) -> "np.ndarray":
    """axis_gap_cells for the capsule segment_blocked_cells_array stamps
    (a via's disc when the two ends coincide): its round parts are its two
    end caps, and a step's ends count as open by the capsule's own predicate
    (_capsule_mask's, term for term), so a cell it closes is never added."""
    pts = [(x1, y1)] if (x1 == x2 and y1 == y2) else [(x1, y1), (x2, y2)]
    m_eff = margin - GRID_TIE_EPS
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy

    def is_open(gx, gy):
        cx = gx.astype(np.float64) * grid_step
        cy = gy.astype(np.float64) * grid_step
        if l2 <= 0.0:
            t = np.zeros_like(cx)
        else:
            t = np.clip(((cx - x1) * dx + (cy - y1) * dy) / l2, 0.0, 1.0)
        ddx = cx - (x1 + t * dx)
        ddy = cy - (y1 + t * dy)
        return (ddx * ddx + ddy * ddy) >= m_eff * m_eff
    return axis_gap_cells(pts, margin, grid_step, is_open)


def circle_offsets(block_range: int, effective_sq: float) -> "np.ndarray":
    """(K, 2) int32 offsets with ex^2 + ey^2 <= effective_sq, matching the
    legacy loops' integer-vs-float comparison and iteration order."""
    key = (block_range, float(effective_sq))
    offs = _CIRCLE_OFFSETS_CACHE.get(key)
    if offs is None:
        r = np.arange(-block_range, block_range + 1, dtype=np.int32)
        exg, eyg = np.meshgrid(r, r, indexing="ij")
        mask = (exg.astype(np.int64) ** 2 + eyg.astype(np.int64) ** 2) <= effective_sq
        offs = np.column_stack([exg[mask], eyg[mask]]).astype(np.int32)
        _CIRCLE_OFFSETS_CACHE[key] = offs
    return offs


def columns_of(cells: "np.ndarray") -> "np.ndarray":
    """(M, 3) int32 columns (x, y from, y to) of the cells of an (N, 2) array, each cell once: a SHAPE, as
    GridObstacleMap.add_blocked_shapes takes it. The cells come column by column, y rising, as every rasterizer here gives them.
    Of cells with their layer, (N, 3), the layer stands behind."""
    cells = np.asarray(cells, dtype=np.int32)
    if not len(cells):
        return np.empty((0, cells.shape[1] + 1 if cells.ndim == 2 else 3), dtype=np.int32)
    ends = (np.diff(cells[:, 0]) != 0) | (np.diff(cells[:, 1]) != 1)
    if cells.shape[1] > 2:
        ends |= np.diff(cells[:, 2]) != 0
    new = np.flatnonzero(ends) + 1
    first, last = np.r_[0, new], np.r_[new, len(cells)] - 1
    return np.ascontiguousarray(np.column_stack([cells[first, :2], cells[last, 1], cells[first, 2:]]), dtype=np.int32)


def joined_columns(parts, width: int) -> "np.ndarray":
    """Each cell of the columns `parts` ((K, WIDTH) arrays of x, y from, y to, and in a fourth the layer) once, in as few columns as there are: by layer, x
    and y."""
    its = np.concatenate([p for p in parts if len(p)] or [np.empty((0, width), dtype=np.int32)])
    if len(its) < 2:
        return its
    x0, y0 = int(its[:, 0].min()), int(its[:, 1].min())
    wide, high = int(its[:, 0].max()) - x0 + 1, int(its[:, 2].max()) - y0 + 2         # (a free cell past the end of each column)
    at = its[:, 0].astype(np.int64) - x0
    if width > 3:
        at += its[:, 3].astype(np.int64) * wide
    at = at * high - y0
    first, past = at + its[:, 1], at + its[:, 2] + 1
    order = np.argsort(first, kind='stable')
    first, past = first[order], np.maximum.accumulate(past[order])
    new = np.flatnonzero(np.concatenate(([True], first[1:] > past[:-1])))
    first, past = first[new], past[np.append(new[1:], len(past)) - 1]
    column, low = np.divmod(first, high)
    out = np.empty((len(new), width), dtype=np.int32)
    out[:, 0], out[:, 1], out[:, 2] = column % wide + x0, low + y0, past - column * high - 1 + y0
    if width > 3:
        out[:, 3] = column // wide
    return out


def cells_of(columns: "np.ndarray") -> "np.ndarray":
    """The cells of such columns, one a row: (x, y), and the layer behind where the columns have one."""
    n = columns[:, 2].astype(np.int64) - columns[:, 1] + 1
    if len(n) and n.min() < 1:
        columns, n = columns[n > 0], n[n > 0]
    out = np.empty((int(n.sum()), columns.shape[1] - 1), dtype=np.int32)
    if len(out):
        out[:, 0] = np.repeat(columns[:, 0], n)
        up = np.ones(len(out), dtype=np.int32)                  # (y goes up by one along a column)
        up[0] = columns[0, 1]
        up[np.cumsum(n[:-1])] = columns[1:, 1] - columns[:-1, 2]
        np.cumsum(up, dtype=np.int32, out=out[:, 1])
        if columns.shape[1] > 3:
            out[:, 2] = np.repeat(columns[:, 3], n)
    return out


_SHAPES: Dict[Tuple, "np.ndarray"] = {}
_SHAPE_ROWS = 0
_SHAPE_ROW_CAP = 2_000_000      # (24 MB: some tens of thousands of shapes)


def kept_shape(key, cells) -> "np.ndarray":
    """the shape kept as `key`, made of what `cells` gives where it is not kept yet; not to be written on"""
    global _SHAPE_ROWS
    out = _SHAPES.get(key)
    if out is None:
        out = columns_of(cells())
        if _SHAPE_ROWS + len(out) > _SHAPE_ROW_CAP:
            _SHAPES.clear()
            _SHAPE_ROWS = 0
        _SHAPES[key] = out
        _SHAPE_ROWS += len(out)
    return out


def step_reach(reach: float, grid_step: float) -> float:
    """HOW FAR FROM A POINT TWO CELLS HAVE TO STAND so that the step from one to the other passes it no nearer than `reach`:
    a search that takes a step on its two end cells alone closes the cells nearer than this round a via. The step that
    comes nearest goes from corner to corner of a cell, with the point square off its middle, grid * sqrt(2) / 2 from
    either end: sqrt(reach * reach + grid * grid / 2). 0.004 mm more than a reach of 0.6 on a 0.1 mm grid."""
    return math.hypot(reach, grid_step / math.sqrt(2.0))


def ring_shape(off_x: float, off_y: float, reach: float, grid_step: float) -> "np.ndarray":
    """the cells nearer than `reach` to a point (off_x, off_y) from the middle of its own cell, one at exactly that open, as
    a shape about that cell"""
    it = (round(off_x, 9), round(off_y, 9), round(off_x, 9), round(off_y, 9), reach, grid_step)
    return kept_shape(('ring', *it), lambda: segment_blocked_cells_array(*it))


def pad_shape(half_width, half_height, margin, grid_step, corner_radius, corner_buffer, off_x, off_y,
              rotation_deg, steps=()) -> "np.ndarray":
    """pad_blocked_cells_array as a shape about the pad's cell"""
    it = (half_width, half_height, margin, grid_step, corner_radius, corner_buffer, round(off_x, 9), round(off_y, 9), rotation_deg,
          steps)
    return kept_shape(it, lambda: pad_blocked_cells_array(0, 0, *it))
