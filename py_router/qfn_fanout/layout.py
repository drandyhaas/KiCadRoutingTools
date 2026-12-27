"""
QFN/QFP layout analysis functions.

Analyzes footprint geometry to extract package parameters and pad information.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

from kicad_parser import Pad, Footprint, local_to_global
from qfn_fanout.types import QFNLayout, PadInfo


def single_line_reason(footprint: Footprint) -> Optional[str]:
    """Why ``footprint`` is not a QFN/QFP because its pads span a single
    line (#1195), or None. A perimeter package's pad field is wider than a
    pad in BOTH directions; an edge-finger row or a single-row header is not,
    and analysing one as a QFN gave a 0 edge tolerance, no edge pads, a 0.5 mm
    fallback pitch and "Found 0 pads to fanout" on an exit-0 run."""
    pads = [p for p in footprint.pads if getattr(p, 'pad_type', '') != 'np_thru_hole']
    if len(pads) < 2:
        return None
    xs = [p.local_x for p in pads]
    ys = [p.local_y for p in pads]
    width, height = max(xs) - min(xs), max(ys) - min(ys)
    pad_min = min(min(p.size_x, p.size_y) for p in pads) or 0.0
    if min(width, height) >= max(pad_min, 1e-3):
        return None
    return (f"its {len(pads)} pads span a single line "
            f"({max(width, height):.2f} x {min(width, height):.2f} mm, "
            f"narrower than a pad across)")


def analyze_qfn_layout(footprint: Footprint) -> Optional[QFNLayout]:
    """
    Analyze a footprint to extract QFN layout parameters.

    Works in the footprint's LOCAL frame (pad.local_x/local_y), where the pad
    rows are axis-aligned no matter how the part is rotated on the board. Using
    the global bbox instead misclassifies every pad on a non-orthogonally placed
    package (e.g. an LQFP144 at -135 deg forms a diamond, so almost no pad lands
    near a global bbox edge and the whole part fails to fan out).
    """
    pads = footprint.pads
    if len(pads) < 4:
        return None
    if single_line_reason(footprint):
        return None                       # not a perimeter package (#1195)

    # Get bounding box from pad positions in the LOCAL (footprint) frame.
    x_positions = [p.local_x for p in pads]
    y_positions = [p.local_y for p in pads]
    min_x, max_x = min(x_positions), max(x_positions)
    min_y, max_y = min(y_positions), max(y_positions)

    width = max_x - min_x
    height = max_y - min_y

    # Find pads on each edge to determine pitch
    # Use a tolerance based on the package size
    edge_tolerance = min(width, height) * 0.1  # 10% of smaller dimension

    # Get pads on each edge (local frame)
    top_pads = [p for p in pads if abs(p.local_y - min_y) < edge_tolerance]
    right_pads = [p for p in pads if abs(p.local_x - max_x) < edge_tolerance]
    bottom_pads = [p for p in pads if abs(p.local_y - max_y) < edge_tolerance]
    left_pads = [p for p in pads if abs(p.local_x - min_x) < edge_tolerance]

    # Calculate pitch from the edge with most pads
    all_edge_pads = [(top_pads, 'x'), (bottom_pads, 'x'), (left_pads, 'y'), (right_pads, 'y')]
    pad_pitch = None

    for edge_pads, axis in all_edge_pads:
        if len(edge_pads) > 1:
            if axis == 'x':
                positions = sorted(set(p.local_x for p in edge_pads))
            else:
                positions = sorted(set(p.local_y for p in edge_pads))

            if len(positions) > 1:
                pitches = [positions[i+1] - positions[i] for i in range(len(positions)-1)]
                # Use the minimum non-zero pitch
                min_pitch = min(p for p in pitches if p > 0.1)
                if pad_pitch is None or min_pitch < pad_pitch:
                    pad_pitch = min_pitch

    if pad_pitch is None:
        pad_pitch = 0.5  # Fallback

    center_local_x = (min_x + max_x) / 2
    center_local_y = (min_y + max_y) / 2
    center_gx, center_gy = local_to_global(footprint.x, footprint.y,
                                           footprint.rotation,
                                           center_local_x, center_local_y)

    return QFNLayout(
        center_x=center_local_x,
        center_y=center_local_y,
        min_x=min_x,
        max_x=max_x,
        min_y=min_y,
        max_y=max_y,
        width=width,
        height=height,
        pad_pitch=pad_pitch,
        edge_tolerance=edge_tolerance,
        fp_x=footprint.x,
        fp_y=footprint.y,
        fp_rotation=footprint.rotation,
        center_global_x=center_gx,
        center_global_y=center_gy,
    )


def _pad_long_axis_global(pad: Pad) -> Tuple[float, float]:
    """Unit vector along the pad's LONG axis in global board coordinates.

    size_x/size_y are board-space dims (the parser already resolved orthogonal
    rotation into them); rect_rotation carries any residual diagonal tilt.
    """
    base = (1.0, 0.0) if pad.size_x >= pad.size_y else (0.0, 1.0)
    if pad.rect_rotation:
        rr = math.radians(pad.rect_rotation)
        c, s = math.cos(rr), math.sin(rr)
        return (base[0] * c - base[1] * s, base[0] * s + base[1] * c)
    return base


def _pad_extent_along(pad: Pad, gx: float, gy: float) -> float:
    """Full extent (mm) of the pad rectangle along a GLOBAL unit direction."""
    if pad.rect_rotation:
        rr = math.radians(pad.rect_rotation)
        c, s = math.cos(rr), math.sin(rr)
        gx, gy = gx * c + gy * s, -gx * s + gy * c
    return pad.size_x * abs(gx) + pad.size_y * abs(gy)


def analyze_pad(pad: Pad, layout: QFNLayout) -> PadInfo:
    """
    Analyze a pad: classify its edge (local frame) and compute the GLOBAL escape
    direction along the pad's own long axis, pointed away from the package
    center. Using the pad's lead direction (rather than the bbox-edge normal)
    makes the escape correct for footprints whose pads are not perpendicular to
    their edge (e.g. parts authored at a 45 deg internal orientation); for the
    usual QFP it is identical to the edge normal. A SQUARE pad has no long axis:
    on an edge it escapes along the edge normal. Taken as lying along the board's
    x, the square pads of two of a part's four sides were led out along their own
    row, into the next pad, and up to a quarter of its pins got no escape.

    Interior pads (no bbox edge within tolerance) are classified 'center' and,
    since issue #410, carry the same real long-axis escape direction instead of
    a null vector -- the underpad via-drop uses it for its offset ladder. The
    'center' side still keeps them out of the surface-fan path.
    """
    x, y = pad.local_x, pad.local_y

    # Distance to each local edge (classification only)
    dist_top = abs(y - layout.min_y)
    dist_bottom = abs(y - layout.max_y)
    dist_left = abs(x - layout.min_x)
    dist_right = abs(x - layout.max_x)

    min_dist = min(dist_top, dist_bottom, dist_left, dist_right)
    tol = layout.edge_tolerance

    if min_dist == dist_top and dist_top < tol:
        side = 'top'
    elif min_dist == dist_bottom and dist_bottom < tol:
        side = 'bottom'
    elif min_dist == dist_left and dist_left < tol:
        side = 'left'
    elif min_dist == dist_right and dist_right < tol:
        side = 'right'
    else:
        side = 'center'

    # Escape along the pad's long axis, signed to point away from package center.
    # Interior ('center') pads get the SAME axis (issue #410): they have no free
    # surface edge, but the underpad via-drop escapes along the pad's own lead
    # axis. A pad exactly AT the package center (classic EP) has a zero outward
    # vector, so the `< 0` test below keeps the positive long-axis direction --
    # a deterministic fallback.
    ax, ay = _pad_long_axis_global(pad)
    if side != 'center' and abs(pad.size_x - pad.size_y) < 1e-6:
        # (a square pad: of its two axes the one that stands on the edge)
        nx, ny = local_to_global(0.0, 0.0, layout.fp_rotation,
                                 *((1.0, 0.0) if side in ('left', 'right') else (0.0, 1.0)))
        if abs(ax * nx + ay * ny) < abs(-ay * nx + ax * ny) - 1e-6:
            ax, ay = -ay, ax
    out_x = pad.global_x - layout.center_global_x
    out_y = pad.global_y - layout.center_global_y
    if ax * out_x + ay * out_y < 0:
        ax, ay = -ax, -ay

    pad_width = _pad_extent_along(pad, ax, ay)            # extent along escape
    pad_length = _pad_extent_along(pad, -ay, ax)          # extent along edge

    return PadInfo(
        pad=pad,
        side=side,
        escape_direction=(ax, ay),
        pad_length=pad_length,
        pad_width=pad_width
    )
