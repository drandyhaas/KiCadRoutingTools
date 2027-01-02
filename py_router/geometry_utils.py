"""
Shared geometry utility functions for PCB routing.

This module consolidates geometry calculations used across multiple modules:
- Point-to-segment distance
- Segment-to-segment distance
- Segment intersection detection
- Closest point calculations
- Union-Find data structure for connectivity
- Path simplification (removing collinear points)
"""
from __future__ import annotations

import math
import re
from typing import Tuple, Optional, Dict, List, Any, TYPE_CHECKING


class UnionFind:
    """
    Union-Find (Disjoint Set Union) data structure with path compression and rank optimization.

    Used for efficiently tracking connected components in graphs.
    Supports arbitrary hashable keys.

    Example:
        uf = UnionFind()
        uf.union('a', 'b')
        uf.union('b', 'c')
        assert uf.find('a') == uf.find('c')  # a and c are connected
    """

    __slots__ = ('_index', '_keys', '_parent', '_rank')

    def __init__(self) -> None:
        # Keys are interned to dense int ids; parent/rank are flat int lists.
        # Root selection matches the classic dict implementation exactly
        # (same union-by-rank, same first-argument tie-break), so callers see
        # identical representatives.
        self._index: Dict[Any, int] = {}
        self._keys: List[Any] = []
        self._parent: List[int] = []
        self._rank: List[int] = []

    def find(self, x: Any) -> Any:
        """
        Find the root representative of the set containing x.

        Uses path compression for O(α(n)) amortized time complexity.
        Creates a new singleton set if x is not yet tracked.
        """
        i = self._index.get(x)
        if i is None:
            keys = self._keys
            self._index[x] = i = len(keys)
            keys.append(x)
            self._parent.append(i)
            self._rank.append(0)
            return x
        parent = self._parent
        root = i
        while parent[root] != root:
            root = parent[root]
        while parent[i] != root:  # Path compression
            parent[i], i = root, parent[i]
        return self._keys[root]

    def _root_id(self, x: Any) -> int:
        i = self._index.get(x)
        if i is None:
            keys = self._keys
            self._index[x] = i = len(keys)
            keys.append(x)
            self._parent.append(i)
            self._rank.append(0)
            return i
        parent = self._parent
        root = i
        while parent[root] != root:
            root = parent[root]
        while parent[i] != root:  # Path compression
            parent[i], i = root, parent[i]
        return root

    def union(self, x: Any, y: Any) -> None:
        """
        Merge the sets containing x and y.

        Uses union by rank for O(α(n)) amortized time complexity.
        """
        index = self._index
        keys = self._keys
        parent = self._parent
        i = index.get(x)
        if i is None:
            index[x] = i = len(keys)
            keys.append(x)
            parent.append(i)
            self._rank.append(0)
            px = i
        else:
            px = i
            while parent[px] != px:
                px = parent[px]
            while parent[i] != px:  # Path compression
                parent[i], i = px, parent[i]
        j = index.get(y)
        if j is None:
            index[y] = j = len(keys)
            keys.append(y)
            parent.append(j)
            self._rank.append(0)
            py = j
        else:
            py = j
            while parent[py] != py:
                py = parent[py]
            while parent[j] != py:  # Path compression
                parent[j], j = py, parent[j]
        if px == py:
            return  # Already in same set
        rank = self._rank
        # Union by rank - attach smaller tree under larger tree
        if rank[px] < rank[py]:
            px, py = py, px
        self._parent[py] = px
        if rank[px] == rank[py]:
            rank[px] += 1

    def connected(self, x: Any, y: Any) -> bool:
        """Check if x and y are in the same set."""
        return self._root_id(x) == self._root_id(y)


def point_to_segment_distance(px: float, py: float,
                               x1: float, y1: float,
                               x2: float, y2: float) -> float:
    """
    Calculate minimum distance from point (px, py) to segment (x1,y1)-(x2,y2).

    Projects the point onto the line defined by the segment, clamps to segment
    bounds, and returns the Euclidean distance to that closest point.
    """
    dx = x2 - x1
    dy = y2 - y1
    length_sq = dx * dx + dy * dy

    if length_sq < 1e-10:
        # Segment is effectively a point
        return math.sqrt((px - x1)**2 + (py - y1)**2)

    # Project point onto line, clamped to segment [0, 1] (`max(0, min(1, t))`
    # spelled as comparisons: the same values, NaN included, without two
    # builtin calls on a function called millions of times per board).
    t = ((px - x1) * dx + (py - y1) * dy) / length_sq
    t = t if t < 1 else 1
    t = t if t > 0 else 0
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy

    return math.sqrt((px - proj_x)**2 + (py - proj_y)**2)


def point_to_segment_dist_sq(px: float, py: float,
                             x1: float, y1: float,
                             x2: float, y2: float) -> float:
    """Squared distance from point (px, py) to segment (x1,y1)-(x2,y2).

    The one guarded squared-distance kernel: like point_to_segment_distance but
    returns the square (skips the sqrt). Degenerate segments are guarded on
    length_sq < 1e-10 rather than an exact dx==dy==0 test, so a sub-10nm segment
    can never divide by a denormal-tiny length and blow t up to +/-inf.
    """
    dx = x2 - x1
    dy = y2 - y1
    length_sq = dx * dx + dy * dy

    if length_sq < 1e-10:
        # Segment is effectively a point
        return (px - x1) ** 2 + (py - y1) ** 2

    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / length_sq))
    cx = x1 + t * dx
    cy = y1 + t * dy
    return (px - cx) ** 2 + (py - cy) ** 2


def point_to_segment_distance_seg(px: float, py: float, seg: "Segment") -> float:
    """Convenience wrapper taking a Segment object."""
    return point_to_segment_distance(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y)


def closest_point_on_segment(px: float, py: float,
                              x1: float, y1: float,
                              x2: float, y2: float) -> Tuple[float, float]:
    """
    Find the closest point on segment (x1,y1)-(x2,y2) to point (px, py).

    Returns the (x, y) coordinates of the closest point on the segment.
    """
    dx = x2 - x1
    dy = y2 - y1
    length_sq = dx * dx + dy * dy

    if length_sq < 1e-10:
        return x1, y1

    t = max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / length_sq))
    return x1 + t * dx, y1 + t * dy


def ccw(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> bool:
    """
    Check if three points are in counter-clockwise order.

    Used by segment intersection algorithms.
    """
    return (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)


def segments_intersect(seg1_x1: float, seg1_y1: float, seg1_x2: float, seg1_y2: float,
                       seg2_x1: float, seg2_y1: float, seg2_x2: float, seg2_y2: float) -> bool:
    """
    Check if two line segments intersect (cross each other).

    Uses the CCW (counter-clockwise) orientation test. Returns True only for
    proper intersection, not endpoint touching.
    """
    return (ccw(seg1_x1, seg1_y1, seg2_x1, seg2_y1, seg2_x2, seg2_y2) !=
            ccw(seg1_x2, seg1_y2, seg2_x1, seg2_y1, seg2_x2, seg2_y2) and
            ccw(seg1_x1, seg1_y1, seg1_x2, seg1_y2, seg2_x1, seg2_y1) !=
            ccw(seg1_x1, seg1_y1, seg1_x2, seg1_y2, seg2_x2, seg2_y2))


def segments_intersect_tuple(p1: Tuple[float, float], p2: Tuple[float, float],
                              p3: Tuple[float, float], p4: Tuple[float, float]) -> bool:
    """
    Check if segment (p1->p2) intersects segment (p3->p4).

    Convenience wrapper taking tuple endpoints.
    """
    return segments_intersect(p1[0], p1[1], p2[0], p2[1], p3[0], p3[1], p4[0], p4[1])


def segments_intersect_2d(seg1_start: Tuple[float, float], seg1_end: Tuple[float, float],
                          seg2_start: Tuple[float, float], seg2_end: Tuple[float, float],
                          tolerance: float = 0.001) -> bool:
    """
    Check if two 2D line segments intersect, with tolerance for collinear cases.

    Uses cross product method. Handles collinear/touching cases with tolerance.

    Args:
        seg1_start, seg1_end: Endpoints of first segment
        seg2_start, seg2_end: Endpoints of second segment
        tolerance: Numerical tolerance for collinear/touching cases
    """
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def on_segment(a, b, c):
        return (min(a[0], b[0]) - tolerance <= c[0] <= max(a[0], b[0]) + tolerance and
                min(a[1], b[1]) - tolerance <= c[1] <= max(a[1], b[1]) + tolerance)

    d1 = cross(seg2_start, seg2_end, seg1_start)
    d2 = cross(seg2_start, seg2_end, seg1_end)
    d3 = cross(seg1_start, seg1_end, seg2_start)
    d4 = cross(seg1_start, seg1_end, seg2_end)

    # Standard intersection: segments cross each other
    if ((d1 > tolerance and d2 < -tolerance) or (d1 < -tolerance and d2 > tolerance)) and \
       ((d3 > tolerance and d4 < -tolerance) or (d3 < -tolerance and d4 > tolerance)):
        return True

    # Collinear cases
    if abs(d1) <= tolerance and on_segment(seg2_start, seg2_end, seg1_start):
        return True
    if abs(d2) <= tolerance and on_segment(seg2_start, seg2_end, seg1_end):
        return True
    if abs(d3) <= tolerance and on_segment(seg1_start, seg1_end, seg2_start):
        return True
    if abs(d4) <= tolerance and on_segment(seg1_start, seg1_end, seg2_end):
        return True

    return False


def segment_to_segment_distance(seg1_x1: float, seg1_y1: float, seg1_x2: float, seg1_y2: float,
                                 seg2_x1: float, seg2_y1: float, seg2_x2: float, seg2_y2: float) -> float:
    """
    Calculate minimum distance between two line segments.

    First checks if segments intersect (distance 0), then checks all
    endpoint-to-segment distances and returns the minimum.
    """
    # If segments intersect, distance is 0
    if segments_intersect(seg1_x1, seg1_y1, seg1_x2, seg1_y2,
                          seg2_x1, seg2_y1, seg2_x2, seg2_y2):
        return 0.0

    # Check distance from each endpoint to the other segment
    d1 = point_to_segment_distance(seg1_x1, seg1_y1, seg2_x1, seg2_y1, seg2_x2, seg2_y2)
    d2 = point_to_segment_distance(seg1_x2, seg1_y2, seg2_x1, seg2_y1, seg2_x2, seg2_y2)
    d3 = point_to_segment_distance(seg2_x1, seg2_y1, seg1_x1, seg1_y1, seg1_x2, seg1_y2)
    d4 = point_to_segment_distance(seg2_x2, seg2_y2, seg1_x1, seg1_y1, seg1_x2, seg1_y2)

    return min(d1, d2, d3, d4)


def segment_to_segment_distance_seg(seg1: "Segment", seg2: "Segment") -> float:
    """Calculate minimum distance between two Segment objects."""
    return segment_to_segment_distance(
        seg1.start_x, seg1.start_y, seg1.end_x, seg1.end_y,
        seg2.start_x, seg2.start_y, seg2.end_x, seg2.end_y
    )


def segment_to_segment_closest_points(seg1: "Segment", seg2: "Segment") -> Tuple[float, Tuple[float, float], Tuple[float, float]]:
    """
    Find closest point pair between two segments.

    Returns (distance, point_on_seg1, point_on_seg2).
    """
    candidates = []

    # seg1 endpoints to seg2
    p1 = closest_point_on_segment(seg1.start_x, seg1.start_y,
                                   seg2.start_x, seg2.start_y, seg2.end_x, seg2.end_y)
    d1 = math.sqrt((seg1.start_x - p1[0])**2 + (seg1.start_y - p1[1])**2)
    candidates.append((d1, (seg1.start_x, seg1.start_y), p1))

    p2 = closest_point_on_segment(seg1.end_x, seg1.end_y,
                                   seg2.start_x, seg2.start_y, seg2.end_x, seg2.end_y)
    d2 = math.sqrt((seg1.end_x - p2[0])**2 + (seg1.end_y - p2[1])**2)
    candidates.append((d2, (seg1.end_x, seg1.end_y), p2))

    # seg2 endpoints to seg1
    p3 = closest_point_on_segment(seg2.start_x, seg2.start_y,
                                   seg1.start_x, seg1.start_y, seg1.end_x, seg1.end_y)
    d3 = math.sqrt((seg2.start_x - p3[0])**2 + (seg2.start_y - p3[1])**2)
    candidates.append((d3, p3, (seg2.start_x, seg2.start_y)))

    p4 = closest_point_on_segment(seg2.end_x, seg2.end_y,
                                   seg1.start_x, seg1.start_y, seg1.end_x, seg1.end_y)
    d4 = math.sqrt((seg2.end_x - p4[0])**2 + (seg2.end_y - p4[1])**2)
    candidates.append((d4, p4, (seg2.end_x, seg2.end_y)))

    return min(candidates, key=lambda x: x[0])


def off_eight_directions(dx: float, dy: float) -> float:
    """How far (mm) the end of a track that runs DX, DY stands beside the
    nearest of the eight directions a track runs in, 0, 45, 90 degrees and
    on: 0.0 for a track on one of them."""
    ax, ay = abs(dx), abs(dy)
    return min(ax, ay, abs(ax - ay) / math.sqrt(2.0))


def odd_angle_tracks(pcb_data, longer_than: float, aside: float = 0.005, before=None) -> list:
    """The tracks of PCB_DATA at no multiple of 45 degrees, [(length, how far
    beside its direction its end stands, segment)], the longest first.

    LONGER_THAN (mm) is the step of the grid they are laid on: the router's
    moves run in the eight directions, and the one piece that need not is the
    last bit between the grid and the middle of a pad that stands off it, which
    is shorter than a step. ASIDE is what rounding a coordinate leaves. Drawn
    shapes (`segment.graphic`) are no tracks, and a track that lies as it does
    in BEFORE, the board a run was given, is its author's."""
    def lies(s):
        return s.layer, *sorted(((round(s.start_x, 4), round(s.start_y, 4)),
                                 (round(s.end_x, 4), round(s.end_y, 4))))
    theirs = {lies(s) for s in before.segments} if before is not None else ()
    out = []
    for s in pcb_data.segments:
        if getattr(s, 'graphic', False):
            continue
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        length = math.hypot(dx, dy)
        if length <= longer_than + 1e-6:
            continue
        off = off_eight_directions(dx, dy)
        if off > aside and not (theirs and lies(s) in theirs):
            out.append((length, off, s))
    out.sort(key=lambda t: (-t[0], t[2].layer, t[2].start_x, t[2].start_y))
    return out


def outside_reach(seg, at, reach: float, step: float = 0.1) -> list:
    """[(x0, y0, x1, y1)]: what is left of the track SEG farther than REACH from
    every one of the points AT, its two ends where it comes no nearer. Cut by
    whole steps (mm on the longer axis) from its start, so that what is left
    runs at the track's own angle; a bit no longer than a step is not kept."""
    dx, dy = seg.end_x - seg.start_x, seg.end_y - seg.start_y
    long_ = max(abs(dx), abs(dy))
    n = int(long_ / step + 1e-6)
    pts = [(seg.start_x + dx * step * k / long_, seg.start_y + dy * step * k / long_) for k in range(n + 1)] if n else [
        (seg.start_x, seg.start_y)]
    if n * step < long_ - 1e-6 or not n:
        pts.append((seg.end_x, seg.end_y))
    else:
        pts[-1] = (seg.end_x, seg.end_y)
    out, run = [], []
    for p in [*pts, None]:
        if p is not None and all(math.dist(p, q) >= reach for q in at):
            run.append(p)
            continue
        if len(run) > 2 or len(run) == len(pts):
            out.append(tuple(round(v, 6) for v in (*run[0], *run[-1])))
        run = []
    return out


def stretch(at, segments, vias, reach: float = None):
    """([a track], [a via], [[what is left of that track]]): THE STRETCH OF THAT
    COPPER WITHIN REACH of the points AT (None: what a differential pair gives
    way with, routing_defaults.GIVE_WAY_REACH), its tracks cut where they come
    out of it. What is left of one are tracks of their own, without its uuid."""
    from dataclasses import replace
    from routing_defaults import GIVE_WAY_REACH
    reach = GIVE_WAY_REACH if reach is None else reach
    left = [(s, outside_reach(s, at, reach)) for s in segments]
    cut = [(s, its) for s, its in left if its != [(s.start_x, s.start_y, s.end_x, s.end_y)]]
    return ([s for s, _its in cut], [v for v in vias if any(math.dist((v.x, v.y), q) < reach for q in at)],
            [[replace(s, start_x=x0, start_y=y0, end_x=x1, end_y=y1, uuid='', start_x_str='', start_y_str='',
                      end_x_str='', end_y_str='') for x0, y0, x1, y1 in its] for s, its in cut])


def simplify_path(path):
    """
    Simplify a path by removing intermediate points on straight lines.
    Only keeps corner points and endpoints.

    Args:
        path: List of (gx, gy, layer) grid coordinates

    Returns:
        Simplified path with collinear points removed
    """
    if len(path) <= 2:
        return list(path)

    result = [path[0]]

    for i in range(1, len(path) - 1):
        prev = path[i - 1]
        curr = path[i]
        next_pt = path[i + 1]

        # Keep if layer changes
        if prev[2] != curr[2] or curr[2] != next_pt[2]:
            result.append(curr)
            continue

        # Direction vectors
        dx1 = curr[0] - prev[0]
        dy1 = curr[1] - prev[1]
        dx2 = next_pt[0] - curr[0]
        dy2 = next_pt[1] - curr[1]

        # Normalize (handle zero case)
        len1 = math.sqrt(dx1*dx1 + dy1*dy1) or 1
        len2 = math.sqrt(dx2*dx2 + dy2*dy2) or 1

        # Check if directions are the same (collinear)
        ndx1, ndy1 = dx1/len1, dy1/len1
        ndx2, ndy2 = dx2/len2, dy2/len2

        # Not collinear if directions differ (keep this corner point)
        if abs(ndx1 - ndx2) > 0.01 or abs(ndy1 - ndy2) > 0.01:
            result.append(curr)

    result.append(path[-1])
    return result


# ---------------------------------------------------------------------------
# Overlap thickness (#1094), shared since #1111
# ---------------------------------------------------------------------------
# Moved here VERBATIM from placement/legality.py so check_pads (#1111) measures
# a custom pad's copper overlap with the ruler the placement graders use --
# calling it, not mirroring it -- without the router importing placement.
# legality keeps `overlap_thickness` as a thin wrapper over this one.

#: The area (mm2) below which a polygon part is a sliver, not a region:
#: placement.legality's `EPS`, which the moved code compared against.
AREA_EPS_MM2 = 1e-6


#: The precision (mm) `overlap_thickness` measures a non-rectangular region
#: to: the last decimal `depth_mm` is rounded to. A rectangle is exact.
THICKNESS_TOL_MM = 1e-4


def _areal_parts(geom):
    """The Polygon parts of any geometry: an intersection can be a Polygon, a
    MultiPolygon, or a collection that also carries lines and points."""
    if geom is None or geom.is_empty:
        return []
    if geom.geom_type == 'Polygon':
        return [geom] if geom.area > AREA_EPS_MM2 else []
    out = []
    for g in getattr(geom, 'geoms', ()):
        out.extend(_areal_parts(g))
    return out


#: Public name for the placement graders (#1123, via
#: `check_pads.custom_pad_copper`); the body stays where #1111 anchored it.
areal_parts = _areal_parts


def _inscribed_radius(poly) -> float:
    """Radius of the largest circle inside `poly`, to `THICKNESS_TOL_MM`.
    shapely 2.1 has `maximum_inscribed_circle`; before it, `polylabel` finds
    the same centre (the pole of inaccessibility)."""
    import shapely
    mic = getattr(shapely, 'maximum_inscribed_circle', None)
    if mic is not None:
        return float(mic(poly, tolerance=THICKNESS_TOL_MM).length)
    from shapely.ops import polylabel
    return float(poly.boundary.distance(
        polylabel(poly, tolerance=THICKNESS_TOL_MM)))


def overlap_thickness(geom) -> float:
    """How thick an overlap region is, in mm: twice the radius of the largest
    circle it contains, over its thickest part.

    For a rectangle that is its shorter side -- the rect channel's
    `min(dx, dy)` -- and a rectangular region is measured exactly so, with
    no search. The shorter side of the region's minimum ROTATED rectangle,
    which this replaced, spans the whole region instead of its thickness: a
    part tucked into a stepped courtyard's corner notch, grazing both arms
    0.2 mm deep, read 2.2 mm and tripped the 0.3 mm blocking floor, and two
    disjoint slivers read as one region as wide as the gap between them.
    """
    best = 0.0
    for p in _areal_parts(geom):
        mrr = p.minimum_rotated_rectangle
        cs = list(mrr.exterior.coords) if hasattr(mrr, 'exterior') else []
        if len(cs) < 4:
            continue
        short = min(math.hypot(cs[1][0] - cs[0][0], cs[1][1] - cs[0][1]),
                    math.hypot(cs[2][0] - cs[1][0], cs[2][1] - cs[1][1]))
        if abs(mrr.area - p.area) <= 1e-9 * max(1.0, mrr.area):
            best = max(best, short)            # the region IS a rectangle
        else:
            best = max(best, min(short, 2.0 * _inscribed_radius(p)))
    return best


# KiCad via types whose copper covers only part of the stack (Via.via_type).
PARTIAL_VIA_TYPES = frozenset(('blind', 'buried', 'micro'))


def _copper_order(name: str) -> int:
    """Stack position of a copper layer: F.Cu 0, InN.Cu N, B.Cu last."""
    if name == "F.Cu":
        return 0
    if name == "B.Cu":
        return 10_000
    m = re.fullmatch(r"In(\d+)\.Cu", name)
    return int(m.group(1)) if m else -1


def _via_field(via, name: str, default=None):
    """A Via attribute, or the same key of a via dict (the writers' shape)."""
    if isinstance(via, dict):
        return via.get(name, default)
    return getattr(via, name, default)


def via_on_layer(via, layer_name: str) -> bool:
    """True when the via has copper on `layer_name`.

    Only a via KiCad types blind, buried or micro (`Via.via_type`) covers part
    of the stack: the layers between its two end layers in stack order. Any
    other via is a through via, on every copper layer whatever its layer pair
    says -- KiCad loads an untyped `(via ... (layers "F.Cu" "In1.Cu"))` as a
    through via, and this repo's writer emits exactly that. A layer name that
    is not F.Cu / InN.Cu / B.Cu counts as on (the conservative answer)."""
    if _via_field(via, "via_type", "through") not in PARTIAL_VIA_TYPES:
        return True
    layers = _via_field(via, "layers")
    if not layers or len(layers) < 2:
        return True
    a, b = sorted((_copper_order(layers[0]), _copper_order(layers[-1])))
    o = _copper_order(layer_name)
    if a < 0 or o < 0:
        return True
    return a <= o <= b


def via_span_layer_indices(via, routing_layers, num_layers: int):
    """Routing-layer indices a via's copper occupies.

    A through via occupies every routing layer. A blind/buried/micro via
    occupies only the layers between its two end layers in stack order: an
    F.Cu->In1.Cu microvia leaves In2..B.Cu free for tracks (via-in-pad GND
    microvias freed nothing while every via was rasterized on all layers).
    Layers are matched by NAME through `via_on_layer`, never by index: a
    full-stack run's config.layers is not in stack order (`--layers F.Cu
    In2.Cu B.Cu` appends In1/In3/In4 after B.Cu). Without a name for every map
    layer the answer is every layer, so a board whose vias are all through
    vias rasterizes exactly as before.
    """
    if (_via_field(via, "via_type", "through") not in PARTIAL_VIA_TYPES
            or not routing_layers or len(routing_layers) < num_layers):
        return range(num_layers)
    return [i for i, name in enumerate(list(routing_layers)[:num_layers])
            if via_on_layer(via, name)]


def via_copper_layers(via, copper_layers):
    """The layers of `copper_layers` (in that order) a via has copper on: all
    of them for a through via, whatever pair it carries, and the run between
    its end layers for one KiCad types blind/buried/micro. Accepts a Via or a
    via dict. This is what every consumer that asks "which layers does this
    via join" should read -- a via's stored pair is NOT its span (found
    reviewing #1268: an untyped via is through to KiCad, and a typed one also
    joins the layers BETWEEN its ends)."""
    return [layer for layer in copper_layers if via_on_layer(via, layer)]


def via_end_layers(via):
    """(top, bottom) of a via's copper: ('F.Cu', 'B.Cu') for a through via,
    whatever pair it carries, and its own two end layers for one KiCad types
    blind/buried/micro. What a barrel-length measurement spans."""
    layers = _via_field(via, "layers") or []
    if (_via_field(via, "via_type", "through") in PARTIAL_VIA_TYPES
            and len(layers) >= 2):
        return layers[0], layers[-1]
    return "F.Cu", "B.Cu"


# A PAD'S COPPER, for every step that asks where it is: as check_drc grades it, a round corner round, a custom pad its polygons, a tilted one tilted. (Here and not in
# check_drc, whose imports a process that only reads a board would hold on to: autoroute's own, through the whole chain.)

def pad_corner_radius(pad) -> float:
    """The corner radius of a pad's copper: half the short side for a circle or oval (a stadium), `roundrect_rratio` times the short side for a
    roundrect, 0 for every other shape."""
    if pad.shape in ('circle', 'oval'):
        return min(pad.size_x, pad.size_y) / 2
    if pad.shape == 'roundrect':
        return (getattr(pad, 'roundrect_rratio', 0.0) or 0.0) * min(pad.size_x, pad.size_y)
    return 0.0


def pad_copper_core(pad):
    """A pad's copper as ``(polygons, radius)``: every point within `radius`
    of the polygons. A rect/roundrect/circle/oval pad is its inner (rotated)
    rectangle -- a point for a circle, a segment for a stadium -- grown by its
    corner radius, the shape point_to_pad_distance measures; a custom pad is
    its real polygons with radius 0."""
    pad_polys = getattr(pad, 'polygons', None)
    if pad_polys:
        return [p for p in pad_polys if p], 0.0
    hx, hy = pad.size_x / 2, pad.size_y / 2
    r = min(pad_corner_radius(pad), hx, hy)
    ix, iy = hx - r, hy - r
    local = ((-ix, -iy), (ix, -iy), (ix, iy), (-ix, iy))
    cx, cy = pad.global_x, pad.global_y
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        c, s = math.cos(rad), math.sin(rad)
        return [[(cx + lx * c - ly * s, cy + lx * s + ly * c)
                 for lx, ly in local]], r
    return [[(cx + lx, cy + ly) for lx, ly in local]], r


def pad_copper_geometry(pad):
    """(shape, radius) of a pad's copper (`pad_copper_core`): the copper is
    ``shape`` grown by ``radius``. (None, 0.0) for a pad with no shape."""
    from shapely.geometry import LineString, Point, Polygon
    from shapely.ops import unary_union
    from shapely.validation import make_valid
    polys, r = pad_copper_core(pad)
    parts = []
    for poly in polys:
        pts = list(dict.fromkeys((float(x), float(y)) for x, y in poly))
        if len(pts) == 1:
            parts.append(Point(pts[0]))
        elif len(pts) == 2 or Polygon(pts).convex_hull.area <= 1e-12:
            parts.append(LineString(pts))
        else:
            shape = Polygon(pts)
            # (a custom pad's outline may cross itself: all of it is copper, as KiCad fills it, and a union of such a shape fails)
            parts += [shape] if shape.is_valid else areal_parts(make_valid(shape))
    if not parts:
        return None, 0.0
    return (parts[0] if len(parts) == 1 else unary_union(parts)), r


def pad_copper(pad, grow=0.0, quad_segs=16):
    """A pad's copper as one shape, GROW mm wider all round, its arcs of QUAD_SEGS pieces a quarter (they lie inside the true ones). An NPTH has no copper: what is drawn of it is
    its opening in the mask, and that is what comes back"""
    from shapely.geometry import box
    g, r = pad_copper_geometry(pad)
    if g is None:
        g = box(pad.global_x - pad.size_x / 2.0, pad.global_y - pad.size_y / 2.0, pad.global_x + pad.size_x / 2.0, pad.global_y + pad.size_y / 2.0)
    return g.buffer(r + grow, quad_segs=quad_segs) if r + grow > 0 else g


def pad_in_eight(pad, grow=0.0):
    """The eight-sided shape round a pad's copper and all within GROW mm of it, its sides at 45 degrees to one another and turned with the pad: on its straight sides no wider,
    0.08 of the rounding at the corners. For the outline of a pour: drawn as round as the pads are, two pours cut out round a hundred pads each had 6,000 corners, and
    KiCad, which goes through them pair by pair, took 37 s for every fill. A pad with an outline of its own keeps it, its arcs in few pieces"""
    from shapely.geometry import Polygon
    polys, r = pad_copper_core(pad)
    if getattr(pad, 'polygons', None) or not polys:
        return pad_copper(pad, 1.01 * grow + 0.005, quad_segs=6).simplify(0.005)
    at = [math.radians((pad.rect_rotation or 0.0) + 45.0 * k) for k in range(9)]
    far = [max(x * math.cos(a) + y * math.sin(a) for x, y in polys[0]) + r + grow for a in at]
    return Polygon([((far[k] * math.sin(at[k + 1]) - far[k + 1] * math.sin(at[k])) * math.sqrt(2.0), (far[k + 1] * math.cos(at[k]) - far[k] * math.cos(at[k + 1])) * math.sqrt(2.0))
                    for k in range(8)])


# ...and as the rasters of the planes step take shapes, boxes, discs and capsules, a pad's copper and whatever lies beside it in its box.

def pad_copper_shape(pad):
    """A pad for a raster: ('disc', (x, y, r)) for a round one, else ('box', (x0, y0, x1, y1)) -- one with an outline of its own, a tilted one and one with round
    corners by the box round it: never less than its copper, sometimes several times as much. What needs the copper itself asks `pad_copper`. None for an NPTH, which has none"""
    if getattr(pad, 'pad_type', '') == 'np_thru_hole':
        return None
    hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
    rot = math.radians(getattr(pad, 'rect_rotation', 0.0) or 0.0)
    if rot:
        c, s = abs(math.cos(rot)), abs(math.sin(rot))
        hx, hy = hx * c + hy * s, hx * s + hy * c
    if getattr(pad, 'shape', '') == 'circle':
        return 'disc', (pad.global_x, pad.global_y, hx)
    return 'box', (pad.global_x - hx, pad.global_y - hy, pad.global_x + hx, pad.global_y + hy)


def grow_shape(kind, shp, d):
    """A 'box' (x0, y0, x1, y1), 'disc' (x, y, r) or 'capsule' (x1, y1, x2, y2, r) grown by d"""
    if kind == 'box':
        return kind, (shp[0] - d, shp[1] - d, shp[2] + d, shp[3] + d)
    if kind == 'disc':
        return kind, (shp[0], shp[1], shp[2] + d)
    return kind, shp[:4] + (shp[4] + d,)


def shape_geom(kind, shp):
    """The shape as a shapely geometry"""
    from shapely.geometry import LineString, Point, box
    if kind == 'box':
        return box(*shp)
    if kind == 'disc':
        return Point(shp[0], shp[1]).buffer(shp[2], 8)
    x1, y1, x2, y2, r = shp
    line = Point(x1, y1) if (abs(x2 - x1) + abs(y2 - y1)) < 1e-9 else LineString([(x1, y1), (x2, y2)])
    return line.buffer(r, 8)


class BoxIndex:
    """A uniform-cell index of axis-aligned boxes, each grown by `reach`.

    `near(box)` returns, in insertion order, the indices of every added box
    whose grown box overlaps `box` (and possibly a few more that only share a
    cell). Two items whose gap exceeds the grown box's reach are never
    returned, so a caller testing `dist < thr` with `thr <= reach + half size`
    (the half size already in the added box) loses no pair. A small slack
    keeps rounding at a cell edge on the returned side."""

    __slots__ = ('reach', 'cell', 'cells', 'n')

    def __init__(self, reach: float):
        self.reach = reach + 1e-6
        self.cell = max(1.0, 4.0 * reach)
        self.cells: Dict[Tuple[int, int], List[int]] = {}
        self.n = 0

    def add(self, x0: float, y0: float, x1: float, y1: float) -> None:
        r, c = self.reach, self.cell
        cells = self.cells
        idx = self.n
        for cx in range(int((x0 - r) // c), int((x1 + r) // c) + 1):
            for cy in range(int((y0 - r) // c), int((y1 + r) // c) + 1):
                lst = cells.get((cx, cy))
                if lst is None:
                    cells[(cx, cy)] = [idx]
                else:
                    lst.append(idx)
        self.n = idx + 1

    def near(self, x0: float, y0: float, x1: float, y1: float) -> List[int]:
        c, cells = self.cell, self.cells
        cx0, cx1 = int(x0 // c), int(x1 // c)
        cy0, cy1 = int(y0 // c), int(y1 // c)
        if cx0 == cx1 and cy0 == cy1:
            return cells.get((cx0, cy0), ())
        if (cx1 - cx0 + 1) * (cy1 - cy0 + 1) > max(self.n, 16):
            return range(self.n)        # (more cells than boxes: all of them, sooner)
        out = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                lst = cells.get((cx, cy))
                if lst:
                    out.update(lst)
        return sorted(out)

    def along(self, x1: float, y1: float, x2: float, y2: float, reach: float) -> Optional[List[int]]:
        """`near` the box round a segment, `reach` wider on every side; None where
        that box is so large that who holds the boxes as arrays asks them all at
        once sooner."""
        x0, x1, y0, y1 = min(x1, x2) - reach, max(x1, x2) + reach, min(y1, y2) - reach, max(y1, y2) + reach
        if ((x1 - x0) / self.cell + 1.0) * ((y1 - y0) / self.cell + 1.0) > 64.0:
            return None
        return self.near(x0, y0, x1, y1)


#: (mm) What ByPlace.near reaches farther than it is asked to: the tests of what it hands back take a micron or two for none
AROUND = 0.01


def copper_box(it):
    """(x0, y0, x1, y1) round the copper of a track, a via or a pad, a padstack's own on each layer and its hole with it. (A via that gives no size counts as 0.6 mm, as
    wherever it is asked.)"""
    if hasattr(it, 'start_x'):
        r = it.width / 2
        return min(it.start_x, it.end_x) - r, min(it.start_y, it.end_y) - r, max(it.start_x, it.end_x) + r, max(it.start_y, it.end_y) + r
    if hasattr(it, 'global_x'):
        from check_drc import _pad_reach_box
        own, boxes = getattr(it, 'layer_copper', None) or (), [_pad_reach_box(it)]
        if own or getattr(it, 'join_polygons', None):
            from kicad_parser import pad_on_layer
            boxes += (_pad_reach_box(pad_on_layer(it, layer, joins=True)) for layer in (None, *own))
        if getattr(it, 'drill', 0):
            from kicad_parser import pad_drill_capsule
            (ax, ay), (bx, by), r = pad_drill_capsule(it)
            boxes.append((min(ax, bx) - r, min(ay, by) - r, max(ax, bx) + r, max(ay, by) + r))
        if len(boxes) == 1:
            return boxes[0]
        x0, y0, x1, y1 = zip(*boxes)
        return min(x0), min(y0), max(x1), max(y1)
    r = (getattr(it, 'size', None) or 0.6) / 2
    return it.x - r, it.y - r, it.x + r, it.y + r


class ByPlace:
    """TRACKS, VIAS OR PADS BY PLACE, for whoever asks at one point after the other what of a net stands there: thousands of a ground net were gone through for every end of
    a track. near(r, point, ..) hands back, in the order they were put in, those whose copper comes within R mm of the box round the points, and a few more; whoever asks
    measures each as before, and finds the same. add, drop: for tracks that come and go meanwhile; `its`: those that are there now, in that order"""

    def __init__(self, its=()):
        self._index, self._its = BoxIndex(AROUND), []
        for it in its:
            self.add(it)

    def add(self, it):
        self._its.append(it)
        self._index.add(*copper_box(it))

    def drop(self, it):
        for k in self._index.near(*copper_box(it)):
            if self._its[k] is it:
                self._its[k] = None

    @property
    def its(self):
        return [it for it in self._its if it is not None]

    def near(self, r, *points):
        xs, ys = zip(*points)
        found = self._index.near(min(xs) - r, min(ys) - r, max(xs) + r, max(ys) + r)
        return [it for it in map(self._its.__getitem__, found) if it is not None]


def by_place(its):
    """ITS by place: as they are where whoever asks holds them so already (ByPlace), for a question asked of the same ones again and again"""
    return its if isinstance(its, ByPlace) else ByPlace(its or ())
