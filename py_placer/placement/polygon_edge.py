"""Exact pad clearances on simple straight Edge.Cuts contours (#2198)."""
import math
import re

from shapely.geometry import LineString, MultiPoint, Point, Polygon
from shapely.ops import linemerge, nearest_points


def line_outline(text, segments):
    """Only certify complete, closed linework. Never accept tessellated arcs.

    Match every source layer declaration to a board line, rectangle or polygon.
    Reject open ends, branches, duplicated edges, intersections, separate
    boards and nested islands. No snapping, healing or implicit closure.
    """
    from collections import Counter
    from kicad_parser import _GR_ELEMENT_GAP, _block_end

    layer = r'\(layer\s+"Edge\.Cuts"\s*\)'
    items = list(re.finditer(r'\(gr_(line|rect|poly)\s+' + _GR_ELEMENT_GAP + layer, text))
    # KiCad also accepts unquoted layer names. If the segment reader
    # missed such an edge we cannot certify the remaining subset.
    all_edges = r'\(layer\s+(?:"Edge\.Cuts"|Edge\.Cuts)\s*\)'
    if not items or len(items) != len(re.findall(all_edges, text)):
        return None
    count = 0
    for item in items:
        if item[1] == 'line':
            count += 1
            continue
        block = text[item.start():_block_end(text, item.start())]
        if re.search(r'\((arc|radius)\s', block):
            return None
        count += 4 if item[1] == 'rect' else len(re.findall(r'\(xy\s', block))
    if count != len(segments):
        return None
    degree = Counter(p for seg in segments for p in seg)
    if any(n != 2 for n in degree.values()):
        return None
    merged = linemerge(segments)
    rings = [merged] if merged.geom_type == 'LineString' else list(merged.geoms)
    if not all(r.is_ring for r in rings):
        return None
    rings.sort(key=lambda r: Polygon(r).area, reverse=True)
    outline = Polygon(rings[0], rings[1:])
    if not outline.is_valid or outline.is_empty:
        return None
    return outline


def _pad_core(pad):
    """Rectangle, segment or point swept by the pad's corner radius."""
    x, y = pad.global_x, pad.global_y
    hx, hy = pad.size_x / 2, pad.size_y / 2
    radius = 0.0
    if pad.shape in ('oval', 'circle'):
        radius = min(hx, hy)
    elif pad.shape == 'roundrect':
        radius = min(hx, hy) * 2 * pad.roundrect_rratio
    # The parser swaps the dimensions near 90 degrees. Preserve the small
    # residual rotation too, with KiCad angles negated in board coordinates.
    tilt = pad.rect_rotation or -(((pad.rotation or 0.0) + 45) % 90 - 45)
    c, s = math.cos(math.radians(tilt)), math.sin(math.radians(tilt))
    a, b = hx - radius, hy - radius
    return MultiPoint([(x + c*u - s*v, y + s*u + c*v)
                       for u in (-a, a) for v in (-b, b)]).convex_hull, radius


def pad_gap(outline, pad):
    """Distance to the nearest finite boundary, including hole boundaries.

    A core outside or crossing the board has no inside clearance. Refuse
    certification in that case, even with a zero required clearance.
    """
    if pad.shape == 'roundrect' and not 0 <= pad.roundrect_rratio <= 0.5:
        return None, ''
    core, radius = _pad_core(pad)
    if not outline.covers(core):
        return None, ''
    boundary = outline.boundary
    _, near = nearest_points(core, boundary)
    return core.distance(boundary) - radius, f'Edge.Cuts ({near.x:.6f}, {near.y:.6f})'


def drills_clear(outline, footprints, clearance):
    """Before dismissing an extent hit, check round, slotted and offset
    holes at the same margin as the coarse extent, including NPTH."""
    from kicad_parser import pad_drill_capsule
    for fp in footprints.values():
        for pad in fp.pads:
            if not getattr(pad, 'drill', 0):
                continue
            a, b, radius = pad_drill_capsule(pad)
            core = Point(a) if a == b else LineString([a, b])
            if not outline.covers(core) or core.distance(outline.boundary) < radius + clearance:
                return False
    return True
