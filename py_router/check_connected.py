"""
Connectivity Checker - Verify that tracks form fully connected routes from source to target pads.
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'instrument'}

import sys
import os
import argparse
import math
import fnmatch
import re
from typing import List, Dict, Set, Tuple, Optional
from collections import Counter, defaultdict
from kicad_parser import (parse_kicad_pcb, Segment, Via, Pad, PCBData, Zone, pad_on_layer,
                          pad_drill_capsule)
from net_queries import expand_pad_layers


# Fragment blindness: in the strict-fragment view a track-to-track joint
# only counts when the copper overlaps by at least this depth. The grading
# epsilon (1e-6) credits quantization-level lenses KiCad's exact geometry
# rejects -- run 6's VCC3V3 graded 25/27 pads connected while KiCad saw 7
# islands. 0.05mm is the writer grid quantum / find_stub_free_ends pad-attach
# tolerance: an overlap that deep cannot be an FP round-trip phantom.
# Bounds: must stay < 0.15 (the pinned soft-joint lens,
# tests/test_component_multipoint.py) and > ~0.02 (COINCIDENCE_TOL).
STRICT_JOINT_OVERLAP = 0.05

# Zone layers already reported as not-a-copper-layer-of-this-board.
# check_net_connectivity runs once PER NET, so without this the same phantom
# layer would be announced fifty-odd times on one board.
_WARNED_PHANTOM_ZONE_LAYERS: Set[str] = set()


def point_in_polygon(x: float, y: float, polygon: List[Tuple[float, float]]) -> bool:
    """Check if a point (x, y) is inside a polygon using ray casting algorithm.

    Args:
        x, y: Point coordinates
        polygon: List of (x, y) vertices defining the polygon

    Returns:
        True if point is inside the polygon
    """
    n = len(polygon)
    if n < 3:
        return False

    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]

        # Check if ray from point crosses this edge
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
        j = i

    return inside


def points_in_polygon_mask(xs, ys, polygon):
    """Vectorized point_in_polygon over coordinate arrays -- the same even-odd
    ray cast, comparison for comparison (pure compares and one division, no
    pow), so the mask is byte-identical to the scalar per point. Sweep item 7
    (#625 follow-up): the zone-credit scan ran the scalar per net point per
    zone per connectivity check."""
    import numpy as np
    xs = np.asarray(xs, dtype=np.float64)
    ys = np.asarray(ys, dtype=np.float64)
    n = len(polygon)
    if n < 3 or not len(xs):
        return np.zeros(xs.shape, dtype=bool)
    P = np.asarray(polygon, dtype=np.float64)
    xi, yi = P[:, 0], P[:, 1]
    xj, yj = np.roll(P[:, 0], 1), np.roll(P[:, 1], 1)
    inside = np.zeros(xs.shape, dtype=bool)
    # Chunk the (points x vertices) broadcast to bound temporaries.
    _B = max(1, 4_000_000 // n)
    for s in range(0, len(xs), _B):
        px = xs[s:s + _B, None]
        py = ys[s:s + _B, None]
        cond = (yi[None, :] > py) != (yj[None, :] > py)
        with np.errstate(divide='ignore', invalid='ignore'):
            xint = (xj - xi)[None, :] * (py - yi[None, :]) / (yj - yi)[None, :] + xi[None, :]
            crossing = cond & (px < xint)
        inside[s:s + _B] = (np.count_nonzero(crossing, axis=1) & 1).astype(bool)
    return inside


def cells_in_polygon_mask(xs, ys, polygon):
    """points_in_polygon_mask of a raster's cells, at the columns `xs` (rising) and the rows `ys`: [row, column]. A
    row's cells have one y: an edge crosses the row at one x, by the same division, and turns every cell west of it
    over -- so each edge is asked once a row, not once a cell (a pour's outline of thousands of corners over a raster
    of a million cells was a minute of a bus step)."""
    import numpy as np
    xs, ys = np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64)
    n, w = len(polygon), len(xs)
    inside = np.zeros((len(ys), w), dtype=bool)
    if n < 3 or not inside.size:
        return inside
    P = np.asarray(polygon, dtype=np.float64)
    xi, yi = P[:, 0], P[:, 1]
    xj, yj = np.roll(xi, 1), np.roll(yi, 1)
    # Chunk the (rows x vertices) broadcast to bound temporaries.
    _B = max(1, 4_000_000 // max(n, w))
    for s in range(0, len(ys), _B):
        py = ys[s:s + _B]
        row, e = np.nonzero((yi > py[:, None]) != (yj > py[:, None]))
        xint = (xj - xi)[e] * (py[row] - yi[e]) / (yj - yi)[e] + xi[e]
        turned = np.bincount(row * (w + 1) + np.searchsorted(xs, xint), minlength=len(py) * (w + 1)).reshape(-1, w + 1)
        inside[s:s + _B] = turned[:, :0:-1].cumsum(axis=1)[:, ::-1] & 1
    return inside


def matches_any_pattern(name: str, patterns: List[str]) -> bool:
    """Check if a net name matches any of the given patterns (fnmatch style)."""
    for pattern in patterns:
        if fnmatch.fnmatchcase(name, pattern):
            return True
    return False


from geometry_utils import UnionFind


def points_match(x1: float, y1: float, x2: float, y2: float, tolerance: float = 0.02) -> bool:
    """Check if two points are within tolerance."""
    return abs(x1 - x2) < tolerance and abs(y1 - y2) < tolerance


def point_on_segment(px: float, py: float, x1: float, y1: float, x2: float, y2: float, tolerance: float = 0.02) -> bool:
    """Check if point (px, py) lies on the segment from (x1, y1) to (x2, y2) within tolerance.

    This detects T-junctions where a track endpoint meets another track mid-segment.
    """
    # Quick bounding box check first (with tolerance)
    min_x, max_x = (min(x1, x2) - tolerance, max(x1, x2) + tolerance)
    min_y, max_y = (min(y1, y2) - tolerance, max(y1, y2) + tolerance)
    if not (min_x <= px <= max_x and min_y <= py <= max_y):
        return False

    # Calculate distance from point to line segment
    # Vector from segment start to end
    dx = x2 - x1
    dy = y2 - y1

    # Handle degenerate case (zero-length segment)
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq < 1e-10:
        return points_match(px, py, x1, y1, tolerance)

    # Project point onto line, clamped to segment
    t = max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / seg_len_sq))

    # Closest point on segment
    closest_x = x1 + t * dx
    closest_y = y1 + t * dy

    # Check if point is within tolerance of the closest point on segment
    dist_sq = (px - closest_x) ** 2 + (py - closest_y) ** 2
    return dist_sq <= tolerance * tolerance


def _pad_bounding_radius(pad) -> float:
    """Radius of a circle guaranteed to contain the pad's copper (half the
    rect diagonal). Over-approximates on purpose: used only as a cheap
    spatial prefilter before the exact shape test below."""
    return math.hypot(pad.size_x, pad.size_y) / 2


def track_reaches_pad(seg, pad, tolerance: float = 0.02) -> bool:
    """Whether track `seg`'s copper overlaps `pad`'s real copper anywhere
    along it (layers are the caller's business) -- KiCad's answer, measured
    on pcbnew 9.0.6 and 10.0.3: a track crossing a 2 x 2 mm pad 0.7 mm off
    its centre, or overlapping its edge by 5 um, is connected; one exactly
    tangent to the edge, or passing a roundrect's rounded corner, is not.

    The overlap is exact (check_drc.segment_pad_gap on the pad's core
    polygon and corner radius), so a CUSTOM pad is its primitives, never the
    box the parser stores around its anchor (run 7: a 2.28 mm credit disc
    about that box's anchor sat in empty space and joined two islands of one
    net). Tangency is not contact: the reach is the track's half-width less
    1 nm, KiCad's grid -- the endpoint-in-pad rule's own margin, floored at
    `tolerance` the same way."""
    # The pad's copper on the TRACK's layer, and the copper KiCad's
    # connectivity joins through (kicad_parser.pad_on_layer): a per-layer
    # padstack's smaller layer, a custom pad's unfilled circle as its
    # centreline. The max-over-layers model is clearance's, not a joint's.
    pad = pad_on_layer(pad, getattr(seg, 'layer', None), joins=True)
    reach = max(seg.width / 2 - 1e-6, tolerance)
    from geometry_utils import point_to_segment_distance
    if point_to_segment_distance(pad.global_x, pad.global_y, seg.start_x, seg.start_y,
                                 seg.end_x, seg.end_y) > _pad_bounding_radius(pad) + reach:
        return False                        # cheap reject: nowhere near the pad
    from check_drc import segment_pad_gap
    return segment_pad_gap(seg.start_x, seg.start_y, seg.end_x, seg.end_y, pad) <= reach


#: #1157: two real pads are ONE terminal only where their copper meets, as
#: KiCad's connectivity has it. The 0.02-0.06 allowances the joins used to
#: take are endpoint-COINCIDENCE tolerances (#320) -- geometric intent -- and
#: asked a copper-reaches-copper question they joined two StickHub +5V pads
#: 15 um apart, so the multipoint router never planned the link KiCad
#: reports open. Point-like terminals (stubs) keep the caller's tolerance:
#: theirs IS a coincidence question.
PAD_JOIN_EPS = 1e-6

#: An end within 0.1 mm of a pad's centre is joined to the pad (the flat pad
#: tolerance), but only one that the thinnest track there is, 0.0762 mm, would
#: reach the pad's copper from. A net tie's pads are 0.127 mm across: a track's
#: end 0.098 / 0.076 mm beside the centre of one stood 0.01 mm off its copper,
#: was called joined, and KiCad found the net open.
NEAR_COPPER = 0.0762 / 2 - 1e-6


class _GraphicStroke:
    """A board-level copper graphic's stroke at its DRAWN width (#962), the
    width KiCad's connectivity collides it at. `Segment.width` gives a
    stroke-0 filled shape the fab track width, which would credit a track
    ending up to 0.15 mm outside the shape."""
    __slots__ = ('start_x', 'start_y', 'end_x', 'end_y', 'layer', 'width')

    def __init__(self, seg, width):
        self.start_x, self.start_y = seg.start_x, seg.start_y
        self.end_x, self.end_y = seg.end_x, seg.end_y
        self.layer, self.width = seg.layer, width


def conducting_stroke(seg):
    """The copper the connectivity graph joins through for segment `seg`, or
    None when it conducts nothing.

    A track conducts. So does a BOARD-level copper graphic (#337 `gr_*`, its
    `owner_ref` empty): measured on pcbnew 10.0.0 / kicad-cli 10.0.0, a
    net-tagged gr_line, gr_arc and the stroke of a gr_rect / gr_poly /
    gr_circle join every same-net pad, via and track they touch -- a track
    crossing the stroke mid-span included -- and a FILLED one joins across its
    whole interior (`check_net_connectivity` reads `graphic_ring` for that).
    An unfilled outline does not conduct through its empty middle. A
    footprint's own copper (#908, `owner_ref` set) is never a connectivity
    item: KiCad grades two pads joined only by their footprint's fp_line
    unconnected (and the line a short against them)."""
    if not getattr(seg, 'graphic', False):
        return seg
    if getattr(seg, 'owner_ref', ''):
        return None
    w = getattr(seg, 'drawn_width', None)
    if w is None or w == seg.width:
        return seg
    return _GraphicStroke(seg, w)


def _pad_is_point(p) -> bool:
    """A pad-like terminal with no outline (an _EndpointStub, or a pad with
    no shape or size): a point, not copper."""
    return not getattr(p, 'shape', None) or (p.size_x <= 0 and p.size_y <= 0)


def _pads_join(pi: Pad, pj: Pad, tolerance: float) -> bool:
    """Whether two same-net pads sharing a copper layer are one terminal: their
    copper touches (exact gap <= PAD_JOIN_EPS, #1157). A point-like terminal
    joins within `tolerance`, as before."""
    if _pad_is_point(pi) or _pad_is_point(pj):
        return _pads_copper_touch(pi, pj, tolerance)
    from check_drc import pad_copper_gap
    return pad_copper_gap(pi, pj) <= PAD_JOIN_EPS


def _pads_copper_touch(pi: Pad, pj: Pad, tolerance: float = 0.05) -> bool:
    """Shape-accurate test that two pads' copper physically touches/overlaps
    (edge-to-edge gap <= tolerance).

    The old sum-of-bounding-circle-radii test graded 1.5x0.7 rect pads at
    1.0 mm pitch (real edge gap 0.3 mm) as "connected", so a castellated
    module's spare power pads with NO copper on them at all passed the
    connectivity check — and the multipoint router, which trusts this
    checker's graph for its terminal grouping (#317), never routed them
    (issue #346). Cross-sample each pad's real perimeter against the other
    pad's exact distance function (rect/roundrect/circle/oval +
    rect_rotation + custom polygons), same geometry check_drc grades with.
    """
    from check_drc import point_to_pad_distance, _pad_perimeter_points

    # _EndpointStub terminals (and any pad-like without a shape/size) are
    # points, not outlines.
    _degenerate = _pad_is_point

    if _degenerate(pi) and _degenerate(pj):
        return math.hypot(pi.global_x - pj.global_x,
                          pi.global_y - pj.global_y) <= tolerance
    if _degenerate(pi):
        return point_to_pad_distance(pi.global_x, pi.global_y, pj) <= tolerance
    if _degenerate(pj):
        return point_to_pad_distance(pj.global_x, pj.global_y, pi) <= tolerance
    # Both directions: one pad fully inside the other still hits (the inner
    # pad's perimeter samples are inside the outer copper, distance 0).
    # Sweep item 5 (#625 follow-up): the broadcast proxy nominates candidate
    # samples (with a generous band around the tolerance, since its multiply
    # kernel rounds up to 1 ULP apart from the scalar's **2); the verdict on
    # each candidate is the scalar itself, so the boolean is byte-identical.
    # This feeds the multipoint router's terminal grouping (#317/#346), so
    # exactness matters here, not just speed.
    from check_drc import _pad_perimeter_array, _pad_dist_d2_proxy
    import numpy as np
    hi2 = (tolerance * (1 + 1e-9)) ** 2
    for a, b in ((pi, pj), (pj, pi)):
        xs, ys, pts = _pad_perimeter_array(a)
        if not len(xs):
            continue
        d2 = _pad_dist_d2_proxy(xs, ys, b)
        for i in np.nonzero(d2 <= hi2)[0]:
            if point_to_pad_distance(pts[i][0], pts[i][1], b) <= tolerance:
                return True
    return False


def _net_pads_connected_by_overlap(pads: List[Pad], copper_layers, tolerance: float = 0.05) -> bool:
    """True if every pad of the net touches the others through overlapping
    copper alone (no track needed). Real pads join only where their copper
    meets (_pads_join, #1157); `tolerance` reaches point-like terminals only.

    Castellated modules represent each pin as a through-hole pad plus an SMD
    pad at the same spot; such a net has pads but no segments yet is fully
    connected, so it must not be reported as unrouted (issue #92).
    """
    if len(pads) < 2:
        return True
    parent = list(range(len(pads)))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def shares_copper(pi, pj):
        if pi.drill > 0 or pj.drill > 0:
            return True  # through-hole spans all copper layers
        li = set(expand_pad_layers(pi.layers, copper_layers))
        lj = set(expand_pad_layers(pj.layers, copper_layers))
        return bool(li & lj)

    for i in range(len(pads)):
        for j in range(i + 1, len(pads)):
            pi, pj = pads[i], pads[j]
            if not shares_copper(pi, pj):
                continue
            # Cheap bounding-circle prefilter, then exact shape overlap —
            # the circle alone falsely joined adjacent edge pads (#346).
            reach = _pad_bounding_radius(pi) + _pad_bounding_radius(pj) + tolerance
            dx = pi.global_x - pj.global_x
            dy = pi.global_y - pj.global_y
            if dx * dx + dy * dy <= reach * reach and \
                    _pads_join(pi, pj, tolerance):
                parent[find(i)] = find(j)
    return len({find(i) for i in range(len(pads))}) == 1


def bare_pad_nets(pcb_data, exclude_net_ids=None,
                  include_partial: bool = True,
                  graded=None) -> Dict[int, List[Pad]]:
    """Pads that would enter a pour BARE: nets with >=2 pads and ZERO copper
    (all their pads), plus -- with ``include_partial`` -- the stranded pads of
    partially-routed zone-less nets (per check_net_connectivity's
    disconnected_pads). Hardened against the false positives
    run_connectivity_check already handles: overlap-connected pad stacks
    (castellated modules, issue #92), KiCad auto-named 'unconnected-*'
    no-connects, and multi-board outlines where no single outline holds two
    of the net's pads.

    Consumer (run-6 A5): the plane scripts' pour gate. A pad that enters the
    pour unconnected has its escape channel consumed by the tap-via carpet,
    which is not rippable copper -- measured on test-board run 6, five bare
    QFN rail pads (on PARTIALLY-routed rails) oscillated 6-9 oracle joins
    across five post-pour repair attempts and never closed.
    ``graded`` ({net_id: check_net_connectivity result}): grades the caller
    already holds of a zone-less net on this same copper -- its segments and
    vias in board order, its pads -- which a partial net's grade is read
    from instead of grading it again (with no zones the grade reads nothing
    else of the board).
    Returns {net_id: bare pads}.
    """
    exclude = set(exclude_net_ids or ())
    pads_by_net = pcb_data.pads_by_net
    segments_by_net: Dict[int, list] = {}
    for s in pcb_data.segments:
        segments_by_net.setdefault(s.net_id, []).append(s)
    vias_by_net: Dict[int, list] = {}
    for v in pcb_data.vias:
        vias_by_net.setdefault(v.net_id, []).append(v)
    zones_by_net: Dict[int, list] = {}
    for z in (getattr(pcb_data, 'zones', None) or []):
        if getattr(z, 'net_id', None) is not None:
            zones_by_net.setdefault(z.net_id, []).append(z)
    copper_layers = pcb_data.board_info.copper_layers or ['F.Cu', 'B.Cu']
    outlines = getattr(pcb_data.board_info, 'board_outlines', None) or []
    bare: Dict[int, List[Pad]] = {}
    for net_id, net_info in pcb_data.nets.items():
        if not net_info.name or net_id in exclude:
            continue
        pads = pads_by_net.get(net_id) or []
        if len(pads) < 2:
            continue
        if net_id in zones_by_net:
            continue        # zone-owning nets are the pour's own business
        if net_info.name.lower().startswith('unconnected-'):
            continue
        has_copper = net_id in segments_by_net or net_id in vias_by_net
        if not has_copper:
            if _net_pads_connected_by_overlap(pads, copper_layers):
                continue
            if len(outlines) > 1:
                counts: Dict[int, int] = {}
                for p in pads:
                    for i, poly in enumerate(outlines):
                        if point_in_polygon(p.global_x, p.global_y, poly):
                            counts[i] = counts.get(i, 0) + 1
                            break
                if not any(c >= 2 for c in counts.values()):
                    continue
            bare[net_id] = list(pads)
            continue
        if not include_partial:
            continue
        # Partially-routed net: its STRANDED pads are just as bare to the
        # pour (the run-6 case -- rails with copper elsewhere, five pads
        # never reached).
        res = (graded or {}).get(net_id)
        if res is None:
            try:
                res = check_net_connectivity(
                    net_id, segments_by_net.get(net_id, []),
                    vias_by_net.get(net_id, []), pads, [], pcb_data=pcb_data)
            except Exception:
                continue
        locs = res.get('disconnected_pads') or []
        if not locs:
            continue
        stranded = []
        for loc in locs:
            lx, ly = loc[0], loc[1]
            for p in pads:
                if abs(p.global_x - lx) < 1e-3 and abs(p.global_y - ly) < 1e-3:
                    if p not in stranded:
                        stranded.append(p)
                    break
        if stranded:
            bare[net_id] = stranded
    return bare


def net_copper_fragments(net_id, segments, vias, pads, zones=None,
                         pcb_data=None, tolerance: float = 0.02) -> Dict:
    """Strict-fragment census: one strict_fragments=True graph build +
    UnionFind replay. A fragment = a connected component owning >=1 track
    segment (graphic=False) or via; pads ride along (a pad-only component is
    not a fragment -- that is `unrouted`'s domain). Consumers: the
    filter_already_routed fragment gate (#578, ported from the placement branch)
    and route.py's summary sweep -- which is how a plain --nets call finally
    SEES a net KiCad holds in pieces.

    Returns {'fragments': int, 'padless_fragments': int,
             'fragment_anchors': [(x, y)], 'zone_blob_fallback': bool}.
    """
    res = check_net_connectivity(net_id, segments, vias, pads, zones or [],
                                 tolerance=tolerance, return_graph=True,
                                 pcb_data=pcb_data, strict_fragments=True)
    graph = res.get('graph') or {}
    uf = UnionFind()
    for a, b in graph.get('edges') or []:
        uf.union(a, b)
    seg_list = list(segments)
    via_repr = graph.get('via_index_repr') or {}
    pad_repr = graph.get('pad_index_repr') or {}
    frag_anchor: Dict[int, Tuple[float, float]] = {}
    for i, seg in enumerate(seg_list):
        if getattr(seg, 'graphic', False):
            continue    # art is not routed copper (#337): it joins the
            # fragments it touches, but is not one of its own
        root = uf.find(2 * i)
        if root not in frag_anchor:
            frag_anchor[root] = (seg.start_x, seg.start_y)
    for vi, pid in via_repr.items():
        root = uf.find(pid)
        if root not in frag_anchor:
            v = list(vias)[vi] if vi < len(list(vias)) else None
            frag_anchor[root] = ((v.x, v.y) if v is not None
                                 else (0.0, 0.0))
    pad_roots = {uf.find(pid) for pid in pad_repr.values()}
    padless = sum(1 for r in frag_anchor if r not in pad_roots)
    return {'fragments': len(frag_anchor),
            'padless_fragments': padless,
            'fragment_anchors': sorted(frag_anchor.values()),
            'zone_blob_fallback': bool(graph.get('zone_blob_fallback'))}


def raster_unconnected(pcb_data, net_names=None, tolerance: float = 0.02):
    """[(net, (x, y, layer, kind), (x, y, layer, kind)), ...] -- the same
    contract as ``kicad_oracle.kicad_unconnected``, computed from OUR
    fill-aware model with **no KiCad at all** (issue #648's third branch:
    exact-fill -> kicad-cli -> raster).

    The primitive already existed: ``check_net_connectivity`` builds per-net
    connected components over segments u vias u pads u zone credit -- it is
    what prints "Disconnected components: N". This packages it as a LINK
    SOURCE: one spanning link per extra component, drawn between the two
    components' true nearest approach, endpoints tagged with their layer.

    What it is FOR, stated precisely, because it is not a drop-in replacement
    for KiCad:

      * It is DETERMINISTIC and dependency-free, where kicad-cli's threaded
        connectivity is not (#490 measured 103/65/92 on identical input).
      * It is the only source at all on a machine with no KiCad -- where
        ``oracle_reconnect`` otherwise returns available=False and every
        oracle leg is a no-op rather than degraded (the cloud image, #650).
      * It CANNOT find the class #659 is about. A micro-gap that our model
        credits and KiCad rejects -- a custom pad modelled as its bounding
        rectangle, two pads 20 nm apart -- is by construction invisible to
        the model doing the crediting. Only KiCad sees those. Anything that
        needs that class must keep asking KiCad.

    `net_names` limits the scan (names, not ids); None scans every net with
    copper. Pad-less debris components are included, exactly as kicad-cli
    reports them -- the caller decides weld vs delete (classify_unconnected_link).
    """
    import math
    from geometry_utils import UnionFind
    want = set(net_names) if net_names is not None else None
    out = []
    segs_by_net, vias_by_net = {}, {}
    for s in pcb_data.segments:
        segs_by_net.setdefault(s.net_id, []).append(s)
    for v in pcb_data.vias:
        vias_by_net.setdefault(v.net_id, []).append(v)
    for nid, net in (pcb_data.nets or {}).items():
        name = getattr(net, 'name', None)
        if not name or (want is not None and name not in want):
            continue
        segs = segs_by_net.get(nid, [])
        vias = vias_by_net.get(nid, [])
        if not segs and not vias:
            continue
        pads = pcb_data.pads_by_net.get(nid, [])
        zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
                 if z.net_id == nid]
        r = check_net_connectivity(nid, segs, vias, pads, zones,
                                   tolerance=tolerance, return_graph=True,
                                   pcb_data=pcb_data)
        g = r.get('graph') or {}
        uf = UnionFind()
        for a, b in g.get('edges', []) or []:
            uf.union(a, b)
        # Points per component, tagged with layer + kind, so a link's
        # endpoints carry what the consumers key on.
        comp = {}
        for i, s in enumerate(segs):
            if getattr(s, 'graphic', False):
                continue          # art is not a routable endpoint (#337)
            root = uf.find(2 * i)
            comp.setdefault(root, []).append((s.start_x, s.start_y, s.layer, 'track'))
            comp.setdefault(root, []).append((s.end_x, s.end_y, s.layer, 'track'))
        vrep = g.get('via_index_repr') or {}
        for j, v in enumerate(vias):
            rep = vrep.get(j)
            if rep is None:
                continue
            comp.setdefault(uf.find(rep), []).append((v.x, v.y, None, 'via'))
        prep = g.get('pad_index_repr') or {}
        for k, pid in (prep.items() if isinstance(prep, dict) else []):
            pad = pads[k] if isinstance(k, int) and k < len(pads) else None
            if pad is None:
                continue
            lyr = next((L for L in (pad.layers or []) if L.endswith('.Cu')), None)
            comp.setdefault(uf.find(pid), []).append(
                (pad.global_x, pad.global_y, lyr, 'pad'))
        comp = {k: v for k, v in comp.items() if v}
        if len(comp) < 2:
            continue
        # Spanning links: each component after the first joins to whichever
        # ALREADY-JOINED component it comes nearest to -- a tree, not a
        # clique, so N components yield N-1 links exactly as a ratsnest does.
        roots = sorted(comp, key=lambda rr: (-len(comp[rr]), str(rr)))
        joined, rest = [roots[0]], roots[1:]
        for _ in range(len(rest)):
            best = None
            for rr in rest:
                for jr in joined:
                    for (ax, ay, al, ak) in comp[rr]:
                        for (bx, by, bl, bk) in comp[jr]:
                            d = math.hypot(ax - bx, ay - by)
                            if best is None or d < best[0]:
                                best = (d, rr, (ax, ay, al, ak), (bx, by, bl, bk))
            if best is None:
                break
            _d, rr, pa, pb = best
            out.append((name, pb, pa))
            joined.append(rr)
            rest.remove(rr)
    return out


def dead_copper_fate(dead_segments, dead_vias) -> str:
    """What the late orphan sweep does with copper net_dead_copper reported
    dead, as a clause for a log line (#1781). remove_orphan_islands keeps
    every island holding locked or sense-held copper whole (#1261), so a
    lone locked port via is NOT removed and the message must not say so."""
    from kicad_parser import is_immutable_copper
    items = list(dead_segments) + list(dead_vias)
    held = sum(1 for x in items if is_immutable_copper(x))
    if not held:
        return "the late orphan sweep removes it"
    if held == len(items):
        return ("it is locked or sense-held copper, which the late orphan "
                "sweep keeps")
    return (f"{held} item(s) of it are locked or sense-held, and the late "
            f"orphan sweep keeps every cluster holding one whole")


def net_dead_copper(pcb_data, net_id, segments, vias, pads, zones=None):
    """The net's copper that reaches NO pad and NO zone of its own net (#659).

    Read-only twin of remove_orphan_islands' verdict: it answers "which of
    this net's copper is dead" without mutating anything, so callers deciding
    whether ROUTING can help (the #578 fragment gate, the fragment sweep)
    ask exactly the question the late sweep will act on.

    Deliberately the AUTHORITATIVE (permissive) connectivity graph, not the
    strict-fragment view. "Strictly pad-less" is a different question and
    conflating them is a real bug: a fragment can miss a pad's copper by a
    hair and still be the net's actual route -- the phantom split #578
    exists to catch -- and diverting that away from the router would ship the
    open it was built to close. Copper is dead only when the same graph that
    grades the board says nothing ties it to a pad or the net's pour.

    Graphics clusters (#337 immutable art) are never reported: they are not
    ours to delete, so they are not "dead copper" for a caller's purposes.

    Locked and sense-held copper (#1261, #1279) IS reported when it is dead:
    it is no route either, so a caller deciding whether routing helps must
    see it. But the late sweep KEEPS any cluster holding such copper, so a
    caller saying what becomes of dead copper words it with
    dead_copper_fate, never "the sweep removes it" (#1781).

    Returns (dead_segments, dead_vias) as object lists.
    """
    from geometry_utils import UnionFind
    segments = list(segments)
    vias = list(vias)
    if not pads or (not segments and not vias):
        return [], []
    r = check_net_connectivity(net_id, segments, vias, pads, zones or [],
                               return_graph=True, pcb_data=pcb_data)
    g = r.get('graph') or {}
    uf = UnionFind()
    for a, b in g.get('edges', []) or []:
        uf.union(a, b)
    live = {uf.find(x) for x in (g.get('pad_index_repr') or {}).values()} | \
           {uf.find(x) for x in (g.get('zone_index_repr') or {}).values()}
    via_repr = g.get('via_index_repr') or {}
    graphic_roots = set()
    net_graphics = [s for s in segments if getattr(s, 'graphic', False)]
    for i, s in enumerate(segments):
        if getattr(s, 'graphic', False):
            graphic_roots.add(uf.find(2 * i))
    # A cluster ABUTTING the art is joined to it in copper. The graph
    # conducts through board art (`conducting_stroke`), so such a cluster is
    # normally in the art's own component already; the geometric test below
    # stays as the conservative anchor (it reads the modelled stroke width,
    # never narrower than the drawn one). Measured: deleting the via bridging
    # a net's copper to its graphic took a board from 0 unconnected items
    # to 2. Same rule remove_orphan_islands'
    # _touches_graphic applies.
    import math as _m

    def _abuts_art_seg(s):
        from geometry_utils import segment_to_segment_distance
        for g in net_graphics:
            if s.layer != g.layer:
                continue
            if segment_to_segment_distance(
                    s.start_x, s.start_y, s.end_x, s.end_y,
                    g.start_x, g.start_y, g.end_x, g.end_y) \
                    <= (s.width + g.width) / 2 + 1e-6:
                return True
        return False

    def _abuts_art_via(v):
        for g in net_graphics:
            dx, dy = g.end_x - g.start_x, g.end_y - g.start_y
            L2 = dx * dx + dy * dy
            tt = (max(0.0, min(1.0, ((v.x - g.start_x) * dx
                                     + (v.y - g.start_y) * dy) / L2))
                  if L2 else 0.0)
            if _m.hypot(v.x - (g.start_x + tt * dx),
                        v.y - (g.start_y + tt * dy)) \
                    <= v.size / 2.0 + g.width / 2 + 1e-6:
                return True
        return False

    if net_graphics:
        for i, s in enumerate(segments):
            if uf.find(2 * i) not in graphic_roots and _abuts_art_seg(s):
                graphic_roots.add(uf.find(2 * i))
        for j, v in enumerate(vias):
            rep = via_repr.get(j)
            if rep is not None and uf.find(rep) not in graphic_roots \
                    and _abuts_art_via(v):
                graphic_roots.add(uf.find(rep))
    dead_s = [s for i, s in enumerate(segments)
              if uf.find(2 * i) not in live
              and uf.find(2 * i) not in graphic_roots]
    dead_v = [v for j, v in enumerate(vias)
              if via_repr.get(j) is not None
              and uf.find(via_repr[j]) not in live
              and uf.find(via_repr[j]) not in graphic_roots]
    return dead_s, dead_v


def classify_unconnected_link(pcb_data, net_id, pt_a, pt_b,
                              kind_a=None, kind_b=None, radius: float = 0.35):
    """Classify the two ends of a KiCad-reported unconnected link (#659).

    KiCad reporting a link says the net is open; it does NOT say what repair
    is called for, and the three answers are different operations:

      'live'    -- the endpoint's copper cluster reaches a pad or the net's
                   own pour. A link between two live ends is a GENUINE open:
                   welding it is the fix.
      'padless' -- the cluster reaches no pad and no zone. It is rip/reroute
                   DEBRIS: it conducts nothing, so welding it adds dead metal
                   and deletion is the fix (remove_orphan_islands).
      'graphic' -- the cluster holds net-tagged copper ART (#337) and
                   reaches no pad or pour. KiCad conducts through art, so the
                   open is real; the art is immutable, so no pass deletes it,
                   and the weld is the route step's (it gives the island a
                   terminal, art_terminals). A cluster that reaches a pad
                   THROUGH art is 'live'.
      'unknown' -- no copper of this net located at the point (a shape the
                   parser models differently, e.g. a filled gr_circle whose
                   reported position is its centre).

    Measured over the recorded corpus, the KiCad-only-open links on zone-less
    signal nets split 9 padless / 36 graphic / 6 live -- so treating the whole
    class as "weld it" is wrong for 45 of 51 links.

    Returns (class_a, class_b). `kind_a`/`kind_b` are KiCad's own item kinds
    ('pad', 'zone', 'track', 'via') when known: a pad or zone item IS live by
    definition and needs no geometric search.
    """
    import math
    from geometry_utils import UnionFind
    segs = [s for s in pcb_data.segments if s.net_id == net_id]
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    pads = pcb_data.pads_by_net.get(net_id, [])
    zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
             if z.net_id == net_id]
    if not pads or (not segs and not vias):
        return 'unknown', 'unknown'
    r = check_net_connectivity(net_id, segs, vias, pads, zones,
                               return_graph=True, pcb_data=pcb_data)
    g = r.get('graph') or {}
    uf = UnionFind()
    for a, b in g.get('edges', []) or []:
        uf.union(a, b)
    live = {uf.find(x) for x in (g.get('pad_index_repr') or {}).values()} | \
           {uf.find(x) for x in (g.get('zone_index_repr') or {}).values()}
    via_repr = g.get('via_index_repr') or {}
    graphic_roots = set()
    for i, s in enumerate(segs):
        if getattr(s, 'graphic', False):
            graphic_roots.add(uf.find(2 * i))

    from geometry_utils import via_on_layer

    def _one(pt, kind):
        if kind in ('pad', 'zone'):
            return 'live'
        px, py = pt[0], pt[1]
        # KiCad names the end's LAYER: match copper on it only. A coincident
        # corner of the same art on another layer is not this end (a B.Cu art
        # island read its F.Cu twin's live cluster and graded 'live').
        lay = pt[2] if len(pt) > 2 and pt[2] else None
        best, bd = None, radius
        for i, s in enumerate(segs):
            if lay is not None and s.layer != lay:
                continue
            dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
            L2 = dx * dx + dy * dy
            t = (max(0.0, min(1.0, ((px - s.start_x) * dx
                                    + (py - s.start_y) * dy) / L2))
                 if L2 else 0.0)
            d = math.hypot(px - (s.start_x + t * dx), py - (s.start_y + t * dy))
            if d < bd:
                best, bd = i, d
        if best is None:
            # KiCad anchors a FILLED graphic's link at a point inside it -- a
            # filled circle at its centre, out of reach of its outline's
            # chords (a 1.5 mm art disc read 'unknown'). A point inside a
            # filled shape on the end's layer is that shape.
            for i, s in enumerate(segs):
                if lay is not None and s.layer != lay:
                    continue
                circ = getattr(s, 'graphic_circle', None)
                ring = getattr(s, 'graphic_ring', None)
                if not getattr(s, 'graphic_filled', False):
                    continue
                if (circ is not None and math.hypot(px - circ[0], py - circ[1]) <= circ[2]) \
                        or (ring and point_in_polygon(px, py, list(ring))):
                    best = i
                    break
        if best is not None:
            root = uf.find(2 * best)
        else:
            # No segment: the endpoint can be a BARE via -- a failed reroute
            # keeps the barrel and drops every track around it.
            vb, vd = None, None
            for j, v in enumerate(vias):
                if via_repr.get(j) is None:
                    continue
                if lay is not None and not via_on_layer(v, lay):
                    continue
                d = math.hypot(px - v.x, py - v.y)
                if d <= max(radius, v.size / 2.0 + 0.05) and (vd is None or d < vd):
                    vb, vd = j, d
            if vb is None:
                return 'unknown'
            root = uf.find(via_repr[vb])
        if root in live:
            return 'live'
        return 'graphic' if root in graphic_roots else 'padless'

    return _one(pt_a, kind_a), _one(pt_b, kind_b)


def _point_in_pad(px: float, py: float, pad: Pad, margin: float = 0.0) -> bool:
    """True if (px, py) lies within `pad`'s copper outline (+margin).

    EXACT shape test via check_drc.point_to_pad_distance (custom-pad
    polygons, roundrect corners, rotation). The old rectangle fallback
    treated a CUSTOM pad as its full bounding box: bitaxe Q2.5 (a 9.1x10mm
    FET tab) then phantom-connected a track endpoint 4mm from its real
    copper, and collapse_strict_redundant trusted the graph and removed the
    genuinely load-bearing bridge segment (0708d regression). A cheap bbox
    prefilter keeps the hot path fast."""
    dx = px - pad.global_x
    dy = py - pad.global_y
    reach = max(pad.size_x, pad.size_y) / 2 + margin
    if dx * dx + dy * dy > reach * reach * 2:  # bbox-diagonal prefilter
        return False
    from check_drc import point_to_pad_distance
    return point_to_pad_distance(px, py, pad) <= margin


def make_real_fill_validator(pcb_data, net_id, margin: float = 0.25,
                             shared_buckets: Optional[dict] = None):
    """Factory for a zone-credit validator: validate(x, y, layer) -> True iff
    a `margin`-radius disc at (x, y) is clear of every FOREIGN copper item on
    `layer` -- i.e. real zone fill can provably exist there.

    The zone credit in check_net_connectivity otherwise trusts the pour
    OUTLINE, which over-credits: a pad inside the outline but in a
    clearance-carved pocket grades 'plane-connected', and a REMOVAL pass
    trusting that grade deletes the pad's genuinely load-bearing tap (the
    bitaxe Q2 shredded-stub opens). Removal gates pass this validator so
    outline credit only applies where fill can actually flow. Conservative
    by construction: a False only DENIES credit, which blocks a removal.

    Foreign geometry is bucketed per layer on first use (1mm cells), so each
    validate() is O(local).

    The buckets are built at a FIXED reach (_BUCKET_REACH_MARGIN, the largest
    margin any caller uses) so validator instances with different margins can
    share them: pass the same `shared_buckets` dict to each (sweep_dead_ends
    builds two validators per net -- credit margin 0.25, anchor margin 0.02 --
    and with margin baked into the reach each one re-bucketed every foreign
    via / segment / pad on the board). A larger-reach bucket is a superset,
    so any query margin <= the build reach stays exact. The dict is scoped to
    the CALLER (never cached on pcb_data): copper mutates between sweeps and
    a stale bucket would over-permit."""
    import math as _m
    _BUCKET_REACH_MARGIN = 0.25
    assert margin <= _BUCKET_REACH_MARGIN + 1e-9, \
        f"validator margin {margin} exceeds bucket reach {_BUCKET_REACH_MARGIN}"
    _shared = shared_buckets if shared_buckets is not None else {}
    _buckets = {}

    def _build(layer):
        _ck = (net_id, layer)
        b = _shared.get(_ck)
        if b is not None:
            return b
        b = {}

        def _add(x1, y1, x2, y2, reach, obj):
            for bx in range(int(min(x1, x2) - reach) - 1,
                            int(max(x1, x2) + reach) + 2):
                for by in range(int(min(y1, y2) - reach) - 1,
                                int(max(y1, y2) + reach) + 2):
                    b.setdefault((bx, by), []).append(obj)
        for v in pcb_data.vias:
            if v.net_id != net_id:
                _add(v.x, v.y, v.x, v.y, v.size / 2 + _BUCKET_REACH_MARGIN,
                     ('c', v.x, v.y, v.size / 2))
        for s in pcb_data.segments:
            if s.net_id != net_id and s.layer == layer:
                _add(s.start_x, s.start_y, s.end_x, s.end_y,
                     s.width / 2 + _BUCKET_REACH_MARGIN, ('s', s))
        for plist in pcb_data.pads_by_net.values():
            for p in plist:
                if p.net_id == net_id:
                    continue
                if p.drill <= 0 and layer not in p.layers \
                        and '*.Cu' not in p.layers:
                    continue
                r = max(p.size_x, p.size_y) / 2
                _add(p.global_x, p.global_y, p.global_x, p.global_y,
                     r + _BUCKET_REACH_MARGIN, ('p', p))
        _shared[_ck] = b
        return b

    def validate(x, y, layer):
        b = _buckets.get(layer)
        if b is None:
            b = _buckets[layer] = _build(layer)
        from check_drc import point_to_pad_distance
        for obj in b.get((int(x), int(y)), ()):
            kind = obj[0]
            if kind == 'c':
                _, cx, cy, r = obj
                if _m.hypot(x - cx, y - cy) < r + margin:
                    return False
            elif kind == 's':
                s = obj[1]
                dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
                L2 = dx * dx + dy * dy
                t = max(0.0, min(1.0, ((x - s.start_x) * dx +
                                       (y - s.start_y) * dy) / L2)) if L2 else 0.0
                if _m.hypot(x - (s.start_x + t * dx),
                            y - (s.start_y + t * dy)) < s.width / 2 + margin:
                    return False
            else:
                if point_to_pad_distance(x, y, obj[1]) < margin:
                    return False
        return True

    return validate


def pad_label(pads, ref, x, y, layer=None):
    """The pad number(s) of `ref` at a graded point, or None. With `layer`,
    of the pads that have copper there: the fingers of a double-sided
    connector share the point.

    Pads whose copper centre IS the point first, every one of them: stacked
    pads (a multi-number thermal pad) share the copper, so the grade cannot
    tell them apart and the label names them all, `33/34`. Failing that, the
    pads whose copper box holds the point, so a point off the exact centre is
    still named rather than left `?`."""
    mine = [p for p in pads if p.component_ref == ref and (
        layer is None or layer in expand_pad_layers(p.layers, [layer]))]
    hits = [p for p in mine
            if abs(p.global_x - x) < 1e-3 and abs(p.global_y - y) < 1e-3]
    if not hits:
        hits = [p for p in mine
                if abs(p.global_x - x) <= p.size_x / 2 + 1e-3
                and abs(p.global_y - y) <= p.size_y / 2 + 1e-3]
    nums = list(dict.fromkeys(str(p.pad_number) for p in hits))
    return '/'.join(nums) if nums else None


def failed_pad(pads, point):
    """A `disconnected_pads` point as a failed_pads entry."""
    ref = point[3] if len(point) > 3 else '?'
    return {'x': point[0], 'y': point[1], 'component_ref': ref,
            'pad_number': pad_label(pads, ref, *point[:3]) or '?'}


def net_break_within_outlines(pcb_data, result):
    """Multi-board files (#479, len42_filter2): with >=2 outer Edge.Cuts
    outlines, a net is BROKEN only when some single outline's pads span more
    than one connected component -- pads split across outlines are joined by
    a board-to-board connector at assembly, never by copper. Returns
    (broken, disconnected_pads): on single-outline boards this is exactly
    (not result['connected'], result['disconnected_pads']); on multi-outline
    boards the pad list is filtered to outlines that are split internally.
    Shared by the grading path here and the routers' completion bookkeeping
    (filter_already_routed, route.py's authoritative reporting), so "needs
    routing" and "grades incomplete" agree on multi-board files."""
    if result.get('connected'):
        return False, []
    dps = list(result.get('disconnected_pads') or [])
    outs = getattr(pcb_data.board_info, 'board_outlines', None) or []
    if len(outs) < 2:
        return True, dps

    def _which(px, py):
        for _i, _poly in enumerate(outs):
            if point_in_polygon(px, py, _poly):
                return _i
        return None

    comps = {}
    for _loc, _comp in (result.get('pad_components') or {}).items():
        comps.setdefault(_which(_loc[0], _loc[1]), set()).add(_comp)
    split = {oi for oi, s in comps.items() if len(s) > 1}
    if not split:
        return False, []
    kept = [p for p in dps if _which(p[0], p[1]) in split]
    return True, (kept or dps)


def between_boards_test(pcb_data, islands):
    """On a file that holds several boards (a panel, a module beside its
    carrier), the test of a link KiCad reports unconnected,
    (net name, end, end) of kicad_oracle.kicad_unconnected: `test(net_id,
    link)` is True where it runs from one board to another. Edge.Cuts cuts
    every pour between them and no copper can ever join the two ends. Always
    False on a file of one board.

    An end that is a pad, a track or a via stands where KiCad reports it. A
    ZONE is reported at its first corner, wherever the island is (one pour
    under both boards: two ends at one point that lies on neither), so a link
    that ends in one asks KiCad's exact islands whether the net's copper on
    each board is one piece. `islands()` gives them
    (kicad_exact_fill.refill_islands' map), called once and only for such a
    link; where it has none, the link stands."""
    outlines = getattr(pcb_data.board_info, 'board_outlines', None) or []
    if len(outlines) < 2:
        return lambda net_id, link: False
    held, whole = {}, {}

    def board_of(x, y):
        return next((i for i, o in enumerate(outlines)
                     if point_in_polygon(x, y, o)), None)

    def whole_on_each(net_id, name):
        if net_id not in whole:
            whole[net_id] = False
            try:
                if 'fill' not in held:
                    held['fill'] = None
                    held['fill'] = islands()
                if held['fill']:
                    from kicad_exact_fill import exact_clusters
                    n_on = {}
                    for c in exact_clusters(
                            pcb_data, net_id,
                            [(layer, p) for (n, layer), ps
                             in held['fill'].items() if n == name for p in ps]):
                        for b in {board_of(x, y)
                                  for x, y, _l in c['points']} - {None}:
                            n_on[b] = n_on.get(b, 0) + 1
                    whole[net_id] = (len(n_on) >= 2
                                     and max(n_on.values()) == 1)
            except Exception:                                 # noqa: BLE001
                pass
        return whole[net_id]

    def test(net_id, link):
        name, a, b = link[:3]
        if 'zone' in (a[3], b[3]):
            return whole_on_each(net_id, name)
        on_a, on_b = board_of(*a[:2]), board_of(*b[:2])
        return on_a is not None and on_b is not None and on_a != on_b
    return test


def net_pad_pairs_within_outlines(pcb_data, result, pads):
    """Outline-aware pad-pair credit for route.py's #409 tallies. Pairs are
    counted WITHIN each outer Edge.Cuts outline -- pads split across outlines
    are joined by a board-to-board connector at assembly, never by copper
    (#479), so a cross-outline gap is neither a routable pair nor an open one.
    Returns (pairs_total, pairs_connected). Single-outline boards degenerate
    to (P - 1, P - num_components) with the clamps the tally always applied:
    num_components == 0 (no pad visible to the union-find -- the padless-copper
    answer) grades as fully connected, and pads invisible to the union-find
    can never push connected above total. The same clamps apply per outline."""
    num_pads = len(pads)
    k = result.get('num_components') or 0
    outs = getattr(pcb_data.board_info, 'board_outlines', None) or []
    if len(outs) < 2:
        total = max(0, num_pads - 1)
        conn = total if k <= 0 else min(total, max(0, num_pads - k))
        return total, conn

    def _which(px, py):
        for _i, _poly in enumerate(outs):
            if point_in_polygon(px, py, _poly):
                return _i
        return None

    # Pads per outline (a pad outside every outline is its own None bucket,
    # consistent with net_break_within_outlines), and the union-find's
    # distinct components per outline.
    pads_per: Dict[Optional[int], int] = {}
    for _p in pads:
        _oi = _which(_p.global_x, _p.global_y)
        pads_per[_oi] = pads_per.get(_oi, 0) + 1
    comps_per: Dict[Optional[int], Set[int]] = {}
    for _loc, _comp in (result.get('pad_components') or {}).items():
        comps_per.setdefault(_which(_loc[0], _loc[1]), set()).add(_comp)
    total = 0
    conn = 0
    for _oi, _n in pads_per.items():
        _t = _n - 1
        _k = len(comps_per.get(_oi, ()))
        total += _t
        conn += _t if _k <= 0 else min(_t, max(0, _n - _k))
    return total, conn


def reconcile_status_line(recon: dict) -> str:
    """One-line verdict for the KiCad-refill cross-check (#654).

    The cross-check used to speak only when it CHANGED something, so a reader
    could not tell "KiCad ran and agreed" from "KiCad never ran" -- both were
    silence, and both ended in the same `ALL NETS FULLY CONNECTED!`. That
    distinction matters most exactly when the copper-grading model is under
    suspicion of fill-model artifacts, which is the whole reason the
    cross-check exists.

    `recon` keys: state (ran | did_not_run | disabled | not_applicable |
    error), links, reclass, kicad_only, count_differs, recounted, detail.
    Kept a pure function of that
    dict so the wording is testable without a board.
    """
    st = recon.get('state')
    if st == 'ran':
        n = recon.get('links', 0)
        parts = [f"ran, {n} KiCad link(s)"]
        if recon.get('reclass'):
            parts.append(f"reclassified {recon['reclass']} net(s) CONNECTED")
        if recon.get('kicad_only'):
            parts.append(f"flagged {recon['kicad_only']} net(s) KiCad-only "
                         "UNCONNECTED")
        # #1811: agreement is in NUMBER as well as in name -- a listed net
        # whose piece count differs from KiCad's link count + 1 does not agree.
        if recon.get('count_differs'):
            parts.append(f"counted {recon['count_differs']} listed net(s) "
                         f"in a different number of pieces"
                         + (f" ({recon['recounted']} raised to KiCad's count)"
                            if recon.get('recounted') else ""))
        if not recon.get('reclass') and not recon.get('kicad_only') \
                and not recon.get('count_differs'):
            parts.append("agrees with copper grading")
        return "KiCad refill cross-check: " + ", ".join(parts)
    if st == 'did_not_run':
        return ("KiCad refill cross-check: DID NOT RUN "
                f"({recon.get('detail', 'unknown')}) -- zone-covered nets are "
                "graded by the copper model ALONE; KiCad has not agreed with "
                "them")
    if st == 'disabled':
        return ("KiCad refill cross-check: DISABLED "
                f"({recon.get('detail', '')}) -- copper grading only")
    if st == 'error':
        return ("KiCad refill cross-check: UNAVAILABLE "
                f"({recon.get('detail', '')}) -- copper grading only")
    return ("KiCad refill cross-check: not applicable "
            f"({recon.get('detail', 'board has no zones')})")


def _open_pads(pad_roots, pad_locations, main_root):
    """[(x, y, layer, component_ref)] of the pads off MAIN_ROOT, from their
    points, one per copper layer. A pad's points are one entry, and so are
    pads of a part that stand at one point and are joined there; two that are
    not, as the fingers of a double-sided connector, are two."""
    out = {}
    for root, loc in zip(pad_roots, pad_locations):
        if root != main_root:
            out.setdefault((round(loc[0], 4), round(loc[1], 4), loc[3], root), loc)
    return list(out.values())


#: What a point of the net is, as the compiled router numbers them (joins.rs)
_KINDS = 'segment_start', 'segment_end', 'via', 'pad'
_A_PAD = 3


def check_net_connectivity(net_id: int, segments: List[Segment], vias: List[Via],
                           pads: List[Pad], zones: List[Zone] = None,
                           tolerance: float = 0.02,
                           verbose: bool = False,
                           return_graph: bool = False,
                           zone_credit_validator=None,
                           pcb_data=None,
                           strict_fragments: bool = False,
                           via_in_pad_margin: Optional[float] = None,
                           unflashed_hole_only: bool = False,
                           fill_model_for=None,
                           stable_zone_hubs: bool = False) -> Dict:
    """Check connectivity for a single net.

    Args:
        net_id: The net ID being checked
        segments: Track segments belonging to this net
        vias: Vias belonging to this net
        pads: Pads belonging to this net
        zones: Zones (power planes) belonging to this net
        tolerance: Connection tolerance in mm
        verbose: If True, include detailed debug info
        strict_fragments: the PLANNER's view (fragmentation blindness).
            Three credit rules tighten -- pad points lose the generic 0.4mm
            proximity radius (the EXACT pad rules #195/#89/#346/#479 stay
            live), endpoint/via caps must overlap real copper by
            STRICT_JOINT_OVERLAP instead of the grading epsilon, and zone
            credit requires the fill MODEL's word (no legacy blob where a
            model exists; no model at all keeps the blob and sets the graph's
            'zone_blob_fallback' flag). Default False preserves the grading
            semantics for every existing caller. This is deliberately a THIRD
            strictness level between the permissive grader and the
            COINCIDENCE_TOL-clamped removal twin: the removal twin would
            split the soft joints test_component_multipoint pins as one
            component.
        via_in_pad_margin: overrides the via-in-pad credit's margin (default:
            the via's own radius -- the barrel overlapping the pad outline is
            a joint, KiCad-true for grading). The strict removal model (#1063)
            passes COINCIDENCE_TOL: an off-centre via-in-pad grazing the pad
            outline is a joint KiCad accepts but not one a removal may lean
            on, while a track ending inside the barrel stays joined.
        unflashed_hole_only: on a layer a pad's unconnected-layer mode removes
            (connectivity.pad_unflashed_layers), a track end, a passing track
            or a via joins the pad only by reaching its HOLE -- KiCad's own
            test, since it flashes no copper there otherwise. Default False
            keeps the outline credit for grading; the strict removal model
            (#1063) passes True so a removal never leaves an annulus-only
            joint KiCad grades open.
        fill_model_for: zone -> fill model, replacing the board's cached
            model as the zone credit's source (None from it = no model, no
            credit). Default None reads the cached model. The graze
            prune passes plane_fill_model.trusted_zone_model (#1581) to grade
            a removal that leaves copper joined only by the pour.
        stable_zone_hubs: join a pour's points through its LAST point (a pad's
            or a via's whenever the fill component holds one) instead of its
            first (a track end). The verdict is the same; a return_graph caller
            that grades REMOVALS with analyze_conn_excluding needs it, because
            excluding a track drops every edge of its end points, and with a
            track end as the hub that takes the pour's joins between the pads
            along with it (pcb_modification.prune_pour_redundant_tracks).

    Returns dict with:
        - connected: bool - whether all pads are connected
        - num_components: int - number of disconnected components
        - pad_components: dict mapping pad location to component id
        - disconnected_pads: list of pad locations not connected to the main component
        - unjudged_pads: those of them a pour whose fill could not be modelled
          may join to it. Such a pour joins nothing here: what it joins is
          not known, and "not known" is not "connected" (#2290)
        - unread_pours: [(layer, why)] of the pours so left out
        - debug_info: dict with detailed component info (when verbose=True)
    """
    if zones is None:
        zones = []
    _zone_blob_fallback = False
    # A zone layer is cross-checked against the board's OWN copper layers, not
    # merely tested for a '.Cu' suffix (#run11). route_planes once accepted a
    # net:layer pair as a layer name and wrote (layer "GND:B.Cu") into the zone:
    # KiCad refuses such a file outright, but "GND:B.Cu".endswith('.Cu') is
    # True, so the phantom layer joined this census, expand_pad_layers spread
    # through-hole pads onto it, and the pour was credited 70/70 when the honest
    # figure was 69/70. Every checker downstream of this function inherited that
    # lie. GUARD: only when the board declares copper layers -- a board whose
    # stackup failed to parse degrades to the old behaviour rather than having
    # every zone rejected.
    _board_copper = set(getattr(getattr(pcb_data, 'board_info', None),
                                'copper_layers', None) or ())
    zone_layers = []
    for zone in zones:
        if not zone.layer.endswith('.Cu'):
            continue
        if _board_copper and zone.layer not in _board_copper:
            if zone.layer not in _WARNED_PHANTOM_ZONE_LAYERS:
                _WARNED_PHANTOM_ZONE_LAYERS.add(zone.layer)
                print(f"WARNING: zone on layer '{zone.layer}', which is NOT a "
                      f"copper layer of this board "
                      f"({', '.join(sorted(_board_copper))}). KiCad cannot open "
                      f"this file; its copper is NOT credited here. A net:layer "
                      f"pair passed to route_planes --plane-layers writes exactly "
                      f"this.")
            continue
        zone_layers.append(zone.layer)

    # THE GEOMETRY IS THE COMPILED ROUTER'S (rust_router/src/joins.rs). A net's points are the ends of its tracks (the points 2i and 2i + 1 of segment i; a copper
    # graphic of the board conducts as KiCad 10 has it, `conducting_stroke`; a part's own copper keeps its two ids and joins nothing), its vias and its pads, on each
    # copper layer they have. Every joint found between two of them is an edge, in the order in which it is found, so that a caller can ask what stays joined without some
    # of the tracks by dropping the edges that touch their points (#263): only the pads' roots decide, and a point left alone harms nothing. What joins two points:
    #
    #   * a track has two ends; a via's and a plated pad's copper is one on all its layers (a through via joins every layer, whatever pair it carries; a blind or
    #     buried one the run between its ends);
    #   * a pour, below: the one rule that is Python's;
    #   * NEARNESS on one layer: within a quarter of the larger of the two widths, `tolerance` at the least. A pad's point counts as 0.4 mm wide and not as the
    #     pad's size, by which a 9 mm tab pulled anything within 2.3 mm of its middle into the net; of a smaller pad only what stands NEAR_COPPER of its outline joins.
    #     The strict view credits no pad by nearness: that is what merged fragments a pad never touches;
    #   * two pads whose copper MEETS (`_pads_join`), by their exact shapes, however far apart their middles stand: an exposed pad and the thermal pads at its corners
    #     (#108). By circles alone two pads 0.3 mm apart were one, and a module's open pads were hidden from the grade and from the router that trusts this graph
    #     (#346). Any gap between two pads is a link to route, whatever the tolerance (#1157);
    #   * a VIA whose copper overlaps a pad's outline on a layer they share (#89): at the end of a long pad it stands far from the middle, and one off the middle of a
    #     small round pad can have its centre just outside it, while KiCad grades the two connected. The margin is the via's radius less an epsilon, or `via_in_pad_margin`;
    #   * a track that ENDS with its round cap in a pad's outline (#195: a route that lands in a large through-hole pad stops far from its middle);
    #   * a track that passes THROUGH a pad, neither end near it (#479: a tap of the fan-out threading a pad on its way out graded open, while the router's choice of ends
    #     dropped it as connected already, so that no retry did anything). The credit is KiCad's: the track's copper overlaps the pad's anywhere (`track_reaches_pad`,
    #     which connectivity._pad_on_group asks as well). A disc about the pad's middle had left a track open that crossed a 2 x 2 mm pad 0.7 mm off it (#1279);
    #   * a point on the BODY of a track of its layer. The end of a track is round, so it overlaps the other's copper where the middle lines stand nearer than half of both
    #     widths: two 0.1 mm tracks whose ends stand 0.05 mm apart share a lens 0.087 mm wide, which KiCad counts as connected (#285). Ends that just touch are no
    #     joint, and do not turn into one by the last digit when the file is written and read. A via's barrel overlaps within its radius and half the track (#217: a stub
    #     that ended inside the barrel graded as a split net). The strict view wants STRICT_JOINT_OVERLAP of copper -- two broad rail tips a hair apart are two FRAGMENTS
    #     to a planner -- but joins a middle line inside a barrel too, as it does a track's end inside a pad (#1045): for a track under twice that overlap the lens alone
    #     is stricter than the removal model, and a via's connector was pruned that left an open net;
    #   * two tracks of a layer whose middle lines CROSS: neither ends on the other (a load track across a Kelvin sense trace graded as two islands, #1279). Two straight
    #     tracks that do not cross are nearest at an end of one of them, which the rule before credits.
    #
    # On a layer that a pad's mode for unconnected layers removes, with `unflashed_hole_only`, its HOLE stands for its outline in these rules.
    from kicad_parser import pad_joins_zone as _pad_joins_zone
    from routing_utils import _kernels
    joins = _kernels().NetJoins(segments, vias, pads, zone_layers, tolerance, STRICT_JOINT_OVERLAP if strict_fragments else None, via_in_pad_margin,
                                unflashed_hole_only, pad_on_layer, pad_drill_capsule, NEAR_COPPER, PAD_JOIN_EPS)

    # Connect points through zones (power planes)
    # All points on the same layer that are inside the same zone are connected
    zone_repr_id = {}  # zone_idx -> a representative point id credited to the zone
    unread_points, unread_pours = {}, []    # of the pours no model could be made of
    for zone_idx, zone in enumerate(zones):
        zone_layer = zone.layer
        # Validator-parity fill model (KiCad semantics): when the caller
        # supplies pcb_data, zone credit joins two items ONLY when they touch
        # the SAME fill COMPONENT -- the outline-blob union credited pruned
        # islands (a dogbone via's pinched ring deep in a BGA field graded
        # plane-connected while open at fab; 7 phantom balls on ottercast,
        # and step8's repair skipped them for the same reason). A caller that
        # hands over no board gets the legacy blob credit (none of ours does,
        # tests/test_pours_are_read_off_the_board.py); a pour whose model was
        # asked for and could not be made joins nothing, and says so (unread).
        _zm, _why = None, None
        try:
            if fill_model_for is not None:
                _zm = fill_model_for(zone)
            elif pcb_data is not None:
                from plane_fill_model import get_zone_model, why_no_model
                _zm = get_zone_model(pcb_data, zone)
                _why = why_no_model(pcb_data, zone) if _zm is None else None
        except Exception as _e:
            _zm, _why = None, f'{type(_e).__name__}: {_e}'.rstrip(': ')
        _unread = _zm is None and (fill_model_for is not None or pcb_data is not None)

        # Find which points are inside the zone polygon (item 7: one
        # vectorized ray cast for the whole layer's points, then the model /
        # validator logic only on the inside ones -- mask byte-identical).
        points_in_zone = []   # legacy blob (no model verdict)
        points_by_comp = {}   # fill component id -> [pid]
        _pids, _pxs, _pys, _sizes, _kinds, _of, _ = joins.points(zone_layer)
        _mask = points_in_polygon_mask(_pxs, _pys, zone.polygon)
        # A zone's cut-outs (Zone.holes) are not pour: copper in one is not
        # on the zone, whatever its outline says (KiCad never fills a hole).
        for _hole in (getattr(zone, 'holes', None) or ()):
            if _mask.any():
                _mask &= ~points_in_polygon_mask(_pxs, _pys, _hole)
        for pid, x, y, size, _kind, _nth in zip(*(a[_mask].tolist() for a in (_pids, _pxs, _pys, _sizes, _kinds, _of))):
            # A pad whose zone connection resolves to NONE for a zone (a pad or
            # footprint `(zone_connect 0)`, or the zone's `connect_pads no`) never
            # touches that zone's fill in KiCad: the filler knocks it out like foreign
            # copper, so it joins the net only through tracks, vias or pads.
            if _kind == _A_PAD and not _pad_joins_zone(pads[_nth], zone):
                continue
            # Removal gates pass a fill validator: outline membership only counts where real fill
            # can provably exist. GRADING callers pass None and keep the
            # permissive outline credit.
            if zone_credit_validator is not None and \
                    not zone_credit_validator(x, y, zone.layer):
                continue
            if _unread:
                unread_points.setdefault(zone_idx, []).append(pid)
                continue
            if _zm is None:
                _on = None
            elif _kind == _A_PAD:
                # (as KiCad joins it: wherever the pour meets its copper)
                _on = _zm.pad_pieces(pads[_nth])
            else:
                _c = _zm.query_component(x, y, size=size)
                _on = None if _c is None else (_c,) if _c else ()
            if _on is None:
                if strict_fragments and _zm is not None:
                    # strict view: a model EXISTS but cannot vouch for
                    # this point (out of bbox) -> no credit. This is the
                    # pruned-island over-credit class.
                    continue
                if strict_fragments:
                    # no model at all (no board handed over):
                    # keep the legacy blob but DISCLOSE it -- callers
                    # print a degraded-credit note off the graph flag.
                    _zone_blob_fallback = True
                points_in_zone.append(pid)
            else:
                # (none: the fill provably does not touch this point, no credit)
                for _c in _on:
                    points_by_comp.setdefault(_c, []).append(pid)

        if _unread and unread_points.get(zone_idx):
            unread_pours.append((zone_layer, _why or 'no fill model'))

        # Connect points that share a fill component
        if stable_zone_hubs:
            for _pids in points_by_comp.values():
                _pids.sort(reverse=True)    # the hub: a pad's or via's point
            points_in_zone.sort(reverse=True)
        for _pids in points_by_comp.values():
            joins.join([(_pids[0], pid) for pid in _pids[1:]])
        # Legacy blob: union together and onto the PLANE component (largest),
        # preserving old permissive semantics for unanswerable points.
        _main = _zm.largest_component() if _zm is not None else 0
        if points_in_zone:
            joins.join([(points_in_zone[0], pid) for pid in points_in_zone[1:]])
            if _main in points_by_comp:
                joins.join([(points_by_comp[_main][0], points_in_zone[0])])
        # Representative point for this zone's copper component, so a graph
        # consumer (plane_component_oracle) can tell which component IS the
        # plane vs. a floating same-net island. With the fill model this is
        # the LARGEST component (the plane proper), never an island.
        if _main in points_by_comp:
            zone_repr_id[zone_idx] = points_by_comp[_main][0]
        elif points_in_zone:
            zone_repr_id[zone_idx] = points_in_zone[0]
        elif points_by_comp:
            zone_repr_id[zone_idx] = next(iter(points_by_comp.values()))[0]

    joins.touch()

    # A FILLED board-level graphic conducts across its whole interior (KiCad
    # 10, `conducting_stroke`): a pad, via or track end inside it joins it
    # though it touches no stroke (an inductor pad can lie wholly inside
    # its net's own filled B.Cu gr_poly). Anything reaching the interior
    # from outside crosses the outline, which the stroke rules above already credit, so
    # point containment is the one case left. A circle is tested on its true
    # radius, not the parser's inscribed polygon.
    # Keyed by the ring OBJECT, which every segment of one shape shares (both
    # parse paths build it once per shape): hashing the vertex tuple per
    # segment would cost a many-vertex shape quadratic time on every call.
    _fills = {}
    for seg_idx, seg in enumerate(segments):
        ring = getattr(seg, 'graphic_ring', None)
        if ring and conducting_stroke(seg) is not None:
            _rep = _fills.setdefault((id(ring), seg.layer),
                                     (seg_idx * 2,
                                      getattr(seg, 'graphic_circle', None),
                                      ring))[0]
            joins.join([(_rep, seg_idx * 2)])
    # The net's points per layer are gathered once, not once per shape (a
    # strip of copper art is ~200 filled shapes over ~5,000 points), and a
    # polygon tests only the points in its bounding box: one above, below or
    # right of the box crosses no edge, one left of it crosses an even number
    # (the ring is closed), so the ray cast answers False for all of them.
    # The box is widened in x by far more than the intercept's rounding.
    import numpy as np
    _on_layer = {}
    for (_rid, layer), (_rep, circle, ring) in _fills.items():
        if layer not in _on_layer:
            _on_layer[layer] = joins.points(layer)
        _ids, _xs, _ys = _on_layer[layer][:3]
        if not len(_ids):
            continue
        if circle:
            _cx, _cy, _r = circle
            joins.join([(_rep, pid) for pid, x, y in zip(_ids.tolist(), _xs.tolist(), _ys.tolist()) if math.hypot(x - _cx, y - _cy) <= _r])
            continue
        _ring = np.asarray(ring, dtype=np.float64)
        if len(_ring) < 3:
            continue
        _x0, _y0 = _ring.min(axis=0)
        _x1, _y1 = _ring.max(axis=0)
        _cand = np.flatnonzero((_ys >= _y0) & (_ys <= _y1)
                               & (_xs >= _x0 - 1e-6) & (_xs <= _x1 + 1e-6))
        if not len(_cand):
            continue
        _inside = points_in_polygon_mask(_xs[_cand], _ys[_cand], list(ring))
        joins.join([(_rep, pid) for pid in _ids[_cand[_inside]].tolist()])

    pad_ids, _whose, _pad_layers, pad_roots = joins.pad_points()
    pad_locations = [(pads[k].global_x, pads[k].global_y, layer, pads[k].component_ref) for k, layer in zip(_whose, _pad_layers)]

    # Optional reusable graph for exclusion re-evaluation (see _union note).
    # pad_index_repr maps each input pad's INDEX to a representative point id,
    # so a caller replaying the edges through its own UnionFind can read off
    # per-pad components in the same id space (segment i's endpoints are point
    # ids 2i / 2i+1). Used by the multipoint component grouping (issue #317).
    num_points, pad_repr_id, via_repr_id, via_point_ids, edges = joins.graph() if return_graph or unread_points else (0, {}, {}, {}, [])
    graph = ({'num_points': num_points, 'pad_ids': list(pad_ids),
              'pad_locations': list(pad_locations), 'edges': edges,
              'pad_index_repr': pad_repr_id,
              'via_index_repr': via_repr_id,
              'via_point_ids': via_point_ids,
              'zone_index_repr': dict(zone_repr_id),
              'num_segments': len(segments),
              'strict_fragments': strict_fragments,
              'zone_blob_fallback': _zone_blob_fallback}
             if return_graph else None)

    # Check if all pads are in the same component
    if not pad_ids:
        return {
            'connected': True,
            'num_components': 0,
            'pad_components': {},
            'disconnected_pads': [],
            'unjudged_pads': [],
            'unread_pours': [],
            'message': 'No pads found for this net',
            'debug_info': None,
            'graph': graph,
        }

    unique_roots = set(pad_roots)

    # Find which pads are disconnected from the main group
    root_counts = defaultdict(int)
    for root in pad_roots:
        root_counts[root] += 1
    main_root = max(root_counts.keys(), key=lambda r: root_counts[r])

    disconnected = _open_pads(pad_roots, pad_locations, main_root)
    unjudged = []
    if unread_points and disconnected:
        # (the pads that would hang together were these pours whole)
        whole = UnionFind()
        for a, b in edges:
            whole.union(a, b)
        for pids in unread_points.values():
            for pid in pids[1:]:
                whole.union(pids[0], pid)
        roots = [whole.find(pid) for pid in pad_ids]
        still = _open_pads(roots, pad_locations, Counter(roots).most_common(1)[0][0])
        unjudged = [loc for loc in disconnected if loc not in still]

    # Build debug info if verbose
    debug_info = None
    if verbose and len(unique_roots) > 1:
        # Group all points by component
        components, all_points, point_info = defaultdict(list), [], {}
        pids, xs, ys, sizes, kinds, of, layers = joins.points()
        pids = pids.tolist()
        for pid, root, x, y, size, kind, k, layer in zip(pids, joins.roots(pids), xs.tolist(), ys.tolist(), sizes.tolist(), kinds.tolist(), of.tolist(), layers):
            all_points.append((x, y, layer, pid, size))
            info = point_info[pid] = (_KINDS[kind], k, layer, x, y, *([pads[k].component_ref] if kind == _A_PAD else []))
            components[root].append((x, y, layer, info))

        # For each component, find boundary points (potential disconnection points)
        component_summaries = {}
        for root, points in components.items():
            by_layer = defaultdict(list)
            for x, y, layer, info in points:
                by_layer[layer].append((x, y, info))

            # Summarize component
            summary = {
                'layers': list(by_layer.keys()),
                'points_by_layer': {l: len(pts) for l, pts in by_layer.items()},
                'has_pads': any(info[0] == 'pad' for _, _, _, info in points),
                'has_vias': any(info[0] == 'via' for _, _, _, info in points),
                'sample_points': [(x, y, layer, info[0]) for x, y, layer, info in points[:10]]
            }
            component_summaries[root] = summary

        debug_info = {
            'components': component_summaries,
            'component_points': dict(components),  # Raw points by component for gap analysis
            'main_root': main_root,
            'all_points': all_points,
            'point_info': point_info,
            'segments': segments,
            'vias': vias
        }

    return {
        'connected': len(unique_roots) == 1,
        'num_components': len(unique_roots),
        'pad_components': dict(zip(pad_locations, pad_roots)),
        'disconnected_pads': disconnected,
        'unjudged_pads': unjudged,
        'unread_pours': unread_pours if unjudged else [],
        'message': None,
        'debug_info': debug_info,
        'graph': graph,
    }


# id(graph['edges']) -> (edges list, (E, 2) int64 array). The list is held so
# its id stays unique while cached; graphs are never mutated after building.
_EDGES_NP_CACHE: Dict[int, Tuple[list, "np.ndarray"]] = {}
_EDGES_NP_CAP = 32


def _edges_array(edges):
    hit = _EDGES_NP_CACHE.get(id(edges))
    if hit is not None and hit[0] is edges and len(hit[1]) == len(edges):
        return hit[1]
    import numpy as np
    if edges:
        arr = np.array(edges, dtype=np.int64).reshape(-1, 2)
    else:
        arr = np.empty((0, 2), dtype=np.int64)
    if len(_EDGES_NP_CACHE) >= _EDGES_NP_CAP:
        _EDGES_NP_CACHE.pop(next(iter(_EDGES_NP_CACHE)))
    _EDGES_NP_CACHE[id(edges)] = (edges, arr)
    return arr


def _analyze_conn_labels(graph, excl, excluded, excluded_vias):
    """analyze_conn_excluding without return_uf: the union-find runs in Rust
    (grid_router.component_labels) over the cached edge array. Union-find
    sets are the connected components of the kept edges whatever the union
    order, and below only label EQUALITY is used -- unique counts and the
    main root as the first-seen pad component with the most pads -- so the
    result equals the Python union-find's exactly."""
    import numpy as np
    from routing_utils import _kernels
    component_labels = _kernels().component_labels
    pad_ids = graph['pad_ids']
    pad_locations = graph['pad_locations']
    if not pad_ids:
        return {'connected': True, 'num_components': 0, 'disconnected_pads': [],
                'num_copper_components': 0}
    q = list(pad_ids)
    for j, vid in graph.get('via_index_repr', {}).items():
        if j not in excluded_vias:
            q.append(vid)
    n_segs_total = graph.get('num_segments', 0)
    q.extend(2 * i_ for i_ in range(n_segs_total) if i_ not in excluded)
    num_points = graph.get('num_points')
    if num_points is None:
        num_points = max(max(q), max(excl, default=-1),
                         max((max(a, b) for a, b in graph['edges']),
                             default=-1)) + 1
    # The Python union-find ignores an excluded id outside the graph; the
    # kernel refuses one.
    excl = [v for v in excl if 0 <= v < num_points]
    labels = component_labels(
        int(num_points), _edges_array(graph['edges']),
        np.fromiter(excl, dtype=np.int64, count=len(excl)),
        np.asarray(q, dtype=np.int64)).tolist()
    pad_roots = labels[:len(pad_ids)]
    unique_roots = set(pad_roots)
    root_counts = defaultdict(int)
    for r in pad_roots:
        root_counts[r] += 1
    main_root = max(root_counts.keys(), key=lambda r: root_counts[r])
    disconnected = _open_pads(pad_roots, pad_locations, main_root)
    return {'connected': len(unique_roots) == 1,
            'num_components': len(unique_roots),
            'disconnected_pads': disconnected,
            'num_copper_components': len(set(labels))}


def analyze_conn_excluding(graph: Dict, excluded_seg_indices=(),
                           excluded_via_indices=(), return_uf: bool = False) -> Dict:
    """Re-evaluate net connectivity from a prebuilt graph (check_net_connectivity
    with return_graph=True) with some segments EXCLUDED, WITHOUT rebuilding the
    expensive spatial graph (#263).

    excluded_seg_indices index into the ORIGINAL segments list. Segment i's two
    endpoint points are ids 2i, 2i+1; excluding it drops every edge that touches
    them (its own start<->end union and any adjacency/T-junction/pad union to its
    endpoints), leaving those points isolated -- harmless, since only PAD roots
    decide connectivity. excluded_via_indices (#1063) does the same for vias,
    by index into the ORIGINAL vias list: every per-layer point of the via drops
    out, so a removal pass can grade "these segments AND the vias they leave
    dangling" in one evaluation. Returns {connected, num_components,
    disconnected_pads, num_copper_components}, matching check_net_connectivity
    on the reduced copper; ``return_uf`` adds the reduced state's union-find
    under 'uf', in the graph's point-id space (#1227).

    Caveat: this reuses the point set / copper-layer set built from the FULL
    segment list, so it diverges from a true recompute only if excluding a
    segment empties a copper layer (which would shrink a via/pad's layer span) --
    never the case on a plane net with zones + many segments per layer. Callers
    that need a hard guarantee should equivalence-check against a real recompute.
    """
    excl = set()
    for i in excluded_seg_indices:
        excl.add(2 * i)
        excl.add(2 * i + 1)
    excluded_vias = set(excluded_via_indices)
    if excluded_vias:
        vpids = graph.get('via_point_ids')
        if vpids is None:
            raise ValueError('analyze_conn_excluding: this graph records no '
                             'via point ids, so a via cannot be excluded')
        for j in excluded_vias:
            excl.update(vpids.get(j, ()))
    if not return_uf:
        return _analyze_conn_labels(graph, excl, set(excluded_seg_indices),
                                    excluded_vias)
    uf = UnionFind()
    for a, b in graph['edges']:
        if a in excl or b in excl:
            continue
        uf.union(a, b)
    pad_ids = graph['pad_ids']
    pad_locations = graph['pad_locations']
    if not pad_ids:
        return {'connected': True, 'num_components': 0, 'disconnected_pads': [],
                'num_copper_components': 0, **({'uf': uf} if return_uf else {})}
    pad_roots = [uf.find(pid) for pid in pad_ids]
    unique_roots = set(pad_roots)
    # Copper components over ALL points (pads + vias + non-excluded segment
    # endpoints): 'num_components' below is PAD components only, which lets
    # a removal strand a pad-less sliver unnoticed (castor POLLUX_SUB_IN's
    # 28um dangle, 0708d). Consumers that must not create islands or stubs
    # gate on this count instead. (#1063: this was computed here from 0708d
    # on, but never RETURNED -- so the island gate in collapse_strict_redundant
    # and check_weird compared the .get() default 1 against itself and could
    # never fire.)
    excluded = set(excluded_seg_indices)
    copper_roots = set(unique_roots)
    for j, vid in graph.get('via_index_repr', {}).items():
        if j in excluded_vias:
            continue
        copper_roots.add(uf.find(vid))
    n_segs_total = graph.get('num_segments', 0)
    for i_ in range(n_segs_total):
        if i_ in excluded:
            continue
        copper_roots.add(uf.find(2 * i_))
    root_counts = defaultdict(int)
    for r in pad_roots:
        root_counts[r] += 1
    main_root = max(root_counts.keys(), key=lambda r: root_counts[r])
    disconnected = _open_pads(pad_roots, pad_locations, main_root)
    return {'connected': len(unique_roots) == 1,
            'num_components': len(unique_roots),
            'disconnected_pads': disconnected,
            'num_copper_components': len(copper_roots),
            **({'uf': uf} if return_uf else {})}


def find_gap_between_components(debug_info: Dict, tolerance: float) -> Optional[Dict]:
    """Analyze debug info to find where the gap is between disconnected components.

    Returns information about the likely disconnection point.
    """
    if not debug_info:
        return None

    component_summaries = debug_info['components']
    component_points = debug_info.get('component_points', {})
    all_points = debug_info['all_points']
    segments = debug_info['segments']
    vias = debug_info['vias']

    if len(component_points) < 2:
        return None

    # Find the closest points between different components
    min_dist = float('inf')
    gap_info = None

    roots = list(component_points.keys())
    for i, root1 in enumerate(roots):
        for root2 in roots[i+1:]:
            for pt1 in component_points[root1]:
                x1, y1, l1, info1 = pt1[0], pt1[1], pt1[2], pt1[3]
                for pt2 in component_points[root2]:
                    x2, y2, l2, info2 = pt2[0], pt2[1], pt2[2], pt2[3]
                    # Only compare points on the same layer (that's where connections happen)
                    if l1 != l2:
                        continue
                    dist = math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
                    if dist < min_dist:
                        min_dist = dist
                        info1_type = info1[0] if isinstance(info1, tuple) else info1
                        info2_type = info2[0] if isinstance(info2, tuple) else info2
                        gap_info = {
                            'distance': dist,
                            'point1': (x1, y1, l1, info1_type),
                            'point2': (x2, y2, l2, info2_type),
                            'component1_root': root1,
                            'component2_root': root2
                        }

    # Also find if there are points on different layers at the same position
    # (missing via situation)
    for root1 in roots:
        for root2 in roots:
            if root1 >= root2:
                continue
            for pt1 in component_points[root1]:
                x1, y1, l1, info1 = pt1[0], pt1[1], pt1[2], pt1[3]
                for pt2 in component_points[root2]:
                    x2, y2, l2, info2 = pt2[0], pt2[1], pt2[2], pt2[3]
                    if l1 == l2:
                        continue
                    if abs(x1 - x2) < tolerance and abs(y1 - y2) < tolerance:
                        # Points at same position but different layers and not connected
                        info1_type = info1[0] if isinstance(info1, tuple) else info1
                        info2_type = info2[0] if isinstance(info2, tuple) else info2
                        return {
                            'type': 'missing_via',
                            'position': (x1, y1),
                            'layers': [l1, l2],
                            'point1_type': info1_type,
                            'point2_type': info2_type,
                            'message': f"Gap at ({x1:.3f}, {y1:.3f}): {info1_type} on {l1} not connected to {info2_type} on {l2}"
                        }

    if gap_info:
        gap_info['type'] = 'gap_on_layer'
        gap_info['message'] = (
            f"Nearest gap: {gap_info['distance']:.3f}mm on {gap_info['point1'][2]} between "
            f"{gap_info['point1'][3]} at ({gap_info['point1'][0]:.3f}, {gap_info['point1'][1]:.3f}) and "
            f"{gap_info['point2'][3]} at ({gap_info['point2'][0]:.3f}, {gap_info['point2'][1]:.3f})"
        )

    return gap_info


def read_jumper_declarations(pcb_file: str) -> Dict[str, object]:
    """{footprint key: True | [set of pad numbers, ...]} for every footprint
    that declares pads joined INSIDE the part (#1405): ``True`` for
    ``(duplicate_pad_numbers_are_jumpers yes)`` (every same-number pad is one
    conductor) and the groups of ``(jumper_pad_groups ("1" "2") ...)``.
    Footprints declaring neither are absent. {} when the file cannot be read
    -- an undeclared jumper is a pad group nothing joins."""
    try:
        from kicad_parser import iter_footprint_blocks
        with open(pcb_file, encoding='utf-8', errors='replace') as fh:
            content = fh.read()
    except Exception:                                        # noqa: BLE001
        return {}
    out: Dict[str, object] = {}
    for _s, _e, text, _raw, key in iter_footprint_blocks(content):
        head = re.split(r'\((?:pad|fp_|zone|model)\b', text, maxsplit=1)[0]
        if re.search(r'\(duplicate_pad_numbers_are_jumpers\s+yes\)', head):
            out[key] = True
            continue
        m = re.search(r'\(jumper_pad_groups\b((?:\s*\([^()]*\))+)\s*\)', head)
        if m:
            groups = [set(re.findall(r'"([^"]*)"', g))
                      for g in re.findall(r'\(([^()]*)\)', m.group(1))]
            groups = [g for g in groups if len(g) >= 2]
            if groups:
                out[key] = groups
    return out


def pads_on_one_footprint(pads) -> bool:
    """True when every pad belongs to ONE footprint (#1405).

    KiCad auto-names a no-connect pin's net after its part and pin
    ('unconnected-(J1-SHIELD-PadS1)'), so an 'unconnected-*' net with several
    pads on one footprint is that part's same-number pads (shield tabs, a
    reversible footprint's doubled pins, a module's castellation and hole) --
    a connection KiCad asks for. Pads on SEVERAL footprints share such a net
    only by a name collision (copies of one board panelised with one set of
    references): the pins are separate no-connects, and joining them would
    lay copper between the copies."""
    return len({p.component_ref for p in pads}) <= 1


def pads_joined_inside_parts(pads, declarations: Dict[str, object]) -> bool:
    """True when every pad of a net belongs to ONE conductor through the
    footprints' own jumper declarations (#1405) -- the only way a net with
    no copper at all is already connected, as KiCad's connectivity sees it.
    A pad of a footprint that declares nothing joins nothing."""
    if len(pads) < 2:
        return True
    parent = list(range(len(pads)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(len(pads)):
        for j in range(i + 1, len(pads)):
            a, b = pads[i], pads[j]
            if a.component_ref != b.component_ref:
                continue
            decl = declarations.get(a.component_ref)
            if decl is True:
                same = a.pad_number == b.pad_number
            elif decl:
                same = any(a.pad_number in g and b.pad_number in g for g in decl)
            else:
                same = False
            if same:
                parent[find(i)] = find(j)
    return len({find(i) for i in range(len(pads))}) == 1


def as_drawn_said(as_drawn: Dict) -> List[str]:
    """run_connectivity_check's AS_DRAWN in words, one line for each reason: the
    nets no route can join, for whoever reads KiCad's count of unconnected ones."""
    def listed(nets, places=True, most=8):
        one = lambda n: n + (f" ({', '.join(as_drawn[n]['at'][:2])}{', ...' if len(as_drawn[n]['at']) > 2 else ''})"   # noqa: E731
                             if places and as_drawn[n]['at'] else '')
        return ', '.join(map(one, nets[:most])) + (f" and {len(nets) - most} more" if len(nets) > most else '')
    by = {}
    for n in sorted(as_drawn):
        by.setdefault(as_drawn[n]['why'], []).append(n)
    out = []
    if 'overlap' in by:
        out.append(f"No track can join all of {listed(by['overlap'])}: as the board is drawn, a pad of theirs lies on another net's, and each track to it would be a short")
    if 'off_board' in by:
        out.append(f"No track can join all of {listed(by['off_board'])}: the pads named lie beside the board")
    if 'boards' in by:
        out.append(f"Whole on each board of this file, and no track runs from one board to another: {listed(by['boards'], places=False)}")
    if 'no_connect' in by:
        out.append(f"KiCad links {len(by['no_connect'])} net(s) of pins that the schematic leaves unconnected, for several parts share their names: nothing is to be joined there")
    return out


def run_connectivity_check(pcb_file: str, net_patterns: Optional[List[str]] = None,
                           tolerance: float = 0.02, quiet: bool = False,
                           verbose: bool = False, component: Optional[str] = None,
                           routed_only: bool = False, pcb_data=None,
                           as_drawn: Optional[Dict] = None) -> List[Dict]:
    """Run connectivity checks on the PCB file.

    Args:
        pcb_file: Path to the KiCad PCB file
        net_patterns: Optional list of net name patterns (fnmatch style) to check.
        tolerance: Minimum connection tolerance in mm (default: 0.02mm)
        quiet: If True, only print a summary line unless there are issues
        verbose: If True, show detailed info about where breaks are
        component: Optional component reference to filter nets (e.g., "U1")
        routed_only: If True, only check routed nets (skip unrouted net detection)
        as_drawn: a dict, filled with the nets that count as joined here though
            KiCad links them, because the board as it is drawn lets nothing
            join them: {net: {'why': 'overlap' (a pad lies on another net's),
            'off_board' (its missing pads lie beside the board), 'boards' (it
            runs between separate boards of the file) or 'no_connect' (one
            auto-name on several parts' unconnected pins), 'at': [the places]}}.
            `as_drawn_said` has them in words

    Returns:
        List of connectivity issues found
    """
    if quiet and (net_patterns or component):
        # Print a brief summary line in quiet mode
        desc = ', '.join(net_patterns) if net_patterns else f"component {component}"
        print(f"Checking {desc} for connectivity...", end=" ", flush=True)
    elif not quiet:
        print(f"Loading {pcb_file}...")

    if pcb_data is None:
        pcb_data = parse_kicad_pcb(pcb_file)

    if not quiet:
        total_pads = sum(len(pads) for pads in pcb_data.pads_by_net.values())
        zone_info = f", {len(pcb_data.zones)} zones" if pcb_data.zones else ""
        print(f"Found {len(pcb_data.segments)} segments, {len(pcb_data.vias)} vias, {total_pads} pads{zone_info}")

    # Group segments by net
    segments_by_net = defaultdict(list)
    for seg in pcb_data.segments:
        segments_by_net[seg.net_id].append(seg)

    # Group vias by net
    vias_by_net = defaultdict(list)
    for via in pcb_data.vias:
        vias_by_net[via.net_id].append(via)

    # Group zones by net
    zones_by_net = defaultdict(list)
    for zone in pcb_data.zones:
        zones_by_net[zone.net_id].append(zone)

    # Use existing pads_by_net from pcb_data
    pads_by_net = pcb_data.pads_by_net

    # Filter by component if specified
    component_net_ids = None
    if component:
        # Shared with route.py via net_queries (#537): a checker that resolved
        # --component differently from the router would be verifying a different
        # set of nets than the one that was routed.
        #
        # This also drops net 0 from the component's net set, which the local
        # loop used to include. Net 0 is the no-net pseudo-net (#497): on a board
        # that carries it in `nets`, --component graded it as a real net and
        # reported every no-net pad on the part as "disconnected" -- interf_u
        # --component U9 shipped a phantom "(net 0): 6 disconnected components".
        # Every path now skips net 0 by id/name below (#1180).
        from net_queries import nets_for_components
        component_net_ids = set(nets_for_components(pcb_data, [component]).net_ids)
        if not quiet:
            print(f"Found {len(component_net_ids)} nets on component {component}")

    # Determine which nets to check
    nets_to_check = []
    on_pour_alone = set()  # those of them with a pour and no track or via
    _jumpers = None
    for net_id, net_info in pcb_data.nets.items():
        # Net 0 is the no-net pseudo-net, never a net to connect (#1180). Its
        # "has copper" test used to exclude it, until #908 parsed footprint
        # copper (solder-jumper bridges, a SOT89 tab) as net-0 segments: on a
        # KiCad 9 file, whose parse keeps nets[0], every no-net pad then read as
        # a disconnected component, and a `--nets '*'` pattern matched its
        # empty name the same way. Same guard as the unrouted loop below.
        if net_id == 0 or not net_info.name:
            continue
        # Filter by component if specified
        if component_net_ids is not None and net_id not in component_net_ids:
            continue

        if net_patterns:
            if matches_any_pattern(net_info.name, net_patterns):
                nets_to_check.append((net_id, net_info.name))
        elif component_net_ids is not None:
            # Component specified but no patterns - check all component nets with segments or pads
            if net_id in segments_by_net or net_id in pads_by_net:
                nets_to_check.append((net_id, net_info.name))
        else:
            # Only check nets that have copper (segments, or vias -- a via alone
            # can bridge opposite-layer pads it overlaps, issue #285) and pads
            if (net_id in segments_by_net or net_id in vias_by_net) and net_id in pads_by_net:
                nets_to_check.append((net_id, net_info.name))
            elif net_id in zones_by_net and net_id in pads_by_net:
                # ... or a pour: its fill alone joins the pads, and may leave
                # one off. Not where the parts themselves declare every pad
                # joined (#1405).
                if _jumpers is None:
                    _jumpers = read_jumper_declarations(pcb_file)
                if not (_jumpers and pads_joined_inside_parts(
                        pads_by_net[net_id], _jumpers)):
                    nets_to_check.append((net_id, net_info.name))
                    on_pour_alone.add(net_id)

    # Multi-board files (a panel / module + control board drawn as separate
    # Edge.Cuts outlines, e.g. len42_filter2, #479): a net whose pads span two
    # outlines can NEVER be copper-joined across them -- the link is a
    # board-to-board connector mated at assembly. Grade such nets PER OUTLINE:
    # within each outline the net's pads must be connected; the inter-board
    # edge is free. Single-outline boards (the overwhelming majority) are
    # untouched.
    _outlines = pcb_data.board_info.board_outlines or []
    if len(_outlines) < 2:
        _outlines = None

    def _which_outline(px, py):
        if _outlines:
            for _oi, _poly in enumerate(_outlines):
                if point_in_polygon(px, py, _poly):
                    return _oi
        return None

    skipped_cross_board = []
    # #291: a pad off the board outline is unreachable -- every routing pass
    # drops it (connectivity.drop_off_board_pads). A net whose on-board pads
    # are complete is missing only links no copper can ever make, so it is
    # named in its own bucket instead of counting as an open net.
    from check_drc import make_off_board_test
    _off_board = make_off_board_test(pcb_data.board_info)
    skipped_off_board = []
    # #659: a net KiCad reports open only where net-tagged copper ART touches
    # none of its other copper. KiCad conducts through art and links every
    # cluster, so the open is real; a route step gives such an island a
    # terminal (art_terminals), so it is ROUTABLE and counts as open. Named on
    # a line of its own, as the shape of open it is.
    open_art = []

    def _on_board(pads):
        return pads if _off_board is None else [
            p for p in pads if not _off_board(p.global_x, p.global_y)]

    # Find unrouted nets (pads but no segments) unless routed_only
    unrouted_nets = []
    skipped_noconnect = 0
    skipped_noconnect_multi = []  # (name, pad_count): >=2 pads, now counted OPEN (#1405)
    skipped_noconnect_shared = []  # (name, footprints): one auto-name on several parts
    if not routed_only:
        copper_layers = pcb_data.board_info.copper_layers or ['F.Cu', 'B.Cu']
        for net_id, net_info in pcb_data.nets.items():
            # Net 0 (empty name) is the unconnected catch-all, not a real net.
            # Do NOT skip power nets by name (issue #92): a power net is only
            # "fine when unrouted" if a zone actually covers it, which the
            # has_zones check below decides. urchin's +3V3 had no plane on this
            # board and was wrongly hidden by the old hardcoded name list.
            if not net_info.name:
                continue
            # Filter by component if specified
            if component_net_ids is not None and net_id not in component_net_ids:
                continue
            # Filter by pattern if specified
            if net_patterns and not matches_any_pattern(net_info.name, net_patterns):
                continue
            # Check if net has pads but no copper at all. A net with VIAS but no
            # segments is NOT automatically unrouted (issue #285, icepi_zero's
            # USB-C CC2 nets): a single via can legitimately bridge two
            # opposite-layer pads it physically overlaps (via-in-pad), and the
            # per-net union-find below is via/pad-shape aware -- let it decide.
            has_pads = net_id in pads_by_net and len(pads_by_net[net_id]) >= 2
            has_segments = net_id in segments_by_net
            has_vias = net_id in vias_by_net
            has_zones = net_id in zones_by_net
            if has_pads and not has_segments and not has_zones and not has_vias:
                # A net whose pads all overlap (e.g. a castellated module's
                # co-located TH+SMD pad pairs) is already connected (issue #92).
                if _net_pads_connected_by_overlap(pads_by_net[net_id], copper_layers):
                    continue
                # Pads a footprint DECLARES jumpered (duplicate_pad_numbers_are_
                # jumpers / jumper_pad_groups) are one conductor inside the
                # part: no copper is needed to connect them (#1405).
                if _jumpers is None:
                    _jumpers = read_jumper_declarations(pcb_file)
                if _jumpers and pads_joined_inside_parts(pads_by_net[net_id],
                                                         _jumpers):
                    if net_info.name.lower().startswith('unconnected-') \
                            and not net_patterns:
                        skipped_noconnect += 1
                    continue
                # KiCad auto-named no-connects sharing one net (USB shield
                # tabs: 'unconnected-(J1-SHIELD-PadS1)' spanning 4 pads, a
                # JST-SH's two MP tabs). #479 skipped them all, because
                # human-routed references leave them unrouted -- and KiCad's
                # own DRC reports every one of them unconnected (#1405), so
                # a board passing here shipped a "missing connection" in
                # every grader that reads this. They are open nets like any
                # other, unless the footprint DECLARES its same-number pads
                # joined (duplicate_pad_numbers_are_jumpers /
                # jumper_pad_groups), in which case nothing is left to
                # route. An explicit --nets pattern always checked them.
                if not net_patterns and net_info.name.lower().startswith('unconnected-'):
                    if not pads_on_one_footprint(pads_by_net[net_id]):
                        # one auto-name shared by several parts' no-connect
                        # pins (copies with one set of references): nothing
                        # to connect, as before #1405
                        skipped_noconnect += 1
                        skipped_noconnect_shared.append(
                            (net_info.name, len({p.component_ref for p in
                                                 pads_by_net[net_id]})))
                        continue
                    skipped_noconnect_multi.append(
                        (net_info.name, len(pads_by_net[net_id])))
                # Multi-board: only an outline holding >=2 of the net's pads
                # has anything routable. A one-pad-per-board net is purely a
                # board-to-board link -- nothing on either board to route.
                if _outlines:
                    _counts = {}
                    for _p in pads_by_net[net_id]:
                        _oi = _which_outline(_p.global_x, _p.global_y)
                        _counts[_oi] = _counts.get(_oi, 0) + 1
                    if max(_counts.values()) <= 1:
                        skipped_cross_board.append(net_info.name)
                        continue
                if len(_on_board(pads_by_net[net_id])) < 2:
                    skipped_off_board.append(net_info.name)
                    continue
                unrouted_nets.append((net_id, net_info.name, len(pads_by_net[net_id])))

    # A scope that matched NOTHING is not a clean board. This printed
    # `Checking 0 nets matching: [...]` and then went on to
    # `ALL NETS FULLY CONNECTED!` and exit 0 -- so a typo'd or shell-mangled
    # --nets turned the instrument the project says to always run before
    # calling a route clean into a rubber stamp, invisible to `&&` and to
    # `set -e`. Found live when a shell rewrote `/IO_Banks/Z0` into a Windows
    # path. Same failure mode as the oracle branch ~200 lines below, which was
    # already fixed there.
    if (net_patterns or component) and not nets_to_check:
        _what = []
        if net_patterns:
            _what.append(f"--nets {net_patterns}")
        if component:
            _what.append(f"component {component}")
        print(f"ERROR: {' and '.join(_what)} matched NO nets on this board. "
              f"That is a scope that selected nothing, not a board that is "
              f"connected -- refusing to report a result. Check the pattern "
              f"(a leading '/' is rewritten by some shells; MSYS_NO_PATHCONV=1 "
              f"on Git Bash), or drop the flag to check every net.",
              file=sys.stderr)
        # Returned as an issue rather than an exit code: this function's
        # contract is List[Dict] and library callers unpack it. main() maps
        # `scope_error` to exit 2, which is distinct from 1 ("found real
        # problems") so a caller can tell a bad scope from a bad board.
        return [{'scope_error': True, 'net_patterns': net_patterns,
                 'component': component,
                 'description': 'the requested scope matched no nets'}]

    if not quiet:
        if net_patterns and component:
            print(f"Checking {len(nets_to_check)} nets on {component} matching: {net_patterns}")
        elif net_patterns:
            print(f"Checking {len(nets_to_check)} nets matching: {net_patterns}")
        elif component:
            print(f"Checking {len(nets_to_check)} nets on component {component}")
        else:
            print(f"Checking {len(nets_to_check)} routed nets")
        if skipped_noconnect:
            print(f"  Skipped {skipped_noconnect} no-connect net(s) "
                  f"('unconnected-*') nothing needs to join: pads the "
                  f"footprint declares joined (jumper pads), or separate "
                  f"parts' pins under one auto-name; pass --nets to check them")
        if skipped_noconnect_shared:
            _lst = ', '.join(f"'{n}' ({c} parts)"
                             for n, c in sorted(skipped_noconnect_shared)[:6])
            print(f"  {len(skipped_noconnect_shared)} of them share one "
                  f"auto-named net across several parts' no-connect pins "
                  f"(copies with one set of references), so nothing joins "
                  f"them: {_lst}")
        if skipped_noconnect_multi:
            _lst = ', '.join(f"'{n}' ({c} pads)"
                             for n, c in sorted(skipped_noconnect_multi)[:8])
            print(f"  {len(skipped_noconnect_multi)} 'unconnected-*' net(s) "
                  f"with >=2 pads and no copper are counted OPEN, as KiCad "
                  f"counts them: {_lst}. Route them by naming them in --nets, "
                  f"or have the footprint declare the pads jumpered "
                  f"(#1405).")
        if _outlines:
            print(f"  Multi-board file: {len(_outlines)} board outlines; "
                  f"nets graded per outline (board-to-board links exempt)")

    issues = []

    # Report unrouted nets as issues
    for net_id, net_name, num_pads in unrouted_nets:
        issues.append({
            'net_id': net_id,
            'net_name': net_name,
            'num_segments': 0,
            'num_vias': 0,
            'num_pads': num_pads,
            'num_components': num_pads,  # Each pad is its own component
            'disconnected_pads': [],
            'unrouted': True,
            'message': f'Unrouted net with {num_pads} pads'
        })

    for net_id, net_name in nets_to_check:
        segments = segments_by_net.get(net_id, [])
        vias = vias_by_net.get(net_id, [])
        pads = pads_by_net.get(net_id, [])
        zones = zones_by_net.get(net_id, [])

        result = check_net_connectivity(net_id, segments, vias, pads, zones, tolerance, verbose=verbose,
                                        pcb_data=pcb_data)

        # Multi-board: the net is complete when each outline's pads share one
        # connected component -- the only missing edges then run between
        # outlines, where no copper can ever go (net_break_within_outlines).
        if not result['connected'] and _outlines:
            _broken, _ = net_break_within_outlines(pcb_data, result)
            if not _broken:
                skipped_cross_board.append(net_name)
                continue

        if not result['connected']:
            _onb = _on_board(pads)
            if len(_onb) < len(pads) and (
                    len(_onb) < 2 or check_net_connectivity(
                        net_id, segments, vias, _onb, zones, tolerance,
                        pcb_data=pcb_data)['connected']):
                skipped_off_board.append(net_name)
                continue

        if not result['connected']:
            issue = {
                'net_id': net_id,
                'net_name': net_name,
                'num_segments': len(segments),
                'num_vias': len(vias),
                'num_pads': len(pads),
                'num_components': result['num_components'],
                'disconnected_pads': result['disconnected_pads'],
                'message': result.get('message'),
                'debug_info': result.get('debug_info')
            }
            if result['unjudged_pads']:
                # (KiCad's refill below has the last word on it, where it runs)
                issue['unjudged_pads'] = result['unjudged_pads']
                issue['unread_pours'] = result['unread_pours']

            # Analyze the gap
            if verbose and result.get('debug_info'):
                gap = find_gap_between_components(result['debug_info'], tolerance)
                if gap:
                    issue['gap_info'] = gap

            issues.append(issue)

    # A net the BOARD makes unroutable: a pad of it already shorted to another
    # net as drawn (`check_pads.pads_shorted_as_drawn`, route.py's
    # `unroutable_as_designed`: another net's pad on it, or another part's
    # copper) can be joined by no copper without that short. A net complete
    # without such pads, or holding fewer than two others, is named apart.
    # check_drc grades the short itself, so one the router or a placement step
    # made is still counted there.
    skipped_overlap = []
    if issues:
        from check_pads import pads_shorted_as_drawn
        _rows = pads_shorted_as_drawn(pcb_data, {i['net_id'] for i in issues})
        _by_net = {}
        for _r in _rows:
            _by_net.setdefault(_r['net'], {}).setdefault(_r['pad'], _r['foreign'])
        _kept = []
        for _i in issues:
            _shorted = _by_net.get(_i['net_name'])
            if _shorted:
                _nid = _i['net_id']
                _rest = [p for p in _on_board(pads_by_net.get(_nid, []))
                         if f"{p.component_ref}.{p.pad_number}" not in _shorted]
                if len(_rest) < 2 or check_net_connectivity(
                        _nid, segments_by_net.get(_nid, []),
                        vias_by_net.get(_nid, []), _rest,
                        zones_by_net.get(_nid, []), tolerance,
                        pcb_data=pcb_data)['connected']:
                    skipped_overlap.append((_i['net_name'], sorted(
                        f"{a} x {b}" for a, b in _shorted.items())))
                    continue
            _kept.append(_i)
        issues[:] = _kept

    if skipped_cross_board and not quiet:
        print(f"  {len(skipped_cross_board)} net(s) complete within each board "
              f"outline (only board-to-board links missing): "
              f"{', '.join(sorted(skipped_cross_board))}")
    if skipped_off_board and not quiet:
        print(f"  {len(skipped_off_board)} net(s) complete on the board "
              f"(only pads OFF the board outline missing, #291): "
              f"{', '.join(sorted(skipped_off_board))}")
    if skipped_overlap and not quiet:
        print(f"  {len(skipped_overlap)} net(s) open only at pads the design "
              f"shorts to another net (unroutable as designed: no route can "
              f"join them without the short): "
              + '; '.join(f"{n} ({', '.join(ps[:3])}"
                          f"{', ...' if len(ps) > 3 else ''})"
                          for n, ps in sorted(skipped_overlap)))

    # KiCad reconciliation for ZONE-BACKED nets, BOTH directions. Signal nets
    # keep pure copper grading; KICAD_NO_GRADE_RECONCILE=1 disables for A/B.
    #
    # Forward (quantization phantoms): the fill model's ~0.05mm raster
    # provably cannot hold a legal fill corridor narrower than ~3 cells, so a
    # pour-connected net can grade split here while KiCad's exact polygon
    # fill connects it (quickfeather GND: one 0.17mm corridor). An incomplete
    # net that OWNS a zone with zero KiCad unconnected links is reclassified
    # connected (reported, not silent).
    #
    # Reverse (refill divergence): a net this grading passed -- or never
    # graded at all: copper with no pad -- while KiCad's refill still demands
    # links. A net on its pour alone rests on the modelled fill and nothing
    # else, so KiCad's answer replaces ours for it. Causes: the refill
    # regrowing at a looser clearance than the fill the router verified,
    # pad-less copper clusters (a dangling via) invisible to pads-only
    # grading (KiCad demands links between ALL copper clusters -- the
    # island-semantics fixtures), or capsule-tolerance credit KiCad's exact
    # geometry rejects. Eligible: owns a zone, or has copper on the board;
    # the deliberate exemptions (cross-board links, auto-named no-connects)
    # stay exempt. Without this direction those ship silently and only
    # surface when the user opens KiCad (eth_tap BOOT0 class). The whole
    # reconcile still gates on the board having zones at all, so zone-less
    # synthetic/unit boards never pay the kicad-cli call.
    _zone_issue_ids = {i['net_id'] for i in issues
                       if any(z.net_id == i['net_id'] for z in pcb_data.zones)}
    # #654: this block used to print ONLY when it CHANGED something, so
    # "ran and agreed", "skipped -- no kicad-cli", "disabled" and "not
    # applicable" were one indistinguishable silence -- and a run that never
    # cross-checked still ended `ALL NETS FULLY CONNECTED!` / exit 0. That is
    # exactly the ambiguity the cross-check exists to remove, and resolving it
    # cost a hand call to kicad_unconnected() mid-campaign. Every path below
    # now records a state, and exactly ONE status line is printed after the
    # block, so a zone-backed verdict can be trusted or distrusted from the
    # report alone.
    _recon = {'state': 'not_applicable', 'links': 0, 'reclass': 0,
              'kicad_only': 0, 'detail': ''}
    if not pcb_data.zones:
        _recon['detail'] = 'board has no zones'
    elif os.environ.get('KICAD_NO_GRADE_RECONCILE'):
        _recon['state'] = 'disabled'
        _recon['detail'] = 'KICAD_NO_GRADE_RECONCILE is set'
    if pcb_data.zones and not os.environ.get('KICAD_NO_GRADE_RECONCILE'):
        try:
            from kicad_oracle import find_kicad_cli, kicad_unconnected
            _cli = find_kicad_cli()
            _links = kicad_unconnected(pcb_file, _cli, count_first=True) if _cli else None
            if _links is None:
                # kicad_unconnected() returns None for a missing CLI, a DRC
                # timeout (ORACLE_DRC_TIMEOUT 240s), a bad return code, or
                # unreadable JSON; only the timeout prints anything of its own.
                _recon['state'] = 'did_not_run'
                _recon['detail'] = ('kicad-cli not found' if not _cli else
                                    'the oracle returned nothing -- DRC '
                                    'timeout, bad exit, or unreadable output')
            if _links is not None:
                _recon['state'] = 'ran'
                _recon['links'] = len(_links)
                _linked_nets = {lk[0] for lk in _links}
                # A net this check could not judge (no model of its pour) is
                # KiCad's to judge: its row, or none, replaces ours.
                for _i in [i for i in issues if i.get('unjudged_pads')]:
                    issues.remove(_i)
                    _nl = sum(lk[0] == _i['net_name'] for lk in _links)
                    print(f"  {_i['net_name']}: no fill model of its pour on "
                          f"{', '.join(l for l, _w in _i['unread_pours'])}: KiCad's "
                          f"refill finds {f'{_nl} link(s) open' if _nl else 'it joined'}")
                _reclass = [i for i in issues
                            if i['net_id'] in _zone_issue_ids
                            and i['net_name'] not in _linked_nets]
                if _reclass:
                    _recon['reclass'] = len(_reclass)
                    issues[:] = [i for i in issues if i not in _reclass]
                    _names = ', '.join(i['net_name'] for i in _reclass)
                    print(f"  {len(_reclass)} zone-backed net(s) reclassified "
                          f"CONNECTED by KiCad refill (fill-model "
                          f"quantization): {_names}")
                # Reverse direction: KiCad-only unconnected, within the
                # graded scope (pattern/component filters honored).
                #
                # Multi-outline boards: a link from one board to another is
                # left out (between_boards_test) -- the pad-based per-outline
                # exemption never sees PAD-LESS pours (g474 Earth, len42 GND).
                _exact_g = {}

                def _exact_islands():
                    if 'map' not in _exact_g:
                        _exact_g['map'] = None
                        from kicad_exact_fill import refill_islands
                        _exact_g['map'] = refill_islands(pcb_file)
                    return _exact_g['map']

                _between_boards = between_boards_test(pcb_data, _exact_islands)

                def _kicad_stranded_pads(nid, name):
                    """The pads KiCad's own fill leaves off the net's main
                    cluster (#1581). A KiCad-only link names its ends as KiCad
                    reports them, and a zone island's end is the ZONE (its
                    first corner), so the pad it strands went unnamed:
                    `stranded_pads: []` for a GND pad cut off in a fill
                    pocket. One pcbnew refill (memoised per file, shared with
                    the multi-outline test above) and the same deterministic
                    clusters the oracle straps from; main = the cluster with
                    the most pads, as the copper grade picks it. [] when the
                    refill is unavailable."""
                    try:
                        _m = _exact_islands()
                        if not _m:
                            return []
                        from kicad_exact_fill import exact_clusters
                        _cl = exact_clusters(
                            pcb_data, nid,
                            [(_ly, _p) for (_n2, _ly), _ps in _m.items()
                             if _n2 == name for _p in _ps])
                        if len(_cl) <= 1:
                            return []
                        _main = max(_cl, key=lambda c: (len(c['pads']),
                                                        len(c['points'])))
                        out = []
                        for _c in _cl:
                            if _c is _main:
                                continue
                            for _p in _c['pads']:
                                _cu = [l for l in (_p.layers or ())
                                       if l.endswith('.Cu')]
                                out.append((_p.global_x, _p.global_y,
                                            _cu[0] if _cu else '',
                                            _p.component_ref))
                        return sorted(out, key=lambda t: (t[3] or '', t[0], t[1]))
                    except Exception:                         # noqa: BLE001
                        return []

                _issue_names = {i['net_name'] for i in issues
                                if i['net_id'] not in on_pour_alone}
                _skip_names = ((set(skipped_cross_board) | set(skipped_off_board)
                                | {n for n, _ in skipped_overlap})
                               - {pcb_data.nets[i].name for i in on_pour_alone})
                _zone_net_ids = {_z.net_id for _z in pcb_data.zones}
                _eligible = {}
                for _nid, _n in pcb_data.nets.items():
                    if _n.name and (_nid in _zone_net_ids
                                    or _nid in segments_by_net
                                    or _nid in vias_by_net):
                        _eligible.setdefault(_n.name, _nid)
                _rev = []
                for _name, _nid in sorted(_eligible.items()):
                    if (_name not in _linked_nets or _name in _issue_names
                            or _name in _skip_names):
                        continue
                    if net_patterns and not matches_any_pattern(_name,
                                                                net_patterns):
                        continue
                    if not net_patterns \
                            and _name.lower().startswith('unconnected-'):
                        continue
                    if component_net_ids is not None \
                            and _nid not in component_net_ids:
                        continue
                    _nl = [lk for lk in _links if lk[0] == _name
                           and not _between_boards(_nid, lk)]
                    if not _nl:
                        print(f"  {_name}: KiCad link(s) span board "
                              f"outlines only (board-to-board) -- exempt")
                        continue
                    _art_only = all('graphic' in classify_unconnected_link(
                        pcb_data, _nid, lk[1], lk[2], lk[1][3], lk[2][3])
                        for lk in _nl)
                    if _art_only:
                        open_art.append(_name)

                    def _ep(e):
                        _lyr = f" {e[2]}" if e[2] else ""
                        return f"({e[0]:.3f}, {e[1]:.3f}){_lyr} {e[3]}"

                    _rev.append({
                        'net_id': _nid,
                        'net_name': _name,
                        'num_segments': len(segments_by_net.get(_nid, [])),
                        'num_vias': len(vias_by_net.get(_nid, [])),
                        'num_pads': len(pads_by_net.get(_nid, [])),
                        'num_components': len(_nl) + 1,
                        'disconnected_pads': _kicad_stranded_pads(_nid, _name),
                        'kicad_only': True,
                        'art_only': _art_only,
                        'message': ("KiCad refill reports "
                                    f"{len(_nl)} unconnected link(s) copper "
                                    "grading missed: "
                                    + '; '.join(f"{_ep(lk[1])} <-> "
                                                f"{_ep(lk[2])}"
                                                for lk in _nl[:4])),
                    })
                # KiCad's answer for the nets on their pour alone: open where
                # it finds a link, on our row where we have one
                _found = {r['net_id'] for r in _rev}
                issues[:] = [i for i in issues if i['net_id'] in _found
                             or i['net_id'] not in on_pour_alone]
                _ours = {i['net_id'] for i in issues}
                _rev = [r for r in _rev if r['net_id'] not in _ours]
                if open_art and not quiet:
                    print(f"  {len(open_art)} net(s) open in KiCad only where "
                          f"net-tagged copper art no route has reached (#659: "
                          f"a route step gives such an island a terminal, so "
                          f"they count as open): {', '.join(sorted(open_art))}")
                if _rev:
                    _recon['kicad_only'] = len(_rev)
                    issues.extend(_rev)
                    _names = ', '.join(i['net_name'] for i in _rev)
                    print(f"  {len(_rev)} net(s) UNCONNECTED per KiCad "
                          f"refill though copper grading passed them: "
                          f"{_names}")
                # #1811: a poured net the copper grade ALREADY lists kept its
                # pads-only piece count, whatever KiCad's refill said -- and
                # KiCad links every copper cluster of the net, a via-only fill
                # island included (test_island_link_semantics). So 3 KiCad
                # links read as 1 join, and joining the open pad (3 clusters
                # left, read through the KiCad-only path above) RAISED the
                # count to 2. Take KiCad's count where it is larger, keep the
                # pads-only one beside it, and say so.
                for _i in issues:
                    if (_i.get('unrouted') or _i.get('kicad_only')
                            or _i['net_id'] not in _zone_net_ids):
                        continue
                    _nl = [lk for lk in _links if lk[0] == _i['net_name']
                           and not _between_boards(_i['net_id'], lk)]
                    _was = _i.get('num_components') or 0
                    if len(_nl) + 1 == _was:
                        continue
                    _recon['count_differs'] = _recon.get('count_differs', 0) + 1
                    if len(_nl) + 1 < _was:
                        continue
                    _i['pad_components'] = _was
                    _i['num_components'] = len(_nl) + 1
                    _note = (f"KiCad refill reports {len(_nl)} unconnected "
                             f"link(s), {len(_nl) + 1} copper piece(s); "
                             f"copper grading counted {_was} by pads alone "
                             f"(a fill island holding no pad is a piece too)")
                    _i['message'] = (f"{_i['message']}; {_note}"
                                     if _i.get('message') else _note)
                    _recon['recounted'] = _recon.get('recounted', 0) + 1
        except Exception as _re:
            _recon['state'] = 'error'
            _recon['detail'] = str(_re)

    if as_drawn is not None:
        _pads_of = {n.name: pads_by_net.get(i, []) for i, n in pcb_data.nets.items()}
        for _n, _k in skipped_noconnect_shared:
            as_drawn[_n] = {'why': 'no_connect', 'at': []}
        for _n in skipped_cross_board:
            as_drawn[_n] = {'why': 'boards', 'at': []}
        for _n in skipped_off_board:
            as_drawn[_n] = {'why': 'off_board', 'at': sorted({
                f"{p.component_ref}.{p.pad_number}" for p in _pads_of.get(_n, [])
                if _off_board(p.global_x, p.global_y)})}
        for _n, _ps in skipped_overlap:
            as_drawn[_n] = {'why': 'overlap', 'at': _ps}

    # #654: the single always-printed status line. Emitted for EVERY state,
    # including the two that used to be silent (ran-and-agreed, and skipped),
    # because their silence was identical to a clean pass.
    if not quiet:
        print("  " + reconcile_status_line(_recon))

    # Report results
    if quiet:
        if issues:
            print(f"FAILED ({len(issues)} issues)")
        else:
            print("OK")
            return issues

    # Print detailed results (always for non-quiet, or when issues in quiet mode)
    if not quiet or issues:
        print("\n" + "=" * 60 if not quiet else "=" * 60)
        if issues:
            # Separate unrouted from connectivity issues
            unrouted_issues = [i for i in issues if i.get('unrouted')]
            connectivity_issues = [i for i in issues if not i.get('unrouted')]

            print(f"FOUND {len(issues)} ISSUES:\n")

            if unrouted_issues:
                print(f"  Unrouted nets ({len(unrouted_issues)}):")
                for issue in unrouted_issues:
                    print(f"    {issue['net_name']} ({issue['num_pads']} pads)")
                print()

            if connectivity_issues:
                print(f"  Connectivity issues ({len(connectivity_issues)}):")
                for issue in connectivity_issues:
                    print(f"\n  {issue['net_name']} (net {issue['net_id']}):")
                    print(f"    Segments: {issue['num_segments']}, Vias: {issue['num_vias']}, Pads: {issue['num_pads']}")
                    print(f"    Disconnected components: {issue['num_components']}")
                    if issue['disconnected_pads']:
                        print(f"    Disconnected pads:")
                        for loc in issue['disconnected_pads'][:5]:
                            print(f"      ({loc[0]:.2f}, {loc[1]:.2f}) on {loc[2]} [{loc[3]}]")
                        if len(issue['disconnected_pads']) > 5:
                            print(f"      ... and {len(issue['disconnected_pads']) - 5} more")
                    if issue.get('unjudged_pads'):
                        _pads = issue['unjudged_pads']
                        print(f"    NOT JUDGED: {len(_pads)} of them stand on a pour no fill model could be made of ("
                              + '; '.join(f"{l}: {w}" for l, w in issue['unread_pours']) + "), and KiCad was not asked: "
                              + ', '.join(f"{p[3]} ({p[0]:.2f}, {p[1]:.2f})" for p in _pads[:8]) + (', ...' if len(_pads) > 8 else ''))
                    if issue.get('gap_info'):
                        gap = issue['gap_info']
                        print(f"    Break location: {gap['message']}")
                        if verbose and gap.get('type') == 'gap_on_layer':
                            debug = issue.get('debug_info')
                            if debug:
                                # Show component details
                                for root, summary in debug['components'].items():
                                    is_main = root == debug['main_root']
                                    print(f"    Component {'(main)' if is_main else '(disconnected)'}: "
                                          f"layers={summary['layers']}, "
                                          f"has_pads={summary['has_pads']}, has_vias={summary['has_vias']}")
                                    if verbose:
                                        print(f"      Points by layer: {summary['points_by_layer']}")
                    if issue.get('message'):
                        print(f"    Note: {issue['message']}")
        else:
            print("ALL NETS FULLY CONNECTED!")

        print("=" * 60)
    return issues


if __name__ == "__main__":
    import cli_banner; cli_banner.install()  # CMD/EXIT self-echo (run-3 B1)
    from console_encoding import enable_utf8_console
    enable_utf8_console()  # cp1252-safe non-ASCII prints (issue #152)
    parser = argparse.ArgumentParser(description='Check PCB for track connectivity (disconnected routes)')
    parser.add_argument('pcb', help='Input PCB file')
    parser.add_argument('--nets', '-n', nargs='+', action='extend', default=None,
                        help='Net name patterns to check (fnmatch wildcards supported, e.g., "*lvds*")')
    parser.add_argument('--component', '-C',
                        help='Check all nets connected to this component (e.g., U1)')
    parser.add_argument('--tolerance', '-t', type=float, default=0.02,
                        help='Minimum connection tolerance in mm (default: 0.02)')
    parser.add_argument('--quiet', '-q', action='store_true',
                        help='Only print a summary line unless there are issues')
    parser.add_argument('--verbose', '-v', action='store_true',
                        help='Show detailed break location info for disconnected nets')
    parser.add_argument('--routed-only', '-r', action='store_true',
                        help='Only check routed nets (skip unrouted net detection)')

    args = __import__("cli_nets").pin_dash_digit_values(parser).parse_args()

    issues = run_connectivity_check(args.pcb, args.nets, args.tolerance, args.quiet, args.verbose, args.component, args.routed_only)
    # 2 = the scope selected nothing, so no board was graded. Deliberately not
    # 1: a caller must be able to tell "your pattern is wrong" from "this board
    # has unconnected nets", and must never read either as success.
    if any(i.get('scope_error') for i in issues):
        sys.exit(2)
    sys.exit(1 if issues else 0)
