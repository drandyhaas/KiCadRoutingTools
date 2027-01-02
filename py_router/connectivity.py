"""
Connectivity analysis utilities for PCB routing.

Functions for finding endpoints, analyzing stubs, computing MST paths,
and tracking segment connectivity.
"""
from __future__ import annotations

from collections import OrderedDict
import itertools
import operator

import math
from typing import List, Optional, Tuple, Dict, Set

import numpy as np

from kicad_parser import PCBData, Segment, Via, Pad, Zone
from routing_config import GridRouteConfig, GridCoord
from routing_utils import pos_key, segment_length, POSITION_DECIMALS, build_layer_map
from geometry_utils import UnionFind, via_on_layer

_SEG_NET_OF = operator.attrgetter('net_id')
_SEG_GRAPHIC_OF = operator.attrgetter('graphic')
_STUB_KEY_FIELDS = operator.attrgetter('start_x', 'start_y', 'end_x', 'end_y', 'layer',
                                       'graphic_ring', 'graphic_kind', 'graphic_circle',
                                       'owner_ref')
from routing_constants import BGA_DEFAULT_EDGE_TOLERANCE, BGA_EDGE_DETECTION_TOLERANCE, SOFT_JOINT_MIN_GAP


class _EndpointStub:
    """Lightweight stand-in for a Pad object at a stub free-end position.

    Used by check_multipoint_net when a stub endpoint (not an actual pad)
    needs to participate in zone-connectivity checks that access .layers etc.
    """
    __slots__ = ('x', 'y', 'global_x', 'global_y', 'layer', 'layers',
                 'drill', 'size_x', 'size_y', 'pad_number', 'net_id')

    def __init__(self, x: float, y: float, layer: str, net_id: int = 0):
        self.x = x
        self.y = y
        self.global_x = x
        self.global_y = y
        self.layer = layer
        self.layers = [layer]
        self.drill = 0
        self.size_x = 0
        self.size_y = 0
        self.pad_number = ''
        # #545 F3: carry the REAL net id. A hardcoded 0 made
        # _pad_all_layer_reach short-circuit False for every stub terminal,
        # so a stub free end sitting exactly on a same-net through via was
        # never offered on all layers (Phase 1 pre-island-union, Phase 3
        # targets) -- the via right under the terminal was invisible.
        self.net_id = net_id


def _make_endpoint_stub(x: float, y: float, layer: str,
                        net_id: int = 0) -> '_EndpointStub':
    """Create a pad-like object for a stub free-end position."""
    return _EndpointStub(x, y, layer, net_id)


def _pad_touches_copper_group(pad, group, net_vias, routing_layers) -> bool:
    """Pad centre on/near any segment of the group (mid-segment too),
    layer-gated and via-in-pad aware.

    Hoisted from the multipoint path (#545 F8) so get_net_endpoints Case 2
    can use the same test: its old check compared the pad centre to segment
    ENDPOINTS on ANY layer within 0.05mm -- a B.Cu pad 0.05mm from an In1.Cu
    endpoint with no via graded "connected", Case 2 skipped it, and Case 4
    then declared the net already routed without ever verifying.

    On the pad's own layers this is check_connected's track-through-pad
    credit itself (track_reaches_pad: the track's copper overlaps the pad's
    real copper, KiCad's answer), so the terminal selector and the grader
    cannot disagree the way #479's "nothing to route" loop needed. It used to
    be a disc of a quarter of the pad's short side about its centre, mirrored
    in the grader, which left a track crossing a pad off-centre an open pad
    to both while KiCad connects it. Reaching the pad on ANOTHER layer
    through a via-in-pad keeps the conservative disc: there the question is
    whether the copper reaches the via, which the pad's outline does not
    answer. Under-claiming just adds a redundant endpoint the router connects
    in a few iterations; over-claiming recreates the phantom-success bug.
    """
    from check_connected import track_reaches_pad
    from net_queries import expand_pad_layers
    px, py = pad.global_x, pad.global_y
    pad_layers = expand_pad_layers(pad.layers, routing_layers)
    reach_pad = min(pad.size_x, pad.size_y) / 4 if (pad.size_x and pad.size_y) else 0.05
    # A via-in-pad fans an SMD pad out to every copper layer, so the
    # group's copper may legitimately reach the pad on a layer the pad
    # does not itself live on (e.g. an F.Cu pad escaped to B.Cu). Treat
    # such a pad like a through-hole pad and skip the layer gate; else it
    # is mis-classed as unconnected and the net is falsely promoted to a
    # multi-point route that re-runs the already-routed leg. The test is
    # deliberately a genuine via-IN-pad (via centre inside the pad
    # rectangle), NOT mere annulus overlap: a same-net via merely grazing
    # the pad edge is some neighbour's escape, and crediting it would
    # collapse endpoints the router still needs, perturbing dense
    # multi-drop nets.
    half_x = (pad.size_x or 0) / 2
    half_y = (pad.size_y or 0) / 2
    reaches_all_layers = getattr(pad, 'drill', 0) > 0 or any(
        abs(v.x - px) <= half_x and abs(v.y - py) <= half_y
        for v in net_vias
    )
    for seg in group:
        if seg.layer in pad_layers:
            if track_reaches_pad(seg, pad):
                return True
            continue
        if not reaches_all_layers:
            continue
        dx = seg.end_x - seg.start_x
        dy = seg.end_y - seg.start_y
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq < 1e-8:
            cx, cy = seg.start_x, seg.start_y
        else:
            t = ((px - seg.start_x) * dx + (py - seg.start_y) * dy) / seg_len_sq
            t = max(0.0, min(1.0, t))
            cx = seg.start_x + t * dx
            cy = seg.start_y + t * dy
        dist = math.sqrt((px - cx) ** 2 + (py - cy) ** 2)
        if dist <= seg.width / 2 + reach_pad:
            return True
    return False


def _first_groups(pads, groups, net_vias, routing_layers) -> list:
    """For each of PADS the number of the first of GROUPS that it is on (_pad_touches_copper_group), None for a pad on none.

    Each group is asked with its segments near the pad alone: no other can touch it. A ground net of 760 pads and a dozen islands has nine thousand
    pairs of a pad and an island, and each asked the net's 600 vias for one in the pad, and then every segment of the island."""
    of = [gi for gi, group in enumerate(groups) for _ in group]
    segs = [seg for group in groups for seg in group]
    if not segs:
        return [None] * len(pads)
    x1, y1, x2, y2, wide = np.array([(s.start_x, s.start_y, s.end_x, s.end_y, s.width) for s in segs], dtype=np.float64).T
    dx, dy = x2 - x1, y2 - y1
    long2 = np.maximum(dx * dx + dy * dy, 1e-12)
    vx, vy = np.array([(v.x, v.y) for v in net_vias], dtype=np.float64).reshape(-1, 2).T
    out = []
    for pad in pads:
        px, py = pad.global_x, pad.global_y
        # (a pad's copper on a layer may be larger than its own sizes say: Pad.layer_copper)
        sizes = [(pad.size_x or 0, pad.size_y or 0), *((c[0], c[1]) for c in (getattr(pad, 'layer_copper', None) or {}).values())]
        reach = max(math.hypot(*q) for q in sizes) / 2 + max(0.05, min(sizes[0]) / 4) + 1e-3
        t = np.clip(((px - x1) * dx + (py - y1) * dy) / long2, 0.0, 1.0)
        near = np.flatnonzero((x1 + t * dx - px) ** 2 + (y1 + t * dy - py) ** 2 <= (wide / 2 + reach) ** 2)
        inside = [net_vias[k] for k in np.flatnonzero((np.abs(vx - px) <= (pad.size_x or 0) / 2) & (np.abs(vy - py) <= (pad.size_y or 0) / 2)).tolist()] if len(near) else []
        out.append(next((gi for gi, its in itertools.groupby(near.tolist(), key=of.__getitem__)
                         if _pad_touches_copper_group(pad, [segs[k] for k in its], inside, routing_layers)), None))
    return out


def calculate_stub_length(pcb_data, net_id: int) -> float:
    """
    Calculate the total length of existing stub segments for a net.

    Stubs are the pre-existing track segments that connect from pads to the
    routing endpoints. For accurate length matching, we need to include these
    in the total pad-to-pad length.

    Args:
        pcb_data: PCB data containing existing segments
        net_id: Net ID to calculate stub length for

    Returns:
        Total stub length in mm
    """
    net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
    total = 0.0
    for seg in net_segments:
        total += segment_length(seg)
    return total


def is_edge_stub(pad_x: float, pad_y: float, bga_zones: List) -> bool:
    """Check if a pad is on the outer row/column of any BGA zone.

    Args:
        pad_x, pad_y: Pad position to check (not stub endpoint)
        bga_zones: List of BGA zones, either:
                   - 4-tuple: (min_x, min_y, max_x, max_y) - uses default tolerance
                   - 5-tuple: (min_x, min_y, max_x, max_y, edge_tolerance)

    Returns:
        True if pad is inside a BGA zone AND in the outer row/column
    """
    for zone in bga_zones:
        min_x, min_y, max_x, max_y = zone[:4]
        # Use per-zone tolerance if available, else default (0.5mm margin + 1mm pitch * 1.1)
        edge_tolerance = zone[4] if len(zone) > 4 else BGA_DEFAULT_EDGE_TOLERANCE
        # Check if pad is INSIDE this zone (with small tolerance for floating point)
        inside_tolerance = BGA_EDGE_DETECTION_TOLERANCE
        if (pad_x >= min_x - inside_tolerance and pad_x <= max_x + inside_tolerance and
            pad_y >= min_y - inside_tolerance and pad_y <= max_y + inside_tolerance):
            # Check if it's on an edge (within tolerance of min/max)
            on_left = abs(pad_x - min_x) <= edge_tolerance
            on_right = abs(pad_x - max_x) <= edge_tolerance
            on_bottom = abs(pad_y - min_y) <= edge_tolerance
            on_top = abs(pad_y - max_y) <= edge_tolerance
            if on_left or on_right or on_bottom or on_top:
                return True
    return False


# THE strict endpoint-coincidence tolerance (#320). Every coincidence-based
# consumer (segment grouping, stub free ends, cycle-prune port clustering,
# dead-end chaining, and the cleanup gates' width-clamped strict graph) uses
# this ONE constant: 0.02mm = 2 x check_drc's _SOFT_JOINT_MIN_GAP, i.e. two
# endpoints may each carry quantization-level slack (<=10um) and still count
# as coincident, while anything a soft joint could flag does not. The
# PHYSICAL (overlap) definition in check_net_connectivity is deliberately
# untouched: it grades electrical reality; this constant grades geometric
# intent. See issue #320 for the role assignment.
COINCIDENCE_TOL = 0.02


def lands_on_interior(t: float, seg_len_sq: float,
                      tol: float = COINCIDENCE_TOL) -> bool:
    """Whether a landing whose projection onto a segment sits at parameter
    `t` is on the segment's INTERIOR (a T-junction or a mid-body anchor),
    rather than at one of its ends (which the endpoint-degree counts own).

    The band at each end is a DISTANCE, `tol`, capped at the old 2 % of the
    length so a short segment keeps the interior it had (#1186). The band used
    to be 2 % of the length alone: on One-Air-Max's 25.8 mm /SCL track it was
    0.52 mm at each end, so a solid T 0.2 mm from the end read as a free end in
    check_weird while every connectivity grade called the net connected, and
    removing the "dangling" segment disconnected it."""
    if not (0.0 < t < 1.0) or seg_len_sq <= 0.0:
        return False
    length = math.sqrt(seg_len_sq)
    band = min(tol, 0.02 * length)
    return t * length > band and (1.0 - t) * length > band


def end_touches(distance: float, track_width: float, item_width: float) -> bool:
    """KiCad's test for whether a connected item counts at a track's END
    (#1870; its DRC calls `CONNECTIVITY_DATA::TestTrackEndpointDangling`):
    the item's copper collides with a circle of half the track's width at the
    end point. `distance` is from the end to the item's centre line (a via:
    its centre) and `item_width` the item's width (a via: its size). An end no
    connected item touches this way is `track_dangling` in KiCad's DRC,
    however short the copper past the last joint: measured on kicad-cli 10.0.6
    and 10.0.7, a 0.127 mm track that runs 0.20 mm past a tee of the same
    width is reported and one that runs 0.10 mm past it is not.

    The comparison is strict, as KiCad's `Collide` is (`dist_sq <
    Square(min_dist)`): an item exactly half the two widths away does NOT
    touch -- a 0.127 mm tail on a 0.127 mm tee is reported, 0.1269 is not.
    The 1 nm margin is KiCad's own resolution, so a float distance a rounding
    error under the boundary still reads as touching nothing."""
    return distance < (item_width + track_width) / 2.0 - 1e-6


def span_endpoint_degree(segs, group=lambda s: s.layer) -> Dict:
    """How many DISTINCT spans meet at each segment end: {(group(s), (x, y)
    rounded to 1 um): count}, the endpoint degree the soft-joint detectors
    read to tell a free end (degree 1) from a shared vertex.

    A span is a segment's (group, unordered rounded ends), counted once
    however many same-net copies are stacked on it (#1550). Two pad taps
    laid along one corridor stack every segment of it twice, and counted
    per COPY the end of a cut stacked run reads degree 2 -- a shared vertex
    -- so a removal that left two such ends touching by their caps alone
    created a soft joint no detector saw. The copies conduct as one track,
    and the end-of-run dedup (#162) ships one, so the degree is the span's.
    """
    from collections import defaultdict
    deg = defaultdict(int)
    seen = set()
    for s in segs:
        a = (round(s.start_x, 3), round(s.start_y, 3))
        b = (round(s.end_x, 3), round(s.end_y, 3))
        g = group(s)
        span = (g, a, b) if a <= b else (g, b, a)
        if span in seen:
            continue
        seen.add(span)
        deg[(g, a)] += 1
        deg[(g, b)] += 1
    return deg


def endpoint_reaches_pad(x, y, radius, layers, pad, unflashed_hole_only=False) -> set:
    """Which of `layers` a disc of copper -- centre (x, y), radius `radius` --
    both SHARES with `pad`'s copper and physically OVERLAPS. Empty set = no
    contact.

    THE one predicate for "does this copper reach this pad". A track
    endpoint's round cap and a via barrel are the SAME question with a
    different radius; answering them separately is how #695 and #722 shipped
    four lines apart, in four copies across three modules.

    GEOMETRY mirrors check_connected's endpoint-in-pad rule exactly --
    ``_m = max(ewidth / 2 - 1e-6, tolerance)`` -- and its via twin,
    ``_m = max(vsize / 2 - 1e-6, tolerance)``, whose `tolerance` default IS
    COINCIDENCE_TOL. `margin` inflates the EXACT pad outline (custom-pad
    polygons, roundrect corners and rect_rotation all hold), so this reads
    "the copper overlaps the pad copper", not "the centre is inside it".
    COINCIDENCE_TOL is a FLOOR under the credit, never a replacement for it,
    exactly as it is there.

    Note the role split this file documents above: COINCIDENCE_TOL grades
    geometric INTENT. Asking a copper-reaches-copper question with it is a
    category error -- it made these checkers contradict check_net_connectivity
    on copper KiCad grades joined, and their exit codes are chain-blocking.

    LAYERS come from `net_queries.expand_pad_layers`, the SAME expansion
    check_connected uses, rather than a local reading of `pad.layers`:

      * `*.Cu` means every copper layer; `*.Mask` and `*.Paste` mean NO copper
        layer. A local `any('*' in L)` test reads a mask wildcard as an
        all-layer copper pad -- and 641 pads in kicad_files/ carry `*.Mask`.
      * a drilled pad occupies the layers it DECLARES. `drill > 0 -> every
        layer` over-credits a PTH pad declared ("F.Cu" "B.Cu") on a 4-layer
        board, which the authority grades as not reaching In1.Cu at all.
      * an NPTH pad is a hole with no copper whatever its layer list says
        (#328). `pad_is_plated_through` is the spelling for the neighbouring
        question ("does this barrel tie copper layers"); here the pad simply
        has no copper to land on.

    Crediting the cap WITHOUT the layer guard trades one contradiction for
    another: B.Cu ends near an F.Cu-only pad are genuinely split, and a
    layer-blind widening silences that -- the direction that ships broken
    copper.

    `unflashed_hole_only`: on a layer the pad's unconnected-layer mode removes
    (pad_unflashed_layers), the copper must reach the HOLE, as KiCad grades
    it. Off by default: the grading callers keep the outline credit, and the
    #1063 removal model turns it on so it never cuts back to an annulus-only
    joint.
    """
    if getattr(pad, 'pad_type', '') == 'np_thru_hole':
        return set()                        # a hole, not copper (#328)
    # Local import: net_queries imports this module, so a module-level import
    # would cycle -- the same reason check_net_connectivity is imported below.
    from net_queries import expand_pad_layers
    want = list(layers)
    on = set(want) & set(expand_pad_layers(list(getattr(pad, 'layers', None)
                                                or ()), want))
    if not on:
        return set()                        # cheap test first; geometry is the cost
    margin = max(radius - 1e-6, COINCIDENCE_TOL)
    hole_only = pad_unflashed_layers(pad, on) if unflashed_hole_only else set()
    out = set()
    if hole_only and copper_reaches_pad_hole(x, y, margin, pad):
        out |= hole_only
    flashed = on - hole_only
    if flashed:
        from check_connected import _point_in_pad
        from kicad_parser import pad_on_layer
        # Each layer's own copper (a per-layer padstack, a custom pad's join
        # outline: kicad_parser.pad_on_layer).
        out |= {ly for ly in flashed
                if _point_in_pad(x, y, pad_on_layer(pad, ly, joins=True),
                                 margin=margin)}
    return out


def pad_unflashed_layers(pad, layers) -> set:
    """Which of `layers` KiCad flashes `pad` on only when copper reaches its
    HOLE -- the layers its unconnected-layer mode removes.

    KiCad's connectivity tests a pad on such a layer by its hole shape, not
    its outline, so a track ending in the annulus but short of the drill is
    NOT connected there (and the pad gets no copper on that layer at all).
    ecp5_mini's edge headers (`remove_unused_layers yes`, `keep_end_layers
    yes`) are the measured case: #1063's cleanup cut the In1.Cu tail that ran
    to the pad centre, leaving an end 0.46 mm out on a 0.7 mm drill, and
    KiCad graded seven nets open that the outline model graded connected.

    'remove_except_start_end' keeps the drill's start and end layers, which
    for a through-hole pad are F.Cu and B.Cu. Only a plated hole can connect
    anything; an SMD pad has no hole and no unconnected-layer mode.
    """
    mode = getattr(pad, 'unconnected_layer_mode', 'keep_all') or 'keep_all'
    if mode == 'keep_all':
        return set()
    from kicad_parser import pad_is_plated_through
    if not pad_is_plated_through(pad):
        return set()
    layers = set(layers)
    if mode == 'remove_except_start_end':
        layers -= {'F.Cu', 'B.Cu'}
    return layers


def copper_reaches_pad_hole(x, y, radius, pad) -> bool:
    """Does a disc of copper -- centre (x, y), radius `radius` -- overlap
    `pad`'s drill (a slot is its capsule, pad_drill_capsule)?"""
    from kicad_parser import pad_drill_capsule
    (ax, ay), (bx, by), hr = pad_drill_capsule(pad)
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
    return math.hypot(x - (ax + t * dx), y - (ay + t * dy)) <= hr + radius


def via_copper_layers(via, copper_layers=None) -> set:
    """The copper layers `via`'s barrel actually occupies.

    check_connected's rule: a via listing both F.Cu and B.Cu (or listing
    nothing) spans every copper layer; otherwise it spans what it declares.
    When `copper_layers` is supplied, a blind/buried via also gets the layers
    BETWEEN its endpoints -- a buried F.Cu-In2.Cu via touches In1.Cu, and
    treating the span as the two endpoints alone manufactured phantom
    unsupported-via findings (check_weird._via_span, same rule).
    """
    declared = [L for L in (getattr(via, 'layers', None) or ()) if L.endswith('.Cu')]
    if not declared or ('F.Cu' in declared and 'B.Cu' in declared):
        return set(copper_layers or declared or ())
    if copper_layers:
        order = list(copper_layers)
        idx = [order.index(L) for L in declared if L in order]
        if len(idx) >= 2:
            return set(order[min(idx):max(idx) + 1])
    return set(declared)


def endpoint_reaches_via(x, y, radius, via, layers, copper_layers=None) -> bool:
    """Does a disc of copper -- centre (x, y), radius `radius`, living on
    `layers` -- overlap `via`'s barrel?

    The via twin of `endpoint_reaches_pad`, and the same mirror of the
    authority: check_connected credits a via against a segment at
    ``max((psize + seg.width) / 2 - eps, tolerance)`` -- barrel radius PLUS
    the copper's own radius -- and creates via points ONLY on the via's own
    copper layers.

    Both halves matter, and only together. The soft-joint anchors used a flat
    ``vr + 0.01``: barrel-aware but CAP-BLIND, the very defect #722 reports on
    the pad branch. Widening that to `vr + radius` WITHOUT the layer test just
    makes a layer-blind credit ~37% wider -- on a 0.6mm via and a 0.25mm track,
    0.310mm becomes 0.425mm -- so a blind F.Cu/In1.Cu via would anchor B.Cu
    track ends it carries no copper for, silencing a real open.

    A via with no declared size claims the 0.6 default, matching
    ``getattr(via, 'size', 0.6)`` in check_connected. A via whose size IS zero
    keeps zero there, so it keeps zero here.
    """
    # Both tests must hold; the distance is the cheap one and fails for
    # nearly every via a caller loops over, so it goes first.
    vr = (getattr(via, 'size', 0.6) if getattr(via, 'size', None) is not None
          else 0.6) / 2.0
    if not (math.hypot(x - via.x, y - via.y) <= max(vr + radius - 1e-6,
                                                    COINCIDENCE_TOL)):
        return False
    return bool(set(layers) & via_copper_layers(via, copper_layers))


#: A track end this close to a via's centre IS on it (#1235): a millionth of
#: a millimetre, KiCad's own unit, so only an end the board itself places
#: elsewhere reads off-centre.
VIA_CENTRE_TOL = 1e-6


def off_centre_via_ends(segments, vias, copper_layers=None):
    """Track ends that lie inside a same-net via's copper but not on its
    centre (#1235): ``[(segment, end, via, offset_mm)]``, ``end`` 0 for the
    segment's start and 1 for its end, one row per (end, via) pair.

    The definition is #1235's: the same net, the via carries copper on the
    track's layer (`via_copper_layers`), and ``0 < offset <= via radius``.
    Such an end is connected -- the barrel holds it -- so no connectivity or
    DRC check sees it, but KiCad's length measure joins a via only to the
    tracks ending at its centre before 10.0.4 and from 10.0.4 cuts the run
    at the via pad and measures it to the centre, so the routed copper and
    KiCad's length disagree there (#1583).

    An end that the tracks on its layer carry on to the via's centre inside
    the via's own copper (a via-centre bridge, `close_soft_joints`, one piece
    or the two of an elbow) is not off-centre: the copper reaches the centre,
    which is where KiCad measures it to.

    Graphic (footprint / board art) copper and net 0 are skipped."""
    from collections import defaultdict
    vias = [v for v in vias if v.net_id]
    at_vertex = defaultdict(list)     # (net, layer, end point) -> the far ends
    for s in segments:
        if not s.net_id or getattr(s, 'graphic', False):
            continue
        for (x, y), far in (((s.start_x, s.start_y), (s.end_x, s.end_y)),
                            ((s.end_x, s.end_y), (s.start_x, s.start_y))):
            at_vertex[(s.net_id, s.layer, round(x, 4), round(y, 4))].append(far)
    cell = max([1.0] + [getattr(v, 'size', 0.0) or 0.0 for v in vias])
    grid = defaultdict(list)          # (net, cx, cy) -> vias
    for v in vias:
        grid[(v.net_id, math.floor(v.x / cell), math.floor(v.y / cell))].append(v)
    spans = {}
    out = []

    def carried(s, x, y, v, r):
        """whether tracks go on from (x, y) to the centre of v, no vertex of theirs outside it"""
        todo, seen = [(x, y)], set()
        while todo:
            key = (s.net_id, s.layer, *(round(q, 4) for q in todo.pop()))
            if key in seen:
                continue
            seen.add(key)
            for fx, fy in at_vertex[key]:
                d = math.hypot(fx - v.x, fy - v.y)
                if d <= VIA_CENTRE_TOL:
                    return True
                if d <= r + 1e-9:
                    todo.append((fx, fy))
        return False
    for s in segments:
        if not s.net_id or getattr(s, 'graphic', False):
            continue
        for end, (x, y) in enumerate(((s.start_x, s.start_y),
                                      (s.end_x, s.end_y))):
            cx, cy = math.floor(x / cell), math.floor(y / cell)
            cand = [v for i in (-1, 0, 1) for j in (-1, 0, 1)
                    for v in grid.get((s.net_id, cx + i, cy + j), ())]
            for v in cand:
                r = (getattr(v, 'size', 0.0) or 0.0) / 2.0
                d = math.hypot(x - v.x, y - v.y)
                if not (VIA_CENTRE_TOL < d <= r + 1e-9):
                    continue
                if carried(s, x, y, v, r):
                    continue
                span = spans.get(id(v))
                if span is None:
                    span = spans[id(v)] = via_copper_layers(v, copper_layers)
                if s.layer in span:
                    out.append((s, end, v, d))
    return out



def _join_near_vertices(vtx, uf):
    """Join the nodes of `vtx` ({(layer, (x, y)): node}) whose points stand no
    more than SOFT_JOINT_MIN_GAP apart on one layer."""
    reach = SOFT_JOINT_MIN_GAP + 1e-9
    cells = {}
    for (layer, (x, y)), node in vtx.items():
        cx, cy = math.floor(x / reach), math.floor(y / reach)
        for i in (cx - 1, cx, cx + 1):
            for j in (cy - 1, cy, cy + 1):
                for ox, oy, other in cells.get((layer, i, j), ()):
                    if math.hypot(x - ox, y - oy) <= reach:
                        uf.union(other, node)
        cells.setdefault((layer, cx, cy), []).append((x, y, node))


def ends_on_the_other(xi, yi, one, xj, yj, two) -> bool:
    """Whether of two tracks of one net on one layer, ONE with a free end at
    (xi, yi) and TWO with one at (xj, yj), one ends ON the other: no more than
    SOFT_JOINT_MIN_GAP off its centre line. That is a tee, or an overlap, with a
    bit of track past it: the copper is whole there, however far apart the two
    ends are. The detectors read it as a near-open."""
    from geometry_utils import point_to_segment_distance_seg as off
    return min(off(xi, yi, two), off(xj, yj, one)) <= SOFT_JOINT_MIN_GAP


def strict_joint_roots(segments, vias=(), pads=(), copper_layers=None, near=False) -> Dict[int, object]:
    """{id(segment): root} for ONE net's segments, joined only where they
    EXACTLY meet: a shared vertex on one layer, or a vertex on the centre of a
    same-net via spanning that layer or of a pad carrying copper there.

    Vertices are keyed to the micron. `near` also joins two ends no more than
    SOFT_JOINT_MIN_GAP apart, which that constant calls one point: the
    detectors ask for it, since ends 0.8 um apart can round to two keys (82.2
    and 82.199167), and a spur from that joint then read as a near-open to the
    track it is joined to.

    Cap overlap is deliberately NOT a joint here. A soft joint is a dangling
    end that reaches the rest of the net ONLY by cap-overlapping another
    (check_drc's definition); the detectors stated that and never tested it,
    so two stubs fanning out of ONE vertex whose free ends happen to overlap
    -- an oracle strap re-tracing a region join from the join's own vertex,
    sonde_xilinx GND (#984) -- read as a near-open when nothing hangs on the
    overlap. Two ends whose segments share a root here are already joined.

    Conservative by construction: a segment end merely INSIDE a pad or via,
    or landing mid-span on another segment, is not joined. (The detectors ask
    the pair at hand whether one ends on the other: ends_on_the_other.)"""
    from collections import defaultdict

    def rk(x, y):
        return (round(x, 3), round(y, 3))

    uf = UnionFind()
    vtx = {}
    for s in segments:
        node = ('s', id(s))
        uf.find(node)
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            uf.union(vtx.setdefault((s.layer, rk(x, y)), node), node)
    if near:
        _join_near_vertices(vtx, uf)
    via_at = defaultdict(list)
    for v in vias or ():
        via_at[rk(v.x, v.y)].append(v)
    pad_at = defaultdict(list)
    for p in pads or ():
        pad_at[rk(p.global_x, p.global_y)].append(p)
    if via_at or pad_at:
        for (layer, key), node in vtx.items():
            for v in via_at.get(key, ()):
                if layer in via_copper_layers(v, copper_layers):
                    uf.union(node, ('v', id(v)))
            for p in pad_at.get(key, ()):
                if endpoint_reaches_pad(key[0], key[1], 0.0, (layer,), p):
                    uf.union(node, ('p', id(p)))
    return {id(s): uf.find(('s', id(s))) for s in segments}


_CLUSTER_MEMO: "OrderedDict[tuple, tuple]" = OrderedDict()
_CLUSTER_MEMO_CAP = 4096


def cluster_coincident_points(points, tol: float = COINCIDENCE_TOL):
    """Union-find clustering of (x, y, layer) points by endpoint coincidence.

    Two points join when their DISTANCE is below tol on the SAME layer (pass
    a shared sentinel layer for layer-agnostic clustering). A distance, not
    an |dx|, |dy| box: check_drc measures a soft joint's gap with hypot, and a
    box reaching tol * sqrt(2) along a diagonal clustered ends that check_drc
    then flagged, so a cleanup pass deleted a short diagonal connector as a
    self-loop and left the gap it had closed (#1513). O(n) via spatial
    hashing. Returns a list of cluster root indices, one per input point --
    the ONE shared implementation behind every coincidence consumer (#320).

    Memoized (2026-08-14 profiling: 343k calls / 54s, endpoint derivations
    re-clustering unchanged nets across rescue/escalation attempts): the
    function is pure in (points, tol), so an exact-key hit is identical by
    construction. A fresh list is returned per call (callers may mutate).
    """
    _key = (tuple(points), tol)
    _hit = _CLUSTER_MEMO.get(_key)
    if _hit is not None:
        _CLUSTER_MEMO.move_to_end(_key)
        return list(_hit)
    n = len(points)
    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    inv = 1.0 / tol
    tol_sq = tol * tol
    buckets: Dict[Tuple[int, int], List[int]] = {}
    for i, (x, y, _layer) in enumerate(points):
        buckets.setdefault((int(x * inv), int(y * inv)), []).append(i)
    for i, (x, y, layer) in enumerate(points):
        gx, gy = int(x * inv), int(y * inv)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for j in buckets.get((gx + dx, gy + dy), ()):
                    if j <= i:
                        continue
                    ox, oy, olayer = points[j]
                    if olayer == layer and (x - ox) ** 2 + (y - oy) ** 2 < tol_sq:
                        union(i, j)
    roots = [find(i) for i in range(n)]
    _CLUSTER_MEMO[_key] = tuple(roots)
    while len(_CLUSTER_MEMO) > _CLUSTER_MEMO_CAP:
        _CLUSTER_MEMO.popitem(last=False)
    return roots


def find_connected_groups(segments: List[Segment], tolerance: float = COINCIDENCE_TOL,
                          layer_aware: bool = True, vias: List = None) -> List[List[Segment]]:
    """Find groups of connected segments using union-find with spatial hashing.

    Uses O(n) spatial hashing instead of O(n²) pairwise comparison.

    Args:
        segments: List of segments to group
        tolerance: Position tolerance for endpoint matching
        layer_aware: If True, only connect segments on the same layer (default).
                    If False, connect segments regardless of layer.
        vias: Optional list of vias. If provided with layer_aware=True, segments
              on different layers at the same position are connected if there's a via.

    Returns:
        List of segment groups, where each group is a list of connected segments.
    """
    if not segments:
        return []

    n = len(segments)
    uf = UnionFind()

    # Build via position set for quick lookup
    via_positions = set()
    if vias:
        for via in vias:
            via_positions.add((round(via.x, 3), round(via.y, 3)))

    # Endpoint coincidence via the ONE shared primitive (#320). Cluster
    # layer-agnostically, then apply the layer rule inside each spatial
    # cluster: same layer joins outright; different layers join only through
    # a via at that position (the original pairwise rule, unchanged).
    _AGNOSTIC = None
    points = []
    owners = []  # (segment_index, layer, x, y)
    for i, seg in enumerate(segments):
        for x, y in [(seg.start_x, seg.start_y), (seg.end_x, seg.end_y)]:
            points.append((x, y, _AGNOSTIC))
            owners.append((i, seg.layer, x, y))
    roots = cluster_coincident_points(points, tolerance)
    by_cluster: Dict[int, List[int]] = {}
    for pi, r in enumerate(roots):
        by_cluster.setdefault(r, []).append(pi)
    for members in by_cluster.values():
        if len(members) < 2:
            continue
        for a_idx in range(len(members)):
            i, la, xa, ya = owners[members[a_idx]]
            for b_idx in range(a_idx + 1, len(members)):
                j, lb, xb, yb = owners[members[b_idx]]
                if i == j:
                    continue
                if abs(xa - xb) >= tolerance or abs(ya - yb) >= tolerance:
                    continue  # same cluster by transitivity, not direct contact
                if layer_aware and la != lb:
                    pos_key = (round(xa, 3), round(ya, 3))
                    if pos_key not in via_positions:
                        continue  # Not connected without via
                uf.union(i, j)

    # Group segments by their root
    groups: Dict[int, List[Segment]] = {}
    for i in range(n):
        root = uf.find(i)
        if root not in groups:
            groups[root] = []
        groups[root].append(segments[i])

    return list(groups.values())


def _point_in_polygon(x: float, y: float, polygon: List[Tuple[float, float]]) -> bool:
    """Check if a point (x, y) is inside a polygon using ray casting algorithm."""
    n = len(polygon)
    if n < 3:
        return False

    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


def get_copper_connected_terminal_groups(
    pcb_data: PCBData,
    net_id: int,
    pad_info: List[Tuple],
) -> Dict[int, int]:
    """Group multipoint terminals by the net's EXISTING copper connectivity,
    using the authoritative overlap-aware definition (check_net_connectivity:
    cap overlap, T-junctions, zones, pad outlines and via-in-pad all count).

    Soft-jointed copper -- endpoints not coincident but caps overlapping -- is
    ONE group here and must never be re-tapped (issue #317). This is what the
    0.02mm endpoint-coincidence grouping of get_zone_connected_pad_groups got
    wrong for MST seeding: it called overlap-joined escapes disconnected, so
    the multipoint MST routed redundant loops between already-connected copper
    while the genuinely missing edge could still fail.

    pad_info rows are (gx, gy, layer_idx, orig_x, orig_y, endpoint_obj) as
    returned by get_multipoint_net_pads; endpoint_obj is a real Pad or an
    _EndpointStub sitting on a copper free end.

    Returns {pad_info index -> component id}. Terminals that cannot be tied
    to any copper/pad point each get a unique (negative) component.
    """
    components, _copper, _segs, _vias = get_terminal_component_info(
        pcb_data, net_id, pad_info)
    return components


def get_terminal_component_info(
    pcb_data: PCBData,
    net_id: int,
    pad_info: List[Tuple],
) -> Tuple[Dict[int, int], Dict[int, int], Dict[int, List[Segment]],
           Dict[int, List]]:
    """get_copper_connected_terminal_groups plus per-component copper (#348).

    Returns (components, copper_count, segs_by_component, vias_by_component):
      components        -- {pad_info index -> component id} (see the wrapper)
      copper_count      -- {component id -> number of existing net segments}
      segs_by_component -- {component id -> [existing net Segment, ...]}
      vias_by_component -- {component id -> [existing net Via, ...]} (#545 F9)
    The phase-1-exhausted fallback uses copper_count to pick the copper-richest
    base island and segs_by_component to seed tap sources from exactly that
    island's copper. Stub terminals resolve through the same nearest-endpoint
    matching as the wrapper, so islands whose terminal is a free end (not a
    real pad) participate fully.

    vias_by_component comes from the connectivity graph's via_index_repr --
    the AUTHORITATIVE membership (tolerance-clustered, mid-segment T-taps
    included), replacing the callers' hand-rolled rounded-endpoint-key /
    proximity-box matches, which missed a via 5um across a rounding-bucket
    boundary and every via tapped into a segment's middle (#545 F9).
    Position-sorted for GUI/CLI order-independence.
    """
    # Local import: check_connected -> net_queries -> connectivity would cycle.
    from check_connected import check_net_connectivity

    # #1279: the islands a route may launch from or land on never include
    # protected sense copper (`routable`).
    net_segments = routable(s for s in pcb_data.segments if s.net_id == net_id)
    net_vias = routable(v for v in pcb_data.vias if v.net_id == net_id)
    net_zones = [z for z in pcb_data.zones if z.net_id == net_id]
    # ALL net pads (not just terminals): a non-terminal pad can be the copper
    # that bridges two islands (e.g. both escapes land in one connector pad).
    net_pads = routable(pcb_data.pads_by_net.get(net_id, []))

    res = check_net_connectivity(net_id, net_segments, net_vias, net_pads,
                                 net_zones, return_graph=True,
                                 pcb_data=pcb_data)
    graph = res.get('graph') or {}
    uf = UnionFind()
    for a, b in graph.get('edges', []):
        uf.union(a, b)

    # Map real-Pad terminals through the pad's representative point id; the
    # terminal objects come from pads_by_net, so identity holds (objects are
    # alive in net_pads, so id() keying is safe here).
    pad_obj_repr = {id(net_pads[idx]): rep
                    for idx, rep in graph.get('pad_index_repr', {}).items()}

    # Stub terminals sit on a segment free end; segment i's endpoints are
    # point ids 2i / 2i+1 in the connectivity graph.
    endpoint_points = []  # (x, y, layer, point_id)
    for si, seg in enumerate(net_segments):
        endpoint_points.append((seg.start_x, seg.start_y, seg.layer, 2 * si))
        endpoint_points.append((seg.end_x, seg.end_y, seg.layer, 2 * si + 1))
    # #545 F4 puts a group's representative stub terminal AT one of its vias
    # (get_multipoint_net_pads, which takes a via within 0.05 of a segment
    # end), and a via that far from the end misses the 0.01 endpoint match
    # below. Such a terminal resolves through the via's own graph membership
    # (#1294: kit-dev-coldfire's +3.3V via sat 30 um off the grid point its
    # B.Cu and F.Cu tracks end on, so each layer's group became a terminal
    # at the via centre in a singleton component apart from the island that
    # holds the via, and the router planned a zero-length edge between them
    # -- a one-cell path welded from the via centre to its grid point and
    # back, on the plane layer, 29 times per run).
    via_points = []  # (x, y, point_id)
    for _vidx, _vpid in (graph.get('via_index_repr') or {}).items():
        try:
            _gv = net_vias[_vidx]
        except (IndexError, TypeError):
            continue
        via_points.append((_gv.x, _gv.y, _vpid))

    components: Dict[int, int] = {}
    next_unique = -1
    for i, info in enumerate(pad_info):
        obj = info[5] if len(info) > 5 else None
        rep = None
        if obj is not None and id(obj) in pad_obj_repr:
            rep = pad_obj_repr[id(obj)]
        elif obj is not None:
            # Stub (or unmatched pad-like) terminal: nearest same-layer
            # segment endpoint within the coincidence tolerance that created
            # the stub. Terminal coords are info[3]/info[4] (orig x/y).
            tx, ty = info[3], info[4]
            tlayer = getattr(obj, 'layer', None)
            best = None
            for ex, ey, elayer, pid in endpoint_points:
                if tlayer is not None and elayer != tlayer:
                    continue
                d = abs(ex - tx) + abs(ey - ty)
                if d < 0.01 and (best is None or d < best[0]):
                    best = (d, pid)
            if best is not None:
                rep = best[1]
            else:
                rep = next((pid for vx, vy, pid in via_points
                            if abs(vx - tx) <= 1e-6 and abs(vy - ty) <= 1e-6),
                           None)
        if rep is None:
            components[i] = next_unique
            next_unique -= 1
        else:
            components[i] = uf.find(rep)

    copper_count: Dict[int, int] = {}
    segs_by_component: Dict[int, List[Segment]] = {}
    for si, seg in enumerate(net_segments):
        if getattr(seg, 'graphic', False):
            # Board art conducts, so it joins the terminals it touches into
            # one component above, but it is immovable copper the router did
            # not lay (#337): never a launch surface, nor what makes an island
            # the copper-richest.
            continue
        root = uf.find(2 * si)
        copper_count[root] = copper_count.get(root, 0) + 1
        segs_by_component.setdefault(root, []).append(seg)

    # #545 F9: per-component vias straight from the graph's membership.
    vias_by_component: Dict[int, List] = {}
    for _vidx, _vpid in (graph.get('via_index_repr') or {}).items():
        try:
            _via = net_vias[_vidx]
        except (IndexError, TypeError):
            continue
        vias_by_component.setdefault(uf.find(_vpid), []).append(_via)
    for _vlist in vias_by_component.values():
        _vlist.sort(key=lambda v: (v.x, v.y))

    # CANONICAL component LABELS. uf.find() returns an arbitrary representative
    # decided by the union ORDER, which follows the order segments sit in the
    # board -- and the GUI and CLI hold identical copper in different order. The
    # partition is the same either way, but the LABELS are not, and downstream
    # code sorts on them: compute_component_mst_edges does
    # `comp_ids = sorted(comp_terminals)` and starts its tree from comp_ids[0],
    # so the whole MST (and the "longest edge" the multipoint router picks
    # first) depended on which copper happened to be written first. Measured on
    # eth_tap: both fronts found a 2.10mm longest edge but different pad pairs
    # (0-3 vs 3-1).
    #
    # Relabel by the component's own content: the smallest terminal index it
    # owns, else the smallest segment anchor. That is a property of the net, so
    # both fronts agree, and terminal-bearing components keep low ids (their
    # natural pad order), which preserves the previous "start from the first
    # terminal's component" behaviour on boards where order never differed.
    _first_term: Dict[int, int] = {}
    for i, r in components.items():
        if r not in _first_term or i < _first_term[r]:
            _first_term[r] = i
    _anchor: Dict[int, tuple] = {}
    for r, segs in segs_by_component.items():
        a = None
        for _s in segs:
            k = (min((_s.start_x, _s.start_y), (_s.end_x, _s.end_y)),
                 max((_s.start_x, _s.start_y), (_s.end_x, _s.end_y)), _s.layer)
            if a is None or k < a:
                a = k
        _anchor[r] = a

    _roots = set(components.values()) | set(copper_count) | set(segs_by_component)
    _BIG = len(pad_info) + 1

    def _canon_key(r):
        return (_first_term.get(r, _BIG), _anchor.get(r) is None, _anchor.get(r) or ())

    remap = {r: i for i, r in enumerate(sorted(_roots, key=_canon_key))}
    components = {i: remap[r] for i, r in components.items()}
    copper_count = {remap[r]: c for r, c in copper_count.items()}
    segs_by_component = {remap[r]: v for r, v in segs_by_component.items()}
    vias_by_component = {remap[r]: v for r, v in vias_by_component.items()
                         if r in remap}
    return components, copper_count, segs_by_component, vias_by_component


def compute_component_mst_edges(
    positions: List[Tuple[float, float]],
    components: Dict[int, int],
    deferred=frozenset(),
    passive=frozenset(),
) -> List[Tuple[int, int, float]]:
    """Minimum spanning tree over connected COMPONENTS of terminals (#317).

    Nodes are component ids; the distance between two components is the
    minimum Manhattan distance over their terminal pairs, and the chosen MST
    edge is realized by that closest pair. Joining N components takes exactly
    N-1 routed connections; intra-component edges never appear, so copper the
    authoritative checker already grades connected is never re-routed.

    Args:
        positions: (x, y) per terminal, indexed like pad_info
        components: {terminal index -> component id} (missing -> own index)

    Returns [(idx_a, idx_b, dist)] with indices into `positions`; idx_a is on
    the already-spanned side of the tree when the edge is added.

    ``deferred`` (component ids): components joined only after every other
    one is spanned -- a power net's components whose pads carry no current
    (power_paths.pads_without_current). The tree over the others is then the
    MST of the current-carrying pads alone (its TRUNK, which no current
    reaches through a deferred pad), and each deferred component hangs off
    the nearest spanned component as a branch. Empty: the plain MST.
    ``passive`` (terminal indices): terminals that carry no current; a trunk
    edge (between two components outside ``deferred``) is realized by a pair
    of the others where a component has one, so the trunk lands on the pads
    that carry the current, not on a pull-up beside them.
    """
    n = len(positions)
    comp_terminals: Dict[int, List[int]] = {}
    for i in range(n):
        comp_terminals.setdefault(components.get(i, i), []).append(i)
    comp_ids = sorted(comp_terminals)
    num_comps = len(comp_ids)
    if num_comps <= 1:
        return []

    # Classic O(C^2) Prim keyed on components, each candidate edge kept as its
    # realizing closest terminal pair. best[c] = (dist, term_in_tree, term_in_c)
    # is the cheapest connection from the current tree to component c. Growing
    # the tree relaxes each outside component against ONLY the newly added
    # component's terminals, so total terminal-pair work is sum(|A|*|B|) <=
    # N^2/2 -- same order as the old pad-position MST (a fresh power net is all
    # singleton components), never O(C^3) re-scans of tree-vs-outside pairs.
    # Deterministic: sorted component ids, strict-< relaxation, id tie-break.
    INF = float('inf')
    best: Dict[int, Tuple[float, int, int]] = {c: (INF, -1, -1) for c in comp_ids}

    trunk_terminals = {c: ([i for i in ts if i not in passive] or ts)
                       for c, ts in comp_terminals.items()} if passive else comp_terminals

    def terms(c, other):
        if c in deferred or other in deferred:
            return comp_terminals[c]
        return trunk_terminals[c]

    def relax(from_comp: int) -> None:
        for c, entry in best.items():
            for a in terms(from_comp, c):
                ax, ay = positions[a]
                for b in terms(c, from_comp):
                    bx, by = positions[b]
                    d = abs(ax - bx) + abs(ay - by)
                    if d < entry[0]:
                        entry = (d, a, b)
                best[c] = entry

    trunk = [c for c in comp_ids if c not in deferred]
    start = trunk[0] if trunk else comp_ids[0]
    del best[start]
    relax(start)
    edges: List[Tuple[int, int, float]] = []
    while best:
        pool = [c for c in best if c not in deferred] or list(best)
        next_comp = min(pool, key=lambda c: (best[c][0], c))
        d, a, b = best.pop(next_comp)
        edges.append((a, b, d))
        relax(next_comp)
    return edges


def find_stub_free_ends(segments: List[Segment], pads: List[Pad],
                        tolerance: float = 0.05,
                        coincidence_tol: float = COINCIDENCE_TOL) -> List[Tuple[float, float, str]]:
    """
    Find the free ends of a segment group (endpoints not connected to other segments or pads).

    Args:
        segments: Connected group of segments
        pads: Pads that might be connected to the segments
        tolerance: PAD-attach tolerance -- an endpoint this close to a pad
            center is a pad attach, not a free end. This is a pad-geometry
            heuristic, deliberately NOT the copper-coincidence tolerance.
        coincidence_tol: endpoint-to-endpoint coincidence (#320, the one
            shared COINCIDENCE_TOL; was exact 1um rounding before, so
            quantization-slop joins now correctly count as connected).

    Returns:
        List of (x, y, layer) tuples for free endpoints
    """
    if not segments:
        return []

    # Cluster endpoints with the ONE shared coincidence primitive (#320), then
    # count SEGMENT INCIDENCES per cluster -- not raw endpoint multiplicity. A
    # segment SHORTER than the tolerance contributes BOTH endpoints to one
    # cluster; raw counting made such a stub tip read "not alone" and the
    # whole stub lost its free end (lumenpnp PD7: fanout sub-grid jog, tip
    # 15um from its junction -> stub invisible to routing -> MPS reorder ->
    # board-wide re-roll). Degree of a cluster = segments with exactly ONE
    # endpoint in it; degree 1 = a chain tip (report the member farthest from
    # the incident segment's far end -- the true tip); degree 2+ = a joint.
    points = []
    for seg in segments:
        points.append((seg.start_x, seg.start_y, seg.layer))
        points.append((seg.end_x, seg.end_y, seg.layer))
    roots = cluster_coincident_points(points, coincidence_tol)
    from collections import defaultdict
    members: Dict[int, List[int]] = defaultdict(list)
    for pi, r in enumerate(roots):
        members[r].append(pi)

    pad_positions = [(p.global_x, p.global_y) for p in pads]

    def _near_pad(x, y):
        return any(abs(x - px) < tolerance and abs(y - py) < tolerance
                   for px, py in pad_positions)

    free_ends = []
    for r, pis in members.items():
        seg_hits: Dict[int, int] = defaultdict(int)
        for pi in pis:
            seg_hits[pi // 2] += 1
        open_segs = [si for si, c in seg_hits.items() if c == 1]
        if len(open_segs) == 1:
            si = open_segs[0]
            seg = segments[si]
            in_cluster = next(pi for pi in pis if pi // 2 == si)
            far = ((seg.end_x, seg.end_y) if in_cluster % 2 == 0
                   else (seg.start_x, seg.start_y))
            # Deterministic tie-break: max() returns the FIRST maximal item,
            # so two equidistant members were resolved by iteration order --
            # i.e. by the order segments happen to sit in the board. Fold the
            # point itself into the key so the winner is geometric.
            x, y, layer = max((points[pi] for pi in pis),
                              key=lambda p: ((p[0]-far[0])**2 + (p[1]-far[1])**2,
                                             p[0], p[1], p[2]))
            if not _near_pad(x, y):
                free_ends.append((round(x, POSITION_DECIMALS),
                                  round(y, POSITION_DECIMALS), layer))
        elif not open_segs and len(members) == 1:
            # The whole group is one sub-tolerance blob: report its raw
            # endpoints (old semantics) rather than nothing.
            seen = set()
            for pi in pis:
                x, y, layer = points[pi]
                key = (round(x, POSITION_DECIMALS), round(y, POSITION_DECIMALS), layer)
                if key not in seen and not _near_pad(x, y):
                    seen.add(key)
                    free_ends.append(key)

    # Sort: clusters are walked in `members` insertion order, which follows the
    # order segments sit in the board, so the free-end LIST order was
    # board-order dependent. Consumers take [0] as the representative endpoint
    # (see get_net_endpoints), so that leaked straight into routing decisions.
    return sorted(free_ends)


def get_stub_direction(segments: List[Segment], stub_x: float, stub_y: float, stub_layer: str,
                       tolerance: float = 0.05) -> Tuple[float, float]:
    """
    Find the direction a stub is pointing (from pad toward free end).

    Args:
        segments: List of segments for the net
        stub_x, stub_y: Position of the stub free end
        stub_layer: Layer of the stub
        tolerance: Distance tolerance for matching endpoints

    Returns:
        (dx, dy): Normalized direction vector pointing in the stub direction
    """
    # Find the segment that has this stub endpoint
    for seg in segments:
        if seg.layer != stub_layer:
            continue
        if getattr(seg, 'graphic', False):
            continue  # board art never defines a stub's direction (#583)

        # Check if start matches stub position
        if abs(seg.start_x - stub_x) < tolerance and abs(seg.start_y - stub_y) < tolerance:
            # Direction from end to start (toward the free end)
            dx = seg.start_x - seg.end_x
            dy = seg.start_y - seg.end_y
            length = math.sqrt(dx*dx + dy*dy)
            if length > 0:
                return (dx / length, dy / length)
            return (0, 0)

        # Check if end matches stub position
        if abs(seg.end_x - stub_x) < tolerance and abs(seg.end_y - stub_y) < tolerance:
            # Direction from start to end (toward the free end)
            dx = seg.end_x - seg.start_x
            dy = seg.end_y - seg.start_y
            length = math.sqrt(dx*dx + dy*dy)
            if length > 0:
                return (dx / length, dy / length)
            return (0, 0)

    # Fallback - no matching segment found
    return (0, 0)


def get_stub_segments(pcb_data: PCBData, net_id: int, stub_x: float, stub_y: float,
                      stub_layer: str, tolerance: float = 0.05,
                      net_segments_all: Optional[List[Segment]] = None) -> List[Segment]:
    """
    Get all segments that form a stub (from free end back to pad).

    Walks backwards from the stub free end through connected segments until
    reaching a pad or the segment chain ends.

    Args:
        pcb_data: PCB data containing segments and pads
        net_id: Net ID of the stub
        stub_x, stub_y: Position of the stub free end
        stub_layer: Layer of the stub
        tolerance: Distance tolerance for matching endpoints
        net_segments_all: the board's segments of `net_id` in board order,
            from a caller that asks for many stubs of one net while the
            board's copper stands still (a whole-board scan per stub
            otherwise). None reads them off the board.

    Returns:
        List of segments forming the stub, ordered from free end to pad
    """
    # Copper GRAPHICS are excluded: they are immovable art (#337), written
    # back from the original file with their original layer, so a stub walk
    # that picks one up hands immovable board copper to the layer-swap
    # machinery -- which then relayers it in pcb_data only, blinding the
    # obstacle map to the real copper (#583: apple1_aci_card tracks routed
    # through graphic clearance zones after a multipoint collapse "moved"
    # 96 F.Cu graphics to B.Cu).
    net_segments = [s for s in (pcb_data.segments if net_segments_all is None
                                else net_segments_all)
                    if s.net_id == net_id and s.layer == stub_layer
                    and not getattr(s, 'graphic', False)]
    net_pads = pcb_data.pads_by_net.get(net_id, [])
    pad_positions = [(p.global_x, p.global_y) for p in net_pads]

    result = []
    visited = set()
    current_x, current_y = stub_x, stub_y

    while True:
        # Find the connected segment at the current position. Among ALL segments
        # whose endpoint is within tolerance, take the CLOSEST -- not the first.
        # Picking the first let the walk "jump across" a short diagonal jog whose
        # far end sits right at the per-axis tolerance (a 0.05mm-per-axis jog == the
        # 0.05mm tolerance): the neighbour beyond the jog matched and the jog segment
        # was skipped, dropping it from the stub. A later layer-swap then relocated
        # only part of the stub and left a ~71um gap that severed the pad
        # (fpga_sdram /D0-). Closest-wins keeps the chain intact -- the true next
        # segment (shared endpoint, distance ~0) always beats a boundary-distance
        # neighbour, while the per-axis gate preserves the original match set.
        found = None
        best_d = None
        for seg in net_segments:
            if id(seg) in visited:
                continue
            if abs(seg.start_x - current_x) < tolerance and abs(seg.start_y - current_y) < tolerance:
                d = math.hypot(seg.start_x - current_x, seg.start_y - current_y)
                if best_d is None or d < best_d:
                    found, best_d, next_x, next_y = seg, d, seg.end_x, seg.end_y
            if abs(seg.end_x - current_x) < tolerance and abs(seg.end_y - current_y) < tolerance:
                d = math.hypot(seg.end_x - current_x, seg.end_y - current_y)
                if best_d is None or d < best_d:
                    found, best_d, next_x, next_y = seg, d, seg.start_x, seg.start_y

        if found is None:
            break

        result.append(found)
        visited.add(id(found))

        # Check if next position is at a pad (we've reached the pad end)
        at_pad = False
        for px, py in pad_positions:
            if abs(next_x - px) < tolerance and abs(next_y - py) < tolerance:
                at_pad = True
                break

        if at_pad:
            break

        current_x, current_y = next_x, next_y

    return result


def get_stub_vias(pcb_data: PCBData, net_id: int, stub_segments: List[Segment],
                  tolerance: float = 0.05) -> List:
    """
    Get vias that are part of a stub (e.g., pad vias from layer switching).

    Finds vias that are located at segment endpoints along the stub path.

    Args:
        pcb_data: PCB data containing vias
        net_id: Net ID of the stub
        stub_segments: List of segments forming the stub (from get_stub_segments)
        tolerance: Distance tolerance for matching positions

    Returns:
        List of Via objects that are part of the stub
    """
    if not stub_segments:
        return []

    # Collect all unique positions along the stub segments only
    # Don't add all pad positions - only positions actually on this stub path
    positions = set()
    for seg in stub_segments:
        positions.add((seg.start_x, seg.start_y))
        positions.add((seg.end_x, seg.end_y))

    # Find vias at these positions
    net_vias = [v for v in pcb_data.vias if v.net_id == net_id]
    stub_vias = []
    for via in net_vias:
        for px, py in positions:
            if abs(via.x - px) < tolerance and abs(via.y - py) < tolerance:
                stub_vias.append(via)
                break

    return stub_vias


def calculate_stub_via_barrel_length(stub_vias: List, stub_layer: str, pcb_data) -> float:
    """
    Calculate via barrel length for stub vias, using the stub layer as one endpoint.

    The barrel length is from the stub's layer to the pad's layer (where the via
    connects), not the via's full span.

    Args:
        stub_vias: List of Via objects in the stub
        stub_layer: Layer the stub segments are on
        pcb_data: PCBData with stackup info and pads

    Returns:
        Total via barrel length in mm
    """
    if not stub_vias or not pcb_data or not hasattr(pcb_data, 'get_via_barrel_length'):
        return 0.0
    from net_queries import via_height_in_length
    if not via_height_in_length(pcb_data):
        return 0.0      # #1731: the board counts no via height toward a length

    total = 0.0
    for via in stub_vias:
        if not via.layers or len(via.layers) < 2:
            continue

        # Find pad at this via position to determine the other layer
        pad_layer = None
        net_pads = pcb_data.pads_by_net.get(via.net_id, [])
        for pad in net_pads:
            if abs(pad.global_x - via.x) < 0.05 and abs(pad.global_y - via.y) < 0.05:
                # Find copper layer from pad's layers (filter out mask/paste layers and wildcards)
                for layer in pad.layers:
                    if layer.endswith('.Cu') and not layer.startswith('*'):
                        pad_layer = layer
                        break
                break

        if pad_layer and pad_layer != stub_layer:
            # Calculate barrel from stub layer to pad layer
            total += pcb_data.get_via_barrel_length(stub_layer, pad_layer)
        else:
            # No pad found or same layer - use the via's other END, read by
            # its type: a through via's ends are F.Cu/B.Cu whatever pair it
            # carries (found reviewing #1268).
            from geometry_utils import via_end_layers
            ends = via_end_layers(via)
            if stub_layer in ends:
                other_layer = ends[1] if ends[0] == stub_layer else ends[0]
                total += pcb_data.get_via_barrel_length(stub_layer, other_layer)

    return total


def drop_off_board_pads(pcb_data: PCBData, pads: List[Pad]) -> List[Pad]:
    """Drop pads whose centre is clearly outside the Edge.Cuts outline (#291).

    Such pads are unreachable -- the edge keep-out blocks every legal cell
    around the outline -- but the keep-out's blocked band only extends a few
    grid cells past the outline bbox, so an edge between TWO off-board pads
    routes entirely in the unblocked space beyond it and ships as board-edge
    DRC (framework_dock: TX/VBUS multipoint copper 20-50mm below the board).
    Filtering them out of the endpoint set means no copper is drawn toward
    them and no search is wasted; the pre-route warning in batch_route names
    them, and the final connectivity reconciliation still reports them as
    failed pads.

    So are the pads another terminal stands for in this run (`landing`,
    art_terminals): a route ends where such a pad is free, not on its middle.
    """
    from check_drc import make_off_board_test
    off_board = make_off_board_test(pcb_data.board_info)
    pads = [p for p in pads if not getattr(p, 'landing', '')]
    if off_board is None:
        return pads
    return [p for p in pads if not off_board(p.global_x, p.global_y)]


def make_off_board_link_end_test(pcb_data: PCBData):
    """Return f(net_id, x, y) -> True when a reported unconnected-link end is
    OFF the board (#1544), or None when the board has no outline to test.

    KiCad's connectivity knows nothing of the outline, so its unconnected
    links -- kicad-cli's and the exact-fill source's alike -- include links
    to and between the pads drop_off_board_pads (#291) takes out of every
    routing endpoint set. An end is off the board when the point itself is
    clearly outside the outline (make_off_board_test), or when it lies on a
    pad of its net that drop_off_board_pads drops: a nearest-approach anchor
    sits on the pad's copper, which can reach nearer the edge than the pad
    centre the #291 test reads. Copper drawn to such an end can only end
    outside the outline."""
    from check_drc import make_off_board_test
    from check_connected import _point_in_pad
    off_board = make_off_board_test(pcb_data.board_info)
    if off_board is None:
        return None
    off_pads = {}
    for nid, pads in pcb_data.pads_by_net.items():
        dropped = [p for p in pads if off_board(p.global_x, p.global_y)]
        if dropped:
            off_pads[nid] = dropped

    def test(net_id: int, x: float, y: float) -> bool:
        if off_board(x, y):
            return True
        return any(_point_in_pad(x, y, p, margin=0.05)
                   for p in off_pads.get(net_id, ()))
    return test


def routable(items) -> list:
    """`items` (a net's segments, vias or pads) without the protected Kelvin
    sense copper and sense pads (#1279, sense_branch.py): a net's new copper
    may join an existing sense branch only at its join pad, so the endpoint
    and terminal derivations below never offer the branch as a place to
    attach. The join pad is not tagged and stays an ordinary terminal."""
    return [x for x in items if not getattr(x, 'sense', '')]


def segment_end_rows(seg, coord, layer_idx) -> List[Tuple]:
    """A segment's endpoint rows ``(gx, gy, layer_idx, x, y)``, one per grid
    cell: both ends when they snap to different cells; else the START, unless
    only the END lies exactly on the shared cell's grid point (#1556).

    The row's original point is where a route launching from that cell welds,
    by a connector from the grid point. A fanout stub ends in a short
    grid-snap connector from its off-grid tip to the grid point; keeping its
    START offered only the off-grid tip, so every route from the stub re-laid
    that connector at its own width on top of the existing one -- a same-span
    twin that a later strip could take both copies of. An end exactly on the
    grid point needs no connector at all.
    """
    gx1, gy1 = coord.to_grid(seg.start_x, seg.start_y)
    gx2, gy2 = coord.to_grid(seg.end_x, seg.end_y)
    if (gx1, gy1) != (gx2, gy2):
        return [(gx1, gy1, layer_idx, seg.start_x, seg.start_y),
                (gx2, gy2, layer_idx, seg.end_x, seg.end_y)]
    if (on_grid_point(seg.end_x, seg.end_y, gx1, gy1, coord)
            and not on_grid_point(seg.start_x, seg.start_y, gx1, gy1, coord)):
        return [(gx1, gy1, layer_idx, seg.end_x, seg.end_y)]
    return [(gx1, gy1, layer_idx, seg.start_x, seg.start_y)]


def on_grid_point(x, y, gx, gy, coord, tol: float = 1e-6) -> bool:
    """Whether (x, y) IS cell (gx, gy)'s grid point (to 1 nm, KiCad's
    resolution): a weld there needs no connector."""
    fx, fy = coord.to_float(gx, gy)
    return abs(x - fx) <= tol and abs(y - fy) <= tol


def get_net_endpoints_anchor_split(pcb_data: PCBData, net_id: int,
                                   config: GridRouteConfig,
                                   anchor_a: Tuple[float, float],
                                   anchor_b: Tuple[float, float],
                                   island_points: Optional[set] = None
                                   ) -> Tuple[List, List, Optional[str]]:
    """Endpoint derivation for a KNOWN gap (the scoped net_rescue window).

    get_net_endpoints keeps only the two LARGEST copper groups as the
    route's two sides -- correct on a whole board, wrong inside a cropped
    rescue window: the crop can sever the main trunk into two large
    fragments that then win both slots, silently dropping the small island
    the rescue was aimed at (USB_D_P: the window cut the trunk at the USB
    connector, the A* tried to re-join trunk-to-trunk with its target
    parked in the fence ring, and the BGA ball island was never a target).

    Here the caller knows the gap: every copper endpoint, pad, and via of
    the net is assigned to the nearer of the two anchor points (the gap's
    ends, board mm). Trunk fragments land together on the trunk side no
    matter where the crop cut them; the rescued island lands opposite.
    Rows are get_net_endpoints-shaped: (gx, gy, layer_idx, orig_x, orig_y).

    island_points: when the caller knows the actual copper PARTITION (the
    rescue's union-find components), pass the island side's points as a set
    of (round(x,3), round(y,3), layer name) -- None for copper on every
    layer -- assignment is then by MEMBERSHIP, never
    proximity: island copper -> side B, everything else -> side A. The layer
    tells a pad on the top from the net's own track that ends under it on
    the back: by x and y alone that track's end stood on the pad's side, and
    the search arrived on the copper it had left. (A point without a layer,
    (x, y), stands for every one.) Without
    it, proximity mis-assigns whenever the gap is short and trunk copper
    passes nearer anchor B than the island does (dilemma M_COL4_L: a
    2.48mm gap put trunk cells on BOTH sides, the route joined
    trunk-to-trunk 4.5mm from the gap, and the rescue's verify undid it
    every retry -- the net shipped open though the window route existed).
    """
    from net_queries import expand_pad_layers

    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)
    ax, ay = anchor_a
    bx, by = anchor_b
    side_a: List = []
    side_b: List = []

    def _add(x, y, layer_idx, gx, gy):
        if island_points is not None:
            at = (round(x, 3), round(y, 3))
            on_island = any(k in island_points for k in
                            (at, at + (None,), at + (config.layers[layer_idx],)))
            (side_b if on_island else side_a).append((gx, gy, layer_idx, x, y))
            return
        da = (x - ax) ** 2 + (y - ay) ** 2
        db = (x - bx) ** 2 + (y - by) ** 2
        (side_a if da <= db else side_b).append((gx, gy, layer_idx, x, y))

    for seg in routable(pcb_data.segments):   # #1279
        if seg.net_id != net_id:
            continue
        layer_idx = layer_map.get(seg.layer)
        if layer_idx is None:
            continue
        for gx, gy, _li, x, y in segment_end_rows(seg, coord, layer_idx):
            _add(x, y, layer_idx, gx, gy)
    for pad in routable(drop_off_board_pads(pcb_data, pcb_data.pads_by_net.get(net_id, []))):
        gx, gy = coord.to_grid(pad.global_x, pad.global_y)
        for layer in expand_pad_layers(pad.layers, config.layers):
            layer_idx = layer_map.get(layer)
            if layer_idx is not None:
                _add(pad.global_x, pad.global_y, layer_idx, gx, gy)
    for via in routable(pcb_data.vias):
        if via.net_id != net_id:
            continue
        gx, gy = coord.to_grid(via.x, via.y)
        for layer in config.layers:
            layer_idx = layer_map.get(layer)
            if layer_idx is not None:
                _add(via.x, via.y, layer_idx, gx, gy)

    if not side_a or not side_b:
        return side_a, side_b, "anchor split produced an empty side"
    return side_a, side_b, None


def get_net_endpoints(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                      use_stub_free_ends: bool = False) -> Tuple[List, List, str]:
    """Deterministic wrapper: sort the endpoint lists by POSITION.

    The candidate lists are built by walking pcb_data.segments / pads, so their
    ORDER follows the order copper happens to sit in the board. Consumers take
    `sources[0]` / `targets[0]` as the net's representative endpoint -- notably
    layer_swap_optimization, which derives each net's src/tgt LAYER from them --
    so a different segment order silently flipped which end is "source".

    That is a real cross-front divergence, not a theoretical one. The GUI adds
    copper to the live board in its own order while the CLI writer emits it in
    another, so the same board (identical segment SET, 1159 of 1159) yields
    different segment ORDER. Measured on eth_tap step 11:

        /Thru Path/ETH0_MDC   run A: src=In1.Cu tgt=F.Cu
                              run B: src=F.Cu  tgt=In1.Cu   (flipped)

    which made the greedy swap-pair test `src1 == tgt2 and tgt1 == src2` match
    for two extra pairs (7 applied vs 5), changed MPS crossing conflicts
    (346 vs 348) and hence the routing order, and left 27 of 295 nets routed
    differently -- 3486 segments vs the CLI's 3428. Every earlier comparison
    used SETS, which is why the order difference stayed invisible.

    Sorting by the endpoint tuple (grid x, grid y, layer index, x, y) makes the
    representative a function of GEOMETRY rather than of board order, so both
    fronts agree regardless of how the copper got there. This is a behaviour
    change for the CLI too (its own order was equally arbitrary) and wants a
    corpus A/B before being treated as settled.
    """
    sources, targets, err = _get_net_endpoints_ordered(
        pcb_data, net_id, config, use_stub_free_ends)
    if sources:
        sources = sorted(sources)
    if targets:
        targets = sorted(targets)
    # Role assignment is left to the derivation below -- see the group-ordering
    # note in _get_net_endpoints_ordered. A blanket "smallest coordinate wins"
    # swap was tried TWICE and regressed both times (CLI 3538 vs GUI 3526/3516):
    # it is deterministic but routing-hostile, because it makes "source" an
    # arbitrary geometric corner and discards the meaning the derivation encodes
    # (route FROM established copper TO the unconnected end).
    return sources, targets, err


def _get_net_endpoints_ordered(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                               use_stub_free_ends: bool = False) -> Tuple[List, List, str]:
    """
    Find source and target endpoints for a net, considering segments, pads, and existing vias.

    Args:
        pcb_data: PCB data
        net_id: Net ID to find endpoints for
        config: Grid routing configuration
        use_stub_free_ends: If True, use only stub free ends (for diff pairs).
                           If False, use all segment endpoints (for single-ended).

    Returns:
        (sources, targets, error_message)
        - sources: List of (gx, gy, layer_idx, orig_x, orig_y)
        - targets: List of (gx, gy, layer_idx, orig_x, orig_y)
        - error_message: None if successful, otherwise describes why routing can't proceed
    """
    # Import expand_pad_layers locally to avoid circular import
    from net_queries import expand_pad_layers

    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)

    # #1279: a protected sense branch is never a terminal (`routable`).
    net_segments = routable(s for s in pcb_data.segments if s.net_id == net_id)
    net_pads = routable(drop_off_board_pads(pcb_data, pcb_data.pads_by_net.get(net_id, [])))
    net_vias = routable(v for v in pcb_data.vias if v.net_id == net_id)

    # Case 1: Multiple segment groups
    if len(net_segments) >= 2:
        groups = find_connected_groups(net_segments, vias=net_vias)
        if len(groups) >= 2:
            groups.sort(key=len, reverse=True)

            # If the net also has pads connected to none of the copper groups,
            # those pads are genuine terminals and must not be dropped. A freshly
            # fanned-out stub can fragment into several co-located groups (e.g. a
            # layer swap splitting it across a via); treating two such fragments
            # as the net's two terminals discards the real far pad and collapses
            # the span to ~0. So when unconnected pads exist, use ALL groups'
            # free ends as one side and the unconnected pads as the other -
            # the same shape as the single-group Case 2 below, generalized.
            if use_stub_free_ends:
                all_seg_points = set()
                for g in groups:
                    for seg in g:
                        all_seg_points.add((round(seg.start_x, POSITION_DECIMALS), round(seg.start_y, POSITION_DECIMALS)))
                        all_seg_points.add((round(seg.end_x, POSITION_DECIMALS), round(seg.end_y, POSITION_DECIMALS)))
                unconnected_pads = []
                for pad in net_pads:
                    px, py = round(pad.global_x, POSITION_DECIMALS), round(pad.global_y, POSITION_DECIMALS)
                    if not any(abs(px - sx) < 0.05 and abs(py - sy) < 0.05 for sx, sy in all_seg_points):
                        unconnected_pads.append(pad)
                if unconnected_pads:
                    sources = []
                    for g in groups:
                        for x, y, layer in find_stub_free_ends(g, net_pads):
                            layer_idx = layer_map.get(layer)
                            if layer_idx is not None:
                                gx, gy = coord.to_grid(x, y)
                                sources.append((gx, gy, layer_idx, x, y))
                    targets = []
                    for pad in unconnected_pads:
                        gx, gy = coord.to_grid(pad.global_x, pad.global_y)
                        for layer in expand_pad_layers(pad.layers, config.layers):
                            layer_idx = layer_map.get(layer)
                            if layer_idx is not None:
                                targets.append((gx, gy, layer_idx, pad.global_x, pad.global_y))
                    if sources and targets:
                        return sources, targets, None

            # Which group is the SOURCE must not depend on board order.
            # find_connected_groups walks net_segments in order, so groups[0]
            # was simply whichever group owned the earliest segment in the
            # board -- and the GUI and CLI emit copper in different orders.
            # Measured on eth_tap: identical copper, identical endpoint
            # coordinates, but /Thru Path/ETH0_MDC read src=In1.Cu/tgt=F.Cu in
            # one front and src=F.Cu/tgt=In1.Cu in the other. That flip fed the
            # greedy swap-pair test and cascaded into a board-wide re-route.
            #
            # Rank by COPPER, not by coordinates. Routing extends from the
            # established trunk toward the smaller stub: the bigger group offers
            # more anchor points for the search to launch from, and the smaller
            # one is a tighter, better-defined goal. Coordinates enter only as a
            # last-resort tie-break, so the rule stays geometric but is never
            # decided by an arbitrary corner (that variant was tried twice and
            # regressed both fronts).
            def _group_rank(g):
                total = 0.0
                anchor = None
                for _sg in g:
                    total += math.hypot(_sg.end_x - _sg.start_x,
                                        _sg.end_y - _sg.start_y)
                    a = (min((_sg.start_x, _sg.start_y), (_sg.end_x, _sg.end_y)),
                         max((_sg.start_x, _sg.start_y), (_sg.end_x, _sg.end_y)),
                         _sg.layer)
                    if anchor is None or a < anchor:
                        anchor = a
                # more segments first, then more copper, then geometry
                return (-len(g), -total, anchor)

            _ranked = sorted(groups, key=_group_rank)
            source_segs = _ranked[0]
            target_segs = _ranked[1]

            if use_stub_free_ends:
                # For diff pairs: use only stub free ends (tips not connected to pads)
                source_free_ends = find_stub_free_ends(source_segs, net_pads)
                target_free_ends = find_stub_free_ends(target_segs, net_pads)

                sources = []
                for x, y, layer in source_free_ends:
                    layer_idx = layer_map.get(layer)
                    if layer_idx is not None:
                        gx, gy = coord.to_grid(x, y)
                        sources.append((gx, gy, layer_idx, x, y))

                targets = []
                for x, y, layer in target_free_ends:
                    layer_idx = layer_map.get(layer)
                    if layer_idx is not None:
                        gx, gy = coord.to_grid(x, y)
                        targets.append((gx, gy, layer_idx, x, y))

                # #545 F5: a group with NO usable stub tip (both tips on pads,
                # or a closed loop) left its side EMPTY, the guard below
                # failed, and the pair fell through every later case to
                # "Cannot determine endpoints" -- unroutable even though the
                # group has perfectly good copper. Case 2 has always had this
                # fallback ("Single-ended (or no free tip found): use all
                # segment endpoints"); Case 1 was missing the else limb.
                # Per-side, so a healthy tip on the other side keeps its
                # tight diff-pair semantics.
                for _side, _segs_fb in ((sources, source_segs),
                                        (targets, target_segs)):
                    if _side:
                        continue
                    for seg in _segs_fb:
                        layer_idx = layer_map.get(seg.layer)
                        if layer_idx is not None:
                            _side.extend(segment_end_rows(seg, coord,
                                                          layer_idx))
            else:
                # For single-ended: use all segment endpoints
                sources = []
                for seg in source_segs:
                    layer_idx = layer_map.get(seg.layer)
                    if layer_idx is not None:
                        sources.extend(segment_end_rows(seg, coord, layer_idx))

                targets = []
                for seg in target_segs:
                    layer_idx = layer_map.get(seg.layer)
                    if layer_idx is not None:
                        targets.extend(segment_end_rows(seg, coord, layer_idx))

                # Each group's VIAS are route terminals on every routing layer
                # (PR #534): a via spans the stack, and Case 2 below has
                # exposed vias this way since the original import -- Case 1
                # never did, an oversight, not a decision. The gap bites when
                # a group's segments all sit on layers this run can't route
                # (an F.Cu escape stub + via from a previous fanout step,
                # routed --layers In*): the group's only terminals are on the
                # FORBIDDEN full-stack-appended layer, and the net survives
                # only through the stub-swap rescue ladder (measured on the
                # repro: 18 segments + 2 via-in-pads vs a direct 3-segment
                # route through the existing vias once vias are terminals).
                # Membership mirrors find_connected_groups exactly: grouping
                # unions across layers only where a via coincides with a
                # segment ENDPOINT, so endpoint proximity IS the group's via
                # set (same 0.05 box as Case 2's pad test). Sorted by
                # position: net_vias arrives in board order, which differs
                # between the text parser and pcbnew (the 6515b1c GUI/CLI
                # order-independence class).
                def _group_via_terminals(g):
                    pts = set()
                    for _sg in g:
                        pts.add((_sg.start_x, _sg.start_y))
                        pts.add((_sg.end_x, _sg.end_y))
                    vlist = [v for v in net_vias
                             if any(abs(v.x - px) < 0.05 and abs(v.y - py) < 0.05
                                    for px, py in pts)]
                    vlist.sort(key=lambda v: (round(v.x, POSITION_DECIMALS),
                                              round(v.y, POSITION_DECIMALS)))
                    return vlist
                for _vlist, _side in ((_group_via_terminals(source_segs), sources),
                                      (_group_via_terminals(target_segs), targets)):
                    for _via in _vlist:
                        gx, gy = coord.to_grid(_via.x, _via.y)
                        for _vlayer in config.layers:
                            if not via_on_layer(_via, _vlayer):
                                continue    # a blind/micro via: its span only
                            layer_idx = layer_map.get(_vlayer)
                            if layer_idx is not None:
                                _side.append((gx, gy, layer_idx, _via.x, _via.y))

            if sources and targets:
                return sources, targets, None

    # Case 2: One segment group + unconnected pads
    if len(net_segments) >= 1 and len(net_pads) >= 1:
        groups = find_connected_groups(net_segments, vias=net_vias)
        if len(groups) == 1:
            # Check if any pad is NOT connected to the segment group.
            # #545 F8: the shared layer-gated, mid-segment-aware, via-in-pad-
            # aware test (the multipoint path's _pad_on_group). The old check
            # compared the pad centre to segment ENDPOINTS on ANY layer within
            # 0.05mm: a B.Cu pad near an In1.Cu endpoint with no via graded
            # "connected", Case 2 skipped it, and Case 4 below then declared
            # the net "already routed" without ever verifying -- a silently
            # dropped net (rescue usually recovered it, loudly). It also
            # missed genuine MID-SEGMENT contact, manufacturing redundant
            # route legs.
            seg_group = groups[0]
            unconnected_pads = [
                pad for pad, on in zip(net_pads, _first_groups(net_pads, groups, net_vias, config.layers))
                if on is None]

            if unconnected_pads:
                # Build source endpoints from the segment group, unconnected pad(s)
                # as target.
                sources = []
                stub_free_ends = (find_stub_free_ends(seg_group, net_pads)
                                  if use_stub_free_ends else [])
                if stub_free_ends:
                    # Diff pairs: launch only from the genuine stub tip (the free
                    # end NOT coincident with a pad). Using all segment endpoints
                    # here would expose the end sitting on the BGA ball pad and the
                    # interior dogleg vertices as candidates - both inside the
                    # keepout - and the closest-pair selector would pick the ball
                    # pad (tightly pitched, perfectly aligned P||N) over the
                    # escaped tip outside the zone, placing the launch inside the
                    # blocked region.
                    for x, y, layer in stub_free_ends:
                        layer_idx = layer_map.get(layer)
                        if layer_idx is not None:
                            gx, gy = coord.to_grid(x, y)
                            sources.append((gx, gy, layer_idx, x, y))
                else:
                    # Single-ended (or no free tip found): use all segment endpoints.
                    for seg in seg_group:
                        layer_idx = layer_map.get(seg.layer)
                        if layer_idx is not None:
                            sources.extend(segment_end_rows(seg, coord,
                                                            layer_idx))

                targets = []
                for pad in unconnected_pads:
                    gx, gy = coord.to_grid(pad.global_x, pad.global_y)
                    # Expand wildcard layers like "*.Cu" to actual routing layers
                    expanded_layers = expand_pad_layers(pad.layers, config.layers)
                    for layer in expanded_layers:
                        layer_idx = layer_map.get(layer)
                        if layer_idx is not None:
                            targets.append((gx, gy, layer_idx, pad.global_x, pad.global_y))

                # Add existing vias as endpoints - they can be routed to on any layer
                # Determine if via is near stub (add to sources) or near unconnected pads (add to targets)
                # Note: All vias are through-hole, connecting ALL routing layers
                for via in net_vias:
                    gx, gy = coord.to_grid(via.x, via.y)
                    # Check if via is near any unconnected pad
                    near_unconnected = False
                    for pad in unconnected_pads:
                        if abs(via.x - pad.global_x) < 0.1 and abs(via.y - pad.global_y) < 0.1:
                            near_unconnected = True
                            break
                    # For diff pairs, if we already have a routable stub-tip source
                    # (sources non-empty from find_stub_free_ends above), don't also
                    # expose the layer-spanning via that anchors the stub to its BGA
                    # ball pad: that via sits inside the keepout and, being a tight
                    # ball-pitch P||N pair, would beat the fanned-out escaped tips in
                    # the closest-pair selector and launch the pair from inside the
                    # blocked zone. Only keep the via when no tip was usable (e.g.
                    # the tip is on an unmapped layer) or it lands on the target pad.
                    if (use_stub_free_ends and sources and not near_unconnected):
                        continue
                    # Add via as endpoint on every routing layer it reaches: all
                    # of them for a through via, its span for a blind/micro one.
                    for layer in config.layers:
                        if not via_on_layer(via, layer):
                            continue
                        layer_idx = layer_map.get(layer)
                        if layer_idx is not None:
                            if near_unconnected:
                                targets.append((gx, gy, layer_idx, via.x, via.y))
                            else:
                                sources.append((gx, gy, layer_idx, via.x, via.y))

                if sources and targets:
                    return sources, targets, None

    # Case 3: No segments, just pads - route between pads
    if len(net_segments) == 0 and len(net_pads) >= 2:
        # #545 F7: a via whose barrel OVERLAPS a pad (via-in-pad escape from
        # a fanout step, or rip leftovers) is genuinely connected to it and
        # spans the whole stack -- offer it as an all-layer terminal on that
        # pad's side. Without this, an SMD pad whose only escape is its
        # via-in-pad was confined to its own layer: the router dropped a
        # SECOND via next to the invisible one, or failed outright on a
        # congested pad layer. Overlap test (via radius), not a proximity
        # box: with no segments on the net, only physical overlap connects.
        # Position-sorted for GUI/CLI order-independence.
        def _pad_via_terminals(pad, side):
            svias = sorted((v for v in net_vias
                            if math.hypot(v.x - pad.global_x, v.y - pad.global_y)
                            <= (v.size or 0) / 2 + 1e-3),
                           key=lambda v: (v.x, v.y))
            for v in svias:
                vgx, vgy = coord.to_grid(v.x, v.y)
                for _layer in config.layers:
                    if not via_on_layer(v, _layer):
                        continue    # a blind/micro via: its span only
                    layer_idx = layer_map.get(_layer)
                    if layer_idx is not None:
                        side.append((vgx, vgy, layer_idx, v.x, v.y))

        # Use first pad as source, rest as targets
        sources = []
        pad = net_pads[0]
        gx, gy = coord.to_grid(pad.global_x, pad.global_y)
        # Expand wildcard layers like "*.Cu" to actual routing layers
        expanded_layers = expand_pad_layers(pad.layers, config.layers)
        for layer in expanded_layers:
            layer_idx = layer_map.get(layer)
            if layer_idx is not None:
                sources.append((gx, gy, layer_idx, pad.global_x, pad.global_y))
        _pad_via_terminals(pad, sources)

        targets = []
        for pad in net_pads[1:]:
            gx, gy = coord.to_grid(pad.global_x, pad.global_y)
            # Expand wildcard layers like "*.Cu" to actual routing layers
            expanded_layers = expand_pad_layers(pad.layers, config.layers)
            for layer in expanded_layers:
                layer_idx = layer_map.get(layer)
                if layer_idx is not None:
                    targets.append((gx, gy, layer_idx, pad.global_x, pad.global_y))
            _pad_via_terminals(pad, targets)

        if sources and targets:
            return sources, targets, None

    # Case 4: Single segment, check if it connects two pads already
    if len(net_segments) == 1 and len(net_pads) >= 2:
        # Segment already connects pads - nothing to route
        return [], [], "Net has 1 segment connecting pads - already routed"

    # Determine why we can't route
    if len(net_segments) == 0 and len(net_pads) < 2:
        return [], [], f"Net has no segments and only {len(net_pads)} pad(s) - need at least 2 endpoints"
    if len(net_segments) >= 1:
        groups = find_connected_groups(net_segments, vias=net_vias)
        if len(groups) == 1:
            return [], [], "Net segments are already connected (single group) with no unconnected pads"

    return [], [], f"Cannot determine endpoints: {len(net_segments)} segments, {len(net_pads)} pads"


def get_multipoint_net_pads(*args, **kwargs):
    """Deterministic wrapper: order multi-point terminals by POSITION.

    The terminal list is assembled by walking connected groups / pads, so its
    ORDER follows the order copper sits in the board -- and the GUI and CLI hold
    identical copper in different order. Terminal INDICES are the identity used
    downstream: get_terminal_component_info keys components by them and
    compute_component_mst_edges builds its tree over them, so a relabelling
    changes which MST edge is "pads 0 and 3" versus "pads 3 and 1" and hence
    which leg Phase 1 routes first.

    Measured on eth_tap /Thru Path/ETH0_A1V2 (5 pads): the two fronts produced
    the SAME five points and geometrically the SAME tree (edges 1.7, 2.100001,
    1.600001, 2.0) with terminals 0 and 1 swapped -- (58.7,37.5) and
    (58.7,40.5). Sorting by position makes the labelling a property of the net.
    Geometry is unchanged, so this cannot pick a worse tree; it only fixes which
    equivalent labelling both fronts agree on.
    """
    out = _get_multipoint_net_pads_unordered(*args, **kwargs)
    if not out:
        return out
    try:
        return sorted(out, key=lambda t: (t[3], t[4], t[2]))
    except (IndexError, TypeError):
        return out


def _get_multipoint_net_pads_unordered(
    pcb_data: PCBData,
    net_id: int,
    config: GridRouteConfig
) -> Optional[List[Tuple]]:
    """
    Check if a net has 3+ unconnected endpoints (multi-point net) and return stub endpoints.

    Multi-point nets need special handling - they can't be routed with a single
    A* path. Instead, they need incremental routing: closest pair first, then
    tap into existing track for remaining pads.

    Handles two cases:
    1. No segments, 3+ pads -> return pad positions
    2. 3+ disconnected segment groups -> return stub endpoints (free ends)

    Args:
        pcb_data: PCB data
        net_id: Net ID to check
        config: Grid routing configuration

    Returns:
        List of endpoint info if multi-point: [(gx, gy, layer_idx, orig_x, orig_y, endpoint_obj), ...]
        None if not a multi-point net
    """
    # Import expand_pad_layers locally to avoid circular import
    from net_queries import expand_pad_layers

    coord = GridCoord(config.grid_step)
    layer_map = build_layer_map(config.layers)

    # #1279: a protected sense branch is never a terminal (`routable`).
    net_segments = routable(s for s in pcb_data.segments if s.net_id == net_id)
    # Unnumbered pads (pad_number == "") are paste/thermal artifacts that KiCad
    # does not netlist individually; they must not become routing targets or
    # they show up as failed pads with component_ref '?' (issue #94). They are
    # still copper, so they keep blocking via pcb_data.pads_by_net elsewhere.
    net_pads = [p for p in routable(drop_off_board_pads(pcb_data, pcb_data.pads_by_net.get(net_id, [])))
                if (p.pad_number or '').strip() != '']
    net_vias = routable(v for v in pcb_data.vias if v.net_id == net_id)

    # Case 1: No segments and 3+ pads
    if len(net_segments) == 0 and len(net_pads) >= 3:
        pad_info = []
        for pad in net_pads:
            gx, gy = coord.to_grid(pad.global_x, pad.global_y)
            # Expand wildcard layers like "*.Cu" to actual routing layers
            expanded_layers = expand_pad_layers(pad.layers, config.layers)
            # Use FIRST layer for MST calculation (one entry per physical pad)
            # The tap routing will create targets on ALL layers for through-hole pads
            for layer in expanded_layers:
                layer_idx = layer_map.get(layer)
                if layer_idx is not None:
                    pad_info.append((gx, gy, layer_idx, pad.global_x, pad.global_y, pad))
                    break  # Only one entry per physical pad for MST
            else:
                # Fallback: if no layers matched, use first routing layer
                if config.layers:
                    pad_info.append((gx, gy, 0, pad.global_x, pad.global_y, pad))
        return pad_info if len(pad_info) >= 3 else None

    # Cases 2+3 unified (issue #8 root cause): when the net already has copper
    # (fanout stubs, a previous pass's partial routes), the endpoint set must
    # cover EVERY copper island and EVERY pad with no copper:
    #   - one representative endpoint per connected segment group: its first
    #     free end, or - when a group terminates entirely at pads and has no
    #     dangling ends - a pad on the group / any segment endpoint, so
    #     islands are never silently skipped;
    #   - every pad not connected to any group (point-on-segment test against
    #     each group's copper, not just endpoint coincidence).
    # The old Case 2 returned only group free ends whenever there were >= 3
    # groups, dropping pads with no copper entirely: a 23-pad +3V3 net was
    # detected as "6 pads", routed, and reported fully connected while 11
    # pads had no copper at all.
    if len(net_segments) >= 1:
        groups = find_connected_groups(net_segments, vias=net_vias)

        def _pad_layers(pad):
            return expand_pad_layers(pad.layers, config.layers)

        def _append_pad(endpoint_info, pad):
            gx, gy = coord.to_grid(pad.global_x, pad.global_y)
            for layer in _pad_layers(pad):
                layer_idx = layer_map.get(layer)
                if layer_idx is not None:
                    endpoint_info.append((gx, gy, layer_idx, pad.global_x, pad.global_y, pad))
                    return
            if config.layers:
                endpoint_info.append((gx, gy, 0, pad.global_x, pad.global_y, pad))

        # Partition pads into per-group connected sets and the unconnected rest
        pads_on_group = [[] for _ in groups]
        unconnected_pads = []
        for pad, gi in zip(net_pads, _first_groups(net_pads, groups, net_vias, config.layers)):
            (unconnected_pads if gi is None else pads_on_group[gi]).append(pad)

        endpoint_info = []
        for gi, group in enumerate(groups):
            # #545 F4: prefer a VIA of the group as its representative
            # terminal. The old choice, free_ends[0], is the SORTED-SMALLEST
            # free end -- an arbitrary geometric corner pinned to one
            # segment's layer -- which skewed MST edge realization and gave
            # Phase 3 a single-layer target. A via spans the stack: with the
            # stub carrying the real net id (F3), _pad_all_layer_reach sees
            # the via under the terminal and offers it on EVERY layer.
            # Membership mirrors find_connected_groups (a via joins a group
            # at a segment endpoint); position-sorted for GUI/CLI
            # order-independence (net_vias arrives in board order).
            _gpts = set()
            for _sg in group:
                _gpts.add((_sg.start_x, _sg.start_y))
                _gpts.add((_sg.end_x, _sg.end_y))
            _gvias = sorted((v for v in net_vias
                             if any(abs(v.x - px) < 0.05 and abs(v.y - py) < 0.05
                                    for px, py in _gpts)),
                            key=lambda v: (v.x, v.y))
            if _gvias:
                _gv = _gvias[0]
                _vlayer = next(
                    (_sg.layer for _sg in group
                     if (abs(_sg.start_x - _gv.x) < 0.05
                         and abs(_sg.start_y - _gv.y) < 0.05)
                     or (abs(_sg.end_x - _gv.x) < 0.05
                         and abs(_sg.end_y - _gv.y) < 0.05)),
                    group[0].layer)
                layer_idx = layer_map.get(_vlayer)
                if layer_idx is not None:
                    gx, gy = coord.to_grid(_gv.x, _gv.y)
                    endpoint_info.append((gx, gy, layer_idx, _gv.x, _gv.y,
                                          _make_endpoint_stub(_gv.x, _gv.y,
                                                              _vlayer, net_id)))
                    continue
            free_ends = find_stub_free_ends(group, net_pads)
            if free_ends:
                x, y, layer = free_ends[0]
                layer_idx = layer_map.get(layer)
                if layer_idx is not None:
                    endpoint_info.append((
                        coord.to_grid(x, y)[0],
                        coord.to_grid(x, y)[1],
                        layer_idx,
                        x,
                        y,
                        _make_endpoint_stub(x, y, layer, net_id)
                    ))
                    continue
            # No usable free end: represent the island by one of its pads,
            # else by any segment endpoint, so it still gets tied in.
            if pads_on_group[gi]:
                _append_pad(endpoint_info, pads_on_group[gi][0])
            else:
                seg = group[0]
                layer_idx = layer_map.get(seg.layer)
                if layer_idx is not None:
                    gx, gy = coord.to_grid(seg.start_x, seg.start_y)
                    endpoint_info.append((gx, gy, layer_idx, seg.start_x, seg.start_y,
                                          _make_endpoint_stub(seg.start_x, seg.start_y,
                                                              seg.layer, net_id)))

        for pad in unconnected_pads:
            _append_pad(endpoint_info, pad)

        return endpoint_info if len(endpoint_info) >= 3 else None

    return None


def get_stub_endpoints(pcb_data: PCBData, net_ids: List[int]) -> List[Tuple[float, float, str]]:
    """Get free end positions of unrouted net stubs for proximity avoidance.

    Returns list of (x, y, layer) tuples - includes layer for same-layer filtering.
    """
    stubs = []
    # One pass over the board's copper, not one per net: a builder asks for
    # every unrouted net on every prepare.
    wanted = set(net_ids)
    segs_by_net = _segments_by_net(pcb_data.segments, wanted)
    vias_by_net: Dict[int, list] = {}
    for v in pcb_data.vias:
        if v.net_id in wanted:
            vias_by_net.setdefault(v.net_id, []).append(v)
    for net_id in net_ids:
        net_segments = segs_by_net.get(net_id, [])
        if len(net_segments) < 2:
            continue
        stubs.extend(_net_stub_ends(net_id, net_segments, vias_by_net.get(net_id, []),
                                    pcb_data.pads_by_net.get(net_id, [])))
    return stubs


def _segments_by_net(segments, wanted) -> Dict[int, list]:
    """{net: its segments in list order} for the nets in `wanted`. The nets
    are read and grouped at C speed (a stable sort keeps each net's list
    order) and only the wanted segments are touched: a prepare asks for every
    unrouted net, and walking a 100k-segment board in Python per ask was most
    of get_stub_endpoints. Any odd net id falls back to the plain walk."""
    out: Dict[int, list] = {}
    try:
        nid = np.fromiter(map(_SEG_NET_OF, segments), dtype=np.int64,
                          count=len(segments))
        want = np.fromiter((n for n in wanted if type(n) is int), dtype=np.int64)
        if len(want) != len(wanted):
            raise TypeError('a non-integer net id')
    except (AttributeError, TypeError, ValueError, OverflowError):
        for s in segments:
            if s.net_id in wanted:
                out.setdefault(s.net_id, []).append(s)
        return out
    idx = np.flatnonzero(np.isin(nid, want))
    if not idx.size:
        return out
    idx = idx[np.argsort(nid[idx], kind='stable')]
    keys = nid[idx]
    cuts = np.flatnonzero(keys[1:] != keys[:-1]) + 1
    for chunk in np.split(idx, cuts):
        rows = chunk.tolist()
        out[int(nid[rows[0]])] = [segments[i] for i in rows]
    return out


# net_id -> (key, free ends): a net's stub ends are a pure function of the
# values `_net_stub_ends_key` reads, and every prepare asks for every unrouted
# net's, so a net whose copper did not change since it was last asked is
# answered from here (a strip of copper art is ~0.02 s of grouping per ask).
_STUB_ENDS_MEMO: "OrderedDict[int, tuple]" = OrderedDict()
_STUB_ENDS_MEMO_MAX = 4096


def _net_stub_ends_key(net_segments, net_vias, net_pads):
    """Every input `_net_stub_ends` reads, in order: segment ends and layers
    (grouping, free ends), the filled-graphic fields (`_in_own_fill`), via
    positions and spans, pad centres (`find_stub_free_ends`). A copper
    graphic is input art no pass edits (#337), so it stands by its identity
    -- the memo keeps the segments alive, so an id is never reused under it;
    reading every field of 89k art segments per ask was most of the cost."""
    # Read at C speed in two runs -- the art by identity, the rest by its
    # fields -- with the art/rest pattern alongside, which pins the order: two
    # keys are equal exactly when the one-tuple form below would be.
    try:
        flags = tuple(map(_SEG_GRAPHIC_OF, net_segments))
        segs_key = ('split', flags,
                    tuple(map(id, itertools.compress(net_segments, flags))),
                    tuple(map(_STUB_KEY_FIELDS, itertools.compress(
                        net_segments, map(operator.not_, flags)))))
    except AttributeError:
        segs_key = tuple(id(s) if getattr(s, 'graphic', False) else
                         (s.start_x, s.start_y, s.end_x, s.end_y, s.layer,
                          getattr(s, 'graphic_ring', None), getattr(s, 'graphic_kind', ''),
                          getattr(s, 'graphic_circle', None), getattr(s, 'owner_ref', ''))
                         for s in net_segments)
    return (segs_key,
            tuple((v.x, v.y, tuple(v.layers or ()), getattr(v, 'via_type', ''))
                  for v in net_vias),
            tuple((p.global_x, p.global_y) for p in net_pads))


def _net_stub_ends(net_id, net_segments, net_vias, net_pads):
    """The free ends of one net's stubs (see get_stub_endpoints)."""
    key = _net_stub_ends_key(net_segments, net_vias, net_pads)
    hit = _STUB_ENDS_MEMO.get(net_id)
    if hit is not None and hit[0] == key:
        _STUB_ENDS_MEMO.move_to_end(net_id)
        return hit[1]
    ends = []
    groups = find_connected_groups(net_segments, vias=net_vias)
    if len(groups) >= 2:
        for group in groups:
            # Include all free ends with their layers (for same-layer filtering)
            ends.extend(find_stub_free_ends(group, net_pads) or ())
    if ends:
        inside = _in_own_fill(net_segments, net_vias, ends)
        if inside is not None:
            ends = [e for k, e in enumerate(ends) if not inside[k]]
    ends = tuple(ends)
    # the segments ride along so the art's ids in the key stay theirs
    _STUB_ENDS_MEMO[net_id] = (key, ends, tuple(net_segments))
    _STUB_ENDS_MEMO.move_to_end(net_id)
    while len(_STUB_ENDS_MEMO) > _STUB_ENDS_MEMO_MAX:
        _STUB_ENDS_MEMO.popitem(last=False)
    return ends


def _in_own_fill(net_segments, net_vias, ends):
    """Per free end ``(x, y, layer)``: whether it lies inside one of the net's
    own FILLED copper graphics (#1181) -- on its layer, or, for an end at one
    of the net's vias, on any layer the via reaches. None when the net has no
    filled graphic (nothing to test).

    Such an end is not free: the copper continues there, through a fill the
    segment graph cannot see. A strip of copper art bridged on the other layer
    (two vias per bridge, each landing in a filled diamond) otherwise reads as
    hundreds of two-ended stubs per net, every one a proximity source on every
    prepare (15,129 on a 43-strip board, where 173 are real ends)."""
    if not any(getattr(s, 'graphic_ring', None) for s in net_segments):
        return None
    from check_drc import filled_graphic_shapes
    from check_connected import points_in_polygon_mask
    from geometry_utils import via_copper_layers

    class _Segs:
        segments = net_segments
    shapes = [sh for sh in filled_graphic_shapes(_Segs) if len(sh.ring) >= 3]
    if not shapes:
        return None
    fill_layers = sorted({sh.layer for sh in shapes})
    via_layers = {}
    for v in net_vias:
        via_layers.setdefault((round(v.x, 3), round(v.y, 3)), set()).update(
            via_copper_layers(v, fill_layers) or fill_layers)
    xs = np.array([e[0] for e in ends], dtype=np.float64)
    ys = np.array([e[1] for e in ends], dtype=np.float64)
    # which layers each end reaches: its own, and its via's
    on = {ly: np.array([e[2] == ly or ly in via_layers.get((round(e[0], 3), round(e[1], 3)), ())
                        for e in ends]) for ly in fill_layers}
    inside = np.zeros(len(ends), dtype=bool)
    for sh in shapes:
        ring = np.asarray(sh.ring, dtype=np.float64)
        x0, y0 = ring.min(axis=0)
        x1, y1 = ring.max(axis=0)
        cand = np.flatnonzero(on[sh.layer] & ~inside & (ys >= y0) & (ys <= y1)
                              & (xs >= x0 - 1e-6) & (xs <= x1 + 1e-6))
        if not len(cand):
            continue
        if sh.circle:       # set only for a circle (filled_graphic_shapes)
            cx, cy, r = sh.circle
            hit = np.array([math.hypot(xs[k] - cx, ys[k] - cy) <= r for k in cand])
        else:
            hit = points_in_polygon_mask(xs[cand], ys[cand], list(sh.ring))
        inside[cand[hit]] = True
    return inside


def segments_intersect(a1: Tuple[float, float], a2: Tuple[float, float],
                       b1: Tuple[float, float], b2: Tuple[float, float]) -> bool:
    """Check if line segment a1-a2 intersects line segment b1-b2.

    Uses the counter-clockwise orientation test for robust intersection detection.
    """
    def ccw(A, B, C):
        return (C[1] - A[1]) * (B[0] - A[0]) > (B[1] - A[1]) * (C[0] - A[0])

    # Check if segments share an endpoint (not a real crossing)
    eps = 0.001
    for p1 in [a1, a2]:
        for p2 in [b1, b2]:
            if abs(p1[0] - p2[0]) < eps and abs(p1[1] - p2[1]) < eps:
                return False

    return (ccw(a1, b1, b2) != ccw(a2, b1, b2)) and (ccw(a1, a2, b1) != ccw(a1, a2, b2))


def compute_mst_edges(points: List[Tuple[float, float]], use_manhattan: bool = False) -> List[Tuple[int, int, float]]:
    """Compute minimum spanning tree edges between points using Prim's algorithm.

    Args:
        points: List of (x, y) coordinates
        use_manhattan: If True, use Manhattan distance; if False, use Euclidean

    Returns:
        List of (idx_a, idx_b, distance) tuples representing MST edges.
        The edges are in the order they were added to the tree (not sorted by length).

    Prim from point 0 in the router's Rust core (grid_router.mst_prim, Euclidean: each distance
    sqrt(dx*dx + dy*dy); grid_router.mst_l1, Manhattan): the lowest-numbered point among equal keys, a key
    lowered only by a strictly shorter edge, in O(n) memory.
    """
    if len(points) < 2:
        return []
    import os
    import sys
    rd = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router'))
    if rd not in sys.path:
        sys.path.insert(0, rd)
    import rust_alloc  # noqa: F401  # issue #419: before grid_router loads
    import grid_router
    pts = np.asarray(points, dtype=np.float64)
    xs, ys = np.ascontiguousarray(pts[:, 0]), np.ascontiguousarray(pts[:, 1])
    if use_manhattan:
        _total, edges = grid_router.mst_l1(xs, ys)
        return [(int(a), int(b), abs(float(xs[b]) - float(xs[a])) + abs(float(ys[b]) - float(ys[a])))
                for a, b in edges]
    return [(int(a), int(b), float(d)) for a, b, d in grid_router.mst_prim(xs, ys)]


def compute_mst_segments(points: List[Tuple[float, float]]) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Compute minimum spanning tree segments between points using Prim's algorithm.

    Returns list of (point1, point2) tuples representing MST edges.
    Uses Euclidean distance.
    """
    edges = compute_mst_edges(points, use_manhattan=False)
    return [(points[e[0]], points[e[1]]) for e in edges]


def get_net_mst_segments(pcb_data: PCBData, net_id: int) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Get MST segments representing the routing path for a net.

    For 2-pad nets: returns single segment between pads.
    For 3+ pad nets: returns MST segments connecting all pads.

    Uses stub endpoints if available, otherwise pad positions.
    """
    net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
    net_pads = pcb_data.pads_by_net.get(net_id, [])
    net_vias = [v for v in pcb_data.vias if v.net_id == net_id]

    # Case 1: Has stubs - use stub free ends
    if net_segments:
        groups = find_connected_groups(net_segments, vias=net_vias)
        if len(groups) >= 2:
            # Multiple stub groups - get free end of each
            points = []
            for group in groups:
                free_ends = find_stub_free_ends(group, net_pads)
                if free_ends:
                    points.append((free_ends[0][0], free_ends[0][1]))
                else:
                    # Fallback to centroid
                    pts = []
                    for seg in group:
                        pts.append((seg.start_x, seg.start_y))
                        pts.append((seg.end_x, seg.end_y))
                    # math.fsum, not the builtin sum() (#493): Python 3.12 switched sum() to
                    # compensated summation, so a float sum differs by an ULP or two between
                    # KiCad's bundled python and the system one -- enough to flip a decision
                    # made from it and make routing depend on the interpreter.
                    cx = math.fsum(p[0] for p in pts) / len(pts)
                    cy = math.fsum(p[1] for p in pts) / len(pts)
                    points.append((cx, cy))
            return compute_mst_segments(points)

    # Case 2: No stubs, just pads - use pad positions
    if len(net_pads) >= 2:
        points = [(pad.global_x, pad.global_y) for pad in net_pads]
        return compute_mst_segments(points)

    return []


def get_net_routing_endpoints(pcb_data: PCBData, net_id: int) -> List[Tuple[float, float]]:
    """
    Get the two routing endpoints for a net, for MPS conflict detection.

    This handles multiple cases:
    1. Two stub groups -> use stub centroids
    2. One stub group + unconnected pads -> use stub centroid + pad centroid
    3. No stubs, just pads -> use pad positions

    Returns list of (x, y) positions, typically 2 for source and target.
    """
    net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
    net_pads = pcb_data.pads_by_net.get(net_id, [])
    net_vias = [v for v in pcb_data.vias if v.net_id == net_id]

    # Case 1: Multiple stub groups - use their centroids
    if len(net_segments) >= 2:
        groups = find_connected_groups(net_segments, vias=net_vias)
        if len(groups) >= 2:
            # centroids[:2] took the first two groups in BOARD order, so a net
            # with 3+ stub groups handed MPS a different pair of representative
            # points per front. That feeds unit_distances, which orders every
            # round: measured on eth_tap, /Thru Path/ETH0_A3V3 came out
            # dist=6.075 on one front and 6.897 on the other with an IDENTICAL
            # conflict graph. Rank by COPPER (more segments, then more length,
            # geometry last) -- the same rule used for source/target selection
            # -- so "the two main stub groups" is a property of the net.
            def _grp_rank(g):
                total = 0.0
                anchor = None
                for _s in g:
                    total += math.hypot(_s.end_x - _s.start_x,
                                        _s.end_y - _s.start_y)
                    a = (min((_s.start_x, _s.start_y), (_s.end_x, _s.end_y)),
                         max((_s.start_x, _s.start_y), (_s.end_x, _s.end_y)),
                         _s.layer)
                    if anchor is None or a < anchor:
                        anchor = a
                return (-len(g), -total, anchor)

            centroids = []
            for group in sorted(groups, key=_grp_rank):
                points = []
                for seg in group:
                    points.append((seg.start_x, seg.start_y))
                    points.append((seg.end_x, seg.end_y))
                if points:
                    cx = math.fsum(p[0] for p in points) / len(points)
                    cy = math.fsum(p[1] for p in points) / len(points)
                    centroids.append((cx, cy))
            return centroids[:2]

    # Case 2: One stub group + pads - find unconnected pads
    if len(net_segments) >= 1 and len(net_pads) >= 1:
        groups = find_connected_groups(net_segments, vias=net_vias)
        if len(groups) == 1:
            # Get stub centroid
            group = groups[0]
            seg_points = set()
            for seg in group:
                seg_points.add((round(seg.start_x, POSITION_DECIMALS), round(seg.start_y, POSITION_DECIMALS)))
                seg_points.add((round(seg.end_x, POSITION_DECIMALS), round(seg.end_y, POSITION_DECIMALS)))

            stub_pts = []
            for seg in group:
                stub_pts.append((seg.start_x, seg.start_y))
                stub_pts.append((seg.end_x, seg.end_y))
            stub_cx = math.fsum(p[0] for p in stub_pts) / len(stub_pts)
            stub_cy = math.fsum(p[1] for p in stub_pts) / len(stub_pts)

            # Find unconnected pads
            unconnected_pads = []
            for pad in net_pads:
                pad_pos = (round(pad.global_x, POSITION_DECIMALS), round(pad.global_y, POSITION_DECIMALS))
                connected = False
                for sp in seg_points:
                    if abs(pad_pos[0] - sp[0]) < 0.05 and abs(pad_pos[1] - sp[1]) < 0.05:
                        connected = True
                        break
                if not connected:
                    unconnected_pads.append(pad)

            if unconnected_pads:
                # Compute centroid of unconnected pads
                pad_cx = math.fsum(p.global_x for p in unconnected_pads) / len(unconnected_pads)
                pad_cy = math.fsum(p.global_y for p in unconnected_pads) / len(unconnected_pads)
                return [(stub_cx, stub_cy), (pad_cx, pad_cy)]

    # Case 3: No stubs, just pads - use first pad and centroid of rest
    if len(net_segments) == 0 and len(net_pads) >= 2:
        first_pad = net_pads[0]
        other_pads = net_pads[1:]
        other_cx = math.fsum(p.global_x for p in other_pads) / len(other_pads)
        other_cy = math.fsum(p.global_y for p in other_pads) / len(other_pads)
        return [(first_pad.global_x, first_pad.global_y), (other_cx, other_cy)]

    return []


def find_connected_segment_positions(pcb_data: PCBData, start_x: float, start_y: float,
                                      net_id: int, tolerance: float = None,
                                      layer: str = None) -> set:
    """
    Find all segment endpoint positions connected to a starting position for a given net.

    Uses BFS to traverse the segment chain from the starting position.
    Returns a set of (x, y) pos_key tuples for all endpoints in the connected chain.

    #369 A10: `tolerance` is now HONORED -- the old BFS joined endpoints by
    exact pos_key (1um) despite advertising 0.1, so a soft joint (the #320
    2-10um endpoint-gap class) stopped a polarity/target-swap relabel
    mid-trace, leaving one physical trace carrying both nets. Endpoints are
    clustered at `tolerance` (default COINCIDENCE_TOL, the engine's canonical
    coincidence radius). Cross-layer traversal now also requires a same-net
    VIA at the junction: with layer=None the old walk chained different-layer
    copper that merely shared XY, pulling co-located other-layer stubs into
    the relabel.

    Args:
        layer: Optional layer name to filter segments. When specified, only
               segments on this layer are considered.
    """
    if tolerance is None:
        tolerance = COINCIDENCE_TOL
    # Get all segments for this net (optionally filtered by layer)
    if layer:
        net_segments = [s for s in pcb_data.segments if s.net_id == net_id and s.layer == layer]
    else:
        net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
    start_key = pos_key(start_x, start_y)
    if not net_segments:
        return {start_key}

    # Cluster endpoint positions within tolerance (spatial hash, per-axis gate)
    cell = max(tolerance, 1e-6)
    _buckets: dict = {}
    _reps: list = []

    def _cluster_of(x, y):
        cx, cy = int(math.floor(x / cell)), int(math.floor(y / cell))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for ci in _buckets.get((cx + dx, cy + dy), ()):
                    rx, ry = _reps[ci]
                    if abs(rx - x) <= tolerance and abs(ry - y) <= tolerance:
                        return ci
        _reps.append((x, y))
        _buckets.setdefault((cx, cy), []).append(len(_reps) - 1)
        return len(_reps) - 1

    # Nodes are (cluster, layer); segments connect their endpoint nodes.
    adjacency: dict = {}
    keys_at: dict = {}
    for seg in net_segments:
        a = (_cluster_of(seg.start_x, seg.start_y), seg.layer)
        b = (_cluster_of(seg.end_x, seg.end_y), seg.layer)
        adjacency.setdefault(a, []).append(b)
        adjacency.setdefault(b, []).append(a)
        keys_at.setdefault(a, set()).add(pos_key(seg.start_x, seg.start_y))
        keys_at.setdefault(b, set()).add(pos_key(seg.end_x, seg.end_y))

    # Cross-layer bridges only where a same-net via sits at the cluster
    if layer is None:
        via_clusters = {_cluster_of(v.x, v.y) for v in pcb_data.vias
                        if v.net_id == net_id}
        by_cluster: dict = {}
        for node in adjacency:
            by_cluster.setdefault(node[0], []).append(node)
        for ci, nodes in by_cluster.items():
            if ci in via_clusters and len(nodes) > 1:
                for i, na in enumerate(nodes):
                    for nb in nodes[i + 1:]:
                        adjacency[na].append(nb)
                        adjacency[nb].append(na)

    # BFS: seed every layer's node at the start cluster (the start is a pad
    # position; its own copper joins the stack there)
    start_ci = _cluster_of(start_x, start_y)
    queue = [n for n in adjacency if n[0] == start_ci]
    visited = set(queue)
    out = {start_key}
    while queue:
        node = queue.pop()
        out |= keys_at.get(node, set())
        for nb in adjacency.get(node, []):
            if nb not in visited:
                visited.add(nb)
                queue.append(nb)
    return out


def find_connected_segments(pcb_data: PCBData, start_x: float, start_y: float,
                            net_id: int) -> List:
    """
    Find all segments connected to a starting position for a given net.

    Uses BFS to traverse the segment chain from the starting position.
    Returns a list of Segment objects in the connected stub chain.

    This differs from find_connected_segment_positions in that it returns
    the actual segment objects, not just their positions. This allows
    unambiguous identification of which segments belong to which stub chain,
    even when two chains share a common endpoint position.
    """
    # Get all segments for this net
    net_segments = [s for s in pcb_data.segments if s.net_id == net_id]

    # Build adjacency: position -> list of segments touching that position
    pos_to_segments = {}
    for seg in net_segments:
        start = pos_key(seg.start_x, seg.start_y)
        end = pos_key(seg.end_x, seg.end_y)
        if start not in pos_to_segments:
            pos_to_segments[start] = []
        if end not in pos_to_segments:
            pos_to_segments[end] = []
        pos_to_segments[start].append(seg)
        pos_to_segments[end].append(seg)

    # BFS from start position, collecting segments
    start_key = pos_key(start_x, start_y)
    visited_positions = set()
    visited_segments = set()
    queue = [start_key]

    while queue:
        pos = queue.pop(0)
        if pos in visited_positions:
            continue
        visited_positions.add(pos)

        for seg in pos_to_segments.get(pos, []):
            if id(seg) in visited_segments:
                continue
            visited_segments.add(id(seg))

            # Add the other endpoint of this segment to the queue
            other_end = pos_key(seg.end_x, seg.end_y) if pos_key(seg.start_x, seg.start_y) == pos else pos_key(seg.start_x, seg.start_y)
            if other_end not in visited_positions:
                queue.append(other_end)

    # Return the actual segment objects
    return [s for s in net_segments if id(s) in visited_segments]
