"""
Route modification utilities for PCB routing.

Functions for adding/removing routes from PCB data and cleaning up
self-intersecting or redundant segments.
"""
from __future__ import annotations

import itertools
import math
import os
from typing import Dict, List, NamedTuple, Optional, Tuple

from kicad_parser import PCBData, Segment, Via, is_immutable_copper, pad_surface_layer, stands_as_drawn
from routing_utils import pos_key, POSITION_DECIMALS
import eight_ways
from geometry_utils import BoxIndex, ByPlace, by_place, copper_box, off_eight_directions, point_to_segment_distance, segments_intersect, via_on_layer
from mask_openings import pad_asks, pad_rows
from progress_stages import ticking
from via_span import HELD_OUTSIDE_SPAN

# Read once at import: both are checked inside per-segment cleanup loops (hot).
_COLLAPSE_DEBUG = os.environ.get('KICAD_COLLAPSE_DEBUG')
_PRUNE_CONN_VERIFY = os.environ.get('PRUNE_CONN_VERIFY')


def _locked(item) -> bool:
    """KiCad `(locked yes)` copper (#521), copper a `sense:` group holds
    (#1279, kicad_parser.is_immutable_copper), or a chord of an arc track
    (kicad_parser.stands_as_drawn: one item of the board, whatever its lock).
    Every subtractive or rewriting cleanup pass treats it exactly as it
    treats input copper under keep_input_copper -- it anchors the models but
    is never removed, split, moved or re-bent -- whether or not
    keep_input_copper is set (#1261).
    This run never creates such copper, so a locked item is input copper."""
    return stands_as_drawn(item)


def own_fill_shapes(net_segs) -> list:
    """The FILLED copper art among one net's segments that conducts: each a
    `check_drc.FilledGraphic` (`contains(x, y)`, a circle on its true radius).

    A board-level net-tagged filled shape joins everything of its net across
    its whole interior, in KiCad and in `check_net_connectivity`; a
    footprint's own copper is no connectivity item at all
    (`check_connected.conducting_stroke`), so it is left out. Empty when the
    net has none, which is nearly every net. One record per shape, keyed by
    its ring OBJECT and layer as `check_net_connectivity` keys it (every
    stroke of a shape shares the ring), and a circle on its true radius
    (`graphic_circle`) as that grade reads it."""
    if not any(getattr(s, 'graphic_ring', None) for s in net_segs):
        return []
    from check_drc import FilledGraphic
    out = {}
    for s in net_segs:
        ring = getattr(s, 'graphic_ring', None)
        if (not ring or len(ring) < 3 or not getattr(s, 'graphic', False)
                or getattr(s, 'owner_ref', '')):
            continue
        key = (id(ring), s.layer)
        if key not in out:
            out[key] = FilledGraphic(ring, s.layer, s.net_id, '',
                                     getattr(s, 'graphic_circle', None))
    return list(out.values())


def _fill_anchors_end(x: float, y: float, layer: str, seg, fills) -> bool:
    """Does one of the net's filled shapes (`own_fill_shapes`) anchor the end
    (x, y) of `seg`? It does when the end lies inside the shape and `seg`'s
    OTHER end does not: the track enters the shape there, and its end is
    joined to copper.

    KiCad's own rule (`TestTrackEndpointDangling`, measured on kicad-cli
    10.0.6): one connected item credits at most one end of a track. A track
    crossing into a filled shape and stopping inside is not dangling; a track
    lying wholly inside one is `track_dangling` unless something else anchors
    its other end. Without `seg` (no other end known) an end inside counts."""
    other = None
    if seg is not None:
        da = math.hypot(seg.start_x - x, seg.start_y - y)
        db = math.hypot(seg.end_x - x, seg.end_y - y)
        other = (seg.end_x, seg.end_y) if da <= db else (seg.start_x, seg.start_y)
    for sh in fills:
        if sh.layer != layer or not sh.contains(x, y):
            continue
        if other is not None and sh.contains(other[0], other[1]):
            continue
        return True
    return False


def _point_anchored(x: float, y: float, layer: str, via_pts, pad_pts,
                    seg_index, cell: float, ignore_seg, tol: float,
                    fills=()) -> bool:
    """A segment endpoint is anchored if it lands on a same-net via (vias span
    layers), on a same-net pad (on a shared layer), in the middle of another
    same-net segment on the same layer (a T-junction), or inside one of the
    net's filled copper shapes that the segment enters (``fills``,
    `own_fill_shapes`; see `_fill_anchors_end`). Anchored endpoints are real
    connections, never dead ends.

    ``seg_index`` is a grid {(layer, cell_x, cell_y): [segments]} (each segment
    bucketed into the cells its bbox covers); the T-junction test scans only the
    3x3 cells around (x, y) instead of every same-net segment -- the interaction
    radius (a trace half-width + tol) is well under one cell, so no landing is
    missed. Without it this was O(endpoints x segments), the plane sweep's cost.
    A filled shape's interior is not in that grid (only its strokes are), so it
    is asked of ``fills``, which the caller builds once per net."""
    # A pad/via anchors a segment endpoint only when the segment's copper actually
    # reaches the pad/via copper: dist < (pad|via)_half + seg_half. The old fixed
    # +0.05 slop anchored a near-miss -- a fine-track (0.0889mm) plane-repair stub
    # that stopped 0.049mm OUTSIDE a 0.27mm BGA ball, its copper 0.0045mm short of
    # touching -- so a useless, GND-grazing dead-end stub was never swept (#209/#216).
    # Tying the slop to the segment's own half-width keeps wide power traces lenient
    # while a fine stub must genuinely reach the copper; the _safe_prune_net
    # connectivity gate still backstops any real connection this would flag.
    seg_half = (getattr(ignore_seg, 'width', 0.0) or 0.0) / 2.0
    for vx, vy, vsize in via_pts:
        if math.hypot(x - vx, y - vy) < vsize / 2 + seg_half:
            return True
    for px, py, psize, players in pad_pts:
        on_layer = (not players) or layer in players or any('*' in L for L in players)
        if on_layer and math.hypot(x - px, y - py) < psize / 2 + seg_half:
            return True
    ig_ends = (((ignore_seg.start_x, ignore_seg.start_y),
                (ignore_seg.end_x, ignore_seg.end_y)) if ignore_seg is not None else ())
    bx, by = int(x // cell), int(y // cell)
    seen = set()
    for gx in (bx - 1, bx, bx + 1):
        for gy in (by - 1, by, by + 1):
            for s in seg_index.get((layer, gx, gy), ()):
                if s is ignore_seg or id(s) in seen:
                    continue
                seen.add(id(s))
                # Skip a segment that shares a vertex with ignore_seg: a dead-end stub
                # that bends sharply lands its loose end near its OWN chain-neighbour,
                # and that fold is not a real T-junction onto independent copper --
                # counting it kept a useless GND-grazing plane-repair stub un-swept
                # (#209/#216 lpddr4 C30.2).
                if any((abs(s.start_x - ax) < tol and abs(s.start_y - ay) < tol) or
                       (abs(s.end_x - ax) < tol and abs(s.end_y - ay) < tol)
                       for ax, ay in ig_ends):
                    continue
                dx = s.end_x - s.start_x
                dy = s.end_y - s.start_y
                seg_len_sq = dx * dx + dy * dy
                if seg_len_sq < 1e-9:
                    continue
                t = ((x - s.start_x) * dx + (y - s.start_y) * dy) / seg_len_sq
                # Strictly interior (endpoints are handled by the degree count) so a
                # shared endpoint isn't double-counted as a T-junction. Interior is
                # a distance from both ends, not a fraction of the length (#1186).
                if not lands_on_interior(t, seg_len_sq, tol):
                    continue
                cx = s.start_x + t * dx
                cy = s.start_y + t * dy
                # A landing anywhere within the trace's copper (half-width) is a real
                # connection; use the wider of tol and the trace half-width so a stub
                # landing inside a wide power trace is not mistaken for a dead end.
                if math.hypot(x - cx, y - cy) < max(tol, getattr(s, 'width', 0.0) / 2 + 0.025):
                    return True
    return bool(fills) and _fill_anchors_end(x, y, layer, ignore_seg, fills)


def prune_dead_end_segments(prunable: List[Segment], anchor_segments: List[Segment] = None,
                            vias: List = None, pads: List = None,
                            tol: float = 0.05,
                            keep_terminal_escapes: bool = True,
                            fill_anchor=None) -> Tuple[List[Segment], List[Segment]]:
    """Iteratively drop a net's dead-end segments (issue #84).

    A dead end is a segment endpoint of degree 1 -- no other same-net segment
    endpoint coincides with it on its layer -- that also does not land on a pad,
    a via, or the interior of another same-net segment (a T-junction). Such an
    endpoint connects nothing, so the segment is dead copper: a tap tail left
    when the branch it fed was superseded, a stub a net routed away from, a
    fragment orphaned by rip-and-reroute. Removing it can never disconnect the
    net (the other end stays joined to the rest), and it exposes the next
    segment of a spur chain, so this iterates to a fixpoint.

    A PIECE WHOSE TWO ENDS LIE IN THE RING OF ONE AND THE SAME VIA joins
    nothing either, though each of its ends lands on a via: the tip of an
    escape whose lane went another way, from the via's middle to its rim on
    the layer the lane would have taken. Read as anchored it kept the via, and
    the via the whole line from the pad.

    This is the whole-net post-route dead-end trim (#84): it removes dead ends of
    any length and unwinds whole spurs (the per-commit ``collapse_appendices``
    short-spur pass it superseded was removed as redundant in #148).

    Args:
        prunable: segments eligible for removal (one net).
        anchor_segments: extra same-net segments that count toward junctions /
            T-anchoring but are never removed (e.g. original file copper that the
            output writer cannot delete). Endpoints shared with these are kept.
        vias, pads: same-net vias / pads that anchor an endpoint.
        tol: proximity tolerance (mm) for the on-segment / coincidence tests.
        fill_anchor: ``(x, y, layer) -> bool``, an extra anchor (a same-net
            zone fill). The net's own filled copper art among the segments
            anchors without it (`own_fill_shapes`).

    Returns ``(kept, removed)`` from ``prunable``; ``anchor_segments`` are never
    returned (they were never candidates).
    """
    anchor_segments = anchor_segments or []
    # The art is immutable, so the shapes the segments give stand however the
    # loop below unwinds the tracks.
    fills = own_fill_shapes(list(prunable) + list(anchor_segments))
    via_pts = [(v.x, v.y, getattr(v, 'size', 0.6)) for v in (vias or [])]
    pad_pts = []
    for p in (pads or []):
        px = getattr(p, 'global_x', getattr(p, 'x', 0.0))
        py = getattr(p, 'global_y', getattr(p, 'y', 0.0))
        psize = max(getattr(p, 'size_x', 0.5), getattr(p, 'size_y', 0.5))
        pad_pts.append((px, py, psize, getattr(p, 'layers', [])))

    def key(x, y, layer):
        return (round(x, 3), round(y, 3), layer)

    from collections import defaultdict
    _CELL = 1.0
    ring_most = max((v[2] for v in via_pts), default=0.0)
    vias_at = defaultdict(list)                     # (the vias whose ring may reach into a cell)
    for v in via_pts:
        for cx in range(int((v[0] - v[2]) // _CELL), int((v[0] + v[2]) // _CELL) + 1):
            for cy in range(int((v[1] - v[2]) // _CELL), int((v[1] + v[2]) // _CELL) + 1):
                vias_at[cx, cy].append(v)
    kept = list(prunable)
    removed = []
    changed = True
    while changed:
        changed = False
        all_segs = kept + anchor_segments
        degree = {}
        seg_index = defaultdict(list)
        for s in all_segs:
            degree[key(s.start_x, s.start_y, s.layer)] = \
                degree.get(key(s.start_x, s.start_y, s.layer), 0) + 1
            degree[key(s.end_x, s.end_y, s.layer)] = \
                degree.get(key(s.end_x, s.end_y, s.layer), 0) + 1
            lo_x = int(min(s.start_x, s.end_x) // _CELL); hi_x = int(max(s.start_x, s.end_x) // _CELL)
            lo_y = int(min(s.start_y, s.end_y) // _CELL); hi_y = int(max(s.start_y, s.end_y) // _CELL)
            for cx in range(lo_x, hi_x + 1):
                for cy in range(lo_y, hi_y + 1):
                    seg_index[(s.layer, cx, cy)].append(s)

        def in_its_own_via(s):
            """whether both ends of S lie on one via of the net, and neither leads anywhere else. A track that ends in the copper at
            one of them lies on that via itself, where its end is a quarter of the width inside the via's. What leads another
            track on to the via's very middle is none: the last look draws it, and KiCad measures a length by it"""
            half = (s.width or 0.0) / 2.0
            if math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > ring_most + 2 * half:
                return False
            ends = [(x, y, key(x, y, s.layer)) for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
            for v in vias_at.get((int(s.start_x // _CELL), int(s.start_y // _CELL)), ()):
                if any(math.hypot(x - v[0], y - v[1]) >= v[2] / 2.0 + half for x, y, _k in ends):
                    continue
                if any(math.hypot(a[0] - v[0], a[1] - v[1]) <= VIA_CENTRE_TOL and degree[b[2]] > 1 for a, b in (ends, ends[::-1])):
                    continue
                others = [w for w in via_pts if w is not v]

                def leads_on(x, y):
                    return any(math.hypot(a - x, b - y) <= half + (o.width or 0.0) / 2.0 and math.hypot(a - v[0], b - v[1]) > v[2] / 2.0 - half / 2.0
                               for cx in (-1, 0, 1) for cy in (-1, 0, 1) for o in seg_index.get((s.layer, int(x // _CELL) + cx, int(y // _CELL) + cy), ())
                               if o is not s for a, b in ((o.start_x, o.start_y), (o.end_x, o.end_y)))
                if not any(leads_on(x, y)
                           or _point_anchored(x, y, s.layer, others, pad_pts, seg_index, _CELL, s, tol, fills=fills)
                           or fill_anchor is not None and fill_anchor(x, y, s.layer) for x, y, k in ends):
                    return True
            return False

        survivors = []
        for s in kept:
            if in_its_own_via(s):
                removed.append(s)
                changed = True
                continue
            sk = key(s.start_x, s.start_y, s.layer)
            ek = key(s.end_x, s.end_y, s.layer)
            start_free = (degree[sk] == 1 and
                          not _point_anchored(s.start_x, s.start_y, s.layer,
                                              via_pts, pad_pts, seg_index, _CELL, s, tol,
                                              fills=fills)
                          and not (fill_anchor is not None
                                   and fill_anchor(s.start_x, s.start_y, s.layer)))
            end_free = (degree[ek] == 1 and
                        not _point_anchored(s.end_x, s.end_y, s.layer,
                                            via_pts, pad_pts, seg_index, _CELL, s, tol,
                                            fills=fills)
                        and not (fill_anchor is not None
                                 and fill_anchor(s.end_x, s.end_y, s.layer)))
            remove = False
            if start_free and end_free:
                remove = True                      # isolated fragment
            elif start_free or end_free:
                # Exactly one free end. The rooted end is either a junction
                # (degree >= 2 -- a spur hanging off the through-path) or a
                # degree-1 pad/via anchor (the net's escape stub).
                root = ek if start_free else sk
                if degree[root] >= 2:
                    remove = True                  # spur off the through-path
                elif not keep_terminal_escapes:
                    # Whole branch back to a pad/via is dead (the chain unwound to
                    # here). It is a dead antenna -- the pad/via connects nothing
                    # through it -- so removing it cannot change connectivity. The
                    # per-commit pass keeps these (the net may still be routing);
                    # the final sweep removes them.
                    remove = True
            if remove:
                removed.append(s)
                changed = True
            else:
                survivors.append(s)
        kept = survivors
    return kept, removed


# Width clamp for the STRICT connectivity gate (#322): overlap connectivity
# is width-dependent (endpoint caps touch when gap < (w1+w2)/2), so a fat
# power track grades "connected" across a 0.28mm hole in its own chain. For
# REMOVAL decisions the cleanup passes also grade a width-clamped twin of the
# net -- 0.02mm keeps quantization-level coincidence (<=10um slack per end,
# matching the cycle prune's tol and SOFT_JOINT_MIN_GAP) while cap lenses and
# wide T-slop no longer count. Grading/checker semantics are untouched: this
# is deliberately asymmetric (measure reality physically; refuse to ship
# fragility). See issue #322 (smartknob +5V: mid-chain removals each passed
# the overlap gate until 5 pads were genuinely disconnected).
from connectivity import (COINCIDENCE_TOL, VIA_CENTRE_TOL, endpoint_reaches_pad,
                          endpoint_reaches_via, lands_on_interior,
                          off_centre_via_ends, span_endpoint_degree)
_STRICT_GATE_WIDTH = COINCIDENCE_TOL  # one constant (#320): strict twin gate width


def _strict_conn_graph(net_id, universe, vias, pads, zones,
                       zone_credit_validator=None, pcb_data=None):
    """check_net_connectivity graph over width-clamped copies of ``universe``
    (same order, so analyze_conn_excluding indices are interchangeable with
    the physical graph's). Returns (result_dict, graph_or_None)."""
    import copy as _copy
    from check_connected import check_net_connectivity
    clamped = []
    for s in universe:
        c = _copy.copy(s)
        c.width = min(c.width, _STRICT_GATE_WIDTH)
        clamped.append(c)
    r = check_net_connectivity(net_id, clamped, vias, pads, zones,
                               return_graph=True,
                               zone_credit_validator=zone_credit_validator,
                               pcb_data=pcb_data)
    return r, r.get('graph')


def _base_disconnected_component_ids(graph, base_result_pads=None):
    """Segment ids protected because their component holds a pad the model
    could NOT prove connected even with all copper present.

    The subtractive gates compare disconnected-pad COUNTS before/after a
    removal; when a pad is already counted disconnected in BASE (e.g. the
    fill validator denies zone credit in a dense pocket where fill in fact
    reaches), removing its tap keeps the count unchanged and the gate waves
    it through -- Andy's Q2 GND stubs, round two. Such pads' entire copper
    components are off-limits instead: that copper is their only hope.

    Returns a set of ROOTS in the graph's union-find id space; callers test
    segment i via uf.find(2*i)."""
    from check_connected import analyze_conn_excluding
    from geometry_utils import UnionFind
    if not graph:
        return set(), None
    uf = UnionFind()
    for a, b in graph.get('edges', []):
        uf.union(a, b)
    base = analyze_conn_excluding(graph, ())
    disc = base.get('disconnected_pads') or []
    if not disc:
        return set(), uf
    disc_keys = {(round(x, 3), round(y, 3)) for (x, y, _l, _r) in disc}
    roots = set()
    reprs = graph.get('pad_index_repr', {})
    locs = graph.get('pad_locations', [])
    pad_ids = graph.get('pad_ids', [])
    # pad_locations parallels pad_ids (per-layer points); map back to roots
    for pid, (x, y, _layer, _ref) in zip(pad_ids, locs):
        if (round(x, 3), round(y, 3)) in disc_keys:
            roots.add(uf.find(pid))
    return roots, uf


def _safe_prune_net(net_id, prunable, vias, pads, zones,
                    anchor_segments=None, aggressive=False, tol=None,
                    zone_credit_validator=None, fill_anchor_validator=None,
                    pcb_data=None):
    """Prune a net's dead ends, but never at the cost of pad connectivity.

    prune_dead_end_segments works on an endpoint-coincidence model that does not
    know about zones (a segment ending on a plane is connected) or segment
    overlap, so on its own it can remove copper that actually carries a pad to a
    plane. This gates it against check_net_connectivity (the authoritative
    union-find the connectivity checker uses).

    Removing any subset of genuinely-dead copper is independently connectivity-
    safe, so rather than accept-or-revert the whole net, each flagged segment is
    validated on its own: drop it only if doing so does not raise the net's
    disconnected-pad count. A dead-end that actually lands on a plane (the
    geometric model's blind spot) fails that check and is kept, while the net's
    true dead ends are still removed. Returns ``(kept_prunable, removed)``.
    """
    if tol is None:
        from connectivity import COINCIDENCE_TOL
        tol = COINCIDENCE_TOL  # #320: the one strict coincidence tolerance
    # #479 duodyne C12: an endpoint landing on ANY same-net fill (whatever
    # fill COMPONENT the model assigns it) is an anchor, never a dead end.
    # Without this, a model fill-split (our pour model diverging from
    # KiCad's) marks a strap-served pad disconnected in the BASE count, and
    # the per-candidate gate below then happily unwinds the strap "without
    # raising the count" -- converting a grading false-negative into real
    # board damage (the cleanup trimmed 144 live gate-repair segments).
    # Over-keeping a genuinely dead fill-touching stub is harmless copper.
    # Anchoring wants the OPPOSITE conservatism from crediting: the credit
    # validator's 0.25mm interior margin (bitaxe Q2 over-credit guard) makes
    # a strap landed on a narrow fill neck read as UN-anchored and the whole
    # join chain unwinds (duodyne fill-path joins: 64 -> 8 emitted segs).
    # Callers pass a near-zero-margin validator for anchoring; the credit
    # validator stays the fallback.
    _fa = fill_anchor_validator or zone_credit_validator
    _, candidates = prune_dead_end_segments(prunable, anchor_segments=anchor_segments,
                                            vias=vias, pads=pads, tol=tol,
                                            keep_terminal_escapes=not aggressive,
                                            fill_anchor=_fa)
    if not candidates:
        return prunable, []

    from collections import defaultdict
    from check_connected import check_net_connectivity, analyze_conn_excluding
    anchor = anchor_segments or []

    # Every trial below is (anchor + prunable) minus some prunable segments, so
    # build the expensive spatial union graph ONCE and re-evaluate each trial by
    # dropping the excluded segments' edges instead of a full-net rebuild --
    # O(net + trials) instead of O(net x trials), the same cached-graph fast
    # path as prune_grazing_segments (#263; this dead-end sweep was ~60% of a
    # daisho plane-repair run on its 18k-segment GND net). PRUNE_CONN_VERIFY=1
    # checks every fast-path count against a real recompute.
    universe = anchor + list(prunable)
    graph = check_net_connectivity(
        net_id, universe, vias, pads, zones, return_graph=True,
        zone_credit_validator=zone_credit_validator,
        pcb_data=pcb_data).get('graph')
    # Strict twin (#322): removals must ALSO not worsen coincidence-level
    # connectivity, or fat-cap lenses let a chain be chipped hole by hole.
    _, graph_strict = _strict_conn_graph(
        net_id, universe, vias, pads, zones,
        zone_credit_validator=zone_credit_validator, pcb_data=pcb_data)
    seg_pos = {id(s): i for i, s in enumerate(universe)}
    prunable_ids = [id(s) for s in prunable]
    _verify = _PRUNE_CONN_VERIFY

    def disconnected(segs):
        """(physical, strict) disconnected-pad counts with only ``segs`` of the
        prunable kept, and that state's strict (union-find, excluded universe
        indices) for ``splits`` -- None without a strict graph."""
        if graph is not None:
            keep = {id(s) for s in segs}
            excl = {seg_pos[pid] for pid in prunable_ids if pid not in keep}
            n = len(analyze_conn_excluding(graph, excl)['disconnected_pads'])
            if _verify:
                ref = len(check_net_connectivity(
                    net_id, anchor + segs, vias, pads, zones,
                    zone_credit_validator=zone_credit_validator,
                    pcb_data=pcb_data)['disconnected_pads'])
                assert n == ref, \
                    f"safe-prune fast-path mismatch: net {net_id} ({n} vs {ref})"
            if graph_strict is None:
                return (n, 0), None
            ts = analyze_conn_excluding(graph_strict, excl, return_uf=True)
            return (n, len(ts['disconnected_pads'])), (ts['uf'], excl)
        return (len(check_net_connectivity(
            net_id, anchor + segs, vias, pads, zones,
            zone_credit_validator=zone_credit_validator,
            pcb_data=pcb_data)['disconnected_pads']), 0), None

    def splits(state, trial):
        """True when a removal breaks one of the accepted ``state``'s strict
        copper components into pieces (#1227). A dead end hangs off the copper
        at ONE end, so removing it never splits anything; a segment that does
        split is carrying copper on both sides. The pad counts cannot see this
        once the strict base is already split: a route committed with a
        0.022mm hole of its own (strictly open) unwinds from the hole back to
        its pad, the hole's bridge is rejected, and the fine-track steps behind
        it each passed the physical gate on their neighbours' cap overlap --
        11 of 18 segments chipped out, segment-endpoint-gap on every stump.
        Compared against the CURRENT state, not the base: removing an island
        lowers the component count, which must not pay for a split.

        Only the removal's boundary is read: every surviving point of a
        component the removal touches still reaches a surviving NEIGHBOUR of a
        removed point (the step before its path first meets one), so the
        component split iff those neighbours land in different pieces -- exact,
        and O(removed) rather than O(net) per trial."""
        if state is None or trial is None:
            return False
        uf_s, excl_s = state
        uf_t, excl_t = trial
        gone = set()
        for i in excl_t - excl_s:
            gone.add(2 * i)
            gone.add(2 * i + 1)
        piece = {}
        for p in gone:
            for u in strict_adj.get(p, ()):
                if u in gone or (u < n_seg_points and (u >> 1) in excl_t):
                    continue
                t = uf_t.find(u)
                if piece.setdefault(uf_s.find(u), t) != t:
                    return True
        return False

    strict_adj = defaultdict(list)
    n_seg_points = 2 * len(universe)
    for _a, _b in (graph_strict or {}).get('edges', ()):
        strict_adj[_a].append(_b)
        strict_adj[_b].append(_a)

    base, strict_state = disconnected(list(prunable))
    # Protect components of base-disconnected pads (see helper docstring):
    # index space here is the UNIVERSE list (anchor + prunable).
    _prot_roots, _prot_uf = _base_disconnected_component_ids(graph)
    if _prot_roots and _prot_uf is not None:
        _keep_ids = set()
        for _i, _s in enumerate(universe):
            if _prot_uf.find(2 * _i) in _prot_roots:
                _keep_ids.add(id(_s))
        if _keep_ids:
            candidates = [c for c in candidates if id(c) not in _keep_ids]
    kept = list(prunable)
    kept_ids = {id(s) for s in kept}
    removed = []
    # Removing a dead end can expose its neighbour as a new dead end (a chain
    # unwinds one segment at a time), so iterate: re-derive candidates from what
    # is left until a full pass removes nothing. A candidate whose removal would
    # strand a pad stays load-bearing no matter what other dead copper goes, so
    # cache those rejections and never re-test them (keeps it O(dead ends) and
    # guarantees termination). A split rejection is just as permanent:
    # candidates come leaf-first, so whatever the candidate still carries was
    # tried before it and kept.
    #
    # Fast path: try dropping the WHOLE round's candidate batch with one
    # connectivity check. Dead-end removal is monotonic -- removing copper never
    # reconnects a pad -- so if dropping every candidate strands no pad, then so
    # does every subset, and the batch result is identical to validating one at a
    # time (leaf-first, each removal a leaf, so none splits either). This turns
    # the plane sweep on a big pour net (hundreds of tap dead ends x a full-net
    # union-find each) from O(dead ends) checks into ~O(rounds). Only when the
    # batch DOES strand a pad or split copper do we fall back to per-candidate to
    # find the load-bearing one(s).
    def accept(d, st):
        return d[0] <= base[0] and d[1] <= base[1] and not splits(strict_state, st)

    rejected = set()
    while True:
        active = [c for c in candidates
                  if id(c) not in rejected and id(c) in kept_ids]
        if not active:
            break
        aids = {id(c) for c in active}
        trial_all = [s for s in kept if id(s) not in aids]
        _d, _st = disconnected(trial_all)
        if accept(_d, _st):
            kept = trial_all
            strict_state = _st
            kept_ids = {id(s) for s in kept}
            removed.extend(active)
        else:
            progress = False
            for c in active:
                trial = [s for s in kept if s is not c]
                _d, _st = disconnected(trial)
                if accept(_d, _st):
                    kept = trial
                    strict_state = _st
                    kept_ids.discard(id(c))
                    removed.append(c)
                    progress = True
                else:
                    rejected.add(id(c))
            if not progress:
                break
        _, candidates = prune_dead_end_segments(kept, anchor_segments=anchor_segments,
                                                vias=vias, pads=pads, tol=tol,
                                                keep_terminal_escapes=not aggressive,
                                                fill_anchor=_fa)
    if removed:
        _, removed = _put_back_joints(anchor + kept, removed, vias, pads)
        gone = {id(s) for s in removed}
        kept = [s for s in prunable if id(s) not in gone]
    return kept, removed


def _nearest_pad_point(px, py, pad):
    """Nearest point on a pad's (rotated) bounding box to (px, py), and the gap."""
    cx, cy = pad.global_x, pad.global_y
    # size_x/size_y are board-resolved (axis-aligned for orthogonal pads); only
    # the residual rect_rotation tilts the rectangle - NOT the total pad rotation.
    rot = math.radians(getattr(pad, 'rect_rotation', 0.0) or 0.0)
    ca, sa = math.cos(-rot), math.sin(-rot)
    # into pad-local frame
    lx = (px - cx) * ca - (py - cy) * sa
    ly = (px - cx) * sa + (py - cy) * ca
    hx, hy = pad.size_x / 2, pad.size_y / 2
    clx = max(-hx, min(hx, lx))
    cly = max(-hy, min(hy, ly))
    # back to board frame
    ca2, sa2 = math.cos(rot), math.sin(rot)
    tx = cx + clx * ca2 - cly * sa2
    ty = cy + clx * sa2 + cly * ca2
    return (tx, ty), math.hypot(px - tx, py - ty)


def _duplicate_connector(px: float, py: float, tx: float, ty: float,
                         segs, tol: float = COINCIDENCE_TOL) -> bool:
    """True if a same-net segment in ``segs`` already directly joins (px,py) and
    (tx,ty) on this layer.

    snap_stub_gaps treats a degree-1 endpoint as a loose stub even when a via /
    TH pad anchors it to another layer, so it can try to bridge that endpoint to
    copper it is ALREADY joined to -- adding a segment coincident with an existing
    one. That duplicate is a degenerate 2-edge cycle, which prune_redundant_cycles
    then "breaks" by deleting load-bearing copper, silently disconnecting the pad
    (issue #209, free_dap +3V3 IC2.13). Such a connector is always redundant (the
    join already exists), so suppressing it can never disconnect anything -- unlike
    skipping the endpoint outright, which can drop a genuinely load-bearing snap."""
    for s in segs:
        a = (abs(s.start_x - px) < tol and abs(s.start_y - py) < tol and
             abs(s.end_x - tx) < tol and abs(s.end_y - ty) < tol)
        b = (abs(s.start_x - tx) < tol and abs(s.start_y - ty) < tol and
             abs(s.end_x - px) < tol and abs(s.end_y - py) < tol)
        if a or b:
            return True
    return False


def _own_net_npth_hole_dist(pcb_data, net_id, x1, y1, x2, y2) -> float:
    """Distance from segment (x1,y1)-(x2,y2) to the drill of any SAME-net
    UNPLATED pad. inf when there is none.

    The foreign-hole scan deliberately skips own-net holes, because a plated
    own-net barrel IS this net's copper. An unplated one is not copper at all
    (#328) -- it is a hole, and a track crossing it is a fab defect no
    clearance check was looking at."""
    from kicad_parser import pad_drill_circles
    best = float('inf')
    for pads in pcb_data.pads_by_net.values():
        for pad in pads:
            if getattr(pad, 'pad_type', '') != 'np_thru_hole':
                continue
            if getattr(pad, 'net_id', 0) != net_id:
                continue          # foreign NPTH holes: the foreign scan has them
            # pad_drill_circles yields (x, y, DIAMETER), and a slot yields
            # several circles along its axis -- so this follows a slotted
            # mounting hole rather than treating it as one disc.
            for (hx, hy, hdia) in pad_drill_circles(pad):
                best = min(best,
                           _pt_seg_dist(hx, hy, x1, y1, x2, y2) - hdia / 2.0)
    return best


def _sense_copper(item) -> bool:
    """#1279: copper the bridging passes (close_soft_joints, snap_stub_gaps)
    never join by geometry -- a protected Kelvin sense branch's member copper
    and sense pads (`sense`), and the member copper of any `sense:` group the
    board holds (`held_by`). Same-net copper is invisible to their clearance
    gates, so a via parked legally at clearance beside a sense pad, or a
    dead end at clearance from the sense trace, read as a soft joint and was
    bridged onto it: load current on the sense copper, off the join pad.

    #1842: a via-span step's hold on the copper outside its span
    (`via_span.HELD_OUTSIDE_SPAN`) keeps that copper from being ripped; it
    carries no sense current, so a route ending at an earlier step's escape
    via or stub is bridged onto it like onto any other copper of its net."""
    held = getattr(item, 'held_by', '')
    return bool(getattr(item, 'sense', '') or (held and held != HELD_OUTSIDE_SPAN))


def length_graded_net_ids(pcb_data: PCBData, config) -> set:
    """The nets whose LENGTH a grade reads (#1583): both members of every pair
    matched P to N this run (`config.skew_graded_net_ids`) and the members of
    every length-match group it formed (`config._length_matched_names`, which
    `run_length_matching` records). Empty for a config neither engine set,
    such as a pour step's."""
    ids = set(getattr(config, 'skew_graded_net_ids', None) or ())
    names = getattr(config, '_length_matched_names', None)
    if names:
        ids |= {nid for nid, n in pcb_data.nets.items() if n.name in names}
    return ids


def _via_pad_track_served(segs, layer, vx, vy, vr, pad, pad_dist, rk,
                          max_steps: int = 2000) -> bool:
    """Is the via at (vx, vy) already joined to `pad` by a track on `layer`?

    A track from the via to the pad counts whether the router wrote it as one
    segment or as a run of pieces: from each segment end inside the via's
    barrel, the run is followed through plain joints (exactly two of the
    net's segments meeting on this layer) until an end lands on the pad. A
    branch or a free end stops the walk. Laid over such a run, the via->pad
    bridge is a second copy of the track; and the collinear merge, which
    runs after it, then leaves the run in its grid-step pieces under the
    bridge (one 4-layer board: 24 bridges, 317 pieces covered).
    """
    from collections import defaultdict
    ends = defaultdict(list)
    for s in segs:
        if s.layer == layer:
            ends[rk(s.start_x, s.start_y)].append((s, 0))
            ends[rk(s.end_x, s.end_y)].append((s, 1))
    for s in segs:
        if s.layer != layer:
            continue
        for e in (0, 1):
            ax, ay = (s.start_x, s.start_y) if e == 0 else (s.end_x, s.end_y)
            if math.hypot(ax - vx, ay - vy) > vr + 1e-6:
                continue
            cur, far = s, 1 - e
            for _ in range(max_steps):
                fx, fy = ((cur.start_x, cur.start_y) if far == 0
                          else (cur.end_x, cur.end_y))
                if pad_dist(fx, fy, pad) <= 1e-3:
                    return True
                if math.hypot(fx - vx, fy - vy) <= vr + 1e-6:
                    break  # back inside the via: a loop, not a run to the pad
                nxt = [(t, k) for t, k in ends[rk(fx, fy)] if t is not cur]
                if len(nxt) != 1:
                    break  # a branch or a free end
                cur, far = nxt[0][0], 1 - nxt[0][1]
    return False


def close_soft_joints(results, pcb_data: PCBData, scope_net_ids, config,
                      clearance: float = None) -> int:
    """Bridge same-net SOFT JOINTS with a TINY coincident segment (#soft-joint).

    A soft joint is a dangling free end (a segment terminus that is not a shared
    vertex, a via, or an own pad) that reaches the rest of the net ONLY by cap-
    OVERLAPPING another dangling free end -- a fragile near-open left when a
    rip-up deleted the real connecting segment (butterstick DQ5) or a tap landed
    on-grid short of the off-grid endpoint it joined. Rather than rely on the
    overlap (which check_drc flags as 'segment-endpoint-gap') or snap a tap
    endpoint (which distorts its route), add a short segment from endpoint 1 to
    endpoint 2 so the joint becomes a COINCIDENT connection. The bridge spans only
    the gap (< a track width), so it is always tiny. Uses check_drc's exact
    soft-joint definition/tolerance so detection and repair agree. The bridge is
    only added when it clears every OTHER net's copper (it lives inside the two
    overlapping caps, so it normally does). Every connector laid here longer
    than a grid step runs at 0, 45 or 90 degrees (clean_angles): where only a
    line at another angle fits, none is laid. Returns the number of joints
    closed.
    """
    from clean_angles import clean_way, clean_way_into
    import math
    from collections import defaultdict
    from routing_constants import SOFT_JOINT_MIN_GAP
    from check_drc import point_to_pad_distance
    from single_ended_routing import (_seg_foreign_pad_dist, _seg_foreign_seg_dist,
                                       _seg_foreign_via_dist, _seg_foreign_hole_dist)
    from routing_defaults import NPTH_TO_TRACK_CLEARANCE
    clr = config.clearance if clearance is None else clearance
    step = getattr(config, 'grid_step', None) or 0.1
    # NPTH holes are graded at the higher NPTH-to-track fab floor, not the
    # routing clearance (#370 B2; mirrors the microshift's #308 term).
    #
    # #617 deliberately does NOT raise this to the board's declared
    # min_hole_clearance. A soft joint spans two dangling ends whose caps
    # ALREADY overlap (`gap < (w1+w2)/2` below), so the bridge's copper sits
    # inside copper that already exists: when the bridge violates a declared
    # floor the flanking segments almost always do too, and refusing the
    # bridge drops a `segment-endpoint-gap` repair without removing the
    # violation. Measured over 12.2M bridge geometries at a declared 0.25:
    # the raised gate refuses 44.29% of them and in 99.96% of those refusals
    # the violation is present either way. The declared floor belongs on the
    # passes that MOVE copper (nudge_grazing_microshift), not here.
    npth_clr = max(clr, NPTH_TO_TRACK_CLEARANCE)

    def rk(x, y):
        return (round(x, 3), round(y, 3))

    ep_count = defaultdict(int)
    for s in pcb_data.segments:
        if scope_net_ids is not None and s.net_id not in scope_net_ids:
            continue
        # Copper-layer GRAPHICS COUNT toward the degree, exactly as they do
        # in check_drc's detector and check_weird's -- they were skipped here,
        # so a track end sharing a vertex with copper art was degree 1 in this
        # pass and degree 2 there: check_drc reported nothing while this pass
        # wrote a bridge. This function's contract is "check_drc's exact
        # soft-joint definition, so detection and repair agree"; that only
        # holds if the degree is counted the same way. Graphics are still not
        # CANDIDATES (below) -- #337 keeps the art itself untouchable.
        ep_count[(s.net_id, s.layer, rk(s.start_x, s.start_y))] += 1
        ep_count[(s.net_id, s.layer, rk(s.end_x, s.end_y))] += 1
    # The free ends of a soft joint, with stacked copies of one span counted
    # once (#1550), as the detectors count them: counted per copy, a doubled
    # track's end read as a shared vertex and the joint was never bridged. The
    # passes further down cut or lengthen ONE track and keep the count per copy.
    span_ends = {(g[0], g[1], p): n for (g, p), n in span_endpoint_degree(
        [s for s in pcb_data.segments
         if scope_net_ids is None or s.net_id in scope_net_ids],
        group=lambda s: (s.net_id, s.layer)).items()}
    vias_by_net = defaultdict(list)
    via_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
        # (x, y, radius) tuples for the via->pad GRAZE bridge below and the
        # terminal-web via-terminal skip: those ask a DIFFERENT question (a
        # graze band, a "is this a via terminal" test), not "does this end's
        # own copper reach the barrel", so they keep their own geometry.
        via_by_net[v.net_id].append((v.x, v.y,
                                     (getattr(v, "size", 0) or 0) / 2.0))

    _copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or ())
    def at_anchor(nid, x, y, layer, width):
        """Does this end's own COPPER reach a same-net via barrel or pad?

        Shared predicate (connectivity.endpoint_reaches_*). This function and
        check_drc's soft-joint detector MUST agree -- this pass repairs what
        that one reports -- and they did not: a pad was credited by its CENTRE
        while a via was credited by its RADIUS, so two ordinary stubs landing
        on one pad were "dangling" and this pass bridged them with a segment
        laid across copper both ends already touched (#722).
        """
        r = (width or 0.0) / 2.0
        for v in vias_by_net.get(nid, []):
            if endpoint_reaches_via(x, y, r, v, (layer,), _copper):
                return True
        for p in pcb_data.pads_by_net.get(nid, []):
            if endpoint_reaches_pad(x, y, r, (layer,), p):
                return True
        return False

    dangles = defaultdict(list)  # (net_id, layer) -> [(x, y, width, graphic)]
    seg_of = {}                  # id -> the segment a dangle hangs on
    seen_end = set()             # a stacked copy's end is the same free end
    for s in pcb_data.segments:
        if scope_net_ids is not None and s.net_id not in scope_net_ids:
            continue
        if _sense_copper(s):
            continue  # #1279: never a bridge end
        for (x, y) in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            key = (s.net_id, s.layer, rk(x, y))
            if span_ends.get(key) != 1 or key in seen_end:
                continue
            seen_end.add(key)
            if at_anchor(s.net_id, x, y, s.layer, s.width):
                continue
            seg_of[id(s)] = s
            dangles[(s.net_id, s.layer)].append(
                (x, y, s.width, getattr(s, 'graphic', False), id(s)))

    def inside_flank(oids, x1, y1, x2, y2, w):
        """Does the bridge lie wholly inside one flanking track's copper?

        A route landing MID-SPAN on a stub short of its free end leaves the
        two ends a soft joint (connectivity.strict_joint_roots keeps such a
        landing flagged on purpose), and the bridge between them runs along
        the stub's own centreline. A capsule is convex, so a bridge whose two
        ends sit within (flank width - w)/2 of the flank's centreline adds no
        copper at all: no clearance it could break, and refusing it -- as
        clears() did whenever the stub itself was already short of the gate's
        clearance -- drops the repair and keeps the violation (#617's
        argument, which holds exactly here; #1515). Track flanks only: a
        graphic's width does not describe its copper."""
        for oid in oids:
            f = seg_of.get(oid)
            if f is None or getattr(f, 'graphic', False):
                continue
            r = (f.width - w) / 2.0 + 1e-4
            if r < 0:
                continue
            if (_pt_seg_dist(x1, y1, f.start_x, f.start_y, f.end_x, f.end_y) <= r
                    and _pt_seg_dist(x2, y2, f.start_x, f.start_y,
                                     f.end_x, f.end_y) <= r):
                return True
        return False

    from check_drc import copper_keepout_gate, FilledCopperGate
    _ko_refuses = copper_keepout_gate(pcb_data)
    _area_cfg = config if _rules_by_place(config) else None
    _close_fills = FilledCopperGate(pcb_data)

    def clears(nid, x1, y1, x2, y2, layer, w):
        # #1843: `config` holds a bridge in a rule area to the area's value
        # (the fold is relative to `clr`; inert without an area rule)
        d = min(_seg_foreign_pad_dist(pcb_data, nid, x1, y1, x2, y2, layer,
                                      base_clearance=clr, config=_area_cfg),
                _seg_foreign_seg_dist(pcb_data, nid, x1, y1, x2, y2, layer,
                                      base_clearance=clr, config=_area_cfg),
                _seg_foreign_via_dist(pcb_data, nid, x1, y1, x2, y2, layer,
                                      base_clearance=clr, config=_area_cfg))
        hd = _seg_foreign_hole_dist(pcb_data, nid, x1, y1, x2, y2)
        # _seg_foreign_hole_dist filters `nid != net_id` ("own-net holes are
        # excluded"), which is right for a PLATED barrel -- that copper is the
        # net. It is wrong for an UNPLATED one: an NPTH pad has no copper
        # whatever net it is tagged with (#328), so a net-tied mounting hole is
        # a hole this bridge must clear like any other. Without this the gate
        # was structurally blind to the one hole a same-net bridge is most
        # likely to cross.
        hd = min(hd, _own_net_npth_hole_dist(pcb_data, nid, x1, y1, x2, y2))
        if not (d >= clr + w / 2.0 - 1e-4 and
                hd >= npth_clr + w / 2.0 - 1e-4):
            return False
        # filled footprint copper (an SOT tab): the distances above measure it
        # by its outline strokes only, so a bridge inside the fill read clear.
        # The gate lifts a shape for the net its own pads give it, as the
        # obstacle map does, so a bridge of the tab's own net stays legal.
        if _close_fills and _close_fills.segment_hit(
                x1, y1, x2, y2, w, layer, nid, clr) is not None:
            return False
        # #1760: a bridge must not enter a keep-out the route kept out of (a
        # tracks-not-allowed rule area, a net-filtered keep-out). The joint
        # it would firm is already electrical, so a refused bridge is skipped.
        return not (_ko_refuses and _ko_refuses(
            [Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=w,
                     layer=layer, net_id=nid)]))

    def laid(pieces, width, layer, nid):
        return [Segment(start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1],
                        width=width, layer=layer, net_id=nid) for p, q in pieces]

    from single_ended_routing import _neck_floor

    def _ruled(nid, layer, width, *line):
        """the width of a connector along ``line``, `width` or what a rule of
        the board asks of it there"""
        return _neck_floor(config, Segment(*line, width, layer, nid), width)

    joints = 0
    new_conns = []
    for (net_id, layer), ends in dangles.items():
        used = set()
        for i in range(len(ends)):
            if i in used:
                continue
            xi, yi, wi, gi, oi = ends[i]
            for j in range(i + 1, len(ends)):
                if j in used:
                    continue
                xj, yj, wj, gj, oj = ends[j]
                if oi == oj:
                    continue  # #672: one segment's own two ends (see _soft_joint_pairs)
                if gi and gj:
                    continue  # art meets art: #337 forbids touching either end
                gap = math.hypot(xi - xj, yi - yj)
                cap = (wi + wj) / 2.0
                if SOFT_JOINT_MIN_GAP < gap < cap - 1e-6:
                    w = _ruled(net_id, layer, min(wi, wj), xi, yi, xj, yj)
                    got = clean_way(
                        (xi, yi), (xj, yj),
                        lambda *q: (inside_flank((oi, oj), *q, w)
                                    or clears(net_id, *q, layer, w)), step)
                    # (else along the line of the track the ends stand in, as
                    # that track runs: it lays no copper)
                    if got is None and inside_flank((oi, oj), xi, yi, xj, yj, w):
                        got = [((xi, yi), (xj, yj))]
                    if got is None:
                        continue
                    new_conns += laid(got, w, layer, net_id)
                    joints += 1
                    used.add(i); used.add(j)
                    break

    # Via->pad graze bridge (#470 class 1): a same-net via whose barrel edge
    # sits within a graze of an SMD pad's copper -- a rescue/late-pass
    # terminal via parked BESIDE the ball it serves, barrel microns short of
    # the pad, electrically credited only through other copper. Neither party
    # is a segment dangle (the via anchors its own termini; the pad has no
    # free end), so the cap-overlap pass above never sees this joint class.
    # Firm it the soft-joint way: a short stub from via center into the pad
    # (both ends deep inside own copper), same clears() gate, never moving
    # the via. Joints already served by a DIRECT stub (an existing segment
    # with one endpoint on the barrel and the other inside the pad -- every
    # healthy dogbone) are skipped.
    via_pad_conns = []
    # Some plane-flow callers pass a minimal namespace config with no
    # track_width (only clearance); fall back to the stock default.
    _vp_tw = getattr(config, 'track_width', 0) or 0.127
    for vp_net, vobjs in vias_by_net.items():
        if scope_net_ids is not None and vp_net not in scope_net_ids:
            continue
        # #1279: neither end of the stub may be sense copper.
        vp_pads = [p for p in pcb_data.pads_by_net.get(vp_net, [])
                   if not getattr(p, 'drill', 0) and p.size_x and p.size_y
                   and not _sense_copper(p)]
        if not vp_pads:
            continue
        vp_segs = [s for s in pcb_data.segments
                   if s.net_id == vp_net and not getattr(s, 'graphic', False)]
        vlist = [(v.x, v.y, (getattr(v, "size", 0) or 0) / 2.0)
                 for v in vobjs if not _sense_copper(v)]
        for vx, vy, vr in vlist:
            if vr <= 0:
                continue
            for p in vp_pads:
                if (abs(vx - p.global_x) > p.size_x / 2 + vr + 0.2 or
                        abs(vy - p.global_y) > p.size_y / 2 + vr + 0.2):
                    continue
                g = point_to_pad_distance(vx, vy, p) - vr
                # Graze class only: barrel edge within (-0.05, +track_width)
                # of the pad copper edge. Deeper bites are genuine joints;
                # farther apart is a route's business, not a joint's.
                if g < -0.05 or g >= _vp_tw:
                    continue
                vp_layer = pad_surface_layer(p, pcb_data.footprints.get(p.component_ref))
                if vp_layer is None:
                    continue
                if _via_pad_track_served(vp_segs, vp_layer, vx, vy, vr, p,
                                         point_to_pad_distance, rk):
                    continue
                # What a rule of the board asks of this net there holds the
                # connector: drawn at it, or not drawn where the pad or barrel
                # is narrower (the graze then stays for DRC).
                line = (vx, vy, p.global_x, p.global_y)
                w2 = min(_ruled(vp_net, vp_layer, _vp_tw, *line), p.size_x, p.size_y, 2 * vr)
                if _ruled(vp_net, vp_layer, w2, *line) > w2 + 1e-9:
                    continue
                got = clean_way_into(
                    vx, vy, p, w2, (p.global_x, p.global_y),
                    lambda *q: clears(vp_net, *q, vp_layer, w2), step)
                if got is None:
                    continue  # bridge would graze foreign copper: leave for DRC
                via_pad_conns += laid(got, w2, vp_layer, vp_net)
                joints += 1

    # Terminal corner-graze web (issue #416): a degree-1 free end whose cap
    # overlaps a same-net pad only near a CORNER joins through a sub-floor copper
    # web -- connected and DRC-clean, but a fab hazard. Firm it the soft-joint
    # way (add copper, never move the routed track): a short connector from the
    # endpoint to a point deep enough inside the pad that the connector's OWN
    # overlap with the pad is a full floor-width band -- a parallel path that
    # lifts the joint web to the floor (see the header above terminal_pad_web_
    # shortfall). Same clears() gate as the bridges above; it lands on the net's
    # OWN pad, so it cannot short or disconnect anything.
    from routing_utils import _to_pad_frame
    from check_drc import _point_to_rings_distance, _segment_to_rings_distance, board_edge_geometry
    web_conns = []
    # (a pad may stand at the board's edge, a track in it may not: the connector comes no nearer to it than the run holds
    # copper, or than the end it leads on, where that stands nearer: edge_descent)
    edge_mm, edge = getattr(config, 'board_edge_clearance', 0.0) or 0.0, []

    def off_the_edge(x1, y1, x2, y2, half, end):
        if not edge:
            edge.append(board_edge_geometry(getattr(pcb_data, 'board_info', None), rect_ring=True)[0] if edge_mm else None)
        rings = edge[0]
        if not rings:
            return True
        need = min(edge_mm, _point_to_rings_distance(*end, rings) - half)
        return _segment_to_rings_distance(x1, y1, x2, y2, rings) - half >= need - 1e-4
    F416 = _board_min_track_width(pcb_data, scope_net_ids, config)
    e416 = F416 / 2.0
    for s in list(pcb_data.segments):
        if scope_net_ids is not None and s.net_id not in scope_net_ids:
            continue
        if getattr(s, 'graphic', False) or _sense_copper(s):
            continue  # art (#337); sense member copper (#1279)
        w = s.width
        r = w / 2.0
        if r < e416 - 1e-9:
            continue  # track thinner than the floor: no floor-width web exists
        for (ex, ey, nx, ny) in ((s.start_x, s.start_y, s.end_x, s.end_y),
                                 (s.end_x, s.end_y, s.start_x, s.start_y)):
            if ep_count[(s.net_id, s.layer, rk(ex, ey))] != 1:
                continue  # not a free end
            if any(math.hypot(ex - vx, ey - vy) <= vr + 0.01
                   for vx, vy, vr in via_by_net.get(s.net_id, [])):
                continue  # anchored on a same-net via: a via terminal, not this
            target = None
            for pad in pcb_data.pads_by_net.get(s.net_id, []):
                if getattr(pad, 'shape', None) not in ('rect', 'roundrect',
                                                       'oval', 'circle'):
                    continue  # custom-polygon pads have no closed-form web
                if not pad.size_x or not pad.size_y or _sense_copper(pad):
                    continue  # (a sense pad is never firmed onto, #1279)
                if not (s.layer in pad.layers or any('*' in L for L in pad.layers)):
                    continue
                if point_to_pad_distance(ex, ey, pad) < r - 1e-6:
                    target = pad
                    break
            if target is None:
                continue
            elx, ely = _to_pad_frame(ex, ey, target)
            nlx, nly = _to_pad_frame(nx, ny, target)
            if _is_round_pad(target):
                is_neck, tloc = circular_pad_web_shortfall(
                    elx, ely, target.size_x / 2.0, r, e416)
            else:
                is_neck, tloc = terminal_pad_web_shortfall(
                    nlx, nly, elx, ely, target.size_x / 2.0,
                    target.size_y / 2.0, r, e416)
            if not is_neck:
                continue
            # Confirm the cheap (over-reporting) pre-filter with KiCad's exact
            # erosion, so a perpendicular shallow entry that only trips the
            # filter is left alone; False = provably not a neck, None = shapely
            # unavailable (keep the conservative verdict).
            if terminal_web_neck_exact(pcb_data, s.net_id, s.layer,
                                       ex, ey, F416) is False:
                continue
            tlx, tly = tloc
            rad = math.radians(getattr(target, 'rect_rotation', 0.0) or 0.0)
            cc, ssn = math.cos(rad), math.sin(rad)
            bx = round(target.global_x + tlx * cc - tly * ssn, 4)
            by = round(target.global_y + tlx * ssn + tly * cc, 4)
            if math.hypot(bx - ex, by - ey) < 1e-4:
                continue
            wc = _ruled(s.net_id, s.layer, w, ex, ey, bx, by)
            got = clean_way((ex, ey), (bx, by),
                            lambda *q: off_the_edge(*q, wc / 2.0, (ex, ey)) and clears(s.net_id, *q, s.layer, wc), step)
            if got is None:
                continue  # connector would graze foreign copper: leave for DRC
            web_conns += laid(got, wc, s.layer, s.net_id)
            joints += 1
            break  # one connector firms the joint; move to the next segment

    # Off-centre via end (#1235, #1583): a track that ends inside a same-net
    # via's copper but off its centre is connected -- the barrel holds it --
    # but KiCad's length measure runs a track to a via only through the via's
    # centre, so the pair it belongs to ships a skew the router never saw.
    # Firm it the soft-joint way, with copper inside the via's own disc only:
    # the track is cut back to where it enters the via's copper (E) and a
    # bridge runs from E to the centre, at the track's width on its
    # layer -- the line KiCad 10.0.4+ measures such a run on (pad entry to
    # centre), and a track ending at the centre for 10.0.3, so both read the
    # copper's own length, which the path measure charges (`_net_track_graph`),
    # within the 8 % an elbow adds to a bit no longer than the via's radius.
    # The track's run up to E is never moved (moving the ends changed the
    # routing downstream, #1235). An end the cut cannot take -- copper this
    # run did not lay, held copper, a vertex another segment shares, a
    # segment wholly inside the via -- is bridged from where it ends instead.
    # One per end, from the definition check_weird reports
    # (`off_centre_via_ends`), so detection and repair agree.
    # Only on a net whose LENGTH a grade reads (`length_graded_net_ids`):
    # anywhere else the barrel already joins the end and the bridge is copper
    # with no purpose -- laid by a pour step over every signal net it was
    # handed, it changed what every later step routed around.
    centre_conns = []
    routed_ids = {id(x) for r in results if not r.get('cleanup')
                  for x in (r.get('new_segments') or ())}
    graded = length_graded_net_ids(pcb_data, config)
    oc_segs = [s for s in pcb_data.segments
               if s.net_id in graded
               and (scope_net_ids is None or s.net_id in scope_net_ids)
               and not _sense_copper(s)]
    oc_vias = [v for v in pcb_data.vias
               if v.net_id in graded
               and (scope_net_ids is None or v.net_id in scope_net_ids)
               and not _sense_copper(v)]
    done_ends = set()
    for s, end, v, d in off_centre_via_ends(oc_segs, oc_vias, _copper or None):
        ex, ey = (s.start_x, s.start_y) if end == 0 else (s.end_x, s.end_y)
        ox, oy = (s.end_x, s.end_y) if end == 0 else (s.start_x, s.start_y)
        key = (s.net_id, s.layer, rk(ex, ey))
        if key in done_ends:
            continue
        w, r = _ruled(s.net_id, s.layer, s.width, ex, ey, v.x, v.y), (getattr(v, 'size', 0.0) or 0.0) / 2.0
        bx, by = ex, ey              # where the bridge starts
        cut = (id(s) in routed_ids and not is_immutable_copper(s)
               and ep_count[key] == 1 and math.hypot(ox - v.x, oy - v.y) > r)
        if cut:
            # E: where the track, walked from its far end, enters the disc
            L = math.hypot(ex - ox, ey - oy)
            ux, uy = (ex - ox) / L, (ey - oy) / L
            fx, fy = ox - v.x, oy - v.y
            b = fx * ux + fy * uy
            disc = b * b - (fx * fx + fy * fy - r * r)
            te = -b - math.sqrt(max(disc, 0.0))
            if 1e-6 < te < L - 1e-6:
                bx, by = ox + ux * te, oy + uy * te
        inside = math.hypot(bx - v.x, by - v.y) + w / 2.0 <= r + 1e-6
        got = clean_way((bx, by), (v.x, v.y),
                        lambda *q: inside or clears(s.net_id, *q, s.layer, w), step)
        if got is None:
            continue
        done_ends.add(key)
        if (bx, by) != (ex, ey):
            if end == 0:
                s.start_x, s.start_y = bx, by
            else:
                s.end_x, s.end_y = bx, by
        centre_conns += laid(got, w, s.layer, s.net_id)
        joints += 1

    if new_conns or web_conns or via_pad_conns or centre_conns:
        for c in new_conns + web_conns + via_pad_conns + centre_conns:
            pcb_data.segments.append(c)
        # Tagged so accounting/summary code can tell this cleanup copper from a
        # net's routed result (it has no net-level identity of its own).
        if new_conns:
            results.append({'new_segments': new_conns, 'new_vias': [],
                            'cleanup': 'soft_joint_bridge'})
        if web_conns:
            results.append({'new_segments': web_conns, 'new_vias': [],
                            'cleanup': 'terminal_web_connector'})
        if via_pad_conns:
            results.append({'new_segments': via_pad_conns, 'new_vias': [],
                            'cleanup': 'via_pad_bridge'})
        if centre_conns:
            results.append({'new_segments': centre_conns, 'new_vias': [],
                            'cleanup': 'via_centre_bridge'})
    return joints


# ---------------------------------------------------------------------------
# Corner-graze terminal joint web (issue #416)
# ---------------------------------------------------------------------------
# The A* terminal cell is grid-quantised: a track can terminate so its round END
# CAP overlaps only the CORNER of its target SMD pad. The joint is electrically
# connected and DRC-clean (the caps touch), so no gap-closer fires -- but the
# only copper joining track to pad is a thin corner sliver, narrower than the
# board's minimum track width (KiCad's connection_width class): a fab hazard, the
# joint can etch open. This is NOT an open, so it is a natural extension of
# close_soft_joints, which already firms up fragile same-net joints with a short
# added connector -- here the second endpoint is a PAD rather than a dangle, and
# the connector adds a PARALLEL wide copper path into the pad interior so the
# thin corner sliver is no longer the sole connection.
#
# The min-web test is KiCad's own: union the joint's copper and erode by floor/2;
# a web >= floor survives connected, a sub-floor web splits/vanishes
# (tests/stress/classify_connection_width.py). Specialised to a terminal (a
# round-capped segment meeting a convex pad rectangle) that erosion has an exact
# closed form -- no shapely, so it runs in the KiCad-python GUI front too: in the
# pad's axis-aligned local frame the eroded track is the segment buffered by
# (r - e) (r = track half-width, e = floor/2; a track with r < e is skipped,
# since no floor-width web can exist through it), and the eroded pad is the
# rectangle shrunk by e. The floor is the project's (connection_width_floor).
# The joint survives IFF that buffered segment reaches the shrunk rectangle, i.e.
#   dist(segment, pad_rect_shrunk_by_e) <= r - e.
# When it does not, close_soft_joints adds a short connector from the endpoint to
# the nearest point INSIDE the shrunk rectangle: the connector's far cap then
# lands deep enough that its own overlap with the pad is a full floor-width band,
# a parallel path that survives the erosion. The connector is clearance-checked
# against every foreign object and the board edge, and lands on the SAME net's
# own pad, so it can never disconnect or short anything.


def terminal_pad_web_shortfall(nlx, nly, elx, ely, hx, hy, r, e,
                               target_margin=0.0):
    """CONSERVATIVE pre-filter for a sub-floor terminal joint, plus the connector
    target -- in the pad's axis-aligned LOCAL frame (pad centred at the origin).

    This tests the union-OF-erosions (does the eroded track reach the eroded
    pad), which is a SUBSET of the erosion-OF-union KiCad actually measures, so
    it never MISSES a real neck but it over-reports (a perpendicular shallow
    entry crossing an edge far from a corner is fine yet trips it). Callers use
    it as a cheap reject and CONFIRM a positive with ``terminal_web_neck_exact``
    (exact shapely erosion, matches kicad-cli's connection_width). Kept separate
    so the confirm runs only on the handful of candidates, and so a shapely-less
    environment still has a safe (conservative) fallback.

    Args:
        nlx, nly: neighbour (non-terminal) segment vertex, local frame.
        elx, ely: terminal endpoint (the cap centre), local frame.
        hx, hy:   pad rectangle half-extents.
        r:        track half-width (cap radius).
        e:        erosion radius = floor / 2.
        target_margin: extra inset for the connector target (0 for a pure test).

    Returns ``(maybe_neck, target_local_or_None)``. ``target_local`` is the
    nearest point inside the (e + target_margin)-eroded rectangle -- the far end
    of the short connector that firms the joint -- or None when the pad is too
    small in some dimension to host a floor-width web (< 2e wide: unfixable)."""
    from check_drc import segment_to_rect_distance
    ex_half, ey_half = hx - e, hy - e
    if ex_half <= 1e-6 or ey_half <= 1e-6:
        return False, None  # pad narrower than the floor: no floor-width web exists
    reach = max(0.0, r - e)
    d, _ = segment_to_rect_distance(nlx, nly, elx, ely, 0.0, 0.0, ex_half, ey_half)
    if d <= reach + 1e-4:
        return False, None  # eroded track already reaches the eroded pad: web OK
    # Candidate neck: the connector target is the nearest point inside the
    # (e+margin)-shrunk rectangle (margin capped so the rectangle stays non-empty).
    ti = min(e + target_margin, hx - 1e-3, hy - 1e-3)
    if ti < e:
        return False, None  # cannot reach even the bare erosion floor: unfixable
    txh, tyh = hx - ti, hy - ti
    tlx = max(-txh, min(txh, elx))
    tly = max(-tyh, min(tyh, ely))
    return True, (tlx, tly)


#: The exact web test's window: copper farther than this from the endpoint is
#: not in its union, so removing it cannot change the verdict there.
TERMINAL_WEB_RADIUS = 3.0


def pad_core(pad):
    """(a shape, a radius): a pad's copper is that shape grown by it, before
    the pad's own tilt (rect_rotation); None for no-copper NPTH pads or
    degenerate sizes. A custom pad's is the box it is given by.

    Rounded shapes are built OUTWARD from their core, never by eroding the
    box (#1161): an oval is the segment between its foci (a point when the
    axes are equal) grown by half its short axis, and a roundrect is its box
    shrunk by the corner radius and grown back. ``box.buffer(-r)`` with r the
    half short axis collapsed every oval to an EMPTY polygon, so the exact
    test never saw a pin-header pad. The roundrect radius is KiCad's:
    rratio x the FULL short side, not the half side."""
    from shapely.geometry import LineString, Point, box
    if getattr(pad, 'pad_type', None) == 'np_thru_hole':
        return None
    w = (pad.size_x or 0) / 2.0
    h = (pad.size_y or 0) / 2.0
    if w <= 0 or h <= 0:
        return None
    cx, cy = pad.global_x, pad.global_y
    if pad.shape == 'circle':
        return Point(cx, cy), w
    if pad.shape == 'oval':
        rr = min(w, h)
    elif pad.shape == 'roundrect':
        rr = 2.0 * min(w, h) * (getattr(pad, 'roundrect_rratio', 0.25) or 0.25)
    else:
        rr = 0.0
    rr = min(rr, w, h)
    if rr <= 1e-6:
        return box(cx - w, cy - h, cx + w, cy + h), 0.0
    ix, iy = w - rr, h - rr
    if ix <= 1e-9 and iy <= 1e-9:
        core = Point(cx, cy)
    elif ix <= 1e-9 or iy <= 1e-9:
        core = LineString([(cx - ix, cy - iy), (cx + ix, cy + iy)])
    else:
        core = box(cx - ix, cy - iy, cx + ix, cy + iy)
    return core, rr


def _pad_web_polygon(pad):
    """Shapely polygon of a pad's copper (`pad_core`, grown) for the
    connection_width erosion test
    (tests/stress/classify_connection_width.py calls this). None for no-copper
    NPTH pads or degenerate sizes."""
    import shapely.affinity as aff
    core = pad_core(pad)
    if core is None:
        return None
    shp = core[0].buffer(core[1], quad_segs=32) if core[1] else core[0]
    rot = getattr(pad, 'rect_rotation', 0) or 0
    if rot and pad.shape != 'circle':
        shp = aff.rotate(shp, rot, origin=(pad.global_x, pad.global_y))
    return shp


def _is_round_pad(pad) -> bool:
    """A true circle: `circle`, or an `oval` whose axes are equal (KiCad writes
    a round pad either way). Only these have the rotationally-symmetric web
    circular_pad_web_shortfall solves; an elongated oval is a stadium and stays
    on the conservative rectangular pre-filter."""
    if not pad.size_x or not pad.size_y:
        return False
    return (getattr(pad, 'shape', None) in ('circle', 'oval')
            and abs(pad.size_x - pad.size_y) < 1e-9)


def circular_pad_web_shortfall(elx, ely, R, r, e, target_margin=0.0):
    """The terminal-web pre-filter for a ROUND pad, in the pad's local frame.

    terminal_pad_web_shortfall models the pad as a rectangle, so both callers
    skipped circle pads entirely -- "a circle has no corner to graze". It has no
    corner, but it still has a RIM: a cap landing near the edge of a round pad
    joins it through a lens whose chord can be far thinner than the floor, which
    is the same connection_width hazard (#416) the rect model catches. The
    exact confirm (terminal_web_neck_exact -> _pad_web_polygon) has handled
    circles all along; only this pre-filter and the shape gate did not.

    Two circles, radii R (pad) and r (cap), centres d apart, intersect in a lens
    whose chord half-width is h = sqrt(R^2 - a^2), a = (d^2 - r^2 + R^2) / 2d.
    The joint is sub-floor when 2h < 2e. This is exact for the pair, and the
    caller still confirms with KiCad's own erosion.

    Returns ``(maybe_neck, target_local_or_None)`` like its rectangular twin.
    """
    d = math.hypot(elx, ely)
    if R <= e + 1e-6:
        return False, None      # pad narrower than the floor: unfixable
    if d + r <= R + 1e-9:
        return False, None      # cap fully inside: the web is the full cap
    if d <= 1e-9 or d >= R + r:
        return False, None      # concentric, or no contact at all
    a = (d * d - r * r + R * R) / (2.0 * d)
    h = math.sqrt(max(0.0, R * R - a * a))
    if h >= e - 1e-9:
        return False, None      # the chord already clears the floor
    reach = R - e - target_margin
    if reach <= 1e-6:
        return False, None      # no floor-width band exists inside this pad
    t = min(d, reach) / d
    return True, (elx * t, ely * t)


def terminal_web_neck_exact(pcb_data, net_id, layer, ex, ey, floor,
                            radius=TERMINAL_WEB_RADIUS, vias=()):
    """EXACT connection_width neck test at a terminal endpoint (ex, ey), by
    KiCad's own method: union the net's LOCAL copper on ``layer`` (same-net
    round-capped segments + pads within ``radius`` mm), erode by floor/2, and
    test whether the component nearest the endpoint stays connected. Returns
    True for a real sub-floor neck, False when the web clears the floor, or None
    when the geometry cannot be built (shapely missing / no local copper) so the
    caller keeps the conservative pre-filter verdict. Same erosion as
    tests/stress/classify_connection_width.py -- detection and repair agree.
    ``vias``: the net's vias, for a caller that grades: KiCad counts their
    rings as copper too, and a track that ends in a via whose ring overlaps
    the pad beside it has no neck there."""
    try:
        from shapely.geometry import LineString, Point
        from shapely.ops import unary_union
    except Exception:
        return None
    e = floor / 2.0
    P = Point(ex, ey)
    shapes = []
    for s in pcb_data.segments:
        if s.net_id != net_id or s.layer != layer:
            continue
        seg = LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])
        if seg.distance(P) < radius:
            shapes.append(seg.buffer(s.width / 2.0, quad_segs=32))
    for pad in pcb_data.pads_by_net.get(net_id, []):
        if not (layer in pad.layers or any('*' in L for L in pad.layers)):
            continue
        # Extent-aware window (the foreign-long-pad class): a long pad's
        # copper can reach the endpoint while its CENTER sits outside the
        # radius; missing it under-credits own copper here and produces
        # false "dangling" verdicts downstream.
        if (abs(pad.global_x - ex) < radius + pad.size_x / 2
                and abs(pad.global_y - ey) < radius + pad.size_y / 2):
            shp = _pad_web_polygon(pad)
            if shp is not None:
                shapes.append(shp)
    for v in vias:
        if via_on_layer(v, layer) and math.hypot(v.x - ex, v.y - ey) < radius + v.size / 2:
            shapes.append(Point(v.x, v.y).buffer(v.size / 2, quad_segs=32))
    if not shapes:
        return None
    union = unary_union(shapes)
    comps = list(union.geoms) if union.geom_type == 'MultiPolygon' else [union]
    comp = min(comps, key=lambda c: c.distance(P))
    eroded = comp.buffer(-e * (1.0 - 1e-3))
    if eroded.is_empty:
        return True
    return eroded.geom_type == 'MultiPolygon' and len(list(eroded.geoms)) > 1


def _board_min_track_width(pcb_data, scope_net_ids, config) -> float:
    """The connection_width floor the board ships graded at
    (fix_kicad_drc_settings.connection_width_floor, #1187): the project's,
    lowered to the run's track width and the thinnest track, as the
    writeback will lower it. 0.1 when nothing records a floor."""
    from fix_kicad_drc_settings import connection_width_floor
    return connection_width_floor(
        pcb_data, getattr(config, 'track_width', 0.0) or 0.0,
        shipped=True) or 0.1


def _x_crossing(s: Segment, o: Segment, tol: float = None) -> Optional[float]:
    """Where `o`'s centreline CROSSES `s`'s, as a fraction along `s`, or None
    (#1732). An X only: the crossing lies more than `tol` (COINCIDENCE_TOL)
    from every end of both, so two segments that share an end, or a tee
    (one ending on the other), are not crossings -- `segments_intersect`
    alone reads a shared end as one."""
    if tol is None:
        tol = COINCIDENCE_TOL
    if not segments_intersect(s.start_x, s.start_y, s.end_x, s.end_y,
                              o.start_x, o.start_y, o.end_x, o.end_y):
        return None
    dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
    odx, ody = o.end_x - o.start_x, o.end_y - o.start_y
    den = dx * ody - dy * odx
    if abs(den) < 1e-15:
        return None
    t = ((o.start_x - s.start_x) * ody - (o.start_y - s.start_y) * odx) / den
    x, y = s.start_x + t * dx, s.start_y + t * dy
    for seg in (s, o):
        for ex, ey in ((seg.start_x, seg.start_y), (seg.end_x, seg.end_y)):
            if math.hypot(x - ex, y - ey) <= tol:
                return None
    return t


def snap_stub_gaps(results, pcb_data: PCBData, scope_net_ids, config,
                   max_gap_factor: float = 1.5) -> int:
    """Close small gaps where a routed dead end stopped just short of same-net
    copper (issue #84).

    A route can land up to ~half a grid step shy of its target, leaving a stub
    whose loose end is a fraction of a track width from a same-net pad, via, or
    trace. The connectivity model bridges that with tolerance, but the copper does
    not physically touch -- KiCad's DRC sees a dangling end. Rather than report it
    or loosen the checker, extend the stub with a short connector to the nearest
    same-net copper, provided the connector clears every OTHER net's copper by the
    configured clearance (same gate principle as removal, applied to addition).

    Only gaps up to ``max_gap_factor`` x the stub's track width are closed. Adds
    the connector to ``results`` (and pcb_data) so both the CLI writer and the GUI
    pick it up. Like every track it runs at 0, 45 or 90 degrees: one wider than
    the routing grid at another angle is an elbow of two pieces, whichever of the
    two is clear. Returns the number of connectors added.
    """
    # #436/#438: connector clearance = the stub net's own floor (foreign class
    # excess folded per-object in _connector_clear); edge at the board rule.
    _nc = getattr(config, 'net_clearances', None) or None
    _bec = getattr(config, 'board_edge_clearance', 0.0) or 0.0
    added = 0
    new_conns = []

    # Board outline / cutouts (#281): a connector is drawn geometrically, not
    # routed, so it must be gated against Edge.Cuts itself -- on sofle_pico a
    # snap toward a reverse-mount LED pad's bbox corner ran straight across
    # the LED's window cutout.
    from check_drc import (board_edge_geometry, _point_on_board,
                           _segment_to_rings_distance)
    edge_rings, edge_outer, edge_cutouts = board_edge_geometry(
        getattr(pcb_data, 'board_info', None), rect_ring=True)

    # Same-net copper grouped for fast lookup.
    segs_by_net_layer = {}
    for s in pcb_data.segments:
        if getattr(s, 'graphic', False):
            continue  # #337: never snap an immutable-art endpoint
        segs_by_net_layer.setdefault((s.net_id, s.layer), []).append(s)

    from single_ended_routing import _neck_floor
    for net_id in scope_net_ids:
        net = pcb_data.nets.get(net_id)
        if net is None:
            continue
        coord_clear = (config.obstacle_clearance(net_id)
                       if hasattr(config, 'obstacle_clearance') else config.clearance)
        net_vias = [v for v in pcb_data.vias if v.net_id == net_id]
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        for (nid, lyr), segs in list(segs_by_net_layer.items()):
            if nid != net_id:
                continue
            # Degree-1 endpoints on this layer (exact-coord coincidence).
            deg = {}
            for s in segs:
                deg[(s.start_x, s.start_y)] = deg.get((s.start_x, s.start_y), 0) + 1
                deg[(s.end_x, s.end_y)] = deg.get((s.end_x, s.end_y), 0) + 1
            for s in segs:
                if _sense_copper(s):
                    continue  # #1279: sense member copper is never extended
                for (px, py) in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                    if deg[(px, py)] != 1:
                        continue
                    # An end inside a same-net via's copper on this layer is
                    # joined by the via, not short of copper. Snapping it to
                    # the nearest pad stacks copper beside a run that already
                    # reaches that pad (#470's via->pad bridge used to hide
                    # this by giving the end a second segment).
                    if any(via_on_layer(v, lyr) and math.hypot(px - v.x, py - v.y)
                           <= getattr(v, 'size', 0.0) / 2 + 1e-6 for v in net_vias):
                        continue
                    limit = max_gap_factor * s.width
                    best = None  # (gap, target_point)
                    # nearest same-net trace on this layer (a real T-junction);
                    # never sense copper (#1279, _sense_copper)
                    for o in segs:
                        if o is s or _sense_copper(o):
                            continue
                        dx, dy = o.end_x - o.start_x, o.end_y - o.start_y
                        L2 = dx * dx + dy * dy
                        if L2 < 1e-12:
                            continue
                        t = max(0.0, min(1.0, ((px - o.start_x) * dx + (py - o.start_y) * dy) / L2))
                        fx, fy = o.start_x + t * dx, o.start_y + t * dy
                        g = math.hypot(px - fx, py - fy)
                        # #1732: a trace this stub's own segment already
                        # CROSSES is joined to it at the crossing; the end is
                        # a tail past that joint, not a stub short of it, and
                        # a connector back to the trace only stacks copper
                        # on the tail. (An end already ON the trace -- a tee,
                        # g ~ 0 -- stays the target: it is what says "already
                        # touching", and skipping it would send the end to the
                        # next copper over.)
                        if g > 1e-4 and _x_crossing(s, o) is not None:
                            continue
                        if best is None or g < best[0]:
                            best = (g, (fx, fy))
                    # nearest same-net pad on this layer (land on its copper)
                    for pad in net_pads:
                        if _sense_copper(pad):
                            continue
                        if not (lyr in pad.layers or any('*' in L for L in pad.layers)):
                            continue
                        # A 'custom'-shaped pad's size is only a bounding box;
                        # its corner can be off-copper (#281: an SK6803 LED
                        # aperture). Prefer the coincident anchor pad (same
                        # component+number, real rect/roundrect) when one
                        # exists -- it is guaranteed copper.
                        if getattr(pad, 'shape', None) == 'custom' and any(
                                q is not pad
                                and getattr(q, 'shape', None) != 'custom'
                                and getattr(q, 'component_ref', None) ==
                                    getattr(pad, 'component_ref', None)
                                and getattr(q, 'pad_number', None) ==
                                    getattr(pad, 'pad_number', None)
                                and abs(q.global_x - pad.global_x) < 1e-6
                                and abs(q.global_y - pad.global_y) < 1e-6
                                for q in net_pads):
                            continue
                        tp, g = _nearest_pad_point(px, py, pad)
                        if best is None or g < best[0]:
                            best = (g, tp)
                    # nearest same-net via (vias span layers): land just inside it
                    for v in net_vias:
                        dc = math.hypot(px - v.x, py - v.y)
                        r = getattr(v, 'size', 0.0) / 2
                        if dc < 1e-9 or _sense_copper(v):
                            continue
                        ux, uy = (v.x - px) / dc, (v.y - py) / dc
                        tp = (px + ux * max(0.0, dc - 0.9 * r), py + uy * max(0.0, dc - 0.9 * r))
                        g = math.hypot(px - tp[0], py - tp[1])
                        if best is None or g < best[0]:
                            best = (g, tp)

                    if best is None or not (1e-4 < best[0] <= limit):
                        continue  # already touching, no target, or gap too big
                    tx, ty = best[1]
                    # (as wide as its stub, or what a rule of the board asks there)
                    w = _neck_floor(config, Segment(px, py, tx, ty, s.width, lyr, net_id), s.width)

                    # Don't add a connector coincident with an existing same-net
                    # segment (issue #209): the endpoint only looked loose because
                    # a via/TH pad anchors it to another layer, so the join already
                    # exists. The duplicate would seed a degenerate cycle.
                    if _duplicate_connector(px, py, tx, ty, segs):
                        continue

                    # #498: a .kicad_dru layer rule replaces the net/class
                    # value on the connector's layer.
                    _lyr_clear = (config.layer_clearance(lyr, coord_clear)
                                  if hasattr(config, 'layer_clearance') else coord_clear)

                    def _clear(x1, y1, x2, y2):
                        # Board-edge check (#281): the connector's copper must
                        # stay on the board and keep clearance from the outline
                        # and every cutout, exactly as check_drc grades segments.
                        if edge_rings and not (
                                _point_on_board(x1, y1, edge_outer, edge_cutouts)
                                and _point_on_board(x2, y2, edge_outer, edge_cutouts)
                                and _segment_to_rings_distance(x1, y1, x2, y2, edge_rings)
                                >= w / 2 + max(coord_clear, _bec) - 1e-6):
                            return False
                        # and it must keep `clearance` from every OTHER net's
                        # copper.
                        return _connector_clear(x1, y1, x2, y2, w, lyr, net_id,
                                                pcb_data, _lyr_clear, net_clearances=_nc,
                                                area=getattr(config, 'area_clearance', None))
                    ways = ([[]] if best[0] <= (getattr(config, 'grid_step', None) or 0.1)
                            else _octolinear_bends((px, py), (tx, ty)))
                    way = next((pts for pts in ([(px, py), *bend, (tx, ty)] for bend in ways)
                                if all(_clear(*p, *q) for p, q in zip(pts, pts[1:]))), None)
                    if way is None:
                        continue
                    for p, q in zip(way, way[1:]):
                        conn = Segment(start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1],
                                       width=w, layer=lyr, net_id=net_id)
                        new_conns.append(conn)
                        segs.append(conn)  # so a later endpoint sees it connected
                        deg[p] = deg.get(p, 0) + 1
                        deg[q] = deg.get(q, 0) + 1
                    added += 1

    if new_conns:
        for c in new_conns:
            pcb_data.segments.append(c)
        # Tagged like close_soft_joints' bridges: cleanup copper, not a route.
        results.append({'new_segments': new_conns, 'new_vias': [],
                        'cleanup': 'stub_gap_snap'})
    return added


def _connector_candidates(pcb_data, layer, net_id, x1, y1, x2, y2, req_max, half):
    """The rows of single_ended_routing's foreign-copper arrays for `layer`
    (that layer's segments in board order, then every via) that are another
    net's and whose reach box meets the connector's grown by the most any
    pair can need (`req_max` + `half`): (nid, ax, ay, bx, by, half_width,
    number of segment rows, row indices). A row's half width is the item's
    width (or via size) / 2 -- the arrays floor a negative one at 0, which
    no parsed or routed item has."""
    from single_ended_routing import _foreign_seg_arrays, _foreign_seg_rows
    nid, fax, fay, fbx, fby, fhw = _foreign_seg_arrays(pcb_data, layer)
    nvia = len(pcb_data.vias)
    m = req_max + half + 1e-6
    idx = _foreign_seg_rows(pcb_data, layer, nid, net_id,
                            min(x1, x2) - m, max(x1, x2) + m,
                            min(y1, y2) - m, max(y1, y2) + m)
    return nid, fax, fay, fbx, fby, fhw, nid.size - nvia, idx


def _connector_clear(x1, y1, x2, y2, width, layer, net_id, pcb_data, clearance,
                     net_clearances=None, area=None):
    """True if a candidate connector segment keeps `clearance` from all OTHER
    nets' copper (segments on its layer, vias on any layer, pads on its layer)
    and the higher NPTH-to-track floor from copper-less drill holes.

    #436: `clearance` is the connector net's own floor; when `net_clearances`
    is given each foreign object is cleared at the pairwise max(clearance, its
    class), so an added connector never grazes a wider (impedance) neighbour.
    `area` (#1843, `config.area_clearance`) holds a pair a rule area binds to
    the area's value."""
    from geometry_utils import segment_to_segment_distance, point_to_segment_distance
    from check_drc import segment_to_pad_copper_distance
    from single_ended_routing import _seg_foreign_hole_dist
    from routing_defaults import NPTH_TO_TRACK_CLEARANCE
    half = width / 2

    def _req(fnid, row=-1):
        v = (clearance if not net_clearances
             else max(clearance, net_clearances.get(fnid, clearance)))
        return v if area is None else area.pair_value(_own, row, v, layer)
    _own = -1 if area is None else area.own_index(x1, y1, x2, y2, layer)

    # NPTH (no-copper) drill holes (#370 B2): the pad/via/segment loops below
    # all measure to COPPER, so a connector drawn straight across a mounting
    # hole passed every check. Slot/offset drills handled by the capsule.
    #
    # #617 deliberately leaves this at the flat fab floor, for the same reason
    # as close_soft_joints: a stub-snap connector bridges a gap of at most
    # 1.5 track widths between copper that already exists, so raising it to a
    # declared min_hole_clearance drops the `snap_stub_gaps` repair without
    # removing the violation in 99.96% of the geometries where it fires.
    npth_clr = max(clearance, NPTH_TO_TRACK_CLEARANCE)
    if _seg_foreign_hole_dist(pcb_data, net_id, x1, y1, x2, y2) \
            < npth_clr + half - 1e-4:
        return False
    if area is None:
        # Only foreign copper whose reach box meets the connector's can fail
        # it: read those rows off the cached foreign-copper arrays (the
        # layer's segments in board order, then every via) and run the very
        # tests below on them. A scan of every segment per candidate was 53 s
        # of a large board's cleanup.
        _near = _connector_candidates(pcb_data, layer, net_id, x1, y1, x2, y2,
                                      max(clearance, max(net_clearances.values(), default=clearance))
                                      if net_clearances else clearance, half)
        if _near is not None:
            nid, fax, fay, fbx, fby, fhw, nseg, idx = _near
            for i in idx:
                fn = int(nid[i])
                if i < nseg:
                    # a segment row: hw is its width / 2
                    if segment_to_segment_distance(x1, y1, x2, y2,
                                                   float(fax[i]), float(fay[i]),
                                                   float(fbx[i]), float(fby[i])) \
                            < _req(fn, -1) + half + float(fhw[i]):
                        return False
                elif point_to_segment_distance(float(fax[i]), float(fay[i]), x1, y1, x2, y2) \
                        < _req(fn, -1) + half + float(fhw[i]):
                    return False
            _segs_done = True
        else:
            _segs_done = False
    else:
        _segs_done = False
    for s in (() if _segs_done else pcb_data.segments):
        if s.net_id == net_id or s.layer != layer:
            continue
        _row = -1 if area is None else area.item_index(
            s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2, layer)
        if segment_to_segment_distance(x1, y1, x2, y2,
                                       s.start_x, s.start_y, s.end_x, s.end_y) \
                < _req(s.net_id, _row) + half + s.width / 2:
            return False
    for v in (() if _segs_done else pcb_data.vias):
        if v.net_id == net_id:
            continue
        _row = -1 if area is None else area.item_index(
            v.x, v.y, v.x, v.y, getattr(v, 'size', 0.0) / 2, layer)
        if point_to_segment_distance(v.x, v.y, x1, y1, x2, y2) \
                < _req(v.net_id, _row) + half + getattr(v, 'size', 0.0) / 2:
            return False
    for nid, pads in pcb_data.pads_by_net.items():
        if nid == net_id:
            continue
        for pad in pads:
            if not (layer in pad.layers or any('*' in L for L in pad.layers)):
                continue
            if pad.pad_type == 'np_thru_hole':
                continue  # no copper: its drill is the NPTH pass above
            # The pad's copper as check_drc measures it (its tilt, its shape's
            # corner radius, a custom pad's polygons): a round pad read as its
            # bounding square refused legal copper beside it.
            d = segment_to_pad_copper_distance(x1, y1, x2, y2, pad)
            # A pad override REPLACES the pair value, floored at the board
            # minimum (KiCad, measured). No config in this scope: the
            # module helper with the board's memoised rules.min_clearance.
            from design_rules import override_clearance, board_min_clearance_cached
            _row = -1 if area is None else area.pad_index(pad, layer)
            if d < override_clearance(_req(nid, _row), board_min_clearance_cached(pcb_data),
                                      pad) + half:
                return False
    # Other-net copper pours (planes): a connector must not enter or graze them.
    zones = getattr(pcb_data, 'zones', None)
    if zones:
        from obstacle_map import point_in_polygon, point_to_polygon_edge_distance
        n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.05) + 1)
        for z in zones:
            if z.net_id == net_id or z.layer != layer or not z.polygon:
                continue
            for i in range(n + 1):
                t = i / n
                px, py = x1 + t * (x2 - x1), y1 + t * (y2 - y1)
                if point_in_polygon(px, py, z.polygon) or \
                        point_to_polygon_edge_distance(px, py, z.polygon) < _req(z.net_id) + half:
                    return False
    # #1760: nor a keep-out the route kept out of (rule area, net-filtered).
    from check_drc import copper_keepout_gate
    refuses = copper_keepout_gate(pcb_data)
    if refuses and refuses([Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2,
                                    width=width, layer=layer, net_id=net_id)]):
        return False
    return True


class PlaneCleanupDelta(NamedTuple):
    """Result of the plane-copper cleanup, as a board-independent DELTA so the
    CLI (file rewrite) and GUI (live pcbnew board) can apply the SAME cleanup.

    connectors        : List[Segment]  -- new copper to ADD (snap connectors,
                        micro-shift replacements, soft-joint bridges)
    segments_to_remove: List[Segment]  -- input copper to STRIP (dead-ends, grazes)
    vias_to_remove    : List[Via]
    snapped           : int            -- stub gaps closed (for the log line)
    """
    connectors: list
    segments_to_remove: list
    vias_to_remove: list
    snapped: int

    @property
    def is_empty(self):
        return not (self.connectors or self.segments_to_remove or self.vias_to_remove)


def plane_cleanup_config(pcb, clearance: float, grid_step: float,
                         board_edge_clearance: float, held=None):
    """What the plane clean-up's passes read of a config: its three sizes and,
    where the board has rules, the window its connectors and necks are drawn
    in (`GridRouteConfig.rule_width_bounds`, `neck_floor`). ``held``: the
    config of the run whose copper is cleaned; without one the rules beside
    ``pcb`` are read."""
    from types import SimpleNamespace
    if held is None:
        from area_clearance import install
        from check_drc import board_design_rules
        from routing_config import GridRouteConfig
        held = GridRouteConfig(layers=list(getattr(pcb.board_info, 'copper_layers', None) or ()),
                               clearance=clearance, grid_step=grid_step)
        held.rules = board_design_rules(pcb)
        install(held, pcb)
    return SimpleNamespace(clearance=clearance, grid_step=grid_step,
                           board_edge_clearance=board_edge_clearance,
                           rule_width_bounds=held.rule_width_bounds, neck_floor=held.neck_floor)


def compute_plane_copper_cleanup(pcb, plane_net_names, clearance: float,
                                 grid_step: float, board_edge_clearance: float,
                                 progress_callback=None) -> "PlaneCleanupDelta":
    """Board-level core of the plane-copper cleanup (issues #84, #308, #319).

    Runs the ONE shared run_post_route_cleanup pipeline the signal fronts use --
    gap snap, graze prune, octolinear re-bend, micro-shift (full-grid cap,
    #308), cycle prune, dead-end sweep, soft-joint bridge -- on an already-parsed
    ``pcb`` (PCBData), and returns the cleanup as a PlaneCleanupDelta instead of
    touching any file. clean_plane_copper() (file front) and the GUI planes tab
    (live-board front) both call this, so the two CANNOT drift: a plane-cleanup
    fix lands in one place and both inherit it.

    The excluded passes are the ones a segment-level DELTA cannot express (via
    moves: #280/#281) or that need a routing write-list (phantom drop, width
    neck) -- neither applies to plane copper. microshift_max_shift = grid_step
    (not grid_step/2) because a plane-repair quantization graze can be a full
    grid cell (#308: on-grid track vs off-grid hole); each shift is still
    verified to clear all foreign copper and keep the net connected.

    ``board_edge_clearance`` is the copper-to-edge floor the board is graded at,
    which every pass that lays or moves copper here honours. It is required, not
    defaulted: a run that left it out graded its connectors at the track
    clearance alone and shipped them inside the edge clearance.
    """
    from cleanup_pipeline import run_post_route_cleanup

    names = set(plane_net_names)
    scope = {nid for nid, net in pcb.nets.items() if net.name in names}
    if not scope:
        return PlaneCleanupDelta([], [], [], 0)

    plane_results: list = []
    _cfg = plane_cleanup_config(pcb, clearance, grid_step, board_edge_clearance)
    _outcome = run_post_route_cleanup(
        plane_results, pcb, scope, _cfg,
        label='Plane ', phantom=False, via_nudge=False, neck=False,
        microshift_max_shift=grid_step,
        progress_callback=progress_callback)
    return PlaneCleanupDelta(
        connectors=[s for r in plane_results for s in (r.get('new_segments') or [])],
        segments_to_remove=list(_outcome.input_strip_segments),
        vias_to_remove=list(getattr(_outcome, 'input_strip_vias', None) or []),
        snapped=_outcome.counts.get('stub_gaps_snapped', 0))


def clean_plane_copper(output_file: str, plane_net_names, clearance: float,
                       grid_step: float, board_edge_clearance: float) -> Tuple[int, int]:
    """FILE front for the plane-copper cleanup: parse the plane tool's OUTPUT
    FILE, compute the cleanup delta via compute_plane_copper_cleanup (the shared
    board-level core), and rewrite the file (stripping removed segments/vias,
    appending connectors). Because the board here IS a fresh parse of the file,
    the board==file contract holds by construction. Returns ``(snapped, removed)``.

    The GUI planes tab applies the SAME delta to the live pcbnew board instead of
    a file -- see kicad_routing_plugin/planes_gui.py -- so CLI and GUI plane
    copper come out identical.
    """
    from kicad_parser import parse_kicad_pcb, board_uses_name_nets
    from kicad_writer import remove_segments_from_content, generate_segment_sexpr

    pcb = parse_kicad_pcb(output_file)
    with open(output_file, 'r', encoding='utf-8') as f:
        content = f.read()
    delta = compute_plane_copper_cleanup(pcb, plane_net_names, clearance, grid_step,
                                         board_edge_clearance)
    if delta.is_empty:
        return 0, 0

    n2n = getattr(pcb, 'net_id_to_name', {}) or {}
    v10 = board_uses_name_nets(content)
    if delta.segments_to_remove:
        content, _ = remove_segments_from_content(content, delta.segments_to_remove,
                                                  n2n if v10 else None)
    if delta.vias_to_remove:
        from plane_io import _remove_vias_at_positions
        content, _ = _remove_vias_at_positions(
            content, [(v.x, v.y) for v in delta.vias_to_remove],
            net_ids=[v.net_id for v in delta.vias_to_remove],
            net_names=[n2n.get(v.net_id) for v in delta.vias_to_remove])
    if delta.connectors:
        sexprs = [generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y),
                                         s.width, s.layer, s.net_id,
                                         n2n.get(s.net_id) if v10 else None)
                  for s in delta.connectors]
        lp = content.rfind(')')
        content = content[:lp] + '\n'.join(sexprs) + '\n' + content[lp:]
    with open(output_file, 'w', encoding='utf-8') as f:
        f.write(content)
    return delta.snapped, len(delta.segments_to_remove)


class CastellationRetractDelta(NamedTuple):
    """Endpoint moves for castellated landings, as a board-independent DELTA so
    the CLI (file rewrite) and GUI (live pcbnew board) apply the SAME retract.

    moves: List[(segment, end, new_x, new_y)] -- `end` is 'start' or 'end';
           the named endpoint of `segment` moves to (new_x, new_y).
    removed: [segment] -- the pieces between a moved end and where it stood.
    """
    moves: list
    removed: list = []

    @property
    def is_empty(self):
        return not self.moves and not self.removed


def compute_castellated_landing_retract(pcb, board_edge_clearance: float,
                                        margin: float = 0.02
                                        ) -> "CastellationRetractDelta":
    """Board-level core of the castellated-landing retract (run-6 fix 1.7).

    A castellated pad's copper deliberately straddles the outline, so the
    router's landing on its center sits ON the board edge -- and while the PAD
    is the fab's business (pad_prop_castellated), the TRACK is graded
    SEGMENT-BOARD-EDGE. Run 5 hand-trimmed those landings (two boards, values
    like y60.52/y80.48) every convergence lap. This computes the same trim:
    for each segment endpoint that lies inside a same-net castellated pad and
    closer to the outline than `board_edge_clearance + width/2 + margin`, pull
    the endpoint back ALONG the segment to the first point that clears -- capped
    at the pad's inner reach, so the landing always stays on pad copper and
    connectivity is preserved by the pad itself.

    Deliberately skipped: endpoints that coincide with other same-net copper
    endpoints (a joint inside the pad -- moving one side would open the joint),
    pads with residual rect tilt (the axis-aligned containment test would
    lie), and KiCad-locked or `sense:`-held tracks (`_locked`, #521/#1279):
    the file front strips a moved track and re-emits it under a new uuid,
    which took a held member out of its group and left the next parse
    refusing the branch. Measured against the real Edge.Cuts rings
    (check_drc's geometry), falling back to the bbox when the board has no
    usable outline.

    The ends in every other pad near the outline are `_ends_off_the_edge`'s.
    """
    from check_drc import board_edge_geometry, _point_to_rings_distance
    pads = [p for fp in pcb.footprints.values() for p in fp.pads
            if getattr(p, 'castellated', False) and abs(getattr(p, 'rect_rotation', 0.0)) < 1e-6]
    rings, _outer, _cutouts = board_edge_geometry(pcb.board_info, rect_ring=True)
    if not rings:
        return CastellationRetractDelta([])
    others, gone = _ends_off_the_edge(pcb, rings, board_edge_clearance, margin)
    if not pads:
        return CastellationRetractDelta(others, gone)

    by_net: Dict[int, list] = {}
    for p in pads:
        by_net.setdefault(p.net_id, []).append(p)

    # Joint map: how many same-net copper endpoints (segment ends, via centers)
    # sit at each rounded position.
    joints: Dict[tuple, int] = {}
    for s in pcb.segments:
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            k = (s.net_id, round(x, 3), round(y, 3))
            joints[k] = joints.get(k, 0) + 1
    for v in pcb.vias:
        k = (v.net_id, round(v.x, 3), round(v.y, 3))
        joints[k] = joints.get(k, 0) + 1

    def _pad_covers(pad, layer):
        return any(l == layer or l == '*.Cu' for l in pad.layers)

    def _inside(pad, x, y, eps=1e-6):
        return (abs(x - pad.global_x) <= pad.size_x / 2 + eps and
                abs(y - pad.global_y) <= pad.size_y / 2 + eps)

    moves = []
    for s in pcb.segments:
        cands = by_net.get(s.net_id)
        if not cands or _locked(s):
            continue
        for end, (x, y), (ox, oy) in (
                ('start', (s.start_x, s.start_y), (s.end_x, s.end_y)),
                ('end', (s.end_x, s.end_y), (s.start_x, s.start_y))):
            pad = next((p for p in cands
                        if _pad_covers(p, s.layer) and _inside(p, x, y)), None)
            if pad is None:
                continue
            required = board_edge_clearance + s.width / 2 + margin
            if _point_to_rings_distance(x, y, rings) >= required:
                continue
            if joints.get((s.net_id, round(x, 3), round(y, 3)), 0) > 1:
                continue  # a joint: moving only this side would open it
            length = math.hypot(ox - x, oy - y)
            if length < 1e-6:
                continue
            ux, uy = (ox - x) / length, (oy - y) / length
            # Exit distance of the pullback ray from the pad rect: the landing
            # must stay on pad copper.
            t_cap = length
            for delta, u, half in ((pad.global_x - x, ux, pad.size_x / 2),
                                   (pad.global_y - y, uy, pad.size_y / 2)):
                if abs(u) > 1e-9:
                    t_exit = (delta + math.copysign(half, u)) / u
                    t_cap = min(t_cap, max(0.0, t_exit))
            best = None
            t = 0.0
            while t <= t_cap + 1e-9:
                nx, ny = x + ux * t, y + uy * t
                if _point_to_rings_distance(nx, ny, rings) >= required:
                    best = (nx, ny)
                    break
                t += 0.01
            if best is None:
                # best effort: the pad's inner reach, if it actually helps
                nx, ny = x + ux * t_cap, y + uy * t_cap
                if _point_to_rings_distance(nx, ny, rings) > \
                        _point_to_rings_distance(x, y, rings) + 1e-9:
                    best = (nx, ny)
            if best is not None:
                moves.append((s, end, round(best[0], 4), round(best[1], 4)))
    return CastellationRetractDelta(moves + others, gone)


def _ends_off_the_edge(pcb, rings, board_edge_clearance, margin):
    """(moves, removed) as CastellationRetractDelta's, for the track ends that stand in a pad of their net, no half-hole one,
    nearer to the outline than the edge rule lets copper: each is taken back along its track to the first place far enough
    from it, over whole pieces that lie in the pad, and never out of the pad. A route ends on its pad's middle though that
    is closed to it, and the pad of a connector or of a part at the edge often reaches further in than its middle. An end
    with no such place, one where other tracks or a via of the net join, and a locked or held one stay."""
    import numpy as np
    import shapely
    from shapely.geometry import LineString, MultiLineString
    from check_drc import point_depth_in_pad
    edge = MultiLineString([LineString([*r, r[0]]) for r in rings if len(r) > 1])
    shapely.prepare(edge)
    pads = [(net_id, p) for net_id, ps in pcb.pads_by_net.items() for p in ps if net_id and p.size_x and p.size_y
            and not getattr(p, 'castellated', False) and p.pad_type != 'np_thru_hole']
    widest = max((s.width for s in pcb.segments if s.net_id), default=0.0)
    if not pads or not widest:
        return [], []
    off = shapely.distance(edge, shapely.points([(p.global_x, p.global_y) for _n, p in pads]))
    near = {}
    for (net_id, p), d in zip(pads, off):
        if d < board_edge_clearance + widest / 2 + math.hypot(p.size_x, p.size_y) / 2:
            near.setdefault(net_id, []).append(p)
    if not near:
        return [], []
    at, vias = {}, {(v.net_id, *_rk3(v.x, v.y)) for v in pcb.vias if v.net_id in near}
    for s in pcb.segments:
        if s.net_id in near:
            for q in {_rk3(s.start_x, s.start_y), _rk3(s.end_x, s.end_y)}:
                at.setdefault((s.net_id, s.layer, *q), []).append(s)
    moves, removed = [], []
    for (net_id, layer, x, y), its in list(at.items()):
        s = its[0]
        need = board_edge_clearance + s.width / 2
        if len(its) > 1 or (net_id, x, y) in vias or shapely.distance(edge, shapely.points(x, y)) >= need - 5e-4:
            continue
        pad = next((p for p in near[net_id] if (layer in p.layers or '*.Cu' in p.layers) and point_depth_in_pad(x, y, p) >= 1e-3), None)
        over, here = [], (x, y)
        while pad is not None and not _locked(s) and not getattr(s, 'arc', 0) and not getattr(s, 'graphic', False):
            a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
            end = 'start' if _rk3(*a) == here else 'end'
            (ax, ay), (bx, by) = (a, b) if end == 'start' else (b, a)
            n = max(int(math.hypot(bx - ax, by - ay) / 0.005), 1)
            t = np.linspace(0.0, 1.0, n + 1)
            way = np.column_stack([ax + (bx - ax) * t, ay + (by - ay) * t])
            within = next((k for k, q in enumerate(way) if point_depth_in_pad(*q, pad) < 1e-3), n + 1)
            clear = np.flatnonzero(shapely.distance(edge, shapely.points(way[:within])) >= board_edge_clearance + s.width / 2 + margin)
            if len(clear):
                q = way[clear[0]]
                if clear[0] == n:           # (at its other end: the piece goes, the next begins there)
                    over.append(s)
                else:
                    moves.append((s, end, round(float(q[0]), 4), round(float(q[1]), 4)))
                removed += over
                break
            here = _rk3(bx, by)
            on = at[(net_id, layer, *here)]
            if within <= n or len(on) != 2 or (net_id, *here) in vias:
                break
            over.append(s)
            s = next(o for o in on if o is not s)
    return moves, removed


def retract_castellated_landings(output_file: str,
                                 board_edge_clearance: float) -> int:
    """FILE front for the castellated-landing retract: parse the routed OUTPUT
    FILE, compute the endpoint moves via compute_castellated_landing_retract
    (the shared board-level core), and rewrite the file (each moved segment is
    stripped and re-emitted with the retracted endpoint). Returns the number of
    landings retracted. The GUI applies the SAME delta to the live pcbnew board
    (gui_utils.apply_castellated_landing_retract), so the two cannot drift."""
    from kicad_parser import parse_kicad_pcb, board_uses_name_nets
    from kicad_writer import remove_segments_from_content, generate_segment_sexpr

    pcb = parse_kicad_pcb(output_file)
    delta = compute_castellated_landing_retract(pcb, board_edge_clearance)
    if delta.is_empty:
        return 0
    with open(output_file, 'r', encoding='utf-8') as f:
        content = f.read()
    n2n = getattr(pcb, 'net_id_to_name', {}) or {}
    v10 = board_uses_name_nets(content)
    content, _ = remove_segments_from_content(
        content, [m[0] for m in delta.moves] + delta.removed, n2n if v10 else None)
    sexprs = []
    for s, end, nx, ny in delta.moves:
        sx, sy = (nx, ny) if end == 'start' else (s.start_x, s.start_y)
        ex, ey = (nx, ny) if end == 'end' else (s.end_x, s.end_y)
        sexprs.append(generate_segment_sexpr(
            (sx, sy), (ex, ey), s.width, s.layer, s.net_id,
            n2n.get(s.net_id) if v10 else None))
    lp = content.rfind(')')
    content = content[:lp] + '\n'.join(sexprs) + '\n' + content[lp:]
    with open(output_file, 'w', encoding='utf-8') as f:
        f.write(content)
    print(f"  Landings at the board's edge: {len(delta.moves)} track end(s) taken back in their pads out of the "
          f"edge-clearance zone" + (f", {len(delta.removed)} piece(s) gone" if delta.removed else ''))
    return len(delta.moves)


def _rk3(x, y):
    """Endpoint-coincidence key at the soft-joint rounding (1um)."""
    return (round(x, 3), round(y, 3))


def _arc_ends(segs) -> dict:
    """{(layer, point): the chord}: where the arcs among SEGS end (Segment.arc), the joints between the chords of one left out."""
    ends = {}
    for s in segs:
        if getattr(s, 'arc', 0):
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                ends.setdefault((s.arc, s.layer, _rk3(x, y)), []).append(s)
    return {at[1:]: its[0] for at, its in ends.items() if len(its) == 1}


def _put_back_to_arcs(kept, removed, vias, pads):
    """The other piece a pass over one net's tracks may not take out: the way from an end of an ARC that stays to the rest
    of the net. No pass takes an arc out (`_locked`), and a track that led to one and was taken for one way too many -- the
    edge that closes a loop, the one too near to another net -- left the arc a stub, which KiCad names as dangling. The
    pieces from there on to the first copper that stays, a via or a pad go back; an end that nothing held before gets none.
    Moves tracks from `removed` to `kept` only; returns both."""
    ends = _arc_ends(kept) if removed else None
    if not ends:
        return kept, removed
    kept, removed = list(kept), list(removed)

    def holds(layer, x, y, r, but=None):
        return (any(s.layer == layer and s is not but and _pt_seg_dist(x, y, s.start_x, s.start_y, s.end_x, s.end_y) <= 1e-3 for s in kept)
                or any(endpoint_reaches_via(x, y, r, v, (layer,)) for v in vias or ())
                or any(endpoint_reaches_pad(x, y, r, (layer,), p) for p in pads or ()))
    for (layer, at), chord in sorted(ends.items(), key=lambda e: e[0]):
        if holds(layer, *at, chord.width / 2.0, but=chord):
            continue
        came, todo = {at: None}, [at]           # a point -> (the point before it on the way, the piece between)
        for here in todo:
            found = None
            for s in removed:
                a, b = _rk3(s.start_x, s.start_y), _rk3(s.end_x, s.end_y)
                there = b if a == here else a if b == here else None
                if s.layer != layer or there is None or there in came:
                    continue
                came[there] = here, s
                todo.append(there)
                if holds(layer, *there, s.width / 2.0):
                    found = there
                    break
            if found is not None:
                back = []
                while came[found]:
                    found, s = came[found]
                    back.append(s)
                kept += back
                removed = [s for s in removed if not any(s is b for b in back)]
                break
    return kept, removed


def _put_back_joints(kept, removed, vias, pads):
    """What a pass over one net's tracks may not take out: what leads to an arc
    (`_put_back_to_arcs`), and a piece that joined two others and leaves both,
    with nothing else joining them end to end.

    A pass that asks only whether the net still holds together lets such a
    piece go however it came to look at it, for the caps of the two still
    overlap: as a loop (its two ends fall into one node), as a link of a dead
    end's chain, as debris. So every pass that takes tracks out hands its
    answer through here, and there is no length below which a joint does not
    count: a step of a few um at 45 degrees, from an end off the grid to the
    track that goes on from it, is what holds the two together. (One that moves
    the two together, as the weld in add_route_to_pcb_data does, needs none.)

    A chain of such pieces goes back, of two alike one, and none that leads
    from a track to itself: laid along it, it joins nothing, and its end is
    taken for a joint. Where one via or pad holds all the ends it joined, that
    is their joint, and the piece may go. Moves tracks from `removed` to `kept`
    only; returns both."""
    kept, removed = _put_back_to_arcs(kept, removed, vias, pads)
    small = [r for r in removed if math.hypot(r.end_x - r.start_x, r.end_y - r.start_y)
             < max(r.width or 0.0, COINCIDENCE_TOL)]
    if not small:
        return kept, removed
    from collections import defaultdict
    from connectivity import strict_joint_roots
    from geometry_utils import UnionFind
    roots, layers = strict_joint_roots(kept, vias, pads), {r.layer for r in small}
    ends, bodies = defaultdict(set), defaultdict(list)
    for k in kept:
        if k.layer in layers:
            bodies[k.layer].append(k)
            for x, y in ((k.start_x, k.start_y), (k.end_x, k.end_y)):
                ends[(k.layer, _rk3(x, y))].add(roots[id(k)])
    chains, links = UnionFind(), {}
    for r in small:
        a, b = ((r.layer, _rk3(x, y)) for x, y in ((r.start_x, r.start_y), (r.end_x, r.end_y)))
        chains.union(a, b)
        links[id(r)] = r, a, b
    met = defaultdict(lambda: (set(), []))              # a chain -> the parts it touches, where
    laid = UnionFind()                                  # what is one piece: a part and the points on it
    for r, a, b in links.values():
        for (layer, (x, y)) in (a, b):
            on = ends.get((layer, (x, y))) or {
                roots[id(k)] for k in bodies[layer]
                if _pt_seg_dist(x, y, k.start_x, k.start_y, k.end_x, k.end_y) <= 1e-3}
            if on:
                parts, at = met[chains.find(a)]
                parts |= on
                at.append((x, y, (r.width or 0.0) / 2.0, layer))
                for part in on:
                    laid.union((layer, (x, y)), part)
    back = set()
    for chain, (parts, at) in met.items():
        if len(parts) > 1 and not any(
                all(endpoint_reaches_via(x, y, rad, v, (la,)) for x, y, rad, la in at)
                for v in vias or ()) and not any(
                all(endpoint_reaches_pad(x, y, rad, (la,), p) for x, y, rad, la in at)
                for p in pads or ()):
            back.add(chain)
    if not back:
        return kept, removed
    go = []
    for r, a, b in links.values():
        if chains.find(a) in back and laid.find(a) != laid.find(b):
            laid.union(a, b)
            go.append(r)
    ids = {id(r) for r in go}
    return list(kept) + go, [r for r in removed if id(r) not in ids]


def _soft_joint_pairs(segs, vias, pads, min_gap=None):
    """Canonical set of SOFT-JOINT pairs among ``segs``: same-layer degree-1
    free ends (not anchored on a same-net via/pad) whose round end caps overlap
    without the endpoints being coincident. Each pair is a frozenset of two
    (layer, rounded-point) keys, so pair sets from different segment subsets of
    the same net are directly comparable. ``min_gap`` raises the smallest gap
    that counts (default SOFT_JOINT_MIN_GAP); COINCIDENCE_TOL asks for the
    joints check_drc COUNTS, a smaller gap being only its warning. ``vias``
    and ``pads`` may come by place (geometry_utils.ByPlace), from whoever asks
    of the same ones again and again."""
    from collections import defaultdict
    from routing_constants import SOFT_JOINT_MIN_GAP
    if min_gap is None:
        min_gap = SOFT_JOINT_MIN_GAP
    from check_drc import point_to_pad_distance

    def anchored(x, y, layer, width):
        """Does this end's own COPPER reach a same-net via barrel or pad?

        Shared predicate (connectivity.endpoint_reaches_*). This function and
        check_drc's soft-joint detector MUST agree -- this pass repairs what
        that one reports -- and they did not: a pad was credited by its CENTRE
        while a via was credited by its RADIUS, so two ordinary stubs landing
        on one pad were "dangling" and this pass bridged them with a segment
        laid across copper both ends already touched (#722).
        """
        r = (width or 0.0) / 2.0
        if not at:                      # (by place, from the first free end on)
            at.extend((by_place(vias), by_place(pads)))
        near = max(r, COINCIDENCE_TOL), (x, y)
        return (any(endpoint_reaches_via(x, y, r, v, (layer,)) for v in at[0].near(*near))
                or any(endpoint_reaches_pad(x, y, r, (layer,), p) for p in at[1].near(*near)))

    at = []
    deg = span_endpoint_degree(segs)   # stacked copies count once (#1550)
    dangles = defaultdict(list)  # layer -> [(key, x, y, width, is_graphic)]
    seen = set()
    for s in segs:
        for (x, y) in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            key = (s.layer, _rk3(x, y))
            if deg[key] != 1 or key in seen:
                continue
            if anchored(x, y, s.layer, s.width):
                continue
            seen.add(key)
            dangles[s.layer].append((key, x, y, s.width,
                                     getattr(s, 'graphic', False), id(s)))
    pairs = set()
    for layer, ends in dangles.items():
        for i in range(len(ends)):
            ki, xi, yi, wi, gi, oi = ends[i]
            for j in range(i + 1, len(ends)):
                kj, xj, yj, wj, gj, oj = ends[j]
                if oi == oj:
                    # #672: the two ends of ONE segment are not a joint --
                    # the segment itself connects them. A lone sub-cap
                    # sliver (a 0.02mm bridge whose neighbours were ripped
                    # or pruned) used to pair with ITSELF here, which made
                    # _restore_soft_joint_bridges read a clean removal as
                    # "created a soft joint" and put a dead neighbour back.
                    continue
                if gi and gj:
                    # Art meets art: nothing anyone can act on (#337 forbids
                    # touching it), and check_weird/check_drc drop the same
                    # pair. A MIXED pair is kept -- the track end is real.
                    continue
                gap = math.hypot(xi - xj, yi - yj)
                if min_gap < gap < (wi + wj) / 2.0 - 1e-6:
                    pairs.add(frozenset((ki, kj)))
    return pairs


def _tail_past_a_tee(pair, segs, fixed):
    """Where one end of a _soft_joint_pairs pair is the tail of a track that the
    other end's track leaves on its centre line: (the first track, whether the
    tail is its start, the point where the two meet), else None, or where the
    first track's id is one of `fixed`, which may not be cut."""
    (layer, a), (_layer, b) = sorted(pair)      # (a set's own order is another one in every process)

    def of(end):
        for s in segs:
            if s.layer == layer:
                for start, x, y in ((True, s.start_x, s.start_y), (False, s.end_x, s.end_y)):
                    if _rk3(x, y) == end:
                        yield s, start, (x, y)
    for tail, on in ((a, b), (b, a)):
        for host, start, _at in of(tail):
            for tee, _start, at in of(on):
                if host is not tee and id(host) not in fixed and not getattr(host, 'graphic', False) and _pt_seg_dist(
                        *at, host.start_x, host.start_y, host.end_x, host.end_y) <= COINCIDENCE_TOL:
                    return host, start, at
    return None


def _restore_soft_joint_bridges(kept, removed, vias, pads, cuts=None, fixed=()):
    """Restrictive guard for the copper-removal passes (issue #319): put back any
    just-removed segment whose removal CREATED a new SOFT JOINT anywhere on the
    net -- two dangling free ends (degree-1, not on a via/pad) held together only
    by cap overlap.

    sweep_dead_ends / prune_redundant_cycles gate removals on the OVERLAP
    connectivity model, which counts cap overlap as "still connected" and so
    happily deletes the coincident bridge between two pieces (butterstick DQ5's
    escape<->tap link). Generalized from the original both-endpoints-of-the-
    removed-segment shape: the confirmed glasgow B1 mechanism is a removal that
    turns a NEIGHBOUR endpoint into a degree-1 dangle which then cap-overlaps a
    THIRD dangle elsewhere on the net -- the old guard missed it, which is why
    mirroring the sweep into pcb_data used to let close_soft_joints plant a
    butterfly bridge. Soft joints that existed BEFORE the removals (router-born)
    never trigger a restore -- repairing those is close_soft_joints' job.

    This pass NEVER removes copper -- it only moves segments back from
    ``removed`` to ``kept`` -- so it cannot regress connectivity or change any
    connectivity definition anywhere; it just stops the subtractive passes from
    manufacturing a soft joint. Returns updated ``(kept, removed)``.

    ``cuts``: a caller's list, for one that cuts a track short. Where a route
    left an escape on its body, a tenth of a millimetre before a corner, what
    is left behind the corner's dead track is a tail past an exact joint, and
    that joint is no soft one: it goes into the list as _tail_past_a_tee gives
    it, for the caller to cut the tail off; not where the track's id is one of
    ``fixed``. Without it all the track behind the corner came back, 4 mm for
    that tenth.
    """
    if not removed:
        return kept, removed
    kept, removed = _put_back_joints(kept, removed, vias, pads)
    vias, pads = by_place(vias), by_place(pads)         # (asked of again and again)
    baseline = _soft_joint_pairs(list(kept) + list(removed), vias, pads)
    for _ in range(len(removed)):
        new_pairs = _soft_joint_pairs(kept, vias, pads) - baseline
        if cuts is not None:
            tails = {p: _tail_past_a_tee(p, kept, fixed) for p in sorted(new_pairs, key=sorted)}
            cuts[:] = [t for t in tails.values() if t]
            new_pairs = {p for p in new_pairs if not tails[p]}
        if not new_pairs:
            break
        hot = {key for pair in new_pairs for key in pair}
        restored = False
        for r in list(removed):
            if ((r.layer, _rk3(r.start_x, r.start_y)) in hot
                    or (r.layer, _rk3(r.end_x, r.end_y)) in hot):
                # Restoring r re-anchors the dangle (its degree rises above 1),
                # dissolving the new pair. r's other end may re-add a dangle,
                # but any pair that one forms was already in the baseline.
                kept.append(r)
                removed.remove(r)
                restored = True
                break
        if not restored:
            break  # gap not attributable to these removals; leave it
    return kept, removed


def sweep_dead_ends(results, pcb_data: PCBData, scope_net_ids=None,
                    protect_net_ids=None,
                    tol: float = None,
                    keep_input_copper: bool = False,
                    cut_tails: bool = False) -> Tuple[int, int, List[Segment]]:
    """Final whole-net dead-end sweep, after routing has settled (issue #84).

    the per-commit self-intersection clean (removed #159) used to fix
    self-intersections (its short-appendix trim was removed in #148 as redundant
    with this sweep), so dead ends survive on nets that otherwise route
    100% and pass DRC + connectivity: a tap tail superseded by a rip-and-reroute,
    a spur left when a blocker was ripped, and -- the dominant source -- fanout /
    escape stubs from earlier pipeline stages that a net routed away from or never
    completed. This prunes each in-scope net's FULL board copper once via
    prune_dead_end_segments, so original (input-file) dead copper is reached too,
    not only this run's new copper.

    Removed copper is split by origin:
      * segments/vias produced by this run (present in ``results``) are dropped
        from the write-list in place;
      * original input-file segments are returned so the caller can strip them
        from the output (the writer otherwise copies the input verbatim).

    ``scope_net_ids`` limits the sweep to the nets this run was asked to route
    (so untouched planes / excluded nets are never altered); None sweeps every net
    with copper. ``keep_input_copper`` makes original input-file copper read-only:
    it still anchors degree / T-junction / connectivity decisions (as
    ``anchor_segments``) but is never a removal candidate — for chained flows
    whose earlier stages author escape stubs that a later run must still see.

    ``cut_tails``: a track left with a short tail past the point where another
    leaves it is cut there (_restore_soft_joint_bridges' ``cuts``): one of the
    run in place, one of the input replaced by a shortened copy in ``results``.

    Returns ``(segments_removed, vias_removed, original_segments_to_remove)``.
    """
    from collections import defaultdict
    from dataclasses import replace

    if tol is None:
        from connectivity import COINCIDENCE_TOL
        tol = COINCIDENCE_TOL  # #320: the one strict coincidence tolerance

    routed_seg_ids = set()
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_ids.add(id(s))

    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            segs_by_net[s.net_id].append(s)

    all_zones = getattr(pcb_data, 'zones', []) or []
    removed_routed_ids = set()
    original_to_remove = []
    tailed = []             # input tracks cut short: their copies
    kept_segs_by_net = {}
    for net_id, net_segs in segs_by_net.items():
        # Nets with UNFINISHED pads keep everything: their "dead ends" are
        # the landing sites the next chain step (or the #468 restore, or a
        # rescue) routes to. The sweep's own docstring says it prunes stubs
        # a net "never completed" -- for a net still failed this run that is
        # exactly the copper a later pass needs, and sweeping it each step
        # ERODED failed nets across a chain (the #473 USB_D_N trunk decay:
        # rip gaps -> fragments graded dead -> swept -> next step starts
        # with less copper, repeat).
        _protected = bool(protect_net_ids and net_id in protect_net_ids)
        if _protected:
            kept_segs_by_net[net_id] = net_segs
            continue
        vias = [v for v in pcb_data.vias if v.net_id == net_id]
        pads = pcb_data.pads_by_net.get(net_id, [])
        zones = [z for z in all_zones if z.net_id == net_id]
        _zcv = None
        _zfa = None
        if zones:
            from check_connected import make_real_fill_validator
            _fvb = {}
            _zcv = make_real_fill_validator(pcb_data, net_id,
                                            shared_buckets=_fvb)
            _zfa = make_model_fill_anchor(
                pcb_data, net_id,
                fallback=make_real_fill_validator(pcb_data, net_id,
                                                  margin=0.02,
                                                  shared_buckets=_fvb))
        anchor = []
        if keep_input_copper:
            # Input copper is read-only: anchor it (counts for degree/T-junction/
            # connectivity in the pruner) instead of offering it as a candidate.
            anchor = [s for s in net_segs if id(s) not in routed_seg_ids]
            net_segs = [s for s in net_segs if id(s) in routed_seg_ids]
        # KiCad-locked copper anchors the same way, always (#1261), and so do
        # copper graphics (#337): a drawn coil has a free end, and pruned from
        # there it took the track that joins it to its net along.
        immutable = [s for s in net_segs if _locked(s) or getattr(s, 'graphic', False)]
        if immutable:
            anchor = anchor + immutable
            _im = {id(s) for s in immutable}
            net_segs = [s for s in net_segs if id(s) not in _im]
        kept, removed = _safe_prune_net(net_id, net_segs, vias, pads, zones,
                                        anchor_segments=anchor or None,
                                        zone_credit_validator=_zcv,
                                        fill_anchor_validator=_zfa,
                                        aggressive=True, tol=tol,
                                        pcb_data=pcb_data)
        # #319: never delete a coincident bridge and leave a soft joint.
        fixed, cuts = {id(s) for s in anchor}, [] if cut_tails else None
        kept, removed = _restore_soft_joint_bridges(list(kept) + anchor, removed,
                                                    vias, pads, cuts=cuts, fixed=fixed)
        for host, start, (x, y) in cuts or ():
            if id(host) not in routed_seg_ids:
                original_to_remove.append(host)
                kept = [s for s in kept if s is not host]
                host = replace(host)
                kept.append(host)
                tailed.append(host)
            if start:
                host.start_x, host.start_y = x, y
            else:
                host.end_x, host.end_y = x, y
        kept_segs_by_net[net_id] = kept
        for s in removed:
            if id(s) in routed_seg_ids:
                removed_routed_ids.add(id(s))
            else:
                original_to_remove.append(s)

    if removed_routed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_routed_ids]

    # Drop routed vias left unsupported by the pruning: no kept same-net segment
    # endpoint and no pad lands on them. Original vias are left in place (their
    # dead-end segment, if any, would have anchored on them and not been removed).
    removed_via_ids = set()
    for net_id, kept in kept_segs_by_net.items():
        pad_pts = []
        for p in pcb_data.pads_by_net.get(net_id, []):
            px = getattr(p, 'global_x', getattr(p, 'x', 0.0))
            py = getattr(p, 'global_y', getattr(p, 'y', 0.0))
            psize = max(getattr(p, 'size_x', 0.5), getattr(p, 'size_y', 0.5))
            pad_pts.append((px, py, psize))
        endpoints = []
        for s in kept:
            endpoints.append((s.start_x, s.start_y))
            endpoints.append((s.end_x, s.end_y))
        for r in results:
            for v in r.get('new_vias') or []:
                if v.net_id != net_id or id(v) in removed_via_ids:
                    continue
                # PHYSICAL-attach test, not endpoint coincidence (#320): a
                # segment lands on a via when its endpoint is inside the via
                # barrel copper (radius), same as the pad test below uses the
                # pad size. Grading this at the 0.02 chaining tol trimmed a
                # LOAD-BEARING via whose track endpoint sat ~30um off-center
                # (glasgow Z0: via + 7 segs dropped, pad stranded).
                _v_reach = max(getattr(v, 'size', 0.0) / 2.0, 0.05)
                supported = any(math.hypot(v.x - ex, v.y - ey) < _v_reach for ex, ey in endpoints) \
                    or any(math.hypot(v.x - px, v.y - py) < ps / 2 + 0.05 for px, py, ps in pad_pts)
                if not supported:
                    removed_via_ids.add(id(v))
    if removed_via_ids:
        # The physical-attach heuristic is a proxy and has dropped a LOAD-
        # BEARING via before (glasgow Z0, patched by widening reach -- but any
        # endpoint past _v_reach still trips it). VERIFY per net with the
        # authoritative connectivity check, exactly like prune_redundant_cycles:
        # if dropping a net's "unsupported" vias splits it or strands a pad,
        # keep that net's vias (a floating via is cosmetic; a broken net is
        # not, #329 audit).
        from check_connected import check_net_connectivity
        for net_id, kept in kept_segs_by_net.items():
            net_vias_all, _seen = [], set()
            for v in [v for v in pcb_data.vias if v.net_id == net_id] + \
                     [v for r in results for v in (r.get('new_vias') or []) if v.net_id == net_id]:
                if id(v) not in _seen:
                    _seen.add(id(v))
                    net_vias_all.append(v)
            drop = [v for v in net_vias_all if id(v) in removed_via_ids]
            if not drop:
                continue
            pads = pcb_data.pads_by_net.get(net_id, [])
            zones = [z for z in all_zones if z.net_id == net_id]
            _zcv3 = None
            if zones:
                from check_connected import make_real_fill_validator
                _zcv3 = make_real_fill_validator(pcb_data, net_id)
            before = check_net_connectivity(net_id, kept, net_vias_all, pads,
                                            zones, zone_credit_validator=_zcv3,
                                            pcb_data=pcb_data)
            keep_v = [v for v in net_vias_all if id(v) not in removed_via_ids]
            after = check_net_connectivity(net_id, kept, keep_v, pads, zones,
                                           zone_credit_validator=_zcv3,
                                           pcb_data=pcb_data)
            if (before.get('connected') and not after.get('connected')) or \
               len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or \
               (after.get('num_components') or 1) > (before.get('num_components') or 1):
                for v in drop:
                    removed_via_ids.discard(id(v))
        for r in results:
            vias = r.get('new_vias')
            if vias:
                r['new_vias'] = [v for v in vias if id(v) not in removed_via_ids]

    # Uniform mutation contract (#319): mirror the removals into pcb_data so
    # that after this pass -- like after every other cleanup pass -- pcb_data IS
    # the board that will be written, and everything downstream
    # (close_soft_joints' endpoint degrees, the board-vs-file ledger) reads
    # truth instead of pre-sweep fiction. Two failure paths were found here
    # (the glasgow_revC B1 regression) and are both fixed at the source:
    #   (1) the #220/#284 stale-input strip read live pcb_data as "the final
    #       board" and over-removed load-bearing input copper -- it now
    #       references a frozen, object-copied pre-cleanup snapshot
    #       (route.py freeze hook in the cleanup pipeline);
    #   (2) close_soft_joints would bridge the gaps the sweep opened (glasgow:
    #       a 24.8um bridge on /IO_Banks/Z4_P), perturbing the board the next
    #       chain step starts from (rip-reroute butterfly) -- now prevented at
    #       the source: the generalized _restore_soft_joint_bridges guard above
    #       restores ANY removal that would create a new soft joint (including
    #       the neighbour-dangle shape that caused B1), so the sweep cannot
    #       open a gap for close to see in the first place.
    orig_ids = {id(s) for s in original_to_remove}
    if removed_routed_ids or orig_ids:
        pcb_data.segments = [s for s in pcb_data.segments
                             if id(s) not in removed_routed_ids and id(s) not in orig_ids]
    if removed_via_ids:
        pcb_data.vias = [v for v in pcb_data.vias if id(v) not in removed_via_ids]

    segs_removed = len(removed_routed_ids) + len(original_to_remove) - len(tailed)
    if tailed:
        pcb_data.segments.extend(tailed)
        results.append({'new_segments': tailed, 'new_vias': [], 'cleanup': 'dead_end_tail'})
    return segs_removed, len(removed_via_ids), original_to_remove


def _via_support_layers(v, segs, pads, zones, copper_layers):
    """Copper layers on which same-net copper actually reaches the via
    barrel: segments (body distance, not endpoint coincidence), pads
    (plated barrel credits the whole span; SMD its own copper layers),
    zone polygons. A via supported on <=1 layer of its span joins
    nothing -- KiCad's own `via_dangling` rule."""
    from check_weird import _via_span
    span = _via_span(v, copper_layers)
    r = (getattr(v, 'size', 0.6) or 0.6) / 2.0
    sup = set()
    for s in segs:
        if s.layer in span and s.layer not in sup and _pt_seg_dist(
                v.x, v.y, s.start_x, s.start_y,
                s.end_x, s.end_y) < r + s.width / 2 - 1e-6:
            sup.add(s.layer)
    for p in pads:
        if getattr(p, 'pad_type', '') == 'np_thru_hole':
            continue
        if p.drill and p.drill > 0:
            on = set(span)
        else:
            pl = set(p.layers or [])
            on = set(span) if any('*' in L for L in pl) else (span & pl)
        if not on or on <= sup:
            continue
        px = getattr(p, 'global_x', 0.0)
        py = getattr(p, 'global_y', 0.0)
        ps = max(getattr(p, 'size_x', 0.5), getattr(p, 'size_y', 0.5))
        if math.hypot(v.x - px, v.y - py) < ps / 2 + r:
            sup |= on
    if zones:
        from check_connected import point_in_polygon
        for z in zones:
            if z.layer in span and z.layer not in sup and point_in_polygon(
                    v.x, v.y, z.polygon):
                sup.add(z.layer)
    return sup & span


def trim_net_stub_debris(pcb_data: PCBData, net_id: int, result, config,
                         swap_vias=None, vias_only=False, swap_segments=None):
    """In-loop stub-debris trim: the moment a net's route COMMITS, prune
    the branches of its own pre-existing stub tree the route left unused
    -- and any via those branches leave DANGLING (same-net copper on <=1
    layer of its span).

    Timing is the point (#622): sweep_dead_ends does this board-wide but
    runs in the post-route cleanup, AFTER every net has routed -- so an
    orphaned fanout tail, and worse its via barrel (which blocks every
    layer), holds its space against ALL later nets and is only swept
    when nobody can use it anymore. This runs between
    add_route_to_pcb_data and update_net_obstacles_after_routing, so the
    freed cells never enter the recomputed obstacle cache and the very
    NEXT net can route through them. Measured motive (allwinner DDR
    microscope): a member attaching at its ball orphans its escape stub;
    the tail plus the ball via then blocked the under-field channels its
    own siblings needed.

    Safety mirrors sweep_dead_ends: per-segment connectivity-validated
    prune (_safe_prune_net), soft-joint restore, graphics and LOCKED
    copper anchored (never removed), and via drops verified by a whole-
    net before/after connectivity check (locked vias exempt). Mutates
    pcb_data and the result's write-lists in place; input copper removed
    here leaves the written output via the #220/#284 stale-input strip,
    whose reference snapshot freezes later (at cleanup); in
    --keep-input-copper runs (config._keep_input_copper) input copper is
    read-only. Returns (segments_removed, vias_removed).

    `vias_only` runs the DANGLING-VIA pass WITHOUT the stub prune. It is NOT
    USED, and the reason is worth keeping: it was written to let MULTIPOINT nets
    trim their dangling vias, on the argument that the exemption protects stubs
    (Phase-3 landing sites) and a via is not one. THAT ARGUMENT IS WRONG and the
    corpus said so -- on glasgow_revC, one pass from an identical input went from
    2 open nets to 5, and the log shows one net losing 8 vias at once. On a
    multipoint net the via IS where a later Phase-3 tap lands, and
    `_via_support_layers(...) <= 1` measures support BEFORE those taps arrive --
    so a via that is legitimately half-connected at trim time reads as dangling.
    The exemption is load-bearing exactly as the original author wrote it.

    The DRC symptom that motivated this is real and still open (see below); it
    needs a remedy that runs AFTER Phase 3, not an in-loop trim.

    Measured on glasgow_revC: a multipoint net kept a via carrying copper on
    B.Cu only, 50 um from its own functional via, against a 250 um hole-to-hole
    rule -- a real DRC violation. The board-wide sweep does not catch it either:
    sweep_dead_ends never calls _via_support_layers and never removes input
    vias, which is the whole reason this in-loop pass exists.

    `swap_vias` is the run's stub-layer-swap via list (`state.all_swap_vias`),
    and it MUST be passed or this pass ships DRC violations. The output writer
    emits vias from TWO sources -- each result's `new_vias`, and that list --
    and a swap via also lives in `pcb_data.vias`. Dropping it from `pcb_data`
    alone frees its cells in the obstacle map while the writer still emits it
    from `all_swap_vias`: a later net routes through the vacated space and the
    via reappears beside the new track. Measured on tinytapeout_qfn: 10 of 34
    swap vias were freed here and every one was still written (a "ghost" -- in
    the file, absent from the board model), producing 12 Via<->Seg clearance
    violations on a board that graded clean before this pass existed. The
    `vias_to_remove` writer channel cannot help: it strips vias from the
    verbatim copy of the INPUT file, so it never reaches copper this run
    appended. The list is filtered IN PLACE because the writer holds the same
    list object.

    `swap_segments` is the run's `all_swap_segments` (swap reuse-connectors
    and fine-escape stubs), the writer's second SEGMENT source, and the same
    ghost applies: a stub dropped from `pcb_data.segments` alone frees its
    cells while the writer still emits it, and a neighbour net routes onto
    the still-written end (shorts and clearance violations in the file).
    Filtered in place for the same reason as `swap_vias`.
    """
    pads = pcb_data.pads_by_net.get(net_id, [])
    if not pads:
        return 0, 0
    net_segs = [s for s in pcb_data.segments if s.net_id == net_id]
    net_vias = [v for v in pcb_data.vias if v.net_id == net_id]
    if not net_segs and not net_vias:
        return 0, 0
    zones = [z for z in (getattr(pcb_data, 'zones', []) or [])
             if z.net_id == net_id]
    _zcv = None
    _zfa = None
    if zones:
        from check_connected import make_real_fill_validator
        _fvb = {}
        _zcv = make_real_fill_validator(pcb_data, net_id, shared_buckets=_fvb)
        _zfa = make_model_fill_anchor(
            pcb_data, net_id,
            fallback=make_real_fill_validator(pcb_data, net_id, margin=0.02,
                                              shared_buckets=_fvb))
    from connectivity import COINCIDENCE_TOL as _tol
    _keep_input = bool(getattr(config, '_keep_input_copper', False))
    _new_seg_ids = {id(s) for s in (result.get('new_segments') or [])}
    _new_via_ids = {id(v) for v in (result.get('new_vias') or [])}
    anchor = [s for s in net_segs
              if getattr(s, 'graphic', False) or _locked(s)
              or (_keep_input and id(s) not in _new_seg_ids)]
    prunable = [s for s in net_segs if id(s) not in {id(a) for a in anchor}]
    if vias_only:
        # Multipoint: keep every stub (Phase-3 landing sites); vias below only.
        kept, removed = list(net_segs), []
    else:
        kept, removed = _safe_prune_net(net_id, prunable, net_vias, pads, zones,
                                        anchor_segments=anchor or None,
                                        zone_credit_validator=_zcv,
                                        fill_anchor_validator=_zfa,
                                        aggressive=True, tol=_tol,
                                        pcb_data=pcb_data)
        kept, removed = _restore_soft_joint_bridges(list(kept) + anchor, removed,
                                                    net_vias, pads)
        removed = [s for s in removed if not getattr(s, 'graphic', False)
                   and not _locked(s)]
    kept_all = [s for s in net_segs
                if id(s) not in {id(x) for x in removed}]

    # Dangling-via pass over the post-prune copper. Locked vias exempt.
    copper_layers = pcb_data.board_info.copper_layers or ['F.Cu', 'B.Cu']
    via_candidates = [
        v for v in net_vias
        if not _locked(v)
        and not (_keep_input and id(v) not in _new_via_ids)
        and len(_via_support_layers(v, kept_all, pads, zones,
                                    copper_layers)) <= 1]
    if via_candidates:
        from check_connected import check_net_connectivity
        keep_v = [v for v in net_vias
                  if id(v) not in {id(c) for c in via_candidates}]
        before = check_net_connectivity(net_id, kept_all, net_vias, pads,
                                        zones, zone_credit_validator=_zcv,
                                        pcb_data=pcb_data)
        after = check_net_connectivity(net_id, kept_all, keep_v, pads, zones,
                                       zone_credit_validator=_zcv,
                                       pcb_data=pcb_data)
        if (before.get('connected') and not after.get('connected')) or \
           len(after.get('disconnected_pads') or []) > \
           len(before.get('disconnected_pads') or []) or \
           (after.get('num_components') or 1) > \
           (before.get('num_components') or 1):
            via_candidates = []

    if not removed and not via_candidates:
        return 0, 0
    rm_seg_ids = {id(s) for s in removed}
    rm_via_ids = {id(v) for v in via_candidates}
    if rm_seg_ids:
        pcb_data.segments = [s for s in pcb_data.segments
                             if id(s) not in rm_seg_ids]
        segs = result.get('new_segments')
        if segs:
            result['new_segments'] = [s for s in segs
                                      if id(s) not in rm_seg_ids]
        if swap_segments:
            _n0 = len(swap_segments)
            swap_segments[:] = [s for s in swap_segments
                                if id(s) not in rm_seg_ids]
            if len(swap_segments) < _n0:
                print(f"    stub-debris trim: {_n0 - len(swap_segments)} "
                      f"swap segment(s) stripped (no ghost)")
    if rm_via_ids:
        pcb_data.vias = [v for v in pcb_data.vias if id(v) not in rm_via_ids]
        vias = result.get('new_vias')
        if vias:
            result['new_vias'] = [v for v in vias if id(v) not in rm_via_ids]
        # The writer's OTHER via source (see `swap_vias` in the docstring).
        # In place: the writer holds this same list object.
        if swap_vias:
            swap_vias[:] = [v for v in swap_vias if id(v) not in rm_via_ids]
    return len(rm_seg_ids), len(rm_via_ids)


#: #1063: ONE per-net segment cap for the strict removability model, shared by
#: the removal pass (collapse_strict_redundant) and the checker (check_weird's
#: removable-segment and redundant-cycle scans). It used to be 400 here and 500
#: there, so a net of 401-500 segments was graded removable and never cleaned.
#: Above it both leave the net alone -- the model costs O(units x graph) per
#: round -- and the checker names what it skipped (its --thorough lifts the
#: cap for a slow diagnostic scan only).
STRICT_REMOVAL_MAX_SEGS = 500

#: The copper close_soft_joints lays to FIRM a joint, by its results tag. The
#: final strict collapse runs after close (#1063) and never takes these back
#: (#319): a soft-joint bridge is the joint's only coincident copper, and a
#: terminal web connector is what lifts a narrow pad joint to the floor. Its
#: third kind, the via->pad bridge (#470), is ordinary copper to the collapse:
#: it closes a loop through the via it firms (esp_prog /D_N: a direct F.Cu
#: path beside a B.Cu detour through two vias), and the model breaks that loop
#: like any other -- through the via branch when those vias can go, else
#: through the bridge; and where a trace already runs through both via and pad
#: the bridge is the only redundant copper there (watchy RESE: a 0.25 bridge
#: laid over a 0.0889 trace). A via-centre bridge (#1583) is redundant to
#: connectivity by construction -- the via already holds the end -- and is
#: there for KiCad's length measure, so the collapse never takes it back.
CLOSE_SOFT_JOINT_KINDS = frozenset({'soft_joint_bridge', 'terminal_web_connector',
                                    'via_centre_bridge'})


def _rk_node(layer, x, y):
    """Endpoint node key: layer + 1um-rounded point (the soft-joint rounding)."""
    return (layer, round(x, 3), round(y, 3))


#: (mm) What a distance may be past a bound and be at it: the middles of pads and the ends of tracks lie on grids of 5 and 50 um, so many a distance is the
#: bound to the last digit of a float, which is not the same in the file as in the plugin.
AT_BOUND = 1e-6
#: (mm) A track that ends no farther than this from the middle line of another of its net ends on it: a micron of the file's either way
JOINED = 0.002
#: (mm) A track that ends in a pad no farther than this from its middle ends as good as in it: the piece that would lead it on is a crumb.
MIDDLE_NEAR = 0.05 + AT_BOUND
#: ...and one that ends farther off is led on in the pad by this many pieces at most, an elbow; more are a wiggle.
MIDDLE_PIECES = 2


def corners_in_middle(corners, x, y, layer=None) -> list:
    """The corners among CORNERS (points rounded to a micron; nodes of _rk_node
    where a LAYER is given) that are as good as the middle (x, y) of a pad: no
    farther off than clean_angles.ASIDE, but for that rounding, the nearest
    first. The middle itself may lie anywhere between two microns."""
    from clean_angles import ASIDE
    n, head = int(ASIDE * 1000) + 2, (layer,) if layer is not None else ()
    xs, ys = ([round((round(c * 1000) + i) / 1000, 3) for i in range(-n, n + 1)] for c in (x, y))
    near = [(round(math.dist((a, b), (x, y)), 6), (*head, a, b)) for a in xs for b in ys if (*head, a, b) in corners]
    return [q for d, q in sorted(near) if d <= ASIDE + 0.75e-3]


def pieces_to_middles(segs, vias, pads, copper_layers, within: float = MIDDLE_NEAR) -> dict:
    """{index into SEGS: the nodes its tracks come from}: the pieces of a net's
    tracks that lead a track on to the middle of one of its PADS or VIAS inside
    that copper: MIDDLE_PIECES of them at most, and into a pad only from farther
    than MIDDLE_NEAR beside the middle; and one that runs through the middle,
    from a track on either side. Into a via one leads from its rim, too, from
    a corner where the track touches the via by its side alone: the removal
    test takes that for a joint, and without the piece it would be the only
    one. A pad's middle is what lies no farther than WITHIN from it, and the
    middle of a via that covers it: a track that ends there is left there. A
    bit from the middle to nowhere, or between two points that are both as good
    as the middle of a pad, leads nothing on; one from the side of a track that
    goes by does, and comes from that track's ends, and so does one from a pad
    beside it. A node is _rk_node's."""
    from collections import defaultdict
    from check_drc import point_depth_in_pad
    ends_at, nodes, starts, near_by, layers_at = defaultdict(list), [], defaultdict(list), defaultdict(list), defaultdict(set)
    cell = lambda n: (n[0], int(n[1] // 1), int(n[2] // 1))                                                  # noqa: E731
    for i, s in enumerate(segs):
        nodes.append((_rk_node(s.layer, s.start_x, s.start_y), _rk_node(s.layer, s.end_x, s.end_y)))
        for n in nodes[-1]:
            ends_at[n].append(i)
        starts[cell(nodes[-1][0])].append(i)
    for n in ends_at:
        near_by[cell(n)].append(n)
        layers_at[cell(n)[1:]].add(n[0])
    side = max((s.width for s in segs), default=0.0) / 2.0
    spots = [(v.x, v.y, 0.0, (getattr(v, 'size', 0.6) or 0.6) / 2.0 + side, lambda x, y, s, v=v: math.hypot(x - v.x, y - v.y)
              <= (getattr(v, 'size', 0.6) or 0.6) / 2.0 + max(s.width / 2.0 - AT_BOUND, AT_BOUND)) for v in vias]
    spots += [(p.global_x, p.global_y, MIDDLE_NEAR, math.hypot(p.size_x, p.size_y) / 2.0, lambda x, y, _s, p=p: point_depth_in_pad(x, y, p) > AT_BOUND)
              for p in pads if p.size_x and p.size_y]
    out, vias_at = {}, ByPlace(vias)
    for cx, cy, near, reach, inside in spots:
        off = lambda n, cx=cx, cy=cy: math.hypot(n[1] - cx, n[2] - cy)                                       # noqa: E731
        good = within + 0.75e-3 if near else 0.75e-3                                                         # (a node is rounded to a micron)
        around = [(gx, gy) for gx in range(int((cx - reach) // 1), int((cx + reach) // 1) + 1) for gy in range(int((cy - reach) // 1), int((cy + reach) // 1) + 1)]
        there = set().union(*(layers_at.get(g, ()) for g in around))
        for layer in copper_layers:
            if layer not in there:
                continue
            for i in [i for g in around for i in starts.get((layer, *g), ())]:
                a, b = nodes[i]
                if min(off(a), off(b)) > max(near, good) and _pt_seg_dist(cx, cy, *a[1:], *b[1:]) <= good and inside(*a[1:], segs[i]) and inside(*b[1:], segs[i]):
                    out[i] = tuple(n for n in (a, b) if len(ends_at[n]) > 1)
            middles = sorted((off(n), n) for g in around for n in near_by.get((layer, *g), ()) if off(n) <= good or near and any(
                math.hypot(v.x - n[1], v.y - n[2]) <= 0.75e-3 and off((0, v.x, v.y)) <= (getattr(v, 'size', 0.6) or 0.6) / 2.0 for v in vias_at.near(0.0, n[1:])))
            for middle, first in [(m, i) for _d, m in middles for i in ends_at[m]]:
                at, i, way, seen = middle, first, [], set()
                while len(way) < MIDDLE_PIECES and i not in seen:
                    seen.add(i)
                    a, b = nodes[i]
                    far = b if a == at else a
                    if a == b or not inside(far[1], far[2], segs[i]):
                        break
                    if off(far) > good:
                        way.append((i, far))
                    on = [k for k in ends_at[far] if k != i]
                    if len(on) != 1:
                        break
                    at, i = far, on[0]
                if not way or off(way[-1][1]) <= near - 0.75e-3:
                    continue                        # (as near as whoever leads it on asks, but for that rounding)
                last, own = way[-1][1], {i for i, _far in way}
                by = () if len(ends_at[last]) > 1 else [n for k, n in enumerate(nodes) if k not in own and n[0][0] == layer
                                                       and _pt_seg_dist(*last[1:], *n[0][1:], *n[1][1:]) <= COINCIDENCE_TOL]
                if by or len(ends_at[last]) > 1 or any((layer in p.layers or '*.Cu' in p.layers) and point_depth_in_pad(*last[1:], p) > AT_BOUND
                                                       >= point_depth_in_pad(cx, cy, p) for p in pads):
                    out.update((i, (far,)) for i, far in way)
                    if by:
                        out[way[-1][0]] = tuple(q for n in by for q in n)
    return {i: ns for i, ns in out.items() if ns}


class _RemovalUnit(NamedTuple):
    segs: Tuple[int, ...]   # segment indices into the model's net_segs
    vias: Tuple[int, ...]   # pass-through via indices the unit carries away


class StrictRemovalModel:
    """THE removability predicate (#1063), shared by collapse_strict_redundant
    (which deletes what it accepts) and check_weird (which reports what it
    accepts), so the checker can never call copper removable that the
    delete-only pass keeps.

    A removal -- a set of segments plus the vias they leave joining nothing --
    is accepted only when ALL of these hold on one net:

      * STRICT graph (#322): segment widths clamped to COINCIDENCE_TOL, so
        tracks join only where coincident, at T-junctions, inside a pad's
        exact outline, or inside a via barrel (#1045: a track end inside the
        barrel is copper, not a cap-overlap graze). A via joins a pad only
        with its CENTRE in the pad -- an off-centre via-in-pad grazing the
        outline is a joint KiCad accepts but not one a removal may lean on
        (the 0708d lesson). On a layer a pad's unconnected-layer mode removes,
        only its HOLE joins (pad_unflashed_layers: KiCad flashes no copper
        there otherwise, so an end left in the annulus is open). Every pad
        stays in ONE component and no pad-less copper island appears
        (num_copper_components);
      * PHYSICAL graph (real widths and barrels, the same hole rule) keeps
        every pad connected (a branch carrying an overlap-credited pad
        connection stays whole);
      * no via this pass may not drop gets WORSE in check_weird's via grading
        (joins >= 2 layers -> dangling, or dangling -> floating). A droppable
        via (this run's own, unlocked) that does is removed WITH the segments,
        and is graded as gone in every test here;
      * no NEW dangling end: an endpoint the removal leaves at degree 1 must
        still reach a pad, a remaining via, or another track's body -- the
        pass never leaves debris for a sweep it may not be followed by;
      * no NEW soft joint (#319: _soft_joint_pairs, the guard every
        subtractive pass runs), and no NEW narrow pad joint (#416: a terminal
        whose cap meets its pad through a web under ``web_floor``, the
        board's connection_width floor -- check_weird's narrow-pad-joint);
      * no NEW shallow pad joint: a terminal left ending on a same-net pad
        must lie at least a quarter of its width inside the pad's outline (a
        pad narrower than the track is not graded: no end fits inside it, and
        its joint is the cap's overlap). KiCad grades an end ON the outline
        joined, so the graphs above
        credit it, but the joint is a sliver: an in-pad wiggle running from
        the pad edge to an off-grid pad centre (a 0.35 x 2 mm SO-DIMM finger)
        was removed whole and left the route ending exactly on the outline,
        0.1 mm off the centreline;
      * no pad let go (_pad_let_go): one that what goes ran into is still
        entered by the middle of a kept track, or by a via's. The strict graph
        takes what comes within COINCIDENCE_TOL of a pad for joined: a track
        that passed a pad's corner by 0.012 mm so let the one go that ended in
        its middle, and 0.04 mm of overlap held the pin;
      * no NEW KiCad-dangling joint (check_weird.kicad_dangling_end, #1793):
        an end the no-dangle test credits because it lies on another track's
        body is still one KiCad's DRC reports dangling when that track counts
        for the other end. Removing one leg of a loop left that leg's last
        short track lying in the surviving track's copper so; the loop now
        loses another branch instead;
      * on a net a skew rule grades or a .kicad_dru length rule binds
        (``keep_centre_stubs``, cleanup_pipeline._centre_stub_net_ids), no
        kept via that a track on a layer reached AT ITS CENTRE is left
        reached there only by track ends off it (#1798: _centre_lost_vias).
        A rim-to-centre stub (the via-centre bridge close_soft_joints lays,
        #1235) is what KiCad's length DRC measures the run into the via by;
        without it the track ends on the rim, the net measures a via radius
        shorter and the barrel may go uncharged -- a matched pair failed its
        recorded skew after an all-nets step collapsed one. On any other net
        the stub is copper no grade reads, and it stays removable;
      * on such a net no run is cut shorter inside the pad it ends in
        (_pad_end_lost): a leg of a pair turns onto its lane within its pad,
        and is matched to its partner as it lies;
      * with ``keep_middles``, no track is left ending beside the middle of
        the pad or the via it was led on to (_middle_lost), which is what
        lies no farther than that many mm from a pad's. The last look at
        a finished board leads the tracks there, and check_weird, which
        grades that board, calls such a piece no superfluous copper either.

    Candidates are unlocked, non-graphic track segments outside
    ``readonly_ids``. They are tried in UNITS: every single segment, and every
    unbranched run -- segments chained through plain degree-2 vertices or
    through a droppable via that carries nothing else -- so a superseded
    detour leaves as a whole instead of being peeled end-in across rounds.

    A net is gradable (``valid``) only when it has >= 2 pads, a candidate, and
    is already ONE strict component: on a strictly split net 'connectivity
    unchanged' could license removing load-bearing copper on the broken side.
    Zoned nets are the caller's to skip (the zone-outline model over-credits).
    ``readonly_ids`` and ``droppable_via_ids`` are sets of object ids.
    """

    MAX_ROUNDS = 12

    def __init__(self, net_id, net_segs, net_vias, net_pads, copper_layers=None,
                 readonly_ids=frozenset(), droppable_via_ids=frozenset(),
                 web_floor: float = 0.0, keep_centre_stubs: bool = False,
                 keep_middles: float = 0.0):
        import copy as _copy
        from collections import defaultdict
        from check_connected import check_net_connectivity, analyze_conn_excluding
        from check_weird import net_seg_reach, via_support_parts

        self.net_id = net_id
        self.keep_centre_stubs = bool(keep_centre_stubs)
        self.segs = list(net_segs)
        self.vias = list(net_vias)
        self.pads = list(net_pads)
        self.copper_layers = list(copper_layers or ['F.Cu', 'B.Cu'])
        self.valid = False
        ro = set(readonly_ids or ())
        self.candidates = [i for i, s in enumerate(self.segs)
                           if not getattr(s, 'graphic', False)
                           and not _locked(s)
                           and id(s) not in ro]
        self._cand_set = set(self.candidates)
        if not self.candidates or len(self.pads) < 2:
            return

        tol = COINCIDENCE_TOL
        clamped = []
        for s in self.segs:
            c = _copy.copy(s)
            c.width = min(c.width, tol)
            clamped.append(c)
        r = check_net_connectivity(net_id, clamped, self.vias, self.pads, [],
                                   return_graph=True, via_in_pad_margin=tol,
                                   unflashed_hole_only=True)
        g = r.get('graph')
        if not g or not g.get('pad_ids'):
            return
        base = analyze_conn_excluding(g, ())
        if base['num_components'] != 1 or base['disconnected_pads']:
            return
        rp = check_net_connectivity(net_id, self.segs, self.vias, self.pads, [],
                                    return_graph=True, unflashed_hole_only=True)
        gp = rp.get('graph')
        if not gp:
            return
        self._g, self._gp = g, gp
        self._analyze = analyze_conn_excluding
        self._base_copper = base.get('num_copper_components', 1)
        self._base_phys_disc = len(analyze_conn_excluding(gp, ())['disconnected_pads'])

        # Each question below is about one place: the net's copper by place, and the how manieth each track and via is
        self._tracks_at, self._vias_at, self._pads_at = ByPlace(self.segs), ByPlace(self.vias), ByPlace(self.pads)
        self._nth = {id(it): k for its in (self.segs, self.vias) for k, it in enumerate(its)}

        # --- via grading: check_weird.via_support_parts, the checker's model --
        dropp = set(droppable_via_ids or ())
        self._droppable = {j for j, v in enumerate(self.vias)
                           if id(v) in dropp and not _locked(v)}
        self._via_span = []
        self._via_fixed = []
        self._via_by_layer = []
        self._seg_vias = defaultdict(set)
        reach_of = net_seg_reach(self.segs) if self.vias else None
        for j, v in enumerate(self.vias):
            span, fixed, by_seg = via_support_parts(v, self.segs, self._pads_at, [],
                                                    self.copper_layers, reach_of)
            by_layer = defaultdict(set)
            for i, L in by_seg.items():
                by_layer[L].add(i)
                self._seg_vias[i].add(j)
            self._via_span.append(set(span))
            self._via_fixed.append(frozenset(fixed))
            self._via_by_layer.append(dict(by_layer))
        # #1798: per via, per layer, the segments with an end ON the via's
        # centre (connectivity.VIA_CENTRE_TOL, #1235's definition of 'on').
        # See _centre_lost_vias. _centre_far: (via, segment) -> for a centred
        # segment whose OTHER end also lies on the via's copper (a stub from
        # the centre out to the rim), which of its two ends (its index in
        # _seg_nodes) that is.
        from connectivity import VIA_CENTRE_TOL
        self._via_centred = []
        self._centre_far = {}
        for j, v in enumerate(self.vias):
            reach = (getattr(v, 'size', 0.6) or 0.6) / 2.0
            centred = defaultdict(set)
            for L, ss in self._via_by_layer[j].items():
                for i in ss:
                    s = self.segs[i]
                    d0 = math.hypot(s.start_x - v.x, s.start_y - v.y)
                    d1 = math.hypot(s.end_x - v.x, s.end_y - v.y)
                    if min(d0, d1) <= VIA_CENTRE_TOL:
                        centred[L].add(i)
                        if VIA_CENTRE_TOL < max(d0, d1) < \
                                reach + s.width / 2 - 1e-6:
                            self._centre_far[(j, i)] = 0 if d0 > d1 else 1
            self._via_centred.append(dict(centred))

        # --- endpoint nodes: degree, dangle guard, unit chaining --------------
        self._len = [math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
                     for s in self.segs]
        self._node_ends = defaultdict(list)   # node -> [segment index, ...]
        self._seg_nodes = []
        for i, s in enumerate(self.segs):
            a = _rk_node(s.layer, s.start_x, s.start_y)
            b = _rk_node(s.layer, s.end_x, s.end_y)
            self._node_ends[a].append(i)
            self._node_ends[b].append(i)
            self._seg_nodes.append((a, b))
        self._leads_on = pieces_to_middles(self.segs, self.vias, self.pads, self.copper_layers, keep_middles) if keep_middles else {}
        self._soft_base = _soft_joint_pairs(self.segs, self._vias_at, self._pads_at)
        self._kd_base = {}          # segment index -> flagged on the board as is
        self._web_floor = float(web_floor or 0.0)
        self.valid = True

    # ---- via grading ------------------------------------------------------
    def _via_support_n(self, j, excl_segs):
        sup = set(self._via_fixed[j])
        for L, ss in self._via_by_layer[j].items():
            if L not in sup and any(i not in excl_segs for i in ss):
                sup.add(L)
        return len(sup)

    def _worsened_vias(self, E, prev_E):
        """Vias whose check_weird grade (joins >= 2 layers / dangling /
        floating) removing E makes WORSE than removing prev_E did. Returns
        (the droppable ones, whether a non-droppable one worsened)."""
        worse, blocked = set(), False
        touched = set()
        for i in E:
            if i not in prev_E:
                touched |= self._seg_vias.get(i, set())
        for j in touched:
            if len(self._via_span[j]) < 2:
                continue
            before = min(self._via_support_n(j, prev_E), 2)
            after = min(self._via_support_n(j, E), 2)
            if after < before:
                if j in self._droppable:
                    worse.add(j)
                else:
                    blocked = True
        return worse, blocked

    def _middle_lost(self, E, prev_E):
        """Does removing E leave a kept track ending beside the middle of a pad
        or a via that a piece in E led it on to?"""
        return any(k not in E for i in E if i not in prev_E and i in self._leads_on
                   for n in self._leads_on[i] for k in self._node_ends[n])

    def _pad_end_lost(self, E, prev_E):
        """Does removing E cut a kept track shorter inside the pad it ends in:
        a piece, or several in a row, that lie in that pad's copper and join
        one place of kept track alone? The net stays whole, and is as much
        shorter; its partner, whose track turns outside its own pad, is not.
        A piece between two tracks that both stand in the pad is no end."""
        seen = set()
        for i in E:
            if i in prev_E or i in seen:
                continue
            chain, todo, kept = {i}, [i], set()
            while todo:
                for n in self._seg_nodes[todo.pop()]:
                    for k in self._node_ends[n]:
                        if k not in E:
                            kept.add(n)
                        elif k not in chain:
                            chain.add(k)
                            todo.append(k)
            seen |= chain
            if len(kept) == 1 and any(
                    all(endpoint_reaches_pad(x, y, COINCIDENCE_TOL, (s.layer,), p, unflashed_hole_only=True)
                        for s in (self.segs[k] for k in chain)
                        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))) for p in self.pads):
                return True
        return False

    def _centre_lost_vias(self, E, prev_E, D):
        """Does removing E leave a kept via reached on a layer by track
        copper, but no longer by a track END at its centre, where one was
        (#1798)? KiCad's length DRC measures a run into a via by the stretch
        that ends at (10.0.3) or is clipped to (10.0.4+) the centre, and only
        a run whose end lies INSIDE the via pad is clipped: the rim-to-centre
        stub close_soft_joints lays for an off-centre end (#1235) leaves its
        track ending on the rim, so removing the stub keeps connectivity but
        shortens the net by a via radius and can drop the barrel from the
        length. Such a removal is refused. Removing every track the via has
        on that layer is not this case (the via grading above owns it).

        Another track end staying at the centre does not make up for a
        removed stub. A fanned-out part's pad-to-via track ends at the centre
        of its via, and a pair leaving that via on the same layer joins it
        there through a stub of its own: removing that stub left the pad's
        track at the centre and the pair's track ending on the rim, a via
        radius shorter. So a removal is also refused when it newly takes such
        a stub -- a centred segment whose far end lies on the via's copper --
        while a kept track still ends at that far end and no kept segment
        runs from there to the centre. A centred track whose far end lies
        off the via is not a stub: removing it takes no track's way into
        the centre."""
        touched = set()
        for i in E:
            if i not in prev_E:
                touched |= self._seg_vias.get(i, set())
        for j in touched:
            if j in D:
                continue
            for L, centred in self._via_centred[j].items():
                if all(i in E for i in centred) and \
                        not all(i in prev_E for i in centred) and \
                        any(i not in E for i in self._via_by_layer[j].get(L, ())):
                    return True
                for i in centred:
                    far = self._centre_far.get((j, i))
                    if far is None or i not in E or i in prev_E:
                        continue
                    mates = [k for k in self._node_ends[self._seg_nodes[i][far]]
                             if k != i and k not in E]
                    if mates and not any(k in centred for k in mates):
                        return True
        return False

    # ---- anchoring: check_weird's dangling-end definition -------------------
    def _end_anchored(self, i, x, y, E, D):
        s = self.segs[i]
        half = (s.width or 0.0) / 2.0
        for v in self._vias_at.near(half, (x, y)):
            j = self._nth[id(v)]
            if j in D or s.layer not in self._via_span[j]:
                continue
            if math.hypot(x - v.x, y - v.y) < (getattr(v, 'size', 0.6) or 0.6) / 2 + half:
                return True
        for p in self._pads_at.near(max(half, COINCIDENCE_TOL), (x, y)):
            if endpoint_reaches_pad(x, y, half, (s.layer,), p,
                                    unflashed_hole_only=True):
                return True
        tol = COINCIDENCE_TOL
        ends = ((s.start_x, s.start_y), (s.end_x, s.end_y))
        for o in self._tracks_at.near(max(tol, 0.025), (x, y)):
            k = self._nth[id(o)]
            if k == i or k in E or o.layer != s.layer:
                continue
            if any((abs(o.start_x - ax) < tol and abs(o.start_y - ay) < tol) or
                   (abs(o.end_x - ax) < tol and abs(o.end_y - ay) < tol)
                   for ax, ay in ends):
                continue  # a fold onto its own chain neighbour is no T (#209)
            dx, dy = o.end_x - o.start_x, o.end_y - o.start_y
            L2 = dx * dx + dy * dy
            if L2 < 1e-9:
                continue
            t = ((x - o.start_x) * dx + (y - o.start_y) * dy) / L2
            if not lands_on_interior(t, L2, tol):              # #1186
                continue
            if math.hypot(x - (o.start_x + t * dx), y - (o.start_y + t * dy)) < \
                    max(tol, (o.width or 0.0) / 2 + 0.025):
                return True
        return False

    def _is_dangle(self, node, E, D):
        rest = [i for i in self._node_ends[node] if i not in E]
        if len(rest) != 1:
            return False
        i = rest[0]
        s = self.segs[i]
        x, y = ((s.start_x, s.start_y) if self._seg_nodes[i][0] == node
                else (s.end_x, s.end_y))
        return not self._end_anchored(i, x, y, E, D)

    def _narrow_terminal(self, node, E):
        """check_weird's narrow-pad-joint test (#416) on the one end left at
        ``node`` once E is gone: a terminal whose cap meets a same-net pad only
        through a web thinner than the board's min-track floor. The model
        refuses to CREATE one -- which is also what keeps it off the web
        connectors close_soft_joints lays to cure exactly this."""
        if self._web_floor <= 0:
            return False
        rest = [i for i in self._node_ends[node] if i not in E]
        if len(rest) != 1:
            return False
        i = rest[0]
        s = self.segs[i]
        if getattr(s, 'graphic', False):
            return False
        r = (s.width or 0.0) / 2.0
        e = self._web_floor / 2.0
        if r < e - 1e-9:
            return False
        if self._seg_nodes[i][0] == node:
            ex, ey, nx, ny = s.start_x, s.start_y, s.end_x, s.end_y
        else:
            ex, ey, nx, ny = s.end_x, s.end_y, s.start_x, s.start_y
        from check_drc import point_to_pad_distance
        from routing_utils import _to_pad_frame
        target = None
        for pad in self._pads_at.near(r, (ex, ey)):
            if getattr(pad, 'shape', None) not in ('rect', 'roundrect', 'oval',
                                                   'circle'):
                continue
            if not pad.size_x or not pad.size_y:
                continue
            if not (s.layer in pad.layers or any('*' in L for L in pad.layers)):
                continue
            if point_to_pad_distance(ex, ey, pad) < r - 1e-6:
                target = pad
                break
        if target is None:
            return False
        elx, ely = _to_pad_frame(ex, ey, target)
        nlx, nly = _to_pad_frame(nx, ny, target)
        if _is_round_pad(target):
            is_neck, _ = circular_pad_web_shortfall(
                elx, ely, target.size_x / 2.0, r, e)
        else:
            is_neck, _ = terminal_pad_web_shortfall(
                nlx, nly, elx, ely, target.size_x / 2.0, target.size_y / 2.0,
                r, e)
        if not is_neck:
            return False
        from types import SimpleNamespace
        view = SimpleNamespace(
            segments=[x for k, x in enumerate(self.segs) if k not in E],
            pads_by_net={self.net_id: self.pads})
        return terminal_web_neck_exact(view, self.net_id, s.layer, ex, ey,
                                       self._web_floor) is not False

    def _shallow_terminal(self, node, E):
        """Does the one end left at ``node`` once E is gone stop short in its
        pad: on a same-net pad's copper (cap touching it) but less than a
        quarter of the track width inside the outline? A quarter, not the
        half-width: an end that deep is no graze, and #1063's control (a 0.1 mm
        tail cut back to 0.04 mm inside a flashed pad) stays removable. A pad
        narrower than the track (twice its centre's depth under the width) is
        not graded: no end fits inside it, and the cap's overlap is its joint
        (#1519's 0.05 mm pads beside an off-grid edge rely on the collapse
        removing the stubs that reach their centres). An end inside a via's
        copper is the via's joint, not the pad's."""
        rest = [i for i in self._node_ends[node] if i not in E]
        if len(rest) != 1:
            return False
        s = self.segs[rest[0]]
        if getattr(s, 'graphic', False):
            return False
        r = (s.width or 0.0) / 2.0
        ex, ey = ((s.start_x, s.start_y) if self._seg_nodes[rest[0]][0] == node
                  else (s.end_x, s.end_y))
        for v in self._vias_at.near(0.0, (ex, ey)):
            if math.hypot(ex - v.x, ey - v.y) < (getattr(v, 'size', 0.6) or 0.6) / 2:
                return False
        from check_drc import point_depth_in_pad
        best = None
        for pad in self._pads_at.near(r, (ex, ey)):
            if not pad.size_x or not pad.size_y:
                continue
            if not (s.layer in pad.layers or any('*' in L for L in pad.layers)):
                continue
            d = point_depth_in_pad(ex, ey, pad)
            if d < -r:
                continue
            if 2.0 * point_depth_in_pad(pad.global_x, pad.global_y, pad) < 2.0 * r - 1e-6:
                continue
            short = d < r / 2.0 - 1e-6
            best = short if best is None else (best and short)
        return bool(best)

    def _pad_let_go(self, E, D, prev_E):
        """Does removing E leave a pad that a track of it ran into without the middle of any kept track or via in its copper? A
        pad narrower than the track is not graded, as in _shallow_terminal, and a bit that lies in the pad and touches nothing that stays
        held it to nothing."""
        from check_drc import point_depth_in_pad, segment_to_pad_copper_distance
        from geometry_utils import point_to_segment_distance, segment_to_segment_distance, via_on_layer
        line = lambda s: (s.start_x, s.start_y, s.end_x, s.end_y)                       # noqa: E731
        beside = lambda s: ((s.width or 0.0) / 2.0, (s.start_x, s.start_y), (s.end_x, s.end_y))     # noqa: E731
        # (what stays of the tracks and vias near a place)
        tracks = lambda *at: [o for o in self._tracks_at.near(*at) if self._nth[id(o)] not in E]    # noqa: E731
        vias = lambda *at: [v for v in self._vias_at.near(*at) if self._nth[id(v)] not in D]        # noqa: E731
        led = lambda s, p: min(point_depth_in_pad(s.start_x, s.start_y, p), point_depth_in_pad(s.end_x, s.end_y, p)) < -1e-6 or any(     # noqa: E731
            o.layer == s.layer and segment_to_segment_distance(*line(s), *line(o)) < ((s.width or 0.0) + (o.width or 0.0)) / 2.0
            for o in tracks(*beside(s))) or any(
            via_on_layer(v, s.layer) and point_to_segment_distance(v.x, v.y, *line(s)) < ((v.size or 0.0) + (s.width or 0.0)) / 2.0
            for v in vias(*beside(s)))
        on = lambda s, p: s.layer in p.layers or any('*' in L for L in p.layers)        # noqa: E731
        for s in (self.segs[i] for i in E if i not in prev_E):
            for p in self._pads_at.near(0.0, *beside(s)[1:]):
                if not p.size_x or not p.size_y or not on(s, p) or segment_to_pad_copper_distance(*line(s), p) > 1e-6 or \
                        2.0 * point_depth_in_pad(p.global_x, p.global_y, p) < (s.width or 0.0) - 1e-6:
                    continue
                x0, y0, x1, y1 = copper_box(p)
                here = 0.0, (x0, y0), (x1, y1)
                if not any(on(o, p) and segment_to_pad_copper_distance(*line(o), p) <= 1e-6 for o in tracks(*here)) and \
                        not any(point_depth_in_pad(v.x, v.y, p) >= -1e-6 for v in vias(*here)) and led(s, p):
                    return True
        return False

    def _dangle_ok(self, E, D, prev_E, prev_D):
        nodes = set()
        for i in E:
            if i not in prev_E:
                nodes.update(self._seg_nodes[i])
        for j in D:
            if j in prev_D:
                continue
            v = self.vias[j]
            reach = (getattr(v, 'size', 0.6) or 0.6) / 2
            for s in self._tracks_at.near(reach, (v.x, v.y)):
                i = self._nth[id(s)]
                if i in E:
                    continue
                for (x, y), n in zip(((s.start_x, s.start_y), (s.end_x, s.end_y)),
                                     self._seg_nodes[i]):
                    if math.hypot(x - v.x, y - v.y) < reach + (s.width or 0) / 2:
                        nodes.add(n)
        for n in nodes:
            if self._is_dangle(n, E, D) and not self._is_dangle(n, prev_E, prev_D):
                return False
            if self._narrow_terminal(n, E) and not self._narrow_terminal(n, prev_E):
                return False
            if self._shallow_terminal(n, E) and not self._shallow_terminal(n, prev_E):
                return False
        # #1161: removed copper narrows a terminal's web wherever it sat in
        # the exact test's window, not only at its own ends -- an in-pad
        # wiggle widening a neighbouring end's joint is a different unit.
        # Re-test every terminal end on a removed segment's layer within
        # TERMINAL_WEB_RADIUS of it (vias are not in the web union).
        if self._web_floor > 0:
            gone = [self.segs[i] for i in E if i not in prev_E]
            for i, s in enumerate(self.segs):
                if i in E or getattr(s, 'graphic', False):
                    continue
                for (x, y), n in zip(((s.start_x, s.start_y), (s.end_x, s.end_y)),
                                     self._seg_nodes[i]):
                    if n in nodes or not any(
                            g.layer == s.layer and point_to_segment_distance(
                                x, y, g.start_x, g.start_y, g.end_x, g.end_y)
                            < TERMINAL_WEB_RADIUS for g in gone):
                        continue
                    nodes.add(n)
                    if self._narrow_terminal(n, E) and \
                            not self._narrow_terminal(n, prev_E):
                        return False
        return True

    # ---- the predicate ------------------------------------------------------
    def trial(self, prev_E, prev_D, unit_segs, unit_vias=()):
        """Grade removing ``unit_segs`` (and the pass-through ``unit_vias``) on
        top of an already-accepted state (prev_E segments, prev_D vias).
        Returns (ok, E, D): the removed-segment and dropped-via index sets
        after the removal (the previous ones when refused)."""
        prev_E, prev_D = frozenset(prev_E), frozenset(prev_D)
        if any(i not in self._cand_set for i in unit_segs):
            return False, prev_E, prev_D
        if any(j not in self._droppable for j in unit_vias):
            return False, prev_E, prev_D
        E = prev_E | frozenset(unit_segs)
        worse, blocked = self._worsened_vias(E, prev_E)
        if blocked:
            return False, prev_E, prev_D
        D = prev_D | frozenset(worse) | frozenset(unit_vias)
        if self.keep_centre_stubs and (self._centre_lost_vias(E, prev_E, D) or self._pad_end_lost(E, prev_E)):
            return False, prev_E, prev_D
        if self._middle_lost(E, prev_E):
            return False, prev_E, prev_D
        t = self._analyze(self._g, E, D)
        if t['num_components'] != 1 or t['disconnected_pads']:
            return False, prev_E, prev_D
        if t.get('num_copper_components', 1) > self._base_copper:
            return False, prev_E, prev_D
        tp = self._analyze(self._gp, E, D)
        if len(tp['disconnected_pads']) > self._base_phys_disc:
            return False, prev_E, prev_D
        if not self._dangle_ok(E, D, prev_E, prev_D):
            return False, prev_E, prev_D
        kept = [s for i, s in enumerate(self.segs) if i not in E]
        kept_v = [v for j, v in enumerate(self.vias) if j not in D] if D else self._vias_at
        if _soft_joint_pairs(kept, kept_v, self._pads_at) - self._soft_base:
            return False, prev_E, prev_D
        if self._new_kicad_dangling(E, D) or self._pad_let_go(E, D, prev_E):
            return False, prev_E, prev_D
        return True, E, D

    def _new_kicad_dangling(self, E, D):
        """Does removing the tracks ``E`` and the vias ``D`` flag a kept track KiCad-dangling that is not
        flagged on the board as it came (#1793)? Only a track with an end
        within reach of removed copper on its layer can change verdict: the
        predicate reads the touchers of its two ends."""
        from check_weird import kicad_dangling_end
        gone = [self.segs[i] for i in E]
        beside = {self._nth[id(o)] for g in gone for o in self._tracks_at.near((g.width or 0) / 2.0, (g.start_x, g.start_y), (g.end_x, g.end_y))}
        for i in sorted(beside - E):
            s = self.segs[i]
            if getattr(s, 'graphic', False):
                continue
            reach = (s.width or 0) / 2.0
            if not any(g.layer == s.layer and point_to_segment_distance(
                    x, y, g.start_x, g.start_y, g.end_x, g.end_y)
                    <= reach + (g.width or 0) / 2.0 + 1e-6
                    for g in gone
                    for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))):
                continue
            at = max(reach, COINCIDENCE_TOL), (s.start_x, s.start_y), (s.end_x, s.end_y)
            tracks, vias, pads = (its.near(*at) for its in (self._tracks_at, self._vias_at, self._pads_at))
            if kicad_dangling_end(s, [o for o in tracks if self._nth[id(o)] not in E], [v for v in vias if self._nth[id(v)] not in D], pads, [],
                                  self.copper_layers) is None:
                continue
            if i not in self._kd_base:
                self._kd_base[i] = kicad_dangling_end(s, tracks, vias, pads, [], self.copper_layers) is not None
            if not self._kd_base[i]:
                return True
        return False

    # ---- units ------------------------------------------------------------
    def _pass_through_via(self, j):
        """A droppable via that joins exactly two candidate segments' ENDS and
        nothing else (no pad or zone, no other track through its barrel): an
        unbranched run continues through it, and leaves with it."""
        if j not in self._droppable or self._via_fixed[j]:
            return None
        v = self.vias[j]
        reach_segs = set()
        for ss in self._via_by_layer[j].values():
            reach_segs |= ss
        if len(reach_segs) != 2 or not reach_segs <= self._cand_set:
            return None
        ends = []
        r = (getattr(v, 'size', 0.6) or 0.6) / 2
        for i in sorted(reach_segs):
            s = self.segs[i]
            for pos, (x, y) in enumerate(((s.start_x, s.start_y), (s.end_x, s.end_y))):
                if math.hypot(x - v.x, y - v.y) < r + (s.width or 0) / 2:
                    ends.append((i, pos))
        if len(ends) != 2 or ends[0][0] == ends[1][0]:
            return None
        return ends

    def units(self):
        """Every candidate as a single, plus every unbranched run of >= 2
        (or one carrying a pass-through via)."""
        partner = {}
        for n, idxs in self._node_ends.items():
            if len(idxs) != 2 or idxs[0] == idxs[1]:
                continue
            if not all(i in self._cand_set for i in idxs):
                continue
            layer, x, y = n
            half = max((self.segs[k].width or 0) for k in idxs) / 2
            if any(endpoint_reaches_pad(x, y, half, (layer,), p) for p in self._pads_at.near(max(half, COINCIDENCE_TOL), (x, y))):
                continue  # a pad vertex is a junction: other copper lands there
            if any(layer in self._via_span[self._nth[id(v)]] and
                   math.hypot(x - v.x, y - v.y) < (getattr(v, 'size', 0.6) or 0.6) / 2 + half
                   for v in self._vias_at.near(half, (x, y))):
                continue  # so is a via vertex (pass-through vias: below)
            a, b = idxs
            pa = 0 if self._seg_nodes[a][0] == n else 1
            pb = 0 if self._seg_nodes[b][0] == n else 1
            partner[(a, pa)] = ((b, pb), None)
            partner[(b, pb)] = ((a, pa), None)
        for j in range(len(self.vias)):
            ends = self._pass_through_via(j)
            if not ends:
                continue
            (a, pa), (b, pb) = ends
            if (a, pa) in partner or (b, pb) in partner:
                continue
            partner[(a, pa)] = ((b, pb), j)
            partner[(b, pb)] = ((a, pa), j)

        out, seen = [], set()
        for i in self.candidates:
            if i in seen:
                continue
            segs, vias = [i], []
            seen.add(i)
            for start_port in ((i, 1), (i, 0)):
                port = start_port
                while port in partner:
                    (nxt, npos), via = partner[port]
                    if via is not None and via not in vias:
                        vias.append(via)
                    if nxt in seen:
                        break  # closed a cycle
                    seen.add(nxt)
                    segs.append(nxt)
                    port = (nxt, 1 - npos)
            if len(segs) > 1 or vias:
                out.append(_RemovalUnit(tuple(sorted(segs)), tuple(sorted(vias))))
        out.extend(_RemovalUnit((i,), ()) for i in self.candidates)
        return out

    def _tie(self, segs):
        best = None
        for i in segs:
            s = self.segs[i]
            a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
            k = (s.layer, min(a, b), max(a, b))
            if best is None or k < best:
                best = k
        return best

    # ---- the removal pass's search ------------------------------------------
    def greedy(self, debug_name=None):
        """Accept units until a full round accepts nothing. Order: units that
        free the most droppable vias first (a redundant loop through vias
        loses its via branch, not the direct edge), then the longest (a
        superseded detour goes, the short live path stays), then a geometric
        tie-break -- never board order, which differs between the CLI and GUI
        fronts. Returns (removed segment indices, dropped via indices)."""
        E, D = frozenset(), frozenset()
        units = self.units()
        for _ in range(self.MAX_ROUNDS):
            pending = []
            for u in units:
                segs = tuple(i for i in u.segs if i not in E)
                if not segs:
                    continue
                vias = tuple(j for j in u.vias if j not in D)
                worse, blocked = self._worsened_vias(E | frozenset(segs), E)
                if blocked:
                    continue
                pending.append(((-len(worse | set(vias)),
                                 -sum(self._len[i] for i in segs),
                                 self._tie(segs)), segs, vias))
            pending.sort(key=lambda t: t[0])
            progress = False
            for _key, segs, vias in pending:
                segs = tuple(i for i in segs if i not in E)
                if not segs:
                    continue
                vias = tuple(j for j in vias if j not in D)
                ok, E2, D2 = self.trial(E, D, segs, vias)
                if not ok:
                    continue
                if debug_name:
                    for i in segs:
                        s = self.segs[i]
                        print(f"[COLLAPSE_DEBUG] net {debug_name}: ACCEPT seg "
                              f"({s.start_x},{s.start_y})->({s.end_x},{s.end_y}) "
                              f"{s.layer}"
                              + (f"; drops via(s) {sorted(D2 - D)}" if D2 - D else ""))
                E, D = E2, D2
                progress = True
            if not progress:
                break
        return E, D


def strict_removable_segments(model) -> set:
    """Segment indices the model accepts on the board AS IS: each single, and
    each unbranched run as a whole. This is check_weird's removable-segment
    set, graded by the same predicate collapse_strict_redundant deletes by."""
    out = set()
    if not model.valid:
        return out
    for u in model.units():
        if set(u.segs) <= out:
            continue
        ok, _E, _D = model.trial((), (), u.segs, u.vias)
        if ok:
            out.update(u.segs)
    return out


def sweep_dangling_via_branches(board, net_ids, protected_ids=frozenset(),
                                max_rounds: int = 32, stats=None):
    """Remove every via check_weird calls dangling or floating on ``net_ids``,
    with the dead branch it ends (#1166). Mutates ``board.segments`` /
    ``board.vias``; returns ``(removed segments, removed vias)``.

    A via reached on one layer only joins nothing (KiCad's ``via_dangling``),
    and no other pass removes one: prune_dead_end_segments and the sweep
    count ANY same-net via as an anchor, so a branch ending on one is never a
    dead end; trim_net_stub_debris skips multipoint nets; the strict collapse
    never makes an input via worse and its units stop at vertices. StickHub
    VIN shipped such a via ending a 6.8 mm spur; One-Air-Max shipped dead
    branches running via to via, so removing one exposes the next.

    Candidates are graded by the checker's own model (check_weird
    ``via_support_parts``: tracks, pads and zones reaching the barrel). What
    goes is the via and the chain its one supported layer carries away: from
    the barrel through every plain vertex (exactly two segment ends meeting,
    no via, pad or zone there) up to the first junction, tee, pad, via, zone
    or free end. A via with several segments on its one layer goes alone.
    Where the way in use meets the branch half way, a tee on the body of one
    of its pieces, the whole of it cannot go: then, once nothing else moves,
    what lies between the via and the first such meeting does, that piece cut
    back to it; and a via that a track only passes goes alone.
    Every removal is GATED on the net, before vs after: the pads stay as
    connected as they were (check_net_connectivity), no dangling end appears
    where there was none, and no new soft joint and no more dangling or
    floating vias appear (a via the
    removal exposes is the next round's candidate, so the pass iterates to a
    fixed point). A net with a pad still disconnected is left alone: its
    copper is what the next chain step welds to (#473). A pad is never
    removed. Locked copper and ``protected_ids``
    (``id()`` of input copper under --keep-input-copper) are never touched,
    and a removal that would need one is skipped.

    The same gate removes the DEAD TAILS of a finished net (#1372): track ends
    that join nothing (`prune_dead_end_segments`'s test), on a net with no pour
    whose pads are all joined, when the removal leaves every pad as joined and
    adds no dangling end, dangling via or soft joint. ``stats['tails']`` counts
    them. A track that runs PAST a same-net tee is cut back to that anchor
    when the whole-segment prune would take copper a pad still needs,
    whatever its kept end leads to (a pad, junction, via or another track's
    body; a track whose kept end is free too is cut at both ends or not at
    all). The shortened copy is in ``stats['trim_added']`` and the segment
    it replaces in ``stats['trimmed']``; that segment is also in the returned
    strip list, so a caller counting REMOVED copper subtracts it."""
    from collections import defaultdict
    from check_weird import (via_support_parts, _check_dangles,
                             _check_unsupported_vias)
    from check_connected import (check_net_connectivity, _point_in_pad,
                                 point_in_polygon)
    copper = list(getattr(board.board_info, 'copper_layers', None)
                  or ['F.Cu', 'B.Cu'])
    import copy as _copy
    removed_s, removed_v = [], []
    tails = []
    added_s = []                 # weld connectors (#1372) + tee trims
    _trim_ids = set()            # which added_s are tee trims, not welds
    _trim_of = {}                # id(trim copy) -> the segment it shortens
    tol = 1e-3
    # #1784: a weld's connector lies in copper already there, so no clearance
    # shrinks; but that copper was a VIA, and a rule area may forbid tracks
    # and allow vias. The connector asks the one keep-out gate (#1760).
    from check_drc import copper_keepout_gate
    _ko_refuses = copper_keepout_gate(board)

    def weld_pair(v, a, b):
        """Two segments whose ends met inside a dangling via's barrel (#1372):
        a connector track joining the two ends, or None. The via then joins
        nothing and can go without taking the connection with it.

        The connector lies inside the via's disc and the two ends' caps, so
        it adds no copper nearer anything than the copper it replaces; when
        it would not fit there, the via stays. Moving an end onto the other
        instead re-aimed the whole track, into a foreign via's clearance.
        The connector copies a track the sweep may change, so two locked or
        protected tracks keep their via."""
        r = (getattr(v, 'size', 0.6) or 0.6) / 2.0
        best = None
        for ea in ((a.start_x, a.start_y), (a.end_x, a.end_y)):
            for eb in ((b.start_x, b.start_y), (b.end_x, b.end_y)):
                da = math.hypot(ea[0] - v.x, ea[1] - v.y)
                db = math.hypot(eb[0] - v.x, eb[1] - v.y)
                if da > r or db > r:
                    continue
                d = math.hypot(ea[0] - eb[0], ea[1] - eb[1])
                if best is None or d < best[0]:
                    best = (d, ea, eb)
        if best is None or best[0] < tol:
            # ends that already meet need no weld: the via goes alone
            return None
        base = next((s for s in (a, b)
                     if not keep_out(s) and not getattr(s, 'graphic', False)),
                    None)
        if base is None:
            return None
        d, ea, eb = best
        w = min(a.width, b.width)
        nx, ny = -(eb[1] - ea[1]) / d * w / 2, (eb[0] - ea[0]) / d * w / 2
        if any(math.hypot(px + sx * nx - v.x, py + sx * ny - v.y) > r + 1e-9
               for px, py in (ea, eb) for sx in (1, -1)):
            return None
        new = _copy.copy(base)
        new.start_x, new.start_y = ea
        new.end_x, new.end_y = eb
        new.width = w
        new.uuid = ''
        new.start_x_str = new.start_y_str = ''
        new.end_x_str = new.end_y_str = ''
        if _ko_refuses and _ko_refuses(segments=[new]):
            return None
        return new

    def grade(nid, segs, vias, pads, zones):
        r = check_net_connectivity(nid, segs, vias, pads, zones, pcb_data=board)
        f = []
        if nid not in pads_at:
            pads_at[nid] = ByPlace(pads)
        pads, vias = pads_at[nid], ByPlace(vias)
        _check_dangles(nid, '', segs, vias, pads, zones, set(), f,
                       copper_layers=copper)
        _check_unsupported_vias(nid, '', segs, vias.its, pads, zones, copper, f)
        return (len(r.get('disconnected_pads') or ()),
                {(x['layer'], round(x['x'], 3), round(x['y'], 3))
                 for x in f if x['category'] == 'dangling-end'},
                sum(1 for x in f if x['category'] in ('dangling-via',
                                                      'unsupported-via')),
                _soft_joint_pairs(segs, vias, pads))

    def keep_out(item):
        return _locked(item) or id(item) in protected_ids

    def _end_is_free(s, at_start, orig, segs, vias, pads, degree, seg_index,
                     fills=()):
        """Does ``s``'s end join nothing (check_weird's dangling-end test)?
        ``orig`` is the net's segment ``s`` stands in for in the models."""
        px, py = (s.start_x, s.start_y) if at_start else (s.end_x, s.end_y)
        if degree[(round(px, 3), round(py, 3), s.layer)] >= 2:
            return False
        r = s.width / 2
        if any(endpoint_reaches_pad(px, py, r, (s.layer,), p) for p in pads):
            return False
        if any(endpoint_reaches_via(px, py, r, v, (s.layer,), copper)
               for v in vias):
            return False
        return not _point_anchored(px, py, s.layer, (), (), seg_index, 1.0,
                                   orig, COINCIDENCE_TOL, fills=fills)

    def chain_from(v, s0, layer, segs, vias, pads, zones):
        """The segments a dangling via's one layer carries away, or None."""
        r = (getattr(v, 'size', 0.6) or 0.6) / 2.0
        chain, cur = [s0], s0
        # The far end is the one away from the barrel.
        da = math.hypot(cur.start_x - v.x, cur.start_y - v.y)
        db = math.hypot(cur.end_x - v.x, cur.end_y - v.y)
        q = (cur.end_x, cur.end_y) if da <= db else (cur.start_x, cur.start_y)
        while True:
            if any(math.hypot(w.x - q[0], w.y - q[1]) <
                   (getattr(w, 'size', 0.6) or 0.6) / 2.0 for w in vias
                   if w is not v):
                return chain
            if any(_point_in_pad(q[0], q[1], p, margin=0.0) for p in pads
                   if layer in (p.layers or ()) or any('*' in L for L in (p.layers or ()))
                   or (p.drill and p.drill > 0)):
                return chain
            if any(z.layer == layer and point_in_polygon(q[0], q[1], z.polygon)
                   for z in zones):
                return chain
            if math.hypot(q[0] - v.x, q[1] - v.y) < r:
                return None        # the chain came back to its own via
            ids = {id(c) for c in chain}
            nxt = [o for o in segs if o.layer == layer and id(o) not in ids
                   and (math.hypot(o.start_x - q[0], o.start_y - q[1]) < tol
                        or math.hypot(o.end_x - q[0], o.end_y - q[1]) < tol)]
            if len(nxt) != 1:
                return chain       # a free end (0) or a junction (2+)
            o = nxt[0]
            if keep_out(o) or getattr(o, 'graphic', False):
                return chain
            chain.append(o)
            q = ((o.end_x, o.end_y)
                 if math.hypot(o.start_x - q[0], o.start_y - q[1]) < tol
                 else (o.start_x, o.start_y))
            if len(chain) > 4096:
                return None

    def ways_out(v, chain, segs, vias, pads, zones):
        """(what goes with the via V, the last of it cut back or None), one
        after the other: the whole CHAIN; once nothing else moves its pieces
        up to the first that other copper of the net meets on its way, that
        one cut back to the meeting; and nothing."""
        yield chain, None
        if not at_rest or not chain:
            return
        others, at = [w for w in vias if w is not v], (v.x, v.y)
        for n, s in enumerate(chain):
            a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
            near = math.dist(at, a) <= math.dist(at, b)
            before = {id(c) for c in chain[:n]}
            cut = trim_tail_at_body_anchor(
                s, [o for o in segs if id(o) not in before], others, pads,
                zones_n=[z for z in zones if z.layer == s.layer], ends=(near,))
            if cut is not None:
                yield chain[:n + 1], cut[0]
                break
            at = b if near else a
        yield [], None

    # (`held`: the nets that keep a loose via; they alone are asked again. `pads_at`: a net's pads by place, for its grades: none moves here)
    at_rest, held, todo, pads_at = False, set(), sorted(net_ids), {}
    for _round in range(max_rounds):
        progressed = False
        # Each net's copper in board order, gathered in one pass a round:
        # the board's lists change only at the round's end, and a pass per
        # net over every track was most of the sweep on a large board.
        segs_by, vias_by = defaultdict(list), defaultdict(list)
        for s in board.segments:
            segs_by[s.net_id].append(s)
        for v in board.vias:
            vias_by[v.net_id].append(v)
        for nid in todo:
            segs = list(segs_by.get(nid, ()))
            vias = list(vias_by.get(nid, ()))
            if not vias and not segs:
                continue
            pads = board.pads_by_net.get(nid, [])
            zones = [z for z in (getattr(board, 'zones', None) or [])
                     if z.net_id == nid]
            base = None
            for v in list(vias):
                if keep_out(v) or not any(w is v for w in vias):
                    continue
                span, fixed, by_seg = via_support_parts(v, segs, pads, zones,
                                                        copper)
                sup = set(fixed) | set(by_seg.values())
                if len(sup) >= 2 or (len(sup) == 1 and len(span) <= 1):
                    continue
                gone_s = []
                tsegs = [segs[i] for i in by_seg]
                if len(sup) == 1 and not fixed and len(tsegs) == 1:
                    s0 = tsegs[0]
                    if keep_out(s0) or getattr(s0, 'graphic', False):
                        continue
                    gone_s = chain_from(v, s0, next(iter(sup)), segs, vias,
                                        pads, zones)
                    if gone_s is None:
                        continue
                welded = None
                if len(sup) == 1 and not fixed and len(tsegs) == 2:
                    welded = weld_pair(v, tsegs[0], tsegs[1])
                if base is None:
                    base = grade(nid, segs, vias, pads, zones)
                if base[0]:
                    # An UNFINISHED net keeps its copper (#473): a dangling
                    # via there may be the landing site the next chain step
                    # welds to, as the orphan sweep already respects.
                    break
                t_vias = [w for w in vias if w is not v]
                for gone, cut in ways_out(v, gone_s, segs, vias, pads, zones):
                    gid = {id(x) for x in gone}
                    t_segs = [s for s in segs if id(s) not in gid]
                    # Two ends that met inside the barrel: the via is the
                    # only thing joining them, so the connector takes over.
                    t_segs += [s for s in (welded, cut) if s is not None]
                    after = grade(nid, t_segs, t_vias, pads, zones)
                    # No pad less connected, no dangling end where there was
                    # none (a branch another track tees into would free that
                    # track's end), no more dangling vias, no new soft joint.
                    if (after[0] > base[0] or (after[1] - base[1])
                            or after[2] > base[2] or (after[3] - base[3])):
                        continue
                    segs, vias, base = t_segs, t_vias, after
                    removed_s.extend(gone)
                    if welded is not None:
                        added_s.append(welded)
                    if cut is not None:
                        added_s.append(cut)
                        _trim_ids.add(id(cut))
                        _trim_of[id(cut)] = _trim_of.get(id(gone[-1]), gone[-1])
                    removed_v.append(v)
                    progressed = True
                    break
                else:
                    held.add(nid)
            # Dead tails (#1372): a track end that joins nothing on a net whose
            # pads are all joined. The in-run cleanup scopes an unfinished net
            # out (#473) and the later passes never revisit it, so a net the
            # finalize or the reconciliation finished ships its tails until a
            # second identical run sweeps them. Pour nets are left alone (a
            # tail's anchor in a pour is the fill's word, not the model's).
            if zones or not segs:
                continue
            if base is None:
                base = grade(nid, segs, vias, pads, zones)
            if base[0] or not base[1]:
                continue
            fixed_segs = [x for x in segs
                          if keep_out(x) or getattr(x, 'graphic', False)]
            _fixed_ids = {id(x) for x in fixed_segs}
            cands = [x for x in segs if id(x) not in _fixed_ids]
            # (an end INSIDE the net's own filled art, where its track enters
            # it, joins it: the pruner reads the art among `fixed_segs`. The
            # run routes to such an island at a terminal it adds in the
            # shape's interior and takes away before this sweep
            # (art_terminals), and the strokes are the outline alone: read by
            # them, the leg that joined a filled rectangle at its middle was a
            # dead tail, went, and the island shipped unjoined on a net graded
            # whole.)
            _kept, dead = prune_dead_end_segments(cands, fixed_segs, vias, pads)
            if dead:
                did = {id(x) for x in dead}
                t_segs = [x for x in segs if id(x) not in did]
                after = grade(nid, t_segs, vias, pads, zones)
                if not (after[0] > base[0] or (after[1] - base[1])
                        or after[2] > base[2] or (after[3] - base[3])):
                    segs, base = t_segs, after
                    removed_s.extend(dead)
                    tails.extend(dead)
                    progressed = True
            # A tee tail: a track with one free end whose body a
            # same-net via / segment end / crossing anchors. The whole-segment
            # prune above proposes the track, but it still carries a pad, so
            # the gate refuses it and the copper past the anchor ships as
            # KiCad `track_dangling`. Cut it at the anchor instead.
            via_pts, pad_pts, degree, seg_index, fills = _body_anchor_models(
                segs, vias, pads, 1.0)
            # Each end on its own: a refused trim at one end must not hide
            # the other end's tail.
            for x, _end in [(x, e) for x in segs if id(x) not in _fixed_ids
                            for e in (True, False)]:
                _tr = trim_tail_at_body_anchor(
                    x, segs, vias, pads, via_pts=via_pts, pad_pts=pad_pts,
                    degree=degree, seg_index=seg_index, cell=1.0,
                    ends=(_end,), fills=fills)
                if _tr is None:
                    continue
                trimmed, _free_is_start = _tr
                # The kept end may lead anywhere -- a pad, a junction, a via,
                # or a tee on another track's body. A via-rooted cut leaves
                # the via its branch up to the anchor, so the via sweep's
                # #1166 gate (it keeps a branch another track tees into) is
                # untouched; a via the cut leaves dangling is the next
                # round's candidate there. Only a kept end that is itself
                # FREE needs more: cutting one end alone would just move the
                # dangle, so that track is cut at both ends or not at all.
                if _end_is_free(trimmed, not _free_is_start, x, segs, vias,
                                pads, degree, seg_index, fills):
                    _rest = [y for y in segs if y is not x] + [trimmed]
                    _tr2 = trim_tail_at_body_anchor(
                        trimmed, _rest, vias, pads, cell=1.0,
                        ends=(not _free_is_start,))
                    if _tr2 is None:
                        continue
                    trimmed = _tr2[0]
                t_segs = [y for y in segs if y is not x] + [trimmed]
                after = grade(nid, t_segs, vias, pads, zones)
                if (after[0] > base[0] or (after[1] - base[1])
                        or after[2] > base[2] or (after[3] - base[3])):
                    continue
                segs, base = t_segs, after
                removed_s.append(x)
                added_s.append(trimmed)
                _trim_ids.add(id(trimmed))
                # a copy cut again still stands for the board's segment
                _trim_of[id(trimmed)] = _trim_of.get(id(x), x)
                progressed = True
                break           # one trim per net per round
        if removed_s or removed_v:
            gs = {id(x) for x in removed_s}
            gv = {id(x) for x in removed_v}
            board.segments = [s for s in board.segments if id(s) not in gs]
            _on = {id(s) for s in board.segments}
            board.segments.extend(a for a in added_s
                                  if id(a) not in _on and id(a) not in gs)
            board.vias = [v for v in board.vias if id(v) not in gv]
        if not progressed:
            if at_rest or not held:
                break
            at_rest, todo = True, sorted(held)
    # A weld's connector that a later round removed never reached the file,
    # and a removed segment that was only ever a connector is not a strip.
    _gone = {id(x) for x in removed_s}
    _born = {id(a) for a in added_s}
    final_added = [a for a in added_s if id(a) not in _gone]
    removed_s = [x for x in removed_s if id(x) not in _born]
    if stats is not None:
        stats['nets'] = len({x.net_id for x in removed_s + removed_v
                             + final_added})
        stats['tails'] = len([t for t in tails if id(t) not in _born])
        stats['trim_added'] = [a for a in final_added if id(a) in _trim_ids]
        # the board's segments those copies replace: SHORTENED, not removed,
        # though each is in the returned strip list (the writer replaces it)
        stats['trimmed'] = [_trim_of[id(a)] for a in stats['trim_added']]
        stats['added'] = [a for a in final_added if id(a) not in _trim_ids]
        stats['welds'] = len(stats['added'])
    return removed_s, removed_v


def as_it_stands(settled, net_id, segs, vias, *more) -> bool:
    """Whether the net stands as it did when SETTLED[net_id] was last written,
    which is written anew: its tracks and vias themselves, and of each track
    what may be changed on it; MORE is what else the caller's answer hangs on.
    For a pass that goes over the nets again and again and found nothing to do
    on one: it takes the entry out of the dict where it did something. The two
    lists are held with it, so that no later track takes the place of one."""
    now = ([(id(s), s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer) for s in segs], [id(v) for v in vias], more)
    if net_id in settled and settled[net_id][0] == now:
        return True
    settled[net_id] = now, segs, vias
    return False


def collapse_strict_redundant(results, pcb_data: PCBData, scope_net_ids=None,
                              keep_input_copper: bool = False,
                              protect_segment_ids=None,
                              stats: Optional[dict] = None,
                              length_net_ids=(),
                              keep_middles: float = 0.0,
                              settled: Optional[dict] = None,
                              ) -> Tuple[int, List[Segment]]:
    """Remove copper that is redundant under the STRICT removability model
    (StrictRemovalModel; #217 classes 1-2, #1063): superseded parallel chains
    (glasgow /CLKREF: a 5.2mm leftover B.Cu run still touching live copper at
    both ends after a reroute took another path), superseded tails ending
    inside a pad/via (glasgow /SCL: 5.7mm on In2), and in-pad / in-via
    wiggles -- segments whose ends both lie in same-net pad or via copper.

    The model is the one check_weird grades with, so whatever the checker
    calls removable, this pass removes. It never disconnects a pad, never
    strands a copper island, never leaves a new dangling end or soft joint,
    and never leaves a via joining nothing: a redundant loop through vias
    loses its via branch first, and each of THIS run's vias that branch frees
    goes with it. A via this pass may not drop (input copper, a stub-swap
    via, a locked via) is never left dangling -- the removal that would do
    it is refused instead.

    Exemptions: graphics copper (#337 immutable art); KiCad-locked copper;
    input copper when ``keep_input_copper``; ``protect_segment_ids`` (the
    pipeline's final run passes close_soft_joints' own copper, #319); zoned
    nets (the zone-outline union over-credits vs the real fill -- the
    castor_pollux lesson -- so 'redundant' cannot be trusted there); nets over
    STRICT_REMOVAL_MAX_SEGS segments.

    Returns (segments_removed, original_segments_to_strip); write-list /
    strip / pcb_data mutation contracts match the other subtractive passes.
    Dropped vias are always this run's own (a ``results`` new_vias entry), so
    they leave the write-list and pcb_data and need no strip channel.
    ``stats``, if given, receives {'segments', 'vias', 'nets'}.
    ``length_net_ids``: nets this run matched in length, held as those the
    board's rules and records grade are (StrictRemovalModel).
    ``keep_middles``: what leads a track on to the middle of its pad or via
    stays, a pad's middle being what lies no farther than that (mm) from it:
    clean_angles.ASIDE for the last look, which leads each track there itself,
    MIDDLE_NEAR for whoever finds them led.
    ``settled``: a dict that a caller who comes round again keeps from one call
    to the next (as_it_stands): a net of which nothing was redundant and that
    stands as it did is not looked at again.
    """
    from collections import defaultdict

    seg_owner = set()
    via_owner = set()
    for r in results:
        for s in r.get('new_segments') or []:
            seg_owner.add(id(s))
        for v in r.get('new_vias') or []:
            via_owner.add(id(v))
    protect = set(protect_segment_ids or ())

    zoned = {z.net_id for z in (getattr(pcb_data, 'zones', []) or [])}
    copper_layers = (getattr(getattr(pcb_data, 'board_info', None),
                             'copper_layers', None) or ['F.Cu', 'B.Cu'])

    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            segs_by_net[s.net_id].append(s)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    # The narrow-pad-joint floor the board ships graded at: the project's,
    # lowered as the writeback will lower it (connection_width_floor, #1187).
    from fix_kicad_drc_settings import connection_width_floor
    web_floor = connection_width_floor(pcb_data, shipped=True)
    # #1798: the nets whose via-centre stubs a length grade reads.
    from cleanup_pipeline import _centre_stub_net_ids
    stub_ids = _centre_stub_net_ids(pcb_data) | set(length_net_ids or ())

    removed_ids = set()
    dropped_via_ids = set()
    originals: List[Segment] = []
    nets_touched = 0
    for net_id in ticking(sorted(segs_by_net)):
        if net_id == 0 or net_id in zoned:
            continue
        pads = pcb_data.pads_by_net.get(net_id, [])
        if len(pads) < 2:
            continue
        net_segs = segs_by_net[net_id]
        if len(net_segs) > STRICT_REMOVAL_MAX_SEGS:
            # O(units x graph) per round: a 18k-segment GND harness would take
            # minutes-to-hours for copper savings that only matter on signal
            # nets. Big nets keep their copper (check_weird skips them too).
            continue
        net_vias = vias_by_net.get(net_id, [])
        readonly = {id(s) for s in net_segs
                    if id(s) in protect
                    or (keep_input_copper and id(s) not in seg_owner)}
        droppable = {id(v) for v in net_vias if id(v) in via_owner}
        if settled is not None and as_it_stands(settled, net_id, net_segs, net_vias, readonly, droppable, web_floor, net_id in stub_ids, keep_middles):
            continue
        model = StrictRemovalModel(net_id, net_segs, net_vias, pads,
                                   copper_layers, readonly_ids=readonly,
                                   droppable_via_ids=droppable,
                                   web_floor=web_floor,
                                   keep_centre_stubs=net_id in stub_ids,
                                   keep_middles=keep_middles)
        if not model.valid:
            continue
        _dbg = None
        if _COLLAPSE_DEBUG:
            _nm = pcb_data.nets.get(net_id)
            if _nm and _nm.name == _COLLAPSE_DEBUG:
                _dbg = _nm.name
        E, D = model.greedy(debug_name=_dbg)
        if not E:
            continue
        if settled is not None:
            del settled[net_id]
        nets_touched += 1
        for i in sorted(E):
            s = net_segs[i]
            removed_ids.add(id(s))
            if id(s) not in seg_owner:
                originals.append(s)
        for j in D:
            dropped_via_ids.add(id(net_vias[j]))

    if stats is not None:
        stats.update({'segments': len(removed_ids), 'vias': len(dropped_via_ids),
                      'nets': nets_touched})
    if not removed_ids:
        return 0, []
    for r in results:
        segs = r.get('new_segments')
        if segs:
            r['new_segments'] = [s for s in segs if id(s) not in removed_ids]
        rv = r.get('new_vias')
        if rv and dropped_via_ids:
            r['new_vias'] = [v for v in rv if id(v) not in dropped_via_ids]
    pcb_data.segments = [s for s in pcb_data.segments
                         if id(s) not in removed_ids]
    if dropped_via_ids:
        pcb_data.vias = [v for v in pcb_data.vias
                         if id(v) not in dropped_via_ids]
    return len(removed_ids), originals


#: How far (mm) a KiCad-dangling joint may sit off its host track's centreline
#: and still split the host exactly AT the joint: 1 nm, KiCad's internal unit
#: (merge_collinear_segments' max_deviation), so the pieces cover the
#: host's capsule and the split moves no copper. Measured on 60 routed corpus
#: boards: every T-shaped finding sat 0-0.7 nm off its host's line.
KICAD_DANGLING_SPLIT_ON_LINE = 1e-6
#: No piece may be shorter than this (mm): the repo's endpoint keys round
#: to 1 um, so a shorter piece would read as a point in every model.
_KICAD_DANGLING_MIN_PIECE = 1e-3
#: Spatial-index cell (mm) for the per-net toucher queries.
_KICAD_DANGLING_CELL = 1.0


def split_kicad_dangling_hosts(pcb_data: PCBData, scope_net_ids=None,
                               readonly_ids=frozenset(),
                               stats: Optional[dict] = None,
                               settled: Optional[dict] = None):
    """Split the track a KiCad-dangling joint lands on, AT the joint (#1217).

    check_weird's ``kicad-dangling`` (the shared predicate
    ``check_weird.kicad_dangling_end``): a short track S with one end F on
    another same-net track H's centreline, mid-body, while H's copper also
    reaches S's other end P. KiCad's TestTrackEndpointDangling counts H once,
    for the end of S nearer one of H's ENDPOINTS; when that is P, the T end F
    is counted by nothing and KiCad's DRC reports track_dangling at F. A
    neighbour touching only P (the track S leads on to) counts for P as well,
    so it leaves F just as uncounted (#1793).

    S is not redundant copper, it is the joint, so no removal pass may take it
    (the strict collapse, rightly, keeps it). The shape route.py shipped on a
    re-placed esp_prog's +3.3V: the octolinear smoother shortcut a staircase
    that left the trunk at a T into a 0.25 mm diagonal plus a vertical, and
    the vertical stops 0.174 mm off the 0.325 mm trunk's centreline -- 11.6 um
    outside its copper -- so without the diagonal the vertical is unconnected
    for KiCad as well. What KiCad lacks is an ENDPOINT at F: split H there and
    each half ends at F, so each counts for F, while P keeps the neighbour
    ending on it. The pieces cover exactly H's capsule (F is on H's line
    within KICAD_DANGLING_SPLIT_ON_LINE), so the copper, its clearance and its
    connectivity are unchanged; KiCad's own router splits a track the same
    way when a track is drawn into its middle.

    A split is KEPT only when S is no longer flagged and no track within H's
    reach -- the pieces included -- is newly flagged (KiCad reads a toucher's
    endpoints, so a cut can move another short track's count). When the cut
    at F alone fails that, H is cut at every track end on its body instead,
    so a second joint near F gets its own endpoint; when that fails too, H is
    put back. A joint with no splittable host is left as it is: a dead tail
    whose free end lies inside other copper (no host centreline through it)
    is a different defect, not this one. Hosts that are graphic copper
    (#337), locked or sense-held (is_immutable_copper, #1261/#1279), or in
    ``readonly_ids`` (object ids) are never split.

    Mutates ``pcb_data.segments`` in place (a split host is replaced by its
    pieces at its own position). Returns ``[(host, pieces), ...]``: each
    segment that left the board, with the segments that replaced it (a piece
    split again is expanded, so ``pieces`` is what the board now holds).
    ``stats``, if given, receives ``{'splits', 'nets', 'left'}`` -- ``left``
    counting the flagged joints no split could clear.
    ``settled``: collapse_strict_redundant's, of the nets in which no track
    was split (their joints that no split could clear are not counted again).
    """
    import copy as _copy
    from collections import defaultdict
    from check_weird import kicad_dangling_end

    on_line = KICAD_DANGLING_SPLIT_ON_LINE
    cell = _KICAD_DANGLING_CELL
    readonly = set(readonly_ids or ())
    copper_layers = (getattr(getattr(pcb_data, 'board_info', None),
                             'copper_layers', None) or ['F.Cu', 'B.Cu'])
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if s.net_id and (scope_net_ids is None or s.net_id in scope_net_ids):
            segs_by_net[s.net_id].append(s)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    zones_by_net = defaultdict(list)
    for z in (getattr(pcb_data, 'zones', None) or []):
        zones_by_net[z.net_id].append(z)

    repl = {}                      # id(host) -> the pieces replacing it
    nets_split = 0
    left = 0
    for net_id in ticking(sorted(segs_by_net)):
        net = segs_by_net[net_id]
        if len(net) < 2 or settled is not None and as_it_stands(
                settled, net_id, net, vias_by_net.get(net_id, []), [id(s) in readonly for s in net]):
            continue
        net_vias = ByPlace(vias_by_net.get(net_id, []))
        net_pads = ByPlace(pcb_data.pads_by_net.get(net_id, []))
        net_zones = zones_by_net.get(net_id, [])

        grid = defaultdict(dict)   # cell -> {id: segment}
        live = {}

        def _cells(s):
            r = s.width / 2.0
            x0 = math.floor((min(s.start_x, s.end_x) - r) / cell)
            x1 = math.floor((max(s.start_x, s.end_x) + r) / cell)
            y0 = math.floor((min(s.start_y, s.end_y) - r) / cell)
            y1 = math.floor((max(s.start_y, s.end_y) + r) / cell)
            return [(cx, cy) for cx in range(x0, x1 + 1)
                    for cy in range(y0, y1 + 1)]

        def _add(s):
            live[id(s)] = s
            for c in _cells(s):
                grid[c][id(s)] = s

        def _drop(s):
            live.pop(id(s), None)
            for c in _cells(s):
                grid[c].pop(id(s), None)

        def _near(s):
            # A superset of every track within reach of s: two capsules in
            # reach have intersecting width-inflated bounding boxes.
            found = {}
            for c in _cells(s):
                found.update(grid.get(c, {}))
            found.pop(id(s), None)
            return list(found.values())

        def _flagged(s):
            # (a via or a pad counts where it touches an end of s; looked up
            # only if the tracks there leave the question open)
            reach = max(s.width / 2.0, COINCIDENCE_TOL)
            ends = (s.start_x, s.start_y), (s.end_x, s.end_y)
            return kicad_dangling_end(
                s, _near(s), (v for e in ends for v in net_vias.near(reach, e)),
                (p for e in ends for p in net_pads.near(reach, e)), net_zones, copper_layers)

        def _on_body(x, y, h):
            # On h's centreline (within on_line), and not at either end.
            return (_pt_seg_dist(x, y, h.start_x, h.start_y, h.end_x, h.end_y)
                    <= on_line
                    and min(math.hypot(x - h.start_x, y - h.start_y),
                            math.hypot(x - h.end_x, y - h.end_y))
                    >= _KICAD_DANGLING_MIN_PIECE)

        def _cut(h, pts):
            # h cut at pts (each on its body), as copies in order along h;
            # points closer than _KICAD_DANGLING_MIN_PIECE are one cut.
            dx, dy = h.end_x - h.start_x, h.end_y - h.start_y
            ordered = sorted(pts, key=lambda q: (q[0] - h.start_x) * dx
                             + (q[1] - h.start_y) * dy)
            verts = [(h.start_x, h.start_y)]
            for q in ordered:
                if math.hypot(q[0] - verts[-1][0], q[1] - verts[-1][1]) \
                        >= _KICAD_DANGLING_MIN_PIECE:
                    verts.append(q)
            verts.append((h.end_x, h.end_y))
            out = []
            for (ax, ay), (bx, by) in zip(verts, verts[1:]):
                p = _copy.copy(h)
                p.start_x, p.start_y, p.end_x, p.end_y = ax, ay, bx, by
                p.uuid = ''
                p.start_x_str = p.start_y_str = ''
                p.end_x_str = p.end_y_str = ''
                out.append(p)
            return out

        for s in net:
            _add(s)
        split_here = False
        for s in list(net):
            if id(s) not in live:
                continue           # split as a host earlier in this pass
            free = _flagged(s)
            if free is None:
                continue
            hosts = sorted(
                (h for h in _near(s)
                 if h.layer == s.layer and not getattr(h, 'graphic', False)
                 and not _locked(h) and id(h) not in readonly
                 and _on_body(free[0], free[1], h)),
                key=lambda h: (round(h.start_x, 6), round(h.start_y, 6),
                               round(h.end_x, 6), round(h.end_y, 6),
                               round(h.width, 6)))
            done = False
            for h in hosts:
                area = _near(h)
                before = {id(o) for o in area if _flagged(o) is not None}
                # At the joint alone; else at EVERY track end on h's body
                # (KiCad's own router keeps each T a vertex): a second joint
                # near the first can read its count off the new endpoint.
                tees = [free] + [e for o in area
                                 if o.layer == h.layer
                                 and not getattr(o, 'graphic', False)
                                 for e in ((o.start_x, o.start_y),
                                           (o.end_x, o.end_y))
                                 if _on_body(e[0], e[1], h)]
                trials = [_cut(h, [free])]
                if len(_cut(h, tees)) > 2:
                    trials.append(_cut(h, tees))
                for pieces in trials:
                    _drop(h)
                    for p in pieces:
                        _add(p)
                    after = {id(o) for o in area + pieces
                             if _flagged(o) is not None}
                    if id(s) not in after and not (after - before):
                        repl[id(h)] = tuple(pieces)
                        i = next(k for k, o in enumerate(net) if o is h)
                        net[i:i + 1] = pieces
                        split_here = done = True
                        break
                    for p in pieces:
                        _drop(p)
                    _add(h)
                if done:
                    break
            if not done:
                left += 1
        if split_here:
            nets_split += 1
            if settled is not None:
                del settled[net_id]

    def _expand(s):
        pieces = repl.get(id(s))
        if pieces is None:
            return [s]
        return [q for p in pieces for q in _expand(p)]

    pairs = [(s, _expand(s)) for s in pcb_data.segments if id(s) in repl]
    if pairs:
        pcb_data.segments[:] = [p for s in pcb_data.segments
                                for p in _expand(s)]
    if stats is not None:
        stats.update({'splits': len(repl), 'nets': nets_split, 'left': left})
    return pairs


def remove_orphan_islands(results, pcb_data: PCBData, scope_net_ids=None,
                          keep_input_copper: bool = False
                          ) -> Tuple[int, int, List[Segment]]:
    """Remove same-net track-copper components that reach NO pad of the net
    (#217 orphan-island class): dead copper stranded by rip/reroute churn
    (hackrf VREGMODE: 4 segments / 2.84mm connected to nothing).

    Detection rides check_net_connectivity's own graph -- vias, T-junctions,
    cap overlap, and zone-outline membership all count as connections -- so a
    removed island is one the authoritative model calls pad-less. Removing it
    cannot change any pad's connectivity by construction (maximal component
    with no pad in it). Components containing graphics copper (#337 immutable
    art) are skipped whole. Nets with no pads at all are left alone.

    Returns (islands_removed, segments_removed, original_segments_to_strip,
    original_vias_to_strip, vias_removed); this-run copper is dropped from its
    result's write-list in place, original input copper is returned for the
    writer's strip lists (an island's via barrel would otherwise ship
    floating). `vias_removed` counts BOTH sources, so a via-only island (#659)
    is reportable -- it has no segments at all.
    """
    from collections import defaultdict
    from check_connected import check_net_connectivity
    from geometry_utils import UnionFind

    seg_owner = {}
    for r in results:
        for s in r.get('new_segments') or []:
            seg_owner[id(s)] = r
    via_owner = {}
    for r in results:
        for v in r.get('new_vias') or []:
            via_owner[id(v)] = r

    # Nets are gathered from VIAS as well as segments (#659 follow-up): a
    # failed reroute strips a net's tracks and leaves the barrels behind, so
    # the net's whole remaining copper can be via-only -- invisible to a scan
    # seeded from pcb_data.segments. Measured on spartan6_4layer step 6:
    # /GPIOS/GPIO-P27 went from 28 segments + 6 vias to 0 segments + 6 bare
    # vias, and no cleanup in the codebase could see any of them.
    net_ids = {s.net_id for s in pcb_data.segments
               if scope_net_ids is None or s.net_id in scope_net_ids}
    net_ids |= {v.net_id for v in pcb_data.vias
                if scope_net_ids is None or v.net_id in scope_net_ids}
    net_ids.discard(0)

    islands_removed = 0
    removed_ids = set()
    removed_via_ids = set()
    originals: List[Segment] = []
    original_vias: List = []
    # Each net's items in board order, grouped in one pass (a pass per net
    # over every segment was 729 x 104k checks per call on a large board).
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        segs_by_net[s.net_id].append(s)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    zones_by_net = defaultdict(list)
    for z in (getattr(pcb_data, 'zones', []) or []):
        zones_by_net[z.net_id].append(z)
    for net_id in net_ids:
        pads = pcb_data.pads_by_net.get(net_id, [])
        if not pads:
            continue
        net_segs = list(segs_by_net.get(net_id, ()))
        net_vias = list(vias_by_net.get(net_id, ()))
        net_zones = list(zones_by_net.get(net_id, ()))
        if not net_segs and not net_vias:
            continue
        r = check_net_connectivity(net_id, net_segs, net_vias, pads,
                                   net_zones, return_graph=True,
                                   pcb_data=pcb_data)
        graph = r.get('graph')
        if not graph:
            continue
        uf = UnionFind()
        for a, b in graph.get('edges', []):
            uf.union(a, b)
        pad_roots = {uf.find(rep)
                     for rep in graph.get('pad_index_repr', {}).values()}
        # Zone-anchored copper is NOT orphaned (#659 follow-up): a stitch via
        # or a feed stub whose only tie is the net's pour reaches the net
        # through the fill, and `pad_index_repr` alone cannot say so. The
        # oracle's own debris deleter already excludes zone roots; matching it
        # here can only make this pass MORE conservative, never delete more.
        pad_roots |= {uf.find(rep)
                      for rep in graph.get('zone_index_repr', {}).values()}
        via_reprs = graph.get('via_index_repr', {})
        comp_segs = defaultdict(list)
        for i, s in enumerate(net_segs):
            comp_segs[uf.find(2 * i)].append(s)
        # A component can be VIA-ONLY, and such a component has no entry in
        # comp_segs -- the loop below would never visit it. Seed those roots
        # with an empty segment list so a bare barrel is a candidate island in
        # its own right (the graphics/keep-input guards below still apply, and
        # the via-collection step already sweeps each island's barrels).
        for j, v in enumerate(net_vias):
            rep = via_reprs.get(j)
            if rep is not None:
                comp_segs.setdefault(uf.find(rep), [])
        # The connectivity graph conducts through board art as KiCad 10 does
        # (check_connected.conducting_stroke), so a track touching a graphic
        # is normally in the graphic's component and the in-component test
        # below keeps it. Deletion must stay conservative (#337), so an island
        # is ALSO anchored by GEOMETRY: one whose copper overlaps a same-net
        # graphic capsule (at its modelled, never narrower, width) is kept.
        net_graphics = [g for g in net_segs if getattr(g, 'graphic', False)]

        def _touches_graphic(segs, vias_=()):
            from geometry_utils import segment_to_segment_distance
            for s in segs:
                for g in net_graphics:
                    if s.layer != g.layer:
                        continue
                    d = segment_to_segment_distance(
                        s.start_x, s.start_y, s.end_x, s.end_y,
                        g.start_x, g.start_y, g.end_x, g.end_y)
                    if d <= (s.width + g.width) / 2 + 1e-6:
                        return True
            # VIAS too (#659 audit follow-up). A via-only component has NO
            # segments, so the loop above was vacuous for it and a barrel
            # sitting ON a same-net graphic was swept as debris -- measured
            # on openstint /A-, where the via bridging the net's copper to
            # its 216-segment graphic disappeared and KiCad went from 0
            # unconnected items to 2: KiCad credits the art, so the via is
            # load-bearing. No layer test: a barrel spans layers.
            import math as _m
            for v in vias_:
                for g in net_graphics:
                    dx, dy = g.end_x - g.start_x, g.end_y - g.start_y
                    L2 = dx * dx + dy * dy
                    tt = (max(0.0, min(1.0, ((v.x - g.start_x) * dx
                                            + (v.y - g.start_y) * dy) / L2))
                          if L2 else 0.0)
                    d = _m.hypot(v.x - (g.start_x + tt * dx),
                                 v.y - (g.start_y + tt * dy))
                    if d <= v.size / 2.0 + g.width / 2 + 1e-6:
                        return True
            return False

        for root, segs in comp_segs.items():
            if root in pad_roots:
                continue
            if any(getattr(s, 'graphic', False) for s in segs):
                continue  # immutable input art anchors the island
            _cv_gfx = [v for j, v in enumerate(net_vias)
                       if via_reprs.get(j) is not None
                       and uf.find(via_reprs[j]) == root]
            if net_graphics and _touches_graphic(segs, _cv_gfx):
                continue  # copper abutting input art (#337): physically joined
            if any(_locked(s) for s in segs) or any(
                    _locked(v) and via_reprs.get(j) is not None
                    and uf.find(via_reprs[j]) == root
                    for j, v in enumerate(net_vias)):
                continue  # island holds KiCad-locked copper (#1261): keep it whole
            if keep_input_copper and (
                    any(id(s) not in seg_owner for s in segs)
                    or any(via_reprs.get(j) is not None
                           and uf.find(via_reprs[j]) == root
                           and id(v) not in via_owner
                           for j, v in enumerate(net_vias))):
                continue  # island contains read-only input copper: keep it whole
            islands_removed += 1
            for s in segs:
                removed_ids.add(id(s))
                if id(s) in seg_owner:
                    pass  # dropped from the write-list below
                else:
                    originals.append(s)
            # The island's vias go with it (a barrel with its tracks removed
            # would ship floating).
            for j, v in enumerate(net_vias):
                rep = via_reprs.get(j)
                if rep is not None and uf.find(rep) == root:
                    removed_via_ids.add(id(v))
                    if id(v) not in via_owner:
                        original_vias.append(v)

    if not removed_ids and not removed_via_ids:
        return 0, 0, [], [], 0
    for r in results:
        segs = r.get('new_segments')
        if segs:
            r['new_segments'] = [s for s in segs if id(s) not in removed_ids]
        rv = r.get('new_vias')
        if rv:
            r['new_vias'] = [v for v in rv if id(v) not in removed_via_ids]
    pcb_data.segments = [s for s in pcb_data.segments
                         if id(s) not in removed_ids]
    pcb_data.vias = [v for v in pcb_data.vias
                     if id(v) not in removed_via_ids]
    return (islands_removed, len(removed_ids), originals, original_vias,
            len(removed_via_ids))


def _body_anchor_models(all_net_segs, vias, pads_n, cell):
    """The per-net models `trim_tail_at_body_anchor` reads: ``(via_pts,
    pad_pts, degree, seg_index, fills)``, ``fills`` the net's own filled
    copper art (`own_fill_shapes`).

    Rebuilding these inside the per-segment call is quadratic; a caller that
    trims many segments on one net builds them once.
    """
    from collections import defaultdict

    def key(x, y, layer):
        return (round(x, 3), round(y, 3), layer)

    via_pts = [(v.x, v.y, getattr(v, 'size', 0.6)) for v in (vias or ())]
    pad_pts = []
    for p in (pads_n or ()):
        px = getattr(p, 'global_x', getattr(p, 'x', 0.0))
        py = getattr(p, 'global_y', getattr(p, 'y', 0.0))
        psize = max(getattr(p, 'size_x', 0.5), getattr(p, 'size_y', 0.5))
        pad_pts.append((px, py, psize, getattr(p, 'layers', [])))
    degree = defaultdict(int)
    seg_index = defaultdict(list)
    for o in all_net_segs:
        degree[key(o.start_x, o.start_y, o.layer)] += 1
        degree[key(o.end_x, o.end_y, o.layer)] += 1
        lo_x = int(min(o.start_x, o.end_x) // cell)
        hi_x = int(max(o.start_x, o.end_x) // cell)
        lo_y = int(min(o.start_y, o.end_y) // cell)
        hi_y = int(max(o.start_y, o.end_y) // cell)
        for cx in range(lo_x, hi_x + 1):
            for cy in range(lo_y, hi_y + 1):
                seg_index[(o.layer, cx, cy)].append(o)
    return via_pts, pad_pts, degree, seg_index, own_fill_shapes(all_net_segs)


def trim_tail_at_body_anchor(s, all_net_segs, vias, pads_n, tol: float = None,
                             zones_n=(), via_pts=None, pad_pts=None,
                             degree=None, seg_index=None, cell: float = 1.0,
                             ends=(True, False), fills=None):
    """The Segment to keep when ``s`` carries a dead tail past a body anchor.

    ``s`` has one free end (degree 1, not on a pad/via/another same-net track)
    and, on its body, the FIRST same-net anchor from that end: a via, another
    segment's endpoint teeing in, or another track crossing (a T or an X).
    The copper from the free end to that anchor is dead, so cutting ``s`` at
    the anchor loses nothing; the returned ``(Segment, free_is_start)`` is that
    shortened copy. ``free_is_start`` says which end was cut.

    None when there is no such tail: no degree-1 free end, no body anchor, or
    the anchor's copper still touches the free end (KiCad does not report a
    dangling end there, #1870).

    ``ends`` names the ends to try (``True`` = the start end), first proposal
    wins. A caller that gates the proposal asks one end at a time, so a refused
    trim at one end still lets the other end's tail be cut.

    Pure: no mutation. ``via_pts`` / ``pad_pts`` / ``degree`` / ``seg_index``
    / ``fills`` may be passed when a caller already built the net's models
    (`_body_anchor_models`; the cleanup does); otherwise they are built here.
    The pad test is layer-scoped (`endpoint_reaches_pad`), not the radial one
    `_point_anchored` uses. An end inside the net's own filled copper art,
    which the track enters there, is joined (`_fill_anchors_end`): the copper
    past the art's outline is not a tail.
    """
    from connectivity import end_touches
    if tol is None:
        tol = COINCIDENCE_TOL

    def key(x, y, layer):
        return (round(x, 3), round(y, 3), layer)

    if (via_pts is None or pad_pts is None or degree is None
            or seg_index is None):
        via_pts, pad_pts, degree, seg_index, fills = _body_anchor_models(
            all_net_segs, vias, pads_n, cell)
    elif fills is None:
        fills = own_fill_shapes(all_net_segs)

    dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
    L2 = dx * dx + dy * dy
    if L2 < 1e-9:
        return None
    for free_is_start in ends:
        fx, fy = (s.start_x, s.start_y) if free_is_start else (s.end_x, s.end_y)
        if degree[key(fx, fy, s.layer)] != 1:
            continue
        if _point_anchored(fx, fy, s.layer, via_pts, pad_pts,
                           seg_index, cell, s, tol, fills=fills):
            continue
        # Exact pad anchoring: _point_anchored's pad test is RADIAL, which
        # both over- and under-credits; a stub touching real pad copper ON ITS
        # OWN LAYER is never a dangle (#1524).
        if any(endpoint_reaches_pad(fx, fy, s.width / 2, (s.layer,), p)
               for p in (pads_n or ())):
            continue
        # A free end inside a same-net zone outline may be carried by the
        # FILL (plane region-join tracks end bare in fill by design).
        if zones_n:
            from check_connected import point_in_polygon
            if any(z.layer == s.layer
                   and point_in_polygon(fx, fy, z.polygon)
                   for z in zones_n):
                continue
        # Anchors on the body: same-net via barrels overlapping the
        # centerline, other same-net segments' endpoints teeing in, and
        # (since #1732) another same-net track crossing the body.
        seg_len = math.sqrt(L2)
        lo_d = max(tol, 0.05)
        cands = []
        for vx, vy, vsize in via_pts:
            t = ((vx - s.start_x) * dx + (vy - s.start_y) * dy) / L2
            d_from_start = t * seg_len
            d_from_end = (1 - t) * seg_len
            if d_from_start <= lo_d or d_from_end <= lo_d:
                continue
            cx_, cy_ = s.start_x + t * dx, s.start_y + t * dy
            if math.hypot(vx - cx_, vy - cy_) < (vsize + s.width) / 2 - 1e-6:
                cands.append((t, math.hypot(vx - fx, vy - fy), vsize))
        for o in all_net_segs:
            if o is s or o.layer != s.layer:
                continue
            o_dist = _pt_seg_dist(fx, fy, o.start_x, o.start_y,
                                  o.end_x, o.end_y)
            for ox, oy in ((o.start_x, o.start_y), (o.end_x, o.end_y)):
                t = ((ox - s.start_x) * dx + (oy - s.start_y) * dy) / L2
                d_from_start = t * seg_len
                d_from_end = (1 - t) * seg_len
                if d_from_start <= lo_d or d_from_end <= lo_d:
                    continue
                cx_, cy_ = s.start_x + t * dx, s.start_y + t * dy
                if math.hypot(ox - cx_, oy - cy_) < (o.width + s.width) / 2 - 1e-6:
                    cands.append((t, o_dist, o.width))
            t = _x_crossing(s, o)
            if t is not None and lo_d < t * seg_len < seg_len - lo_d:
                cands.append((t, o_dist, o.width))
        if not cands:
            continue
        t_anchor = (min if free_is_start else max)(c[0] for c in cands)
        nx, ny = s.start_x + t_anchor * dx, s.start_y + t_anchor * dy
        tail_len = math.hypot(fx - nx, fy - ny)
        if tail_len <= tol or any(end_touches(d, s.width, w)
                                  for _t, d, w in cands):
            continue
        return (Segment(
            start_x=(nx if free_is_start else s.start_x),
            start_y=(ny if free_is_start else s.start_y),
            end_x=(s.end_x if free_is_start else nx),
            end_y=(s.end_y if free_is_start else ny),
            width=s.width, layer=s.layer, net_id=s.net_id), free_is_start)
    return None


def trim_dangles_past_body_anchor(results, pcb_data: PCBData, scope_net_ids=None,
                                  tol: float = None,
                                  keep_input_copper: bool = False) -> Tuple[int, List[Segment]]:
    """Shorten a dead-end segment back to the LAST same-net anchor on its BODY
    (#347, core1106 CLK1P tail).

    sweep_dead_ends works at SEGMENT granularity: a segment whose free end
    dangles but whose body is T-anchored mid-span (a via sits ON the trace, or
    another trace tees into it) is load-bearing THROUGH the anchor, so the
    whole-segment prune correctly keeps it -- and the copper past the anchor
    ships as a dangling antenna (a partial-restore kept piece that a reconnect
    joined mid-body). The correct cleanup is a split: trim the free end back
    to the anchor point.

    Only trims when the free end has degree 1 and is itself unanchored (the
    same tests the pruner uses), and only back to a same-net via on the body
    or another same-net segment endpoint teeing into the body. In-run
    segments are shortened in place; original input segments are replaced
    (old one returned for the writer's strip list, shortened copy appended to
    ``results`` as cleanup copper). Returns (n_trimmed, originals_to_strip).
    """
    from collections import defaultdict
    from connectivity import end_touches
    if tol is None:
        from connectivity import COINCIDENCE_TOL
        tol = COINCIDENCE_TOL

    routed_seg_ids = set()
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_ids.add(id(s))

    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            segs_by_net[s.net_id].append(s)

    from check_connected import check_net_connectivity

    n_trimmed = 0
    originals_to_strip: List[Segment] = []
    replacements: List[Segment] = []
    _CELL = 1.0
    for net_id, all_net_segs in ticking(segs_by_net.items()):
        # Graphics copper (#337) is immutable but CONDUCTS: it participates in
        # the degree map, the tee-anchor scan and the connectivity gate; only
        # non-graphic segments are trim candidates. Under keep_input_copper,
        # input segments are read-only too: they anchor (all_net_segs feeds
        # every model) but are never split-trimmed.
        net_segs = [s for s in all_net_segs if not getattr(s, 'graphic', False)
                    and not _locked(s)   # #1261
                    and not (keep_input_copper and id(s) not in routed_seg_ids)]
        if not net_segs:
            continue
        vias = [v for v in pcb_data.vias if v.net_id == net_id]
        pads_n = pcb_data.pads_by_net.get(net_id, [])
        zones_n = [z for z in (getattr(pcb_data, 'zones', []) or [])
                   if z.net_id == net_id]
        base_disc = None  # lazily computed only when a trim is proposed
        via_pts, pad_pts, degree, seg_index, fills = _body_anchor_models(
            all_net_segs, vias, pads_n, _CELL)

        for s in list(net_segs):
            for _end in (True, False):
                _trim = trim_tail_at_body_anchor(
                    s, all_net_segs, vias, pads_n, tol=tol, zones_n=zones_n,
                    via_pts=via_pts, pad_pts=pad_pts, degree=degree,
                    seg_index=seg_index, cell=_CELL, ends=(_end,), fills=fills)
                if _trim is None:
                    continue
                _twin, _free_is_start = _trim
                # Connectivity gate (parity with every other subtractive
                # pass): the trim must not strand a pad under the
                # authoritative model INCLUDING zones. The anchor heuristics
                # are a proposal; this is the safety.
                if base_disc is None:
                    _zcv_t = None
                    if zones_n:
                        from check_connected import make_real_fill_validator
                        _zcv_t = make_real_fill_validator(pcb_data, net_id)
                    _trim_zcv = _zcv_t
                    _base_r = check_net_connectivity(
                        net_id, all_net_segs, vias, pads_n, zones_n,
                        zone_credit_validator=_trim_zcv, return_graph=True,
                        pcb_data=pcb_data)
                    base_disc = len(_base_r['disconnected_pads'])
                    _tprot_roots, _tprot_uf = \
                        _base_disconnected_component_ids(_base_r.get('graph'))
                if _tprot_roots and _tprot_uf is not None:
                    try:
                        _si = all_net_segs.index(s)
                        if _tprot_uf.find(2 * _si) in _tprot_roots:
                            continue  # protected component: never trim
                    except ValueError:
                        pass
                _trial = [x for x in all_net_segs if x is not s] + [_twin]
                if len(check_net_connectivity(
                        net_id, _trial, vias, pads_n, zones_n,
                        zone_credit_validator=_trim_zcv,
                        pcb_data=pcb_data)['disconnected_pads']) \
                        > base_disc:
                    continue
                if id(s) in routed_seg_ids:
                    s.start_x, s.start_y = _twin.start_x, _twin.start_y
                    s.end_x, s.end_y = _twin.end_x, _twin.end_y
                else:
                    originals_to_strip.append(s)
                    replacements.append(_twin)
                    pcb_data.segments = [x for x in pcb_data.segments if x is not s]
                    pcb_data.segments.append(_twin)
                n_trimmed += 1
                break  # one trim per segment per pass

    if replacements:
        results.append({'new_segments': replacements, 'new_vias': [],
                        'cleanup': 'dangle_trim'})
    return n_trimmed, originals_to_strip


def _pt_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    """Shortest distance from point (px,py) to segment (x1,y1)-(x2,y2)."""
    dx, dy = x2 - x1, y2 - y1
    if dx == 0.0 and dy == 0.0:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def neck_wide_segments_grazing_pads(results, pcb_data, config) -> int:
    """Neck any routed segment wider than its layer default, or than the pad it ends
    in, that VIOLATES clearance with a foreign-net pad on its layer.

    A wide power trunk that ROUTES SUCCESSFULLY at full width (necked_down=False,
    so the routing-time neck-down never runs) keeps its full width into a fanout
    via-in-pad terminal; the router exempts the terminal region, so the wide copper
    overlaps the neighbouring foreign pad on a fine-pitch part (VSYS->U7.D1 shorting
    GND pad U7.C1). Necking the offending segment to the layer default restores
    clearance without moving the centreline, so connectivity is preserved.

    A track of the run's own width may be too wide for the pad it ends in: in the
    middle of a pin of 0.2 mm at 0.4 mm pitch, 0.3 mm of track stand 0.15 from the
    next one, which the pin itself is 0.2 from. The router necks the ends of the
    routes it searches (_neck_terminal_grazes), the plan of all nets lays its own as
    wide as the rest. Such an end goes to its pad's width, where the run may narrow:
    whether it clears there or not, for it is then no nearer to the next pin than
    the pad is.

    Else only segments that (a) violate at full width AND (b) clear at the default width
    are necked -- a legitimately-clear wide trunk is left alone, and a violation
    necking can't fix is left for the DRC report. The default width is no less
    than what a rule of the board asks of the net on the layer, or in the rule
    area the segment lies in (config.neck_floor). Returns the count necked.
    """
    from net_queries import expand_pad_layers
    from collections import defaultdict
    from dataclasses import replace
    from check_drc import check_pad_segment_overlap, point_to_pad_distance
    from area_clearance import most_asked
    from fab_tiers import may_narrow, note_narrowing
    from single_ended_routing import _OutlinePads, _apart_at_least, _fab_track_floor
    fab_w = _fab_track_floor(pcb_data) if may_narrow() else None
    by_net = defaultdict(list)              # [(the width of a pad of the net, the pad)], the finest first
    ends_in = {}                            # {net id: those pads by place, in that order}

    def _end_pad_width(seg):
        """The width of the finest pad of the net that `seg` ends in and is wider than, no less than the run may draw; None: none"""
        if fab_w is None:
            return None
        its = by_net.get(seg.net_id, ())
        if seg.net_id not in ends_in:
            index = ends_in[seg.net_id] = BoxIndex(0.0)
            for _w, p in its:
                index.add(*copper_box(p))
        ends = (seg.start_x, seg.start_y), (seg.end_x, seg.end_y)
        for w, p in (its[k] for k in sorted({k for end in ends for k in ends_in[seg.net_id].near(*end, *end)})):
            if w >= seg.width - 1e-6:
                return None
            if seg.layer in expand_pad_layers(p.layers, config.layers) and min(
                    point_to_pad_distance(seg.start_x, seg.start_y, p), point_to_pad_distance(seg.end_x, seg.end_y, p)) <= 1e-6:
                return max(w, fab_w)
        return None
    pads_by_layer = defaultdict(list)       # (a pad, and the box round its copper where it has an outline of its own)
    for fp in pcb_data.footprints.values():
        for pad in fp.pads:
            by_net[pad.net_id].append((min(pad.size_x, pad.size_y), pad))
            box = _OutlinePads([(pad.net_id, pad)]).boxes[0] if getattr(pad, 'polygons', None) else None
            for layer in expand_pad_layers(pad.layers, config.layers):
                pads_by_layer[layer].append((pad, box))
    for its in by_net.values():
        its.sort(key=lambda wp: wp[0])
    # #436: pairwise clearance = max(seg-net floor, foreign-pad class,
    # pad local_clearance override), not the flat global clearance.
    nc = getattr(config, 'net_clearances', None) or None
    def _own(nid):
        if not nc:
            return config.clearance
        return max(config.clearance, nc.get(nid, config.clearance))
    _area = getattr(config, 'area_clearance', None)
    # (the pads of a layer by place, each with the most that any track keeps from it)
    most, pads_at = max(most_asked(config), config.clearance, *(nc or {}).values()), {}

    def near(seg):
        if seg.layer not in pads_at:
            index = pads_at[seg.layer] = BoxIndex(0.0)
            for pad, box in pads_by_layer.get(seg.layer, ()):
                far, half = config.pad_override_clearance(most, pad, layer=seg.layer), math.hypot(pad.size_x, pad.size_y) / 2.0
                x0, y0, x1, y1 = box or (pad.global_x - half, pad.global_y - half, pad.global_x + half, pad.global_y + half)
                index.add(x0 - far, y0 - far, x1 + far, y1 + far)
        its, half = pads_by_layer.get(seg.layer, ()), seg.width / 2.0
        return [its[k] for k in pads_at[seg.layer].near(min(seg.start_x, seg.end_x) - half, min(seg.start_y, seg.end_y) - half,
                                                       max(seg.start_x, seg.end_x) + half, max(seg.start_y, seg.end_y) + half)]
    necked = 0
    for r in ticking(results):
        for seg in r.get('new_segments', []):
            # (the widths it may go to, the widest first: the run's, and that of the finer pad it ends in)
            default_w, end_w = config.get_track_width(seg.layer), _end_pad_width(seg)
            to = [w for w in (default_w, end_w) if w is not None and w < seg.width - 1e-9 and w <= default_w]
            to = [w for w in (config.neck_floor(seg.net_id, seg.layer, w, seg) for w in to) if w < seg.width - 1e-9]
            if not to:
                continue
            in_pad, widths = to[-1] if end_w is not None and end_w <= default_w else None, len(to)
            own = _own(seg.net_id)
            _own_i = (-1 if _area is None else
                      _area.own_index(seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                                      seg.layer))
            for pad, box in near(seg):
                if pad.net_id == seg.net_id or pad.net_id == 0:
                    continue
                _pair = max(own, _own(pad.net_id))
                if _area is not None:
                    # #1843: a rule area binding the pair sets its value
                    _pair = _area.pair_value(_own_i, _area.pad_index(pad, seg.layer),
                                             _pair, seg.layer)
                clr = config.pad_override_clearance(_pair, pad, layer=seg.layer)
                d = _pt_seg_dist(pad.global_x, pad.global_y,
                                 seg.start_x, seg.start_y, seg.end_x, seg.end_y)
                # Cheap REJECT on the CIRCUMSCRIBED circle, which contains every
                # rect/roundrect/oval pad at any rotation -- max(size)/2 does not
                # reach a rect's corners, so it rejected real corner grazes.
                # Custom-polygon copper can extend past size_x/size_y: its own
                # box says.
                if (d - math.hypot(pad.size_x, pad.size_y) / 2.0 if box is None
                        else _apart_at_least(box, seg.start_x, seg.start_y, seg.end_x, seg.end_y)) \
                        - seg.width / 2.0 >= clr:
                    continue
                # Decide on the exact copper check_drc grades (rect/roundrect/
                # oval/custom polygon, rect_rotation). The circle alone necked
                # legal traces beside elongated pads and missed real grazes.
                if check_pad_segment_overlap(pad, seg, clr, config.layers, 0.0)[0]:
                    w = next((w for w in to if not check_pad_segment_overlap(
                        pad, replace(seg, width=w), clr, config.layers, 0.0)[0]), in_pad)
                    if w is None:
                        continue
                    if w < default_w - 1e-9:
                        note_narrowing(seg.net_id, 'track_width', seg.width, w, 'an end in a finer pad')
                    seg.width = w
                    necked += len(to) == widths     # (once a track, whatever stands beside it)
                    to = [x for x in to if x < w - 1e-9]
                    if not to:
                        break
    return necked


def _prune_net_cycles(net_id: int, net_segs: List[Segment], net_vias, net_pads,
                      fgrid, fcell: float, fmax_rad: float, clearance: float,
                      protected_ids=None):
    """Reduce one net's routed copper to a spanning tree (forest if split).

    Builds a spanning tree by union-find over the segments, so every segment that
    would close a cycle (endpoints already connected) is REDUNDANT and removed,
    while every structural (bridge) segment is kept -- connectivity is preserved
    exactly. Nodes are keyed by (x, y, layer); vias and through-hole pads join the
    layer-nodes at their location (a via/TH pad connects all copper there), so
    cross-layer connectivity is modelled and inter-layer loops are found.

    Segments are processed non-grazing-and-short first, so a segment that grazes
    foreign copper (within ``clearance``) is the one left as the redundant cycle
    edge and dropped (removing a graze that sits on a loop, e.g. the RAM_A9 short,
    for free). Returns (kept, removed)."""
    if len(net_segs) < 3:
        return net_segs, []
    from connectivity import COINCIDENCE_TOL
    tol = COINCIDENCE_TOL  # THE endpoint coincidence tolerance (#320)

    def grazes(s):
        # Query only the foreign copper whose CENTRE could lie within
        # (rad + hw + clearance) of the segment; fmax_rad bounds the unknown per-item
        # rad so the exact circle test below still sees every real graze. Formerly an
        # O(all pads+vias) scan per segment -- the cycle prune's dominant cost.
        hw = s.width / 2.0
        margin = fmax_rad + hw + clearance
        lo_x = int((min(s.start_x, s.end_x) - margin) // fcell)
        hi_x = int((max(s.start_x, s.end_x) + margin) // fcell)
        lo_y = int((min(s.start_y, s.end_y) - margin) // fcell)
        hi_y = int((max(s.start_y, s.end_y) + margin) // fcell)
        for gx in range(lo_x, hi_x + 1):
            for gy in range(lo_y, hi_y + 1):
                for cx, cy, rad, n, layers in fgrid.get((gx, gy), ()):
                    if n == net_id:
                        continue
                    if layers is not None and s.layer not in layers:
                        continue
                    if _pt_seg_dist(cx, cy, s.start_x, s.start_y, s.end_x, s.end_y) < rad + hw + clearance:
                        return True
        return False

    # --- Phase 1: cluster segment endpoints into NODES (real connectivity) ---
    # Each segment contributes two "ports" (its endpoints). Ports coincide (same
    # node) when they match on the same layer, OR are bridged across layers by a
    # via / through-hole pad (joined by its copper size, like KiCad). This mirrors
    # check_net_connectivity so the via-pad-to-trace touch that exact-match misses
    # is captured -- without it the net looks split and loops are missed.
    ports = []  # (x, y, layer, seg_index, end 0/1)
    for i, s in enumerate(net_segs):
        ports.append((s.start_x, s.start_y, s.layer, i, 0))
        ports.append((s.end_x, s.end_y, s.layer, i, 1))

    pp = list(range(len(ports)))

    def pfind(x):
        while pp[x] != x:
            pp[x] = pp[pp[x]]
            x = pp[x]
        return x

    def punion(a, b):
        ra, rb = pfind(a), pfind(b)
        if ra != rb:
            pp[ra] = rb

    n = len(ports)
    # Same-layer coincidence via the ONE shared primitive (#320) -- replaces
    # an O(n^2) pairwise loop with spatial hashing, same tolerance.
    from connectivity import cluster_coincident_points
    _roots = cluster_coincident_points([(p[0], p[1], p[2]) for p in ports], tol)
    _first_in_cluster = {}
    for a in range(n):
        r = _roots[a]
        if r in _first_in_cluster:
            punion(_first_in_cluster[r], a)
        else:
            _first_in_cluster[r] = a

    # Vias and through-hole pads bridge layers: union all ports within the
    # connector's copper reach (size/4, >= tol), regardless of layer.
    def join_near(cx, cy, reach):
        near = [i for i in range(n) if math.hypot(ports[i][0] - cx, ports[i][1] - cy) < reach]
        for j in near[1:]:
            punion(near[0], j)

    for v in (net_vias or []):
        join_near(v.x, v.y, max(getattr(v, 'size', 0.6) / 4.0, tol))
    for pad in (net_pads or []):
        if getattr(pad, 'drill', 0) and pad.drill > 0:
            reach = max(max(pad.size_x, pad.size_y) / 4.0, tol)
            join_near(getattr(pad, 'global_x', 0.0), getattr(pad, 'global_y', 0.0), reach)

    # --- Phase 2: T-junction-aware spanning tree; redundant segments removed ---
    # A segment "touches" its two endpoint clusters AND any cluster that lies on
    # its INTERIOR (a T-junction). A segment running collinear on top of another
    # lands on the other's interior, so overlapping copper is caught the same way.
    # Keeping a segment connects every node it touches; a segment all of whose
    # touched nodes are already connected adds no connectivity -- it is a loop /
    # overlap and is removed. Processed non-grazing-and-short first so a grazing or
    # overlapping segment is the redundant one dropped.
    from collections import defaultdict
    from check_connected import point_on_segment, points_match

    reps = {}
    rep_layers = defaultdict(set)
    for i in range(n):
        r = pfind(i)
        reps.setdefault(r, (ports[i][0], ports[i][1]))
        rep_layers[r].add(ports[i][2])
    rep_items = list(reps.items())

    touched = []
    for i, s in enumerate(net_segs):
        ra, rb = pfind(2 * i), pfind(2 * i + 1)
        nodes = {ra, rb}
        if ra != rb:
            for r, (cx, cy) in rep_items:
                if r == ra or r == rb or s.layer not in rep_layers[r]:
                    continue
                if point_on_segment(cx, cy, s.start_x, s.start_y, s.end_x, s.end_y, tol) \
                   and not points_match(cx, cy, s.start_x, s.start_y, tol) \
                   and not points_match(cx, cy, s.end_x, s.end_y, tol):
                    nodes.add(r)
        touched.append(nodes)

    cpar = {r: r for r in reps}

    def cfind(x):
        while cpar[x] != x:
            cpar[x] = cpar[cpar[x]]
            x = cpar[x]
        return x

    order = sorted(range(len(net_segs)),
                   key=lambda i: (grazes(net_segs[i]),
                                  math.hypot(net_segs[i].end_x - net_segs[i].start_x,
                                             net_segs[i].end_y - net_segs[i].start_y)))
    kept, removed = [], []
    for i in order:
        roots = {cfind(r) for r in touched[i]}
        if len(roots) <= 1:
            removed.append(net_segs[i])  # adds no new connectivity -> redundant loop/overlap
        else:
            base = next(iter(touched[i]))
            for r in touched[i]:
                ra, rb = cfind(base), cfind(r)
                if ra != rb:
                    cpar[ra] = rb
            kept.append(net_segs[i])

    if not removed:
        return kept, []
    # Validate each PROPOSED removal against the authoritative connectivity oracle.
    # The clustering above can over-merge (its tolerances differ from
    # check_connected's), so a proposed-redundant segment may actually be
    # load-bearing; checking each removal guarantees we never split the net. Drop
    # grazing, then longer, candidates first.
    from check_connected import check_net_connectivity
    base = check_net_connectivity(net_id, net_segs, net_vias, net_pads)
    if base.get('connected') is False:
        return net_segs, []
    base_comps = base.get('num_components') or 1
    base_disc = len(base.get('disconnected_pads') or [])
    # Pad coverage points, mirroring sweep_dead_ends' via-support model exactly.
    pad_cover = []
    for p in (net_pads or []):
        px = getattr(p, 'global_x', getattr(p, 'x', 0.0))
        py = getattr(p, 'global_y', getattr(p, 'y', 0.0))
        ps = max(getattr(p, 'size_x', 0.5), getattr(p, 'size_y', 0.5))
        pad_cover.append((px, py, ps))

    def supported_vias(seglist):
        # A via survives sweep_dead_ends only if a kept same-net segment endpoint
        # lands within 0.05mm of it, or a pad covers it (see sweep_dead_ends).
        out = set()
        for i, v in enumerate(net_vias or []):
            if any(math.hypot(v.x - sg.start_x, v.y - sg.start_y) < 0.05 or
                   math.hypot(v.x - sg.end_x, v.y - sg.end_y) < 0.05 for sg in seglist) \
               or any(math.hypot(v.x - cx, v.y - cy) < cs / 2 + 0.05
                      for cx, cy, cs in pad_cover):
                out.add(i)
        return out

    cur = list(net_segs)
    cur_supported = supported_vias(cur)
    safe_removed = []
    for s in ticking(sorted(removed, key=lambda s: (not grazes(s),
                            -math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)))):
        if protected_ids and id(s) in protected_ids:
            continue  # read-only input copper: a loop through it stays closed
        trial = [x for x in cur if x is not s]
        t = check_net_connectivity(net_id, trial, net_vias, net_pads)
        if not (t.get('connected') and (t.get('num_components') or 1) <= base_comps
                and len(t.get('disconnected_pads') or []) <= base_disc):
            continue
        # Don't strip the last segment anchoring a via: check_net_connectivity
        # credits via-copper overlap and reports "still connected", but
        # sweep_dead_ends would then cull the now-unsupported via and disconnect
        # the net (issue #209). Reject any removal that drops a via's support.
        trial_supported = supported_vias(trial)
        if trial_supported < cur_supported:
            continue
        cur = trial
        cur_supported = trial_supported
        safe_removed.append(s)
    return cur, safe_removed


def prune_redundant_cycles(results, pcb_data: PCBData, scope_net_ids=None,
                           clearance: float = 0.1,
                           keep_input_copper: bool = False,
                           keep_middles: float = 0.0) -> Tuple[int, int, List[Segment]]:
    """Enforce the per-net TREE invariant: remove redundant cycle edges (the cycle
    analog of sweep_dead_ends).

    A multipoint net is routed as an MST (a tree on pads), but the incremental
    repair layer -- rip+restore and failed-edge retry -- re-adds obstacle-exempt
    same-net copper to reconnect pads WITHOUT enforcing acyclicity, so cycles
    accumulate (e.g. RAM_A9: 3 loops / 27 segments for a 3-pad net, with the short
    sitting on a loop edge). This breaks every cycle by dropping a redundant
    (non-bridge) segment, keeping all pads/vias connected, preferring to drop one
    that grazes foreign copper. Nets with a copper pour/zone are skipped (planes
    are meshes, not trees). Mirrors sweep_dead_ends' write-list sync; also drops
    removed routed copper from pcb_data so the later passes see the tree.
    ``keep_middles``: of the copper the run was given what leads a track on to
    the middle of its pad or via (as near to it as that, in mm) stays, though
    the pad's own copper closes a loop with it (pieces_to_middles).

    Returns (segments_removed, nets_pruned, original_segments_to_remove)."""
    from collections import defaultdict

    routed_seg_ids = set()
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_ids.add(id(s))

    # Foreign copper (other nets' pads + vias), built once for the grazing test.
    copper = set(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    foreign = []
    for fp in pcb_data.footprints.values():
        for p in fp.pads:
            rad = max(p.size_x, p.size_y) / 2.0
            if rad <= 0:
                continue
            if p.drill and p.drill > 0:
                layers = None
            else:
                pl = set(p.layers or [])
                on = frozenset(l for l in pl if l in copper)
                layers = None if any(l == '*.Cu' for l in pl) else (on or None)
            foreign.append((p.global_x, p.global_y, rad, p.net_id, layers))
    for v in pcb_data.vias:
        foreign.append((v.x, v.y, v.size / 2.0, v.net_id, None))

    # Spatial index over foreign copper (bucketed by centre cell) so the per-segment
    # grazing-order test in _prune_net_cycles is local, not O(all pads+vias).
    _FCELL = 1.0
    fmax_rad = max((it[2] for it in foreign), default=0.0)
    fgrid = defaultdict(list)
    for it in foreign:
        fgrid[(int(it[0] // _FCELL), int(it[1] // _FCELL))].append(it)

    zoned_nets = {z.net_id for z in (getattr(pcb_data, 'zones', []) or [])}
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            if getattr(s, 'graphic', False):
                continue  # copper graphics are immutable input art (#337)
            segs_by_net[s.net_id].append(s)

    removed_routed_ids = set()
    original_to_remove = []
    nets_pruned = 0
    from check_connected import check_net_connectivity

    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    for net_id, net_segs in ticking(segs_by_net.items()):
        if net_id in zoned_nets:  # planes / pours are meshes, not trees
            continue
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_vias = vias_by_net.get(net_id, [])
        _lead = pieces_to_middles(net_segs, net_vias, net_pads, sorted(copper), keep_middles) if keep_middles else ()
        _protected = ({id(s) for i, s in enumerate(net_segs)
                       if _locked(s)   # #1261: locked copper never pruned
                       or ((keep_input_copper or i in _lead) and id(s) not in routed_seg_ids)}
                      or None)
        kept, removed = _prune_net_cycles(net_id, net_segs, net_vias,
                                          net_pads, fgrid, _FCELL, fmax_rad, clearance,
                                          protected_ids=_protected)
        # #319: never break a "loop" whose alternate path is only a soft joint.
        kept, removed = _restore_soft_joint_bridges(kept, removed, net_vias, net_pads)
        if not removed:
            continue
        # Safety: the cycle model uses tolerance clustering which can imperfectly
        # merge nodes -- so VERIFY with the authoritative connectivity check that
        # the prune did not split the net or strand a pad; if it did, revert this
        # net (drop nothing). The pass can then only ever remove truly-redundant
        # copper.
        before = check_net_connectivity(net_id, net_segs, net_vias, net_pads)
        after = check_net_connectivity(net_id, kept, net_vias, net_pads)
        if (before.get('connected') and not after.get('connected')) or \
           len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or \
           (after.get('num_components') or 1) > (before.get('num_components') or 1):
            continue  # revert: keep all of this net's copper
        nets_pruned += 1
        for s in removed:
            if id(s) in routed_seg_ids:
                removed_routed_ids.add(id(s))
            else:
                original_to_remove.append(s)

    if removed_routed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_routed_ids]
    if removed_routed_ids or original_to_remove:
        orig_ids = {id(s) for s in original_to_remove}
        pcb_data.segments = [s for s in pcb_data.segments
                             if id(s) not in removed_routed_ids and id(s) not in orig_ids]

    return len(removed_routed_ids) + len(original_to_remove), nets_pruned, original_to_remove


def excise_via_shorted_loops(results, pcb_data: PCBData, scope_net_ids=None,
                             keep_input_copper: bool = False) -> Tuple[int, int]:
    """Cut out a loop of routed copper that its own via shorts (#1978).

    A track ``E`` that passes over a same-net via ``V`` mid-span -- its
    copper overlapping the via's, its two ends both clear of it -- is joined
    to ``V`` there, as check_connected and KiCad join it (#1969). When the
    copper on one side of ``E`` runs on as one unbranched chain that comes
    back into ``V``, ``E``'s piece on that side and the chain are a loop
    with both ends on ``V``: no signal travels it, but every all-copper
    measure (KiCad's skew and length rules) counts it. A coupled pair whose
    inner member turned back past its own via shipped that way, the loop
    1.8 mm of N's copper; the shipped re-match (#1622) then lengthened P to
    balance it, and the pair read matched at 0.002 mm with its pad-to-pad
    paths 1.79 mm apart.

    The cycle prune cannot see this loop: it joins a via to segment ENDS,
    and it removes whole segments, while ``E`` is load-bearing on its other
    side. So the chain is removed here and ``E`` is shortened, in place, to
    the foot of ``V``'s centre on it, inside the via's copper.

    Only routed copper is changed, never immutable copper (#1261), and only
    a pure loop: every joint of the chain is a plain two-segment vertex on
    ``E``'s layer -- no pad, no other via, no third track ending on or
    crossing the chain. Each excision is gated on check_net_connectivity,
    physical and width-clamped (#322) -- no pad stranded, no component
    added -- and undone otherwise. Nets with a zone are skipped (a pour is
    a mesh, as in prune_redundant_cycles).
    `keep_input_copper` is accepted for the pipeline's uniform signature:
    input copper is never a candidate here either way.

    Returns (loops_excised, segments_removed)."""
    from collections import defaultdict
    from check_connected import check_net_connectivity, track_reaches_pad
    from geometry_utils import via_copper_layers

    tol = COINCIDENCE_TOL
    routed_seg_ids = set()
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_ids.add(id(s))
    if not routed_seg_ids:
        return 0, 0
    copper_layers = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    zoned = {z.net_id for z in (getattr(pcb_data, 'zones', []) or [])}

    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is not None and s.net_id not in scope_net_ids:
            continue
        if s.net_id in zoned or getattr(s, 'graphic', False):
            continue
        segs_by_net[s.net_id].append(s)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        if v.net_id in segs_by_net:
            vias_by_net[v.net_id].append(v)

    def movable(s):
        return id(s) in routed_seg_ids and not _locked(s)

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected'))
                or len(after.get('disconnected_pads') or [])
                > len(before.get('disconnected_pads') or [])
                or (after.get('num_components') or 1) > (before.get('num_components') or 1))

    def ends(s):
        return ((s.start_x, s.start_y), (s.end_x, s.end_y))

    removed_ids = set()
    loops = 0
    for net_id, segs in segs_by_net.items():
        vias = [v for v in vias_by_net.get(net_id, ()) if len(v.layers or ()) >= 2]
        if not vias:
            continue
        pads = pcb_data.pads_by_net.get(net_id, [])

        def chain_back(x, y, layer, prev, e, via, r):
            """The unbranched chain from (x, y) on `layer` that comes back
            into `via`, or None."""
            chain, seen = [], {id(e)}
            for _ in range(256):
                if any(endpoint_reaches_pad(x, y, prev.width / 2, (layer,), p)
                       for p in pads):
                    return None
                for o in vias:
                    if o is not via and math.hypot(o.x - x, o.y - y) <= o.size / 2 + tol:
                        return None
                touching, teeing = [], False
                for o in live:
                    if o is prev or o.layer != layer:
                        continue
                    if any(math.hypot(ex - x, ey - y) <= tol for ex, ey in ends(o)):
                        touching.append(o)
                    elif _pt_seg_dist(x, y, o.start_x, o.start_y, o.end_x, o.end_y) <= tol:
                        teeing = True
                if teeing or len(touching) != 1:
                    return None
                nxt = touching[0]
                if id(nxt) in seen or not movable(nxt):
                    return None
                seen.add(id(nxt))
                chain.append(nxt)
                (sx, sy), (ex, ey) = ends(nxt)
                x, y = (ex, ey) if math.hypot(sx - x, sy - y) <= tol else (sx, sy)
                if math.hypot(x - via.x, y - via.y) <= r + max(nxt.width / 2 - 1e-6, tol):
                    break
                prev = nxt
            else:
                return None
            # the chain's own bodies: no third track ending on or crossing
            # them, no other via on them, no pad under them
            inner = {id(c) for c in chain}
            for c in chain:
                if any(track_reaches_pad(c, p) for p in pads):
                    return None
                for o in vias:
                    if o is not via and _pt_seg_dist(o.x, o.y, c.start_x, c.start_y,
                                                     c.end_x, c.end_y) <= o.size / 2 + c.width / 2:
                        return None
                for o in live:
                    if id(o) in inner or o.layer != c.layer:
                        continue
                    for ox, oy in ends(o):
                        if (_pt_seg_dist(ox, oy, c.start_x, c.start_y, c.end_x, c.end_y) <= tol
                                and not any(math.hypot(ox - cx, oy - cy) <= tol
                                            for cx, cy in ends(c))):
                            return None
                    if _x_crossing(c, o) is not None:
                        return None
            return chain

        def grade(universe):
            # the physical model, and the width-clamped twin the other
            # subtractive passes also gate on (#322), so the joint left
            # where E's copper overlaps the via is not a fragile one
            return (check_net_connectivity(net_id, universe, vias, pads),
                    _strict_conn_graph(net_id, universe, vias, pads, [])[0])

        live = list(segs)
        changed = True
        while changed:
            changed = False
            for via in vias:
                r = via.size / 2
                vlayers = via_copper_layers(via, copper_layers) if copper_layers \
                    else list(via.layers)
                for e in list(live):
                    if e.layer not in vlayers or not movable(e):
                        continue
                    dx, dy = e.end_x - e.start_x, e.end_y - e.start_y
                    length = math.hypot(dx, dy)
                    if length <= 2 * tol:
                        continue
                    reach = r + max(e.width / 2 - 1e-6, tol)
                    if any(math.hypot(px - via.x, py - via.y) <= reach for px, py in ends(e)):
                        continue        # E ends in the via: not a pass
                    t = ((via.x - e.start_x) * dx + (via.y - e.start_y) * dy) / length
                    if not tol < t < length - tol:
                        continue
                    fx, fy = e.start_x + dx * t / length, e.start_y + dy * t / length
                    if math.hypot(fx - via.x, fy - via.y) > reach:
                        continue
                    for at_start in (True, False):
                        x, y = (e.start_x, e.start_y) if at_start else (e.end_x, e.end_y)
                        chain = chain_back(x, y, e.layer, e, e, via, r)
                        if not chain:
                            continue
                        before = grade(live)
                        old = (e.start_x, e.start_y, e.end_x, e.end_y)
                        if at_start:
                            e.start_x, e.start_y = fx, fy
                        else:
                            e.end_x, e.end_y = fx, fy
                        gone = {id(c) for c in chain}
                        trial = [s for s in live if id(s) not in gone]
                        if any(worse(b, a) for b, a in zip(before, grade(trial))):
                            e.start_x, e.start_y, e.end_x, e.end_y = old
                            continue
                        live = trial
                        removed_ids |= gone
                        loops += 1
                        changed = True
                        break
                    if changed:
                        break
                if changed:
                    break

    if loops:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_ids]
        pcb_data.segments = [s for s in pcb_data.segments if id(s) not in removed_ids]
        bump_copper_epoch(pcb_data)
    return loops, len(removed_ids)


def _pt_seg(px, py, x1, y1, x2, y2):
    vx, vy = x2 - x1, y2 - y1
    l2 = vx * vx + vy * vy
    if l2 <= 0.0:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * vx + (py - y1) * vy) / l2
    t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
    return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))


def _seg_seg_min_dist(ax, ay, bx, by, cx, cy, dx, dy) -> float:
    """Minimum Euclidean distance between segments AB and CD: 0 when they
    cross, else the least endpoint-to-segment distance. The endpoint terms
    alone are NOT ~0 for a crossing: two long segments crossing mid-span have
    every endpoint far from the other, so a crossing read as clear."""
    if _segs_properly_cross(ax, ay, bx, by, cx, cy, dx, dy):
        return 0.0
    return min(_pt_seg(ax, ay, cx, cy, dx, dy), _pt_seg(bx, by, cx, cy, dx, dy),
               _pt_seg(cx, cy, ax, ay, bx, by), _pt_seg(dx, dy, ax, ay, bx, by))


def _segs_properly_cross(ax, ay, bx, by, cx, cy, dx, dy) -> bool:
    """AB and CD cross at a point interior to both (each one's ends strictly on
    opposite sides of the other). A touch at an end is the endpoint terms'."""
    d1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    d2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax)
    d3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx)
    d4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx)
    return d1 * d2 < 0.0 and d3 * d4 < 0.0


def weld_redundant_grazing_detours(results, pcb_data: PCBData, scope_net_ids=None,
                                   clearance: float = 0.1,
                                   keep_input_copper: bool = False,
                                   net_clearances=None,
                                   config=None) -> Tuple[int, int, List[Segment]]:
    """Remove a redundant out-and-back DETOUR whose middle vertex nubs a foreign
    net, welding the two solidly-overlapping neighbour endpoints coincident so the
    connection also survives at the STRICT (coincidence) level (#441 picodvi DVI_CK).

    Pattern -- ``A --s1--> B --s2--> C`` on ONE net, where:
      * ``B`` is a vertex touched by ONLY ``s1`` and ``s2`` (no via/pad there),
      * ``s1``/``s2`` are ROUTED short jogs (a grid->float bridge, not a real run),
      * ``A`` and ``C`` are each anchored to the net's MAIN path (another same-net
        segment / via / pad),
      * ``A`` and ``C`` already OVERLAP in copper -- ``dist(A,C) < (wA+wC)/2`` -- so
        the pair is *physically connected already*; welding only FORMALISES that
        overlap, it never invents a new connection, and
      * ``s1`` or ``s2`` grazes FOREIGN copper below clearance (the reason to act).

    route_diff's hybrid leaves this when a terminal leg's A* near-end lands ~half a
    grid step off the coupled-middle end: ``_path_to_segments_vias`` bridges the gap
    with an out-and-back jog that pokes at the partner track.
    :func:`prune_grazing_segments` detects that graze but its strict connectivity
    gate (#322) refuses to drop the jog -- the surviving ``A~C`` overlap is
    non-coincident, so the strict graph sees the removal as a split -- and necking
    can't clear it (already at the fab floor). Here we instead WELD ``C`` onto ``A``
    (a ``< (wA+wC)/2`` move, i.e. entirely inside the copper the pair already
    shares), re-anchor ``C``'s main segment to ``A``, and delete ``s1``/``s2`` --
    but ONLY when the re-anchored segment still clears foreign copper and the net's
    connectivity is no worse. The join is coincident afterwards, so the strict gate
    is satisfied and the graze is gone. Widths/positions of unrelated copper are
    untouched, and a weld that can't provably clear foreign copper is skipped (the
    graze then ships honestly), so this cannot manufacture a new violation.

    Returns (detours_welded, nets_touched, original_segments_removed)."""
    from collections import defaultdict
    import numpy as np          # this module imports numpy per-function
    from single_ended_routing import _seg_foreign_pad_dist, _seg_foreign_via_dist
    from check_connected import check_net_connectivity

    routed_seg_ids = set()
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_ids.add(id(s))

    def _eff(nid):
        if not net_clearances:
            return clearance
        return max(clearance, net_clearances.get(nid, clearance))

    # #1843: `config` carries the board's area clearance rules (a rule area
    # binds a pair at its value) and its hole rules; without either it is not
    # read here
    _area = getattr(config, 'area_clearance', None) if config is not None else None
    _area_cfg = config if _rules_by_place(config) else None
    _fs_area = {}

    def _area_rows(layer, arr):
        got = _fs_area.get(layer)
        if got is None or got[0] is not arr:
            ax, ay, bx, by, wd = arr[:5]
            got = (arr, _area.index_arrays('seg', layer, ax, ay, bx, by, wd / 2.0))
            _fs_area[layer] = got
        return got[1]

    # Per-layer arrays of EVERY segment on the layer, so the seg-vs-seg sweep
    # below runs once in numpy instead of once per foreign segment in Python.
    # Measured on glasgow: the scalar loop drove 7,497,266 _seg_seg_min_dist
    # calls (886 ns each) and 29,989,064 _pt_seg calls -- 13.5 s of a route,
    # from 4,225 clears() calls each scanning ~1,775 segments.
    #
    # Rebuilt whenever this pass moves an endpoint. That is cheap (welds are
    # rare) and it is the honest guard: try_weld mutates coordinates IN PLACE,
    # and although those movers are always SAME-NET -- so the mask below
    # already excludes them for the net being welded -- they are foreign to
    # every LATER net, and a stale coordinate there would be a wrong
    # clearance verdict rather than a slow one.
    _fs_cache = {}

    def _foreign_arrays(layer):
        arr = _fs_cache.get(layer)
        if arr is None:
            sx, sy, ex, ey, wd, ef, nd = [], [], [], [], [], [], []
            for o in pcb_data.segments:
                if o.layer != layer:
                    continue
                sx.append(o.start_x); sy.append(o.start_y)
                ex.append(o.end_x); ey.append(o.end_y)
                wd.append(o.width); ef.append(_eff(o.net_id)); nd.append(o.net_id)
            arr = (np.asarray(sx, dtype=float), np.asarray(sy, dtype=float),
                   np.asarray(ex, dtype=float), np.asarray(ey, dtype=float),
                   np.asarray(wd, dtype=float), np.asarray(ef, dtype=float),
                   np.asarray(nd, dtype=np.int64),
                   [o for o in pcb_data.segments if o.layer == layer])
            _fs_cache[layer] = arr
        return arr

    def _pt_to_segs(px, py, ax, ay, bx, by):
        """One point to MANY segments (the vector twin of _pt_seg)."""
        vx = bx - ax
        vy = by - ay
        l2 = vx * vx + vy * vy
        safe = np.where(l2 > 0.0, l2, 1.0)
        t = ((px - ax) * vx + (py - ay) * vy) / safe
        np.clip(t, 0.0, 1.0, out=t)
        t = np.where(l2 > 0.0, t, 0.0)
        return np.hypot(px - (ax + t * vx), py - (ay + t * vy))

    def _pts_to_seg(pxs, pys, ax, ay, bx, by):
        """MANY points to one segment."""
        vx = bx - ax
        vy = by - ay
        l2 = vx * vx + vy * vy
        if l2 <= 0.0:
            return np.hypot(pxs - ax, pys - ay)
        t = ((pxs - ax) * vx + (pys - ay) * vy) / l2
        np.clip(t, 0.0, 1.0, out=t)
        return np.hypot(pxs - (ax + t * vx), pys - (ay + t * vy))

    # Width of the band around the verdict boundary that is re-judged with the
    # SCALAR kernel. numpy and math.hypot can disagree in the last ULP or two
    # (~1e-16 relative, i.e. ~1e-14 mm here), so 1e-9 mm is orders of magnitude
    # above the disagreement and orders below anything physical -- every
    # decision this pass makes stays bit-identical to the scalar loop, while
    # only a handful of borderline segments pay for it. Same nominate-then-
    # re-judge idiom the vectorized kernels in obstacle_map / check_drc use.
    _BAND = 1e-9

    def clears(x0, y0, x1, y1, w, layer, nid):
        """True iff a segment at these coords clears ALL foreign copper by the
        pairwise clearance (same metric as prune_grazing_segments.grazes)."""
        eff = _eff(nid)
        thr = eff + w / 2.0 - 1e-4
        if _seg_foreign_pad_dist(pcb_data, nid, x0, y0, x1, y1, layer,
                                 base_clearance=eff, net_clearances=net_clearances,
                                 config=_area_cfg) < thr:
            return False
        if _seg_foreign_via_dist(pcb_data, nid, x0, y0, x1, y1, layer,
                                 base_clearance=eff, net_clearances=net_clearances,
                                 config=_area_cfg) < thr:
            return False
        _arr = _foreign_arrays(layer)
        ax, ay, bx, by, wd, ef, nd, objs = _arr
        if len(nd) == 0:
            return True
        foreign = nd != nid
        if not foreign.any():
            return True
        fax, fay = ax[foreign], ay[foreign]
        fbx, fby = bx[foreign], by[foreign]
        fwd, fef = wd[foreign], ef[foreign]
        d = np.minimum(
            np.minimum(_pt_to_segs(x0, y0, fax, fay, fbx, fby),
                       _pt_to_segs(x1, y1, fax, fay, fbx, fby)),
            np.minimum(_pts_to_seg(fax, fay, x0, y0, x1, y1),
                       _pts_to_seg(fbx, fby, x0, y0, x1, y1)))
        # A crossing is distance 0, as in the scalar _seg_seg_min_dist: the
        # endpoint terms alone read a mid-span crossing as clear.
        _d1 = (x1 - x0) * (fay - y0) - (y1 - y0) * (fax - x0)
        _d2 = (x1 - x0) * (fby - y0) - (y1 - y0) * (fbx - x0)
        _d3 = (fbx - fax) * (y0 - fay) - (fby - fay) * (x0 - fax)
        _d4 = (fbx - fax) * (y1 - fay) - (fby - fay) * (x1 - fax)
        d = np.where((_d1 * _d2 < 0.0) & (_d3 * _d4 < 0.0), 0.0, d)
        req = np.maximum(eff, fef) - 1e-4
        _own = -1
        _prow = None
        if _area is not None:
            _own = _area.own_index(x0, y0, x1, y1, layer)
            _prow = _area.pair_excess(_own, _area_rows(layer, _arr)[foreign], 0.0, layer)
            req = np.where(np.isnan(_prow), req, _prow - 1e-4)
        margin = d - (w + fwd) / 2.0 - req
        if (margin < -_BAND).any():
            return False                      # unambiguously violating
        border = np.flatnonzero(margin < _BAND)
        if border.size:
            idx = np.flatnonzero(foreign)
            for bi in border:                 # re-judge with the SCALAR kernel
                o = objs[idx[bi]]
                dd = _seg_seg_min_dist(x0, y0, x1, y1,
                                       o.start_x, o.start_y, o.end_x, o.end_y)
                _need = max(eff, _eff(o.net_id))
                if _prow is not None and not np.isnan(_prow[bi]):
                    _need = float(_prow[bi])
                if dd - (w + o.width) / 2.0 < _need - 1e-4:
                    return False
        return True

    def _worse(before, after):
        return ((before.get('connected') and not after.get('connected')) or
                len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or
                (after.get('num_components') or 1) > (before.get('num_components') or 1))

    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    segs_by_net = defaultdict(list)
    _seen = set()
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            if id(s) in _seen:
                continue
            _seen.add(id(s))
            segs_by_net[s.net_id].append(s)

    def kk(x, y):
        return (round(x, 4), round(y, 4))

    welded = 0
    nets = set()
    original_to_remove = []
    removed_routed_ids = set()

    for net_id, net_segs in ticking(segs_by_net.items()):
        net_vias = vias_by_net.get(net_id, [])
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        via_pts = {kk(v.x, v.y) for v in net_vias}
        pad_pts = {kk(pd.global_x, pd.global_y) for pd in net_pads}
        touch = defaultdict(list)
        for s in net_segs:
            touch[kk(s.start_x, s.start_y)].append((s, 's'))
            touch[kk(s.end_x, s.end_y)].append((s, 'e'))
        before = check_net_connectivity(net_id, net_segs, net_vias, net_pads, [])

        for Bxy, inc in list(touch.items()):
            if len(inc) != 2 or Bxy in via_pts or Bxy in pad_pts:
                continue
            (s1, e1), (s2, e2) = inc
            if s1 is s2 or s1.layer != s2.layer:
                continue
            if id(s1) not in routed_seg_ids or id(s2) not in routed_seg_ids:
                continue
            if id(s1) in removed_routed_ids or id(s2) in removed_routed_ids:
                continue
            Axy = kk(s1.end_x, s1.end_y) if e1 == 's' else kk(s1.start_x, s1.start_y)
            Cxy = kk(s2.end_x, s2.end_y) if e2 == 's' else kk(s2.start_x, s2.start_y)
            if Axy == Cxy:
                continue

            def anchored(xy, excl):
                if any(t[0] is not excl and t[0] not in (s1, s2) for t in touch.get(xy, [])):
                    return True
                return xy in via_pts or xy in pad_pts

            if not anchored(Axy, s1) or not anchored(Cxy, s2):
                continue
            wA, wC = s1.width, s2.width
            g = math.hypot(Axy[0] - Cxy[0], Axy[1] - Cxy[1])
            if g >= (wA + wC) / 2.0 - 1e-6:
                continue  # not already overlapping -> welding would INVENT a link; skip
            if not (not clears(s1.start_x, s1.start_y, s1.end_x, s1.end_y, s1.width, s1.layer, net_id)
                    or not clears(s2.start_x, s2.start_y, s2.end_x, s2.end_y, s2.width, s2.layer, net_id)):
                continue  # neither jog grazes foreign copper -> leave clean detours alone

            def try_weld(keepxy, movexy):
                movers = [(s, end) for (s, end) in touch.get(movexy, []) if s is not s1 and s is not s2]
                if not movers or any(id(s) not in routed_seg_ids for (s, _) in movers):
                    return None  # nothing to move, or would mutate an ORIGINAL seg in place
                snap = [(s, s.start_x, s.start_y, s.end_x, s.end_y) for (s, _) in movers]
                for (s, end) in movers:
                    if end == 's':
                        s.start_x, s.start_y = keepxy
                    else:
                        s.end_x, s.end_y = keepxy
                _fs_cache.clear()          # coordinates moved in place
                if all(clears(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, net_id)
                       for (s, _) in movers):
                    return snap
                for (s, sx, sy, ex, ey) in snap:  # revert
                    s.start_x, s.start_y, s.end_x, s.end_y = sx, sy, ex, ey
                _fs_cache.clear()
                return None

            snap = try_weld(Axy, Cxy)              # weld C onto A (move C's main seg)
            if snap is None:
                snap = try_weld(Cxy, Axy)          # else weld A onto C
            if snap is None:
                continue
            trial = [s for s in net_segs if s is not s1 and s is not s2]
            if _worse(before, check_net_connectivity(net_id, trial, net_vias, net_pads, [])):
                for (s, sx, sy, ex, ey) in snap:   # revert the weld
                    s.start_x, s.start_y, s.end_x, s.end_y = sx, sy, ex, ey
                _fs_cache.clear()
                continue
            for s in (s1, s2):
                if id(s) in routed_seg_ids:
                    removed_routed_ids.add(id(s))
                else:
                    original_to_remove.append(s)
            welded += 1
            nets.add(net_id)

    if removed_routed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_routed_ids]
    if removed_routed_ids or original_to_remove:
        orig_ids = {id(s) for s in original_to_remove}
        pcb_data.segments = [s for s in pcb_data.segments
                             if id(s) not in removed_routed_ids and id(s) not in orig_ids]
    return welded, len(nets), original_to_remove


def make_model_fill_anchor(pcb_data, net_id, fallback=None):
    """Fill-anchor for dead-end pruning backed by the (KiCad-parity)
    ZoneFillModel (#483 item 4): an endpoint is anchored iff real fill
    EXISTS there per the model. The old local-disc validator answered
    "fill COULD exist here" -- generous by design when the model was
    untrustworthy -- which kept stubs whose ends KiCad grades
    track_dangling (no actual fill under them). Model false-positives
    (~1%) only KEEP ends (safe); false-negatives (~0.1%) trim a stub the
    real pour anchors, which is harmless same-net copper next to the pour
    and still connectivity-gated.

    Fill exists only inside an outline of one of the net's zones on the
    queried layer, so an endpoint anywhere else is never anchored (#1525: a
    GND stub on B.Cu read as anchored by a pour on In1.Cu alone). `fallback`
    -- "fill COULD exist here", which knows nothing of zones -- is consulted
    only inside such an outline whose model could not be built. Always
    returns an anchor, never None: _safe_prune_net reads None as "use the
    zone-credit validator", which is just as blind to the zone's layer."""
    from check_connected import point_in_polygon
    try:
        from plane_fill_model import get_fill_models
        models = get_fill_models(pcb_data, net_id)
    except Exception:
        models = {}
    outlines = {}
    for z in (getattr(pcb_data, 'zones', None) or []):
        if z.net_id == net_id and z.polygon:
            outlines.setdefault(z.layer, []).append(z.polygon)

    def _in_outline(x, y, layer):
        return any(point_in_polygon(x, y, poly)
                   for poly in outlines.get(layer, ()))

    def _anchor(x, y, layer):
        ms = models.get(layer)
        if not ms:
            return bool(fallback and _in_outline(x, y, layer)
                        and fallback(x, y, layer))
        for m in ms:
            c = m.query_component(x, y, size=0.05)
            if c is not None and c > 0:
                return True
        return False
    return _anchor


def _open_hidden_gaps(keep_segs, keep_vias, whole, net_id, pcb_data):
    """Take out of `keep_segs`, what a partial restore keeps of the tracks
    `whole`, a neighbour of each piece left out that was shorter than the track
    is wide: the round caps of the two it joined still overlap, so the net
    grades joined there, no later pass closes the gap, and the board ships two
    tracks that touch by a few um. A gap that is one is seen and closed.
    Returns the number taken out."""
    pads = pcb_data.pads_by_net.get(net_id, [])
    kept = {id(x) for x in (*keep_segs, *keep_vias, *whole)}
    laid = [s for s in pcb_data.segments if s.net_id == net_id and id(s) not in kept]
    vias = [v for v in pcb_data.vias if v.net_id == net_id and id(v) not in kept] + keep_vias
    before, out = _soft_joint_pairs(laid + list(whole), vias, pads), 0
    while True:
        ends = {end for pair in _soft_joint_pairs(laid + keep_segs, vias, pads) - before for end in pair}
        beside = [s for s in keep_segs if (s.layer, _rk3(s.start_x, s.start_y)) in ends
                  or (s.layer, _rk3(s.end_x, s.end_y)) in ends]
        if not beside:
            return out
        short = min(beside, key=lambda s: math.hypot(s.end_x - s.start_x, s.end_y - s.start_y))
        keep_segs[:] = [s for s in keep_segs if s is not short]
        out += 1


def drop_orphan_restore_pieces(keep_segs, keep_vias, net_id, pcb_data,
                               eps=1e-3, whole=()):
    """Connectivity-filter a partial-restore keep-set (the XTAL_O debris
    class): the collision filter drops restored pieces one by one and can
    orphan the survivors -- the dropped pieces were their only bridges to
    the trunk. Pad-less remnants then ship forever: the pads-only
    "connected" verdict never flags them, every cleanup's input-copper
    guard protects them, and KiCad demands a ratsnest link to the stranded
    cluster on every future run (quickfeather Net-(U6-XTAL_O), 2 fragments).

    A kept piece survives only if it reaches an ANCHOR -- a pad of the net,
    or net copper already on the board (not part of this restore) --
    transitively through other kept pieces. Contact tests are GENEROUS
    (cap reach + circumscribed pad circle): over-keeping is harmless (the
    oracle debris pass backstops), over-dropping would delete live copper.
    Mutates both lists in place; returns the number of orphans dropped.

    `whole`: the route's tracks before the collision filter. Where a short one
    was refused, the gap it leaves is made one first (_open_hidden_gaps); and
    an arc of which one chord was refused does not go back in part: it is one
    item of the board (Segment.arc)."""
    import math as _m
    from collections import Counter
    came = len(keep_segs) + len(keep_vias)
    of = Counter(getattr(s, 'arc', 0) for s in whole)

    def arcs_whole():
        have = Counter(getattr(s, 'arc', 0) for s in keep_segs)
        keep_segs[:] = [s for s in keep_segs if not getattr(s, 'arc', 0) or have[s.arc] >= of[s.arc]]
    arcs_whole()
    if len(whole) > len(keep_segs) and _open_hidden_gaps(keep_segs, keep_vias, whole, net_id, pcb_data):
        arcs_whole()
    if not keep_segs and not keep_vias:
        return came
    n_s = len(keep_segs)
    n_v = len(keep_vias)
    parent = list(range(n_s + n_v + 1))
    ANCHOR = n_s + n_v

    def _find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def _union(a, b):
        ra, rb = _find(a), _find(b)
        if ra != rb:
            parent[rb] = ra

    def _d_pt_seg(px, py, s):
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        L2 = dx * dx + dy * dy
        t = max(0.0, min(1.0, ((px - s.start_x) * dx
                               + (py - s.start_y) * dy) / L2)) if L2 else 0.0
        return _m.hypot(px - (s.start_x + t * dx), py - (s.start_y + t * dy))

    def _seg_touch(a, b):
        if a.layer != b.layer:
            return False
        r = (a.width + b.width) / 2.0 + eps
        return (_d_pt_seg(a.start_x, a.start_y, b) < r
                or _d_pt_seg(a.end_x, a.end_y, b) < r
                or _d_pt_seg(b.start_x, b.start_y, a) < r
                or _d_pt_seg(b.end_x, b.end_y, a) < r)

    def _via_seg_touch(v, s):
        return _d_pt_seg(v.x, v.y, s) < v.size / 2.0 + s.width / 2.0 + eps

    def _via_via_touch(a, b):
        return _m.hypot(a.x - b.x, a.y - b.y) < (a.size + b.size) / 2.0 + eps

    # intra-keep-set edges
    for i in range(n_s):
        for j in range(i + 1, n_s):
            if _seg_touch(keep_segs[i], keep_segs[j]):
                _union(i, j)
        for j in range(n_v):
            if _via_seg_touch(keep_vias[j], keep_segs[i]):
                _union(i, n_s + j)
    for i in range(n_v):
        for j in range(i + 1, n_v):
            if _via_via_touch(keep_vias[i], keep_vias[j]):
                _union(n_s + i, n_s + j)

    # anchors: pads of the net (circumscribed circle, generous)...
    for p in pcb_data.pads_by_net.get(net_id, []):
        pr = max(p.size_x, p.size_y) / 2.0
        for i, s in enumerate(keep_segs):
            if _d_pt_seg(p.global_x, p.global_y, s) < pr + s.width / 2.0 + eps:
                _union(ANCHOR, i)
        for j, v in enumerate(keep_vias):
            if _m.hypot(p.global_x - v.x, p.global_y - v.y) \
                    < pr + v.size / 2.0 + eps:
                _union(ANCHOR, n_s + j)
    # ...and net copper already on the board (trunk not part of this restore)
    _keep_ids = {id(x) for x in keep_segs} | {id(x) for x in keep_vias}
    for s in pcb_data.segments:
        if s.net_id != net_id or id(s) in _keep_ids:
            continue
        for i, k in enumerate(keep_segs):
            if _seg_touch(s, k):
                _union(ANCHOR, i)
        for j, v in enumerate(keep_vias):
            if _via_seg_touch(v, s):
                _union(ANCHOR, n_s + j)
    for v in pcb_data.vias:
        if v.net_id != net_id or id(v) in _keep_ids:
            continue
        for i, k in enumerate(keep_segs):
            if _via_seg_touch(v, k):
                _union(ANCHOR, i)
        for j, kv in enumerate(keep_vias):
            if _via_via_touch(v, kv):
                _union(ANCHOR, n_s + j)

    root = _find(ANCHOR)
    ok_s = [s for i, s in enumerate(keep_segs) if _find(i) == root]
    ok_v = [v for j, v in enumerate(keep_vias) if _find(n_s + j) == root]
    if len(ok_s) < n_s or len(ok_v) < n_v:
        keep_segs[:] = ok_s
        keep_vias[:] = ok_v
    return came - len(keep_segs) - len(keep_vias)


def prune_grazing_segments(results, pcb_data: PCBData, scope_net_ids=None,
                           clearance: float = 0.1,
                           check_foreign_segments: bool = False,
                           keep_input_copper: bool = False,
                           net_clearances=None,
                           config=None) -> Tuple[int, int, List[Segment]]:
    """Drop a segment that grazes a FOREIGN pad/via below clearance when the net
    stays fully connected without it (issue #224).

    `config` (#1619): its class/type-scoped .kicad_dru rules (#1491) price a
    foreign pad or via pair-exact, as check_drc grades it, so a segment a
    rule allows is not a candidate; None prices at the classes alone.

    With ``check_foreign_segments`` (diff-pair cleanup, #215) a segment that grazes
    another NET's track below clearance is also a candidate -- e.g. a redundant P
    connector overshoot that pokes within clearance of the partner N track. Same
    connectivity gate, so a load-bearing track (the partner's own through-run) is
    kept; only the redundant overshoot is dropped.

    The router lays a terminal/tap segment toward its own pad/via through the
    obstacle-exempt endpoint region, so at tight connector / fine pad pitch it can
    sit sub-clearance to a NEIGHBOURING foreign pad -- a route.py launch jog, a
    repair_planes tap. `_neck_terminal_grazes` only narrows such a
    segment and is floored at the fab track minimum, so a sub-floor graze survives
    to DRC. But these grazing segments are frequently a REDUNDANT detour/appendix:
    the adjacent (wider) copper already overlaps enough to carry the connection, so
    dropping the grazing segment leaves the net fully connected and removes the
    violation outright (e.g. ottercast Net-(R81-Pad1)'s tab poking at the C3 pad).

    A candidate is removed only when the AUTHORITATIVE copper-width-aware
    check_net_connectivity confirms the net is no worse connected without it -- a
    load-bearing graze (e.g. a plane tap that is a pad's sole connection to the
    pour) is kept and left for DRC. Zoned nets are checked WITH their pour, so a
    tap that the fill makes redundant can still be dropped -- but a removal
    that leaves copper joined to its net ONLY by the pour must hold under the
    joins KiCad's fill is sure of (#1581, plane_fill_model.trusted_zone_model),
    not under the model's prediction alone. Mirrors
    prune_redundant_cycles' write-list / pcb_data sync.

    Returns (segments_removed, nets_pruned, original_segments_to_remove)."""
    from collections import defaultdict
    from check_connected import check_net_connectivity, analyze_conn_excluding
    # Accurate (rect-edge, windowed) foreign-pad distance -- the same one the router's
    # terminal-neck uses, so "grazes" matches what DRC flags. The circle model in
    # _prune_net_cycles.grazes only ORDERS cycle-edge drops, but here grazing GATES
    # removal, so an over-approximation would delete legitimate non-violating copper.
    from single_ended_routing import _seg_foreign_pad_dist, _seg_foreign_via_dist
    from plane_fill_model import trusted_zone_model
    _trusted_models = {}   # #1581: one conservative fill model per zone

    routed_seg_ids = set()
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_ids.add(id(s))

    # Foreign-segment spatial index (only when segment grazing is requested): a
    # uniform grid keyed by (layer, cell_x, cell_y), each segment bucketed into the
    # cells its bounding box covers. Without it, grazes() scanned EVERY same-layer
    # segment per query -- O(scope x layer), the dominant cost on dense boards
    # (~3s of the graze pass on an 12k-segment board). The grid bounds each query to
    # local density. Cell is a few clearances wide so a short track sits in ~1 cell;
    # the query widens by one cell so a graze margin (< cell) can't fall through.
    _CELL = 1.0
    seg_grid = defaultdict(list)
    if check_foreign_segments:
        for o in pcb_data.segments:
            olo_x = int(min(o.start_x, o.end_x) // _CELL); ohi_x = int(max(o.start_x, o.end_x) // _CELL)
            olo_y = int(min(o.start_y, o.end_y) // _CELL); ohi_y = int(max(o.start_y, o.end_y) // _CELL)
            for cx in range(olo_x, ohi_x + 1):
                for cy in range(olo_y, ohi_y + 1):
                    seg_grid[(o.layer, cx, cy)].append(o)

    def _eff(nid):
        # #436: moving net's own floor; foreign class excess folded by the dist
        # fns (inert on all-Default boards).
        if not net_clearances:
            return clearance
        return max(clearance, net_clearances.get(nid, clearance))

    def grazes(s):
        eff = _eff(s.net_id)
        thr = eff + s.width / 2.0 - 1e-4
        if (_seg_foreign_via_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                  s.end_x, s.end_y, s.layer,
                                  base_clearance=eff, net_clearances=net_clearances,
                                  config=config) < thr or
                _seg_foreign_pad_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                      s.end_x, s.end_y, s.layer,
                                      base_clearance=eff, net_clearances=net_clearances, config=config, need=thr) < thr):
            return True
        if check_foreign_segments:
            slo_x, shi_x = min(s.start_x, s.end_x), max(s.start_x, s.end_x)
            slo_y, shi_y = min(s.start_y, s.end_y), max(s.start_y, s.end_y)
            # widest possible pairwise clearance bounds the bbox prefilter
            _cmax = max(eff, max(net_clearances.values()) if net_clearances else eff)
            # #1843: a rule area binding the pair sets its value
            _area = getattr(config, 'area_clearance', None) if config is not None else None
            _own = -1
            if _area is not None:
                _cmax = max([_cmax] + [r.value for r in _area.regions
                                       if r.value is not None])
                _own = _area.own_index(s.start_x, s.start_y, s.end_x, s.end_y, s.layer)
            cx0 = int(slo_x // _CELL) - 1; cx1 = int(shi_x // _CELL) + 1
            cy0 = int(slo_y // _CELL) - 1; cy1 = int(shi_y // _CELL) + 1
            seen = set()
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    for o in seg_grid.get((s.layer, cx, cy), ()):
                        if o.net_id == s.net_id or id(o) in seen:
                            continue
                        seen.add(id(o))
                        req = max(eff, _eff(o.net_id))   # #436 pairwise clearance
                        if _area is not None:
                            req = _area.pair_value(_own, _area.item_index(
                                o.start_x, o.start_y, o.end_x, o.end_y, o.width / 2.0,
                                s.layer), req, s.layer)
                        margin = _cmax + (s.width + o.width) / 2.0
                        if (max(o.start_x, o.end_x) < slo_x - margin or min(o.start_x, o.end_x) > shi_x + margin or
                                max(o.start_y, o.end_y) < slo_y - margin or min(o.start_y, o.end_y) > shi_y + margin):
                            continue  # bbox prefilter
                        d = _seg_seg_min_dist(s.start_x, s.start_y, s.end_x, s.end_y,
                                              o.start_x, o.start_y, o.end_x, o.end_y)
                        if d - (s.width + o.width) / 2.0 < req - 1e-4:
                            return True
        return False

    zones_by_net = defaultdict(list)
    for z in (getattr(pcb_data, 'zones', []) or []):
        zones_by_net[z.net_id].append(z)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    # Dedupe by object identity: a segment referenced TWICE in pcb_data.segments
    # would become two graph nodes, and excluding one copy leaves its twin
    # carrying the connection -- every removal then looks safe while the
    # id-based application deletes both entries and guts the net (#195).
    segs_by_net = defaultdict(list)
    _seen_ids = set()
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            if id(s) in _seen_ids:
                continue
            _seen_ids.add(id(s))
            segs_by_net[s.net_id].append(s)

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected')) or
                len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or
                (after.get('num_components') or 1) > (before.get('num_components') or 1))

    removed_routed_ids = set()
    original_to_remove = []
    nets_pruned = 0
    for net_id, net_segs in ticking(segs_by_net.items()):
        grazing = [s for s in net_segs
                   if (not keep_input_copper or id(s) in routed_seg_ids)
                   and not _locked(s)   # #1261
                   # #2031: art (#337) is immutable; one side of its ring
                   # dropped here opened it for the dead-end sweep.
                   and not getattr(s, 'graphic', False)
                   and grazes(s)]
        if not grazing:
            continue
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_vias = vias_by_net.get(net_id, [])
        net_zones = zones_by_net.get(net_id, [])
        # Build the connectivity graph ONCE, then test each candidate removal by
        # dropping that segment's edges instead of rebuilding the (expensive)
        # spatial graph per candidate -- O(net + G) instead of O(net x G) full-net
        # checks, the dominant cost of this cleanup on big plane nets (#263). Falls
        # back to per-candidate recompute if the graph is unavailable, and an
        # env-gated assertion (PRUNE_CONN_VERIFY=1) checks the fast path against a
        # real recompute on every trial during verification.
        _zcv = None
        if net_zones:
            from check_connected import make_real_fill_validator
            _zcv = make_real_fill_validator(pcb_data, net_id)
        before = check_net_connectivity(net_id, net_segs, net_vias, net_pads,
                                        net_zones, return_graph=True,
                                        zone_credit_validator=_zcv,
                                        pcb_data=pcb_data)
        graph = before.get('graph')
        # Components holding base-disconnected pads are off-limits (their
        # copper is that pad's only hope -- Q2 GND stubs round two).
        _prot_roots, _prot_uf = _base_disconnected_component_ids(graph)
        # Strict twin (#322): see _STRICT_GATE_WIDTH. A mid-chain removal whose
        # hole is lens-bridged by fat caps passes the physical gate; the strict
        # gate sees the split immediately.
        before_strict, graph_strict = _strict_conn_graph(
            net_id, net_segs, net_vias, net_pads, net_zones,
            zone_credit_validator=_zcv, pcb_data=pcb_data)
        # The validator only DENIES zone credit, which is conservative for the
        # pad it would over-credit and the opposite for the copper being
        # removed: a tap whose end lies in a narrow fill island (an F.Cu
        # pocket between a BGA's fanout tracks) is that island's only link,
        # yet with its end's credit denied it reads as a dead end, the pad as
        # already open, and the removal as free. So a removal must ALSO leave
        # the GRADING model (the same check without the validator, which is
        # what check_connected and route.py's #209 gate read) no worse.
        # Measured: a 0.5mm csBGA's GND ball shipped open after this pass
        # dropped its 0.33mm F.Cu tail into the ball's fill island in every
        # route step.
        before_grade, graph_grade = None, None
        if _zcv is not None:
            before_grade = check_net_connectivity(
                net_id, net_segs, net_vias, net_pads, net_zones,
                return_graph=True, pcb_data=pcb_data)
            graph_grade = before_grade.get('graph')
        # #1581 pour-only joins, built lazily (see the gate below): the net's
        # copper with no zone credit, and its connectivity with the zone
        # credit TRUSTED only where KiCad's fill is sure to join.
        cu_graph = trust = None

        def _trusted_model(z):
            # #1619: carved at each foreign item's class, as KiCad refills
            return trusted_zone_model(pcb_data, z, _trusted_models,
                                      net_clearances=net_clearances)
        seg_pos = {id(s): i for i, s in enumerate(net_segs)}
        _verify = _PRUNE_CONN_VERIFY
        dropped = []
        dropped_idx = set()
        # Shortest grazing segments first: an appendix tip / tap stub is the most
        # likely to be redundant, and dropping it can only help the longer ones.
        # Soft-joint-aware removal (#318): removing a COINCIDENT-BRIDGE segment
        # whose neighbours' caps overlap passes the overlap-connectivity gate
        # but manufactures a soft joint that close_soft_joints then cannot
        # bridge (the bridge would graze the same foreign copper the removed
        # segment did -- smartknob /STRAIN_S- 141um diagonal vs pad R5.2, the
        # glasgow diff-step jog vs the partner leg). For such a segment,
        # prefer NECKING it to clear the graze (fixes the violation AND keeps
        # the coincident chain); only remove when even the fab floor cannot
        # clear. Baseline joints (pre-existing) never block a removal.
        baseline_joints = _soft_joint_pairs(net_segs, net_vias, net_pads)
        # Geometric tie-break -- equal-length grazers fell back to board order.
        for s in sorted(grazing, key=lambda s: (
                math.hypot(s.end_x - s.start_x, s.end_y - s.start_y), s.layer,
                min((s.start_x, s.start_y), (s.end_x, s.end_y)),
                max((s.start_x, s.start_y), (s.end_x, s.end_y)))):
            if _prot_roots and _prot_uf is not None and \
                    _prot_uf.find(2 * seg_pos[id(s)]) in _prot_roots:
                continue  # base-disconnected pad's component: off-limits
            trial_excl = dropped_idx | {seg_pos[id(s)]}
            if graph is not None:
                after = analyze_conn_excluding(graph, trial_excl)
                if _verify:
                    trial = [x for i, x in enumerate(net_segs) if i not in trial_excl]
                    ref = check_net_connectivity(net_id, trial, net_vias, net_pads, net_zones,
                                                 pcb_data=pcb_data)
                    assert worse(before, after) == worse(before, ref), \
                        f"prune-conn fast-path mismatch: net {net_id}, seg {seg_pos[id(s)]}"
            else:
                trial = [x for i, x in enumerate(net_segs) if i not in trial_excl]
                after = check_net_connectivity(net_id, trial, net_vias, net_pads, net_zones,
                                               pcb_data=pcb_data)
            if worse(before, after):
                continue
            if graph_strict is not None and worse(
                    before_strict, analyze_conn_excluding(graph_strict, trial_excl)):
                continue  # #322: coincidence-level connectivity would worsen
            if before_grade is not None:
                if graph_grade is not None:
                    after_grade = analyze_conn_excluding(graph_grade, trial_excl)
                else:
                    after_grade = check_net_connectivity(
                        net_id, [x for i, x in enumerate(net_segs)
                                 if i not in trial_excl],
                        net_vias, net_pads, net_zones, pcb_data=pcb_data)
                if worse(before_grade, after_grade):
                    continue  # load-bearing through fill the validator denies
            # #1581: a removal that SPLITS the net's copper leaves one side
            # joined to the rest only by the pour, and the gates above grade
            # that join with the fill MODEL, which pours channels KiCad does
            # not (its opening passes a 45-degree gap under min_thickness, and
            # it keeps no hole clearance). Measured: a GND pad ringed by four
            # via-in-pad pins lost its only stub through a 0.086 mm gap, the
            # net shipped open and the oracle could not put it back. So such
            # a removal must also leave the net no worse when only the joins
            # KiCad's fill is sure of count (trusted_zone_model). Removals
            # that keep a copper path never reach this.
            if net_zones:
                if cu_graph is None:
                    cu_graph = check_net_connectivity(
                        net_id, net_segs, net_vias, net_pads, [],
                        return_graph=True, pcb_data=pcb_data).get('graph') or {}
                if cu_graph:
                    splits = (analyze_conn_excluding(
                        cu_graph, trial_excl)['num_copper_components']
                        > analyze_conn_excluding(
                            cu_graph, dropped_idx)['num_copper_components'])
                else:
                    splits = True   # no graph to tell: grade it
                if splits:
                    if trust is None:
                        trust = check_net_connectivity(
                            net_id, net_segs, net_vias, net_pads, net_zones,
                            return_graph=True, zone_credit_validator=_zcv,
                            pcb_data=pcb_data, fill_model_for=_trusted_model)
                    if trust.get('graph') is not None:
                        after_trust = analyze_conn_excluding(
                            trust['graph'], trial_excl)
                    else:
                        after_trust = check_net_connectivity(
                            net_id, [x for i, x in enumerate(net_segs)
                                     if i not in trial_excl],
                            net_vias, net_pads, net_zones,
                            zone_credit_validator=_zcv, pcb_data=pcb_data,
                            fill_model_for=_trusted_model)
                    if worse(trust, after_trust):
                        continue  # joined only by fill KiCad may not pour
            kept_after = [x for i, x in enumerate(net_segs) if i not in trial_excl]
            if not _put_back_to_arcs(kept_after, [s], net_vias, net_pads)[1]:
                continue  # it leads to an arc: the graze is the nudges' to mend
            if _soft_joint_pairs(kept_after, net_vias, net_pads) - baseline_joints:
                # Removal would open a soft joint: neck to clear instead.
                from single_ended_routing import (_seg_foreign_pad_dist as _fpd,
                                                  _seg_foreign_via_dist as _fvd,
                                                  _fab_track_floor, _neck_floor)
                eff = _eff(s.net_id)  # #436 own-net floor; foreign class folded
                d = min(_fpd(pcb_data, s.net_id, s.start_x, s.start_y,
                             s.end_x, s.end_y, s.layer,
                             base_clearance=eff, net_clearances=net_clearances),
                        _fvd(pcb_data, s.net_id, s.start_x, s.start_y,
                             s.end_x, s.end_y, s.layer,
                             base_clearance=eff, net_clearances=net_clearances))
                if check_foreign_segments:
                    for o in pcb_data.segments:
                        if o.net_id == s.net_id or o.layer != s.layer or o is s:
                            continue
                        dd = _seg_seg_min_dist(s.start_x, s.start_y, s.end_x, s.end_y,
                                               o.start_x, o.start_y, o.end_x, o.end_y) - o.width / 2.0
                        if net_clearances:
                            dd -= max(0.0, _eff(o.net_id) - eff)  # #436 fold class
                        if dd < d:
                            d = dd
                allowed = 2.0 * (d - eff - 1e-4)
                floor = _fab_track_floor(pcb_data)
                if config is not None:
                    # never below what a rule of the board asks of it there
                    floor = _neck_floor(config, s, floor)
                if (allowed >= floor - 1e-9 and allowed < s.width - 1e-9
                        and id(s) in routed_seg_ids):
                    # Necking mutates width in place, which only the writer's
                    # re-emit path can express -- so ROUTED segments only. An
                    # ORIGINAL input segment falls through to the defer path
                    # below: the octolinear/microshift passes have proper
                    # strip+replace plumbing for originals (in-place necking
                    # them drifted board vs file, and a strip+re-emit attempt
                    # here interacted badly with the later passes' results
                    # bookkeeping -- sechzig /DRAM_CK, /DRAM_LDQS_P).
                    #
                    # #322: overlap connectivity is WIDTH-DEPENDENT -- a neck
                    # can silently break a cap/T contact elsewhere on the
                    # chain (smartknob +5V: neighbour necked 0.3->0.22 opened
                    # a 0.28mm lens the physical gate had just relied on).
                    # Verify the necked net before committing; revert + defer
                    # to the nudges if connectivity would worsen.
                    _old_w = s.width
                    s.width = round(max(floor, allowed), 4)
                    _kept_now = [x for i, x in enumerate(net_segs)
                                 if i not in dropped_idx]
                    if worse(before, check_net_connectivity(
                            net_id, _kept_now, net_vias, net_pads, net_zones,
                            pcb_data=pcb_data)):
                        s.width = _old_w  # neck would break a contact: defer
                        continue
                    continue  # necked clear; keep the coincident bridge
                if allowed >= s.width - 1e-9:
                    continue  # already clear at current width (stale cache)
                # Even the fab floor cannot clear it. Under the TIGHTENED
                # connectivity definition (#320 direction: cap overlap without
                # coincidence is NOT a connection), this segment is load-
                # bearing -- removing it would really disconnect the net. KEEP
                # it and let the downstream nudge passes (octolinear re-bend /
                # microshift) move it clear; they preserve coincident anchors
                # and are verified + connectivity-gated. If they also cannot
                # fix it, the graze ships as an honest DRC violation instead
                # of a masked near-open (smartknob /STRAIN_S- vs the rotated
                # J5.3 oval: shortfall 49um -- inside the microshift's cap).
                continue
            dropped_idx.add(seg_pos[id(s)])
            dropped.append(s)
        if not dropped:
            continue
        nets_pruned += 1
        for s in dropped:
            if id(s) in routed_seg_ids:
                removed_routed_ids.add(id(s))
            else:
                original_to_remove.append(s)

    if removed_routed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_routed_ids]
    if removed_routed_ids or original_to_remove:
        orig_ids = {id(s) for s in original_to_remove}
        pcb_data.segments = [s for s in pcb_data.segments
                             if id(s) not in removed_routed_ids and id(s) not in orig_ids]

    return len(removed_routed_ids) + len(original_to_remove), nets_pruned, original_to_remove


def prune_pour_redundant_tracks(pcb_data: PCBData, scope_net_ids=None,
                                removable_ids=None, net_clearances=None,
                                channel_margin=None
                                ) -> Tuple[List[Segment], int]:
    """Drop the tracks a poured net's own pour makes redundant: a run of
    track laid on a layer where its net pours, inside that pour, whose
    removal leaves the net joined exactly as before -- the pour joins its
    ends anyway. Such a track joins nothing the pour does not; on a power net
    it is copper under the asked width that only crowds the pour (a 0.2 mm
    GND track between two decoupling caps the ground pour already joins).

    A candidate is a CHAIN: the tracks of one net and layer joined end to end
    with nothing else at the joints (no pad, via or third track), each inside
    one pour of its net on its layer, each removable (``removable_ids``: the
    copper the run laid; None = any) and none immutable. Chains go in groups
    (all of them, then the halves of a group that does not hold, longest
    first), and a group goes only when the net is no worse connected without
    it on every model a removal must satisfy: the fill-validated
    model, the grading model, and -- since the pour then carries the joint --
    the joins KiCad's fill is sure to make (#1581, plane_fill_model.
    trusted_zone_model: KiCad's own fill when it is installed). Never trust a
    pour that is not really there. A removal that would open a soft joint is
    refused too.

    Every model is the fill of the board WITHOUT the copper the removal takes
    -- the fill the plane finalize reads when it finds a pad on a pinched
    island and ties it by track -- never the fill of the board that still
    has it. A track of a lower pour's net carves a higher pour of another
    net around itself, and that carved corridor is fill of the lower pour
    along the track: on the board with the track, the track's own corridor
    joins its ends, and the removal opened the pad KiCad's refill then finds
    off. So the groups are tested on models of the board with every
    candidate of the net gone (removing less only lets the lower pour keep
    more), and the set kept is graded once more on models of the board
    without exactly that set, and dropped if the two disagree.
    ``net_clearances`` is published on the board as the finalize publishes
    it (plane_fill_model.set_board_net_clearances), so every model carves a
    foreign item at its class.

    ``channel_margin`` (route.py: its clearance + half its track width) adds
    one more model, plane_fill_model.channel_fill_model: the fill with one
    more route beside every foreign item. Necks don't count: in a via field
    the pour joins through necks between the vias, and a later step's route
    through the corridor a removed track leaves severs them.

    Returns (segments removed, nets pruned). The caller removes them from its
    own channels; ``pcb_data.segments`` is left as it was."""
    from collections import defaultdict
    from check_connected import (check_net_connectivity, analyze_conn_excluding,
                                 make_real_fill_validator, point_in_polygon,
                                 _point_in_pad)
    from kicad_parser import is_immutable_copper, pour_zones
    from plane_fill_model import (trusted_zone_model, CopperView,
                                  set_board_net_clearances, channel_fill_model)
    if net_clearances:
        set_board_net_clearances(pcb_data, net_clearances)

    zones_by_net = defaultdict(list)
    for z in pour_zones(getattr(pcb_data, 'zones', None) or ()):
        if z.net_id and getattr(z, 'polygon', None):
            zones_by_net[z.net_id].append(z)
    if not zones_by_net:
        return [], 0
    segs_by_net = defaultdict(list)
    seen = set()
    for s in pcb_data.segments:
        if id(s) in seen or s.net_id not in zones_by_net:
            continue
        if scope_net_ids is not None and s.net_id not in scope_net_ids:
            continue
        seen.add(id(s))
        segs_by_net[s.net_id].append(s)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)

    def inside(z, x, y):
        return (point_in_polygon(x, y, z.polygon)
                and not any(point_in_polygon(x, y, h)
                            for h in (getattr(z, 'holes', None) or ())))

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected')) or
                len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or
                (after.get('num_components') or 1) > (before.get('num_components') or 1))

    removed: List[Segment] = []
    nets_pruned = 0
    for net_id, net_segs in ticking(sorted(segs_by_net.items())):
        zones = zones_by_net[net_id]
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_vias = vias_by_net.get(net_id, [])
        layer_zones = defaultdict(list)
        for z in zones:
            layer_zones[z.layer].append(z)

        def cand(s):
            if getattr(s, 'graphic', False) or is_immutable_copper(s):
                return False
            if removable_ids is not None and id(s) not in removable_ids:
                return False
            return any(inside(z, s.start_x, s.start_y) and inside(z, s.end_x, s.end_y)
                       for z in layer_zones.get(s.layer, ()))
        idx = [i for i, s in enumerate(net_segs) if cand(s)]
        if not idx:
            continue
        # Chains: candidate tracks joined end to end with nothing else there
        def key(s, e):
            x, y = (s.start_x, s.start_y) if e == 0 else (s.end_x, s.end_y)
            return (s.layer, round(x, 3), round(y, 3))
        at = defaultdict(list)
        for i, s in enumerate(net_segs):
            at[key(s, 0)].append(i)
            at[key(s, 1)].append(i)
        busy = set()
        for (layer, x, y), members in at.items():
            if any(_point_in_pad(x, y, p) for p in net_pads
                   if layer in p.layers or any(l.startswith('*') for l in p.layers)):
                busy.add((layer, x, y))
            elif any(abs(v.x - x) <= v.size / 2 and abs(v.y - y) <= v.size / 2
                     for v in net_vias):
                busy.add((layer, x, y))
        cset = set(idx)
        parent = {i: i for i in idx}

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a
        for k, members in at.items():
            if k in busy or len(members) != 2:
                continue
            a, b = members
            if a in cset and b in cset and a != b:
                ra, rb = find(a), find(b)
                if ra != rb:
                    parent[ra] = rb
        chains = defaultdict(list)
        for i in idx:
            chains[find(i)].append(i)

        def length(c):
            return sum(math.hypot(net_segs[i].end_x - net_segs[i].start_x,
                                  net_segs[i].end_y - net_segs[i].start_y) for i in c)
        order = sorted(chains.values(), key=lambda c: (-length(c), min(c)))
        zcv = make_real_fill_validator(pcb_data, net_id)

        def without(excl):
            """The board with this net's tracks `excl` gone, with fill
            models of its own (built for that copper)."""
            gone = {id(net_segs[i]) for i in excl}
            return CopperView(pcb_data, [x for x in pcb_data.segments
                                         if id(x) not in gone], pcb_data.vias)

        def models_on(board):
            cache = {}
            narrowed = {}

            def trusted(z):
                return trusted_zone_model(board, z, cache,
                                          net_clearances=net_clearances)

            def channel(z):
                m = narrowed.get(id(z))
                if m is None:
                    m = channel_fill_model(board, z, channel_margin)
                    narrowed[id(z)] = m
                return m
            out = (dict(zone_credit_validator=zcv, fill_model_for=trusted),
                   dict(zone_credit_validator=zcv), {})
            if channel_margin:
                out += (dict(fill_model_for=channel),)
            return out
        # Each model's graph is built once with its pour joins hubbed on a pad
        # or via (stable_zone_hubs), so a removal is graded by dropping the
        # tracks' edges (analyze_conn_excluding) -- on the fill of the board
        # with every candidate of the net gone; the set kept is then graded
        # again on the copper left, rebuilt with its own fill, and reverted if
        # that disagrees.
        cand_all = {i for c in order for i in c}
        pess = without(cand_all)

        def grade(excl):
            board = without(excl)
            return [check_net_connectivity(
                net_id, [s for i, s in enumerate(net_segs) if i not in excl],
                net_vias, net_pads, zones, pcb_data=board, **kw)
                for kw in models_on(board)]
        # The board as it is, on models of its own too: a model the board
        # cached can predate this net's own copper, which a lower pour's fill
        # reads through the higher pours carved round it.
        now = without(set())
        here = [check_net_connectivity(net_id, net_segs, net_vias, net_pads, zones,
                                       pcb_data=now, **kw)
                for kw in models_on(now)]
        full = [check_net_connectivity(net_id, net_segs, net_vias, net_pads, zones,
                                       pcb_data=pess, return_graph=True,
                                       stable_zone_hubs=True, **kw)
                for kw in models_on(pess)]
        if not all(f.get('graph') for f in full):
            continue
        base = full
        dropped = set()
        # A soft joint a removal opens lies at the removed tracks' ends: the
        # joints of the copper around them are compared, with and without.
        G = 1.0
        seg_cells = defaultdict(set)
        for i, s in enumerate(net_segs):
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                seg_cells[(int(x // G), int(y // G))].add(i)
        item_cells = defaultdict(list)
        for it in list(net_vias) + list(net_pads):
            x, y = (it.x, it.y) if hasattr(it, 'drill') and hasattr(it, 'x') else (it.global_x, it.global_y)
            item_cells[(int(x // G), int(y // G))].append(it)

        def around(idx):
            cells = {(int(x // G), int(y // G)) for i in idx for x, y in
                     ((net_segs[i].start_x, net_segs[i].start_y),
                      (net_segs[i].end_x, net_segs[i].end_y))}
            near = {(cx + dx, cy + dy) for cx, cy in cells
                    for dx in (-2, -1, 0, 1, 2) for dy in (-2, -1, 0, 1, 2)}
            segs = set()
            items = []
            for c in near:
                segs |= seg_cells.get(c, set())
                items.extend(item_cells.get(c, ()))
            return segs, items

        def holds(extra):
            trial = dropped | extra
            if any(worse(h, analyze_conn_excluding(b['graph'], trial))
                   for h, b in zip(here, base)):
                return False
            local, items = around(extra)
            lv = [v for v in items if not hasattr(v, 'pad_number')]
            lp = [p for p in items if hasattr(p, 'pad_number')]
            return not (_soft_joint_pairs([net_segs[i] for i in local if i not in trial], lv, lp)
                        - _soft_joint_pairs([net_segs[i] for i in local if i not in dropped], lv, lp))

        # Group testing: a set of chains goes whole when the net holds without
        # it, else it is split in two and each half tried, so the few chains
        # that carry a joint cost a few gradings, not one each.
        stack = [order]
        while stack:
            group = stack.pop()
            extra = {i for c in group for i in c}
            if holds(extra):
                dropped |= extra
            elif len(group) > 1:
                mid = len(group) // 2
                stack.append(group[mid:])
                stack.append(group[:mid])
        if dropped and any(worse(h, g) for h, g in zip(here, grade(dropped))):
            dropped = set()     # the shortcut and the rebuilt grade disagree: keep all
        if dropped:
            nets_pruned += 1
            removed.extend(net_segs[i] for i in sorted(dropped))
    return removed, nets_pruned


# #958: smooth_octolinear_chains accepts an octolinear connector of EQUAL
# length -- equal to floating-point roundoff, never min_gain as an allowance to
# get longer -- when it emits strictly fewer legs; a leg at or under
# _SMOOTH_DEGENERATE_LEG mm is neither emitted nor counted.
_SMOOTH_TIE_TOL = 1e-9
# ...and to the tenth of a micron the bends laid here are rounded to, for tracks
# that stand off the round coordinates a grid gives (a board moved into a frame
# of its own): octolinear_ways(to_the_nm=True).
_SMOOTH_TIE_TOL_NM = 1e-4
#: (mm) ...and what a piece's end may stand beside one of the eight directions there and count as in it.
ODD = 1e-3
_SMOOTH_DEGENERATE_LEG = 1e-5
#: A pad field is a CORRIDOR when the space between adjacent pads admits fewer
#: than this many routing channels -- one channel being `track_width + 2 *
#: clearance`, what it costs to thread one track between two pieces of copper.
#: #958's equal-length tie-break does not rearrange copper inside one.
#:
#: Derived, not a fixed pitch. This was `pitch <= 0.8mm`, and 0.8 was only ever
#: a round number above the four parts the fix was built for (0.2/0.31/0.5/0.65
#: -- no 0.8mm part appears in its rationale). Two things went wrong with that.
#: It is the commonest BGA pitch in the corpus, so cparti_fpga U3, icepi_zero
#: U11 and zynq_ad9364 U1/U5 compute to 0.8000000000000114 / 0.8001 / 0.800092
#: and a bare `>` put every one of them on the coarse side by float noise. And
#: pitch is the wrong measure anyway: what the smoothing diagonal sweeps
#: through is the GAP between pads, and gap does not follow pitch --
#: bitaxe_ultra's 1.27mm U12 leaves 0.370mm between its pads while
#: zynq_ad9364's 0.8mm U1 leaves 0.450mm. Normalised by the board's own channel
#: the two populations separate where pitch could not:
#:
#: MEASURED over the parts this guard must decide, each at its OWN board's
#: channel (none of these boards declares a netclass, so all fall back to
#: routing_defaults 0.3 track / 0.25 clearance -> chan 0.800):
#:
#:   0.250  ft2232h  U4   0.5mm QFP   gap 0.200   protect
#:   0.250  ottercast U3  0.4mm QFN   gap 0.200   protect
#:   0.313  cparti   U3   0.8mm       gap 0.250   protect
#:   0.428  icepi    U11  0.8mm       gap 0.342   protect
#:   0.438  ottercast U1  0.65mm BGA  gap 0.350   protect
#:   0.563  zynq     U1   0.8mm 400b  gap 0.450   protect   <- highest protect
#:   ----------------------------------------------------------------------
#:   0.637  glasgow  J5   1.27mm      gap 0.510   coarse    <- lowest coarse
#:   0.750  cparti   U1   1.0mm       gap 0.600   coarse
#:   0.838  splitflap U1  1.27mm      gap 0.670   coarse
#:
#: 0.6 sits in the 0.563 -> 0.637 gap, with margin either side. It is derived,
#: not picked: a wider value pulls in splitflap_driver's nine 1.27mm parts,
#: which costs +79 segments there with `truth.blocking` unmoved
#: (test_703_predictor_regen's splitflap_driver:authored row) -- copper
#: rearranged for no connectivity gain, on parts #958 never claimed.
_SMOOTH_DENSE_CHANNELS = 0.6


def pad_field_is_corridor(footprint, track_width: float, clearance: float,
                          channels: float = _SMOOTH_DENSE_CHANNELS) -> bool:
    """True when the space between this footprint's adjacent pads is escape
    CORRIDOR rather than spare room -- the #958 fine-pitch test, as one
    callable so the gate can exercise the real decision instead of a copy.

    A channel is `track_width + 2 * clearance`: what it costs to thread one
    track between two pieces of copper. The field is a corridor when the gap
    between adjacent pads admits fewer than `channels` of them.
    """
    from kicad_parser import detect_bga_pitch
    pads = [q for q in (footprint.pads or [])
            if getattr(q, 'pad_type', '') != 'np_thru_hole']
    if len(pads) < 16:
        return False
    pitch = detect_bga_pitch(footprint)
    if not pitch:
        return False
    sizes = sorted(min(q.size_x, q.size_y) for q in pads)
    pad = sizes[len(sizes) // 2] if sizes else 0.0
    chan = (track_width or 0.15) + 2 * clearance
    if chan <= 0:
        return False
    return (pitch - pad) < channels * chan


def waiting_pad_rooms(pcb_data, config, clearance: float) -> list:
    """[(x0, y0, x1, y1)]: the room round each pad that still waits for its
    copper (check_connected.bare_pad_nets): its box grown by one via with a
    track beside it, what a way out of it takes on any layer. None where every
    net is laid."""
    from check_connected import bare_pad_nets
    reach = ((getattr(config, 'via_size', None) or 0.5)
             + (getattr(config, 'track_width', None) or 0.15) + 2 * clearance + AT_BOUND)
    return [(p.global_x - p.size_x / 2 - reach, p.global_y - p.size_y / 2 - reach,
             p.global_x + p.size_x / 2 + reach, p.global_y + p.size_y / 2 + reach)
            for pads in bare_pad_nets(pcb_data).values() for p in pads]


def fine_pitch_field_bounds(footprint, isolation: float = 4.0,
                            min_isolation_mm: float = 1.0):
    """The fine-pitch field's box: `get_footprint_bounds` over the pads that
    are part of the field, i.e. without the ISOLATED ones.

    A pad is isolated when its nearest pad lies more than `isolation` x the
    footprint's median nearest-neighbour spacing away (and more than
    `min_isolation_mm`): a socket's latch or mounting pad, a shield tab. Over
    ALL pads the box spans those too -- a SO-DIMM socket's contacts sit at
    0.6 mm but its latch pads ~19 mm off, so the box covered the 69 x 20 mm
    under the module, open board where most of its signals run, and every
    equal-length straightening there was refused (one track kept a 70-leg
    one-cell staircase 12 mm from the nearest contact).

    Never larger than the all-pads box, and identical to it whenever no pad
    is isolated (BGAs, QFPs, QFNs and their exposed pad, which lies inside
    the pin ring either way), so #958's fields are guarded exactly as before.
    Falls back to the all-pads box when the spacing cannot be measured."""
    from kicad_parser import get_footprint_bounds
    pads = list(footprint.pads or [])
    n = len(pads)
    full = get_footprint_bounds(footprint, margin=0.0)
    if n < 4:
        return full
    import numpy as np
    xy = np.array([(q.global_x, q.global_y) for q in pads], dtype=float)
    nn = np.empty(n)
    for k in range(0, n, 256):            # chunked: a 2000-ball array stays ~4 MB
        d2 = ((xy[k:k + 256, None, :] - xy[None, :, :]) ** 2).sum(axis=2)
        d2[np.arange(d2.shape[0]), np.arange(k, k + d2.shape[0])] = np.inf
        nn[k:k + 256] = np.sqrt(d2.min(axis=1))
    spacing = float(np.median(nn))
    if not (spacing > 0 and math.isfinite(spacing)):
        return full
    limit = max(isolation * spacing, min_isolation_mm)
    kept = [q for q, d in zip(pads, nn) if d <= limit]
    if len(kept) == n or len(kept) < 4:
        return full
    return (min(q.global_x - q.size_x / 2 for q in kept),
            min(q.global_y - q.size_y / 2 for q in kept),
            max(q.global_x + q.size_x / 2 for q in kept),
            max(q.global_y + q.size_y / 2 for q in kept))


def _octolinear_bends(A, B, digits=4):
    """Candidate octolinear (45-degree) polylines from A to B: the direct segment
    (when A->B is already octolinear) and the two single-bend L-elbows (diagonal-
    then-orthogonal and orthogonal-then-diagonal). Each is returned as the list of
    INTERMEDIATE points ([] = direct), rounded to that many DIGITS of a mm."""
    ax, ay = A
    bx, by = B
    dx, dy = bx - ax, by - ay
    adx, ady = abs(dx), abs(dy)
    sx = 1.0 if dx >= 0 else -1.0
    sy = 1.0 if dy >= 0 else -1.0
    out = []
    if adx < 1e-9 or ady < 1e-9 or abs(adx - ady) < 1e-6:
        out.append([])                                   # already octolinear
    if adx >= ady:
        out.append([(round(ax + sx * ady, digits), round(by, digits))])   # diag then horizontal
        out.append([(round(bx - sx * ady, digits), round(ay, digits))])   # horizontal then diag
    else:
        out.append([(round(bx, digits), round(ay + sy * adx, digits))])   # diag then vertical
        out.append([(round(ax, digits), round(by - sy * adx, digits))])   # vertical then diag
    return out


def nudge_grazing_octolinear(results, pcb_data: PCBData, scope_net_ids=None,
                             clearance: float = 0.1,
                             keep_input_copper: bool = False,
                             net_clearances=None,
                             board_edge_clearance: float = 0.0,
                             config=None) -> Tuple[int, int, List[Segment]]:
    """Re-bend a foreign-pad-grazing octolinear jog so it clears the pad (issue #224).

    The complement to prune_grazing_segments: when a grazing segment is LOAD-BEARING
    (removing it would disconnect the net) it can't be dropped, but the little jog it
    forms can often be re-routed around the pad with a different octolinear bend that
    keeps the SAME two anchor endpoints -- so connectivity is untouched and only the
    poking corner moves (e.g. ottercast Net-(R81-Pad1): the 45-degree apex poking at
    the C3 pad becomes a 45-then-vertical bend that stays clear). All-45-degree
    geometry is preserved; the new segments are verified to clear every foreign pad
    AND track/via before they replace the old jog, and the net's connectivity is
    re-checked, so the pass can only ever remove a graze, never introduce one or
    disconnect a net. A jog with no clearing octolinear bend is left for DRC.

    Returns (segments_changed, nets_changed, original_segments_to_remove)."""
    from collections import defaultdict
    from check_connected import check_net_connectivity
    from single_ended_routing import (_seg_foreign_pad_dist, _seg_foreign_seg_dist,
                                      _seg_foreign_via_dist, _seg_foreign_hole_dist)
    from routing_defaults import NPTH_TO_TRACK_CLEARANCE

    # NPTH (no-copper) drill holes are graded at the higher NPTH-to-track floor,
    # and the copper distance terms don't see them (#370 B2; the microshift
    # sibling gained this term for #308, this re-bend path never did).
    #
    # #617 deliberately leaves this at the flat fab floor. The re-bend is
    # all-or-nothing: when its only clearing bend runs inside a declared
    # min_hole_clearance band, raising the gate does not move the copper
    # elsewhere, it abandons the graze repair. Measured on a fixture whose jog
    # overlaps a foreign pad by 0.1 mm, declaring 0.25: raised, the re-bend is
    # refused and the -0.1000 net-to-net OVERLAP stays; flat, the re-bend fires
    # and the overlap becomes +0.3500 at the cost of a 0.2200 hole gap. Trading
    # a 0.1 mm short for a 0.03 mm hole shortfall is not an improvement. The
    # sibling micro-shift, which moves copper by the measured shortfall instead
    # of choosing among fixed bends, does carry the declared floor.
    npth_clr = max(clearance, NPTH_TO_TRACK_CLEARANCE)

    def eff_clr(nid):
        # #436: the moving net's own clearance floor = max(global, its netclass).
        # Foreign-net class EXCESS above this is folded in by the distance
        # functions when net_clearances is passed. Inert on all-Default boards.
        if not net_clearances:
            return clearance
        return max(clearance, net_clearances.get(nid, clearance))

    routed_seg_result = {}
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_result[id(s)] = r

    # #1843: the detector reads a rule area's value too, and a hole rule's
    # (a board without either is graded as before)
    _area_cfg = config if _rules_by_place(config) else None

    def grazes(s):
        eff = eff_clr(s.net_id)
        thr = eff + s.width / 2.0 - 1e-4
        return (_seg_foreign_via_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                      s.end_x, s.end_y, s.layer,
                                      base_clearance=eff, net_clearances=net_clearances,
                                      config=_area_cfg) < thr or
                _seg_foreign_pad_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                      s.end_x, s.end_y, s.layer,
                                      base_clearance=eff, net_clearances=net_clearances,
                                      config=_area_cfg, need=thr) < thr)

    # A re-bent jog must also respect the board edge: the octolinear candidates
    # only clear FOREIGN COPPER, so a bend could otherwise be pushed off-board /
    # across an Edge.Cuts cutout that the original A* route legally skirted
    # (lily58 Net-(LED10-DIN): a dogleg re-bent 1mm INTO a switch cutout, #256).
    from check_drc import (board_edge_geometry, _point_on_board, _segment_to_rings_distance,
                           npth_slot_capsules, segment_to_npth_slots_distance)
    edge_rings, edge_outer, edge_cutouts = board_edge_geometry(pcb_data.board_info)
    board_bounds = pcb_data.board_info.board_bounds
    # #438: honor the board's own copper-edge rule (0.5mm on strict boards), not
    # the flat routing clearance -- a re-bend must not re-open the edge band the
    # base A* map kept clear.
    _edge_clr = max(clearance, board_edge_clearance)
    # An NPTH SLOT is milled board edge, not a drill (#448): KiCad grades copper
    # against a slot wall at copper_edge_clearance, ABOVE the NPTH-to-track floor
    # the hole term applies, and Edge.Cuts rings do not contain these. Geometry
    # and distance both come from check_drc so a copper-moving pass and the
    # checker cannot disagree about what counts as an edge (sofle_pico SW25).
    _slot_caps = npth_slot_capsules(pcb_data)

    def edge_clears(x1, y1, x2, y2, w):
        required = _edge_clr + w / 2.0 - 1e-4
        if segment_to_npth_slots_distance(_slot_caps, x1, y1, x2, y2) < required:
            return False
        if edge_rings:
            if not _point_on_board(x1, y1, edge_outer, edge_cutouts) or \
               not _point_on_board(x2, y2, edge_outer, edge_cutouts):
                return False
            return _segment_to_rings_distance(x1, y1, x2, y2, edge_rings) >= required
        if board_bounds:
            # Rectangular fallback: inside a rectangle the segment-to-boundary
            # minimum is attained at an endpoint.
            min_x, min_y, max_x, max_y = board_bounds
            return all(min(x - min_x, max_x - x, y - min_y, max_y - y) >= required
                       for x, y in ((x1, y1), (x2, y2)))
        return True

    def clears(x1, y1, x2, y2, layer, net_id, w):
        # Foreign VIAS must be checked too: grazes() fires on via proximity, so
        # omitting them here let a re-bend that fixed a pad graze land within
        # clearance of (or onto) a foreign via (#254 neo6502 /GPIO1 vs /GPIO2).
        eff = eff_clr(net_id)  # #436 own-net floor; foreign class excess folded in
        # `config`: the class/type-scoped .kicad_dru rules (#1491, #1561, #1630) the router held
        # every copper distance >= need: cheapest test first, stop at the first failure; the pad and segment
        # helpers sweep only the copper that can decide it (decision bit-identical)
        need = eff + w / 2.0 - 1e-4
        if (_seg_foreign_via_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                  net_clearances=net_clearances, base_clearance=eff, config=config) < need or
                _seg_foreign_pad_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                      base_clearance=eff, net_clearances=net_clearances, config=config, need=need) < need or
                _seg_foreign_seg_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                      net_clearances=net_clearances, base_clearance=eff, config=config, need=need) < need):
            return False
        # NPTH drill holes at the higher NPTH-to-track floor (#370 B2): the
        # copper terms above never see a copper-less hole, so a re-bend could
        # land the jog across a mounting hole.
        hd = _seg_foreign_hole_dist(pcb_data, net_id, x1, y1, x2, y2)
        return (hd >= npth_clr + w / 2.0 - 1e-4 and
                edge_clears(x1, y1, x2, y2, w))

    def vk(x, y):
        return (round(x, 3), round(y, 3))

    zones_by_net = defaultdict(list)
    for z in (getattr(pcb_data, 'zones', []) or []):
        zones_by_net[z.net_id].append(z)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            segs_by_net[s.net_id].append(s)

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected')) or
                len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or
                (after.get('num_components') or 1) > (before.get('num_components') or 1))

    removed_ids = set()
    original_to_remove = []
    added_segments = []
    nets_changed = 0
    MAX_CHAIN = 5

    # Re-bending keeps a jog's two anchor endpoints fixed, so it preserves
    # connectivity on a plane mesh as much as on a signal net -- unlike a cycle
    # prune, it removes no structural edge. So zoned (plane) nets are NOT skipped;
    # their grazing taps (e.g. a GND tap pinched against a connector pad) get
    # re-bent too. The connectivity check is run WITH the net's pour.
    for net_id, net_segs in ticking(segs_by_net.items()):
        grazing = [s for s in net_segs
                   if (not keep_input_copper or id(s) in routed_seg_result)
                   and not _locked(s)   # #1261
                   and grazes(s)]
        if not grazing:
            continue
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_vias = vias_by_net.get(net_id, [])
        net_zones = zones_by_net.get(net_id, [])
        before = check_net_connectivity(net_id, net_segs, net_vias, net_pads,
                                        net_zones, pcb_data=pcb_data)

        # Group the grazing segments into simple chains: a vertex touching exactly
        # one grazing segment is an ANCHOR (it ties into non-grazing copper / a
        # pad / a via and must not move); interior vertices touch two.
        gadj = defaultdict(list)
        for s in grazing:
            gadj[vk(s.start_x, s.start_y)].append(s)
            gadj[vk(s.end_x, s.end_y)].append(s)
        anchors = [v for v, ss in gadj.items() if len(ss) == 1]
        used = set()
        net_changed = False
        for start in anchors:
            seg0 = next((s for s in gadj[start] if id(s) not in used), None)
            if seg0 is None:
                continue
            # Walk the chain from this anchor to the next anchor / junction.
            chain = []
            cur = start
            ok_chain = True
            while True:
                nxt = [s for s in gadj[cur] if id(s) not in used]
                if not nxt:
                    break
                s = nxt[0]
                used.add(id(s))
                chain.append(s)
                other = vk(s.end_x, s.end_y) if vk(s.start_x, s.start_y) == cur else vk(s.start_x, s.start_y)
                cur = other
                if len(gadj[cur]) != 2:          # reached the far anchor / a junction
                    break
                if len(chain) > MAX_CHAIN:
                    ok_chain = False
                    break
            B = cur
            if not ok_chain or len(gadj[B]) > 2 or B == start:
                continue                          # branchy / loop -> skip
            A = start
            w = min(s.width for s in chain)
            layer = chain[0].layer
            if any(s.layer != layer for s in chain):
                continue                          # mixed-layer jog (has a via) -> skip
            # Try each octolinear reconnection; commit the first that clears.
            for inter in _octolinear_bends(A, B):
                pts = [A] + inter + [B]
                if all(clears(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], layer, net_id, w)
                       for i in range(len(pts) - 1)):
                    new = [Segment(start_x=pts[i][0], start_y=pts[i][1],
                                   end_x=pts[i + 1][0], end_y=pts[i + 1][1],
                                   width=w, layer=layer, net_id=net_id)
                           for i in range(len(pts) - 1)
                           if (pts[i][0], pts[i][1]) != (pts[i + 1][0], pts[i + 1][1])]
                    trial = [s for s in net_segs if s not in chain] + new
                    if worse(before, check_net_connectivity(net_id, trial, net_vias,
                                                            net_pads, net_zones,
                                                            pcb_data=pcb_data)):
                        continue
                    # Commit: drop the chain, splice in the new octolinear segments.
                    res = None
                    for s in chain:
                        if id(s) in routed_seg_result:
                            removed_ids.add(id(s))
                            res = res or routed_seg_result[id(s)]
                        else:
                            original_to_remove.append(s)
                    if res is None:
                        res = {'new_segments': [], 'new_vias': []}
                        results.append(res)
                    res['new_segments'] = list(res.get('new_segments') or []) + new
                    added_segments.extend(new)
                    # #508 finding 5: splice pcb_data NOW, per commit, not
                    # after the whole loop -- later nets' clears()/grazes()
                    # read foreign copper from pcb_data, and a deferred splice
                    # let two nets be re-bent into the SAME free pocket (an
                    # earlier commit's added copper invisible, its removed
                    # chain still blocking).
                    _chain_ids = {id(s) for s in chain}
                    pcb_data.segments = [s for s in pcb_data.segments
                                         if id(s) not in _chain_ids] + new
                    if hasattr(pcb_data, '_foreign_seg_arr_cache'):
                        pcb_data._foreign_seg_arr_cache = None
                    net_segs = trial
                    net_changed = True
                    break
        if net_changed:
            nets_changed += 1

    if removed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_ids]
    # pcb_data was spliced per commit above (#508 finding 5); a final flush
    # keeps the next pass's foreign caches honest even when nothing changed
    # here but the caller mutated segments between calls.
    if hasattr(pcb_data, '_foreign_seg_arr_cache'):
        pcb_data._foreign_seg_arr_cache = None

    return (len(removed_ids) + len(original_to_remove) + len(added_segments),
            nets_changed, original_to_remove, added_segments)


def _lies_on(e, way):
    """whether the point E is on the line through the points WAY (JOINED)"""
    return any(_pt_seg_dist(*e, *a, *b) < JOINED for a, b in zip(way, way[1:]))


def _nearest_by_ends(a, b, o):
    """(how near, the point on AB): where the leg AB and the track O come
    nearest at an end of either, AB's own first. Of several as near the first,
    whatever the last digits say."""
    from geometry_utils import closest_point_on_segment
    ends = (o.start_x, o.start_y), (o.end_x, o.end_y)
    near = [(_pt_seg_dist(*p, *ends[0], *ends[1]), p) for p in (a, b)]
    near += [(_pt_seg_dist(*p, *a, *b), tuple(closest_point_on_segment(*p, *a, *b))) for p in ends]
    return min(near, key=lambda q: round(q[0], 6))


def _seg_cross_point(ax, ay, bx, by, cx, cy, dx, dy):
    """Intersection point of segments AB and CD, or None when parallel /
    collinear (caller decides the conservative fallback)."""
    rx, ry = bx - ax, by - ay
    sx, sy = dx - cx, dy - cy
    den = rx * sy - ry * sx
    if abs(den) < 1e-12:
        return None
    t = ((cx - ax) * sy - (cy - ay) * sx) / den
    return (ax + t * rx, ay + t * ry)


def track_keepouts(pcb_data, config=None):
    """[(rings, box, layers or None for every one, the net-bound keep-out it
    is or None, a clearance of its own or None)]: the areas a pass that
    redraws copper (track_clears_fn) lays no track in.

    The route detoured around them BY DESIGN, and
    a shortcut through one is a hard DRC violation no later stage repairs
    (the run_all rule-area gate caught exactly this on default-on). Both
    kinds: native rule areas ((keepout (tracks not_allowed)), honored
    unconditionally) and user-drawn keepouts (config.keepout_enabled, all
    layers). Margin mirrors add_rule_area_keepout_obstacles: copper AND
    clearance stay out (centreline >= clearance + w/2 from the boundary)."""
    areas = []
    from mask_artwork import routing_keepouts
    for _ko in routing_keepouts(pcb_data):
        if _ko.get('tracks_allowed', True):
            continue
        _poly = _ko.get('polygon') or []
        if len(_poly) < 3:
            continue
        _rings = [_poly] + [h for h in (_ko.get('holes') or []) if len(h) >= 3]
        _kxs = [p[0] for r in _rings for p in r]
        _kys = [p[1] for r in _rings for p in r]
        _kls = _ko.get('layers') or set()
        # a keep-out may carry its own clearance (mask artwork: MASK_REGISTRATION, only the
        # copper stays out from under it); None = the run's clearance
        areas.append((_rings, (min(_kxs), min(_kys), max(_kxs), max(_kys)),
                      set(_kls) if _kls else None, None, _ko.get('clearance')))
    # Net-filtered keep-outs (net_keepouts.py) bind only some nets; the route
    # detoured around them for those nets, so a shortcut must not undo it.
    for _ko in (getattr(pcb_data, '_net_keepouts', None) or []):
        # a track ban (#1527) has no region: a shortcut keeps its layer
        if _ko.get('tracks_allowed', True) or _ko.get('layer_ban'):
            continue
        _poly = _ko['polygon']
        areas.append(([_poly] + [h for h in (_ko.get('holes') or []) if len(h) >= 3],
                      (min(p[0] for p in _poly), min(p[1] for p in _poly),
                       max(p[0] for p in _poly), max(p[1] for p in _poly)),
                      set(_ko.get('layers') or ()) or None, _ko,
                      # (its own distance: a part's clearance rule's, #2071, and the 0 of a finger strip's, which the route kept)
                      _ko.get('clearance')))
    if getattr(config, 'keepout_enabled', False):
        for _kz in (getattr(pcb_data, 'keepout_zones', None) or []):
            if len(_kz.points) >= 3:
                _kxs = [p[0] for p in _kz.points]
                _kys = [p[1] for p in _kz.points]
                areas.append(([list(_kz.points)],
                              (min(_kxs), min(_kys), max(_kxs), max(_kys)),
                              None, None, None))
    return areas


def bare_openings(pcb_data):
    """The openings of the solder mask that a pad WITHOUT copper makes (a test
    point of bare mask, an unplated hole), as track_keepouts has its areas. No
    routing step knows them, and a track may lie in one as laid; but none is
    drawn into one anew: beside the pour it shares the opening with, KiCad
    counts it a bridge (solder_mask_bridge). One that lies on the copper of a pad
    of its part is that pad's own opening, drawn by itself, and none of these."""
    from paste_apertures import pad_has_copper, resolve_mask_margin
    from pour_guard import _pad_shape
    off, areas = getattr(pcb_data.board_info, 'mask_to_copper_clearance', 0.0) or 0.0, []

    def reaches(q, x, y):
        # (what lies on a pad has its middle on it: most pads of a part are too far off, and their outlines need not be drawn)
        return getattr(q, 'polygons', None) or math.hypot(q.global_x - x, q.global_y - y) <= q.size_x + q.size_y
    for fp in pcb_data.footprints.values():
        for pad in fp.pads:
            sides = {side + '.Cu' for side in 'FB' if side + '.Mask' in pad.layers or '*.Mask' in pad.layers or 'F&B.Mask' in pad.layers}
            if sides and pad.size_x and pad.size_y and not pad_has_copper(pad):
                ring = _pad_shape(pad)
                x0, y0, x1, y1 = ring.bounds
                on = [q for q in fp.pads if q is not pad and reaches(q, (x0 + x1) / 2.0, (y0 + y1) / 2.0) and pad_has_copper(q)]
                sides = {L for L in sides if not any((L in q.layers or '*.Cu' in q.layers) and _pad_shape(q).buffer(AT_BOUND).contains(ring) for q in on)}
                if sides:
                    areas.append(([list(g.exterior.coords)[:-1] for g in getattr(ring, 'geoms', [ring])], ring.bounds, sides, None,
                                  max(0.0, resolve_mask_margin(pad, fp, pcb_data.board_info) + off)))
    return areas


def keepout_on_layer(layers, layer) -> bool:
    """Does a keep-out (`track_keepouts`' LAYERS, None for all) lie on LAYER?"""
    if layers is None:
        return True                     # empty layer list = all layers
    return (layer in layers or '*.Cu' in layers
            or (layer in ('F.Cu', 'B.Cu') and bool({'F&B.Cu', 'F&B'} & layers)))


def keepout_clears_fn(pcb_data, config=None, clearance: float = 0.1, hair: float = 0.0):
    """``clears(x1, y1, x2, y2, layer, w, net_id)``: does a track keep off every
    area that keeps it out (`track_keepouts`), by the run's clearance or the
    area's own? ``hair``: as `track_clears_fn` has it."""
    areas = track_keepouts(pcb_data, config) + (bare_openings(pcb_data) if hair else [])
    lines, at_it = {}, 2e-5             # ({an area's number: its rings, prepared}; mm: a point this near to the margin is measured edge by edge)
    areas_at, most = BoxIndex(0.0), max((clearance if kclr is None else kclr for *_its, kclr in areas), default=0.0)
    for _rings, box, *_its in areas:
        areas_at.add(*box)

    def keepout_clears(x1, y1, x2, y2, layer, w, net_id=None):
        near = areas_at.along(x1, y1, x2, y2, most + w / 2.0) if areas else ()
        if near is None:
            near = range(len(areas))
        if not near:
            return True
        import numpy as np
        import shapely
        from obstacle_map import point_in_polygon, point_to_polygon_edge_distance
        from net_keepouts import binds as _nk_binds
        _nname = getattr(pcb_data.nets.get(net_id), 'name', '') if net_id is not None else ''
        for k in near:
            rings, (kx0, ky0, kx1, ky1), kls, nko, kclr = areas[k]
            if not keepout_on_layer(kls, layer):
                continue
            margin = (clearance if kclr is None else kclr) + w / 2.0 - hair
            if nko is not None and not (_nname and _nk_binds(nko, _nname)):
                continue
            if (max(x1, x2) < kx0 - margin or min(x1, x2) > kx1 + margin or
                    max(y1, y2) < ky0 - margin or min(y1, y2) > ky1 + margin):
                continue
            if k not in lines:
                lines[k] = shapely.multilinestrings([shapely.linestrings([*r, r[0]]) for r in rings])
                shapely.prepare(lines[k])
            # a point each 0.1 mm of the track; all on one side where none is near an edge
            n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.1) + 1)
            t = np.arange(n + 1) / n
            px, py = x1 + t * (x2 - x1), y1 + t * (y2 - y1)
            one_side = True
            if shapely.dwithin(lines[k], shapely.linestrings([[x1, y1], [x2, y2]]), margin + at_it):
                points = shapely.points(px, py)
                near = shapely.dwithin(lines[k], points, margin + at_it)
                if shapely.dwithin(lines[k], points[near], margin - at_it).any() or any(
                        point_to_polygon_edge_distance(x, y, ring) < margin
                        for x, y in zip(px[near].tolist(), py[near].tolist()) for ring in rings):
                    return False
                one_side = margin > 0.06
            for x, y in list(zip(px.tolist(), py.tolist()))[:1 if one_side else None]:
                # even-odd: holes un-block
                if sum(point_in_polygon(x, y, ring) for ring in rings) % 2:
                    return False
        return True
    return keepout_clears


#: Half the 0.02 mm at the most between the places at which single_ended_routing measures a track's distance to other copper, and a
#: hair: a track whose middle line comes that much nearer to a pad or track than it may has a place at which it is seen to.
SWEEP_HALF_STEP = 0.0101
#: How many of the pads and tracks that said no last are asked first. It bounds the effort; no answer hangs on it.
SAID_NO_KEPT = 8


def track_clears_fn(pcb_data: PCBData, config=None, clearance: float = 0.1,
                    net_clearances=None, board_edge_clearance: float = 0.0, hair: float = 0.0):
    """(clears, pair_base): may a track lie here? -- the ONE answer for the
    passes that redraw copper after the router (the octolinear smoothing, the
    last width pass, rail_widths).

    ``clears(x1, y1, x2, y2, layer, net_id, width)`` holds the track to
    everything the router holds it to while its net routes: foreign copper at
    the pair's clearance (class, pad override, .kicad_dru layer, class/type,
    track-to-track and rule-area rules) and the inside of drawn copper, NPTH
    holes at their higher floor, the net's own among them, every hole at the
    board's hole_clearance rules, a protected sense branch of the net, the
    board edge and milled slots, rule areas, mask-artwork and user-drawn
    keep-outs, the NET-BOUND keep-outs (net_keepouts: a disallow rule on a
    named area, a part's own clearance rule, an edge connector's contact
    fingers and the bands between them) and the guarded pours. A kind of
    keep-out the router learns belongs here, and binds every such pass.
    ``pair_base(net_id, layer)``: the net's own clearance on the layer.
    ``hair``: for the last look (pull_straight.py): how much nearer (mm) to a
    keep-out than its margin counts as at it, for the grid lays many a track
    exactly there; and with it the bare openings of the mask are none to draw into.
    Foreign copper is read from ``pcb_data`` as it stands at each call."""
    # Where nothing but tracks moves for as long as the question is asked (single_ended_routing.spliced_copper), the vias and the holes near a track are looked
    # up by place; and who says so of a whole run of passes has it made once (`_clears_kept` {what it is made with: the answer}).
    kept, made_with = getattr(pcb_data, '_clears_kept', None), (id(pcb_data), id(config), clearance, id(net_clearances), board_edge_clearance, hair)
    if kept is not None and made_with in kept:
        *its, said_no = kept[made_with]
        said_no.clear()                 # (they hold the arrays they were read from)
        return tuple(its)
    by_place = getattr(pcb_data, '_read_tracks', None) is not None
    from single_ended_routing import (_seg_foreign_pad_dist, _seg_foreign_seg_dist, _foreign_pad_arrays, _foreign_seg_arrays,
                                      _seg_foreign_via_dist, _seg_foreign_hole_dist)
    from routing_defaults import NPTH_TO_TRACK_CLEARANCE
    from check_drc import (FilledCopperGate, board_edge_geometry, _point_on_board,
                           _segment_to_rings_distance,
                           npth_slot_capsules, segment_to_npth_slots_distance)
    from obstacle_map import resolve_hole_clearance

    # Copper art is among the foreign tracks by its strokes; the inside of a
    # filled shape is copper too, and a track that begins in it meets none.
    _art = FilledCopperGate(pcb_data)

    # #1038: the board's DECLARED copper-to-hole floor, not the flat 0.20. The
    # smoother CHOOSES where new copper goes (a shortcut replacing a staircase
    # the router already laid clear), so it is on the raise side of
    # resolve_hole_clearance's rule: refusing a connector costs nothing but the
    # shortcut -- the original copper stays. At the flat floor it collapsed
    # spans into the 0.20-0.25 band the router had kept clear (run 32, J5's
    # NPTH hole: 0.201 / 0.212 mm against the announced 0.25). `base_clearance`
    # (#760) also honours a hole pad's own override above that floor.
    npth_clr = max(clearance, NPTH_TO_TRACK_CLEARANCE,
                   resolve_hole_clearance(pcb_data, config))

    # The holes of other nets' vias and plated pads, where a caller says how
    # far copper has to stand off them (config.plated_hole_clearance): the
    # router keeps them by the clearance of their copper, and the project it
    # leaves holds the distance it came to. A pass after it, whose board ships
    # with that project, comes no nearer.
    _plated = getattr(config, 'plated_hole_clearance', 0.0) or 0.0
    if _plated:
        import numpy as np
        from kicad_parser import pad_drill_capsule, pad_is_plated_through
        from single_ended_routing import _seg_capsule_axis_dist
        _holes = [(v.net_id, v.x, v.y, v.x, v.y, v.drill / 2.0) for v in pcb_data.vias if v.drill]
        _holes += [(p.net_id, *a, *b, r) for f in pcb_data.footprints.values() for p in f.pads
                   if p.drill and pad_is_plated_through(p) for a, b, r in (pad_drill_capsule(p),)]
        _holes = np.array(_holes, dtype=float).reshape(-1, 6)
        _whose, _r = _holes[:, 0], _holes[:, 5]
        _x1, _y1, _x0, _y0 = (*(np.maximum(_holes[:, k], _holes[:, k + 2]) + _r for k in (1, 2)), *(np.minimum(_holes[:, k], _holes[:, k + 2]) - _r for k in (1, 2)))
        _hole_nets, _holes_at = _whose.tolist(), BoxIndex(0.0)
        for box in zip(*(a.tolist() for a in (_x0, _y0, _x1, _y1))) if by_place else ():
            _holes_at.add(*box)

    def plated_clears(x1, y1, x2, y2, w, net_id):
        far = _plated + w / 2.0 - 1e-4
        k = _holes_at.along(x1, y1, x2, y2, far) if by_place else None
        k = slice(None) if k is None else [i for i in k if _hole_nets[i] != net_id]
        if k == []:
            return True
        near = _holes[k][(_x1[k] + far > min(x1, x2)) & (_x0[k] - far < max(x1, x2)) & (_y1[k] + far > min(y1, y2)) & (_y0[k] - far < max(y1, y2)) & (_whose[k] != net_id)]
        return not len(near) or bool(np.all(
            _seg_capsule_axis_dist(x1, y1, x2, y2, *near.T[1:5]) - near[:, 5] >= far))

    # What only some boards have: an unplated hole on the net's own pad, which is
    # no copper of it, and a protected sense branch of the net (#1279), which its
    # other tracks keep off. (The holes of other nets at a hole_clearance rule are
    # read with their pads and vias.)
    from geometry_utils import segment_to_segment_distance
    from kicad_parser import pad_drill_capsule
    from sense_branch import protected_branches, terminal_sense_dist
    _sensed, _own_holes = {}, {}
    for _p in (p for f in pcb_data.footprints.values() for p in f.pads if p.drill and p.pad_type == 'np_thru_hole' and p.net_id):
        _own_holes.setdefault(_p.net_id, []).append(pad_drill_capsule(_p))

    def own_holes_clear(x1, y1, x2, y2, w, net_id):
        return all(segment_to_segment_distance(x1, y1, x2, y2, *p, *q) - r >= npth_clr + w / 2.0 - 1e-4
                   for p, q, r in _own_holes.get(net_id, ()))

    def sense_clears(x1, y1, x2, y2, layer, w, net_id, eff):
        if net_id not in _sensed:
            _sensed[net_id] = bool(protected_branches(pcb_data, net_id))
        return not _sensed[net_id] or terminal_sense_dist(pcb_data, net_id, x1, y1, x2, y2, layer, w / 2.0) >= eff + w / 2.0 - 1e-4

    def eff_clr(nid):
        if not net_clearances:
            return clearance
        return max(clearance, net_clearances.get(nid, clearance))

    # The most that the run's clearance or a net class asks, where nothing else asks more of a track beside a pad or a via but the pad itself: then those so near
    # are looked up by place. None on a board with rules of another kind, which say it pair by pair or place by place
    _classes_ask = max(clearance, getattr(config, 'clearance', 0.0), *(net_clearances or {}).values()) if by_place and not (config is not None and (
        any(getattr(config, n, None) is not None for n in ('scoped_clearance', 'area_clearance', 'hole_rules')) or getattr(config, 'coupled_pair_clearances', None))) else None

    # The nets a descent of the run closed nearer than it was asked to (config.closed_nearer {net id: at what clearance})
    _closed = getattr(config, 'closed_nearer', None) or {}

    def pair_base(nid, layer, closed=False):
        # #498: a .kicad_dru layer rule REPLACES the net/class value on its
        # layer (may relax below it); unruled layers keep class resolution.
        base = min(_closed[nid], eff_clr(nid)) if closed else eff_clr(nid)
        if config is not None and hasattr(config, 'layer_clearance'):
            return config.layer_clearance(layer, base)
        return base

    # The track-scoped .kicad_dru channel (#735), {obstacle_net_id: mm}. It is
    # a seg-vs-seg rule (KiCad's Type=='track' binds tracks only), so it rides
    # the FOREIGN-SEGMENT term below and never the pad/via/hole ones. Without
    # it a shortcut that clears the class floor could still collapse a
    # staircase to inside the rule -- the router stamps the raise into its
    # obstacle map, then this pass hands the space straight back (measured on
    # the track-rule e2e fixture: 0.47 mm routed, 0.40 mm after smoothing, under a
    # 0.45 mm rule). Raise-only over the already-resolved pair value, exactly
    # like config.track_obstacle_clearance does at the stamp sites.
    _trk_clr = (getattr(config, 'track_clearances', None) or None
                if config is not None else None)

    edge_rings, edge_outer, edge_cutouts = board_edge_geometry(pcb_data.board_info)
    board_bounds = pcb_data.board_info.board_bounds
    _edge_clr = max(clearance, board_edge_clearance)
    # An NPTH SLOT is milled board edge, not a drill (#448) -- KiCad grades
    # copper against a slot wall at copper_edge_clearance, which is normally
    # ABOVE the NPTH-to-track floor the hole term below applies. Edge.Cuts
    # rings do not contain these, so without this the only floor a slot got
    # here was the lower one, and a shortcut could legally sit inside the
    # clearance the grader enforces (sofle_pico SW25: straightened 0.1mm in,
    # legal at 0.325mm, graded at 0.425mm). Geometry comes from check_drc so
    # the two cannot disagree about what counts as an edge.
    _slot_caps = npth_slot_capsules(pcb_data)

    def edge_clears(x1, y1, x2, y2, w):
        required = _edge_clr + w / 2.0 - 1e-4
        if segment_to_npth_slots_distance(_slot_caps, x1, y1, x2, y2) < required:
            return False
        if edge_rings:
            if not _point_on_board(x1, y1, edge_outer, edge_cutouts) or \
               not _point_on_board(x2, y2, edge_outer, edge_cutouts):
                return False
            return _segment_to_rings_distance(x1, y1, x2, y2, edge_rings) >= required
        if board_bounds:
            min_x, min_y, max_x, max_y = board_bounds
            return all(min(x - min_x, max_x - x, y - min_y, max_y - y) >= required
                       for x, y in ((x1, y1), (x2, y2)))
        return True

    keepout_clears = keepout_clears_fn(pcb_data, config, clearance, hair)

    # #1260: a pour barrier island the router detoured round is a track
    # keep-out for a shortcut too.
    from pour_guard import barrier_track_clear_fn
    _barrier_clear = (barrier_track_clear_fn(config, pcb_data)
                      if config is not None else None)

    import os as _665os
    _665trace = bool(_665os.environ.get('KICAD_665_TRACE'))

    # A rule region whose track_width rule sets a minimum above the run's
    # width (#1843: a rule area, a part's courtyard) draws a track at that
    # minimum inside it once this pass has run. A shortcut there is checked at
    # the width it will be drawn at: checked at the run's, one that cleared
    # its neighbours stood closer than the clearance once it was widened.
    _area = getattr(config, 'area_clearance', None) if config is not None else None

    # WHAT SAID NO LAST IS ASKED FIRST. The ways tried for a stretch run into the same few pads and tracks, and for one of those the answer is
    # the distance between two lines, not a sweep over all that is near. {(net, whose copper counts as its own, layer, how far its middle line keeps off, ..): [(is it a pad;
    # the array it was read from: it stands for nothing once that is read anew; a line in its copper; how near to that no such track comes)]}
    _said_no = {}

    def says_no_again(lately, x1, y1, x2, y2, layer, net_id):
        # (whether the arrays are still those is asked of one that says no alone: for the tracks' that is a look at all copper of the board)
        tracks, k = None, 0
        while k < len(lately):
            pad, of, line, far = lately[k]
            if segment_to_segment_distance(x1, y1, x2, y2, *line) >= far:
                k += 1
                continue
            if not pad and tracks is None:
                tracks = _foreign_seg_arrays(pcb_data, layer, net_id)[1]
            if of is (_foreign_pad_arrays(pcb_data, layer)[1] if pad else tracks):
                if k:
                    lately.insert(0, lately.pop(k))
                return True
            del lately[k]
        return False

    def clears(x1, y1, x2, y2, layer, net_id, w, closed=False):
        eff = pair_base(net_id, layer, closed)
        if _area is not None:
            eff, w = _area.drawn_sizes(x1, y1, x2, y2, layer, eff, w)
        # `config`: the class/type-scoped .kicad_dru rules (#1491, #1561, #1630) the router held
        # every copper distance >= need, the hole floor, the edge and the keepouts: cheapest test first, stop at
        # the first failure; the pad and segment helpers sweep only the copper that can decide `>= need` (value
        # exact below need). The decision is the old one bit for bit.
        need = eff + w / 2.0 - 1e-4
        lately = _said_no.setdefault((net_id, getattr(pcb_data, '_own_too', None), layer, need, closed), []) if _area is None else None
        if lately and says_no_again(lately, x1, y1, x2, y2, layer, net_id):
            return False
        near_to = None if lately is None else []
        if _seg_foreign_via_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                 net_clearances=net_clearances, base_clearance=eff, config=config, need=need, classes_ask=_classes_ask) < need:
            return False
        hd = _seg_foreign_hole_dist(pcb_data, net_id, x1, y1, x2, y2,
                                    base_clearance=npth_clr)  # #1038, per-hole #760
        if hd < npth_clr + w / 2.0 - 1e-4:
            return False
        if _plated and not plated_clears(x1, y1, x2, y2, w, net_id):
            return False
        if not own_holes_clear(x1, y1, x2, y2, w, net_id) or not sense_clears(x1, y1, x2, y2, layer, w, net_id, eff):
            return False
        if _art and _art.segment_hit(x1, y1, x2, y2, w, layer, net_id, eff) is not None:
            return False
        pd = _seg_foreign_pad_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                   base_clearance=eff, net_clearances=net_clearances,
                                   config=config, need=None if _665trace else need, near_to=None if _665trace else near_to,
                                   classes_ask=None if _665trace else _classes_ask)
        if pd < need or _seg_foreign_seg_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                              net_clearances=net_clearances, base_clearance=eff,
                                              track_clearances=_trk_clr, config=config, need=need, near_to=near_to) < need:  # dru track rules
            if near_to:
                lately.insert(0, (pd < need, near_to[5], near_to[:4], near_to[4] + need - SWEEP_HALF_STEP))
                del lately[SAID_NO_KEPT:]
            return False
        ok = (edge_clears(x1, y1, x2, y2, w) and keepout_clears(x1, y1, x2, y2, layer, w, net_id)
              and (_barrier_clear is None or _barrier_clear(x1, y1, x2, y2, layer, w)))
        if _665trace and ok:
            # #665 forensics: re-check the pad distance with a FRESH pad
            # array (cache detached); a disagreement = a stale/poisoned
            # cache at the exact acceptance moment.
            _saved = getattr(pcb_data, '_foreign_pad_arr_cache', None)
            if _saved is not None:
                del pcb_data._foreign_pad_arr_cache
            pd_fresh = _seg_foreign_pad_dist(
                pcb_data, net_id, x1, y1, x2, y2, layer,
                base_clearance=eff, net_clearances=net_clearances, config=config)
            if _saved is not None:
                pcb_data._foreign_pad_arr_cache = _saved
            if abs(pd_fresh - pd) > 1e-6:
                print(f"    [665] STALE PAD CACHE: net {net_id} "
                      f"({x1:.2f},{y1:.2f})-({x2:.2f},{y2:.2f}) {layer} "
                      f"w={w} cached_d={pd:.3f} fresh_d={pd_fresh:.3f}")
        return ok
    if kept is not None:
        kept[made_with] = clears, pair_base, _said_no
    return clears, pair_base


def clears_in_place(clears, config, new, old, layer, net_id, width):
    """May a track along the corners NEW lie in place of the one along OLD? Where it clears what the rules ask (CLEARS, track_clears_fn's question). And
    where a descent of the run closed the net nearer than that (config.closed_nearer) and OLD stands so already, by the clearance it was closed at: asked at the
    run's own, no track of such a net could ever be drawn anew, and each kept the steps the grid gave it."""
    lies = lambda points, **kw: all(clears(*a, *b, layer, net_id, width, **kw) for a, b in zip(points, points[1:]))   # noqa: E731
    return lies(new) or net_id in (getattr(config, 'closed_nearer', None) or ()) and not lies(old) and lies(new, closed=True)


def corners_on_the_way_in(tracks_at, pads):
    """{id(pad): {corner, ..}}: the corners of a net's tracks on one layer that
    touch the copper of one of its PADS and do not hold the track there. Each
    track is held there once: in the pad's middle where it comes there, else by
    its end, else by its corner in the pad's copper nearest to the middle, and
    at each joint of three tracks on the way from there. The corners before and
    after that, as far as the tracks touch the pad, are on their way to it.
    TRACKS_AT {corner: [the tracks with an end there]}, a corner being a point
    rounded to a micron; PADS: those with copper on the layer."""
    from check_drc import point_depth_in_pad, point_to_pad_distance
    out, near_by = {}, {}
    for q in tracks_at:
        near_by.setdefault((int(q[0] // 1), int(q[1] // 1)), []).append(q)
    for pad in pads:
        x, y, reach = pad.global_x, pad.global_y, (pad.size_x + pad.size_y) / 2.0
        its = [q for _d, q in sorted((round(math.dist(q, (x, y)), 4), q) for gx in range(int((x - reach) // 1), int((x + reach) // 1) + 1)
                                     for gy in range(int((y - reach) // 1), int((y + reach) // 1) + 1) for q in near_by.get((gx, gy), ())
                                     if point_depth_in_pad(*q, pad) > AT_BOUND)]
        holds, its_own = corners_in_middle(tracks_at, x, y), out.setdefault(id(pad), set())
        for first in [*holds, *(q for q in its if len(tracks_at[q]) == 1), *its]:
            if first in its_own:
                continue
            holds.append(first)
            todo = [(first, t) for t in tracks_at[first]]
            while todo:
                at, track = todo.pop()
                a, b = (round(track.start_x, 3), round(track.start_y, 3)), (round(track.end_x, 3), round(track.end_y, 3))
                at = b if a == at else a
                if at in holds or at in its_own or point_to_pad_distance(*at, pad) > track.width / 2.0 + COINCIDENCE_TOL + AT_BOUND:
                    continue
                if len(tracks_at[at]) == 2:
                    its_own.add(at)
                else:
                    holds.append(at)
                todo += [(at, t) for t in tracks_at[at] if t is not track]
    return out


#: How far (mm) a track goes on along a slender pin before it turns: past the end of the gap between two pins, where solder creeps along it.
PAST_THE_PIN = 0.2
#: ...and what (mm) it has to have on either side of it to run in that gap: as far as a line stands off a pin that is soldered in (pull_straight.STAND_OFF)
IN_THE_GAP = 0.3


def slender_pin(pcb, pad):
    """(the direction of its long side, half its length, half its width, [how wide the gap beside either long side is to the next pad of its part, the one to the right of the
    direction first, inf where none is beside it no farther off than the pin is long]) of a surface pad twice as long as wide, or longer, that has one beside it and whose
    long side runs in one of the eight directions; None for any other. Of the tracks on such pins designers lead 3 of a hundred into the gap to the next one, at a pitch of
    0.4 mm as at 1.5, for there solder creeps along them; over a long side with nobody beside it, at the end of a row or on a resistor, every second one"""
    if pad.drill or not pad.size_x or not pad.size_y or getattr(pad, 'polygons', None) or pad.shape not in ('rect', 'roundrect', 'oval', 'chamfered_rect'):
        return None
    long, short = max(pad.size_x, pad.size_y) / 2.0, min(pad.size_x, pad.size_y) / 2.0
    turn = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if long < 2 * short - 1e-6 or abs(turn / 45.0 - round(turn / 45.0)) > 1e-3:
        return None
    # (asked of each net on each layer, over and over: kept for as long as the pad stands where it is)
    known, at = pcb.__dict__.setdefault('_slender_pins', {}), (pad.global_x, pad.global_y, pad.size_x, pad.size_y, turn)
    if known.get(id(pad), (None,))[0] != at:
        a = math.radians(turn if pad.size_x >= pad.size_y else 90.0 + turn)
        u, gaps = (math.cos(a), math.sin(a)), [math.inf, math.inf]
        part = pcb.footprints.get(pad.component_ref)
        for q in part.pads if part is not None else ():
            if q is pad or not q.size_x or not q.size_y or not set(q.layers) & set(pad.layers) and not q.drill:
                continue
            dx, dy, t = q.global_x - pad.global_x, q.global_y - pad.global_y, math.radians(getattr(q, 'rect_rotation', 0.0) or 0.0) - a
            along, across = dx * u[0] + dy * u[1], dy * u[0] - dx * u[1]
            reach = [q.size_x / 2 * abs(math.cos(t)) + q.size_y / 2 * abs(math.sin(t)), q.size_x / 2 * abs(math.sin(t)) + q.size_y / 2 * abs(math.cos(t))]
            gap = abs(across) - short - reach[1]
            if abs(along) < long + reach[0] - 1e-3 and -1e-3 < gap <= 2 * long:
                gaps[across > 0] = min(gaps[across > 0], gap)
        known[id(pad)] = at, (u, long, short, gaps) if min(gaps) < math.inf else None
    return known[id(pad)][1]


def pin_ports(pcb, tracks_at, pads):
    """{corner: (how far (mm) past the pin's end, the point the track comes from)} of the corners at which a track that leaves a slender one of PADS (slender_pin) by its end
    turns first, PAST_THE_PIN from it or nearer, where the gap beside the pin is too narrow for it (IN_THE_GAP). TRACKS_AT {corner: [the tracks with an end there]}, a corner being a point rounded to a micron.
    The last look leads tracks out so, cuts such a corner no deeper than to the pin's end, and pulls none back into the gap. (The track may begin at the pin's middle or run
    through it from end to end: two in one line are one in the file, and a board is to be found as it was left)"""
    slender = [(p, got) for p in pads for got in [slender_pin(pcb, p)] if got]
    out, cells = {}, {}
    for q in tracks_at if slender else ():
        cells.setdefault((int(q[0] // 0.2), int(q[1] // 0.2)), []).append(q)
    for pad, (u, long, _short, gaps) in slender:
        x, y = pad.global_x, pad.global_y
        for sign in (1.0, -1.0):
            ex, ey = x + sign * (long + PAST_THE_PIN / 2) * u[0], y + sign * (long + PAST_THE_PIN / 2) * u[1]
            for q in (q for i in (-1, 0, 1) for j in (-1, 0, 1) for q in cells.get((int(ex // 0.2) + i, int(ey // 0.2) + j), ())):
                far, aside = sign * ((q[0] - x) * u[0] + (q[1] - y) * u[1]), (q[1] - y) * u[0] - (q[0] - x) * u[1]
                if long - 1e-3 <= far <= long + PAST_THE_PIN + 1e-3 and abs(aside) <= MIDDLE_NEAR:
                    for s in tracks_at[q]:
                        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
                        e = b if (round(a[0], 3), round(a[1], 3)) == q else a
                        if abs((e[1] - q[1]) * u[0] - (e[0] - q[0]) * u[1]) <= 2e-3 and sign * ((e[0] - x) * u[0] + (e[1] - y) * u[1]) <= MIDDLE_NEAR and min(gaps) < s.width + 2 * IN_THE_GAP:
                            out[q] = max(far - long, 0.0), e
    return out


def _sharp_corners(points) -> int:
    """How many corners of more than 45 degrees the line through POINTS has,
    None among them left out."""
    points = [p for p in points if p is not None]
    legs = [(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]) if math.dist(a, b) > _SMOOTH_DEGENERATE_LEG]
    return sum(a[0] * b[0] + a[1] * b[1] < 0.7 * math.hypot(*a) * math.hypot(*b) for a, b in zip(legs, legs[1:]))


def octolinear_ways(vpts, may_lie, holds=None, may_tie=None, min_gain: float = 0.01,
                    to_the_nm: bool = False, beyond=(None, None)):
    """{i: (j, points, mm saved)}: the ways at 0, 45 and 90 degrees that take
    the place of a run of track between its corners i and j, for the run with the
    corners VPTS, each shorter than what it replaces or as long with fewer
    corners. The search of smooth_octolinear_chains, for whoever lays the ways.

    may_lie(poly, i, j, points): may that way lie, in place of the corners i to
        j of the run POLY (the run as the search has it by then)?
    holds(poly, leg_pos): the question free(i, j) for the run POLY: may its
        corners between those two be left (no other copper of the net stands on
        them)? leg_pos[k]: which piece of POLY the piece k of the run is now,
        None where it went. None: nothing holds any.
    may_tie(points): may a way no shorter lie there? None: anywhere.
    to_the_nm: the corners may stand anywhere, not on round coordinates alone:
        new ones are laid to the file's last digit (KiCad's nanometre), and two
        ways are as long to a tenth of a micron. Rounded to that tenth, a bend
        made a way as long that much longer, and it was never taken. And of two
        bends as long the one with fewer corners of more than 45 degrees comes
        first, the pieces before and after it counted. A piece at no multiple of
        45 degrees counts as the way it should be, and goes for one.
    beyond: the corner before the run and the one after it, where the track goes
        on there."""
    # Greedy farthest-reachable-vertex shortcutting, in TWO phases (#536,
    # #958). Phase 1 is the original rule -- accept a connector only when it
    # saves at least min_gain -- and is unchanged, so it saves exactly the
    # copper it saved before. Phase 2 walks the phase-1 polyline again under
    # the same rule -- so a strictly shorter connector that a phase-1 elbow
    # exposes is taken too -- and ALSO accepts a connector of EQUAL length
    # (floating-point roundoff only; min_gain is never a growth allowance)
    # when it emits strictly fewer legs: a grid jog that is already a shortest
    # octolinear path (diag / axis / diag) collapses to one bend at the same
    # length. The tie-break must not ride in phase 1: taken farthest-first it
    # commits an equal-length prefix and its end vertex, pre-empting a
    # strictly shorter span that starts inside it (a shortest-path detour
    # around a pad: joint pass 3 legs at 10.24 mm, two phases 3 legs at 9.66
    # mm -- tests/test_958_smoother_equal_length.py).
    n = len(vpts) - 1
    cum = [0.0]
    for k in range(n):
        cum.append(cum[-1] + math.hypot(vpts[k + 1][0] - vpts[k][0], vpts[k + 1][1] - vpts[k][1]))
    digits, tie_tol = (6, _SMOOTH_TIE_TOL_NM) if to_the_nm else (4, _SMOOTH_TIE_TOL)
    if to_the_nm:
        min_gain -= AT_BOUND

    def counts(a, b):
        """(how long, how many pieces) the piece from a to b counts: one at no multiple of 45 degrees as long as
        the way at such angles between its ends, and as more pieces than that has. The line is the shortest of all,
        and never went."""
        if not to_the_nm or eight_ways.straight(a, b, ODD):
            return math.hypot(b[0] - a[0], b[1] - a[1]), 1
        return float(eight_ways.length(a, b)), 3

    def collapse(poly, leg_pos, allow_tie):
        """One greedy pass over polyline poly -> {i: (j, pts)}."""
        m = len(poly) - 1
        pcum, legs = [0.0], [0]
        for p in range(m):
            long, pieces = counts(poly[p], poly[p + 1])
            pcum.append(pcum[-1] + long)
            legs.append(legs[-1] + pieces)
        span_free = holds(poly, leg_pos) if holds else None
        out = {}
        i = 0
        while i < m:
            found = None
            for j in range(m, i, -1):
                if legs[j] - legs[i] < 2:
                    break             # (one piece, in one of the eight directions)
                sub_len = pcum[j] - pcum[i]
                if not allow_tie and sub_len <= min_gain:
                    break             # closer spans only shrink
                if span_free and not span_free(i, j):
                    continue
                A, B = poly[i], poly[j]
                bends = _octolinear_bends(A, B, digits)
                if to_the_nm:
                    a, b = poly[i - 1] if i else beyond[0], poly[j + 1] if j < m else beyond[1]
                    bends.sort(key=lambda inter: _sharp_corners([a, A, *inter, B, b]))
                for inter in bends:
                    pts = [A] + inter + [B]
                    lengths = [math.hypot(b[0] - a[0], b[1] - a[1])
                               for a, b in zip(pts, pts[1:])]
                    new_len = sum(lengths)
                    # (to_the_nm: nor is one left that is shorter by less than
                    # min_gain, which the first phase does not take)
                    _is_tie = (allow_tie
                               and new_len - sub_len <= tie_tol
                               and (to_the_nm or sub_len - new_len <= tie_tol)
                               and sum(d > _SMOOTH_DEGENERATE_LEG
                                       for d in lengths) < legs[j] - legs[i])
                    if new_len > sub_len - min_gain and not _is_tie:
                        continue
                    if _is_tie and may_tie and not may_tie(pts):
                        continue
                    if may_lie(poly, i, j, pts):
                        found = (j, pts)
                        break
                if found:
                    break
            if found:
                out[i] = found
                i = found[0]
            else:
                i += 1
        return out

    def apply(tagged, out):
        """Splice accepted spans into a tagged polyline
        [(x, y, original_vertex_or_None)]. A bend within a
        hair of its span endpoint (near-diagonal spans put it
        there) is dropped and the endpoint kept exact, so no
        sliver leg is emitted; the gap is far below
        SOFT_JOINT_MIN_GAP."""
        res = []
        k = 0
        while k < len(tagged):
            if k in out:
                j, pts = out[k]
                res.append(tagged[k])
                for x, y in pts[1:-1]:
                    if (math.hypot(x - pts[0][0], y - pts[0][1])
                            > _SMOOTH_DEGENERATE_LEG and
                            math.hypot(x - pts[-1][0], y - pts[-1][1])
                            > _SMOOTH_DEGENERATE_LEG):
                        res.append((x, y, None))
                k = j
            else:
                res.append(tagged[k])
                k += 1
        return res

    tagged = [(x, y, k) for k, (x, y) in enumerate(vpts)]
    tagged = apply(tagged, collapse(vpts, list(range(n)), False))
    pos = {t[2]: p for p, t in enumerate(tagged) if t[2] is not None}
    leg_pos = [pos[k] if (k in pos and pos.get(k + 1) == pos[k] + 1)
               else None for k in range(n)]
    tagged = apply(tagged, collapse([(t[0], t[1]) for t in tagged],
                                    leg_pos, True))

    # Back onto ORIGINAL vertex indices: each run between two
    # surviving original vertices that is not the untouched
    # original leg is one span (its pts may hold 2+ legs).
    spans = {}
    p = 0
    while p < len(tagged) - 1:
        a = tagged[p][2]
        q = p + 1
        while tagged[q][2] is None:
            q += 1
        b = tagged[q][2]
        if not (q == p + 1 and b == a + 1):
            pts = [(t[0], t[1]) for t in tagged[p:q + 1]]
            new_len = sum(math.hypot(pts[r + 1][0] - pts[r][0],
                                     pts[r + 1][1] - pts[r][1])
                          for r in range(len(pts) - 1))
            spans[a] = (b, pts, max(0.0, cum[b] - cum[a] - new_len))
        p = q
    return spans


def _splices_tracks(fn):
    """FN, a pass that puts new tracks in the place of others in pcb_data.segments and changes no copper where it stands, run in single_ended_routing.spliced_copper:
    no digest of the list at each question, what was read of the tracks that stay is kept, and what stands near a track is looked up by place."""
    import functools

    @functools.wraps(fn)
    def run(results, pcb_data, *args, **kwargs):
        from single_ended_routing import spliced_copper
        with spliced_copper(pcb_data):
            return fn(results, pcb_data, *args, **kwargs)
    return run


@_splices_tracks
def smooth_octolinear_chains(results, pcb_data: PCBData, scope_net_ids=None,
                             clearance: float = 0.1,
                             keep_input_copper: bool = False,
                             net_clearances=None,
                             board_edge_clearance: float = 0.0,
                             config=None,
                             skip_net_ids=None,
                             dry_run: bool = False,
                             min_gain: float = 0.01,
                             max_net_segs: int = 4000,
                             max_chain_segs: int = 100,
                             to_the_nm: bool = False,
                             last: Optional[list] = None):
    """Collapse grid-A* staircase micro-jogs into octolinear shortcuts (#536).

    Walks each net's simple track chains (split at junctions, same-net vias,
    pad landings, width changes, layer changes) and greedily replaces the
    farthest reachable sub-path with an octolinear connector -- the direct
    segment when the span is already on a 45-degree bearing, else a single
    diagonal+axis elbow (_octolinear_bends). Output stays STRICTLY octolinear;
    no arbitrary-angle chords. A span is only replaced when the connector

      * keeps clearance from all foreign copper (pads / segments / vias),
        NPTH holes at their higher floor, and the board edge -- with a
        .kicad_dru layer rule replacing the base clearance on ruled layers
        (#498, which the older graze passes never honored) and a .kicad_dru
        TRACK rule raising the seg-vs-seg term on top of it (#735);
      * is shorter than the copper it replaces by at least min_gain, or
        (#958, in a second greedy phase over the shortened chain, which
        also takes the strictly shorter connectors the first phase's new
        bends expose) equal in length to floating-point roundoff with
        strictly fewer emitted legs -- a jog that is already a shortest
        octolinear path loses its needless corner at the same length;
        min_gain is never an allowance to get longer;
      * strands no same-net copper: mid-span via taps, pad touches, and
        T/X-touching sibling tracks hold their span un-collapsed unless the
        touch sits at a kept endpoint; and a sibling that ENDS on the copper
        replaced has to end on the connector too (#2300);
      * on a net a --keep-away rule prices, puts no more track inside the
        band than the copper it replaces, measured as keep_away_report
        measures the shipped board (#2006). The router bent the staircase
        away from the other side's copper; a shortcut through the band
        would hand that space back.

    Per net, the result is committed only if check_net_connectivity does not
    grade it worse than the original. The guard runs WITHOUT pour credit:
    endpoints are preserved by construction, so the track/via/pad graph
    alone must not degrade -- raw zone-outline credit would mask a real
    track loss behind fill the refill may not produce.

    A chain is also kept as routed when its straightened copper would SPLIT
    another net's pour on its layer so that pads the pour joined are joined
    no longer (pour_guard.PourSplitCheck, read on KiCad's own fill of the
    board the run started from, the copper now standing in a window round
    the chain knocked out of it). The plane finalize repairs such a cut only
    where a tap to the cut-off piece still finds room, and the smoothing has
    no reason to make one: measured on a memory part's array, a shortcut on
    one net's staircase cut the pour neck a ground ball's via hung on, the
    finalize's tap for that ball needed another net ripped, its re-route
    failed, and the ground net shipped open. dry_run=True measures without
    mutating anything -- the #536 "is it worth it on OUR output" instrument
    (the pour check refuses there as it would for real). Other soft costs are
    deliberately not consulted (the router's corridors are a routing-time
    concept); the keep-away is the exception because it is graded on the
    copper after routing (JSON_SUMMARY['keep_away']). Callers gate this to
    the final chain step -- see cleanup_pipeline.

    last: None, or, in the last look at a board, when nothing is laid after
    this, the rooms of its pads that still wait for their copper
    (waiting_pad_rooms). Then a way as long with fewer corners may lie in a
    fine-pitch field too: the room it takes there is held for such a pad, and
    only round one. And a pad holds a track once, in its middle where the track
    ends there, not at every corner it has in the pad's copper
    (corners_on_the_way_in), so it comes in straight. And no pour is cut in two
    on its layer, though another layer may join the parts.

    Returns (changed_count, nets_changed, original_segments_to_remove,
    added_segments, stats)."""
    from collections import defaultdict
    from check_connected import check_net_connectivity
    from geometry_utils import segment_to_segment_closest_points, segment_to_segment_distance, segments_intersect
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    from connectivity import COINCIDENCE_TOL
    from keep_away import band_meter
    from pair_exchange import _seg_hits_box

    clears, pair_base = track_clears_fn(pcb_data, config, clearance,
                                        net_clearances, board_edge_clearance, AT_BOUND if last is not None else 0.0)

    # FINE-PITCH PAD FIELDS, from the board's OWN helpers -- `detect_bga_pitch`
    # and `get_footprint_bounds`, the two `auto_detect_bga_exclusion_zones` is
    # itself built from. A dense field's inter-pad space is escape corridor: the
    # only way out for a pad that still needs one.
    #
    # Keyed on PITCH, not on the package name. `find_components_by_type('BGA')`
    # is the obvious reuse and it is the wrong set here: ft2232h_jtag's U4 --
    # the part whose corridor this fix exists for -- is
    # `Package_QFP:LQFP-64_10x10mm_P0.5mm`, so `detect_package_type` calls it
    # QFP and the BGA filter returns nothing. (Its log line "BGA Grid Analysis
    # for U4" is the FANOUT's grid analyser, which runs on any candidate and
    # finds a pitch in a QFP's peripheral rows.) What makes the space a corridor
    # is the pitch, not the ball/lead distinction, so a 0.5mm QFP and a 0.65mm
    # BGA both qualify and ottercast's 0.2mm QFN does too.
    #
    # A static REGION deliberately, not "pads that currently lack copper": that
    # set changes on every route pass, so a guard keyed on it fires differently
    # each lap. Measured -- an earlier cut keyed on waiting pads and
    # destabilised ottercast_audio's five-pass chain (2 -> 4 nets incomplete)
    # while fixing ft2232h_jtag. A package does not move between passes.
    # In the last look no pass follows and no field guards anything: there the
    # pads that still wait are the rule, each with the room round it.
    _rooms, last = last or [], last is not None
    # (how near copper of the net counts as touching: in the last look with the hair of AT_BOUND, for the plugin's numbers differ from the file's in the last digit)
    near_tol = COINCIDENCE_TOL + AT_BOUND if last else COINCIDENCE_TOL
    _dense_boxes = []
    try:
        from kicad_parser import detect_bga_pitch, get_footprint_bounds
        for _fp in () if last else pcb_data.footprints.values():
            if not pad_field_is_corridor(
                    _fp, getattr(config, 'track_width', None) or 0.15,
                    clearance):
                continue
            _dense_boxes.append(fine_pitch_field_bounds(_fp))
    except Exception:
        _dense_boxes = []

    def _in_dense_field(x1, y1, x2, y2):
        for (bx0, by0, bx1, by1) in _dense_boxes:
            if (min(x1, x2) <= bx1 and max(x1, x2) >= bx0
                    and min(y1, y2) <= by1 and max(y1, y2) >= by0):
                return True
        return False

    # Foreign-net POURS: a shortcut inside one is DRC-legal -- the refill
    # carves around it -- but can sever the pour's corridor to a pad.
    # Routing leaves such a cut to the
    # in-run plane finalize / kicad-oracle recheck (cleanup -> write ->
    # finalize, both fronts), which welds what the refill broke where a tap
    # still finds room. A shortcut gains a fraction of a millimetre and has
    # no reason to hand the finalize that work: a chain whose straightened
    # copper splits another net's pour so that pads it joined fall apart is
    # kept as routed (_pour_split below; the docstring has the measured
    # case). Its view is the fill the run started from, the copper since
    # knocked out locally. The fill-model caches are still invalidated
    # below so the oracle's zone credit sees the smoothed copper, never a
    # stale pre-smoothing fill.
    from pour_guard import PourSplitCheck
    _pour_split = PourSplitCheck(pcb_data, pair_base, by_layer=last)
    if not _pour_split.zones:
        _pour_split = None


    def vk(x, y):
        return (round(x, 3), round(y, 3))

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected')) or
                len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or
                (after.get('num_components') or 1) > (before.get('num_components') or 1))

    routed_seg_result = {}
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_result[id(s)] = r

    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if s.net_id and (scope_net_ids is None or s.net_id in scope_net_ids):
            segs_by_net[s.net_id].append(s)

    skip_net_ids = set(skip_net_ids or ())

    removed_ids = set()
    original_to_remove = []
    added_segments = []
    nets_changed = 0
    stats = {'nets': 0, 'nets_skipped_large': 0, 'chains': 0, 'spans': 0,
             'segs_removed': 0, 'segs_added': 0, 'saved_mm': 0.0,
             'chains_reverted': 0, 'chains_pour_kept': 0, 'pour_kept': [],
             'kept_nets': set(), 'nets_rechecked': 0}

    # One check of the connections for the whole net, after all its chains
    # are straightened, and a check per chain only for a net that one check
    # finds worse: the net is taken back and straightened again, chain by
    # chain (#2285). A check reads the whole net, so one per chain cost 14 s
    # against 3.6 s on a ground of 1,611 track pieces.
    _per_chain = set()          # nets straightened again with a check per chain
    _again = []                 # a net taken back, to be straightened again

    def _nets_in_turn(order):
        for n in order:
            yield n
            while _again:
                yield _again.pop()

    try:
        # (the last look: by name, since the ids a board without numbers gets go
        # by the order of its file)
        for net_id in _nets_in_turn(ticking(sorted(segs_by_net, key=lambda n: (pcb_data.nets[n].name if last and n in pcb_data.nets else '', n)))):
            # a cache pinned to the last net serves no other (see the splice)
            pcb_data._foreign_seg_arr_pin = None
            if net_id in skip_net_ids:
                continue
            whole_net = not dry_run and net_id not in _per_chain
            if whole_net:
                # what the net's commits change, to take them back (_again)
                _undo = {'segments': pcb_data.segments, 'results': len(results),
                         'original': len(original_to_remove), 'added': len(added_segments),
                         'removed_ids': [], 'res': {},
                         'stats': {k: v for k, v in stats.items() if not isinstance(v, (set, list))},
                         'kept': net_id in stats['kept_nets'], 'pour_kept': len(stats['pour_kept'])}
                if _pour_split is not None:
                    _pour_split.mark()
            net_segs = segs_by_net[net_id]
            if len(net_segs) < 2:
                continue
            if len(net_segs) > max_net_segs:
                stats['nets_skipped_large'] += 1
                continue
            stats['nets'] += 1
            net_pads = pcb_data.pads_by_net.get(net_id, [])
            net_vias = vias_by_net.get(net_id, [])
            # #2006: built per net, after the nets before it were smoothed.
            in_band = band_meter(pcb_data, config, net_id) if config is not None else None

            candidates = [s for s in net_segs
                          if not getattr(s, 'graphic', False)
                          and not getattr(s, 'held_by', None)
                          and not getattr(s, 'arc', 0)
                          # (a caller that names its own tracks may name locked ones: the last look pulls the run's own lanes straight)
                          and (id(s) in routed_seg_result if keep_input_copper else not getattr(s, 'locked', False))
                          and math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > 1e-6]
            if len(candidates) < 2:
                continue

            # Endpoint incidence over ALL same-net segments (any layer/width): an
            # interior chain vertex must be touched by exactly its two chain
            # segments -- a third endpoint there (other width, other layer via a
            # barrel, a tee) makes it an anchor.
            inc = defaultdict(int)
            for s in net_segs:
                inc[vk(s.start_x, s.start_y)] += 1
                inc[vk(s.end_x, s.end_y)] += 1
            via_pts = {vk(v.x, v.y) for v in net_vias}
            # (the last look: {layer: {corner: [its tracks]}}. Tracks of two
            # layers with an end at one place meet at a via or a plated pad,
            # which hold them by themselves, and nowhere else.)
            ends_on = defaultdict(lambda: defaultdict(list))
            for s in net_segs if last else ():
                for q in {vk(s.start_x, s.start_y), vk(s.end_x, s.end_y)}:
                    ends_on[s.layer][q].append(s)

            def pad_reach(pad):
                return math.hypot(pad.size_x, pad.size_y) / 2.0

            def pad_touched(pad, x1, y1, x2, y2, w):
                """Does a leg come near enough to the pad to be held by it? By
                the circle round the pad; in the last look by its copper: a pad
                13 mm long and 0.5 high held every step within 6 mm of it."""
                return (_pt_seg_dist(pad.global_x, pad.global_y, x1, y1, x2, y2) < pad_reach(pad) + w / 2.0 + near_tol
                        and (not last or segment_to_pad_copper_distance(x1, y1, x2, y2, pad) <= w / 2.0 + near_tol))

            def pad_on_layer(pad, layer):
                return layer in pad.layers or any('*' in L for L in pad.layers)

            groups = defaultdict(list)
            for s in candidates:
                groups[(s.layer, round(s.width, 4))].append(s)

            before = None
            net_changed = False
            for (layer, w), gsegs in sorted(groups.items()):
                if len(gsegs) < 2:
                    continue
                gadj = defaultdict(list)
                for s in gsegs:
                    gadj[vk(s.start_x, s.start_y)].append(s)
                    gadj[vk(s.end_x, s.end_y)].append(s)
                way_in = corners_on_the_way_in(
                    ends_on[layer], [p for p in net_pads if pad_on_layer(p, layer)]) if last else {}
                ports = pin_ports(pcb_data, ends_on[layer], [p for p in net_pads if pad_on_layer(p, layer)]) if last else {}

                def pad_anchored(x, y):
                    for pad in net_pads:
                        if not pad_on_layer(pad, layer) or (x, y) in way_in.get(id(pad), ()):
                            continue
                        r = pad_reach(pad) + w / 2.0 + near_tol
                        if abs(x - pad.global_x) > r or abs(y - pad.global_y) > r:
                            continue
                        if point_to_pad_distance(x, y, pad) <= w / 2.0 + near_tol:
                            return True
                    return False

                def interior(v):
                    return (len(gadj[v]) == 2
                            and (len(ends_on[layer][v]) if last else inc[v]) == 2
                            and v not in via_pts and v not in ports
                            and not pad_anchored(v[0], v[1]))

                anchors = [v for v in gadj if not interior(v)]
                used = set()
                for start_key in ticking(anchors):
                    for seg0 in list(gadj[start_key]):
                        if id(seg0) in used:
                            continue
                        # Walk from this anchor to the next anchor, carrying the
                        # ACTUAL endpoint coordinates (keys are only adjacency).
                        chain = []
                        if vk(seg0.start_x, seg0.start_y) == start_key:
                            vpts = [(seg0.start_x, seg0.start_y)]
                        else:
                            vpts = [(seg0.end_x, seg0.end_y)]
                        cur_key = start_key
                        s = seg0
                        while True:
                            used.add(id(s))
                            chain.append(s)
                            if vk(s.start_x, s.start_y) == cur_key:
                                nxt_pt = (s.end_x, s.end_y)
                            else:
                                nxt_pt = (s.start_x, s.start_y)
                            vpts.append(nxt_pt)
                            cur_key = vk(*nxt_pt)
                            if cur_key == start_key:
                                break                     # ring
                            if not interior(cur_key):
                                break
                            if len(chain) >= max_chain_segs:
                                # #2270: walk the rest of the chain from here.
                                anchors.append(cur_key)
                                break
                            nxt = [t for t in gadj[cur_key] if id(t) not in used]
                            if not nxt:
                                break
                            s = nxt[0]
                        if cur_key == start_key or len(chain) < 2:
                            continue
                        stats['chains'] += 1
                        n = len(chain)

                        # Same-net copper touching the chain mid-body: each touch
                        # pins its span unless the touch sits at a kept endpoint.
                        # (touch_x, touch_y, chain_seg_index, reach, what touches: the
                        # line along its middle and half its width. A kept end holds it
                        # with its middle in that copper, or the way that comes runs into
                        # it: an end that only reached it with its edge left a net hanging
                        # by 0.01 mm, its corner in the via cut off)
                        chain_ids = {id(s) for s in chain}
                        _cxs = [p[0] for p in vpts]
                        _cys = [p[1] for p in vpts]
                        _bb = (min(_cxs), min(_cys), max(_cxs), max(_cys))
                        touches = []
                        for v in net_vias:
                            r = getattr(v, 'size', 0.0) / 2.0 + w / 2.0 + near_tol
                            for k in range(n):
                                if _pt_seg_dist(v.x, v.y, vpts[k][0], vpts[k][1],
                                                vpts[k + 1][0], vpts[k + 1][1]) < r:
                                    touches.append((v.x, v.y, k, r, (v.x, v.y, v.x, v.y), getattr(v, 'size', 0.0) / 2.0))
                        pad_touches = []  # (pad, chain_seg_index)
                        for pad in net_pads:
                            if not pad_on_layer(pad, layer):
                                continue
                            for k in range(n):
                                if pad_touched(pad, *vpts[k], *vpts[k + 1], w):
                                    pad_touches.append((pad, k))
                        # (where other tracks of the net end on this one. A new way that leaves such an end beside it
                        # joins it by less than its width, and nothing that grades a board says so, #2300)
                        joined = []
                        for o in net_segs:
                            if id(o) in chain_ids or o.layer != layer:
                                continue
                            r = (o.width + w) / 2.0 + near_tol
                            # bbox prefilter: sibling nowhere near the chain
                            if (max(o.start_x, o.end_x) < _bb[0] - r or
                                    min(o.start_x, o.end_x) > _bb[2] + r or
                                    max(o.start_y, o.end_y) < _bb[1] - r or
                                    min(o.start_y, o.end_y) > _bb[3] + r):
                                continue
                            _obb = (min(o.start_x, o.end_x) - r,
                                    min(o.start_y, o.end_y) - r,
                                    max(o.start_x, o.end_x) + r,
                                    max(o.start_y, o.end_y) + r)
                            joined += [e for e in ((o.start_x, o.start_y), (o.end_x, o.end_y)) if _lies_on(e, vpts)]
                            line = (o.start_x, o.start_y, o.end_x, o.end_y)
                            for k in range(n):
                                if (max(vpts[k][0], vpts[k + 1][0]) < _obb[0] or
                                        min(vpts[k][0], vpts[k + 1][0]) > _obb[2] or
                                        max(vpts[k][1], vpts[k + 1][1]) < _obb[1] or
                                        min(vpts[k][1], vpts[k + 1][1]) > _obb[3]):
                                    continue
                                # (the last look: a track that meets this one by an
                                # end, of either, holds it there. The test for a crossing
                                # answers by the last digit where one only touches.)
                                d, pt_on_chain = _nearest_by_ends(vpts[k], vpts[k + 1], o) if last else (None, None)
                                if last and d <= AT_BOUND:
                                    touches.append((*pt_on_chain, k, r, line, o.width / 2.0))
                                    continue
                                # Mid-body X-crossings connect copper too (#162
                                # self-crossings exist) but have no close endpoint
                                # pair -- take the true crossing point; collinear
                                # overlaps pin at the sibling's midpoint.
                                if segments_intersect(vpts[k][0], vpts[k][1],
                                                      vpts[k + 1][0], vpts[k + 1][1],
                                                      o.start_x, o.start_y,
                                                      o.end_x, o.end_y):
                                    xp = _seg_cross_point(vpts[k][0], vpts[k][1],
                                                          vpts[k + 1][0], vpts[k + 1][1],
                                                          o.start_x, o.start_y,
                                                          o.end_x, o.end_y)
                                    if xp is None:
                                        xp = ((o.start_x + o.end_x) / 2.0,
                                              (o.start_y + o.end_y) / 2.0)
                                    touches.append((xp[0], xp[1], k, r, line, o.width / 2.0))
                                    continue
                                if not last:
                                    d, pt_on_chain, _pt2 = segment_to_segment_closest_points(
                                        Segment(start_x=vpts[k][0], start_y=vpts[k][1],
                                                end_x=vpts[k + 1][0], end_y=vpts[k + 1][1],
                                                width=w, layer=layer, net_id=net_id), o)
                                if d < r:
                                    touches.append((pt_on_chain[0], pt_on_chain[1], k, r, line, o.width / 2.0))

                        # Same-net touches were found on the ORIGINAL legs. On a
                        # later polyline a touch pins the leg its original leg
                        # maps to (when that leg was kept) plus every leg within
                        # its reach -- the rule the list was built with -- so a
                        # touch phase 1 left at a kept endpoint pins the legs
                        # around that vertex in phase 2.
                        _tl = {}
                        for tx, ty, k, *what in touches:
                            _tl.setdefault((tx, ty, *what), set()).add(k)
                        touch_list = [(*t, ks) for t, ks in _tl.items()]
                        _pl = {}
                        for pad, k in pad_touches:
                            _pl.setdefault(id(pad), (pad, set()))[1].add(k)
                        pad_list = list(_pl.values())

                        def _legsets(poly, leg_pos):
                            m = len(poly) - 1
                            tl, pl = [], []
                            for tx, ty, r, line, half, ks in touch_list:
                                legs = {leg_pos[k] for k in ks if leg_pos[k] is not None}
                                for p in range(m):
                                    if _pt_seg_dist(tx, ty, poly[p][0], poly[p][1],
                                                    poly[p + 1][0], poly[p + 1][1]) < r:
                                        legs.add(p)
                                tl.append((line, half, r, legs))
                            for pad, ks in pad_list:
                                legs = {leg_pos[k] for k in ks if leg_pos[k] is not None}
                                for p in range(m):
                                    if pad_touched(pad, *poly[p], *poly[p + 1], w):
                                        legs.add(p)
                                pl.append((pad, legs))
                            return tl, pl

                        # clears() is a function of FOREIGN copper only, which
                        # nothing inside this chain's evaluation changes (the
                        # commit comes after both phases), and phase 2 re-asks
                        # phase 1's blocked probes -- same endpoints, same bends
                        # -- so one memo per chain makes the second phase cost
                        # only its genuinely new legs (measured on splitflap's
                        # signal step: 5128 probes / 2.3 s before #958, 8525 /
                        # 3.7 s with a bare second phase, 4666 / 2.1 s memoised).
                        _cmemo = {}

                        def clears_m(x1, y1, x2, y2, _layer, _net_id, _w, closed=False):
                            key = (x1, y1, x2, y2, closed)
                            v = _cmemo.get(key)
                            if v is None:
                                v = _cmemo[key] = clears(x1, y1, x2, y2, layer, net_id, w, closed)
                            return v

                        _bmemo = {}

                        def band_m(x1, y1, x2, y2):
                            key = (x1, y1, x2, y2)
                            v = _bmemo.get(key)
                            if v is None:
                                v = _bmemo[key] = in_band(layer, x1, y1, x2, y2, w)
                            return v

                        def band_kept(poly, i, j, pts):
                            # #2006: no more track inside a keep-away band
                            # than the sub-path poly[i..j] it replaces.
                            if in_band is None:
                                return True
                            added = sum(band_m(pts[q][0], pts[q][1],
                                               pts[q + 1][0], pts[q + 1][1])
                                        for q in range(len(pts) - 1))
                            if added <= 0.0:
                                return True
                            return added <= sum(band_m(poly[p][0], poly[p][1],
                                                       poly[p + 1][0], poly[p + 1][1])
                                                for p in range(i, j)) + 1e-9

                        # [(a line or a pad, how near)]: what the stretch asked about last
                        # holds and neither of its ends does, but by a graze. The way that
                        # comes for it has to run into that as deep (`lies`).
                        owed = []

                        def held(poly, leg_pos):
                            tl, pl = _legsets(poly, leg_pos)

                            def span_free(i, j):
                                ax, ay = poly[i]
                                bx, by = poly[j]
                                owed.clear()
                                for line, half, r, legs in tl:
                                    if any(i <= p < j for p in legs):
                                        off = min(_pt_seg_dist(ax, ay, *line), _pt_seg_dist(bx, by, *line))
                                        if off >= r:
                                            return False
                                        near = off if off <= half + near_tol else min(
                                            segment_to_segment_distance(*poly[p], *poly[p + 1], *line) for p in range(i, j))
                                        if off > near + near_tol:
                                            owed.append((line, max(half, near)))
                                # Pad touches are exempt only when the pad EXACTLY
                                # touches a kept endpoint's capsule end -- a bounding-
                                # radius "near the endpoint" test waived mid-span pad
                                # contacts on big rect pads (anyshake GNDA: C75/C76
                                # stranded, masked in-pass by pour outline credit).
                                for pad, legs in pl:
                                    if any(i <= p < j for p in legs):
                                        off = min(point_to_pad_distance(ax, ay, pad), point_to_pad_distance(bx, by, pad))
                                        if off > w / 2.0 + near_tol:
                                            return False
                                        near = off if off <= near_tol else min(
                                            segment_to_pad_copper_distance(*poly[p], *poly[p + 1], pad) for p in range(i, j))
                                        if off > near + near_tol:
                                            owed.append((pad, near))
                                return True
                            return span_free

                        def outside_fields(pts):
                            # No EQUAL-LENGTH rearrangement inside a
                            # FINE-PITCH pad field (#958 + this).
                            #
                            # Straightening does not add copper -- it
                            # MOVES it. A staircase hugs its own
                            # corner; the diagonal replacing it cuts
                            # across, sweeping through the space the
                            # steps left open. Between 0.5mm-pitch
                            # balls that space is the escape corridor
                            # for a pad that still needs one, and
                            # BOTH variants are DRC-legal, so
                            # clears() cannot choose between them. A
                            # tie buys one fewer leg; it must not buy
                            # it there.
                            #
                            # Measured on ft2232h_jtag, +1V8 under
                            # U4's 18x18 0.5mm BGA -- 3.8728mm either
                            # way, 3 legs vs 2:
                            #   run at y=102.900  ->  run at y=102.600
                            # 0.15mm from where /OSCI's #666
                            # bare-ball escape drops its via. The
                            # dogbone failed, the rescue failed, and
                            # /OSCI shipped in two pieces.
                            #
                            # Strictly-shorter collapses are
                            # untouched, inside the field as well --
                            # those pay real length for the space,
                            # the trade #536 has always made.
                            return not any(_in_dense_field(pts[q][0], pts[q][1], pts[q + 1][0], pts[q + 1][1])
                                           for q in range(len(pts) - 1))

                        def outside_rooms(pts):
                            return not any(_seg_hits_box(*a, *b, room) for a, b in zip(pts, pts[1:]) for room in _rooms)

                        # (where it ends at the first turn of a track out of a slender pin, the way into that pin counts beside it, and no turn there gets square)
                        beyond = [ports[v][1] if v in ports else None for v in (start_key, cur_key)]

                        def squares(poly, i, j, pts):
                            for b, at_end, was, now in ((beyond[0], i == 0, poly[i:i + 2], pts[:2]), (beyond[1], j == len(poly) - 1, poly[j - 1:j + 1][::-1], pts[-2:][::-1])):
                                if b is not None and at_end:
                                    old, new = ((p[0] - b[0]) * (q[0] - p[0]) + (p[1] - b[1]) * (q[1] - p[1]) for p, q in (was, now))
                                    if new < 1e-9 <= old:
                                        return True
                            return False

                        def lies(poly, i, j, pts):
                            if any(_lies_on(e, poly[i:j + 1]) and not _lies_on(e, pts) for e in joined) or squares(poly, i, j, pts):
                                return False
                            if any(min(segment_to_segment_distance(*a, *b, *what) if isinstance(what, tuple) else segment_to_pad_copper_distance(*a, *b, what)
                                       for a, b in zip(pts, pts[1:])) > near + near_tol for what, near in owed):
                                return False
                            return clears_in_place(clears_m, config, pts, poly[i:j + 1], layer, net_id, w) and band_kept(poly, i, j, pts)

                        spans = octolinear_ways(vpts, lies, held, outside_rooms if _rooms else outside_fields if _dense_boxes else None, min_gain, to_the_nm, beyond)
                        if not spans:
                            continue

                        new_chain_segs = []
                        removed_chain = []
                        gain = 0.0
                        k = 0
                        while k < n:
                            if k in spans:
                                j, pts, g = spans[k]
                                gain += g
                                for q in range(len(pts) - 1):
                                    # Drop degenerate elbow legs (near-diagonal
                                    # spans put the bend within a hair of an
                                    # endpoint); the sub-writer-precision gap is
                                    # far below SOFT_JOINT_MIN_GAP.
                                    if math.hypot(pts[q + 1][0] - pts[q][0],
                                                  pts[q + 1][1] - pts[q][1]) > _SMOOTH_DEGENERATE_LEG:
                                        new_chain_segs.append(Segment(
                                            start_x=pts[q][0], start_y=pts[q][1],
                                            end_x=pts[q + 1][0], end_y=pts[q + 1][1],
                                            width=w, layer=layer, net_id=net_id))
                                removed_chain.extend(chain[k:j])
                                k = j
                            else:
                                k += 1
                        # NO pour credit in the guard (deliberate, unlike the graze
                        # nudge): raw zone-OUTLINE credit overstates the real fill
                        # (clearance carving), so it can bless a chain whose
                        # removed span was the only REAL path to a pad (anyshake
                        # GNDA). Endpoints are preserved by construction, so
                        # requiring the track/via/pad graph alone not to degrade
                        # costs nothing on genuinely pour-served nets.
                        if before is None and not whole_net:
                            before = check_net_connectivity(net_id, net_segs, net_vias,
                                                            net_pads, [],
                                                            pcb_data=pcb_data)
                        _rm = {id(s) for s in removed_chain}
                        trial = [s for s in net_segs if id(s) not in _rm] + new_chain_segs
                        if not whole_net and worse(before, check_net_connectivity(net_id, trial, net_vias,
                                                                                  net_pads, [],
                                                                                  pcb_data=pcb_data)):
                            stats['chains_reverted'] += 1
                            stats['kept_nets'].add(net_id)
                            continue
                        if _pour_split is not None:
                            _cut = _pour_split.cut(net_id, layer, w,
                                                   removed_chain, new_chain_segs)
                            if _cut:
                                stats['chains_pour_kept'] += 1
                                stats['kept_nets'].add(net_id)
                                stats['pour_kept'].append(
                                    f"{getattr(pcb_data.nets.get(net_id), 'name', net_id)} "
                                    f"on {layer} would cut {_cut}")
                                continue

                        stats['spans'] += len(spans)
                        stats['segs_removed'] += len(removed_chain)
                        stats['segs_added'] += len(new_chain_segs)
                        stats['saved_mm'] += gain
                        if dry_run:
                            continue

                        res = None
                        for s in removed_chain:
                            if id(s) in routed_seg_result:
                                if whole_net and id(s) not in removed_ids:
                                    _undo['removed_ids'].append(id(s))
                                removed_ids.add(id(s))
                                res = res or routed_seg_result[id(s)]
                            else:
                                original_to_remove.append(s)
                        if res is None:
                            res = {'new_segments': [], 'new_vias': [],
                                   'cleanup': 'smooth_octolinear'}
                            results.append(res)
                        elif whole_net and id(res) not in _undo['res']:
                            _undo['res'][id(res)] = (res, 'new_segments' in res, res.get('new_segments'))
                        res['new_segments'] = list(res.get('new_segments') or []) + new_chain_segs
                        added_segments.extend(new_chain_segs)
                        # Splice pcb_data NOW, per commit (#508 finding 5): later
                        # chains/nets must see this one's copper at its new place.
                        pcb_data.segments = [s for s in pcb_data.segments
                                             if id(s) not in _rm] + new_chain_segs
                        # Only this net's copper moved, and every clearance
                        # query of its chains masks this net's own rows: the
                        # foreign-segment cache stays exact for it, so it is
                        # pinned to the net rather than dropped (a rebuild of
                        # every segment after each splice was 55 ms x 1023 on
                        # a 104k-segment board). A query about another net,
                        # or the next net, checks and rebuilds as usual.
                        pcb_data._foreign_seg_arr_pin = net_id
                        if _pour_split is not None:
                            _pour_split.commit(net_id, removed_chain,
                                               new_chain_segs)
                        net_segs = trial
                        net_changed = True
            if whole_net and net_changed and worse(
                    check_net_connectivity(net_id, segs_by_net[net_id], net_vias, net_pads, [],
                                           pcb_data=pcb_data),
                    check_net_connectivity(net_id, net_segs, net_vias, net_pads, [],
                                           pcb_data=pcb_data)):
                # the net is worse joined than before: take its commits back
                # and straighten it again, each chain checked as it is kept
                pcb_data.segments = _undo['segments']
                del results[_undo['results']:]
                del original_to_remove[_undo['original']:]
                del added_segments[_undo['added']:]
                removed_ids.difference_update(_undo['removed_ids'])
                for res, had, old in _undo['res'].values():
                    if had:
                        res['new_segments'] = old
                    else:
                        res.pop('new_segments', None)
                stats.update(_undo['stats'])
                if not _undo['kept']:
                    stats['kept_nets'].discard(net_id)
                del stats['pour_kept'][_undo['pour_kept']:]
                stats['nets_rechecked'] += 1
                if _pour_split is not None:
                    _pour_split.rollback()
                pcb_data._foreign_seg_arr_pin = None
                if hasattr(pcb_data, '_foreign_seg_arr_cache'):
                    pcb_data._foreign_seg_arr_cache = None
                _per_chain.add(net_id)
                _again.append(net_id)
                continue
            if net_changed:
                nets_changed += 1
    finally:
        pcb_data._foreign_seg_arr_pin = None
    if removed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_ids]
    if not dry_run and hasattr(pcb_data, '_foreign_seg_arr_cache'):
        pcb_data._foreign_seg_arr_cache = None
    if not dry_run and (removed_ids or original_to_remove):
        # Added copper carves pours the cached fill models don't know about;
        # a stale model OVER-credits fill for every later consumer (zone
        # credit, oracle skip gates). Removal-only passes may skip this
        # (stale = under-credit = conservative); an adding pass must not.
        try:
            delattr(pcb_data, '_plane_fill_models')
        except AttributeError:
            pass

    stats['saved_mm'] = round(stats['saved_mm'], 4)
    if _pour_split is not None and _pour_split.checked:
        stats['pour_check_s'] = round(_pour_split.secs, 2)
        stats['pour_fill'] = _pour_split.source
    return (len(removed_ids) + len(original_to_remove) + len(added_segments),
            nets_changed, original_to_remove, added_segments, stats)


def _geometric_collapse(vpts, max_deviation: float, forced=()):
    """Indices of the vertices that survive a pure-geometry collinear collapse.

    Deviation is measured from the vertex to the line joining the LAST KEPT
    point and the next one -- not to its immediate neighbours -- so the error
    of a 3+ piece run is bounded against the segment that will actually be
    emitted, instead of accumulating one hop at a time.

    A vertex that doubles back (the two legs point opposite ways) is always
    kept: the union of those two capsules is SHORTER than the joined span, so
    collapsing it would ADD copper. That case is same-net overlapping copper
    (issue #606), which this pass deliberately leaves alone.
    """
    kept = [0]
    for i in range(1, len(vpts) - 1):
        if i in forced:
            kept.append(i)
            continue
        ax, ay = vpts[kept[-1]]
        bx, by = vpts[i]
        cx, cy = vpts[i + 1]
        abx, aby = bx - ax, by - ay
        bcx, bcy = cx - bx, cy - by
        if math.hypot(abx, aby) <= 0.0 or math.hypot(bcx, bcy) <= 0.0:
            kept.append(i)
            continue
        if abx * bcx + aby * bcy <= 0.0:          # doubles back -- never merge
            kept.append(i)
            continue
        acx, acy = cx - ax, cy - ay
        L = math.hypot(acx, acy)
        dev = abs(acx * (ay - by) - (ax - bx) * acy) / L if L > 0.0 else 0.0
        if dev > max_deviation:
            kept.append(i)
    kept.append(len(vpts) - 1)
    return kept


def _collapse_collinear_vertices(vpts, max_deviation: float, pad_cover=None):
    """The collinear collapse of a chain's vertices, with PAD CUSTODY held.

    Geometry alone would let every collinear vertex go -- the merged capsule is
    the union of the ones it replaces, so the copper is identical and any pad
    the chain physically touched, it still touches. But connectivity is not
    graded on the copper: ``check_connected`` credits a pad at a segment
    ENDPOINT (``connectivity.endpoint_reaches_pad``), not at its closest point
    the way ``_pad_touches_copper_group`` does. Dropping a vertex that sits in a
    pad can therefore lose that pad's credit in the MODEL while the board is
    unchanged -- a phantom open that the downstream repair passes would then
    "fix" by adding copper nobody needed.

    So a vertex is droppable only when every same-net pad covering it also
    covers a vertex that SURVIVES. Re-solved to a fixpoint (each round forces
    the orphaned vertices back and recollapses) because forcing one vertex back
    changes which line the others are measured against.

    ``pad_cover`` is a callable (x, y) -> frozenset of pad ids, NOT a
    precomputed list: it is consulted only once the cheap geometric pass has
    found something to merge. Most chains on a board have no collinear joint at
    all, and pad_cover is the expensive part (a scan of the net's pads per
    vertex), so paying it per chain up front made the pass several times
    dearer for no result. None disables the custody rule entirely.
    """
    kept_idx = _geometric_collapse(vpts, max_deviation)
    if len(kept_idx) == len(vpts) or pad_cover is None:
        return [vpts[i] for i in kept_idx]

    pad_sets = [pad_cover(px, py) for (px, py) in vpts]
    if not any(pad_sets):
        return [vpts[i] for i in kept_idx]

    forced = set()
    while True:
        keep_set = set(kept_idx)
        covered = set()
        for i in kept_idx:
            covered |= pad_sets[i]
        orphaned = [i for i in range(len(vpts))
                    if i not in keep_set and not (pad_sets[i] <= covered)]
        if not orphaned:
            return [vpts[i] for i in kept_idx]
        forced.update(orphaned)
        kept_idx = _geometric_collapse(vpts, max_deviation, forced)


def merge_collinear_segments(results, pcb_data: PCBData, scope_net_ids=None,
                             keep_input_copper: bool = False,
                             max_deviation: float = 1e-6,
                             max_net_segs: int = 4000,
                             max_chain_segs: int = 1000,
                             dry_run: bool = False):
    """Join collinear same-net/same-layer/same-width track pieces (#811).

    ``simplify_path`` collapses collinear points at PATH level, before copper is
    emitted. Everything after that can re-introduce a collinear joint, and until
    this pass nothing joined them back, so a dead-straight track shipped as two
    or three separate segments. Measured sources, per-pass instrumented on
    splitflap_driver (25 joints at the end of the pipeline):

      * ``smooth_octolinear_chains``  +10 -- the elbow it substitutes lands
        collinear with the neighbouring kept segment, a joint it never revisits;
      * route emission                 11 -- terminal exact-pad stubs that
        ``_merge_terminal_to_exact`` declined (the merged span would graze), and
        multipoint links whose paths are simplified INDEPENDENTLY then joined;
      * ``prune_redundant_cycles``     +4 -- dropping a cycle branch turns a
        degree-3 junction into a collinear degree-2 joint;
      * ``close_soft_joints``          +1 -- its bridge is collinear with the
        two ends it joins, by construction.

    Denser boards carry proportionally more: kicad_files/routed_output.kicad_pcb
    ships 322 removable segments of 1701 (19%), with 78 straight tracks broken
    into three pieces.

    THE PASS MOVES NO COPPER. A joint is merged only when the shared vertex lies
    within ``max_deviation`` of the line joining its neighbours AND the two legs
    point the same way, so the merged capsule is the union of the originals. The
    default 1e-6 mm is KiCad's own internal unit (1 nm) -- below the board's
    coordinate resolution, so the copper polygon is unchanged, not merely close.
    That is not a guess at what is safe: the real population is bit-exactly
    collinear (deviation <= 1e-12 mm on every one of 322/25/81 joints measured
    across three boards), while genuine sub-degree KINKS sit at 1.2-2.4 um and
    are correctly left alone. Because nothing moves, this pass needs none of the
    clearance/connectivity guards the shape passes carry, and it is the one
    copper pass that may run AFTER ``close_soft_joints``: merging a bridge into
    its neighbours keeps the joint closed rather than reopening it.

    Merge eligibility comes from smooth_octolinear_chains' anchor model, with
    one deliberate difference. A vertex is interior only when the two chain
    segments are the ONLY same-net copper touching it (any layer, any width)
    and no same-net via sits there -- our connectivity model joins segments and
    barrels at ENDPOINTS, so merging across a tee or a barrel would strand that
    branch in the model even though the board is unchanged. A same-net PAD over
    the vertex does NOT veto the merge, because this pass keeps the copper the
    pad touches; instead the pad's custody is carried per vertex and a vertex is
    dropped only when every pad covering it also covers a surviving vertex (see
    _collapse_collinear_vertices). That distinction matters: pad-covered joints
    are 15 of the 25 on splitflap_driver -- the terminal exact-pad stubs that
    are the issue's own screenshot -- so vetoing them outright would have left
    the reported case unfixed. KiCad-locked segments are never merged at all:
    the user pinned that exact track.

    Overlapping (rather than merely touching) same-net copper is a different
    defect with a different fix -- see issue #606; this pass does not address it.

    Returns (merged_count, nets_changed, original_segments_to_remove,
    added_segments, stats)."""
    from collections import defaultdict
    from check_drc import point_to_pad_distance
    from connectivity import COINCIDENCE_TOL

    def vk(x, y):
        return (round(x, 3), round(y, 3))

    routed_seg_result = {}
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_result[id(s)] = r

    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if s.net_id and (scope_net_ids is None or s.net_id in scope_net_ids):
            segs_by_net[s.net_id].append(s)

    removed_ids = set()
    original_to_remove = []
    added_segments = []
    nets_changed = 0
    stats = {'nets': 0, 'nets_skipped_large': 0, 'chains': 0, 'joints': 0,
             'segs_removed': 0, 'segs_added': 0}

    for net_id in ticking(sorted(segs_by_net.keys())):
        net_segs = segs_by_net[net_id]
        if len(net_segs) < 2:
            continue
        if len(net_segs) > max_net_segs:
            stats['nets_skipped_large'] += 1
            continue
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_vias = vias_by_net.get(net_id, [])

        candidates = [s for s in net_segs
                      if not getattr(s, 'graphic', False)
                      and not _locked(s)
                      and (not keep_input_copper or id(s) in routed_seg_result)
                      and math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > 1e-9]
        if len(candidates) < 2:
            continue
        stats['nets'] += 1

        # Endpoint incidence over ALL same-net segments (any layer/width): a
        # third endpoint at a vertex (other width, other layer via a barrel, a
        # tee) makes it an anchor, not an interior point.
        inc = defaultdict(int)
        for s in net_segs:
            inc[vk(s.start_x, s.start_y)] += 1
            inc[vk(s.end_x, s.end_y)] += 1
        via_pts = {vk(v.x, v.y) for v in net_vias}

        groups = defaultdict(list)
        for s in candidates:
            groups[(s.layer, round(s.width, 4))].append(s)

        net_changed = False
        for (layer, w), gsegs in sorted(groups.items()):
            if len(gsegs) < 2:
                continue
            gadj = defaultdict(list)
            for s in gsegs:
                gadj[vk(s.start_x, s.start_y)].append(s)
                gadj[vk(s.end_x, s.end_y)].append(s)

            def pad_cover(x, y, _layer=layer, _w=w):
                """Ids of the same-net pads whose copper covers this point --
                the vertex's pad CUSTODY, which the collapse must not orphan.
                Same geometry smooth_octolinear_chains anchors on; here it is
                carried per vertex instead of vetoing the vertex outright."""
                out = set()
                for pad in net_pads:
                    if not (_layer in pad.layers or any('*' in L for L in pad.layers)):
                        continue
                    r = math.hypot(pad.size_x, pad.size_y) / 2.0 + _w / 2.0 + COINCIDENCE_TOL
                    if abs(x - pad.global_x) > r or abs(y - pad.global_y) > r:
                        continue
                    if point_to_pad_distance(x, y, pad) <= _w / 2.0 + COINCIDENCE_TOL:
                        out.add(id(pad))
                return frozenset(out)

            def interior(v):
                # A pad-covered vertex is NOT vetoed here (unlike smoothing,
                # which moves copper and so must not shortcut across a pad):
                # the merge keeps the copper, and pad custody is enforced per
                # vertex in _collapse_collinear_vertices instead. A third
                # same-net endpoint (inc > 2) and a via DO veto: our
                # connectivity model joins those at endpoints, so merging
                # across one would strand the third branch in the model.
                return len(gadj[v]) == 2 and inc[v] == 2 and v not in via_pts

            anchors = [v for v in gadj if not interior(v)]
            used = set()
            for start_key in anchors:
                for seg0 in list(gadj[start_key]):
                    if id(seg0) in used:
                        continue
                    # Walk anchor -> anchor, carrying the ACTUAL endpoint
                    # coordinates (the vk() keys are adjacency only).
                    chain = []
                    if vk(seg0.start_x, seg0.start_y) == start_key:
                        vpts = [(seg0.start_x, seg0.start_y)]
                    else:
                        vpts = [(seg0.end_x, seg0.end_y)]
                    cur_key = start_key
                    s = seg0
                    while True:
                        used.add(id(s))
                        chain.append(s)
                        if vk(s.start_x, s.start_y) == cur_key:
                            nxt_pt = (s.end_x, s.end_y)
                        else:
                            nxt_pt = (s.start_x, s.start_y)
                        vpts.append(nxt_pt)
                        cur_key = vk(*nxt_pt)
                        if cur_key == start_key:
                            break                     # ring
                        if not interior(cur_key):
                            break
                        if len(chain) >= max_chain_segs:
                            # #2270: walk the rest of the chain from here.
                            anchors.append(cur_key)
                            break
                        nxt = [t for t in gadj[cur_key] if id(t) not in used]
                        if not nxt:
                            break
                        s = nxt[0]
                    if cur_key == start_key or len(chain) < 2:
                        continue
                    stats['chains'] += 1

                    kept = _collapse_collinear_vertices(vpts, max_deviation,
                                                        pad_cover)
                    if len(kept) == len(vpts):
                        continue

                    new_chain_segs = [
                        Segment(start_x=kept[q][0], start_y=kept[q][1],
                                end_x=kept[q + 1][0], end_y=kept[q + 1][1],
                                width=w, layer=layer, net_id=net_id)
                        for q in range(len(kept) - 1)]
                    stats['joints'] += len(vpts) - len(kept)
                    stats['segs_removed'] += len(chain)
                    stats['segs_added'] += len(new_chain_segs)
                    if dry_run:
                        continue

                    res = None
                    for s in chain:
                        if id(s) in routed_seg_result:
                            removed_ids.add(id(s))
                            res = res or routed_seg_result[id(s)]
                        else:
                            original_to_remove.append(s)
                    if res is None:
                        res = {'new_segments': [], 'new_vias': [],
                               'cleanup': 'merge_collinear'}
                        results.append(res)
                    res['new_segments'] = list(res.get('new_segments') or []) + new_chain_segs
                    added_segments.extend(new_chain_segs)
                    # Splice pcb_data NOW, per chain (#508 finding 5), so the
                    # board and the write-list never disagree mid-pass.
                    _rm = {id(s) for s in chain}
                    pcb_data.segments = [s for s in pcb_data.segments
                                         if id(s) not in _rm] + new_chain_segs
                    net_changed = True
        if net_changed:
            nets_changed += 1

    if removed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_ids]
    if not dry_run and hasattr(pcb_data, '_foreign_seg_arr_cache'):
        pcb_data._foreign_seg_arr_cache = None
    # NO fill-model invalidation, unlike the shape passes: the copper polygon is
    # unchanged, so every cached pour model stays exactly as valid as it was.
    return (stats['segs_removed'] - stats['segs_added'], nets_changed,
            original_to_remove, added_segments, stats)


def _seg_worst_offender(pcb_data, net_id, s, clearance, net_clearances=None,
                        config=None):
    """The single worst foreign-copper offender below clearance of segment `s`:
    returns (shortfall_mm, t, away_x, away_y) or None. t is the parameter of the
    closest approach along `s`; (away_x, away_y) is the unit direction that
    increases the distance. Distances are edge-to-centreline, sampled like the
    _seg_foreign_*_dist trio (pads as their board-axis rect).

    #436: `clearance` should be the moving net's own floor (max(global, own
    class)); when `net_clearances` (net_id -> class clr) is given, each foreign
    element's class EXCESS over `clearance` is subtracted from its distance, so
    the shortfall ranking and the away-shift honor KiCad's pairwise max(own,
    foreign) per offender (e.g. a signal grazing an SMA-class trace is ranked by
    its 0.35 shortfall, not the 0.1 global).

    #617: `config` is optional. It feeds `resolve_hole_clearance`'s explicit
    `config.hole_clearance` override -- the board read itself is driven by
    `pcb_data.source_path`, so a caller with no config in hand still gets the
    board's declared floor -- and (#1630) its class/type-scoped rules and the
    rules binding a diff pair's P against its N, which replace the class term
    as the distance helpers fold them."""
    import numpy as np
    from single_ended_routing import (_foreign_pad_arrays, _foreign_seg_arrays,
                                      _foreign_via_arrays, _foreign_hole_capsules,
                                      _scoped_excess, _coupled_excess,
                                      _fold_scoped_excess, _fold_scoped_pad_excess,
                                      _area_excess, _fold_area_pad_excess,
                                      _hole_via_excess, _raise_excess)
    from routing_defaults import NPTH_TO_TRACK_CLEARANCE
    from obstacle_map import resolve_hole_clearance

    def _excess(fnids, ftype=None, kind=None, area_x=None):
        # per-foreign class clearance above `clearance` (the moving net's floor)
        if not net_clearances:
            out = np.zeros(len(fnids), dtype=float)
        else:
            out = np.array([max(0.0, net_clearances.get(int(f), clearance) - clearance)
                            for f in fnids], dtype=float)
        if config is None or ftype is None:
            return out
        # #1630: the rules the router built the copper at REPLACE the class
        # term, as the distance helpers fold them: a class/type-scoped rule
        # (#1491), then a rule binding a pair's P against its own N.
        out = _fold_scoped_excess(out, _scoped_excess(config, net_id, fnids, ftype,
                                                      clearance, s.layer))
        if area_x is not None:
            # #1843: a rule area binding the pair replaces the class term
            out = _fold_scoped_excess(out, area_x)
        return _fold_scoped_excess(out, _coupled_excess(config, net_id, fnids, kind,
                                                        clearance, s.layer))
    required = clearance + s.width / 2.0
    # NPTH mounting/mechanical holes carry no copper, so the pad/seg/via terms
    # miss them; a track crossing one is graded at the higher NPTH-to-track floor
    # (issue #308, urti GND vs J3's hole). Their required clearance differs from
    # the copper terms, so the worst offender is chosen by SHORTFALL, not raw
    # edge distance (a hole 0.15 away can out-rank a via 0.12 away).
    # #617: the board's own min_hole_clearance raises this floor too, so the
    # shortfall ranking sees the same band check_drc grades at. This is a
    # DETECTOR -- raising it can only make a real violation visible to the
    # micro-shift, never refuse a repair.
    # #760: the hole PAD's own local_clearance is the remaining term. check_drc
    # grades copper-to-hole at max(npth_clr, lc) (#326/#505), so a hole carrying
    # an override above the fab floor was ranked below what the grader requires.
    # It is per-hole, not board-wide, so it is folded into the DISTANCE as a
    # class-style excess (like the pad/seg/via terms' #436 _excess) and the
    # scalar `hole_required` still names the flat floor.
    hole_floor = max(clearance, NPTH_TO_TRACK_CLEARANCE,
                     resolve_hole_clearance(pcb_data, config))
    hole_required = hole_floor + s.width / 2.0
    # The per-hole excess also has to be SEEABLE: the sampling window `R`
    # below is sized from the requirement, so an override wider than it would
    # window out the very hole it applies to. Widen by the largest excess on
    # the board (cached with the capsules, so this costs nothing).
    _hcaps = _foreign_hole_capsules(pcb_data)
    hole_excess_max = (float(np.maximum(0.0, _hcaps[6] - hole_floor).max())
                       if _hcaps[6].size else 0.0)
    x1, y1, x2, y2 = s.start_x, s.start_y, s.end_x, s.end_y
    n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.005) + 1)
    ts = np.linspace(0.0, 1.0, n + 1)
    sx = x1 + (x2 - x1) * ts
    sy = y1 + (y2 - y1) * ts
    R = max(required, hole_required + hole_excess_max) + 0.2
    _area = getattr(config, 'area_clearance', None) if config is not None else None
    if _area is not None:
        # #1843: an area rule above `clearance` must stay in the window
        R += max([0.0] + [r.value - clearance for r in _area.regions
                         if r.value is not None])
    best = None  # (shortfall, t, qx, qy)

    def consider(dist, i, qx, qy, req=required):
        nonlocal best
        sf = req - dist
        if best is None or sf > best[0]:
            best = (sf, float(ts[i]), float(qx), float(qy))

    nids, cx, cy, hx, hy, cr, rc, rs, ex, ey, plc, _custom = \
        _foreign_pad_arrays(pcb_data, s.layer)
    _openings = pad_rows(pcb_data, s.layer, s.width)    # (the pads' mask openings, beside their clearances)
    # CUSTOM (polygon) pads are kept out of the rounded-rect arrays and get the
    # exact check_drc outline distance instead (the bbox model both manufactured
    # phantom grazes and mis-sized real ones). The away direction is from the
    # nearest point of the polygons' copper. It was from the pad's BOX, which is
    # centred on the pad's anchor: for a pad drawn off its anchor the box held
    # the grazing track itself, the direction came out of no length, the graze
    # read as an overlap and no shift was ever tried -- a 1.8 um graze shipped.
    if _custom:
        from check_drc import point_to_pad_distance as _p2pd, _nearest_point_on_polys
        for _cnid, _cpad in _custom:
            if _cnid == net_id:
                continue
            _exc = max(pad_asks(_cpad, s.layer, s.width) - clearance, 0.0)
            _ex = _cpad.size_x / 2.0
            _ey = _cpad.size_y / 2.0
            if (abs((sx.min() + sx.max()) / 2 - _cpad.global_x) >
                    R + _ex + (sx.max() - sx.min()) / 2 or
                    abs((sy.min() + sy.max()) / 2 - _cpad.global_y) >
                    R + _ey + (sy.max() - sy.min()) / 2):
                continue
            for _i in range(len(sx)):
                _d = _p2pd(float(sx[_i]), float(sy[_i]), _cpad) - _exc
                if best is None or (required - _d) > best[0]:
                    _qx, _qy = _nearest_point_on_polys(float(sx[_i]), float(sy[_i]),
                                                       _cpad.polygons)
                    consider(_d, _i, _qx, _qy)
    if cx.size:
        # Per-pad local/footprint clearance overrides (#326): widen the window
        # by the largest excess and subtract each pad's excess from its
        # distance ("effective distance"), so the shortfall ranking and the
        # computed shift honor the pad's own required clearance.
        Rp = R + max(0.0, float(plc.max()) - clearance,
                     0.0 if _openings is None else float(_openings.max()) - clearance) if plc.size else R
        near = ((cx + ex >= sx.min() - Rp) & (cx - ex <= sx.max() + Rp) &
                (cy + ey >= sy.min() - Rp) & (cy - ey <= sy.max() + Rp) &
                (nids != net_id))
        if near.any():
            fcx, fcy, fhx, fhy, fcr = cx[near], cy[near], hx[near], hy[near], cr[near]
            frc, frs = rc[near], rs[near]
            fexc = np.maximum(plc[near] - clearance, 0.0) + _excess(nids[near])  # +#436 class
            if config is not None:
                # #1630: a scoped rule or the pair rule replaces the class term
                # (a pad's own override still outranks both)
                fexc = _fold_scoped_pad_excess(config, pcb_data, net_id, s.layer, near,
                                               nids, plc, fexc, clearance)
                fexc = _fold_area_pad_excess(config, pcb_data, net_id, s.start_x, s.start_y,
                                             s.end_x, s.end_y, s.layer, near, plc, fexc,
                                             clearance)
                _cx = _coupled_excess(config, net_id, nids[near], 'pad', clearance, s.layer)
                fexc = _fold_scoped_excess(fexc, np.where(plc[near] > 0, np.nan, _cx))
            if _openings is not None:
                fexc = np.maximum(fexc, _openings[near] - clearance)
            # Work in each pad's LOCAL frame (query offsets rotated by R(-rot),
            # identity for axis-aligned pads) so tilted pads use their true
            # outline (#356). Closest point on the pad's rounded-rect boundary:
            # clamp to the inner (corner-radius-shrunk) rect, then step out by
            # the radius toward the sample point. Exact circle/oval for round
            # pads (#315), plain rect at fcr=0. qx/qy is the boundary point
            # (rotated back to board axes) -> correct "away" direction.
            ddx = sx[:, None] - fcx[None, :]
            ddy = sy[:, None] - fcy[None, :]
            plx = ddx * frc[None, :] + ddy * frs[None, :]
            ply = -ddx * frs[None, :] + ddy * frc[None, :]
            qlxi = np.clip(plx, -(fhx[None, :] - fcr[None, :]), fhx[None, :] - fcr[None, :])
            qlyi = np.clip(ply, -(fhy[None, :] - fcr[None, :]), fhy[None, :] - fcr[None, :])
            vx = plx - qlxi; vy = ply - qlyi
            vlen = np.hypot(vx, vy)
            safe = np.where(vlen > 1e-12, vlen, 1.0)
            qlx = qlxi + fcr[None, :] * vx / safe
            qly = qlyi + fcr[None, :] * vy / safe
            # Boundary point back to board axes: c + R(rot) . (qlx, qly)
            qx = fcx[None, :] + qlx * frc[None, :] - qly * frs[None, :]
            qy = fcy[None, :] + qlx * frs[None, :] + qly * frc[None, :]
            d = vlen - fcr[None, :] - fexc[None, :]
            i, j = np.unravel_index(int(np.argmin(d)), d.shape)
            consider(float(d[i, j]), i, qx[i, j], qy[i, j])

    fnid, fax, fay, fbx, fby, fhw = _foreign_seg_arrays(pcb_data, s.layer)
    if fnid.size:
        near = ((np.maximum(fax, fbx) + fhw >= sx.min() - R) &
                (np.minimum(fax, fbx) - fhw <= sx.max() + R) &
                (np.maximum(fay, fby) + fhw >= sy.min() - R) &
                (np.minimum(fay, fby) - fhw <= sy.max() + R) & (fnid != net_id))
        if near.any():
            ax, ay, bx, by, hw = fax[near], fay[near], fbx[near], fby[near], fhw[near]
            abx, aby = bx - ax, by - ay
            L2 = np.where(abx * abx + aby * aby > 0, abx * abx + aby * aby, 1.0)
            tt = np.clip(((sx[:, None] - ax[None, :]) * abx[None, :] +
                          (sy[:, None] - ay[None, :]) * aby[None, :]) / L2[None, :], 0.0, 1.0)
            qx = ax[None, :] + tt * abx[None, :]
            qy = ay[None, :] + tt * aby[None, :]
            d = np.hypot(sx[:, None] - qx, sy[:, None] - qy) - hw[None, :]
            d = d - _excess(fnid[near], 'track', 'track', _area_excess(
                config, pcb_data, net_id, x1, y1, x2, y2, s.layer, 'seg',
                (fnid, fax, fay, fbx, fby, fhw), near, clearance, 'track'))[None, :]  # #436
            i, j = np.unravel_index(int(np.argmin(d)), d.shape)
            consider(float(d[i, j]), i, qx[i, j], qy[i, j])

    vnid, vx, vy, vr = _foreign_via_arrays(pcb_data)
    if vx.size:
        near = ((np.abs(vx - (sx.min() + sx.max()) / 2) <= R + (sx.max() - sx.min()) / 2 + vr) &
                (np.abs(vy - (sy.min() + sy.max()) / 2) <= R + (sy.max() - sy.min()) / 2 + vr) &
                (vnid != net_id))
        if near.any():
            fcx, fcy, fr = vx[near], vy[near], vr[near]
            d = np.hypot(sx[:, None] - fcx[None, :], sy[:, None] - fcy[None, :]) - fr[None, :]
            _vex = _excess(vnid[near], 'via', 'layer', _area_excess(
                config, pcb_data, net_id, x1, y1, x2, y2, s.layer, 'via',
                (vnid, vx, vy, vr), near, clearance, 'via'))  # #436
            # #1853: the via's hole at the rule binding it
            _vex = _raise_excess(_vex, _hole_via_excess(
                config, pcb_data, near, clearance, s.layer))
            d = d - _vex[None, :]
            i, j = np.unravel_index(int(np.argmin(d)), d.shape)
            consider(float(d[i, j]), i, fcx[j], fcy[j])

    hnid, hax, hay, hbx, hby, hr, hlc = _hcaps
    if hnid.size:
        near = ((np.maximum(hax, hbx) + hr >= sx.min() - R) &
                (np.minimum(hax, hbx) - hr <= sx.max() + R) &
                (np.maximum(hay, hby) + hr >= sy.min() - R) &
                (np.minimum(hay, hby) - hr <= sy.max() + R) & (hnid != net_id))
        if near.any():
            ax, ay, bx, by, rr = hax[near], hay[near], hbx[near], hby[near], hr[near]
            # #760 per-hole override excess over the flat floor (see hole_floor)
            hex_ = np.maximum(0.0, hlc[near] - hole_floor)
            abx, aby = bx - ax, by - ay
            L2 = np.where(abx * abx + aby * aby > 0, abx * abx + aby * aby, 1.0)
            tt = np.clip(((sx[:, None] - ax[None, :]) * abx[None, :] +
                          (sy[:, None] - ay[None, :]) * aby[None, :]) / L2[None, :], 0.0, 1.0)
            qx = ax[None, :] + tt * abx[None, :]
            qy = ay[None, :] + tt * aby[None, :]
            # Edge distance = axis distance - hole radius; direction points away
            # from the axis point (== away from the hole edge).
            d = np.hypot(sx[:, None] - qx, sy[:, None] - qy) - rr[None, :]
            d = d - hex_[None, :]  # #760 per-hole local_clearance excess
            i, j = np.unravel_index(int(np.argmin(d)), d.shape)
            consider(float(d[i, j]), i, qx[i, j], qy[i, j], hole_required)

    # #1853: the holes of other nets' pads at the rules binding them
    if getattr(config, 'hole_rules', None) is not None:
        from single_ended_routing import _pad_hole_rows
        rows = _pad_hole_rows(pcb_data, config.hole_rules, s.layer, 'track')
        hnid, hax, hay, hbx, hby, hr, far = rows
        reach = hr + far + s.width
        near = ((hnid != net_id) & (np.maximum(hax, hbx) + reach >= sx.min()) & (np.minimum(hax, hbx) - reach <= sx.max()) &
                (np.maximum(hay, hby) + reach >= sy.min()) & (np.minimum(hay, hby) - reach <= sy.max()))
        for _nid, ax, ay, bx, by, rr, need in rows[:, near].T:
            abx, aby = bx - ax, by - ay
            tt = np.clip(((sx - ax) * abx + (sy - ay) * aby) / (abx * abx + aby * aby or 1.0), 0.0, 1.0)
            qx, qy = ax + tt * abx, ay + tt * aby
            d = np.hypot(sx - qx, sy - qy) - rr
            i = int(np.argmin(d))
            consider(float(d[i]), i, qx[i], qy[i], need + s.width / 2.0)

    if best is None or best[0] <= 1e-4:
        return None
    shortfall, t, qx, qy = best
    px, py = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
    norm = math.hypot(px - qx, py - qy)
    if norm < 1e-6:
        return None  # centreline inside the offender: an overlap, not a graze
    return (shortfall, t, (px - qx) / norm, (py - qy) / norm)


def _rules_by_place(config):
    """Has the board rules that bind copper by where it stands: a rule area's
    clearance (#1843) or a distance from holes (#1853)"""
    return getattr(config, 'area_clearance', None) is not None or getattr(config, 'hole_rules', None) is not None


def _trusted_foreign_seg_cache(fn):
    """Run a graze pass with the foreign-segment cache TRUSTED (see _foreign_seg_arrays): the pass edits
    copper only by splicing pcb_data.segments (a new list) or moving a via in place, and drops
    _foreign_seg_arr_cache after every such edit, so the per-query O(segments) digest only re-proves a cache
    that cannot be stale (on a dense board grazes() and copper_flagged() spent most of their time on that
    digest). The flag and the cache are reset on every exit path."""
    import functools

    @functools.wraps(fn)
    def run(results, pcb_data, *args, **kwargs):
        prev = getattr(pcb_data, '_foreign_seg_arr_trust', False)
        pcb_data._foreign_seg_arr_cache = None
        pcb_data._foreign_seg_arr_trust = True
        try:
            return fn(results, pcb_data, *args, **kwargs)
        finally:
            pcb_data._foreign_seg_arr_trust = prev
            pcb_data._foreign_seg_arr_cache = None
    return run


def _shifted_end(seg, start, end, to, step):
    """The ways SEG runs once the end it has at a vertex (START, END: which of the two, or both) stands at TO, each a
    list of segments: as it is where it is no longer than STEP or runs at a multiple of 45 degrees still, else in two
    pieces that do, the short one at the end that stays first."""
    a = to if start else (seg.start_x, seg.start_y)
    b = to if end else (seg.end_x, seg.end_y)
    ways = [[a, b]]
    if math.dist(a, b) > step:
        ways = sorted(eight_ways.ways(a, b), key=lambda w: math.dist(*(w[-2:] if start else w[:2])))
    return [[Segment(start_x=u[0], start_y=u[1], end_x=v[0], end_y=v[1], width=seg.width, layer=seg.layer, net_id=seg.net_id)
             for u, v in zip(w, w[1:])] for w in ways]


@_trusted_foreign_seg_cache
def nudge_grazing_microshift(results, pcb_data: PCBData, scope_net_ids=None,
                             clearance: float = 0.1,
                             max_shift: float = 0.025,
                             keep_input_copper: bool = False,
                             net_clearances=None,
                             board_edge_clearance: float = 0.0,
                             config=None,
                             unresolved_net_ids=None
                             ) -> Tuple[int, int, List[Segment], List[Segment]]:
    """Micro-shift copper that still grazes after prune / re-bend / neck (#276).

    Complements nudge_grazing_octolinear, which keeps a jog's anchor endpoints
    FIXED -- useless when the closest approach IS an anchor (a terminal joint
    vertex 8-16um inside the required clearance, e.g. ottercast C58.1) or when
    the only fix is a tiny sideways bow mid-segment (butterstick CATG vs a
    foreign via). Two moves, each by the measured shortfall plus a hair -- the
    minimum copper displacement that restores clearance:

      * VERTEX shift (closest approach at/near an endpoint): move that endpoint
        -- and every same-net same-layer segment sharing the exact vertex --
        directly away from the offender. Terminal joints have slack: their
        endpoint sits inside an adjoining stub's copper body, so a tiny slide
        keeps the copper-overlap join; the connectivity gate proves it. A
        vertex carrying a via never moves (layer-stack alignment), nor one
        whose cap lies wholly inside another same-net track (#1548): that
        track's copper still grazes there, so the slide clears nothing and
        only takes a soft joint out of close_soft_joints' in-flank reach.
      * BOW (closest approach mid-segment): split at the approach and offset a
        short middle section perpendicular, away from the offender.

    Neither leaves a track longer than a grid step at an angle of its own: a
    track whose end moves goes over at 45 degrees at its other end, or at this
    one, and runs parallel to its old line; so does a bow's middle section.

    Every candidate is verified to clear ALL foreign copper (pad/track/via)
    and the board edge at its own width, and to not worsen the net's
    connectivity, before it replaces the original geometry -- the pass can only
    remove a graze, never introduce one or disconnect a net. Nor may it add a
    soft joint check_drc counts: sliding an end away from another free end it
    all but met turns a coincident joint into a SEGMENT-ENDPOINT-GAP, and the
    bridge's clearance gate then refuses the repair through the graze the
    neighbour still has. A graze that no candidate clears is left for the DRC
    report.

    ``max_shift`` HARD-caps how much may be missing for any copper to move (callers
    pass half the routing grid step, which is what a track ends short by on a pin
    midway between two lines of the grid; one no wider than that pin): this pass is strictly a
    micrometre-scale touch-up, so a graze needing more than that is genuinely
    mis-routed and must stay visible in the DRC report rather than be papered
    over with a wild move.

    Returns (segments_changed, nets_changed, original_segments_to_remove,
    added_segments) -- same contract as nudge_grazing_octolinear.

    #617: `config` is optional; it feeds `resolve_hole_clearance`'s explicit
    `config.hole_clearance` override (the board's declared min_hole_clearance
    is read off `pcb_data.source_path` either way), and the scoped .kicad_dru
    rules and the rules binding a diff pair's P against its N (#1561, #1630),
    which the graze test, the offender and the acceptance gate all read: a
    pair the router built at its rule's gap is not a graze.

    `unresolved_net_ids`, a set when given, collects the nets left with a graze
    no candidate cleared, so a later pass that moved their neighbours can retry
    them (#1688)."""
    from collections import defaultdict
    from check_connected import check_net_connectivity
    from connectivity import COINCIDENCE_TOL
    from single_ended_routing import (_seg_foreign_pad_dist, _seg_foreign_seg_dist,
                                      _seg_foreign_via_dist, _seg_foreign_hole_dist)
    from routing_defaults import NPTH_TO_TRACK_CLEARANCE
    from obstacle_map import resolve_hole_clearance

    # NPTH (no-copper) drill holes are graded at the higher NPTH-to-track floor,
    # and the copper distance terms don't see them (issue #308, urti GND vs J3).
    # #617: raised to the board's own min_hole_clearance when it declares one
    # above that floor. This pass MOVES copper by the measured shortfall, so
    # raising the floor both makes it SEE a declared-band graze it used to miss
    # and stops it "fixing" other copper INTO that band. Raise-only.
    #
    # DELIBERATE TRADE the raised floor makes: the same term sits in the
    # candidate-acceptance clears() below, so on a DECLARING board a copper-
    # graze repair whose only escape direction points at a hole is REFUSED
    # outright when every candidate would land inside the declared band --
    # the graze stays. That is the right side of the trade (check_drc grades
    # the declared band as a real violation since #616, so "fixing" the graze
    # would manufacture a counted DRC hit), but it is a trade, not a free
    # win: on a silent board the same repair proceeds.
    # tests/test_617_pcb_modification_hole_clearance.py pins both arms.
    #
    # #760: `npth_clr` is the board-wide floor; the hole PAD's own
    # local_clearance is per-hole, so it is folded into the DISTANCE by passing
    # `base_clearance=npth_clr` to _seg_foreign_hole_dist (excess over the floor
    # is subtracted, #436 style) rather than into this scalar -- otherwise ONE
    # overriding hole would raise the floor for every hole on the board. The
    # same term goes to the fast pre-filter below AND to the candidate-
    # acceptance clears(); splitting them would be worse than leaving both flat,
    # since a graze the pre-filter cannot see is never offered a repair.
    # This inherits #617's trade in full: on a board declaring an override, a
    # repair whose only escape points at that hole is now REFUSED rather than
    # made, which is the right side of the trade (check_drc counts the declared
    # band) but is a trade. Corpus scope: ulx3s AUDIO1 only (2 pads, 0.400 over
    # the 0.20 floor); the other 35 NPTH pads on the 22 tracked boards carry no
    # binding override, so this is numerically inert on all of them.
    #
    # The IDENTICAL clears() block in nudge_grazing_octolinear (~:3687) is one
    # of the sites #617 left flat and stays flat -- match by function, not text.
    npth_clr = max(clearance, NPTH_TO_TRACK_CLEARANCE,
                   resolve_hole_clearance(pcb_data, config))

    def eff_clr(nid):
        # #436: the moving net's own clearance floor = max(global, its netclass).
        # Foreign-net class EXCESS above this is folded in by the distance
        # functions / _seg_worst_offender when net_clearances is passed.
        if not net_clearances:
            return clearance
        return max(clearance, net_clearances.get(nid, clearance))

    routed_seg_result = {}
    for r in results:
        for s in r.get('new_segments') or []:
            routed_seg_result[id(s)] = r

    from check_drc import (board_edge_geometry, _point_on_board, _segment_to_rings_distance,
                           npth_slot_capsules, segment_to_npth_slots_distance)
    edge_rings, edge_outer, edge_cutouts = board_edge_geometry(pcb_data.board_info)
    board_bounds = pcb_data.board_info.board_bounds
    _edge_clr = max(clearance, board_edge_clearance)  # #438 honor board edge rule
    # An NPTH SLOT is milled board edge, not a drill (#448): KiCad grades copper
    # against a slot wall at copper_edge_clearance, ABOVE the NPTH-to-track floor
    # the hole term applies, and Edge.Cuts rings do not contain these. Geometry
    # and distance both come from check_drc so a copper-moving pass and the
    # checker cannot disagree about what counts as an edge (sofle_pico SW25).
    _slot_caps = npth_slot_capsules(pcb_data)

    def edge_clears(x1, y1, x2, y2, w):
        required = _edge_clr + w / 2.0 - 1e-4
        if segment_to_npth_slots_distance(_slot_caps, x1, y1, x2, y2) < required:
            return False
        if edge_rings:
            if not _point_on_board(x1, y1, edge_outer, edge_cutouts) or \
               not _point_on_board(x2, y2, edge_outer, edge_cutouts):
                return False
            return _segment_to_rings_distance(x1, y1, x2, y2, edge_rings) >= required
        if board_bounds:
            min_x, min_y, max_x, max_y = board_bounds
            return all(min(x - min_x, max_x - x, y - min_y, max_y - y) >= required
                       for x, y in ((x1, y1), (x2, y2)))
        return True

    def clears(x1, y1, x2, y2, layer, net_id, w):
        eff = eff_clr(net_id)  # #436 own-net floor; foreign class excess folded in
        # `config`: the class/type-scoped .kicad_dru rules (#1491, #1561, #1630) the router held
        # every copper distance >= need: cheapest test first, stop at the first failure; the pad and segment
        # helpers sweep only the copper that can decide it (decision bit-identical)
        need = eff + w / 2.0 - 1e-4
        if (_seg_foreign_via_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                  net_clearances=net_clearances, base_clearance=eff, config=config) < need or
                _seg_foreign_pad_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                      base_clearance=eff, net_clearances=net_clearances, config=config, need=need) < need or
                _seg_foreign_seg_dist(pcb_data, net_id, x1, y1, x2, y2, layer,
                                      net_clearances=net_clearances, base_clearance=eff, config=config, need=need) < need):
            return False
        hd = _seg_foreign_hole_dist(pcb_data, net_id, x1, y1, x2, y2,
                                    base_clearance=npth_clr)  # #760
        return (hd >= npth_clr + w / 2.0 - 1e-4 and
                edge_clears(x1, y1, x2, y2, w))

    def vk(x, y):
        return (round(x, 3), round(y, 3))

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected')) or
                len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or
                (after.get('num_components') or 1) > (before.get('num_components') or 1))

    zones_by_net = defaultdict(list)
    for z in (getattr(pcb_data, 'zones', []) or []):
        zones_by_net[z.net_id].append(z)
    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            segs_by_net[s.net_id].append(s)

    MARGIN = 0.004   # displacement beyond the exact shortfall
    step = getattr(config, 'grid_step', None) or 2.0 * max_shift
    removed_ids = set()
    original_to_remove = []
    added_segments = []
    added_ids = set()  # segments THIS pass created (a later round may replace one)
    nets_changed = 0

    def grazes(s):
        # Cheap 0.02-sampled prefilter (incl. foreign TRACKS -- cynthion's
        # offender is a track); the precise 0.005-sampled offender scan runs
        # only on the handful that fail this.
        eff = eff_clr(s.net_id)  # #436 own floor; foreign class excess folded in
        thr = eff + s.width / 2.0 - 1e-4
        # `config`: the class/type-scoped .kicad_dru rules (#1491, #1561, #1630) the router held
        # any copper distance < thr, cheapest first; pad and seg sweep only what can decide it (need=thr,
        # decision bit-identical)
        if (_seg_foreign_via_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                  s.end_x, s.end_y, s.layer,
                                  net_clearances=net_clearances, base_clearance=eff, config=config) < thr or
                _seg_foreign_pad_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                      s.end_x, s.end_y, s.layer,
                                      base_clearance=eff, config=config, need=thr) < thr or
                _seg_foreign_seg_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                      s.end_x, s.end_y, s.layer,
                                      net_clearances=net_clearances, base_clearance=eff, config=config, need=thr) < thr):
            return True
        # NPTH-hole graze uses the higher NPTH-to-track floor (issue #308),
        # with each hole's own override folded into the distance (#760).
        hole_thr = npth_clr + s.width / 2.0 - 1e-4
        return _seg_foreign_hole_dist(pcb_data, s.net_id, s.start_x, s.start_y,
                                      s.end_x, s.end_y,
                                      base_clearance=npth_clr) < hole_thr

    MAX_ROUNDS = 3   # a fixed worst offender can expose the second-worst

    for net_id, net_segs in ticking(segs_by_net.items()):
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_vias = vias_by_net.get(net_id, [])
        net_zones = zones_by_net.get(net_id, [])
        via_keys = {vk(v.x, v.y) for v in net_vias}
        before = None
        net_changed = False

        # Rounds re-scan the net's own moved copper (fixing the worst offender
        # can expose the second-worst on the same segment); foreign copper is
        # static during the pass.
        for _round in range(MAX_ROUNDS):
            grazing = [s for s in net_segs
                       if (not keep_input_copper or id(s) in routed_seg_result
                           or id(s) in added_ids)
                       and not _locked(s)   # #1261
                       # copper graphics are immutable input art (#337), as the
                       # cycle prune and the collinear merge hold them; art
                       # drawn at a tight gap reads as grazing everywhere, and
                       # searching a shift for each segment of it moved none
                       and not getattr(s, 'graphic', False)
                       and grazes(s)]
            offenders = [(s, _seg_worst_offender(pcb_data, net_id, s, eff_clr(net_id),
                                                 net_clearances=net_clearances,
                                                 config=config))
                         for s in grazing]
            offenders = [(s, o) for s, o in offenders if o is not None]
            if not offenders:
                break
            if before is None:
                before = check_net_connectivity(net_id, net_segs, net_vias,
                                                net_pads, net_zones,
                                                pcb_data=pcb_data)
                soft_before = len(_soft_joint_pairs(net_segs, net_vias, net_pads,
                                                    COINCIDENCE_TOL))
            round_changed = False

            for s, (shortfall, t, awx, awy) in offenders:
                if s not in net_segs:
                    continue  # replaced while fixing an earlier graze
                seg_len = math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
                required = clearance + s.width / 2.0
                candidates = []  # (old_segs, new_segs)

                def vertex_candidates(px, py):
                    if vk(px, py) in via_keys:
                        return  # never slide a via off its layer stack
                    incident = [g for g in net_segs
                                if vk(g.start_x, g.start_y) == vk(px, py)
                                or vk(g.end_x, g.end_y) == vk(px, py)]
                    if any(g.layer != s.layer for g in incident):
                        return  # cross-layer joint without a recorded via: leave it
                    if any(_locked(g) for g in incident) or (keep_input_copper and any(
                            id(g) not in routed_seg_result and id(g) not in added_ids
                            for g in incident)):
                        return  # a vertex move rewrites every incident segment;
                                # read-only input copper (and KiCad-locked
                                # copper, #1261) pins this joint in place
                    # #1548: a vertex whose cap lies wholly inside ANOTHER
                    # same-net track on the layer (a route landing mid-span on
                    # a stub) sits in that track's copper, which grazes the
                    # offender at least as closely -- so sliding this end
                    # alone clears nothing. What it does do is take the
                    # end off the track's centreline: when the end is a soft
                    # joint with the track's free end, close_soft_joints'
                    # in-flank bridge no longer applies and its clearance
                    # gate refuses the bridge through this same graze, so the
                    # joint ships as a SEGMENT-ENDPOINT-GAP.
                    r_end = max(g.width for g in incident) / 2.0
                    _inc = {id(g) for g in incident}
                    for g in net_segs:
                        if (id(g) not in _inc and g.layer == s.layer
                                and not getattr(g, 'graphic', False)
                                and _pt_seg_dist(px, py, g.start_x, g.start_y,
                                                 g.end_x, g.end_y)
                                <= g.width / 2.0 - r_end + 1e-4):
                            return
                    # (an end on a pin midway between two grid lines lacks just max_shift. Where the track is wider than its
                    # pin it is narrowed to the pin's width instead, by the pass after this one)
                    far = max_shift + (MARGIN if any(
                        min(p.size_x, p.size_y) >= s.width - 1e-6 and abs(px - p.global_x) <= p.size_x / 2 and abs(py - p.global_y) <= p.size_y / 2
                        for p in pcb_data.pads_by_net.get(net_id, ()) if not p.rect_rotation) else 0.0)
                    for m in (1.0, 1.8, 3.0):
                        d = (shortfall + MARGIN) * m
                        if d > far:
                            continue
                        to = round(px + awx * d, 4), round(py + awy * d, 4)
                        ways = [_shifted_end(g, vk(g.start_x, g.start_y) == vk(px, py),
                                             vk(g.end_x, g.end_y) == vk(px, py), to, step) for g in incident]
                        for new in itertools.product(*ways):
                            candidates.append((incident, [g for way in new for g in way]))

                def bow_candidates():
                    # Clamp the bow inside the segment: a graze near one end
                    # (butterstick's t=0.15 next to its launch via) still gets
                    # a bow when the near vertex can't move.
                    if seg_len < 1e-6 or not (0.02 < t < 0.98):
                        return
                    dxu = (s.end_x - s.start_x) / seg_len
                    dyu = (s.end_y - s.start_y) / seg_len
                    cxp = s.start_x + (s.end_x - s.start_x) * t
                    cyp = s.start_y + (s.end_y - s.start_y) * t
                    side = math.copysign(1.0, awy * dxu - awx * dyu)
                    for m in (1.0, 1.8, 3.0):
                        h = (shortfall + MARGIN) * m
                        if h > max_shift:
                            continue
                        # (over to its line and back at 45 degrees to the track)
                        half = min(max(required, 0.15), t * seg_len - h, (1.0 - t) * seg_len - h)
                        if half < 0.02:
                            continue
                        pts = [(s.start_x, s.start_y),
                               *((round(cxp + dxu * al - dyu * side * off, 4), round(cyp + dyu * al + dxu * side * off, 4))
                                 for al, off in ((-half - h, 0.0), (-half, h), (half, h), (half + h, 0.0))),
                               (s.end_x, s.end_y)]
                        new = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                                       width=s.width, layer=s.layer, net_id=net_id)
                               for a, b in zip(pts, pts[1:]) if a != b]
                        candidates.append(([s], new))

                # Preference: slide the endpoint nearest the approach, then a
                # bow, then the far endpoint (a short segment may rotate a hair).
                near_v = (s.start_x, s.start_y) if t <= 0.5 else (s.end_x, s.end_y)
                far_v = (s.end_x, s.end_y) if t <= 0.5 else (s.start_x, s.start_y)
                if t <= 0.3 or t >= 0.7:
                    vertex_candidates(*near_v)
                    bow_candidates()
                else:
                    bow_candidates()
                    vertex_candidates(*near_v)
                if seg_len <= 2 * required:
                    vertex_candidates(*far_v)

                for old, new in candidates:
                    if not all(clears(g.start_x, g.start_y, g.end_x, g.end_y,
                                      g.layer, net_id, g.width) for g in new):
                        continue
                    trial = [g for g in net_segs if g not in old] + new
                    if len(_soft_joint_pairs(trial, net_vias, net_pads,
                                             COINCIDENCE_TOL)) > soft_before:
                        continue
                    if worse(before, check_net_connectivity(net_id, trial, net_vias,
                                                            net_pads, net_zones,
                                                            pcb_data=pcb_data)):
                        continue
                    res = None
                    for g in old:
                        if id(g) in added_ids:
                            # a segment this pass created in an earlier round:
                            # drop it entirely (strip from its res list below,
                            # never splice it into pcb_data)
                            removed_ids.add(id(g))
                            added_ids.discard(id(g))
                            # by IDENTITY, not value (#508 finding 18):
                            # Segment is a plain dataclass, so list.remove()
                            # matches the first VALUE-equal element -- a
                            # look-alike same-net segment from another round
                            # could be removed while g stayed live.
                            added_segments[:] = [x for x in added_segments
                                                 if x is not g]
                        elif id(g) in routed_seg_result:
                            removed_ids.add(id(g))
                            res = res or routed_seg_result[id(g)]
                        else:
                            original_to_remove.append(g)
                    if res is None:
                        res = {'new_segments': [], 'new_vias': []}
                        results.append(res)
                    res['new_segments'] = list(res.get('new_segments') or []) + new
                    added_segments.extend(new)
                    added_ids.update(id(g) for g in new)
                    # #508 finding 5 (microshift twin of the octolinear fix):
                    # splice pcb_data per commit -- later nets' clears() reads
                    # foreign copper from pcb_data, and a deferred splice let
                    # two nets shift into the same pocket.
                    _old_ids = {id(g) for g in old}
                    pcb_data.segments = [g for g in pcb_data.segments
                                         if id(g) not in _old_ids] + new
                    if hasattr(pcb_data, '_foreign_seg_arr_cache'):
                        pcb_data._foreign_seg_arr_cache = None
                    net_segs = trial
                    net_changed = True
                    round_changed = True
                    break

            if not round_changed:
                if unresolved_net_ids is not None:
                    unresolved_net_ids.add(net_id)
                break
        if net_changed:
            nets_changed += 1

    if removed_ids:
        for r in results:
            segs = r.get('new_segments')
            if segs:
                r['new_segments'] = [s for s in segs if id(s) not in removed_ids]
    # pcb_data was spliced per commit above (#508 finding 5); final cache
    # flush only.
    if hasattr(pcb_data, '_foreign_seg_arr_cache'):
        pcb_data._foreign_seg_arr_cache = None

    return (len(removed_ids) + len(original_to_remove) + len(added_segments),
            nets_changed, original_to_remove, added_segments)


@_trusted_foreign_seg_cache
def nudge_grazing_vias(results, pcb_data: PCBData, scope_net_ids=None,
                       clearance: float = 0.1, hole_to_hole: float = 0.20,
                       max_shift: float = 0.025,
                       allowed_via_ids=None,
                       net_clearances=None,
                       board_edge_clearance: float = 0.0,
                       # #581: > 0 -> a nudge candidate must also keep this
                       # edge-to-edge clearance from SAME-net SMD pads (the
                       # sub-grid move must not trade a foreign graze for a
                       # same-net pad one).
                       same_net_pad_clearance: float = -1.0,
                       config=None) -> Tuple[int, int, List[Tuple]]:
    """Sub-grid nudge for a VIA that grazes foreign copper or a drill (#280).

    Two vias snapped to the routing grid can land a few µm inside clearance
    (usb_sniffer: a GND plane-stitch via 7µm short of a signal via). Tracks
    have the microshift pass; vias had nothing -- the microshift deliberately
    never moves a via vertex. This pass moves the VIA ALONE (no segment is
    touched) by the measured shortfall plus a hair, away from the worst
    offender: the attached track ends stay buried deep inside the via body
    (the move is far below the via radius), so KiCad's copper-overlap
    connectivity is untouched, and check_net_connectivity joins a segment end
    to a via within via_size/4 -- exactly the move cap.

    Guardrails (why this is safe where the removed in-routing nudge_grazes was
    not, #147/#70/#130):
      * post-route and via-only -- nothing is ripped, re-routed, or dragged;
      * the move is hard-capped at min(``max_shift``, via_size/4) (callers
        pass grid_step/2): a via needing more is genuinely mis-placed and
        stays visible in DRC;
      * a candidate is committed only when the via clears EVERY foreign
        object at its new spot (segment/via/pad body, drill hole-to-hole
        incl. same-net, via COPPER to an unplated NPTH hole at the pad's
        clearance (#441), and the board edge) -- strictly fewer grazes, never
        a new one;
      * connectivity is re-checked per net and the move reverted if worse.

    Only vias CREATED BY THIS RUN may move: the writers re-emit this run's
    new vias but keep the input file's text for pre-existing ones, so moving
    an input via would silently revert in the output. Candidates come from
    ``results[*]['new_vias']`` (or ``allowed_via_ids``, a set of id(via), for
    the plane wrapper whose results list is empty).

    Returns (vias_moved, nets_changed, moves) with moves =
    [(net_id, old_x, old_y, new_x, new_y)] so plane-script callers can mirror
    the new position into their via write-list dicts.
    """
    from collections import defaultdict
    from check_connected import check_net_connectivity
    from single_ended_routing import (_seg_foreign_pad_dist, _seg_foreign_seg_dist,
                                      _seg_foreign_via_dist)
    from check_drc import (board_edge_geometry, _point_on_board,
                           _point_to_rings_distance)
    from geometry_utils import point_to_segment_distance

    board_info = getattr(pcb_data, 'board_info', None)
    copper_layers = list(getattr(board_info, 'copper_layers', None) or
                         ['F.Cu', 'B.Cu'])
    edge_rings, edge_outer, edge_cutouts = board_edge_geometry(board_info)
    board_bounds = getattr(board_info, 'board_bounds', None)
    MARGIN = 0.002
    WINDOW = 2.0     # local object window around a flagged via (mm)
    _edge_clr = max(clearance, board_edge_clearance)  # #438 honor board edge rule

    def eff_clr(nid):
        # #436: moving net's own floor = max(global, its netclass).
        if not net_clearances:
            return clearance
        return max(clearance, net_clearances.get(nid, clearance))

    _scoped = getattr(config, 'scoped_clearance', None) if config is not None else None

    def pair_clr(own, foreign_nid, own_nid=None, ftype=None, pad_type=None,
                 layers=None):
        # #436: KiCad's pairwise requirement max(own floor, foreign class).
        v = own if not net_clearances else max(own, net_clearances.get(foreign_nid, clearance))
        if _scoped is not None and own_nid is not None:
            # #1491/#1561: a class/type-scoped .kicad_dru rule binding the
            # moving via against this item replaces the class value
            got = _scoped.sc.pair_value(own_nid, 'via', foreign_nid, ftype, None, pad_type)
            if got is not None:
                v = max(got[0], _scoped.fab_floor)
            # #1897: a scoped rule with a (layer ...) clause binds the pair on
            # the layers it names where the two items meet (`layers`: the
            # track's layer or the pad's copper; None for another via, which
            # meets this one on every layer). The later rule in the file
            # stands on each layer; the largest of it and the value so far is
            # held, which only ever keeps the via further off.
            _ll = _scoped.layered_layers
            for _l in (_ll if layers is None else [l for l in layers if l in _ll]):
                g2 = _scoped.sc.layer_pair_value(own_nid, 'via', foreign_nid, ftype,
                                                 None, pad_type, _l)
                if g2 is not None and (got is None or g2[2] > got[2]):
                    v = max(v, g2[0], _scoped.fab_floor)
            asked = _scoped.sc.open_vias if ftype in ('track', 'via') else None
            if asked is not None and (layers is None or any(_l in asked.layers for _l in layers)):
                v = max(v, asked.via if ftype == 'via' else asked.track)
        return v

    def _pad_layers1897(p):
        # the copper layers of a pad among those a layered scoped rule names
        if _scoped is None:
            return ()
        pl = list(getattr(p, 'layers', None) or ())
        if any(l in ('*.Cu', 'F&B.Cu') for l in pl):
            return tuple(l for l in _scoped.layered_layers
                         if '*.Cu' in pl or l in ('F.Cu', 'B.Cu'))
        return tuple(l for l in pl if l in _scoped.layered_layers)

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected')) or
                len(after.get('disconnected_pads') or []) > len(before.get('disconnected_pads') or []) or
                (after.get('num_components') or 1) > (before.get('num_components') or 1))

    # Every drill hole on the board (vias + through-hole pads, ANY net --
    # hole-to-hole is a fab rule, not an electrical one).
    import numpy as _np
    from kicad_parser import pad_drill_circles
    hole_list = [(id(v), v.x, v.y, (getattr(v, 'drill', 0) or 0) / 2.0)
                 for v in pcb_data.vias if (getattr(v, 'drill', 0) or 0) > 0]
    for fp in pcb_data.footprints.values():
        for p in fp.pads:
            # Offset-hole / slot-aware circles (#370 B7): a pad's drill can
            # sit away from the copper centre (castellated pads) or be a
            # milled slot; check_drc measures the real capsule, so validating
            # against (global_x, global_y, drill/2) judged vias against the
            # wrong hole. Round centred drills yield the same single circle
            # as before. (Duplicate id keys for a slot's circles are fine:
            # hole_idx only ever excludes the moving VIA itself.)
            if (p.drill or 0) > 0:
                for hx, hy, hd in pad_drill_circles(p):
                    hole_list.append((id(p), hx, hy, hd / 2.0))
    hole_idx = {hid: i for i, (hid, _, _, _) in enumerate(hole_list)}
    hole_x = _np.asarray([h[1] for h in hole_list], dtype=float)
    hole_y = _np.asarray([h[2] for h in hole_list], dtype=float)
    hole_r = _np.asarray([h[3] for h in hole_list], dtype=float)

    # Unplated (NPTH) pad holes carry a COPPER-to-hole clearance (KiCad's
    # hole_clearance rule): a via's COPPER -- not just its drill -- must clear an
    # unplated hole edge by the pad's clearance. A plated pad's copper already
    # enforces this through near_pads, but an np_thru_hole pad has NO copper, so
    # gather_near skips it and the drill-to-drill hole_to_hole check (a looser floor)
    # is all that would otherwise apply. Model it here (#441 ghoul: a GND via sat
    # 6.5um inside SW13's mounting-hole 0.30 local_clearance -- clear on the 0.20
    # hole-to-hole rule, so the nudge never saw the graze). Pairwise clearance is
    # max(via floor, pad local_clearance).
    npth_holes = []
    for fp in pcb_data.footprints.values():
        for p in fp.pads:
            if getattr(p, 'pad_type', '') != 'np_thru_hole' or (p.drill or 0) <= 0:
                continue
            pc = getattr(p, 'local_clearance', 0.0) or 0.0
            for hx, hy, hd in pad_drill_circles(p):
                npth_holes.append((hx, hy, hd / 2.0, pc))
    npth_x = _np.asarray([h[0] for h in npth_holes], dtype=float)
    npth_y = _np.asarray([h[1] for h in npth_holes], dtype=float)
    npth_r = _np.asarray([h[2] for h in npth_holes], dtype=float)
    npth_c = _np.asarray([h[3] for h in npth_holes], dtype=float)

    vias_by_net = defaultdict(list)
    for v in pcb_data.vias:
        vias_by_net[v.net_id].append(v)
    segs_by_net = defaultdict(list)
    for s in pcb_data.segments:
        segs_by_net[s.net_id].append(s)
    zones_by_net = defaultdict(list)
    for z in (getattr(pcb_data, 'zones', []) or []):
        zones_by_net[z.net_id].append(z)

    # #1843: a rule area binds a via against the copper of each layer the
    # area is drawn on (only the area rules are read from `config` here)
    _area = getattr(config, 'area_clearance', None) if config is not None else None
    _area_cfg = config if _area is not None else None

    def copper_flagged(v):
        """Cheap numpy prefilter: via body sub-clearance to any foreign copper."""
        eff = eff_clr(v.net_id)
        thr = eff + v.size / 2.0 - 1e-4
        for lyr in (copper_layers if _area is not None else copper_layers[:1]):
            if _seg_foreign_via_dist(pcb_data, v.net_id, v.x, v.y, v.x, v.y,
                                     lyr, base_clearance=eff,
                                     net_clearances=net_clearances,
                                     config=_area_cfg, own_type='via') < thr:
                return True
        for lyr in copper_layers:
            if _seg_foreign_seg_dist(pcb_data, v.net_id, v.x, v.y, v.x, v.y,
                                     lyr, base_clearance=eff,
                                     net_clearances=net_clearances,
                                     config=_area_cfg, own_type='via') < thr:
                return True
            if _seg_foreign_pad_dist(pcb_data, v.net_id, v.x, v.y, v.x, v.y,
                                     lyr, base_clearance=eff,
                                     net_clearances=net_clearances,
                                     config=_area_cfg, own_type='via') < thr:
                return True
        return False

    def _area_need(need, x, y, kind, obj):
        """#1843: `need` (the pair's clearance) where no rule area binds
        the via at (x, y) or `obj`, else the area's value -- per layer, the
        largest over the layers the pair meets on."""
        if _area is None:
            return need
        if kind == 'track':
            lays = [obj.layer]
        elif kind == 'via':
            lays = list(copper_layers)
        else:
            from net_queries import expand_pad_layers
            lays = [l for l in expand_pad_layers(obj.layers, list(copper_layers))]
        got = None
        for L in lays:
            own_i = _area.own_index(x, y, x, y, L)
            if kind == 'track':
                row = _area.item_index(obj.start_x, obj.start_y, obj.end_x, obj.end_y,
                                       obj.width / 2.0, L)
            elif kind == 'via':
                row = _area.item_index(obj.x, obj.y, obj.x, obj.y, obj.size / 2.0, L)
            else:
                row = _area.pad_index(obj, L)
            if max(own_i, row) < 0:
                continue
            v_ = _area.pair_value(own_i, row, need, L)
            got = v_ if got is None else max(got, v_)
        return need if got is None else got

    def hole_flagged(v):
        vd = (getattr(v, 'drill', 0) or 0) / 2.0
        if vd <= 0 or hole_x.size == 0:
            return False
        d = _np.hypot(hole_x - v.x, hole_y - v.y)
        mask = d < vd + hole_r + hole_to_hole - 1e-4
        i = hole_idx.get(id(v))
        if i is not None:
            mask[i] = False
        return bool(mask.any())

    def edge_flagged(v):
        """Via copper sub-clearance to the board edge (#526). A SIGNAL-route
        via is committed at its true off-grid coordinate while the A* edge
        keep-out is grid-quantized, so it can land a few um inside the rule
        (h3: two /DDR3 SWE vias 0.010mm over the top edge). Tap vias have
        clamp_tap_via_to_edge; this makes the nudge pass the signal-side
        equivalent -- the edge was previously only a VETO when nudging for
        other reasons, never a trigger."""
        if edge_rings:
            if not _point_on_board(v.x, v.y, edge_outer, edge_cutouts):
                return True
            return (_point_to_rings_distance(v.x, v.y, edge_rings)
                    - (v.size / 2.0 + _edge_clr)) < -1e-4
        if board_bounds:
            # bbox fallback, same as check_drc on boards with no parsed
            # outline (h3 is one -- its flags were bbox-based).
            bx0, by0, bx1, by1 = board_bounds
            return (min(v.x - bx0, bx1 - v.x, v.y - by0, by1 - v.y)
                    - (v.size / 2.0 + _edge_clr)) < -1e-4
        return False

    def npth_copper_flagged(v):
        """Via COPPER sub-clearance to an unplated (NPTH) hole edge (#441)."""
        if npth_x.size == 0:
            return False
        own = eff_clr(v.net_id)
        req = _np.maximum(own, npth_c)   # pairwise max(via floor, pad clearance)
        d = _np.hypot(npth_x - v.x, npth_y - v.y)
        return bool((d < v.size / 2.0 + npth_r + req - 1e-4).any())

    def gather_near(v):
        """Foreign copper + all holes within WINDOW of the via, evaluated exactly."""
        near_segs, near_vias, near_pads, near_holes = [], [], [], []
        x, y, me = v.x, v.y, id(v)
        for s in pcb_data.segments:
            if s.net_id == v.net_id:
                continue
            if (min(s.start_x, s.end_x) - WINDOW <= x <= max(s.start_x, s.end_x) + WINDOW
                    and min(s.start_y, s.end_y) - WINDOW <= y <= max(s.start_y, s.end_y) + WINDOW):
                near_segs.append(s)
        for o in pcb_data.vias:
            if id(o) == me or o.net_id == v.net_id:
                continue
            if abs(o.x - x) <= WINDOW and abs(o.y - y) <= WINDOW:
                near_vias.append(o)
        for pads in pcb_data.pads_by_net.values():
            for p in pads:
                if getattr(p, 'pad_type', '') == 'np_thru_hole':
                    continue
                if p.net_id == v.net_id and not (
                        same_net_pad_clearance > 0 and not getattr(p, 'drill', 0)):
                    continue  # same-net pads only matter under #581 (SMD)
                # EXTENT-aware window (the foreign-long-pad class): a long pad
                # (BUS/connector finger) reaches into range while its CENTER
                # sits outside; a center-only test dropped it from worst_gap
                # and the nudge moved a via INTO its clearance. Bit both ways
                # on neo6502 BUS1 (4.25mm pads): same-net under #581, and a
                # foreign via nudged to 0.03mm inside a foreign BUS pad's
                # clearance -- a real shipped graze the candidate validation
                # never saw.
                if (abs(p.global_x - x) <= WINDOW + p.size_x / 2
                        and abs(p.global_y - y) <= WINDOW + p.size_y / 2):
                    near_pads.append(p)
        # #962: under #581 the via's own net's paste OPENINGS count too, or
        # the nudge could push a via off a pad and into the paste around it.
        if same_net_pad_clearance > 0:
            try:
                from obstacle_map import paste_keepout_apertures
                for ap in paste_keepout_apertures(pcb_data, v.net_id):
                    b = ap.bounds
                    if (b[0] - WINDOW <= x <= b[2] + WINDOW
                            and b[1] - WINDOW <= y <= b[3] + WINDOW):
                        near_pads.append(ap)
            except ImportError:
                pass
        for hid, hx, hy, hr in hole_list:
            if hid != me and abs(hx - x) <= WINDOW and abs(hy - y) <= WINDOW:
                near_holes.append((hx, hy, hr))
        near_npth = [(hx, hy, hr, pc) for (hx, hy, hr, pc) in npth_holes
                     if abs(hx - x) <= WINDOW and abs(hy - y) <= WINDOW]
        return near_segs, near_vias, near_pads, near_holes, near_npth

    def worst_gap(x, y, v, near):
        """(gap, ux, uy): most negative clearance surplus at (x, y) and the unit
        direction AWAY from that offender. Positive gap = fully clear."""
        near_segs, near_vias, near_pads, near_holes, near_npth = near
        r = v.size / 2.0
        vd = (getattr(v, 'drill', 0) or 0) / 2.0
        own = eff_clr(v.net_id)  # #436 moving via's own floor
        best = (float('inf'), 1.0, 0.0)

        def consider(gap, ox, oy):
            nonlocal best
            if gap < best[0]:
                d = math.hypot(x - ox, y - oy)
                if d > 1e-9:
                    best = (gap, (x - ox) / d, (y - oy) / d)
                else:
                    best = (gap, 1.0, 0.0)

        # #436: each foreign object's required clearance is the pairwise
        # max(own floor, that net's class), not the flat routing clearance.
        for s in near_segs:
            d, t = _pt_seg_dist_t(x, y, s)
            consider(d - (r + s.width / 2.0 + _area_need(
                         pair_clr(own, s.net_id, v.net_id, 'track',
                                  layers=(s.layer,)), x, y, 'track', s)),
                     s.start_x + t * (s.end_x - s.start_x),
                     s.start_y + t * (s.end_y - s.start_y))
        for o in near_vias:
            d = math.hypot(x - o.x, y - o.y)
            consider(d - (r + o.size / 2.0 + _area_need(
                         pair_clr(own, o.net_id, v.net_id, 'via'), x, y, 'via', o)),
                     o.x, o.y)
        for p in near_pads:
            if getattr(p, 'source', None) is not None:     # #962 paste opening
                from paste_apertures import aperture_distance as _apd
                g = _apd(x, y, p)
                b = p.bounds
                consider(g - (r + same_net_pad_clearance),
                         (b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0)
                continue
            tp, g = _nearest_pad_point(x, y, p)
            if p.net_id == v.net_id:
                _need = same_net_pad_clearance  # #581 (only gathered when > 0)
            else:
                _need = max(_area_need(pair_clr(own, p.net_id, v.net_id, 'pad',
                                                getattr(p, 'pad_type', None) or 'smd',
                                                layers=_pad_layers1897(p)),
                                       x, y, 'pad', p),
                            getattr(p, 'local_clearance', 0.0) or 0.0)
            consider(g - (r + _need), tp[0], tp[1])
        if vd > 0:
            for hx, hy, hr in near_holes:
                d = math.hypot(x - hx, y - hy)
                consider(d - (vd + hr + hole_to_hole), hx, hy)
        # #441: via COPPER vs unplated (NPTH) hole edge at max(own, pad clearance)
        # -- the copper-to-hole rule an NPTH pad enforces without any copper.
        for hx, hy, hr, pc in near_npth:
            d = math.hypot(x - hx, y - hy)
            consider(d - (r + hr + max(own, pc)), hx, hy)
        # board edge: include in the gap so a candidate never trades a copper
        # graze for an edge one. When the edge IS the worst offender (#526:
        # edge-triggered vias, h3 SWE 0.010mm over the top edge), the nudge
        # direction must point INTERIOR -- finite-difference gradient of the
        # ring distance gives it without a nearest-point-on-rings helper.
        if edge_rings:
            if not _point_on_board(x, y, edge_outer, edge_cutouts):
                best = (min(best[0], -1.0), best[1], best[2])
            else:
                eg = _point_to_rings_distance(x, y, edge_rings) - (r + _edge_clr)
                if eg < best[0]:
                    e = 0.01
                    gx = (_point_to_rings_distance(x + e, y, edge_rings)
                          - _point_to_rings_distance(x - e, y, edge_rings)) / (2 * e)
                    gy = (_point_to_rings_distance(x, y + e, edge_rings)
                          - _point_to_rings_distance(x, y - e, edge_rings)) / (2 * e)
                    n = math.hypot(gx, gy)
                    if n > 1e-9:
                        best = (eg, gx / n, gy / n)
                    else:
                        best = (eg, best[1], best[2])
        elif board_bounds:
            # bbox fallback (no parsed outline): four half-plane edges,
            # inward unit direction per side.
            bx0, by0, bx1, by1 = board_bounds
            for eg2, ex, ey in ((x - bx0 - (r + _edge_clr), 1.0, 0.0),
                                (bx1 - x - (r + _edge_clr), -1.0, 0.0),
                                (y - by0 - (r + _edge_clr), 0.0, 1.0),
                                (by1 - y - (r + _edge_clr), 0.0, -1.0)):
                if eg2 < best[0]:
                    best = (eg2, ex, ey)
        return best

    moved = 0
    nets_changed_set = set()
    moves = []

    own_ids = set(allowed_via_ids or ())
    for r in results:
        for v in r.get('new_vias') or []:
            own_ids.add(id(v))
    scoped = [v for v in pcb_data.vias
              if id(v) in own_ids
              and (scope_net_ids is None or v.net_id in scope_net_ids)]
    # #1782: a move must not carry the via into a keep-out -- a board rule
    # area forbidding vias, or a net-filtered keep-out binding its net
    from check_drc import copper_keepout_gate
    _ko_refuses = copper_keepout_gate(pcb_data)

    def _ko_at(v, x, y):
        return bool(_ko_refuses(vias=[Via(
            x=x, y=y, size=v.size, drill=v.drill,
            layers=list(v.layers or ['F.Cu', 'B.Cu']), net_id=v.net_id,
            via_type=getattr(v, 'via_type', 'through') or 'through')]))

    def _in_a_hole_rule(v, x, y):
        """#1853: would the via stand inside a hole_clearance rule of the board
        there, its hole to other copper or its copper to other holes"""
        from check_drc import hole_rule_refusal
        return bool(hole_rule_refusal(pcb_data, config.rules, vias=[Via(
            x=x, y=y, size=v.size, drill=v.drill, layers=list(v.layers or ['F.Cu', 'B.Cu']), net_id=v.net_id,
            via_type=getattr(v, 'via_type', 'through') or 'through')]))

    for v in scoped:
        if not (copper_flagged(v) or hole_flagged(v) or npth_copper_flagged(v)
                or edge_flagged(v)):
            continue
        near = gather_near(v)
        gap, ux, uy = worst_gap(v.x, v.y, v, near)
        if gap >= -1e-4:
            continue    # prefilter false positive
        shortfall = -gap
        # The via moves ALONE: cap the move so the attached track ends stay
        # connected on both models (KiCad copper overlap: move << via radius;
        # check_net_connectivity joins within via_size/4).
        # Two bounds, take the smaller: via_size/4 is the connectivity-safe
        # reach (attached track ends stay buried at the via's mid-radius -- deep
        # overlap, not a graze -- and both KiCad and check_net_connectivity join
        # within it), and max_shift bounds the move to the caller's budget (the
        # route write path passes one grid cell, so a via never wanders more than
        # a cell). A via needing more than this is genuinely mis-placed.
        cap = min(max_shift, v.size / 4.0)
        if shortfall + MARGIN > cap:
            continue    # genuinely mis-placed: leave it visible in DRC

        net_segs = segs_by_net.get(v.net_id, [])
        net_pads = pcb_data.pads_by_net.get(v.net_id, [])
        net_vias = vias_by_net.get(v.net_id, [])
        net_zones = zones_by_net.get(v.net_id, [])
        before = check_net_connectivity(v.net_id, net_segs, net_vias, net_pads,
                                        net_zones, pcb_data=pcb_data)
        # a via already inside one (input-era geometry) may still move; it
        # just may not move INTO one
        _ko_free = _ko_refuses is not None and not _ko_at(v, v.x, v.y)
        _holes_free = getattr(config, 'hole_rules', None) is not None and not _in_a_hole_rule(v, v.x, v.y)

        for ang in (0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0):
            a = math.radians(ang)
            ca = math.cos(a)
            if ca <= 0.1:
                continue
            dx, dy = (ux * math.cos(a) - uy * math.sin(a),
                      ux * math.sin(a) + uy * math.cos(a))
            dist = (shortfall + MARGIN) / ca
            if dist > cap:
                continue
            nx, ny = round(v.x + dx * dist, 4), round(v.y + dy * dist, 4)
            if worst_gap(nx, ny, v, near)[0] < -1e-6:
                continue
            if _ko_free and _ko_at(v, nx, ny):
                continue
            if _holes_free and _in_a_hole_rule(v, nx, ny):
                continue

            # apply, verify connectivity, revert on regression
            old_x, old_y = v.x, v.y
            v.x, v.y = nx, ny
            after = check_net_connectivity(v.net_id, net_segs, net_vias, net_pads,
                                           net_zones, pcb_data=pcb_data)
            if worse(before, after):
                v.x, v.y = old_x, old_y
                continue
            moved += 1
            nets_changed_set.add(v.net_id)
            moves.append((v.net_id, old_x, old_y, nx, ny))
            # position changed: drop the numpy caches so later queries (and
            # later passes) see the new geometry
            pcb_data._foreign_seg_arr_cache = None
            pcb_data._foreign_via_arr_cache = None
            break

    return moved, len(nets_changed_set), moves


def _pt_seg_dist_t(x, y, s):
    """(distance, t) from a point to segment s."""
    dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return math.hypot(x - s.start_x, y - s.start_y), 0.0
    t = max(0.0, min(1.0, ((x - s.start_x) * dx + (y - s.start_y) * dy) / L2))
    return math.hypot(x - (s.start_x + t * dx), y - (s.start_y + t * dy)), t


def merge_close_same_net_vias(all_new_vias, all_new_segments, pcb_data,
                              hole_to_hole_clearance, verbose: bool = True,
                              own_net: Optional[float] = None):
    """Merge newly-placed plane vias that violate hole-to-hole clearance against a
    SAME-NET via into the existing/kept one (REUSE), reconnecting attached segments
    to the survivor. Returns the number of vias merged away.

    Same-net copper is not an obstacle, so the per-net via-placement map's
    hole-to-hole block (block_via_position) never fires between two same-net vias.
    Independently-routed plane taps / region joins can therefore drop two same-net
    vias a single grid cell apart, overlapping their drills -- e.g. hackrf VCC at
    decoupling cap C133.1: two F.Cu-B.Cu through-vias 0.05mm apart, a check_drc
    via-drill-hole overlap KiCad net-unifies and hides. A via must respect
    hole-to-hole ALWAYS, even same-net; when a same-net via already sits within
    range, reuse it instead of shipping an overlapping duplicate.

    A NEW via is dropped in favor of a survivor of the SAME net when
        center_dist < drill_a/2 + drill_b/2 + hole_to_hole_clearance
    (`own_net` in its place between two vias, where the board's rules let those
    stand nearer, `routing_config.own_net_hole_spacing`)
    AND the survivor's layer span covers the dropped via's span (so connectivity is
    preserved). The survivor is preferentially a pre-existing pcb_data via, else an
    earlier-kept new via. Segment endpoints coincident with a dropped via are moved
    onto the survivor. Same-net violators whose span the survivor does NOT cover are
    left in place and warned (can't reuse without dropping a layer connection).
    """
    if not all_new_vias:
        return 0
    EPS = 1e-4
    if own_net is None:
        own_net = hole_to_hole_clearance

    def _span(layers):
        return frozenset(layers or [])

    def _seg_ends(s):
        if isinstance(s, dict):
            return s.get('start'), s.get('end')
        return (s.start_x, s.start_y), (s.end_x, s.end_y)

    def _set_end(s, which, xy):
        if isinstance(s, dict):
            s[which] = xy
        elif which == 'start':
            s.start_x, s.start_y = xy
        else:
            s.end_x, s.end_y = xy

    # Survivors start as every pre-existing same-net board via (reuse targets).
    # CRITICAL: route_planes/route_disconnected stamp the new vias INTO pcb_data
    # during routing, so pcb_data.vias already contains all_new_vias -- exclude
    # those positions or each new via matches its own copy at distance 0 and every
    # via gets "merged" away (hackrf: 358 false merges, planes disconnected).
    new_pos = {(round(nv['x'], 4), round(nv['y'], 4)) for nv in all_new_vias}
    from geometry_utils import via_copper_layers, _copper_order
    _cu_layers = list(getattr(getattr(pcb_data, 'board_info', None),
                              'copper_layers', None) or [])
    if not _cu_layers:
        # No stack on the board object: span over the layers the vias name
        # themselves, or an inner layer would drop out of every span and an
        # empty span would cover anything.
        _cu_layers = sorted({'F.Cu', 'B.Cu'}
                            | {ln for v in pcb_data.vias for ln in (v.layers or ())}
                            | {ln for nv in all_new_vias
                               for ln in (nv.get('layers') or ())},
                            key=_copper_order)
    survivors_by_net = {}  # net_id -> [(x, y, drill, span)]
    for v in pcb_data.vias:
        if (round(v.x, 4), round(v.y, 4)) in new_pos:
            continue
        # The survivor's copper by its TYPE, not its stored pair (found
        # reviewing #1268): a through via covers every layer, a typed
        # blind/micro via the run between its ends.
        survivors_by_net.setdefault(v.net_id, []).append(
            (v.x, v.y, v.drill, _span(via_copper_layers(v, _cu_layers)), own_net))
    # #479 reuse-audit gap 3: plated THT PAD barrels are reuse targets too --
    # they span every copper layer, and a new via within hole-to-hole of one
    # is the U12.10 class (KiCad's hole_to_hole is net-independent, so the
    # pair ships as a real DRC hit our via-only survivor set never saw).
    # Anchor at the HOLE position (h2h-correct for offset-hole pads); the
    # annular ring carries re-anchored segment endpoints on every layer.
    from kicad_parser import pad_is_plated_through
    _all_cu = _span(getattr(getattr(pcb_data, 'board_info', None),
                            'copper_layers', None) or ['F.Cu', 'B.Cu'])
    for _pads in getattr(pcb_data, 'pads_by_net', {}).values():
        for _p in _pads:
            if pad_is_plated_through(_p):
                survivors_by_net.setdefault(_p.net_id, []).append(
                    (_p.hole_x if _p.hole_x is not None else _p.global_x,
                     _p.hole_y if _p.hole_y is not None else _p.global_y,
                     _p.drill, _all_cu, hole_to_hole_clearance))

    kept, merged, unmergeable = [], 0, 0
    moved = set()   # id() of segments re-anchored onto a survivor
    for nv in all_new_vias:
        nid = nv['net_id']
        nx, ny = nv['x'], nv['y']
        ndrill = nv.get('drill', 0.0)
        nspan = _span(via_copper_layers(nv, _cu_layers))
        survivor = None
        blocked = False
        for (sx, sy, sdrill, sspan, apart) in survivors_by_net.get(nid, []):
            if math.hypot(nx - sx, ny - sy) < (ndrill + sdrill) / 2 + apart - EPS:
                if nspan <= sspan:
                    survivor = (sx, sy)
                    break
                blocked = True  # within range but survivor doesn't cover our layers
        if survivor is not None:
            for s in all_new_segments:
                a, b = _seg_ends(s)
                if a and abs(a[0] - nx) < EPS and abs(a[1] - ny) < EPS:
                    _set_end(s, 'start', survivor)
                    moved.add(id(s))
                if b and abs(b[0] - nx) < EPS and abs(b[1] - ny) < EPS:
                    _set_end(s, 'end', survivor)
                    moved.add(id(s))
            # #508 finding 12: the plane engines stamp the new via and its tap
            # segments into pcb_data as OBJECTS during routing; updating only
            # the write-list dicts left the BOARD carrying a via the file
            # won't have, and board segment ends at the dropped position --
            # every later pass (obstacle maps, connectivity gates, ledger)
            # then reasons about copper that never ships. Mirror the merge.
            pcb_data.vias[:] = [pv for pv in pcb_data.vias
                                if not (pv.net_id == nid
                                        and abs(pv.x - nx) < EPS
                                        and abs(pv.y - ny) < EPS)]
            for ps in (getattr(pcb_data, 'segments', None) or []):
                if ps.net_id != nid:
                    continue
                if abs(ps.start_x - nx) < EPS and abs(ps.start_y - ny) < EPS:
                    ps.start_x, ps.start_y = survivor
                    moved.add(id(ps))
                if abs(ps.end_x - nx) < EPS and abs(ps.end_y - ny) < EPS:
                    ps.end_x, ps.end_y = survivor
                    moved.add(id(ps))
            merged += 1
            continue
        if blocked:
            unmergeable += 1
        kept.append(nv)
        survivors_by_net.setdefault(nid, []).append((nx, ny, ndrill, nspan, own_net))

    if merged:
        all_new_vias[:] = kept
        # A leg that ran from the dropped via to its survivor now has both
        # ends on the survivor: zero-length copper that connects nothing (the
        # survivor's barrel already joins its layers) and that KiCad grades as
        # "Tracks crossing" against tracks millimetres away. Drop exactly the
        # re-anchored segments that degenerated, from the write list and from
        # the board mirror alike.
        def _degenerate(s):
            a, b = _seg_ends(s)
            return (id(s) in moved and a and b
                    and abs(a[0] - b[0]) < EPS and abs(a[1] - b[1]) < EPS)
        n_before = len(all_new_segments)
        all_new_segments[:] = [s for s in all_new_segments if not _degenerate(s)]
        dropped = n_before - len(all_new_segments)
        _board_segs = getattr(pcb_data, 'segments', None)
        if _board_segs:
            _board_segs[:] = [s for s in _board_segs if not _degenerate(s)]
        if verbose:
            print(f"  Via reuse: merged {merged} same-net via(s) within hole-to-hole "
                  f"clearance ({hole_to_hole_clearance}mm) onto an existing same-net via"
                  + (f"; dropped {dropped} leg(s) left zero-length by the merge"
                     if dropped else ""))
    if unmergeable and verbose:
        print(f"  WARNING: {unmergeable} same-net via(s) violate hole-to-hole but the "
              f"nearby via does not span their layers -- left in place (needs a nudge)")
    return merged


def merge_close_route_vias(results, segs_by_net, vias_by_net, pcb_data, config,
                           verbose: bool = True):
    """Fold a same-net via pair under the drill hole-to-hole floor onto ONE
    via, with every layer's copper still joined to it (#1543).

    Same-net vias are not obstacles to each other, so a route can land two
    of its net's vias a grid cell apart: two legs of one net that each change
    layer there, or a path that changes layer, steps one cell and changes
    layer again (F.Cu -> via -> one cell of In1.Cu -> via -> B.Cu) when the
    guarded re-route (#230) finds nothing spaced. KiCad and check_drc grade
    the overlapping drills as a hole-to-hole violation.

    For a pair (keep, drop) where `drop` is a via THIS RUN laid
    (``results[*]['new_vias']``) and `keep` covers its layer span:
      * a layer whose only copper at `drop` is a hop from `keep` loses the
        hop (the kept barrel already joins that layer);
      * every other layer with a track ending at `drop` gets a BRIDGE from
        `keep` to `drop` on that layer (an existing hop on it is the bridge).
    `drop` is then removed. The tracks themselves never move.

    A bridge is copper no foreign copper may graze. When the two via discs
    overlap enough that a stadium of the track's width fits inside their
    union (half-width <= sqrt(r^2 - (d/2)^2) for the smaller radius r and
    centre distance d) the bridge is a subset of the copper the dropped via
    already had on that layer, so it clears whatever that via cleared;
    otherwise it is drawn at the track's width only where it clears every
    other net and the board edge, else at the widest width that fits inside
    the union, down to the board's minimum track width. A pair no bridge can
    join is left in place for the #1414 census to name.

    Only this run's copper changes: `drop` must be a new via and every track
    ending at it a new, mutable track, so the writer (which re-emits the run's
    copper and keeps the input file's text) and the GUI apply the change as
    is, and no via is re-placed (its protection spec is untouched). Each merge
    is kept only when the net's connectivity, re-graded with its zones, is
    no worse.

    `segs_by_net` / `vias_by_net` are the per-net WRITE model (what the file
    will carry); they, the results and `pcb_data` are updated in lockstep.
    Returns (vias merged away, set of net ids changed).
    """
    from routing_config import own_net_hole_spacing
    h2h = own_net_hole_spacing(config)
    if h2h <= 0:
        return 0, set()
    via_owner = {}
    for r in results:
        for v in r.get('new_vias') or []:
            via_owner.setdefault(id(v), r)
    if not via_owner:
        return 0, set()
    seg_owner = {}
    for r in results:
        for s in r.get('new_segments') or []:
            seg_owner.setdefault(id(s), r)

    from check_connected import check_net_connectivity
    from geometry_utils import via_copper_layers
    EPS = 1e-4
    cu = list(getattr(getattr(pcb_data, 'board_info', None),
                      'copper_layers', None) or getattr(config, 'layers', None)
              or ['F.Cu', 'B.Cu'])
    zones_by_net = {}
    for z in getattr(pcb_data, 'zones', None) or []:
        zones_by_net.setdefault(z.net_id, []).append(z)
    nc = getattr(config, 'net_clearances', None) or None
    bec = getattr(config, 'board_edge_clearance', 0.0) or 0.0
    _edge = []

    def edge_ok(x1, y1, x2, y2, w, clr):
        if not _edge:
            from check_drc import board_edge_geometry
            _edge.append(board_edge_geometry(getattr(pcb_data, 'board_info', None),
                                             rect_ring=True))
        rings, outer, cutouts = _edge[0]
        if not rings:
            return True
        from check_drc import _point_on_board, _segment_to_rings_distance
        return (_point_on_board(x1, y1, outer, cutouts)
                and _point_on_board(x2, y2, outer, cutouts)
                and _segment_to_rings_distance(x1, y1, x2, y2, rings)
                >= w / 2 + max(clr, bec) - 1e-6)

    _min_w = []

    def min_width():
        if not _min_w:
            _min_w.append(_board_min_track_width(pcb_data, None, config))
        return _min_w[0]

    def at(x, y, p):
        return abs(x - p.x) < EPS and abs(y - p.y) < EPS

    def ends_at(s, p):
        return at(s.start_x, s.start_y, p) or at(s.end_x, s.end_y, p)

    def grade(nid):
        return check_net_connectivity(
            nid, segs_by_net.get(nid, []), vias_by_net.get(nid, []),
            pcb_data.pads_by_net.get(nid, []), zones_by_net.get(nid, []),
            tolerance=0.02, pcb_data=pcb_data)

    def worse(before, after):
        return ((before.get('connected') and not after.get('connected'))
                or len(after.get('disconnected_pads') or [])
                > len(before.get('disconnected_pads') or [])
                or (after.get('num_components') or 1)
                > (before.get('num_components') or 1))

    def plan(nid, keep, drop):
        """(hops to remove, bridges to add) folding `drop` onto `keep`, or
        None when this run cannot make that change safely."""
        if id(drop) not in via_owner or is_immutable_copper(drop):
            return None
        if not set(via_copper_layers(drop, cu)) <= set(via_copper_layers(keep, cu)):
            return None
        touching = [s for s in segs_by_net.get(nid, []) if ends_at(s, drop)]
        if any(id(s) not in seg_owner or is_immutable_copper(s)
               or getattr(s, 'graphic', False) for s in touching):
            return None
        d = math.hypot(keep.x - drop.x, keep.y - drop.y)
        hops = [s for s in touching if d >= EPS and ends_at(s, keep)]
        hop_ids = {id(s) for s in hops}
        by_layer = {}
        for s in touching:
            if id(s) not in hop_ids:
                by_layer.setdefault(s.layer, []).append(s)
        remove, bridges = [], []
        for s in hops:
            if s.layer not in by_layer:
                remove.append(s)        # the kept barrel joins this layer
        if d < EPS:
            return remove, bridges      # the tracks already end on `keep`
        r = min(keep.size, drop.size) / 2.0
        waist = 2.0 * math.sqrt(max(0.0, r * r - (d / 2.0) ** 2))
        for layer, segs in by_layer.items():
            if any(h.layer == layer for h in hops):
                continue                # the hop on this layer is the bridge
            w = max(s.width for s in segs)
            if w > waist + 1e-9:
                clr = (config.layer_clearance(layer, config.obstacle_clearance(nid))
                       if hasattr(config, 'layer_clearance')
                       else config.clearance)
                if not (_connector_clear(keep.x, keep.y, drop.x, drop.y, w,
                                         layer, nid, pcb_data, clr,
                                         net_clearances=nc,
                                         area=getattr(config, 'area_clearance', None))
                        and edge_ok(keep.x, keep.y, drop.x, drop.y, w, clr)):
                    w = math.floor(waist * 1e4) / 1e4
                    if w < min_width() - 1e-9 or \
                            config.rule_width_bounds(nid, layer, w) > w + 1e-9:
                        return None
            bridges.append(Segment(start_x=keep.x, start_y=keep.y,
                                   end_x=drop.x, end_y=drop.y, width=w,
                                   layer=layer, net_id=nid))
        return remove, bridges

    def try_fold(nid, a, b):
        """Fold one of the pair onto the other: the fold needing fewer
        bridges first, each kept only if the net grades no worse."""
        options = [p for p in ((b, a, plan(nid, b, a)), (a, b, plan(nid, a, b)))
                   if p[2] is not None]
        options.sort(key=lambda p: len(p[2][1]))
        vs = vias_by_net[nid]
        net_segs = segs_by_net.setdefault(nid, [])
        for keep, drop, (remove, bridges) in options:
            before = grade(nid)
            gone = {id(s) for s in remove}
            saved_segs, saved_vs = list(net_segs), list(vs)
            net_segs[:] = [s for s in net_segs if id(s) not in gone] + bridges
            vs[:] = [v for v in vs if v is not drop]
            if worse(before, grade(nid)):
                net_segs[:], vs[:] = saved_segs, saved_vs
                continue
            owner = via_owner.pop(id(drop))
            owner['new_vias'] = [v for v in owner['new_vias'] if v is not drop]
            for s in remove:
                o = seg_owner.pop(id(s))
                o['new_segments'] = [x for x in o['new_segments'] if x is not s]
            if bridges:
                owner['new_segments'] = list(owner.get('new_segments') or []) + bridges
                for s in bridges:
                    seg_owner[id(s)] = owner
            pcb_data.vias = [v for v in pcb_data.vias if v is not drop]
            pcb_data.segments = [s for s in pcb_data.segments
                                 if id(s) not in gone] + bridges
            return True
        return False

    merged = 0
    changed = set()
    for nid in sorted(vias_by_net):
        vs = vias_by_net[nid]
        if not any(id(v) in via_owner for v in vs):
            continue
        tried = set()
        folded = True
        while folded:               # a fold changes the set: scan again
            folded = False
            # Bucket the net's vias at the widest pair floor, so each new
            # via meets only its neighbours (a stitched net has thousands).
            cell = max((v.drill or 0.0) for v in vs) + h2h
            grid = {}
            for v in vs:
                grid.setdefault((math.floor(v.x / cell), math.floor(v.y / cell)),
                                []).append(v)
            for a in [v for v in vs if id(v) in via_owner]:
                ka, kb = math.floor(a.x / cell), math.floor(a.y / cell)
                for b in [w for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                          for w in grid.get((ka + dx, kb + dy), ())]:
                    key = frozenset((id(a), id(b)))
                    if b is a or key in tried:
                        continue
                    if math.hypot(a.x - b.x, a.y - b.y) - (a.drill or 0.0) / 2 \
                            - (b.drill or 0.0) / 2 >= h2h - 1e-6:
                        continue
                    tried.add(key)
                    if try_fold(nid, a, b):
                        merged += 1
                        changed.add(nid)
                        folded = True
                        break
                if folded:
                    break
    if merged:
        bump_copper_epoch(pcb_data)
        if verbose:
            print(f"Close same-net vias (#1543): folded {merged} via(s) onto a "
                  f"same-net via under the {h2h} mm drill hole-to-hole floor, "
                  f"on {len(changed)} net(s); every layer's copper bridged "
                  f"to the kept via")
    return merged, changed


def cleanup_plane_taps_grazing(pcb_data: PCBData, all_new_segments: List[Dict],
                               scope_net_ids=None, clearance: float = 0.1,
                               max_shift: float = 0.025,
                               all_new_vias: Optional[List[Dict]] = None,
                               hole_to_hole: float = 0.20,
                               protected_pads=None,
                               same_net_pad_clearance: float = -1.0):  # #581
    """Apply prune_grazing_segments + nudge_grazing_octolinear + sweep_dead_ends to a
    PLANE script's write-list (issue #224).

    route_planes / repair_planes carry their new copper as
    {'start','end','width','layer','net_id'} DICTS in `all_new_segments` (not the
    route.py `results` list of Segment objects), so the passes -- which operate on
    pcb_data and the route.py results -- are driven here with an empty results list
    and their Segment-level removals/additions are mirrored back into the dict list
    by coordinate signature.

    The plane scripts have no other cleanup of their own copper (route.py excludes
    the plane nets), so this is their only chance to drop bad taps:
      * grazing prune with ``check_foreign_segments`` -- a tap laid through the
        obstacle-exempt endpoint region can sit sub-clearance to a neighbouring
        signal TRACK, not just a pad/via (glasgow +3V3 tap grazing the Y2 track);
      * dead-end sweep -- a superseded/failed reuse-tap (the fill-aware re-check
        force-via path leaves the abandoned tap copper behind) is a dangling
        appendix that never reaches the plane.
    Both are connectivity-gated WITH the pour (check_net_connectivity sees the
    zones), so a load-bearing tap that actually carries a pad to the plane is kept
    and only genuinely redundant/dead copper goes.

    Returns (all_new_segments, n_removed, n_nudged, n_swept, input_strips).
    input_strips (#508 finding 2): removed segments that matched NO write-list
    dict are INPUT-board copper -- the passes delete them from pcb_data, but
    the writer re-emits input text (and the GUI board still holds them), so
    the caller must forward these to its strip channel or board != file.
    """
    def sig(sx, sy, ex, ey, layer):
        a, b = (round(sx, 3), round(sy, 3)), (round(ex, 3), round(ey, 3))
        return (min(a, b), max(a, b), layer)

    input_strips: List = []

    def strip(segs, removed):
        if not removed:
            return segs, 0
        rm = {sig(s.start_x, s.start_y, s.end_x, s.end_y, s.layer) for s in removed}
        matched = {sig(d['start'][0], d['start'][1], d['end'][0], d['end'][1],
                       d['layer'])
                   for d in segs
                   if sig(d['start'][0], d['start'][1], d['end'][0], d['end'][1],
                          d['layer']) in rm}
        out = [d for d in segs
               if sig(d['start'][0], d['start'][1], d['end'][0], d['end'][1], d['layer']) not in rm]
        input_strips.extend(
            s for s in removed
            if sig(s.start_x, s.start_y, s.end_x, s.end_y, s.layer)
            not in matched)
        return out, len(segs) - len(out)

    # Copper protection for pads the repair ITSELF proved fill-unreachable
    # (Andy's bitaxe: the graze prune's connectivity gate credits the pour
    # OUTLINE, so it graded Q2's fresh GND taps 'redundant' and shredded
    # them into 0.05mm fragments -- the fill never reaches Q2; that is WHY
    # they were tapped). The zone-less connected component of each protected
    # pad -- its tap trace and via -- is off-limits to REMOVAL here; nudges
    # (which preserve connectivity) remain allowed.
    _prot_ids = set()
    if protected_pads:
        from collections import defaultdict as _dd
        from check_connected import check_net_connectivity as _cnc
        from geometry_utils import UnionFind as _UF
        _by_net = _dd(list)
        for _p in protected_pads:
            _by_net[_p.net_id].append(_p)
        for _nid, _plist in _by_net.items():
            _segs = [s for s in pcb_data.segments if s.net_id == _nid]
            _vias = [v for v in pcb_data.vias if v.net_id == _nid]
            _pads = pcb_data.pads_by_net.get(_nid, [])
            _r = _cnc(_nid, _segs, _vias, _pads, [], return_graph=True)
            _g = _r.get('graph')
            if not _g:
                continue
            _uf = _UF()
            for _a, _b in _g.get('edges', []):
                _uf.union(_a, _b)
            _prot_pad_keys = {(round(_p.global_x, 3), round(_p.global_y, 3))
                              for _p in _plist}
            _roots = set()
            for _i, _pd in enumerate(_pads):
                if (round(_pd.global_x, 3), round(_pd.global_y, 3)) \
                        in _prot_pad_keys and _i in _g.get('pad_index_repr', {}):
                    _roots.add(_uf.find(_g['pad_index_repr'][_i]))
            for _i, _s in enumerate(_segs):
                if _uf.find(2 * _i) in _roots:
                    _prot_ids.add(id(_s))
            for _j, _v in enumerate(_vias):
                _rep = _g.get('via_index_repr', {}).get(_j)
                if _rep is not None and _uf.find(_rep) in _roots:
                    _prot_ids.add(id(_v))

    def _veto(removed_list):
        """Restore protected removals to pcb_data; return the survivors."""
        if not _prot_ids or not removed_list:
            return removed_list
        vetoed = [s for s in removed_list if id(s) in _prot_ids]
        if vetoed:
            pcb_data.segments.extend(vetoed)
        return [s for s in removed_list if id(s) not in _prot_ids]

    # Drop redundant grazing taps -- against a foreign pad/via OR a foreign track.
    _, _, removed = prune_grazing_segments([], pcb_data, scope_net_ids, clearance,
                                           check_foreign_segments=True)
    removed = _veto(removed)
    all_new_segments, n_removed = strip(all_new_segments, removed)

    # Re-bend the load-bearing ones around the pad.
    _, n_nudged, nudge_removed, nudge_added = nudge_grazing_octolinear(
        [], pcb_data, scope_net_ids, clearance)
    all_new_segments, _ = strip(all_new_segments, nudge_removed)
    for s in nudge_added:
        all_new_segments.append({'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y),
                                 'width': s.width, 'layer': s.layer, 'net_id': s.net_id})

    # Micro-shift what the re-bend can't reach (#276): a graze whose closest
    # approach IS an anchor vertex, or one needing only a tiny mid-segment bow.
    _, n_shifted, ms_removed, ms_added = nudge_grazing_microshift(
        [], pcb_data, scope_net_ids, clearance, max_shift=max_shift)
    n_nudged += n_shifted
    all_new_segments, _ = strip(all_new_segments, ms_removed)
    for s in ms_added:
        all_new_segments.append({'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y),
                                 'width': s.width, 'layer': s.layer, 'net_id': s.net_id})

    # Sub-grid via nudge (#280): a grid-snapped stitch/tap via a few um inside
    # clearance of a foreign via/track/hole moves by its shortfall. The via
    # moves ALONE (capped at min(max_shift, via_size/4), so the tap segments
    # still end inside its body); mirror the new position into the plane via
    # write-list by old-coordinate signature.
    def _pt(px, py):
        return (round(px, 3), round(py, 3))
    new_via_pts = {_pt(d['x'], d['y']) for d in (all_new_vias or [])
                   if isinstance(d, dict)}
    allowed = {id(v) for v in pcb_data.vias if _pt(v.x, v.y) in new_via_pts}
    n_via_moved, _, via_moves = nudge_grazing_vias(
        [], pcb_data, scope_net_ids, clearance,
        hole_to_hole=hole_to_hole, max_shift=max_shift,
        allowed_via_ids=allowed,
        same_net_pad_clearance=same_net_pad_clearance)  # #581
    if via_moves:
        n_nudged += n_via_moved
        moved_pts = {(net, _pt(ox, oy)): (nx, ny)
                     for net, ox, oy, nx, ny in via_moves}
        for d in (all_new_vias or []):
            if not isinstance(d, dict):
                continue
            hit = moved_pts.get((d.get('net_id'), _pt(d['x'], d['y'])))
            if hit is not None:
                d['x'], d['y'] = hit

    # Sweep dead-end appendices left by a superseded reuse-tap -- but ONLY this
    # run's tap copper is a candidate: the rest of each plane net anchors it. A big
    # pour has hundreds of pre-existing pad taps that look like geometric dead ends
    # (they land on the fill), and validating each against the whole-net union-find
    # is the sweep's dominant cost (~0.5s x hundreds). Restricting candidates to the
    # copper we just added -- the only copper that can be a fresh orphan -- cuts that
    # to the handful of new taps while the anchors keep every real connection intact.
    from collections import defaultdict
    new_sigs = {sig(d['start'][0], d['start'][1], d['end'][0], d['end'][1], d['layer'])
                for d in all_new_segments}
    all_zones = getattr(pcb_data, 'zones', []) or []
    net_segs = defaultdict(list)
    for s in pcb_data.segments:
        if scope_net_ids is None or s.net_id in scope_net_ids:
            net_segs[s.net_id].append(s)
    de_removed = []
    for net_id, segs in net_segs.items():
        prunable = [s for s in segs
                    if sig(s.start_x, s.start_y, s.end_x, s.end_y, s.layer) in new_sigs]
        if not prunable:
            continue
        p_ids = {id(s) for s in prunable}
        anchor = [s for s in segs if id(s) not in p_ids]
        _zones_n = [z for z in all_zones if z.net_id == net_id]
        _zcv3 = None
        _zfa3 = None
        if _zones_n:
            from check_connected import make_real_fill_validator
            _fvb3 = {}
            _zcv3 = make_real_fill_validator(pcb_data, net_id,
                                             shared_buckets=_fvb3)
            _zfa3 = make_model_fill_anchor(
                pcb_data, net_id,
                fallback=make_real_fill_validator(pcb_data, net_id,
                                                  margin=0.02,
                                                  shared_buckets=_fvb3))
        _, removed = _safe_prune_net(
            net_id, prunable,
            [v for v in pcb_data.vias if v.net_id == net_id],
            pcb_data.pads_by_net.get(net_id, []),
            _zones_n,
            anchor_segments=anchor, aggressive=True,
            zone_credit_validator=_zcv3,
            fill_anchor_validator=_zfa3,
            pcb_data=pcb_data)
        de_removed.extend(removed)
    de_removed = _veto(de_removed)
    all_new_segments, n_swept = strip(all_new_segments, de_removed)
    if de_removed:
        rm_ids = {id(s) for s in de_removed}
        pcb_data.segments = [s for s in pcb_data.segments if id(s) not in rm_ids]

    return all_new_segments, n_removed, n_nudged, n_swept, input_strips


def swap_pad_nets_in_pcb_data(pcb_data: PCBData, pad_a, pad_b) -> None:
    """Swap the net assignments of two pads in pcb_data (net_id, net_name, and
    membership in pads_by_net / Net.pads).

    Used by polarity fixes and target swaps so the in-memory state matches the
    swap that is later applied to the output file or live board.
    """
    net_a, net_b = pad_a.net_id, pad_b.net_id
    pad_a.net_id, pad_b.net_id = net_b, net_a
    pad_a.net_name, pad_b.net_name = pad_b.net_name, pad_a.net_name

    for pad, old_net, new_net in ((pad_a, net_a, net_b), (pad_b, net_b, net_a)):
        old_list = pcb_data.pads_by_net.get(old_net)
        if old_list and pad in old_list:
            old_list.remove(pad)
        pcb_data.pads_by_net.setdefault(new_net, []).append(pad)

        old_net_obj = pcb_data.nets.get(old_net)
        if old_net_obj and pad in old_net_obj.pads:
            old_net_obj.pads.remove(pad)
        new_net_obj = pcb_data.nets.get(new_net)
        if new_net_obj is not None:
            new_net_obj.pads.append(pad)


def copper_geometry(o) -> tuple:
    """Where a segment or via sits, as the restore tests measure it."""
    if hasattr(o, 'start_x'):
        return (o.start_x, o.start_y, o.end_x, o.end_y, o.width, o.layer, o.net_id)
    return (o.x, o.y, o.size, o.drill, tuple(o.layers or ()), o.net_id)


def bump_copper_epoch(pcb_data) -> None:
    """Mark pcb_data's copper as changed.

    Memos that cache work derived from the copper key on this counter:
    net_rescue's pristine rescue maps, the chip-pad escape memo
    (net_queries._attach_pts_memo), the block-id geometry and via-placement
    failure memos. add/remove_route_to_pcb_data bump it; a pass that edits
    pcb_data.segments / .vias any other way -- in place, or by replacing the
    lists -- must call this, or a later lookup serves work derived from copper
    that no longer exists."""
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1


def add_route_to_pcb_data(pcb_data: PCBData, result: dict, debug_lines: bool = False,
                          trace_event: str = 'route') -> None:
    """Add routed segments and vias to PCB data for subsequent routes to see.

    ``trace_event`` labels the commit: 'route' for a normal/initial commit,
    'restore' when re-adding ripped copper, which the #658 river packing, the
    micro-segment weld and the dead-end prune below all leave as saved
    (#2093).
    """
    new_segments = result['new_segments']
    # A result with vias and no segments commits its vias (#2005): returning
    # on no segments alone dropped them, while remove_route_from_pcb_data
    # removed them, so a rip + restore lost a via-only result.
    if not new_segments and not result.get('new_vias'):
        return
    # #658 in-run river packing: pack the FRESH route's runs against
    # committed sibling runs BEFORE this copper becomes an obstacle.
    # trace_event 'route' only -- a RESTORE must re-land the original
    # geometry byte-faithfully, and rescue/weld copper commits are too
    # short for the min-run filter to matter anyway.
    _pi658 = getattr(pcb_data, '_pack_inline', None)
    if _pi658 and trace_event == 'route':
        try:
            from pack_river import pack_result_segments
            for _nid658 in {s.net_id for s in new_segments}:
                _sib658 = _pi658['members'].get(_nid658)
                if _sib658:
                    _nm658 = pack_result_segments(
                        pcb_data, new_segments,
                        result.get('new_vias') or [], _nid658, _sib658,
                        _pi658['clearance'],
                        _pi658.get('net_clearances'))
                    if _nm658:
                        print(f"    in-run pack: {_nm658} run(s) packed "
                              f"(net {_nid658})")
        except Exception as _pe658:
            print(f"    (in-run pack error: {_pe658})")
    # Copper epoch (rescue map cache, 2026-08-14 profiling): every commit
    # through this choke point invalidates cached pristine obstacle maps.
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1

    # Get all unique net_ids from new segments
    net_ids = set(s.net_id for s in new_segments)

    # Get new vias for appendix checking
    new_vias = result.get('new_vias', [])

    # Process each net separately for same-net cleanup
    cleaned_segments = []
    for net_id in net_ids:
        net_segs = [s for s in new_segments if s.net_id == net_id]
        existing_segments = [s for s in pcb_data.segments if s.net_id == net_id]
        # Include both new vias and existing vias for this net
        net_vias = [v for v in new_vias if v.net_id == net_id]
        net_vias.extend([v for v in pcb_data.vias if v.net_id == net_id])
        # Include pads for this net
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        # Per-commit self-intersection clean (fix_self_intersections /
        # collapse_appendices) removed: it "fixed" same-net crossings by extending a
        # segment to a far off-grid endpoint, creating long non-orthonormal diagonals
        # that crossed foreign copper (#159). prune_redundant_cycles + sweep_dead_ends
        # cover connectivity; the residual cosmetic self-crossings are tracked in #162.
        cleaned_segments.extend(net_segs)

    # Filter out very short (degenerate) segments. A dropped segment whose BOTH
    # ends touch other segments is a micro-bridge (sub-grid geometry like
    # bisector offsets can produce um-scale bridges between a connector and the
    # parallel path) - weld its neighbors together so no gap is left behind.
    # Where it cannot be welded -- one of the two is copper the net already has,
    # or a junction -- it stays (`_put_back_joints`). One-ended micro-stubs (e.g.
    # collapsed appendices) are dropped, without disturbing the junction they
    # hang off.
    #
    # The weld keeps the LONGER neighbour's own end and moves the other
    # neighbour's end onto it (#1979). Moving both to the bridge's midpoint
    # turned a long neighbour by half the bridge: a 12.2 mm coupled
    # diff-pair leg beside a 6.8 um jog came out 3.4 um off 45 degrees, no
    # longer parallel to its partner in KiCad's integer test, and the pair
    # read 1.8 mm coupled of 15.5 mm. The shorter neighbour's end now moves
    # the whole bridge (at most 0.01 mm where the ends sit on the bridge's,
    # as routed), turning it by at most asin(bridge / its length). Where that
    # would take it off the one of the eight directions it runs in, by more
    # than rounding leaves, the bridge stays and nothing moves.
    # AND A SHORT ONE IS TURNED VISIBLY by less than that: 4.8 um on a piece of
    # 0.38 mm are 0.7 degrees. So where the weld would turn a neighbour at all
    # and the two run in different directions, they meet where their lines do,
    # and neither turns (`crossing`): a 6.8 um bridge in line with the longer
    # one is that one's last bit, and the other keeps its end. But a bridge in
    # one of the eight directions that their lines meet OFF is a corner's flat,
    # and stays: led on to the crossing the two stood 3.4 um further out than
    # laid, too near the pair's other line, and the pass that mends a graze
    # moved both, the stretch beside that line 5 um off its gap.
    def seg_len(s):
        return math.sqrt((s.end_x - s.start_x)**2 + (s.end_y - s.start_y)**2)

    def end_at(other, ax, ay):
        """other's end point at (ax, ay)."""
        if abs(other.start_x - ax) < 0.005 and abs(other.start_y - ay) < 0.005:
            return other.start_x, other.start_y
        return other.end_x, other.end_y

    def weld_point(seg, a, b):
        """Where neighbours `a` (at seg's start) and `b` (at its end) meet."""
        if seg_len(a) == seg_len(b):    # a tie favours neither: the old midpoint
            return (seg.start_x + seg.end_x) / 2, (seg.start_y + seg.end_y) / 2
        if seg_len(a) > seg_len(b):
            return end_at(a, seg.start_x, seg.start_y)
        return end_at(b, seg.end_x, seg.end_y)

    def crossing(seg, a, b):
        """Where the lines of the neighbours `a` and `b` meet, both ends led
        there along their own; None where they run in one direction, or that
        is further than the bridge is long and half as much."""
        ux, uy, vx, vy = a.end_x - a.start_x, a.end_y - a.start_y, b.end_x - b.start_x, b.end_y - b.start_y
        turn = ux * vy - uy * vx
        if abs(turn) < 0.1 * seg_len(a) * seg_len(b):
            return None
        t = ((b.start_x - a.start_x) * vy - (b.start_y - a.start_y) * vx) / turn
        x, y = a.start_x + t * ux, a.start_y + t * uy
        far = max(math.dist((x, y), end_at(a, seg.start_x, seg.start_y)), math.dist((x, y), end_at(b, seg.end_x, seg.end_y)))
        return (x, y) if far <= 1.5 * seg_len(seg) + 0.001 else None

    def aside(other, ax=None, ay=None, x=None, y=None):
        """How far other's end stands beside the nearest of the eight
        directions, with its end at (ax, ay) moved to (x, y)."""
        a, b = (other.start_x, other.start_y), (other.end_x, other.end_y)
        if ax is not None:
            a, b = ((x, y) if abs(p[0] - ax) < 0.005 and abs(p[1] - ay) < 0.005 else p for p in (a, b))
        return off_eight_directions(b[0] - a[0], b[1] - a[1])

    def touching(seg, ax, ay):
        """Other segments with an endpoint at (ax, ay)."""
        result = []
        for other in cleaned_segments:
            if other is seg or other.net_id != seg.net_id or other.layer != seg.layer:
                continue
            if ((abs(other.start_x - ax) < 0.005 and abs(other.start_y - ay) < 0.005) or
                    (abs(other.end_x - ax) < 0.005 and abs(other.end_y - ay) < 0.005)):
                result.append(other)
        return result

    # A RESTORE re-lands copper that was on the board before its rip, as it
    # was (#2093), so neither the weld nor the dead-end prune below touches
    # it, as the #658 pack above does not. Both are meant for a fresh route:
    # a restored net's copper may be incomplete by design (a pre-existing net
    # that was partly routed on the input has dead ends), and pruning it lost
    # the input segments the restore reported back -- the #220 strip then,
    # correctly, took them out of the file too. A route this run committed
    # was welded and pruned when it was first committed.
    _fresh = trace_event != 'restore'
    kept_segments = []
    for seg in cleaned_segments:
        if not _fresh or seg_len(seg) > 0.01:
            kept_segments.append(seg)
            continue
        start_touch = touching(seg, seg.start_x, seg.start_y)
        end_touch = touching(seg, seg.end_x, seg.end_y)
        laid = [s for s in pcb_data.segments if s.net_id == seg.net_id and s.layer == seg.layer]
        met = {_rk3(x, y) for s in laid for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))}
        if (len(start_touch) != 1 or len(end_touch) != 1 or start_touch[0] is end_touch[0]
                or met & {_rk3(seg.start_x, seg.start_y), _rk3(seg.end_x, seg.end_y)}):
            # No simple chain of this route's own pieces (a junction, a T-tap,
            # copper of the net from before at one end), or a dangling
            # micro-stub: only the last goes.
            if not _put_back_joints(
                    laid + [s for s in cleaned_segments
                            if s.net_id == seg.net_id and s is not seg], [seg],
                    [v for v in [*new_vias, *pcb_data.vias] if v.net_id == seg.net_id],
                    pcb_data.pads_by_net.get(seg.net_id, []))[1]:
                kept_segments.append(seg)
            continue
        weld_x, weld_y = weld_point(seg, start_touch[0], end_touch[0])
        ends = ((seg.start_x, seg.start_y, start_touch[0]), (seg.end_x, seg.end_y, end_touch[0]))
        turned = max(aside(other, ax, ay, weld_x, weld_y) - aside(other) for ax, ay, other in ends)
        met_at = crossing(seg, start_touch[0], end_touch[0]) if turned > 0.001 else None
        flat = met_at is not None and aside(seg) <= 0.0005 and point_to_segment_distance(
            *met_at, seg.start_x, seg.start_y, seg.end_x, seg.end_y) > 0.0005
        if met_at is not None:
            weld_x, weld_y = met_at
        if flat or any(aside(other, ax, ay, weld_x, weld_y) > max(0.005, aside(other)) + 1e-9 for ax, ay, other in ends):
            kept_segments.append(seg)
            continue
        for ax, ay, others in ((seg.start_x, seg.start_y, start_touch),
                               (seg.end_x, seg.end_y, end_touch)):
            for other in others:
                if abs(other.start_x - ax) < 0.005 and abs(other.start_y - ay) < 0.005:
                    other.start_x, other.start_y = weld_x, weld_y
                if abs(other.end_x - ax) < 0.005 and abs(other.end_y - ay) < 0.005:
                    other.end_x, other.end_y = weld_x, weld_y
    cleaned_segments = kept_segments

    # Per-commit dead-end prune (issue #84): drop this route's own dead-end spurs
    # so the dead copper is not left on the board to block following routes. Only
    # the segments being added are prunable; the net's copper already on the board
    # anchors junctions/escapes but is not removed here (the final sweep handles
    # board-wide settle). collapse_appendices is gone (its short-spur half in
    # #148, its self-intersection half in #159, see above); this unwinds
    # dead-end spurs and chains via prune_dead_end_segments.
    all_zones = getattr(pcb_data, 'zones', []) or []
    pruned_segments = []
    for net_id in (net_ids if _fresh else ()):
        net_new = [s for s in cleaned_segments if s.net_id == net_id]
        if not net_new:
            continue
        anchor = [s for s in pcb_data.segments if s.net_id == net_id]
        net_vias = [v for v in new_vias if v.net_id == net_id]
        net_vias.extend([v for v in pcb_data.vias if v.net_id == net_id])
        net_pads = pcb_data.pads_by_net.get(net_id, [])
        net_zones = [z for z in all_zones if z.net_id == net_id]
        _zcv2 = None
        _zfa2 = None
        if net_zones:
            from check_connected import make_real_fill_validator
            _fvb2 = {}
            _zcv2 = make_real_fill_validator(pcb_data, net_id,
                                             shared_buckets=_fvb2)
            _zfa2 = make_model_fill_anchor(
                pcb_data, net_id,
                fallback=make_real_fill_validator(pcb_data, net_id,
                                                  margin=0.02,
                                                  shared_buckets=_fvb2))
        kept_net, _ = _safe_prune_net(net_id, net_new, net_vias, net_pads, net_zones,
                                      zone_credit_validator=_zcv2,
                                      fill_anchor_validator=_zfa2,
                                      anchor_segments=anchor, aggressive=False,
                                      pcb_data=pcb_data)
        pruned_segments.extend(kept_net)
    if _fresh:
        cleaned_segments = pruned_segments

    # A result's copper must appear on the board EXACTLY ONCE. This is the one
    # choke point every path uses to commit a result (initial route, retry,
    # swap, and rip_up_reroute's trace_event='restore'), and the restore/retry
    # paths hand back a saved result whose objects can still be on the board --
    # appending them again puts the SAME object in the list twice. That is
    # always a bug: the write model holds the object once, so the BOARD ledger
    # reports phantom board-only copper; obstacles get double-stamped (the
    # #208/#309 ref-count class); and gates treating pcb_data.segments as a
    # node set are defeated (#195). ulx3s shipped it -- FPDI_D0+ with a
    # tripled segment entry and GN27 with a tripled via -- alongside "Dropped 2
    # superseded rip-reroute result(s) from the write-list".
    # Identity, not geometry: two DISTINCT objects of equal geometry are two
    # real pieces of copper and both belong.
    _have_s = {id(s) for s in pcb_data.segments}
    for seg in cleaned_segments:
        if id(seg) in _have_s:
            continue
        _have_s.add(id(seg))
        seg._laid = pcb_data._copper_epoch, copper_geometry(seg)    # rip_up_reroute.pair_stood_so
        pcb_data.segments.append(seg)
    _have_v = {id(v) for v in pcb_data.vias}
    for via in result.get('new_vias') or ():
        if id(via) in _have_v:
            continue
        _have_v.add(id(via))
        via._laid = pcb_data._copper_epoch, copper_geometry(via)
        pcb_data.vias.append(via)
    # Update result so output file also gets cleaned segments
    result['new_segments'] = cleaned_segments
    adopt_restored_stubs(pcb_data, result)
    if getattr(pcb_data, '_route_trace', None) is not None:     # the movie's record
        from route_trace import record
        record(pcb_data, cleaned_segments, result.get('new_vias') or [], result, trace_event)


def adopt_restored_stubs(pcb_data: PCBData, result: dict) -> None:
    """Give the escape stubs a terminal restore put back (#468's 'stub'
    verdict, `rip_restore.try_terminal_restore`) to the result committed for
    their net.

    Those stubs are copper this run laid, put back on the board alone, so the
    net's later route can start from them. No result owns them, and the board
    keeps only copper a result owns: the copper sync
    (`routing_common.sync_pcb_data_segments`) drops them, and the writer
    never writes them. So a net re-routed from its stub shipped open
    at the stub, after every in-run check had graded it connected.

    A stub joins the result whose commit makes the net NEED it: the net's
    copper on the board joins its pads into fewer pieces with the stub than
    without it, so a pad is reached only through the stub. A stub the net
    does not need yet stays on record for a later commit: a result's copper
    is read as one connected tree (Phase 3 seeds its taps from it), so a stub
    at a pad the route has not reached yet, in its result, would make that
    pad read as reached and its tap would never be laid. A stub at a pad the
    route reaches by itself is redundant copper, and is not shipped, as
    before. A stub the result already carries (a restore of the saved route
    the stub came from) is only released."""
    ledger = getattr(pcb_data, '_stub_restores', None)
    if not ledger:
        return
    nets = ({s.net_id for s in result.get('new_segments') or ()}
            | {v.net_id for v in result.get('new_vias') or ()})
    have = {id(o) for k in ('new_segments', 'new_vias')
            for o in result.get(k) or ()}
    on_board = {id(o) for o in pcb_data.segments} | {id(o) for o in pcb_data.vias}
    for net_id in sorted(nets):
        held = [o for o in ledger.pop(net_id, ())
                if id(o) not in have and id(o) in on_board]
        if not held:
            continue
        needed = _stubs_net_needs(pcb_data, net_id, held)
        for o in needed:
            have.add(id(o))
            key = 'new_segments' if hasattr(o, 'start_x') else 'new_vias'
            result[key] = list(result.get(key) or []) + [o]
        rest = [o for o in held if id(o) not in have]
        if rest:
            ledger[net_id] = rest


def _stub_chains(held: list) -> list:
    """`held` split into chains: segments and vias that meet end to end (a
    stub as the restore cut it from one route: pad, track, via, track)."""
    def ends(o):
        if hasattr(o, 'start_x'):
            return ((o.start_x, o.start_y), (o.end_x, o.end_y))
        return ((o.x, o.y),)
    parent = list(range(len(held)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for i, a in enumerate(held):
        for j in range(i):
            if any(abs(p[0] - q[0]) < 1e-3 and abs(p[1] - q[1]) < 1e-3
                   for p in ends(a) for q in ends(held[j])):
                parent[root(i)] = root(j)
    chains = {}
    for i, o in enumerate(held):
        chains.setdefault(root(i), []).append(o)
    return list(chains.values())


def _stubs_net_needs(pcb_data: PCBData, net_id: int, held: list) -> list:
    """The stub chains of `held` (copper of `net_id` on the board) without
    which the net's copper joins its pads into more pieces; [] when the net
    does not need them. A chain is taken or left whole, so a stub ships as
    the restore put it back."""
    pads = pcb_data.pads_by_net.get(net_id, [])
    if len(pads) < 2:
        return []
    from check_connected import check_net_connectivity
    held_ids = {id(o) for o in held}
    segs = [s for s in pcb_data.segments
            if s.net_id == net_id and id(s) not in held_ids]
    vias = [v for v in pcb_data.vias
            if v.net_id == net_id and id(v) not in held_ids]
    zones = [z for z in getattr(pcb_data, 'zones', None) or ()
             if z.net_id == net_id]

    def pieces(extra):
        r = check_net_connectivity(
            net_id, segs + [o for o in extra if hasattr(o, 'start_x')],
            vias + [o for o in extra if not hasattr(o, 'start_x')],
            pads, zones, tolerance=0.02, pcb_data=pcb_data)
        return r.get('num_components') or 0

    with_all = pieces(held)
    if pieces([]) <= with_all:
        return []
    keep = _stub_chains(held)
    for chain in list(keep):
        trial = [c for c in keep if c is not chain]
        if pieces([o for c in trial for o in c]) <= with_all:
            keep = trial
    return [o for c in keep for o in c]


def drop_phantom_copper(results, pcb_data: PCBData,
                        original_segment_ids=None,
                        original_via_ids=None) -> Tuple[int, int]:
    """Reconcile the write-list and the board in BOTH directions (issue #133 /
    #319 restructure).

    Direction 1 -- write-list entries not on the board ("phantoms"): a result's
    ``new_segments`` / ``new_vias`` hold the SAME objects that
    ``add_route_to_pcb_data`` appended to ``pcb_data``; ``remove_route_from_pcb_data``
    drops those objects when a net is ripped. But a result snapshot taken before a
    rip-reroute can keep referencing copper that was later ripped and not restored
    (e.g. a multipoint net's ``completed_result``, built before ``try_phase3_ripup``
    ripped that net's own main route out from under it, is still committed). The
    output is written from these results, so the phantom copper lands on the board --
    including a DIFFERENT-net via at a cell another net legitimately took while this
    net was ripped, an un-manufacturable drill-on-drill short (issue #133:
    EPHY_TX_N / EPHY_RX_P escape vias).

    Direction 2 -- board copper this run created that no result references
    ("orphans", only when ``original_segment_ids``/``original_via_ids`` identify
    the input-file copper): rip/reroute and superseded-result drops can leave a
    routed sliver in pcb_data whose result was discarded, so it will never be
    written. Passes and connectivity gates reading pcb_data would reason about
    copper the file won't have (the glasgow P1 phantom-success class; surfaced
    by the KICAD_BOARD_LEDGER audit as a board-only /DRAM_VDDQ sliver on
    sechzig). Remove it from pcb_data so board == write model.

    Membership is by object identity, so a re-cleaned or re-placed object (same
    position, different object) is never confused with the ripped one, and live
    copper is never dropped. Mutates results and pcb_data in place; returns
    ``(phantom_segments_dropped, phantom_vias_dropped)``.
    """
    board_segs = {id(s) for s in pcb_data.segments}
    board_vias = {id(v) for v in pcb_data.vias}
    phantom_segs = phantom_vias = 0
    for r in results:
        segs = r.get('new_segments')
        if segs:
            kept = [s for s in segs if id(s) in board_segs]
            phantom_segs += len(segs) - len(kept)
            r['new_segments'] = kept
        vias = r.get('new_vias')
        if vias:
            kept = [v for v in vias if id(v) in board_vias]
            phantom_vias += len(vias) - len(kept)
            r['new_vias'] = kept

    if original_segment_ids is not None:
        emitted = {id(s) for r in results for s in (r.get('new_segments') or [])}
        orphan = [s for s in pcb_data.segments
                  if id(s) not in original_segment_ids and id(s) not in emitted]
        if orphan:
            _oids = {id(s) for s in orphan}
            pcb_data.segments = [s for s in pcb_data.segments if id(s) not in _oids]
            print(f"Dropped {len(orphan)} orphan routed segment(s) from the board "
                  f"(rip/reroute copper no result references)")
    if original_via_ids is not None:
        emitted_v = {id(v) for r in results for v in (r.get('new_vias') or [])}
        orphan_v = [v for v in pcb_data.vias
                    if id(v) not in original_via_ids and id(v) not in emitted_v]
        if orphan_v:
            _ovids = {id(v) for v in orphan_v}
            pcb_data.vias = [v for v in pcb_data.vias if id(v) not in _ovids]
            print(f"Dropped {len(orphan_v)} orphan routed via(s) from the board")
    return phantom_segs, phantom_vias


def _seg_rip_sig(seg):
    p1 = (round(seg.start_x, POSITION_DECIMALS), round(seg.start_y, POSITION_DECIMALS))
    p2 = (round(seg.end_x, POSITION_DECIMALS), round(seg.end_y, POSITION_DECIMALS))
    if p1 > p2:
        p1, p2 = p2, p1
    return (p1, p2, seg.layer, seg.net_id)


def _via_rip_sig(via):
    return (round(via.x, POSITION_DECIMALS), round(via.y, POSITION_DECIMALS), via.net_id)


def remove_route_from_pcb_data(pcb_data: PCBData, result: dict) -> None:
    """Remove routed segments and vias from PCB data (for rip-up and reroute).

    Removal is by OBJECT IDENTITY: a result's ``new_segments``/``new_vias``
    hold the same objects ``add_route_to_pcb_data`` appended, and removing by
    geometry signature instead destroyed INPUT-file originals whenever a
    reroute retraced an existing span exactly (grid twins). Ripping such a net
    then severed its pre-existing copper for good -- the #134-refused restore
    never returned it, and the #220 stale strip mirrored the loss into the
    output (issue #389: neo6502 GPIO5's input branch, leaving its U7 island
    stranded behind a grazing partial reroute).

    For robustness against callers holding copies, any to-remove object NOT
    found on the board by identity falls back to a signature match -- bounded
    to ONE removal per requested object (never every twin) and scanned
    newest-first, so this-run copper is preferred over an input original.
    """
    # Copper epoch (rescue map cache): rips invalidate cached maps too.
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    segments_to_remove = result.get('new_segments', [])
    vias_to_remove = result.get('new_vias', [])

    if not segments_to_remove and not vias_to_remove:
        return
    if getattr(pcb_data, '_route_trace', None) is not None:     # the movie's record
        from route_trace import record
        record(pcb_data, segments_to_remove, vias_to_remove, result, 'rip')

    if segments_to_remove:
        remove_ids = {id(s) for s in segments_to_remove}
        found_ids = set()
        kept = []
        for seg in pcb_data.segments:
            if id(seg) in remove_ids:
                found_ids.add(id(seg))
                seg._ripped = pcb_data._copper_epoch, copper_geometry(seg)  # rip_up_reroute.pair_stood_so
            else:
                kept.append(seg)
        missing = [s for s in segments_to_remove if id(s) not in found_ids]
        if missing:
            want = {}
            for s in missing:
                sig = _seg_rip_sig(s)
                want[sig] = want.get(sig, 0) + 1
            kept_rev = []
            for seg in reversed(kept):
                sig = _seg_rip_sig(seg)
                # a look-alike never stands in for KiCad-locked copper (#1261)
                if want.get(sig, 0) > 0 and not is_immutable_copper(seg):
                    want[sig] -= 1
                else:
                    kept_rev.append(seg)
            kept = kept_rev[::-1]
        pcb_data.segments = kept

    if vias_to_remove:
        remove_via_ids = {id(v) for v in vias_to_remove}
        found_via_ids = set()
        kept_vias = []
        for via in pcb_data.vias:
            if id(via) in remove_via_ids:
                found_via_ids.add(id(via))
                via._ripped = pcb_data._copper_epoch, copper_geometry(via)
            else:
                kept_vias.append(via)
        missing_vias = [v for v in vias_to_remove if id(v) not in found_via_ids]
        if missing_vias:
            want_v = {}
            for v in missing_vias:
                sig = _via_rip_sig(v)
                want_v[sig] = want_v.get(sig, 0) + 1
            kept_rev = []
            for via in reversed(kept_vias):
                sig = _via_rip_sig(via)
                if want_v.get(sig, 0) > 0 and not _locked(via):
                    want_v[sig] -= 1
                else:
                    kept_rev.append(via)
            kept_vias = kept_rev[::-1]
        pcb_data.vias = kept_vias


def remove_net_from_pcb_data(pcb_data: PCBData, net_id: int) -> Tuple[List[Segment], List[Via]]:
    """Remove all segments and vias for a net from pcb_data.

    This is a simpler alternative to remove_route_from_pcb_data() when you want
    to remove an entire net rather than specific segments/vias.

    Args:
        pcb_data: PCB data structure to modify
        net_id: Net ID to remove

    Returns:
        (removed_segments, removed_vias) - the removed elements for potential restoration
    """
    # Copper GRAPHICS (#337) are immutable input copper: the writer cannot
    # strip a gr_line from the file, so ripping them from pcb_data would break
    # board==file and a later restore would DUPLICATE them as (segment) copies.
    removed_segments = [s for s in pcb_data.segments
                        if s.net_id == net_id and not getattr(s, 'graphic', False)]
    removed_vias = [v for v in pcb_data.vias if v.net_id == net_id]

    pcb_data.segments = [s for s in pcb_data.segments
                         if s.net_id != net_id or getattr(s, 'graphic', False)]
    pcb_data.vias = [v for v in pcb_data.vias if v.net_id != net_id]

    return removed_segments, removed_vias


def restore_net_to_pcb_data(pcb_data: PCBData, segments: List[Segment], vias: List[Via]) -> None:
    """Restore previously removed segments and vias to pcb_data.

    Args:
        pcb_data: PCB data structure to modify
        segments: Segments to restore
        vias: Vias to restore
    """
    pcb_data.segments.extend(segments)
    pcb_data.vias.extend(vias)
