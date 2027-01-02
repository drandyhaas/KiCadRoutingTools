"""Last-chance per-net fine-parameter rescue pass (issues #331 / #371).

Runs at the very end of batch_route, after the main loop, the rip-up ladder,
the reroute loop, Phase 3 tap completion and the #134 recovery have all had
their shot. Any net still failed outright (no result) or partially connected
(failed pads) gets a SCOPED retry at finer parameters:

  rung 0   - the run's own width/clearance at a finer grid (pure grid-
             resolution failures route cleanly here: rp2350_fpga_eensy
             /T8F49I2X/R failed at 0.05 and routed at 0.025 unchanged)
  rung 1.. - fab-floor track width with the clearance stepped down from
             nominal toward the fab floor (#371: the neck-down ladder was
             power-net-only; a below-layer-width retry gains nothing on the
             shared obstacle map because its inflation is baked at the layer
             width, so the neck-down needs this rebuilt scoped map anyway)
             A power net keeps its requested width on these rungs and is
             necked to the fab-floor width only where that width is blocked
             (#1033), as the main router does.

Design constraints (#331/#371 review):
  - NO rip-up here: the rescue routes through free space only, and each
    committed edge is verified to reduce the net's component count on the
    real board (else it is removed again) - a failed rescue leaves the
    board untouched.
  - Scoped, never board-global: a fresh obstacle map is built on a small
    window around the remaining GAP (the #329/#134 partial restores mean
    the gap is usually a short missing link, not the whole net).
    Board-global 0.025 is ~9M cells/layer and would exhaust memory. The
    compute limits (grid, window margin, cell budget, max attempts) are
    the RESCUE_* constants in routing_defaults. Gap LENGTH is deliberately
    unbounded (#516): the cell budget is what bounds compute — a longer
    gap gets a coarser grid, not a bigger search. A WIDE net's rung is
    bounded the same way (RESCUE_MAX_MARGIN_CELLS, _bound_rung_margin): its
    width rides the search as a track margin whose cost grows with its
    square, so a rung whose margin is too wide gets a coarser grid -- never
    coarser than the run's own.
  - A part shut in on the rescue's grid is asked once more at half that grid
    (_attempt_edge's half_grid): its one way out may lie between two of the
    grid's points.
  - A gap with no way in its own square window is asked once more in the
    window the cell budget leaves at the finest grid (_attempt_edge's
    fit_gap): a part walled in by the copper round it has its way out where
    the walls open, which may lie past the square's edge however near the
    rest of its net stands. That way may run far from its gap: it is kept
    only if no other net is left in more parts (a pad cut off its pour).
  - A far way (the far window's, or a move's) is kept only where it closes
    its net: its ground lies past its gap, where other nets' ways lie, and a
    join that leaves its net open leaves the net to every later pass all the
    same. A net's gaps are all asked in their own windows first; its far asks
    after them are one transaction, undone unless the net ends whole.
  - Always on, no flags: lives inside batch_route so the CLI and the GUI
    plugin share it (CLAUDE.md parity rule). Set KICAD_NET_RESCUE=0 to
    disable for A/B debugging.
  - Every below-nominal clearance actually routed is recorded in the
    clearance ledger, so check_drc grades at the true floor (#226).
"""

import env_knobs
import contextlib
import math
import os
import collections as _c
from collections import OrderedDict
import time
from dataclasses import fields, replace
from typing import Dict, List, Optional, Tuple

import edge_descent
import mask_openings
import routing_defaults as defaults
from area_clearance import at_its_width
from geometry_utils import UnionFind
from routing_config import own_net_hole_spacing
from routing_state import record_net_event
from terminal_colors import RED, GREEN, YELLOW, RESET
from keep_away import stamp_keep_away   # #1146
from progress_stages import tick, ticking


# ---------------------------------------------------------------------------
# NOTE: the PCBData annotations below are STRINGS on purpose. net_rescue does
# not import PCBData at module level (it imports Segment/Via lazily INSIDE a
# function to avoid an import cycle), and Python evaluates annotations at `def`
# time before 3.14. So a bare `pcb_data: PCBData` here raises NameError the
# moment this module is imported under KiCad's bundled python -- 3.9.13, where
# annotations are eager -- while passing silently on the CLI's 3.14, where
# PEP 649 makes them lazy. That asymmetry took GUI signal routing to ZERO copper
# while the CLI stayed perfect (#805 parity regression, f2100875).
#
# #666 would-short guard helpers, ported verbatim from bus622-take2's
# bus_terminal.py (c3725b31). That module does not exist on main, and the guard
# below is the portable half of that commit -- its other half (an unyield
# refcount leak) lives in bus_terminal and has no counterpart here; the SAME
# bug class on main was fixed separately in single_ended_loop._stub_swap_rescue.
#
# Ported rather than re-expressed with main's _seg_foreign_*_dist helpers: those
# are POINT-based for pads, so rebuilding the leg check on them would change the
# guard's semantics. Verbatim keeps the behaviour the branch measured.
def _pt_seg_d(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - x1) * dx
                                               + (py - y1) * dy) / L2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def _seg_seg_d(x1, y1, x2, y2, u1, v1, u2, v2):
    """Segment-segment distance, 0 when they properly intersect.
    Endpoint distances alone are BLIND to a crossing (two legs crossed
    mid-span with every endpoint 0.5mm clear -- shipped an F.Cu short,
    h1_8 SA10xSDQ5)."""
    d1x, d1y = x2 - x1, y2 - y1
    d2x, d2y = u2 - u1, v2 - v1
    denom = d1x * d2y - d1y * d2x
    if abs(denom) > 1e-12:
        t = ((u1 - x1) * d2y - (v1 - y1) * d2x) / denom
        s = ((u1 - x1) * d1y - (v1 - y1) * d1x) / denom
        if 0.0 <= t <= 1.0 and 0.0 <= s <= 1.0:
            return 0.0
    return min(_pt_seg_d(u1, v1, x1, y1, x2, y2),
               _pt_seg_d(u2, v2, x1, y1, x2, y2),
               _pt_seg_d(x1, y1, u1, v1, u2, v2),
               _pt_seg_d(x2, y2, u1, v1, u2, v2))


def _leg_clear(pcb_data: "PCBData", pts: List[Tuple[float, float]],
               layer: str, width: float, clearance: float,
               net_id: int, config=None) -> bool:
    """Exact clearance check of the leg polyline against real geometry --
    the fanout _seg_conflict pattern, standalone over pcb_data. Foreign
    pads (their true shape radius for circles, circumscribed for rects),
    foreign same-layer segments, and all via barrels are checked; own-net
    copper and pads are exempt (the leg lands ON the own ball).

    With a `config`, each foreign item is priced at the clearance check_drc
    grades the pair at on `layer` (#1136: `config.pair_clearance` /
    `pad_pair_clearance_before_override`), starting from `clearance`; without
    one, at `clearance`."""
    hw = width / 2.0
    if config is None or config.pair_clearance_inert():
        def _pad_c(p):
            return clearance

        def _cu_c(other_net, kind):
            return clearance
    else:
        def _pad_c(p):
            return config.pad_pair_clearance_before_override(
                p, net_id, layer, base=clearance)

        def _cu_c(other_net, kind):
            return config.pair_clearance(net_id, other_net, layer, kind=kind,
                                         base=clearance)
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        for fp in pcb_data.footprints.values():
            for p in fp.pads:
                if p.net_id == net_id:
                    continue
                if getattr(p, 'drill', 0):
                    r = max(p.size_x, p.size_y) / 2.0
                elif layer in p.layers:
                    if p.shape == 'circle':
                        r = p.size_x / 2.0
                    else:
                        r = math.hypot(p.size_x, p.size_y) / 2.0
                else:
                    continue
                if _pt_seg_d(p.global_x, p.global_y, x1, y1, x2, y2) \
                        < r + hw + _pad_c(p) - 1e-6:
                    return False
        for s in pcb_data.segments:
            if s.net_id == net_id or s.layer != layer:
                continue
            if _seg_seg_d(x1, y1, x2, y2, s.start_x, s.start_y,
                          s.end_x, s.end_y) \
                    < s.width / 2.0 + hw + _cu_c(s.net_id, 'track') - 1e-6:
                return False
        for v in pcb_data.vias:
            if v.net_id == net_id:
                continue
            if _pt_seg_d(v.x, v.y, x1, y1, x2, y2) \
                    < v.size / 2.0 + hw + _cu_c(v.net_id, 'layer') - 1e-6:
                return False
    return True


def _via_site_clear(pcb_data: "PCBData", x: float, y: float, config,
                    net_id: int) -> bool:
    """Exact via-landing check for a planned dive pocket: the via's
    copper pad must clear foreign copper on BOTH outer layers, and its
    drill must keep hole-to-hole distance from every foreign drill
    (vias and thru/NPTH pads). Own-net copper is exempt (the dive
    starts on the own ball's jog). Each foreign item's copper is priced
    at the clearance check_drc grades the pair at (#1136): the stack
    against a via, the track's layer against a track, the copper the two
    share against a pad; `config.clearance` on a board that declares no
    class and no .kicad_dru rule."""
    vr = (getattr(config, 'via_size', 0.6) or 0.6) / 2.0
    vd = (getattr(config, 'via_drill', 0.3) or 0.3) / 2.0
    h2h = getattr(config, 'hole_to_hole_clearance', 0.2) or 0.2
    h2h_own = own_net_hole_spacing(config) or 0.2
    clr = config.clearance
    _inert = config.pair_clearance_inert()
    for v in pcb_data.vias:
        d = math.hypot(x - v.x, y - v.y)
        if v.net_id != net_id:
            if d < vr + v.size / 2.0 + config.pair_clearance(
                    net_id, v.net_id, kind='stack'):
                return False
        # #671: the DRILL check is NOT net-aware. Copper clearance is exempt
        # between same-net items -- two barrels of one net may touch -- but a
        # hole-to-hole minimum is a mechanical fab rule and applies to every
        # pair of drills on the board. _via_drill_exclusion_radius states the
        # same rule in single_ended_routing: "same-net vias may touch copper but
        # not drills". Skipping same-net vias here let a rescue via land inside
        # hole-to-hole of its OWN net's barrel, which KiCad flags.
        if d < vd + (v.drill or 0.0) / 2.0 + (h2h_own if v.net_id == net_id else h2h):
            return False
    for fp in pcb_data.footprints.values():
        for p in fp.pads:
            # Drill hole-to-hole first: same rule as the vias above, so an
            # own-net THT pad's hole constrains this via too (#671).
            if p.drill and p.drill > 0:
                hx = p.hole_x if p.hole_x is not None else p.global_x
                hy = p.hole_y if p.hole_y is not None else p.global_y
                if math.hypot(x - hx, y - hy) < vd + p.drill / 2.0 + h2h:
                    return False
            if p.net_id == net_id:
                continue
            if p.pad_type == 'np_thru_hole':
                continue
            dx = max(abs(x - p.global_x) - p.size_x / 2.0, 0.0)
            dy = max(abs(y - p.global_y) - p.size_y / 2.0, 0.0)
            if math.hypot(dx, dy) < vr + (
                    clr if _inert else
                    config.pad_pair_clearance_before_override(p, net_id)):
                return False
    for s in pcb_data.segments:
        if s.net_id == net_id:
            continue
        vx, vy = s.end_x - s.start_x, s.end_y - s.start_y
        L2 = vx * vx + vy * vy
        t = 0.0 if L2 < 1e-12 else max(
            0.0, min(1.0, ((x - s.start_x) * vx
                           + (y - s.start_y) * vy) / L2))
        d = math.hypot(x - (s.start_x + t * vx),
                       y - (s.start_y + t * vy))
        if d < vr + s.width / 2.0 + config.pair_clearance(
                net_id, s.net_id, s.layer):
            return False
    return True


def _drills_too_close(vias, hole_to_hole: float) -> bool:
    """True if any two of `vias` sit inside the drill hole-to-hole minimum
    of each other (#1070). Net-blind like the rule: every pair of holes."""
    h2h = hole_to_hole or 0.0
    if h2h <= 0:
        return False
    for i in range(len(vias)):
        a = vias[i]
        for b in vias[i + 1:]:
            if (math.hypot(a.x - b.x, a.y - b.y)
                    < ((a.drill or 0.0) + (b.drill or 0.0)) / 2.0 + h2h):
                return True
    return False


def escape_has_routable_layer(pad, config) -> bool:
    """Whether a #666 escape for `pad` could join two layers this run routes.

    An escape lays its dogbone trace on the pad's own layer and a via whose
    only purpose is ANOTHER layer. A run restricted by --layers carries the
    board's other copper layers in `config.layers` at FORBIDDEN cost (< 0):
    they block, and a through via may span them, but nothing is routed on
    them. So when the pad's layer is forbidden, or is the only routable
    layer, an escape can only lay copper whose purpose is a forbidden layer:
    the via reaches no routed copper, and the failed net it was laid for
    ships it (#1260: `--layers F.Cu` left a via-in-pad down to B.Cu on each
    of SIG's pads). A through via between two routable layers that happens
    to span a forbidden one is still allowed."""
    from net_queries import expand_pad_layers
    routable = {l for l, c in zip(config.layers, config.get_layer_costs())
                if c >= 0}
    own = set(expand_pad_layers(pad.layers or [], list(config.layers)))
    return bool(own & routable) and bool(routable - own)


def _withdraw_unused_escapes(pcb_data, net_id, tap_results, config,
                             with_traces=False):
    """The #666 escape vias a net did not use, taken back out.

    An escape is laid BEFORE the gap routes, so they can start from a via
    with every layer; when the route that closed the net reached the pad on
    the pad's own layer instead, the escape via joins nothing across layers
    -- KiCad's via_dangling: its net's copper (tracks, pads, zones, its own
    dogbone trace included) reaches it on at most one layer -- and no cleanup
    pass removes it: the sweeps prune dead-end SEGMENTS and the vias those
    free, and a via in its pad has no segment of its own. Only the VIA goes
    here; a dogbone trace it leaves dead-ended is an ordinary dead end, which
    the post-route sweep prunes on a complete net. While the net is still
    open every escape is kept on purpose (the terrain later passes start
    from), so this runs once the net is whole -- or, #1778, once the rescue
    has ended with the net no better than it found it: terrain that bought
    nothing ships as a dangling via, and the next rescue of the net finds the
    pad bare again and lays the escape anew if it is wanted. A via whose
    removal would split the net further stays. `with_traces` also takes out
    the escape's own dogbone trace (the open-net case: no sweep prunes a
    dead end on a net that is not whole)."""
    from pcb_modification import _via_support_layers, bump_copper_epoch
    kept = []
    for r in tap_results:
        parts = _net_component_info(pcb_data, net_id)[0]
        segs = [x for x in pcb_data.segments if x.net_id == net_id]
        pads = pcb_data.pads_by_net.get(net_id, [])
        zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
                 if z.net_id == net_id]
        dangling = {id(v) for v in r.get('new_vias', [])
                    if len(_via_support_layers(v, segs, pads, zones,
                                               config.layers)) <= 1}
        if not dangling:
            kept.append(r)
            continue
        before = pcb_data.vias
        before_segs = pcb_data.segments
        pcb_data.vias = [v for v in pcb_data.vias if id(v) not in dangling]
        traces = ({id(x) for x in r.get('new_segments', [])}
                  if with_traces else set())
        if traces:
            pcb_data.segments = [x for x in pcb_data.segments
                                 if id(x) not in traces]
        bump_copper_epoch(pcb_data)
        if _net_component_info(pcb_data, net_id)[0] > parts:
            pcb_data.vias = before                     # it was needed
            pcb_data.segments = before_segs
            bump_copper_epoch(pcb_data)
            kept.append(r)
            continue
        print(f"    bare-ball escape via withdrawn: it joins nothing across "
              f"layers ({len(dangling)} via(s)) (#666)")
        r = dict(r, new_vias=[v for v in r.get('new_vias', [])
                              if id(v) not in dangling],
                 new_segments=[x for x in r.get('new_segments', [])
                               if id(x) not in traces])
        if r['new_segments'] or r['new_vias']:
            kept.append(r)
    return kept


def _on_board_pads(pcb_data, net_id):
    """The net's pads less those `make_off_board_test` puts off the board
    (#291: what `connectivity.drop_off_board_pads` drops from every routing
    endpoint set). The off-board set is read once per board."""
    off = getattr(pcb_data, '_off_board_pad_ids', None)
    if off is None:
        from check_drc import make_off_board_test
        test = make_off_board_test(pcb_data.board_info)
        off = frozenset() if test is None else frozenset(
            id(p) for pads in pcb_data.pads_by_net.values() for p in pads
            if test(p.global_x, p.global_y))
        pcb_data._off_board_pad_ids = off
    return [p for p in pcb_data.pads_by_net.get(net_id, []) if id(p) not in off and not getattr(p, 'landing', '')]


class _Parts(dict):
    """A net's parts, {component id -> [(x, y), ...]} (_net_component_info's comp_points), and by `rows` the same points
    with the layer their copper is on: {component id -> {(x, y, layer name)}}, x and y rounded to 3 places, the layer
    None for copper on every layer. Two parts can stand at one point, a pad on the top and a track on the back."""

    def __init__(self):
        super().__init__()
        self.rows = {}

    def add(self, cid, x, y, layers=(None,)):
        self.rows.setdefault(cid, set()).update((round(x, 3), round(y, 3), layer) for layer in layers)

    def island(self, cid):
        """the part's own points, as get_net_endpoints_anchor_split asks for them"""
        return self.rows.get(cid, set())


def _net_component_info(pcb_data, net_id):
    """Connected components of a net's pads+copper on the REAL board.

    Uses the authoritative overlap-aware connectivity graph (cap overlap,
    T-junctions, zones, via-in-pad all count - the same definition the final
    grading uses, #317). Returns (num_pad_components, comp_points, comp_pads):
      comp_points: {component id -> [(x, y), ...]} pad centers plus that
                   component's segment endpoints (candidate join points);
                   `island(id)` gives them with their layers (_Parts)
      comp_pads:   {component id -> [Pad, ...]}
    Copper-only islands (no pad) are not counted as components; a pad that
    cannot be tied to any copper gets its own unique (negative) component.
    """
    from check_connected import check_net_connectivity

    net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
    net_vias = [v for v in pcb_data.vias if v.net_id == net_id]
    net_zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
                 if z.net_id == net_id]
    # #291: an off-board pad is no part to join. Counted, it kept the net
    # open for the rescue, and a gap aimed at it ran its copper off the board.
    net_pads = _on_board_pads(pcb_data, net_id)

    res = check_net_connectivity(net_id, net_segments, net_vias, net_pads,
                                 net_zones, return_graph=True,
                                 pcb_data=pcb_data)
    graph = res.get('graph') or {}
    uf = UnionFind()
    for a, b in graph.get('edges', []):
        uf.union(a, b)

    pad_repr = graph.get('pad_index_repr', {})
    comp_points: Dict[int, List[Tuple[float, float]]] = _Parts()
    comp_pads: Dict[int, list] = {}
    next_unique = -1
    for idx, pad in enumerate(net_pads):
        rep = pad_repr.get(idx)
        if rep is not None:
            cid = uf.find(rep)
        else:
            cid = next_unique
            next_unique -= 1
        # #1279: a sense pad is never a join point (its branch joins the
        # net at the join pad only); it still counts toward its component.
        pts = comp_points.setdefault(cid, [])
        if not pad.sense:
            pts.append((pad.global_x, pad.global_y))
        comp_points.add(cid, pad.global_x, pad.global_y,
                        (None,) if '*.Cu' in pad.layers else pad.layers)
        comp_pads.setdefault(cid, []).append(pad)
    # Segment endpoints of PAD-bearing components are join points too (the
    # gap usually ends at a stub tip, not at the far pad - bitaxe RST_N's
    # remaining gap was 0.25mm off the pad while the trunk crossed the board).
    for si, seg in enumerate(net_segments):
        cid = uf.find(2 * si)  # segment i's endpoints are point ids 2i/2i+1
        if cid in comp_pads and not seg.sense:
            comp_points[cid].append((seg.start_x, seg.start_y))
            comp_points[cid].append((seg.end_x, seg.end_y))
            comp_points.add(cid, seg.start_x, seg.start_y, (seg.layer,))
            comp_points.add(cid, seg.end_x, seg.end_y, (seg.layer,))
    # #545 F11: the components' VIAS are join points too (graph-authoritative
    # membership, so via-in-pad-only islands and mid-track stitching vias
    # count). Without them _closest_pair measured pad-to-pad / endpoint-to-
    # endpoint only, overstating the true copper gap -- which inflates `half`
    # in _attempt_edge and makes _choose_grid pick a COARSER rescue grid,
    # the opposite of what a tight rescue wants. Vias only, per #545 scope
    # (no zone join points).
    for vidx, vpid in (graph.get('via_index_repr') or {}).items():
        cid = uf.find(vpid)
        if cid in comp_pads:
            try:
                _v = net_vias[vidx]
            except (IndexError, TypeError):
                continue
            if not _v.sense:
                comp_points[cid].append((_v.x, _v.y))
                comp_points.add(cid, _v.x, _v.y)
    return len(comp_pads), comp_points, comp_pads


def _gap_tries(parts):
    """The gap tries a net in `parts` parts is given: RESCUE_MAX_EDGES_PER_NET,
    or in a run that plans its nets together (KICAD_PLAN_TOGETHER) a count of the net's own, 2(k-1)
    for k parts -- each part but the main one joined once, and each asked
    once in vain. The fixed bound stops a 16-part rail at 8 parts with every
    try a join. 2(k-1) is never fewer than 8 from 5 parts up, and below 5
    parts the tries end by themselves first: between two joins each part is
    asked at most once (a gap that failed is not asked again), so a net of k
    parts is asked at most k(k-1)/2 times."""
    if env_knobs.RESCUE_BY_PARTS:
        return 2 * (parts - 1)
    return defaults.RESCUE_MAX_EDGES_PER_NET


def _main_component(comp_pads):
    """Deterministic 'biggest' component: most pads, ties by smallest id."""
    return sorted(comp_pads.items(), key=lambda kv: (-len(kv[1]), kv[0]))[0][0]


def _gap_key(pair, comp_points, cid):
    """What a gap is remembered by once it was asked in vain: its middle, and the layers the part `cid` stands on at its
    end of it. Two parts can stand at one point, a pad on either face: by the middle alone the second was never asked."""
    end = (round(pair[3], 3), round(pair[4], 3))
    return (round((pair[1] + pair[3]) / 2, 2), round((pair[2] + pair[4]) / 2, 2),
            frozenset(layer for x, y, layer in comp_points.island(cid) if (x, y) == end))


def _sampled(points, cap=300):
    if len(points) <= cap:
        return points
    step = len(points) // cap + 1
    return points[::step]


def _closest_pair(points_a, points_b):
    """(dist, ax, ay, bx, by) of the closest pair, or None.

    Sweep item 10 (#625 follow-up): the 300x300 scalar hypot double loop ran
    per rescue attempt pass (~1-3 s per shattered net). A squared-distance
    broadcast NOMINATES the minimal pairs (math.hypot rounds up to ~1 ULP
    apart from sqrt(dx*dx+dy*dy)); the winners are recomputed with hypot in
    the loop's row-major order, preserving the strict first-minimum
    tie-break -- returns byte-identical."""
    sa = _sampled(points_a)
    sb = _sampled(points_b)
    if not sa or not sb:
        return None
    import numpy as np
    A = np.asarray(sa, dtype=np.float64)
    B = np.asarray(sb, dtype=np.float64)
    dx = A[:, 0][:, None] - B[:, 0][None, :]
    dy = A[:, 1][:, None] - B[:, 1][None, :]
    d2 = dx * dx + dy * dy
    m = d2.min()
    cand = np.nonzero((d2 <= m + 8 * np.spacing(m)).ravel())[0]
    nb = len(sb)
    best = None
    for k in cand:
        ax, ay = sa[k // nb]
        bx, by = sb[k % nb]
        d = math.hypot(ax - bx, ay - by)
        if best is None or d < best[0]:
            best = (d, ax, ay, bx, by)
    return best


def _fp_value(v, keep, depth=0):
    """A hashable stand-in for a config or board value: scalars and small
    containers by value, anything else by identity. An object compared by
    identity is appended to `keep`, which the cache entry holds: while the
    entry lives the object cannot be freed, so no new object can take its
    address and pass for it (the #977 address reuse)."""
    if v is None or isinstance(v, (bool, int, float, str, bytes)):
        return v
    if depth < 3 and isinstance(v, (list, tuple)):
        return (type(v).__name__, len(v), tuple(_fp_value(x, keep, depth + 1) for x in v))
    if depth < 3 and isinstance(v, (set, frozenset)):
        return ('set', len(v), tuple(sorted((repr(_fp_value(x, keep, depth + 1)) for x in v))))
    if depth < 3 and isinstance(v, dict):
        return ('dict', len(v), tuple(sorted(((repr(k), _fp_value(x, keep, depth + 1))
                                              for k, x in v.items()), key=lambda t: t[0])))
    keep.append(v)
    return ('id', id(v))


_PAD_GETTERS: dict = {}


def _pad_content(pad, keep):
    """Every dataclass field of `pad` by value: its net, position, size,
    shape, layers, drill, clearance and copper polygons. An in-place edit
    (a net swap that keeps both pad lists, a pad moved through `global_x`)
    changes this, where the list's identity and length do not."""
    t = type(pad)
    get = _PAD_GETTERS.get(t)
    if get is None:
        import dataclasses
        import operator
        names = ([f.name for f in dataclasses.fields(t)] if dataclasses.is_dataclass(t)
                 else sorted(vars(pad)))
        get = _PAD_GETTERS[t] = (operator.attrgetter(*names) if len(names) > 1
                                 else (lambda p, _n=names[0]: (getattr(p, _n),)))
    vals = get(pad)
    return tuple(x if x is None or isinstance(x, (bool, int, float, str))
                 else _fp_value(x, keep, 1) for x in vals)


def _pads_digest(pads_by_net, keep):
    """Every pad by content. A pickle of the lists walks every field of every
    pad in C (a third of the field walk below on the largest example board);
    a pad that does not pickle falls back to the field walk. Equal content can
    pickle differently only where objects are shared differently, which costs
    a rebuild, never a stale base."""
    import hashlib
    import pickle
    try:
        return hashlib.blake2b(pickle.dumps(pads_by_net, protocol=5),
                               digest_size=20).digest()
    except Exception:
        return tuple((nid, tuple(_pad_content(p, keep) for p in lst))
                     for nid, lst in pads_by_net.items())


def _value_digest(obj, keep):
    """`obj` by content: a digest of its pickle, else the field walk."""
    import hashlib
    import pickle
    try:
        return hashlib.blake2b(pickle.dumps(obj, protocol=5), digest_size=20).digest()
    except Exception:
        return _fp_value(obj, keep)


def _branches_digest(branches, keep):
    """Sense branches by content. Attributes with a leading underscore are
    left out: a map build memoizes on the branch, which changes nothing."""
    if not branches:
        return None
    return _value_digest(
        [{k: v for k, v in vars(b).items() if not k.startswith('_')}
         if hasattr(b, '__dict__') else b for b in branches], keep)


def _non_copper_fingerprint(pcb, cfg):
    """What a no-net base depends on besides tracks and vias, as
    (config part, board part, keep): every config field; every pad by
    content; the copper-to-hole floor, the mask flag and the board's
    keep-outs by value; the footprints, zones, keep-out zones, nets and
    board_info by identity. `keep` holds every object compared by identity, so none of them
    can be freed and its address reused while the cache entry stands. A base
    carried to a new copper epoch (`rebase_no_net_map`) is stamped with copper
    only, so it is valid only while both parts are unchanged."""
    import dataclasses
    keep = []
    def _field(name, v):
        # The scoped install by what its stamps read (its routed groups), not
        # by identity: the own-requirement retry makes one per net, and nets
        # of one group then share a base.
        if name == 'scoped_clearance' and v is not None:
            fp = getattr(v, 'fingerprint', None)
            if fp is not None:
                return fp(cfg, keep)
        return _fp_value(v, keep)

    if dataclasses.is_dataclass(cfg):
        names = [f.name for f in dataclasses.fields(cfg)]
        c = tuple((n, _field(n, getattr(cfg, n, None))) for n in names)
        names = set(names)
    else:
        c, names = (), set()
    extra = tuple(sorted((k, _field(k, v)) for k, v in vars(cfg).items()
                         if k not in names))
    pads = _pads_digest(pcb.pads_by_net, keep)
    board_fp = []
    for k in ('footprints', 'zones', 'keepout_zones', 'nets', 'board_info'):
        obj = getattr(pcb, k, None)
        keep.append(obj)
        board_fp.append((k, id(obj), len(obj) if hasattr(obj, '__len__') else -1))
    # Read off the board rather than held in an object: the copper-to-hole
    # floor comes from the project file or, on the GUI, the live design
    # settings, and a step's writeback changes it between steps; the mask
    # flag and the keep-outs are set in place on the same board_info.
    from obstacle_map import resolve_hole_clearance
    bi = getattr(pcb, 'board_info', None)
    board_fp.append(('hole_floor', resolve_hole_clearance(pcb, cfg)))
    board_fp.append(('mask_keepouts', getattr(bi, 'mask_keepouts', None)))
    board_fp.append(('keepouts', _value_digest(getattr(bi, 'keepouts', None), keep)))
    return (c, extra), (pads, tuple(board_fp)), keep


# The longest terminal escalation ladder: up to three size rungs and the
# #1853 copper-clearance-alone rung (`_escalation_ladder`).
RESCUE_BASE_LRU = 4


def _evict_rescue_base(cache, clock):
    """Drop one base. First one no request used in the last
    2 * RESCUE_BASE_LRU (the board or config moved on; oldest first), else
    the one with the fewest hits, the newest among equals. A base the
    escalation shares across nets collects a hit per net; a base only one
    net's config can use (a power or impedance net, whose ladder pops it from
    the width maps, #2078) collects one, so it goes, the newcomer included,
    instead of a shared rung."""
    idle = [k for k, e in cache.items() if clock - e['used'] > 2 * RESCUE_BASE_LRU]
    if idle:
        victim = idle[0]
    else:
        victim = min(reversed(cache), key=lambda k: cache[k]['hits'])
    del cache[victim]


def _delta_rescue_map(pcb, cfg, net_id, net_clearances, key):
    """A board-global rescue map for `net_id` derived from a shared no-net base
    (`incremental_net_map`), or None where it cannot be: the escalation and the
    own-requirement retry try every failed net at the same copper, so one base
    build per (copper epoch, geometry, clearance floor, config) serves all of
    them and each net costs a stamp of its own copper instead of a whole-board
    build. The base and the lift records it set are cached together; a derived
    map is the exact map a fresh build returns (KICAD_NET_MAP_VERIFY=1 checks
    it)."""
    from obstacle_map import (build_base_obstacle_map, incremental_net_eligible,
                              incremental_net_map, net_map_clearance_floor,
                              DeltaIneligible, copper_snapshot, rebase_no_net_map,
                              _copper_delta)
    floor = net_map_clearance_floor(cfg, net_clearances, net_id)
    epoch = key[1]
    cfg_fp, board_fp, keep = _non_copper_fingerprint(pcb, cfg)
    # Without the epoch: a base from an earlier epoch is carried over by the
    # copper routed or ripped since (`rebase_no_net_map`) instead of rebuilt.
    # With the config: a config that differs (an escalation rung that pops
    # this net's width override) is a base of its own, never a replacement.
    bkey = (key[2:], floor, tuple(sorted((net_clearances or {}).items())), cfg_fp)
    cache = getattr(pcb, '_rescue_base_cache', None)
    if cache is None:
        cache = pcb._rescue_base_cache = OrderedDict()
    entry = cache.get(bkey)
    if entry is not None and entry['board'] != board_fp:
        # A pad, footprint, zone or keep-out that changed since the base was
        # built makes it a different board, which no copper delta carries over.
        if env_knobs.NET_MAP_VERIFY:
            _diff = [n for n, a, b in zip(('pads', 'board'), entry['board'], board_fp)
                     if a != b]
            print(f'  rescue base rebuilt: non-copper inputs changed ({", ".join(_diff)})')
        entry = None
    if (entry is not None and entry['epoch'] == epoch and entry['snap'] is not None
            and env_knobs.NET_MAP_VERIFY):
        # Same epoch, so the base is served as is: copper edited without
        # bump_copper_epoch would make every net's map stale.
        _rm, _add = _copper_delta(entry['snap'], copper_snapshot(pcb, entry['snap']))
        if any(_rm) or any(_add):
            raise AssertionError('rescue base: tracks or vias changed without '
                                 'bump_copper_epoch')
    if entry is not None and entry['epoch'] != epoch:
        old = entry
        entry = None
        if (old['base'] is not None and not any(old['records'])
                and incremental_net_eligible(pcb, cfg)):
            try:
                old['snap'] = rebase_no_net_map(old['base'], old['snap'], pcb, cfg,
                                                net_clearances=net_clearances,
                                                clearance_floor=floor)
                old['epoch'] = epoch
                entry = old
            except DeltaIneligible:
                pass
    if entry is None:
        base = records = snap = None
        if incremental_net_eligible(pcb, cfg):
            base = build_base_obstacle_map(pcb, cfg, [], net_clearances=net_clearances,
                                           _clearance_floor=floor)
            records = tuple(getattr(pcb, _k, None) for _k in _LIFT_KEYS)
            snap = copper_snapshot(pcb) if not any(records) else None
        entry = dict(base=base, records=records, snap=snap, epoch=epoch,
                     board=board_fp, keep=keep, hits=0, used=0)
        cache.pop(bkey, None)
        cache[bkey] = entry
    else:
        cache.move_to_end(bkey)
    clock = pcb._rescue_base_clock = getattr(pcb, '_rescue_base_clock', 0) + 1
    entry['hits'] += 1
    entry['used'] = clock
    # Each base is a whole-board map. Terminal escalation walks every net
    # through its whole ladder, so the cache holds one base per rung or each
    # net evicts the base the next net needs first. The entry in hand serves
    # this request even when it is the one evicted.
    while len(cache) > RESCUE_BASE_LRU:
        _evict_rescue_base(cache, clock)
    base, records = entry['base'], entry['records']
    if base is None:
        return None
    for _k, _v in zip(_LIFT_KEYS, records):
        setattr(pcb, _k, _v)
    try:
        out = incremental_net_map(base, pcb, cfg, net_id, net_clearances=net_clearances)
    except DeltaIneligible:
        return None
    return out


_LIFT_KEYS = ('_net_tie_lift', '_graphic_own_pad_lift', '_graphic_own_pad_via_lift')


def release_rescue_maps(pcb):
    """The maps kept for the rescues of PCB go (_pristine_rescue_map, _delta_rescue_map), eight of the whole board at the most: what comes after them
    changes its copper everywhere. On a large board they were a third of what the step held while its tracks were straightened. One that is wanted
    after all is built anew."""
    pcb._rescue_map_cache = pcb._rescue_base_cache = None


def _pristine_rescue_map(board, parent_pcb, cfg, net_id, net_clearances,
                         scope_key):
    """Per-board LRU of PRISTINE rescue obstacle maps (2026-08-14 profiling:
    826 of one orangecrab step's 830 base-map builds came from the rescue /
    terminal-escalation ladders rebuilding the same windows and rungs across
    rescue rounds and reconcile laps -- ~40% of the step's wall).

    Key = (net_id, scope, rung geometry, copper epoch). The epoch bumps at
    the two copper choke points (add/remove_route_to_pcb_data), so any
    commit or rip anywhere invalidates conservatively -- and the reconcile
    laps forward the SAME pcb_data object into the nested batch, so the
    cache survives lap boundaries. Both a HIT and a fresh build return
    clone_fresh() of the pristine map: per-attempt mutations (window fence,
    free-via seeding, same-net guards, router residue) never touch the
    cached copy, so cached-vs-built behavior is identical by construction.
    net_clearances stays OUT of the key deliberately: within one board's
    run (laps included) it is value-identical for a given net/rung -- the
    rung derivation drops only the rescued net's own entry, and net_id is
    in the key. Bounded LRU (escalation maps are board-global at fine
    grids); build cfg fields beyond the rung-varying five are constant
    within a pass by construction (_rescue_rungs / the escalation ladder
    vary exactly grid/clearance/track/via geometry, and the terminal
    escalation's last rung drops the hole rules, #1853).

    The clone it returns carries the #908 own-pad lift, applied here. The
    rescue is the one routing path that never reaches
    `prepare_obstacles_inplace` or `build_single_ended_obstacles`, so nothing
    else would take a footprint's own copper back off the pad it was drawn
    around, and the rescue -- the last chance a failed net gets -- would route
    against a sealed pad. The base build used to do it, because this map is
    built for a single net; it no longer lifts for anybody (#977), so the
    lift moved to the map that is actually routed on.
    (The rows are cached WITH the map rather than re-read from `board`: the
    build writes them onto the board object it was given, and a later build on
    another board object -- or another rung's, at a different via size -- would
    answer for the wrong map on a cache hit.)"""
    from obstacle_cache import open_overlaid_cells, overlaid_cells
    from obstacle_map import build_base_obstacle_map

    cache = getattr(parent_pcb, '_rescue_map_cache', None)
    if cache is None:
        cache = parent_pcb._rescue_map_cache = OrderedDict()
    epoch = getattr(parent_pcb, '_copper_epoch', 0)
    # #1853: the terminal escalation's last rung builds without the hole
    # rules at a geometry a rung before it built with them
    # (and a rung may reserve a width of its own on each layer)
    key = (net_id, scope_key, epoch, cfg.grid_step, cfg.clearance,
           cfg.track_width, cfg.via_size, cfg.via_drill, cfg.board_edge_clearance,
           getattr(cfg, 'hole_rules', None) is not None,
           tuple(sorted(cfg.layer_widths.items())) if cfg.reserve_layer_widths else ())
    entry = cache.get(key)
    if entry is None:
        pristine = (_delta_rescue_map(board, cfg, net_id, net_clearances,
                                      key[1:]) if board is parent_pcb else None)
        if pristine is None:
            pristine = build_base_obstacle_map(board, cfg, [net_id],
                                               net_clearances=net_clearances)
        entry = (pristine,
                 (getattr(board, '_graphic_own_pad_lift', None) or {}).get(net_id),
                 (getattr(board, '_graphic_own_pad_via_lift', None) or {}).get(net_id),
                 overlaid_cells(pristine, board, net_id, cfg, {}))
        # Stale-epoch entries can never hit again; drop them first, then LRU.
        for k in [k for k in cache if k[2] != epoch]:
            del cache[k]
        cache[key] = entry
        while len(cache) > 4:
            cache.popitem(last=False)
    else:
        cache.move_to_end(key)
    pristine, _op_cells, _op_vias, _on_pads = entry
    obstacles = pristine.clone_fresh()
    # No restore: the clone is this attempt's own map and is discarded with it.
    if _op_cells is not None and len(_op_cells):
        obstacles.remove_blocked_cell_spans_batch(_op_cells)
    if _op_vias is not None and len(_op_vias):
        obstacles.remove_blocked_via_spans_batch(_op_vias)
    open_overlaid_cells(obstacles, _on_pads)
    return obstacles


def _choose_grid(config, half_size, half_y=None):
    """Finest rescue grid whose window fits the per-layer cell budget.

    May come out COARSER than the run's own grid_step for a very long gap
    (#516): the cell budget, not the gap length, is what bounds rescue
    compute, so the grid keeps doubling until the window fits. `half_y`: a
    rectangular window, `half_size` across x and `half_y` across y.
    """
    hy = half_size if half_y is None else half_y
    fine = min(config.grid_step, defaults.RESCUE_GRID_STEP)
    while (2 * half_size / fine) * (2 * hy / fine) > defaults.RESCUE_MAX_WINDOW_CELLS:
        fine *= 2
    return fine


def gap_window(gap, config, fit_gap=False):
    """THE WINDOW A GAP IS RETRIED IN, AND ITS GRID: (centre x, centre y, half
    side, half side in y or None for a square, grid step). `gap` (distance, ax,
    ay, bx, by): the closest points of the two sides. Its own square, the
    margin past its half length; with `fit_gap` the gap's box and as much room
    round it as the cell budget leaves at the finest grid (_attempt_edge). The
    bus step's grade asks a pad it finds shut in on the run's grid in this
    window too (awx/route_bus.py: _on_route_grid): what the rescue can join is
    not walled in."""
    d, ax, ay, bx, by = gap
    cx, cy = (ax + bx) / 2, (ay + by) / 2
    half = max(d / 2 + defaults.RESCUE_WINDOW_MARGIN,
               defaults.RESCUE_MIN_WINDOW_HALF)
    half_y = None
    if fit_gap:
        half = max(abs(bx - ax) / 2 + defaults.RESCUE_WINDOW_MARGIN,
                   defaults.RESCUE_MIN_WINDOW_HALF)
        half_y = max(abs(by - ay) / 2 + defaults.RESCUE_WINDOW_MARGIN,
                     defaults.RESCUE_MIN_WINDOW_HALF)
        # (...and as much room round it each side, in whole cells, as the cell budget leaves at the finest grid: a
        # route that must go round reaches its way there. Whole cells, or a rounding can put the window just over the
        # budget, and _choose_grid then doubles its grid)
        g0 = min(config.grid_step, defaults.RESCUE_GRID_STEP)
        k = defaults.RESCUE_MAX_WINDOW_CELLS * g0 * g0 / 4.0
        if half * half_y < k:
            e = (-(half + half_y) + math.sqrt((half - half_y) ** 2 + 4.0 * k)) / 2.0
            e = math.floor(e / g0) * g0
            half, half_y = half + e, half_y + e
    return cx, cy, half, half_y, _choose_grid(config, half, half_y)


class Pocket:
    """GROUND THAT ONE SIDE OF A GAP DOES NOT LEAVE, however thin its track: a search at the last rung's sizes ran out of it (Rim), and no cell round it
    is the rim of the window it was asked in. So it is closed on the board, and in every window at the same grid. `side`: 0 the side the gap begins
    on, 1 the other; `box` (x0, y0, x1, y1), mm: what holds all that closes it"""

    def __init__(self, side, box, grid):
        self.side, self.box, self.grid = side, box, grid

    @classmethod
    def of(cls, result, cfg, window):
        """...of that failed search; None where there is none"""
        import numpy as np
        from single_ended_routing import Rim
        x0, y0, x1, y1 = window.board_info.board_bounds
        # (what stands on a cell of the rim: the window's fence, whose via band is the wider; a via beside it)
        off = max(cfg.board_edge_clearance, cfg.clearance) + max(cfg.track_width, cfg.via_size) + 2 * cfg.grid_step
        sides = ('forward', 'backward') if cfg.direction_order not in ('backward', 'backwards') else ('backward', 'forward')
        for k, side in enumerate(sides):
            cells = result.get(f'blocked_cells_{side}')
            if isinstance(cells, Rim) and cells:
                at = np.asarray(cells, dtype=np.float64)[:, :2] * cfg.grid_step
                (a, b), (c, d) = at.min(0).tolist(), at.max(0).tolist()
                if a - off > x0 and b - off > y0 and c + off < x1 and d + off < y1:
                    return cls(k, (a - off, b - off, c + off, d + off), cfg.grid_step)
        return None

    def holds(self, pcb_data, net_id, gap, config, island):
        """whether that gap's far window has no way out of it either, where its own had none: it has the grid it was found at, and nothing of the side that stands in it, the
        ISLAND's points or all else the net has, lies past the gap's own window, from where another way might go"""
        cx, cy, half, _half_y, _grid = gap_window(gap, config)
        its = island if self.side else [
            *((x, y, None) for s in pcb_data.segments if s.net_id == net_id for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))),
            *((v.x, v.y, None) for v in pcb_data.vias if v.net_id == net_id), *((p.global_x, p.global_y, None) for p in pcb_data.pads_by_net.get(net_id, ()))]
        return abs(gap_window(gap, config, True)[4] - self.grid) < 1e-9 and all(abs(x - cx) < half and abs(y - cy) < half for x, y, _layer in its)


def _by_an_opening(pcb_data, gap, config, *fit_gaps, pocket=None) -> bool:
    """Is there a mask opening to ask the gap without: a pad's (mask_openings.bind) or a drawn one that reaches into a window
    the gap is retried in (`gap_window`, one for each of `fit_gaps`), or, of a side that stands in a POCKET, to what closes that?"""
    if pocket is not None:
        return mask_openings.bind(pcb_data, config, [pocket.box])
    boxes = []
    for far in fit_gaps:
        cx, cy, half, half_y, _grid = gap_window(gap, config, far)
        half_y = half if half_y is None else half_y
        boxes.append((cx - half, cy - half_y, cx + half, cy + half_y))
    return mask_openings.bind(pcb_data, config, boxes)


def _via_step_down(config, net_id, **kw):
    """A rung config whose via is a step DOWN for ``net_id``.

    A net with its own #530 via (config.net_via_sizes) is re-pointed at that
    via by route_net_with_obstacles before every search, so a rung that only
    lowered via_size was searched -- and emitted -- at the class via again:
    every step-down repeated the rung above it, map rebuild included. Taking
    the net out of net_via_sizes on the rung makes the step-down reach the
    search, judged at the rung map's rung 0, which is built at this via."""
    nvs = dict(getattr(config, 'net_via_sizes', None) or {})
    nvs.pop(net_id, None)
    return replace(config, net_via_sizes=nvs, **kw)


def _rule_minimums(config, net_id) -> Dict[str, float]:
    """{layer: the narrowest track the board's rules let the net have there},
    0.0 where none asks (`GridRouteConfig.rule_floors`)."""
    return {l: config.rule_floors(net_id, l).get('track_width') or 0.0 for l in config.layers}


def _rescue_rungs(config, fine_grid, pcb_data, net_id, keep_width=False):
    """The scoped retry ladder for one net (see module docstring). keep_width: a
    net of the run's one width keeps it on the floor rungs too, necked to the
    rung's floor only where it must, as a power net does (#1033)."""
    from plane_pad_tap import _clearance_ladder, fab_floor_clearance_track

    # Rescue runs at ITS OWN budget, not the step's: the windowed scope
    # bounds the search spatially, and min()-ing with a 200k step default
    # throttled the fine-grid rungs into false negatives (SDC0_CMD's
    # human-obvious path needs ~1.4M cumulative iterations at 0.025 --
    # found instantly once uncapped; 'no route' at 200k for years of runs).
    max_iters = max(config.max_iterations, defaults.RESCUE_MAX_ITERATIONS)
    rungs = []
    # Rung 0: nominal geometry at the finer grid only. Skipped when the run
    # already routes at (or below) the rescue grid - identical to what failed.
    if fine_grid < config.grid_step - 1e-9:
        rungs.append(replace(config, grid_step=fine_grid,
                             max_iterations=max_iters))

    from fab_tiers import may_narrow
    fab_clear, fab_track = fab_floor_clearance_track(pcb_data)
    # #530: the rescue's clearance may step down only to THIS net's own floors
    # -- its class clearance for a non-Default net (KiCad grades it there and
    # the writeback never lowers a non-Default class), plus .kicad_dru rules.
    # core1106_cam: a MIPI_DIFF (0.15) net rescued at 0.10 landed 0.12 from a
    # GND via -> 9 KiCad items graded at the class.
    try:
        fab_clear = max(fab_clear, config.rule_floors(net_id).get('clearance', 0.0))
    except Exception:                                          # noqa: BLE001
        pass
    nominal_w = config.get_net_track_width(net_id, config.layers[0])
    # Floor rule (2026-08-06): min(nominal, fab_track, netclass width) --
    # a class-declared width is designer intent and may sit below the
    # standard fab floor (clamped at the tier floor at load; ecp5 /PF37-
    # routes at its class 0.0762 where 0.0889 is sealed). fab_track is
    # already raised to the board's own minimum under --escalation board.
    rescue_track = min(nominal_w, fab_track,
                       (config.netclass_width_floors or {}).get(
                           net_id, nominal_w))
    # #530: never below the net's own .kicad_dru / Board Setup minimum, on each
    # layer that layer's own: read off the first layer alone, a rule for
    # another layer held nothing. Where they differ, the rung's maps reserve
    # each layer's width as it is, so a net held wide on one layer is measured
    # there at that width and stays narrow on the others.
    asks, by_layer = _rule_minimums(config, net_id), dict(layer_widths={})
    if len(set(asks.values())) > 1:
        own = {l: min(config.get_net_track_width(net_id, l), max(rescue_track, ask))
               for l, ask in asks.items()}
        by_layer = dict(layer_widths=own, reserve_layer_widths=True)
        rescue_track = min(own.values())
    elif any(asks.values()):
        rescue_track = min(nominal_w, max(rescue_track, *asks.values()))
    # #1033: the rescued net KEEPS its power width, so each rung routes it the
    # way the main router does -- at the requested width where that fits,
    # necked to the rung's floor width (track_width below) only where it
    # must, and widened back wherever the full width clears. Dropping it laid
    # the whole rescued gap at the floor width. Without neck-down
    # (power_tap_neckdown off) a blocked wide attempt has no fallback, so the
    # net then routes at the floor width as before.
    power_widths = dict(config.power_net_widths)
    if not config.power_tap_neckdown:
        power_widths.pop(net_id, None)
    elif (keep_width and net_id not in power_widths and rescue_track < nominal_w - 1e-9
          and not (config.net_layer_widths and net_id in config.net_layer_widths)
          and not (config.coplanar_net_ids and net_id in config.coplanar_net_ids)):
        power_widths[net_id] = nominal_w
    if not may_narrow():
        # --escalation off: the finer grid is the only retry. Width, power
        # width and clearance stay exactly what was asked (#842).
        rescue_track, by_layer = nominal_w, dict(layer_widths={})
        power_widths = dict(config.power_net_widths)
        fab_clear = config.clearance
    floor_clearance = config.clearance
    for clearance in _clearance_ladder(config.clearance, fab_clear,
                                       defaults.RESCUE_CLEARANCE_STEPS):
        floor_clearance = clearance
        rungs.append(at_its_width(replace(config, grid_step=fine_grid, clearance=clearance,
                                          track_width=rescue_track, **by_layer,
                                          power_net_widths=power_widths,
                                          max_iterations=max_iters), pcb_data))
    # Via step-down rungs: the ladder above never shrinks the VIA, so a
    # trivially-closable cross-layer gap stays unroutable when the run's via
    # (e.g. 0.5/0.3) cannot drop inside a dense pin field -- the tail-triage
    # "missing layer transition" class (same-net copper <0.25mm away on
    # another layer, one via finishes the net). Re-try the floor rung with
    # each smaller via from the fab ladder (0.30/0.15 fine rung, then the
    # advanced 0.25/0.15), mirroring the plane-tap escalation. Only rungs
    # strictly smaller than the run's via are added; the escalation warning
    # matches the tap path's.
    from fab_tiers import escalation_rungs, warn_fab_escalation, ladder_escalates
    n_layers = len(pcb_data.board_info.copper_layers) or 2
    # escalation_rungs: empty under --escalation off, raised to the board's
    # own minimums under board (#857) and to this net's rule minimums (#530).
    _ladder = escalation_rungs(n_layers, extra_floors=config.rule_floors(net_id))
    # Smaller than the via this NET draws (its own #530 via, else the run's).
    _own_via = config.net_via(net_id)[0]
    for floor in _ladder:
        v_dia, v_drill = floor['via_diameter'], floor['via_drill']
        if v_dia >= _own_via - 1e-9:
            continue
        if ladder_escalates(_ladder, v_dia, v_drill):
            warn_fab_escalation(f"net rescue net_{net_id}")
        # (the regions of the rung above, whose track is the same: `_repeats_search`)
        rungs.append(_via_step_down(config, net_id, grid_step=fine_grid,
                                    clearance=floor_clearance,
                                    track_width=rescue_track, **by_layer,
                                    power_net_widths=power_widths,
                                    via_size=v_dia, via_drill=v_drill,
                                    area_clearance=rungs[-1].area_clearance,
                                    max_iterations=max_iters))
    return [_bound_rung_margin(r, net_id, config.grid_step) for r in rungs]


#: The config fields a via step-down rung changes (`_via_step_down`).
_VIA_GEOMETRY = frozenset(('via_size', 'via_drill', 'net_via_sizes'))


def _repeats_search(searched, cfg, board, net_id) -> bool:
    """Would rung `cfg` search exactly the graph the last rung searched, to
    the same answer? `searched` is that rung's (config, source rows, target
    rows, the rows whose cell its map blocked, result).

    The via geometry (`_VIA_GEOMETRY`) reaches a rung only as via legality --
    its map's blocked via cells and via rungs, the window fence's via band,
    the free and same-net via stamps -- never its track cells, its seeds or
    its track margin (the one exception, a board via of no size whose track
    keep-out is stamped at the run's via, is never judged here). So a rung
    that differs from the last in nothing else searches the same graph
    wherever no via can change a state, which holds when:

    * at most one layer U is usable (the rest forbidden, as `--layers` with
      one layer leaves them): grid_router's step() lays no track on a
      forbidden layer and ends no via on one, so a via starts only at a seed
      on a forbidden layer and lands on U;
    * every such seed has a twin seed on U at its cell, which starts no
      dearer (U's cost at most 1.0, the forbidden layer's), so that via never
      lowers a state's cost;
    * no such seed's cell is blocked and no net keep-out binds the net: the
      two route helpers that add or move seed rows act only on a blocked row
      and keep it on its layer (a twin they move off U leaves its cell
      blocked, where the via cannot land); and
    * with a forbidden layer listed, the last search failed with neither
      probe stuck, so the via-in-pad unblock (gated on a stuck probe; a map
      of one layer never runs it) did not run -- or it found a path its rung
      then refused, which the same search finds and refuses again.

    The step-down then repeats the rung before it, iteration for iteration: a
    rescue on one layer searched every failed floor rung once per via rung
    (126 of 126 such searches, a third of one rescue's search time)."""
    prev, src, tgt, blocked_rows, result = searched
    if not result or src is None or tgt is None or blocked_rows is None:
        return False
    if result.get('failed') and len(getattr(prev, 'layers', None) or ()) > 1:
        lim = getattr(prev, 'max_probe_iterations', 0) or 0
        if not (lim > 0 and (result.get('iterations_forward') or 0) >= lim
                and (result.get('iterations_backward') or 0) >= lim):
            return False
    costs = list(prev.get_layer_costs())
    usable = [i for i, c in enumerate(costs) if c >= 0]
    if len(usable) > 1:
        return False
    if usable:
        u = usable[0]
        for rows in (src, tgt):
            on_u = {(r[0], r[1]) for r in rows if r[2] == u}
            if any(r[2] != u and ((r[0], r[1]) not in on_u
                                  or (r[0], r[1], r[2]) in blocked_rows)
                   for r in rows):
                return False
        if costs[u] > 1000 and any(r[2] != u for r in list(src) + list(tgt)):
            return False
    from net_keepouts import _binding
    if _binding(board, (net_id,)):
        return False
    if any(not ((getattr(v, 'size', 0) or 0) > 0) for v in (getattr(board, 'vias', None) or ())):
        return False
    a, b = vars(prev), vars(cfg)
    if a.keys() != b.keys():
        return False
    for k, va in a.items():
        if k in _VIA_GEOMETRY:
            continue
        vb = b[k]
        if va is vb:
            continue
        try:
            if not bool(va == vb):
                return False
        except Exception:                                      # noqa: BLE001
            return False
    return True


def _bound_rung_margin(cfg, net_id, run_grid):
    """Coarsen ONE rung's grid until the rescued net's A* track margin fits
    RESCUE_MAX_MARGIN_CELLS, never past the run's own grid.

    A rung routes a wide (power / impedance) net as a track MARGIN over the
    width its map is stamped at, and the router's swept-capsule test scans
    (2*ceil(r)+1)^2 cells per neighbour for a margin of r cells. The margin
    scales with 1/grid, so the fine rescue grid made a wide net's rescue
    hundreds of times slower than its main route (found reviewing #1282:
    splitflap +12V at 2.5 mm over a 0.3 mm stamp is a 63-cell margin at
    0.025 mm -- 149k steps in 340 s; the same gap stamped at 2.5 mm, margin
    0: 40k steps in 0.3 s -- so a run under --escalation off went 8 hours
    without finishing). A rung under the bound is returned unchanged, so
    every narrow net, and a 1 mm rail over the 0.127 mm floor (25 cells,
    watchy VBUS's default-policy rescue), rescues exactly as before; a
    coarser rung's window is smaller in cells, so the cell budget
    _choose_grid enforced still holds."""
    g = cfg.grid_step
    while (max(cfg.track_margins_for_net(net_id), default=0.0)
           > defaults.RESCUE_MAX_MARGIN_CELLS + 1e-9
           and g * 2 <= run_grid + 1e-9):
        g *= 2
        cfg = replace(cfg, grid_step=g)
    return cfg


def _fence_window(obstacles, window, cfg):
    """Wall the window edge so the A* cannot leave the stamped region.

    build_base_obstacle_map fences rectangular boards itself (the window's
    bounds are its board_bounds, and make_local_window drops a rectangular
    outline so the rect band applies). A POLYGONAL board keeps its outline,
    and the polygon path blocks outside the OUTLINE, not outside the WINDOW -
    an interior window would leave the search open into space whose copper
    was never stamped. Stamp the rect band at the window bounds explicitly.
    """
    bi = window.board_info
    if not (bi.board_outline or (getattr(bi, 'board_outlines', None) or [])):
        return  # rectangular: already fenced by the base build
    from obstacle_map import _add_rectangular_edge_obstacles
    from routing_config import GridCoord

    coord = GridCoord(cfg.grid_step)
    edge_clearance = (cfg.board_edge_clearance if cfg.board_edge_clearance > 0
                      else cfg.clearance)
    _add_rectangular_edge_obstacles(obstacles, coord, len(cfg.layers),
                                    bi.board_bounds,
                                    edge_clearance + cfg.track_width / 2,
                                    edge_clearance + cfg.via_size / 2)


def seed_rows(points, cfg, window):
    """`points` ((x, y[, layer]) board mm) as endpoint-override rows
    (gx, gy, layer_idx, x, y) on `cfg`'s grid, inside `window`'s bounds. A
    point with no layer (a via, a plated barrel) or '*.Cu' seeds every routed
    layer; a point on a layer this rung does not route seeds nothing."""
    from routing_config import GridCoord
    coord = GridCoord(cfg.grid_step)
    idx = {name: i for i, name in enumerate(cfg.layers)}
    bb = window.board_info.board_bounds
    rows, seen = [], set()
    for p in points or ():
        x, y = float(p[0]), float(p[1])
        lay = p[2] if len(p) > 2 else None
        if bb and not (bb[0] <= x <= bb[2] and bb[1] <= y <= bb[3]):
            continue
        if lay is None or '*' in str(lay):
            lis = range(len(cfg.layers))
        elif lay in idx:
            lis = (idx[lay],)
        else:
            continue
        gx, gy = coord.to_grid(x, y)
        for li in lis:
            if (gx, gy, li) not in seen:
                seen.add((gx, gy, li))
                rows.append((gx, gy, li, x, y))
    return rows


def _gap_line(k, n, gap, outcome, stats, secs):
    """One retry line per gap attempt (#1806): which gap (its two ends, its
    length), what came of it, and what it cost -- so a long retry pass can
    be told from a hung one. `stats` is the attempt's {'iterations',
    'searches'} tally, 'before': the questions answered as the last time
    (_asked_before)."""
    d, ax, ay, bx, by = gap
    before = f"{stats['before']} time(s) as before, " if stats.get('before') else ''
    return (f"    gap {k}/{n} ({ax:.3f}, {ay:.3f}) -> ({bx:.3f}, {by:.3f}), "
            f"{d:.2f} mm: {outcome}; {before}{stats.get('searches', 0)} search(es), "
            f"{stats.get('iterations', 0)} iterations, {secs:.1f}s")


def _held_against(pcb_data, net_id):
    """What the searches of a net have noted on the board about its pads: those
    whose via did not help and are passed over from then on, the vias found
    for the others, the copper that barred one (single_ended_routing's
    via-in-pad unblock)."""
    of = {k: getattr(pcb_data, k, None) or {} for k in ('_via_unblock_failed', '_unblock_via_sizes', '_unblock_via_sites')}
    blame = (getattr(pcb_data, '_via_unblock_blame', None) or {}).get(net_id)
    return repr([sorted((k, its[k] if isinstance(its, dict) else None) for k in its if k[0] == net_id)
                 for its in of.values()] + [sorted(blame or ())])


def _asked_before(pcb_data, window, net_id, config, net_clearances, how):
    """ALL THE ANSWER TO A GAP'S QUESTION HANGS ON, as one digest -> (it, what
    it knows by identity: held, so that nothing else takes its place in
    memory); None where that cannot be told.

    On a crowded board the same gaps are asked in every pass and lap, and a
    window round most of them has not changed since: the answer is the one it
    had. So a question that found no way is kept (_attempt_edge) by the
    window's copper, its pads, keep-outs and edge as they are, the keep-outs
    that bind the net alone, the config, HOW it was asked, and what is held
    against the net's pads: a pad whose via did not help is passed over the
    next time, and the question may get farther. Only a net's own pours reach
    past the window; for one that has any, the answer is good until the
    board's copper changes."""
    import hashlib
    import marshal
    from net_keepouts import binds
    from plane_pad_tap import _config_key, _read_beside, _tap_window_key, inflight_copper_dicts
    if getattr(config, 'keep_away', None) or any(inflight_copper_dicts(pcb_data)):
        return None                 # (priced or barred by copper the window does not hold)
    whole, keep = _tap_window_key(window, pcb_data)
    poured = any(z.net_id == net_id for z in getattr(pcb_data, 'zones', None) or ())
    name = getattr(pcb_data.nets.get(net_id), 'name', '')
    barred = [ko for ko in getattr(pcb_data, '_net_keepouts', None) or () if binds(ko, name) or name in ko.get('side', ())]
    try:
        what = marshal.dumps((whole, _pads_digest(window.pads_by_net, keep), _pads_digest(pcb_data.pads_by_net.get(net_id), keep),
                              _value_digest(barred, keep),
                              _config_key(config), _read_beside(window, config), net_id,
                              tuple(sorted((net_clearances or {}).items())), how,
                              _held_against(pcb_data, net_id),
                              getattr(pcb_data, '_copper_epoch', 0) if poured else None), 2)
    except ValueError:              # (a value marshal cannot take)
        return None
    # (of the config what the key reads of it, its fields: with all that a run hangs on it, one question in vain held the prices and pours of that run)
    return hashlib.blake2b(what, digest_size=20).digest(), (keep, [getattr(config, f.name) for f in fields(config)])


def _ran_out(result, cfg) -> bool:
    """Whether a search found nothing because one side of it ran out of ground, not of steps: a search that comes to its budget from both sides has taken it
    from either (single_ended_routing._probe_route_with_frontier_once). A way that was found and then refused is told as failed too, but with no cells
    that closed it"""
    return bool(result and result.get('failed') and (result.get('blocked_cells_forward') or result.get('blocked_cells_backward'))) and min(result.get(f'iterations_{side}', cfg.max_iterations) for side in ('forward', 'backward')) < cfg.max_iterations


def _tally_search(stats, result):
    """Add one search's iterations to a gap attempt's `stats` (None: no
    tally kept); 'least': the fewest cells a side of any of them came to."""
    if stats is not None:
        stats['searches'] = stats.get('searches', 0) + 1
        stats['iterations'] = (stats.get('iterations', 0)
                               + int((result or {}).get('iterations') or 0))
        for side in ('iterations_forward', 'iterations_backward'):
            if (result or {}).get(side):
                stats['least'] = min(stats.get('least', math.inf), result[side])


def _attempt_edge(pcb_data, net_id, gap, config, net_clearances,
                  strict_endpoints: bool = False, island_points=None,
                  endpoints=None, stats=None, fit_gap: bool = False,
                  run_grid: bool = False, lifted=None, run_sizes: bool = False, half_grid: bool = False):
    """Try to route one gap inside a scoped window. Returns (result, cfg_used)
    or (None, None). Routes through free space only - no rip-up.

    stats: a dict the rung searches' count and iterations are added to
    (#1806's per-gap line).

    fit_gap: the window is the gap's own box, the margin added each side
    (a rectangle), and as much room round it as the cell budget leaves at the
    finest grid -- not the square of its length, so a long gap along one axis
    keeps the fine grid the budget would take from the square; and the floor
    rungs keep the net's width wherever it fits, necked only where they must
    (_rescue_rungs' keep_width).

    run_grid: one rung only, the run's own grid and sizes -- does the gap
    have a way the run's search could find, on the board as it stands.

    run_sizes: one rung only, the rescue's first: its finer grid, its window
    and its budget of steps, at the run's own sizes.

    half_grid: one rung only, the same at half that grid (none where the
    window then holds more cells than the budget).

    lifted: [(net id, [tracks and vias])] taken off the board for this
    search, each a route its way may cross at the price of laying it again
    (_price_lifted).

    endpoints: (source_points, target_points), (x, y[, layer]) board mm --
    the copper the caller already KNOWS each side of the gap is (the
    oracle's exact-fill clusters). Each rung then routes those seeds to
    each other on their own layers instead of deriving the sides from the
    net's copper near the gap, which is layer-blind and can only see tracks,
    pads and vias -- never the fill a plane link has to reach. A rung whose
    window holds no seed of a side is skipped.

    strict_endpoints (#570): when the anchor split cannot resolve the gap's
    two sides, FAIL instead of falling back to the window's largest-two
    fragments. The fallback serves the rescue's own gap analysis (its gaps
    come from net-endpoint structure, so the fragments ARE the gap), but a
    caller welding a SPECIFIC pair of points (the oracle's exact-fill strap)
    must not accept a route between two unrelated fragments: ecp5 GND
    'welded' a 0.35mm In1 pinch with a 0.14mm F.Cu segment 7mm away, claimed
    the link fixed every round, and the identical debris re-stacked forever."""
    from obstacle_map import build_base_obstacle_map
    from plane_pad_tap import make_local_window
    from routing_config import GridCoord
    from single_ended_routing import DYNAMIC_ITERATIONS_CEILING, route_net_with_obstacles

    d, ax, ay, bx, by = gap
    cx, cy, half, half_y, fine_grid = gap_window(gap, config, fit_gap)
    window = make_local_window(pcb_data, cx, cy, half, half_y)
    scope_key = ('win', cx, cy, half) if half_y is None else ('win', cx, cy, half, half_y)
    in_vain = pcb_data.__dict__.setdefault('_asked_in_vain', {})
    asked = None if lifted else _asked_before(
        pcb_data, window, net_id, config, net_clearances,
        (gap, fit_gap, run_grid, run_sizes, half_grid, strict_endpoints, sorted(map(repr, island_points or ())), repr(endpoints)))
    if asked is not None and asked[0] in in_vain:
        if stats is not None:
            stats['before'] = stats.get('before', 0) + 1
            stats['pocket'] = in_vain[asked[0]][1]
        return None, None
    held = _held_against(pcb_data, net_id)

    # BGA exclusion zones are ADVISORY router policy, not DRC geometry -- and
    # the last-resort rescue is exactly where they turn self-defeating: the
    # human-routable SDC0_CMD path skirts U1's top ball row and crosses U7's
    # sparse 0.9mm field on F.Cu, DRC-clean, but every zoned retry frontier-
    # exhausted in ~6k iterations because we walled the only corridor west
    # ourselves. Rescue routes are windowed, connectivity-verified, and
    # DRC-graded afterwards, so drop the zones here (real copper/clearance
    # obstacles still apply in full).
    if config.bga_exclusion_zones:
        config = replace(config, bga_exclusion_zones=[])
    if run_grid:
        fine_grid = config.grid_step
        rungs = [replace(config, max_iterations=max(config.max_iterations,
                                                    defaults.RESCUE_MAX_ITERATIONS))]
    elif run_sizes:
        rungs = [replace(config, grid_step=fine_grid,
                         max_iterations=max(config.max_iterations, defaults.RESCUE_MAX_ITERATIONS))
                 ] if fine_grid < config.grid_step - 1e-9 else []
    elif half_grid:
        fine_grid /= 2.0
        rungs = [replace(config, grid_step=fine_grid,
                         max_iterations=max(config.max_iterations, defaults.RESCUE_MAX_ITERATIONS))
                 ] if (2 * half / fine_grid) * (2 * (half_y or half) / fine_grid) <= defaults.RESCUE_MAX_WINDOW_CELLS else []
    else:
        rungs = _rescue_rungs(config, fine_grid, pcb_data, net_id, keep_width=fit_gap)
    searched = None     # the last rung whose search ran and kept nothing
    # A GAP WITHOUT A WAY AT THE LAST RUNG'S SIZES HAS NONE AT ANY: each rung's track, clearance and via are no larger than those of the one before it, and
    # in the same window on the same grid the last one's ground holds theirs. So it is asked first: where the ground of the two sides is apart for it
    # (path_only), that is the answer (19 of 20 gaps asked have none). Else the others are asked in their order, and what it found, for as many
    # steps as the window may have cells, stands last. Over the ground of routes taken off the board there mostly is one (80 of 93), nearly always for the
    # first: that is asked before it.
    n, found, shut, pocket = len(rungs), None, False, None
    soon = n > 2 and len({r.grid_step for r in rungs}) == 1         # (a wide net's rungs may each have a grid of their own)
    for i in ticking(sorted(range(n), key=lambda i: (i != n - 1, i) if not lifted else (i > 0, i != n - 1, i)) if soon else range(n)):
        if shut and i:
            break
        cfg, ahead = rungs[i], soon and i == n - 1
        if searched is not None and not ahead and _repeats_search(searched, cfg, window, net_id):
            continue    # (it would search the same graph to the same answer)
        # Rung 0 keeps the run's exact clearance semantics (incl. per-netclass
        # spacing). The neck-down rungs' whole point is spacing below nominal
        # FOR THE RESCUED NET, so its own map entry is dropped (the builder's
        # routing-side floor maxes over the routed nets, and the rescued net's
        # nominal class value would snap the necked cfg.clearance back up).
        # Foreign obstacles KEEP their per-net class clearance: the builder
        # prices each obstacle at max(cfg.clearance, its own class), so a
        # POWER_HI via stays 0.25-priced even while the rescued net necks down
        # (dropping the whole map under-blocked exactly that cross-class pair).
        at_nominal = cfg.clearance >= config.clearance - 1e-9
        rung_clearances = net_clearances
        if not at_nominal and net_clearances:
            rung_clearances = {k: v for k, v in net_clearances.items() if k != net_id}
        obstacles = _pristine_rescue_map(window, pcb_data, cfg, net_id,
                                         rung_clearances, scope_key)
        _fence_window(obstacles, window, cfg)
        # #470: existing same-net vias/through-holes in the window are FREE
        # layer transitions. The rescue map never registered them (unlike the
        # main-loop working map), so a rescue route paid full via cost
        # everywhere, felt no pull toward the net's own barrels, and dropped a
        # fresh via sub-mm from an existing one (USB_D_P's 0.94mm pair).
        # Conversion suppresses the duplicate emit at these cells
        # (get_same_net_through_hole_positions), completing the reuse.
        from routing_context import _add_free_via_positions
        _add_free_via_positions(obstacles, window, [net_id], cfg)
        # Same-net via/drill spacing (the custody-pass h2h bug, cy GND<->GND
        # drill): seeding alone lets the search drop a NEW via 1-2 cells off
        # an existing same-net barrel -- sub-h2h drills, a real KiCad
        # violation (hole clearance is net-blind). Every OTHER seeding site
        # (routing_context prepare paths, diff pairs) pairs the seeding with
        # these guards; rescue was the one that didn't. The seeded free cells
        # still override AT the barrel, so the semantics are "reuse it
        # exactly, or keep your distance" -- reuse itself is unaffected.
        from obstacle_map import (add_same_net_via_clearance,
                                  add_same_net_pad_drill_via_clearance)
        add_same_net_via_clearance(obstacles, window, net_id, cfg)
        add_same_net_pad_drill_via_clearance(obstacles, window, net_id, cfg)
        # #581: the window holds pads by CENTER, so a long pad whose center
        # lies outside but whose copper reaches in is invisible to the
        # window-based stamp above -- the rescue then drops a via inside its
        # keep-out (neo6502 /A15: 0.025-grid rescue via 0.272mm from a 4.25mm
        # BUS pad whose center sat 2.6mm outside). Stamp the same-net pad via
        # keep-out from the FULL board; cells outside the fenced window are
        # unreachable anyway, so the extra stamps are inert.
        from obstacle_map import same_net_pad_via_keepout_cells, _stamp_rungs_at_own_via
        _cells581 = same_net_pad_via_keepout_cells(pcb_data, net_id, cfg)
        if len(_cells581):
            obstacles.add_blocked_vias_batch(_cells581)
            # #1226: and the rungs the net may search at, each at its own via.
            _stamp_rungs_at_own_via(
                obstacles, cfg,
                lambda s, c: s.add_blocked_vias_batch(
                    same_net_pad_via_keepout_cells(pcb_data, net_id, c)),
                populated_only=True)
        # Constrain the route to the window: drop endpoints outside it and keep the
        # source/target overrides from punching the fence, so the A* can never leave
        # the stamped region and cross foreign copper the window never modelled (#396).
        bounds = None
        if window.board_info.board_bounds:
            wcoord = GridCoord(cfg.grid_step)
            _wx0, _wy0, _wx1, _wy1 = window.board_info.board_bounds
            _g0 = wcoord.to_grid(_wx0, _wy0)
            _g1 = wcoord.to_grid(_wx1, _wy1)
            bounds = (_g0[0], _g0[1], _g1[0], _g1[1])
        if env_knobs.RESCUE_DEBUG_VIA:
            # Debug probe: report the window box and whether a named via cell
            # is blocked in THIS rung's map (KICAD_RESCUE_DEBUG_VIA="x,y").
            try:
                from routing_config import GridCoord as _GC
                _dx, _dy = (float(t) for t in
                            env_knobs.RESCUE_DEBUG_VIA.split(','))
                _c = _GC(cfg.grid_step)
                _g = _c.to_grid(_dx, _dy)
                print(f"    RESCUE-DEBUG net={net_id} window="
                      f"{window.board_info.board_bounds} via_size={cfg.via_size} "
                      f"probe=({_dx},{_dy}) blocked={obstacles.is_via_blocked(_g[0], _g[1])} "
                      f"segs_in_window={len(window.segments)}")
            except Exception as _e:
                print(f"    RESCUE-DEBUG failed: {_e}")
        # Aim the route at THIS gap's two islands. The window crop severs
        # copper, and get_net_endpoints' largest-two-groups split then picks
        # two fragments of the same trunk as the route's sides, dropping the
        # island the gap analysis chose (USB_D_P: target set was the far
        # trunk half parked in the fence ring; the BGA ball was never aimed
        # at, so the small-via rungs never even pointed at the pocket).
        from connectivity import get_net_endpoints_anchor_split
        if endpoints is not None:
            src_over = seed_rows(endpoints[0], cfg, window)
            tgt_over = seed_rows(endpoints[1], cfg, window)
            split_err = None if (src_over and tgt_over) else 'no seed'
        else:
            src_over, tgt_over, split_err = get_net_endpoints_anchor_split(
                window, net_id, cfg, (ax, ay), (bx, by),
                island_points=island_points)
        if split_err:
            if endpoints is not None:
                continue
            if strict_endpoints:
                # #570: no anchors for THIS gap's sides -> nothing this
                # window can honestly route. Do not weld a random pair.
                continue
            src_over = tgt_over = None
        # #1146: the keep-away band of the whole board's copper, priced only
        # where it reaches the window the rung routes in (the clone is per
        # attempt, so nothing needs clearing). The rung's grid is fine enough
        # that the board-wide band would cost about a minute per stamp.
        # (And the ground near the other sides of an isolation barrier, at the
        # run's own grid: at the finer one it is three million cells a window,
        # two seconds a try, for a gap that nothing else closes.)
        stamp_keep_away(obstacles, cfg, pcb_data, net_id,
                        window=window.board_info.board_bounds,
                        near=window if cfg.grid_step > config.grid_step - 1e-9 else None)
        prices = None
        if lifted:
            cfg, prices = _price_lifted(obstacles, cfg, net_id, lifted, window, pcb_data.__dict__.setdefault('_lifted_ground', _Kept()))
        # (each seed row's cell as the search's helpers will read it, before
        # the search marks its own terminals: _repeats_search)
        try:
            blocked_rows = ({(r[0], r[1], r[2]) for r in list(src_over) + list(tgt_over)
                             if obstacles.is_blocked(r[0], r[1], r[2])}
                            if src_over is not None and tgt_over is not None else None)
        except Exception:                                      # noqa: BLE001
            blocked_rows = None
        # (path_only: only the path is read from a rung's search, and of the last one what closes the side with less ground: Pocket)
        tick()
        most = min(defaults.RESCUE_MAX_WINDOW_CELLS * len(cfg.layers), DYNAMIC_ITERATIONS_CEILING) if ahead else 0
        asks = replace(cfg, path_only=True, closed_by=ahead, max_iterations=max(cfg.max_iterations, most))
        result = route_net_with_obstacles(window, net_id, asks,
                                          obstacles, bounds=bounds,
                                          sources_override=src_over,
                                          targets_override=tgt_over, via_prices=prices)
        _tally_search(stats, result)
        if not ahead:
            searched = (cfg, src_over, tgt_over, blocked_rows, result)
        elif _ran_out(result, asks):
            pocket = Pocket.of(result, asks, window) if bounds else None
            # (the first is still asked where it may tell that a side came to its end within its probe, by which half the grid is asked)
            if stats is None or stats.get('least', 0) < config.max_probe_iterations:
                break
            shut = True
        if result and not result.get('failed'):
            if _result_escapes_window(result, window, cfg):
                print(f"    rescue rung rejected: route escaped the window "
                      f"bounds (fence leak) net={net_id}")
                continue
            if _tie_band_rejects(pcb_data, net_id, cfg, result, 'rescue rung'):
                continue
            if ahead:
                found = result, cfg
                continue
            return result, cfg
    if found:
        return found
    if stats is not None:
        stats['pocket'] = pocket
    if asked is not None and _held_against(pcb_data, net_id) == held:
        in_vain[asked[0]] = asked[1], pocket
    return None, None


def _nearer_the_edge(pcb_data, net_id, gap, config, net_clearances, nearest, **kw):
    """(result, config) of a way for the gap that stands nearer to the board's
    edge than the run holds copper, down to `nearest`, or (None, None): in its
    own window, else the far one, and only where the edge reaches the window. Of
    a few distances between the two the largest that has a way
    (edge_descent)."""
    def ask(mm, far):
        return _attempt_edge(pcb_data, net_id, gap, replace(config, board_edge_clearance=mm), net_clearances,
                             fit_gap=far, **kw)
    for far in (False, True):
        cx, cy, half, half_y, _grid = gap_window(gap, config, far)
        half_y = half if half_y is None else half_y
        if not edge_descent.in_reach(pcb_data, (cx - half, cy - half_y, cx + half, cy + half_y),
                                     config.board_edge_clearance):
            continue
        got, lo, hi = ask(nearest, far), nearest, config.board_edge_clearance
        if got[0] is None:
            continue
        for _ in range(3):
            mid = round((lo + hi) / 2.0, 3)
            more = ask(mid, far)
            if more[0] is None:
                hi = mid
            else:
                got, lo = more, mid
        return got
    return None, None


# What a net crossed by a gap's way is taken to cost, in vias' worth, each time the way crosses it: it is laid again
# round the way, under it or about it. (Measured on an exchange of seven nets: 1.5 a net, vias and length together.)
GIVE_WAY_VIAS = 1.0
_VIA_TIMES = 1000          # (the multiplier of a via's own price below: a track over the same cell pays 1/1000 of it)


def attempt_edge_at_last(pcb_data, net_id, gap, config, net_clearances, **kw):
    """`_attempt_edge` for a caller with no later question to ask: where no way
    keeps out of the mask openings that are other nets', once more without them
    (mask_openings). Returns (result, cfg_used, whether it took the second)"""
    got = _attempt_edge(pcb_data, net_id, gap, config, net_clearances, **kw)
    if got[0] is not None or not _by_an_opening(pcb_data, gap, config, kw.get('fit_gap', False)):
        return (*got, False)
    with mask_openings.lifted(pcb_data):
        got = _attempt_edge(pcb_data, net_id, gap, config, net_clearances, **kw)
    return (*got, got[0] is not None)


class _Kept(OrderedDict):
    """THE GROUND OF LIFTED COPPER by what it hangs on (_lifted_ground), the newest CELLS of it. One question after the other
    lifts the same routes: worked out anew for each rung of each search, this was a third of the time of the questions for a net
    left open"""
    CELLS = 6_000_000
    held = 0

    def keep(self, key, ground):
        self[key] = ground
        self.held += sum(map(len, ground[1:]))
        while self.held > self.CELLS and len(self) > 1:
            self.held -= sum(map(len, self.popitem(last=False)[1][1:]))
        return ground


def _near(columns, m, box):
    """the cells of the COLUMNS (x, y from, y to) and those within M cells of one, as far as the BOX (x from, y from, x to, y to) goes, in as few columns as there
    are, by x and y: each once more at every column of a disc of that radius, so much longer as the disc is high there"""
    import numpy as np
    from routing_utils import joined_columns
    x0, y0, x1, y1 = box
    if m > 0:
        off = np.arange(-int(m), int(m) + 1)
        high = np.count_nonzero(np.sqrt(off[:, None] ** 2 + off[off >= 0] ** 2) <= m, axis=1) - 1
        xs, lo, hi = ((a[:, None] + b).ravel() for a, b in zip(columns.T, (off, -high, high)))
        on = (xs >= x0) & (xs <= x1)
        columns = np.column_stack([xs[on], np.maximum(lo[on], y0), np.minimum(hi[on], y1)])
    return joined_columns([columns.astype(np.int32)], 3)


def _each_of(first, n):
    """the numbers of runs of N from FIRST on, run after run"""
    import numpy as np
    return np.repeat(first - (np.cumsum(n) - n), n) + np.arange(int(n.sum()))


def _rim(columns, box):
    """the cells of the COLUMNS (as `_near` gives them, one at least) with a cell beside them, over a corner too, that is in none; past the BOX all are. (N, 2), by
    x and y"""
    import numpy as np
    x0, y0, x1, y1 = box
    x0, x1, high = max(x0, int(columns[0, 0]) - 1), min(x1, int(columns[-1, 0]) + 1), y1 - y0 + 3
    # (all cells in one row, column after column, with one more at either end of each, past the box)
    at = (columns[:, 0].astype(np.int64) - x0) * high - y0 + 1
    ends = np.arange(x1 - x0 + 2) * high
    first, past = at + columns[:, 1], at + columns[:, 2] + 1
    # what lies between two of them is in none: those cells and the ones beside them, here and in the columns beside ..
    f, p = np.sort(np.concatenate((first, ends[:-1], ends[1:] - 1))), np.sort(np.concatenate((past, ends[:-1] + 1, ends[1:])))
    free = f[1:] > p[:-1]
    f, p = ((a[free] + np.array([[-high], [0], [high]])).ravel() for a in (p[:-1] - 1, f[1:] + 1))
    # .. and where one of the columns (8) and one of these (1, up to three at once) both last
    at = np.concatenate((first, past, f, p))
    order = np.argsort(at, kind='stable')
    at, both = at[order], np.cumsum(np.repeat([8, -8, 1, -1], [len(first), len(past), len(f), len(p)])[order]) > 8
    x, y = np.divmod(_each_of(at[:-1][both[:-1]], np.diff(at)[both[:-1]]), high)
    return np.column_stack([x + x0, y + y0 - 1]).astype(np.int32)


def _lifted_ground(nid, copper, bare, cfg, margins, box, kept, asked):
    """THE GROUND the tracks and vias `copper` of the net `nid` close to a search with the config `cfg`, off the board as they
    are: (the cells it lies in: x from, x to, y from, y to; its rim, (N, 3) [layer, x, y]; the places of its vias, (M, 3) columns
    [x, y from, y to]). `box`: the cells of the window, past which nothing is counted. `margins`: as many cells a layer the search
    keeps past the stamps. `asked`: what `cfg` and `margins` are, by value.

    Kept (`kept`) for the next search where all of it lies in the window: it is the same in any other that holds it."""
    import numpy as np
    from obstacle_cache import _NetItems, precompute_net_obstacles
    items = _NetItems()
    for o in copper:
        (items.vias if hasattr(o, 'drill') else items.segments).append(o)
    key = (nid, asked, tuple((s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer) for s in items.segments),
           tuple((v.x, v.y, v.size, v.drill, tuple(v.layers or ()), getattr(v, 'via_type', None)) for v in items.vias))
    gx0, gy0, gx1, gy1 = box
    for k in (key, (key, box)):
        got = kept.get(k)
        if got is not None and (k is not key or gx0 <= got[0][0] and got[0][1] <= gx1 and gy0 <= got[0][2] and got[0][3] <= gy1):
            kept.move_to_end(k)
            return got
    data = precompute_net_obstacles(bare, nid, cfg, _items=items)
    inner, boxes, nothing = True, [], np.zeros((0, 3), dtype=np.int32)

    def patch(columns, m=0.0):
        """the cells of the COLUMNS that the window holds and what lies within M cells of one, as `_near` has them; the box they lie in, a cell more round them where
        the window has it, goes to `boxes`"""
        nonlocal inner
        xs, lo, hi = columns[:, :3].T.astype(np.int64)
        if not len(xs):
            return nothing
        r = int(math.ceil(m)) + 1
        inner = inner and gx0 + r <= xs.min() and xs.max() + r <= gx1 and gy0 + r <= lo.min() and hi.max() + r <= gy1
        lo, hi = np.maximum(lo, gy0), np.minimum(hi, gy1)
        held = (xs >= gx0) & (xs <= gx1) & (lo <= hi)
        if not held.any():
            return nothing
        its = np.column_stack([xs[held], lo[held], hi[held]])
        (i0, j0, _j), (i1, _j, j1) = its.min(axis=0).tolist(), its.max(axis=0).tolist()
        boxes.append((max(i0 - r, gx0), min(i1 + r, gx1), max(j0 - r, gy0), min(j1 + r, gy1)))
        return _near(its, m, box)

    rims = [nothing]
    closed = np.concatenate((data.cell_columns, data.blocked_cell_spans))
    for li in range(len(cfg.layers)):
        # (a net wider than the stamps reserve: its search's own margin)
        near = patch(closed[closed[:, 3] == li], margins[li] if hasattr(margins, '__len__') else margins)
        if len(near):
            at = _rim(near, box)
            rims.append(np.column_stack([np.full(len(at), li, dtype=np.int32), at]))
    columns = patch(np.concatenate((data.via_columns, data.blocked_via_spans)))
    lies = tuple(f(b[k] for b in boxes) for k, f in enumerate((min, max, min, max))) if boxes else (gx0, gx0, gy0, gy0)
    return kept.keep(key if inner else (key, box), (lies, np.concatenate(rims), columns))


def _price_lifted(obstacles, cfg, net_id, lifted, window, kept=None):
    """THE GROUND OF COPPER TAKEN OFF THE BOARD FOR A SEARCH, PRICED -> (the search's config, what a via pays where: rows (x, y, price)).

    `lifted`: [(net id, its tracks and vias)], routes of other nets and supply pads' vias off the board (`window`, the
    part of it the search sees) while a gap of `net_id` is asked: its way may take their ground, and each it takes is
    laid again round it. Free to the
    search, such ground was taken for nothing: a way of 5.7 mm across five nets where one of 1.9 mm crossed none. So a
    way pays GIVE_WAY_VIAS vias' worth each time it crosses a net's ground on a layer -- the cells the net's lifted
    copper would close to it, as the router stamps them (obstacle_cache.precompute_net_obstacles) -- half of it at the
    rim it enters by and half at the rim it leaves by. Inside, it pays no more: the net is taken once, however long the
    way runs on its ground; and crossed twice it is paid twice. A via pays the same for each net whose copper, on any
    layer, closes its place. A step's price is on the map (the layer's region cost); a via's is the stub proximity,
    times a multiplier of its own, so that a track over the cell pays a thousandth.

    Vias and length decide, so the search is asked without its leaning to a layer's main direction, and at heuristic
    weight 1: a weighted search heads for the target first and takes a crossing where a way round it was cheaper."""
    import numpy as np
    from plane_pad_tap import _config_key
    from routing_config import GridCoord
    coord, kept = GridCoord(cfg.grid_step), _Kept() if kept is None else kept
    x0, y0, x1, y1 = window.board_info.board_bounds
    box = (*coord.to_grid(x0, y0), *coord.to_grid(x1, y1))
    unit = cfg.via_cost_units() * GIVE_WAY_VIAS
    bare = replace(window, pads_by_net={})
    stamp_cfg = replace(cfg, via_size=max(cfg.via_size, cfg.net_via(net_id)[0]))
    margins = cfg.track_margins_for_net(net_id)
    asked = _config_key(stamp_cfg), tuple(margins) if hasattr(margins, '__len__') else margins
    grounds = [(_lifted_ground(nid, copper, bare, stamp_cfg, margins, box, kept, asked), dearer[0] if dearer else 1)
               for nid, copper, *dearer in lifted]
    grounds, prices = [g for g in grounds if len(g[0][1]) or len(g[0][2])], np.zeros((0, 3), dtype=np.int32)
    if grounds:
        i0, i1, j0, j1 = (f(g[0][k] for g, _times in grounds) for k, f in enumerate((min, max, min, max)))
        wide, high = i1 - i0 + 1, j1 - j0 + 1
        # (the rims' cells, those of several nets with what each asks: they lie thin on the board, so sorted, not on a table of it)
        at = [((rim[:, 0].astype(np.int64) * wide + rim[:, 1] - i0) * high + rim[:, 2] - j0, int(round(unit * times / 2))) for (_lies, rim, _c), times in grounds]
        cells, of = np.unique(np.concatenate([k for k, _v in at]), return_inverse=True)
        pay = np.bincount(of, weights=np.repeat([float(v) for _k, v in at], [len(k) for k, _v in at]), minlength=len(cells))
        if len(cells) and pay.max() > 0:
            cells, pay = cells[pay > 0], pay[pay > 0]
            obstacles.set_layer_region_cost_batch(np.column_stack(
                [cells // high // wide, cells // high % wide + i0, cells % high + j0, pay]).astype(np.int32))
        # (the vias' places, all in one row, a cell more at the end of each column: what each place costs changes where one of the nets' columns begins or ends)
        its, price = np.concatenate([g[2] for g, _times in grounds]).astype(np.int64), np.repeat([int(round(unit * times / _VIA_TIMES)) for _g, times in grounds], [len(g[2]) for g, _times in grounds])
        at = (its[:, 0] - i0) * (high + 1) - j0
        at = np.concatenate((at + its[:, 1], at + its[:, 2] + 1))
        order = np.argsort(at, kind='stable')
        at, via = at[order], np.cumsum(np.concatenate((price, -price))[order])
        n = np.diff(at, append=at[-1:]) * (via > 0)
        rows = _each_of(at, n)
        prices = np.column_stack([rows // (high + 1) + i0, rows % (high + 1) + j0, np.repeat(via, n)]).astype(np.int32)
        obstacles.set_stub_proximity_batch(prices)
    return replace(cfg, heuristic_weight=1.0, direction_preference_cost=0, via_proximity_cost=float(_VIA_TIMES),
                   stub_proximity_cost=0), prices


def _tie_band_rejects(pcb_data, net_id, cfg, result, what):
    """True (and the line saying why) when RESULT's new copper rides a net-tie
    partner pad beyond KiCad's waiver (_tie_band_violations): the one gate
    every route this module accepts passes -- a rescue rung's, and each edge
    of a whole-net retry (#1697: the terminal escalation shipped the copper
    the rungs had just rejected)."""
    bad = _tie_band_violations(pcb_data, net_id, cfg,
                               result.get('new_segments') or [])
    if not bad:
        return False
    _s, _p, _d = bad[0]
    print(f"    {what} rejected: {len(bad)} segment(s) "
          f"ride net-tie partner pad "
          f"{_p.component_ref}.{_p.pad_number} sub-clearance "
          f"beyond KiCad's waiver (worst {_d:.3f}mm)")
    return True


def _tie_band_violations(pcb_data, net_id, cfg, segments):
    """Rescue copper riding a net-tie PARTNER pad's band beyond KiCad's waiver.

    A Kelvin-shunt sense net can only exit its tab through the partner pad's
    copper, and the net-tie corridor legally allows that passage -- but
    KiCad's waiver (DRC_ENGINE::IsNetTieExclusion) is per ITEM: it forgives a
    segment only when its contact with the partner lies on the tied net's OWN
    pad. A rescue approach that then RUNS ALONGSIDE the partner pad
    sub-clearance without touching the own pad ships real violations
    (cynthion R1: kicad-cli clearance 0.011-0.039 actual vs 0.100 +
    shorting_items; the R2/R59 baseline pad-segment DRC is the same class).
    Reuses check_drc's exact geometry AND waiver so this gate matches the
    grader; graded at the RUNG's own clearance, so the accepted neck-to-floor
    residual class (#276) is not re-flagged, or at what the classes of the two
    nets ask more (pair_clearance). Checked against the FULL board
    (the window crop may drop the footprint the waiver needs).

    Returns [(seg, pad, dist)] offenders; empty = clean."""
    try:
        exempt = pcb_data.net_tie_exempt_pad_ids(net_id)
    except Exception:
        return []
    if not exempt:
        return []
    from check_drc import check_pad_segment_overlap, _net_tie_span_waived
    partners = [p for plist in pcb_data.pads_by_net.values() for p in plist
                if id(p) in exempt and p.net_id != net_id]
    if not partners:
        return []
    bad = []
    for seg in segments:
        for pad in partners:
            clr = cfg.pair_clearance(net_id, pad.net_id, seg.layer)
            viol, dist, _pt = check_pad_segment_overlap(
                pad, seg, clr, cfg.layers)
            if viol and not _net_tie_span_waived(pcb_data, seg, net_id, pad,
                                                 clr):
                bad.append((seg, pad, dist))
    return bad


def _result_escapes_window(result, window, cfg):
    """True when any NEW copper lands outside the rescue window (+1 grid step).

    Belt-and-braces behind the #396 fence: the window obstacle map models
    nothing beyond its bounds, so copper placed out there was routed blind
    (butterstick DQ11: a #338 exemption hole let the A* slip past the fence
    and drop a via on unseen +3V3 copper). Any escape = the rung failed."""
    bb = window.board_info.board_bounds
    if not bb:
        return False
    tol = cfg.grid_step + 1e-6
    x0, y0, x1, y1 = bb[0] - tol, bb[1] - tol, bb[2] + tol, bb[3] + tol

    def _out(x, y):
        return not (x0 <= x <= x1 and y0 <= y <= y1)

    for s in result.get('new_segments', []) or []:
        if _out(s.start_x, s.start_y) or _out(s.end_x, s.end_y):
            return True
    for v in result.get('new_vias', []) or []:
        if _out(v.x, v.y):
            return True
    return False


def _unconnected_pads_info(comp_pads):
    """failed_pads_info rows for every pad outside the main component."""
    main = _main_component(comp_pads)
    out = []
    for cid, pads in sorted(comp_pads.items()):
        if cid == main:
            continue
        for p in pads:
            out.append({'component_ref': p.component_ref,
                        'pad_number': p.pad_number,
                        'x': p.global_x, 'y': p.global_y})
    return out


def _fold_into_result(state, prev, merged):
    """Fold `merged`'s copper into `prev`, the net's AUTHORITATIVE result.

    A separate entry in state.results is dropped by route.py's #87
    superseded-result filter (only routed_results survive), so the copper
    joins `prev`, and a later rip takes it with the rest of the net. But a
    pre-existing net put back by a restore is authoritative through its
    custody registration (`is_existing_route`), which is NOT on the
    write-list: its copper is the input file's, written verbatim. Copper
    folded into it alone was written by nobody, and the orphan pass then
    deleted it from the board (vis_nir_spec: a GND tap retry ripped
    Net-(J11-D--PadA7), the escalation reconnected the restored net, and the
    file shipped it open). That copper also rides an entry of its own,
    `extends` naming `prev`, which the filter keeps while `prev` is the
    net's result.
    """
    segs = list(merged['new_segments'])
    vias = list(merged['new_vias'])
    prev['new_segments'] = list(prev.get('new_segments') or []) + segs
    prev['new_vias'] = list(prev.get('new_vias') or []) + vias
    if (segs or vias) and not any(r is prev for r in state.results):
        state.results.append({'net_name': merged.get('net_name'),
                              'net_id': merged['net_id'],
                              'new_segments': segs, 'new_vias': vias,
                              'iterations': merged.get('iterations', 0),
                              'extends': prev})


def _find_cap_relocation(pcb_data, fp, extra_avoid_vias, extra_avoid_segs,
                         clearance, max_disp=3.0, config=None, first=None):
    """#666/IO_9: nearest legal position for a 2-pad movable passive whose
    pad conflicts with a rescue via -- minimal displacement, rotation kept,
    exact-checked (pads vs all foreign copper incl. the pending escape
    copper, other footprints' pads, and drills). Returns (new_x, new_y) or
    None. The caller ships the cap-conflicting escape ONLY when this
    relocation exists, so the post-write move can never strand the board
    in a known-illegal state.

    With a `config`, a cap pad and another net's item are priced at the
    clearance check_drc grades the pair at (#1136,
    `pad_pair_clearance_before_override`: the track's layer, or the copper
    the two share), starting from `clearance`; without one, at `clearance`.
    A same-net pad keeps `clearance`. `first` (x, y): a place asked before
    the nearest ones -- a queued move's own, kept while it is still legal."""
    import math as _m
    from geometry_utils import point_to_segment_distance as _p2s

    own_ids = {p.net_id for p in fp.pads}
    if config is None or config.pair_clearance_inert():
        def _clr(pad, other_net, layer=None, other_pad=None):
            return clearance
    else:
        _memo = {}

        def _clr(pad, other_net, layer=None, other_pad=None):
            # every candidate position re-asks the same pairs
            k = (id(pad), other_net, layer, id(other_pad))
            v = _memo.get(k)
            if v is None:
                v = _memo[k] = config.pad_pair_clearance_before_override(
                    pad, other_net, layer, other_pad=other_pad,
                    base=clearance)
            return v
    cands = []
    step = 0.1
    r = step
    while r <= max_disp + 1e-9:
        n = max(8, int(2 * _m.pi * r / step))
        for k in range(n):
            th = 2 * _m.pi * k / n
            cands.append((r, fp.x + r * _m.cos(th), fp.y + r * _m.sin(th)))
        r += step
    cands.sort(key=lambda c: c[0])
    if first is not None:
        cands.insert(0, (0.0, first[0], first[1]))

    def _pad_ok(px, py, pad):
        half = max(pad.size_x, pad.size_y) / 2.0
        for s in pcb_data.segments + list(extra_avoid_segs or []):
            if s.net_id in own_ids and s.net_id == pad.net_id:
                continue
            if s.layer not in pad.layers and not (pad.drill and pad.drill > 0):
                continue
            if _p2s(px, py, s.start_x, s.start_y, s.end_x, s.end_y) \
                    < half + s.width / 2.0 + _clr(pad, s.net_id, s.layer):
                return False
        for v in list(pcb_data.vias) + list(extra_avoid_vias or []):
            if v.net_id == pad.net_id:
                continue
            if _m.hypot(v.x - px, v.y - py) < \
                    half + v.size / 2.0 + _clr(pad, v.net_id):
                return False
        for fp2 in pcb_data.footprints.values():
            if fp2.reference == fp.reference:
                continue
            for p2 in fp2.pads:
                if p2.net_id == pad.net_id and p2.net_id != 0 \
                        and not (p2.drill and p2.drill > 0):
                    continue
                # Axis-aligned rect-rect gap (a circumscribed-radius test
                # over-blocks the whole under-BGA decap field: two 0.46mm
                # pads at 0.5mm pitch read as grazing when 0.24mm apart).
                _gx = abs(p2.global_x - px) - (p2.size_x + pad.size_x) / 2.0
                _gy = abs(p2.global_y - py) - (p2.size_y + pad.size_y) / 2.0
                # a same-net (through-hole) pad keeps the flat value
                _c2 = (clearance if p2.net_id == pad.net_id and p2.net_id
                       else _clr(pad, p2.net_id, other_pad=p2))
                if not (getattr(p2, 'rect_rotation', 0.0)
                        or getattr(pad, 'rect_rotation', 0.0)):
                    if _m.hypot(max(_gx, 0.0), max(_gy, 0.0)) < _c2:
                        return False
                    continue
                # ...a TILTED pad (a part at 45 degrees): its board-space
                # size is no box of it, and that test passed a decap's pad
                # 0.1 mm into a tilted neighbour's. The exact edge-to-edge
                # test check_drc grades it by, where the two can be near
                if _m.hypot(p2.global_x - px, p2.global_y - py) >= \
                        _m.hypot(p2.size_x, p2.size_y) / 2.0 \
                        + _m.hypot(pad.size_x, pad.size_y) / 2.0 + _c2:
                    continue
                import copy as _cp
                from check_drc import check_pad_pad_overlap
                _q = _cp.copy(pad)
                _q.global_x, _q.global_y = px, py
                if getattr(pad, 'polygons', None):
                    # (a chamfered, trapezoid or custom pad's outline is in
                    # board coordinates: it moves with the copy, or the test
                    # measures the pad where it stands)
                    _ox, _oy = px - pad.global_x, py - pad.global_y
                    _q.polygons = [[(x + _ox, y + _oy) for x, y in _poly]
                                   for _poly in pad.polygons]
                if check_pad_pad_overlap(
                        _q, p2, _c2,
                        list(pcb_data.board_info.copper_layers or ()),
                        clearance_margin=0.0)[0]:
                    return False
        bb = pcb_data.board_info.board_bounds
        if bb and not (bb[0] + 0.55 <= px <= bb[2] - 0.55
                       and bb[1] + 0.55 <= py <= bb[3] - 0.55):
            return False
        return True

    for _r, nx, ny in cands:
        dx, dy = nx - fp.x, ny - fp.y
        if all(_pad_ok(p.global_x + dx, p.global_y + dy, p) for p in fp.pads):
            return nx, ny
    return None


def _cap_conflicts(pcb_data, fan_vias, net_id, config) -> dict:
    """#666/IO_9: the movable 2-pad passives a rescue escape's vias land on,
    `{reference: footprint}`: every unlocked MOVABLE_PASSIVE_PREFIXES
    footprint with at most two copper pads, one of them another net's pad
    within a via's reach of its centre (the pad's circumscribed radius). The
    pad and the via are priced at the clearance check_drc grades the pair at
    (#1136, `pad_pair_clearance_before_override`); `config.clearance` on a
    board that declares no class and no .kicad_dru rule."""
    from bga_fanout.geometry import MOVABLE_PASSIVE_PREFIXES
    conf = {}
    for v in (fan_vias or []):
        for f2 in pcb_data.footprints.values():
            cu2 = [p for p in f2.pads
                   if any(str(lay).endswith('.Cu') for lay in p.layers)]
            if (getattr(f2, 'locked', False)
                    or not f2.reference.startswith(MOVABLE_PASSIVE_PREFIXES)
                    or len(cu2) > 2):
                continue
            for p2 in cu2:
                d2 = math.hypot(p2.global_x - v['x'], p2.global_y - v['y'])
                if p2.net_id != net_id and d2 < (
                        v['size'] / 2.0 + max(p2.size_x, p2.size_y) / 2.0
                        + config.pad_pair_clearance_before_override(
                            p2, net_id)):
                    conf[f2.reference] = f2
    return conf


def recheck_cap_moves(pcb_data, moves, config, log=print, avoid_vias=()) -> list:
    """#666: each queued cap move checked again at the SEQUENCE POINT that
    applies it, against the board as it now is (`pcb_data`, the model every
    route of the run was added to), its cap still where it stood.

    A move is verified when the rescue queues it, and the run goes on: a net
    routed after that knows nothing of the cap's new place, and lays its
    copper there. Applied as queued, a decoupling cap moved off a rescue via
    landed on a supply track and another net's via laid since (0.15 mm into
    each), and the board shipped shorted. So the move goes where
    `_find_cap_relocation` finds the nearest legal place NOW -- the place
    queued, while nothing has come to it since -- and a cap with none left
    is not moved, said so. Returns the moves to apply; a refused one is
    marked `_666_done` 'refused'. `avoid_vias`: vias not on the model yet (a
    rescue's escape, at the queue) the cap must clear too."""
    import math as _m
    keep = []
    for mv in moves or []:
        fp = pcb_data.footprints.get(mv['reference'])
        if fp is None:
            keep.append(mv)
            continue
        np_ = _find_cap_relocation(pcb_data, fp, list(avoid_vias), [],
                                   config.clearance, config=config,
                                   first=(mv['new_x'], mv['new_y']))
        if np_ is None:
            mv['_666_done'] = 'refused'
            log(f"  #666 scoped cap move: {mv['reference']} NOT moved -- "
                f"its place ({mv['new_x']:.2f},{mv['new_y']:.2f}) is taken "
                f"by copper laid since it was queued, and no legal place is "
                f"left")
            continue
        if _m.hypot(np_[0] - mv['new_x'], np_[1] - mv['new_y']) > 1e-6:
            log(f"  #666 scoped cap move: {mv['reference']} -- its place "
                f"({mv['new_x']:.2f},{mv['new_y']:.2f}) taken by copper laid "
                f"since it was queued; to ({np_[0]:.2f},{np_[1]:.2f}) instead")
            mv['new_x'], mv['new_y'] = np_
        keep.append(mv)
    return keep


def queue_cap_moves(pcb_data, tap_results, config, log=print) -> None:
    """#666: queue the cap moves of a rescue's escapes that SHIP, on the run's
    ledger (`pcb_data._pending_cap_moves`), each checked again against the
    model as it now is (`recheck_cap_moves`: the rescue's own copper laid
    since it was verified).

    A move is made for its escape's vias (they are what land on the cap), so
    an escape whose vias were withdrawn makes room for nothing. The run's
    sequence points check the vias again (`_take_shipped666`) and the place
    again (`recheck_cap_moves`) before they move the cap, and only then mirror
    it into the model. Queued, the cap stays where it stands in the model, as
    in the file: a move dropped or refused at the sequence point, or a queue
    rolled back with a plane tap's transaction (repair_planes._BoardState),
    leaves no cap moved in the model that the file does not move."""
    for _r in tap_results or ():
        if not (_r.get('cap_moves') and _r.get('new_vias')):
            continue
        _pend = getattr(pcb_data, '_pending_cap_moves', None)
        if _pend is None:
            _pend = pcb_data._pending_cap_moves = []
        recheck_cap_moves(pcb_data, _r['cap_moves'], config, log=log,
                          avoid_vias=_r.get('new_vias') or ())
        _pend.extend(_r['cap_moves'])
        for _mv in _r['cap_moves']:
            if _mv.get('_666_done') == 'refused':
                continue
            log(f"    bare-ball escape: cap {_mv['reference']} move "
                f"to ({_mv['new_x']:.2f},{_mv['new_y']:.2f}) "
                f"queued for post-write (#666)")


def _cap_move_net_names(pcb_data, moves) -> list:
    """Sorted names of the nets of every queued cap move's pads (#666).

    The names the retry recorded when it queued the move win: a move handed
    back from a board parsed separately (the plane finalize without live
    reuse) carries net ids of THAT parse, and names are the same on both."""
    names = set()
    for mv in moves or []:
        if mv.get('net_names'):
            names.update(n for n in mv['net_names'] if n)
            continue
        names.update(pcb_data.nets[n].name for n in (mv.get('net_ids') or [])
                     if n in pcb_data.nets and pcb_data.nets[n].name)
    return sorted(names)


@contextlib.contextmanager
def _caps_at_relocation(pcb_data, moves):
    """#666: the caps of `moves` at their RELOCATED poses for the length of
    the block, then back exactly where they were.

    The would-short guard judges a cap-conflicting escape on the board it
    ships onto. Judged with the cap still on it, the escape's via is a short
    against the very pad the move exists to clear, so it was always declined
    (and its move, queued first, moved the cap with no via to make room for).
    The guard is the stricter judge: `_find_cap_relocation` prices a pad
    against a via or a track by a disc of half its longer side, the guard by
    the pad's rectangle, so a relocation that clears by the disc and grazes
    at a corner is declined here and the cap stays where it is."""
    saved = []
    for mv in moves or []:
        fp = pcb_data.footprints.get(mv['reference'])
        if fp is not None:
            saved.append((fp, fp.x, fp.y,
                          [(p, p.global_x, p.global_y) for p in fp.pads]))
    try:
        mirror_cap_moves(pcb_data, moves)
        yield
    finally:
        for fp, x, y, pads in saved:
            fp.x, fp.y = x, y
            for p, gx, gy in pads:
                p.global_x, p.global_y = gx, gy


def mirror_cap_moves(pcb_data, moves) -> list:
    """#666: mirror queued scoped cap moves into `pcb_data` -- the footprint's
    x/y and every pad's global position, by the move's offset. The retry
    queues the cap's OWN rotation, so a translation is the whole move.

    Idempotent: the targets are absolute, so a second call moves nothing.
    That is what lets the GUI mirror at the CLI's sequence point and again
    when its applier moves the live footprint. A footprint that draws the
    board outline (#829) stays where it is, as `write_placed_output` refuses
    to move it. Returns the sorted names of the queued caps' nets: the scope
    of the re-weld."""
    moved = False
    for mv in moves or []:
        fp = pcb_data.footprints.get(mv['reference'])
        if fp is None or getattr(fp, 'owns_board_outline', False):
            continue
        dx = mv['new_x'] - fp.x
        dy = mv['new_y'] - fp.y
        fp.x = mv['new_x']
        fp.y = mv['new_y']
        for p in fp.pads:
            p.global_x += dx
            p.global_y += dy
        moved = moved or abs(dx) > 1e-12 or abs(dy) > 1e-12
    if moved:
        # (...and every memo of the model's pads and copper dropped: the
        # foreign-pad arrays are versioned on the pad dict and its count,
        # neither of which a move changes, and the smoothing that read them
        # after a cap was moved straightened a supply track straight through
        # the pad's new place)
        from via_span import _forget_copper
        _forget_copper(pcb_data)
    return _cap_move_net_names(pcb_data, moves)


def cap_move_reweld_spec(config, pcb_data, moves) -> dict:
    """#666: the queued cap moves and the re-weld oracle's parameters,
    resolved from THIS run's config.

    route.py's re-weld is built from this on both fronts -- on the written
    file (CLI), or on a staged board in-run (GUI) -- and on the GUI front
    batch_route posts it as `results_data['pending_cap_moves']`, where the
    Route tab's applier moves the live footprint and, for a move the engine
    could not re-weld in-run, runs the staged-save oracle with it
    (`gui_utils.run_kicad_oracle_on_live_board`). One builder, so the
    re-welds cannot be priced differently. Each move gains `net_names`. The
    per-net maps travel by NAME (#1133, #1137): the oracle re-parses its
    board, and the GUI's staged save numbers its nets afresh. The widths are
    the power widths only, as the CLI's re-weld has always passed."""
    from kicad_oracle import oracle_net_widths_by_name
    out = []
    for mv in moves or []:
        m = {k: mv[k] for k in ('reference', 'new_x', 'new_y',
                                'new_rotation', 'net_ids') if k in mv}
        m['net_names'] = _cap_move_net_names(pcb_data, [mv])
        # GUI: where this move's re-weld ran -- 'in-run' (on a staged board
        # at the CLI's sequence point), 'none' (no net to weld), or
        # 'applier' (no staged board: the Route tab re-welds after apply).
        m['reweld'] = mv.get('_666_done') or 'applier'
        out.append(m)
    return {
        'moves': out,
        'nets': _cap_move_net_names(pcb_data, moves),
        'clearance': config.clearance,
        'track_width': config.track_width,
        'via_size': config.via_size,
        'via_drill': config.via_drill,
        'grid_step': config.grid_step,
        'track_via_clearance': config.clearance,
        'hole_to_hole_clearance': config.hole_to_hole_clearance,
        'layer_clearances': dict(config.layer_clearances or {}),
        'layers': list(config.layers or []),
        'layer_costs': (list(config.layer_costs)
                        if getattr(config, 'layer_costs', None) else []),
        'net_widths_by_name': oracle_net_widths_by_name(
            config, pcb_data.nets, fields=('power_net_widths',)),
        'net_clearances_by_name': config.net_clearances_by_name(pcb_data.nets),
        # #1290: the run's resolved edge floor and #581 same-net pad via
        # clearance -- a re-weld is this run's copper like any other.
        'board_edge_clearance': config.board_edge_clearance,
        'same_net_pad_clearance': config.same_net_pad_clearance,
    }


def escape_keepout_refusal(pcb_data, segments, vias):
    """Why the bare-ball escape's copper may not ship ('' when it may) (#1778):
    `check_drc.copper_keepout_gate`, which judges a board rule area that
    forbids tracks or vias and a net-filtered keep-out binding the net, as
    KiCad's items_not_allowed does. Free on a board with neither."""
    from check_drc import copper_keepout_gate
    gate = copper_keepout_gate(pcb_data)
    return gate(segments, vias) if gate else ''


def _pour_nets_reached(pcb_data, net_id, segments, vias):
    """The nets other than `net_id` with a pour on a copper layer `segments`
    and `vias` stand on, whose outline reaches their box (the clearance and a
    fill's least width beyond it): the nets that copper may cut a pad off its
    pour of."""
    from geometry_utils import via_copper_layers
    layers = {s.layer for s in segments}
    for v in vias:
        layers.update(via_copper_layers(v, pcb_data.board_info.copper_layers))
    pts = ([(s.start_x, s.start_y, s.width) for s in segments]
           + [(s.end_x, s.end_y, s.width) for s in segments]
           + [(v.x, v.y, v.size) for v in vias])
    if not pts:
        return []
    m = max(w for _x, _y, w in pts) / 2 + 1.0
    x0, x1 = min(p[0] for p in pts) - m, max(p[0] for p in pts) + m
    y0, y1 = min(p[1] for p in pts) - m, max(p[1] for p in pts) + m
    out = set()
    for z in (getattr(pcb_data, 'zones', None) or ()):
        if not z.net_id or z.net_id == net_id or z.net_id in out \
                or z.layer not in layers or not z.polygon:
            continue
        zx = [q[0] for q in z.polygon]
        zy = [q[1] for q in z.polygon]
        if min(zx) <= x1 and max(zx) >= x0 and min(zy) <= y1 and max(zy) >= y0:
            out.add(z.net_id)
    return sorted(out)


def route_boxed_first(pcb_data, config, net_ids, net_clearances=None, keep=None, scope=None):
    """THE NETS A RUN'S PLAN LEAVES WITH NO ROUTE OF THEIR OWN (plan_together's `boxed`: no way from their pads on the
    plan's map; `shared`: a way only over ground a kept route takes; `close` and `keepout`: a way found and not kept
    as drawn -- which may be one the run's search cannot take, the plan reading a via at its exact reach), each
    routed by this module's scoped search before the run lays a route -> {net id: a result to lay as a planned route}.

    A ball inside a fine-pitch array whose neighbours each have a via of their own stands in a pocket of vias a pitch
    apart. The narrowest track the board allows passes between two of them only where its centre runs on the line
    between them, and the run's grid has no cell there that its keep-out, rounded up to whole cells, leaves open: the
    plan and the search find no way out at the run's grid, at any width. This module's finer grid and floor sizes
    have one -- but by the end of the run, where the rescue asks, the routes laid since have closed it. So these nets
    are asked first: each gap of the net (its pieces, as the rescue finds them) in a window of the gap's own box and
    as much room round it as the cell budget leaves at the finest grid (fit_gap), through free space only, among the
    routes the run lays first (`keep` {net id: the plan's result}, held on the board while the searches run) and the
    nets routed here before it. A net is asked at the run's own grid and sizes first: the plan reads a way in windows of
    its own. NO PLANNED ROUTE MOVES FOR ONE: who still has none was left by the plan after its turns, those it stood on
    settled without it, and the exchange after the run's loop (plan_gives_way) moves routes for it and is taken whole or
    not at all. Lifted here for it and asked one at a time after it, a dozen planned routes were not all joined again,
    turn after turn. The nets are asked in turn, and again with the ones a turn left open first, while that leaves fewer
    open.

    The routes found here must not cut off the pads the run joins later: a piece of a net of the run (`scope`, all
    nets if None) beside the copper found here, within plan_together's JOIN_MM of the rest of its net, that this
    search joins on the board without that copper and not with it, has its join held on the board, and the nets
    are asked again (at most plan_together's CUT_PASSES times). A net every gap of which is joined is returned: the
    loop lays it first with the plan's routes, and no later net of the run rips it. A net left open is the run's
    search's, as before."""
    keep = dict(keep or {})
    if not net_ids:
        return {}
    from plan_together import JOIN_MM, CUT_PASSES
    t0 = time.time()
    held = [x for r in keep.values() for x in r.get('new_segments') or ()], [x for r in keep.values() for x in r.get('new_vias') or ()]
    scope = None if scope is None else set(scope)

    def _put(segs, vias):
        pcb_data.segments.extend(segs)
        pcb_data.vias.extend(vias)
        pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1

    def _take(segs, vias):
        si, vi = {id(x) for x in segs}, {id(x) for x in vias}
        if si:
            pcb_data.segments[:] = [x for x in pcb_data.segments if id(x) not in si]
        if vi:
            pcb_data.vias[:] = [x for x in pcb_data.vias if id(x) not in vi]
        pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1

    def _copper(edges_of):
        return ([x for es in edges_of for r, _u in es for x in r['new_segments']],
                [x for es in edges_of for r, _u in es for x in (r.get('new_vias') or [])])

    def _join(net_id, run_grid=False):
        """the net's gaps routed in turn, each laid as it is found -> [(result, rung config)], every gap joined
        (its copper left on the board), or None (its copper taken back). run_grid: at the run's own grid and sizes
        (_attempt_edge's run_grid)"""
        num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
        if num <= 1:
            return None
        edges, failed_gaps, attempts = [], set(), 0
        # (each part but the main one joined once, and each asked once in vain: a net is joined here whole or not
        # at all, so its tries are its own count of parts)
        tries = 2 * (num - 1)
        while attempts < tries and num > 1:
            main = _main_component(comp_pads)
            gaps = []
            for cid, pts in comp_points.items():
                if cid == main or cid not in comp_pads:
                    continue
                pair = _closest_pair(comp_points[main], pts)
                if pair is None:
                    continue
                key = _gap_key(pair, comp_points, cid)
                if key not in failed_gaps:
                    gaps.append((key, pair, cid))
            if not gaps:
                break
            gaps.sort(key=lambda g: g[1][0])
            key, gap, gap_cid = gaps[0]
            attempts += 1
            result, used = _attempt_edge(pcb_data, net_id, gap, config, net_clearances,
                                         island_points=comp_points.island(gap_cid), fit_gap=True, run_grid=run_grid)
            if result is None:
                failed_gaps.add(key)
                continue
            _put(result['new_segments'], result.get('new_vias') or [])
            n2, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
            if n2 >= num:
                _take(result['new_segments'], result.get('new_vias') or [])
                num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
                failed_gaps.add(key)
                continue
            num = n2
            edges.append((result, used))
        if num > 1:
            _take(*_copper([edges]))
            return None
        return edges

    def _turn(ask):
        """one turn over `ask` on the board as it stands -> (got {net: edges}, open [nets left open]); the board as it was after"""
        got = {}
        for net_id in ticking(ask):
            e = _join(net_id, run_grid=True) or _join(net_id) if net_id in pcb_data.nets else None
            if e:
                got[net_id] = e
        _take(*_copper(got.values()))
        return got, [n for n in ask if n not in got and n in pcb_data.nets]

    def _cut_joins(got):
        """the joins of the run's other nets the copper of `got` cuts off ([result], each held on the board): a piece
        of such a net beside that copper, within JOIN_MM of the rest of its net, joined by the scoped search with the
        copper off the board and not with it on"""
        import numpy as np
        segs, vias = _copper(got.values())
        if not segs and not vias:
            return []
        _put(segs, vias)
        cut = []
        try:
            ax = np.array([s.start_x for s in segs] + [v.x for v in vias], dtype=float)
            ay = np.array([s.start_y for s in segs] + [v.y for v in vias], dtype=float)
            bx = np.array([s.end_x for s in segs] + [v.x for v in vias], dtype=float)
            by = np.array([s.end_y for s in segs] + [v.y for v in vias], dtype=float)
            dx, dy = bx - ax, by - ay
            ll = np.maximum(dx * dx + dy * dy, 1e-12)

            def _near(p):
                t = np.clip(((p.global_x - ax) * dx + (p.global_y - ay) * dy) / ll, 0.0, 1.0)
                return bool((np.hypot(ax + t * dx - p.global_x, ay + t * dy - p.global_y) <= JOIN_MM).any())

            mine = set(got) | set(net_ids) | set(keep)
            nets = sorted(nid for nid, ps in pcb_data.pads_by_net.items()
                          if nid and nid not in mine and (scope is None or nid in scope)
                          and len(ps) > 1 and any(_near(p) for p in ps))
            for nid in ticking(nets):
                num, cp, cpads = _net_component_info(pcb_data, nid)
                if num <= 1:
                    continue
                for cid, pads in sorted(cpads.items()):
                    if not any(_near(p) for p in pads):
                        continue
                    # (the nearest point of the rest of the net, every one of them read: the rest of a rail is
                    # many points, and the one beside the piece must not be sampled away)
                    P = np.asarray(cp.get(cid, []) or [(p.global_x, p.global_y) for p in pads], dtype=float)
                    R = np.asarray([pt for c, pts in cp.items() if c != cid and c in cpads for pt in pts]
                                   or np.empty((0, 2)), dtype=float).reshape(-1, 2)
                    lo, hi = P.min(axis=0) - JOIN_MM, P.max(axis=0) + JOIN_MM
                    R = R[((R >= lo) & (R <= hi)).all(axis=1)]
                    if not len(R):
                        continue
                    # (some of the piece's points at a time: of two rails all at once were 1.6 GB)
                    many, near = max(1, 1_000_000 // len(R)), []
                    for k in range(0, len(P), many):
                        d2 = ((P[k:k + many, None, :] - R[None, :, :]) ** 2).sum(axis=-1)
                        at = int(np.argmin(d2))
                        near.append((float(d2.flat[at]), k + at // len(R), at % len(R)))
                    far, i, j = min(near)
                    pair = (math.sqrt(far), float(R[j, 0]), float(R[j, 1]), float(P[i, 0]), float(P[i, 1]))
                    if pair[0] > JOIN_MM:
                        continue
                    isl = cp.island(cid)
                    r, _u = _attempt_edge(pcb_data, nid, pair, config, net_clearances, island_points=isl)
                    if r is not None:
                        continue
                    _take(segs, vias)
                    r, _u = _attempt_edge(pcb_data, nid, pair, config, net_clearances, island_points=isl)
                    _put(segs, vias)
                    if r is not None:
                        _put(r['new_segments'], r.get('new_vias') or [])
                        cut.append(r)
                        print(f"  A join of {pcb_data.nets[nid].name} at ({pair[3]:.2f}, {pair[4]:.2f}) "
                              f"({pair[0]:.2f} mm) cut off by the routes found first: held clear, asked again")
                        break
        finally:
            _take(segs, vias)
        return cut

    _put(*held)
    reserved, best, turn, ask = [], None, 0, list(net_ids)
    try:
        for _pass in range(CUT_PASSES + 1):
            seen, best = set(), None
            while tuple(ask) not in seen:
                seen.add(tuple(ask))
                turn += 1
                got, open_ = _turn(ask)
                print(f"  Turn {turn}: {len(got)} of {len(ask)} joined"
                      + (f"; open: {', '.join(pcb_data.nets[n].name for n in open_)}" if open_ else ''))
                better = best is None or len(open_) < len(best[1])
                if better:
                    best = (got, open_, ask)
                if not open_ or not better:
                    break
                ask = open_ + [n for n in ask if n in got]
            cut = _cut_joins(best[0]) if _pass < CUT_PASSES else []
            if not cut:
                break
            reserved += cut
            # (asked again from the order the best turn had)
            ask = list(best[2])
    finally:
        _take(*held)
        _take([x for r in reserved for x in r['new_segments']], [x for r in reserved for x in (r.get('new_vias') or [])])
    got = best[0] if best else {}
    out = {}
    for net_id, edges in got.items():
        segs, vias = _copper([edges])
        _note_rungs(pcb_data, config, [(net_id, u, r) for r, u in edges], 'net routed first at the fine grid')
        widths = sorted({round(float(x.width), 4) for x in segs})
        print(f"  Routed first at grid {min(u.grid_step for _r, u in edges):g}: {pcb_data.nets[net_id].name} "
              f"({len(segs)} segs, {len(vias)} vias, track {'/'.join(f'{w:g}' for w in widths)})")
        out[net_id] = {'new_segments': segs, 'new_vias': vias,
                       'iterations': sum(r.get('iterations', 0) for r, _u in edges), 'planned': True}
    print(f"Plan: {len(out)} of {len(net_ids)} net(s) the plan left with no route of their own routed first "
          f"({turn} turn(s), {time.time() - t0:.1f} s)"
          + (f"; {len(reserved)} join(s) of nets routed later kept clear" if reserved else ''), flush=True)
    return out


def _rejoin_parts(pcb_data, net_id, config, net_clearances, parts_goal, used_out=None, run_sizes=False):
    """The net's parts joined again by this module's search, each way laid as it is found, until it stands in no more
    than `parts_goal` parts -> its part count after (the ways it laid stay on the board; the caller undoes them). A way
    that leaves the net in no fewer parts is taken back at once. `used_out`: a list each kept way's (net id, rung
    config, way) is appended to, for the caller to disclose once it keeps them (_note_rungs). `run_sizes`: at the run's
    own sizes alone (_attempt_edge)."""
    from pcb_modification import add_route_to_pcb_data, remove_route_from_pcb_data
    num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
    failed, tries = set(), _gap_tries(num)
    while num > parts_goal and tries > 0:
        tries -= 1
        main = _main_component(comp_pads)
        gaps = []
        for cid, pts in comp_points.items():
            if cid == main or cid not in comp_pads:
                continue
            pair = _closest_pair(comp_points[main], pts)
            if pair is None:
                continue
            key = _gap_key(pair, comp_points, cid)
            if key not in failed:
                gaps.append((pair[0], key, pair, cid))
        if not gaps:
            break
        _d, key, gap, cid = min(gaps)
        result, used = _attempt_edge(pcb_data, net_id, gap, config, net_clearances,
                                     island_points=comp_points.island(cid), fit_gap=True, run_sizes=run_sizes)
        if result is None:
            failed.add(key)
            continue
        add_route_to_pcb_data(pcb_data, result, debug_lines=config.debug_lines)
        n2, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
        if n2 >= num:
            # (a way that joined nothing -- the window read the parts apart that the board has together -- goes
            # again at once: kept, it would ship as dead copper with the transaction)
            remove_route_from_pcb_data(pcb_data, result)
            num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
            failed.add(key)
            continue
        num = n2
        if used_out is not None:
            used_out.append((net_id, used, result))
    return num


def _note_rungs(pcb_data, config, used, site):
    """the narrowings of the ways KEPT, each against the sizes its net was asked at (`used`: [(net id, rung config,
    way)], as _rejoin_parts gives them; the way may be left out): a clearance below the run's (note_clearance_used,
    which also lowers the board's running minimum), a narrower track, a smaller via (fab_tiers.note_narrowing) -- as
    the rescue's own joins disclose theirs. The track is the way's, as drawn: one asked at its net's own width may
    have a neck in it."""
    from fab_tiers import note_narrowing
    from plane_pad_tap import note_clearance_used
    for nid, u, *way in used:
        if u is None:
            continue
        name = getattr((getattr(pcb_data, 'nets', None) or {}).get(nid), 'name', None)
        if u.clearance < config.clearance - 1e-9:
            note_clearance_used(pcb_data, u.clearance, net_id=nid, requested=config.clearance, site=site)
        try:
            L0 = config.layers[0]
            tracks = [(config.get_net_track_width(nid, s.layer), s.width) for r in way for s in r['new_segments']]
            note_narrowing(nid, 'track_width',
                           *max(tracks or [(config.get_net_track_width(nid, L0), u.get_net_track_width(nid, L0))],
                                key=lambda w: w[0] - w[1]), site, net_name=name)
            note_narrowing(nid, 'via_diameter', config.net_via(nid)[0], u.net_via(nid)[0], site, net_name=name)
        except Exception:                                       # noqa: BLE001
            pass


def _exchange_gap(state, net_id, gap, island_points, net_clearances, pocket=None):
    """A GAP OF A NET WHOSE ONLY WAY ANOTHER NET'S ROUTE OF THIS RUN TAKES, asked with that route moved: a transaction
    -> (the gap's result, its rung config, {moved net id: (pieces taken, pieces laid)}), or None with the board as it
    was.

    The gap is asked again (fit_gap, as the second window asks it) with the routes of this run of the other nets in
    the gap's box and RESCUE_EXCHANGE_WINDOW round it taken off the board: only the routes protected_nets.
    exchange_refusal lifts (never copper the step was handed, locked or held copper). Where it now has a way, the
    pieces of those routes the way cannot stand beside are taken, the way is laid, and each net that lost a piece is
    joined again by this module's search in free space (no further move). The transaction is kept only if the net has
    fewer parts, every moved net as few as before, and no pour the new copper reaches has a pad more off it; the moved
    nets' results then hold their new copper in place of what was taken. Otherwise the board is restored exactly.
    POCKET: the ground a side of the gap stands in (Pocket): no question where none of those routes comes near what closes it.
    On success the gap's own copper is NOT on the board: the caller lays it as any rescued gap's."""
    from kicad_parser import is_immutable_copper
    from protected_nets import exchange_refusal
    from rip_restore import _conflict_sweep
    from rip_up_reroute import copper_alone
    pcb_data, config = state.pcb_data, state.config
    routed = getattr(state, 'routed_results', None) or {}
    mark = getattr(pcb_data, '_input_copper', None)
    handed = mark[0] if mark else frozenset()
    owner = {}
    for nid, r in routed.items():
        if nid == net_id or not r or exchange_refusal(pcb_data, nid):
            continue
        for o in list(r.get('new_segments') or ()) + list(r.get('new_vias') or ()):
            if id(o) not in handed and not is_immutable_copper(o):
                owner[id(o)] = nid
    if not owner:
        return None
    _d, ax, ay, bx, by = gap
    m = defaults.RESCUE_EXCHANGE_WINDOW
    x0, y0, x1, y1 = min(ax, bx) - m, min(ay, by) - m, max(ax, bx) + m, max(ay, by) + m
    lift_s = [s for s in pcb_data.segments if id(s) in owner
              and max(s.start_x, s.end_x) >= x0 and min(s.start_x, s.end_x) <= x1
              and max(s.start_y, s.end_y) >= y0 and min(s.start_y, s.end_y) <= y1]
    lift_v = [v for v in pcb_data.vias if id(v) in owner and x0 <= v.x <= x1 and y0 <= v.y <= y1]
    if pocket:
        x0, y0, x1, y1 = pocket.box
        if not any(max(s.start_x, s.end_x) + s.width / 2 >= x0 and min(s.start_x, s.end_x) - s.width / 2 <= x1 and max(s.start_y, s.end_y) + s.width / 2 >= y0
                   and min(s.start_y, s.end_y) - s.width / 2 <= y1 for s in lift_s) and not any(
                x0 <= v.x + v.size / 2 and v.x - v.size / 2 <= x1 and y0 <= v.y + v.size / 2 and v.y - v.size / 2 <= y1 for v in lift_v):
            return None
    if not lift_s and not lift_v:
        return None
    segs0, vias0 = list(pcb_data.segments), list(pcb_data.vias)

    def _restore():
        pcb_data.segments[:] = segs0
        pcb_data.vias[:] = vias0
        pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1

    lifted = {id(o) for o in lift_s + lift_v}
    pcb_data.segments[:] = [s for s in segs0 if id(s) not in lifted]
    pcb_data.vias[:] = [v for v in vias0 if id(v) not in lifted]
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    try:
        result, used_cfg = _attempt_edge(pcb_data, net_id, gap, config, net_clearances,
                                         island_points=island_points, fit_gap=True)
    finally:
        _restore()
    if result is None:
        return None
    way_s, way_v = list(result['new_segments']), list(result.get('new_vias') or [])
    way = copper_alone(pcb_data, way_s, way_v)
    take = [o for o in lift_s if _conflict_sweep(way, config, set(), [o], [])]
    take += [o for o in lift_v if _conflict_sweep(way, config, set(), [], [o])]
    moved = sorted({owner[id(o)] for o in take})
    before = {n: _net_component_info(pcb_data, n)[0] for n in moved}
    num0 = _net_component_info(pcb_data, net_id)[0]
    taken = {id(o) for o in take}
    pcb_data.segments[:] = [s for s in segs0 if id(s) not in taken] + way_s
    pcb_data.vias[:] = [v for v in vias0 if id(v) not in taken] + way_v
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    ok = True
    rejoined = []
    for n in moved:
        if _rejoin_parts(pcb_data, n, config, net_clearances, before[n], used_out=rejoined) > before[n]:
            ok = False
            break
    if ok:
        ok = _net_component_info(pcb_data, net_id)[0] < num0
    laid_s, laid_v = [], []
    if ok:
        old_s, old_v = {id(s) for s in segs0}, {id(v) for v in vias0}
        way_ids = {id(o) for o in way_s + way_v}
        laid_s = [s for s in pcb_data.segments if id(s) not in old_s and id(s) not in way_ids]
        laid_v = [v for v in pcb_data.vias if id(v) not in old_v and id(v) not in way_ids]
        # (the pours all the new copper reaches: none may have a pad more off it than on the board it started from)
        pours = sorted({n for s, v in ((way_s, way_v), (laid_s, laid_v))
                        for n in _pour_nets_reached(pcb_data, net_id, s, v)} - set(moved))
        if pours:
            after = {n: _net_component_info(pcb_data, n)[0] for n in pours}
            now_s, now_v = list(pcb_data.segments), list(pcb_data.vias)
            _restore()
            ok = all(after[n] <= _net_component_info(pcb_data, n)[0] for n in pours)
            pcb_data.segments[:] = now_s
            pcb_data.vias[:] = now_v
            pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    if not ok:
        _restore()
        return None
    _note_rungs(pcb_data, config, rejoined, 'rescue exchange: a moved net joined again')
    out = {}
    for n in moved:
        r = routed[n]
        gone = {id(o) for o in take if owner[id(o)] == n}
        mine_s = [s for s in laid_s if s.net_id == n]
        mine_v = [v for v in laid_v if v.net_id == n]
        for key, mine in (('new_segments', mine_s), ('new_vias', mine_v)):
            if r.get(key) is None:
                r[key] = []
            r[key][:] = [o for o in r[key] if id(o) not in gone] + mine
        out[n] = ([o for o in take if owner[id(o)] == n], mine_s + mine_v)
        record_net_event(state, n, "exchange_moved",
                         {"for_net": pcb_data.nets[net_id].name,
                          "taken": len(out[n][0]), "laid": len(out[n][1])})
    # (the gap's own way leaves the board: the caller lays it)
    way_ids = {id(o) for o in way_s + way_v}
    pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in way_ids]
    pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in way_ids]
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    from obstacle_cache import refresh_net_obstacles
    refresh_net_obstacles(getattr(state, 'working_obstacles', None), getattr(state, 'net_obstacles_cache', None),
                          pcb_data, config, list(moved))
    return result, used_cfg, out


def _plan_copper(state, net_id):
    """the copper of a net's route of this run that a re-plan may take up: its result's tracks and vias, never copper
    the step was handed, nor locked or held copper -> (segments, vias)"""
    from kicad_parser import is_immutable_copper
    mark = getattr(state.pcb_data, '_input_copper', None)
    handed = mark[0] if mark else frozenset()
    r = (getattr(state, 'routed_results', None) or {}).get(net_id) or {}
    return ([s for s in r.get('new_segments') or () if id(s) not in handed and not is_immutable_copper(s)],
            [v for v in r.get('new_vias') or () if id(v) not in handed and not is_immutable_copper(v)])


def _replan(pcb_data, config, nets, net_clearances, taps=(), view=None, wide=True):
    """the nets `nets` planned again together, on the board as it stands (their own routes taken up), as the run's
    plan made them (plan_together: its base map built as the run's, its rounds), and with them the supply pads of
    `taps` (entries of the plan's own, tap_results), each given a via as the run's plan gave it one: each route the
    plan keeps, whole or as far as it reaches, and each via it finds one of those pads, is laid on the board -> the
    plan's report. `view`: the board the plan is made on where it is a part of this one (box_plan). `wide` False: a net of a
    width of its own is left at the run's track, for a caller that draws it wide once it keeps the plan"""
    import plan_together as PT
    on, poured, kw = view or pcb_data, sorted({t['net_id'] for t in taps}), {}
    if taps:
        # (a pad on a layer its net pours on is left to that pour unless it is named)
        pads = {t['tap'].rpartition(' at ')[2].split(' ')[0].rpartition('.') for t in taps}
        kw = dict(taps=PT.tap_nets(on, poured, pieces=True),
                  tap_pads={(ref, num) for ref, _dot, num in pads})
    of_plan = PT.at_rule_width(config, list(nets))
    base = PT.plan_base(on, of_plan, list(nets) + poured, net_clearances)
    small, small_ = PT.plan_small(on, of_plan, list(nets) + poured, net_clearances)
    routes, rep = PT.plan_routes(on, of_plan, list(nets), base, rounds=PT.ROUNDS, small=small, net_clearances=net_clearances, **kw)
    small = (*small_, rep['small']) if small_ else None
    asked = {t['tap'] for t in taps}
    joints = PT._idle_joints(pcb_data, of_plan, small)
    tap_ways = [t for t in rep.pop('tap_routes', []) if t[1] in asked]
    again = PT.tap_results(of_plan, tap_ways, small, joints)
    found = PT.route_results(of_plan, routes, small, joints)
    PT.neck_ends(pcb_data, config, [(nid, routes[nid], r) for nid, r in found.items()]
                 + [(nid, legs, t) for (nid, _name, legs), t in zip(tap_ways, again)])
    if wide:
        PT.draw_wide(pcb_data, of_plan, found, again)
    for r in list(found.values()) + again:
        pcb_data.segments.extend(r['new_segments'])
        pcb_data.vias.extend(r['new_vias'])
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    return rep


def _give_way_net(state, net_id, net_clearances, planned, taps=(), fine=False):
    """ONE NET THE PLAN'S ROUTES WALL IN, one transaction (plan_gives_way) -> (ways [result], [(net id taken up, what
    of it, pieces taken, pieces laid)], [(net id, rung config)] of the joins a moved net needed again, why) -- ways
    None and the board as it was when the net is not joined whole, `why` saying what stopped it.

    Each gap of the net, nearest first, is asked at the run's own grid and sizes (its own width: a supply net's) with
    the routes of the planned nets `planned`, and the vias the plan gave the supply pads of `taps` (tap_results'
    entries), in the gap's box and RESCUE_EXCHANGE_WINDOW round it taken off the board for the search, each at the
    price of laying it again (_price_lifted). `fine`: a gap with no way so is asked once more as the rescue asks one
    first -- its finer grid, its window, its budget of steps, the sizes still the run's: two pads whose row lies
    between the run's grid lines have a way there and none on the run's grid. Where it has a way, the planned nets whose copper the way cannot stand
    beside are taken up WHOLE, a supply pad's via with the track to it (their copper off the board from then on, for
    the gaps after it too) and the way is laid. Only once every gap is joined are the nets taken up planned again,
    each supply pad given another via by the same plan -- together, once, round all the ways (_replan), a net the plan
    leaves short joined by this module's search -- and the transaction kept only if each of them stands in no more parts
    than before and no pour the new copper reaches has a pad more off it: the nets taken up then hold their new
    copper in place of their old. A net with no gap needing a planned route moved is no wall of the plan's, and the
    rescue's to join. On success the ways are NOT on the board: the caller lays them."""
    from rip_restore import _conflict_sweep
    from rip_up_reroute import copper_alone
    pcb_data, config = state.pcb_data, state.config
    routed = state.routed_results
    # (what may be taken up, each an agent of its own: (0, a planned net's id) or (1, the number of a supply pad's via))
    copper = {(0, n): sum(_plan_copper(state, n), []) for n in planned}
    copper.update({(1, k): list(t['new_segments']) + list(t['new_vias']) for k, t in enumerate(taps)})
    net_of = {k: k[1] if not k[0] else taps[k[1]]['net_id'] for k in copper}
    owner = {id(o): k for k, objs in copper.items() for o in objs}
    if not owner:
        return None, [], [], 'no planned route of this run'
    segs0, vias0 = list(pcb_data.segments), list(pcb_data.vias)

    def _bump():
        pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1

    def _restore():
        pcb_data.segments[:] = segs0
        pcb_data.vias[:] = vias0
        _bump()

    cap = max(1, config.max_rip_up_count)
    m = defaults.RESCUE_EXCHANGE_WINDOW
    moved, before, gone, ways, failed = [], {}, set(), [], set()
    num0, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
    num, tries = num0, _gap_tries(num0)
    while num > 1 and tries > 0:
        tries -= 1
        main = _main_component(comp_pads)
        gaps = []
        for cid, pts in comp_points.items():
            if cid == main or cid not in comp_pads:
                continue
            pair = _closest_pair(comp_points[main], pts)
            if pair is None:
                continue
            key = _gap_key(pair, comp_points, cid)
            if key not in failed:
                gaps.append((pair[0], key, pair, cid))
        if not gaps:
            break
        _d, key, gap, cid = min(gaps)
        isl = comp_points.island(cid)
        _d, ax, ay, bx, by = gap
        x0, y0, x1, y1 = min(ax, bx) - m, min(ay, by) - m, max(ax, bx) + m, max(ay, by) + m
        lift_s = [s for s in pcb_data.segments if id(s) in owner
                  and max(s.start_x, s.end_x) >= x0 and min(s.start_x, s.end_x) <= x1
                  and max(s.start_y, s.end_y) >= y0 and min(s.start_y, s.end_y) <= y1]
        lift_v = [v for v in pcb_data.vias if id(v) in owner and x0 <= v.x <= x1 and y0 <= v.y <= y1]
        here_s, here_v = list(pcb_data.segments), list(pcb_data.vias)
        lifted = {id(o) for o in lift_s + lift_v}
        if lifted:
            pcb_data.segments[:] = [s for s in here_s if id(s) not in lifted]
            pcb_data.vias[:] = [v for v in here_v if id(v) not in lifted]
            _bump()
        agents = [(net_of[k], [o for o in lift_s + lift_v if owner[id(o)] == k])
                  for k in sorted({owner[id(o)] for o in lift_s + lift_v})]
        try:
            result, _used = _attempt_edge(pcb_data, net_id, gap, config, net_clearances,
                                          island_points=isl, run_grid=True, lifted=agents)
            if result is None and fine and agents:
                result, _used = _attempt_edge(pcb_data, net_id, gap, config, net_clearances, island_points=isl,
                                              fit_gap=True, run_sizes=True, lifted=agents)
        finally:
            if lifted:
                pcb_data.segments[:] = here_s
                pcb_data.vias[:] = here_v
                _bump()
        if result is None:
            failed.add(key)
            continue
        way_s, way_v = list(result['new_segments']), list(result.get('new_vias') or [])
        way = copper_alone(pcb_data, way_s, way_v)
        # (a route the way passes at the clearance itself, which measures a rounding error under it, is not in its way)
        take = [o for o in lift_s if _conflict_sweep(way, config, set(), [o], [], tol=1e-6)]
        take += [o for o in lift_v if _conflict_sweep(way, config, set(), [], [o], tol=1e-6)]
        new = sorted({owner[id(o)] for o in take} - set(moved))
        if len(moved) + len(new) > cap:
            failed.add(key)
            continue
        for k in new:
            # (a net taken up leaves the board whole, for this gap's way and for every gap after it; it is planned
            # again once every gap is joined)
            if net_of[k] not in before:
                before[net_of[k]] = _net_component_info(pcb_data, net_of[k])[0]
            gone |= {id(o) for o in copper[k]}
            moved.append(k)
        pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in gone] + way_s
        pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in gone] + way_v
        _bump()
        n2, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
        if n2 >= num:
            # (a way that joined nothing goes again at once; the nets it alone took up stay up only if a later gap
            # needs them too -- otherwise the transaction ends with them planned again as they were)
            way_ids = {id(o) for o in way_s + way_v}
            pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in way_ids]
            pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in way_ids]
            _bump()
            num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
            failed.add(key)
            continue
        num = n2
        ways.append(result)
    if num > 1:
        _restore()
        return None, [], [], (f"{len(ways)} of its gaps had a way, {num} part(s) left: not joined whole" if ways
                              else 'no gap had a way with the planned routes near it taken up')
    if not moved:
        _restore()
        return None, [], [], 'no planned route stands on its ways: no wall of the plan'
    _replan(pcb_data, config, [n for tap, n in moved if not tap], net_clearances,
            taps=[taps[k] for tap, k in moved if tap])
    rejoined, ok = [], True
    for n in sorted(before):
        if _net_component_info(pcb_data, n)[0] > before[n]:
            _rejoin_parts(pcb_data, n, config, net_clearances, before[n], used_out=rejoined)
        if _net_component_info(pcb_data, n)[0] > before[n]:
            ok = False
            break
    old_s, old_v = {id(s) for s in segs0}, {id(v) for v in vias0}
    way_ids = {id(o) for r in ways for o in list(r['new_segments']) + list(r.get('new_vias') or [])}
    laid_s = [s for s in pcb_data.segments if id(s) not in old_s and id(s) not in way_ids]
    laid_v = [v for v in pcb_data.vias if id(v) not in old_v and id(v) not in way_ids]
    if ok:
        # (the pours all the new copper reaches: none may have a pad more off it than on the board it started from)
        new_s = [s for s in pcb_data.segments if id(s) not in old_s]
        new_v = [v for v in pcb_data.vias if id(v) not in old_v]
        pours = sorted(set(_pour_nets_reached(pcb_data, net_id, new_s, new_v)) - set(before))
        if pours:
            after = {n: _net_component_info(pcb_data, n)[0] for n in pours}
            now_s, now_v = list(pcb_data.segments), list(pcb_data.vias)
            _restore()
            ok = all(after[n] <= _net_component_info(pcb_data, n)[0] for n in pours)
            pcb_data.segments[:] = now_s
            pcb_data.vias[:] = now_v
            _bump()
    if not ok:
        _restore()
        return None, [], [], 'a net taken up could not be joined again as it was'
    out = []
    for n in sorted(before):
        r = routed.get(n)
        mine_s = [s for s in laid_s if s.net_id == n]
        mine_v = [v for v in laid_v if v.net_id == n]
        pads = [taps[k]['tap'].rpartition(' at ')[2] for tap, k in moved if tap and taps[k]['net_id'] == n]
        taken = [o for k in moved if net_of[k] == n for o in copper[k]]
        out.append((n, f"{pcb_data.nets[n].name}" + (f" at {', '.join(pads)}" if pads else ''), taken, mine_s + mine_v))
        if pads:
            # (a supply pad's via is in no net's result: the run ships it by the channel of its stubs' layer-swap vias
            # (route.py). Taken up it leaves that channel; what is laid in its place goes with its net's result, which
            # every later pass keeps on the board)
            for name in ('all_swap_segments', 'all_swap_vias'):
                held = getattr(state, name, None)
                if held:
                    held[:] = [o for o in held if id(o) not in gone]
            new = {'net_name': pcb_data.nets[n].name, 'net_id': n, 'new_segments': mine_s, 'new_vias': mine_v,
                   'iterations': 0}
            if r is None:
                state.results.append(new)
            else:
                _fold_into_result(state, r, new)
            continue
        for key, mine in (('new_segments', mine_s), ('new_vias', mine_v)):
            if r.get(key) is None:
                r[key] = []
            r[key][:] = [o for o in r[key] if id(o) not in gone] + mine
    pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in way_ids]
    pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in way_ids]
    _bump()
    from obstacle_cache import refresh_net_obstacles
    refresh_net_obstacles(getattr(state, 'working_obstacles', None), getattr(state, 'net_obstacles_cache', None),
                          pcb_data, config, sorted(before))
    return ways, out, rejoined, None


def plan_gives_way(state, single_ended_nets, net_clearances=None, cancel_check=None, after_rescue=False):
    """THE PLAN GIVES WAY TO A NET ITS ROUTES WALL IN (KICAD_PLAN_TOGETHER).

    The routes the run's plan kept are laid first and no lap of the run rips one (plan_together.KEPT): the plan is one
    consistent set. A net searched after them -- one with a plane or a rule of its own, or whose tree the plan kept in
    part -- whose way they take then has none, and ships open where the run without
    the plan joined it. Measured: a USB connector's supply pad walled in by one planned track of the data pair.

    So, once the run's loop is done, each net still open -- but a net with a
    plane, which the plane finalize joins by its pour after this pass -- is asked with the planned routes near each of
    its gaps taken off the board (_give_way_net): where every gap has a way at the run's own grid and sizes, the
    planned nets those ways cross are taken up whole, the ways laid, and the nets taken up planned again together
    round them, once, as the run's plan made them. A NET IS JOINED WHOLE OR NOT AT ALL: moved for a net that stays
    open, the planned routes only cost the later steps ground, so such a net is left as it was. A net joined whole keeps its ways as a route of the plan, which no lap rips and no later
    exchange takes up.

    A NET THE PLAN LAID ONLY IN PART IS OPEN LIKE ANY OTHER (plan_together: a signal of many pads, kept as far as a
    free way reached), and it is asked -- though it is a net of the plan, and its part is held as the planned routes
    are. The part laid STAYS: it is the net's own copper, so it walls in none of its pads and is where their ways
    end; taken up, every pad it joins would be one gap more to close, and one more to fail on. Read as planned and
    passed over, the last pad of a termination rail of thirty shipped open with one planned track before it, and
    nothing in the log said the rail had not been asked. So every net still open that is not asked is NAMED, with the
    reason.

    ASKED TWICE (route.py), by one rule: OTHER NETS ARE MOVED EARLY ONLY FOR WHAT THE RESCUE CANNOT GIVE WITHOUT A LOSS.
    Before the rescue the nets with a width of their own above the run's track are asked: the rescue joins them too,
    but narrowed. Every other net has nothing to lose there -- the rescue joins its gaps at a finer grid, most of them
    with no route moved -- so it is asked after the rescue (`after_rescue`), with every other net still open then: only
    the pads a planned route walls in are left, and only for those does a net give way. Measured, a rail of thirty
    pads with three gaps, two of them the rescue's: asked before it, five planned nets gave way; asked after it, one.
    (A gap with no way at the run's own grid refused such a net whole, too, until the rescue had joined it.) After the
    rescue a gap with no way on the run's grid is asked on the rescue's finer one as well: that the finer grid alone
    does not join it, the rescue has shown by then. The rescue's own exchange (_exchange_gap) moves a planned route
    too, but never one of a net the bus step routed; this pass may, for it takes only copper this run laid.

    -> a summary {'asked', 'recovered', 'left', 'moved', 'not_asked': {name: reason}}, or None when the run's plan
    kept no route it could take up."""
    import plan_together as PT
    from pcb_modification import add_route_to_pcb_data
    from protected_nets import protect_planned
    pcb_data, config = state.pcb_data, state.config
    routed = state.routed_results
    if not PT.KEPT:
        return None
    ncl = net_clearances if net_clearances is not None else (config.net_clearances or {})
    # (the nets this pass gave a way, at either of its asks: their tracks join the plan -- no lap rips them -- but stand
    # as found: none is taken up again for a later net, and a supply net among them is no net the plan can route at all)
    rippers = getattr(state, 'plan_gave_way_to', None)
    if rippers is None:
        rippers = state.plan_gave_way_to = set()
    head = 'Plan gives way' + (', asked again after the rescue' if after_rescue else '')

    def _planned():
        """the planned nets a re-plan may take up: kept by the plan (KEPT, with a result of this run), routable by it
        (plan_together.plannable_ids),
        and not a net this pass gave a way"""
        kept = [n for n, r in routed.items() if r and n in pcb_data.nets and pcb_data.nets[n].name in PT.KEPT
                and n not in rippers]
        return sorted(PT.plannable_ids(pcb_data, PT.at_rule_width(config, kept), kept, ncl))

    t0 = time.time()
    summary = {'asked': 0, 'recovered': [], 'left': [], 'moved': {}, 'not_asked': {}}
    # (a net with a plane is the plane finalize's, which joins its pads by the pour after this pass: moved for it here,
    # the planned routes took ground that finalize then needed -- measured, a supply net and the ground pour "improved"
    # here, both shipped open where the run without this pass joined them)
    from kicad_parser import plane_net_ids
    poured = plane_net_ids(pcb_data)
    # (the planned nets with a route of this run to take up: none in a later lap, whose planned routes are copper it was
    # handed. A net's own route is none of them: a net the plan laid in part is one of its own planned nets)
    routes = {n for n in _planned() if any(_plan_copper(state, n))}

    def _taps():
        """the supply pads' vias of the run's plan a gap may take up: those on the board as the plan
        laid them -- what this pass laid in the place of one it took up stands"""
        on = {id(o) for o in pcb_data.segments} | {id(o) for o in pcb_data.vias}
        return [t for t in getattr(config, '_planned_taps', None) or ()
                if all(id(o) in on for o in list(t['new_segments']) + list(t['new_vias']))]

    supply = bool(_taps())

    def _asked_width(net_id):
        return max(config.get_net_track_width(net_id, layer) for layer in config.layers)

    cands = []
    for net_name, net_id, kind in rescue_candidates(pcb_data, routed, single_ended_nets):
        why = ('it has a pour, and the plane finalize joins it by that' if net_id in poured else
               'no route of the plan laid in this run to take up for it' if not (supply or routes - {net_id}) else
               'no width of its own to lose in the rescue, so it is asked after it'
               if not after_rescue and _asked_width(net_id) <= config.track_width + 1e-9 else None)
        if why is None:
            cands.append((net_name, net_id, kind))
        elif _net_component_info(pcb_data, net_id)[0] > 1:
            summary['not_asked'][net_name] = why
    for why in sorted(set(summary['not_asked'].values())):
        names = [nm for nm, w in summary['not_asked'].items() if w == why]
        print(f"{head}: {len(names)} open net(s) not asked -- {why}: {', '.join(names)}", flush=True)
    if not routes and not supply:
        return None
    for net_name, net_id, kind in cands:
        if cancel_check and cancel_check():
            break
        num0 = _net_component_info(pcb_data, net_id)[0]
        if num0 <= 1:
            continue
        summary['asked'] += 1
        ways, moved, rejoined, why = _give_way_net(state, net_id, ncl, [n for n in _planned() if n != net_id], _taps(),
                                                   fine=after_rescue)
        if ways is None:
            summary['left'].append(net_name)
            print(f"  Plan gives way to {net_name}: not joined -- {why}", flush=True)
            continue
        from obstacle_cache import refresh_net_obstacles
        for r in ways:
            add_route_to_pcb_data(pcb_data, r, debug_lines=config.debug_lines)
            refresh_net_obstacles(getattr(state, 'working_obstacles', None),
                                  getattr(state, 'net_obstacles_cache', None), pcb_data, config, [net_id])
        num = _net_component_info(pcb_data, net_id)[0]
        drawn = [s.width for r in ways for s in r['new_segments']]
        print(f"  Plan gives way to {net_name}: {len(ways)} gap(s) joined ({num0} -> {num} part(s)); planned again "
              + ', '.join(f"{what} ({len(t)} piece(s) taken, {len(l)} laid)" for _n, what, t, l in moved)
              + (f"; drawn {min(drawn):.2f} to {max(drawn):.2f} mm wide, {_asked_width(net_id):.2f} asked"
                 if drawn and _asked_width(net_id) > config.track_width + 1e-9 else ''), flush=True)
        _note_rungs(pcb_data, config, rejoined, 'plan gives way: a planned route taken up joined again')
        for n, what, t, l in moved:
            summary['moved'].setdefault(net_name, []).append(what)
            record_net_event(state, n, "plan_gave_way", {"for_net": net_name, "taken": len(t), "laid": len(l)})
        merged = {'net_name': net_name, 'net_id': net_id,
                  'new_segments': [s for r in ways for s in r['new_segments']],
                  'new_vias': [v for r in ways for v in r.get('new_vias') or []],
                  'iterations': sum(r.get('iterations', 0) for r in ways),
                  'plan_gave_way': True}
        if kind == 'failed':
            if num > 1:
                merged['failed_pads_info'] = _unconnected_pads_info(_net_component_info(pcb_data, net_id)[2])
            state.results.append(merged)
            routed[net_id] = merged
            if net_id in state.remaining_net_ids:
                state.remaining_net_ids.remove(net_id)
            if net_id not in state.routed_net_ids:
                state.routed_net_ids.append(net_id)
        else:
            prev = routed[net_id]
            _fold_into_result(state, prev, merged)
            prev_failed = prev.get('failed_pads_info') or []
            still = ({} if num <= 1 else
                     {(p['component_ref'], p['pad_number'])
                      for p in _unconnected_pads_info(_net_component_info(pcb_data, net_id)[2])})
            new_failed = [p for p in prev_failed if (p['component_ref'], p['pad_number']) in still]
            if 'tap_pads_connected' in prev:
                prev['tap_pads_connected'] = prev.get('tap_pads_connected', 0) + len(prev_failed) - len(new_failed)
            prev['failed_pads_info'] = new_failed
        # (the net's way is a route of the plan from here on: no lap rips it, as none rips the others)
        PT.KEPT.add(net_name)
        rippers.add(net_id)
        protect_planned(pcb_data, net_name)
        state.restore_protected_net_ids.add(net_id)
        record_net_event(state, net_id, "plan_gave_way_to", {"fully_connected": num <= 1,
                                                              "components_before": num0, "components_after": num})
        summary['recovered'].append(net_name)
    if summary['asked']:
        print(f"{head}: {summary['asked']} open net(s) asked with the planned routes near them taken up: "
              f"{len(summary['recovered'])} joined whole"
              + (f" ({', '.join(summary['recovered'])})" if summary['recovered'] else '')
              + ("; planned again: " + '; '.join(f"{k}: {', '.join(v)}" for k, v in summary['moved'].items())
                 if summary['moved'] else '')
              + f" ({time.time() - t0:.1f} s)", flush=True)
    return summary


def rescue_candidates(pcb_data, routed_results, single_ended_nets):
    """The nets rescue_failed_nets attempts, in the order it attempts them,
    as (name, id, kind) rows: kind 'failed' for a net with no result (the
    rescue's copper becomes it), and 'partial' for a result the net has not
    finished (the rescue's copper is folded into it). A casualty's partial
    restore comes after every other candidate."""
    candidates = []
    restores = []
    for net_name, net_id in sorted(set(single_ended_nets)):
        if net_id not in pcb_data.nets:
            continue
        if len(pcb_data.pads_by_net.get(net_id, [])) < 2:
            continue
        result = routed_results.get(net_id)
        if result is None:
            candidates.append((net_name, net_id, 'failed'))
        elif result.get('failed_pads_info'):
            candidates.append((net_name, net_id, 'partial'))
        elif result.get('casualty_restore'):
            # The casualty reconcile's partial restore (branch D) is the
            # net's result but carries no failed_pads_info: it is the pre-rip
            # route's surviving pieces, "PARTIAL for a later pass". Read only
            # the pad debt and the net is neither failed nor partial, so the
            # rescue skipped it (#1758 follow-up: before #1758 registered
            # that restore as the net's result, the rescue took the net as
            # failed and recovered ottercast_audio's BT_UART_CTS; after it,
            # the net shipped in two pieces). The rescue's
            # _net_component_info still skips a net the checker grades
            # connected.
            #
            # Only branch D's restore. The #134 last resort's (route.py) has
            # been the net's result since #508 finding 8 and was never a
            # candidate; taking it too put 22 more nets ahead of the final
            # reconciliation on cparti_fpga's route step, which then shipped
            # 4 nets open against 1.
            #
            # LAST, after every net the rescue took before it read restores:
            # the rescue's copper is additive and each net's windows see the
            # copper of the nets before it, so a restore taken in name order
            # took the corridor of a net after it. Measured on ottercast's
            # route step: UART1_RX's rescue left WL_SDIO_D1, which the rescue
            # had fully reconnected, improved but open. Last, the nets the
            # rescue took before see the board they saw then.
            restores.append((net_name, net_id, 'partial'))
    return candidates + restores


def rescue_by_the_edge(state, single_ended_nets, **kw):
    """The nets still open for which the board is too narrow at the distance from
    its edge that its Board Setup asks, once more nearer to it (edge_descent).
    Asked after every other pass of the run, and only of a net that no order of
    routing joins as far off and some does nearer. The summary of
    `rescue_failed_nets`, or None where there is no such net."""
    pcb_data, config = state.pcb_data, state.config
    nearest = edge_descent.least(config, pcb_data)
    if nearest is None or not env_knobs.NET_RESCUE:
        return None
    from fab_tiers import not_the_edge
    named = {nid: name for name, nid, _kind in rescue_candidates(pcb_data, state.routed_results, single_ended_nets)
             if name not in not_the_edge() and edge_descent.nameable(name)}
    held = edge_descent.ruled(pcb_data, config, named)
    shut = edge_descent.walled_in(pcb_data, config, set(named) - held, nearest)
    not_the_edge().update(name for nid, name in named.items() if nid not in shut)
    if not shut:
        return None
    with edge_descent.bands_lifted(pcb_data):
        return rescue_failed_nets(state, [(named[n], n) for n in shut], nearest=nearest, **kw)


def rescue_failed_nets(state, single_ended_nets, net_clearances=None,
                       progress_callback=None, cancel_check=None, nearest=None):
    """Scoped fine-parameter rescue for every still-failed/partial net.
    ``nearest``: the pass of `rescue_by_the_edge`, whose one ask may stand
    that near to the board's edge.

    Returns a summary dict ({'attempted', 'recovered', 'improved',
    'unchanged', 'pads_reconnected', 'widths', 'time'}) or None when there was
    nothing to rescue (or KICAD_NET_RESCUE=0).

    'widths' is {net: {'requested_mm', 'delivered_mm', and when the rescue emitted width-bearing copper, rescue_* keys describing THIS RESCUE's segments only}} for every net the
    rescue touched -- the width provenance that used to vanish: the ladder
    re-routes at the floor and reports the net `recovered` with
    `failed_single` empty, so a 0.8mm request silently shipping as 0.15mm
    copper was visible only by measuring the board (test-board run 5,
    journal [6]). Consumers: route.py exports this dict verbatim under
    summary['rescue'].

    progress_callback(i, n, "Rescue: <net>") fires per candidate net (#527 --
    this phase can dominate a step's wall clock and used to sit behind one
    static GUI message); cancel_check is honored at net and edge-attempt
    boundaries -- rescue copper is purely additive, so aborting mid-pass
    ships whatever was recovered so far.
    """
    if not env_knobs.NET_RESCUE:
        return None
    from pcb_modification import add_route_to_pcb_data, remove_route_from_pcb_data
    from plane_pad_tap import note_clearance_used

    pcb_data = state.pcb_data
    config = state.config
    routed_results = state.routed_results

    candidates = rescue_candidates(pcb_data, routed_results,
                                   single_ended_nets)
    if not candidates:
        return None
    # LAST OF ALL (ask 3) a gap is asked without the mask openings that are
    # other nets': they are no copper, no net stays open for one, and their room
    # is still free, for every other net keeps off it (mask_openings). The run
    # names the nets that went through one.
    # (The pass of rescue_by_the_edge has one ask of its own, 4.)
    first_ask = 0 if nearest is None else 4
    last_ask = 4 if nearest is not None else 3 if mask_openings.bind(pcb_data, config) else 2

    if nearest is None:
        print(f"\nPer-net fine-parameter rescue (#331/#371): "
              f"{len(candidates)} candidate net(s)")
    else:
        print(f"\nToo narrow a board for the {config.board_edge_clearance:g} mm it asks from its edge: "
              f"{len(candidates)} net(s) asked once more, down to {nearest:g} mm from it")
    summary = {'attempted': 0, 'recovered': [], 'improved': [],
               'unchanged': [], 'pads_reconnected': 0, 'widths': {},
               'time': 0.0}
    pass_start = time.time()
    from single_ended_routing import _foreign_seg_digest
    copper = lambda: _foreign_seg_digest(pcb_data.segments, pcb_data.vias)          # noqa: E731 (which tracks and vias the board has now)

    for _cand_idx, (net_name, net_id, kind) in enumerate(candidates):
        if cancel_check and cancel_check():
            print("  Rescue cancelled")
            break
        if progress_callback:
            progress_callback(_cand_idx + 1, len(candidates),
                              f"Rescue: {net_name}")
        net_start = time.time()
        num0, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
        if num0 <= 1:
            # Checker says connected (zone credit etc.) - nothing to rescue,
            # and accounting stays whatever the run already decided.
            continue
        summary['attempted'] += 1
        print(f"  Rescuing {net_name} ({kind}, {num0} disconnected parts)")

        # #666 bare-ball escape rung: a stripped or never-fanned SMD ball
        # owns ZERO copper, and no scoped window enters its fenced BGA
        # pocket at nominal geometry -- the recorded signature is 'no
        # rippable blockers found' with a bare pad. Give each such pad a
        # dogbone escape (offset via + pad->via trace; the #589 wave-27
        # escape engine with via-in-pad clamp and fab-ladder rungs) BEFORE
        # gap routing, so the gap route / terminal escalation starts from a
        # via with full layer access instead of a fenced surface pad. The
        # cap-clearance step is deliberately NOT rerun (pre-route only,
        # #666: post-route it strands moved caps' joints, measured 6->13).
        tap_results = []
        num_start = num0
        if env_knobs.BARE_PAD_ESCAPE and nearest is None:
            from plane_pad_tap import tap_pad_with_escalation
            from kicad_parser import Segment as _Seg, Via as _Via
            try:
                from check_drc import make_off_board_test
                _off_board = make_off_board_test(pcb_data.board_info)
            except Exception:
                _off_board = None
            _tapped = 0
            for _pad in pcb_data.pads_by_net.get(net_id, []):
                if _tapped >= 4:
                    break
                if _pad.drill and _pad.drill > 0:
                    continue  # a barrel already reaches every layer
                if _off_board is not None and _off_board(_pad.global_x,
                                                        _pad.global_y):
                    # #291: an off-board pad is unreachable by definition --
                    # an escape via drawn for it lands outside the outline
                    # and can only end as board-edge DRC.
                    continue
                _px, _py = _pad.global_x, _pad.global_y
                _reach = max(_pad.size_x, _pad.size_y) / 2.0 + 0.35
                _bare = not any(
                    v.net_id == net_id and abs(v.x - _px) < _reach
                    and abs(v.y - _py) < _reach
                    for v in pcb_data.vias) and not any(
                    s.net_id == net_id
                    and (abs(s.start_x - _px) < _reach
                         and abs(s.start_y - _py) < _reach
                         or abs(s.end_x - _px) < _reach
                         and abs(s.end_y - _py) < _reach)
                    for s in pcb_data.segments)
                if not _bare:
                    continue
                # the net's own view: a .kicad_dru track ban forbids it
                # layers the run routes for others (#1527)
                from net_keepouts import config_for_nets
                if not escape_has_routable_layer(
                        _pad, config_for_nets(pcb_data, (net_id,), config)):
                    print(f"    bare-ball escape: {_pad.component_ref}."
                          f"{_pad.pad_number} skipped (no routable layer "
                          f"for its via to reach besides the pad's own; "
                          f"the rest are outside --layers or banned to the net)")
                    continue
                _cu = [l for l in _pad.layers if l.endswith('.Cu')]
                # the dogbone runs on the ball's layer: its .kicad_dru width
                # window there, not the layer-blind scalar
                try:
                    _fan_tw = (config.rule_width_bounds(net_id, _cu[0], config.track_width)
                               if _cu else config.track_width)
                except Exception:                              # noqa: BLE001
                    _fan_tw = config.track_width
                try:
                    _tr = tap_pad_with_escalation(
                        _pad, _cu[0] if _cu else None, net_id, pcb_data,
                        config, max_search_radius=1.5,
                        via_size=config.via_size,
                        via_drill=config.via_drill,
                        verbose=False, fine_for_all=True)
                except Exception:
                    _tr = None
                if not _tr or not _tr.success:
                    # FANOUT-RESCUE rung: on a fine-pitch array where the
                    # fab-floor via cannot fit between balls AT ALL (U3's
                    # 0.5mm pitch busts the half-pitch budget by 3um -- the
                    # RAM_LDM root cause) a plain dogbone tap can never
                    # succeed, and on ROUTED terrain the vialess pad-gap
                    # corridors are consumed too. The full fanout escape
                    # ladder (dogbone + lane-walk + via-in-pad clamp +
                    # surface rescue, net-scoped) is the machinery that
                    # validated 2/2 on exactly this class (#666/#652).
                    _fp = pcb_data.footprints.get(_pad.component_ref)
                    _gsegs, _gvias = [], []
                    # #666: the cap move(s) this escape needs, queued only
                    # once the escape SHIPS (below the would-short guard).
                    _capmv666 = []
                    if _fp is not None and len(_fp.pads) >= 12:
                        try:
                            from bga_fanout import generate_bga_fanout
                            # Post-route: nothing will move a cap off a
                            # rescue via -- every foreign passive is
                            # immovable for via legality (see
                            # immovable_foreign_pads).
                            pcb_data._fanout_all_foreign_immovable = True
                            try:
                                _ft, _fv, *_ = generate_bga_fanout(
                                    _fp, pcb_data, net_filter=[net_name],
                                    layers=list(config.layers),
                                    track_width=_fan_tw,
                                    clearance=config.clearance,
                                    via_size=config.via_size,
                                    via_drill=config.via_drill,
                                    escape_method='dogbone',
                                    layer_costs=getattr(config,
                                                        'layer_costs',
                                                        None),
                                    plane_drop='off',
                                    # #1070: THIS run's drill floor, not
                                    # the board's min_hole_to_hole.
                                    hole_to_hole_clearance=(
                                        config.hole_to_hole_clearance),
                                    # #1529: the route step's own class
                                    # map (ceiling-capped), not the file's.
                                    net_clearances=dict(
                                        config.net_clearances or {}))
                            finally:
                                pcb_data._fanout_all_foreign_immovable = \
                                    False
                        except (Exception, SystemExit) as _fe:
                            print(f"    (fanout-rescue error for "
                                  f"{_pad.component_ref}.{_pad.pad_number}:"
                                  f" {_fe})")
                            _ft, _fv = [], []
                        # PERMISSIVE retry (#666/IO_9): the strict attempt
                        # treats every passive as immovable; when it fails,
                        # allow a MOVABLE cap conflict -- but ship it ONLY
                        # with a verified relocation for the cap, recorded
                        # for the post-write scoped cap move + re-weld
                        # (route.py applies it to the written file; on the
                        # GUI the Route tab's applier moves the live
                        # footprint from results_data['pending_cap_moves'];
                        # the full clearance step is
                        # pre-route only, the scoped move is not). Gate on
                        # NET-FILTERED emptiness: the raw lists can carry
                        # partial copper of a failed escape.
                        _got_own = any(
                            t.get('net_id') == net_id
                            for t in (_ft or [])) or any(
                            v.get('net_id') == net_id
                            for v in (_fv or []))
                        if not _got_own \
                                and env_knobs.RESCUE_CAP_MOVE:
                            try:
                                _ft, _fv, *_ = generate_bga_fanout(
                                    _fp, pcb_data, net_filter=[net_name],
                                    layers=list(config.layers),
                                    track_width=_fan_tw,
                                    clearance=config.clearance,
                                    via_size=config.via_size,
                                    via_drill=config.via_drill,
                                    escape_method='dogbone',
                                    layer_costs=getattr(
                                        config, 'layer_costs', None),
                                    plane_drop='off',
                                    hole_to_hole_clearance=(
                                        config.hole_to_hole_clearance),
                                    net_clearances=dict(
                                        config.net_clearances or {}))
                            except (Exception, SystemExit):
                                _ft, _fv = [], []
                            if _ft or _fv:
                                _conf = _cap_conflicts(pcb_data, _fv,
                                                       net_id, config)
                                if _conf:
                                    _av_v = [_Via(
                                        x=v['x'], y=v['y'], size=v['size'],
                                        drill=v['drill'],
                                        layers=v.get('layers',
                                                     ['F.Cu', 'B.Cu']),
                                        net_id=net_id) for v in (_fv or [])]
                                    _av_s = [_Seg(
                                        start_x=t['start'][0],
                                        start_y=t['start'][1],
                                        end_x=t['end'][0],
                                        end_y=t['end'][1],
                                        width=t['width'], layer=t['layer'],
                                        net_id=net_id) for t in (_ft or [])]
                                    _moves = []
                                    for _cf in _conf.values():
                                        _np = _find_cap_relocation(
                                            pcb_data, _cf, _av_v, _av_s,
                                            config.clearance, config=config)
                                        if _np is None:
                                            _moves = None
                                            break
                                        _moves.append(
                                            {'reference': _cf.reference,
                                             'new_x': _np[0],
                                             'new_y': _np[1],
                                             'new_rotation': _cf.rotation,
                                             'net_ids': sorted(
                                                 {p.net_id
                                                  for p in _cf.pads
                                                  if p.net_id})})
                                    if _moves is None:
                                        print(f"    bare-ball escape: "
                                              f"{_pad.component_ref}."
                                              f"{_pad.pad_number} declined "
                                              f"(cap conflict, no legal "
                                              f"relocation)")
                                        _ft, _fv = [], []
                                    else:
                                        # Held, not queued: the escape may
                                        # still be declined below, and a
                                        # move whose escape never ships
                                        # moves a cap to make room for
                                        # nothing.
                                        _capmv666 = _moves
                                        for _mv in _moves:
                                            _mv['net_names'] = sorted(
                                                pcb_data.nets[n].name
                                                for n in _mv['net_ids']
                                                if n in pcb_data.nets)
                                            print(
                                                f"    bare-ball escape: "
                                                f"cap {_mv['reference']} "
                                                f"conflicts -- relocation "
                                                f"to ({_mv['new_x']:.2f},"
                                                f"{_mv['new_y']:.2f}) "
                                                f"verified")
                        _gsegs = [_Seg(
                            start_x=t['start'][0], start_y=t['start'][1],
                            end_x=t['end'][0], end_y=t['end'][1],
                            width=t['width'], layer=t['layer'],
                            net_id=net_id) for t in (_ft or [])
                            if t.get('net_id') == net_id]
                        _gvias = [_Via(
                            x=v['x'], y=v['y'], size=v['size'],
                            drill=v['drill'],
                            layers=v.get('layers', ['F.Cu', 'B.Cu']),
                            net_id=net_id) for v in (_fv or [])
                            if v.get('net_id') == net_id]
                    if not _gsegs and not _gvias:
                        continue
                    # Would-short guard (#468 doctrine, rescue-escape
                    # edition): generate_bga_fanout's conflict model
                    # covers balls/teeth/passives, NOT this run's
                    # routed tracks -- at rescue time the board is
                    # ROUTED, and an unchecked escape ships a short
                    # (measured yh1 K=51: SDQ4's lap-rescue escape at
                    # the 0.127 fab-floor clamp laid 8 segs from
                    # DU1.E3 straight across SDQ3's F.Cu straight --
                    # in-CONTACT + crossing DRC; the trace proved no
                    # choke-point writer laid it). Exact-check every
                    # emitted seg and via against foreign copper;
                    # decline the escape like any other no-escape
                    # outcome rather than ship it.
                    # A cap-conflicting escape is judged with its caps
                    # RELOCATED (#666): that is the board it ships onto, and
                    # judged with a cap still on it the via is a short
                    # against the pad the move exists to clear.
                    _lc666, _vc666 = _leg_clear, _via_site_clear
                    _short666 = None
                    with _caps_at_relocation(pcb_data, _capmv666):
                        for _sg6 in _gsegs:
                            if not _lc666(pcb_data,
                                          [(_sg6.start_x, _sg6.start_y),
                                           (_sg6.end_x, _sg6.end_y)],
                                          _sg6.layer, _sg6.width,
                                          config.clearance, net_id,
                                          config=config):
                                _short666 = 'seg'
                                break
                        if _short666 is None:
                            for _v6 in _gvias:
                                if not _vc666(pcb_data, _v6.x, _v6.y,
                                              config, net_id):
                                    _short666 = 'via'
                                    break
                    # ...and against EACH OTHER (#1070): _via_site_clear sees
                    # only the board's vias, and this escape's own drills are
                    # not on it yet.
                    if _short666 is None and _drills_too_close(
                            _gvias, own_net_hole_spacing(config)):
                        _short666 = 'via'
                    # ...and against the pour islands this run must not cut
                    # (#1260, #1783): the fanout ladder's maps never get them,
                    # and it runs exactly when the dogbone tap above refused
                    # copper that entered one.
                    if _short666 is None:
                        from pour_guard import barrier_entered
                        _cut666 = barrier_entered(config, pcb_data, _gsegs, _gvias,
                                                  own_pads=(_pad,))
                        if _cut666:
                            print(f"    bare-ball escape: "
                                  f"{_pad.component_ref}.{_pad.pad_number} "
                                  f"declined (escape would cut the {_cut666} "
                                  f"pour, #1260)"
                                  + (f"; cap(s) "
                                     f"{', '.join(m['reference'] for m in _capmv666)}"
                                     f" stay where they are" if _capmv666
                                     else ""))
                            continue
                    if _short666 is not None:
                        print(f"    bare-ball escape: "
                              f"{_pad.component_ref}.{_pad.pad_number} "
                              f"declined (escape {_short666} would "
                              f"short routed copper)"
                              + (f"; cap(s) "
                                 f"{', '.join(m['reference'] for m in _capmv666)}"
                                 f" stay where they are" if _capmv666
                                 else ""))
                        continue
                    # ...and against the keep-outs (#1778): the board's rule
                    # areas forbidding tracks or vias and the net-filtered
                    # keep-outs binding the net (net_keepouts). The fanout
                    # ladder places on maps of its own that neither the
                    # rule-area stamp nor the per-route region stamp reaches;
                    # copper_keepout_gate judges both, as KiCad's
                    # items_not_allowed does.
                    _ko666 = escape_keepout_refusal(pcb_data, _gsegs, _gvias)
                    if not _ko666:
                        # #1853: and against the board's hole_clearance
                        # rules, which the fanout ladder's own maps do not read
                        from check_drc import hole_rule_refusal
                        _ko666 = hole_rule_refusal(
                            pcb_data, getattr(config, 'rules', None), _gsegs, _gvias)
                    if _ko666:
                        print(f"    bare-ball escape: "
                              f"{_pad.component_ref}.{_pad.pad_number} "
                              f"declined ({_ko666})"
                              + (f"; cap(s) "
                                 f"{', '.join(m['reference'] for m in _capmv666)}"
                                 f" stay where they are" if _capmv666
                                 else ""))
                        continue
                    pcb_data.segments.extend(_gsegs)
                    pcb_data.vias.extend(_gvias)
                    # #803: bump the copper epoch -- _blockid_geom_memo and
                    # _via_place_fail_memo key on it, and without this they keep
                    # serving answers computed before this escape existed.
                    pcb_data._copper_epoch = getattr(
                        pcb_data, '_copper_epoch', 0) + 1
                    # The cap moves ride with the escape they make room for:
                    # queued below, once the net's escapes are final.
                    for _mv in _capmv666:
                        # by net NAME: a move can be handed back from a
                        # board parsed separately (route.py, sequence point 2)
                        _mv['_escape_vias'] = [(v.x, v.y, net_name, v.size)
                                               for v in _gvias]
                    tap_results.append({'new_segments': _gsegs,
                                        'new_vias': _gvias,
                                        'iterations': 0,
                                        'cap_moves': _capmv666})
                    _tapped += 1
                    print(f"    bare-ball escape: {_pad.component_ref}."
                          f"{_pad.pad_number} fanout-rescue escape "
                          f"({len(_gsegs)} seg(s), {len(_gvias)} via(s)) "
                          f"(#666)")
                    continue
                _tsegs, _tvias = [], []
                if _tr.via is not None:
                    _v = _tr.via
                    _tvias.append(_Via(
                        x=_v['x'], y=_v['y'], size=_v['size'],
                        drill=_v['drill'],
                        layers=_v.get('layers', ['F.Cu', 'B.Cu']),
                        net_id=net_id))
                for _s in (_tr.segments or []):
                    _tsegs.append(_Seg(
                        start_x=_s['start'][0], start_y=_s['start'][1],
                        end_x=_s['end'][0], end_y=_s['end'][1],
                        width=_s['width'], layer=_s['layer'],
                        net_id=net_id))
                if not _tsegs and not _tvias:
                    continue
                # #1853: against the board's hole_clearance rules, which the
                # tap's own maps do not read
                from check_drc import hole_rule_refusal
                _hr1853 = hole_rule_refusal(pcb_data, getattr(config, 'rules', None),
                                            _tsegs, _tvias)
                if _hr1853:
                    print(f"    bare-ball escape: {_pad.component_ref}."
                          f"{_pad.pad_number} declined ({_hr1853})")
                    continue
                pcb_data.segments.extend(_tsegs)
                pcb_data.vias.extend(_tvias)
                # #803: bump the copper epoch (see the sibling append above).
                pcb_data._copper_epoch = getattr(
                    pcb_data, '_copper_epoch', 0) + 1
                tap_results.append({'new_segments': _tsegs,
                                    'new_vias': _tvias, 'iterations': 0})
                _tapped += 1
                print(f"    bare-ball escape: {_pad.component_ref}."
                      f"{_pad.pad_number} dogbone ({len(_tsegs)} seg(s), "
                      f"{len(_tvias)} via(s)) (#666)")
            if tap_results:
                num0, comp_points, comp_pads = _net_component_info(
                    pcb_data, net_id)

        edge_results = []
        used_widths = []
        stepped_vias = []   # (via the edge's rung drew, vias it shipped)
        notes = []          # the below-nominal clearances the kept gaps routed at
        seen = {}           # gap key -> the asks it had in vain (1-4), or 'undone' (a way that joined nothing)
        pockets = {}        # gap key -> (the Pocket one of its sides stood in, or None; the copper it was found on)
        # A FAR WAY IS KEPT ONLY WHERE IT CLOSES ITS NET. Its own window bounds
        # the ground a gap's way takes; a far way -- the far window's, or a
        # move's -- takes ground well past its gap, where the ways of other
        # nets lie: of the nets the rescue asks after it, and of those the
        # passes after the rescue and the next step route, to whom it is fixed
        # copper. What it buys is a join, and a join that leaves its net open
        # leaves the net in every one of those passes all the same. So the
        # net's gaps are asked in their own windows first, every one (turn 0);
        # then the far ways' turn (2) asks the far window and a move for each
        # gap whose own window has none, as one transaction: the board as it
        # stood before the first far ask (`far_mark`, other nets' routes a
        # move takes included) comes back unless the net ends whole. A join in
        # its own window is never part of the transaction (the first turn
        # makes them all), but one the far ways' turn makes is: its gap came
        # of the far ways' copper.
        far_mark = None
        far_keys = []       # the gaps a far way joined
        turn = first_ask
        failed_gaps = set()
        attempts = 0
        num = num0
        tries = _gap_tries(num0)
        while num > 1:
            if cancel_check and cancel_check():
                break  # additive copper: keep what landed, stop attempting
            main = _main_component(comp_pads)
            gaps = []
            for cid, pts in comp_points.items():
                if cid == main or cid not in comp_pads:
                    continue
                pair = _closest_pair(comp_points[main], pts)
                if pair is None:
                    continue
                key = _gap_key(pair, comp_points, cid)
                if key not in failed_gaps:
                    gaps.append((key, pair, cid))
            # (a try is one gap and all its asks: in the far ways' turn, the
            # far asks of a gap whose own window had no way go on its try, and
            # any other gap is a try of its own)
            gaps = [g for g in gaps if attempts < tries or (turn and seen.get(g[0]) == 1)]
            if not gaps:
                if turn:
                    break
                # (the far ways' turn: each gap asked from the ask after the
                # last it had in vain)
                turn = last_ask
                failed_gaps = {k for k, v in seen.items() if v == 'undone'}
                continue
            gaps.sort(key=lambda g: g[1][0])
            key, gap, gap_cid = gaps[0]
            if seen.get(key) != 1:
                attempts += 1
            # The rescue KNOWS the partition -- hand the island's own points
            # to the window split so the route is aimed island<->trunk by
            # MEMBERSHIP. Proximity assignment put trunk cells on both sides
            # of a short gap (dilemma M_COL4_L, 2.48mm): the route joined
            # trunk-to-trunk, the verify below undid it, and the net shipped
            # open despite a routable window.
            _isl = comp_points.island(gap_cid)
            if progress_callback:
                progress_callback(_cand_idx + 1, len(candidates),
                                  f"Rescue: {net_name} gap {attempts}/{tries}")
            _gst, _g0 = {}, time.time()
            # The asks the gap has in this turn, from the first it has not had
            # in vain: its own window; in the far ways' turn, the far window
            # and a move.
            result = used_cfg = None
            poured, moved = {}, {}

            def pocket(found=None):
                """the Pocket a side of the gap stands in for good: FOUND, or the one its own window showed where the board has the same tracks and vias still"""
                its, on = pockets.get(key, (None, None)) if found is None else (found, None)
                return its if its and on in (None, copper()) and its.holds(pcb_data, net_id, gap, config, _isl) else None
            ask = seen.get(key, first_ask)
            while result is None and ask <= turn:
                if ask and cancel_check and cancel_check():
                    break
                if ask and far_mark is None:
                    # (a move changes other nets' results of this run in
                    # place: they are held too)
                    far_mark = (list(pcb_data.segments), list(pcb_data.vias),
                                [(n, r, list(r.get('new_segments') or []),
                                  list(r.get('new_vias') or []))
                                 for n, r in routed_results.items() if r and n != net_id],
                                len(edge_results), len(used_widths),
                                len(stepped_vias), len(notes),
                                len(summary.get('exchanges') or []))
                if ask == 0:
                    result, used_cfg = _attempt_edge(pcb_data, net_id, gap, config,
                                                     net_clearances,
                                                     island_points=_isl, stats=_gst)
                    pockets[key] = _gst.pop('pocket', None), copper()
                elif ask == 1:
                    # A PART SHUT IN on the rescue's grid may have its way out
                    # between two of the grid's points: a diagonal between the
                    # corners of two pads, a hundredth of a millimetre to
                    # spare. Its own window once more, at half that grid and
                    # the run's sizes -- where a side of the search came to its
                    # end within its probe, so that this one does too.
                    if _gst.get('least', 0) < config.max_probe_iterations:
                        result, used_cfg = _attempt_edge(pcb_data, net_id, gap, config,
                                                         net_clearances,
                                                         island_points=_isl, stats=_gst,
                                                         half_grid=True)
                    # No way in the gap's own square window: a part walled in
                    # by the copper round it (a ball in a fine-pitch array,
                    # its neighbours' vias and lanes on every side) has its
                    # way out where the walls open, which may lie well past
                    # the window's edge -- however near the rest of its net
                    # stands. Asked again in the window the cell budget leaves
                    # at the finest grid (fit_gap), as route_boxed_first asks.
                    # Such a way may run far from its gap, across other nets'
                    # pours: it is kept only if it leaves no other net in more
                    # parts (a pad its pour joined, cut off). (Not where a side
                    # stands in ground that is closed on the board, whatever
                    # the window: Pocket.)
                    if result is None and not pocket():
                        result, used_cfg = _attempt_edge(pcb_data, net_id, gap, config,
                                                         net_clearances,
                                                         island_points=_isl, stats=_gst,
                                                         fit_gap=True)
                elif ask == 2:
                    # No way in either window: where another net's route of
                    # this run takes the only one, a transaction moves it
                    # (_exchange_gap, which checks the pours itself).
                    exch = _exchange_gap(state, net_id, gap, _isl, net_clearances, pocket())
                    if exch is not None:
                        result, used_cfg, moved = exch
                elif ask == 3:
                    _fars = (False, True) if _by_an_opening(pcb_data, gap, config, False, True, pocket=pocket()) else ()
                    with mask_openings.lifted(pcb_data):
                        for _far in _fars:
                            result, used_cfg = _attempt_edge(
                                pcb_data, net_id, gap, config, net_clearances,
                                island_points=_isl, stats=_gst, fit_gap=_far)
                            _shut = _gst.pop('pocket', None)
                            if result is not None or _shut and pocket(_shut):
                                break
                else:
                    result, used_cfg = _nearer_the_edge(
                        pcb_data, net_id, gap, config, net_clearances, nearest,
                        island_points=_isl, stats=_gst)
                if ask in (1, 3, 4) and result is not None:
                    poured = {n: _net_component_info(pcb_data, n)[0]
                              for n in _pour_nets_reached(
                                  pcb_data, net_id, result['new_segments'],
                                  result.get('new_vias') or [])}
                if result is None:
                    ask += 1
                    seen[key] = ask
            _gk = (attempts, tries, gap)
            if result is None:
                print(_gap_line(*_gk, "no route" if turn else "no route in its own window",
                                _gst, time.time() - _g0))
                failed_gaps.add(key)
                continue
            add_route_to_pcb_data(pcb_data, result,
                                  debug_lines=config.debug_lines)
            num_after, comp_points, comp_pads = _net_component_info(pcb_data,
                                                                    net_id)
            _cut = ([n for n, k in poured.items()
                     if _net_component_info(pcb_data, n)[0] > k]
                    if num_after < num else [])
            if num_after >= num or _cut:
                # Window connectivity lied (copper outside the window), or the
                # way cuts another net's pad off its pour - undo.
                seen[key] = 'undone'
                remove_route_from_pcb_data(pcb_data, result)
                num, comp_points, comp_pads = _net_component_info(pcb_data,
                                                                  net_id)
                print(_gap_line(*_gk, "routed but cut " + ", ".join(
                    pcb_data.nets[n].name for n in _cut) + " off its pour (undone)"
                    if _cut else "routed but joined nothing (undone)",
                                _gst, time.time() - _g0))
                failed_gaps.add(key)
                continue
            print(_gap_line(*_gk, f"joined ({num} -> {num_after} parts)"
                            + (" by moving " + ", ".join(
                                f"{pcb_data.nets[n].name}'s route ({len(t)} piece(s) "
                                f"taken, {len(l)} laid)" for n, (t, l) in moved.items())
                               if moved else ""),
                            _gst, time.time() - _g0))
            if moved:
                summary.setdefault('exchanges', []).append(
                    {'net': net_name,
                     'moved': sorted(pcb_data.nets[n].name for n in moved)})
            num = num_after
            if ask:
                far_keys.append(key)
            if used_cfg.clearance < config.clearance - 1e-9:
                notes.append(used_cfg.clearance)
            edge_results.append(result)
            used_widths.append(used_cfg.track_width)
            if result.get('new_vias') and \
                    used_cfg.net_via(net_id)[0] < config.net_via(net_id)[0] - 1e-9:
                stepped_vias.append((used_cfg.net_via(net_id)[0],
                                     len(result['new_vias'])))
            # Print the NET's width, not the board default: a 0.8 mm rail's gap
            # logged "track 0.09" while its segments shipped at 0.1/0.2 (the
            # ledger row said so; the line contradicted it).
            _seg_w = sorted({round(float(getattr(sg, 'width', 0.0)), 4)
                             for sg in result['new_segments']
                             if getattr(sg, 'width', None)})
            _seg_txt = ('/'.join(f'{w:g}' for w in _seg_w) if _seg_w
                        else f'{used_cfg.track_width:g}')
            # (the clearance it was held to: a class that asks more is, on every rung)
            _clr = max(used_cfg.clearance, (config.net_clearances or {}).get(net_id, 0.0))
            print(f"    {GREEN}rescued a gap{RESET}: grid {used_cfg.grid_step:g}, "
                  f"clearance {_clr:g}, track "
                  f"{_seg_txt} ({len(result['new_segments'])} segs, "
                  f"{len(result.get('new_vias', []))} vias, "
                  f"{result.get('iterations', 0)} iters)")

        if far_keys and num > 1:
            segs0, vias0, held, ne, nw, nv, nn, nx = far_mark
            pcb_data.segments[:] = segs0
            pcb_data.vias[:] = vias0
            pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
            moved_back = []
            for n, r, rs, rv in held:
                if [id(o) for o in (r.get('new_segments') or [])] != [id(o) for o in rs] \
                        or [id(o) for o in (r.get('new_vias') or [])] != [id(o) for o in rv]:
                    moved_back.append(n)
                    for k, v in (('new_segments', rs), ('new_vias', rv)):
                        if r.get(k) is None:
                            r[k] = []
                        r[k][:] = v
            if moved_back:
                from obstacle_cache import refresh_net_obstacles
                refresh_net_obstacles(getattr(state, 'working_obstacles', None),
                                      getattr(state, 'net_obstacles_cache', None),
                                      pcb_data, config, moved_back)
            if 'exchanges' in summary:
                del summary['exchanges'][nx:]
                if not summary['exchanges']:
                    del summary['exchanges']
            del edge_results[ne:], used_widths[nw:], stepped_vias[nv:], notes[nn:]
            num_far = num
            num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
            record_net_event(state, net_id, "rescue_far_withdrawn",
                             {"components_with": num_far, "components": num})
            print(f"    far way(s) taken back: the net stays open in {num_far} parts with them, "
                  f"{num} without (a far way is kept only where it closes its net)")
        for _clearance in notes:
            note_clearance_used(pcb_data, _clearance, net_id=net_id,
                                requested=config.clearance, site='net rescue')
        if nearest is not None and edge_results:
            edge_descent.note(pcb_data, net_id, config.board_edge_clearance,
                              [s for r in edge_results for s in r['new_segments']],
                              [v for r in edge_results for v in r.get('new_vias') or []])

        if tap_results and num <= 1:
            tap_results = _withdraw_unused_escapes(pcb_data, net_id,
                                                   tap_results, config)
        elif tap_results and not edge_results and num >= num_start:
            # #1778: terrain only -- the net is as open as the rescue found
            # it, and an escape via that joins nothing across layers would
            # ship dangling (KiCad's via_dangling, a via-in-pad stamp for
            # nothing). A later rescue lays it again: the pad is bare.
            tap_results = _withdraw_unused_escapes(pcb_data, net_id,
                                                   tap_results, config,
                                                   with_traces=True)
        # #666: queue the cap moves of the escapes that SHIP (queue_cap_moves).
        queue_cap_moves(pcb_data, tap_results, config)
        elapsed = time.time() - net_start
        if not edge_results and not tap_results:
            summary['unchanged'].append(net_name)
            record_net_event(state, net_id, "rescue_failed",
                             {"components": num0, "attempts": attempts,
                              "time_s": round(elapsed, 2)})
            print(f"    {RED}rescue failed{RESET} ({elapsed:.1f}s)")
            continue

        # tap_results ride the same write path as edge copper (#292/#508:
        # copper in pcb_data but absent from state.results is orphan-stripped
        # or ships only via the #666 write-boundary guard). A tap-only
        # outcome ships the dogbone even when the gap route failed -- the
        # terminal escalation and later passes start from escaped terrain.
        merged = {
            'net_name': net_name,
            'net_id': net_id,
            'new_segments': [s for r in (tap_results + edge_results)
                             for s in r['new_segments']],
            'new_vias': [v for r in (tap_results + edge_results)
                         for v in r.get('new_vias', [])],
            'iterations': sum(r.get('iterations', 0) for r in edge_results),
            'is_rescue': True,
        }
        fully = num <= 1
        if kind == 'failed':
            # Tap-only copper with ZERO connectivity progress (no gap edge
            # routed, part count unchanged) is escape TERRAIN, not a result:
            # the net is still entirely unrouted, and classifying it as a
            # kept-but-open result moved it from failed_single to
            # open_single in the run summary (test_409/432 contract). The
            # copper still ships via state.results (later passes start from
            # the escaped terrain, the #666 design), but summary
            # classification treats a terrain-only net as a clean failure.
            if not edge_results and not fully and num >= num0:
                merged['rescue_terrain'] = True
            state.results.append(merged)
            if not fully:
                merged['failed_pads_info'] = _unconnected_pads_info(comp_pads)
            routed_results[net_id] = merged
            if net_id in state.remaining_net_ids:
                state.remaining_net_ids.remove(net_id)
            if net_id not in state.routed_net_ids:
                state.routed_net_ids.append(net_id)
        else:
            # Partial multipoint net: fold the rescue copper INTO the net's
            # AUTHORITATIVE result. A separate `merged` entry in
            # state.results is dropped by route.py's #87 superseded-result
            # filter (only routed_results survive) and the phantom pass then
            # orphan-strips its copper from the board -- successful partial
            # rescues shipped BROKEN (the k_seam SDC0_CMD netstory shows
            # rescue_succeeded fully_connected=True while the file stayed
            # open; reproduced deterministically on the parity board).
            prev = routed_results[net_id]
            _fold_into_result(state, prev, merged)
            prev_failed = prev.get('failed_pads_info') or []
            still = ({} if fully else
                     {(p['component_ref'], p['pad_number'])
                      for p in _unconnected_pads_info(comp_pads)})
            new_failed = [p for p in prev_failed
                          if (p['component_ref'], p['pad_number']) in still]
            reconnected = len(prev_failed) - len(new_failed)
            prev['failed_pads_info'] = new_failed
            if reconnected and 'tap_pads_connected' in prev:
                prev['tap_pads_connected'] = (prev.get('tap_pads_connected', 0)
                                              + reconnected)
            summary['pads_reconnected'] += reconnected

        # The rescue put copper on the board, so the persistent working map
        # must be told -- `refresh_net_obstacles` is that contract, spelled
        # once (#806). Rescue builds its OWN pristine windows (keyed on a
        # copper epoch), so it sees its own copper fine; what goes stale is
        # `state.working_obstacles` / `net_obstacles_cache`, which the passes
        # AFTER rescue use -- the pre-existing-victim restore ladder and the
        # final reconciliation. Registration is already done above (both
        # branches put the net in routed_net_ids); only the map was missed.
        #
        # Measured on cparti_fpga's retry step with KICAD_STAGE_AUDIT: rescue
        # was the last remaining source of invariant-E staleness once the
        # #134 sites were fixed -- 3 stale entries and ~3.4k under-blocked
        # cells appearing between the casualty and rescue stage audits.
        from obstacle_cache import refresh_net_obstacles  # #806
        refresh_net_obstacles(getattr(state, 'working_obstacles', None),
                              getattr(state, 'net_obstacles_cache', None),
                              pcb_data, config, [net_id])

        record_net_event(state, net_id, "rescue_succeeded",
                         {"fully_connected": fully,
                          "edges_routed": len(edge_results),
                          "bare_ball_escapes": len(tap_results),
                          "components_before": num0, "components_after": num,
                          "time_s": round(elapsed, 2)})
        bucket = 'recovered' if fully else 'improved'
        summary[bucket].append(net_name)
        # Width provenance: widths are REQUESTS, and the rescue is the single
        # largest producer of quietly-thinner copper in the chain. Record what
        # was asked and what was delivered so the JSON tells the truth without
        # anyone re-measuring the board.
        _req_w = config.get_net_track_width(net_id, config.layers[0])
        # A HISTOGRAM, not a scalar. `delivered_mm` was min(used_widths) under
        # a name that reads as "what it got", and this net's copper is
        # routinely MIXED: one rail came out 59 segments at 0.0889, 3 at
        # 0.1998 and 67 at 0.2, reported as 0.0889. Both readings mislead in
        # opposite directions -- the minimum makes a mostly-wide rail look
        # uniformly thin, and a mean would hide the thin run entirely.
        #
        # Ampacity is set by the NARROWEST series segment, so `min` stays and
        # keeps its meaning; `by_width` is what tells a reader whether that
        # minimum is the whole net or a short neck. Taken from the emitted
        # segments rather than the requested widths, because a request is not
        # a result -- impedance and neckdown both diverge from it.
        _hist = _c.Counter(round(float(getattr(sg, 'width', 0.0)), 4)
                           for sg in merged['new_segments']
                           if getattr(sg, 'width', None))
        _del_w = min(_hist) if _hist else (min(used_widths) if used_widths
                                           else _req_w)
        _w = {
            'requested_mm': round(_req_w, 4),
            'delivered_mm': round(_del_w, 4),          # the NARROWEST, as before
        }
        if _hist:
            # SCOPED, and named so. This histogram covers the copper THIS
            # RESCUE emitted -- not the net's whole copper. That distinction
            # is the difference between informing a reader and misleading one:
            # the finding that motivated it measured +1V2 across the finished
            # board as 59 segments @ 0.0889, 3 @ 0.1998 and 67 @ 0.2, but only
            # the 0.0889 run came from the rescue. An unscoped name here would
            # show a single 0.0889 bin and look like CORROBORATION of exactly
            # the "uniformly thin" reading the finding was warning against.
            #
            # Emitted widths, not the requested rung: a request is not a
            # result, and neckdown and the oracle's width clamp both diverge
            # from it (measured: a 0.2 rung emitting a 0.1 and a 0.4 segment).
            _w.update({
                'rescue_min_mm': round(_del_w, 4),
                'rescue_max_mm': round(max(_hist), 4),
                'rescue_segments_emitted': sum(_hist.values()),
                'rescue_by_width': {f'{w:g}': n for w, n in sorted(_hist.items())},
                'scope': ('THIS RESCUE ONLY -- not the net. Counts are as '
                          'EMITTED, before cycle-prune drops redundant loop '
                          'segments, so the board can carry fewer. For the '
                          "net's whole width profile, measure the board."),
            })
        else:
            # No emitted segment carried a width (a vias-only edge). Say that,
            # rather than asserting a min and max over an empty histogram.
            _w['scope'] = ('this rescue emitted no width-bearing segment; '
                           'delivered_mm falls back to the requested rung')
        summary['widths'][net_name] = _w
        if _del_w < _req_w - 1e-9:
            from fab_tiers import note_narrowing
            note_narrowing(net_id, 'track_width', _req_w, _del_w, 'net rescue',
                           net_name=net_name)
        if stepped_vias:
            # The via step-down rungs are a descent like the width's: what the
            # edges routed on them shipped, against the via this net draws
            # (its own #530 via, else the run's).
            from fab_tiers import note_narrowing
            note_narrowing(net_id, 'via_diameter', config.net_via(net_id)[0],
                           min(v for v, _ in stepped_vias), 'net rescue',
                           count=sum(n for _, n in stepped_vias), net_name=net_name)
        _thin = (f", {YELLOW}width {_del_w:g} vs requested {_req_w:g}{RESET}"
                 if _del_w < _req_w - 1e-9 else "")
        print(f"    {GREEN}{'fully reconnected' if fully else 'improved'}{RESET} "
              f"({num0} -> {num} parts, {elapsed:.1f}s{_thin})")

    summary['time'] = round(time.time() - pass_start, 2)
    if summary['attempted']:
        print(f"Rescue pass: {len(summary['recovered'])} recovered, "
              f"{len(summary['improved'])} improved, "
              f"{len(summary['unchanged'])} unchanged "
              f"({summary['time']:.1f}s)")
    return summary if summary['attempted'] else None


# ---------------------------------------------------------------------------
# Terminal geometry escalation ("better than shipping opens", 2026-08-05)
# ---------------------------------------------------------------------------

def _escalation_ladder(config, pcb_data, net_id):
    """The terminal escalation rungs for one net: the size rungs
    (`_size_escalation_ladder`). Every rung holds the board's `.kicad_dru`
    hole_clearance rules (#1853): a custom rule is a floor no descent goes
    below, so a net no rung joins within them is left open."""
    return _size_escalation_ladder(config, pcb_data, net_id)


def _size_escalation_ladder(config, pcb_data, net_id):
    """The terminal escalation SIZE rungs for one net: 2-3 whole-net retry configs
    whose track width AND via size march down TOGETHER from the net's current
    geometry to the fab-tier floor (fab_floor_clearance_track for the track,
    fab_floor_ladder for the via -- the same fab-floor resolution and
    standard->advanced escalation policy the rescue rungs use, including
    warn_fab_escalation). Clearance is deliberately NEVER reduced: that is
    the DRC floor's job, and reducing it here would change grading.

    Returns [] when the net's geometry is already at the floor (nothing to
    march) -- callers skip such nets silently.
    """
    from plane_pad_tap import fab_floor_clearance_track
    from fab_tiers import escalation_rungs, warn_fab_escalation, may_narrow, ladder_escalates

    if not may_narrow():
        return []  # --escalation off: nothing may march (#842)
    _fab_clear, fab_track = fab_floor_clearance_track(pcb_data)

    def _layer_span(layer):
        # (start, floor) of this net's width on `layer`: it starts at the
        # width the net draws THERE -- a layer-scoped rule window (min..max,
        # e.g. 0.18 outer / 0.102 inner) is already met by it -- and only
        # ever marches DOWN, so no rung exceeds a layer's max.
        w0 = config.get_net_track_width(net_id, layer)
        w_floor = min(w0, fab_track,
                      (config.netclass_width_floors or {}).get(net_id, w0))
        # #530: never below the net's own .kicad_dru / Board Setup minimum.
        _rf = config.rule_floors(net_id, layer).get('track_width')
        if _rf:
            w_floor = min(w0, max(w_floor, _rf))
        return w0, w_floor

    # Per-layer widths (net_layer_widths: an impedance declaration or a
    # layer-scoped width rule, #1983) march layer by layer; a single width
    # taken from layers[0] would draw the outer width on inner layers. So
    # does a net of one width whose floor a rule raises on some layers only:
    # the first layer's alone was asked, and the others went to the fab floor.
    _own_layers = ((config.net_layer_widths or {}).get(net_id)
                   or len(set(_rule_minimums(config, net_id).values())) > 1)
    spans = {l: _layer_span(l) for l in config.layers} if _own_layers else {}
    w0, w_floor = _layer_span(config.layers[0])
    width_travel = (any(a - b > 1e-9 for a, b in spans.values()) if spans
                    else w0 - w_floor > 1e-9)

    n_layers = len(pcb_data.board_info.copper_layers) or 2
    # escalation_rungs: raised to the board's own minimums under board (#857)
    # and to this net's rule minimums (#530).
    ladder = escalation_rungs(n_layers, extra_floors=config.rule_floors(net_id))
    # Smaller than the via this NET draws (its own #530 via, else the run's).
    own_via = config.net_via(net_id)
    via_rungs = [(f['via_diameter'], f['via_drill']) for f in ladder
                 if f['via_diameter'] < own_via[0] - 1e-9]
    if not width_travel and not via_rungs:
        return []  # already at the floor: nothing to march

    m = len(via_rungs)
    n = 3 if (width_travel and m) else (2 if width_travel else m)
    max_iters = max(config.max_iterations, defaults.RESCUE_MAX_ITERATIONS)
    # The marched width must actually APPLY to this net: clear every per-net
    # width override that outranks track_width in get_net_track_width (other
    # nets keep theirs -- they are priced as obstacles at their own widths).
    power_widths = dict(config.power_net_widths)
    power_widths.pop(net_id, None)
    net_layer_widths = dict(config.net_layer_widths or {})
    net_layer_widths.pop(net_id, None)
    net_track_widths = dict(config.net_track_widths or {})
    net_track_widths.pop(net_id, None)
    coplanar_ids = set(config.coplanar_net_ids or set())
    coplanar_ids.discard(net_id)

    rungs = []
    prev_key = None
    for k in range(1, n + 1):
        w = w0 + (w_floor - w0) * k / n if width_travel else w0
        if spans:
            _lw = {l: (a + (b - a) * k / n if width_travel else a)
                   for l, (a, b) in spans.items()}
            nlw = dict(net_layer_widths)
            nlw[net_id] = _lw
            w = _lw[config.layers[0]]
            wkey = tuple(round(_lw[l], 6) for l in config.layers)
        else:
            nlw = net_layer_widths
            wkey = (round(w, 6),)
        if m:
            v_dia, v_drill = via_rungs[min(m - 1, (k * m - 1) // n)]
        else:
            v_dia, v_drill = own_via
        key = wkey + (round(v_dia, 6), round(v_drill, 6))
        if key == prev_key:
            continue  # discrete via ladder can repeat a rung; dedupe
        prev_key = key
        if m and ladder_escalates(ladder, v_dia, v_drill):
            warn_fab_escalation(f"terminal escalation net_{net_id}")
        _rung = dict(track_width=w, layer_widths={},
                     power_net_widths=power_widths,
                     net_layer_widths=nlw,
                     net_track_widths=net_track_widths,
                     coplanar_net_ids=coplanar_ids,
                     bga_exclusion_zones=[],
                     max_iterations=max_iters)
        if m:
            cfg = _via_step_down(config, net_id, via_size=v_dia,
                                 via_drill=v_drill, **_rung)
        else:
            # width only: the net keeps the via it draws (its own #530 via
            # is re-applied by route_net_with_obstacles; the run via here)
            cfg = replace(config, **_rung)
        rungs.append(at_its_width(cfg, pcb_data))
    return rungs


def _rung_width_label(cfg, net_id) -> str:
    """The track width(s) escalation rung `cfg` draws `net_id` at: one width,
    or each distinct per-layer width ('0.102/0.18') when they differ."""
    ws = sorted({round(cfg.get_net_track_width(net_id, l), 4)
                 for l in (cfg.layers or [])})
    if len(ws) > 1:
        return '/'.join(f'{w:.4g}' for w in ws)
    return f'{cfg.track_width:.4g}'


def _attempt_net_at_geometry(pcb_data, net_id, cfg, net_clearances,
                             cancel_check=None, scope_key=('full',),
                             stats=None, progress=None):
    """One escalation rung: a BOARD-GLOBAL obstacle map rebuilt at the rung's
    geometry (a smaller width/via gains nothing on the run's shared map --
    its inflation is baked at the run geometry, the #371 lesson), then the
    net's gaps are closed one edge at a time, whole-net. NO rip authority:
    copper is only ever ADDED for this net, so no casualties are possible.

    Returns (edge_results, fully_connected). The copper of edge_results is
    already committed to pcb_data; a caller rejecting the rung must undo it
    (remove_route_from_pcb_data, reverse order) so a failed rung leaves the
    board untouched.

    Each gap attempt prints one line (#1806: its ends, outcome, iterations,
    seconds) and, given `progress` (a callable taking the text), reports it
    there too; `stats` accumulates the rung's searches and iterations.
    """
    from obstacle_map import (build_base_obstacle_map,
                              add_same_net_via_clearance,
                              add_same_net_pad_drill_via_clearance)
    from pcb_modification import add_route_to_pcb_data, remove_route_from_pcb_data
    from routing_context import _add_free_via_positions
    from single_ended_routing import route_net_with_obstacles
    from connectivity import get_net_endpoints_anchor_split

    obstacles = _pristine_rescue_map(pcb_data, pcb_data, cfg, net_id,
                                     net_clearances, scope_key)
    # Same-net barrels are free transitions, at h2h distance (the rescue's
    # #470 + custody-h2h pairing; every seeding site carries both).
    _add_free_via_positions(obstacles, pcb_data, [net_id], cfg)
    add_same_net_via_clearance(obstacles, pcb_data, net_id, cfg)
    add_same_net_pad_drill_via_clearance(obstacles, pcb_data, net_id, cfg)
    # #1146: the keep-away band (a per-call clone; nothing to clear).
    stamp_keep_away(obstacles, cfg, pcb_data, net_id, near=pcb_data)

    edge_results = []
    failed_gaps = set()
    attempts = 0
    num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
    tries = _gap_tries(num)
    while attempts < tries and num > 1:
        if cancel_check and cancel_check():
            break
        main = _main_component(comp_pads)
        gaps = []
        for cid, pts in comp_points.items():
            if cid == main or cid not in comp_pads:
                continue
            pair = _closest_pair(comp_points[main], pts)
            if pair is None:
                continue
            key = _gap_key(pair, comp_points, cid)
            if key not in failed_gaps:
                gaps.append((key, pair, cid))
        if not gaps:
            break
        gaps.sort(key=lambda g: g[1][0])
        key, gap, gap_cid = gaps[0]
        attempts += 1
        _d, ax, ay, bx, by = gap
        # Aim island<->trunk by MEMBERSHIP (the rescue's split); board-global
        # there is no window crop, so on split failure fall back to the
        # standard largest-two-groups derivation instead of giving up.
        src_over, tgt_over, split_err = get_net_endpoints_anchor_split(
            pcb_data, net_id, cfg, (ax, ay), (bx, by),
            island_points=comp_points.island(gap_cid))
        if split_err:
            src_over = tgt_over = None
        if progress:
            progress(f"gap {attempts}/{tries}")
        _gst, _g0 = {}, time.time()
        result = route_net_with_obstacles(pcb_data, net_id, replace(cfg, path_only=True), obstacles,
                                          sources_override=src_over,
                                          targets_override=tgt_over)
        _tally_search(_gst, result)
        if stats is not None:
            for _k, _v in _gst.items():
                stats[_k] = stats.get(_k, 0) + _v
        _gk = (attempts, tries, gap)
        if not result or result.get('failed') \
                or _tie_band_rejects(pcb_data, net_id, cfg, result,
                                     'whole-net edge'):
            print(_gap_line(*_gk, "no route", _gst, time.time() - _g0))
            failed_gaps.add(key)
            continue
        add_route_to_pcb_data(pcb_data, result, debug_lines=cfg.debug_lines)
        num_after, comp_points, comp_pads = _net_component_info(pcb_data,
                                                                net_id)
        if num_after >= num:
            # The route joined nothing new (authoritative check) - undo.
            remove_route_from_pcb_data(pcb_data, result)
            num, comp_points, comp_pads = _net_component_info(pcb_data, net_id)
            print(_gap_line(*_gk, "routed but joined nothing (undone)", _gst,
                            time.time() - _g0))
            failed_gaps.add(key)
            continue
        print(_gap_line(*_gk, f"joined ({num} -> {num_after} parts)", _gst,
                        time.time() - _g0))
        num = num_after
        edge_results.append(result)
    return edge_results, num <= 1


def _commit_whole_net(state, net_name, net_id, edge_results, flag):
    """Merge a whole-net retry's accepted copper (already on pcb_data) into
    the run's result channels: as the net's result when it had none, else
    folded into its authoritative result, whose pad debt clears (the net
    grades fully connected). `flag` marks the merged result's origin."""
    routed_results = state.routed_results
    merged = {
        'net_name': net_name,
        'net_id': net_id,
        'new_segments': [s for r in edge_results
                         for s in r['new_segments']],
        'new_vias': [v for r in edge_results
                     for v in r.get('new_vias', [])],
        'iterations': sum(r.get('iterations', 0) for r in edge_results),
        flag: True,
    }
    prev = routed_results.get(net_id)
    if prev is None:
        # Was failed_single: the merged result IS the net's result now
        # (same channels as a rescue-recovered failed net).
        state.results.append(merged)
        routed_results[net_id] = merged
        if net_id in state.remaining_net_ids:
            state.remaining_net_ids.remove(net_id)
        if net_id not in state.routed_net_ids:
            state.routed_net_ids.append(net_id)
    else:
        # Kept-but-open / partial multipoint: fold the copper INTO the
        # net's AUTHORITATIVE result (a separate entry is dropped by the
        # #87 superseded-result filter -- the rescue's partial-branch
        # lesson). Fully connected now, so the pad debt clears.
        _fold_into_result(state, prev, merged)
        prev_failed = prev.get('failed_pads_info') or []
        if prev_failed:
            prev['failed_pads_info'] = []
            if 'tap_pads_connected' in prev:
                prev['tap_pads_connected'] = (
                    prev.get('tap_pads_connected', 0) + len(prev_failed))


def own_requirement_config(config, net_id):
    """A copy of the run's config that prices foreign copper at `net_id`'s
    OWN requirement (#1618), or None when that is the run's shared one.

    A routing call prices every foreign obstacle at the widest requirement
    over its routed nets: the class floor (set_net_clearances, over the
    routed set) and the class/type-scoped .kicad_dru stamps
    (kicad_dru.ScopedClearanceInstall, maxed over the routed nets' groups).
    A net of a narrower class, or one a scoped rule does not cover, is then
    fenced out of gaps that are legal for it. The copy re-derives both for
    this net alone. None -- nothing to retry -- when the net's class floor is
    the run's and the run's scoped stamps come from one group of routed nets
    (every single-class board without scoped rules)."""
    floor = (config.net_clearance_floor if config.net_clearance_floor is not None
             else config.clearance)
    nc = config.net_clearances or {}
    own = max(config.clearance, nc.get(net_id, config.clearance))
    sc = getattr(config, 'scoped_clearance', None)
    if own >= floor - 1e-9 and not (sc is not None and len(sc.reps) > 1):
        return None
    cfg = replace(config)
    cfg.set_net_clearances(nc, [net_id])
    if sc is not None:
        from kicad_dru import ScopedClearanceInstall
        cfg.scoped_clearance = ScopedClearanceInstall(
            sc.sc, [net_id], cfg.net_clearances, sc.fab_floor)
    return cfg


def own_requirement_retry(state, single_ended_nets, net_clearances=None,
                          progress_callback=None, cancel_check=None):
    """#1618: one whole-net retry, at the net's own clearance requirement,
    for every net of this run the main pass left failed or open.

    The retry is _attempt_net_at_geometry -- a board-global map built from the
    board as it stands (this run's copper included), the net's gaps closed
    one edge at a time, no rip authority -- at the run's own track and via
    geometry, but with foreign copper priced as THIS net requires
    (own_requirement_config), not at the widest requirement of the call.
    Accepted only when the net grades fully connected; a rejected retry is
    undone, so the worst case is "nothing changes". It runs before the
    rescue and the terminal escalation, which narrow the net: a net that
    fits at full width once its own clearance is honoured is routed at full
    width.

    Inert on a board whose nets all share one requirement (no candidate
    config). Returns {'attempted', 'nets': {name: 'recovered' |
    'unrecovered'}, 'time'} or None when nothing was attempted."""
    from pcb_modification import remove_route_from_pcb_data
    pcb_data = state.pcb_data
    config = state.config
    candidates = []
    for net_name, net_id in sorted(set(single_ended_nets)):
        if cancel_check and cancel_check():
            break
        if net_id not in pcb_data.nets:
            continue
        if len(pcb_data.pads_by_net.get(net_id, [])) < 2:
            continue
        cfg = own_requirement_config(config, net_id)
        if cfg is None:
            continue
        num0, _pts, _pads = _net_component_info(pcb_data, net_id)
        if num0 <= 1:
            continue
        candidates.append((net_name, net_id, num0, cfg))
    if not candidates:
        return None
    print(f"\nOwn-requirement retry (#1618): {len(candidates)} net(s) left "
          f"open, retried with foreign copper priced at their own clearance "
          f"requirement")
    outcomes: Dict[str, str] = {}
    summary = {'attempted': 0, 'nets': outcomes, 'time': 0.0}
    t0 = time.time()
    for _idx, (net_name, net_id, num0, cfg) in enumerate(candidates):
        if cancel_check and cancel_check():
            break
        if progress_callback:
            progress_callback(_idx + 1, len(candidates),
                              f"Own-requirement retry: {net_name}")
        summary['attempted'] += 1
        _prog = ((lambda m, _i=_idx, _n=net_name: progress_callback(
            _i + 1, len(candidates), f"Own-requirement retry: {_n} {m}"))
            if progress_callback else None)
        edges, fully = _attempt_net_at_geometry(
            pcb_data, net_id, cfg, net_clearances, cancel_check,
            scope_key=('own_requirement',), progress=_prog)
        if not fully:
            for r in reversed(edges):
                remove_route_from_pcb_data(pcb_data, r)
            outcomes[net_name] = 'unrecovered'
            record_net_event(state, net_id, "own_requirement_retry_failed",
                             {"components": num0})
            print(f"    own-requirement retry: {net_name} unrecovered")
            continue
        _commit_whole_net(state, net_name, net_id, edges,
                          'is_own_requirement_retry')
        outcomes[net_name] = 'recovered'
        record_net_event(state, net_id, "own_requirement_retry_succeeded",
                         {"edges_routed": len(edges), "components_before": num0})
        print(f"    {GREEN}own-requirement retry: {net_name} recovered{RESET} "
              f"({num0} -> 1 parts)")
    summary['time'] = round(time.time() - t0, 2)
    _rec = sum(1 for v in outcomes.values() if v == 'recovered')
    print(f"Own-requirement retry: {_rec} recovered, "
          f"{summary['attempted'] - _rec} unrecovered ({summary['time']:.1f}s)")
    return summary if summary['attempted'] else None


def terminal_geometry_escalation(state, single_ended_nets, net_clearances=None,
                                 progress_callback=None, cancel_check=None):
    """Post-rescue terminal geometry escalation ("better than shipping
    opens", Andy's design, 2026-08-05).

    After the #331/#371 rescue pass has had its shot, every net this run
    would still ship failed or open -- failed_single (no result at all),
    open_single (kept result, pads disconnected) and multipoint nets with
    unconnected pads; membership re-derived here per net with the
    authoritative zone-aware check, since the summary buckets are only
    computed after cleanup -- gets a WHOLE-NET retry with track width and
    via size marching DOWN TOGETHER toward the fab-tier floor
    (_escalation_ladder). Clearance is never reduced.

    A rung is accepted only when the net grades FULLY connected afterward
    (the same authoritative check); an accepted net's copper merges through
    the normal result channels exactly as a rescue-recovered net's does. A
    rejected rung is undone completely, so the worst case is "nothing
    changes". No rip authority: only this net's copper is ever added.

    This pass replaces the removed mid-retry via rung
    (single_ended_routing._via_rung_retry: 459 firings / ~2 wins on the
    wave4 set5 logs) at the only point that mechanism ever paid.

    Returns {'attempted', 'nets': {net_name: "recovered at WxS/D" |
    "unrecovered"}, 'time'} or None when nothing was attempted (or
    KICAD_TERMINAL_ESCALATION=0).
    """
    if not env_knobs.TERMINAL_ESCALATION:
        return None
    from pcb_modification import remove_route_from_pcb_data

    pcb_data = state.pcb_data
    config = state.config
    routed_results = state.routed_results

    # Sweep this run's scope for nets still shipping disconnected pads.
    candidates = []
    for net_name, net_id in sorted(set(single_ended_nets)):
        if cancel_check and cancel_check():
            break
        if net_id not in pcb_data.nets:
            continue
        if len(pcb_data.pads_by_net.get(net_id, [])) < 2:
            continue
        num0, _pts, _pads = _net_component_info(pcb_data, net_id)
        if num0 <= 1:
            continue  # authoritative check says connected (zones included)
        rungs = _escalation_ladder(config, pcb_data, net_id)
        if not rungs:
            continue  # geometry already at the floor: nothing to march
        candidates.append((net_name, net_id, num0, rungs))
    if not candidates:
        return None

    print(f"\nTerminal geometry escalation (better than shipping opens): "
          f"{len(candidates)} candidate net(s)")
    outcomes: Dict[str, str] = {}
    summary = {'attempted': 0, 'nets': outcomes, 'time': 0.0}
    pass_start = time.time()

    for _idx, (net_name, net_id, num0, rungs) in enumerate(candidates):
        if cancel_check and cancel_check():
            print("  Terminal escalation cancelled")
            break
        if progress_callback:
            progress_callback(_idx + 1, len(candidates),
                              f"Terminal escalation: {net_name}")
        summary['attempted'] += 1
        net_start = time.time()
        accepted_cfg = None
        edge_results = []
        n_rungs = len(rungs)
        net_stats = {}
        for k, cfg in enumerate(rungs, 1):
            if cancel_check and cancel_check():
                break
            print(f"  terminal escalation: {net_name} at track "
                  f"{_rung_width_label(cfg, net_id)} via {cfg.via_size:.4g}/"
                  f"{cfg.via_drill:.4g} (rung {k}/{n_rungs})")
            _prog = ((lambda m, _i=_idx, _n=net_name, _k=k: progress_callback(
                _i + 1, len(candidates),
                f"Terminal escalation: {_n} rung {_k}/{n_rungs} {m}"))
                if progress_callback else None)
            edges, fully = _attempt_net_at_geometry(
                pcb_data, net_id, cfg, net_clearances, cancel_check,
                stats=net_stats, progress=_prog)
            if fully:
                accepted_cfg = cfg
                edge_results = edges
                break
            # Rejected rung: undo completely so nothing changes.
            for r in reversed(edges):
                remove_route_from_pcb_data(pcb_data, r)

        elapsed = time.time() - net_start
        if accepted_cfg is None:
            outcomes[net_name] = 'unrecovered'
            record_net_event(state, net_id, "terminal_escalation_failed",
                             {"components": num0, "rungs": n_rungs,
                              "time_s": round(elapsed, 2),
                              "iterations": net_stats.get('iterations', 0)})
            print(f"    {RED}terminal escalation: {net_name} unrecovered"
                  f"{RESET} ({elapsed:.1f}s, "
                  f"{net_stats.get('searches', 0)} search(es), "
                  f"{net_stats.get('iterations', 0)} iterations)")
            continue

        _acc_via = accepted_cfg.net_via(net_id)   # the via this net drew
        geom = (f"{_rung_width_label(accepted_cfg, net_id)}x"
                f"{_acc_via[0]:.4g}/{_acc_via[1]:.4g}")
        try:
            from fab_tiers import note_narrowing
            note_narrowing(net_id, 'track_width',
                           config.get_net_track_width(net_id, config.layers[0]),
                           accepted_cfg.track_width, 'terminal escalation',
                           net_name=net_name)
            note_narrowing(net_id, 'via_diameter', config.net_via(net_id)[0],
                           _acc_via[0], 'terminal escalation',
                           net_name=net_name)
        except Exception:                                       # noqa: BLE001
            pass
        _commit_whole_net(state, net_name, net_id, edge_results,
                          'is_terminal_escalation')
        record_net_event(state, net_id, "terminal_escalation_succeeded",
                         {"geometry": geom, "edges_routed": len(edge_results),
                          "components_before": num0,
                          "time_s": round(elapsed, 2)})
        outcomes[net_name] = f"recovered at {geom}"
        print(f"    {GREEN}terminal escalation: {net_name} recovered at "
              f"{geom}{RESET} ({num0} -> 1 parts, {elapsed:.1f}s, "
              f"{net_stats.get('iterations', 0)} iterations)")

    summary['time'] = round(time.time() - pass_start, 2)
    if summary['attempted']:
        _rec = sum(1 for v in outcomes.values() if v != 'unrecovered')
        print(f"Terminal escalation: {_rec} recovered, "
              f"{summary['attempted'] - _rec} unrecovered "
              f"({summary['time']:.1f}s)")
    return summary if summary['attempted'] else None
