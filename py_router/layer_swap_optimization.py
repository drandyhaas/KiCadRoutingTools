"""
Layer swap optimization for PCB routing.

This module handles the upfront layer swap optimization that happens before routing:
- Diff pair source and target layer swaps
- Single-ended source and target layer swaps
- Solo switches and retry loops

The goal is to minimize the number of vias needed by swapping stubs to compatible layers.
"""
from __future__ import annotations

import math
from typing import List, Dict, Set, Tuple, Optional
from dataclasses import dataclass

from kicad_parser import PCBData
from routing_config import GridRouteConfig, DiffPairNet
from connectivity import is_edge_stub
from stub_layer_switching import (
    get_stub_info, apply_stub_layer_switch, apply_bare_pad_target_via,
    bare_pad_stubs_refusal,
    collect_stubs_by_layer,
    collect_stub_endpoints_by_layer, validate_swap, validate_single_swap,
    collect_single_ended_stubs_by_layer, revert_stub_layer_switch,
    needs_pad_via_for_switch, connected_stub_segments_on_layer,
    STUB_OVERLAP_Y_TOLERANCE, STUB_POSITION_TOLERANCE
)
from diff_pair_routing import get_diff_pair_endpoints
from geometry_utils import point_to_segment_distance
from connectivity import get_net_endpoints, get_multipoint_net_pads
from net_queries import KICAD_DRC_EPSILON_MM


_DRC_CLEARANCE_MARGIN = 0.05


def _bare_pad_pair_vias_fit(pcb_data, new_vias, config) -> Tuple[bool, str]:
    """Issue #241: the bare-pad target swap drops a through-via on EACH of a diff
    pair's P and N pads to fan them onto an inner layer. At a tight connector pad
    pitch (e.g. SYZYGY/DDR headers at 0.5mm) two 0.45mm via bodies inherently
    collide (VIA-VIA) and graze the neighbouring cap/connector pads (PAD-VIA) -
    the existing via_barrel_clear_of_foreign_copper guard only catches a via
    PUNCHING THROUGH foreign copper (a short), not a sub-clearance graze.

    Re-validate the two new vias the way check_drc would - body clearance AND
    drill hole-to-hole - against each other, the existing foreign vias, and the
    foreign pads. Pads/vias on the pair's OWN nets are excluded (the via
    legitimately sits on its own pad, and a tight P/N via-via collision is the
    very thing we test for here via the new_vias[i+1:] pass). Mirrors
    diff_pair_multipoint._fans_fit, which already guards the multipoint relocation.

    A via and another net's copper are priced at the clearance check_drc
    grades the pair at (#1136): the stack against a via (the partner's
    included), the track's layer against a track, the copper the two share
    against a pad (`pad_pair_clearance_before_override`, with the pad's
    override applied below as it always was). A board that declares no
    class and no .kicad_dru rule reads `config.clearance` throughout.

    Returns (fit, reason).
    """
    from check_drc import (check_via_via_overlap, check_via_drill_overlap,
                            check_pad_via_overlap, check_pad_drill_via_overlap)
    from plane_pad_tap import copper_with_inflight
    board_segs, board_vias = copper_with_inflight(pcb_data)
    clearance = config.clearance
    mp = config.max_pair_clearance()
    _inert = config.pair_clearance_inert()
    h2h = config.hole_to_hole_clearance
    margin = _DRC_CLEARANCE_MARGIN
    # (two holes too near are no graze a later step moves a via off: KiCad's own tolerance, as a share of the distance)
    hole_margin = KICAD_DRC_EPSILON_MM / max(h2h, 1e-9)
    routing_layers = [l for l in config.layers if l.endswith('.Cu')]
    new_ids = {id(v) for v in new_vias}
    # The pair's own nets (P and N of a coupled diff pair). Used ONLY by the
    # foreign-SEGMENT check below: a coupled pair's partner stub converges toward
    # the shared fan point AT the coupling gap, which is intended coupling, not a
    # foreign graze -- so the segment check must exclude both, mirroring the
    # _partners exclude set the sibling stub-clearance checks already use. The
    # pad/via checks deliberately DO include the partner (a P via grazing the
    # adjacent N PAD is a real short).
    pair_nets = {v.net_id for v in new_vias}
    pads_by_net = getattr(pcb_data, 'pads_by_net', None) or {}

    for i, v in enumerate(new_vias):
        # vs the partner net's new pad via (the P/N via-via at the pad pitch).
        for w in new_vias[i + 1:]:
            # (two vias of ONE net keep the flat value: check_drc grades no
            # clearance between them)
            vw_clr = (clearance if w.net_id == v.net_id else
                      config.pair_clearance(v.net_id, w.net_id, kind='stack'))
            if check_via_via_overlap(v, w, vw_clr, margin)[0]:
                return False, "P/N pad vias collide (via-via)"
            if check_via_drill_overlap(v, w, h2h, hole_margin)[0]:
                return False, "P/N pad via drills collide (hole-to-hole)"
        # vs existing vias: bodies only for FOREIGN nets (same-net copper may
        # touch), but drills for EVERY net -- hole-to-hole is a fab rule, not
        # an electrical one (#282: a new pad via 0.125mm from the pair's own
        # fanout via-in-pad has physically overlapping drills).
        for ev in board_vias:
            if id(ev) in new_ids:
                continue
            if ev.net_id != v.net_id and check_via_via_overlap(
                    v, ev, config.pair_clearance(v.net_id, ev.net_id,
                                                 kind='stack'), margin)[0]:
                return False, "pad via grazes a foreign via (via-via)"
            if check_via_drill_overlap(v, ev, h2h, hole_margin)[0]:
                return False, "pad via drill grazes a via drill (hole-to-hole)"
        # vs foreign AND partner pads. Exclude only the via's OWN-net pad (the one
        # it legitimately sits on); the PARTNER net's pad IS checked, since a P-pad
        # via grazing the adjacent N pad (a 0.5mm-pitch connector) is a real PAD-VIA
        # short - the /SYZYGY1.C2P_CLK_P via-vs-C2P_CLK_N(J4.36) case.
        for pad_net, pads in pads_by_net.items():
            for pad in pads:
                # Per-pad clearance override (#326/#513 item 2) wins where larger:
                # a swap via validated at a relaxed/fine clearance can still graze
                # a pad carrying its own (clearance ...) override, which KiCad
                # grades at max(pair) -- pocat_comms LQFP/QFN 0.1524mm imports.
                # No grading-margin slack when the override governs: the post-route
                # via-nudge cannot fix a via boxed between two long override pads
                # (moving off one worsens the other), so a margin-graze ships.
                # #1136: the override is weighed against the pair's own value.
                if pad_net != v.net_id:
                    pad_base = clearance if _inert else \
                        config.pad_pair_clearance_before_override(
                        pad, v.net_id)
                    pad_clr = max(pad_base,
                                  getattr(pad, 'local_clearance', 0.0) or 0.0)
                    pad_margin = margin if pad_clr == pad_base else 0.0
                    if check_pad_via_overlap(
                            pad, v, pad_clr, routing_layers, pad_margin)[0]:
                        return False, "pad via grazes a foreign pad (pad-via)"
                # drills: net-independent (same-net THT pad drill still conflicts)
                if check_pad_drill_via_overlap(pad, v, h2h, hole_margin)[0]:
                    return False, "pad via drill grazes a pad drill (hole-to-hole)"
        # vs foreign SEGMENTS (#336): a through-via's barrel spans every layer,
        # so any foreign track within (via_r + w/2 + clearance) is a VIA-SEGMENT
        # graze -- butterstick's S16 swap via landed 0.10mm from S19's In3
        # fanout stub because nothing here looked at segments.
        vr = v.size / 2.0
        for sg in board_segs:
            if sg.net_id in pair_nets:
                continue  # own net OR the coupled partner's converging stub
            # Same tolerance as the other checks in this function (via-via,
            # via-drill, ...): a swap via grazing foreign copper by up to the
            # grading margin is accepted here and cleaned by the post-route
            # via-nudge (nudge_grazing_vias moves it to full clearance without
            # disconnecting). Demanding near-full clearance at placement instead
            # only rejected swaps the nudge would have fixed -- and the earlier
            # tightening was misattributed to cynthion MEZZANINE6, which is an
            # UNBLOCK via handled by the #339 refit, not a swap via.
            # #1136: the margin is taken off the pair's own value.
            need = vr + sg.width / 2.0 + mp - margin
            # cheap bbox reject before the exact distance (at the widest
            # pair value, so only a track that could graze is priced)
            if (v.x < min(sg.start_x, sg.end_x) - need or
                    v.x > max(sg.start_x, sg.end_x) + need or
                    v.y < min(sg.start_y, sg.end_y) - need or
                    v.y > max(sg.start_y, sg.end_y) + need):
                continue
            need = vr + sg.width / 2.0 + config.pair_clearance(
                v.net_id, sg.net_id, sg.layer) - margin
            if point_to_segment_distance(v.x, v.y, sg.start_x, sg.start_y,
                                         sg.end_x, sg.end_y) < need:
                return False, "pad via grazes a foreign track (via-segment)"
    why = pad_vias_refusal(pcb_data, new_vias, config)
    if why:
        return False, f"pad {why}"
    return True, ""


def pad_vias_refusal(pcb_data, vias, config) -> str:
    """Why vias put into pads may not stand there, by what no measure to the
    copper round them sees ('' where they may): a keep-out forbidding the via, a
    rule area to all or a rule to its net, as check_drc grades it; the interior of
    a filled graphic (#1683); a hole_clearance rule."""
    from check_drc import filled_graphic_refusal, hole_rule_refusal
    from single_ended_routing import _keepout_gate
    gate = _keepout_gate(pcb_data)
    return ((gate(vias=vias) if gate else '') or filled_graphic_refusal(
        pcb_data, vias=vias, clearance=lambda sh: 0.0)
        or hole_rule_refusal(pcb_data, getattr(config, 'rules', None), vias=vias))


def _swap_vias_fit_or_shrink(pcb_data, new_vias, config) -> bool:
    """A layer swap drops a through-via on EACH of the pair's two source (or target)
    pads. At a tight pad pitch (e.g. a 0.5mm connector -- lumenpnp USB_D) two
    full-size via bodies/drills collide (VIA-VIA / hole-to-hole) or graze a foreign
    via/pad, and nothing on the solo-switch path validated them (only the bare-pad
    TARGET swap did, via #241). The swap itself is fine (the pair genuinely needs
    that layer), so SHRINK the new vias toward the deepest escalation rung until
    they fit; only if even that via still overlaps does the caller revert the swap.

    Returns True if the vias fit (possibly after shrinking, mutating size/drill in
    place so the writer emits the shrunk via); False if they can't be made to fit
    without going below the floor (originals restored). #277."""
    if not new_vias:
        return True
    if _bare_pad_pair_vias_fit(pcb_data, new_vias, config)[0]:
        return True
    from fab_tiers import (escalation_rungs, warn_fab_escalation, note_narrowing,
                           via_hole_ring, ladder_escalates, rung_tier,
                           get_escalation_policy)
    copper = sum(1 for l in config.layers if l.endswith('.Cu'))
    # escalation_rungs, never the physical fab floor: empty under --escalation
    # off (the vias stay as asked and the caller reverts the swap), bounded by
    # a hard tier, raised to the board's own minimums under board (#857) and to
    # the stricter of the two nets' rule minimums (#530).
    net_floors = {}
    for v in new_vias:
        for k, f in config.rule_floors(v.net_id).items():
            net_floors[k] = max(net_floors.get(k, 0.0), f)
    ladder = escalation_rungs(copper, extra_floors=net_floors)
    if not ladder:
        return False
    via_floor = min(f['via_diameter'] for f in ladder)
    drill_floor = min(f['via_drill'] for f in ladder)
    orig = [(v.size, v.drill) for v in new_vias]
    ANNULAR = 0.1  # keep body - drill >= this (2x ring) as we shrink
    # #1914: the copper-to-hole ring, size by size: at each size the drill
    # capped to leave the ring round it -- (size - drill) / 2 >=
    # via_hole_ring() holds another net's copper, kept at the clearance off
    # the via's copper, at the hole clearance off its hole -- is tried first.
    # Under ``fab`` the ring is PREFERRED: the drill without the cap is tried
    # next (the run's via census names what ships below the ring), and the
    # cap never takes a drill below the nominal rung's when the uncapped one
    # is at or above it -- the ring is not a reason to step to a smaller
    # (costlier) tier. Under ``board`` it is REQUIRED (#2018): the cap may
    # take the drill down to the ladder's floor, and only ring-holding pairs
    # are tried.
    ring = via_hole_ring()
    board_rules = bool(ring) and get_escalation_policy()[0] == 'board'
    nominal_drill = min(f['via_drill'] for i, f in enumerate(ladder)
                        if rung_tier(ladder, i) == 0)
    size = config.via_size
    while size > via_floor + 1e-9:
        size = max(round(size - 0.05, 3), via_floor)
        drill = max(min(config.via_drill, round(size - ANNULAR, 3)), drill_floor)
        if drill >= size:              # floor drill wider than the shrunk body: stop
            break
        pairs = [(size, drill)]
        if ring:
            held = round(size - 2.0 * ring, 3)
            lo = (drill_floor if board_rules or drill < nominal_drill - 1e-9
                  else nominal_drill)
            if lo - 1e-9 <= held < drill - 1e-9:
                pairs.insert(0, (size, held))
            if board_rules:
                # the ring is required (fab_tiers._prefer_hole_ring)
                pairs = [(s_, d_) for s_, d_ in pairs
                         if (s_ - d_) / 2.0 >= ring - 1e-9]
        for size_, drill_ in pairs:
            for v in new_vias:
                v.size, v.drill = size_, drill_
            if _bare_pad_pair_vias_fit(pcb_data, new_vias, config)[0]:
                if ladder_escalates(ladder, size_, drill_):
                    warn_fab_escalation("layer-swap pad vias")
                for v in new_vias:
                    note_narrowing(v.net_id, 'via_diameter', config.via_size, size_,
                                   'layer-swap pad via')
                return True
    for v, (s, d) in zip(new_vias, orig):
        v.size, v.drill = s, d
    return False


def _find_blocking_single_ended_nets(
    stub_p, stub_n, dest_layer: str, pcb_data: PCBData, diff_pair_net_ids: Set[int]
) -> List[int]:
    """
    Find single-ended net IDs that block the given stubs from moving to dest_layer.

    Returns list of net IDs that:
    1. Have segments on dest_layer that overlap with stub bounding box
    2. Are NOT part of any diff pair
    """
    our_segments = stub_p.segments + stub_n.segments
    our_net_ids = {stub_p.net_id, stub_n.net_id}
    blocking_nets = set()

    # Use same tolerance as validate_stub_no_overlap
    y_tolerance = STUB_OVERLAP_Y_TOLERANCE

    for seg in pcb_data.segments:
        if seg.layer != dest_layer:
            continue
        if seg.net_id in our_net_ids:
            continue
        if seg.net_id in diff_pair_net_ids:
            continue

        # Check if segment bounding box overlaps with any of our segments
        for our_seg in our_segments:
            # Segment objects have start_x, start_y, end_x, end_y attributes
            our_x_min = min(our_seg.start_x, our_seg.end_x)
            our_x_max = max(our_seg.start_x, our_seg.end_x)
            our_y_min = min(our_seg.start_y, our_seg.end_y)
            our_y_max = max(our_seg.start_y, our_seg.end_y)

            seg_x_min = min(seg.start_x, seg.end_x)
            seg_x_max = max(seg.start_x, seg.end_x)
            seg_y_min = min(seg.start_y, seg.end_y)
            seg_y_max = max(seg.start_y, seg.end_y)

            # Check if bounding boxes overlap (with y tolerance)
            x_overlap = our_x_min <= seg_x_max and seg_x_min <= our_x_max
            y_overlap = (our_y_min - y_tolerance) <= seg_y_max and seg_y_min <= (our_y_max + y_tolerance)

            if x_overlap and y_overlap:
                blocking_nets.add(seg.net_id)
                break

    return list(blocking_nets)


def _get_single_ended_stub_on_layer(
    pcb_data: PCBData, net_id: int, layer: str, config: GridRouteConfig
):
    """Get stub info for a single-ended net on the given layer."""
    sources, targets, error = get_net_endpoints(pcb_data, net_id, config)
    if error or not sources or not targets:
        return None

    src_layer = config.layers[sources[0][2]]
    tgt_layer = config.layers[targets[0][2]]

    # Check if this net has a stub on the requested layer
    if src_layer == layer:
        return get_stub_info(pcb_data, net_id, sources[0][3], sources[0][4], layer)
    elif tgt_layer == layer:
        return get_stub_info(pcb_data, net_id, targets[0][3], targets[0][4], layer)

    return None


def _validate_single_ended_swap(
    stub, dest_layer: str, pcb_data: PCBData, config: GridRouteConfig,
    exclude_net_ids: Set[int] = None
) -> bool:
    """Validate that a single-ended stub can move to dest_layer without conflicts."""
    from stub_layer_switching import segments_intersect_2d

    if getattr(stub, 'locked', False):
        return False    # #1261: KiCad-locked copper never moves
    from stub_layer_switching import forbidden_destination
    if forbidden_destination(config, dest_layer, pcb_data, (stub.net_id,)):
        return False

    if exclude_net_ids is None:
        exclude_net_ids = set()

    # Check for segment intersections on destination layer
    our_segments = stub.segments
    our_net_ids = {stub.net_id} | exclude_net_ids

    for our_seg in our_segments:
        for other in pcb_data.segments:
            if other.layer != dest_layer:
                continue
            if other.net_id in our_net_ids:
                continue
            # Check if segments actually intersect
            if segments_intersect_2d(
                (our_seg.start_x, our_seg.start_y), (our_seg.end_x, our_seg.end_y),
                (other.start_x, other.start_y), (other.end_x, other.end_y)
            ):
                return False

    return True


def _end_of(info, end: str) -> Tuple:
    """(its layer, the other end's layer, its endpoints, the pair) for one end,
    'source' or 'target', of a pair's (src_layer, tgt_layer, sources, targets, pair)."""
    src_layer, tgt_layer, sources, targets, pair = info
    if end == 'source':
        return src_layer, tgt_layer, sources, pair
    return tgt_layer, src_layer, targets, pair


def _pad_vias_said(vias) -> str:
    return f", added {len(vias)} pad via(s)" if vias else ""


class _PairSwaps:
    """The stubs of the diff pairs while they are moved from layer to layer.

    Every way of moving them is written once, for the source end and the target
    end alike: against another pair's stubs (`trade`), alone (`solo`), alone once
    a single-ended net has made room (`after_a_blocker`), and from a bare target
    pad (`bare_pads`). Each returns whether the pair was moved, and keeps the
    board, the two books of what stands on which layer, and the lists of what
    was laid.
    """

    def __init__(self, pcb_data, config, can_swap_to_top_layer, stubs_by_layer,
                 endpoints_by_layer, modifications, vias, segments, probe_obstacles,
                 bare_pad_swaps):
        self.pcb_data = pcb_data
        self.config = config
        self.can_swap_to_top_layer = can_swap_to_top_layer
        self.stubs_by_layer = stubs_by_layer
        self.endpoints_by_layer = endpoints_by_layer
        self.modifications = modifications
        self.vias = vias
        self.segments = segments
        self.probe_obstacles = probe_obstacles
        self.bare_pad_swaps = bare_pad_swaps
        self.done = set()       # the pairs moved so far

    def stubs_at(self, pair, ends, layer) -> Tuple:
        """The pair's P and N stub at one end; None for one there is none of."""
        end = ends[0]
        return (get_stub_info(self.pcb_data, pair.p_net_id, end[5], end[6], layer),
                get_stub_info(self.pcb_data, pair.n_net_id, end[7], end[8], layer))

    def may_go(self, stubs, layer) -> bool:
        """Not onto F.Cu where the run keeps it free, but for stubs at the edge
        of a BGA."""
        return (self.can_swap_to_top_layer or layer != 'F.Cu'
                or any(is_edge_stub(s.pad_x, s.pad_y, self.config.bga_exclusion_zones)
                       for s in stubs))

    def valid(self, stubs, layer, partner=None, partner_nets=()) -> Tuple[bool, str]:
        return validate_swap(
            stubs[0], stubs[1], layer, self.stubs_by_layer, self.pcb_data, self.config,
            swap_partner_name=partner, swap_partner_net_ids=set(partner_nets),
            stub_endpoints_by_layer=self.endpoints_by_layer)

    def lay(self, moves, first=None) -> Optional[List]:
        """Lay each (stub, layer) of `moves`. Returns the pad vias that took, or
        None with everything taken back where they do not fit beside each other
        even at the fab's floor (#277, #299). `first`: the (vias, modifications)
        of a net already moved out of the way, kept or taken back with the rest
        -- recorded before that, the via of a move taken back again shipped as a
        duplicate (#221)."""
        first_vias, first_mods = first or ([], [])
        vias, mods = [], []
        for stub, layer in moves:
            new_vias, new_mods = apply_stub_layer_switch(self.pcb_data, stub, layer,
                                                         self.config, debug=False)
            vias += new_vias
            mods += new_mods
        if not _swap_vias_fit_or_shrink(self.pcb_data, first_vias + vias, self.config):
            revert_stub_layer_switch(self.pcb_data, mods, vias)
            if first:
                revert_stub_layer_switch(self.pcb_data, first_mods, first_vias)
            return None
        self.modifications.extend(first_mods + mods)
        self.vias.extend(first_vias + vias)
        return vias

    def moved(self, name, stubs, old, new) -> None:
        """Note the pair as done and its stubs on their new layer."""
        for book, what in ((self.stubs_by_layer, stubs[0].segments + stubs[1].segments),
                           (self.endpoints_by_layer, [(s.x, s.y) for s in stubs])):
            if old in book:
                book[old] = [entry for entry in book[old] if entry[0] != name]
            book.setdefault(new, []).append((name, what))
        self.done.add(name)

    def trade(self, name, info, other, other_info, end) -> Optional[bool]:
        """Two pairs change layers at one end. None where that may not be, False
        where it may but the pad vias do not fit."""
        here, there, ends, pair = _end_of(info, end)
        _, _, other_ends, other_pair = _end_of(other_info, end)
        ours = self.stubs_at(pair, ends, here)
        theirs = self.stubs_at(other_pair, other_ends, there)
        if not all(ours + theirs):
            return None
        if not self.may_go(ours, there) or not self.may_go(theirs, here):
            return None
        what = f"{end.capitalize()} swap"
        valid, reason = self.valid(ours, there, other,
                                   (other_pair.p_net_id, other_pair.n_net_id))
        if valid:
            valid, reason = self.valid(theirs, here, name, (pair.p_net_id, pair.n_net_id))
        if not valid:
            print(f"    {what} validation failed for {name}: {reason}")
            return None
        vias = self.lay([(ours[0], there), (ours[1], there), (theirs[0], here), (theirs[1], here)])
        if vias is None:
            print(f"    {what} skipped for {name}: pad vias overlap, can't shrink to fab floor")
            return False
        self.moved(name, ours, here, there)
        self.moved(other, theirs, there, here)
        print(f"  {what}: {name} ({here}->{there}) <-> {other} ({there}->{here})"
              f"{_pad_vias_said(vias)}")
        return True

    def partner(self, name, info, all_info, end) -> Optional[str]:
        """The pair whose stubs at the same end lie on the other end's layer, over
        ours, and that needs a via itself: one that needs none would after it."""
        here, there, ends, pair = _end_of(info, end)
        stubs = self.stubs_at(pair, ends, here)
        if not all(stubs):
            return None
        # (no pair's nets left out: every net with a track over ours there)
        nets = set(_find_blocking_single_ended_nets(*stubs, there, self.pcb_data, set()))
        for other, other_info in all_info.items():
            other_here, other_there, other_ends, other_pair = _end_of(other_info, end)
            if (other != name and other_here == there != other_there
                    and nets & {other_pair.p_net_id, other_pair.n_net_id}
                    and all(self.stubs_at(other_pair, other_ends, there))):
                return other
        return None

    def solo(self, name, info, end, again="") -> bool:
        """The pair's stubs at one end go to the other end's layer. `again` names
        the round of a later try, which says only what it moves."""
        here, there, ends, pair = _end_of(info, end)
        what = f"Solo {end} switch{again}"
        stubs = self.stubs_at(pair, ends, here)
        if not all(stubs):
            return end == 'target' and not again and self.bare_pads(name, info, stubs)
        if not self.may_go(stubs, there):
            reason = "would move to F.Cu (top layer)"
        else:
            valid, reason = self.valid(stubs, there)
            if valid:
                vias = self.lay([(stub, there) for stub in stubs])
                if vias is not None:
                    self.moved(name, stubs, here, there)
                    print(f"  {what}: {name} ({here}->{there}){_pad_vias_said(vias)}")
                    return True
                reason = "pad vias overlap, can't shrink to fab floor"
        if not again:
            print(f"    {what} skipped for {name}: {reason}")
        return False

    def after_a_blocker(self, name, info, end, pair_net_ids) -> bool:
        """The pair's stubs at one end go to the other end's layer once a
        single-ended net in their way there has gone to a third one."""
        here, there, ends, pair = _end_of(info, end)
        pcb_data, config = self.pcb_data, self.config
        stubs = self.stubs_at(pair, ends, here)
        if not all(stubs):
            return False
        for net_id in _find_blocking_single_ended_nets(*stubs, there, pcb_data, pair_net_ids):
            blocker = _get_single_ended_stub_on_layer(pcb_data, net_id, there, config)
            if not blocker:
                continue
            for layer in config.routable_layers():
                if layer in (here, there) or not self.may_go([blocker], layer):
                    continue
                if not _validate_single_ended_swap(blocker, layer, pcb_data, config,
                                                   {pair.p_net_id, pair.n_net_id}):
                    continue
                # On the board first: the pair's check has to see it moved.
                first = apply_stub_layer_switch(pcb_data, blocker, layer, config, debug=False)
                if not self.valid(stubs, there)[0]:
                    revert_stub_layer_switch(pcb_data, first[1], first[0])
                    continue
                vias = self.lay([(stub, there) for stub in stubs], first)
                if vias is None:
                    print(f"    Solo {end} switch (blocker move) skipped for {name}: "
                          f"pad vias overlap")
                    continue
                self.moved(name, stubs, here, there)
                net = pcb_data.nets.get(net_id)
                print(f"  Solo {end} switch: {name} ({here}->{there}) after moving "
                      f"{net.name if net else f'net {net_id}'} to {layer}{_pad_vias_said(vias)}")
                return True
        return False

    def bare_pads(self, name, info, stubs) -> bool:
        """The target is two bare outer-layer pads (e.g. connector pins on F.Cu or
        B.Cu), the pair's source on another layer: drop a through-via on each pad
        and grow a short stub on that layer, which the router can land on."""
        src_layer, tgt_layer, sources, targets, pair = info
        pcb_data, config = self.pcb_data, self.config
        if tgt_layer not in ('F.Cu', 'B.Cu'):
            missing = '+'.join(half for half, stub in zip('PN', stubs) if not stub)
            print(f"    Solo target switch skipped for {name}: can't find {missing} stub at target "
                  f"({targets[0][5]:.2f}, {targets[0][6]:.2f}) on {tgt_layer}")
            return False
        p_tgt_x, p_tgt_y = targets[0][5], targets[0][6]
        n_tgt_x, n_tgt_y = targets[0][7], targets[0][8]
        # Aim the stubs toward the pair's source so the free ends open the
        # right way for the launcher.
        src_cx = (sources[0][5] + sources[0][7]) / 2
        src_cy = (sources[0][6] + sources[0][8]) / 2
        tgt_cx, tgt_cy = (p_tgt_x + n_tgt_x) / 2, (p_tgt_y + n_tgt_y) / 2
        # Fan onto the layer the pair comes on, or where it is shut round
        # the target (a connector's wall of pads, with inner layers open:
        # issue #121) onto the most open one, a plane's last.
        fan_layer = src_layer
        if self.probe_obstacles is not None:
            from layer_swap_fallback import rank_fallback_layers
            ranked = rank_fallback_layers(
                config, pcb_data, self.probe_obstacles, tgt_cx, tgt_cy, tgt_layer, comes_on=src_layer)
            if ranked:
                fan_layer = ranked[0]
                if fan_layer != src_layer:
                    print(f"    Bare-pad target launch layer: {fan_layer} "
                          f"(most open; src is {src_layer})")

        def skipped(why):
            print(f"    Bare-pad target swap skipped for {name}: {why}")
            return False
        # src_layer is the source stub's CURRENT layer, which may be a
        # forbidden one (a --layers subset run); with no routable
        # layer ranked, the fan would lay its stubs there.
        if fan_layer not in config.routable_layers():
            return skipped(f"{fan_layer} is a forbidden layer")
        # The fan-out drops a through-via on each pad; don't let either
        # barrel punch through another net's under-pad copper (issue #123).
        # Check EACH via against the PARTNER pair-net too: a through-via
        # for one half can land inside the other half's pad copper (a big
        # connector pad on a different net) -- a real P-to-N short, which
        # leaving the partner out of the check let happen (#90/#130).
        # via_barrel_clear_of_foreign_copper adds the via's own net to the
        # exclude internally, so pass empty: the P via is checked vs N +
        # all others, the N via vs P + all others.
        from stub_layer_switching import via_barrel_clear_of_foreign_copper
        for x, y, net_id in ((p_tgt_x, p_tgt_y, pair.p_net_id), (n_tgt_x, n_tgt_y, pair.n_net_id)):
            clear, reason = via_barrel_clear_of_foreign_copper(x, y, net_id, pcb_data, config, set())
            if not clear:
                return skipped(reason)
        # #581: the fan drops a via ON each pad -- forbidden while an
        # active (> 0) same-net pad via clearance is in force.
        if getattr(config, 'same_net_pad_clearance', -1.0) > 0:
            return skipped("pad vias forbidden by same-net pad clearance (#581)")

        # Candidate stub directions (issue #357): aiming BOTH stubs at
        # the pair's source center converges them -- from fine-pitch
        # pads the two connectors end up sub-gap to each other and one
        # sweeps the PARTNER's pad via. Try the aimed geometry first, then
        # a parallel escape perpendicular to the pad-pair axis (toward the
        # source half-plane), which keeps the stubs a full pad pitch apart.
        ax, ay = n_tgt_x - p_tgt_x, n_tgt_y - p_tgt_y
        length = math.hypot(ax, ay) or 1.0
        px, py = -ay / length, ax / length
        if px * (src_cx - tgt_cx) + py * (src_cy - tgt_cy) < 0:
            px, py = -px, -py
        for toward_p, toward_n in (((src_cx, src_cy), (src_cx, src_cy)),
                                   ((p_tgt_x + px, p_tgt_y + py), (n_tgt_x + px, n_tgt_y + py))):
            via_p, stub_p = apply_bare_pad_target_via(
                pcb_data, pair.p_net_id, p_tgt_x, p_tgt_y, fan_layer,
                toward_p[0], toward_p[1], config)
            via_n, stub_n = apply_bare_pad_target_via(
                pcb_data, pair.n_net_id, n_tgt_x, n_tgt_y, fan_layer,
                toward_n[0], toward_n[1], config)
            # via_p/via_n are None when an existing same-net via-in-pad
            # was reused (#282): no new hole, nothing to validate or
            # undo for it.
            new_vias = [v for v in (via_p, via_n) if v is not None]
            # Issue #241: the two pad vias can't fit at a tight connector
            # pad pitch (0.5mm) - they collide with each other / graze
            # neighbouring pads below clearance. Validate at check_drc's
            # clearance and, if they don't fit, undo the swap so the pair
            # routes to the bare pads instead (the right treatment for a
            # dense connector fan-out).
            fit, why = _bare_pad_pair_vias_fit(pcb_data, new_vias, config)
            # The synthesized stubs are geometric copper: validate them
            # against foreign pads AND routed tracks/vias on the fan layer
            # (#282: a stub anchored at a reused ball via runs straight at
            # the neighbouring BGA ball's pad). Same validators the solo
            # switch path uses.
            if fit:
                why = bare_pad_stubs_refusal(stub_p, stub_n, via_p, via_n, pcb_data, config)
                fit = not why
            if fit:
                break
            # undo this candidate before trying the next
            for via in new_vias:
                if via in pcb_data.vias:
                    pcb_data.vias.remove(via)
            for stub in (stub_p, stub_n):
                if stub in pcb_data.segments:
                    pcb_data.segments.remove(stub)
        else:
            return skipped(f"{why} (pair routes to the bare pads instead)")
        if len(new_vias) < 2:
            print(f"    Bare-pad target swap: reused {2 - len(new_vias)} existing via(s) at the pad "
                  f"(no new hole, #282)")
        self.vias.extend(new_vias)
        self.segments.extend([stub_p, stub_n])

        # Register the new stubs (on fan_layer) so later swap validation sees them.
        self.stubs_by_layer.setdefault(fan_layer, []).append((name, [stub_p, stub_n]))
        self.endpoints_by_layer.setdefault(fan_layer, []).append(
            (name, [(stub_p.end_x, stub_p.end_y), (stub_n.end_x, stub_n.end_y)]))
        self.done.add(name)
        # Record the synthesized copper so the caller can UNDO this swap
        # if the pair later fails to route: the bare-pad target stub can
        # pin the pair into a forced P/N crossing, yet the same pair
        # routes cleanly to the bare pads with a plain via (issue #142).
        if self.bare_pad_swaps is not None:
            # Only NEW vias are undo-removable; a reused fanout via
            # pre-exists this swap and must never be dropped (#282).
            self.bare_pad_swaps[name] = {'vias': new_vias, 'stubs': [stub_p, stub_n]}
        print(f"  Bare-pad target swap: {name} ({tgt_layer} pad -> {fan_layer} stub), "
              f"added {len(new_vias)} pad via(s)")
        return True

def apply_diff_pair_layer_swaps(
    pcb_data: PCBData,
    config: GridRouteConfig,
    diff_pair_ids_to_route_set: List[Tuple[str, DiffPairNet]],
    diff_pairs: Dict[str, DiffPairNet],
    can_swap_to_top_layer: bool,
    all_segment_modifications: List,
    all_swap_vias: List,
    verbose: bool = False,
    all_swap_segments: Optional[List] = None,
    probe_obstacles=None,
    bare_pad_swaps: Optional[Dict] = None
) -> Tuple[int, Dict, Dict]:
    """
    Apply upfront layer swap optimization for diff pairs.

    A pair whose two ends lie on different layers needs a via. At its source end,
    then at its target end, its stubs change layers with another pair's that lie
    over them, or alone; then alone once more while that frees anything, then with
    any other pair that needs a via the other way round, and last once a
    single-ended net has made room.

    Args:
        pcb_data: PCB data structure (modified in place)
        config: Routing configuration
        diff_pair_ids_to_route_set: List of (pair_name, pair) tuples to route
        diff_pairs: Dict of all diff pairs
        can_swap_to_top_layer: Whether stubs can be swapped to F.Cu
        all_segment_modifications: List to append layer modifications (modified in place)
        all_swap_vias: List to append vias from swapping (modified in place)
        verbose: Whether to print verbose output

    Returns:
        (total_layer_swaps, all_stubs_by_layer, stub_endpoints_by_layer)
    """
    print(f"\nAnalyzing layer swaps for {len(diff_pair_ids_to_route_set)} diff pair(s)...")

    def layer_info(pairs):
        """pair_name -> (src_layer, tgt_layer, sources, targets, pair)"""
        found = {}
        for name, pair in pairs:
            sources, targets, error = get_diff_pair_endpoints(pcb_data, pair.p_net_id, pair.n_net_id, config)
            if not error and sources and targets:
                found[name] = (config.layers[sources[0][4]], config.layers[targets[0][4]],
                               sources, targets, pair)
        return found

    # The pairs that need a via, of those we route; ALL diff pairs, for finding
    # swap partners and for what stands on each layer.
    need_via = [(name, info) for name, info in layer_info(diff_pair_ids_to_route_set).items()
                if info[0] != info[1]]
    all_info = layer_info(diff_pairs.items())
    all_stubs_by_layer = collect_stubs_by_layer(pcb_data, all_info, config)
    stub_endpoints_by_layer = collect_stub_endpoints_by_layer(pcb_data, all_info, config)
    swaps = _PairSwaps(pcb_data, config, can_swap_to_top_layer, all_stubs_by_layer,
                       stub_endpoints_by_layer, all_segment_modifications, all_swap_vias,
                       [] if all_swap_segments is None else all_swap_segments,
                       probe_obstacles, bare_pad_swaps)

    def left():
        """Those not moved yet, asked anew at each step."""
        return ((name, info) for name, info in need_via if name not in swaps.done)

    total = alone = 0
    for end in ('source', 'target'):
        traded = 0
        for name, info in left():
            other = swaps.partner(name, info, all_info, end)
            if other and swaps.trade(name, info, other, all_info[other], end):
                traded += 1
        if traded:
            print(f"Applied {traded} {end} layer swap(s)")
        moved = sum(swaps.solo(name, info, end) for name, info in left())
        if moved:
            print(f"Applied {moved} solo {end} layer switch(es)")
        total += traded + moved
        alone += moved

    # A layer set free may let another pair go.
    rounds = 1
    while alone:
        rounds += 1
        alone = sum(swaps.solo(name, info, end, f" (round {rounds})")
                    for end in ('source', 'target') for name, info in left())
        if alone:
            print(f"Applied {alone} additional solo switch(es) in round {rounds}")
        total += alone

    # Two pairs that each need a via, the one the other way round.
    traded = 0
    for name, info in left():
        for other, other_info in left():
            if other == name or other_info[:2] != (info[1], info[0]):
                continue
            swapped = swaps.trade(name, info, other, other_info, 'source')
            if swapped is None:
                swapped = swaps.trade(name, info, other, other_info, 'target')
            if swapped:
                traded += 1
                break
    if traded:
        print(f"Applied {traded} layer swap(s) between pairs that both needed a via")

    # Single-ended nets make room for the pairs that still need a via.
    pair_net_ids = {net_id for pair in diff_pairs.values() for net_id in (pair.p_net_id, pair.n_net_id)}
    cleared = sum(any(swaps.after_a_blocker(name, info, end, pair_net_ids) for end in ('source', 'target'))
                  for name, info in left())
    if cleared:
        print(f"Applied {cleared} single-ended swap(s) to enable diff pair switches")

    for name, info in left():
        print(f"  No swap found: {name} ({info[0]}->{info[1]}) - will need via")

    return total + traded + cleared, all_stubs_by_layer, stub_endpoints_by_layer


def _net_connected_pad_locs(pcb_data: PCBData, net_id: int, tolerance: float) -> set:
    """Pad (x, y) locations of net_id that already share a connected component with
    another pad of the same net -- i.e. committed pad-to-pad copper.

    Via/zone-aware: reuses check_net_connectivity's union-find (the same model
    check_connected and the #263 cycle prune use), so a connection that bridges
    pads through a VIA to another layer is caught, not just same-layer copper."""
    from check_connected import check_net_connectivity
    segs = [s for s in pcb_data.segments if s.net_id == net_id]
    if not segs:
        return set()
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    pads = pcb_data.pads_by_net.get(net_id, [])
    zones = [z for z in (getattr(pcb_data, 'zones', None) or []) if getattr(z, 'net_id', None) == net_id]
    res = check_net_connectivity(net_id, segs, vias, pads, zones, tolerance=tolerance, pcb_data=pcb_data)
    # pad_components keys are (x, y, layer, component_ref): a THROUGH-HOLE pad
    # spans EVERY copper layer, so its per-layer expansion produces one entry per
    # layer, all sharing the same union-find root but at the SAME (x, y). Collapse
    # a pad's own multi-layer expansion to ONE anchor per position (issue #429) so
    # a lone THT pad (a connector reaching all layers, connected to nothing else)
    # is not mistaken for >=2 mutually-connected pads -- which would wrongly pin a
    # dangling fanout stub off it as immovable. A root only counts as committed
    # pad-to-pad copper when it spans >=2 DISTINCT pad positions.
    by_root = {}
    for loc, root in (res.get('pad_components') or {}).items():
        by_root.setdefault(root, set()).add((loc[0], loc[1]))
    connected = set()
    for locs in by_root.values():
        if len(locs) >= 2:
            connected.update(locs)
    return connected


def _stub_free_end_is_open(pcb_data: PCBData, stub, tolerance: float,
                           connected_pads: set = None) -> bool:
    """A stub is safe to relayer only if it is a DANGLING fanout stub, not part of
    an already-routed connection.

    If the stub launches from a pad that is ALREADY connected (via/zone-aware) to
    another pad of its net, the stub is committed pad-to-pad copper (fpga_sdram
    /CLK+: the 'source stub' was the whole coupled U1.B1<->J3 F.Cu run) -- relayering
    it would move that copper and sever the connection. A genuine fanout stub off a
    still-unconnected pad returns True. `connected_pads` is _net_connected_pad_locs
    for the stub's net (computed by the caller and memoized across its stubs)."""
    if stub is None or not stub.segments:
        return False
    if connected_pads is None:
        connected_pads = _net_connected_pad_locs(pcb_data, stub.net_id, tolerance)
    for px, py in connected_pads:
        if abs(px - stub.pad_x) < tolerance and abs(py - stub.pad_y) < tolerance:
            return False
    return True


def _classify_multipoint_endpoints(
    pcb_data: PCBData,
    config: GridRouteConfig,
    net_id: int,
    endpoints: List[Tuple],
    connected_pads: set,
) -> Optional[List[Dict]]:
    """Classify a multi-point net's endpoints for layer-swap planning (#265).

    Shared by the common-layer collapse and the per-cluster fallback. For each
    endpoint returns a dict:
      'ok'   : None  -> compatible with EVERY layer without moving (bare
               through-hole / via'd pad); or a set of layer names the endpoint
               already lives on with no move (a stub's current layer, or a bare
               SMD pad's copper layers).
      'stub' : a StubInfo when the endpoint is a genuinely dangling, fully
               walked fanout stub that a validated switch may relayer; else None.
      'cur'  : the endpoint's current layer name.

    Returns None when any endpoint's layer index is out of range (caller aborts).
    `endpoints` is get_multipoint_net_pads() output:
    [(gx, gy, layer_idx, orig_x, orig_y, endpoint_obj), ...].
    """
    from net_queries import expand_pad_layers
    from kicad_parser import pad_is_plated_through

    tol = STUB_POSITION_TOLERANCE

    def _has_via_at(px, py):
        return any(v.net_id == net_id and abs(v.x - px) < tol and abs(v.y - py) < tol
                   for v in pcb_data.vias)

    entries = []
    # The net's segments, read off the board once: nothing below moves copper,
    # and a plane net has hundreds of endpoints, each a whole-board scan.
    net_segs = [s for s in pcb_data.segments if s.net_id == net_id]
    for gx, gy, layer_idx, ox, oy, obj in endpoints:
        if layer_idx >= len(config.layers):
            return None
        layer_name = config.layers[layer_idx]
        # include_locked: a locked stub is still this endpoint's copper (its
        # layer is what the endpoint lives on); it is just never 'movable'.
        stub = get_stub_info(pcb_data, net_id, ox, oy, layer_name,
                             include_locked=True, net_segments_all=net_segs)
        if stub is not None and stub.segments:
            movable = (not stub.locked
                       and _stub_free_end_is_open(pcb_data, stub, tol,
                                                  connected_pads))
            if movable:
                # apply_stub_layer_switch moves the walked chain (plus
                # pad-touching segments); if the free-end walk did not cover
                # the group's whole same-layer component (T-branch, tolerance
                # jump), moving the subset would sever the group mid-trace.
                comp = connected_stub_segments_on_layer(
                    pcb_data, net_id, stub.layer, stub.segments)
                if len(comp) != len(stub.segments):
                    movable = False
            entries.append({'ok': {layer_name},
                            'stub': stub if movable else None,
                            'cur': layer_name})
        else:
            # Bare endpoint: a pad (or free-end position) with no copper here.
            if pad_is_plated_through(obj) or _has_via_at(ox, oy):
                entries.append({'ok': None, 'stub': None, 'cur': layer_name})  # all layers
            else:
                fixed = set(expand_pad_layers(getattr(obj, 'layers', None) or [],
                                              config.layers)) or {layer_name}
                entries.append({'ok': fixed, 'stub': None, 'cur': layer_name})
    return entries


def _collapse_multipoint_net_to_common_layer(
    pcb_data: PCBData,
    config: GridRouteConfig,
    net_name: str,
    net_id: int,
    endpoints: List[Tuple],
    can_swap_to_top_layer: bool,
    combined_stubs_by_layer: Dict,
    all_segment_modifications: List,
    all_swap_vias: List,
    all_swap_segments: Optional[List],
    connected_pads: set,
    verbose: bool = False
) -> int:
    """Move every stub of a multi-point net onto one common layer (issue #265).

    Multi-point nets (3+ unconnected endpoints) are routed incrementally
    (closest pair, then taps), so the two-point (source, target) swap model
    doesn't apply. Conservative first cut: find a single layer every endpoint
    can live on — bare through-hole / via'd pads reach all layers, bare SMD
    pads are fixed to their copper layers, stubs count as movable only when
    their free end is a genuinely dangling fanout stub — and swap all
    off-layer movable stubs onto it, so the incremental routing needs no
    layer-change vias. When no single common layer is feasible/validated this
    returns -1 and the caller falls back to a per-cluster assignment
    (_assign_multipoint_net_per_cluster) that minimises the number of distinct
    layers instead of forcing one.

    `endpoints` is get_multipoint_net_pads() output:
    [(gx, gy, layer_idx, orig_x, orig_y, endpoint_obj), ...].

    Returns: number of stubs moved (> 0 = applied), 0 = a common layer already
    exists with nothing to move, -1 = no feasible/validated common layer.
    """
    entries = _classify_multipoint_endpoints(
        pcb_data, config, net_id, endpoints, connected_pads)
    if entries is None:
        return -1

    # Rank candidate destination layers: fewest new pad vias, then fewest
    # moved stubs, then stack order. A zero-move candidate means some layer
    # already satisfies every endpoint — nothing to do.
    candidates = []
    for L in config.routable_layers():
        to_move = []
        feasible = True
        for e in entries:
            if e['ok'] is None or L in e['ok']:
                continue
            if e['stub'] is not None:
                to_move.append(e['stub'])
            else:
                feasible = False
                break
        if not feasible:
            continue
        if not to_move:
            return 0
        if L == 'F.Cu' and not can_swap_to_top_layer:
            continue
        new_via_count = sum(1 for s in to_move if needs_pad_via_for_switch(s))
        candidates.append((new_via_count, len(to_move), config.layers.index(L), L, to_move))
    candidates.sort(key=lambda c: (c[0], c[1], c[2]))

    for _, _, _, dest_layer, to_move in candidates:
        ok = True
        for stub in to_move:
            valid, reason = validate_single_swap(
                stub, dest_layer, combined_stubs_by_layer, pcb_data, config)
            if not valid:
                if verbose:
                    print(f"  Multi-point swap rejected: {net_name} -> {dest_layer}: {reason}")
                ok = False
                break
        if not ok:
            continue
        # Apply all of the net's swaps, then via-fit the new pad vias
        # COLLECTIVELY (they were validated independently and against the
        # pre-swap board, so two new same-net pad vias were never checked
        # against each other — same funnel as the #299 swap-pair audit).
        net_vias, net_mods = [], []
        net_segments = [] if all_swap_segments is not None else None
        for stub in to_move:
            vias, mods = apply_stub_layer_switch(
                pcb_data, stub, dest_layer, config, debug=False,
                new_segments_out=net_segments)
            net_vias.extend(vias)
            net_mods.extend(mods)
        if net_vias and not _swap_vias_fit_or_shrink(pcb_data, net_vias, config):
            revert_stub_layer_switch(pcb_data, net_mods, net_vias)
            if verbose:
                print(f"  Multi-point swap REJECTED (pad vias do not fit): "
                      f"{net_name} -> {dest_layer}")
            continue
        all_swap_vias.extend(net_vias)
        all_segment_modifications.extend(net_mods)
        if all_swap_segments is not None and net_segments:
            all_swap_segments.extend(net_segments)
        print(f"  Multi-point collapse: {net_name} -> {dest_layer} "
              f"({len(to_move)} stub(s) moved)")
        return len(to_move)

    return -1


def _assign_multipoint_net_per_cluster(
    pcb_data: PCBData,
    config: GridRouteConfig,
    net_name: str,
    net_id: int,
    endpoints: List[Tuple],
    can_swap_to_top_layer: bool,
    combined_stubs_by_layer: Dict,
    all_segment_modifications: List,
    all_swap_vias: List,
    all_swap_segments: Optional[List],
    connected_pads: set,
    verbose: bool = False
) -> int:
    """Per-cluster layer assignment fallback for a multi-point net (issue #265).

    Runs only after _collapse_multipoint_net_to_common_layer returns -1 (no
    single layer serves every endpoint). Instead of forcing one common layer,
    partition the endpoints onto the FEWEST distinct layers (a greedy set
    cover), so the incremental multi-point router needs as few layer-change
    vias as possible, then relayer only the stubs whose assigned layer differs
    from their current one — each through apply_stub_layer_switch and the same
    validators the common-layer path uses. A stub whose validated switch fails
    is left on its current layer (its cluster just stays split; never forced).

    Returns: number of stubs moved (> 0 = applied), 0 = a valid multi-layer
    assignment needs no moves (net naturally spans layers), -1 = nothing done
    (no moves were feasible/validated, board unchanged).
    """
    entries = _classify_multipoint_endpoints(
        pcb_data, config, net_id, endpoints, connected_pads)
    if entries is None:
        return -1
    n = len(entries)
    if n == 0:
        return -1

    def _placement(entry, L):
        """'free' (already there / no move), 'move' (needs validated switch),
        or None (endpoint cannot live on L)."""
        if entry['ok'] is None or L in entry['ok']:
            return 'free'
        if entry['stub'] is not None:
            if L == 'F.Cu' and not can_swap_to_top_layer:
                return None
            return 'move'
        return None

    # --- Greedy set cover: pick the fewest layers that cover every endpoint.
    # At each step take the layer feasible for the most still-uncovered
    # endpoints; deterministic tie-break = lowest layer index (config order).
    uncovered = set(range(n))
    chosen: List[str] = []
    while uncovered:
        best_L, best_count = None, 0
        for L in config.routable_layers():
            cnt = sum(1 for i in uncovered if _placement(entries[i], L) is not None)
            if cnt > best_count:
                best_count, best_L = cnt, L
        if best_L is None or best_count == 0:
            # Some endpoint is feasible on no ROUTABLE layer: a bare pad
            # pinned to a forbidden layer (a --layers subset run). It needs
            # a via whatever is chosen, so leave the net as it is.
            return -1
        chosen.append(best_L)
        uncovered = {i for i in uncovered if _placement(entries[i], best_L) is None}

    if len(chosen) <= 1:
        # A single layer covered everything -- the common-layer path already
        # tried (and failed) this; nothing new to attempt here.
        return -1

    chosen_by_index = [L for L in config.layers if L in chosen]

    # --- Assignment: keep every endpoint on a chosen layer it already lives on
    # (prefer its current layer), moving a stub only when none of the chosen
    # layers is free for it. Immovable endpoints forced a layer into `chosen`,
    # so they always land 'free'.
    assign: List[Optional[str]] = [None] * n
    for i, e in enumerate(entries):
        if e['cur'] in chosen and _placement(e, e['cur']) == 'free':
            assign[i] = e['cur']
    for i, e in enumerate(entries):
        if assign[i] is not None:
            continue
        free_here = [L for L in chosen_by_index if _placement(e, L) == 'free']
        if free_here:
            assign[i] = free_here[0]
        else:
            move_here = [L for L in chosen_by_index if _placement(e, L) == 'move']
            # move_here is non-empty: set cover guarantees e is coverable by a
            # chosen layer, and it wasn't free on any of them.
            assign[i] = move_here[0]

    # --- Spatial sanity guard: don't scatter a spatially tight pair across
    # layers when a single chosen layer is FREE for both. Only co-locates onto
    # a shared free-in-`chosen` layer (never introduces a move or a new layer),
    # so it is safe and deterministic. Single pass over sorted pairs.
    coords = [(endpoints[i][3], endpoints[i][4]) for i in range(n)]
    dists = []
    for i in range(n):
        for j in range(i + 1, n):
            dx = coords[i][0] - coords[j][0]
            dy = coords[i][1] - coords[j][1]
            dists.append((dx * dx + dy * dy) ** 0.5)
    if dists:
        srt = sorted(dists)
        median = srt[len(srt) // 2]
        thresh = 2.0 * median
        for i in range(n):
            for j in range(i + 1, n):
                if assign[i] == assign[j]:
                    continue
                dx = coords[i][0] - coords[j][0]
                dy = coords[i][1] - coords[j][1]
                if (dx * dx + dy * dy) ** 0.5 > thresh:
                    continue
                shared = [L for L in chosen_by_index
                          if _placement(entries[i], L) == 'free'
                          and _placement(entries[j], L) == 'free']
                if shared:
                    assign[i] = assign[j] = shared[0]

    # --- Collect the stubs that actually need to move (assigned != current).
    to_move = []  # (stub, dest_layer)
    for i, e in enumerate(entries):
        if e['stub'] is not None and assign[i] != e['cur']:
            to_move.append((e['stub'], assign[i]))

    if not to_move:
        # A valid multi-layer split needs no swaps -- the net naturally spans
        # `chosen` layers. Nothing to change; report as handled.
        if verbose:
            print(f"  Multi-point per-cluster: {net_name} spans "
                  f"{len(chosen)} layer(s) natively -- no swap needed")
        return 0

    # Apply each validated move; skip (leave on current layer) any that fail
    # validation. Then via-fit the accumulated new pad vias COLLECTIVELY (two
    # same-net pad vias were each validated against the pre-move board, never
    # against each other -- same funnel as the common-layer path / #299).
    net_vias, net_mods = [], []
    net_segments = [] if all_swap_segments is not None else None
    moved = 0
    for stub, dest_layer in to_move:
        valid, reason = validate_single_swap(
            stub, dest_layer, combined_stubs_by_layer, pcb_data, config)
        if not valid:
            if verbose:
                print(f"  Per-cluster swap rejected: {net_name} -> {dest_layer}: {reason}")
            continue
        vias, mods = apply_stub_layer_switch(
            pcb_data, stub, dest_layer, config, debug=False,
            new_segments_out=net_segments)
        net_vias.extend(vias)
        net_mods.extend(mods)
        moved += 1

    if moved == 0:
        return -1

    if net_vias and not _swap_vias_fit_or_shrink(pcb_data, net_vias, config):
        revert_stub_layer_switch(pcb_data, net_mods, net_vias)
        if verbose:
            print(f"  Multi-point per-cluster REJECTED (pad vias do not fit): {net_name}")
        return -1

    all_swap_vias.extend(net_vias)
    all_segment_modifications.extend(net_mods)
    if all_swap_segments is not None and net_segments:
        all_swap_segments.extend(net_segments)
    print(f"  Multi-point per-cluster: {net_name} -> {len(chosen)} layer(s) "
          f"({moved} stub(s) moved)")
    return moved


def apply_single_ended_layer_swaps(
    pcb_data: PCBData,
    config: GridRouteConfig,
    single_ended_net_ids: List[Tuple[str, int]],
    can_swap_to_top_layer: bool,
    all_segment_modifications: List,
    all_swap_vias: List,
    all_stubs_by_layer: Optional[Dict] = None,
    verbose: bool = False,
    all_swap_segments: Optional[List] = None
) -> int:
    """
    Apply upfront layer swap optimization for single-ended nets.

    Args:
        pcb_data: PCB data structure (modified in place)
        config: Routing configuration
        single_ended_net_ids: List of (net_name, net_id) tuples to route
        can_swap_to_top_layer: Whether stubs can be swapped to F.Cu
        all_segment_modifications: List to append layer modifications (modified in place)
        all_swap_vias: List to append vias from swapping (modified in place)
        all_stubs_by_layer: Optional dict from diff pair layer swaps for validation
        verbose: Whether to print verbose output

    Returns:
        total_layer_swaps: Number of layer swaps applied
    """
    # Collect layer info for single-ended nets
    single_net_layer_info = {}  # net_name -> (src_layer, tgt_layer, sources, targets, net_id)
    multipoint_candidates = []  # (net_name, net_id, endpoints) spanning >1 layer (#265)
    for net_name, net_id in single_ended_net_ids:
        # Multi-point nets get the common-layer collapse in PHASE 3 below
        multipoint_pads = get_multipoint_net_pads(pcb_data, net_id, config)
        if multipoint_pads:
            layers_used = {config.layers[ep[2]] for ep in multipoint_pads}
            if len(layers_used) > 1:
                multipoint_candidates.append((net_name, net_id, multipoint_pads))
            continue
        sources, targets, error = get_net_endpoints(pcb_data, net_id, config)
        if error or not sources or not targets:
            continue
        # "Needs a via" is a question about the terminal SETS, not about their
        # first elements. get_net_endpoints returns EVERY terminal -- pads, and
        # (since via terminals) each layer an existing via already reaches -- so
        # a net whose two ends both reach some common layer needs no via and
        # wants no upfront swap.
        #
        # Comparing sources[0] to targets[0] asked whichever question the list
        # order happened to encode. Measured on the #534 escape-via board: with
        # F.Cu/B.Cu appended to config.layers as forbidden obstacles, sources[0]
        # was the F.Cu PAD while targets[0] was an In1.Cu VIA terminal, so the
        # net was declared to need a via -- though the two sets were IDENTICAL
        # ({F.Cu, B.Cu, In1.Cu, In2.Cu}) and both escape vias already reached
        # every routing layer. The swap then moved the source stub off F.Cu and
        # minted a via IN the pad, orphaning the designer's own escape via,
        # which the #622 stub-debris trim then correctly collected as dangling.
        # The other end was untouched purely because targets[0] sorted to a via
        # terminal rather than a pad.
        # ROUTABLE layers only. Full-stack mode appends the board's unrequested
        # copper layers with FORBIDDEN cost (-1) so their copper blocks vias;
        # terminals land on those too, and a shared FORBIDDEN layer is not a
        # place the two ends can meet -- counting it would skip the swap for a
        # net that genuinely needs one.
        _costs = getattr(config, 'layer_costs', None) or []

        def _routable(idx):
            return idx >= len(_costs) or _costs[idx] >= 0

        src_layers = {config.layers[e[2]] for e in sources if _routable(e[2])}
        tgt_layers = {config.layers[e[2]] for e in targets if _routable(e[2])}
        if src_layers & tgt_layers:
            continue
        src_layer = config.layers[sources[0][2]]
        tgt_layer = config.layers[targets[0][2]]
        single_net_layer_info[net_name] = (src_layer, tgt_layer, sources, targets, net_id)

    if not single_net_layer_info and not multipoint_candidates:
        return 0

    if single_net_layer_info:
        print(f"\nAnalyzing layer swaps for {len(single_net_layer_info)} single-ended net(s) needing via...")

    # Pre-collect single-ended stubs by layer
    single_stubs_by_layer = collect_single_ended_stubs_by_layer(pcb_data, single_net_layer_info, config)

    # Combine with diff pair stubs if they exist
    if all_stubs_by_layer:
        combined_stubs_by_layer = {layer: list(stubs) for layer, stubs in all_stubs_by_layer.items()}
    else:
        combined_stubs_by_layer = {}
    for layer, stubs in single_stubs_by_layer.items():
        combined_stubs_by_layer.setdefault(layer, []).extend(stubs)

    applied_single_swaps = set()
    swap_pair_count = 0
    solo_switch_count = 0
    total_layer_swaps = 0

    # Don't relayer a stub that is already committed pad-to-pad copper (would move
    # routed copper and sever it -- fpga_sdram /CLK+ after the coupled pass). Memoize
    # each net's already-connected pad locations across its source/target stubs.
    _conn_memo = {}

    def _conn_pads(nid):
        if nid not in _conn_memo:
            _conn_memo[nid] = _net_connected_pad_locs(pcb_data, nid, STUB_POSITION_TOLERANCE)
        return _conn_memo[nid]

    # PHASE 1: Try swap pairs first
    # For swap pairs (Net1: src=A,tgt=B and Net2: src=B,tgt=A), we can:
    # Option 1: Both move to layer B (Net1 src A→B, Net2 tgt A→B)
    # Option 2: Both move to layer A (Net1 tgt B→A, Net2 src B→A)
    for net1_name, (src1, tgt1, sources1, targets1, net1_id) in single_net_layer_info.items():
        if net1_name in applied_single_swaps:
            continue
        for net2_name, (src2, tgt2, sources2, targets2, net2_id) in single_net_layer_info.items():
            if net2_name in applied_single_swaps or net1_name == net2_name:
                continue
            # Check if they can help each other: src1==tgt2 and tgt1==src2
            if src1 == tgt2 and tgt1 == src2:
                # Get stubs for both source AND target endpoints
                src1_stub = get_stub_info(pcb_data, net1_id, sources1[0][3], sources1[0][4], src1)
                tgt1_stub = get_stub_info(pcb_data, net1_id, targets1[0][3], targets1[0][4], tgt1)
                src2_stub = get_stub_info(pcb_data, net2_id, sources2[0][3], sources2[0][4], src2)
                tgt2_stub = get_stub_info(pcb_data, net2_id, targets2[0][3], targets2[0][4], tgt2)
                # Don't relayer an already-routed stub (its pad already connects to
                # another pad -- committed copper).
                cp1, cp2 = _conn_pads(net1_id), _conn_pads(net2_id)
                src1_stub = src1_stub if _stub_free_end_is_open(pcb_data, src1_stub, STUB_POSITION_TOLERANCE, cp1) else None
                tgt1_stub = tgt1_stub if _stub_free_end_is_open(pcb_data, tgt1_stub, STUB_POSITION_TOLERANCE, cp1) else None
                src2_stub = src2_stub if _stub_free_end_is_open(pcb_data, src2_stub, STUB_POSITION_TOLERANCE, cp2) else None
                tgt2_stub = tgt2_stub if _stub_free_end_is_open(pcb_data, tgt2_stub, STUB_POSITION_TOLERANCE, cp2) else None

                # Try different combinations to find one that works
                # Each net needs to end up with both endpoints on same layer
                swap_options = []
                if src1_stub and src2_stub:
                    # Option A: Net1 src→tgt1, Net2 src→tgt2 (both go to their tgt layers)
                    swap_options.append(('src', 'src', src1_stub, tgt1, src2_stub, tgt2))
                if tgt1_stub and tgt2_stub:
                    # Option B: Net1 tgt→src1, Net2 tgt→src2 (both go to their src layers)
                    swap_options.append(('tgt', 'tgt', tgt1_stub, src1, tgt2_stub, src2))
                if src1_stub and tgt2_stub:
                    # Option C: Net1 src→tgt1, Net2 tgt→src2
                    swap_options.append(('src', 'tgt', src1_stub, tgt1, tgt2_stub, src2))
                if tgt1_stub and src2_stub:
                    # Option D: Net1 tgt→src1, Net2 src→tgt2
                    swap_options.append(('tgt', 'src', tgt1_stub, src1, src2_stub, tgt2))

                for opt_name1, opt_name2, stub1, dest1, stub2, dest2 in swap_options:
                    valid1, reason1 = validate_single_swap(
                        stub1, dest1, combined_stubs_by_layer, pcb_data, config,
                        swap_partner_name=net2_name, swap_partner_net_ids={net2_id}
                    )
                    valid2, reason2 = validate_single_swap(
                        stub2, dest2, combined_stubs_by_layer, pcb_data, config,
                        swap_partner_name=net1_name, swap_partner_net_ids={net1_id}
                    )
                    if valid1 and valid2:
                        # Apply both swaps
                        vias1, mods1 = apply_stub_layer_switch(pcb_data, stub1, dest1, config, debug=False)
                        vias2, mods2 = apply_stub_layer_switch(pcb_data, stub2, dest2, config, debug=False)
                        # #299 audit: each net's validation excludes its swap
                        # partner and runs before the partner's via exists, so
                        # the two new pad vias were never checked against EACH
                        # OTHER (adjacent connector pins collide).
                        if not _swap_vias_fit_or_shrink(pcb_data, vias1 + vias2, config):
                            revert_stub_layer_switch(pcb_data, mods1 + mods2, vias1 + vias2)
                            print(f"    Swap pair skipped for {net1_name} <-> {net2_name}: pad vias overlap")
                            continue  # try the next swap option
                        all_swap_vias.extend(vias1 + vias2)
                        all_segment_modifications.extend(mods1 + mods2)
                        applied_single_swaps.add(net1_name)
                        applied_single_swaps.add(net2_name)
                        swap_pair_count += 1
                        total_layer_swaps += 2
                        print(f"  Swap pair ({opt_name1}/{opt_name2}): {net1_name} <-> {net2_name}")
                        break
                else:
                    continue  # No valid option found, try next partner
                break  # Found a valid option, exit inner loop

    # PHASE 2: Try remaining solo switches (swap pair candidates that failed):
    # source -> target layer first, target -> source layer as fallback
    for net_name, (src_layer, tgt_layer, sources, targets, net_id) in single_net_layer_info.items():
        if net_name in applied_single_swaps:
            continue
        for end, here, there, ends in (('source', src_layer, tgt_layer, sources),
                                       ('target', tgt_layer, src_layer, targets)):
            stub = get_stub_info(pcb_data, net_id, ends[0][3], ends[0][4], here)
            # Check can_swap_to_top_layer restriction. Don't relayer an already-routed
            # stub whose free end lands on other copper (would move committed copper).
            if (not stub or not _stub_free_end_is_open(pcb_data, stub, STUB_POSITION_TOLERANCE, _conn_pads(net_id))
                    or (there == 'F.Cu' and not can_swap_to_top_layer)
                    or not validate_single_swap(stub, there, combined_stubs_by_layer, pcb_data, config)[0]):
                continue
            vias, mods = apply_stub_layer_switch(pcb_data, stub, there, config, debug=False,
                                                 new_segments_out=all_swap_segments)
            # via-fit funnel at EVERY apply_stub_layer_switch site (#315):
            # validate_single_swap checks stub geometry only, so this solo
            # path shipped a swap via whose DRILL overlapped the same net's
            # plane via by 27um (cparti SPIm_SCK/MOSI, #340). Reject-and-
            # revert keeps the net on its original layer -- honest.
            if vias and not _swap_vias_fit_or_shrink(pcb_data, vias, config):
                revert_stub_layer_switch(pcb_data, mods, vias)
                if verbose:
                    print(f"  Solo {end} switch REJECTED (via does not fit): {net_name}")
                continue
            all_swap_vias.extend(vias)
            all_segment_modifications.extend(mods)
            applied_single_swaps.add(net_name)
            solo_switch_count += 1
            total_layer_swaps += 1
            print(f"  Solo {end} switch: {net_name} ({here}->{there})")
            break
        else:
            if verbose:
                print(f"  No swap found: {net_name} ({src_layer}->{tgt_layer}) - will need via")

    # PHASE 3 (#265): multi-point nets whose endpoints span several layers.
    # Runs AFTER the two-point phases so validation (which reads live
    # pcb_data copper) sees their moves as committed; conservative
    # common-layer collapse only — see _collapse_multipoint_net_to_common_layer.
    multipoint_collapse_count = 0
    multipoint_cluster_count = 0
    multipoint_unswapped = []
    if multipoint_candidates:
        print(f"\nAnalyzing layer swaps for {len(multipoint_candidates)} multi-point net(s) spanning layers...")
    for net_name, net_id, endpoints in multipoint_candidates:
        moved = _collapse_multipoint_net_to_common_layer(
            pcb_data, config, net_name, net_id, endpoints,
            can_swap_to_top_layer, combined_stubs_by_layer,
            all_segment_modifications, all_swap_vias, all_swap_segments,
            _conn_pads(net_id), verbose=verbose)
        if moved > 0:
            multipoint_collapse_count += 1
            total_layer_swaps += moved
        elif moved < 0:
            # No single common layer: fall back to a per-cluster assignment that
            # minimises the number of distinct layers (issue #265 follow-up).
            cluster_moved = _assign_multipoint_net_per_cluster(
                pcb_data, config, net_name, net_id, endpoints,
                can_swap_to_top_layer, combined_stubs_by_layer,
                all_segment_modifications, all_swap_vias, all_swap_segments,
                _conn_pads(net_id), verbose=verbose)
            if cluster_moved > 0:
                multipoint_cluster_count += 1
                total_layer_swaps += cluster_moved
            elif cluster_moved < 0:
                multipoint_unswapped.append(net_name)
            # cluster_moved == 0: net natively spans >1 layer, no swap needed
        # moved == 0: some layer already satisfies every endpoint - no swap needed

    if multipoint_unswapped:
        print(f"  No common layer found for {len(multipoint_unswapped)} multi-point net(s) (left as-is)")
        if verbose:
            for name in multipoint_unswapped:
                print(f"    - {name}")

    if swap_pair_count > 0:
        print(f"Applied {swap_pair_count} single-ended swap pair(s) ({swap_pair_count * 2} nets)")
    if solo_switch_count > 0:
        print(f"Applied {solo_switch_count} single-ended solo switch(es)")
    if multipoint_collapse_count > 0:
        print(f"Applied {multipoint_collapse_count} multi-point common-layer collapse(s)")
    if multipoint_cluster_count > 0:
        print(f"Applied {multipoint_cluster_count} multi-point per-cluster assignment(s)")

    return total_layer_swaps
