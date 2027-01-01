"""
Batch Differential Pair PCB Router using Rust-accelerated A* - Routes differential pairs.

Usage:
    python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds*"

All nets matching the patterns are treated as differential pairs (P/N pairs).
Nets with _P/_N, -P/-N, P/N, or +/- suffixes will be paired and routed together.
Nets only pair within the same suffix convention (e.g. CLK+ pairs with CLK-,
never with an unrelated CLK_N).

Requires the Rust router module. Build it with:
    python3 build_router.py
(never bare `cargo build` -- build_router.py also places the library and
verifies the version; see CLAUDE.md).
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'actor'}

import env_knobs
import sys
import os
from dataclasses import replace

# Run startup checks before other imports
from startup_checks import exit_on_error_if_main
# Stays at module scope, ABOVE the heavy imports, so a missing dep is
# reported before numpy/grid_router blow up with something cryptic. But it
# raises instead of exiting when this module is IMPORTED rather than run,
# so pytest can still collect a suite on a checkout with no built router
# (#457 item 3).
exit_on_error_if_main(__name__)

import time
_RUN_T0 = time.monotonic()  # "Wall time" counts from here, ahead of the heavy imports
import fnmatch
from typing import List, Optional, Tuple, Dict, Set

from kicad_parser import parse_kicad_pcb, PCBData, Pad
from kicad_writer import (
    generate_segment_sexpr, generate_via_sexpr, generate_gr_line_sexpr, generate_gr_text_sexpr,
    swap_segment_nets_at_positions, swap_via_nets_at_positions, swap_pad_nets_in_content,
    modify_segment_layers
)
from output_writer import write_routed_output
from schematic_updater import apply_swaps_to_schematics

# Import from refactored modules
from routing_config import GridRouteConfig, GridCoord, DiffPairNet
import retired_flags
import routing_defaults as defaults
import rules_said
from keep_away import keep_away_entries   # #1146
from routing_utils import pos_key
from connectivity import (
    get_stub_endpoints, find_stub_free_ends, find_connected_groups,
    is_edge_stub, get_net_endpoints, find_connected_segment_positions
)
from net_queries import (
    find_differential_pairs, get_all_unrouted_net_ids, get_chip_pad_positions,
    compute_mps_net_ordering, find_pad_nearest_to_position,
    expand_net_patterns, matches_diff_pair_patterns,
    resolve_gnd_net_id, gnd_candidate_names, filter_routable_nets,
    literal_net_patterns, board_net_names, expand_pair_patterns
)
from impedance import calculate_layer_widths_for_impedance, print_impedance_routing_plan
from pcb_modification import add_route_to_pcb_data, remove_route_from_pcb_data
from obstacle_map import (
    build_base_obstacle_map, add_net_stubs_as_obstacles, add_net_pads_as_obstacles,
    add_net_vias_as_obstacles, add_same_net_via_clearance,
    get_net_bounds,
    add_connector_region_via_blocking, add_diff_pair_own_stubs_as_obstacles,
    draw_exclusion_zones_debug, add_vias_list_as_obstacles, add_segments_list_as_obstacles
)
from obstacle_costs import (
    add_stub_proximity_costs, compute_track_proximity_for_net,
    merge_track_proximity_costs, add_cross_layer_tracks
)
from obstacle_cache import (
    precompute_all_net_obstacles, build_working_obstacle_map, update_net_obstacles_after_routing
)
from diff_pair_routing import route_diff_pair_with_obstacles, get_diff_pair_connector_regions
from blocking_analysis import analyze_frontier_blocking, print_blocking_analysis, filter_rippable_blockers
from rip_up_reroute import rip_up_net, restore_net
from polarity_swap import apply_polarity_swap, get_canonical_net_id
from layer_swap_fallback import try_fallback_layer_swap, add_own_stubs_as_obstacles_for_diff_pair
from layer_swap_optimization import apply_diff_pair_layer_swaps
from routing_context import (
    build_diff_pair_obstacles,
    record_diff_pair_success,
)
from routing_state import RoutingState, create_routing_state
from memory_debug import (
    get_process_memory_mb, format_memory_stats,
    estimate_net_obstacles_cache_mb, estimate_track_proximity_cache_mb,
    estimate_routed_paths_mb, format_obstacle_map_stats
)
from diff_pair_loop import route_diff_pairs
from reroute_loop import run_reroute_loop
from length_matching import run_intra_pair_matching
from net_ordering import order_nets_mps, order_nets_inside_out, separate_nets_by_type
from progress_stages import a_run, upto
from routing_common import (
    setup_bga_exclusion_zones, resolve_net_ids, filter_already_routed,
    run_length_matching, sync_pcb_data_segments, get_common_config_kwargs,
    warn_targets_outside_board
)
import re
from terminal_colors import RED, GREEN, YELLOW, RESET

# Import Rust router (startup_checks ensures it's available and up-to-date)
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from grid_router import GridObstacleMap, GridRouter


#: Set when the --nets patterns resolved to no differential pair at all.
#: Read by main() to exit non-zero: the refusal used to print `Error:` and
#: return (0, 0, 0.0), which main discarded, so the process exited 0 and a
#: chained caller walked past an unrouted board.
_NO_PAIRS_MATCHED = False


def pair_pn_shortfall(pcb_data, pair, config) -> int:
    """#1871: how many items of the pair's SHIPPED copper -- a track or a via
    of either member -- stand below the pair's clearance to the partner's
    copper, priced as check_drc grades the pair: a track against the
    partner's tracks at the #735 track rule (`pair_clearance`, kind
    'track'), a via against the partner's tracks on a shared layer (kind
    'layer') and vias (kind 'stack'), and a track or via against the
    partner's PADS (`pad_pair_clearance`, with the pad's own override).
    The pair's pads against each other are the placement's, not counted.
    0: the pair ships no P/N shortfall."""
    import math
    from diff_pair_routing import _seg_to_seglist_min_edge
    from geometry_utils import point_to_segment_distance, via_on_layer
    from check_drc import pad_copper_layers, segment_pad_gap
    p_id, n_id = pair.p_net_id, pair.n_net_id
    board_cu = list(getattr(getattr(pcb_data, 'board_info', None),
                            'copper_layers', None) or config.layers)
    segs = {nid: [s for s in pcb_data.segments
                  if s.net_id == nid and not getattr(s, 'graphic', False)]
            for nid in (p_id, n_id)}
    vias = {nid: [v for v in pcb_data.vias if v.net_id == nid] for nid in (p_id, n_id)}
    pads = {nid: [(q, pad_copper_layers(q, board_cu))
                  for q in (pcb_data.pads_by_net.get(nid) or [])
                  if getattr(q, 'pad_type', '') != 'np_thru_hole']
            for nid in (p_id, n_id)}
    eps = 1e-6
    count = 0
    for a, b in ((p_id, n_id), (n_id, p_id)):
        for s in segs[a]:
            w = s.width or 0.0
            short = (_seg_to_seglist_min_edge(s.start_x, s.start_y, s.end_x,
                                              s.end_y, w, s.layer, segs[b])
                     < config.pair_clearance(a, b, s.layer, kind='track') - eps)
            if not short:
                for v in vias[b]:
                    if via_on_layer(v, s.layer) and (
                            point_to_segment_distance(v.x, v.y, s.start_x, s.start_y,
                                                      s.end_x, s.end_y)
                            - v.size / 2.0 - w / 2.0
                            < config.pair_clearance(a, b, s.layer) - eps):
                        short = True
                        break
            if not short:
                for q, q_cu in pads[b]:
                    if s.layer in q_cu and (
                            segment_pad_gap(s.start_x, s.start_y, s.end_x, s.end_y, q)
                            - w / 2.0
                            < config.pad_pair_clearance(q, a, s.layer,
                                                        other_type='track') - eps):
                        short = True
                        break
            count += 1 if short else 0
        for v in vias[a]:
            short = False
            for s in segs[b]:
                if via_on_layer(v, s.layer) and (
                        point_to_segment_distance(v.x, v.y, s.start_x, s.start_y,
                                                  s.end_x, s.end_y)
                        - v.size / 2.0 - (s.width or 0.0) / 2.0
                        < config.pair_clearance(a, b, s.layer) - eps):
                    short = True
                    break
            if not short:
                for u in vias[b]:
                    if (math.hypot(v.x - u.x, v.y - u.y) - v.size / 2.0 - u.size / 2.0
                            < config.pair_clearance(a, b, kind='stack') - eps):
                        short = True
                        break
            if not short:
                for q, q_cu in pads[b]:
                    if any(via_on_layer(v, L) for L in q_cu) and (
                            segment_pad_gap(v.x, v.y, v.x, v.y, q) - v.size / 2.0
                            < config.pad_pair_clearance(q, a, other_type='via') - eps):
                        short = True
                        break
            count += 1 if short else 0
    return count


def judge_selfgraze_on_copper(routed_results, pcb_data, config, pairs) -> dict:
    """#1871: decide the self-graze exclusion on the copper that SHIPS.

    The hybrid's self-graze fallback stamps `selfgraze` with the coupled
    middle's P/N count as built, before the #318 neck and the post-route
    cleanup, and `protection_candidates` kept every such pair out of the
    protected nets. A fallback whose shipped copper has no P/N shortfall is a
    routed pair like any other hybrid: its results get `selfgraze_cleared`,
    which `protection_candidates` reads. Returns {pair name: shortfall} for
    the fallback pairs that still ship one (they stay out)."""
    still = {}
    for name, pair in pairs or ():
        results = [(routed_results or {}).get(n) for n in (pair.p_net_id, pair.n_net_id)]
        if not any(r and r.get('selfgraze') for r in results):
            continue
        short = pair_pn_shortfall(pcb_data, pair, config)
        if short:
            still[name] = short
            continue
        for r in results:
            if r:
                r['selfgraze_cleared'] = True
    return still


def unprotected_pair_rows(pairs, protected, routed_results, pair_copper, member_audit,
                          selfgraze_short, routed_names) -> list:
    """#1871: every ROUTED pair the protected-nets record leaves out, with
    why: [{'pair', 'reason', 'pn_shortfall_items'}] -- a self-graze
    fallback that still ships a P/N shortfall, split copper
    (`coupled_protection_pairs`), or a member with no pair-produced result."""
    kept = {n for n, _p in coupled_protection_pairs(pairs, pair_copper, member_audit)}
    rows = []
    for name, pair in pairs or ():
        if name not in routed_names:
            continue
        if pair.p_net_name in protected and pair.n_net_name in protected:
            continue
        if name in selfgraze_short:
            reason = 'self-graze fallback'
        elif name not in kept:
            reason = 'split copper'
        else:
            reason = 'a member has no pair-routed result'
        rows.append({'pair': name, 'reason': reason,
                     'pn_shortfall_items': int(selfgraze_short.get(name, 0))})
    return rows


def protection_candidates(routed_results, pcb_data, pairs=None):
    """{net name -> 'diff-pair'} for every pair member this run really routed.

    `pairs` is the run's [(name, DiffPair)] list. With it, protection is decided
    PER PAIR: BOTH members must be admitted, so half a pair is never protected
    on its own. It does NOT require the pair to end terminal to terminal -- a
    partially routed pair still laid coupled copper, and that is precisely what
    a later step cannot reproduce (see the loop below for the cparti_fpga
    measurement). Without `pairs` the decision stays per-net (the
    pre-#521-pair-check behaviour, kept so a caller that has no pair list -- and
    #906's own gate -- is unchanged).

    #521 protects coupled-pair copper because a later chain step cannot
    reproduce it -- P/N geometry, gap, polarity. #906 is which results count.

    `is_diff_pair` OR `hybrid_escape`. The DIRECT HYBRID escape returns a
    five-key dict that deliberately carries no `is_diff_pair`, because that key
    means "a COUPLED constructor committed this" and `diff_pair_custody` reads
    it to decide whether a 'partial' pair kept a coupled trunk -- stamping it on
    the hybrid would move that verdict. But the hybrid IS a routed pair: a
    coupled middle plus point-to-point terminal legs, admitted only when both
    members connect terminal to terminal, and its geometry is exactly the
    invariant #521 exists to protect. Reading the key here instead of stamping
    it there keeps custody's meaning intact.

    THREE entry points feed that bare dict back, not one: the first-pass last
    resort, the reroute casualty, and `_maybe_swap_to_hybrid`, which RETURNS it
    in place of a route that already succeeded COUPLED -- so a pair routed
    coupled could lose its stamp to the #215 swap and go unprotected as well.

    `hybrid_escape` has exactly one producer and it is never built for a
    failure (every rejecting path returns None), so the `failed` test below
    keeps its meaning and no single-ended fallback can enter here.

    THAT IS NOT ENOUGH, and saying only that was this fix's first cut. The
    hybrid has one accepted-COMPROMISE path as well: the self-graze fallback,
    which keeps the least-bad candidate when no layer couples cleanly and
    therefore ships P/N copper BELOW clearance. It is not a rejection, so no
    `failed` key appears -- and protecting it would make the very chain step
    whose job is to fix those violations skip the pair. It carries `selfgraze`
    and is excluded here.

    Measured (run 25, /D_P /D_N): no "Protected nets ... recorded" line at all,
    then the next lap registered 2 unprotected pre-existing nets as rip
    candidates and smoothing collapsed 16 spans / 10 nets including the pair.
    After a hand `persist_protected_nets` call: 14 spans / 8 nets, pair intact.
    """
    def _admitted(_nid):
        _res = (routed_results or {}).get(_nid)
        # #1871: a self-graze fallback whose SHIPPED copper has no P/N
        # shortfall left is admitted (`judge_selfgraze_on_copper`)
        if (not _res or _res.get('failed')
                or (_res.get('selfgraze') and not _res.get('selfgraze_cleared'))):
            return False
        return bool(_res.get('is_diff_pair') or _res.get('hybrid_escape'))

    def _name(_nid):
        _net = (pcb_data.nets or {}).get(_nid)
        return _net.name if _net and _net.name else None

    if pairs is None:
        out = {}
        for _nid in (routed_results or {}):
            if _admitted(_nid) and _name(_nid):
                out[_name(_nid)] = 'diff-pair'
        return out

    # PER PAIR, and BOTH members must carry pair-produced copper. Protection is
    # for copper a later step cannot reproduce -- a coupled P/N geometry. Half a
    # pair is not that: if one member failed or self-grazed, the survivor's
    # copper is ordinary single-ended routing the next step can redo, and
    # freezing it only takes a rip candidate away from whatever still has to get
    # through. This function used to decide per NET off each member's own result
    # dict, so a survivor was protected on its own, and the `is_diff_pair` path
    # never looked at the partner at all.
    #
    # WHAT THIS DELIBERATELY DOES *NOT* REQUIRE: that the pair ends terminal to
    # terminal. A PARTIALLY routed pair still laid coupled copper, and coupled
    # copper is exactly what a later step cannot redo. An earlier cut of this
    # function added `_member_connected` on both members and that was wrong --
    # it cannot tell a pair that failed from one that handed a leg off BY
    # DESIGN. Measured on cparti_fpga, whose /USB/USB_D+ /USB/USB_D- is a
    # 3-terminal multi-point pair:
    #
    #     DIRECT HYBRID: coupled middle on F.Cu + 14 leg seg(s)
    #     Leg 1 via hybrid (coupled middle + single-ended escapes)
    #       electrically short (< 3.0mm coupled) - deferring leg to single-ended
    #
    # The coupled middle is real and on the board; only the short leg was
    # deferred, which is the engine working as intended (the manifest's very
    # next step routes those two nets single-ended). `_member_connected`
    # reported "not connected", both members lost protection, and the chain's
    # later rip-up passes were free to tear out the coupled middle.
    #
    # The failed-partner case that motivated the per-pair rule is already
    # handled above: `_admitted` is False for a member whose result is missing,
    # `failed` or `selfgraze`, so such a pair never reaches this loop.
    out = {}
    for _pn, _pair in pairs:
        p_id, n_id = _pair.p_net_id, _pair.n_net_id
        if not (_admitted(p_id) and _admitted(n_id)):
            continue
        for _nid in (p_id, n_id):
            if _name(_nid):
                out[_name(_nid)] = 'diff-pair'
    return out


def coupled_protection_pairs(pairs, pair_copper, member_audit=None):
    """#1303: the pairs #521 may protect -- every pair of the run except one
    whose shipped copper `diff_pair_custody.measure_pair_copper` found SPLIT.
    `coupled` and `alongside` both need one pitch AND
    `diff_pair_custody.COUPLED_SHARE_FLOOR` of the pair's length (#1429), so a
    pair coupled or alongside over a sliver only is not protected.
    Split copper is two single-ended routes, which a later step can redo, so
    freezing it only takes rip room away; imx6ulz DQS0 (P on In2.Cu, N on
    B.Cu) was recorded protected before #1303.

    #1361: not coupled at the routed gap is not split. A pair whose members
    still run ALONGSIDE each other (`alongside`: one pitch within
    `diff_pair_custody.ALONGSIDE_GAP_MM`) and end terminal to terminal
    (`member_audit`, `audit_pair_members`) keeps its protection: that copper
    is what a later single-ended step cannot lay again. On ulx3s the #444
    seam re-ask routes GPDI straight from the AC caps to the HDMI pins, P
    and N 0.8 mm apart, skew 0.17-0.40 mm; reported uncoupled, it went
    unprotected, and the chain's next steps ripped GPDI_D1 and laid P on
    In2.Cu beside N on F.Cu (0 mm alongside, skew 0.89 mm). A pair with a
    member left open is not rescued (#1107): it would wall in the copper
    that has to finish it."""
    def _protectable(name):
        rec = (pair_copper or {}).get(name)
        if rec is None or rec.get('coupled'):
            return True
        aud = (member_audit or {}).get(name) or {}
        return bool(rec.get('alongside') and aud.get('p') and aud.get('n'))
    return [(name, pair) for name, pair in pairs if _protectable(name)]


def diff_cleanup_scope(pairs, routed_results, single_ended_nets, member_connected):
    """The net ids route_diff's post-route cleanup (dead-end sweep and the rest)
    may touch: the members of every pair routed in this run, except copper a
    later single-ended pass still needs. A pair whose copper is single-ended
    FALLBACK copper, or a multipoint pair whose far terminals were PEELED for
    the single-ended follow-up (`single_ended_nets`, the run's
    state.diff_pair_single_ended_nets), is swept only when BOTH members ended
    fully connected (`member_connected(net_id)`) -- a 'partial' member's
    remaining stubs are load-bearing for the downstream pass, exactly like a
    deferred pair's. h616_lpddr4's /DRAM/SCK (U1, two U2 ball pairs, R4, C7):
    its coupled U1->R4 leg ends on R4's B.Cu pads through the stub-swap vias
    the writer adds later, so at the sweep it dangled, all 30 of its segments
    were trimmed, and the pair went to route.py bare."""
    scope = set()
    for _pn, pair in pairs:
        rr_p = routed_results.get(pair.p_net_id)
        rr_n = routed_results.get(pair.n_net_id)
        if rr_p is None or rr_n is None:
            continue
        if (rr_p.get('se_member_fallback') or rr_n.get('se_member_fallback')
                or pair.p_net_id in single_ended_nets
                or pair.n_net_id in single_ended_nets):
            if not (member_connected(pair.p_net_id) and member_connected(pair.n_net_id)):
                continue
        scope.add(pair.p_net_id)
        scope.add(pair.n_net_id)
    return scope


def coupled_pair_floors(pcb_data, input_file, pairs, routable_layers,
                        net_clearances=None, run_clearance=None):
    """The pairs a rule that binds P against its own N grades them at.

    KiCad lets a pair couple tighter than the clearance everything else keeps
    in three ways:

    * a .kicad_dru coupled-pair rule, `AB.isCoupledDiffPair() && ...` with a
      clearance constraint (#1293);
    * the net class's own diff_pair_gap when it is below the class
      clearance -- KiCad's implicit "netclass '<class>' (diff pair)" rule
      (design_rules.pair_gap_clearance, #1542);
    * a .kicad_dru clearance rule scoped by net class or item type that binds
      the two nets, `A.NetClass == 'CSI' && B.NetClass == 'CSI'` (#1491),
      which REPLACES the class value for them (#1526);
    * the tuning profile of the class, whose gap on a layer is the clearance
      between P and N there when it is below the class clearance (#1936).

    Where such a rule is the one KiCad grades P against N at (design_rules
    resolves it: the last matching rule, so a later layer or class rule still
    wins), its value is the pair's P<->N clearance, and #441 / #530 / #1145
    must not raise the gap past it.

    Returns ({p_net_id: (gap floor mm, rule names, 'coupled-pair rule' or
    'scoped rule', the issue tag the log line carries)}, {frozenset({P, N}):
    pair_clearance map}). A pair has a gap floor only when such a rule
    governs its tracks on EVERY layer it may route on (one gap per pair). The
    map holds the layers it governs, per pair_clearance kind: 'track' (track
    vs track), 'layer' (track vs track or via), 'pad' (track vs pad), 'stack'
    (via vs via, every copper layer). Both are empty when the board has no
    such rule. A pair of a tuning profile has no floor for all its layers: it
    is built layer by layer (`pair_geometry`), and the map holds, for each
    layer the profile gives it a gap on, what KiCad grades it at there.

    ``net_clearances`` (the run's class map, capped by --clearance-ceiling)
    and ``run_clearance`` (its Default class, which the writeback lowers the
    board's to, never raises) are the class clearances the output project
    will carry. The #1542 rule is judged on them: a pair whose class the run
    clamps to its gap or below is graded at that clearance, so it takes the
    #441 / #530 path."""
    path = input_file or getattr(pcb_data, 'source_path', '') or ''
    stem = os.path.splitext(path)[0] if path else ''
    if not stem or not (os.path.isfile(stem + '.kicad_dru')
                        or os.path.isfile(stem + '.kicad_pro')):
        return {}, {}
    from design_rules import DesignRules
    from kicad_dru import is_scoped_clearance_rule
    from fab_tiers import rule_fab_floors
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or routable_layers)
    try:
        # #1630: a rule binding P against N floors at the board minimum, not
        # at the Default class #1262 floors the clearance base at.
        dr = DesignRules.from_project(pcb_data, path, copper_layers=copper,
                                      fab_floor=rule_fab_floors(len(copper) or 2))
    except Exception as e:                                      # noqa: BLE001
        print(f"  (#1293: design rules not read: {e})")
        return {}, {}
    scoped = frozenset(r.name for r in dr.rules if is_scoped_clearance_rule(r))
    if not (dr.has_coupled_rules() or dr.has_pair_gap_classes() or scoped
            or dr.class_profiles):
        return {}, {}
    # The engine's default stack names inner layers a 2-layer board lacks;
    # a layer with no copper cannot carry the pair.
    routable_layers = [l for l in routable_layers if l in copper]

    def written_class_clearance(nid):
        v = (net_clearances or {}).get(nid)
        if v is not None:
            return v
        v = dr.class_value(nid, 'clearance')
        if run_clearance and (v is None or run_clearance < v):
            v = run_clearance
        return v

    floors, cmap = {}, {}
    for pair in pairs:
        p, n = pair.p_net_id, pair.n_net_id
        # #1542's rule as the output project will carry it: gone where the run
        # clamps the class clearance to the gap or below
        implicit = dr.pair_gap_clearance(dr.item_for_net(p), dr.item_for_net(n))
        wc = [v for v in (written_class_clearance(x) for x in (p, n)) if v is not None]
        dropped = (implicit[1] if implicit is not None and wc
                   and implicit[0] >= max(wc) - 1e-9 else None)

        # the layers a tuning profile gives the pair a gap on
        profiled = {l for l in (copper if dr.class_profiles else ()) if dr.profile_geometry(
            dr.item_for_net(p, 'track', l, diff_pair=pair.base_name), l)[2]}

        def gov(types, layer):
            c = dr.resolve('clearance', dr.item_for_net(p, types[0], layer),
                           dr.item_for_net(n, types[1], layer), layer)
            if c.min is not None and layer in profiled and not c.min_rule_coupled:
                # the two are graded at a custom rule's clearance, or at their
                # class's as the run writes it, whatever the run's own (the
                # Default class's) is
                return c if c.min_rule or not wc else replace(c, min=min(c.min, max(wc)))
            if c.min is None or not (c.min_rule_coupled or c.min_rule in scoped):
                return None
            if dropped is not None and c.min_rule == dropped:
                return None
            return c
        track, layer_kind, pad_kind, rules = {}, {}, {}, set()
        for l in copper:
            tt = gov(('track', 'track'), l)
            if tt is None:
                continue
            track[l] = tt.min
            rules.add(tt.min_rule)
            tv, vt = gov(('track', 'via'), l), gov(('via', 'track'), l)
            if tv is not None and vt is not None:
                layer_kind[l] = max(tt.min, tv.min, vt.min)
            tp, pt = gov(('track', 'pad'), l), gov(('pad', 'track'), l)
            if tp is not None and pt is not None:
                pad_kind[l] = max(tp.min, pt.min)
        vv = [gov(('via', 'via'), l) for l in copper]
        stack = (max(c.min for c in vv) if vv and all(c is not None for c in vv)
                 else None)
        if not track:
            continue
        cmap[frozenset((p, n))] = {'track': track, 'layer': layer_kind,
                                   'pad': pad_kind, 'stack': stack}
        if routable_layers and not profiled and all(l in track for l in routable_layers):
            kind, tag = (('scoped rule', '#1526') if rules & scoped else
                         ('coupled-pair rule', '#1542')
                         if implicit is not None and rules <= {implicit[1]}
                         else ('coupled-pair rule', '#1293'))
            g = max(track[l] for l in routable_layers)
            if kind == 'scoped rule':
                # KiCad's coupling check grades the gap itself at the
                # diff_pair_gap minimum -- the board minimum clearance unless
                # a rule sets one -- which an explicit clearance rule does not
                # lower (measured: 0.127 pairs under a 0.2 board minimum, 22
                # diff_pair_gap_out_of_range). A coupled-pair rule lowers the
                # board minimum in the writeback instead
                # (kicad_dru.min_rule_clearance), and the "(diff pair)" rule
                # is floored at it already.
                dg = dr.resolve('diff_pair_gap', dr.item_for_net(p, 'track'),
                                dr.item_for_net(n, 'track')).min
                if dg is not None and dg > g + 1e-9:
                    g = dg
                    rules.add('the diff_pair_gap minimum')
            floors[p] = (g, sorted(rules), kind, tag)
    return floors, cmap


def _write_json_out(json_out: Optional[str], document: Optional[dict]) -> None:
    """Publish ``document`` at ``json_out`` (#1421), route.py's contract.

    All-or-nothing through route_summary.write_summary_file, so a reader never
    sees half a document; a failure is a WARNING with no file, the case every
    --json-out reader already handles.
    """
    if not json_out or document is None:
        return
    try:
        from route_summary import write_summary_file
        write_summary_file(json_out, document)
        print(f"  route summary written to {json_out}")
    except Exception as _e:                                     # noqa: BLE001
        print(f"  WARNING: could not write --json-out {json_out}: "
              f"{type(_e).__name__}: {_e}")


def _nothing_to_do_document(status: str, extra: Optional[dict] = None) -> dict:
    """The --json-out document of a run that legitimately routed nothing.

    Same shape as route.py's _write_summary_min_file: the empty tally, WHY it
    is empty, and the env-knob echo -- so a caller can tell "nothing to do"
    from a crash that wrote no file.
    """
    document = {'successful': 0, 'failed': 0, 'status': status, **(extra or {})}
    try:
        import env_knobs as _ek
        document['env_knobs'] = _ek.active_env_knobs()
    except Exception:                                           # noqa: BLE001
        pass
    return document


def intra_pair_reports_to_record(intra_pair_reports, pair_reports):
    """The intra-pair records a step writes a tolerance for (#1503), which the
    graders then hold the pair to. Not a `skipped` pair, left to the
    AC-coupled pass (its chain is recorded end to end instead, #1799), and
    not a pair too short to couple (#1669): nothing
    matched it and no copper at this step can, so its skew stays measured and
    disclosed, and only a .kicad_dru rule the board declares grades it."""
    too_short = {r['pair'] for r in pair_reports
                 if r.get('failure_reason') == 'electrically-short'}
    return [r for r in intra_pair_reports
            if r['status'] != 'skipped' and r.get('tolerance_mm') is not None
            and not (r['status'] == 'not-matchable' and r['pair'] in too_short)]


def resolve_intra_pair_tolerances(diff_pair_ids, config, pcb_data, input_file,
                                  override=None):
    """#1503: `({P net id: tolerance}, {P net id: (source, rule)})` for the
    pairs this run matches P to N, or `(None, {})` when it matches none.

    A pair a .kicad_dru P/N skew rule binds (`kicad_dru.
    intra_pair_rule_tolerances`) is matched to the rule's max whether or not
    the flag is on (source 'dru'); under `diff_pair_intra_match` every other
    pair is matched to `config.length_match_tolerance` ('default'). An
    explicit `override` replaces the number for every matched pair ('cli')."""
    path = input_file or getattr(pcb_data, 'source_path', '') or ''
    rule = {}
    if path and diff_pair_ids:
        try:
            from kicad_dru import intra_pair_rule_tolerances
            from list_nets import net_class_memberships
            nm = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
            member = {nm[i]: c for i, c in net_class_memberships(path, nm).items() if i in nm}
            by_name = intra_pair_rule_tolerances(
                path, [(p.p_net_name, p.n_net_name) for _, p in diff_pair_ids],
                member, set(nm.values()))
            rule = {p.p_net_id: by_name[p.p_net_name] for _, p in diff_pair_ids
                    if p.p_net_name in by_name}
        except Exception as exc:                             # noqa: BLE001
            print(f"  (.kicad_dru skew rules not read: {exc})")
    tols, src = {}, {}
    for _name, p in diff_pair_ids:
        if p.p_net_id in rule:
            tols[p.p_net_id] = rule[p.p_net_id][0]
            src[p.p_net_id] = ('dru', rule[p.p_net_id][1])
        elif config.diff_pair_intra_match:
            tols[p.p_net_id] = config.length_match_tolerance
            src[p.p_net_id] = ('default', None)
    if override is not None:
        tols = {k: float(override) for k in tols}
        src = {k: ('cli', r) for k, (_s, r) in src.items()}
    return (tols or None), src


def _pair_patterns(pcb_data, net_names):
    """The patterns a pair search reads NET_NAMES as: a name that IS a board
    net handed on as a literal (net_queries.literal_net_patterns), so it
    selects that net alone (named_net, #1641's brackets); a glob an engine
    caller passes ('DPA_*') stays a glob. The CLI expands its globs before
    the call, so every name it passes is a literal already."""
    return literal_net_patterns(list(net_names), board_net_names(pcb_data))


def _retry_members(pcb_data, net_names):
    """Match the router's selection when a pattern named only one leg or the base."""
    pairs = find_differential_pairs(pcb_data, _pair_patterns(pcb_data, net_names))
    return set(net_names) | {name for p in pairs.values() for name in (p.p_net_name, p.n_net_name)}


@a_run
def batch_route_diff_pairs(input_file: str, output_file: str, net_names: List[str],
                layers: List[str] = None,
                # #1676: no explicit via was asked for (the CLI's omitted
                # --via-size, the GUI's unticked override), so the run's via
                # starts at the board's own .kicad_dru via rules.
                via_from_class: bool = False,
                # #530: cap the auto-read net classes at this clearance (the
                # explicit --clearance-ceiling), but those that ask more than
                # the board's ordinary nets. None = honour the classes.
                clearance_ceiling: Optional[float] = None,
                layer_costs: Optional[List[float]] = None,
                # #498: {layer: mm} per-layer clearance. None (both fronts) ->
                # auto-read the sibling .kicad_dru; explicit dict (tests) wins.
                layer_clearances: Optional[Dict[str, float]] = None,
                # {net_id: mm} track-to-track clearance map (#735); None ->
                # auto-read the sibling .kicad_dru track rules.
                track_clearances: Optional[Dict[int, float]] = None,
                bga_exclusion_zones: Optional[List[Tuple[float, float, float, float]]] = None,
                direction_order: str = None,
                ordering_strategy: str = defaults.DEFAULT_ORDERING_STRATEGY,
                ripup_blocker_select: str = defaults.RIPUP_BLOCKER_SELECT,
                disable_bga_zones: Optional[List[str]] = None,
                track_width: float = defaults.TRACK_WIDTH,
                impedance: Optional[float] = None,
                impedance_declare_only: bool = False,
                coplanar_gap: float = 0.0,
                clearance: float = defaults.CLEARANCE,
                via_size: float = defaults.VIA_SIZE,
                via_drill: float = defaults.VIA_DRILL,
                grid_step: float = defaults.GRID_STEP,
                via_cost: int = defaults.VIA_COST,
                max_iterations: int = defaults.MAX_ITERATIONS,
                max_probe_iterations: int = defaults.MAX_PROBE_ITERATIONS,
                heuristic_weight: float = defaults.HEURISTIC_WEIGHT,
                turn_cost: int = defaults.TURN_COST,
                direction_preference_cost: int = defaults.DIRECTION_PREFERENCE_COST,
                keepout_enabled: bool = False,
                keepout_layer: str = defaults.KEEPOUT_LAYER,
                proximity_heuristic_factor: float = defaults.PROXIMITY_HEURISTIC_FACTOR,
                stub_proximity_radius: float = defaults.STUB_PROXIMITY_RADIUS,
                stub_proximity_cost: float = defaults.STUB_PROXIMITY_COST,
                via_proximity_cost: float = defaults.VIA_PROXIMITY_COST,
                bga_proximity_radius: float = defaults.BGA_PROXIMITY_RADIUS,
                bga_proximity_cost: float = defaults.BGA_PROXIMITY_COST,
                track_proximity_distance: float = defaults.TRACK_PROXIMITY_DISTANCE,
                track_proximity_cost: float = defaults.TRACK_PROXIMITY_COST,
                # #1146: 'AGGRESSOR:VICTIM:GAP' rules (keep_away.py), the
                # same as route.py's. None/[] = off; cost 0 = report only.
                keep_away: Optional[List[str]] = None,
                keep_away_free: float = defaults.KEEP_AWAY_FREE,
                keep_away_cost: float = defaults.KEEP_AWAY_COST,
                diff_pair_gap: float = defaults.DIFF_PAIR_GAP,
                diff_pair_width_from_class: bool = False,
                diff_pair_gap_from_class: bool = False,
                diff_pair_centerline_setback: float = None,
                min_turning_radius: float = defaults.DIFF_PAIR_MIN_TURNING_RADIUS,
                debug_lines: bool = False,
                verbose: bool = False,
                polarity_swap_nets: Optional[List[str]] = None,
                max_rip_up_count: int = defaults.MAX_RIPUP,
                max_setback_angle: float = defaults.DIFF_PAIR_MAX_SETBACK_ANGLE,
                enable_layer_switch: bool = True,
                crossing_layer_check: bool = True,
                can_swap_to_top_layer: bool = False,
                swappable_net_patterns: Optional[List[str]] = None,
                crossing_penalty: float = defaults.CROSSING_PENALTY,
                mps_unroll: bool = True,
                skip_routing: bool = False,
                routing_clearance_margin: float = defaults.ROUTING_CLEARANCE_MARGIN,
                hole_to_hole_clearance: float = defaults.HOLE_TO_HOLE_CLEARANCE,
                board_edge_clearance: float = defaults.BOARD_EDGE_CLEARANCE,
                # #581: > 0 keeps every placed via off same-net SMD pads at
                # this edge-to-edge clearance; None auto-reads the persisted
                # .kicad_pro record; 0 / -1 explicitly off.
                same_net_pad_clearance: Optional[float] = None,
                max_turn_angle: float = defaults.DIFF_PAIR_MAX_TURN_ANGLE,
                gnd_via_enabled: bool = True,
                vertical_attraction_radius: float = defaults.VERTICAL_ATTRACTION_RADIUS,
                vertical_attraction_cost: float = defaults.VERTICAL_ATTRACTION_COST,
                ripped_route_avoidance_radius: float = defaults.RIPPED_ROUTE_AVOIDANCE_RADIUS,
                ripped_route_avoidance_cost: float = defaults.RIPPED_ROUTE_AVOIDANCE_COST,
                length_match_groups: Optional[List[List[str]]] = None,
                length_match_tolerance: float = defaults.LENGTH_MATCH_TOLERANCE,
                meander_amplitude: float = defaults.MEANDER_AMPLITUDE,
                meander_spacing: float = defaults.MEANDER_SPACING,
                time_matching: bool = defaults.TIME_MATCHING,
                time_match_tolerance: float = defaults.TIME_MATCH_TOLERANCE,
                diff_chamfer_extra: float = defaults.DIFF_PAIR_CHAMFER_EXTRA,
                diff_pair_intra_match: bool = False,
                diff_pair_intra_lane=None,
                intra_pair_tolerance: Optional[float] = None,
                ac_couple_match: bool = False,
                debug_memory: bool = False,
                mps_reverse_rounds: bool = False,
                mps_layer_swap: bool = False,
                mps_segment_intersection: bool = False,
                keep_input_copper: bool = False,
                schematic_dir: Optional[str] = None,
                add_teardrops: bool = False,
                # #1399: rip both members of every already-connected pair
                # this call names and re-route them AS pairs (route.py's
                # --force-reroute, whose single-ended engine de-pairs them).
                force_reroute: bool = False,
                # The RAW --nets patterns (route.py's net_name_patterns): the
                # #521 exact-name override of --force-reroute reads a name
                # typed whole from one a glob expanded into, and net_names is
                # already the expansion. None = net_names.
                net_name_patterns: Optional[List[str]] = None,
                return_results: bool = False,
                pcb_data=None,
                # #1842: the step's sub-stack, as route.py's --via-span has
                # it: the pairs route on that contiguous run of copper
                # layers and every via the step lays joins exactly it.
                via_span: Optional[List[str]] = None,
                via_span_type: Optional[str] = None,
                # #1421: write the run's JSON_SUMMARY to this file (route.py's
                # --json-out). The GUI passes nothing: it reads results_data.
                json_out: Optional[str] = None,
                net_clearances: dict = None,
                # Net-name globs to PROTECT for this run (reason 'user', #521):
                # rip machinery skips matches, and they persist to the output
                # .kicad_pro so later steps honor them without the flag.
                cancel_check=None,
                progress_callback=None,
                # --quick LEVEL (route.py's): 2, the seed judge, skips the
                # passes that only polish copper for shipping (the cleanup's
                # graze/cycle passes, the seam re-asks, the plane-fragility
                # field). 1 changes nothing here: a diff-pair step has no
                # recovery tail for route.py's level 1 to skip.
                quick: int = 0) -> Tuple[int, int, float]:
    """
    Route differential pairs using the Rust router.

    All nets provided are treated as differential pairs. Nets with _P/_N, -P/-N, P/N, or +/-
    suffixes will be paired and routed together maintaining constant spacing.

    Args:
        input_file: Path to input KiCad PCB file
        output_file: Path to output KiCad PCB file
        net_names: List of net names to route (all treated as differential pairs)
        layers: List of copper layers to route on
        diff_pair_gap: Gap between P and N traces of differential pairs in mm (default: 0.101)
        diff_pair_centerline_setback: Distance in front of stubs to start centerline (default: 2x P-N spacing)
        min_turning_radius: Minimum turning radius for pose-based routing in mm (default: 0.2)
        impedance_declare_only: with `impedance`, RECORD the target ohms (with
            the gap each pair is built at) as a ``declare_only`` net_impedance
            record and change nothing else: the pairs route exactly as without
            `impedance`, at their own class geometry, and check_impedance reads
            the ohms back off the copper. Never reapplied by a later step (#1630).
        polarity_swap_nets: Glob patterns naming the pairs ALLOWED to resolve a
            P/N mismatch by swapping pad net assignments (#279). None/empty =
            no swaps ever (deny by default - a swap is only harmless when an
            endpoint can compensate); ['*'] = allow all pairs.
        gnd_via_enabled: Add GND vias near diff pair signal vias (default: True)
        diff_chamfer_extra: Chamfer multiplier for diff pair meanders (default: 1.5)
        diff_pair_intra_match: Enable intra-pair P/N length matching (default: False)
        diff_pair_intra_lane: #1869 -- match, record and grade each intra-matched
            pair on its LANE, the copper path between two pads, instead of
            total copper: 'auto' (the two terminals the pair step routes the
            pair between) or a list of 'P_NET=REF.PAD:REF.PAD', the N member's
            pads being its pads on the same two parts unless it is named too
            ('N_NET=REF.PAD:REF.PAD'; #1970, for a pair whose members end on
            different parts). None: total copper, KiCad's measure. Only a
            pair the step intra-matches and no .kicad_dru skew rule binds
            takes a lane (the step says why another does not). A lane naming
            pads its nets lack raises
            ValueError (the CLI prints it and exits 2).
        intra_pair_tolerance: the P/N skew every intra-matched pair is matched
            to, over a .kicad_dru rule's (#1503: the CLI's explicit
            --length-match-tolerance, the GUI's ticked override). None: a pair a
            .kicad_dru P/N skew rule (`within_diff_pairs`, with a max) binds is
            matched to that rule's max -- with or without diff_pair_intra_match
            -- and every other matched pair to `length_match_tolerance`.
        ac_couple_match: End-to-end length-match AC-coupled diff pairs split by series
            DC-blocking caps, matching the concatenated P vs N path (#196) (default: False)
        force_reroute: Strip the copper of every selected pair that is already
            connected and route it again as a coupled pair. Protected pairs
            (#521: routed diff pairs, matched groups) are skipped unless both
            members are named EXACTLY (no glob) in net_names; KiCad-locked
            copper is never stripped; plane (zone-owning) nets are skipped. A
            pair whose re-route lands no copper gets its original back.
        net_name_patterns: The raw patterns net_names was expanded from (the
            exact-name override above reads these); None = net_names.
        return_results: If True, return results data instead of writing to file
        pcb_data: Optional pre-parsed PCBData (if None, loads from input_file)

    Returns:
        If return_results=False: (successful_count, failed_count, total_time)
        If return_results=True: (successful_count, failed_count, total_time, results_data)
    """
    # Diff-pair coupling gap may never sit below `clearance` (#441). KiCad grades a
    # pair's P<->N coupling under the plain copper-clearance rule (P and N are
    # different nets), so a gap tighter than clearance is flagged as a clearance
    # violation on every coupled segment (stm32g474_fc: USB gap 0.1 mm under
    # clearance 0.15 mm -> 9-14 clearance errors). We are NOT allowed to lower the
    # board-wide clearance, so raise the gap to the clearance floor. Done first --
    # before the parity dump, the --impedance width solve, and routing -- so the
    # impedance-derived width is computed at the ACTUAL (floored) gap and stays
    # on target, and every downstream consumer sees a single, consistent gap.
    # A pair a rule binding P against N grades (coupled_pair_floors: #1293,
    # the class "(diff pair)" rule #1542, a class-scoped rule #1526) keeps the
    # gap asked for here, floored at that rule alone (below).
    _requested_gap = diff_pair_gap
    if diff_pair_gap is not None and clearance and diff_pair_gap < clearance:
        print(f"Diff-pair gap {diff_pair_gap}mm is below clearance {clearance}mm; "
              f"raising gap to {clearance}mm (KiCad grades P<->N coupling as clearance).")
        diff_pair_gap = clearance

    # --- #381 D1: parameter-parity probe for the DIFF path, mirroring
    # batch_route's dump so the GUI/plan diff front can be diffed key-by-key
    # against `route_diff.py` on identical inputs (this is what would have caught
    # D1/D2 automatically -- previously only batch_route was instrumented).
    # Default: overwrite the file and RETURN without routing (single-call A/B).
    # CONTINUE mode (KICAD_DUMP_BATCH_KWARGS_CONTINUE=1): APPEND one JSONL line
    # per call and keep routing, so a whole multi-step GUI plan is captured.
    if env_knobs.DUMP_BATCH_KWARGS:
        import json as _json
        _snap = dict(locals())
        for _k in ('input_file', 'output_file', 'net_names', 'pcb_data',
                   'mem_start'):
            _snap.pop(_k, None)
        _dump = {}
        for _k, _v in sorted(_snap.items()):
            if callable(_v) or _k in ('cancel_check',
                                      'progress_callback'):
                continue
            try:
                _json.dumps(_v)
                _dump[_k] = _v
            except (TypeError, ValueError):
                _dump[_k] = repr(_v)
        _dump['net_names'] = net_names
        _dump['_engine'] = 'batch_route_diff_pairs'
        if env_knobs.DUMP_BATCH_KWARGS_CONTINUE:
            with open(env_knobs.DUMP_BATCH_KWARGS, 'a') as _f:
                _f.write(_json.dumps(_dump, sort_keys=True) + '\n')
            # fall through -- route normally
        else:
            with open(env_knobs.DUMP_BATCH_KWARGS, 'w') as _f:
                _json.dump(_dump, _f, indent=1, sort_keys=True)
            if return_results:
                return 0, 0, 0.0, {'results': [], 'segments_to_remove': [],
                                   'vias_to_remove': []}
            return 0, 0, 0.0

    # #1630 declare-only: the ohms are RECORDED and nothing else -- every
    # copper decision below runs as without --impedance (the project's own
    # pair geometry), so the target is held aside until the record is written.
    _declared_impedance = None
    if impedance_declare_only and impedance is not None:
        _declared_impedance, impedance = impedance, None
    elif impedance_declare_only:
        print("WARNING: --impedance-declare-only without --impedance "
              "has no target to record; nothing is declared.")

    # Board-setup copper-to-edge rule (#338): route to at least the sibling
    # .kicad_pro's min_copper_edge_clearance (engine-side, so the GUI and plan
    # replays inherit it; see batch_route).
    if input_file:
        try:
            from fix_kicad_drc_settings import (effective_board_edge_clearance,
                                                edge_clearance_source)
            _eff_edge = effective_board_edge_clearance(input_file, board_edge_clearance)
            if _eff_edge > (board_edge_clearance or 0.0):
                print(f"Board edge clearance {_eff_edge}mm "
                      f"({edge_clearance_source(input_file)})")
                board_edge_clearance = _eff_edge
        except Exception:
            pass

    # Track memory if debug_memory enabled
    mem_start = get_process_memory_mb() if debug_memory else 0.0
    if debug_memory:
        print(format_memory_stats("Initial memory", mem_start))

    # Load or use provided pcb_data
    if pcb_data is None:
        print(f"Loading {input_file}...")
        pcb_data = parse_kicad_pcb(input_file, keepout_layer=keepout_layer)
    else:
        print("Using provided PCB data...")
    # #1279: the board's `sense:<REF>.<PAD>` groups -- protected, or why not.
    from sense_branch import report as _sense_report
    _sense_report(pcb_data)
    from rip_up_reroute import reset_run_ledgers, mark_input_copper
    reset_run_ledgers(pcb_data)
    mark_input_copper(pcb_data)  # #980
    # #1763: and which nets it was handed copper on, for the failure hints
    from routing_diagnostics import note_invocation_input
    note_invocation_input(pcb_data)
    # #962: the input's vias as values, for the ship-time Type VII stamp
    from fab_notes import via_snapshot as _via_snapshot962
    _input_vias962 = _via_snapshot962(pcb_data.vias, pcb_data)  # #1171: + sites
    # #1679: the input's segments, frozen NOW (segments are mutable), for the
    # member fallback's width rows: copper whose key is here is not this run's
    from routing_common import segment_identity as _sid1679
    _input_seg_keys1679 = {_sid1679(_s, pcb_data.nets[_s.net_id].name)
                           for _s in pcb_data.segments
                           if _s.net_id in pcb_data.nets}
    # ...and its vias, for the legs a pair may take in the other order
    # (couple_uncoupled_hybrids): only copper the run was given is mirrored
    from routing_common import via_identity as _vid1055
    _input_via_keys1055 = {_vid1055(_v, pcb_data.nets[_v.net_id].name)
                           for _v in pcb_data.vias if _v.net_id in pcb_data.nets}
    # KICAD_ROUTE_TRACE=1: the pairs' copper as laid, ripped and restored, for
    # route_movie.py (written beside the output at the end)
    from route_trace import attach as _attach_route_trace
    _attach_route_trace(pcb_data, output_file)

    # Cross-class clearance: auto-read non-Default netclasses from the sibling
    # .kicad_pro when no map was passed (KiCad pairwise max(classA, classB)). A
    # caller that resolved the map (route_diff main, the GUI) passes a dict so this
    # does not re-read. All-Default boards -> empty map -> inert.
    if net_clearances is None and input_file and os.path.isfile(input_file):
        try:
            from list_nets import net_clearance_map_by_id
            net_clearances = net_clearance_map_by_id(
                input_file, {nid: n.name for nid, n in pcb_data.nets.items()})
            if net_clearances:
                # #439: cap each class at the routing clearance (stock classes are
                # aspirational). A caller that wants the full classes (routed without
                # --clearance-ceiling) passes an explicit uncapped map, so this internal
                # fallback always caps.
                if clearance_ceiling is not None:
                    from fab_tiers import cap_net_clearances
                    net_clearances = cap_net_clearances(
                        net_clearances, clearance_ceiling,
                        net_names={nid: n.name for nid, n in pcb_data.nets.items()},
                        board_path=input_file)
                    print(f"Auto-read netclass clearances for {len(net_clearances)} net(s), "
                          f"capped at the ceiling {clearance_ceiling}mm (#439; cross-class "
                          f"max(A,B) respected).")
                else:
                    print(f"Auto-read netclass clearances for {len(net_clearances)} net(s), "
                          f"honoured as declared (KiCad pairwise max).")
        except Exception as _e:
            print(f"Warning: could not auto-read netclass clearances ({_e}).")
            net_clearances = None

    # Layers must be specified - we can't auto-detect which are ground planes
    if layers is None:
        layers = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']  # Default 4-layer signal stack
    # #1842: a via span is the step's sub-stack
    from via_span import step_span as _step_span1842
    _span1842, _span_type1842, layers, layer_costs = _step_span1842(
        pcb_data, layers, layer_costs, via_span, via_span_type)
    if _span1842:
        # copper the step could not lay again stays where it is
        from via_span import hold_outside_copper as _hold1842
        _held1842 = _hold1842(pcb_data, _span1842)
        if _held1842:
            print(f"  {_held1842} existing track(s) and via(s) with copper outside the "
                  f"span are held in place for this step")
    print(f"Using {len(layers)} routing layers: {layers}")

    # One cost per requested layer, or the full-stack append below puts its
    # FORBIDDEN entries on the wrong layers (routing_config.layer_costs_count_error).
    from routing_config import layer_costs_count_error
    _lc_err = layer_costs_count_error(layers, layer_costs)
    if _lc_err:
        from routing_exceptions import LayerCostsCountError
        raise LayerCostsCountError(_lc_err)

    # Per-layer cost multipliers bias which layer(s) coupled diff pairs prefer
    # (issue #193). Default is 1.0x on every layer so behavior is unchanged unless
    # --layer-costs is given; unlike route.py there is no 2-layer F.Cu/B.Cu default.
    if not layer_costs:
        layer_costs = [1.0] * len(layers)
    # Full-stack normalization (mirrors batch_route): append board copper
    # layers the caller did not request as FORBIDDEN (-1) so vias always
    # respect copper on every layer (the butterstick DQ11 class -- a via
    # spans the whole stack whatever subset the run routes on).
    _board_cu = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    _missing_cu = [l for l in _board_cu if l not in layers]
    if _missing_cu:
        from routing_constants import FORBIDDEN_LAYER_COST
        layers = list(layers) + _missing_cu
        layer_costs = list(layer_costs) + [FORBIDDEN_LAYER_COST] * len(_missing_cu)
        print(f"  Full-stack: appended {len(_missing_cu)} unrequested copper layer(s) "
              f"as FORBIDDEN obstacles: {', '.join(_missing_cu)}")
    for i, cost in enumerate(layer_costs):
        if cost >= 0 and (cost < 1.0 or cost > 1000):
            from routing_exceptions import ConfigurationError
            layer_name = layers[i] if i < len(layers) else f"layer {i}"
            raise ConfigurationError(f"Layer cost for {layer_name} must be negative (forbidden) or "
                                     f"between 1.0 and 1000, got {cost}")
    if any(c != 1.0 for c in layer_costs):
        costs_str = ', '.join(f"{layers[i]}={layer_costs[i]}x" for i in range(min(len(layers), len(layer_costs))))
        print(f"  Layer costs: {costs_str}")

    # #1145: KiCad grades P against N under a .kicad_dru clearance rule as it
    # does any two nets -- a layer rule (#498) on a layer the pair may route
    # on, or a track rule (#735) whose class takes in the pair. #441 and #530
    # raise the gap to the clearance and the class, never to a rule, so a
    # rule above both made every coupled segment on its layer a violation.
    # Raise the call's gap to the widest rule binding one of its pairs HERE,
    # before the --impedance solve (as #441 is), so the solved widths are
    # those of the gap the pairs are built at. Each pair is floored again at
    # its own rule below, where its net-class gap may replace this one (#435).
    from kicad_dru import (resolve_layer_clearances, board_track_rules,
                           pair_gap_rule_floor, nets_coupled)
    _routable_layers = [l for i, l in enumerate(layers)
                        if i >= len(layer_costs) or layer_costs[i] >= 0]
    _gap_layer_map = resolve_layer_clearances(layer_clearances, input_file,
                                              pcb_data, layers)
    _gap_track_rules, _gap_classes = (
        ([], {}) if track_clearances is not None
        else board_track_rules(pcb_data, input_file))
    # #1491: a class/type-scoped rule binds P against N as any two nets
    # (`A.NetClass == 'CSI' && B.NetClass == 'CSI'`), so it raises the gap too
    _gap_scoped = None
    if track_clearances is None:
        try:
            from kicad_dru import ScopedClearanceRules
            _gap_scoped = ScopedClearanceRules.for_board(pcb_data, input_file)
        except Exception:                                       # noqa: BLE001
            _gap_scoped = None
    # #865: a diff_pair_gap rule grades the coupled run's gap itself
    # (KiCad's diff_pair_gap_out_of_range), above whatever clearance binds
    _gap_dr = None
    if input_file and os.path.isfile(os.path.splitext(input_file)[0] + '.kicad_dru'):
        try:
            from design_rules import DesignRules
            with rules_said.quietly():
                _gap_dr = DesignRules.from_project(pcb_data, input_file)
            if not any('diff_pair_gap' in r.constraints and not r.unsupported for r in _gap_dr.rules):
                _gap_dr = None
            else:
                _gap_dr.class_profiles = {}     # (the custom rules alone: a profile's gap is layer_geometry's)
        except Exception as _e:                                 # noqa: BLE001
            print(f"  WARNING: diff_pair_gap rules not read ({_e})")
    _gap_read = {}

    def _gap_rules_on(p_net_id, n_net_id, layer):
        """((least, its rule), (preferred, its rule), (most, its rule)) the
        diff_pair_gap rules ask between P and N on `layer`: 0.0 or None, and
        None, where none does."""
        key = (p_net_id, n_net_id, layer)
        if key not in _gap_read:
            c = _gap_dr.resolve('diff_pair_gap', *(_gap_dr.item_for_net(i, 'track', layer) for i in key[:2]), layer)
            by = [r for r in reversed(_gap_dr.rules) if not r.unsupported]
            of = lambda f, v: next((r.name for r in by if v is not None and (       # noqa: E731
                r.constraints.get('diff_pair_gap') or {}).get(f) == v), None)
            want = of('opt', c.opt)
            _gap_read[key] = ((c.min if c.min_rule is not None else 0.0, c.min_rule),
                              (c.opt if want else None, want), (c.max, of('max', c.max)))
        return _gap_read[key]

    def _gap_rule(p_net_id, n_net_id, on=None):
        """The same for one gap on every layer of `on` (those the pair may
        route on): the widest minimum, the narrowest maximum, and what all of
        them prefer."""
        its = [_gap_rules_on(p_net_id, n_net_id, l) for l in on or _routable_layers] if _gap_dr is not None else []
        wants = {w for _least, w, _most in its}
        return (max([least for least, _w, _m in its], key=lambda t: t[0], default=(0.0, None)),
                wants.pop() if len(wants) == 1 else (None, None),
                min([most for _l, _w, most in its if most[0] is not None], key=lambda t: t[0], default=(None, None)))

    def _pair_rule_gap(p_net_id, n_net_id):
        # #1295: a "keep pairs apart" rule exempts P against N only when
        # KiCad couples the two NAMES, not because our detector paired them.
        _pn = pcb_data.nets.get(p_net_id)
        _nn = pcb_data.nets.get(n_net_id)
        # A scoped rule replaces the layer rules before it in the file and
        # yields to those after it (KiCad's last match), layer by layer.
        _sv = (_gap_scoped.pair_value(p_net_id, 'track', n_net_id, 'track')
               if _gap_scoped is not None else None)
        _lm = (_gap_scoped.layer_rules_after(_gap_layer_map, _sv[2])
               if _sv is not None else _gap_layer_map)
        g, why = pair_gap_rule_floor(
            _lm, _routable_layers, _gap_track_rules,
            _gap_classes.get(p_net_id, frozenset()),
            _gap_classes.get(n_net_id, frozenset()),
            coupled=nets_coupled(getattr(_pn, 'name', None),
                                 getattr(_nn, 'name', None)))
        if (_sv is not None and _sv[0] > g
                and any(l not in (_lm or {}) for l in _routable_layers)):
            g, why = _sv[0], f"the .kicad_dru scoped rule '{_sv[1]}'"
        if track_clearances:
            # an explicit map (tests) prices the pair as pair_clearance does
            v = max(track_clearances.get(p_net_id) or 0.0,
                    track_clearances.get(n_net_id) or 0.0)
            if v > g:
                g, why = v, "the track-clearance map"
        return g, why

    # A pair whose P<->N clearance a rule binding the pair sets (a coupled-pair
    # rule #1293, the class "(diff pair)" rule #1542, a class-scoped rule
    # #1526) is floored at that rule alone (per pair, below), never at #441 /
    # #530 / #1145.
    _target_pairs = list(find_differential_pairs(pcb_data, _pair_patterns(pcb_data, net_names)).values())
    _coupled_floor, _coupled_map = coupled_pair_floors(
        pcb_data, input_file, _target_pairs, _routable_layers,
        net_clearances=net_clearances, run_clearance=clearance)
    for _pair in _target_pairs:
        _cf = _coupled_floor.get(_pair.p_net_id)
        if _cf is not None:
            print(f"  {_cf[3]}: {_pair.p_net_name}/{_pair.n_net_name}: P<->N graded at "
                  f"{_cf[0]:g}mm by the {_cf[2]} "
                  f"{', '.join(repr(r) for r in _cf[1])}")
    if (_target_pairs and _requested_gap is not None
            and all(p.p_net_id in _coupled_floor for p in _target_pairs)):
        # Every pair is graded by its own rule: the call's gap is theirs, so
        # the --impedance solve below sees the gap the pairs are built at.
        _cg = max([_requested_gap] + [f[0] for f in _coupled_floor.values()])
        if abs(_cg - diff_pair_gap) > 1e-9:
            print(f"Diff-pair gap {_cg:g}mm: every pair is graded by a rule binding "
                  f"its P against its N, not the clearance (#1293/#1526/#1542).")
            diff_pair_gap = _cg

    _gap_rules_bind = bool(_gap_layer_map or _gap_track_rules or track_clearances or _gap_dr is not None)
    if _gap_rules_bind and diff_pair_gap is not None:
        _rg, _rwhy = 0.0, None
        for _pair in _target_pairs:
            # (--impedance solves the widths for one gap: the call's holds a
            # diff_pair_gap rule too. Without it each pair, and layer, has its own)
            (_g, _by), _want, _most = _gap_rule(_pair.p_net_id, _pair.n_net_id)
            if impedance is not None and _g > _rg:
                _rg, _rwhy = _g, f"the .kicad_dru diff_pair_gap rule '{_by}'"
            if _pair.p_net_id in _coupled_floor:
                continue
            _g, _why = _pair_rule_gap(_pair.p_net_id, _pair.n_net_id)
            if _g > _rg:
                _rg, _rwhy = _g, _why
        if _rg > diff_pair_gap + 1e-9:
            print(f"Diff-pair gap {diff_pair_gap}mm is below {_rwhy} ({_rg:g}mm); "
                  f"raising gap to {_rg:g}mm (KiCad grades P<->N under it, #1145).")
            diff_pair_gap = _rg

    # #1630: ONE gap per pair -- the gap the per-pair geometry below builds it
    # at, which the --impedance solve and the impedance record must use too.
    # With the gap omitted the call's gap is the Default class's, the build
    # took the pair's own class gap, and the width was solved (and the
    # declaration recorded) at a gap the copper did not have.
    _pg_ctx = {}

    def _pair_geometry_inputs():
        """The project's classes and the fab floors the per-pair geometry
        reads, once per call."""
        if not _pg_ctx:
            try:
                from list_nets import read_design_rules, fab_floors
                from fab_tiers import rule_fab_floors
                _rules = read_design_rules(input_file) if input_file else {}
                _ncu = len(getattr(pcb_data.board_info, 'copper_layers', None) or []) or 4
                _fab = fab_floors(_ncu)
                _pg_ctx.update(
                    rules=_rules,
                    classes=(_rules.get('classes') or {}) if _rules else {},
                    wfloor=_fab.get('track_width', 0.0),
                    gfloor=_fab.get('clearance', 0.0),
                    # a pair a rule grades floors at the board minimum, not the
                    # Default class #1262 floors the clearance base at
                    rgfloor=rule_fab_floors(_ncu).get('clearance', 0.0))
            except Exception as _e:
                print(f"  (#435: could not read per-pair netclass diff geometry: {_e})")
                _pg_ctx.update(rules={}, classes={}, wfloor=0.0, gfloor=0.0,
                               rgfloor=0.0)
        return _pg_ctx

    def _pair_class_geometry(_pair):
        """(class diff_pair_width, class diff_pair_gap) of the pair's class."""
        from list_nets import resolve_net_class, class_diff_pair_geometry
        ctx = _pair_geometry_inputs()
        _classes = ctx['classes']
        if not _classes:
            return None, None
        _c = _classes.get(resolve_net_class(_pair.p_net_name, ctx['rules']), {})
        # A 0 (or absent) class pair width / gap is unset: it inherits
        # Default's, else the class track width / clearance -- read as
        # a width, a stored 0 put every pair at the fab floor.
        return class_diff_pair_geometry(_c, _classes.get('Default'))

    def _pair_rule_width(_pair, _pn, w, announce=True):
        """The width `w` of a pair inside the window of the track_width rules that bind it, as its gap is. Where the rules differ by
        layer the pair has a geometry with layers, or the call has widths by layer."""
        _rules = getattr(config, 'rules', None)
        if _rules is None or layer_widths:
            return w
        _ws = {_rules.clamp_track_width(_n, _l, w, diff_pair=_pn) for _n in (_pair.p_net_id, _pair.n_net_id) for _l in _routable_layers}
        _to = max(_ws) if max(_ws) > w + 1e-9 else min(_ws)
        if announce and abs(_to - w) > 1e-9:
            print(f"  {_pn}: track width {w:.4g} mm {'raised' if _to > w else 'lowered'} to {_to:.4g} mm by the board's track_width rules.")
        return _to

    # #1843: {P net id: the tightened rule area value a pair that has to
    # pass the area is built at} (`area_clearance.pair_gap_plan`)
    _area_gap_raise = {}
    # ...and {P net id: the track_width minimum of such an area}
    _area_width_raise = {}

    def _pair_build_gap(_pair, _pn, call_gap, run_clr, announce=True,
                        floor_only=False, on=None, of_class=False):
        """`_pair_build_gap0` inside the window of the diff_pair_gap rules
        (#865) on the layers `on`, those the pair may route on by default."""
        (_least, _least_by), (_want, _want_by), (_most, _most_by) = _gap_rule(
            _pair.p_net_id, _pair.n_net_id, on)
        if announce and _want is not None and diff_pair_gap_from_class:
            print(f"  #865: {_pn}: coupling gap {_want:.4g} mm, the value the .kicad_dru "
                  f"diff_pair_gap rule '{_want_by}' prefers.")
        _eg = _pair_build_gap0(_pair, _pn, call_gap, run_clr, announce, floor_only, _want, of_class)
        _to, _by = _eg, None
        if _least > _eg + 1e-9:
            _to, _by = _least, _least_by
        elif _most is not None and _eg > _most + 1e-9 and not floor_only:
            _to, _by = max(_most, _pair_build_gap(_pair, _pn, call_gap, run_clr, False, True, on)), _most_by
        if abs(_to - _eg) > 1e-9:
            if announce:
                print(f"  #865: {_pn}: coupling gap {_eg:.4g} mm {'raised' if _to > _eg else 'lowered'} to "
                      f"{_to:.4g} mm by the .kicad_dru diff_pair_gap rule '{_by}'.")
            _eg = _to
        _ar = _area_gap_raise.get(_pair.p_net_id)
        if _ar is not None and _ar > _eg + 1e-9:
            if announce:
                print(f"  #1843: {_pn}: coupling gap {_eg:.4g} mm raised to {_ar:.4g} mm, "
                      f"the clearance of a tightened rule area it has to pass.")
            _eg = _ar
        return _eg

    def _pair_build_gap0(_pair, _pn, call_gap, run_clr, announce=True,
                         floor_only=False, rule_gap=None, of_class=False):
        """The gap the pair is built at, from the call's gap `call_gap` and
        clearance `run_clr`: when the flag was omitted, or `of_class`, the one a
        diff_pair_gap rule prefers, `rule_gap`, else its class gap; floored
        at the rule binding P against N where one does (#1293/#1526/#1542),
        else at the clearance, its net class and a .kicad_dru rule (#441,
        #530, #1145). `announce` prints each raise. `floor_only` (#1747)
        answers the floor alone: the narrowest gap KiCad grades clean
        between P and N, whatever gap was asked."""
        ctx = _pair_geometry_inputs()
        _cg = _pair_class_geometry(_pair)[1] if rule_gap is None else rule_gap
        _g = _cg if (diff_pair_gap_from_class or of_class) and not floor_only else None
        if floor_only:
            call_gap = 0.0
        _cf = _coupled_floor.get(_pair.p_net_id)
        if _cf is not None:
            # #1293 / #1526 / #1542: KiCad grades this pair's P<->N at
            # a rule binding the pair (coupled_pair_floors), not at the
            # clearance, the class or another rule: build the gap
            # asked for, floored at that rule alone.
            _ask = _g if _g is not None else (
                _requested_gap if _requested_gap is not None and not floor_only
                else call_gap)
            _eg = max(_ask, ctx['rgfloor'])
            _clr = max([run_clr or 0.0] + [
                (net_clearances or {}).get(_n) or 0.0
                for _n in (_pair.p_net_id, _pair.n_net_id)])
            if _cf[0] > _eg + 1e-9:
                if announce:
                    print(f"  {_cf[3]}: {_pn}: coupling gap {_eg:.4g} mm raised to its "
                          f"{_cf[2]} {_cf[0]:.4g} mm.")
                _eg = _cf[0]
            elif _clr and _eg < _clr - 1e-9 and announce:
                print(f"  {_cf[3]}: {_pn}: coupling gap {_eg:.4g} mm kept under the "
                      f"clearance {_clr:.4g} mm (its {_cf[2]} "
                      f"{', '.join(repr(r) for r in _cf[1])} grades P<->N "
                      f"at {_cf[0]:.4g} mm).")
            return _eg
        _eg = max(_g if _g is not None else call_gap, ctx['gfloor'])
        # #441 again: a class gap REPLACES the call's floored one, so
        # floor it at the clearance here too. Below it the pair was
        # built inside clearance and the #318 neck shaved P and N to
        # different widths to clear it (cap_chain, class gap 0.15
        # under 0.2: P 0.127, N 0.1726).
        if run_clr and _eg < run_clr - 1e-9:
            if announce:
                print(f"  #441: {_pn}: net-class coupling gap {_eg:.4g} mm raised "
                      f"to clearance {run_clr:.4g} mm (KiCad grades "
                      f"P<->N coupling as clearance).")
            _eg = run_clr
        _pclr = max((net_clearances or {}).get(_pair.p_net_id) or 0.0,
                    (net_clearances or {}).get(_pair.n_net_id) or 0.0)
        if _pclr > _eg + 1e-9:
            if announce:
                print(f"  #530: {_pn}: coupling gap {_eg:.4g} mm raised to its net-class "
                      f"clearance {_pclr:.4g} mm (KiCad grades P<->N as clearance).")
            _eg = _pclr
        _rg, _rwhy = _pair_rule_gap(_pair.p_net_id, _pair.n_net_id)
        if _rg > _eg + 1e-9:
            if announce:
                print(f"  #1145: {_pn}: coupling gap {_eg:.4g} mm raised to "
                      f"{_rwhy} {_rg:.4g} mm (KiCad grades P<->N under it).")
            _eg = _rg
        return _eg

    def _pair_layer_gap(_pair, layer, asked):
        """#1936: the gap a pair built layer by layer has on `layer`: its
        tuning profile's there, `asked`, not below what KiCad grades P
        against N at on that layer; without one, the pair's as for any pair."""
        if asked is None:
            return _pair_build_gap(_pair, _pair.p_net_name, diff_pair_gap, clearance,
                                   announce=False, on=(layer,))
        _held = ((_coupled_map.get(frozenset((_pair.p_net_id, _pair.n_net_id))) or {})
                 .get('track') or {}).get(layer, 0.0)
        return max(asked, _held)

    _per_pair_geometry = bool(diff_pair_width_from_class or diff_pair_gap_from_class
                              or net_clearances or _gap_rules_bind or _coupled_floor)
    # A QFN LATTICE'S RUNG CLASSES: the classes a kept rung declares on its own
    # lanes' nets (qfn_lattice_parts' 'rungs' members) switch per-pair geometry
    # on for no pair but one of those nets'. Where nothing else of the board's
    # would switch it on, every other pair keeps the call's geometry, as on the
    # board before the lattice laid it -- the switch built them all at the fab
    # tier's nominal width and gap instead.
    from protected_nets import read_qfn_lattice_parts_for_pcb_data, qfn_lattice_rung_nets
    _rung_names = qfn_lattice_rung_nets(read_qfn_lattice_parts_for_pcb_data(pcb_data, input_file))
    _rung_ids = {i for i, n in pcb_data.nets.items() if n.name in _rung_names}
    _rung_only = bool(_per_pair_geometry and _rung_ids and not (
        diff_pair_width_from_class or diff_pair_gap_from_class or _gap_rules_bind or _coupled_floor
        or any(i not in _rung_ids for i in (net_clearances or {}))))

    def _per_pair(_p):
        """pair `_p` is built at per-pair geometry (#435/#530/#1145): as the
        call's switch says, but where only a lattice's rung classes switch it on,
        only a pair with a net of theirs"""
        return _per_pair_geometry and (not _rung_only or _p.p_net_id in _rung_ids
                                       or _p.n_net_id in _rung_ids)

    if impedance is not None and _per_pair_geometry and _target_pairs \
            and diff_pair_gap is not None:
        _built = sorted({round(_pair_build_gap(_p, _p.p_net_name, diff_pair_gap,
                                               clearance, announce=False), 4)
                         if _per_pair(_p) else round(diff_pair_gap, 4)
                         for _p in _target_pairs})
        if len(_built) == 1 and abs(_built[0] - diff_pair_gap) > 1e-9:
            print(f"Diff-pair gap {_built[0]:g}mm: every pair is built at it (its net "
                  f"class, a rule binding it or a clearance floor), so the --impedance "
                  f"width is solved there, not at {diff_pair_gap:g}mm (#1630).")
            diff_pair_gap = _built[0]
        elif len(_built) > 1:
            print(f"WARNING: the pairs of this call are built at {len(_built)} different "
                  f"gaps ({', '.join(f'{g:g}' for g in _built)} mm), and the --impedance "
                  f"width is ONE per layer per call, solved at {diff_pair_gap:g}mm: pairs "
                  f"at another gap miss the target. Route each gap in its own call "
                  f"(#1630).")

    # Calculate layer-specific widths for impedance-controlled routing
    # For diff pairs, we use the diff_pair_gap as the fixed spacing and calculate width.
    # #610: with --track-width OMITTED the impedance request sets the width floor
    # it implies (bounded below by the fab tier); an explicit --track-width stays
    # a verbatim floor. Clamps land in impedance_width_clamped -> JSON_SUMMARY.
    from impedance import impedance_width_floor
    imp_width_floor, imp_floor_desc = impedance_width_floor(
        track_width, diff_pair_width_from_class,
        len(getattr(pcb_data.board_info, 'copper_layers', None) or []))
    impedance_width_clamped = {}
    layer_widths = {}
    _imp_unsolved = []          # #906: layers the model could not solve
    # #1747: (ohms, coplanar gap) the layer widths are solved for -- a pair
    # narrowed to fit holds it on its narrowed stretch with a narrower gap
    _narrow_target = None
    if impedance is None and coplanar_gap and _declared_impedance is None:
        # See route.py: the gap only selects the impedance model (#486).
        print("WARNING: --coplanar-gap given without --impedance; it only "
              "selects the impedance model, so it has NO effect here. Add "
              "--impedance <ohms> to route as a coplanar waveguide.")
    if impedance is not None:
        if not pcb_data.board_info.stackup:
            # #909: "no stackup" is true and tells the reader nothing about
            # whether authoring one would have helped. The repo's own solvers
            # answer that against a NOMINAL stack, in one call, with numbers.
            print("WARNING: No stackup found in PCB file. Using fixed track width.")
            try:
                from impedance import (achievability_note, tightest_pin_gap,
                                       _impedance_scope_net_ids)
                _ly = (layers[0] if layers else 'F.Cu')
                _note, _ = achievability_note(
                    pcb_data, _ly, impedance,
                    is_differential=True,
                    spacing=diff_pair_gap or 0.0,
                    min_pitch_gap=tightest_pin_gap(
                        pcb_data, _impedance_scope_net_ids(pcb_data,
                                                           net_names)))
                if _note:
                    print("  " + _note)
            except Exception:
                pass
        else:
            print(f"\nCalculating trace widths for {impedance}Ω differential impedance...")
            print(f"Using diff pair spacing: {diff_pair_gap}mm ({diff_pair_gap * 39.3701:.2f} mil)")
            if diff_pair_width_from_class:
                print(f"  --track-width not given: solved widths floor at the "
                      f"fab-tier track minimum {imp_width_floor}mm, not the "
                      f"default pair width (#610)")
            layer_widths = calculate_layer_widths_for_impedance(
                pcb_data, layers, impedance,
                spacing=diff_pair_gap, is_differential=True,
                fallback_width=track_width,
                min_width=imp_width_floor,
                coplanar_gap=coplanar_gap,
                floor_desc=imp_floor_desc,
                clamp_report=impedance_width_clamped,
                unsolved_report=_imp_unsolved
            )
            _narrow_target = (impedance, coplanar_gap or 0.0)
            print_impedance_routing_plan(pcb_data, layers, impedance,
                                        spacing=diff_pair_gap, is_differential=True,
                                        min_width=imp_width_floor,
                                        coplanar_gap=coplanar_gap)

    # #521: impedance declarations persist per net (see route.py's twin).
    # WITH --impedance: record the differential spec for every targeted member.
    # WITHOUT: if every targeted net shares one stored differential spec,
    # auto-reapply it CALL-level -- the diff engine bakes widths into its
    # obstacle stamps globally (#156 reserve_layer_widths), so per-net widths
    # are not expressible here; mixed specs warn and skip.
    _targets = resolve_net_ids(pcb_data, net_names) if net_names else []
    if impedance is not None:
        # #906: the DECLARATION is always recorded -- that is what makes the
        # "route now, add the stackup in Board Setup, re-run without
        # --impedance and let it recompute" workflow work, and it is why the
        # record stores ohms rather than widths. What varies is whether it was
        # APPLIED. `applied` is False when no width was actually solved, which
        # is NOT the same question as "the board has a stackup": a stackup
        # listing copper with no adjacent dielectric, or with names that do not
        # match the routed layers, solves nothing and every layer silently
        # falls back to the plain track width. Gating on stackup PRESENCE was
        # this fix's first cut and it still recorded a kept promise for copper
        # routed at the fallback -- measured on a board whose only edit was
        # deleting the dielectric line.
        #
        # check_impedance skips an unapplied declaration rather than grading
        # nets against an impedance the router never attempted; the reapply
        # branch below still finds it, which is the point.
        _applied = bool(layer_widths) and len(_imp_unsolved) < len(layer_widths)
        if not _applied:
            print(f"  NOTE: recording the {impedance} ohm declaration as NOT "
                  f"APPLIED -- no layer width was solved"
                  + (" (this board has no stackup)"
                     if not pcb_data.board_info.stackup else
                     f" (unsolved layers: {', '.join(_imp_unsolved)})")
                  + ", so the pair routed at the plain track width. "
                    "check_impedance will not grade against it (#906).")
        from protected_nets import note_impedance_specs
        note_impedance_specs({
            _nm: {'ohms': impedance, 'differential': True,
                  'pair_gap': diff_pair_gap,
                  'coplanar_gap': coplanar_gap or 0.0,
                  'applied': _applied}
            for _nm, _nid in _targets})
    elif _declared_impedance is not None:
        # #1630 declare-only: the target is recorded at the gap the pairs are
        # built at (each pair's own one is re-noted after the per-pair
        # geometry below); `applied` False (no width was solved), `declare_only`
        # True: check_impedance grades it, and no later step reapplies it.
        _applied = False
        print(f"  Declaring {_declared_impedance:g} ohm differential impedance on "
              f"{len(_targets)} net(s) WITHOUT changing their geometry "
              f"(--impedance-declare-only): recorded for check_impedance, never "
              f"reapplied (#1630)")
        from protected_nets import note_impedance_specs
        note_impedance_specs({
            _nm: {'ohms': _declared_impedance, 'differential': True,
                  'pair_gap': diff_pair_gap,
                  'coplanar_gap': coplanar_gap or 0.0,
                  'applied': False, 'declare_only': True}
            for _nm, _nid in _targets})
    elif pcb_data.board_info.stackup and _targets:
        from protected_nets import read_impedance_for_pcb_data, impedance_reapplies
        _stored = read_impedance_for_pcb_data(pcb_data, input_file)
        # #1630: a declare-only record never sets a width -- its nets count as
        # uncovered, so no call-level reapply happens over them
        _specs = {(float(sp.get('ohms', 0) or 0), float(sp.get('pair_gap', 0) or 0),
                   float(sp.get('coplanar_gap', 0) or 0))
                  for nm, _nid in _targets
                  for sp in [_stored.get(nm)]
                  if sp and sp.get('differential') and impedance_reapplies(sp)}
        _uncovered = [nm for nm, _nid in _targets
                      if not ((_stored.get(nm) or {}).get('differential')
                              and impedance_reapplies(_stored.get(nm)))]
        if len(_specs) == 1 and not _uncovered:
            _ohms, _pgap, _cgap = next(iter(_specs))
            if _ohms:
                print(f"  Reapplying stored {_ohms:g} ohm differential impedance "
                      f"(gap {_pgap}mm{f', coplanar {_cgap}mm' if _cgap else ''}) "
                      f"from .kicad_pro (recorded by an earlier --impedance step)")
                # #610: same floor rule as a live --impedance solve, so the
                # reapplied widths really ARE the same widths.
                layer_widths = calculate_layer_widths_for_impedance(
                    pcb_data, layers, _ohms,
                    spacing=_pgap or diff_pair_gap, is_differential=True,
                    fallback_width=track_width, min_width=imp_width_floor,
                    coplanar_gap=_cgap,
                    floor_desc=imp_floor_desc,
                    clamp_report=impedance_width_clamped)
                _narrow_target = (_ohms, _cgap or 0.0)
        elif _specs:
            print(f"  WARNING: targeted nets carry {len(_specs)} different stored "
                  f"impedance spec(s){' (plus unspecified nets)' if _uncovered else ''} "
                  f"-- cannot reapply call-level; pass --impedance explicitly")

    # Layer-scoped .kicad_dru track_width rules (route.py's #530 twin): with no
    # --impedance and no --track-width, a rule such as `(layer "In2.Cu") ...
    # (constraint track_width (opt 0.154mm))` sets that layer's width, which is
    # how a stripline layer carries a narrower pair than the outer microstrip.
    # Members resolve as coupled-pair members, so a layer no rule scopes keeps
    # the class diff_pair_width the pair routes at anyway (KiCad's inDiffPair
    # implicit rule), not the class's single-ended track_width. Where every
    # member resolves the same width on each layer they are the call's (#156);
    # where they do not, each pair is built at its own (#1936).
    # An explicit --track-width is the PNS 'custom size', as on the route
    # step (#2014): drawn where a layer's rule window allows it, clamped into
    # the window where the rules binding the members exclude it.
    # Members come from pair detection, which expands the patterns the
    # caller passed; resolve_net_ids above matches exact names only.
    _rules_file = os.path.splitext(input_file or getattr(pcb_data, 'source_path', '')
                                   or '')[0] + '.kicad_dru'
    from tuning_profiles import names_a_profile
    _profiles = names_a_profile(input_file or getattr(pcb_data, 'source_path', '') or '')
    if layer_widths and net_names and (_profiles or os.path.isfile(_rules_file)):
        # Widths solved for an impedance: a rule that excludes one outranks it,
        # as it does an explicit --track-width (a tuning profile KiCad grades
        # is one). The engine draws one width a layer a call, so every pair of
        # the call gets the widest a rule asks.
        try:
            from design_rules import DesignRules as _DR
            _dr = _DR.from_project(pcb_data, input_file, copper_layers=list(
                getattr(pcb_data.board_info, 'copper_layers', None) or layers))
            _prs = find_differential_pairs(pcb_data, _pair_patterns(pcb_data, net_names)).items()
            _ruled = {l: {_dr.clamp_track_width(nid, l, w, diff_pair=_pn)
                          for _pn, _pr in _prs for nid in (_pr.p_net_id, _pr.n_net_id)} or {w}
                      for l, w in layer_widths.items()}
            _held = {l: max(ws) if max(ws) > layer_widths[l] else min(ws) for l, ws in _ruled.items()}
            _said = [f"{l} {layer_widths[l]:g} -> {w:g} mm" for l, w in _held.items()
                     if abs(w - layer_widths[l]) > 1e-6]
            if _said:
                print("  Impedance widths held by the board's track_width rules: " + ", ".join(_said))
                if any(len(ws) > 1 for ws in _ruled.values()):
                    print("    Not every pair of this call has such a rule, and a layer has one width "
                          "a call: route the others in a call of their own to keep their impedance.")
                layer_widths = _held
        except Exception as _dre:                          # noqa: BLE001
            print(f"  Warning: design-rule layer widths unavailable ({_dre}).")
    # So is a pair of a class that names a tuning profile (#1936): it is built
    # at the profile's width and gap on each layer, whatever width and gap the
    # call was given for its pairs -- one the project sizes for its impedance
    # keeps that, as one with a stored --impedance does (#521, above).
    _layered = {}       # {pair name: (the pair, its PairGeometry, its profile's name)}
    if impedance is None and not layer_widths and net_names and (
            diff_pair_width_from_class or _profiles or os.path.isfile(_rules_file)):
        try:
            from design_rules import DesignRules as _DR
            from list_nets import fab_floors as _ff
            _cu_all = list(getattr(pcb_data.board_info, 'copper_layers', None) or layers)
            _dr = _DR.from_project(pcb_data, input_file, fab_floor=_ff(len(_cu_all)),
                                   copper_layers=_cu_all)
            _by_layer = {l: set() for l in layers}
            _scoped = False     # a layer-scoped rule sizes some member somewhere
            _prs = find_differential_pairs(pcb_data, _pair_patterns(pcb_data, net_names))
            for _pn, _pr in _prs.items():
                for nid in (_pr.p_net_id, _pr.n_net_id):
                    _base = (_dr.draw_size('track_width', nid, default=track_width,
                                           diff_pair=_pn)
                             if diff_pair_width_from_class else track_width)
                    for l in layers:
                        _w = (_dr.draw_size('track_width', nid, l, default=track_width,
                                            diff_pair=_pn)
                              if diff_pair_width_from_class else
                              _dr.clamp_track_width(nid, l, track_width, diff_pair=_pn))
                        _by_layer[l].add(round(_w, 6))
                        _scoped = _scoped or abs(_w - _base) > 1e-9
            if any(_dr.tuning_profile(nid) is not None for _pr in _prs.values()
                   for nid in (_pr.p_net_id, _pr.n_net_id)) or (
                    _scoped and any(len(v) > 1 for v in _by_layer.values())) or (
                    _gap_dr is not None and any(len({_gap_rules_on(_pr.p_net_id, _pr.n_net_id, l)
                                                     for l in _routable_layers}) > 1 for _pr in _prs.values())):
                from pair_geometry import layer_geometry, geometry_lines, end_layers
                _ends = end_layers(pcb_data, _prs.values(), _routable_layers)
                for _pn, _pr in _prs.items():
                    _geom, _prof = layer_geometry(
                        _dr, _pn, _pr, layers, _routable_layers, _ends[_pr.p_net_id],
                        track_width, diff_pair_width_from_class,
                        lambda l, asked, _p=_pr: _pair_layer_gap(_p, l, asked))
                    if _geom is not None:
                        _layered[_pn] = (_pr, _geom, _prof)
                if _layered:
                    print("\n".join(geometry_lines(_dr, _layered, _routable_layers)))
                    # below the standard tier floor: disclosed as a class width is
                    from fab_tiers import warn_fab_escalation
                    _std = _ff(len(_cu_all)).get('track_width', 0.0)
                    for _what in dict.fromkeys(
                            f"tuning profile '{_prof}' pair width {w:g} on {l}"
                            for _pr, _geom, _prof in _layered.values() if _prof
                            for l, w, _g in _geom.layers
                            if l in _routable_layers and w < _std - 1e-9):
                        warn_fab_escalation(_what)
            elif _scoped:
                layer_widths = {l: next(iter(v)) for l, v in _by_layer.items()}
                if not diff_pair_width_from_class:
                    # and the legs off the coupled run, drawn at the call's
                    # width: never narrower than every layer's window allows
                    track_width = max(track_width, min(layer_widths.values()))
                print("  Design-rule layer widths: " + ", ".join(
                    f"{l}={w:g}mm" for l, w in layer_widths.items()))
        except Exception as _dre:                          # noqa: BLE001
            print(f"  Warning: design-rule layer widths unavailable ({_dre}).")
            _layered = {}
    _own_geom = {_pr.p_net_id: _geom for _pr, _geom, _prof in _layered.values()}

    if _span1842 and disable_bga_zones is None:
        # #1842: "no new via in a BGA's pad field" is a rule for through
        # vias. A via of a span between the balls, or under them on layers
        # the part has no copper on, is how a pair leaves a dense part.
        disable_bga_zones = []
        print(f"  {_span_type1842} via span: vias are allowed inside BGA pad "
              f"fields (--no-bga-zones)")
    # Auto-detect BGA exclusion zones if not specified
    _sel_ids = [nid for _nm, nid in _targets]
    bga_exclusion_zones = setup_bga_exclusion_zones(
        pcb_data, disable_bga_zones, bga_exclusion_zones,
        selected_net_ids=_sel_ids)

    # #1676: a via this run sizes itself starts at the board's own via rules
    from via_span import laser_drilled as _laser1842
    if via_from_class and _laser1842(pcb_data.board_info.copper_layers,
                                     _span1842, _span_type1842):
        # #1842: ... and under a micro via span, at the Default class's MICRO
        # via (a class's via_diameter is its through via's), on both fronts
        from via_span import default_micro_via
        _mdia, _mdrill = default_micro_via(
            input_file or getattr(pcb_data, 'source_path', '') or '')
        via_size, via_drill = _mdia or via_size, _mdrill or via_drill
        print(f"  micro via span: drawing the board Default net-class micro via "
              f"{via_size}/{via_drill} mm")
    elif via_from_class:
        from design_rules import run_via_for_rules
        via_size, via_drill = run_via_for_rules(input_file, pcb_data, via_size, via_drill)
    # Build config kwargs from common parameters plus diff-pair specific options
    config_kwargs = get_common_config_kwargs(
        track_width=track_width, clearance=clearance, via_size=via_size,
        via_drill=via_drill, grid_step=grid_step, via_cost=via_cost,
        layers=layers, max_iterations=max_iterations,
        max_probe_iterations=max_probe_iterations, heuristic_weight=heuristic_weight,
        turn_cost=turn_cost, direction_preference_cost=direction_preference_cost,
        proximity_heuristic_factor=proximity_heuristic_factor,
        keepout_enabled=keepout_enabled, keepout_layer=keepout_layer,
        bga_exclusion_zones=bga_exclusion_zones,
        stub_proximity_radius=stub_proximity_radius, stub_proximity_cost=stub_proximity_cost,
        via_proximity_cost=via_proximity_cost, bga_proximity_radius=bga_proximity_radius,
        bga_proximity_cost=bga_proximity_cost, track_proximity_distance=track_proximity_distance,
        track_proximity_cost=track_proximity_cost, debug_lines=debug_lines, verbose=verbose,
        max_rip_up_count=max_rip_up_count, crossing_penalty=crossing_penalty,
        ripup_blocker_select=ripup_blocker_select,
        crossing_layer_check=crossing_layer_check, routing_clearance_margin=routing_clearance_margin,
        hole_to_hole_clearance=hole_to_hole_clearance, board_edge_clearance=board_edge_clearance,
        vertical_attraction_radius=vertical_attraction_radius,
        vertical_attraction_cost=vertical_attraction_cost,
        ripped_route_avoidance_radius=ripped_route_avoidance_radius,
        ripped_route_avoidance_cost=ripped_route_avoidance_cost,
        length_match_groups=length_match_groups,
        length_match_tolerance=length_match_tolerance, meander_amplitude=meander_amplitude,
        meander_spacing=meander_spacing,
        time_matching=time_matching, time_match_tolerance=time_match_tolerance,
        debug_memory=debug_memory
    )
    # Add diff-pair specific config options
    config_kwargs.update(
        diff_pair_gap=diff_pair_gap,
        diff_pair_centerline_setback=diff_pair_centerline_setback,
        min_turning_radius=min_turning_radius,
        max_setback_angle=max_setback_angle,
        max_turn_angle=max_turn_angle,
        gnd_via_enabled=gnd_via_enabled,
        diff_chamfer_extra=diff_chamfer_extra,
        diff_pair_intra_match=diff_pair_intra_match,
        ac_couple_match=ac_couple_match,
    )
    if direction_order is not None:
        config_kwargs['direction_order'] = direction_order
    if layer_widths:
        config_kwargs['layer_widths'] = layer_widths
        config_kwargs['impedance_target'] = impedance
    if _own_geom:
        # what their members are drawn at where they are routed one by one
        config_kwargs['net_layer_widths'] = {
            nid: {l: w for l, w, _g in _own_geom[_pr.p_net_id].layers}
            for _pr, _geom, _prof in _layered.values() for nid in (_pr.p_net_id, _pr.n_net_id)}
    config_kwargs['layer_costs'] = layer_costs  # per-layer bias for coupled diff routing (#193)
    # #1253: the rules the board's design brief declares join the caller's,
    # read in the engine (input_file, else PCBData.source_path) so the CLI
    # and the GUI's Differential tab both get them with no flag.
    from keep_away import resolve_keep_away
    keep_away = resolve_keep_away(keep_away, input_file, pcb_data)
    if keep_away:
        from keep_away import normalize_keep_away_specs
        config_kwargs['keep_away'] = normalize_keep_away_specs(keep_away)
        config_kwargs['keep_away_free'] = keep_away_free
        config_kwargs['keep_away_cost'] = keep_away_cost
        # Resolve the rules and cache the bands against THIS run's board (the
        # GUI keeps one PCBData across runs), as route.py does.
        pcb_data._keep_away_state = {}
    # #156: the diff engine keeps the mm-exact obstacle maps (per-layer
    # impedance width baked into every stamp) -- the pose router has no
    # track_margin channel to ride instead. Margin helpers computed against
    # this reserve are then 0 for impedance-width legs, i.e. today's behaviour.
    config_kwargs['reserve_layer_widths'] = True
    # --no-stub-layer-swap reaches config.stub_layer_swap here too: the
    # multipoint terminal stub switch, and the boxed-stub switch a rip-up
    # reroute of a multi-point net can reach, read it, not enable_layer_switch.
    config_kwargs['stub_layer_swap'] = enable_layer_switch
    # #581: an active (> 0) same-net pad via clearance keeps every placed via
    # off same-net SMD pads. Explicit --same-net-pad-clearance wins (> 0
    # activates; 0 / -1 explicitly off); unset auto-reads the record an
    # earlier chain step persisted into the sibling .kicad_pro.
    if same_net_pad_clearance is None:
        from protected_nets import read_snpc_for_pcb_data as _read_snpc581
        _snpc581 = _read_snpc581(pcb_data, input_file)
        _snpc_src = "project record"
    else:
        _snpc581 = same_net_pad_clearance
        _snpc_src = "flag"
    if _snpc581 > 0:
        config_kwargs['same_net_pad_clearance'] = _snpc581
        print(f"Same-net pad via clearance {_snpc581:g}mm (from {_snpc_src}, "
              f"#581): vias stay off same-net pads")
    if _span1842:
        config_kwargs['via_span'] = list(_span1842)
        config_kwargs['via_span_type'] = _span_type1842
    config = GridRouteConfig(**config_kwargs)
    config.quick = int(quick or 0)
    from match_lengths import timed_pairs
    config.timed_pairs = timed_pairs(pcb_data, input_file or getattr(pcb_data, 'source_path', '') or '')
    # the copper-to-hole floor KiCad grades a via's drill at when the run
    # writes no project (--escalation off), as batch_route installs it
    try:
        from obstacle_map import graded_via_hole_clearance
        config.via_hole_clearance = graded_via_hole_clearance(pcb_data, input_file)
    except Exception:                                          # noqa: BLE001
        pass
    # #1293: every P<->N pricing site (the #318 neck, via spacing, the
    # self-checks) reads the coupled-pair rule through pair_clearance.
    config.coupled_pair_clearances = _coupled_map

    # Find differential pairs from all provided nets
    asked = _pair_patterns(pcb_data, net_names)
    diff_pairs: Dict[str, DiffPairNet] = find_differential_pairs(pcb_data, asked)
    diff_pair_net_ids = set()  # Net IDs that are part of differential pairs

    # Detect AC-coupled XNets (#196): differential pairs split into two base-named
    # pairs by series DC-blocking caps, to be length-matched END-TO-END after
    # routing (see the AC-couple pass below). Pure read of pcb_data -- gathers a
    # side-structure only, never touching diff_pairs / net order / pcb_data, so the
    # routed result is byte-identical when --ac-couple-match is off.
    ac_xnets = []
    if config.ac_couple_match:
        from diff_xnet import find_ac_coupled_xnets
        ac_xnets, ac_warnings = find_ac_coupled_xnets(pcb_data, diff_pairs)
        for _w in ac_warnings:
            print(f"  WARNING: {_w}")
        for _xn in ac_xnets:
            print(f"  AC-coupled XNet: {'+'.join(_xn.base_names)} "
                  f"(coupled via {', '.join(_xn.bridge_refs)})")

    if not diff_pairs:
        # A precise sentinel. Inferring this from a (0, 0) return conflates it
        # with a legitimate run in which every pair DEFERRED to single-ended
        # routing -- also 0 routed, 0 failed, and not an error at all.
        global _NO_PAIRS_MATCHED
        _NO_PAIRS_MATCHED = True
        print(f"Error: No differential pairs found matching the patterns!")
        print("  A pair is told by the board's record (docs/circuit-record.md), by names that end in _P/_N, -P/-N, P/N or +/-, "
              "or by names and pins that differ in one sign.")
        print(f"  Patterns provided: {net_names}")
        _write_json_out(json_out, _nothing_to_do_document('no_diff_pairs'))
        if return_results:
            return 0, 0, 0.0, {'results': [], 'all_swap_vias': [], 'exclusion_zone_lines': [], 'boundary_debug_labels': []}
        return 0, 0, 0.0

    # Track which net IDs are part of pairs
    for pair in diff_pairs.values():
        diff_pair_net_ids.add(pair.p_net_id)
        diff_pair_net_ids.add(pair.n_net_id)

    print(f"Found {len(diff_pairs)} differential pair(s)")
    # #1456: a selected net that formed no pair is not routed here; say so
    # rather than dropping it silently.
    _paired = {nm for pair in diff_pairs.values()
               for nm in (pair.p_net_name, pair.n_net_name)}
    _board_names = {n.name for n in pcb_data.nets.values() if n.name}
    _unpaired = [nm for nm in dict.fromkeys(net_names)
                 if nm in _board_names and nm not in _paired]
    if _unpaired:
        print(f"  {len(_unpaired)} selected net(s) formed no pair and are not "
              f"routed: {', '.join(_unpaired[:10])}"
              f"{f' (+{len(_unpaired) - 10} more)' if len(_unpaired) > 10 else ''}")

    # Per-pair polarity-swap policy (#279): only pairs matching
    # --polarity-swap-nets may have their P/N pad nets swapped. No patterns =
    # no swaps (a swap is only harmless when an endpoint can compensate -
    # FPGA generic I/O, polarity-tolerant protocol - so deny by default);
    # '*' restores swap-everything.
    if polarity_swap_nets:
        # A swap relabels the pair's pads and stub copper at one end, so a
        # pair with KiCad-locked copper never swaps (#521: no override, #1261).
        from protected_nets import locked_net_names
        _locked_names = locked_net_names(pcb_data)
        _locked_pairs = []
        # (a literal naming a net or a pair's base names that one: named_net)
        _ps_names = board_net_names(pcb_data)
        _ps_bases = {p.base_name for p in diff_pairs.values()}
        for pair in diff_pairs.values():
            pair.polarity_swap_allowed = any(
                matches_diff_pair_patterns(nname, pair.base_name,
                                           polarity_swap_nets, _ps_names, _ps_bases)
                for nname in (pair.p_net_name, pair.n_net_name) if nname)
            if pair.polarity_swap_allowed and (
                    pair.p_net_name in _locked_names
                    or pair.n_net_name in _locked_names):
                pair.polarity_swap_allowed = False
                _locked_pairs.append(pair.base_name)
        if _locked_pairs:
            print(f"  {len(_locked_pairs)} pair(s) with KiCad-locked copper "
                  f"denied a polarity swap: {', '.join(sorted(_locked_pairs)[:6])}")
        n_allowed = sum(p.polarity_swap_allowed for p in diff_pairs.values())
        print(f"  Polarity swaps allowed for {n_allowed}/{len(diff_pairs)} "
              f"pair(s) (--polarity-swap-nets)")
    else:
        print("  Polarity swaps disabled (no --polarity-swap-nets; pass '*' "
              "to allow all pairs)")

    # Build the net-id list from the diff pairs we found (both halves), so an
    # explicit base name ('/DVI_CK') or a one-sided glob ('*_P') still routes
    # both halves -- resolve_net_ids only matches exact full net names and would
    # drop the unmatched sibling (or a base name that names no net). (issue #120)
    net_ids = []
    seen_net_ids = set()
    for pair in diff_pairs.values():
        for nid, nname in ((pair.p_net_id, pair.p_net_name),
                           (pair.n_net_id, pair.n_net_name)):
            if nid is not None and nid not in seen_net_ids:
                net_ids.append((nname, nid))
                seen_net_ids.add(nid)
    if not net_ids:
        print("No valid nets to route!")
        _write_json_out(json_out, _nothing_to_do_document('no_valid_nets'))
        if return_results:
            return 0, 0, 0.0, {'results': [], 'all_swap_vias': [], 'exclusion_zone_lines': [], 'boundary_debug_labels': []}
        return 0, 0, 0.0
    # #1247: what this call was ASKED to route (both halves of every pair),
    # before the already-connected filter -- the only nets a
    # `--length-match-group auto` group may hold.
    _length_match_scope_ids = {nid for _, nid in net_ids}

    # Flag target pads at/over the board edge before routing, so an unroutable
    # off-board pad reads as a clear warning rather than a silent search failure
    # (issue #195).
    _edge_clear = board_edge_clearance if board_edge_clearance > 0 else clearance
    warn_targets_outside_board(pcb_data, net_ids,
                               edge_margin=_edge_clear + track_width / 2)

    # #1399: --force-reroute. Strip the selected pairs' copper BEFORE the
    # already-connected filter so they re-enter the route set; the originals
    # are kept for custody (a pair whose re-route lands nothing gets them
    # back) and, once replaced, are stripped from the written file.
    force_ripped = {}
    if force_reroute:
        from rip_up_reroute import select_force_reroute_nets
        force_ripped = select_force_reroute_nets(
            pcb_data, net_ids,
            net_name_patterns if net_name_patterns is not None else net_names,
            input_file)
        # A pair re-routes as a pair: when one member qualifies but its
        # partner has copper that does not (protected, plane-owning), the
        # qualifying one stays as it is too.
        _has_copper = ({s.net_id for s in pcb_data.segments}
                       | {v.net_id for v in pcb_data.vias})
        for _pair in diff_pairs.values():
            _pn, _nn = _pair.p_net_id, _pair.n_net_id
            for _mine, _other in ((_pn, _nn), (_nn, _pn)):
                if _mine in force_ripped and _other not in force_ripped \
                        and _other in _has_copper:
                    print(f"--force-reroute: {_pair.base_name}: its partner "
                          f"cannot be ripped (protected or plane-owning); "
                          f"leaving the pair as it is")
                    force_ripped.pop(_mine, None)
        if force_ripped:
            from pcb_modification import bump_copper_epoch
            # exactly the copper selected (held copper is not, #1842)
            _strip = {id(x) for _s, _v in force_ripped.values() for x in list(_s) + list(_v)}
            pcb_data.segments = [s for s in pcb_data.segments if id(s) not in _strip]
            pcb_data.vias = [v for v in pcb_data.vias if id(v) not in _strip]
            bump_copper_epoch(pcb_data)
            print(f"--force-reroute: stripped "
                  f"{sum(len(a) for a, _ in force_ripped.values())} segment(s) / "
                  f"{sum(len(b) for _, b in force_ripped.values())} via(s) from "
                  f"{len(force_ripped)} net(s) for a from-scratch re-route")

    net_ids, _ = filter_already_routed(pcb_data, net_ids, config)
    if not net_ids:
        print("All nets are already fully connected - nothing to route!")
        # #1146: grading an already-routed board against keep-away rules
        # lands here, so the report is emitted on this path too.
        from keep_away import disclose_keep_away
        _ka_done = disclose_keep_away(pcb_data, config)
        _write_json_out(json_out, _nothing_to_do_document(
            'already_connected',
            {'keep_away': _ka_done} if _ka_done is not None else None))
        if return_results:
            return 0, 0, 0.0, {'results': [], 'all_swap_vias': [], 'exclusion_zone_lines': [], 'boundary_debug_labels': [],
                               'keep_away': keep_away_entries(_ka_done)}
        # Pass the board through unchanged so a chained pipeline never loses
        # its output file (#86/#90/#167 -- route.py has had this fallback all
        # along; this early-exit lacked it, so a retry step whose pairs turned
        # out already-connected broke the NEXT step with FileNotFoundError).
        if output_file:
            from pcb_io_utils import passthrough_copy
            if passthrough_copy(input_file, output_file):
                print(f"Wrote unchanged copy to {output_file} (nothing to route)")
        return 0, 0, 0.0

    # Track all segment layer modifications for file output
    all_segment_modifications = []
    # Track all vias added during stub layer swapping
    all_swap_vias = []
    # pair_name -> {'vias': [...], 'stubs': [...]} for bare-pad target swaps, so a
    # failed pair can have its swap undone and be re-routed clean (issue #142).
    bare_pad_swaps = {}
    # Track new stub segments synthesized by bare-pad target swaps
    all_swap_segments = []
    # Track total number of layer swaps applied
    total_layer_swaps = 0

    # Identify which diff pairs we'll be routing BEFORE ordering
    # (Layer swaps must happen before MPS ordering since ordering depends on layers)
    diff_pair_ids_to_route_set = []  # (pair_name, pair) tuples - unordered
    processed_pair_net_ids_early = set()
    for net_name, net_id in net_ids:
        if net_id in diff_pair_net_ids and net_id not in processed_pair_net_ids_early:
            for pair_name, pair in diff_pairs.items():
                if pair.p_net_id == net_id or pair.n_net_id == net_id:
                    diff_pair_ids_to_route_set.append((pair_name, pair))
                    processed_pair_net_ids_early.add(pair.p_net_id)
                    processed_pair_net_ids_early.add(pair.n_net_id)
                    break

    if not diff_pair_ids_to_route_set:
        print("Error: No differential pairs to route!")
        print("  Ensure your net patterns match nets with _P/_N, -P/-N, P/N, or +/- suffixes.")
        _write_json_out(json_out, _nothing_to_do_document('no_diff_pairs'))
        if return_results:
            return 0, 0, 0.0, {'results': [], 'all_swap_vias': [], 'exclusion_zone_lines': [], 'boundary_debug_labels': []}
        return 0, 0, 0.0

    # ----- Fanout DRC pre-check (#242) ------------------------------------
    # A pair whose fanout escape stubs ALREADY pinch their own P/N below clearance
    # (a bga_fanout escape-fan defect) cannot be coupled-routed cleanly: routing it
    # only spreads or relocates the bad copper (a solo source switch silently moves
    # the overlap to another layer). Detect it up front from the existing stub
    # copper, skip the pair entirely (not routed here, and -- by dropping it from
    # the routed-net set -- left as an obstacle and not handed to the single-ended
    # follow-up), and report it. The fanout must be fixed, not routed over.
    from diff_pair_routing import _seg_to_seglist_min_edge as _fanout_edge

    def _fanout_self_overlaps(p_net_id, n_net_id):
        # Match check_drc's seg-seg verdict: it ignores an overlap <= clearance*5%
        # (a coupled escape laid right at the gap dips a hair below clearance at
        # bends but is DRC-clean). Only a REAL violation (e.g. a touching escape
        # fan, edge ~0) should skip the pair.
        thr = config.clearance * 0.95
        p_segs = [s for s in pcb_data.segments if s.net_id == p_net_id]
        n_segs = [s for s in pcb_data.segments if s.net_id == n_net_id]
        if not p_segs or not n_segs:
            return False
        return any(_fanout_edge(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, n_segs)
                   < thr for s in p_segs)

    skipped_bad_fanout = [name for name, pair in diff_pair_ids_to_route_set
                          if _fanout_self_overlaps(pair.p_net_id, pair.n_net_id)]
    # (name, p_net, n_net) for the per-pair JSON reports - captured before the
    # skipped pairs are dropped from the route set.
    skipped_fanout_info = [(name, pair.p_net_name, pair.n_net_name)
                           for name, pair in diff_pair_ids_to_route_set
                           if name in set(skipped_bad_fanout)]
    if skipped_bad_fanout:
        skip_set = set(skipped_bad_fanout)
        skip_net_ids = {nid for name, pair in diff_pair_ids_to_route_set if name in skip_set
                        for nid in (pair.p_net_id, pair.n_net_id)}
        diff_pair_ids_to_route_set = [(n, p) for n, p in diff_pair_ids_to_route_set
                                      if n not in skip_set]
        net_ids = [(nm, nid) for nm, nid in net_ids if nid not in skip_net_ids]
        diff_pair_net_ids = {nid for nid in diff_pair_net_ids if nid not in skip_net_ids}
        print("\n" + "=" * 60)
        print(f"Skipping {len(skipped_bad_fanout)} pair(s): fanout escape stubs already pinch "
              f"their own P/N below clearance ({config.clearance}mm) -- fix the fanout (#242):")
        for n in skipped_bad_fanout:
            print(f"  {n}")
        print("=" * 60)

    # Apply target swaps for swappable-nets feature
    # This swaps net IDs at targets BEFORE routing, so routing sees the swapped configuration
    target_swaps: Dict[str, str] = {}  # pair_name -> swapped_target_pair_name
    target_swap_info: List[Dict] = []  # Info needed to apply swaps to output file
    boundary_debug_labels: List[Dict] = []  # Debug labels for boundary positions
    if swappable_net_patterns and diff_pair_ids_to_route_set:
        from target_swap import apply_target_swaps, generate_debug_boundary_labels, summarize_target_swaps
        from diff_pair_routing import get_diff_pair_endpoints

        swappable_diff_pairs = find_differential_pairs(pcb_data, swappable_net_patterns)
        # Only include pairs that are also being routed (not just in diff_pairs, but in the route set)
        pairs_being_routed = {name for name, pair in diff_pair_ids_to_route_set}
        swappable_pairs = [(name, pair) for name, pair in swappable_diff_pairs.items()
                          if name in pairs_being_routed]
        # A target swap relabels the copper at the swapped targets: a pair
        # with KiCad-locked copper never takes part (#521, #1261).
        from protected_nets import locked_net_names
        _locked_names = locked_net_names(pcb_data)
        _locked_swap = sorted(name for name, pair in swappable_pairs
                              if pair.p_net_name in _locked_names
                              or pair.n_net_name in _locked_names)
        if _locked_swap:
            print(f"  {len(_locked_swap)} pair(s) with KiCad-locked copper "
                  f"excluded from --swappable-nets: {', '.join(_locked_swap[:6])}")
            _ls = set(_locked_swap)
            swappable_pairs = [(name, pair) for name, pair in swappable_pairs
                               if name not in _ls]

        if len(swappable_pairs) >= 2:
            # Generate debug labels if requested (before swaps, so we see original positions)
            if debug_lines and mps_unroll:
                boundary_debug_labels = generate_debug_boundary_labels(
                    pcb_data, swappable_pairs,
                    lambda pair: get_diff_pair_endpoints(pcb_data, pair.p_net_id, pair.n_net_id, config)
                )

            target_swaps, target_swap_info = apply_target_swaps(
                pcb_data, swappable_pairs, config,
                lambda pair: get_diff_pair_endpoints(pcb_data, pair.p_net_id, pair.n_net_id, config),
                use_boundary_ordering=mps_unroll
            )

    # Generate boundary debug labels for all diff pairs if not already generated from swappable pairs
    if debug_lines and mps_unroll and not boundary_debug_labels and diff_pair_ids_to_route_set:
        from target_swap import generate_debug_boundary_labels
        from diff_pair_routing import get_diff_pair_endpoints
        boundary_debug_labels = generate_debug_boundary_labels(
            pcb_data, list(diff_pair_ids_to_route_set),
            lambda pair: get_diff_pair_endpoints(pcb_data, pair.p_net_id, pair.n_net_id, config)
        )

    # Cross-class clearance (PR392): install the per-net class map + routing-side
    # floor on config so BOTH the base obstacle maps and every incremental in-run
    # stamper (partner-leg segs/vias, phase-3 taps) price foreign copper at KiCad's
    # pairwise max(classA, classB). Floor is over the ROUTED nets, the least of
    # their classes', the rest closed to each pair while it routes. Inert when empty.
    config.set_net_clearances(net_clearances, [nid for _, nid in net_ids], net_by_net=True)
    # #498: per-layer .kicad_dru clearance rules, installed engine-side so the
    # GUI inherits them with no wiring (see kicad_dru.install_layer_clearances).
    from kicad_dru import install_layer_clearances, install_track_clearances
    install_layer_clearances(config, layer_clearances, input_file, pcb_data,
                             net_keepouts=True)
    # Track-scoped .kicad_dru rules (#735; raise-only on seg-vs-seg stamps).
    install_track_clearances(config, track_clearances, input_file, pcb_data,
                             routed_net_ids=[nid for _, nid in net_ids])
    # Net-filtered keep-outs: the .kicad_dru `disallow` rules on a named rule
    # area, derived with config.rules (net_keepouts.derive_area_keepouts) and
    # stamped per pair while a bound member routes. Set on every run: the
    # GUI's Differential tab hands each run the same PCBData.
    from net_keepouts import attach as _nk_attach
    _nk_attach(pcb_data, getattr(getattr(config, 'rules', None), 'net_keepouts', None))
    # #1843: a pair built at a gap below a tightened rule area's clearance
    # would break it between P and N (KiCad's rule outranks the pair's gap
    # rule there): it routes around the area, or, where the area lies on its
    # pads' span, at the area's value. Inert without such an area.
    from area_clearance import pair_gap_plan, keepouts_for
    _area_cfg1843 = getattr(config, 'area_clearance', None)
    def _pair_plan_gap(_p):
        if _p.p_net_id in _own_geom:
            return min(g for l, _w, g in _own_geom[_p.p_net_id].layers if l in _routable_layers)
        return (_pair_build_gap(_p, _p.p_net_name, config.diff_pair_gap,
                                config.clearance, announce=False)
                if _per_pair(_p) else config.diff_pair_gap)

    def _pair_plan_width(_p):
        # the width the per-pair geometry below builds the pair at
        if _p.p_net_id in _own_geom:
            return min(w for l, w, _g in _own_geom[_p.p_net_id].layers if l in _routable_layers)
        _cw = (_pair_class_geometry(_p)[0]
               if diff_pair_width_from_class and impedance is None else None)
        return max(_cw if _cw is not None else config.track_width,
                   _pair_geometry_inputs()['wfloor'] if _per_pair(_p) else 0.0)

    _area_plan = pair_gap_plan(
        _area_cfg1843, pcb_data, diff_pair_ids_to_route_set,
        _pair_plan_gap, width_of=_pair_plan_width)
    if _area_plan:
        _extra_ko = keepouts_for(_area_cfg1843, pcb_data, _area_plan)
        if _extra_ko:
            _nk_attach(pcb_data, list(getattr(pcb_data, '_net_keepouts', None) or [])
                       + _extra_ko)
        for _row in _area_plan:
            if _row['how'] == 'widened':
                if _row['value'] is not None:
                    _area_gap_raise[_row['p_net_id']] = max(
                        _row['value'], _area_gap_raise.get(_row['p_net_id'], 0.0))
                if _row['width'] is not None:
                    _area_width_raise[_row['p_net_id']] = max(
                        _row['width'], _area_width_raise.get(_row['p_net_id'], 0.0))
                _per_pair_geometry, _rung_only = True, False
            _short1843 = [_t for _t in (
                (f"gap {_row['gap']:g} mm is below its clearance ({_row['value']:g} mm)"
                 if _row['value'] is not None else None),
                (f"its track is narrower than the track_width minimum "
                 f"({_row['width']:g} mm)" if _row['width'] is not None else None)) if _t]
            _built1843 = [_t for _t in (
                (f"gap {_row['value']:g} mm" if _row['value'] is not None else None),
                (f"track width {_row['width']:g} mm" if _row['width'] is not None else None))
                if _t]
            print(f"  #1843: diff pair {_row['pair']}: rule '{_row['rule']}' in "
                  f"{_row['where']}: {' and '.join(_short1843)} -- "
                  + ("kept out of the area, at its own geometry" if _row['how'] == 'around'
                     else f"the area lies on its pads' span, so it is built at "
                          f"{' and '.join(_built1843)} for the run (its impedance changes)"))
        for _pr, _geom, _prof in _layered.values():
            _own_geom[_pr.p_net_id] = _geom.at_least(
                _area_width_raise.get(_pr.p_net_id, 0.0), _area_gap_raise.get(_pr.p_net_id, 0.0))
            for nid in (_pr.p_net_id, _pr.n_net_id):
                config.net_layer_widths[nid] = {
                    l: w for l, w, _g in _own_geom[_pr.p_net_id].layers}

    # Upfront layer swap optimization: analyze all diff pairs and apply beneficial swaps
    # BEFORE MPS ordering, so ordering sees correct segment layers
    all_stubs_by_layer = {}
    stub_endpoints_by_layer = {}
    if enable_layer_switch and diff_pair_ids_to_route_set:
        # Probe obstacle map so a bare-pad target swap can fan onto an OPEN
        # launch layer rather than blindly the source layer (issue #121: lpddr4
        # DQ_S0's target was fanned to B.Cu, which is 100% blocked by a connector
        # pad wall, while the inner layers right there were empty).
        from diff_pair_routing import centreline_extra_clearance as _cec1729p
        _swap_probe_clearance = _cec1729p(config)
        upto(progress_callback, 0.12)
        if progress_callback:
            progress_callback(0, 0, "Building layer-swap probe obstacle map...")
        swap_probe_obstacles = build_base_obstacle_map(
            pcb_data, config, [nid for _, nid in net_ids], _swap_probe_clearance,
            net_clearances=net_clearances, static_base=True, progress_callback=progress_callback)
        total_layer_swaps, all_stubs_by_layer, stub_endpoints_by_layer = apply_diff_pair_layer_swaps(
            pcb_data, config, diff_pair_ids_to_route_set, diff_pairs,
            can_swap_to_top_layer, all_segment_modifications, all_swap_vias,
            all_swap_segments=all_swap_segments, probe_obstacles=swap_probe_obstacles,
            bare_pad_swaps=bare_pad_swaps
        )

    # NOTE (#508 finding 10): apply_stub_layer_switch already appends each
    # swap via to pcb_data.vias itself -- the re-append loop route.py removed
    # (see its note at the apply_single_ended_layer_swaps call) survived here,
    # putting every pad swap via on the board TWICE (double obstacle stamp,
    # and the board carried one more via than the written file).

    # Skip (and loudly list) nets with <2 pads -- unroutable; do it before ordering.
    net_ids = filter_routable_nets(pcb_data, net_ids)

    # Apply net ordering strategy
    if ordering_strategy == "mps":
        net_ids, mps_layer_swaps = order_nets_mps(
            pcb_data=pcb_data,
            net_ids=net_ids,
            diff_pairs=diff_pairs,
            mps_unroll=mps_unroll,
            bga_exclusion_zones=bga_exclusion_zones,
            mps_reverse_rounds=mps_reverse_rounds,
            crossing_layer_check=crossing_layer_check,
            mps_segment_intersection=mps_segment_intersection,
            mps_layer_swap=mps_layer_swap,
            enable_layer_switch=enable_layer_switch,
            config=config,
            can_swap_to_top_layer=can_swap_to_top_layer,
            all_segment_modifications=all_segment_modifications,
            all_swap_vias=all_swap_vias,
            all_stubs_by_layer=all_stubs_by_layer,
            stub_endpoints_by_layer=stub_endpoints_by_layer,
            verbose=verbose
        )
        total_layer_swaps += mps_layer_swaps

    elif ordering_strategy == "inside_out" and bga_exclusion_zones:
        net_ids = order_nets_inside_out(pcb_data, net_ids, bga_exclusion_zones)

    elif ordering_strategy == "original":
        print("\nUsing original net order (no sorting)")

    # All nets are diff pairs - separate them from any non-diff-pair nets
    diff_pair_ids_to_route, single_ended_nets = separate_nets_by_type(
        net_ids, diff_pairs, diff_pair_net_ids
    )

    # Warn if any single-ended nets were found (they won't be routed)
    if single_ended_nets:
        print(f"\nWarning: Skipping {len(single_ended_nets)} non-differential-pair net(s):")
        for net_name, _ in single_ended_nets[:5]:
            print(f"  {net_name}")
        if len(single_ended_nets) > 5:
            print(f"  ... and {len(single_ended_nets) - 5} more")
        print("  Use route.py for single-ended routing.")

    total_routes = len(diff_pair_ids_to_route)

    # #1503: the pairs matched P to N, each at its tolerance -- a .kicad_dru
    # P/N skew rule's, the explicit override, else the default
    config.intra_pair_tolerances, _intra_src = resolve_intra_pair_tolerances(
        diff_pair_ids_to_route, config, pcb_data, input_file, intra_pair_tolerance)
    # #1869: the lane each matched pair is measured on, when one is asked for
    try:
        from intra_pair_lane import resolve as _resolve_lanes, settle as _settle_lanes
        config.intra_pair_lanes = _resolve_lanes(diff_pair_intra_lane,
                                                 diff_pair_ids_to_route, pcb_data)
        for _xn in ac_xnets:
            _ids = _xn.p_net_ids + _xn.n_net_ids
            _lanes = config.intra_pair_lanes or {}
            # A polarity swap relabels the very endpoints the user pinned.
            # Auto lanes settle on the actual terminals after routing.
            for _m in _xn.members:
                if (_m.polarity_swap_allowed and _m.p_net_id in _lanes
                        and _lanes[_m.p_net_id] != 'auto'):
                    raise ValueError(f"--polarity-swap-nets overlaps the named AC lane "
                                     f"on {_m.base_name}. Exclude it from polarity swaps.")
            if any(i in _lanes for i in _ids) and not all(i in _lanes for i in _ids):
                _missing = ', '.join(pcb_data.nets[i].name for i in _ids if i not in _lanes)
                raise ValueError(f"--ac-couple-match needs lanes for the whole chain. "
                                 f"Missing --diff-pair-intra-lane for {_missing}")
    except ValueError as _lane_err:
        if return_results:
            raise
        print(f"Error: {_lane_err}", file=sys.stderr)
        sys.exit(2)
    # ...on a pair the step matches P to N and no .kicad_dru skew rule binds:
    # KiCad grades such a rule on total copper, so the pair is matched on it
    config.intra_pair_lanes, _lane_ignored, _lane_unmatched = _settle_lanes(
        config.intra_pair_lanes, diff_pair_ids_to_route,
        config.intra_pair_tolerances, _intra_src)
    _pair_name_by_p = {p.p_net_id: n for n, p in diff_pair_ids_to_route}
    for _pid, _why in _lane_ignored.items():
        print(f"Intra-pair lane (#1869): {_pair_name_by_p.get(_pid)} is matched on "
              f"total copper, not on its lane: {_why}")
    if _lane_unmatched:
        print(f"Intra-pair lane (#1869): unused for {len(_lane_unmatched)} pair(s) "
              f"this step does not intra-match ({', '.join(_lane_unmatched[:6])}"
              f"{' ...' if len(_lane_unmatched) > 6 else ''}); a lane takes "
              f"--diff-pair-intra-match")
    # A binding rule on one half keeps the whole AC sum on total copper.
    # This includes a skew group without within_diff_pairs. Read authored
    # rules only, excluding tolerances from any previous route.
    if ac_xnets and diff_pair_intra_lane:
        from check_drc import skew_rule_groups
        from kicad_dru import read_board_length_rules
        _path = input_file or getattr(pcb_data, 'source_path', '')
        _rules, _notes = read_board_length_rules(_path, kinds=('skew',)) if _path else ([], [])
        _groups, _undecided = skew_rule_groups(_path, pcb_data, _rules)
        _bound = {i for _rule, ids in _groups for i in ids}
        for _xn in ac_xnets:
            _ids = _xn.p_net_ids + _xn.n_net_ids
            if _bound.intersection(_ids) or any(i in _lane_ignored for i in _ids):
                for _id in _ids:
                    if config.intra_pair_lanes:
                        config.intra_pair_lanes.pop(_id, None)
                print(f"AC-couple {'+'.join(_xn.base_names)}: a member has a skew rule, "
                      "using total copper for the chain")
    if config.intra_pair_lanes:
        print(f"Intra-pair lane (#1869): {len(config.intra_pair_lanes) // 2} pair(s) "
              f"are matched, recorded and graded on the path between two pads "
              f"({'auto: the two terminals the pair step routes' if 'auto' in config.intra_pair_lanes.values() else 'named'}), "
              f"not on total copper")
    config.skew_graded_net_ids = frozenset(
        nid for _n, p in diff_pair_ids_to_route
        if p.p_net_id in (config.intra_pair_tolerances or {})
        for nid in (p.p_net_id, p.n_net_id))
    _by_rule = sorted({r for _s, r in _intra_src.values() if r})
    if _by_rule and not config.diff_pair_intra_match:
        print(f"Intra-pair matching on for {sum(1 for _s, r in _intra_src.values() if r)} "
              f"pair(s) a .kicad_dru P/N skew rule binds ({', '.join(_by_rule)})"
              + (f", at the override {intra_pair_tolerance}mm" if intra_pair_tolerance is not None
                 else ''))

    results = []
    pad_swaps = []  # List of (pad1, pad2) tuples for nets that need swapping
    successful = 0
    failed = 0
    total_time = 0
    total_iterations = 0

    # Skip routing if requested - just write output with swaps and debug info
    if skip_routing:
        print(f"\n--skip-routing: Skipping actual routing of {total_routes} diff pairs")
        print("Writing output file with swaps and debug labels only...")
        diff_pair_ids_to_route = []
    else:
        print(f"\nRouting {total_routes} differential pair(s)...")
        print("=" * 60)

    # Build base obstacle map once (excludes all nets we're routing)
    all_net_ids_to_route = [nid for _, nid in net_ids]
    print("Building base obstacle map...")
    base_start = time.time()
    # (every map of this step that others are copied from is stamped in bits, #422: nothing is taken out of it again, and
    # what an attempt lays on its copy and lifts is the copy's own)
    base_obstacles = build_base_obstacle_map(pcb_data, config, all_net_ids_to_route,
                                             net_clearances=net_clearances, static_base=True,
                                             progress_callback=progress_callback)
    base_elapsed = time.time() - base_start
    print(f"Base obstacle map built in {base_elapsed:.2f}s")
    # The hybrid legs' fallback base map, built only if a hybrid asks (#1736)
    from routing_context import call_width_leg_base
    pcb_data._call_width_leg_base = call_width_leg_base(
        pcb_data, config, all_net_ids_to_route, net_clearances)
    if debug_memory:
        mem_after_base = get_process_memory_mb()
        print(format_memory_stats("After base obstacle map", mem_after_base, mem_after_base - mem_start))

    # Save original (pre-routing) segment signatures to preserve stubs during sync.
    # Keep the OBJECTS alive too: a bare id() set is only valid while the objects
    # live -- when routing replaces originals and they are garbage-collected,
    # CPython recycles their ids for NEW Segment objects, which sync then wrongly
    # treats as "original" (keeping them AND re-adding them from the results, so
    # the same object sits in pcb_data.segments twice -- the duplicate graph
    # nodes then let the graze prune approve removals that gut the net, #195).
    _original_segments_keepalive = list(pcb_data.segments)
    original_segment_ids = set(id(s) for s in _original_segments_keepalive)
    # #874: same snapshot for vias -- see the note in route.py.
    _original_vias_keepalive = list(pcb_data.vias)
    original_via_ids = set(id(v) for v in _original_vias_keepalive)

    # Build separate base obstacle map with extra clearance for diff pair centerline routing
    # Extra clearance = spacing from centerline to P/N track center, each
    # layer's own (#1729)
    from diff_pair_routing import centreline_extra_clearance as _cec1729
    diff_pair_extra_clearance = _cec1729(config)
    _per_layer = getattr(diff_pair_extra_clearance, 'by_layer', None)
    _per_layer = (" per layer " + ", ".join(f"{_l} {_v:.3f}" for _l, _v in _per_layer.items())
                  if _per_layer else "")
    print(f"Building diff pair obstacle map (extra clearance: "
          f"{diff_pair_extra_clearance:.3f}mm{_per_layer})...")
    if progress_callback:
        progress_callback(0, 0, "Building diff-pair obstacle map...")
    dp_base_start = time.time()
    # (The lift records on the board stay those of `base_obstacles`, here and
    # for each centreline map below: a single net of this step -- a member that
    # did not couple, a casualty -- is routed on that map, and the rows of one
    # stamped wider would take other copper's cells off it.)
    from routing_context import _run_lift_records_kept
    with _run_lift_records_kept(pcb_data):
        diff_pair_base_obstacles = build_base_obstacle_map(
            pcb_data, config, all_net_ids_to_route, diff_pair_extra_clearance,
            net_clearances=net_clearances, static_base=True, progress_callback=progress_callback)
    dp_base_elapsed = time.time() - dp_base_start
    print(f"Diff pair obstacle map built in {dp_base_elapsed:.2f}s")
    if debug_memory:
        mem_after_dp = get_process_memory_mb()
        print(format_memory_stats("After diff pair obstacle map", mem_after_dp, mem_after_dp - mem_start))

    # #435: per-pair impedance geometry. When --track-width / --diff-pair-gap were
    # NOT explicitly given, each pair falls back to its OWN netclass diff_pair_width
    # / diff_pair_gap (not the board Default), so a multi-class board routes every
    # pair to its own controlled-impedance geometry. Build one base obstacle map per
    # DISTINCT (width, gap) so each pair reserves exactly its own coupled channel;
    # block each pair's connector regions on ITS geometry map.
    # #1936: a pair the board sizes layer by layer has a geometry with layers.
    from pair_geometry import PairGeometry, pair_config
    pair_diff_geom = {}                       # {p_net_id: PairGeometry}; EMPTY when
                                              # geometry is explicit (loop stays inert)
    diff_pair_base_obstacles_by_geom = {}     # {PairGeometry: centreline map}
    pair_base_obstacles_by_geom = {}          # ...and the map of its legs, with layers
    _pair_map_builder = None                  # #1742, set below
    _class_geom = {}                          # {p_net_id: PairGeometry its net class states}
    if diff_pair_ids_to_route:
        _global_geom = PairGeometry(round(config.track_width, 4), round(config.diff_pair_gap, 4))
        diff_pair_base_obstacles_by_geom[_global_geom] = diff_pair_base_obstacles
        # Only resolve per-pair geometry when a flag was OMITTED (from_class). When
        # both were explicit, pair_diff_geom stays empty and every pair routes at the
        # global config exactly as before -- no per-pair replace(), byte-identical.
        # #530: ...or when a pair's own NET CLASS clearance sits above the gap.
        # #441 floors the gap at the run clearance because KiCad grades P<->N
        # under the clearance rule; with classes honoured (decision 2) the
        # clearance KiCad applies to a DDMI pair is the DDMI class's, and the
        # old cap-every-class writeback no longer lowers that class to the gap
        # (schoko: 12 pairs routed at gap 0.1 under a 0.125 class -> 177
        # intra-pair clearance violations, 0 before). Floor each pair's gap at
        # max(class clearance of P, of N) through the same per-pair geometry
        # machinery, so the pair reserves and routes its wider channel.
        # #1145: ...or when a .kicad_dru rule binds a pair (`_pair_rule_gap`).
        if _per_pair_geometry or _own_geom:
            _wfloor = _pair_geometry_inputs()['wfloor']
            for _pn, _pair in diff_pair_ids_to_route:
                if _pair.p_net_id in _own_geom:
                    pair_diff_geom[_pair.p_net_id] = _own_geom[_pair.p_net_id]
                    continue
                if not _per_pair(_pair):
                    continue    # (a lattice's rung classes alone switched it on: the call's geometry)
                _cw = _pair_class_geometry(_pair)[0]
                # --impedance derives width per layer, so a netclass width must
                # not override it (#610: from_class now purely means "the flag
                # was omitted", the impedance guard lives here).
                _w = _cw if diff_pair_width_from_class and impedance is None else None
                _ew = _pair_rule_width(_pair, _pn, max(_w if _w is not None else config.track_width, _wfloor))     # (a rule binds last)
                # a rule area's track_width minimum the pair has to pass (#1843)
                _ew = max(_ew, _area_width_raise.get(_pair.p_net_id, 0.0))
                # the gap the --impedance solve above was synced to (#1630)
                _eg = _pair_build_gap(_pair, _pn, config.diff_pair_gap, config.clearance)
                geom = PairGeometry(round(_ew, 4), round(_eg, 4))
                if geom == _global_geom and not (diff_pair_width_from_class
                                                 or diff_pair_gap_from_class):
                    continue    # explicit geometry, nothing raised: stay byte-identical
                pair_diff_geom[_pair.p_net_id] = geom
            # Build one base obstacle map per DISTINCT geometry (dedup; ~1-3 classes).
            for geom in dict.fromkeys(pair_diff_geom.values()):
                if geom not in diff_pair_base_obstacles_by_geom:
                    _pcfg = pair_config(config, geom)
                    _ec = _cec1729(_pcfg)
                    print(f"  #435: building diff obstacle map for "
                          f"{'a geometry by layer' if geom.layers else 'class geometry'} "
                          f"width={geom.width} gap={geom.gap} (extra clearance {_ec:.3f}mm)...")
                    if progress_callback:
                        progress_callback(
                            0, 0, f"Building diff-pair obstacle map "
                                  f"(width {geom.width} / gap {geom.gap})...")
                    with _run_lift_records_kept(pcb_data):
                        diff_pair_base_obstacles_by_geom[geom] = build_base_obstacle_map(
                            pcb_data, _pcfg, all_net_ids_to_route, _ec,
                            net_clearances=net_clearances, static_base=True,
                            progress_callback=progress_callback)
                        if geom.layers:
                            pair_base_obstacles_by_geom[geom] = build_base_obstacle_map(
                                pcb_data, _pcfg, all_net_ids_to_route,
                                net_clearances=net_clearances, static_base=True,
                                progress_callback=progress_callback)
            # {(rule, bound, its mm, why not): {pair: the gap it is built at}}
            _gap_unheld = {}
            for _pn, _pair in diff_pair_ids_to_route if _gap_dr is not None else ():
                _geom = pair_diff_geom.get(_pair.p_net_id, _global_geom)
                _on = {l: g for l, _w, g in _geom.layers}
                for _l in _routable_layers:
                    (_least, _lby), _want, (_most, _mby) = _gap_rules_on(_pair.p_net_id, _pair.n_net_id, _l)
                    _g, _why = _on.get(_l, _geom.gap), 'one gap on every layer'
                    if _g < _least - 1e-4:
                        _gap_unheld.setdefault((_lby, 'min', _least, _why), {})[_pn] = _g
                    if _most is not None and _g > _most + 1e-4:
                        if _pair_build_gap(_pair, _pn, config.diff_pair_gap, config.clearance,
                                           False, True, (_l,)) > _most + 1e-4:
                            _why = 'the least their clearance allows'
                        _gap_unheld.setdefault((_mby, 'max', _most, _why), {})[_pn] = _g
            _unheld_said = [
                f".kicad_dru rule '{_by}': NOT honoured (diff_pair_gap {_f} {_v:g} mm: {len(_its)} pair(s) built "
                f"at {min(_its.values()):g} mm, {_why}: {', '.join(list(_its)[:6])})"
                for (_by, _f, _v, _why), _its in sorted(_gap_unheld.items())]
            for _line in _unheld_said:
                print(f"  {_line}; KiCad will still enforce it")
            from design_rules import refuse_strictly
            refuse_strictly(_unheld_said)
            if len(set(pair_diff_geom.values())) > 1:
                print(f"  #435: {len(diff_pair_base_obstacles_by_geom)} distinct diff-pair "
                      f"geometries across {len(pair_diff_geom)} pair(s).")
            _rec_ohms = impedance if impedance is not None else _declared_impedance
            if _rec_ohms is not None and pair_diff_geom:
                # #1630: the declaration records the gap each pair is BUILT at
                from protected_nets import note_impedance_specs
                _built_specs = {}
                for _pn, _pair in diff_pair_ids_to_route:
                    _geom = pair_diff_geom.get(_pair.p_net_id)
                    if _geom is not None and abs(_geom.gap - diff_pair_gap) > 1e-9:
                        for _nm in (_pair.p_net_name, _pair.n_net_name):
                            _built_specs[_nm] = {
                                'ohms': _rec_ohms, 'differential': True,
                                'pair_gap': _geom.gap,
                                'coplanar_gap': coplanar_gap or 0.0,
                                'applied': _applied}
                            if impedance is None:
                                _built_specs[_nm]['declare_only'] = True
                if _built_specs:
                    note_impedance_specs(_built_specs)

        # Block connector regions upfront, each on ITS geometry map with ITS config
        # (global map when geometry is explicit -- pair_diff_geom empty)
        # (vias span all layers, so connector regions must be blocked before routing).
        print(f"Blocking connector regions for {len(diff_pair_ids_to_route)} diff pair(s)...")

        # Each pair's connector regions, kept for the hybrid escape's leg map
        # (`build_diff_pair_leg_obstacles`): a hybrid pair's terminal legs
        # drop their own escape vias, and a via there seals a pair not yet
        # routed off its pads.
        _launch_via_cells = {}

        def _block_connector_regions(only_geom=None, dp_map=None):
            for pair_name, pair in diff_pair_ids_to_route:
                geom = pair_diff_geom.get(pair.p_net_id, _global_geom)
                if only_geom is not None and geom != only_geom:
                    continue
                _dp_map = dp_map if dp_map is not None else diff_pair_base_obstacles_by_geom[geom]
                _pcfg = config if geom == _global_geom else pair_config(config, geom)
                _cells = (_launch_via_cells.setdefault((pair.p_net_id, pair.n_net_id), [])
                          if dp_map is None else None)
                connector_info = get_diff_pair_connector_regions(pcb_data, pair, _pcfg)
                if connector_info:
                    for end in ('src', 'tgt'):
                        dir_x, dir_y = connector_info[f'{end}_dir']
                        # Synthesized (bare-pad) directions may be flipped by the
                        # router, so block the connector region on both sides
                        signs = (1, -1) if connector_info[f'{end}_dir_synthesized'] else (1,)
                        # (from the end of the pads, where the pair sets out)
                        for sign, to_end in zip(signs, connector_info[f'{end}_reach']):
                            add_connector_region_via_blocking(
                                _dp_map,
                                connector_info[f'{end}_center'][0] + dir_x * sign * to_end,
                                connector_info[f'{end}_center'][1] + dir_y * sign * to_end,
                                dir_x * sign, dir_y * sign,
                                connector_info[f'{end}_setback'], connector_info['spacing_mm'], _pcfg,
                                cells_out=_cells
                            )
        _block_connector_regions()
        pcb_data._pair_launch_via_cells = {k: v for k, v in _launch_via_cells.items() if v}

        def _pair_map_builder(narrow_config, geom):
            """#1742: the base centreline map of a pair narrowed to fit, built
            as its geometry's map is -- stamped at the narrowed widths, with
            the same connector regions blocked."""
            with _run_lift_records_kept(pcb_data):
                dp_map = build_base_obstacle_map(
                    pcb_data, narrow_config, all_net_ids_to_route,
                    _cec1729(narrow_config), net_clearances=net_clearances, static_base=True)
            _block_connector_regions(only_geom=geom, dp_map=dp_map)
            return dp_map

        # THE SIZES THAT A PAIR'S NET CLASS STATES. The width and the gap of a
        # call stand for the Default class, as its --clearance does (--impedance
        # solves widths of its own). Such a pair is laid at the call's with all
        # the others, and then at these (`diff_pair_loop.at_class_sizes`).
        if impedance is None and _pair_geometry_inputs()['classes']:
            from list_nets import classes_that_ask_more
            _asked = {n: _r['diff_pair'][0] for _r in classes_that_ask_more(
                input_file, {_p.p_net_id: _p.p_net_name for _n, _p in diff_pair_ids_to_route}, 'diff_pair').values() for n in _r['nets']}
            for _pn, _pair in diff_pair_ids_to_route:
                if _pair.p_net_name in _asked and _pair.p_net_id not in _own_geom:
                    _w = max(config.rule_width_bounds(n, l, _asked[_pair.p_net_name]) for n in (_pair.p_net_id, _pair.n_net_id) for l in layers)
                    _w = _pair_rule_width(_pair, _pn, max(_w, _pair_geometry_inputs()['wfloor']), announce=False)
                    _geom = PairGeometry(round(max(_w, _area_width_raise.get(_pair.p_net_id, 0.0)), 4), round(_pair_build_gap(
                        _pair, _pn, config.diff_pair_gap, config.clearance, announce=False, of_class=True), 4))
                    if _geom != pair_diff_geom.get(_pair.p_net_id, _global_geom):
                        _class_geom[_pair.p_net_id] = _geom

    # Get ALL unrouted nets in the PCB for stub proximity costs
    all_unrouted_net_ids = sorted(set(get_all_unrouted_net_ids(pcb_data)))
    print(f"Found {len(all_unrouted_net_ids)} unrouted nets in PCB for stub proximity")

    # Get exclusion zone lines for User.5 if debug_lines is enabled
    exclusion_zone_lines = []
    if debug_lines:
        all_unrouted_stubs = get_stub_endpoints(pcb_data, list(all_unrouted_net_ids))
        all_chip_pads = get_chip_pad_positions(pcb_data, list(all_unrouted_net_ids))
        all_proximity_points = all_unrouted_stubs + all_chip_pads
        exclusion_zone_lines = draw_exclusion_zones_debug(config, all_proximity_points)
        print(f"Will draw {len(config.bga_exclusion_zones)} BGA zones and {len(all_proximity_points)} stub/pad proximity circles on User.5")

    # Find GND net ID for GND via obstacle tracking (if GND vias enabled).
    # Match the GND family robustly ('/GND', 'GNDA', 'DGND', ... all count),
    # not a literal 'GND' that silently disabled --gnd-vias on most boards (#379).
    gnd_net_id = None
    # #1842: JSON_SUMMARY['via_span']['gnd_return_vias'] -- what a via-span
    # step did with the pairs' GND return vias
    _gnd_span1842 = 'laid' if config.gnd_via_enabled else 'off'
    if config.gnd_via_enabled:
        gnd_net_id, gnd_net_name = resolve_gnd_net_id(pcb_data)
        _gnd_off_span = False
        if gnd_net_id and config.via_span:
            # #1842: a return via must reach the pair's reference plane. Under
            # a span it is laid only when a pour of the GND net is on a layer
            # the span has; a via that stops short of its plane is not laid.
            _gnd_on = sorted({l for z in (getattr(pcb_data, 'zones', None) or [])
                              if z.net_id == gnd_net_id
                              for l in ([z.layer] if getattr(z, 'layer', None) else [])}
                             & set(config.via_span))
            if not _gnd_on:
                print(f"GND return vias NOT placed: no '{gnd_net_name}' pour is on a "
                      f"layer of the via span {config.via_span[0]}-{config.via_span[-1]}, "
                      f"so a {config.via_span_type} via would not reach the plane")
                config.gnd_via_enabled = False
                gnd_net_id = None
                _gnd_off_span = True
                _gnd_span1842 = (f"not laid: no '{gnd_net_name}' pour on a layer of "
                                 f"{config.via_span[0]}-{config.via_span[-1]}")
        if gnd_net_id:
            print(f"GND net: '{gnd_net_name}' (id {gnd_net_id}) "
                  f"(GND vias will be added as obstacles)")
            # Split-ground board: each pair returns to ITS OWN domain, so say so
            # once here rather than per pair (#489 §5).
            from net_queries import describe_ground_domains
            _dom_note = describe_ground_domains(pcb_data)
            if _dom_note:
                print(_dom_note)
        elif not _gnd_off_span:
            cands = gnd_candidate_names(pcb_data)
            hint = f" Candidate nets: {', '.join(cands)}." if cands else ""
            print(f"WARNING: --gnd-vias is enabled but no GND net was found; "
                  f"GND return vias will NOT be placed.{hint}")
            _gnd_span1842 = 'not laid: no GND net'

    # Pre-compute net obstacles for caching (speeds up per-route setup)
    print("Pre-computing net obstacle cache...")
    cache_start = time.time()
    net_obstacles_cache = precompute_all_net_obstacles(
        pcb_data, list(all_unrouted_net_ids), config,
        extra_clearance=0.0, diagonal_margin=defaults.DIAGONAL_MARGIN
    )
    cache_time = time.time() - cache_start
    print(f"Net obstacle cache built in {cache_time:.2f}s ({len(net_obstacles_cache)} nets)")
    if debug_memory:
        mem_after_cache = get_process_memory_mb()
        cache_size = estimate_net_obstacles_cache_mb(net_obstacles_cache)
        print(format_memory_stats("After net obstacles cache", mem_after_cache, mem_after_cache - mem_start))
        print(f"[MEMORY]   Cache estimated size: {cache_size:.1f} MB for {len(net_obstacles_cache)} nets")

    # Build working obstacle map (base + all nets) for incremental updates
    working_obstacles = build_working_obstacle_map(base_obstacles, net_obstacles_cache)
    working_obstacles.shrink_to_fit()
    if debug_memory:
        mem_after_working = get_process_memory_mb()
        print(format_memory_stats("After working obstacle map", mem_after_working, mem_after_working - mem_start))

    # Create routing state object to hold all shared state
    state = create_routing_state(
        pcb_data=pcb_data,
        config=config,
        all_net_ids_to_route=all_net_ids_to_route,
        base_obstacles=base_obstacles,
        diff_pair_base_obstacles=diff_pair_base_obstacles,
        diff_pair_extra_clearance=diff_pair_extra_clearance,
        gnd_net_id=gnd_net_id,
        all_unrouted_net_ids=all_unrouted_net_ids,
        total_routes=total_routes,
        enable_layer_switch=enable_layer_switch,
        debug_lines=debug_lines,
        target_swaps=target_swaps,
        target_swap_info=target_swap_info,
        single_ended_target_swaps={},  # Not used for diff pairs
        single_ended_target_swap_info=[],
        all_segment_modifications=all_segment_modifications,
        all_swap_vias=all_swap_vias,
        total_layer_swaps=total_layer_swaps,
        net_obstacles_cache=net_obstacles_cache,
        working_obstacles=working_obstacles,
        cancel_check=cancel_check,
        progress_callback=progress_callback,
    )
    # #435: per-pair impedance geometry + per-(width,gap) base obstacle maps, read
    # by route_diff_pairs to route each pair at its own netclass geometry. Attached
    # post-hoc (RoutingState is a plain dataclass) so no signature churn; the loop
    # reads them via getattr and is inert when unset.
    state.pair_diff_geom = pair_diff_geom
    state.diff_pair_base_obstacles_by_geom = diff_pair_base_obstacles_by_geom
    state.pair_base_obstacles_by_geom = pair_base_obstacles_by_geom
    state.pair_map_builder = _pair_map_builder
    state.global_pair_geom = PairGeometry(round(config.track_width, 4), round(config.diff_pair_gap, 4))
    # #1747: a pair narrowed to fit narrows its gap toward the impedance
    # target, down to the gap its own clearance allows
    state.pair_narrow_target = _narrow_target if layer_widths else None
    state.pair_gap_floors = {}
    if state.pair_narrow_target:
        for _pn, _pair in diff_pair_ids_to_route:
            state.pair_gap_floors[_pair.p_net_id] = _pair_build_gap(
                _pair, _pn, config.diff_pair_gap, config.clearance, announce=False,
                floor_only=True)

    # Create local aliases for frequently-used state fields
    routed_net_ids = state.routed_net_ids
    routed_net_paths = state.routed_net_paths
    routed_results = state.routed_results
    diff_pair_by_net_id = state.diff_pair_by_net_id
    track_proximity_cache = state.track_proximity_cache

    # BGA proximity costs live in the track-proximity cache under a reserved
    # key (soft-knobs review B1): stamped into the base map they were wiped
    # by prepare_obstacles_inplace's clear_stub_proximity before EVERY
    # single-ended net, so the knob silently no-op'd in the most common path.
    # The cache is re-merged on every prepare in every path (single-ended,
    # diff pair, Phase 3 via the working-map clone).
    from obstacle_costs import compute_bga_proximity_cost_cells, BGA_PROXIMITY_CACHE_KEY
    # #585 item 4: proximity fields for EVERY fine-pitch package (BGA/QFN/QFP)
    # with pad-count-scaled radii; the hard zones stay BGA-only.
    from routing_common import package_proximity_zones
    if env_knobs.PACKAGE_PROXIMITY:
        config.package_proximity_zones = package_proximity_zones(
            pcb_data, config.bga_proximity_radius)
    _bga_cells = compute_bga_proximity_cost_cells(config, len(config.layers))
    if len(_bga_cells):
        track_proximity_cache[BGA_PROXIMITY_CACHE_KEY] = _bga_cells

    # (...and so does what the nets to come pay for a pair across their way)
    from obstacle_costs import LINKS_TO_COME_KEY, links_to_come
    _links = links_to_come(pcb_data, config, [(_p.p_net_id, _p.n_net_id) for _n, _p in diff_pair_ids_to_route], base_obstacles)
    if len(_links):
        track_proximity_cache[LINKS_TO_COME_KEY] = _links

    # Congestion-aware soft costs (#424 Phase D): all-layer copper-density
    # field under a second reserved cache key; env-gated (KICAD_CONGESTION_
    # COST=0 default off). Vias in hot cells pay via_proximity_cost x the
    # cell cost via the Rust via branch.
    from congestion_field import register_congestion_field
    register_congestion_field(pcb_data, config, track_proximity_cache)
    # Plane fragility (#424/#466), as route.py prices it: a pair crossing a
    # pour neck severs the plane like any track. Static -- the diff engine
    # has no commit hooks to keep the dynamic field current.
    from plane_fragility import register_plane_fragility
    register_plane_fragility(pcb_data, config, track_proximity_cache,
                             dynamic=False)

    # History congestion (#590): fresh per-cell conflict field for this call.
    from history_congestion import reset_history
    reset_history(config)
    layer_map = state.layer_map
    reroute_queue = state.reroute_queue
    polarity_swapped_pairs = state.polarity_swapped_pairs
    rip_and_retry_history = state.rip_and_retry_history
    ripup_success_pairs = state.ripup_success_pairs
    rerouted_pairs = state.rerouted_pairs
    remaining_net_ids = state.remaining_net_ids
    results = state.results
    pad_swaps = state.pad_swaps

    route_index = 0

    # Route differential pairs
    upto(progress_callback, 0.82, 1)
    dp_successful, dp_failed, dp_time, dp_iterations, route_index = route_diff_pairs(
        state, diff_pair_ids_to_route
    )
    successful += dp_successful
    failed += dp_failed
    total_time += dp_time
    total_iterations += dp_iterations

    # ----- Bare-pad target swap fallback (issue #142) ---------------------
    # A bare-pad target swap fans a surface connector pad onto an inner layer
    # via a synthesized short stub. For some geometries that stub pins the pair
    # into a forced P/N crossing, so the pair FAILS to route -- yet the very
    # same pair routes cleanly straight to the bare pads with a plain via.
    # Detect those failures, undo the swap (drop the synthesized vias + stubs),
    # and re-route the affected pairs once.
    retry_bare_pad = [
        (pair_name, pair)
        for pair_name, pair in diff_pair_ids_to_route
        if pair_name in bare_pad_swaps
        and not (pair.p_net_id in routed_results and pair.n_net_id in routed_results)
        and not (pair.p_net_id in state.diff_pair_single_ended_nets
                 or pair.n_net_id in state.diff_pair_single_ended_nets)
    ]
    if retry_bare_pad:
        print("\n" + "=" * 60)
        print(f"Retrying {len(retry_bare_pad)} pair(s) without bare-pad target swap "
              f"(swap pinned a P/N crossing): "
              + ", ".join(name for name, _ in retry_bare_pad))
        print("=" * 60)

        def _drop(obj_list, doomed):
            doomed_ids = set(id(o) for o in doomed)
            obj_list[:] = [o for o in obj_list if id(o) not in doomed_ids]

        # The synthesized via/stub live on the pair's OWN nets, which are excluded
        # from the obstacle maps while that pair routes - so dropping them from
        # pcb_data (which reverts the pair's endpoints to the bare pads) is enough;
        # no obstacle-map rebuild is needed.
        for pair_name, _pair in retry_bare_pad:
            info = bare_pad_swaps.pop(pair_name)
            _drop(pcb_data.vias, info['vias'])
            _drop(all_swap_vias, info['vias'])
            _drop(pcb_data.segments, info['stubs'])
            _drop(all_swap_segments, info['stubs'])

        rb_s, rb_f, rb_t, rb_i, route_index = route_diff_pairs(state, retry_bare_pad)
        # The retried pairs were already tallied as failures in the first pass;
        # move any that now route from the failed column to the success column.
        successful += rb_s
        failed -= rb_s
        total_time += rb_t
        total_iterations += rb_i

    upto(progress_callback, 0.87)
    # Run reroute loop for nets that were ripped during diff pair routing
    rq_successful, rq_failed, rq_time, rq_iterations, route_index = run_reroute_loop(
        state, route_index_start=route_index,
        cancel_check=cancel_check, progress_callback=progress_callback,
        failed_so_far=failed
    )
    successful += rq_successful
    failed += rq_failed
    total_time += rq_time
    total_iterations += rq_iterations

    # #806: content audit of the working map at the point its in-run consumers
    # (a ripped victim's reroute, a terminal restore) have just used it --
    # BEFORE sync_pcb_data_segments recomputes every routed net's entry at the
    # end and hides whatever the loops left stale. Env-gated, prints only.
    if env_knobs.OBSTACLE_AUDIT:
        from obstacle_cache import run_obstacle_content_audit
        run_obstacle_content_audit(state.working_obstacles,
                                   state.net_obstacles_cache, pcb_data, config,
                                   label="route_diff pre-sync")

    # ----- Casualties-only final reconciliation (depth 1) -------------------
    # Nets ripped during diff-pair routing whose reroute never landed used to
    # ship at ZERO copper with no custody. Restore-first: verify actually
    # broken, restore the original geometry (collision-aware - never leaves
    # restored copper colliding with newly routed copper), then re-route the
    # still-broken with the restored copper as obstacles. Engine-side, so the
    # GUI inherits it. No-op when no casualties occurred.
    from diff_pair_custody import (run_casualty_reconcile, audit_pair_members,
                                   build_pair_reports, deferred_reasons_text,
                                   run_single_ended_member_fallback)
    casualty_summary = run_casualty_reconcile(
        state, progress_callback=progress_callback, cancel_check=cancel_check,
        input_ids=original_segment_ids | original_via_ids)
    _recovered = (len(casualty_summary['restored'])
                  + len(casualty_summary['rerouted']))
    if _recovered:
        # Each recovered casualty was tallied failed when its reroute failed;
        # move it back to the success column.
        successful += _recovered
        failed = max(0, failed - _recovered)

    # ----- The pairs that stood shut in at their turn, once more ------------
    from diff_pair_loop import give_way, make_room
    upto(progress_callback, 0.93)
    if progress_callback:
        progress_callback(0, 0, "Pairs without a coupled way, and the nets they shut in...")
    successful += make_room(state)
    # ----- The pairs whose net class states their sizes, now at those --------
    if _class_geom:
        from diff_pair_loop import at_class_sizes
        if progress_callback:
            progress_callback(0, 0, "Pairs at the width and gap of their net class...")
        at_class_sizes(state, diff_pair_ids_to_route, _class_geom)
    # ----- A pair that keeps another net from its only way ------------------
    # ...is taken up again, and its two nets go to the fallback below: a net it
    # shuts in ships open.
    successful -= give_way(state, diff_pair_ids_to_route)

    # ----- Single-ended member fallback (Class 2: BOTH members) -------------
    # Pairs with NO coupled result (deferred to "the single-ended follow-up",
    # or hard-failed) used to leave the diff step with neither member
    # attempted -- relying on a downstream route.py pass that a chain/GUI run
    # may not have, and under which one member could route while the other
    # was silently dropped (ulx3s FPDI_D1+). Attempt BOTH members single-ended
    # here (no rip-up; failures stay honestly listed for the downstream pass).
    # Engine-side, so the GUI diff tab inherits it.
    se_fallback_summary = run_single_ended_member_fallback(
        state, diff_pair_ids_to_route, all_net_ids_to_route, net_clearances)
    # #1742: a pair the fallback routed single-ended because no coupled
    # route fit at its layer widths is tried coupled once more, narrowed to
    # fit, in place of its own fallback copper (put back if none is found)
    from diff_pair_loop import couple_fallback_pairs_narrowed, couple_uncoupled_hybrids
    successful += couple_fallback_pairs_narrowed(state, diff_pair_ids_to_route,
                                                 se_fallback_summary)
    # #1055: a pair the hybrid escape left uncoupled is tried coupled once
    # more, under the polarity crossover's second search, in place of its
    # hybrid copper (put back exactly when no coupled, complete route is found)
    # -- and then with one end's legs in the other order
    couple_uncoupled_hybrids(state, diff_pair_ids_to_route,
                             input_keys=(_input_seg_keys1679, _input_via_keys1055),
                             bare_pad_swaps=bare_pad_swaps)
    # A pair coupled with its legs in the other order ships the mirrored legs
    # as a result of their own: written, and cleaned, as this run's copper,
    # while the sync and the length measures keep reading them as the pair's
    # stubs, as they read the input's legs they replace. The legs as laid
    # leave the output with the cleanup's input strip below. A bare-pad target
    # swap it lifted ships no more (as the #142 retry above drops one).
    _hand_strip_segs, _hand_strip_vias = [], []
    for _sw in getattr(state, 'hand_swaps', None) or ():
        results.append({'new_segments': list(_sw['add_segs']),
                        'new_vias': list(_sw['add_vias']), 'hand_legs': _sw['pair']})
        original_segment_ids.update(id(_s) for _s in _sw['add_segs'])
        original_via_ids.update(id(_v) for _v in _sw['add_vias'])
        _hand_strip_segs.extend(_sw['strip_segs'])
        _hand_strip_vias.extend(_sw['strip_vias'])
        if _sw.get('bare_pad'):
            _gone = {id(_x) for _x in list(_sw['bare_pad']['stubs'])
                     + list(_sw['bare_pad']['vias'])}
            all_swap_segments[:] = [_s for _s in all_swap_segments if id(_s) not in _gone]
            all_swap_vias[:] = [_v for _v in all_swap_vias if id(_v) not in _gone]
            bare_pad_swaps.pop(_sw['pair'], None)

    # Report the nets left single-ended (state.diff_pair_single_ended_nets),
    # grouped by WHY (#1764): a pair's far terminals peeled off its coupled
    # chain (issue #121) or an electrically short pair is left for the
    # all-nets route.py by design; a pair whose coupled route FAILED should be
    # coupled, and route.py would de-pair it (#1399), so it is pointed at a
    # route_diff --force-reroute retry instead. Printed after the step's own
    # single-ended fallback and narrowed coupling, so it says what they did
    # rather than promising a command whose outcome is not known yet.
    from diff_pair_custody import (single_ended_followup_reasons,
                                   single_ended_followup_lines,
                                   _member_connected)
    _followup_reasons = single_ended_followup_reasons(
        state, diff_pair_ids_to_route)
    _followup_open = {nm for nid, nm in state.diff_pair_single_ended_nets.items()
                      if not _member_connected(pcb_data, nid)}
    from diff_pair_loop import width_holds_text
    _followup_held = {nm: width_holds_text(state.pair_diagnostics.get(_pn, {}).get('width_held') or ())
                      for _pn, _pr in diff_pair_ids_to_route for nm in (_pr.p_net_name, _pr.n_net_name)}
    for _line in single_ended_followup_lines(_followup_reasons, _followup_open,
                                             se_fallback_summary, _followup_held):
        print(_line)

    # Apply length matching if configured
    _length_match_report = {}
    if length_match_groups:
        run_length_matching(routed_results, length_match_groups, config, pcb_data,
                            scope_net_ids=_length_match_scope_ids,
                            report=_length_match_report)

    # #1869: an `auto` lane is the two terminals the pair step routed
    if config.intra_pair_lanes:
        from intra_pair_lane import AUTO as _AUTO1869, resolve_auto as _resolve_auto_lanes
        _was_auto = {_p for _p, _v in config.intra_pair_lanes.items() if _v == _AUTO1869}
        config.intra_pair_lanes, _lane_unset = _resolve_auto_lanes(
            config.intra_pair_lanes, diff_pair_ids_to_route, routed_results, pcb_data)
        for _pid, _why in _lane_unset.items():
            _lane_ignored[_pid] = _why
            print(f"Intra-pair lane (#1869): {_pair_name_by_p.get(_pid)} is matched "
                  f"on total copper: {_why}")
        for _n, _p in diff_pair_ids_to_route:
            _lp = (config.intra_pair_lanes or {}).get(_p.p_net_id)
            _ln = (config.intra_pair_lanes or {}).get(_p.n_net_id)
            if _p.p_net_id in _was_auto and _lp and _ln:
                print(f"Intra-pair lane (#1869): {_n} auto lane {_lp[0]} - {_lp[1]} "
                      f"and {_ln[0]} - {_ln[1]}, the terminals the pair step routed")

    # Apply intra-pair P/N length matching if configured
    intra_pair_reports = []
    if config.intra_pair_tolerances:
        print("\n" + "=" * 60)
        print("Intra-pair P/N length matching")
        print("=" * 60)

        # AC-coupled (XNet) member pairs are matched end-to-end below, not
        # per-side; skip them here so the two passes don't fight
        # (double-meander). Gated on the flag so intra-pair behavior is
        # unchanged when --ac-couple-match is off.
        xnet_member_p_net_ids = set()
        if config.ac_couple_match:
            for _xn in ac_xnets:
                for _m in _xn.members:
                    xnet_member_p_net_ids.add(_m.p_net_id)
        # #766: drive off the PAIR LIST, not the shape of routed_results. The
        # old loop required each result to carry `is_diff_pair` + `p_net_id`,
        # which the direct-hybrid escape does not stamp -- so a hybrid-routed
        # pair was skipped without printing anything, and its P/N skew shipped
        # unmeasured while the run reported the pair routed.
        intra_pair_reports = run_intra_pair_matching(
            diff_pair_ids_to_route, routed_results, config, pcb_data,
            skip_p_net_ids=xnet_member_p_net_ids,
            pair_geom=getattr(state, 'pair_diff_geom', None))
        # The verdict line is printed once the board is final and each
        # status has been re-read off the shipped copper (#1303, below).

    # Apply end-to-end AC-coupled (XNet) length matching if configured (#196).
    # Runs AFTER group + intra-pair matching; for its member pairs it supersedes
    # per-side intra-pair (skipped above) by matching the concatenated P vs N path
    # and placing the compensating meanders on whichever segment has room.
    ac_coupled_summary = []
    if config.ac_couple_match and ac_xnets:
        from length_matching import apply_ac_coupled_length_matching
        print("\n" + "=" * 60)
        print("End-to-end AC-coupled diff-pair length matching (#196)")
        print("=" * 60)
        for _xn in ac_xnets:
            from intra_pair_lane import lane_pins
            _pins = {pcb_data.nets[i].name: lane_pins(config, pcb_data, i)
                     for i in _xn.p_net_ids + _xn.n_net_ids}
            if not all(_pins.values()):
                if any(_pins.values()):
                    print("  AC-couple: no auto lane for "
                          + ', '.join(k for k, v in _pins.items() if not v)
                          + ". Using total copper for the whole chain.")
                _pins = None
            _acr = apply_ac_coupled_length_matching(
                _xn, routed_results, config, pcb_data,
                pair_diagnostics=state.pair_diagnostics, pads=_pins,
                original_segment_ids=original_segment_ids,
                original_via_ids=original_via_ids | {id(v) for v in all_swap_vias})
            # #1799: the pass's own verdict; re-read off the shipped copper
            # below (regrade_ac_chains), as the per-pair records are.
            ac_coupled_summary.append({
                'nets': "+".join(_xn.base_names),
                'skew_mm': _acr['skew_mm'],
                'tolerance_mm': _acr['tolerance_mm'],
                'status': _acr['status'], 'reason': _acr['reason'],
                'bridges': _xn.bridge_refs,
                **({'pads': _pins} if _pins else {}),
                'p_nets': [pcb_data.nets[i].name for i in _xn.p_net_ids],
                'n_nets': [pcb_data.nets[i].name for i in _xn.n_net_ids],
            })

    # #1842: every via a via-span step laid joins the span, whichever site
    # built it (the map each was placed on was the span's)
    if config.via_span:
        from via_span import apply_span as _apply_span1842
        # (legs taken in the other order keep their vias' own kind)
        _retyped1842 = (sum(_apply_span1842(_r.get('new_vias'), config)
                            for _r in results
                            if isinstance(_r, dict) and not _r.get('hand_legs'))
                        + _apply_span1842(all_swap_vias, config))
        if _retyped1842:
            print(f"  Via span: {_retyped1842} via(s) laid by a through-via site "
                  f"written as {config.via_span_type} {config.via_span[0]}-"
                  f"{config.via_span[-1]}")

    # Sync pcb_data with length-matched segments
    # Stub layer-swap vias ride all_swap_vias, not any result's new_vias, and
    # the writer emits them -- so to the sync they are originals (see route.py).
    # Dropping them severs every layer-swapped leg from its pad in pcb_data, and
    # the dead-end sweep that runs next then trims the whole leg off the board.
    sync_pcb_data_segments(pcb_data, routed_results, original_segment_ids, state, config,
                           original_via_ids=(original_via_ids
                                             | {id(v) for v in all_swap_vias}))

    # #521's protection noting moved below the copper measure (#1303): a pair
    # is protected only when the copper it ships is coupled.

    if ac_coupled_summary:
        from ac_rematch import reading
        for row in ac_coupled_summary:
            row['after_match'] = reading(pcb_data, row)

    # ----- --force-reroute custody (#1399) ---------------------------------
    # A stripped pair whose re-route landed NO copper gets its ORIGINAL back
    # (same objects), so a failed re-route never costs a working route; a
    # stale copy that would now short copper routed into its corridor this
    # run is refused instead (#134). Every original NOT restored is stale in
    # the input file and goes to the writer's strip list below.
    force_stale_segs, force_stale_vias = [], []
    if force_ripped:
        from rip_up_reroute import partition_force_restores
        _fr_new_copper = set()
        for _r in results:
            _fr_new_copper.update(_s.net_id for _s in _r.get('new_segments') or [])
            _fr_new_copper.update(_v.net_id for _v in _r.get('new_vias') or [])
        _fr_ids, _fr_refused_ids = partition_force_restores(
            force_ripped, pcb_data, config.clearance,
            skip_net_ids=_fr_new_copper, config=config)

        def _fr_name(_nid):
            return (pcb_data.nets[_nid].name
                    if _nid in pcb_data.nets else str(_nid))
        if _fr_ids:
            from pcb_modification import bump_copper_epoch
            bump_copper_epoch(pcb_data)
            print(f"--force-reroute: re-route produced no copper for "
                  f"{len(_fr_ids)} net(s); ORIGINAL copper restored: "
                  f"{', '.join(_fr_name(_n) for _n in _fr_ids[:6])}"
                  f"{', ...' if len(_fr_ids) > 6 else ''}")
        if _fr_refused_ids:
            print(f"--force-reroute: restore SKIPPED for {len(_fr_refused_ids)} "
                  f"net(s) -- the saved copper would short copper routed into "
                  f"its corridor this run; left unrouted (#134): "
                  f"{', '.join(_fr_name(_n) for _n in _fr_refused_ids[:6])}"
                  f"{', ...' if len(_fr_refused_ids) > 6 else ''}")
        for _nid, (_fsegs, _fvias) in force_ripped.items():
            if _nid in _fr_ids:
                continue
            force_stale_segs.extend(_fsegs)
            force_stale_vias.extend(_fvias)

    # ----- Post-route cleanup (#215): the ONE shared pipeline ---------------
    # Same passes, ordering and strip plumbing as route.py's single-ended
    # cleanup (cleanup_pipeline.py), scoped to the diff-pair nets so other
    # copper is untouched. snap/phantom/neck are off for parity with this
    # front's historical pass set. octolinear IS enabled (deliberately, #318):
    # its re-bend keeps the anchor endpoints coincident and its clears() gate
    # includes the partner net, so a grazing terminal jog the prune must now
    # KEEP (tightened coincidence gate) gets re-bent clear instead of shipping
    # as a violation.
    from cleanup_pipeline import run_post_route_cleanup
    # ONLY fully-routed pairs: a failed / single-ended-deferred pair's fanout stubs
    # have free ends by design (the single-ended follow-up connects them), so a
    # dead-end sweep there would strip copper the next pass needs.
    from diff_pair_custody import _member_connected as _dpc_member_connected
    dp_scope = diff_cleanup_scope(
        diff_pair_ids_to_route, routed_results, state.diff_pair_single_ended_nets,
        lambda nid: _dpc_member_connected(pcb_data, nid))
    # #1978: an AC-coupled chain this step matches end to end is length-matched
    # too, though its pairs are not in config.skew_graded_net_ids
    _ac_matched_ids = ({nid for _xn in ac_xnets
                        for nid in (_xn.p_net_ids + _xn.n_net_ids)}
                       if config.ac_couple_match else set())
    upto(progress_callback, 0.98)
    _dp_cleanup = run_post_route_cleanup(
        results, pcb_data, dp_scope, config,
        label='Diff-pair ', snap=False, phantom=False, neck=False,
        keep_input_copper=keep_input_copper,
        progress_callback=progress_callback,
        extra_length_matched_net_ids=_ac_matched_ids)
    # #1843: a coupled pair is laid at one gap, so a tightened rule area it
    # passes through is not honoured between P and N: said so, per pair.
    from area_clearance import pair_gaps_below
    for _pg in pair_gaps_below(getattr(config, 'area_clearance', None), pcb_data,
                               diff_pair_ids_to_route):
        print(f"  WARNING: diff pair {_pg['pair']}: its P-to-N gap "
              f"({_pg['gap']:g} mm) is below rule '{_pg['rule']}' "
              f"({_pg['value']:g} mm) in {_pg['where']}; KiCad grades the "
              f"pair there at the area's value and a coupled pair is not widened "
              f"inside it (#1843)")
    cleanup_input_strip = _dp_cleanup.input_strip_segments
    if force_stale_segs:
        cleanup_input_strip = list(cleanup_input_strip or []) + force_stale_segs
    if _hand_strip_segs:
        cleanup_input_strip = list(cleanup_input_strip or []) + _hand_strip_segs
    # #508 finding 11: the pipeline's removed input VIAS were dropped on the
    # floor here -- the orphan-island sweep deletes them from pcb_data, but
    # neither the writer nor the GUI ever heard, so the output kept via
    # barrels the router had withdrawn (firing: cm4_underwater step4_diff).
    cleanup_input_strip_vias = list(
        getattr(_dp_cleanup, 'input_strip_vias', None) or []) + force_stale_vias \
        + _hand_strip_vias

    # A memory's strobe or clock that is shorter than its group can be is drawn
    # out now, before all that is timed to it takes the ground beside it. (Groups
    # that the run was told are matched above, as it was told.)
    if config.timed_pairs and not length_match_groups:
        from match_lengths import leads_first
        leads_first(pcb_data, input_file or getattr(pcb_data, 'source_path', '') or '', config,
                    [*results, *(x for r in routed_results.values() for x in (r, *(r.get('leg_results') or ())))])

    # #1622: the cleanup changes lengths with no regard to the match (a
    # graze re-bend took 1.378 mm out of a member matched to 0.089 mm), so a
    # pair it left over its tolerance is matched again on the shipped copper,
    # kept only where KiCad's skew goes down. Engine-side, so the GUI diff tab
    # inherits it.
    if intra_pair_reports:
        from length_matching import rematch_intra_pairs_on_shipped_copper
        rematch_intra_pairs_on_shipped_copper(
            intra_pair_reports, diff_pair_ids_to_route, routed_results,
            config, pcb_data, pair_geom=getattr(state, 'pair_diff_geom', None))

    if ac_coupled_summary:
        from ac_rematch import retry_chain
        for row, chain in zip(ac_coupled_summary, ac_xnets):
            retry_chain(row, chain, routed_results, pcb_data, config,
                        getattr(state, 'pair_diff_geom', None), input_file,
                        diff_pair_ids_to_route, original_segment_ids)
            if 'rematch' in row:
                retry = row['rematch']
                print(f"  AC re-match {row['nets']} "
                      f"{row['after_cleanup']['skew_mm']} -> {retry['final']['skew_mm']} mm "
                      f"({retry.get('reason', 'kept')})")

    # Build summary data
    import json
    # Member audit: verify BOTH members' connectivity claims against the actual
    # pad connectivity on the final copper (post-sync, post-cleanup) - known
    # cases exist of one member silently incomplete. Feeds the per-pair reports.
    member_audit = audit_pair_members(pcb_data, diff_pair_ids_to_route)
    # #1303: what every claimed pair's WRITTEN copper delivers -- coupled
    # length at the gap it was routed at, and KiCad's P/N skew. The outcome,
    # the routed column, the #521 protection and the intra-pair status below
    # are all decided from it, not from the routing result.
    from diff_pair_custody import measure_pair_copper
    _geom1303 = getattr(state, 'pair_diff_geom', None) or {}
    pair_copper = measure_pair_copper(
        pcb_data, diff_pair_ids_to_route, routed_results,
        lambda _pr: _geom1303.get(
            _pr.p_net_id, PairGeometry(config.track_width, config.diff_pair_gap)).widest())
    # #1873: a member whose copper runs back along itself (every overlap is
    # in the record; the line names one longer than twice its track width)
    from diff_pair_custody import self_overlap_line as _so_line1873
    for _pn1873, _rec1873 in sorted(pair_copper.items()):
        _l1873 = _so_line1873(_pn1873, _rec1873)
        if _l1873:
            print(f"  {YELLOW}{_l1873}{RESET}")
        if _rec1873.get('self_overlap_not_searched'):
            from net_queries import SELF_OVERLAP_MAX_SEGMENTS
            print(f"  {YELLOW}Self-overlap: {_pn1873} was not searched for copper "
                  f"laid along itself ("
                  + ', '.join(k.upper() for k in _rec1873['self_overlap_not_searched'])
                  + f": more than {SELF_OVERLAP_MAX_SEGMENTS} segments){RESET}")
    pair_reports = build_pair_reports(state, diff_pair_ids_to_route,
                                      member_audit,
                                      skipped_fanout=skipped_fanout_info,
                                      pair_copper=pair_copper)
    _audit_mismatches = [r for r in pair_reports if r['member_audit_mismatch']]
    for _r in _audit_mismatches:
        # The pair CLAIMED 'coupled'; build_pair_reports has already demoted
        # its outcome to 'incomplete' (#602), so name the claim, not the
        # post-demotion value.
        print(f"{RED}MEMBER AUDIT MISMATCH: {_r['pair']} reported "
              f"'coupled' but member(s) with disconnected pads: "
              f"{', '.join(_r['incomplete_members'])} "
              f"-> outcome '{_r['outcome']}'{RESET}")
    # #602: the audit's own verdict as a machine-readable field. Every pair
    # with ANY disconnected member pad lands here -- both the contradicted
    # 'coupled' claims above and the by-design 'partial' pairs whose peeled
    # terminals the single-ended follow-up still has to close -- so a caller
    # can gate on it without deciding which of those it is, and without
    # parsing the MEMBER AUDIT prose out of the log.
    _member_incomplete = sorted({r['pair'] for r in pair_reports
                                 if r.get('incomplete_members')})
    routed_diff_pairs = []
    failed_diff_pairs = []
    single_ended_diff_pairs = []
    partial_diff_pairs = []
    # #1303: both members routed, the shipped copper not coupled.
    uncoupled_diff_pairs = []
    _uncoupled_by_copper = {r['pair'] for r in pair_reports
                            if r.get('outcome') == 'uncoupled'}
    # #514 (-> #261): the MEMBER AUDIT already knows when a "routed" pair left
    # member pads disconnected, but the summary lists ignored it -- so
    # JSON_SUMMARY said successful while check_connected showed 0% members
    # (peaksat_comms CAN_A/CAN_B/RX09; muzy_zynq4, lwdo_sdr, sipm_bias).
    # A pair the audit flags is reported PARTIAL, never routed.
    _partial_by_audit = {r['pair'] for r in pair_reports
                         if r.get('member_audit_mismatch')}
    for pair_name, pair in diff_pair_ids_to_route:
        _rr_p = routed_results.get(pair.p_net_id)
        _rr_n = routed_results.get(pair.n_net_id)
        if (_rr_p is not None and _rr_n is not None
                and not (_rr_p.get('se_member_fallback')
                         or _rr_n.get('se_member_fallback'))):
            # A member routed by the single-ended member fallback is NOT a
            # coupled route -- without the flag check, a deferred/failed pair
            # whose members were both connected single-ended would count as a
            # routed diff pair.
            if pair_name in _partial_by_audit:
                partial_diff_pairs.append(pair_name)
            elif pair_name in _uncoupled_by_copper:
                uncoupled_diff_pairs.append(pair_name)
            else:
                routed_diff_pairs.append(pair_name)
        elif (pair.p_net_id in state.diff_pair_single_ended_nets
              or pair.n_net_id in state.diff_pair_single_ended_nets):
            # Intentionally left for single-ended routing (electrically short,
            # coupled route failed and deferred as the fallback, or fully
            # peeled) - not a coupled route, but not a failure either.
            single_ended_diff_pairs.append(pair_name)
        else:
            failed_diff_pairs.append(pair_name)

    # A pair the audit demoted to PARTIAL was already counted in `successful`
    # by the coupled-route loop, so the headline and the JSON key still claimed
    # it. Take it back here, after the audit has spoken and BEFORE either the
    # printed summary or the returned tuple reads the counter -- the GUI reads
    # `successful` raw (differential_gui.py), so fixing only the print site
    # would leave the GUI and JSON_SUMMARY saying different things than the
    # member audit sitting next to them.
    if partial_diff_pairs:
        successful = max(0, successful - len(partial_diff_pairs))
    # #1303: same for a pair whose shipped copper is not coupled.
    if uncoupled_diff_pairs:
        successful = max(0, successful - len(uncoupled_diff_pairs))

    # #521, decided on the copper (#1303): coupled pair copper is an invariant
    # later chain steps cannot reproduce (P/N geometry, gap, polarity), so its
    # members are recorded protected and downstream rip steps skip them. A
    # pair whose shipped copper is SPLIT has nothing a later step could not
    # redo, so it is left rippable; one that is only looser than the routed
    # gap, members still alongside and complete, is not split (#1361).
    # Engine-side: the GUI diff tab and the AI-plan executor inherit the
    # noting; the writeback next to the DRC-floor persistence records it in
    # the sibling .kicad_pro.
    from protected_nets import note_protection_candidates
    # #1871: the self-graze marker is the middle's count as built; the
    # exclusion is decided on the copper that ships
    _sg_short = judge_selfgraze_on_copper(routed_results, pcb_data, config,
                                          diff_pair_ids_to_route)
    _prot = protection_candidates(
        routed_results, pcb_data,
        pairs=coupled_protection_pairs(diff_pair_ids_to_route, pair_copper,
                                       member_audit))
    if _prot:
        note_protection_candidates(_prot)
    # #1871: every routed pair the record leaves out, and why
    unprotected_pairs = unprotected_pair_rows(
        diff_pair_ids_to_route, _prot, routed_results, pair_copper, member_audit,
        _sg_short, set(routed_diff_pairs) | set(uncoupled_diff_pairs))
    for _u in unprotected_pairs:
        print(f"  {YELLOW}Not protected: {_u['pair']} is routed but left out of the "
              f"protected nets ({_u['reason']}"
              + (f", {_u['pn_shortfall_items']} P/N item(s) under the pair "
                 f"clearance" if _u['pn_shortfall_items'] else "")
              + f"); a later step may rip it{RESET}")
    # #1361: an uncoupled pair's report says whether it is protected anyway.
    for _r in pair_reports:
        if _r.get('outcome') == 'uncoupled':
            _r['protected'] = _r['p_net'] in _prot and _r['n_net'] in _prot

    # #1303: the intra-pair status from the shipped copper. The matcher
    # measured its own result dict (segments + stub estimates), which after a
    # seam re-ask is not the copper that ships: imx6ulz DQS0 read P 12.00 <
    # N 13.08 there, was meandered on P, and shipped P 21.33 > N 16.82.
    if intra_pair_reports:
        from length_matching import regrade_intra_pair_reports
        regrade_intra_pair_reports(intra_pair_reports, pair_copper, pcb_data,
                                   diff_pair_ids_to_route,
                                   config.length_match_tolerance, config=config)
        # 'skipped' pairs are matched end-to-end by the AC-couple pass, so they
        # belong in neither column -- counting them either way misreports.
        _isk = [r for r in intra_pair_reports if r['status'] == 'skipped']
        _im = [r for r in intra_pair_reports
               if r['status'] in ('matched', 'within-tolerance')]
        _iu = [r for r in intra_pair_reports
               if r['status'] not in ('matched', 'within-tolerance', 'skipped')]
        _tols = sorted({r['tolerance_mm'] for r in intra_pair_reports
                        if r.get('tolerance_mm') is not None})
        # #1503: what each pair is graded to from now on, where no .kicad_dru
        # rule binds it -- recorded on the board by the writeback
        from protected_nets import note_intra_pair_tolerances
        from intra_pair_lane import lane_pins as _lane_pins1869
        _by_p1869 = {p.p_net_name: p for _n, p in diff_pair_ids_to_route}

        def _lane_record(p_name):
            # #1869: the pads the tolerance is graded between, with it
            pair = _by_p1869.get(p_name)
            if pair is None:
                return {}
            lp = _lane_pins1869(config, pcb_data, pair.p_net_id)
            ln = _lane_pins1869(config, pcb_data, pair.n_net_id)
            if lp and ln:
                return {'lane': {'p': lp, 'n': ln}}
            # a lane asked for and not applied says why (#1869 review)
            return ({'lane_ignored': _lane_ignored[pair.p_net_id]}
                    if pair.p_net_id in _lane_ignored else {})
        for _r in intra_pair_reports:
            _lr = _lane_record(_r.get('p_net'))
            if _lr:
                _r.update(_lr)
        note_intra_pair_tolerances({
            r['p_net']: {'n': r['n_net'], 'tolerance_mm': r['tolerance_mm'],
                         'source': _intra_src.get(next(
                             (p.p_net_id for _n, p in diff_pair_ids_to_route
                              if p.p_net_name == r['p_net']), None), ('default', None))[0],
                         **_lane_record(r['p_net'])}
            for r in intra_pair_reports_to_record(intra_pair_reports, pair_reports)})
        print(f"\n  Intra-pair (shipped copper, #1303): {len(_im)}/{len(_im) + len(_iu)} "
              f"pair(s) within {'/'.join(f'{t:g}' for t in _tols) or config.length_match_tolerance}mm"
              + (f" ({len(_isk)} left to the end-to-end AC-coupled pass)"
                 if _isk else ""))
        if _iu:
            print(f"  {RED}Intra-pair NOT matched: " + ", ".join(
                f"{r['pair']} ({r['reason'] or r['status']}"
                + (f", skew={r['delta_mm']:.3f}mm" if r['delta_mm'] is not None else "")
                + (f"; the matcher read {r['matcher_delta_mm']:.3f}mm"
                   if r.get('matcher_status') in ('matched', 'within-tolerance')
                   and r.get('matcher_delta_mm') is not None else "")
                + ")" for r in _iu) + RESET)

    # #1799: each AC-coupled chain's verdict from the shipped copper (both
    # sides summed, chain_length), and its tolerance recorded on the board
    # so check_drc / board_score grade the chain end to end from now on.
    if ac_coupled_summary:
        from length_matching import regrade_ac_chains, ac_chains_not_matched
        regrade_ac_chains(ac_coupled_summary, pcb_data)
        _cu = ac_chains_not_matched(ac_coupled_summary)
        from protected_nets import note_intra_pair_tolerances, AC_CHAIN_PREFIX
        note_intra_pair_tolerances({
            AC_CHAIN_PREFIX + r['nets']: {
                'p_nets': r['p_nets'], 'n_nets': r['n_nets'],
                'bridges': r['bridges'], 'tolerance_mm': r['tolerance_mm'],
                **({'pads': r['pads']} if 'pads' in r else {}),
                'source': 'cli' if intra_pair_tolerance is not None else 'default'}
            for r in ac_coupled_summary if r.get('tolerance_mm') is not None})
        _ctol = sorted({r['tolerance_mm'] for r in ac_coupled_summary})
        print(f"  AC-coupled chains (shipped copper, #1799): "
              f"{len(ac_coupled_summary) - len(_cu)}/"
              f"{len(ac_coupled_summary)} within "
              f"{'/'.join(f'{t:g}' for t in _ctol)}mm end to end")
        if _cu:
            print(f"  {RED}AC-coupled chain NOT matched: "
                  + ", ".join(_cu) + RESET)

    # Count total vias from results
    total_vias = sum(len(r.get('new_vias', [])) for r in results)

    # Print human-readable summary
    print("\n" + "=" * 60)
    print("Routing complete")
    print("=" * 60)
    if failed_diff_pairs:
        print(f"  {RED}Diff pairs:    {len(routed_diff_pairs)}/{len(diff_pair_ids_to_route)} routed ({len(failed_diff_pairs)} FAILED){RESET}")
    else:
        print(f"  Diff pairs:    {len(routed_diff_pairs)}/{len(diff_pair_ids_to_route)} routed")
    if partial_diff_pairs:
        print(f"  {RED}Partial:       {len(partial_diff_pairs)} pair(s) whose coupled "
              f"route left member pads disconnected (see MEMBER AUDIT): "
              f"{', '.join(sorted(partial_diff_pairs))}{RESET}")
    if uncoupled_diff_pairs:
        # #1303: both members routed, but no coupled run ships. Named with
        # what the copper does carry, because 'routed' alone hides it, and
        # whether it is protected all the same (#1361).
        from diff_pair_custody import ALONGSIDE_GAP_MM
        _uc_prot = {r['pair']: r.get('protected') for r in pair_reports
                    if r.get('outcome') == 'uncoupled'}

        def _uc(name):
            c = pair_copper.get(name) or {}
            sk = c.get('skew_mm')
            _sh = c.get('coupled_share')
            return (f"{name} ({c.get('coupled_mm', 0):.3f}mm coupled of "
                    f"{max(c.get('length_p_mm', 0), c.get('length_n_mm', 0)):.3f}mm"
                    + (f" ({_sh:.1%})" if _sh is not None else '') + "; "
                    f"P on {'/'.join(c.get('layers_p') or ['-'])}, "
                    f"N on {'/'.join(c.get('layers_n') or ['-'])}"
                    + (f"; skew {sk:.3f}mm" if sk is not None else '')
                    + f"; {c.get('alongside_mm', 0):.3f}mm alongside within "
                    f"{ALONGSIDE_GAP_MM:g}mm, "
                    + ('protected' if _uc_prot.get(name) else 'not protected')
                    + ")")
        from diff_pair_custody import COUPLED_SHARE_FLOOR
        print(f"  {RED}Not coupled:   {len(uncoupled_diff_pairs)} pair(s) routed whose "
              f"shipped copper is not coupled (#1303: under one pitch or "
              f"{COUPLED_SHARE_FLOOR:.0%} of the pair's length, #1429; not credited as routed; "
              f"protected only while the members still run alongside, #1361): "
              f"{'; '.join(_uc(n) for n in sorted(uncoupled_diff_pairs))}"
              f" — JSON_SUMMARY.uncoupled_diff_pairs{RESET}")
    if _member_incomplete:
        # Counted separately from the buckets above: a by-design 'partial'
        # pair is still in routed_diff_pairs (its trunk IS coupled), so the
        # coupled count alone never tells you its pads are open (#602).
        print(f"  Member-incomplete: {len(_member_incomplete)} pair(s) with "
              f"disconnected member pads at this step "
              f"({', '.join(_member_incomplete)}) — JSON_SUMMARY."
              f"member_incomplete_pairs")
    # #766: pairs routed by the hybrid escape are fully routed and keep their
    # credit, but their TERMINAL legs are point-to-point single-ended copper --
    # not a coupled pair end to end. Name them, because 'coupled' in the JSON
    # says the opposite and the terminals are where P/N skew is born.
    _hyb = sorted(r['pair'] for r in pair_reports if r.get('escape') == 'hybrid')
    if _hyb:
        print(f"  {YELLOW}Hybrid escape: {len(_hyb)} pair(s) routed as a coupled middle "
              f"+ point-to-point terminal legs (terminals NOT coupled): "
              f"{', '.join(_hyb)} — JSON_SUMMARY.pair_reports[].coupled_terminals{RESET}")
    # Nets still to be routed that a pair of this run cut apart for good, no
    # other way left to the pair (ways_on.leave_ways_on): no later step joins
    # them, whatever it takes up.
    from ways_on import nets_cut_apart
    cut_apart = nets_cut_apart(state)
    if cut_apart:
        print(f"  {RED}Cut apart:     {len(cut_apart)} net(s) still to be routed that no later "
              f"step can join, past a pair with no better way: "
              + '; '.join(f"{n} by {c['by']} ({c['why']})" for n, c in sorted(cut_apart.items()))
              + f" — JSON_SUMMARY.nets_cut_apart{RESET}")
    # Companion GND return vias the shipped routes could not place (no site
    # clears the pair's own copper, or a drill rule) -- each was named when
    # it was dropped; the total is here and in JSON_SUMMARY.
    gnd_vias_not_placed = [d for r in results
                           for d in (r.get('gnd_vias_not_placed') or ())]
    if gnd_vias_not_placed:
        print(f"  {YELLOW}GND vias not placed: {len(gnd_vias_not_placed)} companion "
              f"return via(s) on {len({d['pair'] for d in gnd_vias_not_placed})} "
              f"pair(s) -- no legal site (see 'GND return via at' above) — "
              f"JSON_SUMMARY.gnd_vias_not_placed{RESET}")
    if ripup_success_pairs:
        print(f"  Rip-up success: {len(ripup_success_pairs)} (routes that ripped blockers)")
    if rerouted_pairs:
        print(f"  Rerouted:      {len(rerouted_pairs)} (ripped nets re-routed)")
    if polarity_swapped_pairs:
        print(f"  Polarity swaps: {len(polarity_swapped_pairs)}")
    if state.polarity_swap_denied_pairs:
        print(f"  Polarity swaps denied: {len(state.polarity_swap_denied_pairs)} "
              f"(mismatch found but pair not in --polarity-swap-nets): "
              f"{', '.join(sorted(state.polarity_swap_denied_pairs))}")
    if target_swaps:
        swap_pairs = summarize_target_swaps(target_swaps)
        print(f"  Target swaps:  {len(swap_pairs)}")
    if single_ended_diff_pairs:
        print(f"  Single-ended:  {len(single_ended_diff_pairs)} (deferred to "
              f"single-ended routing: "
              f"{deferred_reasons_text(pair_reports, single_ended_diff_pairs)})")
        # ...and say how those members ACTUALLY came out. The headline above
        # reads `Diff pairs: 0/2 routed` on a step where every member net got
        # copper and connected, so a log tail -- which is what a grep, a CI
        # summary or a person reads -- shows total failure off a fully
        # successful step. Run 14 had to open the JSON to find out otherwise.
        _fb = se_fallback_summary or {}
        _rt, _pt, _fl = (len(_fb.get('routed') or []),
                         len(_fb.get('partial') or []),
                         len(_fb.get('failed') or []))
        if _rt or _pt or _fl:
            _tail = (f", {_pt} partial" if _pt else '') + \
                    (f", {RED}{_fl} FAILED{RESET}" if _fl else '')
            print(f"  SE fallback:   {_rt}/{_rt + _pt + _fl} member net(s) "
                  f"routed{_tail}")
    if skipped_bad_fanout:
        print(f"  {RED}Skipped:       {len(skipped_bad_fanout)} (fanout stubs self-overlap - "
              f"fix the fanout, #242){RESET}")
    print(f"  Total vias:    {total_vias}")
    print(f"  Search time:   {total_time:.2f}s (net search only, not the whole run)")
    print(f"  Iterations:    {total_iterations:,}")
    from target_swap import summarize_target_swaps  # cycle-safe swap list (#380)
    summary = {
        'routed_diff_pairs': routed_diff_pairs,
        # #1871: routed pairs the protected-nets record leaves out, with why
        'unprotected_pairs': unprotected_pairs,
        'failed_diff_pairs': failed_diff_pairs,
        'partial_diff_pairs': sorted(partial_diff_pairs),
        # #602: every pair the member audit found with a disconnected member
        # pad, whatever bucket it landed in. Gate on THIS for "did the pair's
        # copper actually reach its pads", instead of inferring it from the
        # coupled count (which by design still includes a partial pair whose
        # trunk is coupled and whose peeled terminals close later).
        'member_incomplete_pairs': _member_incomplete,
        # {net: {'by', 'why'}}: nets no later step can join, cut apart by a
        # pair of this run that had no better way (ways_on)
        'nets_cut_apart': cut_apart,
        # #1303: routed, but the shipped copper is not coupled (pair_reports[]
        # outcome 'uncoupled', its `copper` record says what does ship).
        'uncoupled_diff_pairs': sorted(uncoupled_diff_pairs),
        'single_ended_diff_pairs': single_ended_diff_pairs,
        'ripup_success_pairs': sorted(ripup_success_pairs),
        'rerouted_pairs': sorted(rerouted_pairs),
        'polarity_swapped_pairs': sorted(polarity_swapped_pairs),
        'polarity_swap_denied_pairs': sorted(state.polarity_swap_denied_pairs),
        'single_ended_followup_nets': sorted(state.diff_pair_single_ended_nets.values()),
        # #1764: {net: why} for the same nets -- 'peeled-terminals' and
        # 'electrically-short' are left for the all-nets route.py by design
        # (diff_pair_custody.FOLLOWUP_BY_DESIGN); any other value is the code
        # of a coupled route that FAILED, retried with route_diff, not route.py.
        'single_ended_followup_reasons': single_ended_followup_reasons(
            state, diff_pair_ids_to_route),
        'skipped_bad_fanout': sorted(skipped_bad_fanout),
        'target_swaps': [{'pair1': k, 'pair2': v} for k, v in summarize_target_swaps(target_swaps)],
        'layer_swaps': total_layer_swaps,
        # #766: per-pair intra-pair P/N matching outcome. Present whenever
        # --diff-pair-intra-match ran; one record per pair in the run, so a
        # caller can see which pairs shipped unmatched (and their skew) instead
        # of inferring it from `successful`, which says nothing about skew.
        'intra_pair_matching': intra_pair_reports,
        'successful': successful,
        'failed': failed,
        'total_time': round(total_time, 2),
        'total_iterations': total_iterations,
        'total_vias': total_vias,
        # Smallest copper clearance any step actually routed at (e.g. fine-pitch
        # taps below the nominal). Grade/check_drc the board at this floor.
        'min_clearance_used': __import__('clearance_ledger').effective(clearance),
        # Per-pair structured records (additive): outcome, failure reason code
        # + stage, blocking nets, member connectivity audit. See
        # diff_pair_custody.build_pair_reports for the schema.
        'pair_reports': pair_reports,
        # Casualties-only final reconciliation tally (additive): nets ripped
        # during routing whose reroute failed - restored / rerouted / partial /
        # unrecovered.
        'casualty_reconcile': casualty_summary,
        # Single-ended member fallback tally (additive): members of non-coupled
        # pairs attempted P->P / N->N in-run (Class 2 - both members owned).
        'single_ended_fallback': se_fallback_summary,
        # Companion GND vias not placed, one record each ({x, y, pair,
        # reason: 'pair-copper' | 'drill', detail}); [] when all were placed.
        'gnd_vias_not_placed': gnd_vias_not_placed,
    }
    # #1247: every length-match group this call formed, by member name, and
    # what `auto` left out and why (route.py reports the same keys).
    if 'groups' in _length_match_report:
        summary['length_match_groups'] = _length_match_report['groups']
    if 'auto' in _length_match_report:
        summary['length_match_auto'] = _length_match_report['auto']
    if ac_coupled_summary:
        summary['ac_coupled_xnets'] = ac_coupled_summary
    if impedance_width_clamped:
        # #610: layers whose impedance-solved width was clamped UP to the
        # width floor, {layer: [solved_mm, floor_mm]} -- those layers will NOT
        # meet the impedance request. Key absent when no clamp fired.
        summary['impedance_width_clamped'] = impedance_width_clamped
    # #1842: the step's via span (route.py's key), and what became of the
    # pairs' GND return vias under it
    if config.via_span:
        from via_span import via_layer_pair as _vlp1842
        summary['via_span'] = {'layers': _vlp1842(config),
                               'type': config.via_span_type,
                               'gnd_return_vias': _gnd_span1842}
    # #831: which copper the plane-fragility field came from (route.py's key).
    _pfg = getattr(config, '_plane_fragility_geometry', None)
    if _pfg is not None:
        summary['plane_fragility'] = dict(_pfg)
    # #1146: per net, the track length left inside a keep-away band, measured
    # on the whole board (route.py reports the same key).
    from keep_away import disclose_keep_away
    _ka = disclose_keep_away(pcb_data, config)
    if _ka is not None:
        summary['keep_away'] = _ka
    # #1279: every declared sense branch, protected or why not.
    from sense_branch import summary_entries as _sense_entries
    _sense = _sense_entries(pcb_data)
    if _sense:
        summary['sense_branches'] = _sense
    # Net-filtered keep-outs: bound-net copper inside a region on the routed
    # board (absent when the run has none; route.py reports the same key).
    from net_keepouts import audit as _nk_audit, format_audit as _nk_format, graded as _nk_graded
    _nk_found = _nk_audit(pcb_data, pcb_data.segments, pcb_data.vias, keepouts=_nk_graded(pcb_data))
    if _nk_found is not None:
        summary['net_keepouts'] = _nk_found
        print(f"{RED}{_nk_format(_nk_found, 'the routed board')}{RESET}"
              if _nk_found else _nk_format(_nk_found, 'the routed board'))
    # #1843: each pair a tightened rule area made route around it or wider,
    # and whether it routed (absent without such a pair)
    if _area_plan:
        _done = set(routed_diff_pairs or [])
        summary['area_pair_gaps'] = []
        for _row in _area_plan:
            _e = {k: _row[k] for k in ('pair', 'rule', 'area', 'value', 'gap', 'how')}
            _e['built_gap'] = (_row['value'] if _row['how'] == 'widened'
                               and _row['value'] is not None else _row['gap'])
            if _row.get('width') is not None:
                # the track_width minimum of the area, and whether the pair
                # is built at it
                _e['width'] = _row['width']
                _e['built_width'] = _row['width'] if _row['how'] == 'widened' else None
            _e['routed'] = _row['pair'] in _done
            summary['area_pair_gaps'].append(_e)
    # #1760/#1761: likewise the copper inside a board keep-out RULE AREA that
    # forbids it (absent on a board with none; route.py reports the same key).
    from check_drc import rule_area_audit, format_rule_area_audit
    _ra_found = rule_area_audit(pcb_data, pcb_data.segments, pcb_data.vias)
    if _ra_found is not None:
        summary['rule_area_keepouts'] = _ra_found
        print(f"{RED}{format_rule_area_audit(_ra_found, 'the routed board')}{RESET}"
              if _ra_found else format_rule_area_audit(_ra_found, 'the routed board'))
    try:                       # #653: env knobs into the machine-readable
        import env_knobs as _ek653   # summary, so a harness can detect a
        summary['env_knobs'] = _ek653.active_env_knobs()   # dirty baseline
    except Exception:          # without re-reading logs
        pass
    # #1371: the via rows describe the vias that SHIP (route.py's census):
    # the placement ladders record per ATTEMPT, and a via the rung search or a
    # diff-pair via laid at the fab floor recorded nothing at all.
    try:
        from routing_common import new_via_shortfall, via_identity
        from fab_tiers import replace_via_rows
        _nm1371 = {_n: _nn.name for _n, _nn in pcb_data.nets.items()}
        _id1371 = {_nm: _n for _n, _nm in _nm1371.items()}
        _in1371 = {(_nm1371.get(_t[0], f"Net {_t[0]}"), round(_t[1], 3),
                    round(_t[2], 3), round(_t[3], 3))
                   for _t in _input_vias962}
        _short1371 = new_via_shortfall(
            pcb_data.vias, lambda _n: _nm1371.get(_n, f"Net {_n}"), _in1371,
            lambda _nm: (config.net_via(_id1371[_nm])[0]
                         if _nm in _id1371 else None))
        replace_via_rows(
            [(_id1371[_nm], _nm, _r['requested_mm'], _r['sizes'])
             for _nm, _r in _short1371.items()],
            'via copper shipped under size')
        # #1914: and those of them below the copper-to-hole ring
        from fab_tiers import replace_hole_ring_rows
        replace_hole_ring_rows(
            [(_id1371[_nm], _nm, _r['pairs']) for _nm, _r in _short1371.items()],
            'via shipped below the hole ring')
    except Exception as _vre:                                   # noqa: BLE001
        print(f"  (via-size disclosure skipped: {_vre})")
    # #1679: a member the fallback necked below its layer width ships that
    # copper narrower; one row per member net, measured on the shipped board
    # (route.py's rule for a net with its own width, #1282).
    try:
        from diff_pair_custody import disclose_member_fallback_widths
        disclose_member_fallback_widths(
            pcb_data, config, se_fallback_summary.get('attempted'),
            _input_seg_keys1679)
    except Exception as _mfe:                                   # noqa: BLE001
        print(f"  (member fallback width disclosure skipped: {_mfe})")
    # #1725: the same rule for every other pair member: the pair router's
    # terminal and partner necks were rows per routing attempt.
    try:
        from diff_pair_custody import disclose_coupled_pair_widths
        disclose_coupled_pair_widths(
            pcb_data, config, diff_pair_ids_to_route,
            se_fallback_summary.get('attempted'), _input_seg_keys1679,
            pair_geom=getattr(state, 'pair_diff_geom', None),
            narrowed=getattr(state, 'narrowed_pairs', None))
    except Exception as _cpe:                                   # noqa: BLE001
        print(f"  (coupled pair width disclosure skipped: {_cpe})")
    # #1843: every neck to a rule area's track width this run ships
    _area1843 = getattr(config, 'area_clearance', None)
    if _area1843 is not None:
        from area_clearance import neck_census, neck_lines
        _nm1843 = {_n: _nn.name for _n, _nn in pcb_data.nets.items()}
        _id1843 = {_nn.name: _n for _n, _nn in pcb_data.nets.items()}
        _necks1843 = neck_census(pcb_data.segments, _area1843,
                                 lambda _n: _nm1843.get(_n, f"Net {_n}"),
                                 _input_seg_keys1679,
                                 full_width_of=lambda _nm, _l: (
                                     config.get_net_track_width(_id1843[_nm], _l)
                                     if _nm in _id1843 else None))
        for _ln in neck_lines(_necks1843):
            print(_ln)
        if _necks1843:
            summary['area_necks'] = _necks1843
        # ...and every track it ships below a region's track_width minimum
        from area_clearance import width_shortfall_census, width_shortfall_lines
        _short1843 = width_shortfall_census(pcb_data.segments, _area1843,
                                            lambda _n: _nm1843.get(_n, f"Net {_n}"),
                                            _input_seg_keys1679)
        for _ln in width_shortfall_lines(_short1843):
            print(_ln)
        if _short1843:
            summary['area_width_shortfalls'] = _short1843
    # #857: what this run delivered below a requested size (route.py's
    # key), when it delivered anything there.
    from fab_tiers import narrowed_summary
    _dr857 = narrowed_summary()
    if _dr857 is not None:
        summary['design_rules'] = _dr857
    # #1649: whether this call's vias meet each annular_width rule the "NOT
    # honoured" line (printed before routing) names -- route.py's key
    # #1676 / #1678: and the via size and edge clearance rules.
    _rules1649 = getattr(config, 'rules', None)
    if _rules1649 is not None:
        try:
            from design_rules import disclose_step_rules
            _ag = disclose_step_rules(_rules1649, pcb_data, results, input_file)
            if _ag:
                summary.setdefault('design_rules', {}).update(_ag)
            # the custom rules no descent went below, for the pairs not
            # routed coupled (left to the route step)
            from design_rules import held_open_rows
            _ids_ho = {n.name: i for i, n in pcb_data.nets.items()}
            _ho = held_open_rows(config, pcb_data, [
                _ids_ho[n] for n in (summary.get('single_ended_followup_nets') or [])
                if n in _ids_ho], what='net(s) of uncoupled pairs')
            if _ho:
                summary.setdefault('design_rules', {})['held_open'] = _ho
        except Exception as _age:                               # noqa: BLE001
            print(f"  (design rule grade skipped: {_age})")
    # #1491: the class/type-scoped rules this call honoured, and each relaxing
    # one another routed pair held at its class value
    if getattr(config, 'scoped_clearance', None) is not None and config.scoped_clearance.sc.rules:
        from kicad_dru import scoped_clearance_report
        summary.setdefault('design_rules', {})['scoped_clearance'] = {
            'rules': config.scoped_clearance.sc.names,
            'held_up': scoped_clearance_report(config)}
    print(f"JSON_SUMMARY: {json.dumps(summary)}")
    # #1421: the --json-out document; written at the end of the run, once
    # the via-protection record below has been stamped onto it.
    _json_out_doc = summary

    # Write output file or return results for direct application
    if return_results:
        # Return results data for direct application (e.g., KiCad plugin).
        # pad_swaps / target_swap_info / all_segment_modifications must be
        # applied to the live board just like write_routed_output applies them
        # to the output file - otherwise polarity/target swaps leave the routed
        # tracks pointing at pads that still carry the old net.
        results_data = {
            'results': results,
            'all_swap_vias': all_swap_vias,
            'all_swap_segments': all_swap_segments,
            'pad_swaps': pad_swaps,
            'target_swap_info': target_swap_info,
            'all_segment_modifications': all_segment_modifications,
            'exclusion_zone_lines': exclusion_zone_lines if debug_lines else [],
            'boundary_debug_labels': boundary_debug_labels if debug_lines else [],
            # Input-file copper the cleanup pipeline removed -- the CLI writer
            # strips these blocks (segments_to_remove in the write path);
            # without this key the GUI kept them on the live board (parity gap
            # found in the #319 restructure audit).
            'segments_to_remove': cleanup_input_strip,
            # #508 finding 11: removed input vias, same contract as
            # segments_to_remove (route.py parity; differential_gui applies).
            'vias_to_remove': cleanup_input_strip_vias,
            # #1146: the nets JSON_SUMMARY['keep_away'] lists as left inside
            # a band, one dict per net (empty without a rule).
            'keep_away': keep_away_entries(summary.get('keep_away')),
            # Net-filtered keep-outs: JSON_SUMMARY['net_keepouts'] (None
            # without a keep-out, [] when the copper is clean).
            'net_keepouts': summary.get('net_keepouts'),
            # #1760/#1761: JSON_SUMMARY['rule_area_keepouts'] (None without
            # a forbidding rule area, [] when the copper is clean).
            'rule_area_keepouts': summary.get('rule_area_keepouts'),
            # #1843: JSON_SUMMARY['area_necks'] (absent without a neck)
            'area_necks': summary.get('area_necks'),
            # #1843: JSON_SUMMARY['area_width_shortfalls'] (absent without one)
            'area_width_shortfalls': summary.get('area_width_shortfalls'),
            # #1842: JSON_SUMMARY['via_span'] (None without a span)
            'via_span': summary.get('via_span'),
            # successful/failed only count pairs that were coupled-routed or
            # outright failed -- pairs deferred to the single-ended pass
            # (electrically short, or coupled route failed), and pairs
            # skipped for self-overlapping fanout, land in neither bucket. Without these the GUI's "0 routed, 0
            # failed" result looks like nothing happened.
            'single_ended_diff_pairs': single_ended_diff_pairs,
            'skipped_bad_fanout': sorted(skipped_bad_fanout),
            # #1303: same data as JSON_SUMMARY['uncoupled_diff_pairs'] --
            # routed, but the copper shipped is not coupled.
            'uncoupled_diff_pairs': sorted(uncoupled_diff_pairs),
            # #1871: same data as JSON_SUMMARY['unprotected_pairs']
            'unprotected_pairs': unprotected_pairs,
            # #1303: the intra-pair status, re-read off the shipped copper
            # (JSON_SUMMARY['intra_pair_matching']); [] without the flag.
            'intra_pair_matching': intra_pair_reports,
            # #1799: same data as JSON_SUMMARY['ac_coupled_xnets'], each
            # chain's end-to-end verdict on the shipped copper ([] without a
            # chain). Its member pairs read `skipped` just above, so without
            # this key the GUI had no verdict for the chain at all.
            'ac_coupled_xnets': ac_coupled_summary,
            # Per-pair diagnostics + casualty custody tally (additive), same
            # data as the CLI JSON_SUMMARY keys of the same names.
            'pair_reports': pair_reports,
            'casualty_reconcile': casualty_summary,
            'single_ended_fallback': se_fallback_summary,
            # Same data as JSON_SUMMARY['gnd_vias_not_placed'].
            'gnd_vias_not_placed': gnd_vias_not_placed,
            # #1247: same data as JSON_SUMMARY['length_match_groups'] (empty
            # without a group); the `auto` report stays in
            # JSON_SUMMARY['length_match_auto'], as in route.py.
            'length_match_groups': summary.get('length_match_groups', []),
        }
    else:
        wrote = write_routed_output(
            input_file=input_file,
            output_file=output_file,
            results=results,
            all_segment_modifications=all_segment_modifications,
            all_swap_vias=all_swap_vias,
            all_swap_segments=all_swap_segments,
            target_swap_info=target_swap_info,
            single_ended_target_swap_info=[],
            pad_swaps=pad_swaps,
            pcb_data=pcb_data,
            debug_lines=debug_lines,
            exclusion_zone_lines=exclusion_zone_lines,
            boundary_debug_labels=boundary_debug_labels,
            skip_routing=skip_routing,
            add_teardrops=add_teardrops,
            segments_to_remove=cleanup_input_strip or None,
            vias_to_remove=cleanup_input_strip_vias or None
        )
        # When no coupled copper was written -- every pair was deferred to
        # single-ended (electrically short or coupled route failed), OR a pair
        # could not be routed at all (terminal/launch escape exhausted, issue
        # #167) -- still pass the board
        # through unchanged so the pipeline never loses its output file. The
        # unrouted nets are picked up by the downstream single-ended route.py pass
        # (the chains route '*' from the diff step's output); without this the
        # whole chain FileNotFoundErrors on the missing board (issues #90, #167).
        if wrote and output_file:
            # Board-vs-file ledger (KICAD_BOARD_LEDGER=1, #508): the written
            # file must match pcb_data for every routed pair's nets -- this
            # engine had NO ledger call (findings 10/11 sat here). No-op
            # unless the env var is set.
            from cleanup_pipeline import verify_written_file_parity
            verify_written_file_parity(output_file, pcb_data, sorted(dp_scope),
                                       label=' diff')
        if not wrote and output_file:
            from pcb_io_utils import passthrough_copy
            passthrough_copy(input_file, output_file)
            if state.diff_pair_single_ended_nets:
                print(f"\nAll diff pairs deferred to single-ended (no coupled copper "
                      f"added); wrote board through to {output_file} for the "
                      f"single-ended pass")
            else:
                print(f"\nNo diff pair could be coupled-routed; wrote board through "
                      f"unchanged to {output_file} so the pipeline can continue "
                      f"(route the pair single-ended next)")

    # #962: declare Type VII on every via this run put in a pad or a paste
    # opening, after the write/return split and after everything that lays
    # copper. GUI: the in-memory vias `differential_gui` applies. CLI: the
    # written file.
    _rec962 = None
    try:
        import fab_notes as _fn962
        if return_results:
            _v962 = [v for r in (results_data.get('results') or [])
                     for v in (r.get('new_vias') or [])]
            _v962 += list(results_data.get('all_swap_vias') or all_swap_vias or [])
            _st962, _rec962 = _fn962.via_protection_stamps(_v962, _input_vias962, pcb_data)
            _fn962.apply_stamps_in_memory(_st962)
            _fn962.print_via_protection_record(_rec962, 'route_diff')
            results_data['via_in_pad'] = _rec962
        elif output_file and os.path.exists(output_file):
            _rec962 = _fn962.ship_via_protection_file(output_file, _input_vias962,
                                                      'route_diff')
            from net_tie_order import put_first
            put_first(output_file)
        if _rec962 and _rec962.get('count') and not return_results:
            import json as _json962
            print(f"VIA_IN_PAD_JSON: {_json962.dumps(_rec962)}")
    except Exception as _e962:                                  # noqa: BLE001
        print(f"  (via protection stamp skipped: {type(_e962).__name__}: {_e962})")

    # Update schematics with swap info if directory specified
    if schematic_dir and (target_swap_info or pad_swaps):
        schematic_swaps = []

        # Diff pair target swaps (P pads swap, N pads swap)
        for info in target_swap_info:
            if all(k in info for k in ['p1_p_pad', 'p2_p_pad', 'p1_n_pad', 'p2_n_pad']):
                p1_p = info['p1_p_pad']
                p2_p = info['p2_p_pad']
                p1_n = info['p1_n_pad']
                p2_n = info['p2_n_pad']
                # P pads swap
                if p1_p and p2_p and p1_p.component_ref == p2_p.component_ref:
                    schematic_swaps.append({
                        'component_ref': p1_p.component_ref,
                        'pad1': p1_p.pad_number,
                        'pad2': p2_p.pad_number
                    })
                # N pads swap
                if p1_n and p2_n and p1_n.component_ref == p2_n.component_ref:
                    schematic_swaps.append({
                        'component_ref': p1_n.component_ref,
                        'pad1': p1_n.pad_number,
                        'pad2': p2_n.pad_number
                    })

        # Polarity swaps (P/N swap within same diff pair)
        for swap_info in pad_swaps:
            if 'pad_p' in swap_info and 'pad_n' in swap_info:
                pad_p = swap_info['pad_p']
                pad_n = swap_info['pad_n']
                if pad_p and pad_n and pad_p.component_ref == pad_n.component_ref:
                    schematic_swaps.append({
                        'component_ref': pad_p.component_ref,
                        'pad1': pad_p.pad_number,
                        'pad2': pad_n.pad_number
                    })

        if schematic_swaps:
            apply_swaps_to_schematics(schematic_dir, schematic_swaps, verbose=verbose)
    from route_trace import dump as _dump_route_trace
    _dump_route_trace(pcb_data, output_file)

    # Final memory summary
    if debug_memory:
        final_mem = get_process_memory_mb()
        print("\n" + "=" * 60)
        print("[MEMORY] Final Memory Summary")
        print("=" * 60)
        print(f"  Process RSS: {final_mem:.1f} MB (delta: {final_mem - mem_start:+.1f} MB)")
        print(f"  Net obstacles cache: {estimate_net_obstacles_cache_mb(state.net_obstacles_cache):.1f} MB ({len(state.net_obstacles_cache)} nets)")
        print(f"  Track proximity cache: {estimate_track_proximity_cache_mb(state.track_proximity_cache):.1f} MB ({len(state.track_proximity_cache)} nets)")
        print(f"  Routed paths: {estimate_routed_paths_mb(state.routed_net_paths):.1f} MB ({len(state.routed_net_paths)} nets)")
        print(f"  Routed results: {len(state.routed_results)} nets")
        print(format_obstacle_map_stats(state.working_obstacles))
        print("=" * 60)

    # Obstacle-map ref-count integrity audit (#309), same invariant as route.py:
    # the diff loop maintains its own persistent working map + per-net caches.
    if env_knobs.OBSTACLE_AUDIT:
        from obstacle_cache import run_obstacle_audit
        run_obstacle_audit(base_obstacles, state.working_obstacles,
                           state.net_obstacles_cache, label="route_diff",
                           pcb_data=pcb_data, config=config)
    from routing_context import _LAID
    _LAID.clear()                       # (the maps kept for the pairs go with the run: the plugin's process lives on)

    # #1421: route.py's --json-out, here too. Written last so the document
    # carries the via-protection record (#962), which the printed
    # JSON_SUMMARY predates.
    if json_out:
        if _rec962 is not None:
            _json_out_doc['via_in_pad'] = _rec962
        _write_json_out(json_out, _json_out_doc)

    if return_results:
        return successful, failed, total_time, results_data
    return successful, failed, total_time

if __name__ == "__main__":
    from console_encoding import enable_utf8_console
    enable_utf8_console()  # cp1252-safe non-ASCII prints (issue #152)
    # CMD/EXIT self-echo (run-3 B1); see route.py for the external-kill caveat.
    # CLI-`__main__`-only: the GUI imports the engine function.
    import cli_banner
    cli_banner.install(run_started=_RUN_T0)
    import argparse
    from redo_record import record_invocation
    record_invocation()  # stress-test redo manifest (#132); no-op unless REDO_MANIFEST set

    parser = argparse.ArgumentParser(
        description="Batch Differential Pair PCB Router - Routes differential pairs using Rust-accelerated A*",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Wildcard patterns supported:
  "*lvds*"             - matches any net containing lvds
  "Net-(U1*DQS*)"      - matches Net-(U1-DQS_P), Net-(U1-DQS_N), etc.

All nets matching the patterns are treated as differential pairs.
Nets with _P/_N, -P/-N, P/N, or +/- suffixes will be paired and routed together.

Examples:
  python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds*"
  python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "Net-(U1*DQS*)" "Net-(U1*CK_*)"
"""
    )
    parser.add_argument("input_file", help="Input KiCad PCB file")
    parser.add_argument("output_file", nargs="?", help="Output KiCad PCB file (default: input_routed.kicad_pcb)")
    parser.add_argument("--output", metavar="FILE",
                        help="Output KiCad PCB file (named alias for the positional output_file)")
    parser.add_argument("net_patterns", nargs="*", help="Net names or wildcard patterns to route (default: '*' = all nets)")
    parser.add_argument("--nets", "-n", nargs="+", help="Net names or wildcard patterns to route (alternative to positional args)")
    parser.add_argument("--overwrite", "-O", action="store_true",
                        help="Overwrite input file instead of creating _routed copy")

    # Ordering and strategy options
    parser.add_argument("--ordering", "-o", choices=["inside_out", "mps", "original"],
                        default="mps",
                        help="Net ordering strategy: mps (default, crossing conflicts), inside_out, or original")
    parser.add_argument("--direction", "-d", choices=["forward", "backward"],
                        default=None,
                        help="Direction search order for each net route")
    parser.add_argument("--no-bga-zones", nargs="*", default=None,
                        help="Disable BGA exclusion zones. No args = disable all. With component refs (e.g., U1 U3) = disable only those.")
    parser.add_argument("--layers", "-l", nargs="+",
                        default=['F.Cu', 'B.Cu'],
                        help="Routing layers to use (default: F.Cu B.Cu)")
    parser.add_argument("--layer-costs", nargs="+", type=float, default=None,
                        help="Per-layer cost multipliers (1.0-1000, or any negative value e.g. -1 = "
                             "forbidden: the layer is an obstacle / via span but carries no routed copper), one per --layers "
                             "entry, to bias which layer(s) coupled diff pairs prefer (e.g. '1 1 1 3' "
                             "to discourage the 4th layer). Default: 1.0 on every layer "
                             "(behavior unchanged). Another count is refused. Matches route.py / route_planes.")

    # Track and via geometry
    parser.add_argument("--track-width", type=float, default=None,
                        help="Differential-pair leg width in mm (default: the board Default "
                             "net-class diff_pair_width, else 0.3). With --impedance it is the "
                             "min-width floor and the no-stackup fallback (per-layer impedance "
                             "width can only widen it), not ignored.")
    parser.add_argument("--impedance", type=float, default=None,
                        help="Target differential impedance in ohms (e.g., 100). Calculates track width per layer from board stackup using --diff-pair-gap as spacing.")
    parser.add_argument("--impedance-declare-only", action="store_true",
                        help="With --impedance: RECORD the target ohms for these nets in the "
                             "project (net_impedance, declare_only) and change NOTHING "
                             "else -- the nets route as without --impedance, at the "
                             "project's own pair width and gap. check_impedance.py then grades the "
                             "shipped copper against the ohms; a later step never "
                             "recomputes widths from such a record (#1630). For a "
                             "pair class the project sized itself.")
    parser.add_argument("--coplanar-gap", type=float, default=defaults.COPLANAR_GAP,
                        help="Declare that the pairs in this call run through a ground "
                             "pour on their OWN layer, this far (mm) from each trace's "
                             "OUTER edge. Outer layers then use the coplanar-waveguide-"
                             "over-ground model instead of microstrip, giving a NARROWER "
                             "trace for the same target ohms. Applies to EVERY pair in "
                             "the call (unlike route.py there is no --coplanar-nets: the "
                             "diff engine bakes one width per layer into the obstacle "
                             "map). Split interfaces into separate calls to mix. The pour "
                             "does not exist yet, so this is a DECLARATION: pour with a "
                             "matching 'route_planes --zone-clearance' and verify with "
                             "'check_impedance.py --coplanar-gap'. Requires --impedance.")
    parser.add_argument("--clearance", type=float, default=None,
                        help="Copper clearance of the DEFAULT net class for this run, in mm; "
                             "other classes route at their own clearance (pairwise max). When "
                             f"OMITTED, the board's Default class, else {defaults.CLEARANCE}. "
                             "--clearance-ceiling caps every class that asks no more than the board's ordinary nets. "
                             "Use --net-clearances <json> for explicit per-net values.")
    parser.add_argument("--net-clearances", metavar="JSON", default=None,
                        help="Explicit override for the cross-class clearance map: a JSON object "
                             "mapping net name -> that net's net-class clearance in mm. When OMITTED, "
                             "the map is AUTO-READ from the sibling .kicad_pro's non-Default "
                             "netclasses (all-Default boards -> empty -> inert). Every pre-placed AND "
                             "in-run obstacle of a different class is priced at max(routing floor, "
                             "that obstacle net's own clearance) = KiCad's cross-class max(A,B). The "
                             "GUI derives the same map from the board's live net classes.")
    parser.add_argument("--via-span", nargs=2, default=None, metavar=("TOP", "BOTTOM"),
                        help="Lay vias that join only this run of neighbouring copper "
                             "layers (e.g. F.Cu In1.Cu: micro vias), and route the pairs "
                             "on those layers only, as route.py's --via-span does. "
                             "Default: through vias (#1842)")
    parser.add_argument("--via-span-type", choices=("micro", "blind", "buried"),
                        default=None,
                        help="The via type written for --via-span (default: from where "
                             "the span sits in the stack)")
    parser.add_argument("--via-size", type=float, default=None,
                        help="Via outer diameter in mm (default: the board Default net-class via, else 0.5)")
    parser.add_argument("--via-drill", type=float, default=None,
                        help="Via drill size in mm (default: the board Default net-class via drill, else 0.3)")

    # Router algorithm parameters
    parser.add_argument("--grid-step", type=float, default=defaults.GRID_STEP,
                        help="Grid resolution in mm (default: 0.1)")
    parser.add_argument("--via-cost", type=int, default=defaults.VIA_COST,
                        help=f"Penalty for placing a via, in 0.1mm grid steps (default: {defaults.VIA_COST}, doubled for diff pairs; mm-equivalent at any --grid-step)")
    parser.add_argument("--via-proximity-cost", type=int, default=defaults.VIA_PROXIMITY_COST,
                        help="Via cost multiplier in stub/BGA proximity zones (default: 10, 0=no extra cost)")
    parser.add_argument("--max-iterations", type=int, default=defaults.MAX_ITERATIONS,
                        help="Max A* iterations before giving up (default: 200000)")
    parser.add_argument("--max-probe-iterations", type=int, default=defaults.MAX_PROBE_ITERATIONS,
                        help="Max iterations for quick probe phase per direction (default: 5000)")
    parser.add_argument("--heuristic-weight", type=float, default=defaults.HEURISTIC_WEIGHT,
                        help=f"A* heuristic weight, higher=faster but less optimal (default: {defaults.HEURISTIC_WEIGHT})")
    parser.add_argument("--proximity-heuristic-factor", type=float,
                        default=defaults.PROXIMITY_HEURISTIC_FACTOR,
                        help=f"Factor for proximity-aware A* heuristic (default: {defaults.PROXIMITY_HEURISTIC_FACTOR}, 0=disabled)")
    parser.add_argument("--turn-cost", type=int, default=defaults.TURN_COST,
                        help="Penalty for direction changes, encourages straighter paths (default: 1000)")
    parser.add_argument("--direction-preference-cost", type=int, default=defaults.DIRECTION_PREFERENCE_COST,
                        help=f"Penalty for non-preferred layer direction, 0=disabled (default: {defaults.DIRECTION_PREFERENCE_COST})")
    retired_flags.add_bus_mode(parser)
    parser.add_argument("--keepout", action="store_true",
                        help="Keep routed tracks out of polygons drawn on a User layer (issue #27)")
    parser.add_argument("--keepout-layer", type=str, default=defaults.KEEPOUT_LAYER,
                        help=f"User layer the keepout polygons are drawn on (default: {defaults.KEEPOUT_LAYER})")

    # Stub proximity penalty
    parser.add_argument("--stub-proximity-radius", type=float, default=defaults.STUB_PROXIMITY_RADIUS,
                        help="Radius around stubs to penalize routing in mm (default: 2.0)")
    parser.add_argument("--stub-proximity-cost", type=float, default=defaults.STUB_PROXIMITY_COST,
                        help="Cost penalty near stubs in mm equivalent (default: 0.2)")

    # BGA proximity penalty
    parser.add_argument("--bga-proximity-radius", type=float, default=defaults.BGA_PROXIMITY_RADIUS,
                        help="Radius around BGA edges to penalize routing in mm (default: 7.0)")
    parser.add_argument("--bga-proximity-cost", type=float, default=defaults.BGA_PROXIMITY_COST,
                        help="Cost penalty near BGA edges in mm equivalent (default: 0.2)")

    # Track proximity penalty (same layer only)
    parser.add_argument("--track-proximity-distance", type=float, default=defaults.TRACK_PROXIMITY_DISTANCE,
                        help="Radius around routed tracks in mm, same layer only (0 = disabled, default: 2.0)")
    parser.add_argument("--track-proximity-cost", type=float, default=defaults.TRACK_PROXIMITY_COST,
                        help="Cost penalty near routed tracks (0 = disabled, default: 0.0)")

    # Pairwise keep-away between net groups (#1146), as route.py's
    parser.add_argument("--keep-away", nargs="+", action="extend", metavar="AGG:VICTIM:GAP",
                        help="Soft keep-away between two net groups, repeatable: while a pair "
                             "with a net on one side routes, cells where it would sit closer "
                             "than GAP mm (edge to edge, same layer) to copper of the other "
                             "side (pads, tracks, vias and pours; a pour's band from its zone "
                             "outline) cost --keep-away-cost. AGG:VICTIM:GAP:adjacent also "
                             "prices the other side's copper on the copper layers next to the "
                             "routed one, in plan view. Each side is comma-separated net "
                             "patterns as in --nets and/or net classes as class=NAME, e.g. "
                             "'class=Clocks:/AUDIO_*:0.5'. Nets of one side route against "
                             "each other at the normal clearance. GAP is at most 10 mm; rules "
                             "are split on spaces, so write a space inside a name as '?'. The "
                             "run reports per net the length left inside a band, and what "
                             "it did not measure (JSON_SUMMARY keep_away).")
    parser.add_argument("--keep-away-free", type=float, default=defaults.KEEP_AWAY_FREE,
                        help=f"Within this many mm of the routed pair's own pads the keep-away "
                             f"band is not priced (default: {defaults.KEEP_AWAY_FREE})")
    parser.add_argument("--keep-away-cost", type=float, default=defaults.KEEP_AWAY_COST,
                        help=f"Cost per cell inside a keep-away band, mm equivalent (0 = measure "
                             f"and report only, default: {defaults.KEEP_AWAY_COST})")

    # Differential pair routing options
    parser.add_argument("--diff-pair-gap", type=float, default=None,
                        help="Gap between P and N traces of differential pairs in mm "
                             "(default: the board Default net-class diff_pair_gap, else 0.101)")
    parser.add_argument("--diff-pair-centerline-setback", type=float, default=None,
                        help="Distance in front of stubs to start centerline route in mm (default: 2x P-N spacing)")
    parser.add_argument("--min-turning-radius", type=float, default=0.2,
                        help="Minimum turning radius for pose-based routing in mm (default: 0.2)")
    parser.add_argument("--polarity-swap-nets", nargs="+", metavar="PATTERN",
                        help="Glob patterns naming the diff pairs ALLOWED to resolve a P/N "
                             "polarity mismatch by swapping pad net assignments (#279). "
                             "Omit for no swaps ever (default - a swap is only harmless when "
                             "an endpoint can compensate, e.g. FPGA generic I/O; never USB); "
                             "pass '*' to allow all pairs. Same matcher as --nets.")
    parser.add_argument("--no-stub-layer-swap", action="store_true",
                        help="Disable stub layer switching optimization (enabled by default)")
    parser.add_argument("--no-crossing-layer-check", action="store_true",
                        help="Count crossings regardless of layer overlap (by default, only same-layer crossings count)")
    parser.add_argument("--no-gnd-vias", action="store_true",
                        help="Disable GND via placement near diff pair signal vias (enabled by default)")
    parser.add_argument("--can-swap-to-top-layer", action="store_true",
                        help="Allow swapping stubs to F.Cu (top layer). Off by default due to via clearance issues.")
    parser.add_argument("--swappable-nets", nargs="+",
                        help="Glob patterns for diff pair nets that can have targets swapped (e.g., 'rx1_*')")
    parser.add_argument("--schematic-dir", default=None,
                        help="Directory containing .kicad_sch files to update with pad swaps (default: no schematic update)")
    parser.add_argument("--crossing-penalty", type=float, default=defaults.CROSSING_PENALTY,
                        help="Penalty for crossing assignments in target swap optimization (default: 1000.0)")
    parser.add_argument("--mps-reverse-rounds", action="store_true",
                        help="Reverse MPS round order: route most-conflicting groups first instead of least-conflicting")
    parser.add_argument("--mps-layer-swap", action="store_true",
                        help="Enable MPS-aware layer swaps to reduce crossing conflicts")
    parser.add_argument("--mps-segment-intersection", action="store_true",
                        help="Force MPS to use segment intersection for crossing detection")
    parser.add_argument("--json-out", metavar="FILE", default=None,
                        help="Also write the run's JSON_SUMMARY to FILE (route.py's flag, same "
                             "meaning), with the via-in-pad record the printed line predates. A "
                             "run with nothing to route writes a document whose 'status' says why. "
                             "Prefer this over parsing stdout.")
    parser.add_argument("--keep-input-copper", action="store_true",
                        help="Treat the input file's own copper as read-only in the post-route "
                             "cleanup passes (see route.py --keep-input-copper)")

    # Length matching options
    parser.add_argument("--length-match-group", action="append", nargs="+", dest="length_match_groups",
                        help="Net patterns to length-match as a group (can be repeated). Use 'auto' for DRAM auto-grouping "
                             "(DDR2-5, LPDDR4/5: byte lanes plus one command/address group)")
    parser.add_argument("--length-match-tolerance", type=float, default=None,
                        help="Acceptable length variance within group in mm (default: 0.1). "
                             "Given, it is also every matched pair's P/N skew, over a "
                             ".kicad_dru P/N skew rule's; omitted, a pair such a rule binds "
                             "is matched to the rule's max (#1503)")
    parser.add_argument("--meander-amplitude", type=float, default=defaults.MEANDER_AMPLITUDE,
                        help="Height of meander perpendicular to trace in mm (default: 1.0)")
    parser.add_argument("--meander-spacing", type=float, default=defaults.MEANDER_SPACING,
                        help="Centre-to-centre spacing of adjacent single-ended meander arms, in "
                             "multiples of the net's routed track width; used for intra-pair P/N "
                             "and AC-coupled matching (default: 2.0 = 2W). Pair-centerline "
                             "meanders scale with the pair gap instead (--diff-chamfer-extra).")

    # Time matching options (alternative to length matching)
    parser.add_argument("--time-matching", action="store_true",
                        help="Match by propagation time instead of length (accounts for layer dielectric)")
    parser.add_argument("--time-match-tolerance", type=float, default=defaults.TIME_MATCH_TOLERANCE,
                        help="Acceptable time variance in picoseconds (default: 1.0)")

    parser.add_argument("--diff-chamfer-extra", type=float, default=1.5,
                        help="Chamfer multiplier for diff pair meanders (default: 1.5, >1 avoids P/N crossings)")
    parser.add_argument("--diff-pair-intra-match", action="store_true",
                        help="Enable intra-pair P/N length matching (add meanders to shorter track of each diff pair)")
    parser.add_argument("--diff-pair-intra-lane", nargs='+', default=None,
                        metavar="LANE",
                        help="Match, record and grade each intra-matched pair on its "
                             "lane -- the copper path between two pads -- instead of "
                             "total copper, so a branch to a third pad counts as a stub "
                             "(#1869): 'auto' (the two terminals the pair step routes "
                             "the pair between) or one or more P_NET=REF.PAD:REF.PAD (the "
                             "N member's pads are its pads on the same two parts, unless "
                             "it is named too: name both members, P_NET=... N_NET=..., "
                             "of a pair whose members end on different parts, such as a "
                             "series resistor or capacitor per member). For --ac-couple-match "
                             "give lanes for the entire chain. Exclude named AC lanes "
                             "from --polarity-swap-nets. A binding skew rule keeps "
                             "the entire chain on total copper. Takes "
                             "--diff-pair-intra-match; a pair a .kicad_dru skew rule binds "
                             "is matched on total copper, as KiCad grades the rule. "
                             "Default: total copper, as KiCad's skew DRC measures.")
    parser.add_argument("--ac-couple-match", action="store_true",
                        help="End-to-end length-match AC-coupled differential pairs split by series DC-blocking "
                             "caps (#196): auto-detect the cap chain, match the concatenated P path vs the N path, "
                             "and place the compensating meanders on whichever segment has room. Off by default.")

    parser.add_argument("--quick", nargs='?', const=1, default=0, type=int,
                        choices=(0, 1, 2), metavar='LEVEL',
                        help="Route to judge, not to ship (route.py's --quick). "
                             "--quick 2, the seed judge: skip the passes that "
                             "only polish copper for shipping (cleanup, seam "
                             "re-asks, plane fragility). Level 1 changes "
                             "nothing here.")

    # Rip-up and retry options
    parser.add_argument("--max-ripup", type=int, default=defaults.MAX_RIPUP,
                        help="Maximum blockers to rip up at once during rip-up and retry (default: 3)")
    parser.add_argument("--ripup-blocker-select",
                        choices=list(defaults.RIPUP_BLOCKER_SELECT_CHOICES),
                        default=defaults.RIPUP_BLOCKER_SELECT,
                        help="""Blocker SELECTION algorithm for the rip-up ladder (see route.py --help / docs/rip-up-reroute.md)""")
    parser.add_argument("--max-setback-angle", type=float, default=45.0,
                        help="Maximum angle (degrees) for setback position search (default: 45.0)")
    parser.add_argument("--routing-clearance-margin", type=float, default=defaults.ROUTING_CLEARANCE_MARGIN,
                        help="Multiplier on the track-to-via distance that sets the "
                             "P/N via offset and the centerline's via keep-out "
                             "(1.0 = minimum DRC)")
    parser.add_argument("--hole-to-hole-clearance", type=float, default=None,
                        help="Minimum clearance between drill holes in mm. Default: the "
                             f"board's own min_hole_to_hole constraint, else {defaults.HOLE_TO_HOLE_CLEARANCE}.")
    parser.add_argument("--board-edge-clearance", type=float, default=None,
                        help="Clearance from board edge in mm. Default: the board's own "
                             f"min_copper_edge_clearance constraint, else {defaults.BOARD_EDGE_CLEARANCE}.")
    parser.add_argument("--same-net-pad-clearance", type=float, default=None,
                        help="Edge-to-edge clearance (mm) between EVERY placed via and "
                             "same-net pads (#581). > 0 keeps vias off same-net SMD pads "
                             "AND off the net's solder-paste openings (#962) (escape vias, "
                             "via-in-pad rescue, tap vias) and is recorded "
                             "in the sibling .kicad_pro so later chain steps inherit it; "
                             "-1 explicitly allows via-in-pad. Default: the project's "
                             "recorded value, else via-in-pad allowed.")
    parser.add_argument("--max-turn-angle", type=float, default=180.0,
                        help="Max cumulative turn angle (degrees) before reset, to prevent U-turns (default: 180)")

    # Vertical alignment attraction options
    parser.add_argument("--vertical-attraction-radius", type=float, default=defaults.VERTICAL_ATTRACTION_RADIUS,
                        help="Radius in mm for cross-layer track attraction (0 = disabled, default: 1.0)")
    parser.add_argument("--vertical-attraction-cost", type=float, default=defaults.VERTICAL_ATTRACTION_COST,
                        help="Cost bonus for aligning with tracks on other layers (0 = disabled, default: 0.0)")

    # Ripped route avoidance options
    parser.add_argument("--ripped-route-avoidance-radius", type=float, default=defaults.RIPPED_ROUTE_AVOIDANCE_RADIUS,
                        help=f"Radius in mm around ripped route segments/vias for soft penalty (default: {defaults.RIPPED_ROUTE_AVOIDANCE_RADIUS})")
    parser.add_argument("--ripped-route-avoidance-cost", type=float, default=defaults.RIPPED_ROUTE_AVOIDANCE_COST,
                        help=f"Soft penalty other nets pay to route through a ripped net's former corridor, reserving it for that net's reroute (the ripped net itself never pays it; 0 = disabled, default: {defaults.RIPPED_ROUTE_AVOIDANCE_COST})")

    # Debug options
    parser.add_argument("--debug-lines", action="store_true",
                        help="Output debug geometry on User.3 (connectors), User.4 (stub dirs), User.5 (exclusion zones), "
                             "User.6 (position labels), User.8 (simplified), User.9 (raw A*)")
    parser.add_argument("--verbose", "-v", action="store_true",
                        help="Print detailed diagnostic output (setback checks, etc.)")
    parser.add_argument("--skip-routing", action="store_true",
                        help="Skip actual routing, only do swaps and write debug info")
    parser.add_argument("--debug-memory", action="store_true",
                        help="Print memory usage statistics at key points during routing")
    parser.add_argument("--preserve-passing", action="store_true",
                        help="Stage a --force-reroute in separate files. Reuse the input on "
                             "loss of a recorded pass, a new open, a DRC or reference-plane regression. "
                             "Recorded coplanar gaps require fresh KiCad fills. "
                             "See improvement_gate in --json-out. CLI file workflow only.")
    parser.add_argument("--force-reroute", action="store_true",
                        help="Rip and re-route AS PAIRS every differential pair "
                             "selected by --nets, even if already fully connected "
                             "(route.py --force-reroute routes single-ended and "
                             "would de-pair them). Requires an explicit --nets "
                             "scope. Protected pairs (routed diff pairs, "
                             "length-matched groups) are skipped unless both "
                             "members are named EXACTLY in --nets (no glob); "
                             "KiCad-locked copper is never ripped; plane "
                             "(zone-owning) nets are skipped. A pair whose "
                             "re-route lands no copper gets its original back.")
    parser.add_argument("--add-teardrops", action="store_true",
                        help="Add teardrop settings to all pads and vias in output file")
    from fix_kicad_drc_settings import add_drc_fix_args
    add_drc_fix_args(parser)

    from fab_tiers import (add_fab_tier_args, fab_tier_from_args, set_default_fab_tier,
                           enforce_fab_floors, count_copper_layers_in_file)
    add_fab_tier_args(parser)
    args = __import__("cli_nets").pin_dash_digit_values(parser).parse_args()
    retired_flags.drop_bus_mode(args, 'route_diff.py')
    __import__("cli_nets").refuse_unusable_inputs(parser, args)  # #1410
    # #530: --clearance-ceiling is the clamp switch (see route.py). Given ->
    # non-Default classes capped at min(class, ceiling) + writeback clamps.
    # Omitted -> honor classes: base = --clearance, else the board Default
    # net-class clearance, classes uncapped, writeback preserves.
    # --hole-to-hole-clearance / --board-edge-clearance
    # default to the board's own constraint minimum when omitted. Resolved before
    # enforce_fab_floors; _clamp_netclasses is stashed for drc_fix_kwargs.
    from list_nets import (board_default_netclass_clearance, board_default_netclass_param,
                           resolve_cli_floor)
    # #435: whether the diff geometry was EXPLICITLY set on the CLI. If NOT, each
    # pair falls back engine-side to its OWN netclass diff_pair_gap/width (not the
    # board Default class), so a multi-class board routes every pair to its own
    # impedance geometry. --impedance no longer counts as explicit here (#610):
    # the engine guards the netclass-width path itself when impedance is set, and
    # uses this bit to floor impedance-solved widths at the fab tier instead of
    # the resolved default pair width.
    _dp_width_explicit = args.track_width is not None
    _dp_gap_explicit = args.diff_pair_gap is not None
    if args.keep_away:
        from keep_away import parse_keep_away_rules
        try:
            parse_keep_away_rules(args.keep_away)
        except ValueError as _kae:
            parser.error(f"--keep-away: {_kae}")
    # #1253: a malformed keep_away in the board's design brief, refused as a
    # usage error before the board is parsed (as route.py does).
    from keep_away import read_brief_keep_away, keep_away_knob_error
    try:
        read_brief_keep_away(args.input_file)
    except ValueError as _kae:
        parser.error(str(_kae))
    _kae = keep_away_knob_error(args.keep_away_free, args.keep_away_cost)
    if _kae:
        parser.error(_kae)
    # --track-width IS the diff-pair LEG WIDTH here: when omitted, default to the
    # board's OWN Default net-class diff_pair_width (else routing_defaults), so a
    # bare diff route uses the board's own differential geometry -- parity with the
    # GUI diff tab's per-control override. (May still be overridden by --impedance.)
    # A Default diff_pair_width / diff_pair_gap of 0 is unset, as is an absent
    # one: list_nets.class_diff_pair_geometry, which the GUI tab resolves
    # through too, falls back to the class track width / clearance.
    from list_nets import read_design_rules, class_diff_pair_geometry, positive_mm
    _dflt_cls = {}
    if args.track_width is None or args.diff_pair_gap is None:
        try:
            _dflt_cls = (read_design_rules(args.input_file).get('classes') or {}).get('Default') or {}
        except Exception:                                      # noqa: BLE001
            _dflt_cls = {}
    _dflt_w, _dflt_g = class_diff_pair_geometry(_dflt_cls)

    def _dp_source(key, value):
        if value is None:
            return 'the fallback'
        if positive_mm(_dflt_cls.get(key)) is not None:
            return f"the board Default net-class {key.replace('_', '-')}"
        return (f"the board Default net-class {'track width' if key == 'diff_pair_width' else 'clearance'} "
                f"(its {key.replace('_', '-')} is unset)")
    if args.track_width is None:
        args.track_width = _dflt_w if _dflt_w is not None else defaults.DIFF_PAIR_WIDTH
        print(f"--track-width not given; using {_dp_source('diff_pair_width', _dflt_w)} "
              f"{args.track_width}mm.")
    # via_size / via_drill: when omitted, default to the board's OWN Default
    # net-class value (else the routing_defaults constant).
    _vs_explicit = args.via_size is not None or args.via_drill is not None
    # #2113: an EXPLICIT pair (both given) -- its own ring caps the board
    # ring held when the fab floor pins it (fab_tiers.resolve_via_pair)
    _vp_explicit = args.via_size is not None and args.via_drill is not None
    # #1842: --via-span is checked against the board's own stack, and a micro
    # via span draws the Default class's MICRO via where no size is given.
    # The fab floor's via sizes are a mechanical drill's and do not pin it.
    _micro_span = False
    if getattr(args, 'via_span', None):
        from via_span import (file_copper_layers, resolve_via_span, default_micro_via,
                              laser_drilled)
        _file_copper1842 = file_copper_layers(args.input_file)
        try:
            _span_layers, _span_type = resolve_via_span(
                _file_copper1842, args.via_span[0], args.via_span[1],
                getattr(args, 'via_span_type', None))
        except ValueError as _e:
            parser.error(f"--via-span: {_e}")
        # the GUI's via size / drill controls read the same predicate
        _micro_span = laser_drilled(_file_copper1842, args.via_span,
                                    getattr(args, 'via_span_type', None))
        if _span_type and not any(a in ('--layers', '-l') for a in sys.argv[1:]):
            # no layers were asked for: the pairs route on the span's
            args.layers = list(_span_layers)
        if _micro_span:
            _mdia, _mdrill = default_micro_via(args.input_file)
            for _pname, _val in (('via_size', _mdia), ('via_drill', _mdrill)):
                if getattr(args, _pname, None) is None and _val:
                    setattr(args, _pname, _val)
                    print(f"--{_pname.replace('_', '-')} not given; using the board "
                          f"Default net-class micro via {_val}mm (--via-span).")
            _vs_explicit = True
    for _pname, _nckey, _fallback in (('via_size', 'via_diameter', defaults.VIA_SIZE),
                                      ('via_drill', 'via_drill', defaults.VIA_DRILL)):
        if getattr(args, _pname) is None:
            _v = board_default_netclass_param(args.input_file, _nckey)
            setattr(args, _pname, _v if _v is not None else _fallback)
            print(f"--{_pname.replace('_', '-')} not given; using "
                  f"{'the board Default net-class' if _v is not None else 'the fallback'} "
                  f"{getattr(args, _pname)}mm.")
    # --diff-pair-gap: when omitted, default to the board's OWN Default net-class
    # diff_pair_gap (else the routing_defaults constant).
    if args.diff_pair_gap is None:
        _gap_fallback = getattr(defaults, 'DIFF_PAIR_GAP', 0.101)
        args.diff_pair_gap = _dflt_g if _dflt_g is not None else _gap_fallback
        print(f"--diff-pair-gap not given; using {_dp_source('diff_pair_gap', _dflt_g)} "
              f"{args.diff_pair_gap}mm.")
    # #530 (decision 2): --clearance sets the Default class for the run; the
    # capping (#439) is the explicit --clearance-ceiling: base = min(Default
    # class, ceiling), a non-Default class that asks no more capped at it. Ceiling
    # omitted -> each net routes at its own class (base = the --clearance given,
    # else the board Default class).
    if env_knobs.CLEARANCE_LEGACY_CEILING and args.clearance is not None \
            and getattr(args, 'clearance_ceiling', None) is None:
        args.clearance_ceiling = args.clearance   # replay knob: pre-#530 reading
    _ceiling = getattr(args, 'clearance_ceiling', None)   # None iff omitted
    args._clamp_netclasses = _ceiling is not None
    args._clearance_ceiling = _ceiling
    from fix_kicad_drc_settings import (warn_if_missing_project_floor,
                                        warn_if_class_clearance_relaxed)
    warn_if_missing_project_floor(args.input_file)  # #441: a dropped sibling .kicad_pro strands the DRC floor
    warn_if_class_clearance_relaxed(args.input_file)  # #1160
    _dflt_clr = board_default_netclass_clearance(args.input_file)
    if args.clearance is None:
        args.clearance = _dflt_clr if _dflt_clr is not None else defaults.CLEARANCE
        print(f"--clearance not given; honoring net classes with base = "
              f"{'the board Default net-class' if _dflt_clr is not None else 'the fallback'} "
              f"clearance {args.clearance}mm.")
    else:
        print(f"--clearance {args.clearance}: the Default net class routes at it this run; "
              f"other classes are honoured (pass --clearance-ceiling to cap those that ask no more than the board's ordinary nets).")
    if _ceiling is not None:
        args.clearance = min(args.clearance, _ceiling)
        if env_knobs.CLEARANCE_LEGACY_CEILING and _dflt_clr is not None:
            args.clearance = min(_dflt_clr, _ceiling)   # pre-#530: run = min(Default, ceiling)
        print(f"--clearance-ceiling {_ceiling}: the Default net class and every class that asks no more are capped at it (#439).")
    # #441: a diff-pair coupling gap below clearance is graded as a clearance
    # violation by KiCad (P<->N are different nets). Raise the gap to the clearance
    # floor now that both are resolved, for the post-route .kicad_pro writeback, so
    # the written diff_pair_gap never drops under the class clearance. The ENGINE
    # gets the gap as asked -- as the GUI's Differential tab passes it -- and
    # floors each pair itself: at the clearance (#441, said there), or, for a
    # pair a rule binding its P against its N grades, at that rule (#1293,
    # #1526, #1542). The writeback ignores the gap (#842) anyway.
    args._engine_diff_pair_gap = args.diff_pair_gap
    if args.diff_pair_gap is not None and args.clearance and args.diff_pair_gap < args.clearance:
        args.diff_pair_gap = args.clearance
    # Shared resolver: a declared 0 is UNSET, the same rule the placement half
    # of the loop applies (list_nets.resolve_cli_floor).
    args.hole_to_hole_clearance = resolve_cli_floor(
        args.input_file, 'hole_to_hole', args.hole_to_hole_clearance,
        defaults.HOLE_TO_HOLE_CLEARANCE, '--hole-to-hole-clearance')
    args.board_edge_clearance = resolve_cli_floor(
        args.input_file, 'board_edge_clearance', args.board_edge_clearance,
        defaults.BOARD_EDGE_CLEARANCE, '--board-edge-clearance')
    set_default_fab_tier(*fab_tier_from_args(args))
    __import__('fab_tiers').set_policy_from_args(args, args.input_file)  # #857
    _pinned_floors = enforce_fab_floors(
        count_copper_layers_in_file(args.input_file),
        via_explicit=_vp_explicit,
        track_width=getattr(args, 'track_width', None),
        clearance=getattr(args, 'clearance', None),
        clearance_ceiling=getattr(args, 'clearance_ceiling', None),
        via_size=None if _micro_span else getattr(args, 'via_size', None),
        via_drill=None if _micro_span else getattr(args, 'via_drill', None),
        hole_to_hole_clearance=getattr(args, 'hole_to_hole_clearance', None),
        board_edge_clearance=getattr(args, 'board_edge_clearance', None),
        # The diff-pair P/N gap is copper-to-copper spacing; floor it at the fab
        # copper-clearance min too (parity with the GUI). Impedance may raise the
        # width/gap per layer above this, never below.
        diff_pair_gap=getattr(args, 'diff_pair_gap', None))
    # Below-floor params are pinned up to the fab floor (warned); apply the clamps.
    for _pname, _pfloor in _pinned_floors.items():
        setattr(args, _pname, _pfloor)
    args._clearance_ceiling = getattr(args, 'clearance_ceiling', None)

    # --output is a named alias for the positional output_file; reject giving both differently.
    if args.output is not None:
        if args.output_file is not None and args.output_file != args.output:
            parser.error("specify the output path once: positional output_file OR --output, not both")
        args.output_file = args.output

    # Handle output file: use --overwrite, explicit output, or auto-generate with _routed suffix
    if args.output_file is None:
        if args.overwrite:
            args.output_file = args.input_file
        else:
            # Auto-generate output filename: input.kicad_pcb -> input_routed.kicad_pcb
            base, ext = os.path.splitext(args.input_file)
            args.output_file = base + '_routed' + ext
            print(f"Output file: {args.output_file}")

    # Load PCB to expand wildcards
    print(f"Loading {args.input_file} to expand net patterns...")
    pcb_data = parse_kicad_pcb(args.input_file)

    # Combine positional net_patterns and --nets argument
    all_patterns = list(args.net_patterns) if args.net_patterns else []
    if args.nets:
        all_patterns.extend(args.nets)

    # Accept comma-separated patterns inside one token, e.g.
    # --nets "/DVI_CK_P,/DVI_CK_N" (issue #143): split so each is matched on its
    # own instead of as a single glob containing a comma (which matches nothing).
    # But a token that matches a net as it stands is left whole: a sheet may have
    # commas in its name, and with it each of its nets.
    real_names = {n.name for n in pcb_data.nets.values() if n.name}
    all_patterns = [p.strip() for token in all_patterns
                    for p in ([token] if any(nm in real_names for nm in expand_net_patterns(pcb_data, [token])) else token.split(','))
                    if p.strip()]

    # --force-reroute rips every selected pair; without an explicit scope that
    # would be every pair on the board (route.py refuses the same way).
    if args.force_reroute and not all_patterns:
        parser.error("--force-reroute requires an explicit net scope "
                     "(--nets or positional patterns): it rips every "
                     "selected pair")

    # Default to "*" (all nets) if no patterns specified
    if not all_patterns:
        all_patterns = ["*"]

    # Warn loudly about any pattern that matches no REAL net, instead of silently
    # routing fewer pairs than asked for (issue #143). expand_net_patterns passes
    # an exact name through even when the board has no such net, so check the
    # expansion against the actual net names.
    for pat in all_patterns:
        if pat == "*":
            continue
        if not any(nm in real_names for nm in expand_net_patterns(pcb_data, [pat])):
            print(f"WARNING: net pattern '{pat}' matched no net in this board.")

    # Expand patterns to net names, but for the couples that are no pair for all their names
    net_names, none = expand_pair_patterns(pcb_data, all_patterns)
    for couple in none:
        print(f"No pair: {couple.p} / {couple.n}: {couple.why}. Name the two in --nets to lay them as one all the same")

    if not net_names:
        print("No nets matched the given patterns!")
        sys.exit(1)

    print(f"Routing {len(net_names)} nets as differential pairs: {net_names[:5]}{'...' if len(net_names) > 5 else ''}")

    # Cross-class clearance map (KiCad max(classA, classB)): explicit --net-clearances
    # JSON overrides; otherwise auto-read the board's non-Default netclasses from the
    # sibling .kicad_pro. All-Default boards -> empty map -> inert (byte-identical).
    _net_clearances_map = None
    if args.net_clearances:
        # The Differential tab reads its Net Clearances File the same way.
        from list_nets import load_net_clearances, net_clearance_map_by_name
        _net_clearances_map = net_clearance_map_by_name(
            pcb_data.nets, load_net_clearances(args.net_clearances))
        print(f"Loaded per-net clearances for {len(_net_clearances_map)}/{len(pcb_data.nets)} nets "
              f"from {args.net_clearances}")
    else:
        from list_nets import net_clearance_map_by_id
        _net_clearances_map = net_clearance_map_by_id(
            args.input_file, {_nid: _net.name for _nid, _net in pcb_data.nets.items()})
        # #439/#530: when --clearance-ceiling was GIVEN, cap each class at
        # min(class, ceiling) (stock classes are aspirational). Without it the
        # classes are honored in full.
        if _net_clearances_map and args._clamp_netclasses:
            from fab_tiers import cap_net_clearances
            _net_clearances_map = cap_net_clearances(
                _net_clearances_map, args._clearance_ceiling,
                net_names={_nid: _net.name for _nid, _net in pcb_data.nets.items()},
                board_path=args.input_file)
        if _net_clearances_map:
            _classes = sorted({round(v, 4) for v in _net_clearances_map.values()})
            _mode = (f"capped at --clearance-ceiling {args._clearance_ceiling}"
                     if args._clamp_netclasses
                     else "honored in full (no --clearance-ceiling)")
            print(f"Netclass clearances for {len(_net_clearances_map)} net(s), {_mode} "
                  f"(mm: {_classes}); diff-pair routing respects cross-class max(A,B). "
                  f"Override with --net-clearances.")

    if args.preserve_passing:
        from pair_retry import stage_retry
        retry = stage_retry(args, _retry_members(pcb_data, net_names), parser)

    from progress_stages import line_callback
    batch_route_diff_pairs(args.input_file, args.output_file, net_names,
                net_clearances=_net_clearances_map,
                # (KRT_PROGRESS lines for a front-end running this as a child)
                progress_callback=line_callback(),
                quick=args.quick,
                direction_order=args.direction,
                ordering_strategy=args.ordering,
                disable_bga_zones=args.no_bga_zones,
                layers=args.layers,
                layer_costs=args.layer_costs,
                track_width=args.track_width,
                impedance=args.impedance,
                impedance_declare_only=args.impedance_declare_only,
                coplanar_gap=args.coplanar_gap,
                clearance=args.clearance,
                via_size=args.via_size,
                via_drill=args.via_drill,
                via_span=args.via_span, via_span_type=args.via_span_type,
                via_from_class=not _vs_explicit,
                grid_step=args.grid_step,
                via_cost=args.via_cost,
                max_iterations=args.max_iterations,
                max_probe_iterations=args.max_probe_iterations,
                heuristic_weight=args.heuristic_weight,
                proximity_heuristic_factor=args.proximity_heuristic_factor,
                turn_cost=args.turn_cost,
                direction_preference_cost=args.direction_preference_cost,
                keepout_enabled=args.keepout,
                keepout_layer=args.keepout_layer,
                stub_proximity_radius=args.stub_proximity_radius,
                stub_proximity_cost=args.stub_proximity_cost,
                via_proximity_cost=args.via_proximity_cost,
                bga_proximity_radius=args.bga_proximity_radius,
                bga_proximity_cost=args.bga_proximity_cost,
                track_proximity_distance=args.track_proximity_distance,
                track_proximity_cost=args.track_proximity_cost,
                keep_away=args.keep_away,
                keep_away_free=args.keep_away_free,
                keep_away_cost=args.keep_away_cost,
                diff_pair_gap=args._engine_diff_pair_gap,
                diff_pair_width_from_class=not _dp_width_explicit,
                diff_pair_gap_from_class=not _dp_gap_explicit,
                diff_pair_centerline_setback=args.diff_pair_centerline_setback,
                min_turning_radius=args.min_turning_radius,
                debug_lines=args.debug_lines,
                verbose=args.verbose,
                polarity_swap_nets=args.polarity_swap_nets,
                max_rip_up_count=args.max_ripup,
                ripup_blocker_select=args.ripup_blocker_select,
                max_setback_angle=args.max_setback_angle,
                enable_layer_switch=not args.no_stub_layer_swap,
                crossing_layer_check=not args.no_crossing_layer_check,
                can_swap_to_top_layer=args.can_swap_to_top_layer,
                swappable_net_patterns=args.swappable_nets,
                crossing_penalty=args.crossing_penalty,
                skip_routing=args.skip_routing,
                routing_clearance_margin=args.routing_clearance_margin,
                hole_to_hole_clearance=args.hole_to_hole_clearance,
                board_edge_clearance=args.board_edge_clearance,
                same_net_pad_clearance=args.same_net_pad_clearance,
                max_turn_angle=args.max_turn_angle,
                gnd_via_enabled=not args.no_gnd_vias,
                vertical_attraction_radius=args.vertical_attraction_radius,
                vertical_attraction_cost=args.vertical_attraction_cost,
                ripped_route_avoidance_radius=args.ripped_route_avoidance_radius,
                ripped_route_avoidance_cost=args.ripped_route_avoidance_cost,
                length_match_groups=args.length_match_groups,
                length_match_tolerance=(defaults.LENGTH_MATCH_TOLERANCE
                                        if args.length_match_tolerance is None
                                        else args.length_match_tolerance),
                intra_pair_tolerance=args.length_match_tolerance,
                meander_amplitude=args.meander_amplitude,
                meander_spacing=args.meander_spacing,
                time_matching=args.time_matching,
                time_match_tolerance=args.time_match_tolerance,
                diff_chamfer_extra=args.diff_chamfer_extra,
                diff_pair_intra_match=args.diff_pair_intra_match,
                diff_pair_intra_lane=args.diff_pair_intra_lane,
                ac_couple_match=args.ac_couple_match,
                debug_memory=args.debug_memory,
                mps_reverse_rounds=args.mps_reverse_rounds,
                mps_layer_swap=args.mps_layer_swap,
                mps_segment_intersection=args.mps_segment_intersection,
                keep_input_copper=args.keep_input_copper,
                schematic_dir=args.schematic_dir,
                add_teardrops=args.add_teardrops,
                force_reroute=args.force_reroute,
                net_name_patterns=all_patterns,
                json_out=args.json_out)

    # Make the output project's DRC design rules consistent with the floors we
    # just routed to (issue #160), mirroring route.py, so a manual DRC in KiCad
    # flags only genuine problems instead of stock-default noise.
    _wrote_output = (not args.skip_routing and args.output_file
                     and os.path.isfile(args.output_file))
    if not args.no_fix_drc_settings and _wrote_output:
        try:
            import clearance_ledger
            eff_clearance = clearance_ledger.effective(args.clearance)
            if eff_clearance < args.clearance:
                print(f"  Min clearance used: {eff_clearance:.4g} mm "
                      f"(below nominal {args.clearance:.4g}) - grading at this floor")
            from fix_kicad_drc_settings import (fix_project_for_output, drc_fix_kwargs,
                                                step_hole_clearance)
            # #1369: the copper-to-hole floor this step HELD (the board's own
            # min_hole_clearance), lowered only to what its own copper needs --
            # not the copper clearance, which the delivered fill then followed.
            _hole_clr = step_hole_clearance(args.input_file, args.output_file,
                                            eff_clearance)
            fix_project_for_output(
                args.output_file, input_pcb=args.input_file,
                clearance=eff_clearance, hole_clearance=_hole_clr,
                hole_to_hole=args.hole_to_hole_clearance,
                edge_clearance=args.board_edge_clearance, track_width=args.track_width,
                # #1842: a micro via span's size is a micro via's; it is no
                # statement about the board's via or drilled-hole minimums
                via_diameter=None if _micro_span else args.via_size,
                via_drill=None if _micro_span else args.via_drill,
                diff_pair_gap=args.diff_pair_gap, diff_pair_width=args.track_width,
                **drc_fix_kwargs(args))
        except Exception as e:
            print(f"  (skipped DRC-settings fix: {e})")
    elif _wrote_output and getattr(args, 'escalation', None) == 'off':
        # --escalation off with the writeback off: name what on the board
        # sits below its declared rules (input copper -- the router's never
        # does; with the writeback on, fix_project_for_output names them).
        try:
            from fix_kicad_drc_settings import report_below_project_rules
            report_below_project_rules(args.output_file)
        except Exception as e:                               # noqa: BLE001
            print(f"  (skipped the below-rule report: {e})")
    if _wrote_output:
        # #521: record this step's protection-worthy nets (routed diff pairs,
        # matched groups) and impedance declarations in the output project so
        # later steps refuse to rip the former and redo the latter at the same
        # widths. Independent of the DRC-floor writeback (#1415):
        # --no-fix-drc-settings keeps the floors from being lowered, it must
        # not void the records.
        try:
            from protected_nets import (consume_protection_candidates,
                                        consume_impedance_specs,
                                        persist_protected_nets,
                                        persist_impedance_specs, pro_path_for_board)
            _pro = pro_path_for_board(args.output_file)
            persist_protected_nets(_pro, consume_protection_candidates())
            persist_impedance_specs(_pro, consume_impedance_specs())
            # #1503: the pairs matched P to N, and the skew each was matched to
            from protected_nets import (consume_intra_pair_tolerances,
                                        persist_intra_pair_tolerances)
            persist_intra_pair_tolerances(_pro, consume_intra_pair_tolerances())
            # #581: an explicit active flag on this step is recorded so later
            # chain steps keep their vias off same-net pads too.
            if getattr(args, 'same_net_pad_clearance', None) is not None \
                    and args.same_net_pad_clearance > 0:
                from protected_nets import persist_same_net_pad_clearance
                persist_same_net_pad_clearance(_pro, args.same_net_pad_clearance)
        except Exception as e:
            print(f"  (skipped protected-nets record: {e})")

    # The other false success -- the patterns
    # matched no pair at all, which used to print `Error:` and exit 0 because
    # main called the router as a bare statement. Measured: a shell rewrote
    # every `/IO_Banks/Z*` argument into a Windows path and 14 patterns matched
    # nothing.
    if _NO_PAIRS_MATCHED:
        print("route_diff: the --nets patterns matched no differential pair, "
              "so nothing was routed. Exiting non-zero so a chained caller "
              "does not read this as success.", file=sys.stderr)
        sys.exit(2)

    # #857: the Design rules line and --strict-sizes exit 3, shared with
    # every routing CLI (found reviewing #1282: route_diff accepted the flag
    # and never acted on it).
    from fab_tiers import finish_design_rules
    _rc857 = finish_design_rules(args, 0)
    # The guarded retry publishes its selection before --strict-sizes' exit 3,
    # as an unguarded run has already written its board by then.
    if args.preserve_passing:
        retry.finish()
    if _rc857:
        sys.exit(_rc857)
