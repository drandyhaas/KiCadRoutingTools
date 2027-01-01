"""
Batch PCB Router using Rust-accelerated A* - Routes single-ended nets sequentially.

For differential pair routing, use route_diff.py instead.

Usage:
    python3 py_router/route.py input.kicad_pcb output.kicad_pcb --nets "Net-(U2A-*)"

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
import copy
import functools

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
import json
from typing import List, Optional, Tuple, Dict, Set, Sequence

from kicad_parser import parse_kicad_pcb, PCBData, Pad, pour_zones
from via_span import via_span_summary
from kicad_writer import (
    generate_segment_sexpr, generate_via_sexpr, generate_gr_line_sexpr, generate_gr_text_sexpr,
    swap_segment_nets_at_positions, swap_via_nets_at_positions, swap_pad_nets_in_content,
    modify_segment_layers
)
from output_writer import write_routed_output
from cleanup_pipeline import (run_post_route_cleanup, verify_board_file_parity,
                              verify_written_file_parity)
from schematic_updater import apply_swaps_to_schematics

# Import from refactored modules
from routing_config import GridRouteConfig, GridCoord, own_net_hole_spacing
from connectivity import (
    get_stub_endpoints, find_stub_free_ends, find_connected_groups,
    is_edge_stub, get_net_endpoints, find_connected_segment_positions
)
from net_queries import (
    get_all_unrouted_net_ids, get_chip_pad_positions,
    compute_mps_net_ordering, find_pad_nearest_to_position,
    expand_net_patterns, find_single_ended_nets, identify_power_nets,
    filter_routable_nets, nets_for_components, suggest_component_refs
)
from impedance import calculate_layer_widths_for_impedance, print_impedance_routing_plan
from obstacle_map import (
    build_base_obstacle_map, add_net_stubs_as_obstacles, add_net_pads_as_obstacles,
    add_net_vias_as_obstacles, add_same_net_via_clearance,
    get_net_bounds,
    draw_exclusion_zones_debug, add_vias_list_as_obstacles, add_segments_list_as_obstacles
)
from obstacle_costs import (
    add_stub_proximity_costs, compute_track_proximity_for_net,
    merge_track_proximity_costs, add_cross_layer_tracks
)
from obstacle_cache import (
    precompute_all_net_obstacles, build_working_obstacle_map, update_net_obstacles_after_routing
)
from single_ended_routing import (route_net_with_obstacles,
                                   route_multipoint_taps, build_corridor_waypoints)
from blocking_analysis import analyze_frontier_blocking, print_blocking_analysis, filter_rippable_blockers
from rip_up_reroute import rip_up_net, restore_net
from layer_swap_optimization import apply_single_ended_layer_swaps
from routing_context import (
    build_single_ended_obstacles,
    record_single_ended_success,
)
from routing_state import RoutingState, create_routing_state, print_failed_net_histories
from memory_debug import (
    get_process_memory_mb, format_memory_stats,
    estimate_net_obstacles_cache_mb, estimate_track_proximity_cache_mb,
    estimate_routed_paths_mb, format_obstacle_map_stats
)
from single_ended_loop import route_single_ended_nets
from reroute_loop import run_reroute_loop
from phase3_routing import run_phase3_tap_routing
from progress_stages import a_run, upto
from net_ordering import order_nets_mps, order_nets_inside_out, order_pin_joins_last
from routing_common import (
    setup_bga_exclusion_zones, resolve_net_ids, filter_already_routed,
    run_length_matching, sync_pcb_data_segments,
    get_common_config_kwargs, warn_targets_outside_board,
    power_branch_ids as _power_branch_ids,
)
import retired_flags
import routing_defaults as defaults
from keep_away import keep_away_entries   # #1146
from pcb_modification import MIDDLE_NEAR, bump_copper_epoch, merge_close_route_vias
import re
from terminal_colors import RED, RESET, YELLOW
from routing_constants import DEFAULT_4_LAYER_STACK, POWER_NET_EXCLUSION_PATTERNS

# Import Rust router (startup_checks ensures it's available and up-to-date)
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from grid_router import GridObstacleMap, GridRouter


def _compute_stale_input_copper(orig_by_net, scope_ids, final_copper,
                                emitted_copper, full_sig, pos_sig,
                                final_ids=None):
    """Shared core for #284 stale-copper stripping (vias and segments).

    The output writer copies the input file verbatim, then APPENDS the routing
    results' copper (each result's new segments/vias plus stub layer-swap
    copper). So an original item of a ripped/re-routed net can ship TWICE, or
    next to a replacement, leaving redundant same-net copper stacked on itself.

    Strip an in-scope net's original item when EITHER:

    - it is no longer on the final (frozen committed) board -- the net was
      rerouted away or ripped-and-not-restored. With ``final_ids`` (object
      identity at freeze time) the test is exact; rip/restore preserves object
      identity (restore_net re-adds the saved objects), so a kept original
      always passes. The signature fallback (when ``final_ids`` is None) has a
      TWIN-SHIELDING hole: an original whose net was ripped and re-routed onto
      the byte-identical span is "matched" by the ROUTED twin's signature and
      kept -- and when a later cleanup pass (the cycle prune) removes that
      routed twin, the original ships as copper the board model no longer has
      (neo6502 +3.3V slivers, found by KICAD_BOARD_LEDGER).
    - the writer will RE-EMIT an item for the SAME net at the SAME POSITION: the
      re-emitted item is authoritative, so the verbatim original is the redundant
      copy (this covers a byte-identical replacement, which a full-signature match
      alone treats as "kept").

    ``full_sig`` distinguishes a superseded item from a kept one; ``pos_sig`` is
    the coarser locus a replacement lands on (via drill hole / segment span).

    A KiCad-LOCKED original is never stale (#1261): the position signatures
    ignore width, drill and size, so a re-emitted twin would have replaced the
    pinned item with an unlocked copy that can differ in exactly those.
    """
    from kicad_parser import is_immutable_copper
    final = {}
    if final_ids is None:
        for c in final_copper:
            final.setdefault(c.net_id, set()).add(full_sig(c))
    emit = {}
    for c in emitted_copper:
        emit.setdefault(c.net_id, set()).add(pos_sig(c))
    stale = []
    for nid in scope_ids:
        nfinal = final.get(nid, ())
        nemit = emit.get(nid, ())
        for c in orig_by_net.get(nid, []):
            if is_immutable_copper(c):    # KiCad-locked or sense-held (#1279)
                continue
            on_board = (id(c) in final_ids) if final_ids is not None \
                else (full_sig(c) in nfinal)
            if not on_board or pos_sig(c) in nemit:
                stale.append(c)
    return stale


def _via_full_sig(v):
    return (round(v.x, 3), round(v.y, 3), round(v.size, 3), round(v.drill, 3))


def _via_pos_sig(v):
    # A via's drill hole is a point: two same-net vias at one (x, y) overlap
    # regardless of size, and the drill hole-to-hole check is net-independent.
    return (round(v.x, 3), round(v.y, 3))


def _seg_span_sig(s):
    a = (round(s.start_x, 3), round(s.start_y, 3))
    b = (round(s.end_x, 3), round(s.end_y, 3))
    return (min(a, b), max(a, b), s.layer)


def compute_stale_input_vias(orig_via_by_net, scope_ids, final_vias, emitted_vias,
                             final_ids=None):
    """Original input vias to strip from the verbatim output copy (issue #284).

    A ripped/re-routed net's reroute often lands a via-in-pad via at the EXACT
    position of the net's original via; without stripping the original, the
    output ships two same-net vias in one hole -- and the drill hole-to-hole
    check is net-independent, so this violates DRC whether the two are the same
    size or not. See ``_compute_stale_input_copper``.
    """
    return _compute_stale_input_copper(
        orig_via_by_net, scope_ids, final_vias, emitted_vias,
        full_sig=_via_full_sig, pos_sig=_via_pos_sig, final_ids=final_ids)


def compute_stale_input_segments(orig_seg_by_net, scope_ids, final_segments,
                                 emitted_segments, final_ids=None):
    """Original input segments to strip from the verbatim output copy (issue
    #284, segment twin of ``compute_stale_input_vias``).

    Unlike vias, two exactly-overlapping same-net segments are DRC-benign (KiCad
    permits same-net copper overlap and there is no net-independent segment
    check), so this is a cleanliness fix, not a DRC one -- it keeps a ripped/
    re-routed net from shipping a verbatim original segment next to a byte-
    identical re-emitted copy. A segment is keyed by span+layer for both roles
    (the reroute either reproduces the span exactly or routes a different one).
    """
    return _compute_stale_input_copper(
        orig_seg_by_net, scope_ids, final_segments, emitted_segments,
        full_sig=_seg_span_sig, pos_sig=_seg_span_sig, final_ids=final_ids)


def mirror_stale_strip(pcb_data, stale_segments, stale_vias,
                       emitted_segments, emitted_vias) -> bool:
    """Take the stale-stripped input copper off the board too. Returns True
    when pcb_data changed (the caller bumps the copper epoch).

    The #284 re-emit clause can strip an original that is STILL on the board
    (a routed twin reproduced its span, so the file keeps only the emitted
    copy); mirroring that removal into pcb_data, like every other subtractive
    step, keeps the board from carrying copper the file won't have (ottercast
    Net-(C46-Pad1) sliver, found by KICAD_BOARD_LEDGER). Identity-based;
    absent objects are a no-op.

    Except when the "twin" IS the original. A restore that puts the input
    file's own objects on the write-list -- #134's last-resort restore of a
    pre-existing net, whose saved route is its custody registration -- makes
    each of them its own re-emitted twin: the file strips the input copy and
    writes the emitted one, so the board must keep the object. Removing it
    took the net out of pcb_data while the file shipped it, and every later
    pass routed through copper it could not see (#1310: glasgow /RD restored
    whole, then crossed by /D0's octolinear smoothing and a GND tap via; 30
    DRC violations on an input that grades clean).
    """
    emitted = {id(x) for x in emitted_segments} | {id(x) for x in emitted_vias}
    seg_ids = {id(s) for s in stale_segments if id(s) not in emitted}
    via_ids = {id(v) for v in stale_vias if id(v) not in emitted}
    if seg_ids:
        pcb_data.segments = [s for s in pcb_data.segments if id(s) not in seg_ids]
    if via_ids:
        pcb_data.vias = [v for v in pcb_data.vias if id(v) not in via_ids]
    return bool(seg_ids or via_ids)


def _write_passthrough_output(input_file: str, output_file: str,
                              gone=((), ()), name_of=None) -> None:
    """Write the output as a copy of the input (issue #86).

    When routing produced nothing - no valid nets, or everything already
    connected - the result is still representable: the board is unchanged.
    Pipelines that chain output->input then keep working instead of dying on
    a missing file. Skipped when output is the input (in-place).

    But for `gone`, the (tracks, vias) of the input that the run took off its
    board although it laid nothing: a via or track lying on another net's pad
    (pad_contact.rip_pad_contacts) whose net the rest of its copper joins, or
    that found no other way. They leave the copy as they leave a file with new
    copper in it. The run says it took them out and measures the board without
    them, so left in, the short shipped and was reported clean.
    """
    from pcb_io_utils import passthrough_copy
    wrote = passthrough_copy(input_file, output_file)
    segs, vias = ([*{id(x): x for x in its}.values()] for its in gone)
    if not (segs or vias):
        if wrote:
            print(f"Wrote unchanged copy to {output_file} (nothing to route)")
        return
    if not output_file or not os.path.isfile(output_file):
        return
    n_s, n_v = _strip_written_copper(output_file, segs, vias, name_of)
    print(f"Wrote a copy to {output_file} (nothing laid), without the "
          f"{n_s} track(s) and {n_v} via(s) this run took off the board")
    if (n_s, n_v) != (len(segs), len(vias)):
        print(f"{RED}  WARNING: {len(segs)} track(s) and {len(vias)} via(s) "
              f"were to go: the rest is still in the file{RESET}")


def _dump_engine_config(engine, cfg):
    """Config-parity probe for the plane engines (#362), mirroring batch_route's
    dump. Only active in APPEND/CONTINUE mode (KICAD_DUMP_BATCH_KWARGS +
    KICAD_DUMP_BATCH_KWARGS_CONTINUE=1): writes one JSONL line per engine call
    and never alters routing, so a whole GUI plan run is captured in one pass."""
    if not (env_knobs.DUMP_BATCH_KWARGS and env_knobs.DUMP_BATCH_KWARGS_CONTINUE):
        return
    import json as _json
    d = {'_engine': engine}
    for k, v in cfg.items():
        # Skip the board payload and non-config callables. all_layers/plane_layers
        # ARE kept: layer ORDER is a live GUI/CLI divergence class (the pcbnew
        # layer-ID vs stackup-order bug), so it must be visible in the dump.
        # progress_callback is skipped by NAME, not just callable(): the CLI
        # passes None (not callable, would dump as null) while the GUI passes
        # a function (skipped) -- a phantom key diff in the parity harness.
        if k in ('input_file', 'output_file', 'pcb_data',
                 'progress_callback', 'cancel_check',
                 'stage_board_fn') or callable(v):
            continue
        try:
            _json.dumps(v)
            d[k] = v
        except (TypeError, ValueError):
            d[k] = repr(v)
    try:
        with open(env_knobs.DUMP_BATCH_KWARGS, 'a') as _f:
            _f.write(_json.dumps(d, sort_keys=True) + '\n')
    except Exception:
        pass


# batch_route kwargs the in-run plane finalize hands its nested reroute
# sub-runs (repair_planes route_knobs): how this step searches and what it
# prices or forbids -- never geometry or scope, which the finalize sets itself.
_FINALIZE_ROUTE_KNOBS = (
    'via_cost', 'ordering_strategy', 'direction_order', 'max_iterations',
    'max_probe_iterations', 'heuristic_weight', 'turn_cost',
    'direction_preference_cost', 'proximity_heuristic_factor',
    'stub_proximity_radius', 'stub_proximity_cost', 'via_proximity_cost',
    'bga_proximity_radius', 'bga_proximity_cost', 'bga_exclusion_zones',
    'disable_bga_zones', 'track_proximity_distance', 'track_proximity_cost',
    'vertical_attraction_radius', 'vertical_attraction_cost',
    'ripped_route_avoidance_radius', 'ripped_route_avoidance_cost',
    'crossing_penalty', 'crossing_layer_check', 'routing_clearance_margin',
    'max_rip_up_count', 'ripup_abandon_metric', 'ripup_blocker_select',
    'enable_layer_switch', 'can_swap_to_top_layer', 'smoothing',
    'mps_unroll', 'mps_reverse_rounds', 'mps_layer_swap',
    'mps_segment_intersection', 'keepout_enabled', 'keepout_layer',
    'guide_corridor_enabled', 'guide_corridor_layer', 'guide_corridor_spacing',
    'keep_away', 'keep_away_free', 'keep_away_cost',
    # Net-filtered keep-outs (net_keepouts.py), resolved from the step's
    # .kicad_dru: a reconnect of a bound net must stay out of the regions the
    # step kept it out of.
    'net_keepouts',
    # #1678: each net's edge clearance under the step's .kicad_dru
    'edge_floors',
    # What the step draws each net with an impedance at, for one it rips
    'impedance_widths',
    # #1260: the step's pour barriers, so a casualty reconnect cannot cut
    # the out-of-scope pours the step itself was kept out of.
    'pour_barriers',
    # #1842: the step's via span, so the finalize's taps, joins and
    # reconnects are vias of the span too (repair_planes reads it here)
    'via_span', 'via_span_type',
)


def _scoped_rules_of(config):
    """The class/type-scoped .kicad_dru rules (#1491) ``config`` routes by
    (a kicad_dru.ScopedClearanceRules), for a nested sub-run (#1602)."""
    return getattr(getattr(config, 'scoped_clearance', None), 'sc', None)


def _net_layer_draw_widths(config, pcb_data) -> dict:
    """``{net_id: {layer: mm}}``: every net's track width on every routing
    layer, as this step draws it (get_net_track_width: power width, per-layer
    and impedance widths, net class, --track-width). The plane finalize
    bounds its region joins with it under --escalation off."""
    return {nid: {l: config.get_net_track_width(nid, l) for l in config.layers}
            for nid in (pcb_data.nets or {}) if nid}


def _finalize_route_knobs(call_kwargs: dict) -> dict:
    """This batch_route call's own values of _FINALIZE_ROUTE_KNOBS."""
    return {k: call_kwargs[k] for k in _FINALIZE_ROUTE_KNOBS if k in call_kwargs}


def _empty_results_data() -> dict:
    """The return_results contract with every field empty (#382 E5).

    batch_route's early-return paths (nothing to route, KWARGS-dump exit) used
    to emit ad-hoc subsets of these keys, so a GUI caller that iterated a key
    the full path always provides would KeyError on an early exit. This is the
    single source for the empty shape; it must carry EXACTLY the keys the full
    path builds (see the `if return_results:` block), all as empty lists.
    """
    return {
        'results': [],
        'all_swap_vias': [],
        'all_swap_segments': [],
        'pad_swaps': [],
        'single_ended_target_swap_info': [],
        'all_segment_modifications': [],
        'exclusion_zone_lines': [],
        'boundary_debug_labels': [],
        'segments_to_remove': [],
        'vias_to_remove': [],
        'blockers': [],
        'boxed_in': [],
        'fanout_dropped': [],
        'pad_pairs_open': [],
        'keep_away': [],
        'length_match_groups': [],
        'skew_moved_by_cleanup': [],
        'length_moved_by_cleanup': [],
    }


# --json-out collects every JSON_SUMMARY this process emits -- the first pass,
# the plane finalize's repair sub-runs and the reconciliation laps -- so the
# file carries ONE merged tally instead of whichever emission a reader
# happened to scrape. The lists LIVE in route_summary (#1069): this file is
# `__main__` on the CLI while repair_planes imports it as `route`, and a sink
# defined here was two sinks. Aliases only; mutate in place, never rebind.
from route_summary import (SUMMARY_SINK as _SUMMARY_SINK,          # noqa: E402
                           RECONCILE_RAISED as _RECONCILE_RAISED,
                           FINAL_REGRADE as _FINAL_REGRADE,
                           stamp_design_rules)

# #562 finalize re-entry guard. batch_route's plane finalize calls
# repair_planes, whose own rip-casualty / pad-repair sub-runs call batch_route
# again -- if such a sub-run finalizes, the two recurse without bound
# (measured 57 levels and ~7 GB on one corpus board). The sub-runs now pass
# final_reconcile=False, and this flag is the structural backstop so a future
# caller that forgets cannot reintroduce the recursion.
_PLANE_FINALIZE_DEPTH = 0


def _finalize_depth(delta: int) -> None:
    global _PLANE_FINALIZE_DEPTH
    _PLANE_FINALIZE_DEPTH = max(0, _PLANE_FINALIZE_DEPTH + delta)


def _plane_finalize_active() -> bool:
    return _PLANE_FINALIZE_DEPTH > 0


def _emit_summary_min(gate_report: Optional[dict] = None,
                      status: Optional[str] = None,
                      pour_cuts: Optional[list] = None,
                      pad_contacts: Optional[list] = None,
                      pad_grazes: Optional[list] = None,
                      forced_contacts: Optional[list] = None,
                      mask_openings: Optional[list] = None,
                      deferred_audits: Optional[list] = None,
                      deferred_owed: Optional[list] = None) -> None:
    """Print the ONE compact verdict line for an outermost run.

    Shared by the normal end-of-run path and the two "nothing to route" early
    returns. The contract a consumer relies on is "exactly one
    JSON_SUMMARY_MIN per outermost run", and a step that legitimately did
    nothing -- "All nets are already fully connected", the routine state a
    replay or a retry step lands in -- must still satisfy it. A missing line
    there is indistinguishable from a crash, which is the one reading that
    would make an agent do the wrong thing.

    `status` names WHY the tally is empty on those paths; it is absent on an
    ordinary run.
    """
    try:
        from route_summary import merge_summaries as _ms, summary_min
        _m = _ms(list(_SUMMARY_SINK), _RECONCILE_RAISED[0], _FINAL_REGRADE[0])
        if _m and 'final_regrade' in (deferred_audits or ()):
            from route_summary import apply_unregraded_tally
            apply_unregraded_tally(_m, list(_SUMMARY_SINK))
        if _m is None and status is not None:
            # The early returns fire before any summary is built, so there is
            # nothing in the sink to merge: synthesize the empty tally rather
            # than print nothing.
            _m = {'successful': 0, 'failed': 0}
        if not _m:
            return
        _min = summary_min(_m)
        if status is not None:
            _min['status'] = status
        try:
            from fab_tiers import escalation_summary, escalation_report_line
            _es = escalation_summary()
            _min['escalations'] = _es['count'] + _es['fab_tier_escalations']
            _line = escalation_report_line()
            if _line:
                print(f"  {_line}")
        except Exception:                                       # noqa: BLE001
            pass
        if gate_report and gate_report.get('verdict') == 'reject':
            _min['improvement_gate'] = 'reverted'
        if pour_cuts:
            # #1260: the out-of-scope pours the shipped copper cut apart.
            _min['pour_cuts'] = sorted({c['net'] for c in pour_cuts})
        if pad_contacts:
            # #1680: the pads the shipped copper is shorted onto.
            _min['pad_contacts'] = sorted({c['pad'] for c in pad_contacts})
        if pad_grazes:
            # #1681: the pads it ships foreign copper inside the clearance of.
            _min['pad_grazes'] = sorted({c['pad'] for c in pad_grazes})
        if forced_contacts:
            # the pads it reaches through part copper that covers them (check_drc.forced_pad_windows): KiCad
            # reports each, the footprint forces it
            _min['forced_contacts'] = sorted({c['pad'] for c in forced_contacts})
        if mask_openings:
            # the nets in the mask opening of another net's pad
            _min['mask_openings'] = sorted({r['net'] for r in mask_openings})
        if deferred_audits:
            # --defer-audits: NOT run on this step's board; a later step's.
            _min['deferred_audits'] = list(deferred_audits)
        if deferred_owed:
            # --defer-audits: what earlier steps deferred and this step, run
            # without the flag, did not run either -- still owed
            _min['deferred_audits_owed'] = list(deferred_owed)
        _dfr = (_FINAL_REGRADE[0] or {}).get('deferred')
        if _dfr:
            # the deferring steps' nets this step re-graded for them
            _min['deferred_regrade'] = {
                'graded_nets': _dfr['graded_nets'],
                'broken': sorted(d['net_name'] for d in _dfr['broken'])}
        print("JSON_SUMMARY_MIN: " + json.dumps(_min, sort_keys=True))
    except Exception as _e:                                     # noqa: BLE001
        print(f"  WARNING: could not emit JSON_SUMMARY_MIN: {_e}")


def _deferred_owed_early(pcb_data, input_file, defer_audits) -> Optional[list]:
    """--defer-audits on the "nothing to route" early returns: they run no
    end-of-run audit, so what earlier route steps deferred is still owed,
    and a step without the flag says so (deferred_audits.owed_here). The
    record is left as it was."""
    if defer_audits:
        return None
    try:
        import deferred_audits as _da
        from protected_nets import _pcb_data_namespace
        return _da.owed_here(_pcb_data_namespace(pcb_data, input_file),
                             'it routed nothing')
    except Exception:                                           # noqa: BLE001
        return None


def _oracle_checked_pours() -> bool:
    """True when a pass of this run (the plane finalize's oracle) already read
    the pours through KiCad's own fill."""
    for _s in _SUMMARY_SINK:
        _o = _s.get('oracle_reconnect') if isinstance(_s, dict) else None
        if isinstance(_o, dict) and _o.get('available'):
            return True
    return False


def _regrade_pour_fill(board, output_file: str,
                       project_from: Optional[str],
                       force: bool = False) -> Optional[dict]:
    """Read `board`'s pours through KiCad's own refill of `output_file`, when
    no pass of this run checked them against it. Returns the record's
    `pour_fill` entry, or None when the board pours nothing or the plane
    finalize's oracle already checked the pours.

    The final re-grade's zone credit comes from the raster fill model, which
    predicts the fill from the copper. The finalize's oracle is the pass that
    grades the pours on KiCad's fill instead, and --quick skips the
    finalize, so its tally was the model's word alone. KiCad's filler can
    pour far less: on KiCad 10.0.0 three foreign vias pinching a pocket at
    about min_thickness empty a whole plane (see
    plane_fill_model.IslandFillModel), and fusb302's quick pass shipped GND
    with no fill at all while reporting 194/194 pads connected; check_connected
    found 37 missing links on the same file.

    One refill of the written file (the oracle pays the same on a healthy
    board), staged with the sibling project, else `project_from`'s.

    `force` refills although the oracle ran (#1374): the oracle's own verdict
    is per link, and a pour net the fill MODEL calls open but whose links the
    oracle cleared is a model-only open -- only a read of KiCad's fill can
    clear it."""
    from kicad_parser import pour_zones
    if not pour_zones(getattr(board, 'zones', None) or []):
        return None
    if not force and _oracle_checked_pours():
        return None
    try:
        from kicad_exact_fill import refill_islands_ex
        from plane_fill_model import install_kicad_fill
        islands, st = refill_islands_ex(output_file, project_from=project_from)
        if not st.ok:
            print(f"  Pours graded on the fill model: no KiCad refill "
                  f"({st.why()})")
            return {'graded_on': 'fill_model', 'why': st.why()}
        installed = install_kicad_fill(board, islands or {})
    except Exception as _e:                                    # noqa: BLE001
        print(f"  Pours graded on the fill model: KiCad refill failed "
              f"({type(_e).__name__}: {_e})")
        return {'graded_on': 'fill_model', 'why': f'{type(_e).__name__}: {_e}'}
    empty = sorted(f'{n} on {l}' for (n, l), k in installed.items() if k == 0)
    if empty:
        print(f"  {RED}KiCad's refill pours NOTHING for {', '.join(empty)}: "
              f"its pads are graded with no fill there{RESET}")
    return {'graded_on': 'kicad_refill',
            'islands': {f'{n} on {l}': k
                        for (n, l), k in sorted(installed.items())},
            'poured_nothing': empty}


def _exact_pour_states(board, board_file: Optional[str], names,
                       project_from: Optional[str] = None
                       ) -> Optional[Dict[str, Tuple[bool, int, int]]]:
    """{net name: (connected, disconnected pad count, joins needed)} for the
    pour nets `names`, graded on KiCad's exact fill of `board_file` (`board`
    is its parse): the pads outside the largest exact cluster are the
    disconnected ones and the clusters past the first the joins needed, as
    the improvement gate counts them (#1808). None when no refill can be had
    (no KiCad python, a failed refill) or the board has several outlines,
    where a cluster split may be a board boundary -- the caller keeps its
    raster grade then."""
    if not board_file or len(getattr(getattr(board, 'board_info', None),
                                     'board_outlines', None) or []) >= 2:
        return None
    try:
        import kicad_exact_fill as _kef
        islands = _kef.refill_islands(board_file, project_from=project_from)
    except Exception:                                            # noqa: BLE001
        return None
    if islands is None:
        return None
    id_of = {n.name: i for i, n in board.nets.items()}
    out = {}
    for name in names:
        nid = id_of.get(name)
        if nid is None or len(board.pads_by_net.get(nid) or ()) < 2:
            continue
        isl = [(layer, poly) for (n, layer), polys in islands.items()
               if n == name for poly in polys]
        pcl = [c for c in _kef.exact_clusters(board, nid, isl) if c['pads']]
        if len(pcl) <= 1:
            out[name] = (True, 0, 0)
            continue
        keep = max(pcl, key=lambda c: len(c['pads']))
        out[name] = (False, sum(len(c['pads']) for c in pcl if c is not keep),
                     len(pcl) - 1)
    return out


def _exact_gate_pours(names, gui, input_file, output_file, before_pcb,
                      after_pcb, stage_input, stage_output, drop):
    """{name: (before state, after state)} for the improvement gate's pour
    nets `names`, both boards graded on KiCad's exact fill
    (_exact_pour_states); {} when either board cannot be refilled, and the
    gate keeps its raster grade.

    CLI: the input file and the written output (`before_pcb` / `after_pcb`
    are their parses). GUI: `stage_input()` saves the live board -- still the
    input, the applier runs after batch_route returns -- and `stage_output()`
    ((path, temps)) writes the change-set onto another save; both are parsed
    here and `drop` removes every temp. Rules come from the run's project
    (`input_file`) on both: the output's sibling .kicad_pro is written after
    batch_route returns."""
    tmps = []
    try:
        if gui:
            bf = stage_input() if stage_input is not None else None
            if not bf:
                return {}
            tmps.append(bf)
            af, more = stage_output()
            tmps.extend(more or [])
            if not af:
                return {}
            bp, ap = parse_kicad_pcb(bf), parse_kicad_pcb(af)
        else:
            bf, af, bp, ap = input_file, output_file, before_pcb, after_pcb
        b = _exact_pour_states(bp, bf, names, project_from=input_file)
        a = _exact_pour_states(ap, af, names, project_from=input_file)
    except Exception:                                            # noqa: BLE001
        return {}
    finally:
        drop(tmps)
    if not b or not a:
        return {}
    return {n: (b[n], a[n]) for n in names if n in b and n in a}


def _exact_open_grades(board, board_file: Optional[str], names, links,
                       project_from: Optional[str] = None) -> Dict[str, tuple]:
    """Re-grade the pour nets KiCad's exact fill left OPEN (#1339).

    `names` are nets with oracle links still pending after the final
    reconciliation (`links`, remaining_links-shaped) that the fill MODEL
    grades connected. The model's raster pour can join what KiCad's fill
    splits -- the very credit #572 refuses at the reconciliation's entrance
    (assume_open) -- so the re-grade must not take it either. Each net is
    graded on KiCad's exact fill of the written file (refill_islands +
    exact_clusters) when one can be had; otherwise (no KiCad python, the GUI's
    unsaved board, a multi-outline board where a cluster split may be a board
    boundary) on the oracle's own verdict: one stranded cluster per pending
    link, located at the link's anchor.

    Returns {name: (grade, source)}, grade shaped like grade_nets' entries and
    source 'exact fill' or 'oracle verdict'. A net the exact fill joins is
    left out: the model was right about it."""
    if not names:
        return {}
    by_name = {}
    for lk in links or ():
        if lk and lk[0] in names:
            by_name.setdefault(lk[0], []).append(lk)
    islands = None
    multi = len(getattr(getattr(board, 'board_info', None), 'board_outlines',
                        None) or []) >= 2
    if board_file and not multi:
        try:
            import kicad_exact_fill as _kef
            islands = _kef.refill_islands(board_file, project_from=project_from)
        except Exception:                                        # noqa: BLE001
            islands = None
    id_of = {n.name: i for i, n in board.nets.items()}
    out = {}
    for name in names:
        nid = id_of.get(name)
        pads = list(board.pads_by_net.get(nid, [])) if nid is not None else []
        if islands is not None and nid is not None:
            from kicad_exact_fill import exact_clusters
            isl = [(layer, poly) for (n, layer), polys in islands.items()
                   if n == name for poly in polys]
            pcl = [c for c in exact_clusters(board, nid, isl) if c['pads']]
            if len(pcl) <= 1:
                continue
            keep = max(pcl, key=lambda c: len(c['pads']))
            failed = [{'x': round(float(p.global_x), 4),
                       'y': round(float(p.global_y), 4),
                       'component_ref': p.component_ref,
                       'pad_number': p.pad_number}
                      for c in pcl if c is not keep for p in c['pads']]
            parts, src = len(pcl), 'exact fill'
        else:
            nl = by_name.get(name) or []
            failed = [{'x': round(float(lk[1][0]), 4),
                       'y': round(float(lk[1][1]), 4),
                       'component_ref': '?', 'pad_number': '?'} for lk in nl]
            if not failed:
                continue
            parts, src = 1 + len(failed), 'oracle verdict'
        n = len(pads)
        out[name] = ({'pads': n, 'broken': True, 'copper': True,
                      'pad_pairs': [max(0, n - 1), max(0, n - parts)],
                      'failed_pads': failed}, src)
    return out


def _final_regrade(pcb_data, output_file: str, return_results: bool,
                   results_data: Optional[dict], write_model,
                   routing_scope: List[str], input_signature,
                   orig_seg_by_net: Dict[int, list],
                   orig_via_by_net: Dict[int, list],
                   orig_copper=None, exact_links=None, exact_landed=(),
                   project_from: Optional[str] = None,
                   defer: bool = False, owed_nets=None) -> Optional[dict]:
    """Grade the board this run SHIPS over every net it owns (#1069).

    The merged tally used to be the LAST summary's failure state, and each
    summary grades only its own scope at its own moment -- pass 1 before the
    plane finalize, a finalize repair sub-run its casualties, a reconciliation
    lap its retry set. A net one of them left broken that no later one looked
    at vanished from --json-out and JSON_SUMMARY_MIN (glasgow run34: 19
    reported, 40 disconnected on disk). This is the single end-of-run reading
    that covers all of them.

    The board is the one the run ships, on both fronts: the WRITTEN file on the
    CLI, the write model the GUI applier will produce (`write_model`, shared
    with the improvement gate and the power-width disclosure). The nets are
    every net any of the run's summaries names (route_summary.named_nets) plus
    every net whose copper the run changed; the latter are charged only when
    they grade WORSE than on the input board, so a scoped step is never billed
    for another step's open nets, and never for the whole board.

    Each state is graded through its own fill: the shipped copper on the
    parsed file (CLI) or a `CopperView` of the write model (GUI), and the
    input copper -- `orig_copper`, value copies taken before the run moved
    anything, else the `orig_*_by_net` objects -- on a `CopperView` of
    pcb_data. pcb_data's own zone fill models are built from whatever copper
    it carries when a zone is first consulted, which here is the end of the
    run, so grading the input on pcb_data read a pour this run cut as cut on
    the input too, and the net was never charged.

    The pours of the written board are read through KiCad's own fill when no
    pass of this run checked them against it (`_regrade_pour_fill`): the
    plane finalize's oracle is that check, and --quick skips it.

    `exact_landed` names the nets whose forced link landed in the final
    reconciliation (#1374): one landed link of several does not make the
    net's pour whole, so they are graded on the exact fill too.
    `exact_links` are the oracle links still pending after the final
    reconciliation; a net among them that the fill model credits is graded on
    KiCad's exact fill instead (_exact_open_grades, #1339).

    `defer` (--defer-audits): the grade is left to the chain's last route
    step, and {'deferred_nets': [...]} -- the nets it would have graded --
    is returned instead of a record, with nothing printed or stored. Not when
    one of those nets owns a pour: the improvement gate reads the re-grade of
    a pour net, so that step keeps its own. `owed_nets` are the nets earlier
    deferring steps left: those this run does not own itself are graded on
    the same board and reported apart, in the record's `deferred`.

    Prints the record as `JSON_REGRADE:` (merge_route_summaries reads it from
    the log), stores it for --json-out and JSON_SUMMARY_MIN, prints a
    whole-run headline, and returns it. Returns None when there is no board
    to read.
    """
    import time as _t1069
    from route_summary import named_nets, regrade_record
    from improvement_gate import grade_nets, copper_signature
    from plane_fill_model import CopperView
    _t0 = _t1069.time()
    if return_results:
        _wm_s, _wm_v = write_model(results_data or {})
        final_segs = [s for _l in _wm_s.values() for s in _l]
        final_vias = [v for _l in _wm_v.values() for v in _l]
        # The write model on a view of its own: grading it on pcb_data read
        # zones through pcb_data's end-of-run fill (#1069 audit).
        board = CopperView(pcb_data, final_segs, final_vias)
        segs_by_net = vias_by_net = None
        label = 'write_model'
    else:
        if not (output_file and os.path.isfile(output_file)):
            return None
        from kicad_parser import parse_kicad_pcb as _pk1069
        board = _pk1069(output_file)
        segs_by_net = vias_by_net = None
        final_segs, final_vias = board.segments, board.vias
        label = 'file'
    name_of = {nid: n.name for nid, n in board.nets.items()}
    id_of = {n: nid for nid, n in name_of.items()}
    named = named_nets(list(_SUMMARY_SINK))
    changed = set()
    if input_signature is not None:
        final_sig = copper_signature(final_segs, final_vias, name_of.get)
        changed = {n for n in set(input_signature) | set(final_sig)
                   if input_signature.get(n) != final_sig.get(n)}
    extra = sorted(changed - set(named))
    if defer:
        from kicad_parser import pour_zones as _pz_defer
        _pours = {name_of.get(z.net_id) for z in _pz_defer(
            getattr(board, 'zones', None) or [])}
        _own_pours = sorted(_pours & (set(named) | changed))
        if not _own_pours:
            return {'deferred_nets': sorted(set(named) | changed)}
        print(f"  Final re-grade NOT deferred: this step owns pour net(s) "
              f"{', '.join(_own_pours[:8])}, whose re-grade the improvement "
              f"gate reads")
    _pour_fill = (_regrade_pour_fill(board, output_file, project_from)
                  if label == 'file' else None)
    graded = grade_nets(board, [id_of[n] for n in list(named) + extra
                                if n in id_of],
                        segs_by_net=segs_by_net, vias_by_net=vias_by_net)
    grades = {name_of[nid]: g for nid, g in graded.items()}
    # #1374: the oracle ran, so the pours were not re-read through KiCad's
    # fill -- but a pour net the fill MODEL calls broken may be a model-only
    # open (a corridor the model's raster drops that KiCad pours), and nothing
    # else clears it. Refill once for exactly that case and grade again.
    if label == 'file' and _pour_fill is None and _oracle_checked_pours():
        from kicad_parser import pour_zones as _pz1374
        _pour_ids = {z.net_id for z in _pz1374(getattr(board, 'zones', None)
                                               or [])}
        if any(g['broken'] and id_of.get(n) in _pour_ids
               for n, g in grades.items()):
            _pour_fill = _regrade_pour_fill(board, output_file, project_from,
                                            force=True)
            if _pour_fill and _pour_fill.get('graded_on') == 'kicad_refill':
                graded = grade_nets(
                    board, [id_of[n] for n in list(named) + extra
                            if n in id_of],
                    segs_by_net=segs_by_net, vias_by_net=vias_by_net)
                grades = {name_of[nid]: g for nid, g in graded.items()}
    # #1339: a pour net whose exact-fill links are still pending after the
    # final reconciliation is not connected because the fill MODEL says so --
    # multichannel_mixer's GND read "recovered" (failed 0) with the oracle's
    # 5 links open and KiCad's refill in 5 pieces. Grade those nets on the
    # exact fill of the shipped board, else on the oracle's verdict.
    _pending = ({lk[0] for lk in (exact_links or ()) if lk and lk[0]}
                | set(exact_landed or ()))
    _exact_open = _exact_open_grades(
        board, output_file if label == 'file' else None,
        sorted(n for n in _pending if n in grades and not grades[n]['broken']),
        exact_links, project_from=project_from)
    for _n, (_g, _src) in sorted(_exact_open.items()):
        grades[_n] = _g
        print(f"  Final re-grade (#1339): {_n} graded on the "
              f"{'exact fill' if _src == 'exact fill' else 'oracle verdict'} "
              f"-- the fill model credits it, the oracle's links are still "
              f"open: {len(_g['failed_pads'])} "
              f"{'pad(s)' if _src == 'exact fill' else 'island(s)'} off")
    # A net graded only because its copper changed is the run's failure only
    # if the run made it worse: broken now and connected before, or more pads
    # off than before. Graded on the input copper snapshot, through a fill of
    # its own.
    _in_id = {n.name: nid for nid, n in pcb_data.nets.items()}
    if orig_copper is not None:
        _in_board = CopperView(pcb_data, *orig_copper)
    else:
        _in_board = CopperView(
            pcb_data, [s for _l in orig_seg_by_net.values() for s in _l],
            [v for _l in orig_via_by_net.values() for v in _l])
    _worse: List[str] = []
    for n in extra:
        g = grades.get(n)
        if not g or not g['broken']:
            grades.pop(n, None)
            continue
        _pid = _in_id.get(n)
        _before = (grade_nets(_in_board, [_pid]).get(_pid)
                   if _pid is not None else None)
        if (_before and _before['broken']
                and len(_before['failed_pads']) >= len(g['failed_pads'])):
            grades.pop(n)
            continue
        _worse.append(n)
    record = regrade_record(list(_SUMMARY_SINK), grades, routing_scope,
                            board=label, seconds=_t1069.time() - _t0,
                            disturbed_only=_worse)
    record['graded_nets'] = len(graded)
    if _exact_open:
        record['exact_open'] = {n: s for n, (_g, s) in _exact_open.items()}
    # #1215: a broken net outside pass 1's scope is either the run's own
    # casualty (a rip it could not restore, a re-route that failed) or one the
    # input already had broken. Graded on the input copper, as `_worse` is: a
    # casualty was connected there, or had fewer pads off.
    _scope_set0 = set(routing_scope)
    _broken_out = sorted({n for n in record['failed_single'] + record['open_single']
                          + [d['net_name'] for d in record['failed_multipoint']]
                          if n not in _scope_set0})
    _by_run: List[str] = []
    _ids_out = [_in_id[n] for n in _broken_out if n in _in_id]
    _before_out = (grade_nets(_in_board, _ids_out) if _ids_out else {})
    for n in _broken_out:
        _b = _before_out.get(_in_id.get(n))
        if _b is None:
            continue
        if not _b['broken'] or len(_b['failed_pads']) < len(
                grades.get(n, {}).get('failed_pads') or ()):
            _by_run.append(n)
    record['broken_by_run'] = _by_run
    if _pour_fill is not None:
        record['pour_fill'] = _pour_fill
    # --defer-audits: the nets earlier route steps left to this re-grade, on
    # the same board. Those this run owns are in its own tally above.
    if owed_nets is not None:
        _mine = set(named) | set(extra)
        _owed_ids = [id_of[n] for n in sorted(set(owed_nets) - _mine)
                     if n in id_of]
        _owed_gr = grade_nets(board, _owed_ids, segs_by_net=segs_by_net,
                              vias_by_net=vias_by_net) if _owed_ids else {}
        record['deferred'] = {
            'graded_nets': len(_owed_gr),
            'owned_by_this_step': len(set(owed_nets) & _mine),
            'broken': [{'net_name': name_of[nid],
                        'failed_pads': g['failed_pads']}
                       for nid, g in sorted(_owed_gr.items(),
                                            key=lambda kv: name_of[kv[0]])
                       if g['broken']]}
        # (a dict update, as the record's other timing: a report, never a
        # decision -- tests/test_713_wallclock_census)
        record.update({'seconds': _t1069.time() - _t0})
    # Round-trip so the in-process document equals what the log parses back.
    record = json.loads(json.dumps(record))
    print(f"JSON_REGRADE: {json.dumps(record)}")
    _FINAL_REGRADE[0] = record

    fs, osn = record['failed_single'], record['open_single']
    _scope_set = set(routing_scope)
    _bits = []
    _fs_in = [n for n in fs if n in _scope_set]
    _os_in = [n for n in osn if n in _scope_set]
    if _fs_in:
        _bits.append(f"{len(_fs_in)} FAILED")
    if _os_in:
        _bits.append(f"{len(_os_in)} OPEN")
    _where = 'the written board' if label == 'file' else \
        'the board the GUI will apply'
    print("\n" + "=" * 60)
    print(f"Run complete -- whole run, re-graded on {_where} "
          f"({record['graded_nets']} net(s), {record['seconds']:.1f}s)")
    print("=" * 60)
    _col = RED if (_bits or record['failed_multipoint']) else ''
    _end = RESET if _col else ''
    if routing_scope:
        print(f"  {_col}Single-ended:  {record['successful']}/"
              f"{len(routing_scope)} routed"
              + (f" ({', '.join(_bits)})" if _bits else '') + _end)
    _mt = record['multipoint_pads_total']
    _mc = record['multipoint_pads_connected']
    if _mt:
        print(f"  {RED if _mt > _mc else ''}Multi-point:   {_mc}/{_mt} pads "
              f"connected" + (f" ({_mt - _mc} FAILED){RESET}"
                              if _mt > _mc else ''))
    _by_run_set = set(record.get('broken_by_run') or ())
    if _by_run_set:
        _br = sorted(_by_run_set)
        print(f"  {RED}Broken by this run, outside its routing scope (connected "
              f"on the input; ripped and not restored): "
              f"{', '.join(_br[:12])}"
              + (f" (+{len(_br) - 12} more)" if len(_br) > 12 else '') + RESET)
    _out_scope = sorted({n for n in fs + osn
                         + [d['net_name'] for d in record['failed_multipoint']]
                         if n not in _scope_set and n not in _by_run_set})
    if _out_scope:
        print(f"  {RED}Broken outside the routing scope, no worse than on the input: "
              f"{', '.join(_out_scope[:12])}"
              + (f" (+{len(_out_scope) - 12} more)"
                 if len(_out_scope) > 12 else '') + RESET)
    if record['unowned_broken']:
        print(f"  {RED}In no summary's bucket (found by the re-grade): "
              f"{', '.join(record['unowned_broken'][:12])}{RESET}")
    if record['recovered']:
        print(f"  Recovered after a summary reported them failing: "
              f"{len(record['recovered'])}")
    if record['failed']:
        print(f"  {RED}Ships broken: {record['failed']} net(s) -- the `failed` "
              f"count, over every net the run owns{RESET}")
    _dfr = record.get('deferred')
    if _dfr:
        _db = [d['net_name'] for d in _dfr['broken']]
        print(f"  {RED if _db else ''}Earlier steps' nets, their re-grade "
              f"deferred to this step: {_dfr['graded_nets']} graded"
              + (f", {len(_db)} BROKEN on this board (not in `failed`): "
                 f"{', '.join(_db[:12])}"
                 + (f" (+{len(_db) - 12} more)" if len(_db) > 12 else '')
                 if _db else ", all connected")
              + (f" ({_dfr['owned_by_this_step']} more are this step's own, "
                 f"in its tally above)" if _dfr['owned_by_this_step'] else '')
              + (RESET if _db else ''))
    return record


def _escalation_scope(single_ended_nets, pcb_data) -> list:
    """Terminal escalation's candidates: the run's own (name, id) nets plus
    every pre-existing net it ripped (`pcb_data._preexisting_rips`, which is
    {net id: name}). The registry's keys used to be read as names, so no
    victim ever matched a net and none reached the escalation."""
    scope = list(single_ended_nets)
    seen = {i for _n, i in scope}
    for vid, vname in (getattr(pcb_data, '_preexisting_rips', None) or {}).items():
        if vid not in seen and vid in pcb_data.nets:
            scope.append((vname, vid))
            seen.add(vid)
    return scope


class _BoardCopper:
    """A board read through another copper set: `base` for everything else
    (nets, pads, the project path), `segments` / `vias` as given. The GUI's
    shipped copper is its write model, not pcb_data (#1146's re-measure)."""

    def __init__(self, base, segments, vias):
        self._base = base
        self.segments = segments
        self.vias = vias

    def __getattr__(self, name):
        return getattr(self._base, name)


def _write_summary_min_file(json_out: Optional[str], status: str,
                            extra: Optional[dict] = None) -> None:
    """Write the --json-out file for a run that legitimately did nothing.

    The console contract above ("exactly one JSON_SUMMARY_MIN per outermost
    run") has a file twin: a caller that asked for --json-out reads the FILE,
    and an early return that prints the tally but skips the write leaves that
    caller unable to tell "nothing to do" from a crash. That is not
    hypothetical: a wrapper staging an already-routed board got "All nets are
    already fully connected", exit 0, and no file - and refused the run as
    unaccounted, three times over, on two different boards.

    The document carries the same empty tally the console line prints, the
    `status` naming WHY it is empty, and the env-knob echo the normal
    end-of-run summary carries, plus any measurement of the board as it stands
    (`extra`: the keep-away report). Deliberately NO min_clearance_used: a run
    that routed nothing applied no clearance, and inventing a number here
    would defeat a reader's floor check.
    """
    if not json_out:
        return
    try:
        from route_summary import write_summary_file
        document = {'successful': 0, 'failed': 0, 'status': status,
                    **(extra or {})}
        # A scope the protection filters emptied lands here too (#1192:
        # `--nets +5V --force-reroute` on a net with one locked segment).
        # Without the refusal the document reads "nothing to do", not
        # "refused" -- the same key the normal end-of-run summary writes.
        try:
            from protected_nets import PROTECTED_SKIPPED
            if PROTECTED_SKIPPED:
                document['protected_skipped'] = {
                    _c: dict(_m) for _c, _m in PROTECTED_SKIPPED.items()}
        except Exception:                                       # noqa: BLE001
            pass
        try:
            import env_knobs as _ek653
            document['env_knobs'] = _ek653.active_env_knobs()
        except Exception:                                       # noqa: BLE001
            pass
        write_summary_file(json_out, document)
        print(f"  route summary written to {json_out}")
    except Exception as _e:                                     # noqa: BLE001
        print(f"  WARNING: could not write --json-out {json_out}: "
              f"{type(_e).__name__}: {_e}")


def _ship_via_protection962(pcb_data, output_file, return_results, results_data,
                            input_snapshot):
    """Declare IPC-4761 Type VII on the shipped vias that need it (#962).

    A via the router put in a same-net SMD pad or a paste opening used to
    inherit the board's `(setup ...)`, which on esp_prog is `(capping no)
    (filling no)`, the opposite of what solder over a barrel needs. The rule
    lives in `fab_notes.via_protection_stamps`: only vias THIS run added, never
    over a spec, never when the board already declares Type VII.

    - GUI (`return_results`): stamps the in-memory vias in `results`, which
      `swig_gui._add_via_to_board` applies through `apply_via_protection`,
      and publishes the record as `results_data['via_in_pad']`.
    - CLI: every pass wrote through to the file, so it stamps the file.

    The record is also printed as a `VIA_IN_PAD_JSON:` line, which
    `route_summary.merge_route_summaries` folds into the merged tally, so the
    `--json-out` file and the merged stdout stay one document (#830).

    Returns the record, or None.
    """
    record = None
    try:
        import fab_notes
        if return_results:
            rd = results_data or {}
            vias = [v for r in (rd.get('results') or []) for v in (r.get('new_vias') or [])]
            vias += list(rd.get('all_swap_vias') or [])
            stamps, record = fab_notes.via_protection_stamps(vias, input_snapshot, pcb_data)
            fab_notes.apply_stamps_in_memory(stamps)
            fab_notes.print_via_protection_record(record, 'route')
            if results_data is not None:
                results_data['via_in_pad'] = record
        elif output_file and os.path.exists(output_file):
            record = fab_notes.ship_via_protection_file(output_file, input_snapshot, 'route')
            from net_tie_order import put_first
            put_first(output_file)
    except Exception as e:                                       # noqa: BLE001
        print(f"  (via protection stamp skipped: {type(e).__name__}: {e})")
        record = None
    if record is not None:
        print('VIA_IN_PAD_JSON: ' + json.dumps(record))
    return record


class _Shipped:
    """The board as the file PATH, which a run writes, has it by now: read once for the closing looks at it that change nothing there. (Each read it for itself, and what it had read
    stood until the step's end: seventeen boards side by side, 25 MB each on a large one)"""

    def __init__(self, path):
        self.path, self.at, self.board = path, None, None

    def __call__(self):
        from kicad_parser import parse_kicad_pcb
        its = [os.stat(p) if os.path.isfile(p) else None for p in (self.path, *(os.path.splitext(self.path)[0] + e for e in ('.kicad_pro', '.kicad_dru')))]
        at = [t and (t.st_mtime_ns, t.st_size) for t in its]
        if at != self.at:
            self.board = None
            self.at, self.board = at, parse_kicad_pcb(self.path)
        return self.board


def _strip_written_copper(output_file, segments, vias, name_of,
                          match_width=False, unmatched_out=None):
    """Delete `segments` and `vias` from the written file, in place. Returns
    the (segments, vias) counts actually deleted, which the caller reports;
    `unmatched_out`, if given, receives the SEGMENTS no block matched.

    The name map rides whenever the file references nets by name
    (`board_uses_name_nets`, the writer's own test). remove_*_from_content
    resolves each block in its own dialect, but a name-ref block can match a
    target only through the map. The late passes gated the map on the version
    stamp (`is_kicad_10`) instead, so on a pre-KiCad-10 file whose copper
    carries name refs -- the mixed dialect this repo's own chain writes -- they
    matched NOTHING and printed the model's count anyway (#1312: imx6ulz's
    strict collapse "removed 291" and the file kept all 3014 segments)."""
    from kicad_parser import board_uses_name_nets
    from kicad_writer import (remove_segments_from_content,
                              remove_vias_from_content, write_with)
    with open(output_file, 'r', encoding='utf-8') as _f:
        content = _f.read()
    nmap = name_of if board_uses_name_nets(content) else None
    n_s = n_v = 0
    if segments:
        content, n_s = remove_segments_from_content(content, segments,
                                                    net_id_to_name=nmap,
                                                    unmatched_out=unmatched_out,
                                                    match_width=match_width)
    if vias:
        content, n_v = remove_vias_from_content(content, vias,
                                                net_id_to_name=nmap)
    if n_s or n_v:
        write_with(output_file, content)
    return n_s, n_v


def _pair_unit_lap(output_file, rk, filter_names):
    """Pair-unit lap (pair_exchange.py): when the reconciliation laps end
    with one leg of a pair open and blaming its partner, strip both legs and
    the nets crossing their shared pad row, route the legs, then the
    crossers. Works on a copy; the copy replaces `output_file` only when both
    sub-runs close every net they were given at nominal rules (escalation
    off: the rescue may only refine the grid). Returns the nets it closed that were open before (0 =
    board untouched). KICAD_PAIR_UNIT_LAP=0 disables it."""
    import shutil
    import glob as _glob
    import pair_exchange as _px
    if os.environ.get('KICAD_PAIR_UNIT_LAP', '1') == '0':
        return 0
    tlo = dict(getattr(batch_route, '_targets_left_open', None) or {})
    if not tlo:
        return 0
    pcb = parse_kicad_pcb(output_file)
    name_of = {nid: n.name for nid, n in pcb.nets.items()}
    id_of = {v: k for k, v in name_of.items()}
    pairs = _px.find_exchanges(tlo, id_of)
    if not pairs:
        return 0
    zone_names = {name_of.get(z.net_id) for z in pour_zones(pcb.zones)}

    def _pads(nm):
        return [(p.component_ref, p.global_x, p.global_y,
                 max(p.size_x, p.size_y) / 2, max(p.size_x, p.size_y) / 2)
                for p in (pcb.pads_by_net.get(id_of[nm]) or [])]

    closed = 0
    saved_tlo = getattr(batch_route, '_targets_left_open', None)
    saved_vic = getattr(batch_route, '_victims_left_open', None)
    for x, y in pairs:
        # The legs are stripped whole, so they pass the same guard as the
        # crossers: a protected, locked or held net (#521, #1279), a net the
        # step's filter keeps hands off, a pour net or a supply rail is not
        # this lap's to rip -- the pair is skipped.
        skip = next((f"{n} is a pour net" for n in (x, y) if n in zone_names),
                    None)
        if skip is None:
            skip = next((f"{n} is a supply rail" for n in (x, y)
                         if _px.is_power_leg(
                             p.pintype for p in
                             (pcb.pads_by_net.get(id_of[n]) or []))), None)
        if skip is None:
            _kept = set(filter_names([x, y]))
            _held = [n for n in (x, y) if n not in _kept]
            if _held:
                skip = (f"{', '.join(_held)} may not be ripped by this step "
                        f"(protected, locked, held or outside its net filter)")
        if skip is not None:
            print(f"  Pair-unit lap: {x}/{y} skipped -- {skip}")
            continue
        box = _px.shared_pad_box(_pads(x), _pads(y))
        if box is None:
            print(f"  Pair-unit lap: {x}/{y} share no footprint -- skipped")
            continue
        segs = [(name_of.get(s.net_id), s.start_x, s.start_y, s.end_x,
                 s.end_y) for s in pcb.segments]
        vias = [(name_of.get(v.net_id), v.x, v.y) for v in pcb.vias]
        cand = [n for n in _px.crossers_in_box(segs, vias, box, (x, y))
                if n not in zone_names]
        crossers = [n for n in filter_names(cand)][:_px.CROSSER_CAP]
        tmp = output_file[:-len('.kicad_pcb')] + '.pairlap.kicad_pcb' \
            if output_file.endswith('.kicad_pcb') else output_file + '.pairlap'
        _stage_lap_board(output_file, tmp)
        strip_ids = {id_of[n] for n in [x, y] + crossers}
        n_s, n_v = _strip_written_copper(
            tmp, [s for s in pcb.segments if s.net_id in strip_ids],
            [v for v in pcb.vias if v.net_id in strip_ids], name_of)
        print(f"  Pair-unit lap: {x} open against its partner {y} -- "
              f"stripped {n_s} segment(s) / {n_v} via(s) of the pair"
              + (f" and the row's crosser(s) {', '.join(crossers)}"
                 if crossers else "")
              + "; routing the pair first, then the crossers")
        sub = dict(rk, force_reroute=False, return_results=False)
        # Nominal rules only: the rescue keeps its finer-grid rung (an
        # interleaved row's pads sit off the coarse grid -- USB-C 0.5 mm
        # pitch at x.x5) but, under escalation 'off', may shrink no width,
        # clearance or via; terminal escalation is off.
        import fab_tiers as _ft
        _knobs = (env_knobs.TERMINAL_ESCALATION, _ft._ESCALATION)
        env_knobs.TERMINAL_ESCALATION = False
        _ft._ESCALATION = 'off'
        ok = False
        try:
            _ok1, f1, _t1 = batch_route(tmp, tmp, [x, y], **sub)
            f2 = 0
            if not f1 and crossers:
                _ok2, f2, _t2 = batch_route(tmp, tmp, crossers, **sub)
            ok = not f1 and not f2
            why = (f"{f1} pair leg(s) failed" if f1 else
                   f"{f2} crosser(s) failed" if f2 else "")
        except (Exception, SystemExit) as e:  # the lap is optional; the board stays
            why = f"{type(e).__name__}: {e}"
        finally:
            env_knobs.TERMINAL_ESCALATION, _ft._ESCALATION = _knobs
        if ok:
            shutil.copyfile(tmp, output_file)
            was_open = [n for n in (x, y) if n in tlo]
            closed += len(was_open)
            for n in (x, y):
                tlo.pop(n, None)
            saved_tlo = dict(tlo)
            print(f"  Pair-unit lap: {x}/{y} routed as a unit"
                  + (f", {', '.join(crossers)} rerouted" if crossers else "")
                  + " -- kept")
            pcb = parse_kicad_pcb(output_file)
        else:
            print(f"  Pair-unit lap: {x}/{y} not kept ({why}); board "
                  f"unchanged")
        for f in _glob.glob(tmp[:-len('.kicad_pcb')] + '.*') \
                if tmp.endswith('.kicad_pcb') else [tmp]:
            try:
                os.remove(f)
            except OSError:
                pass
    batch_route._targets_left_open = saved_tlo
    batch_route._victims_left_open = saved_vic
    return closed


def _stage_lap_board(src, dst):
    """Copy the board ``src`` to ``dst`` with its sibling project files.

    The lap routes ``dst`` in a fresh batch_route, which reads the board's
    rules (the copper-to-hole floor of resolve_hole_clearance, custom DRC
    rules, the design brief's keep-away rules) from the siblings next to it.
    A bare board copy has none, so the lap's map dropped the #1038 via-copper
    keep-out and placed a via 0.16 mm off an NPTH wall under a declared 0.25.
    The siblings are copy_board's SIBLING_EXTS, the one list every sibling
    copy carries."""
    import shutil
    from copy_board import copy_siblings
    shutil.copyfile(src, dst)
    copy_siblings(src, dst)


def _ask_open_nets(names, given, pcb_data, output_file, results_data, config, input_file, stage, drop, merge):
    """THE NETS EVERY PASS OF THE STEP LEFT OPEN, `names`, each asked once more together with the routes in its way
    (pour_cut_exchange.repair_cut_pieces, kept on KiCad's word alone). `given()`: the board the step was handed, and which
    of the nets it routes were open on it (their stubs may move too). Both fronts, as _verified_pour_reaudit -> the
    repair's record, None where nothing was asked"""
    from kicad_oracle import oracle_net_ids_by_name
    from pour_cut_exchange import by_name, laid_since, repair_cut_pieces
    if not names:
        return None
    gui = results_data is not None
    board, tmps = stage() if gui else (output_file, [])
    try:
        if not board:
            print(f"\nOpen nets: no staged board -- {', '.join(names)} not asked again")
            return None
        print(f"\nOpen nets: asking for {', '.join(names[:12])}{f' and {len(names) - 12} more' if len(names) > 12 else ''}"
              " together with the routes in the way")
        cfg, maps = by_name(config, pcb_data.nets)
        rec = repair_cut_pieces(
            board, [(n,) for n in names], laid_since(parse_kicad_pcb(board), *given()), cfg, project_from=input_file,
            net_clearances_by_name=config.net_clearances_by_name(pcb_data.nets), net_widths_by_name=maps,
            net_ids_by_name=oracle_net_ids_by_name(pcb_data.nets))
        if gui and rec['repaired']:
            merge(rec, results_data)
        if rec['repaired'] and getattr(pcb_data, '_laid_sense_groups', None):
            from sense_lines import groups_on                   # (a sensing line that gave way is held where it now stands)
            now = {g[0]: g for g in groups_on(parse_kicad_pcb(board))}
            pcb_data._laid_sense_groups = [now.get(g[0], g) for g in pcb_data._laid_sense_groups]
    finally:
        drop(tmps)
    part = len([n for n in rec['repaired'] if n not in rec['whole']])
    part = f", {part} piece(s) of the others" if part else ''
    print(f"  Open nets: {len(rec['whole'])} of {len(names)} joined{part}, {rec['time']:.1f}s, {rec['asked']} questions")
    return rec


def _verified_pour_reaudit(first, lap, scope, custody, pcb_data, output_file,
                           results_data, reaudit, config, input_file,
                           cancel_check, stage, drop, merge, oracle_nets):
    """The verified-pour re-audit: on the board a lap of the final
    reconciliation left (`lap`, a reconcile_laps.LapBoard; it is the board on
    the table), re-audit the zone nets `scope` the plane finalize's oracle
    verified complete before the laps (`first`), weld what the laps cut, and
    refuse the board when the weld cannot mend a pour and the laps did not
    connect more than they cut.

    The re-audit is the finalize's own oracle leg over the same nets
    (`reaudit`: its (nets, config, class map, width map) tuple), so a healthy
    board pays one refill and exits at round 0. When a pour stays cut, the
    verified board and this one are compared (improvement_gate.
    verified_pour_compare, the gate's pour-trade tie rule included) with every
    pour graded by KiCad: the verified pours complete before and as the
    re-audit left them after, and the pours the oracle left open at the audit
    (`custody`, {name: links}) open before and on the exact fill after.

    Both fronts: the CLI (results_data None) audits the written file; the GUI
    audits a board `stage()` saves ((path, temps); `drop` removes the temps),
    and `merge(orc, results_data)` puts the weld into the change-set.
    `oracle_nets` collects the nets the weld laid copper on (#984).

    Returns (the record for summary['pour_reaudit'], the LapBoard with the
    weld, {net name: (False, links, links)} of the pours left cut); the
    record's 'verdict' is 'whole', 'refused', 'kept' or 'unchecked', and
    lap.about['cut_links'] holds the links of the pours left cut."""
    import kicad_oracle
    gui = results_data is not None
    rec = {'scope': list(scope)}
    tmps = []
    cust_after = None
    try:
        if gui:
            board, tmps = stage()
            if not board:
                rec['verdict'] = 'unchecked'
                rec['why'] = 'no staged board'
                print("  Pour re-audit: no staged board -- the zone nets the "
                      "finalize verified are NOT re-audited after the final "
                      "reconciliation")
                return rec, lap, {}
            kw = {'net_ids_by_name':
                  kicad_oracle.oracle_net_ids_by_name(pcb_data.nets)}
        else:
            board, kw = output_file, {}
        print(f"\nPour re-audit: re-auditing {len(scope)} zone net(s) KiCad "
              f"verified complete before the final reconciliation: "
              f"{', '.join(scope)}")
        orc = kicad_oracle.oracle_reconnect(
            board, list(scope), reaudit[1],
            track_via_clearance=defaults.PLANE_TRACK_VIA_CLEARANCE,
            hole_to_hole_clearance=config.hole_to_hole_clearance,
            cancel_check=cancel_check, project_from=input_file,
            net_clearances_by_name=reaudit[2],
            net_widths_by_name=reaudit[3], **kw)
        rl = orc.get('remaining_links')
        broken = {}
        for lk in (rl or ()):
            if lk and lk[0] in set(scope):
                broken[lk[0]] = broken.get(lk[0], 0) + 1
        if broken and custody and orc.get('available'):
            # the board the oracle just edited is the reconciled one
            cust_after = _exact_pour_states(parse_kicad_pcb(board), board,
                                            sorted(custody),
                                            project_from=input_file)
        if gui:
            merge(orc, results_data)
    finally:
        drop(tmps)
    rec['reaudit'] = {k: orc.get(k) for k in
                      ('available', 'reason', 'rounds', 'links_routed',
                       'links_failed', 'remaining')}
    if orc.get('links_routed'):
        oracle_nets.update(scope)               # #984 bridges its joints
        lap = lap.again()
    if not orc.get('available') or rl is None:
        rec['verdict'] = 'unchecked'
        rec['why'] = orc.get('why') or 'no link detail'
        print(f"  Pour re-audit: no verdict ({rec['why']}) -- the "
              f"reconciliation is kept unchecked")
        return rec, lap, {}
    rec['broken'] = sorted(broken)
    if not broken:
        rec['verdict'] = 'whole'
        print(f"  Pour re-audit: every verified pour is whole after the "
              f"reconciliation ({orc.get('links_routed', 0)} link(s) welded "
              f"back)")
        return rec, lap, {}
    # The weld could not mend them: grade the verified board against this
    # one, every pour by KiCad.
    from improvement_gate import verified_pour_compare
    k_before, k_after = {}, {}
    for n in scope:
        k_before[n] = (True, 0)
        seen = lap.grades.get(n, (True, 0))
        k_after[n] = ((False, max(broken[n], 0 if seen[0] else seen[1]))
                      if n in broken else (True, 0))
    for n, k in (custody or {}).items():
        if cust_after and n in cust_after:
            k_before[n] = (False, max(1, int(k)))
            k_after[n] = cust_after[n]
    cmp, verdict = verified_pour_compare(
        first.grades, lap.grades, str, k_before, k_after, lap.pours)
    rec.update({k: cmp[k] for k in ('lost', 'gained', 'lost_zone',
                                    'disconnected_pads_before',
                                    'disconnected_pads_after')})
    lap.about['cut_links'] = [lk for lk in rl if lk and lk[0] in broken]
    cut = ', '.join(f"{n} ({k} link(s))" for n, k in sorted(broken.items()))
    rec['verdict'] = 'refused' if verdict == 'reject' else 'kept'
    print(f"{RED}  Pour re-audit: the final reconciliation cut verified "
          f"pour(s) {cut} and the weld could not mend them; it connected "
          f"{len(cmp['gained'])} net(s)"
          + (f" [{', '.join(cmp['gained'][:6])}]" if cmp['gained'] else "")
          + f" and broke {len(cmp['lost'])} [{', '.join(cmp['lost'][:6])}],"
          f" disconnected pads {cmp['disconnected_pads_before']} -> "
          f"{cmp['disconnected_pads_after']} -- "
          + ("REFUSED: another board goes on" if verdict == 'reject'
             else "KEPT") + RESET)
    return rec, lap, {n: (False, k_after[n][1], k) for n, k in broken.items()}


def _print_skew_moved(rows, what):
    """The #1759 WARNING, one line per group `what` moved out of its skew
    rule (check_drc.skew_moved_out_of_range rows)."""
    for _sm in rows:
        _lim = ' / '.join(f"{_k[:3]} {_sm[_k]:g}" for _k in ('min_mm', 'max_mm')
                          if _sm[_k] is not None)
        print(f"  {RED}WARNING{RESET}: {what} moved "
              f"{' / '.join(_sm['nets'])} out of its skew rule "
              f"'{_sm['rule']}' ({_lim} mm): skew {_sm['skew_before_mm']:.4f} "
              f"-> {_sm['skew_after_mm']:.4f} mm"
              + ("" if _sm['was_within'] else " (already out, now further)")
              + " -- route.py does not re-match it (#1759)")


def _print_length_moved(rows, what):
    """The #1851 WARNING, one line per net `what` moved out of its
    `.kicad_dru` length window (check_drc.length_moved_out_of_window rows)."""
    for _lm in rows:
        _u = _lm['unit']
        _lim = ' / '.join(f"{_k} {_lm[_k]:g}" for _k in ('min', 'max')
                          if _lm[_k] is not None)
        print(f"  {RED}WARNING{RESET}: {what} moved {_lm['net']} out of its "
              f"length rule '{_lm['rule']}' ({_lim} {_u}): "
              f"{_lm['length_before']:.4f} -> {_lm['length_after']:.4f} {_u}"
              + ("" if _lm['was_within'] else " (already out, now further)")
              + " -- route.py does not re-tune it (#1851)")


def _late_board1798(pcb_data, output_file, return_results, results_data,
                    write_model):
    """The board the end-of-run passes read and change, for the #1798 skew
    and #1851 length measurements: the written file on the CLI (a re-parse),
    the write model on the GUI, pcb_data itself on the "nothing to route"
    return. None when there is no such board (no file written)."""
    import copy as _copy
    if return_results:
        board = _copy.copy(pcb_data)
        if write_model is not None:
            segs_by_net, vias_by_net = write_model(results_data or {})
            board.segments = [x for _l in segs_by_net.values() for x in _l]
            board.vias = [x for _l in vias_by_net.values() for x in _l]
        else:
            board.segments = list(pcb_data.segments)
            board.vias = list(pcb_data.vias)
        return board
    if output_file and os.path.isfile(output_file):
        from kicad_parser import parse_kicad_pcb as _pk1798
        return _pk1798(output_file)
    return None


def _late_length_snapshot1851(pcb_data, output_file, return_results, results_data,
                              write_model, rule_path, scope_names):
    """#1851: check_drc.length_window_snapshot on the board the end-of-run
    passes read and change (_late_board1798), for the nets in `scope_names`.
    {} when no length rule binds one, which costs no parse, and when the
    measurement fails, which is said on the console."""
    try:
        from check_drc import length_rule_nets, length_window_snapshot
        names = set(scope_names)
        bound = length_rule_nets(rule_path, pcb_data).bound
        if not any(pcb_data.nets[m].name in names for m in bound
                   if m in pcb_data.nets):
            return {}
        board = _late_board1798(pcb_data, output_file, return_results,
                                results_data, write_model)
        if board is None:
            return {}
        ids = {nid for nid, n in board.nets.items() if n.name in names}
        return length_window_snapshot(board, rule_path, ids)
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (#1851 end-of-run length measurement failed: "
              f"{type(_e).__name__}: {_e})")
        return {}


def _skew_row_key(row):
    """A skew row's group by NAME (rule, nets): the CLI measures the shipped
    board on a re-parse of the written file, whose net ids need not be the
    ones the run's pcb_data carries."""
    return (row['rule'], tuple(sorted(row['nets'])))


def _skew_by_name(snap):
    """A check_drc.skew_group_snapshot keyed by _skew_row_key, its measured
    groups only (a group either side cannot measure is never compared)."""
    return {_skew_row_key(r): r for r in (snap or {}).values() if r}


def _late_skew_snapshot1798(pcb_data, output_file, return_results, results_data,
                            write_model, skew_path, scope_names):
    """#1798: the #1759 skew measurement, on the board the end-of-run passes
    (_late_strict_collapse1063 and the rest) read and change
    (_late_board1798), keyed by name (_skew_by_name), for the groups with a
    member in `scope_names`. {} when no skew rule binds a net in scope, which
    costs no parse, and when the measurement fails, which is said on the
    console."""
    try:
        from check_drc import (skew_rule_groups, skew_group_snapshot,
                               recorded_chain_groups)
        groups, _u = skew_rule_groups(skew_path, pcb_data)
        groups = list(groups) + [(None, p + n) for _c, p, n in
                                 recorded_chain_groups(skew_path, pcb_data)]
        names = set(scope_names)
        if not any(pcb_data.nets[m].name in names for _r, ms in groups
                   for m in ms if m in pcb_data.nets):
            return {}
        board = _late_board1798(pcb_data, output_file, return_results,
                                results_data, write_model)
        if board is None:
            return {}
        ids = {nid for nid, n in board.nets.items() if n.name in names}
        return _skew_by_name(skew_group_snapshot(board, skew_path, ids))
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (#1798 end-of-run skew measurement failed: "
              f"{type(_e).__name__}: {_e})")
        return {}


def _shipped_skew_rows1798(in_run_rows, at_input, shipped):
    """#1798: the step's skew_moved_by_cleanup rows, read on the board it
    ships. ONE comparison, from `at_input` (the #1759 snapshot taken before
    the post-route cleanup) to `shipped` (_late_skew_snapshot1798 after the
    end-of-run passes), so every pass between them is in it. The post-route
    cleanup's own rows (`in_run_rows`, printed as it ran) describe a board
    that need not ship: a late pass can take back copper the cleanup laid
    (a pair was named at 0.39 mm and shipped at 0.0878 mm) or move the group
    again. The rows returned replace them.

    A row is printed unless the post-route line already gave it at the skew
    it ships at. A group that line named and that ships no further out than
    it came in gets no row and one closing line. A group that line named
    and that the shipped board cannot measure keeps its in-run row."""
    from check_drc import skew_moved_out_of_range
    rows = skew_moved_out_of_range(_skew_by_name(at_input), shipped)
    said = {_skew_row_key(r): r for r in in_run_rows or ()}
    _print_skew_moved(
        [r for r in rows if _skew_row_key(r) not in said
         or abs(said[_skew_row_key(r)]['skew_after_mm']
                - r['skew_after_mm']) > 1e-4],
        "the post-route and end-of-run cleanups (#1798)")
    for k in sorted(said.keys() - {_skew_row_key(r) for r in rows}):
        a = shipped.get(k)
        if a is None:
            rows.append(said[k])
            continue
        within = a['excess_mm'] <= 1e-4
        _lim = ' / '.join(f"{_k[:3]} {a[_k]:g}" for _k in ('min_mm', 'max_mm')
                          if a[_k] is not None)
        print(f"  {' / '.join(a['nets'])} ships "
              + ("within" if within else "no further out of")
              + f" its skew rule '{a['rule']}' ({_lim} mm)"
              + ("" if within else " than it came in")
              + f": skew {a['skew_mm']:.4f} mm after the end-of-run cleanup "
              f"(#1798), not the {said[k]['skew_after_mm']:.4f} mm the "
              f"post-route cleanup's WARNING gave")
    return rows


def _write_model_copper(orig_seg_by_net, orig_via_by_net, rd):
    """The board the GUI applier will produce from `rd`: the input copper
    (`orig_*_by_net`) MINUS what it removes PLUS what it adds, as
    ({net: segs}, {net: vias}) -- batch_route's _gui_write_model."""
    _drop_s = {id(s) for s in (rd.get('segments_to_remove') or [])}
    _drop_v = {id(v) for v in (rd.get('vias_to_remove') or [])}
    _as = {nid: [s for s in lst if id(s) not in _drop_s]
           for nid, lst in orig_seg_by_net.items()}
    _av = {nid: [v for v in lst if id(v) not in _drop_v]
           for nid, lst in orig_via_by_net.items()}
    for _r6 in rd.get('results', []):
        for _s6 in (_r6.get('new_segments') or []):
            _as.setdefault(_s6.net_id, []).append(_s6)
        for _v6 in (_r6.get('new_vias') or []):
            _av.setdefault(_v6.net_id, []).append(_v6)
    for _s6 in (rd.get('all_swap_segments') or []):
        _as.setdefault(_s6.net_id, []).append(_s6)
    for _v6 in (rd.get('all_swap_vias') or []):
        _av.setdefault(_v6.net_id, []).append(_v6)
    return _as, _av


def _shipped_copper_signature(pcb_data, output_file, return_results,
                              results_data, write_model):
    """copper_signature of the board the run would ship NOW: the written file
    on the CLI, the write model on the GUI. None when there is no board to
    read (the caller then cannot tell copper apart by when it was laid)."""
    from improvement_gate import copper_signature
    try:
        if return_results:
            if write_model is None:
                return None
            sb, vb = write_model(results_data or {})
            segs = [x for _l in sb.values() for x in _l]
            vias = [x for _l in vb.values() for x in _l]
            nets = pcb_data.nets
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk_sig
            b = _pk_sig(output_file)
            segs, vias, nets = b.segments, b.vias, b.nets
        else:
            return None
        return copper_signature(
            segs, vias, lambda nid: nets[nid].name if nid in nets else None)
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (copper snapshot skipped: {type(_e).__name__}: {_e})")
        return None


def _finalize_laid_copper(before, after, before_reaudit, at_end, custody_names):
    """{net name: Counter of copper_item_key}: the copper the plane finalize
    laid, from _shipped_copper_signature snapshots taken as it began
    (`before`), as it ended (`after`), after the reconciliation
    (`before_reaudit`) and before the end-of-run passes (`at_end`): what the
    finalize itself laid (its pad repair, region joins, oracle welds), what
    the reconciliation laid on the nets the finalize handed it in custody
    (`custody_names`, its forced links), and what the re-audits and their
    soft-joint bridge laid after it. None when the first snapshot is
    missing. A missing later snapshot spares everything from the last one
    there is on, so copper whose pass is unknown is never taken."""
    from collections import Counter
    if before is None:
        return None

    def laid(a, b, names=None):
        return {n: Counter(c) - Counter(a.get(n) or {})
                for n, c in (b or {}).items()
                if names is None or n in names}
    out = {}

    def add(d):
        for n, c in d.items():
            if c:
                out[n] = out.get(n, Counter()) + c
    if after is None:
        add(laid(before, at_end or before_reaudit or {}))
        return out
    add(laid(before, after))
    if before_reaudit is None:
        add(laid(after, at_end or {}))
        return out
    add(laid(after, before_reaudit, set(custody_names or ())))
    add(laid(before_reaudit, at_end or {}))
    return out


def _open_nets_of_run(board, net_ids, poured):
    """Names of the nets of `net_ids` (the run's own --nets) still open on
    `board`, graded as the end-of-run re-grade grades them
    (improvement_gate.grade_nets: a single net not joined, a multipoint
    net's pads short of joined), on fill models built for `board`'s copper.
    The nets without a pour go first, and a pour net is graded only when
    every one of them is joined: one open net is the whole answer the caller
    needs."""
    from improvement_gate import grade_nets
    from plane_fill_model import CopperView
    view = CopperView(board, board.segments, board.vias)
    name_of = {nid: n.name for nid, n in board.nets.items()}
    plain = sorted(n for n in net_ids if n not in poured)
    for group in (plain, sorted(n for n in net_ids if n in poured)):
        out = {name_of.get(nid, str(nid)) for nid, g in
               grade_nets(view, group).items() if g['broken']}
        if out:
            return out
    return set()


def _late_pour_redundant_prune(pcb_data, output_file, return_results,
                               results_data, write_model, input_signature,
                               scope_names, keep_input_copper,
                               clearances_by_name=None,
                               finalize_laid=None, channel_margin=None):
    """Drop the tracks this run laid that a poured net's own pour makes
    redundant (pcb_modification.prune_pour_redundant_tracks): a run of track
    on a layer where its net pours, inside the pour, between copper the pour
    joins anyway -- on a power net, copper under the asked width that only
    crowds the pour. Every removal is held to the joins KiCad's fill is sure
    to make (#1581), never to a pour that is not really there.

    ONCE, on the board this run SHIPS, after every pass that lays copper
    (the routing, the plane finalize, the reconciliation): a track is laid
    when the pour is cut there, and later copper -- a straightened staircase,
    a rip -- can open the pour again, so only the finished board can say
    which tracks the pour has made redundant. Same plumbing and scope as
    _late_strict_collapse1063: the written file on the CLI, the write model on
    the GUI; the run's nets plus every net whose copper it changed; only the
    copper this run laid, never locked or sense-held copper. Input copper is
    told from it by the line it lies on (input_signature,
    improvement_gate.tracks_along), whatever pieces it is in by now: a tie
    that an earlier step laid from a ball to its via, two of its pieces joined
    into one on the way, was taken for this run's and removed, and a later
    step cut the pour that had carried the ball since. A via the removal
    leaves dangling is the dangling-via sweep's, which runs after it.
    ``clearances_by_name`` ({net name: class clearance}) carves the fill the
    removal is held to at each foreign item's class, as KiCad refills, and
    as the finalize's model reads it.
    ``finalize_laid`` ({net name: Counter of copper_item_key},
    _finalize_laid_copper) is the copper the plane finalize laid: its pad
    repair, region joins and oracle welds, the custody links it handed the
    reconciliation, and the welds of the re-audits after it. Each ties a pad
    or a piece of pour the fill was read as cut off, and none is taken.
    None: nothing recorded, every copper the run laid may go.
    ``channel_margin`` is prune_pour_redundant_tracks' (necks don't count).
    Nothing is removed while the run leaves one of its own nets (its --nets,
    ``scope_names``) open (_open_nets_of_run): a later step routes it, and
    its routes cross the pour where a pruned track kept the way shut.
    Returns the number of segments removed."""
    import copy as _copy
    from improvement_gate import copper_signature, tracks_along
    from pcb_modification import prune_pour_redundant_tracks
    try:
        rd = None
        if return_results:
            rd = results_data if results_data is not None else {}
            board = _copy.copy(pcb_data)
            if write_model is not None:
                segs_by_net, _vb = write_model(rd)
                board.segments = [x for _l in segs_by_net.values() for x in _l]
                board.vias = [x for _l in _vb.values() for x in _l]
            else:
                board.segments = list(pcb_data.segments)
                board.vias = list(pcb_data.vias)
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk_pour
            board = _pk_pour(output_file)
        else:
            return 0
        from kicad_parser import pour_zones
        name_of = {nid: n.name for nid, n in board.nets.items()}
        poured = {z.net_id for z in pour_zones(getattr(board, 'zones', None) or ())}
        if not poured:
            return 0
        final_sig = copper_signature(board.segments, board.vias, name_of.get)
        changed = {n for n in set(final_sig) | set(input_signature or {})
                   if final_sig.get(n) != (input_signature or {}).get(n)}
        names = set(scope_names) | changed
        scope = {nid for nid, nm in name_of.items() if nm in names and nid in poured}
        if not scope:
            return 0
        # No prune while the run leaves a net it was asked to route open: a
        # later step routes it, and its routes cross the pour where a pruned
        # track held the pour's pieces together and kept the way shut.
        still_open = _open_nets_of_run(
            board, {nid for nid, nm in name_of.items() if nm in set(scope_names)},
            poured)
        if still_open:
            print(f"  Pour-redundant tracks (end of run): none removed -- the "
                  f"run leaves {len(still_open)} of its net(s) open "
                  f"({', '.join(sorted(still_open)[:6])}"
                  f"{', ...' if len(still_open) > 6 else ''}), which a later "
                  f"step routes across the pour")
            return 0
        given = tracks_along(board.segments, input_signature, name_of.get)
        # The finalize's copper ties a pad or a piece of pour the fill was
        # read as cut off (a pad on a pinched fill island): no reading of the
        # fill here takes it back.
        spare = tracks_along(board.segments, finalize_laid, name_of.get) - given
        spared = sum(1 for s in board.segments if id(s) in spare and s.net_id in scope)
        owned = {id(s) for s in board.segments} - given - spare
        nc = None
        if clearances_by_name:
            nc = {nid: clearances_by_name[nm] for nid, nm in name_of.items()
                  if nm in clearances_by_name}
        removed, nets = prune_pour_redundant_tracks(
            board, scope_net_ids=scope, removable_ids=owned, net_clearances=nc,
            channel_margin=channel_margin)
        if not removed:
            return 0
        if return_results:
            gone = {id(x) for x in removed}
            for r in rd.get('results') or []:
                if r.get('new_segments'):
                    r['new_segments'] = [x for x in r['new_segments']
                                         if id(x) not in gone]
            if rd.get('all_swap_segments'):
                rd['all_swap_segments'] = [x for x in rd['all_swap_segments']
                                           if id(x) not in gone]
            pcb_data.segments = [x for x in pcb_data.segments
                                 if id(x) not in gone]
            bump_copper_epoch(pcb_data)
            n_s = len(removed)
        else:
            n_s, _nv = _strip_written_copper(output_file, removed, [], name_of)
            if n_s != len(removed):
                print(f"  WARNING: pour-redundant prune: chose {len(removed)} "
                      f"segment(s), found {n_s} in the written file")
        import math as _m
        mm = sum(_m.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in removed)
        print(f"  Pour-redundant tracks (end of run): removed {n_s} segment(s), "
              f"{mm:.1f} mm, on {nets} poured net(s): their pour joins those "
              f"ends anyway" + (f"; kept the {spared} the plane finalize laid"
                                if spared else ""))
        return n_s
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run pour-redundant prune skipped: "
              f"{type(_e).__name__}: {_e})")
        return 0


def _late_strict_collapse1063(pcb_data, output_file, return_results, results_data,
                              write_model, input_signature, scope_names,
                              keep_input_copper, keep_middles=0.0):
    """The #1063 strict collapse, ONCE, on the board this run SHIPS.

    It used to run inside run_post_route_cleanup, before the plane finalize
    and the reconciliation -- and it removes a lot (cparti_fpga: 1063
    segments where the pre-#1063 collapse removed 200). Those passes rip and
    reroute around this copper, so collapsing it first steered them: from one
    fixed input, cparti's route step went from 6 open nets to 15, every
    removal innocent on its own (applied to the finished board it opens
    nothing, by us or by KiCad). So the in-run cleanups now skip it and this
    pass runs after every pass that lays copper, on the board the run ships:
    the written file on the CLI, the write model on the GUI -- never
    pcb_data, whose rip/reroute debris reaches no apply channel and could
    vouch for a removal the shipped board cannot afford.

    Ownership is by VALUE against the input board (`input_signature`,
    improvement_gate.copper_item_key), the same on both fronts: copper the
    input did not have is this run's, so a via it frees may go and
    --keep-input-copper protects the rest. Scope: the run's nets plus every
    net whose copper it changed. The model skips a net it cannot grade (a
    broken net, a zoned net, one over STRICT_REMOVAL_MAX_SEGS), leaves no
    dangle, island, dangling via or soft joint, and never removes a pad's
    connection -- see StrictRemovalModel. `keep_middles`: for a run that takes
    the last look at its tracks itself: what leads a track on to the middle of
    its pad or via stays, that of a finished board routed once more as well,
    whose tracks the look does not draw anew.

    Returns (segments removed, vias dropped).
    """
    import copy as _copy
    from collections import Counter
    from improvement_gate import copper_signature, copper_item_key
    from pcb_modification import collapse_strict_redundant
    try:
        if return_results:
            rd = results_data or {}
            board = _copy.copy(pcb_data)
            if write_model is not None:
                segs_by_net, vias_by_net = write_model(rd)
                board.segments = [s for _l in segs_by_net.values() for s in _l]
                board.vias = [v for _l in vias_by_net.values() for v in _l]
            else:
                # the "nothing to route" return (#1499): the board as it stands
                board.segments = list(pcb_data.segments)
                board.vias = list(pcb_data.vias)
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk1063
            board = _pk1063(output_file)
        else:
            return 0, 0
        name_of = {nid: n.name for nid, n in board.nets.items()}
        final_sig = copper_signature(board.segments, board.vias, name_of.get)
        left = {n: Counter(c) for n, c in (input_signature or {}).items()}
        owned_segs, owned_vias = [], []
        for item in list(board.segments) + list(board.vias):
            c = left.get(name_of.get(item.net_id))
            k = copper_item_key(item)
            if c and c[k] > 0:
                c[k] -= 1                   # input copper
            elif hasattr(item, 'start_x'):
                owned_segs.append(item)
            else:
                owned_vias.append(item)
        changed = {n for n in set(final_sig) | set(input_signature or {})
                   if final_sig.get(n) != (input_signature or {}).get(n)}
        names = set(scope_names) | changed
        scope = {nid for nid, nm in name_of.items() if nm in names}
        before_s, before_v = list(board.segments), list(board.vias)
        _stats = {}
        collapse_strict_redundant(
            [{'new_segments': owned_segs, 'new_vias': owned_vias}], board,
            scope, keep_input_copper=keep_input_copper, stats=_stats,
            keep_middles=keep_middles)
        kept_s = {id(s) for s in board.segments}
        kept_v = {id(v) for v in board.vias}
        removed = [s for s in before_s if id(s) not in kept_s]
        dropped = [v for v in before_v if id(v) not in kept_v]
        if not (removed or dropped):
            return 0, 0
        if return_results:
            # Back onto the applier's channels: this run's copper leaves the
            # list that adds it, input copper joins the removal lists.
            gone = {id(x) for x in removed + dropped}
            for r in rd.get('results') or []:
                for key in ('new_segments', 'new_vias'):
                    if r.get(key):
                        r[key] = [x for x in r[key] if id(x) not in gone]
            for key in ('all_swap_segments', 'all_swap_vias'):
                if rd.get(key):
                    rd[key] = [x for x in rd[key] if id(x) not in gone]
            in_ids = {id(x) for x in before_s + before_v} - \
                {id(x) for x in owned_segs + owned_vias}
            rd.setdefault('segments_to_remove', []).extend(
                s for s in removed if id(s) in in_ids)
            rd.setdefault('vias_to_remove', []).extend(
                v for v in dropped if id(v) in in_ids)
            pcb_data.segments = [s for s in pcb_data.segments if id(s) not in gone]
            pcb_data.vias = [v for v in pcb_data.vias if id(v) not in gone]
            bump_copper_epoch(pcb_data)
            n_s, n_v = len(removed), len(dropped)
        else:
            n_s, n_v = _strip_written_copper(output_file, removed, dropped,
                                             name_of)
            if (n_s, n_v) != (len(removed), len(dropped)):
                print(f"  WARNING: strict collapse (#1063): chose "
                      f"{len(removed)} segment(s) and {len(dropped)} via(s), "
                      f"found {n_s} and {n_v} in the written file")
        print(f"  Strict collapse (#1063, end of run): removed {n_s} "
              f"redundant segment(s)"
              + (f" and {n_v} via(s) they freed" if n_v else "")
              + f" on {_stats.get('nets', 0)} net(s)")
        return n_s, n_v
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run strict collapse skipped: {type(_e).__name__}: {_e})")
        return 0, 0


def _withdraw_own_copper(results_data, segments, vias):
    """What a sub-run on this run's own board took off, out of every list this
    run adds copper by: its results, and the copper outside any net's result (a
    stub's layer-swap via and connector, and what the run's plan lays that way:
    the supply pads' vias, the routes kept as far as they reach). Returns
    (segments, vias) it did not lay -- the given board's -- which the caller
    puts on the removal lists. Copper of this run must not go there: the plugin
    removes first and adds after, so a removal of a track not yet added does
    nothing and the track ships, a short where the sub-run has routed another
    net by then."""
    gone = {id(x) for x in list(segments) + list(vias)}
    ours = set()
    for r in results_data.get('results') or []:
        for key in ('new_segments', 'new_vias'):
            its = r.get(key) or []
            if any(id(x) in gone for x in its):
                ours |= gone & {id(x) for x in its}
                r[key] = [x for x in its if id(x) not in gone]
    for key in ('all_swap_segments', 'all_swap_vias'):
        its = results_data.get(key) or []
        ours |= gone & {id(x) for x in its}
        its[:] = [x for x in its if id(x) not in gone]      # (in place: the run holds these lists too)
    return ([s for s in segments if id(s) not in ours],
            [v for v in vias if id(v) not in ours])


def _merge_staged_oracle_copper(orc, results_data, pcb_data,
                                all_swap_segments, all_swap_vias,
                                entry_name, label):
    """GUI front: hand an in-run oracle's copper, routed on a STAGED board
    (the live board plus this run's change-set), back through the change-set.

    Shared by the plane finalize's oracle leg and the #666 cap-move re-weld.
    The staged file is a throwaway, so the copper goes back through the SAME
    channels the engine leg uses. Removals need GEOMETRY-key matching, not
    id(): the oracle PARSED the staged temp file, so its removed_segments /
    removed_vias are parse products whose id() can never equal a write-list
    object's -- an identity de-dup here is dead code by construction (found by
    two independent reviewers; the withdrawn copper then rode the remove
    channel, no-op'd against the not-yet-populated live board because the
    applier REMOVES FIRST and adds after, and shipped anyway). Three channels
    are handled, all by geometry key:
      1. removal names copper THIS run emitted (results' new_segments /
         new_vias AND the swap channels) -> drop it from the write-list;
      2. removal names pre-existing board copper -> ride segments_to_remove /
         vias_to_remove for the applier;
      3. EITHER WAY, mirror the removal into pcb_data so the passes after
         this one route against the same board the applier will produce (the
         CLI re-parses the oracle-edited file and gets this for free).
    The additions ride a results entry named `entry_name` and go into
    pcb_data too, so later passes price them as real obstacles."""
    _os9 = list(orc.get('new_segments') or [])
    _ov9 = list(orc.get('new_vias') or [])
    _ors9 = list(orc.get('removed_segments') or [])
    _orv9 = list(orc.get('removed_vias') or [])

    def _skey9(s):
        a = (round(s.start_x, 4), round(s.start_y, 4))
        b = (round(s.end_x, 4), round(s.end_y, 4))
        return (s.net_id, s.layer, min(a, b), max(a, b))

    def _vkey9(v):
        return (v.net_id, round(v.x, 4), round(v.y, 4))

    _rm_skeys9 = {_skey9(s) for s in _ors9}
    _rm_vkeys9 = {_vkey9(v) for v in _orv9}
    _matched_skeys9, _matched_vkeys9 = set(), set()
    if _rm_skeys9 or _rm_vkeys9:
        _lists9 = [(_r, 'new_segments', 'new_vias')
                   for _r in results_data.get('results', [])]
        for _r, _sk, _vk in _lists9:
            if _rm_skeys9 and _r.get(_sk):
                _keep = [s for s in _r[_sk] if _skey9(s) not in _rm_skeys9]
                if len(_keep) != len(_r[_sk]):
                    _matched_skeys9.update(
                        _skey9(s) for s in _r[_sk]
                        if _skey9(s) in _rm_skeys9)
                    _r[_sk] = _keep
            if _rm_vkeys9 and _r.get(_vk):
                _keep = [v for v in _r[_vk] if _vkey9(v) not in _rm_vkeys9]
                if len(_keep) != len(_r[_vk]):
                    _matched_vkeys9.update(
                        _vkey9(v) for v in _r[_vk]
                        if _vkey9(v) in _rm_vkeys9)
                    _r[_vk] = _keep
        # Swap channels are this-run copper too (the #284 withdrawn-copper
        # class): a removal naming a swap via/segment must not ship it either.
        if _rm_skeys9 and all_swap_segments:
            _matched_skeys9.update(
                _skey9(s) for s in all_swap_segments
                if _skey9(s) in _rm_skeys9)
            all_swap_segments[:] = [
                s for s in all_swap_segments if _skey9(s) not in _rm_skeys9]
        if _rm_vkeys9 and all_swap_vias:
            _matched_vkeys9.update(
                _vkey9(v) for v in all_swap_vias if _vkey9(v) in _rm_vkeys9)
            all_swap_vias[:] = [
                v for v in all_swap_vias if _vkey9(v) not in _rm_vkeys9]
        # Channel 3: mirror EVERY removal into pcb_data.
        pcb_data.segments[:] = [
            s for s in pcb_data.segments if _skey9(s) not in _rm_skeys9]
        pcb_data.vias[:] = [
            v for v in pcb_data.vias if _vkey9(v) not in _rm_vkeys9]
        bump_copper_epoch(pcb_data)
    # Channel 2: only removals NOT matched to this-run copper ride the remove
    # channels (the applier removes them from the live board before adding).
    _ride_s9 = [s for s in _ors9 if _skey9(s) not in _matched_skeys9]
    _ride_v9 = [v for v in _orv9 if _vkey9(v) not in _matched_vkeys9]
    if _ride_s9 or _ride_v9:
        results_data.setdefault('segments_to_remove', []).extend(_ride_s9)
        results_data.setdefault('vias_to_remove', []).extend(_ride_v9)
    if _os9 or _ov9:
        results_data.setdefault('results', []).append({
            'net_name': entry_name,
            'success': True,
            'new_segments': _os9, 'new_vias': _ov9})
        pcb_data.segments.extend(_os9)
        pcb_data.vias.extend(_ov9)
        bump_copper_epoch(pcb_data)
    print(f"  {label}: +{len(_os9)} seg(s) +{len(_ov9)} via(s), "
          f"-{len(_ors9)} seg(s) -{len(_orv9)} via(s) merged into results "
          f"({len(_ors9) - len(_ride_s9)} seg / "
          f"{len(_orv9) - len(_ride_v9)} via removal(s) "
          f"matched this run's own copper)")


def _late_soft_joint_bridge984(pcb_data, output_file, return_results,
                               results_data, write_model, scope_names, config):
    """Bridge the soft joints copper laid AFTER the run's cleanup left (#984).

    close_soft_joints lives in run_post_route_cleanup, which runs before the
    plane finalize; the finalize's own cleanup leg runs before its oracle
    leg, and is skipped outright when every zone net is already complete.
    The oracle legs (the finalize's, the #666 cap re-weld, the opt-in #678
    weld and #589 re-audit) then lay copper nothing bridges: smartknob_base
    shipped a GND plane tap 0.111 mm short of the trunk it joins. This runs
    the SAME pass over the nets those legs touched, on the board the run
    ships -- the written file on the CLI, the write model on the GUI -- and
    puts its connectors on that board's channel. Returns connectors added.
    """
    import copy as _copy
    from pcb_modification import close_soft_joints
    try:
        if return_results:
            rd = results_data if results_data is not None else {}
            segs_by_net, vias_by_net = write_model(rd)
            board = _copy.copy(pcb_data)
            board.segments = [s for _l in segs_by_net.values() for s in _l]
            board.vias = [v for _l in vias_by_net.values() for v in _l]
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk984
            board = _pk984(output_file)
        else:
            return 0
        names = set(scope_names)
        scope = {nid for nid, n in board.nets.items() if n.name in names}
        if not scope:
            return 0
        added = []
        n = close_soft_joints(added, board, scope, config)
        conns = [c for r in added for c in (r.get('new_segments') or [])]
        if not conns:
            return 0
        if return_results:
            rd.setdefault('results', []).extend(added)
            pcb_data.segments.extend(conns)
            bump_copper_epoch(pcb_data)
        else:
            from kicad_parser import board_uses_name_nets
            from kicad_writer import generate_segment_sexpr
            with open(output_file, 'r', encoding='utf-8') as _f:
                _c = _f.read()
            n2n = getattr(board, 'net_id_to_name', {}) or {}
            v10 = board_uses_name_nets(_c)
            sexprs = [generate_segment_sexpr(
                (s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer,
                s.net_id, n2n.get(s.net_id) if v10 else None) for s in conns]
            lp = _c.rfind(')')
            _c = _c[:lp] + '\n'.join(sexprs) + '\n' + _c[lp:]
            with open(output_file, 'w', encoding='utf-8') as _f:
                _f.write(_c)
        print(f"  Soft joints after the oracle (#984): {n} connector(s) on "
              f"{', '.join(sorted(names))}")
        return n
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (post-oracle soft-joint bridge skipped: "
              f"{type(_e).__name__}: {_e})")
        return 0


def _late_dangling_via_sweep1166(pcb_data, output_file, return_results,
                                 results_data, write_model, input_signature,
                                 scope_names, keep_input_copper):
    """#1166: remove the vias check_weird calls dangling (reached on one layer)
    or floating on the run's nets, with the dead branch each ends, from the
    board this run SHIPS -- after every pass that lays or removes copper,
    input copper included (StickHub VIN's via came from an earlier step).
    The removal and its gate are pcb_modification.sweep_dangling_via_branches.

    Same plumbing as _late_strict_collapse1063: the written file on the CLI,
    the write model on the GUI (pcb_data itself when the run laid nothing,
    the "nothing to route" return, where write_model is None). Input copper
    is told from the run's by VALUE (input_signature), and
    --keep-input-copper makes it read-only. Returns (segments, vias) removed.
    """
    import copy as _copy
    from collections import Counter
    from improvement_gate import copper_item_key
    from pcb_modification import sweep_dangling_via_branches
    try:
        rd = None
        if return_results:
            rd = results_data if results_data is not None else {}
            board = _copy.copy(pcb_data)
            if write_model is not None:
                segs_by_net, vias_by_net = write_model(rd)
                board.segments = [x for _l in segs_by_net.values() for x in _l]
                board.vias = [x for _l in vias_by_net.values() for x in _l]
            else:
                board.segments = list(pcb_data.segments)
                board.vias = list(pcb_data.vias)
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk1166
            board = _pk1166(output_file)
            # the run's net-filtered keep-outs, which the weld's keep-out
            # gate reads (#1784), and the class clearances its pours are
            # filled at; the GUI's copy of pcb_data carries both
            if getattr(pcb_data, '_net_keepouts', None):
                board._net_keepouts = list(pcb_data._net_keepouts)
            from plane_fill_model import board_net_clearances, set_board_net_clearances
            set_board_net_clearances(board, board_net_clearances(pcb_data))
        else:
            return 0, 0
        name_of = {nid: n.name for nid, n in board.nets.items()}
        left = {n: Counter(c) for n, c in (input_signature or {}).items()}
        owned, protected = set(), set()
        for item in list(board.segments) + list(board.vias):
            c = left.get(name_of.get(item.net_id))
            k = copper_item_key(item)
            if c and c[k] > 0:
                c[k] -= 1                   # input copper
                if keep_input_copper:
                    protected.add(id(item))
            else:
                owned.add(id(item))
        scope = {nid for nid, nm in name_of.items() if nm in set(scope_names)}
        _stats = {}
        removed, dropped = sweep_dangling_via_branches(
            board, scope, protected_ids=protected, stats=_stats)
        if not (removed or dropped):
            return 0, 0
        gone = {id(x) for x in removed + dropped}
        # #1372: a via that was the only thing joining two track ends is
        # removed with a connector track joining the ends; it is new copper.
        # A tee tail is cut at its body anchor, which replaces the
        # input segment with the shortened copy.
        welded = list(_stats.get('added') or [])
        trims = list(_stats.get('trim_added') or [])
        added = welded + trims
        if return_results:
            for r in rd.get('results') or []:
                for key in ('new_segments', 'new_vias'):
                    if r.get(key):
                        r[key] = [x for x in r[key] if id(x) not in gone]
            for key in ('all_swap_segments', 'all_swap_vias'):
                if rd.get(key):
                    rd[key] = [x for x in rd[key] if id(x) not in gone]
            rd.setdefault('segments_to_remove', []).extend(
                x for x in removed if id(x) not in owned)
            rd.setdefault('vias_to_remove', []).extend(
                x for x in dropped if id(x) not in owned)
            pcb_data.segments = [x for x in pcb_data.segments if id(x) not in gone]
            pcb_data.vias = [x for x in pcb_data.vias if id(x) not in gone]
            if welded:
                rd.setdefault('results', []).append({
                    'new_segments': welded, 'new_vias': [],
                    'cleanup': 'dangling_via_weld'})
            if trims:
                rd.setdefault('results', []).append({
                    'new_segments': trims, 'new_vias': [],
                    'cleanup': 'tee_tail_trim'})
            if added:
                pcb_data.segments.extend(added)
            bump_copper_epoch(pcb_data)
            n_s, n_v = len(removed), len(dropped)
        else:
            n_s, n_v = _strip_written_copper(output_file, removed, dropped,
                                             name_of)
            if (n_s, n_v) != (len(removed), len(dropped)):
                print(f"  WARNING: dangling-via sweep (#1166): chose "
                      f"{len(removed)} segment(s) and {len(dropped)} via(s), "
                      f"found {n_s} and {n_v} in the written file")
            if added:
                from kicad_parser import board_uses_name_nets
                from kicad_writer import generate_segment_sexpr
                with open(output_file, 'r', encoding='utf-8') as _f:
                    _content = _f.read()
                _v10 = board_uses_name_nets(_content)
                _sx = [generate_segment_sexpr(
                    (w.start_x, w.start_y), (w.end_x, w.end_y), w.width, w.layer,
                    w.net_id, name_of.get(w.net_id) if _v10 else None)
                    for w in added]
                _lp = _content.rfind(')')
                _content = _content[:_lp] + '\n'.join(_sx) + '\n' + _content[_lp:]
                with open(output_file, 'w', encoding='utf-8') as _f:
                    _f.write(_content)
        _tails = _stats.get('tails', 0)
        # A trimmed segment is stripped and its shortened copy written, so
        # it is in n_s; it was shortened, not removed.
        n_cut = max(n_s - len(trims), 0)
        print(f"  Dangling vias (#1166, end of run): removed {n_v} "
              f"via(s) joining fewer than two layers and {n_cut} "
              f"segment(s) of the branches they ended, on "
              f"{_stats.get('nets', 0)} net(s)"
              + (f" ({_tails} of the segments were dead tails on finished "
                 f"nets, #1372)" if _tails else "")
              + (f"; welded {len(welded)} pair(s) of track ends that met "
                 f"inside a removed via's barrel (#1372)" if welded else "")
              + (f"; trimmed {len(trims)} tee tail(s) back to their body "
                 f"anchor" if trims else ""))
        return n_s, n_v
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run dangling-via sweep skipped: "
              f"{type(_e).__name__}: {_e})")
        return 0, 0


def _late_stacked_dedup162(pcb_data, output_file, return_results, results_data,
                           write_model, input_signature, scope_names,
                           keep_input_copper):
    """#162: remove exact same-net duplicate segments from the board this run
    SHIPS, after every pass that lays copper.

    KiCad never flags a same-net stack, and nothing else removes one: the
    strict collapse skips zoned nets, the write-list via dedup is vias-only,
    and the stacked-copper census (summary['stacked_copper']) reads the board
    before the plane finalize, whose pad repair lays them -- two pads tapped
    into one reused via share the run into it, and each tap laid its own copy
    (One-Air-Max's route step: 38 groups on GND/PGND B.Cu, 54 surplus copies,
    shipped and re-shipped by every later step; most are a 0.127 mm tap copy
    under the 0.3 mm power-width track). A duplicate carries no copper its
    keeper does not: same net, layer and span (check_weird's ~1 um quantum),
    the keeper the widest copy. So the removal changes no connectivity and no
    clearance. The same holds for a segment lying wholly on a LONGER
    same-net track of its layer, no wider, whose ends are the track's own
    ends or meet no other track end and no via: a reroute that lands on a
    tie or tap it already has lays one (a pad-to-mid-track copy along the
    track, its far end loose).

    Same plumbing and scope as _late_strict_collapse1063 (the written file on
    the CLI, the write model on the GUI; the run's nets plus every net whose
    copper it changed). The file strip matches width too, so it takes the copy
    meant to go. A group with an immutable (locked / sense-held) member is
    left alone, and --keep-input-copper makes input copper read-only. Returns
    the number of segments removed.
    """
    import copy as _copy
    from collections import Counter, defaultdict
    from improvement_gate import copper_signature, copper_item_key
    from kicad_parser import is_immutable_copper
    try:
        rd = None
        if return_results:
            rd = results_data if results_data is not None else {}
            board = _copy.copy(pcb_data)
            if write_model is not None:
                segs_by_net, _vb = write_model(rd)
                board.segments = [x for _l in segs_by_net.values() for x in _l]
                board.vias = [x for _l in _vb.values() for x in _l]
            else:
                # the "nothing to route" return (#1499): the board as it stands
                board.segments = list(pcb_data.segments)
                board.vias = list(pcb_data.vias)
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk162
            board = _pk162(output_file)
        else:
            return 0
        name_of = {nid: n.name for nid, n in board.nets.items()}
        final_sig = copper_signature(board.segments, board.vias, name_of.get)
        changed = {n for n in set(final_sig) | set(input_signature or {})
                   if final_sig.get(n) != (input_signature or {}).get(n)}
        names = set(scope_names) | changed
        left = {n: Counter(c) for n, c in (input_signature or {}).items()}
        is_input = set()
        for s in board.segments:
            c = left.get(name_of.get(s.net_id))
            k = copper_item_key(s)
            if c and c[k] > 0:
                c[k] -= 1
                is_input.add(id(s))
        groups = defaultdict(list)
        for s in board.segments:
            if not s.net_id or getattr(s, 'graphic', False) \
                    or name_of.get(s.net_id) not in names:
                continue
            a = (round(s.start_x, 3), round(s.start_y, 3))
            b = (round(s.end_x, 3), round(s.end_y, 3))
            groups[(s.net_id, s.layer, min(a, b), max(a, b))].append(s)
        removed, nets = [], set()
        for (nid, _l, _a, _b), members in groups.items():
            # Nothing immutable: the file strip matches a block by span,
            # layer, net and width -- never lock -- so it could take a locked
            # block for an unlocked copy of the same width.
            if len(members) < 2 \
                    or any(is_immutable_copper(s) for s in members):
                continue
            keeper = max(members, key=lambda s: (round(s.width, 4),
                                                 id(s) in is_input))
            for s in members:
                # (a chord of an arc never leaves by itself)
                if s is keeper or s.arc or (keep_input_copper and id(s) in is_input):
                    continue
                removed.append(s)
                nets.add(nid)
        # A segment lying wholly ON a longer same-net segment of the same
        # layer, at most as wide, is a stack too when nothing else meets it
        # off the host's own ends: it carries no copper the host does not.
        # (A reroute that lands on a tie or tap it already has lays one: a
        # pad-to-mid-track copy along the track, its far end dangling.)
        import math
        from geometry_utils import point_to_segment_distance as _p2s162
        tol = 1e-3
        done = {id(x) for x in removed}
        by_nl = defaultdict(list)
        ends = Counter()
        for s in board.segments:
            if not s.net_id or getattr(s, 'graphic', False) \
                    or name_of.get(s.net_id) not in names:
                continue
            by_nl[(s.net_id, s.layer)].append(s)
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                ends[(s.net_id, s.layer, round(x, 3), round(y, 3))] += 1
        via_at = {(v.net_id, round(v.x, 3), round(v.y, 3)) for v in board.vias}

        def _length(s):
            return math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)

        def _contained(s, h):
            """Both ends of S on H's centre line, inside H's box first."""
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                if not (min(h.start_x, h.end_x) - tol <= x <= max(h.start_x, h.end_x) + tol
                        and min(h.start_y, h.end_y) - tol <= y <= max(h.start_y, h.end_y) + tol):
                    return False
                if _p2s162(x, y, h.start_x, h.start_y, h.end_x, h.end_y) > tol:
                    return False
            return True

        def _free(nid, layer, h, x, y):
            """An end of the copy that adds no contact: on an end of the
            host H, or met by no other track end and no via."""
            if any(math.hypot(x - a, y - b) <= tol
                   for a, b in ((h.start_x, h.start_y), (h.end_x, h.end_y))):
                return True
            k = (round(x, 3), round(y, 3))
            return ends[(nid, layer) + k] == 1 and (nid,) + k not in via_at

        for (nid, layer), segs in by_nl.items():
            for s in segs:
                if id(s) in done or is_immutable_copper(s) or s.arc \
                        or (keep_input_copper and id(s) in is_input):
                    continue
                ln = _length(s)
                for h in segs:
                    if h is s or id(h) in done or h.width + 1e-6 < s.width \
                            or _length(h) <= ln + 1e-6 or not _contained(s, h):
                        continue
                    if _free(nid, layer, h, s.start_x, s.start_y) \
                            and _free(nid, layer, h, s.end_x, s.end_y):
                        removed.append(s)
                        done.add(id(s))
                        nets.add(nid)
                        break
        if not removed:
            return 0
        if return_results:
            gone = {id(x) for x in removed}
            for r in rd.get('results') or []:
                if r.get('new_segments'):
                    r['new_segments'] = [x for x in r['new_segments']
                                         if id(x) not in gone]
            if rd.get('all_swap_segments'):
                rd['all_swap_segments'] = [x for x in rd['all_swap_segments']
                                           if id(x) not in gone]
            rd.setdefault('segments_to_remove', []).extend(
                x for x in removed if id(x) in is_input)
            pcb_data.segments = [x for x in pcb_data.segments
                                 if id(x) not in gone]
            bump_copper_epoch(pcb_data)
            n_s = len(removed)
        else:
            n_s, _nv = _strip_written_copper(output_file, removed, [], name_of,
                                             match_width=True)
            if n_s != len(removed):
                print(f"  WARNING: stacked-copper dedup (#162): chose "
                      f"{len(removed)} segment(s), found {n_s} in the written "
                      f"file")
        print(f"  Stacked copper (#162, end of run): removed {n_s} duplicate "
              f"segment(s) on {len(nets)} net(s)")
        return n_s
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run stacked-copper dedup skipped: "
              f"{type(_e).__name__}: {_e})")
        return 0


def _ship_pieces(pcb_data, output_file, rd, pairs, name_of, cleanup, what):
    """Ship ``pairs`` ([(track, the pieces it becomes)]) of an end-of-run
    pass: in the written file on the CLI (``rd`` None), in the write model
    ``rd`` on the GUI. ``cleanup`` names the pass on the GUI's record,
    ``what`` on the console. A chord of an arc is no track of the board: it
    cannot leave alone, and pieces laid for it would lie over the arc, so it
    is left out. Returns the pairs shipped."""
    pairs = [(h, ps) for h, ps in pairs if not getattr(h, 'arc', 0)]
    if not pairs:
        return []
    if rd is not None:
        pieces = {id(h): ps for h, ps in pairs}

        def _swap(lst):
            return [p for x in lst for p in pieces.get(id(x), [x])]
        owned = set()
        for r in rd.get('results') or []:
            if r.get('new_segments'):
                owned.update(id(x) for x in r['new_segments']
                             if id(x) in pieces)
                r['new_segments'] = _swap(r['new_segments'])
        if rd.get('all_swap_segments'):
            owned.update(id(x) for x in rd['all_swap_segments']
                         if id(x) in pieces)
            rd['all_swap_segments'] = _swap(rd['all_swap_segments'])
        # A split INPUT track leaves through the removal channel and its
        # pieces arrive as this run's copper.
        inputs = [h for h, _ps in pairs if id(h) not in owned]
        if inputs:
            rd.setdefault('segments_to_remove', []).extend(inputs)
            rd.setdefault('results', []).append({
                'new_segments': [p for h in inputs for p in pieces[id(h)]],
                'new_vias': [], 'cleanup': cleanup})
        pcb_data.segments = _swap(pcb_data.segments)
        bump_copper_epoch(pcb_data)
        return pairs
    else:
        from kicad_parser import board_uses_name_nets
        from kicad_writer import generate_segment_sexpr, write_with
        unmatched = []
        _strip_written_copper(output_file, [h for h, _ps in pairs], [],
                              name_of, match_width=True,
                              unmatched_out=unmatched)
        # Only a host whose block left the file gets its pieces.
        missed = {id(h) for h in unmatched}
        with open(output_file, 'r', encoding='utf-8') as _f:
            content = _f.read()
        v10 = board_uses_name_nets(content)
        sexprs = [generate_segment_sexpr(
            (p.start_x, p.start_y), (p.end_x, p.end_y), p.width, p.layer,
            p.net_id, name_of.get(p.net_id) if v10 else None,
            mask_exposed=p.mask_exposed, mask_margin=p.mask_margin)
            for h, ps in pairs if id(h) not in missed for p in ps]
        if sexprs:
            write_with(output_file, content, '\n'.join(sexprs) + '\n')
        if missed:
            print(f"  WARNING: {what}: chose "
                  f"{len(pairs)} track(s), found {len(pairs) - len(missed)} "
                  f"in the written file")
        return [(h, ps) for h, ps in pairs if id(h) not in missed]


def _ship_added(pcb_data, output_file, rd, segments, vias, cleanup):
    """New copper of an end-of-run pass: into the written file on the CLI (``rd`` None), as a result of the run on the GUI"""
    if not segments and not vias:
        return
    if rd is not None:
        rd.setdefault('results', []).append({'new_segments': list(segments), 'new_vias': list(vias), 'cleanup': cleanup})
        pcb_data.segments = list(pcb_data.segments) + list(segments)
        pcb_data.vias = list(pcb_data.vias) + list(vias)
        bump_copper_epoch(pcb_data)
    else:
        from kicad_writer import add_tracks_and_vias_to_pcb
        add_tracks_and_vias_to_pcb(
            output_file, output_file,
            [{'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y), 'width': s.width, 'layer': s.layer, 'net_id': s.net_id} for s in segments],
            [{'x': v.x, 'y': v.y, 'size': v.size, 'drill': v.drill, 'layers': v.layers, 'net_id': v.net_id, 'via_type': v.via_type} for v in vias])


def _ship_widths(pcb_data, output_file, rd, pairs, name_of, cleanup, what):
    """_ship_pieces for a pass that changes widths. A track that takes ONE
    width whole keeps its place on the board and gets that width there (the
    file's width token; on the GUI ``rd['track_widths']``, {uuid: mm}, which the
    dialog sets on the live items), so its uuid and with it its group, its arc
    and its solder-mask opening stay. Only a track cut into pieces is replaced.
    An arc or a track with exposed copper that cannot be named by its uuid is
    left as it is. Returns the pairs shipped."""
    from collections import Counter

    def _ends(s):
        return s.start_x, s.start_y, s.end_x, s.end_y
    # (one piece that is not the whole track: the others went)
    whole = [(h, ps) for h, ps in pairs
             if len(ps) == 1 and h.uuid and _ends(ps[0]) == _ends(h)]
    # (the chords of an arc share its uuid: one item, one width)
    items = Counter(u for u, _a in {(h.uuid, getattr(h, 'arc', 0) or id(h))
                                    for h, _ps in whole})
    widths = {h.uuid: ps[0].width for h, ps in whole if items[h.uuid] == 1}
    if rd is not None:
        done = set(widths)
        rd.setdefault('track_widths', {}).update(widths)
        for h, ps in whole:
            if h.uuid in done:
                h.width = ps[0].width
        bump_copper_epoch(pcb_data)
    else:
        from kicad_writer import set_track_widths, write_with
        with open(output_file, 'r', encoding='utf-8') as _f:
            content = _f.read()
        content, done = set_track_widths(content, widths)
        if done:
            write_with(output_file, content)
    shipped = [(h, ps) for h, ps in whole if h.uuid in done]
    kept = {id(h) for h, _ps in shipped}
    rest = [(h, ps) for h, ps in pairs if id(h) not in kept]
    fixed = [h for h, _ps in rest if getattr(h, 'arc', 0) or h.mask_exposed]
    if fixed:
        print(f"  WARNING: {what}: {len(fixed)} piece(s) of arcs and tracks "
              f"with exposed copper have no uuid of their own to name them by; "
              f"left as drawn")
    return shipped + _ship_pieces(
        pcb_data, output_file, rd,
        [(h, ps) for h, ps in rest if not h.mask_exposed], name_of, cleanup,
        what)


def _late_kicad_dangling_split1217(pcb_data, output_file, return_results,
                                   results_data, write_model, input_signature,
                                   scope_names, keep_input_copper):
    """Clear the joints KiCad's DRC reports as track_dangling (#1217) on the
    board this run SHIPS, by splitting the track each one lands on at the
    joint (pcb_modification.split_kicad_dangling_hosts). Copper is unchanged:
    the pieces cover the host's own capsule.

    Such a joint is the one check_weird calls ``kicad-dangling``: a short
    track with its T end on another track's centreline and its other end
    within that track's copper. KiCad credits the host to the far end only,
    so the T end reads as dangling -- check_complete's weird_copper gate
    fails on it -- although the short track is the joint and no removal
    pass may take it. More than one pass lays the shape: a re-placed
    esp_prog's +3.3V got it from the octolinear smoother (a staircase
    leaving the trunk at a T became a 0.25 mm diagonal plus a vertical
    stopping 11.6 um outside the trunk's copper), and routed taps welded in
    through a short T stub (#1291). So it runs on the shipped board after
    every pass that lays copper, TWICE: before the strict collapse, which then
    grades each piece (a host's stretch past its joint can be superseded
    copper no whole-segment removal could take), and after the collapse, the
    via sweep and the dedup, since KiCad's count reads the ENDPOINTS of the
    tracks around a joint and any of those removals can take one.

    Same plumbing and scope as _late_strict_collapse1063: the written file on
    the CLI, the write model on the GUI; the run's nets. Input copper is told
    from the run's by VALUE (input_signature) and --keep-input-copper makes it
    read-only; locked and sense-held copper is never split. Returns the number
    of tracks split.
    """
    import copy as _copy
    from collections import Counter
    from improvement_gate import copper_item_key
    from pcb_modification import split_kicad_dangling_hosts
    try:
        rd = None
        if return_results:
            rd = results_data if results_data is not None else {}
            board = _copy.copy(pcb_data)
            if write_model is not None:
                segs_by_net, vias_by_net = write_model(rd)
                board.segments = [x for _l in segs_by_net.values() for x in _l]
                board.vias = [x for _l in vias_by_net.values() for x in _l]
            else:
                board.segments = list(pcb_data.segments)
                board.vias = list(pcb_data.vias)
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk1217
            board = _pk1217(output_file)
        else:
            return 0
        name_of = {nid: n.name for nid, n in board.nets.items()}
        readonly = set()
        if keep_input_copper:
            left = {n: Counter(c) for n, c in (input_signature or {}).items()}
            for s in board.segments:
                c = left.get(name_of.get(s.net_id))
                k = copper_item_key(s)
                if c and c[k] > 0:
                    c[k] -= 1
                    readonly.add(id(s))
        scope = {nid for nid, nm in name_of.items() if nm in set(scope_names)}
        if not scope:
            return 0
        _stats = {}
        pairs = split_kicad_dangling_hosts(board, scope, readonly_ids=readonly,
                                           stats=_stats)
        if not pairs:
            return 0
        n = len(_ship_pieces(
            pcb_data, output_file, rd, pairs, name_of, 'kicad_dangling_split',
            'KiCad-dangling split (#1217)'))
        print(f"  KiCad-dangling joints (#1217, end of run): split {n} "
              f"track(s) at the joint landing on them, on "
              f"{_stats.get('nets', 0)} net(s); copper unchanged"
              + (f" ({_stats['left']} joint(s) no split clears)"
                 if _stats.get('left') else ""))
        return n
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run KiCad-dangling split skipped: "
              f"{type(_e).__name__}: {_e})")
        return 0


def _late_clean_angles(pcb_data, output_file, return_results, results_data,
                       write_model, input_signature, scope_names, config):
    """Every track the run laid, or cut, at no multiple of 45 degrees gets a
    way at 0, 45 and 90 degrees between its two ends, on the board this run
    SHIPS (clean_angles.turn_odd_tracks). The passes after the search move an
    end or a corner by some microns, off a graze or onto the via that stays,
    and each turned the whole leg with it: this runs after the last of them.
    A track the board came with (told from the run's by VALUE) stays as it
    was drawn, and so does locked or held copper.

    What it was given is told, so that a pass that feeds it is seen: a hair
    is a track with an end moved by less than a grid step, a line one that was
    drawn from point to point. Same plumbing as _late_kicad_dangling_split1217.
    Returns the summary's `clean_angles`, or None where there was none:
    {'given', 'hairs', 'lines': tracks, 'longest_mm', 'furthest_aside_mm',
    'corners': {corners: ways}, 'left': [the tracks no way was found for],
    'shorts': those of them that lie on another net's copper, their row saying
    'on' what: not turned, whatever drew it, and named loudly}."""
    import copy as _copy
    import math
    from collections import Counter
    from dataclasses import replace
    from clean_angles import aside, contacts, is_clean, turn_odd_tracks
    from improvement_gate import copper_item_key
    try:
        step, rd = config.grid_step, None
        if return_results:
            rd = results_data if results_data is not None else {}
            segs = pcb_data.segments
            vias = pcb_data.vias
            if write_model is not None:
                segs_by_net, vias_by_net = write_model(rd)
                segs = [x for _l in segs_by_net.values() for x in _l]
                vias = [x for _l in vias_by_net.values() for x in _l]
            name_of = {nid: n.name for nid, n in pcb_data.nets.items()}
        elif output_file and os.path.isfile(output_file):
            # (the file is read as a board only where it has such a track the
            # input had not: its lines are measured first)
            given = Counter(k[2:4] for c in (input_signature or {}).values()
                            for k in c.elements() if k[0] == 's')
            with open(output_file, 'r', encoding='utf-8') as _f:
                found = re.findall(r'\(segment\s+\(start\s+(\S+)\s+([^\s)]+)\)\s+'
                                   r'\(end\s+(\S+)\s+([^\s)]+)\)', _f.read())
            fresh = False
            for row in found:
                x1, y1, x2, y2 = map(float, row)
                if not is_clean(x1, y1, x2, y2, step):
                    a, b = (round(x1, 4), round(y1, 4)), (round(x2, 4), round(y2, 4))
                    given[min(a, b), max(a, b)] -= 1
                    fresh = fresh or given[min(a, b), max(a, b)] < 0
            if not fresh:
                return None
            from kicad_parser import parse_kicad_pcb
            written = parse_kicad_pcb(output_file)
            segs, vias = written.segments, written.vias
            name_of = {nid: n.name for nid, n in written.nets.items()}
        else:
            return None
        # (judged by the run's rules, so in the run's net ids: a written
        # board may number its nets apart)
        ids = {n.name: nid for nid, n in pcb_data.nets.items()}
        own = {id(s): replace(s, net_id=ids.get(name_of.get(s.net_id), 0)) for s in segs}
        ship = {id(m): s for s in segs for m in (own[id(s)],)}
        board = _copy.copy(pcb_data)
        board.segments = list(own.values())
        board.vias = [replace(v, net_id=ids.get(name_of.get(v.net_id), 0)) for v in vias]
        board._foreign_seg_arr_cache = board._foreign_via_arr_cache = None
        left = {n: Counter(c) for n, c in (input_signature or {}).items()}
        readonly = set()
        for s in segs:
            c, k = left.get(name_of.get(s.net_id)), copper_item_key(s)
            if c and c[k] > 0:
                c[k] -= 1
                readonly.add(id(own[id(s)]))
        turned, kept = turn_odd_tracks(
            board, config, {ids[n] for n in scope_names if n in ids}, step,
            skip=lambda s: id(s) in readonly)
        if not turned and not kept:
            return None
        pairs = [(ship[id(h)], [replace(p, net_id=ship[id(h)].net_id) for p in ps])
                 for h, ps in turned]
        n = len(_ship_pieces(pcb_data, output_file, rd, pairs, name_of,
                             'clean_angles', 'Clean angles'))
        given = [(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y),
                  aside(s.start_x, s.start_y, s.end_x, s.end_y))
                 for s in [h for h, _ps in turned] + kept]
        hairs = sum(a < step for _l, a in given)
        on = [contacts(board, s) for s in kept]
        rec = {'given': len(given), 'hairs': hairs, 'lines': len(given) - hairs,
               'longest_mm': round(max(l for l, _a in given), 2),
               'furthest_aside_mm': round(max(a for _l, a in given), 3),
               'corners': dict(sorted(Counter(len(ps) - 1 for _h, ps in turned).items())),
               'left': [{'net': pcb_data.nets[s.net_id].name, 'layer': s.layer,
                         'from': [round(s.start_x, 3), round(s.start_y, 3)],
                         'to': [round(s.end_x, 3), round(s.end_y, 3)],
                         **({'on': o} if o else {})}
                        for s, o in zip(kept, on)],
               'shorts': sum(map(bool, on))}
        print(f"  Clean angles (end of run): {n} of {len(given)} track(s) at no "
              f"multiple of 45 degrees given a way at 0, 45 and 90 ({hairs} "
              f"with an end moved by less than a grid step, {len(given) - hairs} "
              f"drawn from point to point; up to {rec['longest_mm']:g} mm long, "
              f"{rec['furthest_aside_mm']:g} aside)"
              + (f"; {len(kept)} LEFT, no such way found: " + ', '.join(
                  f"{r['net']} on {r['layer']} {tuple(r['from'])} to {tuple(r['to'])}"
                  for r in rec['left'][:4]) if kept else ""))
        for s, r in zip(kept, rec['left']):
            if 'on' in r:
                print(f"  {RED}SHORT: the {s.width:g} mm track of {r['net']} on {r['layer']} "
                      f"from {tuple(r['from'])} to {tuple(r['to'])} lies on {', '.join(r['on'])}: "
                      f"left as it was drawn{RESET}")
        return rec
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run clean angles skipped: {type(_e).__name__}: {_e})")
        return None


def _leaves_the_end_to_a_later_step(defer_audits, return_results, input_file):
    """Whether a later step of this step's chain does what is done once, at the
    end: a route step told so by --defer-audits, which needs a project beside
    the board to carry what it owes, or a step of the autorouter, which marks
    each it starts (autoroute._child_env, KICAD_CHAIN_STEP). The two say the
    same thing."""
    from protected_nets import pro_path_for_board
    return env_knobs.CHAIN_STEP or bool(defer_audits) and (
        return_results or bool(input_file and os.path.isfile(pro_path_for_board(input_file))))


def _who_takes_the_last_look(smoothing, config, defer_audits, return_results, input_file):
    """'this run', 'a later step' of its chain, or None: nobody, where the
    tracks are not straightened at all (cleanup_pipeline.smoothing_on)."""
    from cleanup_pipeline import smoothing_on
    if not smoothing_on(smoothing, config):
        return None
    return 'a later step' if _leaves_the_end_to_a_later_step(defer_audits, return_results, input_file) else 'this run'


def _late_last_look(pcb_data, output_file, return_results, results_data,
                    write_model, input_signature, scope_names, config,
                    input_file):
    """THE LAST LOOK at the tracks this run laid (pull_straight.pull), on the
    board it ships: no net is laid after them, so the stairs round a fine-pitch
    part go as well, and each track ends in the middle of its pad or via. A pad
    that still waits for its copper keeps the room round it, and a net that a
    descent closed is held to the clearance it was closed at (clears_in_place).
    The autorouter does this once, as a step of its own, for the whole board; a
    route step run by hand had nobody to do it. The input's own copper (told by VALUE) stays
    as it was drawn, what earlier steps laid among it (`autoroute.py --finish
    --given` tells theirs from the user's), and so do the nets this run matched
    in length. Same plumbing as _late_clean_angles. Returns the summary's
    `last_look`, or None where nothing was moved."""
    import copy as _copy
    from collections import Counter
    from dataclasses import replace
    from cleanup_pipeline import _smooth_skip_net_ids
    from fab_tiers import closed_nearer
    from improvement_gate import copper_item_key
    from pcb_modification import length_graded_net_ids
    from pull_straight import pull
    try:
        board0 = _late_board1798(pcb_data, output_file, return_results,
                                 results_data, write_model)
        if board0 is None:
            return None
        rd = (results_data if results_data is not None else {}) if return_results else None
        # (judged by the run's rules, so in the run's net ids)
        name_of = {nid: n.name for nid, n in board0.nets.items()}
        ids = {n.name: nid for nid, n in pcb_data.nets.items()}
        board = _copy.copy(pcb_data)
        board.segments = [replace(s, net_id=ids.get(name_of.get(s.net_id), 0)) for s in board0.segments]
        board.vias = [replace(v, net_id=ids.get(name_of.get(v.net_id), 0)) for v in board0.vias]
        for k in [k for k in vars(board) if k.startswith('_foreign_')]:
            delattr(board, k)
        back = {id(s): t for s, t in zip(board.segments, board0.segments)}
        left = {n: Counter(c) for n, c in (input_signature or {}).items()}
        still = length_graded_net_ids(pcb_data, config) | set(_smooth_skip_net_ids(pcb_data))
        own = []
        for s in board.segments:
            name = pcb_data.nets[s.net_id].name if s.net_id in pcb_data.nets else ''
            c, k = left.get(name), copper_item_key(s)
            if c and c[k] > 0:
                c[k] -= 1
            elif (name in scope_names and s.net_id not in still and not s.graphic
                  and not getattr(s, 'arc', 0) and not s.held_by and not s.locked):
                own.append(s)
        if not own:
            return None
        # (via_hole_clearance: set where the run leaves the project's rules as
        # they are, and is graded at them)
        config = _copy.copy(config)
        config.closed_nearer = closed_nearer()
        config.plated_hole_clearance = getattr(config, 'via_hole_clearance', 0.0) or 0.0
        gone, new, said = pull(board, input_file or getattr(pcb_data, 'source_path', '') or '',
                               own=own, config=config)
        if not gone and not new:
            return None
        # (the tracks that come take the place of one of their net that goes)
        by_net = {}
        for s in new:
            by_net.setdefault(s.net_id, []).append(s)
        pairs = [(s, by_net.pop(s.net_id, [])) for s in gone]
        for net_id, its in by_net.items():
            host = next(s for s in own if s.net_id == net_id and all(s is not g for g in gone))
            pairs.append((host, [host, *its]))
        _ship_pieces(pcb_data, output_file, rd,
                     [(back[id(h)], [replace(p, net_id=back[id(h)].net_id) for p in ps])
                      for h, ps in pairs], name_of, 'last_look', 'Last look')
        rec = {'corners': said['corners'], 'ends': said['ends'], 'saved_mm': said['saved_mm'], 'odd_left': said['odd_left'], 'off_pins': said['off_pins'],
               'short_side': said['short_side'],
               'nets': len({s.net_id for s in [*gone, *new]})}
        print(f"  Last look (end of run): {rec['nets']} net(s), corners {rec['corners'][0]} -> {rec['corners'][1]}, "
              f"{rec['ends']} end(s) taken to the middle of their pad or via, {abs(rec['saved_mm']):g} mm "
              f"{'less' if rec['saved_mm'] >= 0 else 'more'} track"
              + (f", {rec['off_pins'][0]} line(s) moved off soldered pins" if rec['off_pins'][0] else '')
              + (f", {rec['short_side'][0]} track(s) led out over the end of their pin" if rec['short_side'][0] else '')
              + (f"; {rec['odd_left']} track(s) left at an odd angle, no clear way at 0, 45 and 90" if rec['odd_left'] else ''))
        return rec
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run last look skipped: {type(_e).__name__}: {_e})")
        return None


def _rail_strap(output_file, input_file, names):
    """pour_cost.narrowest_strap of the written board over the poured nets
    ``names``: its row, None when no piece of pour with loads of its own hangs
    by a track, or {'skipped': why} with no written board or no KiCad to pour
    it with."""
    if not (output_file and os.path.isfile(output_file)):
        return {'skipped': 'no written board'}
    try:
        from kicad_exact_fill import refill_islands_ex
        from kicad_parser import parse_kicad_pcb
        from pour_cost import narrowest_strap
        board = parse_kicad_pcb(output_file)
        poured = {board.nets[z.net_id].name for z in board.zones or ()
                  if z.net_id in board.nets} & set(names)
        if not poured:
            return None
        fill, why = refill_islands_ex(output_file, project_from=input_file)
        if fill is None:
            return {'skipped': str(getattr(why, 'reason', why))}
        row = narrowest_strap(board, fill, poured)
        if row:
            print(f"  Pour pieces with loads of their own: {row['pieces']}; the "
                  f"narrowest hold: {row['net']}, {row['loads']} loads on "
                  f"{row['area_mm2']:g} mm2 by "
                  + (f"a {row['width_mm']:g} mm track" if row['width_mm']
                     else 'no track'))
        return row
    except Exception as _e:                                     # noqa: BLE001
        return {'skipped': f'{type(_e).__name__}: {_e}'}


def _late_area_edge_split1843(pcb_data, output_file, return_results,
                              results_data, write_model, input_signature,
                              scope_names, config):
    """#1843: split the run's tracks where they leave a tightened rule area's
    split zone, on the board this run SHIPS, after every pass that lays or
    joins copper. KiCad binds a track whose copper touches the area along its
    WHOLE length; the piece outside the zone is then an item of its own that
    the area does not bind, which is the copper the router routed. Copper is
    unchanged (the pieces cover the track's capsule, meeting at one point).

    Same plumbing as _late_kicad_dangling_split1217 (the written file on the
    CLI, the write model on the GUI; the run's nets). Input copper -- told
    from the run's by VALUE -- stays whole (KiCad grades it as the board drew
    it, and the router held it so), and so does locked or sense-held copper.
    A piece inside an area whose track_width rule sets a minimum above its
    width is drawn at that minimum (`area_clearance.raised_run_copper`).
    Returns the number of tracks split or widened; 0 without such an area."""
    import copy as _copy
    from collections import Counter
    from improvement_gate import copper_item_key
    from kicad_parser import is_immutable_copper
    from area_clearance import split_run_copper
    area = getattr(config, 'area_clearance', None)
    if area is None or not area.split_zones():
        return 0
    try:
        rd = None
        if return_results:
            rd = results_data if results_data is not None else {}
            board = _copy.copy(pcb_data)
            if write_model is not None:
                segs_by_net, vias_by_net = write_model(rd)
                board.segments = [x for _l in segs_by_net.values() for x in _l]
                board.vias = [x for _l in vias_by_net.values() for x in _l]
            else:
                board.segments = list(pcb_data.segments)
                board.vias = list(pcb_data.vias)
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk1843
            board = _pk1843(output_file)
        else:
            return 0
        name_of = {nid: n.name for nid, n in board.nets.items()}
        left = {n: Counter(c) for n, c in (input_signature or {}).items()}
        readonly = set()
        for s in board.segments:
            c = left.get(name_of.get(s.net_id))
            k = copper_item_key(s)
            if c and c[k] > 0:
                c[k] -= 1
                readonly.add(id(s))
        names = set(scope_names)
        _run1843 = [s for s in board.segments if name_of.get(s.net_id) in names]
        pairs = split_run_copper(
            area, _run1843,
            skip=lambda s: id(s) in readonly or is_immutable_copper(s))
        # ...and each piece a rule's track_width minimum binds drawn at it,
        # for the copper laid after the last per-route width pass, where it
        # keeps its clearance that wide on the board it ships (graded in the
        # net ids `config` reads: the board's own where they are the same)
        from area_clearance import raised_run_copper
        _ids1843 = {n.name: nid for nid, n in pcb_data.nets.items()}
        _same1843 = all(_ids1843.get(_nm) == _nid for _nid, _nm in name_of.items() if _nm)
        if not _same1843:
            print("  WARNING: rule-area track_width (#1843): the written board numbers "
                  "its nets apart from the run; its widened tracks are not graded "
                  "for clearance")
        _kept1843 = []
        pairs = raised_run_copper(
            area, config, [s for s in _run1843 if id(s) not in readonly], pairs,
            net_id_of=lambda s: _ids1843.get(name_of.get(s.net_id)),
            board=board if _same1843 else None, kept=_kept1843)
        if _kept1843:
            from area_clearance import shortfall_line
            print(f"  {shortfall_line(len(_kept1843))} (end of run)")
        if not pairs:
            return 0
        if return_results:
            pieces = {id(h): ps for h, ps in pairs}

            def _swap(lst):
                return [p for x in lst for p in pieces.get(id(x), [x])]
            for r in rd.get('results') or []:
                if r.get('new_segments'):
                    r['new_segments'] = _swap(r['new_segments'])
            if rd.get('all_swap_segments'):
                rd['all_swap_segments'] = _swap(rd['all_swap_segments'])
            pcb_data.segments = _swap(pcb_data.segments)
            bump_copper_epoch(pcb_data)
            n = len(pairs)
        else:
            from kicad_parser import board_uses_name_nets
            from kicad_writer import generate_segment_sexpr, write_with
            unmatched = []
            _strip_written_copper(output_file, [h for h, _ps in pairs], [],
                                  name_of, match_width=True,
                                  unmatched_out=unmatched)
            missed = {id(h) for h in unmatched}
            with open(output_file, 'r', encoding='utf-8') as _f:
                content = _f.read()
            v10 = board_uses_name_nets(content)
            sexprs = [generate_segment_sexpr(
                (p.start_x, p.start_y), (p.end_x, p.end_y), p.width, p.layer,
                p.net_id, name_of.get(p.net_id) if v10 else None)
                for h, ps in pairs if id(h) not in missed for p in ps]
            if sexprs:
                write_with(output_file, content, '\n'.join(sexprs) + '\n')
            n = len(pairs) - len(missed)
            if missed:
                print(f"  WARNING: rule-area edge split (#1843): chose "
                      f"{len(pairs)} track(s), found {n} in the written file")
        _wider1843 = sum(1 for h, ps in pairs
                         if any(p.width > h.width + 1e-9 for p in ps))
        _split1843 = sum(1 for _h, ps in pairs if len(ps) > 1)
        print(f"  Rule-area edges (#1843, end of run): split {_split1843} track(s) "
              f"where they leave a tightened area"
              + (f"; {_wider1843} track(s) drawn at an area's track_width minimum "
                 f"inside it" if _wider1843 else "; copper unchanged"))
        return n
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run rule-area edge split skipped: "
              f"{type(_e).__name__}: {_e})")
        return 0


def _unfinished_net_ids(routed_results, single_ended_nets, terminal_restores=None,
                        pcb_data=None):
    """Nets that still carry unfinished pads when the cleanup pipeline runs
    (#473): they keep ALL their copper through its subtractive passes, because
    their spurs are the landing sites the next chain step or rescue welds to.

      * a routed net with failed pads (`failed_pads_info`);
      * a net this run was asked to route that has no result at all;
      * a rip victim put back PARTIALLY (#1427): the #134 last resort restores
        the pieces that do not collide and leaves "the net PARTIAL for a later
        reconnect pass" (`partial_restore_134`), and a terminal restore that
        is only 'full_open' or an escape 'stub'. Their restored escape is the
        landing site; the dead-end sweep read it as a spur and took it, and
        the ball shipped bare.

    A 'stub' entry is written when the victim's re-route FAILED and only its
    escape came back; nothing removes it when a later pass re-routes the net
    (measured: two nets stub-restored, then routed, then kept out of every
    cleanup pass, so their grid staircases shipped unsmoothed).
    With `pcb_data`, a 'stub' net no longer counts once it has a result with
    no failed pads AND its own track/via/pad copper joins every pad (no pour
    credit: a pour-only join stays protected). A routed-but-open result
    (open_single) fails the copper test and stays protected.
    """
    out = {nid for nid, _r in routed_results.items()
           if _r.get('failed_pads_info') or _r.get('partial_restore_134')}
    out |= {nid for _nm, nid in single_ended_nets if nid not in routed_results}
    for nid, how in (terminal_restores or {}).items():
        if how == 'full_open':
            out.add(nid)
        elif how == 'stub' and not _stub_net_finished(nid, routed_results, pcb_data):
            out.add(nid)
    return out


def _stub_net_finished(net_id, routed_results, pcb_data):
    """A 'stub' terminal-restore net that a later pass routed to completion."""
    if pcb_data is None:
        return False
    _r = routed_results.get(net_id)
    if not _r or _r.get('failed_pads_info') or _r.get('partial_restore_134'):
        return False
    pads = pcb_data.pads_by_net.get(net_id, [])
    if len(pads) < 2:
        return False
    try:
        from check_connected import check_net_connectivity
        res = check_net_connectivity(
            net_id, [s for s in pcb_data.segments if s.net_id == net_id],
            [v for v in pcb_data.vias if v.net_id == net_id], pads, [],
            pcb_data=pcb_data)
    except Exception:                                           # noqa: BLE001
        return False
    return bool(res.get('connected'))


def _rail_widths_pass(pcb_data, output_file, return_results, results_data,
                      write_model, rails, config, input_file=None,
                      dry_run=False, branch_memo=None):
    """The finishing step's pass (`rail_widths.widen_rails`, its text): the
    tracks of ``rails`` ({net name: the power width asked for}), each as wide
    as it fits where it lies, on the written file (CLI) or the write model
    (GUI). No track moves; one is cut where its width changes.

    Left as they are: locked and sense-held copper, the branches to pads that
    carry no current (_power_branch_ids), and every net drawn at an impedance
    width or recorded for its geometry (a routed pair, a matched group:
    protected_nets.GEOMETRY_REASONS) -- but a net matched in length, a single
    track that the lengths step knows a limit for: its length stays, and it is
    drawn wider where its signal keeps that limit then (match_lengths.Wider).

    ``dry_run``: nothing is changed: how many mm have room, for a route step
    to say. An estimate: no pour is filled for it, and joints that would only
    touch are not looked for. ``branch_memo``: _power_branch_ids' memo.

    What it returns is counted on the tracks really changed (_ship_widths):
    {'under_mm_before', 'under_mm': the mm of those nets' tracks
    under the width asked for, the no-current branches apart, 'tracks':
    changed, 'pieces': drawn from them, 'mm': of them wider than before,
    'nets': [...], 'shortest_mm': the shortest piece a track was cut into,
    'pour_held': tracks drawn narrower than fits, or left, for another net's
    pour, 'narrow_places' (not in a dry run): {net: where it is narrower than
    asked still} (rail_widths.narrow_places)}, or None where it did not run."""
    import copy as _copy
    import math as _math
    from fab_tiers import fab_floors
    from match_lengths import Wider
    from protected_nets import GEOMETRY_REASONS, MATCHED_REASONS, read_for_pcb_data
    from rail_widths import (beyond_asked, narrow_places, one_after_the_other, said_places,
                             useful_widths, widen_rails, without_needless_ends)
    _held = (set(getattr(config, 'net_layer_widths', None) or ())
             | set(getattr(config, 'coplanar_net_ids', None) or ()))
    try:
        _prot = {n: why for n, why in read_for_pcb_data(pcb_data, input_file).items()
                 if why in GEOMETRY_REASONS}
        asked = {net.name: n for n, net in pcb_data.nets.items()
                 if net.name in rails and n not in _held
                 and (net.name not in _prot or _prot[net.name] in MATCHED_REASONS)}
        if not asked:
            return None
        from dataclasses import replace as _replace
        rd = None
        if return_results:
            rd = results_data if results_data is not None else {}
            board = _copy.copy(pcb_data)
            if write_model is not None:
                segs_by_net, vias_by_net = write_model(rd)
                board.segments = [x for _l in segs_by_net.values() for x in _l]
                board.vias = [x for _l in vias_by_net.values() for x in _l]
            else:
                board.segments = list(pcb_data.segments)
                board.vias = list(pcb_data.vias)
        elif output_file and os.path.isfile(output_file):
            from kicad_exact_fill import refill_islands_ex
            from kicad_parser import parse_kicad_pcb as _pkrw
            board = _pkrw(output_file)
            # The run's own facts, which a parse of the written file does not
            # carry: the net-bound keep-outs, the project and rules the run
            # reads (the file has no project of its own yet), user keep-outs.
            # The GUI's copy of pcb_data has them.
            if getattr(pcb_data, '_net_keepouts', None):
                board._net_keepouts = list(pcb_data._net_keepouts)
            board.source_path = getattr(pcb_data, 'source_path', None) or input_file
            board.keepout_zones = list(getattr(pcb_data, 'keepout_zones', None) or ())
            board.exact_fill_provider = lambda: refill_islands_ex(
                output_file, project_from=input_file)[0]
        else:
            return None
        board._foreign_seg_arr_cache = None
        name_of = {nid: n.name for nid, n in board.nets.items()}
        if any(pcb_data.nets[i].name != nm for i, nm in name_of.items()
               if nm and i in pcb_data.nets) or any(
                   name_of.get(i) != nm for nm, i in asked.items()):
            # (every width and clearance is priced by net id)
            print("  WARNING: rail widths: the written board numbers its nets "
                  "apart from the run; its rails are left as drawn")
            return None
        # (a net matched in length: only where it can be told how late its signal may come)
        matched = {n for nm, n in asked.items() if nm in _prot}
        timed = Wider(board, input_file, matched) if matched else None
        asked = {nm: n for nm, n in asked.items() if n not in matched or n in timed.nets}
        if not asked:
            return None
        # A track may be narrower than this run's own track width: the pass
        # steps up from the least a fab makes at no extra charge, not from the
        # narrowest that lies there, which another look at the board finds wider.
        _ids = set(asked.values())
        _own = [s for s in board.segments if s.net_id in _ids
                and not getattr(s, 'graphic', False)]
        config = _replace(config, power_net_widths={
            **config.power_net_widths, **{n: rails[nm] for nm, n in asked.items()}},
            track_width=min([config.track_width, *rails.values(),
                             fab_floors(len(board.board_info.copper_layers))['track_width']]))
        # (an antenna's line has no such branch: every bit of it is the line)
        skip = _power_branch_ids(board, board.segments,
                                 sorted(nm for nm, n in asked.items() if n not in config.feed_nets),
                                 input_file, memo=branch_memo)

        def _len(s):
            return _math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)

        def _under(s):
            return (_len(s) if s.width < config.power_net_widths[s.net_id] - 1e-3
                    else 0.0)
        under = sum(_under(s) for s in _own if id(s) not in skip)
        rec = {'under_mm_before': round(under, 2), 'under_mm': round(under, 2),
               'tracks': 0, 'pieces': 0, 'mm': 0.0, 'nets': [], 'shortest_mm': None}
        # (this step carries the project's rules along: a via's hole is held at the one that stands there now)
        from list_nets import board_constraint
        hole_, wide_of, pairs, held_ = board_constraint(input_file, 'min_hole_clearance'), {}, [], 0
        beyond, todo = set() if dry_run else beyond_asked(board, _ids, input_file), set(_ids)
        # A NET WHOSE TRACKS CHANGED IS ASKED AGAIN, till none does: how even they are drawn goes by the lines they make and by
        # what each can be of use, and both come out otherwise once they are wide and their needless ends are gone. Else a board
        # finished again would find them so
        while todo:
            got = widen_rails(board, config, todo, skip=lambda s: id(s) in skip, stats=rec, pours=not dry_run, via_hole=hole_)
            held = rec.get('pour_held', 0)
            # AND WIDER THAN ASKED, once each net has what it was asked for: a supply's tracks up to what the pads on both their
            # sides can take
            its = beyond & todo
            if its:
                got = one_after_the_other(got, widen_rails(
                    board, config, its, skip=lambda s: id(s) in skip, stats=rec, via_hole=hole_,
                    useful=useful_widths(board, its, input_file, {n: config.power_net_widths[n] for n in its})))
                held += rec.get('pour_held', 0)
            if got and not dry_run:
                got = without_needless_ends(board, got)
            pairs, held_, todo = one_after_the_other(pairs, got), max(held, held_), {h.net_id for h, _ps in got} if not dry_run else ()
        rec['pour_held'] = held_
        if pairs and timed:
            had = {h.net_id for h, _ps in pairs}
            pairs = timed.kept(pairs)
            had -= {h.net_id for h, _ps in pairs}
            if had:
                print("  Rail widths: as narrow as they were, for drawn wide they would leave the limits they were "
                      "matched to: " + ', '.join(sorted(name_of[n] for n in had)))
        for h, ps in pairs if beyond else ():
            for p in ps:
                if p.width > config.power_net_widths[h.net_id] + 1e-3:
                    w0, mm0 = wide_of.get(name_of[h.net_id], (0.0, 0.0))
                    wide_of[name_of[h.net_id]] = max(w0, p.width), mm0 + _len(p)
        rec['wider_than_asked'] = {nm: {'widest_mm': round(w, 3), 'mm': round(mm, 1)} for nm, (w, mm) in sorted(wide_of.items())}
        # (what each is worth, before its width may change where it stands)
        less = {id(h): _under(h) - sum(_under(p) for p in ps) for h, ps in pairs}
        wider = {id(h): sum(_len(p) for p in ps if p.width > h.width + 1e-9)
                 for h, ps in pairs}
        if pairs and not dry_run:
            pairs = _ship_widths(pcb_data, output_file, rd, pairs, name_of,
                                 'rail_widths', 'rail widths')
        if not dry_run:
            # A WIDE TRACK CHANGES LAYER THROUGH AS MANY VIAS AS BEAR WHAT IT BEARS, each beside the one that stands there
            # (`board` holds the pieces: widen_rails left them there; an antenna's line is wide by its ohms, no current heats
            # its via)
            from change_vias import lay as _change_vias
            vias, ways, rec['change_vias'] = _change_vias(
                board, config, _ids - config.feed_nets, input_file, skip=lambda s: id(s) in skip,
                via_hole=board_constraint(input_file, 'min_hole_clearance'))
            _ship_added(pcb_data, output_file, rd, ways, vias, 'change_vias')
            _left = {nm: narrow_places(
                board, [s for s in board.segments if s.net_id == n
                        and not getattr(s, 'graphic', False)],
                n, rails[nm], skip) for nm, n in sorted(asked.items())}
            rec['narrow_places'] = {nm: q for nm, q in _left.items() if q}

        def _say_places():
            _rows = [(nm, q) for nm, qs in rec.get('change_vias', {}).items() for q in qs]
            if _rows:
                _lack = [(nm, q) for nm, q in _rows if q['has'] < q['of']]
                print(f"  Rail widths: {sum(q['has'] - q['had'] for _nm, q in _rows)} via(s) laid beside {sum(q['has'] > q['had'] for _nm, q in _rows)} where a wide "
                      "track changes layer, so that together they bear what it bears"
                      + (f"; {len(_lack)} place(s) without the room for all: " + ', '.join(
                          f"{nm} at ({q['at'][0]:g}, {q['at'][1]:g}) {q['has']} of {q['of']}" for nm, q in _lack[:5]) + (', ..' if len(_lack) > 5 else '')
                         if _lack else ''))
            if rec.get('narrow_places'):
                print("  Rail widths: narrow still for longer than a pad's "
                      "neck, the worst first: " + said_places(
                          [(nm, rails[nm], q) for nm, qs in
                           rec['narrow_places'].items() for q in qs]))
        if not pairs:
            rec['nets'] = sorted(rec.get('change_vias') or ())
            _say_places()
            return rec
        rec.update(
            under_mm=round(under - sum(less[id(h)] for h, _ps in pairs), 2),
            tracks=len({('arc', h.arc) if h.arc else id(h) for h, _ps in pairs}),
            pieces=(sum(len(ps) for h, ps in pairs if not h.arc)
                    + len({h.arc for h, _ps in pairs if h.arc})),
            mm=round(sum(wider[id(h)] for h, _ps in pairs), 2),
            nets=sorted({name_of[h.net_id] for h, _ps in pairs} | set(rec.get('change_vias') or ())),
            shortest_mm=(round(min(_len(p) for _h, ps in pairs
                                   if len(ps) > 1 for p in ps), 3)
                         if any(len(ps) > 1 for _h, ps in pairs) else None))
        if not dry_run:
            print(f"  Rail widths: {rec['tracks']} track(s), {rec['mm']:.1f} mm "
                  f"on {len(rec['nets'])} net(s) drawn wider, each as wide as it "
                  f"fits: {rec['under_mm_before']:.1f} -> {rec['under_mm']:.1f} mm "
                  f"under the width asked for"
                  + (f"; {rec['pour_held']} held narrower for another net's pour"
                     if rec['pour_held'] else ''))
            if wide_of:
                top = sorted(wide_of.items(), key=lambda q: (-q[1][0], q[0]))
                print(f"  Rail widths: {sum(mm for _w, mm in wide_of.values()):.1f} mm on {len(top)} net(s) wider than asked, as "
                      "wide as there is room and the pads on both sides can take: "
                      + ', '.join(f'{nm} up to {w:g} mm' for nm, (w, _mm) in top[:6]) + (', ..' if len(top) > 6 else ''))
            _say_places()
        return rec
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (rail widths skipped: {type(_e).__name__}: {_e})")
        return None


def _finish_rails(pcb_data, config, net_ids, input_file, output_file,
                  return_results, json_out, input_signature, layer_clearances,
                  track_clearances, scoped_rules):
    """--rails-only: THE FINISHING STEP of a chain, on a routed board: its
    power nets' tracks as wide as they fit, and nothing else -- no net is
    routed and no track moves. It comes after every step that lays copper:
    what it draws wide is room a later step would no longer have, so no
    ordinary route step widens anything.

    The widths: --power-nets / --power-nets-widths, and for every other net
    the width its route step was given, as the board's records hold it
    (protected_nets.POWER_WIDTHS_KEY); an antenna's line at the width its ohms
    ask. Returns batch_route's return value."""
    from kicad_dru import install_layer_clearances, install_track_clearances
    from net_keepouts import attach as _nk_attach
    from protected_nets import read_power_widths_for_pcb_data
    ids = {n for _name, n in net_ids}
    # what binds a track while its net routes binds the pass too
    install_layer_clearances(config, layer_clearances, input_file, pcb_data,
                             net_keepouts=True)
    install_track_clearances(config, track_clearances, input_file, pcb_data,
                             routed_net_ids=sorted(ids),
                             scoped_rules=scoped_rules)
    _nk_attach(pcb_data, getattr(getattr(config, 'rules', None),
                                 'net_keepouts', None))
    # (the lines of antennas as well: what a search laid of one is as narrow as its signals)
    from crystals_and_antennas import feed_widths
    feeds = {i: w for i, w in feed_widths(pcb_data, sorted(ids)).items() if w > config.track_width and i not in (config.power_net_widths or ())}
    config.feed_nets = frozenset(feeds)
    rails = {pcb_data.nets[i].name: w for i, w in feeds.items()}
    rails.update({n: float(w) for n, w in
                  read_power_widths_for_pcb_data(pcb_data, input_file).items()})
    rails.update({pcb_data.nets[n].name: float(w) for n, w in
                  (config.power_net_widths or {}).items() if n in pcb_data.nets})
    rails = {n: w for n, w in rails.items()
             if any(pcb_data.nets[i].name == n for i in ids)}
    rd = _empty_results_data() if return_results else None
    if not return_results:
        _write_passthrough_output(input_file, output_file)
    rec = None
    if not rails:
        print("Rails only: no net with a power width: none in the board's "
              "records and none given with --power-nets-widths")
    else:
        rec = _rail_widths_pass(pcb_data, output_file, return_results, rd,
                                None, rails, config, input_file)
        if rec and rec['nets']:
            # (both judge by the width of the tracks there)
            scope = set(rec['nets'])
            _late_kicad_dangling_split1217(
                pcb_data, output_file, return_results, rd, None,
                input_signature, scope, False)
            _late_area_edge_split1843(
                pcb_data, output_file, return_results, rd, None,
                input_signature, scope, config)
    if rec is None:
        rec = {'under_mm_before': 0.0, 'under_mm': 0.0, 'tracks': 0,
               'pieces': 0, 'mm': 0.0, 'nets': [], 'shortest_mm': None,
               'pour_held': 0}
    if rails and not env_knobs.CHAIN_STEP:
        # (asked by hand alone: KiCad fills the board once more for it, and in a chain the last pours are still to come)
        rec['narrowest_strap'] = _rail_strap(
            None if return_results else output_file, input_file, set(rails))
    print('JSON_SUMMARY: ' + json.dumps({'rails_only': True, 'rail_widths': rec}))
    _write_summary_min_file(json_out, 'rails_only', {'rail_widths': rec})
    if return_results:
        rd['rail_widths'] = rec
        return 0, 0, 0.0, rd
    return 0, 0, 0.0


def _late_orphan_sweep659(pcb_data, output_file, return_results, results_data,
                          protect_unfinished, keep_input_copper, skip_routing):
    """Sweep pad-less copper islands off the FINAL board (#659).

    run_post_route_cleanup is the only whole-scope cleanup and it runs long
    before the plane finalize and the final reconciliation, both of which lay
    copper WITH RIP AUTHORITY. Their rip-restore debris therefore lands after
    the last pass that could remove it, and the only cleanups that DO run
    later are the reconcile sub-runs', scoped to the reconcile subset. Same
    staleness shape as #650's stale oracle audit.

    Measured: daisho's /ddr2/DM6 carried a 7.35mm pad-less fragment -- born at
    step 1, a BGA fanout, which runs no cleanup pipeline at all -- through
    eleven chain steps and a full `--nets '*'` route; its step-9 log printed no
    "Orphan islands" line at all. spartan6_4layer step 6 shipped 10 bare vias a
    failed reroute left behind.

    Deletion is safe by construction: an island reaching no pad and no zone of
    its net conducts nothing, so removing it cannot change any pad's
    connectivity. --keep-input-copper still makes input copper read-only, and
    UNFINISHED nets are scoped out exactly as the main pipeline scopes them
    (#473: a fragment graded "orphan" on a net this run could not finish is the
    copper the NEXT chain step welds to).

    Called from BOTH the normal end of a run and the "nothing to route" early
    return -- the fragment gate now diverts pad-less-only nets to this sweep,
    and a step whose whole scope is diverted takes that early path, where a
    sweep that only ran at the normal end would silently never happen.

    Cost: ~1s on a 12k-segment board. KICAD_LATE_ORPHAN_SWEEP=0 disables.
    """
    if (skip_routing or keep_input_copper
            or os.environ.get('KICAD_LATE_ORPHAN_SWEEP', '1') == '0'):
        return
    try:
        from pcb_modification import remove_orphan_islands as _roi659

        def _scope(_p):
            # Derived from the board being SWEPT, not from pcb_data: the CLI
            # branch re-parses the written file, and a scope built from a
            # different board object is only accidentally right.
            if not protect_unfinished:
                return None
            return ({s.net_id for s in _p.segments}
                    | {v.net_id for v in _p.vias}) - set(protect_unfinished)

        if return_results:
            # GUI: the copper lives in the write-lists + pcb_data. The pass
            # drops this-run copper from `results` in place and hands back the
            # INPUT copper for the applier's removal lists (the same channels
            # the reconciliation sub-run's strips ride).
            _n, _s, _strip, _vstrip, _nv = _roi659(
                (results_data or {}).get('results') or [], pcb_data,
                _scope(pcb_data))
            if _n and results_data is not None:
                if _strip:
                    results_data.setdefault('segments_to_remove', []).extend(_strip)
                if _vstrip:
                    results_data.setdefault('vias_to_remove', []).extend(_vstrip)
        elif output_file and os.path.exists(output_file):
            # CLI: the finalize and the reconcile wrote through to the file, so
            # the board on disk -- not pcb_data -- is the final state. Re-parse
            # it, and strip what the sweep condemns from the file text (the
            # oracle's own debris pass works the same way).
            from kicad_parser import parse_kicad_pcb as _pk
            _pcb = _pk(output_file)
            _n, _s, _strip, _vstrip, _nv = _roi659([], _pcb, _scope(_pcb))
            if _n and (_strip or _vstrip):
                _s, _nv = _strip_written_copper(
                    output_file, _strip, _vstrip,
                    {nid: n.name for nid, n in _pcb.nets.items()})
                if (_s, _nv) != (len(_strip), len(_vstrip)):
                    print(f"  WARNING: late orphan sweep (#659): chose "
                          f"{len(_strip)} segment(s) and {len(_vstrip)} "
                          f"via(s), found {_s} and {_nv} in the written file")
        else:
            return
        if _n:
            print(f"  Late orphan sweep (#659): removed {_n} pad-less copper "
                  f"island(s) the finalize/reconcile left behind "
                  f"({_s} segment(s), {_nv} via(s))")
    except Exception as _e:
        print(f"  (late orphan sweep skipped: {_e})")


def _late_finished_dead_end_sweep1525(pcb_data, output_file, return_results,
                                      results_data, write_model,
                                      input_signature, protected_names,
                                      keep_input_copper):
    """The dead-end sweep for nets the in-run cleanup protected as UNFINISHED
    (#473) and a later pass finished (#1525). Returns the names of those nets
    found complete on the board this run ships (the orphan sweep after it
    stops protecting them too).

    run_post_route_cleanup keeps an unfinished net's dead ends: they are the
    landing sites a later pass welds to. But the graze prune before it is not
    scoped that way and may cut such a net's link in two, and the plane
    finalize and the reconciliation that then finish the net leave both
    halves where they are, since no later pass sweeps dead ends. A GND rescue
    link cut so on B.Cu, with the net finished afterwards by the pour on
    In1.Cu, shipped its two halves as KiCad track_dangling.

    A net complete on the shipped board (check_net_connectivity, fill
    credited) has no landing site left to keep, so its dead ends go now, by
    the same sweep_dead_ends the cleanup runs: each removal gated on the
    net's connectivity, fill-anchored ends kept. A net still unfinished keeps
    its copper, as before.

    Same plumbing as _late_strict_collapse1063: the written file on the CLI,
    the write model on the GUI (a CopperView, so the fill models are built
    from the copper that ships). Input copper is told from the run's by VALUE
    (input_signature), and --keep-input-copper makes it read-only.
    """
    from collections import Counter
    from improvement_gate import copper_item_key
    from pcb_modification import sweep_dead_ends
    from check_connected import check_net_connectivity, make_real_fill_validator
    if not protected_names:
        return set()
    try:
        rd = None
        if return_results:
            if write_model is None:
                return set()
            from plane_fill_model import CopperView
            rd = results_data if results_data is not None else {}
            segs_by_net, vias_by_net = write_model(rd)
            board = CopperView(
                pcb_data, [x for _l in segs_by_net.values() for x in _l],
                [x for _l in vias_by_net.values() for x in _l])
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk1525
            board = _pk1525(output_file)
        else:
            return set()
        name_of = {nid: n.name for nid, n in board.nets.items()}
        targets = {nid for nid, nm in name_of.items() if nm in protected_names}
        finished = set()
        for nid in sorted(targets):
            pads = board.pads_by_net.get(nid, [])
            if not pads:
                continue
            zones = [z for z in (getattr(board, 'zones', None) or [])
                     if z.net_id == nid]
            r = check_net_connectivity(
                nid, [s for s in board.segments if s.net_id == nid],
                [v for v in board.vias if v.net_id == nid], pads, zones,
                zone_credit_validator=(make_real_fill_validator(board, nid)
                                       if zones else None),
                pcb_data=board)
            if r.get('connected') and not r.get('disconnected_pads'):
                finished.add(nid)
        if not finished:
            return set()
        left = {n: Counter(c) for n, c in (input_signature or {}).items()}
        owned_segs, owned_vias = [], []
        for item in list(board.segments) + list(board.vias):
            c = left.get(name_of.get(item.net_id))
            k = copper_item_key(item)
            if c and c[k] > 0:
                c[k] -= 1                   # input copper
            elif hasattr(item, 'start_x'):
                owned_segs.append(item)
            else:
                owned_vias.append(item)
        before_s, before_v = list(board.segments), list(board.vias)
        sweep_dead_ends([{'new_segments': owned_segs, 'new_vias': owned_vias}],
                        board, finished, keep_input_copper=keep_input_copper)
        kept_s = {id(s) for s in board.segments}
        kept_v = {id(v) for v in board.vias}
        removed = [s for s in before_s if id(s) not in kept_s]
        dropped = [v for v in before_v if id(v) not in kept_v]
        done = {name_of[n] for n in finished}
        if not (removed or dropped):
            return done
        if return_results:
            gone = {id(x) for x in removed + dropped}
            for r in rd.get('results') or []:
                for key in ('new_segments', 'new_vias'):
                    if r.get(key):
                        r[key] = [x for x in r[key] if id(x) not in gone]
            for key in ('all_swap_segments', 'all_swap_vias'):
                if rd.get(key):
                    rd[key] = [x for x in rd[key] if id(x) not in gone]
            owned = {id(x) for x in owned_segs + owned_vias}
            rd.setdefault('segments_to_remove', []).extend(
                s for s in removed if id(s) not in owned)
            rd.setdefault('vias_to_remove', []).extend(
                v for v in dropped if id(v) not in owned)
            pcb_data.segments = [s for s in pcb_data.segments if id(s) not in gone]
            pcb_data.vias = [v for v in pcb_data.vias if id(v) not in gone]
            bump_copper_epoch(pcb_data)
            n_s, n_v = len(removed), len(dropped)
        else:
            n_s, n_v = _strip_written_copper(output_file, removed, dropped,
                                             name_of)
            if (n_s, n_v) != (len(removed), len(dropped)):
                print(f"  WARNING: finished-net dead-end sweep (#1525): chose "
                      f"{len(removed)} segment(s) and {len(dropped)} via(s), "
                      f"found {n_s} and {n_v} in the written file")
        _nets = len({x.net_id for x in removed + dropped})
        print(f"  Dead-end sweep (#1525, end of run): trimmed {n_s} dead-end "
              f"segment(s)"
              + (f" and {n_v} unsupported via(s)" if n_v else "")
              + f" on {_nets} net(s) the in-run cleanup kept as unfinished "
              f"and a later pass finished")
        return done
    except Exception as _e:                                     # noqa: BLE001
        print(f"  (end-of-run finished-net dead-end sweep skipped: "
              f"{type(_e).__name__}: {_e})")
        return set()



def _edge_for_project(config) -> float:
    """The edge clearance a step records in the output project: what it
    resolved before any .kicad_dru rule (#1678), since the rule file still
    grades what the rule binds, and the project grades everything else."""
    declared = getattr(config, 'board_edge_declared', None)
    return config.board_edge_clearance if declared is None else declared


_ART_TERMINAL_BOARDS = []


def _art_terminals_scoped(fn):
    """batch_route's wrapper: the run gives net-tagged copper art that reaches
    none of its net's pads a routing terminal (`art_terminals`, #659) on the
    board it routes; this takes back, on every exit, the terminals THIS call
    added, so neither the CLI's nor the GUI's PCBData keeps them, and a
    nested sub-run handed the same board neither adds a second set nor strips
    the outer run's."""
    import functools

    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        depth = len(_ART_TERMINAL_BOARDS)
        try:
            return fn(*args, **kwargs)
        finally:
            from art_terminals import remove_art_terminals
            while len(_ART_TERMINAL_BOARDS) > depth:
                remove_art_terminals(_ART_TERMINAL_BOARDS.pop())
    return wrapper


def _warn_mixed_route_groups(pcb_data, input_file, routed_ids) -> List[int]:
    """WARN when this call routes nets of two or more groups a pairwise
    .kicad_dru clearance rule keeps apart (kicad_dru.scoped_route_groups):
    each obstacle is stamped at the widest clearance any routed net needs
    against it, so the rule's value reaches nets it does not bind (a shift
    register whose fast inputs and outputs alternate on 0.65 mm: every pin
    walled at 1 mm). Returns the indices of the groups the call spans."""
    from kicad_dru import scoped_route_groups, route_groups_spanned
    groups = scoped_route_groups(pcb_data, input_file or None)
    spanned = route_groups_spanned(groups, routed_ids)
    if len(spanned) < 2:
        return spanned
    rules = sorted({r for i in spanned for r in groups[i]['rules']})
    sizes = ', '.join(f"{len(set(groups[i]['nets']) & set(routed_ids))} "
                      f"{'bound' if groups[i]['bound'] else 'unbound'}" for i in spanned)
    print(f"{YELLOW}WARNING: this step routes nets of {len(spanned)} groups that the "
          f".kicad_dru clearance rule(s) {', '.join(repr(r) for r in rules)} keep apart "
          f"({sizes}). A routing call stamps each obstacle at the widest clearance any "
          f"net it routes needs against it, so the rule's value walls in nets it does "
          f"not bind. Route each group in its own route.py step: "
          f"`python3 py_router/list_nets.py <board> --route-groups` prints them "
          f"with their --nets.{RESET}")
    return spanned


def _drop_widening_rip_candidates(config, pcb_data, routed_ids, candidates,
                                  net_clearances, what) -> List[int]:
    """`candidates` (pre-existing nets this call may rip) less those a scoped
    .kicad_dru clearance rule (#1491) prices apart from `routed_ids`. A rip
    candidate joins the routed set the stamps are maxed over, so a net an
    earlier step routed in another route group would bring back the pricing
    the split took out (the comparator inputs routed first walled in every
    shift-register pin of the fast step that way). Says which it left out."""
    if not candidates or getattr(config, 'scoped_clearance', None) is None:
        return candidates
    from kicad_dru import scoped_widening_nets
    wide = set(scoped_widening_nets(config, pcb_data, routed_ids, candidates,
                                    net_clearances))
    if not wide:
        return candidates
    names = sorted(pcb_data.nets[n].name for n in wide)
    print(f"{len(wide)} {what} net(s) left out of rip candidacy: a clearance rule in "
          f"the .kicad_dru prices them apart from the nets routed here, and re-routing "
          f"them would widen this call's stamps "
          f"({', '.join(names[:6])}{'...' if len(names) > 6 else ''})")
    return [n for n in candidates if n not in wide]


LEFT_TO_FINER = 12          # (the nets a pass's plan may leave at the most, on a board however large, for the pass to go on with them itself: leaves_to_finer)


def leaves_to_finer(left, nets):
    """whether a pass that one at finer sizes follows (env_knobs.PLAN_LEAVES, a share of its nets) leaves to that one what its plan of NETS nets found no whole route for, LEFT of them: more than
    that share, or than LEFT_TO_FINER. On four boards of 270 to 500 nets, 15 to 23 left, the first pass took 800 to 2,300 s with them and 100 to 1,050 without, and the boards came no worse out of the finer sizes"""
    return left > max(2, min(LEFT_TO_FINER, env_knobs.PLAN_LEAVES * nets))


@a_run
@_art_terminals_scoped
def batch_route(input_file: str, output_file: str, net_names: List[str],
                layers: List[str] = None,
                # #530: cap the auto-read net classes at this clearance (the
                # explicit --clearance-ceiling), but those that ask more than
                # the board's ordinary nets. None = honour the classes.
                clearance_ceiling: Optional[float] = None,
                # #530 decision 4: --via-size/--via-drill omitted -> each net's
                # via is its own class / rule draw size (config.net_via_sizes).
                via_from_class: bool = False,
                bga_exclusion_zones: Optional[List[Tuple[float, float, float, float]]] = None,
                direction_order: str = None,
                ordering_strategy: str = defaults.DEFAULT_ORDERING_STRATEGY,
                disable_bga_zones: Optional[List[str]] = None,
                track_width: float = defaults.TRACK_WIDTH,
                track_width_from_class: bool = False,
                impedance: Optional[float] = None,
                impedance_declare_only: bool = False,
                coplanar_gap: float = 0.0,
                coplanar_nets: Optional[List[str]] = None,
                power_nets: Optional[List[str]] = None,
                power_nets_widths: Optional[List[float]] = None,
                # Net-filtered keep-outs (net_keepouts.py) a PARENT run resolved
                # from its board's .kicad_dru, handed to a nested sub-run like
                # layer_clearances (#498). Internal: no CLI flag, no GUI
                # control; None = derive them from this run's own rules.
                net_keepouts: Optional[List[dict]] = None,
                # #1678 / #1676: the floors a PARENT run resolved from the
                # .kicad_dru, which the output it hands a sub-run has no
                # sibling of yet. Engine-internal: no flag and no GUI control.
                edge_floors=None,
                rule_via_floors: Optional[dict] = None,
                # {net name: {layer: mm}}: what a PARENT run draws each net with
                # an impedance at, for the sub-runs that lay one again.
                # Engine-internal: no flag and no GUI control; None = solve them
                # from --impedance and the board's records.
                impedance_widths: Optional[Dict[str, Dict[str, float]]] = None,
                power_tap_neckdown: bool = True,
                neckdown_length: float = 2.5,
                neckdown_taper_length: float = 0.5,
                json_out: Optional[str] = None,
                clearance: float = defaults.CLEARANCE,
                via_size: float = defaults.VIA_SIZE,
                via_drill: float = defaults.VIA_DRILL,
                grid_step: float = 0.1,
                via_cost: int = defaults.VIA_COST,
                max_iterations: int = 200000,
                max_probe_iterations: int = 5000,
                heuristic_weight: float = defaults.HEURISTIC_WEIGHT,
                turn_cost: int = 1000,
                direction_preference_cost: int = defaults.DIRECTION_PREFERENCE_COST,
                guide_corridor_enabled: bool = False,
                guide_corridor_layer: str = "User.1",
                guide_corridor_spacing: float = 0.0,
                keepout_enabled: bool = False,
                mask_keepouts: bool = defaults.MASK_KEEPOUTS,
                keepout_layer: str = "User.2",
                proximity_heuristic_factor: float = defaults.PROXIMITY_HEURISTIC_FACTOR,
                stub_proximity_radius: float = 2.0,
                stub_proximity_cost: float = 0.2,
                via_proximity_cost: float = 10.0,
                bga_proximity_radius: float = 7.0,
                bga_proximity_cost: float = 0.2,
                track_proximity_distance: float = 2.0,
                track_proximity_cost: float = defaults.TRACK_PROXIMITY_COST,
                # #1146: 'AGGRESSOR:VICTIM:GAP' rules (keep_away.py). None/[]
                # = off. Cost 0 still measures and reports.
                keep_away: Optional[List[str]] = None,
                keep_away_free: float = defaults.KEEP_AWAY_FREE,
                keep_away_cost: float = defaults.KEEP_AWAY_COST,
                debug_lines: bool = False,
                verbose: bool = False,
                max_rip_up_count: int = defaults.MAX_RIPUP,
                ripup_abandon_metric: str = 'stranded',
                ripup_blocker_select: str = 'count',
                enable_layer_switch: bool = True,
                crossing_layer_check: bool = True,
                can_swap_to_top_layer: bool = False,
                swappable_net_patterns: Optional[List[str]] = None,
                crossing_penalty: float = 1000.0,
                mps_unroll: bool = True,
                skip_routing: bool = False,
                routing_clearance_margin: float = 1.0,
                hole_to_hole_clearance: float = defaults.HOLE_TO_HOLE_CLEARANCE,
                board_edge_clearance: float = 0.0,
                vertical_attraction_radius: float = 1.0,
                vertical_attraction_cost: float = 0.0,
                ripped_route_avoidance_radius: float = 1.0,
                ripped_route_avoidance_cost: float = 0.1,
                length_match_groups: Optional[List[List[str]]] = None,
                length_match_tolerance: float = 0.1,
                meander_amplitude: float = 1.0,
                meander_spacing: float = 2.0,
                time_matching: bool = False,
                time_match_tolerance: float = 1.0,
                debug_memory: bool = False,
                mps_reverse_rounds: bool = False,
                mps_layer_swap: bool = False,
                mps_segment_intersection: bool = False,
                minimal_obstacle_cache: bool = False,
                schematic_dir: Optional[str] = None,
                layer_costs: Optional[List[float]] = None,
                # #498: {layer: mm} per-layer clearance. None (both fronts) ->
                # auto-read the sibling .kicad_dru; explicit dict (tests) wins.
                layer_clearances: Optional[Dict[str, float]] = None,
                # {net_id: mm} track-to-track clearance (#735; effective
                # per-obstacle map). None (both fronts) -> auto-read the
                # sibling .kicad_dru track rules; explicit dict (tests) wins.
                track_clearances: Optional[Dict[int, float]] = None,
                # #1602: the class/type-scoped .kicad_dru rules (#1491) a PARENT
                # run resolved (kicad_dru.ScopedClearanceRules), handed to a
                # nested sub-run like layer_clearances. Internal: no CLI flag,
                # no GUI control; None = read this run's own .kicad_dru.
                scoped_clearance_rules: Optional[object] = None,
                final_reconcile: bool = True,
                # --quick LEVEL. 1, a placement review's first round: route
                # the main pass and skip the recovery tail -- the net rescue,
                # the terminal escalation, the plane finalize and the
                # reconciliation laps. What is still open, and what cost the
                # most, names what to move; the tail is where a poor
                # placement's time goes. 2, the seed judge: also skip every
                # pass that only polishes copper for shipping (the cleanup's
                # graze/cycle/neck passes and smoothing, the seam re-asks, the
                # plane-fragility field, the late collapse and sweeps, the
                # final re-grade, the improvement gate, the via-protection
                # stamp). Either board is a diagnosis, never one to ship
                # (JSON_SUMMARY `quick`).
                quick: int = 0,
                rip_preexisting: Optional[bool] = None,
                add_teardrops: bool = False,
                collect_stats: bool = False,
                cancel_check=None,
                progress_callback=None,
                return_results: bool = False,
                pcb_data=None,
                net_clearances: dict = None,
                keep_input_copper: bool = False,
                smoothing: bool = True,
                rip_existing_nets: Optional[List[str]] = None,
                # Net name patterns whose matches are protected for THIS run
                # (reason 'user') and persisted to the output .kicad_pro like
                # a routed diff pair's record: no rip glob, --rip-blocker-nets
                # pick, in-run phase-3 ladder or seam re-ask may touch them.
                # Override = naming the net EXACTLY (no glob), same as every
                # non-'locked' reason. This is the missing guard for
                # single-ended constrained nets (a committed QSPI wrap, a
                # flat USB pair) that no match group ever writes (#521 covers
                # pairs and matched groups only; test-board run 5 journal
                # [10]: "the only guard is discipline").
                force_reroute: bool = False,
                # The RAW --nets patterns as the operator typed them, BEFORE
                # main()'s expand_net_patterns. #521's protection override is
                # "named EXACTLY, no glob" -- but expansion turns '/LED_*' into
                # exact names, so the engine can't tell a typed name from a
                # glob hit without this. None (the GUI, tests) = net_names ARE
                # the operator's literal selection (per-net checkboxes).
                net_name_patterns: Optional[List[str]] = None,
                # #540 item 2: corridor ghosts of nets ripped by an OUTER pass
                # (the plane repair) and still awaiting reconnect --
                # {net_id: {'new_segments': [...], 'new_vias': [...]}}. Seeded
                # into the ripped-route avoidance dicts so every search in
                # this batch prices the vacated corridors exactly like an
                # internal rip's; keys must not be nets routed by this batch.
                external_ripped_ghosts: Optional[Dict[int, dict]] = None,
                # #562 GUI parity: zero-arg callable returning a path to a
                # freshly saved copy of the caller's LIVE board (the GUI's
                # pcbnew.SaveBoard). Only the GUI can produce one, and the
                # plane finalize's ORACLE leg needs a real file because
                # kicad-cli computes the exact fill. With it the GUI runs the
                # oracle IN-RUN at the CLI's own sequence point -- so oracle
                # copper lands before the final reconciliation and its
                # unroutable links feed custody, exactly as in file mode.
                # Without it (tests, headless callers) the leg is skipped.
                # NOTE: it must save the LIVE board, not re-read input_file --
                # the GUI's input_file is the ORIGINAL on disk and does not
                # carry copper earlier chain steps applied in-session.
                stage_board_fn=None,
                # #572: exact-fill links the plane-finalize oracle left
                # "unroutable without rip authority", forwarded by the outer
                # run into its final-reconciliation sub-run --
                # remaining_links-shaped entries [net_name,
                # [ax, ay, layer, kind], [bx, by, layer, kind]]. Nets named
                # here bypass the model-credit already-routed skip and route
                # their EXACT links as endpoint overrides with the full rip
                # ladder behind them (fix direction 2). INTERNAL: set only
                # by the finalize custody handoff; deliberately no CLI flag.
                oracle_links: Optional[List] = None,
                # #581: edge-to-edge clearance between every via this run
                # places and same-net SMD pads. None (default) -> auto-read
                # the persisted .kicad_pro record; > 0 activates (and is
                # persisted for later chain steps); 0 / -1 explicitly OFF.
                same_net_pad_clearance: Optional[float] = None,
                # #1842: (top layer, bottom layer) of the vias this step lays,
                # and `via_span_type` to override the type read off the span
                # (via_span.resolve_via_span). None -> through vias.
                via_span: Optional[Sequence[str]] = None,
                via_span_type: Optional[str] = None,
                # 'route': lay an escape via at each surface pad of the
                # selected nets first, then route; 'only': lay the escapes
                # and route nothing (via_span.escape_pads). None -> off.
                via_span_escape: Optional[str] = None,
                # #1260: the pour islands this run may not cut
                # (GridRouteConfig.pour_barriers). None (both fronts) ->
                # computed from this call's scope; a list is the OUTER run's,
                # handed to its reconciliation and finalize sub-runs so they
                # block what it blocked. INTERNAL: no CLI flag, no GUI control.
                pour_barriers: Optional[List[dict]] = None,
                # #1285: False = the caller will not write the DRC floors back
                # (--no-fix-drc-settings / the GUI's "Fix DRC settings after
                # routing" unticked), so the #650 in-run floor sync must not
                # lower them either: the output project ships as authored, and
                # the in-run audits grade the pours at the authored floors.
                fix_drc_settings: bool = True,
                # --defer-audits (deferred_audits.py): an intermediate route
                # step of a chain leaves its disclosure-only end-of-run passes
                # to the next route step that runs without it. Outermost run
                # only; both fronts (the Route tab's "Defer audits" box).
                defer_audits: bool = False,
                # --rails-only: the finishing step (_finish_rails): the power
                # nets' tracks as wide as they fit, nothing routed. Both
                # fronts (the Route tab's "Only widen the power tracks" box).
                rails_only: bool = False,
                # --class-track-widths: with an explicit --track-width (the
                # Default class's width this run), a net of another class
                # still routes at its OWN class width, as it does when
                # --track-width is omitted. Both fronts (the Route tab's box).
                class_track_widths: bool = False,
                # --net-priority: GLOB:N specs (a list, or one string of
                # them). A higher N routes earlier and is ripped later; rip-up
                # stays on for every net. Both fronts (the Advanced tab's
                # Net Priority field).
                net_priority=None) -> Tuple[int, int, float]:
    """
    Route single-ended nets using the Rust router.

    For differential pair routing, use route_diff.py instead.

    Every run ends with the in-run PLANE FINALIZE (#562, gate
    KICAD_PLANE_FINALIZE=1 default ON): for zone nets in this run's net
    scope it runs the repair engine (taps + region joins; rip authority
    gated by KICAD_FINALIZE_RIP=1, default ON), the shared
    cleanup pipeline, and the kicad-cli oracle verify, then folds stubborn
    oracle links into the final reconciliation as custody. The standalone
    repair step no longer exists in the chain; a pour is only welded by a
    route step whose --nets cover the plane nets.

    Args:
        input_file: Path to input KiCad PCB file
        output_file: Path to output KiCad PCB file
        net_names: List of net names to route
        layers: List of copper layers to route on (must be specified - cannot auto-detect
                which layers are ground planes vs signal layers)
        bga_exclusion_zones: Optional list of BGA exclusion zones (auto-detected if None)
        direction_order: Direction search order - "forward" or "backward"
                        (None = use GridRouteConfig default)
        ordering_strategy: Net ordering strategy:
            - "mps": Use Maximum Planar Subset algorithm to minimize crossing conflicts (default)
            - "inside_out": Sort BGA nets by distance from BGA center
            - "original": Keep nets in original order
        track_width: Track width in mm (default: defaults.TRACK_WIDTH, 0.3)
        track_width_from_class: True = the width was NOT explicitly set by the
            operator (--track-width omitted / GUI override unchecked). Without
            impedance, each net then routes at its OWN netclass width (#435);
            with impedance, solved widths floor at the fab tier instead of
            track_width (#610).
        impedance_declare_only: with `impedance`, RECORD the target ohms in
            the project's net_impedance records (``declare_only``) and change
            nothing else: the nets route exactly as without `impedance`, at
            the project's own widths, and check_impedance reads the ohms back
            off the copper. A later step never reapplies widths from such a
            record (#1630).
        clearance: Clearance between tracks in mm (default: defaults.CLEARANCE, 0.25)
        via_size: Via outer diameter in mm (default: defaults.VIA_SIZE, 0.5)
        via_drill: Via drill size in mm (default: defaults.VIA_DRILL, 0.3)
        grid_step: Grid resolution in mm (default: 0.1)
        via_cost: Penalty for placing a via in 0.1mm grid steps (default: defaults.VIA_COST, 120 = 12 mm; mm-equivalent at any grid_step)
        max_iterations: Max A* iterations before giving up (default: 200000)
        heuristic_weight: A* heuristic weight, higher=faster but less optimal (default: routing_defaults.HEURISTIC_WEIGHT)
        stub_proximity_radius: Radius around stubs to penalize in mm (default: 2.0)
        stub_proximity_cost: Cost penalty near stubs in mm equivalent (default: 0.2)
        bga_proximity_radius: Radius around BGA edges to penalize in mm (default: 7.0)
        bga_proximity_cost: Cost penalty near BGA edges in mm equivalent (default: 0.2)
        debug_lines: Output debug geometry on User.3 (connectors), User.4
                     (stub dirs), User.5 (exclusion zones), User.6 (position
                     labels), User.8 (simplified), User.9 (raw A*)
        minimal_obstacle_cache: If True, only build obstacle cache for nets being routed
                               (faster when re-routing a small number of nets)
        cancel_check: Optional callable returning True if routing should be cancelled
        progress_callback: Optional callable(current, total, net_name) for progress updates
        return_results: If True, return results data instead of writing to file
        stage_board_fn: Optional zero-arg callable returning a path to a staged
            copy of the CURRENT board (the GUI passes a live-board saver). The
            in-run plane finalize's kicad-cli oracle runs on this file instead of
            input_file; None = CLI behavior (post-write oracle on the output).

    Returns:
        If return_results=False: (successful_count, failed_count, total_time)
        If return_results=True: (successful_count, failed_count, total_time, results_data)
    """
    # Snapshot of THIS call's parameters, taken before any body code runs:
    # the end-of-run reconciliation self-invocation forwards every parameter
    # verbatim (only overriding the self-referential ones) so a rescue pass
    # can never route with different rules than the run it is rescuing --
    # forwarding a hand-picked subset silently dropped board_edge_clearance,
    # impedance, net_clearances, ordering and more (review finding).
    _reconcile_kwargs = dict(locals())
    # net_name_patterns must not forward either: the reconcile sub-run scopes
    # by exact retried-net names, which are then the correct override source.
    # json_out joins them: the sub-run must not write the parent's file. The
    # OUTERMOST call owns it, and writes the MERGED tally after reconciliation.
    for _k in ('input_file', 'output_file', 'net_names', 'pcb_data',
               'net_name_patterns', 'json_out',
               # #572: links describe ONE board state; only the finalize
               # custody handoff may set them on a sub-run, never blanket
               # forwarding.
               'oracle_links'):
        _reconcile_kwargs.pop(_k, None)
    _shipped = _Shipped(output_file)
    # #572 lap-authority channel: cleared at ENTRY so an early return can
    # never leave a previous invocation's hints for the caller to harvest.
    batch_route._forced_link_hints = {}
    batch_route._forced_link_landed = []
    # #1554 lap-victim channel, cleared at ENTRY for the same reason.
    batch_route._victims_left_open = []
    # #1763 open-target channel, cleared at ENTRY for the same reason.
    batch_route._targets_left_open = {}
    # Per-run reset of the failure-hint rationale latch: each run reprints the
    # full explanations once, rather than inheriting "already said that" from a
    # previous board in the same (GUI) process.
    from routing_diagnostics import reset_hint_condenser
    reset_hint_condenser()
    # Every OUTERMOST entry starts the summary sink clean, not only a
    # --json-out one: the GUI calls batch_route once per click in ONE
    # process with no json_out, and a sink that survived the previous
    # click would merge the next run's JSON_SUMMARY_MIN onto the previous
    # run's summaries (effort keys summed, pad-pair attribution from the
    # old run) and stamp its summaries 'reconciliation-subset'. Nested
    # sub-runs -- the reconciliation laps and the plane finalize's repair
    # sub-runs, which reach this function through `from route import
    # batch_route` -- pass final_reconcile=False and so keep the live sink,
    # which since #1069 is ONE list shared by both module copies.
    if json_out or final_reconcile:
        from route_summary import reset_run_state as _reset_run1069
        _reset_run1069()
    if final_reconcile:
        # #1807: no earlier run's gate record may be persisted as this one's.
        from improvement_gate import note_lap_history as _nlh1807
        _nlh1807(None)
        # --defer-audits: likewise no earlier run's record of what it
        # deferred (a GUI run whose results were never applied).
        from deferred_audits import note as _note_da
        _note_da(None)
    if not _SUMMARY_SINK:
        # First (outermost) entry of this process's run: start the
        # protected-net refusal record clean. The nested sub-runs re-enter
        # here with the sink non-empty and must NOT reset it -- their own
        # refusals are part of the same run's report. (Before #1069 the
        # finalize's sub-runs saw the second module copy's EMPTY sink and did
        # reset it, dropping the outer run's refusals.)
        try:
            from protected_nets import clear_skipped
            clear_skipped()
        except Exception:
            pass
        # #1452: and the --escalation off neck refusals the failure hints
        # read (a GUI process routes many runs).
        from single_ended_routing import _PAD_ENTRY_REFUSALS
        _PAD_ENTRY_REFUSALS.clear()
    # #1630 declare-only: the ohms are RECORDED and nothing else -- every
    # copper decision below runs as without --impedance (the project's own
    # widths), so the target is held aside until the record is written.
    _declared_impedance = None
    if impedance_declare_only and impedance is not None:
        _declared_impedance, impedance = impedance, None
    elif impedance_declare_only:
        print("WARNING: --impedance-declare-only without --impedance "
              "has no target to record; nothing is declared.")
    if env_knobs.DUMP_BATCH_KWARGS:
        # Parameter-parity probe: dump THIS call's full parameter set so the
        # CLI front (argparse->main) and the GUI front (plan setters->tab
        # config->call site) can be diffed key by key on identical inputs.
        # Default: overwrite the file and RETURN without routing (single-call
        # A/B). CONTINUE mode (KICAD_DUMP_BATCH_KWARGS_CONTINUE=1): APPEND one
        # JSONL line per call and keep routing, so a whole multi-step GUI plan
        # run can be captured in one pass without breaking the chain (#362).
        import json as _json
        _dump = {}
        for _k, _v in sorted(_reconcile_kwargs.items()):
            if callable(_v) or _k in ('cancel_check',
                                      'progress_callback'):
                continue
            try:
                _json.dumps(_v)
                _dump[_k] = _v
            except (TypeError, ValueError):
                _dump[_k] = repr(_v)
        _dump['net_names'] = net_names
        if env_knobs.DUMP_BATCH_KWARGS_CONTINUE:
            with open(env_knobs.DUMP_BATCH_KWARGS, 'a') as _f:
                _f.write(_json.dumps(_dump, sort_keys=True) + '\n')
            # fall through -- route normally
        else:
            with open(env_knobs.DUMP_BATCH_KWARGS, 'w') as _f:
                _json.dump(_dump, _f, indent=1, sort_keys=True)
            if return_results:
                return 0, 0, 0.0, _empty_results_data()
            return 0, 0, 0.0

    # Board-setup copper-to-edge rule (#338): KiCad enforces the sibling
    # .kicad_pro's min_copper_edge_clearance, so route to at least it. Done in
    # the ENGINE (not main()) so the GUI and manifest/plan replays inherit it;
    # a missing project reads 0.0 (no-op) and an explicit larger
    # --board-edge-clearance still wins (max).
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
        # Carry the RESOLVED value into the end-of-run reconciliation kwargs:
        # the snapshot above was taken before this resolution, and the
        # reconciliation self-invocation reads the OUTPUT file, whose sibling
        # .kicad_pro does not exist yet (main() writes it after batch_route
        # returns) -- so the sub-run re-resolved 0.0 and stamped its board-edge
        # band at the track-clearance fallback (ottercast_audio BT_PCM_DIN/
        # BT_PCM_SYNC: 16 board-edge violations laid by the reconciliation's
        # phase-1/phase-3 routes inside the 0.5mm project edge band).
        _reconcile_kwargs['board_edge_clearance'] = board_edge_clearance

    from setup_clock import SetupClock as _SetupClock
    _clk = _SetupClock(_RUN_T0)
    # Track memory if debug_memory enabled
    mem_start = get_process_memory_mb() if debug_memory else 0.0
    if debug_memory:
        print(format_memory_stats("Initial memory", mem_start))

    # Handed an in-memory board (a reconcile lap, a plane-finalize sub-run,
    # the GUI): its copper may be newer than any fill of the file.
    _pcb_in_memory = pcb_data is not None
    if pcb_data is None:
        print(f"Loading {input_file}...")
        pcb_data = parse_kicad_pcb(input_file, guide_layer=guide_corridor_layer,
                                   keepout_layer=keepout_layer)
    else:
        print("Using provided PCB data...")
    _clk.mark("load board")
    # Mask artwork keeps new copper out unless the run opts out. An in-memory
    # board handed to a nested sub-run keeps what its parent run chose; the
    # plugin hands every run of a session the same board, and each has its own
    # choice.
    if final_reconcile or not _pcb_in_memory or pcb_data.board_info.mask_keepouts is None:
        pcb_data.board_info.mask_keepouts = bool(mask_keepouts)
    # ...and what the pads' own openings keep other nets off goes with it
    import mask_openings
    mask_openings.set_reach(pcb_data.footprints, pcb_data.board_info)
    # (the pads' rows an earlier run on this board read were read with that run's choice)
    pcb_data.__dict__.pop('_foreign_pad_arr_cache', None)
    _mask_had = mask_openings.entered(pcb_data) if final_reconcile else []
    # #1279: the board's `sense:<REF>.<PAD>` groups -- protected, or why not.
    from sense_branch import report as _sense_report
    _sense_report(pcb_data)
    # #659: net-tagged copper art reaching none of its net's pads is an open
    # net in KiCad's DRC; give each such island a routing terminal for this
    # run (taken back by `_art_terminals_scoped`). A --rip-existing-nets net
    # is re-routed when ripped, so it needs its terminal too.
    from art_terminals import add_art_terminals
    if add_art_terminals(pcb_data, (list(net_names) + list(rip_existing_nets or []))
                         if net_names else None):
        _ART_TERMINAL_BOARDS.append(pcb_data)
    if final_reconcile:
        from rip_up_reroute import reset_run_ledgers
        reset_run_ledgers(pcb_data)
        # #666: the nets a nested run's cap-move re-weld laid copper on, for
        # this (outermost) run's #984 bridge. Process-wide like the run's
        # summary sink, so it starts empty here -- as does the plane repair's
        # hand-back (sequence point 2), which a standalone repair in this
        # process may have left behind.
        batch_route._cap_reweld_nets666 = set()
        _rpm666 = sys.modules.get('repair_planes')
        if _rpm666 is not None and hasattr(_rpm666, 'repair_planes'):
            _rpm666.repair_planes.handed_back_cap_moves = []
        # The nets this run's plan routes (plan_together.KEPT), which no lap
        # of the run rips: process-wide for the laps, so it starts empty here,
        # as in a CLI step's own process. The GUI runs every step in KiCad's
        # one process, where an earlier run's names kept their nets from
        # every later run's rip candidates.
        _pt_kept = sys.modules.get('plan_together')
        if _pt_kept is not None:
            _pt_kept.KEPT.clear()
    # #1621: a net this step's --nets negates ('!/RF') is hands-off for every
    # pass of the run that picks a net to rip -- the main pass's candidacy,
    # the plane finalize's blocker rip-up and the sub-runs sharing this
    # board. A run ledger, so a nested sub-run keeps the outer run's set.
    from protected_nets import negated_net_names, stash_hands_off
    stash_hands_off(pcb_data, negated_net_names(
        net_name_patterns if net_name_patterns is not None else net_names,
        [n.name for n in pcb_data.nets.values()]))
    if final_reconcile:
        # #1763: which nets the INVOCATION was handed copper on, for the
        # failure hints of the sub-runs that re-read the outer pass's board.
        from routing_diagnostics import note_invocation_input
        note_invocation_input(pcb_data)
    if final_reconcile or not _pcb_in_memory:
        # #980: the copper this run was handed. A nested in-memory sub-run
        # keeps its parent's mark, as it keeps the parent's ledgers.
        from rip_up_reroute import mark_input_copper
        mark_input_copper(pcb_data)

    # KICAD_DUP_TRAP=1: report the call site that re-appends the SAME copper
    # object to pcb_data. Inert otherwise. Armed here so it covers the whole
    # run, including the cleanup pipeline and the in-run plane finalize.
    from dup_trap import install as _install_dup_trap
    _install_dup_trap(pcb_data)

    # Canonicalise the STARTING copper order, BEFORE any decision reads it.
    # The GUI adds tracks to a live pcbnew board and the CLI writer emits them
    # from its own lists, so the two fronts hand the engine identical copper in
    # different ORDER (measured on eth_tap: the same 1159-segment set in three
    # different orders across two GUI chains and the CLI). List position then
    # leaks into decisions -- representative endpoints, connected-group order,
    # stub free ends, MST terminal labelling, unit distances -- each of which
    # was fixed individually before the next one surfaced. Doing it once, here,
    # closes the class.
    #
    # Placement matters: this MUST precede apply_single_ended_layer_swaps and
    # the MPS ordering (both far above the routing state setup). An earlier
    # attempt sat next to create_routing_state and had NO effect, because the
    # swap phase had already consumed the un-canonical order.
    from kicad_parser import canonicalize_pcb_data_order
    canonicalize_pcb_data_order(pcb_data)

    # Cross-class clearance: when no map was passed (net_clearances is None -- e.g.
    # the plane routers reroute ripped nets by calling batch_route directly), AUTO-
    # READ the board's non-Default netclasses from the sibling .kicad_pro. #439:
    # cap each class at the routing `clearance` (min) -- stock classes are often
    # aspirational, so the CLI ceiling applies here too. A caller that already
    # resolved the map (route.py main, the GUI) passes a dict (possibly empty) so
    # this does not re-read.
    if net_clearances is None and input_file and os.path.isfile(input_file):
        try:
            from list_nets import net_clearance_map_by_id
            net_clearances = net_clearance_map_by_id(
                input_file, {nid: n.name for nid, n in pcb_data.nets.items()})
            if net_clearances and clearance_ceiling is not None:
                # #439 ceiling, now only when explicitly asked for (#530).
                from fab_tiers import cap_net_clearances
                net_clearances = cap_net_clearances(
                    net_clearances, clearance_ceiling,
                    net_names={nid: n.name for nid, n in pcb_data.nets.items()},
                    board_path=input_file)
                print(f"Auto-read netclass clearances for {len(net_clearances)} net(s), "
                      f"capped at the ceiling {clearance_ceiling}mm (#439).")
            elif net_clearances:
                print(f"Auto-read netclass clearances for {len(net_clearances)} net(s), "
                      f"honoured as declared (KiCad pairwise max).")
        except Exception as _e:
            print(f"Warning: could not auto-read netclass clearances ({_e}); "
                  f"routing at the uniform clearance.")
            net_clearances = None

    # #435 companion: when --track-width was OMITTED, route each net at its OWN
    # netclass track width (a controlled-impedance signal class or a power class,
    # each with a different width), not the single Default-class width. Explicit
    # --track-width is honored verbatim for all nets (this stays empty). Floored at
    # the fab track minimum; a manual --power-nets-widths override still wins.
    net_track_widths = {}
    netclass_width_floors = {}
    # #1238: bound before the file check -- the GUI passes a board that was
    # never saved (a freshly imported EAGLE .brd) under a path that does not
    # exist yet, and the per-layer / per-net via readers further down then
    # met unbound names. No file -> no class widths or vias, as for tracks.
    _per_net, _per_layer, _per_net_via = {}, {}, {}
    _per_layer_explicit = {}   # explicit --track-width clamped per layer
    _profiled, _profile_said = {}, lambda _nids: None   # #1936, set below
    if input_file and os.path.isfile(input_file):
        try:
            from list_nets import net_track_width_map_by_id, fab_floors
            from fab_tiers import fab_floors as _tier_floors, \
                warn_fab_escalation as _wfe435
            _ncl = len(getattr(pcb_data.board_info, 'copper_layers', None)
                       or []) or 4
            _twfloor = fab_floors(_ncl).get('track_width', 0.0)
            # Clamp at the ADVANCED-tier floor, not the standard one
            # (2026-08-06): a netclass width is DESIGNER INTENT and may
            # legitimately sit between the two tiers (ecp5 /PF37- at
            # 0.0762 vs standard 0.0889 -- the GUI honored it and routed;
            # the old standard-floor clamp silently widened it CLI-side, a
            # cross-front divergence AND the reason no in-run ladder could
            # reach the width that closes the net). Escalation floor rule:
            # min(nominal, fab_track, netclass width), never below the
            # advanced tier; dipping below standard prints the same fab
            # warning the via rungs use.
            # The DEEPEST rung of the ACTIVE tier: advanced under --fab-tier
            # auto, the tier's own floor when it is hard (#857).
            from fab_tiers import fab_floor_min as _tier_min
            _adv_tw = _tier_min(_ncl).get('track_width', _twfloor)
            net_track_widths = {}
            # #530: the per-net DRAW width is the resolver's `opt` -- the
            # aggregate net class's track_width, overridden by any .kicad_dru
            # (constraint track_width (opt ...)) that matches the net, clamped
            # into the rule's min/max -- exactly what KiCad's own router draws
            # under "use netclass values". Nets whose width equals the Default
            # class's carry no entry (they route at config.track_width, as
            # before); a rule with layer-scoped opts fills net_layer_widths.
            try:
                from design_rules import DesignRules as _DR
                _dr = _DR.from_project(
                    pcb_data, input_file,
                    fab_floor=fab_floors(_ncl),
                    copper_layers=list(getattr(pcb_data.board_info, 'copper_layers', None)
                                       or (layers or [])))
                _dflt_w = _dr.classes.get('Default', {}).get('track_width')
                # #1676: a via this run sizes itself starts at the board's own
                # via rules, for every path that lays one at the run's via
                if via_from_class:
                    _rv = _dr.via_meeting_rules(via_size, via_drill)
                    if _rv != (via_size, via_drill):
                        print(f"Via {via_size:g}/{via_drill:g} raised to {_rv[0]:g}/{_rv[1]:g} "
                              f"to meet the board's .kicad_dru via rules (#1676).")
                        via_size, via_drill = _rv
                        _reconcile_kwargs.update(via_size=via_size, via_drill=via_drill)
                _cu = [l for l in (getattr(pcb_data.board_info, 'copper_layers', None)
                                   or (layers or [])) if str(l).endswith('.Cu')]
                for nid in pcb_data.nets:
                    if nid == 0:
                        continue
                    w_all, by_layer = _dr.track_draw_widths(nid, _cu)
                    if by_layer:
                        _per_layer[nid] = by_layer
                    # #1936: the widths the net's tuning profile gives it
                    _pw = _dr.profile_widths(nid, _cu) if impedance is None else {}
                    if _pw:
                        _profiled[nid] = _pw
                    # An explicit --track-width is the PNS 'custom size': it
                    # wins where a layer's rule allows it and is clamped into
                    # the window where the rule excludes it (measured: a
                    # 55-ohm class fixed at 0.18 outer / 0.102 inner drew
                    # 0.18 on inner layers, 199 track_width errors). It is
                    # the call's width, for all its nets; one the project
                    # sizes for its impedance by a tuning profile keeps the
                    # profile's, as one with a stored --impedance does (#521).
                    if not track_width_from_class and impedance is None and _cu:
                        _xl = {l: _pw.get(l) or _dr.clamp_track_width(nid, l, track_width)
                               for l in _cu}
                        if any(abs(w - track_width) > 1e-9 for w in _xl.values()):
                            _per_layer_explicit[nid] = _xl
                    if w_all is not None and (_dflt_w is None or abs(w_all - _dflt_w) > 1e-9
                                              or nid in _per_layer):
                        _per_net[nid] = w_all
                    # #530 decision 4: the net's own VIA draw size (class
                    # via_diameter/via_drill, a rule's via_diameter/hole_size
                    # opt, clamped into the rule's min/max), only when the
                    # operator gave no --via-size/--via-drill.
                    if via_from_class:
                        _vd = _dr.draw_size('via_diameter', nid, default=None)
                        _vh = _dr.draw_size('hole_size', nid, default=None)
                        # #1676: and whatever .kicad_dru rule binds this net's
                        # via, the ring included, which no draw size reads
                        if _vd and _vh:
                            _vd, _vh = _dr.via_meeting_rules(_vd, _vh, nid)
                        if _vd and _vh and _vh < _vd and (
                                abs(_vd - via_size) > 1e-9 or abs(_vh - via_drill) > 1e-9):
                            _per_net_via[nid] = (round(_vd, 4), round(_vh, 4))

                def _profile_said(_nids):
                    """What the step says of the nets it draws at their profile."""
                    from tuning_profiles import drawn_at_profile_lines
                    _lines, _under = drawn_at_profile_lines(
                        _dr, {_n: _profiled[_n] for _n in _nids}, _twfloor)
                    print("\n".join(_lines))
                    for _what in _under:
                        _wfe435(_what)
            except Exception as _dre:                          # noqa: BLE001
                print(f"Warning: design-rule widths unavailable ({_dre}); "
                      f"falling back to the net-class map.")
                _profiled.clear()
                _per_net = dict(net_track_width_map_by_id(
                    input_file, {nid: n.name for nid, n in pcb_data.nets.items()}))
            for nid, w in _per_net.items():
                w2 = max(w, _adv_tw)
                if w2 < _twfloor - 1e-9:
                    _wfe435(f"netclass width net_{nid}")
                netclass_width_floors[nid] = w2
            # Nominal per-net widths only when no explicit --track-width
            # (the operator's flag wins for ROUTING); the floors above are
            # for the escalation ladders regardless. --impedance derives
            # width per layer, so netclass widths must not override it
            # (#610: this guard lives HERE now, so track_width_from_class
            # itself purely means "--track-width omitted" and can drive the
            # impedance width floor below).
            # --class-track-widths: the same per-net class widths with an
            # explicit --track-width, which then sizes the Default class only.
            if (track_width_from_class or class_track_widths) and impedance is None:
                net_track_widths = dict(netclass_width_floors)
            if net_track_widths:
                print(f"Auto-read netclass track widths for {len(net_track_widths)} "
                      f"non-Default net(s) (#435 single-ended companion).")
        except Exception as _e:
            print(f"Warning: could not auto-read netclass track widths ({_e}).")
            net_track_widths = {}

    # #600: cleared at the START of every run so a previous call's verdict can
    # never leak into this one (this is a function attribute, and the GUI calls
    # batch_route repeatedly in one process). main() reads it to skip the
    # post-passes that would otherwise mutate a reverted board.
    batch_route._improvement_gate_reverted = False

    # Issue #8: snapshot the input board's copper per net BEFORE any routing.
    # The final connectivity reconciliation reports against the copper that will
    # be WRITTEN (this original copper + the write-list's new copper), not against
    # pcb_data -- which accumulates orphan copper from rip/reroute that never
    # reaches the write-list and would make a net look connected when the output
    # has it split (glasgow /IO_Banks/IO_Buffer_A/P1).
    _orig_seg_by_net: Dict[int, list] = {}
    for _s in pcb_data.segments:
        _orig_seg_by_net.setdefault(_s.net_id, []).append(_s)
    _orig_via_by_net: Dict[int, list] = {}
    for _v in pcb_data.vias:
        _orig_via_by_net.setdefault(_v.net_id, []).append(_v)
    # The input copper's geometry, frozen NOW (segments are mutable): what the
    # wide-net width audit below calls "not this run's copper".
    from routing_common import segment_identity as _sid1282
    _orig_seg_keys1282 = {_sid1282(_s, pcb_data.nets[_s.net_id].name)
                          for _s in pcb_data.segments
                          if _s.net_id in pcb_data.nets}
    # The same copper as VALUE copies, for the "before" grades that run at the
    # end of the outermost run: the #1069 re-grade (both fronts) and the #600
    # gate's GUI branch (the CLI gate re-reads the input file). The run moves
    # the track and via objects above in place.
    _orig_copper_values = None
    if final_reconcile:
        import copy as _copy600
        _orig_copper_values = (
            [_copy600.copy(_s) for _s in pcb_data.segments],
            [_copy600.copy(_v) for _v in pcb_data.vias])
    # #1069: the input copper as VALUES, so the end-of-run re-grade can tell
    # which nets this run changed (objects move in place; see copper_signature).
    # Outermost run only -- nested sub-runs do not re-grade.
    _input_sig1069 = None
    if final_reconcile:
        from improvement_gate import copper_signature as _csig1069
        _input_sig1069 = _csig1069(
            pcb_data.segments, pcb_data.vias,
            lambda _nid: (pcb_data.nets[_nid].name
                          if _nid in pcb_data.nets else None))
    # #962: the input's vias as VALUES (net, x, y, size), not object references
    # (a nudge moves the objects). The ship-time Type VII stamp uses it to tell
    # a via this run ADDED from one the board already had. With the board
    # (#1171) it also records whether each was ALREADY under solder, so a via
    # re-laid 0.1 mm onto a paste opening is a site this run created rather
    # than one "kept as the input had it".
    from fab_notes import via_snapshot as _via_snapshot962
    _input_vias962 = _via_snapshot962(pcb_data.vias, pcb_data)

    # Layers must be specified - we can't auto-detect which are ground planes
    if layers is None:
        layers = DEFAULT_4_LAYER_STACK
    # #1842: a via span is the step's sub-stack -- it routes on those layers
    # only, and every via it lays joins exactly that run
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
        from via_span import laser_drilled as _laser1842
        if via_from_class and _laser1842(pcb_data.board_info.copper_layers,
                                         _span1842, _span_type1842):
            # no via size was asked for: a micro via span draws the
            # Default class's MICRO via on every net (a class's
            # via_diameter is its through via's), on both fronts
            from via_span import default_micro_via
            _mdia, _mdrill = default_micro_via(
                input_file or getattr(pcb_data, 'source_path', '') or '')
            if _mdia:
                via_size = _mdia
            if _mdrill:
                via_drill = _mdrill
            if _mdia or _mdrill:
                print(f"  micro via span: drawing the board Default net-class micro "
                      f"via {via_size}/{via_drill} mm on every net")
            via_from_class = False
        if disable_bga_zones is None:
            # "no new via in a BGA's pad field" is a rule for through
            # vias, which the fan-out step lays there. A via of a span
            # between the balls, or under them on layers the part has no
            # copper on, is how a dense part escapes.
            disable_bga_zones = []
            print(f"  {_span_type1842} via span: vias are allowed inside BGA pad "
                  f"fields (--no-bga-zones)")
    print(f"Using {len(layers)} routing layers: {layers}")

    # One cost per requested layer, or the full-stack append below puts its
    # FORBIDDEN entries on the wrong layers (routing_config.layer_costs_count_error).
    from routing_config import layer_costs_count_error
    _lc_err = layer_costs_count_error(layers, layer_costs)
    if _lc_err:
        from routing_exceptions import LayerCostsCountError
        raise LayerCostsCountError(_lc_err)

    if not layer_costs:
        from routing_config import default_layer_costs
        layer_costs = default_layer_costs(pcb_data, layers)

    # Full-stack normalization: the config must ALWAYS carry every board
    # copper layer -- copper on a layer absent from config.layers is invisible
    # to the obstacle maps, yet a via spans the whole stack, so a run invoked
    # with a layer subset on a 6/8-layer board could drop vias straight onto
    # unseen inner copper (butterstick DQ11: a rescue via on In3 +3V3 copper,
    # a real kicad clearance violation). Board layers the caller did not
    # request are APPENDED with FORBIDDEN cost (-1): no routed copper, but
    # their copper blocks vias and through-vias may span them (the documented
    # --layer-costs -1 semantics). Requested layers keep their order and
    # costs, so index-derived behavior (H/V direction preferences) is
    # unchanged for them.
    _board_cu = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    _missing_cu = [l for l in _board_cu if l not in layers]
    if _missing_cu:
        from routing_constants import FORBIDDEN_LAYER_COST
        layers = list(layers) + _missing_cu
        layer_costs = list(layer_costs) + [FORBIDDEN_LAYER_COST] * len(_missing_cu)
        print(f"  Full-stack: appended {len(_missing_cu)} unrequested copper layer(s) "
              f"as FORBIDDEN obstacles (no routing, vias respect their copper): "
              f"{', '.join(_missing_cu)}")

    # Validate layer costs: any negative = forbidden (no copper placed; still an
    # obstacle), otherwise a multiplier in [1.0, 1000].
    for i, cost in enumerate(layer_costs):
        if cost >= 0 and (cost < 1.0 or cost > 1000):
            layer_name = layers[i] if i < len(layers) else f"layer {i}"
            from routing_exceptions import ConfigurationError
            raise ConfigurationError(f"Layer cost for {layer_name} must be negative (forbidden) or "
                                     f"between 1.0 and 1000, got {cost}")

    costs_str = ', '.join(f"{layers[i]}={layer_costs[i]}x" for i in range(min(len(layers), len(layer_costs))))
    print(f"  Layer costs: {costs_str}")

    # Calculate layer-specific widths for impedance-controlled routing.
    # #610: with --track-width OMITTED the impedance request sets the width
    # floor it implies (bounded below by the fab tier); an explicit
    # --track-width stays a verbatim floor. Clamps land in
    # impedance_width_clamped -> JSON_SUMMARY so pipelines can detect a run
    # that cannot meet its impedance request.
    from impedance import impedance_width_floor
    imp_width_floor, imp_floor_desc = impedance_width_floor(
        track_width, track_width_from_class,
        len(getattr(pcb_data.board_info, 'copper_layers', None) or []))
    impedance_width_clamped: Dict[str, List[float]] = {}
    _imp_unsolved: List[str] = []       # #906: layers the model could not solve
    layer_widths = {}
    coplanar_layer_widths = {}
    coplanar_net_ids = set()
    if impedance is None and coplanar_gap and _declared_impedance is None:
        # The coplanar gap only changes which IMPEDANCE formula picks the width.
        # With no target it has nothing to act on, and silently ignoring it
        # would leave the caller believing they routed a CPW (#486).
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
                    is_differential=False,
                    spacing=0.0,
                    min_pitch_gap=tightest_pin_gap(
                        pcb_data, _impedance_scope_net_ids(pcb_data,
                                                           net_names)))
                if _note:
                    print("  " + _note)
            except Exception:
                pass
        else:
            # #486: which nets run through a ground pour on their own layer?
            # An empty coplanar_nets with a gap set means "all of them", so the
            # base width dict itself is CPW-derived; a net list means only
            # those get CPW widths and everyone else stays microstrip.
            _cop_all = bool(coplanar_gap and coplanar_gap > 0 and not coplanar_nets)
            _cop_some = bool(coplanar_gap and coplanar_gap > 0 and coplanar_nets)

            print(f"\nCalculating trace widths for {impedance}Ω single-ended impedance...")
            if track_width_from_class:
                print(f"  --track-width not given: solved widths floor at the "
                      f"fab-tier track minimum {imp_width_floor}mm, not the "
                      f"default track width (#610)")
            layer_widths = calculate_layer_widths_for_impedance(
                pcb_data, layers, impedance,
                spacing=0.0, is_differential=False,
                fallback_width=track_width,
                min_width=imp_width_floor,
                coplanar_gap=coplanar_gap if _cop_all else 0.0,
                floor_desc=imp_floor_desc,
                clamp_report=impedance_width_clamped,
                unsolved_report=_imp_unsolved
            )
            print_impedance_routing_plan(pcb_data, layers, impedance, is_differential=False,
                                        min_width=imp_width_floor,
                                        coplanar_gap=coplanar_gap if _cop_all else 0.0)

            if _cop_some:
                coplanar_net_ids = {nid for _nm, nid in
                                    resolve_net_ids(pcb_data, coplanar_nets)}
                if not coplanar_net_ids:
                    print(f"WARNING: --coplanar-nets matched no nets: "
                          f"{' '.join(coplanar_nets)} (widths stay microstrip)")
                else:
                    coplanar_layer_widths = calculate_layer_widths_for_impedance(
                        pcb_data, layers, impedance,
                        spacing=0.0, is_differential=False,
                        fallback_width=track_width,
                        min_width=imp_width_floor,
                        coplanar_gap=coplanar_gap,
                        floor_desc=imp_floor_desc,
                        clamp_report=impedance_width_clamped
                    )
                    print(f"\n{len(coplanar_net_ids)} net(s) declared coplanar "
                          f"(gap {coplanar_gap}mm):")
                    print_impedance_routing_plan(pcb_data, layers, impedance,
                                                 is_differential=False,
                                                 min_width=imp_width_floor,
                                                 coplanar_gap=coplanar_gap)

    # #521: impedance declarations persist per net. A step routed WITH
    # --impedance records {net: ohms/pair_gap/coplanar_gap} (persisted next to
    # the DRC writeback); a later step touching those nets WITHOUT --impedance
    # recomputes the SAME widths from the stackup and applies them per-net, so
    # a rip/reroute keeps the impedance geometry instead of silently dropping
    # to this call's default width (impedance.recorded_layer_widths). Touching
    # is not naming: they are the widths of every net with a record.
    _targets = resolve_net_ids(pcb_data, net_names) if net_names else []
    _by_ohms = ({_nid for _nm, _nid in _targets}        # this call declares theirs
                if impedance is not None or _declared_impedance is not None else set())
    if impedance is not None:
        # #906, the single-ended twin -- see route_diff for the reasoning. The
        # DECLARATION is always recorded (it is what makes a later recompute
        # possible, and it is why ohms are stored rather than widths); what
        # varies is whether a width was actually SOLVED and applied. "Has a
        # stackup" is a proxy that measured wrong: a stackup with no dielectric
        # entry solves nothing and every layer falls back to the plain track
        # width, with a spec recorded as if it had been achieved.
        _applied = bool(layer_widths) and len(_imp_unsolved) < len(layer_widths)
        if not _applied:
            print(f"  NOTE: recording the {impedance} ohm declaration as NOT "
                  f"APPLIED -- no layer width was solved"
                  + (" (this board has no stackup)"
                     if not pcb_data.board_info.stackup else
                     f" (unsolved layers: {', '.join(_imp_unsolved)})")
                  + ", so these nets routed at the plain track width. "
                    "check_impedance will not grade against it (#906).")
        from protected_nets import note_impedance_specs
        note_impedance_specs({
            _nm: {'ohms': impedance, 'differential': False,
                  'coplanar_gap': (coplanar_gap if (coplanar_gap and coplanar_gap > 0
                                   and (not coplanar_nets or _nid in coplanar_net_ids))
                                   else 0.0),
                  'applied': _applied}
            for _nm, _nid in _targets})
    elif _declared_impedance is not None:
        # #1630 declare-only: the target is recorded and the copper is the
        # project's. `applied` False (no width was solved), `declare_only`
        # True: check_impedance grades it, and no later step reapplies it.
        _cop_ids = ({nid for _nm, nid in resolve_net_ids(pcb_data, coplanar_nets)}
                    if coplanar_nets else None)
        print(f"  Declaring {_declared_impedance:g} ohm single-ended impedance on "
              f"{len(_targets)} net(s) WITHOUT changing their widths "
              f"(--impedance-declare-only): recorded for check_impedance, never "
              f"reapplied (#1630)")
        from protected_nets import note_impedance_specs
        note_impedance_specs({
            _nm: {'ohms': _declared_impedance, 'differential': False,
                  'coplanar_gap': (coplanar_gap if (coplanar_gap and coplanar_gap > 0
                                   and (_cop_ids is None or _nid in _cop_ids))
                                   else 0.0),
                  'applied': False, 'declare_only': True}
            for _nm, _nid in _targets})
    if impedance_widths is not None:
        _recorded = {_nid: dict(impedance_widths[_net.name])
                     for _nid, _net in pcb_data.nets.items() if _net.name in impedance_widths}
    else:
        from impedance import recorded_layer_widths
        _recorded = recorded_layer_widths(
            pcb_data, input_file, layers, track_width, named={_nid for _nm, _nid in _targets},
            but=_by_ohms, clamp_report=impedance_width_clamped)
    # Per-net application via config.net_layer_widths (single-ended engine
    # margins ride get_net_track_width, so per-net widths need no stamp change).
    net_layer_widths_map: Dict[int, Dict[str, float]] = dict(_recorded)

    # Auto-detect BGA exclusion zones if not specified
    _sel_ids = [nid for _nm, nid in _targets]
    bga_exclusion_zones = setup_bga_exclusion_zones(
        pcb_data, disable_bga_zones, bga_exclusion_zones,
        selected_net_ids=_sel_ids)

    if final_reconcile and abs(routing_clearance_margin - 1.0) > 1e-9:
        # #1216: say what the knob reaches. It used to read as a general
        # track-to-via margin, and a run spent 10 minutes on it for nothing.
        print(f"  --routing-clearance-margin {routing_clearance_margin:g}: diff-pair "
              f"via spacing only (the P/N via offset and the centerline's via "
              f"keep-out); single-ended tracks and vias route at the clearance")
    if final_reconcile and input_file:
        # #1210: Board Setup min_clearance floors every class in KiCad's DRC.
        # A run whose Default class sits below it relaxes that rule (the
        # writeback lowers it to what was routed), and said so only on the
        # writeback line. When the run routes at the board's OWN class, the
        # relaxation is the run's doing: a design_rules.narrowed row, as every
        # other floor descent is. A lower --clearance / ceiling was asked for,
        # so it is named and not counted (--strict-sizes would fail a run that
        # did what it was told).
        from fix_kicad_drc_settings import board_min_clearance_above
        _mc1210 = board_min_clearance_above(input_file, clearance)
        if _mc1210:
            _decl1210, _cls1210 = _mc1210
            _own1210 = _cls1210 is None or clearance >= _cls1210 - 1e-9
            print(f"  Clearance {clearance:g}mm is below the board's minimum clearance "
                  f"{_decl1210:g}mm (Board Setup), which KiCad's DRC enforces above "
                  f"every net class; the output project is lowered to the routed "
                  f"clearance"
                  + ("" if _own1210 else " (as --clearance / --clearance-ceiling asked)"))
            if _own1210:
                from fab_tiers import note_narrowing as _nn1210
                _nn1210(None, 'clearance', _decl1210, clearance,
                        site='board minimum clearance (Board Setup)')
    config_kwargs = get_common_config_kwargs(
        track_width=track_width, clearance=clearance, via_size=via_size,
        via_drill=via_drill, grid_step=grid_step, via_cost=via_cost,
        layers=layers, max_iterations=max_iterations,
        max_probe_iterations=max_probe_iterations, heuristic_weight=heuristic_weight,
        turn_cost=turn_cost, direction_preference_cost=direction_preference_cost,
        guide_corridor_enabled=guide_corridor_enabled, guide_corridor_layer=guide_corridor_layer,
        guide_corridor_spacing=guide_corridor_spacing,
        keepout_enabled=keepout_enabled, keepout_layer=keepout_layer,
        proximity_heuristic_factor=proximity_heuristic_factor,
        bga_exclusion_zones=bga_exclusion_zones,
        stub_proximity_radius=stub_proximity_radius, stub_proximity_cost=stub_proximity_cost,
        via_proximity_cost=via_proximity_cost, bga_proximity_radius=bga_proximity_radius,
        bga_proximity_cost=bga_proximity_cost, track_proximity_distance=track_proximity_distance,
        track_proximity_cost=track_proximity_cost, debug_lines=debug_lines, verbose=verbose,
        max_rip_up_count=max_rip_up_count, ripup_abandon_metric=ripup_abandon_metric,
        ripup_blocker_select=ripup_blocker_select,
        crossing_penalty=crossing_penalty,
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
        debug_memory=debug_memory, layer_costs=layer_costs
    )
    config_kwargs['power_tap_neckdown'] = power_tap_neckdown
    # #1253: the rules the board's design brief declares join the caller's,
    # read here in the engine so the CLI and the GUI both get them with no
    # flag. Only the OUTERMOST call reads the brief: the nested sub-runs (the
    # reconcile laps, the plane finalize's reroutes) are handed the merged
    # list through _reconcile_kwargs, and a lap's input is the output file,
    # whose brief sibling main() has not written yet.
    if final_reconcile:
        from keep_away import resolve_keep_away
        keep_away = resolve_keep_away(keep_away, input_file, pcb_data)
        _reconcile_kwargs['keep_away'] = keep_away
    if keep_away:
        from keep_away import normalize_keep_away_specs
        config_kwargs['keep_away'] = normalize_keep_away_specs(keep_away)
        config_kwargs['keep_away_free'] = keep_away_free
        config_kwargs['keep_away_cost'] = keep_away_cost
        # Resolve the rules against THIS run's board: the GUI keeps one
        # PCBData across runs and may re-sync its nets and classes. Nested
        # sub-runs (finalize, reconcile laps) share the outer run's board and
        # keep its bands, which are keyed by geometry.
        if final_reconcile:
            pcb_data._keep_away_state = {}
    config_kwargs['neckdown_length'] = neckdown_length
    config_kwargs['neckdown_taper_length'] = neckdown_taper_length
    # --no-stub-layer-swap reached only the up-front stub pass; the in-loop and
    # reconciliation STUB-SWAP RESCUE read config.stub_layer_swap and kept moving
    # input stubs (a 0.8 mm stub swapped onto F.Cu shorted a fine-pitch pad).
    config_kwargs['stub_layer_swap'] = enable_layer_switch
    if direction_order is not None:
        config_kwargs['direction_order'] = direction_order
    if layer_widths:
        config_kwargs['layer_widths'] = layer_widths
        config_kwargs['impedance_target'] = impedance
    if coplanar_gap:
        config_kwargs['coplanar_gap'] = coplanar_gap
    if coplanar_net_ids and coplanar_layer_widths:
        config_kwargs['coplanar_net_ids'] = coplanar_net_ids
        config_kwargs['coplanar_layer_widths'] = coplanar_layer_widths
    # #1936: the nets of this step a tuning profile sizes (#521 pinned the ones
    # with a stored --impedance)
    _at_profile = sorted({_nid for _nm, _nid in _targets
                          if _nid in _profiled and _nid not in net_layer_widths_map})
    if _at_profile:
        _profile_said(_at_profile)
    # #530: layer-scoped .kicad_dru width opts (e.g. a 50R class drawn 0.2 on
    # outer and 0.11 on inner layers) ride the same per-net per-layer channel,
    # and a tuning profile's widths with them (#1936), only when the operator
    # gave no --track-width and no --impedance (both outrank a draw default)
    # and #521 did not already pin the net.
    if (track_width_from_class or class_track_widths) and impedance is None:
        for _nid, _bl in (_per_layer or {}).items():
            if _nid not in net_layer_widths_map:
                net_layer_widths_map[_nid] = dict(_bl)
    # ...and an explicit --track-width a layer's rule window excludes is
    # clamped into it on that layer (the rule outranks the operator's flag
    # where they disagree, as KiCad's DRC grades it).
    # Under --class-track-widths that is only the nets it sizes: a net with
    # a class width of its own routes at it, as with --track-width omitted.
    for _nid, _bl in _per_layer_explicit.items():
        if _nid not in net_layer_widths_map and not (
                class_track_widths and _nid in net_track_widths):
            net_layer_widths_map[_nid] = dict(_bl)
    if net_layer_widths_map:
        config_kwargs['net_layer_widths'] = net_layer_widths_map
    # #530 decision 4: per-net via geometry -> config.net_via_sizes (the
    # obstacle map grows one via-legality rung per distinct size; a 0.21.x
    # router binary without rung support routes single-rung, announced).
    if via_from_class and _per_net_via:
        try:
            import grid_router as _gr
            _rung_ok = hasattr(_gr.GridObstacleMap, 'add_blocked_vias_rung_batch')
        except Exception:                                      # noqa: BLE001
            _rung_ok = False
        if _rung_ok:
            config_kwargs['net_via_sizes'] = dict(_per_net_via)
            _sizes = sorted({v for v in _per_net_via.values()}, reverse=True)
            print(f"Per-net via sizes for {len(_per_net_via)} net(s) from their "
                  f"net class / rules: {', '.join(f'{d:g}/{h:g}' for d, h in _sizes)} "
                  f"(run via {via_size:g}/{via_drill:g}); one via-legality rung "
                  f"per size (#530).")
        else:
            print(f"NOTE: {len(_per_net_via)} net(s) declare their own via size, but the "
                  f"loaded grid_router binary predates via rungs (needs 0.22.0+); "
                  f"routing every net at {via_size:g}/{via_drill:g}. Run "
                  f"build_router.py --from-source.")
    if collect_stats:
        config_kwargs['collect_stats'] = collect_stats
    # #581: an active (> 0) same-net pad via clearance keeps EVERY via this
    # run places off same-net SMD pads -- escape vias, the #189 via-in-pad
    # rescue, swap pad vias, finalize taps. Resolution: an explicit
    # --same-net-pad-clearance wins (> 0 activates; 0 / -1 explicitly off);
    # unset auto-reads the record an earlier chain step persisted into the
    # sibling .kicad_pro (kicad_routing_tools.same_net_pad_clearance).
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
        config_kwargs['via_span'] = tuple(_span1842)
        config_kwargs['via_span_type'] = _span_type1842
    config = GridRouteConfig(**config_kwargs)
    config.quick = int(quick or 0)
    try:
        from obstacle_map import graded_via_hole_clearance
        config.via_hole_clearance = graded_via_hole_clearance(pcb_data, input_file)
    except Exception:                                          # noqa: BLE001
        pass
    # The in-loop stub-debris trim must treat input copper as read-only in
    # --keep-input-copper runs; the loop only sees config, so carry it there.
    if keep_input_copper:
        object.__setattr__(config, '_keep_input_copper', True)

    # #622 victim-priority restore scoping: the endgame sweep fires only in
    # a reconcile SUB-run (final_reconcile=False), where no deeper recovery
    # tier exists to pre-empt -- measured, firing in the outermost run's
    # loop or drain regressed a clean control both times (yz2, za2).
    config.final_reconcile = final_reconcile
    if config.ripup_blocker_select != 'count':
        print(f"Rip-up blocker-select algorithm: {config.ripup_blocker_select}")
    if net_priority:
        from net_ordering import resolve_net_priorities
        config.net_priorities = resolve_net_priorities(pcb_data, net_priority)
        _np = sorted(config.net_priorities.items(), key=lambda kv: -kv[1])
        print(f"Net priority: {len(_np)} net(s) prioritised (routed earlier and "
              f"ripped later the higher they are): "
              + ', '.join(f"{pcb_data.nets[n].name}={v}" for n, v in _np[:8])
              + (' ...' if len(_np) > 8 else ''))

    # Build guide-corridor waypoints once (issue #7). These steer the per-segment
    # A* through a user-drawn polyline; empty when the feature is off / no guide.
    config.corridor_waypoints = build_corridor_waypoints(pcb_data, config)
    if config.corridor_waypoints:
        print(f"Guide corridor: steering routes through {len(config.corridor_waypoints)} "
              f"waypoint(s) from {len(pcb_data.guide_paths)} polyline(s) on {config.guide_corridor_layer}")

    # Report keepout zones (issue #27): tracks are blocked from these polygons.
    if config.keepout_enabled and pcb_data.keepout_zones:
        print(f"Keepout: blocking routes from {len(pcb_data.keepout_zones)} "
              f"polygon(s) on {config.keepout_layer}")

    # Per-net netclass clearances (#326 B5): carried on the config so the
    # per-net obstacle cache and the same-run copper stamps reserve each net's
    # OWN class clearance (the base map additionally applies the max-flatten
    # below). net_id-keyed, GUI-fed today; harmless when empty.
    if net_clearances:
        config.net_clearances = {nid: c for nid, c in net_clearances.items()
                                 if c and c > 0}

    # #658 in-run river packing (KICAD_PACK_INLINE=1): each routed bus
    # member's runs are packed against already-committed sibling runs at
    # the copper choke point (add_route_to_pcb_data), BEFORE the route
    # becomes an obstacle -- the vacated lane is free for every LATER net
    # in this same pass. Groups precomputed once here.
    if env_knobs.PACK_INLINE:
        from pack_river import bus_groups
        _pg658 = bus_groups(pcb_data)
        _member658 = {}
        for _refs658, _mem658 in _pg658.items():
            for _nid658 in _mem658:
                _member658[_nid658] = set(_mem658) - {_nid658}
        pcb_data._pack_inline = {
            'clearance': config.clearance,
            'net_clearances': dict(config.net_clearances or {}),
            'members': _member658}
        print(f"In-run river packing: {len(_member658)} bus member net(s) "
              f"in {len(_pg658)} group(s)")

    # #435 companion: per-net netclass track widths (auto-read above when
    # --track-width was omitted). get_net_track_width() routes each net at its own
    # class width; a manual --power-nets-widths override below still wins.
    if net_track_widths:
        config.net_track_widths = dict(net_track_widths)
    if netclass_width_floors:
        config.netclass_width_floors = dict(netclass_width_floors)

    # Identify power nets and set up per-net widths
    if power_nets and not power_nets_widths:
        # The widths are what --power-nets is for; without them nothing below
        # reads the list, and a chain step that forgot them routed its power
        # nets at the signal width with no word said.
        print(f"WARNING: --power-nets given without --power-nets-widths: the "
              f"{len(power_nets)} power net pattern(s) get no width of their own "
              f"(pass one width per pattern).")
    # (a net the call names no width for, and a recorded power analysis traced a current through: the width that current asks)
    from power_paths import asked_widths
    if power_nets and power_nets_widths and len(power_nets) != len(power_nets_widths):
        raise ValueError(f"--power-nets ({len(power_nets)}) and --power-nets-widths ({len(power_nets_widths)}) must have same length")
    power_net_widths = asked_widths(pcb_data, power_nets, power_nets_widths, input_file)
    if power_net_widths:
        _named = identify_power_nets(pcb_data, power_nets, power_nets_widths) if power_nets and power_nets_widths else {}
        _traced = {_n: _w for _n, _w in power_net_widths.items() if _n not in _named}
        if _traced:
            print(f"{len(_traced)} net(s) at the width of the current the board's records give them (net_current_ma): "
                  + ', '.join(f'{pcb_data.nets[_n].name} {_w:g} mm' for _n, _w in sorted(_traced.items(), key=lambda q: (-q[1], pcb_data.nets[q[0]].name))[:8])
                  + (' ..' if len(_traced) > 8 else ''))
        if class_track_widths and power_net_widths and net_track_widths:
            # --class-track-widths: a power net that has a class width of
            # its own routes at the wider of it and its --power-nets-widths
            # width. A power width is never narrowed (the power rung floors
            # it at --track-width too): autoroute asks each rail the widest
            # width the board asks of it, its class width among them.
            _cls = sorted(n for n in power_net_widths if n in net_track_widths
                          and net_track_widths[n] > power_net_widths[n] + 1e-9)
            if _cls:
                for _n in _cls:
                    power_net_widths[_n] = net_track_widths[_n]
                print(f"--class-track-widths: {len(_cls)} power net(s) route at their "
                      f"own net-class width, wider than --power-nets-widths: "
                      + ', '.join(pcb_data.nets[_n].name for _n in _cls
                                  if _n in pcb_data.nets))
        if power_net_widths:
            config.power_net_widths = power_net_widths
            # #1379: the widths asked of this step are recorded so board_score
            # can measure the finished board against them (disclosed, not
            # counted); the writeback sites persist it with the rest.
            from protected_nets import note_power_widths
            note_power_widths({pcb_data.nets[_n].name: _w
                               for _n, _w in power_net_widths.items()
                               if _n in pcb_data.nets})
            print(f"\nPower net width assignments ({len(power_net_widths)} nets):")
            # Group by width for summary
            width_groups: Dict[float, List[str]] = {}
            for net_id, width in power_net_widths.items():
                net_name = pcb_data.nets[net_id].name if net_id in pcb_data.nets else f"Net {net_id}"
                if width not in width_groups:
                    width_groups[width] = []
                width_groups[width].append(net_name)
            for width, names in sorted(width_groups.items()):
                if len(names) <= 5:
                    print(f"  {width}mm: {', '.join(names)}")
                else:
                    print(f"  {width}mm: {len(names)} nets ({', '.join(names[:3])}...)")
            if not _SUMMARY_SINK:       # (said once, by the run and not by its laps)
                # #2222: what the widths are worth where the board states no copper
                from plane_resistance import warn_assumed_inner_copper
                warn_assumed_inner_copper(pcb_data, config.routable_layers())

    # Find net IDs and filter already-routed nets
    net_ids = resolve_net_ids(pcb_data, net_names)
    # #1247: what this call was ASKED to route, before the already-connected
    # filter -- the only nets a `--length-match-group auto` group may hold.
    _length_match_scope_ids = {nid for _, nid in net_ids}
    # Flag target pads that sit at/over the board edge before routing, so an
    # unroutable off-board pad reads as a clear warning rather than a silent
    # exhaustive-search failure (issue #195).
    _edge_clear = board_edge_clearance if board_edge_clearance > 0 else clearance
    warn_targets_outside_board(pcb_data, net_ids,
                               edge_margin=_edge_clear + track_width / 2)
    # Every net in this run's --nets filter, by name (not just the routable ones
    # resolve_net_ids keeps). The dead-end sweep uses this so it also cleans
    # inherited stubs on in-filter nets it did not actively route -- single-pad,
    # already-connected, or failed nets -- while still excluding nets the user
    # left out (GND / power planes routed in a later stage). Issue #84.
    _scope_names = set(net_names or [])
    # #369 A16: resolve_net_ids returns (name, id) TUPLES -- the old
    # `or set(net_ids)` fallback filled the scope with tuples that can never
    # equal an int net_id, silently no-op'ing the dead-end sweep and the
    # stale-copper strips whenever the name scope came up empty. Union the
    # resolved ids in directly (as ints): pad-only nets, present in
    # pads_by_net but absent from pcb.nets, match no pcb.nets name and fell
    # out of scope entirely.
    sweep_scope_ids = ({nid for nid, net in pcb_data.nets.items()
                        if net.name in _scope_names}
                       | {nid for _name, nid in net_ids})
    if not rails_only:
        from crystals_and_antennas import ask_feed_widths
        ask_feed_widths(pcb_data, config, [nid for _name, nid in net_ids])
    if rails_only and net_ids:
        return _finish_rails(
            pcb_data, config, net_ids, input_file, output_file, return_results,
            json_out, _input_sig1069, layer_clearances, track_clearances,
            scoped_clearance_rules)
    if not net_ids:
        # The caller named nets and NOT ONE of them exists on this board. That
        # is an input error, not a no-op: the old soft return wrote an
        # unchanged passthrough copy and reported rc 0, so a net list whose
        # names all missed (run 11: a CRLF file gave every one of 88 names a
        # trailing \r) looked exactly like "nothing left to do". Raise, so the
        # CLI exits non-zero and the GUI surfaces a real error, instead of both
        # of them reporting success over an untouched board.
        if net_names:
            from routing_exceptions import NetNotFoundError
            raise NetNotFoundError(
                list(net_names),
                f"None of the {len(net_names)} requested net name(s) exist on "
                f"this board -- nothing was routed and no copper was written. "
                f"Check for stray whitespace (a CRLF net list gives every name "
                f"a trailing carriage return) or a stale net list. "
                f"First few: {', '.join(repr(n) for n in list(net_names)[:5])}")
        print("No valid nets to route!")
        if final_reconcile:
            _emit_summary_min(status='no_valid_nets',
                              deferred_owed=_deferred_owed_early(
                                  pcb_data, input_file, defer_audits))
        _write_summary_min_file(json_out, 'no_valid_nets')
        if return_results:
            return 0, 0, 0.0, _empty_results_data()
        _write_passthrough_output(input_file, output_file)
        return 0, 0, 0.0

    # #515 follow-up (PR #533): --force-reroute is an explicit request to
    # REPLACE the selected nets' existing routes. Strip their copper BEFORE the
    # already-connected filter, so they re-enter the route set and replan from
    # scratch. The originals were snapshotted into _orig_seg_by_net/_orig_via_
    # by_net above, so on success the #220/#284 stale strip drops them from the
    # written file; a net whose replan lands NO new copper gets them restored
    # (identity-preserved) before the freeze -- see the custody block ahead of
    # the #209 gate. Protection follows the rip-up rules exactly (#521):
    # matched groups / diff pairs are skipped unless named EXACTLY (no glob) in
    # --nets, KiCad-locked copper is never stripped, and plane (zone-owning)
    # nets belong to route_planes.
    force_ripped: Dict[int, Tuple[list, list]] = {}
    if force_reroute and not net_names:
        print("WARNING: --force-reroute requires an explicit --nets scope "
              "(it rips every selected net); ignoring it for this run.")
    elif force_reroute:
        from rip_up_reroute import select_force_reroute_nets
        force_ripped = select_force_reroute_nets(
            pcb_data, net_ids,
            net_name_patterns if net_name_patterns is not None else net_names,
            input_file)
        if force_ripped:
            # exactly the copper selected (held copper is not, #1842)
            _strip = {id(x) for _s, _v in force_ripped.values() for x in list(_s) + list(_v)}
            pcb_data.segments = [s for s in pcb_data.segments if id(s) not in _strip]
            pcb_data.vias = [v for v in pcb_data.vias if id(v) not in _strip]
            bump_copper_epoch(pcb_data)
            sweep_scope_ids |= set(force_ripped)
            print(f"--force-reroute: stripped "
                  f"{sum(len(s) for s, _ in force_ripped.values())} segment(s) / "
                  f"{sum(len(v) for _, v in force_ripped.values())} via(s) from "
                  f"{len(force_ripped)} net(s) for a from-scratch re-route")

    # #1680: copper of a net in this step lying ON another net's pad is a
    # short nothing below would touch: the input's copper is never ripped for
    # its own sake, and its net reads connected. So take the via or track out
    # with the stub that led to it, BEFORE the already-connected filter, and
    # the net routes clear of the pad. Outermost run only: a nested sub-run
    # shares this board. The originals are snapshotted above, so the strip
    # loop drops them from the written file and the GUI's change-set.
    _pad_contact_rips = []
    _off_pads = [], []      # the tracks and vias themselves
    if final_reconcile and not skip_routing:
        from pad_contact import rip_pad_contacts
        _pad_contact_rips = rip_pad_contacts(
            pcb_data, {nid for _name, nid in net_ids}, input_file,
            overrides=(list(rip_existing_nets or [])
                       + list(net_name_patterns if net_name_patterns is not None
                              else (net_names or []))), taken=_off_pads)
        if _pad_contact_rips:
            print(f"Pad contacts: {len(_pad_contact_rips)} via(s)/track(s) of "
                  f"this step's nets lie on another net's pad; taken out to "
                  f"re-route clear of it:")
            for _pcr in _pad_contact_rips:
                print(f"  {_pcr['pad']} ({_pcr['pad_net']}) on a {_pcr['net']} "
                      f"{_pcr['kind']} at ({_pcr['at'][0]:.2f}, "
                      f"{_pcr['at'][1]:.2f}): removed {_pcr['removed_vias']} "
                      f"via(s), {_pcr['removed_tracks']} track(s)")

    # #572: custody nets carry an exact-fill OPEN verdict from the outer
    # run's oracle -- the model-credit skip below must not clear them.
    # ANY net with links present bypasses: the punt measured OPEN on this
    # exact board, and no geometric heuristic may overrule it (a strapped-
    # copper check was tried and false-positived on eis -- the exact-fill
    # anchor coincided with a pre-existing track endpoint, which is a KISS,
    # not a weld). Nets whose links a previous lap welded are pruned from
    # oracle_links by the CALLER (the lap loop's landed-export), so re-laps
    # skip them the normal way.
    _assume_open572 = {l[0] for l in (oracle_links or []) if l and l[0]}
    # fragment_gate (#578): a zone-less net whose copper KiCad holds in
    # pieces must not be skipped as "Already fully connected". route_diff
    # deliberately keeps the default (a fragmented net entering the diff
    # engine is a separate behavior question).
    net_ids, _already_routed = filter_already_routed(
        pcb_data, net_ids, config, assume_open=_assume_open572,
        fragment_gate=True)
    # #515: --rip-existing-nets only rips copper that BLOCKS a net being
    # routed; a net dropped here as already-connected never routes, so naming
    # it in both --nets and --rip-existing-nets is a no-op. Warn instead of
    # staying silent.
    if rip_existing_nets and net_names:
        from net_queries import matches_net_filter as _mnf_ripwarn, board_net_names as _bnn_ripwarn
        _bn_ripwarn = _bnn_ripwarn(pcb_data)
        _rip_noop = [n for n, _reason in _already_routed
                     if not _reason.startswith('Only')
                     and _mnf_ripwarn(n, rip_existing_nets, _bn_ripwarn)]
        if _rip_noop:
            print(f"WARNING: {len(_rip_noop)} net(s) named in both --nets and "
                  f"--rip-existing-nets are already fully connected and will "
                  f"NOT be re-routed ({', '.join(_rip_noop[:6])}"
                  f"{', ...' if len(_rip_noop) > 6 else ''}). "
                  f"--rip-existing-nets only rips nets that block another "
                  f"route; pass --force-reroute to rip and re-route them "
                  f"from scratch (#515).")
    # #1762: a --length-match-group member dropped here never routes, so the
    # matcher can only grade it as board copper -- it cannot meander it. Say
    # so here, with the flag that does put it back in the route set.
    if length_match_groups and _already_routed and not force_reroute:
        from net_queries import matches_net_filter as _mnf1762
        from length_matching import force_reroute_hint as _frh1762
        _conn1762 = [n for n, _reason in _already_routed
                     if not _reason.startswith('Only')]
        for _g1762 in length_match_groups:
            if not _g1762 or (len(_g1762) == 1 and _g1762[0].lower() == 'auto'):
                continue
            _hit1762 = [n for n in _conn1762 if _mnf1762(n, _g1762)]
            if _hit1762:
                print(f"NOTE: {len(_hit1762)} --length-match-group member(s) "
                      f"are already fully connected and will NOT be re-routed "
                      f"({', '.join(_hit1762[:6])}"
                      f"{', ...' if len(_hit1762) > 6 else ''}): the group "
                      f"grades them as existing board copper and cannot "
                      f"meander them -- {_frh1762(_hit1762)} (#1762)")
    # #1112: with pours in this step's scope, "nothing to route" is the FILL
    # MODEL's verdict, and the plane finalize at the end of the run is the pass
    # that checks it against KiCad's exact fill (its oracle leg is ungated on
    # purpose: the model credits pad<->zone kisses the exact fill denies).
    # Returning here skipped the finalize, so a poured net only the exact fill
    # sees split shipped split, and the one tool left was a standalone
    # repair_planes run at the board's net-class via and track instead of this
    # step's. So when the finalize would run, carry on with an empty route set
    # (as --skip-routing does) and let the end of the run do its work.
    _finalize_zone_nets1112 = []
    if (not net_ids and final_reconcile
            and (not skip_routing
                 or os.environ.get('KICAD_FINALIZE_ONLY', '0') == '1')
            and (output_file or return_results)
            and not _plane_finalize_active()
            and os.environ.get('KICAD_PLANE_FINALIZE', '1') == '1'):
        # (`net_names` are names, resolved exactly -- resolve_net_ids -- never
        # patterns: a zone net is in scope when it is one of them)
        _scope1112 = set(net_names or ())
        _finalize_zone_nets1112 = sorted({
            pcb_data.nets[_z.net_id].name for _z in pour_zones(pcb_data.zones)
            if _z.net_id in pcb_data.nets and _z.net_id != 0
            and (_z.layer or '').endswith('.Cu')
            and (not net_names
                 or pcb_data.nets[_z.net_id].name in _scope1112)})
    if not net_ids and _finalize_zone_nets1112:
        print(f"All nets are already connected by the router's fill model - "
              f"nothing to route; continuing to the plane finalize for "
              f"{len(_finalize_zone_nets1112)} zone net(s): "
              f"{', '.join(_finalize_zone_nets1112[:6])}"
              f"{', ...' if len(_finalize_zone_nets1112) > 6 else ''} (#1112)")
    elif not net_ids:
        print("All nets are already fully connected - nothing to route!")
        # #1146: a routed board graded against keep-away rules lands here
        # (`--keep-away-cost 0` on an already-routed board), so the report is
        # emitted on this path too, measured on the board as it stands.
        from keep_away import disclose_keep_away
        _ka_done = disclose_keep_away(pcb_data, config)
        # #1680/#1681: and a board that needs no routing can still carry copper
        # on or inside the clearance of another net's pad.
        _pc_done, _pg_done = ([], [])
        if final_reconcile:
            from pad_contact import audit_shipped
            _pc_done, _pg_done = audit_shipped(pcb_data, clearance=clearance,
                                               area=getattr(config, 'area_clearance', None))
            _emit_summary_min(status='already_connected', pad_contacts=_pc_done,
                              pad_grazes=_pg_done,
                              deferred_owed=_deferred_owed_early(
                                  pcb_data, input_file, defer_audits))
        _extra1499 = {
            **({'keep_away': _ka_done} if _ka_done else {}),
            **({'pad_contact_rips': _pad_contact_rips} if _pad_contact_rips else {}),
            **({'pad_contacts': _pc_done} if _pc_done else {}),
            **({'pad_grazes': _pg_done} if _pg_done else {})}
        # The sweep runs HERE too (#659). The fragment gate diverts a net whose
        # extra fragments are all pad-less to this sweep instead of the router,
        # so a step whose WHOLE scope is diverted lands on this early return --
        # and the debris the gate's message promises to remove would ship
        # untouched. Measured on spartan6_4layer: three diverted nets took the
        # run from 448s to 6s, and every one of their bare vias survived
        # because the sweep only ran at the normal end of a run.
        # #1166: the dangling-via sweep too -- One-Air-Max's +3V3 step was
        # "nothing to route" and shipped its dead via-to-via branch.
        _scope1166 = {pcb_data.nets[_n].name for _n in sweep_scope_ids
                      if _n in pcb_data.nets}
        _skew_path1798 = input_file or getattr(pcb_data, 'source_path', '') or ''

        def _late_cleanups1499(as_gui, rd):
            # #1499: the end of a run's cleanups, in its order, so re-running
            # route.py on an already-routed net cleans its stray copper (a
            # KiCad-dangling joint, a dead-end stub) rather than shipping it
            # again; --force-reroute was the only repair, and it rips the net.
            # The via sweep ran here at every --quick level before (#1166);
            # the rest run where the end of a run runs them (quick < 2).
            # Returns the skew-graded groups they moved out of range (#1798).
            if not (final_reconcile and not skip_routing):
                _late_orphan_sweep659(pcb_data, output_file, as_gui, rd,
                                      None, keep_input_copper, skip_routing)
                return []
            _sk = _late_skew_snapshot1798(pcb_data, output_file, as_gui, rd,
                                          None, _skew_path1798, _scope1166)
            _lw = _late_length_snapshot1851(pcb_data, output_file, as_gui, rd,
                                            None, _skew_path1798, _scope1166)
            full = quick < 2
            # (a finished board routed once more keeps its tracks' last pieces)
            _collapse = functools.partial(
                _late_strict_collapse1063, keep_middles=MIDDLE_NEAR if _who_takes_the_last_look(
                    smoothing, config, defer_audits, return_results, input_file) == 'this run' else 0.0)
            for _pass in ((_late_kicad_dangling_split1217, _collapse,
                           _late_pour_redundant_prune)
                          if full else ()) + (_late_dangling_via_sweep1166,) + (
                    (_late_stacked_dedup162, _late_kicad_dangling_split1217)
                    if full else ()):
                _pass(pcb_data, output_file, as_gui, rd, None, _input_sig1069,
                      _scope1166, keep_input_copper)
            _late_orphan_sweep659(pcb_data, output_file, as_gui, rd,
                                  None, keep_input_copper, skip_routing)
            _moved = []
            if _sk:
                from check_drc import skew_moved_out_of_range as _smo1798
                _moved = _smo1798(_sk, _late_skew_snapshot1798(
                    pcb_data, output_file, as_gui, rd, None, _skew_path1798,
                    _scope1166))
            _print_skew_moved(_moved, "the end-of-run cleanup (#1798)")
            if _lw:
                # #1851: and the nets a length rule holds to a window
                from check_drc import length_moved_out_of_window as _lmo1851
                _lmoved = _lmo1851(_lw, _late_length_snapshot1851(
                    pcb_data, output_file, as_gui, rd, None, _skew_path1798,
                    _scope1166))
                _print_length_moved(_lmoved, "the end-of-run cleanup")
                if _lmoved:
                    _extra1499['length_moved_by_cleanup'] = _lmoved
                    if rd is not None:
                        rd['length_moved_by_cleanup'] = _lmoved
            return _moved
        if return_results:
            _rd659 = _empty_results_data()
            _rd659['keep_away'] = keep_away_entries(_ka_done)
            _rd659['pad_contacts'] = _pc_done
            _rd659['pad_grazes'] = _pg_done
            _rd659['segments_to_remove'] += _off_pads[0]
            _rd659['vias_to_remove'] += _off_pads[1]
            _rd659['skew_moved_by_cleanup'] = _late_cleanups1499(True, _rd659)
            if _rd659['skew_moved_by_cleanup']:
                _extra1499['skew_moved_by_cleanup'] = _rd659['skew_moved_by_cleanup']
            _write_summary_min_file(json_out, 'already_connected',
                                    _extra1499 or None)
            return 0, 0, 0.0, _rd659
        _write_passthrough_output(input_file, output_file, _off_pads, pcb_data.net_id_to_name)
        _moved1798 = _late_cleanups1499(False, None)
        if _moved1798:
            _extra1499['skew_moved_by_cleanup'] = _moved1798
        _write_summary_min_file(json_out, 'already_connected', _extra1499 or None)
        return 0, 0, 0.0

    # Track all segment layer modifications for file output
    all_segment_modifications = []
    all_swap_segments = []  # new copper from swap via-reuse connectors (#340)
    # Track all vias added during stub layer swapping
    all_swap_vias = []
    # Track total number of layer swaps applied
    total_layer_swaps = 0

    # #498 / #530: the board's .kicad_dru layer rules and design-rules table,
    # installed engine-side so the GUI inherits them with no wiring (see
    # kicad_dru.install_layer_clearances). Installed BEFORE the swap passes
    # below (#1132), as route_diff does: their admission checks price pairs
    # through the layer rules and their via-shrink ladders read the rule
    # minimums (config.rule_floors). The track rules (#735) are installed
    # here for the swap passes over the nets this call routes, and again over
    # the full routed set once it is known (below).
    from kicad_dru import install_layer_clearances, install_track_clearances
    install_layer_clearances(config, layer_clearances, input_file, pcb_data,
                             net_keepouts=True)
    install_track_clearances(config, track_clearances, input_file, pcb_data,
                             routed_net_ids=[nid for _, nid in net_ids],
                             scoped_rules=scoped_clearance_rules)
    if final_reconcile and getattr(config, 'scoped_clearance', None) is not None:
        # A pairwise scoped rule prices each obstacle at the widest clearance
        # ANY routed net needs against it, so one call routing both groups it
        # keeps apart walls in nets the rule does not bind. Said once, at the
        # top-level call (its nested sub-runs route a subset it chose).
        _warn_mixed_route_groups(pcb_data, input_file, [nid for _, nid in net_ids])
    # Net-filtered keep-outs: the board's .kicad_dru `disallow` rules on a
    # named rule area, derived with config.rules just above (net_keepouts.
    # derive_area_keepouts) and stamped per net while a bound net routes.
    # Set on EVERY run -- the GUI hands each run the same PCBData, so a board
    # whose rule is gone must not keep the last run's regions. A nested
    # sub-run takes its parent's resolved list, as it takes the #498 map: the
    # output's .kicad_dru does not exist yet mid-run.
    # (But for the ways held free to a converter's coil: what is still open when
    # this run's own routing is done may take one, a thin switch node being the
    # lesser harm.)
    from net_keepouts import attach as _nk_attach, graded as _nk_graded, handed_on as _nk_handed_on
    _nk_attach(pcb_data, net_keepouts if net_keepouts is not None
               else getattr(getattr(config, 'rules', None), 'net_keepouts', None))
    _reconcile_kwargs['net_keepouts'] = _nk_handed_on(pcb_data)
    # #1678 / #1676: a nested run reads the output, whose .kicad_dru sibling
    # does not exist yet, so it carries what this run resolved.
    if edge_floors is not None:
        config.edge_floors = edge_floors
    if rule_via_floors is not None:
        from fab_tiers import set_rule_via_floors as _srvf
        _srvf(rule_via_floors)
    _reconcile_kwargs['edge_floors'] = getattr(config, 'edge_floors', None)
    _reconcile_kwargs['board_edge_clearance'] = config.board_edge_clearance
    from fab_tiers import get_rule_via_floors as _grvf
    _reconcile_kwargs['rule_via_floors'] = _grvf()

    # Apply target swaps for single-ended swappable-nets
    single_ended_target_swaps: Dict[str, str] = {}
    single_ended_target_swap_info: List[Dict] = []
    boundary_debug_labels: List[Dict] = []  # Debug labels for boundary positions
    if swappable_net_patterns:
        from target_swap import apply_single_ended_target_swaps, summarize_target_swaps

        # Find matching single-ended nets. A target swap relabels the copper
        # at the swapped targets to the other net, so a net with KiCad-locked
        # copper never takes part (#521: no override, #1261).
        swappable_se_nets = find_single_ended_nets(
            pcb_data,
            swappable_net_patterns,
            exclude_net_ids=set()
        )
        from protected_nets import locked_net_names
        _locked_names = locked_net_names(pcb_data)
        _locked_swap = sorted(n for n, _ in swappable_se_nets
                              if n in _locked_names)
        if _locked_swap:
            print(f"  {len(_locked_swap)} KiCad-locked net(s) excluded from "
                  f"--swappable-nets: {', '.join(_locked_swap[:6])}"
                  f"{', ...' if len(_locked_swap) > 6 else ''}")
            swappable_se_nets = [(n, i) for n, i in swappable_se_nets
                                 if n not in _locked_names]

        if len(swappable_se_nets) >= 2:
            print(f"\nAnalyzing target swaps for {len(swappable_se_nets)} single-ended net(s)...")
            single_ended_target_swaps, single_ended_target_swap_info = apply_single_ended_target_swaps(
                pcb_data, swappable_se_nets, config,
                lambda net_id: get_net_endpoints(pcb_data, net_id, config),
                use_boundary_ordering=mps_unroll
            )

    # Single-ended layer swap optimization (before MPS ordering)
    all_stubs_by_layer = {}
    stub_endpoints_by_layer = {}
    if enable_layer_switch and net_ids:
        total_layer_swaps += apply_single_ended_layer_swaps(
            pcb_data, config, net_ids,
            can_swap_to_top_layer, all_segment_modifications, all_swap_vias,
            verbose=verbose, all_swap_segments=all_swap_segments
        )
        # NOTE: apply_stub_layer_switch already appends each swap via to
        # pcb_data.vias itself -- re-appending all_swap_vias here put every
        # pad swap via on the board TWICE (double obstacle stamp, and the
        # board carried one more via than the written file; found by the
        # FILE_LEDGER audit on ottercast AP_WAKE_BT et al).

    # Skip (and loudly list) nets with <2 pads -- unroutable, and attempting
    # them wastes the router/ordering. Do this BEFORE ordering so MPS never
    # sees them.
    net_ids = filter_routable_nets(pcb_data, net_ids)

    # Apply net ordering strategy
    if ordering_strategy == "mps":
        net_ids, mps_layer_swaps = order_nets_mps(
            pcb_data=pcb_data,
            net_ids=net_ids,
            diff_pairs={},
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

    # #472 direct-first ordering (KICAD_DIRECT_FIRST=0 disables): nets with a
    # BARE BGA ball (>=2 pads, no attached copper -- the fanout-deferred
    # direct-route class) move to the FRONT of the order, keeping relative
    # order within each partition. Their short natural surface lanes get
    # claimed before the long nets and bus corridors contend for the same
    # space (the human's sequence: nearby connections first). Inert on
    # boards with no bare balls -- stubs/vias at every ball leave the order
    # untouched. Board-state-driven and engine-level (GUI parity).
    _direct_front_ids: set = set()  # captured for the #589 plan reorder
    if net_ids and env_knobs.DIRECT_FIRST:
        _bga_refs = set()
        from kicad_parser import find_components_by_type
        _sel_set = {nid for _nm, nid in net_ids}
        _pts_by = {}
        for _s in pcb_data.segments:
            if _s.net_id in _sel_set:
                _pts_by.setdefault(_s.net_id, []).append((_s.start_x, _s.start_y))
                _pts_by[_s.net_id].append((_s.end_x, _s.end_y))
        for _v in pcb_data.vias:
            if _v.net_id in _sel_set:
                _pts_by.setdefault(_v.net_id, []).append((_v.x, _v.y))
        _direct_ids = set()
        for _fp in find_components_by_type(pcb_data, 'BGA'):
            for _p in _fp.pads:
                if (_p.net_id in _sel_set and not _p.drill
                        and len(pcb_data.pads_by_net.get(_p.net_id, [])) >= 2
                        and not any(abs(_x - _p.global_x) < 0.05
                                    and abs(_y - _p.global_y) < 0.05
                                    for (_x, _y) in _pts_by.get(_p.net_id, ()))):
                    _direct_ids.add(_p.net_id)
        # BIG nets are NOT promoted. Direct-first exists to let short natural
        # surface lanes get claimed early, but a big power rail has the most BGA
        # balls, so the rule front-loads exactly the most expensive nets on the
        # board -- and everything routed afterwards then rips them. Measured on
        # muzy_zynq2: +1V8/+3V3/+1V0 were routed #1/#2/#3 of 136 and ripped
        # 26/47/12 times each afterwards, with +3V3 alone accounting for 17115 of
        # the board's 42447 torn segments (40% of ALL destroyed copper). +5V, the
        # one big rail that landed late (#131), was ripped only 7 times.
        # Threshold is a MULTIPLE OF THE BOARD'S MEDIAN net cost, not an absolute
        # value: span is in mm, so an absolute cut-off does not port between a
        # 20mm module and a 200mm backplane. KICAD_BIG_NET_FACTOR=0 disables.
        _big_ids = set()
        if _direct_ids:
            from net_cost import net_cost, big_net_threshold
            _th = big_net_threshold(pcb_data, [nid for _nm, nid in net_ids])
            if _th > 0:
                _big_ids = {nid for nid in _direct_ids
                            if net_cost(pcb_data, nid) > _th}
                _direct_ids = _direct_ids - _big_ids
        if _direct_ids:
            _front = [t for t in net_ids if t[1] in _direct_ids]
            _rest = [t for t in net_ids if t[1] not in _direct_ids]
            net_ids = _front + _rest
            _direct_front_ids = set(_direct_ids)
            print(f"Direct-first ordering (#472): {len(_front)} bare-ball "
                  f"net(s) moved to the front: "
                  f"{', '.join(nm for nm, _ in _front[:8])}"
                  f"{', ...' if len(_front) > 8 else ''}")
        if _big_ids:
            _names = [nm for nm, nid in net_ids if nid in _big_ids]
            print(f"  ({len(_big_ids)} BIG net(s) held OUT of direct-first to cut "
                  f"rip churn: {', '.join(_names[:6])}"
                  f"{', ...' if len(_names) > 6 else ''})")

    net_ids = order_pin_joins_last(net_ids)
    # --net-priority: highest first, the strategy's order kept within a level
    from net_ordering import order_by_priority
    net_ids = order_by_priority(net_ids, config.net_priorities)

    # All nets are single-ended in this tool
    single_ended_nets = net_ids
    total_routes = len(single_ended_nets)

    # Generate stub position labels for single-ended nets (when debug_lines enabled)
    if debug_lines and single_ended_nets:
        from target_swap import generate_single_ended_debug_labels
        stub_labels = generate_single_ended_debug_labels(
            pcb_data, single_ended_nets,
            lambda net_id: get_net_endpoints(pcb_data, net_id, config),
            use_mps_ordering=mps_unroll
        )
        if stub_labels:
            print(f"Generated {len(stub_labels)} stub position labels for single-ended nets")
            boundary_debug_labels.extend(stub_labels)

    results = []
    pad_swaps = []  # List of (pad1, pad2) tuples for nets that need swapping
    successful = 0
    failed = 0
    total_time = 0
    total_iterations = 0
    # Note: all_swap_vias is initialized at line 476 and populated during layer swaps

    # Skip routing if requested - just write output with swaps and debug info
    if skip_routing:
        print(f"\n--skip-routing: Skipping actual routing of {total_routes} items")
        print("Writing output file with swaps and debug labels only...")
        # Clear the lists so routing loops don't execute
        single_ended_nets = []
    else:
        print(f"\nRouting {total_routes} single-ended net(s)...")
        print("=" * 60)

    # #1842: a via-span step's escapes -- a via of the span at each surface
    # pad -- laid BEFORE the base map build, so every later map sees the
    # copper
    _escape1842 = None
    if config.via_span and via_span_escape in ('route', 'only'):
        from via_span import escape_pads as _escape_pads1842
        _escape1842 = _escape_pads1842(pcb_data, config, list(single_ended_nets),
                                       all_swap_vias, all_swap_segments, verbose=verbose)
        if via_span_escape == 'only':
            print("  --via-span-escape only: the escapes are laid and nothing is routed")
            del net_ids[:]
            del single_ended_nets[:]

    # Build base obstacle map once (excludes all nets we're routing)
    all_net_ids_to_route = [nid for _, nid in net_ids]
    if _recorded:
        # (one that only a rip could make this run lay)
        from impedance import lying_wider
        for _nid in lying_wider(_recorded, pcb_data.segments,
                                sorted(set(_recorded) - set(all_net_ids_to_route))):
            del _recorded[_nid]
            config.net_layer_widths.pop(_nid, None)

    # Issue #103: pre-existing routed nets matching --rip-existing-nets become
    # ELIGIBLE for rip-up when blocking analysis names them. Their copper is
    # excluded from the static base map and registered like in-process routed
    # nets (per-net obstacles + routed_results), so the normal rip/re-route/
    # restore machinery applies. Without this, tracks committed by a previous
    # run are unrippable and every rechained retry dies with
    # 'no rippable blockers found'.
    existing_rippable: List[int] = []
    if rip_existing_nets:
        from net_queries import matches_net_filter, board_net_names
        _bn_rip = board_net_names(pcb_data)     # (a literal names the net it is: named_net)
        to_route_set = set(all_net_ids_to_route)
        # A TEARDROP zone is routing output on a signal net, not a pour: a
        # teardropped net stays rip-eligible (`pour_zones`, #1164).
        from kicad_parser import plane_net_ids
        zone_net_ids = plane_net_ids(pcb_data)
        seg_net_ids = {s.net_id for s in pcb_data.segments}
        for nid in sorted(seg_net_ids):
            if nid == 0 or nid in to_route_set:
                continue
            if nid in zone_net_ids:
                continue  # plane nets belong to route_planes, not rip-up
            net = pcb_data.nets.get(nid)
            if not net or not net.name:
                continue
            if matches_net_filter(net.name, rip_existing_nets, _bn_rip):
                existing_rippable.append(nid)
        # #521: protected nets (length-matched groups, routed diff pairs --
        # recorded in the sibling .kicad_pro by the step that made them) are
        # excluded from COLLATERAL rips. Naming a net exactly (no glob) in
        # --rip-existing-nets or --nets is the deliberate override. Nets with
        # KiCad-LOCKED copper are excluded unconditionally (no override).
        if existing_rippable:
            from protected_nets import (protection_map, filter_rippable_names,
                                        stash_rip_overrides, rip_override_names)
            _prot = protection_map(pcb_data, input_file)
            # Override source: the RAW --nets patterns when main() passed
            # them -- expansion turns a glob into exact names, which made
            # any glob-selected protected net "exactly named" here (#521's
            # override is deliberately no-glob; found by the force-reroute
            # test). rip_existing_nets is never expanded, so it stays as-is.
            _rip_overrides = (list(rip_existing_nets)
                              + list(net_name_patterns
                                     if net_name_patterns is not None
                                     else (net_names or []))
                              # #1395: overrides an enclosing step stashed on
                              # this pcb_data (a nested sub-run is passed none
                              # of the patterns itself)
                              + sorted(rip_override_names(pcb_data)))
            # Run-6 z2 fix: stash for the in-run ladders too.
            stash_rip_overrides(pcb_data, _rip_overrides)
            if _prot:
                _keep = set(filter_rippable_names(
                    [pcb_data.nets[n].name for n in existing_rippable], _prot,
                    override_patterns=_rip_overrides,
                    context="--rip-existing-nets", known_names=_bn_rip))
                existing_rippable = [n for n in existing_rippable
                                     if pcb_data.nets[n].name in _keep]
        existing_rippable = _drop_widening_rip_candidates(
            config, pcb_data, all_net_ids_to_route, existing_rippable,
            net_clearances, '--rip-existing-nets')
        if existing_rippable:
            names = [pcb_data.nets[n].name for n in existing_rippable[:6]]
            print(f"{len(existing_rippable)} pre-existing net(s) eligible for rip-up: "
                  f"{', '.join(names)}{'...' if len(existing_rippable) > 6 else ''}")
            # A ripped-existing net's copper is this run's responsibility from
            # here on: include it in the cleanup/strip scope so the #220 stale
            # input-copper strip (and dead-end/cycle sweeps) cover it. Without
            # this a rerouted +3.3V shipped BOTH its original copper (crossing
            # nets routed through the vacated corridor) and its reroute (#300
            # follow-up, rp2350_dev GPIO4).
            sweep_scope_ids |= set(existing_rippable)
            # #513 item 5: a ripped-existing net re-routes at THIS invocation's
            # width resolution, silently dropping e.g. a 1.5mm power width to
            # the 0.25 default when the retry omitted --power-nets (nascom VCC;
            # check_connected doesn't check width, so nothing caught it).
            # Preserve each rippable net's routed width: inject its
            # dominant-by-length input width into the per-net width map when it
            # is wider than what this run would use. An explicit --power-nets
            # entry for the net still wins (priority 1 in get_net_track_width).
            from routing_common import dominant_net_widths
            _in_widths = dominant_net_widths(pcb_data.segments)
            for _rid in existing_rippable:
                _w_in = _in_widths.get(_rid, 0.0)
                if _w_in <= 0 or _rid in _recorded:     # (at its ohms: a width for each layer)
                    continue
                if _rid in (getattr(config, 'power_net_widths', None) or {}):
                    continue  # explicit override this run wins
                _w_now = config.get_net_track_width(_rid, config.layers[0])
                if _w_in > _w_now + 1e-6:
                    if config.net_track_widths is None:
                        config.net_track_widths = {}
                    config.net_track_widths[_rid] = _w_in
                    _rn = pcb_data.nets[_rid].name if _rid in pcb_data.nets else _rid
                    print(f"  Preserving routed width {_w_in}mm of rippable "
                          f"existing net {_rn} (this run would re-route it at "
                          f"{_w_now}mm; pass --power-nets/--power-nets-widths "
                          f"to override)")
    # #513 item 5, --force-reroute edition: a force-ripped net replans at THIS
    # invocation's width resolution; preserve its routed width the same way.
    # Its input segments are already stripped from pcb_data, so source the
    # dominant width from the force_ripped stash.
    if force_ripped:
        from routing_common import dominant_net_widths as _dnw_fr
        _fr_widths = _dnw_fr([s for _segs, _ in force_ripped.values()
                              for s in _segs])
        for _rid, _w_in in _fr_widths.items():
            if _w_in <= 0 or _rid in _recorded:
                continue
            if _rid in (getattr(config, 'power_net_widths', None) or {}):
                continue  # explicit override this run wins
            _w_now = config.get_net_track_width(_rid, config.layers[0])
            if _w_in > _w_now + 1e-6:
                if config.net_track_widths is None:
                    config.net_track_widths = {}
                config.net_track_widths[_rid] = _w_in
                _rn = pcb_data.nets[_rid].name if _rid in pcb_data.nets else _rid
                print(f"  Preserving routed width {_w_in}mm of force-rerouted "
                      f"net {_rn} (this run would re-route it at {_w_now}mm; "
                      f"pass --power-nets/--power-nets-widths to override)")
    upto(progress_callback, 0.55)
    if progress_callback:
        progress_callback(0, 0, "Building base obstacle map...")
    print("Building base obstacle map...")
    base_start = time.time()

    # Tap relocation (#424): zone-backed plane nets become base-map-excluded
    # and per-net cached so single-tap surgery is exact whole-net cache
    # recompute (ref-count-balanced by construction); deliberately NOT in
    # routed_results, so the whole-net rip ladder can never name them.
    relocatable_plane_ids = []
    from tap_relocation import tap_relocation_enabled as _tap_reloc_on
    if _tap_reloc_on():
        _zone_nids = {z.net_id for z in pour_zones(pcb_data.zones) if z.net_id > 0}
        relocatable_plane_ids = sorted(
            n for n in _zone_nids
            if n not in all_net_ids_to_route and n not in existing_rippable
            and n in pcb_data.nets)
        if relocatable_plane_ids:
            print(f"Tap relocation armed: {len(relocatable_plane_ids)} plane "
                  f"net(s) cached for single-tap surgery")
    # Base-map-excluded, so the from-base obstacle builders must add these
    # nets' copper back themselves (routing_context._relocation_plane_ids).
    pcb_data._tap_relocation_plane_ids = tuple(relocatable_plane_ids)
    # Main-pass rip candidacy for PRE-EXISTING nets (0805, design intent):
    # a blocker routed by an EARLIER chain step used to be visible only as a
    # text hint ("the blocking copper belongs to N pre-existing net(s) ...")
    # while the run died with 'no rippable blockers found' -- even when the
    # blocker was one cell of an ordinary unprotected signal net. Plain
    # pre-existing nets are fair game: register them exactly like
    # --rip-existing-nets matches (base-map exclusion + per-net cache +
    # routed_results entry, #103), so every rip ladder (SE loop, reroute
    # loop, diff loop, Phase 3) can name and rip them, WITH the same custody
    # -- a ripped victim is queued for reroute this run and its original
    # copper is restored if the reroute fails. Guards:
    #   - never #521-protected or KiCad-locked (filter_rippable_names; the
    #     override stays "exact name in --nets/--rip-existing-nets"),
    #   - never '!'-negated in the caller's --nets patterns,
    #   - never plane/zone-backed nets (planes belong to route_planes),
    #   - small nets only (<= 30 segments and <= 6 vias): rip surgery,
    #     not bulldozing a bus,
    #   - never a net whose CLASS clearance would RAISE the cross-class
    #     routing floor (set_net_clearances computes the floor over the
    #     base-map exclusions; auto-candidates must not change routing on
    #     multi-class boards when nothing gets ripped).
    # Engine-side (batch_route internals), so CLI and GUI inherit it with no
    # new flag or control; KICAD_RIP_PREEXISTING=0 is the kill switch.
    # rip_preexisting=False comes from the RECONCILE SUB-RUN: candidacy is
    # only legal in a run whose victims a reconcile can catch, and the
    # sub-run has none (final_reconcile=False, the recursion guard) -- its
    # unrecoverable victims were term3_ecp5's +1V1//PF37+//PE26+ opens.
    # The sub-run falls back to hinted #103 authority only (explicitly
    # ripped nets join its routing scope as first-class targets).
    # So EVERY run without a final reconciliation of its own takes no
    # candidate unless its caller says so. (Its casualty reconcile still
    # runs, but only puts a victim's copper back where it is still clear,
    # else keeps a stub; the reconciliation's retries are what it lacks.)
    # The plane repair's sub-runs (a tap's immediate
    # reconnect, the end-of-run reconnect, a region join's strap) pass
    # final_reconcile=False too, and one of them -- reconnecting the net a
    # supply pad's via had taken up -- took up a third net's escape and left
    # it a stub: the tap stood, counted as one net routed again, and the
    # third net shipped open.
    if (rip_preexisting
            if rip_preexisting is not None
            else final_reconcile and os.environ.get('KICAD_RIP_PREEXISTING', '1') != '0'):
        from net_queries import split_net_patterns, net_pattern_matches, board_net_names
        _pe_names = board_net_names(pcb_data)   # (a literal names the net it is: named_net)
        _pe_to_route = set(all_net_ids_to_route)
        from kicad_parser import plane_net_ids
        _pe_zone_nids = plane_net_ids(pcb_data)
        _pe_seen = set(existing_rippable)
        _pe_seg_count: Dict[int, int] = {}
        for _s in pcb_data.segments:
            _pe_seg_count[_s.net_id] = _pe_seg_count.get(_s.net_id, 0) + 1
        _pe_via_count: Dict[int, int] = {}
        for _v in pcb_data.vias:
            _pe_via_count[_v.net_id] = _pe_via_count.get(_v.net_id, 0) + 1
        _pe_caller_pats = list(net_name_patterns if net_name_patterns is not None
                               else (net_names or []))
        # #1621: and the nets an ENCLOSING step negated (a plane-finalize
        # reconnect sub-run is handed only the nets it reroutes)
        from protected_nets import hands_off_names as _pe_hands_off
        _pe_off = _pe_hands_off(pcb_data)
        _pe_auto: List[int] = []
        for _nid in sorted(_pe_seg_count):
            if (_nid == 0 or _nid in _pe_to_route or _nid in _pe_seen
                    or _nid in _pe_zone_nids):
                continue
            _pe_net = pcb_data.nets.get(_nid)
            if not _pe_net or not _pe_net.name:
                continue
            if _pe_seg_count[_nid] > 30 or _pe_via_count.get(_nid, 0) > 6:
                continue
            # '!'-negated in the caller's --nets = an explicit hands-off
            # (split_net_patterns keeps active-low literals like '!RESET'
            # selectable by name, so those don't read as negations here).
            _, _pe_exc = split_net_patterns(_pe_caller_pats, {_pe_net.name})
            if (_pe_net.name in _pe_off
                    or any(net_pattern_matches(_pe_net.name, _p, _pe_names) for _p in _pe_exc)):
                continue
            _pe_auto.append(_nid)
        if _pe_auto:
            from protected_nets import (protection_map, filter_rippable_names,
                                        rip_override_names)
            _pe_prot = protection_map(pcb_data, input_file)
            if _pe_prot:
                # + the overrides an enclosing step stashed on this pcb_data
                # (#1395): a nested sub-run is handed neither --nets nor
                # --rip-existing-nets, but the board it runs on remembers
                # which nets the operator named exactly.
                _pe_keep = set(filter_rippable_names(
                    [pcb_data.nets[n].name for n in _pe_auto], _pe_prot,
                    override_patterns=(list(rip_existing_nets or [])
                                       + _pe_caller_pats
                                       + sorted(rip_override_names(pcb_data))),
                    context="pre-existing rip candidacy",
                    known_names=_pe_names))
                _pe_auto = [n for n in _pe_auto
                            if pcb_data.nets[n].name in _pe_keep]
        if _pe_auto and net_clearances:
            _pe_floor0_ids = (all_net_ids_to_route + existing_rippable
                              + relocatable_plane_ids)
            _pe_floor0 = max([config.clearance]
                             + [net_clearances[n] for n in _pe_floor0_ids
                                if n in net_clearances])
            _pe_auto = [n for n in _pe_auto
                        if net_clearances.get(n, 0.0) <= _pe_floor0 + 1e-12]
        # The same for a scoped .kicad_dru rule (#1491).
        _pe_auto = _drop_widening_rip_candidates(
            config, pcb_data, all_net_ids_to_route + existing_rippable
            + relocatable_plane_ids, _pe_auto, net_clearances, 'pre-existing')
        if _pe_auto:
            print(f"{len(_pe_auto)} unprotected pre-existing net(s) registered "
                  f"as main-pass rip candidates (<=30 seg/<=6 via, "
                  f"custody-backed; KICAD_RIP_PREEXISTING=0 disables)")
            # #513 item 5 parity with --rip-existing-nets: a ripped victim
            # re-routes at THIS invocation's width resolution -- preserve its
            # routed width so a wide power stub cannot reroute thin. (Silent
            # per-net: with board-wide candidacy the per-net print would be
            # noise; an explicit --power-nets entry still wins.)
            from routing_common import dominant_net_widths as _pe_dnw
            _pe_widths = _pe_dnw(pcb_data.segments)
            for _nid in _pe_auto:
                _w_in = _pe_widths.get(_nid, 0.0)
                if (_w_in <= 0 or _nid in _recorded
                        or _nid in (getattr(config, 'power_net_widths', None) or {})):
                    continue
                _w_now = config.get_net_track_width(_nid, config.layers[0])
                if _w_in > _w_now + 1e-6:
                    if config.net_track_widths is None:
                        config.net_track_widths = {}
                    config.net_track_widths[_nid] = _w_in
            existing_rippable.extend(_pe_auto)
    # A net this run's plan routed (plan_together.KEPT) is no rip candidate of a lap of the same run: the plan is one
    # consistent set, and a lap that takes one net of it apart trades a joined net for another.
    if existing_rippable and 'plan_together' in sys.modules:
        _kept_pt = sys.modules['plan_together'].KEPT
        if _kept_pt:
            existing_rippable = [n for n in existing_rippable
                                 if not (n in pcb_data.nets and pcb_data.nets[n].name in _kept_pt)]
    # #1156: this run's rip authority over pre-existing copper (--rip-existing-
    # nets matches plus the automatic candidacy above), for the blocker hint:
    # it used to tell the agent to grant --rip-existing-nets for nets this
    # same run had already ripped. A run ledger (RUN_LEDGERS), unioned so a
    # nested sub-run adds to the outer run's set instead of replacing it.
    pcb_data._rip_authority_ids = (
        set(getattr(pcb_data, '_rip_authority_ids', None) or ())
        | set(existing_rippable))
    base_map_exclusions = all_net_ids_to_route + existing_rippable + relocatable_plane_ids
    # Cross-class clearance: install the per-net class map + routing-side floor on
    # config so BOTH the base map and every incremental in-run obstacle stamper
    # price foreign copper at KiCad's pairwise max(classA, classB). The floor is
    # computed over the ROUTED nets (== base map's nets_to_route) so the base map
    # and the incremental stampers agree: the least of their classes', the rest
    # closed to each net while it routes. Inert when net_clearances is empty.
    config.set_net_clearances(net_clearances, base_map_exclusions, net_by_net=True)
    # Track-scoped .kicad_dru rules (#735), re-installed over the full routed
    # set (raise-only on seg-vs-seg stamps; the layer rules went in before
    # the swap passes, above).
    install_track_clearances(config, track_clearances, input_file, pcb_data,
                             routed_net_ids=base_map_exclusions,
                             scoped_rules=scoped_clearance_rules)
    # #1260: a pour island of a zone net outside this run that no routed net
    # has a terminal inside can only be CUT by this run (nothing here repairs
    # it), so it is an obstacle on every map built from this config. Scope is
    # the nets routed or rippable here -- not base_map_exclusions, whose
    # relocatable_plane_ids hold every zone net for tap surgery. A sub-run
    # inherits the outer run's list (pour_barriers) instead of recomputing it.
    from pour_guard import install_pour_barriers
    _clk.mark("rules, nets and layer setup")
    _pour_guard_report = install_pour_barriers(
        config, pcb_data, all_net_ids_to_route + existing_rippable, net_names,
        given=pour_barriers)
    _clk.mark("pour guard (KiCad zone refill + island scan)")
    _reconcile_kwargs['pour_barriers'] = list(config.pour_barriers)
    # THE SENSING LINES FIRST (sense_lines): the ones by which a chip reads a current over a resistor of a few milliohms, or a voltage at a far place, leave
    # from the resistor's or the net tie's own pad, the two side by side, before anything else takes that ground. Copper of the board from here on, outside
    # any net's result, as a stub's layer-swap via is; one that shares its net with the load is held as a sensing branch (#1279).
    _sensing = []
    if final_reconcile and not skip_routing:
        from sense_lines import lay as _lay_sensing
        _sl_segs, _sl_vias, _sensing = _lay_sensing(pcb_data, config, all_net_ids_to_route, net_clearances)
        all_swap_segments.extend(_sl_segs)
        all_swap_vias.extend(_sl_vias)
        if _sensing:
            _clk.mark("sensing lines")
    # The run's nets planned together (plan_together): here, once the run's rules stand -- its
    # clearances above, its guarded pours just now -- since the plan is made on a base obstacle map built as the
    # run's own. Top-level runs only: a lap routes what the run left, on the board the plan's routes already stand on.
    _left_to_finer = 0
    if final_reconcile and env_knobs.PLAN_TOGETHER:
        from plan_together import plan_run
        # (a chip mirrored by one on the other face: one shared via for each net of its bus, laid as the net's own copper for the plan to
        # start from, and then part of its route)
        from mirror_pads import into_the_plan, lay_mirror_pads
        _shared = lay_mirror_pads(pcb_data, config, [nid for _, nid in single_ended_nets], net_clearances)
        plan_run(pcb_data, config, single_ended_nets, net_clearances=net_clearances,
                 tap_ids=list(all_net_ids_to_route), progress=progress_callback, cancel_check=cancel_check)
        if _shared[0]:
            into_the_plan(pcb_data, config, *_shared, all_swap_vias, all_swap_segments)
        # The supply pads' vias the plan found with the routes are this run's copper outside any
        # net's result, as a stub's layer-swap via is: laid on the board now -- before the run's maps and its record
        # of the input's copper, so every map holds them and no sync takes them off -- and shipped through the same
        # channel, which the writers of both fronts emit and every removal of the run's own copper reaches.
        _taps_pt = getattr(config, '_planned_taps', None) or ()
        if _taps_pt:
            from pcb_modification import bump_copper_epoch as _bce_pt
            for _r_pt in _taps_pt:
                pcb_data.segments.extend(_r_pt['new_segments'])
                all_swap_segments.extend(_r_pt['new_segments'])
                pcb_data.vias.extend(_r_pt['new_vias'])
                all_swap_vias.extend(_r_pt['new_vias'])
            _bce_pt(pcb_data)
            print(f"Plan: {len(_taps_pt)} supply pad(s) tapped by the plan laid "
                  f"({sum(len(r['new_segments']) for r in _taps_pt)} track(s), "
                  f"{sum(len(r['new_vias']) for r in _taps_pt)} via(s))", flush=True)
        # A route the plan kept as far as it reaches (plan_together, `_planned_parts`) is its net's copper from here
        # on: laid as the supply pads' vias are, before the run's maps and its record of the input's copper, and
        # shipped through the same channel. The run's search finishes the net from it at its turn, first among the
        # nets searched, and no later net of the run rips it (single_ended_loop).
        _parts_pt = getattr(config, '_planned_parts', None) or {}
        if _parts_pt:
            from pcb_modification import bump_copper_epoch as _bce_pp
            for _r_pp in _parts_pt.values():
                pcb_data.segments.extend(_r_pp['new_segments'])
                all_swap_segments.extend(_r_pp['new_segments'])
                pcb_data.vias.extend(_r_pp['new_vias'])
                all_swap_vias.extend(_r_pp['new_vias'])
            _bce_pp(pcb_data)
            print(f"Plan: {len(_parts_pt)} route(s) kept as far as they reach laid "
                  f"({sum(len(r['new_segments']) for r in _parts_pt.values())} track(s), "
                  f"{sum(len(r['new_vias']) for r in _parts_pt.values())} via(s))", flush=True)
        # A pass that one at finer sizes follows, and whose plan leaves many nets without a route: what the plan has is
        # laid, each of the others asked once, and the rest is the finer sizes' (env_knobs.PLAN_LEAVES). The rescues took
        # three to ten times as long as the plan there, and every net they left was asked for again at the finer sizes.
        if env_knobs.PLAN_LEAVES and not quick:
            _whole_pl = getattr(config, '_planned_routes', None) or {}
            _left_to_finer = sum(nid not in _whole_pl for _, nid in single_ended_nets)
            if leaves_to_finer(_left_to_finer, len(single_ended_nets)):
                quick = config.quick = 1
                print(f"Plan: {_left_to_finer} of {len(single_ended_nets)} net(s) have no whole route at these sizes: this run lays "
                      f"what the plan has and asks once for the others, which are left to the finer sizes", flush=True)
            else:
                _left_to_finer = 0
        # The nets the plan found no way of their own for at the run's grid: asked at the rescue's finer grid and floor
        # sizes NOW, among the plan's routes, before any route is laid (net_rescue.route_boxed_first); each it joins
        # is laid with the plan's routes.
        _boxed_pt = getattr(config, '_plan_boxed', None) or ()
        if _boxed_pt and not _left_to_finer:
            from net_rescue import route_boxed_first
            upto(progress_callback, 0.60)
            if progress_callback:
                progress_callback(0, 0, "Asking a finer grid for the nets the plan has no way for...")
            config._planned_routes = {**(getattr(config, '_planned_routes', None) or {}), **route_boxed_first(
                pcb_data, config, list(_boxed_pt), net_clearances=net_clearances,
                keep=getattr(config, '_planned_routes', None) or {}, scope=all_net_ids_to_route)}
    # ...and the out-of-scope zone nets it left crossable (a routed net has a
    # pad inside their pour), whose connectivity the end of the run grades
    # again on the shipped copper. Outermost run only.
    _pour_audit = None
    if final_reconcile and pour_barriers is None:
        from pour_guard import audit_nets as _pa_nets_of, snapshot_copper
        _pa_nets = _pa_nets_of(_pour_guard_report)
        if _pa_nets:
            _pour_audit = (_pa_nets, snapshot_copper(pcb_data))
    # #568: arming is run-scoped and the flag is module-global, so reset it
    # per call -- otherwise one unfrozen-base run would disarm rung-1 legality
    # for every later run in the same process (the GUI's whole session).
    try:
        from obstacle_cache import set_rung_unsafe as _rearm
        _rearm(bool(getattr(pcb_data, '_via_rung_unsafe', False)))
    except Exception:
        pass
    # Carry the RESOLVED map into the end-of-run reconciliation kwargs, exactly
    # like board_edge_clearance above: the reconciliation self-invocation reads
    # the OUTPUT file, whose sibling .kicad_dru does not exist yet (main()'s
    # fix_project_for_output copies it after batch_route returns), so its own
    # auto-read would find NOTHING and the sub-run would route blind to the
    # rules (caught by test_dru_layer_clearance_e2e: a reconciliation +3V3 via
    # 0.25mm inside the B.Cu rule against GND).
    _reconcile_kwargs['layer_clearances'] = dict(config.layer_clearances)
    # What this run draws each net with an impedance at, layer by layer. Handed
    # --impedance itself, a sub-run drew the ripped nets it had to name at
    # these ohms, one with others of its own among them, and recorded that.
    _reconcile_kwargs.update(
        impedance=None, impedance_declare_only=False, coplanar_gap=0.0, coplanar_nets=None,
        impedance_widths={
            pcb_data.nets[_nid].name: {_l: config.get_net_track_width(_nid, _l)
                                       for _l in config.layers}
            for _nid in (_recorded if impedance is None else {*_recorded, *_by_ohms})
            if _nid in pcb_data.nets and _nid not in (config.power_net_widths or {})})
    # #581: same reasoning -- the reconciliation sub-run reads the OUTPUT file
    # whose .kicad_pro record does not exist yet mid-run; forward the resolved
    # value (None keeps the sub-run's own auto-read for the inactive case).
    if config.same_net_pad_clearance > 0:
        _reconcile_kwargs['same_net_pad_clearance'] = config.same_net_pad_clearance
    _reconcile_kwargs['track_clearances'] = dict(config.track_clearances)
    # #1602: and the class/type-scoped rules (#1491), which the forwarded
    # track map above used to switch off in the sub-run: a lap then routed a
    # net through the gap a scoped rule had closed to this pass.
    _reconcile_kwargs['scoped_clearance_rules'] = _scoped_rules_of(config)
    # #1842: under a via span the builders read the board without the copper
    # outside the span
    from via_span import obstacle_board as _obstacle_board1842
    _obs_pcb = _obstacle_board1842(pcb_data, config)
    upto(progress_callback, 0.62)
    base_obstacles = build_base_obstacle_map(
        _obs_pcb, config, base_map_exclusions,
        net_clearances=net_clearances,
        # #422: base holds only permanent copper/geometry (target + rippable
        # nets live in the per-net caches on a CLONE); stamp it straight into
        # the static keep-out bitmap so the working clone carries it as bits.
        static_base=True,
        # #556: sub-phase progress so the GUI bar moves during the build
        progress_callback=progress_callback)

    base_elapsed = time.time() - base_start
    print(f"Base obstacle map built in {base_elapsed:.2f}s")
    _clk.mark("base obstacle map")
    if debug_memory:
        mem_after_base = get_process_memory_mb()
        print(format_memory_stats("After base obstacle map", mem_after_base, mem_after_base - mem_start))

    # Save original (pre-routing) segment signatures to preserve stubs during sync
    # We use object identity since segments are mutable and could be duplicated
    # Keep the objects alive alongside the id set: recycled ids of GC'd
    # originals otherwise alias NEW segments during sync (see route_diff, #195).
    _original_segments_keepalive = list(pcb_data.segments)
    original_segment_ids = set(id(s) for s in _original_segments_keepalive)
    # #874: vias need the same snapshot, for the same reason -- sync must be
    # able to tell an input-file via from a superseded routed one.
    _original_vias_keepalive = list(pcb_data.vias)
    original_via_ids = set(id(v) for v in _original_vias_keepalive)

    # Get unrouted nets for stub proximity costs
    # Use sorted list for deterministic iteration order
    if minimal_obstacle_cache:
        # Only consider nets we're routing (faster for re-routing a few nets)
        all_unrouted_net_ids = sorted(all_net_ids_to_route)
        print(f"Using minimal obstacle cache for {len(all_unrouted_net_ids)} nets being routed")
    else:
        # All unrouted nets in the PCB (full analysis for stub proximity)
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

    # Pre-compute net obstacles for caching (speeds up per-route setup)
    if progress_callback:
        progress_callback(0, 0, "Pre-computing net obstacle cache...")
    print("Pre-computing net obstacle cache...")
    cache_start = time.time()
    net_obstacles_cache = precompute_all_net_obstacles(
        _obs_pcb, list(all_unrouted_net_ids), config,
        extra_clearance=0.0, diagonal_margin=defaults.DIAGONAL_MARGIN
    )
    # Rippable pre-existing nets need cache entries too: the working obstacle
    # map is base + cache, and their copper was excluded from base (issue #103).
    if existing_rippable or relocatable_plane_ids:
        from obstacle_cache import precompute_net_obstacles
        for nid in existing_rippable + relocatable_plane_ids:
            net_obstacles_cache[nid] = precompute_net_obstacles(
                _obs_pcb, nid, config, extra_clearance=0.0, diagonal_margin=defaults.DIAGONAL_MARGIN)

    cache_time = time.time() - cache_start
    print(f"Net obstacle cache built in {cache_time:.2f}s ({len(net_obstacles_cache)} nets)")
    _clk.mark("net obstacle cache")
    if debug_memory:
        mem_after_cache = get_process_memory_mb()
        cache_size = estimate_net_obstacles_cache_mb(net_obstacles_cache)
        print(format_memory_stats("After net obstacles cache", mem_after_cache, mem_after_cache - mem_start))
        print(f"[MEMORY]   Cache estimated size: {cache_size:.1f} MB for {len(net_obstacles_cache)} nets")

    # Build working obstacle map (base + all nets) for incremental updates
    # Uses reference counting in Rust to correctly handle cells blocked by multiple nets
    if progress_callback:
        progress_callback(0, 0, "Building working obstacle map...")
    working_obstacles = build_working_obstacle_map(base_obstacles, net_obstacles_cache)
    # Shrink internal allocations to reduce memory footprint
    working_obstacles.shrink_to_fit()
    if debug_memory:
        mem_after_working = get_process_memory_mb()
        print(format_memory_stats("After working obstacle map", mem_after_working, mem_after_working - mem_start))

    # KICAD_ROUTE_TRACE=1: record the copper as it is laid, ripped and
    # restored, for route_movie.py (written beside the output at the end)
    from route_trace import attach as _attach_route_trace, planned as _trace_planned
    _attach_route_trace(pcb_data, output_file)
    # ...the copper the run's plan laid above among it, before any net's own
    _trace_planned(pcb_data, [*(getattr(config, '_planned_taps', None) or ()),
                              *(getattr(config, '_planned_parts', None) or {}).values()])

    # Create routing state object to hold all shared state
    state = create_routing_state(
        pcb_data=pcb_data,
        config=config,
        all_net_ids_to_route=all_net_ids_to_route,
        base_obstacles=base_obstacles,
        diff_pair_base_obstacles=None,  # Not used for single-ended
        diff_pair_extra_clearance=0.0,
        gnd_net_id=None,  # Not used for single-ended
        all_unrouted_net_ids=all_unrouted_net_ids,
        total_routes=total_routes,
        enable_layer_switch=enable_layer_switch,
        debug_lines=debug_lines,
        target_swaps={},  # Diff pair swaps not used
        target_swap_info=[],
        single_ended_target_swaps=single_ended_target_swaps,
        single_ended_target_swap_info=single_ended_target_swap_info,
        all_segment_modifications=all_segment_modifications,
        all_swap_vias=all_swap_vias,
        all_swap_segments=all_swap_segments,
        total_layer_swaps=total_layer_swaps,
        net_obstacles_cache=net_obstacles_cache,
        working_obstacles=working_obstacles,
        # Latent today (only diff_pair_loop reads state.cancel_check /
        # state.progress_callback, and route_diff passes its own), but the
        # single-ended state carried None while its caller had both in hand --
        # any future consumer would silently be uncancellable and silent.
        cancel_check=cancel_check,
        progress_callback=progress_callback,
    )

    # Create local aliases for frequently-used state fields
    routed_net_ids = state.routed_net_ids
    routed_net_paths = state.routed_net_paths
    routed_results = state.routed_results
    track_proximity_cache = state.track_proximity_cache
    layer_map = state.layer_map

    # #572: exact oracle links -> per-net-id forced edges for the SE loop
    # (and its rip/retry/reroute paths). Malformed entries are dropped, not
    # fatal -- the net then routes the normal (derivation) way.
    if oracle_links:
        _name_to_id572 = {n.name: i for i, n in pcb_data.nets.items()}
        # Two link shapes are not merely useless as forced edges, they are
        # ACTIVELY destructive, because route_oracle_links returns on the
        # first failure and a refused link discards the copper of every link
        # already routed for that net:
        #   * ZERO-LENGTH (A == B). Nothing to route, so the A* reports
        #     success with no copper -- which route_oracle_links must refuse
        #     as the #572 false-weld fingerprint. Measured on storm_tracker's
        #     final oracle payload: 113 of 400 links (62 of +3V3's 87), each
        #     able to abort its net's whole forced-edge list. They arise when
        #     two exact-fill clusters' nearest approach is one point.
        #   * EXACT DUPLICATES. The first copy lands copper; the second
        #     re-routes the now-joined pair, produces zero copper, and hits
        #     the same refusal. 51 of the 400 were duplicate copies.
        # Dropping them here -- the single point where oracle_links_by_net is
        # populated, so every consumer (SE loop, rip/retry, reroute) is
        # covered -- lands in the existing "malformed entries are dropped,
        # not fatal" contract: a net left with no usable link simply routes
        # the normal derivation way. Custody SCOPE is unaffected: the
        # finalize derives it from remaining_links' net names, not from this.
        _seen572 = set()
        _degen572 = _dup572 = 0
        for _ol in oracle_links:
            try:
                _onm, _oa, _ob = _ol[0], tuple(_ol[1]), tuple(_ol[2])
            except (TypeError, ValueError, IndexError):
                continue
            _onid = _name_to_id572.get(_onm)
            if _onid is not None and len(_oa) >= 4 and len(_ob) >= 4:
                # #1279: a link end on a protected sense branch lands on its
                # join pad instead (KiCad's ratsnest does not know the rule).
                from sense_branch import join_link_end as _jle572
                _oa, _ob = (_jle572(pcb_data, _onid, _oa),
                            _jle572(pcb_data, _onid, _ob))
                if abs(_oa[0] - _ob[0]) < 1e-6 \
                        and abs(_oa[1] - _ob[1]) < 1e-6:
                    _degen572 += 1
                    continue
                _k572 = (_onid, round(_oa[0], 3), round(_oa[1], 3), _oa[2],
                         round(_ob[0], 3), round(_ob[1], 3), _ob[2])
                if _k572 in _seen572:
                    _dup572 += 1
                    continue
                _seen572.add(_k572)
                state.oracle_links_by_net.setdefault(_onid, []).append(
                    (_oa, _ob))
        if _degen572 or _dup572:
            print(f"  Oracle forced links (#572): dropped {_degen572} "
                  f"zero-length and {_dup572} duplicate link(s) -- neither "
                  f"can weld copper, and either aborts its net's remaining "
                  f"forced edges")
        if state.oracle_links_by_net:
            print(f"  Oracle forced links (#572): "
                  f"{sum(len(v) for v in state.oracle_links_by_net.values())}"
                  f" exact-fill link(s) on "
                  f"{', '.join(sorted(pcb_data.nets[i].name for i in state.oracle_links_by_net))}"
                  f" -- routing the oracle's own endpoints, not derived ones")

    # #540 item 2: price the outer pass's vacated corridors in every search
    # of this batch. The entries ride the existing ripped-route avoidance
    # dicts (filter_ripped_ghosts -> the composition passes), so per-net maps, rip-up retries and
    # reroute rounds all see them; the owners never route here, so the
    # routed_net_ids skip never drops them and no net repels itself.
    if external_ripped_ghosts and config.ripped_route_avoidance_cost > 0:
        from obstacle_costs import compute_ripped_route_costs as _crrc540
        _gcells = 0
        for _gnid, _gres in sorted(external_ripped_ghosts.items()):
            _glc, _gvp = _crrc540(_gres, config, layer_map)
            if len(_glc):
                state.ripped_route_layer_costs[_gnid] = _glc
                _gcells += len(_glc)
            if _gvp:
                state.ripped_route_via_positions[_gnid] = _gvp
        print(f"  (#540 ghosts: pricing {len(external_ripped_ghosts)} pending "
              f"casualty corridor(s), {_gcells} cost cells at "
              f"{config.ripped_route_avoidance_cost}mm)")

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

    # Congestion-aware soft costs (#424 Phase D): all-layer copper-density
    # field under a second reserved cache key; env-gated (KICAD_CONGESTION_
    # COST=0 default off). Vias in hot cells pay via_proximity_cost x the
    # cell cost via the Rust via branch.
    from congestion_field import register_congestion_field
    register_congestion_field(pcb_data, config, track_proximity_cache)

    # Plane-fragility soft costs (#424 planes-first): near-boundary pour
    # cells (of the EXACT fill when the board file is reachable) cost extra
    # so signals avoid BISECTING a plane at its necks. DEFAULT ON at 2.0
    # mm-equiv (KICAD_PLANE_FRAGILITY_COST=0 reverts); inert on boards
    # with no zones.
    from plane_fragility import register_plane_fragility
    _clk.mark("working map, routing state, proximity costs")
    register_plane_fragility(pcb_data, config, track_proximity_cache)
    _clk.mark("plane fragility field")
    if _pcb_in_memory:
        # The field was rasterized from the FILE's fill (or the live board
        # as the GUI filled it); this run's in-memory copper is newer. Carve
        # it once, so a sub-run prices the necks its parent already made --
        # the CLI's reconcile laps re-read the written board and got this for
        # free, the GUI's were priced on the input fill.
        from plane_fragility import carve_in_memory_copper
        carve_in_memory_copper(config, pcb_data)

    # Congestion v2 (#424): demand/capacity bins + owner terminals; per-net
    # pricing happens at prepare (congestion_field.congestion2_rows).
    # No-op unless KICAD_CONGESTION2_COST > 0.
    from congestion_field import build_congestion2
    config._congestion2 = build_congestion2(pcb_data, config,
                                            list(all_net_ids_to_route))

    # History congestion (#590): fresh per-cell conflict field for this call
    # (rips + failed frontiers bump it; every prepare prices it). Env-gated
    # off by default.
    from history_congestion import reset_history
    reset_history(config)

    # Register rippable pre-existing nets as already-routed (issue #103):
    # blocking analysis iterates routed_net_paths (cells are recomputed from
    # pcb_data, so an empty path is fine), filter_rippable_blockers requires
    # routed_results membership, and rip_up_net removes exactly the
    # 'new_segments'/'new_vias' listed - the net's own file copper here.
    # One bucketing pass, not a per-net scan: main-pass pre-existing rip
    # candidacy can register hundreds of nets, and the old per-net list
    # comprehensions were O(nets x segments).
    _reg_segs: Dict[int, list] = {}
    _reg_vias: Dict[int, list] = {}
    if existing_rippable:
        from kicad_parser import is_immutable_copper as _immutable_reg
        _reg_set = set(existing_rippable)
        for _s in pcb_data.segments:
            # A net-tagged copper graphic is not this net's route: nothing
            # re-lays it and the writer keeps it, so a rip that took it
            # off the board left later routes free to cross copper that ships.
            # Nor is held copper (#1842: a via-span step's hold on an earlier
            # step's escape): the net stays rippable, its held items stay.
            if (_s.net_id in _reg_set and not getattr(_s, 'graphic', False)
                    and not _immutable_reg(_s)):
                _reg_segs.setdefault(_s.net_id, []).append(_s)
        for _v in pcb_data.vias:
            if _v.net_id in _reg_set and not _immutable_reg(_v):
                _reg_vias.setdefault(_v.net_id, []).append(_v)
    # #734: remember WHICH nets are mere rip candidates -- the audit gate
    # below must not depend on the is_existing_route flag surviving in
    # routed_results (later passes replace result dicts), so it keys on
    # this id set instead.
    state.preexisting_registered = set(existing_rippable)
    for nid in existing_rippable:
        state.routed_net_ids.append(nid)
        state.routed_net_paths[nid] = []
        state.routed_results[nid] = {
            'net_id': nid,
            'new_segments': _reg_segs.get(nid, []),
            'new_vias': _reg_vias.get(nid, []),
            'iterations': 0,
            'is_existing_route': True,
        }
        # #585 item 3a (env-gated): pre-existing copper emits track-proximity
        # ghosts like copper routed this run, so an already-routed board
        # exerts the same corridor-spreading pressure on new routes. Only
        # meaningful when track_proximity_cost > 0; rip-up removes the entry
        # exactly like a this-run net's.
        if env_knobs.TRACK_PROX_PREEXISTING and \
                config.track_proximity_cost > 0 and _reg_segs.get(nid):
            track_proximity_cache[nid] = compute_track_proximity_for_net(
                pcb_data, nid, config, layer_map)
    ripup_success_pairs = state.ripup_success_pairs
    rerouted_pairs = state.rerouted_pairs
    remaining_net_ids = state.remaining_net_ids
    results = state.results

    # Counters (kept as locals, not aliased from state)
    route_index = 0

    _clk.mark("congestion fields, rippable-net registration")
    _clk.total()
    # Route single-ended nets
    upto(progress_callback, 0.77, 1)
    se_successful, se_failed, se_time, se_iterations, route_index, user_quit = route_single_ended_nets(
        state, single_ended_nets,
        route_index_start=route_index,
        cancel_check=cancel_check, progress_callback=progress_callback
    )
    successful += se_successful
    failed += se_failed
    total_time += se_time
    total_iterations += se_iterations

    # Checkpoint abort (KICAD_STOP_FILE, set by the SE loop): skip every
    # later routing/repair pass and fall through to the WRITE, so the partial
    # board ships exactly as it stood at the stop.
    _ckpt_stop = getattr(state, 'checkpoint_stop', False)
    if _ckpt_stop:
        print("Checkpoint stop: skipping reroute/length-match/Phase 3/rescue/"
              "cleanup/reconciliation; writing the board as-is")

    upto(progress_callback, 0.80)
    # Run reroute loop for nets that were ripped during diff pair or single-ended routing
    rq_successful, rq_failed, rq_time, rq_iterations, route_index = (0, 0, 0.0, 0, route_index) if _ckpt_stop else run_reroute_loop(
        state, route_index_start=route_index,
        cancel_check=cancel_check, progress_callback=progress_callback,
        failed_so_far=failed
    )
    successful += rq_successful
    failed += rq_failed
    total_time += rq_time
    total_iterations += rq_iterations

    # Apply length matching if configured
    _length_match_report = {}
    if length_match_groups and not _ckpt_stop:
        run_length_matching(routed_results, length_match_groups, config, pcb_data,
                            scope_net_ids=_length_match_scope_ids,
                            report=_length_match_report)
    # #1801: which phase first gives a net a result after this pass; the
    # group members they route are graded after the terminal escalation.
    _lm_phase1801 = {}

    def _lm_mark1801(phase, _have=set(routed_results)):
        for _nid in list(routed_results):
            if _nid not in _have:
                _have.add(_nid)
                if _nid in pcb_data.nets:
                    _lm_phase1801[pcb_data.nets[_nid].name] = phase

    # Sync pcb_data with length-matched segments before Phase 3
    # This ensures tap routes see meanders from other nets as obstacles
    if progress_callback:
        progress_callback(0, 0, "Syncing pcb_data...")
    # Stub layer-swap vias live in all_swap_vias and in NO result's new_vias,
    # yet the writer emits them (output_writer's all_swap_vias channel). They
    # are shipped copper, so the sync must preserve them exactly like an
    # input-file original -- the same union run_post_route_cleanup's orphan
    # sweep already takes below, for the same reason.
    sync_pcb_data_segments(pcb_data, routed_results, original_segment_ids, state, config,
                           original_via_ids=(original_via_ids
                                             | {id(v) for v in all_swap_vias}))

    # Phase 3: Complete multi-point routing (tap connections)
    # This happens AFTER length matching so tap routes connect to meandered main routes
    num_multipoint_nets = len(state.pending_multipoint_nets) if state.pending_multipoint_nets else 0
    upto(progress_callback, 0.82, 1)

    # Create phase 3 progress callback
    def phase3_progress_callback(current, total, net_name):
        if progress_callback:
            progress_callback(current, num_multipoint_nets, f"Multi-point: {net_name}")

    if not _ckpt_stop:
      run_phase3_tap_routing(
        state=state,
        pcb_data=pcb_data,
        config=config,
        base_obstacles=base_obstacles,
        gnd_net_id=None,  # Not used for single-ended
        all_unrouted_net_ids=all_unrouted_net_ids,
        routed_net_ids=routed_net_ids,
        remaining_net_ids=remaining_net_ids,
        routed_net_paths=routed_net_paths,
        routed_results=routed_results,
        diff_pair_by_net_id=state.diff_pair_by_net_id,  # Empty for single-ended
        results=results,
        track_proximity_cache=track_proximity_cache,
        layer_map=layer_map,
        progress_callback=phase3_progress_callback,
        cancel_check=cancel_check,
    )

    # Issue #134: nets whose stale copper would have shorted another net on
    # restore were left ripped instead of re-added (collision-safe restore).
    # Now that the board is stable, give them one clean reroute pass so the fix
    # does not cost completion. Only runs when a refusal actually happened, so
    # boards without the collision are unaffected.
    if state.collision_refused_net_ids:
        recover = []
        for nid in sorted(state.collision_refused_net_ids):
            if nid in routed_results or nid not in pcb_data.nets:
                continue
            if len(pcb_data.pads_by_net.get(nid, [])) < 2:
                continue
            if nid in state.diff_pair_by_net_id:
                pair_name, pair = state.diff_pair_by_net_id[nid]
                if (pair.p_net_id in state.queued_net_ids
                        or pair.n_net_id in state.queued_net_ids):
                    continue
                state.reroute_queue.append(('diff_pair', pair_name, pair))
                state.queued_net_ids.add(pair.p_net_id)
                state.queued_net_ids.add(pair.n_net_id)
                recover.append(pair_name)
            else:
                if nid in state.queued_net_ids:
                    continue
                state.reroute_queue.append(('single', pcb_data.nets[nid].name, nid))
                state.queued_net_ids.add(nid)
                recover.append(pcb_data.nets[nid].name)
        if recover and not _ckpt_stop:
            print(f"Issue #134 recovery: re-routing {len(recover)} net(s) left ripped "
                  f"to avoid a short: {', '.join(recover)}")
            run_reroute_loop(state, route_index_start=route_index,
                             cancel_check=cancel_check,
                             progress_callback=progress_callback)
        # Last resort (parity with the plane tools' piece-level settle,
        # 72ca5f9): a refused net whose clean reroute ALSO failed ships at
        # zero copper -- restore the saved route's non-colliding pieces
        # instead, leaving a small gap for a later pass rather than a
        # destroyed net. Piece-wise _saved_route_collides against the settled
        # board, so nothing restored can short copper routed meanwhile.
        _stash_134 = getattr(pcb_data, '_refused_saved_134', {}) or {}
        for nid in sorted(state.collision_refused_net_ids):
            if nid in routed_results or nid not in _stash_134:
                continue
            saved = _stash_134[nid]
            from rip_up_reroute import _saved_route_collides
            from routing_context import add_route_to_pcb_data
            keep_segs = [sg for sg in (saved.get('new_segments') or [])
                         if not _saved_route_collides(
                             {'new_segments': [sg], 'new_vias': []},
                             pcb_data, [nid], config.clearance,
                             config=config)]
            keep_vias = [v for v in (saved.get('new_vias') or [])
                         if not _saved_route_collides(
                             {'new_segments': [], 'new_vias': [v]},
                             pcb_data, [nid], config.clearance,
                             config=config)]
            from pcb_modification import drop_orphan_restore_pieces
            drop_orphan_restore_pieces(keep_segs, keep_vias, nid, pcb_data,
                                       whole=saved.get('new_segments') or [])
            if not keep_segs and not keep_vias:
                continue
            dropped = (len(saved.get('new_segments') or []) - len(keep_segs)
                       + len(saved.get('new_vias') or []) - len(keep_vias))
            pruned = dict(saved)
            pruned['new_segments'] = keep_segs
            pruned['new_vias'] = keep_vias
            pruned['partial_restore_134'] = True
            add_route_to_pcb_data(pcb_data, pruned, debug_lines=config.debug_lines)
            # The copper is on the board, so the working map must know it --
            # `refresh_net_obstacles` is that contract, spelled once (#806).
            # Without it this restore is INVISIBLE to every pass that runs
            # after it (the later #134 recovery laps, the casualty reconcile,
            # net_rescue), and they route straight through the copper it just
            # put back. Measured on cparti_fpga's retry step, which takes this
            # branch NINE times in one run: SPIs_MISO was restored here, then
            # SPIs_SCK was rerouted over it, and the two shipped collinear on
            # F.Cu at y=78.70 for ~11mm -- a dead short, plus 28 further
            # clearance items. The sibling implementation of this same
            # piece-level settle in `diff_pair_custody.run_casualty_reconcile`
            # already refreshes; this one claimed parity with it and did not.
            from obstacle_cache import refresh_net_obstacles  # #806
            refresh_net_obstacles(state.working_obstacles,
                                  state.net_obstacles_cache,
                                  pcb_data, config, [nid])
            # The pieces that are this run's own copper ride the write-list;
            # input objects (a pre-existing net's custody registration) are
            # already on the board this run writes, and re-emitting them made
            # the #284 stale strip erase them (#1311) or take them off
            # pcb_data while the file kept them (#1310).
            from rip_up_reroute import restore_write_entry
            _wentry = restore_write_entry(
                pruned, original_segment_ids | original_via_ids)
            if _wentry is not None:
                results.append(_wentry)
            # #508 finding 8: register the restore as the net's AUTHORITATIVE
            # result, or the #87 superseded-result filter (`_authoritative`,
            # identity-keyed off routed_results) silently drops it from the
            # write-list on EVERY firing -- the copper landed in pcb_data,
            # the log said "restored", and the file shipped none of it (the
            # exact trap net_rescue.py's partial branch documents; evidence
            # runs_set14/rusefi_alphax4/step2b_retry.log). The entry
            # condition guarantees the net has no other result.
            routed_results[nid] = pruned
            # ...and REGISTER the net as carrying copper, or the restore is
            # invisible to every map built afterwards.
            # `build_single_ended_obstacles` stamps foreign copper for nets in
            # `routed_net_ids` (from pcb_data) or `remaining_net_ids` (from the
            # cache) -- a net in NEITHER list is never stamped at all, however
            # much copper it owns. The rip took this net out of routed_net_ids
            # and the failed reroute left it out of both, so its restored
            # copper was structurally invisible: refreshing its cache entry
            # does not help, because the cache is only consulted for
            # remaining_net_ids. Every other commit path does this pair of
            # updates; this one set routed_results alone.
            #
            # Measured on cparti_fpga's retry step: SPIs_MISO was restored
            # here, stayed in neither list, and SPIs_SCK was then routed
            # straight over it -- the two shipped collinear on F.Cu at
            # y=78.70 for ~11mm, a dead short.
            if nid in remaining_net_ids:
                remaining_net_ids.remove(nid)
            if nid not in routed_net_ids:
                routed_net_ids.append(nid)
            nm = pcb_data.nets[nid].name if nid in pcb_data.nets else nid
            print(f"Issue #134 last resort: {nm} reroute failed; restored "
                  f"{len(keep_segs)} segment(s) + {len(keep_vias)} via(s) of its "
                  f"pre-rip route (dropped {dropped} colliding piece(s)); "
                  f"net remains PARTIAL for a later reconnect pass")

    # T5 zero-copper custody: casualties-only final reconciliation (route.py
    # front; parity with batch_route_diff_pairs' 43e6d10). A net RIPPED during
    # this run whose queued reroute never landed used to ship at ZERO copper
    # with no custody -- the #134 recovery above only covers nets whose RESTORE
    # was refused, not nets that were never restored at all (the ulx3s
    # GN8/GP2/GN22 class: pre-existing rippable nets ripped by the rip-up
    # ladder, reroute failed, stale-strip then removed their input copper from
    # the output). Restore-first semantics, collision-aware (never leaves
    # restored copper colliding with newly routed copper); honest 'unrecovered'
    # when nothing safe can be re-instated. Engine-side, so the GUI inherits.
    from diff_pair_custody import run_casualty_reconcile
    upto(progress_callback, 0.86)
    casualty_summary = None if _ckpt_stop else run_casualty_reconcile(
        state, progress_callback=progress_callback, cancel_check=cancel_check,
        input_ids=original_segment_ids | original_via_ids,
        register_partial=True)

    # Issues #331/#371: last-chance scoped fine-parameter rescue for nets the
    # whole pipeline (main loop, rip-up ladder, reroute loop, Phase 3, #134
    # recovery) still left failed or partially connected. No rip-up and no
    # flags - scoped windows at finer grid/track/clearance only (net_rescue).
    # Runs BEFORE the summary counts so recovered nets grade as routed, and
    # before the cleanup pipeline so rescue copper is swept like all other
    # copper. KICAD_NET_RESCUE=0 disables it for A/B debugging.
    # A net the run's plan walled in (KICAD_PLAN_TOGETHER: its routes go first and no lap rips one) is asked with the
    # planned routes near it taken up, at the run's own sizes; the routes taken up are planned again round its way
    # (net_rescue.plan_gives_way). Here, before the rescues narrow anything, the nets with a width of their own to lose
    # in them; every other net after the rescue. Inert when the plan kept no route.
    from net_rescue import plan_gives_way
    plan_gave_way_summary = None if (_ckpt_stop or quick) else plan_gives_way(
        state, single_ended_nets, net_clearances=net_clearances, cancel_check=cancel_check)
    # #1618: a net the whole pipeline left failed or open on a call whose
    # routed nets do not all share one clearance requirement gets one
    # whole-net retry with foreign copper priced at ITS OWN requirement (its
    # class, how the scoped .kicad_dru rules read it) -- the call's shared map
    # prices every obstacle at the widest requirement over its routed nets.
    # Before the rescue, which narrows: a net that fits at full width once
    # its own clearance is honoured routes at full width. Inert when every
    # routed net shares one requirement. Engine-side, so the GUI inherits it.
    from net_rescue import own_requirement_retry
    _lm_mark1801('a pass between matching and the rescues')
    own_requirement_summary = None if (_ckpt_stop or quick) else \
        own_requirement_retry(
            state, single_ended_nets, net_clearances=net_clearances,
            progress_callback=progress_callback, cancel_check=cancel_check)
    _lm_mark1801('the own-requirement retry')
    if progress_callback:
        progress_callback(0, 0, "Rescuing failed nets...")
    from net_rescue import rescue_failed_nets
    rescue_summary = None if (_ckpt_stop or quick) else rescue_failed_nets(
        state, single_ended_nets, net_clearances=net_clearances,
        progress_callback=progress_callback, cancel_check=cancel_check)
    _lm_mark1801('the rescue')
    # ...and the nets the rescue leaves open are asked of the plan, those asked above once more: the gaps it joined at its
    # finer grid need no planned route moved, and what is left open is walled in by a planned route alone.
    if not (_ckpt_stop or quick):
        plan_gives_way(state, single_ended_nets, net_clearances=net_clearances, cancel_check=cancel_check,
                       after_rescue=True)
        _lm_mark1801('the plan giving way after the rescue')

    # Terminal geometry escalation ("better than shipping opens",
    # 2026-08-05): whole-net retry with track width + via size marching down
    # together toward the fab floor for every net the rescue still left
    # failed or open. Runs immediately after the rescue and BEFORE the
    # cleanup pipeline, deliberately: cleanup must operate on the FINAL
    # copper, so escalation copper is itself swept (stub gaps closed, dead
    # ends trimmed) like all other copper. Replaces the removed mid-retry
    # via rung (see single_ended_routing). KICAD_TERMINAL_ESCALATION=0
    # disables. Engine-side, so the GUI inherits it.
    from net_rescue import terminal_geometry_escalation
    # Candidacy scope: the run's own nets PLUS its pre-existing RIP VICTIMS.
    # A victim outside single_ended_nets whose reroute/restore landed
    # imperfectly ships open with nobody to catch it -- the escalation's
    # sweep re-derives openness authoritatively, so healthy victims cost
    # one connectivity check and are skipped. This also covers the final
    # reconciliation: it recurses into batch_route, so ITS victims meet
    # ITS escalation the same way (the "opens emerged after the escalation"
    # class from the term_ecp5 study -- victims were invisible, not late).
    _esc_scope = _escalation_scope(single_ended_nets, pcb_data)
    terminal_escalation_summary = None if (_ckpt_stop or quick) else \
        terminal_geometry_escalation(
            state, _esc_scope, net_clearances=net_clearances,
            progress_callback=progress_callback, cancel_check=cancel_check)
    _lm_mark1801('the terminal escalation')
    # LAST OF ALL, the nets the board is too narrow for as far from its edge as
    # Board Setup asks (edge_descent). Also inside, so the plugin has it too.
    from net_rescue import rescue_by_the_edge
    edge_summary = None if (_ckpt_stop or quick) else rescue_by_the_edge(
        state, single_ended_nets, net_clearances=net_clearances,
        progress_callback=progress_callback, cancel_check=cancel_check)
    _lm_mark1801('the rescue nearer to the edge')
    if length_match_groups and not _ckpt_stop and _lm_phase1801:
        from routing_common import regrade_late_group_members
        _lm_late = regrade_late_group_members(
            _length_match_report, length_match_groups, routed_results, config,
            pcb_data, scope_net_ids=_length_match_scope_ids,
            recovered_by=_lm_phase1801)
        if any(_g.get('rematched') for _g in _lm_late):
            # #1828: a late member was meandered; pcb_data and the working
            # map must carry the copper the writer will ship.
            sync_pcb_data_segments(
                pcb_data, routed_results, original_segment_ids, state, config,
                original_via_ids=(original_via_ids
                                  | {id(v) for v in all_swap_vias}))

    # Main-pass pre-existing rips (0805): pull every RIPPED pre-existing net
    # into the stale-strip scope -- a rerouted victim's ORIGINAL input copper
    # must not ship next to its reroute (#220/#300 class) -- and report each
    # rip's outcome on one line. Never-ripped auto-candidates deliberately
    # stay OUT of the sweep scope: cleanup must not touch nets this run
    # never disturbed.
    _pe_ripped_reg = getattr(pcb_data, '_preexisting_rips', None) or {}
    _pe_outcomes: Dict[str, str] = {}
    _pe_attackers: Dict[str, List[str]] = {}
    _victim_retry_names: List[str] = []
    if _pe_ripped_reg:
        sweep_scope_ids |= set(_pe_ripped_reg)
        # No silent casualties: a pre-existing victim whose reroute landed
        # only PARTIALLY (pads still disconnected) is a casualty the
        # zero-copper custody cannot see -- the kept partial result masks it
        # (sechzig /DRAM_VDD: VDDQ ripped it, VDD rerouted 1/16 pad pairs,
        # and the run would have shipped 15 open pads). Restore-first: when
        # the ORIGINAL copper can go back collision-free, rip the partial
        # reroute and restore the original; when the attacker took the
        # corridor, keep the partial and report honestly (the reconciliation
        # still gets a shot at it).
        from check_connected import check_net_connectivity as _pe_cnc

        def _pe_connected(_rid: int) -> bool:
            _r = _pe_cnc(
                _rid,
                [s for s in pcb_data.segments if s.net_id == _rid],
                [v for v in pcb_data.vias if v.net_id == _rid],
                pcb_data.pads_by_net.get(_rid, []),
                [z for z in pcb_data.zones if z.net_id == _rid],
                pcb_data=pcb_data)
            return bool(_r.get('connected'))
        if not _ckpt_stop:
            from rip_up_reroute import (rip_up_net as _pe_rip,
                                        restore_net as _pe_restore,
                                        _saved_route_collides as _pe_collides,
                                        _saved_route_colliders as _pe_colliders)
            for _rid in sorted(_pe_ripped_reg):
                _r_pe = routed_results.get(_rid)
                if _r_pe is None or _r_pe.get('is_existing_route'):
                    continue  # zero-copper custody / already-restored classes
                _orig_pe = (getattr(pcb_data, '_rip_saved', None)
                            or {}).get(_rid)
                if not _orig_pe or not (_orig_pe[0]
                                        or {}).get('is_existing_route'):
                    continue  # original payload not recoverable (re-rip chain)
                if _pe_connected(_rid):
                    continue  # reroute genuinely landed
                if _pe_collides(_orig_pe[0], pcb_data, [_rid],
                                config.clearance, config=config):
                    # The corridor was taken while this victim was ripped --
                    # but WHOSE copper took it decides whether that matters.
                    # Copper belonging to a net that is ITSELF still open is a
                    # partial reroute connecting nothing, so protecting it
                    # costs a fully connected restore and buys not one pad.
                    #
                    # watchy shipped exactly that cascade: SDA ripped BTN3,
                    # BTN3 ripped EN, both victims rerouted PARTIAL, and EN's
                    # intact original was refused because BTN3's worthless
                    # partial sat in its corridor. Two nets lost to gain one.
                    # The tap rip-up path has had this accounting since #310
                    # ("lost N pad(s) to gain M; abandoning tap"); the
                    # pre-existing path never got it.
                    #
                    # Deliberately narrow: EVERY blocker must be a
                    # pre-existing victim that is still disconnected. One
                    # connected net holding the corridor and the restore stays
                    # refused, exactly as before.
                    _blk = {getattr(_o, 'net_id', None) for _k, _o in
                            _pe_colliders(_orig_pe[0], pcb_data, [_rid],
                                          config.clearance, config=config)}
                    _blk.discard(None)
                    _blk.discard(_rid)
                    _worthless = {_b for _b in _blk
                                  if _b in _pe_ripped_reg
                                  and not _pe_connected(_b)}
                    if not _blk or _worthless != _blk:
                        continue  # a CONNECTED net holds it -- keep partial
                    for _b in sorted(_worthless):
                        _, _, _wir_b = _pe_rip(
                            _b, pcb_data, routed_net_ids, routed_net_paths,
                            routed_results, state.diff_pair_by_net_id,
                            remaining_net_ids, results, config,
                            track_proximity_cache, state.working_obstacles,
                            state.net_obstacles_cache,
                            state.ripped_route_layer_costs,
                            state.ripped_route_via_positions, layer_map)
                        if _wir_b:
                            successful -= 1
                        print(f"  Pre-existing victim "
                              f"'{_pe_ripped_reg[_rid]}': cleared "
                              f"'{_pe_ripped_reg.get(_b, _b)}' partial copper "
                              f"(it connects nothing) to free the corridor")
                    if _pe_collides(_orig_pe[0], pcb_data, [_rid],
                                    config.clearance, config=config):
                        continue  # something else holds it after all
                _, _, _wir_par = _pe_rip(
                    _rid, pcb_data, routed_net_ids, routed_net_paths,
                    routed_results, state.diff_pair_by_net_id,
                    remaining_net_ids, results, config,
                    track_proximity_cache, state.working_obstacles,
                    state.net_obstacles_cache,
                    state.ripped_route_layer_costs,
                    state.ripped_route_via_positions, layer_map)
                if _wir_par:
                    successful -= 1
                _pe_restore(
                    _rid, _orig_pe[0], list(_orig_pe[1]), _orig_pe[2],
                    pcb_data, routed_net_ids, routed_net_paths,
                    routed_results, state.diff_pair_by_net_id,
                    remaining_net_ids, results, config,
                    track_proximity_cache, layer_map,
                    state.working_obstacles, state.net_obstacles_cache,
                    state.ripped_route_layer_costs,
                    state.ripped_route_via_positions,
                    refused_sink=state.collision_refused_net_ids)
                print(f"  Pre-existing victim '{_pe_ripped_reg[_rid]}': "
                      f"partial reroute left pads disconnected -- original "
                      f"copper restored (no silent casualties)")
        print(f"\nPre-existing rip outcome(s) ({len(_pe_ripped_reg)} net(s)):")
        for _rid in sorted(_pe_ripped_reg):
            _rname = _pe_ripped_reg[_rid]
            _blocked_for = None
            # #1807: every net this victim was ripped for, in order (the
            # outcome text names the last one only).
            for _ev in state.net_history.get(_rid, []) or []:
                if _ev.get('event') == 'ripped_by':
                    _blocked_for = (_ev.get('details')
                                    or {}).get('ripping_net_name')
                    if _blocked_for and _blocked_for not in \
                            _pe_attackers.setdefault(_rname, []):
                        _pe_attackers[_rname].append(_blocked_for)
            _r_pe = routed_results.get(_rid)
            if _r_pe is None:
                _out_pe = ('NOT RECOVERED (still open; see '
                           'terminal_restores/reconciliation)')
            elif _r_pe.get('is_existing_route'):
                _out_pe = 'original copper restored'
                if any(r.get('extends') is _r_pe for r in results):
                    _out_pe += ', joined by rescue/escalation copper'
            elif not _pe_connected(_rid):
                # Live connectivity, deliberately NOT failed_pads_info: the
                # end-of-run sweep has not attached that yet, and a phase-3
                # victim reroute's own tally is a main-edge proxy that can
                # read "routed" while pads stay open (sechzig /DRAM_VDD).
                _out_pe = ('rerouted PARTIAL (pads still disconnected; '
                           'original corridor taken -- reconciliation '
                           'retries it)')
            else:
                _out_pe = 'rerouted'
            _pe_outcomes[_rname] = _out_pe + (
                f" [was blocking '{_blocked_for}']" if _blocked_for else "")
            print(f"  '{_rname}'"
                  + (f" (was blocking '{_blocked_for}')" if _blocked_for else "")
                  + f": {_out_pe}")
            # Unrecovered victims become FIRST-CLASS reconcile targets.
            # Restore is collision-gated (a taken corridor makes it
            # illegal), so the only legal recovery is a REROUTE with full
            # router power -- the final reconciliation. Without this
            # wiring a victim with no result and no legal restore was
            # NOBODY'S responsibility and shipped open with an honest log
            # line (term2_ecp5: +1V1, /PF37+, /PE26+ all ended this way).
            if _r_pe is None or not _pe_connected(_rid):
                _victim_retry_names.append(_rname)

    upto(progress_callback, 0.92)
    if progress_callback:
        progress_callback(0, 0, "Checking what the routes connect...")

    # Build summary data
    import json
    # routed_single / failed_single are derived below, AFTER the authoritative
    # connectivity sweep -- a net with a result in routed_results may still have
    # left pads disconnected (a failed MST edge), and must not be reported routed
    # (issue #189). failed_single stays "no result at all"; the partially-routed
    # disconnected nets are surfaced via failed_multipoint (and mp_deficit).

    # Keep only each net's authoritative result in the write-list. routed_results
    # holds one result per net; rip-reroute paths (restore_net, layer-swap) can
    # leave a superseded duplicate of a net's result still in `results`, and its
    # copper is then written alongside the authoritative one -- stacking coincident
    # same-net vias (#87). Dropping by identity is safe now that the Phase-3 commit
    # reconciles each net's result against its actual copper, so the authoritative
    # result is the complete one (a dropped tap is flagged and re-routed, not lost).
    # An entry that `extends` the net's result carries copper folded into a
    # restored pre-existing net's custody registration, which is not on the
    # write-list itself (net_rescue._fold_into_result); it lives while that
    # registration is still the net's result.
    _authoritative = {id(r) for r in routed_results.values()}

    def _kept87(r):
        return id(r) in _authoritative or (r.get('extends') is not None
                                           and id(r['extends']) in _authoritative)
    _stale = [r for r in results if not _kept87(r)]
    if _stale:
        results[:] = [r for r in results if _kept87(r)]
        print(f"Dropped {len(_stale)} superseded rip-reroute result(s) from the write-list")

    # --force-reroute custody: a force-ripped net whose replan landed NO new
    # copper gets its ORIGINAL copper back. Restore re-adds the SAVED objects
    # (identity-preserved), so the freeze snapshot below includes them and the
    # #220/#284 stale strip keeps them -- exactly the rip/restore contract
    # _compute_stale_input_copper documents. Without this, a failed replan
    # would strip a working route from the output in exchange for nothing.
    # Partial replans (some new copper) keep the new copper and report through
    # the normal failed-nets summary instead: restoring originals on top of a
    # partial reroute would stack stale copper the replan deliberately left.
    if force_ripped:
        _fr_new_copper = set()
        for _r in results:
            for _s in _r.get('new_segments') or []:
                _fr_new_copper.add(_s.net_id)
            for _v in _r.get('new_vias') or []:
                _fr_new_copper.add(_v.net_id)
        # The saved copper is STALE the moment another net routes while this one
        # is ripped, which is the NORMAL case here: --force-reroute strips every
        # named net up front and they contend for one corridor. #134's restore
        # has always refused a stale restore that would short; this site did
        # not. partition_force_restores applies the same predicate and keeps the
        # intent -- every non-colliding net is still restored.
        from rip_up_reroute import partition_force_restores
        _fr_ids, _fr_refused_ids = partition_force_restores(
            force_ripped, pcb_data, config.clearance,
            skip_net_ids=_fr_new_copper, config=config)

        def _fr_name(_nid):
            return (pcb_data.nets[_nid].name
                    if _nid in pcb_data.nets else str(_nid))
        _fr_restored = [_fr_name(_n) for _n in _fr_ids]
        _fr_refused = [_fr_name(_n) for _n in _fr_refused_ids]
        if _fr_restored:
            print(f"--force-reroute: replan produced no copper for "
                  f"{len(_fr_restored)} net(s); ORIGINAL copper restored: "
                  f"{', '.join(_fr_restored[:6])}"
                  f"{', ...' if len(_fr_restored) > 6 else ''}")
        if _fr_refused:
            print(f"--force-reroute: restore SKIPPED for {len(_fr_refused)} "
                  f"net(s) -- the saved copper would short copper routed into "
                  f"its corridor this run; left unrouted (#134): "
                  f"{', '.join(_fr_refused[:6])}"
                  f"{', ...' if len(_fr_refused) > 6 else ''}")

    # ---- Issue #209 fix C: catch cleanup passes that disconnect a completed route ----
    # Snapshot each in-scope multi-pad net's connectivity on the WRITE-LIST copper
    # (original + routed new copper -- the same basis the output is written from)
    # BEFORE the post-routing cleanup passes (snap / phantom / cycle-prune /
    # dead-end sweep / neck). If a pass turns a connected net (or pad) disconnected,
    # that is a cleanup bug -- surface it loudly and in the JSON summary rather than
    # ship a silently-broken net (free_dap +3V3 IC2.13).
    from check_connected import check_net_connectivity as _cnc209

    # Gate basis: ON-BOARD originals at gate-setup time (routing is done, so
    # pcb_data already reflects rip-and-not-restored losses). Using the
    # pristine input snapshot here mis-attributed ROUTING losses to cleanup:
    # a ripped-and-lost net's original copper made the PRE check read
    # "connected", the stale strip then truthfully removed the ghost copper
    # from the file, and the POST check blamed the cleanup pass (smartknob
    # +5V: "cleanup DISCONNECTED ... dropped 36 segment(s)" on every wave,
    # while the disconnect was really a routing failure).
    _gate_seg_by_net: Dict[int, list] = {}
    for _s0 in pcb_data.segments:
        if id(_s0) in original_segment_ids:
            _gate_seg_by_net.setdefault(_s0.net_id, []).append(_s0)
    _gate_orig_via_ids = {id(v) for lst in _orig_via_by_net.values() for v in lst}
    _gate_via_by_net: Dict[int, list] = {}
    for _v0 in pcb_data.vias:
        if id(_v0) in _gate_orig_via_ids:
            _gate_via_by_net.setdefault(_v0.net_id, []).append(_v0)
    # Board membership for RESULTS copper at gate-setup time: a result can
    # still reference copper a later net's rip-up removed from the board (the
    # phantom drop reconciles that inside the pipeline, AFTER the pre-check).
    # Counting it inflated the PRE connectivity, so a net routing honestly
    # failed (smartknob +5V, 5 failed multipoint pads) was re-blamed on
    # cleanup when the phantom drop removed the ghost copper from the
    # write-list.
    _gate_board_seg_ids = {id(s) for s in pcb_data.segments}
    _gate_board_via_ids = {id(v) for v in pcb_data.vias}
    # ...but only SETUP-ERA results copper needs board membership: cleanup
    # passes legitimately ADD copper to results afterwards (snap connectors,
    # octolinear/microshift replacements, soft-joint bridges) which is not in
    # the setup snapshot -- filtering those out made every repaired net grade
    # "disconnected" in the post check (false +5V//STRAIN_S- reports).
    _gate_setup_result_seg_ids = {id(s) for r in results
                                  for s in (r.get('new_segments') or [])}
    _gate_setup_result_via_ids = {id(v) for r in results
                                  for v in (r.get('new_vias') or [])}

    def _writelist_copper_209(strip_seg_ids=frozenset(), strip_via_ids=frozenset()):
        # strip_*_ids: original input copper the writer will DELETE from its
        # verbatim copy (cleanup strip lists + the #220/#284 stale strips).
        # The post-cleanup check must exclude it, or a strip that disconnects a
        # net is invisible here -- the pre-snapshot passes empty sets (nothing
        # stripped yet), so pre and post grade the same write model.
        _s = {nid: [s for s in lst if id(s) not in strip_seg_ids]
              for nid, lst in _gate_seg_by_net.items()}
        _v = {nid: [v for v in lst if id(v) not in strip_via_ids]
              for nid, lst in _gate_via_by_net.items()}
        for _r in results:
            for _seg in _r.get('new_segments') or []:
                if (id(_seg) not in _gate_setup_result_seg_ids
                        or id(_seg) in _gate_board_seg_ids):
                    _s.setdefault(_seg.net_id, []).append(_seg)
            for _via in _r.get('new_vias') or []:
                if (id(_via) not in _gate_setup_result_via_ids
                        or id(_via) in _gate_board_via_ids):
                    _v.setdefault(_via.net_id, []).append(_via)
        # Stub layer-swap vias are written to the output but live only in
        # all_swap_vias (not in any result's new_vias, and the per-net snapshot
        # predates them). Without them every layer-swapped stub looks severed
        # from its pad and the net reports a phantom disconnection (issue #292:
        # nebula_watch's 14 layer swaps == its 14 "failed" multi-point nets).
        for _via in all_swap_vias:
            _v.setdefault(_via.net_id, []).append(_via)
        # Swap reuse-connector SEGMENTS ride all_swap_segments the same way
        # (#508 finding 13): written to the output, in no result's
        # new_segments -- omitting them severs the swapped stub from its pad
        # in this gate's model and manufactures phantom disconnects.
        for _seg in all_swap_segments:
            _s.setdefault(_seg.net_id, []).append(_seg)
        return _s, _v

    def _seg_sig_209(s):
        a, b = (round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))
        return (min(a, b), max(a, b), s.layer)

    _zbn_209 = {}
    for _z in getattr(pcb_data, 'zones', []) or []:
        _zbn_209.setdefault(_z.net_id, []).append(_z)
    _pre_s_209, _pre_v_209 = _writelist_copper_209()
    _pre_conn_209 = {}
    for _nid in sweep_scope_ids:
        _pads209 = pcb_data.pads_by_net.get(_nid, [])
        if len(_pads209) < 2:
            continue
        _r209 = _cnc209(_nid, _pre_s_209.get(_nid, []), _pre_v_209.get(_nid, []),
                        _pads209, _zbn_209.get(_nid, []), tolerance=0.02,
                        pcb_data=pcb_data)
        _pre_conn_209[_nid] = (
            bool(_r209.get('connected')),
            len(_r209.get('disconnected_pads') or []),
            {_seg_sig_209(s) for s in _pre_s_209.get(_nid, [])},
            {(round(v.x, 3), round(v.y, 3)) for v in _pre_v_209.get(_nid, [])},
        )

    # ---- Post-route cleanup: the ONE shared pipeline (#319 restructure) ----
    # All passes run inside run_post_route_cleanup in their canonical order
    # (see cleanup_pipeline.py), under the uniform contract that pcb_data is
    # mutated in lockstep with the write-list -- pcb_data IS the board that
    # will be written at every point after a pass.
    #
    # The freeze hook fires after the phantom drop, when the board holds
    # exactly what ROUTING committed (rips applied, write-list reconciled) and
    # no cleanup pass has trimmed it yet. The #220/#284 stale-input strip below
    # must reference THAT board -- the rip signal -- not one a cleanup pass has
    # since trimmed: a cleanup pass's own removals are already tracked in the
    # pipeline's strip list, and feeding them into the stale strip too made it
    # over-remove LOAD-BEARING input copper (the glasgow_revC B1 regression:
    # 187 vs 28 stale strips, 6 nets dropped). copy.copy each object, not just
    # the list: a list() alone is immune to list REBINDS but still shares
    # objects, so an in-place field move (nudge_grazing_vias shifts a this-run
    # via's x,y in place) would leak into the snapshot's signatures.
    _committed_segments: list = []
    _committed_vias: list = []
    _committed_seg_ids: set = set()
    _committed_via_ids: set = set()

    def _freeze_committed():
        _committed_segments.extend(copy.copy(s) for s in pcb_data.segments)
        _committed_vias.extend(copy.copy(v) for v in pcb_data.vias)
        # Identity of the LIVE objects at freeze time: the stale strip's
        # "original still on the committed board" test is by id(), not
        # signature -- a routed twin re-created on the byte-identical span
        # must not shield a ripped original from the strip (twin-shielding
        # leak, see _compute_stale_input_copper).
        _committed_seg_ids.update(id(s) for s in pcb_data.segments)
        _committed_via_ids.update(id(v) for v in pcb_data.vias)

    # Checkpoint stop skips the cleanup pipeline, but the FREEZE must still
    # happen: the #220/#284 stale-input strip below grades any input copper
    # absent from the committed snapshot as stale -- with an empty snapshot
    # it stripped EVERY routed net's input copper from the written file
    # (checkpoint boards shipped bus nets consisting only of their new tap
    # segments; 31-segment trunks vanished). The board at this point IS what
    # routing committed, which is exactly the freeze semantics.
    # KICAD_STOP_CLEANUP=1: run the cleanup pipeline ON the checkpoint
    # snapshot (dead-end sweep, grazes, etc.) before writing -- shows what
    # cleanup would retire (e.g. a stale escape stub the island-launch
    # route no longer uses). The freeze then fires inside the pipeline.
    _ckpt_cleanup = _ckpt_stop and env_knobs.STOP_CLEANUP
    if _ckpt_stop and not _ckpt_cleanup:
        _freeze_committed()
    # #473: nets still carrying unfinished pads keep ALL their copper
    # through the dead-end sweep -- their spurs are the landing sites the
    # next chain step / rescue needs, and sweeping them each step eroded
    # failed nets across chains.
    _protect_unfinished = _unfinished_net_ids(
        routed_results, single_ended_nets,
        getattr(state, 'terminal_restores', None), pcb_data=pcb_data)
    # #1759: the cleanup's graze passes change copper LENGTH, and a group a
    # skew rule grades (a pair an earlier route_diff step matched and
    # recorded, a .kicad_dru skew rule) gets no re-match here -- so measure
    # every graded group in scope before and after it, and disclose the ones
    # it moved out of their tolerance.
    _skew_path1759 = input_file or getattr(pcb_data, 'source_path', '') or ''
    _skew_before1759 = {}
    if not (_ckpt_stop and not _ckpt_cleanup):
        try:
            from check_drc import skew_group_snapshot as _sgs1759
            _skew_before1759 = _sgs1759(pcb_data, _skew_path1759,
                                        sweep_scope_ids)
        except Exception as _e1759:
            print(f"  (#1759 skew snapshot failed: {_e1759})")
    # #1851: likewise the nets a .kicad_dru length rule holds to a window
    _len_before1851 = {}
    if not (_ckpt_stop and not _ckpt_cleanup):
        try:
            from check_drc import length_window_snapshot as _lws1851
            _len_before1851 = _lws1851(pcb_data, _skew_path1759, sweep_scope_ids)
        except Exception as _e1851:
            print(f"  (#1851 length snapshot failed: {_e1851})")
    _cleanup = None if (_ckpt_stop and not _ckpt_cleanup) else run_post_route_cleanup(
        results, pcb_data, sweep_scope_ids, config,
        protect_net_ids=_protect_unfinished,
        freeze_hook=_freeze_committed,
        # Lets the phantom step also remove ORPHAN routed copper from pcb_data
        # (rip/reroute slivers no surviving result references), so board ==
        # write model. Original input copper is identified by object identity
        # (the keepalive prevents id() recycling, see _original_segments_keepalive).
        # Stub layer-swap vias live in all_swap_vias (not in any result) but ARE
        # written to the output -- protect them like originals or the orphan
        # sweep would strip them from the board while the file keeps them.
        original_segment_ids=original_segment_ids,
        original_via_ids=({id(v) for lst in _orig_via_by_net.values() for v in lst}
                          | {id(v) for v in all_swap_vias}),
        keep_input_copper=keep_input_copper,
        progress_callback=progress_callback,
        # #536 octolinear smoothing: ON by default (restored).
        #
        # It was briefly defaulted OFF on the theory that smoothing mid-chain
        # starves a later step's rip-up/rescue of staircase slack -- two boards
        # (cubesat_backplane 10->2, spartan6_6layer 12->7) supported that. The
        # CORPUS refutes it: a direct A/B at one commit over 147 boards, with
        # only this knob differing, put smoothing ON at 129 incomplete nets and
        # OFF at 149 -- turning it off costs ~20, worsening 34 boards and helping
        # 10. Even spartan6, one of the two boards that motivated the change,
        # measures ON=6 OFF=9 there.
        #
        # So smoothing is not starving the later passes; on balance it helps
        # them, presumably by freeing corridor space. --no-smoothing disables it
        # per step; KICAD_SMOOTH_ROUTE=0/1 still overrides either way.
        smooth=smoothing,
        # #1063: the strict collapse runs ONCE, at the end of the outermost
        # run (_late_strict_collapse1063), never here -- the plane finalize
        # and the reconciliation route around this copper, and collapsing it
        # first steered their rip/reroute (cparti_fpga 6 open nets -> 15).
        strict_collapse=False,
        # (a finished board routed on keeps its tracks' last pieces)
        keep_middles=MIDDLE_NEAR if _who_takes_the_last_look(
            smoothing, config, defer_audits, return_results, input_file) == 'this run' else 0.0)
    skew_moved_by_cleanup = []
    if _skew_before1759:
        try:
            from check_drc import skew_moved_out_of_range as _smo1759
            _ids1759 = {m for (_r, _ms) in _skew_before1759 for m in _ms}
            skew_moved_by_cleanup = _smo1759(
                _skew_before1759,
                _sgs1759(pcb_data, _skew_path1759, _ids1759))
        except Exception as _e1759:
            print(f"  (#1759 skew comparison failed: {_e1759})")
    _print_skew_moved(skew_moved_by_cleanup, "the post-route cleanup")
    # The cleanup pipeline MOVES and STRIPS copper -- nudge_grazing_octolinear /
    # _microshift / _vias re-bend and shift it, the prunes, sweeps and the #536
    # smoother delete and replace it -- all by mutating pcb_data directly. None
    # of that goes through the rip/commit choke points, so the working map keeps
    # blocking the copper's OLD footprint and not its new one.
    #
    # That matters because the map is still USED after this point: route.py's
    # in-run plane finalize calls repair_planes, whose #517 immediate-reconnect
    # runs a nested batch_route. Measured on kicad_files/flat_hierarchy with
    # KICAD_STAGE_AUDIT, this pipeline was the single largest source of
    # invariant-E error in the whole run -- the map goes in CLEAN and comes out
    # wrong:
    #
    #     7a-before-cleanup:  42 cells NOT blocked,     0 via,  0 stale
    #     7b-after-cleanup:   31456 cells NOT blocked, 30997 via, 15 stale
    #
    # Re-derive every scope net's footprint from the board the cleanup left
    # behind. `refresh_net_obstacles` is the same contract the commit sites use
    # (#806); doing it once here costs one cache rebuild (~2s on a 333-net
    # board) rather than one per moved segment.
    if _cleanup is not None:
        from obstacle_cache import refresh_net_obstacles  # #806
        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                              pcb_data, config, sorted(sweep_scope_ids or []))
    dead_end_input_segments = _cleanup.input_strip_segments if _cleanup is not None else []
    # The passes tell the run's copper from the input's by the routes' own
    # lists. What rides the swap lists -- a swapped stub's connector, the
    # supply pads' taps and the route parts the plan laid -- is on none of
    # them, so a piece a pass took off it came back as the input's, to be
    # stripped there, and stayed on the list that adds it to the output.
    _took = {id(x) for x in list(dead_end_input_segments)
             + list(getattr(_cleanup, 'input_strip_vias', None) or [])}
    _mine = {id(x) for x in all_swap_segments + all_swap_vias if id(x) in _took}
    if _mine:
        for _list in (dead_end_input_segments, _cleanup.input_strip_vias, all_swap_segments, all_swap_vias):
            _list[:] = [x for x in _list if id(x) not in _mine]

    # Issue #220: the output writer copies the INPUT FILE verbatim, then adds the
    # write-list results and strips `segments_to_remove`. So an in-scope net's
    # original input copper survives to the output even after route.py ripped it
    # and did NOT restore/re-route it -- the net's authoritative final copper is
    # what's on the board (pcb_data). For a net routed-then-ripped (cparti +1V8),
    # that stale input copper not only lingers but can CROSS nets that routed into
    # its vacated corridor while it was ripped. Strip every in-scope net's original
    # input segment that is no longer on the final board. A segment route.py kept
    # is still on the frozen board (matched by OBJECT IDENTITY -- rip/restore
    # preserves it) and is NOT stripped, so legitimate copper is untouched.
    # Issue #284 (segment twin of the via strip below): also strip an original
    # segment the writer will RE-EMIT verbatim (same net, same span+layer, in
    # results.new_segments) -- otherwise a ripped/re-routed net that reproduces a
    # span exactly ships the verbatim original next to a byte-identical copy. This
    # is DRC-benign (same-net overlap is permitted) but keeps the output clean.
    # The strip references the FROZEN committed board (_committed_segments,
    # snapshotted by the pipeline's freeze hook), never live pcb_data: a
    # cleanup pass's removals must not masquerade as rip signals (B1).
    _emitted_segs = [_s for _r in results for _s in (_r.get('new_segments') or [])]
    _stale_input_segs = compute_stale_input_segments(
        _orig_seg_by_net, sweep_scope_ids, _committed_segments, _emitted_segs,
        final_ids=_committed_seg_ids)
    if _stale_input_segs:
        dead_end_input_segments = list(dead_end_input_segments) + _stale_input_segs
        print(f"Stripped {len(_stale_input_segs)} stale input segment(s) of "
              f"ripped/re-routed nets not on the final board (#220)")
    # Same for input VIAS (the #220 strip was segments-only): a ripped-existing
    # net's original vias otherwise ship next to its reroute's replacements as
    # same-net drill pairs.
    # Issue #284: strip an original input via of a ripped/re-routed net when it is
    # superseded on the final board (size/drill-aware) OR when the writer will
    # re-emit a via for the same net at the same position -- either way keeping
    # the verbatim original stacks two vias in one hole. The emitted-via set is
    # the writer's: each result's new_vias plus the stub layer-swap vias (same
    # basis as _writelist_copper_209 above).
    _emitted_vias = [_v for _r in results for _v in (_r.get('new_vias') or [])]
    _emitted_vias += list(all_swap_vias)
    stale_input_vias = compute_stale_input_vias(
        _orig_via_by_net, sweep_scope_ids, _committed_vias, _emitted_vias,
        final_ids=_committed_via_ids)
    # Orphan-island removals happen AFTER the freeze snapshot, so their vias
    # look 'committed' to the stale computation -- merge their strip list
    # explicitly (an island's barrel would otherwise ship floating).
    _oi_vias = getattr(_cleanup, 'input_strip_vias', None) or []
    if _oi_vias:
        _known = {id(v) for v in stale_input_vias}
        stale_input_vias = list(stale_input_vias) + \
            [v for v in _oi_vias if id(v) not in _known]
    if stale_input_vias:
        print(f"Stripping {len(stale_input_vias)} stale input via(s) of "
              f"ripped/re-routed nets not on the final board")

    # #508 finding 3: a COMMITTED tap relocation removed a PRE-EXISTING
    # plane-net via + stub from pcb_data. Plane nets are deliberately outside
    # sweep_scope_ids (never in routed_results), so neither strip computation
    # above can see the removal -- without this merge the writer re-emits the
    # removed via from the input text, under a net that has since routed
    # through the vacated pocket: a short in the file only. (The replacement
    # re-tap via ships via all_swap_vias.)
    if state.tap_relocation_removed_segments:
        _known_trs = {id(s) for s in dead_end_input_segments}
        dead_end_input_segments = list(dead_end_input_segments) + \
            [s for s in state.tap_relocation_removed_segments
             if id(s) not in _known_trs]
    if state.tap_relocation_removed_vias:
        _known_trv = {id(v) for v in stale_input_vias}
        stale_input_vias = list(stale_input_vias) + \
            [v for v in state.tap_relocation_removed_vias
             if id(v) not in _known_trv]
    if state.tap_relocation_removed_segments or state.tap_relocation_removed_vias:
        print(f"Stripping {len(state.tap_relocation_removed_segments)} "
              f"segment(s) + {len(state.tap_relocation_removed_vias)} via(s) "
              f"removed by committed tap relocations (#508)")

    # ---- CLOSING THE STRIP LOOP (both fronts) --------------------------------
    # Everything above adds to the strip list by REMEMBERING: each pass reports
    # the input copper it removed, matched by object id(). That is a coverage
    # argument, and coverage arguments fail silently. Measured on this board:
    # the dead-end sweep took SRAM_D0's B.Cu diagonal out of pcb_data AND out of
    # the write-list -- keeping those two consistent, so every in-memory
    # invariant held -- but recorded NO strip, because after a rip/restore cycle
    # the object in pcb_data was no longer the one registered as input copper.
    # The file kept its copy, octolinear smoothing then legitimately routed
    # SRAM_A4 through the vacated corridor (its clearance check saw an empty
    # corridor, correctly), and the two shipped crossing on B.Cu. The
    # KICAD_BOARD_LEDGER audit reported "8/333 net(s) differ" and the run
    # shipped anyway.
    #
    # So finish the list by DERIVATION instead of recollection: any in-scope
    # ORIGINAL segment/via whose geometry is not on the final board is stale,
    # whoever removed it and however deeply nested they were. Geometry, not
    # identity -- identity is exactly what the rip/restore cycle breaks.
    #
    # This is the shared fix: the CLI writer strips these from its input copy,
    # and the GUI gets them in results_data['segments_to_remove'] (#84) to
    # delete from the live board, so neither front can ship copper the engine
    # deleted from its own model.
    # Derived by the shared core (cleanup_pipeline.unreported_input_strips), so
    # the GUI front gets the identical rule and the graphic-exclusion asymmetry
    # is stated in one place rather than re-derived per caller.
    from cleanup_pipeline import unreported_input_strips as _uis
    _wl_segs = [x for _r in results for x in (_r.get('new_segments') or [])]
    _wl_vias = [x for _r in results for x in (_r.get('new_vias') or [])]
    _derived_s, _derived_v = _uis(
        _orig_seg_by_net, _orig_via_by_net, sweep_scope_ids,
        {id(x) for x in dead_end_input_segments},
        {id(x) for x in stale_input_vias},
        pcb_data.segments, pcb_data.vias,
        extra_segments=_wl_segs, extra_vias=_wl_vias)
    if _derived_s or _derived_v:
        dead_end_input_segments = list(dead_end_input_segments) + _derived_s
        stale_input_vias = list(stale_input_vias) + _derived_v
        print(f"Strip loop closed: {len(_derived_s)} original segment(s) and "
              f"{len(_derived_v)} original via(s) are absent from the final "
              f"board but no pass reported them -- stripping (geometry-matched)")

    # Uniform contract, stale-strip edition: mirror the strips into pcb_data
    # (mirror_stale_strip says which, and why not all).
    if mirror_stale_strip(pcb_data, _stale_input_segs, stale_input_vias,
                          _emitted_segs, _emitted_vias):
        bump_copper_epoch(pcb_data)

    # Board-vs-file ledger (KICAD_BOARD_LEDGER=1): audit the pipeline contract
    # now that every strip is known -- per in-scope net, pcb_data must equal
    # the write model (original input copper - strips + emitted results).
    verify_board_file_parity(
        pcb_data, sweep_scope_ids, _orig_seg_by_net, results,
        list(dead_end_input_segments) + list(_stale_input_segs),
        label=' route')

    # Issue #209 fix C: re-check the snapshotted nets against the post-cleanup
    # write-list and report any net a cleanup pass disconnected, listing the
    # dropped copper. A non-empty list here is a cleanup BUG (the routed net was
    # connected and a graph-preserving pass severed it), not a routing failure.
    # The post basis excludes everything the writer will STRIP (cleanup strip
    # lists + stale strips) -- otherwise a strip that disconnects a net is
    # invisible to this gate (the pre basis had no strips, so the comparison
    # stays like-for-like).
    cleanup_disconnected = []
    if _pre_conn_209:
        _post_s_209, _post_v_209 = _writelist_copper_209(
            strip_seg_ids={id(s) for s in dead_end_input_segments}
                          | {id(s) for s in _stale_input_segs},
            strip_via_ids={id(v) for v in stale_input_vias})
        for _nid, (_was_conn, _was_disc, _pre_segsig, _pre_viasig) in _pre_conn_209.items():
            _pads209 = pcb_data.pads_by_net.get(_nid, [])
            _r209 = _cnc209(_nid, _post_s_209.get(_nid, []), _post_v_209.get(_nid, []),
                            _pads209, _zbn_209.get(_nid, []), tolerance=0.02,
                            pcb_data=pcb_data)
            _now_disc = len(_r209.get('disconnected_pads') or [])
            if not ((_was_conn and not _r209.get('connected')) or _now_disc > _was_disc):
                continue
            _net_name = pcb_data.nets[_nid].name if _nid in pcb_data.nets else f"Net {_nid}"
            _post_segsig = {_seg_sig_209(s) for s in _post_s_209.get(_nid, [])}
            _post_viasig = {(round(v.x, 3), round(v.y, 3)) for v in _post_v_209.get(_nid, [])}
            cleanup_disconnected.append({
                'net_name': _net_name,
                'net_id': _nid,
                'disconnected_pads': [
                    {'x': round(p[0], 3), 'y': round(p[1], 3),
                     'component_ref': p[3] if len(p) > 3 else '?'}
                    for p in (_r209.get('disconnected_pads') or [])],
                # sorted: a set of tuples holding a layer NAME iterates in
                # the process's string-hash order, which varies run to run
                'dropped_segments': [
                    {'start': list(sa[0]), 'end': list(sa[1]), 'layer': sa[2]}
                    for sa in sorted(_pre_segsig - _post_segsig)],
                'dropped_vias': [{'x': vx, 'y': vy}
                                 for (vx, vy) in sorted(_pre_viasig - _post_viasig)],
            })
        if cleanup_disconnected:
            print(f"\n{RED}WARNING: post-routing cleanup DISCONNECTED "
                  f"{len(cleanup_disconnected)} completed route(s) "
                  f"(this is a cleanup bug, not a routing failure):{RESET}")
            for _cd in cleanup_disconnected:
                print(f"  {RED}{_cd['net_name']}: dropped "
                      f"{len(_cd['dropped_segments'])} segment(s) + "
                      f"{len(_cd['dropped_vias'])} via(s) -> "
                      f"{len(_cd['disconnected_pads'])} pad(s) now unconnected{RESET}")
                for _dv in _cd['dropped_vias']:
                    print(f"      dropped via @ ({_dv['x']:.3f}, {_dv['y']:.3f})")

    # #1842: every via a via-span step laid joins the span, whichever site
    # built it (the map each was placed on was the span's)
    if config.via_span:
        from via_span import apply_span as _apply_span1842
        _retyped1842 = sum(_apply_span1842(_r.get('new_vias'), config) for _r in results)
        # ... and the stub layer-swap vias, which are in no result
        _retyped1842 += _apply_span1842(all_swap_vias, config)
        if _retyped1842:
            print(f"  Via span: {_retyped1842} via(s) laid by a through-via site "
                  f"written as {config.via_span_type} {config.via_span[0]}-"
                  f"{config.via_span[-1]}")

    # ---- VIA DEDUP (run-7 E3) ----------------------------------------------
    # Failed/partial attempts can leave a result emitting a via at the exact
    # position of a surviving input via, or of another result's via for the
    # same net: identical coords, same span -- two barrels stacked in one
    # hole. KiCad tolerates same-net stacks, so no DRC flags them; they ship
    # silently and read as parser/net rot when the file is inspected later.
    # Drop the duplicates from the write list HERE, before total_vias and the
    # authoritative sweep, so the tally, the sweep, the writer and the GUI
    # results all see the same deduped copper. Same-net only (the key carries
    # net_id): cross-net coincidence is a real short the DRC sweep owns.
    # The key is EXACT, not a proximity bucket: this pass exists to drop
    # byte-identical re-emissions, and only those. Rounding to a coarse grid
    # (the original 0.01mm bucket) is not a tolerance -- it is a bucket, so it
    # both misses duplicates that straddle a bucket edge and can collapse two
    # DISTINCT vias that happen to share one. Quantize instead to the 0.1um
    # the writer itself emits (KiCad's 4-decimal mm text), which makes the key
    # exact for anything that would round-trip through the file identically.
    # drill/size are IN the key: two same-net barrels at one point with
    # different geometry are not interchangeable, so dropping either would be
    # a silent geometry change rather than a duplicate removal. Whatever this
    # pass declines to merge is still censused into summary['stacked_copper'],
    # which is the disclosure that actually matters (KiCad never flags a
    # same-net stack).
    _survive_via_strip = {id(v) for v in stale_input_vias}

    def _via_dedup_key(v):
        return (v.net_id, tuple(v.layers or ()),
                round(v.drill, 4), round(v.size, 4),
                round(v.x, 4), round(v.y, 4))

    _kept_via_keys = set()
    for _lst0 in _orig_via_by_net.values():
        for _v0 in _lst0:
            if id(_v0) not in _survive_via_strip:
                _kept_via_keys.add(_via_dedup_key(_v0))
    for _v0 in all_swap_vias:
        _kept_via_keys.add(_via_dedup_key(_v0))
    _via_dup_dropped = []
    for _r0 in results:
        _nv0 = _r0.get('new_vias') or []
        if not _nv0:
            continue
        _kept0 = []
        for _v0 in _nv0:
            _k0 = _via_dedup_key(_v0)
            if _k0 in _kept_via_keys:
                _via_dup_dropped.append(_v0)
                continue
            _kept_via_keys.add(_k0)
            _kept0.append(_v0)
        if len(_kept0) != len(_nv0):
            _r0['new_vias'] = _kept0
    if _via_dup_dropped:
        # Keep pcb_data == write model: remove the dropped OBJECTS from the
        # board too -- unless the same object also survives as a kept
        # occurrence (the same via listed by two results keeps its first).
        _kept_obj_ids = {id(v) for _r0 in results
                         for v in (_r0.get('new_vias') or [])}
        _drop_obj_ids = {id(v) for v in _via_dup_dropped} - _kept_obj_ids
        if _drop_obj_ids:
            pcb_data.vias = [v for v in pcb_data.vias
                             if id(v) not in _drop_obj_ids]
            bump_copper_epoch(pcb_data)
        print(f"Via dedup: dropped {len(_via_dup_dropped)} duplicate stacked "
              f"via(s) already present at the same position/span for the "
              f"same net")

    # Count total vias from results
    total_vias = sum(len(r.get('new_vias', [])) for r in results)

    # Issue #8: reconcile the reported success counts with the FINAL segment
    # graph -- i.e. the board that will actually be written. This runs AFTER the
    # stale-result drop, snap, phantom drop and dead-end sweep (and pcb_data was
    # synced to the write-list at the stale drop), so pcb_data now matches the
    # output. A net's pads are reconciled at Phase-3 commit, but its copper can
    # change afterwards (a later net's rip-up, the recovery reroute, a dropped
    # superseded result) and leave it split, or a multi-pad net may be routed
    # with a result that never tracked every pad -- either way it would ship as
    # phantom success (neo6502 /GPIO4, glasgow /IO_Banks/IO_Buffer_A/P1). Use the
    # AUTHORITATIVE union-find (check_net_connectivity -- the model
    # filter_already_routed and check_connected.py use); the stricter geometric
    # pad-group split wrongly splits genuinely-connected power/bus nets.
    from check_connected import (check_net_connectivity,
                                 net_break_within_outlines,
                                 net_pad_pairs_within_outlines, failed_pad)
    # Per-net copper as it will be WRITTEN: the input board's original copper
    # MINUS everything the writer strips (cleanup strip lists + the #220/#284
    # stale strips of ripped/re-routed nets) plus the write-list's new copper.
    # NOT pcb_data, which also holds orphan copper from rip/reroute that never
    # reaches the write-list (issue #8). Counting STRIPPED originals here (the
    # pre-fix behavior) graded ripped-and-stripped nets on ghost copper the
    # output file will not contain -- a rip victim whose reroute landed only
    # partially "passed" this sweep on its stripped pre-rip copper and shipped
    # broken with no failure record (T5 zero-copper custody, ulx3s GN12 class).
    _sweep_strip_seg_ids = ({id(s) for s in dead_end_input_segments}
                            | {id(s) for s in _stale_input_segs})
    _sweep_strip_via_ids = {id(v) for v in stale_input_vias}
    _segs_by_net: Dict[int, list] = {
        nid: [s for s in lst if id(s) not in _sweep_strip_seg_ids]
        for nid, lst in _orig_seg_by_net.items()}
    _vias_by_net: Dict[int, list] = {
        nid: [v for v in lst if id(v) not in _sweep_strip_via_ids]
        for nid, lst in _orig_via_by_net.items()}
    for _r0 in results:
        for _s in _r0.get('new_segments', []):
            _segs_by_net.setdefault(_s.net_id, []).append(_s)
        for _v in _r0.get('new_vias', []):
            _vias_by_net.setdefault(_v.net_id, []).append(_v)
    # Include the stub layer-swap vias the writer adds to the output (issue
    # #292): they are not in any result's new_vias, and the original-copper
    # snapshot predates them, so without this every layer-swapped net's pad
    # looks disconnected and ships as a phantom "failed multi-point" entry.
    for _v in all_swap_vias:
        _vias_by_net.setdefault(_v.net_id, []).append(_v)
    # Swap reuse-connector segments too (#508 finding 13): all_swap_segments
    # is written to the output but is in no result's new_segments, so
    # omitting it here severs layer-swapped stubs from their pads in this
    # sweep's model -- phantom failed_multipoint entries.
    for _s in all_swap_segments:
        _segs_by_net.setdefault(_s.net_id, []).append(_s)

    # ---- CLOSE SAME-NET VIAS: FOLD (#1543) ----------------------------------
    # Same-net vias are not obstacles to each other, so a route can land two
    # of its own vias a grid cell apart (overlapping drills). Fold each such
    # pair onto one via, bridging every layer's track to it, on the write
    # model, the results and the board alike; whatever cannot be folded is
    # named by the #1414 census below. Both fronts: this is the engine.
    if not _ckpt_stop:
        _n1543, _nets1543 = merge_close_route_vias(
            results, _segs_by_net, _vias_by_net, pcb_data, config)
        if _n1543:
            total_vias = sum(len(r.get('new_vias', [])) for r in results)
            from obstacle_cache import refresh_net_obstacles  # #806
            refresh_net_obstacles(state.working_obstacles,
                                  state.net_obstacles_cache, pcb_data, config,
                                  sorted(_nets1543))

    # ---- STACKED-COPPER SURFACING (run-7 E3) -------------------------------
    # The dedup above drops the attributable duplicates; census what is STILL
    # stacked on the write model (duplicate same-net segments, coincident
    # same-net vias) and surface it in the summary. check_drc stays silent on
    # same-net stacks by design (KiCad permits them), so without this the
    # only way to see one was to read the raw file.
    stacked_copper_findings = []
    try:
        from check_weird import stacked_copper_over_model
        stacked_copper_findings = stacked_copper_over_model(
            _segs_by_net, _vias_by_net,
            lambda _n: (pcb_data.nets[_n].name if _n in pcb_data.nets
                        else f"Net {_n}"))
    except Exception as _swe:
        print(f"  (stacked-copper check failed: {_swe})")
    if stacked_copper_findings:
        print(f"\n{RED}WARNING: {len(stacked_copper_findings)} stacked-copper "
              f"finding(s) on the write model (same-net duplicates KiCad "
              f"will not flag):{RESET}")
        for _f in stacked_copper_findings[:8]:
            print(f"  {RED}{_f['net']} {_f['layer']}: {_f['detail']}{RESET}")
        if len(stacked_copper_findings) > 8:
            print(f"  {RED}... and {len(stacked_copper_findings) - 8} more{RESET}")

    # ---- CLOSE SAME-NET VIAS (#1414) ----------------------------------------
    # A pair of this run's vias under the drill hole-to-hole floor that the
    # fold above could not join onto one via (no bridge clears, or the kept
    # via does not span the dropped one's layers). Name every such pair;
    # check_drc grades it as VIA-DRILL-HOLE.
    close_via_findings = []
    try:
        from check_weird import close_same_net_via_pairs
        _new_via_ids = {id(_v) for _r0 in results
                        for _v in _r0.get('new_vias', [])}
        close_via_findings = close_same_net_via_pairs(
            _vias_by_net, lambda _v: id(_v) in _new_via_ids,
            own_net_hole_spacing(config),
            lambda _n: (pcb_data.nets[_n].name if _n in pcb_data.nets
                        else f"Net {_n}"))
    except Exception as _cve:
        print(f"  (close-via check failed: {_cve})")
    if close_via_findings:
        print(f"\n{RED}WARNING: {len(close_via_findings)} same-net via pair(s) "
              f"closer than the {own_net_hole_spacing(config)} mm drill "
              f"hole-to-hole floor that no fold onto one via could join "
              f"(check_drc grades VIA-DRILL-HOLE):{RESET}")
        for _f in close_via_findings[:8]:
            print(f"  {RED}{_f['net']}: ({_f['via_a'][0]}, {_f['via_a'][1]}) "
                  f"and ({_f['via_b'][0]}, {_f['via_b'][1]}), drills "
                  f"{_f['drill_gap_mm']} mm apart{RESET}")
        if len(close_via_findings) > 8:
            print(f"  {RED}... and {len(close_via_findings) - 8} more{RESET}")

    # ---- DIFFERENT-NET CROSSINGS (#1375) ------------------------------------
    # Two nets' tracks crossing on one layer are a short that no clearance
    # setting forgives. Audit the copper about to be written and name every
    # such pair this run laid, instead of reporting `failed 0` over it.
    crossing_findings = []
    try:
        from check_weird import different_net_crossings
        _new_seg_ids = {id(_s) for _r0 in results
                        for _s in _r0.get('new_segments', [])}
        _new_seg_ids |= {id(_s) for _s in all_swap_segments}
        crossing_findings = different_net_crossings(
            _segs_by_net, lambda _s: id(_s) in _new_seg_ids,
            lambda _n: (pcb_data.nets[_n].name if _n in pcb_data.nets
                        else f"Net {_n}"))
    except Exception as _xe:
        print(f"  (crossing check failed: {_xe})")
    if crossing_findings:
        print(f"\n{RED}WARNING: {len(crossing_findings)} different-net "
              f"track crossing(s) on the write model (a short; KiCad "
              f"tracks_crossing, check_drc SEGMENT-CROSSING):{RESET}")
        for _f in crossing_findings[:8]:
            print(f"  {RED}{_f['net_a']} x {_f['net_b']} on {_f['layer']} at "
                  f"({_f['at'][0]}, {_f['at'][1]}){RESET}")
        if len(crossing_findings) > 8:
            print(f"  {RED}... and {len(crossing_findings) - 8} more{RESET}")

    _zones_by_net: Dict[int, list] = {}
    for _z in getattr(pcb_data, 'zones', []) or []:
        _zones_by_net.setdefault(_z.net_id, []).append(_z)
    # (pairs_total, pairs_connected) per graded net, outline-aware -- raw
    # material for the pad-pair tallies emitted with the summary (#409
    # follow-up). Filled by the sweep below and by the straggler grading at
    # summary time.
    _pad_pair_stats: Dict[int, Tuple[int, int]] = {}
    # #734: nets this run actually DISTURBED -- the only pre-existing
    # candidates whose brokenness is this run's to report and to hand the
    # final reconciliation. Everything else with an is_existing_route
    # custody entry was merely rip-ELIGIBLE.
    _pe_reg734 = getattr(state, 'preexisting_registered', None) or set()
    _scope734 = ({nid for _nm, nid in single_ended_nets}
                 | set(all_net_ids_to_route or ()))
    _pe_disturbed_audit = (set(_pe_ripped_reg)
                           | set(getattr(state, 'casualty_custody', {}) or {})
                           | set(state.collision_refused_net_ids or set())
                           | {s.net_id for s in _stale_input_segs}
                           | {v.net_id for v in stale_input_vias}
                           | set(force_ripped or {})
                           | {nid for nid, v in
                              (getattr(state, 'terminal_restores', None)
                               or {}).items() if v != 'full'})
    if os.environ.get('KICAD_SCOPE_DEBUG'):
        _b734 = {
            'ripped_reg': set(_pe_ripped_reg),
            'casualty': set(getattr(state, 'casualty_custody', {}) or {}),
            'collision': set(state.collision_refused_net_ids or set()),
            'stale_segs': {s.net_id for s in _stale_input_segs},
            'stale_vias': {v.net_id for v in stale_input_vias},
            'force': set(force_ripped or {}),
            'trestore': {nid for nid, v in
                         (getattr(state, 'terminal_restores', None)
                          or {}).items() if v != 'full'},
        }
        from net_queries import short_net_names as _snn734
        _short734 = _snn734(pcb_data)
        for _bk, _bs in _b734.items():
            if _bs:
                _nmz = sorted((_short734.get(pcb_data.nets[n].name, pcb_data.nets[n].name)
                               if n in pcb_data.nets else str(n))
                              for n in _bs)[:12]
                print(f"  [scope-dbg] disturbed[{_bk}] = {len(_bs)}: {_nmz}")
    for _nid, _res in routed_results.items():
        if _nid in state.diff_pair_by_net_id:
            continue  # diff pairs report via their own path
        _pads = pcb_data.pads_by_net.get(_nid, [])
        if len(_pads) < 2:
            continue
        # #734 reconcile scoping: every pre-existing rip CANDIDATE gets a
        # routed_results entry (custody registration, is_existing_route),
        # so on a narrow --nets run this audit minted failed_pads for the
        # WHOLE board's open stub nets and the final reconciliation then
        # routed all of them (measured: a 2-net run on a mid-chain board
        # routed 48 extras, with the reconcile pricing layers on its own
        # AUTO ladder -- different economics than the requested nets).
        # Candidacy makes a net rip-ELIGIBLE; responsibility transfers at
        # an ACTUAL rip. An is_existing_route entry whose net this run
        # never disturbed is neither this run's failure nor the
        # reconcile's to route: a net the run ripped is in the
        # _preexisting_rips registry (or its entry was replaced by the
        # rip/restore machinery, dropping the flag) and still audits.
        if os.environ.get('KICAD_SCOPE_DEBUG'):
            from net_queries import short_net_names as _snn734b
            _nm734 = (_snn734b(pcb_data).get(pcb_data.nets[_nid].name, pcb_data.nets[_nid].name)
                      if _nid in pcb_data.nets else str(_nid))
            print(f"  [scope-dbg] audit {_nm734}: registered="
                  f"{_nid in _pe_reg734} "
                  f"requested={_nid in _scope734} "
                  f"disturbed={_nid in _pe_disturbed_audit}")
        if (_nid in _pe_reg734 and _nid not in _scope734
                and _nid not in _pe_disturbed_audit):
            # Clear, don't just skip: an earlier stage may have stamped
            # failed_pads_info on this untouched candidate's entry, and
            # the failed_multipoint export below reads the flag verbatim.
            if _res.get('failed_pads_info'):
                _res['failed_pads_info'] = []
            continue
        _r = check_net_connectivity(
            _nid, _segs_by_net.get(_nid, []), _vias_by_net.get(_nid, []),
            _pads, _zones_by_net.get(_nid, []), tolerance=0.02,
            pcb_data=pcb_data)
        # #479 multi-board: pads split only ACROSS board outlines are not
        # failures (no copper can join them); keep within-outline breaks.
        _broken, _dp = net_break_within_outlines(pcb_data, _r)
        if _dp:
            _res['failed_pads_info'] = [failed_pad(_pads, _p) for _p in _dp]
        elif _res.get('failed_pads_info'):
            # Authoritatively connected now: drop a stale (stricter-model or
            # pre-rip) failure flag so the net is not reported as a phantom fail.
            _res['failed_pads_info'] = []
        # Issue #184: re-derive the multi-point pad counts from this same
        # authoritative union-find (which credits pads reached via planes/zones,
        # fanout stubs, and rip-up/retry reroutes), not the per-net MST edge tally
        # gathered during routing -- otherwise the headline under-reports
        # connectivity (e.g. upsy_desky 73/101) on boards check_connected.py
        # confirms fully connected, and the tap-retry loop chases already-connected
        # pads. Match check_connected.py semantics: count over all of the net's pads.
        if _res.get('is_multipoint'):
            _res['tap_pads_total'] = len(_pads)
            _res['tap_pads_connected'] = len(_pads) - len(_dp)
        # #409 follow-up: keep this net's outline-aware pair credit for the
        # pad-pair tallies (num_components is otherwise discarded by this
        # sweep). Cross-outline gaps are neither routable nor open (#479).
        _pad_pair_stats[_nid] = net_pad_pairs_within_outlines(
            pcb_data, _r, _pads)

    # Collect multi-point tap routing stats and failed pad details
    tap_pads_connected = 0
    tap_pads_total = 0
    tap_edges_routed = 0
    tap_edges_failed = 0
    multipoint_nets = 0
    failed_multipoint = []  # List of {net_name, net_id, failed_pads: [...]}
    for net_id, result in routed_results.items():
        if result.get('is_multipoint'):
            multipoint_nets += 1
            tap_pads_connected += result.get('tap_pads_connected', 0)
            tap_pads_total += result.get('tap_pads_total', 0)
            tap_edges_routed += result.get('tap_edges_routed', 0)
            tap_edges_failed += result.get('tap_edges_failed', 0)
        # Collect failed pad details for any net with unreached pads. Issue #8:
        # non-multipoint multi-pad nets can also end disconnected (glasgow P1),
        # so this is no longer gated on is_multipoint.
        failed_pads_info = result.get('failed_pads_info', [])
        if failed_pads_info:
            net_name = pcb_data.nets[net_id].name if net_id in pcb_data.nets else f"Net {net_id}"
            failed_multipoint.append({
                'net_name': net_name,
                'net_id': net_id,
                'failed_pads': failed_pads_info
            })

    # ---- COVERAGE GATE (T5 zero-copper custody) ----------------------------
    # Invariant: a net this run DISTURBED must not ship broken and unreported.
    # The sweep above only covers routed_results; a net OUTSIDE it -- skipped as
    # "already fully connected", or a pre-existing rippable net -- can still be
    # broken by this run (ripped by the rip-up ladder and never restored, its
    # restore refused, or its input copper stale-stripped). Those nets are in no
    # failure list, so the final reconciliation never retried them and they
    # shipped at ZERO copper with no owner (ulx3s GN8/GP2/GN22). Check every
    # disturbed, unclassified, multi-pad net against the WRITTEN copper and
    # report the broken ones as failed_multipoint entries -- which both surfaces
    # them honestly in the summary/JSON and feeds them to the end-of-run
    # reconciliation retry below.
    coverage_gate_nets = []
    _cov_disturbed = (set(getattr(state, 'casualty_custody', {}) or {})
                      | set(state.collision_refused_net_ids or set())
                      | {s.net_id for s in _stale_input_segs}
                      | {v.net_id for v in stale_input_vias}
                      # #468 follow-up: a broken terminal restore ('full_open'
                      # / 'stub') puts the original copper BACK, unwinding the
                      # stale-strip signal above -- without this the net leaves
                      # the disturbed set and ships open, unreported.
                      | {nid for nid, v in
                         (getattr(state, 'terminal_restores', None) or {}).items()
                         if v != 'full'})
    _cov_classified = {nid for _, nid in single_ended_nets} | set(routed_results)
    for _nid in sorted((_cov_disturbed & sweep_scope_ids) - _cov_classified):
        _pads = pcb_data.pads_by_net.get(_nid, [])
        if len(_pads) < 2:
            continue
        _r = check_net_connectivity(
            _nid, _segs_by_net.get(_nid, []), _vias_by_net.get(_nid, []),
            _pads, _zones_by_net.get(_nid, []), tolerance=0.02,
            pcb_data=pcb_data)
        # #479 multi-board: only within-outline breaks gate coverage.
        _broken, _dp = net_break_within_outlines(pcb_data, _r)
        if not _broken or not _dp:
            continue
        _net_name = pcb_data.nets[_nid].name if _nid in pcb_data.nets else f"Net {_nid}"
        print(f"{RED}COVERAGE GATE: {_net_name} was disturbed by this run "
              f"(ripped/stripped) and ships with {len(_dp)} disconnected "
              f"pad(s) -- reporting as failed and queuing for the final "
              f"reconciliation{RESET}")
        coverage_gate_nets.append(_net_name)
        failed_multipoint.append({
            'net_name': _net_name,
            'net_id': _nid,
            'failed_pads': [failed_pad(_pads, _p) for _p in _dp],
        })

    # ---- FRAGMENT SWEEP -----------------------------------------------------
    # The grading verdict above is pad-oriented: a zone-less net can grade
    # "connected" while its copper sits in several KiCad islands (run 6's
    # VCC3V3: 25/27 reported, 7 islands real). Census every such net with the
    # strict-fragment model and report splits honestly. DISCLOSURE ONLY since
    # the #578 fragment gate was removed for main parity and ported back: these
    # entries name the splits, they no longer re-queue the net for routing.
    fragmented_nets = []
    _frag_already = {m['net_id'] for m in failed_multipoint}
    for _nid, _res in sorted(routed_results.items()):
        if _nid in _frag_already or _zones_by_net.get(_nid):
            continue
        # #734: an untouched pre-existing candidate's fragmented input
        # copper (e.g. a fanout stub at each end of an unrouted net) is
        # the CHAIN's business, not this run's -- without this gate the
        # sweep re-enrolled every net the audit gate had just scoped out.
        if (_nid in _pe_reg734 and _nid not in _scope734
                and _nid not in _pe_disturbed_audit):
            continue
        _segs = _segs_by_net.get(_nid, [])
        if not _segs:
            continue
        try:
            from check_connected import net_copper_fragments
            from routing_common import _max_fragments_within_one_outline
            _frag = net_copper_fragments(
                _nid, _segs, _vias_by_net.get(_nid, []),
                pcb_data.pads_by_net.get(_nid, []), [], pcb_data=pcb_data)
            _nf = _max_fragments_within_one_outline(
                pcb_data, _frag['fragment_anchors'])
        except Exception:
            continue
        if _nf <= 1:
            continue
        _net_name = (pcb_data.nets[_nid].name if _nid in pcb_data.nets
                     else f"Net {_nid}")
        # Same #659 rule as the fragment gate in filter_already_routed, and
        # the same trap: STRICT pad-less-ness is not "dead". Ask the
        # authoritative graph which copper is dead, drop it, and re-count --
        # only if the remainder is whole does the reconciliation have nothing
        # to route (it would otherwise weld to copper the late sweep deletes).
        try:
            from check_connected import net_dead_copper as _ndc659
            _dead_s659, _dead_v659 = _ndc659(
                pcb_data, _nid, _segs, _vias_by_net.get(_nid, []),
                pcb_data.pads_by_net.get(_nid, []), [])
        except Exception:
            _dead_s659, _dead_v659 = [], []
        if _dead_s659 or _dead_v659:
            _ds659 = {id(s) for s in _dead_s659}
            _dv659 = {id(v) for v in _dead_v659}
            try:
                _frag2_659 = net_copper_fragments(
                    _nid, [s for s in _segs if id(s) not in _ds659],
                    [v for v in _vias_by_net.get(_nid, [])
                     if id(v) not in _dv659],
                    pcb_data.pads_by_net.get(_nid, []), [], pcb_data=pcb_data)
                _nf2_659 = _max_fragments_within_one_outline(
                    pcb_data, _frag2_659['fragment_anchors'])
            except Exception:
                _nf2_659 = _nf
            if _nf2_659 <= 1:
                from check_connected import dead_copper_fate
                print(f"  Fragment sweep: {_net_name} grades pad-connected "
                      f"and every extra fragment is DEAD copper "
                      f"({len(_dead_s659)} segment(s), {len(_dead_v659)} "
                      f"via(s) tied to no pad or pour) -- not a route (#659); "
                      f"not queued for the reconciliation: "
                      f"{dead_copper_fate(_dead_s659, _dead_v659)}")
                continue
        print(f"{RED}FRAGMENT SWEEP: {_net_name} grades pad-connected but its "
              f"copper is {_nf} separate fragment(s) "
              f"({_frag['padless_fragments']} pad-less) -- reporting as "
              f"failed and queuing for the final reconciliation{RESET}")
        fragmented_nets.append(_net_name)
        failed_multipoint.append({
            'net_name': _net_name,
            'net_id': _nid,
            'failed_pads': [
                {'x': _x, 'y': _y, 'component_ref': '?', 'pad_number': '?'}
                for (_x, _y) in _frag['fragment_anchors'][1:]],
        })

    # ---- ORACLE SUMMARY CHECK (KICAD_ORACLE_SUMMARY) ------------------------
    # KiCad's own connectivity over the AS-WRITTEN board, once per run.
    # Strictly ADDITIVE: it can only add failure disclosure (kicad-cli's
    # threaded connectivity is nondeterministic, so it never reclassifies a
    # failure as success). Entries land in failed_multipoint BEFORE the
    # reconcile gate reads it, so oracle-open nets are retried automatically.
    # OPT-IN: KICAD_ORACLE_SUMMARY=1 ENABLES this; it is OFF by default and
    # this comment used to claim the opposite. It was reverted from default-on
    # under #675 for a good reason -- it appends to failed_multipoint, which
    # the reconcile gate reads, so it CHANGES COPPER, which made routing
    # depend on whether kicad-cli happens to be installed (lora_v3: 7 DRC
    # without KiCad, 0 with) and silently broke A/B comparability. Disclosure
    # may be environment-dependent; copper may not. Do not flip this default
    # without answering that. The GUI path (return_results) skips regardless
    # (in-memory board, file fidelity unavailable) with disclosure.
    oracle_open: Dict[str, int] = {}
    # #659: the GENUINE opens among the flagged links -- both endpoints on
    # live copper -- kept in kicad_unconnected's own shape so the final
    # reconciliation can route the exact endpoints (#572 forced links)
    # instead of re-deriving them and skipping the net as already connected.
    _oracle_open_links: List = []
    oracle_check = 'skipped'
    if not (final_reconcile and not skip_routing and output_file
            and not return_results):
        oracle_check = ('skipped (in-memory board)' if return_results
                        else 'skipped')
    elif not env_knobs.ORACLE_SUMMARY:
        oracle_check = 'disabled'
    else:
        try:
            from kicad_oracle import find_kicad_cli, kicad_unconnected
            _ocli = find_kicad_cli()
        except Exception:
            _ocli = None
        if not _ocli:
            oracle_check = 'unavailable'
            print("  (oracle summary check: kicad-cli not found -- "
                  "in-process grading only)")
        else:
            import tempfile as _otf
            _staged = None
            try:
                _tf = _otf.NamedTemporaryFile(suffix='.kicad_pcb',
                                              delete=False)
                _tf.close()
                _staged = _tf.name
                _ow = write_routed_output(
                    input_file=input_file, output_file=_staged,
                    results=results,
                    all_segment_modifications=all_segment_modifications,
                    all_swap_vias=all_swap_vias,
                    all_swap_segments=all_swap_segments,
                    target_swap_info=[],
                    single_ended_target_swap_info=single_ended_target_swap_info,
                    pad_swaps=pad_swaps, pcb_data=pcb_data,
                    debug_lines=[], exclusion_zone_lines=[],
                    boundary_debug_labels=[], skip_routing=skip_routing,
                    add_teardrops=False,
                    segments_to_remove=dead_end_input_segments,
                    vias_to_remove=stale_input_vias)
                # #650: the staged board's sibling project is the INPUT's
                # (seed_project_for_output), whose declared floors are LOOSER
                # than the ones this run routed to -- the zone filler then
                # pulls the pours back further than the shipped board's will
                # and this check over-reports opens. Its entries land in
                # failed_multipoint before the reconcile gate reads them, so
                # a phantom open costs a real retry. Grade at what ships --
                # which, with the writeback off, IS the input's project
                # (#1285).
                if env_knobs.INRUN_FLOOR_SYNC and fix_drc_settings:
                    try:
                        from fix_kicad_drc_settings import apply_routed_floors
                        apply_routed_floors(_staged,
                                            clearance=config.clearance,
                                            edge_clearance=_edge_for_project(config),
                                            clamp_nondefault_netclasses=False,
                                            record=False)
                    except Exception as _e650:
                        print(f"  (in-run DRC floor sync skipped: {_e650})")
                _links = (kicad_unconnected(_staged, _ocli) if _ow else None)
                if _links is None:
                    oracle_check = 'failed'
                else:
                    oracle_check = 'ok'
                    _scope_names = {pcb_data.nets[_n].name
                                    for _n in (set(routed_results)
                                               | sweep_scope_ids)
                                    if _n in pcb_data.nets}
                    _zone_names = {pcb_data.nets[_z].name
                                   for _z in _zones_by_net
                                   if _z in pcb_data.nets}
                    _flagged = {m['net_name'] for m in failed_multipoint}
                    _by_net: Dict[str, list] = {}
                    for _net, _a, _b in _links:
                        if (_net in _scope_names
                                and _net not in _zone_names):
                            _by_net.setdefault(_net, []).append((_a, _b))
                    # #659: KiCad saying "open" does NOT say which repair is
                    # called for, and the three answers are different
                    # operations. Classify each link by what its endpoints
                    # actually sit on:
                    #   live <-> live -> a GENUINE open; weld it (and hand the
                    #       reconciliation the EXACT endpoints, or its own
                    #       model skips the net as already connected).
                    #   pad-less end -> rip/reroute DEBRIS; it conducts
                    #       nothing, so welding adds dead metal. The late
                    #       orphan sweep deletes it at the end of the run.
                    #   graphic end -> net-tagged copper ART (#337) that
                    #       reaches no pad: KiCad conducts through it, and it
                    #       is immutable. The route step's own pass routes to
                    #       it (art_terminals, #659); this recheck's weld does
                    #       not.
                    # Measured over the recorded corpus the zone-less signal
                    # links split 9 pad-less / 36 graphic / 6 live, so
                    # enrolling all of them sends the router after 45 links it
                    # cannot help -- which is exactly what cost spartan6 448s
                    # and bred three fresh debris nets.
                    from check_connected import classify_unconnected_link
                    _routable_layers659 = set(config.layers or [])
                    for _net, _pairs in sorted(_by_net.items()):
                        oracle_open[_net] = len(_pairs)
                        if _net in _flagged:
                            continue
                        _onid = next((i for i, n in pcb_data.nets.items()
                                      if n.name == _net), None)
                        _genuine659, _debris659, _art659 = [], 0, 0
                        for (_a, _b) in _pairs:
                            try:
                                _ca, _cb = classify_unconnected_link(
                                    pcb_data, _onid, _a, _b,
                                    _a[3] if len(_a) > 3 else None,
                                    _b[3] if len(_b) > 3 else None)
                            except Exception:
                                _ca = _cb = 'unknown'
                            if 'graphic' in (_ca, _cb):
                                _art659 += 1
                            elif 'padless' in (_ca, _cb):
                                _debris659 += 1
                            elif _ca == 'live' and _cb == 'live':
                                _genuine659.append((_a, _b))
                        if not _genuine659:
                            _why659 = []
                            if _debris659:
                                _why659.append(
                                    f"{_debris659} to pad-less debris (the "
                                    f"late orphan sweep removes it, but "
                                    f"keeps locked or sense-held copper)")
                            if _art659:
                                _why659.append(
                                    f"{_art659} to net-tagged copper GRAPHICS "
                                    f"no pad reaches (an island the route "
                                    f"step's art terminal did not join, #659)")
                            print(f"  ORACLE CHECK: {_net}: KiCad reports "
                                  f"{len(_pairs)} open link(s), none weldable"
                                  + (" -- " + "; ".join(_why659)
                                     if _why659 else "")
                                  + " -- not queued for the reconciliation "
                                    "(#659)")
                            continue
                        print(f"{RED}ORACLE CHECK: {_net}: KiCad reports "
                              f"{len(_genuine659)} GENUINE open link(s) the "
                              f"in-process grading passed -- reporting as "
                              f"failed and queuing for the final "
                              f"reconciliation{RESET}")
                        failed_multipoint.append({
                            'net_name': _net,
                            'net_id': _onid if _onid is not None else -1,
                            'oracle_only': True,
                            'failed_pads': [
                                {'x': _a[0], 'y': _a[1],
                                 'component_ref': '?', 'pad_number': '?'}
                                for (_a, _b) in _genuine659],
                        })
                        # Forward only links the weld router can actually
                        # take: route_oracle_links returns on the FIRST
                        # failure and discards the copper of every link
                        # already routed for that net, so one endpoint on a
                        # layer outside this run's stack would abort the rest.
                        for (_a, _b) in _genuine659:
                            if (len(_a) > 2 and len(_b) > 2
                                    and _a[2] in _routable_layers659
                                    and _b[2] in _routable_layers659):
                                _oracle_open_links.append((_net, _a, _b))
            except Exception as _oe:
                oracle_check = 'failed'
                print(f"  (oracle summary check failed: {_oe})")
            finally:
                # ...and every sibling write_routed_output seeded beside it
                # (copy_board's shared SIBLING_EXTS, #1286).
                from copy_board import SIBLING_EXTS as _sib_o
                for _p in ((_staged,) if _staged else ()):
                    for _s in (_p,) + tuple(os.path.splitext(_p)[0] + _e
                                            for _e in _sib_o):
                        try:
                            os.unlink(_s)
                        except OSError:
                            pass

    # Derive final counts set-based from this run's scope rather than the loop
    # counters (issue #87): a net with unconnected pads is not fully routed, and
    # a net ripped during Phase 3 whose re-route failed never reaches the failure
    # counter.
    scope_ids = {nid for _, nid in single_ended_nets}
    failed_multipoint_ids = {m['net_id'] for m in failed_multipoint}
    fully_routed_ids = {nid for nid in scope_ids
                        if nid in routed_results and nid not in failed_multipoint_ids}
    successful = len(fully_routed_ids)
    failed = len(scope_ids) - successful

    # Now classify each net for the summary. A net only counts as routed_single
    # if it is fully connected (issue #189): one that routed a result but left
    # pads disconnected (a failed MST edge) is in failed_multipoint_ids and is
    # NOT routed. failed_single stays "no result at all" so the place/route loop
    # does not double-count it (its deficit is already in mp_deficit). The third
    # bucket, open_single, names the nets BETWEEN those two: a kept result whose
    # copper still leaves pads disconnected. Multipoint nets are excluded from
    # it -- their shortfall is already priced pad-by-pad in the multipoint
    # deficit, and counting the net again would double-charge it; a
    # non-multipoint open net previously contributed to NO count at all, so a
    # verdict of failed_single + pad-deficit read 0 while the board shipped
    # open (run-7 west-fan class).
    routed_single = []
    failed_single = []
    failed_single_ids = []  # Track IDs for history output
    open_single = []
    open_single_ids = []
    for net_name, net_id in single_ended_nets:
        if net_id in fully_routed_ids:
            routed_single.append(net_name)
        elif net_id not in routed_results \
                or routed_results[net_id].get('rescue_terrain'):
            # rescue_terrain = tap-only escape copper with zero connectivity
            # progress (net_rescue): the net is still entirely unrouted, so
            # it stays a clean failure -- the terrain copper is disclosed by
            # the rescue summary, not by reclassifying the net as open.
            failed_single.append(net_name)
            failed_single_ids.append(net_id)
        elif not routed_results[net_id].get('is_multipoint'):
            open_single.append(net_name)
            open_single_ids.append(net_id)

    # Nets the BOARD makes unroutable: one of their pads is already shorted to
    # another net as drawn (another net's pad on it, or another part's copper),
    # so no copper can land there without that short. Named here rather than
    # left in the open counts, because the fix is the board's, not a retry's.
    unroutable_as_designed = []
    try:
        _open_ids = (set(failed_single_ids) | set(open_single_ids)
                     | {m['net_id'] for m in failed_multipoint
                        if m.get('net_id', -1) > 0})
        if _open_ids:
            from check_pads import pads_shorted_as_drawn
            unroutable_as_designed = pads_shorted_as_drawn(pcb_data, _open_ids)
    except Exception as _uad:                                  # noqa: BLE001
        print(f"  (unroutable-as-designed check skipped: {_uad})")

    # Print human-readable summary
    print("\n" + "=" * 60)
    print("Routing complete")
    print("=" * 60)
    if single_ended_nets:
        if failed_single or open_single:
            _bad_bits = []
            if failed_single:
                _bad_bits.append(f"{len(failed_single)} FAILED")
            if open_single:
                _bad_bits.append(f"{len(open_single)} OPEN")
            print(f"  {RED}Single-ended:  {len(routed_single)}/{len(single_ended_nets)} routed ({', '.join(_bad_bits)}){RESET}")
        else:
            print(f"  Single-ended:  {len(routed_single)}/{len(single_ended_nets)} routed")
    if multipoint_nets > 0:
        tap_pads_failed = tap_pads_total - tap_pads_connected
        if tap_pads_failed > 0:
            print(f"  {RED}Multi-point:   {tap_pads_connected}/{tap_pads_total} pads connected ({tap_pads_failed} FAILED){RESET}")
        else:
            print(f"  Multi-point:   {tap_pads_connected}/{tap_pads_total} pads connected ({multipoint_nets} nets)")
    if ripup_success_pairs:
        print(f"  Rip-up success: {len(ripup_success_pairs)} (routes that ripped blockers)")
    if rerouted_pairs:
        print(f"  Rerouted:      {len(rerouted_pairs)} (ripped nets re-routed)")
    if single_ended_target_swaps:
        from target_swap import summarize_target_swaps
        swap_pairs = summarize_target_swaps(single_ended_target_swaps)
        print(f"  Target swaps:  {len(swap_pairs)}")
    print(f"  Total vias:    {total_vias}")
    print(f"  Search time:   {total_time:.2f}s (net search only, not the whole run)")
    print(f"  Iterations:    {total_iterations:,}")
    _frag = getattr(config, '_fragility_field', None)
    if _frag is not None and _frag.refreshes:
        print(f"  Fragility refresh (#466): {_frag.refreshes} windows, "
              f"{_frag.refresh_s:.2f}s total")
    _frag = None                    # (let go of with the run's own maps, below: 300 MB on a board of many pours)
    from history_congestion import print_history_summary
    print_history_summary(config)

    # Print detailed failure summary
    if failed_single:
        print(f"\n{RED}Failed single-ended nets:{RESET}")
        for net_name in failed_single:
            print(f"  {RED}{net_name}{RESET}")
    if open_single:
        # A kept result is NOT a connection: these nets ship copper with pads
        # still disconnected (pad detail follows in the multi-point list).
        print(f"\n{RED}Routed-but-OPEN single-ended nets (result kept, pads disconnected):{RESET}")
        for net_name in open_single:
            print(f"  {RED}{net_name}{RESET}")
    if failed_multipoint:
        print(f"\n{RED}Failed multi-point connections:{RESET}")
        for item in failed_multipoint:
            net_name = item['net_name']
            for pad in item['failed_pads']:
                print(f"  {RED}{net_name}: {pad['component_ref']} pad {pad['pad_number']} at ({pad['x']:.2f}, {pad['y']:.2f}) not connected{RESET}")
    if unroutable_as_designed:
        print(f"\n{RED}Unroutable as designed: a pad is shorted to another net "
              f"before any routing (fix the board, not the route):{RESET}")
        for _r in unroutable_as_designed:
            _what = ('pad ' + _r['foreign'] if _r['by'] == 'pad'
                     else _r['foreign'] + "'s copper")
            print(f"  {RED}{_r['net']}: pad {_r['pad']} overlaps {_what} "
                  f"({', '.join(_r['foreign_nets'])}){RESET}")

    # Print history for all failed nets (helps debug why they failed) --
    # open nets included: their history shows which attempt left the stub.
    if failed_single_ids or open_single_ids:
        print_failed_net_histories(state, failed_single_ids + open_single_ids,
                                   pcb_data)

    from target_swap import summarize_target_swaps  # cycle-safe swap list (#380)
    summary = {
        'routed_single': routed_single,
        'failed_single': failed_single,
        # Nets with a KEPT result whose pads are still disconnected (their pad
        # detail is in failed_multipoint). Excludes multipoint nets, whose
        # shortfall is already the multipoint pad deficit -- so a verdict may
        # safely count len(failed_single) + len(open_single) + pad-deficit.
        'open_single': open_single,
        'failed_multipoint': [
            {
                'net_name': item['net_name'],
                'failed_pads': [
                    {'component_ref': p['component_ref'], 'pad_number': p['pad_number'], 'x': p['x'], 'y': p['y']}
                    for p in item['failed_pads']
                ]
            }
            for item in failed_multipoint
        ],
        'multipoint_nets': multipoint_nets,
        'multipoint_pads_connected': tap_pads_connected,
        'multipoint_pads_total': tap_pads_total,
        'multipoint_edges_routed': tap_edges_routed,
        'multipoint_edges_failed': tap_edges_failed,
        'ripup_success_pairs': sorted(ripup_success_pairs),
        'rerouted_pairs': sorted(rerouted_pairs),
        'single_ended_target_swaps': [{'net1': k, 'net2': v} for k, v in summarize_target_swaps(single_ended_target_swaps)],
        'layer_swaps': total_layer_swaps,
        'successful': successful,
        'failed': failed,
        'total_time': round(total_time, 2),
        'total_iterations': total_iterations,
        'total_vias': total_vias,
        # Issue #209 fix C: nets a post-routing cleanup pass disconnected (a
        # cleanup bug). Empty in the normal case; non-empty flags dropped copper.
        'cleanup_disconnected': cleanup_disconnected,
        # Smallest copper clearance any step actually routed at (e.g. fine-pitch
        # taps below the nominal). Grade/check_drc the board at this floor.
        'min_clearance_used': __import__('clearance_ledger').effective(clearance),
    }
    if unroutable_as_designed:
        # Open nets one of whose pads is shorted to another net as drawn
        # (check_pads.pads_shorted_as_drawn); key absent otherwise.
        summary['unroutable_as_designed'] = unroutable_as_designed
    if _pad_contact_rips:
        # #1680: what this run took off another net's pad; key absent otherwise.
        summary['pad_contact_rips'] = _pad_contact_rips
    # #1247: every length-match group this call formed, by member name, and
    # what `auto` left out and why -- the membership the meanders and the
    # #521 protected_nets record were built from.
    if 'groups' in _length_match_report:
        # #1971: a group that matched a multipoint member on its main edge
        # only is graded on each net's total copper, on the board as it now
        # stands (Phase 3's taps laid, the post-route cleanup done).
        from length_matching import grade_main_edge_groups
        grade_main_edge_groups(_length_match_report['groups'], config, pcb_data)
        summary['length_match_groups'] = _length_match_report['groups']
    if 'auto' in _length_match_report:
        summary['length_match_auto'] = _length_match_report['auto']
    # #857/#842/#530: the escalation policy, every feature delivered below its
    # requested size, every fab-tier escalation, and the .kicad_dru rules this
    # tool could not honour -- the block a harness reads instead of grepping.
    try:
        from fab_tiers import escalation_summary
        _dr = escalation_summary()
        _rules = getattr(config, 'rules', None)
        if _rules is not None:
            _dr['unsupported_rules'] = [n for n, _why in _rules.unsupported()]
            # #1690: the file KiCad enforces none of, and why
            if _rules.kicad_refused:
                _dr['kicad_refuses_file'] = list(_rules.kicad_refused)
            # #1649: whether this step's vias meet each annular_width rule the
            # "NOT honoured" line (printed before routing) names.
            # #1676 / #1678: and the via size and edge clearance rules
            from design_rules import disclose_step_rules
            _dr.update(disclose_step_rules(_rules, pcb_data, results, input_file))
            # the custom rules no descent went below, for the nets left open
            from design_rules import held_open_rows
            _ids_ho = {n.name: i for i, n in pcb_data.nets.items()}
            _open_ho = (list(summary.get('failed_single') or [])
                        + list(summary.get('open_single') or [])
                        + [r.get('net_name') for r in summary.get('failed_multipoint') or []])
            _ho = held_open_rows(config, pcb_data,
                                 [_ids_ho[n] for n in _open_ho if n in _ids_ho])
            if _ho:
                _dr['held_open'] = _ho
        # #1491: the class/type-scoped rules this call honoured, and each
        # relaxing one another routed net held at its class value
        _sc = getattr(config, 'scoped_clearance', None)
        if _sc is not None and _sc.sc.rules:
            from kicad_dru import scoped_clearance_report
            _dr['scoped_clearance'] = {'rules': _sc.sc.names,
                                       'held_up': scoped_clearance_report(config)}
            for _row in _dr['scoped_clearance']['held_up']:
                print(f"  .kicad_dru rule '{_row['rule']}': relaxing, but held at the "
                      f"class value against {_row['held_by_routed_nets']} obstacle "
                      f"group(s) -- {_row['why']} (#1491)")
        summary['design_rules'] = _dr
    except Exception as _dre:                                   # noqa: BLE001
        summary['design_rules'] = {'error': str(_dre)}
    # #831: WHICH copper the plane-fragility field was rasterized from, and
    # why. The one value a grader must not miss is `machine_dependent`: the
    # field fell back to the drawn zone outlines because the exact fill
    # TIMED OUT on this machine, so a faster machine routes this same board
    # against different geometry. Absent only when register_plane_fragility
    # never ran (a config that predates it).
    _pfg = getattr(config, '_plane_fragility_geometry', None)
    if _pfg is not None:
        summary['plane_fragility'] = dict(_pfg)
    if _pour_guard_report is not None:
        # #1260: which out-of-scope pours were blocked as obstacles and which
        # were left crossable, and from what geometry. Absent when the run had
        # no out-of-scope pour (or is a sub-run inheriting its parent's list).
        summary['pour_guard'] = _pour_guard_report
    if impedance_width_clamped:
        # #610: layers whose impedance-solved width was clamped UP to the
        # width floor, {layer: [solved_mm, floor_mm]}. Those layers route at
        # floor_mm and will NOT meet the impedance request -- the clamp was
        # loud on a terminal and invisible to pipelines. Key absent when no
        # clamp fired.
        summary['impedance_width_clamped'] = impedance_width_clamped
    if quick:
        # A diagnosis, never a board to ship: the recovery tail did not run.
        _skipped = ['net_rescue', 'terminal_escalation', 'plane_finalize',
                    'reconciliation']
        if quick >= 2:
            _skipped += ['seam_reask', 'plane_fragility', 'cleanup_polish',
                         'smoothing', 'late_collapse', 'late_sweeps',
                         'final_regrade', 'improvement_gate',
                         'via_protection_stamp', 'plan_at_full_width']
        summary['quick'] = {
            'level': int(quick), 'skipped': _skipped,
            'why': ('a placement review first round: what is open and what '
                    'cost most names what to move; route again to ship'
                    if quick < 2 else
                    'the seed judge: rank placements by what routes, then '
                    'route the chosen one again to ship')}
        if _left_to_finer:
            # (the nets the plan left without a route at these sizes, for the pass at finer ones that follows: KICAD_PLAN_LEAVES)
            summary['left_to_finer'] = _left_to_finer
            summary['quick']['why'] = 'the plan left these nets without a whole route, and a pass at finer sizes follows'
    if rescue_summary:
        # #331/#371 rescue pass outcome (key absent when nothing was rescued,
        # so pre-rescue JSON_SUMMARY consumers/diffs are unaffected).
        summary['rescue'] = rescue_summary
    if own_requirement_summary:
        # #1618: {net: 'recovered' | 'unrecovered'} for the nets retried at
        # their own clearance requirement (key absent when none was).
        summary['own_requirement_retry'] = own_requirement_summary['nets']
    if edge_summary:
        summary['edge_rescue'] = {k: edge_summary[k] for k in ('recovered', 'improved', 'unchanged')}
    if terminal_escalation_summary:
        # Terminal geometry escalation outcome per net: "recovered at WxS/D"
        # or "unrecovered" (key absent when nothing was attempted).
        summary['terminal_escalations'] = terminal_escalation_summary['nets']
    if _pe_outcomes:
        # Main-pass pre-existing rips (0805): {victim net: outcome}. Key
        # absent when no pre-existing net was ripped.
        summary['preexisting_rips'] = _pe_outcomes
    if _pe_attackers:
        # #1807: {victim net: [the nets it was ripped for, in order]} -- the
        # structured twin of preexisting_rips' "[was blocking ...]" text,
        # which names only the last.
        summary['rip_attackers'] = {n: a for n, a in _pe_attackers.items()
                                    if a}
    if casualty_summary and casualty_summary.get('attempted'):
        # T5 custody: casualties-only reconcile tally (additive; key absent
        # when no rip casualty occurred -- the common case).
        summary['casualty_reconcile'] = casualty_summary
    if coverage_gate_nets:
        # T5 coverage gate: disturbed out-of-scope nets shipping broken
        # (additive; also present as failed_multipoint entries above).
        summary['coverage_gate_nets'] = coverage_gate_nets
    if getattr(state, 'terminal_restores', None):
        # #468 follow-up (run-7 E2): terminal-restore outcomes per net --
        # 'full' is a true restoration; 'full_open' restored copper that never
        # covered every pad; 'stub' kept only the escape stubs. Additive; the
        # broken outcomes are also graded by the sweeps/coverage gate above.
        summary['terminal_restores'] = {
            (pcb_data.nets[_n].name if _n in pcb_data.nets else str(_n)): _v
            for _n, _v in sorted(state.terminal_restores.items())}
    if fragmented_nets:
        # Fragment sweep: pad-connected nets whose copper is several KiCad islands
        # (additive; also present as failed_multipoint entries above).
        summary['fragmented_nets'] = fragmented_nets
    if stacked_copper_findings:
        # run-7 E3: same-net duplicate copper still on the write model after
        # the via dedup (additive; KiCad's DRC never flags same-net stacks,
        # so this key is the only disclosure).
        summary['stacked_copper'] = stacked_copper_findings
    if crossing_findings:
        # #1375: different-net tracks crossing on one layer, laid by this run
        # (additive; check_drc's SEGMENT-CROSSING is the matching grade).
        summary['different_net_crossings'] = crossing_findings
    if close_via_findings:
        # #1414: own vias under the drill hole-to-hole floor, laid by this
        # run (additive; check_drc's VIA-DRILL-HOLE is the matching grade).
        summary['close_same_net_vias'] = close_via_findings
    summary['oracle_check'] = oracle_check
    if oracle_open:
        # Oracle summary: KiCad's own open-link counts for this run's scope
        # (additive; nets not already flagged also gained failed_multipoint
        # entries marked oracle_only).
        summary['oracle_open'] = oracle_open
    _ripped_open = sorted({m['net_name'] for m in failed_multipoint
                           if m['net_id'] not in scope_ids})
    if _ripped_open:
        # 1.3 rip-return integrity: nets OUTSIDE this run's --nets scope
        # (ripped pre-existing / disturbed) shipping with opens. They cannot
        # move successful/failed (scope-based), so they get their own key --
        # a caller that only reads the scoped tallies must still see them.
        summary['ripped_open'] = _ripped_open
        # ...and say whether the VERDICT already counts them. The verdict is
        # `failed_single + open_single + pad-deficit`; `ripped_open` is in none
        # of the first two by construction (it is scope-EXCLUDED), and the
        # deficit ships as two bare scalars with no per-net attribution, so
        # membership in the third was untestable from the summary. One run's
        # true open count was therefore a RANGE -- 58 to 61 -- that no
        # published field could narrow. This names the uncounted set instead of
        # leaving the reader to guess it.
        _counted = set(summary.get('failed_single') or []) \
            | set(summary.get('open_single') or [])
        summary['ripped_open_uncounted'] = sorted(
            n for n in _ripped_open if n not in _counted)
        summary['ripped_open_note'] = (
            'ripped_open nets are OUTSIDE this run\'s --nets scope, so they '
            'move neither failed_single nor open_single. Those listed in '
            'ripped_open_uncounted are additionally not in either scoped term: '
            'if they are also outside the multipoint pad deficit, the run\'s '
            'open-net verdict is understated by that many.')
    # #1759: the skew-graded groups this step's cleanup moved out of their
    # tolerance (a protected pair is otherwise listed only under
    # protected_skipped, which reads as "left alone").
    if skew_moved_by_cleanup:
        summary['skew_moved_by_cleanup'] = skew_moved_by_cleanup
    try:
        from protected_nets import PROTECTED_SKIPPED
        if PROTECTED_SKIPPED:
            # {context: {net: reason}}. reason 'locked' has NO override --
            # a caller retrying with the net named exactly will be refused
            # again, so it must stop rather than loop.
            summary['protected_skipped'] = {
                _c: dict(_m) for _c, _m in PROTECTED_SKIPPED.items()}
    except Exception:
        pass
    # #409: report-only frontier-blocking attribution per net still failed at
    # END of run (additive; key omitted when no failed net has a recorded
    # analysis). Last-wins per net -- 'stage' names the loop that recorded it;
    # a net that failed early but was later rescued/rerouted is filtered out
    # here because the final failed sets are authoritative.
    blockers_report = []
    boxed_in_report = []
    fanout_dropped_report = []
    sealed_by_snpc_report = []
    try:
        _final_failed_ids = list(dict.fromkeys(
            failed_single_ids + [m['net_id'] for m in failed_multipoint]))
        for _nid in _final_failed_ids:
            _name = (pcb_data.nets[_nid].name if _nid in pcb_data.nets
                     else f"Net {_nid}")
            _fb = state.frontier_blocking.get(_nid)
            if _fb and _fb.get('blocked_by'):
                _rec = {'net': _name, 'stage': _fb['stage'],
                        'blocked_by': _fb['blocked_by']}
                if _fb.get('more'):
                    _rec['more'] = _fb['more']
                blockers_report.append(_rec)
            # Boxed-in failures ('no rippable blockers found') name their
            # PRE-EXISTING blockers only in prose (#301/#103 hint), so retry
            # tooling had to regex the log. Serialize the recorded hint
            # events in the same schema: last event wins (matches the
            # frontier_blocking last-wins convention); entries are minimal
            # (the hint records names, not cell counts) and carry
            # "preexisting": true as the marker. Report-only.
            _pre103 = None
            for _ev in (state.net_history.get(_nid) or []):
                if _ev.get('event') == 'preexisting_blockers':
                    _pre103 = ((_ev.get('details') or {}).get('blockers')
                               or _pre103)
            if _pre103:
                blockers_report.append({
                    'net': _name, 'stage': 'preexisting',
                    'blocked_by': [{'net': _bn, 'preexisting': True}
                                   for _bn in _pre103]})
            # The static-vs-congestion verdict (the "boxed in by static
            # obstacles" hint, #95) as its OWN key, beside `blockers` rather
            # than inside it: `blockers` names WHICH routed copper is in the
            # way, `boxed_in` says whether anything rippable is in the way at
            # all, and a consumer reads both.
            _bx = None
            for _ev in (state.net_history.get(_nid) or []):
                if _ev.get('event') == 'boxed_in_static':
                    _bx = _ev.get('details') or _bx
            if _bx:
                boxed_in_report.append(dict(_bx, net=_name))
            # #652: and WHY nothing was rippable, when the answer is that this
            # net has a ball the fanout never escaped. A third key rather than
            # a note inside `boxed_in`, for the same reason `boxed_in` is not
            # inside `blockers`: it answers a different question (the BOARD is
            # wrong, not the search), and it is the only one of the three whose
            # fix is upstream of this step. The hint PROSE does not survive --
            # this loop keeps `details` and drops `hint` -- so a structured
            # verdict is the only durable form.
            _fd = None
            for _ev in (state.net_history.get(_nid) or []):
                if _ev.get('event') == 'fanout_dropped':
                    _fd = _ev.get('details') or _fd
            if _fd:
                fanout_dropped_report.append(dict(_fd, net=_name))
            # #907: and the fourth cause -- a FLAG THIS RUN SET closed the
            # last legal via site. Its own key for the same reason as the
            # three above: it answers a different question, and it is the only
            # one whose remedy is a command-line change the caller already
            # controls. Nothing else in the summary names the flag.
            _sn = None
            for _ev in (state.net_history.get(_nid) or []):
                if _ev.get('event') == 'sealed_by_snpc':
                    _sn = _ev.get('details') or _sn
            if _sn:
                sealed_by_snpc_report.append(dict(_sn, net=_name))
        if blockers_report:
            summary['blockers'] = blockers_report
        if boxed_in_report:
            summary['boxed_in'] = boxed_in_report
        if fanout_dropped_report:
            summary['fanout_dropped'] = fanout_dropped_report
        if sealed_by_snpc_report:
            summary['sealed_by_snpc'] = sealed_by_snpc_report
    except Exception:
        blockers_report = []
    # #409 follow-up: pad-pair routability tallies (PRR ingredients: connected
    # = |pads| - pad components from the authoritative union-find above, total
    # = |pads| - 1, both counted per outer outline -- a cross-outline gap is
    # neither a routable pair nor an open one, matching #479's
    # net_break_within_outlines semantics) plus a per-open-net outcome.
    # Population: every multi-pad net graded against the WRITTEN board -- the
    # sweep over routed_results (which includes pre-existing rippable nets)
    # plus scope nets with no result and coverage-gate nets, graded here
    # identically. NOT reconcilable with multipoint_edges_* (component-MST:
    # pre-existing copper joins terminals, so there are fewer edges than pad
    # pairs). route.py runs no DRC, so every route-time deficit is an 'open';
    # shorts are check_drc.py's domain ('outcome' exists so a DRC-integrated
    # emitter can add 'short' without a schema break). Computed before the
    # final reconciliation, like 'blockers'.
    pad_pairs_open_report = []
    try:
        _straggler_ids = list(failed_single_ids) + \
            [m['net_id'] for m in failed_multipoint]
        for _nid in _straggler_ids:
            if _nid in _pad_pair_stats or _nid in state.diff_pair_by_net_id:
                continue
            _pads = pcb_data.pads_by_net.get(_nid, [])
            if len(_pads) < 2:
                continue
            _r = check_net_connectivity(
                _nid, _segs_by_net.get(_nid, []), _vias_by_net.get(_nid, []),
                _pads, _zones_by_net.get(_nid, []), tolerance=0.02,
                pcb_data=pcb_data)
            _pad_pair_stats[_nid] = net_pad_pairs_within_outlines(
                pcb_data, _r, _pads)
        _pp_conn = 0
        _pp_total = 0
        _refused = set(state.collision_refused_net_ids or set())
        for _nid, (_pt, _pc) in _pad_pair_stats.items():
            # The k == 0 (padless-copper answer) and invisible-pad clamps live
            # in net_pad_pairs_within_outlines, applied per outline.
            _pp_total += _pt
            _pp_conn += _pc
            if _pc >= _pt:
                continue
            _name = (pcb_data.nets[_nid].name if _nid in pcb_data.nets
                     else f"Net {_nid}")
            if _nid in _refused:
                _sub = 'collision_refused'
            elif _nid in failed_multipoint_ids and _nid not in routed_results:
                _sub = 'coverage_gate'
            elif _nid not in routed_results \
                    or routed_results[_nid].get('rescue_terrain'):
                _sub = 'unrouted'
            else:
                _sub = 'partial'
            pad_pairs_open_report.append({
                'net': _name, 'pairs_connected': _pc, 'pairs_total': _pt,
                'outcome': 'open', 'open_subtype': _sub})
        pad_pairs_open_report.sort(key=lambda e: e['net'])
        if _pp_total:
            summary['pad_pairs_connected'] = _pp_conn
            summary['pad_pairs_total'] = _pp_total
        if pad_pairs_open_report:
            summary['pad_pairs_open'] = pad_pairs_open_report
    except Exception:
        pad_pairs_open_report = []

    # #487: trace-side ampacity for the POWER nets this call sized (the IPC
    # model was plane-only; a routed power trace's capacity went unreported).
    # Bottleneck segment at the layer's stackup copper weight; report-only,
    # printed AND carried in the summary so chains/graders can gate on it.
    try:
        from plane_resistance import (analyze_power_trace_net,
                                      print_power_trace_ampacity)
        _amp = {}
        for _pnid in sorted(config.power_net_widths or {}):
            _r = analyze_power_trace_net(pcb_data, _pnid)
            if _r:
                _pname = (pcb_data.nets[_pnid].name
                          if _pnid in pcb_data.nets else f"net_{_pnid}")
                _amp[_pname] = _r
        if _amp:
            print_power_trace_ampacity(_amp)
            summary['power_trace_ampacity'] = [
                {'net': _n,
                 'bottleneck_width_mm': round(_r['bottleneck_width'], 4),
                 'bottleneck_layer': _r['bottleneck_layer'],
                 'copper_oz': _r['copper_oz'],
                 'copper_oz_assumed': _r['copper_oz_assumed'],
                 'max_current_a': round(_r['max_current'], 2),
                 'max_current_ipc2152_a': round(_r['max_current_ipc2152'], 2),
                 **({'max_current_thin_inner_a': round(_r['max_current_thin_inner'], 2)}
                    if _r['max_current_thin_inner'] is not None else {}),
                 'temp_rise_c': _r['temp_rise_c'],
                 'trace_length_mm': round(_r['trace_length'], 1)}
                for _n, _r in sorted(_amp.items())]
    except Exception:
        pass
    # #1146: per net, the track length that ended up inside a keep-away band
    # (the cost is soft, so a band the router could not avoid is routed
    # through, and this is where that is said). Measured on the whole board,
    # on the run's FIRST summary only: a nested sub-run's reading would be
    # superseded anyway, by the outermost run's measurement of the board it
    # ships (below, at the end of the run).
    if not _SUMMARY_SINK:
        from keep_away import disclose_keep_away
        _ka = disclose_keep_away(pcb_data, config)
        if _ka is not None:
            summary['keep_away'] = _ka
        # Net-filtered keep-outs: bound-net copper inside a region, on the
        # first pass's board (re-measured on the SHIPPED board at the end,
        # where it is printed; absent when the run has no keep-out).
        from net_keepouts import audit as _nk_audit
        _nk_first = _nk_audit(pcb_data, pcb_data.segments, pcb_data.vias, keepouts=_nk_graded(pcb_data))
        if _nk_first is not None:
            summary['net_keepouts'] = _nk_first
        # #1760/#1761: copper inside a forbidding board rule area, likewise
        # (re-measured on the shipped board at the end).
        from check_drc import rule_area_audit as _ra_audit
        _ra_first = _ra_audit(pcb_data, pcb_data.segments, pcb_data.vias)
        if _ra_first is not None:
            summary['rule_area_keepouts'] = _ra_first
    # WHICH SUMMARY IS THIS? A run that fires the reconciliation sub-pass emits
    # a SECOND JSON_SUMMARY, scoped to that subset, and the only thing saying so
    # was a prose "Note:" printed after it. Anything that scrapes the last
    # JSON_SUMMARY -- a tail, a grep, a person -- then reads the subset's tally
    # as the run's. Measured on run 14: one A/B arm emitted two summaries and
    # the other one, so the arms were compared at `routed_single: 1` against
    # `121` and the wrong arm looked catastrophic.
    #
    # Derived from the sink rather than a new kwarg, because the sink's own
    # contract already IS this distinction: "the first pass, then every nested
    # sub-run's". Every nested summary (a reconciliation lap, a plane-finalize
    # repair sub-run) is 'reconciliation-subset'; the MERGED document says
    # 'merged' (route_summary.merge_summaries).
    summary['scope'] = 'run' if not _SUMMARY_SINK else 'reconciliation-subset'
    # #984: nets an ORACLE leg laid copper on -- after the run's cleanup, so
    # nothing has bridged their soft joints (_late_soft_joint_bridge984).
    _oracle_nets984 = set()

    # ---- #666 scoped cap move: the SEQUENCE POINTS ---------------------------
    # net_rescue's permissive bare-ball retry queues a verified relocation for
    # a MOVABLE cap its shipped escape via lands on. Every queued move is
    # applied -- the cap moved, the model mirrored, its nets re-welded by the
    # oracle -- at the first sequence point after it was queued, by the run
    # that owns the artifact:
    #   * after the write (the main pass's moves),
    #   * after the plane finalize (its repair sub-runs share this board),
    #   * after each reconciliation lap.
    # The CLI moves the cap in its written file; a CLI reconciliation lap is a
    # file-mode sub-run that applies its own at its own write. The GUI has no
    # file: it mirrors the model, re-welds on a STAGED board (stage_board_fn:
    # the live board plus this run's change-set plus the moves applied so
    # far, as the CLI's file has them) and merges the weld's copper into the
    # change-set, as the finalize's oracle leg does -- or, with no staged
    # board, leaves the re-weld to the applier. A move whose escape via did
    # not ship (a later pass took it out) is dropped, not applied.
    # The live footprint is always the applier's (results_data
    # ['pending_cap_moves']). A move is marked `_666_done` when handled; the
    # targets are absolute, so a mirror repeated is a mirror done once.
    def _cap_moves_pending666():
        return [m for m in (getattr(pcb_data, '_pending_cap_moves', None)
                            or []) if not m.get('_666_done')]

    def _shipped_vias666(board_file=None):
        """[(x, y, net name)] of the vias this run ships: the board FILE on
        the CLI (the one the move is about to be written into -- a run that
        wrote nothing passed its input through, without this run's vias), the
        change-set on the GUI."""
        if board_file:
            from kicad_parser import parse_kicad_pcb as _pk666
            _b = _pk666(board_file)
            return [(v.x, v.y, getattr(_b.nets.get(v.net_id), 'name', None))
                    for v in _b.vias]
        _vs = [v for _r in (locals_rd666() or {}).get('results', [])
               for v in (_r.get('new_vias') or [])] + list(all_swap_vias)
        return [(v.x, v.y, getattr(pcb_data.nets.get(v.net_id), 'name', None))
                for v in _vs]

    def _escape_shipped666(mv, pool):
        """The via(s) a move makes room for are still on the board this run
        ships (`pool`, _shipped_vias666). A via a later pass nudged (measured
        0.08 mm) still sits on its site, so a same-net via within the escape
        via's radius counts. A move recorded without its vias is kept."""
        sites = mv.get('_escape_vias')
        if not sites:
            return True
        for (x, y, name, size) in sites:
            if any(n == name and ((vx - x) ** 2 + (vy - y) ** 2) ** 0.5
                   <= size / 2.0 for vx, vy, n in pool):
                return True
        return False

    def locals_rd666():
        try:
            return results_data
        except NameError:
            return None

    def _take_shipped666(pend, where, board_file=None):
        """Drop (mark done) the moves whose escape vias did not ship."""
        keep = []
        pool = None
        for m in pend:
            if m.get('_escape_vias') and pool is None:
                pool = _shipped_vias666(board_file)
            if _escape_shipped666(m, pool or []):
                keep.append(m)
            else:
                m['_666_done'] = 'dropped'
                print(f"  #666 scoped cap move: {m['reference']} NOT moved "
                      f"-- the escape via it made room for did not ship "
                      f"({where})")
        return keep

    def _cap_reweld666(board_file, names, cspec, gui):
        """The re-weld: oracle_reconnect on the moved caps' nets, priced by
        the shared spec (net_rescue.cap_move_reweld_spec)."""
        from kicad_oracle import oracle_reconnect, oracle_net_ids_by_name
        from kicad_dru import install_layer_clearances
        _cap_cfg = GridRouteConfig(
            clearance=cspec['clearance'], track_width=cspec['track_width'],
            via_size=cspec['via_size'], via_drill=cspec['via_drill'],
            grid_step=cspec['grid_step'], layers=list(cspec['layers']),
            layer_costs=list(cspec['layer_costs']),
            board_edge_clearance=cspec['board_edge_clearance'],
            same_net_pad_clearance=cspec['same_net_pad_clearance'])
        # #1137: the board's .kicad_dru layer rules, installed exactly as the
        # finalize leg's _ocfg installs them (no board, so no design-rules
        # table either), and the run's resolved class map by NAME -- the
        # oracle re-parses the file.
        # cspec['layer_clearances'] is this same map (the spec is built from
        # this run's config); it is what the GUI applier's fallback re-weld
        # installs.
        install_layer_clearances(
            _cap_cfg, dict(config.layer_clearances or {}),
            input_file, None)
        _kw = {}
        if gui:
            # its copper comes back on THIS run's net ids (#1133), to merge
            _kw['net_ids_by_name'] = oracle_net_ids_by_name(pcb_data.nets)
        # The cap-move oracle leg; _report_reweld666 records its nets (#984).
        _orc_cap = oracle_reconnect(
            board_file, names, _cap_cfg,
            track_via_clearance=cspec['track_via_clearance'],
            hole_to_hole_clearance=cspec['hole_to_hole_clearance'],
            project_from=input_file,
            net_clearances_by_name=cspec['net_clearances_by_name'],
            # #1133: the power widths, by NAME as well
            net_widths_by_name=cspec['net_widths_by_name'], **_kw)
        return _orc_cap

    def _report_reweld666(orc, names, tag=''):
        # The FOURTH oracle_reconnect consumer, and the one #713 item 3's
        # first pass missed. Without this it printed "0 link(s) welded, -1
        # remaining" for an oracle that could not run, indistinguishable from
        # one that ran and found nothing to do.
        if not orc.get('available'):
            print(f"  #666 cap-move re-weld{tag}: DID NOT RUN -- "
                  f"{orc.get('why', 'no reason recorded')}; the re-weld is "
                  f"unchecked")
        else:
            print(f"  #666 cap-move re-weld{tag}: "
                  f"{orc.get('links_routed', 0)} link(s) welded, "
                  f"{orc.get('remaining', -1)} remaining")
        if orc.get('links_routed'):
            # #984: the weld's copper lands after the run's cleanup. A nested
            # file-mode run (a CLI reconciliation lap) has no bridge of its
            # own, so the names also go to the outermost run's.
            _oracle_nets984.update(names)
            _sink = getattr(batch_route, '_cap_reweld_nets666', None)
            if _sink is not None:
                _sink.update(names)

    def _cap_moves_to_file666(board_file, where):
        """CLI: apply every unapplied queued move to `board_file`."""
        _pend = _take_shipped666(_cap_moves_pending666(), where, board_file)
        if _pend:
            # (...each checked again against the board as it now is: a net
            # routed after it was queued may have taken its place)
            from net_rescue import recheck_cap_moves
            _pend = recheck_cap_moves(pcb_data, _pend, config)
        if not _pend:
            return
        try:
            import _placer_path  # noqa: F401  (placement lives in py_placer/)
            from placement.writer import write_placed_output
            from net_rescue import mirror_cap_moves, cap_move_reweld_spec
            print(f"  #666 scoped cap move: relocating {len(_pend)} cap(s) "
                  f"off rescue via(s): "
                  + ', '.join(m['reference'] for m in _pend))
            if not write_placed_output(board_file, board_file, _pend):
                return
            for m in _pend:
                m['_666_done'] = 'file'
            _names = mirror_cap_moves(pcb_data, _pend)
            if _names:
                _orc = _cap_reweld666(
                    board_file, _names,
                    cap_move_reweld_spec(config, pcb_data, _pend), gui=False)
                _report_reweld666(_orc, _names)
        except Exception as _ecap:
            for m in _pend:
                m.setdefault('_666_done', 'refused')
            print(f"  (scoped cap move failed: {_ecap})")

    def _stage_change_set666(label, applying=()):
        """GUI: a real board file for an in-run oracle -- the LIVE board
        (stage_board_fn; never input_file, which lacks what earlier chain
        steps applied in-session: staging from it measured GUI DRC 431 vs CLI
        0) with this run's pending change-set written onto it, and the cap
        moves this run has applied (plus `applying`, the ones being applied
        now): exactly the ones the CLI's written file has at the same point,
        no more. Returns (path or None, [temp paths to drop])."""
        _tmps = []
        if stage_board_fn is None:
            return None, _tmps
        try:
            import tempfile as _tf666
            _base = stage_board_fn()
            if not _base:
                return None, _tmps
            _tmps.append(_base)
            _fd, _stg = _tf666.mkstemp(suffix='.kicad_pcb')
            os.close(_fd)
            _tmps.append(_stg)
            _rd = locals_rd666() or {}
            if not write_routed_output(
                    input_file=_base, output_file=_stg,
                    results=_rd.get('results', []),
                    all_segment_modifications=all_segment_modifications,
                    all_swap_vias=all_swap_vias,
                    all_swap_segments=all_swap_segments,
                    target_swap_info=[],
                    single_ended_target_swap_info=(
                        single_ended_target_swap_info),
                    pad_swaps=pad_swaps, pcb_data=pcb_data,
                    # (always a file: where the run has laid nothing yet the
                    # board as it stands is the live one)
                    skip_routing=True, add_teardrops=add_teardrops,
                    segments_to_remove=_rd.get('segments_to_remove'),
                    vias_to_remove=_rd.get('vias_to_remove')):
                return None, _tmps
            _q = [m for m in (getattr(pcb_data, '_pending_cap_moves', None)
                              or [])
                  if m.get('_666_done') in ('in-run', 'none', 'applier')
                  or any(m is _a for _a in applying)]
            if _q:
                # A refused write (#829) leaves the staged board as it was,
                # as the CLI's refusal leaves its file.
                try:
                    import _placer_path  # noqa: F401
                    from placement.writer import write_placed_output as _wpo
                    _wpo(_stg, _stg, _q)
                except Exception as _em:
                    print(f"  {label}: scoped cap move not staged ({_em})")
            return _stg, _tmps
        except Exception as _es:
            print(f"  {label}: could not stage a board ({_es})")
            return None, _tmps

    def _drop_staged666(paths):
        from ui_thread import drop_board_copy
        for _p in paths or []:
            drop_board_copy(_p)

    def _cap_moves_in_run666(where):
        """GUI: mirror every unapplied queued move and re-weld it IN-RUN on a
        staged board, at the CLI's sequence point; with no staged board the
        re-weld is the applier's (marked so in pending_cap_moves)."""
        _pend = _take_shipped666(_cap_moves_pending666(), where)
        if _pend:
            # (...each checked again against the board as it now is, as the
            # CLI's are: net_rescue.recheck_cap_moves)
            from net_rescue import recheck_cap_moves
            _pend = recheck_cap_moves(pcb_data, _pend, config)
        if not _pend:
            return
        from net_rescue import mirror_cap_moves, cap_move_reweld_spec
        print(f"  #666 scoped cap move (GUI, {where}): mirroring "
              f"{len(_pend)} cap move(s) into the model: "
              + ', '.join(m['reference'] for m in _pend))
        _names = mirror_cap_moves(pcb_data, _pend)
        _how = 'none' if not _names else 'applier'
        if _names:
            _stg, _tmps = _stage_change_set666('#666 cap-move re-weld (GUI)',
                                               applying=_pend)
            try:
                if _stg:
                    _orc = _cap_reweld666(
                        _stg, _names,
                        cap_move_reweld_spec(config, pcb_data, _pend),
                        gui=True)
                    _report_reweld666(_orc, _names, ' (in-run, staged board)')
                    _merge_staged_oracle_copper(
                        _orc, locals_rd666(), pcb_data, all_swap_segments,
                        all_swap_vias, '(#666 cap-move re-weld)',
                        '#666 cap-move re-weld (GUI)')
                    _how = 'in-run'
                else:
                    print("  #666 cap-move re-weld: no staged board -- the "
                          "Route tab re-welds after apply")
            except Exception as _ew:
                print(f"  (#666 cap-move re-weld (GUI) failed: {_ew}; the "
                      f"Route tab re-welds after apply)")
            finally:
                _drop_staged666(_tmps)
        for m in _pend:
            m['_666_done'] = _how

    if summary['scope'] != 'run':
        # These are recomputed over the WHOLE board even in the subset pass, so
        # a reader merging tallies must not add them twice.
        summary['board_scoped_keys'] = [k for k in ('stacked_copper',
                                                    'power_trace_ampacity',
                                                    'min_clearance_used',
                                                    'keep_away')
                                        if k in summary]
    # #1279: every declared sense branch, protected or why not.
    from sense_branch import summary_entries as _sense_entries
    _sense = _sense_entries(pcb_data)
    if _sense:
        summary['sense_branches'] = _sense
    if _sensing:
        summary['sensing_lines'] = _sensing
    # #1842: the step's via span, whether its plane finalize ran (its taps
    # are vias of the span) and how many pours lie outside the span -- a key,
    # so a chain reader need not grep the console line. Printed before the
    # finalize: the finalize updates it in `summary` (by reference)
    _span_summary1842 = via_span_summary(config, pcb_data)
    if _span_summary1842:
        summary['via_span'] = _span_summary1842
    try:                       # #653: env knobs into the machine-readable
        import env_knobs as _ek653   # summary, so a harness can detect a
        summary['env_knobs'] = _ek653.active_env_knobs()   # dirty baseline
    except Exception:          # without re-reading logs
        pass
    print(f"JSON_SUMMARY: {json.dumps(summary)}")
    from route_summary import sink_summary
    sink_summary(summary)          # the sink and its printed-floor record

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

    # Obstacle-map ref-count integrity audit (issue: ref-count leak/desync hunt).
    # Invariant: working_obstacles == base_obstacles + sum(net_obstacles_cache).
    # Clone the working map, remove every net's CURRENT cache, and compare to the
    # base. Any residual means a per-net contribution the cache no longer accounts
    # for -- a leak (add not mirrored by remove) or an over-decrement. Env-gated so
    # normal runs pay nothing; fully defensive (never breaks a real route).
    if env_knobs.OBSTACLE_AUDIT:
        from obstacle_cache import run_obstacle_audit
        run_obstacle_audit(base_obstacles, state.working_obstacles,
                           state.net_obstacles_cache,
                           pcb_data=pcb_data, config=config)

    # THE RUN'S OWN MAPS ARE DONE WITH, before the board is written: the writing and the reading of the file are the next that
    # need room. The laps, the repairs and the questions for the nets still open read the board as it is by then and make
    # theirs, some of them on a finer grid. (Held to the end beside those, on a board of 15 million cells the step came to 11 GB.)
    base_obstacles = working_obstacles = net_obstacles_cache = track_proximity_cache = None
    state.base_obstacles = state.working_obstacles = None
    state.net_obstacles_cache, state.track_proximity_cache = {}, {}
    for _kept in ('_rescue_map_cache', '_rescue_base_cache', '_tap_map_cache'):
        pcb_data.__dict__.pop(_kept, None)

    # Write output file or return results for direct application
    if return_results:
        # Return results data for direct application (e.g., KiCad plugin).
        # Swap/modification info must be applied to the live board just like
        # write_routed_output applies it to the output file.
        results_data = {
            'results': results,
            'all_swap_vias': all_swap_vias,
            'all_swap_segments': all_swap_segments,
            'pad_swaps': pad_swaps,
            'single_ended_target_swap_info': single_ended_target_swap_info,
            'all_segment_modifications': all_segment_modifications,
            'exclusion_zone_lines': exclusion_zone_lines if debug_lines else [],
            'boundary_debug_labels': boundary_debug_labels if debug_lines else [],
            # Original-file dead-end copper the caller (GUI) should delete from the
            # live board, mirroring the writer's strip (issue #84).
            'segments_to_remove': dead_end_input_segments,
            'vias_to_remove': stale_input_vias,
            # #409: same data as JSON_SUMMARY['blockers'] (may be empty).
            'blockers': blockers_report,
            # ...and the static-vs-congestion verdict beside it, same data as
            # JSON_SUMMARY['boxed_in']. The GUI reads results_data, not the
            # printed summary, so a key that only reaches stdout does not
            # reach the plugin (CLAUDE.md's Class-1 CLI/GUI gap).
            'boxed_in': boxed_in_report,
            'fanout_dropped': fanout_dropped_report,
            # #409 follow-up: same data as JSON_SUMMARY['pad_pairs_open']
            # (may be empty).
            'pad_pairs_open': pad_pairs_open_report,
            # #1146: the nets JSON_SUMMARY['keep_away'] lists as left inside
            # a band, one dict per net (empty without a rule).
            'keep_away': keep_away_entries(summary.get('keep_away')),
            # #1247: same data as JSON_SUMMARY['length_match_groups'] (empty
            # without a group). The `auto` classification report is a dict
            # or None, so it stays in JSON_SUMMARY['length_match_auto'] only:
            # every key here is a list (`_empty_results_data`).
            'length_match_groups': summary.get('length_match_groups', []),
            # #1759: same data as JSON_SUMMARY['skew_moved_by_cleanup'].
            'skew_moved_by_cleanup': summary.get('skew_moved_by_cleanup', []),
            # #1851: the length-window rows, set once the board that ships
            # has been measured (below); [] until then and with no such rule
            'length_moved_by_cleanup': [],
        }
        # The plugin's twin of the command line's "Output reconcile" below:
        # copper the run's own board no longer holds leaves the change-set.
        # (The run that owns the board: a nested one is its caller's to merge.)
        if final_reconcile and not keep_input_copper:
            from cleanup_pipeline import change_set_only_copper
            _co_s, _co_v = change_set_only_copper(
                *_write_model_copper(_orig_seg_by_net, _orig_via_by_net,
                                     results_data), pcb_data, sweep_scope_ids)
            if _co_s or _co_v:
                _cg_s, _cg_v = _withdraw_own_copper(results_data, _co_s, _co_v)
                results_data['segments_to_remove'].extend(_cg_s)
                results_data['vias_to_remove'].extend(_cg_v)
                print(f"Output reconcile (GUI): took {len(_co_s)} segment(s) and "
                      f"{len(_co_v)} via(s) out of the change-set that the "
                      f"run's own board no longer holds")
        # #666 sequence point 1, GUI front: the CLI applies the main pass's
        # moves to the file it is about to write, mirrors them and re-welds
        # HERE, before the plane finalize and the reconciliation read the
        # board. Outermost run only: this branch also runs in the CLI's
        # nested in-memory sub-runs (the plane finalize's repairs share its
        # pcb_data), whose moves the CLI applies after the finalize.
        if final_reconcile:
            _cap_moves_in_run666('write')
    else:
        # Write output file using extracted output_writer module
        wrote = write_routed_output(
            input_file=input_file,
            output_file=output_file,
            results=results,
            all_segment_modifications=all_segment_modifications,
            all_swap_vias=all_swap_vias,
            all_swap_segments=all_swap_segments,
            target_swap_info=[],
            single_ended_target_swap_info=single_ended_target_swap_info,
            pad_swaps=pad_swaps,
            pcb_data=pcb_data,
            debug_lines=debug_lines,
            exclusion_zone_lines=exclusion_zone_lines,
            boundary_debug_labels=boundary_debug_labels,
            skip_routing=skip_routing,
            add_teardrops=add_teardrops,
            segments_to_remove=dead_end_input_segments,
            vias_to_remove=stale_input_vias
        )
        # When nothing could be routed (every net failed) there is no copper to
        # write, so write_routed_output produces no file. Pass the board through
        # unchanged so the pipeline never loses its board and a later step (a
        # finer-grid retry, planes, repair) can still run on it (issues #90, #167)
        # -- otherwise the whole chain FileNotFoundErrors on the missing output.
        if not wrote and output_file:
            _write_passthrough_output(input_file, output_file,
                                      (dead_end_input_segments, stale_input_vias),
                                      pcb_data.net_id_to_name)
        elif wrote and output_file:
            # Deep ledger (KICAD_BOARD_LEDGER=1): the written FILE must match
            # pcb_data per in-scope net -- audits the writer's text transforms
            # (layer mods, polarity/target swap relabels, strips) on top of the
            # in-memory contract checked before the write.
            verify_written_file_parity(output_file, pcb_data, sweep_scope_ids,
                                       label=' route')
            # ...and ACT on it, unconditionally. The audit above is gated on
            # KICAD_BOARD_LEDGER and only REPORTS -- it printed
            # "FAILED: 8/333 net(s) differ" on this very board while the run
            # shipped the file anyway. Copper the engine removed from pcb_data
            # but never got into a strip list is copper nothing reasoned
            # about: the cleanup passes, the connectivity sweep and the DRC
            # route.py reports are all computed from pcb_data, so a file-only
            # segment is unreviewed by every one of them.
            #
            # MEASURED on cparti_fpga step 10: the dead-end sweep removed
            # SRAM_D0's B.Cu diagonal from pcb_data, smoothing then routed
            # SRAM_A4 through the freed corridor (correctly -- its clearance
            # check saw an empty corridor), and the diagonal shipped anyway,
            # crossing it. Every net in that board's remaining DRC (SRAM_D0,
            # SRAM_A7, SRAM_WE) is in the diverged set.
            #
            # Removing it is the CONSERVATIVE direction: pcb_data is the
            # engine's final answer, and this only deletes copper that answer
            # does not contain. keep_input_copper runs are exempt -- there the
            # difference is deliberate and the strip lists are empty by design.
            if not keep_input_copper:
                from cleanup_pipeline import file_only_copper
                _fo_segs, _fo_vias = file_only_copper(
                    output_file, pcb_data, sweep_scope_ids)
                if _fo_segs or _fo_vias:
                    # The dialect map rides on any file with name refs, not
                    # only a KiCad-10 stamp (#1312) -- see _strip_written_copper.
                    _ns, _nv_rc = _strip_written_copper(
                        output_file, _fo_segs, _fo_vias,
                        {nid: n.name for nid, n in pcb_data.nets.items()})
                    print(f"Output reconcile: removed {_ns} segment(s) "
                          f"and {_nv_rc} via(s) that were in the written "
                          f"file but NOT on the board pcb_data describes "
                          f"(no pass accounted for them)")
                    verify_written_file_parity(output_file, pcb_data,
                                               sweep_scope_ids,
                                               label=' route/reconciled')
        if output_file and os.path.isfile(output_file):
            # #650: sync the output's sibling .kicad_pro to the floors this run
            # ROUTED to, BEFORE anything grades the board in-run (the plane
            # finalize's oracle audit, its #589 re-audit). Until now that
            # sibling was the input's, seeded by seed_project_for_output, and
            # the audit graded the pours at the input's declared floors while
            # the shipped board is graded at the clamped ones -- measured on
            # orangecrab, 57 reported opens vs the 46 that ship (GND 19 vs
            # 11), all of it rules.min_hole_clearance 0.25 -> 0.0889.
            # Only-loosen and idempotent, so main()'s writeback stays
            # authoritative; and the rule beside the board that holds what we
            # lay to the fab's distance from the edge (write_edge_rule)
            # (#1449: a pour neck beside the edge filled under the input's
            # sub-fab rule read the pour whole and the shipped pour split).
            #
            # SIZE OF THE GAP IS CHAIN-POSITION DEPENDENT, so do not read that
            # 57/46 as a per-step cost: the declared floors survive only until
            # the FIRST writeback (down the recorded orangecrab chain
            # min_hole_clearance goes 0.25 -> 0.09 at step 1 and stays there,
            # leaving later steps stale by ~1 um -- inert). This earns its
            # keep on the first step over a board still carrying its declared
            # floors, which includes the ordinary case of a board that arrives
            # with pours already drawn, and on the aspirational stock netclass
            # (0.2 declared, routed 0.1) that CLAUDE.md describes.
            #
            # clamp_nondefault_netclasses is deliberately FALSE: whether the
            # non-Default classes get clamped is the writeback's call (#439 --
            # it depends on the caller having passed --clearance-ceiling,
            # which is a main() fact, not an engine one). Lowering them here
            # could ship a tightened class on a run that meant to honor them.
            #
            # Gated on fix_drc_settings for the same reason (#1285): this pass
            # may only write what the writeback will. With the writeback off
            # it lowered rules.min_hole_clearance 0.25 -> 0.2 in a project
            # --no-fix-drc-settings promised to ship untouched, and the
            # reconcile sub-run inherits the gate through _reconcile_kwargs.
            if env_knobs.INRUN_FLOOR_SYNC and fix_drc_settings:
                try:
                    from fix_kicad_drc_settings import (apply_routed_floors,
                                                        step_hole_clearance)
                    # #1493: the copper-to-hole floor this run HELD (the
                    # board's own), lowered only to what its own copper needs,
                    # as route_diff writes it (#1369) -- not the copper
                    # clearance, which no copper may have needed
                    apply_routed_floors(output_file,
                                        clearance=config.clearance,
                                        hole_clearance=step_hole_clearance(
                                            input_file, output_file, config.clearance,
                                            verbose=False, ledger=False),
                                        edge_clearance=_edge_for_project(config),
                                        clamp_nondefault_netclasses=False,
                                        verbose=True)
                except Exception as _e650b:
                    print(f"  (in-run DRC floor sync skipped: {_e650b})")
        if wrote and output_file:
            # #666 always-on write-divergence repair: a rip/restore cycle can
            # leave a net's copper in the MODEL while the write lists dropped
            # it -- the file ships the net bare while every ledger says
            # 'routed' (measured: IO_9 in routed_single with 0 segs written;
            # RAM_D9's restored pre-existing copper stripped by the next
            # pass). Measurement over bookkeeping: re-emit any in-scope
            # net's model copper that the WRITTEN FILE lost entirely.
            try:
                from kicad_writer import add_tracks_and_vias_to_pcb as _aw666
                _out666 = _shipped()
                _fs666 = {s.net_id for s in _out666.segments}
                _fv666 = {v.net_id for v in _out666.vias}
                _scope666 = {nid for _n, nid in net_ids}
                _lost666 = []
                for _nid in _scope666:
                    _ms = [s for s in pcb_data.segments if s.net_id == _nid]
                    _mv = [v for v in pcb_data.vias if v.net_id == _nid]
                    if (_ms or _mv) and _nid not in _fs666 \
                            and _nid not in _fv666:
                        _lost666.append((_nid, _ms, _mv))
                if _lost666:
                    _names666 = [pcb_data.nets[n].name
                                 for n, _, _ in _lost666]
                    print(f"  WARNING (#666): the written file LOST all "
                          f"copper of {len(_lost666)} routed net(s) the "
                          f"model still holds -- re-emitting: "
                          f"{', '.join(_names666)}")
                    _tr666 = [
                        {'start': (s.start_x, s.start_y),
                         'end': (s.end_x, s.end_y), 'width': s.width,
                         'layer': s.layer, 'net_id': s.net_id}
                        for _, _ms, _ in _lost666 for s in _ms]
                    _vi666 = [
                        {'x': v.x, 'y': v.y, 'size': v.size,
                         'drill': v.drill, 'layers': v.layers,
                         'net_id': v.net_id,
                         # #749 A: these are PRE-EXISTING vias -- copper the
                         # model still holds and the write dropped -- so they
                         # carry their own protection back, and one that had
                         # none keeps INHERITING the board's `(setup ...)`
                         # rather than gaining the prevailing spec on the way
                         # in. Without both keys a re-emitted via-in-pad ships
                         # tented instead of filled+capped+plated.
                         'tenting_attrs': dict(
                             getattr(v, 'tenting_attrs', None) or {}),
                         'inherit_when_unspecified': True,
                         # ...and a blind/micro via keeps its type word.
                         'via_type': getattr(v, 'via_type', 'through')}
                        for _, _, _mv in _lost666 for v in _mv]
                    import tempfile as _tf666, shutil as _sh666
                    _fd666, _tmp666 = _tf666.mkstemp(suffix='.kicad_pcb')
                    import os as _os666
                    _os666.close(_fd666)
                    if _aw666(output_file, _tmp666, _tr666, _vi666):
                        _sh666.move(_tmp666, output_file)
                    # The writer seeded the temp board's siblings from the
                    # output's; the output keeps its own (#1286).
                    from copy_board import SIBLING_EXTS as _sib666
                    for _e in _sib666:
                        try:
                            _os666.unlink(_os666.path.splitext(_tmp666)[0] + _e)
                        except OSError:
                            pass
            except Exception as _e666:
                print(f"  (write-divergence repair unavailable: {_e666})")
            # #666/IO_9 scoped cap move (CLI file mode, like the reaudit):
            # the bare-ball rescue shipped an escape via that conflicts
            # with a MOVABLE cap, with a relocation verified at rescue
            # time. Apply the move to the written file, mirror it into
            # pcb_data, and re-weld the moved cap's nets with the oracle
            # (union source: KiCad decides what needs welding). The full
            # clearance step must NOT rerun post-route (strands every
            # moved cap's joints, measured 6->13); this moves ONLY the
            # conflicting cap(s).
            # Sequence point 1 of the run (see _cap_moves_to_file666): the
            # plane finalize's moves follow after the finalize, and a
            # reconciliation lap, a file-mode sub-run, applies its own here.
            # The GUI front mirrors and re-welds at the same point (the
            # `if return_results:` branch above, _cap_moves_in_run666).
            _cap_moves_to_file666(output_file, 'write')

    # Update schematics with swap info if directory specified
    if schematic_dir and single_ended_target_swap_info:
        # Convert swap info to format for schematic updater
        schematic_swaps = []
        for info in single_ended_target_swap_info:
            if info.get('n1_pad') and info.get('n2_pad'):
                pad1 = info['n1_pad']
                pad2 = info['n2_pad']
                schematic_swaps.append({
                    'component_ref': pad1.component_ref,
                    'pad1': pad1.pad_number,
                    'pad2': pad2.pad_number
                })
        if schematic_swaps:
            apply_swaps_to_schematics(schematic_dir, schematic_swaps, verbose=verbose)

    config._fragility_field = None

    # #348 (glasgow /SCL): END-OF-RUN RECONCILIATION. Mid-run rip churn can
    # leave a victim net partially connected whose gap is trivially routable
    # in the FINAL board state -- /SCL shipped with 6 pads open after a rip
    # victim's re-route failed against an interim board, yet route.py
    # connects it in 0.25s when asked on the finished board (Andy proved the
    # corridor by hand-bridging it with one via first). The authoritative
    # end-of-run check above knows exactly which nets are incomplete; give
    # them ONE more standard pass against the board as written. Self-invokes
    # batch_route on the output file (one level -- final_reconcile=False),
    # mirroring repair_planes' rip-casualty self-reconnect. The
    # reconcile pass prints its own summary/JSON_SUMMARY scoped to the
    # retried nets; the failure lists in that LAST summary are the honest
    # still-open set. Runs on BOTH fronts: CLI re-invokes on the written
    # file; GUI (return_results) re-invokes on the in-memory board and
    # merges the sub-run's results (claude-tab/stress parity gap closure).
    _custody_nets9 = []
    _custody_links9 = []
    # #1339: the exact-fill links still pending after the final
    # reconciliation, for the end-of-run re-grade (None: no lap ran).
    _pending_links1339 = None
    _landed_nets1339: list = []
    _zone_complete9 = set()
    upto(progress_callback, 0.955)
    # PLANE FINALIZE (#562): the pours-first chain's repair step, absorbed.
    # Measured (3-board arch chains): the standalone repair step's entire
    # remaining value is plane-net completion its TAP machinery + the
    # kicad-oracle exact-fill reconnect earn (ux +3V3: 21 pad taps + gate
    # multipoint + rescue; oc P3.3V: one pad tap) -- the casualties-only and
    # failed-nets reconciles above cannot reach it (multipoint plane deficits
    # are neither). Run repair's exact trio IN-RUN on the written output:
    # route_planes engine (taps + region joins) -> clean_plane_copper ->
    # oracle_reconnect (KiCad exact-fill links, the completion earner).
    # ORDER SWAP: runs BEFORE the final reconciliation -- live reuse is then
    # sound by construction, and the custody nets merge into the reconcile's
    # single sub-run (one parse/base-build serves both).
    # In-process bonus: clearance_ledger is shared, so tap-escalated floors
    # flow into this run's own DRC writeback.
    # BOTH FRONTS (#562 graduation): CLI file-mode runs repair's file trio on
    # the written output; GUI (return_results) runs the SAME engine against
    # the in-memory board -- repair_planes(pcb_data=..., return_results=True)
    # already runs the shared cleanup pipeline in-memory, and the finalize
    # merges the resulting BOARD DELTA (object diff of pcb_data before/after)
    # into results_data, so the reconcile's identity-based strip de-dup keeps
    # working. The ORACLE leg needs a real file for kicad-cli's exact fill,
    # so under return_results it is deferred to the applier: the finalize
    # posts results_data['plane_finalize_oracle'] and swig_gui runs the
    # staged-save oracle (planes-tab pattern) after the copper lands on the
    # live board.
    # Gate: KICAD_PLANE_FINALIZE=1 (default ON; env var is a kill switch).
    #
    # Debug re-entry (Andy, 0805): most finalize debugging pays a full route
    # step per cycle. Two env knobs split the run at THIS boundary:
    #   KICAD_CKPT_PREFINALIZE=1  -> snapshot the just-written board (+
    #     .kicad_pro sibling) to <output-stem>.prefinalize.kicad_pcb before
    #     the finalize touches it (CLI file mode only).
    #   KICAD_FINALIZE_ONLY=1     -> with --skip-routing, run ONLY the
    #     finalize + final reconciliation on the input board's existing
    #     copper:  KICAD_FINALIZE_ONLY=1 python3 py_router/route.py \
    #       x.prefinalize.kicad_pcb --output dbg.kicad_pcb --skip-routing \
    #       --nets <same> <same params>
    _fin_only = os.environ.get('KICAD_FINALIZE_ONLY', '0') == '1'
    _reaudit9 = None  # #589: post-reconcile oracle re-audit context
    # #678: the balls the fanout PROMISED to serve by fill contact (its
    # pour-direct), read from the input's sibling .kicad_pro where the fanout
    # step recorded them. The finalize below audits every one against the
    # exact fill after routing and welds a carved-off ball back; the ship-
    # time audit after the reconciliation looks once more. Both fronts: the
    # GUI's input_file is the live project's board, whose .kicad_pro the
    # fanout tab / plan executor wrote at their step boundary.
    _prom678 = {}
    _ship_scope678 = []   # the finalize's zone nets, set on both fronts
    try:
        from protected_nets import read_pour_served_for_pcb_data as _rps678
        _prom678 = _rps678(pcb_data, input_file) or {}
    except Exception:
        _prom678 = {}
    if (os.environ.get('KICAD_CKPT_PREFINALIZE', '0') == '1'
            and output_file and not return_results and not skip_routing):
        try:
            import shutil as _sh9
            _stem9 = (output_file[:-len('.kicad_pcb')]
                      if output_file.endswith('.kicad_pcb') else output_file)
            _ck9 = _stem9 + '.prefinalize.kicad_pcb'
            _sh9.copy2(output_file, _ck9)
            _pro9 = _stem9 + '.kicad_pro'
            if os.path.exists(_pro9):
                _sh9.copy2(_pro9, _stem9 + '.prefinalize.kicad_pro')
            print(f"  CHECKPOINT: pre-finalize board -> {_ck9} "
                  f"(KICAD_CKPT_PREFINALIZE; re-enter with "
                  f"KICAD_FINALIZE_ONLY=1 + --skip-routing)")
        except Exception as _e9c:
            print(f"  (pre-finalize checkpoint failed: {_e9c})")
    # Where the copper the end-of-run pour prune may not take comes from:
    # the shipped board's copper, by value, as the plane finalize begins, as
    # it ends, after the reconciliation and before the end-of-run passes
    # (_finalize_laid_copper). Taken whenever the prune will run.
    _fin_sigs = {}
    _fin_snap = (final_reconcile and not skip_routing and not _ckpt_stop
                 and quick < 2)

    def _fin_snapshot(when):
        if _fin_snap:
            _fin_sigs[when] = _shipped_copper_signature(
                pcb_data, output_file, return_results, locals_rd666(),
                lambda rd: _write_model_copper(_orig_seg_by_net,
                                               _orig_via_by_net, rd))
    _fin_snapshot('before')
    # #1896: the zone nets this step's plane finalize served, whose pads the
    # end of the run counts per tap via on the board it ships (None: no
    # finalize ran).
    _tap_nets1896 = None
    if (final_reconcile and (not skip_routing or _fin_only)
            and not _ckpt_stop and not quick
            and (output_file or return_results)
            and not _plane_finalize_active()
            and os.environ.get('KICAD_PLANE_FINALIZE', '1') == '1'):
        if progress_callback:
            progress_callback(0, 0, "Plane finalize: what each pour reaches...")
        _orc_tmp9 = []                       # the boards staged for KiCad, dropped at the end
        try:
            _finalize_depth(+1)
            # #1063: the finalize's in-process plane cleanups skip the strict
            # collapse; the end-of-run pass grades their copper with the rest.
            from cleanup_pipeline import defer_strict_collapse as _dsc1063
            _dsc1063(+1)
            from repair_planes import (
                repair_planes as _rdp_engine, auto_detect_zones as _adz)
            from protected_nets import hands_off_names as _hands_off9
            _gui9 = bool(return_results)
            if _gui9:
                # No written file to detect zones from: derive the (net,
                # layer) pairs from the in-memory board, in zone order,
                # deduped -- the same pairs auto_detect_zones reads from the
                # file (one entry per copper layer of each pour).
                _zpairs = []
                _seen9 = set()
                for _z9 in (getattr(pcb_data, 'zones', None) or []):
                    _nm9 = (pcb_data.nets[_z9.net_id].name
                            if _z9.net_id in pcb_data.nets
                            else getattr(_z9, 'net_name', None))
                    _ly9 = getattr(_z9, 'layer', None)
                    if not _nm9 or not _ly9 or not _ly9.endswith('.Cu'):
                        continue
                    if (_nm9, _ly9) not in _seen9:
                        _seen9.add((_nm9, _ly9))
                        _zpairs.append((_nm9, _ly9))
            else:
                _zpairs = _adz(output_file)
            # Respect the caller's net filter: a net excluded by pattern is
            # excluded BY PLAN (same rule as the reconciliation above).
            # But say so LOUDLY. Since #562 a pour ALONE connects nothing --
            # a plane net outside this route's scope gets no weld, no
            # finalize, no oracle, and if no LATER route step covers it,
            # every one of its pads ships disconnected while this step
            # reports success for its own scope (review finding F1: a
            # scoped retry chain `route.py --nets 'SDRAM_*'` after a pour
            # is a realistic shape that hits this).
            if net_names:
                # (`net_names` are names, resolved exactly: a zone net is in
                # scope when it is one of them, never a namesake of one)
                _scope9 = set(net_names)
                _excluded9 = sorted({n for n, _l in _zpairs if n not in _scope9})
                _zpairs = [(n, l) for n, l in _zpairs if n in _scope9]
                if _excluded9:
                    print(f"{RED}  Plane finalize: zone net(s) "
                          f"{', '.join(_excluded9)} are OUTSIDE this route's "
                          f"--nets scope -- excluded from the finalize BY "
                          f"PLAN. Since #562 a pour alone connects nothing: "
                          f"unless a later route step covers these nets, "
                          f"their pads ship disconnected.{RESET}")
                    # ...and in the SUMMARY, not only in the log, so a later
                    # grade can tell a step that declined to weld these pads
                    # BY PLAN from one that failed to. The printed
                    # `JSON_SUMMARY:` line predates the finalize, so it does
                    # NOT carry this key; `summary` sits in `_SUMMARY_SINK` by
                    # reference, so `--json-out`, the returned dict and the
                    # JSON_SUMMARY_MIN line (printed last) do.
                    summary['finalize_excluded_nets'] = _excluded9
            _tap_nets1896 = sorted({n for n, _l in _zpairs})
            # PRE-GATE for the MODEL-BASED legs (engine taps/joins +
            # cleanup): run them only for zone nets the fill-aware checker
            # says are incomplete on THIS run's board (pcb_data == file
            # here -- the finalize precedes the reconcile). The ORACLE leg deliberately stays
            # UNGATED on the full zone-net set: the raster model
            # OVER-credits (castor-class gaps only KiCad's exact fill
            # sees), and the oracle is the model-independent verifier --
            # on a healthy board it costs one refill and exits at round 0.
            if config.via_span and config.via_span_type != 'through':
                # #1842: a via of the span reaches a plane only on a layer the
                # span has; the others are not this step's to tap
                _off1842 = sorted({f"{n} on {l}" for n, l in _zpairs
                                   if l not in config.via_span})
                if _off1842:
                    print(f"\n  Plane finalize: {len(_off1842)} pour(s) outside the via "
                          f"span {config.via_span[0]}-{config.via_span[-1]} are not "
                          f"tapped by this step: {', '.join(_off1842[:6])}"
                          f"{' ...' if len(_off1842) > 6 else ''}")
                _zpairs = [(n, l) for n, l in _zpairs if l in config.via_span]
            if config.via_span and _zpairs:
                # #1842: the finalize taps the span's pours on this step: say
                # so in the summary (by reference, as finalize_excluded_nets
                # above). With no pour on the span it has nothing to tap.
                from via_span import PLANE_FINALIZE_ATTR as _pfa1842
                setattr(config, _pfa1842, 'run')
                if isinstance(summary.get('via_span'), dict):
                    summary['via_span'] = via_span_summary(config, pcb_data)
            _zpairs_all = list(_zpairs)
            _ship_scope678 = sorted({n for n, _l in _zpairs_all})
            if _zpairs:
                from check_connected import check_net_connectivity as _cnc9
                _zbn9 = {}
                for _z9 in (getattr(pcb_data, 'zones', None) or []):
                    _zbn9.setdefault(_z9.net_id, []).append(_z9)
                _broken9 = []
                for _nid9, _net9 in pcb_data.nets.items():
                    if _net9.name not in {n for n, _l in _zpairs}:
                        continue
                    try:
                        _r9 = _cnc9(
                            _nid9,
                            [s for s in pcb_data.segments
                             if s.net_id == _nid9],
                            [v for v in pcb_data.vias if v.net_id == _nid9],
                            pcb_data.pads_by_net.get(_nid9, []),
                            _zbn9.get(_nid9, []), pcb_data=pcb_data)
                        if not _r9.get('connected'):
                            _broken9.append(_net9.name)
                    except Exception:
                        _broken9.append(_net9.name)  # unknown -> repair it
                if not _broken9:
                    print("\nPlane finalize (#562): all zone nets complete "
                          "(fill-aware) -- skipping engine/cleanup legs, "
                          "oracle verifies")
                    _zpairs = []
                else:
                    _zpairs = [(n, _l) for n, _l in _zpairs
                               if n in set(_broken9)]
            # --max-ripup 0 rips nothing, here either: the caller's other nets are not this run's to move
            _finalize_rip9 = os.environ.get('KICAD_FINALIZE_RIP', '1') == '1' and max_rip_up_count > 0
            if _zpairs:
                _zn = [n for n, _l in _zpairs]
                _zl = [_l for _n, _l in _zpairs]
                print(f"\nPlane finalize (#562): repairing "
                      f"{len(set(_zn))} zone net(s) in-run"
                      f"{' (rip authority over blockers)' if _finalize_rip9 else ''}: "
                      f"{', '.join(sorted(set(_zn)))}")
                import time as _time9
                _t9 = _time9.time()
                # Live-board reuse (KICAD_PLANE_FINALIZE_LIVE=1): hand the
                # engine THIS run's pcb_data instead of re-parsing the file it
                # just wrote -- kills the parse and, bigger, reuses the
                # ZoneFillModel caches the pour-launch ladder already built
                # for every plane net. SNAP FIRST (the reconcile lesson: the
                # written file is nm-grid-exact, the in-memory board is not,
                # and repairing against a different board than the file forks
                # the outcome). #508-class risk (write-list vs pcb_data
                # divergence) is why this has its own gate; A/B with
                # KICAD_BOARD_LEDGER=1 before defaulting it on.
                # Live reuse is sound BY CONSTRUCTION here: the finalize now
                # runs BEFORE the final reconciliation (order swap), so the
                # only writes since pcb_data was current are this run's own
                # (FILE_LEDGER-verified at the main write). The old guard
                # existed because the reconcile's CLI sub-run wrote file-only
                # copper ahead of the finalize -- that ordering is gone.
                _pcb9 = None
                if progress_callback:
                    _pcb9 = (lambda c, t, m, _o=progress_callback:
                             _o(c, t, f"Plane finalize: {m}"))
                _live9 = None
                if _gui9 or os.environ.get('KICAD_PLANE_FINALIZE_LIVE',
                                           '1') == '1':
                    from kicad_parser import snap_pcb_data_to_iu_grid \
                        as _snap9
                    _snapped9 = _snap9(pcb_data)
                    if _snapped9:
                        print(f"  Plane finalize: snapped {_snapped9} "
                              f"in-memory coordinate(s) onto the nm grid")
                    _live9 = pcb_data
                if _gui9:
                    # In-memory engine leg (GUI): repair appends its kept
                    # copper to pcb_data as REAL objects and its return
                    # branch runs the shared cleanup pipeline (the same
                    # run_post_route_cleanup call clean_plane_copper wraps),
                    # so the separate cleanup leg below is CLI-file-only.
                    # Merge the BOARD DELTA -- not the dict emissions --
                    # into results_data: identity survives into the
                    # reconcile's strip de-dup, and the delta also captures
                    # any strip-and-replace outcome exactly.
                    _b4sid9 = {id(s) for s in pcb_data.segments}
                    _b4vid9 = {id(v) for v in pcb_data.vias}
                    _b4segs9 = list(pcb_data.segments)
                    _b4vias9 = list(pcb_data.vias)
                    # what the repair asks KiCad about is the live board with
                    # this run's change-set, as the oracle leg below

                    def _stage_for_repair9():
                        _stg, _tmps = _stage_change_set666('Plane finalize (GUI)')
                        _orc_tmp9.extend(_tmps)
                        return _stg
                    _rdp_engine(
                        input_file or "", "", _zn, _zl,
                        stage_board_fn=_stage_for_repair9,
                        track_width=config.track_width,
                        clearance=config.clearance,
                        grid_step=config.grid_step,
                        via_size=config.via_size,
                        via_drill=config.via_drill,
                        hole_to_hole_clearance=config.hole_to_hole_clearance,
                        routing_layers=config.layers,
                        net_clearances=net_clearances,
                        layer_clearances=dict(config.layer_clearances or {}),
                        # #1135: the run's .kicad_dru track rules too (the
                        # CLI leg below cannot auto-read them; both legs
                        # forward the same map).
                        track_clearances=dict(config.track_clearances or {}),
                        # #1602: and the scoped rules (#1491).
                        scoped_clearance_rules=_scoped_rules_of(config),
                        # The finalize's reroute sub-runs route by THIS
                        # step's knobs, not batch_route's defaults.
                        route_knobs=_finalize_route_knobs(_reconcile_kwargs),
                        # #338 (review DRC-1): forward THIS run's RESOLVED
                        # copper-to-edge floor. The engine's own re-resolve
                        # cannot work here: its PLANE_EDGE_CLEARANCE default
                        # (0.5) reads as an explicit override and masks the
                        # project rule, so a board declaring 0.6 got finalize
                        # copper at 0.5 -- real edge DRC.
                        board_edge_clearance=config.board_edge_clearance,
                        # #581: forward the resolved same-net pad via
                        # clearance -- the output's .kicad_pro sibling
                        # does not exist yet mid-run, so the engine's
                        # own auto-read would find nothing.
                        same_net_pad_clearance=(
                            config.same_net_pad_clearance
                            if config.same_net_pad_clearance > 0 else None),
                        # Rip authority (0804-wave finding): the absorbed
                        # repair step ran with --rip-blocker-nets in 143/150
                        # recorded chains, and dropping it left "unroutable
                        # without rip authority" oracle links shipping open
                        # (30 boards / 54 deferrals in the wave). The engine
                        # already skips #521-protected nets as blockers and
                        # custody-restores casualties; KICAD_FINALIZE_RIP=0
                        # reverts for A/B.
                        rip_blocker_nets=_finalize_rip9,
                        # #1621: never a net this step's --nets negates
                        hands_off_nets=sorted(_hands_off9(pcb_data)),
                        power_nets=power_nets,
                        power_nets_widths=power_nets_widths,
                        # The step's netclass widths: without them the
                        # finalize read class nets at the board default and
                        # the pad-entry allowance never bounded its taps
                        # (#2047); under --escalation off/board the region
                        # joins also keep each plane net at its own width /
                        # floor (net class / .kicad_dru / impedance).
                        net_track_widths=dict(config.net_track_widths or {}),
                        net_layer_widths=_net_layer_draw_widths(config, pcb_data),
                        join_design_rules=getattr(config, 'rules', None),
                        netclass_width_floors=dict(
                            getattr(config, 'netclass_width_floors', None) or {}),
                        # #658: the chain's layer economics reach the
                        # finalize legs (previously uniform 1.0 -- welds
                        # traveled priced-up layers for free).
                        layer_costs=list(config.layer_costs or []) or None,
                        pcb_data=pcb_data, return_results=True,
                        progress_callback=_pcb9)
                    # The engine edits pcb_data's copper in place after its
                    # last sub-run too; nothing cached against the old copper
                    # may answer for the reconcile laps that follow.
                    bump_copper_epoch(pcb_data)
                    _cursid9 = {id(s) for s in pcb_data.segments}
                    _curvid9 = {id(v) for v in pcb_data.vias}
                    _new_s9 = [s for s in pcb_data.segments
                               if id(s) not in _b4sid9]
                    _new_v9 = [v for v in pcb_data.vias
                               if id(v) not in _b4vid9]
                    _rm_s9 = [s for s in _b4segs9 if id(s) not in _cursid9]
                    _rm_v9 = [v for v in _b4vias9 if id(v) not in _curvid9]
                    # A removal naming copper THIS run emitted drops it from
                    # our write-lists instead of riding the remove channels.
                    _given_s9, _given_v9 = _withdraw_own_copper(
                        results_data, _rm_s9, _rm_v9)
                    if _new_s9 or _new_v9:
                        results_data.setdefault('results', []).append({
                            'net_name': '(plane finalize)',
                            'success': True,
                            'new_segments': _new_s9,
                            'new_vias': _new_v9})
                    results_data.setdefault('segments_to_remove', []).extend(_given_s9)
                    results_data.setdefault('vias_to_remove', []).extend(_given_v9)
                    print(f"  Plane finalize (GUI): +{len(_new_s9)} seg(s) "
                          f"+{len(_new_v9)} via(s), -{len(_rm_s9)} seg(s) "
                          f"-{len(_rm_v9)} via(s) merged into results")
                else:
                    _rdp_engine(
                        output_file, output_file, _zn, _zl,
                        track_width=config.track_width,
                        clearance=config.clearance,
                        grid_step=config.grid_step,
                        via_size=config.via_size,
                        via_drill=config.via_drill,
                        hole_to_hole_clearance=config.hole_to_hole_clearance,
                        routing_layers=config.layers,
                        net_clearances=net_clearances,
                        # #498: forward THIS run's resolved per-layer map --
                        # the output file's .kicad_dru sibling does not exist
                        # yet, so the engine's own auto-read would find none
                        # and tap/join copper would route blind to the rules.
                        layer_clearances=dict(config.layer_clearances or {}),
                        # #1135: same reason for the track-to-track rules.
                        track_clearances=dict(config.track_clearances or {}),
                        # #1602: and the scoped rules (#1491).
                        scoped_clearance_rules=_scoped_rules_of(config),
                        # The finalize's reroute sub-runs route by THIS
                        # step's knobs, not batch_route's defaults.
                        route_knobs=_finalize_route_knobs(_reconcile_kwargs),
                        # #338 (review DRC-1): same reason for the edge floor
                        # -- output_file has no sibling .kicad_pro yet, and
                        # the engine default 0.5 masks the project read.
                        board_edge_clearance=config.board_edge_clearance,
                        # #581: forward the resolved same-net pad via
                        # clearance -- the output's .kicad_pro sibling
                        # does not exist yet mid-run, so the engine's
                        # own auto-read would find nothing.
                        same_net_pad_clearance=(
                            config.same_net_pad_clearance
                            if config.same_net_pad_clearance > 0 else None),
                        # Same rip-authority restoration as the GUI leg above.
                        rip_blocker_nets=_finalize_rip9,
                        # #1621: the board below may be a fresh parse, which
                        # carries no stash -- hand the set over explicitly
                        hands_off_nets=sorted(_hands_off9(pcb_data)),
                        power_nets=power_nets,
                        power_nets_widths=power_nets_widths,
                        # The step's netclass widths: without them the
                        # finalize read class nets at the board default and
                        # the pad-entry allowance never bounded its taps
                        # (#2047); under --escalation off/board the region
                        # joins also keep each plane net at its own width /
                        # floor (net class / .kicad_dru / impedance).
                        net_track_widths=dict(config.net_track_widths or {}),
                        net_layer_widths=_net_layer_draw_widths(config, pcb_data),
                        join_design_rules=getattr(config, 'rules', None),
                        netclass_width_floors=dict(
                            getattr(config, 'netclass_width_floors', None) or {}),
                        # #658: same layer economics as the GUI leg above.
                        # 34d2e448 forwarded layer_costs to the _gui9 branch
                        # ONLY, so on the CLI -- every replay, stress and
                        # corpus run -- the finalize's welds/taps/reconnects
                        # still travelled priced-up layers for free, which is
                        # the exact defect that commit set out to close.
                        layer_costs=list(config.layer_costs or []) or None,
                        pcb_data=_live9,
                        progress_callback=_pcb9)
                print(f"  [finalize timing] engine leg: "
                      f"{_time9.time() - _t9:.1f}s")
                if not _gui9:
                    _t9 = _time9.time()
                    from pcb_modification import clean_plane_copper
                    _cs, _cr = clean_plane_copper(
                        output_file, sorted(set(_zn)),
                        config.clearance, config.grid_step,
                        config.board_edge_clearance)
                    print(f"  [finalize timing] cleanup leg: "
                          f"{_time9.time() - _t9:.1f}s")
                    if _cs or _cr:
                        print(f"  Plane finalize cleanup: closed {_cs} stub "
                              f"gap(s), trimmed {_cr} dead-end segment(s)")
            # ORACLE leg: kicad-cli computes the exact fill, so this leg
            # needs a REAL file on disk.
            #   CLI -- the written output_file.
            #   GUI -- a STAGED file: the caller's live board (stage_board_fn)
            #          with this run's pending copper written onto it, which
            #          is exactly what output_file holds at this point in file
            #          mode. Staging here (rather than deferring to the
            #          applier) is what makes the two fronts agree: the oracle
            #          copper lands BEFORE the final reconciliation and its
            #          unroutable links feed custody, same as the CLI.
            # The base MUST come from stage_board_fn, never from input_file:
            # the GUI's input_file is the ORIGINAL board on disk and is
            # missing whatever earlier chain steps applied in-session
            # (staging from it measured GUI DRC 431 vs CLI 0).
            _orc_file9 = None
            if _zpairs_all and not _gui9:
                _orc_file9 = output_file
            elif _zpairs_all and _gui9 and stage_board_fn is not None:
                # The shared staging: the live board, this run's change-set
                # and the #666 cap moves applied so far -- the CLI's written
                # board carries those (its file block runs before this; a
                # move the finalize itself queues comes after, on both).
                # None (no save, nothing written, or an error it prints)
                # falls back to the post-apply oracle below.
                _orc_file9, _stg_tmps9 = _stage_change_set666(
                    'Plane finalize (GUI)')
                _orc_tmp9.extend(_stg_tmps9)
            if _zpairs_all and _gui9 and _orc_file9 is None:
                # FALLBACK only (no stage_board_fn, or staging failed): post
                # the net list + engine-resolved params and let the applier
                # run the staged-save oracle after the copper lands (the
                # planes-tab pattern). Custody cannot merge into the
                # reconcile on this path -- there is no verdict yet.
                _zna = sorted({n for n, _l in _zpairs_all})
                from kicad_oracle import oracle_net_widths_by_name as _onw9
                results_data['plane_finalize_oracle'] = {
                    'nets': _zna,
                    'clearance': config.clearance,
                    'track_width': config.track_width,
                    'via_size': config.via_size,
                    'via_drill': config.via_drill,
                    'grid_step': config.grid_step,
                    'hole_to_hole_clearance': config.hole_to_hole_clearance,
                    # #498: the run's own map, resolved once for both fronts
                    'layer_clearances': dict(config.layer_clearances or {}),
                    # #658 (audit finding): the CLI finalize prices layers for
                    # its oracle leg; this posted param set omitted them, so
                    # the GUI's counterpart built a BARE config and its weld
                    # router ran at UNIFORM layer economics -- welds crossing
                    # a priced-up plane layer for free, and the #658
                    # forbidden-layer guards inert. Class-1 parity gap: a new
                    # engine parameter has to reach BOTH fronts.
                    'layers': list(config.layers or []),
                    'layer_costs': (list(config.layer_costs)
                                    if getattr(config, 'layer_costs', None)
                                    else []),
                    # #658 power-net membership and #1033 per-net widths
                    # (what the CLI's oracle leg gets), by NAME (#1133): they
                    # used to ride keyed by this run's net ids -- on the GUI,
                    # pcbnew's netcodes -- and the applier's staged save
                    # numbers its nets afresh, so they landed on other nets.
                    'net_widths_by_name': _onw9(config, pcb_data.nets),
                    # #1137: the run's resolved class map, by NAME -- the
                    # applier's staged save numbers its nets afresh.
                    'net_clearances_by_name':
                        config.net_clearances_by_name(pcb_data.nets),
                    # #1290: the run's resolved edge floor and same-net pad
                    # via clearance, as the in-run oracle's _ocfg carries them.
                    'board_edge_clearance': config.board_edge_clearance,
                    'same_net_pad_clearance': config.same_net_pad_clearance,
                }
                # Hands-off for the reconcile comes from the FILL-AWARE
                # checker instead of the oracle verdict: zone nets the model
                # says are complete after the engine leg must not be
                # re-touched by the STALE failure buckets (the pf7
                # regression class). Model over-credit only defers a fix to
                # the post-apply oracle -- never breaks a healthy net.
                try:
                    from check_connected import (
                        check_net_connectivity as _cnc9b)
                    _zbn9b = {}
                    for _z9b in (getattr(pcb_data, 'zones', None) or []):
                        _zbn9b.setdefault(_z9b.net_id, []).append(_z9b)
                    for _nid9b, _net9b in pcb_data.nets.items():
                        if _net9b.name not in set(_zna):
                            continue
                        try:
                            _r9b = _cnc9b(
                                _nid9b,
                                [s for s in pcb_data.segments
                                 if s.net_id == _nid9b],
                                [v for v in pcb_data.vias
                                 if v.net_id == _nid9b],
                                pcb_data.pads_by_net.get(_nid9b, []),
                                _zbn9b.get(_nid9b, []), pcb_data=pcb_data)
                            if _r9b.get('connected'):
                                _zone_complete9.add(_net9b.name)
                        except Exception:
                            pass
                except Exception:
                    pass
                if _zone_complete9:
                    print(f"  Plane finalize (GUI): {len(_zone_complete9)} "
                          f"zone net(s) verified complete (fill-aware) -- "
                          f"hands-off for the reconciliation")
            if _orc_file9:
                # Oracle + custody scope: ALL zone nets (see the pre-gate
                # note -- the oracle is the model-independent verifier).
                import time as _time9
                _zna = sorted({n for n, _l in _zpairs_all})
                _t9 = _time9.time()
                from kicad_oracle import (oracle_reconnect,
                                          oracle_net_widths_by_name,
                                          oracle_net_ids_by_name)
                # #1290: the run's RESOLVED copper-to-edge floor, as the
                # engine leg above gets it -- re-reading the project dropped an
                # explicit --board-edge-clearance above the board's rule.
                _oedge = config.board_edge_clearance
                # #658 fifth power path: this config used to be BARE (no
                # layers/layer_costs), so the oracle's weld router ran at
                # UNIFORM layer economics -- on the #589 champion 86% of the
                # In1 power residue (62mm at the 0.2/0.4/0.8 width-upgrade
                # rungs) was weld copper laid straight across the GND plane
                # layer while --layer-costs priced it 6x for everyone else.
                # Costs are soft, so a weld that must touch a plane layer
                # (a GND link onto In1) still can.
                _ocfg = GridRouteConfig(
                    clearance=config.clearance,
                    track_width=config.track_width,
                    via_size=config.via_size, via_drill=config.via_drill,
                    grid_step=config.grid_step,
                    layers=list(config.layers),
                    layer_costs=(list(config.layer_costs)
                                 if getattr(config, 'layer_costs', None)
                                 else []),
                    board_edge_clearance=_oedge,
                    # #581/#1290: its welds keep vias off same-net pads like
                    # every other copper of this run.
                    same_net_pad_clearance=config.same_net_pad_clearance,
                    # (the oracle is told it apart; the repair of cut pieces
                    # below reads it here)
                    hole_to_hole_clearance=config.hole_to_hole_clearance)
                # #1033: power-net membership and the per-net widths ride
                # along, so the weld's width ladder (and its
                # narrowing record) reads the net's own width -- a netclass or
                # stored-impedance width, not only a --power-nets one. All by
                # NAME (#1133): the oracle re-parses its board, and on the GUI
                # that is a pcbnew save whose net ids are not this run's.
                _wbn9 = oracle_net_widths_by_name(config, pcb_data.nets)
                from kicad_dru import install_layer_clearances
                # the run's RESOLVED map (expanded over the board's copper,
                # not this config's routed subset), as the GUI payload carries
                install_layer_clearances(
                    _ocfg, dict(config.layer_clearances or {}),
                    input_file, None)
                # #527 follow-up: the oracle's own per-round / per-link
                # callbacks were already there, but THIS call site never
                # passed one -- so the whole leg ran behind the cleanup
                # pipeline's last message ("Cleanup: soft-joint bridging..."),
                # which reads as a hang. It is the longest silent stretch in
                # the run: on a board where the model and KiCad's exact fill
                # disagree the oracle can spend minutes routing the missing
                # links (act_probe_2ghz: 33 links, ~10k seeded on-pad start
                # cells per blocked endpoint).
                #
                # cancel_check IS threaded, and is custody-safe here by
                # construction (#527's rule: cancel must never abandon a
                # restore half-done). The oracle leg is purely ADDITIVE --
                # it welds links KiCad reports missing -- and its own
                # cancel_check breaks only BETWEEN links/rounds, then returns
                # the normal result dict. So a cancel lands every weld
                # completed so far and drops only the unstarted ones; it can
                # never strand a net at zero copper the way an interrupted
                # rip/restore could.
                _opc9 = None
                if progress_callback:
                    _opc9 = (lambda c, t, m, _o=progress_callback:
                             _o(c, t, f"Plane finalize: {m}"))
                # #1137: the run's resolved class map (after the
                # --clearance-ceiling clamp) by NAME: the oracle re-parses its
                # board every round, and on the GUI that board is a pcbnew
                # save whose net ids are not this run's.
                _ncbn9 = config.net_clearances_by_name(pcb_data.nets)
                _orc = oracle_reconnect(
                    _orc_file9, _zna, _ocfg,
                    track_via_clearance=defaults.PLANE_TRACK_VIA_CLEARANCE,
                    hole_to_hole_clearance=config.hole_to_hole_clearance,
                    progress_callback=_opc9,
                    cancel_check=cancel_check,
                    project_from=input_file,
                    net_clearances_by_name=_ncbn9,
                    net_widths_by_name=_wbn9,
                    # #1133: its returned copper comes back on THIS run's
                    # net ids (the _gui9 merge below hands it to the applier)
                    net_ids_by_name=oracle_net_ids_by_name(pcb_data.nets))
                print(f"  [finalize timing] oracle leg: "
                      f"{_time9.time() - _t9:.1f}s")
                # A pour piece the oracle could not weld back because
                # routes of this run ring it off: a neck through the ring,
                # and the routes it crosses laid again round it
                # (pour_cut_exchange, a transaction kept only on KiCad's
                # verdict). It edits the oracle's board and returns its
                # copper in the oracle's keys: the GUI merges it below the
                # way it merges the oracle's.
                _cut9 = None
                if _orc.get('available') and _orc.get('remaining_links'):
                    from pour_cut_exchange import (movable_copper as _mc9,
                                                   repair_cut_pieces as _rcp9)
                    _mov9 = _mc9(pcb_data, results)
                    if _mov9:
                        _cut9 = _rcp9(
                            _orc_file9, _orc['remaining_links'], _mov9, _ocfg,
                            project_from=input_file,
                            net_clearances_by_name=_ncbn9,
                            net_widths_by_name=_wbn9,
                            net_ids_by_name=oracle_net_ids_by_name(
                                pcb_data.nets))
                        if _cut9['tried']:
                            print(f"  [finalize timing] cut-piece repair: "
                                  f"{_cut9['time']:.1f}s, {_cut9['tried']} "
                                  f"tries")
                            summary['pour_cut_exchange'] = {
                                k: _cut9[k] for k in ('repaired', 'tried',
                                                      'time')}
                        if _cut9.get('whole'):
                            # (a net the repair joined a piece of but left in
                            # more than one keeps its links: the reconcile
                            # still owes it the rest)
                            _rep9 = set(_cut9['whole'])
                            _left9 = [l for l in _orc['remaining_links']
                                      if l[0] not in _rep9]
                            _orc['remaining'] = max(
                                0, (_orc.get('remaining') or 0)
                                - (len(_orc['remaining_links']) - len(_left9)))
                            _orc['remaining_links'] = _left9
                # #713 item 3: this leg had NO summary key at all, so an
                # `available: False` -- the authoritative zone-aware check
                # never running -- was invisible to every JSON_SUMMARY
                # consumer, and the run read as fully checked. `oracle_check`
                # describes a DIFFERENT, opt-in end-of-run check and says
                # nothing about this one.
                summary['oracle_reconnect'] = {
                    k: _orc.get(k) for k in
                    ('available', 'reason', 'why', 'rounds', 'links_routed',
                     'links_failed', 'remaining')}
                if _orc.get('links_routed'):
                    _oracle_nets984.update(_zna)
                # #589: keep the oracle's net list + config (and its by-name
                # class and width maps, #1137/#1133) for the post-
                # reconciliation passes: the verified-pour re-audit on both
                # fronts (the GUI's stages a board as this leg did), the
                # opt-in #589 re-audit and #678 weld on the CLI file.
                _reaudit9 = (list(_zna), _ocfg, _ncbn9, _wbn9)
                if _gui9:
                    # The staged file is a throwaway: the oracle's copper
                    # goes back through the change-set (shared with the #666
                    # cap-move re-weld, _merge_staged_oracle_copper).
                    _merge_staged_oracle_copper(
                        _orc, results_data, pcb_data, all_swap_segments,
                        all_swap_vias, '(plane finalize oracle)',
                        'Plane finalize oracle (GUI)')
                    if _cut9 and _cut9['repaired']:
                        _merge_staged_oracle_copper(
                            _cut9, results_data, pcb_data, all_swap_segments,
                            all_swap_vias, '(pour cut exchange)',
                            'Pour cut exchange (GUI)')
                try:
                    import json as _json9
                    print('JSON_ORACLE: ' + _json9.dumps(
                        {k: v for k, v in _orc.items()
                         if k not in ('new_segments', 'new_vias')}))
                except Exception:
                    pass
                # Custody (the reason this runs IN-RUN): links the oracle's
                # own router leaves flagged after 3 rounds failed WITHOUT
                # rip authority -- its link-router cannot rip a signal net
                # sitting on the only corridor. Their nets MERGE into the
                # final reconciliation below (order swap: finalize first,
                # ONE sub-run for failed signal nets + stubborn plane nets
                # -- saves a whole parse + base-build self-invocation, and
                # the reconcile then retries signals against the WELDED
                # planes, pours-first-consistent).
                _rl9 = _orc.get('remaining_links')
                # `remaining` counts links that no copper can ever join
                # (cross-board) as well, so gate custody on the FILTERED
                # detail when we have it -- otherwise a multi-outline board
                # pays a doomed reconcile (with rip authority) every run.
                # remaining_links is None ONLY when the link detail was never
                # obtained (source failure / cancel), where `remaining` may
                # be a stale count: fall back to all zone nets there, but
                # never on an empty list, which honestly means "none left".
                _has_custody = (_rl9 is None and _orc.get('remaining', 0) > 0) \
                    or bool(_rl9)
                if _orc.get('available') and _has_custody:
                    # Custody scope = exactly the nets with remaining links
                    # (ux pf7: the 6 stubborn links were ALL GND; putting
                    # every zone net in custody re-touched gate-connected
                    # +3V3 and broke it).
                    _custody_nets9 = (sorted({l[0] for l in _rl9})
                                      if _rl9 else list(_zna))
                    # #572: keep the EXACT links -- the reconcile routes
                    # them as forced edges; net-level retry alone is
                    # structurally blind to them (the fill-model zone
                    # credit both skips the net as "Already fully
                    # connected" and, past the skip, derives no missing
                    # edge -- a 0-copper vacuous success, measured on
                    # ghoul GND).
                    # CLASSIFY before welding (#659), on the DEFAULT path.
                    # The same rule the opt-in summary check applies: a
                    # remaining link whose endpoint sits on pad-less copper
                    # is DEBRIS, and handing it to the reconcile as a forced
                    # edge routes copper to dead metal. The oracle's own
                    # debris pass is meant to delete such copper, but its
                    # locator cannot see a via-only cluster, so those links
                    # arrive here intact. Deletion is handled by the late
                    # orphan sweep; what matters here is not WELDING them.
                    _custody_links9 = list(_rl9 or [])
                    try:
                        from check_connected import (
                            classify_unconnected_link as _cul9)
                        _name2id9 = {n.name: i
                                     for i, n in pcb_data.nets.items()}
                        _live9, _dead9 = [], 0
                        for _lk9 in _custody_links9:
                            _lid9 = _name2id9.get(_lk9[0])
                            if _lid9 is None:
                                _live9.append(_lk9)
                                continue
                            _ca9, _cb9 = _cul9(
                                pcb_data, _lid9, _lk9[1], _lk9[2],
                                _lk9[1][3] if len(_lk9[1]) > 3 else None,
                                _lk9[2][3] if len(_lk9[2]) > 3 else None)
                            if 'padless' in (_ca9, _cb9):
                                _dead9 += 1
                            else:
                                _live9.append(_lk9)
                        if _dead9:
                            print(f"  Plane finalize: {_dead9} of "
                                  f"{len(_custody_links9)} remaining link(s) "
                                  f"point at PAD-LESS copper (#659) -- not "
                                  f"weld targets; the late orphan sweep "
                                  f"removes them, but keeps locked or "
                                  f"sense-held copper")
                            _custody_links9 = _live9
                            # A net left with no live link has nothing for
                            # the reconcile to route. Drop it from custody --
                            # but do NOT add it to _zone_complete9 below,
                            # which asserts KiCad verified it complete. It
                            # did not; its debris is simply not routable.
                            _custody_nets9 = sorted({l[0] for l in _live9}) \
                                if _live9 else []
                    except Exception as _ce9:
                        print(f"  (finalize link classification skipped: "
                              f"{_ce9})")
                    # Zone nets KiCad verified COMPLETE are hands-off for
                    # the reconcile: the main run's failure buckets are
                    # STALE after the finalize fixes nets.
                    _zone_complete9 = set(_zna) - set(_custody_nets9) \
                        - {l[0] for l in (_rl9 or [])}
                    print(f"  Plane finalize: {_orc['remaining']} oracle "
                          f"link(s) unroutable without rip authority on "
                          f"{', '.join(_custody_nets9)} -- joining the "
                          f"final reconciliation")
                else:
                    # Oracle verdict: every zone net complete -- none of
                    # them may be re-touched by the stale failure buckets.
                    if _orc.get('available'):
                        _zone_complete9 = set(_zna)
            # #678 PROMISE DEFENCE, finalize half. Every ball the fanout
            # promised to serve by fill contact is audited against the exact
            # fill of the board the oracle just verified (the raster model
            # when no file can be refilled -- disclosed as the source). A
            # ball whose island the routing carved off the sourced region
            # becomes ONE MORE CUSTODY LINK for the final reconciliation --
            # anchored at the BALL, the tap site the fanout reserved for
            # exactly this, so a via there is the drop the promise displaced
            # and the endpoint can never be classed pad-less debris (#659).
            # The oracle's own link for that island is anchored at a fill
            # sample and lives or dies with the rest of its net's list; this
            # one names the ball. Runs whatever the oracle's availability.
            if _prom678 and _zpairs_all:
                try:
                    from pour_promise import (audit_pour_promises as _apo678,
                                              format_audit as _fa678,
                                              summary_entry as _se678)
                    _pd678 = pcb_data
                    if _orc_file9 and not _gui9:
                        # CLI: the oracle edits the FILE in place and
                        # pcb_data lags it (the reconcile re-parses for the
                        # same reason); audit the board KiCad will refill.
                        from kicad_parser import parse_kicad_pcb as _pk678
                        _pd678 = _pk678(_orc_file9)
                    _aud678 = _apo678(
                        _pd678, _prom678, board_file=_orc_file9,
                        project_from=input_file,
                        zone_net_names={n for n, _l in _zpairs_all})
                    print("  " + _fa678(_aud678, 'finalize'))
                    summary.setdefault('pour_served', {})['finalize'] = \
                        _se678(_aud678)
                    try:   # GUI front reads results_data, not the summary
                        results_data['pour_served'] = summary['pour_served']
                    except (NameError, UnboundLocalError):
                        pass
                    _add678 = [d for d in _aud678['detached']
                               if d.get('link')]
                    # The AUDIT above is disclosure and always runs. Turning
                    # its findings into custody links CHANGES COPPER, which
                    # no A/B has yet shown pays -- and the chain it was tried
                    # on cannot show it (see env_knobs.POUR_PROMISE_WELD for
                    # the measured run-to-run spread). Opt-in until a corpus
                    # A/B decides it.
                    if _add678 and not env_knobs.POUR_PROMISE_WELD:
                        print(f"  Pour-served balls (#678): {len(_add678)} "
                              f"carved-off ball(s) on "
                              f"{', '.join(sorted({d['net'] for d in _add678}))}"
                              f" -- NOT welded (set KICAD_POUR_PROMISE_WELD=1 "
                              f"to defend them)")
                        summary['pour_served']['finalize']['weld'] = 'off'
                        _add678 = []
                    if _add678:
                        _custody_links9.extend(d['link'] for d in _add678)
                        for _d678 in _add678:
                            if _d678['net'] not in _custody_nets9:
                                _custody_nets9.append(_d678['net'])
                            _zone_complete9.discard(_d678['net'])
                        print(f"  Pour-served balls (#678): {len(_add678)} "
                              f"pad-anchored weld link(s) on "
                              f"{', '.join(sorted({d['net'] for d in _add678}))}"
                              f" -- joining the final reconciliation")
                    _nolink678 = len(_aud678['detached']) - len(_add678)
                    if _nolink678 and env_knobs.POUR_PROMISE_WELD:
                        print(f"  Pour-served balls (#678): {_nolink678} "
                              f"detached ball(s) with no sourced copper to "
                              f"weld to -- nothing to route")
                except Exception as _pe678:
                    print(f"  (pour-served ball audit skipped: {_pe678})")
        except (Exception, SystemExit) as _e:
            # The failure must name its blast radius: JSON_SUMMARY was
            # already printed BEFORE the finalize, so a grader reading it
            # sees the pre-finalize tally -- nets the raster model
            # over-credits (castor class) ship open with no failure record
            # unless the operator sees THIS line. (Review finding F3.)
            _unverified9 = sorted({n for n, _l in (locals().get('_zpairs_all')
                                                   or [])})
            print(f"{RED}  plane finalize pass FAILED: {_e}\n"
                  f"  Zone net(s) left UNVERIFIED by the kicad-oracle: "
                  f"{', '.join(_unverified9) if _unverified9 else '(none in scope)'} "
                  f"-- the printed JSON_SUMMARY predates the finalize and "
                  f"may over-credit these nets; re-verify with "
                  f"check_connected/check_drc before trusting this board."
                  f"{RESET}")
        finally:
            _finalize_depth(-1)
            if '_dsc1063' in locals():
                _dsc1063(-1)
            _drop_staged666(_orc_tmp9)

    # #666 sequence point 2: the cap moves the plane finalize's repair
    # sub-runs queued. They share this board (live reuse), so they are on its
    # ledger -- but this run's file block ran before the finalize, so on the
    # CLI they reached no file and the escape via shipped on the cap. A
    # finalize without live reuse (KICAD_PLANE_FINALIZE_LIVE=0) repaired a
    # board it parsed itself and hands its moves back. Before the
    # reconciliation, so it sees the moved caps (the CLI's lap re-parses the
    # file, the GUI's routes on this model).
    if final_reconcile and not _ckpt_stop:
        try:
            import repair_planes as _rpm666
            _hb666 = list(getattr(_rpm666.repair_planes,
                                  'handed_back_cap_moves', None) or [])
            _rpm666.repair_planes.handed_back_cap_moves = []
        except Exception:
            _hb666 = []
        if _hb666:
            _q666b = getattr(pcb_data, '_pending_cap_moves', None)
            if _q666b is None:
                _q666b = pcb_data._pending_cap_moves = []
            _q666b.extend(m for m in _hb666
                          if not any(m is _m for _m in _q666b))
        if return_results:
            _cap_moves_in_run666('plane finalize')
        elif output_file and os.path.isfile(output_file):
            _cap_moves_to_file666(output_file, 'plane finalize')

    _fin_snapshot('after')

    def _gui_write_model(rd):
        """The board the GUI applier will produce from `rd`: input copper
        MINUS what it removes PLUS what it adds, as ({net: segs}, {net: vias}).
        NOT pcb_data, which also carries orphan copper from rip/reroute that
        reaches no apply channel (the same trap the #8 write-model sweep
        documents). (_write_model_copper)"""
        return _write_model_copper(_orig_seg_by_net, _orig_via_by_net, rd)

    # #655: the zero-copper scan must run BEFORE the reconcile gate --
    # when the only casualties are phase-3 victims outside every bucket,
    # the buckets alone would skip the reconcile entirely.
    _zero_pre9 = []
    if final_reconcile and not skip_routing and not _ckpt_stop:
        _copper_pre9 = ({s.net_id for s in pcb_data.segments}
                        | {v.net_id for v in pcb_data.vias})
        _zone_pre9 = {z.net_id for z in pour_zones(pcb_data.zones)}
        _scope_pre9 = {nid for _n, nid in net_ids}
        _zero_pre9 = sorted(
            net.name for nid, net in pcb_data.nets.items()
            if nid in _scope_pre9 and nid not in _copper_pre9
            and nid not in _zone_pre9 and len(net.pads) >= 2)
    _laps = []              # the board before the first lap and after each
    if (final_reconcile and not skip_routing and not _ckpt_stop
            and not quick
            and (output_file or return_results)
            and (failed_single or failed_multipoint or _custody_nets9
                 or _victim_retry_names or open_single or _zero_pre9)):
        # #562 order swap: stubborn-oracle-link plane nets (custody) merge
        # into THIS sub-run instead of a second self-invocation -- one
        # parse/base-build serves both, and signal retries now run against
        # the welded planes.
        _rec_names = list(dict.fromkeys(
            n for n in (failed_single
                        + [m['net_name'] for m in failed_multipoint]
                        + _custody_nets9
                        + _victim_retry_names
                        # open_single: a KEPT result whose pads are still
                        # disconnected (non-multipoint). The bucket CLAUDE.md
                        # warns contributes to NEITHER failure term -- and it
                        # never fed the reconcile either, so such a net got
                        # no retry at all (found in the 2026-08-05 victim
                        # audit; same nobody's-responsibility shape).
                        + open_single)
            if n not in _zone_complete9))
        # #655 zero-copper backstop: a phase-3 tap-rip victim whose FINAL
        # reroute never landed ships with NO copper while every ledger
        # still says 'routed' (terminal_restores empty, failed_single
        # empty, story status stale) -- the nobody's-responsibility
        # bucket. Catch it by MEASUREMENT, not bookkeeping: any in-scope
        # multi-pad net with zero segments AND zero vias at reconcile
        # time gets enrolled. Zone-owning nets are exempt (a pour-served
        # plane net is legitimately trackless).
        _known9 = set(_rec_names)
        _zero9 = [n for n in _zero_pre9
                  if n not in _known9 and n not in _zone_complete9]
        if _zero9:
            print(f"  Zero-copper backstop (#655): {len(_zero9)} net(s) "
                  f"with NO copper yet absent from every failure bucket "
                  f"-- enrolling: {', '.join(_zero9)}")
            _rec_names.extend(_zero9)
        if os.environ.get('KICAD_SCOPE_DEBUG'):
            print(f"  [scope-dbg] reconcile buckets: "
                  f"failed_single={len(failed_single)} "
                  f"failed_multipoint={len(failed_multipoint)} "
                  f"custody={len(_custody_nets9)} "
                  f"victims={len(_victim_retry_names)} "
                  f"open_single={len(open_single)} "
                  f"zero={len(_zero9)}")
            for _m in failed_multipoint[:6]:
                print(f"  [scope-dbg] fm entry: {_m['net_name']} "
                      f"oracle={_m.get('oracle_only', False)} "
                      f"pads={len(_m.get('failed_pads', []))}")
        upto(progress_callback, 0.975)
        print(f"\nFinal reconciliation: retrying {len(_rec_names)} "
              f"incomplete/custody net(s) against the finished board: "
              f"{', '.join(_rec_names)}")
        try:
            _rk = dict(_reconcile_kwargs)
            # force_reroute must NOT forward: the strip already happened in
            # THIS run; a forwarded flag would re-strip the retried nets'
            # partial copper (and thrash on a second failure).
            _rk.update(final_reconcile=False, skip_routing=False,
                       force_reroute=False, rip_preexisting=False)
            # #572 (fix direction 2): hand the oracle's EXACT unroutable
            # links to the sub-run as forced edges. Without them the
            # sub-run's model-credited connectivity both skips the custody
            # net ("Already fully connected") and, past the skip, derives no
            # missing edge (0-copper vacuous success) -- the link ships open
            # while every retry claims success. With them the sub-run routes
            # the exact endpoints, and a blocked link feeds the standard
            # frontier analysis -> rip ladder -> retries.
            # #659: the oracle summary check's GENUINE opens ride the same
            # channel as the plane finalize's custody links. Without them the
            # sub-run's own model both skips the net ("Already fully
            # connected" -- the very verdict KiCad just contradicted) and,
            # past the skip, derives no missing edge: the net was enrolled,
            # retried, and reported success while shipping the same open.
            _forced659 = list(_custody_links9)
            if _oracle_open_links:
                _rec_set659 = set(_rec_names)
                _fresh659 = [l for l in _oracle_open_links
                             if l[0] in _rec_set659]
                if _fresh659:
                    print(f"  Oracle-open forced links (#659): "
                          f"{len(_fresh659)} exact endpoint pair(s) on "
                          f"{', '.join(sorted({l[0] for l in _fresh659}))}")
                    _forced659.extend(_fresh659)
            if _forced659:
                _rk['oracle_links'] = _forced659
            # #527 follow-up: the inner run forwards the SAME progress
            # callback, so its routing/rescue/cleanup messages were pixel-
            # identical to the first pass's and the GUI looked like it ran
            # the whole process twice. Prefix them.
            _outer_pcb = _rk.get('progress_callback')
            if _outer_pcb:
                _rk['progress_callback'] = (
                    lambda c, t, m, _o=_outer_pcb: _o(
                        c, t, f"Final reconcile: {m}"))
            # Rip-authority escalation (#103 self-applied): nets that died with
            # 'no rippable blockers found' were boxed by PRE-EXISTING copper
            # this run may not touch, and the router itself printed the
            # --rip-existing-nets retry it wanted. Take that advice in-run:
            # grant the reconciliation rip authority over exactly the
            # frontier-attributed blocker names recorded in the failed nets'
            # histories (capped; rip authority is permission, not compulsion
            # -- the rip-up ladder only fires where a route is actually
            # blocked, and ripped pre-existing nets go through the standard
            # reroute-or-restore custody). Existing patterns are kept.
            _rec_ids = {nid for nid, net in pcb_data.nets.items()
                        if net.name in set(_rec_names)}
            # #651 kill switch: on a nearly-complete board the escalation's
            # hinted blockers are THIS RUN's successes (the RAM-bus
            # massacre: 3 failures in, 13 zero-copper ships out).
            # KICAD_RECONCILE_RIP_ESCALATION=0 disables the self-grant.
            _esc_on = os.environ.get('KICAD_RECONCILE_RIP_ESCALATION',
                                     '1') != '0'
            _hinted = []
            for _nid in _rec_ids:
                for _ev in (state.net_history.get(_nid) or []):
                    if _ev.get('event') == 'preexisting_blockers':
                        for _bn in (_ev.get('details') or {}).get('blockers') or []:
                            if _bn not in _hinted:
                                _hinted.append(_bn)
            _RIP_ESCALATION_CAP = 12
            # Auto-granted rip authority must respect the caller's own net
            # filter: a net excluded by pattern ('!GND' while planes route
            # in a later step) is excluded BY PLAN, and ripping its stubs
            # here reroutes the whole net as track copper in a step that was
            # told not to touch it (ottercast: 52 dogbone stubs became a
            # 757-segment GND web). Explicit --rip-existing-nets from the
            # operator is honored as given; only the escalation filters.
            def _plan_kept103():
                # A net this run's plan routed is no rip candidate of a lap
                # (plan_together.KEPT, dropped from existing_rippable): a
                # grant naming it is never used, so no message claims it.
                return (sys.modules['plan_together'].KEPT
                        if 'plan_together' in sys.modules else set())

            def _filter_rip_hints103(_names):
                # GUARD-based, not scope-based (2026-08-06): the old filter
                # dropped every blocker outside --nets, which killed legit
                # authority over ordinary SIGNAL blockers (ecp5 /PF37-: a
                # fresh run on the final board closes it via candidacy, but
                # the sub-run -- candidacy off, hints scope-filtered --
                # could not). The ottercast hazard is specifically nets the
                # caller NEGATED ('!GND' stubs -> 757-seg web) and
                # plane/zone-backed nets; keep excluding those, plus a size
                # cap so the sub-run's first-class reroute of the ripped
                # blocker is near-certain. Protected/locked names are
                # dropped later by the sub-run's own filter_rippable_names.
                # (Shared by the initial #103 escalation and the #572
                # lap-authority harvest below.)
                # #1757: the nets this step's --nets NEGATES are read from
                # the run's hands-off set (#1621, stashed from the RAW
                # patterns -- `net_names` is already expanded, so a '!'
                # read off it found nothing and the excluded net was
                # ripped here). An operator --rip-existing-nets naming it
                # still rides _rk's own list, unfiltered.
                from protected_nets import hands_off_names as _ho103
                _off103 = _ho103(pcb_data)
                _names = [n for n in (_names or []) if n not in _off103]
                if not (_names and net_names):
                    return list(_names or [])
                # PROTECTED names are dropped here UNCONDITIONALLY: the
                # #521 override door ("an exact name overrides") exists for
                # DELIBERATE operator naming, and #103 hints are machine-
                # generated exact names -- without this check a hinted
                # protected blocker (ecp5: /HR_CK_N, a protected pair leg
                # AND a historical blocker in the same window) would ride
                # the override door. Locked copper already has no override
                # anywhere.
                from protected_nets import protection_map as _pm103
                _prot103 = _pm103(pcb_data, input_file)
                _zone_ids103 = {z.net_id
                                for z in (getattr(pcb_data, 'zones', None)
                                          or [])}
                _scope103 = set(net_names)
                _keep103 = []
                for _bn in _names:
                    if _bn in _prot103:
                        continue                       # protected: NEVER
                    if _bn in _scope103:
                        _keep103.append(_bn)          # in scope: as before
                        continue
                    _bid = next((i for i, nn in pcb_data.nets.items()
                                 if nn.name == _bn), None)
                    if _bid is None or _bid in _zone_ids103:
                        continue                       # plane/zone-backed
                    _bsegs = sum(1 for s in pcb_data.segments
                                 if s.net_id == _bid)
                    _bvias = sum(1 for v in pcb_data.vias
                                 if v.net_id == _bid)
                    if _bsegs > 30 or _bvias > 6:
                        continue                       # reroute not certain
                    _keep103.append(_bn)
                return _keep103

            _hinted = _filter_rip_hints103(_hinted)

            def _harvest_lap_authority572():
                """#572 lap authority: forced-link failures INSIDE the
                sub-run hint pre-existing blockers the outer history can
                never name (custody plane nets never enter the outer SE
                loop, so the #103 escalation above has no hint source for
                them -- measured on eis/ddr5: the exact link fails against
                a pre-existing signal wall with the authority hint printed,
                and dies unheard). The sub-run exports those hints via the
                in-process channel; guard-filter them identically and grant
                --rip-existing-nets for ONE more lap. Returns True when new
                authority was granted (the lap loop re-laps on it).

                Also prunes links of LANDED nets from the next lap's
                oracle_links: a welded net must neither re-bypass the
                model-credit skip nor re-route (duplicate) its strap."""
                _landed = set(getattr(batch_route, '_forced_link_landed',
                                      None) or [])
                if _landed and _rk.get('oracle_links'):
                    _kept572 = [l for l in _rk['oracle_links']
                                if l and l[0] not in _landed]
                    if len(_kept572) != len(_rk['oracle_links']):
                        _rk['oracle_links'] = _kept572
                _flh = dict(getattr(batch_route, '_forced_link_hints',
                                    None) or {})
                # #651's kill switch has to cover THIS self-grant too (audit
                # finding): KICAD_RECONCILE_RIP_ESCALATION=0 was honoured for
                # the #103 hint list but not here, so a run with the
                # escalation "disabled" could still grant itself rip
                # authority for one more lap. Given what motivated the
                # switch -- the RAM-bus massacre, 3 failures in and 13
                # zero-copper ships out -- a half-open kill switch is worse
                # than none, because it reads as off.
                if not _esc_on:
                    return False
                if not _flh or '*' in (_rk.get('rip_existing_nets') or []):
                    return False
                _have = set(_rk.get('rip_existing_nets') or [])
                _fresh = [n for names in _flh.values() for n in names
                          if n not in _have]
                _fresh = _filter_rip_hints103(
                    list(dict.fromkeys(_fresh)))[:_RIP_ESCALATION_CAP]
                if not _fresh:
                    return False
                _rk['rip_existing_nets'] = list(dict.fromkeys(
                    list(_have) + _fresh))
                from finer_grid_rung import authority_words as _aw572
                print(f"  Reconciliation lap authority (#572): forced-link "
                      f"blockers{_aw572(_fresh, _plan_kept103())} -- one "
                      f"more lap")
                return True

            if not _esc_on and _hinted:
                print(f"  Reconciliation rip-escalation DISABLED "
                      f"(KICAD_RECONCILE_RIP_ESCALATION=0): dropping "
                      f"{len(_hinted)} hinted blocker(s)")
                _hinted = []
            if _hinted and '*' not in (rip_existing_nets or []):
                _hinted = _hinted[:_RIP_ESCALATION_CAP]
                _rk['rip_existing_nets'] = list(dict.fromkeys(
                    (rip_existing_nets or []) + _hinted))
                print(f"  Reconciliation rip authority (#103): "
                      f"--rip-existing-nets over hinted blockers "
                      f"{', '.join(_hinted)}")
            # #513 item 5: the reconciliation re-routes each incomplete net at
            # the forwarded kwargs' width resolution -- which silently dropped
            # a ripped power net's 1.5mm width to the 0.25 default when this
            # invocation carried no --power-nets (nascom VCC). Preserve each
            # reconciled net's ORIGINAL dominant width (from the pre-routing
            # input snapshot) via the power-width channel; an explicit
            # --power-nets entry for the net still wins.
            from routing_common import dominant_net_widths as _dnw5
            _orig_w5 = _dnw5(_s for _lst in _orig_seg_by_net.values()
                             for _s in _lst)

            def _preserve_widths5(_ids):
                _pn5 = list(_rk.get('power_nets') or [])
                _pw5 = list(_rk.get('power_nets_widths') or [])
                if len(_pn5) != len(_pw5):
                    return
                from net_queries import identify_power_nets as _ipn5, literal_net_pattern as _lit5
                # (the nets the caller's --power-nets give a width, as the
                # width channel itself reads them -- identify_power_nets)
                _explicit5 = _ipn5(pcb_data, _pn5, _pw5) if _pn5 else {}
                _tw5 = _rk.get('track_width') or config.track_width
                for _nid5 in sorted(_ids):
                    _w5 = _orig_w5.get(_nid5, 0.0)
                    _nm5 = (pcb_data.nets[_nid5].name
                            if _nid5 in pcb_data.nets else None)
                    if not _nm5 or _w5 <= (_tw5 or 0.0) + 1e-6:
                        continue
                    if _nid5 in _explicit5 or _nm5 in (_rk['impedance_widths'] or ()):
                        continue  # explicit power width wins; so do its ohms
                    _pn5.append(_lit5(_nm5))
                    _pw5.append(_w5)
                    print(f"  Preserving routed width {_w5}mm for reconciled "
                          f"net {_nm5} (original copper was wider than this "
                          f"run's {_tw5}mm default)")
                if _pn5:
                    _rk['power_nets'] = _pn5
                    _rk['power_nets_widths'] = _pw5
            _preserve_widths5(_rec_ids)

            def _enrol_lap_victims1554():
                """#1554: a lap rips pre-existing nets with full authority,
                and a victim it leaves open has no later pass to retry it --
                the lap IS the reconciliation its outcome line promises. Enrol
                the lap's open victims as targets of the next lap, which
                routes them with the same authority on the updated board.
                Returns True when a victim was enrolled (worth one more
                lap); the lap cap still bounds the loop."""
                _new = [n for n in (getattr(batch_route, '_victims_left_open',
                                            None) or [])
                        if n not in _rec_names]
                if not _new:
                    return False
                _rec_names.extend(_new)
                print(f"  Reconciliation lap left {len(_new)} rip victim(s) "
                      f"open ({', '.join(_new)}) -- enrolling them for one "
                      f"more lap (#1554)")
                _preserve_widths5({nid for nid, net in pcb_data.nets.items()
                                   if net.name in set(_new)})
                return True

            # #1763 finer-grid rung: after the ordinary laps, the targets
            # still open on the static box-in verdict get ONE more lap at
            # half the run's grid, with rip authority over the blockers the
            # last lap named for them (guard-filtered like #103), under a
            # whole-board cell budget. One SHARED state for both legs below,
            # so the CLI and the GUI run the same rung.
            import finer_grid_rung as _fgr1763
            _rung1763 = {'active': False, 'laps': 0,
                         'grid': _rk.get('grid_step', config.grid_step)}
            _lap_names = _rec_names
            _outer_boxed1763 = set()
            for _nid in _rec_ids:
                for _ev in (state.net_history.get(_nid) or []):
                    if (_ev.get('event') == 'boxed_in_static'
                            and (_ev.get('details') or {}).get('verdict')
                            == 'boxed_in_static'):
                        _outer_boxed1763.add(pcb_data.nets[_nid].name)

            def _start_rung1763():
                """Arm the rung for one more lap. Returns the names it
                routes, or False when it does not run."""
                if _rung1763['active']:
                    return False
                _tlo = dict(getattr(batch_route, '_targets_left_open',
                                    None) or {})
                _names, _fine, _cells, _why = _fgr1763.plan(
                    _tlo, _outer_boxed1763, _rung1763['grid'],
                    getattr(pcb_data.board_info, 'board_bounds', None),
                    len(config.layers or []) or 2)
                if _why:
                    print(f"  Finer-grid rung (#1763) skipped: {_why}")
                if not _names:
                    return False
                _blk = _fgr1763.rung_blockers(_tlo, _names)
                if _blk and _esc_on and '*' not in (
                        _rk.get('rip_existing_nets') or []):
                    _have = list(_rk.get('rip_existing_nets') or [])
                    _fresh = [b for b in _filter_rip_hints103(_blk)
                              if b not in _have][:_RIP_ESCALATION_CAP]
                    if _fresh:
                        _rk['rip_existing_nets'] = list(dict.fromkeys(
                            _have + _fresh))
                else:
                    _fresh = []
                _rk['grid_step'] = _fine
                _rung1763['active'] = True
                print(f"  Finer-grid rung (#1763): {len(_names)} net(s) still "
                      f"boxed in at grid {_rung1763['grid']:g} -- one more "
                      f"lap at grid {_fine:g} ({_cells / 1e6:.1f}M cells)"
                      + _fgr1763.authority_words(_fresh, _plan_kept103())
                      + f": {', '.join(_names)}")
                return _names

            def _next_lap1763(_lrok, _lrfail, _lap):
                """The lap loop's continue decision. Returns the names the
                next lap routes, or None to stop."""
                _granted = bool(_lrfail) and _harvest_lap_authority572()
                if _rung1763['active']:
                    # The rung's own follow-on: one more half-grid lap when
                    # its rips left victims open (#1554 rule) or a fresh
                    # forced-link authority opened (#572 rule).
                    _rung1763['laps'] += 1
                    if _rung1763['laps'] >= 2:
                        return None
                    _vic = _enrol_lap_victims1554()
                    if not (_vic or (_lrfail and _granted)):
                        return None
                    _tlo = dict(getattr(batch_route, '_targets_left_open',
                                        None) or {})
                    return list(dict.fromkeys(list(_tlo) + list(
                        getattr(batch_route, '_victims_left_open', None)
                        or [])))
                _vic = _lap < 2 and _enrol_lap_victims1554()
                _more = bool((_lrfail and (_lrok or _granted)) or _vic)
                if _more:
                    print(f"  Reconciliation progress-loop: lap "
                          f"{_lap + 1} recovered {_lrok} with "
                          f"{_lrfail} still failed -- one more lap on "
                          f"the updated board")
                if _more and _lap < 2:
                    return _rec_names
                _rn = _start_rung1763() if _lrfail else False
                return _rn or None

            def _keep_lap():
                """Keep the board as it stands (reconcile_laps.LapBoard),
                with what this run says of it: the nets recovered by then, the
                forced links landed and still pending, and how many summaries
                were printed."""
                from reconcile_laps import LapBoard
                # #1374: a landed link is not a verdict -- the net keeps its
                # exact-fill re-grade (a net with several links lands one and
                # ships the rest split).
                _was = _laps[-1].about['landed'] if _laps else set()
                _landed = _was | (set(getattr(
                    batch_route, '_forced_link_landed', None) or [])
                    if _laps else set())
                _laps.append(LapBoard(
                    pcb_data, output_file,
                    results_data if return_results else None,
                    _gui_write_model, before=_laps[-1] if _laps else None,
                    recovered=_rok, landed=_landed,
                    pending=[l for l in (_rk.get('oracle_links') or [])
                             if l and l[0] not in _landed],
                    cut_links=[], summaries=len(_SUMMARY_SINK)))

            _rok = 0
            _keep_lap()
            if return_results:
                # Bounded PROGRESS-LOOP -- GUI leg (2026-08-06): SAME laps
                # as the CLI branch below, entirely in-memory (no temp
                # board files): each lap re-snaps pcb_data to the nm grid
                # (the eth_tap parity fix) so a lap sees the bit-identical
                # board the CLI lap re-parses, then merges its own _rdata
                # through the standard channels. Identical loop condition
                # and cap => identical copper on both fronts.
                _rfail = 0
                _rt = 0.0
                for _lap10 in range(5):
                    # GUI-parity reconciliation (gap-closure): re-invoke against
                    # the SAME in-memory board (the copper this run just
                    # committed lives in pcb_data, not in any file) and merge
                    # the sub-run's results into ours. An inner strip that
                    # targets copper THIS run emitted must instead drop it from
                    # our write-lists (the GUI applier REMOVES FIRST and adds
                    # after -- swig_gui runs the remove channels before the add
                    # loop -- so a strip of a not-yet-added segment would no-op
                    # against the live board and the deleted copper would ship).
                    #
                    # SNAP FIRST. The CLI branch below reconciles against the
                    # WRITTEN file, whose coordinates are 100% on KiCad's integer-nm
                    # grid because the writer quantises on the way out. The router
                    # works in float mm, so this in-memory board is NOT: ~20% of its
                    # coordinates sit up to 0.49 nm off-grid (eth_tap step 11:
                    # 2813/13692). Reconciling against an un-snapped board means the
                    # two fronts retry against DIFFERENT boards, so `return_results`
                    # -- which should only decide whether results are RETURNED --
                    # changed what got ROUTED: 3423 (CLI) vs 3428 (GUI) segments on
                    # identical input and identical kwargs. Snapping here makes this
                    # board bit-identical to the file the CLI would have re-parsed.
                    # Geometrically a no-op (max deviation 0.4878 nm < the 0.5 nm
                    # rounding threshold, so every value lands on the same integer
                    # nm the writer emits).
                    from kicad_parser import snap_pcb_data_to_iu_grid
                    _snapped = snap_pcb_data_to_iu_grid(pcb_data)
                    if _snapped:
                        print(f"  Reconciliation: snapped {_snapped} in-memory "
                              f"coordinate(s) onto the nm grid (CLI-file parity).")
                    _rk.update(return_results=True, pcb_data=pcb_data)
                    _lrok, _lrfail, _lrt, _rdata = batch_route(
                        input_file, "", _lap_names, **_rk)
                    _rok += _lrok
                    _rfail = _lrfail
                    _rt += _lrt
                    results_data.setdefault('results', []).extend(
                        _rdata.get('results', []))
                    # #484 H2: pad_swaps / single_ended_target_swap_info were
                    # silently dropped -- a target/polarity swap performed by the
                    # reconciliation sub-run then never reached the GUI applier,
                    # and the reconciled net's stub pointed at the OLD net.
                    for _key in ('all_swap_vias', 'all_swap_segments',
                                 'all_segment_modifications', 'pad_swaps',
                                 'single_ended_target_swap_info',
                                 'exclusion_zone_lines', 'boundary_debug_labels'):
                        if _rdata.get(_key):
                            results_data.setdefault(_key, []).extend(_rdata[_key])
                    # (after both, so that what the lap laid and took off itself goes too; #484 H2: vias as segments)
                    _given_s, _given_v = _withdraw_own_copper(
                        results_data, _rdata.get('segments_to_remove') or [],
                        _rdata.get('vias_to_remove') or [])
                    results_data.setdefault('segments_to_remove', []).extend(_given_s)
                    if _given_v:
                        results_data.setdefault('vias_to_remove', []).extend(_given_v)
                    # SNAP AGAIN. The sub-run above routed in float mm too, so the
                    # copper it just merged is back off-grid (8 coordinates on
                    # eth_tap step 11) even though we snapped before invoking it.
                    # The CLI's equivalent copper goes through the writer and lands
                    # grid-exact, so without this the fork reopens on exactly the
                    # nets the reconcile pass touched. Snap pcb_data AND the
                    # results the GUI applier will read -- they are usually the
                    # same Segment objects, but not contractually.
                    snap_pcb_data_to_iu_grid(pcb_data)
                    for _r in results_data.get('results', []):
                        _rsnap = type('_P', (), {})()
                        _rsnap.segments = _r.get('new_segments') or []
                        _rsnap.vias = _r.get('new_vias') or []
                        snap_pcb_data_to_iu_grid(_rsnap)
                    # #666 sequence point 3: the cap moves this lap's sub-run
                    # queued on the shared board. The CLI's lap is a file-mode
                    # sub-run that applies its own at its write, before the
                    # next lap re-parses; here the next lap routes on this
                    # model, so apply them now.
                    _cap_moves_in_run666('reconciliation lap')
                    _keep_lap()
                    # #572 lap authority, #1554 lap victims and the #1763
                    # finer-grid rung: the same decision as the CLI leg.
                    _lap_names = _next_lap1763(_lrok, _lrfail, _lap10)
                    if not _lap_names:
                        break
                # The pair-unit lap (CLI leg below) works on a board file; the
                # GUI leg routes on the shared in-memory model and skips it.
                if _rfail and os.environ.get('KICAD_PAIR_UNIT_LAP', '1') != '0':
                    import pair_exchange as _px1
                    _gx = _px1.find_exchanges(
                        getattr(batch_route, '_targets_left_open', None) or {},
                        [n.name for n in pcb_data.nets.values()])
                    if _gx:
                        print(f"  Pair-unit lap: {_gx[0][0]}/{_gx[0][1]} "
                              f"exchange left open -- skipped in the GUI leg "
                              f"(file-mode only)")
            else:
                _rk.update(return_results=False)
                # Bounded PROGRESS-LOOP (2026-08-06, Andy's step7-vs-step8
                # observation): each retry reshuffles the board enough that
                # the NEXT attempt can win -- the recorded chains' manual
                # retry steps were lap 2 by hand. Re-lap the SAME sub-run
                # while the previous lap recovered something and targets
                # remain failed (cap 3 laps). Cheap by construction: the
                # sub-run re-parses the updated board and already-closed
                # targets short-circuit as 'Already fully connected'. A lap
                # that leaves the board worse does not end them: the best
                # board goes on (hand_on_best, below).
                _rfail, _rt = 0, 0.0
                for _lap10 in range(5):
                    _lrok, _lrfail, _lrt = batch_route(
                        output_file, output_file, _lap_names, **_rk)
                    _rok += _lrok
                    _rfail = _lrfail
                    _rt += _lrt
                    _keep_lap()
                    # #572: fresh forced-link blocker hints justify a lap
                    # even without recoveries -- lap N failed against a
                    # named pre-existing wall this authority now opens.
                    # #1554: a victim the lap ripped and left open is
                    # retried by the next lap, before the board ships.
                    # #1763: the finer-grid rung follows the ordinary laps.
                    _lap_names = _next_lap1763(_lrok, _lrfail, _lap10)
                    if not _lap_names:
                        break
                # Pair-unit lap (pair_exchange.py): the laps left one leg of
                # a pair open against its partner -- route the pair as a
                # unit on a cleared row, kept only when it closes cleanly.
                if _rfail:
                    _rk['grid_step'] = _rung1763['grid']
                    _pok = _pair_unit_lap(output_file, _rk,
                                          _filter_rip_hints103)
                    if _pok:
                        _rok += _pok
                        _rfail = max(0, _rfail - _pok)
                        _keep_lap()
            _rk['grid_step'] = _rung1763['grid']
            print("Note: the JSON_SUMMARY above covers only the "
                  "reconciliation subset (it carries scope="
                  "\"reconciliation-subset\"). The run's tally is the final "
                  "re-grade of the shipped board (JSON_REGRADE, folded into "
                  "JSON_SUMMARY_MIN and --json-out). Never scrape the LAST "
                  "JSON_SUMMARY of a route log.")
        except (Exception, SystemExit) as _e:
            _RECONCILE_RAISED[0] = True
            print(f"{RED}  final reconciliation pass failed: {_e}{RESET}")

    _gate_ok = (env_knobs.IMPROVEMENT_GATE and not _ckpt_stop and quick < 2
                and final_reconcile
                and any(_orig_seg_by_net.values())
                and (return_results
                     or (output_file and input_file
                         and os.path.isfile(output_file)
                         and os.path.isfile(input_file)
                         and os.path.abspath(output_file)
                         != os.path.abspath(input_file))))
    _gate_input = []

    def _gate_before():
        """The input board and its connectivity map, the improvement gate's
        "before", read once: a CopperView of the input copper on the GUI, the
        input file on the CLI."""
        if not _gate_input:
            from improvement_gate import net_connectivity_map
            from plane_fill_model import CopperView
            if return_results:
                # Each state is read through its OWN CopperView: a zone's
                # fill model is cached on the board it is built for, from
                # the copper that board carries, so grading both states on
                # pcb_data gave the "before" grade the shipped fill too, and
                # a pour this run cut read cut on the input as well. The CLI
                # gate parses two files and never had that problem.
                _b = CopperView(pcb_data, *(_orig_copper_values or (
                    [s for _l in _orig_seg_by_net.values() for s in _l],
                    [v for _l in _orig_via_by_net.values() for v in _l])))
            else:
                _b = parse_kicad_pcb(input_file)
            if any(_off_pads):
                # The copper this run took off other nets' pads joined
                # nothing it may keep: read whole through a short, a net that
                # found no other way counted as lost here, the run was
                # refused and the short came back. Open is what it was.
                from improvement_gate import also_on
                _shorts = also_on(_b, list(_b.segments) + list(_b.vias),
                                  pcb_data, _off_pads[0] + _off_pads[1])
                _b.segments = [s for s in _b.segments if id(s) not in _shorts]
                _b.vias = [v for v in _b.vias if id(v) not in _shorts]
            _gate_input.extend((_b, net_connectivity_map(_b)))
        return _gate_input

    # The board the reconciliation hands on (reconcile_laps): a lap may leave
    # more open than it closed, so the best of the board before the laps and
    # the boards after each goes on, with the run's records as they stood
    # then. The laps lay and rip copper WITH RIP AUTHORITY after the plane
    # finalize's oracle verified the pours, so a board is taken only after
    # _verified_pour_reaudit has welded what its laps cut -- and one whose cut
    # pour the weld cannot mend only if the laps connected more than they cut.
    # Before every pass that reads the board the run ships.
    _cut_links = []
    if _laps:
        _verified9 = (sorted(_zone_complete9) if _reaudit9 is not None else [])
        _cust9 = {}
        for _lk in (_custody_links9 or ()):
            if _lk:
                _cust9[_lk[0]] = _cust9.get(_lk[0], 0) + 1

        def _audit_lap(_lap):
            return _verified_pour_reaudit(
                _laps[0], _lap, _verified9,
                {_n: _k for _n, _k in _cust9.items() if _n in _reaudit9[0]},
                pcb_data, output_file,
                results_data if return_results else None, _reaudit9, config,
                input_file, cancel_check,
                stage=lambda: _stage_change_set666('Pour re-audit (GUI)'),
                drop=_drop_staged666,
                merge=lambda _o, _rd: _merge_staged_oracle_copper(
                    _o, _rd, pcb_data, all_swap_segments, all_swap_vias,
                    '(pour re-audit)', 'Pour re-audit (GUI)'),
                oracle_nets=_oracle_nets984)

        def _exact_lap(_names):
            _f, _tmps = (_stage_change_set666('Reconciliation laps (GUI)')
                         if return_results else (output_file, []))
            try:
                return (_exact_pour_states(parse_kicad_pcb(_f), _f, _names,
                                           project_from=input_file)
                        if _f else None) or {}
            finally:
                _drop_staged666(_tmps)

        def _gate_takes(_grades):
            from improvement_gate import compare_connectivity, gate_verdict
            if not _gate_ok:
                return True
            _in, _in_map = _gate_before()
            return gate_verdict(compare_connectivity(
                {_in.nets[_i].name: _g for _i, _g in _in_map.items()},
                _grades, str, zone_net_ids=_laps[-1].pours)) == 'accept'

        _lap, _vp_rec, _lap_keys = _laps[-1], None, []
        if progress_callback:
            progress_callback(0, 0, "Final reconcile: which of the boards to keep...")
        try:
            from reconcile_laps import hand_on_best
            _lap, _vp_rec, _lap_keys = hand_on_best(
                _laps, _verified9,
                set(_cust9) | {_l[0] for _l in _oracle_open_links},
                _audit_lap, _exact_lap, _gate_takes,
                on_table=not _RECONCILE_RAISED[0])
        except Exception as _lbe:                               # noqa: BLE001
            _lap = _laps[-1]
            _lap.restore()
            print(f"  (reconciliation laps not compared: "
                  f"{type(_lbe).__name__}: {_lbe}); the last one's board goes "
                  f"on")
        finally:
            for _b in _laps:
                _b.drop()
        if _lap_keys:
            _at = _laps.index(_lap)
            print("  Reconciliation boards (open nets, joins missing, vias, "
                  "track mm): " + "; ".join(
                      f"{'before' if _i == 0 else f'lap {_i}'} " + (
                          f"{_k[0]}, {_k[1]}, {_k[3]}, {_k[4]:g}" if _k else
                          "not graded, at best no better")
                      for _i, _k in enumerate(_lap_keys)))
            print(f"  Reconciliation hands on the board "
                  + (f"of lap {_at}" if _at else "from before its laps")
                  + (" (the last)" if _lap is _laps[-1] else ""))
        # The laps whose board was put back printed summaries of copper that
        # does not ship (route_summary.put_back).
        from route_summary import put_back
        put_back(_lap.about['summaries'])
        if _lap.about['recovered']:
            successful += _lap.about['recovered']
            failed = max(0, failed - _lap.about['recovered'])
        # #1339: the forced links no lap landed -- the nets whose exact-fill
        # verdict is still OPEN, which the end-of-run re-grade must not credit
        _pending_links1339 = _lap.about['pending']
        _landed_nets1339 = sorted(_lap.about['landed'])
        _cut_links = _lap.about['cut_links']
        if _vp_rec is not None:
            summary['pour_reaudit'] = _vp_rec
            if return_results:
                results_data['pour_reaudit'] = _vp_rec
        _fin_sigs['before_reaudit'] = _lap.signature
    else:
        _fin_snapshot('before_reaudit')

    # #589 post-reconciliation oracle RE-AUDIT (KICAD_FINALIZE_REAUDIT=1,
    # experiment): the finalize's oracle leg audits BEFORE the final
    # reconciliation lays its forced-link/rescue copper WITH RIP AUTHORITY,
    # so rip-restore damage to plane nets lands after the audit stopped
    # looking (measured on orangecrab: GND had 3 links at audit time and 7
    # at ship -- the P-rail tap retries ripped GND mid-finalize and the
    # restores were incomplete). One bounded extra oracle pass over the
    # SAME nets on the final written board welds exactly that damage; on a
    # healthy board it costs one refill and exits at round 0.
    # #678 PROMISE DEFENCE, ship half. The reconciliation above rips and
    # reroutes WITH RIP AUTHORITY after the finalize's oracle verified the
    # pours, and the general re-audit below is opt-in -- so a promised ball
    # the reconcile carves off would ship silently. Audit every promise on
    # the FINAL board (exact fill in CLI file mode; the raster model on the
    # GUI's live board, disclosed as such), and when one is still detached
    # run a promise-SCOPED oracle weld pass over just those nets (CLI: the
    # weld needs a file), then audit again so the summary says what shipped.
    if (_prom678 and _ship_scope678 and not skip_routing
            and (output_file or return_results)):
        try:
            from pour_promise import (audit_pour_promises as _apo678b,
                                      format_audit as _fa678b,
                                      summary_entry as _se678b)
            _file678 = output_file if (output_file
                                       and not return_results) else None
            _pd678b = pcb_data
            if _file678:
                from kicad_parser import parse_kicad_pcb as _pk678b
                _pd678b = _pk678b(_file678)
            _scope678 = set(_ship_scope678)
            _aud678b = _apo678b(_pd678b, _prom678, board_file=_file678,
                                project_from=input_file,
                                zone_net_names=_scope678)
            print("  " + _fa678b(_aud678b, 'ship'))
            _rewelded678 = 0
            # The weld needs a file AND the oracle config the finalize
            # built (CLI file mode); the GUI gets the audit and disclosure.
            if (_aud678b['detached'] and _file678 and _reaudit9 is not None
                    and env_knobs.POUR_PROMISE_WELD):
                from kicad_oracle import oracle_reconnect as _orc678
                _nets678 = sorted({d['net'] for d in _aud678b['detached']})
                print(f"  Pour-served balls (#678): "
                      f"{len(_aud678b['detached'])} still detached at ship "
                      f"-- promise-scoped oracle weld on "
                      f"{', '.join(_nets678)}")
                _oracle_nets984.update(_nets678)
                _orc678(_file678, _nets678, _reaudit9[1],
                        track_via_clearance=defaults.PLANE_TRACK_VIA_CLEARANCE,
                        hole_to_hole_clearance=config.hole_to_hole_clearance,
                        cancel_check=cancel_check,
                        project_from=input_file,
                        net_clearances_by_name=_reaudit9[2],
                        net_widths_by_name=_reaudit9[3])
                _pd678b = _pk678b(_file678)
                _aud678c = _apo678b(_pd678b, _prom678, board_file=_file678,
                                    project_from=input_file,
                                    zone_net_names=_scope678)
                _rewelded678 = (len(_aud678b['detached'])
                                - len(_aud678c['detached']))
                print("  " + _fa678b(_aud678c, 'ship, after weld'))
                _aud678b = _aud678c
            if _aud678b['detached'] and not env_knobs.POUR_PROMISE_WELD:
                print(f"  Pour-served balls (#678): "
                      f"{len(_aud678b['detached'])} still detached at ship "
                      f"-- NOT welded (set KICAD_POUR_PROMISE_WELD=1 to "
                      f"defend them)")
            _ship678 = _se678b(_aud678b)
            _ship678['rewelded'] = _rewelded678
            _ship678['weld'] = ('on' if env_knobs.POUR_PROMISE_WELD else 'off')
            summary.setdefault('pour_served', {})['ship'] = _ship678
            try:   # GUI front reads results_data, not the summary
                results_data['pour_served'] = summary['pour_served']
            except (NameError, UnboundLocalError):
                pass
        except (Exception, SystemExit) as _pe678b:
            print(f"  (pour-served ball ship audit skipped: {_pe678b})")

    if (_reaudit9 is not None and output_file and not return_results
            and not skip_routing
            and os.environ.get('KICAD_FINALIZE_REAUDIT', '0') == '1'):
        try:
            from kicad_oracle import oracle_reconnect as _orc_fn10
            # #659: widen the re-audit scope from zone nets to EVERY net
            # KiCad reports unconnected within this run's scope -- signal
            # micro-gap opens (the IO_SDA class: model-credited, KiCad-
            # rejected) previously had no in-run owner. Full-airwire links
            # on failed nets will fail the weld honestly (bounded rounds);
            # the sub-mm gap class is exactly what the weld router closes.
            _scope10 = set(_reaudit9[0])
            try:
                from kicad_oracle import find_kicad_cli as _fkc10, \
                    kicad_unconnected as _ku10
                _cli10 = _fkc10()
                _links10 = _ku10(output_file, _cli10) if _cli10 else None
                if _links10:
                    _run_names10 = {n for n, _i in net_ids}
                    _extra10 = sorted({lk[0] for lk in _links10}
                                      & _run_names10 - _scope10)
                    if _extra10:
                        print(f"  re-audit scope +{len(_extra10)} "
                              f"KiCad-flagged signal net(s) (#659): "
                              f"{', '.join(_extra10[:12])}"
                              + ("..." if len(_extra10) > 12 else ""))
                        _scope10 |= set(_extra10)
            except Exception as _se10:
                print(f"  (#659 scope widen failed: {_se10})")
            print("\nPost-reconciliation oracle re-audit (#589/#659): "
                  "re-checking flagged nets on the final board...")
            _orc10 = _orc_fn10(
                output_file, sorted(_scope10), _reaudit9[1],
                track_via_clearance=defaults.PLANE_TRACK_VIA_CLEARANCE,
                hole_to_hole_clearance=config.hole_to_hole_clearance,
                project_from=input_file,
                net_clearances_by_name=_reaudit9[2],
                net_widths_by_name=_reaudit9[3])
            if _orc10.get('links_routed'):
                _oracle_nets984.update(_scope10)
            try:
                results_data['post_reconcile_oracle'] = _orc10
            except (NameError, UnboundLocalError):
                pass  # results_data only exists on the GUI path
        except (Exception, SystemExit) as _e10:
            print(f"  post-reconciliation re-audit failed: {_e10}")

    # The nets no pass could join, on the board the laps hand on: after the
    # last pass that rips a route, before the ones that clean the board.
    _scope_names9 = {pcb_data.nets[_n].name for _n in sweep_scope_ids
                     if _n in pcb_data.nets}
    _open9 = sorted(_scope_names9.intersection(_lap.open_nets)) if _laps else []
    if _open9:
        upto(progress_callback, 0.99)

        def _given9():
            _b, _m = _gate_before()
            _o = {_b.nets[_i].name for _i, _g in _m.items() if not _g[0]} & _scope_names9
            return parse_kicad_pcb(env_knobs.LAID_SINCE) if env_knobs.LAID_SINCE else _b, _o

        try:
            _asked9 = _ask_open_nets(
                _open9, _given9, pcb_data, output_file,
                results_data if return_results else None, config, input_file,
                lambda: _stage_change_set666('Open nets (GUI)'),
                _drop_staged666,
                lambda _o, _rd: _merge_staged_oracle_copper(
                    _o, _rd, pcb_data, all_swap_segments, all_swap_vias,
                    '(open nets)', 'Open nets (GUI)'))
        except Exception as _oe9:                               # noqa: BLE001
            _asked9 = None
            print(f"  (open nets not asked again: "
                  f"{type(_oe9).__name__}: {_oe9})")
        if _asked9:
            summary['open_nets_asked'] = {
                _k: _asked9[_k] for _k in ('repaired', 'whole', 'asked', 'time')}
            if return_results:
                results_data['open_nets_asked'] = summary['open_nets_asked']
            # whole by KiCad: no link of theirs is pending any more
            _whole9 = set(_asked9['whole'])
            _landed_nets1339 = sorted({*_landed_nets1339, *_whole9})
            _pending_links1339 = [_l for _l in (_pending_links1339 or ())
                                  if _l[0] not in _whole9]
            _cut_links = [_l for _l in _cut_links if _l[0] not in _whole9]

    # #984: the oracle legs lay copper after the run's only whole-scope
    # cleanup (and on the finalize's complete-zones path, after its cleanup
    # leg is skipped), so their soft joints were never bridged. Bridge them
    # here, after the last pass that lays copper and before the strict
    # collapse reads the board. Nothing to do when no oracle laid copper.
    # #666: a CLI reconciliation lap's cap-move re-weld is a nested run with
    # no bridge of its own; its nets come in through batch_route's sink.
    if final_reconcile:
        _oracle_nets984 |= set(getattr(batch_route, '_cap_reweld_nets666',
                                       None) or ())
    if (final_reconcile and not skip_routing and not _ckpt_stop
            and _oracle_nets984 and not env_knobs.NO_SOFT_JOINT_BRIDGE):
        _late_soft_joint_bridge984(
            pcb_data, output_file, return_results,
            locals().get('results_data'), _gui_write_model,
            _oracle_nets984, config)

    _fin_snapshot('at_end')

    # #1063: the strict collapse, ONCE, after every pass that lays copper (the
    # finalize, the oracle legs, the reconciliation laps, the #678 weld) and
    # before the sweep, the #962 via stamp and the #1069 re-grade, so all of
    # them read the collapsed board. Outermost run only, both fronts.
    _finished1525 = set()
    _rail_widths = _clean_angles = _last_look = None
    _branch_memo = {}
    upto(progress_callback, 0.995)

    def _finishing(what):
        if progress_callback:
            progress_callback(0, 0, f"Finishing: {what}...")
    if final_reconcile and not skip_routing and not _ckpt_stop and quick < 2:
        _look = _who_takes_the_last_look(smoothing, config, defer_audits, return_results, input_file)
        _finishing("tracks another way of the net has made superfluous")
        # #1217: split the tracks KiCad-dangling joints land on FIRST, so the
        # collapse grades each piece: a host's stretch past its joint can be
        # superseded copper that no whole-segment removal could take.
        _late_kicad_dangling_split1217(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            keep_input_copper)
        _late_strict_collapse1063(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            keep_input_copper, keep_middles=MIDDLE_NEAR if _look == 'this run' else 0.0)
        # The tracks a poured net's own pour has made redundant on the
        # finished board (the collapse skips zoned nets). Before the sweeps:
        # a removal can free a via.
        _finishing("tracks a pour has made superfluous")
        _late_pour_redundant_prune(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            keep_input_copper,
            {pcb_data.nets[_n].name: _c
             for _n, _c in (getattr(config, 'net_clearances', None) or {}).items()
             if _n in pcb_data.nets},
            finalize_laid=_finalize_laid_copper(
                _fin_sigs.get('before'), _fin_sigs.get('after'),
                _fin_sigs.get('before_reaudit'), _fin_sigs.get('at_end'),
                _custody_nets9),
            channel_margin=config.clearance + config.track_width / 2.0)
        _finishing("dead ends, stray vias, odd angles")
        # #1525: the dead ends of the nets the in-run cleanup kept as
        # unfinished (#473) and a later pass finished. After the collapse
        # (as the in-run sweep runs after it), before the via sweep, which
        # a removed dead end can hand a freed via.
        _finished1525 = _late_finished_dead_end_sweep1525(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in _protect_unfinished
             if _n in pcb_data.nets and _n in sweep_scope_ids},
            keep_input_copper)
        # #1166: after the collapse, which can itself free a via.
        _late_dangling_via_sweep1166(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            keep_input_copper)
        # #162: exact same-net duplicates, which none of the above removes
        # on a zoned net and the finalize's pad repair lays.
        _late_stacked_dedup162(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            keep_input_copper)
        # After the last pass that lays copper or moves an end, before the
        # split below reads the joints.
        _clean_angles = _late_clean_angles(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            config)
        if _clean_angles and return_results and locals().get('results_data') is not None:
            results_data['clean_angles'] = _clean_angles
        if _look == 'a later step':
            print("  Last look at the tracks: left to a later step of the chain")
        elif _look:
            _finishing("a last look at the tracks")
            _last_look = _late_last_look(
                pcb_data, output_file, return_results, locals().get('results_data'),
                _gui_write_model, _input_sig1069,
                {pcb_data.nets[_n].name for _n in sweep_scope_ids
                 if _n in pcb_data.nets},
                config, input_file)
            if _last_look and return_results and locals().get('results_data') is not None:
                results_data['last_look'] = _last_look
        # #1217 again: KiCad's count reads the ENDPOINTS of the tracks around
        # a joint, and each removal above can take one. (The orphan sweep
        # below removes only copper no joint touches: an island touching a
        # joint would be connected to it.)
        _late_kicad_dangling_split1217(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            keep_input_copper)
        # #1843: after every pass that lays or joins copper, the run's
        # tracks split where they leave a tightened rule area (inert without).
        _late_area_edge_split1843(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _input_sig1069,
            {pcb_data.nets[_n].name for _n in sweep_scope_ids
             if _n in pcb_data.nets},
            config)
        _finishing("the room the power tracks have")
        # The power tracks with room to be wider: said here, drawn by the
        # finishing step (--rails-only) once nothing is left to route.
        _rails = {pcb_data.nets[_n].name: max(float(_w), config.track_width)
                  for _n, _w in (config.power_net_widths or {}).items()
                  if _n in pcb_data.nets and _n in sweep_scope_ids}
        if _rails:
            _rail_widths = _rail_widths_pass(
                pcb_data, output_file, return_results,
                locals().get('results_data'), _gui_write_model, _rails, config,
                input_file, dry_run=True, branch_memo=_branch_memo)
            if _rail_widths:
                _rail_widths = {'under_mm': _rail_widths['under_mm_before'],
                                'room_mm': round(_rail_widths['under_mm_before']
                                                 - _rail_widths['under_mm'], 2)}

    _finishing("a last look at the board")
    if quick < 2:
        _late_orphan_sweep659(
            pcb_data, output_file, return_results,
            locals().get('results_data'),
            # #1525: a protected net the run then finished keeps nothing.
            {_n for _n in _protect_unfinished
             if _n not in pcb_data.nets
             or pcb_data.nets[_n].name not in _finished1525},
            keep_input_copper, skip_routing)
    # #1798: the skew-graded groups, measured on the board that ships, from
    # the #1759 snapshot taken before the post-route cleanup -- the end-of-run
    # passes above can move a group again, or take back what the cleanup did
    # to it. These rows replace the cleanup's in --json-out and results_data.
    _late_skew1798 = None
    if (_skew_before1759 and final_reconcile and not skip_routing
            and not _ckpt_stop and quick < 2):
        _late_skew1798 = _shipped_skew_rows1798(
            skew_moved_by_cleanup, _skew_before1759,
            _late_skew_snapshot1798(
                pcb_data, output_file, return_results,
                locals().get('results_data'), _gui_write_model, _skew_path1759,
                {m for r in _skew_before1759.values() if r for m in r['nets']}))
        if return_results and locals().get('results_data') is not None:
            results_data['skew_moved_by_cleanup'] = _late_skew1798
    # #1851: the nets a length rule holds to a window, in ONE comparison from
    # before the post-route cleanup to the board that ships.
    _late_len1851 = None
    if (_len_before1851 and final_reconcile and not skip_routing
            and not _ckpt_stop and quick < 2):
        from check_drc import length_moved_out_of_window as _lmo1851
        _late_len1851 = _lmo1851(_len_before1851, _late_length_snapshot1851(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _gui_write_model, _skew_path1759,
            {n for n, r in _len_before1851.items() if r}))
        _print_length_moved(_late_len1851,
                            "the post-route and end-of-run cleanups")
        if return_results and locals().get('results_data') is not None:
            results_data['length_moved_by_cleanup'] = _late_len1851

    # #962: declare Type VII on every via this run put in a pad or a paste
    # opening. It runs HERE because this is after the last pass that adds or
    # moves a via (the #666 re-emit, the in-run finalize, the oracle, the
    # reconcile sub-run, the #678 weld, the late sweep above), so the record
    # describes the board that ships. Outermost call only.
    _via_in_pad962 = None
    if final_reconcile and not skip_routing and quick < 2:
        _via_in_pad962 = _ship_via_protection962(
            pcb_data, output_file, return_results, locals().get('results_data'),
            _input_vias962)
    if return_results and locals().get('results_data') is not None and getattr(pcb_data, '_laid_sense_groups', None):
        results_data['sense_groups'] = pcb_data._laid_sense_groups      # (the plugin's twin of sense_lines.declare)

    # ---- POWER WIDTHS (#1033) ---------------------------------------------
    # Disclosure, not a gate: per requested-width net, how much of the copper
    # this run SHIPS is narrower than asked. A request is not a result -- run
    # 32's bulk route asked +3V3 for 0.3 and shipped 34% of its length at the
    # 0.127 signal width with nothing in the summary saying so; the per-site
    # `design_rules` ledger records narrowing EVENTS, this records the board.
    # Measured on the board this run WROTE -- the file on the CLI, the write
    # model on the GUI (_gui_write_model, shared with the improvement gate) --
    # so both fronts report the same numbers. Outermost run only (nested
    # sub-runs measure a slice). It runs here, before --json-out is written,
    # so the key reaches --json-out, the returned dict and results_data, and
    # route_summary carries it through the merge. Like every other summary
    # key it describes the run's attempt: if the improvement gate below then
    # reverts the output, the gate's own line says so.
    if (final_reconcile and not _ckpt_stop
            and (getattr(config, 'power_net_widths', None) or {})):
        try:
            from routing_common import power_width_report
            _req1033 = {pcb_data.nets[_n].name: max(_w, config.track_width)
                        for _n, _w in config.power_net_widths.items()
                        if _n in pcb_data.nets}
            _board1033 = None
            _segs1033 = None
            if return_results:
                _board1033 = copy.copy(pcb_data)
                _as1033, _av1033 = _gui_write_model(results_data)
                _segs1033 = [s for _l in _as1033.values() for s in _l]
                _board1033.vias = [v for _l in _av1033.values() for v in _l]
            elif output_file and os.path.isfile(output_file):
                _board1033 = _shipped()
                _segs1033 = _board1033.segments
            if _board1033 is not None:
                _ids1033 = {_nn.name: _ni
                            for _ni, _nn in _board1033.nets.items()}
                # #1843: a neck to a rule area's track width is the board's
                # own rule, disclosed as area_necks, not a width shortfall
                from area_clearance import is_room_neck as _neck1843
                _segs1033 = [_s for _s in _segs1033 if not _neck1843(
                    getattr(config, 'area_clearance', None), _s)]
                # A branch to pads that carry no current (a sense input, a
                # divider, a pull-up: power_paths.pads_without_current, the
                # judgement the route step routed by) is measured apart and
                # is never under width.
                _branch1033 = _power_branch_ids(
                    _board1033, _segs1033, list(_req1033), input_file,
                    memo=_branch_memo)
                _pw1033 = power_width_report(
                    _segs1033,
                    {_ids1033[_nm]: _w for _nm, _w in _req1033.items()
                     if _nm in _ids1033},
                    lambda _ni: (_board1033.nets[_ni].name
                                 if _ni in _board1033.nets else f"Net {_ni}"),
                    branch_ids=_branch1033)
                # ...and where each is narrow: how long, how narrow, at
                # which pad (#1872)
                from rail_widths import narrow_places, said_places
                _places1033 = []
                for _nm, _r in _pw1033.items():
                    _r['narrow_places'] = narrow_places(
                        _board1033, [_s for _s in _segs1033
                                     if _s.net_id == _ids1033[_nm]
                                     and not getattr(_s, 'graphic', False)],
                        _ids1033[_nm], _r['requested_mm'], _branch1033)
                    _places1033 += [(_nm, _r['requested_mm'], _q)
                                    for _q in _r['narrow_places']]
                # #1033: WHICH power nets this run routed. The block above
                # measures every --power-nets net on the board (disclosure);
                # the design_rules rows and --strict-sizes below judge only
                # the nets THIS run is responsible for -- its --nets scope,
                # and any net it laid NEW copper for (rip victims) -- so a scoped `--nets +3V3` call is not failed by
                # GND / +5V copper an earlier step (a BGA escape neck) laid.
                # (not routed_results: it also registers nets this run found
                # already connected and never touched)
                _run1033 = set(sweep_scope_ids)
                _orig1033 = set(original_segment_ids or ())
                for _r1033 in (results or []):
                    for _sg1033 in (_r1033.get('new_segments') or []):
                        if id(_sg1033) not in _orig1033:   # NEW copper only
                            _run1033.add(_sg1033.net_id)
                _insc1033 = {pcb_data.nets[_n].name
                             for _n in (set(config.power_net_widths)
                                        & _run1033)
                             if _n in pcb_data.nets}
                for _nm, _r in _pw1033.items():
                    _r['in_run_scope'] = _nm in _insc1033
                summary['power_widths'] = _pw1033
                summary['power_widths_run_scope'] = sorted(_insc1033)
                # WHICH copper was measured. The CLI reads the written file,
                # which already holds every in-run pass (finalize, oracle,
                # reconcile). The GUI reads the change-set it hands the
                # applier; on the FALLBACK oracle path (posted as
                # plane_finalize_oracle, run by the applier AFTER apply)
                # that oracle's copper is not in it yet, so say so rather
                # than let the two fronts' numbers be compared as equals.
                if return_results:
                    _stage1033 = 'change-set (write model)'
                    if results_data.get('plane_finalize_oracle'):
                        _stage1033 += (', before the post-apply plane-'
                                       'finalize oracle leg')
                else:
                    _stage1033 = 'written board'
                summary['power_widths_measured_on'] = _stage1033
                # #1033: the design_rules ledger describes SHIPPED power
                # copper: every per-attempt power-net track_width row is
                # replaced by one row per power net that still ships under
                # its width (same measurement as power_widths), and every
                # summary this run printed or will write is re-stamped, so
                # --json-out, the MIN line and --strict-sizes agree.
                try:
                    from fab_tiers import (replace_power_track_rows,
                                           escalation_summary as _es1033)
                    # ledger rows key on THIS run's net ids (pcb_data), not
                    # the re-parsed output's
                    _pid1033 = {_nn.name: _ni
                                for _ni, _nn in pcb_data.nets.items()}
                    replace_power_track_rows(
                        {_pid1033[_nm] for _nm in _insc1033
                         if _nm in _pid1033},
                        [(_pid1033.get(_nm), _nm, _r['requested_mm'],
                          _r['min_mm'], _r['under_mm'])
                         for _nm, _r in _pw1033.items()
                         if _nm in _insc1033
                         and _pid1033.get(_nm) is not None])
                    _dr1033 = _es1033()
                    for _sm in list(_SUMMARY_SINK) + [summary]:
                        if isinstance(_sm.get('design_rules'), dict):
                            stamp_design_rules(_sm, _dr1033)
                except Exception as _dre1033:                   # noqa: BLE001
                    print(f"  (design_rules power reconcile skipped: "
                          f"{_dre1033})")
                if return_results:
                    results_data['power_widths'] = _pw1033
                    results_data['power_widths_measured_on'] = _stage1033
                    results_data['power_widths_run_scope'] = sorted(_insc1033)
                    if _rail_widths:
                        results_data['rail_widths'] = _rail_widths
                _short1033 = [(_nm, _r) for _nm, _r in _pw1033.items()
                              if _r['under_mm'] > 0]
                if _short1033:
                    print(f"{YELLOW}Power widths: "
                          + "; ".join(
                              f"{_nm} {_r['under_mm']:.1f}/{_r['length_mm']:.1f}"
                              f" mm under the requested {_r['requested_mm']:g}"
                              f" (min {_r['min_mm']:g})"
                              for _nm, _r in _short1033)
                          + f" -- JSON_SUMMARY power_widths{RESET}")
                if _places1033:
                    print("Power widths: narrow for longer than a pad's neck, "
                          "the worst first: " + said_places(_places1033))
                _br1033 = [(_nm, _r['branch_mm']) for _nm, _r in _pw1033.items()
                           if _r.get('branch_mm')]
                if _br1033:
                    print("Power widths: branches to pads that carry no current "
                          "(not counted under width): "
                          + ", ".join(f"{_nm} {_b:.1f} mm" for _nm, _b in _br1033))
                if (_rail_widths or {}).get('room_mm', 0) >= 0.1:
                    print(f"Power widths: {_rail_widths['room_mm']:.1f} mm of "
                          f"what is under width has room to be wider where it "
                          f"lies. When nothing is left to route: route.py "
                          f"{os.path.basename(output_file or 'BOARD')} OUT "
                          f"--rails-only (the GUI's \"Only widen the power "
                          f"tracks\")")
        except Exception as _pwe:                               # noqa: BLE001
            print(f"  (power-width disclosure skipped: {_pwe})")

    # Found reviewing #1282: a net whose OWN width is wider than the run's
    # track width -- an impedance width (--impedance, a stored net_impedance
    # record, coplanar) or a wider net class -- necks through the same ladder
    # as a power net (_route_main_connection's power_wide / imp_wide), and
    # the ledger never said so: the ladder records nothing, and the rows other
    # sites record for such a net (terminal neck, net rescue, plane tap) are
    # per ATTEMPT, so a tap that never shipped still failed --strict-sizes.
    # The #1033 rule for these nets too: one row per net, measured on the
    # board this run ships, per layer -- graded on the copper THIS run laid,
    # so a fanout stub an earlier step drew at its own width is not this
    # step's neck. Outermost run only, both fronts (the write model on the
    # GUI, as for power_widths).
    if final_reconcile and not _ckpt_stop:
        try:
            _pw_ids1282 = set(getattr(config, 'power_net_widths', None) or {})
            _run1282 = set(sweep_scope_ids)
            _orig_ids1282 = set(original_segment_ids or ())
            for _r1282 in (results or []):
                for _sg1282 in (_r1282.get('new_segments') or []):
                    if id(_sg1282) not in _orig_ids1282:
                        _run1282.add(_sg1282.net_id)
            _kind1282 = {}
            for _n1282 in _run1282 - _pw_ids1282:
                if _n1282 not in pcb_data.nets:
                    continue
                if max(config.get_net_track_width(_n1282, _l)
                       for _l in config.layers) <= config.track_width + 1e-9:
                    continue
                _kind1282[_n1282] = (
                    'class-width'
                    if (_n1282 in (config.net_track_widths or {})
                        and _n1282 not in (config.net_layer_widths or {}))
                    else 'impedance')
            if _kind1282:
                from routing_common import new_copper_width_shortfall
                from fab_tiers import (replace_track_rows,
                                       escalation_summary as _es1282)
                _ids1282 = {pcb_data.nets[_n].name: _n for _n in _kind1282}
                _segs1282 = None
                if return_results:
                    _as1282, _ = _gui_write_model(results_data)
                    _segs1282 = [s for _l in _as1282.values() for s in _l]
                    _names1282 = {_n: _nn.name
                                  for _n, _nn in pcb_data.nets.items()}
                elif output_file and os.path.isfile(output_file):
                    _b1282 = _shipped()
                    _segs1282 = _b1282.segments
                    _names1282 = {_n: _nn.name
                                  for _n, _nn in _b1282.nets.items()}
                if _segs1282 is not None:
                    # #1843: as for the power nets above
                    from area_clearance import is_room_neck as _neck1282
                    _segs1282 = [_s for _s in _segs1282 if not _neck1282(
                        getattr(config, 'area_clearance', None), _s)]
                    _short1282 = new_copper_width_shortfall(
                        _segs1282,
                        lambda _n: _names1282.get(_n, f"Net {_n}"),
                        _orig_seg_keys1282,
                        lambda _nm, _ly: (
                            config.get_net_track_width(_ids1282[_nm], _ly)
                            if _nm in _ids1282 else None))
                    for _k1282 in ('impedance', 'class-width'):
                        _kids = {_n for _n, _k in _kind1282.items()
                                 if _k == _k1282}
                        replace_track_rows(
                            _kids,
                            [(_ids1282[_nm], _nm, _r['requested_mm'],
                              _r['min_mm'], _r['under_mm'])
                             for _nm, _r in _short1282.items()
                             if _ids1282[_nm] in _kids],
                            f'{_k1282} copper shipped under width')
                    _dr1282 = _es1282()
                    for _sm in list(_SUMMARY_SINK) + [summary]:
                        if isinstance(_sm.get('design_rules'), dict):
                            stamp_design_rules(_sm, _dr1282)
        except Exception as _wwe:                               # noqa: BLE001
            print(f"  (wide-net width disclosure skipped: {_wwe})")

    # #1843: every neck to a rule area's track width this run ships, measured
    # on the board it ships (the write model on the GUI, the written board on
    # the CLI), new copper only. The room's width is the board's own rule, so
    # a neck is allowed under every escalation policy and does not count as
    # narrowed below a request (--strict-sizes); this key and the console
    # line are where it is said. Outermost run only, both fronts.
    _area1843 = getattr(config, 'area_clearance', None)
    if (final_reconcile and not _ckpt_stop and _area1843 is not None
            and any(_r.width is not None for _r in _area1843.regions)):
        from area_clearance import neck_census, neck_lines
        _segs1843 = None
        if return_results:
            _as1843, _ = _gui_write_model(results_data)
            _segs1843 = [s for _l in _as1843.values() for s in _l]
            _names1843 = {_n: _nn.name for _n, _nn in pcb_data.nets.items()}
        elif output_file and os.path.isfile(output_file):
            _b1843 = _shipped()
            _segs1843 = _b1843.segments
            _names1843 = {_n: _nn.name for _n, _nn in _b1843.nets.items()}
        if _segs1843 is not None:
            _nid1843 = {_nn.name: _n for _n, _nn in pcb_data.nets.items()}
            _necks1843 = neck_census(
                _segs1843, _area1843,
                lambda _n: _names1843.get(_n, f"Net {_n}"), _orig_seg_keys1282,
                full_width_of=lambda _nm, _l: (
                    config.get_net_track_width(_nid1843[_nm], _l)
                    if _nm in _nid1843 else None))
            for _ln in neck_lines(_necks1843):
                print(_ln)
            if _necks1843:
                summary['area_necks'] = _necks1843
                if return_results:
                    results_data['area_necks'] = _necks1843
            # ...and every track it ships below a region's track_width
            # minimum: one the end-of-run widening left narrow to keep its
            # clearance, a neck (a KiCad track_width error each)
            from area_clearance import width_shortfall_census, width_shortfall_lines
            _short1843 = width_shortfall_census(
                _segs1843, _area1843, lambda _n: _names1843.get(_n, f"Net {_n}"),
                _orig_seg_keys1282)
            for _ln in width_shortfall_lines(_short1843):
                print(_ln)
            if _short1843:
                summary['area_width_shortfalls'] = _short1843
                if return_results:
                    results_data['area_width_shortfalls'] = _short1843

    # #1371: the via rows of the design_rules ledger describe the vias that
    # SHIP. They were recorded per placement ATTEMPT -- a last-resort via the
    # weld then rejected stayed a row, one placement counted several times,
    # and the rung-1 via search (which ships small vias) recorded nothing.
    # Replaced by a census of this run's shipped vias against the diameter
    # each net asked for (config.net_via). Outermost run only, both fronts
    # (the write model on the GUI, the written board on the CLI), like the
    # width rows above.
    if final_reconcile and not _ckpt_stop:
        try:
            from routing_common import new_via_shortfall, via_identity
            from fab_tiers import (replace_via_rows,
                                   escalation_summary as _es1371)
            _vias1371 = None
            if return_results:
                _, _av1371 = _gui_write_model(results_data)
                _vias1371 = [_v for _l in _av1371.values() for _v in _l]
                _names1371 = {_n: _nn.name for _n, _nn in pcb_data.nets.items()}
            elif output_file and os.path.isfile(output_file):
                _b1371 = _shipped()
                _vias1371 = _b1371.vias
                _names1371 = {_n: _nn.name for _n, _nn in _b1371.nets.items()}
            if _vias1371 is not None:
                _ids1371 = {_nn.name: _n for _n, _nn in pcb_data.nets.items()}
                _in1371 = {via_identity(_v, pcb_data.nets[_n].name)
                           for _n, _lst in _orig_via_by_net.items()
                           if _n in pcb_data.nets for _v in _lst}
                _short1371 = new_via_shortfall(
                    _vias1371, lambda _n: _names1371.get(_n, f"Net {_n}"),
                    _in1371,
                    lambda _nm: (config.net_via(_ids1371[_nm])[0]
                                 if _nm in _ids1371 else None))
                replace_via_rows(
                    [(_ids1371[_nm], _nm, _r['requested_mm'], _r['sizes'])
                     for _nm, _r in _short1371.items()],
                    'via copper shipped under size')
                # #1914: and those of them below the copper-to-hole ring
                from fab_tiers import replace_hole_ring_rows
                replace_hole_ring_rows(
                    [(_ids1371[_nm], _nm, _r['pairs'])
                     for _nm, _r in _short1371.items()],
                    'via shipped below the hole ring')
                _dr1371 = _es1371()
                for _sm in list(_SUMMARY_SINK) + [summary]:
                    if isinstance(_sm.get('design_rules'), dict):
                        stamp_design_rules(_sm, _dr1371)
        except Exception as _vre:                               # noqa: BLE001
            print(f"  (via-size disclosure skipped: {_vre})")

    # The rule grades of this run's own copper (`disclose_step_rules`:
    # annular_rules, via_rules, edge_rules, hole_rules, board_setup_vias),
    # measured once on the copper the run SHIPS. Each summary graded the
    # copper ITS pass laid -- pass 1 before the finalize and the laps, a lap
    # only its retry set -- so no one summary's grade describes the board,
    # and the merged --json-out took the last one's. New copper only: what the
    # input did not carry. Outermost run only, both fronts (the write model on
    # the GUI, the written board on the CLI); None (each summary keeps its own)
    # when it cannot be measured.
    _step_ship = None
    _rules_ship = getattr(config, 'rules', None)
    if final_reconcile and not _ckpt_stop and _rules_ship is not None:
        try:
            import copy as _copy_ship
            from routing_common import segment_identity, via_identity
            from design_rules import disclose_step_rules
            _segs_ship = _vias_ship = None
            if return_results:
                _as_ship, _av_ship = _gui_write_model(results_data)
                _segs_ship = [s for _l in _as_ship.values() for s in _l]
                _vias_ship = [v for _l in _av_ship.values() for v in _l]
            elif output_file and os.path.isfile(output_file):
                _b_ship = _shipped()
                # in this run's net ids: the rules resolve a net by its id
                _ids_ship = {_nn.name: _n for _n, _nn in pcb_data.nets.items()}
                _bn_ship = {_n: _nn.name for _n, _nn in _b_ship.nets.items()}

                def _in_run_ids(_items):
                    _out = []
                    for _it in _items:
                        _c = _copy_ship.copy(_it)
                        _c.net_id = _ids_ship.get(_bn_ship.get(_it.net_id), 0)
                        _out.append(_c)
                    return _out
                _segs_ship = _in_run_ids(_b_ship.segments)
                _vias_ship = _in_run_ids(_b_ship.vias)
            if _segs_ship is not None:
                _nm_ship = {_n: _nn.name for _n, _nn in pcb_data.nets.items()}
                # the input's copper as it was, net-less copper included
                _in_segs_ship = {segment_identity(_s, _nm_ship.get(_s.net_id, ''))
                                 for _s in (_orig_copper_values or ((), ()))[0]}
                _in_vias_ship = {via_identity(_v, _nm_ship.get(_v.net_id, ''))
                                 for _v in (_orig_copper_values or ((), ()))[1]}
                _view_ship = _copy_ship.copy(pcb_data)
                _view_ship.segments = _segs_ship
                _view_ship.vias = _vias_ship
                _step_ship = disclose_step_rules(
                    _rules_ship, _view_ship, [{
                        'new_segments': [
                            s for s in _segs_ship
                            if not getattr(s, 'graphic', False)
                            and segment_identity(s, _nm_ship.get(s.net_id, ''))
                            not in _in_segs_ship],
                        'new_vias': [
                            v for v in _vias_ship
                            if via_identity(v, _nm_ship.get(v.net_id, ''))
                            not in _in_vias_ship]}],
                    input_file, echo=False)
        except Exception as _ste:                               # noqa: BLE001
            print(f"  (shipped design-rule grade skipped: "
                  f"{type(_ste).__name__}: {_ste}); design_rules keeps each "
                  f"pass's own grade")
            _step_ship = None

    # ---- THE FLOOR THIS RUN SHIPS ------------------------------------------
    # Every summary measured min_clearance_used and design_rules when it was
    # BUILT, and pass 1's predates the plane finalize, whose fine-pitch taps
    # descend below --clearance. main()'s .kicad_pro writeback reads the live
    # ledger, so the project said 0.15 while --json-out and JSON_SUMMARY_MIN
    # said 0.2 (kit-dev-coldfire --nets GND +3.3V). Re-stamp every summary
    # from the same ledgers, after the last pass that routes, so both report
    # the floor the writeback stores; on the GUI front the plane-finalize
    # oracle fallback (swig_gui, after apply) is the one leg still to come.
    if final_reconcile and not _ckpt_stop and _SUMMARY_SINK:
        try:
            import clearance_ledger as _cl_ship
            from fab_tiers import escalation_summary as _es_ship
            from route_summary import restamp_shipped_rules
            _rec_ship = restamp_shipped_rules(
                _cl_ship.effective(clearance), _es_ship(), _step_ship)
            if _rec_ship is not None:
                print(f"JSON_SHIPPED_RULES: {json.dumps(_rec_ship)}")
        except Exception as _sre:                               # noqa: BLE001
            print(f"  WARNING: the shipped floor was not re-stamped "
                  f"({type(_sre).__name__}: {_sre}); min_clearance_used and "
                  f"design_rules describe the first pass")

    # ---- FINAL RE-GRADE (#1069) --------------------------------------------
    # After the last pass that changes copper (the laps, the #589/#678 welds,
    # the late orphan sweep) and before anything reports a tally, grade the
    # board this run ships over every net it owns. --json-out and
    # JSON_SUMMARY_MIN both merge it in, so their failure state -- and the
    # returned successful/failed the GUI shows -- describe the whole run
    # rather than the last reconciliation lap. Outermost run only, both
    # fronts; a re-grade that raises leaves the summary-only merge in place.
    # ---- DEFERRED AUDITS (--defer-audits, deferred_audits.py) --------------
    # What earlier deferring steps left for this one (_owed), and whether
    # THIS step defers: its disclosure-only passes below are skipped and
    # recorded as owed. Outermost run only, both fronts. The CLI carries the
    # record in the output's project, which the writer seeds from the
    # input's, so a board with no project cannot defer.
    import deferred_audits as _da
    _owed = None
    _deferring = False
    _deferred: List[str] = []          # what this step left to a later one
    _owed_ran = set()                  # the owed audits this step ran
    _defer_nets: List[str] = []
    _pour_base_new: Dict[str, int] = {}
    if final_reconcile and not _ckpt_stop and not skip_routing:
        try:
            from protected_nets import (_pcb_data_namespace as _ns_da,
                                        pro_path_for_board as _pro_da)
            _owed = _da.pending(_ns_da(pcb_data, input_file))
            if defer_audits and not return_results and not (
                    input_file and os.path.isfile(_pro_da(input_file))):
                print(f"{YELLOW}  --defer-audits ignored: no .kicad_pro "
                      f"beside the input board to carry the record down the "
                      f"chain; this step runs its own audits{RESET}")
            else:
                _deferring = bool(defer_audits)
        except Exception as _dae:                               # noqa: BLE001
            print(f"  (deferred-audits record not read: "
                  f"{type(_dae).__name__}: {_dae}); this step runs its own "
                  f"audits")
            _owed, _deferring = None, False
    _pour_base = dict((_owed or {}).get('pour_before') or {})

    if final_reconcile and not _ckpt_stop and _SUMMARY_SINK and quick < 2:
        try:
            _rg1069 = _final_regrade(
                pcb_data, output_file, return_results,
                locals().get('results_data'), _gui_write_model,
                [_n for _n, _i in single_ended_nets], _input_sig1069,
                _orig_seg_by_net, _orig_via_by_net,
                orig_copper=_orig_copper_values,
                exact_landed=_landed_nets1339,
                exact_links=(list(_pending_links1339
                                  if _pending_links1339 is not None
                                  else list(_custody_links9)
                                  + list(_oracle_open_links))
                             # the pours the verified-pour re-audit kept cut
                             + list(_cut_links)),
                project_from=input_file, defer=_deferring,
                owed_nets=(_owed['nets'] if _owed and not _deferring
                           else None))
            if _rg1069 is not None and 'deferred_nets' in _rg1069:
                _defer_nets = _rg1069['deferred_nets']
                _deferred.append('final_regrade')
                _rg1069 = None
            elif _rg1069 is not None and _owed and not _deferring:
                _owed_ran.add('final_regrade')
            if _rg1069 is not None:
                successful = _rg1069['successful']
                failed = _rg1069['failed']
                if return_results and results_data is not None:
                    results_data['regrade'] = _rg1069
        except Exception as _rge:                               # noqa: BLE001
            print(f"  WARNING: final re-grade skipped "
                  f"({type(_rge).__name__}: {_rge}); the tally falls back to "
                  f"the summaries alone")

    # #1146: the keep-away report again, on the board this run SHIPS. The
    # printed JSON_SUMMARY measured the first pass, before the plane finalize
    # and the reconciliation laid copper (taps, joins, welds, re-routes) that
    # can enter a band. --json-out and the GUI's results carry this reading;
    # it is printed when it differs from the first.
    _ka_shipped = None
    if final_reconcile and not _ckpt_stop and getattr(config, 'keep_away', None):
        from keep_away import disclose_keep_away
        _rd_ka = locals().get('results_data')
        _ka_board = _ka_on = _ka_islands = None
        if return_results and _rd_ka is not None:
            _ka_s, _ka_v = _gui_write_model(_rd_ka)
            _ka_board = _BoardCopper(pcb_data,
                                     [s for _l in _ka_s.values() for s in _l],
                                     [v for _l in _ka_v.values() for v in _l])
            _ka_on = 'change-set (write model)'
        elif output_file and os.path.isfile(output_file):
            _ka_board = _shipped()
            _ka_on = 'written board'
            # #2070: the other side's pours on KiCad's refill of the written
            # file when this run already made one (the final re-grade's, the
            # oracle's); else on their outlines. Never a refill of its own.
            from kicad_exact_fill import memoized_refill_islands
            _ka_islands = memoized_refill_islands(output_file,
                                                  project_from=input_file)
        if _ka_board is not None:
            _ka_shipped = disclose_keep_away(_ka_board, config, quiet=True,
                                             pour_islands=_ka_islands)
        if _ka_shipped is not None and 'rules' in _ka_shipped:
            _ka_shipped['measured_on'] = _ka_on
            _ka_first = (locals().get('summary') or {}).get('keep_away') or {}
            if ((_ka_first.get('in_band_mm'), _ka_first.get('nets_in_band'))
                    != (_ka_shipped['in_band_mm'], _ka_shipped['nets_in_band'])):
                from keep_away import print_keep_away_report
                print_keep_away_report(_ka_shipped,
                                       title='Keep-away on the shipped board')
        if return_results and _rd_ka is not None and _ka_shipped is not None:
            _rd_ka['keep_away'] = keep_away_entries(_ka_shipped)

    # #1260: did the shipped copper cut apart a pour the guard left
    # crossable? A zone net outside --nets is repaired by nothing in this
    # run, and the pour's fill in the file is the old one, so the board reads
    # connected until KiCad refills it. Graded on the board this run ships
    # (the written file; the GUI's write model) against the copper it
    # started with, both through fresh fill models. Report-only.
    _pour_cuts = None
    if (final_reconcile and not _ckpt_stop and _deferring
            and _pour_audit is not None):
        # left to the last step, which compares the board it ships with each
        # pour's open pads on the FIRST deferring step's input (recorded
        # below, off the improvement gate's reading of the input board)
        _deferred.append('pour_cuts')
    elif final_reconcile and not _ckpt_stop and (
            _pour_audit is not None or (_pour_base and not _deferring)):
        try:
            from pour_guard import audit_pour_cuts, format_pour_cuts
            _rd_pc = locals().get('results_data')
            _pc_board = _pc_copper = None
            if return_results and _rd_pc is not None:
                _pc_s, _pc_v = _gui_write_model(_rd_pc)
                _pc_board = pcb_data
                _pc_copper = ([s for _l in _pc_s.values() for s in _l],
                              [v for _l in _pc_v.values() for v in _l])
            elif output_file and os.path.isfile(output_file):
                _pc_board = _shipped()
                _pc_copper = (_pc_board.segments, _pc_board.vias)
            if _pc_board is not None:
                _pour_cuts = audit_pour_cuts(
                    pcb_data, _pour_audit[1] if _pour_audit else ([], []),
                    _pc_board, _pc_copper,
                    sorted(set(_pour_audit[0] if _pour_audit else ())
                           | set(_pour_base)),
                    baseline=_pour_base)
                if _owed and 'pour_cuts' in _owed['audits']:
                    _owed_ran.add('pour_cuts')
                if _pour_cuts:
                    print(f"\n{RED}  {format_pour_cuts(_pour_cuts)}{RESET}")
                if return_results and _rd_pc is not None:
                    _rd_pc['pour_cuts'] = _pour_cuts
        except Exception as _pce:                               # noqa: BLE001
            print(f"  WARNING: pour-cut audit skipped "
                  f"({type(_pce).__name__}: {_pce})")

    if (_owed and not _deferring and 'pour_cuts' in _owed['audits']
            and not _pour_base and final_reconcile and not _ckpt_stop):
        _owed_ran.add('pour_cuts')      # (no reading was left to compare)

    # Net-filtered keep-outs: the bound-net copper the SHIPPED board has
    # inside a region. stamp() keeps the router's own searches out, but the
    # post-route passes lay copper without it, and the input may already
    # have some: KiCad grades every piece as items_not_allowed, so it is said
    # here, not found there.
    _nk_shipped = None
    _has_keepouts = bool(getattr(pcb_data, '_net_keepouts', None)
                         or getattr(pcb_data.board_info, 'keepouts', None))
    if final_reconcile and not _ckpt_stop and _deferring:
        # these three read the whole board, so the last step's cover it all
        if _has_keepouts:
            _deferred.append('keepouts')
        _deferred.append('pad_contacts')
        if _tap_nets1896:
            _deferred.append('tap_vias')
    elif final_reconcile and not _ckpt_stop and _owed:
        _owed_ran.update(a for a in ('keepouts', 'pad_contacts', 'tap_vias')
                         if a in _owed['audits'])
    if (final_reconcile and not _ckpt_stop and not _deferring
            and getattr(pcb_data, '_net_keepouts', None)):
        try:
            from net_keepouts import audit as _nk_audit, format_audit, graded
            _rd_nk = locals().get('results_data')
            _nk_board = _nk_copper = None
            if return_results and _rd_nk is not None:
                _nk_s, _nk_v = _gui_write_model(_rd_nk)
                _nk_board = pcb_data
                _nk_copper = ([s for _l in _nk_s.values() for s in _l],
                              [v for _l in _nk_v.values() for v in _l])
            elif output_file and os.path.isfile(output_file):
                _nk_board = _shipped()
                _nk_copper = (_nk_board.segments, _nk_board.vias)
            if _nk_board is not None:
                _nk_shipped = _nk_audit(_nk_board, *_nk_copper,
                                        keepouts=graded(pcb_data))
                if _nk_shipped is not None:
                    _nk_line = format_audit(_nk_shipped, 'the shipped board')
                    print(f"\n{RED}  {_nk_line}{RESET}" if _nk_shipped else f"  {_nk_line}")
                if return_results and _rd_nk is not None:
                    _rd_nk['net_keepouts'] = _nk_shipped
        except Exception as _nke:                               # noqa: BLE001
            print(f"  WARNING: net keep-out audit skipped "
                  f"({type(_nke).__name__}: {_nke})")
    # #1760/#1761: likewise the copper inside a board keep-out RULE AREA that
    # forbids it (check_drc's `keepout` class), absent on a board with none.
    _ra_shipped = None
    if (final_reconcile and not _ckpt_stop and not _deferring
            and getattr(pcb_data.board_info, 'keepouts', None)):
        try:
            from check_drc import rule_area_audit, format_rule_area_audit
            _rd_ra = locals().get('results_data')
            _ra_board = _ra_copper = None
            if return_results and _rd_ra is not None:
                _ra_s, _ra_v = _gui_write_model(_rd_ra)
                _ra_board = pcb_data
                _ra_copper = ([s for _l in _ra_s.values() for s in _l],
                              [v for _l in _ra_v.values() for v in _l])
            elif output_file and os.path.isfile(output_file):
                _ra_board = _shipped()
                _ra_copper = (_ra_board.segments, _ra_board.vias)
            if _ra_board is not None:
                _ra_shipped = rule_area_audit(_ra_board, *_ra_copper)
                if _ra_shipped is not None:
                    _ra_line = format_rule_area_audit(_ra_shipped, 'the shipped board')
                    print(f"\n{RED}  {_ra_line}{RESET}" if _ra_shipped else f"  {_ra_line}")
                    if return_results and _rd_ra is not None:
                        _rd_ra['rule_area_keepouts'] = _ra_shipped
        except Exception as _rae:                               # noqa: BLE001
            print(f"  WARNING: rule-area keep-out audit skipped "
                  f"({type(_rae).__name__}: {_rae})")

    # #1680/#1681: copper on or inside the clearance of another net's pad, on
    # the board this run ships: a short whose net was outside this step or
    # could not be ripped, a part the clearance step could not clear, or what a
    # pass laid after the rip. Measured at the floor the writeback stores.
    # Report-only; keys absent when there is none.
    _pad_contacts_left = _pad_grazes_left = _shipped_pcl = None
    _forced_left = _in_mask_left = None
    if final_reconcile and not _ckpt_stop and not _deferring:
        from pad_contact import audit_shipped, audit_forced
        _rd_pcl = locals().get('results_data')
        _pcl_floor = __import__('clearance_ledger').effective(clearance)
        if return_results and _rd_pcl is not None:
            _pcl_s, _pcl_v = _gui_write_model(_rd_pcl)
            _pad_contacts_left, _pad_grazes_left = audit_shipped(
                pcb_data, [s for _l in _pcl_s.values() for s in _l],
                [v for _l in _pcl_v.values() for v in _l], _pcl_floor,
                area=getattr(config, 'area_clearance', None))
            _rd_pcl['pad_contacts'] = _pad_contacts_left
            _rd_pcl['pad_grazes'] = _pad_grazes_left
            # (the contacts a part's own copper forces, check_drc.forced_pad_windows: disclosed, both fronts)
            _forced_left = audit_forced(pcb_data, [s for _l in _pcl_s.values() for s in _l],
                                        [v for _l in _pcl_v.values() for v in _l])
            _rd_pcl['forced_contacts'] = _forced_left
            _rd_pcl['mask_openings'] = _in_mask_left = mask_openings.audit_shipped(
                pcb_data, _mask_had, [s for _l in _pcl_s.values() for s in _l],
                [v for _l in _pcl_v.values() for v in _l])
        elif output_file and os.path.isfile(output_file):
            from kicad_parser import parse_kicad_pcb as _pk_pcl
            _shipped_pcl = _pk_pcl(output_file)
            _pad_contacts_left, _pad_grazes_left = audit_shipped(
                _shipped_pcl, clearance=_pcl_floor,
                area=getattr(config, 'area_clearance', None))
            _forced_left = audit_forced(_shipped_pcl)
            mask_openings.set_reach(_shipped_pcl.footprints, pcb_data.board_info)
            _in_mask_left = mask_openings.audit_shipped(_shipped_pcl, _mask_had, ran_on=pcb_data)

    # #1896: how many plane-net pads each tap via serves, on the board this
    # run ships -- every via a pad of a net the plane finalize served reaches
    # through surface copper (the fan-out's dogbones, the finalize's taps,
    # straps and joins, the oracle's reconnect), the same reading on both
    # fronts. Report-only.
    _tap_vias1896 = None
    _tap_own1896 = list(_tap_nets1896 or ())
    if _owed and not _deferring and _owed['tap_nets']:
        # the deferring steps' plane nets are counted with this step's
        _tap_nets1896 = sorted(set(_tap_own1896) | set(_owed['tap_nets']))
    if (final_reconcile and not _ckpt_stop and not _deferring
            and _tap_nets1896):
        try:
            from tap_via_census import tap_via_census, tap_via_line
            _rd_tv = locals().get('results_data')
            if return_results and _rd_tv is not None:
                _tv_s, _tv_v = _gui_write_model(_rd_tv)
                _tap_vias1896 = tap_via_census(
                    pcb_data, _tap_nets1896,
                    [s for _l in _tv_s.values() for s in _l],
                    [v for _l in _tv_v.values() for v in _l])
                _rd_tv['tap_vias'] = _tap_vias1896
            elif _shipped_pcl is not None:
                _tap_vias1896 = tap_via_census(_shipped_pcl, _tap_nets1896)
            _tvl1896 = tap_via_line(_tap_vias1896)
            if _tvl1896:
                print(f"  {_tvl1896}")
        except Exception as _tve:                               # noqa: BLE001
            print(f"  (tap-via census skipped: {type(_tve).__name__}: {_tve})")

    # the --json-out document carries these shipped readings; a reader of the
    # log alone takes them from this line
    _shipped_audit = {k: v for k, v in (('net_keepouts', _nk_shipped),
                                        ('rule_area_keepouts', _ra_shipped),
                                        ('tap_vias', _tap_vias1896),
                                        ('rail_widths', _rail_widths or None),
                                        ('clean_angles', _clean_angles or None),
                                        ('last_look', _last_look or None))
                      if v is not None}
    if _shipped_audit:
        print('JSON_SHIPPED_AUDIT: ' + json.dumps(_shipped_audit))
    # --defer-audits: say what this step did NOT run, or ran for others.
    if (_deferring and quick >= 2 and _SUMMARY_SINK
            and 'final_regrade' not in _deferred):
        from route_summary import named_nets as _nn_da
        _deferred.insert(0, 'final_regrade')     # (--quick 2 runs none)
        _defer_nets = sorted(_nn_da(list(_SUMMARY_SINK)))
    _deferred_doc = _owed_doc = None
    if _deferred:
        _deferred = [a for a in _da.AUDITS if a in _deferred]
        print(f"\n{YELLOW}  {_da.format_deferred(_deferred)}{RESET}")
        _deferred_doc = {'deferred': list(_deferred),
                         'run_by': 'the next route step without '
                                   '--defer-audits'}
        if 'final_regrade' in _deferred:
            _deferred_doc['tally'] = ("this step's passes' own summaries, "
                                      "not a re-grade of the written board")
    elif _owed and not _deferring:
        _still = [a for a in _owed['audits'] if a not in _owed_ran]
        _ran = dict(_owed, audits=[a for a in _owed['audits']
                                   if a in _owed_ran])
        if _ran['audits']:
            print(f"  {_da.format_owed(_ran)}")
        if _still:
            print(f"{YELLOW}  Deferred audits still owed after this step "
                  f"(it did not run them): {_da.names(_still)}{RESET}")
        _owed_doc = {'steps': _owed['steps'], 'audits': _ran['audits'],
                     'nets': len(_owed['nets']), 'still_owed': _still}
    if return_results and locals().get('results_data') is not None:
        if _deferred_doc:
            results_data['deferred_audits'] = _deferred_doc
        if _owed_doc:
            results_data['deferred_audits_run'] = _owed_doc

    # Per-net story dump (KICAD_NET_STORY=1): the complete journey of every
    # net -- ordering, failures with named blockers, rips,
    # rescues, Phase-3 tap order, costs -- assembled from state.
    _json_doc1173 = None
    if json_out:
        try:
            from route_summary import merge_summaries, write_summary_file
            _merged = merge_summaries(list(_SUMMARY_SINK), _RECONCILE_RAISED[0],
                                      _FINAL_REGRADE[0])
            _json_doc1173 = _merged
            # --defer-audits: no re-grade, so the tally is the summaries'
            # between them, not the last lap's alone.
            if _merged is not None and 'final_regrade' in _deferred:
                from route_summary import apply_unregraded_tally
                apply_unregraded_tally(_merged, list(_SUMMARY_SINK))
            # #962: set on the MERGED document. The printed JSON_SUMMARY
            # predates the finalize, so it cannot carry this.
            if _merged is not None and _via_in_pad962 is not None:
                _merged['via_in_pad'] = _via_in_pad962
            # #1896: likewise the tap vias of the shipped board
            if _merged is not None and _tap_vias1896 is not None:
                _merged['tap_vias'] = _tap_vias1896
            # #1798: likewise the skew rows, read on the shipped board.
            if _merged is not None and _late_skew1798 is not None:
                if _late_skew1798:
                    _merged['skew_moved_by_cleanup'] = _late_skew1798
                else:
                    _merged.pop('skew_moved_by_cleanup', None)
            # #1851: and the length-window rows
            if _merged is not None and _late_len1851:
                _merged['length_moved_by_cleanup'] = _late_len1851
            # #1146: likewise the keep-away reading of the shipped board.
            if _merged is not None and _ka_shipped is not None:
                _merged['keep_away'] = _ka_shipped
            # #1260: likewise the pour-cut audit of the shipped board.
            if _merged is not None and _pour_cuts:
                _merged['pour_cuts'] = _pour_cuts
            if _merged is not None and _rail_widths:
                _merged['rail_widths'] = _rail_widths
            if _merged is not None and _clean_angles:
                _merged['clean_angles'] = _clean_angles
            if _merged is not None and _last_look:
                _merged['last_look'] = _last_look
            # #1842: the step's via span, whatever summary came last
            _vs1842 = via_span_summary(config, pcb_data)
            if _merged is not None and _vs1842:
                _merged['via_span'] = _vs1842
            # #1680/#1681: likewise the pad contacts and grazes it ships.
            if _merged is not None and _pad_contacts_left:
                _merged['pad_contacts'] = _pad_contacts_left
            if _merged is not None and _pad_grazes_left:
                _merged['pad_grazes'] = _pad_grazes_left
            # ...and the contacts a part's own copper forces (check_drc.forced_pad_windows)
            if _merged is not None and _forced_left:
                _merged['forced_contacts'] = _forced_left
            # ...and the nets in another net's mask opening (mask_openings)
            if _merged is not None and _in_mask_left:
                _merged['mask_openings'] = _in_mask_left
            # Likewise the net-filtered keep-out audit of the shipped board.
            if _merged is not None and _nk_shipped is not None:
                _merged['net_keepouts'] = _nk_shipped
            if _merged is not None and _ra_shipped is not None:
                _merged['rule_area_keepouts'] = _ra_shipped
            # --defer-audits: what this step left to a later one, or ran for
            # earlier ones.
            if _merged is not None and _deferred_doc:
                _merged['deferred_audits'] = _deferred_doc
            if _merged is not None and _owed_doc:
                _merged['deferred_audits_run'] = _owed_doc
            if (_merged is not None and isinstance(_merged.get('regrade'), dict)
                    and (_FINAL_REGRADE[0] or {}).get('deferred')):
                _merged['regrade']['deferred'] = _FINAL_REGRADE[0]['deferred']
            # ALL-OR-NOTHING (#830). This was `open(json_out,'w')` +
            # `json.dump`, which truncates the destination before the first
            # chunk is encoded and then STREAMS into it -- so a failure partway
            # (ENOSPC, a flush that fails at close, an external kill, or a key
            # stamped onto the summary after the JSON_SUMMARY gate above)
            # published a HALF document. The except below then printed a
            # warning and route.py exited 0, exactly as a run with failed nets
            # does, while every reader of this file -- including an external
            # judge -- crashed on it. Failing
            # CLOSED, with no file, is the case they all already handle.
            write_summary_file(json_out, _merged)
            print(f"  route summary written to {json_out}")
        except Exception as _e:
            # write_summary_file's message already says what state the
            # destination is in -- removed, or a stale file it could not
            # remove. Do not add a reassurance here that the code cannot keep.
            print(f"  WARNING: could not write --json-out {json_out}: "
                  f"{type(_e).__name__}: {_e}")

    from net_story import net_story_enabled, dump_net_story
    if net_story_enabled():
        try:
            dump_net_story(state, output_file or input_file)
        except Exception as _e:
            print(f"  net story dump failed: {_e}")
    from route_trace import dump as _dump_route_trace
    _dump_route_trace(state.pcb_data, output_file)

    # KICAD_DUP_TRAP=1: final verdict. Says whether the traps SURVIVED the
    # run -- a rebind swaps in a plain list and disarms them, so a bare
    # "0 hits" is only meaningful once this confirms they were still armed.
    from dup_trap import verify as _verify_dup_trap
    _verify_dup_trap(pcb_data)

    # #572 lap-authority channel: export the pre-existing-blocker hints of
    # forced-link nets THIS run still failed, so the caller's reconcile lap
    # loop can guard-filter them into --rip-existing-nets and re-lap. An
    # in-process function attribute (same lifetime discipline as the
    # finalize depth global); {} whenever this run had no oracle links or
    # every forced-link net landed.
    try:
        _flh_out = {}
        _fll_out = []
        if oracle_links and state.oracle_links_by_net:
            for _fnid in state.oracle_links_by_net:
                _fnm = (pcb_data.nets[_fnid].name
                        if _fnid in pcb_data.nets else None)
                if _fnid in (state.routed_results or {}):
                    # Landed: the caller prunes this net's links so the
                    # next lap neither re-bypasses the skip nor re-routes
                    # (duplicates) the strap.
                    if _fnm:
                        _fll_out.append(_fnm)
                    continue
                _fnames = []
                for _ev in (state.net_history.get(_fnid) or []):
                    if _ev.get('event') == 'preexisting_blockers':
                        for _bn in (_ev.get('details') or {}).get('blockers') or []:
                            if _bn not in _fnames:
                                _fnames.append(_bn)
                if _fnm and _fnames:
                    _flh_out[_fnm] = _fnames
        batch_route._forced_link_hints = _flh_out
        batch_route._forced_link_landed = _fll_out
    except Exception:
        batch_route._forced_link_hints = {}
        batch_route._forced_link_landed = []
    # #1554 lap-victim channel: the pre-existing nets this run ripped and left
    # open. Its outcome line says "reconciliation retries it", and for a main
    # pass the reconciliation does -- but a reconciliation LAP is the last
    # pass, so its own victims are handed back for the caller's next lap.
    batch_route._victims_left_open = list(_victim_retry_names)
    # #1763 open-target channel: this run's targets still open at its end,
    # each with the blockers its history named and whether it died on the
    # static box-in verdict -- what the caller's finer-grid rung reads.
    try:
        _tlo = {}
        _open1763 = (list(zip(failed_single, failed_single_ids))
                     + list(zip(open_single, open_single_ids))
                     + [(m['net_name'], m.get('net_id', -1))
                        for m in failed_multipoint])
        for _tn, _tid in _open1763:
            _tb, _tbox = [], False
            for _ev in (state.net_history.get(_tid) or []):
                _e = _ev.get('event')
                _d = _ev.get('details') or {}
                if _e == 'preexisting_blockers':
                    for _bn in _d.get('blockers') or []:
                        if _bn not in _tb:
                            _tb.append(_bn)
                elif (_e == 'boxed_in_static'
                      and _d.get('verdict') == 'boxed_in_static'):
                    _tbox = True
            _tlo[_tn] = {'boxed_in': _tbox, 'blockers': _tb}
        batch_route._targets_left_open = _tlo
    except Exception:
        batch_route._targets_left_open = {}

    # #666 scoped cap move, GUI front: hand the applier every move this run
    # applied -- the main pass's and every in-memory sub-run's, which share
    # its ledger -- with the re-weld spec the CLI builds its oracle call from.
    # The Route tab moves the live footprint, and re-welds the moves marked
    # 'applier' (no staged board was available in-run). Posted BEFORE the
    # improvement gate, so a rejected run's empty change-set withholds the
    # move together with the copper that needed it.
    if return_results and final_reconcile:
        _cap_moves_in_run666('end of run')    # none expected: no later queue
        _q666 = [m for m in (getattr(pcb_data, '_pending_cap_moves', None)
                             or [])
                 if m.get('_666_done') in ('in-run', 'none', 'applier')]
        _rd666 = locals().get('results_data')
        if _q666 and _rd666 is not None:
            from net_rescue import cap_move_reweld_spec
            _rd666['pending_cap_moves'] = cap_move_reweld_spec(
                config, pcb_data, _q666)

    # ---- IMPROVEMENT GATE (#600) -------------------------------------------
    # Never ship a board this run made WORSE. route.py may rip already-routed
    # copper from two entry points -- the in-run finalize/reconciliation
    # (clearing a blocker, placing a plane tap) and --rip-existing-nets retry
    # rounds -- and a rip whose restore is refused leaves that net broken. The
    # damage was reported honestly and the board written anyway: in the
    # sets-21-27 wave that was the largest single source of lost connectivity,
    # bigger than routing failure (bms_sensor turned a 3-pad problem into a
    # 20-pad one; spartan6_4layer lost 20 nets all of their copper). Detection
    # was never the missing half -- ROLLBACK was.
    #
    # It runs HERE, at the very end, on the WRITTEN file: that is the run's
    # true final artifact, after the finalize AND every reconciliation lap, so
    # one check covers both rip entry points instead of chasing each. It is
    # also why this is not a route.py main() post-pass -- inside batch_route
    # it is on the shared engine path, and the verdict reaches the GUI too.
    #
    # BOTH fronts measure AND revert, by the same verdict. The two reverts are
    # spelled differently only because the artifact is: the file front rewrites
    # the output as the input board, and the GUI front returns an EMPTY
    # change-set. No pcbnew surgery is involved on either -- the GUI applier
    # runs AFTER batch_route returns, so withholding the change-set is a true
    # rollback, not an un-apply.
    #
    # Only the run that OWNS the artifact gates. Every nested batch_route --
    # the reconciliation sub-run, the plane finalize's reconnects -- carries
    # final_reconcile=False, and a nested verdict is both meaningless (it
    # measures one slice of the board) and actively misleading (it would print
    # a REVERT notice for a sub-run whose caller is still working). The CLI
    # sub-run is additionally in-place (input == output), which the file branch
    # excludes anyway; the GUI sub-run is not, which is how this surfaced.
    #
    # A board with no input copper cannot regress -- there is nothing yet to
    # break -- so the first (and usually largest) route step of a chain pays
    # nothing for the gate, and only the later steps, which are exactly where
    # the rips live, are measured.
    _gate_report = None
    if _gate_ok:
        try:
            from improvement_gate import (net_connectivity_map,
                                          compare_connectivity, gate_verdict,
                                          format_report, entry_joins,
                                          excluded_plane_attribution)
            _before_pcb, _before_map = _gate_before()
            if return_results:
                # The board the GUI applier will produce (_gui_write_model):
                # a broken net must not grade connected on orphan copper.
                from plane_fill_model import CopperView
                _after_s, _after_v = _gui_write_model(results_data)
                _after_map = net_connectivity_map(
                    CopperView(pcb_data,
                               [s for _l in _after_s.values() for s in _l],
                               [v for _l in _after_v.values() for v in _l]),
                    reuse=(_before_pcb, _before_map))
                _name_of = (lambda nid: (pcb_data.nets[nid].name
                                         if nid in pcb_data.nets
                                         else f"Net {nid}"))
            else:
                from kicad_parser import parse_kicad_pcb as _pk600
                _after_pcb = _pk600(output_file)
                _after_map = net_connectivity_map(
                    _after_pcb, reuse=(_before_pcb, _before_map))
                _name_of = (lambda nid: (_after_pcb.nets[nid].name
                                         if nid in _after_pcb.nets
                                         else f"Net {nid}"))
            # --defer-audits: each audited pour's open pads on the input
            # board, for the last step's pour-cut audit -- this map's reading.
            if _deferring and _pour_audit is not None:
                _bn600 = {_nn.name: _ni for _ni, _nn in (
                    pcb_data if return_results else _before_pcb).nets.items()}
                for _pn in _pour_audit[0]:
                    _pe = _before_map.get(_bn600.get(_pn))
                    if _pe is not None and _pn not in _pour_base:
                        _pour_base_new[_pn] = int(_pe[1])
            # The pour nets, for gate_verdict's pour-trade tie rule.
            _zone_ids600 = {z.net_id for z in pour_zones(
                pcb_data.zones if return_results else _after_pcb.zones)}
            _cmp = compare_connectivity(_before_map, _after_map, _name_of,
                                        zone_net_ids=_zone_ids600)
            _verdict = gate_verdict(_cmp)
            # A rejection that rests on a pour net is checked on KiCad's
            # exact fill of both boards first: the raster can join fill
            # islands KiCad's refill splits, so its "connected before" may be
            # a pour KiCad never saw whole (one retry: GND split on its
            # input by KiCad, whole by the raster, so the run read as trading
            # GND for /P0.17 when it had only connected /P0.17). Only a
            # rejection pays the two refills -- the raster's error here runs
            # one way, crediting a pour KiCad splits.
            _zhit600 = sorted(
                {_name_of(i) for i in _zone_ids600
                 if i in _before_map and i in _after_map
                 and (_after_map[i][1] > _before_map[i][1]
                      or (entry_joins(_after_map[i]) or 0)
                      > (entry_joins(_before_map[i]) or 0)
                      or (_before_map[i][0] and not _after_map[i][0]))})
            # The same error the other way round (#1619, #1620): a pour net
            # the run's final re-grade read OPEN on KiCad's fill (or on the
            # oracle's verdict, #1339) while this raster credits it. The
            # raster pours onto a pad KiCad's thermal relief or a foreign
            # class's clearance keeps the fill off, so a stub or tap this run
            # removed read as no loss: the gate accepted with "lost []" while
            # the end-of-run summary named the net broken. Those nets are
            # graded on KiCad's exact fill of both boards too, whatever the
            # verdict -- and, with them, every pour net the raster grades
            # worse, since the verdict may turn.
            _rg600 = _FINAL_REGRADE[0] or {}
            _rg_broken600 = (set(_rg600.get('failed_single') or ())
                             | set(_rg600.get('open_single') or ())
                             | {d.get('net_name') for d in
                                (_rg600.get('failed_multipoint') or ())})
            _dis600 = sorted(
                {_name_of(i) for i in _zone_ids600
                 if i in _before_map and i in _after_map
                 and _after_map[i][0] and _name_of(i) in _rg_broken600})
            _need600 = sorted(set(_dis600) | (
                set(_zhit600) if (_dis600 or _verdict == 'reject') else set()))
            if _need600:
                _ex600 = _exact_gate_pours(
                    _need600, return_results, input_file, output_file,
                    locals().get('_before_pcb'), locals().get('_after_pcb'),
                    stage_board_fn,
                    lambda: _stage_change_set666('Improvement gate (GUI)'),
                    _drop_staged666)
                _id600 = {_name_of(i): i for i in _zone_ids600}
                for _nm600, (_b600, _a600) in _ex600.items():
                    _before_map[_id600[_nm600]] = _b600
                    _after_map[_id600[_nm600]] = _a600
                if _ex600:
                    print(f"  Improvement gate: pour net(s) "
                          f"{', '.join(sorted(_ex600))} graded on KiCad's "
                          f"exact fill of both boards")
                # No refill to be had (no KiCad python, a multi-outline
                # board): a disagreeing net the re-grade charges to THIS run
                # (connected on the input, broken now) takes the re-grade's
                # reading, so the gate and the summary say the same thing.
                _rg_pads600 = {d.get('net_name'): len(d.get('failed_pads') or ())
                               for d in (_rg600.get('failed_multipoint') or ())}
                _taken600 = [n for n in _dis600 if n not in _ex600
                             and n in set(_rg600.get('broken_by_run') or ())]
                for _nm600 in _taken600:
                    _after_map[_id600[_nm600]] = (
                        False, max(1, _rg_pads600.get(_nm600) or 0,
                                   _after_map[_id600[_nm600]][1]),
                        max(1, entry_joins(_after_map[_id600[_nm600]]) or 0))
                if _taken600:
                    print(f"  Improvement gate: pour net(s) "
                          f"{', '.join(_taken600)} graded as the final "
                          f"re-grade reads them (broken by this run; no "
                          f"KiCad refill to grade both boards on)")
                if _ex600 or _taken600:
                    _cmp = compare_connectivity(_before_map, _after_map,
                                                _name_of,
                                                zone_net_ids=_zone_ids600)
                    _verdict = gate_verdict(_cmp)
            # #1114: zone nets the finalize excluded BY PLAN (outside
            # --nets) were never repaired before this grade.
            try:
                _xpl = excluded_plane_attribution(
                    _before_map, _after_map, _name_of,
                    summary.get('finalize_excluded_nets'))
            except Exception:              # noqa: BLE001 -- a label, not the gate
                _xpl = {'nets': [], 'alone': False}
            if _xpl['nets']:
                _cmp['excluded_plane_nets'] = _xpl['nets']
                _cmp['rejected_on_excluded_plane_nets_alone'] = (
                    _verdict == 'reject' and _xpl['alone'])
            if _cmp.get('rejected_on_excluded_plane_nets_alone'):
                _why = ("The verdict rests ALONE on zone net(s) "
                        f"{', '.join(_xpl['nets'])}: this run's copper cut "
                        "the pour, and they are outside --nets, so the in-run "
                        "plane finalize excluded them BY PLAN and nothing "
                        "repaired the cut. Re-run with them in --nets -- the "
                        "finalize then repairs the pour before this gate "
                        "grades it -- or set KICAD_IMPROVEMENT_GATE=0 and "
                        "repair them in a later route step that carries them.")
            else:
                _why = ("This run did not fail to execute -- it ran and was "
                        "REJECTED, so re-running it with MORE rip authority "
                        "cannot help: change the approach (thinner track / "
                        "finer grid / different layers), or accept the open "
                        "nets and report them. See docs/rip-up-reroute.md "
                        "'Improvement gate'. KICAD_IMPROVEMENT_GATE=0 ships "
                        "the regression instead.")
            if _verdict == 'reject' and return_results:
                # Withhold the change-set: the applier has not touched the
                # live board yet, so an empty result IS the rollback. Keep
                # the diagnostics (blockers / open pad pairs) -- they are
                # why the caller asked -- and the gate report itself.
                _keep6 = {k: results_data.get(k) or []
                          for k in ('blockers', 'pad_pairs_open',
                                    'boxed_in', 'fanout_dropped')}
                results_data = _empty_results_data()
                results_data.update(_keep6)
                _action = ("DISCARDED this run's changes (nothing is applied "
                           "to the board; the pre-rip board is the better "
                           "artifact). " + _why)
            elif _verdict == 'reject':
                # Restore the input board. Passing it through keeps the chain
                # intact (the next step still has a board) instead of failing
                # the run and stranding the pipeline.
                #
                # copy_board, NOT a bare .kicad_pcb copy: the SIBLINGS have to
                # travel with it (#441). The rejected run may already have
                # stamped its own .kicad_pro DRC floor next to the output, and
                # leaving that beside a reverted board is precisely the
                # stranded-project trap -- the next step would resolve floors
                # from a project describing copper that is no longer there.
                if (input_file.endswith('.kicad_pcb')
                        and output_file.endswith('.kicad_pcb')):
                    from copy_board import copy_board as _cb600
                    _cb600(input_file, output_file)
                else:
                    from pcb_io_utils import passthrough_copy as _pt600
                    _pt600(input_file, output_file)
                batch_route._improvement_gate_reverted = True
                _action = (f"REVERTED {output_file} to the input board (the "
                           f"pre-rip board is the better artifact). " + _why)
            else:
                _action = ("shipped (the run connected at least as many nets "
                           "as it broke)")
            _gate_report = dict(_cmp, verdict=_verdict)
            if _cmp['lost'] or _verdict == 'reject':
                print("\n" + RED + format_report(_cmp, _verdict, _action)
                      + RESET)
            # #1807: this step's trade against the earlier steps' recorded
            # ones -- a retry that breaks what the step before it connected
            # (or runs a trade already rejected) is a RIP CYCLE -- and the
            # new record for the step boundary to persist, a rejected step's
            # too: its board reverts, but what it tried is news to the next.
            try:
                from improvement_gate import (lap_entry, lap_history,
                                              rip_cycle, format_rip_cycle,
                                              note_lap_history,
                                              trim_lap_history)
                from protected_nets import _pcb_data_namespace as _ns1807
                _att1807: Dict[str, List[str]] = {}
                for _sm in [_s for _s in _SUMMARY_SINK
                            if not _s.get('put_back')] + [summary]:
                    for _vn, _an in ((_sm or {}).get('rip_attackers')
                                     or {}).items():
                        for _x in _an or ():
                            if _x not in _att1807.setdefault(_vn, []):
                                _att1807[_vn].append(_x)
                _hist1807 = lap_history(_ns1807(pcb_data, input_file))
                _cyc1807 = rip_cycle(_hist1807, _cmp, _att1807)
                if _cyc1807:
                    _gate_report['rip_cycle'] = _cyc1807
                    print(RED + format_rip_cycle(_cyc1807) + RESET)
                _ent1807 = lap_entry(_cmp, _verdict, _att1807)
                note_lap_history(trim_lap_history(_hist1807 + [_ent1807])
                                 if _ent1807 else None)
            except Exception as _e1807:     # noqa: BLE001 -- a report
                print(f"  (rip-cycle record skipped: {_e1807})")
            print(f"JSON_IMPROVEMENT_GATE: {json.dumps(_gate_report)}")
            if return_results:
                results_data['improvement_gate'] = _gate_report
        except Exception as _ge:
            # A gate that crashes must not take the run's board with it.
            print(f"  (improvement gate skipped: {_ge})")

    # #1173: --json-out was written above, before the gate, so a reverted
    # run's file described copper that is not on the board (and carried no
    # verdict at all). Publish it again with the verdict; after a revert it
    # says the shipped board is the input and that its tallies are the
    # rejected attempt's. The GUI front gets the same report in results_data.
    if json_out and _json_doc1173 is not None and _gate_report is not None:
        try:
            from route_summary import write_summary_file, apply_improvement_gate
            # Through the JSON round trip, as merge_route_summaries reads it
            # back from the printed JSON_IMPROVEMENT_GATE line.
            apply_improvement_gate(_json_doc1173,
                                   json.loads(json.dumps(_gate_report)))
            if _gate_report.get('verdict') == 'reject':
                # the shipped board is the input: what it owed, it still owes
                if _json_doc1173.get('deferred_audits_run'):
                    _json_doc1173['deferred_audits_run']['still_owed'] = list(
                        _owed['audits'])
                if _json_doc1173.get('deferred_audits'):
                    _json_doc1173['deferred_audits']['reverted'] = True
            write_summary_file(json_out, _json_doc1173)
        except Exception as _e:
            print(f"  WARNING: could not add the improvement gate to "
                  f"--json-out {json_out}: {type(_e).__name__}: {_e}")

    # ONE compact authoritative line per outermost run, CLI and GUI alike.
    # The big JSON_SUMMARY lines are 6-20KB each with scope semantics the log
    # itself has to warn about; this one is the merged tally in <1KB.
    # `final_reconcile` is True only on the outermost call (every sub-run --
    # plane finalize, end-of-run reconcile -- passes False, the #562 recursion
    # guard), so nested passes never emit a second MIN line. Deliberately the
    # LAST thing printed: after the reconcile block, so it carries the merged
    # tally, and after the improvement gate, so it describes the copper that
    # is actually on the board -- a rejected run says so here, because its
    # tallies describe a board that was reverted. It is the last line
    # batch_route prints, NOT the last line of a run: main()'s .kicad_pro
    # DRC-floor writeback reports after this, so read the log for the line,
    # do not tail it.
    # --defer-audits: the record for the step boundary to persist. A reverted
    # step ships its input board, record included, so it leaves that alone.
    _reverted_da = bool(_gate_report
                        and _gate_report.get('verdict') == 'reject')
    if _reverted_da and _owed_doc is not None:
        # the audits it ran read a board that does not ship
        _owed_doc['still_owed'] = list(_owed['audits'])
        print(f"{YELLOW}  Deferred audits: this step was reverted, so what "
              f"earlier steps deferred is still owed{RESET}")
    if _deferred and not _reverted_da:
        if 'pour_cuts' in _deferred:
            # no gate ran (a board with no input copper, the gate off): the
            # same reading, taken here
            try:
                from pour_guard import open_pads_by_net
                _pour_base_new.update(open_pads_by_net(
                    pcb_data, _pour_audit[1],
                    [n for n in _pour_audit[0]
                     if n not in _pour_base and n not in _pour_base_new]))
            except Exception as _pbe:                           # noqa: BLE001
                print(f"  WARNING: a deferred pour's input reading was not "
                      f"taken ({type(_pbe).__name__}: {_pbe})")
        _da.note(_da.merged(_owed, _deferred, _defer_nets, _pour_base_new,
                            _tap_own1896))
    elif (_owed and not _deferring and not _reverted_da
          and not [a for a in _owed['audits'] if a not in _owed_ran]):
        _da.note({})

    if final_reconcile:
        _emit_summary_min(_gate_report, pour_cuts=_pour_cuts,
                          pad_contacts=_pad_contacts_left,
                          pad_grazes=_pad_grazes_left,
                          forced_contacts=_forced_left, mask_openings=_in_mask_left,
                          deferred_audits=_deferred,
                          deferred_owed=(_owed_doc or {}).get('still_owed'))

    if return_results:
        return successful, failed, total_time, results_data
    return successful, failed, total_time

if __name__ == "__main__":
    import argparse
    # Windows consoles default to cp1252, which can't encode the non-ASCII glyphs
    # some log lines use (arrows in bus order, Ohm in impedance, the fab-floor
    # warning sign); reconfigure stdout/stderr to UTF-8 so a print never crashes
    # the run (issue #152).
    from console_encoding import enable_utf8_console
    enable_utf8_console()
    # CMD/EXIT self-echo (run-3 B1). CLI-`__main__`-only by construction: the
    # GUI imports batch_route and never runs this block.
    #
    # Caveat this banner cannot escape: an EXTERNAL kill (a harness timeout, and
    # on Windows TerminateProcess in particular) skips `atexit`, so the promised
    # EXIT= line never arrives. The tool has no self-budget to fall back on --
    # deliberately, since no result it produces may depend on a wall clock -- so
    # a harness that kills this process owns that gap. The gap the banner does
    # close: a tool's own CMD: line is what a replay pastes, which was
    # unsatisfiable for a routing lap -- run 11 hand-wrote replay scripts
    # instead.
    #
    # NOT under --capabilities, whose whole stdout is ONE JSON document a
    # consumer does `json.loads()` on (see the block near parse_args). A `CMD:`
    # line ahead of it is a JSONDecodeError at char 0, which is a broken API
    # rather than a noisy log. Raw argv, because the flag is answered before
    # argparse runs -- the banner has to be decided before then too.
    if '--capabilities' not in sys.argv[1:]:
        import cli_banner
        cli_banner.install(run_started=_RUN_T0)
    from redo_record import record_invocation
    record_invocation()  # stress-test redo manifest (#132); no-op unless REDO_MANIFEST set

    parser = argparse.ArgumentParser(
        description="Batch PCB Router - Routes single-ended nets using Rust-accelerated A*. For differential pairs, use route_diff.py.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Wildcard patterns supported:
  "Net-(U2A-DATA_*)"  - matches Net-(U2A-DATA_0), Net-(U2A-DATA_1), etc.
  "Net-(*CLK*)"       - matches any net containing CLK

Examples:
  python3 py_router/route.py fanout_starting_point.kicad_pcb routed.kicad_pcb "Net-(U2A-DATA_*)"
  python3 py_router/route.py input.kicad_pcb output.kicad_pcb "Net-(U2A-DATA_*)" --ordering mps

For differential pair routing, use route_diff.py:
  python3 py_router/route_diff.py input.kicad_pcb output.kicad_pcb --nets "*lvds*"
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
    parser.add_argument("--component", "-C", nargs="+", metavar="REF",
                        help="Route all nets connected to these components (e.g., U1, or U3 U4 'J1*'). "
                             "fnmatch globs allowed; a bare reference is exact, so U1 does not "
                             "match U10. Excludes GND/VCC/VDD unless net patterns also specified.")
    parser.add_argument("--group", metavar="BLOCK",
                        help="Route only the nets of one PLACEMENT BLOCK "
                             "(#459), e.g. 'decap:U3' or a sheet block. The "
                             "N-part generalization of --component; composes "
                             "with net patterns the same way (patterns given -> "
                             "intersect). Use --group-by to choose how blocks "
                             "are derived, and --list-groups to see them.")
    parser.add_argument("--group-by", default="auto", metavar="SOURCES",
                        help="How to derive placement blocks for --group: comma "
                             "list of kicad, sheet, netprefix, decap; 'auto' = "
                             "kicad,sheet (default: auto)")
    parser.add_argument("--group-scope", default=None,
                        choices=("touching", "internal"),
                        help="Which of a block's nets to act on: 'touching' = "
                             "any pad in the block, including its interface to "
                             "the rest of the board (what --component means); "
                             "'internal' = every pad inside the block. A "
                             "schematic sheet is 60-70%% internal; a decap block "
                             "is 0%% internal, so 'touching' is the only useful "
                             "reading there. DEFAULT DEPENDS ON THE OPERATION: "
                             "'touching' when routing (route the block's "
                             "interface too), 'internal' with --undo -- because "
                             "a block's touching set includes GND/VCC, so an "
                             "undo at 'touching' would strip those nets' copper "
                             "across the WHOLE board, not just this block")
    parser.add_argument("--list-groups", action="store_true",
                        help="List the placement blocks --group-by would derive, "
                             "with their net counts, and exit")
    parser.add_argument("--preview", action="store_true",
                        help="Route, report exactly what WOULD change, and write "
                             "no output file. The engine already supports this; "
                             "this exposes it on the CLI.")
    parser.add_argument("--preview-png", metavar="FILE",
                        help="With --preview, also render the board with the "
                             "proposed copper highlighted (needs Pillow)")
    parser.add_argument("--undo", action="store_true",
                        help="Remove the scoped nets' routed copper instead of "
                             "routing them, putting them back to unrouted. "
                             "Refuses KiCad-locked copper. Does NOT invert pad "
                             "swaps -- see the printed report.")
    # Ordering and strategy options
    # (retired_flags: a recorded chain may say --ordering bus)
    parser.add_argument("--ordering", "-o", choices=["inside_out", "mps", "original", retired_flags.BUS_ORDERING],
                        metavar="{inside_out,mps,original}", default=defaults.DEFAULT_ORDERING_STRATEGY,
                        help="Net ordering strategy: mps (default, crossing conflicts), inside_out, or original")
    parser.add_argument("--direction", "-d", choices=["forward", "backward"],
                        default=None,
                        help="Direction search order for each net route")
    # #381 D9: accept the singular --no-bga-zone spelling too (the plane/fanout
    # scripts spell it singular); same nargs='*' dest -- additive, plural kept.
    parser.add_argument("--via-span", nargs=2, default=None, metavar=("TOP", "BOTTOM"),
                        help="Lay vias that join only this run of neighbouring copper "
                             "layers (e.g. F.Cu In1.Cu: micro vias; In1.Cu In6.Cu on "
                             "an 8-layer board: buried vias), and route on those layers "
                             "only. Only copper on those layers, and drilled pads, "
                             "blocks a via site. Default: through vias (#1842)")
    parser.add_argument("--via-span-escape", choices=("route", "only"), default=None,
                        help="With --via-span: first lay an escape -- a via of the span "
                             "and a short track -- at each surface pad of the selected "
                             "nets, then route ('route'), or lay the escapes and route "
                             "nothing ('only'), leaving the nets for the next "
                             "sub-stack's step")
    parser.add_argument("--via-span-type", choices=("micro", "blind", "buried"),
                        default=None,
                        help="The via type written for --via-span (default: micro for "
                             "two neighbouring layers one of which is an outer layer, "
                             "blind for a longer span reaching one outer layer, buried "
                             "otherwise)")
    parser.add_argument("--no-bga-zones", "--no-bga-zone", nargs="*", default=None,
                        help="Disable BGA exclusion zones. No args = disable all. With component refs (e.g., U1 U3) = disable only those.")
    parser.add_argument("--rip-existing-nets", nargs="+", default=None,
                        metavar="PATTERN",
                        help="Net name patterns of PRE-EXISTING routed nets that may be "
                             "ripped up and re-routed when they block a net being routed "
                             "(e.g. on a board routed by a previous run). Use '*' to allow "
                             "any non-plane net. Without this flag, small pre-existing nets "
                             "are still rip candidates (unprotected, unlocked, not "
                             "zone-backed, not '!'-negated in --nets, <= 30 segments and "
                             "<= 6 vias), custody-backed: a ripped net is rerouted this run "
                             "or restored, or at least keeps its escape stub "
                             "(KICAD_RIP_PREEXISTING=0 disables); and the in-run plane "
                             "finalize's pad repair may rip a signal net blocking a tap "
                             "(KICAD_FINALIZE_RIP=0 disables). Protected and KiCad-locked "
                             "copper is never ripped.")
    parser.add_argument("--force-reroute", action="store_true",
                        help="Rip and re-route from scratch every net selected by "
                             "--nets, even if already fully connected (#515's "
                             "manual recipe, automated; PR #533). Requires an "
                             "explicit --nets scope. Protected nets (length-matched "
                             "groups, routed diff pairs) are skipped unless named "
                             "EXACTLY in --nets; KiCad-locked copper is never "
                             "ripped; plane (zone-owning) nets are skipped -- use "
                             "route_planes for those. If the re-route fails "
                             "outright, the original copper is restored.")
    parser.add_argument("--layers", "-l", nargs="+",
                        default=None,
                        help="Routing layers to use (default: all of the board's "
                             "copper layers)")

    # Track and via geometry
    parser.add_argument("--track-width", type=float, default=None,
                        help="Track width in mm. Default: the board's Default net-class "
                             f"track_width (sibling .kicad_pro), else {defaults.TRACK_WIDTH}. "
                             "Ignored if --impedance is specified.")
    parser.add_argument("--class-track-widths", action="store_true",
                        help="With --track-width: route each net of a non-Default net "
                             "class (.kicad_pro, .kicad_dru track_width rules) at its "
                             "OWN class width, as when --track-width is omitted; "
                             "--track-width then sizes the Default class only, and a "
                             "power net with a class width of its own routes at the "
                             "wider of it and --power-nets-widths. Kept through rip-up "
                             "and reroute. No effect with --impedance.")
    parser.add_argument("--impedance", type=float, default=None,
                        help="Target single-ended impedance in ohms (e.g., 50). Calculates track width per layer from board stackup.")
    parser.add_argument("--impedance-declare-only", action="store_true",
                        help="With --impedance: RECORD the target ohms for these nets in the "
                             "project (net_impedance, declare_only) and change NOTHING "
                             "else -- the nets route as without --impedance, at the "
                             "project's own widths. check_impedance.py then grades the "
                             "shipped copper against the ohms; a later step never "
                             "recomputes widths from such a record (#1630). For a "
                             "net class the project sized itself.")
    parser.add_argument("--coplanar-gap", type=float, default=defaults.COPLANAR_GAP,
                        help="Declare that impedance-controlled traces run through a "
                             "ground pour on their OWN layer, this far (mm, trace edge "
                             "to pour edge) from it. Outer layers then use the "
                             "coplanar-waveguide-over-ground model instead of microstrip, "
                             "which gives a NARROWER trace for the same target ohms. "
                             "The pour does not exist yet at route time, so this is a "
                             "DECLARATION: pour the plane layers with a matching "
                             "'route_planes --zone-clearance', then verify with "
                             "'check_impedance.py --coplanar-gap'. Requires --impedance.")
    parser.add_argument("--coplanar-nets", nargs="+", default=None, metavar="PATTERN",
                        help="Limit --coplanar-gap to these nets (fnmatch patterns). "
                             "Omitted: every net in this call is treated as coplanar. "
                             "Given: only matching nets get CPW widths; the rest stay "
                             "microstrip.")
    parser.add_argument("--clearance", type=float, default=None,
                        help="Copper clearance of the DEFAULT net class for this run, in mm. "
                             "Nets in other classes route at their own class clearance "
                             "(pairwise max, as KiCad does). When OMITTED, the board's Default "
                             f"class from the sibling .kicad_pro, else {defaults.CLEARANCE}. "
                             "To cap EVERY class at one value (the old #439 behaviour) pass "
                             "--clearance-ceiling. Use --net-clearances <json> for explicit "
                             "per-net values.")
    parser.add_argument("--via-size", type=float, default=None,
                        help="Via outer diameter in mm. Default: the board's Default net-class "
                             f"via_diameter (sibling .kicad_pro), else {defaults.VIA_SIZE}.")
    parser.add_argument("--via-drill", type=float, default=None,
                        help="Via drill size in mm. Default: the board's Default net-class "
                             f"via_drill (sibling .kicad_pro), else {defaults.VIA_DRILL}.")
    parser.add_argument("--net-clearances", metavar="JSON", default=None,
                        help="Explicit override for the cross-class clearance map: a JSON object "
                             "mapping net name -> that net's net-class clearance in mm. When OMITTED, "
                             "the map is AUTO-READ from the sibling .kicad_pro's non-Default "
                             "netclasses (all-Default boards -> empty -> inert). Every pre-placed AND "
                             "in-run via/pad/segment obstacle of a different class is priced at "
                             "max(this call's routing floor, that obstacle net's own clearance) so a "
                             "foreign higher-clearance net (POWER_HI 0.25 while routing a Default "
                             "0.15 group) is not under-blocked (cross-class via-via/DRC). The GUI "
                             "derives the same map from the board's live net classes.")

    # Power net routing options
    parser.add_argument("--power-nets", nargs="*", default=[],
                        help="Glob patterns for power nets (e.g., '*GND*' '*VCC*'). Must pair with --power-nets-widths.")
    parser.add_argument("--power-nets-widths", nargs="*", type=float, default=[],
                        help="Track widths in mm for each power-net pattern (must match --power-nets length)")
    parser.add_argument("--no-power-tap-neckdown", action="store_true",
                        help="Disable neck-down retry of failed power-net tap edges (issue #72): by default a "
                             "wide tap that cannot fit is re-routed at the layer's default width near the pad")
    parser.add_argument("--capabilities", action="store_true",
                        help="Print this clone's module and flag inventory as JSON and "
                             "exit. A consumer that pins a KRT clone can only check that "
                             "route.py exists as a file, which passes for a clone on the "
                             "wrong branch or missing the module its chain needs -- the "
                             "run then prints green while describing an engine the repo "
                             "does not pin. See krt_capabilities.py --require.")
    parser.add_argument("--json-out", metavar="FILE", default=None,
                        help="Also write the run's JSON_SUMMARY to FILE. This is the MERGED "
                             "tally: when the end-of-run reconciliation fires, route.py emits a "
                             "SECOND, reconcile-subset-scoped summary to stdout, and scraping "
                             "either one alone is wrong -- the first counts every recovery as a "
                             "failure, the second narrows the whole-board pad-pair denominator to "
                             "the retried subset. Prefer this over parsing stdout.")
    parser.add_argument("--neckdown-length", type=float, default=defaults.NECKDOWN_LENGTH,
                        help="Length in mm of the pad-entry zone at each pad end of a neck-down route: there the "
                             "track is laid at the power width capped at the pad's short side where it fits, and "
                             "narrowed only where it does not (#1318); beyond it the track returns to the power "
                             "width where clearance allows (default: 2.5)")
    parser.add_argument("--neckdown-taper-length", type=float, default=defaults.NECKDOWN_TAPER_LENGTH,
                        help="Length in mm of the stepped narrow-to-wide width taper on neck-down tap routes "
                             "(0 = abrupt width change, default: 0.5)")

    # Router algorithm parameters
    parser.add_argument("--grid-step", type=float, default=defaults.GRID_STEP,
                        help=f"Grid resolution in mm (default: {defaults.GRID_STEP})")
    parser.add_argument("--via-cost", type=int, default=defaults.VIA_COST,
                        help=f"Penalty for placing a via, in 0.1mm grid steps (default: {defaults.VIA_COST} = {defaults.VIA_COST * 0.1:g}mm of path; mm-equivalent at any --grid-step)")
    parser.add_argument("--via-proximity-cost", type=int, default=defaults.VIA_PROXIMITY_COST,
                        help=f"Via cost multiplier in stub/BGA proximity zones (default: {defaults.VIA_PROXIMITY_COST}, 0=no extra cost)")
    parser.add_argument("--max-iterations", type=int, default=defaults.MAX_ITERATIONS,
                        help=f"Max A* iterations before giving up (default: {defaults.MAX_ITERATIONS})")
    parser.add_argument("--max-probe-iterations", type=int, default=defaults.MAX_PROBE_ITERATIONS,
                        help="Max iterations for quick probe phase per direction (default: 5000)")
    parser.add_argument("--heuristic-weight", type=float, default=defaults.HEURISTIC_WEIGHT,
                        help=f"A* heuristic weight, higher=faster but less optimal (default: {defaults.HEURISTIC_WEIGHT})")
    parser.add_argument("--turn-cost", type=int, default=defaults.TURN_COST,
                        help=f"Penalty for direction changes, encourages straighter paths (default: {defaults.TURN_COST})")
    parser.add_argument("--direction-preference-cost", type=int, default=defaults.DIRECTION_PREFERENCE_COST,
                        help=f"Penalty for non-preferred layer direction, 0=disabled (default: {defaults.DIRECTION_PREFERENCE_COST})")
    retired_flags.add_bus_mode(parser)
    parser.add_argument("--guide-corridor", action="store_true",
                        help="Steer routed nets along a guide polyline drawn on a User layer (issue #7)")
    parser.add_argument("--guide-corridor-layer", type=str, default=defaults.GUIDE_CORRIDOR_LAYER,
                        help=f"User layer the guide polyline is drawn on (default: {defaults.GUIDE_CORRIDOR_LAYER})")
    parser.add_argument("--guide-corridor-spacing", type=float, default=defaults.GUIDE_CORRIDOR_SPACING,
                        help=f"Max mm between waypoints; 0 = use only the drawn segment endpoints, "
                             f">0 subdivides long segments to follow curves more tightly (default: {defaults.GUIDE_CORRIDOR_SPACING})")
    parser.add_argument("--mask-keepouts", action=argparse.BooleanOptionalAction,
                        default=defaults.MASK_KEEPOUTS,
                        help="Keep new copper out from under F.Mask/B.Mask artwork and footprint "
                             "mask shapes on the same side (pad openings excepted), and out of the "
                             "mask openings of other nets' pads where a net has another way; "
                             "--no-mask-keepouts routes through both "
                             f"(default: {'on' if defaults.MASK_KEEPOUTS else 'off'})")
    parser.add_argument("--keepout", action="store_true",
                        help="Keep routed tracks out of one or more polygons drawn on a User layer (issue #27)")
    parser.add_argument("--keepout-layer", type=str, default=defaults.KEEPOUT_LAYER,
                        help=f"User layer the keepout polygons are drawn on (default: {defaults.KEEPOUT_LAYER})")
    parser.add_argument("--proximity-heuristic-factor", type=float,
                        default=defaults.PROXIMITY_HEURISTIC_FACTOR,
                        help=f"Factor for proximity heuristic estimation (default: {defaults.PROXIMITY_HEURISTIC_FACTOR}, higher=faster but may find suboptimal paths)")

    # Stub proximity penalty
    parser.add_argument("--stub-proximity-radius", type=float, default=defaults.STUB_PROXIMITY_RADIUS,
                        help=f"Radius around stubs to penalize routing in mm (default: {defaults.STUB_PROXIMITY_RADIUS})")
    parser.add_argument("--stub-proximity-cost", type=float, default=defaults.STUB_PROXIMITY_COST,
                        help=f"Cost penalty near stubs in mm equivalent (default: {defaults.STUB_PROXIMITY_COST})")

    # BGA proximity penalty
    parser.add_argument("--bga-proximity-radius", type=float, default=defaults.BGA_PROXIMITY_RADIUS,
                        help="Radius around BGA edges to penalize routing in mm (default: 7.0)")
    parser.add_argument("--bga-proximity-cost", type=float, default=defaults.BGA_PROXIMITY_COST,
                        help="Cost penalty near BGA edges in mm equivalent (default: 0.2)")

    # Track proximity penalty (same layer only)
    parser.add_argument("--track-proximity-distance", type=float, default=defaults.TRACK_PROXIMITY_DISTANCE,
                        help=f"Radius around routed tracks in mm, same layer only (0 = disabled, default: {defaults.TRACK_PROXIMITY_DISTANCE})")
    parser.add_argument("--track-proximity-cost", type=float, default=defaults.TRACK_PROXIMITY_COST,
                        help=f"Cost penalty near routed tracks (0 = disabled, default: {defaults.TRACK_PROXIMITY_COST})")

    # Pairwise keep-away between net groups (#1146)
    parser.add_argument("--keep-away", nargs="+", action="extend", metavar="AGG:VICTIM:GAP",
                        help="Soft keep-away between two net groups, repeatable: while a net "
                             "of one side routes, its track costs --keep-away-cost per cell "
                             "where it would sit closer than GAP mm (edge to edge, same layer) "
                             "to copper of the other side: pads, tracks, vias and pours (a "
                             "pour's band from its zone outline). AGG:VICTIM:GAP:adjacent "
                             "also prices the other side's copper on the copper layers next "
                             "to the routed one, in plan view. Each side is comma-separated net "
                             "patterns as in --nets and/or net classes as class=NAME, e.g. "
                             "'CLK*,/I2C_*:/AUDIO_*:0.5' or 'class=Digital:class=Audio:0.5'. "
                             "Nets of one side route against each other at the normal "
                             "clearance. GAP is at most 10 mm; rules are split on spaces, "
                             "so write a space inside a name as '?'. The "
                             "run reports per net the length left inside a band, and what "
                             "it did not measure (JSON_SUMMARY keep_away).")
    parser.add_argument("--keep-away-free", type=float, default=defaults.KEEP_AWAY_FREE,
                        help=f"Within this many mm of the routed net's own pads the keep-away "
                             f"band is not priced, so a pin can leave a package whose other "
                             f"pins belong to the other group (default: {defaults.KEEP_AWAY_FREE})")
    parser.add_argument("--keep-away-cost", type=float, default=defaults.KEEP_AWAY_COST,
                        help=f"Cost per cell inside a keep-away band, mm equivalent like the "
                             f"other proximity costs (0 = measure and report only, "
                             f"default: {defaults.KEEP_AWAY_COST})")

    # Layer swap and target swap options
    parser.add_argument("--no-stub-layer-swap", action="store_true",
                        help="Disable stub layer switching optimization (enabled by default)")
    parser.add_argument("--no-crossing-layer-check", action="store_true",
                        help="Count crossings regardless of layer overlap (by default, only same-layer crossings count)")
    parser.add_argument("--can-swap-to-top-layer", action="store_true",
                        help="Allow swapping stubs to F.Cu (top layer). Off by default due to via clearance issues.")
    parser.add_argument("--swappable-nets", nargs="+",
                        help="Glob patterns for nets that can have targets swapped (e.g., '*DATA_*')")
    parser.add_argument("--schematic-dir", default=None,
                        help="Directory containing .kicad_sch files to update with pad swaps (default: no schematic update)")
    parser.add_argument("--crossing-penalty", type=float, default=defaults.CROSSING_PENALTY,
                        help="Penalty for crossing assignments in target swap optimization (default: 1000.0)")
    parser.add_argument("--mps-reverse-rounds", action="store_true",
                        help="Reverse MPS round order: route most-conflicting groups first instead of least-conflicting")
    parser.add_argument("--mps-layer-swap", action="store_true",
                        help="Enable MPS-aware layer swaps to reduce crossing conflicts")
    parser.add_argument("--mps-segment-intersection", action="store_true",
                        help="Force MPS to use segment intersection for crossing detection (auto-enabled when no BGA chips)")
    _sm = parser.add_mutually_exclusive_group()
    _sm.add_argument("--smoothing", dest="smoothing", action="store_true", default=True,
                     help="Collapse grid-A* staircase micro-jogs into octolinear shortcuts "
                          "(#536). ON by default -- measured worth ~20 incomplete nets "
                          "across 147 corpus boards versus off.")
    _sm.add_argument("--no-smoothing", dest="smoothing", action="store_false",
                     help="Disable #536 octolinear smoothing for this step. "
                          "KICAD_SMOOTH_ROUTE=0/1 overrides either way.")
    parser.add_argument("--keep-input-copper", action="store_true",
                        help="Treat the input file's own copper as read-only: the post-route "
                             "cleanup passes (dead-end sweep, orphan islands, cycle/redundancy "
                             "prunes, graze re-bends) never remove or rewrite it, only this "
                             "run's new copper. For chained flows whose earlier stages author "
                             "copper (fanout escape stubs, hand-routed nets) that later stages "
                             "or checks must still see verbatim - including stubs of nets this "
                             "run FAILED to route. Default: off (issue #84 semantics: dead "
                             "input stubs on in-scope nets are swept).")

    # Length matching options
    parser.add_argument("--length-match-group", action="append", nargs="+", dest="length_match_groups",
                        help="Net patterns to length-match as a group (can be repeated). Use 'auto' for DRAM auto-grouping "
                             "(DDR2-5, LPDDR4/5: byte lanes plus one command/address group)")
    parser.add_argument("--length-match-tolerance", type=float, default=defaults.LENGTH_MATCH_TOLERANCE,
                        help="Acceptable length variance within group in mm (default: 0.1)")
    parser.add_argument("--meander-amplitude", type=float, default=defaults.MEANDER_AMPLITUDE,
                        help="Height of meander perpendicular to trace in mm (default: 1.0)")
    parser.add_argument("--meander-spacing", type=float, default=defaults.MEANDER_SPACING,
                        help="Centre-to-centre spacing of adjacent meander arms, in multiples of "
                             "the net's routed track width (default: 2.0 = 2W)")

    # Time matching options (alternative to length matching)
    parser.add_argument("--time-matching", action="store_true",
                        help="Match by propagation time instead of length (accounts for layer dielectric)")
    parser.add_argument("--time-match-tolerance", type=float, default=defaults.TIME_MATCH_TOLERANCE,
                        help="Acceptable time variance in picoseconds (default: 1.0)")

    # Rip-up and retry options
    parser.add_argument("--quick", nargs='?', const=1, default=0, type=int,
                        choices=(0, 1, 2), metavar='LEVEL',
                        help="Route to judge, not to ship. --quick (= 1), a "
                             "placement review's first round: the main pass "
                             "only, skipping the net rescue, the terminal "
                             "escalation, the plane finalize and the "
                             "reconciliation laps; what stays open and what "
                             "costs most names what to move "
                             "(py_tools/route_review.py). --quick 2, the seed "
                             "judge: also skip the passes that only polish "
                             "copper for shipping (cleanup, smoothing, seam "
                             "re-asks, plane fragility, late sweeps, final "
                             "re-grade), about half the time of level 1. The "
                             "board is a diagnosis, not one to ship "
                             "(JSON_SUMMARY quick)")
    parser.add_argument("--rails-only", action="store_true",
                        help="The finishing step of a chain: route nothing, "
                             "draw the power nets' tracks as wide as they fit "
                             "where they lie, up to the width asked for and a "
                             "supply's beyond it, with vias beside one that a "
                             "wide track goes through. No "
                             "track moves. Run it once, after every step that "
                             "lays copper: a later step would find less room. "
                             "The widths are the ones the route steps were "
                             "given, as the board's records hold them; "
                             "--power-nets/--power-nets-widths add to them")
    parser.add_argument("--strict-outcome", action="store_true",
                        help="Exit 4 when nets of this run ship broken (its "
                             "closing line 'Ships broken: N net(s)'), and 5 "
                             "when the improvement gate rejected the run and "
                             "the output is the input board, so that a script "
                             "under `set -e` stops there. The board is "
                             "written all the same. Without it both exit 0. "
                             "Not with --defer-audits, which leaves the "
                             "closing grade to a later step")
    parser.add_argument("--defer-audits", action="store_true",
                        help="For an INTERMEDIATE route step of a chain: "
                             "leave the end-of-run passes that only disclose "
                             "(the final re-grade of the written board, the "
                             "pour-cut audit, the pad-contact and keep-out "
                             "audits, the tap-via census) to the next route "
                             "step run WITHOUT this flag, which runs them "
                             "once over the whole board. Every pass that "
                             "changes copper still runs, and so does the "
                             "improvement gate. The step says what it "
                             "deferred (console, JSON_SUMMARY_MIN and "
                             "--json-out `deferred_audits`) and records it in "
                             "the output's .kicad_pro; never pass it to the "
                             "chain's last route step. See "
                             "docs/deferred-audits.md")
    parser.add_argument("--max-ripup", type=int, default=defaults.MAX_RIPUP,
                        help=f"Maximum blockers to rip up at once during rip-up and retry (default: {defaults.MAX_RIPUP}); 0 rips nothing, the in-run plane finalize included")
    parser.add_argument("--ripup-abandon-metric",
                        choices=list(defaults.RIPUP_ABANDON_METRIC_CHOICES),
                        default=os.environ.get('KICAD_RIPUP_ABANDON_METRIC',
                                               defaults.RIPUP_ABANDON_METRIC),
                        help="How a Phase 3 tap rip-up decides keep-retry vs abandon "
                             "(see docs/rip-up-reroute.md). Env override: "
                             f"KICAD_RIPUP_ABANDON_METRIC (default: {defaults.RIPUP_ABANDON_METRIC})")
    parser.add_argument("--ripup-blocker-select",
                        choices=list(defaults.RIPUP_BLOCKER_SELECT_CHOICES),
                        default=os.environ.get('KICAD_RIPUP_BLOCKER_SELECT',
                                               defaults.RIPUP_BLOCKER_SELECT),
                        help="Blocker SELECTION algorithm for the rip-up ladder. "
                             "'count' = historical weighted cell "
                             "count; 'near-target' = endpoint-proximity first "
                             "(the true last-mile blocker hugs the failing pad "
                             "but has few cells); 'bidir' = boost nets blocking "
                             "BOTH search directions (genuine separating walls); "
                             "'mincut' = soft-cost probe on a map clone that "
                             "reads the actual crossing set (names the true "
                             "joint cut; falls back to count order when the "
                             "wall is static copper). Default: count.")
    parser.add_argument("--net-priority", nargs='+', default=None, metavar='GLOB:N',
                        help="Per-net routing priority, NET_GLOB:N with N an integer "
                             "(default 0; a net several globs match takes the highest). "
                             "A higher N routes earlier (the ordering strategy's order "
                             "is kept within a level) and is ripped later: when a "
                             "failing net's blockers are ranked, lower-priority nets "
                             "are ripped first. Rip-up stays on for every net; "
                             "nothing is frozen. E.g. --net-priority 'CLK*:10' 'USB_*:5'")
    parser.add_argument("--routing-clearance-margin", type=float, default=defaults.ROUTING_CLEARANCE_MARGIN,
                        help=f"Diff pairs only (a pair this run routes or restores): "
                             f"multiplier on the track-to-via distance that sets the "
                             f"P/N via offset and the centerline's via keep-out "
                             f"({defaults.ROUTING_CLEARANCE_MARGIN} = minimum DRC). "
                             f"Single-ended tracks and vias do not read it.")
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
    from fix_kicad_drc_settings import add_drc_fix_args
    add_drc_fix_args(parser)

    # Vertical alignment attraction options
    parser.add_argument("--vertical-attraction-radius", type=float, default=defaults.VERTICAL_ATTRACTION_RADIUS,
                        help="Radius in mm for cross-layer track attraction (0 = disabled, default: 1.0)")
    parser.add_argument("--vertical-attraction-cost", type=float, default=defaults.VERTICAL_ATTRACTION_COST,
                        help=f"Cost bonus for aligning with tracks on other layers (0 = disabled, default: {defaults.VERTICAL_ATTRACTION_COST})")

    # Ripped route avoidance options
    parser.add_argument("--ripped-route-avoidance-radius", type=float, default=defaults.RIPPED_ROUTE_AVOIDANCE_RADIUS,
                        help=f"Radius in mm around ripped route segments/vias for soft penalty (default: {defaults.RIPPED_ROUTE_AVOIDANCE_RADIUS})")
    parser.add_argument("--ripped-route-avoidance-cost", type=float, default=defaults.RIPPED_ROUTE_AVOIDANCE_COST,
                        help=f"Soft penalty other nets pay to route through a ripped net's former corridor, reserving it for that net's reroute (the ripped net itself never pays it; 0 = disabled, default: {defaults.RIPPED_ROUTE_AVOIDANCE_COST})")

    # Layer preference options
    parser.add_argument("--layer-costs", nargs="+", type=float, default=[],
                        help="Per-layer cost multipliers (1.0-1000; default when routing 4+ layers: "
                             "1.0, but 3.0 on an inner layer whose pours cover half the board with a "
                             "ground among them and 2.5 where they are supplies' alone; else F.Cu=1.0 "
                             "and the others 3.0), "
                             "or any negative value (e.g. -1) = FORBIDDEN: the layer stays an obstacle "
                             "(its copper blocks vias) and through-vias may span it, but NO track copper "
                             "is placed on it. One value per --layers entry, in that order (another count is "
                             "refused). Example (route only F.Cu/B.Cu, "
                             "In1/In2 obstacle-only): --layers F.Cu In1.Cu In2.Cu B.Cu --layer-costs 1.0 -1 -1 3.0")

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
    parser.add_argument("--add-teardrops", action="store_true",
                        help="Add teardrop settings to all pads and vias in output file")
    parser.add_argument("--write-fill", action="store_true",
                        help="After writing the board, fill its zones with "
                             "KiCad's own ZONE_FILLER so the deliverable "
                             "carries (filled_polygon ...) blocks (#910). "
                             "Without it the board ships zone OUTLINES only, "
                             "and a grade without --refill-zones reports "
                             "plane opens that are not real. Needs KiCad's "
                             "bundled python; the sibling .kicad_pro and its "
                             "net classes are preserved.")
    parser.add_argument("--stats", action="store_true",
                        help="Collect and print A* search statistics for debugging heuristic efficiency")

    from fab_tiers import (add_fab_tier_args, fab_tier_from_args, set_default_fab_tier,
                           enforce_fab_floors, count_copper_layers_in_file)
    add_fab_tier_args(parser)
    if '--capabilities' in sys.argv[1:]:
        # Answered BEFORE parse_args, and before any board is touched:
        # `input_file` is a required positional, and "is this the engine I
        # pinned?" has to be answerable without naming a board -- a consumer
        # asks it precisely because it does not yet trust anything else this
        # clone would tell it. sys.exit rather than return: this block lives
        # directly under `if __name__ == "__main__":`, not inside a main().
        # krt_capabilities lives at the REPO root, one level above this
        # engine dir (#522 layout), so hop up before importing it.
        _repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        if _repo_root not in sys.path:
            sys.path.insert(0, _repo_root)
        from krt_capabilities import capabilities as _caps
        print(json.dumps(_caps(), indent=1, sort_keys=True))
        sys.exit(0)
    # #597: pin the dash-digit matcher BEFORE parsing, or a net named like a
    # negative rail (-12V, -5V) is read as an unknown option and argparse exits
    # 2 before this line's result is ever used.
    args = __import__("cli_nets").pin_dash_digit_values(parser).parse_args()
    retired_flags.drop_bus_mode(args, 'route.py', defaults.DEFAULT_ORDERING_STRATEGY)
    __import__("cli_nets").refuse_unusable_inputs(parser, args)  # #1410
    if args.power_nets and args.power_nets_widths and \
            len(args.power_nets) != len(args.power_nets_widths):
        # Checked here so the CLI answers with a usage error (the engine's own
        # ValueError stays as the GUI's guard).
        parser.error(f"--power-nets ({len(args.power_nets)}) and "
                     f"--power-nets-widths ({len(args.power_nets_widths)}) "
                     f"must have the same length")
    # #530: --clearance-ceiling is the clamp switch (#439 used the PRESENCE of
    # --clearance). Given -> non-Default classes are capped at min(class, ceiling)
    # and the output .kicad_pro clamps them to the routed floor. Omitted -> honor
    # the classes: the base clearance is --clearance, else the board's OWN Default
    # net-class clearance, each non-Default net routes at its full class value
    # (uncapped), and the writeback preserves the classes. --hole-to-hole-clearance and
    # --board-edge-clearance work the same way (omitted -> the board's own
    # constraint minimum). Resolved here, before enforce_fab_floors and every
    # downstream use. Stashed on args for drc_fix_kwargs (the writeback clamp).
    from list_nets import (board_default_netclass_clearance, board_default_netclass_param,
                           resolve_cli_floor)
    # #435 companion: whether --track-width was EXPLICITLY set. If NOT, each net
    # routes at its OWN netclass track width engine-side (not the single board
    # Default-class width). --impedance no longer counts as explicit here (#610):
    # the engine guards the netclass-width path itself when impedance is set, and
    # uses this bit to floor impedance-solved widths at the fab tier instead of
    # the resolved default width. Captured before the fill below overwrites None.
    _tw_explicit = args.track_width is not None
    # #530 decision 4: likewise for the via -- omitted, each net's via is its
    # own class / rule draw size (per-net via rungs in the obstacle map).
    _vs_explicit = args.via_size is not None or args.via_drill is not None
    # #2113: an EXPLICIT pair (both given) -- its own ring caps the board
    # ring held when the fab floor pins it (fab_tiers.resolve_via_pair)
    _vp_explicit = args.via_size is not None and args.via_drill is not None
    # #1842: --via-span is checked against the board's own stack, and a micro
    # via span draws the Default class's MICRO via where no size is given, on
    # every net (a class's via_diameter is its through via's). The fab
    # floor's via sizes are a mechanical drill's and do not pin it.
    _micro_span = False
    if getattr(args, 'via_span', None):
        from via_span import (file_copper_layers, resolve_via_span, default_micro_via,
                              laser_drilled)
        _file_copper = file_copper_layers(args.input_file)
        try:
            _span_layers, _span_type = resolve_via_span(
                _file_copper, args.via_span[0], args.via_span[1],
                getattr(args, 'via_span_type', None))
        except ValueError as _e:
            parser.error(f"--via-span: {_e}")
        # the GUI's via size / drill controls read the same predicate
        _micro_span = laser_drilled(_file_copper, args.via_span,
                                    getattr(args, 'via_span_type', None))
        if _micro_span:
            _mdia, _mdrill = default_micro_via(args.input_file)
            for _pname, _val in (('via_size', _mdia), ('via_drill', _mdrill)):
                if getattr(args, _pname, None) is None and _val:
                    setattr(args, _pname, _val)
                    print(f"--{_pname.replace('_', '-')} not given; using the board "
                          f"Default net-class micro via {_val}mm (--via-span).")
            _vs_explicit = True
    # track_width / via_size / via_drill: when omitted, default to the board's OWN
    # Default net-class value (else the routing_defaults constant), so a bare route
    # uses the board's own geometry -- parity with the GUI's per-control override.
    for _pname, _nckey, _fallback in (('track_width', 'track_width', defaults.TRACK_WIDTH),
                                      ('via_size', 'via_diameter', defaults.VIA_SIZE),
                                      ('via_drill', 'via_drill', defaults.VIA_DRILL)):
        if getattr(args, _pname) is None:
            _v = board_default_netclass_param(args.input_file, _nckey)
            setattr(args, _pname, _v if _v is not None else _fallback)
            print(f"--{_pname.replace('_', '-')} not given; using "
                  f"{'the board Default net-class' if _v is not None else 'the fallback'} "
                  f"{getattr(args, _pname)}mm.")
    # #530 (decision 2): --clearance is the DEFAULT CLASS clearance for this run
    # (KiCad semantics: other classes are honoured pairwise). The old cap-every-
    # class behaviour (#439) is the explicit --clearance-ceiling: each net routes
    # at min(its class, ceiling) -- the base clearance (Default-class nets) is
    # min(Default class, ceiling), and non-Default classes are capped in the map
    # below. Ceiling omitted -> every net routes at its own class (base = the
    # --clearance given, else the board's Default class).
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
        # min(Default class, ceiling) so Default is capped like every other class.
        args.clearance = min(args.clearance, _ceiling)
        print(f"--clearance-ceiling {_ceiling}: the Default net class and every class that asks "
              f"no more are capped at it, and the output project's clamped down to it (#439).")
        if env_knobs.CLEARANCE_LEGACY_CEILING and _dflt_clr is not None:
            # the pre-#530 reading in full: the RUN clearance was
            # min(Default class, ceiling) too, so a late chain step saying 0.2
            # on a project an earlier step lowered to 0.09 routed at 0.09.
            args.clearance = min(_dflt_clr, _ceiling)
    # Both floors go through the SHARED resolver (list_nets.resolve_cli_floor),
    # so a declared 0 -- KiCad's "not configured" -- reads as UNSET here exactly
    # as it does on the placement half of the loop. Read straight, these two
    # constraints made the two halves disagree about one declared number: 0.55
    # [fixed default] in render_placement/check_floorplan/converge against a
    # REAL 0.0 here, announced as "the board min_copper_edge_clearance 0.0mm".
    args.hole_to_hole_clearance = resolve_cli_floor(
        args.input_file, 'hole_to_hole', args.hole_to_hole_clearance,
        defaults.HOLE_TO_HOLE_CLEARANCE, '--hole-to-hole-clearance')
    args.board_edge_clearance = resolve_cli_floor(
        args.input_file, 'board_edge_clearance', args.board_edge_clearance,
        defaults.BOARD_EDGE_CLEARANCE, '--board-edge-clearance')
    set_default_fab_tier(*fab_tier_from_args(args))
    # #857: the escalation policy + the board's own rules.min_* floors, set
    # once per run like the tier (every descent site reads them).
    __import__('fab_tiers').set_policy_from_args(args, args.input_file)
    _pinned_floors = enforce_fab_floors(
        count_copper_layers_in_file(args.input_file),
        via_explicit=_vp_explicit,
        track_width=getattr(args, 'track_width', None),
        clearance=getattr(args, 'clearance', None),
        clearance_ceiling=getattr(args, 'clearance_ceiling', None),
        via_size=None if _micro_span else getattr(args, 'via_size', None),
        via_drill=None if _micro_span else getattr(args, 'via_drill', None),
        hole_to_hole_clearance=getattr(args, 'hole_to_hole_clearance', None),
        board_edge_clearance=getattr(args, 'board_edge_clearance', None))
    # Below-floor params are pinned up to the fab floor (warned); apply the clamps.
    for _pname, _pfloor in _pinned_floors.items():
        setattr(args, _pname, _pfloor)
    args._clearance_ceiling = getattr(args, 'clearance_ceiling', None)

    # --output is a named alias for the positional output_file; reject giving both differently.
    if args.output is not None:
        if args.output_file is not None and args.output_file != args.output:
            parser.error("specify the output path once: positional output_file OR --output, not both")
        args.output_file = args.output
    if args.strict_outcome and args.defer_audits:
        parser.error("--strict-outcome needs this step's closing grade, which --defer-audits leaves to a later step")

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

    # Default --layers to ALL of the board's copper layers (issue #98: the old
    # F.Cu/B.Cu default silently routed 4-layer boards as 2-layer). The layer
    # cost defaults keep the documented bias (2-layer: F=1.0/B=3.0; 4+: 1.0).
    if args.layers is None:
        copper = pcb_data.board_info.copper_layers
        args.layers = list(copper) if copper else list(defaults.DEFAULT_LAYERS)
        if len(args.layers) > 2:
            print(f"Using all {len(args.layers)} copper layers: "
                  f"{' '.join(args.layers)} (override with --layers)")

    if args.list_groups:
        from group_routing import block_net_names
        import _placer_path  # noqa: F401  (placement lives in py_placer/)
        from placement.groups import (GroupError, derive_groups, parse_sources,
                                      short_name)
        try:
            _srcs = parse_sources(args.group_by)
        except GroupError as exc:
            print(f"ERROR: {exc}")
            sys.exit(2)
        _blocks = derive_groups(pcb_data, _srcs)
        if not _blocks:
            print(f"No placement blocks from sources {args.group_by!r}. "
                  f"Try --group-by sheet,netprefix,decap")
            sys.exit(0)
        print(f"{len(_blocks)} placement block(s) from {args.group_by!r}:")
        for _n, _r in sorted(_blocks.items(), key=lambda kv: (-len(kv[1]), kv[0])):
            _t = len(block_net_names(pcb_data, _r, 'touching'))
            _i = len(block_net_names(pcb_data, _r, 'internal'))
            print(f"  {short_name(_n):34s} parts={len(_r):3d}  nets: "
                  f"touching={_t:3d} internal={_i:3d}")
        sys.exit(0)

    # An EMPTY --group is a caller bug (a shell expansion that produced nothing).
    # Left alone it is falsy, so the scope silently widens to "*" -- and with
    # --undo that erases the board. Fail loudly instead of guessing.
    if args.group is not None and not args.group.strip():
        print("route.py: error: --group was given an empty name. Use "
              "--list-groups to see what exists.", file=sys.stderr)
        sys.exit(2)

    # Combine positional net_patterns and --nets argument.
    # Strip surrounding whitespace, as route_diff.py already does: a net list
    # read from a CRLF file hands every name a trailing '\r', which matches
    # nothing and (before the guard in batch_route) reported success over an
    # untouched board. Names are never meaningfully whitespace-padded.
    all_patterns = list(args.net_patterns) if args.net_patterns else []
    if args.nets:
        all_patterns.extend(args.nets)
    all_patterns = [p.strip() for p in all_patterns if p.strip()]

    # --force-reroute rips every selected net; without an explicit scope the
    # default-'*' below would silently select the WHOLE BOARD for rip+reroute.
    # (batch_route can't tell the difference -- main() always passes expanded
    # names -- so the guard lives here.) An explicit --nets '*' is honored:
    # the operator said so, and #521 protection still shields matched groups
    # (glob is not an override).
    # --component now takes one OR MORE references, with fnmatch globs. A
    # single one behaves exactly as before, so recorded redo_commands.sh
    # manifests and .claude/skills/* keep replaying unchanged.
    component_patterns = list(args.component or [])

    if args.keep_away:
        from keep_away import parse_keep_away_rules
        try:
            parse_keep_away_rules(args.keep_away)
        except ValueError as _kae:
            parser.error(f"--keep-away: {_kae}")
    if args.net_priority:
        from net_ordering import parse_net_priorities
        try:
            parse_net_priorities(args.net_priority)
        except ValueError as _npe:
            parser.error(f"--net-priority: {_npe}")
    # #1253: a malformed keep_away in the board's design brief is refused
    # here too, as a usage error, before the board is parsed (the engine,
    # which reads it, would otherwise refuse it mid-run with a traceback).
    from keep_away import read_brief_keep_away, keep_away_knob_error
    try:
        read_brief_keep_away(args.input_file)
    except ValueError as _kae:
        parser.error(str(_kae))
    _kae = keep_away_knob_error(args.keep_away_free, args.keep_away_cost)
    if _kae:
        parser.error(_kae)

    if args.force_reroute and not all_patterns and not component_patterns:
        parser.error("--force-reroute requires an explicit net scope "
                     "(--nets, positional patterns, or --component): it rips "
                     "and re-routes every selected net from scratch.")

    # Default to "*" (all nets) if no patterns and no component specified
    _scope_defaulted = False
    if not all_patterns and not component_patterns and not args.group:
        all_patterns = ["*"]
        _scope_defaulted = True   # nobody asked for "everything"; --undo checks this

    # Get nets from patterns and/or component
    if all_patterns:
        net_names = expand_net_patterns(pcb_data, all_patterns)
    else:
        net_names = []  # Will be populated by component filter below

    # Filter by component if specified
    if component_patterns:
        # Power/ground is dropped only when the components ARE the whole net
        # scope; with --nets also given the operator has named what they want.
        sel = nets_for_components(
            pcb_data, component_patterns,
            exclude_patterns=None if all_patterns else POWER_NET_EXCLUSION_PATTERNS)

        # A reference that matched no footprint is a typo, not an empty result:
        # routing the remaining subset would quietly do the wrong thing.
        if sel.unmatched_patterns:
            all_refs = sorted(set(pcb_data.footprints or {}))
            detail = "; ".join(
                f"{p!r}{suggest_component_refs(all_refs, p)}"
                for p in sel.unmatched_patterns)
            # --component takes one or more references, so it greedily consumes
            # the tokens after it -- a POSITIONAL output path written after it
            # lands here as a bogus reference. Say so rather than making the
            # operator work it out from a filename in a footprint error.
            swallowed = [p for p in sel.unmatched_patterns
                         if p.endswith('.kicad_pcb') or os.sep in p]
            hint = ""
            if swallowed:
                hint = (f" NOTE: --component accepts several references, so it "
                        f"consumed the positional argument {swallowed[0]!r} -- "
                        f"pass the output via --output, or put --component last.")
            parser.error(
                f"--component matched no footprint on this board: {detail}. "
                f"Board has {len(all_refs)} references"
                f"{' (e.g. ' + ', '.join(all_refs[:5]) + ')' if all_refs else ''}."
                f"{hint}")

        if all_patterns:
            # Intersect with pattern-matched nets
            _comp_nets = set(sel.net_names)
            net_names = [n for n in net_names if n in _comp_nets]
        else:
            net_names = list(sel.net_names)
        print(f"Matched {len(sel.matched_refs)} footprint(s) "
              f"({', '.join(sel.matched_refs[:8])}"
              f"{', ...' if len(sel.matched_refs) > 8 else ''}) "
              f"-> {len(net_names)} nets")
        if sel.excluded_names:
            # Historically silent, which is how "--component U1 routed nothing"
            # turned into a mystery on a part whose nets are mostly rails.
            print(f"  dropped {len(sel.excluded_names)} power/ground net(s): "
                  f"{', '.join(sel.excluded_names[:5])}"
                  f"{', ...' if len(sel.excluded_names) > 5 else ''} "
                  f"(name them in --nets to route them)")

    # --group: the N-part generalization of --component (#459). Same composition
    # rule -- patterns given, intersect; no patterns, take the block's nets.
    if args.group:
        from group_routing import (GroupRoutingError, block_net_names,
                                   block_refs, describe_scope, resolved_name)
        import _placer_path  # noqa: F401  (placement lives in py_placer/)
        from placement.groups import GroupError, parse_sources
        try:
            _srcs = parse_sources(args.group_by)
            _refs = block_refs(pcb_data, args.group, _srcs)
        except (GroupError, GroupRoutingError) as exc:
            print(f"ERROR: {exc}")
            sys.exit(2)
        # ECHO what a short/fuzzy name resolved to. '--group U3 --undo' can match
        # 'decap:U3' and delete copper without ever naming the block it picked.
        _resolved = resolved_name(pcb_data, args.group, _srcs)
        if _resolved and _resolved != args.group:
            print(f"  --group {args.group!r} resolved to block {_resolved!r}")
        # Scope default depends on the OPERATION. A block's 'touching' set
        # includes GND/VCC (a decap block is nothing BUT those), so an undo at
        # 'touching' strips those nets across the whole board -- measured on the
        # rp2350 fixture: 170 segments, 54 of them nowhere near the block.
        # Routing that same set is fine and desirable: it routes the interface.
        _scope = args.group_scope or ('internal' if args.undo else 'touching')
        if args.undo and args.group_scope == 'touching':
            print("  WARNING: --undo at --group-scope touching removes copper "
                  "from nets that LEAVE this block (GND/VCC included), across "
                  "the whole board -- not just the block's own copper.")
        _gnets = set(block_net_names(pcb_data, _refs, _scope))
        if all_patterns:
            net_names = [n for n in net_names if n in _gnets]
        else:
            net_names = sorted(_gnets)
        # Print the scope AFTER composing with any patterns, and report the count
        # we will actually act on -- otherwise the banner advertises the block's
        # full net count while an intersection quietly routes a fraction of it.
        print(describe_scope(pcb_data, _refs, _scope,
                             final=len(net_names) if all_patterns else None))

    if not net_names:
        print("No nets matched the given patterns!")
        sys.exit(1)

    # ...and the case that guard cannot see: net_names is NON-empty but every
    # entry is a literal that matched nothing. expand_net_patterns deliberately
    # passes an unmatched literal through (callers may name nets a board does
    # not carry), so the list is full of names that will all fail to resolve.
    # batch_route then found zero net_ids, wrote an unchanged passthrough copy
    # and returned rc 0 -- indistinguishable from "nothing left to do". Run 11
    # lost a lap to it: a CRLF net list gave all 88 names a trailing '\r'.
    # batch_route now raises for the GUI's benefit; the CLI refuses here so the
    # exit code is a clean 2 rather than a traceback.
    if not resolve_net_ids(pcb_data, net_names):
        print(f"route.py: error: none of the {len(net_names)} requested net "
              f"name(s) exist on this board -- nothing would be routed. Check "
              f"for stray whitespace or a stale net list. First few: "
              f"{', '.join(repr(n) for n in net_names[:5])}", file=sys.stderr)
        sys.exit(2)

    # --undo: strip the scoped nets' copper instead of routing them.
    if args.undo:
        # An unscoped run defaults to "*" (line ~3080) because routing the whole
        # board is the sensible default for ROUTING. For an undo it is not: it
        # silently means "erase every track on the board". Make the caller say so.
        if _scope_defaulted:
            print("route.py: error: --undo needs an explicit scope -- pass "
                  "--group BLOCK, --component REF, or net patterns. It does NOT "
                  "default to every net, because for an undo that would erase "
                  "the whole board. To really do that, pass '*' explicitly.",
                  file=sys.stderr)
            sys.exit(2)
        from group_routing import unroute_nets
        with open(args.input_file, 'r', encoding='utf-8') as _f:
            _content = _f.read()
        _content, _rep = unroute_nets(_content, pcb_data, net_names,
                                      args.input_file)
        # The counts hold each arc's LINEARIZED pieces (the parser expands one
        # (arc) into many Segments), so the arcs behind them are named.
        _arcs = (f", {_rep['arcs_removed']} arc track(s) among them,"
                 if _rep.get('arcs_removed') else "")
        print(f"Undo: {_rep['segments_removed']}/{_rep['segments_found']} "
              f"segment(s){_arcs} and {_rep['vias_removed']}/{_rep['vias_found']} "
              f"via(s) removed across {len(_rep['nets'])} net(s)")
        if _rep['locked_skipped']:
            print(f"  REFUSED (KiCad-locked, no override by design, #521): "
                  f"{', '.join(_rep['locked_skipped'][:8])}")
        if _rep.get('held_skipped'):
            print(f"  REFUSED (copper held by a `sense:` group, #1279; "
                  f"ungroup or rename the group to release it): "
                  f"{', '.join(_rep['held_skipped'][:8])}")
        if _rep['protected_overridden']:
            print(f"  protected nets removed by exact-name targeting: "
                  f"{', '.join(_rep['protected_overridden'][:8])}")
        if _rep['unmatched']:
            # copper graphics: in pcb_data.segments, but not expressible as
            # a track deletion. Never report this as success.
            print(f"  WARNING: {_rep['unmatched']} piece(s) of copper could NOT "
                  f"be removed -- copper graphics have no track block to "
                  f"delete. Nets still carrying copper: "
                  f"{', '.join(_rep['unmatched_nets'][:8])}. Remove them in "
                  f"KiCad, or these nets are NOT fully unrouted.")
        if _rep['zones_left']:
            print(f"  NOTE: {len(_rep['zones_left'])} net(s) still have a filled "
                  f"ZONE, which is copper: {', '.join(_rep['zones_left'][:8])}. "
                  f"An undo strips tracks and vias, never a pour -- deleting a "
                  f"plane is a plane decision. Re-routing these will produce a "
                  f"track web beside the pour, not the original plane.")
        print("  NOTE: pad/target swaps are NOT inverted -- no inverse exists, "
              "and they can touch nets outside this scope. This returns the "
              "named nets to 'no copper', not the board to a prior state.")
        if args.preview:
            print("Preview: no output file written")
            sys.exit(0)
        with open(args.output_file, 'w', encoding='utf-8') as _f:
            _f.write(_content)
        # Carry the sibling project files across VERBATIM (#441). An undo only
        # REMOVES copper, so the board's DRC floor is unchanged and the input's
        # floor is exactly the right one to keep -- unlike a routing step, there
        # is nothing new to write back. Dropping them would strand the floor and
        # make the next step resolve it from the looser stock netclass, which
        # KiCad then grades as phantom sub-clearance DRC on correct copper.
        import shutil
        from copy_board import SIBLING_EXTS
        # splitext, NOT a fixed [:-10] slice. Any output that is not *.kicad_pcb
        # (os.devnull, a bare name) made that slice produce a WRONG base -- an
        # empty one for 'nul', which then created a stray '.kicad_pro' dotfile in
        # the CWD and printed "carried the DRC floor" about it. copy_board and
        # protected_nets.pro_path_for_board both already do it this way.
        _sb, _db = (os.path.splitext(args.input_file)[0],
                    os.path.splitext(args.output_file)[0])
        _carried = []
        _real_out = args.output_file.endswith('.kicad_pcb')
        for _ext in (SIBLING_EXTS if _real_out else ()):
            if os.path.isfile(_sb + _ext) and os.path.abspath(_sb) != os.path.abspath(_db):
                try:
                    shutil.copy2(_sb + _ext, _db + _ext)
                    _carried.append(_ext)
                except OSError as _e:
                    print(f"  WARNING: could not carry {_ext} (#441): {_e}")
        if _carried:
            print(f"  carried the DRC floor: {', '.join(_carried)}")
        elif not os.path.isfile(_sb + '.kicad_pro'):
            print("  NOTE: the input has no sibling .kicad_pro, so none was "
                  "carried; the output's DRC floor stays undefined (#441).")
        print(f"Wrote {args.output_file}")
        sys.exit(0)

    print(f"Routing {len(net_names)} nets: {net_names[:5]}{'...' if len(net_names) > 5 else ''}")

    # Cross-class clearance map: resolve {net name -> clearance} to {net_id -> clearance} against
    # this board's nets so the obstacle-map builders price each pre-placed obstacle at its own
    # net-class clearance (KiCad's max(classA, classB)). None/absent -> empty map -> prior
    # behaviour. The GUI front builds the same map from live net classes (swig_gui).
    # #439/#530: ALWAYS build the non-Default netclass map. When --clearance-ceiling
    # was GIVEN (args._clamp_netclasses) each class is capped at min(class, ceiling),
    # because stock classes are often aspirational (the human-routed zynq itself
    # violates its 0.2 class, routed ~0.1). Without it the classes are honored in
    # full (each net routes at its own class; --clearance moves only the Default
    # class), and the writeback preserves them. --net-clearances <json> overrides
    # with explicit per-net values, used as-is.
    _net_clearances_map = None
    if args.net_clearances:
        # The Route tab reads its Net Clearances File the same way.
        from list_nets import load_net_clearances, net_clearance_map_by_name
        _net_clearances_map = net_clearance_map_by_name(
            pcb_data.nets, load_net_clearances(args.net_clearances))
        print(f"Loaded per-net clearances for {len(_net_clearances_map)}/{len(pcb_data.nets)} nets "
              f"from {args.net_clearances}")
    else:
        from list_nets import net_clearance_map_by_id
        _net_clearances_map = net_clearance_map_by_id(
            args.input_file, {_nid: _net.name for _nid, _net in pcb_data.nets.items()})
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
                  f"(mm: {_classes}); cross-class max(A,B) respected.")

    # --preview: the engine already supports this -- return_results=True with
    # an empty output_file routes fully, mutates only the in-memory PCBData
    # and writes nothing. This just exposes it on the CLI (#459 follow-on).
    from progress_stages import line_callback
    _preview_out = batch_route(args.input_file,
                "" if args.preview else args.output_file, net_names,
                return_results=args.preview,
                # (KRT_PROGRESS lines for a front-end running this as a child)
                progress_callback=line_callback(),
                quick=args.quick,
                direction_order=args.direction,
                ordering_strategy=args.ordering,
                disable_bga_zones=args.no_bga_zones,
                rip_existing_nets=args.rip_existing_nets,
                force_reroute=args.force_reroute,
                # RAW patterns (pre-expansion): the #521 protection override
                # must see what the operator TYPED, not the expanded names.
                net_name_patterns=all_patterns,
                layers=args.layers,
                track_width=args.track_width,
                track_width_from_class=not _tw_explicit,
                via_from_class=not _vs_explicit,
                impedance=args.impedance,
                impedance_declare_only=args.impedance_declare_only,
                coplanar_gap=args.coplanar_gap,
                coplanar_nets=args.coplanar_nets,
                power_nets=args.power_nets,
                power_nets_widths=args.power_nets_widths,
                power_tap_neckdown=not args.no_power_tap_neckdown,
                neckdown_length=args.neckdown_length,
                neckdown_taper_length=args.neckdown_taper_length,
                json_out=args.json_out,
                clearance=args.clearance,
                net_clearances=_net_clearances_map,
                keep_input_copper=args.keep_input_copper,
                smoothing=args.smoothing,
                via_size=args.via_size,
                via_drill=args.via_drill,
                grid_step=args.grid_step,
                via_cost=args.via_cost,
                max_iterations=args.max_iterations,
                max_probe_iterations=args.max_probe_iterations,
                heuristic_weight=args.heuristic_weight,
                turn_cost=args.turn_cost,
                direction_preference_cost=args.direction_preference_cost,
                guide_corridor_enabled=args.guide_corridor,
                guide_corridor_layer=args.guide_corridor_layer,
                guide_corridor_spacing=args.guide_corridor_spacing,
                keepout_enabled=args.keepout,
                mask_keepouts=args.mask_keepouts,
                keepout_layer=args.keepout_layer,
                proximity_heuristic_factor=args.proximity_heuristic_factor,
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
                debug_lines=args.debug_lines,
                verbose=args.verbose,
                max_rip_up_count=args.max_ripup,
                ripup_abandon_metric=args.ripup_abandon_metric,
                ripup_blocker_select=args.ripup_blocker_select,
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
                via_span=args.via_span, via_span_type=args.via_span_type,
                via_span_escape=args.via_span_escape,
                vertical_attraction_radius=args.vertical_attraction_radius,
                vertical_attraction_cost=args.vertical_attraction_cost,
                ripped_route_avoidance_radius=args.ripped_route_avoidance_radius,
                ripped_route_avoidance_cost=args.ripped_route_avoidance_cost,
                length_match_groups=args.length_match_groups,
                length_match_tolerance=args.length_match_tolerance,
                meander_amplitude=args.meander_amplitude,
                meander_spacing=args.meander_spacing,
                time_matching=args.time_matching,
                time_match_tolerance=args.time_match_tolerance,
                debug_memory=args.debug_memory,
                mps_reverse_rounds=args.mps_reverse_rounds,
                mps_layer_swap=args.mps_layer_swap,
                mps_segment_intersection=args.mps_segment_intersection,
                schematic_dir=args.schematic_dir,
                layer_costs=args.layer_costs,
                add_teardrops=args.add_teardrops,
                collect_stats=args.stats,
                fix_drc_settings=not args.no_fix_drc_settings,
                defer_audits=args.defer_audits,
                rails_only=args.rails_only,
                class_track_widths=args.class_track_widths,
                net_priority=args.net_priority)

    if args.preview:
        _ok, _fail, _t, _data = _preview_out
        _res = _data.get('results') or []
        _segs = sum(len(r.get('new_segments', []) or []) for r in _res)
        _vias = sum(len(r.get('new_vias', []) or []) for r in _res)
        print("")
        print("=== PREVIEW (no output file written) ===")
        print(f"  routed       : {_ok} net(s) ok, {_fail} failed, {_t:.1f}s")
        print(f"  would ADD    : {_segs} segment(s), {_vias} via(s)")
        print(f"  would REMOVE : {len(_data.get('segments_to_remove') or [])} "
              f"input segment(s), {len(_data.get('vias_to_remove') or [])} input via(s)")
        _sw = len(_data.get('all_swap_vias') or []) + len(_data.get('pad_swaps') or [])
        if _sw:
            print(f"  would SWAP   : {_sw} pad/via swap(s) -- these can touch nets "
                  f"OUTSIDE the scope and have no inverse, so they are the part an "
                  f"--undo cannot take back")
        if args.preview_png:
            try:
                from route_render import BoardRenderer
                _new = [x for r in _res for x in (r.get('new_segments', []) or [])]
                BoardRenderer(pcb_data).frame(
                    highlight_segments=_new, label="preview").save(args.preview_png)
                print(f"  rendered     : {args.preview_png}")
            except Exception as _e:
                print(f"  (render skipped: {_e})")
        # Exit 0 even when nets failed: the PREVIEW succeeded, and the routing
        # outcome is the report above (and the JSON_SUMMARY). A normal route.py
        # run with failed nets also exits 0, so exiting 1 here would make the
        # read-only mode the only one that can kill a `set -e` redo_commands.sh
        # replay -- at a step that changes nothing.
        sys.exit(0)
    # #600: when the improvement gate reverted the output, it IS the input
    # board -- byte for byte, siblings included. Every post-pass below must
    # stand down: the castellated retract MUTATES the board (so the revert
    # would no longer be faithful) and the DRC writeback would stamp this
    # run's requested floors onto copper this run did not produce, which is
    # the stranded-project trap the revert exists to avoid (#441).
    _gate_reverted = getattr(batch_route, '_improvement_gate_reverted', False)
    if _gate_reverted:
        print("  (improvement gate reverted the output -- skipping the "
              "castellated retract and the DRC-settings writeback; the "
              "output is the input board, project and rules included)")

    # Castellated landings (run-6 fix 1.7): pull track ends that landed inside
    # a castellated pad's edge-clearance zone back to the pad's inner reach,
    # and those in any other pad that reaches out of the zone. No-op without an
    # edge rule.
    # (nor in the finishing step, which moves no track: --rails-only)
    if not args.skip_routing and not args.rails_only and args.output_file \
            and not _gate_reverted \
            and args.quick < 2 and os.path.isfile(args.output_file):
        try:
            from fix_kicad_drc_settings import effective_board_edge_clearance
            from pcb_modification import retract_castellated_landings
            _edge = effective_board_edge_clearance(
                args.input_file, args.board_edge_clearance or 0.0)
            if _edge > 0:
                retract_castellated_landings(args.output_file, _edge)
        except Exception as e:
            print(f"  (skipped castellated-landing retract: {e})")

    # Make the written project's KiCad DRC constraints consistent with the
    # clearances/sizes we just routed to, so a manual DRC only flags genuine
    # problems instead of stock-default noise (issue #160). Only edits the
    # .kicad_pro, never the .kicad_pcb, so the board's KiCad version is preserved.
    _wrote_output = (not args.skip_routing and not _gate_reverted
                     and args.output_file and os.path.isfile(args.output_file))
    # The finishing step routes nothing, so it states no floor: the input's
    # project and rules are carried through as they are.
    if args.rails_only and _wrote_output:
        from copy_board import copy_siblings
        copy_siblings(args.input_file, args.output_file)
    elif not args.no_fix_drc_settings and _wrote_output:
        try:
            import clearance_ledger
            eff_clearance = clearance_ledger.effective(args.clearance)
            if eff_clearance < args.clearance:
                print(f"  Min clearance used: {eff_clearance:.4g} mm "
                      f"(below nominal {args.clearance:.4g}) - grading at this floor")
            from fix_kicad_drc_settings import (fix_project_for_output, drc_fix_kwargs,
                                                step_hole_clearance)
            # #1493: the copper-to-hole floor this step HELD, lowered only to
            # what its own copper needs (#1369's route_diff fix, route.py's half)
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
        # #521: record this step's protection-worthy nets (matched groups) and
        # impedance declarations in the output project so later chain steps
        # refuse to rip the former and redo the latter at the same widths.
        # Independent of the DRC-floor writeback (#1415): --no-fix-drc-settings
        # keeps the floors from being lowered, it must not void the records.
        try:
            from protected_nets import (consume_protection_candidates,
                                        consume_impedance_specs,
                                        persist_protected_nets,
                                        persist_impedance_specs, pro_path_for_board)
            _pro = pro_path_for_board(args.output_file)
            persist_protected_nets(_pro, consume_protection_candidates())
            persist_impedance_specs(_pro, consume_impedance_specs())
            # #1379: the power widths this step was asked for, measured and disclosed.
            from protected_nets import consume_power_widths, persist_power_widths
            persist_power_widths(_pro, consume_power_widths())
            # #581: an explicit active flag on this step is recorded so later
            # chain steps keep their vias off same-net pads too.
            if getattr(args, 'same_net_pad_clearance', None) is not None \
                    and args.same_net_pad_clearance > 0:
                from protected_nets import persist_same_net_pad_clearance
                persist_same_net_pad_clearance(_pro, args.same_net_pad_clearance)
        except Exception as e:
            print(f"  (skipped protected-nets record: {e})")
    # #1807: the improvement gate's record of this step's trade, for the next
    # step's gate -- written after a REVERT too (the board and its rules are
    # the input's; only this record is added to the project), because what a
    # rejected step tried is what the next step must not run again unseen.
    if args.output_file and os.path.isfile(args.output_file):
        try:
            from improvement_gate import consume_lap_history
            from protected_nets import persist_lap_history, pro_path_for_board
            persist_lap_history(pro_path_for_board(args.output_file),
                                consume_lap_history())
        except Exception as e:
            print(f"  (skipped route-step trade record: {e})")
        # --defer-audits: what this step left to the chain's last route step,
        # or the cleared record of a step that ran what earlier ones left.
        from deferred_audits import consume as _consume_deferred
        from protected_nets import persist_deferred_audits
        persist_deferred_audits(pro_path_for_board(args.output_file),
                                _consume_deferred())
    # #910: OPT-IN delivery fill. Last, because it is the only step that wants
    # the board AND its .kicad_pro already final -- the fill is graded against
    # the project's real netclasses, and the floor writeback above is what
    # puts them there. Guarded like the castellated-retract pass: nothing to
    # fill if the run reverted, skipped routing, or wrote nothing.
    if getattr(args, 'write_fill', False) and args.output_file             and not args.skip_routing and not _gate_reverted             and os.path.isfile(args.output_file):
        try:
            from kicad_exact_fill import write_filled_board
            _fst = write_filled_board(args.output_file, args.output_file,
                                      verbose=True,
                                      project_from=args.input_file,
                                      baseline_file=args.input_file)
            if _fst.ok and _fst.via_protection:
                _vp = _fst.via_protection
                print(f"  --write-fill: the re-save moved the file format "
                      f"{_vp['format_in']} -> {_vp['format_out']} (the installed KiCad's);"
                      f" the vias under solder are declared Type VII")
            if _fst.ok:
                with open(args.output_file, encoding='utf-8',
                          errors='replace') as _fh:
                    _nfp = _fh.read().count('(filled_polygon')
                print(f"  --write-fill: wrote {_nfp} filled_polygon block(s); "
                      f"the deliverable no longer reads phantom plane opens "
                      f"until refilled")
            else:
                print(f"  (--write-fill did not run: {_fst.reason}"
                      + (f" ({_fst.detail})" if _fst.detail else '')
                      + "; the board ships unfilled -- grade it with "
                        "`kicad-cli pcb drc --refill-zones`)")
        except Exception as _e:
            print(f"  (--write-fill skipped: {_e})")
    # #857: --strict-sizes turns any delivery below a requested size, or any
    # fab-tier escalation, into a non-zero exit so a harness needs no grep.
    # The shared helper every routing CLI ends with; batch_route already
    # printed the Design rules line, so only the exit is decided here.
    # #2064: --strict-outcome says so of nets that ship broken and of a
    # board given back as it came; it wins over 3.
    from fab_tiers import finish_design_rules
    from route_summary import outcome_code
    _rc857 = finish_design_rules(args, outcome_code(_gate_reverted, _FINAL_REGRADE[0]) if args.strict_outcome else 0,
                                 print_line=False)
    if _rc857:
        sys.exit(_rc857)

