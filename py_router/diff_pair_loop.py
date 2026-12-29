"""
Differential pair routing loop.

This module contains the main loop for routing differential pairs,
extracted from route.py for better maintainability.
"""
from __future__ import annotations

import time
from typing import Dict, List, Tuple

from routing_state import RoutingState, record_pair_rip_ancestry, diff_pair_rip_exclude
from routing_config import DiffPairNet
from memory_debug import get_process_memory_mb, estimate_track_proximity_cache_mb
from obstacle_costs import compute_track_proximity_for_net
from net_queries import calculate_route_length
from length_matching import intra_pair_on  # #1503
from pcb_modification import add_route_to_pcb_data
from dataclasses import replace
from diff_pair_routing import (route_diff_pair_with_obstacles, get_diff_pair_endpoints,
                               _route_direct_coupled_middle, _seg_to_seglist_min_edge)
from blocking_analysis import analyze_frontier_blocking, print_blocking_analysis, filter_rippable_blockers, invalidate_obstacle_cache
from protected_nets import rip_refusal
from rip_up_reroute import rip_up_net, restore_net
from obstacle_cache import refresh_net_obstacles, committed_net_ids  # #806
from polarity_swap import apply_polarity_swap, get_canonical_net_id, undo_polarity_swap
from layer_swap_fallback import try_fallback_layer_swap, add_own_stubs_as_obstacles_for_diff_pair
from diff_pair_multipoint import (
    _route_terminal_set, get_diff_pair_terminals, route_multipoint_diff_pair, two_single_lines_mm,
    leg_electrically_short, pair_leg_electrically_short,
    diff_pair_min_coupled_length,
)
from pair_geometry import PairGeometry, pair_frame
from routing_context import (build_diff_pair_obstacles, hybrid_leg_maps,
                             record_pair_paths)
from diff_pair_custody import (classify_diff_pair_failure, record_casualty,
                               record_pair_diag, way_asked_mm,
                               blocker_names as custody_blocker_names)
# NOTE: imported under an alias -- route_diff_pairs below has a pre-existing
# LOCAL variable also called ``blocker_names`` (the retry-print list), which
# would otherwise shadow the import for the whole function scope and make the
# early diagnostics call an UnboundLocalError (butterstick set2 replay).
from terminal_colors import RED, GREEN, RESET
from ways_on import leave_ways_on


def _count_pn_overlaps(p_segs, n_segs, config) -> int:
    """Number of this pair's own P segments that sit below clearance to one of its
    N segments (intra-pair P/N overlap, the #215 class). A cheap self-DRC used to
    decide whether the standard coupled route pinches its own pair.

    P and N are two nets, so KiCad grades them at the pair's own value
    (#1134): max(clearance, class P, class N), then the layer rule.
    route_diff raises the coupling gap to the class (#530) and to any
    .kicad_dru rule binding the pair (#1145), so on a ruled layer this
    counts where the connectors diverge, not the coupled run itself."""
    if not n_segs:
        return 0
    n_net = n_segs[0].net_id
    cnt = 0
    for s in p_segs:
        if _seg_to_seglist_min_edge(s.start_x, s.start_y, s.end_x, s.end_y,
                                    s.width, s.layer, n_segs) \
                < config.pair_clearance(s.net_id, n_net, s.layer) - 1e-6:
            cnt += 1
    return cnt


def _maybe_swap_to_hybrid(result, pair, pcb_data, config, obstacles, base_obstacles,
                          routed_net_ids, remaining_net_ids, all_unrouted_net_ids,
                          gnd_net_id, track_proximity_cache, layer_map):
    """#215: a *successful* standard coupled route can still pinch its own P/N
    below clearance where the terminal connectors diverge toward the pads
    (grid-snapped connector corners). The hybrid route (clean coupled middle +
    point-to-point single-ended legs that resolve polarity at the pads) avoids
    that connector geometry, so when the standard route self-overlaps, re-route
    the pair via the hybrid and take it when it is strictly cleaner.

    The pair is not yet committed to pcb_data here, so the hybrid sees the same
    obstacle/endpoint state as the last-resort call does. Returns the result to
    commit (the original, or the hybrid when it has fewer intra-pair overlaps)."""
    if not config.diff_pair_hybrid_escape:
        return result
    ns = result.get('new_segments', [])
    p_segs = [s for s in ns if s.net_id == pair.p_net_id]
    n_segs = [s for s in ns if s.net_id == pair.n_net_id]
    base_ov = _count_pn_overlaps(p_segs, n_segs, config)
    if base_ov == 0:
        return result
    # The pinch is a connector-taper artifact at the terminal. Before falling to the
    # hybrid, RETRY the plain coupled route at other connector setbacks (user request /
    # #246): the centerline starts at a different setback, so the taper geometry shifts
    # and a gentler/closer one often clears the pinch -- keeping a standard coupled
    # route, with the hybrid a true last resort. (The route's internal ladder picks the
    # first setback that ROUTES, not the first pinch-FREE one, so we drive the radius
    # here, with diff_pair_setback_no_ladder so each attempt routes at EXACTLY `sb` --
    # otherwise the internal ladder would re-expand `sb` and settle on some nearby rung.)
    spacing_mm = (config.track_width + config.diff_pair_gap) / 2
    base_sb = (config.diff_pair_centerline_setback
               if config.diff_pair_centerline_setback is not None else spacing_mm * 4)
    saved_sb = config.diff_pair_centerline_setback
    saved_no_ladder = config.diff_pair_setback_no_ladder
    config.diff_pair_setback_no_ladder = True
    try:
        tried = {round(base_sb, 4)}
        for sb in (base_sb * 1.5, base_sb * 2.0, base_sb * 3.0,
                   base_sb * 0.75, base_sb * 0.5):
            sb = round(sb, 4)
            if sb in tried or sb < spacing_mm:
                continue
            tried.add(sb)
            config.diff_pair_centerline_setback = sb
            alt = route_diff_pair_with_obstacles(pcb_data, pair, config, obstacles,
                                                 base_obstacles)
            if not alt or alt.get('failed') or alt.get('probe_blocked'):
                continue
            a_ns = alt.get('new_segments', [])
            a_ov = _count_pn_overlaps([s for s in a_ns if s.net_id == pair.p_net_id],
                                      [s for s in a_ns if s.net_id == pair.n_net_id], config)
            if a_ov == 0:
                print(f"  Standard coupled route clean at setback {sb:.2f}mm "
                      f"(was {base_ov} P/N overlap(s)); kept standard, no hybrid")
                return alt
    finally:
        config.diff_pair_centerline_setback = saved_sb
        config.diff_pair_setback_no_ladder = saved_no_ladder
    leg_obstacles, leg_fallback = hybrid_leg_maps(
        base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
        all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, gnd_net_id,
        track_proximity_cache, layer_map)
    hyb = _route_direct_coupled_middle(pcb_data, pair, config, obstacles,
                                       config.layers, leg_obstacles=leg_obstacles,
                                       leg_fallback=leg_fallback)
    if not hyb or hyb.get('failed'):
        return result
    hns = hyb.get('new_segments', [])
    hyb_ov = _count_pn_overlaps([s for s in hns if s.net_id == pair.p_net_id],
                                [s for s in hns if s.net_id == pair.n_net_id], config)
    if hyb_ov < base_ov:
        print(f"  HYBRID REPLACES coupled route ({base_ov} -> {hyb_ov} intra-pair P/N overlap(s))")
        return hyb
    return result


def route_afresh(state, pair, config, dp_base, extra_clearance):
    """(the pair's route as things stand, its map): the coupled route as the main loop asks for it, on a map
    built now, swapped for its hybrid where that is the cleaner. What leave_ways_on asks again."""
    obstacles, stubs = build_diff_pair_obstacles(
        dp_base, state.pcb_data, config, state.routed_net_ids, state.remaining_net_ids,
        state.all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, state.gnd_net_id,
        state.track_proximity_cache, state.layer_map, extra_clearance,
        add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
        ripped_route_layer_costs=state.ripped_route_layer_costs,
        ripped_route_via_positions=state.ripped_route_via_positions)
    base_map = pair_frame(state, pair).base_map
    result = route_diff_pair_with_obstacles(state.pcb_data, pair, config, obstacles,
                                            base_map, stubs)
    if result and not (result.get('failed') or result.get('probe_blocked') or result.get('connector_graze')):
        result = _maybe_swap_to_hybrid(
            result, pair, state.pcb_data, config, obstacles, base_map,
            state.routed_net_ids, state.remaining_net_ids, state.all_unrouted_net_ids,
            state.gnd_net_id, state.track_proximity_cache, state.layer_map)
    return result


def hybrid_afresh(state, pair, config, dp_base, extra_clearance):
    """The pair's last-resort hybrid, on maps built now: what leave_ways_on asks again of one."""
    obstacles, _ = build_diff_pair_obstacles(
        dp_base, state.pcb_data, config, state.routed_net_ids, state.remaining_net_ids,
        state.all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, state.gnd_net_id,
        state.track_proximity_cache, state.layer_map, extra_clearance,
        add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
        ripped_route_layer_costs=state.ripped_route_layer_costs,
        ripped_route_via_positions=state.ripped_route_via_positions)
    legs, fallback = hybrid_leg_maps(
        pair_frame(state, pair).base_map, state.pcb_data, config, state.routed_net_ids, state.remaining_net_ids,
        state.all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, state.gnd_net_id,
        state.track_proximity_cache, state.layer_map)
    return _route_direct_coupled_middle(state.pcb_data, pair, config, obstacles, config.layers,
                                        leg_obstacles=legs, leg_fallback=fallback)


def _annotate_pair_lengths(result, pair, pcb_data, config):
    """The routed and stub lengths a committed pair result carries for length
    matching (as the coupled success path computes them)."""
    new_segments = result.get('new_segments', [])
    new_vias = result.get('new_vias', [])
    p_len = calculate_route_length([s for s in new_segments if s.net_id == pair.p_net_id],
                                   [v for v in new_vias if v.net_id == pair.p_net_id], pcb_data)
    n_len = calculate_route_length([s for s in new_segments if s.net_id == pair.n_net_id],
                                   [v for v in new_vias if v.net_id == pair.n_net_id], pcb_data)
    p_src, p_tgt = result.get('p_src_stub_length', 0.0), result.get('p_tgt_stub_length', 0.0)
    n_src, n_tgt = result.get('n_src_stub_length', 0.0), result.get('n_tgt_stub_length', 0.0)
    if result.get('polarity_fixed', False):
        p_stub, n_stub = p_src + n_tgt, n_src + p_tgt
    else:
        p_stub, n_stub = p_src + p_tgt, n_src + n_tgt
    centreline = (p_len + n_len) / 2
    result.update(centerline_length=centreline, stub_length=(p_stub + n_stub) / 2,
                  p_stub_length=p_stub, n_stub_length=n_stub,
                  p_routed_length=p_len, n_routed_length=n_len)
    if intra_pair_on(config, pair.p_net_id):
        result['route_length'] = max(p_len + p_stub, n_len + n_stub)
    else:
        result['route_length'] = centreline + (p_stub + n_stub) / 2


def pair_width_floors(config, pcb_data, pair) -> Dict[str, float]:
    """{layer: the narrowest the pair's members may be drawn on it}: the fab
    floor, raised to what a rule of the board asks of either member there
    (config.rule_width_bounds). A rule may bind on one layer alone."""
    from single_ended_routing import _fab_track_floor
    fab = _fab_track_floor(pcb_data)
    return {l: max(config.rule_width_bounds(n, l, fab) for n in (pair.p_net_id, pair.n_net_id))
            for l in config.layers}


def pair_width_holds(config, pcb_data, pair) -> List[dict]:
    """The rules of the board that keep the pair wider than the fab floor, on
    the layers it may run on: [{'layers': [..], 'min': mm, 'rule': the
    .kicad_dru rule's name, None for the Board Setup minimum}]."""
    from single_ended_routing import _fab_track_floor
    fab, floors, rows = _fab_track_floor(pcb_data), pair_width_floors(config, pcb_data, pair), {}
    for l in list(config.routable_layers()) or list(config.layers):
        if floors[l] <= fab + 1e-9:
            continue
        mins = [config.custom_track_min(n, l) for n in (pair.p_net_id, pair.n_net_id)]
        rule = next((r for w, r in mins if w and w >= floors[l] - 1e-9), None)
        rows.setdefault((floors[l], rule), []).append(l)
    return [{'layers': ls, 'min': round(w, 4), 'rule': r} for (w, r), ls in rows.items()]


def width_holds_text(holds) -> str:
    """`pair_width_holds` in words, '' for none."""
    from design_rules import rule_label
    return '; '.join(f"{', '.join(h['layers'])} no narrower than {h['min']:g} mm by "
                     + (rule_label(h['rule']) if h['rule'] else "the Board Setup minimum")
                     for h in holds)


def narrow_pair_rungs(config, pcb_data, pair) -> List[float]:
    """#1742: the widths a pair that fits at no layer width is tried at, widest
    first: one grid step apart below the widest layer width, down to the floor
    of the layer that goes lowest (`pair_width_floors`; every other layer stays
    at its own, `narrowed_pair_config`). Empty unless the run routes pairs at
    per-layer (impedance) widths above their floors."""
    if not getattr(config, 'layer_widths', None):
        return []
    from diff_pair_custody import DRAWN_WIDTH_TOL
    layers = [l for l in config.routable_layers()] or list(config.layers)
    floors = pair_width_floors(config, pcb_data, pair)
    # (a layer already at its floor offers the pair nothing narrower)
    free = [l for l in layers if config.get_track_width(l) > floors[l] + 1e-6]
    if not free:
        return []
    full = max(config.get_track_width(l) for l in layers)
    floor = min(floors[l] for l in free)
    rungs = []
    w = full - config.grid_step
    while w > floor + 1e-6:
        # a rung at the call's own track width would draw the middle at the
        # connectors' width, where the shipped-width rows cannot see it
        if abs(w - config.track_width) > DRAWN_WIDTH_TOL:
            rungs.append(round(w, 4))
        w -= config.grid_step
    rungs.append(round(floor, 4))
    return rungs


def _width_runs(segs):
    """A member's segment widths in emitted order (along its path), equal
    neighbours merged."""
    runs = []
    for s in segs:
        w = round(s.width, 4)
        if not runs or runs[-1] != w:
            runs.append(w)
    return runs


def narrowed_pair_config(config, width, gaps=None, floors=None):
    """`config` with every layer's pair width capped at `width` (#1742), or at
    the layer's own floor (`floors`, `pair_width_floors`) where that is above
    it; the call's track width (the connectors') too where it is wider -- a
    connector is drawn inside its layer's rule (diff_pair_routing._leg_width).
    `gaps` ({layer: gap}, #1747) sets the P/N gap of a narrowed layer; a layer
    it does not name keeps the gap the config gives that layer."""
    floors = floors or {}
    return replace(config,
                   layer_widths={l: min(w, max(width, floors.get(l, 0.0)))
                                 for l, w in config.layer_widths.items()},
                   track_width=min(config.track_width, width),
                   pair_layer_gaps={**(config.pair_layer_gaps or {}), **(gaps or {})})


def narrowed_pair_gaps(config, pcb_data, width, target, gap_floor, floors=None):
    """#1747: {layer: (gap, zdiff)} for each layer whose pair width `width`
    narrows: the P/N gap that holds the differential impedance `target`
    (ohms, coplanar gap) at `width` there (at the layer's own floor in `floors`
    where that is above it), no wider than the pair's gap
    (`config.diff_pair_gap`) and no narrower than `gap_floor`, the gap the
    clearance between P and N allows (None: the pair's gap). A narrower
    trace raises Zdiff and a narrower gap lowers it, so the stretch that does
    not fit at the layer width keeps as much of the target as the floor
    allows; `zdiff` is what it reaches. Empty without a target."""
    if not target:
        return {}
    from impedance import differential_gap_for_impedance
    ohms, coplanar = target
    gap = config.diff_pair_gap
    floor = min(gap_floor, gap) if gap_floor else gap
    routable = set(config.routable_layers()) or set(config.layers)
    out = {}
    for layer, lw in config.layer_widths.items():
        w = max(width, (floors or {}).get(layer, 0.0))
        if lw <= w + 1e-9 or layer not in routable:
            continue
        got = differential_gap_for_impedance(pcb_data, layer, w, ohms, floor, gap,
                                             coplanar_gap=coplanar)
        if got is not None:
            out[layer] = (got[0], round(got[1], 1))
    return out


def _route_narrowed_to_fit(state, pair, pair_name, config):
    """#1742: the pair routed coupled at one narrower width -- both members --
    on a centreline map built for that width. The rungs are tried from the
    widest down and the first that routes is kept: a narrower one is not
    always easier (the terminal connectors fan differently), so none is
    skipped. Every stretch where the full-width pair fits goes back to full
    width (`narrowed_pair_widening`), so only what does not fit stays
    narrow. The pair's own nets must have no copper of this run on the
    board. Returns the result to commit, or None."""
    builder = getattr(state, 'pair_map_builder', None)
    rungs = narrow_pair_rungs(config, state.pcb_data, pair)
    if builder is None or not rungs:
        return None
    from diff_pair_routing import centreline_extra_clearance, narrowed_pair_widening
    geom = (getattr(state, 'pair_diff_geom', None) or {}).get(
        pair.p_net_id, getattr(state, 'global_pair_geom', None))
    frame = pair_frame(state, pair)
    cache = state.__dict__.setdefault('narrowed_pair_maps', {})
    own = (pair.p_net_id, pair.n_net_id)
    routed = [n for n in state.routed_net_ids if n not in own]

    def pair_map(base_map, cfg):
        return build_diff_pair_obstacles(
            base_map, state.pcb_data, cfg, routed, state.remaining_net_ids,
            state.all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, state.gnd_net_id,
            state.track_proximity_cache, state.layer_map, centreline_extra_clearance(cfg),
            add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
            ripped_route_layer_costs=state.ripped_route_layer_costs,
            ripped_route_via_positions=state.ripped_route_via_positions)

    full_map, _ = pair_map(frame.centreline_map, config)
    # #1747: the impedance target the layer widths were solved for, and the
    # narrowest P/N gap this pair's clearance allows
    target = getattr(state, 'pair_narrow_target', None)
    gap_floor = (getattr(state, 'pair_gap_floors', None) or {}).get(pair.p_net_id)

    floors = pair_width_floors(config, state.pcb_data, pair)

    def attempt(width):
        gz = narrowed_pair_gaps(config, state.pcb_data, width, target, gap_floor, floors)
        gaps = {l: g for l, (g, _z) in gz.items()}
        ncfg = narrowed_pair_config(config, width, gaps, floors)
        key = (geom, width, tuple(sorted(gaps.items())), tuple(sorted(ncfg.layer_widths.items())))
        if key not in cache:
            cache[key] = builder(ncfg, geom)
        nobs, stubs = pair_map(cache[key], ncfg)
        with narrowed_pair_widening(config, full_map):
            res = route_diff_pair_with_obstacles(state.pcb_data, pair, ncfg, nobs,
                                                 frame.base_map, stubs)
        if not res or res.get('failed') or res.get('probe_blocked'):
            return None
        # both members at one width at every point (`_match_member_necks`
        # draws a partner at its member's neck): walked from the source, P
        # and N change width in the same order, or a narrower width is tried
        runs = [_width_runs([s for s in res.get('new_segments', ()) if s.net_id == n])
                for n in own]
        if runs[0] != runs[1]:
            print(f"    at {width:.4f}mm the members do not change width together "
                  f"-- narrower")
            return None
        if gz:
            res['pair_narrowed_gaps'] = gz
        return res

    held = width_holds_text(pair_width_holds(config, state.pcb_data, pair))
    held = f" ({held})" if held else ''
    print(f"  Narrowing {pair_name} to fit: both members from "
          f"{max(config.get_track_width(l) for l in config.layers):.4f}mm "
          f"toward the {rungs[-1]:.4f}mm floor{held}")
    for w in rungs:
        res = attempt(w)
        if res is not None:
            # (a layer it runs on may stand at a floor of its own above that)
            res['pair_narrowed_to'] = min((max(w, floors.get(s.layer, w)) for s in
                                           res.get('new_segments') or ()), default=w)
            return res
    print(f"  No coupled route at any width down to the {rungs[-1]:.4f}mm floor{held}")
    return None


def couple_fallback_pairs_narrowed(state, diff_pair_ids_to_route, se_summary) -> int:
    """#1742: a 2-terminal pair that found no coupled route at its layer
    widths, and that the single-ended member fallback then routed, is tried
    once more coupled -- narrowed to fit (`_route_narrowed_to_fit`) -- with
    every other net of the run already on the board. Its fallback copper is
    lifted for the attempt and put back when no narrowed route is found, so
    the attempt can only replace this pair's own single-ended members: no
    other net of the run loses room to it, and the pair stays connected
    either way. A pair left single-ended because it is electrically short,
    a multipoint pair and a pair with a member the input already connects
    are not tried. `se_summary` (the fallback's) loses the members of a pair
    that couples. Returns the number of pairs coupled."""
    from pcb_modification import remove_route_from_pcb_data
    pcb_data = state.pcb_data
    coupled = 0
    for pair_name, pair in diff_pair_ids_to_route:
        diag = state.pair_diagnostics.get(pair_name, {})
        outcomes = diag.get('se_fallback') or {}
        if (set(outcomes) != {'p', 'n'}
                or 'already-connected' in outcomes.values()
                or diag.get('reason') == 'electrically-short'):
            continue
        if len(get_diff_pair_terminals(pcb_data, pair.p_net_id, pair.n_net_id)) != 2:
            continue
        config = pair_frame(state, pair).config
        # why the pair is not coupled, where a rule of the board had a part in
        # it: the run says so (`single_ended_followup_lines`, `pair_reports`)
        holds = pair_width_holds(config, pcb_data, pair) if getattr(config, 'layer_widths', None) else []
        if holds:
            record_pair_diag(state, pair_name, width_held=holds)
        if not narrow_pair_rungs(config, pcb_data, pair):
            if holds:
                print(f"\n[{pair_name}] no coupled route at its layer widths, and none narrower is "
                      f"allowed: {width_holds_text(holds)}")
            continue
        own = (pair.p_net_id, pair.n_net_id)
        fallback = [state.routed_results[n] for n in own
                    if n in state.routed_results
                    and state.routed_results[n].get('se_member_fallback')]
        print(f"\n[{pair_name}] no coupled route at its layer widths: its "
              f"single-ended members lifted for a narrowed try")
        for r in fallback:
            remove_route_from_pcb_data(pcb_data, r)
        nar = _route_narrowed_to_fit(state, pair, pair_name, config)
        if nar is None:
            for r in fallback:
                add_route_to_pcb_data(pcb_data, r, debug_lines=config.debug_lines)
                refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                                      pcb_data, config, committed_net_ids(r, own))
            print(f"  {pair_name} keeps its single-ended members")
            continue
        _annotate_pair_lengths(nar, pair, pcb_data, config)
        ids = {id(r) for r in fallback}
        state.results[:] = [r for r in state.results if id(r) not in ids]
        state.results.append(nar)
        if nar.get('polarity_swap_denied'):
            state.polarity_swap_denied_pairs.add(pair_name)
        apply_polarity_swap(pcb_data, nar, state.pad_swaps, pair_name,
                            state.polarity_swapped_pairs)
        add_route_to_pcb_data(pcb_data, nar, debug_lines=config.debug_lines)
        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                              pcb_data, config, committed_net_ids(nar, own))
        for nid, path in ((pair.p_net_id, nar.get('p_path')),
                          (pair.n_net_id, nar.get('n_path'))):
            if nid in state.remaining_net_ids:
                state.remaining_net_ids.remove(nid)
            if nid not in state.routed_net_ids:
                state.routed_net_ids.append(nid)
            state.routed_results[nid] = nar
            state.diff_pair_by_net_id[nid] = (pair_name, pair)
            state.track_proximity_cache[nid] = compute_track_proximity_for_net(
                pcb_data, nid, config, state.layer_map)
            if path:
                state.routed_net_paths[nid] = path
            state.diff_pair_single_ended_nets.pop(nid, None)
        for nm in (pair.p_net_name, pair.n_net_name):
            for key in ('attempted', 'routed', 'partial', 'failed'):
                if nm in se_summary.get(key, ()):
                    se_summary[key].remove(nm)
        for key in ('se_fallback', 'reason', 'stage', 'blocking_nets', 'width_held'):
            diag.pop(key, None)
        state.__dict__.setdefault('narrowed_pairs', {})[pair.p_net_id] = \
            nar['pair_narrowed_to']
        coupled += 1
        print(f"  {GREEN}COUPLED NARROWED: {pair_name} at {nar['pair_narrowed_to']:.4f}mm "
              f"where the full width does not fit, both members together{RESET}")
        for layer, (g, z) in sorted((nar.get('pair_narrowed_gaps') or {}).items()):
            print(f"    {layer}: gap {g:.4f}mm (pair gap {config.diff_pair_gap:.4f}mm), "
                  f"Zdiff {z:.1f} ohm against the {state.pair_narrow_target[0]:g} ohm "
                  f"target")
    return coupled


def give_way(state, diff_pair_ids_to_route) -> int:
    """The pairs of the run that keep another net for good from the only way it
    has give way to it (`ways_on.shut_in_by`).

    Each was asked for another way when it was laid (`leave_ways_on`) and had
    none, or none it was let take. No later step moves a routed pair, so a net
    shut in so ships open: a pair is not worth a net. IT GIVES WAY WITH THE
    STRETCH ROUND THE PADS THAT STAND SHUT IN (`geometry_utils.stretch`) where
    the net has its way back without that: the pair stays, coupled elsewhere,
    and the next route step joins its two lines there with every other net, as
    it does the pads beyond a peeled trunk. Only where that is not enough it is
    taken up whole, and its two nets are left to the single-ended follow-up,
    whose copper a later step can move. A pair whose copper gives no net its
    way back stays; of several that would, the one for the most nets goes, and
    the rest are asked again without it (of equals the last one laid, for those
    before it had left the net a way). Returns the number of pairs taken up
    whole."""
    from contextlib import contextmanager
    from geometry_utils import stretch
    from pcb_modification import bump_copper_epoch
    from ways_on import asker, shut_in_by
    pcb_data, taken = state.pcb_data, 0

    def lay(segments, vias, nets):
        pcb_data.segments[:], pcb_data.vias[:] = segments, vias
        bump_copper_epoch(pcb_data)
        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache, pcb_data, state.config, nets)

    def without(cut, items):
        """ITEMS without that copper: {id: what is left of it}"""
        return [y for x in items for y in cut.get(id(x), (x,))]

    @contextmanager
    def away(nets, cut):
        # (put back exactly: the same lists, the same objects in the same order, and none marked as ripped)
        board = list(pcb_data.segments), list(pcb_data.vias)
        lay(without(cut, board[0]), without(cut, board[1]), nets)
        try:
            yield
        finally:
            lay(*board, nets)

    def in_question(pair, result, near):
        """{id: what is left of it}: all copper of the pair's route, or the stretch of its two lines round the points NEAR"""
        its = [x for key in ('new_segments', 'new_vias') for x in result.get(key) or ()]
        if near is None:
            return {id(x): () for x in its}
        own = [[x for x in result.get(key) or () if x.net_id in (pair.p_net_id, pair.n_net_id)] for key in ('new_segments', 'new_vias')]
        gone, vias, left = stretch(near, *own)
        return {**{id(s): pieces for s, pieces in zip(gone, left)}, **{id(v): () for v in vias}}

    def freed(pair, near=None):
        """[(a net that pair keeps from its only way, in words, its pads that stand shut in)]; NEAR: that it gets back without the stretch round them"""
        own = (pair.p_net_id, pair.n_net_id)
        result = state.routed_results.get(own[0])
        if result is None or result is not state.routed_results.get(own[1]):
            return []
        cut = in_question(pair, result, near)
        return shut_in_by(state, pair, result, lambda: away(committed_net_ids(result, own), cut), known) if cut else []
    laid, known = {n: k for k, n in enumerate(state.routed_net_ids)}, {}
    while True:
        its = [(freed(pair), laid.get(pair.p_net_id, -1), pair_name, pair) for pair_name, pair in diff_pair_ids_to_route]
        free, _k, pair_name, pair = max(its, key=lambda q: (len(q[0]), q[1]), default=([], 0, '', None))
        names, near = [n for n, _at in free], [q for _n, at in free for q in at]
        if not free:
            return taken
        result = state.routed_results[pair.p_net_id]
        cut = in_question(pair, result, near)
        # (nothing would be left of a pair as short as that)
        part = any(x.net_id in (pair.p_net_id, pair.n_net_id) for x in without(cut, result.get('new_segments') or ())) and {
            n for n, _at in freed(pair, near)} >= set(names)
        if part:
            lay(without(cut, pcb_data.segments), without(cut, pcb_data.vias), committed_net_ids(result, (pair.p_net_id, pair.n_net_id)))
            for r in (result, *(result.get('leg_results') or ())):
                for key in ('new_segments', 'new_vias'):
                    if r.get(key):
                        r[key] = without(cut, r[key])
        elif rip_up_net(
                pair.p_net_id, pcb_data, state.routed_net_ids, state.routed_net_paths, state.routed_results,
                state.diff_pair_by_net_id, state.remaining_net_ids, state.results, state.config,
                state.track_proximity_cache, state.working_obstacles, state.net_obstacles_cache,
                state.ripped_route_layer_costs, state.ripped_route_via_positions, state.layer_map,
                history_conflict=False)[0] is None:
            return taken
        for nid, nm in ((pair.p_net_id, pair.p_net_name), (pair.n_net_id, pair.n_net_name)):
            state.diff_pair_single_ended_nets[nid] = nm
        # (copper taken up shuts in no net but one whose own it was: any other that had a way has it, and is not asked again)
        own, net = committed_net_ids(result, (pair.p_net_id, pair.n_net_id)), asker(state).net
        known = {n: at for n, at in known.items() if not at and net(n) not in own}
        record_pair_diag(state, pair_name, outcome=None if part else 'deferred', reason='shuts-others-in', stage='give-way',
                         blocking_nets=names)
        print(f"  {pair_name}: the stretch of it round {len(near)} pad(s) taken up again: it kept {', '.join(names)} from the only "
              f"way there is; its two lines are left there to the next route step" if part else
              f"  {pair_name} taken up again: it kept {', '.join(names)} from the only way there is; its two nets are "
              f"left to the single-ended follow-up")
        taken += not part


def couple_uncoupled_hybrids(state, diff_pair_ids_to_route, input_keys=None,
                             bare_pad_swaps=None) -> int:
    """#1055: a 2-terminal pair the hybrid escape left UNCOUPLED -- its
    shipped copper reads 'uncoupled' (`measure_pair_copper`), every pad of
    both members connected -- is routed coupled once more, with every other
    net of the run on the board, under the polarity crossover's second search
    (`diff_pair_crossover.second_search`: the attempts spread over the sites
    along the whole path, each entry off a corner, the spans laid with the
    crossover's hand, and a lay refused because its legs cross sent to the
    crossover though no mismatch was seen). Such a pair's two ends usually
    need opposite hands, and the hybrid ships it as two single-ended members.

    Its hybrid copper is lifted for the attempt and put back, exactly as it
    was, unless the new route is COUPLED and COMPLETE on the board -- every
    pad of both members connected (`audit_pair_members`), its copper coupled
    at the routed gap (`measure_pair_copper`), no swap pending, and clear of
    every other net's copper (`check_drc.new_copper_refusal`). It runs after
    every other pass has laid its copper, so it can change nothing but this
    pair. Returns the number of pairs coupled.

    A pair the second search does not couple either, one of whose ends has
    two pads in line with legs an earlier step laid, is tried once more with
    those legs in the other order (`_couple_by_other_hand`). `input_keys` is
    (segment keys, via keys) of the copper the run was given
    (`routing_common.segment_identity` / `via_identity`); without it that try
    is not made."""
    from pcb_modification import remove_route_from_pcb_data
    from diff_pair_custody import audit_pair_members, measure_pair_copper
    from diff_pair_crossover import second_search
    from check_drc import new_copper_refusal
    pcb_data = state.pcb_data
    routed_results = state.routed_results
    coupled = 0
    for pair_name, pair in diff_pair_ids_to_route:
        own = (pair.p_net_id, pair.n_net_id)
        hyb = routed_results.get(pair.p_net_id)
        if (hyb is None or routed_results.get(pair.n_net_id) is not hyb
                or not hyb.get('hybrid_escape')
                or any(n in state.diff_pair_single_ended_nets for n in own)):
            continue
        if len(get_diff_pair_terminals(pcb_data, pair.p_net_id, pair.n_net_id)) != 2:
            continue
        frame = pair_frame(state, pair)
        config = frame.config
        geom = (getattr(state, 'pair_diff_geom', None) or {}).get(
            pair.p_net_id, PairGeometry(config.track_width, config.diff_pair_gap))

        def measured(results):
            """(complete, copper record) of the pair as the board stands"""
            aud = audit_pair_members(pcb_data, [(pair_name, pair)]).get(pair_name, {})
            rec = measure_pair_copper(pcb_data, [(pair_name, pair)], results,
                                      lambda _pr: geom.widest()).get(pair_name)
            return all(aud.get(t, True) for t in ('p', 'n')), rec
        complete, rec = measured(routed_results)
        # route_diff's own outcome: an incomplete pair reads 'incomplete', and
        # only a complete one whose copper is not coupled reads 'uncoupled'
        if not complete or rec is None or rec.get('coupled', True):
            continue
        print(f"\n[{pair_name}] the hybrid escape left it uncoupled (coupled share "
              f"{rec.get('coupled_share')}): its copper lifted for a coupled try, "
              f"the crossover's second search")
        # the board as it stands, to put back exactly -- the same lists
        # holding the same objects in the same order -- when no coupled route
        # replaces the hybrid
        board = [(pcb_data.segments, list(pcb_data.segments)),
                 (pcb_data.vias, list(pcb_data.vias))]
        remove_route_from_pcb_data(pcb_data, hyb)
        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                              pcb_data, config, committed_net_ids(hyb, own))
        obstacles, unrouted_stubs = build_diff_pair_obstacles(
            frame.centreline_map, pcb_data, config, [n for n in state.routed_net_ids if n not in own],
            state.remaining_net_ids, state.all_unrouted_net_ids, pair.p_net_id, pair.n_net_id,
            state.gnd_net_id, state.track_proximity_cache, state.layer_map,
            frame.extra_clearance,
            add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
            ripped_route_layer_costs=state.ripped_route_layer_costs,
            ripped_route_via_positions=state.ripped_route_via_positions)
        with second_search():
            res = route_diff_pair_with_obstacles(pcb_data, pair, config, obstacles,
                                                 frame.base_map, unrouted_stubs)
        why = None
        if not res or res.get('failed') or res.get('probe_blocked'):
            why = 'no coupled route'
        elif res.get('polarity_fixed'):
            why = 'it would swap the pads'
        else:
            why = new_copper_refusal(res.get('new_segments', []), res.get('new_vias', []),
                                     pcb_data, config) or None
            if why is None:
                add_route_to_pcb_data(pcb_data, res, debug_lines=config.debug_lines)
                complete, rec = measured({**routed_results, pair.p_net_id: res,
                                          pair.n_net_id: res})
                if not complete:
                    why = 'a member left with a disconnected pad'
                elif rec is None or not rec.get('coupled'):
                    why = 'its copper is not coupled'
        if why:
            for lst, items in board:
                lst[:] = items
            pcb_data.segments, pcb_data.vias = board[0][0], board[1][0]
            pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
            refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                                  pcb_data, config, list(dict.fromkeys(
                                      committed_net_ids(hyb, own)
                                      + committed_net_ids(res or {}, own))))
            print(f"  {pair_name} keeps its hybrid route ({why})")
            if input_keys is not None and _couple_by_other_hand(
                    state, pair_name, pair, hyb, frame, measured, input_keys,
                    bare_pad_swaps):
                coupled += 1
            continue
        _annotate_pair_lengths(res, pair, pcb_data, config)
        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                              pcb_data, config, committed_net_ids(res, own))
        state.results[:] = [res if r is hyb else r for r in state.results]
        for nid in own:
            routed_results[nid] = res
            state.track_proximity_cache[nid] = compute_track_proximity_for_net(
                pcb_data, nid, config, state.layer_map)
        record_pair_paths(state.routed_net_paths, pair, res)
        coupled += 1
        xo = res.get('crossover')
        print(f"  {GREEN}COUPLED: {pair_name} in place of its uncoupled hybrid"
              + (f", crossing over at ({xo['at'][0]:.2f},{xo['at'][1]:.2f}) "
                 f"{xo['layers'][0]}->{xo['layers'][1]}" if xo else '')
              + f" (coupled share {rec.get('coupled_share')}){RESET}")
    return coupled


def _couple_by_other_hand(state, pair_name, pair, hyb, frame, measured,
                          input_keys, bare_pad_swaps=None) -> bool:
    """The hybrid `hyb` of a pair the second search left uncoupled, tried once
    more with one end's legs in the OTHER order (`diff_pair_hand`): two pads
    of one end standing in line along the way legs an earlier step laid leave
    them can leave in either order, and the two orders are the pair's two
    hands at that end. Each such end in turn, the hybrid lifted: the mirrored
    legs replace the legs as laid where they clear the board
    (`diff_pair_hand.legs_refusal`), and the pair is routed again as
    `couple_uncoupled_hybrids` routes it, kept on the same terms -- coupled,
    complete, no swap, clear of every other net's copper. Each end is tried
    with the pair's bare-pad target swap (`bare_pad_swaps`, route_diff's, laid
    for the legs as they were) in place, and then, after every end, without
    it, the pair routed to the bare pads as the #142 retry routes it. Where
    none of those finds a coupled route (the legs' ends walled in), the same
    tries are made once more with the pair's last resort in its own turn, the
    hybrid escape (`_route_direct_coupled_middle`), laid from the legs in the
    other order -- after every coupled try, so a pair one of them couples is
    routed exactly as without it. Kept, the swap is recorded in `state.hand_swaps` (the legs it strips, the legs
    it lays and the bare-pad swap it lifted, for route_diff to ship);
    otherwise the board's lists are put back as they were, hybrid, legs and
    swap, and the obstacle map with them. Returns True when the pair is
    coupled."""
    from pcb_modification import remove_route_from_pcb_data, bump_copper_epoch
    from diff_pair_crossover import second_search
    from check_drc import new_copper_refusal
    from routing_common import segment_identity, via_identity
    from diff_pair_hand import other_hand_legs, swap_legs, legs_refusal
    config = frame.config
    pcb_data = state.pcb_data
    routed_results = state.routed_results
    own = (pair.p_net_id, pair.n_net_id)
    seg_keys, via_keys = input_keys

    def name(nid):
        net = pcb_data.nets.get(nid)
        return net.name if net is not None else None

    def is_input(item):
        if hasattr(item, 'start_x'):
            return segment_identity(item, name(item.net_id)) in seg_keys
        return via_identity(item, name(item.net_id)) in via_keys
    # read off the board without the hybrid's copper, which joins the legs'
    # free ends and is lifted before any try
    options = other_hand_legs(pcb_data, pair, list(config.layers), is_input,
                              skip={id(x) for x in list(hyb.get('new_segments') or [])
                                    + list(hyb.get('new_vias') or [])})
    if not options:
        return False
    board = [(pcb_data.segments, list(pcb_data.segments)),
             (pcb_data.vias, list(pcb_data.vias))]
    remove_route_from_pcb_data(pcb_data, hyb)
    touched = committed_net_ids(hyb, own)
    lifted = (list(pcb_data.segments), list(pcb_data.vias))
    refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                          pcb_data, config, touched)
    # the pair's own bare-pad target swap (route_diff, #142): its stubs were
    # laid for the legs as they were, and a pair whose swap pins its legs is
    # routed to the bare pads instead -- here after a try with it in place
    bare = (bare_pad_swaps or {}).get(pair_name)
    tries = [(legs, None) for legs in options] + [(legs, bare) for legs in options if bare]
    tries = [(legs, lift, False) for legs, lift in tries] + (
        [(legs, lift, True) for legs, lift in tries] if config.diff_pair_hybrid_escape else [])
    res = why = legs = lift = hybrid = None
    for legs, lift, hybrid in tries:
        pp, nn = legs['pads']
        print(f"  {pair_name}: its legs at {pp.component_ref}.{pp.pad_number}/"
              f"{nn.component_ref}.{nn.pad_number} in the other order (the two pads "
              f"stand in line), for a " + ("hybrid escape" if hybrid else "coupled try")
              + (", without its bare-pad target swap" if lift else ''))
        res = None
        swap_legs(pcb_data, legs)
        if lift:
            gone = {id(x) for x in list(lift['stubs']) + list(lift['vias'])}
            pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in gone]
            pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in gone]
            bump_copper_epoch(pcb_data)
        why = legs_refusal(legs, pcb_data, config)
        if why:
            why = f'the legs in the other order: {why}'
        else:
            refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                                  pcb_data, config, own)
            obstacles, unrouted_stubs = build_diff_pair_obstacles(
                frame.centreline_map, pcb_data, config, [n for n in state.routed_net_ids if n not in own],
                state.remaining_net_ids, state.all_unrouted_net_ids, pair.p_net_id,
                pair.n_net_id, state.gnd_net_id, state.track_proximity_cache,
                state.layer_map, frame.extra_clearance,
                add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
                ripped_route_layer_costs=state.ripped_route_layer_costs,
                ripped_route_via_positions=state.ripped_route_via_positions)
            if hybrid:
                leg_obstacles, leg_fallback = hybrid_leg_maps(
                    frame.base_map, pcb_data, config,
                    [n for n in state.routed_net_ids if n not in own],
                    state.remaining_net_ids, state.all_unrouted_net_ids,
                    pair.p_net_id, pair.n_net_id, state.gnd_net_id,
                    state.track_proximity_cache, state.layer_map)
                res = _route_direct_coupled_middle(pcb_data, pair, config, obstacles,
                                                   config.layers, leg_obstacles=leg_obstacles,
                                                   leg_fallback=leg_fallback)
            else:
                with second_search():
                    res = route_diff_pair_with_obstacles(pcb_data, pair, config, obstacles,
                                                         frame.base_map, unrouted_stubs)
            if not res or res.get('failed') or res.get('probe_blocked'):
                why = 'no hybrid escape' if hybrid else 'no coupled route'
            elif res.get('polarity_fixed'):
                why = 'it would swap the pads'
            else:
                why = new_copper_refusal(res.get('new_segments', []), res.get('new_vias', []),
                                         pcb_data, config) or None
                if why is None:
                    add_route_to_pcb_data(pcb_data, res, debug_lines=config.debug_lines)
                    complete, rec = measured({**routed_results, pair.p_net_id: res,
                                              pair.n_net_id: res})
                    if not complete:
                        why = 'a member left with a disconnected pad'
                    elif rec is None or not rec.get('coupled'):
                        why = 'its copper is not coupled'
        if not why:
            break
        touched = list(dict.fromkeys(touched + committed_net_ids(res or {}, own)))
        print(f"  {pair_name}: not in the other order ({why})")
        pcb_data.segments, pcb_data.vias = list(lifted[0]), list(lifted[1])
        bump_copper_epoch(pcb_data)
    if why:
        for lst, items in board:
            lst[:] = items
        pcb_data.segments, pcb_data.vias = board[0][0], board[1][0]
        bump_copper_epoch(pcb_data)
        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                              pcb_data, config, touched)
        return False
    _annotate_pair_lengths(res, pair, pcb_data, config)
    refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                          pcb_data, config, committed_net_ids(res, own))
    state.results[:] = [res if r is hyb else r for r in state.results]
    for nid in own:
        routed_results[nid] = res
        state.track_proximity_cache[nid] = compute_track_proximity_for_net(
            pcb_data, nid, config, state.layer_map)
    record_pair_paths(state.routed_net_paths, pair, res)
    state.__dict__.setdefault('hand_swaps', []).append(dict(legs, pair=pair_name,
                                                            bare_pad=lift))
    pp, nn = legs['pads']
    print(f"  {GREEN}COUPLED: {pair_name} in place of its uncoupled hybrid, its legs at "
          f"{pp.component_ref}.{pp.pad_number}/{nn.component_ref}.{nn.pad_number} in the "
          f"other order ({len(legs['strip_segs'])} track(s), {len(legs['strip_vias'])} "
          f"via(s) mirrored in the line through the two pads"
          + ("; its bare-pad target swap lifted" if lift else '')
          + ("; a hybrid escape" if hybrid else '')
          + f"; coupled share {rec.get('coupled_share')}){RESET}")
    return True


def _route_chain(state, pair, pair_name, terminals, route=route_multipoint_diff_pair):
    """What ROUTE finds for a pair of several terminals, and what the run keeps of a pair it lays."""
    # #530: the multipoint router reads state.config / state.diff_pair_extra_clearance /
    # state.diff_pair_base_obstacles / state.base_obstacles, not the per-pair values, so a pair
    # whose gap was raised to its class clearance (or set by its class, #435) was chained at the
    # GLOBAL gap: a USB pair (class 0.2, --diff-pair-gap 0.13) announced 0.2 and shipped
    # 0.13 -> 222 KiCad clearance items. Hand it the pair's geometry for the duration of the call.
    saved = state.config, state.diff_pair_base_obstacles, state.diff_pair_extra_clearance, state.base_obstacles
    config, *_maps = frame = pair_frame(state, pair)
    state.config, state.diff_pair_base_obstacles, state.diff_pair_extra_clearance, state.base_obstacles = frame
    try:
        leg_results, merged, peeled = route(state, pair, pair_name, terminals)
    finally:
        state.config, state.diff_pair_base_obstacles, state.diff_pair_extra_clearance, state.base_obstacles = saved
    if leg_results is None:
        return leg_results, merged, peeled
    state.results.extend(leg_results)
    if peeled:
        # Terminals dropped from the coupled chain - far-apart (issue
        # #121) and/or electrically-short legs - connect single-ended.
        state.diff_pair_single_ended_nets[pair.p_net_id] = pair.p_net_name
        state.diff_pair_single_ended_nets[pair.n_net_id] = pair.n_net_name
    if merged is not None:
        for nid in (pair.p_net_id, pair.n_net_id):
            if nid in state.remaining_net_ids:
                state.remaining_net_ids.remove(nid)
            state.routed_net_ids.append(nid)
            state.track_proximity_cache[nid] = compute_track_proximity_for_net(state.pcb_data, nid, config, state.layer_map)
            state.routed_results[nid] = merged
            state.diff_pair_by_net_id[nid] = (pair_name, pair)
        record_pair_paths(state.routed_net_paths, pair, merged)
        # #806: the legs are on the board (committed per leg inside the
        # multipoint router); the working map must see them too.
        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache, state.pcb_data, config,
                              committed_net_ids(merged, (pair.p_net_id, pair.n_net_id)))
    return leg_results, merged, peeled


def make_room(state) -> int:
    """THE PAIRS THAT STOOD SHUT IN AT THEIR TURN (`shut_in_pairs`), each asked once
    more now that every pair has had its own and what was taken up is laid again
    (`_room_for_chain`) -> how many are laid. Done at its turn, the room one made
    was the ground of the pairs after it: on a crowded board one was won so and two
    lost, itself among those taken up later. Now nothing comes after it, and each
    exchange leaves the board better or as it was. One that is laid but for a leg
    (`left_mm`) is asked for as a whole."""
    won = 0
    for name, pair in dict(state.shut_in_pairs).items():
        part = state.routed_results.get(pair.p_net_id)
        if (part is None or part.get('left_mm')) and not (state.cancel_check and state.cancel_check()):
            got = _room_for_chain(state, pair, name, get_diff_pair_terminals(state.pcb_data, pair.p_net_id, pair.n_net_id))
            won += got is not None and part is None
    return won


def _room_for_chain(state, pair, pair_name, terminals):
    """A pair of several terminals (a connector, an ESD part, a chip) that has no
    coupled way takes up the laid pair that shuts its leg in, is laid, and the
    other is laid again: as a pair of two terminals does (`route_diff_pairs`). An
    HDMI pair, laid second, stood shut in behind its neighbour, which had come to
    its own pads round the other's; laid first, both had a way, and a shorter one.
    Shut in is a leg whose search ended for want of room next to one of its ends.
    One that ran out of steps has no single neighbour to blame: two such on a full
    board took up five pairs, for minutes, and won nothing.

    Both or neither: all is put back where one of them has no way, or where the
    ways of all together ask for more than before (`way_asked_mm`; two single lines
    are what the pair comes to where it is left). One given a way of 21 mm sent
    its neighbour round one of 82 mm instead of 22. Up to --max-ripup are
    taken up for one pair, and none takes up another in turn. Laid again, they pay
    nothing for ground that nets have contested (`uncontested`): no other is to
    come, and with that price one went 56 mm round its own row of 41, still free.
    -> the pair's result, or None."""
    from history_congestion import uncontested
    pcb_data, config = state.pcb_data, pair_frame(state, pair).config
    own = (pair.p_net_id, pair.n_net_id)
    kept = [(state.pair_diagnostics, {name: dict(diag) for name, diag in state.pair_diagnostics.items()}),
            (state.diff_pair_single_ended_nets, dict(state.diff_pair_single_ended_nets)),
            (state.polarity_swapped_pairs, set(state.polarity_swapped_pairs))]
    swaps, before, taken, merged = len(state.pad_swaps), two_single_lines_mm(terminals), [], None
    asked = lambda *of: way_asked_mm(state, *of, state.routed_results)                                          # noqa: E731

    def take_up(net_id, contest):
        return rip_up_net(
            net_id, pcb_data, state.routed_net_ids, state.routed_net_paths, state.routed_results, state.diff_pair_by_net_id,
            state.remaining_net_ids, state.results, config, state.track_proximity_cache, state.working_obstacles,
            state.net_obstacles_cache, state.ripped_route_layer_costs, state.ripped_route_via_positions, state.layer_map,
            history_conflict=contest)

    def lay():
        """(the first order of the chain alone: it is that one's leg the other stood in the way of)"""
        for net_id in own:                      # (what the try before said of them)
            state.diff_pair_single_ended_nets.pop(net_id, None)
        state.chain_blocked = None
        return _route_chain(state, pair, pair_name, terminals, lambda *given: _route_terminal_set(*given, orders=1))[1]

    print(f"\n{pair_name}, shut in at its turn, is asked for once more")
    part = state.routed_results.get(pair.p_net_id)      # (all of it but a leg)
    if part is not None:
        before = asked(pair_name, pair) + part['left_mm']
        part = take_up(pair.p_net_id, False)
    merged = lay()
    while merged is None and state.chain_blocked and len(taken) < config.max_rip_up_count:
        cells, source_xy, target_xy = state.chain_blocked
        blocker = next((b for b in analyze_frontier_blocking(
            cells, pcb_data, config, state.routed_net_paths, exclude_net_ids=set(own),
            extra_clearance=config.diff_pair_gap / 2, target_xy=target_xy, source_xy=source_xy)
            if b.net_id in state.routed_results and b.net_id in state.diff_pair_by_net_id
            and not rip_refusal(pcb_data, b.net_id, "diff-pair chain rip", state.diff_pair_by_net_id)), None)
        if blocker is None:
            break
        name, other = state.diff_pair_by_net_id[blocker.net_id]
        print(f"  {pair_name} is shut in: {name} taken up ({blocker.blocked_count} blocked cells) for another try")
        before += asked(name, other)
        taken.append((name, other, blocker.net_id, take_up(blocker.net_id, True)))
        merged = lay()
    names = ', '.join(name for name, *_was in taken)
    if merged is not None:
        rips, state.config.max_rip_up_count = state.config.max_rip_up_count, 0
        try:
            if taken:
                with uncontested(state.config):
                    route_diff_pairs(state, [(name, other) for name, other, *_was in taken])
        finally:
            state.config.max_rip_up_count = rips
        laid = [(name, other) for name, other, *_was in taken if other.p_net_id in state.routed_results]
        after = asked(pair_name, pair) + sum(asked(*q) for q in laid)
        if len(laid) == len(taken) and after < before:
            for key in ('outcome', 'reason', 'stage'):
                state.pair_diagnostics.get(pair_name, {}).pop(key, None)
            if taken:
                state.ripup_success_pairs.add(pair_name)
            print(f"  {pair_name} laid{f' first, then {names}' if taken else ''}: {after:.1f} mm asked for, {before:.1f} before")
            return merged
        print(f"  {pair_name} laid{' first' if taken else ''}: {after:.1f} mm asked for, {before:.1f} before" if len(laid) == len(taken) else
              f"  {pair_name} laid first: no way for all of {names}")
        for _name, q in (*reversed(laid), (pair_name, pair)):
            take_up(q.p_net_id, False)
    for swap in reversed(state.pad_swaps[swaps:]):
        undo_polarity_swap(pcb_data, swap)
    del state.pad_swaps[swaps:]
    for _name, _other, net_id, (saved, ids, was_in_results) in reversed(taken):
        restore_net(net_id, saved, ids, was_in_results, pcb_data, state.routed_net_ids, state.routed_net_paths,
                    state.routed_results, state.diff_pair_by_net_id, state.remaining_net_ids, state.results, config,
                    state.track_proximity_cache, state.layer_map, state.working_obstacles, state.net_obstacles_cache,
                    state.ripped_route_layer_costs, state.ripped_route_via_positions, refused_sink=state.collision_refused_net_ids)
    if part is not None:
        restore_net(pair.p_net_id, *part, pcb_data, state.routed_net_ids, state.routed_net_paths,
                    state.routed_results, state.diff_pair_by_net_id, state.remaining_net_ids, state.results, config,
                    state.track_proximity_cache, state.layer_map, state.working_obstacles, state.net_obstacles_cache,
                    state.ripped_route_layer_costs, state.ripped_route_via_positions, refused_sink=state.collision_refused_net_ids)
    for now, was in kept:
        now.clear()
        now.update(was)
    print(f"  {names} put back" if taken else f"  {pair_name} stays as it was")
    return None


def route_diff_pairs(
    state: RoutingState,
    diff_pair_ids_to_route: List[Tuple[str, DiffPairNet]],
) -> Tuple[int, int, float, int, int]:
    """
    Route all differential pairs.

    Args:
        state: The routing state object containing all shared state
        diff_pair_ids_to_route: List of (pair_name, pair) tuples to route

    Returns:
        Tuple of (successful, failed, total_time, total_iterations, route_index)
    """
    # Extract frequently-used state fields as local references
    pcb_data = state.pcb_data
    config = state.config
    routed_net_ids = state.routed_net_ids
    routed_net_paths = state.routed_net_paths
    routed_results = state.routed_results
    diff_pair_by_net_id = state.diff_pair_by_net_id
    track_proximity_cache = state.track_proximity_cache
    layer_map = state.layer_map
    reroute_queue = state.reroute_queue
    queued_net_ids = state.queued_net_ids
    polarity_swapped_pairs = state.polarity_swapped_pairs
    polarity_swap_denied_pairs = state.polarity_swap_denied_pairs
    rip_and_retry_history = state.rip_and_retry_history
    ripup_success_pairs = state.ripup_success_pairs
    remaining_net_ids = state.remaining_net_ids
    results = state.results
    pad_swaps = state.pad_swaps
    all_unrouted_net_ids = state.all_unrouted_net_ids
    gnd_net_id = state.gnd_net_id
    base_obstacles = state.base_obstacles
    diff_pair_base_obstacles = state.diff_pair_base_obstacles
    diff_pair_extra_clearance = state.diff_pair_extra_clearance
    enable_layer_switch = state.enable_layer_switch
    all_swap_vias = state.all_swap_vias
    all_segment_modifications = state.all_segment_modifications
    target_swaps = state.target_swaps
    total_routes = state.total_routes

    # Counters
    successful = 0
    failed = 0
    total_time = 0.0
    total_iterations = 0
    route_index = 0

    # Cache for obstacle cells - persists across retry iterations for performance
    obstacle_cache = {}

    user_cancelled = False

    # Mutable work queue (was a plain for-loop): a pair ripped to clear a graze (#246)
    # is re-inserted right after the current pair so it re-routes IMMEDIATELY (with only
    # the pairs routed so far committed), not deferred to the end-of-run reroute queue
    # where the board is fully congested.
    _pair_queue = list(diff_pair_ids_to_route)
    _qi = 0
    # Local graze-rip ancestry (#246): {ripped canonical id -> set of ripper canonical
    # ids}. Stops the immediate-reroute re-queue from ping-ponging (A rips B and
    # re-queues B; B rips A and re-queues A; ...). The global DIFF_PAIR_RIP_GUARD is OFF
    # by default, so diff_pair_rip_exclude only blocks a pair ripping ITSELF -- this
    # guard, always on, blocks a net from graze-ripping a pair that already ripped it.
    # Each ordered (ripper, ripped) pair is recorded at most once, so it terminates.
    _graze_ancestry = {}
    while _qi < len(_pair_queue):
        pair_name, pair = _pair_queue[_qi]
        _qi += 1
        # #435, #1936: each pair routes at its OWN geometry (its net class's
        # diff_pair_width / diff_pair_gap where the CLI / GUI gave none, or a
        # width and a gap for each layer), on maps with a channel made for it
        # (`pair_geometry.pair_frame`). Only the geometry's own settings differ
        # from the run's, so the whole iteration uses them; a pair without a
        # geometry of its own gets the run's own settings and maps.
        config, diff_pair_base_obstacles, diff_pair_extra_clearance, base_obstacles = \
            pair_frame(state, pair)
        # Check for cancellation request
        if state.cancel_check is not None and state.cancel_check():
            print("\nRouting cancelled by user")
            user_cancelled = True
            break

        route_index += 1
        failed_str = f" ({failed} failed)" if failed > 0 else ""
        print(f"\n[{route_index}/{total_routes}{failed_str}] Routing diff pair {pair_name}")
        print(f"  P: {pair.p_net_name} (id={pair.p_net_id})")
        print(f"  N: {pair.n_net_name} (id={pair.n_net_id})")

        # Update progress
        if state.progress_callback is not None:
            msg = pair_name
            if failed > 0:
                msg += f" ({failed} failed)"
            state.progress_callback(route_index, total_routes, msg)

        # Periodic memory reporting (every 5 diff pairs)
        if config.debug_memory and (route_index % 5 == 1 or route_index == len(diff_pair_ids_to_route)):
            current_mem = get_process_memory_mb()
            prox_cache_mb = estimate_track_proximity_cache_mb(track_proximity_cache)
            print(f"[MEMORY] Diff pair {route_index}/{len(diff_pair_ids_to_route)}: {current_mem:.1f} MB total, "
                  f"track_proximity_cache: {prox_cache_mb:.1f} MB ({len(track_proximity_cache)} nets)")

        start_time = time.time()

        # Multi-point pairs (3+ pad-pair terminals) are routed as a chain of
        # legs - a pair cannot tap mid-track without P/N crossing
        terminals = get_diff_pair_terminals(pcb_data, pair.p_net_id, pair.n_net_id)

        # A 2-terminal pair is a single leg: if it is electrically short, coupling
        # gains nothing (and tangles through clustered connector pads), so leave
        # the whole pair for the single-ended follow-up pass. Short counts the
        # members' own escape copper (#1362): escapes that lead away from the
        # far terminal make the pair long, and it routes coupled from their tips.
        _pad_short = (len(terminals) == 2
                      and leg_electrically_short(terminals[0], terminals[1], config))
        if _pad_short and not pair_leg_electrically_short(
                pcb_data, terminals[0], terminals[1], config):
            print(f"  Short pad to pad, but its own escape copper makes each member "
                  f"run >= {diff_pair_min_coupled_length(config):.1f}mm - routing "
                  f"coupled from the escape tips")
        elif _pad_short:
            print(f"  Electrically short ({diff_pair_min_coupled_length(config):.1f}mm "
                  f"coupled floor) - routing single-ended instead of coupled")
            state.diff_pair_single_ended_nets[pair.p_net_id] = pair.p_net_name
            state.diff_pair_single_ended_nets[pair.n_net_id] = pair.n_net_name
            record_pair_diag(state, pair_name, outcome='deferred',
                             reason='electrically-short', stage='pre-route')
            total_time += time.time() - start_time
            continue

        if len(terminals) > 2:
            # The deferred branch below reads this reason back, so one left by
            # an earlier attempt must not outlive it. A guard: no caller routes
            # a deferred pair twice on one state today (the bare-pad retry
            # pass skips a pair already left to single-ended, and the #246
            # re-queue only takes a pair whose copper was ripped).
            _diag = state.pair_diagnostics.get(pair_name, {})
            if _diag.get('reason') == 'coupled-route-failed':
                del _diag['reason']
            leg_results, merged, peeled = _route_chain(state, pair, pair_name, terminals)
            if state.chain_blocked and (merged is None or merged.get('left_mm')):
                state.shut_in_pairs.append((pair_name, pair))
            elapsed = time.time() - start_time
            total_time += elapsed
            if leg_results is None:
                # Genuine multi-point failure (a coupled leg could not route).
                print(f"  {RED}MULTI-POINT ROUTE FAILED ({len(terminals) - 1} legs needed){RESET}")
                record_pair_diag(state, pair_name, outcome='failed',
                                 reason='multipoint-leg-failure', stage='multipoint')
                failed += 1
                continue
            if merged is not None:
                total_segs = len(merged['new_segments'])
                total_legs = len(leg_results)
                print(f"  SUCCESS: {total_legs} legs, {total_segs} segments, "
                      f"{merged['iterations']} iterations ({elapsed:.2f}s)")
                successful += 1
                total_iterations += merged['iterations']
                invalidate_obstacle_cache(obstacle_cache, pair.p_net_id)
                invalidate_obstacle_cache(obstacle_cache, pair.n_net_id)
            else:
                # No leg was coupled - every leg was electrically short, or no
                # coupled chain routed (#165, reason recorded by the router) -
                # and the whole pair was deferred (peeled set above). The
                # single-ended follow-up pass connects it.
                if state.pair_diagnostics.get(pair_name, {}).get('reason') == 'coupled-route-failed':
                    print(f"  Coupled legs failed - whole pair left for single-ended")
                else:
                    print(f"  All {len(terminals) - 1} legs electrically short - "
                          f"whole pair left for single-ended")
                    record_pair_diag(state, pair_name, outcome='deferred',
                                     reason='electrically-short', stage='multipoint')
            continue

        # Build complete obstacle map for diff pair routing
        obstacles, unrouted_stubs = build_diff_pair_obstacles(
            diff_pair_base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
            all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, gnd_net_id,
            track_proximity_cache, layer_map, diff_pair_extra_clearance,
            add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
            ripped_route_layer_costs=state.ripped_route_layer_costs,
            ripped_route_via_positions=state.ripped_route_via_positions
        )

        # Get source/target coordinates for blocking analysis (center of P/N endpoints)
        sources, targets, _ = get_diff_pair_endpoints(pcb_data, pair.p_net_id, pair.n_net_id, config)
        source_xy = None
        target_xy = None
        if sources:
            src = sources[0]
            source_xy = ((src[5] + src[7]) / 2, (src[6] + src[8]) / 2)
        if targets:
            tgt = targets[0]
            target_xy = ((tgt[5] + tgt[7]) / 2, (tgt[6] + tgt[8]) / 2)

        # Route the differential pair
        result = route_diff_pair_with_obstacles(pcb_data, pair, config, obstacles, base_obstacles,
                                                 unrouted_stubs)

        # Connector/offset-graze rip-up (#246): the route was rejected because its
        # emitted geometry would graze/cross a committed FOREIGN net (the pose router
        # only validates the centerline, so the offset can cross an existing track
        # unseen -- e.g. D2's offset across D3's committed leg). There are no blocked
        # cells to analyse (the route succeeded then was rejected post-hoc), so rip the
        # NAMED grazed net as a blocker, re-route this pair clean, and queue the ripped
        # net to re-route later (it will then avoid this pair's committed copper).
        graze_ripped_items = []
        graze_attempts = 0
        while (result and result.get('connector_graze')
               and result.get('graze_net_id') is not None
               and graze_attempts < config.max_rip_up_count):
            graze_attempts += 1
            gnet = result['graze_net_id']
            canonical = get_canonical_net_id(gnet, diff_pair_by_net_id)
            self_canon = pair.p_net_id  # this pair's canonical id (p_net_id)
            if (gnet not in routed_results
                    or canonical in diff_pair_rip_exclude(state, pair.p_net_id, pair.n_net_id)
                    or canonical in _graze_ancestry.get(self_canon, ())
                    or rip_refusal(pcb_data, gnet, "diff-pair graze rip",
                                   diff_pair_by_net_id)):
                break  # not ours to rip, the global guard forbids it, or it would
                       # ping-pong (the grazed net already graze-ripped this pair)
            print(f"  Route would graze net {gnet}; ripping it to route {pair_name} "
                  f"first, then re-routing it (#246)")
            grazed_pair_info = diff_pair_by_net_id.get(gnet)  # (name, pair) -- before rip
            saved_result, ripped_ids, was_in_results = rip_up_net(
                gnet, pcb_data, routed_net_ids, routed_net_paths,
                routed_results, diff_pair_by_net_id, remaining_net_ids,
                results, config, track_proximity_cache,
                state.working_obstacles, state.net_obstacles_cache,
                state.ripped_route_layer_costs, state.ripped_route_via_positions,
                layer_map)
            graze_ripped_items.append((gnet, saved_result, ripped_ids, was_in_results,
                                       grazed_pair_info))
            # Record so the ripped net can't graze-rip THIS pair back (ping-pong guard).
            _graze_ancestry.setdefault(canonical, set()).add(self_canon)
            for rid in (ripped_ids or []):
                record_pair_rip_ancestry(state, pair.p_net_id, pair.n_net_id, rid)
            obstacles, _ = build_diff_pair_obstacles(
                diff_pair_base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
                all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, gnd_net_id,
                track_proximity_cache, layer_map, diff_pair_extra_clearance,
                add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
                ripped_route_layer_costs=state.ripped_route_layer_costs,
                ripped_route_via_positions=state.ripped_route_via_positions)
            result = route_diff_pair_with_obstacles(pcb_data, pair, config, obstacles,
                                                    base_obstacles, unrouted_stubs)
            result = leave_ways_on(
                state, pair, config, result, lambda: route_afresh(
                    state, pair, config, diff_pair_base_obstacles, diff_pair_extra_clearance),
                ripped={i for _n, _saved, ids, _in, _pair in graze_ripped_items for i in ids or ()})
        if graze_ripped_items:
            clean = (result and not result.get('failed')
                     and not result.get('probe_blocked') and not result.get('connector_graze'))
            if clean:
                for gnet, _sr, _ri, was_in_results, grazed_pair_info in graze_ripped_items:
                    # Committed rip: custody of the pre-rip copper in case the
                    # reroute never lands (casualties-only final reconcile).
                    record_casualty(state, gnet, _sr, _ri, was_in_results)
                    if was_in_results:
                        successful -= 1
                    if grazed_pair_info is not None:
                        # Re-route the ripped DIFF PAIR right NOW: insert it at the next
                        # queue slot so it routes immediately (with only pairs so far +
                        # this pair committed), not at the end where the board is full.
                        _pair_queue.insert(_qi, grazed_pair_info)
                    elif gnet not in queued_net_ids:
                        net = pcb_data.nets.get(gnet)
                        reroute_queue.append(('single', net.name if net else f"Net {gnet}", gnet))
                        queued_net_ids.add(gnet)
            else:
                # rip-up didn't produce a clean route -> restore the ripped net(s).
                # #1651: every undo of a rip_up_net goes through restore_net, its
                # inverse, which puts back what the rip took: the routed paths
                # blocker analysis reads, the working-map entry and the
                # registry entries.
                for gnet, _sr, _ri, was_in_results, _gp in reversed(graze_ripped_items):
                    restore_net(gnet, _sr, _ri, was_in_results,
                                pcb_data, routed_net_ids, routed_net_paths,
                                routed_results, diff_pair_by_net_id, remaining_net_ids,
                                results, config, track_proximity_cache, layer_map,
                                state.working_obstacles, state.net_obstacles_cache,
                                state.ripped_route_layer_costs, state.ripped_route_via_positions,
                                refused_sink=state.collision_refused_net_ids)

        # Handle probe_blocked: try progressive rip-up before full route
        probe_ripup_attempts = 0
        probe_ripped_items = []
        while result and result.get('probe_blocked') and probe_ripup_attempts < config.max_rip_up_count:
            blocked_at = result.get('blocked_at', 'unknown')
            blocked_cells = result.pop('blocked_cells', [])
            probe_direction = result.get('direction', 'unknown')

            if not blocked_cells:
                print(f"  Probe {probe_direction} blocked at {blocked_at} but no blocked cells to analyze")
                break

            # Analyze which routed nets are blocking
            blockers = analyze_frontier_blocking(
                blocked_cells, pcb_data, config, routed_net_paths,
                exclude_net_ids=diff_pair_rip_exclude(state, pair.p_net_id, pair.n_net_id),
                extra_clearance=config.diff_pair_gap / 2,
                target_xy=target_xy,
                source_xy=source_xy,
                obstacle_cache=obstacle_cache
            )

            # Filter to rippable blockers (only those we've routed)
            rippable_blockers = []
            seen_canonical_ids = set()
            for b in blockers:
                canonical = get_canonical_net_id(b.net_id, diff_pair_by_net_id)
                if (canonical not in seen_canonical_ids and b.net_id in routed_results
                        and not rip_refusal(pcb_data, b.net_id, "diff-pair probe rip",
                                            diff_pair_by_net_id)):
                    seen_canonical_ids.add(canonical)
                    rippable_blockers.append(b)

            if not rippable_blockers:
                print(f"  Probe {probe_direction} blocked at {blocked_at} but no rippable blockers found")
                # Restore any nets that were ripped in previous attempts
                if probe_ripped_items:
                    print(f"    Restoring {len(probe_ripped_items)} previously ripped net(s)")
                    for ripped_blocker, ripped_saved, ripped_ids_item, ripped_was_in_results in reversed(probe_ripped_items):
                        restore_net(ripped_blocker.net_id, ripped_saved, ripped_ids_item,
                                    ripped_was_in_results,
                                    pcb_data, routed_net_ids, routed_net_paths,
                                    routed_results, diff_pair_by_net_id, remaining_net_ids,
                                    results, config, track_proximity_cache, layer_map,
                                    state.working_obstacles, state.net_obstacles_cache,
                                    state.ripped_route_layer_costs, state.ripped_route_via_positions,
                                    refused_sink=state.collision_refused_net_ids)
                    probe_ripped_items.clear()
                # Convert to failed result so normal failure handling takes over
                result = {
                    'failed': True,
                    'iterations': result.get('iterations', 0),
                    'blocked_cells_forward': blocked_cells if probe_direction == 'forward' else [],
                    'blocked_cells_backward': blocked_cells if probe_direction == 'backward' else [],
                }
                break

            probe_ripup_attempts += 1
            print(f"  Probe blocked at {blocked_at}, rip-up attempt {probe_ripup_attempts}/{config.max_rip_up_count}")

            # Rip up the top blocker
            blocker = rippable_blockers[0]
            print(f"    Ripping up {blocker.net_name} ({blocker.blocked_count} blocked cells)")

            saved_result, ripped_ids, was_in_results = rip_up_net(
                blocker.net_id, pcb_data, routed_net_ids, routed_net_paths,
                routed_results, diff_pair_by_net_id, remaining_net_ids,
                results, config, track_proximity_cache,
                state.working_obstacles, state.net_obstacles_cache,
                state.ripped_route_layer_costs, state.ripped_route_via_positions,
                layer_map
            )
            probe_ripped_items.append((blocker, saved_result, ripped_ids, was_in_results))
            # Cycle guard (issue #219): this pair ripped these nets, so they must
            # not rip either half back when they later re-route.
            for rid in (ripped_ids or []):
                record_pair_rip_ancestry(state, pair.p_net_id, pair.n_net_id, rid)

            # Rebuild obstacles without ripped net
            retry_obstacles, _ = build_diff_pair_obstacles(
                diff_pair_base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
                all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, gnd_net_id,
                track_proximity_cache, layer_map, diff_pair_extra_clearance,
                add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
                ripped_route_layer_costs=state.ripped_route_layer_costs,
                ripped_route_via_positions=state.ripped_route_via_positions
            )

            # Retry the route
            result = route_diff_pair_with_obstacles(pcb_data, pair, config, retry_obstacles, base_obstacles,
                                                     unrouted_stubs)
            if result and not result.get('failed') and not result.get('probe_blocked'):
                result = leave_ways_on(
                    state, pair, config, result, lambda: route_afresh(
                        state, pair, config, diff_pair_base_obstacles, diff_pair_extra_clearance),
                    ripped={i for _b, _saved, ids, _in in probe_ripped_items for i in ids or ()})

            # If retry succeeded, queue ALL ripped nets for re-routing
            if result and not result.get('failed') and not result.get('probe_blocked'):
                for ripped_blocker, ripped_saved, ripped_ids_item, ripped_was_in_results in probe_ripped_items:
                    record_casualty(state, ripped_blocker.net_id, ripped_saved,
                                    ripped_ids_item, ripped_was_in_results)
                    if ripped_was_in_results:
                        successful -= 1
                    if ripped_blocker.net_id in diff_pair_by_net_id:
                        ripped_pair_name, ripped_pair = diff_pair_by_net_id[ripped_blocker.net_id]
                        canonical_id = ripped_pair.p_net_id
                        if canonical_id not in queued_net_ids:
                            reroute_queue.append(('diff_pair', ripped_pair_name, ripped_pair))
                            queued_net_ids.add(canonical_id)
                    else:
                        if ripped_blocker.net_id not in queued_net_ids:
                            reroute_queue.append(('single', ripped_blocker.net_name, ripped_blocker.net_id))
                            queued_net_ids.add(ripped_blocker.net_id)
                ripup_success_pairs.add(pair_name)
                print(f"    Probe rip-up succeeded, {len(probe_ripped_items)} net(s) queued for re-routing")
            elif result and result.get('probe_blocked'):
                print(f"    Still blocked after rip-up, trying next...")
            else:
                # Route failed completely - restore ALL ripped nets
                print(f"    Probe rip-up didn't help, restoring {len(probe_ripped_items)} net(s)")
                for ripped_blocker, ripped_saved, ripped_ids_item, ripped_was_in_results in reversed(probe_ripped_items):
                    restore_net(ripped_blocker.net_id, ripped_saved, ripped_ids_item,
                                ripped_was_in_results,
                                pcb_data, routed_net_ids, routed_net_paths,
                                routed_results, diff_pair_by_net_id, remaining_net_ids,
                                results, config, track_proximity_cache, layer_map,
                                state.working_obstacles, state.net_obstacles_cache,
                                state.ripped_route_layer_costs, state.ripped_route_via_positions,
                                refused_sink=state.collision_refused_net_ids)
                probe_ripped_items.clear()
                break

        # If probe rip-up exhausted attempts without success, restore all and try full route
        if result and result.get('probe_blocked'):
            print(f"  Probe blocked after {probe_ripup_attempts} rip-up attempts, restoring {len(probe_ripped_items)} net(s), trying full route...")
            for ripped_blocker, ripped_saved, ripped_ids_item, ripped_was_in_results in reversed(probe_ripped_items):
                restore_net(ripped_blocker.net_id, ripped_saved, ripped_ids_item,
                            ripped_was_in_results,
                            pcb_data, routed_net_ids, routed_net_paths,
                            routed_results, diff_pair_by_net_id, remaining_net_ids,
                            results, config, track_proximity_cache, layer_map,
                            state.working_obstacles, state.net_obstacles_cache,
                            state.ripped_route_layer_costs, state.ripped_route_via_positions,
                            refused_sink=state.collision_refused_net_ids)
            result = {
                'failed': True,
                'iterations': result.get('iterations', 0),
                'blocked_cells_forward': result.get('blocked_cells', []) if result.get('direction') == 'forward' else [],
                'blocked_cells_backward': result.get('blocked_cells', []) if result.get('direction') == 'backward' else [],
            }

        elapsed = time.time() - start_time
        total_time += elapsed

        if result and not result.get('failed'):
            # #215: if the standard coupled route pinches its own P/N below
            # clearance at the terminal connectors, re-route via the hybrid
            # (clean coupled middle + single-ended legs) and take it if cleaner.
            result = _maybe_swap_to_hybrid(
                result, pair, pcb_data, config, obstacles, base_obstacles,
                routed_net_ids, remaining_net_ids, all_unrouted_net_ids,
                gnd_net_id, track_proximity_cache, layer_map)
            result = leave_ways_on(state, pair, config, result, lambda: route_afresh(
                state, pair, config, diff_pair_base_obstacles, diff_pair_extra_clearance))
            # Calculate actual routed length from segments (includes connectors and via barrels)
            new_segments = result.get('new_segments', [])
            new_vias = result.get('new_vias', [])
            p_segments = [s for s in new_segments if s.net_id == pair.p_net_id]
            n_segments = [s for s in new_segments if s.net_id == pair.n_net_id]
            p_vias = [v for v in new_vias if v.net_id == pair.p_net_id]
            n_vias = [v for v in new_vias if v.net_id == pair.n_net_id]
            p_routed_length = calculate_route_length(p_segments, p_vias, pcb_data)
            n_routed_length = calculate_route_length(n_segments, n_vias, pcb_data)
            centerline_length = (p_routed_length + n_routed_length) / 2

            # Calculate stub lengths for pad-to-pad measurement
            # Use pre-calculated stub lengths from routing, accounting for polarity swap
            p_src_stub = result.get('p_src_stub_length', 0.0)
            p_tgt_stub = result.get('p_tgt_stub_length', 0.0)
            n_src_stub = result.get('n_src_stub_length', 0.0)
            n_tgt_stub = result.get('n_tgt_stub_length', 0.0)

            polarity_fixed = result.get('polarity_fixed', False)
            if polarity_fixed:
                # After swap: P gets P_source + N_target, N gets N_source + P_target
                p_stub_length = p_src_stub + n_tgt_stub
                n_stub_length = n_src_stub + p_tgt_stub
            else:
                p_stub_length = p_src_stub + p_tgt_stub
                n_stub_length = n_src_stub + n_tgt_stub
            avg_stub_length = (p_stub_length + n_stub_length) / 2

            # Store lengths for length matching
            result['centerline_length'] = centerline_length
            result['stub_length'] = avg_stub_length
            result['p_stub_length'] = p_stub_length
            result['n_stub_length'] = n_stub_length
            result['p_routed_length'] = p_routed_length
            result['n_routed_length'] = n_routed_length
            # For inter-pair matching: use max(P,N) total if intra-pair will equalize them, else use average
            if intra_pair_on(config, pair.p_net_id):
                p_total = p_routed_length + p_stub_length
                n_total = n_routed_length + n_stub_length
                result['route_length'] = max(p_total, n_total)
            else:
                result['route_length'] = centerline_length + avg_stub_length

            print(f"  SUCCESS: {len(result['new_segments'])} segments, {len(result['new_vias'])} vias, {result['iterations']} iterations ({elapsed:.2f}s)")
            print(f"    Centerline length: {centerline_length:.3f}mm, stub length: {avg_stub_length:.3f}mm, total: {result['route_length']:.3f}mm")
            results.append(result)
            successful += 1
            total_iterations += result['iterations']
            if result.get('polarity_swap_denied'):
                polarity_swap_denied_pairs.add(pair_name)

            # Check if polarity was fixed
            apply_polarity_swap(pcb_data, result, pad_swaps, pair_name, polarity_swapped_pairs)

            add_route_to_pcb_data(pcb_data, result, debug_lines=config.debug_lines)
            # #806: keep the persistent working map in step with the commit
            # (the single-ended loop's contract), or every later search on
            # that map -- a ripped victim's reroute, a terminal restore --
            # runs blind to this pair's copper. Every net the commit touched:
            # the pair's GND return vias ride on the return net.
            refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                                  pcb_data, config,
                                  committed_net_ids(result, (pair.p_net_id, pair.n_net_id)))

            if pair.p_net_id in remaining_net_ids:
                remaining_net_ids.remove(pair.p_net_id)
            if pair.n_net_id in remaining_net_ids:
                remaining_net_ids.remove(pair.n_net_id)
            routed_net_ids.append(pair.p_net_id)
            routed_net_ids.append(pair.n_net_id)
            track_proximity_cache[pair.p_net_id] = compute_track_proximity_for_net(pcb_data, pair.p_net_id, config, layer_map)
            track_proximity_cache[pair.n_net_id] = compute_track_proximity_for_net(pcb_data, pair.n_net_id, config, layer_map)
            record_pair_paths(routed_net_paths, pair, result)
            routed_results[pair.p_net_id] = result
            routed_results[pair.n_net_id] = result
            diff_pair_by_net_id[pair.p_net_id] = (pair_name, pair)
            diff_pair_by_net_id[pair.n_net_id] = (pair_name, pair)
            # Invalidate cache entries since we added segments
            invalidate_obstacle_cache(obstacle_cache, pair.p_net_id)
            invalidate_obstacle_cache(obstacle_cache, pair.n_net_id)
        else:
            iterations = result['iterations'] if result else 0
            polarity_skip = bool(result and result.get('polarity_skip'))
            # Classify BEFORE the blocked_cells_* pops below strip the evidence
            # (per-pair JSON diagnostics; refined to 'congestion' if rippable
            # blockers turn up in the analysis).
            fail_reason = classify_diff_pair_failure(result)
            fail_blockers = []
            if result and result.get('polarity_swap_denied'):
                polarity_swap_denied_pairs.add(pair_name)
            if polarity_skip:
                # The coupled route gave up on a polarity mismatch: every
                # candidate of the ladder failed (its verdict line above says
                # which ran and why). Rip-up and layer swaps cannot resolve
                # polarity, so the rescue machinery is skipped; the hybrid
                # escape, whose terminal legs resolve polarity at the pads,
                # runs next, then the single-ended follow-up (#1576: this
                # said "SKIPPED - ... not allowed" whatever the policy was).
                # #1802: "denied" only when the swap, routed as a probe,
                # would have coupled the pair
                _why = ("polarity swap needed but not allowed for this pair "
                        "(--polarity-swap-nets): the swap would route, no other "
                        "candidate routed clean"
                        if result.get('polarity_swap_denied') else
                        "polarity mismatch, and no candidate routed clean")
                _next = ("trying the hybrid escape" if config.diff_pair_hybrid_escape
                         else "deferring to the single-ended follow-up")
                print(f"  {RED}COUPLED ROUTE FAILED - {_why}; {_next}{RESET}")
            else:
                print(f"  FAILED: Could not find route ({elapsed:.2f}s)")
            total_iterations += iterations

            # Try rip-up and reroute with progressive N+1
            ripped_up = False
            # #764: a pair whose terminal needs a coupled fanout cannot be helped
            # by ripping neighbours -- no amount of freed copper makes the pair fit
            # a corridor its own geometry forbids. Skip the rip ladder and let the
            # needs-fanout diagnosis stand.
            if result and result.get('needs_fanout'):
                _adv = (result.get('fanout_diag') or {}).get('advice')
                if _adv:
                    print(_adv)
                print(f"  Skipping rip-up: no amount of freed copper makes this pair "
                      f"fit a corridor its own geometry forbids (#764)")
            elif not polarity_skip and routed_net_paths and result:
                # Find the direction that failed faster
                fwd_iters = result.get('iterations_forward', 0)
                bwd_iters = result.get('iterations_backward', 0)
                fwd_cells = result.pop('blocked_cells_forward', [])
                bwd_cells = result.pop('blocked_cells_backward', [])

                # Check for setback failure
                is_setback_failure = (fwd_iters == 0 and bwd_iters == 0 and (fwd_cells or bwd_cells))

                if is_setback_failure:
                    blocked_cells = list(set(fwd_cells + bwd_cells))
                    if blocked_cells:
                        print(f"  Setback blocked ({len(blocked_cells)} blocked cells)")
                elif fwd_iters > 0 and (bwd_iters == 0 or fwd_iters <= bwd_iters):
                    fastest_dir = 'forward'
                    blocked_cells = fwd_cells
                    dir_iters = fwd_iters
                    if blocked_cells:
                        print(f"  {fastest_dir.capitalize()} direction failed fastest ({dir_iters} iterations, {len(blocked_cells)} blocked cells)")
                else:
                    fastest_dir = 'backward'
                    blocked_cells = bwd_cells
                    dir_iters = bwd_iters
                    if blocked_cells:
                        print(f"  {fastest_dir.capitalize()} direction failed fastest ({dir_iters} iterations, {len(blocked_cells)} blocked cells)")

                # Analyze blocking
                if blocked_cells:
                    blockers = analyze_frontier_blocking(
                        blocked_cells, pcb_data, config, routed_net_paths,
                        exclude_net_ids=diff_pair_rip_exclude(state, pair.p_net_id, pair.n_net_id),
                        extra_clearance=diff_pair_extra_clearance,
                        target_xy=target_xy,
                        source_xy=source_xy,
                        obstacle_cache=obstacle_cache
                    )
                    print_blocking_analysis(blockers)

                    rippable_blockers, seen_canonical_ids = filter_rippable_blockers(
                        blockers, routed_results, diff_pair_by_net_id, get_canonical_net_id,
                        pcb_data=pcb_data, context="diff-pair rip ladder"
                    )
                    if rippable_blockers:
                        # Committed copper blocks the path: congestion, not a
                        # router deficiency (diagnostics refinement).
                        fail_reason = 'congestion'
                        fail_blockers = custody_blocker_names(rippable_blockers,
                                                              diff_pair_by_net_id)

                    # Progressive rip-up: try N=1, then N=2, etc
                    current_canonical = pair.p_net_id
                    ripped_items = []
                    ripped_canonical_ids = set()
                    retry_succeeded = False
                    last_retry_blocked_cells = blocked_cells

                    for N in range(1, config.max_rip_up_count + 1):
                        if N > 1 and last_retry_blocked_cells:
                            print(f"  Re-analyzing {len(last_retry_blocked_cells)} blocked cells from N={N-1} retry:")
                            fresh_blockers = analyze_frontier_blocking(
                                last_retry_blocked_cells, pcb_data, config, routed_net_paths,
                                exclude_net_ids=diff_pair_rip_exclude(state, pair.p_net_id, pair.n_net_id),
                                extra_clearance=diff_pair_extra_clearance,
                                target_xy=target_xy,
                                source_xy=source_xy,
                                obstacle_cache=obstacle_cache
                            )
                            print_blocking_analysis(fresh_blockers, prefix="    ")
                            next_blocker = None
                            for b in fresh_blockers:
                                if b.net_id in routed_results and not rip_refusal(
                                        pcb_data, b.net_id, "diff-pair rip ladder", diff_pair_by_net_id):
                                    canonical = get_canonical_net_id(b.net_id, diff_pair_by_net_id)
                                    if canonical not in ripped_canonical_ids:
                                        next_blocker = b
                                        break
                            if next_blocker is None:
                                print(f"  No additional rippable blockers from retry analysis")
                                break
                            next_canonical = get_canonical_net_id(next_blocker.net_id, diff_pair_by_net_id)
                            if next_canonical not in seen_canonical_ids:
                                seen_canonical_ids.add(next_canonical)
                                rippable_blockers.append(next_blocker)
                            for idx, b in enumerate(rippable_blockers):
                                if get_canonical_net_id(b.net_id, diff_pair_by_net_id) == next_canonical:
                                    if idx != N - 1 and N - 1 < len(rippable_blockers):
                                        rippable_blockers[idx], rippable_blockers[N-1] = rippable_blockers[N-1], rippable_blockers[idx]
                                    break

                        if N > len(rippable_blockers):
                            break

                        blocker_canonicals = frozenset(
                            get_canonical_net_id(rippable_blockers[i].net_id, diff_pair_by_net_id)
                            for i in range(N)
                        )
                        if (current_canonical, blocker_canonicals) in rip_and_retry_history:
                            blocker_names = []
                            for i in range(N):
                                b = rippable_blockers[i]
                                if b.net_id in diff_pair_by_net_id:
                                    blocker_names.append(diff_pair_by_net_id[b.net_id][0])
                                else:
                                    blocker_names.append(b.net_name)
                            if len(blocker_names) == 1:
                                blockers_str = blocker_names[0]
                            else:
                                blockers_str = "{" + ", ".join(blocker_names) + "}"
                            print(f"  Skipping N={N}: already tried ripping {blockers_str} for {pair_name}")
                            continue

                        rip_successful = True
                        new_ripped_this_level = []

                        if N == 1:
                            blocker = rippable_blockers[0]
                            if blocker.net_id in diff_pair_by_net_id:
                                ripped_pair_name_tmp, _ = diff_pair_by_net_id[blocker.net_id]
                                print(f"  Ripping up diff pair {ripped_pair_name_tmp} (P and N) to retry...")
                            else:
                                print(f"  Ripping up {blocker.net_name} to retry...")
                        else:
                            blocker = rippable_blockers[N-1]
                            if blocker.net_id in diff_pair_by_net_id:
                                ripped_pair_name_tmp, _ = diff_pair_by_net_id[blocker.net_id]
                                print(f"  Extending to N={N}: ripping diff pair {ripped_pair_name_tmp}...")
                            else:
                                print(f"  Extending to N={N}: ripping {blocker.net_name}...")

                        for i in range(len(ripped_items), N):
                            blocker = rippable_blockers[i]
                            if blocker.net_id not in routed_results:
                                continue
                            saved_result, ripped_ids, was_in_results = rip_up_net(
                                blocker.net_id, pcb_data, routed_net_ids, routed_net_paths,
                                routed_results, diff_pair_by_net_id, remaining_net_ids,
                                results, config, track_proximity_cache,
                                state.working_obstacles, state.net_obstacles_cache,
                                state.ripped_route_layer_costs, state.ripped_route_via_positions,
                                layer_map
                            )
                            if saved_result is None:
                                rip_successful = False
                                break
                            ripped_items.append((blocker.net_id, saved_result, ripped_ids, was_in_results))
                            new_ripped_this_level.append((blocker.net_id, saved_result, ripped_ids, was_in_results))
                            ripped_canonical_ids.add(get_canonical_net_id(blocker.net_id, diff_pair_by_net_id))
                            # Invalidate obstacle cache for ripped nets
                            for rid in ripped_ids:
                                invalidate_obstacle_cache(obstacle_cache, rid)
                                # Cycle guard (issue #219): this pair ripped rid,
                                # so rid must not rip either half back.
                                record_pair_rip_ancestry(state, pair.p_net_id,
                                                         pair.n_net_id, rid)
                            if was_in_results:
                                successful -= 1
                            if blocker.net_id in diff_pair_by_net_id:
                                ripped_pair_name_tmp, _ = diff_pair_by_net_id[blocker.net_id]
                                print(f"    Ripped diff pair {ripped_pair_name_tmp}")
                            else:
                                print(f"    Ripped {blocker.net_name}")

                        if not rip_successful:
                            for net_id, saved_result, ripped_ids, was_in_results in reversed(new_ripped_this_level):
                                restore_net(net_id, saved_result, ripped_ids, was_in_results,
                                           pcb_data, routed_net_ids, routed_net_paths,
                                           routed_results, diff_pair_by_net_id, remaining_net_ids,
                                           results, config, track_proximity_cache, layer_map,
                                           state.working_obstacles, state.net_obstacles_cache,
                                           state.ripped_route_layer_costs, state.ripped_route_via_positions, refused_sink=state.collision_refused_net_ids)
                                if was_in_results:
                                    successful += 1
                                ripped_items.pop()
                            continue

                        # Rebuild obstacles and retry
                        retry_obstacles, unrouted_stubs = build_diff_pair_obstacles(
                            diff_pair_base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
                            all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, gnd_net_id,
                            track_proximity_cache, layer_map, diff_pair_extra_clearance,
                            add_own_stubs_func=add_own_stubs_as_obstacles_for_diff_pair,
                            ripped_route_layer_costs=state.ripped_route_layer_costs,
                            ripped_route_via_positions=state.ripped_route_via_positions
                        )

                        retry_result = route_diff_pair_with_obstacles(pcb_data, pair, config, retry_obstacles, base_obstacles, unrouted_stubs)

                        if retry_result and not retry_result.get('failed') and not retry_result.get('probe_blocked'):
                            # #215: if this coupled route pinches its own P/N below
                            # clearance at the connectors, re-route via the hybrid and
                            # take it if cleaner (same swap as the primary success path).
                            retry_result = _maybe_swap_to_hybrid(
                                retry_result, pair, pcb_data, config, retry_obstacles, base_obstacles,
                                routed_net_ids, remaining_net_ids, all_unrouted_net_ids,
                                gnd_net_id, track_proximity_cache, layer_map)
                            retry_result = leave_ways_on(
                                state, pair, config, retry_result, lambda: route_afresh(
                                    state, pair, config, diff_pair_base_obstacles, diff_pair_extra_clearance),
                                ripped={i for _n, _saved, ids, _in in ripped_items for i in ids or ()})
                        if retry_result and not retry_result.get('failed') and not retry_result.get('probe_blocked'):
                            # Calculate actual routed length from segments (includes connectors and via barrels)
                            new_segments = retry_result.get('new_segments', [])
                            new_vias = retry_result.get('new_vias', [])
                            p_segments = [s for s in new_segments if s.net_id == pair.p_net_id]
                            n_segments = [s for s in new_segments if s.net_id == pair.n_net_id]
                            p_vias = [v for v in new_vias if v.net_id == pair.p_net_id]
                            n_vias = [v for v in new_vias if v.net_id == pair.n_net_id]
                            p_routed_length = calculate_route_length(p_segments, p_vias, pcb_data)
                            n_routed_length = calculate_route_length(n_segments, n_vias, pcb_data)
                            centerline_length = (p_routed_length + n_routed_length) / 2

                            # Use pre-calculated stub lengths from routing, accounting for polarity swap
                            p_src_stub = retry_result.get('p_src_stub_length', 0.0)
                            p_tgt_stub = retry_result.get('p_tgt_stub_length', 0.0)
                            n_src_stub = retry_result.get('n_src_stub_length', 0.0)
                            n_tgt_stub = retry_result.get('n_tgt_stub_length', 0.0)

                            polarity_fixed = retry_result.get('polarity_fixed', False)
                            if polarity_fixed:
                                p_stub_length = p_src_stub + n_tgt_stub
                                n_stub_length = n_src_stub + p_tgt_stub
                            else:
                                p_stub_length = p_src_stub + p_tgt_stub
                                n_stub_length = n_src_stub + n_tgt_stub
                            avg_stub_length = (p_stub_length + n_stub_length) / 2

                            retry_result['centerline_length'] = centerline_length
                            retry_result['stub_length'] = avg_stub_length
                            retry_result['p_stub_length'] = p_stub_length
                            retry_result['n_stub_length'] = n_stub_length
                            retry_result['p_routed_length'] = p_routed_length
                            retry_result['n_routed_length'] = n_routed_length
                            # For inter-pair matching: use max(P,N) total if intra-pair will equalize them
                            if intra_pair_on(config, pair.p_net_id):
                                p_total = p_routed_length + p_stub_length
                                n_total = n_routed_length + n_stub_length
                                retry_result['route_length'] = max(p_total, n_total)
                            else:
                                retry_result['route_length'] = centerline_length + avg_stub_length

                            print(f"  RETRY SUCCESS (N={N}): {len(retry_result['new_segments'])} segments, {len(retry_result['new_vias'])} vias")
                            print(f"    Centerline length: {centerline_length:.3f}mm, total: {retry_result['route_length']:.3f}mm")
                            results.append(retry_result)
                            successful += 1
                            total_iterations += retry_result['iterations']

                            apply_polarity_swap(pcb_data, retry_result, pad_swaps, pair_name, polarity_swapped_pairs)

                            add_route_to_pcb_data(pcb_data, retry_result, debug_lines=config.debug_lines)
                            refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,  # #806
                                                  pcb_data, config,
                                                  committed_net_ids(retry_result, (pair.p_net_id, pair.n_net_id)))
                            if pair.p_net_id in remaining_net_ids:
                                remaining_net_ids.remove(pair.p_net_id)
                            if pair.n_net_id in remaining_net_ids:
                                remaining_net_ids.remove(pair.n_net_id)
                            routed_net_ids.append(pair.p_net_id)
                            routed_net_ids.append(pair.n_net_id)
                            track_proximity_cache[pair.p_net_id] = compute_track_proximity_for_net(pcb_data, pair.p_net_id, config, layer_map)
                            track_proximity_cache[pair.n_net_id] = compute_track_proximity_for_net(pcb_data, pair.n_net_id, config, layer_map)
                            record_pair_paths(routed_net_paths, pair, retry_result)
                            routed_results[pair.p_net_id] = retry_result
                            routed_results[pair.n_net_id] = retry_result
                            diff_pair_by_net_id[pair.p_net_id] = (pair_name, pair)
                            diff_pair_by_net_id[pair.n_net_id] = (pair_name, pair)
                            # Allow re-queuing if this pair gets ripped again later
                            queued_net_ids.discard(pair.p_net_id)
                            queued_net_ids.discard(pair.n_net_id)
                            # Invalidate cache entries since we added segments
                            invalidate_obstacle_cache(obstacle_cache, pair.p_net_id)
                            invalidate_obstacle_cache(obstacle_cache, pair.n_net_id)

                            rip_and_retry_history.add((current_canonical, blocker_canonicals))

                            for net_id, saved_result, ripped_ids, was_in_results in ripped_items:
                                record_casualty(state, net_id, saved_result,
                                                ripped_ids, was_in_results)
                                if net_id in diff_pair_by_net_id:
                                    ripped_pair_name_tmp, ripped_pair_tmp = diff_pair_by_net_id[net_id]
                                    canonical_id = ripped_pair_tmp.p_net_id
                                    if canonical_id not in queued_net_ids:
                                        reroute_queue.append(('diff_pair', ripped_pair_name_tmp, ripped_pair_tmp))
                                        queued_net_ids.add(canonical_id)
                                else:
                                    if net_id not in queued_net_ids:
                                        net = pcb_data.nets.get(net_id)
                                        net_name = net.name if net else f"Net {net_id}"
                                        reroute_queue.append(('single', net_name, net_id))
                                        queued_net_ids.add(net_id)

                            ripped_up = True
                            retry_succeeded = True
                            ripup_success_pairs.add(pair_name)
                            break
                        else:
                            print(f"  RETRY FAILED (N={N})")

                            if retry_result:
                                if retry_result.get('probe_blocked'):
                                    last_retry_blocked_cells = retry_result.pop('blocked_cells', [])
                                else:
                                    retry_fwd_cells = retry_result.pop('blocked_cells_forward', [])
                                    retry_bwd_cells = retry_result.pop('blocked_cells_backward', [])
                                    last_retry_blocked_cells = list(set(retry_fwd_cells + retry_bwd_cells))
                                    del retry_fwd_cells, retry_bwd_cells  # Free memory immediately
                                if last_retry_blocked_cells:
                                    print(f"    Retry had {len(last_retry_blocked_cells)} blocked cells")
                                else:
                                    print(f"    No blocked cells from retry to analyze")

                    # If all N levels failed, restore all ripped nets
                    if not retry_succeeded and ripped_items:
                        print(f"  {RED}All rip-up attempts failed: Restoring {len(ripped_items)} net(s){RESET}")
                        for net_id, saved_result, ripped_ids, was_in_results in reversed(ripped_items):
                            restore_net(net_id, saved_result, ripped_ids, was_in_results,
                                       pcb_data, routed_net_ids, routed_net_paths,
                                       routed_results, diff_pair_by_net_id, remaining_net_ids,
                                       results, config, track_proximity_cache, layer_map,
                                       state.working_obstacles, state.net_obstacles_cache,
                                       state.ripped_route_layer_costs, state.ripped_route_via_positions, refused_sink=state.collision_refused_net_ids)
                            if was_in_results:
                                successful += 1

                # Fallback layer swap for setback failures
                if not ripped_up and is_setback_failure and enable_layer_switch:
                    print(f"  Trying fallback layer swap for setback failure...")
                    swap_success, swap_result, _, _ = try_fallback_layer_swap(
                        pcb_data, pair, pair_name, config,
                        fwd_cells, bwd_cells,
                        diff_pair_base_obstacles, base_obstacles,
                        routed_net_ids, remaining_net_ids,
                        all_unrouted_net_ids, gnd_net_id,
                        track_proximity_cache, diff_pair_extra_clearance,
                        all_swap_vias, all_segment_modifications,
                        None, None,
                        routed_net_paths, routed_results, diff_pair_by_net_id, layer_map,
                        target_swaps, results=results, obstacle_cache=obstacle_cache,
                        working_obstacles=state.working_obstacles,          # #806
                        net_obstacles_cache=state.net_obstacles_cache,
                        ripped_route_layer_costs=state.ripped_route_layer_costs,
                        ripped_route_via_positions=state.ripped_route_via_positions)

                    if swap_success and swap_result:
                        # Calculate actual routed length from segments (includes connectors and via barrels)
                        new_segments = swap_result.get('new_segments', [])
                        new_vias = swap_result.get('new_vias', [])
                        p_segments = [s for s in new_segments if s.net_id == pair.p_net_id]
                        n_segments = [s for s in new_segments if s.net_id == pair.n_net_id]
                        p_vias = [v for v in new_vias if v.net_id == pair.p_net_id]
                        n_vias = [v for v in new_vias if v.net_id == pair.n_net_id]
                        p_routed_length = calculate_route_length(p_segments, p_vias, pcb_data)
                        n_routed_length = calculate_route_length(n_segments, n_vias, pcb_data)
                        centerline_length = (p_routed_length + n_routed_length) / 2

                        # Use pre-calculated stub lengths from routing, accounting for polarity swap
                        p_src_stub = swap_result.get('p_src_stub_length', 0.0)
                        p_tgt_stub = swap_result.get('p_tgt_stub_length', 0.0)
                        n_src_stub = swap_result.get('n_src_stub_length', 0.0)
                        n_tgt_stub = swap_result.get('n_tgt_stub_length', 0.0)

                        polarity_fixed = swap_result.get('polarity_fixed', False)
                        if polarity_fixed:
                            p_stub_length = p_src_stub + n_tgt_stub
                            n_stub_length = n_src_stub + p_tgt_stub
                        else:
                            p_stub_length = p_src_stub + p_tgt_stub
                            n_stub_length = n_src_stub + n_tgt_stub
                        avg_stub_length = (p_stub_length + n_stub_length) / 2

                        swap_result['centerline_length'] = centerline_length
                        swap_result['stub_length'] = avg_stub_length
                        swap_result['p_stub_length'] = p_stub_length
                        swap_result['n_stub_length'] = n_stub_length
                        swap_result['p_routed_length'] = p_routed_length
                        swap_result['n_routed_length'] = n_routed_length
                        # For inter-pair matching: use max(P,N) total if intra-pair will equalize them
                        if intra_pair_on(config, pair.p_net_id):
                            p_total = p_routed_length + p_stub_length
                            n_total = n_routed_length + n_stub_length
                            swap_result['route_length'] = max(p_total, n_total)
                        else:
                            swap_result['route_length'] = centerline_length + avg_stub_length

                        print(f"  {GREEN}FALLBACK LAYER SWAP SUCCESS{RESET}")
                        print(f"    Centerline length: {centerline_length:.3f}mm, total: {swap_result['route_length']:.3f}mm")
                        results.append(swap_result)
                        successful += 1
                        total_iterations += swap_result['iterations']

                        apply_polarity_swap(pcb_data, swap_result, pad_swaps, pair_name, polarity_swapped_pairs)
                        add_route_to_pcb_data(pcb_data, swap_result, debug_lines=config.debug_lines)
                        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,  # #806
                                              pcb_data, config,
                                              committed_net_ids(swap_result, (pair.p_net_id, pair.n_net_id)))
                        if pair.p_net_id in remaining_net_ids:
                            remaining_net_ids.remove(pair.p_net_id)
                        if pair.n_net_id in remaining_net_ids:
                            remaining_net_ids.remove(pair.n_net_id)
                        routed_net_ids.append(pair.p_net_id)
                        routed_net_ids.append(pair.n_net_id)
                        track_proximity_cache[pair.p_net_id] = compute_track_proximity_for_net(pcb_data, pair.p_net_id, config, layer_map)
                        track_proximity_cache[pair.n_net_id] = compute_track_proximity_for_net(pcb_data, pair.n_net_id, config, layer_map)
                        record_pair_paths(routed_net_paths, pair, swap_result)
                        routed_results[pair.p_net_id] = swap_result
                        routed_results[pair.n_net_id] = swap_result
                        diff_pair_by_net_id[pair.p_net_id] = (pair_name, pair)
                        diff_pair_by_net_id[pair.n_net_id] = (pair_name, pair)
                        # Allow re-queuing if this pair gets ripped again later
                        queued_net_ids.discard(pair.p_net_id)
                        queued_net_ids.discard(pair.n_net_id)
                        # Invalidate cache entries since we added segments
                        invalidate_obstacle_cache(obstacle_cache, pair.p_net_id)
                        invalidate_obstacle_cache(obstacle_cache, pair.n_net_id)
                        ripped_up = True

            if not ripped_up:
                # Last resort, whatever the failure mode (no valid setback, a
                # connector graze, P/N must swap sides): lay the coupled middle
                # directly source->target on the best open layer and attach each
                # terminal with a point-to-point single-ended leg that drops its
                # own escape via if needed (watchy USB_D). Returns None when it
                # can't lay a clean route, so this can't make things worse.
                hybrid_rejected = False
                if config.diff_pair_hybrid_escape and result:
                    # Single-ended leg clearance map (built lazily, only now). See
                    # build_diff_pair_leg_obstacles for why base_obstacles + 0 clearance.
                    leg_obstacles, leg_fallback = hybrid_leg_maps(
                        base_obstacles, pcb_data, config, routed_net_ids, remaining_net_ids,
                        all_unrouted_net_ids, pair.p_net_id, pair.n_net_id, gnd_net_id,
                        track_proximity_cache, layer_map)
                    hyb = _route_direct_coupled_middle(pcb_data, pair, config, obstacles,
                                                       config.layers, leg_obstacles=leg_obstacles,
                                                       leg_fallback=leg_fallback)
                    if hyb and not hyb.get('failed'):
                        print(f"  HYBRID ESCAPE: direct coupled middle + point-to-point "
                              f"terminal legs")
                        hyb = leave_ways_on(state, pair, config, hyb, lambda: hybrid_afresh(
                            state, pair, config, diff_pair_base_obstacles, diff_pair_extra_clearance))
                        add_route_to_pcb_data(pcb_data, hyb, debug_lines=config.debug_lines)
                        refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,  # #806
                                              pcb_data, config,
                                              committed_net_ids(hyb, (pair.p_net_id, pair.n_net_id)))
                        results.append(hyb)
                        successful += 1
                        total_iterations += hyb.get('iterations', 0)
                        if pair.p_net_id in remaining_net_ids:
                            remaining_net_ids.remove(pair.p_net_id)
                        if pair.n_net_id in remaining_net_ids:
                            remaining_net_ids.remove(pair.n_net_id)
                        routed_net_ids.append(pair.p_net_id)
                        routed_net_ids.append(pair.n_net_id)
                        routed_results[pair.p_net_id] = hyb
                        routed_results[pair.n_net_id] = hyb
                        record_pair_paths(routed_net_paths, pair, hyb)
                        diff_pair_by_net_id[pair.p_net_id] = (pair_name, pair)
                        diff_pair_by_net_id[pair.n_net_id] = (pair_name, pair)
                        track_proximity_cache[pair.p_net_id] = compute_track_proximity_for_net(pcb_data, pair.p_net_id, config, layer_map)
                        track_proximity_cache[pair.n_net_id] = compute_track_proximity_for_net(pcb_data, pair.n_net_id, config, layer_map)
                        # Allow re-queuing if this pair is ripped later (matches the
                        # other success paths; the inline copy had drifted).
                        queued_net_ids.discard(pair.p_net_id)
                        queued_net_ids.discard(pair.n_net_id)
                        invalidate_obstacle_cache(obstacle_cache, pair.p_net_id)
                        invalidate_obstacle_cache(obstacle_cache, pair.n_net_id)
                        continue
                    hybrid_rejected = True
                if not polarity_skip:
                    print(f"  {RED}ROUTE FAILED - no rippable blockers found{RESET}")
                    # #652: the FOURTH site that prints this line, and the one
                    # a first pass over the code misses. It differs from the
                    # other three in that the pair is not abandoned here --
                    # #289 defers it to the single-ended follow-up, where the
                    # hint would fire again -- but the misleading line is
                    # printed HERE, and a reader acting on it retries the pair.
                    try:
                        from routing_diagnostics import (
                            fanout_dropped_ball_hint, condense_hint as _ch652)
                        from routing_state import (
                            record_net_event as _rne652)
                        for _nid, _nm in ((pair.p_net_id, pair.p_net_name),
                                          (pair.n_net_id, pair.n_net_name)):
                            _h652, _v652 = fanout_dropped_ball_hint(
                                pcb_data, config, _nid, _nm,
                                return_verdict=True)
                            if _h652:
                                _c652 = _ch652(_h652)
                                if _c652:
                                    print(f"  {_c652}")
                                if (_v652 or {}).get('verdict') == 'fanout_dropped':
                                    _rne652(state, _nid, "fanout_dropped", _v652)
                    except Exception:
                        pass
                # #289: a 2-terminal pair that exhausted every coupled path
                # (rip-up, fallback layer swap, hybrid escape) gets the same
                # single-ended defer the electrically-short gate uses, instead
                # of being dropped entirely -- picodvi's DVI_CK/USB_D hard-
                # failed here while their short siblings deferred gracefully.
                # A P->P/N->N single-ended route (with route.py's full rip-up
                # arsenal) beats leaving the nets unrouted; the pair is
                # reported under single_ended_followup_nets, not failed.
                print(f"  Deferring {pair_name} to the single-ended follow-up pass")
                # #1802: a polarity ladder fails at the terminal, where the
                # candidates and the hybrid's middle and legs are all laid on
                # the routing grid, and which of them fits changes with it --
                # in either direction. Say so where every coupled path,
                # the hybrid escape's included, was rejected.
                _hint = (f"the outcome can change with the grid: one --grid-step "
                         f"A/B (coarser and finer than {config.grid_step:g}) "
                         f"before re-planning the pair"
                         if hybrid_rejected and polarity_skip else None)
                if _hint:
                    print(f"  Retry hint: {_hint}")
                state.diff_pair_single_ended_nets[pair.p_net_id] = pair.p_net_name
                state.diff_pair_single_ended_nets[pair.n_net_id] = pair.n_net_name
                record_pair_diag(state, pair_name, outcome='deferred',
                                 reason=fail_reason, stage='initial-route',
                                 blocking_nets=fail_blockers or None,
                                 retry_hint=_hint)

    return successful, failed, total_time, total_iterations, route_index
