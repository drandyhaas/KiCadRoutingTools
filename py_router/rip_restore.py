"""Terminal-failure restore for rip victims (#468).

A net ripped as a blocker and never successfully rerouted used to ship
STRIPPED: the rip removed its routed copper (including the consumed fanout
escape), the reroute queue's terminal-failure path did nothing, and the
board ended with LESS copper than it started with -- a bare BGA ball where
step 1 had placed an escape (ottercast U1.E2). The "ripped => rerouted"
custody invariant needs its third leg: ripped => rerouted OR RESTORED.

Blind restore is not safe: the ripper's retry may have routed through the
freed corridor (that is WHY the #134 pass leaves such nets ripped). So:

  1. conflict-check the saved copper against everything now on the board;
  2. clean  -> the caller performs a FULL restore_net (the net returns to
     its pre-rip, fully-routed state -- strictly better than failed);
  3. dirty  -> restore the SAFE SUBSET: the escape-stub segments/vias at
     the net's pads that individually clear current copper, so the pad
     keeps its landing site for later passes (pcb_data-only insertion; an
     unrouted net's stubs are stamped per-prepare from pcb_data, so no
     direct obstacle-map surgery and no #309 ref-count exposure). No result
     owns a stub this run laid, so the result whose commit makes the net
     need it (a pad reached only through it) adopts it and it ships with
     that route (`pcb_modification.adopt_restored_stubs`).

The saved payload rides pcb_data._rip_saved, recorded by rip_up_net for
every rip and popped by restore_net -- so any net still ripped at terminal
failure has its pre-rip copper available regardless of which ladder ripped
it (singles and diff pairs alike).
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

from kicad_parser import PCBData
from routing_config import GridRouteConfig


def _seg_points(s, step_mm: float = 0.2):
    n = max(2, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / step_mm) + 1)
    for i in range(n + 1):
        t = i / n
        yield (s.start_x + (s.end_x - s.start_x) * t,
               s.start_y + (s.end_y - s.start_y) * t)


def _conflict_sweep(pcb_data: PCBData, config: GridRouteConfig,
                    own_ids: set, segments, vias, collect: bool = False,
                    tol: Optional[float] = None, holes: bool = True):
    """Owners (net_ids) of board copper violating clearance against the
    candidate segments/vias. collect=False returns at the FIRST hit (the
    boolean-speed path `_copper_conflicts` wraps); collect=True sweeps the
    whole board and returns every conflicting owner. Pads are not
    re-checked: the saved copper was DRC-clean against them before the rip
    and pads do not move; only copper routed SINCE the rip can conflict.
    `holes`: copper to hole is asked too, where the board has a rule of it
    (rip_up_reroute.inside_a_hole_rule), as of all new copper.
    `tol`: a spacing short of what is needed by no more than this passes;
    None takes KiCad's own DRC epsilon, under which KiCad reports nothing.
    (Copper laid at the clearance itself measures a rounding error under it:
    held to nothing, the free old route of one net in four was refused on
    clean boards, and a net whose reroute failed got a stub back, or none.)
    Copper a part draws on a pad of `own_ids` -- a solder jumper's bridge, a
    tab -- carries no net and is no foe of that pad's, as the maps and
    check_drc read it (graphic_own_pad_nets): a route of such a net was laid
    into its pad by them, and refused here."""
    from geometry_utils import point_to_segment_distance
    if tol is None:
        from net_queries import KICAD_DRC_EPSILON_MM as tol
    clr_of = (config.obstacle_clearance
              if hasattr(config, 'obstacle_clearance') else lambda n: config.clearance)
    # THE CLEARANCE OF THE TWO NETS THEMSELVES, as check_drc grades the pair (config.pair_clearance, #1136). A stamp's
    # (obstacle_clearance) is never less than the widest class routed in the run: read at that, two signals a clearance
    # apart conflicted wherever a supply of a wider class was routed too, and the run threw out 56 of a board's 60
    # planned routes as each came to be laid.
    pair_of = getattr(config, 'pair_clearance', None)

    def _pair_clr(a_net, b_net, layer=None):
        # KiCad pairwise max of the two nets' resolutions; #498: a .kicad_dru
        # rule for the layer the coppers meet on replaces that (stack max for
        # via-via, where they meet on every layer).
        # #1491: each net's stamp orders its class/type-scoped rule against
        # the layer rule by file position, as the router stamped it.
        if pair_of is not None:
            return pair_of(a_net, b_net, layer, kind='stack' if layer is None else 'layer')
        v = max(clr_of(a_net), clr_of(b_net))
        if layer is not None and hasattr(config, 'layer_clearance'):
            return max(config.layer_clearance(layer, v, a_net),
                       config.layer_clearance(layer, v, b_net))
        if layer is None and hasattr(config, 'stack_clearance'):
            return max(config.stack_clearance(v, a_net), config.stack_clearance(v, b_net))
        return v

    def _track_pair_clr(a_net, b_net, layer):
        # A track-scoped DRU rule raises the SEG-SEG requirement only (#735).
        #
        # NOT `kicad_dru.track_pair_clearance`, and do not unify them (#735).
        # That one is PAIR-EXACT and needs both nets' class memberships; this
        # one reads `config.track_clearances`, the ROUTER's per-obstacle-net
        # OVER-approximation, because that is the map the copper being
        # restored was routed against. Substituting the exact resolver here
        # would price a restore BELOW what the router stamped for it.
        # (config.pair_clearance reads that same map.)
        if pair_of is not None:
            return pair_of(a_net, b_net, layer, kind='track')
        v = _pair_clr(a_net, b_net, layer)
        if hasattr(config, 'track_obstacle_clearance'):
            v = max(config.track_obstacle_clearance(a_net, v),
                    config.track_obstacle_clearance(b_net, v))
        return v

    # The board as the router sees it: pcb_data plus every in-flight window
    # (push_inflight_copper) -- copper stamped in the working map but not yet
    # committed, like a phase-3 tap whose victims are being re-routed. A
    # restore graded on pcb_data alone put keks's /SRAM0_D9 back on its
    # pre-rip copper straight across /SRAM_A4's in-flight tap (#1156's victim
    # restore; 33 shorts on one step).
    board_segs = list(pcb_data.segments)
    board_vias = list(pcb_data.vias)
    for _isegs, _ivias in getattr(pcb_data, '_inflight_copper', None) or ():
        board_segs.extend(_isegs)
        board_vias.extend(_ivias)

    # #1609: a pair that stood so before the rip is never the reason to refuse.
    from rip_up_reroute import pair_stood_so
    held = pair_stood_so(pcb_data)

    # THE PIECES MEASURED are those that can stand within a pair's clearance: a piece of the board whose box is
    # further from a candidate's box than the most the pair could need -- the two half widths and the largest
    # clearance the candidate's net keeps from a net the board has there -- is further from every point of the
    # candidate, so it conflicts with nothing and is not measured; the rest are measured each as before, in the
    # board's order. The same pairs conflict, so the answer is the same. Measured: the run's loop asks this for each
    # route of a plan as it lays it (single_ended_loop), and every piece measured against every candidate point was
    # 125 of a 180 s route step on an 88-net board.
    import numpy as np
    memo: dict = {}

    def clr(fn, a, b, layer=None):
        k = (fn, a, b, layer)
        v = memo.get(k)
        if v is None:
            v = memo[k] = fn(a, b, layer)
        return v

    def widest(fn, a, nets, layer=None):
        """the largest clearance A keeps from any of NETS() (one answer for all the pieces of a net on a layer)"""
        k = (fn, a, layer)
        v = memo.get(k)
        if v is None:
            v = memo[k] = max(clr(fn, a, n, layer) for n in nets())
        return v

    # #1843: a pair in a rule area keeps the area's clearance, each track asked in the pieces it ships in
    from area_clearance import as_they_ship, most_asked, pair_asks
    board_segs, segments = as_they_ship(config, pcb_data, board_segs), as_they_ship(config, pcb_data, segments)
    asked = most_asked(config)
    slack = max(0.0, -tol) + 1e-6
    # (this is asked for each route as it is laid: the board's tracks are read by the column, not one by one)
    from single_ended_routing import _GRAPHIC_OF, _cached_own_pad_nets, _seg_columns, _via_columns
    s_layer, s_net, sx1, sy1, sx2, sy2, s_hw = _seg_columns(board_segs)
    own = np.fromiter(own_ids, np.int64, len(own_ids))
    s_lox, s_hix = np.minimum(sx1, sx2), np.maximum(sx1, sx2)
    s_loy, s_hiy = np.minimum(sy1, sy2), np.maximum(sy1, sy2)
    s_own = np.isin(s_net, own)
    s_foe_nets = np.where(s_own, -1, s_net)         # (of a jumper's bridge on the net's own pad too, whose net is none)
    art = np.flatnonzero(np.fromiter(map(_GRAPHIC_OF, board_segs), bool, len(board_segs))).tolist() if own_ids else []
    if art:
        lift = _cached_own_pad_nets(pcb_data, (id(pcb_data.segments), id(getattr(pcb_data, 'footprints', None)), len(art),
                                               sum(id(board_segs[i]) for i in art)))
        for i in art:
            s_own[i] |= not own_ids.isdisjoint(lift.get(id(board_segs[i])) or ())
    layers_: dict = {}

    def on(layer):
        """(which tracks are on LAYER, the nets there but the candidates' own)"""
        got = layers_.get(layer)
        if got is None:
            its = s_layer == layer
            got = layers_[layer] = its, [n for n in np.unique(s_foe_nets[its]).tolist() if n != -1]
        return got
    v_net, vx, vy, v_r, v_d = _via_columns(board_vias)
    v_own = np.isin(v_net, own)
    v_nets = np.unique(v_net[~v_own]).tolist()

    def box_gap2(lox, loy, hix, hiy, blox, bloy, bhix, bhiy):
        gx = np.maximum(np.maximum(blox - hix, lox - bhix), 0.0)
        gy = np.maximum(np.maximum(bloy - hiy, loy - bhiy), 0.0)
        return gx * gx + gy * gy

    owners: set = set()
    for cand in segments:
        c_clr_half = cand.width / 2
        c_lox, c_hix = min(cand.start_x, cand.end_x), max(cand.start_x, cand.end_x)
        c_loy, c_hiy = min(cand.start_y, cand.end_y), max(cand.start_y, cand.end_y)
        near_s = ()
        if on(cand.layer)[1]:
            most = widest(_track_pair_clr, cand.net_id, lambda: on(cand.layer)[1], cand.layer)              # noqa: B023
            reach = c_clr_half + s_hw + max(most, asked) + slack
            near_s = np.flatnonzero(on(cand.layer)[0] & ~s_own
                                    & (box_gap2(c_lox, c_loy, c_hix, c_hiy, s_lox, s_loy, s_hix, s_hiy)
                                       < reach * reach)).tolist()
        for k in near_s:
            s = board_segs[k]
            if s.layer != cand.layer or s.net_id in owners:
                continue
            need = c_clr_half + s.width / 2 + pair_asks(config, cand, s, clr(_track_pair_clr, cand.net_id, s.net_id, cand.layer), cand.layer)
            if any(point_to_segment_distance(px, py, s.start_x, s.start_y,
                                             s.end_x, s.end_y) < need - tol
                   for px, py in _seg_points(cand)) and not held(cand, s):
                owners.add(s.net_id)
                if not collect:
                    return owners
        near_v = ()
        if v_nets:
            most = widest(_pair_clr, cand.net_id, lambda: v_nets, cand.layer)
            reach = c_clr_half + v_r + max(most, asked) + slack
            near_v = np.flatnonzero(~v_own & (box_gap2(c_lox, c_loy, c_hix, c_hiy, vx, vy, vx, vy)
                                              < reach * reach)).tolist()
        for k in near_v:
            v = board_vias[k]
            if v.net_id in own_ids or v.net_id in owners:
                continue
            need = c_clr_half + v.size / 2 + pair_asks(config, cand, v, clr(_pair_clr, cand.net_id, v.net_id, cand.layer), cand.layer)
            if any(math.hypot(px - v.x, py - v.y) < need - tol
                   for px, py in _seg_points(cand)) and not held(cand, v):
                owners.add(v.net_id)
                if not collect:
                    return owners
    # A via pair is graded on its DRILLS too: the hole-to-hole floor is
    # independent of copper and of net, and between two fab-tier vias
    # (0.25-0.3/0.15) it is the binding measure -- a restored 0.3/0.15 via
    # cleared a foreign 0.25/0.15 via-in-pad by copper and sat 0.156 mm
    # inside a 0.5 hole-to-hole floor. A pair of vias the step was HANDED
    # stood on the input board, so it is never the reason to refuse (#980).
    h2h = getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0
    _inp = getattr(pcb_data, '_input_copper', None)
    inp_ids = _inp[0] if _inp else frozenset()
    their_layers = [L for L in dict.fromkeys(s_layer.tolist()) if on(L)[1]] if len(vias) else []
    for cv in vias:
        near_v = ()
        if v_nets:
            most = widest(_pair_clr, cv.net_id, lambda: v_nets)
            reach = np.maximum(cv.size / 2 + v_r + max(most, asked), (cv.drill or 0.0) / 2 + v_d + h2h) + slack
            near_v = np.flatnonzero(~v_own & (box_gap2(cv.x, cv.y, cv.x, cv.y, vx, vy, vx, vy)
                                              < reach * reach)).tolist()
        for k in near_v:
            v = board_vias[k]
            if v.net_id in own_ids or v.net_id in owners:
                continue
            need = cv.size / 2 + v.size / 2 + pair_asks(config, cv, v, clr(_pair_clr, cv.net_id, v.net_id))
            if h2h > 0 and cv.drill > 0 and v.drill > 0 \
                    and not (id(cv) in inp_ids and id(v) in inp_ids):
                need = max(need, cv.drill / 2 + v.drill / 2 + h2h)
            if math.hypot(cv.x - v.x, cv.y - v.y) < need - tol and not held(cv, v):
                owners.add(v.net_id)
                if not collect:
                    return owners
        near_s = ()
        if their_layers:
            most = max(widest(_pair_clr, cv.net_id, lambda L=L: on(L)[1], L) for L in their_layers)
            reach = cv.size / 2 + s_hw + max(most, asked) + slack
            near_s = np.flatnonzero(~s_own & (box_gap2(cv.x, cv.y, cv.x, cv.y, s_lox, s_loy, s_hix, s_hiy)
                                              < reach * reach)).tolist()
        for k in near_s:
            s = board_segs[k]
            if s.net_id in owners:
                continue
            need = cv.size / 2 + s.width / 2 + pair_asks(config, cv, s, clr(_pair_clr, cv.net_id, s.net_id, s.layer), s.layer)
            if point_to_segment_distance(cv.x, cv.y, s.start_x, s.start_y,
                                         s.end_x, s.end_y) < need - tol and not held(cv, s):
                owners.add(s.net_id)
                if not collect:
                    return owners
    if holes and getattr(config, 'hole_rules', None) is not None:
        # (each piece beside each other net's that the rule can reach: a track beside a via, a via beside either)
        from check_drc import _hole_rule_reach
        from rip_up_reroute import inside_a_hole_rule
        far = _hole_rule_reach(getattr(config, 'rules', None)) + slack
        for cand in list(segments) + list(vias):
            via = hasattr(cand, 'drill')
            box, half = (((cand.x, cand.y, cand.x, cand.y), cand.size / 2) if via else
                         ((min(cand.start_x, cand.end_x), min(cand.start_y, cand.end_y),
                           max(cand.start_x, cand.end_x), max(cand.start_y, cand.end_y)), cand.width / 2))
            near = [board_vias[k] for k in np.flatnonzero(~v_own & (box_gap2(*box, vx, vy, vx, vy) < (half + v_r + far) ** 2))]
            if via:
                near += [board_segs[k] for k in np.flatnonzero(~s_own & (box_gap2(*box, s_lox, s_loy, s_hix, s_hiy) < (half + s_hw + far) ** 2))]
            for o in near:
                if o.net_id in owners or held(cand, o):
                    continue
                if inside_a_hole_rule([] if via else [cand], [cand] if via else [], [] if hasattr(o, 'drill') else [o],
                                      [o] if hasattr(o, 'drill') else [], pcb_data, config):
                    owners.add(o.net_id)
                    if not collect:
                        return owners
    return owners


def _copper_conflicts(pcb_data: PCBData, config: GridRouteConfig,
                      own_ids: set, segments, vias,
                      tol: Optional[float] = None, holes: bool = True) -> bool:
    """True if any candidate segment/via violates clearance against any
    foreign segment/via currently on the board."""
    return bool(_conflict_sweep(pcb_data, config, own_ids, segments, vias,
                                collect=False, tol=tol, holes=holes))


def conflict_owner_ids(pcb_data: PCBData, config: GridRouteConfig,
                       own_ids: set, segments, vias) -> set:
    """Every net owning board copper that blocks a full restore of the
    candidate copper (#622 victim-priority restore)."""
    return _conflict_sweep(pcb_data, config, own_ids, segments, vias,
                           collect=True)


def _stub_subset(pcb_data: PCBData, net_id: int, segments, vias,
                 max_len_mm: float = 2.0):
    """The escape-stub portion of the saved copper: short segments starting
    at one of the net's pad centers, walked one hop, plus vias on their
    far ends."""
    pads = pcb_data.pads_by_net.get(net_id, [])
    if not pads:
        return [], []
    pad_pts = [(p.global_x, p.global_y) for p in pads]
    stub_segs = []
    ends = set()
    for s in segments:
        # (nor the first chord of an arc: one item of the board, back whole or not)
        if math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > max_len_mm or getattr(s, 'arc', 0):
            continue
        for (px, py) in pad_pts:
            if (abs(s.start_x - px) < 1e-3 and abs(s.start_y - py) < 1e-3):
                stub_segs.append(s)
                ends.add((round(s.end_x, 3), round(s.end_y, 3)))
                break
            if (abs(s.end_x - px) < 1e-3 and abs(s.end_y - py) < 1e-3):
                stub_segs.append(s)
                ends.add((round(s.start_x, 3), round(s.start_y, 3)))
                break
    stub_vias = [v for v in vias
                 if (round(v.x, 3), round(v.y, 3)) in ends
                 or any(abs(v.x - px) < 1e-3 and abs(v.y - py) < 1e-3
                        for px, py in pad_pts)]
    return stub_segs, stub_vias


def try_terminal_restore(pcb_data: PCBData, config: GridRouteConfig,
                         net_id: int, working_obstacles=None,
                         net_obstacles_cache=None) -> Optional[str]:
    """At a rip victim's TERMINAL reroute failure: 'full' when the saved
    copper is conflict-free AND grades connected (caller must then run
    restore_net, which pops the registry and does all bookkeeping);
    'full_open' when it is conflict-free but the restored net would still
    have disconnected pads -- the caller should restore it (more copper
    than nothing) WITHOUT counting a success; 'stub' when only the escape
    subset could be re-inserted (done here, pcb_data-only); None when
    nothing was recoverable."""
    reg = getattr(pcb_data, '_rip_saved', None)
    payload = reg.get(net_id) if reg else None
    if payload is None:
        return None
    saved_result, ripped_ids, _was = payload
    segments = saved_result.get('new_segments') or []
    vias = saved_result.get('new_vias') or []
    if not segments and not vias:
        return None
    own = set(ripped_ids) | {net_id}

    if not _copper_conflicts(pcb_data, config, own, segments, vias):
        # Conflict-free is necessary, not sufficient (run-7 E2): the saved
        # payload can itself be partial -- recorded off a net that was already
        # broken, or one whose copper never covered every pad -- and restoring
        # it while claiming success ships an open net reported as routed.
        # Grade the POST-RESTORE state (the net's copper still on the board
        # plus the payload) with the authoritative union-find, per member net
        # (a pair payload carries both ids in ripped_ids).
        try:
            from check_connected import (check_net_connectivity,
                                         net_break_within_outlines)
            for _nid in sorted(own):
                pads = pcb_data.pads_by_net.get(_nid, [])
                if len(pads) < 2:
                    continue
                segs_all = ([s for s in pcb_data.segments if s.net_id == _nid]
                            + [s for s in segments if s.net_id == _nid])
                vias_all = ([v for v in pcb_data.vias if v.net_id == _nid]
                            + [v for v in vias if v.net_id == _nid])
                zones = [z for z in getattr(pcb_data, 'zones', []) or []
                         if z.net_id == _nid]
                _r = check_net_connectivity(_nid, segs_all, vias_all, pads,
                                            zones, tolerance=0.02,
                                            pcb_data=pcb_data)
                _broken, _dp = net_break_within_outlines(pcb_data, _r)
                if _broken and _dp:
                    return 'full_open'
        except Exception as _e:
            # Grading must never turn a restorable net into a strip, so a
            # grader failure still restores the copper -- but as
            # 'full_open', not 'full' (review finding F5): 'full' counts a
            # SUCCESS and bypasses the coverage gate, so a systematic
            # grader failure (an import error in check_connected) would
            # silently reinstate the run-7 E2 over-claim across every
            # terminal restore of the run. 'full_open' restores the same
            # copper, counts the net failed, and keeps it in the disturbed
            # set -- pessimistic and honest.
            print(f"  WARNING: rip-restore connectivity grading failed for net "
                  f"{net_id} ({type(_e).__name__}: {_e}); restoring the copper "
                  f"as 'full_open' (counted FAILED, unverified) rather than "
                  f"claiming an unchecked success")
            return 'full_open'
        return 'full'

    # #806: a pair payload carries BOTH members' copper under two ids
    # (ripped_ids); walking only `net_id`'s pads kept the P stub and dropped
    # the N stub. Collect the escape subset per member id.
    stub_segs, stub_vias = [], []
    _seen_s, _seen_v = set(), set()
    for _nid in sorted(own):
        _ss, _sv = _stub_subset(pcb_data, _nid, segments, vias)
        stub_segs += [s for s in _ss if id(s) not in _seen_s]
        _seen_s.update(id(s) for s in _ss)
        stub_vias += [v for v in _sv if id(v) not in _seen_v]
        _seen_v.update(id(v) for v in _sv)
    kept_s = [s for s in stub_segs
              if not _copper_conflicts(pcb_data, config, own, [s], [])]
    kept_v = [v for v in stub_vias
              if not _copper_conflicts(pcb_data, config, own, [], [v])]
    if not kept_s and not kept_v:
        return None
    # IDEMPOTENCE. The caller does NOT pop the registry on the 'stub' path
    # (only 'full'/'full_open' go through restore_net, which pops), so a net
    # that terminally fails again is re-offered the SAME saved payload and
    # this would extend pcb_data with copper that is already on the board --
    # measured on ulx3s as 4 stub restores of one net, and duplicate object
    # entries in the BOARD ledger. A duplicate entry is never harmless: the
    # write model holds the object once (so the ledger reports phantom
    # board-only copper), obstacles get double-stamped (#208/#309), and
    # gates that treat the list as a node set are defeated (#195).
    # Same-net copper is exempt from _copper_conflicts via `own`, so the
    # conflict check above cannot catch this -- identity is what matters.
    _present_s = {id(s) for s in pcb_data.segments}
    _present_v = {id(v) for v in pcb_data.vias}
    kept_s = [s for s in kept_s if id(s) not in _present_s]
    kept_v = [v for v in kept_v if id(v) not in _present_v]
    if not kept_s and not kept_v:
        return 'stub'   # already restored by an earlier terminal failure
    # Mirror rip_up_net's own cache maintenance (remove entry -> mutate
    # pcb_data -> recompute -> add entry): the restored stubs become map
    # obstacles for every later net this run, the cache entry keeps
    # mirroring the board, and every map op is a complete-entry add/remove
    # -- #309 ref-counts balanced by construction.
    # #806: EVERY member id of the payload (P and N of a pair), and a net
    # with no entry yet gets one -- rip_up_net recomputes unconditionally, so
    # any net with a payload has an entry; this mirrors that rather than
    # extending pcb_data with copper the map never sees.
    pcb_data.segments.extend(kept_s)
    pcb_data.vias.extend(kept_v)
    # Stubs this run laid are owned by no result now, so they would never be
    # written, and the copper sync would take them back off the board: the
    # result whose commit makes the net need them adopts them
    # (`pcb_modification.adopt_restored_stubs`). Copper the step was handed is
    # in the file already.
    _inp = getattr(pcb_data, '_input_copper', None)
    _inp_ids = _inp[0] if _inp else frozenset()
    if not saved_result.get('is_existing_route'):
        _ledger = getattr(pcb_data, '_stub_restores', None)
        if _ledger is None:
            _ledger = pcb_data._stub_restores = {}
        for _o in kept_s + kept_v:
            if id(_o) not in _inp_ids:
                _ledger.setdefault(_o.net_id, []).append(_o)
    from obstacle_cache import refresh_net_obstacles
    refresh_net_obstacles(working_obstacles, net_obstacles_cache, pcb_data,
                          config, sorted(own))
    name = pcb_data.nets[net_id].name if net_id in pcb_data.nets else str(net_id)
    print(f"  RIP-RESTORE (#468): {name} remains UNROUTED -- kept only its "
          f"escape stub ({len(kept_s)} seg(s), {len(kept_v)} via(s)) so the "
          f"pads keep their landing sites; full restore would short against "
          f"copper routed since the rip")
    return 'stub'
