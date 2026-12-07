"""A net an earlier step connected stays connected.

A route step may rip a PRE-EXISTING net (copper an earlier step laid) that
blocks a net it is routing. The custody behind that rip re-routes the victim,
or puts its copper back, or -- when copper routed since the rip stands in its
corridor -- keeps only its escape stub, and the net ships OPEN. A step that
ends with a net open which it was handed connected, and was not asked to
route, has taken something the chain cannot get back: no later step is asked
to route that net either.

This pass runs once, at the end of the main pass (after the reroute loop,
Phase 3 and the recoveries, before the cleanup pipeline), over every
pre-existing net the run ripped whose INPUT copper connected all its pads and
which is open now:

  1. Its input copper is clear of everything on the board: whatever the run
     left of the net (a stub, a piece-wise restore, a partial re-route) comes
     off and the input copper goes back. The payload is the one saved at the
     net's FIRST rip -- a net ripped twice has its re-route in the ordinary
     rip registry, which is why its original used to be out of reach.

  2. Copper stands in its corridor. An earlier step's connected net outranks
     what this run laid, so the copper comes off when every owner is one the
     run may displace:
       - another ripped pre-existing net that is open as well (its copper
         connects nothing);
       - another ripped pre-existing net the run re-routed, when ITS input
         copper can go back the same way (the cascade is undone link by
         link, and no net ends worse than the step was handed it);
       - a net this run routed, unprotected, with no pour, not a pair
         member and not length-matched -- it is re-routed around the
         restored net, and reports as failed if no path is left. At most
         `MAX_JOINS_DISPLACED` joins of this run's nets are put at risk for
         one victim.
     The plan is made on geometry before anything moves; with one owner the
     run may not displace, nothing is touched.

Two victims do not displace this run's nets. One the operator named in
--rip-existing-nets: that trade was authorised. And, inside a reconciliation
sub-run, one the STEP itself is routing: to the sub-run every net on the outer
run's board is pre-existing, but only a net outside the step's scope is an
earlier step's. Both get their input copper back where it is clear.

Everything goes through the custody primitives (rip_up_net / restore_net),
so the obstacle map, the write-list and the stale-input strip see it as any
other rip and restore.
"""
from __future__ import annotations

from dataclasses import replace as _dc_replace
from typing import Dict, List, Optional, Set

#: Joins (pads - 1) of nets THIS run routed that one victim's restore may put
#: at risk: three 2-pad squatters, the bound the victim-priority restore of
#: the reconciliation sub-run has always used.
MAX_JOINS_DISPLACED = 3

#: How many links of a rip cascade are undone for one victim.
MAX_DEPTH = 6


def remember_original(pcb_data, ripped_net_ids, saved_result,
                      was_in_results) -> None:
    """Keep a pre-existing net's INPUT copper reachable for the whole run.
    Called by rip_up_net at a whole-net rip of an earlier step's route; the
    first rip wins, since a later one saves the net's re-route."""
    reg = getattr(pcb_data, '_preexisting_originals', None)
    if reg is None:
        reg = pcb_data._preexisting_originals = {}
    for rid in ripped_net_ids:
        reg.setdefault(rid, (saved_result, list(ripped_net_ids),
                             was_in_results))


def _net_copper(pcb_data, nid):
    return ([s for s in pcb_data.segments if s.net_id == nid],
            [v for v in pcb_data.vias if v.net_id == nid])


def _graded_connected(pcb_data, nid, segs, vias) -> bool:
    from check_connected import check_net_connectivity
    r = check_net_connectivity(
        nid, segs, vias, pcb_data.pads_by_net.get(nid, []),
        [z for z in pcb_data.zones if z.net_id == nid])
    return bool(r.get('connected'))


def connected_now(pcb_data, nid) -> bool:
    segs, vias = _net_copper(pcb_data, nid)
    return _graded_connected(pcb_data, nid, segs, vias)


def original_connects(pcb_data, nid, saved) -> bool:
    """Would the net be connected on its input copper? The payload plus the
    copper a rip never takes (net-tagged graphics, held and locked copper)."""
    from kicad_parser import is_immutable_copper
    pay_s = list(saved.get('new_segments') or [])
    pay_v = list(saved.get('new_vias') or [])
    have = {id(o) for o in pay_s} | {id(o) for o in pay_v}
    segs, vias = _net_copper(pcb_data, nid)
    segs = pay_s + [s for s in segs if id(s) not in have
                    and (getattr(s, 'graphic', False) or is_immutable_copper(s))]
    vias = pay_v + [v for v in vias if id(v) not in have
                    and is_immutable_copper(v)]
    return _graded_connected(pcb_data, nid, segs, vias)


class _Pass:
    def __init__(self, pcb_data, config, state, routed_net_ids,
                 routed_net_paths, routed_results, remaining_net_ids, results,
                 track_proximity_cache, layer_map, base_obstacles,
                 all_unrouted_net_ids, operator_named, step_scope):
        self.pcb = pcb_data
        self.config = config
        self.state = state
        self.routed_net_ids = routed_net_ids
        self.routed_net_paths = routed_net_paths
        self.routed_results = routed_results
        self.remaining_net_ids = remaining_net_ids
        self.results = results
        self.tpc = track_proximity_cache
        self.layer_map = layer_map
        self.base_obstacles = base_obstacles
        self.all_unrouted_net_ids = all_unrouted_net_ids
        self.operator_named = set(operator_named or ())
        self.step_scope = set(step_scope or ())
        self.originals: Dict[int, tuple] = dict(
            getattr(pcb_data, '_preexisting_originals', None) or {})
        self.successful_delta = 0
        self.report = {'restored': [], 'displaced': {}, 'refused': {}}
        self._orig_ok: Dict[int, bool] = {}
        from kicad_parser import pour_zones
        self._pour_nets = {z.net_id for z in pour_zones(pcb_data.zones)}

    # -- small helpers ----------------------------------------------------
    def name(self, nid) -> str:
        net = self.pcb.nets.get(nid)
        return net.name if net and net.name else f"Net {nid}"

    def orig_ok(self, nid) -> bool:
        if nid not in self._orig_ok:
            saved = self.originals[nid][0]
            self._orig_ok[nid] = bool(
                not saved.get('partial_leg_rip')
                and len(self.originals[nid][1]) == 1
                and len(self.pcb.pads_by_net.get(nid, [])) >= 2
                and original_connects(self.pcb, nid, saved))
        return self._orig_ok[nid]

    def owners(self, nid, gone: Set[int]) -> Optional[Set[int]]:
        """Nets whose copper stands on `nid`'s input copper, the nets in
        `gone` taken as already off the board. None: something that is not
        a net's track or via stands there."""
        from rip_up_reroute import _saved_route_colliders
        out: Set[int] = set()
        for _kind, obj in _saved_route_colliders(
                self.originals[nid][0], self.pcb, sorted({nid} | gone),
                self.config.clearance, config=self.config):
            oid = getattr(obj, 'net_id', None)
            if oid is None or oid <= 0:
                return None
            out.add(oid)
        return out

    def run_net_displaceable(self, oid) -> bool:
        from protected_nets import rip_refusal
        r = self.routed_results.get(oid)
        dp = getattr(self.state, 'diff_pair_by_net_id', None) or {}
        return bool(
            r is not None and not r.get('is_existing_route')
            and oid not in self.originals
            and oid not in dp and oid not in self._pour_nets
            and oid not in self.state.restore_protected_net_ids
            # a length-matched net's meanders are its route (#444)
            and self.name(oid) not in (
                getattr(self.config, '_length_matched_names', None) or ())
            and not rip_refusal(self.pcb, oid, "earlier-net restore", dp))

    # -- the plan ---------------------------------------------------------
    def plan(self, nid, gone: Set[int], restore: List[int], rip: List[int],
             depth: int = 0, victim: Optional[int] = None) -> bool:
        """Extend (gone, restore, rip) so that `nid`'s input copper can go
        back. Leaves the three untouched when it cannot."""
        if depth > MAX_DEPTH:
            return False
        victim = nid if victim is None else victim
        g, rs, rp = set(gone) | {nid}, list(restore), list(rip)
        own = self.owners(nid, g)
        if own is None:
            return False
        for oid in sorted(own):
            if oid in g:
                continue
            if oid in self.originals:
                if not connected_now(self.pcb, oid):
                    # Its copper connects nothing: it comes off, and the net
                    # is restored with this one when it can be, else in its
                    # own turn.
                    g.add(oid)
                    if self.orig_ok(oid):
                        g2, rs2, rp2 = set(g), list(rs), list(rp)
                        if self.plan(oid, g2, rs2, rp2, depth + 1, victim):
                            g, rs, rp = g2, rs2, rp2
                    continue
                if not self.orig_ok(oid) or not self.plan(
                        oid, g, rs, rp, depth + 1, victim):
                    return False
                continue
            if (victim in self.operator_named
                    or self.name(victim) in self.step_scope
                    or not self.run_net_displaceable(oid)):
                return False
            g.add(oid)
            rp.append(oid)
        joins = sum(max(1, len(self.pcb.pads_by_net.get(o, [])) - 1)
                    for o in rp)
        if joins > MAX_JOINS_DISPLACED:
            return False
        rs.append(nid)
        gone.clear(); gone.update(g)
        restore[:] = rs
        rip[:] = rp
        return True

    # -- execution --------------------------------------------------------
    def _rip(self, nid):
        from rip_up_reroute import rip_up_net
        st = self.state
        return rip_up_net(
            nid, self.pcb, self.routed_net_ids, self.routed_net_paths,
            self.routed_results, getattr(st, 'diff_pair_by_net_id', None) or {},
            self.remaining_net_ids, self.results, self.config, self.tpc,
            st.working_obstacles, st.net_obstacles_cache,
            st.ripped_route_layer_costs, st.ripped_route_via_positions,
            self.layer_map, history_conflict=False, note_preexisting=False)

    def _restore(self, nid, saved, rids, wir):
        from rip_up_reroute import restore_net
        st = self.state
        restore_net(
            nid, saved, list(rids), wir, self.pcb, self.routed_net_ids,
            self.routed_net_paths, self.routed_results,
            getattr(st, 'diff_pair_by_net_id', None) or {},
            self.remaining_net_ids, self.results, self.config, self.tpc,
            self.layer_map, st.working_obstacles, st.net_obstacles_cache,
            st.ripped_route_layer_costs, st.ripped_route_via_positions,
            refused_sink=st.collision_refused_net_ids)

    def strip(self, nid):
        """Take off whatever the run left of pre-existing net `nid`: its
        result if it has one, then any piece of a saved payload a stub
        restore put back by itself. Returns the rip's saved entry or None."""
        from obstacle_cache import refresh_net_obstacles
        entry = None
        if nid in self.routed_results:
            was_run_result = not self.routed_results[nid].get(
                'is_existing_route')
            saved, rids, wir = self._rip(nid)
            if saved is not None:
                entry = (saved, rids, wir)
                if wir and was_run_result:
                    self.successful_delta -= 1
        ids = set()
        for src in (self.originals.get(nid),
                    (getattr(self.pcb, '_rip_saved', None) or {}).get(nid)):
            if src:
                ids |= {id(o) for o in (src[0].get('new_segments') or [])}
                ids |= {id(o) for o in (src[0].get('new_vias') or [])}
        n0 = len(self.pcb.segments) + len(self.pcb.vias)
        self.pcb.segments[:] = [s for s in self.pcb.segments
                                if not (s.net_id == nid and id(s) in ids)]
        self.pcb.vias[:] = [v for v in self.pcb.vias
                            if not (v.net_id == nid and id(v) in ids)]
        if len(self.pcb.segments) + len(self.pcb.vias) != n0:
            led = getattr(self.pcb, '_stub_restores', None)
            if led and nid in led:
                led[nid] = [o for o in led[nid] if id(o) not in ids]
            refresh_net_obstacles(self.state.working_obstacles,
                                  self.state.net_obstacles_cache, self.pcb,
                                  self.config, [nid])
        return entry

    def execute(self, victim, gone, restore, rip) -> bool:
        from rip_up_reroute import _saved_route_collides
        from rip_restore import try_terminal_restore
        st = self.state
        ripped_run = []
        for oid in rip:
            saved, rids, wir = self._rip(oid)
            if saved is None:
                continue
            ripped_run.append((oid, saved, rids, wir))
            if wir:
                self.successful_delta -= 1
        stripped = {}
        for nid in sorted(gone - set(rip)):
            stripped[nid] = self.strip(nid)
        done = []
        for nid in restore:
            saved, rids, wir = self.originals[nid]
            if _saved_route_collides(saved, self.pcb, [nid],
                                     self.config.clearance,
                                     config=self.config):
                continue
            self._restore(nid, saved, rids, wir)
            if self.routed_results.get(nid) is saved:
                done.append(nid)
                st.restore_protected_net_ids.add(nid)
                st.collision_refused_net_ids.discard(nid)
                if nid in st.terminal_restores:
                    st.terminal_restores[nid] = 'full'
        # A pre-existing net whose copper came off without a planned restore
        # gets its input copper where that clears now (the state the step was
        # handed it in), else what still clears of what it had.
        for nid in sorted(set(stripped) - set(done)):
            saved, rids, wir = self.originals[nid]
            if (not saved.get('partial_leg_rip') and len(rids) == 1
                    and not _saved_route_collides(
                        saved, self.pcb, [nid], self.config.clearance,
                        config=self.config)):
                self._restore(nid, saved, rids, wir)
                if self.routed_results.get(nid) is saved:
                    continue
            tr = try_terminal_restore(
                self.pcb, self.config, nid,
                working_obstacles=st.working_obstacles,
                net_obstacles_cache=st.net_obstacles_cache)
            if tr in ('full', 'full_open'):
                sv, rids, wir = self.pcb._rip_saved[nid]
                self._restore(nid, sv, rids, wir)
            if tr:
                st.terminal_restores[nid] = tr
        # This run's displaced nets route again, around the restored copper.
        if ripped_run:
            from phase3_routing import _reroute_phase3_ripped_nets
            from routing_context import carry_run_state
            cfg0 = carry_run_state(
                self.config, _dc_replace(self.config, max_rip_up_count=0))
            _reroute_phase3_ripped_nets(
                ripped_run, self.pcb, cfg0, st, self.routed_net_ids,
                self.remaining_net_ids, self.all_unrouted_net_ids,
                self.routed_net_paths, self.routed_results,
                getattr(st, 'diff_pair_by_net_id', None) or {}, self.results,
                self.tpc, self.layer_map, self.base_obstacles, None)
            for oid, _sv, _rids, wir in ripped_run:
                ok = (self.routed_results.get(oid) is not None
                      and connected_now(self.pcb, oid))
                if ok and wir:
                    self.successful_delta += 1
                self.report['displaced'][self.name(oid)] = (
                    'rerouted' if ok else 'open')
        for nid in done:
            self.report['restored'].append(self.name(nid))
        return victim in done

    def run(self) -> dict:
        todo = [nid for nid in sorted(self.originals)
                if nid in self.pcb.nets]
        progress = True
        while progress:
            progress = False
            for nid in todo:
                if not self.orig_ok(nid) or connected_now(self.pcb, nid):
                    continue
                gone: Set[int] = set()
                restore: List[int] = []
                rip: List[int] = []
                if not self.plan(nid, gone, restore, rip):
                    own = self.owners(nid, {nid})
                    self.report['refused'][self.name(nid)] = sorted(
                        self.name(o) for o in (own or ()))
                    continue
                self.report['refused'].pop(self.name(nid), None)
                others = sorted(self.name(o) for o in gone - {nid})
                print(f"  EARLIER-STEP NET '{self.name(nid)}' was connected "
                      f"on the input and is open: putting its input copper "
                      f"back"
                      + (f", taking off {', '.join(others)}" if others else "")
                      + (f" (re-routing {', '.join(self.name(o) for o in rip)}"
                         f" around it)" if rip else ""))
                if self.execute(nid, gone, restore, rip):
                    progress = True
        return self.report


def make_earlier_nets_whole(pcb_data, config, state, routed_net_ids,
                            routed_net_paths, routed_results,
                            remaining_net_ids, results, track_proximity_cache,
                            layer_map, base_obstacles, all_unrouted_net_ids,
                            operator_named=(), step_scope=()):
    """Run the pass. Returns (report, successful_delta): `report` names the
    nets restored, the nets of this run displaced for them (each 'rerouted'
    or 'open') and the open victims left with the owners of their corridor;
    `report['seconds']` is the pass's own time; `successful_delta` is the
    change to the caller's routed count."""
    if not getattr(pcb_data, '_preexisting_originals', None):
        return {'restored': [], 'displaced': {}, 'refused': {}}, 0
    p = _Pass(pcb_data, config, state, routed_net_ids, routed_net_paths,
              routed_results, remaining_net_ids, results,
              track_proximity_cache, layer_map, base_obstacles,
              all_unrouted_net_ids, operator_named, step_scope)
    import time
    t0 = time.time()
    rep = p.run()
    rep['seconds'] = round(time.time() - t0, 2)
    print(f"  Earlier-step nets: {len(rep['restored'])} restored, "
          f"{len(rep['displaced'])} of this run's displaced, "
          f"{len(rep['refused'])} left open ({rep['seconds']}s)")
    return rep, p.successful_delta
