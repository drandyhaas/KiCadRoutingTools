#!/usr/bin/env python3
"""#1554: a net an earlier step had complete, ripped by this step, must not
ship broken without a retry.

A phase-3 tap rip-up re-routes its victim, and decided whether the victim is
multi-point from its SAVED result's mst_edges. A pre-existing victim's saved
result is the registration of copper from an earlier step, which never carries
mst_edges, so a 3-pad victim was re-routed as a 2-terminal net with no taps:
one pad shipped open while the log said "Re-routed main path".

Check: _reroute_phase3_ripped_nets routes a ripped 3-pad pre-existing victim
through route_multipoint_main with all three terminals; a 2-pad victim still
goes through route_net_with_obstacles. (A net the final reconciliation takes
up and leaves open: test_reconcile_best_lap.)

    python3 tests/test_1554_rip_victims_retried.py
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import PCBData, BoardInfo, Net, Pad                 # noqa: E402
from routing_config import GridRouteConfig                            # noqa: E402
from routing_state import RoutingState                                # noqa: E402
import phase3_routing as P3                                           # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


# ---------------------------------------------------------------- check 1
def victim_board(n_pads):
    pcb = PCBData(
        board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'},
                             copper_layers=['F.Cu', 'B.Cu'],
                             board_bounds=(0.0, 0.0, 50.0, 50.0)),
        nets={7: Net(net_id=7, name='V')},
        footprints={}, vias=[], segments=[], pads_by_net={}, zones=[])
    pcb.pads_by_net = {7: [
        Pad(pad_number=str(i + 1), net_id=7, net_name='V', global_x=x,
            global_y=10.0 + 3.0 * i, local_x=0.0, local_y=0.0, size_x=0.5,
            size_y=0.5, shape='circle', layers=['F.Cu'], drill=0.0,
            pad_type='smd', component_ref=f'U{i + 1}')
        for i, x in enumerate((10.0, 20.0, 30.0)[:n_pads])]}
    pcb._rip_saved = {}
    return pcb


def reroute_victim(n_pads):
    """Rip-reroute a victim whose saved result is a PRE-EXISTING
    registration (what route.py registers for earlier-step copper): no
    mst_edges. Its copper is already off the board (ripped)."""
    pcb = victim_board(n_pads)
    saved = {'net_id': 7, 'new_segments': [], 'new_vias': [],
             'iterations': 0, 'is_existing_route': True}
    cfg = GridRouteConfig(clearance=0.2, track_width=0.2, via_size=0.6,
                          via_drill=0.3, grid_step=0.1, layers=['F.Cu', 'B.Cu'],
                          max_rip_up_count=0)
    state = RoutingState(pcb_data=pcb, config=cfg)
    state.working_obstacles = None
    calls = []
    real = (P3.build_single_ended_obstacles, P3.route_net_with_obstacles,
            P3.route_multipoint_main)
    P3.build_single_ended_obstacles = lambda *a, **k: (None, None)
    P3.route_net_with_obstacles = (
        lambda *a, **k: calls.append(('two-terminal', None)) or {'failed': True})
    P3.route_multipoint_main = (
        lambda pcb_data, nid, config, obstacles, pads, **k:
        calls.append(('multipoint', len(pads))) or {'failed': True})
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            P3._reroute_phase3_ripped_nets(
                [(7, saved, [7], True)], pcb, cfg, state, [], [], [7], {},
                {}, {}, [], {}, {'F.Cu': 0, 'B.Cu': 1}, None, None)
    finally:
        (P3.build_single_ended_obstacles, P3.route_net_with_obstacles,
         P3.route_multipoint_main) = real
    return calls


print("1. a ripped pre-existing victim re-routes by its pad count")
calls = reroute_victim(3)
check("3-pad victim: multi-point main route over all three terminals",
      calls == [('multipoint', 3)], str(calls))
calls = reroute_victim(2)
check("2-pad victim: two-terminal route, as before",
      calls == [('two-terminal', None)], str(calls))


if failures:
    print(f"\nFAILED: {failures}")
    sys.exit(1)
print("\nALL PASSED")
