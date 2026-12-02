#!/usr/bin/env python3
"""#2098: a gap two links rebind to is welded once per round.

Cluster mode (#648/#666) rebinds a coincident zone|zone link to the true gap
between its island and the main cluster. Two links on the same orphan island
rebind to the SAME gap. The links are not re-read until the next round's
oracle pass, so the second one used to weld that gap again: one identical
sliver segment per duplicate entry. The round now keys the copper it laid on
the rebound endpoints, and a later link of the round naming a gap already
welded is skipped and counted (`JSON_ORACLE.dedup_welded_skipped`).

The link source, the exact islands, the gap derivation and the routers are
stubbed (the sliver weld succeeds), so no KiCad is needed.

    python3 tests/test_2098_oracle_rebound_gap_once.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from test_1564_oracle_zone_stand_in import ISLANDS, _board  # noqa: E402

# Two coincident zone|zone links on the orphan island, at different anchors.
LINKS = [('A', (30.0, 10.0, 'B.Cu', 'zone'), (30.0, 10.0, 'B.Cu', 'zone')),
         ('A', (30.0, 30.0, 'B.Cu', 'zone'), (30.0, 30.0, 'B.Cu', 'zone'))]
# The gap both rebind to: under 1 mm, same layer, so the sliver weld runs.
GAP_A = (20.5, 10.0, 'B.Cu')
GAP_B = (20.0, 10.0, 'B.Cu')


def _run():
    import kicad_oracle
    import kicad_exact_fill
    import plane_region_connector
    import net_rescue
    from kicad_parser import Segment
    from routing_config import GridRouteConfig
    welds = []

    def _weld(pcb_data, net_id, ax, ay, bx, by, layer, config, **k):
        welds.append((round(ax, 2), round(ay, 2), round(bx, 2), round(by, 2)))
        return Segment(ax, ay, bx, by, config.track_width, layer, net_id)

    saved = (kicad_exact_fill.exact_unconnected,
             kicad_oracle.kicad_unconnected,
             kicad_exact_fill.refill_islands,
             plane_region_connector.route_plane_connection_wide,
             net_rescue._attempt_edge, kicad_oracle._direct_sliver_weld,
             kicad_oracle._exact_fill_endpoints)
    kicad_exact_fill.exact_unconnected = lambda *a, **k: list(LINKS)
    kicad_oracle.kicad_unconnected = lambda *a, **k: None
    kicad_exact_fill.refill_islands = \
        lambda *a, **k: {k_: [list(p) for p in v] for k_, v in ISLANDS.items()}
    plane_region_connector.route_plane_connection_wide = \
        lambda *a, **k: (None, 0)
    net_rescue._attempt_edge = lambda *a, **k: (None, None)
    kicad_oracle._direct_sliver_weld = _weld
    kicad_oracle._exact_fill_endpoints = \
        lambda *a, **k: ([(25.0, 10.0, 'B.Cu')], [(20.0, 10.0, 'B.Cu')],
                         GAP_A, GAP_B, 'B.Cu')
    out = io.StringIO()
    try:
        with tempfile.TemporaryDirectory() as td:
            board = os.path.join(td, 'b.kicad_pcb')
            _board(board)
            cfg = GridRouteConfig(clearance=0.2, track_width=0.2,
                                  via_size=0.6, via_drill=0.3,
                                  layers=['F.Cu', 'B.Cu'],
                                  board_edge_clearance=0.2)
            with contextlib.redirect_stdout(out):
                kicad_oracle.oracle_reconnect(
                    board, ['A'], cfg, track_via_clearance=0.2,
                    hole_to_hole_clearance=0.2, max_rounds=1)
    finally:
        (kicad_exact_fill.exact_unconnected, kicad_oracle.kicad_unconnected,
         kicad_exact_fill.refill_islands,
         plane_region_connector.route_plane_connection_wide,
         net_rescue._attempt_edge, kicad_oracle._direct_sliver_weld,
         kicad_oracle._exact_fill_endpoints) = saved
    return out.getvalue(), welds


def test_a_rebound_gap_is_welded_once_per_round():
    log, welds = _run()
    rebound = log.count('cluster mode: true gap (20.50,10.00)')
    assert rebound == 2, \
        f"both links must rebind to the one gap (got {rebound}):\n{log}"
    assert welds == [(20.5, 10.0, 20.0, 10.0)], \
        f"the gap was welded {len(welds)} times, not once:\n{log}"
    assert 'round already welded -- skipped' in log, log
    print("  PASS: two links rebound to one gap; it is welded once and the "
          "second link is skipped")


TESTS = [test_a_rebound_gap_is_welded_once_per_round]


if __name__ == '__main__':
    for t in TESTS:
        t()
    print(f"OK -- {len(TESTS)} case(s)")
