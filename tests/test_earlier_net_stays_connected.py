#!/usr/bin/env python3
"""A net an earlier step connected is not left open by a later step.

One routing layer. VICTIM is pre-routed (connected) through the only gap in
a locked wall; X, the net the step is asked to route, can cross only through
that gap. VICTIM is a rip candidate on the run's own authority (no
--rip-existing-nets), so the ladder rips it, X takes the gap, and VICTIM has
no path left. The step used to ship X routed and VICTIM open on an escape
stub -- a net it was handed connected and was not asked to route.

Now the earlier step's net outranks the run's own: X's copper comes off,
VICTIM's input copper goes back (the same objects, so the writer keeps the
input copper), and X reports as failed, in the step's scope, where a retry
can see it.

A second case names VICTIM in rip_existing_nets: the operator authorised
that trade, and it ships as before. A third hands the same list as the
engine's own grant (what a reconciliation sub-run receives), which is not
the operator's word.

    python3 tests/test_earlier_net_stays_connected.py
"""
import io
import json
import os
import re
import sys
from contextlib import redirect_stdout

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, _ROOT)
sys.path.insert(0, os.path.join(_ROOT, 'py_router'))
sys.path.insert(0, os.path.join(_ROOT, 'py_tools'))

from kicad_parser import BoardInfo
from synth import make_net, make_pad, make_pcb, make_seg

X, VICTIM, WALL = 1, 2, 3

CHECKS = []


def check(name, ok):
    CHECKS.append((name, bool(ok)))
    print(f"  {'PASS' if ok else 'FAIL'}: {name}")


def _board():
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'},
                   copper_layers=['F.Cu', 'B.Cu'],
                   board_bounds=(0.0, 0.0, 10.0, 10.0))
    pads = {
        X: [make_pad(X, 1.0, 5.0, ref='U1', num='1', net_name='X',
                     size_x=0.3, size_y=0.3),
            make_pad(X, 9.0, 5.0, ref='U2', num='1', net_name='X',
                     size_x=0.3, size_y=0.3)],
        VICTIM: [make_pad(VICTIM, 5.0, 4.6, ref='U3', num='1',
                          net_name='VICTIM', size_x=0.2, size_y=0.2),
                 make_pad(VICTIM, 5.0, 5.4, ref='U3', num='2',
                          net_name='VICTIM', size_x=0.2, size_y=0.2)],
        WALL: [],
    }

    def wall(x1, y1, x2, y2):
        return make_seg(x1, y1, x2, y2, net_id=WALL, width=0.3, locked=True)
    segs = [
        make_seg(5.0, 4.6, 5.0, 5.4, net_id=VICTIM, width=0.15),
        wall(5.0, 0.0, 5.0, 4.2), wall(5.0, 5.8, 5.0, 10.0),
        wall(4.0, 4.0, 6.0, 4.0), wall(4.0, 6.0, 6.0, 6.0),
        wall(4.0, 4.0, 4.0, 4.6), wall(4.0, 5.4, 4.0, 6.0),
        wall(6.0, 4.0, 6.0, 4.6), wall(6.0, 5.4, 6.0, 6.0),
    ]
    return make_pcb(
        nets={X: make_net(X, 'X'), VICTIM: make_net(VICTIM, 'VICTIM'),
              WALL: make_net(WALL, 'WALL')},
        segments=segs, pads_by_net=pads, board_info=bi)


def _route(**kw):
    from route import batch_route
    pcb = _board()
    orig = [s for s in pcb.segments if s.net_id == VICTIM]
    buf = io.StringIO()
    with redirect_stdout(buf):
        _ok, _fail, _t, data = batch_route(
            'synthetic', '', ['X'], layers=['F.Cu'], clearance=0.1,
            track_width=0.15, via_size=0.5, via_drill=0.3, grid_step=0.1,
            ordering_strategy='original', final_reconcile=False,
            return_results=True, pcb_data=pcb, **kw)
    out = buf.getvalue()
    m = re.findall(r'JSON_SUMMARY: (\{.*\})', out)
    return pcb, orig, data, out, (json.loads(m[-1]) if m else {})


def _connected(pcb, nid):
    from check_connected import check_net_connectivity
    return bool(check_net_connectivity(
        nid, [s for s in pcb.segments if s.net_id == nid],
        [v for v in pcb.vias if v.net_id == nid],
        pcb.pads_by_net.get(nid, []), []).get('connected'))


def _clear_corridor_case():
    """The pass itself, on a net ripped TWICE whose corridor is clear at the
    end: the ordinary rip registry holds its partial re-route, the board
    holds one piece of the input copper a stub restore put back, and no
    result owns the net. Its input copper -- three segments, saved at the
    first rip -- goes back whole, each object once."""
    import types
    from earlier_nets import make_earlier_nets_whole, remember_original
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'},
                   copper_layers=['F.Cu', 'B.Cu'],
                   board_bounds=(0.0, 0.0, 10.0, 10.0))
    V, OTHER = 2, 4
    pads = {V: [make_pad(V, 2.0, 5.0, ref='U3', num='1', net_name='V',
                         size_x=0.2, size_y=0.2),
                make_pad(V, 8.0, 5.0, ref='U3', num='2', net_name='V',
                         size_x=0.2, size_y=0.2)],
            OTHER: []}
    orig = [make_seg(2.0, 5.0, 4.0, 5.0, net_id=V, width=0.15),
            make_seg(4.0, 5.0, 6.0, 5.0, net_id=V, width=0.15),
            make_seg(6.0, 5.0, 8.0, 5.0, net_id=V, width=0.15)]
    far = make_seg(1.0, 8.0, 9.0, 8.0, net_id=OTHER, width=0.15)
    pcb = make_pcb(nets={V: make_net(V, 'V'), OTHER: make_net(OTHER, 'O')},
                   segments=[orig[0], far], pads_by_net=pads, board_info=bi)
    saved = {'net_id': V, 'new_segments': list(orig), 'new_vias': [],
             'is_existing_route': True}
    remember_original(pcb, [V], saved, False)
    partial = {'net_id': V, 'new_vias': [],
               'new_segments': [make_seg(2.0, 5.0, 3.0, 6.0, net_id=V,
                                         width=0.15)]}
    pcb._rip_saved = {V: (partial, [V], True)}
    state = types.SimpleNamespace(
        working_obstacles=None, net_obstacles_cache=None,
        ripped_route_layer_costs={}, ripped_route_via_positions={},
        diff_pair_by_net_id={}, restore_protected_net_ids=set(),
        collision_refused_net_ids=set(), terminal_restores={V: 'stub'})
    from routing_config import GridRouteConfig
    cfg = GridRouteConfig(clearance=0.1, track_width=0.15, grid_step=0.1,
                          layers=['F.Cu'])
    routed_results, results, routed_ids = {}, [], []
    buf = io.StringIO()
    with redirect_stdout(buf):
        rep, delta = make_earlier_nets_whole(
            pcb, cfg, state, routed_ids, {}, routed_results, [V], results,
            None, {'F.Cu': 0}, None, [])
    on_board = [s for s in pcb.segments if s.net_id == V]
    check("twice-ripped net: its three input segments are back, each once",
          len(on_board) == 3
          and all(sum(1 for s in on_board if s is o) == 1 for o in orig))
    check("twice-ripped net: connected, owned by its input payload, "
          "recorded 'full' and protected",
          _connected(pcb, V) and routed_results.get(V) is saved
          and state.terminal_restores[V] == 'full'
          and V in state.restore_protected_net_ids
          and rep['restored'] == ['V'] and delta == 0)

    # The same net with another net's copper across its corridor, owned by
    # no result of this run: nothing may be displaced, nothing is touched.
    pcb.segments[:] = [orig[0], far,
                       make_seg(5.0, 4.0, 5.0, 6.0, net_id=OTHER, width=0.15)]
    remember_original(pcb, [V], saved, False)
    pcb._rip_saved = {V: (partial, [V], True)}
    state.terminal_restores[V] = 'stub'
    state.restore_protected_net_ids.clear()
    routed_results.clear()
    with redirect_stdout(buf):
        rep, _d = make_earlier_nets_whole(
            pcb, cfg, state, routed_ids, {}, routed_results, [V], results,
            None, {'F.Cu': 0}, None, [])
    check("corridor held by copper the run may not displace: board untouched "
          "and the holder named",
          [s for s in pcb.segments if s.net_id == V] == [orig[0]]
          and rep['refused'] == {'V': ['O']} and not rep['restored'])


def main():
    print("the run's own rip candidate: the earlier net outranks the new one")
    pcb, orig, data, out, summary = _route(rip_preexisting=True)
    sys.stdout.write(out)
    check("the scenario ran: VICTIM was ripped as a pre-existing net",
          "PRE-EXISTING rip: 'VICTIM'" in out)
    check("VICTIM is connected on the board the step ships",
          _connected(pcb, VICTIM))
    strip = {id(s) for s in data['segments_to_remove']}
    check("VICTIM's input copper is on the board and not stripped",
          all(any(s is o for s in pcb.segments) and id(o) not in strip
              for o in orig))
    check("no result re-emits VICTIM copper beside the input copper",
          not [s for r in data['results']
               for s in (r.get('new_segments') or []) if s.net_id == VICTIM])
    check("X is not connected and is reported failed in the step's scope",
          not _connected(pcb, X) and 'X' in (
              summary.get('failed_single', []) + summary.get('open_single', [])
              + [e['net_name'] for e in summary.get('failed_multipoint', [])]))
    en = summary.get('earlier_nets') or {}
    check("the summary names the restore and the net displaced for it",
          en.get('restored') == ['VICTIM']
          and list(en.get('displaced') or {}) == ['X'])
    check("VICTIM is not listed as ripped open",
          'VICTIM' not in (summary.get('ripped_open') or [])
          and 'VICTIM' not in (summary.get('coverage_gate_nets') or []))

    print("named in rip_existing_nets: the operator's trade ships as before")
    pcb2, _o2, _d2, out2, s2 = _route(rip_existing_nets=['VICTIM'])
    check("X routed through the corridor the operator opened",
          _connected(pcb2, X))
    check("VICTIM is reported, not restored over X",
          not _connected(pcb2, VICTIM)
          and not (s2.get('earlier_nets') or {}).get('restored'))

    print("authority the engine granted itself (a reconciliation sub-run's "
          "list, none of it the operator's): the earlier net outranks again")
    pcb3, _o3, _d3, _out3, s3 = _route(rip_existing_nets=['VICTIM'],
                                       operator_rip_nets=[])
    check("VICTIM is connected, X is not",
          _connected(pcb3, VICTIM) and not _connected(pcb3, X))

    print("...unless the step itself is routing that net: to a sub-run it is "
          "pre-existing, but it is no earlier step's")
    pcb4, _o4, _d4, _out4, _s4 = _route(rip_existing_nets=['VICTIM'],
                                        operator_rip_nets=[],
                                        step_scope_nets=['VICTIM', 'X'])
    check("X keeps the corridor", _connected(pcb4, X)
          and not _connected(pcb4, VICTIM))

    print("the pass on a twice-ripped net")
    _clear_corridor_case()

    bad = [n for n, ok in CHECKS if not ok]
    print(f"{len(CHECKS) - len(bad)}/{len(CHECKS)} checks passed")
    if bad:
        print("FAILED: " + ", ".join(bad))
        sys.exit(1)
    print("ALL PASS")


if __name__ == '__main__':
    main()
