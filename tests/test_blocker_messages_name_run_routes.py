#!/usr/bin/env python3
"""Two messages that named a route of THIS run wrongly.

  python3 tests/test_blocker_messages_name_run_routes.py

1. "Static blockers: ... pre-existing tracks: X" named every foreign track at a stalled frontier as pre-existing,
   including a route the run itself laid and its plan kept (one no ladder rips, so it is static to the search). Now
   the step's input copper (rip_up_reroute.mark_input_copper) is pre-existing, and a route of this run is named
   apart, with the reason its in-run ladders may not rip it ("X (planned)"). A run that marked no input copper
   reads as before.
2. The finer-grid rung (#1763) and the #572 lap authority printed "rip authority over X" for a blocker the run's
   plan routed, which no lap rips (plan_together.KEPT is dropped from every lap's rippable set). The clause they
   share (finer_grid_rung.authority_words) names such a blocker apart.

Fails on a tree without the split (1) or the clause (2).
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from routing_config import GridCoord, GridRouteConfig                     # noqa: E402
from synth import make_net, make_pcb, make_seg                            # noqa: E402

BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(mark):
    from rip_up_reroute import mark_input_copper
    import protected_nets
    nets = {1: make_net(1, 'ME'), 2: make_net(2, 'OLD'), 3: make_net(3, 'KEPT'), 4: make_net(4, 'NEW')}
    old = make_seg(4.0, 5.0, 6.0, 5.0, layer='F.Cu', net_id=2, width=0.2)
    pcb = make_pcb(nets=nets, segments=[old], pads_by_net={})
    if mark:
        mark_input_copper(pcb)
    pcb.segments += [make_seg(4.0, 5.2, 6.0, 5.2, layer='F.Cu', net_id=3, width=0.2),
                     make_seg(4.0, 4.8, 6.0, 4.8, layer='F.Cu', net_id=4, width=0.2)]
    pcb._protection_map_memo = {}
    protected_nets.protect_planned(pcb, 'KEPT')
    return pcb


def static_checks():
    from blocking_analysis import analyze_static_blockers, print_blocking_analysis
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1, track_width=0.2, clearance=0.2)
    cell = GridCoord(cfg.grid_step).to_grid(5.0, 5.0)
    cells = [(cell[0], cell[1], 0)]
    pcb = board(mark=True)
    st = analyze_static_blockers(cells, pcb, cfg, nets_to_route={1}, stalled_net_id=1)
    check("1a. the step's input copper is pre-existing, this run's routes are named apart with their reason",
          st['tracks'] == ['OLD'] and st.get('run_tracks') == ['KEPT (planned)', 'NEW'],
          f"tracks {st['tracks']}, run {st.get('run_tracks')}")
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        print_blocking_analysis([], blocked_cells=cells, pcb_data=pcb, config=cfg, nets_to_route={1},
                                stalled_net_id=1)
    line = next((ln for ln in buf.getvalue().splitlines() if 'Static blockers' in ln), '')
    check("1b. the printed line says so: no route of this run under 'pre-existing tracks'",
          'pre-existing tracks: OLD;' in line and "this run's routes: KEPT (planned), NEW" in line, line.strip())
    pcb = board(mark=False)
    st = analyze_static_blockers(cells, pcb, cfg, nets_to_route={1}, stalled_net_id=1)
    check('1c. a run that marked no input copper reads as before',
          st['tracks'] == ['KEPT', 'NEW', 'OLD'] and not st.get('run_tracks'),
          f"tracks {st['tracks']}, run {st.get('run_tracks')}")


def authority_checks():
    try:
        from finer_grid_rung import authority_words
    except ImportError as e:
        check("2. a lap's authority clause names a plan-routed blocker apart", False, str(e))
        return
    w = authority_words(['A', 'K', 'B'], {'K'})
    check("2a. a lap's authority clause grants only what a lap may rip and names a plan-routed blocker apart",
          w == " with rip authority over A, B (none over K: routed by the run's plan, which no lap rips)", w)
    w = authority_words(['K'], {'K'})
    check('2b. no authority is claimed when every blocker was routed by the plan',
          'with rip authority' not in w and 'none over K' in w, w)
    check('2c. nothing is printed for no blockers', authority_words([], {'K'}) == '')


def main():
    static_checks()
    authority_checks()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
