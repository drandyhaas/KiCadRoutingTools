#!/usr/bin/env python3
"""WHAT A RUN OF THE ROUTER HOLDS GOES WITH IT.

  python3 tests/test_a_run_lets_go.py                              (about 3 s)

A route step runs the router again and again in one process: to join what the plane repair cut, for the laps, for the nets still open. Of each run something stayed: its
prices along all tracks (64 runs back), its config with the pours' prices on it where a question had no way, the boards of the last eight, and its own maps to the end
of the step. A board of 15 million cells came to 11 GB so, and was ended. A board of 30 x 30 mm with a pour, a net that two of its pads are joined by and one with a
pad walled in on both layers:

1. a run on a board it reads itself: no board, no config and no price of the pours is left when it is through;
2. runs on one board that is handed to each: the question that has no way is remembered, and no config or price of an earlier run with it;
3. a lap begins with the first run's maps let go;
4. the cells round a search that failed are kept as small numbers, and the nets in the way told from them are those told from a list.
"""
import collections
import contextlib
import gc
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'rust_router', 'tests')]
from test_narrow_places import text                                                              # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def alive():
    gc.collect()
    n = collections.Counter(type(o).__name__ for o in gc.get_objects())
    return {k: n[k] for k in ('PCBData', 'GridRouteConfig', 'FragilityField', 'RoutingState') if n[k]}


def main():
    import blocking_analysis as BA
    import route as R
    import routing_context as RC
    import routing_state
    from kicad_parser import Segment, parse_kicad_pcb
    wall = [(f'W{k}', 'W', 8 + dx, 20 + dy, 1.0, 1.0, 1) for k, (dx, dy) in enumerate([(x, y) for x in (-1.05, 0, 1.05) for y in (-1.05, 0, 1.05) if x or y])]
    pads = [('A1', 'A', 4, 5, 1, 1, 0), ('A2', 'A', 26, 5, 1, 1, 0), ('B1', 'B', 8, 20, 0.6, 0.6, 0), ('B2', 'B', 26, 20, 1, 1, 0), ('G1', 'GND', 4, 28, 1, 1, 0), ('G2', 'GND', 26, 28, 1, 1, 0), *wall]
    how = dict(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.25, via_size=0.6, via_drill=0.3, grid_step=0.1)
    with tempfile.TemporaryDirectory(prefix='t_go_') as d:
        b, out = os.path.join(d, 'b.kicad_pcb'), os.path.join(d, 'o.kicad_pcb')
        with open(b, 'w', encoding='utf-8') as f:
            s = text(['A', 'B', 'GND', 'W'], pads, size=(30, 30))
            zone = '(zone (net 3) (net_name "GND") (layer "B.Cu") (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) ' \
                   '(polygon (pts (xy 1 1) (xy 29 1) (xy 29 29) (xy 1 29))))'
            f.write(s.rstrip()[:-1] + zone + '\n)\n')

        def run(*a, **kw):
            with contextlib.redirect_stdout(io.StringIO()) as told:
                R.batch_route(*a, ['A', 'B'], **{**how, **kw})
            return told.getvalue()
        states, make = [], R.create_routing_state

        def seen(*a, **kw):
            states.append((make(*a, **kw), [s.working_obstacles is None and not s.net_obstacles_cache and not s.track_proximity_cache for s, _was in states]))
            return states[-1][0]
        R.create_routing_state = seen
        try:
            log = run(b, out)
        finally:
            R.create_routing_state = make
        check('3. a lap ran, and each run before it had let its maps go by then', 'Final reconciliation: retrying' in log and len(states) > 1 and all(all(were) for _s, were in states), [w for _s, w in states])
        del states[:]
        check('1. a run on a board of its own leaves nothing', alive() == {}, alive())
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(b)
        for k in range(3):
            pcb.segments[:] = [s for s in pcb.segments if s.net_id != 1]
            pcb._copper_epoch = getattr(pcb, '_copper_epoch', 0) + 1
            run(b, '', pcb_data=pcb, return_results=True, final_reconcile=False)
        left = alive()
        check('2. of three runs on one board the board alone', left == {'PCBData': 1}, left)
        check('2. ...and the question without a way is remembered', len(pcb.__dict__.get('_asked_in_vain') or {}) >= 1 and not RC._DERIVED_SOURCES, len(RC._DERIVED_SOURCES))

        from routing_config import GridRouteConfig
        cfg = GridRouteConfig(**how)
        pcb.segments.append(Segment(10.0, 10.0, 10.0, 18.0, 0.25, 'F.Cu', 4))
        cells = [(100 + dx, y, 0) for dx in (-3, 3) for y in range(100, 180)] + [(40, 50, 1)]
        kept = BA.Cells(cells[:50], cells[50:])
        tell = lambda its: [(q.net_id, q.blocked_count, q.track_cells, q.via_cells) for q in BA.analyze_frontier_blocking(its, pcb, cfg, {4: []})]      # noqa: E731
        check('4. the same cells in the same order, twelve bytes each', list(kept) == cells and len(kept) == len(cells) and kept.at.nbytes == 12 * len(cells) and not BA.Cells() and list(BA.Cells(kept, [(1, 2, 0)])) == cells + [(1, 2, 0)])
        check('4. ...and the same nets in the way', tell(kept) == tell(cells) != [], (tell(kept), tell(cells)))
    routing_state  # (imported for its name in the listing above)


if __name__ == '__main__':
    main()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
