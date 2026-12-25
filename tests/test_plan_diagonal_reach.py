#!/usr/bin/env python3
"""A planned route keeps its distance between two cells as well as on them (py_router/plan_together.py, `_reach`).

  python3 tests/test_plan_diagonal_reach.py

The plan's routes run from cell to cell of the router's grid, and what one keeps from another is a set of cells round it. A
reach of 7.80 cells holds (5, 6) and (6, 5), each 7.81 away -- and the diagonal step from one to the other passes 7.78 from the
middle. What the plan keeps is judged as drawn: such a route fell, a micrometre too near, and was left to the search.

1. The cells of a reach: where a diagonal step between two cells at the reach passes inside it, both belong to it; every other
   reach is the plain one.
2. Twenty nets in a mixed order over two layers, at sizes whose via has such a reach from a track, and at sizes whose tracks
   have such a pitch: every net planned, none falls as drawn.
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import env_knobs                                                            # noqa: E402
import plan_together as pt                                                  # noqa: E402
import test_plan_passes_keep_settled as T                                   # noqa: E402  (its boards)
from kicad_parser import parse_kicad_pcb                                    # noqa: E402
from routing_config import GridRouteConfig                                  # noqa: E402


def plan(path, n, **size):
    """the route step's plan of the board at the sizes given -> its report"""
    old, got, real = os.environ.get('KICAD_PLAN_TOGETHER'), {}, pt.plan_routes

    def seen(*a, **k):
        out = real(*a, **k)
        got.update(out[1])
        return out
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()
    pt.plan_routes = seen
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], via_drill=0.2, grid_step=0.05, **size)
            ids = {m.name: i for i, m in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(f'N{i}', ids[f'N{i}']) for i in range(n)])
    finally:
        pt.plan_routes = real
        os.environ.pop('KICAD_PLAN_TOGETHER')
        if old is not None:
            os.environ['KICAD_PLAN_TOGETHER'] = old
        env_knobs.refresh()
    return got


def main():
    for cells, more in ((7.8, {(5, 6), (6, 5)}), (5.0, {(3, 4), (4, 3)}), (8.0, set()), (2.54, set()), (4.9, set())):
        got = pt._reach(cells * 0.05, 0.05)
        plain = {(i, j) for i in range(-9, 10) for j in range(-9, 10) if math.hypot(i, j) < cells - 1e-6}
        T.check(f'1. a reach of {cells} cells: the nearer ones' + (' and the ends of the steps that pass inside it' if more else ' alone'),
                {(abs(i), abs(j)) for i, j in got - plain} == more and plain <= got, f'{len(plain)} cells, {len(got - plain)} more')
    with tempfile.TemporaryDirectory() as td:
        for what, size in (('a via 7.8 cells from a track', dict(clearance=0.09, track_width=0.1, via_size=0.5)),
                           ('two tracks 5 cells apart', dict(clearance=0.125, track_width=0.125, via_size=0.45))):
            left = []
            for seed in (1, 2, 3):
                path = os.path.join(td, f'{seed}.kicad_pcb')
                T.write(path, seed, 20, 0, 18, 12)
                rep = plan(path, 20, **size)
                left.append((rep['planned'], len(rep['close'])))
            T.check(f'2. {what}: every net planned, none falls as drawn', all(p == 20 and not c for p, c in left),
                    f'(planned, fallen) of 20: {left}')
    print(f'\n{T.N[0] - len(T.BAD)} of {T.N[0]} checks hold')
    return 1 if T.BAD else 0


if __name__ == '__main__':
    sys.exit(main())
