#!/usr/bin/env python3
"""#1055: the polarity crossover reaches the sites along the whole path.

The crossover (py_router/diff_pair_crossover.py, the polarity ladder's last
rung) crosses a pair's legs at a layer change when its two ends need opposite
hands. Two things kept it from pairs that need it:

  1. its whole attempt budget went to ONE site's layer choices: each site
     offers every other layer times two dive orders, so on a board of five or
     more copper layers the first site that cleared the checks took all
     MAX_SITE_ATTEMPTS, and no site further along the path was ever tried;
  2. a run site's entry pose stood on the run's first point -- a corner of
     the path -- so the span routed to it had no straight approach for the
     router's setback there: it looped round to arrive along the run and
     laid its legs across each other, at every such site.

This drives try_crossover in process (a synthetic six-layer board, a
centreline with a corner before its long run, and a span router that records
where it was sent and fails). Main's search runs first, unchanged, so a pair
it routes keeps its crossover; only a pair it leaves unrouted gets the second
search, whose attempts must reach several sites, every run site's entry
keeping the router's setback plus a grid step of straight run before it.

    python3 -X utf8 tests/test_1055_crossover_reach.py
"""
import contextlib
import io
import math
import os
import shutil
import sys
import tempfile
import types

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [TESTS, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
from synth import RoutingBoard  # noqa: E402

FAILS = []

LAYERS6 = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


class _Board6(RoutingBoard):
    _IDS = {'F.Cu': 0, 'In1.Cu': 1, 'In2.Cu': 2, 'In3.Cu': 3, 'In4.Cu': 4, 'B.Cu': 31}


def part_a(td):
    print('A. try_crossover spreads its attempts over sites, each entry with room to arrive')
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import diff_pair_crossover as dpc
    b = _Board6(w=40, h=30, layers=LAYERS6)
    # the pair's pads, well away from where the crossover is tried
    b.pad('J1', 35.0, 25.0, 'DX_P', sx=0.4, sy=0.4)
    b.pad('J2', 35.0, 26.0, 'DX_N', sx=0.4, sy=0.4)
    path = os.path.join(td, 'a.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    p_id = next(i for i, n in pcb.nets.items() if n.name == 'DX_P')
    n_id = next(i for i, n in pcb.nets.items() if n.name == 'DX_N')
    cfg = GridRouteConfig(layers=list(LAYERS6), grid_step=0.1, track_width=0.1, clearance=0.1,
                          via_size=0.3, via_drill=0.15, diff_pair_gap=0.1, hole_to_hole_clearance=0.2)
    with contextlib.redirect_stdout(io.StringIO()):
        obs = build_base_obstacle_map(pcb, cfg, [p_id, n_id])
    # a short run, a 45-degree corner, then the long run every site stands on
    corner = (6.7, 10.7)
    natural = {'centerline': [(5.0, 10.0, 0), (6.0, 10.0, 0), (corner[0], corner[1], 0), (30.0, 10.7, 0)],
               'p_sign': 1, 'src_ep': (50, 100, 50, 102, 0, 5.0, 10.0, 5.0, 10.2),
               'tgt_ep': (300, 106, 300, 108, 0, 30.0, 10.6, 30.0, 10.8),
               'src_forced': None, 'tgt_forced': None}
    entries = []

    def route_fn(pcb_data, diff_pair, config, obstacles, base_obstacles, unrouted_stubs, endpoints=None,
                 **kw):
        ep = endpoints[1]
        entries.append(((ep[5] + ep[7]) / 2, (ep[6] + ep[8]) / 2))
        return {'failed': True, 'iterations': 0}
    pair = types.SimpleNamespace(p_net_id=p_id, n_net_id=n_id)
    with contextlib.redirect_stdout(io.StringIO()):
        res = dpc.try_crossover(pcb, pair, cfg, obs, obs, [], natural, route_fn)
    check('no attempt is shipped (the span router fails every one)', res is None)
    M = dpc.MAX_SITE_ATTEMPTS
    check(f'both searches spend their budget: {2 * M} attempts', len(entries) == 2 * M, f'{len(entries)}')
    first, second = entries[:M], entries[M:]
    # The first search is main's, unchanged, so a pair it routes keeps its
    # crossover: one site's layer choices before the next site.
    check("the first search is main's: its attempts stand at one site",
          len({(round(x, 3), round(y, 3)) for x, y in first}) == 1, f'{sorted(set(first))}')
    sites = sorted({(round(x, 3), round(y, 3)) for x, y in second})
    # Mutation: one site's layers before the next site (the old loop) -- all
    # eight attempts stand at the run's first site.
    check('the second search reaches at least three sites along the path', len(sites) >= 3, f'{sites}')
    setback = cfg.diff_pair_centerline_setback or (cfg.track_width + cfg.diff_pair_gap) / 2 * 4
    room = min(x - corner[0] for x, _y in second)
    # Mutation: the entry on the run's first point (no approach room) -- 0.0.
    check("every entry of the second search keeps the router setback plus a grid step of run before it",
          room >= setback + cfg.grid_step - 1e-6, f'{room:.3f} < {setback + cfg.grid_step:.3f}')
    pts = natural['centerline']
    total = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:]))
    to_corner = total - math.hypot(pts[-1][0] - corner[0], pts[-1][1] - corner[1])

    def to_an_end(e):
        a = to_corner + (e[0] - corner[0])
        return min(a, total - a)
    check('the second search starts at the site nearest an end of the path',
          to_an_end(second[0]) <= min(to_an_end(e) for e in second) + 1e-6, f'{second[0]}')


def main():
    td = tempfile.mkdtemp(prefix='t1055r_')
    try:
        part_a(td)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'\nFAILED {len(FAILS)}: ' + '; '.join(FAILS))
        return 1
    print('\nALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
