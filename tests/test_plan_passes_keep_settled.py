#!/usr/bin/env python3
"""A plan's later passes keep what its first pass settled (py_router/plan_together.py: negotiate).

  python3 tests/test_plan_passes_keep_settled.py

The plan's routes are negotiated: the price of standing on another route grows a round at a time until the routes stand
apart. Then, a pass at a time, the supply pads the routes cut off are given vias and the routes give way to them. Each such
pass began at the first round's price again, at which a route asked again for one via leaned on its neighbours and those on
theirs: the settled plan came undone, a pass has a few rounds without a gain before it stops, and nets the first pass had
routed were left out as standing on one another's ground. And a pass handed on its last round, not its best.

Each board is drawn here: two columns of pads joined in a mixed order over two layers, pads of a net poured on the front
and an inner layer between them. The plan is the route step's own, its knobs in the environment as the step reads them.

1. The first pass settles every route of these boards (the control: what comes after is the later passes' doing).
2. After the later passes every net is still planned, and every supply pad asked for has its via.
3. No round of a later pass has twice as many routes on shared ground as the round its vias came in (2, then 45, 146, 190
   where it came undone), and its last round has fewer: the routes give way to the vias, and to little more.
4. A pass cut short at a round worse than one before it hands on the better round: as many routes on shared ground as the
   best round left, and none is lost on the way (every net has a route)."""
import contextlib
import io
import os
import random
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import env_knobs  # noqa: E402
import plan_together as pt  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
KNOBS = ('KICAD_PLAN_TOGETHER', 'KICAD_PLAN_TAPS', 'KICAD_PLAN_TAPS_CUT', 'KICAD_PLAN_TAPS_PADS', 'KICAD_PLAN_ONLY', 'KICAD_PLAN_ROUNDS',
         'KICAD_PLAN_MAX_PADS')
BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write(path, seed, n, supply, w, h):
    """`n` nets, each a pad left and a pad right, the right column in the order `seed` draws; `supply` pads of G between"""
    r = random.Random(seed)
    order = list(range(n))
    r.shuffle(order)
    pads = [(f'A{i}', 2.0, 2 + 0.5 * i, f'N{i}', 0.3) for i in range(n)] + [(f'B{i}', w - 2.0, 2 + 0.5 * i, f'N{order[i]}', 0.3) for i in range(n)]
    pads += [(f'P{k}', round(r.uniform(5, w - 5), 1), round(r.uniform(2, h - 2), 1), 'G', 0.4) for k in range(supply)]
    nid = {f'N{i}': i + 1 for i in range(n)} | {'G': n + 1}
    ring = ' '.join(f'(xy {x} {y})' for x, y in ((0.5, 0.5), (w - 0.5, 0.5), (w - 0.5, h - 0.5), (0.5, h - 0.5)))
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) '
                '(6 "In2.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n  (net 0 "")\n'
                + ''.join(f'  (net {i} "{m}")\n' for m, i in nid.items())
                + ''.join(f'  (footprint "P" (layer "F.Cu") (at {x} {y:.2f})\n    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
                          f'    (pad "1" smd rect (at 0 0) (size 0.4 {sy}) (layers "F.Cu") (net {nid[net]} "{net}")))\n' for ref, x, y, net, sy in pads)
                + ''.join(f'  (zone (net {n + 1}) (net_name "G") (layer "{L}") (hatch edge 0.5) (connect_pads yes (clearance 0.15)) (min_thickness 0.2)\n'
                          f'    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts {ring})))\n' for L in ('F.Cu', 'In1.Cu'))
                + f'  (gr_rect (start 0 0) (end {w} {h}) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts")))\n')


def plan(path, n, **knobs):
    """the route step's plan of the board: (its report, routes on shared ground after each round by pass, how many stand
    on shared ground, and how many have a route, as the passes left them)"""
    said, got, old = [], {}, {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ.update({'KICAD_PLAN_TOGETHER': '1', 'KICAD_PLAN_TAPS': '1', **{k: str(v) for k, v in knobs.items()}})
    env_knobs.refresh()
    real = pt.plan_routes

    def seen(*a, **k):
        cut, k['log'], k['dbg'] = k.get('cut'), said.append, got
        if cut is not None:
            k['cut'] = lambda *b: (said.append('pass'), cut(*b))[1]
        out = real(*a, **k)
        got['rep'] = out[1]
        return out
    pt.plan_routes = seen
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            cfg = GridRouteConfig(layers=list(LAYERS), clearance=0.15, track_width=0.15, via_size=0.5, via_drill=0.3, grid_step=0.1,
                                  layer_costs=[1.0, -1.0, -1.0, 1.0])
            ids = {m.name: i for i, m in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(f'N{i}', ids[f'N{i}']) for i in range(n)], tap_ids=[ids['G']])
    finally:
        pt.plan_routes = real
        for k in KNOBS:
            os.environ.pop(k, None)
        os.environ.update({k: v for k, v in old.items() if v is not None})
        env_knobs.refresh()
    if 'rep' not in got:
        raise SystemExit('BROKEN TEST: no plan was made')
    rounds = [[]]
    for line in said:
        m = re.search(r'plan round .* (\d+) route\(s\) on shared', line)
        if line == 'pass':
            rounds.append([])
        elif m:
            rounds[-1].append(int(m[1]))
    return got['rep'], rounds, sum(1 for s in got['nets'] if s['shared']), sum(1 for s in got['nets'] if s['path'])


def main():
    with tempfile.TemporaryDirectory() as td:
        for n, supply, w, h, seed in ((24, 12, 22, 14, 5), (24, 12, 22, 14, 6), (28, 14, 22, 16, 2), (28, 14, 22, 16, 7), (28, 14, 22, 16, 9)):
            path = os.path.join(td, f'{n}_{seed}.kicad_pcb')
            write(path, seed, n, supply, w, h)
            rep, rounds, _on, _have = plan(path, n, KICAD_PLAN_TAPS_CUT=3)
            tag = f'{n} nets, order {seed}'
            check(f'1. {tag}: the first pass settles every route', rounds[0][-1] == 0, f'on shared ground by round {rounds[0]}')
            check(f'2. {tag}: every net is planned after the later passes, every supply pad asked for has its via',
                  rep['planned'] == n and rep['taps']['kept'] == rep['taps']['asked'] > 0,
                  f"{rep['planned']} of {n} net(s), {rep['taps']['kept']} of {rep['taps']['asked']} via(s)")
            check(f'3. {tag}: no round of a later pass has twice the routes on shared ground of the round its vias came in, '
                  'and its last has fewer',
                  len(rounds) > 1 and all(max(r) < 2 * max(r[0], 1) and (r[-1] < r[0] or not r[0]) for r in rounds[1:] if r),
                  f'on shared ground by round {rounds[1:]}')
        # (the first pass alone, stopped at the first round that is worse than one before it)
        path = os.path.join(td, 'short.kicad_pcb')
        write(path, 2, 28, 14, 22, 16)
        _rep, rounds, _on, _have = plan(path, 28)
        k = next((i for i in range(1, len(rounds[0])) if rounds[0][i] > min(rounds[0][:i])), None)
        if k is None:
            raise SystemExit(f'BROKEN TEST: no round of the board is worse than one before it: {rounds[0]}')
        _rep, rounds, on, have = plan(path, 28, KICAD_PLAN_ROUNDS=k + 1)
        check('4. a pass cut short hands on its best round, not its last', on == min(rounds[0]) < rounds[0][-1],
              f'{on} on shared ground; by round {rounds[0]}')
        check('4. ...with a route for every net', have >= 28, f'{have} route(s)')
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
