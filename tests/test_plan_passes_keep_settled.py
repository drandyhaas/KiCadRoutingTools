#!/usr/bin/env python3
"""The plan settles its routes, and its later passes keep what was settled (py_router/plan_together.py: negotiate, place).

  python3 tests/test_plan_passes_keep_settled.py

The plan's routes are negotiated: the price of standing on another route grows a round at a time until few stand on one
another's ground, and those are placed one at a time, each lifting whom it stands on. Then, a pass at a time, the supply
pads the routes cut off are given vias and the routes give way to them. Each such pass must move few of the routes that
stand: found again at a first round's price, one route asked for one via leaned on its neighbours and those on theirs, and
the settled plan came undone.

Each board is drawn here: two columns of pads joined in a mixed order over two layers, pads of a net poured on the front
and an inner layer between them. The plan is the route step's own, its knobs in the environment as the step reads them.

1. After the rounds of the first pass some routes wait (the control: the rounds alone do not settle these boards), and none
   is left when they have been placed.
2. After the later passes every net is planned, and every supply pad asked for has its via.
3. No later pass takes as many placings as there are routes, and none leaves one.
4. A first pass cut short at a round worse than one before it still ends with a route for every net, none on another's
   ground."""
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
    """the route step's plan of the board: (its report, routes on shared ground after each round of the first pass, (how many
    waited, how many placings, how many left) by pass, how many stand on shared ground, and how many have a route, as the
    passes left them)"""
    said, got, old = [], {}, {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ.update({'KICAD_PLAN_TOGETHER': '1', 'KICAD_PLAN_TAPS': '1', **{k: str(v) for k, v in knobs.items()}})
    env_knobs.refresh()
    real = pt.plan_routes

    def seen(*a, **k):
        k['log'], k['dbg'] = said.append, got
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
    find = lambda what: [tuple(map(int, m.groups())) for m in (re.search(what, ln) for ln in said) if m]     # noqa: E731
    return (got['rep'], [n for n, in find(r'plan round .* (\d+) route\(s\) on shared')],
            find(r'plan placed: (\d+) waited, (\d+) placings, (\d+) left'),
            sum(1 for s in got['nets'] if s['shared']), sum(1 for s in got['nets'] if s['path']))


def main():
    with tempfile.TemporaryDirectory() as td:
        for n, supply, w, h, seed in ((24, 12, 22, 14, 5), (24, 12, 22, 14, 6), (28, 14, 22, 16, 2), (28, 14, 22, 16, 7), (28, 14, 22, 16, 9)):
            path = os.path.join(td, f'{n}_{seed}.kicad_pcb')
            write(path, seed, n, supply, w, h)
            rep, rounds, placed, _on, _have = plan(path, n, KICAD_PLAN_TAPS_CUT=3)
            tag = f'{n} nets, order {seed}'
            check(f'1. {tag}: routes wait after the rounds of the first pass, and none is left when they have been placed',
                  placed[0][0] > 0 == placed[0][2], f'on shared ground by round {rounds}; (waited, placings, left) {placed[0]}')
            check(f'2. {tag}: every net is planned after the later passes, every supply pad asked for has its via',
                  rep['planned'] == n and rep['taps']['kept'] == rep['taps']['asked'] > 0,
                  f"{rep['planned']} of {n} net(s), {rep['taps']['kept']} of {rep['taps']['asked']} via(s)")
            check(f'3. {tag}: no later pass takes as many placings as there are routes, none leaves one',
                  len(placed) > 1 and all(m < n + rep['taps']['kept'] and not left for _w, m, left in placed[1:]),
                  f"(waited, placings, left) {placed[1:]}, {n} nets and {rep['taps']['kept']} supply pads")
        # (the first pass stopped at the first round that is worse than one before it)
        path = os.path.join(td, 'short.kicad_pcb')
        write(path, 2, 28, 14, 22, 16)
        _rep, rounds, _placed, _on, _have = plan(path, 28)
        k = next((i for i in range(1, len(rounds)) if rounds[i] > min(rounds[:i])), None)
        if k is None:
            raise SystemExit(f'BROKEN TEST: no round of the board is worse than one before it: {rounds}')
        _rep, rounds, placed, on, have = plan(path, 28, KICAD_PLAN_ROUNDS=k + 1)
        check('4. a first pass cut short: a route for every net, none on another\'s ground', on == 0 and have >= 28,
              f'{have} route(s), {on} on shared ground; by round {rounds}, then {placed}')
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
