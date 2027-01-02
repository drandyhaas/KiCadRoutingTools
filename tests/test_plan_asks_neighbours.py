#!/usr/bin/env python3
"""The routes a plan takes up before it places the last ones are those of asking everybody anew (py_router/plan_together.py, `place`).

  python3 tests/test_plan_asks_neighbours.py

Routes that still share ground after the rounds are taken up one at a time, the one with the most others on its ground first. What a route
shares changes only beside the one just taken up, so only the routes there are asked anew.

1. On crowded random boards the plan is, way by way, the one of a plan that asks every route anew after each that is taken up;
2. ...the boards are of that kind: routes were taken up and placed on them;
3. ...and fewer questions were asked.

Needs the crate's plan_search; exits 77 without it.
"""
import contextlib
import io
import os
import random
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), os.path.join(ROOT, 'tests')]
BAD, N = [], [0]
NEAR = ("(up is None or beside(s['box'], gone))", "any(beside(s['box'], b) for b in news)")


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def counted(plan):
    """what PLAN gives, and how often it asked where a route stands on another's ground"""
    import grid_router
    n, real = [0], grid_router.on_others

    def on_others(*a):
        n[0] += 1
        return real(*a)
    grid_router.on_others = on_others
    try:
        return plan(), n[0]
    finally:
        grid_router.on_others = real


def board(names, pads, size):
    """(the board with these pads, its nets' ids)"""
    from kicad_parser import parse_kicad_pcb
    from test_narrow_places import text
    with tempfile.TemporaryDirectory(prefix='t_neighbours_') as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text(names, pads, size=size))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
    return pcb, {n.name: i for i, n in pcb.nets.items()}


def main():
    import plan_together as near
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridRouteConfig
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.25, via_size=0.6, via_drill=0.3, grid_step=0.1)
    with open(near.__file__, encoding='utf-8') as f:
        text = f.read()
    assert all(text.count(a) == 1 for a in NEAR), 'the two questions which routes stand beside another are not there, once each'
    for a in NEAR:
        text = text.replace(a, 'True')
    everybody = types.ModuleType('plan_that_asks_everybody')
    everybody.__file__ = near.__file__
    exec(compile(text, near.__file__, 'exec'), everybody.__dict__)
    asked, plans, placed = [0, 0], [], []
    for seed in range(4):
        rnd, names, pads, taken = random.Random(seed), [f'N{i}' for i in range(32)], [], []
        for n in names:
            for e in 'AB':
                while True:
                    x, y = rnd.randint(3, 27) + 0.05, rnd.randint(3, 21) + 0.05
                    if all(abs(x - a) >= 2 or abs(y - b) >= 2 for a, b in taken):
                        break
                taken.append((x, y))
                pads.append((n + e, n, x, y, 0.8, 0.8, 0))
        pcb, ids = board(names, pads, (30, 24))
        want = [ids[n] for n in names]
        with contextlib.redirect_stdout(io.StringIO()):
            got, n = zip(*(counted(lambda m=m: m.plan_routes(pcb, cfg, want, build_base_obstacle_map(pcb, cfg, want), rounds=6)) for m in (near, everybody)))
        asked = [a + b for a, b in zip(asked, n)]
        plans.append(got[0][0] == got[1][0] and bool(got[0][0]))
        placed.append(got[0][1].get('placed', (0, 0)))
    check('1. the plan is the one of asking every route anew, on four crowded boards', all(plans), plans)
    check('2. ...on which routes were taken up and placed', sum(p[0] for p in placed) > 20 and all(p[1] for p in placed), f'(waited, placings) {placed}')
    check('3. ...with fewer questions', asked[0] < asked[1], f'{asked[0]} for {asked[1]}')


if __name__ == '__main__':
    try:
        import grid_router
        grid_router.plan_search
    except (ImportError, AttributeError):
        print('SKIP: the crate has no plan_search')
        sys.exit(77)
    main()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    sys.exit(1 if BAD else 0)
