#!/usr/bin/env python3
"""The ground that the routes planned together take from one another is found by the compiled router (rust_router/src/plan_ground.rs), for plan_together's `taken`,
`shared` and `foes_of`.

1. ground_round: the cells within reach of a route of some legs and vias are those within the reach of each of its cells, each once and rising, and none beyond the
   board -- though a leg is drawn by the rim that each step adds, and only where it begins or jumps by the whole reach.
2. on_others: of four routes laid at random, each stands on another's ground where the sets of their cells say so: its cells, and its vias by another's via or among
   another's tracks, those of both sizes, the ground of its own net's other routes left out.
3. meets: whether one of some cells is among others.

    python3 tests/test_plan_ground.py
"""
import os
import random
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import rust_alloc                                                # noqa: E402,F401
from grid_router import CellTable, ground_round, meets, on_others  # noqa: E402
from plan_together import _reach                                 # noqa: E402

FAILS = []
W, H, LAYERS = 90, 70, 3
N = W * H
STEPS = (1, -1, W, -W, W + 1, W - 1, 1 - W, -W - 1)


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)[:400]}")
    if not ok:
        FAILS.append(what)


def ring(r):
    """the cells within R mm of a place, as plan_together has them"""
    return np.asarray([dj * W + di for di, dj in sorted(_reach(r, 0.1, True))], dtype=np.int64)


def rims(off):
    have = set(off.tolist())
    return off.astype(np.int32), [np.asarray([o for o in off.tolist() if o + d not in have], dtype=np.int32) for d in STEPS]


def leg(r):
    """a way over a layer, mostly straight on; now and then it jumps"""
    way, d = [r.randrange(LAYERS) * N + r.choice((r.randrange(N), r.randrange(W), N - 1 - r.randrange(W)))], r.choice(STEPS)
    for _ in range(r.randrange(0, 60)):
        d = r.choice(STEPS) if r.random() < .2 else d
        way.append(way[-1] + (d if r.random() < .97 else r.randrange(-3 * W, 3 * W)))
    return [u for u in way if 0 <= u < LAYERS * N]


def within(cells, reach, below):
    return {u + o for u in cells for o in reach.tolist() if 0 <= u + o < below}


def main():
    r, other, many = random.Random(5), [], 0
    for _ in range(300):
        off, off_v, legs, sites = ring(r.choice((.25, .55, .8))), ring(r.choice((.4, .7))), [leg(r) for _k in range(r.randrange(4))], [r.randrange(N) for _k in range(r.randrange(4))]
        more = [r.randrange(LAYERS * N) for _k in range(r.choice((0, 0, 9)))]
        got = ground_round([np.array(c, dtype=np.int32) for c in legs], *rims(off), STEPS, [(np.array(sites, dtype=np.int32), off_v)], [np.array(more, dtype=np.int64)], LAYERS * N)
        want = sorted(set().union(more, within(sites, off_v, LAYERS * N), *(within(c, off, LAYERS * N) for c in legs)))
        many += len(want)
        if got.tolist() != want or got.dtype != np.int32:
            other.append((len(got), len(want)))
    check(f'1. 300 routes, {many} cells within their reach', not other and many > 100000, other[:3])

    other, hits = [], [0, 0]
    for _ in range(200):
        track, via_, among = (ring(x) for x in (.35, .6, .5))
        routes = []
        for k in range(4):
            cells = sorted({u for _l in range(3) for u in leg(r)})
            vias = r.sample(sorted({u % N for u in cells}), min(3, len({u % N for u in cells})))
            small = {v for v in vias if r.random() < .4}
            routes.append(dict(cells=cells, vias=vias, small=small, net=k % 3, on=[within(cells, track, LAYERS * N), within(vias, via_, N), within([u % N for u in cells], among, N),
                                                                                  within(vias, among, N), within([u % N for u in cells], track, N)]))
        tables = [CellTable(LAYERS if k == 0 else 1, H, W) for k in range(5)]
        for s in routes:
            for table, on in zip(tables, s['on']):
                table.add(np.array(sorted(on), dtype=np.int32), 1)
        for s in routes:
            kin = [o for o in routes if o is not s and o['net'] == s['net']]
            foes = [o for o in routes if o['net'] != s['net']]
            got = on_others(tables[0], tuple(tables[1:]), np.array(s['cells'], dtype=np.int64), s['vias'], [v in s['small'] for v in s['vias']],
                            tuple(np.array(sorted(s['on'][k]), dtype=np.int32) for k in (2, 4)), [[np.array(sorted(on), dtype=np.int32) for on in o['on']] for o in kin])
            want = ([u for u in s['cells'] if any(u in o['on'][0] for o in foes)],
                    [v for v in s['vias'] for k in (3 if v in s['small'] else 1,) if any(v in o['on'][k] or v in o['on'][k + 1] for o in foes)])
            hits = [a + len(b) for a, b in zip(hits, want)]
            if got != want:
                other.append((got, want))
    check(f"2. 800 routes, {hits[0]} of their cells and {hits[1]} of their vias on another's ground", not other and hits[0] > 1000 and hits[1] > 200, (len(other), other[:1]))

    its = np.array(sorted(r.sample(range(1000), 200)), dtype=np.int32)
    other = [c for c in ([r.randrange(1000) for _k in range(r.randrange(4))] for _ in range(500)) if meets(c, its) != bool(set(c) & set(its.tolist()))]
    check('3. whether one of some cells is among others', not other, other[:3])
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
