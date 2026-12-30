#!/usr/bin/env python3
"""The ways over poured copper (grid_router.CopperWays, for ground_ties) are as short as those of a search made for any graph.

On random copper of three nets on three layers, with links between cells and sites for ties at a price:
  1. the shortest way between two groups of cells is as long as SciPy's, with the sites open to it and without;
  2. a site that is shut, and one whose tie stands, count so from then on;
  3. the cells no farther than a limit, and how far each is;
  4. what one search leaves behind, the next does not see: the answers are those of a table made anew;
  5. no way where there is none, where the way is as long as the limit, and from or to nowhere.

    python3 tests/test_copper_ways.py
"""
import math
import os
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import rust_alloc  # noqa: E402,F401
from grid_router import CopperWays  # noqa: E402

fails = []
CELL, HALF = 0.2, 1.5


def ok(what, good, more=''):
    print(('PASS: ' if good else 'FAIL: ') + what + (f'  {more}' if more != '' and not good else ''))
    if not good:
        fails.append(what)


def graph(at, links, sites, price, bare):
    """the same as SciPy takes it: the cells, then the sites; PRICE [(mm from a cell to the site, whether its tie stands)]"""
    nl, nx, ny = at.shape
    ways = {}

    def join(a, b, mm):
        for k in ((a, b), (b, a)):
            ways[k] = min(mm, ways.get(k, math.inf))
    n = lambda l, i, j: (l * nx + i) * ny + j                             # noqa: E731
    for l, i, j in np.argwhere(at > 0).tolist():
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            if i + di < nx and 0 <= j + dj < ny and at[l, i, j] == at[l, i + di, j + dj]:
                join(n(l, i, j), n(l, i + di, j + dj), CELL * math.hypot(di, dj))
    for a, b, mm in links:
        join(a, b, mm)
    for k, (its, (mm, laid)) in enumerate(zip(sites, price)):
        for q in its if laid or not bare else ():
            join(q, at.size + k, mm)
    ends = np.array([k for k, mm in ways.items() if mm < math.inf], np.int64).reshape(-1, 2)
    size = at.size + len(sites)
    return coo_matrix(([mm for mm in ways.values() if mm < math.inf], ends.T), shape=(size, size)).tocsr()


def main():
    rng = np.random.default_rng(5)
    near = lambda a, b: abs(a - b) < 1e-9                                 # noqa: E731
    bad, met, through, far_bad, anew_bad, asked = 0, 0, 0, 0, 0, 0
    for _ in range(60):
        shape = 3, int(rng.integers(6, 24)), int(rng.integers(6, 24))
        at = (rng.integers(1, 4, shape) * (rng.random(shape) < 0.75)).astype(np.int32)
        at[:, 2:4, :] = 1                                                 # (copper that goes on, beside the crumbs)
        on = np.flatnonzero(at)
        links = [(int(a), int(b), float(mm)) for a, b, mm in zip(rng.choice(on, 12), rng.choice(on, 12), rng.uniform(0.3, 2, 12)) if a != b]
        sites = [sorted(set(rng.choice(on, 3).tolist())) for _k in range(8)]
        ways, price = CopperWays(list(at), CELL, links, sites, HALF), [(HALF, False)] * len(sites)
        for k in range(6):
            if k in (2, 4):                                               # (one site is shut, another gets its tie)
                s = int(rng.integers(len(sites)))
                price[s] = (math.inf, False) if k == 2 else (0.1, True)
                ways.price(s, *price[s])
            fresh = CopperWays(list(at), CELL, links, sites, HALF)
            for s, p in enumerate(price):
                fresh.price(s, *p)
            frm, to = (sorted(set(rng.choice(on, int(rng.integers(1, 4))).tolist())) for _e in range(2))
            limit = float(rng.uniform(1, 9))
            for bare in (True, False):
                d = dijkstra(graph(at, links, sites, price, bare), directed=True, indices=frm, min_only=True)
                want, got = min(d[q] for q in to), ways.way(frm, to, limit, bare)
                asked += 1
                bad += (got is None) != (want >= limit) or got is not None and not near(got[0], want)
                anew_bad += got != fresh.way(frm, to, limit, bare)
                met += got is not None
                if got:
                    through += len(got[1])
                    # (what it names it went through: with those alone at their price the way is as long)
                    alone = [(mm, laid) if s in got[1] else (math.inf, False) for s, (mm, laid) in enumerate(price)]
                    bad += not near(min(dijkstra(graph(at, links, sites, alone, False), directed=True, indices=frm, min_only=True)[q] for q in to), want)
            cells, mm = ways.reach(frm, limit)
            d = dijkstra(graph(at, links, sites, price, True), directed=True, indices=frm, min_only=True)[:at.size]
            far_bad += not (np.array_equal(cells, np.flatnonzero(d <= limit + 1e-9)) and np.allclose(mm, d[cells], atol=1e-9))
    ok(f'1. {asked} ways asked for, {met} of them found, through {through} sites: as long as by a search made for any graph', not bad and met > 100 and through > 20, (bad, met, through))
    ok('2. - 4. as the sites stand by then, and not by what an earlier search left', not anew_bad, anew_bad)
    ok('3. the cells within a limit and how far each is', not far_bad, far_bad)
    at = np.zeros((1, 3, 9), np.int32)
    at[0, 1] = [1, 1, 1, 1, 0, 1, 1, 2, 2]
    ways = CopperWays(list(at), CELL, [], [], HALF)
    row = lambda j: 9 + j                                                 # noqa: E731
    got = [ways.way([row(0)], [row(3)], 0.7, True), ways.way([row(0)], [row(3)], 0.6, True), ways.way([row(0)], [row(5)], 9.0, True), ways.way([row(6)], [row(7)], 9.0, True),
           ways.way([], [row(1)], 9.0, True), ways.way([row(1)], [], 9.0, True)]
    ok('5. along a row of cells; none as long as the limit, over a gap, into another net, from or to nowhere', got[0] and near(got[0][0], 0.6) and got[1:] == [None] * 5, got)
    print('\n' + ('ALL PASS' if not fails else f'{len(fails)} FAILED: {fails}'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
