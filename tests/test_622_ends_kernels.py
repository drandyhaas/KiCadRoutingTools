#!/usr/bin/env python3
"""One lane's prices settled along the straight runs of a lattice (one_search.Side._relax, rust_router/src/ends_kernels.rs).

  python3 tests/test_622_ends_kernels.py

The search takes the cheapest way and, of ways that cost the same, the first: a price that differs in its last bit is another way and another board.

1. what is settled is what plain numpy makes of it, byte for byte: open ground, walls, prices that tie and prices a hair apart, a surcharge by the way a point is entered, some rows of many,
   steps of its own;
2. WHAT A ROW COSTS AT THE LEAST, asked before the row itself (one_search.Rows.low): never more than what it costs, and with nobody on it that;
3. what standing on a point costs (SideCounts' counts: stood_on), and what a lane owes by how long its way is, for every two places at once (one_matched.Drawn.low: owed_by_length): numpy's bytes too;
4. arrays that do not fit are refused, never read past.
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import compiled  # noqa: E402
import one_search as OS  # noqa: E402

BAD, N = [], [0, 0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        N[1] += 1
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f': {got}'))


def plain(d, T, at, E, go):
    """the prices `d` settled by numpy, a table at a time: the sums in the order the compiled loop makes them in"""
    go, t = go[:, at], T[at]
    up, dn, rt, lf = (np.zeros_like(t) for _ in range(4))
    e = [t] * 4 if E is None else [t + E[0][k].reshape(-1, *t.shape[1:])[at] for k in range(4)]
    up[:, 1:] = np.cumsum(go[0][:, :-1] + e[0][:, 1:], axis=1)
    dn[:, :-1] = np.cumsum((go[1][:, 1:] + e[1][:, :-1])[:, ::-1], axis=1)[:, ::-1]
    rt[:, :, 1:] = np.cumsum(go[2][:, :, :-1] + e[2][:, :, 1:], axis=2)
    lf[:, :, :-1] = np.cumsum((go[3][:, :, 1:] + e[3][:, :, :-1])[:, :, ::-1], axis=2)[:, :, ::-1]
    mn, out = np.minimum.accumulate, d.copy()
    for r in range(len(d)):
        d, up_, dn_, rt_, lf_ = (v[r] for v in (out, up, dn, rt, lf))
        while True:
            o = d
            d = np.minimum(d, mn(d - up_, axis=0) + up_)
            d = np.minimum(d, mn((d - dn_)[::-1], axis=0)[::-1] + dn_)
            d = np.minimum(d, mn(d - rt_, axis=1) + rt_)
            d = np.minimum(d, mn((d - lf_)[:, ::-1], axis=1)[:, ::-1] + lf_)
            if not ((o - d) > 1e-6).any():
                break
        out[r] = d
    return out


def same(a, b):
    return a.shape == b.shape and np.ascontiguousarray(a).tobytes() == np.ascontiguousarray(b).tobytes()


def prices(rng, kind):
    """a maker of prices: whole numbers, on which many ways tie; any; or all but a hair from one another, where a way is cheaper by a ten thousandth"""
    return [lambda *n: rng.integers(1, 5, n).astype(float), lambda *n: rng.random(n) * 3 + 0.1, lambda *n: 1.0 + rng.random(n) * 1e-4][kind]


def side(rng, ni, nj, rows, price):
    """a one_search.Side of a random lattice as far as _relax and ways read it"""
    s = object.__new__(OS.Side)
    s.ni, s.nj, s.n, s.nl, s._bare = ni, nj, ni * nj, rows, None
    s.go = price(4, rows, ni, nj)
    s.go[rng.random(s.go.shape) < 0.08] = OS.SHUT
    return s


def lanes():
    """1."""
    bad, n, walls = [], 0, 0
    for seed in range(400):
        rng = np.random.default_rng(seed)
        ni, nj, rows = int(rng.integers(1, 40)), int(rng.integers(1, 60)), int(rng.integers(1, 5))
        # (all rows are asked only where the steps have no more rows than the prices)
        price = prices(rng, seed // 3 % 3)
        s = side(rng, ni, nj, rows + (int(rng.integers(0, 3)) if seed % 3 else 0), price)
        T = np.where(rng.random((rows, ni, nj)) < rng.choice([0.0, 0.1, 0.4]), price(rows, ni, nj) * rng.choice([1.0, 50.0]), 0.0)
        at = [slice(None), slice(0, 1), sorted(rng.choice(rows, int(rng.integers(1, rows + 1)), replace=False).tolist())][seed % 3]
        d0 = np.full((len(range(rows)[at]) if isinstance(at, slice) else len(at), ni, nj), OS.SHUT)
        for _ in range(int(rng.integers(0, 6))):
            d0[int(rng.integers(len(d0))), int(rng.integers(ni)), int(rng.integers(nj))] = float(rng.integers(0, 20))
        # (the surcharge as Search.maps makes it: a view into a table of more rows than are asked, its four ways not one piece of memory)
        table = np.where(rng.random((4, (rows + 2) * ni * nj)) < 0.2, rng.random((4, (rows + 2) * ni * nj)) * 5, 0.0)
        E = None if seed % 4 == 0 else (table[:, :rows * ni * nj].reshape(4, rows, ni * nj), None)
        go = None if seed % 5 else np.asfortranarray(s.go[::-1])
        a, b = s._relax(d0.copy(), T, at, E, go), plain(d0, T, at, E, s.go if go is None else go)
        n += 1
        walls += bool((a >= OS.NONE).any() and (a < OS.NONE).any())
        if not same(a, b):
            bad.append(seed)
    check(f'1. one lane: the same bits on all {n} lattices ({walls} with a point nothing leads to)', not bad and walls > 40, bad[:5])


def at_least():
    """2."""
    over, near, n = [], 0, 0
    for seed in range(200):
        rng = np.random.default_rng(2000 + seed)
        ni, nj, rows = int(rng.integers(3, 30)), int(rng.integers(3, 40)), int(rng.integers(4, 8))
        price = prices(rng, seed % 3)
        s = side(rng, ni, nj, rows, price)
        T = np.where(rng.random((rows, ni, nj)) < rng.choice([0.0, 0.1, 0.4]), price(rows, ni, nj) * 3, 0.0)
        # (one row with nobody on it, whose steps are the cheapest there are)
        T[1], s.go[:, 1] = 0.0, s.go[:, 1:].min(1)
        V = np.where(rng.random(ni * nj) < 0.3, OS.SHUT, price(ni * nj))
        start = [(int(rng.integers(ni)) * nj + int(rng.integers(nj)), 0.0, [], [])]
        D, far = s.ways(start, T.reshape(rows, -1), V, None, range(rows))
        low = D.low()
        n += far == set(range(1, rows))
        over += [(seed, r) for r in range(1, rows) if (low > D[r]).any()]
        near += bool((np.abs(low - D[1]) < 2e-5).all())
    check(f'2. no row costs less than what was said of it, on {n} lattices', not over and n == 200, (over[:5], n))
    check('2. ...and one that is as cheap as a row can be costs that', near == 200, near)


def owed():
    """3."""
    rng, bad = np.random.default_rng(3), []
    for seed in range(1000):
        n = int(rng.integers(1, 9))
        at, by = np.cumsum(rng.uniform(0.01, 9, n)), np.concatenate([[0.0], np.cumsum(rng.uniform(0, 3, n - 1))])
        a, b, slope, price, most = rng.uniform(0, 12, int(rng.integers(1, 7))), rng.uniform(0, 12, int(rng.integers(1, 30))), *rng.uniform(0, 5, 2).tolist(), float(rng.uniform(0, 30))
        run, unit, fast, tracks, more, ab = rng.uniform(0, 3, (len(a), len(b))), float(rng.uniform(0.01, 0.2)), float(rng.uniform(1, 1.3)), float(rng.integers(1, 3)), rng.uniform(0, 2, 3).tolist(), rng.uniform(1, 2, 2).tolist()
        if seed % 5 == 0:           # (round numbers: lengths that are one of `at`, ways as long as one another)
            at, by, a, b, run, unit, fast, more, ab = np.arange(float(n)), np.round(by), np.round(a), np.round(b), np.round(run), 1.0, 1.0, [0.0] * 3, [1.0, 1.0]
        mid = run / unit * fast
        x = mid + more[0] + more[1] + more[2] + (ab[0] * a[:, None] + ab[1] * b[None])
        want = np.interp(x, at, by) + np.maximum(x - at[-1], 0.0) * slope + price * np.maximum(most - (x + mid / tracks), 0.0)
        bad += [] if same(want, compiled.owed_by_length(run, unit, fast, tuple(more), a, b, tuple(ab), tracks, at, by, slope, price, most)) else [seed]
        many, p = rng.integers(0, 3, 50).astype(np.int32), rng.uniform(0, 9, 50)
        bad += [] if same(np.where(many > 0, p, 0.0) * unit, compiled.stood_on(many, p, unit)) else [-seed]
    check('3. what a length owes and what standing on a point costs are numpy\'s, to the last digit', not bad, bad[:5])


def refused():
    """4."""
    ni, nj, rows = 6, 7, 2
    t, go, d = np.zeros((rows, ni, nj)), [np.ones((rows, ni, nj)) for _ in range(4)], np.zeros((1, ni, nj))
    none, way, leg = np.zeros((ni, nj), bool), [np.ones((rows, ni, nj))] * 4, (np.zeros(ni * nj), None, np.zeros(ni * nj))
    off = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    found, one = np.zeros((4, ni * nj)), (np.zeros((rows, ni * nj)), None, leg[0], [leg[0], leg[0]], [(0, 0.0)], False, 0.0, [0], None)
    walk = lambda off=off, unfit=none, into=way, edge=(0, 1): compiled.PairWalk(ni, nj, off, [True] * 4, [True] * 4, [unfit] * 4, [0.0] * 4, 1, into, list(edge), OS.SHUT)     # noqa: E731
    asks = {
        'a row that is none': lambda: compiled.settle_rows(d.copy(), t, go, [rows]),
        'more rows asked than prices': lambda: compiled.settle_rows(d.copy(), t, go, [0, 1]),
        'three ways': lambda: compiled.settle_rows(d.copy(), t, go[:3], [0]),
        'a surcharge too small': lambda: compiled.settle_rows(d.copy(), t, go, [0], [np.zeros((rows, ni, nj - 1))] * 4),
        'prices not in one piece': lambda: compiled.settle_rows(np.zeros((1, ni, 2 * nj))[:, :, ::2], t, go, [0]),
        'a bare row by three ways': lambda: compiled.BareRow(np.ones((3, ni, nj))),
        'a bare row of other prices': lambda: compiled.BareRow(np.ones((4, ni, nj))).settle(np.zeros((ni, nj + 1))),
        'two legs, three offsets': lambda: walk(off=off[:3]),
        'two legs, a table too small': lambda: walk(unfit=none[:, 1:]),
        'two legs, an edge point that is none': lambda: walk(edge=(0, ni * nj)),
        'two legs on a row that is none': lambda: walk().settle(rows, [1], leg, leg),
        'two legs, a leg too short': lambda: walk().settle(0, [1], leg, (leg[0][1:], None, leg[2])),
        'two legs to a place that is none': lambda: walk().place(0, 1, 0, ni * nj, found, [one, one], np.stack(go), 0.0, 9.0, 0.0, 99),
        'two legs to a place, tables of another lattice': lambda: walk().place(0, 1, 0, 0, found[:, 1:], [one, one], np.stack(go), 0.0, 9.0, 0.0, 99),
        'two legs to a place, one that begins nowhere': lambda: walk().place(0, 1, 0, 0, found, [one, (*one[:4], [(ni * nj, 0.0)], *one[5:])], np.stack(go), 0.0, 9.0, 0.0, 99),
    }
    let = []
    for what, ask in asks.items():
        try:
            ask()
            let.append(what)
        except ValueError:
            pass
    check(f'4. arrays that do not fit: all {len(asks)} refused', not let, let)


def main():
    lanes()
    at_least()
    owed()
    refused()
    print(f'\n{N[0] - N[1]}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
