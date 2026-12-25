#!/usr/bin/env python3
"""The compiled loops of the search for the ends answer as numpy does, to the last bit.

  python3 tests/test_622_ends_kernels.py

One lane's prices are settled along the straight runs of a lattice (one_search.Side._relax), and those of a pair's two legs side by side
(one_pairs.Walk.walked). Each has its loop in the crate (rust_router/src/ends_kernels.rs) and its numpy, which a router built before it falls back
on. The search takes the cheapest way and, of ways that cost the same, the first: a price that differs in its last bit is another way and another
board. So every answer is held against numpy's byte for byte:

1. one lane: open ground, walls, prices that tie and prices a hair apart, a surcharge by the way a point is entered, some rows of many, steps of its own;
2. two legs: one row and several, offsets that are none, straight ways and turns in every direction;
3. a router without the loops: numpy, and the run says so;
4. arrays that do not fit are refused, never read past.
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import ends_kernels as EK  # noqa: E402
import one_pairs as OP  # noqa: E402
import one_search as OS  # noqa: E402

BAD, N = [], [0, 0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        N[1] += 1
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f': {got}'))


def both(ask):
    """[what `ask` answers compiled, what by numpy], each on arrays of its own"""
    kept, out = (EK.settle_rows, EK.walk_pairs), []
    for fns in (kept, (None, None)):
        EK.settle_rows, EK.walk_pairs = fns
        try:
            out.append(ask())
        finally:
            EK.settle_rows, EK.walk_pairs = kept
    return out


def same(a, b):
    return a.shape == b.shape and np.ascontiguousarray(a).tobytes() == np.ascontiguousarray(b).tobytes()


def prices(rng, kind):
    """a maker of prices: whole numbers, on which many ways tie; any; or all but a hair from one another, where a way is cheaper by a ten thousandth"""
    return [lambda *n: rng.integers(1, 5, n).astype(float), lambda *n: rng.random(n) * 3 + 0.1, lambda *n: 1.0 + rng.random(n) * 1e-4][kind]


def side(rng, ni, nj, rows, price):
    """a one_search.Side of a random lattice as far as _relax reads it"""
    s = object.__new__(OS.Side)
    s.ni, s.nj = ni, nj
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
        a, b = both(lambda: s._relax(d0.copy(), T, at, E, go))
        n += 1
        walls += bool((a >= OS.NONE).any() and (a < OS.NONE).any())
        if not same(a, b):
            bad.append(seed)
    check(f'1. one lane: the same bits on all {n} lattices ({walls} with a point nothing leads to)', not bad and walls > 40, bad[:5])


def pairs():
    """2."""
    bad, n, moved = [], 0, 0
    for seed in range(400):
        rng = np.random.default_rng(1000 + seed)
        m = int(rng.integers(1, 4))
        w = object.__new__(OP.Walk)
        w.wide, w.ok = 2 * m, [bool(x) for x in rng.random(4) < 0.85]
        shape = (int(rng.integers(1, 4)), int(rng.integers(1, 30)), int(rng.integers(1, 40)))
        price = prices(rng, seed % 3)
        cost = lambda: np.where(rng.random(shape) < 0.1, OP.SHUT, price(*shape))            # noqa: E731
        init = [np.where(rng.random(shape) < 0.02, np.floor(rng.random(shape) * 20), OP.SHUT) if ok else np.full(shape, OP.SHUT) for ok in w.ok]
        run = [[(k, cost()) for k in rng.choice(4, int(rng.integers(0, 3)), replace=False).tolist()] for _q in range(4)]
        turns = [(q, q2, (int(rng.integers(-2 * m, 2 * m + 1)), int(rng.integers(-2 * m, 2 * m + 1))), cost(), (), ())
                 for q in range(4) if w.ok[q] for q2 in range(4) if q2 != q and w.ok[q2] and rng.random() < 0.6]
        a, b = both(lambda: w.walked(shape, [d.copy() for d in init], run, turns, shape[0]))
        n += 1
        moved += any((x < y).any() for x, y in zip(a, init))
        if not all(same(x, y) for x, y in zip(a, b)):
            bad.append(seed)
    check(f'2. two legs: the same bits on all {n} fields ({moved} with something to walk)', not bad and moved > 200, bad[:5])


def older_router():
    """3."""
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(tmp, 'grid_router.py'), 'w') as f:
            f.write('"""a router built before the loops"""\n')
        ask = 'import sys; sys.path[:0] = [sys.argv[1], sys.argv[2]]; import ends_kernels as E; print(E.settle_rows, E.walk_pairs, "|", E.SAYS)'
        r = subprocess.run([sys.executable, '-c', ask, tmp, os.path.join(ROOT, 'awx')], capture_output=True, text=True)
    check('3. a router without the loops: none of them, and the run names numpy and what to do',
          r.returncode == 0 and r.stdout.startswith('None None |') and 'numpy' in r.stdout and 'build_router.py' in r.stdout, r.stdout + r.stderr[-300:])


def refused():
    """4."""
    ni, nj, rows = 6, 7, 2
    t, go, d = np.zeros((rows, ni, nj)), [np.ones((rows, ni, nj)) for _ in range(4)], np.zeros((1, ni, nj))
    wide = [np.zeros((rows, ni + 4, nj + 4)) for _ in range(4)]
    c, none = np.ones((rows, ni, nj)), [[], [], [], []]
    asks = {
        'a row that is none': lambda: EK.settle_rows(d.copy(), t, go, [rows]),
        'more rows asked than prices': lambda: EK.settle_rows(d.copy(), t, go, [0, 1]),
        'three ways': lambda: EK.settle_rows(d.copy(), t, go[:3], [0]),
        'a surcharge too small': lambda: EK.settle_rows(d.copy(), t, go, [0], [np.zeros((rows, ni, nj - 1))] * 4),
        'prices not in one piece': lambda: EK.settle_rows(np.zeros((1, ni, 2 * nj))[:, :, ::2], t, go, [0]),
        'a turn wider than the margin': lambda: EK.walk_pairs([a.copy() for a in wide], 2, [True] * 4, none, [(0, 1, (3, 0), c)], OP.SHUT),
        'a turn to where it began': lambda: EK.walk_pairs([a.copy() for a in wide], 2, [True] * 4, none, [(1, 1, (0, 0), c)], OP.SHUT),
        'a cost too small': lambda: EK.walk_pairs([a.copy() for a in wide], 2, [True] * 4, [[(1, True, c[:, 1:])], [], [], []], [], OP.SHUT),
        'three offsets': lambda: EK.walk_pairs([a.copy() for a in wide[:3]], 2, [True] * 4, none, [], OP.SHUT),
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
    if EK.settle_rows is None:
        print('SKIP: ' + EK.SAYS)
        return 77
    lanes()
    pairs()
    older_router()
    refused()
    print(f'\n{N[0] - N[1]}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
