#!/usr/bin/env python3
"""Whether a lane's band joins its two ends (awx/plan_audit.py: _flood), asked of the plan's own line first.

  python3 tests/test_622_band_flood.py

The audit asks of each lane whether the cells its band leaves open join its tooth to its berth: a cell to its eight neighbours on a layer, and to
itself on every other. Every layer of the window was cut into its pieces for that; where each two cells of the plan's own line are neighbours open on
one layer, as nearly every line's are, that line is the way.

1. on strewn cells of one to three layers, with a line through them or none, the answer is that of a walk from cell to cell: joined, broken, an end in none;
2. the line alone answers for some, the pieces for the rest: a line with a gap in it, through a closed cell, off the window, open on two layers in turn.
"""
import collections
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import braid as bd  # noqa: E402
import plan_audit as pa  # noqa: E402

BAD, N, G = [], [0], 0.05


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def walk(ok, layers, a, aL, b, bL):
    """the same, from cell to cell; an end is the open cell nearest its own on its layer, within a lane's pitch"""
    r = int(np.ceil(bd.LANE_MIN / G))
    at = lambda i, j, L: 0 <= i < ok[L].shape[0] and 0 <= j < ok[L].shape[1] and ok[L][i, j]          # noqa: E731

    def end(p, L):
        near = [(di * di + dj * dj, (p[0] + di, p[1] + dj, L)) for di in range(-r, r + 1) for dj in range(-r, r + 1) if at(p[0] + di, p[1] + dj, L)]
        return (*p, L) if at(*p, L) else min(near, key=lambda q: q[0])[1] if near else None
    s, t = end(a, aL), end(b, bL)
    if s is None or t is None:
        return 'TOOTH-OUT' if s is None else 'BERTH-OUT'
    seen, todo = {s}, collections.deque([s])
    while todo:
        i, j, L = todo.popleft()
        for q in [(i + di, j + dj, L) for di in (-1, 0, 1) for dj in (-1, 0, 1)] + [(i, j, M) for M in layers]:
            if q not in seen and at(*q):
                seen.add(q)
                todo.append(q)
    return 'connected' if t in seen else 'BROKEN'


rng, wrong, said, short = np.random.default_rng(622), [], collections.Counter(), 0
labelled = []
import scipy.ndimage as nd  # noqa: E402
plain = nd.label
nd.label = lambda *a, **k: (labelled.append(1), plain(*a, **k))[1]
for turn in range(400):
    layers = ['F.Cu', 'In1.Cu', 'B.Cu'][:rng.integers(1, 4)]
    w, h = rng.integers(6, 40, 2)
    xs, ys = 3.0 + np.arange(w) * G, -2.0 + np.arange(h) * G
    ok = {L: rng.random((w, h)) < rng.choice([0.002, 0.1, 0.35, 0.5]) for L in layers}
    a, b = ((int(rng.integers(0, w)), int(rng.integers(0, h))) for _ in range(2))
    aL, bL = rng.choice(layers), rng.choice(layers)
    n = max(abs(a[0] - b[0]), abs(a[1] - b[1]), 1)
    cells = [(round(a[0] + (b[0] - a[0]) * k / n), round(a[1] + (b[1] - a[1]) * k / n)) for k in range(n + 1)]
    kind = turn % 5
    for k, (i, j) in enumerate(cells):                      # (a line laid open: whole, on two layers in turn, or with a closed cell in it)
        if kind < 4:
            for L in layers if kind == 0 else [layers[k // 7 % len(layers)], layers[(k + 1) // 7 % len(layers)]] if kind == 1 else [aL]:
                ok[L][i, j] = kind != 3 or k != len(cells) // 2
    if kind == 2 and len(cells) > 4:
        del cells[len(cells) // 2 - 1:len(cells) // 2 + 1]
    if kind == 4:
        cells = [(-1, 0)]
    line = [(xs[0] + i * G, ys[0] + j * G) for i, j in cells]
    args = (ok, xs, ys, layers, (xs[a[0]], ys[a[1]]), aL, (xs[b[0]], ys[b[1]]), bL, G)
    want = walk(ok, layers, a, aL, b, bL)
    labelled.clear()
    got = pa._flood(*args, line)
    short += got == 'connected' and not labelled
    if got != want or pa._flood(*args) != want:
        wrong.append((turn, kind, got, want))
    said[want] += 1
check('1. joined, broken, or an end in none, as a walk from cell to cell says', not wrong, wrong[:4])
check('1. ...each of them', all(said[k] > 9 for k in ('connected', 'BROKEN', 'TOOTH-OUT', 'BERTH-OUT')), dict(said))
check('2. some by the line alone, some not', 60 < short < said['connected'] - 20, (short, said['connected']))
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
