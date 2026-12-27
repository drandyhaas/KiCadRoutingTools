#!/usr/bin/env python3
"""A raster kept by its runs says and does what the plain array it stands for does (py_router/run_raster.py).

1. Read by window, by point and by index arrays; its values, their sizes and boxes; made of an array, of cells, of boxes.
2. Cut, joined, taken from another, made finer and coarser, grown by a disc, a window of it, its squares, its rim, its
   pieces by four neighbours and by eight, numbered by their first cells: against the same done cell by cell
   (tests/plain_raster.py).
3. The run a shape takes of each line of a grid, against each point measured by itself: tracks at any angle, dots,
   rectangles upright and turned, on decimal grids where points lie exactly at the distance; polygons with holes and
   edges on the points, against the scanline kernel.

    python3 tests/test_run_raster.py
"""
import math
import os
import sys

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(os.path.dirname(TESTS_DIR), 'py_router'), TESTS_DIR]

from plain_raster import PlainGrid, PlainRuns                   # noqa: E402
from run_raster import Grid, Runs, largest                      # noqa: E402

FAILS = []


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    if not ok:
        FAILS.append(what)


def is_(r, want):
    """`r` has the cells of `want`, and its runs are as they must be: in order, inside their lines, apart where of one value"""
    cells = want.all()
    i, j = np.divmod(r.a, r.across)
    ok = (r.a < r.b).all() and (r.b[:-1] <= r.a[1:]).all() and (j + r.b - r.a <= r.shape[1]).all() and (i < r.shape[0]).all()
    touch = r.b[:-1] == r.a[1:]
    ok = ok and not (touch if r.v is None else touch & (r.v[:-1] == r.v[1:])).any()
    return bool(ok) and r.dtype == cells.dtype and np.array_equal(r.all(), cells)


def some(rng, shape=None, values=False):
    """a random array with stretches in it"""
    shape = shape or (int(rng.integers(1, 40)), int(rng.integers(1, 60)))
    a = np.zeros(shape, dtype=np.int32 if values else bool)
    for _ in range(int(rng.integers(0, 12))):
        i, j = int(rng.integers(0, shape[0])), int(rng.integers(0, shape[1]))
        a[i:i + int(rng.integers(1, 12)), j:j + int(rng.integers(1, 25))] = int(rng.integers(0, 6)) if values else rng.random() < 0.7
    if rng.random() < 0.3:
        a[rng.random(shape) < 0.2] = 0
    return a


def read(rng):
    same = {}

    def say(what, ok):
        same[what] = same.get(what, True) and bool(ok)
    for case in range(300):
        cells = some(rng, values=case % 2 == 0)
        r, want = Runs.of_array(cells), PlainRuns.of_array(cells)
        n_i, n_j = cells.shape
        say('all of it', is_(r, want) and np.array_equal(np.asarray(r), cells) and np.array_equal(r > 0, cells > 0) and np.array_equal(r == 1, cells == 1))
        i0, i1 = sorted(int(v) for v in rng.integers(0, n_i + 1, 2))
        j0, j1 = sorted(int(v) for v in rng.integers(0, n_j + 1, 2))
        say('a window', np.array_equal(r[i0:i1, j0:j1], cells[i0:i1, j0:j1]) and r[i0:i1, j0:j1].dtype == cells.dtype)
        i, j = rng.integers(0, n_i, 30), rng.integers(0, n_j, 30)
        say('a point', all(r[int(p), int(q)] == cells[p, q] for p, q in zip(i, j)))
        say('index arrays', np.array_equal(r[i, j], cells[i, j]))
        say('rows that cross columns', np.array_equal(r[np.ix_(i, j)], cells[np.ix_(i, j)]) and np.array_equal(r[i[:, None], j], cells[i[:, None], j]))
        n = 6 if r.v is not None else 1
        say('its values, their sizes and boxes', np.array_equal(r.values(), want.values()) and np.array_equal(r.sizes(n), want.sizes(n))
            and np.array_equal(r.boxes(n)[r.values()], want.boxes(n)[r.values()]) and not r.boxes(n)[np.setdiff1d(np.arange(n + 1), r.values()), 1].any())
        q = PlainRuns(cells.shape)
        for p, a, b in zip(*(k.tolist() for k in r.stretches())):
            q.c[p, a:b] = True
        say('its stretches', np.array_equal(q.c, cells != 0))
        i, j = rng.integers(-3, n_i + 3, 12), rng.integers(-3, n_j + 3, 12)
        say('made of cells', is_(Runs.of_cells(cells.shape, i, j), PlainRuns.of_cells(cells.shape, i, j)))
        box = np.column_stack([np.sort(rng.integers(-5, k + 5, (6, 2)), axis=1) for k in cells.shape])
        v = rng.integers(1, 9, 6)
        say('made of boxes', is_(Runs.of_boxes(cells.shape, box), PlainRuns.of_boxes(cells.shape, box))
            and is_(Runs.of_boxes(cells.shape, box, v), PlainRuns.of_boxes(cells.shape, box, v)))
    for what, ok in same.items():
        expect(ok, what)


def done_to(rng):
    same = {}

    def say(what, ok):
        same[what] = same.get(what, True) and bool(ok)
    for case in range(300):
        shape = int(rng.integers(1, 40)), int(rng.integers(1, 60))
        x, y, v, w = some(rng, shape), some(rng, shape), some(rng, shape, True), some(rng, shape, True)
        X, Y, V, W = (Runs.of_array(c) for c in (x, y, v, w))
        x, y, v, w = (PlainRuns.of_array(c) for c in (x, y, v, w))
        say('what two share, and one without the other', is_(X & Y, x & y) and is_(X - Y, x - y) and is_(V & Y, v & y) and is_(V - Y, v - y))
        say('both together, and the larger of two', is_(X | Y, x | y) and is_(V.with_more(W), v.with_more(w)))
        table = rng.integers(0, 4, 7)
        table[0] = 0
        say('its values numbered otherwise', is_(V.renumbered(table), v.renumbered(table)) and is_(V.renumbered(table > 1), v.renumbered(table > 1))
            and is_(V.holds(), v.holds()))
        q = int(rng.integers(1, 5))
        r = float(rng.choice([0.0, 0.4, 1.0, 2 ** 0.5, 1.5, 2.0, 2.5, 5.0, 7.07, 12.3]))
        i0, i1 = sorted(int(k) for k in rng.integers(0, shape[0] + 1, 2))
        j0, j1 = sorted(int(k) for k in rng.integers(0, shape[1] + 1, 2))
        i, j = rng.integers(-3, shape[0] + 3, int(rng.integers(1, 50))), np.sort(rng.integers(-3, shape[1] + 3, int(rng.integers(1, 70))))
        for C, c in ((X, x), (V, v)):
            say('finer', is_(C.finer(q), c.finer(q)))
            say('coarser', is_(C.coarser(q), c.coarser(q)))
            say('grown by a disc', is_(C.grown(r), c.grown(r)))
            say('sampled', is_(C.sampled(i, j), c.sampled(i, j)))
            if i0 < i1 and j0 < j1:
                say('a window of it', is_(C.cropped(i0, i1, j0, j1), c.cropped(i0, i1, j0, j1)))
        say('its squares', is_(X.squares(q), x.squares(q)))
        say('its rim', {*zip(*(k.tolist() for k in X.rim()))} == {*zip(*(k.tolist() for k in x.rim()))})
        for eight in (False, True):
            (got, n), (want, m) = X.pieces(eight), x.pieces(eight)
            say('its pieces, by four neighbours and by eight', n == m and is_(got, want))
        box = np.column_stack([np.sort(rng.integers(-5, k + 5, (20, 2)), axis=1) for k in shape])
        # (told by squares of 16 cells: never no where there is a cell, and yes only where one is near)
        got, wide = X.meets(box), box + np.array([-32, 32, -32, 32])
        say('which boxes it may meet', (got | ~x.meets(box)).all() and (~got | x.meets(wide)).all())
        n = int(rng.integers(1, 40))
        a = rng.integers(0, 50, n)
        b, val = a + rng.integers(1, 20, n), rng.integers(1, 5, n).astype(np.int32)
        got = Runs((1, 80))
        got.a, got.b, got.v = largest(a, b, val)
        say('the largest of several stretches', is_(got, PlainRuns.of_boxes((1, 80), np.column_stack((np.zeros(n, int), np.ones(n, int), a, b)), val)))
    for what, ok in same.items():
        expect(ok, what)


def shapes(rng):
    """points on a decimal grid, shapes on decimal places: many points stand at the very distance"""
    same = {k: [0, 0] for k in ('dots', 'tracks along the grid', 'tracks at 45 degrees', 'tracks at any angle', 'tracks all but upright', 'rectangles', 'rectangles turned')}
    for case in range(2100):
        step = float(rng.choice([0.05, 0.025, 0.1, 0.04]))
        n = int(rng.integers(20, 90)), int(rng.integers(20, 90))
        x0, y0 = (round(float(v), 2) for v in rng.uniform(-3, 150, 2))
        grids = Grid(x0, y0, step, n), PlainGrid(x0, y0, step, n)

        def place(k):
            at = rng.uniform(-0.5, 1.5, (k, 2)) * n * step + (x0, y0)
            return np.round(at / 0.025) * 0.025 if case % 2 else np.round(at, 6)
        k = int(rng.integers(1, 5))
        R = np.round(rng.uniform(0.05, 1.0, k) / 0.025) * 0.025 if case % 4 < 2 else np.round(rng.uniform(0.05, 1.0, k), 4)
        kind = list(same)[case % len(same)]
        if kind.startswith('rect'):
            if case % 10 == 0:
                R[0] = 0.0                      # (those in the rectangle itself)
            # (a quarter turn is none: the parser swaps the sides)
            t = np.zeros(k) if kind == 'rectangles' else np.radians(rng.choice([45, 30, 10, -60, 22.5, 77.5], k))
            asked = dict(rects=np.column_stack((place(k), np.round(rng.uniform(0.0, 0.8, (k, 2)), 2), np.cos(t), np.sin(t), R)))
        else:
            a, b = place(k), place(k)
            if kind == 'dots':
                b = a
            elif kind == 'tracks along the grid':
                on = rng.integers(0, 2, k)
                b[np.arange(k), on] = a[np.arange(k), on]
            elif kind == 'tracks at 45 degrees':
                b[:, 1] = a[:, 1] + (b[:, 0] - a[:, 0]) * rng.choice([-1, 1], k)
            elif kind == 'tracks all but upright':
                b[:, 0] = a[:, 0] + rng.choice([1e-6, -1e-6, 1e-4, 1e-7], k)
            asked = dict(segments=np.column_stack((a, b, R)))
        same[kind][0] += 1
        same[kind][1] += not is_(*(g.near(**asked) for g in grids))
    for what, (cases, wrong) in same.items():
        expect(not wrong, f'{what}: each point as measured by itself ({cases} cases)' + (f', {wrong} not' if wrong else ''))


def polygons(rng):
    def ring(at, r, corners, snap):
        t = np.sort(rng.uniform(0, 2 * math.pi, corners))
        q = at + np.column_stack((np.cos(t), np.sin(t))) * (r * rng.uniform(0.4, 1.0, corners))[:, None]
        return [tuple(p) for p in (np.round(q / snap) * snap).tolist()]
    same = groups = one = True
    for case in range(400):
        step = float(rng.choice([0.05, 0.1]))
        n = int(rng.integers(20, 80)), int(rng.integers(20, 80))
        x0, y0 = 10.0 - (0.5 * step if case % 3 else 0.013), 20.0 - (0.5 * step if case % 3 else 0.0)     # (points on whole steps: corners and edges on them)
        g, plain = Grid(x0, y0, step, n), PlainGrid(x0, y0, step, n)
        mid = np.array([10.0, 20.0]) + np.array(n) * step / 2
        snap = float(rng.choice([step, 2 * step, 1e-6]))
        rings = [ring(mid + rng.uniform(-1, 1, 2), float(rng.uniform(0.3, 3.0)), int(rng.integers(3, 12)), snap) for _ in range(int(rng.integers(1, 5)))]
        if case % 5 == 0:
            w, h = (np.array(n) * step / 2 // step) * step
            rings.append([(10.0, 20.0), (10.0 + w, 20.0), (10.0 + w, 20.0 + h), (10.0, 20.0 + h)])
        same &= is_(g.inside(rings), plain.inside(rings))
        groups &= is_(g.inside(rings[:2], rings[2:], rings[1:3]), plain.inside(rings[:2], rings[2:], rings[1:3]))
        one &= is_(g.inside_each(rings), plain.inside_each(rings))
    expect(same, 'inside several rings, read even-odd together, corners and edges on the points')
    expect(groups, 'inside one of several groups of them')
    expect(one, 'the first ring each point is in')


def main():
    rng = np.random.default_rng(23)
    for title, part in (('1. read', read), ('2. done to it', done_to), ('3. shapes', shapes), ('   polygons', polygons)):
        print(title)
        part(rng)
    print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
