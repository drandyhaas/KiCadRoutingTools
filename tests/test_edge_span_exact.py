#!/usr/bin/env python3
"""_edge_span_mm: the numpy path returns exactly what the plain loop returns.

The neck-down ladder measures the shortest source->target span of every edge
it considers. On pour-sized terminal sets the plain double loop over
math.hypot was quadratic and showed up as a fifth of a route's wall time.
The vectorised path nominates near-minimum pairs by squared distance and
re-measures them with math.hypot, so the result must be bit-identical:

  A. random grid-int terminals (the router's own coordinates), many sizes;
  B. random float terminals, including near-equal and duplicated points;
  C. ties between different pairs with equal squares (1,8 vs 4,7: both 65);
  D. zero span (a source on a target), empty sides, the small-set fallback;
  E. non-finite and huge coordinates fall back to the loop;
  F. non-list iterables (tuples, sets) and 3-tuples with a layer.
"""
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import single_ended_routing as ser  # noqa: E402


def _loop(sources, targets):
    best = float('inf')
    for s in sources:
        for t in targets:
            best = min(best, math.hypot(s[0] - t[0], s[1] - t[1]))
    return best


def _same(a, b):
    if math.isnan(a) or math.isnan(b):
        return math.isnan(a) and math.isnan(b)
    return a == b and math.copysign(1.0, a) == math.copysign(1.0, b)


def _check(sources, targets, label):
    want = _loop(sources, targets)
    got = ser._edge_span_min(sources, targets)
    assert _same(got, want), f"{label}: got {got!r}, loop {want!r}"
    gs = 0.05
    assert _same(ser._edge_span_mm(sources, targets, gs), want * gs), label


def test_random_grid_ints():
    rng = random.Random(1)
    for k in range(300):
        S = rng.choice([1, 3, 17, 64, 200, 900])
        T = rng.choice([1, 5, 16, 80, 400])
        span = rng.choice([4, 50, 3000])
        src = [(rng.randint(-span, span), rng.randint(-span, span), rng.randint(0, 3))
               for _ in range(S)]
        tgt = [(rng.randint(-span, span), rng.randint(-span, span), rng.randint(0, 3))
               for _ in range(T)]
        _check(src, tgt, f"int case {k}")


def test_random_floats_and_near_ties():
    rng = random.Random(2)
    for k in range(300):
        S = rng.choice([20, 100, 700])
        T = rng.choice([20, 100, 300])
        scale = rng.choice([1e-6, 1.0, 1e3, 1e7])
        src = [(rng.uniform(-1, 1) * scale, rng.uniform(-1, 1) * scale) for _ in range(S)]
        tgt = [(rng.uniform(-1, 1) * scale, rng.uniform(-1, 1) * scale) for _ in range(T)]
        if k % 3 == 0:  # near-equal pairs: nudge copies of the closest by an ulp
            for _ in range(10):
                s = rng.choice(src)
                tgt.append((math.nextafter(s[0], math.inf), math.nextafter(s[1], -math.inf)))
        if k % 5 == 0:  # exact duplicates
            tgt.extend(rng.sample(src, min(5, len(src))))
        _check(src, tgt, f"float case {k}")


def test_equal_squares_from_different_pairs():
    # 65 = 1^2 + 8^2 = 4^2 + 7^2; 25 = 3^2 + 4^2 = 5^2 + 0^2; 50 = 1^2+7^2 = 5^2+5^2
    for (a, b), (c, d) in [((1, 8), (4, 7)), ((3, 4), (5, 0)), ((1, 7), (5, 5))]:
        src = [(0, 0)] * 10 + [(1000 + i, 1000) for i in range(30)]
        tgt = [(a, b), (c, d)] * 10 + [(-a, -b), (d, c)] + [(5000, 5000 + i) for i in range(30)]
        _check(src, tgt, f"tie {a},{b} vs {c},{d}")
        _check(tgt, src, f"tie swapped {a},{b} vs {c},{d}")
    rng = random.Random(3)
    for k in range(100):  # float pairs at the same squared distance, mirrored
        dx, dy = rng.uniform(0, 3), rng.uniform(0, 3)
        src = [(rng.uniform(10, 20), rng.uniform(10, 20)) for _ in range(30)]
        s = src[0]
        tgt = [(s[0] + dx, s[1] + dy), (s[0] - dy, s[1] + dx), (s[0] + dy, s[1] - dx)]
        tgt += [(rng.uniform(40, 60), rng.uniform(40, 60)) for _ in range(30)]
        _check(src, tgt, f"float tie {k}")


def test_zero_span_empty_and_small():
    pts = [(i, 2 * i) for i in range(40)]
    _check(pts, pts[::-1], "zero span")
    _check(pts, [], "empty targets")
    _check([], pts, "empty sources")
    _check([(0, 0)], [(3, 4)], "single pair")
    assert ser._edge_span_mm([(0, 0, 0)] * 20, [(3, 4, 1)] * 20, 0.05) == 5 * 0.05
    _check([(1e-200, 0.0)] * 20, [(0.0, 1e-200)] * 20, "underflowing squares")
    _check([(1e-200, 0.0), (0.0, 0.0)] * 20, [(3e-201, 0.0)] * 20, "subnormal min")


def test_non_finite_and_huge_fall_back():
    base = [(float(i), float(i)) for i in range(30)]
    for bad in [math.inf, -math.inf, math.nan]:
        _check(base + [(bad, 0.0)], base[::-1], f"source {bad}")
        _check(base, [(0.0, bad)] + base, f"target {bad}")
    big = 2 ** 60
    _check([(big + i, 0) for i in range(30)], [(big + 7 + i, 1) for i in range(30)], "huge ints")
    _check([(1e300, 0.0)] * 20, [(-1e300, 0.0)] * 20, "overflowing floats")


def test_iterables_and_layers():
    rng = random.Random(4)
    src = [(rng.randint(0, 99), rng.randint(0, 99), rng.randint(0, 5)) for _ in range(60)]
    tgt = [(rng.randint(0, 99), rng.randint(0, 99), rng.randint(0, 5)) for _ in range(60)]
    _check(tuple(src), tuple(tgt), "tuples")
    want = _loop(src, tgt)
    assert _same(ser._edge_span_min(set(src), set(tgt)), want), "sets"
    assert _same(ser._edge_span_min(iter(src), iter(tgt)), want), "iterators"
    _check([list(s) for s in src], [list(t) for t in tgt], "lists of lists")


if __name__ == '__main__':
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            print('ok', name)
