#!/usr/bin/env python3
"""The geometry's linear program: its rows taken as they come to bind, its answer the whole program's (awx/lp_lazy.py; awx/whole_geo.py's build_and_solve).

1. lanes side by side past what stands in their way: solved on the rows near binding at a start, then with those each answer breaks, it comes to the whole program's
   answer, from the lanes' own straight lines, from lines far off and from none, on fewer rows;
2. of the tangents that a length is cut by, all of which stand within a hair of one another, those of the slope at hand are taken: all of them where they count as near as any other row does;
3. a program with no answer says so, from the rows it has or from those it takes later;
4. asked again it is answered from memory, however many of the small programs of the stages after it were answered between;
5. a loop's next round, one bar moved and its rows written in another order, goes on from where the round before ended: the same answer as the whole program's; of two ends from the one that has
   more of its rows; from its own start where the one there is lacks more than it has, and where the program before was another bus's;
6. a program that none before it ended near begins at its sketch, its lanes standing at every fourth column alone: nearer its answer than the lanes' own lines are, and on fewer rows to the same;
   a wall between two of the columns that stand is kept off as well; where the sketch has no answer it begins at the lines;
7. where scipy lacks HiGHS's own binding, and with it the basis to go on from, the same answer in two solves at the most.

    python3 tests/test_622_lp_lazy.py
"""
import math
import os
import sys

import numpy as np
from scipy.sparse import coo_matrix

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
for d in ('awx', 'py_router'):
    sys.path.insert(0, os.path.join(ROOT, d))
import detmath  # noqa: E402
import lp_lazy as LL  # noqa: E402
import lp_memo  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    print(('ok  ' if ok else 'FAIL') + f' {what}' + ('' if ok else f': {got}'))
    if not ok:
        BAD.append(what)


G, PITCH, TANGENTS = 0.25, 0.23, [0.5, -0.5, 1.0, -1.0, 2.0, -2.0]


def program(lanes=6, columns=50, things=((12, 20, -9.0, 0.62), (30, 33, 1.2, 9.0)), near_length=0.002, wall=None):
    """a small one of the geometry's own make: `lanes` lanes over `columns` columns, a fixed pitch apart, their ends held, each `things` (from column, to column, from offset, to offset) passed on the
    one side that leaves it, the length of every sideways step cut by tangents and every bend priced. (cost, rows, bars, bounds, near, offsets' number, the straight lines' offsets, which rows are tangents)"""
    var = {(n, k): n * columns + k for n in range(lanes) for k in range(columns)}
    nv, extra, R, C, V, rhs, near, tangent = len(var), [], [], [], [], [], [], []

    def slack(price):
        extra.append(price)
        return nv + len(extra) - 1

    def le(terms, b, price=None, within=LL.NEAR, tan=False):
        for j, a in terms + ([(slack(price), -1.0)] if price else []):
            R.append(len(rhs)); C.append(j); V.append(a)
        rhs.append(b); near.append(within); tangent.append(tan)
    for (n, k), j in var.items():
        if n:
            le([(var[n - 1, k], 1.0), (j, -1.0)], -PITCH, 1e4)
            le([(var[n - 1, k], 1.0), (j, -1.0)], -2 * PITCH, G)
        for a, b, lo, hi in things:
            if a <= k <= b:
                le([(j, 1.0)], lo, 1e4) if lo > 0 else le([(j, -1.0)], -hi, 1e4)
        if k + 1 < columns:
            d = slack(1.0)
            for t in TANGENTS:
                r = math.sqrt(1 + t * t)
                le([(var[n, k + 1], t / r), (j, -t / r), (d, -1.0)], -G * (1 / r - 1), within=near_length, tan=True)
            if k:
                e = slack(3.0)
                for s in (1.0, -1.0):
                    le([(var[n, k + 1], s), (j, -2 * s), (var[n, k - 1], s), (e, -1.0)], 0.0)
    if wall is not None:
        le([(var[2, 25], 1.0)], wall[0])
        le([(var[2, 25], -1.0)], -wall[1])
    line = np.array([0.3 * n for n in range(lanes) for _k in range(columns)])
    c = np.array([0.0] * nv + extra) + detmath.lp_tie_break(nv + len(extra))
    bounds = [((x, x) if k in (0, columns - 1) else (-20.0, 20.0)) for (n, k), x in zip(var, line)] + [(0.0, None)] * len(extra)
    return c, coo_matrix((V, (R, C)), shape=(len(rhs), len(c))).tocsr(), np.array(rhs), bounds, np.array(near), nv, line, np.array(tangent)


# ---- 1.
c, A, b, bounds, near, nv, line, tangent = program()
whole = LL.lp_by_dual(c, A, b, bounds)
check('1. the whole program has an answer, the lanes off their lines', whole.status == 0 and np.abs(whole.x[:nv] - line).max() > 1.0, (whole.status, np.abs(whole.x[:nv] - line).max()))
rng = np.random.default_rng(622)
for what, start in (('the straight lines', line), ('lines a millimetre or two off', line + rng.uniform(-2, 2, nv)), ('no lines at all', np.zeros(nv)), ('its own answer', whole.x[:nv])):
    res, solves, rows = LL._lp_lazy(c, A, b, bounds, near, nv, start)
    check(f'1. from {what}: the same answer, on {rows} of {len(b)} rows in {solves} solve(s)', res.status == 0 and np.abs(res.x - whole.x).max() < 2e-7 and rows < 0.8 * len(b), (res.status, np.abs(res.x - whole.x).max()))
check('1. ...from its own answer in one', LL._lp_lazy(c, A, b, bounds, near, nv, whole.x[:nv])[1] == 1)

# ---- 2.
fine, coarse = LL._lp_lazy(c, A, b, bounds, near, nv, line)[2], LL._lp_lazy(c, A, b, bounds, np.full(len(b), LL.NEAR), nv, line)[2]
check(f'2. {coarse} rows where a tangent counts as near as any other row does, {fine} by its own measure', coarse > 1.3 * fine, (coarse, fine, int(tangent.sum())))

# ---- 3. (one lane held under one bar and over another higher up: the straight line, at 0.6, breaks both, or the one alone)
for wall, what in (((0.0, 1.0), 'by rows there from the start'), ((0.1, 0.4), 'by a row taken later')):
    c3, A3, b3, bounds3, near3, nv3, line3, _t = program(wall=wall)
    got = LL.lp_lazy(c3, A3, b3, bounds3, near3, nv3, line3)
    k = [k_ for k_ in lp_memo._MEMO['lp_lazy']]
    check(f'3. no answer, {what}: said so, and not kept', got[0].status != 0 and LL.lp_by_dual(c3, A3, b3, bounds3).status != 0 and not k, (got[0].status, len(k)))

# ---- 4.
first = LL.lp_lazy(c, A, b, bounds, near, nv, line)
for i in range(3 * lp_memo.MAX):
    lp_memo.linprog(np.array([1.0 + i, 1.0]), A_ub=np.array([[-1.0, -1.0]]), b_ub=[-1.0], bounds=[(0, None)] * 2, method='highs')
hits = lp_memo.STATS['hits']
again = LL.lp_lazy(c, A, b, bounds, near, nv, line + 0.4)
check(f'4. answered from memory after {3 * lp_memo.MAX} small programs, from another start', lp_memo.STATS['hits'] == hits + 1 and np.array_equal(again[0].x, first[0].x), lp_memo.STATS)
check('4. ...of which no more than so many are kept', len(lp_memo._MEMO[None]) == lp_memo.MAX, len(lp_memo._MEMO[None]))

# ---- 5.
names, asked, run_ = [('T', f'N{n}', k) for n in range(6) for k in range(50)], [], LL._highs_dual_run
LL._highs_dual_run = lambda *a: (asked.append('alone' if a[6] is None else 'on' if len(a[6]) == 2 else 'from the end'), run_(*a))[1]


def asks(program_, start, names_=names, as_='first'):
    """(res, how each solve began) of a program asked in this process after those before it"""
    lp_memo._MEMO.clear(); asked.clear()
    return LL.lp_lazy(*program_[:5], nv, start, as_, names_)[0], list(asked)


shuffled = lambda p: (p[0], p[1][mix], p[2][mix], p[3], p[4][mix])          # noqa: E731
LL._ENDS.clear()
check('5. the first of a loop begins at its own start', asks((c, A, b, bounds, near), line)[1][0] == 'alone')
again, how = asks((c, A, b, bounds, near), line)
check('5. the same program again: one solve, from its end', how == ['from the end'] and np.abs(again.x - whole.x).max() < 2e-7, how)
moved = program(things=((12, 20, -9.0, 0.42), (30, 33, 1.2, 9.0)))
mix = rng.permutation(len(moved[2]))
moved = shuffled(moved)
want = LL.lp_by_dual(moved[0], moved[1], moved[2], moved[3])
res, how = asks(moved, line)
check('5. a bar moved, its rows in another order: from the end, the same answer', how[0] == 'from the end' and np.abs(res.x - want.x).max() < 2e-7 and np.abs(want.x - whole.x)[:nv].max() > 0.1,
      (how, np.abs(res.x - want.x).max(), np.abs(want.x - whole.x)[:nv].max()))
LL._ENDS.clear(); asks((c, A, b, bounds, near), line); asks(program(things=((6, 14, -9.0, -0.8), (24, 40, 2.0, 9.0))), line, as_='second')
used, far, real_ = [], dict(LL._ENDS), LL._End.basis_for
LL._End.basis_for = lambda self, *a: (used.append(self), real_(self, *a))[1]
res, how = asks(moved, line)
check('5. ...of two ends from the one that has more of its rows', how[0] == 'from the end' and used[0] is far['first'] and np.abs(res.x - want.x).max() < 2e-7, (how, [k_ for k_, e_ in far.items() if e_ in used]))
LL._End.basis_for = real_
LL._ENDS.clear(); asks((c, A * 1.001, b, bounds, near), line)
res, how = asks(moved, line)
check('5. ...from its own start where the one there is lacks more of them than it has', how[0] == 'alone' and np.abs(res.x - want.x).max() < 2e-7, (how, np.abs(res.x - want.x).max()))
LL._ENDS.clear(); asks((c, A, b, bounds, near), line)
res, how = asks(moved, line, [('T', f'M{n}', k) for _t, n, k in names])
check("5. ...and after another bus's program", how[0] == 'alone' and np.abs(res.x - want.x).max() < 2e-7, (how, np.abs(res.x - want.x).max()))
LL._highs_dual_run = run_

# ---- 6.
many = [('T', f'N{n}', k) for n in range(8) for k in range(120)]
wide = program(lanes=8, columns=120, things=((21, 40, -9.0, 0.9), (61, 74, 1.2, 9.0), (90, 101, -9.0, 1.5)))
c6, A6, b6, bounds6, near6, nv6, line6, _t = wide
whole6, sketch = LL.lp_by_dual(c6, A6, b6, bounds6), LL._sketch(c6, A6, b6, bounds6, near6, nv6, line6, many)
off = [np.abs(x_ - whole6.x[:nv6]) for x_ in (line6, sketch)]
check('6. the sketch is nearer the answer than the lines are', off[1].mean() < 0.2 * off[0].mean() and off[1].max() < 0.3 * off[0].max(), [(round(d.mean(), 3), round(d.max(), 3)) for d in off])
at_line, at_sketch = (LL._lp_lazy(c6, A6, b6, bounds6, near6, nv6, x_) for x_ in (line6, sketch))
check(f'6. begun there {at_sketch[2]} rows for {at_line[2]}, to the same answer', at_sketch[2] < 0.9 * at_line[2] and all(np.abs(r_[0].x - whole6.x).max() < 2e-7 for r_ in (at_line, at_sketch)))
LL._ENDS.clear(); lp_memo._MEMO.clear()
res, solves, rows = LL.lp_lazy(*wide[:5], nv6, line6, 'first', many)
check('6. ...and a first program begins there', rows == at_sketch[2] and np.abs(res.x - whole6.x).max() < 2e-7, (rows, at_sketch[2]))
thin = program(things=((22, 22, -9.0, 1.4),))
kept, bare = LL._sketch(*thin[:5], nv, line, names), LL._sketch(*program(things=())[:5], nv, line, names)
check('6. a wall at a column that does not stand is kept off', kept[22] > 1.4 - 1e-6 and bare[22] < 0.1, (kept[22], bare[22]))
c3, A3, b3, bounds3, near3, nv3, line3, _t = program(wall=(0.0, 1.0))
check('6. ...the lines where it has no answer', LL._sketch(c3, A3, b3, bounds3, near3, nv3, line3, names) is line3)

# ---- 7.
LL._hs = None
res, solves, rows = LL._lp_lazy(c, A, b, bounds, near, nv, line)
check(f'7. with no basis: the same answer, {solves} solves', res.status == 0 and np.abs(res.x - whole.x).max() < 2e-7 and solves <= 2, (res.status, np.abs(res.x - whole.x).max(), solves, rows))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
