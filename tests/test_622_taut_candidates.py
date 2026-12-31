#!/usr/bin/env python3
"""The taut strings' rounds, worked out of the pairs of points and obstacles that stand near, give what the whole tables of every point against
every obstacle give, bit for bit (awx/taut_fast.py: _pairs, _push, _still; awx/topo_strings.py: Obstacles.in_way, shortcut).

  python3 tests/test_622_taut_candidates.py

A taut string's points are pushed off the nearest obstacles within REACH. The lists of those were found by measuring every point of every string
against every obstacle of the bench, and a push gathered and measured a table of sixteen places a point, most of them empty: half of the time a
bus of long lanes took to plan. Only the pairs that stand near are held now, and of a round's pairs only those measured that a point can have
come into. A lane's line is what the rounds make of it, to the last bit, so they must be the very ones.

1. the pairs of random strings and obstacles -- some on a grid, some obstacles of no length, more candidates than a list holds, no discs, no
   capsules, one point -- are the whole table's lists;
2. a push from them moves every point as the tables' push does, to the last bit, some of the points standing equally deep in two obstacles that
   push them different ways, where the first in the list decides;
3. two strings are found still where the distance between them says so (_still), of whatever lengths, one of them turned round;
4. a chord is clear where no obstacle of all is nearer than its radius (in_way), on a model and on one derived from it, west and north of the
   origin too, and a string is cut short at the same points (shortcut)
"""
import os
import random
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import taut_fast as tf  # noqa: E402
import topo_strings as ts  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def whole_table(P, own, O, onet):
    """each point's list as every point against every obstacle gives it: the definition"""
    if not len(O):
        return np.full((len(P), 0), -1)
    ax, ay, sx, sy, r = O.T
    L2 = np.where(sx * sx + sy * sy > 1e-12, sx * sx + sy * sy, 1.0)
    px, py = P[:, None, 0] - ax[None], P[:, None, 1] - ay[None]
    t = np.clip((px * sx[None] + py * sy[None]) / L2[None], 0.0, 1.0)
    d = np.hypot(px - t * sx[None], py - t * sy[None]) - r[None]
    d = np.where((d <= tf.REACH) & (onet[None, :] != own[:, None]), d, np.inf)
    k = min(tf.KMAX, d.shape[1])
    o = np.argpartition(d, k - 1, axis=1)[:, :k] if d.shape[1] > k else np.argsort(d, axis=1)
    return np.where(np.take_along_axis(d, o, 1) < np.inf, o, -1)


def deepest_by_tables(Q, T, D, C, od, oc):
    """the deepest obstacle a point stands in and the way out of it, over its lists: discs first, then capsules it does not cross"""
    n = len(Q)
    best, nx, ny, ar = np.full(n, -np.inf), np.ones(n), np.zeros(n), np.arange(n)
    for O, o, disc in ((D, od, True), (C, oc, False)):
        if not o.shape[1]:
            continue
        ax, ay, sx, sy, r = (O[np.where(o >= 0, o, 0)][:, :, i] for i in range(5))
        L2 = sx * sx + sy * sy
        L = np.sqrt(np.where(L2 > 0, L2, 1.0))
        px, py = Q[:, None, 0] - ax, Q[:, None, 1] - ay
        t = np.clip(np.where(L2 > 1e-12, (px * sx + py * sy) / np.where(L2 > 1e-12, L2, 1.0), 0.0), 0.0, 1.0)
        ex, ey = px - t * sx, py - t * sy
        d = np.hypot(ex, ey)
        cross = np.abs(T[:, None, 0] * (sy / L) - T[:, None, 1] * (sx / L))
        depth = np.where((o >= 0) & (disc | (cross <= tf.CROSS_SIN)), r - d, -np.inf)
        j = depth.argmax(1)
        bd, dd = depth[ar, j], d[ar, j]
        safe = np.where(dd < 1e-9, 1.0, dd)
        ux = np.where(dd < 1e-9, 1.0 if disc else (-sy / L)[ar, j], ex[ar, j] / safe)
        uy = np.where(dd < 1e-9, 0.0 if disc else (sx / L)[ar, j], ey[ar, j] / safe)
        m = bd > best
        best[m], nx[m], ny[m] = bd[m], ux[m], uy[m]
    return best, nx, ny


def push_by_tables(Q, free, D, C, od, oc):
    """the points Q (rows x, y) pushed out of what they stand in, as the whole tables say it"""
    Q = Q.T.copy()
    i = np.arange(len(Q))
    T = Q[np.minimum(i + 1, len(Q) - 1)] - Q[np.maximum(i - 1, 0)]
    L = np.hypot(T[:, 0], T[:, 1])
    T = T / np.where(L < 1e-12, 1.0, L)[:, None]
    some = np.nonzero(free)[0]
    for _k in range(tf.PUSHES):
        if not len(some):
            break
        depth, ux, uy = deepest_by_tables(Q[some], T[some], D, C, od[some], oc[some])
        v = depth > 0.0
        some = some[v]
        Q[some, 0] += ux[v] * (depth[v] + tf.OUT)
        Q[some, 1] += uy[v] * (depth[v] + tf.OUT)
    return Q.T


def bench(rng, m, nd, nc, grid=False, dots=False, dense=False):
    """a string of m points among discs and capsules (both as x, y, sx, sy, r)"""
    P = np.cumsum(rng.normal(0, 0.05, (m, 2)), 0) + rng.uniform(-10, 20, 2)
    snap = lambda a: np.round(a / 0.05) * 0.05      # noqa: E731
    if grid:
        P = snap(P)
    span = 0.4 if dense else 2.0
    lo, hi = P.min(0) - span, P.max(0) + span
    at = lambda n: np.column_stack([snap(rng.uniform(lo[0], hi[0], n)), snap(rng.uniform(lo[1], hi[1], n))])     # noqa: E731
    D = np.column_stack([at(nd), np.zeros((nd, 2)), rng.choice([0.2, 0.325, 0.4], nd)])
    C = np.column_stack([at(nc), snap(rng.normal(0, 1.5, (nc, 2))), rng.choice([0.1, 0.2], nc)])
    if dots and nc:
        C[: max(1, nc // 4), 2:4] = 0.0
    return P, rng.integers(0, 6, m), D, C, rng.integers(0, 6, nd), rng.integers(0, 6, nc)


def same_lists(P, own, D, C, dnet, cnet):
    for O, onet in ((D, dnet), (C, cnet)):
        lists = whole_table(P, own, O, onet)
        i, j, d = tf._pairs(P, own, O, onet)
        want = [(a, b) for a, row in enumerate(lists.tolist()) for b in sorted(row) if b >= 0]
        if list(zip(i.tolist(), j.tolist())) != want or (len(d) and d.max() > tf.REACH) or not np.array_equal(tf._candidates(P, own, O, onet), lists):
            return False
    return True


def pushed(P, own, D, C, dnet, cnet, rng):
    """(the push from the pairs, the push by the tables), of the points moved a little since the lists were made"""
    B = tf._Batch([P], [(P[0], P[-1])], [0])
    B.own = own
    near = B.near(np.delete(D, (2, 3), 1), C, dnet, cnet)
    Q = B.P + np.where(B.free, rng.choice([0.0, 0.05, 0.1], B.P.shape), 0.0)
    got = Q.copy()
    tf._push(got, near)
    return got, push_by_tables(Q, B.free, D, C, whole_table(P, own, D, dnet), whole_table(P, own, C, cnet))


rng = np.random.default_rng(11)
cases = [bench(rng, int(rng.integers(3, 2500)), int(rng.integers(1, 250)), int(rng.integers(1, 200)),
               grid=i % 3 == 0, dots=i % 4 == 0, dense=i % 5 == 0) for i in range(30)]
cases += [bench(rng, 300, 0, 40), bench(rng, 300, 40, 0), bench(rng, 3, 30, 30), bench(rng, tf.POINTS + 5, 200, 60)]
wrong = [i for i, c in enumerate(cases) if not same_lists(*c)]
check('1. random strings and obstacles: the pairs are the whole table\'s lists', not wrong, wrong)
check('1. ...of a single point', same_lists(*(a[:1] if k < 2 else a for k, a in enumerate(bench(rng, 5, 30, 30)))))
full = sum(int((whole_table(P, own, D, dn) >= 0).all(1).any()) for P, own, D, _C, dn, _cn in cases if len(D) > tf.KMAX)
check('1. ...among them points with more candidates than a list holds', full > 0, full)
# obstacles whose reach just touches a run's box
P = np.column_stack([np.linspace(0.0, 30.0, 601), np.zeros(601)])
IN, PAST = tf.REACH + 0.2 - 1e-7, tf.REACH + 0.2 + 1e-7       # (a disc of radius 0.2 just within REACH, and just past)
D = np.array([[10.0, IN, 0, 0, 0.2], [20.0, -IN, 0, 0, 0.2], [25.0, PAST, 0, 0, 0.2]])
C = np.array([[5.0, tf.REACH + 0.1 - 1e-7, 2.0, 0.0, 0.1]])
at = (P, np.zeros(601, dtype=int), D, C, np.array([1, 1, 1]), np.array([1]))
i, j, _d = tf._pairs(P, at[1], D, at[4])
check('1. obstacles just within REACH of the strings\' line: found for the points beside them, the one just past it not',
      same_lists(*at) and set(zip(i.tolist(), j.tolist())) >= {(200, 0), (400, 1)} and 2 not in j, sorted(set(j.tolist())))

asked, listed = [0], tf._candidates


def counted(*a):
    asked[0] += len(a[0]) == 1
    return listed(*a)


tf._candidates = counted
wrong = [i for i, c in enumerate(cases) if len(c[2]) + len(c[3]) and not np.array_equal(*pushed(*c, rng))]
check('2. random strings: every point pushed as the tables push it, to the last bit', not wrong, wrong)
# a string through the middle of rows of equal discs that stand too close for it, and of capsules: equally deep in two, pushed apart
asked[0] = 0
wrong = []
for flip in (0, 1, 2, 3):
    x = np.arange(0.0, 6.0, 0.05)
    P = np.column_stack([x, np.zeros(len(x))])[:, ::-1 if flip % 2 else 1]
    row = np.arange(1.0, 5.0, 0.5)
    O = np.array([(a, s * 0.25, 0.0, 0.0, 0.3) for a in row for s in (1, -1)] + [(a + .25, s * 0.2, 0.2, 0.0, 0.3) for a in row for s in (1, -1)])
    if flip % 2:
        O = O[:, [1, 0, 3, 2, 4]]
    O = O[::-1].copy() if flip > 1 else O
    is_disc = O[:, 2] == O[:, 3]
    D, C = O[is_disc], O[~is_disc]
    many = np.column_stack([rng.uniform(20, 30, (40, 2)), np.zeros((40, 2)), np.full(40, 0.2)])     # (far off: the lists are cut to KMAX)
    D, C = np.concatenate([many[:7], D, many[7:]]), np.concatenate([many[:5], C, many[5:]])
    got, want = pushed(P, np.zeros(len(P), int), D, C, np.ones(len(D), int), np.ones(len(C), int), np.random.default_rng(flip))
    if not np.array_equal(got, want):
        wrong.append(flip)
tf._candidates = listed
check('2. ...and where a point stands equally deep in two that push it apart', not wrong, wrong)
check('2. ...which it was asked the list\'s order for', asked[0] > 0, asked[0])


def apart(A, B):
    d = np.hypot(A[:, None, 0] - B[None, :, 0], A[:, None, 1] - B[None, :, 1])
    return max(d.min(1).max(), d.min(0).max())


wrong = []
for k in range(200):
    A = np.cumsum(rng.normal(0, 0.1, (int(rng.integers(1, 90)), 2)), 0)
    how = k % 5
    B = A + rng.normal(0, 0.008, A.shape) if how < 2 else A[::-1] + 0.005 if how == 2 else A[: max(1, len(A) // 2)] if how == 3 else np.repeat(A, 3, 0) + 0.004
    tol = 0.02 if k % 3 else apart(A, B)          # (exactly as far apart as asked: not nearer)
    if bool(tf._still(A, B, tol)) != bool(apart(A, B) < tol):
        wrong.append((k, how))
check('3. two strings are still where the distance between them is under the tolerance', not wrong, wrong)

rnd, wrong, short, clear = random.Random(3), 0, 0, 0


def shortcut_by_all(pts, blocked):
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and blocked(pts[i], pts[j]):
            j = (i + j) // 2 if j - i > 8 else j - 1
        out.append(pts[j])
        i = j
    return out


for west, many in ((0.0, 260), (-9.5, 260), (-9.5, 20), (0.0, 20)):           # (of few a chord meets one or none: that one must be found)
    o = ts.Obstacles()
    for n in range(many):
        x, y = rnd.uniform(west, west + 20), rnd.uniform(west, west + 20)
        if n % 3:
            o.add_disc(x, y, rnd.choice([0.03, 0.2, 0.35, 0.9]), f'P{n}', net=n % 9)
        else:
            o.add_cap((x, y), (x + rnd.uniform(-3, 3), y + rnd.uniform(-3, 3)), rnd.choice([0.1, 0.25]), f'seg:{n}', net=n % 9)
    o.build()
    for model in (o, o.exclude({4}), o.exclude({4}).exclude({2, 7})):
        left = [(True, i) for i in range(len(o.discs)) if i not in getattr(model, '_xd', ())] + [(False, i) for i in range(len(o.caps)) if i not in getattr(model, '_xc', ())]
        blocked = lambda a, b: any(ts.seg_pt_dist(a, b, o.discs[i][:2]) < o.discs[i][2] if d else ts.seg_seg_dist(a, b, *o.caps[i][:2]) < o.caps[i][2]       # noqa: E731
                                   for d, i in left)
        for n in range(500):
            r, t = rnd.choice([0.0, 0.3, 1.0, 4.0, 18.0]), rnd.uniform(0, 7)
            a = rnd.uniform(west, west + 20), rnd.uniform(west, west + 20)
            if n % 2:                   # (one that just grazes a disc)
                x, y, far = o.discs[n % len(o.discs)][:3]
                u, far = rnd.uniform(0, r), rnd.choice([0.97, 1.03]) * far
                a = x - far * np.sin(t) - u * np.cos(t), y + far * np.cos(t) - u * np.sin(t)
            b = a[0] + r * np.cos(t), a[1] + r * np.sin(t)
            it = model.in_way(a, b)
            wrong += (it is not None) != blocked(a, b) or (it is not None and (it not in left or not model.meets(a, b, it)))
            clear += it is None
        for n in range(12):
            p = np.cumsum(np.random.default_rng(n).normal(0.2, 0.3, (40, 2)), 0) + west + 1
            short += ts.shortcut(list(map(tuple, p.tolist())), model) != shortcut_by_all(list(map(tuple, p.tolist())), blocked)
check('4. a chord is clear where no obstacle of all is nearer than its radius', not wrong and clear > 100, (wrong, clear))
check('4. ...and a string is cut short at the same points', not short, short)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
