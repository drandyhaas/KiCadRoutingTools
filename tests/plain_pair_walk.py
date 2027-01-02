"""plain_pair_walk.py -- two legs of a pair side by side on a lattice, in plain numpy a table at a time: what the compiled walk (rust_router/src/pair_walk.rs, asked through awx/one_pairs.Walk)
is held against. Every sum is made in the order that one makes it in, so the two are the same to the last digit. And the way of the two to one place (rust_router/src/pair_place.rs, Walk.place) by
tables settled anew for the question, the whole lattice's (place)."""
import types

import numpy as np

SHUT, WAYS = 1e5, ((1, 0), (-1, 0), (0, 1), (0, -1))


def off(x, a, b):
    """table x [i, j] read at (i + a, j + b), SHUT where that is no point"""
    out, (ni, nj) = np.full(x.shape, SHUT), x.shape
    out[max(-a, 0):ni - max(a, 0), max(-b, 0):nj - max(b, 0)] = x[max(a, 0):ni - max(-a, 0), max(b, 0):nj - max(-b, 0)]
    return out


def summed(x, at, y, to):
    """x read `at` off + y read `to` off, SHUT where either is no point"""
    a, b = off(x, *at), off(y, *to)
    yes = off(np.zeros(x.shape), *at) + off(np.zeros(x.shape), *to) == 0
    return np.where(yes, a + b, SHUT)


def settle(W, one, two, r, hands=(1, -1)):
    """{hand: (D, first, along, turns)} on row r: D [offset] [i, j] the least the two legs cost together, P there and N its offset from it; `first` where they stand beside each other first; `along` [offset]
    [(way, what the step to each point costs)], `turns` [(offset before, after, where P stood before, from here, what it costs, P's steps, N's)]: what D is made of"""
    s, shape, here = W.s, (W.s.ni, W.s.nj), (0, 0)
    P, N = ([s.into[k][r] + q.T[r].reshape(shape) + (0.0 if q.E is None else q.E[0][k][r].reshape(shape)) for k in range(4)] for q in (one, two))
    dP, dN = (q.D[r].reshape(shape) for q in (one, two))

    def least(x, y, at, more=0.0, unfit=None):
        z = summed(x, here, y, at)
        z = np.minimum(z + more if more else z, SHUT)
        return z if unfit is None else np.where(unfit, SHUT, z)

    def steps(X, k, n):
        """the last n steps of a leg by way k, by where it ends them"""
        x, (a, b) = X[k], WAYS[k]
        for t in range(1, n):
            x = summed(x, here, X[k], (-t * a, -t * b))
        return x
    first = [least(dP, dN, o, 0.0, unfit) if ok else np.full(shape, SHUT) for o, ok, unfit in zip(W.off, W.ok, W.unfit)]
    left = lambda k, o: WAYS[k][0] * o[1] - WAYS[k][1] * o[0]            # noqa: E731  (over 0: N is on the left of way k)
    sides = [(2, 3) if o[1] == 0 else (0, 1) for o in W.off]
    out = {}
    for g in hands:
        h = g * W.turned
        along = [[(k, least(P[k], N[k], o, 2 * by)) for k in ks if left(k, o) * h > 0] for o, by, ks in zip(W.off, W.by, sides)]
        turns = []
        for q, ((u, v), ks) in enumerate(zip(W.off, sides)):
            n, w, m = abs(u) + abs(v), WAYS.index((np.sign(u), np.sign(v))), sum(map(abs, W.off[2 if v == 0 else 0]))
            for k in ks if W.ok[q] else ():
                a, b = WAYS[k]
                if left(k, (u, v)) * h <= 0:
                    continue
                # (toward N: N stands, P goes past it and round behind; away from it: P stands, N goes round)
                q2 = W.off.index((-m * a, -m * b))
                if W.ok[q2]:
                    c = summed(steps(P, w, n), here, steps(P, k, m), (-u, -v)) + (m + n) * max(W.by[q], W.by[q2])
                    turns.append((q, q2, (-u - m * a, -v - m * b), np.where(W.unfit[q2], SHUT, c), ((k, m), (w, n)), ()))
                q2 = W.off.index((m * a, m * b))
                if W.ok[q2]:
                    c = summed(steps(N, w ^ 1, n), (m * a, m * b), steps(N, k, m), (u + m * a, v + m * b)) + (m + n) * max(W.by[q], W.by[q2])
                    turns.append((q, q2, (0, 0), np.where(W.unfit[q2], SHUT, c), (), ((k, m), (w ^ 1, n))))
        out[g] = walked(W, first, along, turns), first, along, turns
    return out


def walked(W, first, along, turns):
    """[offset] [i, j] the least from `first` on, the offset with the least of what is new walked on from first"""
    D, todo = [d.copy() for d in first], {q: float(first[q].min()) for q in range(4) if W.ok[q]}
    while todo:
        q = min(todo, key=todo.get)
        todo.pop(q)
        for k, c in along[q]:
            ax, turned = (0 if WAYS[k][0] else 1), slice(None, None, sum(WAYS[k]))
            at = (turned, slice(None)) if ax == 0 else (slice(None), turned)
            c = c[at].copy()
            c[(slice(None),) * ax + (0,)] = 0.0
            c, d = np.cumsum(c, axis=ax), D[q][at]
            d[...] = np.minimum(d, np.minimum.accumulate(d - c, axis=ax) + c)
        for q0, q2, at, c, _p, _n in turns:
            if q0 == q:
                d = np.minimum(D[q2], off(D[q], *at) + c)
                new = D[q2] - d >= 1e-6
                if new.any():
                    todo[q2] = min(todo.get(q2, SHUT), float(d[new].min()))
                D[q2] = d
    return D


def back(W, told, q, c):
    """(P's points, N's) [c] of the stretch they walk together to P at c, offset q, and what of its price is for walking it too far apart: traced by the tables `told` (settle's, of one hand)"""
    (D, first, along, turns), nj, last = told, W.s.nj, None
    i, j = divmod(int(c), nj)
    P, N, far = [(i, j)], [(i + W.off[q][0], j + W.off[q][1])], float(W.far[q])
    while D[q][i, j] < first[q][i, j] - 1e-6:
        def came(q0, a, b, cost):
            return 0 <= a < W.s.ni and 0 <= b < nj and D[q0][a, b] < SHUT / 2 and abs(float(D[q0][a, b] + cost[i, j]) - float(D[q][i, j])) < 1e-5      # noqa: B023
        got = next(((q, i - WAYS[k][0], j - WAYS[k][1], [(k, 1)], [(k, 1)], k) for k, cost in sorted(along[q], key=lambda t: t[0] != last) if came(q, i - WAYS[k][0], j - WAYS[k][1], cost)), None)     # noqa: B023
        q0, i, j, by_p, by_n, last = got or next((q0, i + at[0], j + at[1], p, n, None) for q0, q2, at, cost, p, n in turns if q2 == q and came(q0, i + at[0], j + at[1], cost))
        far += max(W.by[q], W.by[q0]) * sum(n for _k, n in (*by_p, *by_n))
        q = q0
        for L, steps in ((P, by_p), (N, by_n)):
            for k, n in reversed(steps):
                for _t in range(n):
                    L.append((L[-1][0] - WAYS[k][0], L[-1][1] - WAYS[k][1]))
    return [a * nj + b for a, b in P[::-1]], [a * nj + b for a, b in N[::-1]], far


def place(W, legs, r, h, i):
    """Walk.place's answer, by tables: each leg's ways settled over its two rows with what is shut to it shut, the two together from them, and the way traced back; None where there is none"""
    s, go, its, q = W.s, W.s.go if W.leg_go is None else W.leg_go, [], int(W.rim[h][0][i])
    for L, begins, stands, shut, *_least in legs:
        T, A, V, at = L.T.copy(), L.alone.copy(), L.V.copy(), r if stands else 0
        if shut is not None:
            for X in (T, A):
                X.reshape(-1)[[c for c in shut[0].tolist() if c < X.size]] += SHUT
            V[shut[1]] += SHUT
        D, d = np.full(T.shape, SHUT), np.full((1, s.ni, s.nj), SHUT)
        for c, x in begins:
            d[0, c // s.nj, c % s.nj] = min(x, SHUT)
        D[at] = s._relax(d, A.reshape(-1, s.ni, s.nj), slice(at, at + 1), L.E, go).reshape(-1)
        if at != r:
            d = np.minimum(D[0] + V, SHUT).reshape(1, s.ni, s.nj)
            d[:, 0, :] = d[:, -1, :] = d[:, :, 0] = d[:, :, -1] = SHUT
            D[r] = s._relax(d, A.reshape(-1, s.ni, s.nj), slice(r, r + 1), L.E, go).reshape(-1)
        its.append(types.SimpleNamespace(T=T, E=L.E, D=D, A=A, V=V, begins=dict(begins), at=at))
    told, c = settle(W, *its, r, (h,))[h], int(W.edge[i])
    x = float(told[0][q].reshape(-1)[c])
    if x >= SHUT / 2:
        return None
    *beside, far = back(W, told, q, c)

    def alone(o, c):
        """as Side.trace and Side.back go: a via where one leads here, straight on, then the ways in their order"""
        row, pts, via, last, D = r, [(r, c)], None, None, o.D
        while not (row == o.at and c in o.begins and D[row, c] >= o.begins[c] - 1e-6):
            (i, j), got = divmod(c, s.nj), None
            for k in ([last] if last is not None else []) + [k for k in range(4) if k != last]:
                a, b = i - WAYS[k][0], j - WAYS[k][1]
                if 0 <= a < s.ni and 0 <= b < s.nj and D[row, a * s.nj + b] < SHUT / 2 \
                        and abs(D[row, a * s.nj + b] + go[k, row, a, b] + o.A[row, c] + (o.E[0][k][row, c] if o.E is not None else 0.0) - D[row, c]) < 1e-5:
                    got = row, a * s.nj + b, k
                    break
            if row != o.at and 0 < i < s.ni - 1 and 0 < j < s.nj - 1 and D[0, c] + o.V[c] <= D[row, c] + 1e-5:
                got, via = (0, c, None), c
            row, c, last = got
            pts.append((row, c))
        return pts[::-1], via
    return x, [alone(o, p[0]) for o, p in zip(its, beside)], beside, far
