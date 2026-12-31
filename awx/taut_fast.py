"""taut_fast.py -- the taut-string relaxation, vectorised and convergent.
The relaxation of detect_buses.taut_paths.

The model is curve shortening on a densified
polyline against discs and capsules, the ends frozen, a shortcut every
so often, with three choices that were measured to matter:

1. CONTACT IS A CONSTRAINT, NOT A COLLISION. A point pushed out of an
   obstacle lands ON its boundary (plus a micron), not 0.01 mm past it.
   The old overshoot made every contact point move by at least 0.01 mm
   every round -- the smoothing pulled it in, the push sent it out --
   so the exit test (total movement below 1e-4 mm per point) never
   fired for a string that touched anything, and every such string ran
   all 400 rounds at a limit cycle. Without the overshoot, smooth-then-
   project is a projected gradient step: the normal part of the
   smoothing is removed by the projection, the tangential part slides
   the point along the boundary, and the displacement goes to zero.

2. A CAPSULE THE STRING CROSSES IS TRANSPARENT. A foreign track the
   string crosses transversally is a dive on a two-layer ribbon (the
   cleanliness check already classifies those as legitimate, assert-
   only); pushing the crossing points sideways every round was the
   other limit cycle. A capsule whose axis is more than ~30 degrees off
   the string's local direction no longer pushes; one the string runs
   along still does.

3. EVERY ROUND IS A FEW NUMPY OPERATIONS over all points and all nearby
   obstacles at once (a Jacobi sweep, diffusion number 1/4, stable),
   coarse to fine: 0.48 mm spacing first, then 0.12 mm.

Same inputs, same kind of answer (the same sector: an explicit step
never moves a point further than a thin obstacle's half-width, so the
string cannot jump across one); the paths differ from the old ones by
the old oscillation's amplitude and by straight instead of wiggled
crossings. Deterministic and translation-invariant.
"""
from __future__ import annotations

import functools
import math
from typing import Tuple

import numpy as np

import topo_strings as ts

Pt = Tuple[float, float]

FREEZE = ts.FREEZE           # no moves this close to an endpoint
STEP = ts.STEP               # fine spacing (mm)
COARSE = 4 * ts.STEP         # coarse spacing (mm)
MARGIN = 2.0                 # candidate obstacles: within this of the string's box (mm)
OUT = 1e-3                   # a projected point sits this far outside the boundary (mm)
CROSS_SIN = 0.5              # |sin(angle)| above which a capsule is a crossing, not a wall
PUSHES = 6                   # projections per round for a point wedged between obstacles


def _near(D, C, P):
    """The candidates whose inflated box meets the string's box + MARGIN."""
    x0, y0 = P.min(0) - MARGIN
    x1, y1 = P.max(0) + MARGIN
    if len(D):
        md = ((D[:, 0] + D[:, 2] >= x0) & (D[:, 0] - D[:, 2] <= x1)
              & (D[:, 1] + D[:, 2] >= y0) & (D[:, 1] - D[:, 2] <= y1))
        Dn = D[md]
    else:
        Dn = D
    if len(C):
        cx0 = np.minimum(C[:, 0], C[:, 0] + C[:, 2]) - C[:, 4]
        cx1 = np.maximum(C[:, 0], C[:, 0] + C[:, 2]) + C[:, 4]
        cy0 = np.minimum(C[:, 1], C[:, 1] + C[:, 3]) - C[:, 4]
        cy1 = np.maximum(C[:, 1], C[:, 1] + C[:, 3]) + C[:, 4]
        mc = (cx1 >= x0) & (cx0 <= x1) & (cy1 >= y0) & (cy0 <= y1)
        Cn = C[mc]
    else:
        Cn = C
    return Dn, Cn


CAP = 0.05        # a point moves at most this per round: below a thin
                  # capsule's radius, so a step can never jump one
REACH = 0.9       # per-point candidate obstacles: within this of the point
                  # when the lists were built (valid while it has moved less
                  # than REACH - the largest inflated radius; rebuilt sooner)
KMAX = 16         # candidates kept per point (the nearest)


class _Near:
    """WHAT MAY PUSH EACH POINT of a batch that stands at `P`: the pairs (point `i`, obstacle) of its `free` points with their candidates
    (_pairs: `discs`, `caps`), by point, its discs before its capsules, and what a round asks of a pair, worked out once for all the rounds
    the lists hold; of the obstacles `O` the first `nd` are discs, capsules of no length. (As tables of KMAX places a point, most of them
    empty, they were gathered and measured anew at every push: half of the time a bus of long lanes took to plan.) `listed(point, disc)`: its
    discs, or capsules, in the order _candidates has them"""

    def __init__(self, P, free, O, nd, discs, caps, listed):
        self.P, self.listed = P, functools.cache(listed)
        i, j, d = (np.concatenate(v) for v in zip(discs, caps))
        k = np.argsort(i, kind='stable')
        k = k[free[i[k]]]
        self.i, self.j, self.d, self.disc = i[k], j[k], d[k], k < len(discs[0])
        self.at = np.searchsorted(self.i, np.arange(len(free) + 1))
        self.x, self.y, self.sx, self.sy, self.r = O[np.where(self.disc, self.j, nd + self.j)].T.copy()
        L2 = self.sx * self.sx + self.sy * self.sy
        L = np.sqrt(np.where(L2 > 0, L2, 1.0))
        self.ux, self.uy = self.sx / L, self.sy / L
        long = L2 > 1e-12                       # (of no length: its one point)
        self.L2, self.tx, self.ty = np.where(long, L2, 1.0), np.where(long, self.sx, 0.0), np.where(long, self.sy, 0.0)
        # (a hair wider than the radii: hardly one pair in fifty stands so near, and those alone are measured)
        self.r2 = np.square(np.maximum(self.r, 0.0) * (1 + 1e-9))

    def pairs_of(self, points):
        """the places of the pairs of `points`, one point's after another's"""
        n = self.at[points + 1] - self.at[points]
        end = np.cumsum(n)
        return np.repeat(self.at[points] - (end - n), n) + np.arange(end[-1])


def _deepest(Q, S, near, k):
    """Of the points of the pairs `k` of `near` those that stand in an obstacle, at `Q`: (the points, how deep each stands in its deepest,
    nx, ny: the way straight out of that). `S`: the strings before any push, whose tangents tell a capsule crossed from one run along. Of two
    equally deep, a disc before a capsule, then the first in the point's list"""
    i, sx, sy = near.i[k], near.sx[k], near.sy[k]
    px, py = Q[0][i] - near.x[k], Q[1][i] - near.y[k]
    t = np.minimum(np.maximum((px * near.tx[k] + py * near.ty[k]) / near.L2[k], 0.0), 1.0)
    ex, ey = px - t * sx, py - t * sy
    h = (ex * ex + ey * ey < near.r2[k]).nonzero()[0]
    k, i, ex, ey = k[h], i[h], ex[h], ey[h]
    tx, ty = S[0][i + 1] - S[0][i - 1], S[1][i + 1] - S[1][i - 1]
    L = np.hypot(tx, ty)
    L[L < 1e-12] = 1.0
    d = np.hypot(ex, ey)
    depth = near.r[k] - d
    h = ((np.abs(tx / L * near.uy[k] - ty / L * near.ux[k]) <= CROSS_SIN) & (depth > 0.0)).nonzero()[0]
    k, i, d, depth = k[h], i[h], d[h], depth[h]
    nx, ny = ex[h], ey[h]
    on = d < 1e-9
    if on.any():                # (on its very middle: off a disc along x, off a capsule square to it)
        nx = np.where(on, np.where(near.disc[k], 1.0, -near.uy[k]), nx)
        ny = np.where(on, np.where(near.disc[k], 0.0, near.ux[k]), ny)
        d[on] = 1.0
    nx, ny = nx / d, ny / d
    if (i[1:] == i[:-1]).any():
        o = np.lexsort((-depth, i))             # (the pairs' own order where two are equal)
        first = np.flatnonzero(np.diff(i[o], prepend=-1))
        for f in np.flatnonzero(np.diff(depth[o]) == 0):
            top = np.searchsorted(first, f, 'right') - 1
            a, b = o[first[top]], o[f + 1]
            if i[a] == i[b] and depth[a] == depth[b] and near.disc[k[a]] == near.disc[k[b]] and (nx[a], ny[a]) != (nx[b], ny[b]):
                listed = near.listed(int(i[a]), near.disc[k[a]])
                if listed.index(near.j[k[b]]) < listed.index(near.j[k[a]]):
                    o[first[top]], o[f + 1] = b, a
        o = o[first]
        i, depth, nx, ny = i[o], depth[o], nx[o], ny[o]
    return i, depth, nx, ny


def _simplify(P, tol=2e-4):
    """Douglas-Peucker: the vertices of P that matter at `tol`. A relaxed
    string is straight between its contacts, and the chord along a
    straight run is the run itself, so the shortcut need not test it;
    this is what turned the shortcut from 64,000 clearance tests into a
    few hundred (profile, 2026-09-08)."""
    n = len(P)
    if n < 3:
        return P
    keep = np.zeros(n, dtype=bool)
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        ax, ay = P[a]
        bx, by = P[b]
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        seg = P[a + 1:b]
        if L < 1e-12:
            d = np.hypot(seg[:, 0] - ax, seg[:, 1] - ay)
        else:
            d = np.abs((seg[:, 0] - ax) * dy - (seg[:, 1] - ay) * dx) / L
        k = int(d.argmax())
        if d[k] > tol:
            m = a + 1 + k
            keep[m] = True
            stack.append((a, m))
            stack.append((m, b))
    return P[keep]


def _resample(P, obs, step):
    return np.array(ts.densify(ts.shortcut([tuple(p) for p in _simplify(P)], obs), step), dtype=float)


# (_still) the points of two strings asked of each other at once, at most: on a probe board with an OPEN net's ends a
# string diverged to tens of thousands of points, and the whole |A| x |B| table of one asked for 26 GB (measured
# 2026-09-18: a braid.py at 26 GB, all in swap, while `ps rss` read 0.1 GB).
HD_CELLS = 2_000_000
# ...and a string that has grown past MAX_STRING_PTS points is a relaxation
# that has DIVERGED (a taut string between two ends on this board is a few
# hundred points at STEP); it is frozen where it stands rather than fed
# back into the next block. Said so on stderr, once per string.
MAX_STRING_PTS = 5_000       # a lane between two arrays is a few hundred points at STEP; 27,715 was the runaway


def _still(A, B, tol):
    """whether each of the two strings' points stands within `tol` of a point of the other: their Hausdorff distance under it. A point
    is asked of those at about its own place along the other string first, and of all of them only where none of those is near"""
    def near(X, Y):
        at = np.rint(np.arange(len(X)) * ((len(Y) - 1) / max(1, len(X) - 1))).astype(int)
        k = np.clip(at[:, None] + np.arange(-8, 9), 0, len(Y) - 1)
        left = np.flatnonzero(~(np.hypot(X[:, None, 0] - Y[k, 0], X[:, None, 1] - Y[k, 1]) < tol).any(1))
        rows = 1
        while len(left):
            some, left = left[:rows], left[rows:]
            if not (np.hypot(X[some, None, 0] - Y[None, :, 0], X[some, None, 1] - Y[None, :, 1]) < tol).any(1).all():
                return False
            rows = min(2 * rows, max(1, HD_CELLS // len(Y)))
        return True
    return near(A, B) and near(B, A)


BLOCK = 25        # rounds between shortcut-and-densify resamples, as before


RUN = 32          # (_pairs) points asked together: a run of the points' array, neighbours on a string
POINTS = 128 * RUN  # ...and the most whose arrays are made at once: all of a batch's were megabytes each, every time another size, and what
                  # is freed of such a process goes on holding (held.py): one bus's strings held 4 GB with 0.1 in use


def _off(P, i, O, j):
    """the way (dx, dy) to each point P[i] from the obstacle O[j]'s middle line, and the obstacle's radius (x, y, sx, sy, r: a capsule, a disc
    one of no length)"""
    ax, ay, sx, sy, r = (O[:, k][j] for k in range(5))
    L2 = sx * sx + sy * sy
    L2 = np.where(L2 > 1e-12, L2, 1.0)
    px, py = P[i, 0] - ax, P[i, 1] - ay
    t = np.minimum(np.maximum((px * sx + py * sy) / L2, 0.0), 1.0)
    return px - t * sx, py - t * sy, r


def _nearest(n, j, t):
    """of the `n` obstacles, of which the `j` are `t` off and none other near, the KMAX nearest as _candidates has them: a tie between two goes
    by where they stand in the table's row"""
    row = np.full(n, np.inf)
    row[j] = t
    return np.argpartition(row, KMAX - 1)[:KMAX]


def _candidates(P, own, O, onet):
    """Per point, the nearest obstacles within REACH that are not the
    point's own net, as a padded (M, KMAX) index array (-1 = none)"""
    m, n = len(P), len(O)
    dx, dy, r = _off(P, np.repeat(np.arange(m), n), O, np.tile(np.arange(n), m))
    t = (np.hypot(dx, dy) - r).reshape(m, n)
    t = np.where((t <= REACH) & (onet[None] != own[:, None]), t, np.inf)
    o = np.argpartition(t, KMAX - 1, axis=1)[:, :KMAX] if n > KMAX else np.argsort(t, axis=1)
    return np.where(np.take_along_axis(t, o, 1) < np.inf, o, -1)


def _pairs(P, own, O, onet):
    """_candidates as pairs (points, obstacles, how far the point stands off the obstacle), by point and then by obstacle. A point within REACH
    of an obstacle stands in the obstacle's box grown by it: only the obstacles whose grown box meets a RUN of points' are asked of its points,
    and of a point with more than KMAX its nearest KMAX are taken"""
    ends = np.stack([O[:, :2], O[:, :2] + O[:, 2:4]])
    grown = (O[:, 4] + REACH + 1e-6)[:, None]          # (a hair wider: the distance decides)
    lo, hi = (ends.min(0) - grown).T, (ends.max(0) + grown).T
    out = []
    for a in range(0, len(P), POINTS):
        first = np.arange(a, min(len(P), a + POINTS), RUN)
        low, high = (f.reduceat(P[a:a + POINTS], first - a).T[:, :, None] for f in (np.minimum, np.maximum))
        run, j = np.nonzero((lo[0] <= high[0]) & (hi[0] >= low[0]) & (lo[1] <= high[1]) & (hi[1] >= low[1]))
        i, j = (first[run][:, None] + np.arange(RUN)).ravel(), np.repeat(j, RUN)
        ok = i < len(P)                                 # (the last run is shorter)
        i, j = i[ok], j[ok]
        dx, dy, r = _off(P, i, O, j)
        ok = np.flatnonzero((dx * dx + dy * dy <= np.square((r + REACH) * (1 + 1e-9))) & (onet[j] != own[i]))
        i, j, d = i[ok], j[ok], np.hypot(dx[ok], dy[ok]) - r[ok]
        ok = np.flatnonzero(d <= REACH)
        ok = ok[np.argsort(i[ok] * len(O) + j[ok], kind='stable')]
        i, j, d = i[ok], j[ok], d[ok]
        full = np.flatnonzero((np.bincount(i, minlength=1) > KMAX)[i])
        if len(full):               # (of these points the nearest KMAX)
            o = full[np.lexsort((d[full], i[full]))]
            at = np.flatnonzero(np.diff(i[o], prepend=-1))
            n = np.diff(at, append=len(o))
            keep = np.ones(len(i), bool)
            keep[o[np.arange(len(o)) - np.repeat(at, n) >= KMAX]] = False
            for k in np.flatnonzero(d[o[at + KMAX - 1]] == d[o[at + KMAX]]):        # (two as near, one in and one not)
                mine = o[at[k]:at[k] + n[k]]
                keep[mine] = np.isin(j[mine], _nearest(len(O), j[mine], d[mine]))
            i, j, d = i[keep], j[keep], d[keep]
        out.append((i, j, d))
    return tuple(np.concatenate(v) for v in zip(*out))


class _Batch:
    """Every active string's points in one array (rows x, y)."""

    def __init__(self, polys, ends, nids):
        lens = [len(p) for p in polys]
        self.off = np.concatenate([[0], np.cumsum(lens)])
        self.P = np.concatenate([np.asarray(p, dtype=float) for p in polys]).T.copy()
        self.own = np.repeat(np.array(nids, dtype=int), lens)
        self.free = np.ones(self.off[-1], dtype=bool)
        self.free[self.off[:-1]] = self.free[self.off[1:] - 1] = False
        for x, y in np.array(ends, dtype=float).transpose(1, 2, 0):         # (the strings' first ends, then their last)
            self.free &= np.hypot(self.P[0] - np.repeat(x, lens), self.P[1] - np.repeat(y, lens)) >= FREEZE

    def near(self, D, C, dnet, cnet):
        """what may push its points free to move, where they stand (_Near)"""
        P, own, D = self.P.T, self.own, np.column_stack([D[:, :2], np.zeros((len(D), 2)), D[:, 2]])
        return _Near(self.P, self.free, np.concatenate([D, C]), len(D), _pairs(P, own, D, dnet), _pairs(P, own, C, cnet),
                     lambda i, disc: _candidates(P[i:i + 1], own[i:i + 1], *((D, dnet) if disc else (C, cnet)))[0].tolist())

    def split(self):
        return [self.P[:, self.off[s]:self.off[s + 1]].T for s in range(len(self.off) - 1)]


def _push(Q, near):
    """the points `Q` pushed, in place, out of what they stand in (`near`), PUSHES times at most where they come to stand in another"""
    S, (dx, dy) = Q.copy(), Q - near.P
    # (a point stands in no obstacle it was farther off, where the lists were made, than it has moved since)
    k = (near.d < np.sqrt(dx * dx + dy * dy)[near.i] + 1e-9).nonzero()[0]
    for _k in range(PUSHES):
        some, depth, nx, ny = _deepest(Q, S, near, k)
        if not len(some):
            break
        Q[0][some] += nx * (depth + OUT)
        Q[1][some] += ny * (depth + OUT)
        k = near.pairs_of(some)


def _round_b(B, near):
    """One Jacobi round with the trust region, then the projection, over
    the whole batch. Returns what each point moved by, rows dx, dy."""
    P = B.P
    d = 0.5 * P[:, 1:-1] + 0.25 * (P[:, :-2] + P[:, 2:]) - P[:, 1:-1]
    far = (d[0] * d[0] + d[1] * d[1] > (CAP * (1 - 1e-9)) ** 2).nonzero()[0]
    if len(far):
        mag = np.hypot(d[0][far], d[1][far])
        d[:, far] *= np.where(mag > CAP, CAP / mag, 1.0)
    Q = P.copy()
    np.add(P[:, 1:-1], d, out=Q[:, 1:-1], where=B.free[1:-1])
    _push(Q, near)
    B.P = Q
    return Q - P


def _longest(d):
    """the length of the longest of `d` (rows dx, dy): only those whose squares say they may be it are measured"""
    s = d[0] * d[0] + d[1] * d[1]
    k = s >= s.max() * (1 - 1e-9)
    return np.hypot(d[0][k], d[1][k]).max()


def _chord(end, step):
    """a string's CHORD between its two ends, at `step`: what a string that is no taut path is taken as (a string
    several chords long is wedged between overlapping pushes, not taut round anything)"""
    return np.array(ts.densify([tuple(end[0]), tuple(end[1])], step), dtype=float)


def _level_many(polys, ends, nids, obss, D, C, dnet, cnet, rounds, tol_h, step, frozen=()):
    """One spacing level for every string at once. Strings drop out of
    the batch as they converge. Returns (polys, rounds used per string, the
    strings that DIVERGED here -- each taken as its chord). `frozen`: the
    strings an earlier level found diverged, kept as they are."""
    n = len(polys)
    done = [None] * n
    used = [0] * n
    prev = [None] * n
    for s in frozen:
        done[s] = polys[s]
    active = [s for s in range(n) if s not in set(frozen)]
    cur = list(polys)
    diverged_ = set()
    while active:
        B = _Batch([cur[s] for s in active], [ends[s] for s in active], [nids[s] for s in active])
        near, anchor = B.near(D, C, dnet, cnet), B.P
        for _it in range(BLOCK):
            moved = _round_b(B, near)
            for k, s in enumerate(active):
                used[s] += 1
            if _longest(B.P - anchor) > 0.5:
                near, anchor = B.near(D, C, dnet, cnet), B.P
            if _longest(moved) < 1e-6:
                break      # nothing touched anything: straight, and done
        parts = B.split()
        nxt_active = []
        for k, s in enumerate(active):
            R = _resample(parts[k], obss[s], step)
            diverged = len(R) > MAX_STRING_PTS
            if diverged:
                # (taken as its CHORD, and relaxed no more: frozen where it stood, a string folded among overlapping
                # pushes thousands of points long was densified four times over, relaxed again at the fine level and
                # handed on as the lane's taut path -- 150 mm for a 20 mm chord)
                import sys as _sys
                print(f'  taut: string {s} DIVERGED ({len(R)} points at step {step}) -- its chord taken',
                      file=_sys.stderr, flush=True)
                R = _chord(ends[s], step)
                diverged_.add(s)
            settled = diverged \
                or (prev[s] is not None and len(prev[s]) and _still(R, prev[s], tol_h)) \
                or (used[s] >= rounds) or (_longest(moved[:, B.off[k]:B.off[k + 1]]) < 1e-6)
            prev[s] = R
            cur[s] = R
            if settled:
                done[s] = R
            else:
                nxt_active.append(s)
        active = nxt_active
    return [done[s] if done[s] is not None else cur[s] for s in range(n)], used, diverged_


def pad_discs(caps, cnets):
    """[(x, y, r, name, net)]: each pad a model draws as capsules (braid._build_obstacles: a rect or an oval; every
    capsule but a track's 'seg:NET') as the one disc round them all -- a rect's its half diagonal, an oval's its half
    length, each grown by the capsules' margin"""
    pads = {}
    for (a, b, r, n_), net in zip(caps, cnets):
        if not str(n_).startswith('seg:'):
            pads.setdefault((n_, net), []).append((a, b, r))
    out = []
    for (n_, net), cs in pads.items():
        xs = [q[0] for a, b, _r in cs for q in (a, b)]
        ys = [q[1] for a, b, _r in cs for q in (a, b)]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        out.append((cx, cy, max(max(math.hypot(a[0] - cx, a[1] - cy), math.hypot(b[0] - cx, b[1] - cy)) + r
                                for a, b, r in cs), n_, net))
    return out


def _string_model(base, skip_d=frozenset(), skip_c=frozenset()):
    """(D, disc nets, C, capsule nets) as the strings see a model: its discs, its TRACKS' capsules ('seg:NET'), and
    each pad drawn as capsules (braid._build_obstacles: a rect or an oval) as the one disc round them all. A string is
    pushed off a disc from its centre but off a capsule along the capsule's normal, and where it crosses the capsule that
    normal runs along the string: a crossed track is a dive (transparent, below), a crossed pad would be let through.
    `skip_d` / `skip_c`: the discs and capsules (by index) left out -- the base's own exclusions (relax_many)"""
    discs = [(x, y, r) for i, (x, y, r, _n) in enumerate(base.discs) if i not in skip_d]
    dnets = [n for i, n in enumerate(base.dnets) if i not in skip_d]
    kept = [(c, n) for i, (c, n) in enumerate(zip(base.caps, base.cnets)) if i not in skip_c]
    caps = [(a[0], a[1], b[0] - a[0], b[1] - a[1], r) for (a, b, r, n_), _net in kept if str(n_).startswith('seg:')]
    cnets = [net for (_a, _b, _r, n_), net in kept if str(n_).startswith('seg:')]
    for x, y, r, _n, net in pad_discs([c for c, _n in kept], [n for _c, n in kept]):
        discs.append((x, y, r))
        dnets.append(net)
    return (np.array(discs, dtype=float).reshape(-1, 3), np.array([(-1 if v is None else v) for v in dnets], dtype=int),
            np.array(caps, dtype=float).reshape(-1, 5), np.array([(-1 if v is None else v) for v in cnets], dtype=int))


def relax_many(items, rounds: int = 400, start=None):
    """[(src, dst, obs)] -> [(points, rounds used)], every string relaxed
    together. The models must derive from one base (they share their
    disc and capsule lists); each string's own net is masked out."""
    if not items:
        return []
    base = items[0][2]
    ends = [(src, dst) for (src, dst, _o) in items]
    obss = [o for (_s, _d, o) in items]
    nids = [_own_net(o) for o in obss]
    # (what every model leaves out but no string's own net is its BASE's own exclusion: a base derived from the board's
    # full model (braid.build_obstacles) shares the full lists with those items marked out, where a base built without
    # them never held them -- left out here, the strings see the model a direct build gives, item for item and in its
    # order; each string's own net is masked below)
    # (a batch of one net's models keeps that net's own items in, masked as ever: what they share is theirs too)
    own_ = set(nids) if len(set(nids)) == 1 else set()
    skip_d = {i for i in set.intersection(*(set(getattr(o, '_xd', ())) for o in obss)) if base.dnets[i] not in own_}
    skip_c = {i for i in set.intersection(*(set(getattr(o, '_xc', ())) for o in obss)) if base.cnets[i] not in own_}
    D, dnet, C, cnet = _string_model(base, skip_d, skip_c)
    # `start`: a polyline per item to relax from instead of the chord (the
    # exact solver's string, to be polished where its contacts did not settle)
    polys = [np.array(ts.densify(list(start[k]) if start and start[k] is not None else [src, dst], COARSE), dtype=float)
             for k, (src, dst, _o) in enumerate(items)]
    polys, u1, div1 = _level_many(polys, ends, nids, obss, D, C, dnet, cnet, rounds, 0.02, COARSE)
    polys = [np.array(ts.densify([tuple(p) for p in P], STEP), dtype=float) for P in polys]
    polys, u2, div2 = _level_many(polys, ends, nids, obss, D, C, dnet, cnet, rounds, 0.02, STEP, frozen=div1)
    out = []
    for s, P in enumerate(polys):
        # (no taut path -- diverged at either level, or several chords long: its chord, unpushed)
        chord_ = math.hypot(ends[s][1][0] - ends[s][0][0], ends[s][1][1] - ends[s][0][1])
        if s in div1 or s in div2 or float(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])).sum()) > 3.0 * chord_ + 10.0:
            out.append(([tuple(map(float, q)) for q in _chord(ends[s], STEP)], u1[s] + u2[s]))
            continue
        R = _resample(P, obss[s], STEP)
        B = _Batch([R], [ends[s]], [nids[s]])
        _push(B.P, B.near(D, C, dnet, cnet))
        out.append((list(zip(*B.P.tolist())), u1[s] + u2[s]))
    return out


def _own_net(obs):
    """The net a derived model excludes: the one whose items are in the
    base lists but in none of its cells."""
    xd = getattr(obs, '_xd', None)
    if xd:
        for i in xd:
            if obs.dnets[i] is not None:
                return int(obs.dnets[i])
    xc = getattr(obs, '_xc', None)
    if xc:
        for i in xc:
            if obs.cnets[i] is not None:
                return int(obs.cnets[i])
    return -2
