"""lane_ways.py -- THE WAY A LANE HAS BETWEEN TWO PARTS OF A BUS ON A LAYER, past what stands there on the board: the shortest one its
middle may take by the one reading of that (round_room.Beside: each thing by its own shape, at a lane's bar), and how long it is;
none where there is none. Held straight, a lane's way led across three resistors on the layer they stand on: the search laid it
there for nothing more than the two vias it saved, and the lanes' route found no gap for it.

  Ways      the board between the parts of a bus, layer by layer: once a bus
  Between   the ways from every point of one row (a source's edge) to every point of another (a part's edge), on every layer:
              free     past everything, and through another part's lattice where that part leaves the layer open: what the lanes' route
                       draws. Its copper there is in the way of that part's own lanes and vias, and theirs in its: the caller's to ask
              round    the same, round every other part's lattice
  passages  where no more than a few lanes fit between two things that stand, and how many: whoever's way leads through one stands in it;
            and the gap between two of the parts themselves, place by place along it

A way turns only at the corners of what it goes round: a point every 30 or 45 degrees round each corner, a lane's bar off it."""
import hashlib
import math
import os
import shutil

import numpy as np

import bus_events
from held import fixed

NONE = 1e8          # (longer: no way)
FAR = 0.3           # (a thing farther off than this is not looked for at a point: Beside.spare)
SLACK = 0.01        # (mm the field, a value every STEP, may read wrong beside a thing: nearer than that Beside itself is asked)
HAIR = 0.001        # (mm short of its bar no lane is refused for)
KEPT = [None, 0, 1]     # (a folder for `pieces`, or None: nothing kept; this process's place among how many that read the same board at once)


def pieces(key, n, work):
    """[work(i)] for i below n, arrays that depend on nothing but `key` (bytes) and i -- each worked out by whoever comes to it first. Several processes that need
    them all at once begin each at another part of them, go once round, and find there what the others have done: nobody waits for anybody"""
    folder, turn, many = KEPT
    if folder is None:
        return [work(i) for i in range(n)]
    name = os.path.join(folder, hashlib.md5(key).hexdigest())
    got = {}
    for i in bus_events.ticking([(q + n * turn // many) % n for q in range(n)]):
        f = f'{name}.{i}.npy'
        if not os.path.exists(f):
            got[i] = work(i)
            part = f'{f}.{os.getpid()}'
            with open(part, 'wb') as h:
                np.save(h, got[i])
            os.replace(part, f)
    return [got[i] if i in got else np.load(f'{name}.{i}.npy') for i in range(n)]


def forget():
    """nothing kept any more, and the folder gone"""
    if KEPT[0] is not None:
        shutil.rmtree(KEPT[0], ignore_errors=True)
    KEPT[:] = None, 0, 1


def nearest(P, Q, reach):
    """(how far the nearest two of the points `P` and `Q` stand apart, the place of each: of several so near the first of P, and its first of Q); (inf, 0, 0)
    where none come within `reach`. Every point with every other is a table of both their numbers: two finished lanes of a neighbouring bus, outlined a tenth
    of a millimetre at a time, were a hundred million pairs. Only what lies within reach of the other's box is asked, and of a large rest each point's nearest"""
    def by(U, V):
        return np.flatnonzero(np.hypot(*np.maximum(np.maximum(V.min(0) - U, U - V.max(0)), 0.0).T) <= reach + 1e-9)
    p, q = by(P, Q), by(Q, P)
    if not len(p) or not len(q):
        return math.inf, 0, 0
    U, V = P[p], Q[q]
    if len(U) * len(V) <= 1 << 18:
        d = np.hypot(U[:, None, 0] - V[None, :, 0], U[:, None, 1] - V[None, :, 1])
        a, b = divmod(int(d.argmin()), d.shape[1])
        return float(d[a, b]), int(p[a]), int(q[b])
    from scipy.spatial import cKDTree
    tree = cKDTree(V)
    d = tree.query(U)[0]
    at = np.flatnonzero(d <= d.min() + 1e-9)
    its = tree.query_ball_point(U[at], d.min() + 2e-9, return_sorted=True)
    a, b = np.repeat(at, [len(t) for t in its]), np.concatenate([np.asarray(t, np.int64) for t in its])
    e = np.hypot(U[a, 0] - V[b, 0], U[a, 1] - V[b, 1])
    k = int(e.argmin())
    return float(e[k]), int(p[a[k]]), int(q[b[k]])


class Ways:
    """`beside` everything that stands but the bus's own parts and nets; `boxes` {part: its lattice's box (x0, y0, x1, y1)}, `body` {part:
    the box of its pads}, `own` {part: the layers those stand on}, `shut` the
    parts no way ever passes through (the source), `lanes` how many lanes wide all that is laid is: a gap between two parts that holds them all
    is no passage"""
    STEP, MARGIN = 0.1, 3.0

    def __init__(self, beside, boxes, body, own, shut=(), lanes=0.0):
        self.shut, self.lanes = tuple(shut), lanes
        self.beside, self.boxes, self.body, self.own, self.layers = beside, dict(boxes), dict(body), dict(own), beside.layers
        b = np.array(list(self.boxes.values()))
        self.lo, self.hi = b[:, :2].min(0) - self.MARGIN, b[:, 2:].max(0) + self.MARGIN
        self.n = np.ceil((self.hi - self.lo) / self.STEP).astype(int) + 1
        gx, gy = (self.lo[k] + self.STEP * np.arange(self.n[k]) for k in (0, 1))
        self.key = beside.key() + np.concatenate([gx, gy]).tobytes()

        def rows(i):
            q = np.stack(np.meshgrid(gx[16 * i:16 * i + 16], gy, indexing='ij'), -1)
            return np.minimum(beside.spare(q.reshape(-1, 2))[0], FAR).reshape(*q.shape[:2], -1).astype(np.float32)
        self.F, = fixed(np.concatenate(pieces(b'field' + self.key, (len(gx) + 15) // 16, rows)))
        # (the layers nothing tells apart are read once: the inner ones, as a rule)
        self.like = {}
        for i, L in enumerate(self.layers):
            self.like[L] = next((k for k in self.like.values() if np.array_equal(self.F[..., k], self.F[..., i])), i)
        self._nodes, self._seen, self._passages, self._rings, self._boxed, self._flat = {}, {}, {}, {}, {}, {}
        self.named = {}             # (one_sides.Passing's names for the passages, the same for every bus)

    # ---- what a way may turn at
    def nodes(self, k):
        """[(x, y)] on layer k: round the corners of everything that stands there, and of the parts' boxes"""
        if k not in self._nodes:
            B, pts = self.beside, []

            def ring(at, r, n, turn=0.0):
                a = turn + np.arange(n) * 2 * math.pi / n
                pts.append((np.asarray(at, float).reshape(-1, 1, 2) + (r / math.cos(math.pi / n) + 1e-3) * np.stack([np.cos(a), np.sin(a)], -1)[None]).reshape(-1, 2))
            for at, r, off, turn in B.cores(k):
                ring(at, r + off, *((12,) if len(at) == 1 else (8, turn)))
            for area, off, on, _n in B.areas:
                if on[k]:
                    at = [area.a[0]]
                    for p in area.a[1:]:
                        if np.hypot(*(p - at[-1])) > 0.3:
                            at.append(p)
                    ring(at, off, 8)
            for ref, b in list(self.boxes.items()) + list(self.body.items()):
                for g in (0.0, B.bar):
                    x0, y0, x1, y1 = self.grown(b, g + 1e-3)
                    pts.append(np.array([(x0, y0), (x0, y1), (x1, y0), (x1, y1)]))
            p = np.concatenate(pts)
            p = p[((p > self.lo) & (p < self.hi)).all(1)]
            for b in (self.body[r] for r in self.shut):       # (in there no way ever turns)
                p = p[~((p > np.array(b[:2]) + 1e-6) & (p < np.array(b[2:]) - 1e-6)).all(1)]
            _u, i = np.unique(np.round(p / 0.02).astype(int), axis=0, return_index=True)
            p = p[np.sort(i)]
            self._nodes[k] = p[self.at(p, k) >= -SLACK]
            self._nodes[k], = fixed(self._nodes[k][self.beside.spare(self._nodes[k])[0][:, k] >= 0] if len(self._nodes[k]) else self._nodes[k])
        return self._nodes[k]

    @staticmethod
    def grown(b, g):
        return b[0] - g, b[1] - g, b[2] + g, b[3] + g

    def at(self, q, k):
        """[point] the spare of Beside at q on layer k, off the field"""
        u = np.clip((q - self.lo) / self.STEP, 0, self.n - 1.001)
        i = u.astype(int)
        f, g = (u - i).T
        F, (i, j) = self.F[..., k], i.T
        return F[i, j] * (1 - f) * (1 - g) + F[i + 1, j] * f * (1 - g) + F[i, j + 1] * (1 - f) * g + F[i + 1, j + 1] * f * g

    TILE = 4.0          # (mm a side: the points whose neighbours are looked for together)
    LINES = 15000       # (sight lines asked for at once: what they are read from stays near the processor)
    NEAR = 20000        # (...and points of Beside itself)
    ONCE = 24           # (such askings kept at once)

    def clear(self, U, V, k, ask):
        """[u, v]: the straight between them keeps a lane's bar off everything on layer k -- of those that `ask` [u, v] says, no other"""
        ok, before = np.zeros((len(U), len(V)), bool), np.append(0, np.cumsum(np.count_nonzero(ask, 1)))
        key, some = b' %d' % k + hashlib.md5(self.key + U.tobytes() + b'to' + V.tobytes() + np.packbits(ask).tobytes()).digest(), self.LINES * self.ONCE
        for first in range(0, int(before[-1]), some):
            # (so many lines at a time, and of no more of them who they are: every point of every line that has to be looked at more closely is a gigabyte on a large board)
            a, b = int(np.searchsorted(before, first, 'right')) - 1, int(np.searchsorted(before, first + some))
            i, j = (v[first - before[a]:first - before[a] + some] for v in np.nonzero(ask[a:b]))
            i, good = i + a, np.ones(len(i), bool)
            here, at = key + b' %d' % first, range(0, len(i), self.LINES)
            got = np.concatenate([p + (c, 0, 0) for c, p in zip(at, pieces(b'lines' + here, len(at), lambda n, at=at, i=i, j=j: self.march(
                U[i[at[n]:at[n] + self.LINES]], V[j[at[n]:at[n] + self.LINES]] - U[i[at[n]:at[n] + self.LINES]], k)))])
            off = np.isnan(got[:, 1])
            good[got[off, 0].astype(int)] = False
            # (where the field may read wrong by as much as is left, Beside itself, tile by tile: a call of it costs by the call)
            near = got[~off]
            near = near[good[near[:, 0].astype(int)]]
            near = near[np.argsort(np.floor((near[:, 1:] - self.lo) / self.TILE).astype(int) @ (1, 100000), kind='stable')]
            at = range(0, len(near), self.NEAR)
            spare = pieces(b'near' + here, len(at), lambda n, at=at, near=near: self.exact(near[at[n]:at[n] + self.NEAR, 1:], k))
            if spare:
                good[near[np.concatenate(spare) < -HAIR, 0].astype(int)] = False
            ok[i[good], j[good]] = True
        return ok

    def exact(self, q, k):
        """[point] Beside's own spare on layer k, asked tile by tile"""
        out = np.empty(len(q))
        tile = np.floor((q - self.lo) / self.TILE).astype(int) @ (1, 100000)
        by = np.argsort(tile, kind='stable')
        for part in np.split(by, np.nonzero(np.diff(tile[by]))[0] + 1) if len(q) else []:
            out[part] = self.beside.spare(q[part])[0][:, k]
        return out

    def march(self, a, d, k):
        """[(line, x, y)] of those from a on by d, each walked by what the field says is free at its point: the points it comes to whose reading leaves the answer
        open -- and (line, nan, nan) of one that something shuts"""
        if k not in self._flat:
            self._flat[k] = np.ascontiguousarray(self.F[..., k]).ravel(), self.leaps(k).ravel()
        (F, leap), w, most, lo = self._flat[k], int(self.n[1]), self.n - 1.001, self.lo
        n = np.hypot(*d.T)
        live, t, got = np.arange(len(a)), np.zeros(len(a)), []
        ax, ay, dx, dy, m, long_ = *a.T, *d.T, n, np.maximum(n, 1e-12)
        while len(live):
            # (`at` of the points a + d * t / n)
            u = t / long_
            x, y = ax + dx * u, ay + dy * u
            p, q = np.clip((x - lo[0]) / self.STEP, 0, most[0]), np.clip((y - lo[1]) / self.STEP, 0, most[1])
            i, j = p.astype(np.int64), q.astype(np.int64)
            f, g, o = p - i, q - j, i * w + j
            f1, g1 = 1 - f, 1 - g
            v = F.take(o) * f1 * g1 + F.take(o + w) * f * g1 + F.take(o + 1) * f1 * g + F.take(o + w + 1) * f * g
            bad = v < -SLACK
            close = ~bad & (v < SLACK)
            if close.any():
                got.append(np.stack([live[close], x[close], y[close]], 1))
            if bad.any():
                got.append(np.stack([live[bad], np.full(int(bad.sum()), np.nan), np.full(int(bad.sum()), np.nan)], 1))
            on = np.flatnonzero(~(bad | (t >= m - 1e-9)))
            if len(on) < len(live):
                live, t, v, ax, ay, dx, dy, m, long_ = (z.take(on) for z in (live, t, v, ax, ay, dx, dy, m, long_))
                o = o.take(on)
            # (in the open a walk goes on by FAR at a time, for no more is known at a point: as many such steps at once as come to nothing on the way)
            t = np.minimum(t + np.maximum(v, 0.05) * np.where(v >= FAR - 1e-6, leap.take(o), 1.0), m)
        return np.concatenate(got) if got else np.zeros((0, 3))

    def leaps(self, k):
        """[point] how many steps of FAR a straight walk on layer k may take from anywhere beside it and read nothing but FAR at each: all that is read on the way lies nearer to the point than
        the nearest place where less is free"""
        free = self.F[..., k] >= np.float32(FAR)
        if free.all():
            return np.full(free.shape, 1e3)
        from scipy.ndimage import distance_transform_edt
        return np.maximum((distance_transform_edt(free) * self.STEP - 3 * self.STEP) // (FAR + 1e-3), 1.0)

    # ---- where it passes between two things
    MOST = 6            # (a passage more lanes than this fit in is none)

    def outlines(self, k):
        """[points round it, a tenth of a millimetre apart] of each thing that stands on layer k; one inside a closed area is left out"""
        B, out = self.beside, []
        areas = [a.a for a, _off, on, _n in B.areas if on[k]]

        def closed(p):
            return any((p.min(0) >= a.min(0) - 1e-6).all() and (p.max(0) <= a.max(0) + 1e-6).all() for a in areas)

        def round_(pts):
            got = []
            for a, b in zip(pts, np.roll(pts, -1, 0)):
                n = max(1, int(math.ceil(np.hypot(*(b - a)) / 0.1)))
                got.append(a + (b - a) * (np.arange(n) / n)[:, None])
            return np.concatenate(got)
        for at, r, _off, turn in B.cores(k):
            n, at = len(at), np.array(at)
            if n == 2:
                turn = math.atan2(*(at[1] - at[0])[::-1])
            # (an arc round each of its corners in turn, none where they are square; and what runs straight between them)
            a = turn + {4: math.pi, 2: math.pi / 2, 1: 0.0}[n] + (np.arange(n)[:, None] + (np.linspace(0, 1, 24 // n + 1) if r > 1e-9 else np.zeros(1))) * 2 * math.pi / n
            out.append(round_((at[:, None] + r * np.stack([np.cos(a), np.sin(a)], -1)).reshape(-1, 2)))
        out = [p for p in out if not closed(p)] + [round_(a) for a in areas]
        return [p for p in out if (p.max(0) > self.lo).all() and (p.min(0) < self.hi).all()]

    def passages(self, k):
        """([passage, 4] the shortest straight across each, x0 y0 x1 y1, [passage] how many lanes fit) on layer k: every two things that stand so
        near each other that no more than MOST lanes fit between them, and nothing else there: counted by Beside.runs and Beside.fit;
        [(the points round a thing that stands at one, its middle, [(passage, the middle of what stands across it)])]; and [passage] how
        many lanes wide it is, no whole number: for a pair, wider than a lane by its legs' distance. THE GAP BETWEEN TWO PARTS is one too, at
        every lane's pitch along the sides that face each other, where nothing else stands in it: lanes that come out at one place and go in at
        another run along it, side by side and past the ends of the others, a pitch off either part's edge"""
        if k not in self._passages:
            B, things = self.beside, self.outlines(k)
            mid = np.array([(p.min(0) + p.max(0)) / 2 for p in things]).reshape(-1, 2)
            size = np.array([np.hypot(*(p.max(0) - p.min(0))) / 2 for p in things])
            box = np.array([np.concatenate([p.min(0), p.max(0)]) for p in things]).reshape(-1, 4)
            most, seg, fit, at, wide = 2 * B.bar + self.MOST * B.pitch, [], [], {}, []
            for i in range(len(things)):
                off = np.hypot(*np.maximum(np.maximum(box[i, :2] - box[i + 1:, 2:], box[i + 1:, :2] - box[i, 2:]), 0.0).T)
                for j in np.nonzero((np.hypot(*(mid[i + 1:] - mid[i]).T) < size[i + 1:] + size[i] + most) & (off < most))[0] + i + 1:
                    w, a, b = nearest(things[i], things[j], most)
                    if not 2 * B.bar - 1e-6 <= w < most:
                        continue
                    u, v = things[i][a], things[j][b]
                    got = B.runs((u + v) / 2, (v - u) / w, -w / 2, w / 2, 0.02)[k]
                    if len(got) == 1 and got[0][1] - got[0][0] > w - 2 * B.bar - 0.1:
                        for m, o in ((i, j), (j, i)):
                            at.setdefault(m, []).append((len(fit), mid[o]))
                        seg.append((*u, *v))
                        fit.append(B.fit(got[0]))
                        wide.append((got[0][1] - got[0][0]) / B.pitch + 1.0)
            for u, v in self.across_gaps():
                w = float(np.hypot(*(v - u)))
                got = B.runs((u + v) / 2, (v - u) / w, -w / 2, w / 2, 0.02)[k]
                if len(got) == 1 and got[0][1] - got[0][0] > w - 1e-6:
                    seg.append((*u, *v))
                    fit.append(B.fit((B.pitch, w - B.pitch)))
                    wide.append((w - 2 * B.pitch) / B.pitch + 1.0)
            self._passages[k] = *fixed(np.array(seg, float).reshape(-1, 4), np.array(fit, int)), [(things[m], mid[m], v) for m, v in at.items()], *fixed(np.array(wide, float))
        return self._passages[k]

    def boxes_of(self, k):
        """of `passages` on layer k (their boxes' sides, those of the things that stand at them): x0, y0, x1, y1, a table each"""
        if k not in self._rings:
            S, _fit, things, _wide = self.passages(k)
            self._rings[k] = sides(S), np.array([(*ring.min(0), *ring.max(0)) for ring, _mid, _its in things], float).reshape(-1, 4).T.copy()
        return self._rings[k]

    def across_gaps(self):
        """[(from, to)] straight across the gap between every two parts, a lane's pitch from one to the next, where a lane fits and not all of them"""
        out, b, at = [], [self.boxes[r] for r in self.boxes], self.beside.pitch
        for i, p in enumerate(b):
            for q in b[i + 1:]:
                for x, y in ((0, 1), (1, 0)):                 # (across, along)
                    lo, hi = max(p[y], q[y]), min(p[y + 2], q[y + 2])
                    u, v = (p[x + 2], q[x]) if q[x] >= p[x + 2] else (q[x + 2], p[x])
                    if hi - lo > at and 2 * at <= v - u < (self.lanes + 1.0) * at:
                        for t in lo + at * (np.arange(int((hi - lo) / at)) + 0.5):
                            out.append(tuple(np.array((c, t) if x == 0 else (t, c)) for c in (u, v)))
        return out

    PART = 1 << 20      # (sight lines whose answers stand open at once: the rest a bit each)

    def seen(self, U, V, k, ask, keep=True, rows=slice(None)):
        """clear, kept: the source's edge and the corners are asked of every part, each time the lines not asked yet alone. `rows`: of these of U alone, `ask` theirs"""
        if not keep:
            return self.clear(U[rows], V, k, ask)
        key = k, U.tobytes(), V.tobytes()
        if key not in self._seen:
            self._seen[key] = [np.zeros((len(U), (len(V) + 7) // 8), np.uint8) for _ in range(2)]
        ok, known = (bits((v[rows], len(V))) for v in self._seen[key])
        new = ask & ~known
        if new.any():
            ok |= self.clear(U[rows], V, k, new)
            known |= new
            for v, now in zip(self._seen[key], (ok, known)):
                v[rows] = packed(now)[0]
        return ok

    def boxed(self, U, V, b, k):
        """through_box, packed; kept for the corners among themselves and from the source's edge: every part asks them"""
        if V is not self._nodes.get(k):
            return through_box(U, V, b)
        key = (k, U.tobytes() if U is not V else None, b)
        if key not in self._boxed:
            self._boxed[key] = through_box(U, V, b)
        return self._boxed[key]

    def settled(self):
        """every way that will be asked for is found: what they were looked for by goes (asked again it is worked out again)"""
        self._seen, self._boxed, self._flat = {}, {}, {}

    def between(self, src, P, to, Q, marks=(), inside=None):
        return Between(self, src, np.asarray(P, float).reshape(-1, 2), to, np.asarray(Q, float).reshape(-1, 2), marks, inside)


def distinct(some, n):
    """[c] the points, all below `n`, of the lists `some`, each once and in their order: by a table, five times as quick as np.unique -- or, where they are few among many, by sorting them (of
    sixty points on fourteen layers of a large array the table took fifteen times as long)"""
    if 80 * sum(map(len, some)) < n:
        p = np.concatenate(some).astype(np.int64, copy=False) if some else np.zeros(0, np.int64)
        p.sort()
        return p[np.append(True, p[1:] != p[:-1])] if len(p) else p
    on = np.zeros(n if some else 0, bool)
    for p in some:
        on[p] = True
    return np.flatnonzero(on)


def packed(yes):
    """a table of yes and no kept a bit each, row by row: bits() gives it back"""
    return np.packbits(yes, 1), yes.shape[1]


def bits(kept):
    return np.unpackbits(kept[0], axis=1, count=kept[1]).view(bool)


def across(A, B, S):
    """[i, s]: does the straight from A[i] to B[i] cross segment S[s] (x0, y0, x1, y1): a point on the other's line is on its left, so that a
    way that turns right on it crosses it once"""
    out = np.zeros((len(A), len(S)), bool)
    out[crossings(A, B, S)] = True
    return out


def crossings(A, B, S):
    """(i, s) of `across` where it is so. ON WHICH SIDE OF A STRAIGHT EACH END OF THE SEGMENTS LIES is said first, once for two that meet there: those of lines hundreds of pieces long have next to
    all both ends on one side, and only of the others is it asked on which side of the segment the straight's own two ends lie. Of many straights a run of segments at a time, for those whose box
    comes near the run's. (All four sides of every pair, with a box test before it, were a third of the search on a board of 69 lanes)"""
    U, c, d = B - A, S[:, :2], S[:, 2:]
    left = lambda a, u, p: u[..., 0] * (p[..., 1] - a[..., 1]) - u[..., 1] * (p[..., 0] - a[..., 0]) >= -1e-9             # noqa: E731

    def both(i, s):
        w = d[s] - c[s]
        on = left(c[s], w, A[i]) != left(c[s], w, B[i])
        return i[on], s[on]
    if len(A) <= RUN or not len(S):
        a, u = A[:, None], U[:, None]
        return both(*np.nonzero(left(a, u, c) != left(a, u, d)))
    # (the ends in a row, each once: `at` where a segment's first stands, its other the next)
    own = np.append((d[:-1] != c[1:]).any(1), True)
    at = np.arange(len(S)) + np.cumsum(own) - own
    P = np.empty((len(S) + int(own.sum()), 2))
    P[at], P[at[own] + 1] = c, d[own]
    first, (lo, hi), (s0, s1), got = np.arange(0, len(S), RUN), boxes(A, B), boxes(c, d), [(np.zeros(0, int),) * 2]
    (ax, ay), (bx, by) = lo.T.copy(), hi.T.copy()
    for f, (x0, y0), (x1, y1) in zip(first.tolist(), np.minimum.reduceat(s0, first).tolist(), np.maximum.reduceat(s1, first).tolist()):
        near, k = np.flatnonzero((ax <= x1) & (bx >= x0) & (ay <= y1) & (by >= y0)), at[f:f + RUN]
        p, k = P[k[0]:k[-1] + 2], k - k[0]
        for g in range(0, len(near), 2048):         # (tables near the processor, and none each call another size that the process goes on holding: held.give_back)
            i = near[g:g + 2048]
            side = left(A[i][:, None], U[i][:, None], p)
            i_, s = np.nonzero(side[:, :-1] != side[:, 1:] if len(p) == len(k) + 1 else side[:, k] != side[:, k + 1])
            if len(i_):
                got.append(both(i[i_], f + s))
    return tuple(np.concatenate(v) for v in zip(*got))


RUN = 64                # (segments told apart from the straights by the one box round them; no more straights than that and they are asked of all)


def boxes(p, q):
    """(the lesser corner, the greater) of the box of each straight p[i] -> q[i]: two whose boxes stand apart do not cross. One no longer than a hair has no direction its two sides could be
    told by: its box is everywhere"""
    off = np.where(np.abs(q - p).max(1) < 1e-6, 1e9, 0.01)[:, None]
    return np.minimum(p, q) - off, np.maximum(p, q) + off


def sides(S):
    """(x0, y0, x1, y1), a table each, of the boxes of the segments S [m, 4]: made once for segments that are asked of many straights (come_near)"""
    return tuple(v.copy() for q in boxes(S[:, :2], S[:, 2:]) for v in q.T)


def come_near(its, A, B):
    """[s] the segments, `its` their boxes' sides, whose box comes to that of all the straights A[i] -> B[i] together: none of the others crosses any of them. (Of the three hundred pieces of the
    lanes of another bus some eighteen come near a way that asks which of them it crosses)"""
    (lo, hi), (x0, y0, x1, y1) = boxes(A, B), its
    (ax, ay), (bx, by) = lo.min(0).tolist(), hi.max(0).tolist()
    return np.flatnonzero((x0 <= bx) & (x1 >= ax) & (y0 <= by) & (y1 >= ay))


MOVED = 1e-5 * np.array([math.cos(1.0), math.sin(1.0)])         # (mm, along no line a board has: by how much, and which way, one of two lines is moved (over))


def over(A, B, S, inside=False, at=None):
    """[i, s]: `across`, of two lines from edge to edge; of two from `inside` their parts `across` once all of A, B is moved by a hair, the same way for all (MOVED). Two lines turn
    at the same corners and run along the same edges: there each lies on the other, and `across` sees some of those that go over and some that only touch. Moved so none lies on
    another, and two lines, each from its one end to its other, CHANGE SIDES where their pieces cross an odd number of times: the one comes to what they share from one side of the
    other and leaves it on the other side (gone_over)"""
    if not inside:
        return across(A, B, S)
    turned = lambda v: np.stack([v[:, 1], -v[:, 0]], 1)            # noqa: E731
    # (every direction with every end, in products of tables: taken from a point among them, `at` or the first, or their last digits are lost)
    o = S[:1, :2] if at is None else at
    a, c, u, w = A - o + MOVED, S[:, :2] - o, B - A, S[:, 2:] - S[:, :2]
    p, q = u @ turned(c).T - (u * turned(a)).sum(1)[:, None], u @ turned(w).T
    r, t = turned(a) @ w.T - (w * turned(c)).sum(1), turned(u) @ w.T
    return ((p > 0) != (p + q > 0)) & ((r > 0) != (r + t > 0))


def as_they_stand(A, B, C, D):
    """[n]: of straights A[n] -> B[n] and C[n] -> D[n] that cross moved by a hair, whether they do as they stand, no end of the one on the other"""
    u, w = B - A, D - C
    far = lambda d, v: np.abs(d[:, 0] * v[:, 1] - d[:, 1] * v[:, 0]) > 1e-4 * np.hypot(*d.T)           # noqa: E731
    return far(u, C - A) & far(u, D - A) & far(w, A - C) & far(w, B - C)


def gone_over(A, B, S, inside=False):
    """([i], [i]) of the straights A[i] -> B[i] and the one line of the pieces S [m, 4], both of lines from `inside` their parts: do an odd number of its pieces cross that one (over);
    does one as they stand -- two lines that go over each other twice, round something between them, have an even number. Of lines from edge to edge both: does any cross it"""
    if not inside:
        on = np.zeros(len(A), bool)
        on[crossings(A, B, S)[0]] = True
        return on, on
    some, odd, stand = max(1, (1 << 15) // max(1, len(S))), np.zeros(len(A), bool), np.zeros(len(A), bool)         # (as in across)
    for at in range(0, len(A), some):
        i, s = np.nonzero(over(A[at:at + some], B[at:at + some], S, True))
        if len(i):
            i += at
            odd |= np.bincount(i, minlength=len(A)) % 2 > 0
            stand[i[as_they_stand(A[i], B[i], S[s, :2], S[s, 2:])]] = True
    return odd, stand


def change_sides(P, Q, inside=False):
    """whether the line through the points P goes over the one through Q (gone_over)"""
    odd, stand = gone_over(P[:-1], P[1:], np.concatenate([Q[:-1], Q[1:]], 1), inside)
    return bool(odd.sum() % 2 or stand.any())


def through_box(U, V, b, e=1e-6):
    """[u, v] packed: the straight between them passes an inner point of box b"""
    some = max(1, (1 << 16) // max(1, len(V)))          # (a few of U at a time: what it takes to say it is 160 times what is said, and stays near the processor so)
    return np.concatenate([packed(_through_box(U[i:i + some], V, b, e))[0] for i in range(0, max(1, len(U)), some)]), len(V)


def _through_box(U, V, b, e):
    x0, y0, x1, y1 = b
    sides, out = ((0, x0 + e, x1 - e), (1, y0 + e, y1 - e)), np.zeros((len(U), len(V)), bool)
    # (with both its ends on one side of the box it passes none of its points: of the corners round a board's parts most)
    aside = np.zeros_like(out)
    for ax, *q in sides:
        lo, hi = sorted(q)              # (a box thinner than 2 e has them the other way round)
        aside |= (U[:, None, ax] <= lo) & (V[None, :, ax] <= lo) | (U[:, None, ax] >= hi) & (V[None, :, ax] >= hi)
    i, j = np.nonzero(~aside)
    t0, t1, miss = np.zeros(len(i)), np.ones(len(i)), np.zeros(len(i), bool)
    for ax, lo, hi in sides:
        c = U[i, ax]
        dd = V[j, ax] - c
        flat = np.abs(dd) < 1e-12
        miss |= flat & ~((c > lo) & (c < hi))
        with np.errstate(divide='ignore', invalid='ignore'):
            ta, tb = (lo - c) / dd, (hi - c) / dd
        t0 = np.where(flat, t0, np.maximum(t0, np.minimum(ta, tb)))
        t1 = np.where(flat, t1, np.minimum(t1, np.maximum(ta, tb)))
    out[i, j] = ~miss & (t1 - t0 > 1e-9)
    return out


class Between:
    """the ways from each point of P on the edge of part `src` to each of Q on that of part `to` (None: points of no part); `marks` [(box, layers)]: how many of them a way
    passes; `inside` ([p], [q]) the point a step inside its part from each, or None: a lane that goes in there and one that runs along that edge are told apart by it alone"""

    def __init__(self, W, src, P, to, Q, marks, inside=None):
        self.W, self.src, self.P, self.to, self.Q, self.marks, self._got = W, src, P, to, Q, list(marks), {}
        self.inside = inside and tuple(np.asarray(v, float).reshape(-1, 2) for v in inside)
        self._key, self._pts, self._made, self._box = {}, {}, {}, {}

    @property
    def sides(self):
        """whether its ways are asked if they change sides with another line, or if any piece of theirs crosses it (gone_over)"""
        return self.inside is not None

    def own(self):
        """[(part, box)] what is shut to a way of its own two parts: THEIR LATTICES -- it comes to an end from outside, as the lanes' route draws it; what
        stands on the inside is asked of nobody. Where the two lie over each other, across a short gap, on the sides that face each other the pads alone"""
        W = self.W
        out = {r: tuple(W.boxes[r]) for r in (self.src, self.to) if r is not None}
        if len(out) == 2:
            (a, p), (b, q) = ((W.boxes[r], W.body[r]) for r in out)
            if min(a[2], b[2]) - max(a[0], b[0]) > 1e-6 and min(a[3], b[3]) - max(a[1], b[1]) > 1e-6:
                ax = max((0, 1), key=lambda k: max(p[k] - q[k + 2], q[k] - p[k + 2]))
                for r, me, it in ((self.src, p, q), (self.to, q, p)):
                    k = ax if me[ax] + me[ax + 2] > it[ax] + it[ax + 2] else ax + 2
                    out[r] = tuple(me[k] if i == k else v for i, v in enumerate(out[r]))
        return list(out.items())

    def _ways(self, L, round_):
        """(length [p, q], the last corner before q [p, q] or -1, the way to each corner: the corner before it [p, c], which marks it
        passes [p, c, m]) on layer L"""
        if (L, round_) in self._key:
            self._last = self._key[L, round_]
            return self._got[self._last]
        W, k = self.W, self.W.like[L]
        shut = self.own()
        for r in W.boxes:
            if r not in (self.src, self.to):
                if round_:
                    shut.append((r, W.grown(W.boxes[r], W.beside.bar)))
                elif L in W.own[r]:
                    shut.append((r, W.grown(W.body[r], W.beside.bar)))
        # (a part whose own pads' boxes are the same shut or open is the same way: the layers alike share it)
        key = (k, tuple(sorted(shut)))
        self._last = self._key[L, round_] = key
        if key in self._got:
            return self._got[key]
        from scipy.sparse import csr_matrix
        from scipy.sparse.csgraph import dijkstra
        P, Q, N = self.P, self.Q, W.nodes(k)

        def legs(U, V, keep):
            """(where the straights of each of U begin, [the one of V they go to], [mm]) of all from U to V that nothing shuts, none from a point to itself. NO TABLE U BY V IS HELD:
            of the corners of a large board one is a quarter of a gigabyte, on each layer another size, and what is freed of such the process may go on holding (held.give_back)"""
            no, some, many, to, mm = [W.boxed(U, V, b, k) for _r, b in shut], max(1, W.PART // max(1, len(V))), [np.zeros(1, np.int64)], [np.zeros(0, np.int32)], [np.zeros(0)]
            for a in range(0, len(U), some):
                rows = slice(a, a + some)
                ok = np.ones((len(U[rows]), len(V)), bool)
                for v, n in no:
                    ok &= ~bits((v[rows], n))
                ok &= W.seen(U, V, k, ok, keep, rows)
                if U is V:
                    np.fill_diagonal(ok[:, a:], False)
                i, j = np.nonzero(ok)
                many.append(np.count_nonzero(ok, 1))
                to.append(j.astype(np.int32))
                mm.append(np.hypot(U[i + a, 0] - V[j, 0], U[i + a, 1] - V[j, 1]))
            return np.cumsum(np.concatenate(many)), np.concatenate(to), np.concatenate(mm)
        keep, n = len(P) > 1 or len(Q) > 1, len(N)
        (at, to, mm), (at_p, to_p, mm_p) = legs(N, N, True), legs(P, N, keep)
        G = csr_matrix((np.concatenate([mm, mm_p]), np.concatenate([to, to_p]), np.concatenate([at, at[-1] + at_p[1:]])), shape=(n + len(P),) * 2)
        del at, to, mm, at_p, to_p, mm_p
        D, pre = dijkstra(G, indices=np.arange(n, n + len(P)), return_predecessors=True)
        # (a corner's number in two bytes where that many hold it: a table for each corner from each start is the most a board's ways take)
        small = np.int16 if n + len(P) < 1 << 15 else np.int32
        D, pre = D[:, :n], pre[:, :n].astype(small)
        best, last = np.full((len(P), len(Q)), np.inf), np.full((len(P), len(Q)), -1, small)
        at, to, mm = legs(P, Q, keep)
        best[np.repeat(np.arange(len(P)), np.diff(at)), to] = mm
        # (the corners each of Q is seen from, in their order: of two ways as short the one by the first of them)
        at, to, mm = legs(N, Q, keep)
        by = np.argsort(to, kind='stable')
        c, mm, at = np.repeat(np.arange(n), np.diff(at))[by], mm[by], np.searchsorted(to[by], np.arange(len(Q) + 1))
        for q in np.flatnonzero(np.diff(at)):
            its = slice(at[q], at[q + 1])
            x = D[:, c[its]] + mm[its]
            i = x.argmin(1)
            v = x[np.arange(len(P)), i]
            less = v < best[:, q] - 1e-9
            best[less, q], last[less, q] = v[less], c[its][i[less]]
        self._got[key] = *fixed(np.where(np.isfinite(best), best, NONE * 10), last, pre), N
        return self._got[key]

    def length(self, L, round_=False):
        """[p, q] mm on layer L, NONE and more where there is no way"""
        return self._ways(L, round_)[0]

    def points(self, L, p, q, round_=False):
        """[(x, y)] the turns of the way from p to q on layer L, both ends with it"""
        x, last, pre, N = self._ways(L, round_)
        if x[p, q] >= NONE:
            return None
        key = self._last, p, q
        if key not in self._pts:
            out = [self.Q[q]]
            if last is None:            # (told by the tree they are put together in)
                legs, leg, come, _deeper, _ends, stand, _by = self._made[self._last]
                c = int(stand[p, q])
                while c >= 0:
                    out.append(legs[leg[c], 2:])
                    c = int(come[c])
            else:
                c = int(last[p, q])
                while 0 <= c < len(N):
                    out.append(N[c])
                    c = int(pre[p, c])
            self._pts[key] = np.array([self.P[p], *out[::-1]])
        return self._pts[key]

    def _tree(self, L, round_):
        """the straight pieces all the ways there on layer L are made of, each once, and how a way is put together: (the pieces [e, 4] that come to a corner, and for each corner a way
        from a start turns at -- a stop -- which of them comes to it and the stop before it, -1: the start; the stops by how many come before them; the pieces [m, 4] that come to an
        end; [p, q] the way's last stop, -1: none, and its last piece, -1: no way)"""
        x, last, pre, N = self._ways(L, round_)
        if self._last not in self._made:
            (P, Q), n, nodes = last.shape, len(N), np.concatenate([self.P, N, self.Q])
            p, q = np.nonzero(x < NONE)
            c = last[p, q].astype(np.int64)
            stop, slot = np.zeros(P * n, bool), np.full(P * n + 1, -1, np.int32)
            new = np.unique((p * n + c)[c >= 0])
            before = pre.ravel()
            while len(new):
                stop[new] = True
                b = before[new].astype(np.int64)
                on = (b >= 0) & (b < n)
                new = np.unique(new[on] // max(n, 1) * n + b[on])
                new = new[~stop[new]]
            at = np.flatnonzero(stop)
            slot[at] = np.arange(len(at))
            start, corner = np.divmod(at, max(n, 1))
            b = before[at].astype(np.int64)
            inner = (b >= 0) & (b < n)
            come = np.where(inner, slot[np.where(inner, start * n + b, P * n)], -1)
            deep = np.zeros(len(at), np.int32)
            while True:
                d = np.where(come >= 0, deep[come] + 1, 0)
                if (d == deep).all():
                    break
                deep = d

            def once(a, b):
                its, of = np.unique(a * len(nodes) + b, return_inverse=True)
                i, j = np.divmod(its, len(nodes))
                return np.concatenate([nodes[i], nodes[j]], 1), of.astype(np.int32)
            legs, leg = once(np.where(inner, P + b, start), P + corner)
            ends, end = once(np.where(c >= 0, P + c, p), P + n + q)
            stand, by = np.full((P, Q), -1, np.int32), np.full((P, Q), -1, np.int32)
            stand[p, q], by[p, q] = np.where(c >= 0, slot[np.where(c >= 0, p * n + c, P * n)], -1), end
            self._made[self._last] = *fixed(legs, leg, come), fixed(*(np.flatnonzero(deep == k) for k in range(1, int(deep.max(initial=0)) + 1))), *fixed(ends, stand, by)
            self._box[self._last] = fixed(*sides(legs)), fixed(*sides(ends))
            # (every way is in the tree now: the corner before each corner from each start, the largest table of all, goes)
            self._got[self._last] = x, None, None, None
        return self._made[self._last]

    def cross(self, L, line, round_=False):
        """[p, q]: does the way there on layer L -- from a step inside its one part to one inside the other, where it has them (`inside`) -- go over the line of the pieces `line` [m, 4]:
        change_sides, asked of all the ways at once. None: no way does"""
        legs, leg, come, deeper, ends, stand, by = self._tree(L, round_)
        if not len(line):
            return None

        def met(S, its):
            # ([gone_over's two], [i]: only a piece whose box and that of the whole line overlap; the last: no piece), None where no piece does
            near = come_near(its, line[:, :2], line[:, 2:])
            if not len(near):
                return None
            hit = np.zeros((2, len(S) + 1), bool)
            hit[:, near] = gone_over(S[near, :2], S[near, 2:], line, self.sides)
            return hit if hit.any() else None
        if 'in' not in self._box:
            its = (np.concatenate([self.inside[0], self.P], 1), np.concatenate([self.Q, self.inside[1]], 1)) if self.inside is not None else ()
            self._box['in'] = [(S, sides(S)) for S in its]
        turns, last = (met(*it) for it in zip((legs, ends), self._box[self._last]))
        into, out = [met(*it) for it in self._box['in']] or (None, None)
        if turns is None and last is None and into is None and out is None:
            return None             # (most lines go over none of them)
        got = last[:, by] if last is not None else np.zeros((2, *by.shape), bool)
        if turns is not None:
            there = turns[:, np.append(leg, len(legs))]
            for k in deeper:
                there[0, k] ^= there[0, come[k]]
                there[1, k] |= there[1, come[k]]
            got[0] ^= there[0][stand]
            got[1] |= there[1][stand]
        if into is not None:
            got[0] ^= into[0, :-1, None]
        if out is not None:
            got[0] ^= out[0, None, :-1]
        return (by >= 0) & (got[0] | got[1])

    def meets(self, L, hit, round_=False):
        """[p, q]: does a straight piece of the way there on layer L, from edge to edge, answer yes to `hit` ([n, 4], their boxes' sides) -> [n] (lies_across, runs_beside): asked of
        each of the pieces that all the ways are made of once. None: no way does"""
        legs, leg, come, deeper, ends, stand, by = self._tree(L, round_)
        turns, last = (np.append(hit(S, its), False) for S, its in zip((legs, ends), self._box[self._last]))
        if not turns.any() and not last.any():
            return None
        there = turns[np.append(leg, len(legs))]
        for k in deeper:
            there[k] |= there[come[k]]
        return last[by] | there[stand]

    def crosses(self, L, pts):
        """the passages on layer L a way by the turns `pts` goes through -- and, where it goes round a thing, that one of the thing's on whose
        side its straight line there passes the thing's middle: by that the lanes' route takes the side, and with the thing right on
        the line the two sides are the same length"""
        S, _fit, things, _wide = self.W.passages(self.W.like[L])
        if not len(S):
            return frozenset()
        its, (a0, b0, a1, b1) = self.W.boxes_of(self.W.like[L])
        by = come_near(its, pts[:-1], pts[1:])
        got = set(by[crossings(pts[:-1], pts[1:], S[by])[1]].tolist())
        if len(pts) > 2:
            near = self.W.beside.bar / math.cos(math.pi / 8) + 0.05
            (x0, y0), (x1, y1) = pts[1:-1].min(0) - near, pts[1:-1].max(0) + near
            for t in np.flatnonzero((a0 <= x1) & (b0 <= y1) & (a1 >= x0) & (b1 >= y0)).tolist():
                ring, mid, its = things[t]
                on = [i for i in range(1, len(pts) - 1) if np.hypot(*(ring - pts[i]).T).min() < near]
                if on:
                    a, b = pts[on[0] - 1], pts[on[-1] + 1]
                    got |= {g for g, o in its if across(a[None], b[None], np.array([[*mid, *o]]))[0, 0]}
        return frozenset(got)

    def drawn(self, L, p, q, round_=False, step=0.1):
        """the same with a point every tenth of a millimetre"""
        pts = self.points(L, p, q, round_)
        if pts is None:
            return None
        out = [pts[:1]]
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(math.ceil(np.hypot(*(b - a)) / step)))
            out.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
        return np.concatenate(out)

    def passes(self, L):
        """[p, q]: how many of the `marks` that stand on layer L the way there passes through (asked before the ways' tree is made: _tree)"""
        _x, last, pre, N = self._ways(L, False)
        marks = [b for b, ls in self.marks if L in ls]
        M = len(marks)
        out = np.zeros(last.shape, np.int16)
        if not M:
            return out
        n = len(N)
        p, q = np.nonzero(last >= 0)
        c = last[p, q]
        # (the corners the ways there turn at, and each way's last leg, of all that end by the same one: no others are asked)
        used, new = np.zeros(pre.shape, bool), np.zeros(pre.shape, bool)
        new[p, c] = True
        while new.any():
            used |= new
            p1, c1 = np.nonzero(new & (pre >= 0) & (pre < n))
            new = np.zeros(pre.shape, bool)
            new[p1, pre[p1, c1]] = True
            new &= ~used
        pc = np.nonzero(used & (pre >= 0))
        back = pre[pc]
        inner = back < n
        at = np.where(inner[:, None], N[np.where(inner, back, 0)] if n else 0.0, self.P[pc[0]])
        leg, of = np.unique(c.astype(np.int64) * last.shape[1] + q, return_inverse=True)
        c2, q2 = np.divmod(leg, last.shape[1])
        p0, q0 = np.nonzero(last < 0)
        slot = np.full(pre.shape, -1)
        slot[pc] = np.arange(len(back))
        on = np.where(inner, slot[pc[0], np.where(inner, back, 0)], -1) if n else back
        hops, tails, straights = through(at, N[pc[1]]), through(N[c2], self.Q[q2], 1e-6), through(self.P[p0], self.Q[q0], 1e-6)
        for m0 in range(0, M, 60):
            # (a bit a mark: those on the leg that comes to a corner, then on the way there)
            hop, tail = np.zeros(len(back) + 1, np.int64), np.zeros(len(leg), np.int64)
            for m, b in enumerate(marks[m0:m0 + 60]):
                hop[hops(b)] |= 1 << m
                tail[tails(b)] |= 1 << m
                i = straights(b)
                out[p0[i], q0[i]] += 1
            for _ in range(256):
                more = hop.copy()
                more[:-1] |= hop[on]
                if (more == hop).all():
                    break
                hop = more
            v = hop[slot[p, c]] | tail[of]
            for m in range(0, 60, 15):
                out[p, q] += BITS[(v >> m) & 32767]
        return out


def lies_across(S):
    """`hit` of Between.meets: one of the segments S [m, 4] crosses the straight (across)"""
    def hit(its, boxed):
        got, near = np.zeros(len(its), bool), come_near(boxed, S[:, :2], S[:, 2:])
        if len(near):
            got[near[crossings(its[near, :2], its[near, 2:], S)[0]]] = True
        return got
    return hit


def runs_beside(at, r):
    """the same: it passes a point of `at` [m, 2] nearer than its `r` [m]"""
    lo, hi = at - r[:, None], at + r[:, None]

    def hit(its, boxed):
        got, near = np.zeros(len(its), bool), come_near(boxed, lo, hi)
        if len(near):
            p, d = its[near, None, :2], (its[near, 2:] - its[near, :2])[:, None]
            t = np.clip(((at - p) * d).sum(2) / np.maximum((d * d).sum(2), 1e-18), 0.0, 1.0)
            got[near] = (np.sqrt(((at - p - t[..., None] * d) ** 2).sum(2)) < r).any(1)
        return got
    return hit


BITS = np.array([bin(i).count('1') for i in range(1 << 15)], np.int16)          # (how many bits of a number are set)


def through(A, B, e=0.0):
    """box -> [i] the straights A[i] -> B[i] that pass an inner point of it, `e` in from its sides (pairwise): of those alone whose own box comes to it"""
    x0, y0, x1, y1 = sides(np.concatenate([A, B], 1))

    def ask(b):
        near = np.flatnonzero((x0 <= b[2]) & (x1 >= b[0]) & (y0 <= b[3]) & (y1 >= b[1]))
        return near[pairwise(A[near], B[near], b, e)]
    return ask


def pairwise(A, B, b, e=0.0):
    """[i]: the straight from A[i] to B[i] passes an inner point of box b, `e` in from its sides"""
    x0, y0, x1, y1 = b
    d = B - A
    t0, t1, miss = np.zeros(len(A)), np.ones(len(A)), np.zeros(len(A), bool)
    for ax, lo, hi in ((0, x0 + e, x1 - e), (1, y0 + e, y1 - e)):
        flat = np.abs(d[:, ax]) < 1e-12
        miss |= flat & ~((A[:, ax] > lo) & (A[:, ax] < hi))
        with np.errstate(divide='ignore', invalid='ignore'):
            u, v = (lo - A[:, ax]) / d[:, ax], (hi - A[:, ax]) / d[:, ax]
        t0, t1 = np.where(flat, t0, np.maximum(t0, np.minimum(u, v))), np.where(flat, t1, np.minimum(t1, np.maximum(u, v)))
    return ~miss & (t1 - t0 > 1e-9)
