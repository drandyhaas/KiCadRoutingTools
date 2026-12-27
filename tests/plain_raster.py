"""The raster and the grid of py_router/run_raster.py on plain arrays, each cell asked by itself: what the tests hold those
two to. `plainly()` has the fill model work on these in their place, so that a whole model can be held to one no run was
used for."""
import contextlib
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))
from obstacle_map import _scanline_inside_rows                  # noqa: E402


class PlainRuns:
    """run_raster.Runs, its cells an array."""

    def __init__(self, shape, cells=None):
        self.shape = int(shape[0]), int(shape[1])
        self.c = np.zeros(self.shape, dtype=bool) if cells is None else cells

    def _of(self, cells):
        return PlainRuns(cells.shape, cells)

    @classmethod
    def of_array(cls, cells):
        return cls(cells.shape, np.asarray(cells))

    @classmethod
    def of_boxes(cls, shape, boxes, v=None):
        out = np.zeros(shape, dtype=bool if v is None else np.int32)
        for k, (i0, i1, j0, j1) in enumerate(np.asarray(boxes, dtype=np.int64).reshape(-1, 4).tolist()):
            to = out[max(i0, 0):max(i1, 0), max(j0, 0):max(j1, 0)]
            np.maximum(to, True if v is None else int(v[k]), out=to)
        return cls(shape, out)

    @classmethod
    def of_cells(cls, shape, i, j):
        i, j = np.asarray(i, dtype=np.int64), np.asarray(j, dtype=np.int64)
        on = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1])
        got = cls(shape)
        got.c[i[on], j[on]] = True
        return got

    dtype = property(lambda self: self.c.dtype)

    def __getitem__(self, at):
        got = self.c[at]
        return got.copy() if isinstance(got, np.ndarray) else got.item()

    def at(self, i, j):
        return self[i, j]

    def get(self, i0, i1, j0, j1):
        return self[i0:i1, j0:j1]

    def all(self):
        return self.c.copy()

    def __array__(self, dtype=None, copy=None):
        return self.c.astype(dtype or self.c.dtype)

    def any(self):
        return bool(self.c.any())

    def same(self, other):
        return np.array_equal(self.c, other.c)

    def __gt__(self, v):
        return self.c > v

    def __eq__(self, v):
        return self.c == v

    def __ne__(self, v):
        return self.c != v

    __hash__ = None

    def values(self):
        return np.array([v for v in np.unique(self.c).tolist() if v], dtype=np.int64)

    def stretches(self):
        i, j = np.nonzero(self.c)
        return i, j, j + 1

    def sizes(self, n):
        out = np.bincount(self.c.astype(np.int64).ravel(), minlength=n + 1)
        out[0] = 0
        return out

    def boxes(self, n):
        out = np.zeros((n + 1, 4), dtype=np.int64)
        out[:, (0, 2)] = np.iinfo(np.int64).max
        i, j = np.nonzero(self.c)
        for col, (f, x) in enumerate(((np.minimum, i), (np.maximum, i + 1), (np.minimum, j), (np.maximum, j + 1))):
            f.at(out[:, col], self.c[i, j].astype(np.int64), x)
        return out

    def meets(self, boxes):
        return np.array([bool(self.c[max(a, 0):max(b, 0), max(c, 0):max(d, 0)].any()) for a, b, c, d in np.asarray(boxes).tolist()], dtype=bool)

    def with_more(self, more):
        return self._of(np.maximum(self.c, more.c))

    def __and__(self, other):
        return self._of(np.where(other.c, self.c, self.c.dtype.type(0)))

    def __sub__(self, other):
        return self._of(np.where(other.c, self.c.dtype.type(0), self.c))

    def __or__(self, other):
        return self._of(self.c | other.c)

    def holds(self):
        return self._of(self.c != 0)

    def renumbered(self, table):
        got = np.asarray(table)[self.c.astype(np.int64)]
        return self._of(got if got.dtype == bool else got.astype(np.int32))

    def finer(self, q):
        return self._of(np.repeat(np.repeat(self.c, q, axis=0), q, axis=1))

    def coarser(self, q):
        wide = np.zeros((-(-self.shape[0] // q) * q, -(-self.shape[1] // q) * q), dtype=self.c.dtype)
        wide[:self.shape[0], :self.shape[1]] = self.c
        return self._of(wide.reshape(wide.shape[0] // q, q, -1, q).max(axis=(1, 3)))

    def grown(self, r):
        out = self.c.copy()
        n_i, n_j = self.shape
        k = int(math.floor(r))
        for di in range(-k, k + 1):
            for dj in range(-k, k + 1):
                if di * di + dj * dj <= r * r and abs(di) < n_i and abs(dj) < n_j:
                    to = out[max(0, -di):n_i + min(0, -di), max(0, -dj):n_j + min(0, -dj)]
                    np.maximum(to, self.c[max(0, di):n_i + min(0, di), max(0, dj):n_j + min(0, dj)], out=to)
        return self._of(out)

    def cropped(self, i0, i1, j0, j1):
        return self._of(self.c[i0:i1, j0:j1].copy())

    def sampled(self, i, j):
        i, j = np.asarray(i), np.asarray(j)
        out = np.zeros((len(i), len(j)), dtype=self.c.dtype)
        p, q = np.flatnonzero((i >= 0) & (i < self.shape[0])), np.flatnonzero((j >= 0) & (j < self.shape[1]))
        out[np.ix_(p, q)] = self.c[np.ix_(i[p], j[q])]
        return self._of(out)

    def squares(self, q):
        out = np.zeros(self.shape, dtype=bool)
        if min(self.shape) >= q:
            for i, j in np.argwhere(np.lib.stride_tricks.sliding_window_view(self.c, (q, q)).all(axis=(2, 3))):
                out[i:i + q, j:j + q] = True
        return self._of(out)

    def rim(self):
        wide = np.zeros((self.shape[0] + 2, self.shape[1] + 2), dtype=bool)
        wide[1:-1, 1:-1] = self.c
        return np.nonzero(self.c & ~(wide[:-2, 1:-1] & wide[2:, 1:-1] & wide[1:-1, :-2] & wide[1:-1, 2:]))

    def pieces(self, eight):
        if self.c.size > 100_000:           # (too many for the loop below, which needs nothing)
            from scipy import ndimage
            out, n = ndimage.label(self.c, structure=np.ones((3, 3)) if eight else None)
            return self._of(out.astype(np.int32)), n
        out, n = np.zeros(self.shape, dtype=np.int32), 0
        steps = [(0, 1), (1, 0), (0, -1), (-1, 0)] + ([(1, 1), (1, -1), (-1, 1), (-1, -1)] if eight else [])
        n_i, n_j = self.shape
        on = self.c.tolist()
        for i, j in np.argwhere(self.c).tolist():
            if out[i, j]:
                continue
            n += 1
            out[i, j], todo = n, [(i, j)]
            while todo:
                p, q = todo.pop()
                for di, dj in steps:
                    a, b = p + di, q + dj
                    if 0 <= a < n_i and 0 <= b < n_j and on[a][b] and not out[a, b]:
                        out[a, b] = n
                        todo.append((a, b))
        return self._of(out), n


class PlainGrid:
    """run_raster.Grid, each point measured by itself."""

    def __init__(self, x0, y0, step, shape):
        self.x0, self.y0, self.step, self.shape = x0, y0, step, (int(shape[0]), int(shape[1]))
        self.xs, self.ys = x0 + (np.arange(self.shape[0]) + 0.5) * step, y0 + (np.arange(self.shape[1]) + 0.5) * step

    def key(self):
        return self.x0, self.y0, self.step, self.shape

    def _scan(self, rings):
        rings = [np.asarray(r, dtype=float) for r in rings if len(r) >= 3]
        if not rings:
            return np.zeros(self.shape, dtype=bool)
        e = [np.concatenate(v) for v in zip(*[(q[:, 0], q[:, 1], np.roll(q[:, 0], -1), np.roll(q[:, 1], -1)) for q in rings])]
        return _scanline_inside_rows(self.xs, self.ys, *e).T

    def inside(self, *groups):
        out = np.zeros(self.shape, dtype=bool)
        for g in groups:
            out |= self._scan(g)
        return PlainRuns(self.shape, out)

    def inside_each(self, rings):
        out = np.zeros(self.shape, dtype=np.int32)
        for k, r in enumerate(rings, 1):
            out[(out == 0) & self._scan([r])] = k
        return PlainRuns(self.shape, out)

    def near(self, segments=None, rects=None):
        out = np.zeros(self.shape, dtype=bool)

        def stamp(x0, x1, y0, y1, r, d2, solid=False):
            i0, i1 = np.searchsorted(self.xs, x0 - r - self.step), np.searchsorted(self.xs, x1 + r + self.step)
            j0, j1 = np.searchsorted(self.ys, y0 - r - self.step), np.searchsorted(self.ys, y1 + r + self.step)
            d = d2(self.xs[i0:i1, None], self.ys[None, j0:j1])
            out[i0:i1, j0:j1] |= (d < r * r) | (solid & (d == 0))
        for x1, y1, x2, y2, r in np.asarray(segments if segments is not None else (), dtype=float).reshape(-1, 5).tolist():
            ux, uy = x2 - x1, y2 - y1
            l2 = ux * ux + uy * uy

            def d2(X, Y):
                dx, dy = X - x1, Y - y1
                t = np.clip((dx * ux + dy * uy) / l2, 0.0, 1.0) if l2 > 0 else 0.0
                return (dx - t * ux) ** 2 + (dy - t * uy) ** 2
            stamp(min(x1, x2), max(x1, x2), min(y1, y2), max(y1, y2), r, d2)
        for x, y, hx, hy, c, s, r in np.asarray(rects if rects is not None else (), dtype=float).reshape(-1, 7).tolist():
            def d2(X, Y):
                dx, dy = X - x, Y - y
                if c == 1.0 and s == 0.0:
                    return np.maximum(np.abs(dx) - hx, 0) ** 2 + np.maximum(np.abs(dy) - hy, 0) ** 2
                return np.maximum(np.abs(dx * c + dy * s) - hx, 0) ** 2 + np.maximum(np.abs(dy * c - dx * s) - hy, 0) ** 2
            h = math.hypot(hx, hy)
            stamp(x - h, x + h, y - h, y + h, r, d2, solid=True)
        return PlainRuns(self.shape, out)


@contextlib.contextmanager
def plainly():
    """The fill model on plain arrays."""
    import plane_fill_model as pfm
    was = pfm.Runs, pfm.Grid
    pfm.Runs, pfm.Grid = PlainRuns, PlainGrid
    pfm._LEFT_BEHIND.clear()
    try:
        yield
    finally:
        pfm.Runs, pfm.Grid = was
        pfm._LEFT_BEHIND.clear()
