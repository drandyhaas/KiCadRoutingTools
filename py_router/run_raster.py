"""A raster kept by its runs: along each line of cells, from where to where a value goes.

The fill model of a pour (plane_fill_model.ZoneFillModel) is a raster of cells half the pour's minimum width across: 13
million of them on a 100 x 80 mm board, 120 million on one of 600 x 500 mm. What it says changes only at an edge of
copper or of the fill, so a few numbers a line say all of it. Here a raster IS those numbers: its runs of cells of one
value that is not 0, some 50,000 where the cells are 13 million. What is done to it -- cut, joined, grown, numbered -- is
done to the runs, all of them at once, and never to a cell; and a shape is laid onto a `Grid` as the run it takes of each
line, from the crossings of the line with its edge.

A run is a stretch [a, b) of the raster read line after line, each line held two cells longer than it is (`across`), so
that no run touches one of the next line. The runs of a raster are in order and apart: where two touch they have two
values. A raster is never changed once it is made, so it may be shared."""
from __future__ import annotations

import math

import numpy as np

#: Past every run.
_FAR = np.int64(1) << 62


def _each(first, n):
    """For the counts `n`: (which of them each belongs to, first, first + 1, .. of each)."""
    of = np.repeat(np.arange(n.size, dtype=np.int64), n)
    return of, np.arange(of.size, dtype=np.int64) + np.repeat(first - np.cumsum(n) + n, n)


def joined(a, b, jumbled=False):
    """The stretches [a, b), in any order and overlapping as they like, as runs: those that overlap or touch are one.
    `jumbled`: they do not come as a few lists each in order."""
    if a.size < 2:
        return a, b
    # (start and length in one number: a plain sort of those is several times faster than one of places)
    long = b - a
    bits = int(long.max()).bit_length()
    both = np.sort((a << bits) + long, kind=None if jumbled else 'stable')
    a = both >> bits
    b = np.maximum.accumulate(a + (both & ((1 << bits) - 1)))
    new = np.flatnonzero(a[1:] > b[:-1])
    return a[np.concatenate(([0], new + 1))], b[np.concatenate((new, [a.size - 1]))]


def common(a, b, c, d):
    """What the runs [a, b) and [c, d) share: (from, to, the place in `a` each is of)."""
    lo = np.searchsorted(d, a, 'right')
    of, k = _each(lo, np.maximum(np.searchsorted(c, b, 'left') - lo, 0))
    return np.maximum(a[of], c[k]), np.minimum(b[of], d[k]), of


def less(a, b, c, d):
    """What is left of the runs [a, b) outside [c, d): (from, to, the place in `a` each is of)."""
    return common(a, b, np.concatenate(([-_FAR], d)), np.concatenate((c, [_FAR])))


def largest(a, b, v):
    """The stretches [a, b) of the values `v`, in any order and overlapping as they like, as runs of values: the largest
    where several overlap."""
    if not a.size:
        return a, b, v
    order = np.argsort(a, kind='stable')
    a, b, v = a[order], b[order], v[order]
    end = np.maximum.accumulate(b)
    # (groups of stretches that overlap or touch: nearly all are of one value, and one run)
    first = np.concatenate(([0], np.flatnonzero(a[1:] > end[:-1]) + 1))
    last = np.concatenate((first[1:], [a.size])) - 1
    low, high = np.minimum.reduceat(v, first), np.maximum.reduceat(v, first)
    one = low == high
    got = a[first][one], end[last][one], low[one]
    if one.all():
        return got
    n = np.where(one, 0, last - first + 1)
    _of, k = _each(first, n)
    a, b, v = a[k], b[k], v[k]
    cuts = np.sort(np.concatenate((a, b)))
    cuts = cuts[np.concatenate(([True], cuts[1:] != cuts[:-1]))]
    lo = np.searchsorted(cuts, a)
    of, k = _each(lo, np.searchsorted(cuts, b) - lo)
    top = np.zeros(cuts.size, dtype=v.dtype)
    np.maximum.at(top, k, v[of])
    on = np.flatnonzero(top[:-1])
    a, b, v = cuts[on], cuts[on + 1], top[on]
    new = np.flatnonzero((a[1:] != b[:-1]) | (v[1:] != v[:-1]))
    first, last = np.concatenate(([0], new + 1)), np.concatenate((new, [a.size - 1]))
    a, b, v = np.concatenate((got[0], a[first])), np.concatenate((got[1], b[last])), np.concatenate((got[2], v[first]))
    order = np.argsort(a, kind='stable')
    return a[order], b[order], v[order]


def united(n, u, v):
    """For the numbers 0..n-1, joined pair by pair (`u`, `v`): the smallest one each is joined to. Hook-and-shortcut
    union-find, a few rounds over whole arrays."""
    parent = np.arange(n, dtype=np.int64)
    while u.size:
        pu, pv = parent[u], parent[v]
        m = pu != pv
        if not m.any():
            break
        # hook each root onto the smallest root it touches, then shortcut until every number points straight at its root
        np.minimum.at(parent, np.maximum(pu[m], pv[m]), np.minimum(pu[m], pv[m]))
        while True:
            pp = parent[parent]
            if np.array_equal(pp, parent):
                break
            parent = pp
    return parent


def _reaches(r):
    """[(lines off, cells along)] of a disc of radius `r` cells: how far along it reaches on each line it meets."""
    out = []
    for di in range(int(math.floor(r)) + 1):
        if di * di <= r * r:
            dj = 0
            while di * di + (dj + 1) ** 2 <= r * r:
                dj += 1
            out += [(di, dj), (-di, dj)] if di else [(0, dj)]
    return out


class Runs:
    """A raster of `shape` (lines, cells a line) that is 0 but on its runs [a, b), of the values `v`; `v` None: one of
    True and False, True on its runs."""
    __slots__ = ('shape', 'across', 'a', 'b', 'v')

    def __init__(self, shape, a=(), b=(), v=None):
        self.shape = int(shape[0]), int(shape[1])
        self.across = self.shape[1] + 2
        self.a, self.b = np.asarray(a, dtype=np.int64), np.asarray(b, dtype=np.int64)
        self.v = v

    # -- made from ------------------------------------------------------------------------------------------------------

    @classmethod
    def of_stretches(cls, shape, line, lo, hi, v=None):
        """True on the cells [lo, hi) of the lines `line`, or the values `v`, the largest where several lie: all of them
        arrays, in any order; what lies outside the raster does not count."""
        got = cls(shape)
        lo, hi = np.maximum(lo, 0), np.minimum(hi, got.shape[1])
        on = (line >= 0) & (line < got.shape[0]) & (lo < hi)
        at = np.asarray(line[on], dtype=np.int64) * got.across
        if v is None:
            got.a, got.b = joined(at + lo[on], at + hi[on], jumbled=True)
        else:
            got.a, got.b, got.v = largest(at + lo[on], at + hi[on], np.asarray(v, dtype=np.int32)[on])
        return got

    @classmethod
    def of_cells(cls, shape, i, j):
        """True on the cells (i, j)."""
        j = np.asarray(j, dtype=np.int64)
        return cls.of_stretches(shape, np.asarray(i, dtype=np.int64), j, j + 1)

    @classmethod
    def of_boxes(cls, shape, boxes, v=None):
        """True in the boxes, rows (i0, i1, j0, j1) of `boxes`, half-open; or the value `v` of each, the largest where
        several lie."""
        i0, i1, j0, j1 = np.asarray(boxes, dtype=np.int64).reshape(-1, 4).T
        i0 = np.maximum(i0, 0)
        of, line = _each(i0, np.maximum(np.minimum(i1, shape[0]) - i0, 0))
        return cls.of_stretches(shape, line, j0[of], j1[of], None if v is None else np.asarray(v)[of])

    @classmethod
    def of_array(cls, cells):
        """The raster of a plain array."""
        cells = np.asarray(cells)
        got = cls(cells.shape)
        wide = np.zeros((cells.shape[0], got.across), dtype=np.int64)
        wide[:, 1:-1] = cells
        flat = wide.reshape(-1)
        at = np.flatnonzero(flat[1:] != flat[:-1])           # (a new value begins at at + 1, a cell to the right of its own)
        v = flat[at + 1]
        ends = np.concatenate((at[1:], at[-1:]))
        on = v != 0
        got.a, got.b = at[on].astype(np.int64), ends[on].astype(np.int64)
        got.v = None if cells.dtype == bool else v[on].astype(np.int32)
        return got

    def _like(self, a, b, v=None):
        got = Runs.__new__(Runs)
        got.shape, got.across, got.a, got.b, got.v = self.shape, self.across, a, b, v
        return got

    # -- read -----------------------------------------------------------------------------------------------------------

    @property
    def dtype(self):
        return np.dtype(bool) if self.v is None else self.v.dtype

    def get(self, i0, i1, j0, j1):
        """The window [i0:i1) x [j0:j1), an array of its own."""
        h, w = max(0, i1 - i0), max(0, j1 - j0)
        at = np.arange(i0, i0 + h, dtype=np.int64) * self.across + j0
        lo = np.searchsorted(self.b, at, 'right')
        of, k = _each(lo, np.maximum(np.searchsorted(self.a, at + w, 'left') - lo, 0))
        # (a step up where a run begins and one down where it ends, one cell more a line for those that end with it)
        v = 1 if self.v is None else self.v[k]
        step = np.zeros(h * (w + 1), dtype=np.int32)
        row = of * (w + 1)
        step[row + np.maximum(self.a[k] - at[of], 0)] += v
        step[row + np.minimum(self.b[k] - at[of], w)] -= v
        return np.cumsum(step, dtype=np.int32).reshape(h, w + 1)[:, :w].astype(self.dtype)

    def at(self, i, j):
        """The cells at the indices `i`, `j`, broadcast together as numpy's own indexing has it."""
        if isinstance(i, (int, np.integer)) and isinstance(j, (int, np.integer)):
            at = int(i) * self.across + int(j)
            k = int(self.b.searchsorted(at, 'right'))
            on = k < self.a.size and self.a[k] <= at
            return bool(on) if self.v is None else int(self.v[k]) if on else 0
        at = np.asarray(i, dtype=np.int64) * self.across + np.asarray(j, dtype=np.int64)
        if not self.a.size:
            return np.zeros(at.shape, dtype=self.dtype)
        k = np.minimum(np.searchsorted(self.b, at, 'right'), self.a.size - 1)
        on = (self.a[k] <= at) & (at < self.b[k])
        return on if self.v is None else np.where(on, self.v[k], 0).astype(self.v.dtype)

    def __getitem__(self, at):
        i, j = at
        if isinstance(i, slice) and isinstance(j, slice):
            i0, i1, di = i.indices(self.shape[0])
            j0, j1, dj = j.indices(self.shape[1])
            if di != 1 or dj != 1:
                raise IndexError('a raster kept by runs is read a window at a time, not in steps')
            return self.get(i0, i1, j0, j1)
        return self.at(i, j)

    def all(self):
        """The whole raster as one array."""
        return self.get(0, self.shape[0], 0, self.shape[1])

    def __array__(self, dtype=None, copy=None):
        a = self.all()
        return a if dtype is None else a.astype(dtype)

    def any(self):
        return bool(self.a.size)

    def same(self, other):
        """Whether the two rasters are the same, cell for cell."""
        return (self.shape == other.shape and np.array_equal(self.a, other.a) and np.array_equal(self.b, other.b)
                and (self.v is other.v or self.v is not None and other.v is not None and np.array_equal(self.v, other.v)))

    def __eq__(self, v):
        return self.all() == v

    def __ne__(self, v):
        return self.all() != v

    def __gt__(self, v):
        return self.all() > v

    __hash__ = None

    # -- what its values take ---------------------------------------------------------------------------------------------

    def values(self):
        """The values it has, but 0, in order."""
        return np.flatnonzero(np.bincount(self.v)) if self.a.size and self.v is not None else np.ones(min(self.a.size, 1), dtype=np.int64)

    def stretches(self):
        """Its runs: (line, from, to)."""
        i, j = np.divmod(self.a, self.across)
        return i, j, j + self.b - self.a

    def _numbers(self):
        """The value of each run."""
        return np.ones(self.a.size, dtype=np.int64) if self.v is None else self.v

    def sizes(self, n):
        """How many cells have each of the values 0..n (0 of 0: they are not counted)."""
        return np.bincount(self._numbers(), weights=self.b - self.a, minlength=n + 1).astype(np.int64)

    def boxes(self, n):
        """The box (i0, i1, j0, j1), half-open, of the cells of each of the values 0..n, a row a value; i1 is 0 where there
        is none."""
        v = self._numbers()
        i, j = np.divmod(self.a, self.across)
        out = np.zeros((n + 1, 4), dtype=np.int64)
        out[:, (0, 2)] = np.iinfo(np.int64).max
        for col, (f, x) in enumerate(((np.minimum, i), (np.maximum, i + 1), (np.minimum, j), (np.maximum, j + self.b - self.a))):
            f.at(out[:, col], v, x)
        return out

    def meets(self, boxes):
        """Which of `boxes`, rows (i0, i1, j0, j1), may hold a cell of it: told by squares of 16 cells a side."""
        q = 16
        few = self.holds().coarser(q)
        n_i, n_j = few.shape
        # (how many squares before each hold one: a box's number is told by its four corners)
        up = np.zeros((n_i + 1, n_j + 1), dtype=np.int64)
        up[1:, 1:] = few.all().cumsum(axis=0, dtype=np.int64).cumsum(axis=1)
        i0, i1, j0, j1 = np.asarray(boxes, dtype=np.int64).reshape(-1, 4).T
        i0, i1 = np.clip(i0 // q, 0, n_i), np.clip(-(-i1 // q), 0, n_i)
        j0, j1 = np.clip(j0 // q, 0, n_j), np.clip(-(-j1 // q), 0, n_j)
        return up[i1, j1] - up[i0, j1] - up[i1, j0] + up[i0, j0] > 0

    def with_more(self, more):
        """The larger value of this raster and `more`, two of values, in each cell."""
        return self._like(*largest(*(np.concatenate(q) for q in ((self.a, more.a), (self.b, more.b), (self.v, more.v)))))

    # -- made of others: `&`, `-` keep the values of the first, `|` is of two of True and False -------------------------------

    def __and__(self, other):
        a, b, of = common(self.a, self.b, other.a, other.b)
        return self._like(a, b, None if self.v is None else self.v[of])

    def __sub__(self, other):
        if not other.a.size:
            return self
        a, b, of = less(self.a, self.b, other.a, other.b)
        return self._like(a, b, None if self.v is None else self.v[of])

    def __or__(self, other):
        if not other.a.size:
            return self
        return self._like(*joined(np.concatenate((self.a, other.a)), np.concatenate((self.b, other.b))))

    def holds(self):
        """True wherever this raster is not 0."""
        return self if self.v is None else self._like(*joined(self.a, self.b))

    def renumbered(self, table):
        """The raster of `table[v]` for every value v of this one."""
        v = np.asarray(table)[1 if self.v is None else self.v]
        if self.v is None:
            v = np.broadcast_to(v, self.a.shape)
        on = np.flatnonzero(v)
        a, b, v = self.a[on], self.b[on], v[on]
        if not (a[1:] == b[:-1]).any():
            return self._like(a, b, None if v.dtype == bool else v.astype(np.int32))
        return self._like(*joined(a, b)) if v.dtype == bool else self._like(*largest(a, b, v.astype(np.int32)))

    def finer(self, q):
        """Each cell as `q` x `q` of them."""
        if q == 1:
            return self
        got = Runs((self.shape[0] * q, self.shape[1] * q))
        i, j = np.divmod(self.a, self.across)
        n = self.b - self.a
        a = ((i[:, None] * q + np.arange(q)) * got.across + (j * q)[:, None]).reshape(-1)
        b = a + np.repeat(n * q, q)
        order = np.argsort(a, kind='stable')
        got.a, got.b = a[order], b[order]
        got.v = None if self.v is None else np.repeat(self.v, q)[order]
        return got

    def coarser(self, q):
        """Each square of `q` x `q` cells as one: the largest value in it."""
        if q == 1:
            return self
        got = Runs((-(-self.shape[0] // q), -(-self.shape[1] // q)))
        i, j = np.divmod(self.a, self.across)
        line = i // q * got.across
        a, b = line + j // q, line + -(-(j + self.b - self.a) // q)
        got.a, got.b, *v = joined(a, b) if self.v is None else largest(a, b, self.v)
        got.v = v[0] if v else None
        return got

    def grown(self, r):
        """Grown by a disc of radius `r` cells: each cell takes the largest value within `r` of it."""
        n_i, n_j = self.shape
        i, j = np.divmod(self.a, self.across)
        end = j + self.b - self.a
        a, b, v = [], [], []
        for di, dj in _reaches(r):
            on = slice(None) if not di else (i + di >= 0) & (i + di < n_i)
            line = (i[on] + di) * self.across
            a.append(line + np.maximum(j[on] - dj, 0))
            b.append(line + np.minimum(end[on] + dj, n_j))
            if self.v is not None:
                v.append(self.v[on])
        a, b = np.concatenate(a), np.concatenate(b)
        return self._like(*joined(a, b)) if self.v is None else self._like(*largest(a, b, np.concatenate(v)))

    def cropped(self, i0, i1, j0, j1):
        """The window [i0:i1) x [j0:j1) as a raster of its own."""
        got = Runs((i1 - i0, j1 - j0))
        at = np.arange(i0, i1, dtype=np.int64) * self.across
        a, b, line = common(self.a, self.b, at + j0, at + j1)
        i = a // self.across
        off = i * self.across + j0 - (i - i0) * got.across
        got.a, got.b, got.v = a - off, b - off, None if self.v is None else self.v[line]
        return got

    def sampled(self, i, j):
        """The raster that has at (p, q) this one's cell (i[p], j[q]), 0 where that is none of its cells. `j` runs up."""
        got = Runs((len(i), len(j)))
        there = (i >= 0) & (i < self.shape[0])
        at = np.where(there, i, 0) * self.across
        lo = np.searchsorted(self.a, at, 'left')
        line, k = _each(lo, np.where(there, np.searchsorted(self.a, at + self.across, 'left') - lo, 0))
        a = np.searchsorted(j, self.a[k] - at[line], 'left')
        b = np.searchsorted(j, self.b[k] - at[line], 'left')
        on = a < b
        line = line[on] * got.across
        a, b = line + a[on], line + b[on]
        got.a, got.b, *v = joined(a, b) if self.v is None else largest(a, b, self.v[k[on]])
        got.v = v[0] if v else None
        return got

    def squares(self, q):
        """Of a raster of True and False: the cells some square of `q` x `q` cells, all of them True, covers."""
        a, b = self.a, self.b
        for k in range(1, q):
            a, b, _of = common(a, b, self.a - k * self.across, self.b - k * self.across)
        on = b - a >= q
        a, b = a[on], b[on]
        return self._like(*joined(np.concatenate([a + k * self.across for k in range(q)]),
                                  np.concatenate([b + k * self.across for k in range(q)])))

    def rim(self):
        """(i, j) of the cells that have one of 0 beside them, or the raster's edge: off the edge counts as 0."""
        a, b = self.a, self.b
        for off in (-self.across, self.across):
            a, b, _of = common(a, b, self.a + off, self.b + off)
        # (the cells whose neighbours on both lines are there, less the first and the last of each run)
        a, b, _of = common(a, b, self.a + 1, self.b - 1)
        on = a < b
        a, b, _of = less(self.a, self.b, a[on], b[on])
        _of, at = _each(a, b - a)
        return np.divmod(at, self.across)

    def pieces(self, eight):
        """(the raster of the numbers of its connected pieces, how many): by the four neighbours of a cell or, with
        `eight`, by all eight, numbered from 1 by their first cells, line after line -- as ndimage.label numbers them."""
        reach = 1 if eight else 0
        a, b, n = self.a, self.b, self.a.size
        lo = np.searchsorted(b, a + self.across - reach, 'right')
        u, v = _each(lo, np.maximum(np.searchsorted(a, b + self.across + reach, 'left') - lo, 0))
        root = united(n, u, v)
        head = root == np.arange(n)
        return self._like(a, b, np.cumsum(head, dtype=np.int32)[root]), int(np.count_nonzero(head))


class Grid:
    """The points x0 + (i + 0.5) step, y0 + (j + 0.5) step of a raster of `shape`, and the runs shapes take of them."""
    __slots__ = ('x0', 'y0', 'step', 'shape')

    #: A point this near an edge, in steps, is measured by itself, as is one near the end of a nearly upright slant.
    _NEAR = 1e-5
    _MANY = 300000

    def __init__(self, x0, y0, step, shape):
        self.x0, self.y0, self.step, self.shape = x0, y0, step, (int(shape[0]), int(shape[1]))

    def key(self):
        return self.x0, self.y0, self.step, self.shape

    def _runs(self, a, b):
        got = Runs(self.shape)
        if a:
            got.a, got.b = joined(np.concatenate(a), np.concatenate(b), jumbled=True)
        return got

    def everywhere(self):
        a = np.arange(self.shape[0], dtype=np.int64) * (self.shape[1] + 2)
        got = Runs(self.shape)
        got.a, got.b = a, a + self.shape[1]
        return got

    def _crossings(self, rings):
        """(line, the first point past it) of every crossing of a line of points with an edge of the rings, and the ring
        each is of. A point on an edge falls as the scanline kernel lets it (obstacle_map._scanline_inside_rows): right of
        a slanted or upright edge, above a level one."""
        q = [np.asarray(r, dtype=np.float64) for r in rings]
        x1, y1 = np.concatenate([r[:, 0] for r in q]), np.concatenate([r[:, 1] for r in q])
        x2, y2 = np.concatenate([np.roll(r[:, 0], -1) for r in q]), np.concatenate([np.roll(r[:, 1], -1) for r in q])
        ring = np.repeat(np.arange(len(q), dtype=np.int64), [len(r) for r in q])
        xs = self.x0 + (np.arange(self.shape[0]) + 0.5) * self.step
        i0 = np.searchsorted(xs, np.minimum(x1, x2), 'left')
        e, i = _each(i0, np.searchsorted(xs, np.maximum(x1, x2), 'left') - i0)
        x1, y1, x2, y2, x = x1[e], y1[e], x2[e], y2[e], xs[i]
        at = ((y2 - y1) * (x - x1) / (x2 - x1) + y1 - self.y0) / self.step - 0.5
        j = np.ceil(at)
        near = np.flatnonzero(np.abs(at - np.rint(at)) < self._NEAR)
        if near.size:
            r = np.rint(at[near])
            y = self.y0 + (r + 0.5) * self.step
            x1, y1, x2, y2, x = x1[near], y1[near], x2[near], y2[near], x[near]
            with np.errstate(divide='ignore', invalid='ignore'):
                left = x < (x2 - x1) * (y - y1) / (y2 - y1) + x1
            above = np.where(y >= np.maximum(y1, y2), True, np.where(y < np.minimum(y1, y2), False,
                                                                    left == ((y2 > y1) == (x2 > x1))))
            j[near] = np.where(above, r, r + 1)
        return i, np.clip(j, 0, self.shape[1]).astype(np.int64), ring[e]

    def inside(self, *groups):
        """The points inside one of `groups`, each a list of rings read even-odd all together."""
        rings = [(k, r) for k, group in enumerate(groups) for r in group if len(r) >= 3]
        got = Runs(self.shape)
        if rings:
            i, j, ring = self._crossings([r for _k, r in rings])
            whole = self.shape[0] * got.across
            at = np.sort(np.array([k for k, _r in rings], dtype=np.int64)[ring] * whole + i * got.across + j) % whole
            a, b = at[0::2], at[1::2]
            on = a < b
            got.a, got.b = joined(a[on], b[on])
        return got

    def inside_each(self, rings):
        """The raster of the number, from 1, of the first of `rings` each point is inside of."""
        got = Runs(self.shape, v=np.zeros(0, dtype=np.int32))
        n = len(rings)
        here = [k for k, r in enumerate(rings) if len(r) >= 3]
        if here:
            i, j, ring = self._crossings([rings[k] for k in here])
            whole = self.shape[0] * got.across
            of, at = np.divmod(np.sort(ring * whole + i * got.across + j), whole)
            a, b = at[0::2], at[1::2]
            on = a < b
            a, b, v = largest(a[on], b[on], (n - np.asarray(here)[of[0::2][on]]).astype(np.int32))
            got.a, got.b, got.v = a, b, n + 1 - v
        return got

    def _stretch(self, a, b, k, i, lo, hi, tol, on_it):
        """The points of the lines `i` from y = `lo` to `hi` (NaN: none), as runs onto `a`, `b`; one within `tol` of an end
        is asked by itself (`on_it`: of the shapes `k`, at the points (i, j))."""
        there = np.flatnonzero(lo <= hi)
        if not there.size:
            return
        k, i, lo, hi = k[there], i[there], (lo[there] - self.y0) / self.step - 0.5, (hi[there] - self.y0) / self.step - 0.5
        tol = tol if np.isscalar(tol) else tol[k]
        j0, j1 = np.ceil(lo), np.floor(hi) + 1
        for f, j, off in ((lo, j0, 0), (hi, j1, 1)):
            r = np.rint(f)
            near = np.flatnonzero(np.abs(f - r) < tol)
            if near.size:
                r = r[near]
                yes = on_it(k[near], i[near], r)
                j[near] = np.where(yes, r + off, r + 1 - off)
        j0, j1 = np.maximum(j0, 0).astype(np.int64), np.minimum(j1, self.shape[1]).astype(np.int64)
        on = j0 < j1
        line = i[on] * (self.shape[1] + 2)
        a.append(line + j0[on])
        b.append(line + j1[on])

    def _lines(self, lo, hi, R):
        """(which shape, line) of the lines of points a shape from x = `lo` to `hi`, `R` wider, can reach."""
        i0 = np.maximum(np.floor((lo - R - self.x0) / self.step - 0.5), 0).astype(np.int64)
        i1 = np.minimum(np.ceil((hi + R - self.x0) / self.step - 0.5) + 1, self.shape[0]).astype(np.int64)
        k, i = _each(i0, np.maximum(i1 - i0, 0))
        return k, i, self.x0 + (i + 0.5) * self.step

    def _point(self, i, j):
        return self.x0 + (i + 0.5) * self.step, self.y0 + (j + 0.5) * self.step

    def _turns(self, segments):
        """`segments` in so many turns that none has many more than `_MANY` lines of points to ask about: at once, those of a large board's copper
        took half a gigabyte for a moment."""
        if segments is None or not len(segments):
            return []
        lines = np.cumsum((np.abs(segments[:, 2] - segments[:, 0]) + 2 * segments[:, 4]) / self.step + 2.0)
        return np.split(segments, np.searchsorted(lines, np.arange(self._MANY, lines[-1], self._MANY)))

    def near(self, segments=None, rects=None):
        """The points nearer than R to one of `segments`, rows (x1, y1, x2, y2, R), or of `rects`, rows (x, y, half
        length, half width, cosine, sine, R) of rectangles turned about their middles; and those in the rectangles."""
        a, b = [], []
        with np.errstate(invalid='ignore', divide='ignore'):
            for segments in self._turns(segments):
                x1, y1, x2, y2, R = segments.T
                ux, uy = x2 - x1, y2 - y1
                l2 = ux * ux + uy * uy
                k, i, X = self._lines(np.minimum(x1, x2), np.maximum(x1, x2), R)
                lo, hi = _across_a_capsule(X - x1[k], ux[k], uy[k], R[k])

                def on_it(k, i, j):
                    x, y = self._point(i, j)
                    dx, dy, vx, vy, n = x - x1[k], y - y1[k], ux[k], uy[k], l2[k]
                    t = np.where(n > 0, np.clip((dx * vx + dy * vy) / np.where(n > 0, n, 1.0), 0.0, 1.0), 0.0)
                    dx, dy = dx - t * vx, dy - t * vy
                    return dx * dx + dy * dy < R[k] * R[k]
                # (where a slant is all but upright the crossing is as much less sure of its place)
                tol = self._NEAR + np.where(ux != 0, 1e-13 * np.abs(uy) / np.where(ux != 0, np.abs(ux), 1.0), 0.0) / self.step
                self._stretch(a, b, k, i, lo + y1[k], hi + y1[k], tol, on_it)
            if rects is not None and len(rects):
                level = (rects[:, 4] == 1.0) & (rects[:, 5] == 0.0)
                self._near_level(a, b, rects[level])
                self._near_turned(a, b, rects[~level])
        return self._runs(a, b)

    def _near_level(self, a, b, rects):
        x, y, hx, hy, _c, _s, R = rects.T
        k, i, X = self._lines(x - hx, x + hx, R)
        off = np.maximum(np.abs(X - x[k]) - hx[k], 0.0)
        left = R[k] * R[k] - off * off
        h = hy[k] + np.sqrt(np.where((left > 0) | (off == 0), left, np.nan))

        def on_it(k, i, j):
            px, py = self._point(i, j)
            ox, oy = np.maximum(np.abs(px - x[k]) - hx[k], 0.0), np.maximum(np.abs(py - y[k]) - hy[k], 0.0)
            return (ox * ox + oy * oy < R[k] * R[k]) | (ox + oy == 0)
        self._stretch(a, b, k, i, y[k] - h, y[k] + h, self._NEAR, on_it)

    def _near_turned(self, a, b, rects):
        x, y, hx, hy, c, s, R = rects.T
        k, i, X = self._lines(x - np.hypot(hx, hy), x + np.hypot(hx, hy), R)
        lo, hi = np.full(k.size, np.nan), np.full(k.size, np.nan)
        # (what it reaches is convex: from the lowest to the highest any of its sides does)
        corner = [(x + p * hx * c - q * hy * s, y + p * hx * s + q * hy * c) for p, q in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        for (x1, y1), (x2, y2) in zip(corner, corner[1:] + corner[:1]):
            low, high = _across_a_capsule(X - x1[k], (x2 - x1)[k], (y2 - y1)[k], np.maximum(R[k], 1e-9))
            lo, hi = np.fmin(lo, low + y1[k]), np.fmax(hi, high + y1[k])

        def on_it(k, i, j):
            px, py = self._point(i, j)
            dx, dy = px - x[k], py - y[k]
            ox, oy = np.maximum(np.abs(dx * c[k] + dy * s[k]) - hx[k], 0.0), np.maximum(np.abs(dy * c[k] - dx * s[k]) - hy[k], 0.0)
            return (ox * ox + oy * oy < R[k] * R[k]) | (ox + oy == 0)
        self._stretch(a, b, k, i, lo, hi, self._NEAR, on_it)


def _across_a_capsule(dx, ux, uy, R):
    """Where the upright line at `dx` from a segment's first point runs nearer than `R` to the segment (ux, uy): from which
    y to which, past that point; NaN where it does not."""
    length = np.sqrt(ux * ux + uy * uy)
    lean = -uy * np.sign(ux) / np.where(length > 0, length, 1.0)          # (x of the normal on the upper side)
    out = []
    for side in (-1.0, 1.0):
        # (the highest point is over the place of the segment whose normal points at it, or over an end)
        t = np.where(ux != 0, (dx - side * R * lean) / np.where(ux != 0, ux, 1.0), np.where(side * uy > 0, 1.0, 0.0))
        t = np.clip(t, 0.0, 1.0)
        off = dx - t * ux
        left = R * R - off * off
        out.append(t * uy + side * np.sqrt(np.where(left > 0, left, np.nan)))
    return out
