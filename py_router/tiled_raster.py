"""A raster too large to be held whole, kept by square tiles.

The fill model of a pour (plane_fill_model.ZoneFillModel) is a raster of cells half the pour's minimum width across: a
600 x 500 mm board's plane at 0.1 mm is 120 million of them, 5 GB while it was labelled and 1 GB a pour afterwards. Most
of it says one thing over and over. Here a tile all of one value IS that value, and any other holds for each of its cells
which of the tile's few values it has, a bit a plane: a tile of fill and no fill is one bit a cell. So a raster takes
what is on the board, not what the board measures.

A window is read (`get`, or `raster[i0:i1, j0:j1]`) as a plain array of its own and written with `put`; a tile is
replaced, never changed, so a copy shares every tile until one of the two writes it. `label_tiles` numbers the connected
pieces of a boolean raster exactly as ndimage.label numbers those of the whole array."""
from __future__ import annotations

import numpy as np

#: Cells of a tile along each side.
SIDE = 256

_TWO = np.array([False, True])


def packed(a, dtype):
    """The cells `a` of a tile as they are kept: their value where they have one, else (the tile's values, for each cell
    which of them it has: a bit a plane)."""
    if a.dtype == bool:
        n = int(np.count_nonzero(a))
        return bool(n) if n in (0, a.size) else (_TWO, np.packbits(a, axis=1)[None])
    lo, hi = int(a.min()), int(a.max())
    if lo == hi:
        return lo
    top = a == hi
    if int(np.count_nonzero(top)) + int(np.count_nonzero(a == lo)) == a.size:
        return np.array([lo, hi], dtype=dtype), np.packbits(top, axis=1)[None]
    off = a.astype(np.int64) - lo
    has = np.zeros(hi - lo + 1, dtype=bool)
    has[off] = True
    values = np.flatnonzero(has)
    which = (np.cumsum(has) - 1)[off]
    return ((values + lo).astype(dtype),
            np.stack([np.packbits((which >> k & 1).astype(bool), axis=1)
                      for k in range(int(values.size - 1).bit_length())]))


def _read(tile, r0, r1, c0, c1, out):
    """The cells [r0:r1) x [c0:c1) of `tile`, written into `out`."""
    if not isinstance(tile, tuple):
        out[...] = tile
        return
    values, planes = tile
    b = c0 // 8
    bits = np.unpackbits(planes[:, r0:r1, b:(c1 + 7) // 8], axis=2)[:, :, c0 - 8 * b:c1 - 8 * b]
    if values is _TWO:
        out[...] = bits[0]
        return
    which = bits[0].astype(np.uint16) if len(planes) < 17 else bits[0].astype(np.int64)
    for k in range(1, len(planes)):
        which |= bits[k].astype(which.dtype) << k
    out[...] = values[which]


class TiledRaster:
    """A raster of `shape` kept by tiles (see the module), all `value` to begin with."""
    __slots__ = ('shape', 'dtype', 'side', 'across', 'tiles')

    def __init__(self, shape, dtype, side=SIDE, value=0):
        self.shape = int(shape[0]), int(shape[1])
        self.dtype, self.side = np.dtype(dtype), int(side)
        self.across = -(-self.shape[1] // self.side)
        self.tiles = [value] * (-(-self.shape[0] // self.side) * self.across)

    def copy(self):
        got = TiledRaster.__new__(TiledRaster)
        got.shape, got.dtype, got.side, got.across = self.shape, self.dtype, self.side, self.across
        got.tiles = list(self.tiles)
        return got

    def box(self, k):
        """(i0, i1, j0, j1): the cells of the tile `tiles[k]`."""
        s, (a, b) = self.side, divmod(k, self.across)
        return a * s, min(self.shape[0], (a + 1) * s), b * s, min(self.shape[1], (b + 1) * s)

    def boxes_of_tiles(self):
        """(k, i0, i1, j0, j1) of every tile: its place in `tiles` and the cells it holds."""
        for k in range(len(self.tiles)):
            yield (k, *self.box(k))

    def met(self, i0, i1, j0, j1):
        """The tiles the window meets: (k, the window's part in the tile, the same part in the window)."""
        s = self.side
        if i0 >= i1 or j0 >= j1:
            return
        for a in range(i0 // s, (i1 - 1) // s + 1):
            p0, p1 = max(i0, a * s), min(i1, (a + 1) * s)
            for b in range(j0 // s, (j1 - 1) // s + 1):
                q0, q1 = max(j0, b * s), min(j1, (b + 1) * s)
                yield (a * self.across + b, (p0 - a * s, p1 - a * s, q0 - b * s, q1 - b * s),
                       (slice(p0 - i0, p1 - i0), slice(q0 - j0, q1 - j0)))

    def get(self, i0, i1, j0, j1):
        """The window [i0:i1) x [j0:j1), an array of its own."""
        out = np.empty((max(0, i1 - i0), max(0, j1 - j0)), dtype=self.dtype)
        for k, part, here in self.met(i0, i1, j0, j1):
            _read(self.tiles[k], *part, out[here])
        return out

    def one_value(self, i0, i1, j0, j1):
        """The value every tile the window meets is made of, or None where they are not of one."""
        seen = {t if not isinstance(t, tuple) else None for t in (self.tiles[k] for k, _p, _h in self.met(i0, i1, j0, j1))}
        return seen.pop() if len(seen) == 1 else None

    def put(self, i0, i1, j0, j1, v):
        """Write the window [i0:i1) x [j0:j1): an array of its shape, or one value."""
        v = np.broadcast_to(np.asarray(v), (max(0, i1 - i0), max(0, j1 - j0)))
        s, (n_i, n_j) = self.side, self.shape
        for k, (r0, r1, c0, c1), here in self.met(i0, i1, j0, j1):
            a, b = divmod(k, self.across)
            h, w = min(s, n_i - a * s), min(s, n_j - b * s)
            if (r1 - r0, c1 - c0) == (h, w):
                self.tiles[k] = packed(v[here], self.dtype)
                continue
            was, new = self.tiles[k], v[here]
            if self.dtype == bool and isinstance(was, tuple):
                # (a bit a cell already: the bytes the window meets, in a copy)
                planes, q = was[1].copy(), c0 // 8
                u = np.unpackbits(planes[0, r0:r1, q:(c1 + 7) // 8], axis=1)
                u[:, c0 - 8 * q:c1 - 8 * q] = new
                planes[0, r0:r1, q:(c1 + 7) // 8] = np.packbits(u, axis=1)
                self.tiles[k] = _TWO, planes
                continue
            if not isinstance(was, tuple) and (new == was).all():
                continue
            cells = np.empty((h, w), dtype=self.dtype)
            _read(was, 0, h, 0, w, cells)
            cells[r0:r1, c0:c1] = new
            self.tiles[k] = packed(cells, self.dtype)

    def at(self, i, j):
        """The cells at the indices `i`, `j`, broadcast together as numpy's own indexing has it."""
        s = self.side
        if isinstance(i, (int, np.integer)) and isinstance(j, (int, np.integer)):
            tile = self.tiles[int(i) // s * self.across + int(j) // s]
            if not isinstance(tile, tuple):
                return tile
            r, c = int(i) % s, int(j) % s
            return tile[0][sum((int(p[r, c >> 3]) >> (7 - (c & 7)) & 1) << n for n, p in enumerate(tile[1]))]
        i, j = np.asarray(i), np.asarray(j)
        if i.ndim == 2 and i.shape[1] == 1 and (j.ndim == 1 or j.ndim == 2 and j.shape[0] == 1):
            return self._crossed(i[:, 0], j.reshape(-1))
        i, j = np.broadcast_arrays(i, j)
        out = np.empty(i.shape, dtype=self.dtype)
        if not out.size:
            return out
        flat, i, j = out.reshape(-1), i.reshape(-1), j.reshape(-1)
        of = i // s * self.across + j // s
        order = np.argsort(of, kind='stable')
        cuts = np.flatnonzero(np.diff(of[order])) + 1
        for here in np.split(order, cuts):
            tile = self.tiles[int(of[here[0]])]
            if not isinstance(tile, tuple):
                flat[here] = tile
                continue
            r, c = i[here] % s, j[here] % s
            which = np.zeros(here.size, dtype=np.int64)
            for n, p in enumerate(tile[1]):
                which |= (p[r, c >> 3].astype(np.int64) >> (7 - (c & 7)) & 1) << n
            flat[here] = tile[0][which]
        return flat.reshape(out.shape)

    def _crossed(self, rows, cols):
        """The cells where `rows` cross `cols` (np.ix_), a tile at a time."""
        out = np.empty((rows.size, cols.size), dtype=self.dtype)
        s = self.side
        by_a, by_b = rows // s, cols // s
        for a in np.unique(by_a).tolist():
            ri = np.flatnonzero(by_a == a)
            for b in np.unique(by_b).tolist():
                ci = np.flatnonzero(by_b == b)
                tile = self.tiles[a * self.across + b]
                if isinstance(tile, tuple):
                    tile = self.get(*self.box(a * self.across + b))[np.ix_(rows[ri] - a * s, cols[ci] - b * s)]
                out[np.ix_(ri, ci)] = tile
        return out

    def __getitem__(self, at):
        i, j = at
        if isinstance(i, slice) and isinstance(j, slice):
            i0, i1, di = i.indices(self.shape[0])
            j0, j1, dj = j.indices(self.shape[1])
            if di != 1 or dj != 1:
                raise IndexError('a raster kept by tiles is read a window at a time, not in steps')
            return self.get(i0, i1, j0, j1)
        return self.at(i, j)

    def __setitem__(self, at, v):
        i, j = at
        i0, i1, _ = i.indices(self.shape[0])
        j0, j1, _ = j.indices(self.shape[1])
        self.put(i0, i1, j0, j1, v)

    def clear_cells(self, i, j):
        """Set the cells at the index arrays `i`, `j` to 0."""
        if not len(i):
            return
        of = i // self.side * self.across + j // self.side
        order = np.argsort(of, kind='stable')
        for here in np.split(order, np.flatnonzero(np.diff(of[order])) + 1):
            box = self.box(int(of[here[0]]))
            cells = self.get(*box)
            cells[i[here] - box[0], j[here] - box[2]] = 0
            self.put(*box, cells)

    # -- the whole of it, for a reader that asks for all: right, at the cost of holding it --------------------------------

    def all(self):
        """The whole raster as one array."""
        return self.get(0, self.shape[0], 0, self.shape[1])

    def any(self):
        """Whether a cell of a raster of True and False is True."""
        return any(t is True or isinstance(t, tuple) and bool(t[1].any()) for t in self.tiles)

    def __array__(self, dtype=None, copy=None):
        a = self.all()
        return a if dtype is None else a.astype(dtype)

    def __eq__(self, v):
        return self.all() == v

    def __ne__(self, v):
        return self.all() != v

    def __gt__(self, v):
        return self.all() > v

    __hash__ = None

    # -- and a tile at a time ---------------------------------------------------------------------------------------------

    def mapped(self, table, dtype=None):
        """The raster of `table[v]` for every value v of this one (no tile's cells are read)."""
        got, table = self.copy(), np.asarray(table)
        if dtype is not None:
            got.dtype = np.dtype(dtype)
        two = got.dtype == bool
        for k, t in enumerate(self.tiles):
            if not isinstance(t, tuple):
                got.tiles[k] = table[int(t)].item()
                continue
            values = table[t[0].astype(np.int64)].astype(got.dtype)
            if (values == values[0]).all():
                got.tiles[k] = values[0].item()
            elif two:
                got.tiles[k] = (_TWO, t[1]) if len(t[1]) == 1 and values[1] else \
                    packed(table[self.get(*self.box(k)).astype(np.int64)].astype(bool), got.dtype)
            else:
                got.tiles[k] = values, t[1]
        return got

    def counts(self, n):
        """How many cells each of the values 0..n has."""
        out = np.zeros(n + 1, dtype=np.int64)
        for k, i0, i1, j0, j1 in self.boxes_of_tiles():
            t = self.tiles[k]
            if isinstance(t, tuple):
                out += np.bincount(self.get(i0, i1, j0, j1).astype(np.int64).reshape(-1), minlength=n + 1)
            else:
                out[int(t)] += (i1 - i0) * (j1 - j0)
        return out

    def value_boxes(self):
        """{value: (i0, i1, j0, j1)}: the index box (half-open) of the cells of each value but 0."""
        out = {}
        for k, i0, i1, j0, j1 in self.boxes_of_tiles():
            t = self.tiles[k]
            if not isinstance(t, tuple):
                found = [(int(t), i0, i1, j0, j1)] if t else []
            else:
                cells = self.get(i0, i1, j0, j1)
                ii, jj = np.nonzero(cells)
                if not ii.size:
                    continue
                v = cells[ii, jj]
                order = np.argsort(v, kind='stable')
                ii, jj, v = ii[order], jj[order], v[order]
                at = np.concatenate(([0], np.flatnonzero(np.diff(v)) + 1))
                found = list(zip(v[at].tolist(), (i0 + np.minimum.reduceat(ii, at)).tolist(),
                                 (i0 + 1 + np.maximum.reduceat(ii, at)).tolist(), (j0 + np.minimum.reduceat(jj, at)).tolist(),
                                 (j0 + 1 + np.maximum.reduceat(jj, at)).tolist()))
            for v, a0, a1, b0, b1 in found:
                w = out.get(v)
                out[v] = (a0, a1, b0, b1) if w is None else (min(w[0], a0), max(w[1], a1), min(w[2], b0), max(w[3], b1))
        return out

    def blocks(self, q, other=None):
        """[(i, j)], in order: the squares of `q` cells a side (a divisor of a tile's) that hold a cell that is not 0 --
        or, with `other`, one in which the two differ."""
        out = []
        for k, i0, i1, j0, j1 in self.boxes_of_tiles():
            t = self.tiles[k]
            if other is not None:
                o = other.tiles[k]
                if t is o or not (isinstance(t, tuple) or isinstance(o, tuple) or t != o):
                    continue
                cells = self.get(i0, i1, j0, j1) != other.get(i0, i1, j0, j1)
            elif not isinstance(t, tuple) and not t:
                continue
            else:
                cells = self.get(i0, i1, j0, j1) != 0
            ii, jj = np.nonzero(np.add.reduceat(np.add.reduceat(cells, np.arange(0, i1 - i0, q), axis=0, dtype=np.int64),
                                                np.arange(0, j1 - j0, q), axis=1))
            out.extend(zip((ii + i0 // q).tolist(), (jj + j0 // q).tolist()))
        return sorted(out)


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


def _seam_pairs(a, b, eight):
    """The pieces that touch across a seam, by the two lines of cells that lie along it: (u, v), each pair once a run."""
    us, vs = [], []
    for x, y in ((a, b), (a[:-1], b[1:]), (a[1:], b[:-1])) if eight else ((a, b),):
        on = np.flatnonzero((x > 0) & (y > 0))
        u, v = x[on], y[on]
        if u.size:
            new = np.ones(u.size, dtype=bool)
            new[1:] = (u[1:] != u[:-1]) | (v[1:] != v[:-1])
            us.append(u[new])
            vs.append(v[new])
    return us, vs


class Pieces:
    """The connected pieces of a boolean raster (label_tiles): `ids`, the raster of the number of the part of a piece
    each cell lies in, a part being what one tile sees of it; for each part (from 1; entry 0 is unused) `number`, that of
    its piece, from 1 in the order of the pieces' first cells; and for each piece, from 1, `first`, the flat index of its
    first cell, and `box`, [i0, i1, j0, j1] of its cells, half-open (None where it was not asked for)."""
    __slots__ = ('ids', 'n', 'number', 'first', 'box')

    def raster(self, dtype=np.int32):
        """The raster of the pieces' numbers: what ndimage.label makes of the whole array."""
        return self.ids.mapped(self.number, dtype)


def label_tiles(mask, eight, label, first_cells, part_boxes=None):
    """The connected `Pieces` of the boolean TiledRaster `mask`, by the four neighbours of a cell or, with `eight`, by
    all eight, numbered as ndimage.label numbers those of the whole array: by their first cells in raster order. Each tile
    is labelled by itself and the parts are joined over the seams. `label` (cells) -> (labels, n) is the labeller of one
    tile, `first_cells` (labels, n) -> the flat index of each label's first cell; `part_boxes` (labels, n) -> [(i0, i1,
    j0, j1)] of the labels 1..n where the pieces' boxes are wanted."""
    n_i, n_j = mask.shape
    s = mask.side
    got = Pieces()
    got.ids = TiledRaster(mask.shape, np.int32, s)
    n = 0
    firsts, boxes = [np.zeros(1, dtype=np.int64)], []
    # (the first and the last line of cells of each row, and of each column, of tiles)
    n_a, n_b = -(-n_i // s), mask.across
    rows = np.zeros((2, n_a, n_j), dtype=np.int32)
    cols = np.zeros((2, n_b, n_i), dtype=np.int32)
    for k, i0, i1, j0, j1 in mask.boxes_of_tiles():
        t = mask.tiles[k]
        a, b = divmod(k, mask.across)
        if not isinstance(t, tuple):
            if not t:
                continue
            n += 1
            got.ids.tiles[k] = n
            rows[:, a, j0:j1] = n
            cols[:, b, i0:i1] = n
            firsts.append(np.array([i0 * n_j + j0], dtype=np.int64))
            boxes.append([(i0, i1, j0, j1)])
            continue
        lab, m = label(mask.get(i0, i1, j0, j1))
        if not m:
            continue
        r, c = np.divmod(first_cells(lab, m)[1:], j1 - j0)
        firsts.append((i0 + r) * n_j + j0 + c)
        if part_boxes is not None:
            boxes.append([(i0 + p0, i0 + p1, j0 + q0, j0 + q1) for p0, p1, q0, q1 in part_boxes(lab, m)])
        lab = np.where(lab > 0, lab + n, 0)
        got.ids.tiles[k] = packed(lab, np.int32)
        rows[0, a, j0:j1], rows[1, a, j0:j1] = lab[0], lab[-1]
        cols[0, b, i0:i1], cols[1, b, i0:i1] = lab[:, 0], lab[:, -1]
        n += m
    us, vs = [], []
    for before, after in [(rows[1, a], rows[0, a + 1]) for a in range(n_a - 1)] + [
            (cols[1, b], cols[0, b + 1]) for b in range(n_b - 1)]:
        u, v = _seam_pairs(before, after, eight)
        us += u
        vs += v
    none = np.zeros(0, dtype=np.int64)
    root = united(n + 1, np.concatenate(us).astype(np.int64) if us else none, np.concatenate(vs).astype(np.int64) if vs else none)
    first = np.concatenate(firsts)
    low = np.full(n + 1, np.iinfo(np.int64).max, dtype=np.int64)
    np.minimum.at(low, root, first)
    heads = np.flatnonzero(root == np.arange(n + 1))[1:]
    heads = heads[np.argsort(low[heads], kind='stable')]
    of = np.zeros(n + 1, dtype=np.int64)
    of[heads] = np.arange(1, heads.size + 1)
    got.n, got.number = int(heads.size), of[root]
    got.first = np.concatenate((np.zeros(1, dtype=np.int64), low[heads]))
    got.box = None
    if part_boxes is not None:
        box = np.array([(0, 0, 0, 0)] + [q for part in boxes for q in part], dtype=np.int64).reshape(-1, 4)
        got.box = np.empty((got.n + 1, 4), dtype=np.int64)
        for q, (ufunc, start) in enumerate(((np.minimum, np.iinfo(np.int64).max), (np.maximum, -1)) * 2):
            line = np.full(got.n + 1, start, dtype=np.int64)
            ufunc.at(line, got.number[1:], box[1:, q])
            got.box[:, q] = line
    return got
