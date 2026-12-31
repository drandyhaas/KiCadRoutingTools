#!/usr/bin/env python3
"""What a lane's taut string is pulled against (#622): `Obstacles`, the copper
in its way as discs and capsules with a grid to look them up, and the string's
own small steps (`densify`, `shortcut`, the distances). The strings are pulled
in taut_fast.py; braid.py builds each lane's obstacles.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
if HERE not in sys.path:
    sys.path.append(HERE)            # append, never insert: awx must not
                                     # shadow a py_router module
import rules as _rules  # noqa: E402  ONE source for every design rule

# ONE SOURCE: rules.py. A stage installs them (rules.install_defaults);
# a module imported without an install keeps exactly these values
# (see rules.py, "USING IT").
TRACK = _rules.active().track
SPEC_CLEAR = _rules.active().clearance
                     # the spec clearance. NOT braid.CLEAR, which is
                     # 0.105 -- the spec plus 5um so a hug does not sit
                     # exactly on it. Two different quantities: do not
                     # import one where the other is meant.
MARGIN_OUT = _rules.active().margin_out   # routing margin outside the field
                                         # (= SPEC_CLEAR + TRACK / 2)
FREEZE = 0.35                        # no pushes this close to an endpoint
STEP = 0.12                          # densify step (mm)


def d2(a, b):
    dx, dy = a[0] - b[0], a[1] - b[1]
    return dx * dx + dy * dy


def seg_pt_dist(a, b, p):
    ax, ay = a
    bx, by = b
    px_, py_ = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return math.hypot(px_ - ax, py_ - ay)
    t = max(0.0, min(1.0, ((px_ - ax) * dx + (py_ - ay) * dy) / L2))
    return math.hypot(px_ - (ax + t * dx), py_ - (ay + t * dy))


def seg_seg_dist(a, b, c, e):
    # min distance between segments ab and ce
    if seg_x(a, b, c, e, lo=0.0, hi=1.0):
        return 0.0
    return min(seg_pt_dist(a, b, c), seg_pt_dist(a, b, e),
               seg_pt_dist(c, e, a), seg_pt_dist(c, e, b))


def seg_x(a, b, c, e, lo=0.0, hi=1.0):
    # transversal intersection of ab x ce with params in (lo,hi)
    d1x, d1y = b[0] - a[0], b[1] - a[1]
    d2x, d2y = e[0] - c[0], e[1] - c[1]
    den = d1x * d2y - d1y * d2x
    if abs(den) < 1e-12:
        return None
    t = ((c[0] - a[0]) * d2y - (c[1] - a[1]) * d2x) / den
    u = ((c[0] - a[0]) * d1y - (c[1] - a[1]) * d1x) / den
    if lo < t < hi and lo < u < hi:
        return (a[0] + t * d1x, a[1] + t * d1y)
    return None


class _Overlay:
    """A cell dict of a DERIVED model (Obstacles.exclude): the cells its
    excluded items touch, rewritten (None: the cell left empty), in front
    of the base model's dict -- read as the copy of the base with those
    cells rewritten would be. A copy per derived model was three
    whole-board dicts, ~1.5 MB each on the zynq: a whole-array plan of U1's 297
    balls on three layers derives 538 models and held 800 MB in them."""
    __slots__ = ('base', 'over')

    def __init__(self, base, over):
        if isinstance(base, _Overlay):       # a model derived from a derived one: one level over the root
            base, over = base.base, {**base.over, **over}
        self.base, self.over = base, over

    def get(self, k, d=None):
        if k in self.over:
            v = self.over[k]
            return d if v is None else v
        return self.base.get(k, d)

    def items(self):
        over = self.over
        for k, v in self.base.items():
            if k not in over:
                yield k, v
        for k, v in over.items():
            if v is not None:
                yield k, v

    def values(self):
        return (v for _k, v in self.items())

    def keys(self):
        return (k for k, _v in self.items())

    __iter__ = keys

    def __contains__(self, k):
        return self.get(k) is not None

    def __getitem__(self, k):
        v = self.get(k)
        if v is None:
            raise KeyError(k)
        return v

    def __len__(self):
        return sum(1 for _k in self.keys())


class _Packs:
    """{cell: its geometry (Obstacles._pack_cell)} of a model, a cell's worked out when it is first asked for: of the board's every cell, for a
    model of each net and layer, they were three million tuples, 400 megabytes, and hardly one in a hundred asked"""

    def __init__(self, of):
        self.of, self.got = of, {}

    def get(self, k, default=None):
        v = self.got.get(k, self)
        if v is self:
            of = self.of
            v = self.got[k] = of._pack_cell(k) if k in of._near_d or k in of._near_c else None
        return default if v is None else v

    def cells(self):
        return set(self.of._near_d) | set(self.of._near_c)

    def __len__(self):
        return len(self.cells())

    def items(self):
        return ((k, self.get(k)) for k in self.cells())


class Obstacles:
    """Discs [(x,y,r,name)] + capsules [(a,b,r,name)] with a coarse
    spatial hash for point queries."""

    def __init__(self):
        self.discs = []
        self.caps = []
        self.dnets = []          # net id per disc (None = no net)
        self.cnets = []          # net id per capsule
        self._grid = {}
        self.cell = 1.0

    def signature(self):
        """A hash of the model's content (discs and capsules, rounded to
        0.1 um), so a caller can memoise work that depends only on it."""
        sig = getattr(self, '_sig', None)
        if sig is None:
            import hashlib
            h = hashlib.sha1()
            # a DERIVED model (exclude) hashes its surviving items in
            # order: the same string a model built without them hashes,
            # so the persisted taut memo keyed on it keeps hitting
            xd = getattr(self, '_xd', ())
            xc = getattr(self, '_xc', ())
            for i, (x, y, r, n) in enumerate(self.discs):
                if i in xd:
                    continue
                h.update(f'd{x:.4f},{y:.4f},{r:.4f},{n};'.encode())
            for i, (a, b, r, n) in enumerate(self.caps):
                if i in xc:
                    continue
                h.update(f'c{a[0]:.4f},{a[1]:.4f},{b[0]:.4f},{b[1]:.4f},{r:.4f},{n};'.encode())
            sig = h.hexdigest()          # stable across processes
            self._sig = sig
        return sig

    def add_disc(self, x, y, r, name, net=None):
        self.discs.append((x, y, r, name))
        self.dnets.append(net)

    def add_cap(self, a, b, r, name, net=None):
        self.caps.append((a, b, r, name))
        self.cnets.append(net)

    def _cells_of_disc(self, i):
        x, y, r, _n = self.discs[i]
        return [(gx, gy)
                for gx in range(int((x - r - 0.3) / self.cell),
                                int((x + r + 0.3) / self.cell) + 1)
                for gy in range(int((y - r - 0.3) / self.cell),
                                int((y + r + 0.3) / self.cell) + 1)]

    def _cells_of_cap(self, i):
        a, b, r, _n = self.caps[i]
        x0, x1 = min(a[0], b[0]) - r - 0.3, max(a[0], b[0]) + r + 0.3
        y0, y1 = min(a[1], b[1]) - r - 0.3, max(a[1], b[1]) + r + 0.3
        return [(gx, gy)
                for gx in range(int(x0 / self.cell), int(x1 / self.cell) + 1)
                for gy in range(int(y0 / self.cell), int(y1 / self.cell) + 1)]

    def _pack_cell(self, k):
        dd = tuple((self.discs[i][0], self.discs[i][1], self.discs[i][2])
                   for i in self._near_d.get(k, ()))
        cc = []
        for ci in self._near_c.get(k, ()):
            (ax, ay), (bx, by), r, _n = self.caps[ci]
            dx, dy = bx - ax, by - ay
            cc.append((ax, ay, dx, dy, dx * dx + dy * dy, r))
        return (dd, tuple(cc))

    def exclude(self, nets, where=None):
        """This model without the items of `nets` (those of them
        `where(item)` names, when given: an item is a disc (x, y, r, name)
        or a capsule (a, b, r, name)), as a DERIVED model
        that shares the built index and rewrites only the cells those
        items touch. A plan judges 35 nets against the same board and
        each net's model differs from the next's by that net's own few
        pads and vias -- 140 full builds per board, 111 s of a 250 s
        K35 fanout stage (2026-09-06 profile). The candidate order in
        every cell is the base's order with the excluded items removed,
        which is the order a build without them would produce, so
        point_violation and seg_clear answer bit-identically. The
        rewritten cells stand in front of the base's own (_Overlay): the
        derived model holds those cells alone. A model derived from a
        derived one is without both's items."""
        nets = set(nets)
        out = Obstacles.__new__(Obstacles)
        out.discs, out.caps = self.discs, self.caps
        out.dnets, out.cnets = self.dnets, self.cnets
        out._grid, out._cgrid, out.cell = self._grid, self._cgrid, self.cell
        xd = {i for i, n in enumerate(self.dnets) if n is not None and n in nets
              and (where is None or where(self.discs[i]))}
        xc = {i for i, n in enumerate(self.cnets) if n is not None and n in nets
              and (where is None or where(self.caps[i]))}
        touched = set()
        for i in xd:
            for (gx, gy) in self._cells_of_disc(i):
                for dx_ in (-1, 0, 1):
                    for dy_ in (-1, 0, 1):
                        touched.add((gx + dx_, gy + dy_))
        for i in xc:
            for (gx, gy) in self._cells_of_cap(i):
                for dx_ in (-1, 0, 1):
                    for dy_ in (-1, 0, 1):
                        touched.add((gx + dx_, gy + dy_))
        od, oc = {}, {}
        for k in touched:
            od[k] = tuple(i for i in self._near_d.get(k, ()) if i not in xd) or None
            oc[k] = tuple(i for i in self._near_c.get(k, ()) if i not in xc) or None
        out._near_d = _Overlay(self._near_d, od)
        out._near_c = _Overlay(self._near_c, oc)
        out._pack = _Overlay(self._pack, {k: out._pack_cell(k) if (od[k] or oc[k]) else None for k in touched})
        out._xd = set(getattr(self, '_xd', ())) | xd
        out._xc = set(getattr(self, '_xc', ())) | xc
        return out

    def build(self):
        for i, (x, y, r, _n) in enumerate(self.discs):
            for gx in range(int((x - r - 0.3) / self.cell),
                            int((x + r + 0.3) / self.cell) + 1):
                for gy in range(int((y - r - 0.3) / self.cell),
                                int((y + r + 0.3) / self.cell) + 1):
                    self._grid.setdefault((gx, gy), []).append(i)
        # capsules hashed by their bounding box too: a point query used
        # to walk EVERY capsule (thousands of foreign fanout stubs on a
        # BGA board), which made the spine relaxation cost minutes
        self._cgrid = {}
        for i, (a, b, r, _n) in enumerate(self.caps):
            x0, x1 = min(a[0], b[0]) - r - 0.3, max(a[0], b[0]) + r + 0.3
            y0, y1 = min(a[1], b[1]) - r - 0.3, max(a[1], b[1]) + r + 0.3
            for gx in range(int(x0 / self.cell), int(x1 / self.cell) + 1):
                for gy in range(int(y0 / self.cell), int(y1 / self.cell) + 1):
                    self._cgrid.setdefault((gx, gy), []).append(i)
        # merged 3x3 neighbourhoods, precomputed ONCE. Point queries
        # used to re-concatenate nine cell lists (discs) and build a
        # set (caps) PER CALL -- 760k point_violation calls put 23 s
        # of the K28 braid's 79 s profile in that churn. The disc
        # sequence reproduces the old per-call concatenation order
        # exactly (same dx/dy nesting), so disc results are
        # bit-identical; caps become an order-stable dedupe (the old
        # set had no defined order for equal-depth ties).
        self._near_d = {}
        self._near_c = {}
        centers = {(gx + dx_, gy + dy_)
                   for k in (set(self._grid) | set(self._cgrid))
                   for gx, gy in (k,)
                   for dx_ in (-1, 0, 1) for dy_ in (-1, 0, 1)}
        for (gx, gy) in centers:
            dd, cc = [], []
            for dx_ in (-1, 0, 1):
                for dy_ in (-1, 0, 1):
                    dd.extend(self._grid.get((gx + dx_, gy + dy_), ()))
                    cc.extend(self._cgrid.get((gx + dx_, gy + dy_), ()))
            if dd:
                self._near_d[(gx, gy)] = tuple(dd)
            if cc:
                self._near_c[(gx, gy)] = tuple(dict.fromkeys(cc))
        # flat per-cell geometry packs for point_violation: the same
        # candidates in the same order, but as plain floats with the
        # capsule direction and L2 precomputed -- the 1.3M-call hot
        # loop then runs without per-candidate list indexing, tuple
        # unpacking or seg_pt_dist call frames (measured: numpy per
        # call is 3x SLOWER at these ~14-candidate sizes, so the win
        # is fewer interpreter frames, not vectorisation; arithmetic
        # and order are bit-identical)
        self._pack = _Packs(self)

    def near_discs(self, p):
        return self._near_d.get((int(p[0] / self.cell),
                                 int(p[1] / self.cell)), ())

    def near_caps(self, p):
        return self._near_c.get((int(p[0] / self.cell),
                                 int(p[1] / self.cell)), ())

    def point_violation(self, p, pad=0.0):
        """Deepest violated obstacle at point p -> (depth, push_dir) or
        None. `pad` inflates every obstacle radius (e.g. for a via body
        wider than the track the margins were built for).

        The built path runs on the per-cell geometry packs: identical
        candidates, identical order, identical arithmetic (math.hypot
        kept -- numpy measured 3x SLOWER per call at ~14 candidates),
        just no per-candidate indexing/unpacking/call frames, and the
        push direction computed once for the winner instead of per
        improvement. Bit-identical results, ~2x fewer frames."""
        pk = getattr(self, '_pack', None)
        if pk is not None:
            px, py = p
            cell = pk.get((int(px / self.cell), int(py / self.cell)))
            if cell is None:
                return None
            discs, caps = cell
            hyp = math.hypot
            best = 0.0
            wdisc = wcap = None
            for x, y, r in discs:
                d = hyp(px - x, py - y)
                depth = r + pad - d
                if depth > best:
                    best = depth
                    wdisc = (x, y, d)
            for ax, ay, dx, dy, L2, r in caps:
                if L2 < 1e-12:
                    tt = 0.0
                else:
                    tt = ((px - ax) * dx + (py - ay) * dy) / L2
                    if tt < 0.0:
                        tt = 0.0
                    elif tt > 1.0:
                        tt = 1.0
                d = hyp(px - (ax + tt * dx), py - (ay + tt * dy))
                depth = r + pad - d
                if depth > best:
                    best = depth
                    wdisc = None
                    wcap = (ax, ay, dx, dy, L2, tt, d)
            if wcap is not None:
                ax, ay, dx, dy, L2, tt, d = wcap
                cx, cy = ax + tt * dx, ay + tt * dy
                if d < 1e-9:
                    dirv = (-dy / math.sqrt(L2), dx / math.sqrt(L2)) \
                        if L2 > 1e-12 else (1.0, 0.0)
                else:
                    dirv = ((px - cx) / d, (py - cy) / d)
                return (best, dirv)
            if wdisc is not None:
                x, y, d = wdisc
                dirv = (1.0, 0.0) if d < 1e-9 else \
                    ((px - x) / d, (py - y) / d)
                return (best, dirv)
            return None

    def seg_clear(self, a, b):
        return self.in_way(a, b) is None

    def in_way(self, a, b):
        """An obstacle the segment a-b meets: its (True, place in `discs`) or (False, place in `caps`); None where it is clear"""
        (ax, ay), dx, dy, cell = a, b[0] - a[0], b[1] - a[1], self.cell
        L = math.hypot(dx, dy)
        # (what lies farther off the segment's whole line than its radius is not asked)
        far, asked = L * (1 + 1e-9) + 1e-12, set()
        discs, caps, xd, xc = self.discs, self.caps, set(getattr(self, '_xd', ())), set(getattr(self, '_xc', ()))
        # An item is listed in every cell its box, 0.3 wider all round, touches: where it meets the segment at some point,
        # the sample nearest that point (less than 0.3 off) stands in one of them
        n = int(L / 0.58) + 1
        for k in range(n + 1):
            c = int((ax + dx * k / n) / cell), int((ay + dy * k / n) / cell)
            if c in asked:
                continue
            asked.add(c)
            for i in self._grid.get(c, ()):
                if i not in xd:
                    xd.add(i)
                    x, y, r, _n = discs[i]
                    if abs((x - ax) * dy - (y - ay) * dx) < r * far and self.meets(a, b, (True, i)):
                        return True, i
            for i in self._cgrid.get(c, ()):
                if i not in xc:
                    xc.add(i)
                    p, q, r, _n = caps[i]
                    u, v = (p[0] - ax) * dy - (p[1] - ay) * dx, (q[0] - ax) * dy - (q[1] - ay) * dx
                    if min(u, v) < r * far and max(u, v) > -r * far and self.meets(a, b, (False, i)):
                        return False, i
        return None

    def meets(self, a, b, it):
        """whether the segment a-b meets the obstacle `it` (in_way)"""
        disc, i = it
        if disc:
            x, y, r, _n = self.discs[i]
            return seg_pt_dist(a, b, (x, y)) < r
        c, e, r, _n = self.caps[i]
        if min(c[0], e[0]) - r > max(a[0], b[0]) or max(c[0], e[0]) + r < min(a[0], b[0]) \
                or min(c[1], e[1]) - r > max(a[1], b[1]) \
                or max(c[1], e[1]) + r < min(a[1], b[1]):
            return False
        return seg_seg_dist(a, b, c, e) < r


def densify(pts, step=STEP):
    out = [pts[0]]
    for q in pts[1:]:
        p = out[-1]
        n = max(1, int(math.hypot(q[0] - p[0], q[1] - p[1]) / step))
        for k in range(1, n + 1):
            out.append((p[0] + (q[0] - p[0]) * k / n,
                        p[1] + (q[1] - p[1]) * k / n))
    return out


def shortcut(pts, obs):
    out = [pts[0]]
    i, last = 0, None
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            # (what met the chord before is asked first: it meets five of six that are not clear)
            if last is None or not obs.meets(pts[i], pts[j], last):
                met = obs.in_way(pts[i], pts[j])
                if met is None:
                    break
                last = met
            j = (i + j) // 2 if j - i > 8 else j - 1
        out.append(pts[j])
        i = j
    return out
