"""round_room.py -- HOW MANY LANES FIT ROUND A PART: one count, for the frame (whole_frame.ring_over: a ring's lanes, a cut of
its own and one it was told alike) and for the search of the ends, which decides who goes round which end.

  Beside   what stands on each layer, read off the board and the field by its own shape -- pads turned as they are, round
           ones round, each by its own clearance; holes; keep-out areas and the board's cut-outs by their outline; the vias
           and tracks that stand; the board's own outline -- and the free runs of any line drawn across it
  On       whether a track that ends somewhere can go on from there to a place for a via
  Round    a part's outline (or a group's walk) with such a line out of it every quarter millimetre, and round its corners:
           how many lanes fit beside the part there on each layer, and in the first stretch, up to what stands next to it;
           and, for the lanes a search has going round, where they are more than fit, and where one more still does

A lane's middle keeps half its track, the clearance and half a grid step off copper; the board's edge its own clearance;
two lanes run the lane pitch apart. (By boxes, a round keep-out 5 mm across stood half a millimetre too near at its corner:
two lanes' room.)"""
import math

import numpy as np

import board_rules
import pairs

FREE = 999          # (the lanes that fit where nothing bounds them)
NOBODY = 1 << 40    # (no net)


class Outline:
    """a closed outline and its holes (each points in order): how far off it a point stands, below nothing inside"""

    def __init__(self, rings):
        rings = [np.array(r, float).reshape(-1, 2) for r in rings]
        self.a = np.concatenate(rings)
        self.d = np.concatenate([np.roll(r, -1, 0) for r in rings]) - self.a
        self.lo, self.hi = self.a.min(0), self.a.max(0)
        # (its edges as tables of one number each: from x, y along dx, dy, the length squared, the lower and the upper end)
        self.edges = np.stack([*self.a.T, *self.d.T, np.maximum((self.d ** 2).sum(1), 1e-18)])
        y = self.a[:, 1], self.a[:, 1] + self.d[:, 1]
        self.low, self.high, self.level = np.minimum(*y), np.maximum(*y), self.d[:, 1] == 0

    HELD = 1 << 16          # (points by edges read at once: tables of half a megabyte, as quick as larger ones, and none that the process goes on holding: held.give_back)

    def off(self, q):
        some = max(1, self.HELD // len(self.a))
        return np.concatenate([self._off(q[i:i + some]) for i in range(0, max(1, len(q)), some)])

    def _off(self, q):
        if not len(q):
            return np.zeros(0)
        lo, hi = q.min(0), q.max(0)
        # (the points lie within r of their middle: an edge 2 r farther off that than the nearest is no point's nearest)
        r, near = math.hypot(*(hi - lo)) / 2, self._to(*(lo + hi)[:, None] / 2, self.edges)[0]
        far = self._to(*q.T, self.edges[:, near <= near.min() + 2 * r + 1e-6]).min(1)
        # (inside: an odd number of edges cross the way out to the right, the holes' with them. None does that lies wholly above the points or below, or runs level with it)
        x, y, dx, dy, _n = self.edges[:, (self.low <= hi[1] + 1e-6) & (self.high >= lo[1] - 1e-6) & ~self.level]
        u, v = q[:, :1] - x, q[:, 1:] - y
        up = (v < 0) != (v - dy < 0)
        return np.where((up & (u < v * dx / dy)).sum(1) % 2 == 1, -far, far)

    @staticmethod
    def _to(x, y, edges):
        """[point, edge]: how far each of the points x, y stands off each of the edges"""
        x0, y0, dx, dy, n = edges
        u, v = x[:, None] - x0, y[:, None] - y0
        t = np.clip((u * dx + v * dy) / n, 0.0, 1.0)
        u, v = u - t * dx, v - t * dy
        return np.sqrt(u * u + v * v)


def _via(x, y, size, on, net=0):
    r = size / 2
    return x, y, r, r, 1.0, 0.0, r, 0.0, on, 'via', 'via', net


def _track(x0, y0, x1, y1, width, on, net=0):
    d, r = math.hypot(x1 - x0, y1 - y0), width / 2
    c, s = ((x1 - x0) / d, (y1 - y0) / d) if d else (1.0, 0.0)
    return (x0 + x1) / 2, (y0 + y1) / 2, d / 2 + r, r, c, s, r, 0.0, on, 'track', 'track', net


class Beside:
    """what stands on the layers `layers` of `pcb`, but the pads of the parts `skip` and the copper of the nets `nets`;
    `segments`, `vias`: the board's own, unless given; `closed` [(points in order round it, name, layers or None:
    all)] no lane's there besides (the part they go round). `trk`, `clr` the lanes' track and the clearance they are planned at, `grid` the router's step,
    `pitch` two lanes' middles apart, `edge` the board's edge clearance"""

    def __init__(self, pcb, layers, trk, clr, grid, pitch, edge=None, skip=(), nets=(), segments=None, vias=None, closed=()):
        import plan_audit
        self.layers, self.pitch = list(layers), max(pitch, trk + clr + grid)
        self.clr, self.bar, on, nets = clr, trk / 2 + clr + grid / 2, set(self.layers), set(nets)
        # (every piece of copper is one shape: a box turned, its corners round -- a via or a round pad all corner, a track a long one with round ends)
        every, rows, self.pads = [True] * len(self.layers), [], []            # (`pads`: the part and the pad's place in it of each of the first things of the list)
        for ref, fp in pcb.footprints.items():
            if ref in skip:
                continue
            for i, p in enumerate(fp.pads):
                bare = p.pad_type == 'np_thru_hole'
                ls = every if bare or (p.drill or 0) > 0 or '*.Cu' in p.layers else [L in p.layers for L in self.layers]
                if any(ls):
                    self.pads.append((ref, i))
                    t, r = math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0), (p.drill or 0) / 2
                    at = (r, r, 1.0, 0.0, r) if bare else (p.size_x / 2, p.size_y / 2, math.cos(t), math.sin(t), pairs.pad_corner_radius(p))
                    rows.append((p.global_x, p.global_y, *at, board_rules.pad_off(pcb, p, clr), ls, f'{ref}.{p.pad_number}', 'hole' if bare else 'pad', p.net_id))
        rows += [_track(s.start_x, s.start_y, s.end_x, s.end_y, s.width, [L == s.layer for L in self.layers], s.net_id)
                 for s in (pcb.segments if segments is None else segments) if s.net_id not in nets and s.layer in on]
        rows += [_via(v.x, v.y, v.size or 0.0, every, v.net_id) for v in (pcb.vias if vias is None else vias) if v.net_id not in nets]
        self._add(rows)
        self.areas, self._reach = [], (None, None)
        for P, name, ls in closed:
            self.areas.append((Outline([P]), self.bar, np.array([ls is None or L in ls for L in self.layers]), name))
        for i, ((P, H, ls, _bb), own) in enumerate(zip(plan_audit.keepout_areas(pcb, self.layers), plan_audit.keepout_clearances(pcb, self.layers))):
            ls = [L in ls for L in self.layers]
            if any(ls):
                self.areas.append((Outline([P, *H]), trk / 2 + grid / 2 + (clr if own is None else own), np.array(ls), f'keepout K{i}'))
        # (...and those that keep a VIA off, on whatever layer they lie, each at its clearance)
        self.no_via = [(Outline([P, *H]), clr if own is None else own, None, f'keep-out at {bb[0]:.2f},{bb[1]:.2f}') for P, H, _ls, bb, own in plan_audit._keepout_rows(pcb, self.layers, 'vias')]
        out = [[q[:2] for q in r] for r in board_rules.outlines(pcb)]
        self.rim, self.rim_off, self.edge = Outline(out) if out else None, (edge or clr) + trk / 2, edge or clr
        self.holes = np.zeros((0, 3)), np.zeros(0, int)        # ((x, y, how far a new via's middle keeps off it), its net: board_rules.standing_holes, where it is asked for)

    def _add(self, rows, to=None):
        """`rows` [(x, y, half x, half y, cos, sin, corner radius, how much more than the clearance it asks, layers, name, kind, net)] on top of
        what stands in `to`"""
        n, g = len(self.layers), lambda i, kind: np.array([r[i] for r in rows], kind)       # noqa: E731
        new = np.array([r[:7] for r in rows], float).reshape(-1, 7), g(7, float), g(8, bool).reshape(-1, n), g(9, object), g(10, '<U7'), g(11, int)
        self.at, self.more, self.on, self.name, self.kind, self.net = new if to is None else (
            np.concatenate(v) for v in zip((to.at, to.more, to.on, to.name, to.kind, to.net), new))

    def key(self):
        """[bytes] all that `spare` reads: two of the same say the same everywhere"""
        rows = [v.tobytes() for v in (self.at, self.more, self.on)]
        for area, off, on, _name in self.areas + ([] if self.rim is None else [(self.rim, self.rim_off, np.ones(0, bool), '')]):
            rows += [area.a.tobytes(), area.d.tobytes(), np.float64(off).tobytes(), np.asarray(on).tobytes()]
        return b'|'.join(rows)

    def plus(self, vias=(), tracks=(), hole=None):
        """it, and what was laid since: `vias` [(x, y, size, its net)], `tracks` [(x0, y0, x1, y1, width, layer, its net)], the nets where whose they are is asked; a via of
        theirs keeps the next one's middle `hole` off"""
        import copy
        got, every = copy.copy(self), [True] * len(self.layers)
        got._add([_track(*t[:5], [L == t[5] for L in self.layers], *t[6:]) for t in tracks] + [_via(*v[:3], every, *v[3:]) for v in vias], self)
        if hole is not None and len(vias):
            got.holes = np.concatenate([self.holes[0], [(v[0], v[1], hole) for v in vias]]), np.concatenate([self.holes[1], [v[3] for v in vias]])
        return got

    def asks(self, k, net=None, L=None):
        """how much more than the clearance the things at the places k ask of copper of `net` on layer L: a pad's own clearance, what the wall of a hole with no copper
        keeps off. THE ONE PLACE for what a board's rules ask between two nets -- by their classes, on a layer, in an area --, of which none is read yet"""
        return self.more[k]

    def near(self, lo, hi, more=0.0):
        """the places in the list of what stands within its own need and `more` of the box lo, hi"""
        a, r = self.at, np.hypot(self.at[:, 2], self.at[:, 3]) + self.bar + self.more + more
        return np.flatnonzero((a[:, 0] + r > lo[0]) & (a[:, 0] - r < hi[0]) & (a[:, 1] + r > lo[1]) & (a[:, 1] - r < hi[1]))

    def boxes(self):
        """([thing, 2], [thing, 2]): the box on the board's axes round each thing's copper, grown by what it asks past the clearance"""
        h, c, s, r = self.at[:, 2:4], np.abs(self.at[:, 4:5]), np.abs(self.at[:, 5:6]), self.at[:, 6:7]
        e = np.where(s == 0, h, (h - r) * c + (h[:, ::-1] - r) * s + r) + self.asks(slice(None))[:, None]
        return self.at[:, :2] - e, self.at[:, :2] + e

    def far(self, k, x, y):
        """[point, thing]: how far the points x, y (n, 1) stand off the copper of the things at the places k as KiCad draws it, below nothing inside"""
        x0, y0, hx, hy, c, s, cr = self.at[k].T
        u, v = (x - x0) * c + (y - y0) * s, (y - y0) * c - (x - x0) * s
        return pairs.pad_distance(u, v, hx, hy, cr)

    def cores(self, k):
        """[(the middles of its corners in order round it, their radius, how far a lane's middle keeps off it, which way it lies)] of each thing on layer k's place: four for a
        pad, one for a round one, a hole, a via, two for an oval one and a track -- the pads first, the tracks last"""
        i = np.flatnonzero(self.on[:, k])
        for x, y, hx, hy, c, s, r, more in np.column_stack([self.at, self.more])[i[np.argsort(self.kind[i] == 'track', kind='stable')]]:
            u, v = (h if h > 1e-9 else 0.0 for h in (hx - r, hy - r))
            yield [(x + a * c - b * s, y + a * s + b * c) for a, b in dict.fromkeys([(-u, -v), (u, -v), (u, v), (-u, v)])], r, self.bar + more, math.atan2(s, c)

    def spare(self, q):
        """([point of q (n, 2), layer]: how much nearer a lane's middle could stand to what is nearest there -- below nothing
        where none may; [the same]: what that is, a place in the list of names; the names)"""
        q = np.asarray(q, float).reshape(-1, 2)
        lo, hi, x, y = q.min(0), q.max(0), q[:, :1], q[:, 1:]
        best, who, names = np.full((len(q), len(self.layers)), 9.0), np.full((len(q), len(self.layers)), -1), ['']

        def take(off, on, name):            # off(x, y) (n, m) of those points off m things, `on` (m, layers): as many points at a time as Outline.HELD says
            many, alike = max(1, Outline.HELD // max(1, len(on))), {}
            for L in range(len(self.layers)):           # (the layers on which the same things stand are asked once: the inner ones, as a rule)
                alike.setdefault(on[:, L].tobytes(), []).append(L)
            its = [(k, Ls) for Ls in alike.values() for k in (np.flatnonzero(on[:, Ls[0]]),) if len(k)]
            for i in range(0, len(q), many):
                at = slice(i, i + many)
                d = off(x[at], y[at])
                for k, Ls in its:
                    of = d if len(k) == d.shape[1] else d[:, k]
                    j = of.argmin(1)
                    v, j = of[np.arange(len(d)), j], k[j] + len(names)
                    for b, w in ((best[at, L], who[at, L]) for L in Ls):
                        less = v < b
                        b[less], w[less] = v[less], j[less]
            names.extend(name)
        k = self.near(lo, hi, 0.3)
        if len(k):
            take(lambda x, y: self.far(k, x, y) - self.bar - self.asks(k), self.on[k], self.name[k])
        for area, off, on, name in self.areas_near(lo, hi):
            take(lambda x, y: area.off(np.hstack([x, y]))[:, None] - off, on[None], [name])
        if self.rim is not None:
            take(lambda x, y: -self.rim.off(np.hstack([x, y]))[:, None] - self.rim_off, np.ones((1, len(self.layers)), bool), ['edge'])
        return best, who, names

    def areas_near(self, lo, hi):
        """those of the closed areas that reach the box lo, hi"""
        if self._reach[0] != len(self.areas):
            self._reach = len(self.areas), np.array([(*(a.lo - off), *(a.hi + off)) for a, off, _on, _name in self.areas]).reshape(-1, 4).T
        x0, y0, x1, y1 = self._reach[1]
        return [self.areas[i] for i in np.flatnonzero((x0 < hi[0]) & (y0 < hi[1]) & (x1 > lo[0]) & (y1 > lo[1])).tolist()]

    def each(self, q, L=None, but=()):
        """[(kind, name, its net, its layers, [point of q (n, 2)]: how far off its copper is, how much more than the clearance it asks)] of each thing near the
        points q, but the copper of the nets `but`: what stands in a TRACK's way on layer L -- or, L None, in a VIA's, on whatever layer. The kinds: pad,
        hole (no copper of its own), via, track, keepout, edge"""
        q = np.asarray(q, float).reshape(-1, 2)
        lo, hi = q.min(0), q.max(0)
        k = self.near(lo, hi, 0.5)
        k = k[(True if L is None else self.on[k, self.layers.index(L)]) & ~np.isin(self.net[k], list(but))]
        d, more = self.far(k, q[:, :1], q[:, 1:]), self.asks(k, L=L)
        out = [(str(self.kind[i]), self.name[i], int(self.net[i]), self.on[i], d[:, j], more[j]) for j, i in enumerate(k.tolist())]
        for area, own, on, name in self.no_via if L is None else [(a, off - self.bar + self.clr, on, name) for a, off, on, name in self.areas if on[self.layers.index(L)]]:
            if (area.lo - 0.5 < hi).all() and (area.hi + 0.5 > lo).all():
                out.append(('keepout', name, 0, on, area.off(q), own - self.clr))
        if L is None and self.rim is not None:
            out.append(('edge', 'board edge', 0, None, -self.rim.off(q), self.edge - self.clr))
        return out

    def whose(self, q, via, holes=True):
        """[point of q (n, 2)]: the least and the greatest net whose copper -- or (`holes`) whose hole -- keeps a new via, `via` across, off there, on whatever layer: 0 the
        board's own, a keep-out's, its edge; NOBODY, -NOBODY where nothing does"""
        q = np.asarray(q, float).reshape(-1, 2)
        lo, hi, x, y, r = np.full(len(q), NOBODY), np.full(len(q), -NOBODY), q[:, :1], q[:, 1:], via / 2 + self.clr
        k = self.near(q.min(0), q.max(0), r)
        got = [(self.far(k, x, y) < r + self.asks(k) * (holes | (self.kind[k] == 'pad')), self.net[k])] if len(k) else []
        got += [((area.off(q) < via / 2 + own)[:, None], np.zeros(1, int)) for area, own, _on, _name in self.no_via if (area.lo - r - own < q.max(0)).all() and (area.hi + r + own > q.min(0)).all()]
        if self.rim is not None:
            got.append(((-self.rim.off(q) < via / 2 + self.edge)[:, None], np.zeros(1, int)))
        if holes and len(self.holes[1]):
            h, net = self.holes
            got.append((np.hypot(x - h[:, 0], y - h[:, 1]) < h[:, 2], net))
        for yes, net in got:
            lo, hi = np.minimum(lo, np.where(yes, net, NOBODY).min(1)), np.maximum(hi, np.where(yes, net, -NOBODY).max(1))
        return lo, hi

    def runs(self, p, n, lo, hi, step=0.05):
        """{layer's place: [(from, to, what stands below, what above)]}: where on the line through p along the unit n, from
        `lo` to `hi`, a lane's middle may stand"""
        t = np.linspace(lo, hi, max(2, int(math.ceil((hi - lo) / step)) + 1))
        m, who, names = self.spare(np.array(p) + t[:, None] * np.array(n))
        got = {}
        for L in range(len(self.layers)):
            ok = m[:, L] >= 0
            edges = np.nonzero(np.diff(np.concatenate(([False], ok, [False])).astype(int)))[0].reshape(-1, 2)
            got[L] = []
            for a, b in edges:              # (free from sample a to b - 1; each end where the spare runs out between two)
                x0 = t[a] if a == 0 else t[a] - (t[a] - t[a - 1]) * m[a, L] / (m[a, L] - m[a - 1, L])
                x1 = t[b - 1] if b == len(t) else t[b - 1] + (t[b] - t[b - 1]) * m[b - 1, L] / (m[b - 1, L] - m[b, L])
                got[L].append((float(x0), float(x1), '' if a == 0 else names[who[a - 1, L]], '' if b == len(t) else names[who[b, L]]))
        return got

    def names(self, p, n, lo, hi, L):
        """what keeps a lane's middle off on layer L's place along that line, in order"""
        m, who, names = self.spare(np.array(p) + np.arange(lo, hi + 1e-9, 0.05)[:, None] * np.array(n))
        return list(dict.fromkeys(names[k] for k, v in zip(who[:, L], m[:, L]) if v < 0))

    def fit(self, run):
        """how many lanes fit in a run"""
        return int(math.floor((run[1] - run[0]) / self.pitch + 1e-6)) + 1


class On:
    """WHETHER A TRACK CAN GO ON FROM `at` ON LAYER `layer`: past all that stands (`beside`), to a place where a via clears every layer, or `reach` mm away. `more`: how much
    farther off than a track's middle a via's stands; `step` the places looked at; `slack` what is let go of what a track's middle keeps; `shut` (points (n, n, 2)) -> where none may go"""

    def __init__(self, beside, at, layer, more, step, reach=2.0, slack=0.0, shut=None):
        self.n = int(round(reach / step))
        u = np.arange(-self.n, self.n + 1) * step
        self.q = np.stack(np.meshgrid(at[0] + u, at[1] + u, indexing='ij'), -1)
        self.layers, self.bar, self.L, self.more = beside.layers, beside.bar - slack, beside.layers.index(layer), more
        self.left = beside.spare(self.q.reshape(-1, 2))[0].reshape(*self.q.shape[:2], -1) + slack
        self.open = np.ones(self.q.shape[:2], bool) if shut is None else ~shut(self.q)

    def on(self, tracks=()):
        """...with `tracks` [(x0, y0, x1, y1, width, layer)] laid besides"""
        from scipy import ndimage
        left = self.left.copy()
        for x0, y0, x1, y1, w, L in tracks:
            a, d = np.array((x0, y0)), np.array((x1 - x0, y1 - y0))
            t = np.clip(((self.q - a) @ d) / max(float(d @ d), 1e-18), 0.0, 1.0)
            i = self.layers.index(L)
            left[..., i] = np.minimum(left[..., i], np.hypot(*np.moveaxis(self.q - a - t[..., None] * d, -1, 0)) - w / 2 - self.bar)
        go = self.open & (left[..., self.L] >= 0)
        fits, n = go & (left.min(-1) >= self.more), self.n
        go[n, n] = True                 # (the track's own end, whatever stands there)
        name = ndimage.label(go)[0]
        seen = name == name[n, n]
        return bool((seen & fits).any() or seen[0].any() or seen[-1].any() or seen[:, 0].any() or seen[:, -1].any())


class Round:
    """THE ROOM ROUND A PART: `walk` its outline as closed points (whole_frame.Group.E's, or a box's four corners), whichever
    way round; `beside` with that outline's parts skipped. For each place i (`s[i]` along the walk, `at[i]`, `out[i]` the
    way out):
      near[L, i]    the lanes that fit on layer L in the stretch next to the part -- the first that holds one --, up to
                    what stands there: `by[L][i]` (FREE where nothing bounds them within `reach`)
      cap[L, i]     ...and with those that go outside of that, out to `reach`
    A corner has five places, turning. What is counted is the room BESIDE the part, on every layer alike: on one it has no
    pads on a lane may also run under it"""

    def __init__(self, beside, walk, reach=6.0, step=0.25):
        self.beside, w = beside, [tuple(map(float, q[:2])) for q in walk]
        w = w[:-1] if math.dist(w[0], w[-1]) < 1e-9 else w
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(w, w[1:] + w[:1]))
        turn = 1.0 if area > 0 else -1.0
        side = [((b[1] - a[1]) / math.dist(a, b) * turn, -(b[0] - a[0]) / math.dist(a, b) * turn) for a, b in zip(w, w[1:] + w[:1])]
        rows, s0 = [], 0.0
        for i, (a, b) in enumerate(zip(w, w[1:] + w[:1])):
            n0, n1, d = side[i - 1], side[i], math.dist(a, b)
            if (n0[0] * n1[1] - n0[1] * n1[0]) * turn > 1e-9:       # (an outer corner: the lanes turn round it)
                a0, da = math.atan2(n0[1], n0[0]), math.atan2(n0[0] * n1[1] - n0[1] * n1[0], n0[0] * n1[0] + n0[1] * n1[1])
                rows += [(s0, a, (math.cos(a0 + da * k / 4), math.sin(a0 + da * k / 4))) for k in range(5)]
            m = max(1, int(math.ceil(d / step)))
            rows += [(s0 + d * k / m, (a[0] + (b[0] - a[0]) * k / m, a[1] + (b[1] - a[1]) * k / m), n1) for k in range(1, m)]
            s0 += d
        self.L, self.s = s0, np.array([r[0] for r in rows])
        self.at, self.out = np.array([r[1] for r in rows]), np.array([r[2] for r in rows])
        nl, self.reach = len(beside.layers), reach
        self.cap, self.near = np.zeros((nl, len(rows)), int), np.zeros((nl, len(rows)), int)
        self.by = [[''] * len(rows) for _ in range(nl)]
        self.read()

    def read(self, which=None, beside=None):
        """the places `which` (all) again, off `beside` as it stands now (Beside.plus)"""
        B = self.beside = beside or self.beside
        for i in range(len(self.s)) if which is None else which:
            for L, runs in B.runs(self.at[i], self.out[i], B.bar, self.reach).items():
                fit = [FREE if r[1] >= self.reach - 1e-9 else B.fit(r) for r in runs] or [0]
                self.near[L, i], self.cap[L, i] = fit[0], min(sum(fit), FREE)
                self.by[L][i] = runs[0][3] if runs else (B.names(self.at[i], self.out[i], B.bar, B.bar, L) or [''])[0]

    def between(self, s0, s1):
        """[place]: on the walk from s0 on to s1"""
        return (self.s - s0) % self.L <= (s1 - s0) % self.L + 1e-9

    def _load(self, rides):
        """(held [layer, place], loose [place]): how many of `rides` pass there held to a layer, and how many on any"""
        held, loose = np.zeros(self.cap.shape, int), np.zeros(len(self.s), int)
        for a, b, L in rides:
            (loose if L is None else held[L])[self.between(a, b)] += 1
        return held, loose

    def over(self, rides, room=None):
        """[place]: the lanes too many there, of `rides` [(from s, on to s, layer's place or None: any)] -- a lane held to a
        layer has that layer's room alone, the others what those leave on any. `room`: `cap`, as the frame counts a ring (a
        lane goes outside of what stands next to the part as well as inside); or `near`, the stretch next to the part"""
        room = self.cap if room is None else room
        held, loose = self._load(rides)
        return np.maximum(held - room, 0).sum(0) + np.maximum(loose - np.maximum(room - held, 0).sum(0), 0)

    def still(self, rides, s0, back=False, L=None, room=None):
        """[place]: whether ONE LANE MORE on layer L (None: any) that comes onto the walk at s0 gets there beside `rides`, on
        along the walk (`back`: against it) -- every place at once"""
        held, loose = self._load(rides)
        left = np.maximum((self.cap if room is None else room) - held, 0)
        ok = (left.sum(0) - loose >= 1) & (True if L is None else left[L] >= 1)
        way = np.argsort((s0 - self.s) % self.L if back else (self.s - s0) % self.L, kind='stable')
        got = np.empty(len(self.s), bool)
        got[way] = np.logical_and.accumulate(ok[way])
        return got
