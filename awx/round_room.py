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


class Outline:
    """a closed outline and its holes (each points in order): how far off it a point stands, below nothing inside"""

    def __init__(self, rings):
        rings = [np.array(r, float).reshape(-1, 2) for r in rings]
        self.a = np.concatenate(rings)
        self.d = np.concatenate([np.roll(r, -1, 0) for r in rings]) - self.a
        self.lo, self.hi = self.a.min(0), self.a.max(0)

    HELD = 1 << 19          # (points by edges read at once)

    def off(self, q):
        some = max(1, self.HELD // len(self.a))
        return np.concatenate([self._off(q[i:i + some]) for i in range(0, max(1, len(q)), some)])

    def _off(self, q):
        w = q[:, None] - self.a
        t = np.clip((w * self.d).sum(2) / np.maximum((self.d ** 2).sum(1), 1e-18), 0.0, 1.0)
        far = np.sqrt(((w - t[..., None] * self.d) ** 2).sum(2).min(1))
        # (inside: an odd number of edges cross the way out to the right, the holes' with them)
        up = (w[..., 1] < 0) != (w[..., 1] - self.d[:, 1] < 0)
        with np.errstate(divide='ignore', invalid='ignore'):
            right = w[..., 0] < w[..., 1] * self.d[:, 0] / self.d[:, 1]
        return np.where((up & right).sum(1) % 2 == 1, -far, far)


class Beside:
    """what stands on the layers `layers` of `pcb`, but the pads of the parts `skip` and the copper of the nets `nets`;
    `segments`, `vias`: the board's own, unless given; `closed` [(points in order round it, name, layers or None:
    all)] no lane's there besides (the part they go round). `trk`, `clr` the lanes' track and the clearance they are planned at, `grid` the router's step,
    `pitch` two lanes' middles apart, `edge` the board's edge clearance"""

    def __init__(self, pcb, layers, trk, clr, grid, pitch, edge=None, skip=(), nets=(), segments=None, vias=None, closed=()):
        import plan_audit
        self.layers, self.pitch = list(layers), max(pitch, trk + clr + grid)
        bar, on, nets = trk / 2 + clr + grid / 2, {L: i for i, L in enumerate(self.layers)}, set(nets)
        every, self.bar = [True] * len(self.layers), bar
        rect, disc, cap = [], [], []                # (x, y, half x, half y, cos, sin | x, y, r | x0, y0, x1, y1, half; bar; layers; name; kind, net, corner radius)
        for ref, fp in pcb.footprints.items():
            if ref in skip:
                continue
            for p in fp.pads:
                bare = p.pad_type == 'np_thru_hole'
                ls = every if bare or (p.drill or 0) > 0 or '*.Cu' in p.layers else [L in p.layers for L in self.layers]
                if not any(ls):
                    continue
                need, name = bar + board_rules.pad_off(pcb, p, clr), f'{ref}.{p.pad_number}'
                if bare or p.shape == 'circle':
                    disc.append((p.global_x, p.global_y, (p.drill or 0) / 2 if bare else p.size_x / 2, need, ls, name, 'hole' if bare else 'pad', p.net_id, 0.0))
                else:
                    t = math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0)
                    rect.append((p.global_x, p.global_y, p.size_x / 2, p.size_y / 2, math.cos(t), math.sin(t), need, ls, name, 'pad', p.net_id, pairs.pad_corner_radius(p)))
        for v in pcb.vias if vias is None else vias:
            if v.net_id not in nets:
                disc.append((v.x, v.y, (v.size or 0.0) / 2, bar, every, 'via', 'via', v.net_id, 0.0))
        for s in pcb.segments if segments is None else segments:
            if s.net_id not in nets and s.layer in on:
                cap.append((s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2, bar, [L == s.layer for L in self.layers], 'track', 'track', s.net_id, 0.0))
        self.areas = []
        for P, name, ls in closed:
            self.areas.append((Outline([P]), bar, np.array([ls is None or L in ls for L in self.layers]), name))
        for i, ((P, H, ls, _bb), own) in enumerate(zip(plan_audit.keepout_areas(pcb, self.layers), plan_audit.keepout_clearances(pcb, self.layers))):
            ls = [L in ls for L in self.layers]
            if any(ls):
                self.areas.append((Outline([P, *H]), trk / 2 + grid / 2 + (clr if own is None else own), np.array(ls), f'keepout K{i}'))
        # (...and those that keep a VIA off, on whatever layer they lie, each at its clearance)
        self.no_via = [(Outline([P, *H]), clr if own is None else own, f'keep-out at {bb[0]:.2f},{bb[1]:.2f}') for P, H, _ls, bb, own in plan_audit._keepout_rows(pcb, self.layers, 'vias')]
        out = [[q[:2] for q in r] for r in board_rules.outlines(pcb)]
        self.rim, self.rim_off, self.edge = Outline(out) if out else None, (edge or clr) + trk / 2, edge or clr
        g = lambda rows, n: (np.array([r[:n] for r in rows], float).reshape(-1, n), np.array([r[n] for r in rows], float),      # noqa: E731
                             np.array([r[n + 1] for r in rows], bool).reshape(-1, len(self.layers)), [r[n + 2] for r in rows])
        self.rect, self.disc, self.cap = g(rect, 6), g(disc, 3), g(cap, 5)
        self.clr, self.of = clr, {k: [r[-3:] for r in rows] for k, rows in (('rect', rect), ('disc', disc), ('cap', cap))}

    def key(self):
        """[bytes] all that `spare` reads: two of the same say the same everywhere"""
        rows = [np.asarray(v).tobytes() for a in (self.rect, self.disc, self.cap) for v in a[:3]]
        for area, off, on, _name in self.areas + ([] if self.rim is None else [(self.rim, self.rim_off, np.ones(0, bool), '')]):
            rows += [area.a.tobytes(), area.d.tobytes(), np.float64(off).tobytes(), np.asarray(on).tobytes()]
        return b'|'.join(rows)

    def plus(self, vias=(), tracks=()):
        """it, and what was laid since: `vias` [(x, y, size)], `tracks` [(x0, y0, x1, y1, width, layer)] -- for spare and runs, nobody's by name"""
        import copy
        got, every = copy.copy(self), [True] * len(self.layers)
        for k, new in (('disc', [((x, y, d / 2), every, 'via') for x, y, d in vias]),
                       ('cap', [((*t[:4], t[4] / 2), [L == t[5] for L in self.layers], 'track') for t in tracks])):
            if new:
                a, need, on, name = getattr(self, k)
                setattr(got, k, (np.concatenate([a, [r[0] for r in new]]), np.concatenate([need, [self.bar] * len(new)]),
                                 np.concatenate([on, [r[1] for r in new]]), name + [r[2] for r in new]))
        return got

    def spare(self, q):
        """([point of q (n, 2), layer]: how much nearer a lane's middle could stand to what is nearest there -- below nothing
        where none may; [the same]: what that is, a place in the list of names; the names)"""
        q = np.asarray(q, float).reshape(-1, 2)
        lo, hi, x, y = q.min(0), q.max(0), q[:, :1], q[:, 1:]
        best, who, names = np.full((len(q), len(self.layers)), 9.0), np.full((len(q), len(self.layers)), -1), ['']

        def take(off, on, name):            # off(x, y) (n, m) of those points off m things, `on` (m, layers): as many points at a time as a few megabytes hold
            many = max(1, (1 << 19) // max(1, len(on)))
            for i in range(0, len(q), many):
                at = slice(i, i + many)
                d = off(x[at], y[at])
                for L in range(len(self.layers)):
                    k = np.nonzero(on[:, L])[0]
                    if len(k):
                        j = d[:, k].argmin(1)
                        v = d[np.arange(len(d)), k[j]]
                        less = np.flatnonzero(v < best[at, L])
                        best[i + less, L], who[i + less, L] = v[less], (k[j] + len(names))[less]
            names.extend(name)

        def near(c, r):
            return np.nonzero((c[:, 0] + r > lo[0]) & (c[:, 0] - r < hi[0]) & (c[:, 1] + r > lo[1]) & (c[:, 1] - r < hi[1]))[0]
        a, need, on, name = self.rect
        k = near(a, np.hypot(a[:, 2], a[:, 3]) + need + 0.3)
        if len(k):
            x0, y0, hx, hy, c, s = a[k].T
            take(lambda x, y: np.hypot(np.maximum(np.abs((x - x0) * c + (y - y0) * s) - hx, 0.0), np.maximum(np.abs((y - y0) * c - (x - x0) * s) - hy, 0.0)) - need[k], on[k], [name[i] for i in k])
        a, need, on, name = self.disc
        k = near(a, a[:, 2] + need + 0.3)
        if len(k):
            x1, y1, r1, n1 = *a[k].T[:3], need[k]
            take(lambda x, y: np.hypot(x - x1, y - y1) - r1 - n1, on[k], [name[i] for i in k])
        a, need, on, name = self.cap
        k = near((a[:, :2] + a[:, 2:4]) / 2, np.hypot(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1]) / 2 + a[:, 4] + need + 0.3)
        if len(k):
            d = a[k, 2:4] - a[k, :2]
            x2, y2, w2, n2, dd = a[k, 0], a[k, 1], a[k, 4], need[k], np.maximum((d * d).sum(1), 1e-18)

            def off(x, y):
                t = np.clip(((x - x2) * d[:, 0] + (y - y2) * d[:, 1]) / dd, 0.0, 1.0)
                return np.hypot(x - x2 - t * d[:, 0], y - y2 - t * d[:, 1]) - w2 - n2
            take(off, on[k], [name[i] for i in k])
        for area, off, on, name in self.areas:
            if (area.lo - off < hi).all() and (area.hi + off > lo).all():
                take(lambda x, y: area.off(np.hstack([x, y]))[:, None] - off, on[None], [name])
        if self.rim is not None:
            take(lambda x, y: -self.rim.off(np.hstack([x, y]))[:, None] - self.rim_off, np.ones((1, len(self.layers)), bool), ['edge'])
        return best, who, names

    def each(self, q, L=None, but=(), grid=0.0):
        """[(kind, name, its net, its layers, [point of q (n, 2)]: how far off its copper is, how much more than the clearance it asks)] of each thing near the
        points q, but the copper of the nets `but`: what stands in a TRACK's way on layer L -- or, L None, in a VIA's, on whatever layer. A pad as KiCad draws it, its
        corners round, and in their zone nearer by the router's buffer on a `grid` (pairs.pad_corner_buffer). The kinds: pad, hole (no copper of its own),
        via, track, keepout, edge"""
        q = np.asarray(q, float).reshape(-1, 2)
        lo, hi, x, y, out = q.min(0) - 0.5, q.max(0) + 0.5, q[:, 0], q[:, 1], []
        k = None if L is None else self.layers.index(L)
        for of, box in (('rect', lambda a: (a[:, :2] - np.hypot(a[:, 2], a[:, 3])[:, None], a[:, :2] + np.hypot(a[:, 2], a[:, 3])[:, None])),
                        ('disc', lambda a: (a[:, :2] - a[:, 2:], a[:, :2] + a[:, 2:])),
                        ('cap', lambda a: (np.minimum(a[:, :2], a[:, 2:4]) - a[:, 4:], np.maximum(a[:, :2], a[:, 2:4]) + a[:, 4:]))):
            a, need, on, name = getattr(self, of)
            b0, b1 = box(a)
            for i in np.flatnonzero((b0 < hi).all(1) & (b1 > lo).all(1) & (on.any(1) if k is None else on[:, k])).tolist():
                kind, net, cr = self.of[of][i]
                if net in but:
                    continue
                if of == 'rect':
                    u, v, (hx, hy, c, s) = x - a[i, 0], y - a[i, 1], a[i, 2:]
                    u, v = u * c + v * s, v * c - u * s
                    d = pairs.pad_distance(u, v, hx, hy, cr)
                elif of == 'disc':
                    u, v, hx, hy, cr = x - a[i, 0], y - a[i, 1], a[i, 2], a[i, 2], a[i, 2]
                    d = np.hypot(u, v) - hx
                else:
                    p, w = a[i, :2], a[i, 2:4] - a[i, :2]
                    t = np.clip(((q - p) @ w) / max(float(w @ w), 1e-18), 0.0, 1.0)
                    d = np.hypot(x - p[0] - t * w[0], y - p[1] - t * w[1]) - a[i, 4]
                if grid and kind == 'pad':
                    d = d - pairs.pad_corner_buffer(u, v, hx, hy, cr, grid)
                out.append((kind, name[i], net, on[i], d, need[i] - self.bar))
        for area, own, on, name in [(a, off - self.bar + self.clr, on, name) for a, off, on, name in self.areas if on[k]] if k is not None else \
                [(a, own, None, name) for a, own, name in self.no_via]:
            if (area.lo < hi).all() and (area.hi > lo).all():
                out.append(('keepout', name, 0, on, area.off(q), own - self.clr))
        if k is None and self.rim is not None:
            out.append(('edge', 'board edge', 0, None, -self.rim.off(q), self.edge - self.clr))
        return out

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
