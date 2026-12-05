"""lattice_array.py -- A BALL ARRAY AS A HALF-PITCH LATTICE, the ground the ends' lattice method stands on (lattice_ends,
lattice_group).

A point of the lattice is open to a track on a layer where the board's own sizes leave a track's centre room there:
clear of every pad of that layer and of every via, each pad measured as the board is graded
(check_drc.point_to_pad_distance: a pad turned off the axes, a rounded one, a drawn one). A via may stand on a point
that clears the pads of every layer. And the TRACK BETWEEN two open points is measured too (Array.cut): a pad off the
lattice can clear both points and not the track joining them."""
import collections
import heapq
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def pad_reach(p):
    """the farthest pad p's copper stands from its centre"""
    polys = getattr(p, 'polygons', None)
    if polys:
        return max(math.hypot(x - p.global_x, y - p.global_y) for poly in polys for x, y in poly)
    return p.size_x / 2 if p.shape == 'circle' else math.hypot(p.size_x / 2, p.size_y / 2)


def pad_gap(p, q, reach=None, far=1.0):
    """the distance from point q to pad p's copper AS THE BOARD IS GRADED -- check_drc.point_to_pad_distance: a pad
    turned off the axes, a rounded one, a drawn one -- asked only where the pad is within `far` (else a lower bound,
    itself past `far`)"""
    d = math.hypot(q[0] - p.global_x, q[1] - p.global_y) - (pad_reach(p) if reach is None else reach)
    if d > far:
        return d
    from check_drc import point_to_pad_distance
    return point_to_pad_distance(q[0], q[1], p)


def lattice(vals, tol=0.02):
    out = []
    for v in sorted(vals):
        if not out or v - out[-1] > tol:
            out.append(v)
    return out


class Array:
    """one part's ball lattice: half-pitch points (i, j), i along x, j along y; a ring two points wide round it"""

    def __init__(self, pcb, ref, layers, rules, other_c):
        self.ref, self.layers = ref, layers
        fp = pcb.footprints[ref]
        self.pads = list(fp.pads)
        xs = lattice(p.global_x for p in self.pads)
        ys = lattice(p.global_y for p in self.pads)
        dx = [b - a for a, b in zip(xs, xs[1:])]
        dy = [b - a for a, b in zip(ys, ys[1:])]
        # (an array's pitch along x and along y, each its own: a memory's are often not one)
        self.ptx, self.pty = (min(dx) if dx else min(dy)), (min(dy) if dy else min(dx))
        self.pt = min(self.ptx, self.pty)
        self.hx, self.hy = self.ptx / 2, self.pty / 2
        h = self.pt / 2
        self.h = h
        self.x0, self.y0 = xs[0] - 2 * self.hx, ys[0] - 2 * self.hy
        self.ni = int(round((xs[-1] - xs[0]) / self.hx)) + 5
        self.nj = int(round((ys[-1] - ys[0]) / self.hy)) + 5
        self.c = ((xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2)
        d = (other_c[0] - self.c[0], other_c[1] - self.c[1])
        L = math.hypot(*d) or 1.0
        self.d = (d[0] / L, d[1] / L)
        self.pad_layer = next((l_ for l_ in self.pads[0].layers if l_ in layers), layers[0])
        trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
        self.tight = via / 2 + clr + trk / 2 > h + 1e-6     # (a track half a pitch from a via's centre does not clear it)
        self.vias_now = set()                               # the sites that carry, or are promised, a via
        # ---- the points a track's centre may stand on, a layer; and the sites a via may stand on
        near = []
        bx = (self.x0 - 1.0, self.y0 - 1.0, self.x0 + (self.ni - 1) * self.hx + 1.0, self.y0 + (self.nj - 1) * self.hy + 1.0)
        for f in pcb.footprints.values():
            for p in f.pads:
                if bx[0] <= p.global_x <= bx[2] and bx[1] <= p.global_y <= bx[3]:
                    near.append(p)
        self.free = {l_: set() for l_ in layers}
        self.site_ok = set()
        self.site_nets = {}                         # a site a via fits on but for pads / vias of these nets alone
        vias = [(v.x, v.y, v.size / 2, v.net_id) for v in pcb.vias if bx[0] <= v.x <= bx[2] and bx[1] <= v.y <= bx[3]]
        # (...and each one's HOLE: no new via's hole within the board's hole-to-hole rule of it, whatever the two nets --
        # copper of one net may overlap, drills may not. A via of its net laid one site from a via the board already
        # carried was a hole-to-hole violation the same-net test let by)
        hh_ = rules.get('hole_to_hole', 0.0) + rules.get('via_drill', 0.0) / 2
        holes = [(v.x, v.y, v.drill / 2 + hh_) for v in pcb.vias if bx[0] <= v.x <= bx[2] and bx[1] <= v.y <= bx[3]] if hh_ > 0 else []

        rch = {id(p): pad_reach(p) for p in near}
        far_ = via / 2 + clr + 0.01

        def gap(p, q):
            """the distance from point q to pad p's copper, as the board is graded (pad_gap)"""
            return pad_gap(p, q, rch[id(p)], far_)

        on = collections.defaultdict(list)
        for p in near:
            thru = bool(p.drill)
            for l_ in layers:
                if thru or l_ in p.layers or '*.Cu' in p.layers:
                    on[l_].append(p)
        # (EVERY POINT AGAINST EVERY PAD, a row of points at once: a pad whose copper cannot come within far_ of a point
        # is not measured there -- pad_gap answers with a distance past far_, clear of both bars below -- and so with a
        # via or a hole that far off. Those are told from the rest by their centres' distances, a whole row together;
        # only the rest are measured, each as before)
        t_trk, t_via = trk / 2 + clr - 1e-6, via / 2 + clr - 1e-6
        lim_p, lim_v = max(far_, t_trk, t_via) + 1e-9, max(t_trk, t_via) + 1e-9
        on_a = {l_: [np.array([getattr(p, a_) for p in on[l_]]) for a_ in ('global_x', 'global_y')] + [np.array([rch[id(p)] for p in on[l_]])]
                for l_ in layers}
        v_a = [np.array([v_[k_] for v_ in vias]) for k_ in range(3)]
        h_a = [np.array([h_[k_] for h_ in holes]) for k_ in range(3)]
        ys = (self.y0 + np.arange(self.nj) * self.hy)[:, None]

        def by_point(xq, cx, cy, cr, items):
            """{j: the items within their reach `cr` (more) of the point (xq, ys[j])}, each j's in the items' order"""
            out = {}
            if items:
                jj, kk = np.nonzero(np.hypot(xq - cx[None, :], ys - cy[None, :]) <= cr[None, :])
                for j_, k_ in zip(jj.tolist(), kk.tolist()):
                    out.setdefault(j_, []).append(items[k_])
            return out
        for i in range(self.ni):
            xq = self.x0 + i * self.hx
            near_p = {l_: by_point(xq, on_a[l_][0], on_a[l_][1], on_a[l_][2] + lim_p, on[l_]) for l_ in layers}
            near_v = by_point(xq, v_a[0], v_a[1], v_a[2] + lim_v, vias)
            near_h = by_point(xq, h_a[0], h_a[1], h_a[2] + 1e-9, holes)
            for j in range(self.nj):
                q = self.xy((i, j))
                blk = set()
                vs_ = near_v.get(j, ())
                # (no via: the old reading's 9.0 against the bar)
                v_ok = all(math.hypot(q[0] - vx, q[1] - vy) - vr >= t_trk for vx, vy, vr, _n in vs_) if vias else 9.0 >= t_trk
                for l_ in layers:
                    ps_ = near_p[l_].get(j, ())
                    if (all(gap(p, q) >= t_trk for p in ps_) if on[l_] else 9.0 >= t_trk) and v_ok:
                        self.free[l_].add((i, j))
                    blk |= {p.net_id for p in ps_ if gap(p, q) < t_via}
                    blk |= {n_ for vx, vy, vr, n_ in vs_ if math.hypot(q[0] - vx, q[1] - vy) - vr < t_via}
                # (a hole too near another's: no net's site -- but the via's own place, which its net may take as its own)
                if any(1e-3 <= math.hypot(q[0] - vx, q[1] - vy) < rr_ - 1e-6 for vx, vy, rr_ in near_h.get(j, ())):
                    blk.add(0)
                if not blk:
                    self.site_ok.add((i, j))
                elif len(blk) == 1 and 0 not in blk:
                    self.site_nets[(i, j)] = next(iter(blk))
        # ---- THE TRACK BETWEEN two points a track may stand on: a pad standing off the lattice -- a small part under the
        # array, a pad turned off the axes -- can clear both points and not the track joining them. self.cut: a layer ->
        # the steps (a, b), both ways, no track may take
        self.cut = {l_: set() for l_ in layers}
        thr = trk / 2 + clr - 1e-6
        balls_ = {(int(round((p.global_x - self.x0) / self.hx)), int(round((p.global_y - self.y0) / self.hy))) for p in self.pads}
        from check_drc import point_to_pad_distance
        for l_ in layers:
            ends_ = self.free[l_] | balls_
            for p in on[l_]:
                rc = rch[id(p)] + thr
                i0, i1 = int((p.global_x - rc - self.x0) / self.hx) - 1, int((p.global_x + rc - self.x0) / self.hx) + 2
                j0, j1 = int((p.global_y - rc - self.y0) / self.hy) - 1, int((p.global_y + rc - self.y0) / self.hy) + 2
                for i in range(max(i0, 0), min(i1, self.ni - 1) + 1):
                    for j in range(max(j0, 0), min(j1, self.nj - 1) + 1):
                        a = (i, j)
                        if a not in ends_:
                            continue
                        qa = self.xy(a)
                        for da, dc in ((1, 0), (0, 1), (1, 1), (1, -1)):
                            b = (i + da, j + dc)
                            if b not in ends_ or (a, b) in self.cut[l_]:
                                continue
                            qb = self.xy(b)
                            ux, uy = qb[0] - qa[0], qb[1] - qa[1]
                            ln = math.hypot(ux, uy)
                            t_ = max(0.0, min(1.0, ((p.global_x - qa[0]) * ux + (p.global_y - qa[1]) * uy) / (ln * ln)))
                            if math.hypot(qa[0] + t_ * ux - p.global_x, qa[1] + t_ * uy - p.global_y) > rc:
                                continue
                            # (a step out of a pad's own copper -- a ball's first -- is not measured against that pad)
                            if point_to_pad_distance(qa[0], qa[1], p) <= 1e-9 or point_to_pad_distance(qb[0], qb[1], p) <= 1e-9:
                                continue
                            n_ = max(2, int(ln / 0.01))
                            if any(point_to_pad_distance(qa[0] + ux * t / n_, qa[1] + uy * t / n_, p) < thr for t in range(1, n_)):
                                self.cut[l_].add((a, b))
                                self.cut[l_].add((b, a))
        self.used = {l_: {} for l_ in layers}       # layer -> {point: lane}
        self.via_at = {}                            # point -> its owner (a lane)
        self.match = {}                             # site -> the other ball (not the bus's) whose via it will carry
        self.share, self.shared = set(), {}         # the nets whose balls may share a via; site -> the balls sharing it
        self.ball = {}                              # pad number -> its lattice point
        for p in self.pads:
            self.ball[p.pad_number] = (int(round((p.global_x - self.x0) / self.hx)), int(round((p.global_y - self.y0) / self.hy)))

    def aug(self, p, seen):
        """ball p a via site of its own, moving the balls matched before it where that frees one"""
        for s in self.corners(p):
            if not (s in self.site_ok or self.site_nets.get(s) == p.net_id):
                continue                # (no via of this ball's net fits there, whoever holds it)
            if s in self.match and self.match[s].net_id == p.net_id and p.net_id in self.share:
                self.shared.setdefault(s, []).append(p)     # (one via, the balls of one supply net round it)
                return True
            if s in seen or not (s in self.match or self.site_free(s, p.net_id)):
                continue
            seen.add(s)
            if s not in self.match or self.aug(self.match[s], seen):
                self.match[s] = p
                return True
        return False

    def give_up(self, s):
        """site s freed of the ball matched to it, that ball matched elsewhere -- False (and nothing changed) where it
        has nowhere else"""
        if s not in self.match:
            return True
        if self.shared.get(s):
            return False                # (a via several balls hang on stays)
        p = self.match.pop(s)
        keep = dict(self.match)
        self.via_at[s] = '?'
        ok = self.aug(p, set())
        del self.via_at[s]
        if not ok:
            self.match = keep
            self.match[s] = p
        return ok

    def can_give(self, s):
        """give_up(s) would hold -- asked, nothing changed"""
        m0, s0 = dict(self.match), {k: list(v) for k, v in self.shared.items()}
        ok = self.give_up(s)
        self.match, self.shared = m0, s0
        return ok

    def xy(self, n):
        return (self.x0 + n[0] * self.hx, self.y0 + n[1] * self.hy)

    def face(self, n):
        return 'W' if n[0] == 0 else 'E' if n[0] == self.ni - 1 else 'N' if n[1] == 0 else 'S'

    def edge(self, n):
        return n[0] in (0, self.ni - 1) or n[1] in (0, self.nj - 1)

    def phi(self, n):
        """where a ring point stands round the array, read across the trunk: the angle from the direction of the other
        array, growing to one side of the trunk for both arrays alike, cut on the far side"""
        q = self.xy(n)
        v = (q[0] - self.c[0], q[1] - self.c[1])
        nrm = (-self.d[1], self.d[0])
        return math.atan2(v[0] * nrm[0] + v[1] * nrm[1], v[0] * self.d[0] + v[1] * self.d[1])

    def off(self, pad):
        nrm = (-self.d[1], self.d[0])
        return (pad.global_x - self.c[0]) * nrm[0] + (pad.global_y - self.c[1]) * nrm[1]

    def corners(self, pad):
        b = self.ball[pad.pad_number]
        return [(b[0] + a, b[1] + c) for a in (-1, 1) for c in (-1, 1)]

    def site_free(self, s, net=None):
        """a via of `net` may stand on s: clear of every layer's pads but its own net's, no via there, and no lane's
        track through it on any layer"""
        return (s in self.site_ok or (net is not None and self.site_nets.get(s) == net)) and s not in self.via_at \
            and all(s not in self.used[l_] for l_ in self.layers)

    def beside_via(self, m, own):
        """point m of a rail stands beside a via that is not its lane's own, nearer than the rules allow"""
        if not self.tight:
            return False
        if m[0] % 2 and not m[1] % 2:
            fl = ((m[0], m[1] - 1), (m[0], m[1] + 1))
        elif m[1] % 2 and not m[0] % 2:
            fl = ((m[0] - 1, m[1]), (m[0] + 1, m[1]))
        else:
            return False
        return any(s_ != own and s_ in self.vias_now for s_ in fl)

    def path(self, starts, layer, after, cap=None, rails=False, face=None, forbid=(), own=None):
        """the shortest way from one of `starts` to the ring on `layer`'s free points, leaving the array past `after`
        (the page's last lane's place round it), in `cap` steps at most; a way out far round from the other array is
        priced by the way round; (cost, points, its place round the array, steps) or None"""
        R_ = (self.ni + self.nj) / 4.0
        fr, us = self.free[layer], self.used[layer]
        dist, prev, hq = {}, {}, []
        for s in starts:
            if s in fr and s not in us and s not in self.via_at and s not in forbid \
                    and not (rails and self.beside_via(s, own)):
                dist[s] = 0.0
                heapq.heappush(hq, (0.0, s))
        best = None
        while hq:
            d, n = heapq.heappop(hq)
            if d > dist.get(n, 1e18) + 1e-12:
                continue
            if self.edge(n):
                ph = self.phi(n)
                if ph > after + 1e-9 and (face is None or self.face(n) == face):
                    c = d + 0.6 * R_ * abs(ph) + 0.3 * R_ * max(0.0, ph - max(after, -math.pi))
                    if best is None or c < best[0]:
                        best = (c, n, ph, d)
                continue                        # (the ring's edge is the way out: no lane runs along it)
            if (best is not None and d > best[0]) or (cap is not None and d > cap):
                break
            for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                m = (n[0] + a, n[1] + b)
                if rails and m[0] % 2 and m[1] % 2 and not self.edge(m):
                    continue                    # (a site: the rails pass between the sites, never over one)
                if rails and self.beside_via(m, own):
                    continue
                if m in fr and m not in us and m not in self.via_at and m not in forbid and d + 1 < dist.get(m, 1e18):
                    dist[m] = d + 1
                    prev[m] = n
                    heapq.heappush(hq, (d + 1, m))
        if best is None:
            return None
        pts, n = [], best[1]
        while n is not None:
            pts.append(n)
            n = prev.get(n)
        return best[0], pts[::-1], best[2], best[3]
