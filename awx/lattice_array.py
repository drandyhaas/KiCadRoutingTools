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


def leave_sites(arrays, ban):
    """each site of `arrays` (Array) at a point of `ban` {(x, y): net} -- the points no via of another net may stand
    on, the walled pads' and cut islands' lessons -- left to a via of that net alone (Array.leave_to)"""
    for (bx_, by_), bn_ in (ban or {}).items():
        for R_ in arrays:
            for i_ in range(R_.ni):
                for j_ in range(R_.nj):
                    q_ = R_.xy((i_, j_))
                    if math.hypot(q_[0] - bx_, q_[1] - by_) < 0.01:
                        R_.leave_to((i_, j_), bn_)


def lattice(vals, tol=0.02):
    out = []
    for v in sorted(vals):
        if not out or v - out[-1] > tol:
            out.append(v)
    return out


# ---- TRACK LINES: a gap that holds more than one track. Where the board's rules leave room for two or three tracks
# side by side between two balls (on the pads' layer) or between two vias beside balls (on another layer) -- with one
# step of the run's grid to spare -- the lattice is FINE along that axis: a line each side of the gap's middle, the
# spacing two lanes' tracks stand at (a track and the braid's hug clearance) apart, the spare left to the walls -- or,
# where the bus carries a diff pair and the gap holds it coupled, at the pair's own
# pitch (its track and pairs.GAP), so a pair's two legs take the gap's two lines side by side. Between every two lines
# of the half-pitch lattice one line more: points (i, j) of the fine lattice, a ball every 2 * m along each axis, the
# half-pitch lattice's points every m. Where no gap of an array holds two tracks the lattice is the half-pitch one
# (m = 1), point for point as it was.
FINE = 2          # 0 never; 1 between balls on the pads' layer only; 2 also between vias beside balls on another layer


def fine_rules(rules):
    """(the width every lattice track is laid within, the least centre to centre of two lanes' tracks, a pair's legs'
    centre to centre) by the board's own rules: the fan-out's track and the lanes' (the wider), the braid's hug (the
    clearance and 5 um); a pair at the lanes' track and the pair gap (rules.pair_gap: the hug and a grid diagonal)"""
    w = max(rules['fan_track'], rules['track'])
    hug = rules['clearance'] + 0.005
    grid = rules.get('grid', 0.025)
    return w, w + hug, rules['track'] + hug + math.sqrt(2) * grid


def axis_lines(n_c, x0, h, centre, d, m):
    """the lines of one axis: the half-pitch lattice's n_c (a ball's at even c), one more between every two where m is
    2 -- a gap's two lines `d` either side of its middle, the middle a ball's line (centre 'ball') or the line between
    two balls ('mid'); with no gap of two (centre None) halfway"""
    if m == 1:
        return [x0 + c * h for c in range(n_c)]
    out = []
    for c in range(n_c):
        out.append(x0 + c * h)
        if c == n_c - 1:
            break
        if centre is None:
            out.append(x0 + (c + 0.5) * h)
        elif (c % 2 == 0) == (centre == 'mid'):
            out.append(x0 + (c + 1) * h - d)        # (the line before the next: its middle less d)
        else:
            out.append(x0 + c * h + d)              # (the line after this one, its middle: d on)
    return out


class Array:
    """one part's ball lattice: half-pitch points (i, j), i along x, j along y; a ring two points wide round it -- FINE
    (m = 2) where a gap holds two tracks or more with a step of the run's grid to spare: a line more between every two
    (axis_lines)"""

    def __init__(self, pcb, ref, layers, rules, other_c, pairs=False):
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
        ni_c = int(round((xs[-1] - xs[0]) / self.hx)) + 5
        nj_c = int(round((ys[-1] - ys[0]) / self.hy)) + 5
        # ---- the gaps' room, each axis: how far either side of a gap's middle a track's centre may stand, between two
        # balls (the pads' extent along the axis) and between two vias beside the balls (the bar a lane beside a via
        # is held to on another layer, lattice_ends.via_off's), and so the gap's lines
        w_, s_, sp_ = fine_rules(rules)
        clr_, via_ = rules['clearance'], rules['via_size']
        pl_ = next((l_ for l_ in self.pads[0].layers if l_ in layers), layers[0])
        bar_v = max(via_ / 2 + clr_ + rules['fan_track'] / 2,
                    via_ / 2 + clr_ + 0.005 + rules['track'] / 2 + rules.get('grid', 0.025) / 2)
        self.gaps = {}
        g_ = rules.get('grid', 0.025)
        for ax, hh in ((0, self.hx), (1, self.hy)):
            ext = max(((p.size_x if ax == 0 else p.size_y) / 2 for p in self.pads if pl_ in p.layers or '*.Cu' in p.layers),
                      default=0.0)
            room = {'mid': hh - ext - clr_ - w_ / 2, 'ball': hh - bar_v if FINE >= 2 and len(layers) > 1 else -1.0}
            got = None
            for centre in ('mid', 'ball'):
                rm = room[centre]
                # (A GRID STEP TO SPARE: a gap is taken for two tracks or more only where its room holds them with one
                # step of the run's own grid left over -- each fit below. What fits by less is lost to the grid the
                # copper is laid on: the lines stand where the lattice puts them, the tracks off the array's edge on
                # the grid, and a fit of a few microns does not survive the hand-over)
                if rm < s_ / 2 + g_ - 1e-9:
                    continue
                if pairs and sp_ / 2 + g_ <= rm + 1e-9:
                    # (a pair coupled: its legs at the pair's own pitch, the spare left to the walls either side)
                    got = (centre, sp_ / 2, 2, round(rm, 4), True)
                elif s_ + g_ <= rm + 1e-9:
                    # (three tracks: the middle line and one each side, two lanes' spacing apart; the spare left to
                    # the walls)
                    got = (centre, s_, 3, round(rm, 4), False)
                else:
                    # (two tracks: a line each side of the middle, two lanes' spacing apart; the spare left to the
                    # walls)
                    got = (centre, s_ / 2, 2, round(rm, 4), False)
                break
            self.gaps[ax] = got
        self.m = 2 if FINE and any(self.gaps.values()) else 1
        m = self.m
        self.X = axis_lines(ni_c, self.x0, self.hx, *(self.gaps[0][:2] if self.gaps[0] else (None, 0.0)), m)
        self.Y = axis_lines(nj_c, self.y0, self.hy, *(self.gaps[1][:2] if self.gaps[1] else (None, 0.0)), m)
        self.ni, self.nj = len(self.X), len(self.Y)
        self.c = ((xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2)
        d = (other_c[0] - self.c[0], other_c[1] - self.c[1])
        L = math.hypot(*d) or 1.0
        self.d = (d[0] / L, d[1] / L)
        self.pad_layer = next((l_ for l_ in self.pads[0].layers if l_ in layers), layers[0])
        trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
        self.tight = via / 2 + clr + trk / 2 > h + 1e-6     # (a track half a pitch from a via's centre does not clear it)
        if self.m > 1:
            # (FINE: what stands too near what is read point by point, each at its own place -- near_tables -- and no
            # track is drawn off a via: a point too near one is closed while it stands)
            self.tight = False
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
        ys = np.array(self.Y)[:, None]
        mine_, own_by = {id(p) for p in self.pads}, {}

        def by_point(xq, cx, cy, cr, items):
            """{j: the items within their reach `cr` (more) of the point (xq, ys[j])}, each j's in the items' order"""
            out = {}
            if items:
                jj, kk = np.nonzero(np.hypot(xq - cx[None, :], ys - cy[None, :]) <= cr[None, :])
                for j_, k_ in zip(jj.tolist(), kk.tolist()):
                    out.setdefault(j_, []).append(items[k_])
            return out
        for i in range(self.ni):
            xq = self.X[i]
            near_p ={l_: by_point(xq, on_a[l_][0], on_a[l_][1], on_a[l_][2] + lim_p, on[l_]) for l_ in layers}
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
                    elif m > 1 and l_ == self.pad_layer and v_ok:
                        bk_ = [p for p in ps_ if gap(p, q) < t_trk]
                        if len(bk_) == 1 and id(bk_[0]) in mine_:
                            own_by[(i, j)] = bk_[0]
                    blk |= {p.net_id for p in ps_ if gap(p, q) < t_via}
                    blk |= {n_ for vx, vy, vr, n_ in vs_ if math.hypot(q[0] - vx, q[1] - vy) - vr < t_via}
                # (a hole too near another's: no net's site -- but the via's own place, which its net may take as its own)
                if any(1e-3 <= math.hypot(q[0] - vx, q[1] - vy) < rr_ - 1e-6 for vx, vy, rr_ in near_h.get(j, ())):
                    blk.add(0)
                # (FINE: a via stands on a point of the half-pitch lattice alone, as it did; the lines between are the
                # tracks')
                if (m > 1 and (i % m or j % m)) or len(blk) > 1 or 0 in blk:
                    pass
                elif not blk:
                    self.site_ok.add((i, j))
                else:
                    self.site_nets[(i, j)] = next(iter(blk))
        # ---- THE TRACK BETWEEN two points a track may stand on: a pad standing off the lattice -- a small part under the
        # array, a pad turned off the axes -- can clear both points and not the track joining them. self.cut: a layer ->
        # the steps (a, b), both ways, no track may take
        self.cut = {l_: set() for l_ in layers}
        thr = trk / 2 + clr - 1e-6
        balls_ = {(m * int(round((p.global_x - self.x0) / self.hx)), m * int(round((p.global_y - self.y0) / self.hy))) for p in self.pads}
        from check_drc import point_to_pad_distance
        # (the steps a lane takes: along a row and a column, and a ball's first on the diagonal -- to the site beside
        # it, m points on; FINE: a ball's first along the row or the column too, m points on, where the point beside
        # it is in its own pad -- no track's)
        steps_ = ((1, 0), (0, 1), (m, m), (m, -m))
        for l_ in layers:
            ends_ = self.free[l_] | balls_
            past_ = {b_: tuple((m * a_, m * c_) for a_, c_ in ((1, 0), (-1, 0), (0, 1), (0, -1))
                               if (b_[0] + a_, b_[1] + c_) not in self.free[l_]) for b_ in balls_} if m > 1 else {}
            for p in on[l_]:
                rc = rch[id(p)] + thr
                i0, i1 = self.span(0, p.global_x - rc, p.global_x + rc, m)
                j0, j1 = self.span(1, p.global_y - rc, p.global_y + rc, m)
                for i in range(i0, i1 + 1):
                    for j in range(j0, j1 + 1):
                        a = (i, j)
                        if a not in ends_:
                            continue
                        qa = self.xy(a)
                        for da, dc in steps_ + past_.get(a, ()):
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
            self.ball[p.pad_number] = (m * int(round((p.global_x - self.x0) / self.hx)), m * int(round((p.global_y - self.y0) / self.hy)))
        # (FINE: the points between a ball and the first points a step of its takes -- m on -- that its own pad keeps
        # every track off: its own lane's, and a strap's of its net, pass them)
        self.own = {}
        for q_, p_ in own_by.items():
            b_ = self.ball[p_.pad_number]
            if q_ != b_ and abs(q_[0] - b_[0]) < m and abs(q_[1] - b_[1]) < m:
                self.own[q_] = b_
        self._on, self._t_trk, self._rch = on, t_trk, rch     # (pushed_into_pad: the pads a layer's points are read against)

    def pushed_into_pad(self, offs):
        """HALF-PITCH (m 1): where the field draws a lane's track off a via a step behind it (offs: a layer -> how far,
        along a row, along a column -- lattice_ends.via_off, as lattice_group draws the field), the points a track may
        stand on that, so drawn, come nearer a pad's copper than the free test allows -- the track from the drawn point
        to any point beside it a track may stand on (the point alone where there is none), measured as check_drc
        measures it. {layer: {point: bits}}, bit b the way ORTH b the point is drawn (the via on the point less it); only
        points with a via site behind them (site_ok, site_nets)"""
        from check_drc import segment_to_pad_copper_distance
        orth = ((1, 0), (-1, 0), (0, 1), (0, -1))
        sites = self.site_ok | set(self.site_nets)
        reach = max(self.hx, self.hy) + self._t_trk + 1e-9
        out = {}
        for l_, (ox, oy) in offs.items():
            if ox <= 0 and oy <= 0:
                continue
            pads = [p for p in self._on.get(l_, ()) if p.pad_type != 'np_thru_hole']
            if not pads:
                continue
            cx = np.array([p.global_x for p in pads])
            cy = np.array([p.global_y for p in pads])
            rr = np.array([self._rch[id(p)] for p in pads])
            fr = self.free[l_]
            got = {}
            for pt in fr:
                for b, (a, c) in enumerate(orth):
                    off = ox if a else oy
                    if off <= 0 or (pt[0] - a, pt[1] - c) not in sites:
                        continue
                    q = self.xy(pt)
                    q2 = (q[0] + a * off, q[1] + c * off)
                    near = np.nonzero(np.hypot(cx - q2[0], cy - q2[1]) <= rr + reach)[0]
                    if not len(near):
                        continue
                    ends = [self.xy(n_) for n_ in ((pt[0] + 1, pt[1]), (pt[0] - 1, pt[1]), (pt[0], pt[1] + 1), (pt[0], pt[1] - 1))
                            if n_ in fr] or [q2]
                    if any(segment_to_pad_copper_distance(q2[0], q2[1], e[0], e[1], pads[k]) < self._t_trk
                           for k in near.tolist() for e in ends):
                        got[pt] = got.get(pt, 0) | (1 << b)
            if got:
                out[l_] = got
        return out

    def near_tables(self, rules):
        """FINE (m > 1): what stands too near what, by a point's place in the lattice's period (2 m along each axis,
        the lines' pattern repeating): {(i % P, j % P): [(a, c)..]} --
          tt: another lane's track at (a, c) off a track: their centres nearer than a track and the clearance;
          tv[k]: a track at (a, c) off a via, or a via off a track -- on the pads' layer (k 0) or another (k 1) --
              nearer than lattice_ends' via_off bars: the via, the clearance and the track (on another layer the
              lanes' audit's bar, the wider).
        Each measured between the two points as the lattice stands them (every track of it laid within w, the wider of
        the fan-out's and the lanes')"""
        P = 2 * self.m
        w, _s, _sp = fine_rules(rules)
        clr, via = rules['clearance'], rules['via_size']
        need = w + clr
        bars = (via / 2 + clr + w / 2,
                max(via / 2 + clr + w / 2, via / 2 + clr + 0.005 + rules['track'] / 2 + rules.get('grid', 0.025) / 2))
        step = min(min(b - a for a, b in zip(self.X, self.X[1:])), min(b - a for a, b in zip(self.Y, self.Y[1:])))
        A = int(math.ceil(max(need, *bars) / step)) + 1
        tt, tv, td, tdv = {}, ({}, {}), {}, {}
        for ci in range(P):
            for cj in range(P):
                o = (2 * P + ci, 2 * P + cj)
                qo = self.xy(o)
                dist = {(a, c): math.hypot(self.xy((o[0] + a, o[1] + c))[0] - qo[0], self.xy((o[0] + a, o[1] + c))[1] - qo[1])
                        for a in range(-A, A + 1) for c in range(-A, A + 1) if (a, c) != (0, 0)}
                tt[(ci, cj)] = sorted(k for k, d in dist.items() if d < need - 1e-9)
                for k_ in (0, 1):
                    tv[k_][(ci, cj)] = sorted(k for k, d in dist.items() if d < bars[k_] - 1e-9)
                # (A STEP ON THE DIAGONAL passes a point beside it nearer than it stands to either of the step's ends --
                # a ball's first step, to the site beside it: td, by the step's way (DIAG's order), the points a track
                # on which stands too near the step's track though not too near either end's; tdv the via sites so)
                td[(ci, cj)], tdv[(ci, cj)] = [], []
                for a_, c_ in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                    q1 = self.xy((o[0] + a_, o[1] + c_))
                    sh, shv = [], []
                    for (a, c), d0 in sorted(dist.items()):
                        if (a, c) == (a_, c_):
                            continue
                        qq = self.xy((o[0] + a, o[1] + c))
                        d1 = math.hypot(qq[0] - q1[0], qq[1] - q1[1])
                        vx, vy = q1[0] - qo[0], q1[1] - qo[1]
                        t_ = max(0.0, min(1.0, ((qq[0] - qo[0]) * vx + (qq[1] - qo[1]) * vy) / (vx * vx + vy * vy)))
                        ds = math.hypot(qq[0] - qo[0] - t_ * vx, qq[1] - qo[1] - t_ * vy)
                        if ds < need - 1e-9 <= min(d0, d1):
                            sh.append((a, c))
                        if (ci + a) % self.m == 0 and (cj + c) % self.m == 0 and any(ds < b_ - 1e-9 <= min(d0, d1) for b_ in bars):
                            shv.append((a, c))
                    td[(ci, cj)].append(sh)
                    tdv[(ci, cj)].append(shv)
        return {'P': P, 'tt': tt, 'tv': tv, 'td': td, 'tdv': tdv}

    def span(self, ax, lo, hi, pad=1):
        """the points along axis `ax` (0 x, 1 y) from below `lo` to past `hi`, `pad` more each side, on the lattice"""
        L_ = self.X if ax == 0 else self.Y
        n_ = len(L_)
        if self.m == 1:
            h_ = self.hx if ax == 0 else self.hy
            o_ = self.x0 if ax == 0 else self.y0
            a_, b_ = int((lo - o_) / h_) - 1, int((hi - o_) / h_) + 2
        else:
            import bisect
            a_, b_ = bisect.bisect_left(L_, lo) - pad - 1, bisect.bisect_right(L_, hi) + pad
        return max(a_, 0), min(b_, n_ - 1)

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

    def leave_to(self, n, net):
        """THE SITE n LEFT TO A VIA OF `net` ALONE -- a walled pad's or a cut island's lesson (leave_sites): no via of
        another net there. It restricts the site and never opens it: a site the board's own copper already shuts to
        every net but one -- a pad or a via of that net too near it, on any layer -- is shut to `net` too unless that
        net is `net`, and a site shut to every net stays shut. Stamped over the site's own reading, a lesson's site
        beside a supply ball, on a ground capacitor's pad on the far face (left to ground's vias alone), was handed to
        the supply ball's drop, and the field laid a via on the pad"""
        if n in self.site_ok:
            self.site_ok.discard(n)
            self.site_nets[n] = net
        elif self.site_nets.get(n) != net:
            self.site_nets.pop(n, None)

    def xy(self, n):
        if self.m == 1:
            return (self.x0 + n[0] * self.hx, self.y0 + n[1] * self.hy)
        if 0 <= n[0] < self.ni and 0 <= n[1] < self.nj:
            return (self.X[n[0]], self.Y[n[1]])
        # (off the lattice: on along its last step)
        def one(L_, k):
            if k < 0:
                return L_[0] + k * (L_[1] - L_[0])
            if k >= len(L_):
                return L_[-1] + (k - len(L_) + 1) * (L_[-1] - L_[-2])
            return L_[k]
        return (one(self.X, n[0]), one(self.Y, n[1]))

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
