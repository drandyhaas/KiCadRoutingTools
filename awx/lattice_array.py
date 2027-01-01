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
from board_rules import edge_clear, hole_track_clear, pad_ask, pad_more  # noqa: E402  (a pad's own clearance and a bare hole's, one reading for the ends and the plan)


_ORTH = ((1, 0), (-1, 0), (0, 1), (0, -1))
_DIAG = ((1, 1), (1, -1), (-1, 1), (-1, -1))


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


def leave_ways(arrays, ban):
    """the points of `arrays` (Array, prepared) on a layer within reach of a way kept there for a pour, no track's: `ban` {((x, y), (x, y), layer, reach): net} among its places for a via
    (leave_sites) -- a ball's drop that the runs beside it shut off its pour (group_ends.off_pour). Array.kept {layer: the points}"""
    for (a, b, L, reach) in (k for k in ban or {} if len(k) == 4):
        for R in arrays:
            d = np.array([b[0] - a[0], b[1] - a[1]])
            P = np.array([[R.xy((i, j)) for j in range(R.nj)] for i in range(R.ni)]) - a
            t = np.clip(P @ d / max(float(d @ d), 1e-12), 0.0, 1.0)
            hit = {(int(i), int(j)) for i, j in zip(*np.nonzero(np.hypot(*(P - t[..., None] * d).transpose(2, 0, 1)) < reach - 1e-6))} & R.free.get(L, set())
            if hit:
                R.free[L] -= hit
                R.__dict__.setdefault('kept', {}).setdefault(L, set()).update(hit)


def leave_sites(arrays, ban):
    """each site of `arrays` (Array) at a point of `ban` {(x, y): net} -- the points no via of another net may stand
    on, the walled pads' and cut islands' lessons -- left to a via of that net alone (Array.leave_to)"""
    for (bx_, by_), bn_ in ((k_, n_) for k_, n_ in (ban or {}).items() if len(k_) == 2):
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


def grid_span(vals, pitch, h, tol=0.02):
    """(the first point, the count of half pitches `h` to the last) of the grid MOST of `vals` stand on -- each value a
    pad's, so a pad counts once -- at or before the least of them and at or past the greatest; the grid's points
    `pitch` apart. Where every value stands on one grid this is (the least, the half pitches across them), as it was"""
    vs = sorted(vals)
    lo, hi = vs[0], vs[-1]
    ph = lambda v: ((v - lo) / pitch) % 1.0       # noqa: E731
    by = []                 # [(the phase, how many values stand on it, the least of them)]
    for v in vs:
        f_ = ph(v)
        for i_, (g_, n_, a_) in enumerate(by):
            d_ = abs(f_ - g_)
            if min(d_, 1.0 - d_) * pitch <= tol:
                by[i_] = (g_, n_ + 1, a_)
                break
        else:
            by.append((f_, 1, v))
    # (the most values; a tie the least value's grid, as it was)
    _g, _n, a = max(by, key=lambda t_: (t_[1], -t_[2]))
    base = a - math.ceil((a - lo) / pitch - tol / pitch) * pitch
    c = (hi - base) / h
    return base, (int(round(c)) if abs(c - round(c)) * h <= tol else int(math.ceil(c)))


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


def via_pitch(via, clr, rules):
    """THE LEAST DISTANCE BETWEEN TWO VIAS' CENTRES, whoever's and of whatever nets: their copper a clearance apart, and
    their holes the board's hole-to-hole rule apart (`rules`: 'via_drill', 'hole_to_hole', as the run reads them off the
    board). Every via the lattices place is held to it from every other -- a ball array's (Array.via_near), a row
    part's (QfnArray), a fan's depth (fan_depth)"""
    return max(via + clr, rules.get('via_drill', 0.0) + rules.get('hole_to_hole', 0.0))


def fine_rules(rules):
    """(the width every lattice track is laid within, the least centre to centre of two lanes' tracks, a pair's legs'
    centre to centre) by the board's own rules: the fan-out's track and the lanes' (the wider), the braid's hug (the
    clearance and 5 um); a pair at the lanes' track and the pair gap (rules.pair_gap: the hug and a grid diagonal)"""
    w = max(rules['fan_track'], rules['track'])
    hug = rules['clearance'] + 0.005
    grid = rules.get('grid', 0.025)
    return w, w + hug, rules['track'] + hug + math.sqrt(2) * grid


def gap_lines(hh, ext, rules, several, pairs=False):
    """THE LINES OF A GAP between two balls' lines, `hh` either side of its middle, the balls' copper reaching `ext` from
    theirs: (the middle they stand about -- 'mid', the gap's own, or 'ball', a ball's line on another layer, where the board
    has `several` --, how far off it, how many tracks, the room either side, coupled), or None: one line, as the half-pitch
    lattice has it"""
    w_, s_, sp_ = fine_rules(rules)
    clr_, via_, g_ = rules['clearance'], rules['via_size'], rules.get('grid', 0.025)
    bar_v = max(via_ / 2 + clr_ + rules['fan_track'] / 2, via_ / 2 + clr_ + 0.005 + rules['track'] / 2 + g_ / 2)
    room = {'mid': hh - ext - clr_ - w_ / 2, 'ball': hh - bar_v if FINE >= 2 and several else -1.0}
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
            return centre, sp_ / 2, 2, round(rm, 4), True
        if s_ + g_ <= rm + 1e-9:
            # (three tracks: the middle line and one each side, two lanes' spacing apart; the spare left to
            # the walls)
            return centre, s_, 3, round(rm, 4), False
        # (two tracks: a line each side of the middle, two lanes' spacing apart; the spare left to the
        # walls)
        return centre, s_ / 2, 2, round(rm, 4), False
    if FINE and bar_v > hh + 1e-6 and via_ / 2 + clr_ + rules['fan_track'] / 2 > hh + 1e-6 and bar_v - hh < hh / 2:
        # (NO ROOM FOR A TRACK BETWEEN TWO VIAS half a pitch either side of a ball's line, room beside one: two lines there, each clear of the via
        # on its far side, and none on the ball's line itself while either stands. So what may stand by what stays a matter of two)
        return 'ball', bar_v - hh, 1, round(bar_v - hh, 4), False
    return None


def too_tight(fp, rules, several=True):
    """The distance between two rows or columns of array `fp`'s balls, where that leaves it no lattice at the sizes `rules`:
    a track half way between two rows does not clear a via on either (Array.tight), and no gap has lines of its own
    (gap_lines). None where it has one. An array turned by 45 degrees is read off the board's axes, its rows 0.7 of its
    pitch apart"""
    cu = [p for p in fp.pads if p.pad_type != 'np_thru_hole'] or list(fp.pads)
    gaps = []
    for at, size in (('global_x', 'size_x'), ('global_y', 'size_y')):
        v = lattice(getattr(p, at) for p in cu)
        gaps.append((min((b - a for a, b in zip(v, v[1:])), default=math.inf), max(getattr(p, size) for p in cu) / 2))
    pitch = min(d for d, _e in gaps)
    if rules['via_size'] / 2 + rules['clearance'] + rules['fan_track'] / 2 <= pitch / 2 + 1e-6 \
            or FINE and any(gap_lines(d / 2, e, rules, several) for d, e in gaps):
        return None
    return pitch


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


# (_read_board's readings, many points at once: Array._rb_points and Array._rb_cuts. A reading whose numpy answer may
# round apart from the scalar code's in the last place -- a hypot, a power -- and stands within this of its bar is
# asked of the scalar code itself)
_RB_BAND = 1e-7


def edge_rule(pcb, rules):
    """how far copper keeps off the board's edges: as the run was told (rules 'edge'), else by the board's own rule, the clearance where that asks more"""
    return rules['edge'] if 'edge' in rules else edge_clear(pcb) or rules['clearance']


class _PadForm:
    """the pads _read_board measures against, as arrays -- what check_drc.point_to_pad_distance reads of each (centre,
    half sizes, corner radius, turn) -- for its formula over many points of many pads at once (dist); a drawn pad's
    polygons are measured a pad at a time (poly_dist)"""

    def __init__(self, pads):
        from check_drc import pad_corner_radius
        self.pads = pads
        self.gx = np.array([p.global_x for p in pads], float)
        self.gy = np.array([p.global_y for p in pads], float)
        self.hx = np.array([p.size_x / 2 for p in pads], float)
        self.hy = np.array([p.size_y / 2 for p in pads], float)
        self.r = np.array([0.0 if getattr(p, 'polygons', None) else pad_corner_radius(p) for p in pads], float)
        self.rot = np.array([bool(p.rect_rotation) and not getattr(p, 'polygons', None) for p in pads], bool)
        rad = [math.radians(p.rect_rotation) if p.rect_rotation else 0.0 for p in pads]
        self.c = np.array([math.cos(a) for a in rad], float)
        self.s = np.array([math.sin(a) for a in rad], float)
        self.poly = np.array([bool(getattr(p, 'polygons', None)) for p in pads], bool)

    def dist(self, k, x, y):
        """point_to_pad_distance of pad k at (x, y) (arrays broadcast; k pads of no polygon): its formula step for step
        -- the same operations in the same order, no hypot and no power: the same doubles"""
        gx, gy, hx, hy, r = self.gx[k], self.gy[k], self.hx[k], self.hy[k], self.r[k]
        rot = self.rot[k]
        if rot.any():
            dx, dy = x - gx, y - gy
            c, s = self.c[k], self.s[k]
            x, y = np.where(rot, gx + dx * c + dy * s, x), np.where(rot, gy - dx * s + dy * c, y)
        rx, ry = np.abs(x - gx), np.abs(y - gy)
        fx, fy = np.maximum(0.0, rx - hx), np.maximum(0.0, ry - hy)
        d = np.sqrt(fx * fx + fy * fy)
        ix, iy = hx - r, hy - r
        corner = (r > 0) & (rx > ix) & (ry > iy)
        if corner.any():
            cx, cy = rx - ix, ry - iy
            d = np.where(corner, np.maximum(0.0, np.sqrt(cx * cx + cy * cy) - r), d)
        return d

    AT_ONCE = 2 ** 20       # (poly_dist: so many points times sides in one array)

    @staticmethod
    def poly_dist(p, x, y):
        """point_to_pad_distance of a drawn pad p at (x, y) (arrays): _point_in_poly's crossing test step for step (the
        same answers) and point_to_segment_distance's formula, whose powers may round apart in the last place.
        A PART OF THE POINTS AT A TIME, a box of them that is halved while it asks for more than AT_ONCE, against the sides
        that count there: those across its heights and not left of it (inside or not), and those no farther from its
        middle than the nearest is and the box is wide, one of which is the nearest of every point in it. A ground pad
        drawn round a whole board has thousands of sides: a small part's lattice, all points against all sides, was 2 GB an
        array, and its steps' samples 40"""
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
        xs, ys = x.ravel(), y.ravel()
        inside, best = np.zeros(len(xs), dtype=bool), np.full(len(xs), np.inf)
        rings = []
        for P in (np.asarray(poly, float) for poly in p.polygons if len(poly)):
            xi, yi = P[:, 0], P[:, 1]
            rings.append((xi, yi, np.roll(xi, 1), np.roll(yi, 1), np.roll(xi, -1), np.roll(yi, -1)))
        n_sides = sum(len(r[0]) for r in rings)

        def off(X_, Y_, xi, yi, x2, y2):
            dx, dy = x2 - xi, y2 - yi
            l2 = dx * dx + dy * dy
            t = ((X_ - xi) * dx + (Y_ - yi) * dy) / l2
            t = np.where(t < 1, t, 1.0)
            t = np.where(t > 0, t, 0.0)
            d = np.sqrt((X_ - (xi + t * dx)) ** 2 + (Y_ - (yi + t * dy)) ** 2)
            return np.where(l2 < 1e-10, np.sqrt((X_ - xi) ** 2 + (Y_ - yi) ** 2), d)
        todo = [np.arange(len(xs))] if len(xs) and rings else []
        with np.errstate(divide='ignore', invalid='ignore'):
            while todo:
                w = todo.pop()
                x_, y_ = xs[w], ys[w]
                its = [(slice(None), slice(None))] * len(rings)       # ((a ring's sides asked for inside, for the nearest))
                if len(w) * n_sides > _PadForm.AT_ONCE:
                    x0, x1, y0, y1 = x_.min(), x_.max(), y_.min(), y_.max()
                    mid = [off((x0 + x1) / 2, (y0 + y1) / 2, xi, yi, x2, y2) for xi, yi, _xj, _yj, x2, y2 in rings]
                    lim = min(d.min() for d in mid) + math.hypot(x1 - x0, y1 - y0) + 1e-6
                    its = [(np.nonzero((np.maximum(yi, yj) > y0) & (np.minimum(yi, yj) <= y1) & (np.maximum(xi, xj) >= x0 - 1e-6))[0], np.nonzero(d <= lim)[0])
                           for (xi, yi, xj, yj, _x2, _y2), d in zip(rings, mid)]
                    if len(w) > 1 and len(w) * max(max(len(a), len(b)) for a, b in its) > _PadForm.AT_ONCE:
                        low = x_ <= (x0 + x1) / 2 if x1 - x0 >= y1 - y0 else y_ <= (y0 + y1) / 2
                        if low.all():                                   # (all in one place)
                            low = np.arange(len(w)) < len(w) // 2
                        todo += [w[low], w[~low]]
                        continue
                X_, Y_ = x_[:, None], y_[:, None]
                for (xi, yi, xj, yj, x2, y2), (a, b) in zip(rings, its):
                    cross = ((yi[a] > Y_) != (yj[a] > Y_)) & (X_ < (xj[a] - xi[a]) * (Y_ - yi[a]) / (yj[a] - yi[a]) + xi[a])
                    inside[w] |= (cross.sum(axis=-1) % 2) == 1
                    if len(xi[b]):
                        best[w] = np.minimum(best[w], off(X_, Y_, xi[b], yi[b], x2[b], y2[b]).min(axis=-1))
        return np.where(inside, 0.0, best).reshape(x.shape)


def _pads_on(near, on, layers):
    """the pads of near standing on one of the layers (on: each layer's, a subsequence of near), each once, in near's
    order -- so a layer's own pads keep their order among them"""
    ids = {id(p) for l_ in layers for p in on[l_]}
    return [p for p in near if id(p) in ids]


def _rows_within(X, Y, cx, cy, cr):
    """(i, j, k): every point (X[i], Y[j]) within cr[k] of (cx[k], cy[k]) -- a row of points against every centre
    at once, numpy's hypot, the test _read_board has always made -- i, then j, then k ascending"""
    out_i, out_j, out_k = [], [], []
    if not len(cx):
        return np.zeros(0, np.int64), np.zeros(0, np.int64), np.zeros(0, np.int64)
    ys = np.asarray(Y, float)[:, None]
    for i, xq in enumerate(X):
        # (the centres whose reach spans the row, and a hair: a pair beyond is beyond the hypot too)
        ks = np.nonzero(np.abs(xq - cx) <= cr + 1e-6)[0]
        if not len(ks):
            continue
        jj, kk = np.nonzero(np.hypot(xq - cx[ks][None, :], ys - cy[ks][None, :]) <= cr[ks][None, :])
        if len(jj):
            out_i.append(np.full(len(jj), i, np.int64))
            out_j.append(jj)
            out_k.append(ks[kk])
    if not out_i:
        return np.zeros(0, np.int64), np.zeros(0, np.int64), np.zeros(0, np.int64)
    return np.concatenate(out_i), np.concatenate(out_j), np.concatenate(out_k)


class Array:
    """one part's ball lattice: half-pitch points (i, j), i along x, j along y; a ring two points wide round it -- FINE
    (m = 2) where a gap holds two tracks or more with a step of the run's grid to spare: a line more between every two
    (axis_lines)"""

    def __init__(self, pcb, ref, layers, rules, other_c, pairs=False):
        self.ref, self.layers = ref, layers
        fp = pcb.footprints[ref]
        # (a locating hole is no ball: it has no copper, and may stand off the lattice altogether)
        self.pads = cu_ = [p for p in fp.pads if p.pad_type != 'np_thru_hole'] or list(fp.pads)
        # (THE GRID ITS PINS STAND ON: the pitch read off the pads with copper -- a locating hole is no ball, and one
        # stood nearer a pin than any two pins -- and the origin on the grid most of them share, grid_span. A
        # connector's mounting pins stand off its signal pins' grid: read from the first pad, every signal pin stood a
        # quarter pitch off its point, the lines between two columns ran through the pins, and a pin behind a pin of
        # the next column had no way out on any layer)
        xs = lattice(p.global_x for p in cu_)
        ys = lattice(p.global_y for p in cu_)
        dx = [b - a for a, b in zip(xs, xs[1:])]
        dy = [b - a for a, b in zip(ys, ys[1:])]
        # (an array's pitch along x and along y, each its own: a memory's are often not one)
        self.ptx, self.pty = (min(dx) if dx else min(dy)), (min(dy) if dy else min(dx))
        self.pt = min(self.ptx, self.pty)
        self.hx, self.hy = self.ptx / 2, self.pty / 2
        h = self.pt / 2
        self.h = h
        bx_, ni_c = grid_span([p.global_x for p in cu_], self.ptx, self.hx)
        by_, nj_c = grid_span([p.global_y for p in cu_], self.pty, self.hy)
        self.x0, self.y0 = bx_ - 2 * self.hx, by_ - 2 * self.hy
        ni_c, nj_c = ni_c + 5, nj_c + 5
        # ---- the gaps' room, each axis: how far either side of a gap's middle a track's centre may stand, between two
        # balls (the pads' extent along the axis) and between two vias beside the balls (the bar a lane beside a via
        # is held to on another layer, lattice_ends.via_off's), and so the gap's lines
        self._via_rules = {k_: rules.get(k_, 0.0) for k_ in ('via_drill', 'hole_to_hole')}     # (via_near's)
        pl_ = next((l_ for l_ in self.pads[0].layers if l_ in layers), layers[0])
        self.gaps = {}
        for ax, hh in ((0, self.hx), (1, self.hy)):
            ext = max(((p.size_x if ax == 0 else p.size_y) / 2 for p in self.pads if pl_ in p.layers or '*.Cu' in p.layers),
                      default=0.0)
            self.gaps[ax] = gap_lines(hh, ext, rules, len(layers) > 1, pairs)
        self.m = 2 if FINE and any(self.gaps.values()) else 1
        m = self.m
        self.X = axis_lines(ni_c, self.x0, self.hx, *(self.gaps[0][:2] if self.gaps[0] else (None, 0.0)), m)
        self.Y = axis_lines(nj_c, self.y0, self.hy, *(self.gaps[1][:2] if self.gaps[1] else (None, 0.0)), m)
        self.ni, self.nj = len(self.X), len(self.Y)
        self.c = ((xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2)
        d = (other_c[0] - self.c[0], other_c[1] - self.c[1])
        L = math.hypot(*d) or 1.0
        self.d = (d[0] / L, d[1] / L)
        # (the layer its pads stand on: the first pad that names one of the board's copper layers -- read off the
        # first pad alone, a paste-only aperture or a through-hole peg, which name none, read a part on the back as
        # standing on the front)
        self.pad_layer = next((l_ for p in self.pads for l_ in p.layers if l_ in layers), layers[0])
        trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
        self.tight = via / 2 + clr + trk / 2 > h + 1e-6     # (a track half a pitch from a via's centre does not clear it)
        if self.m > 1:
            # (FINE: what stands too near what is read point by point, each at its own place -- near_tables -- and no
            # track is drawn off a via: a point too near one is closed while it stands)
            self.tight = False
        self.vias_now = set()                               # the sites that carry, or are promised, a via
        self._read_board(pcb, layers, rules)
        # (THE BALLS THE BOARD ALREADY JOINS TO THEIR NET: a via of its net that reaches the ball, a track of it that
        # ends on the ball on the ball's layer -- bga_fanout.ball_has_copper, the test the group's own model drops a
        # ball from its menus by (group_ends.served_balls). Such a ball asks the array for nothing
        # (lattice_ends.prepare); its copper is the board's, read above as any other. Unread, a ball joined to its
        # pad beneath the array was asked a place all the same: its join closes the site it stands on to every net,
        # its own too, so the ball took a second via on another site -- or, with none left, a lane of its own out of
        # the array -- and the lanes beside it were left a place short)
        from bga_fanout import ball_has_copper
        mine_ = {p.net_id for p in self.pads if p.net_id}
        vias_, trks_ = collections.defaultdict(list), collections.defaultdict(list)
        for v in pcb.vias:
            if v.net_id in mine_:
                vias_[v.net_id].append({'x': v.x, 'y': v.y, 'size': v.size, 'net_id': v.net_id})
        for s in pcb.segments:
            if s.net_id in mine_ and not getattr(s, 'graphic', False):
                trks_[s.net_id].append({'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y), 'layer': s.layer,
                                        'net_id': s.net_id})
        self.served = frozenset(p.pad_number for p in self.pads if p.net_id
                                and ball_has_copper(p, vias_.get(p.net_id, ()), trks_.get(p.net_id, ()), trk))

    def _read_board(self, pcb, layers, rules, extra=(), open_=None):
        """the board read onto the lattice as it stands (X, Y, m, pad_layer): the points a track's centre may stand on
        (free), the via sites (site_ok, site_nets), the steps no track may take (cut), each pad's ball (ball_points) and
        the points beside a ball only its own pad keeps a track off (own). `extra`: copper the part's own plan lays that
        is read as pads are (QfnArray: a supply pin's stub to its ball); `open_`: points of the pads' layer open to a
        track though a pad keeps one off -- its own lane's alone, the caller keeps every other off (QfnArray's corridors)"""
        m = self.m
        trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
        # ---- the points a track's centre may stand on, a layer; and the sites a via may stand on
        near = list(extra)
        bx = (self.x0 - 1.0, self.y0 - 1.0, self.x0 + (self.ni - 1) * self.hx + 1.0, self.y0 + (self.nj - 1) * self.hy + 1.0)
        near += self._pads_near(pcb, bx)
        self.free = {l_: set() for l_ in layers}
        self.site_ok = set()
        self.site_nets = {}                         # a site a via fits on but for pads / vias of these nets alone
        vias = [(v.x, v.y, v.size / 2, v.net_id) for v in pcb.vias if bx[0] <= v.x <= bx[2] and bx[1] <= v.y <= bx[3]]
        # (...and each one's HOLE: no new via's hole within the board's hole-to-hole rule of it, whatever the two nets --
        # copper of one net may overlap, drills may not. A via of its net laid one site from a via the board already
        # carried was a hole-to-hole violation the same-net test let by)
        hh_ = rules.get('hole_to_hole', 0.0) + rules.get('via_drill', 0.0) / 2
        holes = [(v.x, v.y, v.drill / 2 + hh_, True) for v in pcb.vias if bx[0] <= v.x <= bx[2] and bx[1] <= v.y <= bx[3]] if hh_ > 0 else []
        # (...and a THROUGH-HOLE PIN's: no via's hole within that rule of its drill, its own net's least of all -- a pin's
        # copper overlaps its net's via, its drill does not. A connector's pin took its own net's via in its pad, laid
        # in the pin's drill: a violation on a board the step was to leave clean, and a whole rung of the fab ladder)
        if hh_ > 0:
            from kicad_parser import pad_is_plated_through
            holes += [((p.global_x if getattr(p, 'hole_x', None) is None else p.hole_x),
                       (p.global_y if getattr(p, 'hole_y', None) is None else p.hole_y), p.drill / 2 + hh_, False)
                      for p in near if pad_is_plated_through(p)]

        rch = {id(p): pad_reach(p) for p in near}
        far_ = via / 2 + clr + 0.01
        # (a pad's own clearance above the board's -- a test point's, a part's override -- is kept off another net's
        # copper as check_drc grades it: the pad stands that much nearer every point measured against it)
        # (...and a hole with no copper -- a connector's locating peg, a mounting hole -- as far as the router keeps a track off its wall)
        bare_ = hole_track_clear(pcb, clr) - clr
        more = {id(p): max(self._pad_more(p, clr), bare_ if p.pad_type == 'np_thru_hole' else 0.0) for p in near}

        def gap(p, q):
            """the distance from point q to pad p's copper, as the board is graded (pad_gap), less what the pad's own
            clearance asks above the board's (pad_more)"""
            e_ = more[id(p)]
            return pad_gap(p, q, rch[id(p)], far_ + e_) - e_

        on = collections.defaultdict(list)
        for p in near:
            thru = bool(p.drill)
            for l_ in layers:
                if thru or l_ in p.layers or '*.Cu' in p.layers:
                    on[l_].append(p)
        # (EVERY POINT AGAINST EVERY PAD: a pad whose copper cannot come within far_ of a point is not measured there --
        # pad_gap answers with a distance past far_, clear of both bars below -- and so with a via or a hole that far
        # off. Those are told from the rest by their centres' distances, a row of points at once; the rest are
        # measured, every pair at once (_rb_points), each as gap() measures it)
        t_trk, t_via = trk / 2 + clr - 1e-6, via / 2 + clr - 1e-6
        lim_p, lim_v = max(far_, t_trk, t_via) + 1e-9, max(t_trk, t_via) + 1e-9
        mine_ = {id(p) for p in self.pads} | {id(p) for p in extra}
        own_by = self._rb_points(layers, near, on, rch, more, far_, t_trk, t_via, lim_p, lim_v, vias, holes, mine_, gap)
        # ---- THE TRACK BETWEEN two points a track may stand on: a pad standing off the lattice -- a small part under the
        # array, a pad turned off the axes -- can clear both points and not the track joining them. self.cut: a layer ->
        # the steps (a, b), both ways, no track may take
        if open_:
            self.free[self.pad_layer] |= set(open_)
        if self.reads_keepouts:
            self._keep_out(pcb, rules)
        self._edges(pcb, rules)
        self.cut = {l_: set() for l_ in layers}
        thr = trk / 2 + clr - 1e-6
        self.ball = self.ball_points()              # pad number -> its lattice point
        balls_ = self.ball_set()
        # (the steps a lane takes: along a row and a column, and a ball's first on the diagonal -- to the site beside
        # it, m points on; FINE: a ball's first along the row or the column too, m points on, where the point beside
        # it is in its own pad -- no track's)
        steps_ = ((1, 0), (0, 1), (m, m), (m, -m))
        self._rb_cuts(layers, near, on, rch, more, thr, balls_, steps_)
        self.used = {l_: {} for l_ in layers}       # layer -> {point: lane}
        self.via_at = {}                            # point -> its owner (a lane)
        self.match = {}                             # site -> the other ball (not the bus's) whose via it will carry
        self.share, self.shared = set(), {}         # the nets whose balls may share a via; site -> the balls sharing it
        self.own = self.own_points(own_by)
        self._on, self._t_trk, self._rch = on, t_trk, rch     # (pushed_into_pad: the pads a layer's points are read against)
        self._more = more                                   # (...and what each pad's own clearance asks above the board's)

    def _rb_points(self, layers, near, on, rch, more, far_, t_trk, t_via, lim_p, lim_v, vias, holes, mine_, gap):
        """_read_board's reading of every point: the points a track's centre may stand on (free), the via sites
        (site_ok, site_nets), and (returned: own_by) the points beside a ball only the part's own pads keep a track
        off -- each container filled in the order a loop over the points, then the layers, fills it. Every pair of a
        point and a pad (a via, a hole) whose centre stands within reach of it (the test a row of points has always
        been read by) is read at once, as gap() reads it (_PadForm.dist); a reading that may round apart from gap's
        or math.hypot's and stands within _RB_BAND of a bar is asked of those"""
        m, ni, nj, band = self.m, self.ni, self.nj, _RB_BAND
        xs = np.array([self.xy((i, 0))[0] for i in range(ni)], float)
        ys = np.array([self.xy((0, j))[1] for j in range(nj)], float)
        n_pts = ni * nj
        # ---- the pads on a layer, each once, in the order every layer's list keeps (near's), and the points within
        # their reach
        P = _pads_on(near, on, layers)
        kof = {id(p): k for k, p in enumerate(P)}
        on_l = {l_: np.zeros(len(P), bool) for l_ in layers}
        for l_ in layers:
            for p in on[l_]:
                on_l[l_][kof[id(p)]] = True
        F_ = _PadForm(P)
        e_ = np.array([more[id(p)] for p in P], float)
        rh = np.array([rch[id(p)] for p in P], float)
        cr = np.array([rch[id(p)] + more[id(p)] for p in P], float) + lim_p
        I, J, K = _rows_within(self.X, self.Y, F_.gx, F_.gy, cr)
        qx, qy = xs[I], ys[J]
        far = far_ + e_[K]
        dc = np.hypot(qx - F_.gx[K], qy - F_.gy[K]) - rh[K]
        dp = np.empty(len(K))
        plain = ~F_.poly[K]
        dp[plain] = F_.dist(K[plain], qx[plain], qy[plain])
        unsure = np.abs(dc - far) <= band
        if (~plain).any():
            for k in np.unique(K[~plain]).tolist():
                w = np.nonzero(K == k)[0]
                dp[w] = _PadForm.poly_dist(P[k], qx[w], qy[w])
        g = np.where(dc > far, dc, dp) - e_[K]
        near_bar = (np.abs(g - t_trk) <= band) | (np.abs(g - t_via) <= band)
        unsure |= near_bar & ((dc > far) | ~plain)
        a_trk, a_via = g < t_trk, g < t_via
        for n_ in np.nonzero(unsure)[0].tolist():
            g_ = gap(P[int(K[n_])], (float(qx[n_]), float(qy[n_])))
            a_trk[n_], a_via[n_] = g_ < t_trk, g_ < t_via
        F = I * nj + J
        # ---- the vias: v_ok (none keeps a track off the point), and the nets that keep a via off it
        v_bad = np.zeros(n_pts, bool)
        bF, bN = [F[a_via]], [np.array([P[k].net_id for k in K[a_via].tolist()], dtype=np.int64)]
        if vias:
            vx_, vy_, vr_ = (np.array([v_[k_] for v_ in vias], float) for k_ in range(3))
            Iv, Jv, Kv = _rows_within(self.X, self.Y, vx_, vy_, vr_ + lim_v)
            d = np.hypot(xs[Iv] - vx_[Kv], ys[Jv] - vy_[Kv]) - vr_[Kv]
            v_trk, v_via = d < t_trk, d < t_via
            for n_ in np.nonzero((np.abs(d - t_trk) <= band) | (np.abs(d - t_via) <= band))[0].tolist():
                vx, vy, vr, _n = vias[int(Kv[n_])]
                d_ = math.hypot(float(xs[Iv[n_]]) - vx, float(ys[Jv[n_]]) - vy) - vr
                v_trk[n_], v_via[n_] = d_ < t_trk, d_ < t_via
            Fv = Iv * nj + Jv
            v_bad[Fv[v_trk]] = True
            bF.append(Fv[v_via])
            bN.append(np.array([vias[k][3] for k in Kv[v_via].tolist()], dtype=np.int64))
            v_ok = ~v_bad
        else:
            v_ok = np.full(n_pts, 9.0 >= t_trk)
        # ---- the holes: no site within one's rule (but a via's own place)
        hole_blk = np.zeros(n_pts, bool)
        if holes:
            hx_, hy_, hr_ = (np.array([h_[k_] for h_ in holes], float) for k_ in range(3))
            own_ = np.array([bool(h_[3]) for h_ in holes], bool)
            Ih, Jh, Kh = _rows_within(self.X, self.Y, hx_, hy_, hr_ + 1e-9)
            h = np.hypot(xs[Ih] - hx_[Kh], ys[Jh] - hy_[Kh])
            lim = hr_[Kh] - 1e-6
            hit = (~own_[Kh] | (h >= 1e-3)) & (h < lim)
            for n_ in np.nonzero((np.abs(h - 1e-3) <= band) | (np.abs(h - lim) <= band))[0].tolist():
                hx, hy, rr_, o_ = holes[int(Kh[n_])]
                h_ = math.hypot(float(xs[Ih[n_]]) - hx, float(ys[Jh[n_]]) - hy)
                hit[n_] = (not o_ or h_ >= 1e-3) and h_ < rr_ - 1e-6
            hole_blk[(Ih * nj + Jh)[hit]] = True
        # ---- free, a layer: no pad on it keeps a track off, and every via lets it; on the pads' layer the points only
        # the part's own pads keep a track off (own_by: those pads, in the layer's order)
        own_by = {}
        for l_ in layers:
            if on[l_]:
                bad = np.zeros(n_pts, bool)
                sel = a_trk & on_l[l_][K]
                bad[F[sel]] = True
                ok = ~bad & v_ok
            else:
                ok = v_ok & (9.0 >= t_trk)
            f = np.nonzero(ok)[0]
            self.free[l_].update(zip((f // nj).tolist(), (f % nj).tolist()))
            if m > 1 and l_ == self.pad_layer and on[l_]:
                sel = np.nonzero(sel & v_ok[F])[0]
                sel = sel[np.lexsort((K[sel], F[sel]))]
                bk = {}
                for f_, k in zip(F[sel].tolist(), K[sel].tolist()):
                    bk.setdefault(f_, []).append(P[k])
                for f_, ps_ in bk.items():
                    if all(id(p_) in mine_ for p_ in ps_):
                        own_by[(f_ // nj, f_ % nj)] = ps_
        # ---- the via sites (FINE: a point of the half-pitch lattice alone): none's copper -- every net; one net's alone
        # -- that net's; else none
        site = np.ones((ni, nj), bool)
        if m > 1:
            site[np.arange(ni) % m != 0, :] = False
            site[:, np.arange(nj) % m != 0] = False
        site = site.ravel() & ~hole_blk
        bF, bN = np.concatenate(bF), np.concatenate(bN)
        taken = np.zeros(n_pts, bool)
        taken[bF] = True
        f = np.nonzero(site & ~taken)[0]
        self.site_ok.update(zip((f // nj).tolist(), (f % nj).tolist()))
        nets_at = {}
        for f_, n_ in zip(bF.tolist(), bN.tolist()):
            nets_at.setdefault(f_, set()).add(n_)
        for f_ in np.nonzero(site & taken)[0].tolist():
            ns_ = nets_at[f_]
            if len(ns_) == 1 and 0 not in ns_:
                self.site_nets[(f_ // nj, f_ % nj)] = next(iter(ns_))
        return own_by

    READ = 1 << 16          # (steps read at once)

    def _rb_cuts(self, layers, near, on, rch, more, thr, balls_, steps_):
        """_read_board's steps no track may take (self.cut): on each layer, for each pad on it in the layer's order,
        every step -- along a row, a column, a site's diagonal; a ball's m points on where the point beside it is no
        track's -- out of a point a track may stand on (or a ball), within the span of the pad's reach and bar, to
        another, the pad within reach of the step, that does not leave the pad's own copper and passes nearer it than
        the bar at one of its samples a hundredth of a millimetre apart: added, both ways, in the loop's order (pad,
        point, step) where not cut already. A pad and a step are one reading on every layer: all are read at once
        (_PadForm.dist); the projection's hypot, and a drawn pad's distances, may round apart from math.hypot and
        point_to_pad_distance in the last place -- such a reading within _RB_BAND of its bar is asked of the scalar
        code for that step"""
        from check_drc import point_to_pad_distance
        m, ni, nj, band = self.m, self.ni, self.nj, _RB_BAND
        X, Y = np.asarray(self.X, float), np.asarray(self.Y, float)
        xs = np.array([self.xy((i, 0))[0] for i in range(ni)], float)
        ys = np.array([self.xy((0, j))[1] for j in range(nj)], float)

        def one(p, a, b, thr_, rc):
            """the scalar reading of step a-b against pad p"""
            qa, qb = self.xy(a), self.xy(b)
            ux, uy = qb[0] - qa[0], qb[1] - qa[1]
            ln = math.hypot(ux, uy)
            t_ = max(0.0, min(1.0, ((p.global_x - qa[0]) * ux + (p.global_y - qa[1]) * uy) / (ln * ln)))
            if math.hypot(qa[0] + t_ * ux - p.global_x, qa[1] + t_ * uy - p.global_y) > rc:
                return False
            if point_to_pad_distance(qa[0], qa[1], p) <= 1e-9 or point_to_pad_distance(qb[0], qb[1], p) <= 1e-9:
                return False
            n_ = max(2, int(ln / 0.01))
            return any(point_to_pad_distance(qa[0] + ux * t / n_, qa[1] + uy * t / n_, p) < thr_ for t in range(1, n_))
        # ---- the points each layer's steps join (a point a track may stand on, or a ball), and a ball's steps m points
        # on where the point beside it is no track's (FINE), in the order of ((1, 0), (-1, 0), (0, 1), (0, -1))
        E, PD = {}, {}
        dirs4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
        for l_ in layers:
            E[l_] = np.zeros(ni * nj, bool)
            ends_ = self.free[l_] | balls_
            if ends_:
                E[l_][np.fromiter((i * nj + j for i, j in ends_), dtype=np.int64, count=len(ends_))] = True
            E[l_] = E[l_].reshape(ni, nj)
            PD[l_] = {}
            if m > 1:
                for b_ in balls_:
                    ds_ = tuple((m * a_, m * c_) for a_, c_ in dirs4 if (b_[0] + a_, b_[1] + c_) not in self.free[l_])
                    if ds_:
                        PD[l_][b_] = ds_
        P = _pads_on(near, on, layers)
        kof = {id(p): k for k, p in enumerate(P)}
        if not P:
            return
        F_ = _PadForm(P)
        thr_k = np.array([thr + more[id(p)] for p in P], float)
        rc_k = np.array([rch[id(p)] + (thr + more[id(p)]) for p in P], float)
        # (each pad's span of points: Array.span's bisect, for every pad at once)
        i0 = np.maximum(np.searchsorted(X, F_.gx - rc_k, side='left') - m - 1, 0)
        i1 = np.minimum(np.searchsorted(X, F_.gx + rc_k, side='right') + m, ni - 1)
        j0 = np.maximum(np.searchsorted(Y, F_.gy - rc_k, side='left') - m - 1, 0)
        j1 = np.minimum(np.searchsorted(Y, F_.gy + rc_k, side='right') + m, nj - 1)
        # (A DRAWN PAD's points: its reach is a circle round its centre, and a pad drawn as a frame or long strips -- a
        # shield's -- reaches every point of the lattice while its copper crosses a few of them; every step of the
        # lattice was then measured against it, sample by sample, vertex by vertex. Its copper is its polygons and
        # nothing else (point_to_pad_distance), so a step any of whose samples stands within the bar (and a hair) of
        # it starts within m points of one polygon's box so widened: its points are those boxes' (drawn), within its
        # span, and a step left out is one no reading cuts)
        drawn = {}
        for k in np.nonzero(F_.poly)[0].tolist():
            w_ = thr_k[k] + 1e-6
            mk = np.zeros((ni, nj), bool)
            for poly in P[k].polygons:
                if not len(poly):
                    continue
                px_, py_ = [x for x, _y in poly], [y for _x, y in poly]
                a0 = max(i0[k], np.searchsorted(X, min(px_) - w_, side='left') - m - 1)
                a1 = min(i1[k], np.searchsorted(X, max(px_) + w_, side='right') + m)
                b0 = max(j0[k], np.searchsorted(Y, min(py_) - w_, side='left') - m - 1)
                b1 = min(j1[k], np.searchsorted(Y, max(py_) + w_, side='right') + m)
                if a0 <= a1 and b0 <= b1:
                    mk[a0:a1 + 1, b0:b1 + 1] = True
            drawn[k] = tuple(q.astype(np.int64) for q in np.nonzero(mk))
            i1[k] = i0[k] - 1                       # (its points are drawn[k]'s, not its span's whole box)
        Eany = np.zeros((ni, nj), bool)
        for l_ in layers:
            Eany |= E[l_]

        def pairs(ks):
            """(k, i, j): pads ks' spans' points, a pad's i then j ascending, the drawn pads' (drawn) after the rest --
            the steps cut are kept in (pad, point, step) order, whatever order they are read in"""
            ks = np.asarray(ks, np.int64)
            wi, wj = np.maximum(i1[ks] - i0[ks] + 1, 0), np.maximum(j1[ks] - j0[ks] + 1, 0)
            cnt = wi * wj
            Kp = np.repeat(ks, cnt)
            t = np.arange(int(cnt.sum())) - np.repeat(np.cumsum(cnt) - cnt, cnt)
            wj_ = np.repeat(wj, cnt)
            out = [(Kp, i0[Kp] + t // wj_, j0[Kp] + t % wj_)]
            out += [(np.full(len(drawn[k][0]), k, np.int64),) + drawn[k] for k in ks.tolist() if k in drawn]
            return tuple(np.concatenate([o[q] for o in out]) for q in range(3))

        def read(Kc, ai, aj, bi, bj):
            """whether each step a -> b is cut by pad Kc (arrays), as one() answers"""
            qax, qay, qbx, qby = xs[ai], ys[aj], xs[bi], ys[bj]
            ux, uy = qbx - qax, qby - qay
            # (the step's length and its samples' count: math.hypot of each length the lattice has, as one() reads it)
            Ux, ix = np.unique(ux, return_inverse=True)
            Uy, iy = np.unique(uy, return_inverse=True)
            lt = [[math.hypot(u, v) for v in Uy.tolist()] for u in Ux.tolist()]
            ln = np.array(lt, float).reshape(len(Ux), len(Uy))[np.ravel(ix), np.ravel(iy)]
            nt = np.array([[max(2, int(v / 0.01)) if v > 0 else 0 for v in r_] for r_ in lt], np.int64).reshape(len(Ux), len(Uy))
            nn = nt[np.ravel(ix), np.ravel(iy)]
            px, py, rc, th = F_.gx[Kc], F_.gy[Kc], rc_k[Kc], thr_k[Kc]
            unsure = ln <= 0
            with np.errstate(divide='ignore', invalid='ignore'):
                t_ = np.maximum(0.0, np.minimum(1.0, ((px - qax) * ux + (py - qay) * uy) / (ln * ln)))
            dd = np.hypot(qax + t_ * ux - px, qay + t_ * uy - py)
            unsure |= np.abs(dd - rc) <= band
            live = (dd <= rc) & ~unsure
            plain = ~F_.poly[Kc]
            da_, db_ = np.zeros(len(Kc)), np.zeros(len(Kc))
            w = np.nonzero(live & plain)[0]
            da_[w] = F_.dist(Kc[w], qax[w], qay[w])
            db_[w] = F_.dist(Kc[w], qbx[w], qby[w])
            for k in np.unique(Kc[live & ~plain]).tolist():
                w2 = np.nonzero(live & ~plain & (Kc == k))[0]
                da_[w2] = _PadForm.poly_dist(P[k], qax[w2], qay[w2])
                db_[w2] = _PadForm.poly_dist(P[k], qbx[w2], qby[w2])
                bad = (np.abs(da_[w2] - 1e-9) <= band) | (np.abs(db_[w2] - 1e-9) <= band)
                unsure[w2[bad]] = True
            live &= ~unsure & (da_ > 1e-9) & (db_ > 1e-9)
            hit = np.zeros(len(Kc), bool)
            for n_ in np.unique(nn[live]).tolist():
                w = np.nonzero(live & (nn == n_))[0]
                tt = np.arange(1, n_)[None, :]
                sx = qax[w][:, None] + ux[w][:, None] * tt / n_
                sy = qay[w][:, None] + uy[w][:, None] * tt / n_
                pw = plain[w]
                if pw.any():
                    v = w[pw]
                    hit[v] = (F_.dist(Kc[v][:, None], sx[pw], sy[pw]) < th[v][:, None]).any(axis=1)
                # (a drawn pad: where the two ends stand so far off that no place between them comes to the bar, none is asked)
                far_off = (da_[w] + db_[w] - ln[w]) / 2 > th[w] + band + 1e-6
                for k in np.unique(Kc[w[~pw & ~far_off]]).tolist():
                    sel = (~pw) & ~far_off & (Kc[w] == k)
                    v = w[sel]
                    ds = _PadForm.poly_dist(P[k], sx[sel], sy[sel])
                    sure = (ds < th[v][:, None] - band).any(axis=1)
                    hit[v] = sure
                    unsure[v[~sure & (np.abs(ds - th[v][:, None]) <= band).any(axis=1)]] = True
            for n_ in np.nonzero(unsure)[0].tolist():
                k = int(Kc[n_])
                hit[n_] = one(P[k], (int(ai[n_]), int(aj[n_])), (int(bi[n_]), int(bj[n_])), float(thr_k[k]), float(rc_k[k]))
            return hit
        # ---- every pad's regular steps, read once for every layer it stands on
        Kp, I, J = pairs(range(len(P)))
        ok = Eany[I, J]
        Kp, I, J = Kp[ok], I[ok], J[ok]
        parts = []
        for s_, (da, dc) in enumerate(steps_):
            bi, bj = I + da, J + dc
            ok = (bi >= 0) & (bi < ni) & (bj >= 0) & (bj < nj)
            ok[ok] = Eany[bi[ok], bj[ok]]
            q_ = Kp[ok], I[ok], J[ok], bi[ok], bj[ok]
            # (a part of them at a time, those cut alone kept: every step near every pad with its samples was a gigabyte on a long row)
            hit = np.zeros(len(q_[0]), bool)
            for n_ in range(0, len(hit), self.READ):
                hit[n_:n_ + self.READ] = read(*(v[n_:n_ + self.READ] for v in q_))
            parts.append((*(v[hit] for v in q_), np.full(int(hit.sum()), s_, np.int64)))
        Kc, ai, aj, bi, bj, sk = (np.concatenate([q[k] for q in parts]) for k in range(6))
        for l_ in layers:
            cut, El = self.cut[l_], E[l_]
            ol = np.zeros(len(P), bool)
            for p in on[l_]:
                ol[kof[id(p)]] = True
            sel = ol[Kc] & El[ai, aj] & El[bi, bj]
            rows = [np.stack([Kc[sel], ai[sel], aj[sel], sk[sel], bi[sel], bj[sel]], 1)]
            # (...and the balls' steps m points on, read for this layer: few)
            if PD[l_]:
                Bm = np.zeros((ni, nj), bool)
                for b_ in PD[l_]:
                    Bm[b_] = True
                ks = [kof[id(p)] for p in on[l_]]
                Kq, Iq, Jq = pairs(ks)
                w = np.nonzero(Bm[Iq, Jq] & El[Iq, Jq])[0]
                qk, qa_, qb_, qs_ = [], [], [], []
                for n_ in w.tolist():
                    a = (int(Iq[n_]), int(Jq[n_]))
                    for s_, (da, dc) in enumerate(PD[l_][a]):
                        b = (a[0] + da, a[1] + dc)
                        if 0 <= b[0] < ni and 0 <= b[1] < nj and El[b]:
                            qk.append(int(Kq[n_])); qa_.append(a); qb_.append(b); qs_.append(len(steps_) + s_)
                if qk:
                    qk_ = np.array(qk, np.int64)
                    A_, B_ = np.array(qa_, np.int64), np.array(qb_, np.int64)
                    h2 = read(qk_, A_[:, 0], A_[:, 1], B_[:, 0], B_[:, 1])
                    rows.append(np.stack([qk_[h2], A_[h2, 0], A_[h2, 1], np.array(qs_, np.int64)[h2], B_[h2, 0], B_[h2, 1]], 1))
            R_ = np.concatenate(rows)
            R_ = R_[np.lexsort((R_[:, 3], R_[:, 2], R_[:, 1], R_[:, 0]))]
            for k, i, j, _s, b0, b1 in R_.tolist():
                a, b = (i, j), (b0, b1)
                if (a, b) not in cut:
                    cut.add((a, b))
                    cut.add((b, a))

    def _pad_more(self, p, clr):
        """how much more than the clearance `clr` the lattice keeps another net's copper off pad p: its own clearance
        above the board's (pad_more) -- an array that knows more of the board's rules says more (QfnArray)"""
        return pad_more(p, clr)

    def _pads_near(self, pcb, bx):
        """the board's pads read onto the lattice: each whose centre stands in the box `bx` (x0, y0, x1, y1)"""
        return [p for f in pcb.footprints.values() for p in f.pads
                if bx[0] <= p.global_x <= bx[2] and bx[1] <= p.global_y <= bx[3]]

    def _keep_out(self, pcb, rules):
        """THE BOARD'S KEEP-OUT AREAS kept off the lattice, as the router stamps them (mask_artwork.routing_keepouts: the
        rule areas and the mask artwork): on each layer an area keeps tracks off, no point a track's centre stands on
        nearer it than the track's half and the area's own clearance (the copper clearance where it gives none); where
        an area keeps vias off, on any copper layer, no via site nearer it than the via's half and that clearance
        (self.ko_sites, which _valid refuses too)"""
        import shapely
        from mask_artwork import routing_keepouts
        trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
        cu = list(pcb.board_info.copper_layers or self.free)
        X, Y = np.asarray(self.X, float), np.asarray(self.Y, float)
        ko_sites = set()
        for ko in routing_keepouts(pcb):
            poly = ko.get('polygon') or []
            no_t, no_v = not ko.get('tracks_allowed', True), not ko.get('vias_allowed', True)
            if len(poly) < 3 or not (no_t or no_v):
                continue
            # (its layers as the router's obstacle map reads them: '*.Cu' every one, 'F&B.Cu' the outer two, none
            # listed every one)
            kl, lays = ko.get('layers') or set(), set()
            for ln in kl:
                if ln in cu:
                    lays.add(ln)
                elif ln == '*.Cu':
                    lays.update(cu)
                elif ln in ('F&B.Cu', 'F&B'):
                    lays.update((cu[0], cu[-1]))
            if not kl:
                lays = set(cu)
            if not lays:
                continue
            c_ = clr if ko.get('clearance') is None else float(ko['clearance'])
            area = shapely.Polygon(poly, [h_ for h_ in (ko.get('holes') or []) if len(h_) >= 3])
            r_t, r_v = trk / 2 + c_ - 1e-6, via / 2 + c_ - 1e-6
            x0_, y0_, x1_, y1_ = area.bounds
            reach = max(r_t, r_v)
            ii = np.nonzero((X >= x0_ - reach) & (X <= x1_ + reach))[0]
            jj = np.nonzero((Y >= y0_ - reach) & (Y <= y1_ + reach))[0]
            if not len(ii) or not len(jj):
                continue
            gi, gj = np.meshgrid(ii, jj, indexing='ij')
            gi, gj = gi.ravel(), gj.ravel()
            d_ = shapely.distance(area, shapely.points(X[gi], Y[gj]))
            if no_t:
                hit = [(int(i_), int(j_)) for i_, j_, dd in zip(gi, gj, d_) if dd < r_t]
                for l_ in lays:
                    if l_ in self.free:
                        self.free[l_].difference_update(hit)
            if no_v:
                ko_sites.update((int(i_), int(j_)) for i_, j_, dd in zip(gi, gj, d_) if dd < r_v)
        self.site_ok -= ko_sites
        for q in ko_sites:
            self.site_nets.pop(q, None)
        self.ko_sites = frozenset(ko_sites)

    def _edges(self, pcb, rules):
        """THE BOARD'S EDGES kept off the lattice as the grade reads them (check_drc.board_edge_geometry: its outline, cut-outs,
        milled contours): no point a track's centre stands on off the board or nearer an edge than the track's half and the
        edge clearance (edge_rule), and no via site nearer one than the via's half and it. A part whose face stands at
        the edge keeps its lattice on the board where the room in front of it is less than its fan's depth, and an array
        that stands round holes in the board has no way across them"""
        from check_drc import board_edge_geometry
        rings, outer, cutouts = board_edge_geometry(pcb.board_info, rect_ring=True)
        if not rings or not outer:
            return
        import shapely
        edge = edge_rule(pcb, rules)
        r_t = max(rules['fan_track'], rules['track']) / 2 + edge - 1e-6
        r_v = rules['via_size'] / 2 + edge - 1e-6
        outers = [outer] if isinstance(outer[0], tuple) else outer
        board = shapely.union_all([shapely.Polygon(o_) for o_ in outers])
        if cutouts:
            board = board.difference(shapely.union_all([shapely.Polygon(c_) for c_ in cutouts]))
        edges = shapely.MultiLineString([list(r_) + [r_[0]] for r_ in rings])
        X, Y = np.asarray(self.X, float), np.asarray(self.Y, float)
        field = shapely.box(X.min(), Y.min(), X.max(), Y.max())
        if shapely.distance(edges, field) >= max(r_t, r_v) and shapely.covers(board, field):
            return
        gi, gj = np.meshgrid(np.arange(len(X)), np.arange(len(Y)), indexing='ij')
        gi, gj = gi.ravel(), gj.ravel()
        pts = shapely.points(X[gi], Y[gj])
        d_ = shapely.distance(edges, pts)
        off = ~shapely.covers(board, pts)
        hit_t, hit_v = off | (d_ < r_t), off | (d_ < r_v)
        if not (hit_t.any() or hit_v.any()):            # (a via keeps its own half off, more than a track's: a row of sites may stand too near where every point of it is well)
            return
        hit = {(int(i_), int(j_)) for i_, j_ in zip(gi[hit_t], gj[hit_t])}
        for l_ in self.free:
            self.free[l_].difference_update(hit)
        ko = {(int(i_), int(j_)) for i_, j_ in zip(gi[hit_v], gj[hit_v])}
        self.site_ok -= ko
        for q in ko:
            self.site_nets.pop(q, None)
        self.ko_sites = frozenset(self.ko_sites | ko)

    # ---- THE ARRAY'S OWN GEOMETRY, asked by lattice_ends: a ball's places, a via site's balls, the pattern. A ball
    # array's below; a row part answers its own (QfnArray)
    hugs = False            # (two lanes' tracks held to the lanes' audit's bar, near_tables)
    kind = 'bga'
    shares_sites = False        # (balls of a poured net with a via site in common tied as one, lattice_ends.prepare)
    pins_together = False       # (a row part's supply pins read together: RowArray)
    searched = False            # (nothing of a pin's laid or kept for it before the search: RowArray)
    reads_keepouts = True       # (the board's keep-out areas kept off the lattice's points and via sites: _keep_out)
    ko_sites = frozenset()      # (...the via sites a keep-out area takes)
    served = frozenset()        # (pad numbers whose copper the board already joins to their net: no plan of the array's)

    def ball_points(self):
        """each pad's lattice point (pad number -> point): a ball's, on the half-pitch lattice's even points"""
        m = self.m
        return {p.pad_number: (m * int(round((p.global_x - self.x0) / self.hx)), m * int(round((p.global_y - self.y0) / self.hy)))
                for p in self.pads}

    def ball_set(self):
        """the balls every step out of one is measured from (_read_board's cuts): each pad's point, two pads of one number
        both"""
        m = self.m
        return {(m * int(round((p.global_x - self.x0) / self.hx)), m * int(round((p.global_y - self.y0) / self.hy))) for p in self.pads}

    def own_points(self, own_by):
        """FINE: the points between a ball and the first points a step of its takes -- m on -- that its own pad keeps
        every track off: its own lane's, and a strap's of its net, pass them. `own_by`: point -> the part's own pads
        alone that keep a track off it"""
        m = self.m
        own = {}
        for q_, ps_ in own_by.items():
            if len(ps_) != 1:
                continue
            b_ = self.ball[ps_[0].pad_number]
            if q_ != b_ and abs(q_[0] - b_[0]) < m and abs(q_[1] - b_[1]) < m:
                own[q_] = b_
        return own

    def sites_of(self, b, edgevia=True):
        """the points a via of ball b may stand on beside it: the four in the gaps round it -- and, of a ball of the
        array's outer row or column, the one straight off the edge (`edgevia`, lattice_ends.EDGEVIA)"""
        m = self.m
        out = [(b[0] + m * a_, b[1] + m * c_) for a_, c_ in _DIAG]
        if edgevia:
            if b[0] == 2 * m:
                out.append((m, b[1]))
            if b[0] == self.ni - 1 - 2 * m:
                out.append((self.ni - 1 - m, b[1]))
            if b[1] == 2 * m:
                out.append((b[0], m))
            if b[1] == self.nj - 1 - 2 * m:
                out.append((b[0], self.nj - 1 - m))
        # (...none whose stub from the ball does not clear a pad on the pads' layer)
        cut_ = self.cut[self.pad_layer]
        if cut_:
            out = [s_ for s_ in out if (b, s_) not in cut_]
        return out

    def edge_sites(self, b, edgevia=True):
        """the places of ball b no gap between the balls passes: the point straight off the edge of an outer ball
        (sites_of past the four in the gaps)"""
        return self.sites_of(b, edgevia)[4:]

    def around(self, b):
        """the points round ball b its first steps and its vias stand on: its sites (the diagonals, m on) and the points
        between it and the next balls along its row and its column, as far as their middle -- the half-pitch lattice's
        eight round it"""
        m = self.m
        return [(b[0] + m * a_, b[1] + m * c_) for a_, c_ in _DIAG] + [(b[0] + t_ * a_, b[1] + t_ * c_) for a_, c_ in _ORTH for t_ in range(1, m + 1)]

    def balls_by(self, s, edgevia=True):
        """the lattice points whose ball could have its via on site s: diagonally beside it, and straight inside it"""
        m = self.m
        return [(s[0] + m * a_, s[1] + m * c_) for a_, c_ in _DIAG] + ([(s[0] + m * a_, s[1] + m * c_) for a_, c_ in _ORTH] if edgevia else [])

    def pat_site(self, b):
        """ball b's own via site of THE PATTERN: beside it on the diagonal away from the array's middle -- every ball its
        own, none shared (a dog-bone fanout's rule)"""
        return (b[0] + (self.m if 2 * b[0] >= self.ni - 1 else -self.m), b[1] + (self.m if 2 * b[1] >= self.nj - 1 else -self.m))

    def via_near(self, via, clr):
        """THE POINTS TOO NEAR A VIA FOR ANOTHER: every step off it shorter than via_pitch -- a via and the clearance, or
        the run's drill and the board's hole-to-hole rule, the larger -- by this array's own half pitch. Two vias,
        whoever's and of whatever nets, stand on no two such points. Held to the copper alone, a via in a ball's pad
        stood on the diagonal of a via beside the ball, 0.57 mm off at a 0.8 mm pitch, where the board's 0.5 mm between
        two 0.2 mm holes asks 0.7: the field shipped two hundred such pairs, and every bus lost the lanes they held"""
        vv = via_pitch(via, clr, getattr(self, '_via_rules', {}))
        A = int(math.ceil(vv / min(self.hx, self.hy))) + 1
        return tuple((self.m * a_, self.m * c_) for a_ in range(-A, A + 1) for c_ in range(-A, A + 1) if (a_, c_) != (0, 0)
                     and math.hypot(a_ * self.hx, c_ * self.hy) < vv - 1e-6)

    def is_site(self, b, t):
        """t is one of ball b's via sites (beside it), not another ball a strap reaches"""
        return abs(t[0] - b[0]) <= self.m and abs(t[1] - b[1]) <= self.m

    def pad_stub(self, pad):
        """the track from pad `pad` to its ball, where the ball stands off the pad: ((x, y), (x, y)) or None (a ball's
        point is its pad's middle)"""
        return None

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
        more = getattr(self, '_more', {})
        out = {}
        for l_, (ox, oy) in offs.items():
            if ox <= 0 and oy <= 0:
                continue
            pads = [p for p in self._on.get(l_, ()) if p.pad_type != 'np_thru_hole']
            if not pads:
                continue
            cx = np.array([p.global_x for p in pads])
            cy = np.array([p.global_y for p in pads])
            rr = np.array([self._rch[id(p)] + more.get(id(p), 0.0) for p in pads])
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
                    if any(segment_to_pad_copper_distance(q2[0], q2[1], e[0], e[1], pads[k])
                           < self._t_trk + more.get(id(pads[k]), 0.0) for k in near.tolist() for e in ends):
                        got[pt] = got.get(pt, 0) | (1 << b)
            if got:
                out[l_] = got
        return out

    def near_tables(self, rules):
        """FINE (m > 1): what stands too near what, by a point's place in the lattice's period (2 m along each axis,
        the lines' pattern repeating): {(i % P, j % P): [(a, c)..]} --
          tt: another lane's track at (a, c) off a track: their centres nearer than a track and the clearance (`hugs`: and
              what the lanes' audit adds to it -- the hug clearance and half a grid step);
          tv[k]: a track at (a, c) off a via, or a via off a track -- on the pads' layer (k 0) or another (k 1) --
              nearer than lattice_ends' via_off bars: the via, the clearance and the track (on another layer the
              lanes' audit's bar, the wider).
        Each measured between the two points as the lattice stands them (every track of it laid within w, the wider of
        the fan-out's and the lanes')"""
        P = 2 * self.m
        w, _s, _sp = fine_rules(rules)
        clr, via = rules['clearance'], rules['via_size']
        need = w + clr + (0.005 + rules.get('grid', 0.025) / 2 if self.hugs else 0.0)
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

    def read_tracks(self, tracks, rules):
        """THE TRACKS THAT STAND ON THE LATTICE, `tracks` -- the board's own (lattice_ends.prepare), and those an earlier
        lattice of the part laid (QfnArray, HELD): no point nearer one on its layer than a lane's track clears it, no via
        site nearer one, on ANY copper layer, than a via does -- a via goes through them all --, and no step between two
        points that passes one nearer than a track may (_track_steps). Each track is asked of the points within its reach
        alone, a window of the lattice, all of them at once; a reading within _RB_BAND of its bar is
        lattice_ends.seg_dist's own, so the answer is the one a loop over every point gives. (That loop stood in
        prepare: 1500 tracks against every point of one fine-pitch part's lattice, 22 s; so, 0.3 s, the lattice the
        same to the last step)"""
        if not tracks:
            return
        from lattice_ends import seg_dist, seg_gap
        trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
        X = np.array([self.xy((i, 0))[0] for i in range(self.ni)], float)
        Y = np.array([self.xy((0, j))[1] for j in range(self.nj)], float)
        for s in tracks:
            on = s.layer in self.free           # (a layer the lanes do not use: its tracks close via sites alone)
            a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
            r_ = s.width / 2 + max(trk, via) / 2 + clr + 1e-3
            i0, i1 = int(np.searchsorted(X, min(a[0], b[0]) - r_)), int(np.searchsorted(X, max(a[0], b[0]) + r_, side='right'))
            j0, j1 = int(np.searchsorted(Y, min(a[1], b[1]) - r_)), int(np.searchsorted(Y, max(a[1], b[1]) + r_, side='right'))
            if i0 < i1 and j0 < j1:
                gx, gy = np.meshgrid(X[i0:i1], Y[j0:j1], indexing='ij')
                vx, vy = b[0] - a[0], b[1] - a[1]
                L2 = vx * vx + vy * vy
                tt = np.zeros_like(gx) if L2 < 1e-12 else np.clip(((gx - a[0]) * vx + (gy - a[1]) * vy) / L2, 0.0, 1.0)
                dq = np.hypot(gx - a[0] - tt * vx, gy - a[1] - tt * vy) - s.width / 2

                def nearer(bar):
                    hit = dq < bar                                                      # noqa: B023
                    for i_, j_ in np.argwhere(np.abs(dq - bar) < _RB_BAND).tolist():    # noqa: B023
                        hit[i_, j_] = seg_dist(self.xy((i_ + i0, j_ + j0)), a, b) - s.width / 2 < bar       # noqa: B023
                    ii, jj = np.nonzero(hit)
                    return list(zip((ii + i0).tolist(), (jj + j0).tolist()))            # noqa: B023
                if on:
                    self.free[s.layer].difference_update(nearer(trk / 2 + clr - 1e-6))
                for q in nearer(via / 2 + clr - 1e-6):
                    self.site_ok.discard(q)
                    self.site_nets.pop(q, None)
            # (...and THE STEP BETWEEN two points that both clear it is closed where the step does not: a track off the
            # lattice's lines -- a ball joined to its pad beneath the array by a straight track, a kept lane's diagonal --
            # passes between two points half a pitch apart, a track's bar off each, and a lane stepping from one to the
            # other is laid across it. Array.cut, as for a pad off the lattice. One board's field had a ball's way out
            # laid across another net's join beneath the array: the lane failed its grade, was put back as it came and
            # shipped open from the bus step, and three rungs of the fab ladder were tried for it)
            if s.layer in self.cut:
                thr_ = s.width / 2 + trk / 2 + clr - 1e-6
                cut = self.cut[s.layer]
                for p_, q_ in self._track_steps(X, Y, a, b, s.width, thr_, seg_dist, seg_gap):
                    if (p_, q_) not in cut:
                        cut.add((p_, q_))
                        cut.add((q_, p_))

    def _track_steps(self, X, Y, a, b, width, thr_, seg_dist, seg_gap):
        """the steps (p, q) of the lattice (its lines `X`, `Y`; each step of a row, a column, a via site's diagonal) that
        track a-b of `width` keeps a lane's track off: neither end within its half width of it (its own copper: a step out
        of a track's end, its net going on from there, is not measured against it, as a ball's first step is not against
        its own pad), the step nearer it than `thr_` (seg_gap) -- lattice_ends' measures, each step's answer theirs, in
        the order a loop over the points and then the steps meets them. Every step is read at once with numpy first; one
        whose reading stands within a hair (_RB_BAND, far past what the two can differ by in rounding) of either bar is
        asked of seg_dist / seg_gap themselves"""
        m, w_ = self.m, width / 2 + 1e-9
        ia, ib = self.span(0, min(a[0], b[0]) - thr_, max(a[0], b[0]) + thr_, m)
        ja, jb = self.span(1, min(a[1], b[1]) - thr_, max(a[1], b[1]) + thr_, m)
        if ib < ia or jb < ja:
            return []
        I, J = np.meshgrid(np.arange(ia, ib + 1), np.arange(ja, jb + 1), indexing='ij')
        I, J = I.ravel(), J.ravel()
        ax, ay, bx, by = a[0], a[1], b[0], b[1]

        def dist(qx, qy, ux, uy, wx, wy):
            # (lattice_ends.seg_dist, arrays broadcast)
            vx, vy = wx - ux, wy - uy
            L2 = vx * vx + vy * vy
            with np.errstate(divide='ignore', invalid='ignore'):
                t = np.where(L2 < 1e-12, 0.0, np.maximum(0.0, np.minimum(1.0, ((qx - ux) * vx + (qy - uy) * vy) / L2)))
            return np.hypot(qx - ux - t * vx, qy - uy - t * vy)

        def o(ux, uy, vx, vy, wx, wy):
            return (vx - ux) * (wy - uy) - (vy - uy) * (wx - ux)
        out = []
        for n_, (di, dj) in enumerate(((1, 0), (0, 1), (m, m), (m, -m))):
            I2, J2 = I + di, J + dj
            ok = (I2 >= 0) & (I2 < self.ni) & (J2 >= 0) & (J2 < self.nj)
            pi, pj, qi, qj = I[ok], J[ok], I2[ok], J2[ok]
            if not len(pi):
                continue
            px, py, qx, qy = X[pi], Y[pj], X[qi], Y[qj]
            near = np.minimum(dist(px, py, ax, ay, bx, by), dist(qx, qy, ax, ay, bx, by))
            across = (o(px, py, qx, qy, ax, ay) * o(px, py, qx, qy, bx, by) < 0) \
                & (o(ax, ay, bx, by, px, py) * o(ax, ay, bx, by, qx, qy) < 0)
            gap = np.where(across, 0.0, np.minimum(near, np.minimum(dist(ax, ay, px, py, qx, qy), dist(bx, by, px, py, qx, qy))))
            sure = (near > w_ + _RB_BAND) & ((gap < thr_ - _RB_BAND) | (gap > thr_ + _RB_BAND))
            for k in np.nonzero(sure & (gap < thr_))[0].tolist():
                out.append((int(pi[k]), int(pj[k]), n_, (int(qi[k]), int(qj[k]))))
            for k in np.nonzero(~sure & (near > w_ - _RB_BAND))[0].tolist():
                p_, q_ = (int(pi[k]), int(pj[k])), (int(qi[k]), int(qj[k]))
                if min(seg_dist(self.xy(p_), a, b), seg_dist(self.xy(q_), a, b)) <= w_:
                    continue
                if seg_gap(self.xy(p_), self.xy(q_), a, b) < thr_:
                    out.append((p_[0], p_[1], n_, q_))
        out.sort()
        return [((i, j), q_) for i, j, _n, q_ in out]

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

    def off(self, pad, d=None):
        """how far to one side of the way to the other array a pad stands (`d`: that way, of one bus of several off this array)"""
        d = d or self.d
        nrm = (-d[1], d[0])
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


# ================================ A ROW PART ON FOUR FACES (a QFN) ================================
# The same lattice for a part whose pins stand in rows along the sides of a rectangle, each pad pointing out of it, an
# exposed pad (or nothing) inside: lanes leave by the pins' own axes and reach a BOUNDARY rectangle some way out, the
# lattice's border. Every band and region is read off the part and the run's rules -- the pitch along each axis, the
# pins a face, the pads' ends, the exposed pad (or none), the clearance, track and via -- never assumed.
_NRM = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}
# (EACH SIGNAL PIN'S START KEPT CLEAR: its lane's straight run out of the pad row, to the depth its face's fan puts the
# first row of vias (fan_depth), is its own -- no other net's via a via's bar off it (here, as a pad of its net is
# read), no other lane's track a track and a clearance off it (the caller: lattice_qfn). QFN_KEEP: that depth's
# multiple, 0 none)
QFN_KEEP = 1.0
# (a supply pin with no via site once its neighbours' stubs and the lanes' starts stand: chosen again past its ball, at
# most this often)
QFN_RECHOOSE = 3


def _seg_dist(q, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / L2))
    return math.hypot(q[0] - a[0] - t * vx, q[1] - a[1] - t * vy)


def pins_phase(off, h, tol=0.02):
    """how far off the lines a step `h` apart through 0 the most of `off` stand, in (-h/2, h/2]: 0 where as many stand on
    them as on any others"""
    at_ = []                # [[a phase, the values that share it]]
    for v in off:
        r_ = v - h * round(v / h)
        near = next((g for g in at_ if min(abs(r_ - g[0]), h - abs(r_ - g[0])) <= tol), None)
        if near is None:
            at_.append([r_, 1])
        else:
            near[1] += 1
    if not at_:
        return 0.0
    most = max(n for _r, n in at_)
    best = min((g[0] for g in at_ if g[1] == most), key=abs)
    return 0.0 if abs(best) <= tol else best


def pin_pitch(gaps):
    """The pitch a row's pins stand at, of the GAPS between them (0.0 where there are none). Pins drawn in mils or to a
    thousandth of a millimetre alternate about their pitch: 0.498 and 0.5004 for a pitch of 0.5. That is the mean of the
    gaps that are one pitch, and the multiple of 0.05 mm beside it where it stands within 2 um: stepped by the smallest
    gap, the lattice's lines run off the outer pins, and no smallest gap is a multiple of the grid, so that the lattice
    was laid six times as fine (qfn_lattice.grid_for)"""
    if not gaps:
        return 0.0
    least = min(gaps)
    one = [g for g in gaps if g < least + 0.03]
    if max(one) - least < 1e-6:
        return least
    mean = sum(one) / len(one)
    near = round(round(mean / 0.05) * 0.05, 2)
    return near if abs(near - mean) <= 0.002 else mean


def qfn_geometry(fp, tol=0.02):
    """A ROW PART, its pins on two faces or more (a QFN, a QFP, a two-row connector): its pins in rows along the sides of a rectangle, every pin's pad longer
    across its row than along it, and what stands inside the rows -- one net at most (an exposed pad, or its pieces),
    or nothing. None where the part is not one: a ball array (round pads; pads inside the rows on many nets).
    {'c': (x, y), 'faces': {face: [pads along it]}, 'inside': [pads], 'pitch': (along x, along y), 'r0': {face: the
    pads' outer ends off the middle}, 'r_in': {face: their inner ends}, 'ep': the largest pad inside or None}"""
    if getattr(fp, 'row_geometry', None) is not None:
        return fp.row_geometry          # (a row of small parts shown as one: part_rows)
    pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
    if len(pads) < 6 or any(abs(p.rect_rotation or 0.0) > 1e-6 for p in pads):
        return None
    xs, ys = [p.global_x for p in pads], [p.global_y for p in pads]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    faces = {f: [] for f in 'NESW'}
    inside = []
    for p in pads:
        long_x, long_y = p.size_x > p.size_y * 1.2, p.size_y > p.size_x * 1.2
        if abs(p.global_x - x0) < tol and long_x:
            faces['W'].append(p)
        elif abs(p.global_x - x1) < tol and long_x:
            faces['E'].append(p)
        elif abs(p.global_y - y0) < tol and long_y:
            faces['N'].append(p)
        elif abs(p.global_y - y1) < tol and long_y:
            faces['S'].append(p)
        else:
            inside.append(p)
    faces = {f: sorted(v, key=lambda p: (p.global_x, p.global_y)) for f, v in faces.items() if len(v) >= 2}
    if len(faces) < 2 or sum(len(v) for v in faces.values()) < 6:
        return None
    if len({p.net_id for p in inside if p.net_id}) > 1:
        return None
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    # (the rows' rectangle: what stands inside it is inside the rows)
    def gaps(ps, ax):
        v = sorted(getattr(p, 'global_x' if ax == 0 else 'global_y') for p in ps)
        return [b - a for a, b in zip(v, v[1:]) if b - a > tol]
    px = pin_pitch([g for f in ('N', 'S') if f in faces for g in gaps(faces[f], 0)])
    py = pin_pitch([g for f in ('W', 'E') if f in faces for g in gaps(faces[f], 1)])
    if not px and not py:
        return None
    px, py = px or py, py or px
    r0, r_in = {}, {}
    for f, ps in faces.items():
        if f in 'WE':
            out_ = [abs(p.global_x - cx) + p.size_x / 2 for p in ps]
            in_ = [abs(p.global_x - cx) - p.size_x / 2 for p in ps]
        else:
            out_ = [abs(p.global_y - cy) + p.size_y / 2 for p in ps]
            in_ = [abs(p.global_y - cy) - p.size_y / 2 for p in ps]
        r0[f], r_in[f] = max(out_), min(in_)
    for p in inside:
        if not (abs(p.global_x - cx) + p.size_x / 2 <= min([r_in[f] for f in 'WE' if f in r_in] or [9e9]) + tol
                and abs(p.global_y - cy) + p.size_y / 2 <= min([r_in[f] for f in 'NS' if f in r_in] or [9e9]) + tol):
            return None             # (a pad between the rows and outside them: not a row part's)
    ep = max(inside, key=lambda p: p.size_x * p.size_y) if inside else None
    return {'c': (cx, cy), 'faces': faces, 'inside': inside, 'pitch': (px, py), 'r0': r0, 'r_in': r_in, 'ep': ep}


def pin_rows(fp, toward=None):
    """qfn_geometry of a part a bus ends at, WITHOUT ITS MOUNTING TABS: the two big pads that hold a socket stand past its pins, long across like a
    pin's, and were taken for its outermost row, the pins of that side for pads inside the rows. A part that shows ONE ROW without them (a ribbon
    connector, a card edge's face) is a row part of one face, the side of `toward` (x, y): its bus's other end. 'tabs': the pads set aside, no pin's,
    copper of their net to every lane.

    A PAD IN THE ROWS THAT SHARES ITS NUMBER is a tab too, however much it looks like a pin: a pin has a number of its own. Four tabs of one number at a
    connector's corners, as narrow as its pins, had one place among them on the lattice, which goes by the numbers, and each its track to it: 21 mm of
    ground along both rows, across every pin"""
    import types
    from escape_moves import mounting_tabs
    if getattr(fp, 'row_geometry', None) is not None:
        return qfn_geometry(fp)
    held = {id(p) for p in mounting_tabs([p for p in fp.pads if p.pad_type != 'np_thru_hole' and any(l_.endswith('.Cu') for l_ in p.layers)])}
    g = qfn_geometry(types.SimpleNamespace(pads=[p for p in fp.pads if id(p) not in held]))
    if g is not None:
        many = collections.Counter(p.pad_number for p in fp.pads)
        alike = {id(p) for ps in g['faces'].values() for p in ps if many[p.pad_number] > 1}
        pins = alike and qfn_geometry(types.SimpleNamespace(pads=[p for p in fp.pads if id(p) not in held | alike]))
        g, held = (pins, held | alike) if pins else (g, held)
        return dict(g, tabs=[p for p in fp.pads if id(p) in held])
    return _one_row(fp, toward) or qfn_geometry(fp)


def _one_row(fp, toward=None, tol=0.02):
    """pin_rows of a part whose pins (escape_moves._row_pads) all stand across one line, or None"""
    from escape_moves import _row_pads
    pins = (_row_pads(fp) or ((),))[0]
    if not pins or any(abs(p.rect_rotation or 0.0) > 1e-6 for p in pins):
        return None
    at, half = (lambda p: (p.global_x, p.global_y)), (lambda p: (p.size_x / 2, p.size_y / 2))
    c = tuple((min(at(p)[k] for p in pins) + max(at(p)[k] for p in pins)) / 2 for k in (0, 1))
    for ax in (0, 1):               # (the axis the row runs along; across it one line passes through every pin)
        ac = 1 - ax
        if any(half(p)[ac] <= half(p)[ax] for p in pins) or max(at(p)[ac] - half(p)[ac] for p in pins) >= min(at(p)[ac] + half(p)[ac] for p in pins):
            continue
        v = sorted(at(p)[ax] for p in pins)
        pitch = pin_pitch([b - a for a, b in zip(v, v[1:]) if b - a > tol])
        if not pitch:
            return None
        far = toward is not None and toward[ac] > c[ac]
        f = ('S' if far else 'N') if ax == 0 else ('E' if far else 'W')
        out = 1 if far else -1
        its = {id(p) for p in pins}
        return {'c': c, 'faces': {f: sorted(pins, key=lambda p: (p.global_x, p.global_y))}, 'inside': [], 'pitch': (pitch, pitch), 'ep': None,
                'r0': {f: max(out * (at(p)[ac] - c[ac]) + half(p)[ac] for p in pins)}, 'r_in': {f: min(out * (at(p)[ac] - c[ac]) - half(p)[ac] for p in pins)},
                'tabs': [p for p in fp.pads if id(p) not in its]}
    return None


def qfn_outline_room(pcb, c, R0, half, step):
    """THE ROOM THE OUTLINE LEAVES IN FRONT OF EACH FACE of a row part centred on `c`: {face: the distance from the
    face's line (R0[face] out from the middle) straight out to the first edge of the board -- its outline, a cut-out, a
    milled contour (check_drc.board_edge_geometry, the edges the grade reads) -- the least over lines leaving every
    `step` along the face and `half[face]` either side of the middle}. A line leaving from off the board is not read;
    a face with none on the board, or no edge in front, is left out"""
    from check_drc import board_edge_geometry, _point_on_board
    rings, outer, cutouts = board_edge_geometry(pcb.board_info, rect_ring=True)
    segs = [(r_[k], r_[(k + 1) % len(r_)]) for r_ in rings for k in range(len(r_))]
    if not segs:
        return {}
    a = np.array([s_[0] for s_ in segs], float)
    e = np.array([s_[1] for s_ in segs], float) - a
    out = {}
    for f, (nx, ny) in _NRM.items():
        n_ = max(1, int(math.ceil(2 * half[f] / step)))
        best = None
        for k in range(n_ + 1):
            s_ = -half[f] + 2 * half[f] * k / n_
            px, py = c[0] + nx * R0[f] + (s_ if ny else 0.0), c[1] + ny * R0[f] + (s_ if nx else 0.0)
            if not _point_on_board(px, py, outer, cutouts):
                continue
            den = nx * e[:, 1] - ny * e[:, 0]
            ok_ = np.abs(den) > 1e-12
            with np.errstate(divide='ignore', invalid='ignore'):
                t = ((a[:, 0] - px) * e[:, 1] - (a[:, 1] - py) * e[:, 0]) / den
                u = ((a[:, 0] - px) * ny - (a[:, 1] - py) * nx) / den
            hit = ok_ & (t > 1e-9) & (u >= -1e-12) & (u <= 1 + 1e-12)
            if hit.any():
                t_ = float(t[hit].min())
                best = t_ if best is None else min(best, t_)
        if best is not None:
            out[f] = best
    return out


def fan_depth(n, pitch, rules):
    """THE FAN'S DEPTH: how far past its pads' outer ends a face of `n` pins at `pitch` needs room for every lane of
    it to take a via, by the run's rules -- the lanes spread at 45 degrees from the pin pitch to a pitch their vias
    allow, the vias in k staggered rows (each row every k-th lane; a row's vias k spread pitches apart with the
    lanes of the other rows passing between them), the k that needs the least depth. Returns (depth, k, the spread
    pitch, the first row's depth, the rows' step)"""
    w = max(rules['fan_track'], rules['track'])
    clr, via = rules['clearance'], rules['via_size']
    tt = w + clr                                            # a track's centre off another's
    vneed = via / 2 + clr + w / 2                           # ...off a via's centre
    vv = via_pitch(via, clr, rules)                         # a via's off a via's
    best = None
    for k in range(1, 5):
        if k == 1:
            sp = max(pitch, vv)
            dz = 0.0
        else:
            sp = max(pitch, vv / k, (2 * vneed + (k - 2) * tt) / k)
            dz = math.sqrt(max(0.0, vv * vv - sp * sp))
        spread = (n - 1) / 2 * max(0.0, sp - pitch)
        d1 = max(via / 2 + clr, spread + tt / 2)
        depth = d1 + (k - 1) * dz + via / 2 + clr
        if best is None or depth < best[0] - 1e-9:
            best = (depth, k, sp, d1, dz)
    return best


# (A STACKED TWIN: another part on the other outer copper side whose pads lie over this part's in projection -- an
# alternate footprint of the same part at the same place, a connector stacked under another. Its pins need their way
# out, and their fan's vias, in the very room in front of this part's faces: no pad of its is a destination of this
# part's lanes (lane_dest_pads), and QfnArray keeps the SHARED AREA -- its pads and their starts (twin_area) -- from
# every via of this part and every track of this part off its pads' layer, so the two leave on their own layers, each
# laid in turn, in either order, neither in the other's way. A part of fewer than TWIN_MIN_PADS surface pads is no
# twin (a decoupling cap under the part), nor one whose pads lie over fewer than TWIN_MIN_OVER of this part's, or
# fewer than a TWIN_SHARE of the smaller part's)
TWIN_MIN_PADS = 6
TWIN_MIN_OVER = 4
TWIN_SHARE = 0.25


def _surface_copper(fp):
    """a part's surface pads with copper -- no hole: a plated pin's copper stands on every layer, no one side's"""
    return [p for p in fp.pads if p.pad_type != 'np_thru_hole' and not p.drill and p.size_x > 0 and p.size_y > 0]


def _box(ps):
    return (min(p.global_x - p.size_x / 2 for p in ps), min(p.global_y - p.size_y / 2 for p in ps),
            max(p.global_x + p.size_x / 2 for p in ps), max(p.global_y + p.size_y / 2 for p in ps))


def stacked_twins(pcb, ref):
    """the parts STACKED on part `ref` from the other outer copper side (this module's note above), a sorted tuple of
    references; memoised on the board"""
    memo = pcb.__dict__.setdefault('_stacked_twins', {})
    if ref in memo:
        return memo[ref]
    cu = list(pcb.board_info.copper_layers)
    fp = pcb.footprints.get(ref)
    out = []
    mine = _surface_copper(fp) if fp is not None else []
    if mine and len(cu) > 1 and fp.layer in (cu[0], cu[-1]):
        a = _box(mine)
        for r_, o in sorted(pcb.footprints.items()):
            if r_ == ref or o.layer not in (cu[0], cu[-1]) or o.layer == fp.layer:
                continue
            theirs = _surface_copper(o)
            if len(theirs) < TWIN_MIN_PADS:
                continue
            b = _box(theirs)
            if b[0] >= a[2] or a[0] >= b[2] or b[1] >= a[3] or a[1] >= b[3]:
                continue
            over = sum(1 for p in mine if any(abs(p.global_x - q.global_x) < (p.size_x + q.size_x) / 2 - 1e-6
                                              and abs(p.global_y - q.global_y) < (p.size_y + q.size_y) / 2 - 1e-6 for q in theirs))
            if over >= max(TWIN_MIN_OVER, TWIN_SHARE * min(len(mine), len(theirs))):
                out.append(r_)
    memo[ref] = tuple(out)
    return memo[ref]


def _dest_pads(pcb, ref, net_id):
    """net `net_id`'s pads on another part than `ref` and its stacked twins"""
    if not net_id or net_id not in pcb.nets:
        return []
    tw = stacked_twins(pcb, ref)
    return [q for q in pcb.nets[net_id].pads if q.component_ref != ref and q.component_ref not in tw]


def lane_dest_pads(pcb, ref, net_id):
    """the pads a lane of part `ref` on net `net_id` may be headed for: its net's pads on another part -- a stacked
    twin's (stacked_twins) left out: the twin's pin of a net it shares is the same end of that net, where this part's
    pin stands, and the route after joins the two. None where the net's two pins are JOINED in the twins' body and the
    twin lanes it (twin_joins): its one lane out is the twin's"""
    if TWIN_JOINS and net_id and stacked_twins(pcb, ref):
        own = twin_joins(pcb, ref).get(net_id, ref)
        if own != ref:
            return []
    return _dest_pads(pcb, ref, net_id)


# (STACKED TWINS JOINED IN THE BODY: a net two stacked twins share -- one signal pin of each on a face of each, no diff
# pair's leg, no supply net of either -- is ONE terminal. Its two pins are joined inside the body, by one via where
# each pin's track, straight in from its pad on its own pads' layer (one 45-degree turn at most), meets the other's --
# at the crossing of the two pins' axes, or the nearest site both reach clear of every other join, pad and copper
# (plan_twin_joins) --, and the net leaves the two parts by one lane at most: the pin's whose face faces the net's
# destination (twin_lane_owner; none where the net has no pad off the two). The first lattice step of either part,
# the other not fanned yet, lays the joins; every lattice of either reads them off the board (twin_joins): the other
# part's lanes are no lanes of its, and the body -- inside both parts' rows (twin_body) -- is the joins' alone: no lane
# of either part runs through it, on any layer. 0 off: the two parts each lane every pin out, rivals)
TWIN_JOINS = 1


def _row_body(geo, ps):
    """the box inside a row part's rows: its rows' inner ends, each axis; an axis with no rows across it, the rows'
    pads' extent along it"""
    cx, cy = geo['c']
    ri = geo['r_in']
    hx = min([ri[f] for f in 'WE' if f in ri] or [max(abs(p.global_x - cx) + p.size_x / 2 for p in ps)])
    hy = min([ri[f] for f in 'NS' if f in ri] or [max(abs(p.global_y - cy) + p.size_y / 2 for p in ps)])
    return (cx - hx, cy - hy, cx + hx, cy + hy)


def twin_body(pcb, a, b):
    """THE TWINS' BODY: the box inside the rows of row parts `a` and `b` both (_row_body), or None"""
    ga, gb = _row_geometry(pcb, a), _row_geometry(pcb, b)
    if ga is None or gb is None:
        return None
    ba = _row_body(ga, [p for ps in ga['faces'].values() for p in ps])
    bb = _row_body(gb, [p for ps in gb['faces'].values() for p in ps])
    x0, y0, x1, y1 = max(ba[0], bb[0]), max(ba[1], bb[1]), min(ba[2], bb[2]), min(ba[3], bb[3])
    return (x0, y0, x1, y1) if x1 > x0 + 1e-6 and y1 > y0 + 1e-6 else None


def _row_supply(pcb, geo):
    """a row part's supply nets as QfnArray reads them: a pour's, the exposed pad's, a net of more than one of its pins"""
    zone_nets = {z.net_id for z in (pcb.zones or []) if z.net_id}
    ep = geo['ep']
    cnt = collections.Counter(p.net_id for ps in geo['faces'].values() for p in ps if p.net_id)
    return zone_nets | ({ep.net_id} if ep is not None and ep.net_id else set()) | {n for n, c_ in cnt.items() if c_ > 1}


def _pair_net_names(pcb):
    memo = pcb.__dict__.setdefault('_twin_pair_names', {})
    if 'names' not in memo:
        from pairs import on_board
        memo['names'] = frozenset(n for pr in on_board(pcb) for n in pr)
    return memo['names']


def twin_shared(pcb, a, b):
    """the nets row parts `a` and `b` share that a join serves: {net: (a's pin, its face, b's pin, its face)} -- one pin
    of each on a face of each, no supply net of either (_row_supply), no diff pair's leg"""
    ga, gb = _row_geometry(pcb, a), _row_geometry(pcb, b)
    if ga is None or gb is None:
        return {}
    sup = _row_supply(pcb, ga) | _row_supply(pcb, gb)
    pairs = _pair_net_names(pcb)

    def pins(g):
        out = collections.defaultdict(list)
        for f, ps in g['faces'].items():
            for p in ps:
                if p.net_id:
                    out[p.net_id].append((p, f))
        return out
    pa, pb = pins(ga), pins(gb)
    out = {}
    for n in sorted(set(pa) & set(pb)):
        if n in sup or len(pa[n]) != 1 or len(pb[n]) != 1 or n not in pcb.nets or pcb.nets[n].name in pairs:
            continue
        out[n] = (pa[n][0][0], pa[n][0][1], pb[n][0][0], pb[n][0][1])
    return out


def twin_lane_owner(pcb, a, b, net, fa, fb):
    """which of twins `a` and `b` lanes joined net `net` out (a's pin on face fa, b's on fb): the one whose face faces
    the net's destination -- its nearest pad off the two, seen from the body's middle -- the more; the first by
    reference where the two face it alike; None where the net has no pad off the two (the join is all of it)"""
    oth = _dest_pads(pcb, a, net)
    oth = [q for q in oth if q.component_ref != b and q.component_ref not in stacked_twins(pcb, b)]
    if not oth:
        return None
    c = _row_geometry(pcb, a)['c']
    q = min(oth, key=lambda q: (math.hypot(q.global_x - c[0], q.global_y - c[1]), q.component_ref, q.pad_number))
    dx, dy = q.global_x - c[0], q.global_y - c[1]
    L = math.hypot(dx, dy) or 1.0
    sa = (_NRM[fa][0] * dx + _NRM[fa][1] * dy) / L
    sb = (_NRM[fb][0] * dx + _NRM[fb][1] * dy) / L
    if abs(sa - sb) < 1e-9:
        return min(a, b)
    return a if sa > sb else b


def _pad_cu_layers(p, cu):
    """the copper layers pad p's copper stands on"""
    if p.pad_type == 'np_thru_hole':
        return set()
    if p.drill or any(l_ == '*.Cu' for l_ in p.layers):
        return set(cu)
    return {l_ for l_ in p.layers if l_ in cu}


def _on_pad(p, x, y):
    return abs(x - p.global_x) <= p.size_x / 2 + 1e-3 and abs(y - p.global_y) <= p.size_y / 2 + 1e-3


def twin_joins(pcb, ref):
    """THE JOINS ON THE BOARD between part `ref` and its stacked twins: {net: the part that lanes it out (twin_lane_owner),
    or None} -- each shared net (twin_shared) with a via of its in the twins' body (twin_body), a track of its on each
    pin's pad on that pin's layer; memoised on the board and its copper"""
    key = (ref, id(pcb.segments), len(pcb.segments), id(pcb.vias), len(pcb.vias))
    memo = pcb.__dict__.setdefault('_twin_joins', {})
    if key in memo:
        return memo[key]
    out = {}
    cu = list(pcb.board_info.copper_layers)
    for t in stacked_twins(pcb, ref):
        body = twin_body(pcb, ref, t)
        if body is None:
            continue
        sh = twin_shared(pcb, ref, t)
        if not sh:
            continue
        vias = collections.defaultdict(list)
        for v in pcb.vias:
            if v.net_id in sh and body[0] < v.x < body[2] and body[1] < v.y < body[3]:
                vias[v.net_id].append(v)
        if not vias:
            continue
        segs = collections.defaultdict(list)
        for s in pcb.segments:
            if s.net_id in vias:
                segs[s.net_id].append(s)
        for n, v_ in vias.items():
            pa, fa, pb, fb = sh[n]
            la, lb = _pad_cu_layers(pa, cu), _pad_cu_layers(pb, cu)
            on_a = any(s.layer in la and (_on_pad(pa, s.start_x, s.start_y) or _on_pad(pa, s.end_x, s.end_y)) for s in segs[n])
            on_b = any(s.layer in lb and (_on_pad(pb, s.start_x, s.start_y) or _on_pad(pb, s.end_x, s.end_y)) for s in segs[n])
            if on_a and on_b:
                out[n] = twin_lane_owner(pcb, ref, t, n, fa, fb)
    memo[key] = out
    return out


def twin_join_bodies(pcb, ref):
    """the bodies (twin_body) of part `ref` and each twin it has a join with on the board (twin_joins)"""
    j = twin_joins(pcb, ref)
    if not j:
        return []
    out = []
    for t in stacked_twins(pcb, ref):
        sh = twin_shared(pcb, ref, t)
        if any(n in sh for n in j):
            b = twin_body(pcb, ref, t)
            if b is not None:
                out.append(b)
    return out


def plan_twin_joins(pcb, ref, twin, rules):
    """THE JOINS of part `ref` and its stacked twin `twin` (this module's note above), planned on board `pcb` at the
    run's `rules` (track, clearance -- 'net_class' {net: clearance} above it --, via_size, via_drill, hole_to_hole):
    (tracks, vias) as dicts, each joined net's tracks on its two pins' pads' layers and its one via. A net's join is
    searched on a grid inside the twins' body (twin_body), a pitch's quarter a step, each axis anchored on the part's
    middle so the pins' axes are on it: from its pin of `ref` straight in on that pin's layer, by steps along the axes
    and the diagonals, to one via, then on the twin's pin's layer to the twin's pin -- the shortest such way (a turn
    costing a little more), clear of every pad, track and via of another net and of the joins laid before it, at the
    clearance their two nets keep. The nets in turn, the one whose two pins stand nearest first; again in the order
    that put the most aside first, the order that joins more kept. A net with no such way has no join"""
    import heapq as hq
    import shapely
    body = twin_body(pcb, ref, twin)
    sh = twin_shared(pcb, ref, twin)
    if body is None or not sh:
        return [], []
    cu = list(pcb.board_info.copper_layers)
    w = rules['track']
    clr0 = rules['clearance']
    cls = dict(rules.get('net_class') or {})
    vs, vd, h2h = rules['via_size'], rules['via_drill'], rules.get('hole_to_hole', 0.0)

    def c_of(n, m):
        return max(clr0, cls.get(n, 0.0) if n else 0.0, cls.get(m, 0.0) if m else 0.0)
    ga = _row_geometry(pcb, ref)
    lay = {}
    for n, (pa, fa, pb, fb) in sh.items():
        la_, lb_ = _pad_cu_layers(pa, cu), _pad_cu_layers(pb, cu)
        if len(la_) != 1 or len(lb_) != 1 or la_ == lb_:
            continue
        lay[n] = (next(iter(la_)), next(iter(lb_)))
    if not lay:
        return [], []
    LA, LB = next(iter(lay.values()))
    lay = {n: v for n, v in lay.items() if v == (LA, LB)}
    # ---- the grid: a pitch's quarter, no finer than half a track and its clearance, anchored on the part's middle
    x0, y0, x1, y1 = body
    st = max(min(ga['pitch']) / 4, (w + clr0) / 2)
    while ((x1 - x0) / st) * ((y1 - y0) / st) > 40000:
        st *= 1.5
    cx, cy = ga['c']
    i_lo, i_hi = int(math.floor((x0 - cx) / st)) + 1, int(math.ceil((x1 - cx) / st)) - 1
    j_lo, j_hi = int(math.floor((y0 - cy) / st)) + 1, int(math.ceil((y1 - cy) / st)) - 1
    if i_hi < i_lo or j_hi < j_lo:
        return [], []
    gx = cx + st * np.arange(i_lo, i_hi + 1)
    gy = cy + st * np.arange(j_lo, j_hi + 1)
    nx, ny = len(gx), len(gy)
    PX, PY = np.meshgrid(gx, gy, indexing='ij')
    pts = shapely.points(PX.ravel(), PY.ravel())
    # ---- the board's copper near the body: {layer: {net: the least distance of each point to its copper's edge}},
    # and every hole's
    m_ = 1.5
    dist = {L_: {} for L_ in cu}
    hole = np.full(nx * ny, 9e9)

    def add(L_, net, d_):
        cur = dist[L_].get(net)
        dist[L_][net] = d_ if cur is None else np.minimum(cur, d_)
    for f_ in pcb.footprints.values():
        for p in f_.pads:
            if p.global_x < x0 - m_ - pad_reach(p) or p.global_x > x1 + m_ + pad_reach(p) \
                    or p.global_y < y0 - m_ - pad_reach(p) or p.global_y > y1 + m_ + pad_reach(p):
                continue
            ls = _pad_cu_layers(p, cu)
            if ls:
                d_ = shapely.distance(_pad_shape(p), pts)
                for L_ in ls:
                    add(L_, p.net_id, d_ - max(0.0, pad_ask(p, L_) - clr0))
            if p.drill:
                hole = np.minimum(hole, shapely.distance(shapely.Point(p.hole_x if p.hole_x is not None else p.global_x,
                                                                       p.hole_y if p.hole_y is not None else p.global_y), pts)
                                  - p.drill / 2)
    for s_ in pcb.segments:
        if s_.layer not in dist or max(s_.start_x, s_.end_x) < x0 - m_ or min(s_.start_x, s_.end_x) > x1 + m_ \
                or max(s_.start_y, s_.end_y) < y0 - m_ or min(s_.start_y, s_.end_y) > y1 + m_:
            continue
        g_ = shapely.LineString([(s_.start_x, s_.start_y), (s_.end_x, s_.end_y)]) \
            if (s_.start_x, s_.start_y) != (s_.end_x, s_.end_y) else shapely.Point(s_.start_x, s_.start_y)
        add(s_.layer, s_.net_id, shapely.distance(g_, pts) - (s_.width or 0.0) / 2)
    for v in pcb.vias:
        if not (x0 - m_ < v.x < x1 + m_ and y0 - m_ < v.y < y1 + m_):
            continue
        d_ = shapely.distance(shapely.Point(v.x, v.y), pts)
        for L_ in cu:
            add(L_, v.net_id, d_ - v.size / 2)
        hole = np.minimum(hole, d_ - (v.drill or 0.0) / 2)
    eps = 1e-3

    def masks(n, dist_):
        """where a track of net n's centre may stand on each of LA, LB, and a via of its"""
        out = {}
        for L_ in (LA, LB):
            ok = np.ones(nx * ny, bool)
            for m2, d_ in dist_[L_].items():
                if m2 and m2 == n:
                    continue
                ok &= d_ >= w / 2 + c_of(n, m2) + eps
            out[L_] = ok
        okv = hole >= vd / 2 + h2h + eps
        for L_ in cu:
            for m2, d_ in dist_[L_].items():
                if m2 and m2 == n:
                    continue
                okv &= d_ >= vs / 2 + c_of(n, m2) + eps
        out['via'] = okv
        return out

    def start_of(p, f):
        """pin p's first point straight in from its pad (face f) on the grid, and the point on its axis there"""
        d = (-_NRM[f][0], -_NRM[f][1])
        if d[0]:
            ii = range(nx) if d[0] > 0 else range(nx - 1, -1, -1)
            j_ = int(np.argmin(np.abs(gy - p.global_y)))
            for i_ in ii:
                if (gx[i_] - p.global_x) * d[0] >= p.size_x / 2 + w / 2 - 1e-9:
                    return (i_, j_), (float(gx[i_]), p.global_y)
        else:
            i_ = int(np.argmin(np.abs(gx - p.global_x)))
            jj = range(ny) if d[1] > 0 else range(ny - 1, -1, -1)
            for j_ in jj:
                if (gy[j_] - p.global_y) * d[1] >= p.size_y / 2 + w / 2 - 1e-9:
                    return (i_, j_), (p.global_x, float(gy[j_]))
        return None, None
    DIRS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
    SQ2 = math.sqrt(2)
    turn_c = st / 2

    def search(n, mk):
        """net n's join: [(layer, [points])], the via point -- or None"""
        pa, fa, pb, fb = sh[n]
        sa, axa = start_of(pa, fa)
        sb, axb = start_of(pb, fb)
        if sa is None or sb is None:
            return None
        ka, kb = sa[0] * ny + sa[1], sb[0] * ny + sb[1]
        if not mk[LA][ka] or not mk[LB][kb]:
            return None
        tx, ty = sb

        def h(i_, j_):
            dx_, dy_ = abs(i_ - tx), abs(j_ - ty)
            return st * (max(dx_, dy_) + (SQ2 - 1) * min(dx_, dy_))
        # (a state: layer 0 (LA) or 1 (LB), the point, the way it came (8 none))
        dA = (-_NRM[fa][0], -_NRM[fa][1])
        d0 = DIRS.index(dA)
        best = {}
        heap = [(h(*sa), 0.0, 0, sa[0], sa[1], d0)]
        prev = {}
        best[(0, sa[0], sa[1], d0)] = 0.0
        goal = None
        while heap:
            f_, g_, L_, i_, j_, d_ = hq.heappop(heap)
            if best.get((L_, i_, j_, d_), 9e9) < g_ - 1e-12:
                continue
            if L_ == 1 and (i_, j_) == sb:
                goal = (L_, i_, j_, d_)
                break
            k_ = i_ * ny + j_
            if L_ == 0 and mk['via'][k_]:
                st_ = (1, i_, j_, 8)
                if g_ < best.get(st_, 9e9) - 1e-12:
                    best[st_] = g_
                    prev[st_] = (L_, i_, j_, d_)
                    hq.heappush(heap, (g_ + h(i_, j_), g_, 1, i_, j_, 8))
            ok_ = mk[LA if L_ == 0 else LB]
            for e_, (a_, b_) in enumerate(DIRS):
                i2, j2 = i_ + a_, j_ + b_
                if not (0 <= i2 < nx and 0 <= j2 < ny) or not ok_[i2 * ny + j2]:
                    continue
                if a_ and b_ and not (ok_[(i_ + a_) * ny + j_] or ok_[i_ * ny + j_ + b_]):
                    continue
                tc = 0.0 if d_ == 8 else min((e_ - d_) % 8, (d_ - e_) % 8) * turn_c
                if d_ != 8 and min((e_ - d_) % 8, (d_ - e_) % 8) > 2:
                    continue
                g2 = g_ + st * (SQ2 if a_ and b_ else 1.0) + tc
                st2 = (L_, i2, j2, e_)
                if g2 < best.get(st2, 9e9) - 1e-12:
                    best[st2] = g2
                    prev[st2] = (L_, i_, j_, d_)
                    hq.heappush(heap, (g2 + h(i2, j2), g2, L_, i2, j2, e_))
        if goal is None:
            return None
        seq = [goal]
        while seq[-1] in prev:
            seq.append(prev[seq[-1]])
        seq.reverse()
        a_pts = [(pa.global_x, pa.global_y), axa] + [(float(gx[q[1]]), float(gy[q[2]])) for q in seq if q[0] == 0]
        b_pts = [(float(gx[q[1]]), float(gy[q[2]])) for q in seq if q[0] == 1] + [axb, (pb.global_x, pb.global_y)]
        via = b_pts[0]

        def simp(ps):
            out = []
            for q in ps:
                if out and abs(q[0] - out[-1][0]) < 1e-9 and abs(q[1] - out[-1][1]) < 1e-9:
                    continue
                if len(out) >= 2:
                    (ax_, ay_), (bx_, by_) = out[-2], out[-1]
                    if abs((bx_ - ax_) * (q[1] - by_) - (by_ - ay_) * (q[0] - bx_)) < 1e-9 \
                            and (bx_ - ax_) * (q[0] - bx_) + (by_ - ay_) * (q[1] - by_) >= 0:
                        out[-1] = q
                        continue
                out.append(q)
            return out
        return [(LA, simp(a_pts)), (LB, simp(b_pts))], via

    def run(order):
        dist_ = {L_: dict(d_) for L_, d_ in dist.items()}
        joins = {}
        for n in order:
            got = search(n, masks(n, dist_))
            if got is None:
                continue
            legs, via = got
            joins[n] = got
            for L_, ps in legs:
                g_ = shapely.LineString(ps) if len(ps) > 1 else shapely.Point(ps[0])
                d_ = shapely.distance(g_, pts) - w / 2
                cur = dist_[L_].get(n)
                dist_[L_][n] = d_ if cur is None else np.minimum(cur, d_)
            d_ = shapely.distance(shapely.Point(via), pts) - vs / 2
            for L_ in cu:
                cur = dist_[L_].get(n)
                dist_[L_][n] = d_ if cur is None else np.minimum(cur, d_)
        return joins

    def gap(n):
        pa, fa, pb, fb = sh[n]
        return math.hypot(pa.global_x - pb.global_x, pa.global_y - pb.global_y)
    order = sorted(lay, key=lambda n: (gap(n), n))
    best_j = run(order)
    if len(best_j) < len(order):
        order2 = [n for n in order if n not in best_j] + [n for n in order if n in best_j]
        j2 = run(order2)
        if len(j2) > len(best_j):
            best_j = j2
    tracks, vias = [], []
    cu_pair = [cu[0], cu[-1]]
    for n in sorted(best_j):
        legs, via = best_j[n]
        for L_, ps in legs:
            for p0, p1 in zip(ps, ps[1:]):
                tracks.append({'start': p0, 'end': p1, 'width': w, 'layer': L_, 'net_id': n})
        vias.append({'x': via[0], 'y': via[1], 'size': rules.get('via_drawn', vs), 'drill': vd, 'layers': cu_pair, 'net_id': n})
    return tracks, vias


def _pad_shape(p):
    import shapely
    from shapely import affinity
    b = shapely.box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2)
    return affinity.rotate(b, p.rect_rotation, origin=(p.global_x, p.global_y)) if abs(p.rect_rotation or 0.0) > 1e-6 else b


def _start_shape(p, d, depth):
    """the band a pin's lane leaves its pad along: from the pad's outer end on way d, `depth` out, the pad's width
    across"""
    import shapely
    hx, hy = p.size_x / 2, p.size_y / 2
    x0, y0 = p.global_x + d[0] * hx, p.global_y + d[1] * hy
    x1, y1 = x0 + d[0] * depth, y0 + d[1] * depth
    if d[0]:
        return shapely.box(min(x0, x1), p.global_y - hy, max(x0, x1), p.global_y + hy)
    return shapely.box(p.global_x - hx, min(y0, y1), p.global_x + hx, max(y0, y1))


def twin_area(pcb, ref, rules):
    """THE SHARED AREA of part `ref` and its stacked twins (stacked_twins), a shapely geometry or None: each twin's
    surface pads, every net's, and each pin's START -- its lane's way out of its row, away from the twin's middle, to
    its face's fan depth (fan_depth, by the run's rules), and a supply pin's (a poured net's, the exposed pad's, a net of
    more than one of its pins: QfnArray's supply nets) inward as far too, where its stub, strap and via go in -- where
    lattice_array models the twin as a row part; else along the pad's longer axis, away from the twin's middle, a via's
    bar out"""
    tw = stacked_twins(pcb, ref)
    if not tw:
        return None
    import shapely
    w = max(rules['fan_track'], rules['track'])
    vneed = rules['via_size'] / 2 + rules['clearance'] + w / 2
    zone_nets = {z.net_id for z in (pcb.zones or []) if z.net_id}
    parts = []
    for r_ in tw:
        o = pcb.footprints[r_]
        ps = _surface_copper(o)
        g = qfn_geometry(o)
        face_of = {id(p): f for f, fps in (g['faces'].items() if g else ()) for p in fps}
        depth = {f: fan_depth(len(fps), g['pitch'][1] if f in 'WE' else g['pitch'][0], rules)[0]
                 for f, fps in (g['faces'].items() if g else ())}
        cx, cy = (g['c'] if g else ((_box(ps)[0] + _box(ps)[2]) / 2, (_box(ps)[1] + _box(ps)[3]) / 2))
        supply = set()
        if g:
            cnt = collections.Counter(p.net_id for fps in g['faces'].values() for p in fps if p.net_id)
            supply = zone_nets | ({g['ep'].net_id} if g['ep'] is not None and g['ep'].net_id else set()) | {n for n, c_ in cnt.items() if c_ > 1}
        for p in ps:
            parts.append(_pad_shape(p))
            f = face_of.get(id(p))
            if f is not None:
                parts.append(_start_shape(p, _NRM[f], depth[f]))
                if p.net_id and p.net_id in supply:
                    parts.append(_start_shape(p, (-_NRM[f][0], -_NRM[f][1]), depth[f]))
            elif g is None:
                if p.size_x >= p.size_y:
                    d = (1 if p.global_x >= cx else -1, 0)
                else:
                    d = (0, 1 if p.global_y >= cy else -1)
                parts.append(_start_shape(p, d, vneed))
    return shapely.union_all(parts)


# (A FACING PIN'S EXIT: a pin in a row of another row part close by (qfn_geometry), whose net has another pad and none
# of its own copper on the pad yet, is fanned after this part -- and where a pin beside it stands nearer than a track
# and a clearance either side, its way out is past its pad's outer end alone. Where that end faces this lattice, a
# lattice laid first filled the room in front with its vias and with tracks on the pin's layer, and the pin's lane,
# laid later, had no way. Each such pin keeps an EXIT (facing_exits): a band a track wide straight out of its pad,
# kept from every via of this lattice and from its tracks on the pin's layer, a clearance and a half track off -- room
# for one track of the step's width with a clearance either side --; deep enough for the pin's lane to drop a via past
# its row (a clearance and a via), or, in less room, to turn along it (a clearance and a track). THE ROOM IN FRONT, up
# to the nearest pad of another part across the band -- this part's own pins facing it across a gap --, is shared: the
# exit takes half of it less half a clearance, no more, and the rest is this lattice's. A pin whose half holds no turn
# keeps no exit: the room is left to the lattice laid now. The exits of two parts facing each other meet nowhere, each
# in its own half. FACING_EXITS 0: none kept)
FACING_EXITS = 1


def _row_geometry(pcb, r_):
    """qfn_geometry of part `r_`, memoised on the board"""
    memo = pcb.__dict__.setdefault('_row_geometry', {})
    if r_ not in memo:
        memo[r_] = qfn_geometry(pcb.footprints[r_])
    return memo[r_]


def facing_exits(pcb, ref, rules, box, skip=()):
    """THE FACING PINS' EXITS round part `ref`'s lattice (this module's note above), the lattice inside `box` (x0, y0,
    x1, y1): [(layer, the band -- a shapely box --, part, pad number, depth)], one each pin of another row part but those
    in `skip` (stacked twins: twin_area keeps their room) whose band meets the box"""
    import shapely
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    w = max(rules['fan_track'], rules['track'])
    clr, via = rules['clearance'], rules['via_size']
    turn, need = clr + w, clr + via
    cu = set(pcb.board_info.copper_layers)
    bx0, by0, bx1, by1 = box
    m_ = need + 2.0                                     # (a row part this near the box may face it)
    cand = []
    for r_, fp in pcb.footprints.items():
        if r_ == ref or r_ in skip or not fp.pads:
            continue
        if min(p.global_x for p in fp.pads) > bx1 + m_ or max(p.global_x for p in fp.pads) < bx0 - m_ \
                or min(p.global_y for p in fp.pads) > by1 + m_ or max(p.global_y for p in fp.pads) < by0 - m_:
            continue
        g = _row_geometry(pcb, r_)
        if g is not None:
            cand.append((r_, g))
    if not cand:
        return []
    # (the copper of each net round the box -- a pin with its net's copper on it is fanned already)
    near_ = lambda x, y: bx0 - m_ <= x <= bx1 + m_ and by0 - m_ <= y <= by1 + m_     # noqa: E731
    seg_by, via_by = collections.defaultdict(list), collections.defaultdict(list)
    for s in pcb.segments:
        if s.net_id and not (min(s.start_x, s.end_x) > bx1 + m_ or max(s.start_x, s.end_x) < bx0 - m_
                             or min(s.start_y, s.end_y) > by1 + m_ or max(s.start_y, s.end_y) < by0 - m_):
            seg_by[s.net_id].append(s)
    for v in pcb.vias:
        if v.net_id and near_(v.x, v.y):
            via_by[v.net_id].append(v)
    # (every other part's pad round the box, each by its copper's extent: what stands in front of a band)
    pads_ = [(p, p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2)
             for fp in pcb.footprints.values() for p in fp.pads if p.size_x > 0 and p.size_y > 0 and near_(p.global_x, p.global_y)]
    out = []
    for r_, g in cand:
        for f, ps in g['faces'].items():
            a, c = _NRM[f]
            # (a pin whose sides its row closes: a pin beside it nearer than a track and a clearance either side)
            ax_ = 'global_y' if a else 'global_x'
            sz_ = 'size_y' if a else 'size_x'
            row = sorted(ps, key=lambda q: getattr(q, ax_))
            gap = {}
            for q1, q2 in zip(row, row[1:]):
                d_ = abs(getattr(q2, ax_) - getattr(q1, ax_)) - (getattr(q1, sz_) + getattr(q2, sz_)) / 2
                gap[id(q1)] = min(gap.get(id(q1), 9e9), d_)
                gap[id(q2)] = min(gap.get(id(q2), 9e9), d_)
            for p in ps:
                if p.drill or not p.net_id or p.net_id not in pcb.nets or len(pcb.nets[p.net_id].pads) < 2 \
                        or gap.get(id(p), 9e9) >= w + 2 * clr - 1e-9:
                    continue
                lay = next((l_ for l_ in p.layers if l_ in cu), None)
                if lay is None:
                    continue
                if any(s.layer == lay and segment_to_pad_copper_distance(s.start_x, s.start_y, s.end_x, s.end_y, p) <= s.width / 2 + 1e-6
                       for s in seg_by.get(p.net_id, ())) \
                        or any(point_to_pad_distance(v.x, v.y, p) <= v.size / 2 + 1e-6 for v in via_by.get(p.net_id, ())):
                    continue
                # (the room in front: the nearest pad of another part across the band and a track and a clearance
                # either side, straight out of the pin's outer end)
                ex, ey = p.global_x + a * p.size_x / 2, p.global_y + c * p.size_y / 2
                lat = w / 2 + clr
                room = 9e9
                for q, qx0, qy0, qx1, qy1 in pads_:
                    if q.component_ref == r_:
                        continue
                    if a:
                        if qy1 <= p.global_y - lat or qy0 >= p.global_y + lat:
                            continue
                        t_ = (qx0 - ex) if a > 0 else (ex - qx1)
                    else:
                        if qx1 <= p.global_x - lat or qx0 >= p.global_x + lat:
                            continue
                        t_ = (qy0 - ey) if c > 0 else (ey - qy1)
                    if t_ > -1e-9:
                        room = min(room, t_)
                depth = min(need, (room - clr) / 2)
                if depth < turn - 1e-9:
                    continue
                x1_, y1_ = ex + a * depth, ey + c * depth
                band = shapely.box(min(ex, x1_), p.global_y - w / 2, max(ex, x1_), p.global_y + w / 2) if a else \
                    shapely.box(p.global_x - w / 2, min(ey, y1_), p.global_x + w / 2, max(ey, y1_))
                b0, b1, b2, b3 = band.bounds
                if b0 > bx1 or b2 < bx0 or b1 > by1 or b3 < by0:
                    continue
                out.append((lay, band, r_, p.pad_number, round(depth, 4)))
    return out


def exit_refusals(exits, tracks, vias, clr):
    """what of `tracks` and `vias` (the writer's dicts) stands in an exit of `exits` (facing_exits) -- a track on the
    exit's layer nearer its band than its half and the clearance `clr`, a via on any layer nearer than its half and
    it: [why], one an exit"""
    import shapely
    out = []
    for lay, band, r_, pn, _d in exits:
        if any(t.get('layer') == lay and band.distance(shapely.LineString([t['start'], t['end']])) < t['width'] / 2 + clr - 1e-6
               for t in tracks):
            out.append(f'a track on {lay} in the exit kept for {r_}.{pn}')
        elif any(band.distance(shapely.Point(v['x'], v['y'])) < v['size'] / 2 + clr - 1e-6 for v in vias):
            out.append(f'a via in the exit kept for {r_}.{pn}')
    return out


class QfnArray(Array):
    """A ROW PART'S LATTICE: the rectangle from its middle out to a BOUNDARY some way past its pads, a uniform lattice
    -- FINE, m points between two via sites, m an even split of the pin pitch near the run's grid (2 m points a pitch:
    a pin every 2 m points, as a ball array's ball) -- each axis by its own faces' pitch.
    THE BOUNDARY, each axis: past the pads' outer ends by the larger of what the faces' fans need (fan_depth) and the
    room the board leaves clear round the part (other parts' copper, the outline), the latter no more than twice the
    former. THE ROOM BEFORE THE FAN (rules 'fan_rung': the finest track and via the run may lay a lane at): a face
    whose fan at the run's sizes is deeper than the room the board leaves straight out of its lanes' pins -- another
    part's pad there on the pads' layer, a track's bar wide; a pad off the face's corner is in no lane's way -- stands
    at that room, no nearer than its fan at the finest sizes needs (`room_faces`: {face: (the run's fan depth, the
    boundary's)}); a lane whose via the nearer boundary leaves no room for has no way at the run's sizes, and its
    caller lays it again at a finer rung.
    A pin's BALL -- where its copper leaves the pad: a SIGNAL pin's, on its own axis just past its pad, its lane's
    start; the points straight on that only its own pad keeps a track off (its CORRIDOR) are open to its own lane
    alone (the caller keeps every other lane off them). A SUPPLY pin's -- a poured net's, the exposed pad's net's, a
    rail's (more than one pin of the part, no pour) -- where the part leaves a via beside it: inward, the first point
    on its axis past the pins' inner ends whose sites (the diagonals, m on) a via of its net fits on; else outward the
    same way; its stub from the pad to that point is the part's copper (read as a pad's). The stub, the ball and the via
    clear every other net's copper: its pads, the board's tracks and the copper a footprint draws (_read_copper), and
    the stubs of the pins chosen before it -- two corner pins' stubs inward meet. The exposed pad's ball is its
    middle; a pad the board already joins to its net by a via in it is served (no plan of the array's).
    HELD (`held`, with `lanes` some of the part's lanes): the part's other copper -- every other lane's, the supply
    copper -- already stands on the board, laid by an earlier lattice of the part: every pin but `lanes`' is a pad and
    nothing more (no stub, no service of the array's: served), the fan's pattern still read off every lane the part
    has, and the lattice inside `box` (x0, y0, x1, y1), that earlier lattice's: no lane laid past the boundary the part's
    other lanes leave by. Its tracks (`held_tracks`, the parser's Segments) are read here (Array.read_tracks), as
    lattice_ends.prepare reads the board's own."""
    kind = 'qfn'
    shares_sites = True
    grain = 4               # (the lattice's step: about a track and its clearance over this)
    both_ways = False       # (a pin's corridor: straight on out of its pad alone -- or every point only its pad shuts)
    together = frozenset()  # (RowArray's)
    # (A POURED PIN THE BARE LATTICE GIVES NO VIA PLACE gets no lane of its own out to the boundary: the cut-out
    # lattice_ends.prepare gives it is taken back by QfnLanes. A pin on the part's edge has its pad open to the route
    # after from outside the part, and a lane drawn out with no via ends dead in the room in front, among the parts
    # there. It is left to the route, unserved (lay_part's supply 'left'))
    cut_out_poured = False

    def __init__(self, pcb, ref, layers, rules, other_c, pairs=False, geo=None, lanes=None, dests=None, partners=None,
                 held=False, box=None, held_tracks=(), progress=None, rails=()):
        self.ref, self.layers = ref, layers
        fp = pcb.footprints[ref]
        # (rules 'net_class' {net: its class's clearance}: a pad of a net in a class above the lattice's clearance kept
        # off by that class -- _pad_more)
        self._net_class = dict(rules.get('net_class') or {})
        geo = geo or qfn_geometry(fp)
        if geo is None:
            raise ValueError(f'QfnArray: {ref} is not a row part: pins in rows on two faces or more')
        self.geo = geo
        # (a tab that holds the part is none of its pins (pin_rows). Its locating holes stay: the lattice reaches round them)
        self.pads = [p for p in fp.pads if not any(p is t_ for t_ in geo.get('tabs', ()))]
        faces, (cx, cy) = geo['faces'], geo['c']
        self.c = (cx, cy)
        d = (other_c[0] - cx, other_c[1] - cy)
        L = math.hypot(*d) or 1.0
        self.d = (d[0] / L, d[1] / L)
        # (the pads' copper layer: the first pad's that names one of the board's -- a part's first pad may be a paste
        # aperture with no copper, and the part may stand on the far side)
        self.pad_layer = next((l_ for p in self.pads for l_ in p.layers if l_ in layers), layers[0])
        self.ptx, self.pty = geo['pitch']
        self.pt = min(self.ptx, self.pty)
        self.hx, self.hy = self.ptx / 2, self.pty / 2
        self.h = self.pt / 2
        w = max(rules['fan_track'], rules['track'])
        clr, via = rules['clearance'], rules['via_size']
        # ---- m: an even split of the pitch whose step is nearest the run's grid (no finer than a quarter of a track
        # and its clearance -- finer reads nothing more of a lane's room)
        g_ = max(rules.get('grid', 0.025), (w + clr) / self.grain)
        self.m = m = max(2, int(round(self.pt / (2 * g_))))
        self.gaps = {0: None, 1: None}
        self.tight = False
        self.vias_now = set()
        sx, sy = self.ptx / (2 * m), self.pty / (2 * m)
        self.sx, self.sy = sx, sy
        # ---- WHERE THE POINTS COUNT FROM: the part's middle -- and, its pins read together (pins_together), the pins' own
        # lines nearest it: a via stands on every m-th point alone, half a pitch on, and two rows of pins half a pitch
        # apart put the middle a quarter pitch off both: every pin stood off the points, and none in step with a via place
        ox = oy = 0.0
        if self.pins_together:
            ox = pins_phase([p.global_x - cx for f_ in 'NS' for p in faces.get(f_, ())], m * sx)
            oy = pins_phase([p.global_y - cy for f_ in 'WE' for p in faces.get(f_, ())], m * sy)
        self.o = (cx + ox, cy + oy)
        # ---- which pins are served outward (a lane's) and which inward (a supply pin's)
        zone_nets = {z.net_id for z in (pcb.zones or []) if z.net_id}
        ep = geo['ep']
        cnt = collections.Counter(p.net_id for ps in faces.values() for p in ps if p.net_id)
        self.supply_nets = zone_nets | ({ep.net_id} if ep is not None and ep.net_id else set()) \
            | {n for n, c_ in cnt.items() if c_ > 1} | (set(rails) & set(cnt))
        self.pin_face = {p.pad_number: f for f, ps in faces.items() for p in ps}
        # (a lane is a signal pin's whose net has a pad on another part -- the lanes QfnLanes lays: a pin whose net
        # has no pad elsewhere -- a no-connect pin with a net of its own, or one whose only other pad is a stacked
        # twin's (lane_dest_pads) -- has no lane, and so no corridor: its pad keeps every lane off as every other
        # pad does)
        # (...and a pin whose lane DIVED at its pin -- rules 'dive_pins' {part: pins}, qfn_fanout.lattice_method._dives: its
        # destination under its own pins, its via laid at or in its pad before the lattice -- has none: its copper is on
        # the board, a pad and a via of its net the lanes keep off)
        # (...and a pin whose way out the board carries already -- rules 'finished_pins' {part: pins}, qfn_fanout.
        # lattice_method._finished: a bus step's or an earlier step's copper from its pad out past the part's rim or to a
        # via -- has none either, and asks no service: that copper is the board's, every lane kept off it)
        self.finished = finished = set((rules.get('finished_pins') or {}).get(ref, ()))
        dived = set((rules.get('dive_pins') or {}).get(ref, ())) | finished
        every = {p.pad_number for ps in faces.values() for p in ps if p.net_id and p.net_id not in self.supply_nets
                 and p.pad_number not in dived and lane_dest_pads(pcb, ref, p.net_id)}
        self.lane_pins = set(every if lanes is None else lanes) - dived
        self.held = bool(held)
        # (the pins the fan's pattern is read off: every lane's, a held lattice's too -- its lanes' vias stand where the
        # part's whole fan puts them)
        self.pattern_pins = every if self.held else self.lane_pins
        # ---- THE BOUNDARY, a side at a time: past the rows' outer ends by the fan's depth at least; out to the room the
        # board leaves clear in front of the side, as far as twice the fan's depth -- and, where `dests` are given (each
        # signal pin's destination), a lane's pitch more for every lane bound for that side from another: the room to
        # bring it round inside the lattice
        r0 = geo['r0']
        R0x = max([r0[f] for f in 'WE' if f in r0] or [max(abs(p.global_x - cx) + p.size_x / 2 for p in self.pads)])
        R0y = max([r0[f] for f in 'NS' if f in r0] or [max(abs(p.global_y - cy) + p.size_y / 2 for p in self.pads)])
        self.apart = apart = geo.get('apart') or geo['pitch']            # (the pins' own pitch, where the points are counted by a part of it)
        self.fans = {f: fan_depth(len(ps), apart[1 if f in 'WE' else 0], rules) for f, ps in faces.items()}
        # ---- A STACKED TWIN'S ROOM (twin_area): kept from every via of this part and every track off its pads' layer
        # (_keep_out); the pins whose pad or start stands in it -- their lanes leave it on the pads' layer
        # (lattice_qfn's pairs: their legs in their pins' order, a swap left to the route)
        self.twins = stacked_twins(pcb, ref)
        self.twin_area = twin_area(pcb, ref, rules) if self.twins else None
        self.twin_pins = frozenset()
        if self.twin_area is not None:
            self.twin_pins = frozenset(p.pad_number for f, ps in faces.items() for p in ps
                                       if self.twin_area.intersects(_start_shape(p, _NRM[f], self.fans[f][0]).union(_pad_shape(p))))
        Dx = max([self.fans[f][0] for f in 'WE' if f in self.fans] or [0.0])
        Dy = max([self.fans[f][0] for f in 'NS' if f in self.fans] or [0.0])
        D_ = {f: (self.fans[f][0] if f in self.fans else (Dx if f in 'WE' else Dy)) for f in 'NESW'}
        R0_ = {'W': R0x, 'E': R0x, 'N': R0y, 'S': R0y}
        bar = clr + w / 2
        mine = {id(p) for p in self.pads}
        clear_ = {f: 9e9 for f in 'NESW'}
        for f_ in pcb.footprints.values():
            for p in f_.pads:
                if id(p) in mine or p.pad_type == 'np_thru_hole':
                    continue
                for f in 'NESW':
                    a_, c_ = _NRM[f]
                    if a_:
                        d = a_ * (p.global_x - cx) - p.size_x / 2 - bar - R0x
                        lat_ = abs(p.global_y - cy) - p.size_y / 2 - bar - (R0y + Dy)
                    else:
                        d = c_ * (p.global_y - cy) - p.size_y / 2 - bar - R0y
                        lat_ = abs(p.global_x - cx) - p.size_x / 2 - bar - (R0x + Dx)
                    if lat_ < 0 and d > -bar:
                        # (a PARTNER's pad -- a part with a lattice of its own: the room between the two is shared,
                        # this boundary no further than half way)
                        clear_[f] = min(clear_[f], d / 2 if partners and p.component_ref in partners else d)
        bb = pcb.board_info.board_bounds
        if bb:
            edge = edge_rule(pcb, rules) + w / 2
            for f, v_ in (('W', cx - bb[0]), ('E', bb[2] - cx), ('N', cy - bb[1]), ('S', bb[3] - cy)):
                clear_[f] = min(clear_[f], v_ - edge - R0_[f])
            # (...and the OUTLINE ITSELF where it is no rectangle -- a notch, a tongue, a cut-out in front of a face: the
            # room in front of a face ends where a line straight out of it first meets an edge of the board)
            for f, room in qfn_outline_room(pcb, (cx, cy), R0_, {f: (R0y + Dy if f in 'WE' else R0x + Dx) for f in 'NESW'},
                                            min(sx, sy)).items():
                if room - edge < clear_[f] - 1e-6:
                    clear_[f] = room - edge
        clear_ = {f: max(v_, 0.0) for f, v_ in clear_.items()}
        self.clear = clear_
        self.t_clear = min(clear_.values())
        lane_w = rules['track'] + clr
        self.bring = {f: 0 for f in 'NESW'}
        for pn, q in (dests or {}).items():
            if pn not in self.lane_pins:
                continue
            dx, dy = (q[0] - cx) / (R0x + Dx), (q[1] - cy) / (R0y + Dy)
            tf = ('E' if dx > 0 else 'W') if abs(dx) >= abs(dy) else ('S' if dy > 0 else 'N')
            if tf != self.pin_face_of(faces)[pn]:
                self.bring[tf] += 1
        # (THE ROOM BEFORE THE FAN, rules 'fan_rung' -- the finest track and via the run may lay a lane at: a face
        # whose fan at the run's sizes needs more depth than the room the board leaves straight out of its lanes' pins
        # stands at that room, no nearer than its fan at the finest sizes needs. Every lane runs out to the boundary
        # and ends there: a boundary past the parts in front of the face puts the lanes' ends among them, side by
        # side, in the room the route after needs to take them on. The room is read in front of the face's LANES, a
        # track's bar wide -- a pad off the face's corner, beside the lanes' ways, is in no lane's way out -- and on
        # the pads' layer: a pad on another layer alone (a part on the board's other side) stands in no lane's way out
        # of the pads)
        self.room_faces = {}
        if rules.get('fan_rung'):
            rf_ = dict(rules, **rules['fan_rung'])
            ahead_ = {f: 9e9 for f in faces}
            for f, ps in faces.items():
                a_, c_ = _NRM[f]
                for p0 in ps:
                    if p0.pad_number not in self.lane_pins:
                        continue
                    for f_ in pcb.footprints.values():
                        for q in f_.pads:
                            if id(q) in mine or q.pad_type == 'np_thru_hole':
                                continue
                            if not (q.drill or self.pad_layer in q.layers
                                    or any(l_.startswith('*') and l_.endswith('.Cu') for l_ in q.layers)):
                                continue
                            if a_:
                                if abs(q.global_y - p0.global_y) >= q.size_y / 2 + bar:
                                    continue
                                d = a_ * (q.global_x - cx) - q.size_x / 2 - bar - R0x
                            else:
                                if abs(q.global_x - p0.global_x) >= q.size_x / 2 + bar:
                                    continue
                                d = c_ * (q.global_y - cy) - q.size_y / 2 - bar - R0y
                            if d > -bar:
                                ahead_[f] = min(ahead_[f], max(d, 0.0))
            for f, ps in faces.items():
                if ahead_[f] < D_[f] - 1e-9:
                    d_ = min(D_[f], max(ahead_[f], fan_depth(len(ps), apart[1 if f in 'WE' else 0], rf_)[0]))
                    if d_ < D_[f] - 1e-9:
                        self.room_faces[f] = (round(D_[f], 4), round(d_, 4))
                        D_[f] = d_
        # (rules 'extension': a floor on how far past the pads the boundary stands -- qfn_fanout's --extension, the
        # lanes' reach out of the part before the route beyond takes them)
        ext_ = float(rules.get('extension') or 0.0)
        g_ = {f: max(D_[f], ext_, min(clear_[f], 2 * D_[f] + self.bring[f] * lane_w)) for f in 'NESW'}
        self.bounds = {f: R0_[f] + g_[f] for f in 'NESW'}
        self.bound = (max(self.bounds['W'], self.bounds['E']), max(self.bounds['N'], self.bounds['S']))
        # (on the lattice: out to the fan's depth at least, so up; where the clear room sets it, down -- the border's
        # points clear of what stands past it)

        def snap(b_, D2, s_):
            k_ = (b_ - 1e-9) / (m * s_)
            return m * (int(math.floor(k_ + 1e-9)) if b_ > D2 + 1e-9 and math.floor(k_ + 1e-9) * m * s_ >= D2 - 1e-9
                        else int(math.ceil(k_)))
        off_ = {'W': ox, 'E': -ox, 'N': oy, 'S': -oy}
        N_ = {f: snap(self.bounds[f] + off_[f], R0_[f] + D_[f] + off_[f], sx if f in 'WE' else sy) for f in 'NESW'}
        # (...and, SEARCHED, never short of the places beside a pin (sites_of: half a pitch on, either way) -- the outermost pin's of a face, off the
        # end of its pad, and the last pin's along the rows: where the pins stand far apart, or not all one pitch, the fan's depth and
        # the last pad's end are nearer than that)
        for f in 'NESW' if self.searched else ():
            a_, c_ = _NRM[f]
            far_ = max([r0[f]] if f in r0 else [a_ * (p.global_x - cx) + c_ * (p.global_y - cy) for ps in faces.values() for p in ps])
            N_[f] = max(N_[f], m * int(math.ceil((far_ + off_[f]) / (m * (sx if f in 'WE' else sy)) + 1.0 - 1e-6)))
        if box is not None:
            # (HELD: inside the earlier lattice's box -- the boundary its lanes leave by -- each face on the last via
            # site's line that stands within it)
            lim = {'W': cx - box[0], 'E': box[2] - cx, 'N': cy - box[1], 'S': box[3] - cy}
            N_ = {f: m * int(math.floor((lim[f] + 1e-6) / (m * (sx if f in 'WE' else sy)))) for f in 'NESW'}
            self.bounds = {f: N_[f] * (sx if f in 'WE' else sy) for f in 'NESW'}
            self.bound = (max(self.bounds['W'], self.bounds['E']), max(self.bounds['N'], self.bounds['S']))
        self.X = [self.o[0] + k * sx for k in range(-N_['W'], N_['E'] + 1)]
        self.Y = [self.o[1] + k * sy for k in range(-N_['N'], N_['S'] + 1)]
        self.ni, self.nj = len(self.X), len(self.Y)
        self.x0, self.y0 = self.X[0], self.Y[0]
        self.Nc = (N_['W'], N_['N'])                # (the point they count from)
        # ---- THE FACING PINS' EXITS (facing_exits): kept from every via of this lattice and its tracks on their layer
        # (_keep_out)
        self.exits = facing_exits(pcb, ref, rules, (self.X[0], self.Y[0], self.X[-1], self.Y[-1]), skip={*self.twins, *self.together}) \
            if FACING_EXITS else []
        self._exit_pts = None
        # (THE BOARD'S OWN COPPER a supply pin's stub, its ball and its via must clear: its tracks, and the copper a
        # footprint draws -- _read_copper)
        self._read_copper(pcb, rules)
        # (A SUPPLY PIN LEFT WITH NO SITE ONCE THE BOARD IS READ AGAIN -- the stubs of its neighbours and the starts of the
        # lanes beside it in place -- chooses again past its ball, at most QFN_RECHOOSE times)
        skip = {}
        for _round in range(QFN_RECHOOSE + 1):
            # (FIRST READING: the board alone -- the pins' balls are chosen on it)
            self._balls = None
            progress and progress(0.15, 'reading the board round the part')
            self._read_board(pcb, layers, rules)
            self._balls, self.way, self._dir, stubs = self._choose_balls(pcb, rules, skip)
            # ---- each signal pin's CORRIDOR: the points past its pad, on the way out, that only its own pad keeps a track
            # off -- open to its own lane alone (the caller keeps every other lane off them)
            self.corridor = {}
            # (SEARCHED: and each other pin's whose net has a pad elsewhere: it leaves its pad by them too)
            goes = {p.net_id for f_ in pcb.footprints.values() for p in f_.pads if f_.reference != ref and p.net_id} if self.searched else ()
            for q_, ps_ in self._own_by.items():
                pn = ps_[0].pad_number
                if len(ps_) == 1 and (pn in self.lane_pins or (self.searched and pn in self._dir and ps_[0].net_id in goes)):
                    b_, (a_, c_) = self._balls[pn], self._dir[pn]
                    if self.both_ways or (q_[0] - b_[0]) * a_ + (q_[1] - b_[1]) * c_ > 0:
                        self.corridor.setdefault(pn, set()).add(q_)
            # (SECOND READING: with each supply pin's stub to its ball read as pads are, and the corridors open)
            progress and progress(0.35, 'reading the board again, the supply stubs and the corridors')
            self._read_board(pcb, layers, rules, extra=stubs, open_={q_ for qs in self.corridor.values() for q_ in qs})
            self._stubs = {s_.pad_number: s_ for s_ in stubs}
            # (...a step out of a corridor -- or into it, from the ball -- is a step of the pin's own lane: its own pad is no
            # block to it, every other pad still is)
            from check_drc import segment_to_pad_copper_distance
            pl = self.pad_layer
            cut_ = self.cut[pl]
            by_pin = {p.pad_number: p for p in self.pads}
            for pn, qs in self.corridor.items():
                own = by_pin[pn]
                ends = qs | {self._balls[pn]}
                for st in [st for st in cut_ if st[0] in ends or st[1] in ends]:
                    (xa, ya), (xb, yb) = self.xy(st[0]), self.xy(st[1])
                    if all(segment_to_pad_copper_distance(xa, ya, xb, yb, o) >= self._t_trk + self._more.get(id(o), 0.0)
                           for o in self._on.get(pl, ())
                           if o is not own and abs(o.global_x - xa) < 2 and abs(o.global_y - ya) < 2):
                        cut_.discard(st)
            progress and progress(0.55, 'holding the copper laid before')
            self.read_tracks(held_tracks, rules)
            self.vv = via_pitch(via, clr, rules)
            # ---- each signal pin's START: the segment from its ball straight out to the fan's first row; no other net's
            # via a via's bar off it
            vneed = via / 2 + clr + w / 2
            self.keep_seg, self._keep_pts, self._pre_keep = {}, {}, {}
            self._net_of = {p.pad_number: p.net_id for p in self.pads}
            for pn in sorted(self.lane_pins) if not self.searched else ():
                if pn not in self._balls or self.way.get(pn) != 'lane':
                    continue
                b = self._balls[pn]
                seg = self._start_seg(b, self._dir[pn], self.pin_face[pn])
                if seg is None:
                    continue
                q0, q1 = self.keep_seg[pn] = seg
                ext = math.hypot(q1[0] - q0[0], q1[1] - q0[1])
                sp_ = int(math.ceil((ext + vneed) / min(sx, sy))) + 2
                pts = set()
                for i_ in range(b[0] - sp_, b[0] + sp_ + 1):
                    for j_ in range(b[1] - sp_, b[1] + sp_ + 1):
                        q = (i_, j_)
                        if (q in self.site_ok or q in self.site_nets or q in self._pre_keep) and _seg_dist(self.xy(q), q0, q1) < vneed - 1e-9:
                            pts.add(q)
                self._keep_pts[pn] = pts
                for q in pts:
                    if q not in self._pre_keep:
                        self._pre_keep[q] = (q in self.site_ok, self.site_nets.get(q))
                    self._keep_site(q, self._net_of[pn])

            bad = [pn for pn, k_ in self.way.items() if k_ in ('in', 'out') and self._net_of.get(pn)
                   and not any(self._valid(s_, self._net_of[pn]) for s_ in self.sites_of(self._balls[pn])
                               + ([self._balls[pn]] if self.pins_together else []))]
            if not bad or _round == QFN_RECHOOSE:
                break
            for pn in bad:
                skip[pn] = self._walk_index(pn) + 1
            for a_ in ('_bnet', '_pinof', '_bdir', '_offs', '_stub_memo', '_sup_pat'):
                self.__dict__.pop(a_, None)
        self._pat = self._fan_pattern(rules)
        # (the pads the board already joins to their net: a via of their net in their copper -- HELD, every pad but the
        # lanes': the earlier lattice served them)
        # (...and a pin JOINED to its stacked twin's in the body (twin_joins) whose lane is the twin's: the join serves it)
        joined_ = {n for n, o_ in twin_joins(pcb, ref).items() if o_ != ref} if TWIN_JOINS and self.twins else set()
        self.served = frozenset(p.pad_number for p in self.pads if p.net_id and (
            p.pad_number in finished or (self.held and p.pad_number not in self.lane_pins)
            or (p.net_id in joined_ and p.pad_number not in self.lane_pins)
            or any(v.net_id == p.net_id and abs(v.x - p.global_x) <= p.size_x / 2 and abs(v.y - p.global_y) <= p.size_y / 2
                   for v in pcb.vias)))

    def _read_copper(self, pcb, rules):
        """THE BOARD'S OWN COPPER NEAR THE LATTICE, read for the supply pins' copper, chosen before lattice_ends.prepare
        reads that copper for the lanes: every track, and every stroke of copper a footprint draws -- net-0 copper,
        foreign to every net but those of its own footprint's pads it touches, where a pad needs it (check_drc.graphic_open_nets,
        the lift the router's map makes) --, each on its layer; the filled shapes a footprint
        draws (check_drc.FilledCopperGate); and the keep-out areas that keep tracks off the pads' layer. A part's own
        drawn copper round its pads -- a frame round its exposed pad -- is copper all the same, and its own rule area
        under its body as forbidding: a supply pin's stub laid inward across either was a short, or a keep-out
        violation, the step shipped"""
        from check_drc import FilledCopperGate, copper_width, graphic_open_nets
        x0, y0, x1, y1 = self.X[0] - 1.0, self.Y[0] - 1.0, self.X[-1] + 1.0, self.Y[-1] + 1.0
        cu = set(pcb.board_info.copper_layers or ())
        lift, segs = None, []
        for s in pcb.segments:
            if s.layer not in cu or max(s.start_x, s.end_x) < x0 or min(s.start_x, s.end_x) > x1 \
                    or max(s.start_y, s.end_y) < y0 or min(s.start_y, s.end_y) > y1:
                continue
            nets = frozenset()
            if getattr(s, 'graphic', False):
                if lift is None:
                    lift = graphic_open_nets(pcb)
                nets = frozenset(lift.get(id(s), ()))
            # (a, b, its copper's half width, its modelled half width -- what prepare reads a via site against --, its
            # net, the nets it is lifted for, its layer)
            segs.append(((s.start_x, s.start_y), (s.end_x, s.end_y), copper_width(s) / 2, (s.width or 0.0) / 2, s.net_id,
                         nets, s.layer))
        self._cu_segs = segs
        # (...by the 1 mm cells each one's box touches)
        idx = collections.defaultdict(list)
        for k_, (a, b, h, hm, _n, _l, _L) in enumerate(segs):
            r_ = max(h, hm)
            for i_ in range(int(math.floor(min(a[0], b[0]) - r_)), int(math.floor(max(a[0], b[0]) + r_)) + 1):
                for j_ in range(int(math.floor(min(a[1], b[1]) - r_)), int(math.floor(max(a[1], b[1]) + r_)) + 1):
                    idx[(i_, j_)].append(k_)
        self._cu_idx = idx
        gate = FilledCopperGate(pcb)
        self._cu_fill = gate if gate else None
        self._cu_clr, self._cu_w = rules['clearance'], rules['fan_track'] / 2
        self._cu_via = rules['via_size'] / 2
        # (...and the board's KEEP-OUT AREAS that keep tracks off the pads' layer -- a part's own rule area under its body
        # among them --, each with the clearance a track keeps from it, as Array._keep_out reads them for the lanes'
        # points: [(area, its box, clearance)])
        self._cu_ko = []
        if self.reads_keepouts:
            import shapely
            from mask_artwork import routing_keepouts
            cu_l = list(pcb.board_info.copper_layers or ())
            for ko in routing_keepouts(pcb):
                poly = ko.get('polygon') or []
                if len(poly) < 3 or ko.get('tracks_allowed', True):
                    continue
                kl = ko.get('layers') or set()
                on_ = not kl or self.pad_layer in kl or '*.Cu' in kl \
                    or (bool({'F&B.Cu', 'F&B'} & set(kl)) and self.pad_layer in (cu_l[:1] + cu_l[-1:]))
                if not on_:
                    continue
                area = shapely.Polygon(poly, [h_ for h_ in (ko.get('holes') or []) if len(h_) >= 3])
                c_ = rules['clearance'] if ko.get('clearance') is None else float(ko['clearance'])
                self._cu_ko.append((area, area.bounds, c_))

    def _cu_near(self, lo, hi, reach):
        """the board's copper (_read_copper) whose 1 mm cells meet the box lo-hi grown by `reach`"""
        seen = set()
        for i_ in range(int(math.floor(lo[0] - reach)), int(math.floor(hi[0] + reach)) + 1):
            for j_ in range(int(math.floor(lo[1] - reach)), int(math.floor(hi[1] + reach)) + 1):
                for k_ in self._cu_idx.get((i_, j_), ()):
                    if k_ not in seen:
                        seen.add(k_)
                        yield self._cu_segs[k_]

    def _track_clear(self, a, b, net, half=None):
        """a track of `net` from a to b on the pads' layer (`half` its half width; the supply copper's track's) clears the
        board's own copper there (_read_copper): no track of another net and no stroke foreign to it nearer than the
        clearance -- KiCad's pair of the two nets', where a net class asks more --, none across it, no filled shape
        foreign to it in its way, and no keep-out area that keeps tracks off the layer nearer than the area's
        clearance"""
        from lattice_ends import seg_gap
        half = self._cu_w if half is None else half
        pl = self.pad_layer
        c0 = max(self._cu_clr, self._net_class.get(net, 0.0))
        lo, hi = (min(a[0], b[0]), min(a[1], b[1])), (max(a[0], b[0]), max(a[1], b[1]))
        for p, q, h, _hm, n, lifted, L in self._cu_near(lo, hi, half + c0 + 0.5):
            if L != pl or (n and n == net) or (net and net in lifted):
                continue
            c = max(c0, self._net_class.get(n, 0.0)) if n else c0
            if seg_gap(a, b, p, q) < h + half + c - 1e-6:
                return False
        if self._cu_fill is not None and self._cu_fill.segment_hit(a[0], a[1], b[0], b[1], 2 * half, pl, net, c0) is not None:
            return False
        if self._cu_ko:
            import shapely
            line = None
            for area, (x0, y0, x1, y1), c_ in self._cu_ko:
                r_ = half + c_
                if hi[0] < x0 - r_ or lo[0] > x1 + r_ or hi[1] < y0 - r_ or lo[1] > y1 + r_:
                    continue
                line = line or (shapely.LineString([a, b]) if (abs(a[0] - b[0]) + abs(a[1] - b[1])) > 1e-12 else shapely.Point(a))
                if area.distance(line) < r_ - 1e-6:
                    return False
        return True

    def _via_clear(self, s, net):
        """a via of `net` on site s clears the board's own copper as lattice_ends.prepare reads it there -- no track and no
        drawn stroke, on any copper layer, nearer than the via's half and the clearance -- and stands in no filled
        shape foreign to its net"""
        from lattice_ends import seg_dist
        q = self.xy(s)
        need = self._cu_via + self._cu_clr
        for p, p2, _h, hm, _n, _lifted, _L in self._cu_near(q, q, need + 0.5):
            if seg_dist(q, p, p2) - hm < need - 1e-6:
                return False
        return self._cu_fill is None or self._cu_fill.via_hit(q[0], q[1], 2 * self._cu_via, net, self._cu_clr) is None

    def _pair_clr(self, n1, n2):
        """the clearance two nets' copper keeps: the lattice's, or the larger net class of the two (KiCad's pair)"""
        return max(self._cu_clr, self._net_class.get(n1, 0.0) if n1 else 0.0, self._net_class.get(n2, 0.0) if n2 else 0.0)

    def _stub_clear_of(self, a, b, net, sup):
        """a supply pin's stub of `net` from its pad's middle a to its ball b clears the board's own copper (_track_clear)
        and every stub of another net in `sup` [(a, b, net)] -- two tracks of the supply copper's width, a clearance apart"""
        from lattice_ends import seg_gap
        return self._track_clear(a, b, net) and all(seg_gap(a, b, s0, s1) >= 2 * self._cu_w + self._pair_clr(net, n_) - 1e-6
                                                    for s0, s1, n_ in sup if n_ != net)

    def _site_clear_of(self, s, net, sup):
        """a via of `net` on site s clears the board's own copper (_via_clear) and every stub of another net in `sup`"""
        q = self.xy(s)
        return self._via_clear(s, net) and all(_seg_dist(q, s0, s1) >= self._cu_via + self._cu_w + self._pair_clr(net, n_) - 1e-9
                                               for s0, s1, n_ in sup if n_ != net)

    # ---- the lattice's points
    def _pads_near(self, pcb, bx):
        """the pads whose centre stands in the box (Array._pads_near), and after them each whose COPPER reaches the box
        though its centre stands outside it -- a long pad, a plug's or a card edge's finger"""
        near = Array._pads_near(self, pcb, bx)
        seen = {id(p) for p in near}
        return near + [p for f in pcb.footprints.values() for p in f.pads if id(p) not in seen
                       and bx[0] - pad_reach(p) <= p.global_x <= bx[2] + pad_reach(p)
                       and bx[1] - pad_reach(p) <= p.global_y <= bx[3] + pad_reach(p)]

    def _keep_out(self, pcb, rules):
        """Array's, and A STACKED TWIN'S ROOM (twin_area)"""
        Array._keep_out(self, pcb, rules)
        if rules.get('own_pad'):
            # (THE OWN NET'S SMD PADS: no via nearer one than same_net_pad_clearance. A site nearer a pad than the
            # clearance is its net's alone -- site_nets --: a value above the clearance is held to the clearance here)
            from check_drc import point_to_pad_distance
            from net_queries import KICAD_DRC_EPSILON_MM
            r_, ko = rules.get('via_drawn', rules['via_size']) / 2 + rules['own_pad'] - KICAD_DRC_EPSILON_MM, set()
            for p in (p for f in pcb.footprints.values() for p in f.pads if p.net_id and not p.drill):
                reach = math.hypot(p.size_x, p.size_y) / 2 + r_
                (i0, j0), (i1, j1) = (self.at((p.global_x + s * reach, p.global_y + s * reach)) for s in (-1, 1))
                ko.update(q for i in range(max(i0, 0), min(i1 + 1, self.ni)) for j in range(max(j0, 0), min(j1 + 1, self.nj))
                          if self.site_nets.get(q := (i, j)) == p.net_id and point_to_pad_distance(*self.xy(q), p) < r_)
            for q in ko:
                del self.site_nets[q]
            self.ko_sites = frozenset(self.ko_sites | ko)
        if getattr(self, 'twin_area', None) is not None:
            # (A STACKED TWIN'S ROOM: no via of this part nearer it than the via's half and the clearance -- its own net's
            # neither, a via in the twin's pad being one in a pad of a part this lattice does not lay --, and no track
            # of this part's on another layer than its pads' nearer it than the track's half and the clearance)
            import shapely
            r_t = max(rules['fan_track'], rules['track']) / 2 + rules['clearance'] - 1e-6
            r_v = rules['via_size'] / 2 + rules['clearance'] - 1e-6
            X, Y = np.asarray(self.X, float), np.asarray(self.Y, float)
            gi, gj = np.meshgrid(np.arange(len(X)), np.arange(len(Y)), indexing='ij')
            gi, gj = gi.ravel(), gj.ravel()
            d_ = shapely.distance(self.twin_area, shapely.points(X[gi], Y[gj]))
            hit = {(int(i_), int(j_)) for i_, j_ in zip(gi[d_ < r_t], gj[d_ < r_t])}
            for l_ in self.free:
                if l_ != self.pad_layer:
                    self.free[l_].difference_update(hit)
            ko = {(int(i_), int(j_)) for i_, j_ in zip(gi[d_ < r_v], gj[d_ < r_v])}
            self.site_ok -= ko
            for q in ko:
                self.site_nets.pop(q, None)
            self.ko_sites = frozenset(self.ko_sites | ko)
        if getattr(self, 'exits', None):
            # (THE FACING PINS' EXITS: no track of this lattice on a pin's layer nearer its band than the track's half and
            # the clearance, no via nearer any band than the via's half and the clearance -- the points read once)
            if self._exit_pts is None:
                import shapely
                r_t = max(rules['fan_track'], rules['track']) / 2 + rules['clearance'] - 1e-6
                r_v = rules['via_size'] / 2 + rules['clearance'] - 1e-6
                X, Y = np.asarray(self.X, float), np.asarray(self.Y, float)
                by_l, ko = {}, set()
                for l_ in sorted({e_[0] for e_ in self.exits}):
                    area = shapely.union_all([e_[1] for e_ in self.exits if e_[0] == l_])
                    x0_, y0_, x1_, y1_ = area.bounds
                    rc = max(r_t, r_v)
                    ii = np.nonzero((X >= x0_ - rc) & (X <= x1_ + rc))[0]
                    jj = np.nonzero((Y >= y0_ - rc) & (Y <= y1_ + rc))[0]
                    if not len(ii) or not len(jj):
                        continue
                    gi, gj = np.meshgrid(ii, jj, indexing='ij')
                    gi, gj = gi.ravel(), gj.ravel()
                    d_ = shapely.distance(area, shapely.points(X[gi], Y[gj]))
                    by_l[l_] = {(int(i_), int(j_)) for i_, j_ in zip(gi[d_ < r_t], gj[d_ < r_t])}
                    ko |= {(int(i_), int(j_)) for i_, j_ in zip(gi[d_ < r_v], gj[d_ < r_v])}
                self._exit_pts = (by_l, frozenset(ko))
            by_l, ko = self._exit_pts
            for l_, hit in by_l.items():
                if l_ in self.free:
                    self.free[l_].difference_update(hit)
            self.site_ok -= ko
            for q in ko:
                self.site_nets.pop(q, None)
            self.ko_sites = frozenset(self.ko_sites | ko)

    def xy(self, n):
        return (self.o[0] + (n[0] - self.Nc[0]) * self.sx, self.o[1] + (n[1] - self.Nc[1]) * self.sy)

    def at(self, q):
        """the lattice point nearest (x, y)"""
        return (int(round((q[0] - self.o[0]) / self.sx)) + self.Nc[0], int(round((q[1] - self.o[1]) / self.sy)) + self.Nc[1])

    def ball_points(self):
        if self._balls is None:
            return {p.pad_number: self.at((p.global_x, p.global_y)) for p in self.pads}
        return dict(self._balls)

    def ball_set(self):
        return set(self.ball.values())

    def own_points(self, own_by):
        """the points only the part's own copper of ONE net keeps a track off, each to the nearest ball of that net within
        a pitch: a strap between two pins of one net side by side passes them (a ball array's own, and more)"""
        self._own_by = own_by
        own = {}
        if self._balls is None:
            return own
        for q_, ps_ in own_by.items():
            nets = {p.net_id for p in ps_}
            if len(nets) != 1:
                continue
            bs = [self._balls[p.pad_number] for p in ps_ if p.pad_number in self._balls]
            if not bs:
                continue
            b_ = min(bs, key=lambda b: (abs(q_[0] - b[0]) + abs(q_[1] - b[1]), b))
            if q_ != b_ and abs(q_[0] - b_[0]) <= 2 * self.m and abs(q_[1] - b_[1]) <= 2 * self.m:
                own[q_] = b_
        return own

    def _axis(self, p):
        """pin p's face, its outward step (a, c), and its point on its own axis at the pad's middle"""
        f = self.pin_face[p.pad_number]
        return f, _NRM[f], self.at((p.global_x, p.global_y))

    def _valid(self, s, net):
        return 0 <= s[0] < self.ni and 0 <= s[1] < self.nj and (s in self.site_ok or self.site_nets.get(s) == net) and s not in self.ko_sites

    def _walk_index(self, pn):
        """how many points along its axis pin pn's ball stands from the pad's middle"""
        p = next(p_ for p_ in self.pads if p_.pad_number == pn)
        b0, b = self.at((p.global_x, p.global_y)), self._balls[pn]
        return abs(b[0] - b0[0]) + abs(b[1] - b0[1])

    def _choose_balls(self, pcb, rules, skip=None):
        """each pin's ball, its way ('lane', 'in', 'out', 'none', 'pad'), the way its via goes (a step), and the stubs:
        copper of a supply pin's net from its pad to its ball, read as pads are"""
        import copy
        m = self.m
        w = rules['fan_track']
        bar = rules['clearance'] + w / 2
        balls, way, dirs, stubs = {}, {}, {}, []
        for p in self.pads:
            balls[p.pad_number] = self.at((p.global_x, p.global_y))
        for p in self.geo['inside']:
            way[p.pad_number] = 'pad'
        vneed = rules['via_size'] / 2 + rules['clearance'] + max(w, rules['track']) / 2
        segs = []           # (the signal pins' starts, kept clear of every other net's via: see keep_seg)
        sup = []            # (the supply pins' stubs chosen so far, pad to ball: (a, b, net))
        order_ = [(f, p) for f, ps in self.geo['faces'].items() for p in ps]
        order_.sort(key=lambda fp_: not (fp_[1].pad_number in self.lane_pins or not fp_[1].net_id or fp_[1].net_id not in self.supply_nets))
        placed, two = [], via_pitch(rules['via_size'], rules['clearance'], rules)       # [(net, the via places)] of the supply pins chosen

        def room(st_, net):
            """a via of `net` on st_ leaves each supply pin chosen before a place of its own two vias' pitch off -- or, of
            the same net, is on a place of its: one via serves both"""
            q_ = self.xy(st_)
            return not self.pins_together or all(any((n_ == net and s_ == st_) or math.dist(q_, self.xy(s_)) >= two - 1e-6 for s_ in ss_) for n_, ss_ in placed)
        for f, ps in [(f_, [p_]) for f_, p_ in order_]:
            for p in ps:
                _f, (a, c), b0 = self._axis(p)
                if self.held and p.pad_number not in self.lane_pins:
                    # (HELD: its copper is the board's already -- a pad, its ball its middle)
                    way[p.pad_number], dirs[p.pad_number] = 'held', (a, c)
                    continue

                def walk(sign, b0=b0, a=a, c=c):
                    k = 1
                    while True:
                        q = (b0[0] + sign * a * k, b0[1] + sign * c * k)
                        if not (0 <= q[0] < self.ni and 0 <= q[1] < self.nj):
                            return
                        yield q
                        k += 1
                if self.searched or p.pad_number in self.lane_pins or not p.net_id or p.net_id not in self.supply_nets:
                    # (a signal pin's: the last point of its axis inside its pad, outward -- its lane's start; SEARCHED: every
                    # pin's, a supply pin's way out of its pad found as a lane's is)
                    last = b0
                    for q in walk(1):
                        if self._pad_gap(p, q) > 1e-9:
                            break
                        last = q
                    balls[p.pad_number], way[p.pad_number], dirs[p.pad_number] = last, 'lane', (a, c)
                    if p.pad_number in self.lane_pins and not self.searched:
                        seg = self._start_seg(last, (a, c), f)
                        if seg is not None:
                            segs.append((seg, p.net_id))
                    continue
                net = p.net_id
                got = None
                pc = (p.global_x, p.global_y)
                for sign, kind in ((-1, 'in'), (1, 'out')):
                    # (the first point of its axis past its pad that way, clear of every other net's copper, with a via
                    # site of its net beside it on the diagonal that way (pins_together: any place the ball is offered,
                    # the two beside its pad's end too). Its stub -- the track from the pad to it --
                    # clears every other net's copper too: the board's own (_track_clear: its tracks, a part's drawn
                    # copper) and the stubs chosen before it -- two pins' stubs inward at a corner of the part meet
                    # there. A stub that does not clear goes no further that way: further on it is only longer. And its via
                    # leaves the pins chosen before their places (room): two pins side by side whose one place each stood
                    # nearer the other's than two holes may were both given it, and one was cut off)
                    for q in walk(sign):
                        if self._pad_gap(p, q) <= 1e-9 or abs(q[0] - b0[0]) + abs(q[1] - b0[1]) < (skip or {}).get(p.pad_number, 0):
                            continue
                        if any(self._pad_gap(o, q) < bar + self._more.get(id(o), 0.0) for o in self._near_pads(q)
                               if o.net_id != net):
                            break
                        if not self._stub_clear_of(pc, self.xy(q), net, sup):
                            break
                        on_ = [st_ for st_ in [(q[0] + m * x_, q[1] + m * y_) for x_, y_ in _DIAG
                                              if self.pins_together or sign * (x_ * a + y_ * c) > 0]
                               + ([q] if self.pins_together else [])
                               if self._valid(st_, net) and all(_seg_dist(self.xy(st_), *sg_) >= vneed - 1e-9 for sg_, n_ in segs if n_ != net)
                               and self._site_clear_of(st_, net, sup) and room(st_, net)]
                        if on_:
                            got = (q, kind, (sign * a, sign * c))
                            placed.append((net, on_))
                            break
                    if got is not None:
                        break
                if got is None:
                    got = (b0, 'none', (a, c))
                balls[p.pad_number], way[p.pad_number], dirs[p.pad_number] = got
                if got[1] == 'none':
                    continue
                # (its stub: from the pad's edge that way to the ball, a rectangle of the track's width)
                q = self.xy(got[0])
                sup.append((pc, q, net))
                sg = -1 if got[1] == 'in' else 1
                st = copy.copy(p)
                st.polygons = None
                st.shape = 'rect'
                st.rect_rotation = 0.0
                if a:
                    e_ = p.global_x + sg * a * p.size_x / 2
                    st.global_x, st.global_y = (e_ + q[0]) / 2, p.global_y
                    st.size_x, st.size_y = abs(q[0] - e_) + w, w
                else:
                    e_ = p.global_y + sg * c * p.size_y / 2
                    st.global_x, st.global_y = p.global_x, (e_ + q[1]) / 2
                    st.size_x, st.size_y = w, abs(q[1] - e_) + w
                stubs.append(st)
        return balls, way, dirs, stubs

    @staticmethod
    def pin_face_of(faces):
        return {p.pad_number: f for f, ps in faces.items() for p in ps}

    def _keep_site(self, q, net):
        """site q read as standing beside copper of `net` (a pin's start): a via there of that net alone"""
        if q in self.site_ok:
            self.site_ok.discard(q)
            if net:
                self.site_nets[q] = net
        elif self.site_nets.get(q) != net:
            self.site_nets.pop(q, None)

    def release_starts(self, pins):
        """the starts of `pins` kept clear no more (a face planned otherwise): every via site their starts took back as
        the board left it, but where another pin's start keeps it still. Returns the pins released"""
        pins = [pn for pn in pins if pn in self._keep_pts]
        if not pins:
            return []
        rel = set(pins)
        aff = set().union(*(self._keep_pts[pn] for pn in pins))
        for q in aff:
            ok, net = self._pre_keep[q]
            self.site_ok.discard(q)
            self.site_nets.pop(q, None)
            if ok:
                self.site_ok.add(q)
            elif net is not None:
                self.site_nets[q] = net
        for pn, pts in self._keep_pts.items():
            if pn in rel:
                continue
            for q in pts & aff:
                self._keep_site(q, self._net_of[pn])
        for pn in pins:
            del self._keep_pts[pn]
            self.keep_seg.pop(pn, None)
        return pins

    def _start_seg(self, b, d, f):
        """a signal pin's START, kept clear (QFN_KEEP): from its ball straight out to the depth its face's fan puts the
        first row of vias; None where that is nothing"""
        if QFN_KEEP <= 0:
            return None
        q0 = self.xy(b)
        ext = self.geo['r0'][f] + QFN_KEEP * self.fans[f][3] - abs((q0[0] - self.c[0]) * d[0] + (q0[1] - self.c[1]) * d[1])
        if ext <= 0:
            return None
        return (q0, (q0[0] + d[0] * ext, q0[1] + d[1] * ext))

    def _near_pads(self, q, reach=1.5):
        """the pads near point q that a supply pin's stub must clear -- pins_together: the pads' layer's alone (a pad on
        another layer keeps a via off, _valid, and no track of this one)"""
        xq, yq = self.xy(q)
        return [p for l_, ps in self._on.items() if l_ == self.pad_layer or not self.pins_together for p in ps if abs(p.global_x - xq) < reach + p.size_x and abs(p.global_y - yq) < reach + p.size_y]

    def _pad_more(self, p, clr):
        """Array's (the pad's own clearance above `clr`), and the class of the pad's net above it (rules 'net_class'):
        KiCad grades a lane at `clr` against the pad at the larger of the two nets' clearances -- the lattice's copper
        clears a pad of a wider class from the first, as it clears the pad's own clearance"""
        c = self._net_class.get(p.net_id, 0.0) if p.net_id else 0.0
        return max(pad_more(p, clr), c - clr)

    def _pad_gap(self, p, q):
        from check_drc import point_to_pad_distance
        x, y = self.xy(q)
        return point_to_pad_distance(x, y, p)

    def _fan_pattern(self, rules):
        """THE PATTERN a person lays (lattice_ends' PAT), on the via sites: each face's signal pins spread at the fan's
        pitch (fan_depth, of the face's signal pins) about their middle, pin i's via in row i % k of k staggered rows
        past the pads' ends -- each via on the via site nearest its place across the face, the rows' depths the least
        on the via sites that keep every two neighbours' vias a via and a clearance apart. {ball: site}"""
        out = {}
        m = self.m
        gv = (m * self.sx, m * self.sy)
        for f, ps in self.geo['faces'].items():
            ls = [p for p in ps if p.pad_number in self.pattern_pins and p.pad_number in self._balls]
            n = len(ls)
            if n == 0:
                continue
            a, c = _NRM[f]
            ax = 1 if a == 0 else 0                 # (the axis across the face: x on N/S, y on E/W)
            g_lat, g_dep = (gv[0], gv[1]) if ax == 1 else (gv[1], gv[0])
            pitch = self.apart[0] if ax == 1 else self.apart[1]
            _depth, k, sp, d1, dz = fan_depth(n, pitch, rules)
            ctr = self.c[0] if ax == 1 else self.c[1]
            mid = sum((p.global_x if ax == 1 else p.global_y) for p in ls) / n
            lat = [round((mid + (i_ - (n - 1) / 2) * sp - ctr) / g_lat) for i_ in range(n)]
            if k == 1 and self.geo.get('apart') and sp <= pitch + 1e-9:
                # (a row of small parts, as far apart as their vias ask or farther, and not all one step: each via straight past its own pad)
                lat = [round(((p.global_x if ax == 1 else p.global_y) - ctr) / g_lat) for p in ls]
            d0 = int(math.ceil((self.geo['r0'][f] + d1) / g_dep - 1e-9))
            step = max(1, int(math.ceil(dz / g_dep - 1e-9))) if k > 1 else 0
            for _t in range(8):
                dep = [d0 + (i_ % k) * step for i_ in range(n)] if k > 1 else [d0] * n
                ok = all(math.hypot((lat[i_ + 1] - lat[i_]) * g_lat, (dep[i_ + 1] - dep[i_]) * g_dep) >= self.vv - 1e-9
                         for i_ in range(n - 1)) and all(abs(lat[i_ + k] - lat[i_]) * g_lat >= self.vv - 1e-9 for i_ in range(n - k))
                if ok or k == 1:
                    break
                step += 1
            for i_, p in enumerate(ls):
                if p.pad_number not in self.lane_pins:
                    continue                # (HELD: a lane the board carries already -- its place in the fan alone)
                u, v = lat[i_] * g_lat, dep[i_] * g_dep
                q = (self.c[0] + u, self.c[1] + c * v) if ax == 1 else (self.c[0] + a * v, self.c[1] + u)
                s_ = self.at(q)
                if self._valid(s_, p.net_id):
                    out[self._balls[p.pad_number]] = s_
        return out

    # ---- the geometry lattice_ends asks of an array
    def sites_of(self, b, edgevia=True):
        """the points a via of ball b may stand on beside it: the four diagonals, m on -- the way its via goes first
        (a supply pin's: inward, or outward)"""
        m = self.m
        dv = self._dir_of(b)
        out = sorted(((b[0] + m * a_, b[1] + m * c_) for a_, c_ in _DIAG),
                     key=lambda s_: -((s_[0] - b[0]) * dv[0] + (s_[1] - b[1]) * dv[1]))
        net = self._ball_net().get(b)
        # (A SUPPLY PIN BESIDE ANOTHER OF ITS NET AT A CORNER -- the two balls a diagonal apart, no strap along a row or
        # a column between them: the other's sites too, after its own -- one via there serves both)
        if net and self.way.get(self._pin_of().get(b)) in ('in', 'out'):
            for b2, n2 in sorted(self._ball_net().items()):
                if n2 == net and b2 != b and 0 < max(abs(b2[0] - b[0]), abs(b2[1] - b[1])) <= 2 * m \
                        and b2[0] != b[0] and b2[1] != b[1] and self.way.get(self._pin_of().get(b2)) in ('in', 'out'):
                    # (...but none a strap's step off the ball, along a row or a column: that is how the plan writes a
                    # strap, lattice_ends.serve)
                    out += [s_ for s_ in sorted((b2[0] + m * a_, b2[1] + m * c_) for a_, c_ in _DIAG) if s_ not in out and s_ != b
                            and not ((s_[0] == b[0] or s_[1] == b[1]) and abs(s_[0] - b[0]) + abs(s_[1] - b[1]) == 2 * m)]
        # (...none whose stub from the ball does not clear another net's copper on the pads' layer: the ball's own
        # net's pads and stubs are no block to it -- a pin's stub to a via beside the next pin of its net)
        return [s_ for s_ in out if self._stub_clear(b, s_, net)]

    def via_on_ball(self, p):
        """whether pin p's ball stands off its pad, on the pin's own stub: a via of the run's size may stand on it"""
        return self.pins_together and self.way.get(p.pad_number) in ('in', 'out')

    def _pin_of(self):
        if not hasattr(self, '_pinof'):
            self._pinof = {b: pn for pn, b in self._balls.items()}
        return self._pinof

    def _offsets(self):
        """every step from a ball to a site of its (sites_of), of every ball"""
        if not hasattr(self, '_offs'):
            offs = {(self.m * a_, self.m * c_) for a_, c_ in _DIAG}
            for b in self._ball_net():
                offs |= {(s_[0] - b[0], s_[1] - b[1]) for s_ in self.sites_of(b)}
            self._offs = sorted(offs)
        return self._offs

    def _ball_net(self):
        if not hasattr(self, '_bnet'):
            self._bnet = {self._balls[p.pad_number]: p.net_id for p in self.pads}
        return self._bnet

    def _stub_clear(self, b, s, net):
        key = (b, s, net)
        memo = self.__dict__.setdefault('_stub_memo', {})
        if key not in memo:
            from check_drc import segment_to_pad_copper_distance
            (xa, ya), (xb, yb) = self.xy(b), self.xy(s)
            memo[key] = all(segment_to_pad_copper_distance(xa, ya, xb, yb, p) >= self._t_trk + self._more.get(id(p), 0.0)
                            for p in self._on.get(self.pad_layer, ()) if p.net_id != net or not net
                            if abs(p.global_x - xa) < 2 and abs(p.global_y - ya) < 2) \
                and self._track_clear((xa, ya), (xb, yb), net)       # (...nor the board's own tracks and drawn copper)
        return memo[key]

    def _dir_of(self, b):
        if not hasattr(self, '_bdir'):
            self._bdir = {self._balls[pn]: d_ for pn, d_ in self._dir.items()}
        return self._bdir.get(b, (0, 0))

    def edge_sites(self, b, edgevia=True):
        return []

    def balls_by(self, s, edgevia=True):
        """the lattice points whose ball could have its via on site s (the inverse of every ball's sites_of)"""
        return [(s[0] - a_, s[1] - c_) for a_, c_ in self._offsets()]

    def is_site(self, b, t):
        """t is one of ball b's via sites (sites_of, or beside it), not another ball a strap reaches"""
        return (abs(t[0] - b[0]) <= self.m and abs(t[1] - b[1]) <= self.m) or t in self.sites_of(b)

    def pat_site(self, b):
        """ball b's own via site of THE PATTERN: a signal pin's, the fan's (_fan_pattern); a supply pin's, of the sites
        a via of its net fits on beside it, the one the most balls of its net have beside them (one via serves them,
        a strap away), then the one the fewest balls of other nets have, then the first the way its via goes"""
        p = self._pat.get(b) if hasattr(self, '_pat') else None
        if p is not None:
            return p
        if self.held and self.way.get(self._pin_of().get(b)) == 'held':
            return None                     # (HELD: a pin the board serves already wants no site)
        if not hasattr(self, '_sup_pat'):
            self._sup_pat = {}
            net_of = {self._balls[p_.pad_number]: p_.net_id for p_ in self.pads
                      if p_.net_id and self.way.get(p_.pad_number) in ('in', 'out')}
            cand = {b_: [s_ for s_ in self.sites_of(b_) if self._valid(s_, n_)] for b_, n_ in net_of.items()}
            for b_, ss in cand.items():
                if ss:
                    self._sup_pat[b_] = min(ss, key=lambda s_: (
                        -sum(1 for o, n_ in net_of.items() if n_ == net_of[b_] and s_ in cand[o]),
                        sum(1 for o, n_ in net_of.items() if n_ != net_of[b_] and s_ in cand[o]), ss.index(s_)))
        got = self._sup_pat.get(b)
        if got is not None:
            return got
        dv = self._dir_of(b)
        return (b[0] + self.m * (dv[0] or 1), b[1] + self.m * (dv[1] or 1))

    def via_near(self, via, clr):
        """the via sites too near a via for another: the whole disk of a via and the clearance (or the hole-to-hole
        rule, the larger), every via site in it"""
        m = self.m
        vv = max(via + clr, getattr(self, 'vv', 0.0))
        A = int(math.ceil(vv / (m * min(self.sx, self.sy)))) + 1
        return tuple((m * a_, m * c_) for a_ in range(-A, A + 1) for c_ in range(-A, A + 1) if (a_, c_) != (0, 0)
                     and math.hypot(m * a_ * self.sx, m * c_ * self.sy) < vv - 1e-6)

    def pad_stub(self, pad):
        b = self._balls.get(pad.pad_number)
        if b is None or self.way.get(pad.pad_number) == 'pad':
            return None
        q = self.xy(b)
        if math.hypot(q[0] - pad.global_x, q[1] - pad.global_y) < 1e-6:
            return None
        return ((pad.global_x, pad.global_y), q)

    def span(self, ax, lo, hi, pad=1):
        L_ = self.X if ax == 0 else self.Y
        import bisect
        a_, b_ = bisect.bisect_left(L_, lo) - pad - 1, bisect.bisect_right(L_, hi) + pad
        return max(a_, 0), min(b_, len(L_) - 1)


class Others:
    """{pin: every point of `all_` ([points]) but its `own`}, each made where it is asked for: kept for every pin of a long row beside its own few, the
    others' points were two hundred megabytes"""

    def __init__(self, own, all_):
        self.own, self.every = own, frozenset().union(*all_)

    def __bool__(self):
        return bool(self.own)

    def __getitem__(self, pin):
        return self.every - self.own[pin]

    def shut(self):
        """the points that are another's to some pin"""
        return self.every - frozenset.intersection(*map(frozenset, self.own.values()))


class RowArray(QfnArray):
    """A ROW PART AS A BUS'S OTHER ARRAY: a two-row connector, a QFN, on QfnArray's lattice, asked by the search what a
    ball array is asked (Array), so the bus's two ends are searched together (lattice_ends.solve_pair,
    lattice_qfn) and every via of a lane is counted from pad to pad.
    What it gives the search:
      A PIN'S BALL: the last point of its axis inside its pad, on the way out. Its lane leaves by the boundary on the
        pads' layer with no via -- a row turned to the bus's other array --, or by one via past its pad and on another
        layer, over or under the part, to whatever face it goes to: a far row's lane passes under the part to the face
        turned to the other array and its via stands beyond its own row.
      ITS PRIVATE POINTS (`shut`): the points only one pin's pad keeps a track off -- in the pad, and straight on past
        either end of it -- are that pin's lane's, and no other's (lattice_ends.route): it leaves its pad outward or
        into the strip inside the rows, its via there or beyond its row.
      ITS SUPPLY PINS: each a via beside it, in the strip inside the rows first (QfnArray's plan), drawn with the field.
    Coarser than a QFN's own fan-out: a step of half a track and its clearance -- the via sites stand on the same
    points --, so a connector's search costs what a ball array's does.
    `lanes`: the pins of the bus's lanes; the part's other signal pins keep their pads alone.
    `searched`: read for a search that lays every pin's copper itself: no supply pin's track, no via place of it and no lane's
    straight start is laid or kept beforehand; each pin whose net goes on starts in its pad (pad_line) and has the points only
    its own pad shuts to itself.
    `together`: the parts laid in the same search: each pin of theirs looks after its own way out there, and none is kept for it here (facing_exits).
    `bus`: the nets of the bus's lanes. A net of none of them with two pins or more on one part, whichever, is a supply
    net here too, though one pin of this part is all it has here (its pin has no lane, and wants its via)"""
    kind = 'row'
    grain = 2
    hugs = True             # (its lanes' ends stand side by side at the edge, where the lanes' route goes on from them)
    both_ways = True
    # (ITS SUPPLY PINS READ TOGETHER, each pin's via with its neighbours' in mind: a pin's ball is one that leaves the pins
    # chosen before it their places, two holes apart (_choose_balls); the pins of one net with a place in common ask for
    # one via there, poured or not (lattice_ends.prepare); a pin's stub is stopped by the pads of its own layer alone; and
    # a via may stand on the ball itself, straight behind the pin, where the places to its sides are shut)
    pins_together = True

    def __init__(self, pcb, ref, layers, rules, other_c, pairs=False, bus=None, searched=False, together=(), **kw):
        self.searched, self.together = searched, frozenset(together)
        rails = set() if bus is None else {n for fp in pcb.footprints.values() for n, c_ in
                                           collections.Counter(p.net_id for p in fp.pads if p.net_id).items() if c_ > 1} - set(bus)
        if bus is not None:
            # (A PIN WHOSE WAY OUT THE BOARD CARRIES ALREADY -- a lane an earlier bus of the step brought to it, a stub and its via -- asks for nothing, as in a
            # fan-out of this part alone: rules 'finished_pins'. Read as bare, each such pin of a connector two buses share was given a second way out)
            from qfn_fanout import pads_with_their_way
            fp, cu = pcb.footprints[ref], set(pcb.board_info.copper_layers or ())
            rest = [p for p in fp.pads if p.net_id and p.net_id not in bus and p.pad_type != 'np_thru_hole']
            on = next((l_ for p in rest for l_ in p.layers if l_ in cu), layers[0])
            rules = dict(rules, finished_pins={ref: {p.pad_number for p in pads_with_their_way(pcb, fp, rest, on)}})
        geo = getattr(pcb.footprints[ref], 'row_geometry', None)
        if geo is None:
            kw.setdefault('geo', pin_rows(pcb.footprints[ref], other_c))
        else:
            # (A ROW OF SMALL PARTS, its pins a millimetre or two apart: a via's places stand half a pitch apart, and by theirs the one past a
            # pad stood half a millimetre farther out than it need. The points counted by an even part of the pins' pitch, as near as a
            # connector's of the finest pitch this lattice splits)
            most = self.grain * (max(rules['fan_track'], rules['track']) + rules['clearance'])
            kw['geo'] = dict(geo, pitch=tuple(p_ / max(1, int(p_ / most + 1e-6)) for p_ in geo['pitch']), apart=geo['pitch'])
        super().__init__(pcb, ref, layers, rules, other_c, pairs=pairs, rails=rails, **kw)
        # (ball -> the points of other pins' ways straight out, shut to its lane)
        self.shut = Others({self._balls[p.pad_number]: self.corridor.get(p.pad_number, set()) for p in self.pads}, self.corridor.values())

    def _keep_out(self, pcb, rules):
        """Array's, and THE STRIP OF A CARD EDGE, which the board draws no area for (net_keepouts.derive_mating_keepouts, what the router keeps free and
        the grade reads): no via in a finger nor beside one down to the board's edge; a finger is entered from its inner end alone, in its own
        column, and nothing runs on past its outer end. (The regions before the fingers that are but the router's preference are the search's to
        settle: whoever faces a finger is laid with it)"""
        super()._keep_out(pcb, rules)
        import shapely
        from net_keepouts import FINGER_WISHES, derive_mating_keepouts
        X, Y = np.asarray(self.X, float), np.asarray(self.Y, float)
        sites, corridor = set(), getattr(self, 'corridor', None) or {}
        for ko in derive_mating_keepouts(pcb):
            band = ko.get('finger_band')
            if band in FINGER_WISHES:
                continue
            area, no_v = shapely.Polygon(ko['polygon']), not ko['vias_allowed']
            r = (rules['via_size'] if no_v else rules['fan_track']) / 2 + (ko.get('clearance') or 0.0) - 1e-6
            x0, y0, x1, y1 = area.bounds
            ii, jj = np.nonzero((X >= x0 - r) & (X <= x1 + r))[0], np.nonzero((Y >= y0 - r) & (Y <= y1 + r))[0]
            if not len(ii) or not len(jj):
                continue
            gi, gj = (g.ravel() for g in np.meshgrid(ii, jj, indexing='ij'))
            near = shapely.distance(area, shapely.points(X[gi], Y[gj])) < r
            hit = {(int(i), int(j)) for i, j in zip(gi[near], gj[near])}
            if no_v:
                sites |= hit
                continue
            own = corridor.get(ko['pad'], set()) if ko['ref'] == self.ref else set()
            if band == 'tail':
                own -= hit
            for l_ in set(ko['layers']) & set(self.free):
                self.free[l_] -= hit - own
        self.site_ok -= sites
        for q in sites:
            self.site_nets.pop(q, None)
        self.ko_sites = frozenset(self.ko_sites | sites)

    def pad_line(self, pin):
        """the points of pin `pin`'s axis inside its pad, from its ball on: copper of its own already, a way out of either end of
        the pad starts on the last of them"""
        p = next(p_ for p_ in self.pads if p_.pad_number == pin)
        b, (a, c) = self._balls[pin], self._dir.get(pin, (0, 0))
        out = [b]
        if not (a or c):
            return out          # (a pad inside the rows: its middle)
        while True:
            q = (out[-1][0] - a, out[-1][1] - c)
            if not (0 <= q[0] < self.ni and 0 <= q[1] < self.nj) or self._pad_gap(p, q) > 1e-9:
                return out
            out.append(q)


def sure_area(pcb, ref, rules):
    """(x0, y0, x1, y1): the ground the lattice of part `ref` covers whatever stands round the part, known before a point of it is read: a row
    part's rows and the depth of their fan past them, the finest the run may lay (RowArray's boundary comes no nearer), a ball array's balls"""
    fp = pcb.footprints[ref]
    g = pin_rows(fp)
    if g is None:
        ps = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
        return (min(p.global_x for p in ps), min(p.global_y for p in ps), max(p.global_x for p in ps), max(p.global_y for p in ps))
    fine = dict(rules, **(rules.get('fan_rung') or {}))
    far = {f: g['r0'][f] + min(fan_depth(len(ps), g['pitch'][1 if f in 'WE' else 0], r_)[0] for r_ in (rules, fine)) if ps and f in g['r0'] else 0.0
           for f, ps in ((f_, g['faces'].get(f_)) for f_ in 'NESW')}
    x, y = max(far['W'], far['E']), max(far['N'], far['S'])
    half = lambda f, over: far[f] or over           # noqa: E731
    cx, cy = g['c']
    px, py = max(abs(p.global_x - cx) + p.size_x / 2 for p in fp.pads), max(abs(p.global_y - cy) + p.size_y / 2 for p in fp.pads)
    return (cx - half('W', x or px), cy - half('N', y or py), cx + half('E', x or px), cy + half('S', y or py))


def lattice_of(pcb, ref, layers, rules, other_c, pairs=False, partners=None, bus=None, searched=False, together=()):
    """the lattice of part `ref` at an end of a bus: a ROW PART's own (RowArray) where its pins stand in rows
    (pin_rows), else a ball array's (Array). `partners`: the bus's parts where it ends at several -- a row part's
    boundary keeps to its half of the room between it and another. `bus`: the nets of the lanes that end here;
    `searched`, `together`: RowArray's"""
    if pin_rows(pcb.footprints[ref]) is None:
        return Array(pcb, ref, layers, rules, other_c, pairs=pairs)
    return RowArray(pcb, ref, layers, rules, other_c, pairs=pairs, partners=partners, bus=bus, searched=searched, together=together)
