"""Flow-aware zone fill model (validator parity with KiCad's filler).

KiCad fills a zone by subtracting every foreign object's clearance from the
outline, enforcing min_thickness (a morphological opening: copper thinner
than the minimum evaporates), and PRUNING isolated islands -- fill fragments
not contiguously connected to the zone's anchored copper are deleted. Our
old zone-credit validator was POINTWISE ("is there room for copper at this
spot?"), which credits exactly those pruned islands: a dogbone via deep in a
BGA field always has a clear ring around its own barrel, but no
min_thickness-wide channel connects that ring to the plane (ottercast: 7
balls graded plane-connected by us, open at fab by KiCad -- and step8's
repair, trusting the same validator, skipped all of them).

This model answers the flow question: rasterize the zone at cell =
min_thickness/2, block cells within the clearance of foreign copper (and
within the hole clearance of a foreign drill, #1608) and cells inside
copperpour-banned keep-out rule areas (#477), take KiCad's min-thickness
opening -- the deflated fill sampled exactly at points half a cell apart, less
its pieces too small for KiCad to pour (#2272), re-inflated --
and label its connected components. Two items are fill-connected iff they
touch the same component. A zone also gives way to the fill every
higher-priority pour of another net on its layer KEEPS (kept_fill), read at
its widest, as KiCad's filler does; a same-priority neighbour does not carve it (#483).

THE RASTER IS NEVER PAINTED: every one here is kept by its runs (run_raster),
from where to where along each line of cells, and made from the run each
knock-out takes of each line. So a pour takes what is on the board, not what
the board measures -- a few MB and some 50 ms for 13 million cells -- and there
is no size past which it has no model.

Perf contract: built LAZILY per (zone net, layer) only when zone credit is
actually consulted, cached on the PCBData object; queries after the build are
lookups. A cached model whose foreign copper has moved on is brought up to it
from the changed vias and tracks alone (ZoneFillModel.updated: the same runs a
fresh build makes), for which it keeps its rasters before the labels and its
knock-outs.
"""
from __future__ import annotations

import copy
import json
import math
import os
import weakref

from typing import Optional, Tuple

import numpy as np

import routing_defaults as defaults
from kicad_parser import pad_drill_capsule
from run_raster import Grid, Runs

_CACHE_ATTR = '_plane_fill_models'

# Board-level per-net class clearance map ({net_id: mm}), published by
# whichever consumer resolved it (route_planes, the repair passes) and read by
# EVERY model built for that board -- see set_board_net_clearances. It is a
# board property rather than a constructor argument on purpose: models are
# CACHED and shared across consumers (_CACHE_ATTR), and two of the six build
# sites (check_connected's zone credit, pcb_modification's fill anchors) carry
# no config at all, so a per-call argument would hand one consumer a model
# stamped at a different clearance than the next consumer assumes.
_NC_ATTR = '_plane_fill_net_clearances'

#: A round capsule longer than this, mm, is taken for one with a round end every
#: so far along it where pinches are looked for (_round_pinches).
_CAPSULE_PIECE = 1.0

#: The default model samples its core this many times finer than its fill
#: grid in each axis (#1608).
_CORE_SUB = 2


def _npth_flashes(p) -> bool:
    """Whether KiCad flashes copper for an NPTH pad (PAD::FlashLayer): not
    when a round or oval pad is no larger than its drill and centred on it."""
    if getattr(p, 'shape', '') not in ('circle', 'oval'):
        return True
    if getattr(p, 'hole_x', None) is not None:
        return True
    dw = getattr(p, 'drill_w', 0.0) or (p.drill or 0.0)
    dh = getattr(p, 'drill_h', 0.0) or (p.drill or 0.0)
    pad = sorted((p.size_x, p.size_y))
    hole = sorted((dw, dh))
    return pad[0] > hole[0] + 1e-6 or pad[1] > hole[1] + 1e-6


#: Round-knock-out pinches whose neck is within this much (mm) above the
#: min-thickness are checked exactly (_round_pinches); a wider neck
#: holds core samples of its own.
_PINCH_BAND = 0.06
#: How far (mm) a bridged pinch reaches along its waist for the sampled core.
_PINCH_REACH = 0.25
#: KiCad's fill of a pinch between round knock-outs runs a few um narrower
#: than exact geometry (its polygonised arcs and offsets, 0.005 mm arc
#: error). Measured on KiCad 10.0.3 via-pair pinches, as the knock-out
#: growth that reproduces each threshold: 2.6-3.1 um at min_thickness 0.1,
#: 1.8-2.8 at 0.2, 0-1.7 at 0.25. At 3 um the model and KiCad differ only
#: on necks within ~5 um of KiCad's threshold, mostly a join the model
#: misses (one of 252 measured pinches the other way, 1 um under it).
_KICAD_ARC_SURPLUS = 0.003
#: Two centres this near each other each way (mm) are one place: a via and the
#: end of the track on it, whose coordinates were rounded apart by a nanometre.
_ONE_PLACE = 1.5e-6

#: How far past the grown core a piece's label is carried, fill cells: the
#: sampling's slack, whatever the zone's minimum width.
_FILL_SLACK = 1.5
#: No pad and no via is smaller than this (mm): a piece of a pour no wider has
#: nothing standing on it, and none is looked for (ZoneFillModel._number).
_SMALLEST_ITEM = 0.2


def _geom_d2(g, X, Y):
    """Squared distance from the points (X, Y), arrays, to a segment
    ('s', x1, y1, x2, y2, ..) or a rectangle ('r', x, y, half length, half width, cosine, sine)."""
    if g[0] == 's':
        ax, ay = g[1], g[2]
        ux, uy = g[3] - ax, g[4] - ay
        l2 = ux * ux + uy * uy
        dx = X - ax
        dy = Y - ay
        if l2 > 0:
            t = np.clip((dx * ux + dy * uy) / l2, 0.0, 1.0)
            dx = dx - t * ux
            dy = dy - t * uy
        return dx * dx + dy * dy
    _k, px, py, hx, hy, ca, sa = g
    if ca == 1.0 and sa == 0.0:
        ox = np.maximum(np.abs(X - px) - hx, 0.0)
        oy = np.maximum(np.abs(Y - py) - hy, 0.0)
    else:
        dx = X - px
        dy = Y - py
        ox = np.maximum(np.abs(dx * ca + dy * sa) - hx, 0.0)
        oy = np.maximum(np.abs(-dx * sa + dy * ca) - hy, 0.0)
    return ox * ox + oy * oy


class _Knocks:
    """The knock-outs of a pour, what KiCad's filler keeps it R away from. `seg`, a row a capsule: x1, y1, x2, y2, R, and 1
    where its ends are round, 0 for an edge of an outline, whose ends are corners. `box`, a row a rectangle turned about
    its middle: x, y, half its length, half its width, the cosine and the sine of the turn, R."""
    __slots__ = ('seg', 'box')

    def __init__(self, seg=(), box=()):
        self.seg = np.asarray(seg, dtype=np.float64).reshape(-1, 6)
        self.box = np.asarray(box, dtype=np.float64).reshape(-1, 7)

    def __len__(self):
        return len(self.seg) + len(self.box)

    def __add__(self, other):
        return _Knocks(np.concatenate((self.seg, other.seg)), np.concatenate((self.box, other.box)))

    def extent(self):
        """Of the capsules, then of the rectangles: rows x0, y0, x1, y1 of the box each lies in, and its R."""
        s, b = self.seg, self.box
        h = np.where((b[:, 4] == 1.0) & (b[:, 5] == 0.0), b[:, 2:4].T, np.hypot(b[:, 2], b[:, 3])).T
        return np.concatenate((np.column_stack((np.minimum(s[:, :2], s[:, 2:4]), np.maximum(s[:, :2], s[:, 2:4]), s[:, 4])),
                               np.column_stack((b[:, :2] - h, b[:, :2] + h, b[:, 6]))))

    def where(self, on):
        """Those of them the mask `on`, in the order of `extent`, names."""
        n = len(self.seg)
        return _Knocks(self.seg[on[:n]], self.box[on[n:]])

    def reaching(self, box, m):
        """Those that come within `m`, and their own R, of the box (x0, y0, x1, y1)."""
        e = self.extent()
        m = e[:, 4] + m
        return self.where((e[:, 2] + m >= box[0]) & (e[:, 0] - m <= box[2]) & (e[:, 3] + m >= box[1]) & (e[:, 1] - m <= box[3]))

    def cells_near(self, grid, m):
        """The box of cells of `grid`, a row i0, i1, j0, j1 for each, that holds all within its R and `m` of it."""
        e = self.extent()
        m = (e[:, 4] + m)[:, None]
        at = (np.array([[grid.x0, grid.y0]]) + 0.5 * grid.step)
        lo, hi = np.floor((e[:, :2] - m - at) / grid.step).astype(np.int64), np.ceil((e[:, 2:4] + m - at) / grid.step).astype(np.int64) + 1
        return np.column_stack((lo[:, 0], hi[:, 0], lo[:, 1], hi[:, 1]))

    def on(self, grid, grow=0.0):
        """The points of `grid` nearer to one of them than its R and `grow`."""
        s, b = self.seg[:, :5].copy(), self.box.copy()
        s[:, 4] += grow
        b[:, 6] += grow
        return grid.near(s, b)

    def pieces(self):
        """The capsules with round ends, each longer than _CAPSULE_PIECE in pieces of at most that: rows x1, y1, x2, y2, R."""
        s = self.seg[self.seg[:, 5] > 0]
        d = s[:, 2:4] - s[:, :2]
        n = np.maximum(np.ceil(np.hypot(d[:, 0], d[:, 1]) / _CAPSULE_PIECE), 1).astype(np.int64)
        of = np.repeat(np.arange(n.size), n)
        k = (np.arange(of.size) - np.repeat(np.cumsum(n) - n, n))[:, None]
        at, d, n = s[of, :2], d[of], n[of][:, None]
        return np.column_stack((at + d * k / n, at + d * (k + 1) / n, s[of, 4]))


class _Stamps:
    """The knock-outs of what a pour keeps clear of besides vias and tracks, as they are read off the board, and the
    outlines it is cut to or by: `cuts`, groups of rings, each group read even-odd, whose inside is no fill."""

    def __init__(self):
        self.seg, self.box, self.cuts = [], [], []

    def knocks(self):
        return _Knocks(self.seg, self.box)

    def capsule(self, x1, y1, x2, y2, R, round_ends=1.0):
        self.seg.append((x1, y1, x2, y2, R, round_ends))

    def ring(self, ring, R):
        """Keep-out BAND along a ring's boundary, interior untouched (#505).

        For a milled inner contour the copper is routed away along the LINE,
        so the pour pulls back from it on BOTH sides -- but the inside is
        still board (these contours enclose pads by definition), so an
        even-odd interior pass, as `poly` has, would wrongly erase the whole
        plane. Only the guard band is stamped."""
        for k in range(len(ring)):
            self.capsule(*ring[k], *ring[(k + 1) % len(ring)], R, 0.0)

    def poly(self, ring, R):
        """Polygon keep-out: what lies inside the ring (even-odd)
        or within R of an edge -- the same rule the copperpour
        keep-out stamp uses, applied to a custom pad's real outline."""
        self.cuts.append([ring])
        self.ring(ring, R)

    def hole(self, p, gap):
        """A pad's drill (a slot is a capsule) kept `gap` away: KiCad's hole
        knock-out."""
        (ax, ay), (bx, by), hr = pad_drill_capsule(p)
        self.capsule(ax, ay, bx, by, hr + gap)

    def pad(self, p, gap):
        """Shape-faithful pad keep-out. The old bounding-RECT stamp
        carved phantom corners on round pads -- a 3.3mm circle mounting
        pad grew ~2.75mm^2 of false carve, and rings of those squares
        walled off 9.4% of quickfeather's real In1.Cu fill (the pinch
        false-negatives that drove phantom pad repairs, doubled vias,
        and the /PDM.DATA rip). Circle -> disc, oval -> capsule (along
        the pad's long axis, honoring rect_rotation), rect/roundrect ->
        rect (rotated when rect_rotation is set; roundrect's corner
        radius over-carves only micro-slivers). A custom pad is its REAL
        copper outline(s), which the parser provides in board mm (#188): the
        bbox walled off finger channels and, mic-ring class, entombed
        everything inside ring pads."""
        px, py = p.global_x, p.global_y
        hx, hy = p.size_x / 2.0, p.size_y / 2.0
        rot = math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0)
        polys = getattr(p, 'polygons', None)
        if polys:
            for ring in polys:
                if len(ring) >= 3:
                    self.poly(ring, gap)
        elif p.shape == 'circle' or (p.shape == 'oval' and abs(hx - hy) < 1e-9):
            self.capsule(px, py, px, py, max(hx, hy) + gap)
        elif p.shape == 'oval':
            r = min(hx, hy)
            ex, ey = (hx - r, 0.0) if hx >= hy else (0.0, hy - r)
            if rot:
                ca, sa = math.cos(rot), math.sin(rot)
                ex, ey = ex * ca - ey * sa, ex * sa + ey * ca
            self.capsule(px - ex, py - ey, px + ex, py + ey, r + gap)
        else:
            self.box.append((px, py, hx, hy, math.cos(rot), math.sin(rot), gap))


def _in_boxes(x, y, boxes, keep):
    """[keep(of, at)] over every point (x, y)[at] that lies in the box `of` of `boxes`, rows x0, y0, x1, y1: some hundred
    thousand such pairs at a time, for a place in the copper where all lies near all."""
    if not len(x) or not len(boxes):
        return []
    # (the points by rows about a box high, and along each by x: a box's are a stretch of each row it meets)
    high = max(float(np.median(boxes[:, 3] - boxes[:, 1])), 1e-3)
    x_min, y_min, bits, fine = float(x.min()), float(y.min()), 40, 1e7

    def row(v):
        return np.floor((v - y_min) / high).astype(np.int64)

    def along(v):
        return np.clip(np.floor((v - x_min) * fine), 0, (1 << bits) - 1).astype(np.int64)
    key = (row(y) << bits) + along(x)
    order = np.argsort(key, kind='stable')
    key = key[order]
    r0, r1 = np.maximum(row(boxes[:, 1]), 0), np.minimum(row(boxes[:, 3]), row(y.max()))
    n = np.where((boxes[:, 2] >= x_min) & (boxes[:, 0] <= x.max()), np.maximum(r1 - r0 + 1, 0), 0)
    of = np.repeat(np.arange(len(boxes)), n)
    at = (np.arange(of.size) + np.repeat(r0 - np.cumsum(n) + n, n)) << bits
    lo = np.searchsorted(key, at + np.maximum(along(boxes[of, 0]) - 1, 0), 'left')
    n = np.searchsorted(key, at + np.minimum(along(boxes[of, 2]) + 1, (1 << bits) - 1), 'right') - lo
    out, ends = [], np.cumsum(n)
    total, first = int(ends[-1]) if n.size else 0, 0
    while first < n.size and total:
        last = max(int(np.searchsorted(ends, (ends[first - 1] if first else 0) + 500_000, 'right')), first + 1)
        m = n[first:last]
        q = np.repeat(np.arange(first, last), m)
        k = order[np.arange(q.size) + np.repeat(lo[first:last] - np.cumsum(m) + m, m)]
        b = of[q]
        on = (x[k] >= boxes[b, 0]) & (x[k] <= boxes[b, 2]) & (y[k] >= boxes[b, 1]) & (y[k] <= boxes[b, 3])
        out.append(keep(b[on], k[on]))
        first = last
    return out


def _places(xy, R, fine):
    """The places the points `xy` stand at, those that round to one 1 / `fine` mm taken as one, in the order of (x, y):
    (x, y, the largest R of each, which of them each point is)."""
    q = np.rint(xy * fine).astype(np.int64)
    key = (q[:, 0] << 32) + q[:, 1]
    order = np.argsort(key, kind='stable')
    first = np.flatnonzero(np.concatenate(([True], key[order][1:] != key[order][:-1])))
    of = np.empty(len(q), dtype=np.int64)
    of[order] = np.cumsum(np.concatenate(([False], key[order][1:] != key[order][:-1])))
    at = q[order[first]] / float(fine)
    return at[:, 0], at[:, 1], np.maximum.reduceat(R[order], first), of


def _near_each_other(x, y, rad, band, keep):
    """`keep`(a, b, d) of the places a < b nearer to each other than their radii and `band`, d apart: its arrays, joined."""
    half = 2.0 * rad + band

    def pair(a, b):
        # (each pair from the larger of the two, which has the other within twice its own radius)
        on = (rad[b] < rad[a]) | ((rad[b] == rad[a]) & (b < a))
        a, b = np.minimum(a[on], b[on]), np.maximum(a[on], b[on])
        d = np.hypot(x[b] - x[a], y[b] - y[a])
        on = d < rad[a] + rad[b] + band
        return keep(a[on], b[on], d[on])
    got = _in_boxes(x, y, np.column_stack((x - half, y - half, x + half, y + half)), pair)
    return [np.concatenate(v) for v in zip(*got)] if got else None


def _round_pinches(knocks, clip, cells, fine, er):
    """The points of `fine` where the fill joins across the pinches between
    two ROUND knock-outs (vias, round pads, drill holes, track ends) that
    KiCad's opening keeps open (#1608).

    KiCad's fill is its deflated fill re-inflated by min_thickness/2: a union
    of discs of that radius over the deflated region C. Between two round
    knock-outs, grown by the deflate `er` (and KiCad's arc error,
    _KICAD_ARC_SURPLUS) to radii ra, rb, C either keeps a
    waist (the grown circles do not meet) or splits into two cusps whose
    tips, where the circles cross, are 2 y* apart; the inflate rejoins them
    when 2 y* <= 2 er. Neither shows in a sampled C: at exactly min_thickness
    -- 0.8 mm dogbone vias, 0.2 mm drill, hole clearance 0.25, min_thickness
    0.1 -- the waist is a point, and the sampled core was missing 0.8 mm
    BGA-field joins KiCad makes.

    So each such pair is solved exactly. With P on the centre line where the
    waist is (or where the circles cross), the line through P across the
    centre line is KiCad fill for |t| <= reach when P is inside the zone and
    the board and every OTHER knock-out keeps a slack of at least reach (and
    of at least y*) at P: beyond the tips the two discs only recede, nothing
    else can come nearer than its slack allows, and between the tips the
    line lies within er of a tip. A knock-out round about one of the two
    centres counts as that disc only where its nearest point to P is the
    centre (a track whose end it is, pointing away; a via's hole), so a track
    running past P is an OTHER, and only up to the size the pinch was solved
    with: a via a nanometre off the end of a thinner track is an OTHER too,
    larger than the end's disc, and closes what that leaves open (the via has
    a pinch of its own). That line is a line of points of the
    dilated core the labelling reads, and where it meets the sampled fill on
    both sides the join it adds is one KiCad's fill makes.

    `clip` says which of the `cells` lie inside the zone and the board. The
    edges of both are knock-outs too, so P keeps the deflate from them and
    lies on the side its cell's middle does."""
    none = Runs(fine.shape)
    pieces = knocks.pieces()
    if len(pieces) < 2:
        return none
    x, y, R, of = _places(np.concatenate((pieces[:, :2], pieces[:, 2:4])), np.tile(pieces[:, 4], 2), 1_000_000)
    rad = R + er + _KICAD_ARC_SURPLUS
    # (one track's two ends are no pinch)
    one, two = np.minimum(of[:len(pieces)], of[len(pieces):]), np.maximum(of[:len(pieces)], of[len(pieces):])
    track = np.sort((one * x.size + two)[one != two])

    def waists(a, b, d):
        ra, rb = rad[a], rad[b]
        apart = d >= ra + rb                    # a waist: P mid-gap; else two cusps: P between their tips
        xs = np.where(apart, ra + (d - ra - rb) / 2.0, (d * d + ra * ra - rb * rb) / (2.0 * np.where(d > 0, d, 1.0)))
        ys = np.where(apart, 0.0, np.sqrt(np.maximum(0.0, ra * ra - xs * xs)))
        on = (d > np.abs(ra - rb)) & (apart | (ys < er))
        if track.size:
            code = a * x.size + b
            on &= track[np.minimum(np.searchsorted(track, code), track.size - 1)] != code
        return a[on], b[on], d[on], xs[on], ys[on]
    got = _near_each_other(x, y, rad, _PINCH_BAND, waists)
    if got is None or not got[0].size:
        return none
    a, b, d, xs, ys = got
    ux, uy = (x[b] - x[a]) / d, (y[b] - y[a]) / d
    px, py = x[a] + ux * xs, y[a] + uy * xs
    # What bounds the line at P: the least slack of every knock-out near it but the two, or what ends at one of their
    # centres, turned away from P, and is no larger.
    da, db = np.hypot(px - x[a], py - y[a]) - _ONE_PLACE, np.hypot(px - x[b], py - y[b]) - _ONE_PLACE
    slack = np.full(px.size, _PINCH_REACH)
    whole = _Knocks(np.concatenate((np.column_stack((pieces, np.ones(len(pieces)))), knocks.seg[knocks.seg[:, 5] == 0])), knocks.box)
    e = whole.extent()
    m = e[:, 4] + er + _PINCH_REACH
    n = len(whole.seg)

    def bound(k, p):
        s, r = k < n, k >= n
        gap = np.empty(k.size)
        g, X, Y = whole.seg[k[s]], px[p[s]], py[p[s]]
        vx, vy = g[:, 2] - g[:, 0], g[:, 3] - g[:, 1]
        l2 = vx * vx + vy * vy
        t = np.where(l2 > 0, np.clip(((X - g[:, 0]) * vx + (Y - g[:, 1]) * vy) / np.where(l2 > 0, l2, 1.0), 0.0, 1.0), 0.0)
        far = np.hypot(X - g[:, 0] - t * vx, Y - g[:, 1] - t * vy)

        def ends_at(c):
            return ((np.abs(g[:, 0] - x[c]) < _ONE_PLACE) & (np.abs(g[:, 1] - y[c]) < _ONE_PLACE)
                    | (np.abs(g[:, 2] - x[c]) < _ONE_PLACE) & (np.abs(g[:, 3] - y[c]) < _ONE_PLACE))
        ca, cb = a[p[s]], b[p[s]]
        its = (g[:, 5] > 0) & ((g[:, 4] <= R[ca] + 1e-9) & (far >= da[p[s]]) & ends_at(ca)
                               | (g[:, 4] <= R[cb] + 1e-9) & (far >= db[p[s]]) & ends_at(cb))
        gap[s] = np.where(its, np.inf, far - g[:, 4] - er)
        g, X, Y = whole.box[k[r] - n], px[p[r]] - whole.box[k[r] - n, 0], py[p[r]] - whole.box[k[r] - n, 1]
        gap[r] = np.hypot(np.maximum(np.abs(X * g[:, 4] + Y * g[:, 5]) - g[:, 2], 0.0),
                          np.maximum(np.abs(Y * g[:, 4] - X * g[:, 5]) - g[:, 3], 0.0)) - g[:, 6] - er
        np.minimum.at(slack, p, gap)
    _in_boxes(px, py, np.column_stack((e[:, 0] - m, e[:, 1] - m, e[:, 2] + m, e[:, 3] + m)), bound)
    i, j = np.floor((px - cells.x0) / cells.step).astype(np.int64), np.floor((py - cells.y0) / cells.step).astype(np.int64)
    on = (slack > ys) & (i >= 0) & (i < cells.shape[0]) & (j >= 0) & (j < cells.shape[1])
    on[on] = clip[i[on], j[on]]
    px, py, ux, uy, reach = px[on], py[on], ux[on], uy[on], slack[on]
    n = np.maximum(np.ceil(2.0 * reach / (fine.step / 2.0)), 1).astype(np.int64) + 1
    of = np.repeat(np.arange(n.size), n)
    k = np.arange(of.size) - np.repeat(np.cumsum(n) - n, n)
    t = -reach[of] + 2.0 * reach[of] * k / (n[of] - 1)
    return Runs.of_cells(fine.shape, np.trunc((px[of] - uy[of] * t - fine.x0) / fine.step),
                         np.trunc((py[of] + ux[of] * t - fine.y0) / fine.step))


def _copper_geo(it):
    """What a foreign via or track is stamped from, as a value: an item
    changed in place since it was stamped reads as a different one."""
    if hasattr(it, 'start_x'):
        return ('s', it.start_x, it.start_y, it.end_x, it.end_y, it.width,
                it.net_id)
    return ('v', it.x, it.y, it.size, getattr(it, 'drill', 0) or 0,
            it.net_id)


def _copper_rows(geos):
    """The values `geos` (_copper_geo) as rows x1, y1, x2, y2, the copper's half width, the drill's radius (0: none), and
    their nets."""
    rows = np.array([(k[1], k[2], k[1], k[2], k[3] / 2.0, k[4] / 2.0) if k[0] == 'v' else (k[1], k[2], k[3], k[4], k[5] / 2.0, 0.0)
                     for k in geos], dtype=np.float64).reshape(-1, 6)
    return rows, np.array([k[-1] for k in geos], dtype=np.int64)


def _foreign_knocks(rows, nets, guard_base, nc, hc, cm=0.0):
    """The knock-outs of the foreign vias and tracks `rows` (_copper_rows): the
    copper at max(the zone's side `guard_base`, its net's class), or at what a
    clearance rule sets (_Asked), a via's drill at
    the hole clearance `hc`, or a rule's; `cm` is a conservative model's margin."""
    guard = np.full(len(rows), guard_base)

    def of(asked):
        """(which rows are of a net in ASKED, the mm each of those is asked)"""
        its = np.array(sorted(asked), dtype=np.int64)
        k = np.minimum(np.searchsorted(its, nets), its.size - 1)
        on = its[k] == nets
        return on, np.array([asked[i] for i in its.tolist()], dtype=np.float64)[k]
    if nc and len(rows):
        on, mm = of(nc)
        guard[on] = np.maximum(guard_base, mm[on])
    hole = np.full(len(rows), hc)
    for kind, asked in _ruled(nc).items():
        if asked and len(rows):
            on, mm = of(asked)
            on &= (rows[:, 5] > 0) == (kind != 'track')
            (hole if kind == 'hole' else guard)[on] = mm[on]
    ones = np.ones(len(rows))
    copper = np.column_stack((rows[:, :4], rows[:, 4] + guard + cm, ones))
    drilled = (rows[:, 5] > 0) & (hole > 0)
    return _Knocks(np.concatenate((copper, np.column_stack((rows[drilled, :4], rows[drilled, 5] + hole[drilled] + cm, ones[drilled])))))


def _knock_reach(guard_base, nc, hc):
    """How far from a foreign via's or track's copper (or a via's drill) its knock-outs say anything to a pour's core, the
    deflate and a conservative model's margin aside: the widest clearance, and as far as a pinch is looked for."""
    return max(guard_base, hc, *nc.values(), *(mm for asked in _ruled(nc).values() for mm in asked.values())) + _PINCH_REACH


def _higher_pours(pcb_data, zone):
    """The pours of other nets on `zone`'s layer that KiCad fills before it,
    highest priority first."""
    prio = getattr(zone, 'priority', 0) or 0
    return sorted(
        (o for o in getattr(pcb_data, 'zones', None) or ()
         if o is not zone and getattr(o, 'layer', None) == zone.layer
         and getattr(o, 'net_id', 0) and o.net_id != zone.net_id
         and len(getattr(o, 'polygon', None) or ()) >= 3
         and (getattr(o, 'priority', 0) or 0) > prio),
        key=lambda o: -(getattr(o, 'priority', 0) or 0))


def _rings_sig(rings):
    return tuple(tuple((q[0], q[1]) for q in r) for r in rings or ())


def _static_sig(pcb_data, zone):
    """Everything a model is stamped from besides the foreign vias and
    tracks, as one value: the pads as the stamps read them, the zone's own
    rules and outline, its edge gap, the board's outline, cut-outs and
    pour keep-outs. The updater stamps none of it again, so a model whose
    value has moved is built anew (a pad swapped to another net keeps its
    old clearance otherwise). The board's part of it is read once a copper
    state (_Copper.pads)."""
    held = _copper(pcb_data)
    if held.pads is None:
        held.pads = _board_sig(pcb_data)
    return hash((
        held.pads, zone.net_id, zone.layer, zone.clearance,
        zone.min_thickness, getattr(zone, 'pad_connection', None),
        _rings_sig([zone.polygon] + list(getattr(zone, 'holes', None) or ())),
        zone_edge_gap(pcb_data, zone.net_id, zone.layer)))


def _board_sig(pcb_data):
    """The board's part of _static_sig: its pads, outline, cut-outs and pour keep-outs."""
    pads = []
    for plist in (getattr(pcb_data, 'pads_by_net', None) or {}).values():
        for p in plist:
            polys = getattr(p, 'polygons', None)
            pads.append((
                p.net_id, p.global_x, p.global_y, p.size_x, p.size_y,
                p.shape, p.drill, p.pad_type, tuple(p.layers),
                getattr(p, 'rect_rotation', 0.0),
                getattr(p, 'local_clearance', 0.0),
                getattr(p, 'zone_connection', None),
                getattr(p, 'hole_x', None), getattr(p, 'hole_y', None),
                getattr(p, 'drill_w', 0.0), getattr(p, 'drill_h', 0.0),
                _rings_sig(polys) if polys else None))
    bi = pcb_data.board_info
    from check_drc import board_edge_geometry
    kos = tuple(
        (tuple(sorted(ko.get('layers') or ())),
         _rings_sig([ko.get('polygon') or []] + list(ko.get('holes') or [])))
        for ko in (getattr(bi, 'keepouts', None) or [])
        if not ko.get('copper_pour_allowed', True))
    return hash((
        tuple(pads),
        _rings_sig(board_edge_geometry(bi, rect_ring=True)[1]),
        _rings_sig(getattr(bi, 'board_cutouts', None)),
        _rings_sig(getattr(bi, 'board_edge_contours', None)), kos))


class _PourAbove:
    """A pour of another net that KiCad fills before a zone, as the zone gives
    way to it: the points within `gap` (+ the deflate for the core) of its
    kept fill go. `kept`, a raster on the `cells` of its model (None: it fills nothing), has its cells
    grown by half a cell (a cell whose centre is not fill may still hold fill
    up to it, so the grown cells hold all of it), and that is held to the gap
    of the pour's outline `rings`, measured exactly -- where the pour fills
    to its outline, as a split plane's island does, its edge IS the outline,
    and a neck of the zone beside it is as wide as KiCad's. `sig` says which pour it is, its fill aside."""

    def __init__(self, net_id, rings, gap, cells, kept):
        self.rings, self.gap, self.cells, self.kept = rings, gap, cells, kept
        self.sig = net_id, gap, _rings_sig(rings)
        self._given = {}

    def given(self, grid, grow):
        """The points of `grid` given way to at the gap and `grow`: kept, for they are asked for again as long as the
        pour fills alike."""
        key = grid.key(), grow
        if key not in self._given:
            self._given[key] = self._give(grid, self.gap + grow)
        return self._given[key]

    def _give(self, grid, R):
        if self.kept is None:
            return Runs(grid.shape)
        near = grid.inside(self.rings) | grid.near(_edges(self.rings, R))
        if not near.any():
            return near
        # the kept fill sampled past the grid's edge as far as it grows, so fill
        # just off it grows into it too
        cells, step = self.cells, grid.step
        r = (R + cells.step / 2.0) / step
        pad = int(math.floor(r)) + 1
        n_i, n_j = grid.shape
        # (a point between two cells is the further one's, however its place was rounded: two outlines on one grid
        # have whole rows of them)
        i = np.floor((grid.x0 + (np.arange(-pad, n_i + pad) + 0.5) * step - cells.x0) / cells.step + 1e-6).astype(np.int64)
        j = np.floor((grid.y0 + (np.arange(-pad, n_j + pad) + 0.5) * step - cells.y0) / cells.step + 1e-6).astype(np.int64)
        return self.kept.sampled(i, j).grown(r).cropped(pad, pad + n_i, pad, pad + n_j) & near

    def extent(self):
        """Rows x0, y0, x1, y1, gap: the box of its outline."""
        return _box_rows([(self.rings, self.gap)])

    def changed(self, was):
        """Rows x0, y0, x1, y1, gap: every difference between this
        pour's kept fill and `was`'s, the same pour at other copper, lies in one of these boxes, and what is
        given way to differs only within the gap of one. `was` None:
        a pour that was not there."""
        if was is not None and self.kept is was.kept:
            return np.zeros((0, 5))
        there = [a for a in (self, was) if a is not None and a.kept is not None]
        if len(there) == 2 and self.cells.key() != was.cells.key():
            return self.extent()
        if not there:
            return np.zeros((0, 5))
        d = there[0].kept if len(there) == 1 else (self.kept - was.kept) | (was.kept - self.kept)
        q = 16                          # (told in blocks of this many cells)
        i, j0, j1 = d.coarser(q).stretches()
        c = there[0].cells
        side = q * c.step
        # (its cells grown by half a cell: a whole one here)
        return np.column_stack((c.x0 + i * side, c.y0 + j0 * side, c.x0 + (i + 1) * side, c.y0 + j1 * side,
                                np.full(len(i), self.gap + c.step)))


class _Teardrops:
    """The teardrops of other nets above a zone, all as one: a teardrop fills its own small outline and is given way to as
    that outline, with no model of its own -- a board carries them by the thousand, each a model of the whole board.
    `drops` is {(gap, the outline as a value): its rings}. Asked as a `_PourAbove` is."""
    sig = 'teardrops'

    def __init__(self, drops):
        self.drops, self._given = drops, {}

    def given(self, grid, grow):
        key = grid.key(), grow
        if key not in self._given:
            self._given[key] = grid.inside(*self.drops.values()) | grid.near(
                np.concatenate([_edges(rings, gap + grow) for (gap, _sig), rings in self.drops.items()]))
        return self._given[key]

    def extent(self):
        return _box_rows([(rings, gap) for (gap, _sig), rings in self.drops.items()])

    def changed(self, was):
        old = was.drops if was is not None else {}
        return _box_rows([(a[k], k[0]) for a, b in ((self.drops, old), (old, self.drops)) for k in a if k not in b])


def _edges(rings, R):
    """Rows x1, y1, x2, y2, R: the edges of `rings`."""
    ends = [np.asarray(r, dtype=np.float64) for r in rings]
    return np.concatenate([np.column_stack((np.roll(q, 1, axis=0), q, np.full(len(q), R))) for q in ends])


def _box_rows(outlines):
    """Rows x0, y0, x1, y1, gap for [(rings, the first the outer one; gap)]."""
    return np.array([(*np.min(rings[0], axis=0), *np.max(rings[0], axis=0), gap) for rings, gap in outlines],
                    dtype=np.float64).reshape(-1, 5)


def _classes_over(nc, guard_base):
    """The class clearances of `nc` that say anything to a pour kept
    `guard_base` from everything: each is only ever read as the larger of
    the two. What a rule sets (_Asked) is read as it is."""
    over = {k: v for k, v in nc.items() if v > guard_base}
    return _Asked(over, nc.rules, nc.at) if isinstance(nc, _Asked) else over


def _above_gap(o, guard_base, nc):
    return copper_gap(nc, max(guard_base, getattr(o, 'clearance', None) or 0.0), o.net_id, 'zone')


def _above_rings(o):
    return [list(o.polygon)] + [list(h) for h in
                                (getattr(o, 'holes', None) or ())
                                if len(h) >= 3]


def _pours_above(pcb_data, zone, guard_base, nc, box, far):
    """What `zone` gives way to of the pours above it, as the board holds
    their fill now: a `_PourAbove` each, the teardrops as one; those whose outline, the gap and `far` wider, does not
    come into the `box` of its raster say nothing to it. (Highest first: each higher
    pour's model then finds the pours above it already built, and no chain of
    priorities recurses.)"""
    out, drops, held = [], {}, _copper(pcb_data)
    for o in _higher_pours(pcb_data, zone):
        gap = _above_gap(o, guard_base, nc)
        x0, y0, x1, y1 = held.outline_box(o)
        if (x0 - gap - far > box[2] or x1 + gap + far < box[0] or y0 - gap - far > box[3] or y1 + gap + far < box[1]):
            continue
        rings = _above_rings(o)
        if getattr(o, 'teardrop', False):
            drops[gap, _rings_sig(rings)] = rings
            continue
        om = get_zone_model(pcb_data, o)
        out.append(_PourAbove(o.net_id, rings, gap, om and om.cells, kept_fill(pcb_data, o, om, widest=True)))
    return out + ([_Teardrops(drops)] if drops else [])


def _zone_grid(zone, mth):
    """The `Grid` of cells a zone's model is a raster of, or
    None for a zone whose outline has no area (KiCad pours nothing there).

    The cell is half the zone's minimum fill width, held to 0.04-0.08 mm."""
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    if not xs:
        return None
    c = min(0.08, max(0.04, mth / 2.0))
    x0, y0 = min(xs) - c, min(ys) - c
    nx, ny = int((max(xs) - x0) / c) + 2, int((max(ys) - y0) / c) + 2
    return Grid(x0, y0, c, (nx, ny)) if nx > 2 and ny > 2 else None


def box_meets_window(box, i0, i1, j0, j1) -> bool:
    """Whether a component's index box (`ZoneFillModel.label_boxes`) and the
    window ``labels[i0:i1, j0:j1]`` share a cell. A window that does not
    meet the box holds no cell of the component."""
    return box[0] < i1 and box[1] > i0 and box[2] < j1 and box[3] > j0


class _Made:
    """What a default model's labels were made of, and what ZoneFillModel.updated brings it up to the board's copper
    from: `links`, the grown core with the pinches bridged, its small pieces still in it, on the `fine` grid; `free`, where
    fill may lie, and `clip`, what lies inside the zone and the board, on the model's cells; the knock-outs of all but the
    vias and tracks, which are the model's `_copper`; and the numbers and the pours above it was stamped at. `sig` is None
    where the caller's own rules were read and not the board's: such a model is not brought up to anything. Nothing here
    is ever changed: an updated model has one of its own."""
    __slots__ = ('links', 'free', 'clip', 'fine', 'static', 'er', 'rho', 'guard_base', 'nc', 'hc', 'sig', 'above')

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))


class ZoneFillModel:
    """Reached-fill bitmap for one zone (net + layer + outline)."""

    #: How far from an item's copper a fill cell's centre may lie and the fill
    #: still touch it, in cells: a fill cell holds fill to its edge.
    _touch = 0.5
    #: What the labels of a default model were made of (_Made); a conservative
    #: one, and KiCad's own fill, has none.
    _made = None

    def __init__(self, pcb_data, zone, net_clearances=None,
                 conservative=False, hole_clearance=None, thermals=False):
        """``thermals`` (for a conservative model): a pad the zone joins by
        thermal spokes stands in the ring KiCad clears round it, the zone's
        thermal gap wide -- which can cut the pour in two beside the pad -- and
        joins the pieces its spokes surely reach (`pad_pieces`). Without it
        such a pad is taken for part of the fill."""
        self.ok = False
        self.conservative = bool(conservative)
        net_id = zone.net_id
        layer = zone.layer
        # Per-net class clearances (#483 item 5). Explicit arg wins (tests /
        # one-off probes); otherwise the board-level map. Absent net => 0.0,
        # i.e. inert -- net_clearance_map_by_id records only NON-Default
        # classes, and the Default class is already inside `zc`.
        _nc = net_clearances if net_clearances is not None \
            else zone_net_clearances(pcb_data, zone)
        zc = zone.clearance if zone.clearance is not None \
            else defaults.PLANE_ZONE_CLEARANCE
        mth = zone.min_thickness if zone.min_thickness is not None \
            else defaults.PLANE_MIN_THICKNESS
        if not self._place(_zone_grid(zone, mth)):
            return
        cells, cell = self.cells, self.cell
        # CONSERVATIVE mode (#1581): every keep-out grows by `_cm` and the
        # opening is skipped, so a free cell is a CORE cell -- its centre at
        # least (clearance + min_thickness/2 + cell/2) from every foreign
        # edge, the zone outline and the board edge. Every point of the
        # segment between two 4-adjacent core centres then lies at least
        # (clearance + min_thickness/2) from foreign copper, so KiCad's
        # deflate-then-inflate fill holds a min_thickness-wide strip along
        # it: a core path IS fill KiCad pours, whatever the channel's angle.
        # The slack covers KiCad's arc approximation.
        _cm = (mth / 2.0 + cell / 2.0 + 0.01) if self.conservative else 0.0
        # HOLE clearance (#1608): KiCad's filler keeps the fill
        # max(clearance, hole clearance) from every foreign drill -- a via's,
        # a plated pad's and an NPTH's -- at the rule the board declares,
        # else pcbnew's factory 0.25 (kicad_fill_hole_clearance; probed on
        # 10.0.3). An explicit `hole_clearance` overrides the board's rule.
        _hc = float(kicad_fill_hole_clearance(pcb_data)
                    if hole_clearance is None else (hole_clearance or 0.0))
        # Two rasters are made of the same knock-outs (#1608). `free`: the cell
        # centre is at least the clearance from every foreign edge and inside
        # the outline -- where fill may lie. The core: at least clearance +
        # min_thickness/2 -- KiCad's DEFLATED fill, the erosion half of its
        # min-thickness opening, computed exactly at each of its sample points
        # (half a cell apart) from the same distances rather than by a raster
        # structuring element. The old raster opening (1-cell plus at
        # min_thickness 0.1) passed a 45-degree channel down to ~0.08 mm and
        # missed axis-aligned ones up to ~0.14 mm. The deflate stops 0.5 um
        # short of min_thickness/2: KiCad 10.0.3 keeps a neck 1 um under
        # min_thickness and drops one 2 um under. A conservative model has
        # no separate core: its `free` already is one.
        _er = 0.0 if self.conservative else max(0.0, mth / 2.0 - 0.0005)
        # Whether a piece too small for KiCad to pour could hold anything.
        _judge = 2.0 * mth > _SMALLEST_ITEM + 1e-9
        # Every knock-out is stamped at KiCad's real pairwise rule
        # (#483 item 5 / audit H2), mirroring _neck_plane_segments'
        # _pair_clearance: max(zc, class(zone net), class(foreign net),
        # pad override). `guard_base` is the zone's own side of every pair;
        # two live per-object terms:
        #   - pad local override (#326): a 0.8mm fiducial keep-clear stamped
        #     at a flat 0.2 zc over-credits fill the refill carves away.
        #   - foreign NET CLASS: on honor-classes chains (no --clearance
        #     ceiling) a foreign net with a LOOSER class carves more than the
        #     zone clearance alone, so the model predicted fill KiCad does not
        #     produce. Inert on clamped chains, where the ceiling caps the map.
        guard_base = max(zc, _nc.get(net_id, 0.0))
        # The core is sampled `sub` times finer than the fill grid: a channel
        # a little wider than min_thickness holds core only in a strip
        # narrower than a cell, which a grid of cell spacing can miss.
        sub = 1 if self.conservative else _CORE_SUB
        fine = Grid(self.x0, self.y0, cell / sub, (self.nx * sub, self.ny * sub))
        fc = fine.step
        # The copper this model is stamped from is kept (_Copper), so a cached
        # model can tell whether the board's has moved on (_model_is_current).
        # A small pour is carved by what comes near it alone.
        self._copper = _copper(pcb_data)
        _reach = _knock_reach(guard_base, _nc, _hc) + _cm + _er
        box = self._extent()
        moving = _foreign_knocks(*self._copper.near(net_id, layer, box, _reach),
                                 guard_base, _nc, _hc, _cm)
        hole_rule = _hc
        from kicad_parser import pad_zone_connection
        stamps, _spoked = _Stamps(), []
        for p in self._copper.pads_near(pcb_data, box, _reach):
            own = pad_zone_connection(p, zone) if p.net_id == net_id else None
            if own in ('solid', 'thermal'):
                if own == 'thermal' and thermals and self.conservative \
                        and (layer in p.layers or '*.Cu' in p.layers):
                    _spoked.append(p)
                continue
            is_th = p.drill and p.drill > 0
            on_layer = (layer in p.layers or '*.Cu' in p.layers)
            if not is_th and not on_layer:
                continue
            _hc = hole_gap(_nc, hole_rule, p) if is_th else hole_rule
            if own is not None:
                # Own pad with zone connection NONE (a solder jumper's
                # GND half): KiCad's filler knocks it out like foreign
                # copper, at max(zone clearance, physical_clearance rule)
                # -- the zone's own clearance here, no class pairing.
                guard = zc
            else:
                # Per-pad clearance override (#326): KiCad's filler (and
                # its hole_clearance rule) honors it, so stamp this pad at
                # max(zc, class pair, override).
                # A clearance rule that binds the two is all there is to
                # KiCad, but for the pad's own.
                guard = pad_gap(_nc, guard_base, p)
            if p.pad_type == 'np_thru_hole':
                # KiCad (probed on 10.0.3): an NPTH's hole is kept the
                # HOLE clearance away, not the zone clearance -- declared
                # 0 pours to the hole wall -- and only an NPTH whose
                # pad is larger than its drill flashes copper, kept the
                # clearance away like any pad.
                stamps.hole(p, _hc + _cm)
                if _npth_flashes(p):
                    stamps.pad(p, guard + _cm)
                continue
            if is_th and not on_layer:
                # a plated hole with no pad on this layer
                stamps.hole(p, max(_hc, guard) + _cm)
                continue
            if is_th and p.net_id != net_id and _hc > 0:
                stamps.hole(p, _hc + _cm)
            stamps.pad(p, guard + _cm)

        _hc = hole_rule

        # HIGHER-PRIORITY POURS of other nets on this layer. KiCad fills them
        # first, removes their isolated islands, and this zone then gives way
        # to the fill they KEEP, at the pair's clearance -- to their fill, not
        # their outlines: measured on pcbnew 10.0.6, a lower pour fills inside
        # a higher pour's outline wherever that pour keeps no fill (its
        # removed islands too) and never on fill it keeps. Unmodelled, a
        # zone's fill ran straight through a higher pour's copper and joined
        # pieces KiCad leaves apart: a pocket of a board-wide pour, fenced by
        # a foreign track on one side and a higher-priority island of another
        # net on the other, read as the plane, so the route step skipped its
        # net as complete and the net shipped open. A higher pour's fill is
        # read off its own model as the board holds it when this one is built
        # (get_zone_model); this zone's own later copper only takes fill away
        # from that pour, so a model kept across it gives way to more than
        # KiCad does, never less.
        _above = _pours_above(pcb_data, zone, guard_base, _nc, box, _er + _cm + 2.0 * cell)

        # NOT MODELLED HERE: neighbour-zone pullback between pours of the SAME
        # priority (#483 item 6). KiCad's filler also keeps zone-to-zone
        # clearance, so a sibling pour on the same layer pushes this fill back
        # from their shared boundary. That is real, but it was MEASURED AT
        # SCALE AND REJECTED (#483 closed):
        # a full trigger-set wave on a deterministic grader (equal-priority
        # UUID ambiguity fixed in 9e6c48c; A/A gate flat first) improved 3
        # boards, regressed 3 and left 2 neutral, aggregate incomplete +2 /
        # DRC +5 / connection-width -1, with per-board deltas from -91 to
        # +366 segments. Correct in principle, but every board it touches
        # becomes a coin flip for no aggregate gain. Code preserved on
        # branches plane-483-fill-fidelity and item6-wave; the test in
        # tests/test_fill_model_netclass_483.py pins the current "a sibling
        # pour does not carve" contract, so landing it must flip that
        # deliberately.

        # Copperpour keep-out areas (#477): KiCad's filler subtracts rule
        # areas marked (copperpour not_allowed) from the fill, so a keep-out
        # crossing a plane splits it into real islands (mokya's antenna
        # keep-outs cut the In1 GND plane) -- invisible here before this
        # stamp, so region repair never saw the splits and only the
        # kicad-oracle caught the resulting opens. Block cells whose center
        # falls inside such an area on this layer (even-odd over outline +
        # holes, KiCad's rule). No clearance term: fill lawfully touches a
        # keep-out edge, and the min-thickness opening handles the boundary
        # rim: its edges knock out at 0, `_cm` for a conservative model.
        for ko in (getattr(pcb_data.board_info, 'keepouts', None) or []):
            if ko.get('copper_pour_allowed', True):
                continue
            kls = ko.get('layers') or set()
            # #369 A5 layer tokens: literal name, '*.Cu', 'F&B.Cu'/'F&B';
            # an empty list means every layer.
            if kls and layer not in kls and '*.Cu' not in kls and \
                    not (layer in ('F.Cu', 'B.Cu') and
                         ({'F&B.Cu', 'F&B'} & kls)):
                continue
            rings = [ko.get('polygon') or []] + list(ko.get('holes') or [])
            rings = [r for r in rings if len(r) >= 3]
            if not rings:
                continue
            stamps.cuts.append(rings)
            for r in rings:
                stamps.ring(r, _cm)

        # Every Edge.Cuts item below is kept at KiCad's edge gap: the
        # filler knocks each one out at that gap before the min-thickness
        # opening, so a strip between the edge and a pad that is thinner than
        # min_thickness pours nothing. The gap is the edge clearance ALONE
        # (#1643, probed on kicad-cli 10.0.6): the board's rule, or the
        # .kicad_dru edge_clearance rule binding this zone on this layer --
        # never the zone's, its class's or a clearance rule's value, and
        # measured from the edge line's centre whatever its width.
        guard = zone_edge_gap(pcb_data, net_id, layer) + _cm

        # Board OUTLINE (#1564): KiCad clips the fill to the board outline,
        # but the model clipped only to the zone polygon. A plane drawn as
        # the board's bounding box (route_planes does exactly that) overhangs
        # every notch of a non-rectangular board, and the model filled the
        # notches and the edge band: on one keyboard it joined a 106 mm^2
        # island to the main flood around a stepped edge, over two resistor
        # pads that KiCad's fill does not pass, so the GND split was never
        # repaired. A plain rectangle has no outline ring; its bounds are
        # the ring (rect_ring).
        from check_drc import board_edge_geometry
        _outers = board_edge_geometry(pcb_data.board_info, rect_ring=True)[1]
        for _o in _outers or ():
            stamps.ring(_o, guard)

        # Board CUTOUTS (crkbd class, #490): KiCad's filler pulls fill out
        # of Edge.Cuts openings and keeps clearance from their rings, but the
        # model only clipped to the ZONE polygon -- fill was predicted
        # straight through crkbd's 72 key-switch holes, and the fill-aware
        # via preference steered taps onto the phantom. Stamp each cutout as
        # a keep-out at the edge gap. NOTE: only safe now that
        # the obstacle-map cutout bands are honest (the a4e2ef6 cache-key
        # fix); over broken maps, honest fill = more fragmentation = more
        # repair copper through exactly the unguarded channels.
        for _cut in (getattr(pcb_data.board_info, 'board_cutouts', None)
                     or []):
            if len(_cut) >= 3:
                stamps.poly(_cut, guard)

        # Milled INNER contours (#505): Edge.Cuts geometry that is not a hole
        # and not an outer ring -- a pad-containing inner outline reclassified
        # by drop_pad_containing_cutouts. KiCad mills along the line, so the
        # pour pulls back from BOTH sides of it; but the interior is board (it
        # encloses pads by definition), so this is a BAND, never the even-odd
        # fill a real opening gets. Without it the model
        # predicts pour straight across the mill line -- on crkbd, across the
        # gap between the two keyboard halves -- and the fill-aware via
        # preference then steers plane taps onto copper that fab removes.
        for _ec in (getattr(pcb_data.board_info, 'board_edge_contours', None)
                    or []):
            if len(_ec) >= 3:
                stamps.ring(_ec, guard)

        # Outline clip, even-odd over the
        # outline AND its cut-outs (Zone.holes): KiCad never fills a hole.
        # KiCad deflates the fill at the zone's own outline and cut-outs
        # too: a conservative model keeps its `_cm` inside them, the
        # default model's core its `_er` (at 0 they leave `free` alone).
        outline = [zone.polygon] + list(getattr(zone, 'holes', None) or ())
        for _r in outline:
            if len(_r) >= 3:
                stamps.ring(_r, _cm)
        clip = cells.inside(outline)
        if _outers:
            clip &= cells.inside(*[[_o] for _o in _outers])
        clip -= cells.inside(*stamps.cuts)
        static = stamps.knocks().reaching(box, _er + _PINCH_REACH)
        moving = moving.reaching(box, _er + _PINCH_REACH)

        # Label the fill into components. Two items are fill-connected iff
        # they touch the SAME component -- the whole parity fix. (No
        # anchor/flood step: seeding from the net's own copper is circular --
        # an isolated via's island contains the via.)
        if self.conservative:
            # `free` is already the core, 4-connected
            free = clip - (static + moving).on(cells)
            for a in _above:
                free -= a.given(cells, _cm)
            # The rings round the pads joined by spokes, last: a spoke lies
            # across its pad's ring, and only foreign copper stops it.
            _was, rings = free, _Stamps()
            for p in _spoked:
                rings.pad(p, thermal_relief(p, zone)[0] + _cm)
            if _spoked:
                free = free - rings.knocks().on(cells) - cells.inside(*rings.cuts)
            self.labels, self._n = free.pieces(False)
            if _judge:
                small = self._too_small(self.labels, self._n, int(math.ceil(mth / cell - 1e-9)))
                self.labels = self.labels.renumbered(np.where(small, 0, np.arange(self._n + 1)))
            if _spoked:
                self._spokes = {id(p): self._spoke_pieces(p, *thermal_relief(p, zone), mth, _was)
                                for p in _spoked}
            self.ok = True
            return
        # Min-thickness OPENING (KiCad parity, #1608): KiCad's fill is the
        # core inflated by min_thickness/2, i.e. a union of discs of that
        # radius centred on the core, and two discs touch iff their centres
        # are within min_thickness. So two core cells are joined when they
        # are 8-adjacent (a diagonal step is cell*sqrt(2) <= min_thickness at
        # the model's cell = min_thickness/2; a coarser cell falls back to
        # 4-adjacency), and every join the labelling makes is one KiCad's
        # fill makes. A channel only slightly wider than min_thickness can
        # still hold no core cell centre (a missed join, never a false one).
        # The inflate joins two pieces of deflated fill whose discs overlap,
        # i.e. whose points are within 2 * deflate: the core grown by
        # (deflate - half a sample diagonal) touches 8-adjacently only then,
        # so the labelling of the grown core makes only joins KiCad makes.
        # Without room for that (a min_thickness under ~0.07) the core is
        # labelled as it is.
        rho = _er - fc * math.sqrt(2.0) / 2.0
        self._eight = rho > 0 or fc * math.sqrt(2.0) <= 2.0 * _er + 1e-9
        self._sub = sub
        self._min_cells = mth / cell
        # The inflate half: the core grown by the deflate, short of
        # half a sample's diagonal, is KiCad's fill already; each fill
        # cell within _FILL_SLACK of it carries its label too, so a query at an
        # item's edge still finds the fill lapping it. (It was half the minimum
        # width once more: at a minimum of 2 mm the fill reached 1 mm past
        # KiCad's, and a via standing out there read as on the plane.) A free
        # cell no core cell reaches is a sliver KiCad's opening removes.
        self._spread = min((mth / 2.0) / cell + 0.5, _FILL_SLACK)
        # The pieces KiCad pours nothing of (_too_small): the grown core's
        # that many samples across or more are kept, each as much wider than
        # its core as the core was grown. A core is as wide as its outermost
        # samples lie apart, or up to two steps wider: one that may be too small
        # goes. None = none is looked for.
        self._small = (int(math.ceil(mth / fc - 1e-9)) + 1
                       + 2 * (int(math.floor(rho / fc)) if rho > 0 else 0)
                       ) if _judge else None
        made = _Made(clip=clip, fine=fine, static=static, er=_er, rho=rho, above=_above, guard_base=guard_base, hc=_hc,
                     nc=_classes_over(_nc, guard_base))
        # A model the board's own rules were read for can be brought up to
        # later copper in place of a rebuild (updated).
        if net_clearances is None and hole_clearance is None:
            made.sig = _static_sig(pcb_data, zone)
        self._lay(made, moving)
        self.ok = True

    def _place(self, grid):
        """Take `grid` for this model's cells; False for none."""
        if grid is None:
            return False
        self.cells = grid
        self.x0, self.y0, self.cell = grid.x0, grid.y0, grid.step
        self.nx, self.ny = grid.shape
        return True

    def _extent(self):
        """(x0, y0, x1, y1) of the raster."""
        return self.x0, self.y0, self.x0 + self.nx * self.cell, self.y0 + self.ny * self.cell

    def _lay(self, made, moving, where=None):
        """Make `made`'s rasters from its knock-outs and the foreign vias' and tracks' `moving`, and the labels of them.
        `where`, a raster of cells: only there, from the knock-outs that say anything to it; the rest is as `made` has it.

        The rasters are an AND of knock-outs, each a function of its own
        geometry and the cell's coordinates alone, so any part of them made
        again comes out as a fresh build makes it, and the dilation and the
        pinches are local too. Only the labels are of the whole."""
        knocks = made.static + moving
        cells, fine, sub = self.cells, made.fine, self._sub
        clip = made.clip
        if where is not None:
            # (the core as far round it as it is grown; and every knock-out that reaches so far, or that a pinch whose line
            # comes in is solved from: its point lies within _PINCH_REACH of the part, and within its two discs' radii, and
            # the band, of their centres; and what bounds it lies within its own reach of the point)
            clip = clip & where.grown(math.ceil(max(made.rho, 0.0) / cells.step) + 1)
            knocks = knocks.where(where.meets(knocks.cells_near(cells, made.er + max(
                made.rho + 2.0 * cells.step, 2.0 * _PINCH_REACH + _PINCH_BAND + _KICAD_ARC_SURPLUS + 2.0 * cells.step))))
        core = clip.finer(sub) - knocks.on(fine, made.er)
        for a in made.above:
            core -= a.given(fine, made.er)
        links = core.grown(made.rho / fine.step) if made.rho > 0 else core
        links |= _round_pinches(knocks, made.clip, cells, fine, made.er)
        # (a pinch the bridge joins never runs through a higher pour's fill)
        for a in made.above:
            links -= a.given(fine, 0.0)
        free = clip - knocks.on(cells)
        for a in made.above:
            free -= a.given(cells, 0.0)
        if where is not None:
            there = where.finer(sub)
            links = (made.links - there) | (links & there)
            free = (made.free - where) | (free & where)
        made.links, made.free = links, free
        self._made = made
        self._number(links, free, self._beside(made.above, fine.step, made.er))

    def _number(self, links, free, beside):
        """Set `labels`, and how many there are, from the grown core `links` and the cells `free` for fill."""
        core, n = links.pieces(self._eight)
        if self._small:
            small = self._too_small(core, n, self._small, beside)
            if small.any():
                core = core.renumbered(np.where(small, 0, np.cumsum(~small) - 1))
                n -= int(np.count_nonzero(small))
        # (a fill cell carries the largest label among its samples)
        self.labels, self._n = core.coarser(self._sub).grown(self._spread) & free, n

    @staticmethod
    def _too_small(pieces, n, most, beside=()):
        """Which of the pieces 1..n of the raster `pieces` span fewer than `most` cells along
        both axes: a mask by number. KiCad pours nothing of a piece of its DEFLATED
        fill that is under one minimum width across along x and along y both
        (zone_filler.cpp: "at least 2X min-thickness on one axis"), before it
        inflates what is left. `beside`, rows (i0, i1, j0, j1): windows no piece is judged in (_beside)."""
        box = pieces.boxes(n)
        small = (box[:, 1] - box[:, 0] < most) & (box[:, 3] - box[:, 2] < most)
        small[0] = False
        if len(beside):
            i0, i1, j0, j1 = box[small].T[:, :, None]
            small[small] = ~((i0 < beside[:, 1]) & (i1 > beside[:, 0]) & (j0 < beside[:, 3]) & (j1 > beside[:, 2])).any(axis=1)
        return small

    def _beside(self, above, fc, er):
        """The windows of the core's samples where a pour this one gives way to
        may bound its pieces: the boxes of those pours' outlines, a gap wider.
        A small piece is not judged there. How far such a pour's fill reaches is
        known to a cell only, and KiCad cuts it out of a fill already opened
        once and joins what is near before it looks at the size again."""
        if not above or not self._small:
            return np.zeros((0, 4), dtype=np.int64)
        x0, y0, x1, y1, gap = np.concatenate([a.extent() for a in above]).T
        R = gap + er + 2.0 * fc
        return np.column_stack((np.floor((x0 - R - self.x0) / fc), np.ceil((x1 + R - self.x0) / fc),
                                np.floor((y0 - R - self.y0) / fc), np.ceil((y1 + R - self.y0) / fc))).astype(np.int64)

    # -- bringing a model up to later copper ---------------------------------

    def can_update(self, pcb_data, zone) -> bool:
        """Whether this model can be brought to `pcb_data`'s copper at all: it
        was stamped at the board's own rules, and everything it was stamped from besides
        the foreign vias and tracks and the pours above it is what `zone` on
        `pcb_data` reads now."""
        made = self._made
        if made is None or made.sig is None:
            return False
        nc = zone_net_clearances(pcb_data, zone)
        guard = max(zone.clearance if zone.clearance is not None
                    else defaults.PLANE_ZONE_CLEARANCE,
                    nc.get(zone.net_id, 0.0))
        return (float(kicad_fill_hole_clearance(pcb_data)) == made.hc
                and guard == made.guard_base
                and _classes_over(nc, guard) == made.nc
                and _static_sig(pcb_data, zone) == made.sig)

    def updated(self, pcb_data, zone):
        """A model of `zone` for the copper `pcb_data` holds now, made from
        this one: the state a fresh build has, run for run, for the
        cost of what the changed vias and tracks reach. It is a new one, and this
        one stays what it is. None when this model cannot be brought up to the
        board and the caller builds one."""
        if not self.can_update(pcb_data, zone):
            return None
        was, now, box = self._made, _copper(pcb_data), self._extent()
        er = was.er
        # The pours above, each against itself as it was, by what it is; one
        # that is new or gone counts with all it fills. Their boxes grow by the
        # deflate and the dilation.
        above = _pours_above(pcb_data, zone, was.guard_base, was.nc, box, er + 2.0 * self.cell)
        before = {}
        for a in was.above:
            before.setdefault(a.sig, []).append(a)
        moved = []
        for q, a in enumerate(above):
            old = before[a.sig].pop(0) if before.get(a.sig) else None
            boxes = a.changed(old)
            if not len(boxes) and old is not None:
                above[q] = old                  # (as it was, and what it asks for of the grids is known)
            moved.append(boxes)
        moved = np.concatenate(moved + [a.changed(None) for rest in before.values() for a in rest] + [np.zeros((0, 5))])
        far = (moved[:, 4] + er + max(was.rho, 0.0) + 2.0 * was.fine.step)[:, None]
        reached = [np.hstack((moved[:, :2] - far, moved[:, 2:4] + far))]         # (boxes, mm: what may have changed lies in one)

        def knocks(rows, nets):
            return _foreign_knocks(rows, nets, was.guard_base, was.nc, was.hc).reaching(box, er + _PINCH_REACH)
        gone, new = (knocks(*_copper_rows([k for k in geos if k[-1] != zone.net_id])) for geos in now.diff(self._copper, zone.layer))
        m = copy.copy(self)
        made = m._made = copy.copy(was)
        m._copper, made.above = now, above
        if not (len(gone) or len(new) or len(moved)):
            return m            # (nothing that changed reaches this pour: its fill is as it was)
        for memo in ('_kept_memo', '_largest_memo', '_label_boxes_memo'):
            m.__dict__.pop(memo, None)
        moving = knocks(*now.near(zone.net_id, zone.layer, box, _knock_reach(was.guard_base, was.nc, was.hc) + er))
        if len(gone) or len(new):
            reached.append(self._reached(gone + new, was.static + moving + gone, was))
        reached = np.concatenate(reached)
        at = (reached - np.array([self.x0, self.y0] * 2)) / self.cell
        i0, j0, i1, j1 = np.concatenate((np.floor(at[:, :2]), np.ceil(at[:, 2:])), axis=1).astype(np.int64).T
        m._lay(made, moving, Runs.of_boxes((self.nx, self.ny), np.column_stack((i0, i1, j0, j1))))
        return m

    @staticmethod
    def _reached(changed, knocks, made):
        """The boxes, rows x0, y0, x1, y1, the knock-outs `changed` can change something in, `knocks` being all there are and
        were: those its own stamp reaches (deflated, then dilated), or the line of a
        pinch it is a disc of, a piece between the discs of, or near
        enough to bound."""
        er, fc = made.er, made.fine.step
        p = changed.pieces()
        ends = np.concatenate((p[:, :2], p[:, 2:4]))
        # (at a place where several end, a pinch is solved from the largest)
        every = knocks.pieces()
        q = np.concatenate((ends, every[:, :2], every[:, 2:4]))
        _x, _y, R, of = _places(q, np.concatenate((p[:, 4], p[:, 4], every[:, 4], every[:, 4])), 1_000_000)
        largest = np.maximum(R[of[:len(p)]], R[of[len(p):2 * len(p)]])
        far = np.maximum(np.maximum(largest + _KICAD_ARC_SURPLUS + _PINCH_BAND, p[:, 4] + _PINCH_REACH) + _PINCH_REACH,
                         p[:, 4] + max(made.rho, 0.0)) + er + 3.0 * fc
        return np.column_stack((np.minimum(p[:, 0], p[:, 2]) - far, np.minimum(p[:, 1], p[:, 3]) - far,
                                np.maximum(p[:, 0], p[:, 2]) + far, np.maximum(p[:, 1], p[:, 3]) + far))

    # -- what is asked of it ---------------------------------------------------

    def largest_component(self) -> int:
        """Label id of the biggest fill component (the plane proper); 0 if none."""
        if not self.ok or self._n == 0:
            return 0
        # Asked per graded net: kept for the labels it was counted on.
        memo = getattr(self, '_largest_memo', None)
        if memo is None:
            memo = self._largest_memo = int(self.labels.sizes(self._n).argmax())
        return memo

    def label_boxes(self):
        """{label: (i0, i1, j0, j1)}: the index box (half-open) of each fill
        component in `labels`, or None where nothing is filled. A reader that scans a window for one component's
        cells can skip the windows that miss its box: they hold none. Kept
        for the labels it was read from, like `largest_component`."""
        if not self.ok or self._n == 0:
            return None
        memo = getattr(self, '_label_boxes_memo', None)
        if memo is None:
            memo = self._label_boxes_memo = {k: tuple(b) for k, b in enumerate(self.labels.boxes(self._n).tolist()) if k and b[1]}
        return memo

    def label_set(self):
        """The fill components in `labels`, a set of their labels."""
        return set(self.labels.values().tolist()) if self.ok else set()

    def query_component(self, x, y, size: float = 0.0) -> Optional[int]:
        """Fill component id at (x, y): >0 = a component, 0 = no fill there,
        None = outside this model's coverage (caller falls back). `size`
        widens the probe: a round item of that diameter touches a component if
        any cell within size/2 (and `_touch`) carries its label -- a via barrel
        whose CENTER cell is eroded still touches the fill that laps its edge;
        the nearest such cell answers. A CONSERVATIVE model ignores
        `size` and answers for the point's own cell: the nearest labelled
        cell in a widened window may be a component across a wall from the
        point."""
        if not self.ok:
            return None
        i = int((x - self.x0) / self.cell)
        j = int((y - self.y0) / self.cell)
        if not (0 <= i < self.nx and 0 <= j < self.ny):
            return None
        if getattr(self, 'conservative', False):
            size = 0.0
        far = size / 2.0 + self._touch * self.cell
        r = int(math.ceil(far / self.cell + 0.5)) if size > 0 else 0
        own = self.labels.at(i, j)
        if r == 0 or own:
            return own          # a labelled cell is its own nearest
        i0, i1 = max(0, i - r), min(self.nx, i + r + 1)
        j0, j1 = max(0, j - r), min(self.ny, j + r + 1)
        win = self.labels[i0:i1, j0:j1]
        ii, jj = np.nonzero(win)
        if ii.size == 0:
            return 0
        # (the window's corners lie half as far again as its sides: 0.28 mm
        # past the rim of a 0.8 mm via, with a gap of bare board between)
        on = ((self.x0 + (ii + i0 + 0.5) * self.cell - x) ** 2
              + (self.y0 + (jj + j0 + 0.5) * self.cell - y) ** 2 <= far * far)
        if not on.any():
            return 0
        ii, jj = ii[on], jj[on]
        # the nearest labelled cell wins, ties to the smallest label
        # (deterministic). It used to be the smallest label in the window
        # (#1608): a pad in a pocket walled off from the flood took the
        # flood's label whenever the flood came within the window.
        d2 = (ii + i0 - i) ** 2 + (jj + j0 - j) ** 2
        near = d2 == d2.min()
        return int(win[ii[near], jj[near]].min())

    def _spoke_pieces(self, pad, gap, width, angle, mth, clear) -> Tuple[int, ...]:
        """The pieces of fill the thermal spokes of `pad` reach. KiCad lays
        four from the pad's middle, square to one another, the first at `angle`
        degrees from the pad's own axis, and keeps each whose end stands in
        fill (zone_filler.cpp, buildThermalSpokes); none is laid narrower than
        the minimum width, nor wider than the pad. The end lies half the
        minimum width past the ring: up to KiCad 10.0.9 past the box round it,
        in the version after along its outline. The two differ on slanted
        spokes of a pad that is not round, and there both must stand in one
        piece. No foreign copper may lie in the way (`clear`: the core before
        the rings). A pad of its own outline counts none."""
        if min(width, pad.size_x, pad.size_y) < mth - 1e-9 or getattr(pad, 'polygons', None):
            return ()
        px, py, hx, hy = pad.global_x, pad.global_y, pad.size_x / 2.0, pad.size_y / 2.0
        tilt = math.radians(getattr(pad, 'rect_rotation', 0.0) or 0.0)
        r = min(hx, hy) if pad.shape in ('circle', 'oval') else 0.0
        geom = ('r', px, py, hx - r, hy - r, math.cos(tilt), math.sin(tilt))
        # (a cell past the end: a core cell there holds the end in its fill)
        past, step = mth / 2.0 + self.cell + 0.01, self.cell / 2.0
        along = np.arange(0.0, 2.0 * (hx + hy + gap + past) + step, step)
        got = set()
        for k in range(4):
            # (the board's y axis points down: a pad turned by +a in KiCad has its axis at -a)
            a = math.radians(angle + 90.0 * k - (getattr(pad, 'rotation', 0.0) or 0.0))
            X, Y = px + along * math.cos(a), py + along * math.sin(a)
            off = np.sqrt(_geom_d2(geom, X, Y)) - r
            ends = [along[int(np.argmax(off >= gap + 0.005))] + past]
            if pad.shape != 'circle':
                c, s = abs(math.cos(a - tilt)), abs(math.sin(a - tilt))
                ends.append(min((half + gap + 0.005 + mth / 2.0) / x if x > 1e-9 else math.inf
                                for half, x in ((hx, c), (hy, s))) + past - mth / 2.0)
            at = [int(math.ceil(e / step)) for e in ends]
            n = slice(int(np.argmax(off > 0)), max(at) + 1)
            if max(at) >= len(along):
                continue
            I = np.floor((X[n] - self.x0) / self.cell).astype(int)
            J = np.floor((Y[n] - self.y0) / self.cell).astype(int)
            if I.min() < 0 or J.min() < 0 or I.max() >= self.nx or J.max() >= self.ny or not clear[I, J].all():
                continue
            pieces = {int(self.labels[I[e - n.start], J[e - n.start]]) for e in at}
            if len(pieces) == 1:
                got |= pieces
        return tuple(sorted(got - {0}))

    def pad_pieces(self, pad) -> Optional[Tuple[int, ...]]:
        """Every piece of the fill `pad` joins: the one it stands on or touches
        (`query_pad`), or those its thermal spokes reach, where the model reads
        them (`thermals`). None = outside this model's coverage."""
        got = getattr(self, '_spokes', {}).get(id(pad))
        if got is not None:
            return got
        c = self.query_pad(pad)
        return None if c is None else (c,) if c else ()

    def query_pad(self, pad) -> Optional[int]:
        """`query_component` of a pad: the component its centre stands on, else
        the one nearest to its COPPER, whatever its shape. KiCad joins a pad to
        the pour wherever the two touch, and the pour may reach no more of a
        long pad than its end."""
        own = self.query_component(pad.global_x, pad.global_y)
        if own is None or own or getattr(self, 'conservative', False):
            return own
        far = self._touch * self.cell
        polys = [r for r in getattr(pad, 'polygons', None) or ()
                 if len(r) >= 3]
        if polys:
            xs = [q[0] for r in polys for q in r]
            ys = [q[1] for r in polys for q in r]
            box = min(xs), min(ys), max(xs), max(ys)
        else:
            h = math.hypot(pad.size_x, pad.size_y) / 2.0
            box = (pad.global_x - h, pad.global_y - h,
                   pad.global_x + h, pad.global_y + h)
        i0 = max(0, int((box[0] - far - self.x0) / self.cell))
        i1 = min(self.nx, int((box[2] + far - self.x0) / self.cell) + 1)
        j0 = max(0, int((box[1] - far - self.y0) / self.cell))
        j1 = min(self.ny, int((box[3] + far - self.y0) / self.cell) + 1)
        if i0 >= i1 or j0 >= j1:
            return 0
        ii, jj = np.nonzero(self.labels[i0:i1, j0:j1])
        if ii.size == 0:
            return 0
        X = self.x0 + (ii + i0 + 0.5) * self.cell
        Y = self.y0 + (jj + j0 + 0.5) * self.cell
        if polys:
            d = np.full(X.shape, np.inf)
            for r in polys:
                for k in range(len(r)):
                    np.minimum(d, _geom_d2(('s', *r[k - 1], *r[k], False),
                                           X, Y), out=d)
                from check_connected import points_in_polygon_mask
                d[np.asarray(points_in_polygon_mask(X, Y, r))] = 0.0
            d = np.sqrt(d)
        else:
            from check_drc import pad_corner_radius
            cr = pad_corner_radius(pad)
            a = math.radians(getattr(pad, 'rect_rotation', 0.0) or 0.0)
            d = np.maximum(np.sqrt(_geom_d2(
                ('r', pad.global_x, pad.global_y, pad.size_x / 2.0 - cr,
                 pad.size_y / 2.0 - cr, math.cos(a), math.sin(a)), X, Y))
                - cr, 0.0)
        low = d.min()
        if low > far:
            return 0
        at = d <= low + 1e-9
        return int(self.labels[ii[at] + i0, jj[at] + j0].min())

    def nearest_component_point(self, x, y, comp, max_r_mm):
        """Board coords of the nearest cell carrying label `comp` within
        `max_r_mm` of (x, y). Returns (px, py, dist_mm) or None. Used by the
        fanout near-miss pour-track (#652): find where the plane's main fill
        component actually is, so a ball the fill stops short of can reach it
        with a short track instead of a via."""
        if not self.ok or comp <= 0:
            return None
        i = int((x - self.x0) / self.cell)
        j = int((y - self.y0) / self.cell)
        r = int(math.ceil(max_r_mm / self.cell)) + 1
        i0, i1 = max(0, i - r), min(self.nx, i + r + 1)
        j0, j1 = max(0, j - r), min(self.ny, j + r + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        win = self.labels[i0:i1, j0:j1] == comp
        if not win.any():
            return None
        ii, jj = np.nonzero(win)
        px = self.x0 + (i0 + ii + 0.5) * self.cell
        py = self.y0 + (j0 + jj + 0.5) * self.cell
        d2 = (px - x) ** 2 + (py - y) ** 2
        # rounded before the argmin: a ball at a corner of the fill is
        # EQUALLY near two cells in exact arithmetic, and the last bit of
        # the squared distance otherwise chose its pour-direct stub (the
        # same board shifted in memory tapped the other way, #622 pose
        # gate 2026-09-08); equal stays equal and raster order decides
        k = int(np.round(d2, 9).argmin())
        d = math.sqrt(float(d2[k]))
        if d > max_r_mm:
            return None
        return (float(px[k]), float(py[k]), d)


class IslandFillModel(ZoneFillModel):
    """ZoneFillModel's queries, answered from KiCad's OWN fill of the zone.

    The raster model predicts the fill from the copper; this one is handed
    the fill -- the (net, layer) islands of a KiCad refill
    (`kicad_exact_fill.refill_islands_ex`) -- and labels every cell inside
    island k with k. Each island is one connected polygon (KiCad's fracture
    output), so a corridor thinner than a cell cannot split it the way it
    can split a raster component. Same grid, same `query_component` probe,
    so a grader reading it keeps its own union-find and changes only whose
    fill it believes.

    Own-net pads the fill touches are painted with the island's label: a
    thermal relief's spokes end on the pad's edge, so the pad's centre --
    the point a grader asks about -- lies outside the filled polygon. A pad
    touches when a fill cell's centre is within one cell of its edge, which
    is less than any zone clearance a pad kept apart from the fill has.

    Why it exists: KiCad's filler can pour much less than the copper
    predicts, and no raster model can know it. Measured on KiCad 10.0.0:
    three foreign vias whose knockouts pinch a small pocket of the pour
    (fusb302 at (153.25, 87.85), (153.9, 87.5), (154.1, 87.95); tigard at
    (52.55, 62.85), (53.1, 62.95), (52.8, 63.6)) make the refill pour
    NOTHING for the whole zone, island removal off or on. On fusb302,
    stripped to its outline and pours, the zone pours 1380 mm^2 with any
    one of the three vias removed, with the zone clearance 0.15 or 0.16
    instead of 0.1524, or with min_thickness 0.08 or 0.12 instead of 0.1.
    The raster model fills the plane and grades every pad on it connected.
    """

    #: (a cell is fill here when its centre lies in KiCad's polygon, whose edge
    #: may run on to the far corner of the next one)
    _touch = math.sqrt(2.0)

    def __init__(self, pcb_data, zone, islands):
        self.ok = False
        mth = zone.min_thickness if zone.min_thickness is not None \
            else defaults.PLANE_MIN_THICKNESS
        if not self._place(_zone_grid(zone, mth)):
            return
        x0, y0, cell, nx, ny = self.x0, self.y0, self.cell, self.nx, self.ny
        polys = [q for q in islands or () if len(q) >= 3]
        labels, self._n = self.cells.inside_each(polys), len(polys)
        if polys:
            from net_queries import expand_pad_layers
            from kicad_parser import pad_is_plated_through
            cu = list(getattr(pcb_data.board_info, 'copper_layers', None)
                      or [zone.layer])
            painted = []                # [(i0, i1, j0, j1, label)]: the cells on a pad the fill touches
            for p in (pcb_data.pads_by_net or {}).get(zone.net_id, []) or []:
                if getattr(p, 'pad_type', '') == 'np_thru_hole':
                    continue
                if not (pad_is_plated_through(p)
                        or zone.layer in expand_pad_layers(p.layers or [], cu)):
                    continue
                hx, hy = p.size_x / 2.0, p.size_y / 2.0
                wi0 = max(0, int((p.global_x - hx - cell - x0) / cell))
                wi1 = min(nx, int((p.global_x + hx + cell - x0) / cell) + 1)
                wj0 = max(0, int((p.global_y - hy - cell - y0) / cell))
                wj1 = min(ny, int((p.global_y + hy + cell - y0) / cell) + 1)
                if wi0 >= wi1 or wj0 >= wj1:
                    continue
                # Distance from each cell centre to the pad's rectangle: 0
                # on the pad, a fill cell within one cell of its edge is a
                # spoke (or solid fill) landing on it.
                ex = np.maximum(np.abs(x0 + (np.arange(wi0, wi1) + 0.5) * cell - p.global_x) - hx, 0.0)
                ey = np.maximum(np.abs(y0 + (np.arange(wj0, wj1) + 0.5) * cell - p.global_y) - hy, 0.0)
                win = labels[wi0:wi1, wj0:wj1]
                for i0, i1, j0, j1, k in painted:       # (a pad this one touches)
                    if i0 < wi1 and i1 > wi0 and j0 < wj1 and j1 > wj0:
                        part = win[max(i0 - wi0, 0):i1 - wi0, max(j0 - wj0, 0):j1 - wj0]
                        part[part == 0] = k
                hit = win[(win > 0) & (ex[:, None] ** 2 + ey[None, :] ** 2 <= cell * cell)]
                on_i, on_j = np.flatnonzero(ex == 0.0), np.flatnonzero(ey == 0.0)
                if hit.size and on_i.size and on_j.size:
                    painted.append((wi0 + on_i[0], wi0 + on_i[-1] + 1, wj0 + on_j[0], wj0 + on_j[-1] + 1, int(hit.min())))
            if painted:
                # (where there is no fill; of two pads that lie on each other the first)
                order = np.arange(len(painted), 0, -1)
                pads = Runs.of_boxes((nx, ny), [q[:4] for q in painted], order)
                number = np.zeros(len(painted) + 1, dtype=np.int32)
                number[order] = [q[4] for q in painted]
                labels = labels.with_more((pads - labels.holds()).renumbered(number))
        self.labels = labels
        self.ok = True


def fill_cells(m):
    """The cells of `m` that hold fill, a raster of True and False on its grid."""
    return m.labels.holds()


def piece_distance(m, piece, others):
    """The least distance, in mm, between the centres of a cell of the fill's
    `piece` and one of its pieces `others`: off the
    cells along the rims, where the nearest two always lie. 0.0 where the
    piece or the others hold no cell."""
    from scipy.spatial import cKDTree
    number = np.arange(m._n + 1)

    def rim(pieces):
        return np.column_stack(m.labels.renumbered(np.isin(number, pieces)).rim()).astype(np.float64)
    a, b = rim([piece]), rim(list(others))
    return float(cKDTree(b).query(a)[0].min()) * m.cell if len(a) and len(b) else 0.0


def _closed_round_gaps(m, zone):
    """The gaps between two ROUND knock-outs of `m` that KiCad is sure not to pour, as rows x1, y1, x2, y2 from the edge of
    one to the edge of the other: _round_pinches' own sum, each knock-out taken at its true radius. (KiCad's stands
    up to 5 um further out, as its polygon happens to lie: a gap that hangs on that is not in the list.)"""
    made, r = m._made, m._made.er
    box = m._extent()
    moving = _foreign_knocks(*m._copper.near(zone.net_id, zone.layer, box, _knock_reach(made.guard_base, made.nc, made.hc) + r),
                             made.guard_base, made.nc, made.hc)
    p = (made.static + moving).pieces()
    if len(p) < 2:
        return np.zeros((0, 4))
    x, y, R, _of = _places(np.concatenate((p[:, :2], p[:, 2:4])), np.tile(p[:, 4], 2), 100_000)
    rad = R + r

    def shut(a, b, d):
        along = (d * d + rad[a] ** 2 - rad[b] ** 2) / (2.0 * np.maximum(d, 1e-9))
        # (some ground between the two, and the deflated ground parted there wider than the inflate rejoins)
        on = (d > R[a] + R[b]) & (rad[a] ** 2 - along ** 2 >= r ** 2)
        a, b, d = a[on], b[on], d[on]
        ux, uy = (x[b] - x[a]) / d, (y[b] - y[a]) / d
        return x[a] + ux * R[a], y[a] + uy * R[a], x[b] - ux * R[b], y[b] - uy * R[b]
    got = _near_each_other(x, y, rad, 0.0, shut)
    return np.column_stack(got) if got else np.zeros((0, 4))


def _shut_cells(m, zone):
    """The cells of `m`, a raster of True and False, that lie across a gap KiCad does not pour (_closed_round_gaps): no fill cell on one side
    touches one on the other past them, by an edge or by a corner. None where nothing is known of its gaps."""
    if m._made is None:         # (a conservative model, or KiCad's own fill)
        return None
    x1, y1, x2, y2 = _closed_round_gaps(m, zone).T
    n = np.maximum(np.ceil(4.0 * np.hypot(x2 - x1, y2 - y1) / m.cell), 1).astype(np.int64) + 1
    of = np.repeat(np.arange(n.size), n)
    q = np.arange(of.size) - np.repeat(np.cumsum(n) - n, n)
    i = np.trunc((x1[of] + (x2 - x1)[of] * q / (n[of] - 1) - m.x0) / m.cell).astype(np.int64)
    j = np.trunc((y1[of] + (y2 - y1)[of] * q / (n[of] - 1) - m.y0) / m.cell).astype(np.int64)
    bend = np.flatnonzero((of[1:] == of[:-1]) & (i[1:] != i[:-1]) & (j[1:] != j[:-1]))
    return Runs.of_cells(m.labels.shape, np.concatenate((i, i[bend + 1], i[bend])), np.concatenate((j, j[bend], j[bend + 1])))


def _widest_fill(m):
    """The fill cells of `m`, and every strip of free cells that may be as
    wide as the min-thickness: one whose core falls between the samples is no
    fill to `m` -- a missed join, never a false one -- but KiCad may pour it. A
    strip that wide holds a square of free cells of the min-thickness, at any
    angle; one down to a cell narrower may too, and is counted with it."""
    if m._made is None:         # (a conservative model, or KiCad's own fill)
        return fill_cells(m)
    return fill_cells(m) | m._made.free.squares(max(1, int(m._min_cells + 1e-6)))


def kept_fill(pcb_data, zone, m, widest=False):
    """The fill of `zone` (model `m`, on its grid) that KiCad's filler KEEPS:
    a raster of True and False, or None when the model holds no fill. Kept on the model for
    its net's copper on the layer (_Copper.own): every lower pour on the layer
    asks for it, and the islands that copper touches change only with it
    (_kept_fill).

    `widest`: as a pour BELOW gives way to it. What the model is not sure of
    counts as fill there (_widest_fill): a thread of this pour that KiCad pours
    and the model misses cuts the lower one in two, and a pad on the far side,
    read as on the plane, ships open with nothing left to say so."""
    if m is None or not getattr(m, 'ok', False):
        return None
    own = _copper(pcb_data).own(pcb_data, zone)
    memo = getattr(m, '_kept_memo', None)
    if memo is None or memo[0] != own:
        memo = (own, {})
    if widest in memo[1]:
        return memo[1][widest]
    fill = memo[1][widest] = _kept_fill(pcb_data, zone, m, widest)
    m._kept_memo = memo
    return fill


def _kept_fill(pcb_data, zone, m, widest=False):
    """kept_fill, computed.

    KiCad removes an island of a pour that no item of its net touches
    (island_removal_mode 0, its default; mode 2 keeps one of at least
    island_area_min; mode 1 keeps all), and a model handed KiCad's own fill
    (IslandFillModel) holds only what was kept. Islands are the 8-connected
    pieces of the model's fill CELLS, not its core components: the core
    labelling misses a join at a pinch (never makes a false one), and an
    island split there would read as two, one of them touching nothing. Read
    this way such a piece is kept whole when KiCad keeps it; an island kept
    wrongly only takes more fill away from a pour below it. An island
    touching another pour of the same net on the layer is kept too. AND WHERE
    EVERY ISLAND of the pour touches nothing, KiCad removes none (measured on
    10.0.6, one piece and two, on one layer and two): a pour over no copper of
    its net stands whole, and the ones below give way to it."""
    fill = _widest_fill(m) if widest else fill_cells(m)
    if not fill.any():
        return None
    # (Pieces either side of a gap of the via field touch by their cells; KiCad's are apart there, and it takes away the
    # one that hangs on nothing else. Read as one, the pour below lost all the ground under it.)
    shut = _shut_cells(m, zone)
    if shut is not None:
        fill = fill - shut
    mode = getattr(zone, 'island_removal_mode', 0) or 0
    if isinstance(m, IslandFillModel) or mode == 1:
        return fill
    lab, n = fill.pieces(True)
    if n == 0:
        return None
    cell, x0, y0, nx, ny = m.cell, m.x0, m.y0, m.nx, m.ny
    boxes = []                          # (x0, y0, x1, y1 of what may touch it)
    nid, layer = zone.net_id, zone.layer
    for p in (getattr(pcb_data, 'pads_by_net', None) or {}).get(nid, ()) or ():
        if getattr(p, 'pad_type', '') == 'np_thru_hole':
            continue
        if not ((getattr(p, 'drill', 0) or 0) > 0
                or layer in (p.layers or ()) or '*.Cu' in (p.layers or ())):
            continue
        r = max(p.size_x, p.size_y) / 2.0
        boxes.append((p.global_x - r, p.global_y - r, p.global_x + r, p.global_y + r))
    from geometry_utils import via_on_layer
    for v in getattr(pcb_data, 'vias', None) or ():
        if v.net_id == nid and via_on_layer(v, layer):
            r = v.size / 2.0
            boxes.append((v.x - r, v.y - r, v.x + r, v.y + r))
    for s in getattr(pcb_data, 'segments', None) or ():
        if s.net_id != nid or s.layer != layer:
            continue
        q = np.arange(max(1, int(math.ceil(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / cell))) + 1)
        px, py = s.start_x + (s.end_x - s.start_x) * q / q[-1], s.start_y + (s.end_y - s.start_y) * q / q[-1]
        r = s.width / 2.0
        boxes.extend(zip((px - r).tolist(), (py - r).tolist(), (px + r).tolist(), (py + r).tolist()))
    touch = Runs((nx, ny))
    if boxes:
        b = np.array(boxes)
        touch = Runs.of_boxes((nx, ny), np.column_stack((
            np.trunc((b[:, 0] - cell - x0) / cell), np.trunc((b[:, 2] + cell - x0) / cell) + 1,
            np.trunc((b[:, 1] - cell - y0) / cell), np.trunc((b[:, 3] + cell - y0) / cell) + 1)))
    others = [o.polygon for o in getattr(pcb_data, 'zones', None) or ()
              if o is not zone and getattr(o, 'net_id', None) == nid
              and getattr(o, 'layer', None) == layer and len(getattr(o, 'polygon', None) or ()) >= 3]
    if others:
        touch |= m.cells.inside(*[[q] for q in others])
    hit = np.zeros(n + 1, dtype=bool)
    hit[(lab & touch).values()] = True
    if not hit.any():
        return fill
    if mode == 2:
        area_min = getattr(zone, 'island_area_min', 0.0) or 0.0
        hit |= lab.sizes(n) * cell * cell >= area_min
    hit[0] = False
    kept = lab.renumbered(hit)
    return kept if kept.any() else None


def own_copper_components(pcb_data, net_id, layer, m):
    """The fill components of `m`, a model of `net_id`'s pour on `layer`,
    that a pad, via or track of the net stands on there: a set of labels. A
    fill cell holds fill to its edge, half a cell from its centre. A pad is
    the rectangle it is, whatever its corners; a custom one its own shape's
    box."""
    if m is None or not getattr(m, 'ok', False) or not m._n:
        return set()
    from geometry_utils import via_on_layer
    r = m.cell / 2.0 + 1e-9             # (a cell exactly half a cell off is touched)
    own = _Stamps()
    for v in getattr(pcb_data, 'vias', None) or ():
        if v.net_id == net_id and via_on_layer(v, layer):
            own.capsule(v.x, v.y, v.x, v.y, v.size / 2.0 + r)
    for s in getattr(pcb_data, 'segments', None) or ():
        if s.net_id == net_id and s.layer == layer:
            own.capsule(s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2.0 + r)
    for p in (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id, ()) or ():
        if getattr(p, 'pad_type', '') == 'np_thru_hole' or not (
                (getattr(p, 'drill', 0) or 0) > 0 or layer in (p.layers or ())
                or '*.Cu' in (p.layers or ())):
            continue
        if p.shape == 'circle':
            own.capsule(p.global_x, p.global_y, p.global_x, p.global_y, max(p.size_x, p.size_y) / 2.0 + r)
            continue
        a = math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0)
        own.box.append((p.global_x, p.global_y, p.size_x / 2.0, p.size_y / 2.0, math.cos(a), math.sin(a), r))
    return set((m.labels & own.knocks().on(m.cells)).values().tolist())


def install_kicad_fill(pcb_data, islands):
    """Make every fill-model reader of `pcb_data` read KiCad's own fill.

    `islands` is `refill_islands_ex`'s {(net name, layer): [polygon, ...]};
    a pour zone whose (net, layer) is absent poured nothing. Each zone's
    model in `pcb_data`'s cache becomes an IslandFillModel, so
    `check_net_connectivity(..., pcb_data=pcb_data)` and everything built on
    it (improvement_gate.grade_nets) grade the pour KiCad ships.

    Returns {(net name, layer): island count} for the zones it installed."""
    cache = getattr(pcb_data, _CACHE_ATTR, None)
    if cache is None:
        cache = {}
        setattr(pcb_data, _CACHE_ATTR, cache)
    out = {}
    for z in getattr(pcb_data, 'zones', None) or []:
        net = (pcb_data.nets or {}).get(z.net_id)
        name = getattr(net, 'name', None)
        if not z.net_id or not name or not z.polygon:
            continue
        polys = (islands or {}).get((name, z.layer), [])
        m = IslandFillModel(pcb_data, z, polys)
        if m.ok:
            cache[(z.net_id, z.layer, id(z))] = m
            out[(name, z.layer)] = len(polys)
    return out


def board_edge_rule(pcb_data) -> float:
    """The copper-to-Edge.Cuts rule KiCad fills this board's zones at: our own
    rule beside the board, which binds every zone and stands before the board's
    own rules (fix_kicad_drc_settings.edge_rule_beside); without one the
    live board's declared `min_copper_edge_clearance` when PCBData was built
    from one (the #1187 channel, `live_rules_provider`, asked now: mid-plan
    the GUI's writeback pins it in pcbnew's memory and the file beside the
    board is still the original, as `kicad_fill_hole_clearance` reads the
    hole rule), else the board file's sibling .kicad_pro, the project KiCad's
    own refill reads: a declared 0 is 0 (KiCad pours to the edge), and a
    project that leaves the key out, or no project at all, is pcbnew's
    factory 0.5 (probed on kicad-cli 10.0.6, #1643). A PCBData with neither
    a source path nor a live board is no KiCad board, and reads 0.0."""
    path = getattr(pcb_data, 'source_path', '') or ''
    from fix_kicad_drc_settings import edge_rule_beside, find_project
    ours = edge_rule_beside(path)
    if ours is not None:
        return ours
    provider = getattr(pcb_data, 'live_rules_provider', None)
    if callable(provider):
        try:
            v = (provider() or {}).get('min_copper_edge_clearance')
        except Exception:                                       # noqa: BLE001
            v = None
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            return max(0.0, float(v))
    if not path:
        return 0.0
    try:
        with open(find_project(path), encoding='utf-8') as fh:
            rules = (((json.load(fh).get('board') or {}).get('design_settings') or {})
                     .get('rules') or {})
    except (OSError, ValueError, AttributeError):
        rules = {}
    v = rules.get('min_copper_edge_clearance')
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        return max(0.0, float(v))
    return KICAD_FACTORY_EDGE_CLEARANCE


#: pcbnew's factory ``m_CopperEdgeClearance``: probed on kicad-cli 10.0.6, a
#: board whose project leaves ``min_copper_edge_clearance`` out (or that has
#: no project) fills 0.5 mm from Edge.Cuts.
KICAD_FACTORY_EDGE_CLEARANCE = 0.5


def zone_edge_gap(pcb_data, net_id, layer, type='zone') -> float:
    """The gap KiCad's filler keeps a zone of `net_id` on `layer` from
    Edge.Cuts (#1643): `board_edge_rule`, replaced by each `.kicad_dru`
    `edge_clearance` rule that binds the zone there, in file order, the last
    winning (a rule below the board's minimum binds too). A rule whose
    condition cannot be decided for a zone may bind, and the larger value is
    taken, so the model never pours where KiCad might not. `type`: 'track' for
    a teardrop, which is one to KiCad's rules."""
    base = board_edge_rule(pcb_data)
    rules = getattr(pcb_data, '_zone_edge_rules', None)
    if rules is None:
        try:
            from design_rules import PadEdgeRules
            rules = PadEdgeRules(pcb_data)
        except Exception:                                       # noqa: BLE001
            rules = False
        try:
            pcb_data._zone_edge_rules = rules
        except Exception:                                       # noqa: BLE001
            pass
    if not rules or not rules.active:
        return base
    return rules.for_zone(net_id, layer, base, type)[1]


def board_net_clearances(pcb_data):
    """The per-net class clearances the board's fill models are stamped at, as
    `set_board_net_clearances` published them; {} where nothing did."""
    return getattr(pcb_data, _NC_ATTR, None) or {}


class _Asked(dict):
    """The class clearances of a board that has clearance rules in its
    `.kicad_dru` ({net_id: mm}, `board_net_clearances`), and what such a rule
    sets between one zone and the copper of another net, kind by kind (a rule
    may bind the tracks and not the pads). KiCad's filler takes a rule that
    binds the pair for all there is: the zone's own clearance and both classes
    count no more, whether it asks more than they do or less. A pad's own
    clearance goes before it. A `hole_clearance` rule takes the place of the
    board's minimum round the holes it binds, in the same way. (Measured on
    kicad-cli 10.0.6.)"""

    def __init__(self, classes, rules, at, more=0.0):
        super().__init__(classes)
        self.rules, self.at, self.more = rules, at, more        # the resolver; the zone as it reads one; a margin over each
        self._held = {}

    def __copy__(self):
        return _Asked(self, self.rules, self.at, self.more)

    def __eq__(self, other):
        return (dict.__eq__(self, other) and isinstance(other, _Asked) and self.rules is other.rules
                and self.at == other.at and self.more == other.more)

    __hash__ = None

    def _asked(self, item, what='clearance'):
        layer = next(iter(self.at.layers), None)
        c = self.rules.resolve(what, self.at, item, layer)
        return float(c.min) + self.more if c.min_rule is not None and c.min is not None else None

    def of(self, net_id, kind):
        """The mm a rule sets between the zone and a net's copper of ``kind``
        ('track', 'via' or 'zone'), or the 'hole' of its vias; None where none
        binds the two."""
        key = (net_id, kind)
        if key not in self._held:
            item = self.rules.item_for_net(net_id, type='via' if kind == 'hole' else kind, layer=next(iter(self.at.layers), None))
            self._held[key] = self._asked(item, 'hole_clearance' if kind == 'hole' else 'clearance')
        return self._held[key]

    def of_pad(self, pad):
        return None if getattr(pad, 'local_clearance', 0.0) else self._asked(self.rules.item_for_pad(pad))

    def hole_of_pad(self, pad, board):
        """The same for the hole of a pad; ``board``: what the board asks round every hole"""
        asked = self._asked(self.rules.item_for_pad(pad), 'hole_clearance')
        return board if asked is None else asked

    def ruled(self):
        """{'track': {net_id: mm}, 'via': .., 'hole': ..}: every net a rule binds"""
        return {kind: {n: mm for n in self.rules.net_names if n and n != self.at.net_id and (mm := self.of(n, kind)) is not None}
                for kind in ('track', 'via', 'hole')}


def _ruled(nc):
    """`_Asked.ruled`, kept with the map; {} of a plain one."""
    if not isinstance(nc, _Asked):
        return {}
    if 'ruled' not in nc._held:
        nc._held['ruled'] = nc.ruled()
    return nc._held['ruled']


def zone_net_clearances(pcb_data, zone):
    """What a fill model of ``zone`` keeps from the copper of other nets:
    `board_net_clearances`, {net_id: mm}, and on a board with a `clearance` or a
    `hole_clearance` rule in its `.kicad_dru`, `_Asked`."""
    nc, path = board_net_clearances(pcb_data), getattr(pcb_data, 'source_path', '') or ''
    if not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        return nc
    from check_drc import board_design_rules
    rules = board_design_rules(pcb_data)
    if rules is None or not any('clearance' in r.constraints or 'hole_clearance' in r.constraints for r in rules.rules):
        return nc
    held = vars(pcb_data).setdefault('_zone_rule_clearances', {}) if hasattr(pcb_data, '__dict__') else {}
    key = (id(rules), zone.net_id, zone.layer)
    if key not in held or dict(held[key]) != nc:
        held[key] = _Asked(nc, rules, rules.item_for_net(zone.net_id, type='zone', layer=zone.layer))
    return held[key]


def copper_gap(nc, base, net_id, kind):
    """The mm KiCad's filler keeps a pour from the copper of another net, a 'track', a 'via' or a 'zone': what a clearance rule sets between the two,
    or, where none binds them, the larger of BASE (the pour's own clearance and its class's) and that net's class's. NC: `zone_net_clearances`"""
    ruled = nc.of(net_id, kind) if isinstance(nc, _Asked) else None
    return ruled if ruled is not None else max(base, nc.get(net_id, 0.0))


def pad_gap(nc, base, pad):
    """...and from a pad of another net, whose own clearance goes before a rule and counts beside the classes"""
    ruled = nc.of_pad(pad) if isinstance(nc, _Asked) else None
    return ruled if ruled is not None else max(base, nc.get(pad.net_id, 0.0), getattr(pad, 'local_clearance', 0.0) or 0.0)


def hole_gap(nc, board, pad):
    """...and from the hole of a pad, whatever its net's copper keeps: the pad's own clearance, but no less than the board asks round every hole
    (BOARD); without one what a `hole_clearance` rule sets, else BOARD. (So an unplated hole with a clearance of its own, a screw's, is kept that
    far off: measured on kicad-cli 10.0.6, 1.7 mm on a hole of 2.7.)"""
    own = getattr(pad, 'local_clearance', 0.0) or 0.0
    return max(own, board) if own else nc.hole_of_pad(pad, board) if isinstance(nc, _Asked) else board


def set_board_net_clearances(pcb_data, net_clearances):
    """Publish the per-net class clearance map every fill model for this board
    should stamp at (#483 item 5).

    Call this once from whichever consumer resolved the map (route_planes and
    the repair entry points do), BEFORE any model is built. Models are cached
    and shared across consumers, so the map has to be a board property: two
    build sites (check_connected's zone credit, pcb_modification's fill
    anchors) have no config to thread it from, and they must not be handed a
    model stamped under different rules than the one that built it assumed.

    Changing an already-published map drops the model cache -- a model built
    under the old clearances predicts the wrong fill. Publishing the same map
    twice is free, so callers may call it unconditionally.
    """
    nc = {int(k): float(v) for k, v in (net_clearances or {}).items()
          if v}
    if board_net_clearances(pcb_data) == nc:
        return
    try:
        setattr(pcb_data, _NC_ATTR, nc)
    except Exception:
        return          # slotted/frozen board object: models stay flat-zc
    try:
        delattr(pcb_data, _CACHE_ATTR)
    except (AttributeError, TypeError):
        pass


class _Copper:
    """The board's vias and tracks as they stand at one copper key, read once for every model that asks: what each is
    stamped from (_copper_geo), by layer, with its box; and how it differs from another such reading (`diff`, told once a
    pair for all the pours of a layer). It holds the objects, not just their ids: a freed object's id can be reused by a
    new one, which would read as the same."""
    __slots__ = ('key', '_parts', '_ids', '_rows', '_diffs', '_own', '_outlines', 'pads', '_pads', '__weakref__')

    def __init__(self, pcb_data):
        self.key = _copper_key(pcb_data)
        # {None: the through vias, a layer: its tracks, and the blind and buried vias that reach it}, each [(the object,
        # its values)] in the board's order
        from geometry_utils import PARTIAL_VIA_TYPES, via_copper_layers
        self._parts = {None: []}
        for v in pcb_data.vias:
            partial = getattr(v, 'via_type', None) in PARTIAL_VIA_TYPES
            for layer in via_copper_layers(v, pcb_data.board_info.copper_layers) if partial else (None,):
                self._parts.setdefault(layer, []).append((v, _copper_geo(v)))
        for t in pcb_data.segments:
            self._parts.setdefault(t.layer, []).append((t, _copper_geo(t)))
        self._ids, self._rows, self._diffs, self._own, self._outlines = {}, {}, {}, {}, {}
        self.pads = self._pads = None   # (_board_sig of the board then; its pads and their boxes)

    def part(self, layer):
        return self._parts.get(layer, ())

    def ids(self, layer):
        got = self._ids.get(layer)
        if got is None:
            got = self._ids[layer] = {id(it): k for it, k in self.part(layer)}
        return got

    def rows(self, layer):
        """_copper_rows of a part, once"""
        got = self._rows.get(layer)
        if got is None:
            got = self._rows[layer] = _copper_rows([k for _it, k in self.part(layer)])
        return got

    def foreign(self, net_id, layer):
        """how many vias and tracks a pour of `net_id` on `layer` is carved by"""
        return sum(int(np.count_nonzero(self.rows(p)[1] != net_id)) for p in (None, layer))

    def near(self, net_id, layer, box, reach):
        """the foreign vias and the foreign tracks on `layer`, as _copper_rows has them, whose copper (a via's drill too)
        comes within `reach` of `box`, in the board's order"""
        out = []
        for p in (None, layer):
            rows, nets = self.rows(p)
            r = np.maximum(rows[:, 4], rows[:, 5]) + reach
            on = ((nets != net_id)
                  & (np.minimum(rows[:, 0], rows[:, 2]) - r <= box[2]) & (np.maximum(rows[:, 0], rows[:, 2]) + r >= box[0])
                  & (np.minimum(rows[:, 1], rows[:, 3]) - r <= box[3]) & (np.maximum(rows[:, 1], rows[:, 3]) + r >= box[1]))
            out.append((rows[on], nets[on]))
        return tuple(np.concatenate(q) for q in zip(*out))

    def pads_near(self, pcb_data, box, reach):
        """the board's pads whose copper or hole comes within `reach` -- and a pad's own clearance -- of `box`, in the
        board's order"""
        if self._pads is None:
            pads = [p for plist in pcb_data.pads_by_net.values() for p in plist]
            rows = []
            for p in pads:
                r = math.hypot(p.size_x, p.size_y) / 2.0
                xs, ys = [p.global_x - r, p.global_x + r], [p.global_y - r, p.global_y + r]
                for ring in getattr(p, 'polygons', None) or ():
                    xs += [q[0] for q in ring]
                    ys += [q[1] for q in ring]
                if p.drill:
                    (ax, ay), (bx, by), hr = pad_drill_capsule(p)
                    xs += [ax - hr, ax + hr, bx - hr, bx + hr]
                    ys += [ay - hr, ay + hr, by - hr, by + hr]
                c = getattr(p, 'local_clearance', 0.0) or 0.0
                rows.append((min(xs) - c, min(ys) - c, max(xs) + c, max(ys) + c))
            self._pads = pads, np.array(rows, dtype=float).reshape(-1, 4)
        pads, a = self._pads
        on = ((a[:, 0] <= box[2] + reach) & (a[:, 2] >= box[0] - reach)
              & (a[:, 1] <= box[3] + reach) & (a[:, 3] >= box[1] - reach))
        return [pads[i] for i in np.flatnonzero(on).tolist()]

    def outline_box(self, zone):
        """(x0, y0, x1, y1) of the outline of `zone`, once."""
        got = self._outlines.get(id(zone))
        if got is None or got[0] is not zone:
            xs, ys = [q[0] for q in zone.polygon], [q[1] for q in zone.polygon]
            got = self._outlines[id(zone)] = zone, (min(xs), min(ys), max(xs), max(ys))
        return got[1]

    def diff(self, old, layer):
        """(gone, new): the values of the vias and of the tracks on `layer` that `old`, another reading, has and this has
        not, and the other way round. A knock-out is what its copper's VALUES make it (_foreign_ops), so copper that left
        and copper of the same values that came -- another object for the same track or via: a board read again, a route
        laid back as it was -- changes nothing. (Value for value, so two alike count twice.)"""
        gone, new = [], []
        for p in (None, layer):
            memo = self._diffs.get((id(old), p))
            if memo is None or memo[0]() is not old:
                a, b = old.ids(p), self.ids(p)
                g = [k for i, k in a.items() if b.get(i) != k]
                n = [k for i, k in b.items() if a.get(i) != k]
                if g and n:
                    from collections import Counter
                    left = Counter(g)
                    came = []
                    for k in n:
                        if left.get(k, 0) > 0:
                            left[k] -= 1
                        else:
                            came.append(k)
                    if len(came) != len(n):
                        g, n = list(left.elements()), came
                memo = self._diffs[id(old), p] = (weakref.ref(old), g, n)
            gone += memo[1]
            new += memo[2]
        return gone, new

    def own(self, pcb_data, zone):
        """what the islands of `zone`'s fill are kept by, but for its pads: the values of its net's vias that reach its
        layer and of its tracks there, and its net's other pours on it"""
        k = (zone.net_id, zone.layer)
        got = self._own.get(k)
        if got is None:
            here = [g for p in (None, zone.layer) for _it, g in self.part(p) if g[-1] == zone.net_id]
            got = self._own[k] = [g for g in here if g[0] == 'v'], [g for g in here if g[0] == 's']
        return got, [id(o) for o in getattr(pcb_data, 'zones', None) or ()
                     if o is not zone and getattr(o, 'net_id', None) == zone.net_id and getattr(o, 'layer', None) == zone.layer]


def _copper(pcb_data):
    """The board's copper as it stands now (_Copper), kept on the board while its copper key holds."""
    got = getattr(pcb_data, '_fill_copper', None)
    if got is None or not _same_key(got.key, _copper_key(pcb_data)):
        got = _Copper(pcb_data)
        try:
            pcb_data._fill_copper = got
        except Exception:                                       # noqa: BLE001
            pass
    return got


def _copper_key(pcb_data):
    """A cheap stamp of the board's copper state: the two copper lists (held,
    and compared by identity, so a replaced list never reads as the same one),
    their lengths, and the copper epoch every commit and rip bumps
    (pcb_modification.bump_copper_epoch)."""
    segs, vias = pcb_data.segments, pcb_data.vias
    return (segs, len(segs), vias, len(vias),
            getattr(pcb_data, '_copper_epoch', 0))


def _same_key(a, b):
    return (a is not None and a[0] is b[0] and a[2] is b[2]
            and a[1] == b[1] and a[3] == b[3] and a[4] == b[4])


def _model_is_current(pcb_data, zone, m):
    """Whether cached model `m` still describes `zone`'s fill on the board as
    it is NOW.

    A route step builds a plane net's model the first time anything asks
    (often before a single net has routed) and then lays copper for every
    other net. A model stamped from the input's copper predicts fill under
    and beside those fresh tracks: pour launches are offered from it and pads
    it reaches read as plane-connected, while KiCad pours around the tracks.

    Two tiers, so the common case stays O(1): an unchanged copper key means
    nothing was committed or ripped since the build. A changed key (the zone
    net's OWN commits bump it too, and those never carve its fill) compares
    the foreign copper the model would be stamped from now with what it was
    stamped from, value for value (_copper_geo): a via or track moved or
    resized in place is the same object but no longer the copper the model
    was carved by. A model handed KiCad's own fill (IslandFillModel) or one
    that could not be built carries no stamp and is kept as it is."""
    was = getattr(m, '_copper', None)
    if was is None:
        return True
    now = _copper(pcb_data)
    if was is now:
        return True
    gone, new = now.diff(was, zone.layer)
    if any(k[-1] != zone.net_id for k in gone) or any(k[-1] != zone.net_id for k in new):
        return False
    m._copper = now
    return True


# The newest default models of each pour (_pour_key) with the boards they were
# made for, held weakly: a route step reads its board again and again (the
# passes at the end of a run each parse the written file; a grade of "before"
# and "after" copper takes a view of each), and each reading built every
# plane's model from nothing though all but a few tracks were the ones the
# last reading stamped. `ZoneFillModel.updated` makes a model for ANY board
# from one whose static inputs are that board's -- the state a fresh build
# has -- and leaves that one as it is, so a model serves the next reading of
# its board, or of a view of it. Two a pour, a "before" and an "after".
_LEFT_BEHIND = {}
_LEFT_BEHIND_EACH = 2


def _pour_key(zone):
    """What a pour is from one reading of the board to the next: its net, its
    layer and its outline (a net may have several pours on a layer)."""
    return zone.net_id, zone.layer, hash(_rings_sig([zone.polygon]))


def _leave_behind(pcb_data, zone, m):
    """Note `m` as the newest model of its pour, for `pcb_data`; an
    older one of the same board goes."""
    k = _pour_key(zone)
    kept = [e for e in _LEFT_BEHIND.get(k, ()) if e[0]() is not pcb_data]
    if type(m) is ZoneFillModel and m._made is not None:
        try:
            kept.append((weakref.ref(pcb_data), m))
        except TypeError:               # (a board that cannot be watched)
            pass
    if kept:
        _LEFT_BEHIND[k] = kept[-_LEFT_BEHIND_EACH:]
    else:
        _LEFT_BEHIND.pop(k, None)


def _left_behind(pcb_data, zone):
    """A model another reading of this zone left behind that can be brought up
    to `pcb_data`, or None. Of two, the one
    stamped from the nearer count of vias and tracks (the likelier to be
    this copper already); the answer is a fresh build's either way."""
    left = _LEFT_BEHIND.get(_pour_key(zone), [])
    near = list(left)
    if len(near) > 1:
        n = _copper(pcb_data).foreign(zone.net_id, zone.layer)
        near.sort(key=lambda e: abs(e[1]._copper.foreign(zone.net_id, zone.layer) - n))
    for e in near:
        if e[1].can_update(pcb_data, zone):
            if e[0]() is None:
                left.remove(e)          # (its board is gone: the one made of it takes its place)
            return e[1]
    return None


class _NoModel:
    """What the cache holds of a pour whose model could not be made: `ok` is
    False, as of a model with nothing to say, and `why` is what went wrong."""
    ok = False

    def __init__(self, why):
        self.why = why


def why_no_model(pcb_data, zone) -> str:
    """Why `zone` has no fill model on `pcb_data`, '' where none was asked for
    or it has one. NO MODEL IS NOT A SOLID POUR (#2290): nobody knows what the
    pour joins, so no reader may take the pads it covers for joined."""
    m = (getattr(pcb_data, _CACHE_ATTR, None) or {}).get(
        (zone.net_id, zone.layer, id(zone)))
    return getattr(m, 'why', '')


def _cached_model(pcb_data, zone):
    """The model of `zone` from `pcb_data`'s cache: built when there is
    none, and made anew -- from the cached one where that can be done
    (ZoneFillModel.updated), else built -- when the cached one no longer
    matches the board's copper. A pour whose model cannot be made (the
    memory, an outline the sums cannot take) is said once and kept so
    (_NoModel)."""
    cache = getattr(pcb_data, _CACHE_ATTR, None)
    if cache is None:
        cache = {}
        try:
            setattr(pcb_data, _CACHE_ATTR, cache)
        except Exception:
            pass
    key = (zone.net_id, zone.layer, id(zone))
    m = cache.get(key)
    if m is not None and _model_is_current(pcb_data, zone, m):
        return m
    # The copper has moved on: the model brought up to it where it can be
    # (ZoneFillModel.updated, the same state as a fresh build), else rebuilt.
    # Either way a NEW model object, so a reader holding the old one keeps
    # the fill it was given.
    # Where there is no model of this zone on this board (a board just read, a
    # view, a cache dropped) one another reading left behind is
    # brought up to it the same way where it can be.
    old = m if type(m) is ZoneFillModel else _left_behind(pcb_data, zone) if m is None else None
    try:
        m = old.updated(pcb_data, zone) if old is not None else None
        if m is None:
            m = ZoneFillModel(pcb_data, zone)
    except Exception as e:                                      # noqa: BLE001
        m = _NoModel(f'{type(e).__name__}: {e}'.rstrip(': '))
        net = (getattr(pcb_data, 'nets', None) or {}).get(zone.net_id)
        print(f"  WARNING: no fill model of the pour of "
              f"{getattr(net, 'name', None) or zone.net_id} on {zone.layer} "
              f"({m.why}): the pads it covers are not taken for joined")
    cache[key] = m
    _leave_behind(pcb_data, zone, m)
    return m


def get_fill_models(pcb_data, net_id):
    """Cached ZoneFillModels for a net's zones, keyed on the PCBData object.
    Returns {} when the net has no zones. A cached model is replaced by one
    of the board's copper as it is now when its foreign copper has changed
    since it was stamped (_model_is_current, _cached_model), so a reader
    mid-run sees the fill of the copper the run has laid so far."""
    out = {}
    zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
             if z.net_id == net_id and z.polygon]
    for z in zones:
        m = _cached_model(pcb_data, z)
        if m.ok:
            out.setdefault(z.layer, []).append(m)
    return out


class CopperView:
    """`base` read through another copper set, with fill models of its own.

    Models are cached ON the board object (`_CACHE_ATTR`) and built from
    whatever copper the board carries when a zone is first consulted. So two
    grades of one board in different copper states, "before" and "after" a
    run, would share one fill: the first state's. A view carries its own
    `segments`, `vias` and model cache; everything else (nets, pads, zones,
    board_info) is the base board's, so grading a view never changes what a
    later consumer of the real board reads."""

    def __init__(self, base, segments, vias):
        self._base = base
        self.segments = list(segments)
        self.vias = list(vias)
        setattr(self, _CACHE_ATTR, {})

    def __getattr__(self, name):
        return getattr(self._base, name)


def get_zone_model(pcb_data, zone):
    """Cached ZoneFillModel for ONE zone object (see get_fill_models)."""
    m = _cached_model(pcb_data, zone)
    return m if m.ok else None


#: The thermal relief of a zone whose file names none (KiCad's defaults).
KICAD_THERMAL_GAP = 0.5
KICAD_THERMAL_WIDTH = 0.5


def thermal_relief(pad, zone):
    """(gap, spoke width, spoke angle) by which KiCad joins `pad` to `zone`
    with thermal spokes: the pad's own value, else the zone's, else KiCad's.
    A .kicad_dru rule on either is not read."""
    def first(*values):
        return next(v for v in values if v is not None)
    return (first(getattr(pad, 'thermal_gap', None), zone.thermal_gap, KICAD_THERMAL_GAP),
            first(getattr(pad, 'thermal_bridge_width', None), zone.thermal_bridge_width, KICAD_THERMAL_WIDTH),
            first(getattr(pad, 'thermal_bridge_angle', None), 45.0 if pad.shape == 'circle' else 90.0))

#: pcbnew's factory ``m_HoleClearance`` (probed on 10.0.3: a fresh BOARD()
#: reads 0.25), which KiCad fills and grades at when the project leaves
#: ``min_hole_clearance`` out.
KICAD_FACTORY_HOLE_CLEARANCE = 0.25


def kicad_fill_hole_clearance(pcb_data, board_file=None) -> float:
    """The copper-to-hole clearance KiCad's filler keeps from a foreign drill
    on this board, as KiCad reads it (#1608): the live board's declared rule,
    else the sibling project's ``rules.min_hole_clearance`` -- a declared 0
    is 0, KiCad pours to the hole wall -- else pcbnew's factory 0.25 (a board
    with no project, or a project that leaves the key out). Probed on
    10.0.3. The default ZoneFillModel stamps at it. BOARD_FILE: the file whose
    project holds, where that is not the one PCB_DATA was read from."""
    try:
        from obstacle_map import _live_hole_rule, _file_hole_floor
        live = _live_hole_rule(pcb_data)
        if live is not None:
            return max(0.0, float(live))
        path = board_file or getattr(pcb_data, 'source_path', '') or ''
        if path:
            rule, _origin = _file_hole_floor(path)
            if rule is not None:
                return max(0.0, float(rule))
    except Exception:                                           # noqa: BLE001
        pass
    return KICAD_FACTORY_HOLE_CLEARANCE


def fill_hole_clearance(pcb_data) -> float:
    """The copper-to-hole clearance a CONSERVATIVE model keeps from a foreign
    drill on this board: the declared rule
    (obstacle_map.declared_hole_clearance, which also reads the chain's
    fab_floor_origin), else pcbnew's factory value. A project that declares 0
    reads as the factory value here, which only makes a conservative model
    stricter; the default model reads kicad_fill_hole_clearance."""
    try:
        from obstacle_map import declared_hole_clearance
        v, src = declared_hole_clearance(pcb_data)
    except Exception:                                           # noqa: BLE001
        v, src = 0.0, ''
    return float(v) if src and v > 0 else KICAD_FACTORY_HOLE_CLEARANCE


def trusted_zone_model(pcb_data, zone, cache, net_clearances=None):
    """A fill model whose component joins KiCad's fill is sure to make (#1581),
    for a REMOVAL pass that would leave copper joined to its net only by the
    pour.

    KiCad's own fill when it is installed (an IslandFillModel: it IS the
    fill), else a CONSERVATIVE ZoneFillModel (cores at clearance +
    min_thickness/2, the board's hole clearance stamped, a pad joined by
    thermal spokes in its ring), built once per zone into the caller's `cache`
    dict and never published to the shared caches:
    a grader reading it would grade every marginal channel open. When the
    conservative model cannot be built the default model
    answers, as it does for every other reader.

    `net_clearances` ({net_id: class clearance}, the caller's map) carves
    each foreign item at max(zone clearance, its class), as KiCad's refill
    does (#1619): a caller that holds the map but never published it on the
    board (route.py's cleanup) otherwise got a model carved at the zone's
    clearance alone, which pours onto a pad that a high-clearance class's
    neighbours keep KiCad's fill well away from. None reads the board's
    published map, as every other model does."""
    m = cache.get(id(zone))
    if m is not None:
        return m
    std = get_zone_model(pcb_data, zone)
    if isinstance(std, IslandFillModel):
        m = std
    else:
        if net_clearances:
            _given = net_clearances
            net_clearances = copy.copy(zone_net_clearances(pcb_data, zone))
            net_clearances.update({int(k): float(v)
                                   for k, v in _given.items() if v})
        else:
            net_clearances = None
        c = ZoneFillModel(pcb_data, zone, net_clearances=net_clearances,
                          conservative=True, thermals=True,
                          hole_clearance=fill_hole_clearance(pcb_data))
        m = c if c.ok else std
    cache[id(zone)] = m
    return m


def channel_fill_model(pcb_data, zone, margin):
    """`zone`'s fill as it would be with one more route beside every foreign
    item: each foreign net carved `margin` wider than its rule (a removal
    pass gives the route's half-width plus its clearance), so a neck between
    two foreign items a single later track could sever reads as cut. Built
    for `pcb_data`'s copper, never cached on the board. None when no model
    can be built (the caller then has no such reading)."""
    if not margin or margin <= 0:
        return None
    base = zone_net_clearances(pcb_data, zone)
    zc = zone.clearance if zone.clearance is not None \
        else defaults.PLANE_ZONE_CLEARANCE
    own = zone.net_id
    nc = {nid: max(zc, base.get(nid, 0.0)) + margin
          for nid in list((getattr(pcb_data, 'nets', None) or {}).keys()) + [0]
          if nid != own}
    if own in base:
        nc[own] = base[own]
    if isinstance(base, _Asked):
        nc = _Asked(nc, base.rules, base.at, more=margin)
    m = ZoneFillModel(pcb_data, zone, net_clearances=nc)
    return m if m.ok else None
