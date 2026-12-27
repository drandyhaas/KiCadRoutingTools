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
its pieces too small for KiCad to pour (_small_pieces, #2272), re-inflated --
and label its connected components (scipy when available; a vectorized run
union-find otherwise). Two items are fill-connected iff they
touch the same component. A zone also gives way to the fill every
higher-priority pour of another net on its layer KEEPS (kept_fill), read at
its widest, as KiCad's filler does; a same-priority neighbour does not carve it (#483).

Perf contract (review requirement: "not much slower / can use more
memory"): built LAZILY per (zone net, layer) only when zone credit is
actually consulted, cached on the PCBData object; a build is numpy-
vectorized over the zone bbox (a full-board plane at 0.05mm cell is ~2M
uint8 cells, a few MB; a pour of more than _MAX_CELLS is made and kept by
tiles, the same cells for what is on the board rather than for its area:
tiled_raster); queries after the build are O(1) array lookups --
cheaper than the old per-query bucket scan. A cached model whose foreign
copper has moved on is brought up to it from the changed vias and tracks
alone (ZoneFillModel.updated: the same arrays a fresh build makes), for
which a model keeps its rasters a bit a cell and its knock-outs.
"""
from __future__ import annotations

import json
import math
import os

from typing import Optional, Tuple

import numpy as np

import routing_defaults as defaults
from kicad_parser import pad_drill_capsule
from tiled_raster import TiledRaster, label_tiles, packed, united

try:
    from scipy import ndimage as _ndi
    _HAS_SCIPY = True
except ImportError:
    _HAS_SCIPY = False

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

# Zone-identity lookup: models built via get_zone_model/get_fill_models are
# ALSO registered here, so consumers that only have the zone object (the
# ~20 removal-pass call sites in pcb_modification that never carried
# pcb_data) still get component-aware credit once any primary consumer
# (grader, oracle, skip gate, repair) has built the model for that board.
# Bounded: cleared when it grows past 64 zones (a board has ~10).
# Each entry holds its zone, so that no other zone can be made at its address
# while the entry stands: a board that is gone left its entries, and a zone of
# the next one read, at a freed zone's address, was handed that one's model.
_MODELS_BY_ZONE_ID = {}


def _publish_model(zone, m):
    _MODELS_BY_ZONE_ID[id(zone)] = (zone, m)


def _label_components(free, eight=False):
    """4-connected (8-connected with `eight`) component labeling of a boolean
    grid, scipy-free. Returns (labels int32 array, n_components) matching
    ndimage.label semantics (labels 1..n, 0 = background): the same
    components, though not necessarily the same label numbers.

    Vectorized over runs: every maximal free run along y of each x-slice is
    a node, runs of neighbouring slices that overlap (diagonally too with
    `eight`) are edges, and a hook-and-shortcut union-find joins them in a
    few whole-array rounds rather than one Python step per run."""
    nx, ny = free.shape
    reach = 1 if eight else 0
    pad = np.zeros((nx, ny + 2), dtype=np.int8)    # slice i = row
    pad[:, 1:-1] = free
    d = np.diff(pad, axis=1)
    sr, sc = np.nonzero(d == 1)                    # run starts, row-major
    er, ec = np.nonzero(d == -1)                   # run ends (exclusive)
    k = sr.size
    if k == 0:
        return np.zeros((nx, ny), dtype=np.int32), 0
    W = ny + 3                                     # row stride of the keys
    skey = sr.astype(np.int64) * W + sc
    ekey = er.astype(np.int64) * W + ec
    # Run b (row r+1) touches the runs a of row r with
    # e_a > s_b - reach and s_a < e_b + reach: one index range per b.
    b_idx = np.nonzero(sr > 0)[0]
    base_key = (sr[b_idx].astype(np.int64) - 1) * W
    lo = np.searchsorted(ekey, base_key + sc[b_idx] - reach, side='right')
    hi = np.searchsorted(skey, base_key + ec[b_idx] + reach, side='left')
    cnt = np.maximum(hi - lo, 0)
    u = np.repeat(b_idx, cnt)
    first = np.repeat(lo, cnt)
    off = np.arange(u.size) - np.repeat(np.cumsum(cnt) - cnt, cnt)
    parent = united(k, u, first + off)
    roots, comp = np.unique(parent, return_inverse=True)
    lab_run = (comp + 1).astype(np.int32)
    lens = ec - sc
    flat_start = sr.astype(np.int64) * ny + sc
    idx = np.repeat(flat_start - (np.cumsum(lens) - lens), lens)         + np.arange(int(lens.sum()))
    out = np.zeros(nx * ny, dtype=np.int32)
    out[idx] = np.repeat(lab_run, lens)
    return out.reshape(nx, ny), int(roots.size)


#: The longest piece a capsule keep-out is stamped in, mm: a window per piece,
#: so a long diagonal edge does not pay for its whole bounding box.
_CAPSULE_PIECE = 1.0

#: The default model samples its core this many times finer than its fill
#: grid in each axis (#1608).
_CORE_SUB = 2


def _spread_labels(labels, radius_cells):
    """Each cell takes the largest label within `radius_cells` (a disc) of it,
    its own included: a grey dilation by shifted maxima, identical with or
    without scipy so both fronts read the same fill."""
    out = labels.copy()
    nx, ny = labels.shape
    k = int(math.floor(radius_cells))
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if (di == 0 and dj == 0) or di * di + dj * dj > radius_cells ** 2:
                continue
            src = labels[max(0, di):nx + min(0, di), max(0, dj):ny + min(0, dj)]
            dst = out[max(0, -di):nx + min(0, -di), max(0, -dj):ny + min(0, -dj)]
            np.maximum(dst, src, out=dst)
    return out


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
#: min-thickness are checked exactly (_bridge_round_pinches); a wider neck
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


def _ends_at(g, x, y):
    """Whether a recorded capsule (a disc is one of length 0) ends at (x, y)."""
    return ((abs(g[1] - x) < _ONE_PLACE and abs(g[2] - y) < _ONE_PLACE)
            or (abs(g[3] - x) < _ONE_PLACE and abs(g[4] - y) < _ONE_PLACE))


#: How far past the grown core a piece's label is carried, fill cells: the
#: sampling's slack, whatever the zone's minimum width.
_FILL_SLACK = 1.5
#: No pad and no via is smaller than this (mm): a piece of a pour no wider has
#: nothing standing on it, and none is looked for (_small_pieces).
_SMALLEST_ITEM = 0.2


def _small_pieces(labels, n, most, whole=None, beside=()):
    """Which of the pieces 1..n of `labels` span fewer than `most` cells along
    both axes: a mask by label. KiCad pours nothing of a piece of its DEFLATED
    fill that is under one minimum width across along x and along y both
    (zone_filler.cpp: "at least 2X min-thickness on one axis"), before it
    inflates what is left. `whole` (i0, i1, j0, j1): `labels` is a window, and
    only a piece that ends inside these cells of it is all there to be judged.
    `beside`: windows no piece is judged in (ZoneFillModel._beside)."""
    small = np.zeros(n + 1, dtype=bool)
    if n == 0:
        return small
    if _HAS_SCIPY:
        boxes = [(q, s[0].start, s[0].stop, s[1].start, s[1].stop)
                 for q, s in enumerate(_ndi.find_objects(labels), 1)
                 if s is not None]
    else:
        # (a piece that small holds at most so many cells: only those are asked)
        few = np.bincount(labels.ravel(), minlength=n + 1) <= most * most
        few[0] = False
        ii, jj = np.nonzero(few[labels])
        q = labels[ii, jj]
        lo = np.full((2, n + 1), np.iinfo(np.int64).max)
        hi = np.full((2, n + 1), -1, dtype=np.int64)
        for k, at in enumerate((ii, jj)):
            np.minimum.at(lo[k], q, at)
            np.maximum.at(hi[k], q, at + 1)
        boxes = [(k, lo[0, k], hi[0, k], lo[1, k], hi[1, k])
                 for k in np.flatnonzero(few & (hi[0] > 0)).tolist()]
    for q, i0, i1, j0, j1 in boxes:
        small[q] = (i1 - i0 < most and j1 - j0 < most
                    and (whole is None
                         or (i0 >= whole[0] and i1 <= whole[1]
                             and j0 >= whole[2] and j1 <= whole[3]))
                    and not any(i0 < w[1] and i1 > w[0]
                                and j0 < w[3] and j1 > w[2] for w in beside))
    return small


def _tile_pieces(mask, eight, most, beside=()):
    """(the connected pieces of the raster by tiles `mask`, tiled_raster's
    `Pieces`; which of them are too small for KiCad to pour, as
    `_small_pieces` of the whole raster has it, `most` None: none is looked
    for; the number each piece has once those are gone): masks and numbers by
    the piece's own number, entry 0 unused."""
    if _HAS_SCIPY:
        def label(cells):
            return _ndi.label(cells, structure=np.ones((3, 3), dtype=bool) if eight else None)
    else:
        def label(cells):
            return _label_components(cells, eight=eight)

    def boxes(lab, n):
        if _HAS_SCIPY:
            return [(q[0].start, q[0].stop, q[1].start, q[1].stop) for q in _ndi.find_objects(lab)]
        ii, jj = np.nonzero(lab)
        order = np.argsort(lab[ii, jj], kind='stable')
        ii, jj = ii[order], jj[order]
        at = np.flatnonzero(np.diff(lab[ii, jj], prepend=0))
        return list(zip(np.minimum.reduceat(ii, at).tolist(), (np.maximum.reduceat(ii, at) + 1).tolist(),
                        np.minimum.reduceat(jj, at).tolist(), (np.maximum.reduceat(jj, at) + 1).tolist()))

    def first_cells(lab, n):
        got = _first_cells(lab, n)
        if got is None:                 # (a labeller that numbers otherwise)
            got = np.unique(lab, return_index=True)[1]
            got = np.concatenate((np.zeros(1, dtype=np.int64), got[got.size - n:]))
        return got
    got = label_tiles(mask, eight, label, first_cells, boxes if most else None)
    small = np.zeros(got.n + 1, dtype=bool)
    if most:
        i0, i1, j0, j1 = got.box.T
        small = (i1 - i0 < most) & (j1 - j0 < most)
        for w in beside:
            small &= ~((i0 < w[1]) & (i1 > w[0]) & (j0 < w[3]) & (j1 > w[2]))
        small[0] = False
    kept = np.where(small, 0, np.cumsum(~small) - 1)
    return got, small, kept


def _label_counts(labels, n):
    """How many cells of the raster `labels` have each of the numbers 0..n."""
    return labels.counts(n) if isinstance(labels, TiledRaster) else np.bincount(labels.ravel(), minlength=n + 1)


def _dilate_disc(mask, radius_cells):
    """`mask` grown by a disc of `radius_cells` (shifted ORs: the same with
    or without scipy). Row by row of the disc: the row at offset di reaches
    as far as di * di + dj * dj <= r * r lets dj, so the mask widened along j
    by that much, a step at a time, is shifted by di once -- a few shifts a
    row where one an offset took the disc's whole area of them."""
    out = mask.copy()
    n_i, n_j = mask.shape
    k = int(math.floor(radius_cells))
    r2 = radius_cells ** 2
    # (the widest row first asked last: `wide` grows from the outermost row in)
    wide, have = mask.copy(), 0
    for di in range(k, -1, -1):
        reach = have
        while reach < k and di * di + (reach + 1) ** 2 <= r2:
            reach += 1
        for dj in range(have + 1, min(reach, n_j - 1) + 1):
            wide[:, dj:] |= mask[:, :n_j - dj]
            wide[:, :n_j - dj] |= mask[:, dj:]
        have = reach
        if di == 0:
            out |= wide
        elif di < n_i:
            out[di:] |= wide[:n_i - di]
            out[:n_i - di] |= wide[di:]
    return out


def _bridge_round_pinches(links, carves, clips, outer_rings, x0, y0, fc, er,
                          win=None):
    """Join the fill across the pinches between two ROUND knock-outs (vias,
    round pads, drill holes, track ends) that KiCad's opening keeps open
    (#1608).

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
    a pinch of its own). That line is painted into `links` (the
    dilated core the labelling reads), where it meets the sampled fill on
    both sides, so every join it adds is one KiCad's fill makes.

    `win` (a0, a1, b0, b1): `links` is that window of the raster, and
    `carves` every knock-out a pinch reaching it is solved from; only the
    window is painted. A pinch is solved from its smaller centre, whichever
    way it was found, so the same pinch paints the same cells in any
    window."""
    discs = {}
    pieces = set()
    for g, _bx0, _by0, _bx1, _by1, R in carves:
        if g[0] != 's' or not g[5]:
            continue
        ka = (round(g[1], 6), round(g[2], 6))
        kb = (round(g[3], 6), round(g[4], 6))
        for key in (ka, kb):
            if R > discs.get(key, -1.0):
                discs[key] = R
        if ka != kb:
            pieces.add((ka, kb))
            pieces.add((kb, ka))
    if len(discs) < 2:
        return
    keys = list(discs)
    rad = [discs[q] + er + _KICAD_ARC_SURPLUS for q in keys]
    # Pairs within reach of each other: the common small discs through a
    # grid of their own size, the few large ones (mounting holes) against
    # everything near them.
    rcut = float(np.percentile(rad, 90))
    G = 2.0 * rcut + _PINCH_BAND
    grid = {}
    big = []
    for n, (x, y) in enumerate(keys):
        if rad[n] > rcut:
            big.append(n)
        else:
            grid.setdefault((int(math.floor(x / G)), int(math.floor(y / G))),
                            []).append(n)
    pairs = []
    for (gx, gy), members in grid.items():
        for dx, dy in ((0, 0), (1, -1), (1, 0), (1, 1), (0, 1)):
            others = grid.get((gx + dx, gy + dy))
            if not others:
                continue
            for a in members:
                for b in others:
                    if (dx, dy) != (0, 0) or b > a:
                        pairs.append((a, b))
    rmax = max(rad)
    # The large ones against each other through a grid of their own: "large"
    # is the top tenth, which is 30 000 discs on a board with 89 000 art
    # strokes, and testing every pair of them was 117 M distances. A pair
    # within reach sits in adjacent cells (reach <= GB), and each disc's
    # partners are taken in index order, so `pairs` is what the all-pairs
    # scan built.
    GB = 2.0 * rmax + _PINCH_BAND
    bgrid = {}
    for j, b in enumerate(big):
        bgrid.setdefault((int(math.floor(keys[b][0] / GB)),
                          int(math.floor(keys[b][1] / GB))), []).append(j)
    for i, a in enumerate(big):
        xa, ya = keys[a]
        k = int(math.ceil((rad[a] + rcut + _PINCH_BAND) / G))
        gx, gy = int(math.floor(xa / G)), int(math.floor(ya / G))
        for ix in range(gx - k, gx + k + 1):
            for iy in range(gy - k, gy + k + 1):
                pairs.extend((a, b) for b in grid.get((ix, iy), ()))
        bx, by = int(math.floor(xa / GB)), int(math.floor(ya / GB))
        near = sorted(j for ix in (bx - 1, bx, bx + 1) for iy in (by - 1, by, by + 1)
                      for j in bgrid.get((ix, iy), ()) if j > i)
        pairs.extend((a, big[j]) for j in near
                     if math.hypot(keys[big[j]][0] - xa, keys[big[j]][1] - ya)
                     < rad[a] + rmax + _PINCH_BAND)
    cands = []
    for a, b in pairs:
        if keys[b] < keys[a]:
            a, b = b, a
        xa, ya = keys[a]
        xb, yb = keys[b]
        ra, rb = rad[a], rad[b]
        d = math.hypot(xb - xa, yb - ya)
        if d <= abs(ra - rb) or d >= ra + rb + _PINCH_BAND:
            continue
        if (keys[a], keys[b]) in pieces:
            continue                          # one track's two ends
        if d >= ra + rb:                      # a waist: P mid-gap
            xs, ys = ra + (d - ra - rb) / 2.0, 0.0
        else:                                 # two cusps: P between tips
            xs = (d * d + ra * ra - rb * rb) / (2.0 * d)
            ys = math.sqrt(max(0.0, ra * ra - xs * xs))
            if ys >= er:
                continue
        cands.append((a, b, d, xs, ys))
    if not cands:
        return
    # every knock-out within _PINCH_REACH of a cell, for the exact slack
    cg = 1.0
    index = {}
    for k, (_g, bx0, by0, bx1, by1, R) in enumerate(carves):
        m = R + er + _PINCH_REACH
        for ix in range(int(math.floor((bx0 - m) / cg)),
                        int(math.floor((bx1 + m) / cg)) + 1):
            for iy in range(int(math.floor((by0 - m) / cg)),
                            int(math.floor((by1 + m) / cg)) + 1):
                index.setdefault((ix, iy), []).append(k)
    from obstacle_map import _scanline_inside_rows

    def inside(px, py, rings):
        arrs = [np.asarray(r, dtype=np.float64) for r in rings if len(r) >= 3]
        if not arrs:
            return False
        e = [np.concatenate(v) for v in zip(*[
            (q[:, 0], q[:, 1], np.roll(q[:, 0], -1), np.roll(q[:, 1], -1))
            for q in arrs])]
        return bool(_scanline_inside_rows(np.array([px]), np.array([py]),
                                          *e)[0, 0])

    if win is None:
        w0, w1, v0, v1 = 0, links.shape[0], 0, links.shape[1]
    else:
        w0, w1, v0, v1 = win
    # (a pinch's line stays within _PINCH_REACH of its point)
    _m = _PINCH_REACH + 2.0 * fc
    wx0, wx1 = x0 + w0 * fc - _m, x0 + w1 * fc + _m
    wy0, wy1 = y0 + v0 * fc - _m, y0 + v1 * fc + _m
    for a, b, d, xs, ys in cands:
        (xa, ya), (xb, yb) = keys[a], keys[b]
        ux, uy = (xb - xa) / d, (yb - ya) / d
        px, py = xa + ux * xs, ya + uy * xs
        if not (wx0 <= px <= wx1 and wy0 <= py <= wy1):
            continue
        # A capsule (a disc is one of length 0) ending at one of the two
        # centres, whose nearest point to P is that centre, and no larger
        # than the disc there, lies within that disc's knock-out where it
        # matters: its distance only grows across the centre line. Every
        # other knock-out bounds `slack`.
        da = math.hypot(px - xa, py - ya) - _ONE_PLACE
        db = math.hypot(px - xb, py - yb) - _ONE_PLACE
        Ra, Rb = discs[keys[a]] + 1e-9, discs[keys[b]] + 1e-9
        slack = _PINCH_REACH
        for k in index.get((int(math.floor(px / cg)),
                            int(math.floor(py / cg))), ()):
            g, _bx0, _by0, _bx1, _by1, R = carves[k]
            gd = _geom_dist(g, px, py)
            sk = gd - R - er
            if sk >= slack:
                continue
            if g[0] == 's' and g[5] and (
                    (R <= Ra and gd >= da and _ends_at(g, xa, ya))
                    or (R <= Rb and gd >= db and _ends_at(g, xb, yb))):
                continue
            slack = sk
            if slack <= ys:
                break
        reach = slack
        if reach <= ys:
            continue
        if outer_rings and not any(inside(px, py, [o]) for o in outer_rings):
            continue
        if not all(inside(px, py, rings) == keep
                   if cx0 <= px <= cx1 and cy0 <= py <= cy1 else not keep
                   for rings, keep, cx0, cy0, cx1, cy1 in clips):
            continue
        n = max(1, int(math.ceil(2.0 * reach / (fc / 2.0))))
        for k in range(n + 1):
            t = -reach + 2.0 * reach * k / n
            i = int((px - uy * t - x0) / fc)
            j = int((py + ux * t - y0) / fc)
            if w0 <= i < w1 and v0 <= j < v1:
                links[i - w0, j - v0] = True


class _Painted:
    """What _bridge_round_pinches paints of a raster of `shape` that is kept by tiles of `side` cells: {the tile: its
    cells [(i, j)]}, each tile given its own as it is made."""

    def __init__(self, shape, side):
        self.shape, self.side, self.across = shape, side, -(-shape[1] // side)
        self.of = {}

    def __setitem__(self, at, _true):
        i, j = at
        self.of.setdefault(i // self.side * self.across + j // self.side, []).append((i, j))


def _geom_d2(g, X, Y):
    """Squared distance from the points (X column, Y row) to a recorded
    knock-out's geometry (see _geom_dist), as arrays: the one expression
    every stamp of that knock-out is made with, whatever window it is
    evaluated on."""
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


def _seg_d2_many(ax, ay, ux, uy, l2, X, Y, along):
    """`_geom_d2` of segment knock-outs (`along`: those with l2 > 0, the
    rest are points), the same expression element for element: their
    parameters as scalars with X a column and Y a row, or as (K, 1, 1)
    arrays with X (K, h, 1) and Y (K, 1, w) for K knock-outs at once."""
    dx = X - ax
    dy = Y - ay
    if along:
        t = np.clip((dx * ux + dy * uy) / l2, 0.0, 1.0)
        dx = dx - t * ux
        dy = dy - t * uy
    return dx * dx + dy * dy


#: Fewer knock-outs than this are carved one by one, not batched.
_CARVE_BATCH_MIN = 32
#: Cells of distance arrays measured at once (bounds the temporaries).
_CARVE_BATCH_CELLS = 1 << 20


def _carve_window(mask, ops, grow, x0, y0, step, a0, b0):
    """`mask`, the window from the point (a0, b0) of the grid of `step` from
    (x0, y0), loses the points within R + `grow` of each knock-out of `ops`.
    A stamp ANDs a window of the mask, so the order they land in changes
    nothing; so where there are many, the segments (every foreign via and
    track is one) whose stamps have one shape are measured together
    (`_seg_d2_many`, element for element the arithmetic of `_geom_d2`)."""
    a1, b1 = a0 + mask.shape[0], b0 + mask.shape[1]
    X = x0 + (np.arange(a0, a1) + 0.5) * step
    Y = y0 + (np.arange(b0, b1) + 0.5) * step
    many, jobs = len(ops) >= _CARVE_BATCH_MIN, {}
    for g, bx0, by0, bx1, by1, R in ops:
        Rc = R + grow
        p0 = max(a0, int((bx0 - Rc - x0) / step)) - a0
        p1 = min(a1, int((bx1 + Rc - x0) / step) + 2) - a0
        q0 = max(b0, int((by0 - Rc - y0) / step)) - b0
        q1 = min(b1, int((by1 + Rc - y0) / step) + 2) - b0
        if p0 >= p1 or q0 >= q1:
            continue
        if many and g[0] == 's':
            ux, uy = g[3] - g[1], g[4] - g[2]
            jobs.setdefault((p1 - p0, q1 - q0, ux * ux + uy * uy > 0), []).append((p0, q0, g, Rc))
            continue
        mask[p0:p1, q0:q1] &= _geom_d2(
            g, X[p0:p1, None], Y[None, q0:q1]) >= Rc * Rc
    k3 = (slice(None), None, None)
    for (h, w, along), its in jobs.items():
        if len(its) < 4:
            for p0, q0, g, Rc in its:
                mask[p0:p0 + h, q0:q0 + w] &= _geom_d2(
                    g, X[p0:p0 + h, None], Y[None, q0:q0 + w]) >= Rc * Rc
            continue
        ah, aw = np.arange(h), np.arange(w)
        most = max(1, _CARVE_BATCH_CELLS // (h * w))
        for c in range(0, len(its), most):
            part = its[c:c + most]
            ps = np.array([t[0] for t in part], dtype=np.int64)
            qs = np.array([t[1] for t in part], dtype=np.int64)
            prm = np.array([(g[1], g[2], g[3] - g[1], g[4] - g[2])
                            for _p, _q, g, _R in part], dtype=np.float64)
            ux, uy = prm[:, 2], prm[:, 3]
            hit = _seg_d2_many(
                prm[:, 0][k3], prm[:, 1][k3], ux[k3], uy[k3],
                (ux * ux + uy * uy)[k3], X[ps[:, None] + ah][:, :, None],
                Y[qs[:, None] + aw][:, None, :], along) \
                >= np.array([t[3] * t[3] for t in part])[k3]
            for k, (p, q) in enumerate(zip(ps.tolist(), qs.tolist())):
                mask[p:p + h, q:q + w] &= hit[k]


def _capsule_ops(x1, y1, x2, y2, R, round_ends=True):
    """The knock-outs ``(geom, bx0, by0, bx1, by1, R)`` of a capsule kept R
    away: pieces of at most _CAPSULE_PIECE mm, so a long diagonal does not
    pay for its whole bounding box."""
    L = math.hypot(x2 - x1, y2 - y1)
    n = max(1, int(math.ceil(L / _CAPSULE_PIECE)))
    out = []
    for k in range(n):
        ax = x1 + (x2 - x1) * k / n
        ay = y1 + (y2 - y1) * k / n
        bx = x1 + (x2 - x1) * (k + 1) / n
        by = y1 + (y2 - y1) * (k + 1) / n
        out.append((('s', ax, ay, bx, by, round_ends), min(ax, bx),
                    min(ay, by), max(ax, bx), max(ay, by), R))
    return out


def _copper_geo(it):
    """What a foreign via or track is stamped from, as a value: an item
    changed in place since it was stamped reads as a different one."""
    if hasattr(it, 'start_x'):
        return ('s', it.start_x, it.start_y, it.end_x, it.end_y, it.width,
                it.net_id)
    return ('v', it.x, it.y, it.size, getattr(it, 'drill', 0) or 0,
            it.net_id)


def _foreign_ops(geo, guard_base, nc, hc, cm):
    """The knock-outs of one foreign via or track (`geo`, see _copper_geo):
    the copper at max(the zone's side, its net's class), a via's drill at
    the hole clearance `hc`; `cm` is a conservative model's margin."""
    guard = max(guard_base, nc.get(geo[-1], 0.0))
    if geo[0] == 's':
        return _capsule_ops(geo[1], geo[2], geo[3], geo[4],
                            geo[5] / 2.0 + guard + cm)
    x, y = geo[1], geo[2]
    ops = [(('s', x, y, x, y, True), x, y, x, y, geo[3] / 2.0 + guard + cm)]
    if hc > 0 and geo[4] > 0:
        ops.append((('s', x, y, x, y, True), x, y, x, y,
                    geo[4] / 2.0 + hc + cm))
    return ops


def _knock_reach(guard_base, nc, hc):
    """How far from a foreign via's or track's copper (or a via's drill) its knock-outs say anything to a pour's core, the
    deflate and a conservative model's margin aside: the widest clearance, and as far as a pinch is looked for."""
    return max(guard_base, hc, *nc.values()) + _PINCH_REACH if nc else max(guard_base, hc) + _PINCH_REACH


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


def _first_cells(labels, n):
    """The flat index of the first cell, in raster order, of each label
    1..n (entry 0 unused), or None when the labels are not numbered in the
    order of those cells. Both labellers number that way, so a labelling is
    fixed by its components and their first cells."""
    first = np.zeros(n + 1, dtype=np.int64)
    if n == 0:
        return first
    ny = labels.shape[1]
    acc = np.maximum.accumulate(labels.max(axis=1))
    prev = np.concatenate(([0], acc[:-1]))
    rows = np.flatnonzero(acc > prev)
    nxt = 1
    for q in range(0, rows.size, 64):
        rr = rows[q:q + 64]
        racc = np.maximum.accumulate(labels[rr], axis=1)
        p = prev[rr][:, None].astype(racc.dtype)
        before = np.concatenate((p, np.maximum(racc[:, :-1], p)), axis=1)
        ri, jj = np.nonzero(racc > before)
        k = ri.size
        if k == 0 or not np.array_equal(racc[ri, jj],
                                        np.arange(nxt, nxt + k)):
            return None
        first[nxt:nxt + k] = rr[ri].astype(np.int64) * ny + jj
        nxt += k
    return first if nxt == n + 1 else None


#: The updater recomputes the fill in tiles of this many core samples a side.
_UPDATE_TILE = 64
#: The most tiles one window of the updater spans.
_UPDATE_RUN = 8
#: Past this share of the raster changed, a fresh build is the cheaper one.
_UPDATE_MAX_SHARE = 0.25


class _OpIndex:
    """The knock-outs of one model by 1 mm tile, each under every tile within
    its reach (R + the deflate + _PINCH_REACH): what a window of the raster
    is stamped from, and what a pinch near it is measured against."""

    def __init__(self, er):
        self.er = er
        self.tiles = {}
        self.mine = None    # (the tiles whose lists are this index's alone;
        #                     None: every one)

    def lent(self):
        """A copy that shares each tile's list until either index changes
        it."""
        got = _OpIndex(self.er)
        got.tiles = dict(self.tiles)
        got.mine, self.mine = set(), set()
        return got

    def _own(self, k):
        if self.mine is not None and k not in self.mine:
            self.mine.add(k)
            self.tiles[k] = list(self.tiles.get(k, ()))
        return self.tiles.setdefault(k, [])

    def _span(self, op):
        _g, bx0, by0, bx1, by1, R = op
        m = R + self.er + _PINCH_REACH
        return (range(int(math.floor(bx0 - m)), int(math.floor(bx1 + m)) + 1),
                range(int(math.floor(by0 - m)), int(math.floor(by1 + m)) + 1))

    def add(self, op):
        rx, ry = self._span(op)
        for ix in rx:
            for iy in ry:
                self._own((ix, iy)).append(op)

    def remove(self, op):
        rx, ry = self._span(op)
        for ix in rx:
            for iy in ry:
                self._own((ix, iy)).remove(op)

    def query(self, bx0, by0, bx1, by1):
        """Every knock-out that can reach the box (a superset)."""
        seen = {}
        tiles = self.tiles
        for ix in range(int(math.floor(bx0)), int(math.floor(bx1)) + 1):
            for iy in range(int(math.floor(by0)), int(math.floor(by1)) + 1):
                for op in tiles.get((ix, iy), ()):
                    seen[id(op)] = op
        return list(seen.values())


class _Bits:
    """A boolean raster held one bit a cell (the updater keeps three a
    model, and a whole-board plane's is 120 M samples)."""

    def __init__(self, a):
        self.shape = a.shape
        self.p = np.packbits(a, axis=1)

    def copy(self):
        got = _Bits.__new__(_Bits)
        got.shape, got.p = self.shape, self.p.copy()
        return got

    def all(self):
        return np.unpackbits(self.p, axis=1, count=self.shape[1]).view(bool)

    def get(self, a0, a1, b0, b1):
        """A copy of the window [a0:a1) x [b0:b1)."""
        c0 = b0 // 8
        u = np.unpackbits(self.p[a0:a1, c0:(b1 + 7) // 8], axis=1)
        return u[:, b0 - c0 * 8:b1 - c0 * 8].view(bool)

    def put(self, a0, a1, b0, b1, v):
        c0, c1 = b0 // 8, (b1 + 7) // 8
        u = np.unpackbits(self.p[a0:a1, c0:c1], axis=1)
        u[:, b0 - c0 * 8:b1 - c0 * 8] = v
        self.p[a0:a1, c0:c1] = np.packbits(u, axis=1)


def _narrow(c, n):
    """The pre-inflate labels in the smallest type that holds `n`."""
    return c.astype(np.uint16) if n < 65536 and c.dtype != np.uint16 else c


class _Inc:
    """What ZoneFillModel.updated brings a model up to the board's copper
    from: the rasters the labels were made of and the knock-outs they were
    stamped from (the vias and tracks are the model's `_copper`)."""
    __slots__ = ('links', 'free', 'clip', 'c', 'first', 'static_ops',
                 'index', 'clips', 'outer_rings', 'er', 'fc', 'rho',
                 'guard_base', 'nc', 'hc', 'sig', 'above', 'above_sig')

    def __init__(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)

    def copy(self):
        """A copy an update may take while this one stays as it is, its
        knock-outs not indexed yet."""
        got = _Inc(**{k: getattr(self, k) for k in self.__slots__})
        got.links, got.free = self.links.copy(), self.free.copy()
        got.c = self.c.copy()
        return got

    def lent(self):
        """...and indexed: what an update writes into is copied, what it
        replaces is shared."""
        got = self.copy()
        got.index = self.index.lent()
        return got


def _rings_inside_rows(sub_x, ys, rings):
    """Even-odd inside test of the (ys x sub_x) sub-grid against the
    union of `rings` (outer + holes concatenated), via the #546
    scanline kernel (#556). Bit-identical to the per-row crossing
    loops it replaces: same strict-straddle condition, the same
    intercept expression up to commutative float ops, and the same
    strict `x < xc` count parity (searchsorted side='right' excludes
    ties exactly like the old `sub_x < xc`). O(rows x edges)
    vectorized instead of a Python loop per row -- a whole-board
    keep-out or outline paid rows x edges Python iterations here.
    Returns (len(ys), len(sub_x)) bool."""
    from obstacle_map import _scanline_inside_rows
    arrs = [np.asarray(r, dtype=np.float64) for r in rings if len(r) >= 3]
    if not arrs:
        return np.zeros((len(ys), len(sub_x)), dtype=bool)
    ex1 = np.concatenate([a[:, 0] for a in arrs])
    ey1 = np.concatenate([a[:, 1] for a in arrs])
    ex2 = np.concatenate([np.roll(a[:, 0], -1) for a in arrs])
    ey2 = np.concatenate([np.roll(a[:, 1], -1) for a in arrs])
    return _scanline_inside_rows(np.asarray(sub_x, dtype=np.float64),
                                 np.asarray(ys, dtype=np.float64),
                                 ex1, ey1, ex2, ey2)


def _ring_edges(rings):
    """The edges of `rings` as the scanline reads them: (x1, y1, x2, y2), or
    None where no ring is one."""
    arrs = [np.asarray(r, dtype=np.float64) for r in rings if len(r) >= 3]
    if not arrs:
        return None
    return tuple(np.concatenate(v) for v in zip(*[
        (q[:, 0], q[:, 1], np.roll(q[:, 0], -1), np.roll(q[:, 1], -1)) for q in arrs]))


def _rings_inside_window(xs, ys, edges):
    """`_rings_inside_rows` of the rings with the edges `edges` (_ring_edges) on
    the points `xs` x `ys`, a small part of what the rings enclose: True or
    False where no edge comes into it, else the mask, x first. Only the edges
    a scanline of the window can meet to the right of its first point count."""
    if edges is None:
        return False
    x1, y1, x2, y2 = edges
    at = ((np.minimum(y1, y2) <= ys[-1]) & (np.maximum(y1, y2) >= ys[0])
          & (np.maximum(x1, x2) >= xs[0] - 1e-6))
    from obstacle_map import _scanline_inside_rows
    here = tuple(v[at] for v in edges)
    if not (np.minimum(here[0], here[2]) <= xs[-1] + 1e-6).any():
        # (no edge comes into the window: all of it lies on one side)
        return bool(_scanline_inside_rows(xs[:1], ys[:1], *here)[0, 0])
    return _scanline_inside_rows(xs, ys, *here).T


class _PourAbove:
    """A pour of another net that KiCad fills before a zone, as the zone gives
    way to it: the points within `gap` (+ the deflate for the core) of its
    kept fill go. `kept`, a mask on the grid of its model `om`, has its cells
    grown by half a cell (a cell whose centre is not fill may still hold fill
    up to it, so the grown cells hold all of it), and that is held to the gap
    of the pour's outline `rings`, measured exactly -- where the pour fills
    to its outline, as a split plane's island does, its edge IS the outline,
    and a neck of the zone beside it is as wide as KiCad's. `whole`: the pour
    fills its whole outline (a teardrop), and the outline alone is given way
    to. `box` is what it fills, None for nothing."""
    __slots__ = ('kept', 'grid', 'rings', 'edges', 'gap', 'box', 'whole')

    def __init__(self, rings, gap, om=None, kept=None, whole=False):
        self.rings, self.gap, self.kept = rings, gap, kept
        self.whole = whole
        self.edges = [np.array([(*ring[q - 1], *ring[q])
                                for q in range(len(ring))], dtype=float)
                      for ring in rings]
        self.grid = self.box = None
        if whole:
            self.box = (min(x for x, _ in rings[0]),
                        min(y for _, y in rings[0]),
                        max(x for x, _ in rings[0]),
                        max(y for _, y in rings[0]))
            return
        if om is None or kept is None:
            return
        self.grid = (om.x0, om.y0, om.cell, om.nx, om.ny)
        if isinstance(kept, TiledRaster):
            on = kept.value_boxes().get(1)
        else:
            ii = np.flatnonzero(kept.any(axis=1))
            jj = np.flatnonzero(kept.any(axis=0))
            on = (ii[0], ii[-1] + 1, jj[0], jj[-1] + 1) if ii.size else None
        if on:
            self.box = (om.x0 + on[0] * om.cell, om.y0 + on[2] * om.cell,
                        om.x0 + on[1] * om.cell, om.y0 + on[3] * om.cell)

    def window(self, R, x0, y0, step, n_x, n_y):
        """(i0, i1, j0, j1), the points of a grid of `step` from (x0, y0) the
        pour's box can reach at R, or None."""
        if self.box is None:
            return None
        bx0, by0, bx1, by1 = self.box
        i0 = max(0, int((bx0 - R - x0) / step))
        i1 = min(n_x, int((bx1 + R - x0) / step) + 2)
        j0 = max(0, int((by0 - R - y0) / step))
        j1 = min(n_y, int((by1 + R - y0) / step) + 2)
        return (i0, i1, j0, j1) if i0 < i1 and j0 < j1 else None

    def _ring_near(self, xs_, ys_, R):
        """Within R of the pour's outline: inside it (even-odd), or within R
        of an edge."""
        ring_in = _rings_inside_rows(xs_, ys_, self.rings).T
        for ring, ed in zip(self.rings, self.edges):
            # (the edges whose box, R wider, meets the window's points at
            # all: the others' slices below are empty)
            meets = ((np.minimum(ed[:, 0], ed[:, 2]) - R <= xs_[-1])
                     & (np.maximum(ed[:, 0], ed[:, 2]) + R >= xs_[0])
                     & (np.minimum(ed[:, 1], ed[:, 3]) - R <= ys_[-1])
                     & (np.maximum(ed[:, 1], ed[:, 3]) + R >= ys_[0]))
            for q in np.flatnonzero(meets).tolist():
                ax, ay = ring[q - 1]
                ex, ey = ring[q]
                a0 = np.searchsorted(xs_, min(ax, ex) - R)
                a1 = np.searchsorted(xs_, max(ax, ex) + R, 'right')
                b0 = np.searchsorted(ys_, min(ay, ey) - R)
                b1 = np.searchsorted(ys_, max(ay, ey) + R, 'right')
                if a0 >= a1 or b0 >= b1:
                    continue
                ux, uy = ex - ax, ey - ay
                l2 = ux * ux + uy * uy
                X = xs_[a0:a1, None] - ax
                Y = ys_[None, b0:b1] - ay
                t = np.clip((X * ux + Y * uy) / l2, 0.0, 1.0) \
                    if l2 > 0 else 0.0
                ring_in[a0:a1, b0:b1] |= \
                    (X - t * ux) ** 2 + (Y - t * uy) ** 2 < R * R
        return ring_in

    def near(self, x0, y0, step, whole, part, R):
        """The mask of `part` = (i0, i1, j0, j1), points of the grid of
        `step` from (x0, y0), that are given way to at R. `whole` is the
        pour's `window` on that grid: the fill is sampled from its first
        point, so a part of it holds the values the whole would."""
        i0, i1, j0, j1 = part
        xs_ = x0 + (np.arange(i0, i1) + 0.5) * step
        ys_ = y0 + (np.arange(j0, j1) + 0.5) * step
        ring_in = self._ring_near(xs_, ys_, R)
        if self.whole or not ring_in.any():
            return ring_in
        # the kept fill sampled on the window grown by the disc, so fill just
        # past the window's edge grows into it too
        ox, oy, ocell, onx, ony = self.grid
        rad = (R + ocell / 2.0) / step
        pad = int(math.floor(rad)) + 1
        n_x, n_y = i1 - i0, j1 - j0
        di, dj = i0 - whole[0], j0 - whole[2]
        xp = (x0 + (whole[0] + 0.5) * step) \
            + step * np.arange(di - pad, di + n_x + pad)
        yp = (y0 + (whole[2] + 0.5) * step) \
            + step * np.arange(dj - pad, dj + n_y + pad)
        io = np.floor((xp - ox) / ocell).astype(np.int64)
        jo = np.floor((yp - oy) / ocell).astype(np.int64)
        vi = (io >= 0) & (io < onx)
        vj = (jo >= 0) & (jo < ony)
        k = np.zeros((len(xp), len(yp)), dtype=bool)
        if vi.any() and vj.any():
            k[np.ix_(vi, vj)] = self.kept[np.ix_(io[vi], jo[vj])]
        k = _dilate_disc(k, rad)[pad:pad + n_x, pad:pad + n_y]
        return k & ring_in

    def changed(self, was):
        """Boxes (x0, y0, x1, y1) that hold every difference between this
        pour's kept fill and `was`'s, the same pour at other copper: what is
        given way to differs only within the reach of one of them. `was` None:
        a pour that was not there. None when the two are not on one grid. An
        edge of what it fills that moved is a
        box too: a window ends there, all along it."""
        if self.whole:
            return [self.box] if was is None else []
        if was is None:
            was = _PourAbove(self.rings, self.gap)
        if self.kept is was.kept:
            return []
        q = 16                          # (told in blocks of this many cells)
        if self.kept is None or was.kept is None:
            d, grid = ((self.kept, self.grid) if was.kept is None
                       else (was.kept, was.grid))
            blocks = d.blocks(q) if isinstance(d, TiledRaster) else None
        elif self.grid != was.grid:
            return None
        else:
            grid, blocks = self.grid, None
            if isinstance(self.kept, TiledRaster):
                blocks = self.kept.blocks(q, was.kept)
            else:
                d = self.kept ^ was.kept
        ox, oy, c, _onx, ony = grid
        if blocks is None:
            ii, jj = np.nonzero(d)
            w = ony // q + 1
            blocks = [divmod(b, w) for b in
                      np.unique((ii // q) * w + jj // q).tolist()]
        out = []
        for i, j in blocks:
            out.append((ox + i * q * c, oy + j * q * c,
                        ox + (i + 1) * q * c, oy + (j + 1) * q * c))
        if self.box is not None and was.box is not None:
            for k in range(4):
                if self.box[k] != was.box[k]:
                    for b in (self.box, was.box):
                        out.append((b[k], b[1], b[k], b[3]) if k % 2 == 0
                                   else (b[0], b[k], b[2], b[k]))
        return out


def _classes_over(nc, guard_base):
    """The class clearances of `nc` that say anything to a pour kept
    `guard_base` from everything: each is only ever read as the larger of
    the two."""
    return {k: v for k, v in nc.items() if v > guard_base}


def _above_gap(o, guard_base, nc):
    oc = getattr(o, 'clearance', None)
    return max(guard_base, oc if oc is not None else 0.0,
               nc.get(o.net_id, 0.0))


def _above_rings(o):
    return [list(o.polygon)] + [list(h) for h in
                                (getattr(o, 'holes', None) or ())
                                if len(h) >= 3]


def _above_sig(pcb_data, zone, guard_base, nc):
    """What the pours above `zone` are, their fill aside."""
    return tuple((o.net_id, bool(getattr(o, 'teardrop', False)),
                  _above_gap(o, guard_base, nc), _rings_sig(_above_rings(o)))
                 for o in _higher_pours(pcb_data, zone))


def _pours_above(pcb_data, zone, guard_base, nc):
    """The `_PourAbove` of each pour `zone` gives way to, as the board holds
    its fill now, in the order of `_above_sig`. (Highest first: each higher
    pour's model then finds the pours above it already built, and no chain of
    priorities recurses.)"""
    out = []
    for o in _higher_pours(pcb_data, zone):
        rings, gap = _above_rings(o), _above_gap(o, guard_base, nc)
        if getattr(o, 'teardrop', False):
            # a teardrop fills its own small outline: given way to as that
            # outline, with no model of its own -- a board carries them by
            # the thousand, each a model of the whole board
            out.append(_PourAbove(rings, gap, whole=True))
            continue
        om = get_zone_model(pcb_data, o)
        out.append(_PourAbove(rings, gap, om, kept_fill(pcb_data, o, om,
                                                    widest=True)))
    return out


def _geom_dist(g, x, y):
    """Distance from (x, y) to a recorded knock-out's geometry: ('s', ax, ay,
    bx, by, round_ends) a segment (a point when its ends meet; round_ends
    False for an outline's edge, whose ends are corners), ('r', cx, cy, hx,
    hy, c, s) a rectangle of half-sizes hx, hy turned by (cos, sin) =
    (c, s)."""
    if g[0] == 's':
        _k, ax, ay, bx, by = g[:5]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2))
        return math.hypot(x - ax - t * dx, y - ay - t * dy)
    _k, cx, cy, hx, hy, c, s_ = g
    lx = (x - cx) * c + (y - cy) * s_
    ly = -(x - cx) * s_ + (y - cy) * c
    return math.hypot(max(abs(lx) - hx, 0.0), max(abs(ly) - hy, 0.0))


#: The most raster cells a zone model holds whole. A pour of more is made and
#: kept by tiles (tiled_raster): the same cells, a tenth of the memory, and no
#: size past which a pour has no model. (30 M cells take 1.2 GB while they are
#: labelled whole and 0.3 GB a pour afterwards.)
_MAX_CELLS = 30_000_000


def _zone_grid(zone, mth):
    """``(x0, y0, cell, nx, ny)``: the raster a zone model is built on, or
    None for a zone whose outline has no area (KiCad pours nothing there).

    The cell is half the zone's minimum fill width, held to 0.04-0.08 mm. A
    zone over `_MAX_CELLS` at that cell -- a 450 x 480 mm panel's whole-board
    plane is 33.6 M cells at 0.08 mm -- is rastered at the finest cell that
    fits, as long as that still resolves half its minimum width (the
    resolution the rule above already accepts for a coarse zone); past that
    it keeps the cell above, by tiles. It used to get no model there, and
    every reader took such a pour for one that joins all it covers (#2290)."""
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    if not xs:
        return None
    cell = min(0.08, max(0.04, mth / 2.0))

    def grid(c):
        x0, y0 = min(xs) - c, min(ys) - c
        return (x0, y0, c, int((max(xs) - x0) / c) + 2,
                int((max(ys) - y0) / c) + 2)

    g = grid(cell)
    if g[3] * g[4] > _MAX_CELLS:
        c = max(cell, math.sqrt((max(xs) - min(xs)) * (max(ys) - min(ys))
                                / _MAX_CELLS))
        coarse = grid(c)
        while coarse[3] * coarse[4] > _MAX_CELLS:
            c *= 1.002
            coarse = grid(c)
        if c <= mth / 2.0:
            g = coarse
    if g[3] <= 2 or g[4] <= 2:
        return None
    return g


def box_meets_window(box, i0, i1, j0, j1) -> bool:
    """Whether a component's index box (`ZoneFillModel.label_boxes`) and the
    window ``labels[i0:i1, j0:j1]`` share a cell. A window that does not
    meet the box holds no cell of the component."""
    return box[0] < i1 and box[1] > i0 and box[2] < j1 and box[3] > j0


class ZoneFillModel:
    """Reached-fill bitmap for one zone (net + layer + outline)."""

    #: How far from an item's copper a fill cell's centre may lie and the fill
    #: still touch it, in cells: a fill cell holds fill to its edge.
    _touch = 0.5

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
            else (getattr(pcb_data, _NC_ATTR, None) or {})
        zc = zone.clearance if zone.clearance is not None \
            else defaults.PLANE_ZONE_CLEARANCE
        mth = zone.min_thickness if zone.min_thickness is not None \
            else defaults.PLANE_MIN_THICKNESS
        grid = _zone_grid(zone, mth)
        if grid is None:
            return
        x0, y0, cell, nx, ny = grid
        xs = [p[0] for p in zone.polygon]
        ys = [p[1] for p in zone.polygon]
        self.x0, self.y0, self.cell = x0, y0, cell
        self.nx, self.ny = nx, ny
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

        # Two masks, stamped together (#1608). `free`: the cell centre is at
        # least the clearance from every foreign edge and inside the outline
        # -- where fill may lie. `core`: at least clearance + min_thickness/2
        # -- KiCad's DEFLATED fill, the erosion half of its min-thickness
        # opening, computed exactly at each of its sample points (half a
        # cell apart) from the same distances rather than by a raster
        # structuring element. The old raster opening (1-cell plus at
        # min_thickness 0.1) passed a 45-degree channel down to ~0.08 mm and
        # missed axis-aligned ones up to ~0.14 mm. The deflate stops 0.5 um
        # short of min_thickness/2: KiCad 10.0.3 keeps a neck 1 um under
        # min_thickness and drops one 2 um under. A conservative model has
        # no separate core: its `free` already is one.
        _er = 0.0 if self.conservative else max(0.0, mth / 2.0 - 0.0005)
        # Whether a piece too small for KiCad to pour could hold anything.
        _judge = 2.0 * mth > _SMALLEST_ITEM + 1e-9
        # (a pour kept by tiles: its knock-outs are only gathered below, and
        # stamped tile by tile once they are all there, _build_by_tiles)
        tiled = nx * ny > _MAX_CELLS
        free = None if tiled else np.ones((nx, ny), dtype=bool)
        core = None if self.conservative else True   # allocated below
        # `guard` is the clearance the CURRENT object is stamped at. Base =
        # max(zone clearance, THIS zone's net class) -- the zone's own side of
        # every pair, so each loop below only has to add the foreign side.
        # Each loop raises it per-object to KiCad's real pairwise rule
        # (#483 item 5 / audit H2), mirroring _neck_plane_segments'
        # _pair_clearance: max(zc, class(zone net), class(foreign net),
        # pad override). Two live per-object terms:
        #   - pad local override (#326): a 0.8mm fiducial keep-clear stamped
        #     at a flat 0.2 zc over-credits fill the refill carves away.
        #   - foreign NET CLASS: on honor-classes chains (no --clearance
        #     ceiling) a foreign net with a LOOSER class carves more than the
        #     zone clearance alone, so the model predicted fill KiCad does not
        #     produce. Inert on clamped chains, where the ceiling caps the map.
        guard_base = max(zc, _nc.get(net_id, 0.0))
        guard = guard_base

        cxs = x0 + (np.arange(nx) + 0.5) * cell   # cell-center coords
        cys = y0 + (np.arange(ny) + 0.5) * cell
        # The core is sampled `sub` times finer than the fill grid: a channel
        # a little wider than min_thickness holds core only in a strip
        # narrower than a cell, which a grid of cell spacing can miss.
        sub = _CORE_SUB if core is not None else 1
        fc = cell / sub
        fnx, fny = nx * sub, ny * sub
        fxs = x0 + (np.arange(fnx) + 0.5) * fc
        fys = y0 + (np.arange(fny) + 0.5) * fc
        if core is not None and not tiled:
            core = np.ones((fnx, fny), dtype=bool)
        _carves, _clips, _outer_rings = [], [], []
        # every even-odd clip, on the fill grid (the updater's static base)
        clipmask = np.ones((nx, ny), dtype=bool) \
            if core is not None and not tiled else None
        gx1, gy1 = x0 + nx * cell, y0 + ny * cell

        def _gi(v, o):
            return int((v - o) / cell)

        def _win(lo_x, hi_x, lo_y, hi_y, step, n_x, n_y):
            return (max(0, int((lo_x - x0) / step)),
                    min(n_x, int((hi_x - x0) / step) + 2),
                    max(0, int((lo_y - y0) / step)),
                    min(n_y, int((hi_y - y0) / step) + 2))

        def _carve(geom, bx0, by0, bx1, by1, R):
            """Keep-out of the object `geom` (see _geom_dist), whose extent
            is the box bx0..bx1 x by0..by1: `free` loses the cells within R
            of it, the core those within R + the deflate. Recorded for the
            pinch bridge and the updater."""
            if core is not None or tiled:
                m = R + _er + _PINCH_REACH      # near enough to matter
                if (bx1 + m >= x0 and bx0 - m <= gx1
                        and by1 + m >= y0 and by0 - m <= gy1):
                    _carves.append((geom, bx0, by0, bx1, by1, R))
            if not tiled:
                _stamp_ko(geom, bx0, by0, bx1, by1, R)

        def _stamp_ko(geom, bx0, by0, bx1, by1, R, coarse=True, fine=True):
            """`_carve`'s stamps: `coarse`, the fill-grid one (`free`, where
            the core is sampled finer or there is none); `fine`, the core
            grid's (the core, and `free` too where the grids are one)."""
            def d2f(X, Y):
                return _geom_d2(geom, X, Y)
            if core is None or sub > 1:
                if coarse:
                    i0, i1, j0, j1 = _win(bx0 - R, bx1 + R, by0 - R, by1 + R,
                                          cell, nx, ny)
                    if i0 < i1 and j0 < j1:
                        free[i0:i1, j0:j1] &= \
                            d2f(cxs[i0:i1, None], cys[None, j0:j1]) >= R * R
                if core is None:
                    return
            if not fine:
                return
            Rc = R + _er
            i0, i1, j0, j1 = _win(bx0 - Rc, bx1 + Rc, by0 - Rc, by1 + Rc,
                                  fc, fnx, fny)
            if i0 >= i1 or j0 >= j1:
                return
            d2 = d2f(fxs[i0:i1, None], fys[None, j0:j1])
            core[i0:i1, j0:j1] &= d2 >= Rc * Rc
            if sub == 1:
                free[i0:i1, j0:j1] &= d2 >= R * R

        def _carve_many(ops):
            """`_carve` of each op of `ops`: the same records, in order, and
            the same stamps. A stamp ANDs a window of a mask, so the order
            the stamps land in changes nothing; so segment knock-outs (every
            foreign via and track is one) whose windows have one shape are
            measured together (`_seg_d2_many`, element for element the
            arithmetic of `_geom_d2`), not in a small numpy round each --
            on a board of 10^5 tracks and vias that round was most of a
            build. Fewer than _CARVE_BATCH_MIN ops are carved one by one."""
            if len(ops) < _CARVE_BATCH_MIN or tiled:
                for op in ops:
                    _carve(*op)
                return
            jobs = {}
            for op in ops:
                geom, bx0, by0, bx1, by1, R = op
                if geom[0] != 's':
                    _carve(*op)
                    continue
                if core is not None:
                    m = R + _er + _PINCH_REACH      # (as _carve records)
                    if (bx1 + m >= x0 and bx0 - m <= gx1
                            and by1 + m >= y0 and by0 - m <= gy1):
                        _carves.append((geom, bx0, by0, bx1, by1, R))
                ax, ay = geom[1], geom[2]
                ux, uy = geom[3] - ax, geom[4] - ay
                prm = (ax, ay, ux, uy, ux * ux + uy * uy)
                along = prm[4] > 0
                if core is None or sub > 1:
                    i0, i1, j0, j1 = _win(bx0 - R, bx1 + R, by0 - R, by1 + R,
                                          cell, nx, ny)
                    if i0 < i1 and j0 < j1:
                        jobs.setdefault((False, i1 - i0, j1 - j0, along),
                                        []).append((i0, j0, prm, R * R, None,
                                                    op))
                    if core is None:
                        continue
                Rc = R + _er
                i0, i1, j0, j1 = _win(bx0 - Rc, bx1 + Rc, by0 - Rc, by1 + Rc,
                                      fc, fnx, fny)
                if i0 >= i1 or j0 >= j1:
                    continue
                jobs.setdefault((True, i1 - i0, j1 - j0, along), []).append(
                    (i0, j0, prm, Rc * Rc, R * R if sub == 1 else None, op))
            for (fine, h, w, along), lst in jobs.items():
                xs, ys = (fxs, fys) if fine else (cxs, cys)
                tgt = core if fine else free
                if len(lst) == 1:
                    _stamp_ko(*lst[0][5], coarse=not fine, fine=fine)
                    continue
                ah, aw = np.arange(h), np.arange(w)
                step = max(1, _CARVE_BATCH_CELLS // (h * w))
                for c in range(0, len(lst), step):
                    part = lst[c:c + step]
                    i0s = np.fromiter((p[0] for p in part), np.int64, len(part))
                    j0s = np.fromiter((p[1] for p in part), np.int64, len(part))
                    prm = np.array([p[2] for p in part], dtype=np.float64)
                    k3 = (slice(None), None, None)
                    d2 = _seg_d2_many(
                        prm[:, 0][k3], prm[:, 1][k3], prm[:, 2][k3],
                        prm[:, 3][k3], prm[:, 4][k3],
                        xs[i0s[:, None] + ah][:, :, None],
                        ys[j0s[:, None] + aw][:, None, :], along)
                    rr = np.fromiter((p[3] for p in part), np.float64,
                                     len(part))
                    hit = d2 >= rr[k3]
                    for k, (i0, j0, _p, _r, rr2, _o) in enumerate(part):
                        tgt[i0:i0 + h, j0:j0 + w] &= hit[k]
                        if rr2 is not None:
                            free[i0:i0 + h, j0:j0 + w] &= d2[k] >= rr2

        def _and_fine(mask, i0=0, j0=0):
            """core &= `mask` (a fill-grid window at i0, j0) at the core's
            resolution. Exact for an even-odd clip: a core sample its fill
            cell misjudges lies within 0.36 cell of the ring, and the ring's
            own band stamp (the deflate reaches further) removes it from the
            core either way."""
            n_i, n_j = mask.shape
            for a in range(sub):
                for b in range(sub):
                    core[i0 * sub + a:(i0 + n_i) * sub:sub,
                         j0 * sub + b:(j0 + n_j) * sub:sub] &= mask

        def _clip(rings, keep_inside, box=None):
            """`free` and the core keep only the cells inside (keep_inside)
            or outside the even-odd union of `rings`, within `box`
            (lo_x, hi_x, lo_y, hi_y; None = the whole grid). The caller
            stamps the rings' band."""
            if box is None:
                i0, i1, j0, j1 = 0, nx, 0, ny
            else:
                i0, i1, j0, j1 = _win(*box, cell, nx, ny)
            if i0 >= i1 or j0 >= j1:
                return
            if core is not None or tiled:
                _clips.append((rings, keep_inside,
                               min(q[0] for r in rings for q in r),
                               min(q[1] for r in rings for q in r),
                               max(q[0] for r in rings for q in r),
                               max(q[1] for r in rings for q in r)))
            if tiled:
                return
            ins = _rings_inside_rows(cxs[i0:i1], cys[j0:j1], rings).T
            if not keep_inside:
                ins = ~ins
            free[i0:i1, j0:j1] &= ins
            if core is not None:
                clipmask[i0:i1, j0:j1] &= ins
                _and_fine(ins, i0, j0)

        def _stamp_disc(px, py, r):
            _carve(('s', px, py, px, py, True), px, py, px, py,
                   r + guard + _cm)

        def _stamp_rect(px, py, hx, hy, r_extra=0.0):
            # rounded-rect keep-out: distance from cell center to the rect
            _carve(('r', px, py, hx, hy, 1.0, 0.0),
                   px - hx, py - hy, px + hx, py + hy, r_extra + guard + _cm)

        def _stamp_capsule(x1, y1, x2, y2, r, round_ends=True):
            # Exact capsule keep-out (distance to the segment), in pieces of
            # at most _CAPSULE_PIECE mm so a long diagonal does not pay for
            # its whole bounding box. It used to be a disc every 0.9 cell:
            # ~1 um under the capsule and one Python call per disc.
            for op in _capsule_ops(x1, y1, x2, y2, r + guard + _cm,
                                   round_ends):
                _carve(*op)

        def _stamp_hole(p, g):
            # A pad's drill (a slot is a capsule) kept `g` away: KiCad's hole
            # knock-out. `guard` is restored after.
            nonlocal guard
            _g0 = guard
            guard = g
            (ax, ay), (bx, by), hr = pad_drill_capsule(p)
            _stamp_capsule(ax, ay, bx, by, hr)
            guard = _g0

        def _stamp_poly(ring):
            """Polygon keep-out: block cell centers inside the ring (even-odd)
            or within `guard` of an edge -- the same rule the copperpour
            keep-out stamp uses, applied to a custom pad's real outline."""
            rxs = [q[0] for q in ring]
            rys = [q[1] for q in ring]
            _clip([ring], False, (min(rxs), max(rxs), min(rys), max(rys)))
            for k in range(len(ring)):
                rx1, ry1 = ring[k]
                rx2, ry2 = ring[(k + 1) % len(ring)]
                _stamp_capsule(rx1, ry1, rx2, ry2, 0.0, False)

        def _stamp_ring_band(ring):
            """Keep-out BAND along a ring's boundary, interior untouched (#505).

            For a milled inner contour the copper is routed away along the LINE,
            so the pour pulls back from it on BOTH sides -- but the inside is
            still board (these contours enclose pads by definition), so the
            even-odd interior pass _stamp_poly does would wrongly erase the whole
            plane. Only the guard band is stamped."""
            for k in range(len(ring)):
                rx1, ry1 = ring[k]
                rx2, ry2 = ring[(k + 1) % len(ring)]
                _stamp_capsule(rx1, ry1, rx2, ry2, 0.0, False)

        def _stamp_rot_rect(px, py, hx, hy, ang_deg):
            # exact rotated-rect keep-out: rotate cell centers into the
            # pad frame, then the same rounded-rect distance as _stamp_rect
            rad = math.radians(ang_deg)
            ca, sa = math.cos(rad), math.sin(rad)
            reach = math.hypot(hx, hy)
            _carve(('r', px, py, hx, hy, ca, sa),
                   px - reach, py - reach, px + reach, py + reach,
                   guard + _cm)

        def _stamp_pad(p):
            """Shape-faithful pad keep-out. The old bounding-RECT stamp
            carved phantom corners on round pads -- a 3.3mm circle mounting
            pad grew ~2.75mm^2 of false carve, and rings of those squares
            walled off 9.4% of quickfeather's real In1.Cu fill (the pinch
            false-negatives that drove phantom pad repairs, doubled vias,
            and the /PDM.DATA rip). Circle -> disc, oval -> capsule (along
            the pad's long axis, honoring rect_rotation), rect/roundrect ->
            rect (rotated when rect_rotation is set; roundrect's corner
            radius over-carves only micro-slivers). Custom pads keep the
            bbox rect: their true outline is not modeled here (mic-ring
            class) -- a documented over-approximation."""
            px, py = p.global_x, p.global_y
            hx, hy = p.size_x / 2.0, p.size_y / 2.0
            rot = getattr(p, 'rect_rotation', 0.0) or 0.0
            polys = getattr(p, 'polygons', None)
            if polys:
                # Custom pads: the parser provides the REAL copper outline(s)
                # in board mm (#188) -- rasterize those instead of the bbox
                # (the bbox walled off finger channels and, mic-ring class,
                # entombed everything inside ring pads).
                for ring in polys:
                    if len(ring) >= 3:
                        _stamp_poly(ring)
                return
            if p.shape == 'circle' or (p.shape == 'oval'
                                       and abs(hx - hy) < 1e-9):
                _stamp_disc(px, py, max(hx, hy))
            elif p.shape == 'oval':
                r = min(hx, hy)
                ex, ey = (hx - r, 0.0) if hx >= hy else (0.0, hy - r)
                if rot:
                    rad = math.radians(rot)
                    ca, sa = math.cos(rad), math.sin(rad)
                    ex, ey = ex * ca - ey * sa, ex * sa + ey * ca
                _stamp_capsule(px - ex, py - ey, px + ex, py + ey, r)
            elif rot:
                _stamp_rot_rect(px, py, hx, hy, rot)
            else:
                _stamp_rect(px, py, hx, hy)

        # Foreign copper on this layer + every via/through barrel. `guard` is
        # rebound per object to the pairwise clearance and restored after each
        # loop (the closure reads the CURRENT binding).
        # The copper this model is stamped from is kept (_Copper), so a cached
        # model can tell whether the board's has moved on (_model_is_current).
        # A small pour is carved by what comes near it alone.
        self._copper = _copper(pcb_data)
        _reach = _knock_reach(guard_base, _nc, _hc) + _cm + _er
        _ops = []
        for _k in self._copper.near(net_id, layer, (x0, y0, gx1, gy1), _reach):
            _ops.extend(_foreign_ops(_k, guard_base, _nc, _hc, _cm))
        _carve_many(_ops)
        del _ops
        _n_dyn = len(_carves)
        from kicad_parser import pad_zone_connection
        _spoked = []
        for plist in (self._copper.pads_near(pcb_data, (x0, y0, gx1, gy1), _reach),):
            for p in plist:
                own = pad_zone_connection(p, zone) if p.net_id == net_id else None
                if own in ('solid', 'thermal'):
                    if own == 'thermal' and thermals and core is None \
                            and (layer in p.layers or '*.Cu' in p.layers):
                        _spoked.append(p)
                    continue
                is_th = p.drill and p.drill > 0
                on_layer = (layer in p.layers or '*.Cu' in p.layers)
                if not is_th and not on_layer:
                    continue
                if own is not None:
                    # Own pad with zone connection NONE (a solder jumper's
                    # GND half): KiCad's filler knocks it out like foreign
                    # copper, at max(zone clearance, physical_clearance rule)
                    # -- the zone's own clearance here, no class pairing.
                    guard = zc
                else:
                    # Per-pad clearance override (#326): KiCad's filler (and
                    # its hole_clearance rule) honors it, so stamp this pad at
                    # max(zc, class pair, override). The closure guard is
                    # rebound for the stamps below and restored after the loop.
                    guard = max(guard_base,
                                _nc.get(p.net_id, 0.0),
                                getattr(p, 'local_clearance', 0.0) or 0.0)
                if p.pad_type == 'np_thru_hole':
                    # KiCad (probed on 10.0.3): an NPTH's hole is kept the
                    # HOLE clearance away, not the zone clearance -- declared
                    # 0 pours to the hole wall -- and only an NPTH whose
                    # pad is larger than its drill flashes copper, kept the
                    # clearance away like any pad.
                    _stamp_hole(p, _hc)
                    if _npth_flashes(p):
                        _stamp_pad(p)
                    continue
                if is_th and not on_layer:
                    # a plated hole with no pad on this layer
                    _stamp_hole(p, max(_hc, guard))
                    continue
                if is_th and p.net_id != net_id and _hc > 0:
                    _stamp_hole(p, _hc)
                _stamp_pad(p)
        guard = guard_base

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
        _gave_way = []          # (fine window, mask) the bridge must not cross

        # (highest first: each higher pour's model then finds the pours above
        # it already built, and no chain of priorities recurses)
        _above = _pours_above(pcb_data, zone, guard_base, _nc)
        for a in () if tiled else _above:
            R = a.gap + _cm
            w = a.window(R, x0, y0, cell, nx, ny)
            if w is not None:
                i0, i1, j0, j1 = w
                free[i0:i1, j0:j1] &= ~a.near(x0, y0, cell, w, w, R)
            if core is None:
                continue
            Rc = a.gap + _er
            w = a.window(Rc, x0, y0, fc, fnx, fny)
            if w is None:
                continue
            i0, i1, j0, j1 = w
            core[i0:i1, j0:j1] &= ~a.near(x0, y0, fc, w, w, Rc)
            _gave_way.append((i0, i1, j0, j1, a.near(x0, y0, fc, w, w, a.gap)))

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
        # keep-out edge, and the global min-thickness OPENING below now
        # handles the boundary rim (the old explicit mth/2 rim here would
        # double-count it).
        rim = _cm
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
            kxs = [p[0] for r in rings for p in r]
            kys = [p[1] for r in rings for p in r]
            _clip(rings, False, (min(kxs), max(kxs), min(kys), max(kys)))
            if rim + _er > 0:
                # the boundary rim: `rim` for a conservative model, the
                # core's deflate for the default one (guard 0: fill may touch
                # a keep-out edge)
                guard = 0.0
                for r in rings:
                    for k in range(len(r)):
                        rx1, ry1 = r[k]
                        rx2, ry2 = r[(k + 1) % len(r)]
                        _stamp_capsule(rx1, ry1, rx2, ry2, 0.0, False)
                guard = guard_base

        # Every Edge.Cuts item below is kept at KiCad's edge gap: the
        # filler knocks each one out at that gap before the min-thickness
        # opening, so a strip between the edge and a pad that is thinner than
        # min_thickness pours nothing. The gap is the edge clearance ALONE
        # (#1643, probed on kicad-cli 10.0.6): the board's rule, or the
        # .kicad_dru edge_clearance rule binding this zone on this layer --
        # never the zone's, its class's or a clearance rule's value, and
        # measured from the edge line's centre whatever its width.
        guard = zone_edge_gap(pcb_data, net_id, layer)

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
        if _outers:
            if core is not None or tiled:
                _outer_rings.extend(_outers)
            if not tiled:
                _on_board = np.zeros((ny, nx), dtype=bool)
                for _o in _outers:
                    _on_board |= _rings_inside_rows(cxs, cys, [_o])
                free &= _on_board.T
                if core is not None:
                    clipmask &= _on_board.T
                    _and_fine(_on_board.T)
            for _o in _outers:
                _stamp_ring_band(_o)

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
                _stamp_poly(_cut)

        # Milled INNER contours (#505): Edge.Cuts geometry that is not a hole
        # and not an outer ring -- a pad-containing inner outline reclassified
        # by drop_pad_containing_cutouts. KiCad mills along the line, so the
        # pour pulls back from BOTH sides of it; but the interior is board (it
        # encloses pads by definition), so this is a BAND, never the even-odd
        # fill _stamp_poly applies to a real opening. Without it the model
        # predicts pour straight across the mill line -- on crkbd, across the
        # gap between the two keyboard halves -- and the fill-aware via
        # preference then steers plane taps onto copper that fab removes.
        for _ec in (getattr(pcb_data.board_info, 'board_edge_contours', None)
                    or []):
            if len(_ec) >= 3:
                _stamp_ring_band(_ec)
        guard = guard_base

        # Outline clip (#556: scanline kernel, bit-identical to the old
        # per-row ray cast -- see _rings_inside_rows), even-odd over the
        # outline AND its cut-outs (Zone.holes): KiCad never fills a hole.
        _clip([zone.polygon] + list(getattr(zone, 'holes', None) or ()), True)
        if self.conservative or core is not None:
            # KiCad deflates the fill at the zone's own outline and cut-outs
            # too: a conservative model keeps its `_cm` inside them, the
            # default model's core its `_er` (guard 0 leaves `free` alone).
            guard = 0.0
            for _r in [zone.polygon] + list(getattr(zone, 'holes', None) or ()):
                if len(_r) >= 3:
                    _stamp_ring_band(_r)
            guard = guard_base

        # Label the fill into components. Two items are fill-connected iff
        # they touch the SAME component -- the whole parity fix. (No
        # anchor/flood step: seeding from the net's own copper is circular --
        # an isolated via's island contains the via.) Without scipy (KiCad's
        # bundled Python has none: the GUI's grader) a row-run union-find
        # labels the same components.
        if core is None:
            # The rings round the pads joined by spokes, last: a spoke lies
            # across its pad's ring, and only foreign copper stops it.
            if tiled:
                _inc = _Inc(clip=self._clip_tiles(_clips, _outer_rings))
                _was = free = self._free_tiles(_inc, _carves, _above, _cm)
                del _carves[:], _clips[:]
            elif _spoked:
                _was = free.copy()
            if _spoked:
                for p in _spoked:
                    guard = thermal_relief(p, zone)[0]
                    _stamp_pad(p)
                guard = guard_base
                if tiled:
                    _inc.clip = self._clip_tiles(_clips, (), free)
                    free = self._free_tiles(_inc, _carves)
            # conservative: `free` is already the core, 4-connected
            _most = int(math.ceil(mth / cell - 1e-9)) if _judge else None
            if tiled:
                got, small, _k = _tile_pieces(free, False, _most)
                self._n = got.n
                self.labels = got.ids.mapped(
                    np.where(small[got.number], 0, got.number), np.int32)
            elif _HAS_SCIPY:
                self.labels, self._n = _ndi.label(free)
            else:
                self.labels, self._n = _label_components(free)
            if _judge and not tiled:
                small = _small_pieces(self.labels, self._n, _most)
                if small.any():
                    self.labels[small[self.labels]] = 0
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
        eight = rho > 0 or fc * math.sqrt(2.0) <= 2.0 * _er + 1e-9
        if not tiled:
            links = _dilate_disc(core, rho / fc) if rho > 0 else core
            _bridge_round_pinches(links, _carves, _clips, _outer_rings,
                                  x0, y0, fc, _er)
        # (a pinch the bridge joins never runs through a higher pour's fill)
        for i0, i1, j0, j1, gm in _gave_way:
            links[i0:i1, j0:j1] &= ~gm
        self._eight, self._sub = eight, sub
        self._min_cells = mth / cell
        # The inflate half: `links` is the core grown by the deflate, short of
        # half a sample's diagonal, so it is KiCad's fill already; each fill
        # cell within _FILL_SLACK of it carries its label too, so a query at an
        # item's edge still finds the fill lapping it. (It was half the minimum
        # width once more: at a minimum of 2 mm the fill reached 1 mm past
        # KiCad's, and a via standing out there read as on the plane.) A free
        # cell no core cell reaches is a sliver KiCad's opening removes.
        self._spread = min((mth / 2.0) / cell + 0.5, _FILL_SLACK)
        # The pieces KiCad pours nothing of (_small_pieces): the grown core's
        # that many samples across or more are kept, each as much wider than
        # its core as the core was grown. A core is as wide as its outermost
        # samples lie apart, or up to two steps wider: one that may be too small
        # goes. None = none is looked for.
        self._small = (int(math.ceil(mth / fc - 1e-9)) + 1
                       + 2 * (int(math.floor(rho / fc)) if rho > 0 else 0)
                       ) if _judge else None
        # A model the board's own rules were read for can be brought up to
        # later copper in place of a rebuild (updated).
        keep = (eight and net_clearances is None and hole_clearance is None)
        inc = _Inc(clips=_clips, outer_rings=_outer_rings, er=_er, fc=fc,
                   rho=rho, above=_above)
        if tiled:
            self._build_by_tiles(inc, _carves)
        else:
            c, first = self._label(links, free, keep, self._beside(_above, fc, _er))
            if keep and first is not None:
                inc.links, inc.free, inc.clip = _Bits(links), _Bits(free), _Bits(clipmask)
                inc.c, inc.first = _narrow(c, self._n), first
            else:
                keep, inc.free = False, _Bits(free)
        self.ok = True
        self._free = None if keep else inc.free
        if keep:
            inc.static_ops, inc.index = _carves[_n_dyn:], None
            inc.guard_base, inc.hc = guard_base, _hc
            inc.nc = _classes_over(_nc, guard_base)
            inc.above_sig = _above_sig(pcb_data, zone, guard_base, _nc)
            inc.sig = _static_sig(pcb_data, zone)
            self._inc = inc

    def _beside(self, above, fc, er):
        """The windows of the core's samples where a pour this one gives way to
        may bound its pieces: the boxes of those pours' outlines, a gap wider.
        A small piece is not judged there. How far such a pour's fill reaches is
        known to a cell only, and KiCad cuts it out of a fill already opened
        once and joins what is near before it looks at the size again."""
        out = []
        for a in above if self._small else ():
            R = a.gap + er + 2.0 * fc
            xs = [q[0] for q in a.rings[0]]
            ys = [q[1] for q in a.rings[0]]
            out.append((int(math.floor((min(xs) - R - self.x0) / fc)),
                        int(math.ceil((max(xs) + R - self.x0) / fc)),
                        int(math.floor((min(ys) - R - self.y0) / fc)),
                        int(math.ceil((max(ys) + R - self.y0) / fc))))
        return out

    def _label(self, links, free, keep=False, beside=None):
        """Set `labels` (and the component count) from the dilated core
        `links` and the `free` mask. Returns (the fill cells' core labels
        before the inflate, the first core sample of each label or None):
        what the updater keeps, the second only with `keep`. `beside`: the
        small pieces KiCad pours nothing of go first, out of `links` itself,
        but in these windows (_beside); None = they are gone already."""
        sub = self._sub
        if _HAS_SCIPY:
            labels, self._n = _ndi.label(
                links, structure=(np.ones((3, 3), dtype=bool)
                                  if self._eight else None))
        else:
            labels, self._n = _label_components(links, eight=self._eight)
        if self._small and beside is not None:
            small = _small_pieces(labels, self._n, self._small, beside=beside)
            if small.any():
                links[small[labels]] = False
                kept = ~small
                kept[0] = False
                labels = np.where(kept, np.cumsum(kept), 0).astype(
                    labels.dtype)[labels]
                self._n = int(kept.sum())
        first = _first_cells(labels, self._n) if keep else None
        if sub > 1:
            # a fill cell carries the largest core label among its samples
            _c = labels[0::sub, 0::sub].copy()
            for _a in range(sub):
                for _b in range(sub):
                    if _a or _b:
                        np.maximum(_c, labels[_a::sub, _b::sub], out=_c)
            labels = _c
        c = labels
        labels = _spread_labels(c, self._spread)
        labels[~free] = 0
        self.labels = labels
        return c, first

    # -- a pour too large to be held whole ----------------------------------
    #
    # Each tile's rasters are made from the knock-outs that reach it, as the
    # updater below makes a window's, and only the labels are found over all
    # of them (tiled_raster.label_tiles): the cells and the numbers are those
    # of the whole-raster build, which `_MAX_CELLS` alone sets apart.

    def _clip_tiles(self, clips, outers, clip=None):
        """Inside the board and the outline, outside every cut-out and keep-out
        (`clips`, `outers` as the build gathers them), on the fill cells:
        what is left of `clip`, or of everything."""
        clip = clip.copy() if clip is not None else \
            TiledRaster((self.nx, self.ny), bool, value=True)
        x0, y0, cell, nx, ny = self.x0, self.y0, self.cell, self.nx, self.ny
        cxs = x0 + (np.arange(nx) + 0.5) * cell
        cys = y0 + (np.arange(ny) + 0.5) * cell

        def inside(rings, bx0, by0, bx1, by1):
            """{a tile: True, or the mask of its cells inside `rings`, read
            even-odd, whose box is given}, of the tiles that have some."""
            edges, out = _ring_edges(rings), {}
            for k, _part, _here in clip.met(
                    max(0, int((bx0 - x0) / cell) - 1), min(nx, int((bx1 - x0) / cell) + 2),
                    max(0, int((by0 - y0) / cell) - 1), min(ny, int((by1 - y0) / cell) + 2)):
                if clip.tiles[k] is not False:
                    i0, i1, j0, j1 = clip.box(k)
                    out[k] = _rings_inside_window(cxs[i0:i1], cys[j0:j1], edges)
            return {k: got for k, got in out.items() if got is not False}

        def keep(on):
            for k, t in enumerate(clip.tiles):
                got = on.get(k, False)
                if t is not False and got is not True:
                    clip.tiles[k] = False if got is False else packed(clip.get(*clip.box(k)) & got, bool)
        for rings, keep_inside, *box in clips:
            on = inside(rings, *box)
            if keep_inside:
                keep(on)
                continue
            for k, got in on.items():
                clip.tiles[k] = False if got is True else packed(clip.get(*clip.box(k)) & ~got, bool)
        if outers:
            on = {}
            for o in outers:
                xs, ys = [q[0] for q in o], [q[1] for q in o]
                for k, got in inside([o], min(xs), min(ys), max(xs), max(ys)).items():
                    was = on.get(k, False)
                    on[k] = got if was is False else True if got is True or was is True else was | got
            keep(on)
        return clip

    def _ops_by_tile(self, ops, reach, side):
        """{a tile's place: the knock-outs of `ops` that come within `reach`
        and their own radius of it} for tiles of `side` fill cells."""
        size, across = side * self.cell, -(-self.ny // side)
        most = -(-self.nx // side) - 1, across - 1
        out = {}
        if not ops:
            return out
        b = np.array([op[1:] for op in ops], dtype=np.float64)
        m = b[:, 4] + reach
        span = [np.clip(np.floor((v - o) / size), 0, hi).astype(int).tolist()
                for v, o, hi in ((b[:, 0] - m, self.x0, most[0]), (b[:, 2] + m, self.x0, most[0]),
                                 (b[:, 1] - m, self.y0, most[1]), (b[:, 3] + m, self.y0, most[1]))]
        for op, p0, p1, q0, q1 in zip(ops, *span):
            for p in range(p0, p1 + 1):
                for q in range(q0, q1 + 1):
                    out.setdefault(p * across + q, []).append(op)
        return out

    def _ways_by_tile(self, ways, raster, halo=0):
        """{a tile's place in `raster`, of fill cells: those of `ways` (a pour
        above, its window on the fill grid, on the core's) that reach within
        `halo` cells of it}"""
        out, sub = {}, _CORE_SUB
        for w in ways:
            its = [w[1]] if w[1] is not None else []
            if w[2] is not None:
                its.append((w[2][0] // sub, -(-w[2][1] // sub), w[2][2] // sub, -(-w[2][3] // sub)))
            for k in {k for i0, i1, j0, j1 in its for k, _part, _here in raster.met(
                    max(0, i0 - halo), min(self.nx, i1 + halo), max(0, j0 - halo), min(self.ny, j1 + halo))}:
                out.setdefault(k, []).append(w)
        return out

    def _free_tiles(self, inc, ops, above=(), margin=0.0):
        """`_free_window` of every tile of `inc.clip`."""
        free = inc.clip.copy()
        near = self._ops_by_tile(ops, 2.0 * self.cell, free.side)
        ways = self._ways_by_tile([(a, a.window(a.gap + margin, self.x0, self.y0, self.cell, self.nx, self.ny), None)
                                   for a in above], free)
        for k in sorted(near.keys() | ways.keys()):
            if free.tiles[k] is not False:
                free.tiles[k] = packed(self._free_window(
                    inc, near.get(k, ()), *free.box(k), ways.get(k, ()), margin), bool)
        return free

    def _ways(self, above, fc, er):
        """[(a pour above, its window on the fill grid, on the core's)] of
        those that reach this one."""
        sub, out = self._sub, []
        for a in above:
            wf = a.window(a.gap, self.x0, self.y0, self.cell, self.nx, self.ny)
            wc = a.window(a.gap + er, self.x0, self.y0, fc, self.nx * sub, self.ny * sub)
            if wf is not None or wc is not None:
                out.append((a, wf, wc))
        return out

    def _build_by_tiles(self, inc, ops):
        """The rasters and the labels of the default model from its knock-outs
        `ops` and what `inc` holds of the build so far."""
        sub, fc, er = self._sub, inc.fc, inc.er
        shape = self.nx * sub, self.ny * sub
        inc.clip = self._clip_tiles(inc.clips, inc.outer_rings)
        side = inc.clip.side
        inc.free = TiledRaster((self.nx, self.ny), bool, side)
        inc.links = TiledRaster(shape, bool, side * sub)
        painted = _Painted(shape, side * sub)
        _bridge_round_pinches(painted, ops, inc.clips, inc.outer_rings,
                              self.x0, self.y0, fc, er)
        halo = int(math.floor(inc.rho / fc)) + 2 if inc.rho > 0 else 2
        near = self._ops_by_tile(ops, er + halo * fc, side)
        ways = self._ways_by_tile(self._ways(inc.above, fc, er), inc.free, halo)
        for k, i0, i1, j0, j1 in inc.free.boxes_of_tiles():
            mine, met, cells = near.get(k, ()), ways.get(k, ()), painted.of.get(k, ())
            a0, a1, b0, b1 = i0 * sub, i1 * sub, j0 * sub, j1 * sub
            one = inc.clip.one_value(max(0, i0 - halo), min(self.nx, i1 + halo),
                                     max(0, j0 - halo), min(self.ny, j1 + halo))
            if one is not None and not len(cells) and (one is False or not (mine or met)):
                inc.links.tiles[k] = inc.free.tiles[k] = one     # (nothing is here)
                continue
            inc.links.tiles[k] = packed(self._links_window(
                inc, a0, a1, b0, b1, met, mine, cells)[0], bool)
            inc.free.tiles[k] = packed(self._free_window(
                inc, mine, i0, i1, j0, j1, met), bool)
        self._label_by_tiles(inc, self._beside(inc.above, fc, er))

    def _label_by_tiles(self, inc, beside=None):
        """`_label` of the rasters `inc` keeps by tiles: `labels`, the count,
        `inc.c` and `inc.first`."""
        sub = self._sub
        got, small, kept = _tile_pieces(inc.links, self._eight,
                                        self._small if beside is not None else None, beside or ())
        number = got.number
        inc.first, self._n = got.first, got.n
        if small.any():
            # (KiCad pours nothing of these: out of the core, and of the count)
            gone = small[number]
            for k, t in enumerate(got.ids.tiles):
                if gone[t[0] if isinstance(t, tuple) else t].any():
                    box = inc.links.box(k)
                    inc.links.put(*box, inc.links.get(*box) & ~gone[got.ids.get(*box)])
            number = kept[number]
            inc.first = got.first[~small]
            self._n = int(got.n - small.sum())
        labels = got.ids.mapped(number, np.int32)
        inc.c = c = TiledRaster((self.nx, self.ny), np.int32, inc.free.side)
        for k, i0, i1, j0, j1 in c.boxes_of_tiles():
            t = labels.tiles[k]
            if isinstance(t, tuple):
                # (a fill cell carries the largest label among its samples)
                t = labels.get(*labels.box(k))
                t = packed(np.maximum.reduce([t[a::sub, b::sub] for a in range(sub) for b in range(sub)]), np.int32)
            c.tiles[k] = t
        del labels
        self.labels = TiledRaster((self.nx, self.ny), np.int32, c.side)
        rim = int(math.floor(self._spread))
        for k, i0, i1, j0, j1 in c.boxes_of_tiles():
            f = inc.free.tiles[k]
            one = 0 if f is False else c.one_value(max(0, i0 - rim), min(self.nx, i1 + rim),
                                                   max(0, j0 - rim), min(self.ny, j1 + rim))
            if one is not None and (one == 0 or f is True):
                self.labels.tiles[k] = one
            else:
                self._inflate_window(inc, i0 * sub, i1 * sub, j0 * sub, j1 * sub)

    # -- bringing a model up to later copper ---------------------------------
    #
    # The rasters are an AND of knock-outs, each a function of its own
    # geometry and the cell's coordinates alone, so any window of them can
    # be made again from the knock-outs that reach it, and comes out as a
    # fresh build makes it. The dilation, the pinch bridge and the inflate
    # are local too. Only the labelling is global, and it is fixed by the
    # components and their first cells: where a window's change leaves
    # both as they were the labels inside it follow from the labels on its
    # rim, and where it does not the whole raster is labelled again.

    def _core_window(self, inc, ops, a0, a1, b0, b1):
        """The deflated fill on the core samples [a0:a1) x [b0:b1)."""
        sub, fc, er = self._sub, inc.fc, inc.er
        x0, y0 = self.x0, self.y0
        i0, j0 = a0 // sub, b0 // sub
        cm = inc.clip.get(i0, (a1 + sub - 1) // sub, j0, (b1 + sub - 1) // sub)
        if sub > 1:
            cm = np.repeat(np.repeat(cm, sub, axis=0), sub, axis=1)
        core = cm[a0 - i0 * sub:a1 - i0 * sub,
                  b0 - j0 * sub:b1 - j0 * sub]
        if sub == 1:
            core = core.copy()
        _carve_window(core, ops, er, x0, y0, fc, a0, b0)
        return core

    def _free_window(self, inc, ops, i0, i1, j0, j1, ways=(), margin=0.0):
        """Where fill may lie on the fill cells [i0:i1) x [j0:j1): inside the
        board and the outline, clear of `ops` and of the pours above (`ways`:
        (the pour, its window on this grid, its window on the core's)), by
        `margin` more than their gap for a conservative model."""
        free = inc.clip.get(i0, i1, j0, j1)
        _carve_window(free, ops, 0.0, self.x0, self.y0, self.cell, i0, j0)
        for a, wf, _wc in ways:
            p = self._part(wf, i0, i1, j0, j1)
            if p is not None:
                free[p[0] - i0:p[1] - i0, p[2] - j0:p[3] - j0] &= \
                    ~a.near(self.x0, self.y0, self.cell, wf, p, a.gap + margin)
        return free

    @staticmethod
    def _part(whole, i0, i1, j0, j1):
        """The part of the window `whole` inside [i0:i1) x [j0:j1), or None."""
        if whole is None:
            return None
        p = (max(i0, whole[0]), min(i1, whole[1]),
             max(j0, whole[2]), min(j1, whole[3]))
        return p if p[0] < p[1] and p[2] < p[3] else None

    def _links_window(self, inc, a0, a1, b0, b1, ways, ops=None, painted=()):
        """(the grown core on the samples [a0:a1) x [b0:b1), as the build has
        it before its small pieces go; the knock-outs that reach them).
        `ops`, from a caller that has them, with `painted`, the samples of
        this window the pinch bridge paints; else both are found here."""
        sub, fc, er = self._sub, inc.fc, inc.er
        x0, y0 = self.x0, self.y0
        fnx, fny = self.nx * sub, self.ny * sub
        kd = int(math.floor(inc.rho / fc)) if inc.rho > 0 else 0
        wx0, wx1 = x0 + a0 * fc, x0 + a1 * fc
        wy0, wy1 = y0 + b0 * fc, y0 + b1 * fc
        # Every knock-out a pinch whose line reaches the window is solved
        # from: the pinch's point lies within _PINCH_REACH of the window
        # and within its two discs' radii (+ the band) of their centres,
        # and what bounds its slack lies within its own reach of the point.
        base = _PINCH_REACH + _PINCH_BAND + _KICAD_ARC_SURPLUS + 2.0 * fc
        solve = ops is None
        if solve:
            near = inc.index.query(wx0 - base, wy0 - base, wx1 + base, wy1 + base)
            rmax = max((op[5] for op in near if op[0][0] == 's' and op[0][5]),
                       default=0.0)
            grow = max(base + rmax + er + _KICAD_ARC_SURPLUS, (kd + 2) * fc)
            ops = inc.index.query(wx0 - grow, wy0 - grow, wx1 + grow, wy1 + grow)
        ca0, ca1 = max(0, a0 - kd), min(fnx, a1 + kd)
        cb0, cb1 = max(0, b0 - kd), min(fny, b1 + kd)
        core = self._core_window(inc, ops, ca0, ca1, cb0, cb1)
        for a, _wf, wc in ways:
            p = self._part(wc, ca0, ca1, cb0, cb1)
            if p is not None:
                core[p[0] - ca0:p[1] - ca0, p[2] - cb0:p[3] - cb0] &= \
                    ~a.near(x0, y0, fc, wc, p, a.gap + er)
        if inc.rho > 0:
            links = _dilate_disc(core, inc.rho / fc)[
                a0 - ca0:a1 - ca0, b0 - cb0:b1 - cb0].copy()
        else:
            links = core
        if solve:
            _bridge_round_pinches(links, ops, inc.clips, inc.outer_rings,
                                  x0, y0, fc, er, win=(a0, a1, b0, b1))
        for i, j in painted:
            links[i - a0, j - b0] = True
        for a, _wf, wc in ways:
            p = self._part(wc, a0, a1, b0, b1)
            if p is not None:
                links[p[0] - a0:p[1] - a0, p[2] - b0:p[3] - b0] &= \
                    ~a.near(x0, y0, fc, wc, p, a.gap)
        return links, ops

    def _update_window(self, inc, a0, a1, b0, b1, local, ways=(), beside=()):
        """Make the core samples [a0:a1) x [b0:b1) (whole fill cells) and
        their fill cells' free mask again from the knock-outs as they now
        stand, and, while `local`, the pre-inflate labels with them.
        Returns whether those labels are up to date; False leaves them to
        a labelling of the whole raster."""
        sub = self._sub
        fnx, fny = self.nx * sub, self.ny * sub
        # (a small piece is seen whole from any window it reaches into, when
        # that is made as much wider as such a piece can be)
        g = self._small or 0
        e0, e1 = max(0, a0 - g), min(fnx, a1 + g)
        f0, f1 = max(0, b0 - g), min(fny, b1 + g)
        links, ops = self._links_window(inc, e0, e1, f0, f1, ways)
        if g:
            if _HAS_SCIPY:
                lab, n = _ndi.label(links, structure=(
                    np.ones((3, 3), dtype=bool) if self._eight else None))
            else:
                lab, n = _label_components(links, eight=self._eight)
            small = _small_pieces(
                lab, n, self._small,
                whole=(int(e0 > 0), e1 - e0 - int(e1 < fnx),
                       int(f0 > 0), f1 - f0 - int(f1 < fny)),
                beside=[(w[0] - e0, w[1] - e0, w[2] - f0, w[3] - f0)
                        for w in beside])
            if small.any():
                links[small[lab]] = False
            links = links[a0 - e0:a1 - e0, b0 - f0:b1 - f0]
        i0, i1, j0, j1 = a0 // sub, a1 // sub, b0 // sub, b1 // sub
        inc.free.put(i0, i1, j0, j1,
                     self._free_window(inc, ops, i0, i1, j0, j1, ways))
        if not local:
            inc.links.put(a0, a1, b0, b1, links)
            return False
        # The window with a rim of one fill cell, which this step leaves
        # as it is.
        la0, la1 = max(0, a0 - sub), min(fnx, a1 + sub)
        lb0, lb1 = max(0, b0 - sub), min(fny, b1 + sub)
        before = inc.links.get(la0, la1, lb0, lb1)
        inc.links.put(a0, a1, b0, b1, links)
        after = before.copy()
        after[a0 - la0:a1 - la0, b0 - lb0:b1 - lb0] = links
        return np.array_equal(before, after) or self._relabel_window(
            inc, before, after, la0, lb0, a0, a1, b0, b1)

    def _inflate_window(self, inc, a0, a1, b0, b1):
        """`labels` on the fill cells of the core samples [a0:a1) x [b0:b1),
        from the pre-inflate labels and the free mask as they stand. The
        inflate reads the cells around the window too, so it is run once
        every changed window holds its final pre-inflate labels: run
        window by window it read a neighbour's old ones."""
        sub = self._sub
        i0, i1, j0, j1 = a0 // sub, a1 // sub, b0 // sub, b1 // sub
        ks = int(math.floor(self._spread))
        s0, s1 = max(0, i0 - ks), min(self.nx, i1 + ks)
        t0, t1 = max(0, j0 - ks), min(self.ny, j1 + ks)
        sp = _spread_labels(inc.c[s0:s1, t0:t1], self._spread)[
            i0 - s0:i1 - s0, j0 - t0:j1 - t0]
        sp[~inc.free.get(i0, i1, j0, j1)] = 0
        self.labels[i0:i1, j0:j1] = sp

    def _relabel_window(self, inc, before, after, la0, lb0, a0, a1, b0, b1):
        """The core labels of the window [a0:a1) x [b0:b1) after its
        dilated core changed from `before` to `after` (both with the rim,
        from la0, lb0), when the change leaves every component and its
        first cell as they were: each piece inside the window then carries
        the label its rim cells have. Returns False when that cannot be
        shown from the window alone.

        It can when every piece of the window, before and after, reaches
        the rim, and the rim's cells fall into the same pieces both times:
        what lies outside is then joined exactly as it was, and no
        component appeared, vanished, split or merged. The numbering is
        the order of the components' first cells, so each component the
        window holds must also keep its first cell."""
        sub = self._sub
        fny = self.ny * sub
        st = np.ones((3, 3), dtype=bool)
        if _HAS_SCIPY:
            lb, nb = _ndi.label(before, structure=st)
            la, na = _ndi.label(after, structure=st)
        else:
            lb, nb = _label_components(before, eight=True)
            la, na = _label_components(after, eight=True)
        if nb != na:
            return False
        rim = after.copy()
        rim[a0 - la0:a1 - la0, b0 - lb0:b1 - lb0] = False
        rb = lb[rim].astype(np.int64)
        ra = la[rim]
        if (np.unique(rb).size != nb or np.unique(ra).size != na
                or np.unique(rb * (na + 1) + ra).size != na):
            return False
        # each piece's component, off its rim cells (the samples of one
        # fill cell are neighbours: they share a label, the cell's)
        ri, rj = np.nonzero(rim)
        gl = inc.c[(la0 + ri) // sub, (lb0 + rj) // sub]
        g = np.zeros(na + 1, dtype=inc.c.dtype)
        g[ra] = gl
        if (g[ra] != gl).any() or (gl <= 0).any():
            return False
        # first cells: a component's first cell in the window is the first
        # cell of its first piece
        flat = la.ravel()
        nz = np.flatnonzero(flat)
        comp, k = np.unique(flat[nz], return_index=True)
        wi, wj = np.divmod(nz[k], after.shape[1])
        at = (la0 + wi).astype(np.int64) * fny + (lb0 + wj)
        ug, inv = np.unique(g[comp], return_inverse=True)
        low = np.full(ug.size, np.iinfo(np.int64).max, dtype=np.int64)
        np.minimum.at(low, inv, at)
        f = inc.first[ug]
        fi, fj = np.divmod(f, fny)
        held = ((fi >= la0) & (fi < la0 + after.shape[0])
                & (fj >= lb0) & (fj < lb0 + after.shape[1]))
        if not np.all(np.where(held, low == f, low > f)):
            return False
        new = g[la][a0 - la0:a1 - la0, b0 - lb0:b1 - lb0]
        ni, nj = new.shape[0] // sub, new.shape[1] // sub
        inc.c[a0 // sub:a1 // sub, b0 // sub:b1 // sub] = new.reshape(
            ni, sub, nj, sub).max(axis=(1, 3))
        return True

    @staticmethod
    def _update_applies(inc, pcb_data, zone):
        """Whether a model with update state `inc` can be brought to
        `pcb_data`'s copper at all: everything it was stamped from besides
        the foreign vias and tracks and the pours above it is what `zone` on
        `pcb_data` reads now."""
        nc = getattr(pcb_data, _NC_ATTR, None) or {}
        guard = max(zone.clearance if zone.clearance is not None
                    else defaults.PLANE_ZONE_CLEARANCE,
                    nc.get(zone.net_id, 0.0))
        return not (float(kicad_fill_hole_clearance(pcb_data)) != inc.hc
                    or guard != inc.guard_base
                    or _classes_over(nc, guard) != inc.nc
                    or _static_sig(pcb_data, zone) != inc.sig)

    def can_update(self, pcb_data, zone) -> bool:
        """`updated` would not refuse this board outright. It asks nothing of
        the model, so a caller can find out before `updated` takes the
        model's update state."""
        inc = getattr(self, '_inc', None)
        return inc is not None and self._update_applies(inc, pcb_data, zone)

    def updated(self, pcb_data, zone, lend=False, applies=None):
        """A model of `zone` for the copper `pcb_data` holds now, made from
        this one: the state a fresh build has, array for array, for the
        cost of the windows the changed vias and tracks reach. Returns a
        NEW model (this one keeps its labels and can no longer be
        updated), or None when this model cannot be brought up to the
        board and the caller builds one. `lend`: another board still reads
        this model; the new one is made from a copy of its update state.
        `applies`: what `can_update` said of this very board, just asked."""
        inc = getattr(self, '_inc', None)
        if inc is None:
            return None
        if not lend:
            self._inc = None
        if not (applies or self._update_applies(inc, pcb_data, zone)):
            return None
        sub, fc, er = self._sub, inc.fc, inc.er
        x0, y0 = self.x0, self.y0
        fnx, fny = self.nx * sub, self.ny * sub
        # The pours above, each against itself as it was, by what it is
        # (_above_sig); one that is new or gone counts with all it fills.
        above = _pours_above(pcb_data, zone, inc.guard_base, inc.nc)
        above_sig = _above_sig(pcb_data, zone, inc.guard_base, inc.nc)
        before = {}
        for sig, a in zip(inc.above_sig, inc.above):
            before.setdefault(sig, []).append(a)
        pairs = [(a, before[sig].pop(0) if before.get(sig) else None)
                 for sig, a in zip(above_sig, above)]
        pairs += [(a, None) for rest in before.values() for a in rest]
        refilled = []       # (box, gap): where a pour above fills otherwise
        for a, was in pairs:
            boxes = a.changed(was)
            if boxes is None:
                return None
            if was is None and self._small:
                # (one that is new or gone: where a piece is judged by its size)
                boxes = list(boxes) + [(min(q[0] for q in a.rings[0]),
                                        min(q[1] for q in a.rings[0]),
                                        max(q[0] for q in a.rings[0]),
                                        max(q[1] for q in a.rings[0]))]
            grid = a.grid or (was.grid if was is not None else None)
            refilled.extend((b, a.gap + (grid[2] if grid else self.cell))
                            for b in boxes)
        was_, now = self._copper, _copper(pcb_data)
        gone, new = ([k for k in ks if k[-1] != zone.net_id] for ks in now.diff(was_, zone.layer))

        def ops_of(keys):
            gx1, gy1 = x0 + fnx * fc, y0 + fny * fc
            out = []
            for k in keys:
                for op in _foreign_ops(k, inc.guard_base, inc.nc, inc.hc,
                                       0.0):
                    m = op[5] + er + _PINCH_REACH   # (as the build keeps)
                    if (op[3] + m >= x0 and op[1] - m <= gx1
                            and op[4] + m >= y0 and op[2] - m <= gy1):
                        out.append(op)
            return out
        gone_ops, new_ops = ops_of(gone), ops_of(new)
        if not gone_ops and not new_ops and not refilled:
            # (nothing that changed reaches this pour: its fill is as it was)
            m = self
            if lend:
                import copy
                m, inc = copy.copy(self), inc.lent() if inc.index is not None else inc.copy()
            m._copper, m._inc = now, inc
            inc.above, inc.above_sig = above, above_sig
            return m
        if inc.index is None:
            inc.index = _OpIndex(er)
            for op in inc.static_ops:
                inc.index.add(op)
            for op in ops_of(was_.near(zone.net_id, zone.layer, (x0, y0, x0 + fnx * fc, y0 + fny * fc),
                                       _knock_reach(inc.guard_base, inc.nc, inc.hc) + er)):
                inc.index.add(op)
            inc.static_ops = None
        if lend:
            inc = inc.lent()
        for op in new_ops:
            inc.index.add(op)
        # The tiles a changed knock-out can change a label in: those its
        # own stamp reaches (deflated, then dilated), or the line of a
        # pinch it is a disc of, a piece between the discs of, or near
        # enough to bound; and from there as far as the inflate carries a
        # label.
        dirty = set()
        T = max(1, _UPDATE_TILE // sub) * sub     # (whole fill cells)
        # (a change at one end of a small piece decides on all of it)
        whole = (self._small or 0) * fc

        def reached(bx0, by0, bx1, by1, m):
            a0 = max(0, int(math.floor((bx0 - m - x0) / fc)) - 1)
            a1 = min(fnx, int(math.floor((bx1 + m - x0) / fc)) + 2)
            b0 = max(0, int(math.floor((by0 - m - y0) / fc)) - 1)
            b1 = min(fny, int(math.floor((by1 + m - y0) / fc)) + 2)
            if a0 < a1 and b0 < b1:
                for ti in range(a0 // T, (a1 - 1) // T + 1):
                    for tj in range(b0 // T, (b1 - 1) // T + 1):
                        dirty.add((ti, tj))
        # (what is given way to at a pour above, its cells grown by half a
        # cell -- a whole one here, for the window it is read in -- then the
        # deflate, the dilation and the inflate, as for a knock-out below)
        for box, gap in refilled:
            reached(*box, gap + er + max(inc.rho, 0.0)
                    + self._spread * self.cell + 4.0 * fc + whole)
        for g, bx0, by0, bx1, by1, R in gone_ops + new_ops:
            rk = R
            for ex, ey in {(g[1], g[2]), (g[3], g[4])}:
                key = (round(ex, 6), round(ey, 6))
                for o in inc.index.query(ex, ey, ex, ey):
                    og = o[0]
                    if (o[5] > rk and og[0] == 's' and og[5]
                            and ((round(og[1], 6), round(og[2], 6)) == key
                                 or (round(og[3], 6), round(og[4], 6)) == key)):
                        rk = o[5]
            m = (max(max(rk + _KICAD_ARC_SURPLUS + _PINCH_BAND,
                         R + _PINCH_REACH) + _PINCH_REACH,
                     R + max(inc.rho, 0.0))
                 + er + self._spread * self.cell + 2.0 * fc + whole)
            reached(bx0, by0, bx1, by1, m)
        for op in gone_ops:
            inc.index.remove(op)
        if len(dirty) * T * T > _UPDATE_MAX_SHARE * fnx * fny:
            return None
        import copy
        m = copy.copy(self)
        m.__dict__.pop('_kept_memo', None)
        m.labels = self.labels.copy()
        m._copper = now
        inc.above, inc.above_sig = above, above_sig
        # (their windows on the two grids, as the build cuts them)
        ways = self._ways(above, fc, er)
        wins = []
        rows = {}
        for ti, tj in dirty:
            rows.setdefault(ti, []).append(tj)
        for ti in sorted(rows):
            tjs = sorted(rows[ti])
            k = 0
            while k < len(tjs):
                e = k
                while (e + 1 < len(tjs) and tjs[e + 1] == tjs[e] + 1
                       and e + 1 - k < _UPDATE_RUN):
                    e += 1
                wins.append((ti * T, min(fnx, (ti + 1) * T),
                             tjs[k] * T, min(fny, (tjs[e] + 1) * T)))
                k = e + 1
        if self._small and len(wins) > 1:
            # (each is made with a rim as wide as a small piece can be: one
            # window for all of them where their rims outweigh them)
            def size(w, g=2 * self._small):
                return (w[1] - w[0] + g) * (w[3] - w[2] + g)
            box = (min(w[0] for w in wins), max(w[1] for w in wins),
                   min(w[2] for w in wins), max(w[3] for w in wins))
            if size(box) <= sum(map(size, wins)):
                wins = [box]
        beside = self._beside(above, fc, er)
        local = True
        for w in wins:
            local = m._update_window(inc, *w, local, ways, beside)
        if local:
            for w in wins:
                m._inflate_window(inc, *w)
        elif isinstance(inc.links, TiledRaster):
            m._label_by_tiles(inc)
        else:
            c, inc.first = m._label(inc.links.all(), inc.free.all(), True)
            inc.c = _narrow(c, m._n)
        if inc.first is not None:
            m._inc = inc
        return m

    def largest_component(self) -> int:
        """Label id of the biggest fill component (the plane proper); 0 if none."""
        if not self.ok or self._n == 0:
            return 0
        # A count over every cell of the model, asked per graded net: kept
        # for the label array it was counted on. Labels are written only
        # while a model is being made (the build, and `updated` on the copy
        # it returns, whose array is its own), never on one that was read.
        memo = getattr(self, '_largest_memo', None)
        if memo is not None and memo[0] is self.labels:
            return memo[1]
        counts = _label_counts(self.labels, self._n)
        counts[0] = 0
        out = int(counts.argmax())
        self._largest_memo = (self.labels, out)
        return out

    def label_boxes(self):
        """{label: (i0, i1, j0, j1)}: the index box (half-open) of each fill
        component in `labels`, or None where it is not to be had (no scipy,
        for a raster held whole; nothing filled). A reader that scans a window for one component's
        cells can skip the windows that miss its box: they hold none. Kept
        for the label array it was read from, like `largest_component`."""
        tiled = isinstance(getattr(self, 'labels', None), TiledRaster)
        if not self.ok or self._n == 0 or not (_HAS_SCIPY or tiled):
            return None
        memo = getattr(self, '_label_boxes_memo', None)
        if memo is not None and memo[0] is self.labels:
            return memo[1]
        out = {}
        if tiled:
            out = dict(sorted(self.labels.value_boxes().items()))
        for lb, sl in enumerate(() if tiled else _ndi.find_objects(self.labels), 1):
            if sl is not None:
                out[lb] = (sl[0].start, sl[0].stop, sl[1].start, sl[1].stop)
        self._label_boxes_memo = (self.labels, out)
        return out

    def label_set(self):
        """The fill components in `labels`, a set of their labels."""
        boxes = self.label_boxes()
        if boxes is not None:
            return set(boxes)
        return set(int(x) for x in np.unique(self.labels) if x > 0)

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
        own = int(self.labels[i, j])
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
        grid = _zone_grid(zone, mth)
        if grid is None:
            return
        x0, y0, cell, nx, ny = grid
        self.x0, self.y0, self.cell = x0, y0, cell
        self.nx, self.ny = nx, ny
        cxs = x0 + (np.arange(nx) + 0.5) * cell
        cys = y0 + (np.arange(ny) + 0.5) * cell
        labels = TiledRaster((nx, ny), np.int32) if nx * ny > _MAX_CELLS \
            else np.zeros((nx, ny), dtype=np.int32)
        from obstacle_map import _scanline_inside_rows
        n = 0
        for poly in islands or ():
            if len(poly) < 3:
                continue
            n += 1
            a = np.asarray(poly, dtype=np.float64)
            i0 = max(0, int((a[:, 0].min() - x0) / cell))
            i1 = min(nx, int((a[:, 0].max() - x0) / cell) + 2)
            j0 = max(0, int((a[:, 1].min() - y0) / cell))
            j1 = min(ny, int((a[:, 1].max() - y0) / cell) + 2)
            if i0 >= i1 or j0 >= j1:
                continue
            if isinstance(labels, TiledRaster):
                edges = _ring_edges([poly])
                for k, (r0, r1, c0, c1), here in labels.met(i0, i1, j0, j1):
                    p0, _p1, q0, _q1 = labels.box(k)
                    at = p0 + r0, p0 + r1, q0 + c0, q0 + c1
                    ins = _rings_inside_window(cxs[at[0]:at[1]], cys[at[2]:at[3]], edges)
                    if ins is not False:
                        had = labels.get(*at)
                        labels.put(*at, np.where((had == 0) & ins, n, had))
                continue
            inside = _scanline_inside_rows(
                cxs[i0:i1], cys[j0:j1], a[:, 0], a[:, 1],
                np.roll(a[:, 0], -1), np.roll(a[:, 1], -1)).T
            sub = labels[i0:i1, j0:j1]
            sub[inside & (sub == 0)] = n
        self._n = n
        if n:
            from net_queries import expand_pad_layers
            from kicad_parser import pad_is_plated_through
            cu = list(getattr(pcb_data.board_info, 'copper_layers', None)
                      or [zone.layer])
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
                ex = np.maximum(np.abs(cxs[wi0:wi1] - p.global_x) - hx, 0.0)
                ey = np.maximum(np.abs(cys[wj0:wj1] - p.global_y) - hy, 0.0)
                d2 = ex[:, None] ** 2 + ey[None, :] ** 2
                win = labels[wi0:wi1, wj0:wj1]
                hit = win[(win > 0) & (d2 <= cell * cell)]
                if hit.size == 0:
                    continue
                on_pad = (d2 == 0.0) & (win == 0)
                win[on_pad] = int(hit.min())
                if isinstance(labels, TiledRaster):     # (its window is a copy)
                    labels.put(wi0, wi1, wj0, wj1, win)
        self.labels = labels
        self.ok = True


def fill_cells(m):
    """The cells of `m` that hold fill, a mask on its grid."""
    if isinstance(m.labels, TiledRaster):
        return m.labels.mapped(np.arange(m._n + 1) > 0, bool)
    return m.labels > 0


def piece_distance(m, piece, others):
    """The least distance, in mm, between the centres of a cell of the fill's
    `piece` and one of its pieces `others`, of a model kept by tiles: off the
    cells along the rims, where the nearest two always lie. 0.0 where the
    piece or the others hold no cell."""
    from scipy.spatial import cKDTree
    labels, (n_i, n_j) = m.labels, m.labels.shape

    def rim(pieces):
        out = [np.zeros((0, 2))]
        for k, i0, i1, j0, j1 in labels.boxes_of_tiles():
            t = labels.tiles[k]
            if not np.isin(t[0] if isinstance(t, tuple) else t, pieces).any():
                continue
            a0, b0 = max(0, i0 - 1), max(0, j0 - 1)
            on = np.zeros((i1 - i0 + 2, j1 - j0 + 2), dtype=bool)
            cells = np.isin(labels.get(a0, min(n_i, i1 + 1), b0, min(n_j, j1 + 1)), pieces)
            on[a0 - i0 + 1:a0 - i0 + 1 + cells.shape[0], b0 - j0 + 1:b0 - j0 + 1 + cells.shape[1]] = cells
            at = on[1:-1, 1:-1] & ~(on[:-2, 1:-1] & on[2:, 1:-1] & on[1:-1, :-2] & on[1:-1, 2:])
            out.append(np.argwhere(at) + (i0, j0))
        return np.concatenate(out).astype(np.float64)
    a, b = rim([piece]), rim(list(others))
    return float(cKDTree(b).query(a)[0].min()) * m.cell if len(a) and len(b) else 0.0


def _closed_round_gaps(m, zone):
    """The gaps between two ROUND knock-outs of `m` that KiCad is sure not to pour, as (x1, y1, x2, y2) from the edge of
    one to the edge of the other: _bridge_round_pinches' own sum, each knock-out taken at its true radius. (KiCad's stands
    up to 5 um further out, as its polygon happens to lie: a gap that hangs on that is not in the list.)"""
    inc, r = m._inc, m._inc.er
    box = (m.x0, m.y0, m.x0 + m.nx * m.cell, m.y0 + m.ny * m.cell)
    ops = inc.index.query(*box) if inc.index is not None else inc.static_ops + [
        op for k in m._copper.near(zone.net_id, zone.layer, box, _knock_reach(inc.guard_base, inc.nc, inc.hc) + inc.er)
        for op in _foreign_ops(k, inc.guard_base, inc.nc, inc.hc, 0.0)]
    discs = {}
    for g, _x0, _y0, _x1, _y1, R in ops:
        if g[0] == 's' and g[5]:
            for at in ((round(g[1], 5), round(g[2], 5)), (round(g[3], 5), round(g[4], 5))):
                discs[at] = max(discs.get(at, 0.0), R)
    if len(discs) < 2:
        return []
    at, R = np.array(list(discs)), np.array(list(discs.values()))
    step, out = 2.0 * (float(R.max()) + r), []
    tiles = {}
    for n, (i, j) in enumerate(np.floor(at / step).astype(int).tolist()):
        tiles.setdefault((i, j), []).append(n)
    for (i, j), its in tiles.items():
        near = np.array([n for di in (-1, 0, 1) for dj in (-1, 0, 1) for n in tiles.get((i + di, j + dj), ())])
        for n in its:
            to = near[near > n]
            d = np.hypot(*(at[to] - at[n]).T)
            ra, rb = R[n] + r, R[to] + r
            x = (d * d + ra * ra - rb * rb) / (2.0 * np.maximum(d, 1e-9))
            # (some ground between the two, and the deflated ground parted there wider than the inflate rejoins)
            shut = (d > R[n] + R[to]) & (d < ra + rb) & (ra * ra - x * x >= inc.er ** 2)
            for k, dk in zip(to[shut].tolist(), d[shut].tolist()):
                u = (at[k] - at[n]) / dk
                out.append((*(at[n] + u * R[n]), *(at[k] - u * R[k])))
    return out


def _shut_cells(m, zone):
    """[(i, j)] the cells of `m` that lie across a gap KiCad does not pour (_closed_round_gaps): no fill cell on one side
    touches one on the other past them, by an edge or by a corner."""
    out = set()
    if getattr(m, '_inc', None) is None:    # (a conservative model, or KiCad's own fill)
        return out
    for x1, y1, x2, y2 in _closed_round_gaps(m, zone):
        n = max(1, int(math.ceil(4.0 * math.hypot(x2 - x1, y2 - y1) / m.cell)))
        was = None
        for q in range(n + 1):
            i, j = int((x1 + (x2 - x1) * q / n - m.x0) / m.cell), int((y1 + (y2 - y1) * q / n - m.y0) / m.cell)
            out.add((i, j))
            if was is not None and was[0] != i and was[1] != j:
                out.update(((i, was[1]), (was[0], j)))
            was = i, j
    return [(i, j) for i, j in out if 0 <= i < m.nx and 0 <= j < m.ny]


def _widest_fill(m):
    """The fill cells of `m`, and every strip of free cells that may be as
    wide as the min-thickness: one whose core falls between the samples is no
    fill to `m` -- a missed join, never a false one -- but KiCad may pour it. A
    strip that wide holds a square of free cells of the min-thickness, at any
    angle; one down to a cell narrower may too, and is counted with it."""
    fill = fill_cells(m)
    inc = getattr(m, '_inc', None)
    free = inc.free if inc is not None else getattr(m, '_free', None)
    if free is None:        # (a conservative model, or KiCad's own fill)
        return fill
    k = max(1, int(m._min_cells + 1e-6))

    def add_strips(fill, sq):
        for _ in range(k - 1):
            sq = sq[:-1] & sq[1:]
            sq = sq[:, :-1] & sq[:, 1:]
        for i in range(k):
            for j in range(k):
                fill[i:i + sq.shape[0], j:j + sq.shape[1]] |= sq
    if not isinstance(fill, TiledRaster):
        add_strips(fill, free.all())
        return fill
    out = fill.copy()
    for t, i0, i1, j0, j1 in fill.boxes_of_tiles():
        if fill.tiles[t] is True or free.tiles[t] is False:
            continue
        # (a square that covers a cell of the tile lies within k - 1 of it)
        a0, a1 = max(0, i0 - k + 1), min(m.nx, i1 + k - 1)
        b0, b1 = max(0, j0 - k + 1), min(m.ny, j1 + k - 1)
        cells = fill.get(a0, a1, b0, b1)
        add_strips(cells, free.get(a0, a1, b0, b1))
        out.tiles[t] = packed(cells[i0 - a0:i1 - a0, j0 - b0:j1 - b0], bool)
    return out


def kept_fill(pcb_data, zone, m, widest=False):
    """The fill of `zone` (model `m`, on its grid) that KiCad's filler KEEPS:
    a bool mask, or None when the model holds no fill. Kept on the model for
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
    try:
        m._kept_memo = memo
    except AttributeError:
        pass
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
    if m is None or not getattr(m, 'ok', False):
        return None
    fill = _widest_fill(m) if widest else fill_cells(m)
    tiled = isinstance(fill, TiledRaster)
    if not fill.any():
        return None
    # (Pieces either side of a gap of the via field touch by their cells; KiCad's are apart there, and it takes away the
    # one that hangs on nothing else. Read as one, the pour below lost all the ground under it.)
    shut = _shut_cells(m, zone)
    if shut and tiled:
        fill.clear_cells(*np.array(shut).T)
    elif shut:
        fill[tuple(np.array(shut).T)] = False
    mode = getattr(zone, 'island_removal_mode', 0) or 0
    if isinstance(m, IslandFillModel) or mode == 1:
        return fill
    if tiled:
        lab = _tile_pieces(fill, True, None)[0]
        lab, n = lab.raster(), lab.n
    elif _HAS_SCIPY:
        lab, n = _ndi.label(fill, structure=np.ones((3, 3), dtype=bool))
    else:
        lab, n = _label_components(fill, eight=True)
    if n == 0:
        return None
    hit = np.zeros(n + 1, dtype=bool)
    cell, x0, y0, nx, ny = m.cell, m.x0, m.y0, m.nx, m.ny

    def touch(bx0, by0, bx1, by1):
        i0 = max(0, int((bx0 - cell - x0) / cell))
        i1 = min(nx, int((bx1 + cell - x0) / cell) + 1)
        j0 = max(0, int((by0 - cell - y0) / cell))
        j1 = min(ny, int((by1 + cell - y0) / cell) + 1)
        if i0 < i1 and j0 < j1:
            hit[np.unique(lab[i0:i1, j0:j1])] = True
    nid, layer = zone.net_id, zone.layer
    for p in (getattr(pcb_data, 'pads_by_net', None) or {}).get(nid, ()) or ():
        if getattr(p, 'pad_type', '') == 'np_thru_hole':
            continue
        if not ((getattr(p, 'drill', 0) or 0) > 0
                or layer in (p.layers or ()) or '*.Cu' in (p.layers or ())):
            continue
        r = max(p.size_x, p.size_y) / 2.0
        touch(p.global_x - r, p.global_y - r, p.global_x + r, p.global_y + r)
    from geometry_utils import via_on_layer
    for v in getattr(pcb_data, 'vias', None) or ():
        if v.net_id == nid and via_on_layer(v, layer):
            r = v.size / 2.0
            touch(v.x - r, v.y - r, v.x + r, v.y + r)
    for s in getattr(pcb_data, 'segments', None) or ():
        if s.net_id != nid or s.layer != layer:
            continue
        n_ = max(1, int(math.ceil(math.hypot(s.end_x - s.start_x,
                                             s.end_y - s.start_y) / cell)))
        r = s.width / 2.0
        for k in range(n_ + 1):
            px = s.start_x + (s.end_x - s.start_x) * k / n_
            py = s.start_y + (s.end_y - s.start_y) * k / n_
            touch(px - r, py - r, px + r, py + r)
    for o in getattr(pcb_data, 'zones', None) or ():
        if (o is not zone and getattr(o, 'net_id', None) == nid
                and getattr(o, 'layer', None) == layer
                and len(getattr(o, 'polygon', None) or ()) >= 3):
            xs = [q[0] for q in o.polygon]
            ys = [q[1] for q in o.polygon]
            i0 = max(0, int((min(xs) - x0) / cell))
            i1 = min(nx, int((max(xs) - x0) / cell) + 2)
            j0 = max(0, int((min(ys) - y0) / cell))
            j1 = min(ny, int((max(ys) - y0) / cell) + 2)
            if i0 < i1 and j0 < j1:
                from obstacle_map import _scanline_inside_rows
                a = np.asarray(o.polygon, dtype=np.float64)
                cx_ = x0 + (np.arange(i0, i1) + 0.5) * cell
                cy_ = y0 + (np.arange(j0, j1) + 0.5) * cell
                # (a raster by tiles is read a tile's rows at a time)
                step = fill.side if tiled else i1 - i0
                for i in range(0, i1 - i0, step):
                    ins = _scanline_inside_rows(
                        cx_[i:i + step], cy_, a[:, 0], a[:, 1],
                        np.roll(a[:, 0], -1), np.roll(a[:, 1], -1)).T
                    hit[np.unique(lab[i0 + i:min(i1, i0 + i + step), j0:j1][ins])] = True
    hit[0] = False
    if not hit.any():
        return fill
    if mode == 2:
        area_min = getattr(zone, 'island_area_min', 0.0) or 0.0
        hit |= _label_counts(lab, n) * cell * cell >= area_min
    hit[0] = False
    kept = lab.mapped(hit, bool) if tiled else hit[lab]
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
    ops = [(('s', v.x, v.y, v.x, v.y, True), v.size / 2.0)
           for v in getattr(pcb_data, 'vias', None) or ()
           if v.net_id == net_id and via_on_layer(v, layer)]
    ops += [(('s', s.start_x, s.start_y, s.end_x, s.end_y, True), s.width / 2.0)
            for s in getattr(pcb_data, 'segments', None) or ()
            if s.net_id == net_id and s.layer == layer]
    for p in (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id, ()) or ():
        if getattr(p, 'pad_type', '') == 'np_thru_hole' or not (
                (getattr(p, 'drill', 0) or 0) > 0 or layer in (p.layers or ())
                or '*.Cu' in (p.layers or ())):
            continue
        if p.shape == 'circle':
            ops.append((('s', p.global_x, p.global_y, p.global_x, p.global_y,
                         True), max(p.size_x, p.size_y) / 2.0))
            continue
        a = math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0)
        ops.append((('r', p.global_x, p.global_y, p.size_x / 2.0,
                     p.size_y / 2.0, math.cos(a), math.sin(a)), 0.0))
    if isinstance(m.labels, TiledRaster):
        # (a long track asks for its windows a piece at a time)
        ops = [(q[0], r) for g, r in ops for q in
               (_capsule_ops(*g[1:5], r) if g[0] == 's' else ((g,),))]
    out = set()
    cell, x0, y0 = m.cell, m.x0, m.y0
    for g, r in ops:
        r += cell / 2.0
        if g[0] == 's':
            ex = (g[1], g[3])
            ey = (g[2], g[4])
        else:
            h = math.hypot(g[3], g[4])
            ex, ey = (g[1] - h, g[1] + h), (g[2] - h, g[2] + h)
        i0 = max(0, int((min(ex) - r - x0) / cell))
        i1 = min(m.nx, int((max(ex) + r - x0) / cell) + 1)
        j0 = max(0, int((min(ey) - r - y0) / cell))
        j1 = min(m.ny, int((max(ey) + r - y0) / cell) + 1)
        if i0 >= i1 or j0 >= j1:
            continue
        lab = m.labels[i0:i1, j0:j1]
        if lab.any():
            X = x0 + (np.arange(i0, i1) + 0.5) * cell
            Y = y0 + (np.arange(j0, j1) + 0.5) * cell
            on = lab[_geom_d2(g, X[:, None], Y[None, :]) <= r * r]
            out.update(np.unique(on).tolist())
    out.discard(0)
    return out


def install_kicad_fill(pcb_data, islands):
    """Make every fill-model reader of `pcb_data` read KiCad's own fill.

    `islands` is `refill_islands_ex`'s {(net name, layer): [polygon, ...]};
    a pour zone whose (net, layer) is absent poured nothing. Each zone's
    model in `pcb_data`'s cache becomes an IslandFillModel, so
    `check_net_connectivity(..., pcb_data=pcb_data)` and everything built on
    it (improvement_gate.grade_nets) grade the pour KiCad ships. Not
    registered for the zone-object lookup: only readers of this board see it.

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
    """The copper-to-Edge.Cuts rule KiCad fills this board's zones at: the
    live board's declared `min_copper_edge_clearance` when PCBData was built
    from one (the #1187 channel, `live_rules_provider`, asked now: mid-plan
    the GUI's writeback pins it in pcbnew's memory and the file beside the
    board is still the original, as `kicad_fill_hole_clearance` reads the
    hole rule), else the board file's sibling .kicad_pro, the project KiCad's
    own refill reads: a declared 0 is 0 (KiCad pours to the edge), and a
    project that leaves the key out, or no project at all, is pcbnew's
    factory 0.5 (probed on kicad-cli 10.0.6, #1643). A PCBData with neither
    a source path nor a live board is no KiCad board, and reads 0.0."""
    provider = getattr(pcb_data, 'live_rules_provider', None)
    if callable(provider):
        try:
            v = (provider() or {}).get('min_copper_edge_clearance')
        except Exception:                                       # noqa: BLE001
            v = None
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            return max(0.0, float(v))
    path = getattr(pcb_data, 'source_path', '') or ''
    if not path:
        return 0.0
    from fix_kicad_drc_settings import find_project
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


def zone_edge_gap(pcb_data, net_id, layer) -> float:
    """The gap KiCad's filler keeps a zone of `net_id` on `layer` from
    Edge.Cuts (#1643): `board_edge_rule`, replaced by each `.kicad_dru`
    `edge_clearance` rule that binds the zone there, in file order, the last
    winning (a rule below the board's minimum binds too). A rule whose
    condition cannot be decided for a zone may bind, and the larger value is
    taken, so the model never pours where KiCad might not."""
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
    return rules.for_zone(net_id, layer, base)[1]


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
    if (getattr(pcb_data, _NC_ATTR, None) or {}) == nc:
        return
    try:
        setattr(pcb_data, _NC_ATTR, nc)
    except Exception:
        return          # slotted/frozen board object: models stay flat-zc
    try:
        delattr(pcb_data, _CACHE_ATTR)
    except (AttributeError, TypeError):
        pass
    _MODELS_BY_ZONE_ID.clear()


class _Copper:
    """The board's vias and tracks as they stand at one copper key, read once for every model that asks: what each is
    stamped from (_copper_geo), by layer, with its box; and how it differs from another such reading (`diff`, told once a
    pair for all the pours of a layer). It holds the objects, not just their ids: a freed object's id can be reused by a
    new one, which would read as the same."""
    __slots__ = ('key', '_parts', '_ids', '_boxes', '_diffs', '_own', 'pads', '_pads', '__weakref__')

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
        self._ids, self._boxes, self._diffs, self._own = {}, {}, {}, {}
        self.pads = self._pads = None   # (_board_sig of the board then; its pads and their boxes)

    def part(self, layer):
        return self._parts.get(layer, ())

    def ids(self, layer):
        got = self._ids.get(layer)
        if got is None:
            got = self._ids[layer] = {id(it): k for it, k in self.part(layer)}
        return got

    def foreign(self, net_id, layer):
        """how many vias and tracks a pour of `net_id` on `layer` is carved by"""
        return sum(k[-1] != net_id for p in (None, layer) for _it, k in self.part(p))

    def near(self, net_id, layer, box, reach):
        """the values of the foreign vias and of the foreign tracks on `layer` whose copper (a via's drill too) comes
        within `reach` of `box`, in the board's order"""
        out = []
        for p in (None, layer):
            its = self.part(p)
            if not its:
                continue
            got = self._boxes.get(p)
            if got is None:
                a = np.array([(k[1], k[2], k[1], k[2], max(k[3], k[4]) / 2.0) if k[0] == 'v' else
                              (min(k[1], k[3]), min(k[2], k[4]), max(k[1], k[3]), max(k[2], k[4]), k[5] / 2.0)
                              for _it, k in its], dtype=float)
                got = self._boxes[p] = (a[:, :2] - a[:, 4:], a[:, 2:4] + a[:, 4:])
            lo, hi = got
            on = ((lo[:, 0] <= box[2] + reach) & (hi[:, 0] >= box[0] - reach)
                  & (lo[:, 1] <= box[3] + reach) & (hi[:, 1] >= box[1] - reach))
            out.extend(k for i in np.flatnonzero(on).tolist() for k in (its[i][1],) if k[-1] != net_id)
        return out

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

    def diff(self, old, layer):
        """(gone, new): the values of the vias and of the tracks on `layer` that `old`, another reading, has and this has
        not, and the other way round. A knock-out is what its copper's VALUES make it (_foreign_ops), so copper that left
        and copper of the same values that came -- another object for the same track or via: a board read again, a route
        laid back as it was -- changes nothing. (Value for value, so two alike count twice.)"""
        gone, new = [], []
        for p in (None, layer):
            memo = self._diffs.get((id(old), p))
            if memo is None or memo[0]() is not old:
                import weakref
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
# has -- so a model whose board is gone serves the next reading of it. Two a
# pour, a "before" and an "after": a whole-board plane's model is tens of MB.
_LEFT_BEHIND = {}
_LEFT_BEHIND_EACH = 2


def _pour_key(zone):
    """What a pour is from one reading of the board to the next: its net, its
    layer and its outline (a net may have several pours on a layer)."""
    return zone.net_id, zone.layer, hash(_rings_sig([zone.polygon]))


def _leave_behind(pcb_data, zone, m):
    """Note `m` as the newest model of its pour, for `pcb_data`; an
    older one of the same board, or one whose update state was taken, goes."""
    import weakref
    k = _pour_key(zone)
    kept = [e for e in _LEFT_BEHIND.get(k, ())
            if e[0]() is not pcb_data and getattr(e[1], '_inc', None) is not None]
    if type(m) is ZoneFillModel and getattr(m, '_inc', None) is not None:
        try:
            kept.append((weakref.ref(pcb_data), m))
        except TypeError:               # (a board that cannot be watched)
            pass
    if kept:
        _LEFT_BEHIND[k] = kept[-_LEFT_BEHIND_EACH:]
    else:
        _LEFT_BEHIND.pop(k, None)


def _left_behind(pcb_data, zone):
    """The `updated` of a model another reading of this zone left behind, or
    None: one whose board is gone (nobody else will update it) or is this
    board, else one a live board lends (a view of it, or the board a view was
    taken of: most of their copper is the same), and only where `updated` would not refuse this board
    outright -- asking takes the model's update state. Of two, the one
    stamped from the nearer count of vias and tracks (the likelier to be
    this copper already); the answer is a fresh build's either way."""
    k = _pour_key(zone)
    ents = _LEFT_BEHIND.get(k)
    if not ents:
        return None
    free = [e for e in ents
            if (e[0]() is None or e[0]() is pcb_data)
            and getattr(e[1], '_inc', None) is not None]
    if len(free) > 1:
        n = _copper(pcb_data).foreign(zone.net_id, zone.layer)
        free.sort(key=lambda e: abs(e[1]._copper.foreign(zone.net_id, zone.layer) - n))
    for e in free:
        if e[1].can_update(pcb_data, zone):
            ents.remove(e)
            if not ents:
                del _LEFT_BEHIND[k]
            return lambda b, z, m=e[1]: m.updated(b, z, applies=True)
    for e in reversed(ents):
        if getattr(e[1], '_inc', None) is not None and \
                e[1].can_update(pcb_data, zone):
            return lambda b, z, m=e[1]: m.updated(b, z, lend=True, applies=True)
    return None


def _gone():
    return None


def release_fill_models(pcb_data):
    """`pcb_data` (a board, or a view of one) has been read for the last time
    by a caller that goes on to read ANOTHER copper state of the same board:
    the models it left behind are free for that next reading to bring up to
    its own copper (`_left_behind`), as if the board were gone. A grade of
    "before" then "after" otherwise builds every plane twice, the first
    state's models unusable while its board is still referenced. The board
    keeps the models in its own cache and may still read them; one whose
    update state was taken is rebuilt if the board's copper then moves."""
    for ents in _LEFT_BEHIND.values():
        for i, e in enumerate(ents):
            if e[0]() is pcb_data:
                ents[i] = (_gone, e[1])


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
    """(model, built) for `zone` from `pcb_data`'s cache: built when there is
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
        return m, False
    # The copper has moved on: the model brought up to it where it can be
    # (ZoneFillModel.updated, the same state as a fresh build), else rebuilt.
    # Either way a NEW model object, so a reader holding the old one keeps
    # the fill it was given.
    _upd = getattr(m, 'updated', None) if type(m) is ZoneFillModel else None
    if m is None:
        # No model of this zone on this board (a board just read, a view, a
        # cache dropped): one left behind by a board that is gone, or by this
        # board, is brought up to it the same way where it can be.
        _upd = _left_behind(pcb_data, zone)
    try:
        m = _upd(pcb_data, zone) if _upd is not None else None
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
    # A zone already published for the zone-object lookup gets the fresh
    # model there too, whichever reader rebuilt it.
    if (id(zone) in _MODELS_BY_ZONE_ID
            and not getattr(pcb_data, '_isolated_fill', False)):
        _publish_model(zone, m)
    return m, True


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
        m, _ = _cached_model(pcb_data, z)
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
    board_info) is the base board's. Its models are not registered for the
    zone-object lookup (`lookup_zone_model`) either, so grading a view never
    changes what a later consumer of the real board reads."""

    _isolated_fill = True

    def __init__(self, base, segments, vias):
        self._base = base
        self.segments = list(segments)
        self.vias = list(vias)
        setattr(self, _CACHE_ATTR, {})

    def __getattr__(self, name):
        return getattr(self._base, name)


def get_zone_model(pcb_data, zone):
    """Cached ZoneFillModel for ONE zone object (see get_fill_models)."""
    m, built = _cached_model(pcb_data, zone)
    if built:
        if not getattr(pcb_data, '_isolated_fill', False):
            if len(_MODELS_BY_ZONE_ID) > 64:
                _MODELS_BY_ZONE_ID.clear()
            _publish_model(zone, m)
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


def kicad_fill_hole_clearance(pcb_data) -> float:
    """The copper-to-hole clearance KiCad's filler keeps from a foreign drill
    on this board, as KiCad reads it (#1608): the live board's declared rule,
    else the sibling project's ``rules.min_hole_clearance`` -- a declared 0
    is 0, KiCad pours to the hole wall -- else pcbnew's factory 0.25 (a board
    with no project, or a project that leaves the key out). Probed on
    10.0.3. The default ZoneFillModel stamps at it."""
    try:
        from obstacle_map import _live_hole_rule, _file_hole_floor
        live = _live_hole_rule(pcb_data)
        if live is not None:
            return max(0.0, float(live))
        path = getattr(pcb_data, 'source_path', '') or ''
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
    conservative model cannot be built (an oversize zone) the default model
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
            net_clearances = dict(getattr(pcb_data, _NC_ATTR, None) or {})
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
    base = dict(getattr(pcb_data, _NC_ATTR, None) or {})
    zc = zone.clearance if zone.clearance is not None \
        else defaults.PLANE_ZONE_CLEARANCE
    own = zone.net_id
    nc = {nid: max(zc, base.get(nid, 0.0)) + margin
          for nid in list((getattr(pcb_data, 'nets', None) or {}).keys()) + [0]
          if nid != own}
    if own in base:
        nc[own] = base[own]
    m = ZoneFillModel(pcb_data, zone, net_clearances=nc)
    return m if m.ok else None


def lookup_zone_model(zone):
    """Prebuilt model for this zone OBJECT, or None. No pcb_data needed --
    for call sites that only carry the zone (build happens elsewhere)."""
    of, m = _MODELS_BY_ZONE_ID.get(id(zone)) or (None, None)
    return m if (m is not None and of is zone and m.ok) else None
