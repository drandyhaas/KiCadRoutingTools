"""
Under-pad grid escape for dense BGAs (issue #122).

The channel-template fanout confines every layer to the gaps BETWEEN ball rows,
so on a fully-populated array a handful of channels over-subscribe (conflict
cliques far exceeding the layer count) and the deepest balls cannot escape - the
ulx3s 22x22 floors at ~11 dropped balls no matter how channels/layers are
balanced.

The fix exploits a fact the channel model ignores: SMD pads block only F.Cu, so
inner-layer copper can run STRAIGHT UNDER the pad field. Each signal ball drops
a via in its own pad and escapes on an inner layer, mostly as a straight radial
run beneath the pads, jogging into a between-ball channel only where a via or an
already-placed track is in the way. Plane balls (nets the caller excluded from
the fanout) are NOT fanned - they tap their plane through a via (an obstacle here,
not an escape); dense power rails the caller still wants fanned ARE escaped like
any other signal (issue #218). Routing the deepest
balls first (inside-out) lets the interior claim the scarce central space before
the outer balls, which have the open rim, consume it.

A prototype of this model escapes all 210 ulx3s signals on its 4 layers with
plain via-in-pad (no dog-bone). This module is the production router: a small
per-ball grid search (straight-first) over a layered occupancy grid built from
the board's real pads, vias and copper.

The JOINT escape (`joint=True`, generate_bga_fanout(escape_method=
'jointescape')) lays a plan made for the whole array at once
(nothing in the repository makes one at present): one move for every ball -- a bus's balls and the array's
other signal and power balls. A ball-by-ball fanout lays each escape the
cheapest way for that ball and cannot know which other balls still need a way
out. The joint escape runs on this same grid, exact checks and via rules, and
differs only where laying such a plan needs it to:
* the planned moves are laid BEFORE the generic phases (Phase A's surface
  escapes, Phase B's via reservations, the inner coupled pairs), so a ball the
  plan does not cover cannot take a planned ball's lane first;
* a planned plane-ball DROP (kind 'drop') is laid before anything else, and a
  planned STRAP (kind 'strap') joins a ball to an adjacent ball of its own
  net, so a multi-ball net's balls share one escape;
* coordinates snap to the grid's nodes within a hundredth of a cell (_Occ).
Any caller may hold each net to its own layers (`net_layers`) and escape some
nets first in every phase (`priority_nets`); the joint escape's bus does.
"""
from __future__ import annotations

import heapq
import math
import os
from array import array
from bisect import bisect_left, bisect_right
from collections import Counter
from typing import Dict, List, Optional, Set, Tuple

import eight_ways
from kicad_parser import Footprint, PCBData
from mask_openings import pad_asks
from bga_fanout.types import BGAGrid
from bga_fanout.geometry import clamp_via_to_pad, endpoint_on_pad
from bga_fanout.geometry import pad_reach as _pad_reach
# #1568: a via or stub against a pad is measured on check_drc's own pad
from check_drc import point_to_pad_distance as _pt_pad_d
from check_drc import segment_pad_gap as _seg_pad_d
from geometry_utils import segment_to_segment_distance
from list_nets import fab_floors, fab_floor_ladder, fab_floor_min, warn_fab_escalation
from net_queries import KICAD_DRC_EPSILON_MM

#: Every via this engine drills is a THROUGH via: the writer gives it no type
#: word, so KiCad loads it as one whatever its `(layers ...)` pair says. The
#: pair used to be `[layers[0], layers[-1]]`, the escape list's two ends, which
#: the back-side flip frame and a full-stack run's layer order leave on an
#: inner layer -- `(layers "B.Cu" "In6.Cu")` on zynq7020_som -- a pair anything
#: reading it as the span took for a blind via (found reviewing #1268).
THROUGH_VIA_LAYERS = ('F.Cu', 'B.Cu')


def _custom_polys(pad):
    """The pad's REAL polygon copper (board mm) if it is a custom-shape pad,
    else None. For a custom pad pad.size_x/size_y is only its symmetric bbox,
    which for an off-centre outline (a meander antenna, a comb/finger pad) is a
    gross over-estimate -- the #232 phantom class."""
    if getattr(pad, 'shape', None) == 'custom':
        return getattr(pad, 'polygons', None) or None
    return None


def _pad_extent(pad):
    """(centre_x, centre_y, radius) of the pad's copper. For a custom pad this
    is the bounding circle of the REAL polygons (contains all copper, never
    under-blocks) instead of the bbox disk centred on the pad origin, which for
    an off-centre outline phantom-blocks vias far from any copper (mikoto's AE1
    antenna: a Ø20mm bbox disk reaching a QFN 8mm away)."""
    polys = _custom_polys(pad)
    if polys:
        pts = [pt for poly in polys for pt in poly]
        if pts:
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            cx = (min(xs) + max(xs)) / 2.0
            cy = (min(ys) + max(ys)) / 2.0
            r = max(math.hypot(px - cx, py - cy) for px, py in pts)
            return cx, cy, r
    return pad.global_x, pad.global_y, max(pad.size_x, pad.size_y) / 2.0


#: After so many cells an escape search is asked whether it has a way at all (_Occ.way_out): they take as long as the answer does on a large array
WAY_ASKED_AT = 2000

# Cardinal + diagonal steps; straight moves are cheaper so routes stay straight.
_STEPS = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]


_REL_DISK_SPANS = {}


def _rel_disk_spans(fx, fy, thr, rc):
    """_Occ._disk_spans of a centre at sub-cell offset (fx, fy) from cell
    (0, 0), unclipped: columns and rows within rc of it, [(da, db0, db1)].

    Span edges are re-tested with the ORIGINAL per-cell predicate (identical
    expression and evaluation order), so membership is bit-identical; the
    sqrt only seeds them."""
    spans = []
    for a in range(-rc, rc + 1):
        adx2 = (a - fx) ** 2
        rem = thr - adx2
        if rem < 0:
            continue
        half = rem ** 0.5
        b0 = int(fy - half) - 1
        b1 = int(fy + half) + 1
        if b0 < -rc:
            b0 = -rc
        if b1 > rc:
            b1 = rc
        while b0 <= b1 and (a - fx) ** 2 + (b0 - fy) ** 2 > thr:
            b0 += 1
        while b1 >= b0 and (a - fx) ** 2 + (b1 - fy) ** 2 > thr:
            b1 -= 1
        if b0 > b1:
            continue
        while b0 - 1 >= -rc and (a - fx) ** 2 + (b0 - 1 - fy) ** 2 <= thr:
            b0 -= 1
        while b1 + 1 <= rc and (a - fx) ** 2 + (b1 + 1 - fy) ** 2 <= thr:
            b1 += 1
        spans.append((a, b0, b1))
    return tuple(spans)


# Span memo shared by every _Occ on the same lattice (origin, extent, res, size,
# CELL_EPS): the column spans of a capsule, ring or polygon keep-out are a pure
# function of the lattice and the shape, so a later grid over the same window
# reuses them. The under-pad shrink rescue rebuilds the whole BGA window for
# every one-ball attempt while only a few tracks changed since the last
# (a grid build was 86% of its time on one board); nominal and rescue runs at one rung
# share keep radii. Bounded: a lattice's memo is cleared at _SPAN_MEMO_MAX
# entries, and only the _SPAN_LATTICES most recent lattices are kept.
_SPAN_MEMOS = {}
_SPAN_MEMO_MAX = 200000
_SPAN_LATTICES = 4


def _lattice_memo(key):
    m = _SPAN_MEMOS.pop(key, None)
    if m is None:
        m = {}
        while len(_SPAN_MEMOS) >= _SPAN_LATTICES:
            del _SPAN_MEMOS[next(iter(_SPAN_MEMOS))]
    elif len(m) >= _SPAN_MEMO_MAX:
        m.clear()
    _SPAN_MEMOS[key] = m
    return m


class _Occ:
    """Layered occupancy grid over the BGA escape region.

    One bytearray per copper layer. A set cell is blocked for new track
    centerlines on that layer. Obstacles are inflated by their own half-size
    plus the track half-width plus clearance, so a clear cell guarantees the
    track edge clears the obstacle edge by `clearance`.
    """

    def __init__(self, bounds, res, layers):
        self.x0, self.y0, self.x1, self.y1 = bounds
        self.res = res
        self.layers = layers
        self.nl = len(layers)
        self.nx = int((self.x1 - self.x0) / res) + 2
        self.ny = int((self.y1 - self.y0) / res) + 2
        self.grid = [bytearray(self.nx * self.ny) for _ in range(self.nl)]
        # Soft keep-outs (movable passives' pads, #278): running here is legal
        # but leaves a PAD-SEGMENT graze the cap-placement step may be unable
        # to move away from (an 0805 doesn't fit between two escape legs), so
        # routes prefer to avoid these cells and only pay when boxed in.
        # soft_owner records the pad's net per cell (-1 once two nets share a
        # cell): a route crossing its OWN cap's pad is no graze and pays
        # nothing.
        self.soft = [bytearray(self.nx * self.ny) for _ in range(self.nl)]
        self.soft_owner = {}
        self.has_soft = False
        # One shared run of set bytes for the block_* slice blits (sliced to
        # length per span); ny is the longest span any column can need.
        self._ones = b'\x01' * self.ny
        self._disk_memo = {}       # #864: see disk_cells
        # Copper only SOME nets may enter (#1682): a filled graphic, and what
        # the nets being escaped have on the board already. `grid` cannot hold
        # it, being net-blind and lifted by a ball's home, so it stands apart:
        # one array per layer (None until something is stamped), each cell an
        # index into `owned_nets`, the nets that cell does not block. Index 1
        # blocks all. Two bytes a cell: a large array has hundreds of nets.
        self.owned = None
        self.owned_nets = [None, frozenset()]
        self._owned_at = {frozenset(): 1}       # {nets: their index}
        # The cells the board's edges block (#1677), apart from `grid`: a
        # ball's home exemption lifts `grid`, and must not lift these past
        # the copper KiCad lets reach the edge (see edge_cell).
        self.edge = None
        self._memo_key = None
        self._memo = None

    def span_memo(self):
        """The shared span memo of this lattice (see _SPAN_MEMOS). CELL_EPS
        is part of the key: the engine raises it on a joint grid after
        construction, and `cell` (block_poly's bounds) reads it."""
        key = (self.x0, self.y0, self.x1, self.y1, self.res, self.nx, self.ny,
               self.CELL_EPS)
        if key != self._memo_key:
            self._memo_key = key
            self._memo = _lattice_memo(key)
        return self._memo

    # The lattice is a NODE lattice: cell (ix, iy) is the point
    # x0 + ix*res (see `xy`), and a coordinate is quantised by truncation.
    # A point within a billionth of a cell of a node belongs to THAT node,
    # in every frame. Balls sit exactly on nodes whenever the window
    # margin is a whole number of cells (0.8 / 1.0 / 0.5 mm pitches on the
    # 0.025 grid), and a plain truncation then let the last bit of the
    # coordinate choose between the node and the one below it, so the same
    # board shifted in memory by whole cells fanned out differently (#622
    # pose gate, 2026-09-08: a corner ball out of the other face, five nets
    # re-assigned by the rescue). The LOWER cell was tried first and was
    # translation-invariant too, but it moved every on-node ball one cell
    # down: a via-in-pad at the ball centre with its stub starting a cell
    # away (tests/test_bga_fanout_dogbone.py, ulx3s B12).
    CELL_EPS = 1e-9
    # The joint escape lays a plan made in EXACT geometry, whose lanes stand on
    # the half-pitch lattice: a run along a ball line passes a drop via in the
    # diagonal gap at 0.400 mm against its 0.375 mm keep-out. A billionth of a
    # cell snapped only exact nodes, and zynq_ad9364 U1's balls stand 0.2 um
    # BELOW theirs (board coordinates such as 93.409775): truncated a whole
    # cell low, the 25 um margin was gone and every such planned leg read
    # blocked, and a last leg ended on its goal cell's node 25 um off its
    # exit, slanted into its neighbour. A hundredth of a cell (0.25 um at
    # 0.025) snaps them; a coordinate further off a node is quantised as
    # before. The engine sets it on its grid when `joint`.
    JOINT_CELL_EPS = 1e-2

    def cell(self, x, y):
        return (int((x - self.x0) / self.res + self.CELL_EPS),
                int((y - self.y0) / self.res + self.CELL_EPS))

    def xy(self, ix, iy):
        return (self.x0 + ix * self.res, self.y0 + iy * self.res)

    def cells_along(self, p, q):
        """The cells to ask about for a straight run p->q. From node to node in
        one of the eight directions, the nodes it runs through: sampled between
        them, where `cell` takes the lower node of both axes, a diagonal that
        falls on one axis and rises on the other read the diagonal beside it,
        and stood 0.7 of a cell nearer a pad than its answer. Else a sample
        every half cell."""
        (x0, y0), (x1, y1) = p, q
        a, b, c, d = ((x0 - self.x0) / self.res, (y0 - self.y0) / self.res,
                      (x1 - self.x0) / self.res, (y1 - self.y0) / self.res)
        n = int(max(abs(x1 - x0), abs(y1 - y0)) / (self.res * 0.5)) + 1
        nodes = [round(v) for v in (a, b, c, d)]
        i, j = nodes[2] - nodes[0], nodes[3] - nodes[1]
        if all(abs(v - w) < 1e-6 for v, w in zip((a, b, c, d), nodes)) and (not i or not j or abs(i) == abs(j)):
            k = max(abs(i), abs(j), 1)
            return [(nodes[0] + i * t // k, nodes[1] + j * t // k) for t in range(k + 1)]
        return [self.cell(x0 + (x1 - x0) * t / n, y0 + (y1 - y0) * t / n) for t in range(n + 1)]

    def inside(self, ix, iy):
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    def _disk_spans(self, x, y, r):
        """Column spans [(a, b_lo, b_hi)] of the _disk membership -- EXACTLY
        the cells the per-cell predicate admits (span edges are re-tested
        with the original arithmetic so floating-point rounding can never
        flip a boundary cell), but computed with one sqrt per column instead
        of float math per cell. The 28.6M-yield _disk generator was 42% of a
        BGA fanout profile; the block_* writers blit these spans instead."""
        # The centre in cell units, to a billionth of a cell: a point on a
        # node (every ball, when the window margin is whole cells) is an
        # exact integer here, and boundary cells at an exact integer
        # radius (i*i + j*j == (r/res)**2, e.g. 3-4-5) are then decided
        # the same way in every frame. Raw, the last bit of the
        # coordinate difference decided them: the same board moved
        # 10 mm stamped 244 boundary cells differently (#622 pose
        # gate, 2026-09-08) and one net's jog took the other side.
        fx = round((x - self.x0) / self.res, 9)
        fy = round((y - self.y0) / self.res, 9)
        cx, cy = int(fx), int(fy)
        rc = int(r / self.res) + 2
        thr = (r / self.res) ** 2
        # The spans depend on the centre only through its sub-cell offset:
        # cx, cy are whole numbers and fx - cx is exact (Sterbenz), so
        # (a - fx) == ((a - cx) - (fx - cx)) bit for bit and every predicate
        # below is the same float in either frame. A BGA's balls share a few
        # offsets, so one relative span list serves the whole field; only the
        # translation and the grid clip run per call.
        ox = fx - cx
        oy = fy - cy
        key = (ox, oy, thr, rc)
        rel = _REL_DISK_SPANS.get(key)
        if rel is None:
            rel = _rel_disk_spans(ox, oy, thr, rc)
            if len(_REL_DISK_SPANS) >= 100000:
                _REL_DISK_SPANS.clear()
            _REL_DISK_SPANS[key] = rel
        nx1 = self.nx - 1
        ny1 = self.ny - 1
        if cx - rc >= 0 and cx + rc <= nx1 and cy - rc >= 0 and cy + rc <= ny1:
            return [(cx + da, cy + b0, cy + b1) for da, b0, b1 in rel]
        spans = []
        for da, db0, db1 in rel:
            a = cx + da
            if a < 0 or a > nx1:
                continue
            b0 = cy + db0
            b1 = cy + db1
            if b0 < 0:
                b0 = 0
            if b1 > ny1:
                b1 = ny1
            if b0 <= b1:
                spans.append((a, b0, b1))
        return spans

    def _disk(self, x, y, r):
        """Cells whose lattice point lies within r of the REAL point (x, y).

        Membership is tested against the true coordinate, not the truncated
        cell index: a via at y=70.999999 truncates a full cell low, shifting
        its keepout disk by up to res and letting a route one cell past the
        shifted disk graze the real via by up to res (issue #278).
        """
        for a, b0, b1 in self._disk_spans(x, y, r):
            for b in range(b0, b1 + 1):
                yield a, b

    def disk_cells(self, x, y, r):
        """``frozenset(_disk(x, y, r))``, MEMOISED per (x, y, r) (#864).

        _carve_foreign re-derives the same foreign pad / via / track disks for
        every anchor of every ball and for every rescue attempt (8 attempts on
        one system76_launch net: 100M _disk yields, 397 of 433 s, most of it
        the GC re-traversing the freshly built sets). Adjacent balls share
        their neighbours, so the memo collapses that to one build per disk.
        Built from _disk_spans, so membership is identical to _disk.

        The carve takes its disks as column runs (disk_runs, the same memo
        entry) and never builds them; this builds the set on first use."""
        entry = self._disk_entry(x, y, r)
        cells = entry[1]
        if cells is None:
            cells = entry[1] = frozenset((a, b) for a, b0, b1 in entry[0]
                                         for b in range(b0, b1 + 1))
        return cells

    def _disk_entry(self, x, y, r):
        """The memo entry [spans, frozenset or None] for disk (x, y, r).

        Keyed to a micron, so the FIRST (x, y, r) asked for under a key
        decides the cells for every later ask -- both accessors share the
        entry, so they always agree on which cells that is."""
        key = (round(x, 6), round(y, 6), round(r, 6))
        entry = self._disk_memo.get(key)
        if entry is None:
            entry = [self._disk_spans(x, y, r), None]
            if len(self._disk_memo) >= 200000:
                self._disk_memo.clear()
            self._disk_memo[key] = entry
        return entry

    def disk_runs(self, x, y, r):
        """disk_cells(x, y, r) as column runs [(a, b0, b1)], from the same
        memo entry (a disk is at most one run of rows per column)."""
        return self._disk_entry(x, y, r)[0]

    @staticmethod
    def cell_columns(cells):
        """``cells`` indexed for cells_in_runs: column a -> sorted rows b."""
        cols = {}
        for a, b in cells:
            cols.setdefault(a, []).append(b)
        for rows in cols.values():
            rows.sort()
        return cols

    @staticmethod
    def cells_in_runs(runs, cols):
        """The cells of a set (``cols`` = its cell_columns) whose row lies in
        one of its column's runs: ``runs`` maps a column to [(b0, b1)], the
        disk_runs of any number of disks. That is the union of those disks
        cut to the set, found per column by bisection, with neither a disk
        nor the union ever built. Sorts the run lists in place."""
        out = []
        for a, iv in runs.items():
            rows = cols.get(a)
            if not rows:
                continue
            iv.sort()
            lo, hi = iv[0]
            for b0, b1 in iv:
                if b0 > hi + 1:
                    out.extend([(a, b) for b in rows[bisect_left(rows, lo):
                                                    bisect_right(rows, hi)]])
                    lo = b0
                if b1 > hi:
                    hi = b1
            out.extend([(a, b) for b in rows[bisect_left(rows, lo):
                                            bisect_right(rows, hi)]])
        return out

    def block_layer(self, li, x, y, r):
        g = self.grid[li]
        ny = self.ny
        ones = self._ones
        for a, b0, b1 in self._disk_spans(x, y, r):
            s = a * ny
            g[s + b0:s + b1 + 1] = ones[:b1 - b0 + 1]

    def block_all(self, x, y, r):
        ny = self.ny
        ones = self._ones
        for a, b0, b1 in self._disk_spans(x, y, r):
            s = a * ny
            run = ones[:b1 - b0 + 1]
            for li in range(self.nl):
                self.grid[li][s + b0:s + b1 + 1] = run

    def _capsule_spans(self, p, q, r):
        """_capsule_spans_raw through the lattice's span memo. The list is
        shared: callers iterate it, never change it."""
        key = ('c', p[0], p[1], q[0], q[1], r)
        memo = self.span_memo()
        spans = memo.get(key)
        if spans is None:
            spans = memo[key] = self._capsule_spans_raw(p, q, r)
        return spans

    def _capsule_spans_raw(self, p, q, r):
        """Column spans of the CAPSULE: every cell within `r` of segment p-q,
        in one pass instead of sampling ~25 disks along it and merging.

        A capsule is CONVEX, so its intersection with a lattice column is
        exactly one interval -- which is what makes the direct form possible.
        The interval is the union of three convex pieces' slices (the two end
        disks and the body rectangle); for a convex set that union is itself
        the interval [min lo, max hi], so no merging is needed.

        NOT bit-identical to the sampled union it replaces, and deliberately
        so. Sampling at `res` spacing yields a scalloped shape slightly INSIDE
        the true capsule: the sagitta between two sample disks of radius r at
        spacing d is d^2/(8r), which at res=0.025 and r=0.15 is 0.0005 mm --
        2% of ONE cell. This version blocks the true capsule, so it can admit
        a boundary cell the scallop missed. That direction is the safe one
        (a marginally LARGER keep-out never lets copper closer to an
        obstacle).

        Measured against the sampled union over 60 random segments (32,797
        cells): the capsule ADDS 43 cells (0.131%) and MISSES none -- and it
        matches the true point-to-segment predicate exactly, so the sampled
        union was the approximation, not this. On a real ulx3s U1 underpad
        fanout the whole visible effect was ONE net's 45-degree jog moving one
        grid cell (0.025 mm) along its run: 199 escapes, identical failure
        counts, identical via set, total copper delta exactly 0.
        """
        res = self.res
        inv = 1.0 / res
        # Endpoints in cell units to a billionth of a cell (see
        # _disk_spans): an edge of the capsule landing exactly on a node
        # row is then decided the same way in every frame -- everything
        # below is arithmetic on these four numbers and R.
        fx0 = round((p[0] - self.x0) * inv, 9)
        fy0 = round((p[1] - self.y0) * inv, 9)
        fx1 = round((q[0] - self.x0) * inv, 9)
        fy1 = round((q[1] - self.y0) * inv, 9)
        R = r * inv
        thr = R * R
        lo_x = fx0 if fx0 < fx1 else fx1
        hi_x = fx0 if fx0 > fx1 else fx1
        a0 = int(lo_x - R) - 1
        a1 = int(hi_x + R) + 1
        if a0 < 0:
            a0 = 0
        if a1 > self.nx - 1:
            a1 = self.nx - 1
        blo_lim = 0
        bhi_lim = self.ny - 1

        dx = fx1 - fx0
        dy = fy1 - fy0
        seg_len2 = dx * dx + dy * dy
        # Body rectangle corners: P +- R*n and Q +- R*n, n the unit normal.
        if seg_len2 > 0.0:
            inv_len = 1.0 / (seg_len2 ** 0.5)
            nx_ = -dy * inv_len * R
            ny_ = dx * inv_len * R
            rect = ((fx0 + nx_, fy0 + ny_), (fx1 + nx_, fy1 + ny_),
                    (fx1 - nx_, fy1 - ny_), (fx0 - nx_, fy0 - ny_))
        else:
            rect = None

        spans = []
        for a in range(a0, a1 + 1):
            lo = 1e30
            hi = -1e30
            # the two end disks
            d = thr - (a - fx0) * (a - fx0)
            if d >= 0.0:
                h = d ** 0.5
                if fy0 - h < lo:
                    lo = fy0 - h
                if fy0 + h > hi:
                    hi = fy0 + h
            d = thr - (a - fx1) * (a - fx1)
            if d >= 0.0:
                h = d ** 0.5
                if fy1 - h < lo:
                    lo = fy1 - h
                if fy1 + h > hi:
                    hi = fy1 + h
            # the body rectangle, sliced by the vertical line x = a
            if rect is not None:
                for i in range(4):
                    xA, yA = rect[i]
                    xB, yB = rect[(i + 1) & 3]
                    if (xA <= a <= xB) or (xB <= a <= xA):
                        if xA != xB:
                            t = (a - xA) / (xB - xA)
                            y = yA + (yB - yA) * t
                        else:
                            y = yA if yA < yB else yB
                            if y < lo:
                                lo = y
                            y = yA if yA > yB else yB
                        if y < lo:
                            lo = y
                        if y > hi:
                            hi = y
            if hi < lo:
                continue
            b0 = int(lo)
            if lo < 0 and lo != b0:
                b0 -= 1          # int() truncates toward zero
            b1 = int(hi)
            if hi < 0 and hi != b1:
                b1 -= 1
            # Lattice cells are the INTEGER points inside [lo, hi].
            if b0 < lo:
                b0 += 1
            if b0 < blo_lim:
                b0 = blo_lim
            if b1 > bhi_lim:
                b1 = bhi_lim
            if b0 > b1:
                continue
            spans.append((a, b0, b1))
        return spans

    def block_segment(self, li, p, q, r):
        """Block the capsule around segment p-q.

        Was: sample ~25 disks along the segment, collect per-column intervals,
        sort and merge them, blit. Now: _capsule_spans computes the one
        interval each column can have directly, so there is nothing to merge.
        Measured 288.6 -> 12.6 us/segment; the sampled union also MISSED
        0.131% of the cells genuinely within r (the scallops between sample
        disks), so this is both faster and closer to the real predicate.
        """
        key = ('s', p[0], p[1], q[0], q[1], r)
        memo = self.span_memo()
        runs = memo.get(key)
        if runs is None:
            # (begin and end of each run, one after the other in one array: as
            # tuples in lists those of a large board's rescue took half a
            # gigabyte, a tenth of a kilobyte a run)
            ny = self.ny
            runs = memo[key] = array('i', [v for a, b0, b1 in self._capsule_spans_raw(p, q, r) for v in (a * ny + b0, a * ny + b1 + 1)])
        g = self.grid[li]
        ones, its = self._ones, iter(runs)
        for s0, s1 in zip(its, its):
            g[s0:s1] = ones[:s1 - s0]

    def block_poly(self, polys, r, li=None):
        """Keep-out for a custom pad's REAL polygon copper: block every cell
        whose lattice point lies within `r` mm of any polygon (li=None => all
        copper layers). The accurate analogue of block_all/block_layer's bbox
        disk -- mirrors the main obstacle map's polygon rasteriser so a
        meander-antenna / comb pad stops phantom-blocking escapes far from any
        real copper (#232 class, BGA side). The cell indices come through
        the lattice's span memo (see _SPAN_MEMOS)."""
        import numpy as np
        key = ('p', tuple(tuple(map(tuple, poly)) for poly in polys), r)
        memo = self.span_memo()
        hits = memo.get(key)
        if hits is None:
            hits = memo[key] = self._poly_hits(polys, r)
        if not len(hits):
            return
        for k in (range(self.nl) if li is None else (li,)):
            np.frombuffer(self.grid[k], dtype=np.uint8)[hits] = 1

    def _poly_hits(self, polys, r):
        """block_poly's cells as an array of grid indices (ix * ny + iy).
        Shared through the span memo: never change it."""
        import numpy as np
        from routing_utils import _kernels
        poly_keepout_cells = _kernels().poly_keepout_cells
        pts = [pt for poly in polys for pt in poly]
        if not pts:
            return np.empty(0, dtype=np.int64)
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        ia, ja = self.cell(min(xs) - r, min(ys) - r)
        ib, jb = self.cell(max(xs) + r, max(ys) + r)
        thr = r + 1e-9
        # #561: threshold DECISION, not exact distance -- per polygon, the
        # inside test, then each edge's bbox reject and point-to-segment
        # distance <= thr (identical accept/reject outcome to
        # _point_to_polys_distance(...) <= thr). The cell loop runs in Rust
        # (grid_router.poly_keepout_cells) with the same float expressions
        # in the same order as _point_in_poly / point_to_segment_distance.
        offs = [0]
        for poly in polys:
            offs.append(offs[-1] + len(poly))
        return poly_keepout_cells(
            np.array([(p[0], p[1]) for p in pts], dtype=np.float64),
            np.asarray(offs, dtype=np.int64), thr,
            float(self.x0), float(self.y0), float(self.res),
            max(0, ia), min(self.nx, ib + 1),
            max(0, ja), min(self.ny, jb + 1), self.ny)

    def blocked(self, li, ix, iy):
        return self.grid[li][ix * self.ny + iy]

    def way_out(self, start, on, lifted, net_id, box, side=None, via_at=None):
        """WHETHER THE ESCAPE SEARCH (generate_underpad_escape's astar) HAS A WAY AT ALL from `start` (ix, iy, layer) to a cell outside
        `box` (x0, y0, x1, y1), on its left / right / up / down where `side` names one. A search without one asks every cell it can come
        to before it says so, in Python: 175 of the 179 s of a dense array's searches, and some milliseconds here.

        A straight step needs its cell free, a diagonal one the two cells beside it as well, so the search comes to those cells that
        hang together side by side with the start, whatever the steps cost: a labelled map, a layer at a time (`on`: the layers a track
        may run on). Free is what the search steps on: no stamp, or one in the ball's own ground (`lifted`: {layer: cells}), and no owned
        stamp of other nets. `via_at(ix, iy)`, None where no via may be set: whether one may stand there, asked of cells of the
        ball's own ground (lifted[None]) alone; but at the start the layer it goes down to has to be open there."""
        import numpy as np
        from scipy import ndimage
        x0, y0, x1, y1 = box
        a0, b0, a1, b1 = max(x0 - 1, 0), max(y0 - 1, 0), min(x1 + 1, self.nx - 1), min(y1 + 1, self.ny - 1)
        sx, sy, top = start
        # (the row or column of cells beyond each edge of the box, where the map has one)
        rims = [(what, at) for what, at, there in (('left', np.s_[0, :], a0 < x0), ('right', np.s_[-1, :], a1 > x1),
                                                   ('up', np.s_[:, 0], b0 < y0), ('down', np.s_[:, -1], b1 > y1)) if there]
        maps = {}

        def of(li):
            """(the pieces of layer li, those that reach the outside)"""
            if li not in maps:
                cut = lambda g, kind: np.frombuffer(g, dtype=kind).reshape(self.nx, self.ny)[a0:a1 + 1, b0:b1 + 1]        # noqa: E731
                free = cut(self.grid[li], np.uint8) == 0
                for ix, iy in lifted.get(li, ()):
                    if a0 <= ix <= a1 and b0 <= iy <= b1:
                        free[ix - a0, iy - b0] = True
                if self.owned is not None:
                    free &= np.array([not n or net_id in its for n, its in enumerate(self.owned_nets)])[cut(self.owned[li], np.uint16)]
                if li == top:
                    free[sx - a0, sy - b0] = True
                for what, at in rims:
                    if side and what != side:
                        free[at] = False
                its = ndimage.label(free)[0]
                maps[li] = its, {n for what, at in rims if not side or what == side for n in its[at].tolist()} - {0}
            return maps[li]

        def comes_out(via):
            """...a via standing where `via` says"""
            come, new = {li: set() for li in on}, []
            if top in come:
                come[top].add(int(of(top)[0][sx - a0, sy - b0]))
                new.append(top)
            at = [(sx, sy)] if (sx, sy) in lifted[None] else []         # (cells to change the layer at, as they are come to)
            while True:
                if any(come[li] & of(li)[1] for li in new):
                    return True
                if via_at is None:
                    return False
                for li in new:
                    its = of(li)[0]
                    at += [c for c in lifted[None] if a0 <= c[0] <= a1 and b0 <= c[1] <= b1 and int(its[c[0] - a0, c[1] - b0]) in come[li]]
                new = []
                for c in dict.fromkeys(at):
                    a, b = c[0] - a0, c[1] - b0
                    for li in on:
                        if c != (sx, sy) and self.blocked(li, *c):
                            continue
                        its = of(li)[0]
                        # (its foot may stand on a stamped cell: the track goes on to those beside it)
                        got = {int(its[a, b])} - {0} or {int(its[q]) for q in ((a - 1, b), (a + 1, b), (a, b - 1), (a, b + 1))
                                                          if 0 <= q[0] < its.shape[0] and 0 <= q[1] < its.shape[1]} - {0}
                        if got - come[li] and via(*c):
                            come[li] |= got
                            new.append(li)
                at, new = [], list(dict.fromkeys(new))
                if not new:
                    return False
        # (first as if a via might stand anywhere: most have no way even so, and no place is judged for them)
        return comes_out(lambda ix, iy: True) and (via_at is None or comes_out(via_at))

    def _owned_tag(self, owners):
        tag = self._owned_at.get(owners)
        if tag is None:
            if len(self.owned_nets) > 0xffff:
                return 1
            tag = self._owned_at[owners] = len(self.owned_nets)
            self.owned_nets.append(owners)
        return tag

    def stamp_owned(self, li, spans, owners):
        """Block `spans` on layer li for every net but `owners`. A cell two
        stamps share is open only to the nets both leave it open to."""
        if self.owned is None:
            self.owned = [array('H', bytes(2 * self.nx * self.ny)) for _ in range(self.nl)]
        g = self.owned[li]
        tag = self._owned_tag(owners)
        ny = self.ny
        for a, b0, b1 in spans:
            for i in range(a * ny + b0, a * ny + b1 + 1):
                old = g[i]
                g[i] = tag if old in (0, tag) else self._owned_tag(
                    self.owned_nets[old] & owners)

    def owned_foreign(self, li, ix, iy, net_id=None):
        """Does an owned stamp block net_id here? (None: a net not known, so
        an owner's stamp blocks it too.)"""
        if self.owned is None:
            return False
        t = self.owned[li][ix * self.ny + iy]
        return bool(t) and (net_id is None or net_id not in self.owned_nets[t])

    def ring_spans(self, ring):
        """_ring_spans_raw through the lattice's span memo; shared, never
        change it."""
        key = ('r', tuple(map(tuple, ring)))
        memo = self.span_memo()
        spans = memo.get(key)
        if spans is None:
            spans = memo[key] = self._ring_spans_raw(ring)
        return spans

    def _ring_spans_raw(self, ring):
        """Column spans of the lattice points inside `ring`, by even-odd."""
        n = len(ring)
        xs = [p[0] for p in ring]
        a0 = max(0, int(math.ceil((min(xs) - self.x0) / self.res)))
        a1 = min(self.nx - 1, int(math.floor((max(xs) - self.x0) / self.res)))
        spans = []
        for a in range(a0, a1 + 1):
            x = self.x0 + a * self.res
            ys = []
            for i in range(n):
                xi, yi = ring[i]
                xj, yj = ring[(i + 1) % n]
                if (xi > x) != (xj > x):
                    ys.append(yi + (x - xi) * (yj - yi) / (xj - xi))
            ys.sort()
            for k in range(0, len(ys) - 1, 2):
                b0 = max(0, int(math.ceil((ys[k] - self.y0) / self.res)))
                b1 = min(self.ny - 1, int(math.floor((ys[k + 1] - self.y0) / self.res)))
                if b0 <= b1:
                    spans.append((a, b0, b1))
        return spans

    def ring_keep_spans(self, ring, r):
        """Column spans of every cell inside `ring` or within r of it."""
        spans = list(self.ring_spans(ring))
        n = len(ring)
        for i in range(n):
            p, q = ring[i], ring[(i + 1) % n]
            if (max(p[0], q[0]) + r < self.x0 or min(p[0], q[0]) - r > self.x1
                    or max(p[1], q[1]) + r < self.y0 or min(p[1], q[1]) - r > self.y1):
                continue
            spans.extend(self._capsule_spans(p, q, r))
        return spans

    def block_all_spans(self, spans, edge=False):
        ny = self.ny
        ones = self._ones
        if edge and self.edge is None:
            self.edge = bytearray(self.nx * ny)
        for a, b0, b1 in spans:
            s = a * ny
            run = ones[:b1 - b0 + 1]
            for li in range(self.nl):
                self.grid[li][s + b0:s + b1 + 1] = run
            if edge:
                self.edge[s + b0:s + b1 + 1] = run

    def edge_cell(self, c) -> bool:
        """True when the board's edges block cell `c` (block_off_board, and
        block_all_spans with edge=True)."""
        ix, iy = c
        return (self.edge is not None and 0 <= ix < self.nx
                and 0 <= iy < self.ny and self.edge[ix * self.ny + iy] != 0)

    def block_off_board(self, rings):
        """Block every cell outside all of `rings` (the board's outer
        outlines), on every layer. Free when no ring's edge reaches the window
        and the window stands inside one."""
        reach = False
        for ring in rings:
            for i in range(len(ring)):
                p, q = ring[i], ring[(i + 1) % len(ring)]
                if not (max(p[0], q[0]) < self.x0 or min(p[0], q[0]) > self.x1
                        or max(p[1], q[1]) < self.y0 or min(p[1], q[1]) > self.y1):
                    reach = True
                    break
            if reach:
                break
        from check_drc import _point_in_poly
        if not reach and any(_point_in_poly(self.x0, self.y0, r) for r in rings):
            return
        import numpy as np
        on = np.zeros(self.nx * self.ny, dtype=np.uint8)
        for ring in rings:
            for a, b0, b1 in self.ring_spans(ring):
                on[a * self.ny + b0:a * self.ny + b1 + 1] = 1
        off = (on == 0).astype(np.uint8)
        for li in range(self.nl):
            g = np.frombuffer(self.grid[li], dtype=np.uint8)
            g |= off
        if self.edge is None:
            self.edge = bytearray(self.nx * self.ny)
        e = np.frombuffer(self.edge, dtype=np.uint8)
        e |= off

    def mark_soft_layer(self, li, x, y, r, net_id):
        # The cells of _disk, column run by column run, in its order (the
        # owner dict's insertion order is unchanged).
        g = self.soft[li]
        ny = self.ny
        ones = self._ones
        so = self.soft_owner
        for a, b0, b1 in self._disk_spans(x, y, r):
            s = a * ny
            g[s + b0:s + b1 + 1] = ones[:b1 - b0 + 1]
            for idx in range(s + b0, s + b1 + 1):
                key = (li, idx)
                owner = so.get(key)
                if owner is None:
                    so[key] = net_id
                elif owner != net_id:
                    so[key] = -1
        self.has_soft = True

    def soft_foreign(self, li, ix, iy, net_id):
        """True if (ix, iy) on layer li lies in a soft keep-out owned by a
        DIFFERENT net (crossing one's own cap pad is not a graze)."""
        idx = ix * self.ny + iy
        if not self.soft[li][idx]:
            return False
        return self.soft_owner.get((li, idx)) != net_id

    def seg_soft_hits(self, li, p, q, net_id, exempt=None):
        """Number of sampled cells on the centerline p->q that lie in a
        foreign-net soft keep-out on layer li (0 = the run leaves every
        movable passive's pad fully clear). The cells seg_clear asks."""
        hits = 0
        for ix, iy in self.cells_along(p, q):
            if not self.inside(ix, iy):
                continue
            if exempt is not None and (ix, iy) in exempt:
                continue
            if self.soft_foreign(li, ix, iy, net_id):
                hits += 1
        return hits

    def seg_clear(self, li, p, q, exempt=None, net_id=None):
        """True if the track centerline p->q is clear on layer li.

        Tests the centerline cells (the grid is already inflated by obstacle
        half-size + track/2 + clearance, so a clear centerline cell guarantees
        the track edge clears the obstacle edge - same contract astar relies on).
        Cells in `exempt` (a set of (ix, iy), e.g. the ball's own home keepout)
        are ignored, but never an owned stamp (`owned_foreign`, read for
        `net_id`). Asks every cell along the run (`cells_along`).
        """
        for ix, iy in self.cells_along(p, q):
            if not self.inside(ix, iy):
                continue
            if self.owned is not None and self.owned_foreign(li, ix, iy, net_id):
                return False
            if exempt is not None and (ix, iy) in exempt:
                continue
            if self.blocked(li, ix, iy):
                return False
        return True


def _segments_from_cells(occ, cells):
    """Compress a same-layer cell path into (start_xy, end_xy) polyline points."""
    pts = [occ.xy(ix, iy) for (ix, iy) in cells]
    if len(pts) < 2:
        return []
    out = [pts[0]]
    pdir = None
    for a, b in zip(pts, pts[1:]):
        d = (round(b[0] - a[0], 6), round(b[1] - a[1], 6))
        nd = (0 if d[0] == 0 else (1 if d[0] > 0 else -1),
              0 if d[1] == 0 else (1 if d[1] > 0 else -1))
        if pdir is not None and nd != pdir:
            out.append(a)
        pdir = nd
    out.append(pts[-1])
    return out


def _started_at(centre, pts):
    """`pts`, a run as the search laid it on its lattice, started at `centre`
    (its ball's or its via's), which stands up to a cell off that lattice. The
    hair is taken first, under the ball or the via, and the run goes on the line
    the search found clear instead of aslant beside it."""
    if len(pts) < 2:
        return pts
    turn = min(eight_ways.turn_of(centre, pts[1]), key=lambda q: math.dist(centre, q))
    return [centre] + [turn] * (turn != tuple(pts[1])) + pts[1:]


def _fewer_turns(pts, clear):
    """`pts`, a run as the search found it, with fewer turns and no longer. Round
    a ball the search climbs in stairs, one cell on and one aside, as good to it
    as one diagonal: two pieces that run alike with one between them become one
    piece, the one between them before or after it, wherever `clear(a, b)` says
    both do."""
    k = 1
    while k < len(pts) - 2:
        a, b, c, d = pts[k - 1:k + 3]
        (ux, uy), (vx, vy) = (b[0] - a[0], b[1] - a[1]), (d[0] - c[0], d[1] - c[1])
        if abs(ux * vy - uy * vx) < 1e-9 and ux * vx + uy * vy > 0:
            turn = next((q for q in ((b[0] + vx, b[1] + vy), (c[0] - ux, c[1] - uy))
                         if clear(a, q) and clear(q, d)), None)
            if turn is not None:
                pts = eight_ways.corners(pts[:k] + [turn] + pts[k + 2:])
                k = max(1, k - 3)       # (the pieces before it have a new one beside them)
                continue
        k += 1
    return pts


def segment_reaches_window(seg, bounds, reach):
    """True when existing segment `seg` can matter to an escape laid inside
    the occupancy window `bounds` (x0, y0, x1, y1): its extent, grown by
    `reach` (its own half-width plus the largest new copper's half-size plus
    clearance), overlaps the window. (#1315)

    The test used to be "the segment's START point lies inside the window",
    so a foreign track running INTO the ball field from outside was stamped
    or ignored depending on which end KiCad wrote first: on imx6ulz U2 a
    DRAM_DQ5 F.Cu track entering from x=79.9 (window max ~75.0) was never an
    obstacle, VMEM escapes and a DQS0_N via were laid on it, and the fanout
    reported failed 0 -- while the same track written end-first was an
    obstacle and the fanout honestly failed VMEM. A bbox overlap admits a
    segment that may still miss the window diagonally; that is harmless, as
    the capsule stamp clips to the grid and the exact checks measure true
    distance."""
    lo_x = min(seg.start_x, seg.end_x) - reach
    hi_x = max(seg.start_x, seg.end_x) + reach
    lo_y = min(seg.start_y, seg.end_y) - reach
    hi_y = max(seg.start_y, seg.end_y) + reach
    return not (hi_x < bounds[0] or lo_x > bounds[2]
                or hi_y < bounds[1] or lo_y > bounds[3])


def _pt_seg_dist(px, py, x1, y1, x2, y2):
    """the distance from (px, py) to the segment (x1, y1)-(x2, y2)"""
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def stub_track_conflict(net_id, a, b, segs, layer_idx, half_width, clearance,
                        extra=None):
    """Whether the stub a->b (a track of `half_width`, on layer index
    `layer_idx`) comes within `clearance` of another net's TRACK on its OWN
    layer: `segs` [(x1, y1, x2, y2, half_w, net, layer index)]. A track on
    another layer is no conflict -- the stub is single-layer copper; its via,
    which spans the layers, is checked against the vias apart. Conservative:
    each end of either segment against the other. `extra` ({net_id: mm},
    #1529) raises the clearance to a track of a net in a wider class."""
    (gx, gy), (vx, vy) = a, b
    for (x1, y1, x2, y2, half_w, snid, sli) in segs:
        if snid == net_id or sli != layer_idx:
            continue
        lim = half_width + half_w + clearance + (extra or {}).get(snid, 0.0) - 1e-6
        if (_pt_seg_dist(x1, y1, gx, gy, vx, vy) < lim or _pt_seg_dist(x2, y2, gx, gy, vx, vy) < lim
                or _pt_seg_dist(gx, gy, x1, y1, x2, y2) < lim or _pt_seg_dist(vx, vy, x1, y1, x2, y2) < lim):
            return True
    return False


def _cyclic_gc_paused(fn):
    """Run `fn` with Python's CYCLIC collector paused, restored on exit.

    The under-pad escape allocates tens of millions of small objects, and
    CPython 3.14's incremental collector re-traverses what survives on its
    young-generation schedule, at a cost that grows with everything else the
    process holds. Measured on 3.14.0: building 0.8M cells in sets took 1.6 s
    with nothing else retained, 12.4 s with 4M cells retained, 0.25 s paused.
    It was found on the disk frozensets the #864 memo kept; with the carve no
    longer building those (disk_runs), the pause still takes the escapes of
    the rp2350 sheet:558c3023 group route from 81 to 67 s CPU (two pairs).
    Reference counting still frees everything acyclic as it dies, and the
    escape makes no cyclic garbage of its own (a gc.collect() after each of
    glasgow U30's 50 escape calls at a 0.70 mm hole-to-hole floor found
    none), so the pause changes WHEN a collection runs, never what is
    computed -- the precedent is placement/fanout_clearance.py's cap sweep.
    Nested calls are safe: only the outermost call re-enables, and only if
    the collector was enabled when it started."""
    import functools
    import gc

    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        was_enabled = gc.isenabled()
        gc.disable()
        try:
            return fn(*args, **kwargs)
        finally:
            if was_enabled:
                gc.enable()
    return wrapper


@_cyclic_gc_paused
def generate_underpad_escape(footprint: Footprint,
                             pcb_data: PCBData,
                             grid: BGAGrid,
                             layers: List[str],
                             track_width: float,
                             clearance: float,
                             via_size: float,
                             via_drill: float,
                             exit_margin: float,
                             plane_min_pads: int = 6,
                             net_filter_fn=None,
                             diff_pairs=None,
                             diff_pair_gap: float = 0.1,
                             res: float = None,
                             via_cost: float = 14.0,
                             outer_rings: float = math.inf,
                             keepout_margin: float = 0.0,
                             verbose: bool = True,
                             grid_step: float = 0.0,
                             only_pad_keys: Optional[Set[Tuple[float, float]]] = None,
                             dogbone: bool = False,
                             escape_dir_hints: Optional[Dict[
                                 Tuple[float, float], str]] = None,
                             plane_drop_nets: Optional[Set[int]] = None,
                             plane_drop_report: Optional[Dict] = None,
                             plane_net_layers: Optional[Dict[str, List[str]]] = None,
                             # #581: forbid ANY via overlapping its own pad --
                             # dog-bone/off-pad sites only; balls with no legal
                             # off-pad site fail honestly.
                             no_via_in_pad: bool = False,
                             # progress_callback(current, total, label); the
                             # per-ball A* is where a large array's minutes go,
                             # so each escape loop reports its count through
                             # here (GUI status line). None = silent (CLI).
                             progress_callback=None,
                             cancel_check=None,
                             # #1070: the drill hole-to-hole floor to space
                             # this engine's drills at. None = the board's own
                             # min_hole_to_hole (else the fixed default); an
                             # explicit value (the route step's rescue passes
                             # its --hole-to-hole-clearance) is used as given.
                             # Either way raised to the fab floor below.
                             hole_to_hole_clearance: Optional[float] = None,
                             # A BUS laid with the other balls in one call (awx route_bus's joint fanout): its
                             # nets' escapes held to their layers (`net_layers`, net id -> layer names), its
                             # balls escaped first in every phase and never evicted (`priority_nets`, net ids).
                             # None: as before.
                             net_layers: Optional[Dict[int, List[str]]] = None,
                             priority_nets: Optional[Set[int]] = None,
                             # the joint escape (see the module docstring): the plan laid first, its drops and
                             # straps, the fine snap
                             joint: bool = False,
                             # #1529: {net_id: class clearance}. Every OBSTACLE
                             # this engine registers -- a pad, a via, a track
                             # already on the board, a reserved site -- is held
                             # at max(clearance, its net's class); the escaping
                             # ball's own class is the caller's (generate_bga_
                             # fanout re-escapes a classed ball with `clearance`
                             # AT its class). None or {}: as before.
                             net_clearances: Optional[Dict[int, float]] = None
                             ) -> Tuple[List[Dict], List[Dict], List[str]]:
    """Route BGA signal balls to the boundary under the pad field.

    Returns (tracks, vias_to_add, failed_net_names). Plane balls - high-pin-count
    nets the caller excluded from the fanout (or, if no net filter is given, any
    net with >= plane_min_pads pads) - are skipped: they tap their plane and act
    only as via obstacles. Dense power rails that pass the net filter are fanned
    like any signal, so their inner-core balls are not left unescaped (issue #218).

    Differential pairs (issue #182): when `diff_pairs` is given (a dict
    base_name -> DiffPairPads, e.g. from find_differential_pairs), each pair
    whose two balls are routable and ~one pitch apart is escaped *coupled* -
    both balls drop a via on one inner layer, converge to the diff spacing
    (track_width + diff_pair_gap) and run parallel out past the boundary. That
    leaves a clean same-layer, parallel pair of free ends route_diff can pick
    up; without it the two halves escape single-ended and route_diff cannot
    re-pair them. A pair that won't fit a coupled corridor falls back to the
    single-ended escape (still connected, just not coupled).

    Dog-bone mode (issue #128): with `dogbone=True`, inner balls do not drop
    their via IN the pad -- each ball gets a via in the diagonal inter-ball
    gap (a "dog-bone": ball -> short stub -> via), staggered toward the ball's
    escape side, and the inner-layer run starts at that via. This keeps the
    ball-grid positions free of barrels on the inner layers, opening the
    routing streets a via-in-pad grid closes (the human ulx3s escape is 100%
    dog-bone), and eliminates the via-vs-neighbour-ball graze class (#267).
    A ball whose four gap sites are all taken falls back to the classic
    via-in-pad escape, so dog-bone can never escape fewer balls than underpad.
    Coupled diff-pair escapes use each ball's dog-bone site the same way.

    Plane-ball drops (#424 D2): with `plane_drop_nets` (a set of net ids), every
    SMD ball on those nets that the fanout would otherwise skip gets a via NOW
    -- a dog-bone stub + gap via where a gap site is free, else an exact-checked
    via-in-pad tap -- and is NOT routed anywhere: the plane poured later picks
    the via up at fill. This claims the tap while the under-package space is
    still open, instead of leaving the plane step to push a via through the
    finished ball field (the #360 tap-behind-the-ball-wall class). Per-net
    counts are written into `plane_drop_report` when a dict is passed. Drop
    failures are reported there, never in the returned failed list (plane nets
    are not part of the requested/escaped ledger; the plane step's tap search
    remains the fallback).

    The joint escape (`joint=True`, see the module docstring) lays a whole-array
    plan from `escape_dir_hints`: part 0 its plane-ball drops, part 1 its via
    reservations, part 2 its escapes, part 3 its straps, all before the generic
    phases; without it the generic phases A, B and C2 run before part 2, and a
    hint of kind 'drop' or 'strap' is not read as one.

    Cancellation (#621): `cancel_check` is a zero-arg predicate honoured at the
    head of the four escape loops (top-layer coupled pairs, the outside-in
    surface phase, the inner coupled pairs, the inner single balls) -- the same
    contract `batch_route` / `create_plane` already take, so the GUI's Cancel
    button reaches this and nothing new is needed. It BREAKS the loop; it never
    raises (an exception dies in this package's `except Exception` swallowers,
    which is the silent failure the cooperative contract exists to remove).
    Balls already escaped keep their copper; balls the cancel never got
    to are simply absent from BOTH the emitted copper and the returned failed
    list -- an unfinished search has measured nothing, so reporting it as a
    routing failure is exactly the misreading to avoid. The
    caller names that complement (`bga_fanout.LAST_CANCEL_SKIPPED`).
    """
    ref = footprint.reference
    fp_pads = [p for p in footprint.pads if p.net_id]

    # Net classification within this footprint.
    fp_net_counts = Counter(p.net_name for p in fp_pads)
    board_net_counts = Counter()
    for fp in pcb_data.footprints.values():
        for p in fp.pads:
            if p.net_id:
                board_net_counts[p.net_id] += 1

    # #565 (landed at #562 graduation): net names that own a copper pour.
    # Zone ownership is the honest plane signal in a pours-first chain --
    # every plane net owns a zone by fanout time.
    _zone_net_names = {pcb_data.nets[z.net_id].name
                       for z in (getattr(pcb_data, 'zones', None) or [])
                       if z.net_id in pcb_data.nets}
    # (a net named short in the logs below: its last part, else in full -- two nets never one name)
    from net_queries import short_net_names
    _short_nm = short_net_names(pcb_data)
    _sn = lambda name: _short_nm.get(name, (name or '').split('/')[-1])   # noqa: E731

    def is_plane(p):
        # A high-pin-count net is only treated as a plane (skip its fanout, keep
        # its via as an all-layer obstacle) when the caller ALSO excluded it from
        # the fanout - that exclusion (e.g. --nets '!GND' '!+3V3') is what marks a
        # net as a real plane at fanout time, before any zone exists. A dense power
        # rail the caller still wants fanned (e.g. +1V0/+1V8) must have its
        # inner-core balls escaped, not silently skipped as a phantom plane
        # (issue #218). With no net filter, fall back to the pad-count heuristic.
        #
        # #565 additive OR: an EXCLUDED net that owns a copper pour gets
        # plane semantics regardless of ball count -- the plane-drop side
        # has had this OR since #424; this escape-skip side didn't, so a
        # small (<plane_min_pads) excluded rail WITH a pour was escaped as
        # signals. Flips nothing existing: filter-included nets and
        # no-filter runs keep the pad-count rule (see #565 for why the
        # pad-count leg must NOT be demoted -- mixed-order chains and
        # unfiltered runs depend on it).
        if (net_filter_fn is not None and not net_filter_fn(p.net_name)
                and p.net_name in _zone_net_names):
            return True
        if fp_net_counts[p.net_name] < plane_min_pads:
            return False
        if net_filter_fn is None:
            return True
        return not net_filter_fn(p.net_name)

    def is_nc(p):
        return board_net_counts[p.net_id] < 2

    # Nets already fanned out (a board segment touches one of THIS BGA's pads) are
    # left alone: not re-routed, and their copper is kept as an obstacle (see the
    # segment loop below). This lets the under-pad pass run AFTER diff pairs (or
    # anything else) were fanned first - it fills in only the remaining balls and
    # routes clear of the existing fanout.
    # "Fanned" = a same-net track end lands in one of this array's balls (the
    # ball's copper, not a window round its centre: #1411).
    TOL = 0.05
    bga_pads_by_net = {}
    for p in fp_pads:
        bga_pads_by_net.setdefault(p.net_id, []).append(p)
    fanned_net_ids = set()
    for s in pcb_data.segments:
        if s.net_id in fanned_net_ids:
            continue
        for _bp in bga_pads_by_net.get(s.net_id, ()):
            if (endpoint_on_pad(_bp, s.start_x, s.start_y, TOL)
                    or endpoint_on_pad(_bp, s.end_x, s.end_y, TOL)):
                fanned_net_ids.add(s.net_id)
                break

    plane_pads = [p for p in fp_pads if is_plane(p)]
    # only_pad_keys (issue #129 escape priority): when given, membership is
    # authoritative -- fan exactly these balls, even if their net already has
    # fanout copper (the priority pass fanned the net's primary ball; this
    # pass adds escapes for the remaining balls).
    signal_pads = [p for p in fp_pads
                   if not is_plane(p) and not is_nc(p)
                   and (net_filter_fn is None or net_filter_fn(p.net_name))
                   and ((p.global_x, p.global_y) in only_pad_keys
                        if only_pad_keys is not None
                        else p.net_id not in fanned_net_ids)]

    _ref = getattr(footprint, 'reference', '?')

    def _prog(cur, tot, what):
        if progress_callback:
            progress_callback(cur, tot, f"Under-pad escape {_ref}: {what}")

    # The occupancy grid + keep-out carving below is itself seconds on a
    # dense array; say so before going quiet.
    _prog(0, 0, f"gridding {len(signal_pads)} ball(s)...")

    # Region: BGA bbox plus margin so routes can exit past the boundary.
    # Grid resolution defaults to ~1/32 of the pitch - fine enough to place the
    # single-track channels and F.Cu corridors cleanly (coarser leaves a few
    # sub-clearance corridor clips), scaled to the array so big/fine boards stay
    # fast.
    if grid is None:
        # Run-6 defensive entry guard: a None grid (perimeter package) used
        # to crash on grid.pitch_x below; fail the escape cleanly instead.
        print("  ERROR: underpad escape aborted - no BGA grid (perimeter "
              "package? use qfn_fanout.py)")
        return [], [], [p.net_name for p in signal_pads]
    if res is None:
        # #864: floored at 0.01 mm. pitch/32 is 0.011 at a real 0.35 mm pitch,
        # but a connector mis-detected as a 0.10 mm grid (system76_launch J7)
        # got a 0.003 mm grid, on which a 7 mm mounting-pad keep-out is a
        # 5-million-cell disk -- 264 such disks were 397 of a 433 s rescue.
        res = max(min(grid.pitch_x, grid.pitch_y) / 32.0, 0.01)
    if res <= 0:
        # Backstop for a corrupt grid analysis (issue #283): a zero pitch would
        # divide-by-zero building the occupancy grid. Fail the escape cleanly.
        print(f"  ERROR: underpad escape aborted - grid resolution {res} is not "
              f"positive (pitch {grid.pitch_x:.4f} x {grid.pitch_y:.4f}mm "
              f"mis-detected?)")
        return [], [], [p.net_name for p in signal_pads]
    pad = max(exit_margin + 0.5, 1.0)
    bounds = (grid.min_x - pad, grid.min_y - pad, grid.max_x + pad, grid.max_y + pad)
    occ = _Occ(bounds, res, layers)
    if joint:
        occ.CELL_EPS = _Occ.JOINT_CELL_EPS

    # Pour-preserving escape costs (#563, measured-and-declined, kept for A/B;
    # KICAD_FANOUT_POUR_PRESERVE=<mm-equiv> arms, 0/unset = off). For every zone
    # whose layer is an escape layer, rasterize the PRE-escape fill inside
    # this occupancy window and charge escapes a fragility-style ramp: full
    # cost at fill boundaries/straits, zero deeper than ~1mm into the fill.
    # Under the BGA the flood is all straits, so escapes soft-prefer other
    # layers there and the flood survives for pour-direct; mid-flood
    # crossings outside stay ~free.
    occ.pour_soft = None
    try:
        _pp = float(os.environ.get('KICAD_FANOUT_POUR_PRESERVE', '0') or 0)
    except ValueError:
        _pp = 0.0
    if _pp > 0 and getattr(pcb_data, 'zones', None):
        try:
            from plane_fill_model import get_zone_model
            from plane_fragility import _erode_depth
            import numpy as _np
            _ramp_mm = 1.0
            _depth = max(1, int(round(_ramp_mm / occ.res)))
            _fields = {}
            for _z in pcb_data.zones:
                if _z.layer not in layers:
                    continue
                _li = layers.index(_z.layer)
                _m = get_zone_model(pcb_data, _z)
                if _m is None:
                    continue
                # sample the model over THIS occupancy window
                _mask = _np.zeros((occ.nx, occ.ny), dtype=bool)
                for _a in range(occ.nx):
                    _x = bounds[0] + (_a + 0.5) * occ.res
                    for _b in range(occ.ny):
                        _y = bounds[1] + (_b + 0.5) * occ.res
                        _mask[_a, _b] = (_m.query_component(_x, _y) or 0) > 0
                if not _mask.any():
                    continue
                _dist = _erode_depth(_mask, _depth)
                _fld = _fields.setdefault(_li, _np.zeros((occ.nx, occ.ny)))
                # Straits/boundaries cost full; interior fill is floored at
                # 0.4, not ~0 -- an inner plane is SOLID under the BGA (SMD
                # balls don't carve it), and with a free interior the escapes
                # dice it to sub-min slivers (measured In1 82%->42% from
                # tracks alone). Every fill cell consumed is copper lost.
                _frac = _np.where(_mask,
                                  _np.maximum(
                                      1.0 - (_np.maximum(_dist, 1) - 1) / _depth,
                                      0.4),
                                  0.0)
                _np.maximum(_fld, _pp * _frac, out=_fld)
            if _fields:
                occ.pour_soft = {li: f.ravel().tolist() for li, f in _fields.items()}
                print(f"  Pour-preserve (#563): fragility field on "
                      f"{len(_fields)} escape layer(s) at {_pp}mm-equiv")
        except Exception as _e:
            print(f"  Pour-preserve unavailable ({_e})")

    # The BGA's own layer is the "top" for escape purposes - its SMD pads block
    # only this layer, the via-less edge escape runs on it, and inner routing
    # goes UNDER the pads on the other layers. For a bottom-side BGA this is
    # B.Cu, not F.Cu, so resolve it from the footprint rather than assuming 0.
    top_idx = layers.index(footprint.layer) if footprint.layer in layers else 0
    # the bus's constraints (see the signature): a net's allowed layer indices, the priority set
    _net_lays = {nid: {layers.index(n) for n in names if n in layers} for nid, names in (net_layers or {}).items()}
    # ...and the nets a rule of the board allows no via: they have the balls' own layer alone, so its room first
    from net_keepouts import via_ban_rule
    _no_via = {n: by for n in {p.net_id for p in footprint.pads} for by in (via_ban_rule(pcb_data, n),) if by}
    _prio = set(priority_nets or ()) | set(_no_via)

    def _lays(p, S):
        """the layers of S ball p's net may escape on (all of S for a net with no constraint)"""
        a = _net_lays.get(p.net_id)
        return set(S) if a is None else set(S) & a

    # Via and track width are taken as given (the caller sets them small enough
    # for the pitch). A useful sanity note: the escape needs one clean track to
    # thread between two via-in-pads a pitch apart, i.e. roughly
    # via <= pitch - 2*track - 2*clearance; beyond that balls will start failing.
    pitch = min(grid.pitch_x, grid.pitch_y)
    _copper = len(getattr(pcb_data.board_info, 'copper_layers', None) or []) or 4
    from list_nets import escalation_rungs
    # escalation_rungs: empty under --escalation off, raised to the board's
    # own minimums under board (#857).
    floors = escalation_rungs(_copper)
    _fit = pitch - 2 * track_width - 2 * clearance
    if verbose and via_size > _fit + 1e-9:
        # #1217: the fit is not clamped to anything a fab makes. Below the
        # smallest via the ladder reaches (0.04 mm at 0.4 pitch), naming it
        # as the fix contradicts the tool, which re-derives each via from its
        # pad floored at that ladder.
        _min_via = min((r.get('via_diameter') for r in floors
                        if r.get('via_diameter')), default=None)
        if _min_via is None:            # --escalation off: no ladder to walk
            _min_via = fab_floor_min(_copper).get('via_diameter')
        if _min_via is not None and _fit < _min_via - 1e-9:
            _try = (f"No via fits: the smallest the fab ladder reaches is "
                    f"{_min_via:g}mm. A narrower track or clearance, or a "
                    f"via-less escape, is the lever.")
        else:
            _try = f"Try via <= {_fit:.2f}mm."
        print(f"  Under-pad: WARNING via {via_size:.2f}mm is large for {pitch:.2f}mm "
              f"pitch (track {track_width:.2f}, clearance {clearance:.2f}); "
              f"expect drops. {_try}")

    # An optional safety margin on top of the exact keepout. The no-corner-cutting
    # rule (in astar) already removes the diagonal clipping that used to need it,
    # so it defaults to 0; raise it only to trade routability for extra slack.
    margin = keepout_margin or 0.0

    # #1317: a pad / footprint clearance OVERRIDE above the run clearance is
    # the pair clearance KiCad grades a track or via against that pad
    # (design_rules.override_clearance), and every keep-out below priced the
    # pads at the scalar --clearance: imx6ulz's U1 (footprint clearance 0.12,
    # run 0.1) shipped escape stubs 5-7 um inside its balls' 0.12, which
    # KiCad flags. Raise-only, as qfn_fanout prices it: an override BELOW the
    # run clearance leaves the run clearance in force.
    # (And the opening of its mask, where that reaches further.)
    def _ovr_extra(p):
        lc = pad_asks(p)
        return lc - clearance if lc > clearance else 0.0

    own_extra = max((_ovr_extra(p) for p in footprint.pads), default=0.0)

    # #1529: an obstacle of a net in a wider class is held at that class
    # (KiCad's max(clearance, class A, class B), the obstacle's side): `_cx` is
    # how far its class stands above this run's clearance. The escaping
    # ball's own class is not priced here -- the caller re-escapes a classed
    # ball with `clearance` at its class -- so only the obstacle side is.
    # Static obstacles and the exact registries carry it; this run's own
    # escapes are spaced among themselves at `clearance`, as before.
    _nc_up = {int(n): float(c) for n, c in (net_clearances or {}).items()
              if float(c) > clearance + 1e-9}
    _cx_map = {n: c - clearance for n, c in _nc_up.items()}

    def _cx(nid):
        return _cx_map.get(nid, 0.0)

    def _pad_extra(p):
        """A pad's clearance above the run's: its override (#1317) or its
        net's class (#1529), whichever is wider."""
        return max(_ovr_extra(p), _cx(p.net_id))
    pad_r = max((max(p.size_x, p.size_y) for p in fp_pads), default=0.4) / 2
    via_r = via_size / 2
    pad_keep = pad_r + track_width / 2 + clearance + margin + own_extra
    via_keep = via_r + track_width / 2 + clearance + margin
    trk_keep = track_width + clearance + margin  # other centerlines stay this far

    # Issue #202: size each via-in-pad to fit its OWN pad up front, so the via
    # never bulges past the pad edge AND the keep-out reserved below uses the
    # real (smaller) via -- letting neighbouring escapes route past it. Done
    # per-pad, so on a mixed-pad-size array only the small pads get smaller vias.
    clamp_stats = {'clamped': 0, 'floor': 0, 'escalated': 0}
    _clamp_vias = {'escalated': [], 'floor': []}   # #1579: what the warnings state
    # #618's policy answer: DISCLOSE. Sites this engine declines to put a
    # via-in-pad on because their hole is inside the hole-to-hole floor --
    # 'sites' for the single-ended centre fallback, 'coupled' for a diff pair.
    # Refuse-to-build was measured and rejected: on ulx3s U1, honouring a
    # declared 0.9mm floor costs 15 of 199 escapes, so refusing the RUN would
    # throw away 184 good ones to prevent 62 bad holes.
    h2h_stats = {'sites': 0, 'coupled_pairs': set()}

    # DRILL FLOOR, board-first and raise-only. `_via_site_conflict` below spaced
    # every drill it places at the flat routing_defaults.HOLE_TO_HOLE_CLEARANCE
    # and this module never read the board at all -- grepping it for
    # board_floor / board_constraint / min_hole_to_hole / resolve_hole_clearance
    # returned nothing. So a board declaring min_hole_to_hole 0.3 got its BGA
    # underpad drills spaced at 0.2: the D9/D11 substitute-a-constant class,
    # in the direction that IGNORES a board asking for MORE.
    #
    # RAISE-ONLY IN THE CODE, not only in this comment (the Q4 lesson):
    # board_floor is board-authoritative and will happily return a declared
    # 0.10, so the fab floor is wrapped in explicitly. check_join.py:118-122 is
    # the same shape and was the correct model. qfn_fanout does this too; this
    # is its sibling engine and was the one still ignoring the board.
    # #2106: the one fan-out resolver, shared with manage_vias and qfn_fanout,
    # recorded in bga_fanout.LAST_HOLE_TO_HOLE for the step's writeback.
    from list_nets import resolve_fanout_hole_to_hole
    import bga_fanout as _bf2106
    _h2h, _h2h_decl, _h2h_src = resolve_fanout_hole_to_hole(
        pcb_data, hole_to_hole_clearance, _copper,
        said=_bf2106.LAST_HOLE_TO_HOLE)

    def via_for_pad(p):
        """Clamped (size, drill, keepout_radius) for a via dropped in pad p."""
        cs, cd, status, rung = clamp_via_to_pad(via_size, via_drill, p, floors)
        if status == 'clamped':
            clamp_stats['clamped'] += 1
        elif status == 'floor':
            clamp_stats['floor'] += 1
            _clamp_vias['floor'].append((cs, cd))
        if rung > 0:
            clamp_stats['escalated'] += 1
            _clamp_vias['escalated'].append((cs, cd))
        return cs, cd, cs / 2 + track_width / 2 + clearance + margin

    def vkeep_for_pad(p):
        """Keep-out radius for the (clamped, #202) via that will land in pad p.
        Pure -- no clamp_stats side effect -- so the bulk reservation loops can
        reserve each pad's REAL (clamped) via keepout instead of the nominal
        via_keep, which over-reserves on small/mixed-pitch pads and pre-blocks
        corridors the smaller via leaves open (issue #378). Never larger than
        via_keep (the clamp only shrinks), so it can only free space, never
        under-reserve: any via that lands in a pad too small for the nominal via
        is itself bounded by that pad's clamped size."""
        cs = clamp_via_to_pad(via_size, via_drill, p, floors)[0]
        return cs / 2 + track_width / 2 + clearance + margin

    # Exact foreign-copper registry (issue #393) -------------------------------
    # The occupancy grid cannot say WHOSE stamp blocked a cell, and two of its
    # relaxations leak real conflicts between siblings of the SAME run:
    #   * astar may drop a ball's via OFF-CENTRE anywhere in its own home disk,
    #     gated only by the via's single centre cell on the destination layer --
    #     the ring/drill extent vs foreign copper is never tested;
    #   * the home exemption ignores blocked cells across the whole home disk,
    #     and adjacent balls' home disks overlap (home radius > half pitch), so
    #     copper committed in that lens by an earlier ball is invisible to a
    #     later ball's route (orangecrab U3: EXT_PLL+/- off-centre vias vs the
    #     IO_MOSI/IO_1 escapes -- a shipped short).
    # Both are answered with exact, net-aware geometry: off-centre via sites
    # are validated by _via_site_conflict, and home cells carrying a foreign
    # stamp lose their exemption via _carve_foreign. The lists below mirror
    # exactly what gets stamped into occ (plus per-item radii and net ids).
    home_r = max(pad_keep, via_keep)
    _EMPTY = frozenset()
    layer_idx = {name: i for i, name in enumerate(layers)}
    exact_vias: List[Tuple] = []      # (x, y, ring_r, drill_r, net_id) - real vias
    exact_segs: List[Tuple] = []      # (x1, y1, x2, y2, half_w, net_id, layer) - real tracks
    reserved_sites: List[Tuple] = []  # (x, y, ring_r, drill_r, net_id) - pending via-in-pads
    carve_disks: List[Tuple] = []     # (x, y, keep_r, layer_idx_or_None, net_id) - stamps
    # (x, y, reach, drill_r, net_id, has_copper, pad, extra): `extra` is the
    # pad's clearance above the run's -- its override (#1317) or its class
    # (#1529) -- and every copper test below measures the PAD (#1568,
    # check_drc's point_to_pad_distance / segment_pad_gap) at clearance +
    # extra. `reach` (its extent + extra) only windows the candidates: a disc
    # of radius max(size)/2 under-covers a rectangular pad's corners.
    # An NPTH entry (has_copper False) carries no copper: a via's copper and
    # a stub are held off its HOLE, at check_drc's requirements and the
    # board's declared copper-to-hole floor, read as the route steps read it.
    from obstacle_map import resolve_hole_clearance
    from check_drc import (npth_via_clearance, npth_track_clearance,
                           check_via_hole_overlap)
    from kicad_parser import hole_ring_on, pad_drill_capsule
    _hole_clr = resolve_hole_clearance(pcb_data, None)

    def _npth_seg_hit(pad, x1, y1, x2, y2, hw):
        (h1x, h1y), (h2x, h2y), hr = pad_drill_capsule(pad)
        d = (_pt_seg_dist(h1x, h1y, x1, y1, x2, y2) if (h1x, h1y) == (h2x, h2y)
             else segment_to_segment_distance(x1, y1, x2, y2, h1x, h1y, h2x, h2y))
        return d < hr + hw + npth_track_clearance(hole_ring_on(pad), clearance, _hole_clr) - 1e-6

    exact_pads = [(p2.global_x, p2.global_y,
                   _pad_reach(p2) + _pad_extra(p2),
                   (p2.drill or 0.0) / 2.0, p2.net_id,
                   p2.pad_type != 'np_thru_hole', p2, _pad_extra(p2))
                  for p2 in footprint.pads]

    # Static obstacles ---------------------------------------------------------
    # EVERY footprint pad blocks copper - including unconnected (net 0) balls,
    # which still occupy F.Cu. SMD blocks only F.Cu; through-hole blocks all
    # layers. (Use footprint.pads, not the netted subset, or NC balls get clipped.)
    for p in footprint.pads:
        # #1529: a ball of a wider class is kept at that class.
        _pk = pad_keep + max(0.0, _cx(p.net_id) - own_extra)
        if p.drill and p.drill > 0:
            occ.block_all(p.global_x, p.global_y, _pk)
            carve_disks.append((p.global_x, p.global_y, _pk, None, p.net_id))
        else:
            occ.block_layer(top_idx, p.global_x, p.global_y, _pk)
            carve_disks.append((p.global_x, p.global_y, _pk, top_idx, p.net_id))
    # Plane balls tap their plane through a via -> block all layers. Reserve each
    # ball's own clamped-via keepout (#378), not the nominal via_keep.
    # A caller that plans the plane balls' ways down itself marks the board
    # `_fanout_plane_ways` (awx's bus realize: its ends keep each plane ball a
    # gap via or a strap) and reserves none of them: at a 0.5 mm pitch with a
    # 0.25 mm via a via in every plane ball's pad closes every gap beside one,
    # on every layer.
    for p in ([] if getattr(pcb_data, '_fanout_plane_ways', False) else plane_pads):
        _vk = vkeep_for_pad(p) + _cx(p.net_id)                 # #1529
        occ.block_all(p.global_x, p.global_y, _vk)
        cs, cd = clamp_via_to_pad(via_size, via_drill, p, floors)[:2]
        reserved_sites.append((p.global_x, p.global_y, cs / 2.0, cd / 2.0, p.net_id))
        carve_disks.append((p.global_x, p.global_y, _vk, None, p.net_id))
    # Existing vias / copper on the board within the region.
    for v in pcb_data.vias:
        if bounds[0] <= v.x <= bounds[2] and bounds[1] <= v.y <= bounds[3]:
            vkeep_v = v.size / 2 + track_width / 2 + clearance + _cx(v.net_id)
            occ.block_all(v.x, v.y, vkeep_v)
            exact_vias.append((v.x, v.y, v.size / 2.0,
                               (getattr(v, 'drill', 0) or 0.0) / 2.0, v.net_id))
            carve_disks.append((v.x, v.y, vkeep_v, None, v.net_id))
    layer_set = set(layers)
    route_net_ids = {p.net_id for p in signal_pads}
    _of_the_call = []       # the copper already there of the nets this call escapes
    for s in pcb_data.segments:
        routed = s.layer in layer_set
        if not routed and not (s.layer or '').endswith('.Cu'):
            continue
        if not segment_reaches_window(
                s, bounds, (s.width or 0.0) / 2.0 + max(track_width / 2.0, via_r)
                + clearance + _cx(s.net_id) + margin):
            continue
        if s.net_id in route_net_ids and only_pad_keys is None:
            # A net this call escapes (a fanned net is NOT in this set: its
            # copper is an obstacle to all): its own escape may meet what it
            # has here, every other net's may not -- net-aware, below. In an
            # escape-priority extras pass (#129, only_pad_keys set) the set
            # nets' existing copper is their PASS-1 primary escape -- real
            # committed copper every extra (own net included) must route clear
            # of.
            _of_the_call.append(s)
            continue
        if not routed:
            # A track on a copper layer this fanout does not route (an inner
            # layer when it escapes on F.Cu and B.Cu): no escape runs there, but
            # every via's barrel spans the stack and meets it, so it joins the
            # via-site checks (_via_site_conflict) with no routing layer --
            # as the channel engine's via_in_pad_conflict (#370 B4) and the
            # base obstacle map's out-of-config copper already count it. Left
            # out, an under-pad via on a 4-layer board fanned on F/B landed on
            # an In2.Cu VCC_3V3 track (zynq_ad9364, the bus step's source fan).
            exact_segs.append((s.start_x, s.start_y, s.end_x, s.end_y,
                               (s.width or 0.0) / 2.0, s.net_id, None))
            continue
        li = layers.index(s.layer)
        occ.block_segment(li, (s.start_x, s.start_y), (s.end_x, s.end_y),
                          s.width / 2 + track_width / 2 + clearance + _cx(s.net_id))
        exact_segs.append((s.start_x, s.start_y, s.end_x, s.end_y,
                           (s.width or 0.0) / 2.0, s.net_id, li))

    # What no ball's escape may run through, whatever its net (#1677, #1682):
    # the board's edges, and every filled copper graphic foreign to it. Tracks
    # read these from the grid and vias from _via_site_conflict, by the same
    # gates the map and the checker answer from.
    from check_drc import (BoardEdgeGate, FilledCopperGate,
                           laid_copper_edge_clearance)
    edge_gate = BoardEdgeGate(pcb_data, laid_copper_edge_clearance(pcb_data, clearance))
    if edge_gate:
        _ek = edge_gate.clearance + track_width / 2 + margin
        if edge_gate.outer:
            occ.block_off_board(edge_gate.outer)
        for _ring in edge_gate.cutouts:
            occ.block_all_spans(occ.ring_keep_spans(_ring, _ek), edge=True)
        for _ring in edge_gate.rings:
            if _ring in edge_gate.cutouts:
                continue
            for _i in range(len(_ring)):
                occ.block_all_spans(occ._capsule_spans(
                    _ring[_i], _ring[(_i + 1) % len(_ring)], _ek), edge=True)
    # What the nets of this call have here already, a track or art (#1682):
    # held off every net but its own, by the grid on the layers routed and by
    # the via-site checks on every layer. Left out as "our own future nets", a
    # track of one ball's net was crossed by the other balls' escapes, and
    # their vias stood in it.
    for _s in _of_the_call:
        _li = layer_idx.get(_s.layer)
        exact_segs.append((_s.start_x, _s.start_y, _s.end_x, _s.end_y,
                           (_s.width or 0.0) / 2.0, _s.net_id, _li))
        if _li is not None:
            occ.stamp_owned(_li, occ._capsule_spans(
                (_s.start_x, _s.start_y), (_s.end_x, _s.end_y),
                _s.width / 2 + track_width / 2 + clearance + _cx(_s.net_id)),
                frozenset({_s.net_id}))
    filled_gate = FilledCopperGate(pcb_data)
    from check_drc import HoleRuleGate
    from bga_fanout.geometry import moved_later
    hole_gate = HoleRuleGate(pcb_data, later=moved_later(pcb_data))         # #1853

    def _filled_cl(sh):
        return clearance + _cx(sh.net_id)

    # A shape the array's own part draws keeps the grid's home lift: its balls
    # stand on it. Any other is stamped apart, for tracks. The outline's reach
    # comes with it.
    for _sh in filled_gate.shapes:
        _li = layer_idx.get(_sh.layer)
        if _li is None:
            continue
        _keep = (max(m.width for m in _sh.members) / 2.0 + track_width / 2
                 + _filled_cl(_sh) + margin)
        if _sh.circle is not None:
            _spans = occ._disk_spans(_sh.circle[0], _sh.circle[1], _sh.circle[2] + _keep)
        else:
            _spans = occ.ring_keep_spans(_sh.ring, _keep)
        if _sh.owner_ref == footprint.reference:
            _g = occ.grid[_li]
            for _a, _b0, _b1 in _spans:
                _g[_a * occ.ny + _b0:_a * occ.ny + _b1 + 1] = occ._ones[:_b1 - _b0 + 1]
        else:
            occ.stamp_owned(_li, _spans, filled_gate.track_nets(_sh))

    # IMMOVABLE foreign components' pads in the region (locked parts,
    # connectors, test points -- anything place_fanout_clearance will not
    # relocate; #253/#254). Movable caps are ignored on purpose: the next
    # pipeline step moves them away from the fanout vias. On lpddr4_testbed a
    # locked back-side cap (C7) sat under a ball and the via-in-pad's B.Cu
    # ring landed 0.1mm INTO its pad; cap-opt correctly refused to move it.
    from bga_fanout.geometry import immovable_foreign_pads, via_clears_pad_rects, via_clears_these
    # Pads slightly OUTSIDE the escape region still matter: a via placed just
    # inside the boundary can reach copper up to pad-half + via + clearance
    # beyond it (orangecrab TP20 sat past the region edge and was missed).
    _pad_margin = 1.0
    locked_smd_pads = []   # copper SMD pads a THROUGH via must also clear
    for p in immovable_foreign_pads(pcb_data, footprint.reference):
        # Custom-shape pads (meander antenna, comb) stamp their REAL polygon
        # copper, not the bbox disk that phantom-blocks vias far from any copper
        # (#232 class); cx/cy/p_half is the polygon bounding circle for the
        # coarse carve stamps (a plain disk is fine there -- it only un-exempts a
        # neighbouring ball's home cells, and never under-covers).
        cpolys = _custom_polys(p)
        cx, cy, p_half = _pad_extent(p)
        # Window by the pad's COPPER EXTENT, not its centre (#451 root cause):
        # zynq7020_som's U11 GND thermal paddle (3.4x4.3) centres 1.3mm outside
        # the escape region, so the centre-only test dropped it -- and the K5
        # escape stub was drawn 0.15mm INTO the paddle copper the region never
        # modeled. A big pad reaches p_half beyond its centre.
        _reach = _pad_margin + p_half
        if not (bounds[0] - _reach <= p.global_x <= bounds[2] + _reach and
                bounds[1] - _reach <= p.global_y <= bounds[3] + _reach):
            continue
        p_extra = _pad_extra(p)                     # #1317, #1529
        p_keep = p_half + track_width / 2 + clearance + margin + p_extra
        if p.drill and p.drill > 0 and p.pad_type == 'np_thru_hole':
            # An NPTH wall holds a track at check_drc's copper-to-hole
            # requirement (the NPTH fab floor, the board's declared floor,
            # the pad's override), not at the copper clearance.
            p_keep = max(p_keep, p.drill / 2.0 + track_width / 2 + margin
                         + npth_track_clearance(hole_ring_on(p), clearance, _hole_clr))
        if p.drill and p.drill > 0:
            occ.block_all(p.global_x, p.global_y, p_keep)
            carve_disks.append((p.global_x, p.global_y, p_keep, None, p.net_id))
            # TH/NPTH copper + drill for the exact via-site check (#393); the
            # locked-SMD copper stays with via_site_ok's exact rect test.
            exact_pads.append((p.global_x, p.global_y,
                               max(p_half, _pad_reach(p)) + p_extra,
                               p.drill / 2.0, p.net_id,
                               p.pad_type != 'np_thru_hole', p, p_extra))
            continue
        # Non-custom pads stamp their REAL RECT outline (rect_rotation-aware),
        # not a disk of radius max(size)/2: that disk under-covers a rect's
        # CORNERS by up to hypot(hx,hy)-max(hx,hy) -- 0.59mm on zynq7020_som's
        # 3.4x4.3 U11 GND thermal paddle, whose corner region the K5 escape
        # stub was then drawn straight into (#451 root cause). The rect poly
        # is exact for rect/roundrect and a conservative superset for
        # circle/oval. Stamp radius shrinks to the track/clearance term since
        # the copper extent is now in the polygon itself.
        _rect_keep = track_width / 2 + clearance + margin + p_extra
        _rect_poly = None
        if not cpolys:
            hx, hy = p.size_x / 2.0, p.size_y / 2.0
            _corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
            rr = getattr(p, 'rect_rotation', 0.0) or 0.0
            if rr:
                _rad = math.radians(rr)
                _c, _s = math.cos(_rad), math.sin(_rad)
                _corners = [(lx * _c - ly * _s, lx * _s + ly * _c)
                            for lx, ly in _corners]
            _rect_poly = [[(p.global_x + lx, p.global_y + ly)
                           for lx, ly in _corners]]
        pad_layer_names = p.layers or []
        if '*.Cu' in pad_layer_names:
            occ.block_poly(cpolys or _rect_poly, p_keep if cpolys else _rect_keep, None)
            carve_disks.append((cx, cy, p_keep, None, p.net_id))
        else:
            for lname in pad_layer_names:
                if lname in layer_set:
                    li = layers.index(lname)
                    occ.block_poly(cpolys or _rect_poly,
                                   p_keep if cpolys else _rect_keep, li)
                    carve_disks.append((cx, cy, p_keep, li, p.net_id))
        locked_smd_pads.append(p)

    # A through via spans EVERY copper layer, so its ring must clear each
    # immovable SMD pad by `clearance` even when the pad's layer is not one
    # of the two runs the layer-blocking test sees: via_site_ok(x, y, v_half).
    via_site_ok = via_clears_these(locked_smd_pads, clearance, _nc_up)

    # MOVABLE passives' pads (unlocked 2-pad C/R/FB) become SOFT keep-outs
    # (#278). place_fanout_clearance moves these parts off fanout copper
    # afterwards, so they must not hard-block escapes -- but a wide cap between
    # two escape legs cannot be moved anywhere (ulx3s C19: 1.4mm pad vs a
    # 1.6mm comb gap), so routes should graze them only when boxed in.
    from bga_fanout.geometry import movable_passive
    soft_pads = []   # the movable passives' copper pads, for a via's exact test
    for fp in pcb_data.footprints.values():
        if fp.reference == footprint.reference:
            continue
        copper_pads = [p for p in fp.pads
                       if any(str(l).endswith('.Cu') for l in p.layers)]
        if not copper_pads:
            continue
        if not movable_passive(fp, pcb_data, copper_pads):
            continue  # immovable: already a HARD obstacle above
        for p in copper_pads:
            if not (bounds[0] - _pad_margin <= p.global_x <= bounds[2] + _pad_margin
                    and bounds[1] - _pad_margin <= p.global_y <= bounds[3] + _pad_margin):
                continue
            soft_pads.append(p)
            p_keep = (max(p.size_x, p.size_y) / 2.0 + track_width / 2 + clearance
                      + _cx(p.net_id))
            if p.drill and p.drill > 0:
                for li in range(len(layers)):
                    occ.mark_soft_layer(li, p.global_x, p.global_y, p_keep,
                                        p.net_id)
            else:
                for lname in (p.layers or []):
                    if lname in layer_set:
                        occ.mark_soft_layer(layers.index(lname),
                                            p.global_x, p.global_y, p_keep,
                                            p.net_id)

    # Issue #393 helpers -------------------------------------------------------
    def _carve_foreign(anchors, home, net_ids, stubs=()):
        """Home cells whose occupancy stamp came from FOREIGN copper.

        The home exemption exists so a route can break out of its OWN pad/via
        keep-out ring; it must not also hide a neighbour's committed via/track
        or pad stamp that reaches into the home disk (adjacent balls' home
        disks overlap). Returns (all_layers_cells, {layer_idx: cells}); cells
        listed stay blocked despite being in `home`. Same-net stamps are NOT
        carved (crossing own-net copper is not a DRC conflict), so an escape-
        priority extras pass can still exit over its net's pass-1 copper.

        `stubs` (#1566): the dog-bone stub polylines `home` runs along
        (_home_stubs). A stub's cells are home on EVERY layer, and a
        lane-walked stub runs gaps away from its ball and its site, so the
        foreign copper reaching into home is looked for along the stub's
        segments, not only near the anchor points: a track crossing the
        middle of a long stub, on an inner layer the stub does not use, was
        exempt there and the next escape was laid straight across it.
        """
        c_all: set = set()
        c_lay: dict = {}
        if not home:
            return c_all, c_lay
        stub_segs = [(a, b) for st in stubs for a, b in zip(st, st[1:])]
        if stub_segs:                    # their bounding box: a cheap reject
            _sx = [c[0] for sg in stub_segs for c in sg]
            _sy = [c[1] for sg in stub_segs for c in sg]
            sbox = (min(_sx), min(_sy), max(_sx), max(_sy))

        def off_stubs(x0, y0, x1_, y1_, reach):
            """Is the box (x0, y0)-(x1_, y1_) farther than `reach` from
            every stub segment's box (or are there no stubs)?"""
            return (not stub_segs or x1_ < sbox[0] - reach or x0 > sbox[2] + reach
                    or y1_ < sbox[1] - reach or y0 > sbox[3] + reach)
        # Every foreign disk below is kept as its column runs, per layer (None:
        # all layers), and the union is cut to `home` once at the end
        # (cells_in_runs): the disks overlap each other heavily -- adjacent
        # balls, a track's sample disks -- and neither one disk nor their
        # union is ever built cell by cell. The memo is still asked in the
        # same order, so the same ask decides each micron key.
        runs: dict = {}

        def near_pt(x, y, reach):
            return (any((x - ax) ** 2 + (y - ay) ** 2 < reach * reach
                        for ax, ay in anchors)
                    or (not off_stubs(x, y, x, y, reach)
                        and any(_pt_seg_dist(x, y, a[0], a[1], b[0], b[1]) < reach
                                for a, b in stub_segs)))

        def add(x, y, r, li):
            col_runs = runs.setdefault(li, {})
            for a, b0, b1 in occ.disk_runs(x, y, r):
                col_runs.setdefault(a, []).append((b0, b1))

        for (x, y, keep, li, nid) in carve_disks:
            if nid in net_ids or not near_pt(x, y, home_r + keep):
                continue
            add(x, y, keep, li)
        for v in vias_to_add:
            keep = v['size'] / 2.0 + track_width / 2 + clearance + margin
            if v['net_id'] in net_ids or not near_pt(v['x'], v['y'], home_r + keep):
                continue
            add(v['x'], v['y'], keep, None)

        def add_seg(x1, y1, x2, y2, keep, li):
            # #864: the capsule around a foreign track, as disks sampled every
            # keep/2 along it (was: every grid cell -- on the 0.025 rescue grid
            # a 20 mm track was 800 full disks). A disk of radius
            # sqrt(keep^2 + (step/2)^2) at that spacing covers the capsule of
            # radius keep with no gap (the far point midway between samples is
            # exactly that far), so the carve only ever over-blocks, by at most
            # 3% of keep. Each disk is memoised and joins the layer's runs.
            dx, dy = x2 - x1, y2 - y1
            slen = math.hypot(dx, dy)
            step = max(res, keep / 2.0)
            n = max(1, int(slen / step) + 1)
            r_eff = math.sqrt(keep * keep + (slen / n / 2.0) ** 2)
            reach = (home_r + keep + step) / max(slen, 1e-9)
            idxs = set()
            for ax, ay in anchors:
                t = (((ax - x1) * dx + (ay - y1) * dy) / (slen * slen)
                     if slen > 0 else 0.0)
                k0 = max(0, int((t - reach) * n))
                k1 = min(n, int((t + reach) * n) + 1)
                idxs.update(range(k0, k1 + 1))
            # #1566: the samples near a stub segment. Every point of the
            # segment projects between its two ends' projections, so the
            # span between them, widened by `reach`, holds every sample
            # within reach of it (the anchor rule above, for a segment). Asked
            # after the anchors' samples, which keep their order (the memo).
            more = set()
            for (sax, say), (sbx, sby) in stub_segs:
                if segment_to_segment_distance(x1, y1, x2, y2, sax, say, sbx, sby) \
                        >= home_r + keep + step:
                    continue
                ta, tb = ((((sax - x1) * dx + (say - y1) * dy) / (slen * slen),
                           ((sbx - x1) * dx + (sby - y1) * dy) / (slen * slen))
                          if slen > 0 else (0.0, 0.0))
                k0 = max(0, int((min(ta, tb) - reach) * n))
                k1 = min(n, int((max(ta, tb) + reach) * n) + 1)
                more.update(range(k0, k1 + 1))
            for i in idxs:
                t = i / n
                add(x1 + dx * t, y1 + dy * t, r_eff, li)
            for i in sorted(more - idxs):
                t = i / n
                add(x1 + dx * t, y1 + dy * t, r_eff, li)

        def seg_near(x1, y1, x2, y2, reach):
            dx, dy = x2 - x1, y2 - y1
            L2 = dx * dx + dy * dy
            for ax, ay in anchors:
                if L2 > 0:
                    t = max(0.0, min(1.0, ((ax - x1) * dx + (ay - y1) * dy) / L2))
                    d2 = (ax - (x1 + t * dx)) ** 2 + (ay - (y1 + t * dy)) ** 2
                else:
                    d2 = (ax - x1) ** 2 + (ay - y1) ** 2
                if d2 < reach * reach:
                    return True
            if off_stubs(min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2), reach):
                return False
            return any(segment_to_segment_distance(x1, y1, x2, y2, a[0], a[1], b[0], b[1])
                       < reach for a, b in stub_segs)

        for (x1, y1, x2, y2, half_w, nid, li) in exact_segs:
            keep = half_w + track_width / 2 + clearance + _cx(nid)
            if li is None or nid in net_ids or not seg_near(x1, y1, x2, y2, home_r + keep):
                # (li None: a track on a layer this fanout does not route --
                # a via check's only, no routing layer's cells to carve)
                continue
            add_seg(x1, y1, x2, y2, keep, li)
        for tr in tracks:
            if tr['net_id'] in net_ids:
                continue
            (x1, y1), (x2, y2) = tr['start'], tr['end']
            if not seg_near(x1, y1, x2, y2, home_r + trk_keep):
                continue
            add_seg(x1, y1, x2, y2, trk_keep, layer_idx[tr['layer']])
        if runs:
            home_cols = occ.cell_columns(home)
            for li, col_runs in runs.items():
                cells = occ.cells_in_runs(col_runs, home_cols)
                if not cells:
                    continue
                if li is None:
                    c_all.update(cells)
                else:
                    c_lay[li] = set(cells)
        return c_all, c_lay

    def _eff_exempt(home, carve, li):
        """The home exemption set effective on layer li (home minus carve)."""
        if carve is None:
            return home
        c_all, c_lay = carve
        if not c_all and not c_lay:
            return home
        return home - c_all - c_lay.get(li, _EMPTY)

    def _via_ctx(net_id, cx, cy, extra=0.0):
        """Gather the geometry near (cx, cy) that an off-centre via must clear
        (one scan per ball; the per-cell check then touches only these).

        `extra` widens the window past the base reach -- the lane-walk site
        chooser (#652) probes sites up to elbow + lane_max*pitch from the
        ball, which lands EXACTLY at the old window edge at 0.8mm pitch
        (0.4 + 3*0.8 = 2.8 vs W ~2.79): a committed via sitting on such a
        site was invisible and mez_rx stacked a V1P2 plane-drop via dead on
        R4's dog-bone via. Coarser pitches leave even k=2 sites unchecked."""
        W = home_r + via_size + 2.0 + extra

        def close(x, y):
            return abs(x - cx) <= W and abs(y - cy) <= W

        vias = [t for t in exact_vias if close(t[0], t[1])]
        vias += [(v['x'], v['y'], v['size'] / 2.0, (v['drill'] or 0.0) / 2.0,
                  v['net_id']) for v in vias_to_add if close(v['x'], v['y'])]
        # SAME-net reserved sites are included: drill hole-to-hole is net-
        # independent (#282), and two same-net dog-bone balls must not pick
        # the same gap site. The ring-clearance test stays foreign-only.
        resv = [t for t in reserved_sites if close(t[0], t[1])]
        pads = [t for t in exact_pads if close(t[0], t[1])]
        segs = [t[:7] for t in exact_segs
                if t[5] != net_id
                and min(t[0], t[2]) - W <= cx <= max(t[0], t[2]) + W
                and min(t[1], t[3]) - W <= cy <= max(t[1], t[3]) + W]
        for tr in tracks:
            if tr['net_id'] == net_id:
                continue
            (x1, y1), (x2, y2) = tr['start'], tr['end']
            if (min(x1, x2) - W <= cx <= max(x1, x2) + W
                    and min(y1, y2) - W <= cy <= max(y1, y2) + W):
                segs.append((x1, y1, x2, y2, tr['width'] / 2.0, tr['net_id'],
                             layers.index(tr['layer']) if tr['layer'] in layers else None))
        return {'vias': vias, 'resv': resv, 'pads': pads, 'segs': segs}

    def _via_site_conflict(x, y, net_id, ctx, vr=None, vdr=None,
                           skip_resv=False):
        """Reason a full-size OFF-CENTRE via cannot sit at (x, y), or None.

        Mirrors the channel engine's via_in_pad_conflict (#370 B4) but also
        against THIS run's committed tracks/vias and the reserved (pending)
        via-in-pad sites: an off-centre via escapes the mutual centre-
        reservation contract, so its ring and drill must prove themselves
        against exact geometry (#393). Drill hole-to-hole is net-INDEPENDENT
        (same-net drill overlap is still a fab violation, #282); copper checks
        skip same-net items. `vr`/`vdr` override the nominal via ring/drill
        radii (the plane-drop centre fallback checks its pad-CLAMPED size --
        the nominal size would falsely reject small pads, #202).
        """
        if vr is None:
            vr = via_size / 2.0
        if vdr is None:
            vdr = (via_drill or 0.0) / 2.0
        if net_id in _no_via:
            return "a rule that allows the net no via"
        if edge_gate.via_refused(x, y, 2 * vr):
            return "via vs the board edge"
        if filled_gate.via_hit(x, y, 2 * vr, net_id, _filled_cl) is not None:
            return "via in a foreign filled graphic"
        for (ox, oy, orr, odr, onid) in ctx['vias']:
            d = math.hypot(ox - x, oy - y)
            if d < vdr + odr + _h2h - 1e-6:
                return "drill hole-to-hole vs a via"
            if onid != net_id and d < vr + orr + clearance + _cx(onid) - 1e-6:
                return "via ring vs a foreign via"
        for (ox, oy, orr, odr, onid) in ([] if skip_resv else ctx['resv']):
            d = math.hypot(ox - x, oy - y)
            if d < vdr + odr + _h2h - 1e-6:
                return "drill hole-to-hole vs a reserved via site"
            if onid != net_id and d < vr + orr + clearance + _cx(onid) - 1e-6:
                return "via ring vs a reserved via site"
        for (px, py, half, pdr, pnid, has_cu, pad, extra) in ctx['pads']:
            d = math.hypot(px - x, py - y)
            if pdr and d < vdr + pdr + _h2h - 1e-6:
                return "drill hole-to-hole vs a pad drill"
            if has_cu and pnid != net_id and d < vr + half + clearance \
                    and _pt_pad_d(x, y, pad) < vr + clearance + extra - 1e-6:
                return "via ring vs a foreign pad"
            if not has_cu and pdr and pnid != net_id and check_via_hole_overlap(
                    x, y, 2 * vr, pad_drill_capsule(pad), npth_via_clearance(
                        hole_ring_on(pad), clearance, _hole_clr), 0.0)[0]:
                return "via ring vs an NPTH hole"
        for (x1, y1, x2, y2, half_w, snid, _li) in ctx['segs']:
            dx, dy = x2 - x1, y2 - y1
            L2 = dx * dx + dy * dy
            if L2 > 0:
                t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / L2))
                d = math.hypot(x - (x1 + t * dx), y - (y1 + t * dy))
            else:
                d = math.hypot(x - x1, y - y1)
            if d < vr + half_w + clearance + _cx(snid) - 1e-6:
                return "via ring vs a foreign track"
        # (the dearest test, and last: most sites it refuses are refused above)
        if hole_gate and hole_gate.via_why(x, y, 2 * vr, 2 * vdr, net_id):
            return "via vs a hole_clearance rule"
        return None

    # Geometry helpers ---------------------------------------------------------
    bx0, by0 = occ.cell(grid.min_x, grid.min_y)
    bx1, by1 = occ.cell(grid.max_x, grid.max_y)

    def heur(ix, iy):
        return max(0, min(ix - bx0, bx1 - ix, iy - by0, by1 - iy))

    # A caller's planned side (escape_dir_hints): the search is then
    # aimed at THAT boundary and may leave the array on it only. The
    # nearest-boundary heuristic is the right guess for a ball on its
    # own and the wrong one for a ball joining a bundle that leaves on
    # a particular side, since the search races to the near edge and
    # the plan is lost with no error anywhere.
    _SIDE_H = {
        'left': lambda ix, iy: max(0, ix - bx0),
        'right': lambda ix, iy: max(0, bx1 - ix),
        'up': lambda ix, iy: max(0, iy - by0),
        'down': lambda ix, iy: max(0, by1 - iy),
    }

    def _left_on(side, cx, cy):
        """Did the path leave the array on `side`?"""
        if side == 'left':
            return cx < bx0
        if side == 'right':
            return cx > bx1
        if side == 'up':
            return cy < by0
        return cy > by1

    def _hint_of(p):
        return (escape_dir_hints or {}).get((round(p.global_x, 3),
                                             round(p.global_y, 3)))

    def _side_of(p):
        """The planned FACE: a bare hint string, or the 'face' of a full
        planned move (see _move_of)."""
        h = _hint_of(p)
        return h.get('face') if isinstance(h, dict) else h

    def _move_of(p):
        """A FULL planned move, or None. A dict hint carries what the plan
        chose for this ball beyond the face: 'exit' (the board point on the
        boundary line where the tooth should end -- only its coordinate ALONG
        the face is used), 'layer' (the layer the run leaves on), 'kind'
        ('surface' | 'via_in_pad' | 'dogbone') and 'site' (the dog-bone via
        point). The plan-follow phase lays these balls to the most of that
        it can achieve overall, not one ball at a time. The joint escape's
        plan has two kinds more: 'drop' (a plane ball's via, part 0) and
        'strap' (a run to the adjacent ball 'to' of the same net, part 3)."""
        h = _hint_of(p)
        return h if isinstance(h, dict) else None
    _hint_missed = []

    def depth(p):
        # Rounded to a nanometre: balls on one ring are EQUALLY deep in
        # exact arithmetic, and the last bit of a coordinate difference
        # otherwise decides their order -- the same array shifted 1 mm
        # in x routed its rings in another order, one ball's escape then
        # failed and the rip-swap rescue re-assigned five nets (502
        # against 447 tracks, #622 pose gate 2026-09-08). Equal depths
        # now stay equal and the stable sort keeps the footprint's own
        # pad order, which moves and turns with the part.
        return round(min(p.global_x - grid.min_x, grid.max_x - p.global_x,
                         p.global_y - grid.min_y, grid.max_y - p.global_y), 6)

    def astar(sx, sy, home, route_layers, allow_via, via_ok=None, net_id=0,
              carve=None, start_layer=None, cost_out=None, side=None,
              goal=None, reach_out=None):
        """Route from the pad to any boundary cell -- or, with `goal`, to
        THAT boundary cell only (a planned exit gap): the search may then
        leave the window nowhere else.

        `route_layers` = the set of layer indices the track may run on. The pad
        sits on the BGA's own layer (top_idx); if that layer is not in
        route_layers the route must drop a via in its own pad (the ONLY via
        allowed - mid-field vias don't fit in a dense array) and run on another
        layer. Straight moves are cheapest so escapes stay radial.

        `carve` = optional (all_layers_cells, {layer: cells}) from
        _carve_foreign: home cells that carry a FOREIGN stamp and therefore
        keep blocking despite the home exemption (#393).

        `reach_out` (with `goal`): a set the search fills with every
        outside-window cell a legal step could have reached. Meaningful only
        when the search FAILS -- it then ran to exhaustion, so a goal at any
        cell not in the set would fail the same way, and a caller walking
        candidate goals (the plan-follow gap ladder) can skip them instead
        of exhausting the region once per goal. The recorded cells pass the
        same window, side and corner-cutting tests the goal cell passes, so
        membership is exactly "this search would have found a path to it".
        """
        cv_all, cv_lay = carve if carve is not None else (_EMPTY, None)

        def exempt(L, c):
            if c not in home or c in cv_all:
                return False
            if cv_lay:
                s = cv_lay.get(L)
                if s and c in s:
                    return False
            return True

        _h = _SIDE_H[side] if side else heur
        if goal is not None:
            _gx, _gy = goal

            def _h(ix, iy):
                ddx, ddy = abs(ix - _gx), abs(iy - _gy)
                return 1.6 * min(ddx, ddy) + abs(ddx - ddy)
        # #561 hot-loop: byte-equivalent mechanical speedup -- localize the
        # per-iteration lookups and index the occupancy bytearrays directly
        # (identical arithmetic, identical heap tuples, identical step order,
        # so the search expands and ties exactly as before).
        _heappop = heapq.heappop
        _heappush = heapq.heappush
        _ony = occ.ny
        _onx = occ.nx
        # A STATE IS ONE NUMBER, (ix * ny + iy) * layers + layer: two of one
        # cost come off the heap by column, row and layer as the tuples did.
        # A state that comes off the heap again at the cost it was spread from
        # is passed over: every step from it is there already.
        _nl = occ.nl
        _stepk = [(dx, dy, (dx * _ony + dy) * _nl, 1.0 if dx == 0 or dy == 0 else 1.6) for dx, dy in _STEPS]
        start = (sx * _ony + sy) * _nl + (top_idx if start_layer is None else start_layer)
        pq = [(_h(sx, sy), start)]
        came = {}
        g = {start: 0.0}
        _g_get = g.get
        spread = {}
        _spread_get = spread.get
        _ogrid = occ.grid
        _has_soft = occ.has_soft
        _soft = occ.soft
        _soft_owner = occ.soft_owner
        _home = home
        _pour_soft = getattr(occ, 'pour_soft', None)
        _vcache = {}
        # The helpers of a step -- exempt(), occ.soft_foreign() and the
        # heuristic -- are written out inline: the same expressions, so the
        # same cells are pushed at the same costs. `hm`: 0 = goal (octile to
        # the goal), 1..4 = side (left, right, up, down), 5 = the boundary.
        if goal is not None:
            hm = 0
        elif side:
            hm = {'left': 1, 'right': 2, 'up': 3, 'down': 4}[side]
        else:
            hm = 5
        _cv_lay = cv_lay if cv_lay else None
        _owned = occ.owned
        _onets = occ.owned_nets
        pops = 0
        while pq:
            pops += 1
            if pops == WAY_ASKED_AT and goal is None:
                # (a short search is done by now; one that goes on is asked whether it has a way at all)
                def via_at(ix, iy):
                    k = (ix, iy, (ix, iy) == (sx, sy))
                    if k not in _vcache:
                        _vcache[k] = bool(via_ok(*occ.xy(ix, iy), k[2]))
                    return _vcache[k]
                its = {li: home - cv_all - ((cv_lay or {}).get(li) or _EMPTY) for li in route_layers}
                if not occ.way_out((sx, sy, start % _nl), route_layers, {None: home, **its}, net_id, (bx0, by0, bx1, by1), side,
                                   None if not allow_via else via_at if via_ok is not None else lambda ix, iy: True):
                    return None
            _, cur = _heappop(pq)
            cg = g[cur]
            if _spread_get(cur) == cg:
                continue
            cidx = cur // _nl
            L = cur % _nl
            cx = cidx // _ony
            cy = cidx % _ony
            if goal is not None:
                _done = (cx, cy) == goal
            else:
                _done = (not (bx0 <= cx <= bx1 and by0 <= cy <= by1)
                         and (side is None or _left_on(side, cx, cy)))
            if _done:
                if cost_out is not None:
                    # outside the window the tie-break heuristic is 0, so the
                    # popped priority IS the path's g-cost (#563 layer compare)
                    cost_out.append(_)
                path = [cur]
                while cur in came:
                    cur = came[cur]
                    path.append(cur)
                path.reverse()
                return [(*divmod(k // _nl, _ony), k % _nl) for k in path]
            spread[cur] = cg
            if L in route_layers:
                _gL = _ogrid[L]
                cvL = _cv_lay.get(L) if _cv_lay is not None else None
                _softL = _soft[L] if _has_soft else None
                _ownL = _owned[L] if _owned is not None else None
                _psL = _pour_soft.get(L) if _pour_soft is not None else None
                _inside = 0 < cx < _onx - 1 and 0 < cy < _ony - 1
                for dx, dy, dk, step in _stepk:
                    nx = cx + dx
                    ny = cy + dy
                    if not (_inside or 0 <= nx < _onx and 0 <= ny < _ony):
                        continue
                    nxt = cur + dk
                    # (a step costs what it is at the least: one that is no
                    # cheaper than the way there so far is none, whatever
                    # the tests below say)
                    was = _g_get(nxt, 1e18)
                    if not cg + step < was:
                        continue
                    if hm:
                        if side is not None and not (bx0 <= nx <= bx1 and by0 <= ny <= by1) \
                                and not _left_on(side, nx, ny):
                            continue
                    if dx != 0 and dy != 0:
                        # No corner-cutting: a diagonal step past a blocked
                        # orthogonal neighbour clips that obstacle's clearance
                        # (the diagonal line passes nearer the via/pad than
                        # either cell). Forbid it. (exempt() inlined.)
                        if _gL[nx * _ony + cy]:
                            c1 = (nx, cy)
                            corner = not (c1 in _home and c1 not in cv_all
                                          and not (cvL and c1 in cvL))
                        else:
                            corner = False
                        if not corner and _gL[cidx + dy]:
                            c2 = (cx, ny)
                            corner = not (c2 in _home and c2 not in cv_all
                                          and not (cvL and c2 in cvL))
                    else:
                        corner = False
                    if not hm and (nx, ny) != goal and not (bx0 <= nx <= bx1 and by0 <= ny <= by1):
                        if reach_out is not None and not corner:
                            reach_out.add((nx, ny))
                        continue
                    if corner:
                        continue
                    nidx = nx * _ony + ny
                    # An owned stamp (#1682) takes no home lift, corners included.
                    if _ownL is not None:
                        _t = _ownL[nidx]
                        if _t and net_id not in _onets[_t]:
                            continue
                        if dx != 0 and dy != 0:
                            _t = _ownL[nx * _ony + cy]
                            if _t and net_id not in _onets[_t]:
                                continue
                            _t = _ownL[cidx + dy]
                            if _t and net_id not in _onets[_t]:
                                continue
                    # Every step passes the occupancy test, the exit step and
                    # a planned goal outside the window included (#1189): the
                    # margin is stamped so foreign copper there is seen, and
                    # an exit cell inside a foreign via's keep-out shipped a
                    # clearance violation counted only in JSON drc_grazes.
                    if _gL[nidx]:
                        nc = (nx, ny)
                        if not (nc in _home and nc not in cv_all
                                and not (cvL and nc in cvL)):
                            continue
                    # Soft keep-out (#278): stepping through a movable
                    # passive's pad zone is legal but leaves a graze the
                    # cap-placement step may be unable to clear -- pay a
                    # steep per-cell premium so routes detour when any
                    # detour exists, and only graze when boxed in.
                    # (occ.soft_foreign inlined.)
                    if _softL is not None and _softL[nidx] and (nx, ny) not in _home and \
                            _soft_owner.get((L, nidx)) != net_id:
                        step += 4.0
                    if _psL is not None:
                        step += _psL[nidx]
                    ng = cg + step
                    if ng < was:
                        g[nxt] = ng
                        came[nxt] = cur
                        if hm == 0:
                            ddx = abs(nx - _gx)
                            ddy = abs(ny - _gy)
                            h = 1.6 * min(ddx, ddy) + abs(ddx - ddy)
                        elif hm == 1:
                            h = max(0, nx - bx0)
                        elif hm == 2:
                            h = max(0, bx1 - nx)
                        elif hm == 3:
                            h = max(0, ny - by0)
                        elif hm == 4:
                            h = max(0, by1 - ny)
                        else:
                            h = max(0, min(nx - bx0, bx1 - nx, ny - by0, by1 - ny))
                        _heappush(pq, (ng + h, nxt))
            # The single via, only in the ball's own pad. A through via spans
            # all layers, so the site must also clear immovable foreign copper
            # on layers the run-blocking test never looks at (via_ok, #253/
            # #254). commit() emits the pad-CLAMPED size only at the exact pad
            # centre cell (sx, sy); any other home cell gets the full via_size
            # -- the gate must use the size that will actually be emitted.
            if not allow_via or (cx, cy) not in home:
                continue
            _at_center = (cx, cy) == (sx, sy)
            # #561: memoize via_ok per (cell, at_center) WITHIN this search --
            # the answer is pure until commit() mutates copper (after astar
            # returns), and the same home cells are re-queried on every heap
            # visit (profiled: 1.6M calls, 503 of 582 s).
            if via_ok is not None:
                _vk = (cx, cy, _at_center)
                _vr = _vcache.get(_vk)
                if _vr is None:
                    _vr = bool(via_ok(*occ.xy(cx, cy), _at_center))
                    _vcache[_vk] = _vr
                if not _vr:
                    continue
            for L2 in route_layers:
                if L2 == L:
                    continue
                # An OFF-centre via sits inside the home exemption disk,
                # which hides real foreign obstacles (a neighbour ball's
                # via/track) from the blocking test -- require the
                # destination-layer cell to be genuinely clear there.
                # (The centre cell keeps the original semantics: its via
                # is clamped inside the pad copper.)
                if not _at_center and occ.blocked(L2, cx, cy):
                    continue
                nxt = cidx * _nl + L2
                ng = cg + via_cost
                if ng < _g_get(nxt, 1e18):
                    g[nxt] = ng
                    came[nxt] = cur
                    _heappush(pq, (ng + heur(cx, cy), nxt))
        return None

    # Layer policy: near-edge balls escape on the BGA's own layer (no via),
    # keeping the rim clear of vias so the deeper balls can always run UNDER them
    # on the other layers. Deeper balls drop a via in their pad and route there.
    nl = occ.nl
    inner_layers = set(i for i in range(nl) if i != top_idx) or {top_idx}
    pitch = (grid.pitch_x + grid.pitch_y) / 2
    # KICAD_UNDERPAD_OUTER_RINGS caps how many rings get a via-less
    # top-layer escape attempt before falling to via-in-pad. Default is
    # UNLIMITED (#424): Phase A runs outside-in, so trying every ball is
    # safe and fewer under-package barrels measured as better completion.
    import env_knobs
    if env_knobs.UNDERPAD_OUTER_RINGS:
        try:
            outer_rings = float(env_knobs.UNDERPAD_OUTER_RINGS)
        except ValueError:
            pass
    if dogbone and math.isinf(outer_rings):
        # Dog-bone (#128) WANTS its vias in the gaps -- an unlimited surface
        # phase claims the diagonal gap sites and forces via-in-pad fallbacks
        # (the #267 graze class it exists to kill). Keep its classic rim-only
        # top phase; an explicit KICAD_UNDERPAD_OUTER_RINGS still overrides.
        outer_rings = 2.0
    outer_depth = outer_rings * pitch

    signal_pads.sort(key=depth, reverse=True)

    tracks: List[Dict] = []
    vias_to_add: List[Dict] = []
    failed: List[str] = []
    if hole_gate:
        # #1853: a later via site is graded against this escape's own copper
        hole_gate.watch(vias=vias_to_add, segments=tracks)
    nvia = 0
    n_fcu = 0

    # Dog-bone escape sites (issue #128): ball id -> (vx, vy) via site in the
    # diagonal inter-ball gap. Filled by the dog-bone site chooser before
    # Phase B; consulted by home_of, the coupled templates and Phase D.
    db_site: Dict[int, Tuple[float, float]] = {}
    # Full stub polyline per ball (ball -> [elbow ->] site) for lane-walked
    # dog-bones (#652): db_site keeps the VIA spot for the site consumers;
    # everything stub-shaped (emission, corridor exemption, reservation)
    # walks db_path.
    db_path: Dict[int, List[Tuple[float, float]]] = {}

    def _stub_cells_seg(x1, y1, x2, y2):
        """Occupancy cells of one dog-bone stub segment (own-copper
        exemption, sampled at sub-resolution along the segment)."""
        cells = set()
        dx, dy = x2 - x1, y2 - y1
        n = max(2, int(math.hypot(dx, dy) / max(res, 1e-9)) + 1)
        r = track_width / 2 + clearance + margin
        for i in range(n + 1):
            t = i / n
            cells |= occ.disk_cells(x1 + dx * t, y1 + dy * t, r)   # #864 memo; same disks
        return cells

    _pad_edge_d = {}

    def home_of(p):
        # Exempt the ball's OWN pad+via keepout so the track can break out of its
        # own pad (the keepout ring is wider than the pad and would otherwise
        # trap a route). max(pad,via)_keep < pitch, so it never reaches a
        # neighbouring pad. Same real-coordinate disk the blocking stamped, so
        # the exemption covers it exactly.
        cells = set(occ.disk_cells(p.global_x, p.global_y, max(pad_keep, via_keep)))
        # A dog-bone ball's OWN copper extends to its gap via + stub (#128);
        # foreign stamps inside this lens are re-blocked by _carve_foreign
        # (callers pass the site as a second carve anchor, and the stub as
        # its `stubs`).
        s = db_site.get(id(p))
        if s is not None:
            cells |= occ.disk_cells(s[0], s[1], via_keep)
            for pts in _home_stubs(p):
                for (ax, ay), (bx, by) in zip(pts, pts[1:]):
                    cells |= _stub_cells_seg(ax, ay, bx, by)
        if occ.edge is not None:
            cells = {c for c in cells
                     if not occ.edge_cell(c) or _edge_cell_on_own_pad(p, c)}
        return cells

    def _edge_cell_on_own_pad(p, c):
        """May a track centred on edge-blocked cell `c` leave ball `p`? Only
        as check_drc's edge exemption reads it: the track touches the pad's
        copper and comes no closer to the outline than that copper does. The
        rest of the home disk lies in the band like any other cell, so a ball
        on the outline escapes away from it (#1677)."""
        from check_drc import _point_to_rings_distance, _pad_perimeter_points
        x, y = occ.xy(*c)
        hw = track_width / 2.0
        if _pt_pad_d(x, y, p) > hw:
            return False
        key = id(p)
        pad_edge = _pad_edge_d.get(key)
        if pad_edge is None:
            pad_edge = _pad_edge_d[key] = min(
                (_point_to_rings_distance(px, py, edge_gate.rings)
                 for px, py in _pad_perimeter_points(p)),
                default=_point_to_rings_distance(p.global_x, p.global_y,
                                                 edge_gate.rings))
        return (_point_to_rings_distance(x, y, edge_gate.rings) - hw
                >= pad_edge - 1e-6)

    def _home_stubs(*pads):
        """The dog-bone stub polylines home_of(p) runs along, one per pad of
        `pads` that has a gap site (#1566: _carve_foreign's `stubs`)."""
        out = []
        for p in pads:
            s = db_site.get(id(p))
            if s is not None:
                out.append(db_path.get(id(p)) or [(p.global_x, p.global_y), s])
        return out

    def _clear_on(li, exempt, net_id):
        """clear(a, b): may a run go straight from a to b on layer li? The same
        clearance contract as every A* move: the occupancy grid is inflated by
        obstacle half-size + track/2 + clearance. Movable-cap soft keep-outs
        (#278) are refused too: moving a run must not create a new graze for
        cap-opt to clean up."""
        return lambda a, b: (occ.seg_clear(li, a, b, exempt=exempt, net_id=net_id)
                             and not (occ.has_soft
                                      and occ.seg_soft_hits(li, a, b, net_id, exempt=exempt)))

    def _run_points(cells, clear):
        """A run's points, with as few turns as clear. A planned escape (`joint`)
        keeps the plan's: the lanes still to be laid beside it count on them."""
        pts = _segments_from_cells(occ, cells)
        return pts if joint else _fewer_turns(pts, clear)

    def snap_exit_end(pts, clear):
        """End an escape on the routing grid (issue #302).

        The occupancy lattice has an arbitrary origin, so A* exit points land
        off the router's --grid-step grid; the channel engine snaps its stub
        ends (#149) but the under-pad engine never did -- and since 'auto'
        fallback (#288) its results appear on boards that never asked for
        underpad. The end is a grid point OUTWARD on the dominant travel axis
        (the free end must stay past the boundary), nearest on the other: the
        last run goes on in its own line, and what is left between that line and
        the point is one short piece turned 45 degrees. So the copper stays in
        the corridor the search found, often exactly one lattice cell wide, up
        to the last grid step. The next line out and the next one aside are
        tried where the first point is shut; where none clears (`clear(a, b)`),
        the original off-grid end is kept (route.py still copes, just slower).
        """
        if grid_step <= 0 or len(pts) < 2:
            return
        a, b = pts[-2], pts[-1]
        d = [0 if abs(v - u) < 1e-9 else math.copysign(1.0, v - u) for u, v in zip(a, b)]
        axis = 0 if abs(b[0] - a[0]) >= abs(b[1] - a[1]) else 1
        if not d[axis]:
            return

        out = math.ceil(b[axis] * d[axis] / grid_step - 1e-9) * d[axis]
        near = round(b[1 - axis] / grid_step)
        aside = near + (1 if b[1 - axis] > near * grid_step else -1)
        for on, by in ((out, near), (out, aside), (out + d[axis], near), (out + d[axis], aside)):
            g = (on * grid_step, by * grid_step) if axis == 0 else (by * grid_step, on * grid_step)
            if math.dist(b, g) < 1e-9:
                return
            # how far along the last run the turn to g stands
            m = ((g[axis] - a[axis]) * d[axis] - abs(g[1 - axis] - a[1 - axis]) if 0 in d else
                 min((g[0] - a[0]) * d[0], (g[1] - a[1]) * d[1]))
            if m < 1e-9:
                continue
            turn = (a[0] + m * d[0], a[1] + m * d[1])
            if (m <= abs(b[axis] - a[axis]) or clear(b, turn)) and clear(turn, g):
                pts[-1:] = [g] if math.dist(turn, g) < 1e-9 else [turn, g]
                return

    def commit(p, path, carve=None):
        """Emit tracks + the via-in-pad for a found path and mark occupancy."""
        nonlocal nvia
        sx, sy = occ.cell(p.global_x, p.global_y)
        home = home_of(p)
        net_id = p.net_id
        runs, via_cells = [], []
        cur_layer = path[0][2]
        cur_cells = [(path[0][0], path[0][1])]
        for (ix, iy, L) in path[1:]:
            if L != cur_layer:
                runs.append((cur_layer, cur_cells))
                via_cells.append((ix, iy))
                cur_layer = L
                cur_cells = [(ix, iy)]
            else:
                cur_cells.append((ix, iy))
        runs.append((cur_layer, cur_cells))
        # Compute (and grid-snap, #302) every run's polyline BEFORE blocking
        # occupancy: blocking stamps a track+clearance disk around each own
        # cell, which would veto the snap jog against the route's own copper.
        runs_pts = []
        for ri, (li, cells) in enumerate(runs):
            clear = _clear_on(li, _eff_exempt(home, carve, li), net_id)
            pts = _run_points(cells, clear)
            if ri == len(runs) - 1:
                snap_exit_end(pts, clear)
            if ri == 0:
                pts = _started_at((p.global_x, p.global_y), pts)  # exactly at the pad
            runs_pts.append(pts)
        for ri, (li, _cells) in enumerate(runs):
            pts = runs_pts[ri]
            # Stamp the EMITTED polyline, and stamp it INSIDE `home` too (#505).
            # Two leaks this closes, both of which shipped real DRC on orangecrab
            # U3 (56 grazes at 0.166mm centre-to-centre against a 0.2mm
            # requirement; 0 after this change, and one MORE ball escapes):
            #   * the old stamp skipped cells in the ball's own home disk, so its
            #     near-pad escape copper was invisible to EVERY later ball. The
            #     home exemption is a ROUTE-TIME affordance (astar, so a route can
            #     break out of its own keep-out ring) -- it must not also erase the
            #     copper from the map once committed. _carve_foreign cannot cover
            #     this: it only re-blocks foreign stamps inside the QUERYING ball's
            #     home, so a later escape whose conflicting cell lies outside its
            #     own home never consults the carve, and the grid holds no stamp.
            #     Adjacent home disks overlap (home_r > half pitch), so a passing
            #     ball-to-boundary escape runs straight through that blind lens.
            #   * cell centres are not the copper: commit() starts at the exact
            #     pad centre and snap_exit_end may move the tail, so stamping
            #     A* cells left the real first/last segments unstamped.
            # Same-net traversal is preserved: a later ball of the SAME net lifts
            # this via its own home exemption, and _carve_foreign does not re-add
            # same-net stamps.
            for a, b in zip(pts, pts[1:]):
                occ.block_segment(li, a, b, trk_keep)
                tracks.append({'start': a, 'end': b, 'width': track_width,
                               'layer': layers[li], 'net_id': net_id})
        for (ix, iy) in via_cells:
            # snap to the pad centre only if the via is still in the pad cell
            in_pad = (ix, iy) == (sx, sy)
            vx, vy = (p.global_x, p.global_y) if in_pad else occ.xy(ix, iy)
            # via-in-pad: clamp to the pad (#202); off-pad transition vias keep size
            v_size, v_drill, vkeep = via_for_pad(p) if in_pad else (via_size, via_drill, via_keep)
            occ.block_all(vx, vy, vkeep)
            vias_to_add.append({'x': vx, 'y': vy, 'size': v_size,
                                'drill': v_drill,
                                'layers': list(THROUGH_VIA_LAYERS), 'net_id': net_id})
            nvia += 1

    # Differential pairs (issue #182): collect the pairs we can try to escape
    # coupled. A pair qualifies only if BOTH balls are in our routable signal
    # set (not plane / NC / already-fanned) and they sit ~one pitch apart and
    # axis-aligned (the array is axis-aligned in this frame). Anything else
    # routes single-ended like before.
    spacing = track_width + diff_pair_gap
    half_sp = spacing / 2.0
    signal_by_net = {p.net_id: p for p in signal_pads}
    coupled_targets = []          # (base_name, p_pad, n_pad)
    paired_net_ids = set()
    if diff_pairs:
        for base, dp in diff_pairs.items():
            if not dp.is_complete:
                continue
            pp = signal_by_net.get(dp.p_pad.net_id)
            nn = signal_by_net.get(dp.n_pad.net_id)
            if pp is None or nn is None:
                continue
            dx = abs(pp.global_x - nn.global_x)
            dy = abs(pp.global_y - nn.global_y)
            if math.hypot(dx, dy) > 1.5 * pitch or min(dx, dy) > 0.25 * pitch:
                continue          # not an adjacent, axis-aligned pair
            coupled_targets.append((base, pp, nn))
            paired_net_ids.add(pp.net_id)
            paired_net_ids.add(nn.net_id)

    single_pads = [p for p in signal_pads if p.net_id not in paired_net_ids]

    def boundary_dist(mx, my, e):
        """Distance from (mx,my) to the array boundary in cardinal dir e, plus
        the exit margin (so the coupled run ends past the boundary)."""
        ex, ey = e
        if ex > 0:
            return (grid.max_x - mx) + exit_margin
        if ex < 0:
            return (mx - grid.min_x) + exit_margin
        if ey > 0:
            return (grid.max_y - my) + exit_margin
        return (my - grid.min_y) + exit_margin

    def _via_spot(pad, use_via):
        """Where this ball's escape via will sit: its dog-bone gap site when
        one was assigned (#128), else the pad centre (via-in-pad)."""
        if use_via and (dogbone or id(pad) in db_site):
            s = db_site.get(id(pad))
            if s is not None:
                return s
        return (pad.global_x, pad.global_y)

    def _via_gate_ok(pad):
        """locked-SMD gate for this ball's escape via at its real spot."""
        vx, vy = _via_spot(pad, True)
        if (vx, vy) == (pad.global_x, pad.global_y):
            half = clamp_via_to_pad(via_size, via_drill, pad, floors)[0] / 2.0
        else:
            half = via_size / 2.0
        return via_site_ok(vx, vy, half)

    def _via_site_geom(pad):
        """(x, y, size, drill) for the escape via this ball would get.

        Pure: uses `clamp_via_to_pad` directly rather than `via_for_pad`, whose
        `clamp_stats` side effect would count vias that are only being
        CONSIDERED.
        """
        vx, vy = _via_spot(pad, True)
        if (vx, vy) == (pad.global_x, pad.global_y):
            cs, cd, _st, _r = clamp_via_to_pad(via_size, via_drill, pad, floors)
        else:
            cs, cd = via_size, via_drill
        return vx, vy, cs, cd

    def _coupled_via_sites_ok(pp, nn):
        """#618: gate the COUPLED escape's two via-in-pads the way every other
        via site in this engine is gated.

        `_drop_escape_via` emits a via-in-pad at each ball centre, and its two
        callers gated that on `_via_gate_ok` alone -- the locked-SMD copper
        check -- and only when the board HAS locked SMD pads. So on an ordinary
        board the coupled pair's vias went in with no `_via_site_conflict` at
        all: not against the board's drills, not against this run's committed
        vias, and not against each other. Every other via site in this file
        goes through `_via_site_conflict` (`_site_ok`, and the centre-site
        fallback #567 closed at the plane-drop path); this one did not, which
        is the structurally live remainder of #618 -- the issue's other three
        clauses were closed by #567 and #756.

        `skip_resv=True` for the same reason #567 gives at its own call site:
        these sites ARE the mutual centre reservation, so including `resv`
        would make each ball veto itself.

        THE PAIR IS ALSO TESTED AGAINST ITSELF, which `_via_site_conflict`
        cannot do: neither via is in `vias_to_add` when the decision is made,
        so `_via_ctx` cannot see the sibling. DRILL ONLY, on the reasoning
        `PendingVias` sets out for the channel engine: both balls are SMD and
        carry no hole, so both holes are ones this pass creates, and a drill
        pair inside the floor is an unbuildable board rather than a DRC
        opinion. The RING between the pair is left alone because a via clamped
        into its pad asks the fab for the etch pitch the footprint already
        demands, and because there is no lever -- a via-in-pad site IS the ball
        centre, so refusing buys a lost escape and nothing else. It is NOT
        because the copper is already there: a ball pad is one layer and the
        via spans all of them.

        Drill hole-to-hole is net-independent (#282), which is what makes it
        the right test for a P/N pair.
        """
        if locked_smd_pads and not all(_via_gate_ok(q) for q in (pp, nn)):
            return False           # a through via would hit locked copper

        # COUNT PAIRS, NOT CALLS. This gate runs inside `strict x direction x
        # candidate` loops from two templates and is not memoised, so a bare
        # `+= 1` reported "8 coupled pair(s) declined" on a board with ONE
        # coupled pair (16 calls for it). An adversarial review measured that.
        # The `sites` counter is fine -- its caller memoises per ball centre.
        _pair_key = tuple(sorted((id(pp), id(nn))))

        sites = [_via_site_geom(q) for q in (pp, nn)]
        for pad, (vx, vy, cs, cd) in zip((pp, nn), sites):
            ctx = _via_ctx(pad.net_id, vx, vy)
            why = _via_site_conflict(vx, vy, pad.net_id, ctx, vr=cs / 2.0,
                                     vdr=(cd or 0.0) / 2.0, skip_resv=True)
            if why is not None:
                if why.startswith('drill hole'):
                    h2h_stats['coupled_pairs'].add(_pair_key)
                return False
        (ax, ay, _as, ad), (bx, by, _bs, bd) = sites
        if math.hypot(ax - bx, ay - by) < ((ad or 0.0) / 2.0
                                           + (bd or 0.0) / 2.0
                                           + _h2h - 1e-6):
            h2h_stats['coupled_pairs'].add(_pair_key)
            return False           # the pair's own two holes, #620's shape
        return True

    def _drop_escape_via(pad):
        """Emit this ball's escape via -- at its dog-bone site (plus the
        pad->via stub, whose corridor was stamped at reservation) when
        assigned, else clamped in-pad."""
        nonlocal nvia
        s = db_site.get(id(pad)) if dogbone else None
        if s is None:
            v_size, v_drill, vkeep = via_for_pad(pad)
            vx, vy = pad.global_x, pad.global_y
        else:
            v_size, v_drill, vkeep = via_size, via_drill, via_keep
            vx, vy = s
            pts = db_path.get(id(pad)) or [(pad.global_x, pad.global_y), s]
            for (ax, ay), (bx, by) in zip(pts, pts[1:]):
                tracks.append({'start': (ax, ay), 'end': (bx, by),
                               'width': track_width,
                               'layer': layers[top_idx],
                               'net_id': pad.net_id})
        occ.block_all(vx, vy, vkeep)
        vias_to_add.append({'x': vx, 'y': vy, 'size': v_size, 'drill': v_drill,
                            'layers': list(THROUGH_VIA_LAYERS),
                            'net_id': pad.net_id})
        nvia += 1

    def _pair_axis(pp, nn):
        """(ax, ay, half the distance): the pair's axis, P from N, which runs
        along a row or a column (coupled_targets), a ball a little off it too."""
        ax, ay = pp.global_x - nn.global_x, pp.global_y - nn.global_y
        if abs(ax) >= abs(ay):
            return math.copysign(1.0, ax), 0.0, abs(ax) / 2.0
        return 0.0, math.copysign(1.0, ay), abs(ay) / 2.0

    def _legs_apart(one, other):
        """A pair's two legs, each a list of (a, b), nowhere closer than its own
        spacing: from their gap vias two legs can start across each other."""
        need = min(spacing, track_width + clearance) - 1e-6
        return all(segment_to_segment_distance(*a, *b, *c, *d) >= need
                   for a, b in one for c, d in other)

    def _partner_via_clear(this_segs, other):
        """Dog-bone coupled escape (#128): a leg must clear its PARTNER's via
        spot at full clearance -- the template's home exemption covers both
        balls' lenses, so seg_clear cannot see the partner's gap via."""
        vx, vy = _via_spot(other, True)
        need = via_size / 2.0 + track_width / 2.0 + clearance - 1e-6
        return all(_pt_seg_d(vx, vy, a[0], a[1], b[0], b[1]) >= need
                   for a, b in this_segs)

    def _off_balls(L, segs, net_id):
        """Does a pair's leg keep off every ball of another net, its partner's
        included? It runs between the lattice's points, and seg_clear reads the
        ones nearest to it, up to two thirds of a step aside: a leg turning in
        behind its partner passed that ball 3 to 20 um inside the clearance
        (#2287). Measured on the ball's copper, short where KiCad says so."""
        half = track_width / 2.0 - KICAD_DRC_EPSILON_MM
        for q in footprint.pads:
            if q.net_id == net_id or q.pad_type == 'np_thru_hole' \
                    or not (L == top_idx or (q.drill or 0) > 0):
                continue
            need = half + clearance + _pad_extra(q)
            r = _pad_reach(q) + need
            for a, b in segs:
                if (min(a[0], b[0]) - r < q.global_x < max(a[0], b[0]) + r
                        and min(a[1], b[1]) - r < q.global_y < max(a[1], b[1]) + r
                        and _seg_pad_d(*a, *b, q) < need):
                    return False
        return True

    def try_coupled(pp, nn, candidates):
        """Escape one differential pair coupled, each leg converging at 45 degrees
        to +-half_sp about the pair centerline and running parallel in the escape
        direction (perpendicular to the P-N axis, toward the nearer boundary) out
        past the boundary.

        `candidates` is a list of (layer_index, use_via): a top-layer escape
        (use_via=False) keeps both pads via-free - the key to letting deeper
        pairs run UNDER an outer pair on inner layers without grazing a through-
        via (which blocks every layer). An inner escape (use_via=True) drops a
        via-in-pad in each ball. The first clear (direction, candidate) wins.
        Returns True and commits, else False (caller defers the pair)."""
        nonlocal nvia
        mx, my = (pp.global_x + nn.global_x) / 2.0, (pp.global_y + nn.global_y) / 2.0
        ax, ay, half_axis = _pair_axis(pp, nn)   # axis P<-N
        if half_axis <= half_sp:        # closer than the diff spacing - no room to converge
            return False
        # Two escape directions perpendicular to the axis; nearer boundary first.
        # (distance to a nanometre: a pair centred in the array has two
        # equally near boundaries, and the list order -- not the last
        # bit -- should decide, or the same board moved takes the other)
        cand_e = sorted([(-ay, ax), (ay, -ax)],
                        key=lambda e: round(boundary_dist(mx, my, e), 6))
        homes = home_of(pp) | home_of(nn)
        # Foreign copper in the pair's home lens keeps blocking (#393). The
        # partner's OWN pad/reservation is not carved (both pair nets exempt):
        # partner-vs-partner spacing is the coupled template's own contract.
        carve = _carve_foreign([(pp.global_x, pp.global_y),
                                (nn.global_x, nn.global_y)],
                               homes, {pp.net_id, nn.net_id},
                               stubs=_home_stubs(pp, nn))
        eff_cache = {}

        def eff(L):
            s = eff_cache.get(L)
            if s is None:
                s = eff_cache[L] = _eff_exempt(homes, carve, L)
            return s
        # Two passes (#278): first demand corridors whose runs stay clear of
        # every foreign movable-cap pad (soft keep-out); only if no such
        # corridor exists anywhere accept a grazing one.
        for strict in ((True, False) if occ.has_soft else (False,)):
          for e in cand_e:
            ex, ey = e
            De = boundary_dist(mx, my, e)
            for L, use_via in candidates:
                # #618: locked copper, or a via site conflicting with the
                # board, with this run's own committed copper, or with the
                # pair's own sibling hole.
                if use_via and not _coupled_via_sites_ok(pp, nn):
                    continue
                segs = []
                ok = True
                # each leg from where its ball or its via stands, at 45 degrees;
                # side by side a little at least, past the boundary for it if
                # it takes no more than half a pitch
                spots = [(pad, side, _via_spot(pad, use_via)) for pad, side in ((pp, 1.0), (nn, -1.0))]
                onto = [(x - mx) * ex + (y - my) * ey
                        + abs((x - mx) * ax + (y - my) * ay - side * half_sp)
                        for _pad, side, (x, y) in spots]
                far = max(De, max(onto) + spacing)
                if far > De + half_axis:
                    continue
                for (pad, side, p0), Lc in zip(spots, onto):
                    pc = (mx + Lc * ex + side * half_sp * ax,
                          my + Lc * ey + side * half_sp * ay)
                    pe = (mx + far * ex + side * half_sp * ax,
                          my + far * ey + side * half_sp * ay)
                    if not (occ.seg_clear(L, p0, pc, exempt=eff(L), net_id=pad.net_id)
                            and occ.seg_clear(L, pc, pe, exempt=eff(L), net_id=pad.net_id)
                            and _off_balls(L, ((p0, pc), (pc, pe)), pad.net_id)):
                        ok = False
                        break
                    if strict and (
                            occ.seg_soft_hits(L, p0, pc, pad.net_id, exempt=eff(L))
                            or occ.seg_soft_hits(L, pc, pe, pad.net_id, exempt=eff(L))):
                        ok = False
                        break
                    segs.append((pad, p0, pc, pe))
                if ok and use_via and dogbone:
                    legs = [[(p0, pc), (pc, pe)] for _pad, p0, pc, pe in segs]
                    ok = (_partner_via_clear(legs[0], nn) and _partner_via_clear(legs[1], pp)
                          and _legs_apart(*legs))
                if not ok:
                    continue
                for pad, p0, pc, pe in segs:
                    occ.block_segment(L, p0, pc, trk_keep)
                    occ.block_segment(L, pc, pe, trk_keep)
                    for a, b in ((p0, pc), (pc, pe)):
                        if math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-6:
                            continue
                        tracks.append({'start': a, 'end': b, 'width': track_width,
                                       'layer': layers[L], 'net_id': pad.net_id})
                    if use_via:
                        _drop_escape_via(pad)
                return True
        return False

    # (an `escaped` set of id(pad) lived here and was WRITE-ONLY -- never
    # read. Removed 2026-09-12: provably inert, and an id()-keyed set one
    # edit away from being iterated, which is the defect class that
    # produced the address-ordered rip list fixed in this same file.)

    def try_coupled_endon(pp, nn, candidates):
        """Escape a 'stacked' pair (the two balls in line toward the nearest edge)
        coupled, converging to the diff spacing and running parallel past the
        boundary.

        The lead ball (nearer the edge) steps aside to -half_sp and runs straight
        out; the trail ball goes into the ~1-pitch gap beside the lead, runs along
        it past the lead pad/via, and converges to +half_sp as soon as that
        clears. Every step is at 45 degrees. On the top layer
        (use_via=False) this is via-free, so deeper balls run UNDER the pair; on
        an inner layer (use_via=True) each ball drops a via-in-pad and the pair
        runs under the via-free edge rows to reach the boundary. The clean
        converged exit is what route_diff needs to couple them (two independently
        routed stubs do not pick up). `candidates` = [(layer, use_via)]; the first
        that fits wins. All-or-nothing."""
        nonlocal nvia
        mx, my = (pp.global_x + nn.global_x) / 2.0, (pp.global_y + nn.global_y) / 2.0
        ax, ay, half_axis = _pair_axis(pp, nn)
        run = max(0.3, 2.0 * half_sp)            # length of the clean parallel tail
        half_gap = (grid.pitch_y if ax else grid.pitch_x) / 2.0      # the gap beside a ball
        # Foreign copper in either ball's home lens keeps blocking (#393);
        # the partner's own pad/reservation stays exempt (template contract).
        _nets = {pp.net_id, nn.net_id}
        hp, hn = home_of(pp), home_of(nn)
        cvp = _carve_foreign([(pp.global_x, pp.global_y)], hp, _nets,
                             stubs=_home_stubs(pp))
        cvn = _carve_foreign([(nn.global_x, nn.global_y)], hn, _nets,
                             stubs=_home_stubs(nn))
        # Same soft keep-out preference as try_coupled (#278): soft-free first.
        for strict in ((True, False) if occ.has_soft else (False,)):
          for sgn in (1.0, -1.0):                # escape direction along the axis
            ex, ey = sgn * ax, sgn * ay
            De = boundary_dist(mx, my, (ex, ey))
            if De <= half_axis + run + 0.05:
                continue                          # edge must be ahead of the lead ball
            px, py = 0.0 - ey, ex                 # perp unit (cross axis)
            # lead = the ball in the +e (toward-edge) direction. Each ball's
            # segments are clearance-checked against the OTHER ball's pad/via
            # (only the ball's own home is exempt), so the trail must really clear
            # the lead's via.
            if ex * (pp.global_x - mx) + ey * (pp.global_y - my) > 0:
                lead, trail, lh, th, lcv, tcv = pp, nn, hp, hn, cvp, cvn
            else:
                lead, trail, lh, th, lcv, tcv = nn, pp, hn, hp, cvn, cvp

            def pt(along, off):
                return (mx + along * ex + off * px, my + along * ey + off * py)

            def onto(p0, lane):
                """Where a leg from p0 has stepped aside to `lane` at 45
                degrees, as a distance along the escape."""
                return ((p0[0] - mx) * ex + (p0[1] - my) * ey
                        + abs((p0[0] - mx) * px + (p0[1] - my) * py - lane))

            for L, use_via in candidates:
                # #618: locked copper, or a via site conflicting with the
                # board, with this run's own committed copper, or with the
                # pair's own sibling hole.
                if use_via and not _coupled_via_sites_ok(pp, nn):
                    continue
                exl = _eff_exempt(lh, lcv, L)
                ext = _eff_exempt(th, tcv, L)
                p_lead, p_trail = _via_spot(lead, use_via), _via_spot(trail, use_via)

                def clears(segs, exempt, other, net_id):
                    return (all(occ.seg_clear(L, a, b, exempt=exempt, net_id=net_id) for a, b in segs)
                            and _off_balls(L, segs, net_id)
                            and not (dogbone and use_via and not _partner_via_clear(segs, other))
                            and not (strict and any(occ.seg_soft_hits(L, a, b, net_id, exempt=exempt)
                                                    for a, b in segs)))

                for tside in (1.0, -1.0):         # which gap the trail goes through
                    lane, gap = tside * half_sp, tside * half_gap
                    lead_on, out, step = onto(p_lead, -lane), onto(p_trail, gap), abs(gap - lane)
                    into = [(p_trail, pt(out, gap))]
                    legs = None
                    # The trail leaves the gap as early as that clears the lead.
                    # They run on side by side by `run` at least, for it up to
                    # half a pitch further past the boundary.
                    while legs is None and max(lead_on, out + step) + run <= De + half_gap \
                            and clears(into, ext, lead, trail.net_id):
                        far = max(De, max(lead_on, out + step) + run)
                        turn = pt(lead_on, -lane)
                        lead_segs = [(p_lead, turn), (turn, pt(far, -lane))]
                        if not clears(lead_segs, exl, trail, lead.net_id):
                            break
                        turn = pt(out + step, lane)
                        rest = [(into[-1][1], turn), (turn, pt(far, lane))]
                        if clears(rest, ext, lead, trail.net_id) and _legs_apart(lead_segs, into + rest):
                            legs = (lead_segs, lead), (into + rest, trail)
                        out += 2 * occ.res
                        into = into[:1] + [(into[0][1], pt(out, gap))]
                    if legs is None:
                        continue
                    for segs, pad in legs:
                        for a, b in segs:
                            if math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-6:
                                continue
                            occ.block_segment(L, a, b, trk_keep)
                            tracks.append({'start': a, 'end': b, 'width': track_width,
                                           'layer': layers[L], 'net_id': pad.net_id})
                        if use_via:
                            _drop_escape_via(pad)
                    return True
        return False

    n_coupled = 0
    coupled_fail = []

    # Phase C1: escape diff pairs on the TOP (pad) layer with NO vias - edge
    # pairs first so they claim the rim. A broadside pair (axis parallel to the
    # edge) runs straight off the boundary; a stacked pair (axis pointing at the
    # edge) escapes END-ON, the trail ball bulging through the pad gap. Keeping
    # these pairs via-free is what lets the deeper pairs/balls run UNDER them on
    # inner layers without grazing a through-via - the "outer edges on top, inner
    # pads under them" strategy.
    coupled_targets.sort(key=lambda t: (t[1].net_id not in _prio, depth(t[1]) + depth(t[2])))
    remaining_pairs = []
    import env_knobs as _ek
    for _ci, (base, pp, nn) in enumerate(coupled_targets):
        if cancel_check and cancel_check():    # #621
            break
        _prog(_ci + 1, len(coupled_targets), f"coupled pair {base}")
        # #652 pair dive-first (human survey): diff pairs DIVE at the first
        # gap row (adjacent dog-bone vias, coupled inner run) instead of
        # running surface legs across the remaining rows -- measured on the
        # human orangecrab, even last-row pairs dive. Long surface pair legs
        # are exactly what walls the single-ended balls' corridors
        # (USER_BUTTON/RAM_LDM). KICAD_FANOUT_PAIR_DIVE=0 restores the
        # surface-first behaviour.
        if dogbone and _ek.FANOUT_PAIR_DIVE:
            remaining_pairs.append((base, pp, nn))
            continue
        if (try_coupled(pp, nn, [(top_idx, False)])
                or try_coupled_endon(pp, nn, [(top_idx, False)])):
            n_coupled += 1
        else:
            remaining_pairs.append((base, pp, nn))  # try an inner coupled escape

    def _reserve_via_site(p):
        vk = vkeep_for_pad(p)
        occ.block_all(p.global_x, p.global_y, vk)
        cs, cd = clamp_via_to_pad(via_size, via_drill, p, floors)[:2]
        reserved_sites.append((p.global_x, p.global_y, cs / 2.0, cd / 2.0,
                               p.net_id))
        carve_disks.append((p.global_x, p.global_y, vk, None, p.net_id))

    # Dog-bone site selection (#128) ------------------------------------------
    def _pt_seg_d(px_, py_, x1, y1, x2, y2):
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px_ - x1) * dx + (py_ - y1) * dy) / L2))
        return math.hypot(px_ - (x1 + t * dx), py_ - (y1 + t * dy))

    def _seg_conflict(net_id, gx, gy, vx, vy, ctx):
        """Exact-geometry check of one stub segment on the BGA's own layer
        (the occupancy exemption around the pad/site would hide foreign copper
        there, #393 -- so the stub proves itself against the registries). It
        reads only that layer's tracks: a stub on F is no conflict with a
        track on B (zynq U2: three planned drop stubs refused for a B.Cu
        DDR3_CKE lane under them, each clear of every F.Cu track by 0.2 mm or
        more; the bus's teeth on H3's U1 refused under the other layer's
        stubs). The stub's VIA, which spans the layers, is checked against
        every via below."""
        hw = track_width / 2.0
        if stub_track_conflict(net_id, (gx, gy), (vx, vy), ctx['segs'], top_idx, hw, clearance,
                               _cx_map):
            return True
        if edge_gate.segment_refused(gx, gy, vx, vy, track_width) \
                or filled_gate.segment_hit(gx, gy, vx, vy, track_width, layers[top_idx],
                                           net_id, _filled_cl) is not None:
            return True
        for (ox, oy, orr, odr, onid) in ctx['vias'] + ctx['resv']:
            if onid == net_id:
                continue
            if _pt_seg_d(ox, oy, gx, gy, vx, vy) < hw + orr + clearance + _cx(onid) - 1e-6:
                return True
        for (px_, py_, half, pdr, pnid, has_cu, pad, extra) in ctx['pads']:
            if pnid == net_id:
                continue
            if not has_cu:
                if pdr and _npth_seg_hit(pad, gx, gy, vx, vy, hw):
                    return True
                continue
            if _pt_seg_d(px_, py_, gx, gy, vx, vy) < hw + half + clearance \
                    and _seg_pad_d(gx, gy, vx, vy, pad) < hw + clearance + extra - 1e-6:
                return True
        return False

    def _stub_way(p, vx, vy, ctx, exempt):
        """The stub from ball p to its gap site, clear by the exact registries
        and on the raster: one diagonal where the array's two pitches are one,
        else a diagonal and a straight piece (eight_ways.ways). None where
        neither way clears."""
        for way in eight_ways.ways((p.global_x, p.global_y), (vx, vy)):
            if not any(_seg_conflict(p.net_id, *a, *b, ctx)
                       or not occ.seg_clear(top_idx, a, b, exempt=exempt, net_id=p.net_id)
                       for a, b in zip(way, way[1:])):
                return way
        return None

    def _choose_dogbone_site(p):
        """A free diagonal inter-ball gap site for p's dog-bone via, or None.

        Candidates are the four half-pitch diagonal gap centres, preferred
        toward the ball's nearest boundary (the escape side) and staggered by
        ring parity (successive rings alternate the perpendicular side) so
        the vias leave open inner-layer streets between via rows (#128)."""
        gx, gy = p.global_x, p.global_y
        hx, hy = grid.pitch_x / 2.0, grid.pitch_y / 2.0
        d_e, d_w = grid.max_x - gx, gx - grid.min_x
        d_s, d_n = grid.max_y - gy, gy - grid.min_y
        ex = 1.0 if d_e <= d_w else -1.0
        ey = 1.0 if d_s <= d_n else -1.0
        primary_x = min(d_e, d_w) <= min(d_s, d_n)
        alt = 1.0 if int(round(depth(p) / max(pitch, 1e-9))) % 2 == 0 else -1.0
        if primary_x:
            cands = [(ex * hx, alt * ey * hy), (ex * hx, -alt * ey * hy),
                     (-ex * hx, alt * ey * hy), (-ex * hx, -alt * ey * hy)]
        else:
            cands = [(alt * ex * hx, ey * hy), (-alt * ex * hx, ey * hy),
                     (alt * ex * hx, -ey * hy), (-alt * ex * hx, -ey * hy)]
        import env_knobs as _ek
        lane_max = _ek.FANOUT_LANE_WALK_MAX if _ek.FANOUT_LANE_WALK else 0
        # Window the exact-geometry scan out to the farthest lane-walked site
        # (elbow + lane_max pitches), or far sites are checked against a
        # context that cannot see their neighbours (the mez_rx via stack).
        ctx = _via_ctx(p.net_id, gx, gy,
                       extra=max(hx, hy) + lane_max * max(grid.pitch_x,
                                                          grid.pitch_y))
        pad_ex = occ.disk_cells(gx, gy, max(pad_keep, via_keep))   # #864 memo

        def _lane_pad_exempt(x1, y1, x2, y2):
            # The inter-row lane clears the flanking ball pads by only a few
            # um past the floor (0.25 - pad_half - track/2 vs clearance) --
            # legal by the EXACT check, but the raster's inflated pad stamps
            # can eat the whole lane cell. Exempt the flanking OWN-FOOTPRINT
            # pads' disks; _seg_conflict has them exactly (registry-complete).
            cells = set()
            for p2 in footprint.pads:
                if _pt_seg_d(p2.global_x, p2.global_y, x1, y1, x2, y2)                         < max(grid.pitch_x, grid.pitch_y) * 0.55:
                    cells |= occ.disk_cells(p2.global_x, p2.global_y, pad_keep)
            return cells

        def _site_ok(vx, vy, avoid_soft):
            if not (grid.min_x - 1e-6 <= vx <= grid.max_x + 1e-6
                    and grid.min_y - 1e-6 <= vy <= grid.max_y + 1e-6):
                return False
            if avoid_soft:
                six, siy = occ.cell(vx, vy)
                if any(occ.soft_foreign(L, six, siy, p.net_id)
                       for L in range(occ.nl)):
                    return False
                # The soft stamps are a TRACK's keep (pad + track/2 +
                # clearance), read above at the via's centre cell alone, so
                # a via centred just past that disk still put its ring on the
                # pad and passed as soft-free (butterstick U4: a lane-walked
                # P_1V2_FPGA drop 0.502 mm from C39.2's centre, its 0.2 mm
                # ring 0.06 mm into the GND pad; cap-opt found no pose for
                # C39 and the short shipped). A through via meets the pad on
                # whatever layer it is, so the whole ring must clear.
                if not via_clears_pad_rects(
                        vx, vy, via_size / 2.0, clearance,
                        [q for q in soft_pads if q.net_id != p.net_id], _nc_up):
                    return False
            if locked_smd_pads and not via_site_ok(vx, vy, via_size / 2.0):
                return False
            return _via_site_conflict(vx, vy, p.net_id, ctx) is None

        # Movable-cap soft keep-outs (#278): a via under a movable cap is legal
        # (cap-opt relocates the cap, and its via gate avoids vias, #445) but a
        # clean gap is better -- prefer soft-free sites, fall back if boxed in.
        # Lane-walk (#652, human survey): when a diagonal gap is taken, the
        # stub RIDES the inter-row lane outward to the nearest FREE gap (the
        # human's dominant escape at fine pitch: gap sites are a POOL reached
        # by lane runs, tracks and vias alternating along the lane -- never a
        # track squeezed beside a via at half-pitch, which is what busts the
        # channel budget). k = gaps walked; k=0 reproduces the classic sites.
        for avoid_soft in ((True, False) if occ.has_soft else (False,)):
            for k in range(0, lane_max + 1):
                for dx, dy in cands:
                    if k == 0:
                        vx, vy = gx + dx, gy + dy
                        if not _site_ok(vx, vy, avoid_soft):
                            continue
                        way = _stub_way(p, vx, vy, ctx,
                                        pad_ex | occ.disk_cells(vx, vy, via_keep))
                        if way is None:
                            continue
                        return (vx, vy), way
                    # k >= 1: walk the horizontal lane, then the vertical one.
                    walks = [(gx + dx + math.copysign(k * grid.pitch_x, dx), gy + dy),
                             (gx + dx, gy + dy + math.copysign(k * grid.pitch_y, dy))]
                    for vx, vy in walks:
                        if not _site_ok(vx, vy, avoid_soft):
                            continue
                        # the elbow: onto the lane at 45 degrees
                        ex_, ey_ = eight_ways.turn_of((gx, gy), (vx, vy))[0]
                        if _seg_conflict(p.net_id, gx, gy, ex_, ey_, ctx):
                            continue
                        if _seg_conflict(p.net_id, ex_, ey_, vx, vy, ctx):
                            continue
                        via_ex = occ.disk_cells(vx, vy, via_keep)
                        if not occ.seg_clear(top_idx, (gx, gy), (ex_, ey_),
                                             exempt=pad_ex | via_ex, net_id=p.net_id):
                            continue
                        lane_ex = _lane_pad_exempt(ex_, ey_, vx, vy)
                        if not occ.seg_clear(top_idx, (ex_, ey_), (vx, vy),
                                             exempt=pad_ex | via_ex | lane_ex, net_id=p.net_id):
                            continue
                        return (vx, vy), eight_ways.corners([(gx, gy), (ex_, ey_), (vx, vy)])
        return None

    def _reserve_dogbone(p, site, path=None, via=None):
        # `via` (size, drill): a planned drop's own, a finer fab rung's than
        # the call's (_dogbone_site_valid)
        vx, vy = site
        vs, vd = via or (via_size, via_drill)
        keep = vs / 2 + track_width / 2 + clearance + margin
        occ.block_all(vx, vy, keep)
        reserved_sites.append((vx, vy, vs / 2.0,
                               (vd or 0.0) / 2.0, p.net_id))
        carve_disks.append((vx, vy, keep, None, p.net_id))
        # Reserve the pad->via stub corridor too: it is emitted only when the
        # ball finally escapes, but a route committed in between must not
        # claim it (the cells sit outside every other ball's home disk, so
        # blocking is authoritative; the owner is exempt via home_of).
        pts = path or [(p.global_x, p.global_y), (vx, vy)]
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            occ.block_segment(top_idx, (ax, ay), (bx, by), trk_keep)
            exact_segs.append((ax, ay, bx, by,
                               track_width / 2.0, p.net_id, top_idx))
        db_site[id(p)] = site
        db_path[id(p)] = pts


    def _dogbone_site_valid(p, site, edge_ok=False, via=None):
        """A CALLER-chosen dog-bone gap site for p (a planned move), checked
        exactly as _choose_dogbone_site checks its own k=0 candidates: a
        legal via site clear of every registered copper and reservation,
        and a clear pad->site stub on the top layer. Returns (site, stub
        polyline) or None. `edge_ok`: a gap half a pitch off the array's
        edge too (a plane ball's planned drop: the via is its end). `via`
        (size, drill): the via checked there, a planned drop's own where its
        plan found the call's too big for the site (a finer rung of the fab
        ladder: awx joint_escape's drops); the call's by default."""
        gx, gy = p.global_x, p.global_y
        vx, vy = site
        hx, hy = grid.pitch_x / 2.0, grid.pitch_y / 2.0
        vs, vd = via or (via_size, via_drill)
        keep = vs / 2 + track_width / 2 + clearance + margin
        if math.hypot(vx - gx, vy - gy) > 1.2 * math.hypot(hx, hy):
            return None                      # not an adjacent gap of this ball
        # strictly an INTER-ball gap: a site on the boundary line leaves a
        # run of a few microns from the via to the exit, no tooth at all
        if not edge_ok and not (grid.min_x + hx * 0.5 < vx < grid.max_x - hx * 0.5
                                and grid.min_y + hy * 0.5 < vy < grid.max_y - hy * 0.5):
            return None
        ctx = _via_ctx(p.net_id, gx, gy, extra=max(hx, hy))
        if locked_smd_pads and not via_site_ok(vx, vy, vs / 2.0):
            return None
        if _via_site_conflict(vx, vy, p.net_id, ctx, vr=vs / 2.0, vdr=(vd or 0.0) / 2.0) is not None:
            return None
        pad_ex = occ.disk_cells(gx, gy, max(pad_keep, via_keep))
        way = _stub_way(p, vx, vy, ctx, pad_ex | occ.disk_cells(vx, vy, keep))
        return None if way is None else ((vx, vy), way)

    def _shared_stub_valid(p, site):
        """A planned drop's stub to a gap site where a via of p's OWN net
        already stands (the joint escape's SHARED drop: two or more plane
        balls round one barrel): the stub checked as _dogbone_site_valid
        checks one, the via's own disk exempted on the raster. Returns the
        stub polyline or None."""
        gx, gy = p.global_x, p.global_y
        vx, vy = site
        hx, hy = grid.pitch_x / 2.0, grid.pitch_y / 2.0
        if math.hypot(vx - gx, vy - gy) > 1.2 * math.hypot(hx, hy):
            return None
        ctx = _via_ctx(p.net_id, gx, gy, extra=max(hx, hy))
        return _stub_way(p, vx, vy, ctx, occ.disk_cells(gx, gy, max(pad_keep, via_keep))
                         | occ.disk_cells(vx, vy, via_keep))

    def _dogbone_path_valid(p, site, path):
        """A CALLER-chosen dog-bone site reached by a WALKED stub (#622, the
        human's DU1: a short surface run from the ball to the diagonal
        elbow, then along the inter-row or inter-column lane -- a band's
        edge line, or a row gap -- to a free via site up to a few pitches
        away; the engine's own lane-walk chooser, #652, with the site
        chosen by the plan). `path` is [(ball), (elbow), (site)]; each leg
        is checked as the chooser checks its k >= 1 candidates: a legal via
        site clear of every registered copper and reservation, both legs
        clear by the exact registries and on the raster with the flanking
        own-footprint pads exempted. Returns (site, stub polyline) or None."""
        gx, gy = p.global_x, p.global_y
        vx, vy = site
        hx, hy = grid.pitch_x / 2.0, grid.pitch_y / 2.0
        pts = [(gx, gy)] + [tuple(q) for q in path[1:]]
        if len(pts) < 2 or math.hypot(pts[-1][0] - vx, pts[-1][1] - vy) > 1e-6:
            return None
        if not (grid.min_x - 1e-6 <= vx <= grid.max_x + 1e-6
                and grid.min_y - 1e-6 <= vy <= grid.max_y + 1e-6):
            return None
        span = max(math.hypot(q[0] - gx, q[1] - gy) for q in pts)
        ctx = _via_ctx(p.net_id, gx, gy, extra=span + max(hx, hy))
        if locked_smd_pads and not via_site_ok(vx, vy, via_size / 2.0):
            return None
        if _via_site_conflict(vx, vy, p.net_id, ctx) is not None:
            return None
        pad_ex = occ.disk_cells(gx, gy, max(pad_keep, via_keep))
        via_ex = occ.disk_cells(vx, vy, via_keep)
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            if _seg_conflict(p.net_id, ax, ay, bx, by, ctx):
                return None
            lane_ex = set()
            for p2 in footprint.pads:
                if _pt_seg_d(p2.global_x, p2.global_y, ax, ay, bx, by) \
                        < max(grid.pitch_x, grid.pitch_y) * 0.55:
                    lane_ex |= occ.disk_cells(p2.global_x, p2.global_y, pad_keep)
            if not occ.seg_clear(top_idx, (ax, ay), (bx, by),
                                 exempt=pad_ex | via_ex | lane_ex, net_id=p.net_id):
                return None
        return (vx, vy), pts

    # Plan-follow, part 0 (the joint escape): the planned plane-ball DROPS
    # (kind 'drop': a stub and a via in a diagonal inter-ball gap, or a via
    # in the pad -- the drop pass's own two commits, at the plan's site),
    # laid before anything else: the plan chose them together with the
    # escapes, and laid after the signals the drop pass found their gaps
    # taken (zynq U1: the power rails' escapes left 30 of 98 plane balls
    # without a drop, 3 with no escapes at all). A drop that does not
    # validate leaves its ball to the drop pass, which skips every ball
    # already carrying its net's copper.
    _drop_balls = sorted((p for p in plane_pads if joint and (_move_of(p) or {}).get('kind') == 'drop'),
                         key=depth, reverse=True)
    _drop_laid = set()          # id() of the planned plane balls part 0 dropped (a plane strap's partner, part 3)
    if _drop_balls:
        _nd = {'gap': 0, 'in_pad': 0, 'shared': 0, 'fine': 0}
        _left = []
        _gap_via = []       # (net id, site) of each gap via this part laid
        for p in _drop_balls:
            _dmv = _move_of(p)
            gx, gy = p.global_x, p.global_y
            if not _dmv.get('inpad'):
                # a SHARED drop: the plan put this ball's drop at a gap site
                # where a ball of its net already dropped -- its stub to that
                # one barrel, no via of its own. (Within a micron: one gap
                # computed from two of its balls differs by the array's own
                # pitch error, zynq U5's 0.8001 mm balls by 0.1 um)
                _sv = next((_s for _n, _s in _gap_via if _n == p.net_id
                            and math.hypot(_s[0] - _dmv['site'][0], _s[1] - _dmv['site'][1]) < 1e-3), None)
                if _sv is not None:
                    _dbp = _shared_stub_valid(p, _sv)
                    if _dbp is not None:
                        for (_ax, _ay), (_bx, _by) in zip(_dbp, _dbp[1:]):
                            occ.block_segment(top_idx, (_ax, _ay), (_bx, _by), trk_keep)
                            exact_segs.append((_ax, _ay, _bx, _by, track_width / 2.0, p.net_id, top_idx))
                            tracks.append({'start': (_ax, _ay), 'end': (_bx, _by), 'width': track_width,
                                           'layer': layers[top_idx], 'net_id': p.net_id})
                        for t in [t for t in reserved_sites
                                  if t[4] == p.net_id and abs(t[0] - gx) < 1e-6 and abs(t[1] - gy) < 1e-6]:
                            reserved_sites.remove(t)
                        _nd['shared'] += 1
                        _drop_laid.add(id(p))
                        continue
            # the ball's centre tap reservation is what the drop replaces (as
            # in the drop pass): voided, restored if the drop cannot be laid
            _own = [t for t in reserved_sites
                    if t[4] == p.net_id and abs(t[0] - gx) < 1e-6 and abs(t[1] - gy) < 1e-6]
            for t in _own:
                reserved_sites.remove(t)
            if not _dmv.get('inpad'):
                # (the plan's own via where it found the call's too big for
                # the site: a finer rung of the fab ladder, disclosed)
                _dv = tuple(_dmv['via']) if _dmv.get('via') else None
                _ok = _dogbone_site_valid(p, tuple(_dmv['site']), edge_ok=True, via=_dv)
                if _ok is not None:
                    _site, _dbp = _ok
                    _reserve_dogbone(p, _site, _dbp, via=_dv)
                    for (_ax, _ay), (_bx, _by) in zip(_dbp, _dbp[1:]):
                        tracks.append({'start': (_ax, _ay), 'end': (_bx, _by), 'width': track_width,
                                       'layer': layers[top_idx], 'net_id': p.net_id})
                    _vs, _vd = _dv or (via_size, via_drill)
                    vias_to_add.append({'x': _site[0], 'y': _site[1], 'size': _vs, 'drill': _vd,
                                        'layers': list(THROUGH_VIA_LAYERS), 'net_id': p.net_id})
                    if _dv:
                        from fab_tiers import note_narrowing
                        note_narrowing(p.net_id, 'via_diameter', via_size, _vs, 'planned plane drop')
                        _nd['fine'] += 1
                    _gap_via.append((p.net_id, _site))
                    _nd['gap'] += 1
                    _drop_laid.add(id(p))
                    continue
            else:
                cs, cd, ckeep = via_for_pad(p)
                _ok = (not no_via_in_pad
                       and not (locked_smd_pads and not via_site_ok(gx, gy, cs / 2.0))
                       and _via_site_conflict(gx, gy, p.net_id, _via_ctx(p.net_id, gx, gy),
                                              vr=cs / 2.0, vdr=cd / 2.0) is None)
                if _ok:
                    occ.block_all(gx, gy, ckeep)
                    exact_vias.append((gx, gy, cs / 2.0, cd / 2.0, p.net_id))
                    vias_to_add.append({'x': gx, 'y': gy, 'size': cs, 'drill': cd,
                                        'layers': list(THROUGH_VIA_LAYERS), 'net_id': p.net_id})
                    _nd['in_pad'] += 1
                    _drop_laid.add(id(p))
                    continue
            reserved_sites.extend(_own)
            _left.append(p)
        if verbose:
            print(f"  Plan drops: {_nd['gap'] + _nd['in_pad'] + _nd['shared']}/{len(_drop_balls)} laid "
                  f"({_nd['gap']} gap" + (f" ({_nd['fine']} at a finer fab rung's via)" if _nd['fine'] else '')
                  + f", {_nd['in_pad']} in pad"
                  + (f", {_nd['shared']} sharing a gap via" if _nd['shared'] else '') + ")"
                  + (f"; {len(_left)} left to the drop pass: "
                     + ', '.join(f"{_sn(q.net_name)} {q.pad_number}" for q in _left) if _left else ''))

    # Plan-follow, part 1 (planned FULL moves, see _move_of): these balls
    # leave the generic phases -- Phase A would lay a surface escape for a
    # ball the plan wants on the back layer, and Phase B would reserve a
    # via-in-pad for one the plan wants on the surface. Their via sites are
    # reserved NOW, before any surface track can run under a pad that must
    # take a via; the routing is part 2, before Phase D -- in the joint
    # escape before every generic phase. The joint escape's planned STRAPS
    # (kind 'strap': the ball joined to an adjacent ball of its own net, so
    # a multi-ball net's balls share one escape) are not escapes; they are
    # laid after part 2, as part 3.
    _strap_balls = [p for p in single_pads if joint and (_move_of(p) or {}).get('kind') == 'strap']
    _planned = [p for p in single_pads
                if _move_of(p) is not None and not (joint and _move_of(p).get('kind') == 'strap')]
    _plan_rep = {}
    _plan_laid = set()          # id() of the planned balls part 2 escaped
    if _planned or _strap_balls:
        single_pads = [p for p in single_pads if _move_of(p) is None]
        for p in sorted(_planned, key=depth, reverse=True):
            mv = _move_of(p)
            miss = []
            kind = mv.get('kind')
            if kind == 'dogbone' and mv.get('site'):
                ok = None
                if mv.get('path'):
                    ok = _dogbone_path_valid(p, tuple(mv['site']), mv['path'])
                if ok is None:
                    # a site on the array's boundary line is refused where the
                    # via is the escape's own exit (no tooth), not where the
                    # planned run leaves it for an exit a pitch or more away --
                    # back through the array to another face: the tooth is
                    # there, and the plan proved the site. Refused, the via
                    # went to the engine's own gap, between another bus's
                    # pair lanes, and the run was lost
                    _ex = mv.get('exit')
                    ok = _dogbone_site_valid(
                        p, tuple(mv['site']),
                        edge_ok=_ex is not None and math.hypot(
                            _ex[0] - mv['site'][0], _ex[1] - mv['site'][1]) > pitch)
                if ok is not None:
                    _reserve_dogbone(p, ok[0], ok[1])
                else:
                    picked = _choose_dogbone_site(p)
                    if picked is not None:
                        _reserve_dogbone(p, picked[0], picked[1])
                        miss.append('site')
                    else:
                        _reserve_via_site(p)
                        miss.append('kind')
            elif kind == 'dogbone':
                picked = _choose_dogbone_site(p)
                if picked is not None:
                    _reserve_dogbone(p, picked[0], picked[1])
                else:
                    _reserve_via_site(p)
                    miss.append('kind')
            elif kind == 'via_in_pad':
                _reserve_via_site(p)
            _plan_rep[id(p)] = {'pad': p, 'asked': mv, 'reserve_miss': miss}

    def _generic_phases():
        """Phases A, B and C2 over the balls the plan does not cover (all of
        them, with no plan): the surface escapes, the via reservations, the
        inner coupled pairs. Returns the balls left for Phase D (inner_pads).
        Before plan-follow part 2, or -- the joint escape -- after part 3."""
        nonlocal n_fcu, n_coupled
        # Phase A: via-less escapes on the BGA layer, OUTSIDE-IN (#424): peel the
        # onion -- ring 1 escapes straight out claiming minimal rim, ring 2
        # threads between those stubs, and so on as deep as the surface allows.
        # Outside-in ordering means a deep ball can never strand a shallow one,
        # which is what makes trying EVERY ball (outer_rings default now
        # unlimited) safe; each failure simply falls through to the inner
        # (via-in-pad) phase, which keeps its deepest-first order. Fewer
        # under-package barrels measured directly as completion on ottercast
        # (via-in-pad 14 -> 11 final issues with only ~20 barrels).
        # (Paired balls are handled coupled below.)
        inner_pads = list(single_pads)
        if nl > 1:
            inner_pads = []
            _order = sorted(single_pads, key=lambda p: (p.net_id not in _prio, depth(p)))
            for _si, p in enumerate(_order):
                if cancel_check and cancel_check():    # #621
                    # Untried balls are NOT pushed into inner_pads: they were never
                    # attempted, so they must not reach the failure ledger either.
                    break
                if depth(p) > outer_depth:
                    inner_pads.append(p)
                    continue
                _prog(_si + 1, len(_order), f"top-layer escape {p.net_name}")
                sx, sy = occ.cell(p.global_x, p.global_y)
                home = home_of(p)
                carve = _carve_foreign([(p.global_x, p.global_y)], home, {p.net_id},
                                       stubs=_home_stubs(p))
                _side = _side_of(p)
                path = None
                if _side:
                    path = astar(sx, sy, home, _lays(p, {top_idx}), allow_via=False,
                                 net_id=p.net_id, carve=carve, side=_side)
                    if path is None:
                        _hint_missed.append(p.net_name)
                if path is None:
                    path = astar(sx, sy, home, _lays(p, {top_idx}), allow_via=False,
                                 net_id=p.net_id, carve=carve)
                if path is not None:
                    commit(p, path, carve)
                    n_fcu += 1
                else:
                    inner_pads.append(p)

        # Phase B: reserve EVERY via-in-pad keepout BEFORE routing any inner track -
        # the inner single balls AND both balls of every pair that still needs an
        # inner (via) escape. Otherwise a track running under pad P (placed before
        # P's via) and P's later via collide (via-segment short). Pairs that already
        # escaped via-less on top are NOT reserved, so deeper inner runs stay open
        # beneath them.
        if dogbone:
            # Deepest-first so interior balls claim their toward-exit gaps before
            # shallower neighbours take them (adjacent balls share gap sites).
            db_all = list(inner_pads)
            for _base, pp, nn in remaining_pairs:
                db_all.extend((pp, nn))
            db_all.sort(key=depth, reverse=True)
            n_db = 0
            for p in db_all:
                picked = _choose_dogbone_site(p)
                if picked is not None:
                    site, _dbp = picked
                    _reserve_dogbone(p, site, _dbp)
                    n_db += 1
                elif not no_via_in_pad:
                    _reserve_via_site(p)   # classic via-in-pad fallback
                # #581 (no_via_in_pad): no centre reservation -- the classic
                # escape below may still place an OFF-pad via (gated by _via_ok),
                # else the ball fails honestly.
            if verbose:
                print(f"  Dog-bone: {n_db}/{len(db_all)} inner balls got a gap "
                      f"via site ({len(db_all) - n_db} "
                      f"{'off-pad-or-fail (#581)' if no_via_in_pad else 'via-in-pad'}"
                      f" fallback)")
        else:
            for p in inner_pads:
                _reserve_via_site(p)
            for _base, pp, nn in remaining_pairs:
                _reserve_via_site(pp)
                _reserve_via_site(nn)

        # Phase C2: escape the remaining pairs coupled on an inner layer (via-in-pad),
        # deepest-first so the interior claims the scarce central space. A pair that
        # still won't fit a coupled corridor falls back to single-ended (its vias are
        # already reserved, so it just joins the inner single balls).
        remaining_pairs.sort(key=lambda t: (t[1].net_id in _prio, depth(t[1]) + depth(t[2])), reverse=True)
        inner_cands = [(L, True) for L in range(nl) if L != top_idx]
        for _ci, (base, pp, nn) in enumerate(remaining_pairs):
            if cancel_check and cancel_check():    # #621
                break
            _prog(_ci + 1, len(remaining_pairs), f"inner coupled pair {base}")
            _ic = [(L, v) for L, v in inner_cands if _lays(pp, {L}) and _lays(nn, {L})]
            if (try_coupled(pp, nn, _ic)
                    or try_coupled_endon(pp, nn, _ic)):
                n_coupled += 1
            else:
                inner_pads.extend((pp, nn))
                coupled_fail.append(base)
        return inner_pads

    if not joint:
        inner_pads = _generic_phases()

    def commit_dogbone(p, site, path, carve=None):
        """Emit the dog-bone stub + gap via + single-layer run (#128). The
        stub corridor was stamped at reservation time; here its copper and
        the via are actually emitted."""
        nonlocal nvia, n_db_esc
        vx, vy = site
        home = home_of(p)
        li = path[0][2]
        cells = [(ix, iy) for (ix, iy, _L) in path]
        clear = _clear_on(li, _eff_exempt(home, carve, li), p.net_id)
        pts = _run_points(cells, clear)
        snap_exit_end(pts, clear)
        pts = _started_at((vx, vy), pts)            # exactly at the via
        # Stamp the emitted polyline, home cells included (#505) -- see commit().
        for a, b in zip(pts, pts[1:]):
            occ.block_segment(li, a, b, trk_keep)
            tracks.append({'start': a, 'end': b, 'width': track_width,
                           'layer': layers[li], 'net_id': p.net_id})
        # Emit the pad->via stub along the RESERVED polyline (#652): a lane-
        # walked site is up to lane_max gaps away, and the straight hypotenuse
        # would cut across the ball rows the elbow+lane path was chosen to
        # clear (mez_rx: 23 stubs grazing every pad in between).
        stub_pts = db_path.get(id(p)) or [(p.global_x, p.global_y), (vx, vy)]
        for a, b in zip(stub_pts, stub_pts[1:]):
            tracks.append({'start': a, 'end': b, 'width': track_width,
                           'layer': layers[top_idx], 'net_id': p.net_id})
        occ.block_all(vx, vy, via_keep)
        vias_to_add.append({'x': vx, 'y': vy, 'size': via_size,
                            'drill': via_drill,
                            'layers': list(THROUGH_VIA_LAYERS),
                            'net_id': p.net_id})
        nvia += 1
        n_db_esc += 1

    def _make_via_ok(p):
        """The inner-phase via gate for ball p (via-in-pad centre checked
        against real copper, off-centre sites against the registry, #581
        off-pad rule, locked-SMD rule) -- shared with the plan-follow phase."""
        _cs, _cd = clamp_via_to_pad(via_size, via_drill, p, floors)[:2]
        _ctx = _via_ctx(p.net_id, p.global_x, p.global_y)
        _memo = {}

        def _via_ok(x, y, at_center, _cs=_cs, _cd=_cd, _nid=p.net_id,
                    _c=_ctx, _m=_memo, _p=p):
            if at_center:
                # judged where commit() puts it: the centre-cell via is emitted
                # at the exact pad centre, and the cell's lattice node can be a
                # whole cell away (a ball a tenth of a micron below a node
                # truncates to the node below: zynq_ad9364 U1, 381 of 400
                # balls, 25 um low -- the via judged there refused 27 balls
                # whose real centre site was clear)
                x, y = _p.global_x, _p.global_y
            if no_via_in_pad:
                # #581: no via may overlap its own pad -- centre is out, and an
                # off-centre via must clear the pad copper (circumscribed
                # radius; exact for circular balls).
                if at_center:
                    return False
                _pr = math.hypot(_p.size_x, _p.size_y) / 2.0
                if math.hypot(x - _p.global_x, y - _p.global_y) \
                        < _pr + via_size / 2.0:
                    return False
            if locked_smd_pads and not via_site_ok(
                    x, y, (_cs if at_center else via_size) / 2.0):
                return False
            if at_center:
                # The centre's mutual-reservation contract (Phase B) only
                # covers RESERVATIONS -- #567: a neighbour's COMMITTED escape
                # run can lawfully pass within (clamped ring + clearance) of
                # this pad centre (an earlier pass or an equal-depth sort tie
                # routes it first; the SMD pad blocks only its own layer), and
                # the old blanket True dropped the via straight through that
                # copper. Check the pad-CLAMPED ring/drill against REAL copper
                # (board incl. materialized earlier-pass results, this run's
                # tracks/vias, pads) and skip only the resv list -- the
                # contract's actual domain. Vetoed centres fall to the checked
                # off-centre search or fail the ball honestly to the router.
                key = ('c', round(x, 6), round(y, 6))
                ok = _m.get(key)
                if ok is None:
                    _why = _via_site_conflict(x, y, _nid, _c, vr=_cs / 2.0,
                                              vdr=(_cd or 0.0) / 2.0,
                                              skip_resv=True)
                    ok = _why is None
                    # #618 asks for a policy on via-in-pad sites the
                    # hole-to-hole floor refuses -- skip, warn, or fail. This
                    # is the WARN answer. Counted on the cache MISS so each
                    # distinct site counts once. It changes no decision; it
                    # makes one visible that the operator could not see.
                    if _why is not None and _why.startswith('drill hole'):
                        h2h_stats['sites'] += 1
                    _m[key] = ok
                return ok
            key = (round(x, 6), round(y, 6))
            ok = _m.get(key)
            if ok is None:
                ok = _via_site_conflict(x, y, _nid, _c) is None
                _m[key] = ok
            return ok

        return _via_ok

    def _follow_plan():
        """Plan-follow, part 2: lay every planned ball to the most of its
        planned move that can be achieved OVERALL. Exact moves first
        (deepest first, the engine's proven claim order); a ball whose exact
        move is blocked by earlier same-call escapes negotiates -- the
        blockers are found by routing the move on the pre-commit occupancy,
        ripped, the ball laid exactly, the blockers re-laid -- and the new
        state is kept only if the count of balls that landed as asked rises
        (escaped balls first, then exact, then face+layer, then face, then
        fewer vias); what is still short degrades along the least damaging
        dimension: gap, then layer/kind, then face. Every ball's outcome is
        reported per dimension."""
        nonlocal nvia, failed
        L_idx = {name: i for i, name in enumerate(layers)}
        by_id = {id(p): p for p in _planned}
        NEG_MAX_BLOCKERS = 3
        NEG_MAX_TRIES = 16
        # STRICT plan-follow (a 'strict' key on any planned move, 2026-09-11):
        # the plan's berths are the planner's to choose, so (a) a
        # negotiation is kept only when the count of balls laid EXACTLY
        # rises -- the lexicographic score used to accept a trade that
        # swapped one exact berth for another while a secondary count rose
        # (K41: SA6 exact for SA12 walked 1.6 mm, SA11 for SA15, SCS1 for
        # SODT0), and the caller then banned the ripped net's move as if
        # the plan were infeasible; (b) the degrade ladder stops at level 2
        # -- a ball with no berth on its asked FACE is left unescaped and
        # reported, for the planner to re-plan against the laid copper,
        # instead of being dumped on another face where it takes a gap the
        # plan gave to someone else.
        strict = any(bool(_move_of(p).get('strict')) for p in _planned)
        max_level = 2 if strict else 3
        # EXACT ONLY (an 'exact_only' key on any planned move): the ladder stops at level 0 -- a ball the plan's own move
        # cannot be laid for is left unescaped, its caller keeping the copper it had, rather than laid some other way
        # nobody planned (a bus's source realize under its ends model: one tooth laid a gap off threw away a board of
        # 44 exact ones)
        if any(bool(_move_of(p).get('exact_only')) for p in _planned):
            max_level = 0

        def goal_cell(mv):
            """The boundary cell at the asked gap, or None when the asked
            gap lies outside the ball window (a planner's 'gap' beyond the
            outer row or column): clamping it onto a ball line laid the
            escape somewhere the plan never asked for."""
            if mv.get('exit') is None:
                return None            # a face-only ask: no gap of its own
            gx, gy = occ.cell(*mv['exit'])
            face = mv['face']
            if face in ('right', 'left'):
                if not (by0 <= gy <= by1):
                    return None
                return (bx1 + 1 if face == 'right' else bx0 - 1, gy)
            if not (bx0 <= gx <= bx1):
                return None
            return (gx, by1 + 1 if face == 'down' else by0 - 1)

        def face_of_cell(c):
            if c[0] > bx1:
                return 'right'
            if c[0] < bx0:
                return 'left'
            if c[1] > by1:
                return 'down'
            return 'up'

        GAP_WALK = 6

        def gap_goals(mv):
            """Goal cells for the asked gap's neighbours, nearest first
            (+-1, +-2, ... pitches along the face), inside the window."""
            g = goal_cell(mv)
            if g is None:
                return []
            ax = 1 if mv['face'] in ('left', 'right') else 0
            step = (grid.pitch_y if ax else grid.pitch_x) / res
            lo, hi = (by0, by1) if ax else (bx0, bx1)
            out = []
            for k in range(1, GAP_WALK + 1):
                for sgn in (-1, 1):
                    c = int(round(g[ax] + sgn * k * step))
                    if lo <= c <= hi:
                        out.append((g[0], c) if ax else (c, g[1]))
            return out

        def exact_lane(p, mv):
            """The plan's move laid on ITS OWN LEGS (EXACT_LANE, 2026-09-10):
            each leg checked against the exact registries and the raster
            with the ball's own pad, its via site and the flanking
            own-footprint pads exempted (as _dogbone_path_valid checks a
            walked stub), then rasterised into the cell path commit()
            consumes. None when a leg is blocked -- the ladder then runs as
            before. Level 0's search reaches the asked EXIT by any cells,
            and a stub it audited exact ran four rows down the neighbouring
            gap (K35 SA6), taking the lane two other asks held."""
            legs = mv.get('legs')
            if not legs:
                return None
            kind = mv.get('kind', 'surface')
            # `home` is the ball's own EXEMPTION CELL SET (home_of returns
            # cells, not a layer). `home_li` is the ball's LAYER INDEX, in
            # the same space as L_idx/commit. They were the same name
            # (2026-09-17 review): `home` was used for both, so
            # `li == home` compared an int against a set and was ALWAYS
            # FALSE -- the exact-registry check below never ran on the
            # ball's own layer, leaving only occ.seg_clear, whose
            # exemptions blank the very disks around the pad that
            # _seg_conflict exists to cover (#393). And a set reaching
            # commit() as a layer reads as a layer CHANGE against the
            # next cell's int, so a 'surface' lane could emit a full-span
            # via at the ball and leave the first run a single cell --
            # a spurious via plus an open stub.
            home = home_of(p)
            home_li = top_idx
            gx, gy = p.global_x, p.global_y
            site = db_site.get(id(p))
            goal = goal_cell(mv)
            if goal is None:
                return None
            gxy = occ.xy(*goal)
            span = max(math.hypot(b[0] - gx, b[1] - gy) for (_a, b, _L) in legs)
            ctx = _via_ctx(p.net_id, gx, gy, extra=span + max(grid.pitch_x, grid.pitch_y))
            pad_ex = set(occ.disk_cells(gx, gy, max(pad_keep, via_keep)))
            if site is not None:
                pad_ex |= occ.disk_cells(site[0], site[1], via_keep)
            # the legs the engine still has to lay: a surface stub whole; a
            # dog-bone's run from its (reserved, stamped) site; a via-in-pad's
            # run from the ball
            run_L = mv.get('layer')
            if kind == 'surface':
                lay = [(a, b, L) for (a, b, L) in legs]
            elif kind == 'dogbone':
                # the run only, on the plan's run layer, from the reserved
                # site (a via'd ball is HOMED to its run layer, so 'not the
                # home layer' kept the stub leg and commit_dogbone, which
                # takes the run's layer from the first cell, laid the run on
                # the ball's layer -- seven B runs on F at K35, banned every
                # pass)
                if site is None:
                    return None
                lay = [(a, b, L) for (a, b, L) in legs if L == run_L]
                if not lay:
                    return None
                lay[0] = ((site[0], site[1]), lay[0][1], lay[0][2])
            else:
                lay = [(a, b, L) for (a, b, L) in legs if L == run_L] or list(legs)
            lay = [(a, b, L) for (a, b, L) in lay if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6]
            if not lay:
                return None
            # the last leg ends at the window's boundary cell
            a_, b_, L_ = lay[-1]
            lay[-1] = (a_, gxy, L_)
            cells = []
            for (a, b, Lname) in lay:
                li = L_idx.get(Lname)
                if li is None:
                    return None
                if li == home_li and _seg_conflict(p.net_id, a[0], a[1], b[0], b[1], ctx):
                    return None
                lane_ex = set()
                for p2 in footprint.pads:
                    if _pt_seg_d(p2.global_x, p2.global_y, a[0], a[1], b[0], b[1]) \
                            < max(grid.pitch_x, grid.pitch_y) * 0.55:
                        lane_ex |= occ.disk_cells(p2.global_x, p2.global_y, pad_keep)
                if not occ.seg_clear(li, a, b, exempt=pad_ex | lane_ex, net_id=p.net_id):
                    if os.environ.get('EXACT_LANE_DEBUG'):
                        # the first blocked stretch along the leg
                        nn = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (res * 2)) + 1)
                        where = None
                        for k in range(nn):
                            q0 = (a[0] + (b[0] - a[0]) * k / nn, a[1] + (b[1] - a[1]) * k / nn)
                            q1 = (a[0] + (b[0] - a[0]) * (k + 1) / nn, a[1] + (b[1] - a[1]) * (k + 1) / nn)
                            if not occ.seg_clear(li, q0, q1, exempt=pad_ex | lane_ex):
                                where = q0
                                break
                        probe = ''
                        if where is not None:
                            q1 = (where[0] + (b[0] - a[0]) / nn, where[1] + (b[1] - a[1]) / nn)
                            probe = (f'; clear with no exemption {occ.seg_clear(li, where, q1)},'
                                     f' pad disk only {occ.seg_clear(li, where, q1, exempt=pad_ex)},'
                                     f' lane disks only {occ.seg_clear(li, where, q1, exempt=lane_ex)},'
                                     f' cell {occ.cell(*where)} grid {occ.grid[li][occ.cell(*where)[1] * occ.nx + occ.cell(*where)[0]] if hasattr(occ, "nx") else "?"}')
                        near = ''
                        if where is not None:
                            wx, wy = where
                            tt = [(t['net_id'], t['layer'], tuple(round(v, 2) for v in t['start']), tuple(round(v, 2) for v in t['end']))
                                  for t in tracks if _pt_seg_d(wx, wy, t['start'][0], t['start'][1], t['end'][0], t['end'][1]) < 0.4]
                            vv = [(v['net_id'], round(v['x'], 2), round(v['y'], 2)) for v in vias_to_add
                                  if math.hypot(v['x'] - wx, v['y'] - wy) < 0.6]
                            near = f'; committed near: tracks {tt[:4]} vias {vv[:4]}'
                        print(f'    exact-lane {p.net_id} {kind}: leg {a}->{b} on {Lname} BLOCKED on the raster'
                              f' at {tuple(round(v, 3) for v in where) if where else "?"}' + probe + near)
                    return None
                n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (res * 0.5)) + 1)
                for k in range(n + 1):
                    t = k / n
                    c = occ.cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
                    if not cells or cells[-1][:2] != c or cells[-1][2] != li:
                        cells.append((c[0], c[1], li))
            if not cells:
                return None
            sx, sy = occ.cell(gx, gy)
            if kind == 'surface':
                path = ([(sx, sy, home_li)] if cells[0][:2] != (sx, sy) else []) + cells
                mode = 'surface'
            elif kind == 'dogbone':
                path, mode = cells, 'dogbone'
            else:
                first = cells[0][2]
                path = [(sx, sy, home_li), (sx, sy, first)] + [c for c in cells if c[:2] != (sx, sy)]
                mode = 'via_in_pad'
            carve = _carve_foreign(db_path.get(id(p)) or [(gx, gy)] + ([site] if site else []),
                                   home, {p.net_id}, stubs=_home_stubs(p))
            if os.environ.get('EXACT_LANE_DEBUG'):
                print(f'    exact-lane {p.net_id} {kind}: LAID {len(lay)} leg(s) {[(a, b, L) for (a, b, L) in lay]}')
            return mode, path, carve

        def attempt(p, mv, level, goal_override=None, reach=None):
            """(mode, path, carve) for the ladder level: 0 exact (face, gap,
            layer, kind); 1 same face and layer at the NEAREST free gap, then
            any gap; 2 same face, the other layer/kind; 3 any face. None
            when nothing routes.

            The level-1 walk tries the asked gap's neighbours nearest first,
            a full search each; a gap that cannot be reached exhausts the
            whole reachable region, and every later unreachable gap used to
            exhaust it again (K41: 500 of 1,174 searches, 105 of 179 s,
            2026-09-06 profile). One failed search now records what the
            region can reach (astar's reach_out, per search configuration in
            `reach`) and the later gaps outside it are skipped -- the same
            walk order, the same first success, the same path."""
            if level == 0 and goal_override is None and mv.get('legs'):
                r = exact_lane(p, mv)
                if r is not None:
                    return r
            if level == 1 and goal_override is None:
                reach = {}
                for gc in gap_goals(mv):
                    r = attempt(p, mv, 1, goal_override=gc, reach=reach)
                    if r[1] is not None:
                        return r
            face, kind = mv['face'], mv.get('kind', 'surface')
            lay = L_idx.get(mv.get('layer'), top_idx)
            sx, sy = occ.cell(p.global_x, p.global_y)
            home = home_of(p)
            site = db_site.get(id(p))
            anchors = [(p.global_x, p.global_y)] + ([site] if site else [])
            carve = _carve_foreign(db_path.get(id(p)) or anchors, home, {p.net_id},
                                   stubs=_home_stubs(p))
            goal = goal_cell(mv) if level == 0 else goal_override
            if level == 0 and goal is None:
                return None, None, None      # the asked gap is not in the window
            side = face if level < 3 else None

            def search(key, *a, **kw):
                # one goal search; with a walk's `reach` record, a goal the
                # same configuration already proved unreachable is refused
                # without a search, and a failure records the reach
                if reach is None or goal is None:
                    return astar(*a, goal=goal, **kw)
                known = reach.get(key)
                if known is not None and goal not in known:
                    return None
                out = set()
                pth = astar(*a, goal=goal, reach_out=out, **kw)
                if pth is None:
                    reach[key] = out
                return pth

            def surface():
                return search(('surface',), sx, sy, home, _lays(p, {top_idx}), allow_via=False,
                              net_id=p.net_id, carve=carve, side=side)

            def inpad(lset):
                return search(('inpad', frozenset(lset)), sx, sy, home, set(lset),
                              allow_via=True, via_ok=_make_via_ok(p), net_id=p.net_id,
                              carve=carve, side=side)

            def dog(lset):
                if site is None:
                    return None
                vsx, vsy = occ.cell(*site)
                for L in sorted(lset):
                    pth = search(('dog', L), vsx, vsy, home, {L}, allow_via=False,
                                 net_id=p.net_id, carve=carve, start_layer=L,
                                 side=side)
                    if pth is not None:
                        return pth
                return None
            _inner = _lays(p, inner_layers)
            asked = {lay} & _inner if lay in inner_layers else set()
            other = _inner - asked
            if level <= 1:
                if kind == 'surface':
                    order = [('surface', surface)]
                elif kind == 'dogbone' and site is not None:
                    order = [('dogbone', lambda: dog(asked or _inner))]
                else:
                    order = [('via_in_pad', lambda: inpad(asked or _inner))]
            elif level == 2:
                if kind == 'surface':
                    order = [('via_in_pad', lambda: inpad(_inner))]
                elif kind == 'dogbone' and site is not None:
                    order = [('dogbone', lambda: dog(other or _inner)),
                             ('surface', surface)]
                else:
                    order = [('surface', surface),
                             ('via_in_pad', lambda: inpad(other or _inner))]
            else:
                order = ([('dogbone', lambda: dog(_inner))] if site else []) + \
                    [('surface', surface),
                     ('via_in_pad', lambda: inpad(_inner)),
                     ('via_in_pad', lambda: inpad(_lays(p, set(range(nl)))))]
            for mode, fn in order:
                path = fn()
                if path is not None:
                    return mode, path, carve
            return None, None, None

        def dims_of(p, mv, mode, path):
            c = (path[-1][0], path[-1][1])
            g = goal_cell(mv)
            ax = 1 if mv['face'] in ('left', 'right') else 0
            got_face = face_of_cell(c)
            got_layer = layers[path[-1][2]]
            return {'face': got_face == mv['face'],
                    'gap': (g is not None and got_face == mv['face']
                            and abs(c[ax] - g[ax]) <= 1),
                    'layer': got_layer == mv.get('layer'),
                    'kind': mode == mv.get('kind'),
                    'got': (mode, got_face, got_layer, occ.xy(*c))}

        base_t, base_v = len(tracks), len(vias_to_add)
        snap0 = [bytearray(g) for g in occ.grid]
        alive = {}

        def do_commit(p, mv, mode, path, carve, level):
            t0, v0 = len(tracks), len(vias_to_add)
            if mode == 'dogbone':
                commit_dogbone(p, db_site[id(p)], path, carve)
            else:
                commit(p, path, carve)
            vk = []
            for v in vias_to_add[v0:]:
                at_pad = (abs(v['x'] - p.global_x) < 1e-6
                          and abs(v['y'] - p.global_y) < 1e-6)
                vk.append(vkeep_for_pad(p) if at_pad else via_keep)
            return {'pad': p, 'tracks': list(tracks[t0:]),
                    'vias': list(vias_to_add[v0:]), 'vkeep': vk,
                    'dims': dims_of(p, mv, mode, path), 'level': level}

        def apply_state(state):
            for L in range(nl):
                occ.grid[L][:] = snap0[L]
            del tracks[base_t:]
            del vias_to_add[base_v:]
            for r in state.values():
                for t in r['tracks']:
                    tracks.append(t)
                    occ.block_segment(L_idx[t['layer']], t['start'], t['end'], trk_keep)
                for v, k in zip(r['vias'], r['vkeep']):
                    vias_to_add.append(v)
                    occ.block_all(v['x'], v['y'], k)

        def score(state):
            # exact first: a pending ball is laid by the degrade ladder in
            # any case, so escaping it by ripping exact neighbours is no
            # gain (K8: three exact balls ripped to land one, 5 -> 4 exact,
            # accepted because 'escaped' came first)
            d = [r['dims'] for r in state.values()]
            return (sum(1 for x in d if x['face'] and x['gap'] and x['layer']),
                    sum(1 for x in d if x['face'] and x['layer']),
                    sum(1 for x in d if x['face']),
                    len(d),
                    -sum(len(r['vias']) for r in state.values()))

        def blockers_of(p, mv, state):
            saved = occ.grid
            occ.grid = [bytearray(g) for g in snap0]
            try:
                mode, path, _c = attempt(p, mv, 0)
            finally:
                occ.grid = saved
            if path is None:
                return None
            cells = [(occ.xy(ix, iy), L) for (ix, iy, L) in path]
            out = set()
            for pid, r in state.items():
                hit = False
                for (x, y), L in cells:
                    for t in r['tracks']:
                        if L_idx[t['layer']] == L and _pt_seg_d(
                                x, y, t['start'][0], t['start'][1],
                                t['end'][0], t['end'][1]) < trk_keep + res:
                            hit = True
                            break
                    if not hit:
                        for v in r['vias']:
                            if math.hypot(x - v['x'], y - v['y']) < via_keep + res:
                                hit = True
                                break
                    if hit:
                        break
                if hit:
                    out.add(pid)
            return out

        # a FACE-ONLY ask (no exit: fanout_from_plan's ask for a net the
        # selector could not place) goes after every exact ask -- laid in
        # depth order it took planned gaps first (K41 e7: 13 refusals)
        order = sorted(_planned, key=lambda p: (_move_of(p).get('exit') is not None, depth(p)),
                       reverse=True)
        pending = []
        for p in order:
            mv = _move_of(p)
            mode, path, carve = attempt(p, mv, 0)
            if path is not None:
                alive[id(p)] = do_commit(p, mv, mode, path, carve, 0)
            else:
                pending.append(p)
        n_tried = n_acc = 0
        neg_log = []            # (net, outcome) for the report
        for p in list(pending):
            if n_tried >= NEG_MAX_TRIES:
                neg_log.append((p.net_name, 'not tried (budget)'))
                break
            mv = _move_of(p)
            bl = blockers_of(p, mv, alive)
            if bl is None:
                neg_log.append((p.net_name, 'exact move infeasible even alone'))
                continue
            if not bl:
                neg_log.append((p.net_name, 'no same-call blocker found'))
                continue
            if len(bl) > NEG_MAX_BLOCKERS:
                neg_log.append((p.net_name, f'{len(bl)} blockers, over the '
                                f'{NEG_MAX_BLOCKERS} limit'))
                continue
            n_tried += 1
            # DETERMINISTIC BLOCKER ORDER (2026-09-12). `bl` is a SET of
            # id(pad) -- memory addresses -- so iterating it, or letting a
            # stable sort break ties with it, orders the rip and the re-lay
            # by whatever the allocator did that run. Measured: two runs of
            # IDENTICAL code on the identical board printed
            # ripped ['SDQ14','SBA0','SDQ6'] and ['SDQ14','SDQ6','SBA0'].
            # The re-lay order is load-bearing (which blocker gets its gap
            # back first decides the copper), so this was a wall-clock-class
            # defect: the same input could give different output. Tie-break
            # on the pad's own identity instead, which is a property of the
            # board rather than of the process.
            def _bl_key(i):
                q = by_id[i]
                return (-depth(q), str(q.net_name), str(q.pad_number))
            bl = sorted(bl, key=_bl_key)
            _bl_names = [_sn(by_id[i].net_name) for i in bl]
            before = dict(alive)
            s0 = score(alive)
            for pid in bl:
                alive.pop(pid)
            apply_state(alive)
            mode, path, carve = attempt(p, mv, 0)
            if path is None:
                neg_log.append((p.net_name, f'ripped {_bl_names}: still no exact route'))
                alive = before
                apply_state(alive)
                continue
            alive[id(p)] = do_commit(p, mv, mode, path, carve, 0)
            for pid in bl:          # already in _bl_key order
                q = by_id[pid]
                mq = _move_of(q)
                for lvl in range(max_level + 1):
                    m2, p2, c2 = attempt(q, mq, lvl)
                    if p2 is not None:
                        alive[pid] = do_commit(q, mq, m2, p2, c2, lvl)
                        break
            if (score(alive)[0] > s0[0]) if strict else (score(alive) > s0):
                n_acc += 1
                pending.remove(p)
                neg_log.append((p.net_name, f'ripped {_bl_names}: accepted '
                                f'{s0} -> {score(alive)}'))
            else:
                neg_log.append((p.net_name, f'ripped {_bl_names}: rejected '
                                f'{s0} -> {score(alive)}'))
                alive = before
                apply_state(alive)
        for p in pending:
            mv = _move_of(p)
            for lvl in range(1, max_level + 1):
                mode, path, carve = attempt(p, mv, lvl)
                if path is not None:
                    alive[id(p)] = do_commit(p, mv, mode, path, carve, lvl)
                    break
            else:
                failed.append(p.net_name)
        nvia = len(vias_to_add)
        _plan_laid.update(alive)
        # the report: per ball, what was asked and what was laid
        rep, per = {}, []
        for p in _planned:
            r = alive.get(id(p))
            mv = _move_of(p)
            entry = {'asked': mv, 'reserve_miss': _plan_rep[id(p)]['reserve_miss']}
            if r is None:
                entry['got'] = None
            else:
                entry.update(r['dims'])
                entry['level'] = r['level']
            rep[p.net_name] = entry
            per.append((p, entry))
        pcb_data._fanout_plan_report = rep
        # counted and listed per BALL: the report is keyed by net for its
        # readers (one ball per bus net), where a multi-ball net's balls
        # overwrite each other (zynq U1: 143 planned balls read as 118)
        n_exact = sum(1 for _p, e in per if e.get('got') and e['face'] and e['gap'] and e['layer'])
        n_fl = sum(1 for _p, e in per if e.get('got') and e['face'] and e['layer']) - n_exact
        n_f = sum(1 for _p, e in per if e.get('got') and e['face']) - n_exact - n_fl
        n_other = sum(1 for _p, e in per if e.get('got') and not e['face'])
        n_none = sum(1 for _p, e in per if not e.get('got'))
        if verbose:
            print(f"  Plan-follow: {len(_planned)} planned ball(s) -- exact {n_exact}, "
                  f"face+layer {n_fl}, face only {n_f}, other face {n_other}, "
                  f"unescaped {n_none}; negotiation tried {n_tried}, accepted {n_acc}")
            for p, e in sorted(per, key=lambda t: (str(t[0].net_name), str(t[0].pad_number))):
                if e.get('got') and e['face'] and e['gap'] and e['layer'] and not e['reserve_miss']:
                    continue
                mv = e['asked']
                nm = f"{_sn(p.net_name)} {p.pad_number}"
                ask = (f"{mv.get('kind')}/{mv['face']}/{str(mv.get('layer'))[:1]}"
                       + (f"@({mv['exit'][0]:.2f},{mv['exit'][1]:.2f})" if mv.get('exit') else '@(face only)'))
                if e.get('got'):
                    mode, gf, gl, (ex, ey) = e['got']
                    lost = [k for k in ('face', 'gap', 'layer', 'kind') if not e[k]]
                    print(f"    {nm}: asked {ask} -> laid {mode}/{gf}/{gl[:1]}"
                          f"@({ex:.2f},{ey:.2f}) level {e['level']} lost {lost}"
                          + (f" site {e['reserve_miss']}" if e['reserve_miss'] else ''))
                else:
                    print(f"    {nm}: asked {ask} -> NOT escaped")
            for nm, why in neg_log:
                print(f"    negotiation {_sn(nm)}: {why}")

    n_db_esc = 0
    # (the joint escape: part 2 runs BEFORE the generic phases -- after them,
    # Phase A's surface escapes of the balls the plan does not cover stood in
    # the planned lanes: zynq U1's joint plan, 2026-09-30, most planned balls
    # 'exact move infeasible even alone' on the occupancy the generic phases
    # had left; laid alone, every one-ball net's move landed exact)
    if _planned:
        _follow_plan()

    # Plan-follow, part 3 (the joint escape): the planned STRAPS, each laid
    # once the ball it joins is served (escaped by part 2, or strapped on),
    # as exact_lane lays a leg: exactly against every other net's copper on
    # its layer and every foreign via, reserved site and pad, then on the
    # raster with the two balls' own disks exempted (the raster carries no
    # nets; the plan keeps a strap off its own net's copper outside those
    # disks). A strap that cannot be laid, or whose partner is never served,
    # leaves its ball to the generic phases. A PLANE ball's strap joins a
    # ball of its net that part 0 dropped (or one strapped on); one that
    # cannot be laid leaves its ball to the drop pass.
    _plane_straps = [p for p in plane_pads if joint and (_move_of(p) or {}).get('kind') == 'strap']
    if _strap_balls or _plane_straps:
        _served = set(_plan_laid) | _drop_laid
        _by_pos = {(round(_q.global_x, 3), round(_q.global_y, 3)): _q
                   for _q in list(_planned) + list(_strap_balls) + list(_drop_balls) + list(_plane_straps)}
        _todo = sorted(list(_strap_balls) + list(_plane_straps),
                       key=lambda _q: (depth(_q), str(_q.net_name), str(_q.pad_number)))
        _back, _laid = [], 0
        _hw = track_width / 2.0
        _moved = True
        while _todo and _moved:
            _moved = False
            for _sp in list(_todo):
                _smv = _move_of(_sp)
                _sq = _by_pos.get((round(_smv['to'][0], 3), round(_smv['to'][1], 3)))
                if _sq is None or _sq.net_id != _sp.net_id:
                    _todo.remove(_sp)
                    _back.append(_sp)
                    continue
                if id(_sq) not in _served:
                    continue
                _todo.remove(_sp)
                _moved = True
                _sL = _smv.get('layer') or layers[top_idx]
                _sli = layer_idx.get(_sL)
                (_ax, _ay), (_bx, _by) = (_sp.global_x, _sp.global_y), (_sq.global_x, _sq.global_y)
                _sok = _sli is not None

                def _sd(x1, y1, x2, y2):
                    # 0 for a crossing: the endpoint terms alone read a
                    # foreign track crossing the strap mid-span as clear
                    from geometry_utils import segment_to_segment_distance
                    return segment_to_segment_distance(x1, y1, x2, y2, _ax, _ay, _bx, _by)
                if _sok:
                    _sok = not any(sl == _sli and snid != _sp.net_id and _sd(x1, y1, x2, y2) < _hw + hw_ + clearance + _cx(snid) - 1e-6
                                   for (x1, y1, x2, y2, hw_, snid, sl) in exact_segs)
                if _sok:
                    _sok = not any(t['layer'] == _sL and t['net_id'] != _sp.net_id
                                   and _sd(t['start'][0], t['start'][1], t['end'][0], t['end'][1])
                                   < _hw + t['width'] / 2.0 + clearance - 1e-6 for t in tracks)
                if _sok:
                    _vs = list(exact_vias) + list(reserved_sites) + [
                        (v['x'], v['y'], v['size'] / 2.0, 0.0, v['net_id']) for v in vias_to_add]
                    _sok = not any(vnid != _sp.net_id and _pt_seg_d(vx, vy, _ax, _ay, _bx, _by) < _hw + vr + clearance + _cx(vnid) - 1e-6
                                   for (vx, vy, vr, _vd, vnid) in _vs)
                if _sok:
                    _sok = not any(pnid != _sp.net_id and (
                        (has_cu and _pt_seg_d(px_, py_, _ax, _ay, _bx, _by) < _hw + half + clearance
                         and _seg_pad_d(_ax, _ay, _bx, _by, pad_) < _hw + clearance + extra - 1e-6)
                        or (not has_cu and _pd and _npth_seg_hit(pad_, _ax, _ay, _bx, _by, _hw)))
                                   for (px_, py_, half, _pd, pnid, has_cu, pad_, extra) in exact_pads)
                if _sok:
                    _sok = occ.seg_clear(_sli, (_ax, _ay), (_bx, _by),
                                         exempt=set(occ.disk_cells(_ax, _ay, home_r)) | set(occ.disk_cells(_bx, _by, home_r)),
                                         net_id=_sp.net_id)
                if not _sok:
                    _back.append(_sp)
                    continue
                tracks.append({'start': (_ax, _ay), 'end': (_bx, _by), 'width': track_width,
                               'layer': _sL, 'net_id': _sp.net_id})
                occ.block_segment(_sli, (_ax, _ay), (_bx, _by), trk_keep)
                _served.add(id(_sp))
                _laid += 1
        _back += _todo
        _pids = {id(_q) for _q in _plane_straps}
        single_pads = list(single_pads) + [_q for _q in _back if id(_q) not in _pids]
        if verbose:
            print(f"  Plan straps: {_laid}/{len(_strap_balls) + len(_plane_straps)} laid"
                  + (f"; {len(_back)} left to the generic phases (a plane ball's to the drop pass): "
                     + ', '.join(f"{_sn(_q.net_name)} {_q.pad_number}" for _q in _back) if _back else ''))

    if joint:
        inner_pads = _generic_phases()

    # Phase D: route the inner balls single-ended (deepest-first - the interior
    # claims the scarce central space before the shallower balls).
    inner_pads.sort(key=lambda p: (p.net_id in _prio, depth(p)), reverse=True)
    for _ii, p in enumerate(inner_pads):
        if cancel_check and cancel_check():    # #621
            break
        _prog(_ii + 1, len(inner_pads), f"inner escape {p.net_name}")
        # Dog-bone route (#128): the via already has a reserved gap site; the
        # inner run starts AT the via, so the ball-grid position stays free.
        # Any failure falls through to the classic via-in-pad A* (the classic
        # path may still place its via off-centre in the home disk).
        _site = db_site.get(id(p))     # dog-bone mode, or a planned dog-bone
        if _site is not None:
            home = home_of(p)
            carve = _carve_foreign(db_path.get(id(p))
                                   or [(p.global_x, p.global_y), _site],
                                   home, {p.net_id}, stubs=_home_stubs(p))
            vsx, vsy = occ.cell(*_site)
            path = None
            if getattr(occ, 'pour_soft', None) is not None:
                # #563: layer choice was first-path-wins, so per-cell pour
                # costs could never move an escape off a flooded layer. With
                # the field active, route EVERY candidate layer and keep the
                # cheapest total (pour charge included); ties keep the lowest
                # layer index (the old deterministic order).
                best = None
                for _L in sorted(_lays(p, inner_layers)):
                    _co = []
                    _pth = astar(vsx, vsy, home, {_L}, allow_via=False,
                                 net_id=p.net_id, carve=carve, start_layer=_L,
                                 cost_out=_co)
                    if _pth is not None and (best is None or _co[0] < best[0]):
                        best = (_co[0], _pth)
                if best is not None:
                    path = best[1]
            else:
                for _L in sorted(_lays(p, inner_layers)):
                    path = astar(vsx, vsy, home, {_L}, allow_via=False,
                                 net_id=p.net_id, carve=carve, start_layer=_L)
                    if path is not None:
                        break
            if path is not None:
                commit_dogbone(p, _site, path, carve)
                continue
        sx, sy = occ.cell(p.global_x, p.global_y)
        home = home_of(p)
        _anchors = [(p.global_x, p.global_y)] + ([_site] if _site else [])
        carve = _carve_foreign(_anchors, home, {p.net_id}, stubs=_home_stubs(p))
        _via_ok = _make_via_ok(p)

        _side = _side_of(p)
        path = None
        if _side:
            path = astar(sx, sy, home, _lays(p, inner_layers), allow_via=True,
                         via_ok=_via_ok, net_id=p.net_id, carve=carve,
                         side=_side)
            if path is None and nl > 1:
                path = astar(sx, sy, home, _lays(p, set(range(nl))), allow_via=True,
                             via_ok=_via_ok, net_id=p.net_id, carve=carve,
                             side=_side)
            if path is None:
                _hint_missed.append(p.net_name)
        if path is None:
            path = astar(sx, sy, home, _lays(p, inner_layers), allow_via=True,
                         via_ok=_via_ok, net_id=p.net_id, carve=carve)
        if path is None and nl > 1:
            path = astar(sx, sy, home, _lays(p, set(range(nl))), allow_via=True,
                         via_ok=_via_ok, net_id=p.net_id, carve=carve)
        if path is None:
            failed.append(p.net_name)
            continue
        commit(p, path, carve)

    # Plane-ball drops (#424 D2): stub + via for the skipped plane-net balls,
    # placed while the under-package space is still claimable. Runs after every
    # signal phase so signals keep first claim (the measured F-plan ordering).
    if plane_drop_nets:
        _sig_ids = {id(p) for p in signal_pads}
        drop_pads = [p for p in fp_pads
                     if p.net_id in plane_drop_nets
                     and not (p.drill and p.drill > 0)  # TH barrels already span all layers
                     and id(p) not in _sig_ids
                     and board_net_counts[p.net_id] >= 2]
        drop_pads.sort(key=depth, reverse=True)
        # Existing same-net connections (re-runs, prior taps): a via whose ring
        # overlaps the pad copper, or a track endpoint on the pad, means this
        # ball is already served -- skip it, keeping the pass idempotent.
        _net_vias: Dict[int, List[Tuple[float, float, float]]] = {}
        for v in pcb_data.vias:
            if v.net_id in plane_drop_nets:
                _net_vias.setdefault(v.net_id, []).append((v.x, v.y, v.size / 2.0))
        _net_seg_ends: Dict[int, List[Tuple[float, float]]] = {}
        for s in pcb_data.segments:
            if s.net_id in plane_drop_nets:
                _net_seg_ends.setdefault(s.net_id, []).extend(
                    [(s.start_x, s.start_y), (s.end_x, s.end_y)])
        # Surface-pour direct connect: a same-net zone on the ball's OWN copper
        # layer whose computed fill reaches the pad (and belongs to the zone's
        # main component, not an islet) connects the ball at fill time with no
        # via at all -- the dominant human pattern for rail balls under outer-
        # layer floods (corpus survey: up to 86% of a part's balls served this
        # way). The fill models must see THIS call's fresh copper (materialized
        # into pcb_data by the drop pass), so drop any stale per-board cache.
        _pour_models: Dict[Tuple[int, str], list] = {}
        # DECLARED future pours (--plane-net-layers): for a
        # declared (net, layer) with the layer on this BALL side, build a
        # SYNTHETIC board-rect zone and fill-model it against the copper that
        # exists NOW -- a predictor of whether the future pour will reach each
        # ball. Balls the predicted fill reaches skip their drop via entirely
        # (the fanout-time form of pour-direct; plane repair backstops misses).
        if plane_net_layers:
            try:
                from kicad_parser import Zone as _Zone
                from plane_fill_model import get_zone_model as _gzm
                _bb = pcb_data.board_info.board_bounds
                _name2id = {n.name: n.net_id for n in pcb_data.nets.values()}
                for _nname, _lays in plane_net_layers.items():
                    _nid = _name2id.get(_nname)
                    if _nid is None or not _bb:
                        continue
                    for _lay in _lays:
                        _z = _Zone(net_id=_nid, net_name=_nname, layer=_lay,
                                   polygon=[(_bb[0], _bb[1]), (_bb[2], _bb[1]),
                                            (_bb[2], _bb[3]), (_bb[0], _bb[3])])
                        _m = _gzm(pcb_data, _z)
                        if _m is not None:
                            _pour_models.setdefault((_nid, _lay), []).append(_m)
                if verbose and _pour_models:
                    print(f"  Declared-pour prediction: {len(_pour_models)} "
                          f"(net,layer) synthetic fill model(s)")
            except Exception as _e:
                print(f"  Declared-pour prediction unavailable ({_e})")
        import env_knobs
        if env_knobs.FANOUT_POUR_DIRECT and \
                any((z.net_id in plane_drop_nets) for z in (pcb_data.zones or [])):
            try:
                delattr(pcb_data, '_plane_fill_models')
            except AttributeError:
                pass
            from plane_fill_model import get_fill_models
            for nid in {p.net_id for p in drop_pads}:
                for lay, models in get_fill_models(pcb_data, nid).items():
                    _pour_models[(nid, lay)] = models

        def _pour_covers(p):
            """The ball's own copper layer when the (existing or declared)
            pour's MAIN fill component reaches it there, else None."""
            lay = next((l for l in (p.layers or []) if l.endswith('.Cu')), None)
            if lay is None:
                return None
            for m in _pour_models.get((p.net_id, lay), ()):
                comp = m.query_component(p.global_x, p.global_y,
                                         size=min(p.size_x, p.size_y))
                if comp and comp == m.largest_component():
                    return lay
            return None

        def _free_way(li, a, b, net_id, own, past=0.0):
            """The first way from a to b in the eight directions
            (eight_ways.ways), its last piece run on by `past`, that is free on
            layer li outside the copper it joins (`own`: [(x, y, radius)]), or
            None."""
            for way in eight_ways.ways(a, b):
                (ux, uy), (vx, vy) = way[-2:]
                d = math.hypot(vx - ux, vy - uy)
                if past and d > 1e-6:
                    way = way[:-1] + [(vx + (vx - ux) / d * past, vy + (vy - uy) / d * past)]
                free = True
                for (ux, uy), (vx, vy) in zip(way, way[1:]):
                    n = max(2, int(math.hypot(vx - ux, vy - uy) / max(occ.res, 1e-3)))
                    for i in range(n + 1):
                        x, y = ux + (vx - ux) * i / n, uy + (vy - uy) * i / n
                        if any(math.hypot(x - ox, y - oy) < r for ox, oy, r in own):
                            continue
                        ix, iy = occ.cell(x, y)
                        if not occ.inside(ix, iy) or occ.blocked(li, ix, iy) \
                                or occ.owned_foreign(li, ix, iy, net_id):
                            free = False
                            break
                    if not free:
                        break
                if free:
                    return way
            return None

        def _lay_way(way, li, net_id, keep):
            for a, b in zip(way, way[1:]):
                tracks.append({'start': a, 'end': b, 'width': track_width,
                               'layer': layers[li], 'net_id': net_id})
                occ.block_segment(li, a, b, keep)

        # #678: every ball served by fill contact is a PROMISE a later route
        # step must keep (its island can be carved off the sourced region
        # by routing). Recorded per ball, keyed "REF.PAD", published in the
        # drop report and noted for the .kicad_pro writeback.
        _promised: Dict[str, Dict[str, str]] = {}
        # every ball whose drop failed, keyed "REF.PAD", with why
        _failed_balls: Dict[str, Dict[str, str]] = {}
        _rep_nets: Dict[str, Dict[str, int]] = {}
        n_gap = n_ctr = n_exist = n_fail = n_pour = 0
        n_trk = [0]
        n_ptrk = [0]
        for p in drop_pads:
            r = _rep_nets.setdefault(p.net_name,
                                     {'gap': 0, 'in_pad': 0, 'existing': 0,
                                      'pour': 0, 'failed': 0})
            gx, gy = p.global_x, p.global_y
            pad_half = max(p.size_x, p.size_y) / 2.0
            if any(math.hypot(vx - gx, vy - gy) < pad_half + vr_ + 1e-6
                   for (vx, vy, vr_) in _net_vias.get(p.net_id, ())) or \
               any(abs(ex - gx) < 0.05 and abs(ey - gy) < 0.05
                   for (ex, ey) in _net_seg_ends.get(p.net_id, ())):
                n_exist += 1
                r['existing'] += 1
                continue
            _pour_lay = _pour_covers(p)
            if _pour_lay is not None:
                # Served by the surface pour on its own layer -- no via needed.
                # (The pad-centre tap reservation stays: if a later step's
                # copper carves the pour away from this pad, the plane repair
                # can still tap here.)
                n_pour += 1
                r['pour'] += 1
                _promised[f"{p.component_ref}.{p.pad_number}"] = {
                    'net': p.net_name, 'layer': _pour_lay, 'how': 'pour'}
                continue
            # POUR-TRACK near-miss (#652): the pour's MAIN component stops
            # just short of this ball (fill eroded around a neighbouring
            # obstacle). A short track on the ball's own layer into the fill
            # connects it with NO via -- the other half of the human dog-bone
            # economy. KICAD_FANOUT_POUR_TRACK=0 reverts.
            if env_knobs.FANOUT_POUR_TRACK and _pour_models:
                _lay = next((l for l in (p.layers or [])
                             if l.endswith('.Cu')), None)
                _li = layers.index(_lay) if _lay in layers else None
                _hit = None
                if _li is not None:
                    for _m in _pour_models.get((p.net_id, _lay), ()):
                        _c = _m.largest_component()
                        if not _c:
                            continue
                        _pt = _m.nearest_component_point(
                            gx, gy, _c, env_knobs.FANOUT_POUR_TRACK_R)
                        if _pt is not None and (_hit is None
                                                or _pt[2] < _hit[2]):
                            _hit = _pt
                if _hit is not None:
                    # Overshoot one track-width INTO the fill so the contact
                    # is solid copper, not a cell-edge graze.
                    _way = _free_way(_li, (gx, gy), _hit[:2], p.net_id,
                                     [(gx, gy, pad_half)], past=track_width)
                    if _way is not None:
                        _lay_way(_way, _li, p.net_id, track_width / 2.0 + clearance)
                        _net_seg_ends.setdefault(p.net_id, []).extend(
                            [(gx, gy), _way[-1]])
                        n_ptrk[0] += 1
                        r['pour_track'] = r.get('pour_track', 0) + 1
                        _promised[f"{p.component_ref}.{p.pad_number}"] = {
                            'net': p.net_name, 'layer': _lay,
                            'how': 'pour_track'}
                        continue
            if p.net_id in _no_via:
                # (the pour on the ball's own layer, above, is all that serves a net a rule allows no via)
                n_fail += 1
                r['failed'] += 1
                _failed_balls[f"{p.component_ref}.{p.pad_number}"] = {
                    'net': p.net_name, 'reason': f"rule '{_no_via[p.net_id]}' allows the net no via"}
                continue
            # TRACK-CONNECT (env-gated, KICAD_FANOUT_TRACK_CONNECT=1 arms): a through-barrel here
            # perforates EVERY foreign pour whose fill covers this (x,y) --
            # the mechanism that shreds middle-layer rail planes. When it
            # would, and an already-placed same-net drop via sits within
            # reach on this ball's own layer, connect by a short surface
            # TRACK to that via instead (humans: ~0.44 vias/ball -- balls
            # chain to shared barrels). KICAD_FANOUT_TRACK_CONNECT=1 arms.
            import os as _os
            if _os.environ.get('KICAD_FANOUT_TRACK_CONNECT', '') == '1':
                from plane_fill_model import get_fill_models as _gfm
                _gx, _gy = p.global_x, p.global_y
                _pierced = 0
                for _z in (pcb_data.zones or []):
                    if _z.net_id == p.net_id:
                        continue
                    _ms = _gfm(pcb_data, _z.net_id).get(_z.layer, [])
                    if any((_m.query_component(_gx, _gy) or 0) > 0 for _m in _ms):
                        _pierced += 1
                if _pierced >= 1:
                    _lay_i = top_idx
                    _r_mm = float(_os.environ.get('KICAD_FANOUT_TRACK_CONNECT_R', '2.0') or 2.0)
                    _tw2 = track_width / 2.0 + clearance
                    _best = None
                    for (_vx, _vy, _vr) in _net_vias.get(p.net_id, ()):
                        _d = math.hypot(_vx - _gx, _vy - _gy)
                        if _d <= _r_mm and (_best is None or _d < _best[2]):
                            _best = (_vx, _vy, _d)
                    if _best is not None:
                        _vx, _vy, _d = _best
                        _way = _free_way(_lay_i, (_gx, _gy), (_vx, _vy), p.net_id,
                                         [(_gx, _gy, pad_half), (_vx, _vy, _vr)])
                        if _way is not None:
                            _lay_way(_way, _lay_i, p.net_id, _tw2)
                            _net_seg_ends.setdefault(p.net_id, []).extend(
                                [(_gx, _gy), (_vx, _vy)])
                            r['track'] = r.get('track', 0) + 1
                            n_trk[0] += 1
                            continue
            # This ball's centre was reserved up front as its future plane-tap
            # site; the drop replaces that tap, so the reservation must not
            # veto its own via (drill-vs-drill at distance 0) or the gap site
            # at fine pitch. Void it; restore only if the drop fails outright.
            _own = [(rx, ry, rr, rd, rn) for (rx, ry, rr, rd, rn) in reserved_sites
                    if rn == p.net_id and abs(rx - gx) < 1e-6 and abs(ry - gy) < 1e-6]
            for t in _own:
                reserved_sites.remove(t)
            picked = _choose_dogbone_site(p)
            if picked is not None:
                site, _dbp = picked
                _reserve_dogbone(p, site, _dbp)
                vx, vy = site
                for (_ax, _ay), (_bx, _by) in zip(_dbp, _dbp[1:]):
                    tracks.append({'start': (_ax, _ay), 'end': (_bx, _by),
                                   'width': track_width,
                                   'layer': layers[top_idx],
                                   'net_id': p.net_id})
                vias_to_add.append({'x': vx, 'y': vy, 'size': via_size,
                                    'drill': via_drill,
                                    'layers': list(THROUGH_VIA_LAYERS),
                                    'net_id': p.net_id})
                _net_vias.setdefault(p.net_id, []).append((vx, vy, via_size / 2.0))
                n_gap += 1
                r['gap'] += 1
                continue
            # Centre fallback: via-in-pad tap at the ball, pad-clamped (#202).
            # Exact-checked at the CLAMPED size: after a channel-engine signal
            # pass, inner-layer runs may legally cross this centre, so the
            # underpad centre-reservation contract cannot be assumed here.
            cs, cd, ckeep = via_for_pad(p)
            _ctx = _via_ctx(p.net_id, gx, gy)
            # #581 (no_via_in_pad): the centre fallback IS a via-in-pad --
            # fail the drop instead (the ball is left for the plane tap,
            # which honors the same constraint through its via map).
            why = None
            if no_via_in_pad:
                why = "via-in-pad is off (same-net pad clearance)"
            elif locked_smd_pads and not via_site_ok(gx, gy, cs / 2.0):
                why = "a via in the pad would touch a locked pad"
            else:
                _c = _via_site_conflict(gx, gy, p.net_id, _ctx,
                                        vr=cs / 2.0, vdr=cd / 2.0)
                if _c is not None:
                    why = f"a via in the pad fails: {_c}"
            if why is not None:
                reserved_sites.extend(_own)   # plane step may still tap here
                n_fail += 1
                r['failed'] += 1
                _failed_balls[f"{p.component_ref}.{p.pad_number}"] = {
                    'net': p.net_name,
                    'reason': f"no free inter-ball via site, and {why}"}
                continue
            occ.block_all(gx, gy, ckeep)
            exact_vias.append((gx, gy, cs / 2.0, cd / 2.0, p.net_id))
            vias_to_add.append({'x': gx, 'y': gy, 'size': cs, 'drill': cd,
                                'layers': list(THROUGH_VIA_LAYERS),
                                'net_id': p.net_id})
            _net_vias.setdefault(p.net_id, []).append((gx, gy, cs / 2.0))
            n_ctr += 1
            r['in_pad'] += 1
        if plane_drop_report is not None:
            plane_drop_report.update(
                {'nets': _rep_nets, 'gap_vias': n_gap, 'pad_vias': n_ctr,
                 'skipped_existing': n_exist, 'skipped_pour': n_pour,
                 'track_connects': n_trk[0],
                 'pour_tracks': n_ptrk[0], 'failed': n_fail,
                 # #678: WHICH balls were promised, not just how many.
                 'pour_served_pads': dict(_promised),
                 'failed_balls': dict(_failed_balls)})
        if _promised:
            # Engine-side note (both fronts inherit it); the step boundary
            # that knows the output project persists it -- the CLI main next
            # to its DRC-floor writeback, the GUI in update_live_drc_floors /
            # the plan executor, exactly like protected nets (#521).
            try:
                from protected_nets import note_pour_served_pads
                note_pour_served_pads(_promised)
            except Exception:
                pass
        if verbose and drop_pads:
            per = ", ".join(f"{n} {c['gap']}+{c['in_pad']}"
                            for n, c in sorted(_rep_nets.items()))
            extra = f", {n_exist} already connected" if n_exist else ""
            extra += (f", {n_pour} pour-covered (no via needed)"
                      if n_pour else "")
            extra += (f", {n_trk[0]} track-connected (shared barrel)"
                      if n_trk[0] else "")
            extra += (f", {n_ptrk[0]} pour-tracked (near-miss, no via)"
                      if n_ptrk[0] else "")
            extra += f", {n_fail} FAILED (left for the plane tap)" if n_fail else ""
            print(f"  Plane drops (#424): {n_gap} gap + {n_ctr} in-pad vias "
                  f"[{per}]{extra}")

    if verbose:
        already = f", {len(fanned_net_ids)} already-fanned skipped" if fanned_net_ids else ""
        pairs_msg = ""
        if coupled_targets or coupled_fail:
            total_pairs = n_coupled + len(coupled_fail)
            pairs_msg = f", {n_coupled}/{total_pairs} diff pairs coupled"
            if coupled_fail:
                pairs_msg += f" ({len(coupled_fail)} fell back single-ended)"
        engine = "Dog-bone" if dogbone else "Under-pad"
        print(f"  {engine} escape: {len(signal_pads)-len(failed)}/{len(signal_pads)} "
              f"signals escaped, {nvia} vias, {len(plane_pads)} plane balls skipped"
              f"{already}{pairs_msg}, {len(failed)} failed")
        if dogbone:
            print(f"  Dog-bone: {n_db_esc} single-ended run(s) started at a gap "
                  f"via ({len(db_site)} gap sites assigned)")
        if clamp_stats['clamped']:
            print(f"  Under-pad: clamped {clamp_stats['clamped']} via-in-pad(s) to "
                  f"fit their pad edge (#202)")
        if _hint_missed:
            print(f"  Under-pad: {len(_hint_missed)} ball(s) had no route out "
                  f"the side the caller asked for and escaped elsewhere "
                  f"[{', '.join(sorted(_hint_missed)[:6])}"
                  + (f", +{len(_hint_missed) - 6} more" if len(_hint_missed) > 6
                     else "") + "]")
        if clamp_stats['escalated']:
            warn_fab_escalation(f"under-pad {clamp_stats['escalated']} via-in-pad(s) "
                                f"(sub-0.45mm pads)",
                                vias=_clamp_vias['escalated'])
        if clamp_stats['floor']:
            # #1579: the via actually HELD -- the deepest fab rung, or the
            # request itself when no rung is smaller (--escalation off, or a
            # board ring that raises every rung above it)
            _floor_dia = fab_floor_min(_copper)['via_diameter']
            _held = (min(_clamp_vias['floor'])[0] if _clamp_vias['floor']
                     else _floor_dia)
            if abs(_held - _floor_dia) < 1e-9:
                print(f"  Under-pad: WARNING {clamp_stats['floor']} pad(s) smaller than "
                      f"the fab via floor ({_floor_dia:.2f}mm "
                      f"dia); via held at the floor and still bulges past the pad edge")
            else:
                print(f"  Under-pad: WARNING {clamp_stats['floor']} pad(s) smaller "
                      f"than the via, and no via the escalation policy allows is "
                      f"smaller than the {_held:.2f}mm asked for; via kept at "
                      f"{_held:.2f}mm and still bulges past the pad edge")
        # #618: the hole-to-hole floor's cost, disclosed. Refusing these sites
        # is not new (the floor has been enforced since #756); being able to
        # SEE that the floor is what refused them is. Balls that lose their
        # via-in-pad here fall to the checked off-centre search, and only fail
        # to the main router if that finds nothing either.
        _n_coupled_declined = len(h2h_stats['coupled_pairs'])
        if h2h_stats['sites'] or _n_coupled_declined:
            print(f"  Under-pad: {h2h_stats['sites']} via-in-pad centre site(s)"
                  f" and {_n_coupled_declined} coupled pair(s) declined by the"
                  f" {_h2h:g}mm hole-to-hole floor ({_h2h_src}); the levers are"
                  f" a smaller --via-drill, a fab tier whose floor this pitch"
                  f" can meet, or the board's own min_hole_to_hole")
    # The FAB requirement under-pad escape creates (#489 §8): via-in-pad needs
    # IPC-4761 Type VII. #962: it is DECLARED once, on every via the BGA fanout
    # returns, at the end of `generate_bga_fanout` -- the channel escape's
    # in-pad vias, this escape's and the plane drops alike. Stamping here
    # alone left the channel path's via-in-pad unstamped.
    return tracks, vias_to_add, failed
