"""change_places.py -- WHERE A LANE MAY CHANGE LAYER ON ITS WAY FROM THE SOURCE TO THE PART: one reading, for the search
of the ends (lattice_ends), which counts on a change, and for the lanes' solve (whole_solve), which grants it.

A lane's way is measured along the trunk: it leaves the source at `a` and ends at `b`. A change is a via, and it stands
  - off an end: a face zone away (three via rooms and a lane pitch: nearer, its neighbours have not spread) -- but where
    the end has no via of its own, at the FIRST PLACE ON THE WAY OUT where a via really stands (Copper.first);
  - past the source's face band, a change's room off the line its lanes leave by (not so from a first place);
  - off the stretches where another part's pad stands beside the lane (beside) -- not in a first place's own window.
The solve counts in steps of a fifth of a lane pitch from the trunk's start. A window narrower than a step still holds one
place or none by where the steps fall, so both count from there (trunk_back)."""
import collections
import math

import numpy as np

from rules import HUG_OVER, LANE_PITCH

Sizes = collections.namedtuple('Sizes', 'via track clear need pitch zone past step')


def sizes(via, track, clear):
    """what a change of layer takes, mm, of the via, the track and the clearance the lanes are PLANNED at (the rules'
    hug): `need` a via's room beside a lane (braid.VIA_NEED), `pitch` the least two lanes are planned at (LANE_MIN),
    `zone` how far off an end a change stands, `past` how far past the source's face line, `step` the solve's step"""
    need, pitch = via / 2 + clear + track / 2 + 0.03, track + clear + 0.02
    return Sizes(via, track, clear, need, pitch, 3 * need + pitch, 2 * need, pitch / 5)


def trunk_back(box, lane_pitch):
    """how far behind the middle of the source's box (x0, y0, x1, y1: the line its lanes leave it by) the trunk starts"""
    return math.hypot(box[2] - box[0], box[3] - box[1]) / 2 + lane_pitch


def window(a, b, room0, room1, band, step, start=0.0, waived=False, ahead=False):
    """(first, last) step from `start` a change may stand on, none where first > last; numbers or arrays alike. `room0`,
    `room1`: how far off the source's end and the part's a change stands -- a face zone, or a first place; `band` the end
    of the source's face band, `waived` where a change stands before it. Never before the lane's own end -- rounded, a
    first place at the end opens half a step ahead of it -- but where that is asked for (`ahead`)"""
    lo = np.rint((np.where(waived, a + room0, np.maximum(a + room0, band)) - start) / step)
    return lo if ahead else np.maximum(lo, np.ceil((a - start) / step - 1e-9)), np.rint((b - room1 - start) / step)


def beside(at, off, reach, line, a, b, sz, more=0.0, run=0.0):
    """does a pad (or an array of them) keep a lane's changes off the stretch beside it? The pad stands at `at` along the
    trunk and `off` across it, `reach` its larger half size; the lane runs from `a` to `b` and stands at `line` across the
    trunk there. It does within a via's reach and the lane pitch the layout may move the lane; a pair's barrel stands
    `more` off its line, and its dive runs `run` either way. (yes, half the stretch)"""
    w = reach + sz.via / 2 + sz.clear
    return (a < at + (w + run)) & (at - (w + run) < b) & (np.abs(line - off) < w + more + sz.pitch), w + run


NOBODY = 1 << 40


class Copper:
    """WHAT A NEW THROUGH VIA KEEPS OFF, on every layer: `tracks` [(x0, y0, x1, y1, width, net)], `vias` [(x, y, size,
    net)], `pads` (kicad_parser's), `holes` [(x, y, how far the new via's centre keeps from it, net)] -- those that ask
    more than the copper round them (board_rules.standing_holes)"""

    @classmethod
    def on(cls, pcb, holes, tracks=None, vias=None):
        """what stands on board `pcb` (`tracks`, `vias`: its own, but for those given), `holes` board_rules.standing_holes'"""
        return cls([(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.net_id) for s in (pcb.segments if tracks is None else tracks)],
                   [(v.x, v.y, v.size, v.net_id) for v in (pcb.vias if vias is None else vias)],
                   [p for fp in pcb.footprints.values() for p in fp.pads], [h[:4] for h in holes])

    def near(self, q, reach):
        """the part of it within `reach` of point q, along each axis"""
        got = object.__new__(Copper)
        t = (np.minimum(self.t[:, :2], self.t[:, 2:4]) < np.add(q, reach)).all(1) & (np.maximum(self.t[:, :2], self.t[:, 2:4]) > np.subtract(q, reach)).all(1)
        v, h = ((np.abs(g[:, :2] - q) < reach).all(1) for g in (self.v, self.h))
        p = (np.abs(self.p[:, :2] - q) < reach + np.hypot(self.p[:, 2], self.p[:, 3])[:, None]).all(1)
        got.t, got.tn, got.v, got.vn, got.h, got.hn = self.t[t], self.tn[t], self.v[v], self.vn[v], self.h[h], self.hn[h]
        got.p, got.pn = self.p[p], self.pn[p]
        return got

    def plus(self, tracks, vias, hole):
        """it, and the `tracks` and `vias` laid since; a via of theirs keeps the next one's centre `hole` off"""
        new, got = Copper(tracks, vias, (), [(v[0], v[1], hole, v[-1]) for v in vias]), object.__new__(Copper)
        for k in ('t', 'tn', 'v', 'vn', 'h', 'hn'):
            setattr(got, k, np.concatenate([getattr(self, k), getattr(new, k)]))
        got.p, got.pn = self.p, self.pn
        return got

    def __init__(self, tracks=(), vias=(), pads=(), holes=()):
        self.t = np.array([t[:5] for t in tracks], float).reshape(-1, 5)
        self.v = np.array([v[:3] for v in vias], float).reshape(-1, 3)
        self.h = np.array([h[:3] for h in holes], float).reshape(-1, 3)
        self.tn, self.vn, self.hn = (np.array([i[-1] for i in g], int) for g in (tracks, vias, holes))
        # (a pad: its middle, its half sizes, and the cosine and sine of its tilt -- routing_utils.point_to_pad_rect_dist)
        tilt = [math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0) for p in pads]
        self.p = np.array([(p.global_x, p.global_y, p.size_x / 2, p.size_y / 2, math.cos(r), math.sin(r))
                           for p, r in zip(pads, tilt)], float).reshape(-1, 6)
        self.pn = np.array([p.net_id for p in pads], int)

    def who(self, q, sz, holes=True):
        """[point of q (n, 2)]: the least and the greatest net whose copper -- or (`holes`) whose hole -- keeps a via off
        there; NOBODY, -NOBODY where none does"""
        q = np.asarray(q, float).reshape(-1, 2)
        r, lo, hi = sz.via / 2 + sz.clear, np.full(len(q), NOBODY), np.full(len(q), -NOBODY)
        x, y = q[:, :1], q[:, 1:]
        got = []
        if len(self.t):
            p0, d = self.t[:, :2], self.t[:, 2:4] - self.t[:, :2]
            at = np.clip(((x - p0[:, 0]) * d[:, 0] + (y - p0[:, 1]) * d[:, 1]) / np.maximum((d * d).sum(1), 1e-18), 0.0, 1.0)
            got.append((np.hypot(x - p0[:, 0] - at * d[:, 0], y - p0[:, 1] - at * d[:, 1]) < r + self.t[:, 4] / 2, self.tn))
        if len(self.v):
            got.append((np.hypot(x - self.v[:, 0], y - self.v[:, 1]) < r + self.v[:, 2] / 2, self.vn))
        if holes and len(self.h):
            got.append((np.hypot(x - self.h[:, 0], y - self.h[:, 1]) < self.h[:, 2], self.hn))
        if len(self.p):
            u, v, (hx, hy, c, k) = x - self.p[:, 0], y - self.p[:, 1], self.p[:, 2:].T
            got.append((np.hypot(np.maximum(np.abs(u * c + v * k) - hx, 0.0), np.maximum(np.abs(v * c - u * k) - hy, 0.0)) < r, self.pn))
        for yes, net in got:
            lo, hi = np.minimum(lo, np.where(yes, net, NOBODY).min(1)), np.maximum(hi, np.where(yes, net, -NOBODY).max(1))
        return lo, hi

    def shut(self, q, net, sz, holes=True):
        """[point of q (n, 2)]: no via of `net` stands there -- by copper, or (`holes`) by a hole"""
        lo, hi = self.who(q, sz, holes)
        return (lo <= hi) & ((lo != net) | (hi != net))

    def first(self, ends, ways, net, upto, sz, own=True):
        """[end]: HOW FAR ALONG ITS WAY OUT A VIA OF `net` FIRST STANDS, mm, in half steps up to `upto`; inf where none
        does. `own`: ...and none where copper refuses it on the end itself -- several nets' stubs end at one point of a
        channel, each on its own layer, and a change a little on from there still stands among them; a hole alone only
        moves it along"""
        ends = np.asarray(ends, float).reshape(-1, 2)
        got = np.full(len(ends), np.inf)
        ask = np.nonzero(~self.shut(ends, net, sz, holes=False))[0] if own else np.arange(len(ends))
        d = np.array([(w[0] / math.hypot(*w), w[1] / math.hypot(*w)) if w and math.hypot(*w) else (0.0, 0.0) for w in ways], float).reshape(-1, 2)
        s = 0.0
        while len(ask) and s <= upto + 1e-9:
            bad = self.shut(ends[ask] + s * d[ask], net, sz)
            got[ask[~bad]] = s
            ask = ask[bad]
            ask = ask[(d[ask] != 0).any(1)]
            s += sz.step / 2
        return got


class Firsts:
    """COPPER.FIRST OF EVERY END AT ONCE, for whatever net asks: what stands on each end's way out is read once, and again only
    for the ends (`read`) something was laid or taken off beside -- within a face zone and a via's reach of them"""

    def __init__(self, copper, ends, ways, sz):
        self.sz, self.ends = sz, np.asarray(ends, float).reshape(-1, 2)
        self.ways = np.array([(w[0] / math.hypot(*w), w[1] / math.hypot(*w)) for w in ways], float).reshape(-1, 2)
        n = int((sz.zone + 1e-9) / (sz.step / 2)) + 1
        self.s = np.cumsum([0.0] + [sz.step / 2] * (n - 1))
        self.lo, self.hi = np.empty((len(self.ends), n + 1), int), np.empty((len(self.ends), n + 1), int)
        self.read(range(len(self.ends)), copper)

    def read(self, which, copper):
        """ends `which` again, off the `copper` as it stands now"""
        for i in which:
            by = copper.near(self.ends[i], self.sz.zone + 2.0)
            self.lo[i, 1:], self.hi[i, 1:] = by.who(self.ends[i] + self.s[:, None] * self.ways[i], self.sz)
            self.lo[i, :1], self.hi[i, :1] = by.who(self.ends[i], self.sz, holes=False)     # (the end's own copper)

    def of(self, net):
        """[end]: how far along its way out a via of `net` first stands, inf where none does"""
        shut = (self.lo <= self.hi) & ((self.lo != net) | (self.hi != net))
        k = np.argmin(shut[:, 1:], 1)
        return np.where(shut[:, 0] | shut[np.arange(len(k)), k + 1], np.inf, self.s[k])


HELD = 1 << 25        # bytes of a Table's steps read at once


class Table:
    """EVERY WAY OUT OF THE SOURCE AGAINST EVERY WAY INTO THE PART AT ONCE: the places a lane by exit p and entry q has for
    a change of layer. `A`, `B` [(along, across)] the edge points, along the trunk and across it; `face` the source's
    face line; `pads` [(along, across, larger half size)] of the parts in the way; `start` where the trunk starts. Built
    once a bus -- nothing in it is a lane's own; places() is asked a lane at a time."""

    def __init__(self, A, B, face, pads, sz, start):
        self.sz, self.start, self.band = sz, start, face + sz.past
        self.A, self.B = np.asarray(A, float).reshape(-1, 2), np.asarray(B, float).reshape(-1, 2)
        self.a, self.b = self.A[:, 0], self.B[:, 0]
        self.k0 = int(np.floor((self.a.min() - start) / sz.step)) - 1
        self.n = int(np.ceil((self.b.max() - start) / sz.step)) + 3 - self.k0
        # (the pads that can stand beside some way at all: between the first end and the last, and no farther to a side)
        pads, side = np.asarray(pads, float).reshape(-1, 3), np.concatenate([self.A[:, 1], self.B[:, 1]])
        w = pads[:, 2] + sz.need
        self.pads = pads[(self.a.min() < pads[:, 0] + w) & (pads[:, 0] - w < self.b.max())
                         & (side.min() < pads[:, 1] + w + sz.pitch) & (pads[:, 1] - w - sz.pitch < side.max())]
        self.far = self.places()[2] > 0                 # (a lane with a via at both its ends)

    def open(self, ps):
        """[p, q, step]: how many open steps stand before each, of the source's points `ps` (a slice). Every way with every step of it is
        gigabytes on a large part: it is read a few points at a time, and never kept"""
        sz, n, A, a, B, b = self.sz, self.n, self.A[ps], self.a[ps], self.B, self.b
        shut = np.zeros((len(A), len(B), n + 1), np.int16)
        run = np.where(b[None] > a[:, None], b[None] - a[:, None], np.inf)
        for at, off, reach in self.pads:
            t = np.clip((at - a[:, None]) / run, 0.0, 1.0)
            line = A[:, 1][:, None] + t * (B[:, 1][None] - A[:, 1][:, None])
            yes, w = beside(at, off, reach, line, a[:, None], b[None], sz)
            lo, hi = (int(np.rint((at + e * w - self.start) / sz.step)) - self.k0 for e in (-1, 1))
            lo, hi = max(lo + 1, 0), min(hi, n)             # (the steps strictly between: a change may stand on either rim)
            if lo < hi and yes.any():
                shut[..., lo] += yes
                shut[..., hi] -= yes
        np.cumsum(shut, 2, out=shut)
        out = np.zeros(shut.shape, np.int16)
        np.cumsum(shut[..., :-1] == 0, 2, dtype=np.int16, out=out[..., 1:])
        return out

    def has(self, room0=None, room1=None):
        """[p, q]: is there a place at all -- places() > 0, for less: off a first place its own window is open"""
        r0, r1 = self._off(room0, self.a), self._off(room1, self.b)
        f0, f1 = np.isfinite(r0), np.isfinite(r1)
        lo, hi = window(self.a, self.b, np.where(f0, r0, self.sz.zone), np.where(f1, r1, self.sz.zone), self.band, self.sz.step, self.start, f0)
        return np.where(f0[:, None] | f1[None], lo[:, None] <= hi[None], self.far)

    @staticmethod
    def _off(room, ends):
        return np.full(len(ends), np.inf) if room is None else np.asarray(room, float)

    def places(self, room0=None, room1=None):
        """(first, last, places) [p, q]: the steps from `start` between which a change may stand, and how many of them are
        open; 0 places where there is none. `room0` [p], `room1` [q]: the first place off that end where the lane has no
        via there (Copper.first; inf where none) -- None: a via stands at that end, or the lane is not on the pads' layer"""
        sz = self.sz
        r0, r1 = self._off(room0, self.a), self._off(room1, self.b)
        f0, f1 = np.isfinite(r0), np.isfinite(r1)
        r0, r1 = np.where(f0, r0, sz.zone), np.where(f1, r1, sz.zone)
        lo, hi = window(self.a, self.b, r0, r1, self.band, sz.step, self.start, f0)
        # (a first place's own window: a via's room on from it nothing shuts, the via there is measured)
        w0 = np.where(f0, np.rint((self.a + r0 + sz.need - self.start) / sz.step), lo - 1)
        w1 = np.where(f1, np.rint((self.b - r1 - sz.need - self.start) / sz.step), hi + 1)
        lo, hi, w0, w1 = lo[:, None].astype(int), hi[None].astype(int), w0[:, None].astype(int), w1[None].astype(int)
        m0, m1 = np.maximum(lo, w0 + 1), np.minimum(hi, w1 - 1)
        mid = np.zeros((len(self.a), len(self.b)), np.int16)
        some = max(1, HELD // (2 * len(self.b) * (self.n + 1)))
        q = np.arange(len(self.b))[None]
        for i in range(0, len(self.a), some):
            ps = slice(i, i + some)
            had, m0_, m1_ = self.open(ps), np.clip(m0[ps] - self.k0, 0, self.n), np.clip(m1 + 1 - self.k0, 0, self.n)
            p = np.arange(len(had))[:, None]
            mid[ps] = np.where(m0[ps] <= m1, had[p, q, m1_] - had[p, q, m0_], 0)
        n = np.where(m0 <= m1, mid + (m0 - lo) + (hi - m1), hi - lo + 1)
        return lo, hi, np.where(lo <= hi, n, 0)


class Gap:
    """THE WAY FROM THE SOURCE TO THE PARTS OF ONE BUS, before its lanes are laid: the trunk's frame, the pads in the way and
    what keeps a via off, read off the board as the solve will read them. `box` (x0, y0, x1, y1) the line the lanes leave
    the source by, `trunk` the unit way from it to the parts (straight out of its face where they are a group or a row part,
    whole_frame), `parts` the source's reference and the parts', `rules` the run's (track, clearance, via_size, via_drill, hole_to_hole, lane_pitch)"""

    def __init__(self, pcb, rules, box, trunk, parts):
        import types
        import board_rules
        self.sz = sz = sizes(rules['via_size'], rules['track'], rules['clearance'] + HUG_OVER)
        self.trunk = trunk
        self.start = self.along(((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)) - trunk_back(box, rules.get('lane_pitch') or LANE_PITCH)
        # (the source's face line stands at the middle of the side turned to the parts)
        cx, cy, ux, uy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2, *trunk
        self.face = self.along((box[2] if ux > 0 else box[0], cy) if abs(ux) >= abs(uy) else (cx, box[3] if uy > 0 else box[1]))
        self.pads = [(self.along((p.global_x, p.global_y)), self.across((p.global_x, p.global_y)), max(p.size_x, p.size_y) / 2)
                     for r, fp in pcb.footprints.items() if r not in parts for p in fp.pads
                     if p.pad_type != 'np_thru_hole' and any(L.endswith('.Cu') for L in p.layers)]        # (whole_frame.via_cut_items)
        drill, h2h = rules.get('via_drill', 0.0), rules.get('hole_to_hole', 0.0)
        self.hole = max(drill + h2h, sz.via + sz.clear)                             # (a via of the run off another, centre to centre)
        self.copper = Copper.on(pcb, board_rules.standing_holes(types.SimpleNamespace(
            pcb=pcb, base_vias=pcb.vias, net_key=str, cfg=types.SimpleNamespace(
                via_size=sz.via, via_drill=drill, clearance=rules['clearance'], hole_to_hole_clearance=h2h))))

    def along(self, q):
        return q[0] * self.trunk[0] + q[1] * self.trunk[1]

    def across(self, q):
        return q[1] * self.trunk[0] - q[0] * self.trunk[1]

    def table(self, ps, qs):
        """the Table of the source's points `ps` against the parts' `qs`, on the board"""
        return Table(*([(self.along(q), self.across(q)) for q in g] for g in (ps, qs)), self.face, self.pads, self.sz, self.start)

    def first(self, ends, ways, net, tracks=(), vias=()):
        """Copper.first of a lane of `net` at each of `ends`, straight on along `ways`: `tracks`, `vias` as Copper's, what
        the search has laid since"""
        c = self.copper.plus(tracks, vias, self.hole) if len(tracks) or len(vias) else self.copper
        return c.first(ends, ways, net, self.sz.zone, self.sz)
