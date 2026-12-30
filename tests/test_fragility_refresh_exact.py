#!/usr/bin/env python3
"""Fragility refresh: the field after each copper change is the one the
refresh as first written produced, array for array.

`FragilityField.refresh` (#466) carves each changed window of every pour
from the board's foreign copper, re-erodes it and rebuilds its cost rows.
Three of its costs were cut without changing what it computes:
  * the foreign copper of ALL the windows of one refresh is read in one pass
    over the board (`_carve_candidates`), where each window walked every
    segment and via on its own -- a via's window spans every pour;
  * the rows of a pour stand in strips, of which only those the window
    touches are made anew, and each net's strips are handed on as they are,
    neither joined nor sorted;
  * a pour's fill as of batch start, its fill now and its depths are one
    number a cell (`_PourState`), not three rasters;
  * the erosion depth comes from a distance transform (`_erode_depth_dt`; its
    own test holds it to the erosion rounds).
This test runs the refresh as first written (kept here, verbatim but for
names) and the current one side by side over random pours, tracks and vias
-- commits, rips, segments on layers with no pour, vias on the pour's own
net -- and requires every state's fill, depths and rows, and what every
published cache entry puts on the map, to be equal after each change.

    python3 tests/test_fragility_refresh_exact.py
"""
import math
import os
import sys
from types import SimpleNamespace

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np                                             # noqa: E402

import plane_fragility as pf                                   # noqa: E402
from kicad_parser import Segment, Via                          # noqa: E402
from routing_config import GridCoord                           # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


def erode_rounds(mask, depth):
    dist = np.zeros(mask.shape, dtype=np.int16)
    cur = mask.copy()
    for d in range(1, depth + 1):
        inner = cur.copy()
        inner[1:, :] &= cur[:-1, :]
        inner[:-1, :] &= cur[1:, :]
        inner[:, 1:] &= cur[:, :-1]
        inner[:, :-1] &= cur[:, 1:]
        band = cur & ~inner
        dist[band] = d
        cur = inner
        if not cur.any():
            break
    return dist


class FirstState:
    """An island as first written: three rasters, and its rows in one table."""

    def __init__(self, li, layer, net_id, gx0, gy0, mask, depth):
        self.li, self.layer, self.net_id, self.gx0, self.gy0 = li, layer, net_id, gx0, gy0
        self.H, self.W = mask.shape
        self.orig, self.mask, self.dist, self.rows = mask, mask.copy(), erode_rounds(mask, depth), None


class FirstField(pf.FragilityField):
    """The refresh as first written: every window walks the whole board."""

    def publish(self, nets=None):
        for net in {st.net_id for st in self.states} if nets is None else nets:
            rows = [st.rows for st in self.states if st.net_id == net and st.rows is not None and len(st.rows)]
            self.cache.pop(pf.fragility_cache_key(net), None)
            if rows:
                self.cache[pf.fragility_cache_key(net)] = pf._dedup_max(np.vstack(rows))

    def _carve_window_first(self, st, pcb_data, wj0, wj1, wi0, wi1):
        step = self.coord.grid_step
        win = st.orig[wj0:wj1, wi0:wi1].copy()
        wx0, wy0 = self.coord.to_float(st.gx0 + wi0, st.gy0 + wj0)
        wx1, wy1 = self.coord.to_float(st.gx0 + wi1, st.gy0 + wj1)
        marg = self.carve_r_mm + 1.0
        for s in pcb_data.segments:
            if s.net_id == st.net_id or s.layer != st.layer:
                continue
            if max(s.start_x, s.end_x) < wx0 - marg or \
               min(s.start_x, s.end_x) > wx1 + marg or \
               max(s.start_y, s.end_y) < wy0 - marg or \
               min(s.start_y, s.end_y) > wy1 + marg:
                continue
            r = max(1, int(round((s.width / 2.0 + self.carve_r_mm) / step)))
            n = max(1, int(math.hypot(s.end_x - s.start_x,
                                      s.end_y - s.start_y) / step))
            for t in range(n + 1):
                x = s.start_x + (s.end_x - s.start_x) * t / n
                y = s.start_y + (s.end_y - s.start_y) * t / n
                gi, gj = self.coord.to_grid(x, y)
                self._stamp_disc(win, gj - st.gy0 - wj0, gi - st.gx0 - wi0, r)
        for v in pcb_data.vias:
            if v.net_id == st.net_id:
                continue
            if not (wx0 - marg <= v.x <= wx1 + marg and
                    wy0 - marg <= v.y <= wy1 + marg):
                continue
            r = max(1, int(round((v.size / 2.0 + self.carve_r_mm) / step)))
            gi, gj = self.coord.to_grid(v.x, v.y)
            self._stamp_disc(win, gj - st.gy0 - wj0, gi - st.gx0 - wi0, r)
        st.mask[wj0:wj1, wi0:wi1] = win

    def _regen_rows_window_first(self, st, wj0, wj1, wi0, wi1):
        sub_mask = st.mask[wj0:wj1, wi0:wi1]
        sub_dist = st.dist[wj0:wj1, wi0:wi1]
        emitted = sub_mask & (sub_dist > 0)
        jj, ii = np.nonzero(emitted)
        if len(jj):
            frag = 1.0 - (sub_dist[jj, ii].astype(np.float64) - 1) / self.depth
            costs = np.maximum(1, (frag * CELL_COST).astype(np.int32))
            new = np.column_stack([
                np.full(len(jj), st.li, dtype=np.int32),
                (ii + wi0 + st.gx0).astype(np.int32),
                (jj + wj0 + st.gy0).astype(np.int32),
                costs,
            ])
        else:
            new = None
        old = st.rows
        if old is None or len(old) == 0:
            st.rows = new
            return
        gx_lo, gx_hi = st.gx0 + wi0, st.gx0 + wi1
        gy_lo, gy_hi = st.gy0 + wj0, st.gy0 + wj1
        keep = ~((old[:, 2] >= gy_lo) & (old[:, 2] < gy_hi)
                 & (old[:, 1] >= gx_lo) & (old[:, 1] < gx_hi))
        kept = old[keep]
        if new is None:
            st.rows = kept
        elif len(kept):
            st.rows = np.concatenate([kept, new])
        else:
            st.rows = new

    def refresh(self, pcb_data, segments, vias):
        boxes = {}
        allv = []
        for s in (segments or ()):
            li = None
            for st in self.states:
                if st.layer == s.layer:
                    li = st.li
                    break
            if li is None:
                continue
            b = boxes.setdefault(li, [np.inf, np.inf, -np.inf, -np.inf])
            b[0] = min(b[0], s.start_x, s.end_x); b[1] = min(b[1], s.start_y, s.end_y)
            b[2] = max(b[2], s.start_x, s.end_x); b[3] = max(b[3], s.start_y, s.end_y)
        for v in (vias or ()):
            allv.append((v.x, v.y))
        if not boxes and not allv:
            return
        pad_mm = self.carve_r_mm + self.depth * self.coord.grid_step
        changed = set()
        for st in self.states:
            bb = [np.inf, np.inf, -np.inf, -np.inf]
            if st.li in boxes:
                b = boxes[st.li]
                bb = [min(bb[0], b[0]), min(bb[1], b[1]),
                      max(bb[2], b[2]), max(bb[3], b[3])]
            for (vx, vy) in allv:
                bb = [min(bb[0], vx), min(bb[1], vy),
                      max(bb[2], vx), max(bb[3], vy)]
            if bb[0] is np.inf or bb[0] == np.inf:
                continue
            gi0, gj0 = self.coord.to_grid(bb[0] - pad_mm, bb[1] - pad_mm)
            gi1, gj1 = self.coord.to_grid(bb[2] + pad_mm, bb[3] + pad_mm)
            wi0 = max(0, gi0 - st.gx0); wi1 = min(st.W, gi1 - st.gx0 + 1)
            wj0 = max(0, gj0 - st.gy0); wj1 = min(st.H, gj1 - st.gy0 + 1)
            if wi0 >= wi1 or wj0 >= wj1:
                continue
            ci0 = max(0, wi0 - self.depth); ci1 = min(st.W, wi1 + self.depth)
            cj0 = max(0, wj0 - self.depth); cj1 = min(st.H, wj1 + self.depth)
            self._carve_window_first(st, pcb_data, cj0, cj1, ci0, ci1)
            dist = erode_rounds(st.mask[cj0:cj1, ci0:ci1], self.depth)
            st.dist[wj0:wj1, wi0:wi1] = dist[wj0 - cj0:wj1 - cj0,
                                             wi0 - ci0:wi1 - ci0]
            self._regen_rows_window_first(st, cj0, cj1, ci0, ci1)
            changed.add(st.net_id)
        if changed:
            self.publish(changed)
            self.refreshes += 1


LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
CELL_COST = 400


def states(rng, depth):
    """Pours: a few islands a layer (two nets share In2.Cu, one net has two
    overlapping islands), each a filled blob with holes: [(what an island is
    made of, its fill)]."""
    out = []
    spec = [(0, 'F.Cu', 1), (1, 'In1.Cu', 1), (2, 'In2.Cu', 2), (2, 'In2.Cu', 3),
            (3, 'B.Cu', 1), (3, 'B.Cu', 1)]
    for li, layer, net in spec:
        gx0, gy0 = int(rng.integers(0, 60)), int(rng.integers(0, 60))
        H, W = int(rng.integers(40, 110)), int(rng.integers(40, 110))
        m = np.ones((H, W), dtype=bool)
        for _ in range(int(rng.integers(2, 9))):
            j, i = int(rng.integers(0, H)), int(rng.integers(0, W))
            m[max(0, j - 3):j + 4, max(0, i - 2):i + 3] = False
        m[:, :2] = False
        out.append(((li, layer, net, gx0, gy0), m))
    return out


def rand_seg(rng, nets):
    x = float(rng.uniform(0, 16)); y = float(rng.uniform(0, 16))
    L = float(rng.uniform(0, 4)); a = float(rng.uniform(0, 2 * math.pi))
    return Segment(round(x, 3), round(y, 3), round(x + L * math.cos(a), 3),
                   round(y + L * math.sin(a), 3),
                   float(rng.choice([0.15, 0.2, 0.5])),
                   str(rng.choice(LAYERS + ['User.1'])), int(rng.choice(nets)))


def rand_via(rng, nets):
    return Via(round(float(rng.uniform(0, 16)), 3),
               round(float(rng.uniform(0, 16)), 3),
               float(rng.choice([0.4, 0.6])), 0.2, ['F.Cu', 'B.Cu'],
               int(rng.choice(nets)))


def in_order(rows):
    return rows[np.lexsort((rows[:, 3], rows[:, 2], rows[:, 1], rows[:, 0]))]


def same_field(a, b):
    """the field as first written, `a`, and `b` hold the same"""
    for sa, sb in zip(a.states, b.states):
        if not (np.array_equal(sa.orig, sb.cells & sb.orig != 0)
                and np.array_equal(sa.mask, sb.cells & sb.mask != 0)
                and np.array_equal(sa.dist, sb.cells & (sb.orig - 1))):
            return False
        rows = np.vstack(sb.strips)
        if len(rows) != (0 if sa.rows is None else len(sa.rows)) or len(rows) and not np.array_equal(in_order(sa.rows), in_order(rows)):
            return False
    if a.cache.keys() != b.cache.keys():
        return False
    for k in a.cache:
        once, = b.cache[k].once_each()
        if once.dtype != np.int32 or not np.array_equal(in_order(a.cache[k]), in_order(once)):
            return False
        if [t.dtype for t in b.cache[k].tables()] != [np.dtype(np.int32)] * len(b.cache[k].tables()):
            return False
    return True


def main():
    rng = np.random.default_rng(20261207)
    coord = GridCoord(0.1)
    depth = 6
    nets = [1, 2, 3, 7, 8, 9]
    changes = equal = touched = 0
    for trial in range(14):
        base = states(rng, depth)
        fa = FirstField([FirstState(*at, m.copy(), depth) for at, m in base], coord, depth, 0.25, {})
        fb = pf.FragilityField([pf._PourState(*at, m.copy(), depth, CELL_COST) for at, m in base], coord, depth, 0.25, {})
        for st in fa.states:
            fa._regen_rows_window_first(st, 0, st.H, 0, st.W)
        for f in (fa, fb):
            f.publish()
        pcb = SimpleNamespace(segments=[rand_seg(rng, nets) for _ in range(60)],
                              vias=[rand_via(rng, nets) for _ in range(15)])
        for step in range(10):
            if rng.random() < 0.6 or len(pcb.segments) < 10:
                segs = [rand_seg(rng, nets) for _ in range(int(rng.integers(0, 6)))]
                vias = [rand_via(rng, nets) for _ in range(int(rng.integers(0, 3)))]
                pcb.segments.extend(segs)
                pcb.vias.extend(vias)
            else:       # a rip: the copper leaves, then the refresh sees it gone
                k = int(rng.integers(0, len(pcb.segments) - 5))
                segs = pcb.segments[k:k + 5]
                del pcb.segments[k:k + 5]
                vias = pcb.vias[:1]
                del pcb.vias[:1]
            before = fa.refreshes
            fa.refresh(pcb, segs, vias)
            fb.refresh(pcb, segs, vias)
            changes += 1
            touched += fa.refreshes > before
            ok = same_field(fa, fb) and fa.refreshes == fb.refreshes
            equal += ok
            if not ok:
                print(f'    trial {trial} change {step}: fields differ')
    check('every refresh leaves the field the first refresh left',
          equal == changes, f'{equal}/{changes} changes ({touched} carved)')
    check('the changes carve pours', touched > changes // 2,
          f'{touched}/{changes}')

    if FAILS:
        print(f'FAILED: {FAILS}')
        sys.exit(1)
    print('test_fragility_refresh_exact: OK')


if __name__ == '__main__':
    main()
