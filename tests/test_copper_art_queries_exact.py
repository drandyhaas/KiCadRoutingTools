#!/usr/bin/env python3
"""The copper queries that skip the board's immutable art, or re-check the
copper once per scope instead of once per query, answer exactly as the full
scans did. Checks, on esp_prog (filled copper art) with synthetic tracks and
vias of several nets added:

1. plane_pad_tap's tap index, split into the art's once-built map and the
   rest, returns for every window the same items, in the same order, as one
   map over every segment (_query_bucket on segments, vias and pads); again
   after a track is removed and two added, with the art's map reused.
2. _real_fill_point with `copper=_FillPointCopper(...)` (reach-box
   prefilter) gives the same verdict as the full scan, over a grid of
   points and three margins.
3. check_drc.filled_graphic_shapes over one net's segments (in board order)
   is that net's part of the whole-board answer, shape for shape and member
   for member.
4. single_ended_routing.fixed_copper: inside the scope a query reuses the
   cache checked at its entry; a track added inside the scope is still seen
   (the cheap part of the key changes); the scope restores on exit and nests.
5. A cache pinned to a net (`_foreign_seg_arr_pin`, as smoothing pins it
   after splicing that net): every query about that net gives what a cold
   rebuild gives, and a query about another net sees the spliced copper.
6. pcb_modification._connector_clear's reach-box prefilter gives the full
   scan's verdict for random connectors, with and without net classes.
7. check_weird.via_support_parts with `reach` (net_seg_reach) returns what
   the full loop returns, for every via of every net and for probes
   dropped on the art.
8. connectivity.endpoint_reaches_via (distance tested first) answers as the
   layer-first order did.
9. obstacle_map.copper_snapshot holds the same fields under the same keys;
   art stands for itself, every other item is a copy.
10. single_ended_routing._identify_blocking_obstacles builds the same grid
    rows and lifted rows as the per-segment to_grid loop it replaces.
11. obstacle_map._drop_own_pad_via_sites (pad-box prefilter) keeps the same
    cells, in the same rows, as the per-cell scan -- on tigard's and
    orangecrab's custom-polygon pads and plain ones.
12. obstacle_map._compute_net_tie_corridors' memo: a declared tie on a
    two-pad part gives the corridors the build computes, and a second build
    is served the same object; a changed clearance is a new entry.
13. single_ended_routing._copper_snapshot (the art's rows kept, the rest
    read per rebuild) gives the per-item build's arrays and lift rows, in
    list order; again after a track is removed and two added (the art's
    rows reused), and with an art object listed twice; and inside
    spliced_copper, which reads each track once, through splice after splice.
14. The foreign-copper digest moves when an item is swapped in place and when
    a layer rewrite is noted, and not otherwise.
15. connectivity._segments_by_net groups as the per-segment loop does, list
    order kept, for several net sets and an odd (non-integer) net id.
16. connectivity._net_stub_ends_key: two keys are equal exactly when the
    one-tuple key was, across reorderings and field edits of art and tracks.
17. net_queries.get_chip_pad_positions (attach points read for the chip
    parts' nets only) answers as the whole-board walk did, before and after
    copper is added, for both package gates.
18. A net whose copper counts as its partner's own on a view of the board
    (`_own_too`) is as good as gone from it: every distance is that on a board
    without it.
19. pcb_modification.track_clears_fn says the same of a track where it looks
    the vias, the holes and the keep-outs near it up by place (inside
    spliced_copper) as where it asks them all.

    python3 tests/test_copper_art_queries_exact.py
"""
import copy
import dataclasses
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import plane_pad_tap as ppt  # noqa: E402
import single_ended_routing as ser  # noqa: E402
from check_drc import filled_graphic_shapes  # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb  # noqa: E402
from plane_region_connector import _FillPointCopper, _real_fill_point  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def board():
    pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb'))
    rnd = random.Random(7)
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    nets = sorted(n for n in pcb.nets if n)[:6]
    for _ in range(300):
        ax, ay = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
        pcb.segments.append(Segment(ax, ay, ax + rnd.uniform(-6, 6), ay + rnd.uniform(-6, 6),
                                    rnd.choice((0.15, 0.25, 0.5)), rnd.choice(('F.Cu', 'B.Cu')),
                                    rnd.choice(nets)))
    for _ in range(80):
        pcb.vias.append(Via(rnd.uniform(x0, x1), rnd.uniform(y0, y1), rnd.choice((0.45, 0.6)),
                            0.3, ['F.Cu', 'B.Cu'], rnd.choice(nets)))
    # more art: the board's filled shapes repeated across it, interleaved
    # with the tracks in the segment list
    art = [s for s in pcb.segments if getattr(s, 'graphic', False)]
    for k in range(40):
        dx, dy = rnd.uniform(-20, 20), rnd.uniform(-20, 20)
        ring = tuple((x + dx, y + dy) for x, y in art[0].graphic_ring)
        for s in art:
            c = dataclasses.replace(s, start_x=s.start_x + dx, start_y=s.start_y + dy,
                                    end_x=s.end_x + dx, end_y=s.end_y + dy, graphic_ring=ring)
            pcb.segments.insert(rnd.randrange(len(pcb.segments) + 1), c)
    return pcb, nets


def reference_tap_index(pcb):
    """plane_pad_tap's index as one map over every segment (before the split)."""
    seg_b = {}
    for s in pcb.segments:
        for k in ppt._seg_index_cells(s):
            seg_b.setdefault(k, []).append(s)
    _s, via_b, pad_b = ppt._build_tap_spatial_index(pcb)
    return seg_b, via_b, pad_b


def windows(pcb, step=3.0, half=4.0):
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    x = x0
    while x <= x1:
        y = y0
        while y <= y1:
            yield x - half, y - half, x + half, y + half
            y += step
        x += step


def ident(item):
    return (item[0], id(item[1])) if isinstance(item, tuple) else id(item)


def same_queries(pcb, label):
    ref = reference_tap_index(pcb)
    new = ppt._build_tap_spatial_index(pcb)
    bad = 0
    n = 0
    for w in windows(pcb):
        for rb, nb in zip(ref, new):
            n += 1
            # a pad's entry is a (net, pad) tuple made per build: compare its parts
            a = [ident(i) for i in ppt._query_bucket(rb, *w)]
            b = [ident(i) for i in ppt._query_bucket(nb, *w)]
            if a != b:
                bad += 1
    check(f"tap index {label}: every window's segments, vias and pads in the same order",
          bad == 0 and n > 0, f"{bad} of {n} differ")


def test_tap_index(pcb):
    art = [s for s in pcb.segments if getattr(s, 'graphic', False)]
    check("the board carries copper art", len(art) > 0, f"{len(art)} art segments")
    same_queries(pcb, 'as built')
    art_map = pcb._tap_art_index[1]
    rest = ppt._build_tap_spatial_index(pcb)[0].rest
    check("the merge runs: cells hold both art and tracks",
          sum(1 for k in art_map if k in rest) > 5)
    work = copy.copy(pcb)
    work.segments = list(pcb.segments)
    del work.segments[len(work.segments) - 5]
    work.segments.append(Segment(10, 10, 20, 12, 0.2, 'F.Cu', 1))
    work.segments.append(Segment(12, 30, 25, 31, 0.2, 'B.Cu', 2))
    same_queries(work, 'after a track removed and two added')
    check("the art's map is reused across the rebuild",
          work._tap_art_index[1] is art_map)


def test_fill_point(pcb, nets):
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    outline = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    bad = n = 0
    agree_false = 0
    for layer in ('F.Cu', 'B.Cu'):
        for net in nets[:3]:
            fc = _FillPointCopper(pcb, net, layer)
            for m in (0.1, 0.25, 0.6):
                for i in range(40):
                    for j in range(30):
                        pt = (x0 + (x1 - x0) * i / 39, y0 + (y1 - y0) * j / 29)
                        a = _real_fill_point(pt, net, pcb, [outline], layer, m)
                        b = _real_fill_point(pt, net, pcb, [outline], layer, m, copper=fc)
                        n += 1
                        bad += a != b
                        agree_false += (not a) and (not b)
    check("fill point: the prefiltered verdict equals the full scan's at every point",
          bad == 0, f"{bad} of {n} differ")
    check("fill point: the comparison exercises rejections", agree_false > 100,
          f"{agree_false} rejected")


def test_filled_shapes(pcb):
    whole = filled_graphic_shapes(pcb)
    for net in sorted({s.net_id for s in pcb.segments}):
        own = [s for s in pcb.segments if s.net_id == net]
        sub = filled_graphic_shapes(pcb, own)
        ref = [sh for sh in whole if sh.net_id == net]
        same = (len(sub) == len(ref) and all(
            (a.ring, a.layer, a.net_id, a.owner_ref) == (b.ring, b.layer, b.net_id, b.owner_ref)
            and [id(m) for m in a.members] == [id(m) for m in b.members]
            for a, b in zip(sub, ref)))
        if not same:
            check(f"filled shapes of net {net}", False)
            return
    check("filled shapes over one net's segments = that net's whole-board shapes",
          len(whole) > 0, f"{len(whole)} shapes")


def test_fixed_copper(pcb):
    work = copy.copy(pcb)
    work.segments = list(pcb.segments)
    work._foreign_seg_arr_cache = None
    layer = 'F.Cu'
    probe = (1, 500.0, 500.0, 501.0, 500.0)    # clear of the synthetic copper

    def dist():
        n, x1, y1, x2, y2 = probe
        return ser._seg_foreign_seg_dist(work, n, x1, y1, x2, y2, layer)
    before = dist()
    with ser.fixed_copper(work):
        cache = work._foreign_seg_arr_cache
        inside = dist()
        check("fixed_copper: a query reuses the cache checked at entry",
              work._foreign_seg_arr_cache is cache and inside == before)
        with ser.fixed_copper(work):
            check("fixed_copper: nests", work._foreign_seg_arr_fixed is not None)
        check("fixed_copper: the inner scope leaves the outer one open",
              work._foreign_seg_arr_fixed is not None)
        work.segments.append(Segment(500.0, 500.3, 501.0, 500.3, 0.2, layer, 99))
        after = dist()
        check("fixed_copper: a track added inside the scope is still seen",
              after < before, f"{before:.3f} -> {after:.3f}")
    check("fixed_copper: closed on exit", work._foreign_seg_arr_fixed is None)


def test_pin(pcb, nets):
    work = copy.copy(pcb)
    work.segments = list(pcb.segments)
    work._foreign_seg_arr_cache = None
    work._foreign_seg_arr_trust = True
    rnd = random.Random(11)
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    probes = [(rnd.uniform(x0, x1), rnd.uniform(y0, y1)) for _ in range(150)]

    def dists(net):
        out = []
        for (px, py) in probes:
            for layer in ('F.Cu', 'B.Cu'):
                out.append(ser._seg_foreign_seg_dist(work, net, px, py, px + 0.7, py + 0.4, layer))
        return out
    n, m = nets[0], nets[1]
    dists(n)                                  # cache built
    # splice net n: drop two of its tracks, add two new ones, new list
    mine = [s for s in work.segments if s.net_id == n and not getattr(s, 'graphic', False)][:2]
    rm = {id(s) for s in mine}
    work.segments = [s for s in work.segments if id(s) not in rm] + [
        Segment(x0 + 3, y0 + 3, x0 + 9, y0 + 5, 0.25, 'F.Cu', n),
        Segment(x0 + 5, y0 + 8, x0 + 12, y0 + 8, 0.25, 'B.Cu', n)]
    work._foreign_seg_arr_pin = n
    cached = work._foreign_seg_arr_cache
    pinned = dists(n)
    check("pin: a query about the pinned net serves the kept cache",
          work._foreign_seg_arr_cache is cached)
    other = dists(m)
    check("pin: a query about another net rebuilds", work._foreign_seg_arr_cache is not cached)
    work._foreign_seg_arr_pin = None
    work._foreign_seg_arr_cache = None
    cold_n = dists(n)
    work._foreign_seg_arr_cache = None
    cold_m = dists(m)
    check("pin: the pinned net's answers equal a cold rebuild's", pinned == cold_n,
          f"{sum(a != b for a, b in zip(pinned, cold_n))} differ")
    check("pin: another net's answers see the splice", other == cold_m,
          f"{sum(a != b for a, b in zip(other, cold_m))} differ")
    check("pin: the probes reach copper", sum(1 for d in cold_m if d < 1e8) > 20)


def test_connector_clear(pcb, nets):
    import pcb_modification as pm
    rnd = random.Random(5)
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    real = pm._connector_candidates
    bad = n = refused = 0
    for nc in (None, {nets[1]: 0.3, nets[2]: 0.2}):
        for _ in range(400):
            ax, ay = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
            bx, by = ax + rnd.uniform(-1.5, 1.5), ay + rnd.uniform(-1.5, 1.5)
            args = (ax, ay, bx, by, rnd.choice((0.15, 0.25)), rnd.choice(('F.Cu', 'B.Cu')),
                    rnd.choice(nets), pcb, rnd.choice((0.1, 0.2)))
            fast = pm._connector_clear(*args, net_clearances=nc)
            pm._connector_candidates = lambda *a, **k: None
            try:
                full = pm._connector_clear(*args, net_clearances=nc)
            finally:
                pm._connector_candidates = real
            n += 1
            bad += fast != full
            refused += not full
    check("connector clear: the prefiltered verdict equals the full scan's", bad == 0,
          f"{bad} of {n} differ")
    check("connector clear: the comparison exercises refusals", refused > 50, f"{refused} refused")


def test_via_support(pcb):
    from check_weird import via_support_parts, net_seg_reach
    from kicad_parser import Via as V
    layers = list(pcb.board_info.copper_layers)
    rnd = random.Random(9)
    bad = n = supported = 0
    for net in sorted({s.net_id for s in pcb.segments}):
        segs = [s for s in pcb.segments if s.net_id == net]
        vias = [v for v in pcb.vias if v.net_id == net]
        x0, y0, x1, y1 = pcb.board_info.board_bounds
        probes = vias + [V(s.start_x + rnd.uniform(-0.3, 0.3), s.start_y + rnd.uniform(-0.3, 0.3),
                           0.6, 0.3, ['F.Cu', 'B.Cu'], net) for s in rnd.sample(segs, min(40, len(segs)))]
        reach = net_seg_reach(segs)
        for v in probes:
            a = via_support_parts(v, segs, [], [], layers)
            b = via_support_parts(v, segs, [], [], layers, reach)
            n += 1
            bad += (a[0], a[1], list(a[2].items())) != (b[0], b[1], list(b[2].items()))
            supported += bool(a[2])
    check("via support: the prefiltered parts equal the full loop's, in order", bad == 0,
          f"{bad} of {n} differ")
    check("via support: the comparison exercises support", supported > 50, f"{supported} supported")


def test_endpoint_via():
    import math as _m
    from connectivity import endpoint_reaches_via, via_copper_layers, COINCIDENCE_TOL
    rnd = random.Random(4)
    cl = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']

    def old(x, y, r, v, layers):
        if not (set(layers) & via_copper_layers(v, cl)):
            return False
        vr = (getattr(v, 'size', 0.6) if getattr(v, 'size', None) is not None else 0.6) / 2.0
        return _m.hypot(x - v.x, y - v.y) <= max(vr + r - 1e-6, COINCIDENCE_TOL)
    bad = hits = 0
    for _ in range(20000):
        v = Via(rnd.uniform(0, 2), rnd.uniform(0, 2), rnd.choice((0.0, 0.3, 0.6)), 0.2,
                rnd.choice((['F.Cu', 'B.Cu'], ['F.Cu', 'In1.Cu'], ['In2.Cu', 'B.Cu'])), 1)
        if rnd.random() < 0.5:
            v.via_type = 'blind'
        args = (rnd.uniform(0, 2), rnd.uniform(0, 2), rnd.choice((0.0, 0.1, 0.2)), v,
                (rnd.choice(cl),))
        a, b = old(*args), endpoint_reaches_via(*args, cl)
        bad += a != b
        hits += a
    check("endpoint reaches via: same answers, distance first", bad == 0 and hits > 500,
          f"{bad} differ, {hits} reach")


def test_snapshot(pcb):
    from obstacle_map import copper_snapshot
    snap = copper_snapshot(pcb)
    keys = 0
    same = True
    for k, objs in snap.items():
        keys += 1
        for o in objs:
            if getattr(o, 'graphic', False):
                same &= any(o is s for s in pcb.segments)
            else:
                same &= not any(o is s for s in pcb.segments) and not any(o is v for v in pcb.vias)
    ref = {}
    import obstacle_map as om
    for objs, keyf in ((pcb.segments, om._segment_copper_key), (pcb.vias, om._via_copper_key)):
        for o in objs:
            ref.setdefault(keyf(o), []).append(o)
    check("snapshot: the same keys with the same counts",
          {k: len(v) for k, v in snap.items()} == {k: len(v) for k, v in ref.items()})
    check("snapshot: art stands for itself, all else is a copy", same and keys > 0)


def test_blockers(pcb):
    import numpy as np
    from routing_config import GridRouteConfig, GridCoord
    from obstacle_map import build_layer_map
    from check_drc import graphic_own_pad_nets
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1)
    work = copy.copy(pcb)
    work._blockid_geom_memo = None
    work._copper_epoch = 12345
    ser._identify_blocking_obstacles([(10, 10, 0)], work, cfg, current_net_id=nets_first(pcb))
    segs_all, vias_all, _pads, lifts = work._blockid_geom_memo[1:5]
    coord = GridCoord(cfg.grid_step)
    lm = build_layer_map(cfg.layers)
    own = graphic_own_pad_nets(work)
    rows, ref_lifts = [], {}
    for s in work.segments:
        li = lm.get(s.layer)
        if li is None:
            continue
        g1, g2 = coord.to_grid(s.start_x, s.start_y), coord.to_grid(s.end_x, s.end_y)
        if own.get(id(s)):
            ref_lifts[len(rows)] = own[id(s)]
        rows.append((*g1, *g2, li, s.net_id))
    vrows = [(*coord.to_grid(v.x, v.y), v.net_id) for v in work.vias]
    check("blockers: segment rows as the to_grid loop built them",
          np.array_equal(segs_all, np.asarray(rows, dtype=np.int64)), f"{len(rows)} rows")
    check("blockers: via rows as before", np.array_equal(vias_all, np.asarray(vrows, dtype=np.int64)))
    check("blockers: the same lifted rows", lifts == ref_lifts, f"{len(ref_lifts)} lifted")


def test_drop_own_pad(boards):
    import numpy as np
    from check_drc import point_to_pad_distance
    from obstacle_map import _drop_own_pad_via_sites
    from routing_config import GridCoord

    def reference(spans, pcb, ref, net_ids, coord):
        fp = pcb.footprints.get(ref)
        pads = [p for p in (fp.pads if fp is not None else ()) if p.net_id in net_ids]
        if not pads:
            return spans
        cells, dropped = [], False
        for gx, lo, hi in spans.tolist():
            for gy in range(lo, hi + 1):
                x, y = coord.to_float(gx, gy)
                if any(point_to_pad_distance(x, y, p) <= 0.0 for p in pads):
                    dropped = True
                else:
                    cells.append((gx, gy, gy))
        if not dropped:
            return spans
        return np.array(cells, dtype=np.int32).reshape(-1, 3)
    rnd = random.Random(2)
    bad = n = custom = changed = 0
    for pcb in boards:
        for ref, fp in pcb.footprints.items():
            pads = [p for p in fp.pads if p.net_id]
            has_custom = any(getattr(p, 'polygons', None) for p in pads)
            if not pads or (not has_custom and rnd.random() > 0.25):
                continue
            custom += has_custom
            for step in (0.05, 0.1):
                coord = GridCoord(step)
                p0 = rnd.choice(pads)
                gx0, gy0 = coord.to_grid(p0.global_x, p0.global_y)
                spans = np.array([(gx0 + dx, gy0 - 12, gy0 + 12) for dx in range(-12, 13)],
                                 dtype=np.int32)
                nets = {p.net_id for p in pads}
                a = reference(spans, pcb, ref, nets, coord)
                b = _drop_own_pad_via_sites(spans, pcb, ref, nets, coord)
                n += 1
                same = (a is spans and b is spans) or (a is not spans and b is not spans
                                                        and np.array_equal(a, b))
                bad += not same
                changed += a is not spans
    check("drop own-pad via sites: the same cells in the same rows",
          bad == 0 and changed > 20 and custom > 0,
          f"{bad} of {n} differ, {changed} dropped cells, {custom} parts with custom pads")


def test_tie_memo(pcb):
    import obstacle_map as om
    from routing_config import GridRouteConfig, GridCoord
    work = copy.copy(pcb)
    work.footprints = {k: copy.copy(v) for k, v in pcb.footprints.items()}
    tie = next((r for r, fp in work.footprints.items()
                if len(fp.pads) == 2 and fp.pads[0].net_id and fp.pads[1].net_id
                and fp.pads[0].net_id != fp.pads[1].net_id), None)
    check("tie memo: a two-pad part to tie", tie is not None)
    if tie is None:
        return
    work.footprints[tie].net_tie_groups = [[p.pad_number for p in work.footprints[tie].pads]]
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.05, clearance=0.15)
    coord = GridCoord(cfg.grid_step)
    om._TIE_CORRIDOR_MEMO.clear()
    ref = om._compute_net_tie_corridors_impl(work, cfg, coord)
    a = om._compute_net_tie_corridors(work, cfg, coord)
    b = om._compute_net_tie_corridors(work, cfg, coord)
    def norm(c):
        return {(k, pad): sorted(cells) for k, v in c.items() for pad, cells in v.items()}
    check("tie memo: the corridors the build computes", norm(a) == norm(ref) and bool(ref),
          f"{sum(len(cells) for v in ref.values() for cells in v.values())} cells")
    check("tie memo: a second build is served the same result", b is a)
    cfg2 = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.05, clearance=0.2)
    c = om._compute_net_tie_corridors(work, cfg2, coord)
    check("tie memo: another clearance is another entry",
          c is not a and norm(c) == norm(om._compute_net_tie_corridors_impl(work, cfg2, coord)))


def reference_snapshot(pcb_data):
    """The per-item build _copper_snapshot replaces (copied as it was)."""
    import numpy as np
    segs = pcb_data.segments
    lay = np.asarray([s.layer for s in segs], dtype=object)
    s_nid = np.asarray([s.net_id for s in segs], dtype=np.int64)
    s_ax = np.asarray([s.start_x for s in segs], dtype=float)
    s_ay = np.asarray([s.start_y for s in segs], dtype=float)
    s_bx = np.asarray([s.end_x for s in segs], dtype=float)
    s_by = np.asarray([s.end_y for s in segs], dtype=float)
    s_hw = np.asarray([(s.width if s.width > 0 else 0.0) / 2.0 for s in segs], dtype=float)
    vias = pcb_data.vias
    v_nid = np.asarray([v.net_id for v in vias], dtype=np.int64)
    v_x = np.asarray([v.x for v in vias], dtype=float)
    v_y = np.asarray([v.y for v in vias], dtype=float)
    v_hw = np.asarray([(v.size if getattr(v, 'size', 0) and v.size > 0 else 0.0) / 2.0
                       for v in vias], dtype=float)
    g_idx = [i for i, s in enumerate(segs) if getattr(s, 'graphic', False)]
    g_lift = []
    if g_idx:
        own = ser._cached_own_pad_nets(pcb_data, (id(segs), id(getattr(pcb_data, 'footprints', None)),
                                                  len(g_idx), sum(id(segs[i]) for i in g_idx)))
        for i in g_idx:
            lift = own.get(id(segs[i]))
            if lift:
                g_lift.append((i, lift))
    return (lay, s_nid, s_ax, s_ay, s_bx, s_by, s_hw, v_nid, v_x, v_y, v_hw, g_lift)


def same_snapshot(a, b):
    import numpy as np
    return (all(x.dtype == y.dtype and x.shape == y.shape and np.array_equal(x, y)
                for x, y in zip(a[:11], b[:11])) and a[11] == b[11])


def test_art_snapshot(pcb):
    work = copy.copy(pcb)
    work.segments = list(pcb.segments)
    work._foreign_art_cols_cache = None
    snap = ser._copper_snapshot(work)
    ref = reference_snapshot(work)
    check("art snapshot: the per-item build's arrays and lift rows",
          snap is not None and same_snapshot(snap, ref),
          f"{len(work.segments)} segments, {len(ref[11])} lift rows")
    memo = work._foreign_art_cols_cache
    tracks = [i for i, s in enumerate(work.segments) if not getattr(s, 'graphic', False)]
    del work.segments[tracks[len(tracks) // 2]]
    work.segments.append(Segment(10.0, 10.0, 12.0, 10.5, 0.2, 'F.Cu', nets_first(pcb)))
    work.segments.insert(3, Segment(11.0, 12.0, 13.0, 12.5, 0.3, 'B.Cu', nets_first(pcb)))
    snap = ser._copper_snapshot(work)
    check("art snapshot: after a track removed and two added, the art's rows reused",
          work._foreign_art_cols_cache is memo and same_snapshot(snap, reference_snapshot(work)))
    art = next(s for s in work.segments if getattr(s, 'graphic', False))
    work.segments.insert(7, art)
    snap = ser._copper_snapshot(work)
    check("art snapshot: an art object listed twice",
          work._foreign_art_cols_cache[4] is None and same_snapshot(snap, reference_snapshot(work)))
    work.segments.remove(art)
    rnd, n, ok, read = random.Random(3), nets_first(pcb), True, 0
    with ser.spliced_copper(work):
        for k in range(60):
            gone = {id(s) for s in rnd.sample([s for s in work.segments if not getattr(s, 'graphic', False)], 2)}
            work.segments = [s for s in work.segments if id(s) not in gone] + [
                Segment(10.0 + k, 10.0, 12.0 + k, 10.5, 0.2, rnd.choice(['F.Cu', 'B.Cu']), n) for _ in range(rnd.randint(0, 4))]
            ok &= same_snapshot(ser._copper_snapshot(work), reference_snapshot(work))
        read = len(work._read_tracks.tracks)
    check("art snapshot: inside spliced_copper, through 60 splices, each track read once",
          ok and read < 2 * len(work.segments) and work._read_tracks is None, f"{read} read, {len(work.segments)} segments")


def test_own_too(pcb, nets):
    rnd = random.Random(7)
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    bad = nearer = 0
    for own, partner in [(a, b) for a in nets[:6] for b in nets[:6] if a != b]:
        view, less = copy.copy(pcb), copy.copy(pcb)
        view._own_too = partner
        less.segments = [s for s in pcb.segments if s.net_id != partner]
        less.vias = [v for v in pcb.vias if v.net_id != partner]
        less.pads_by_net = {n: ps for n, ps in pcb.pads_by_net.items() if n != partner}
        for b in (view, less):
            for name in [n for n in vars(b) if n.startswith('_foreign_')]:
                delattr(b, name)
        for _ in range(60):
            q = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
            line, layer = (own, *q, q[0] + rnd.uniform(-3, 3), q[1] + rnd.uniform(-3, 3)), rnd.choice(['F.Cu', 'B.Cu'])
            ask = lambda b: (ser._seg_foreign_seg_dist(b, *line, layer), ser._seg_foreign_via_dist(b, *line, layer),  # noqa: B023, E731
                             ser._seg_foreign_pad_dist(b, *line, layer), ser._seg_foreign_hole_dist(b, *line))
            bad += ask(view) != ask(less)
            nearer += ask(less) != ask(pcb)
    check("own too: the distances of a board without the partner", bad == 0 and nearer > 50, f"{bad} differ, {nearer} where the partner was the nearest")


def test_clears_by_place(pcb, nets):
    from pcb_modification import track_clears_fn
    from routing_config import GridRouteConfig
    rnd = random.Random(13)
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    work = copy.copy(pcb)
    c = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.15, net_clearances={n: rnd.choice([0.1, 0.2, 0.4]) for n in nets})
    c.plated_hole_clearance, c.closed_nearer = 0.25, {n: 0.05 for n in nets[::2]}
    plain = track_clears_fn(work, c, 0.15, c.net_clearances, 0.2, 1e-6)[0]
    spots = [(v.x, v.y, v.size / 2) for v in pcb.vias] + [(p.global_x, p.global_y, max(p.size_x, p.size_y) / 2) for f in pcb.footprints.values() for p in f.pads]
    with ser.spliced_copper(work):
        by_place = track_clears_fn(work, c, 0.15, c.net_clearances, 0.2, 1e-6)[0]
        asked = []
        for _ in range(6000):
            x, y, mm, n = rnd.uniform(x0, x1), rnd.uniform(y0, y1), rnd.choice([0.0, 0.3, 2.0, 30.0]), rnd.choice(nets)
            if rnd.random() < 0.7:              # (beside a via or a pad as often as not, at about what it asks)
                u, v, r = rnd.choice(spots)
                x, y = u + rnd.choice([-1, 1]) * (r + rnd.uniform(0, 0.5)), v + rnd.uniform(-r, r)
            asked.append((x, y, x + rnd.uniform(-mm, mm), y + rnd.uniform(-mm, mm), rnd.choice(['F.Cu', 'B.Cu']), n, rnd.choice([0.1, 0.25, 1.0]), n in c.closed_nearer and rnd.random() < 0.5))
        got = [by_place(*q) for q in asked]
    want = [plain(*q) for q in asked]
    check("clears by place: the same verdict as with every via, hole and keep-out asked",
          got == want and 50 < sum(want) < len(want) - 50, f"{sum(a != b for a, b in zip(got, want))} of {len(want)} differ, {sum(want)} clear")
    # (each distance by itself, at about what a pair asks: the last hundredth of a millimetre is where a look by place could fall short)
    bad = near = 0
    for dist in (ser._seg_foreign_via_dist, ser._seg_foreign_pad_dist):
        for _ in range(12000):
            (u, v, r), a, n, layer = rnd.choice(spots), rnd.uniform(0, 6.2832), rnd.choice(nets), rnd.choice(['F.Cu', 'B.Cu'])
            base, w = rnd.choice([0.05, 0.15, 0.4]), rnd.choice([0.0, 0.1, 1.0])
            need, off = base + w / 2, r + base + w / 2 + rnd.choice([0.0, 0.05, 0.25]) - rnd.uniform(0, 0.02)
            x, y, mm = u + off * math.cos(a), v + off * math.sin(a), rnd.choice([0.0, 1.0])     # (square to the way there, so that it comes no nearer)
            line = x, y, x - mm * math.sin(a), y + mm * math.cos(a), layer
            asks = dict(net_clearances=c.net_clearances, base_clearance=base, config=c)
            every, some = dist(work, n, *line, **asks), dist(work, n, *line, **asks, need=need, classes_ask=0.4)
            near += need - 0.02 < every < need
            bad += (every < need) != (some < need) or every < need and some != every
    check("distances by place: exact below what is asked, and no less than it beyond", bad == 0 and near > 500, f"{bad} differ, {near} a hair below")


def test_digest(pcb):
    import kicad_parser
    segs, vias = list(pcb.segments), list(pcb.vias)
    d0 = ser._foreign_seg_digest(segs, vias)
    check("digest: unchanged copper, same digest", ser._foreign_seg_digest(segs, vias) == d0)
    k = len(segs) // 3
    swapped = list(segs)
    swapped[k] = dataclasses.replace(segs[k])
    check("digest: an item swapped in place moves it", ser._foreign_seg_digest(swapped, vias) != d0)
    kicad_parser.note_segment_layer_edit()
    check("digest: a noted layer rewrite moves it", ser._foreign_seg_digest(segs, vias) != d0)


def test_segments_by_net(pcb):
    import connectivity
    rnd = random.Random(11)
    segs = list(pcb.segments)
    nets = sorted({s.net_id for s in segs})

    def reference(wanted):
        out = {}
        for s in segs:
            if s.net_id in wanted:
                out.setdefault(s.net_id, []).append(s)
        return out

    def same(a, b):
        return a.keys() == b.keys() and all(
            len(a[n]) == len(b[n]) and all(x is y for x, y in zip(a[n], b[n])) for n in a)
    ok = True
    for wanted in (set(), set(nets), {nets[0]}, set(rnd.sample(nets, min(5, len(nets)))), {-5, 10 ** 6}):
        ok &= same(connectivity._segments_by_net(segs, wanted), reference(wanted))
    check("segments by net: the per-segment loop's groups, in list order", ok)
    odd = set(nets[:3]) | {'x'}
    check("segments by net: a non-integer net id falls back to the loop",
          same(connectivity._segments_by_net(segs, odd), reference(odd)))


def test_stub_key(pcb):
    import connectivity
    rnd = random.Random(5)

    def reference(net_segments, net_vias, net_pads):
        return (tuple(id(s) if getattr(s, 'graphic', False) else
                      (s.start_x, s.start_y, s.end_x, s.end_y, s.layer,
                       getattr(s, 'graphic_ring', None), getattr(s, 'graphic_kind', ''),
                       getattr(s, 'graphic_circle', None), getattr(s, 'owner_ref', ''))
                      for s in net_segments),
                tuple((v.x, v.y, tuple(v.layers or ()), getattr(v, 'via_type', ''))
                      for v in net_vias),
                tuple((p.global_x, p.global_y) for p in net_pads))
    art = [s for s in pcb.segments if getattr(s, 'graphic', False)][:6]
    trk = [s for s in pcb.segments if not getattr(s, 'graphic', False)][:6]
    base = art[:3] + trk[:3] + art[3:] + trk[3:]
    variants = [list(base), list(reversed(base)), base[1:] + base[:1],
                art + trk, trk + art, base[:-1],
                [dataclasses.replace(s) if not getattr(s, 'graphic', False) else s for s in base],
                [dataclasses.replace(s, layer='B.Cu') if i == 4 else s for i, s in enumerate(base)],
                [dataclasses.replace(s) if getattr(s, 'graphic', False) and i == 0 else s
                 for i, s in enumerate(base)]]
    for _ in range(20):
        v = list(base)
        rnd.shuffle(v)
        variants.append(v)
    ok = True
    for a in variants:
        for b in variants:
            ok &= ((connectivity._net_stub_ends_key(a, [], []) == connectivity._net_stub_ends_key(b, [], []))
                   == (reference(a, [], []) == reference(b, [], [])))
    check("stub-ends key: equal exactly when the one-tuple key was",
          ok, f"{len(variants)} variants pairwise")


def test_chip_pads(boards):
    import numpy as np
    import env_knobs
    import net_queries
    from kicad_parser import detect_package_type

    def reference(pcb_data, net_ids, min_pads=4):
        fine = env_knobs.FINE_PITCH_PSEUDO_STUBS
        chip_refs = sorted(ref for ref, fp in pcb_data.footprints.items()
                           if fp.pads and len(fp.pads) >= min_pads
                           and (not fine or detect_package_type(fp) in ('BGA', 'QFN', 'QFP')))
        raw = {}
        for seg in pcb_data.segments:
            raw.setdefault(seg.net_id, []).append((seg.start_x, seg.start_y))
            raw[seg.net_id].append((seg.end_x, seg.end_y))
        for via in pcb_data.vias:
            raw.setdefault(via.net_id, []).append((via.x, via.y))
        attach = {n: np.array(p, dtype=np.float64) for n, p in raw.items()}
        want, out = set(net_ids), []
        for ref in chip_refs:
            for pad in pcb_data.footprints[ref].pads:
                if pad.net_id not in want:
                    continue
                pad_layer = next((L for L in pad.layers
                                  if L.endswith('.Cu') and not L.startswith('*')), None)
                if not pad_layer:
                    continue
                pts = attach.get(pad.net_id) if env_knobs.PSEUDO_STUB_RETIRE else None
                if pts is not None and len(pts):
                    reach = max(pad.size_x, pad.size_y) / 2.0 + 0.05
                    dx, dy = pts[:, 0] - pad.global_x, pts[:, 1] - pad.global_y
                    if bool((dx * dx + dy * dy <= reach * reach).any()):
                        continue
                out.append((pad.global_x, pad.global_y, pad_layer))
        return out
    ok, n = True, 0
    for pcb in boards:
        work = copy.copy(pcb)
        work.segments, work.vias = list(pcb.segments), list(pcb.vias)
        for k in ('_attach_pts_memo', '_chip_refs_memo'):
            vars(work).pop(k, None)
        nets = sorted(n for n in work.nets if n)
        for min_pads in (4, 16):
            got = net_queries.get_chip_pad_positions(work, nets, min_pads=min_pads)
            ok &= got == reference(work, nets, min_pads)
            n += len(got)
        # copper reaching a few chip pads retires them; the epoch moves with it
        pads = [p for ref in work._chip_refs_memo[(4, env_knobs.FINE_PITCH_PSEUDO_STUBS)]
                for p in work.footprints[ref].pads if p.net_id][:12]
        for p in pads:
            work.segments.append(Segment(p.global_x, p.global_y, p.global_x + 1.0, p.global_y,
                                         0.2, 'F.Cu', p.net_id))
        work._copper_epoch = getattr(work, '_copper_epoch', 0) + 1
        got = net_queries.get_chip_pad_positions(work, nets)
        ok &= got == reference(work, nets)
    check("chip pads: the whole-board walk's answer, before and after copper",
          ok, f"{n} pads over {len(boards)} boards")


def nets_first(pcb):
    return sorted(n for n in pcb.nets if n)[0]


def main():
    pcb, nets = board()
    print("tap index")
    test_tap_index(pcb)
    print("fill point")
    test_fill_point(pcb, nets)
    print("filled shapes")
    test_filled_shapes(pcb)
    print("fixed copper")
    test_fixed_copper(pcb)
    print("pinned cache")
    test_pin(pcb, nets)
    print("connector clear")
    test_connector_clear(pcb, nets)
    print("via support")
    test_via_support(pcb)
    print("endpoint reaches via")
    test_endpoint_via()
    print("copper snapshot")
    test_snapshot(pcb)
    print("blocker rows")
    test_blockers(pcb)
    others = [parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', b))
              for b in ('tigard.kicad_pcb', 'orangecrab_ext_pll.kicad_pcb')]
    print("own-pad via sites")
    test_drop_own_pad([pcb] + others)
    print("net-tie corridor memo")
    test_tie_memo(others[0])
    print("art snapshot")
    test_art_snapshot(pcb)
    print("digest")
    test_digest(pcb)
    print("segments by net")
    test_segments_by_net(pcb)
    print("stub-ends key")
    test_stub_key(pcb)
    print("chip pads")
    test_chip_pads([pcb] + others)
    print("a partner's copper counted as own")
    test_own_too(pcb, nets)
    print("the clearance question by place")
    test_clears_by_place(pcb, nets)
    test_clears_by_place(others[1], sorted({s.net_id for s in others[1].segments if s.net_id})[:12])
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: copper art queries exact")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
