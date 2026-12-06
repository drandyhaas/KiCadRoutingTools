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

    python3 tests/test_copper_art_queries_exact.py
"""
import copy
import dataclasses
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
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: copper art queries exact")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
