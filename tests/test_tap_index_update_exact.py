#!/usr/bin/env python3
"""The tap window index, brought up to a board whose copper changed, is the
index a build over that board makes.

`plane_pad_tap._tap_spatial_index` built its index from nothing at every
copper change, and the plane repair changes the copper at every tap it lays.
It now brings the last index up to the board (`_tap_index_update`) when the
change is copper put after the copper indexed (a tap laid), and builds
otherwise.

On esp_prog (filled copper art) with tracks and vias of several nets added,
a random sequence of the changes the repair makes -- taps laid (appended),
nets ripped (the list rebound without them), ripped copper put back
(extended), a piece of a ripped net left out of the restore -- and the ones
an update must not take for an append -- a track or via moved in place
(with a track laid after it, since an edit in place alone is not a change
the index is asked about, before or after this), the last track moved in
place, a track appended twice, a track moved to the end of the list, art
added -- then after each:
  1. every window's segments, vias and pads, in order, are a build's
     (_query_bucket over a grid of windows), and every bucket holds a
     build's rows in a build's order;
  2. the update does serve the appends (the check is not a build every
     time), and the changes it cannot serve are built.

    python3 tests/test_tap_index_update_exact.py
"""
import dataclasses
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import plane_pad_tap as ppt  # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def board(rnd):
    pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb'))
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    nets = sorted(n for n in pcb.nets if n)[:8]
    for _ in range(300):
        pcb.segments.append(track(rnd, pcb, nets))
    for _ in range(80):
        pcb.vias.append(via(rnd, pcb, nets))
    return pcb, nets


def track(rnd, pcb, nets):
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    ax, ay = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
    return Segment(ax, ay, ax + rnd.uniform(-9, 9), ay + rnd.uniform(-9, 9),
                   rnd.choice((0.15, 0.25, 0.5)), rnd.choice(('F.Cu', 'B.Cu')),
                   rnd.choice(nets))


def via(rnd, pcb, nets):
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    return Via(rnd.uniform(x0, x1), rnd.uniform(y0, y1), rnd.choice((0.45, 0.6)),
               0.3, ['F.Cu', 'B.Cu'], rnd.choice(nets))


def windows(pcb, step=4.0, half=3.0):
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


def bucket_rows(b, keys):
    return {k: [ident(i) for i in b.get(k, ())] for k in keys}


def same_as_build(pcb):
    got = ppt._tap_spatial_index(pcb)
    ref = ppt._tap_index_build(pcb)[0]
    for gb, rb in zip(got, ref):
        keys = set(getattr(rb, 'rest', rb)) | set(getattr(gb, 'rest', gb))
        keys |= set(getattr(rb, 'art', None) or ())
        if bucket_rows(gb, keys) != bucket_rows(rb, keys):
            return False
        # the art filed apart from the rest, as a build files it
        if hasattr(rb, 'rest') != hasattr(gb, 'rest'):
            return False
        if hasattr(rb, 'rest') and (
                bucket_rows(gb.rest, keys) != bucket_rows(rb.rest, keys)
                or bucket_rows(gb.art, keys) != bucket_rows(rb.art, keys)):
            return False
        for w in windows(pcb):
            if ([ident(i) for i in ppt._query_bucket(gb, *w)]
                    != [ident(i) for i in ppt._query_bucket(rb, *w)]):
                return False
    return True


def main():
    rnd = random.Random(2117)
    pcb, nets = board(rnd)
    calls = {'update': 0, 'served': 0}
    real_update = ppt._tap_index_update

    def counting(p, st):
        calls['update'] += 1
        out = real_update(p, st)
        calls['served'] += out is not None
        return out
    ppt._tap_index_update = counting
    try:
        ok_all = same_as_build(pcb)
        ripped = []
        kinds = []
        for step in range(70):
            kind = rnd.choice(['tap', 'tap', 'rip', 'restore', 'restore_part',
                               'move', 'move_last', 'twice', 'via_move', 'art',
                               'to_end'])
            if kind == 'tap':
                pcb.vias.append(via(rnd, pcb, nets))
                for _ in range(rnd.randint(1, 4)):
                    pcb.segments.append(track(rnd, pcb, nets))
            elif kind == 'rip':
                n = rnd.choice(nets)
                rs = [s for s in pcb.segments if s.net_id == n and not s.graphic]
                rv = [v for v in pcb.vias if v.net_id == n]
                gone = {id(o) for o in rs + rv}
                pcb.segments = [s for s in pcb.segments if id(s) not in gone]
                pcb.vias = [v for v in pcb.vias if id(v) not in gone]
                ripped.append((rs, rv))
            elif kind in ('restore', 'restore_part') and ripped:
                rs, rv = ripped.pop(rnd.randrange(len(ripped)))
                if kind == 'restore_part' and rs:
                    rs = rs[:-1]
                pcb.segments.extend(rs)
                pcb.vias.extend(rv)
            elif kind == 'move':
                s = rnd.choice([s for s in pcb.segments[:len(pcb.segments) // 2]
                                if not s.graphic])
                s.start_x += 7.0
                s.end_x += 7.0
            elif kind == 'move_last':
                s = pcb.segments[-1]
                if not s.graphic:
                    s.start_y += 5.0
                    s.end_y += 5.0
            elif kind == 'to_end':
                # a track taken out and put back after the rest (unchanged)
                i = rnd.choice([i for i, s in enumerate(pcb.segments[:-1])
                                if not s.graphic])
                pcb.segments = pcb.segments[:i] + pcb.segments[i + 1:] + [pcb.segments[i]]
            elif kind == 'twice':
                pcb.segments.append(pcb.segments[-1])
            elif kind == 'via_move':
                v = rnd.choice(pcb.vias)
                v.x += 3.0
            elif kind == 'art':
                art = [s for s in pcb.segments if s.graphic]
                c = dataclasses.replace(art[0], start_x=art[0].start_x + 1.0,
                                        end_x=art[0].end_x + 1.0)
                pcb.segments.append(c)
            if kind in ('move', 'move_last', 'via_move'):
                # an edit in place changes no count or id, so the index is
                # asked again only once copper is laid as well (as before)
                pcb.segments.append(track(rnd, pcb, nets))
            kinds.append(kind)
            ok = same_as_build(pcb)
            if not ok:
                print(f"  step {step} ({kind}): the index differs from a build")
                ok_all = False
                break
    finally:
        ppt._tap_index_update = real_update
    check("1: after every change, every window and bucket is a build's", ok_all,
          f"{len(kinds)} changes")
    check("2: the update serves appends and is not always refused",
          calls['served'] >= 20 and calls['served'] < calls['update'],
          f"{calls['served']} of {calls['update']} updates served")

    if FAILS:
        print(f"\nFAILED: {FAILS}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
