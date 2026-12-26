#!/usr/bin/env python3
"""A differential pair's legs keep the rule where the pair BENDS beside another net's copper (awx/connect.py, _connect_pair_prod).

  python3 tests/test_622_pair_bend_clearance.py

The pair router walks a centreline over a map grown by half the pair's pitch; at a 45-degree bend a leg's corner stands farther out than that, by half the pitch over
the cosine of 22.5 degrees. Where that corner points at another net's -- two pairs that turn past one another, a track's end -- the two came nearer than the board's
clearance by a few um: the grade failed both nets and took them off.
On a made board a pair goes flat and then up at 45 degrees between the corner of one track and the end of another, at several places of the grid. This pins:
1. a pair laid too near there is laid again with the bend in its map, and keeps the rule where the way has the room for it;
2. where it has not, the pair stands as it was laid: none is lost, none comes nearer;
3. a pair that keeps the rule as first laid is not touched."""
import contextlib
import io
import math
import os
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import connect as cn  # noqa: E402
import pairs  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

G, W, CLR, HUG = 0.025, 0.127, 0.1, 0.005
HALF = (W + CLR + HUG) / 2


def board(td, y0, slack):
    """a track of net 3 that comes up to (3, y0) and goes flat from there, and another that ends across the way from that corner: `slack` more between them than a pair
    takes that does not bend"""
    d, a = 2 * (W + CLR + HUG + HALF) + slack, math.pi * 5 / 8
    x, y = 3 + d * math.cos(a), y0 + d * math.sin(a)
    tracks = ''.join(f'  (segment (start {p} {q}) (end {r} {s}) (width {W}) (layer "F.Cu") (net 3))\n'
                     for p, q, r, s in ((0, y0 - 3, 3, y0), (3, y0, 11, y0), (-1, y, x, y)))
    edge = ''.join(f'  (gr_line (start {p} {q}) (end {r} {s}) (layer "Edge.Cuts") (width 0.1))\n'
                   for p, q, r, s in ((-4, -6, 14, -6), (14, -6, 14, 6), (14, 6, -4, 6), (-4, 6, -4, -6)))
    path = os.path.join(td, 'bend.kicad_pcb')
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20240108) (generator "test")\n  (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n'
                f'  (net 0 "")\n  (net 1 "D_P")\n  (net 2 "D_N")\n  (net 3 "X")\n{tracks}{edge})\n')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path), cn.make_config(NS(source_path=None, board_info=NS(copper_layers=['F.Cu', 'B.Cu'])), W, CLR + HUG, 0.45, 0.2, grid_step=G)


def laid(pcb, cfg, a, b, once=False):
    """the pair from the middle `a` to the middle `b`, its escapes headed at one another: its segments, or None; `once`: as it is laid first"""
    was = cn._too_near
    cn._too_near = (lambda *_a: False) if once else was
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = cn.connect_pair(pcb, 1, 2, (a[0], a[1] + HALF), (a[0], a[1] - HALF), 'F.Cu', (b[0], b[1] + HALF), (b[0], b[1] - HALF), 'F.Cu', cfg,
                                  a_dir=(1.0, 0.0), b_dir=(-1.0, 0.0))
    finally:
        cn._too_near = was
    return got and got[0]


def least(pcb, segs):
    """the least copper gap from the pair's legs to the other net's tracks"""
    return min(pairs._seg_seg_dist(s, o) - (s.width + o.width) / 2 for s in segs for o in pcb.segments)


def main():
    fails, near, cured, n = [], 0, 0, 0
    with tempfile.TemporaryDirectory() as td:
        for slack in (0.055, 0.06):
            for k in range(8):
                y0, n = k * 0.003, n + 1
                pcb, cfg = board(td, y0, slack)
                a, b, at = (0.0, y0), (6.0, y0 + 2.0), f'{slack} mm more room, the corner at {y0:.3f}'
                old, new = laid(pcb, cfg, a, b, True), laid(pcb, cfg, a, b)
                if not old or not new:
                    fails.append(f'{at}: no pair laid ({bool(old)}, {bool(new)})')
                    continue
                g0, g1 = least(pcb, old), least(pcb, new)
                near += g0 < CLR - 1e-6
                cured += g0 < CLR - 1e-6 and g1 >= CLR - 1e-6
                if g1 < min(g0, CLR) - 1e-6:
                    fails.append(f'2: {at}: laid again {g1:.4f} off, {g0:.4f} before')
                if g0 >= CLR and abs(g1 - g0) > 1e-9:
                    fails.append(f'3: {at}: a pair {g0:.4f} off is laid again, {g1:.4f}')
    if not cured:
        fails.append(f'1: of {near} pairs too near where they bend none keeps the rule laid again')
    for f in fails:
        print('  FAIL:', f)
    print(f'{"FAIL" if fails else "PASS"}: {n} pairs, {near} too near where they bend as first laid, {cured} of them keep the rule laid again')
    return int(bool(fails))


if __name__ == '__main__':
    sys.exit(main())
