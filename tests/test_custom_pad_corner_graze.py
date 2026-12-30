#!/usr/bin/env python3
"""A track 1-2 um inside a custom pad's clearance at one of the pad's corners is seen, never laid, and shifted clear
(py_router/check_drc.py: _segment_to_polys_distance; obstacle_map.polygon_pad_track_mask; pcb_modification's
micro-shift).

  python3 tests/test_custom_pad_corner_graze.py

Measured in a chain: a route step laid a 0.1 mm track on a 45-degree diagonal between grid cells past the corner of
a custom (polygon) pad drawn off its anchor. KiCad graded it 0.0882 mm off the pad against a 0.0900 mm clearance;
check_drc read 0.0890, and at the chain's grading margin passed it. Three things let it through:

- check_drc measured a track against a polygon at samples along the track (every 0.05 mm, ten at the least), which
  read the track's closest approach to the corner only where a sample fell -- 0.8 um too far there;
- the router's map closed a cell where its centre is nearer the polygon than the reach and no further, while every
  other pad shape carries a corner buffer: the router's search takes a step on its end cells alone, and a diagonal
  step between two such open centres passed 1.8 um inside the reach at the corner;
- the cleanup's micro-shift, which exists to move such a graze clear, took its direction from the pad's BOX -- centred
  on the anchor, so for a pad drawn off it the box held the track itself: no direction, read as an overlap, no shift.

The pad here: a 1.2 x 1.0 mm polygon whose corner nearest the track IS the pad's anchor, the polygon off to one side;
its anchor a circle of a nanometre (as the measured pad's was), so the polygon alone is the copper to a nanometre.

1. check_drc measures the track against the pad exactly (the corner's distance to the track), and at margin 0 flags a
   track 1.5 um inside the clearance whose sampled reading is outside it;
2. the router's map (its base map, and the per-net cache a routed net's pads go through): no step between two open
   cells -- along an axis or a diagonal, the search taking it on its end cells alone -- passes inside the reach of the
   polygon, and the cells beyond the exact reach that it closes stand round the polygon's convex corners;
3. the cleanup's micro-shift moves a track grazing the pad's corner clear of it;
4. the maps close no cell of the one row a track runs along between two pads drawn as polygons a channel apart, whose
   every step clears both -- as a fine-pitch part's inner pads escape between its outer ones.
"""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import run_utils  # noqa: E402

BAD = []
N = [0]
STEP, TRACK, CLR = 0.1, 0.1, 0.09
REACH = TRACK / 2 + CLR                         # a track centre's keep-out from the pad: 0.14 mm
ANCHOR = (50.037, 50.058)                       # the pad's anchor, off the grid -- the polygon's corner
POLY = ((0, 0), (1.2, 0), (1.2, -1.0), (0, -1.0))   # pad-relative: right of and above the anchor
SHORT = 0.0015                                  # the graze: 1.5 um inside the clearance


def stadium(cx, cy, half_flat, r, n=8):
    """a pad drawn as a polygon: flat top and bottom edges 2 * half_flat long, ends rounded to radius r in n chords"""
    pts = []
    for k in range(n + 1):                      # right end, bottom to top
        a = -math.pi / 2 + math.pi * k / n
        pts.append((cx + half_flat + r * math.cos(a), cy + r * math.sin(a)))
    for k in range(n + 1):                      # left end, top to bottom
        a = math.pi / 2 + math.pi * k / n
        pts.append((cx - half_flat + r * math.cos(a), cy + r * math.sin(a)))
    return pts


# Two such pads a channel apart, as a fine-pitch part's neighbouring pads stand: their flat edges face the grid row
# CHANNEL_Y from 5 um past the reach on each side, so a track runs along that row between them and every step of it
# clears both pads -- but the row passes 5 um past the reach of each corner where a flat edge meets its rounded end.
CHANNEL_Y = 50.0
CHANNEL_PADS = (stadium(50.0, CHANNEL_Y + REACH + 0.005 + 0.1, 0.15, 0.1),
                stadium(50.0, CHANNEL_Y - REACH - 0.005 - 0.1, 0.15, 0.1))
CHANNEL_X = (49.5, 50.5)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def graze_track():
    """a 45-degree track (dx = dy = 0.3) passing the anchor corner on its lower-left side, its closest approach midway
    between two of the ten samples check_drc read, SHORT inside the clearance"""
    d = REACH - SHORT                           # centreline to corner
    u = (1 / math.sqrt(2), 1 / math.sqrt(2))     # along the track
    n = (1 / math.sqrt(2), -1 / math.sqrt(2))    # from the track toward the corner (the polygon lies beyond it)
    foot = (ANCHOR[0] - d * n[0], ANCHOR[1] - d * n[1])
    L = 0.3 * math.sqrt(2)
    t0 = 0.05 * L                               # the foot at t = 0.05: between samples 0 and 0.1
    a = (foot[0] - t0 * u[0], foot[1] - t0 * u[1])
    b = (a[0] + 0.3, a[1] + 0.3)
    return a, b


def board(path, track, polys=(POLY,)):
    """(45, 45)-(55, 55), F.Cu and B.Cu: a footprint at ANCHOR with a custom pad (net GND) for each of `polys`, and,
    given, a track of net SIG on F.Cu"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "GND")', '\t(net 2 "SIG")',
         f'\t(footprint "synth:CP" (layer "F.Cu") (uuid "{U()}") (at {ANCHOR[0]} {ANCHOR[1]})',
         f'\t\t(property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))']
    for k, poly in enumerate(polys):
        # the pad's anchor: the footprint's origin for POLY (the polygon's corner), else the polygon's middle
        ox, oy = (0.0, 0.0) if poly is POLY else (sum(x for x, _ in poly) / len(poly),
                                                     sum(y for _, y in poly) / len(poly))
        pts = ' '.join(f'(xy {x - ox:.6f} {y - oy:.6f})' for x, y in poly)
        L.append(f'\t\t(pad "{k + 1}" smd custom (at {ox:.6f} {oy:.6f}) (size 0.000001 0.000001) (layers "F.Cu") '
                 '(net 1 "GND") '
                 '(options (clearance outline) (anchor circle)) '
                 f'(primitives (gr_poly (pts {pts}) (width 0) (fill yes))) (uuid "{U()}"))')
    L.append('\t)')
    if track:
        (x1, y1), (x2, y2) = track
        L.append(f'\t(segment (start {x1:.6f} {y1:.6f}) (end {x2:.6f} {y2:.6f}) (width {TRACK}) (layer "F.Cu") '
                 f'(net 2) (uuid "{U()}"))')
    for (x1, y1), (x2, y2) in (((45, 45), (55, 45)), ((55, 45), (55, 55)), ((55, 55), (45, 55)), ((45, 55), (45, 45))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def poly_gap(x1, y1, x2, y2, poly):
    """exact distance from the segment to the polygon: 0 inside or across it, else the least segment-to-edge
    distance -- measured here, not by the code under test"""
    from geometry_utils import segment_to_segment_distance

    def inside(x, y):
        c = False
        for k in range(len(poly)):
            (ax, ay), (bx, by) = poly[k - 1], poly[k]
            if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
                c = not c
        return c
    if inside(x1, y1) or inside(x2, y2):
        return 0.0
    return min(segment_to_segment_distance(x1, y1, x2, y2, *poly[k - 1], *poly[k]) for k in range(len(poly)))


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    poly_abs = [(ANCHOR[0] + x, ANCHOR[1] + y) for x, y in POLY]
    (ax, ay), (bx, by) = graze_track()
    true_gap = poly_gap(ax, ay, bx, by, poly_abs) - TRACK / 2

    # ---- 1. check_drc's measurement
    b1 = os.path.join(td, 'graze.kicad_pcb')
    board(b1, ((ax, ay), (bx, by)))
    pcb = quiet(parse_kicad_pcb, b1)
    pad = pcb.footprints['U1'].pads[0]
    from check_drc import segment_to_pad_copper_distance
    seg = next(s for s in pcb.segments if s.layer == 'F.Cu')
    got = segment_to_pad_copper_distance(seg.start_x, seg.start_y, seg.end_x, seg.end_y, pad) - TRACK / 2
    check('1. check_drc measures a track against a custom pad exactly, at the pad\'s corner',
          abs(got - true_gap) < 1e-6 and abs(true_gap - (CLR - SHORT)) < 1e-9,
          f'it reads the track {got:.6f} mm off the pad, which stands {true_gap:.6f} mm off it '
          f'({1000 * (got - true_gap):.2f} um too far)' if abs(got - true_gap) >= 1e-6 else '')
    with open(os.path.splitext(b1)[0] + '.kicad_pro', 'w') as f:
        f.write('{}')
    d = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_drc.py'), b1, '--clearance', str(CLR),
                        '--clearance-margin', '0'],
                       capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
    dlog = d.stdout + d.stderr
    acc = run_utils._accident(dlog)
    check('   ...and check_drc.py at margin 0 flags the track 1.5 um inside the clearance',
          not acc and d.returncode == 1 and 'PAD-SEGMENT' in dlog,
          f'BROKEN TEST: check_drc died from {acc!r}' if acc else
          (f'exit {d.returncode}: ' + (' | '.join(ln.strip() for ln in dlog.splitlines()
                                                  if 'violation' in ln.lower())[:300] or dlog[-300:])))

    # ---- 2. the router's maps
    b2 = os.path.join(td, 'pad.kicad_pcb')
    board(b2, None)
    pcb2 = quiet(parse_kicad_pcb, b2)
    pad2 = pcb2.footprints['U1'].pads[0]
    from routing_config import GridRouteConfig, GridCoord
    from routing_utils import build_layer_map
    from obstacle_map import build_base_obstacle_map
    from obstacle_cache import _Columns, _collect_pad_obstacles
    from routing_utils import cells_of
    import numpy as np
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=CLR, track_width=TRACK, via_size=0.45, via_drill=0.2,
                          grid_step=STEP)
    sig = {n.name: i for i, n in pcb2.nets.items()}['SIG']
    base = quiet(build_base_obstacle_map, pcb2, cfg, [sig])
    rows = _Columns(4)
    quiet(_collect_pad_obstacles, pad2, GridCoord(STEP), build_layer_map(cfg.layers), cfg, 0.0, rows, _Columns(3),
          obs_clearance=CLR)
    cache = {(x, y) for x, y, layer in cells_of(rows.joined()).tolist() if layer == 0}
    G = lambda v: int(round(v / STEP))  # noqa: E731
    xs = [p[0] for p in poly_abs]
    ys = [p[1] for p in poly_abs]
    i_lo, i_hi = G(min(xs)) - 4, G(max(xs)) + 4
    j_lo, j_hi = G(min(ys)) - 4, G(max(ys)) + 4

    def cell_gap(i, j):
        return poly_gap(i * STEP, j * STEP, i * STEP, j * STEP, poly_abs)

    def verdict(closed):
        bad, far = [], []
        for i in range(i_lo, i_hi + 1):
            for j in range(j_lo, j_hi + 1):
                if closed(i, j):
                    g = cell_gap(i, j)
                    if g >= REACH - 1e-9 and min(math.hypot(i * STEP - x, j * STEP - y) for x, y in poly_abs) \
                            >= REACH + STEP:
                        far.append((i, j, g))
                    continue
                for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
                    k, l_ = i + di, j + dj
                    if closed(k, l_):
                        continue
                    g = poly_gap(i * STEP, j * STEP, k * STEP, l_ * STEP, poly_abs)
                    if g < REACH - 1e-9:
                        bad.append(((i, j), (k, l_), g))
        out = [f'the step ({a[0] * STEP:.1f}, {a[1] * STEP:.1f})-({b[0] * STEP:.1f}, {b[1] * STEP:.1f}), open at both '
               f'ends, passes {g:.4f} mm from the pad, {1000 * (REACH - g):.2f} um inside its {REACH} mm reach'
               for a, b, g in bad[:2]]
        if far:
            out.append(f'{len(far)} cell(s) closed past the reach away from every corner, e.g. '
                       f'({far[0][0] * STEP:.1f}, {far[0][1] * STEP:.1f})')
        return not bad and not far, ('; '.join(out) + (f' ({len(bad)} such step(s))' if bad else ''))
    ok, why = verdict(lambda i, j: base.is_blocked(i, j, 0))
    check('2. the router\'s base map: no step between two open cells passes inside a custom pad\'s reach', ok, why)
    ok, why = verdict(lambda i, j: (i, j) in cache)
    check('   ...nor on the per-net cache a routed net\'s pads are stamped from', ok, why)

    # ---- 3. the cleanup's micro-shift
    pcb3 = quiet(parse_kicad_pcb, b1)
    sid = {n.name: i for i, n in pcb3.nets.items()}['SIG']
    from pcb_modification import nudge_grazing_microshift
    res = quiet(nudge_grazing_microshift, [], pcb3, {sid}, clearance=CLR, max_shift=STEP / 2)
    after = [s for s in pcb3.segments if s.net_id == sid]
    worst = min(poly_gap(s.start_x, s.start_y, s.end_x, s.end_y, poly_abs) for s in after) - TRACK / 2
    check('3. the cleanup\'s micro-shift moves a track grazing a custom pad\'s corner clear of it',
          res[0] > 0 and worst >= CLR - 1e-9,
          f'{res[0]} segment(s) changed; the track now stands {worst:.6f} mm off the pad '
          f'({1000 * (CLR - worst):.2f} um inside the {CLR} mm clearance)' if worst < CLR - 1e-9 or res[0] == 0
          else '')

    # ---- 4. a channel between two pads stays open
    b4 = os.path.join(td, 'channel.kicad_pcb')
    rel = [[(x - ANCHOR[0], y - ANCHOR[1]) for x, y in p] for p in CHANNEL_PADS]
    board(b4, None, polys=rel)
    pcb4 = quiet(parse_kicad_pcb, b4)
    sig4 = {n.name: i for i, n in pcb4.nets.items()}['SIG']
    base4 = quiet(build_base_obstacle_map, pcb4, cfg, [sig4])
    cache4 = set()
    for p4 in pcb4.footprints['U1'].pads:
        rows4 = _Columns(4)
        quiet(_collect_pad_obstacles, p4, GridCoord(STEP), build_layer_map(cfg.layers), cfg, 0.0, rows4, _Columns(3),
              obs_clearance=CLR)
        cache4 |= {(int(r[0]), int(r[1])) for r in cells_of(rows4.joined()).tolist() if r[2] == 0}
    row = [(i, G(CHANNEL_Y)) for i in range(G(CHANNEL_X[0]), G(CHANNEL_X[1]) + 1)]
    gaps = [min(poly_gap(i * STEP, j * STEP, (i + 1) * STEP, j * STEP, p) for p in CHANNEL_PADS) for i, j in row[:-1]]
    for what, closed in (('base map', lambda i, j: base4.is_blocked(i, j, 0)),
                         ('per-net cache', lambda i, j: (i, j) in cache4)):
        shut = [c for c in row if closed(*c)]
        check(f'4. the {what}: the row of cells between two pads, whose every step clears both, stays open',
              not shut and min(gaps) >= REACH,
              f'BROKEN TEST: a step along the row passes {min(gaps):.4f} mm from a pad' if min(gaps) < REACH else
              f'{len(shut)} of its {len(row)} cells closed, e.g. ({shut[0][0] * STEP:.1f}, {shut[0][1] * STEP:.1f})'
              if shut else '')

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
if BAD:
    print('FAILED: ' + '; '.join(BAD))
    sys.exit(1)
